//! What a finished simulation says about each segment: whether it cuts, touches
//! or is air, how much it removes and how fast (the load), and from that the
//! times, loads and lines that are shown.

use std::collections::{BTreeMap, BTreeSet};
use std::ops::Range;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};

use serde::{Deserialize, Serialize};

use crate::cut::touches;
use crate::geom::{LineId, Result, SegmentId};
use crate::segment::Segment;
use crate::sim::{for_each, in_parallel, Progress, Stop, ToolMap};
use crate::voxel::VoxelGrid;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Class {
    /// Removes material.
    Cutting,
    /// Removes none, but comes within the air margin of material.
    Contact,
    /// Nowhere near material.
    Air,
}

/// What one segment does to the stock.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SegmentResult {
    pub class: Class,
    /// mm3 that it is the first to remove.
    pub volume: f64,
    /// mm3/min over this segment, 0 for G0.
    pub load: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Settings {
    /// A segment that keeps this far from material, mm, is air.
    pub air_margin: f64,
    pub workers: usize,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Analysis {
    /// results[i] belongs to segments[i], whose id is i + 1.
    pub results: Vec<SegmentResult>,
    /// G0 segments that cut material.
    pub rapid_cuts: Vec<SegmentId>,
    /// past_ends[i]: what segments[i] does to the bar that may go on past the
    /// X ends of the stock. Nothing else here is about that bar.
    pub past_ends: Vec<Class>,
}

/// One bar of a histogram: the loads from `from` to `to`, mm3/min.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bin {
    pub from: f64,
    pub to: f64,
    pub minutes: f64,
}

/// The times and the removed volume of a whole program.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Totals {
    pub rapid_minutes: f64,
    /// Feed moves only.
    pub cutting_minutes: f64,
    pub contact_minutes: f64,
    pub air_minutes: f64,
    /// mm3, by G0 too.
    pub volume: f64,
}

impl Totals {
    /// All four together.
    pub fn minutes(&self) -> f64 {
        self.cutting_minutes + self.contact_minutes + self.air_minutes + self.rapid_minutes
    }
}

/// The analysis of a simulated grid, gathered from its slabs one at a time.
pub struct Tally {
    /// How many voxels each segment was the first to cut, by id - 1.
    first_cuts: Vec<AtomicU64>,
    /// Whether the grown cutter of a segment that cut none touched material.
    contact: Vec<AtomicBool>,
}

impl Tally {
    /// For `count` segments.
    pub fn new(count: usize) -> Tally {
        Tally {
            first_cuts: (0..count).map(|_| AtomicU64::new(0)).collect(),
            contact: (0..count).map(|_| AtomicBool::new(false)).collect(),
        }
    }

    /// Takes in the X layers `layers` of `grid`. Each layer of the whole grid
    /// must be added exactly once, though a grid may hold more than those. Every
    /// feed segment must have a cutter in `tools`, as `sim::run` checks: panics
    /// otherwise.
    pub fn add(
        &mut self,
        grid: &VoxelGrid,
        layers: Range<usize>,
        segments: &[Segment],
        tools: &ToolMap,
        settings: &Settings,
        progress: &dyn Progress,
    ) -> Result<()> {
        let workers = settings.workers.max(1);
        let stop = Stop::new(progress);
        count_first_cuts(grid, layers, &self.first_cuts, workers, &stop);
        stop.check()?;
        // Then whether those that removed nothing came close.
        for_each(segments.len(), workers, &stop, |i| {
            let segment = &segments[i];
            // Those that cut, or are already known to touch, need no look.
            let known = self.first_cuts[i].load(Ordering::Relaxed) > 0
                || self.contact[i].load(Ordering::Relaxed);
            if !known && !segment.rapid {
                let cutter = &tools[&segment.tool];
                if touches(grid, segment, cutter, settings.air_margin) {
                    self.contact[i].store(true, Ordering::Relaxed);
                }
            }
        })
    }

    /// The verdict on every segment, after all layers have been added.
    pub fn finish(self, segments: &[Segment], voxel_size: f64) -> Analysis {
        let voxel_volume = voxel_size.powi(3);
        let mut results = Vec::with_capacity(segments.len());
        let mut rapid_cuts = Vec::new();
        for ((segment, first_cut), contact) in
            segments.iter().zip(self.first_cuts).zip(self.contact)
        {
            let voxels = first_cut.into_inner();
            let volume = voxels as f64 * voxel_volume;
            // A load is of a feed move; G0 has no feed to lower.
            let timed = !segment.rapid && segment.minutes > 0.0;
            let load = if timed { volume / segment.minutes } else { 0.0 };
            let class = if voxels > 0 {
                Class::Cutting
            } else if contact.into_inner() {
                Class::Contact
            } else {
                Class::Air
            };
            if segment.rapid && voxels > 0 {
                rapid_cuts.push(segment.id);
            }
            results.push(SegmentResult { class, volume, load });
        }
        // A tally of the bar past the ends is made apart, see job/pipeline.rs.
        let past_ends = vec![Class::Air; results.len()];
        Analysis { results, rapid_cuts, past_ends }
    }
}

/// The cutting of `tool` only, weighted by time. Loads of different tools are
/// never mixed: each cutter has its own limits.
pub fn histogram(analysis: &Analysis, segments: &[Segment], tool: u32, bins: usize) -> Vec<Bin> {
    let cutting: Vec<_> = cutting_of(analysis, segments, tool).collect();
    if cutting.is_empty() || bins == 0 {
        return Vec::new();
    }
    let highest = cutting.iter().map(|&(load, _)| load).fold(0.0, f64::max);
    // `bins` equal ranges from 0 to the highest load.
    // The last edge is exactly the highest load, whatever the division gives.
    let edge = |i: usize| if i == bins { highest } else { highest * i as f64 / bins as f64 };
    let mut histogram: Vec<Bin> =
        (0..bins).map(|i| Bin { from: edge(i), to: edge(i + 1), minutes: 0.0 }).collect();

    for (load, segment) in cutting {
        let index = if load < highest { (load / highest * bins as f64) as usize } else { bins - 1 };
        histogram[index.min(bins - 1)].minutes += segment.minutes;
    }
    histogram
}

/// Tool number to the highest load of its feed segments. Tools that do not cut
/// at a feed have no entry.
pub fn highest_loads(analysis: &Analysis, segments: &[Segment]) -> BTreeMap<u32, f64> {
    let mut highest = BTreeMap::new();
    for (load, segment) in cutting_feeds(analysis, segments) {
        let so_far = highest.entry(segment.tool).or_insert(load);
        *so_far = f64::max(*so_far, load);
    }
    highest
}

/// (line, load) of the lines where `tool` has a load in the range, the highest
/// such load of each line, highest first.
pub fn lines_in_range(
    analysis: &Analysis,
    segments: &[Segment],
    tool: u32,
    from: f64,
    to: f64,
) -> Vec<(LineId, f64)> {
    let mut highest = BTreeMap::new();
    for (load, segment) in cutting_of(analysis, segments, tool) {
        if load >= from && load <= to {
            let so_far = highest.entry(segment.line).or_insert(load);
            *so_far = f64::max(*so_far, load);
        }
    }
    let mut lines: Vec<(LineId, f64)> = highest.into_iter().collect();
    // Stable, so equal loads stay in line order.
    lines.sort_by(|a, b| b.1.total_cmp(&a.1));
    lines
}

/// Where the time goes, and what is removed.
pub fn totals(analysis: &Analysis, segments: &[Segment]) -> Totals {
    let mut totals = Totals::default();
    for (segment, result) in segments.iter().zip(&analysis.results) {
        totals.volume += result.volume;
        let minutes = match result.class {
            _ if segment.rapid => &mut totals.rapid_minutes,
            Class::Cutting => &mut totals.cutting_minutes,
            Class::Contact => &mut totals.contact_minutes,
            Class::Air => &mut totals.air_minutes,
        };
        *minutes += segment.minutes;
    }
    totals
}

/// Lines whose G0 cuts material, ascending, each once.
pub fn rapid_cut_lines(analysis: &Analysis, segments: &[Segment]) -> Vec<LineId> {
    // Segment ids start at 1.
    let lines = analysis.rapid_cuts.iter().map(|&id| segments[id as usize - 1].line);
    lines.collect::<BTreeSet<_>>().into_iter().collect()
}

/// (load, segment) of the feed segments that cut.
fn cutting_feeds<'a>(
    analysis: &'a Analysis,
    segments: &'a [Segment],
) -> impl Iterator<Item = (f64, &'a Segment)> {
    analysis
        .results
        .iter()
        .zip(segments)
        .filter(|(result, segment)| result.class == Class::Cutting && !segment.rapid)
        .map(|(result, segment)| (result.load, segment))
}

/// Those of `cutting_feeds` that `tool` makes.
fn cutting_of<'a>(
    analysis: &'a Analysis,
    segments: &'a [Segment],
    tool: u32,
) -> impl Iterator<Item = (f64, &'a Segment)> {
    cutting_feeds(analysis, segments).filter(move |(_, segment)| segment.tool == tool)
}

/// Adds to `first_cuts`, indexed by id - 1, the voxels of the layers that each
/// segment was the first to cut, in one pass over them. Incomplete when
/// cancelled.
fn count_first_cuts(
    grid: &VoxelGrid,
    layers: Range<usize>,
    first_cuts: &[AtomicU64],
    workers: usize,
    stop: &Stop,
) {
    let [_, ny, nz] = grid.dims();
    // NEVER wraps around and MATERIAL is past the end.
    let add = |id: SegmentId, voxels: u64| {
        if let Some(total) = first_cuts.get((id as usize).wrapping_sub(1)) {
            total.fetch_add(voxels, Ordering::Relaxed);
        }
    };
    let next_slice = AtomicUsize::new(layers.start);
    in_parallel(workers.min(layers.len()), stop, || loop {
        let x = next_slice.fetch_add(1, Ordering::Relaxed);
        if x >= layers.end {
            return;
        }
        for y in 0..ny {
            if stop.requested() {
                return;
            }
            // Neighbors mostly share an owner: add once per run of them.
            let (mut owner, mut run) = (grid.get(x, y, 0), 0);
            for z in 0..nz {
                let id = grid.get(x, y, z);
                if id != owner {
                    add(owner, run);
                    (owner, run) = (id, 0);
                }
                run += 1;
            }
            add(owner, run);
        }
    });
}
