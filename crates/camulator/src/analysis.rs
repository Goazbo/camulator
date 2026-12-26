//! Air, contact, load, histogram.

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
    Cutting,
    Contact,
    Air,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SegmentResult {
    pub class: Class,
    /// mm3
    pub volume: f64,
    /// mm3/min over this segment.
    pub load: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Settings {
    pub air_margin: f64,
    pub workers: usize,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Analysis {
    /// results[i] belongs to segments[i], whose id is i + 1.
    pub results: Vec<SegmentResult>,
    /// G0 segments that cut material.
    pub rapid_cuts: Vec<SegmentId>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bin {
    pub from: f64,
    pub to: f64,
    pub minutes: f64,
}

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

/// Every feed segment must have a cutter in `tools`, as `sim::run` checks:
/// panics otherwise.
pub fn analyze(
    grid: &dyn VoxelGrid,
    segments: &[Segment],
    tools: &ToolMap,
    settings: &Settings,
    progress: &dyn Progress,
) -> Result<Analysis> {
    let workers = settings.workers.max(1);
    let stop = Stop::new(progress);
    let owned = owned_voxels(grid, segments.len(), workers, &stop);
    stop.check()?;

    let voxel_volume = grid.size().powi(3);
    let mut results = Vec::with_capacity(segments.len());
    let mut rapid_cuts = Vec::new();
    for (segment, &voxels) in segments.iter().zip(&owned) {
        let volume = voxels as f64 * voxel_volume;
        let timed = !segment.rapid && segment.minutes > 0.0;
        let load = if timed { volume / segment.minutes } else { 0.0 };
        // Feed segments that cut nothing may still turn out to be Contact.
        let class = if voxels > 0 { Class::Cutting } else { Class::Air };
        if segment.rapid && voxels > 0 {
            rapid_cuts.push(segment.id);
        }
        results.push(SegmentResult { class, volume, load });
    }

    let contact: Vec<AtomicBool> = segments.iter().map(|_| AtomicBool::new(false)).collect();
    for_each(segments.len(), workers, &stop, |i| {
        let segment = &segments[i];
        if results[i].class == Class::Air && !segment.rapid {
            let cutter = &tools[&segment.tool];
            if touches(grid, segment, cutter, settings.air_margin) {
                contact[i].store(true, Ordering::Relaxed);
            }
        }
    })?;
    for (result, contact) in results.iter_mut().zip(contact) {
        if contact.into_inner() {
            result.class = Class::Contact;
        }
    }
    Ok(Analysis { results, rapid_cuts })
}

/// What `analyze` finds, gathered from the slabs of a grid one at a time.
pub struct Tally {}

impl Tally {
    /// For `count` segments.
    pub fn new(count: usize) -> Tally {
        unimplemented!()
    }

    /// Takes in the X layers `layers` of `grid`. Each layer of the whole grid
    /// must be added exactly once, though a grid may hold more than those.
    pub fn add(
        &mut self,
        grid: &dyn VoxelGrid,
        layers: Range<usize>,
        segments: &[Segment],
        tools: &ToolMap,
        settings: &Settings,
        progress: &dyn Progress,
    ) -> Result<()> {
        unimplemented!()
    }

    pub fn finish(self, segments: &[Segment], voxel_size: f64) -> Analysis {
        unimplemented!()
    }
}

/// Cutting segments only, weighted by time.
pub fn histogram(analysis: &Analysis, segments: &[Segment], bins: usize) -> Vec<Bin> {
    let cutting: Vec<_> = cutting_feeds(analysis, segments).collect();
    if cutting.is_empty() || bins == 0 {
        return Vec::new();
    }
    let highest = cutting.iter().map(|&(load, _)| load).fold(0.0, f64::max);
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

/// Lines with load in the range, highest first.
pub fn lines_in_range(analysis: &Analysis, segments: &[Segment], from: f64, to: f64) -> Vec<(LineId, f64)> {
    let mut highest = BTreeMap::new();
    for (load, segment) in cutting_feeds(analysis, segments) {
        if load >= from && load <= to {
            let of_line = highest.entry(segment.line).or_insert(load);
            *of_line = f64::max(*of_line, load);
        }
    }
    let mut lines: Vec<(LineId, f64)> = highest.into_iter().collect();
    // Stable, so equal loads stay in line order.
    lines.sort_by(|a, b| b.1.total_cmp(&a.1));
    lines
}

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

/// How many voxels each of the `count` segments was the first to cut, in one
/// pass over the grid. Incomplete when cancelled.
fn owned_voxels(grid: &dyn VoxelGrid, count: usize, workers: usize, stop: &Stop) -> Vec<u64> {
    let [nx, ny, nz] = grid.dims();
    // Indexed by id - 1.
    let owned: Vec<AtomicU64> = (0..count).map(|_| AtomicU64::new(0)).collect();
    // NEVER wraps around and MATERIAL is past the end.
    let add = |id: SegmentId, voxels: u64| {
        if let Some(total) = owned.get((id as usize).wrapping_sub(1)) {
            total.fetch_add(voxels, Ordering::Relaxed);
        }
    };
    let next_slice = AtomicUsize::new(0);
    in_parallel(workers.min(nx), stop, || loop {
        let x = next_slice.fetch_add(1, Ordering::Relaxed);
        if x >= nx {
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
    owned.into_iter().map(AtomicU64::into_inner).collect()
}
