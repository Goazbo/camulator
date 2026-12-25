//! Air, contact, load, histogram.

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::Mutex;

use serde::{Deserialize, Serialize};

use crate::cut::touches;
use crate::geom::{Error, LineId, Result, SegmentId};
use crate::segment::Segment;
use crate::sim::{Progress, ToolMap};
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

/// Segments a worker takes at a time.
const BATCH: usize = 32;

pub fn analyze(
    grid: &dyn VoxelGrid,
    segments: &[Segment],
    tools: &ToolMap,
    settings: &Settings,
    progress: &dyn Progress,
) -> Result<Analysis> {
    if let Some(segment) = segments.iter().find(|s| !s.rapid && !tools.contains_key(&s.tool)) {
        return Err(Error {
            message: format!("no cutter is set for tool {}", segment.tool),
            line: Some(segment.line),
        });
    }
    let workers = settings.workers.max(1);
    let cancel = Cancel { progress, seen: AtomicBool::new(false) };
    let owned = owned_voxels(grid, segments.len(), workers, &cancel);
    cancel.check()?;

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

    let total = segments.len();
    let done = AtomicUsize::new(0);
    let batches = total / BATCH + 1;
    let jobs = Mutex::new(segments.chunks(BATCH).zip(results.chunks_mut(BATCH)));
    in_parallel(workers.min(batches), || loop {
        // Its own statement, so that the lock is not held while working.
        let job = jobs.lock().expect("no worker panics with the lock").next();
        let Some((segments, results)) = job else { return };
        for (segment, result) in segments.iter().zip(results.iter_mut()) {
            if cancel.requested() {
                return;
            }
            if result.class == Class::Air && !segment.rapid {
                let cutter = &tools[&segment.tool];
                if touches(grid, segment, cutter, settings.air_margin) {
                    result.class = Class::Contact;
                }
            }
        }
        let before = done.fetch_add(segments.len(), Ordering::Relaxed);
        progress.report(before + segments.len(), total);
    });
    cancel.check()?;
    // Workers may report out of order.
    progress.report(total, total);
    Ok(Analysis { results, rapid_cuts })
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

/// Remembers that cancelling was asked for, so that all workers stop.
struct Cancel<'a> {
    progress: &'a dyn Progress,
    seen: AtomicBool,
}

impl Cancel<'_> {
    fn requested(&self) -> bool {
        let requested = self.seen.load(Ordering::Relaxed) || self.progress.cancelled();
        if requested {
            self.seen.store(true, Ordering::Relaxed);
        }
        requested
    }

    fn check(&self) -> Result<()> {
        if self.requested() {
            Err(Error { message: "cancelled".to_string(), line: None })
        } else {
            Ok(())
        }
    }
}

/// Run `work` on this many threads, one of them the calling one.
fn in_parallel(workers: usize, work: impl Fn() + Sync) {
    std::thread::scope(|scope| {
        for _ in 1..workers {
            scope.spawn(&work);
        }
        work();
    });
}

/// How many voxels each of the `count` segments was the first to cut, in one
/// pass over the grid. Incomplete when cancelled.
fn owned_voxels(grid: &dyn VoxelGrid, count: usize, workers: usize, cancel: &Cancel) -> Vec<u64> {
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
    in_parallel(workers.min(nx), || loop {
        let x = next_slice.fetch_add(1, Ordering::Relaxed);
        if x >= nx {
            return;
        }
        for y in 0..ny {
            if cancel.requested() {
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
