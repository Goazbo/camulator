//! The pipeline from gcode to analysis, one slab of the stock after the other,
//! then the bar past its ends, the grid kept for viewing, and the progress over
//! all of it.

use std::ops::Range;

use super::{Job, Simulation};
use crate::analysis::{Analysis, Settings, Tally};
use crate::gcode::Program;
use crate::geom::{Error, Interval, Pose, Result};
use crate::segment::{split, Path, Segment};
use crate::sim::{self, Progress, ToolMap};
use crate::stock::Stock;
use crate::verify::{Comparison, Simulated, HALO};
use crate::voxel::{
    bar_layers, blank, block_voxel, create_bar, create_layers, dims, slabs, VoxelGrid,
    BYTES_PER_VOXEL,
};

/// How much of the stock is held at once. Not a setting: the parameter is for
/// the tests.
#[doc(hidden)]
#[derive(Clone, Copy, Debug)]
pub struct Limits {
    /// Of one slab, without the layers it shares with its neighbors.
    pub slab_bytes: u64,
    /// Of the grid kept for viewing.
    pub view_voxels: u64,
}

impl Default for Limits {
    fn default() -> Limits {
        Limits { slab_bytes: 1 << 30, view_voxels: 100_000_000 }
    }
}

/// The most memory that the grids of a run take, u64::MAX when the voxel size
/// is unusable.
pub fn estimate_bytes(stock: &Stock, voxel: f64) -> u64 {
    let limits = Limits::default();
    let cut = slabs(stock, voxel, limits.slab_bytes);
    let (Ok(grid_dims), Ok(cut_into)) = (dims(stock, voxel), cut) else {
        return u64::MAX;
    };
    let [nx, ny, nz] = grid_dims;
    // The thickest slab, with what it shares with its neighbors to compare.
    let thickness = nx.min(cut_into[0].len() + 2 * HALO);
    let slab = thickness as u64 * ny as u64 * nz as u64;
    let step = view_step(grid_dims, limits.view_voxels);
    let view = grid_dims.map(|n| n.div_ceil(step) as u64).iter().product::<u64>();
    2 * (slab + view) * BYTES_PER_VOXEL
}

impl Job {
    /// The simulation of `program` with the settings of this job, one slab of the
    /// stock after the other. Each slab of `original`, if given, is simulated
    /// beside it and compared. Then the same for the bar past the ends of the
    /// stock, as far as the tools of the original reach.
    pub(super) fn run_pipeline(
        &self,
        program: Program,
        original: Option<&[Segment]>,
        tools: &ToolMap,
        limits: &Limits,
        progress: &dyn Progress,
    ) -> Result<(Simulation, Comparison)> {
        // The program in segments, and the stock in slabs.
        let cancelled = || progress.cancelled();
        let (machine, stock) = (&self.machine, &self.stock);
        let segments = split(&program, machine, stock, self.granularity, &cancelled)?;
        let stock_slabs = slabs(&self.stock, self.voxel, limits.slab_bytes)?;
        let [layers, ..] = dims(&self.stock, self.voxel)?;
        let halo = if original.is_some() { HALO } else { 0 };
        let settings = self.used_analysis();

        // The bar in slabs no thicker than those of the stock, so that
        // `estimate_bytes` holds for it too.
        let reach = reach_along_x(original.unwrap_or(&segments), tools, stock, &settings, self.voxel);
        let thickness = stock_slabs[0].len() as i64;
        let mut bar_slabs = Vec::new();
        if let Some(reached) = reach {
            for side in bar_layers(stock, self.voxel, reached)? {
                let starts = (side.start..side.end).step_by(thickness as usize);
                bar_slabs.extend(starts.map(|x| x..side.end.min(x + thickness)));
            }
        }

        // Each slab is simulated and analyzed, the original beside it too: the
        // progress counts these stages.
        let slab_count = stock_slabs.len() + bar_slabs.len();
        let stages = slab_count * if original.is_some() { 3 } else { 2 };
        let mut started = 0;
        let mut stage = || {
            started += 1;
            Stage { progress, before: started - 1, stages }
        };
        let simulate = |created: Result<VoxelGrid>, of_program: &[Segment], counted_as: Stage| {
            let grid = created?;
            sim::run(&grid, of_program, tools, settings.workers, &counted_as)?;
            Ok::<_, Error>(grid)
        };

        let mut tally = Tally::new(segments.len());
        let mut comparison = Comparison::default();
        let mut viewed = None;
        for slab in stock_slabs {
            // With the layers on each side that the comparison looks into;
            // only those of the slab itself are counted.
            let loaded = slab.start.saturating_sub(halo)..layers.min(slab.end + halo);
            let counted = slab.start - loaded.start..slab.end - loaded.start;
            let create = || create_layers(stock, self.voxel, loaded.clone());
            let beside = match original {
                Some(whole) => Some((whole, simulate(create(), whole, stage())?)),
                None => None,
            };
            let grid = simulate(create(), &segments, stage())?;
            tally.add(&grid, counted.clone(), &segments, tools, &settings, &stage())?;
            if let Some((segments_before, grid_before)) = beside {
                let before = Simulated { grid: &grid_before, segments: segments_before };
                let output = Simulated { grid: &grid, segments: &segments };
                comparison.add(before, output, counted, tools, progress)?;
            }

            // Keep what is needed to look at it. The first slab starts where the
            // whole grid does.
            let view = match &mut viewed {
                Some(view) => view,
                None => viewed.insert(View::new(&grid, layers, limits.view_voxels)?),
            };
            view.copy(&grid, loaded.start, slab);
        }

        // The bar past the ends is judged by itself: only optimizing asks for it.
        let mut bar_tally = Tally::new(segments.len());
        for bar_slab in bar_slabs {
            let create = || create_bar(stock, self.voxel, bar_slab.clone());
            let beside = match original {
                Some(whole) => Some((whole, simulate(create(), whole, stage())?)),
                None => None,
            };
            let grid = simulate(create(), &segments, stage())?;
            let all = 0..grid.dims()[0];
            bar_tally.add(&grid, all, &segments, tools, &settings, &stage())?;
            if let Some((segments_before, grid_before)) = beside {
                let before = Simulated { grid: &grid_before, segments: segments_before };
                let output = Simulated { grid: &grid, segments: &segments };
                comparison.add_past_end(before, output, tools, progress)?;
            }
        }

        // There is at least one slab.
        let view = viewed.ok_or_else(|| Error::new("the stock has no voxels"))?;
        let bar = bar_tally.finish(&segments, view.voxel);
        let past_ends = bar.results.iter().map(|result| result.class).collect();
        let analysis = Analysis { past_ends, ..tally.finish(&segments, view.voxel) };
        Ok((Simulation { program, segments, grid: view.grid, analysis }, comparison))
    }
}

/// How far along X, in the stock frame, the tools of these segments reach where
/// they may meet the stock or the bar past its ends, with the air margin and a
/// few voxels to spare. None if no segment comes near enough.
fn reach_along_x(
    segments: &[Segment],
    tools: &ToolMap,
    stock: &Stock,
    settings: &Settings,
    voxel: f64,
) -> Option<Interval> {
    let spare = settings.air_margin + 4.0 * voxel;
    let mut reach: Option<Interval> = None;
    for segment in segments.iter().filter(|s| s.path != Path::Unknown) {
        // Only a G0 may lack its cutter, and it then cuts nothing.
        let Some(cutter) = tools.get(&segment.tool) else { continue };
        let poses = [0.0, 0.25, 0.5, 0.75, 1.0].map(|t| segment.path.at(t));
        // The cutter goes on along its axis from the tip. A tip this far out
        // that way passes over all of the bar, as at a safe height.
        let height = |Pose { tip, axis }: &Pose| tip[1] * axis[1] + tip[2] * axis[2];
        if poses.iter().all(|pose| height(pose) > stock.max_radius() + spare) {
            continue;
        }
        for Pose { tip, .. } in poses {
            let [low, high] = [-1.0, 1.0].map(|side| tip[0] + side * (cutter.max_radius() + spare));
            let around = Interval { low, high };
            reach = Some(reach.map_or(around, |so_far| so_far.join(around)));
        }
    }
    reach
}

/// The smallest n such that one voxel of each block of n x n x n makes at most
/// `most` of them.
fn view_step(dims: [usize; 3], most: u64) -> usize {
    let count = |n| dims.iter().map(|d| d.div_ceil(n) as u64).product::<u64>();
    let mut step = 1;
    while count(step) > most.max(1) {
        step += 1;
    }
    step
}

/// The grid kept for viewing, filled from one slab after the other.
struct View {
    grid: VoxelGrid,
    /// It holds one of each block of `step` voxels a side.
    step: usize,
    /// Of the whole grid that is simulated: layers along X, and voxel size.
    layers: usize,
    voxel: f64,
}

impl View {
    /// `first` is the slab at the start of the stock.
    fn new(first: &VoxelGrid, layers: usize, most: u64) -> Result<View> {
        let [_, ny, nz] = first.dims();
        let dims = [layers, ny, nz];
        let (step, voxel) = (view_step(dims, most), first.size());
        let size = step as f64 * voxel;
        // The corner stays, so the centers move with the size.
        let origin = first.origin().map(|center| center - voxel / 2.0 + size / 2.0);
        let grid = blank(size, dims.map(|n| n.div_ceil(step)), origin)?;
        Ok(View { grid, step, layers, voxel })
    }

    /// Takes the voxels in the layers `slab` of the whole grid from `grid`,
    /// whose layer 0 is layer `first` of the whole.
    fn copy(&self, grid: &VoxelGrid, first: usize, slab: Range<usize>) {
        let [_, ny, nz] = grid.dims();
        let [vx, vy, vz] = self.grid.dims();
        let pick = |i, count| block_voxel(i, self.step, count);
        for x in 0..vx {
            let layer = pick(x, self.layers);
            if !slab.contains(&layer) {
                continue;
            }
            for y in 0..vy {
                for z in 0..vz {
                    // The view starts as material, the largest value.
                    let value = grid.get(layer - first, pick(y, ny), pick(z, nz));
                    self.grid.cut(x, y, z, value);
                }
            }
        }
    }
}

/// Progress steps of each long stage, whatever it counts.
const STAGE_STEPS: usize = 1000;

/// Puts the progress of one of the long stages, a simulation or an analysis of
/// a slab, on a scale they all share.
struct Stage<'a> {
    progress: &'a dyn Progress,
    /// Stages before this one, and in all.
    before: usize,
    stages: usize,
}

impl Progress for Stage<'_> {
    fn report(&self, done: usize, total: usize) {
        let steps = if total == 0 { STAGE_STEPS } else { done * STAGE_STEPS / total };
        self.progress.report(self.before * STAGE_STEPS + steps, self.stages * STAGE_STEPS);
    }

    fn cancelled(&self) -> bool {
        self.progress.cancelled()
    }
}
