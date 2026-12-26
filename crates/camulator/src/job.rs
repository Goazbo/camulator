//! All user settings, save/load, runs the whole pipeline.

use std::ops::Range;
use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::analysis::{Analysis, Settings, Tally};
use crate::emit::emit;
use crate::files::replace_file;
use crate::gcode::{parse, Program};
use crate::geom::{Axes, Error, Result};
use crate::machine::Machine;
use crate::optimize::{plan, OptimizeSettings, Plan};
use crate::segment::{split, Segment};
use crate::sim::{self, check_tools, Progress, ToolMap};
use crate::stock::Stock;
use crate::tool::Tool;
use crate::verify::{Comparison, Report, HALO};
use crate::voxel::{blank, create_layers, dims, slabs, VoxelGrid, BYTES_PER_VOXEL};

/// Everything the user enters. Saved as one file.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Job {
    pub gcode: String,
    pub stock: Stock,
    pub machine: Machine,
    /// T number -> tool. A copy, so later library edits do not change the job.
    pub tools: std::collections::BTreeMap<u32, Tool>,
    pub start: Axes,
    pub voxel: f64,
    pub granularity: f64,
    pub analysis: Settings,
    pub optimize: OptimizeSettings,
}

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
    let dims = dims(stock, voxel);
    let (Ok(dims), Ok(slabs)) = (dims, slabs(stock, voxel, limits.slab_bytes)) else {
        return u64::MAX;
    };
    let [nx, ny, nz] = dims;
    // The thickest slab, with what it shares with its neighbors to compare.
    let thickness = nx.min(slabs[0].len() + 2 * HALO);
    let slab = thickness as u64 * ny as u64 * nz as u64;
    let step = view_step(dims, limits.view_voxels);
    let view = dims.map(|n| n.div_ceil(step) as u64).iter().product::<u64>();
    2 * (slab + view) * BYTES_PER_VOXEL
}

#[derive(Debug)]
pub struct Simulation {
    pub program: Program,
    pub segments: Vec<Segment>,
    /// The finished stock, for looking at: every voxel, or if those are too
    /// many, one of each block of n x n x n.
    pub grid: Box<dyn VoxelGrid>,
    pub analysis: Analysis,
}

#[derive(Debug)]
pub struct Optimized {
    pub gcode: String,
    pub plan: Plan,
    pub simulation: Simulation,
    pub report: Report,
}

impl Job {
    /// Unknown fields are errors. Values are not otherwise checked, so that a
    /// half-finished job can be saved and loaded.
    pub fn load(path: &Path) -> Result<Job> {
        let cannot_read = |e: &dyn std::fmt::Display| file_error("read job file", path, e);
        let text = std::fs::read_to_string(path).map_err(|e| cannot_read(&e))?;
        serde_json::from_str(&text).map_err(|e| cannot_read(&e))
    }

    pub fn save(&self, path: &Path) -> Result<()> {
        let cannot_save = |e: &dyn std::fmt::Display| file_error("save job file", path, e);
        let text = serde_json::to_string_pretty(self).map_err(|e| cannot_save(&e))?;
        // JSON has no NaN or infinity and they are written as null, so the text
        // is read back before it replaces anything.
        if !serde_json::from_str::<Job>(&text).is_ok_and(|read| read == *self) {
            return Err(cannot_save(&"a setting is not a finite number"));
        }
        replace_file(path, text.as_bytes()).map_err(|e| cannot_save(&e))
    }

    pub fn simulate(&self, progress: &dyn Progress) -> Result<Simulation> {
        self.simulate_within(&Limits::default(), progress)
    }

    #[doc(hidden)]
    pub fn simulate_within(&self, limits: &Limits, progress: &dyn Progress) -> Result<Simulation> {
        let tools = self.checked_tools()?;
        Ok(self.run_pipeline(&self.gcode, None, &tools, limits, progress)?.0)
    }

    /// Plans, emits, simulates the output and compares.
    pub fn optimize(&self, before: &Simulation, progress: &dyn Progress) -> Result<Optimized> {
        self.optimize_within(&Limits::default(), before, progress)
    }

    #[doc(hidden)]
    pub fn optimize_within(
        &self,
        limits: &Limits,
        before: &Simulation,
        progress: &dyn Progress,
    ) -> Result<Optimized> {
        let tools = self.checked_tools()?;
        let plan = plan(
            &before.program,
            &before.segments,
            &before.analysis,
            &self.machine,
            &self.stock,
            &self.optimize,
        )?;
        let gcode = emit(&before.program, &plan, &self.machine)?;
        let original = Some(before.segments.as_slice());
        let (simulation, comparison) =
            self.run_pipeline(&gcode, original, &tools, limits, progress)?;
        let report = comparison.report(&before.segments, &simulation.segments);
        Ok(Optimized { gcode, plan, simulation, report })
    }

    /// Checks every setting that no later stage would, or only too late, also
    /// those of tools that no move uses.
    fn checked_tools(&self) -> Result<ToolMap> {
        self.stock.validate()?;
        self.machine.validate()?;
        for (number, tool) in &self.tools {
            tool.shape
                .validate()
                .map_err(|e| error(format!("tool T{number}: {}", e.message)))?;
        }
        if !self.start.iter().all(|v| v.is_finite()) {
            return Err(error(format!("start position must be numbers, not {:?}", self.start)));
        }
        let margin = self.analysis.air_margin;
        if !(margin >= 0.0 && margin.is_finite()) {
            return Err(error(format!("air margin must be zero or more, not {margin}")));
        }
        Ok(self.tools.iter().map(|(&number, tool)| (number, tool.shape.clone())).collect())
    }

    /// The simulation of `gcode` with the settings of this job, one slab of the
    /// stock after the other. Each slab of `original`, if given, is simulated
    /// beside it and compared.
    fn run_pipeline(
        &self,
        gcode: &str,
        original: Option<&[Segment]>,
        tools: &ToolMap,
        limits: &Limits,
        progress: &dyn Progress,
    ) -> Result<(Simulation, Comparison)> {
        let program = parse(gcode, self.start, &self.machine.dialect)?;
        let segments = split(&program, &self.machine, &self.stock, self.granularity)?;
        // Before a grid is allocated.
        check_tools(&segments, tools)?;
        let slabs = slabs(&self.stock, self.voxel, limits.slab_bytes)?;
        let [layers, ..] = dims(&self.stock, self.voxel)?;
        let halo = if original.is_some() { HALO } else { 0 };

        let stages = slabs.len() * if original.is_some() { 3 } else { 2 };
        let mut started = 0;
        let mut stage = || {
            started += 1;
            Stage { progress, before: started - 1, stages }
        };
        let simulate = |loaded: Range<usize>, segments: &[Segment], progress: Stage| {
            let grid = create_layers(&self.stock, self.voxel, loaded)?;
            sim::run(grid.as_ref(), segments, tools, self.analysis.workers, &progress)?;
            Ok::<_, Error>(grid)
        };

        let mut tally = Tally::new(segments.len());
        let mut comparison = Comparison::default();
        let mut view = None;
        for slab in slabs {
            let loaded = slab.start.saturating_sub(halo)..layers.min(slab.end + halo);
            let counted = slab.start - loaded.start..slab.end - loaded.start;
            let beside = match original {
                Some(original) => Some((original, simulate(loaded.clone(), original, stage())?)),
                None => None,
            };
            let grid = simulate(loaded.clone(), &segments, stage())?;
            let grid = grid.as_ref();
            tally.add(grid, counted.clone(), &segments, tools, &self.analysis, &stage())?;
            if let Some((original, beside)) = beside {
                comparison.add(beside.as_ref(), grid, counted, original, &segments)?;
            }
            // The first slab starts where the whole grid does.
            let view = match &mut view {
                Some(view) => view,
                None => view.insert(View::new(grid, layers, limits.view_voxels)?),
            };
            view.copy(grid, loaded.start, slab);
        }
        // There is at least one slab.
        let view = view.ok_or_else(|| error("the stock has no voxels".to_string()))?;
        let analysis = tally.finish(&segments, view.voxel);
        Ok((Simulation { program, segments, grid: view.grid, analysis }, comparison))
    }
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
    grid: Box<dyn VoxelGrid>,
    /// It holds one of each block of `step` voxels a side.
    step: usize,
    /// Of the whole grid that is simulated: layers along X, and voxel size.
    layers: usize,
    voxel: f64,
}

impl View {
    /// `first` is the slab at the start of the stock.
    fn new(first: &dyn VoxelGrid, layers: usize, most: u64) -> Result<View> {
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
    fn copy(&self, grid: &dyn VoxelGrid, first: usize, slab: Range<usize>) {
        let [_, ny, nz] = grid.dims();
        let [vx, vy, vz] = self.grid.dims();
        // The voxel that stands for block i, as mesh::build picks it.
        let pick = |i: usize, count: usize| (i * self.step + self.step / 2).min(count - 1);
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

/// Refuses when the report failed, unless `override_check` is set.
pub fn save_gcode(optimized: &Optimized, path: &Path, override_check: bool) -> Result<()> {
    let cannot_save = |e: &dyn std::fmt::Display| file_error("save gcode file", path, e);
    if !(optimized.report.passed || override_check) {
        return Err(cannot_save(&"the optimized program failed verification"));
    }
    replace_file(path, optimized.gcode.as_bytes()).map_err(|e| cannot_save(&e))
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

fn error(message: String) -> Error {
    Error { message, line: None }
}

fn file_error(action: &str, path: &Path, cause: &dyn std::fmt::Display) -> Error {
    error(format!("cannot {action} {}: {cause}", path.display()))
}
