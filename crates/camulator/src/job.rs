//! All user settings, save/load, runs the whole pipeline.

use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::analysis::{analyze, Analysis, Settings};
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
use crate::verify::{compare, Report, Simulated};
use crate::voxel::{create, VoxelGrid};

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
    unimplemented!()
}

#[derive(Debug)]
pub struct Simulation {
    pub program: Program,
    pub segments: Vec<Segment>,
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
        let tools = self.checked_tools()?;
        self.run_pipeline(&self.gcode, &tools, progress)
    }

    #[doc(hidden)]
    pub fn simulate_within(&self, limits: &Limits, progress: &dyn Progress) -> Result<Simulation> {
        unimplemented!()
    }

    #[doc(hidden)]
    pub fn optimize_within(
        &self,
        limits: &Limits,
        before: &Simulation,
        progress: &dyn Progress,
    ) -> Result<Optimized> {
        unimplemented!()
    }

    /// Plans, emits, simulates the output and compares.
    pub fn optimize(&self, before: &Simulation, progress: &dyn Progress) -> Result<Optimized> {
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
        let simulation = self.run_pipeline(&gcode, &tools, progress)?;
        let report = compare(&simulated(before), &simulated(&simulation))?;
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

    /// The simulation of `gcode` with the settings of this job.
    fn run_pipeline(&self, gcode: &str, tools: &ToolMap, progress: &dyn Progress) -> Result<Simulation> {
        let program = parse(gcode, self.start, &self.machine.dialect)?;
        let segments = split(&program, &self.machine, &self.stock, self.granularity)?;
        // Before the grid is allocated.
        check_tools(&segments, tools)?;
        let grid = create(&self.stock, self.voxel)?;
        let workers = self.analysis.workers;
        sim::run(grid.as_ref(), &segments, tools, workers, &Stage { progress, before: 0 })?;
        let second = Stage { progress, before: STAGE_STEPS };
        let analysis = analyze(grid.as_ref(), &segments, tools, &self.analysis, &second)?;
        Ok(Simulation { program, segments, grid, analysis })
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

/// Puts the progress of one of the two long stages, the simulation and the
/// analysis, on a scale they share.
struct Stage<'a> {
    progress: &'a dyn Progress,
    /// Steps of the stage before this one.
    before: usize,
}

impl Progress for Stage<'_> {
    fn report(&self, done: usize, total: usize) {
        let steps = if total == 0 { STAGE_STEPS } else { done * STAGE_STEPS / total };
        self.progress.report(self.before + steps, 2 * STAGE_STEPS);
    }

    fn cancelled(&self) -> bool {
        self.progress.cancelled()
    }
}

fn simulated(simulation: &Simulation) -> Simulated<'_> {
    Simulated {
        grid: simulation.grid.as_ref(),
        segments: &simulation.segments,
        analysis: &simulation.analysis,
    }
}

fn error(message: String) -> Error {
    Error { message, line: None }
}

fn file_error(action: &str, path: &Path, cause: &dyn std::fmt::Display) -> Error {
    error(format!("cannot {action} {}: {cause}", path.display()))
}
