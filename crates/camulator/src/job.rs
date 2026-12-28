//! All user settings, save/load, runs the whole pipeline.

mod check;
mod pipeline;

use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::analysis::{Analysis, Class, Settings};
use crate::emit::emit;
use crate::files::{file_error, read_json, replace_file};
use crate::gcode::{parse, Program};
use crate::geom::{Axes, Error, Result};
use crate::machine::Machine;
use crate::optimize::{heights, plan_checked, Heights, OptimizeSettings, Plan};
use crate::segment::Segment;
use crate::sim::{Progress, ToolMap};
use crate::stock::Stock;
use crate::tool::Tool;
use crate::verify::{bounds, Report, Side};
use crate::voxel::VoxelGrid;

pub use check::{Checked, Problem, Range, Ranges, Stops};
pub use pipeline::{estimate_bytes, Limits};

/// The most threads of a run, whatever the job states.
const MAX_WORKERS: usize = 64;

/// Why a program for which Simulation::misses_stock holds is not optimized: all
/// of it would go, and that would pass the verification.
pub const MISSES_STOCK: &str = "the program never touches the stock: check the X, Y and Z zero";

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

#[derive(Debug)]
pub struct Simulation {
    pub program: Program,
    pub segments: Vec<Segment>,
    /// The finished stock, for looking at: every voxel, or if those are too
    /// many, one of each block of n x n x n.
    pub grid: VoxelGrid,
    pub analysis: Analysis,
}

impl Simulation {
    /// Whether there are feed moves, and neither they nor a G0 come near the
    /// stock, as with a wrong zero.
    pub fn misses_stock(&self) -> bool {
        self.segments.iter().any(|s| !s.rapid)
            && self.analysis.rapid_cuts.is_empty()
            && self.analysis.results.iter().all(|r| r.class == Class::Air)
    }
}

#[derive(Debug)]
pub struct Optimized {
    pub gcode: String,
    pub plan: Plan,
    pub simulation: Simulation,
    pub report: Report,
    pub heights: Heights,
    /// The retract height used.
    pub retract_z: f64,
}

impl Job {
    /// Unknown fields are errors. Values are not otherwise checked, so that a
    /// half-finished job can be saved and loaded.
    pub fn load(path: &Path) -> Result<Job> {
        read_json("job file", path)
    }

    pub fn save(&self, path: &Path) -> Result<()> {
        let cannot_save = |e: &dyn std::fmt::Display| file_error("save", "job file", path, e);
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
        let checked = self.check();
        if let Some(problem) = checked.problems.iter().find(|p| p.stops == Stops::Simulate) {
            return Err(problem.error());
        }
        // Without a program there is such a problem.
        let program = checked.program.ok_or_else(|| Error::new("the program does not parse"))?;
        Ok(self.run_pipeline(program, None, &self.cutters(), limits, progress)?.0)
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
        if let Some(problem) = self.check().problems.first() {
            return Err(problem.error());
        }
        if before.misses_stock() {
            return Err(Error::new(MISSES_STOCK));
        }
        let tools = self.cutters();
        let plan = plan_checked(
            &before.program,
            &before.segments,
            &before.analysis,
            &self.machine,
            &self.stock,
            &self.optimize,
        )?;
        let gcode = emit(&before.program, &plan, &self.machine)?;
        let original = Some(before.segments.as_slice());
        let program = parse(&gcode, self.start, &self.machine.dialect)?;
        let (simulation, comparison) =
            self.run_pipeline(program, original, &tools, limits, progress)?;
        let mut report = comparison.report(&before.segments, &simulation.segments);
        let heights = heights(&before.program, &self.machine, &self.stock);
        let retract_z = self.optimize.retract_z.unwrap_or(heights.recommended);
        report.out_of_bounds = bounds(
            Side { program: &before.program, segments: &before.segments },
            Side { program: &simulation.program, segments: &simulation.segments },
            &self.machine,
            &self.stock,
            &tools,
            retract_z,
            self.used_analysis().workers,
            progress,
        )?;
        report.passed &= report.out_of_bounds.is_empty();
        Ok(Optimized { gcode, plan, simulation, report, heights, retract_z })
    }

    fn cutters(&self) -> ToolMap {
        self.tools.iter().map(|(&number, tool)| (number, tool.shape.clone())).collect()
    }

    /// The analysis settings as used: the air margin is at least one voxel,
    /// whatever the job states. Voxel centers stand for material up to most of
    /// a voxel away, so less would call thin cuts air, which the check on the
    /// same grid cannot see. And there are never too many threads to start.
    #[doc(hidden)]
    pub fn used_analysis(&self) -> Settings {
        let air_margin = self.analysis.air_margin.max(self.voxel);
        let workers = self.analysis.workers.min(MAX_WORKERS);
        Settings { air_margin, workers }
    }
}

/// Refuses when the report failed, unless `override_check` is set.
pub fn save_gcode(optimized: &Optimized, path: &Path, override_check: bool) -> Result<()> {
    let cannot_save = |e: &dyn std::fmt::Display| file_error("save", "gcode file", path, e);
    if !(optimized.report.passed || override_check) {
        return Err(cannot_save(&"the optimized program failed verification"));
    }
    replace_file(path, optimized.gcode.as_bytes()).map_err(|e| cannot_save(&e))
}
