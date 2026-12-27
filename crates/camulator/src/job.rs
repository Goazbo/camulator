//! All user settings, save/load, runs the whole pipeline.

mod pipeline;

use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::analysis::{Analysis, Settings};
use crate::emit::emit;
use crate::files::{file_error, read_json, replace_file};
use crate::gcode::Program;
use crate::geom::{sane, zero_or_more, Axes, Error, Result};
use crate::machine::Machine;
use crate::optimize::{heights, plan, Heights, OptimizeSettings, Plan, MIN_GAP};
use crate::segment::Segment;
use crate::sim::{Progress, ToolMap};
use crate::stock::Stock;
use crate::tool::Tool;
use crate::verify::{bounds, Report, Side};
use crate::voxel::VoxelGrid;

pub use pipeline::{estimate_bytes, Limits};

/// The most threads of a run, whatever the job states.
const MAX_WORKERS: usize = 64;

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
        self.check_gaps()?;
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

    /// Refuses gaps so small that a G0 could touch a stock that is a little off.
    fn check_gaps(&self) -> Result<()> {
        let OptimizeSettings { plunge_gap, lead_in, .. } = self.optimize;
        for (name, gap) in [("plunge gap", plunge_gap), ("lead-in", lead_in)] {
            if gap < MIN_GAP {
                return Err(Error::new(format!(
                    "a {name} of {gap} mm is risky: G0 would come too close to the stock; use at least {MIN_GAP} mm"
                )));
            }
        }
        Ok(())
    }

    /// A stock thinner than 2 voxels has few or no voxel centers in it: all
    /// would be air, and nothing verified.
    fn check_voxel_fits(&self) -> Result<()> {
        let bounds = self.stock.bounds();
        let sides = (0..3).map(|i| bounds.max[i] - bounds.min[i]);
        let thinnest = sides.fold(f64::INFINITY, f64::min);
        // Rounding error must not refuse a voxel of exactly half.
        if 2.0 * self.voxel > thinnest * (1.0 + 1e-9) {
            return Err(Error::new(format!(
                "the stock is only {thinnest} mm thick, less than 2 voxels; use a voxel size of at most {} mm",
                thinnest / 2.0
            )));
        }
        Ok(())
    }

    /// Checks every setting that no later stage would, or only too late, also
    /// those of tools that no move uses.
    fn checked_tools(&self) -> Result<ToolMap> {
        self.stock.validate()?;
        self.check_voxel_fits()?;
        self.machine.validate()?;
        for (number, tool) in &self.tools {
            tool.shape
                .validate()
                .map_err(|e| Error::new(format!("tool T{number}: {}", e.message)))?;
        }
        if !self.start.iter().all(|&v| sane(v)) {
            return Err(Error::new(format!("start position cannot be {:?}", self.start)));
        }
        zero_or_more("air margin", self.analysis.air_margin)?;
        Ok(self.tools.iter().map(|(&number, tool)| (number, tool.shape.clone())).collect())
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
