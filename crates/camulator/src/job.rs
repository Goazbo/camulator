//! All user settings, save/load, runs the whole pipeline.

mod pipeline;

use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::analysis::{Analysis, Settings};
use crate::emit::emit;
use crate::files::replace_file;
use crate::gcode::Program;
use crate::geom::{Axes, Error, Result};
use crate::machine::Machine;
use crate::optimize::{plan, OptimizeSettings, Plan};
use crate::segment::Segment;
use crate::sim::{Progress, ToolMap};
use crate::stock::Stock;
use crate::tool::Tool;
use crate::verify::Report;
use crate::voxel::VoxelGrid;

pub use pipeline::{estimate_bytes, Limits};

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
}

/// Refuses when the report failed, unless `override_check` is set.
pub fn save_gcode(optimized: &Optimized, path: &Path, override_check: bool) -> Result<()> {
    let cannot_save = |e: &dyn std::fmt::Display| file_error("save gcode file", path, e);
    if !(optimized.report.passed || override_check) {
        return Err(cannot_save(&"the optimized program failed verification"));
    }
    replace_file(path, optimized.gcode.as_bytes()).map_err(|e| cannot_save(&e))
}

fn error(message: String) -> Error {
    Error { message, line: None }
}

fn file_error(action: &str, path: &Path, cause: &dyn std::fmt::Display) -> Error {
    error(format!("cannot {action} {}: {cause}", path.display()))
}
