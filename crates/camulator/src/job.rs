//! All user settings, save/load, runs the whole pipeline.

mod check;
mod pipeline;

use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::analysis::{Analysis, Class, Settings};
use crate::emit::{emit_with_origins, Emitted, Origin};
use crate::files::{file_error, read_json, replace_file};
use crate::gcode::{parse, Program};
use crate::geom::{Axes, Error, Result};
use crate::machine::Machine;
use crate::optimize::{heights, plan, Heights, OptimizeSettings, Plan};
use crate::segment::Segment;
use crate::sim::{Progress, ToolMap};
use crate::stock::Stock;
use crate::tool::Tool;
use crate::verify::{BoundsCheck, Report, Side};
use crate::voxel::VoxelGrid;

pub use check::{Checked, Problem, Stops, XRanges};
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

/// A program run over the stock: what `simulate` returns.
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

/// What `optimize` returns.
#[derive(Debug)]
pub struct Optimized {
    /// The new program.
    pub gcode: String,
    /// Where each of its lines comes from in the original.
    pub origins: Vec<Origin>,
    /// What is changed in which line of the original.
    pub plan: Plan,
    /// Of the new program.
    pub simulation: Simulation,
    /// Does the new program cut like the original?
    pub report: Report,
    /// What retract height the program allows and calls for.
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

    /// Runs the program over the stock and judges every part of it.
    pub fn simulate(&self, progress: &dyn Progress) -> Result<Simulation> {
        self.simulate_within(&Limits::default(), progress)
    }

    #[doc(hidden)]
    pub fn simulate_within(&self, limits: &Limits, progress: &dyn Progress) -> Result<Simulation> {
        let checked = self.check();
        if let Some(problem) = checked.problems.iter().find(|p| p.stops == Stops::Simulate) {
            return Err(problem.error());
        }
        // A program that does not parse is such a problem, so there is one here.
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

        // Decide what to change, and write the new program.
        let tools = self.cutters();
        let changes = plan(
            &before.program,
            &before.segments,
            &before.analysis,
            &self.machine,
            &self.stock,
            &self.optimize,
        )?;
        let Emitted { text: gcode, origins } =
            emit_with_origins(&before.program, &changes, &self.machine)?;

        // Read it back as a controller would and simulate it beside the
        // original, to compare the two.
        let original = Some(before.segments.as_slice());
        let program = parse(&gcode, self.start, &self.machine.dialect)?;
        let (simulation, comparison) =
            self.run_pipeline(program, original, &tools, limits, progress)?;

        // The voxels only show the stock: also see that it goes nowhere new.
        let retract_z = changes.retract_z;
        let check = BoundsCheck {
            original: Side { program: &before.program, segments: &before.segments },
            machine: &self.machine,
            stock: &self.stock,
            tools: &tools,
            retract_z,
            workers: self.used_analysis().workers,
            progress,
        };
        let output = Side { program: &simulation.program, segments: &simulation.segments };
        let out_of_bounds = check.out_of_bounds(output)?;
        let report = comparison.report(&before.segments, &simulation.segments, out_of_bounds);
        let retract_heights = heights(&before.program, &self.machine, &self.stock);
        Ok(Optimized {
            gcode,
            origins,
            plan: changes,
            simulation,
            report,
            heights: retract_heights,
            retract_z,
        })
    }

    /// The shape of each tool, which is all a simulation needs of it.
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
