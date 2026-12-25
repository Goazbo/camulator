//! All user settings, save/load, runs the whole pipeline.

use serde::{Deserialize, Serialize};

use crate::analysis::{Analysis, Settings};
use crate::gcode::Program;
use crate::geom::{Axes, Result};
use crate::machine::Machine;
use crate::optimize::{OptimizeSettings, Plan};
use crate::segment::Segment;
use crate::sim::Progress;
use crate::stock::Stock;
use crate::tool::Tool;
use crate::verify::Report;
use crate::voxel::VoxelGrid;

/// Everything the user enters. Saved as one file.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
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
    pub fn load(path: &std::path::Path) -> Result<Job> {
        todo!()
    }

    pub fn save(&self, path: &std::path::Path) -> Result<()> {
        todo!()
    }

    pub fn simulate(&self, progress: &dyn Progress) -> Result<Simulation> {
        todo!()
    }

    /// Plans, emits, simulates the output and compares.
    pub fn optimize(&self, before: &Simulation, progress: &dyn Progress) -> Result<Optimized> {
        todo!()
    }
}

/// Refuses when the report failed, unless `override_check` is set.
pub fn save_gcode(optimized: &Optimized, path: &std::path::Path, override_check: bool) -> Result<()> {
    todo!()
}
