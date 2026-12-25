//! Decides what to change; produces an edit plan, not text.

use serde::{Deserialize, Serialize};

use crate::analysis::Analysis;
use crate::gcode::Program;
use crate::geom::{MoveId, Result};
use crate::machine::Machine;
use crate::segment::Segment;
use crate::stock::Stock;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct OptimizeSettings {
    pub min_air_run: f64,
    pub lead_in: f64,
    /// Above the stock.
    pub clearance: f64,
    /// Gap where the rapid down ends and the plunge feed starts.
    pub plunge_gap: f64,
    pub plunge_feed: f64,
}

/// A position inside the program: move and t in 0..1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cursor {
    pub move_id: MoveId,
    pub t: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Replacement {
    /// The same path, as G0. Within one straight move.
    Rapid,
    /// Retract to clear_z, travel, go down.
    Relink { clear_z: f64, plunge_from_z: f64, plunge_feed: f64 },
}

#[derive(Clone, Debug, PartialEq)]
pub struct Edit {
    pub from: Cursor,
    pub to: Cursor,
    pub replacement: Replacement,
}

/// In program order, never overlapping. Empty means change nothing.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Plan {
    pub edits: Vec<Edit>,
}

/// What became of an original line. For the before/after view.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LineFate {
    Kept,
    Split,
    MadeRapid,
    Deleted,
}

pub fn plan(
    program: &Program,
    segments: &[Segment],
    analysis: &Analysis,
    machine: &Machine,
    stock: &Stock,
    settings: &OptimizeSettings,
) -> Result<Plan> {
    todo!()
}

/// One entry per program line.
pub fn line_fates(program: &Program, plan: &Plan) -> Vec<LineFate> {
    todo!()
}
