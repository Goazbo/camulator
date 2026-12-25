//! Program -> segments of about 1 mm, each with its poses.

use crate::gcode::Program;
use crate::geom::{Axes, LineId, MoveId, Pose, Result, SegmentId};
use crate::machine::Machine;
use crate::stock::Stock;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Path {
    /// Constant tool direction, straight in the stock frame.
    Straight { start: Pose, end: Pose },
    /// Exact poses at t = 0, 1/4, 1/2, 3/4, 1.
    Curved([Pose; 5]),
}

#[derive(Clone, Debug, PartialEq)]
pub struct Segment {
    pub id: SegmentId,
    pub move_id: MoveId,
    pub line: LineId,
    /// The part of the move it covers, 0..1.
    pub t0: f64,
    pub t1: f64,
    pub start: Axes,
    pub end: Axes,
    pub path: Path,
    pub rapid: bool,
    pub tool: u32,
    /// Travel relative to the stock, see section 3.1.
    pub length: f64,
    pub minutes: f64,
}

/// Each move is split into equal sections no longer than `granularity`.
pub fn split(program: &Program, machine: &Machine, stock: &Stock, granularity: f64) -> Result<Vec<Segment>> {
    todo!()
}

impl Path {
    /// The fitted curve at t in 0..1. The direction is normalized.
    pub fn at(&self, t: f64) -> Pose {
        todo!()
    }
}
