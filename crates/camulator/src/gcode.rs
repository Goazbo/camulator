//! Text -> Program: every original line plus the decoded moves.

use crate::geom::{Axes, LineId, MoveId, Result, Vec3};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Plane {
    XY,
    ZX,
    YZ,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Motion {
    Rapid,
    Linear,
    /// Center is absolute. `sweep` is signed degrees, positive is
    /// counterclockwise. A helix moves the third axis linearly.
    Arc { plane: Plane, center: Vec3, sweep: f64 },
}

#[derive(Clone, Debug, PartialEq)]
pub struct Move {
    pub id: MoveId,
    pub line: LineId,
    pub motion: Motion,
    pub start: Axes,
    pub end: Axes,
    /// mm/min, or degrees/min when only rotary axes move. None for G0.
    pub feed: Option<f64>,
    /// T number in the spindle.
    pub tool: u32,
}

/// What the controller remembers at a point in the program. The emitter
/// compares two of these to know what it must restore after an edit.
#[derive(Clone, Debug, PartialEq)]
pub struct ControllerState {
    /// The G number a bare "X20" would use: 0, 1, 2 or 3. None before the
    /// first one.
    pub motion: Option<u8>,
    pub plane: Plane,
    pub absolute: bool,
    pub inches: bool,
    /// Always mm/min, also when the file is in inches.
    pub feed: Option<f64>,
    /// Set by T. Not in the spindle until M6.
    pub selected_tool: u32,
    /// Set by M6.
    pub loaded_tool: u32,
    /// None where the position is unknown, such as after G28.
    pub position: [Option<f64>; 6],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LineContent {
    /// With `has_other_commands`, as in "G1 X10 M5", the line is never edited
    /// and air is never joined across it.
    Move { id: MoveId, has_other_commands: bool },
    /// Comment or blank.
    Passive,
    /// Only sets modes or F.
    ModeOnly,
    /// Anything else. Air is never joined across it.
    Barrier,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Line {
    pub id: LineId,
    /// Exact text including its line ending.
    pub text: String,
    pub content: LineContent,
    /// What the controller remembers once this line has run.
    pub state_after: ControllerState,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Warning {
    pub line: Option<LineId>,
    pub message: String,
}

/// Joining the text of all lines gives back the input exactly.
#[derive(Clone, Debug, PartialEq)]
pub struct Program {
    pub lines: Vec<Line>,
    pub moves: Vec<Move>,
    pub warnings: Vec<Warning>,
}

pub fn parse(text: &str, start: Axes) -> Result<Program> {
    todo!()
}

impl Move {
    /// Axis values at t in 0..1, along the line or arc.
    pub fn at(&self, t: f64) -> Axes {
        todo!()
    }

    /// XYZ path length in mm.
    pub fn path_mm(&self) -> f64 {
        todo!()
    }
}

impl Program {
    /// Tools with at least one feed move, ascending.
    pub fn tools_used(&self) -> Vec<u32> {
        todo!()
    }

    /// True if any move starts or ends with a rotary axis away from 0.
    pub fn rotates(&self) -> bool {
        todo!()
    }
}
