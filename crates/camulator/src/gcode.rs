//! Reads gcode. `parse` turns the text into a `Program`: every line as it was,
//! the moves decoded from them, and what the controller remembers after each
//! line. Also for emit, which writes lines back: the modes that lines rely on
//! and what a line does to the whole turns of A.

use std::collections::BTreeSet;

use crate::geom::{Axes, AxisSet, Error, Interval, LineId, MoveId, Result, Vec3};

mod arc;
mod block;
mod dialect;
mod interpreter;
mod modes;
mod turns;

pub use dialect::{Dialect, Feed, Firmware};
pub(crate) use modes::Modes;
pub(crate) use turns::{a_line, after_drop_turns, after_return_a, OnA};

/// A whole file as the controller would run it. Joining the text of all lines
/// gives back the input exactly.
#[derive(Clone, Debug, PartialEq)]
pub struct Program {
    pub lines: Vec<Line>,
    /// In the order run. A move's id is its index here.
    pub moves: Vec<Move>,
    pub warnings: Vec<Warning>,
    /// The optimizer may not skip turns of A in this program, see
    /// clarified_architecture.txt section 6.2.1.
    pub keeps_turns: bool,
    /// Some line says where A goes. If none does, A stays where the user said.
    pub mentions_a: bool,
    /// The highest Z stated in G90 by a line that is no move, as the machine
    /// came from an unknown place.
    pub unmoved_z: Option<f64>,
    /// The highest speed that the program gives G0.
    pub(crate) fastest_rapid: Option<f64>,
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

/// One motion of the machine, from one line.
#[derive(Clone, Debug, PartialEq)]
pub struct Move {
    pub id: MoveId,
    pub line: LineId,
    pub motion: Motion,
    pub start: Axes,
    pub end: Axes,
    /// None for a G0 that goes as fast as the machine can. Some firmwares let
    /// the program give G0 a speed, see Firmware::own_rapid_feed.
    pub feed: Option<Feed>,
    /// T number in the spindle.
    pub tool: u32,
    /// Axes the line states in G90. Their position is certain afterwards.
    pub stated: AxisSet,
    /// Axes whose position was certain when the move started, see section 6.1.
    pub certain: AxisSet,
    /// Whether the line has its own G0-G3, or relies on the one in effect.
    pub states_motion: bool,
}

/// How the tool gets from the start of a move to its end.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Motion {
    /// G0: as fast as the machine can.
    Rapid,
    /// G1: straight, at the feed.
    Linear,
    /// G2 or G3. Center is absolute. `sweep` is signed degrees, positive is
    /// counterclockwise. A helix moves the third axis linearly.
    Arc { plane: Plane, center: Vec3, sweep: f64 },
}

/// The plane that an arc turns in: G17, G18 or G19.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Plane {
    XY,
    ZX,
    YZ,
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
    /// G93: F is 1/minutes and holds for its own line only.
    pub inverse_time: bool,
    /// The F of G1, G2 and G3. None before the first, and in G93.
    pub feed: Option<FWord>,
    /// The F of G0, where it has one of its own. None before the program sets
    /// it, see Firmware::own_rapid_feed.
    pub rapid_feed: Option<FWord>,
    /// Set by T. Not in the spindle until M6.
    pub selected_tool: u32,
    /// Set by M6.
    pub loaded_tool: u32,
    /// Measured from the original program zero, whatever G92 did. None where
    /// it is unknown, such as after G28.
    pub position: [Option<f64>; 4],
    /// Set by G92. A coordinate in the text is the position minus this.
    pub shift: Axes,
}

/// An F word that holds for the lines after it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FWord {
    /// As a speed along XYZ: mm/min, also when the file is in inches.
    pub mm: f64,
    /// The number as written, which is degrees/min for a move of A alone. It
    /// differs from `mm` when written in inches.
    pub written: f64,
}

impl FWord {
    /// An F written in mm.
    pub(crate) fn in_mm(value: f64) -> FWord {
        FWord { mm: value, written: value }
    }
}

/// Something odd in a line that does not stop the program from being read.
#[derive(Clone, Debug, PartialEq)]
pub struct Warning {
    pub line: Option<LineId>,
    pub message: String,
}

/// Reads a whole program. `start` is where the machine is before the first
/// line, `dialect` how its controller reads gcode. Fails at the first line
/// whose effect is not surely understood.
pub fn parse(text: &str, start: Axes, dialect: &Dialect) -> Result<Program> {
    interpreter::run(text, start, dialect.commands()?, dialect.firmware)
}

impl ControllerState {
    /// A length as written, in mm.
    fn mm(&self, written: f64) -> f64 {
        if self.inches {
            written * MM_PER_INCH
        } else {
            written
        }
    }
}

impl LineContent {
    /// A line that air is not joined across, and whose move is never edited.
    pub(crate) fn is_blocking(self) -> bool {
        matches!(
            self,
            LineContent::Barrier
                | LineContent::Move {
                    has_other_commands: true,
                    ..
                }
        )
    }
}

impl std::fmt::Display for Warning {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        Error { message: self.message.clone(), line: self.line }.fmt(f)
    }
}

impl Move {
    /// Where the axes are partway through the move. t is how far along its path,
    /// not time: 0 at the start, 0.5 halfway, 1 at the end. An arc is followed
    /// along its circle; the other axes change evenly.
    pub fn at(&self, t: f64) -> Axes {
        let mut at: Axes = std::array::from_fn(|i| lerp(self.start[i], self.end[i], t));
        if let Motion::Arc {
            plane,
            center,
            sweep,
        } = self.motion
        {
            // The arc turns in the plane of the axes u and v, say X and Y. From the
            // center, the start is du along u and dv along v.
            let [u, v, _] = plane_axes(plane);
            let (du, dv) = (self.start[u] - center[u], self.start[v] - center[v]);
            let angle = dv.atan2(du) + sweep.to_radians() * t;
            // The two radii may differ slightly; blending them ends on `end`.
            let radius = lerp(
                du.hypot(dv),
                (self.end[u] - center[u]).hypot(self.end[v] - center[v]),
                t,
            );
            at[u] = center[u] + radius * angle.cos();
            at[v] = center[v] + radius * angle.sin();
        }
        at
    }

    /// The lowest and highest of each axis along the way: X, Y, Z and A as in
    /// Axes.
    pub fn extent(&self) -> [Interval; 4] {
        let mut extent = std::array::from_fn(|k| Interval::new(self.start[k], self.end[k]));
        if let Motion::Arc { plane, center, sweep } = self.motion {
            let [u, v, _] = plane_axes(plane);
            let from = (self.start[v] - center[v]).atan2(self.start[u] - center[u]).to_degrees();
            // Where the arc is farthest along an axis: every quarter of a turn.
            let angles = Interval::new(from, from + sweep);
            let mut quarter = (angles.low / 90.0).ceil();
            while quarter * 90.0 <= angles.high {
                let at = self.at((quarter * 90.0 - from) / sweep);
                for k in [u, v] {
                    extent[k] = extent[k].include(at[k]);
                }
                quarter += 1.0;
            }
        }
        extent
    }

    /// The lowest and highest of each axis where the move surely goes: the
    /// whole way if its start is certain, else only the end that the line
    /// states, else nothing.
    pub fn surely_goes(&self) -> [Option<Interval>; 4] {
        let extent = self.extent();
        std::array::from_fn(|k| {
            if self.certain[k] {
                Some(extent[k])
            } else {
                self.stated[k].then(|| Interval::new(self.end[k], self.end[k]))
            }
        })
    }

    /// How far X, Y and Z travel, in mm, along the line or arc. Turning A does not
    /// count.
    pub fn path_mm(&self) -> f64 {
        let delta: Axes = std::array::from_fn(|i| self.end[i] - self.start[i]);
        match self.motion {
            Motion::Arc {
                plane,
                center,
                sweep,
            } => {
                let [u, v, w] = plane_axes(plane);
                let radius = |p: &Axes| (p[u] - center[u]).hypot(p[v] - center[v]);
                let mean = (radius(&self.start) + radius(&self.end)) / 2.0;
                (mean * sweep.to_radians()).hypot(delta[w])
            }
            Motion::Rapid | Motion::Linear => delta[0].hypot(delta[1]).hypot(delta[2]),
        }
    }
}

impl Program {
    /// Whether the machine is surely where the program says when this move
    /// starts. An A that the program never mentions is where the user said.
    pub(crate) fn starts_certain(&self, m: &Move) -> bool {
        m.certain.has_xyz() && (m.certain[3] || !self.mentions_a)
    }

    /// The feed of a new G0 where the line `line` is. None while the program has
    /// given G0 no speed.
    pub(crate) fn new_rapid(&self, line: LineId) -> Option<Feed> {
        let known = self.lines.get(line as usize)?.state_after.rapid_feed;
        known.and(self.fastest_rapid).map(Feed::Speed)
    }

    /// Tools with at least one feed move, ascending.
    pub fn tools_used(&self) -> Vec<u32> {
        let tools: BTreeSet<u32> = self
            .moves
            .iter()
            .filter(|m| m.motion != Motion::Rapid)
            .map(|m| m.tool)
            .collect();
        tools.into_iter().collect()
    }
}

const MM_PER_INCH: f64 = 25.4;
/// Positions closer than this differ only by rounding.
const SAME: f64 = 1e-6;
pub(crate) const AXIS_LETTERS: &[u8; 4] = b"XYZA";
pub(crate) const OFFSET_LETTERS: &[u8; 3] = b"IJK";

fn lerp(a: f64, b: f64, t: f64) -> f64 {
    a * (1.0 - t) + b * t
}

/// The two in-plane axes and the normal, ordered so that a counterclockwise
/// turn takes the first toward the second.
pub(crate) fn plane_axes(plane: Plane) -> [usize; 3] {
    match plane {
        Plane::XY => [0, 1, 2],
        Plane::ZX => [2, 0, 1],
        Plane::YZ => [1, 2, 0],
    }
}
