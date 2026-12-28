//! Text -> Program: every original line plus the decoded moves.

use std::collections::BTreeSet;
use std::ops::Range;

use crate::geom::{Axes, Error, LineId, MoveId, Result, Vec3};

mod arc;
mod block;
mod dialect;
mod interpreter;

use block::{a_number, without_bom, Block, DropTurns, Words, G92};
pub use dialect::{Dialect, Feed, Firmware};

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
    /// Of a G0 the speed it was given, see Firmware::own_rapid_feed. None for a G0 at the machine's own.
    pub feed: Option<Feed>,
    /// T number in the spindle.
    pub tool: u32,
    /// Axes the line states in G90. Their position is certain afterwards.
    pub stated: [bool; 4],
    /// Axes whose position was certain when the move started, see section 6.1.
    pub certain: [bool; 4],
    /// Whether the line has its own G0-G3, or relies on the one in effect.
    pub states_motion: bool,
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
    /// Always mm/min, also when the file is in inches. None in G93.
    pub feed: Option<f64>,
    /// The F number as written, for moves where it means degrees/min. It was
    /// written in inches when it differs from `feed`.
    pub written_feed: Option<f64>,
    /// The speed of G0, where it has one of its own: mm/min, and as written.
    /// None before the program sets it, see Firmware::own_rapid_feed.
    pub rapid_feed: Option<f64>,
    pub written_rapid_feed: Option<f64>,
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

impl std::fmt::Display for Warning {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        Error { message: self.message.clone(), line: self.line }.fmt(f)
    }
}

/// Joining the text of all lines gives back the input exactly.
#[derive(Clone, Debug, PartialEq)]
pub struct Program {
    pub lines: Vec<Line>,
    pub moves: Vec<Move>,
    pub warnings: Vec<Warning>,
    /// The optimizer may not skip turns of A in this program, see
    /// clarified_architecture.txt section 6.2.1.
    pub keeps_turns: bool,
    /// The highest Z stated in G90 by a line that is no move, as the machine
    /// came from an unknown place.
    pub unmoved_z: Option<f64>,
    /// The highest speed that the program gives G0.
    pub(crate) fastest_rapid: Option<f64>,
}

pub fn parse(text: &str, start: Axes, dialect: &Dialect) -> Result<Program> {
    let [drop_turns, return_a] = dialect.commands()?;
    interpreter::run(text, start, drop_turns, return_a, dialect.firmware)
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

    /// The lowest and highest of each axis along the way.
    pub fn extent(&self) -> [[f64; 2]; 4] {
        let mut extent: [[f64; 2]; 4] = std::array::from_fn(|k| {
            [self.start[k].min(self.end[k]), self.start[k].max(self.end[k])]
        });
        if let Motion::Arc { plane, center, sweep } = self.motion {
            let [u, v, _] = plane_axes(plane);
            let from = (self.start[v] - center[v]).atan2(self.start[u] - center[u]).to_degrees();
            // Where the arc is farthest along an axis: every quarter of a turn.
            let (low, high) = (from.min(from + sweep), from.max(from + sweep));
            let mut quarter = (low / 90.0).ceil();
            while quarter * 90.0 <= high {
                let at = self.at((quarter * 90.0 - from) / sweep);
                for k in [u, v] {
                    extent[k] = [extent[k][0].min(at[k]), extent[k][1].max(at[k])];
                }
                quarter += 1.0;
            }
        }
        extent
    }

    /// XYZ path length in mm.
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

    /// True if any move starts or ends with A away from 0.
    pub fn rotates(&self) -> bool {
        let tilted = |p: &Axes| p[3].abs() > SAME;
        self.moves
            .iter()
            .any(|m| tilted(&m.start) || tilted(&m.end))
    }

    /// The first line with an A word, whatever the line does with it.
    pub(crate) fn first_a_word(&self) -> Option<LineId> {
        // Reading the words takes a while, so only of lines with such a letter.
        let has_a = |line: &&Line| {
            if !line.text.bytes().any(|b| b.eq_ignore_ascii_case(&b'a')) {
                return false;
            }
            Words::read(without_bom(&line.text)).is_ok_and(|(words, _)| words.has(b'A'))
        };
        self.lines.iter().find(has_a).map(|line| line.id)
    }
}

/// What a line means for the whole turns that emit takes off A words.
#[derive(Default)]
pub(crate) struct ALine {
    /// It is the machine's drop_turns line.
    pub(crate) drops_turns: bool,
    /// It is the machine's return_a line.
    pub(crate) returns: bool,
    /// G92 with A.
    pub(crate) renames: bool,
    /// G28, G30 or G53 that moves A.
    pub(crate) homes: bool,
    /// Where the number of an A word that says where to move is.
    pub(crate) target: Option<Range<usize>>,
    /// M2 or M30.
    pub(crate) ends: bool,
    /// M6 or an unknown M code, which may move A.
    pub(crate) loses: bool,
}

/// Reads a line that the parser has accepted. `dialect` is the one it parsed
/// with.
pub(crate) fn a_line(text: &str, dialect: &Dialect) -> ALine {
    let code = without_bom(text);
    let is = |setting: &Option<String>| {
        let command = setting.as_deref().and_then(|s| DropTurns::read(s).ok());
        command.is_some_and(|c| c.matches(code).is_some())
    };
    let (drops_turns, returns) = (is(&dialect.drop_turns), is(&dialect.return_a));
    if drops_turns || returns {
        return ALine { drops_turns, returns, ..ALine::default() };
    }
    // Only after the program's end can there be a line that it cannot read.
    let Ok(block) = Block::read(code) else {
        return ALine::default();
    };
    let a = block.axes[3].is_some();
    let bom = text.len() - code.len();
    ALine {
        drops_turns: false,
        returns: false,
        renames: a && matches!(block.g92, Some(G92::Set)),
        // G53 without axis words moves nothing, G28 and G30 then move all.
        homes: block.home && (a || (!block.machine_coords && !block.has_axes())),
        target: a_number(code)
            .filter(|_| block.axes_are_targets())
            .map(|span| span.start + bom..span.end + bom),
        ends: block.ends_program,
        loses: block.change_tool || block.unknown_m.is_some(),
    }
}

/// What the drop_turns line leaves of an A that the program sees as `seen`.
pub(crate) fn after_drop_turns(seen: f64) -> f64 {
    // Sums and shifts leave a value a hair off, which at a whole turn would
    // change what is left.
    let rounded = (seen * 1e6).round() / 1e6;
    if rounded.abs() > 360.0 {
        rounded % 360.0
    } else {
        seen
    }
}

/// What the return_a line leaves of an A that the program sees as `seen`, and
/// turns back from to zero.
pub(crate) fn after_return_a(seen: f64) -> f64 {
    ((seen * 1e6).round() / 1e6) % 360.0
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

/// The modes that later lines rely on. The parser and the writer both follow
/// them, and must agree on what a line does.
pub(crate) struct Modes {
    /// None before the first G0-G3 and after G80.
    pub(crate) motion: Option<u8>,
    pub(crate) plane: Plane,
    pub(crate) absolute: bool,
    pub(crate) inverse_time: bool,
    /// As written. Stays unset in G93.
    pub(crate) feed: Option<f64>,
    /// As written, of G0 where that has its own.
    pub(crate) rapid_feed: Option<f64>,
}

impl Modes {
    /// Updates the modes with what one line says. A mode that the line does not
    /// mention stays as it was.
    fn apply(&mut self, block: &Block, own_rapid_feed: bool) {
        self.plane = block.plane.unwrap_or(self.plane);
        self.absolute = block.absolute.unwrap_or(self.absolute);

        // F means 1/minutes in G93 and a speed in G94, so an F from before the
        // change says nothing any more.
        if block.inverse_time.is_some_and(|inverse| inverse != self.inverse_time) {
            self.inverse_time = !self.inverse_time;
            self.feed = None;
        }

        // G80 ends the motion mode. A G0-G3 sets it, also on the same line.
        if block.cancel_motion {
            self.motion = None;
        }
        self.motion = block.motion.or(self.motion);

        // Smoothieware and the community firmware read a line that has an F,
        // but no G0-G3 and no axis, as G1.
        let only_sets_feed = block.motion.is_none() && !block.has_axes();
        if own_rapid_feed && block.feed.is_some() && only_sets_feed {
            self.motion = Some(1);
        }

        // Where G0 has a feed of its own, F on a G0 sets that one. Everywhere
        // else F is the feed of G1-G3. In G93 it counts for its own line only,
        // so it is not remembered.
        if own_rapid_feed && self.motion == Some(0) {
            self.rapid_feed = block.feed.or(self.rapid_feed);
        } else if !self.inverse_time {
            self.feed = block.feed.or(self.feed);
        }
    }

    /// Takes in a line that the parser has accepted. Only after the program's
    /// end can there be one that it cannot read, and nothing depends on those.
    pub(crate) fn read(&mut self, text: &str, own_rapid_feed: bool) {
        if let Ok(block) = Block::read(without_bom(text)) {
            self.apply(&block, own_rapid_feed);
        }
    }
}
