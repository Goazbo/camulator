//! What has become of the output so far: what the controller that reads it
//! remembers, and where its machine is, as far as that can differ from the
//! input.

use super::line::MotionLine;
use super::turns::TurnsBehind;
use crate::gcode::{Modes, Plane, AXIS_LETTERS};
use crate::geom::{Axes, AxisSet};

/// A position off by no more than this on each axis is the same to the parser,
/// whose limit is 1e-6 over two axes. 6 decimals always keep within it.
const SAME_PLACE: f64 = 6e-7;

pub(super) struct OutputState {
    /// Follows every line as it is written, new or kept. No motion mode also
    /// after a line with only an F, which is a G1 to some.
    pub(super) modes: Modes,
    /// A G90 has been written into a G91 section, for new lines, which are
    /// absolute. G91 follows them.
    pub(super) wrapped: bool,
    /// The turns of A that relinks have skipped.
    pub(super) behind: TurnsBehind,
    /// Where new lines that lost decimals have left the machine, less where the
    /// program is.
    drift: Axes,
    /// The last new move, with the turns taken off.
    pub(super) last: MotionLine,
}

impl OutputState {
    /// Before the first line.
    pub(super) fn new() -> Self {
        OutputState {
            modes: Modes {
                motion: None,
                plane: Plane::XY,
                absolute: true,
                inverse_time: false,
                feed: None,
                rapid_feed: None,
            },
            wrapped: false,
            behind: TurnsBehind::default(),
            drift: [0.0; 4],
            last: MotionLine::rapid([0.0; 4], [0.0; 4], AxisSet::NONE, None),
        }
    }

    /// Takes in a new move, written with these words, or with none at all. An
    /// axis with a word is as far off as the word is rounded. One without stays
    /// where it was, although the program may go a hair further.
    pub(super) fn follow(&mut self, line: MotionLine, words: &[String], shift: Axes) {
        for (k, &letter) in AXIS_LETTERS.iter().enumerate() {
            let written = words.iter().find_map(|w| w.strip_prefix(char::from(letter)));
            // Our own numbers always read back.
            self.drift[k] = match written.and_then(|text| text.parse::<f64>().ok()) {
                Some(value) => value - (line.to[k] - shift[k]),
                None => self.drift[k] + line.from[k] - line.to[k],
            };
        }
        self.last = line;
    }

    /// The axes that are not where the program is.
    pub(super) fn drifted(&self) -> Vec<usize> {
        (0..4).filter(|&k| self.drift[k].abs() > SAME_PLACE).collect()
    }

    /// Lines have been written that took the drifted axes where they belong.
    pub(super) fn arrived(&mut self) {
        self.drift = [0.0; 4];
    }
}
