//! Kept lines after relinks that skipped turns of A: their A words are written
//! those turns less, until a line brings input and output together again.

use std::borrow::Cow;
use std::ops::Range;

use super::line::{number, COORDINATE_DECIMALS};
use super::{NextLine, Writer};
use crate::gcode::{a_line, after_drop_turns, after_return_a, Line, OnA};
use crate::geom::{LineId, Result};

/// The whole turns of A by which the output is behind the input, after relinks
/// that skipped some.
#[derive(Clone, Copy, Default, PartialEq)]
pub(super) struct TurnsBehind {
    /// As the program states A: what its A words are written less.
    pub(super) program: i64,
    /// On the machine. G92 makes up for turns, homing forgets the program.
    pub(super) machine: i64,
}

/// The text with the number at `span`, an A word's, less whole turns. It keeps
/// its number of decimals.
fn with_turns(text: &str, span: Range<usize>, turns: i64) -> String {
    let old = &text[span.clone()];
    let decimals = old.split_once('.').map(|(_, fraction)| fraction.len());
    // The parser has read this number.
    let value = old.parse::<f64>().unwrap_or_default() - 360.0 * turns as f64;
    let mut new = format!("{value:.*}", decimals.unwrap_or(0));
    if decimals == Some(0) {
        new.push('.');
    }
    // Never -0.
    if new.trim_start_matches(['-', '0', '.']).is_empty() {
        new = new.trim_start_matches('-').to_string();
    }
    format!("{}{new}{}", &text[..span.start], &text[span.end..])
}

impl Writer<'_> {
    /// The text of a kept line with its A word less the skipped turns. Also
    /// follows what the line does to them.
    pub(super) fn turned<'l>(&mut self, line: &'l Line) -> Result<Cow<'l, str>> {
        let text = line.text.as_str();
        let a = a_line(text, &self.machine.dialect);
        self.ended = a.ends_program;
        let behind = self.output.behind.program;
        match a.on_a {
            OnA::Returns => self.return_a(line)?,
            OnA::DropsTurns => self.drop_turns(line.id),
            OnA::Renames => self.output.behind.program = 0,
            OnA::Homes => {
                // Input and output are now at the same place on the machine.
                self.output.behind.program -= self.output.behind.machine;
                self.output.behind.machine = 0;
            }
            // Only an A in G90 is a place, which is turns off.
            OnA::MovesTo(number) if line.state_after.absolute && behind != 0 => {
                return self.with_a_turned(line, number);
            }
            OnA::MovesTo(_) | OnA::Untouched => {}
        }
        Ok(Cow::Borrowed(text))
    }

    /// The line with the number at `span`, its A word's, less the skipped turns.
    fn with_a_turned<'l>(&self, line: &'l Line, span: Range<usize>) -> Result<Cow<'l, str>> {
        let text = line.text.as_str();
        let turned = with_turns(text, span, self.output.behind.program);
        let length = |written: &str| written.trim_end_matches(['\r', '\n']).len();
        let limit = self.machine.dialect.max_line_length.unwrap_or(usize::MAX);
        if length(&turned) > limit && length(&turned) > length(text) {
            return self.too_long(line.id);
        }
        Ok(Cow::Owned(turned))
    }

    /// The return_a line turns A by what is left of it, sign kept. With turns
    /// skipped, what is left here can have the other sign, and the machine
    /// would turn the other way round. Then a G0 goes the input's way first,
    /// and the line finds nothing left to turn. Input and output are 0 turns
    /// apart after it.
    fn return_a(&mut self, line: &Line) -> Result<()> {
        let skipped = self.output.behind;
        self.output.behind = TurnsBehind::default();
        let Some(previous) = (line.id as usize).checked_sub(1) else {
            return Ok(());
        };
        let before = &self.program.lines[previous].state_after;
        // Where A is unknown it has been homed, see Program::keeps_turns.
        let Some(seen) = before.position[3].map(|a| a - before.shift[3]) else {
            return Ok(());
        };
        // What the output's A is, and whether what is left of it goes the same
        // way as what is left of the input's.
        let ours = seen - 360.0 * skipped.program as f64;
        let way = after_return_a(seen);
        if (after_return_a(ours) - way).abs() < 1.0 {
            return Ok(());
        }
        self.set_source(line.id);
        self.begin_wrap()?;
        let to = number(ours - way, COORDINATE_DECIMALS);
        self.push_words(&["G0".to_string(), format!("A{to}")])?;
        self.end_wrap()?;
        self.restore(before, NextLine::MayRelyOnMotion)
    }

    /// The drop_turns line leaves less of each A, so they are fewer turns apart.
    fn drop_turns(&mut self, line: LineId) {
        // Where A is unknown it is where it was last known, or else both are
        // homed and not apart, see Program::keeps_turns.
        let before = self.program.lines[..line as usize].iter().rev();
        let last_known = before
            .map(|earlier| &earlier.state_after)
            .find_map(|state| state.position[3].map(|a| a - state.shift[3]));
        let Some(seen) = last_known else {
            return;
        };
        let skipped_degrees = 360.0 * self.output.behind.program as f64;
        let apart = after_drop_turns(seen) - after_drop_turns(seen - skipped_degrees);
        let left = (apart / 360.0).round() as i64;
        // The controller forgets as many on the machine as in the program.
        self.output.behind.machine -= self.output.behind.program - left;
        self.output.behind.program = left;
    }
}
