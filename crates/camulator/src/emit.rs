//! Program + edit plan -> gcode text.
//!
//! The writer goes through the input lines. A line without an edit is kept, as it
//! is or nearly. The lines of an edit are replaced by new ones, after which the
//! writer restores the modes that they had set. All along it follows what the
//! controller that reads the output remembers (Writer::modes), so that every
//! line it writes or keeps means what it should.
//!
//! For example, where the plan makes "G1 X30 F500" rapid from X23.5 on:
//!
//! ```text
//! input            output
//! G1 X30 F500      G1 X23.5 F500    the part that is kept (edits.rs)
//!                  G0 X30           the new line (motion.rs)
//! G1 X-20          ...              G1 is restored if needed (restore.rs)
//! ```
//!
//! The parts: check.rs refuses a plan that does not fit the program, line.rs
//! makes the text of single lines, turns.rs rewrites A words of kept lines.

use std::borrow::Cow;

use crate::gcode::{a_line, Line, LineContent, Modes, Move, OnA, Plane, Program};
use crate::geom::{Axes, AxisSet, Error, LineId, MoveId, Result};
use crate::machine::Machine;
use crate::optimize::{Cursor, Plan};

mod check;
mod edits;
mod line;
mod motion;
mod restore;
mod turns;

use check::check_plan;
use line::{ending, fitted, number, with_code, MotionLine};
use turns::TurnsBehind;

struct Writer<'a> {
    program: &'a Program,
    machine: &'a Machine,

    // The text so far.
    out: String,
    newline: &'static str,
    /// The input line that new lines replace.
    source: LineId,

    // What the controller that reads `out` remembers, as far as it matters.
    /// No motion mode also after a line with only an F, which is a G1 to some.
    modes: Modes,
    /// A G90 has been written into a G91 section, for new lines, which are
    /// absolute. G91 follows them.
    wrapped: bool,

    // Where `out` differs from the input, because of the edits so far.
    /// The turns of A that relinks have skipped.
    behind: TurnsBehind,
    /// M2 or M30 has been kept while A words were rewritten.
    ended: bool,
    /// Where new lines that lost decimals have left the machine, less where the
    /// program is.
    drift: Axes,
    /// The last new move, with the turns taken off.
    last: MotionLine,
    /// The last move whose stated axes have been written.
    stated_written: Option<MoveId>,
}

/// What the line after new ones asks of the motion mode.
enum NextLine {
    /// It has its own G0-G3, so none needs to be restored.
    StatesMotion,
    /// It may be a bare "X20".
    MayRelyOnMotion,
}

const NONE: AxisSet = AxisSet::NONE;

/// The program with the plan's edits, as text. An empty plan returns the input
/// byte for byte. Otherwise the program must be in mm. Coordinates are written
/// with the G92 shift that applies at that line.
pub fn emit(program: &Program, plan: &Plan, machine: &Machine) -> Result<String> {
    if plan.edits.is_empty() {
        return Ok(program.lines.iter().map(|line| line.text.as_str()).collect());
    }
    check_plan(program, plan, machine)?;
    let mut writer = Writer::new(program, machine);
    let line_of = |c: Cursor| program.moves[c.move_id as usize].line as usize;
    // The first input line that is not written yet.
    let mut next = 0;
    let mut edits = plan.edits.as_slice();
    while !edits.is_empty() {
        // Edits on the same or consecutive lines are written together, so that
        // modes are restored once, after the last.
        let mut count = 1;
        while count < edits.len() && line_of(edits[count].from) <= line_of(edits[count - 1].to) + 1 {
            count += 1;
        }
        let (group, rest) = edits.split_at(count);
        let first = line_of(group[0].from);
        let last = line_of(group[count - 1].to);

        for line in &program.lines[next..first] {
            writer.keep(line)?;
        }
        writer.replace(group)?;

        // A next line with its own G code needs no motion mode from here.
        let states_motion = program.lines.get(last + 1).is_some_and(|line| {
            matches!(line.content, LineContent::Move { id, .. }
                if program.moves[id as usize].states_motion)
        });
        let next_line =
            if states_motion { NextLine::StatesMotion } else { NextLine::MayRelyOnMotion };
        writer.restore(&program.lines[last].state_after, next_line)?;
        next = last + 1;
        edits = rest;
    }
    for line in &program.lines[next..] {
        writer.keep(line)?;
    }
    Ok(writer.finish())
}

impl<'a> Writer<'a> {
    fn new(program: &'a Program, machine: &'a Machine) -> Self {
        let newline = program.lines.first().map_or("", |line| ending(&line.text));
        Writer {
            program,
            machine,
            out: String::new(),
            newline: if newline.is_empty() { "\n" } else { newline },
            source: 0,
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
            ended: false,
            drift: [0.0; 4],
            last: MotionLine::rapid([0.0; 4], [0.0; 4], NONE, None),
            stated_written: None,
        }
    }

    fn finish(mut self) -> String {
        let input_ends_open = self
            .program
            .lines
            .last()
            .is_some_and(|line| ending(&line.text).is_empty());
        if input_ends_open {
            // But not from an empty line, which would be gone without it.
            let last = self.out.len() - ending(&self.out).len();
            if !self.out[..last].ends_with('\n') {
                self.out.truncate(last);
            }
        }
        self.out
    }

    /// Writes an input line that no edit covers. It is changed only where the
    /// edits before it would change what it means.
    fn keep(&mut self, line: &Line) -> Result<()> {
        let skipped = self.behind != TurnsBehind::default() && !self.ended;
        let turned = if skipped {
            self.turned(line)?
        } else {
            Cow::Borrowed(line.text.as_str())
        };
        let written = match self.missing_code(line, &turned) {
            Some(code) => match with_code(&turned, code, self.machine) {
                Some(restored) => Cow::Owned(restored),
                None => return self.too_long(line.id),
            },
            None => turned,
        };
        self.modes.read(&written, self.machine.dialect.firmware.own_rapid_feed());
        self.out.push_str(&written);
        self.follow_ending(line);
        Ok(())
    }

    /// The G code that a kept line relies on and the output does not have in
    /// effect: that of a G2 or G3, which is not restored after new lines.
    fn missing_code(&self, line: &Line, text: &str) -> Option<u8> {
        let LineContent::Move { id, .. } = line.content else {
            return None;
        };
        let m: &Move = &self.program.moves[id as usize];
        let mode = line.state_after.motion;
        let relies = !m.states_motion && self.modes.motion != mode;
        // The return_a line is a move that relies on no motion code.
        let is_return = || matches!(a_line(text, &self.machine.dialect).on_a, OnA::Returns);
        mode.filter(|_| relies && !is_return())
    }

    fn set_source(&mut self, line: LineId) {
        self.source = line;
        self.follow_ending(&self.program.lines[line as usize]);
    }

    /// New lines end like the input line they follow or replace.
    fn follow_ending(&mut self, line: &Line) {
        let ending = ending(&line.text);
        if !ending.is_empty() {
            self.newline = ending;
        }
    }

    /// A feed rate as written.
    fn number(&self, value: f64) -> String {
        number(value, usize::from(self.machine.decimals))
    }

    fn shift(&self) -> Axes {
        self.program.lines[self.source as usize].state_after.shift
    }

    /// New lines state places, so they are written in G90. In a G91 section a
    /// G90 goes before them, and end_wrap goes back.
    fn begin_wrap(&mut self) -> Result<()> {
        if !self.modes.absolute && !self.wrapped {
            self.push_words(&["G90".to_string()])?;
            self.wrapped = true;
        }
        Ok(())
    }

    fn end_wrap(&mut self) -> Result<()> {
        if self.wrapped {
            self.push_words(&["G91".to_string()])?;
            self.wrapped = false;
        }
        Ok(())
    }

    fn push_words(&mut self, words: &[String]) -> Result<()> {
        match fitted(words, self.machine) {
            Some(line) => {
                self.out.push_str(&line);
                self.out.push_str(self.newline);
                Ok(())
            }
            None => self.too_long(self.source),
        }
    }

    fn too_long<T>(&self, line: LineId) -> Result<T> {
        let limit = self.machine.dialect.max_line_length.unwrap_or_default();
        Err(Error::at(
            line,
            format!("a new line would be longer than the machine's limit of {limit} characters"),
        ))
    }
}
