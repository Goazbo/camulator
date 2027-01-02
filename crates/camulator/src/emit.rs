//! Program + edit plan -> gcode text.
//!
//! The writer goes through the input lines and does one of three things: it
//! keeps a line, as it is or nearly (`keep`), it replaces the lines of edits
//! with new ones (`replace`, edits.rs), and then it restores the modes that the
//! replaced lines had set (`restore`). What the output's controller remembers
//! is followed by reading every line as it is written (Writer::output), so that
//! every line written or kept means what it should.
//!
//! For example, where the plan makes "G1 X30 F500" rapid from X24 on:
//!
//! ```text
//! input          output          the output's controller after the line
//! G91            G91             G91, no motion mode yet                kept
//! G1 X30 F500    G90             G90, and a G91 is owed (wrapped)       replaced
//!                G1 X24 F500     G1, F500: the part of the move to keep
//!                G0 X30          G0: the new line
//!                G91             G91, nothing owed
//!                G1              G1, as the next line relies on it      restored
//! X5             X5              G1, G91: it means what it did          kept
//! ```
//!
//! The parts: check.rs refuses a plan that does not fit the program, line.rs
//! makes the text of single lines, motion.rs writes new moves, turns.rs
//! rewrites A words of kept lines, state.rs is where the output has got to.

use std::borrow::Cow;

use crate::gcode::{a_line, Line, LineContent, Move, OnA, Program};
use crate::geom::{Axes, AxisSet, Error, LineId, MoveId, Result};
use crate::machine::Machine;
use crate::optimize::{Cursor, Plan};

mod check;
mod edits;
mod line;
mod motion;
mod restore;
mod state;
mod turns;

use check::check_plan;
use line::{ending, fitted, number, with_code};
use state::OutputState;
use turns::TurnsBehind;

/// Where a line of the output comes from, by the number of an input line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Origin {
    /// This input line, kept: as it was, or nearly.
    Kept(LineId),
    /// A new line, written in place of this input line, or before or after it.
    New(LineId),
}

impl Origin {
    pub fn line(self) -> LineId {
        match self {
            Origin::Kept(line) | Origin::New(line) => line,
        }
    }
}

/// The new program, and one origin for each of its lines. Their input lines
/// never go back, and each is Kept at most once.
pub struct Emitted {
    pub text: String,
    pub origins: Vec<Origin>,
}

struct Writer<'a> {
    program: &'a Program,
    machine: &'a Machine,

    // The text so far.
    out: String,
    /// Of each line in `out`.
    origins: Vec<Origin>,
    newline: &'static str,
    /// The input line that new lines replace.
    source: LineId,

    /// What the lines in `out` add up to.
    output: OutputState,
    /// M2 or M30 has been kept while A words were rewritten.
    ended: bool,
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

const NO_AXES: AxisSet = AxisSet::NONE;

/// The program with the plan's edits, as text. An empty plan returns the input
/// byte for byte. Otherwise the program must be in mm. Coordinates are written
/// with the G92 shift that applies at that line.
pub fn emit(program: &Program, plan: &Plan, machine: &Machine) -> Result<String> {
    Ok(emit_with_origins(program, plan, machine)?.text)
}

/// `emit`, which also tells where each line comes from.
pub fn emit_with_origins(program: &Program, plan: &Plan, machine: &Machine) -> Result<Emitted> {
    if plan.edits.is_empty() {
        let text = program.lines.iter().map(|line| line.text.as_str()).collect();
        let origins = program.lines.iter().map(|line| Origin::Kept(line.id)).collect();
        return Ok(Emitted { text, origins });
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
            origins: Vec::new(),
            newline: if newline.is_empty() { "\n" } else { newline },
            source: 0,
            output: OutputState::new(),
            ended: false,
            stated_written: None,
        }
    }

    fn finish(mut self) -> Emitted {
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
        Emitted { text: self.out, origins: self.origins }
    }

    /// Writes an input line that no edit covers. It is changed only where the
    /// edits before it would change what it means.
    fn keep(&mut self, line: &Line) -> Result<()> {
        let skipped = self.output.behind != TurnsBehind::default() && !self.ended;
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
        self.put(&written, Origin::Kept(line.id));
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
        let relies = !m.states_motion && self.output.modes.motion != mode;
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
        let line_end = ending(&line.text);
        if !line_end.is_empty() {
            self.newline = line_end;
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
        if !self.output.modes.absolute {
            self.push_words(&["G90".to_string()])?;
            self.output.wrapped = true;
        }
        Ok(())
    }

    fn end_wrap(&mut self) -> Result<()> {
        if self.output.wrapped {
            self.push_words(&["G91".to_string()])?;
            self.output.wrapped = false;
        }
        Ok(())
    }

    /// Writes the text of a line, which the output's controller then takes in.
    fn put(&mut self, text: &str, origin: Origin) {
        self.origins.push(origin);
        self.output.modes.read(text, self.machine.dialect.firmware.own_rapid_feed());
        self.out.push_str(text);
    }

    fn push_words(&mut self, words: &[String]) -> Result<()> {
        match fitted(words, self.machine) {
            Some(line) => {
                // Lines of a relink may be kept between new ones: never back
                // before them.
                let before = self.origins.last().map_or(0, |origin| origin.line());
                self.put(&line, Origin::New(self.source.max(before)));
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
