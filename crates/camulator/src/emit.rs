//! Program + edit plan -> gcode text.
//!
//! The writer follows what the controller reading the output remembers, so that
//! every line it writes or keeps means what it should.

use std::borrow::Cow;
use std::ops::Range;

use crate::gcode::{
    a_line, after_drop_turns, after_return_a, plane_axes, ControllerState, Feed, Line, LineContent,
    Modes, Motion, Move, OnA, Plane, Program, AXIS_LETTERS,
};
use crate::geom::{Axes, Error, LineId, MoveId, Result};
use crate::machine::Machine;
use crate::optimize::{relink_path, Cursor, Edit, Plan, Replacement};

mod check;
mod line;

use check::check_plan;
use line::{
    ending, fitted, inverse_time, number, plane_code, with_code, MotionLine, COORDINATE_DECIMALS,
};

/// An empty plan returns the input byte for byte. Otherwise the program must be
/// in mm. Coordinates are written with the G92 shift that applies at that line.
pub fn emit(program: &Program, plan: &Plan, machine: &Machine) -> Result<String> {
    if plan.edits.is_empty() {
        return Ok(program.lines.iter().map(|line| line.text.as_str()).collect());
    }
    check_plan(program, plan, machine)?;
    let mut writer = Writer::new(program, machine);
    let mut next = 0;
    let mut edits = plan.edits.as_slice();
    while !edits.is_empty() {
        // Edits on the same or consecutive lines are written together, so that
        // modes are restored once, after the last.
        let line_of = |c: Cursor| program.moves[c.move_id as usize].line as usize;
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
        writer.restore(&program.lines[last].state_after, states_motion)?;
        next = last + 1;
        edits = rest;
    }
    for line in &program.lines[next..] {
        writer.keep(line)?;
    }
    Ok(writer.finish())
}

const NONE: [bool; 4] = [false; 4];

/// The community Makera firmware cuts an arc into pieces that are at most this
/// far off it, mm, and runs one shorter than such a piece at speed 0 in G93.
const ARC_ERROR: f64 = 0.002;

/// Whether that share of the arc is shorter than a piece, so that its chord is
/// within ARC_ERROR of it.
fn too_short_an_arc(m: &Move, share: f64) -> bool {
    let Motion::Arc { plane, center, .. } = m.motion else {
        return false;
    };
    let [u, v, _] = plane_axes(plane);
    let radius = (m.start[u] - center[u]).hypot(m.start[v] - center[v]);
    let piece = 2.0 * (ARC_ERROR * (2.0 * radius - ARC_ERROR)).max(0.0).sqrt();
    m.path_mm() * share < 1.01 * piece
}

/// Of each line that states drifted axes in G93: too short to matter, yet not
/// so fast that F would be unusable.
const CORRECTION_MINUTES: f64 = 1e-6;

/// A position off by no more than this on each axis is the same to the parser,
/// whose limit is 1e-6 over two axes. 6 decimals always keep within it.
const SAME_PLACE: f64 = 6e-7;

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

struct Writer<'a> {
    program: &'a Program,
    machine: &'a Machine,
    out: String,
    /// Of the controller that reads the output. No motion mode also after a line
    /// with only an F, which is a G1 to some.
    modes: Modes,
    /// The input line that new lines replace.
    source: LineId,
    newline: &'static str,
    /// A G90 has been written into a G91 section.
    wrapped: bool,
    /// The last move whose stated axes have been written.
    stated_written: Option<MoveId>,
    turns: Turns,
    /// M2 or M30 has been kept while A words were rewritten.
    ended: bool,
    /// Where new lines that lost decimals have left the machine, less where the
    /// program is.
    drift: Axes,
    /// The last new move, with the turns taken off.
    last: MotionLine,
}

/// The whole turns of A by which the output is behind the input, after relinks
/// that skipped some.
#[derive(Clone, Copy, Default, PartialEq)]
struct Turns {
    /// As the program states A: what its A words are written less.
    program: i64,
    /// On the machine. G92 makes up for turns, homing forgets the program.
    machine: i64,
}

impl<'a> Writer<'a> {
    fn new(program: &'a Program, machine: &'a Machine) -> Self {
        let newline = program.lines.first().map_or("", |line| ending(&line.text));
        Writer {
            program,
            machine,
            out: String::new(),
            modes: Modes {
                motion: None,
                plane: Plane::XY,
                absolute: true,
                inverse_time: false,
                feed: None,
                rapid_feed: None,
            },
            source: 0,
            newline: if newline.is_empty() { "\n" } else { newline },
            wrapped: false,
            stated_written: None,
            turns: Turns::default(),
            ended: false,
            drift: [0.0; 4],
            last: MotionLine::rapid([0.0; 4], [0.0; 4], NONE, None),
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

    // ------------------------------------------------------------ kept lines

    fn keep(&mut self, line: &Line) -> Result<()> {
        let mut text = Cow::Borrowed(line.text.as_str());
        let m = match line.content {
            LineContent::Move { id, .. } => Some(&self.program.moves[id as usize]),
            _ => None,
        };
        if self.turns != Turns::default() && !self.ended {
            text = self.turned(line)?;
        }
        if let Some(m) = m {
            let mode = line.state_after.motion;
            // The line relies on a G2 or G3 that was not restored. The return_a
            // line is a move that relies on no motion code.
            let relies = !m.states_motion && self.modes.motion != mode;
            let is_return =
                || matches!(a_line(&text, &self.machine.dialect).on_a, OnA::Returns);
            if let Some(code) = mode.filter(|_| relies && !is_return()) {
                let Some(restored) = with_code(&text, code, self.machine) else {
                    return self.too_long(line.id);
                };
                text = Cow::Owned(restored);
            }
        }
        self.modes.read(&text, self.machine.dialect.firmware.own_rapid_feed());
        self.out.push_str(&text);
        self.follow_ending(line);
        Ok(())
    }

    /// The text of a kept line with its A word less the skipped turns. Also
    /// follows what the line does to them.
    fn turned<'l>(&mut self, line: &'l Line) -> Result<Cow<'l, str>> {
        let text = line.text.as_str();
        let a = a_line(text, &self.machine.dialect);
        self.ended = a.ends_program;
        match a.on_a {
            OnA::Returns => self.return_a(line)?,
            OnA::DropsTurns => self.drop_turns(line.id),
            OnA::Renames => self.turns.program = 0,
            OnA::Homes => {
                // Input and output are now at the same place on the machine.
                self.turns.program -= self.turns.machine;
                self.turns.machine = 0;
            }
            // Only an A in G90 is a place, which is turns off.
            OnA::MovesTo(number) if line.state_after.absolute && self.turns.program != 0 => {
                return self.with_a_turned(line, number);
            }
            OnA::MovesTo(_) | OnA::Untouched => {}
        }
        Ok(Cow::Borrowed(text))
    }

    /// The line with the number at `span`, its A word's, less the skipped turns.
    fn with_a_turned<'l>(&self, line: &'l Line, span: Range<usize>) -> Result<Cow<'l, str>> {
        let text = line.text.as_str();
        let turned = with_turns(text, span, self.turns.program);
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
        let skipped = std::mem::take(&mut self.turns);
        let Some(previous) = (line.id as usize).checked_sub(1) else {
            return Ok(());
        };
        let before = &self.program.lines[previous].state_after;
        // Where A is unknown it has been homed, see Program::keeps_turns.
        let Some(seen) = before.position[3].map(|a| a - before.shift[3]) else {
            return Ok(());
        };
        let ours = seen - 360.0 * skipped.program as f64;
        let way = after_return_a(seen);
        if (after_return_a(ours) - way).abs() < 1.0 {
            return Ok(());
        }
        self.set_source(line.id);
        self.begin_wrap()?;
        let to = number(ours - way, COORDINATE_DECIMALS);
        self.push_words(&["G0".to_string(), format!("A{to}")])?;
        self.modes.motion = Some(0);
        self.end_wrap()?;
        self.restore(before, false)
    }

    /// The drop_turns line leaves less of each A, so they are fewer turns apart.
    fn drop_turns(&mut self, line: LineId) {
        // Where A is unknown it is where it was last known, or else both are
        // homed and not apart, see Program::keeps_turns.
        let before = self.program.lines[..line as usize].iter().rev();
        let seen = before
            .map(|earlier| &earlier.state_after)
            .find_map(|state| state.position[3].map(|a| a - state.shift[3]));
        let Some(seen) = seen else {
            return;
        };
        let behind = 360.0 * self.turns.program as f64;
        let apart = after_drop_turns(seen) - after_drop_turns(seen - behind);
        let left = (apart / 360.0).round() as i64;
        // The controller forgets as many on the machine as in the program.
        self.turns.machine -= self.turns.program - left;
        self.turns.program = left;
    }

    // ------------------------------------------------------------ edits

    /// Writes the lines of a group of edits with no line between them.
    fn replace(&mut self, group: &[Edit]) -> Result<()> {
        let program = self.program;
        let mut done: Option<Cursor> = None;
        for edit in group {
            let first = &program.moves[edit.from.move_id as usize];
            let last = &program.moves[edit.to.move_id as usize];
            if let Some(end) = done.filter(|c| c.move_id != first.id && c.t < 1.0) {
                self.piece(&program.moves[end.move_id as usize], end.t, 1.0)?;
            }
            let kept_from = done.filter(|c| c.move_id == first.id).map_or(0.0, |c| c.t);
            if edit.from.t > kept_from {
                self.piece(first, kept_from, edit.from.t)?;
            }
            self.replacement(edit, first, last)?;
            for line in &program.lines[first.line as usize..=last.line as usize] {
                if !matches!(line.content, LineContent::Move { .. }) {
                    self.end_wrap()?;
                    if line.content == LineContent::ModeOnly {
                        self.feed_mode_before(line)?;
                    }
                    self.keep(line)?;
                }
            }
            done = Some(edit.to);
        }
        if let Some(end) = done.filter(|c| c.t < 1.0) {
            self.piece(&program.moves[end.move_id as usize], end.t, 1.0)?;
        }
        self.arrive()?;
        self.end_wrap()
    }

    fn replacement(&mut self, edit: &Edit, first: &Move, last: &Move) -> Result<()> {
        self.set_source(first.line);
        let (start, end) = (first.at(edit.from.t), last.at(edit.to.t));
        match edit.replacement {
            Replacement::Rapid => {
                let stated = self.stated_of(first);
                let speed = self.program.new_rapid(first.line);
                if self.motion_line(MotionLine::rapid(start, end, stated, speed))? {
                    self.stated_written = Some(first.id);
                }
            }
            Replacement::Slow { feed } => {
                self.part(first, edit.from.t, edit.to.t, Some(feed))?;
            }
            Replacement::Relink {
                clear_z,
                plunge_from_z,
                plunge_feed,
                turns,
            } => {
                let replaced = &self.program.moves[first.id as usize..=last.id as usize];
                let stated: [bool; 4] =
                    std::array::from_fn(|k| replaced.iter().any(|m| m.stated[k]));
                let [up, over, down, turned] =
                    relink_path(start, end, turns, clear_z, plunge_from_z);
                let only_z = [false, false, stated[2], false];
                let but_z = [stated[0], stated[1], false, stated[3]];
                let speed = self.program.new_rapid(first.line);
                self.motion_line(MotionLine::rapid(start, up, only_z, speed))?;
                self.motion_line(MotionLine::rapid(up, over, but_z, speed))?;
                self.motion_line(MotionLine::rapid(over, down, NONE, speed))?;
                self.motion_line(MotionLine {
                    motion: Motion::Linear,
                    from: down,
                    to: turned,
                    stated: NONE,
                    feed: Some(Feed::Speed(plunge_feed)),
                })?;
                self.stated_written = Some(last.id);
                self.turns.program += i64::from(turns);
                self.turns.machine += i64::from(turns);
            }
        }
        Ok(())
    }

    /// The axes the move's line states, unless a new line has had them already.
    fn stated_of(&self, m: &Move) -> [bool; 4] {
        if self.stated_written == Some(m.id) {
            NONE
        } else {
            m.stated
        }
    }

    /// Writes the part of a move from a to b that is kept.
    fn piece(&mut self, m: &Move, a: f64, b: f64) -> Result<()> {
        self.part(m, a, b, self.piece_feed(m, a, b))
    }

    /// Writes the part of a move from a to b along its own path.
    fn part(&mut self, m: &Move, a: f64, b: f64, feed: Option<Feed>) -> Result<()> {
        self.set_source(m.line);
        let (from, to) = (m.at(a), m.at(b));
        let mut motion = m.motion;
        if let Motion::Arc { sweep, .. } = &mut motion {
            *sweep *= b - a;
        }
        let tiny = matches!(feed, Some(Feed::Minutes(_))) && self.machine.dialect.firmware.stalls_on_short_arcs();
        if tiny && too_short_an_arc(m, b - a) {
            motion = Motion::Linear;
        }
        let line = MotionLine {
            motion,
            from,
            to,
            stated: self.stated_of(m),
            feed,
        };
        if self.motion_line(line)? {
            self.stated_written = Some(m.id);
        }
        Ok(())
    }

    /// The feed that lets a piece of a move keep the speed of the whole.
    fn piece_feed(&self, m: &Move, a: f64, b: f64) -> Option<Feed> {
        match m.feed? {
            Feed::Speed(speed) => Some(Feed::Speed(self.machine.piece_speed(m, a, b, speed))),
            Feed::Minutes(minutes) => Some(Feed::Minutes(minutes * (b - a))),
            rapid @ Feed::Rapid(_) => Some(rapid),
        }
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

    /// Writes a move, unless it has no word to say. False if not written.
    fn motion_line(&mut self, mut line: MotionLine) -> Result<bool> {
        let behind = 360.0 * self.turns.program as f64;
        line.from[3] -= behind;
        line.to[3] -= behind;
        let own_f = self.own_f(line.feed)?;
        let (code, words) =
            line.words(self.machine, self.shift(), self.modes.plane, own_f.as_deref());
        self.follow_drift(&line, &words);
        if words.is_empty() {
            return Ok(false);
        }
        if let Motion::Arc { plane, .. } = line.motion {
            if code > 1 {
                self.modes.plane = plane;
            }
        }
        let feed = self.feed_word(line.feed, own_f, code)?;
        self.begin_wrap()?;
        self.modes.motion = Some(code);
        self.push_with_feed(words, feed)?;
        Ok(true)
    }

    /// An axis with a word is as far off as the word is rounded. One without
    /// stays where it was, although the program may go a hair further.
    fn follow_drift(&mut self, line: &MotionLine, words: &[String]) {
        let shift = self.shift();
        for (k, &letter) in AXIS_LETTERS.iter().enumerate() {
            let written = words.iter().find_map(|w| w.strip_prefix(char::from(letter)));
            // Our own numbers always read back.
            self.drift[k] = match written.and_then(|text| text.parse::<f64>().ok()) {
                Some(value) => value - (line.to[k] - shift[k]),
                None => self.drift[k] + line.from[k] - line.to[k],
            };
        }
        self.last = *line;
    }

    /// Lines kept after new ones start where the program is: a circle would not
    /// close, or an arc would have another center. So what new lines lost by
    /// getting fewer decimals is made up with lines of their own.
    fn arrive(&mut self) -> Result<()> {
        let off: Vec<usize> = (0..4).filter(|&k| self.drift[k].abs() > SAME_PLACE).collect();
        if off.is_empty() {
            return Ok(());
        }
        // No arc: for so short a way a straight line serves.
        let code = u8::from(self.last.motion != Motion::Rapid);
        let shift = self.shift();
        let to = self.last.to;
        let words: Vec<String> = off
            .iter()
            .map(|&k| {
                let value = number(to[k] - shift[k], COORDINATE_DECIMALS);
                format!("{}{value}", char::from(AXIS_LETTERS[k]))
            })
            .collect();
        let with_code = |axes: &[String]| {
            let mut line = vec![format!("G{code}")];
            line.extend_from_slice(axes);
            line
        };
        // In G93 the time of so short a way is all but nothing.
        let feed = self.last.feed.map(|feed| match feed {
            Feed::Speed(speed) => Feed::Speed(speed),
            Feed::Minutes(_) => Feed::Minutes(CORRECTION_MINUTES),
            rapid @ Feed::Rapid(_) => rapid,
        });
        let own_f = self.own_f(feed)?;
        let together = with_code(&words);
        let mut all = together.clone();
        all.extend(own_f.clone());
        let lines = if fitted(&all, self.machine).is_some() {
            vec![together]
        } else {
            words.chunks(1).map(with_code).collect()
        };
        // Also after a kept line that went back to G91.
        for line in lines {
            self.begin_wrap()?;
            let word = self.feed_word(feed, own_f.clone(), code)?;
            self.modes.motion = Some(code);
            self.push_with_feed(line, word)?;
        }
        self.drift = [0.0; 4];
        Ok(())
    }

    /// The F word that a line must have, whatever was written before: in G93,
    /// and on a G0 whose F counts for its line only.
    fn own_f(&self, feed: Option<Feed>) -> Result<Option<String>> {
        match feed {
            Some(Feed::Minutes(minutes)) => match inverse_time(minutes) {
                Some(word) => Ok(Some(word)),
                None => Err(Error::at(self.source, "an inverse time feed cannot be written")),
            },
            Some(Feed::Rapid(speed)) => match self.number(speed) {
                text if text == "0" => Err(Error::at(self.source, "a feed rate rounds to zero")),
                text => Ok(Some(format!("F{text}"))),
            },
            Some(Feed::Speed(_)) | None => Ok(None),
        }
    }

    /// What the controller has for the speed of G0, or of the other moves.
    fn current_feed(&mut self, code: u8) -> &mut Option<f64> {
        if code == 0 && self.machine.dialect.firmware.own_rapid_feed() {
            &mut self.modes.rapid_feed
        } else {
            &mut self.modes.feed
        }
    }

    /// The F word of a line with the G code `code`, if one is needed, after the
    /// line that sets its feed mode.
    fn feed_word(
        &mut self,
        feed: Option<Feed>,
        own_f: Option<String>,
        code: u8,
    ) -> Result<Option<String>> {
        let Some(feed) = feed else {
            return Ok(None);
        };
        // G0 does the same in G93 and G94.
        if matches!(feed, Feed::Rapid(_)) {
            return Ok(own_f);
        }
        self.set_feed_mode(matches!(feed, Feed::Minutes(_)))?;
        let Feed::Speed(speed) = feed else {
            return Ok(own_f);
        };
        let text = self.number(speed);
        let current = *self.current_feed(code);
        if current.is_some_and(|had| self.number(had) == text) {
            return Ok(None);
        }
        match text.parse::<f64>() {
            Ok(value) if value > 0.0 => {
                *self.current_feed(code) = Some(value);
                Ok(Some(format!("F{text}")))
            }
            _ => Err(Error::at(self.source, "a feed rate rounds to zero")),
        }
    }

    /// Writes G93 or G94 if the controller is not in that mode.
    fn set_feed_mode(&mut self, inverse_time: bool) -> Result<()> {
        if self.modes.inverse_time != inverse_time {
            self.push_words(&[if inverse_time { "G93" } else { "G94" }.to_string()])?;
            self.modes.inverse_time = inverse_time;
            self.modes.feed = None;
        }
        Ok(())
    }

    /// A mode line that stays inside an edit means what it did only in the
    /// feed mode it had: a bare G1 is refused in G93.
    fn feed_mode_before(&mut self, line: &Line) -> Result<()> {
        let before = (line.id as usize).checked_sub(1);
        let inverse = before.is_some_and(|i| self.program.lines[i].state_after.inverse_time);
        self.set_feed_mode(inverse)
    }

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

    /// A move line. In G94, F goes on a line of its own before it if need be,
    /// that of a G0 with its G code: a bare F would be that of G1.
    fn push_with_feed(&mut self, mut words: Vec<String>, feed: Option<String>) -> Result<()> {
        if let Some(feed) = feed {
            words.push(feed);
            // An F that counts for its line only must stay on it.
            let own = self.modes.inverse_time
                || self.modes.motion == Some(0) && self.machine.dialect.firmware.rapid_f_per_line();
            if !own && fitted(&words, self.machine).is_none() {
                let mut alone = words.split_off(words.len() - 1);
                if self.modes.motion == Some(0) && self.machine.dialect.firmware.own_rapid_feed() {
                    alone.insert(0, "G0".to_string());
                }
                self.push_words(&alone)?;
            }
        }
        self.push_words(&words)
    }

    fn too_long<T>(&self, line: LineId) -> Result<T> {
        let limit = self.machine.dialect.max_line_length.unwrap_or_default();
        Err(Error::at(
            line,
            format!("a new line would be longer than the machine's limit of {limit} characters"),
        ))
    }

    // ------------------------------------------------------------ restoring

    /// Sets what the replaced lines had set. G2 and G3 are left to the next line
    /// that relies on them, and so is G1 in G93, where it may not stand without
    /// its own F. F is never on a line with G0, except to set the speed of G0
    /// where that has its own, see Firmware. A kept line then finds the speed it
    /// had.
    fn restore(&mut self, target: &ControllerState, states_motion: bool) -> Result<()> {
        let mut words = Vec::new();
        self.set_feed_mode(target.inverse_time)?;
        // Known wherever a new G0 has set it.
        let rapid_feed = target.rapid_feed.map(|f| f.mm);
        if let Some(speed) = rapid_feed.filter(|&f| self.modes.rapid_feed != Some(f)) {
            let text = number(speed, 6);
            self.modes.rapid_feed = text.parse().ok();
            self.push_words(&["G0".to_string(), format!("F{text}")])?;
            self.modes.motion = Some(0);
        }
        // The kept lines get the very feed they had.
        let mut feed = target
            .feed
            .map(|f| f.mm)
            .filter(|&feed| self.modes.feed != Some(feed))
            .map(|feed| number(feed, 6));
        if let Some(wanted) = &mut feed {
            self.modes.feed = wanted.parse().ok();
            wanted.insert(0, 'F');
        }
        if target.motion != Some(1) {
            if let Some(word) = feed.take() {
                self.push_words(&[word])?;
                self.modes.motion = None;
            }
        }
        if let Some(code @ (0 | 1)) = target.motion.filter(|_| !states_motion) {
            if self.modes.motion != target.motion && !(code == 1 && target.inverse_time) {
                words.push(format!("G{code}"));
                self.modes.motion = target.motion;
            }
        }
        words.extend(feed);
        if self.modes.plane != target.plane {
            words.push(plane_code(target.plane).to_string());
            self.modes.plane = target.plane;
        }
        if self.modes.absolute != target.absolute {
            words.push(if target.absolute { "G90" } else { "G91" }.to_string());
            self.modes.absolute = target.absolute;
        }
        // With more words behind it, a line that begins with F is refused.
        let own = self.machine.dialect.firmware.own_rapid_feed();
        if own && words.len() > 1 && words[0].starts_with('F') {
            let first = words.remove(0);
            self.push_words(&[first])?;
            self.modes.motion = None;
        }
        if words.is_empty() {
            Ok(())
        } else if fitted(&words, self.machine).is_some() {
            self.push_words(&words)
        } else {
            words.into_iter().try_for_each(|word| self.push_words(&[word]))
        }
    }
}
