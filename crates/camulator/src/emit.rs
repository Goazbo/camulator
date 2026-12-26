//! Program + edit plan -> gcode text.
//!
//! The writer follows what the controller reading the output remembers, so that
//! every line it writes or keeps means what it should.

use std::borrow::Cow;

use crate::gcode::{ControllerState, Line, LineContent, Motion, Move, Plane, Program};
use crate::geom::{Axes, Error, LineId, MoveId, Result};
use crate::machine::Machine;
use crate::optimize::{check_mm, is_one_axis, Cursor, Edit, Plan, Replacement};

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

/// Decimals of new coordinates, unless the line gets too long. Enough to write
/// what the input says, so that the lines kept after new ones start where they
/// did, to within what the parser takes for the same place.
const COORDINATE_DECIMALS: usize = 6;
const AXIS_LETTERS: [char; 4] = ['X', 'Y', 'Z', 'A'];
const OFFSET_LETTERS: [char; 3] = ['I', 'J', 'K'];
const NONE: [bool; 4] = [false; 4];

fn error<T>(line: Option<LineId>, message: impl Into<String>) -> Result<T> {
    Err(Error {
        message: message.into(),
        line,
    })
}

// ---------------------------------------------------------------- checking the plan

fn check_plan(program: &Program, plan: &Plan, machine: &Machine) -> Result<()> {
    check_mm(program)?;
    let mut done: Option<Cursor> = None;
    for edit in &plan.edits {
        let (from, to) = (edit.from, edit.to);
        let (Some(first), Some(last)) = (cursor_move(program, from), cursor_move(program, to))
        else {
            return error(None, "an edit names a position that does not exist");
        };
        let line = Some(first.line);
        if !is_before(from, to) {
            return error(line, "an edit does not end after it starts");
        }
        if done.is_some_and(|done| is_before(from, done)) {
            return error(line, "edits overlap or are out of order");
        }
        done = Some(to);
        check_lines(program, first.line, last.line)?;
        match edit.replacement {
            Replacement::Rapid => {
                if first.id != last.id || matches!(first.motion, Motion::Arc { .. }) {
                    return error(line, "only part of one straight move can become a G0");
                }
                if !(machine.rapid_is_straight || is_one_axis(&first.at(from.t), &first.at(to.t))) {
                    return error(line, "the G0 of this machine does not keep to the path");
                }
            }
            Replacement::Relink {
                clear_z,
                plunge_from_z,
                plunge_feed,
            } => {
                let usable = clear_z.is_finite() && plunge_from_z.is_finite();
                if !(usable && plunge_feed.is_finite() && plunge_feed > 0.0) {
                    return error(line, "a relink has an unusable height or feed");
                }
            }
        }
    }
    Ok(())
}

fn cursor_move(program: &Program, cursor: Cursor) -> Option<&Move> {
    let inside = (0.0..=1.0).contains(&cursor.t);
    program.moves.get(cursor.move_id as usize).filter(|_| inside)
}

fn is_before(a: Cursor, b: Cursor) -> bool {
    a.move_id < b.move_id || (a.move_id == b.move_id && a.t < b.t)
}

fn check_lines(program: &Program, first: LineId, last: LineId) -> Result<()> {
    for line in &program.lines[first as usize..=last as usize] {
        let other = matches!(
            line.content,
            LineContent::Barrier
                | LineContent::Move {
                    has_other_commands: true,
                    ..
                }
        );
        if other {
            return error(Some(line.id), "an edit covers a line that must be kept");
        }
    }
    Ok(())
}

// ---------------------------------------------------------------- the controller

/// What the controller of the output remembers, apart from the position.
struct Modes {
    motion: Option<u8>,
    plane: Plane,
    absolute: bool,
    feed: Option<f64>,
}

impl Modes {
    /// Takes in the G and F words of a kept line.
    fn read(&mut self, text: &str) {
        for (letter, value) in words(text) {
            match letter {
                'F' => self.feed = Some(value),
                'G' => match (value * 10.0).round() as i64 {
                    tenths @ (0 | 10 | 20 | 30) => self.motion = Some((tenths / 10) as u8),
                    170 => self.plane = Plane::XY,
                    180 => self.plane = Plane::ZX,
                    190 => self.plane = Plane::YZ,
                    800 => self.motion = None,
                    900 => self.absolute = true,
                    910 => self.absolute = false,
                    _ => {}
                },
                _ => {}
            }
        }
    }
}

/// The words of a line that the parser has accepted, without its comments.
fn words(text: &str) -> impl Iterator<Item = (char, f64)> + '_ {
    let mut rest = text;
    std::iter::from_fn(move || loop {
        let mut chars = rest.chars();
        let c = chars.next()?;
        rest = chars.as_str();
        match c {
            ';' => return None,
            '(' => rest = rest.find(')').map_or("", |end| &rest[end + 1..]),
            _ if c.is_ascii_alphabetic() => {
                let number = rest.trim_start_matches([' ', '\t']);
                let end = number
                    .find(|c: char| !(c.is_ascii_digit() || "+-.".contains(c)))
                    .unwrap_or(number.len());
                if let Ok(value) = number[..end].parse() {
                    rest = &number[end..];
                    return Some((c.to_ascii_uppercase(), value));
                }
            }
            _ => {}
        }
    })
}

/// Where a G code goes in a line: after its line number, else before its first
/// word.
fn code_position(text: &str) -> usize {
    let mut rest = text;
    loop {
        rest = rest.trim_start();
        match rest.strip_prefix('(').and_then(|r| r.split_once(')')) {
            Some((_, after)) => rest = after,
            None => break,
        }
    }
    if let Some(number) = rest.strip_prefix(['N', 'n']) {
        rest = number
            .trim_start()
            .trim_start_matches(|c: char| c.is_ascii_digit() || c == '.')
            .trim_start();
    }
    text.len() - rest.len()
}

// ---------------------------------------------------------------- numbers and lines

/// Without trailing zeros and never -0.
fn number(value: f64, decimals: usize) -> String {
    let mut text = format!("{value:.decimals$}");
    if text.contains('.') {
        text.truncate(text.trim_end_matches('0').trim_end_matches('.').len());
    }
    if text == "-0" {
        text.remove(0);
    }
    text
}

fn ending(text: &str) -> &'static str {
    if text.ends_with("\r\n") {
        "\r\n"
    } else if text.ends_with('\n') {
        "\n"
    } else {
        ""
    }
}

/// The two axes of a plane, ordered so that counterclockwise takes the first
/// toward the second.
fn plane_axes(plane: Plane) -> [usize; 2] {
    match plane {
        Plane::XY => [0, 1],
        Plane::ZX => [2, 0],
        Plane::YZ => [1, 2],
    }
}

/// An arc piece, as far as it takes to write it.
#[derive(Clone, Copy)]
struct Arc {
    plane: Plane,
    center: [f64; 3],
    /// Signed degrees of the piece.
    sweep: f64,
}

/// A new motion line.
#[derive(Clone, Copy)]
struct MotionLine {
    code: u8,
    from: Axes,
    to: Axes,
    /// Axes to write even if they do not change.
    stated: [bool; 4],
    /// mm/min, or degrees/min when only A moves.
    feed: Option<f64>,
    arc: Option<Arc>,
}

impl MotionLine {
    fn rapid(from: Axes, to: Axes, stated: [bool; 4]) -> Self {
        MotionLine {
            code: 0,
            from,
            to,
            stated,
            feed: None,
            arc: None,
        }
    }
}

// ---------------------------------------------------------------- writing

struct Writer<'a> {
    program: &'a Program,
    machine: &'a Machine,
    out: String,
    modes: Modes,
    /// The input line that new lines replace.
    source: LineId,
    newline: &'static str,
    /// A G90 has been written into a G91 section.
    wrapped: bool,
    /// The last move whose stated axes have been written.
    stated_written: Option<MoveId>,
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
                feed: None,
            },
            source: 0,
            newline: if newline.is_empty() { "\n" } else { newline },
            wrapped: false,
            stated_written: None,
        }
    }

    fn finish(mut self) -> String {
        let input_ends_open = self
            .program
            .lines
            .last()
            .is_some_and(|line| ending(&line.text).is_empty());
        if input_ends_open && self.out.ends_with('\n') {
            self.out.pop();
            if self.out.ends_with('\r') {
                self.out.pop();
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
        if let Some(m) = m {
            let mode = line.state_after.motion;
            // The line relies on a G2 or G3 that was not restored.
            if let Some(code) = mode.filter(|_| !m.states_motion && self.modes.motion != mode) {
                text = Cow::Owned(self.with_code(line, code)?);
            }
        }
        self.modes.read(&text);
        self.out.push_str(&text);
        if !ending(&line.text).is_empty() {
            self.newline = ending(&line.text);
        }
        Ok(())
    }

    fn with_code(&self, line: &Line, code: u8) -> Result<String> {
        let (before, after) = line.text.split_at(code_position(&line.text));
        let length = line.text.trim_end_matches(['\r', '\n']).len();
        let code = format!("G{code}");
        let limit = self.machine.dialect.max_line_length;
        let fits = |added: usize| limit.map_or(true, |limit| length + added <= limit);
        if fits(code.len() + 1) {
            Ok(format!("{before}{code} {after}"))
        } else if fits(code.len()) {
            Ok(format!("{before}{code}{after}"))
        } else {
            self.too_long(line.id)
        }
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
                    self.keep(line)?;
                }
            }
            done = Some(edit.to);
        }
        if let Some(end) = done.filter(|c| c.t < 1.0) {
            self.piece(&program.moves[end.move_id as usize], end.t, 1.0)?;
        }
        self.end_wrap()
    }

    fn replacement(&mut self, edit: &Edit, first: &Move, last: &Move) -> Result<()> {
        self.set_source(first.line);
        let (start, end) = (first.at(edit.from.t), last.at(edit.to.t));
        match edit.replacement {
            Replacement::Rapid => {
                let stated = self.stated_of(first);
                if self.motion_line(MotionLine::rapid(start, end, stated))? {
                    self.stated_written = Some(first.id);
                }
            }
            Replacement::Relink {
                clear_z,
                plunge_from_z,
                plunge_feed,
            } => {
                let mut stated = NONE;
                for m in &self.program.moves[first.id as usize..=last.id as usize] {
                    for (stated, of_move) in stated.iter_mut().zip(m.stated) {
                        *stated |= of_move;
                    }
                }
                let at_height = |mut p: Axes, z: f64| {
                    p[2] = z;
                    p
                };
                let up = at_height(start, clear_z);
                let over = at_height(end, clear_z);
                let down = at_height(end, plunge_from_z);
                let only_z = [false, false, stated[2], false];
                let but_z = [stated[0], stated[1], false, stated[3]];
                self.motion_line(MotionLine::rapid(start, up, only_z))?;
                self.motion_line(MotionLine::rapid(up, over, but_z))?;
                self.motion_line(MotionLine::rapid(over, down, NONE))?;
                self.motion_line(MotionLine {
                    code: 1,
                    from: down,
                    to: end,
                    stated: NONE,
                    feed: Some(plunge_feed),
                    arc: None,
                })?;
                self.stated_written = Some(last.id);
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
        self.set_source(m.line);
        let (from, to) = (m.at(a), m.at(b));
        let (code, arc) = match m.motion {
            Motion::Rapid => (0, None),
            Motion::Linear => (1, None),
            Motion::Arc {
                plane,
                center,
                sweep,
            } => {
                let sweep_of_piece = sweep * (b - a);
                let arc = Arc {
                    plane,
                    center,
                    sweep: sweep_of_piece,
                };
                (if sweep > 0.0 { 3 } else { 2 }, Some(arc))
            }
        };
        let line = MotionLine {
            code,
            from,
            to,
            stated: self.stated_of(m),
            feed: self.piece_feed(m, a, b),
            arc,
        };
        if self.motion_line(line)? {
            self.stated_written = Some(m.id);
        }
        Ok(())
    }

    /// The F that lets a piece of a move keep the speed of the whole.
    fn piece_feed(&self, m: &Move, a: f64, b: f64) -> Option<f64> {
        let feed = m.feed?;
        let path = m.path_mm();
        let share = self.machine.feed_distance(&m.start, &m.end, path) * (b - a);
        let (from, to) = (m.at(a), m.at(b));
        let own = self.machine.feed_distance(&from, &to, path * (b - a));
        let ratio = if share > 0.0 { own / share } else { 1.0 };
        Some(if (ratio - 1.0).abs() > 0.01 {
            feed * ratio
        } else {
            feed
        })
    }

    fn set_source(&mut self, line: LineId) {
        self.source = line;
        let ending = ending(&self.program.lines[line as usize].text);
        if !ending.is_empty() {
            self.newline = ending;
        }
    }

    // ------------------------------------------------------------ new lines

    /// A feed rate as written.
    fn number(&self, value: f64) -> String {
        number(value, usize::from(self.machine.decimals))
    }

    fn shift(&self) -> Axes {
        self.program.lines[self.source as usize].state_after.shift
    }

    /// The G code and the words of a move, without F. No words if it has
    /// nothing to say.
    fn motion_words(&self, line: &MotionLine, decimals: usize) -> (u8, Vec<String>) {
        let mut code = line.code;
        let mut axes = Vec::new();
        for k in 0..4 {
            let word = |position: f64| number(position - self.shift()[k], decimals);
            let text = word(line.to[k]);
            if line.stated[k] || text != word(line.from[k]) {
                axes.push((k, text));
            }
        }
        let mut offsets = Vec::new();
        if let Some(arc) = line.arc {
            let plane = plane_axes(arc.plane);
            // In the order I, J, K.
            let mut by_letter = plane;
            by_letter.sort_unstable();
            for k in by_letter {
                let text = number(arc.center[k] - line.from[k], decimals);
                offsets.push(format!("{}{text}", OFFSET_LETTERS[k]));
            }
            // Ends closer than the controller resolves would read as one.
            let [u, v] = plane.map(|k| line.to[k] - line.from[k]);
            if u.hypot(v) < 10.0_f64.powi(-i32::from(self.machine.decimals)) {
                if arc.sweep.abs() < 180.0 {
                    // It would be read as a full circle.
                    code = 1;
                    offsets.clear();
                } else {
                    // Ends told apart might read as hardly any turn.
                    axes.retain(|word| !plane.contains(&word.0));
                }
            }
        }
        if axes.is_empty() && offsets.is_empty() {
            return (code, offsets);
        }

        let mut words = Vec::new();
        if let Some(arc) = line.arc.filter(|_| code > 1) {
            if arc.plane != self.modes.plane {
                words.push(plane_code(arc.plane).to_string());
            }
        }
        words.push(format!("G{code}"));
        for (k, text) in axes {
            words.push(format!("{}{text}", AXIS_LETTERS[k]));
        }
        words.append(&mut offsets);
        (code, words)
    }

    /// Writes a move, unless it has no word to say. False if not written.
    fn motion_line(&mut self, line: MotionLine) -> Result<bool> {
        // A line that does not fit gets fewer digits, down to the machine's.
        let mut decimals = COORDINATE_DECIMALS;
        let (code, words) = loop {
            let (code, words) = self.motion_words(&line, decimals);
            if self.fitted(&words).is_some() || decimals <= usize::from(self.machine.decimals) {
                break (code, words);
            }
            decimals -= 1;
        };
        if words.is_empty() {
            return Ok(false);
        }
        if let Some(arc) = line.arc.filter(|_| code > 1) {
            self.modes.plane = arc.plane;
        }
        let feed = self.feed_word(line.feed)?;
        self.begin_wrap()?;
        self.modes.motion = Some(code);
        self.push_with_feed(words, feed)?;
        Ok(true)
    }

    /// The F word, if the controller does not have that feed already.
    fn feed_word(&mut self, feed: Option<f64>) -> Result<Option<String>> {
        let Some(feed) = feed else {
            return Ok(None);
        };
        let text = self.number(feed);
        if self.modes.feed.is_some_and(|current| self.number(current) == text) {
            return Ok(None);
        }
        match text.parse::<f64>() {
            Ok(value) if value > 0.0 => {
                self.modes.feed = Some(value);
                Ok(Some(format!("F{text}")))
            }
            _ => error(Some(self.source), "a feed rate rounds to zero"),
        }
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

    /// The words joined into a line within the limit, without spaces if needed.
    fn fitted(&self, words: &[String]) -> Option<String> {
        let limit = self.machine.dialect.max_line_length;
        let fits = |line: &String| limit.map_or(true, |limit| line.len() <= limit);
        Some(words.join(" "))
            .filter(fits)
            .or_else(|| Some(words.concat()).filter(fits))
    }

    fn push_line(&mut self, line: &str) {
        self.out.push_str(line);
        self.out.push_str(self.newline);
    }

    fn push_words(&mut self, words: &[String]) -> Result<()> {
        match self.fitted(words) {
            Some(line) => {
                self.push_line(&line);
                Ok(())
            }
            None => self.too_long(self.source),
        }
    }

    /// A move line. F goes on a line of its own before it if need be.
    fn push_with_feed(&mut self, mut words: Vec<String>, feed: Option<String>) -> Result<()> {
        let Some(feed) = feed else {
            return self.push_words(&words);
        };
        words.push(feed);
        if let Some(line) = self.fitted(&words) {
            self.push_line(&line);
            return Ok(());
        }
        let feed = words.split_off(words.len() - 1);
        self.push_words(&feed)?;
        self.push_words(&words)
    }

    fn too_long<T>(&self, line: LineId) -> Result<T> {
        let limit = self.machine.dialect.max_line_length.unwrap_or_default();
        error(
            Some(line),
            format!("a new line would be longer than the machine's limit of {limit} characters"),
        )
    }

    // ------------------------------------------------------------ restoring

    /// Sets what the replaced lines had set. G2 and G3 are left to the next line
    /// that relies on them.
    fn restore(&mut self, target: &ControllerState, states_motion: bool) -> Result<()> {
        let mut words = Vec::new();
        if let Some(code @ (0 | 1)) = target.motion.filter(|_| !states_motion) {
            if self.modes.motion != target.motion {
                words.push(format!("G{code}"));
                self.modes.motion = target.motion;
            }
        }
        if let Some(wanted) = target.feed.map(|feed| self.number(feed)) {
            if self.modes.feed.map(|feed| self.number(feed)).as_ref() != Some(&wanted) {
                self.modes.feed = wanted.parse().ok();
                words.push(format!("F{wanted}"));
            }
        }
        if self.modes.plane != target.plane {
            words.push(plane_code(target.plane).to_string());
            self.modes.plane = target.plane;
        }
        if self.modes.absolute != target.absolute {
            words.push(if target.absolute { "G90" } else { "G91" }.to_string());
            self.modes.absolute = target.absolute;
        }
        if words.is_empty() {
            return Ok(());
        }
        if let Some(line) = self.fitted(&words) {
            self.push_line(&line);
            return Ok(());
        }
        words.into_iter().try_for_each(|word| self.push_words(&[word]))
    }
}

fn plane_code(plane: Plane) -> &'static str {
    match plane {
        Plane::XY => "G17",
        Plane::ZX => "G18",
        Plane::YZ => "G19",
    }
}
