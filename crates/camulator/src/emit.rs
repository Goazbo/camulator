//! Program + edit plan -> gcode text.
//!
//! The writer follows what the controller reading the output remembers, so that
//! every line it writes or keeps means what it should.

use std::borrow::Cow;

use crate::gcode::{ControllerState, Line, LineContent, Motion, Move, Plane, Program};
use crate::geom::{Axes, Error, LineId, MoveId, Result};
use crate::machine::Machine;
use crate::optimize::{Cursor, Edit, Plan, Replacement};

/// An empty plan returns the input byte for byte. Coordinates are written with
/// the G92 shift that applies at that line.
pub fn emit(program: &Program, plan: &Plan, machine: &Machine) -> Result<String> {
    if plan.edits.is_empty() {
        return Ok(program.lines.iter().map(|line| line.text.as_str()).collect());
    }
    check_plan(program, plan, machine)?;
    let mut writer = Writer::new(program, machine);
    let mut next = 0;
    let mut edits = plan.edits.as_slice();
    while !edits.is_empty() {
        // Edits that share a line are written together.
        let line_of = |c: Cursor| program.moves[c.move_id as usize].line as usize;
        let mut count = 1;
        while count < edits.len() && line_of(edits[count].from) <= line_of(edits[count - 1].to) {
            count += 1;
        }
        let (group, rest) = edits.split_at(count);
        let first = line_of(group[0].from);
        let last = line_of(group[count - 1].to);
        for line in &program.lines[next..first] {
            writer.keep(line)?;
        }
        writer.replace(group)?;
        writer.restore(&program.lines[last].state_after)?;
        next = last + 1;
        edits = rest;
    }
    for line in &program.lines[next..] {
        writer.keep(line)?;
    }
    Ok(writer.finish())
}

const MM_PER_INCH: f64 = 25.4;
/// How far the radii of a written arc may disagree, in mm, as for input.
const ARC_TOLERANCE: f64 = 0.05;
/// Values closer than this differ only by floating point error.
const SAME: f64 = 1e-9;
/// XYZ travel, in mm, that the parser, like any machine, takes for none.
const NO_TRAVEL: f64 = 1e-6;
const AXIS_LETTERS: [char; 6] = ['X', 'Y', 'Z', 'A', 'B', 'C'];
const OFFSET_LETTERS: [char; 3] = ['I', 'J', 'K'];
const NONE: [bool; 6] = [false; 6];

fn error<T>(line: Option<LineId>, message: impl Into<String>) -> Result<T> {
    Err(Error {
        message: message.into(),
        line,
    })
}

// ---------------------------------------------------------------- checking the plan

fn check_plan(program: &Program, plan: &Plan, machine: &Machine) -> Result<()> {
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
                if !machine.rapid_is_straight {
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
    inches: bool,
    /// mm/min.
    feed: Option<f64>,
    /// The F number as written.
    written_feed: Option<f64>,
}

impl Modes {
    /// Takes in the G and F words of a kept line.
    fn read(&mut self, text: &str) {
        let mut feed = None;
        for (letter, value) in words(text) {
            match letter {
                'F' => feed = Some(value),
                'G' => self.read_code((value * 10.0).round() as i64),
                _ => {}
            }
        }
        // F is in the units of its own line.
        if let Some(number) = feed {
            self.set_feed(number);
        }
    }

    fn read_code(&mut self, tenths: i64) {
        match tenths {
            0 | 10 | 20 | 30 => self.motion = Some((tenths / 10) as u8),
            170 => self.plane = Plane::XY,
            180 => self.plane = Plane::ZX,
            190 => self.plane = Plane::YZ,
            200 => self.inches = true,
            210 => self.inches = false,
            800 => self.motion = None,
            900 => self.absolute = true,
            910 => self.absolute = false,
            _ => {}
        }
    }

    fn set_feed(&mut self, number: f64) {
        self.written_feed = Some(number);
        self.feed = Some(number * unit(self.inches));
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

fn unit(inches: bool) -> f64 {
    if inches {
        MM_PER_INCH
    } else {
        1.0
    }
}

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

/// The signed angle in degrees the parser reads from an arc's ends and center.
fn swept(start: [f64; 2], end: [f64; 2], center: [f64; 2], ccw: bool) -> f64 {
    let angle = |p: [f64; 2]| (p[1] - center[1]).atan2(p[0] - center[0]).to_degrees();
    let closed = (end[0] - start[0]).hypot(end[1] - start[1]) < 1e-6;
    let turn = angle(end) - angle(start);
    match (closed, ccw) {
        (true, true) => 360.0,
        (true, false) => -360.0,
        (false, true) => turn.rem_euclid(360.0),
        (false, false) => -(-turn).rem_euclid(360.0),
    }
}

/// The F a new move line needs.
#[derive(Clone, Copy)]
enum Feed {
    /// Of a move of only rotary axes: the number as written.
    Degrees(f64),
    /// mm/min.
    Distance(f64),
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
    stated: [bool; 6],
    feed: Option<Feed>,
    arc: Option<Arc>,
}

impl MotionLine {
    fn rapid(from: Axes, to: Axes, stated: [bool; 6]) -> Self {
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
    /// Per axis, the output's position minus the true one, from rounding.
    drift: Axes,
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
                inches: false,
                feed: None,
                written_feed: None,
            },
            drift: [0.0; 6],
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
        if let LineContent::Move { id, .. } = line.content {
            let m = &self.program.moves[id as usize];
            let mode = line.state_after.motion;
            // The line relies on a G2 or G3 that was not restored.
            if let Some(code) = mode.filter(|_| !m.states_motion && self.modes.motion != mode) {
                text = Cow::Owned(self.with_code(line, code)?);
            }
            self.modes.read(&text);
            self.check_kept_arc(m)?;
            self.check_kept_speed(m)?;
            for (drift, stated) in self.drift.iter_mut().zip(m.stated) {
                if stated {
                    *drift = 0.0;
                }
            }
        }
        if !matches!(line.content, LineContent::Move { .. }) {
            self.modes.read(&text);
        }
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

    /// A kept arc is read from where the output really is. Rounding there must
    /// not turn a tiny turn into a full one, or the reverse.
    fn check_kept_arc(&self, m: &Move) -> Result<()> {
        let Motion::Arc {
            plane,
            center,
            sweep,
        } = m.motion
        else {
            return Ok(());
        };
        let axes = plane_axes(plane);
        if axes.iter().all(|&k| self.drift[k].abs() < SAME) {
            return Ok(());
        }
        let start = axes.map(|k| m.start[k] + self.drift[k]);
        let end = axes.map(|k| m.end[k] + if m.stated[k] { 0.0 } else { self.drift[k] });
        let center = axes.map(|k| center[k] + self.drift[k]);
        if (swept(start, end, center, sweep > 0.0) - sweep).abs() > 180.0 {
            return error(
                Some(m.line),
                "rounding the position before this arc would change which way round it goes",
            );
        }
        Ok(())
    }

    /// Rounding can leave a kept move a hair of XYZ travel, or take it away,
    /// and with it what its F means.
    fn check_kept_speed(&self, m: &Move) -> Result<()> {
        if m.motion != Motion::Linear || self.drift.iter().all(|d| d.abs() < SAME) {
            return Ok(());
        }
        let start: Axes = std::array::from_fn(|k| m.start[k] + self.drift[k]);
        let end: Axes = std::array::from_fn(|k| {
            m.end[k] + if m.stated[k] { 0.0 } else { self.drift[k] }
        });
        let goes = |k: usize| (end[k] - start[k]).abs() > NO_TRAVEL;
        let only_rotary = !(0..3).any(goes) && (3..6).any(goes);
        let feed = if only_rotary {
            self.modes.written_feed
        } else {
            self.modes.feed
        };
        let minutes = |from: &Axes, to: &Axes, path: f64, feed| {
            self.machine.duration(from, to, path, feed)
        };
        let path = (0..3).map(|k| end[k] - start[k]).fold(0.0, f64::hypot);
        let before = minutes(&m.start, &m.end, m.path_mm(), m.feed);
        let after = minutes(&start, &end, path, feed);
        if (after - before).abs() > 0.01 * before + 1e-4 {
            return error(
                Some(m.line),
                "rounding the position before this line would change its speed",
            );
        }
        Ok(())
    }

    // ------------------------------------------------------------ edits

    /// Writes the lines of a group of edits that share lines.
    fn replace(&mut self, group: &[Edit]) -> Result<()> {
        let program = self.program;
        let mut done: Option<Cursor> = None;
        for edit in group {
            let first = &program.moves[edit.from.move_id as usize];
            let last = &program.moves[edit.to.move_id as usize];
            let kept_from = done.filter(|c| c.move_id == first.id).map_or(0.0, |c| c.t);
            if edit.from.t > kept_from {
                self.piece(first, kept_from, edit.from.t)?;
            }
            self.replacement(edit, first, last)?;
            self.end_wrap()?;
            for line in &program.lines[first.line as usize..=last.line as usize] {
                if !matches!(line.content, LineContent::Move { .. }) {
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
                let only_z = [false, false, stated[2], false, false, false];
                let but_z = [stated[0], stated[1], false, stated[3], stated[4], stated[5]];
                self.motion_line(MotionLine::rapid(start, up, only_z))?;
                self.motion_line(MotionLine::rapid(up, over, but_z))?;
                self.motion_line(MotionLine::rapid(over, down, NONE))?;
                self.motion_line(MotionLine {
                    code: 1,
                    from: down,
                    to: end,
                    stated: NONE,
                    feed: Some(Feed::Distance(plunge_feed)),
                    arc: None,
                })?;
                self.stated_written = Some(last.id);
            }
        }
        Ok(())
    }

    /// The axes the move's line states, unless a new line has had them already.
    fn stated_of(&self, m: &Move) -> [bool; 6] {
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
    fn piece_feed(&self, m: &Move, a: f64, b: f64) -> Option<Feed> {
        let feed = m.feed?;
        let path = m.path_mm();
        let share = self.machine.feed_distance(&m.start, &m.end, path) * (b - a);
        let (from, to) = (m.at(a), m.at(b));
        let own = self.machine.feed_distance(&from, &to, path * (b - a));
        let ratio = if share > 0.0 { own / share } else { 1.0 };
        let feed = if (ratio - 1.0).abs() > 0.01 {
            feed * ratio
        } else {
            feed
        };
        let goes = |k: usize| (m.end[k] - m.start[k]).abs() > NO_TRAVEL;
        let only_rotary = m.motion == Motion::Linear && !(0..3).any(goes);
        Some(if only_rotary {
            Feed::Degrees(feed)
        } else {
            Feed::Distance(feed)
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

    fn decimals(&self, inches: bool) -> usize {
        usize::from(self.machine.decimals) + if inches { 2 } else { 0 }
    }

    fn shift(&self) -> Axes {
        self.program.lines[self.source as usize].state_after.shift
    }

    /// The word for a true position on an axis, and the true position the
    /// controller takes it for.
    fn axis_word(&self, axis: usize, position: f64) -> (String, f64) {
        let inches = self.modes.inches;
        let unit = if axis < 3 { unit(inches) } else { 1.0 };
        let shift = self.shift()[axis];
        let text = number((position - shift) / unit, self.decimals(inches));
        let read = text.parse::<f64>().map_or(position, |v| v * unit + shift);
        (text, read)
    }

    /// Writes a move, unless it has no word to say. False if not written.
    fn motion_line(&mut self, mut line: MotionLine) -> Result<bool> {
        self.settle_before_a_turn(&mut line)?;
        let mut code = line.code;
        let mut axes = Vec::new();
        for k in 0..6 {
            let (text, read) = self.axis_word(k, line.to[k]);
            if line.stated[k] || text != self.axis_word(k, line.from[k]).0 {
                axes.push((k, text, read));
            }
        }
        let mut offsets = Vec::new();
        if let Some(arc) = line.arc {
            let plane = plane_axes(arc.plane);
            let start = plane.map(|k| line.from[k] + self.drift[k]);
            // An axis that is not written stays where it is.
            let end = plane.map(|k| {
                let written = axes.iter().find(|word| word.0 == k);
                written.map_or(line.from[k] + self.drift[k], |word| word.2)
            });
            let mut center = start;
            let inches = self.modes.inches;
            // In the order I, J, K.
            let mut by_letter = plane;
            by_letter.sort_unstable();
            for k in by_letter {
                let side = usize::from(k == plane[1]);
                let offset = (arc.center[k] - start[side]) / unit(inches);
                let text = number(offset, self.decimals(inches));
                center[side] += text.parse::<f64>().unwrap_or(offset) * unit(inches);
                offsets.push(format!("{}{text}", OFFSET_LETTERS[k]));
            }
            let read = swept(start, end, center, arc.sweep > 0.0);
            if (read - arc.sweep).abs() <= 180.0 {
                let radius = |p: [f64; 2]| (p[0] - center[0]).hypot(p[1] - center[1]);
                if (radius(start) - radius(end)).abs() > ARC_TOLERANCE + SAME {
                    return error(
                        Some(self.source),
                        "too few decimals to write this arc precisely",
                    );
                }
            } else if arc.sweep.abs() < 180.0 {
                // It would be read as a full circle.
                code = 1;
                offsets.clear();
            } else {
                // Ends that round apart would read as hardly any turn.
                axes.retain(|word| !plane.contains(&word.0));
            }
        }
        if axes.is_empty() && offsets.is_empty() {
            return Ok(false);
        }

        let feed = match line.feed {
            Some(Feed::Distance(value)) if code == 1 => Some(self.feed_as_read(&line, &axes, value)),
            feed => feed,
        };
        let mut words = Vec::new();
        if let Some(arc) = line.arc.filter(|_| code > 1) {
            if arc.plane != self.modes.plane {
                words.push(plane_code(arc.plane).to_string());
                self.modes.plane = arc.plane;
            }
        }
        words.push(format!("G{code}"));
        for (k, text, read) in axes {
            words.push(format!("{}{text}", AXIS_LETTERS[k]));
            let drift = read - line.to[k];
            self.drift[k] = if drift.abs() < SAME { 0.0 } else { drift };
        }
        words.append(&mut offsets);
        let feed = self.feed_word(feed)?;
        self.begin_wrap()?;
        self.modes.motion = Some(code);
        self.push_with_feed(words, feed)?;
        Ok(true)
    }

    /// A move of only rotary axes takes F as degrees/min, and a hair of XYZ
    /// travel would change that. So a stated XYZ axis that the output holds a
    /// rounding error away is brought there first.
    fn settle_before_a_turn(&mut self, line: &mut MotionLine) -> Result<()> {
        let goes = |k: usize| (line.to[k] - line.from[k]).abs() > NO_TRAVEL;
        if line.code != 1 || (0..3).any(goes) || !(3..6).any(goes) {
            return Ok(());
        }
        let mut astray = NONE;
        for k in 0..3 {
            let off = self.axis_word(k, line.to[k]).1 - (line.from[k] + self.drift[k]);
            astray[k] = line.stated[k] && off.abs() > NO_TRAVEL;
        }
        if astray != NONE {
            self.motion_line(MotionLine::rapid(line.from, line.from, astray))?;
            for (stated, done) in line.stated.iter_mut().zip(astray) {
                *stated &= !done;
            }
        }
        Ok(())
    }

    /// The feed for a G1 of mm/min, as the controller will read the words. When
    /// rounding leaves a mixed move no XYZ travel, F means degrees/min: it is
    /// then lowered as far as the move's time needs, never raised.
    fn feed_as_read(&self, line: &MotionLine, axes: &[(usize, String, f64)], value: f64) -> Feed {
        let held: Axes = std::array::from_fn(|k| line.from[k] + self.drift[k]);
        let mut read = held;
        for &(k, _, position) in axes {
            read[k] = position;
        }
        let goes = |k: usize| (read[k] - held[k]).abs() > NO_TRAVEL;
        if (0..3).any(goes) || !(3..6).any(goes) {
            return Feed::Distance(value);
        }
        let path = (0..3).map(|k| line.to[k] - line.from[k]).fold(0.0, f64::hypot);
        let meant = self.machine.feed_distance(&line.from, &line.to, path);
        let turned = self.machine.feed_distance(&held, &read, 0.0);
        Feed::Degrees(if path > NO_TRAVEL && turned < meant {
            value * turned / meant
        } else {
            value
        })
    }

    /// The F word, if the controller does not have that feed already.
    fn feed_word(&mut self, feed: Option<Feed>) -> Result<Option<String>> {
        let Some(feed) = feed else {
            return Ok(None);
        };
        let inches = self.modes.inches;
        let (wanted, current) = match feed {
            Feed::Degrees(value) => (value, self.modes.written_feed),
            Feed::Distance(value) => {
                let current = self.modes.feed.map(|f| f / unit(inches));
                (value / unit(inches), current)
            }
        };
        let decimals = self.decimals(inches);
        let text = number(wanted, decimals);
        if current.is_some_and(|current| number(current, decimals) == text) {
            return Ok(None);
        }
        match text.parse::<f64>() {
            Ok(value) if value > 0.0 => {
                self.modes.set_feed(value);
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
    fn restore(&mut self, target: &ControllerState) -> Result<()> {
        let feed = self.feed_to_restore(target);
        // An F number written in the other unit goes on a line in that unit.
        let mut in_line = None;
        if let Some((ref number, inches)) = feed {
            let word = format!("F{number}");
            if inches == target.inches {
                in_line = Some(word);
            } else {
                self.push_words(&[units_code(inches).to_string(), word])?;
                self.modes.inches = inches;
            }
        }
        let mut words = Vec::new();
        if let Some(code @ (0 | 1)) = target.motion {
            if self.modes.motion != target.motion {
                words.push(format!("G{code}"));
                self.modes.motion = target.motion;
            }
        }
        words.extend(in_line);
        if self.modes.plane != target.plane {
            words.push(plane_code(target.plane).to_string());
            self.modes.plane = target.plane;
        }
        if self.modes.inches != target.inches {
            words.push(units_code(target.inches).to_string());
            self.modes.inches = target.inches;
        }
        if self.modes.absolute != target.absolute {
            words.push(if target.absolute { "G90" } else { "G91" }.to_string());
            self.modes.absolute = target.absolute;
        }
        if let Some((number, inches)) = feed {
            self.modes.written_feed = number.parse().ok();
            self.modes.feed = self.modes.written_feed.map(|f| f * unit(inches));
        }
        if words.is_empty() {
            return Ok(());
        }
        if let Some(line) = self.fitted(&words) {
            self.push_line(&line);
            return Ok(());
        }
        // One word to a line, the units first since F depends on them.
        words.sort_by_key(|word| !matches!(word.as_str(), "G20" | "G21"));
        words
            .into_iter()
            .try_for_each(|word| self.push_words(&[word]))
    }

    /// The F number to write and whether it is in inches, if the controller does
    /// not have the target's feed.
    fn feed_to_restore(&self, target: &ControllerState) -> Option<(String, bool)> {
        let written = |feed: Option<f64>, number_written: Option<f64>| {
            let (feed, value) = (feed?, number_written?);
            let inches = (feed - value).abs() > SAME;
            Some((number(value, self.decimals(inches)), inches))
        };
        let wanted = written(target.feed, target.written_feed)?;
        let current = written(self.modes.feed, self.modes.written_feed);
        (current.as_ref() != Some(&wanted)).then_some(wanted)
    }
}

fn plane_code(plane: Plane) -> &'static str {
    match plane {
        Plane::XY => "G17",
        Plane::ZX => "G18",
        Plane::YZ => "G19",
    }
}

fn units_code(inches: bool) -> &'static str {
    if inches {
        "G20"
    } else {
        "G21"
    }
}
