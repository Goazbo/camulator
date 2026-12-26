//! Text -> Program: every original line plus the decoded moves.

use std::collections::BTreeSet;

use crate::geom::{Axes, Error, LineId, MoveId, Result, Vec3};
use crate::machine::Dialect;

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
    /// Always mm/min, also when the file is in inches.
    pub feed: Option<f64>,
    /// The F number as written, for moves where it means degrees/min. It was
    /// written in inches when it differs from `feed`.
    pub written_feed: Option<f64>,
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
}

pub fn parse(text: &str, start: Axes, dialect: &Dialect) -> Result<Program> {
    let drop_turns = dialect.drop_turns.as_deref().map(DropTurns::read);
    let drop_turns = drop_turns
        .transpose()
        .map_err(|message| Error {
            message: format!("drop_turns setting: {message}"),
            line: None,
        })?;
    let mentioned = mentioned_axes(text, drop_turns.as_ref());
    let mut interpreter = Interpreter::new(start, mentioned, drop_turns);
    for (index, line) in text.split_inclusive('\n').enumerate() {
        interpreter.run_line(index as LineId, line)?;
    }
    Ok(interpreter.program)
}

impl Move {
    /// Axis values at t in 0..1, along the line or arc.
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
        let has_a = |line: &&Line| {
            let words = Words::read(without_bom(&line.text));
            words.is_ok_and(|(words, _)| words.has(b'A'))
        };
        self.lines.iter().find(has_a).map(|line| line.id)
    }
}

const MM_PER_INCH: f64 = 25.4;
/// How far the radii of an arc may disagree, in mm.
const ARC_TOLERANCE: f64 = 0.05;
/// Positions closer than this differ only by rounding.
const SAME: f64 = 1e-6;
const AXIS_LETTERS: &[u8; 4] = b"XYZA";
const OFFSET_LETTERS: &[u8; 3] = b"IJK";

fn lerp(a: f64, b: f64, t: f64) -> f64 {
    a * (1.0 - t) + b * t
}

/// The two in-plane axes and the normal, ordered so that a counterclockwise
/// turn takes the first toward the second.
fn plane_axes(plane: Plane) -> [usize; 3] {
    match plane {
        Plane::XY => [0, 1, 2],
        Plane::ZX => [2, 0, 1],
        Plane::YZ => [1, 2, 0],
    }
}

// ---------------------------------------------------------------- tokens

enum Token {
    /// Upper case letter and its number.
    Word(u8, f64),
    Percent,
}

struct Scanner<'a> {
    text: &'a str,
    at: usize,
    unclosed_comment: bool,
}

impl<'a> Scanner<'a> {
    fn new(text: &'a str) -> Self {
        Scanner {
            text,
            at: 0,
            unclosed_comment: false,
        }
    }

    fn peek(&self) -> Option<u8> {
        self.text.as_bytes().get(self.at).copied()
    }

    fn skip_while(&mut self, wanted: impl Fn(u8) -> bool) {
        while self.peek().is_some_and(&wanted) {
            self.at += 1;
        }
    }

    fn next_token(&mut self) -> std::result::Result<Option<Token>, String> {
        loop {
            self.skip_while(|b| b.is_ascii_whitespace());
            match self.peek() {
                None => return Ok(None),
                Some(b';') => self.at = self.text.len(),
                Some(b'(') => self.skip_comment(),
                Some(b'%') => {
                    self.at += 1;
                    return Ok(Some(Token::Percent));
                }
                Some(b'#' | b'[' | b']') => {
                    return Err("variables and expressions are not supported".into())
                }
                Some(b) if b.is_ascii_alphabetic() => {
                    self.at += 1;
                    let letter = b.to_ascii_uppercase();
                    return Ok(Some(Token::Word(letter, self.number(letter)?)));
                }
                Some(_) => {
                    // `at` only ever stops on a character boundary.
                    let found = self.text[self.at..].chars().next().unwrap_or_default();
                    return Err(format!("unexpected character {found:?}"));
                }
            }
        }
    }

    fn skip_comment(&mut self) {
        match self.text[self.at..].find(')') {
            Some(length) => self.at += length + 1,
            None => {
                self.unclosed_comment = true;
                self.at = self.text.len();
            }
        }
    }

    fn number(&mut self, letter: u8) -> std::result::Result<f64, String> {
        self.skip_while(|b| b == b' ' || b == b'\t');
        let from = self.at;
        if matches!(self.peek(), Some(b'+' | b'-')) {
            self.at += 1;
        }
        self.skip_while(|b| b.is_ascii_digit());
        if self.peek() == Some(b'.') {
            self.at += 1;
            self.skip_while(|b| b.is_ascii_digit());
        }
        match self.text[from..self.at].parse::<f64>() {
            Ok(value) if value.is_finite() => Ok(value),
            _ => Err(format!("{} needs a number", char::from(letter))),
        }
    }
}

// ---------------------------------------------------------------- words

/// The words of a line other than its line number, in a fixed order, so that
/// two ways of writing the same command compare equal.
#[derive(PartialEq)]
struct Words(Vec<(u8, f64)>);

impl Words {
    /// The flag is true when a comment was left unclosed.
    fn read(text: &str) -> std::result::Result<(Words, bool), String> {
        let mut words = Vec::new();
        let mut scanner = Scanner::new(text);
        while let Some(token) = scanner.next_token()? {
            match token {
                Token::Word(b'N', _) => {}
                Token::Word(letter, value) => words.push((letter, value)),
                Token::Percent => words.push((b'%', 0.0)),
            }
        }
        words.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
        Ok((Words(words), scanner.unclosed_comment))
    }

    fn has(&self, letter: u8) -> bool {
        self.0.iter().any(|word| word.0 == letter)
    }
}

/// The machine's command for dropping whole turns.
struct DropTurns {
    words: Words,
}

impl DropTurns {
    fn read(setting: &str) -> std::result::Result<DropTurns, String> {
        let (words, _) = Words::read(setting)?;
        let drop_turns = DropTurns { words };
        if !drop_turns.words.has(b'A') {
            return Err(format!("{setting:?} does not name the A axis"));
        }
        Ok(drop_turns)
    }

    /// Whether the line is this command, and then whether it has an unclosed
    /// comment.
    fn matches(&self, line: &str) -> Option<bool> {
        match Words::read(line) {
            Ok((words, unclosed)) if words == self.words => Some(unclosed),
            _ => None,
        }
    }
}

#[derive(Clone, Copy)]
enum G92 {
    /// G92: rename the current position.
    Set,
    /// G92.1 and G92.2.
    Clear,
}

/// The words of one line, sorted by what they do.
#[derive(Default)]
struct Block {
    motion: Option<u8>,
    plane: Option<Plane>,
    inches: Option<bool>,
    absolute: Option<bool>,
    feed: Option<f64>,
    tool: Option<u32>,
    /// As written, not yet converted from inches.
    axes: [Option<f64>; 4],
    offsets: [Option<f64>; 3],
    radius: Option<f64>,
    turns: Option<f64>,
    /// G28, G30 or G53.
    home: bool,
    /// G53: the axis words are a move in machine coordinates.
    machine_coords: bool,
    dwell: bool,
    g92: Option<G92>,
    /// One bit for each letter seen, other than G and M.
    letters: u32,
    cancel_motion: bool,
    change_tool: bool,
    ends_program: bool,
    /// Has a command that is neither motion nor a mode.
    other: bool,
    unknown_codes: Vec<f64>,
    unclosed_comment: bool,
}

impl Block {
    fn read(text: &str) -> std::result::Result<Block, String> {
        let mut block = Block::default();
        let mut scanner = Scanner::new(text);
        while let Some(token) = scanner.next_token()? {
            match token {
                Token::Percent => block.other = true,
                Token::Word(letter, value) => block.add(letter, value)?,
            }
        }
        block.unclosed_comment = scanner.unclosed_comment;
        block.check_combinations()?;
        Ok(block)
    }

    /// Refuses codes that cannot share a line.
    fn check_combinations(&self) -> std::result::Result<(), String> {
        if self.dwell && self.motion.is_some() {
            return Err("G4 together with a motion code is not supported".into());
        }
        match self.g92 {
            Some(G92::Set) if !self.has_axes() => Err("G92 without axis words".into()),
            Some(G92::Set) if self.motion.is_some() || self.home || self.dwell => {
                Err("G92 together with another use of the axis words".into())
            }
            _ => Ok(()),
        }
    }

    fn add(&mut self, letter: u8, value: f64) -> std::result::Result<(), String> {
        if letter != b'G' && letter != b'M' {
            let bit = 1 << (letter - b'A');
            if self.letters & bit != 0 {
                return Err(format!("{} is given twice", char::from(letter)));
            }
            self.letters |= bit;
        }
        if let Some(axis) = AXIS_LETTERS.iter().position(|&l| l == letter) {
            self.axes[axis] = Some(value);
            return Ok(());
        }
        if let Some(offset) = OFFSET_LETTERS.iter().position(|&l| l == letter) {
            self.offsets[offset] = Some(value);
            return Ok(());
        }
        match letter {
            b'G' => return self.add_g(value),
            b'M' => return self.add_m(value),
            b'N' => {}
            b'B' | b'C' => {
                let letter = char::from(letter);
                return Err(format!("{letter} words are not supported: the only rotary axis is A"));
            }
            b'F' if value < 0.0 => return Err("F must not be negative".into()),
            b'F' => self.feed = Some(value),
            b'R' => self.radius = Some(value),
            b'T' => {
                if value < 0.0 || value.fract() != 0.0 || value > f64::from(u32::MAX) {
                    return Err(format!("bad tool number T{value}"));
                }
                self.other = true;
                self.tool = Some(value as u32);
            }
            b'P' => {
                self.turns = Some(value);
                self.other = true;
            }
            _ => self.other = true,
        }
        Ok(())
    }

    fn add_g(&mut self, value: f64) -> std::result::Result<(), String> {
        // Codes are matched in tenths, so that 91.1 is exact.
        let tenths = (value * 10.0).round();
        let code = if (value * 10.0 - tenths).abs() < SAME {
            tenths as i64
        } else {
            -1
        };
        match code {
            0 | 10 | 20 | 30 => return set_mode(&mut self.motion, (code / 10) as u8, "motion"),
            170 => return set_mode(&mut self.plane, Plane::XY, "plane"),
            180 => return set_mode(&mut self.plane, Plane::ZX, "plane"),
            190 => return set_mode(&mut self.plane, Plane::YZ, "plane"),
            200 => return set_mode(&mut self.inches, true, "unit"),
            210 => return set_mode(&mut self.inches, false, "unit"),
            900 => return set_mode(&mut self.absolute, true, "distance"),
            910 => return set_mode(&mut self.absolute, false, "distance"),
            280 | 300 => self.home = true,
            530 => {
                self.home = true;
                self.machine_coords = true;
            }
            40 => {
                self.dwell = true;
                self.other = true;
            }
            800 => {
                self.cancel_motion = true;
                self.other = true;
            }
            920..=922 => {
                let kind = if code == 920 {
                    G92::Set
                } else {
                    G92::Clear
                };
                self.other = true;
                return set_mode(&mut self.g92, kind, "G92");
            }
            400 | 430 | 490 | 540 | 911 | 940 => self.other = true,
            100 | 410 | 411 | 420 | 421 | 550 | 560 | 570 | 580 | 590 | 901 | 923..=929 | 930 | 950 => {
                return Err(format!("G{value} is not supported"))
            }
            810..=890 if code % 10 == 0 => {
                return Err(format!("drilling cycle G{value} is not supported"))
            }
            _ => {
                self.unknown_codes.push(value);
                self.other = true;
            }
        }
        Ok(())
    }

    fn add_m(&mut self, value: f64) -> std::result::Result<(), String> {
        self.other = true;
        if value == 97.0 || value == 98.0 {
            return Err(format!("subprogram call M{value} is not supported"));
        }
        if value == 6.0 {
            self.change_tool = true;
        }
        if value == 2.0 || value == 30.0 {
            self.ends_program = true;
        }
        Ok(())
    }

    fn has_axes(&self) -> bool {
        self.axes.iter().any(Option::is_some)
    }

    /// False when the line's axis words are not a destination.
    fn axes_are_targets(&self) -> bool {
        !self.home && !self.dwell && !matches!(self.g92, Some(G92::Set))
    }

    fn has_center(&self) -> bool {
        self.radius.is_some() || self.offsets.iter().any(Option::is_some)
    }

    fn sets_mode(&self) -> bool {
        self.motion.is_some()
            || self.plane.is_some()
            || self.inches.is_some()
            || self.absolute.is_some()
            || self.feed.is_some()
    }
}

/// Records a code, refusing a second one of the same kind.
fn set_mode<T>(slot: &mut Option<T>, value: T, kind: &str) -> std::result::Result<(), String> {
    match slot.replace(value) {
        None => Ok(()),
        Some(_) => Err(format!("two {kind} codes on one line")),
    }
}

/// The axes that some G0-G3 line names. Only these can become unknown.
fn mentioned_axes(text: &str, drop_turns: Option<&DropTurns>) -> [bool; 4] {
    let mut mentioned = [false; 4];
    for line in text.split_inclusive('\n') {
        // A line that cannot be read is reported by the main pass.
        let line = without_bom(line);
        if drop_turns.is_some_and(|d| d.matches(line).is_some()) {
            continue;
        }
        let Ok(block) = Block::read(line) else {
            continue;
        };
        if block.axes_are_targets() {
            for (seen, word) in mentioned.iter_mut().zip(block.axes) {
                *seen |= word.is_some();
            }
        }
        if block.ends_program {
            break;
        }
    }
    mentioned
}

fn without_bom(line: &str) -> &str {
    line.strip_prefix('\u{feff}').unwrap_or(line)
}

// ---------------------------------------------------------------- interpreter

struct Interpreter {
    state: ControllerState,
    mentioned: [bool; 4],
    /// Axes stated in G90 since the machine last may have moved by itself.
    certain: [bool; 4],
    drop_turns: Option<DropTurns>,
    ended: bool,
    program: Program,
}

impl Interpreter {
    fn new(start: Axes, mentioned: [bool; 4], drop_turns: Option<DropTurns>) -> Self {
        Interpreter {
            state: ControllerState {
                motion: None,
                plane: Plane::XY,
                absolute: true,
                inches: false,
                feed: None,
                written_feed: None,
                selected_tool: 0,
                loaded_tool: 0,
                position: start.map(Some),
                shift: [0.0; 4],
            },
            mentioned,
            certain: [false; 4],
            drop_turns,
            ended: false,
            program: Program {
                lines: Vec::new(),
                moves: Vec::new(),
                warnings: Vec::new(),
            },
        }
    }

    fn run_line(&mut self, id: LineId, text: &str) -> Result<()> {
        let content = if self.ended {
            LineContent::Barrier
        } else {
            let code = if id == 0 { without_bom(text) } else { text };
            self.interpret(id, code).map_err(|message| Error {
                message,
                line: Some(id),
            })?
        };
        self.program.lines.push(Line {
            id,
            text: text.to_owned(),
            content,
            state_after: self.state.clone(),
        });
        Ok(())
    }

    fn interpret(&mut self, id: LineId, code: &str) -> std::result::Result<LineContent, String> {
        let dropped = self.drop_turns.as_ref().and_then(|d| d.matches(code));
        if let Some(unclosed_comment) = dropped {
            if unclosed_comment {
                self.warn(id, "unclosed comment".into());
            }
            self.drop_whole_turns();
            return Ok(LineContent::Barrier);
        }
        let block = Block::read(code)?;
        self.check_unknown_codes(id, &block)?;
        if block.unclosed_comment {
            self.warn(id, "unclosed comment".into());
        }
        self.apply_modes(&block);
        self.ended = block.ends_program;
        self.check_machine_move(&block)?;
        if let Some(g92) = block.g92 {
            self.apply_g92(g92, &block)?;
        }

        let arc_mode = matches!(self.state.motion, Some(2 | 3));
        let moves = block.axes_are_targets()
            && (block.has_axes() || (arc_mode && block.has_center()));
        if block.home {
            self.forget_position(&block);
        }
        if block.change_tool || block.home {
            self.certain = [false; 4];
        }
        let move_id = if moves {
            self.run_motion(id, &block)?
        } else {
            None
        };

        if moves && self.state.absolute {
            for (certain, word) in self.certain.iter_mut().zip(block.axes) {
                *certain |= word.is_some();
            }
        }

        let other = block.other || block.home || (block.has_center() && !(moves && arc_mode));
        Ok(match move_id {
            Some(id) => LineContent::Move {
                id,
                has_other_commands: other,
            },
            // `moves` without an id is a G0 from an unknown position.
            None if other || moves => LineContent::Barrier,
            None if block.sets_mode() => LineContent::ModeOnly,
            None => LineContent::Passive,
        })
    }

    fn warn(&mut self, line: LineId, message: String) {
        self.program.warnings.push(Warning {
            line: Some(line),
            message,
        });
    }

    fn check_unknown_codes(
        &mut self,
        line: LineId,
        block: &Block,
    ) -> std::result::Result<(), String> {
        for &code in &block.unknown_codes {
            if block.has_axes() {
                return Err(format!("unknown code G{code} with axis words"));
            }
            self.warn(line, format!("unknown code G{code} is kept as it is"));
        }
        Ok(())
    }

    /// Everything on a line that takes effect before its motion.
    fn apply_modes(&mut self, block: &Block) {
        let state = &mut self.state;
        state.inches = block.inches.unwrap_or(state.inches);
        state.absolute = block.absolute.unwrap_or(state.absolute);
        state.plane = block.plane.unwrap_or(state.plane);
        if let Some(feed) = block.feed {
            state.written_feed = Some(feed);
            state.feed = Some(if state.inches {
                feed * MM_PER_INCH
            } else {
                feed
            });
        }
        state.selected_tool = block.tool.unwrap_or(state.selected_tool);
        if block.change_tool {
            state.loaded_tool = state.selected_tool;
        }
        if block.cancel_motion {
            state.motion = None;
        }
        state.motion = block.motion.or(state.motion);
    }

    /// The effect of G28, G30 and G53.
    fn forget_position(&mut self, block: &Block) {
        let all = !block.has_axes();
        for axis in 0..4 {
            if self.mentioned[axis] && (all || block.axes[axis].is_some()) {
                self.state.position[axis] = None;
            }
        }
    }

    /// A G53 move that cuts would not be simulated.
    fn check_machine_move(&self, block: &Block) -> std::result::Result<(), String> {
        let cutting = matches!(self.state.motion, Some(1..=3));
        let explicit = matches!(block.motion, Some(1..=3));
        if block.machine_coords && (explicit || (cutting && block.has_axes())) {
            return Err("G53 with a cutting move is not supported".into());
        }
        Ok(())
    }

    /// Changes what positions are called. Nothing moves.
    fn apply_g92(&mut self, g92: G92, block: &Block) -> std::result::Result<(), String> {
        match g92 {
            G92::Set => {
                for axis in 0..4 {
                    let Some(written) = block.axes[axis] else {
                        continue;
                    };
                    let Some(position) = self.state.position[axis] else {
                        return Err("G92 on an unknown position".into());
                    };
                    self.state.shift[axis] = position - self.value(axis, written);
                }
            }
            G92::Clear => self.state.shift = [0.0; 4],
        }
        Ok(())
    }

    /// Where the program sees A beyond one turn, only the shift changes,
    /// leaving the remainder. An unknown A is left alone.
    fn drop_whole_turns(&mut self) {
        let Some(position) = self.state.position[3] else {
            return;
        };
        let seen = position - self.state.shift[3];
        if seen.abs() > 360.0 {
            self.state.shift[3] = position - seen % 360.0;
        }
    }

    /// A written axis word in mm or degrees. Rotary words are degrees in
    /// either unit.
    fn value(&self, axis: usize, written: f64) -> f64 {
        if axis < 3 {
            self.length(written)
        } else {
            written
        }
    }

    fn length(&self, written: f64) -> f64 {
        if self.state.inches {
            written * MM_PER_INCH
        } else {
            written
        }
    }

    fn target(&self, block: &Block) -> [Option<f64>; 4] {
        std::array::from_fn(|axis| {
            let now = self.state.position[axis];
            let Some(written) = block.axes[axis] else {
                return now;
            };
            let value = self.value(axis, written);
            if self.state.absolute {
                Some(value + self.state.shift[axis])
            } else {
                now.map(|p| p + value)
            }
        })
    }

    /// Returns None for a G0 that starts from an unknown position.
    fn run_motion(
        &mut self,
        line: LineId,
        block: &Block,
    ) -> std::result::Result<Option<MoveId>, String> {
        let Some(mode) = self.state.motion else {
            return Err("axis words without G0, G1, G2 or G3".into());
        };
        let target = self.target(block);
        let (Some(start), Some(end)) = (known(self.state.position), known(target)) else {
            if mode != 0 {
                return Err("cutting move from an unknown position".into());
            }
            self.state.position = target;
            return Ok(None);
        };
        let motion = match mode {
            0 => Motion::Rapid,
            1 => Motion::Linear,
            _ => self.arc(block, mode == 3, &start, &end)?,
        };
        let feed = match motion {
            Motion::Rapid => None,
            _ => Some(self.move_feed(motion, &start, &end)?),
        };
        let id = self.program.moves.len() as MoveId;
        self.program.moves.push(Move {
            id,
            line,
            motion,
            start,
            end,
            feed,
            tool: self.state.loaded_tool,
            stated: block.axes.map(|word| self.state.absolute && word.is_some()),
            certain: self.certain,
            states_motion: block.motion.is_some(),
        });
        self.state.position = target;
        Ok(Some(id))
    }

    fn move_feed(
        &self,
        motion: Motion,
        start: &Axes,
        end: &Axes,
    ) -> std::result::Result<f64, String> {
        // Unit conversions leave a restated position a hair off.
        let goes = |axis: usize| (end[axis] - start[axis]).abs() > SAME;
        let only_rotary = motion == Motion::Linear && !(0..3).any(goes) && goes(3);
        let feed = if only_rotary {
            self.state.written_feed
        } else {
            self.state.feed
        };
        match feed {
            Some(feed) if feed > 0.0 => Ok(feed),
            _ => Err("feed move without a feed rate".into()),
        }
    }

    fn arc(
        &self,
        block: &Block,
        ccw: bool,
        start: &Axes,
        end: &Axes,
    ) -> std::result::Result<Motion, String> {
        let plane = self.state.plane;
        let [u, v, w] = plane_axes(plane);
        let from = [start[u], start[v]];
        let to = [end[u], end[v]];
        let closed = (to[0] - from[0]).hypot(to[1] - from[1]) < SAME;

        if block.turns.is_some_and(|turns| turns != 1.0) {
            return Err("arcs of several turns (P) are not supported".into());
        }
        if block.offsets[w].is_some_and(|offset| offset != 0.0) {
            return Err("arc center offset is outside the plane".into());
        }
        let offsets = [block.offsets[u], block.offsets[v]];
        let center = match (offsets, block.radius) {
            ([None, None], None) => return Err("arc without center or radius".into()),
            ([None, None], Some(_)) if closed => {
                return Err("R arc ends where it starts".into())
            }
            ([None, None], Some(radius)) => center_from_radius(from, to, self.length(radius), ccw)?,
            (_, Some(_)) => return Err("arc has both a center and a radius".into()),
            (_, None) => {
                let [du, dv] = offsets.map(|o| self.length(o.unwrap_or(0.0)));
                let center = [from[0] + du, from[1] + dv];
                let end_radius = (to[0] - center[0]).hypot(to[1] - center[1]);
                if (du.hypot(dv) - end_radius).abs() > ARC_TOLERANCE + SAME {
                    return Err("arc start and end radii differ".into());
                }
                center
            }
        };

        let angle = |p: [f64; 2]| (p[1] - center[1]).atan2(p[0] - center[0]).to_degrees();
        let turn = angle(to) - angle(from);
        let sweep = match (closed, ccw) {
            (true, true) => 360.0,
            (true, false) => -360.0,
            (false, true) => turn.rem_euclid(360.0),
            (false, false) => -(-turn).rem_euclid(360.0),
        };

        let mut point = [0.0; 3];
        point[u] = center[0];
        point[v] = center[1];
        point[w] = start[w];
        Ok(Motion::Arc {
            plane,
            center: point,
            sweep,
        })
    }
}

fn known(position: [Option<f64>; 4]) -> Option<Axes> {
    let mut axes = [0.0; 4];
    for (axis, value) in axes.iter_mut().zip(position) {
        *axis = value?;
    }
    Some(axes)
}

/// A positive radius gives the arc of at most half a turn.
fn center_from_radius(
    from: [f64; 2],
    to: [f64; 2],
    radius: f64,
    ccw: bool,
) -> std::result::Result<[f64; 2], String> {
    let (du, dv) = (to[0] - from[0], to[1] - from[1]);
    let chord = du.hypot(dv);
    let half = chord / 2.0;
    if half - radius.abs() > ARC_TOLERANCE + SAME {
        return Err("R is too short to reach the end point".into());
    }
    // Distance of the center from the chord, left of travel when positive.
    let rise = (radius * radius - half * half).max(0.0).sqrt();
    let rise = if ccw == (radius > 0.0) { rise } else { -rise };
    Ok([
        from[0] + du / 2.0 - rise * dv / chord,
        from[1] + dv / 2.0 + rise * du / chord,
    ])
}
