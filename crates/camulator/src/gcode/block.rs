//! The words of one line, and what they say.

use std::ops::Range;

use super::{Plane, AXIS_LETTERS, OFFSET_LETTERS, SAME};

/// Fails with what is wrong with a line; the caller adds which line.
pub(super) type LineResult<T> = std::result::Result<T, String>;

// ---------------------------------------------------------------- tokens

struct Scanner<'a> {
    text: &'a str,
    at: usize,
    unclosed_comment: bool,
    /// Where the last number read begins.
    number_from: usize,
}

impl<'a> Scanner<'a> {
    fn new(text: &'a str) -> Self {
        Scanner {
            text,
            at: 0,
            unclosed_comment: false,
            number_from: 0,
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

    /// The next upper case letter and its number. A '%' counts as a word too.
    fn next_word(&mut self) -> LineResult<Option<(u8, f64)>> {
        loop {
            self.skip_while(|b| b.is_ascii_whitespace());
            match self.peek() {
                None => return Ok(None),
                Some(b';') => self.at = self.text.len(),
                Some(b'(') => self.skip_comment(),
                Some(b'%') => {
                    self.at += 1;
                    return Ok(Some((b'%', 0.0)));
                }
                Some(b'#' | b'[' | b']') => {
                    return Err("variables and expressions are not supported".into())
                }
                Some(b) if b.is_ascii_alphabetic() => {
                    self.at += 1;
                    let letter = b.to_ascii_uppercase();
                    return Ok(Some((letter, self.number(letter)?)));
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

    fn number(&mut self, letter: u8) -> LineResult<f64> {
        self.skip_while(|b| b == b' ' || b == b'\t');
        let from = self.at;
        self.number_from = from;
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

/// Where the number of the line's A word is.
pub(super) fn a_number(text: &str) -> Option<Range<usize>> {
    let mut scanner = Scanner::new(text);
    while let Ok(Some((letter, _))) = scanner.next_word() {
        if letter == b'A' {
            return Some(scanner.number_from..scanner.at);
        }
    }
    None
}

// ---------------------------------------------------------------- words

/// The words of a line other than its line number, in a fixed order, so that
/// two ways of writing the same command compare equal.
#[derive(PartialEq)]
pub(super) struct Words(Vec<(u8, f64)>);

impl Words {
    /// The flag is true when a comment was left unclosed.
    pub(super) fn read(text: &str) -> LineResult<(Words, bool)> {
        let mut words = Vec::new();
        let mut scanner = Scanner::new(text);
        while let Some(word) = scanner.next_word()? {
            if word.0 != b'N' {
                words.push(word);
            }
        }
        words.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.total_cmp(&b.1)));
        Ok((Words(words), scanner.unclosed_comment))
    }

    pub(super) fn has(&self, letter: u8) -> bool {
        self.0.iter().any(|word| word.0 == letter)
    }
}

/// The machine's command for dropping whole turns, the drop_turns or the
/// return_a one.
pub(super) struct DropTurns {
    words: Words,
}

impl DropTurns {
    pub(super) fn read(setting: &str) -> LineResult<DropTurns> {
        let (words, _) = Words::read(setting)?;
        let drop_turns = DropTurns { words };
        if !drop_turns.words.has(b'A') {
            return Err(format!("{setting:?} does not name the A axis"));
        }
        Ok(drop_turns)
    }

    /// The setting of a command that also returns A to zero.
    pub(super) fn read_return(setting: &str) -> LineResult<DropTurns> {
        let command = DropTurns::read(setting)?;
        if !command.words.0.contains(&(b'A', 0.0)) {
            return Err(format!("{setting:?} does not turn A to 0"));
        }
        Ok(command)
    }

    /// Whether the line is this command, and then whether it has an unclosed
    /// comment.
    pub(super) fn matches(&self, line: &str) -> Option<bool> {
        match Words::read(line) {
            Ok((words, unclosed)) if words == self.words => Some(unclosed),
            _ => None,
        }
    }
}

#[derive(Clone, Copy)]
pub(super) enum G92 {
    /// G92: rename the current position.
    Set,
    /// G92.1 and G92.2.
    Clear,
}

/// The words of one line, sorted by what they do.
#[derive(Default)]
pub(super) struct Block {
    pub(super) motion: Option<u8>,
    pub(super) plane: Option<Plane>,
    pub(super) inches: Option<bool>,
    pub(super) absolute: Option<bool>,
    pub(super) feed: Option<f64>,
    pub(super) tool: Option<u32>,
    /// As written, not yet converted from inches.
    pub(super) axes: [Option<f64>; 4],
    pub(super) offsets: [Option<f64>; 3],
    pub(super) radius: Option<f64>,
    pub(super) turns: Option<f64>,
    /// G28, G30 or G53.
    pub(super) home: bool,
    /// G53: the axis words are a move in machine coordinates.
    pub(super) machine_coords: bool,
    pub(super) dwell: bool,
    pub(super) g92: Option<G92>,
    /// One bit for each letter seen, other than G and M.
    pub(super) letters: u32,
    pub(super) cancel_motion: bool,
    pub(super) change_tool: bool,
    pub(super) ends_program: bool,
    /// Has a command that is neither motion nor a mode.
    pub(super) other: bool,
    pub(super) unknown_codes: Vec<f64>,
    pub(super) unclosed_comment: bool,
}

impl Block {
    pub(super) fn read(text: &str) -> LineResult<Block> {
        let mut block = Block::default();
        let mut scanner = Scanner::new(text);
        while let Some((letter, value)) = scanner.next_word()? {
            if letter == b'%' {
                block.other = true;
            } else {
                block.add(letter, value)?;
            }
        }
        block.unclosed_comment = scanner.unclosed_comment;
        block.check_combinations()?;
        Ok(block)
    }

    /// Refuses codes that cannot share a line.
    fn check_combinations(&self) -> LineResult<()> {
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

    fn add(&mut self, letter: u8, value: f64) -> LineResult<()> {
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

    fn add_g(&mut self, value: f64) -> LineResult<()> {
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

    fn add_m(&mut self, value: f64) -> LineResult<()> {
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

    pub(super) fn has_axes(&self) -> bool {
        self.axes.iter().any(Option::is_some)
    }

    /// False when the line's axis words are not a destination.
    pub(super) fn axes_are_targets(&self) -> bool {
        !self.home && !self.dwell && !matches!(self.g92, Some(G92::Set))
    }

    pub(super) fn has_center(&self) -> bool {
        self.radius.is_some() || self.offsets.iter().any(Option::is_some)
    }

    pub(super) fn sets_mode(&self) -> bool {
        self.motion.is_some()
            || self.plane.is_some()
            || self.inches.is_some()
            || self.absolute.is_some()
            || self.feed.is_some()
    }
}

/// Records a code, refusing a second one of the same kind.
fn set_mode<T>(slot: &mut Option<T>, value: T, kind: &str) -> LineResult<()> {
    match slot.replace(value) {
        None => Ok(()),
        Some(_) => Err(format!("two {kind} codes on one line")),
    }
}

pub(super) fn without_bom(line: &str) -> &str {
    line.strip_prefix('\u{feff}').unwrap_or(line)
}
