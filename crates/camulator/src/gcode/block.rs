//! The words of one line, and what they say.

use std::ops::Range;

use super::{Plane, AXIS_LETTERS, OFFSET_LETTERS};

/// A code number in tenths this close to a whole one is that code.
const SAME_CODE: f64 = 1e-6;

/// Fails with what is wrong with a line; the caller adds which line.
pub(super) type LineResult<T> = std::result::Result<T, String>;

// ---------------------------------------------------------------- tokens

/// An upper case letter and its number, such as X12.5.
#[derive(Clone, Copy, PartialEq)]
struct Word {
    letter: u8,
    value: f64,
}

/// Reads the words of a line one after another, past spaces and comments.
struct Scanner<'a> {
    text: &'a str,
    /// The byte of `text` that is read next.
    at: usize,
    /// A '(' without its ')' has been passed.
    unclosed_comment: bool,
    /// The byte where the last number read begins.
    number_start: usize,
}

impl<'a> Scanner<'a> {
    fn new(text: &'a str) -> Self {
        Scanner {
            text,
            at: 0,
            unclosed_comment: false,
            number_start: 0,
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

    /// The next word. A '%' counts as a word too.
    fn next_word(&mut self) -> LineResult<Option<Word>> {
        loop {
            self.skip_while(|b| b.is_ascii_whitespace());
            match self.peek() {
                None => return Ok(None),
                Some(b';') => self.at = self.text.len(),
                Some(b'(') => self.skip_comment(),
                Some(b'%') => {
                    self.at += 1;
                    return Ok(Some(Word { letter: b'%', value: 0.0 }));
                }
                Some(b'#' | b'[' | b']') => {
                    return Err("variables and expressions are not supported".into())
                }
                Some(b) if b.is_ascii_alphabetic() => {
                    self.at += 1;
                    let letter = b.to_ascii_uppercase();
                    return Ok(Some(Word { letter, value: self.number(letter)? }));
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
        let start = self.at;
        self.number_start = start;
        if matches!(self.peek(), Some(b'+' | b'-')) {
            self.at += 1;
        }
        self.skip_while(|b| b.is_ascii_digit());
        if self.peek() == Some(b'.') {
            self.at += 1;
            self.skip_while(|b| b.is_ascii_digit());
        }
        match self.text[start..self.at].parse::<f64>() {
            Ok(value) if value.is_finite() => Ok(value),
            _ => Err(format!("{} needs a number", char::from(letter))),
        }
    }
}

/// The bytes of the line that are the number of its A word.
pub(super) fn a_number(text: &str) -> Option<Range<usize>> {
    let mut scanner = Scanner::new(text);
    while let Ok(Some(Word { letter, .. })) = scanner.next_word() {
        if letter == b'A' {
            return Some(scanner.number_start..scanner.at);
        }
    }
    None
}

/// Refuses a line that a Smoothieware machine would run differently from how
/// it reads, so that the simulation shows what the machine does.
///
/// Its firmware cuts a line up into commands at the G, M and T words. A word
/// that its command has no use for is dropped in silence, as are lower case
/// words and what follows a comment. It runs the commands in the order written,
/// while here the move is the last thing that a line does.
pub(super) fn check_smoothieware(text: &str) -> LineResult<()> {
    let words = words_read_by_smoothieware(text)?;
    if words.len() > 1 && words[0].letter == b'N' {
        return Err("this machine ignores lines with a line number: remove the numbers".into());
    }
    check_word_order(&words)
}

/// The words of the line. Fails if the machine would not see one of them.
fn words_read_by_smoothieware(text: &str) -> LineResult<Vec<Word>> {
    let mut words = Vec::new();
    let mut scanner = Scanner::new(text);
    while let Some(word) = scanner.next_word()? {
        if word.letter == b'%' {
            continue;
        }
        // Back from the number over the spaces, to just after the letter.
        let letter_end = text[..scanner.number_start].trim_end().len();
        let written = text[..letter_end].chars().next_back();
        if written.is_some_and(|c| c.is_ascii_lowercase()) {
            return Err("this machine ignores lower case letters".into());
        }
        if text[..letter_end].contains('(') {
            return Err("this machine ignores what follows a comment on the same line".into());
        }
        words.push(word);
    }
    Ok(words)
}

/// Fails if a word would be dropped, or a command run after what it should come
/// before.
fn check_word_order(words: &[Word]) -> LineResult<()> {
    let has_m = words.iter().any(|w| w.letter == b'M');
    // The G, M, T or S that the next words belong to. None is the motion in
    // effect.
    let mut command = None;
    // Whether axes or F came before.
    let mut used_axes_or_f = false;
    for (i, &word) in words.iter().enumerate() {
        let Word { letter, value } = word;
        match letter {
            // G90 and G91 are taken to the front of the line, wherever they are.
            b'G' if i > 0 && (value == 90.0 || value == 91.0) => {}
            // Another G, or a tool change, would come after the move.
            b'G' | b'M' if used_axes_or_f && (letter == b'G' || value == 6.0) => {
                return Err(format!(
                    "this machine does {}{value} after what is before it on the line: \
                    write it on a line of its own",
                    char::from(letter)
                ));
            }
            b'G' | b'M' | b'T' => command = Some(word),
            // S is a word of an M, but on its own at the start.
            b'S' if i == 0 || has_m => command = Some(word),
            b'X' | b'Y' | b'Z' | b'A' | b'F' | b'I' | b'J' | b'K' | b'R' => {
                let of_an_arc = matches!(letter, b'I' | b'J' | b'K' | b'R');
                let understood = match command {
                    // Motion, homing, G53 and the G92 family.
                    Some(Word { letter: b'G', value: code }) => {
                        (0.0..=3.0).contains(&code)
                            || [28.0, 30.0, 53.0].contains(&code)
                            || code.floor() == 92.0
                    }
                    Some(_) => false,
                    // A line that begins with F is a G1, and only F is taken.
                    None if i == 0 => !of_an_arc && (letter != b'F' || words.len() == 1),
                    None => true,
                };
                if !understood {
                    return Err(format!(
                        "this machine ignores or misreads {} here: write it after a G0, G1, G2 or G3",
                        char::from(letter)
                    ));
                }
                used_axes_or_f = true;
            }
            _ => {}
        }
    }
    Ok(())
}

// ---------------------------------------------------------------- words

/// The words of a line other than its line number, in a fixed order, so that
/// two ways of writing the same command compare equal.
#[derive(PartialEq)]
pub(super) struct Words(Vec<Word>);

impl Words {
    /// The flag is true when a comment was left unclosed.
    pub(super) fn read(text: &str) -> LineResult<(Words, bool)> {
        let mut words = Vec::new();
        let mut scanner = Scanner::new(text);
        while let Some(word) = scanner.next_word()? {
            if word.letter != b'N' {
                words.push(word);
            }
        }
        words.sort_by(|a, b| a.letter.cmp(&b.letter).then(a.value.total_cmp(&b.value)));
        Ok((Words(words), scanner.unclosed_comment))
    }

    pub(super) fn has(&self, letter: u8) -> bool {
        self.0.iter().any(|word| word.letter == letter)
    }

    pub(super) fn has_word(&self, letter: u8, value: f64) -> bool {
        self.0.contains(&Word { letter, value })
    }
}

#[derive(Clone, Copy)]
pub(super) enum G92 {
    /// G92: rename the current position.
    Set,
    /// G92.1 and G92.2.
    Clear,
}

/// What one line says: its words, sorted by what they do.
#[derive(Default)]
pub(super) struct Block {
    pub(super) motion: Option<u8>,
    pub(super) plane: Option<Plane>,
    pub(super) inches: Option<bool>,
    pub(super) absolute: Option<bool>,
    /// G93 or G94.
    pub(super) inverse_time: Option<bool>,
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
    /// G43 or G49: where the tip is depends on a table in the controller.
    pub(super) tool_length: bool,
    pub(super) unknown_m: Option<f64>,
    pub(super) unclosed_comment: bool,
}

impl Block {
    pub(super) fn read(text: &str) -> LineResult<Block> {
        let mut block = Block::default();
        let mut scanner = Scanner::new(text);
        while let Some(word) = scanner.next_word()? {
            if word.letter == b'%' {
                block.other = true;
            } else {
                block.add(word)?;
            }
        }
        block.unclosed_comment = scanner.unclosed_comment;
        block.check_combinations()?;
        Ok(block)
    }

    /// Refuses codes that cannot share a line.
    fn check_combinations(&self) -> LineResult<()> {
        // Some controllers move to the axis words of a G4, others wait.
        if self.dwell && (self.motion.is_some() || self.has_axes()) {
            return Err("G4 together with a move is not supported".into());
        }
        if let Some(code) = self.unknown_m.filter(|_| self.has_axes()) {
            return Err(format!("unknown code M{code} with axis words"));
        }
        match self.g92 {
            Some(G92::Set) if !self.has_axes() => Err("G92 without axis words".into()),
            Some(G92::Set) if self.motion.is_some() || self.home || self.dwell => {
                Err("G92 together with another use of the axis words".into())
            }
            _ => Ok(()),
        }
    }

    fn add(&mut self, word: Word) -> LineResult<()> {
        let Word { letter, value } = word;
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
                let name = char::from(letter);
                return Err(format!("{name} words are not supported: the only rotary axis is A"));
            }
            b'U' | b'V' | b'W' | b'E' => {
                return Err(format!("{} words are not supported", char::from(letter)));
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
        let code = if (value * 10.0 - tenths).abs() < SAME_CODE {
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
            930 => return set_mode(&mut self.inverse_time, true, "feed mode"),
            940 => return set_mode(&mut self.inverse_time, false, "feed mode"),
            920..=922 => {
                let kind = if code == 920 {
                    G92::Set
                } else {
                    G92::Clear
                };
                self.other = true;
                return set_mode(&mut self.g92, kind, "G92");
            }
            430 | 490 => {
                self.tool_length = true;
                self.other = true;
            }
            // Cancelling what is refused below, how corners are rounded, and
            // settings of the spindle and the drilling cycles.
            150 | 400 | 500 | 540 | 610 | 611 | 640 | 690 | 911 | 970 | 980 | 990 => {
                self.other = true
            }
            810..=890 if code % 10 == 0 => {
                return Err(format!("drilling cycle G{value} is not supported"))
            }
            // Any other may move the machine, or change what later lines mean.
            _ => return Err(format!("G{value} is not supported")),
        }
        Ok(())
    }

    fn add_m(&mut self, value: f64) -> LineResult<()> {
        self.other = true;
        // Hundredths of a code are no code.
        let code = if value.fract() == 0.0 { value as i64 } else { -1 };
        match code {
            // Stops, spindle, coolant, clamps, overrides.
            0 | 1 | 3..=5 | 7..=11 | 48..=53 | 60 => {}
            2 | 30 => self.ends_program = true,
            6 => self.change_tool = true,
            61 => return Err("M61 is not supported: change the tool with M6".into()),
            70..=73 => return Err(format!("saving modes with M{value} is not supported")),
            97..=99 => return Err(format!("subprogram call M{value} is not supported")),
            _ => self.unknown_m = Some(value),
        }
        Ok(())
    }

    pub(super) fn has_axes(&self) -> bool {
        self.axes.iter().any(Option::is_some)
    }

    /// Whether G28, G30 or G53 on this line moves the axis: one that it names,
    /// or any where it names none. But a bare G53 moves nothing.
    pub(super) fn homes(&self, axis: usize) -> bool {
        let all = !self.has_axes() && !self.machine_coords;
        self.home && (all || self.axes[axis].is_some())
    }

    /// False when the line's axis words are not a destination.
    pub(super) fn axes_are_targets(&self) -> bool {
        !self.home && !matches!(self.g92, Some(G92::Set))
    }

    pub(super) fn has_center(&self) -> bool {
        self.radius.is_some() || self.offsets.iter().any(Option::is_some)
    }

    pub(super) fn sets_mode(&self) -> bool {
        self.motion.is_some()
            || self.plane.is_some()
            || self.inches.is_some()
            || self.absolute.is_some()
            || self.inverse_time.is_some()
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
