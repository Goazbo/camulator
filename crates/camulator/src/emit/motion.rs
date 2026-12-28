//! Writes new motion lines and their F.

use super::line::{fitted, inverse_time, number, MotionLine, COORDINATE_DECIMALS};
use super::Writer;
use crate::gcode::{FWord, Feed, Motion, AXIS_LETTERS};
use crate::geom::{Error, Result};

/// Of each line that states drifted axes in G93: too short to matter, yet not
/// so fast that F would be unusable.
const CORRECTION_MINUTES: f64 = 1e-6;

/// A position off by no more than this on each axis is the same to the parser,
/// whose limit is 1e-6 over two axes. 6 decimals always keep within it.
const SAME_PLACE: f64 = 6e-7;

impl Writer<'_> {
    /// Writes a move, unless it has no word to say. False if not written.
    pub(super) fn motion_line(&mut self, mut line: MotionLine) -> Result<bool> {
        // A as the output has it.
        let skipped_degrees = 360.0 * self.behind.program as f64;
        line.from[3] -= skipped_degrees;
        line.to[3] -= skipped_degrees;

        let own_f = self.own_f(line.feed)?;
        let (code, words) =
            line.words(self.machine, self.shift(), self.modes.plane, own_f.as_deref());
        self.follow_drift(&line, &words);
        if words.is_empty() {
            return Ok(false);
        }

        // The controller's modes are now those of this line.
        if let Motion::Arc { plane, .. } = line.motion {
            if code > 1 {
                self.modes.plane = plane;
            }
        }
        let f_word = self.feed_word(line.feed, own_f, code)?;
        self.begin_wrap()?;
        self.modes.motion = Some(code);
        self.push_with_feed(words, f_word)?;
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
    pub(super) fn arrive(&mut self) -> Result<()> {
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
        let under_code = |axes: &[String]| {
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
        let together = under_code(&words);
        let mut all = together.clone();
        all.extend(own_f.clone());
        let lines = if fitted(&all, self.machine).is_some() {
            vec![together]
        } else {
            words.chunks(1).map(under_code).collect()
        };
        // Also after a kept line that went back to G91.
        for line in lines {
            self.begin_wrap()?;
            let f_word = self.feed_word(feed, own_f.clone(), code)?;
            self.modes.motion = Some(code);
            self.push_with_feed(line, f_word)?;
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
    fn current_feed(&mut self, code: u8) -> &mut Option<FWord> {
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
        if current.is_some_and(|old| self.number(old.mm) == text) {
            return Ok(None);
        }
        match text.parse::<f64>() {
            Ok(value) if value > 0.0 => {
                *self.current_feed(code) = Some(FWord::in_mm(value));
                Ok(Some(format!("F{text}")))
            }
            _ => Err(Error::at(self.source, "a feed rate rounds to zero")),
        }
    }

    /// Writes G93 or G94 if the controller is not in that mode.
    pub(super) fn set_feed_mode(&mut self, inverse_time: bool) -> Result<()> {
        if self.modes.inverse_time != inverse_time {
            self.push_words(&[if inverse_time { "G93" } else { "G94" }.to_string()])?;
            self.modes.inverse_time = inverse_time;
            self.modes.feed = None;
        }
        Ok(())
    }

    /// A move line. In G94, F goes on a line of its own before it if need be,
    /// that of a G0 with its G code: a bare F would be that of G1.
    fn push_with_feed(&mut self, mut words: Vec<String>, feed: Option<String>) -> Result<()> {
        if let Some(feed) = feed {
            words.push(feed);
            // An F that counts for its line only must stay on it.
            let stays = self.modes.inverse_time
                || self.modes.motion == Some(0) && self.machine.dialect.firmware.rapid_f_per_line();
            if !stays && fitted(&words, self.machine).is_none() {
                let mut alone = words.split_off(words.len() - 1);
                if self.modes.motion == Some(0) && self.machine.dialect.firmware.own_rapid_feed() {
                    alone.insert(0, "G0".to_string());
                }
                self.push_words(&alone)?;
            }
        }
        self.push_words(&words)
    }
}
