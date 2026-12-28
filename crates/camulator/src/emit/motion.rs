//! Writes new motion lines and their F.

use super::line::{fitted, inverse_time, number, MotionLine, COORDINATE_DECIMALS};
use super::Writer;
use crate::gcode::{Feed, Motion, AXIS_LETTERS};
use crate::geom::{Error, Result};

/// Of each line that states drifted axes in G93: too short to matter, yet not
/// so fast that F would be unusable.
const CORRECTION_MINUTES: f64 = 1e-6;

impl Writer<'_> {
    /// Writes a move, unless it has no word to say. False if not written.
    pub(super) fn motion_line(&mut self, mut line: MotionLine) -> Result<bool> {
        // A as the output has it.
        let skipped_degrees = 360.0 * self.output.behind.program as f64;
        line.from[3] -= skipped_degrees;
        line.to[3] -= skipped_degrees;

        let own_f = self.own_f(line.feed)?;
        let (code, words) =
            line.words(self.machine, self.shift(), self.output.modes.plane, own_f.as_deref());
        self.output.follow(line, &words, self.shift());
        if words.is_empty() {
            return Ok(false);
        }

        let f_word = self.feed_word(line.feed, own_f, code)?;
        self.begin_wrap()?;
        self.push_with_feed(code, words, f_word)?;
        Ok(true)
    }

    /// Lines kept after new ones start where the program is: a circle would not
    /// close, or an arc would have another center. So what new lines lost by
    /// getting fewer decimals is made up with lines of their own.
    pub(super) fn arrive(&mut self) -> Result<()> {
        let off = self.output.drifted();
        if off.is_empty() {
            return Ok(());
        }

        // No arc: for so short a way a straight line serves.
        let last = self.output.last;
        let code = u8::from(last.motion != Motion::Rapid);
        let shift = self.shift();
        let words: Vec<String> = off
            .iter()
            .map(|&k| {
                let value = number(last.to[k] - shift[k], COORDINATE_DECIMALS);
                format!("{}{value}", char::from(AXIS_LETTERS[k]))
            })
            .collect();
        let under_code = |axes: &[String]| {
            let mut line = vec![format!("G{code}")];
            line.extend_from_slice(axes);
            line
        };

        // In G93 the time of so short a way is all but nothing.
        let feed = last.feed.map(|had| match had {
            Feed::Minutes(_) => Feed::Minutes(CORRECTION_MINUTES),
            other => other,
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
            self.push_with_feed(code, line, f_word)?;
        }
        self.output.arrived();
        Ok(())
    }

    /// The F word that a line must have, whatever was written before: in G93.
    /// Feed::Rapid is that of an original G0, which is never written anew.
    fn own_f(&self, feed: Option<Feed>) -> Result<Option<String>> {
        let Some(Feed::Minutes(minutes)) = feed else {
            return Ok(None);
        };
        match inverse_time(minutes) {
            Some(word) => Ok(Some(word)),
            None => Err(Error::at(self.source, "an inverse time feed cannot be written")),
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
        let Some(wanted) = feed else {
            return Ok(None);
        };
        self.set_feed_mode(matches!(wanted, Feed::Minutes(_)))?;
        let Feed::Speed(speed) = wanted else {
            return Ok(own_f);
        };
        let text = self.number(speed);
        // What the controller has for the speed of G0, or of the other moves.
        let modes = &self.output.modes;
        let own_speed = code == 0 && self.machine.dialect.firmware.own_rapid_feed();
        let current = if own_speed { modes.rapid_feed } else { modes.feed };
        if current.is_some_and(|old| self.number(old.mm) == text) {
            return Ok(None);
        }
        match text.parse::<f64>() {
            Ok(value) if value > 0.0 => Ok(Some(format!("F{text}"))),
            _ => Err(Error::at(self.source, "a feed rate rounds to zero")),
        }
    }

    /// Writes G93 or G94 if the controller is not in that mode.
    pub(super) fn set_feed_mode(&mut self, inverse_time: bool) -> Result<()> {
        if self.output.modes.inverse_time != inverse_time {
            self.push_words(&[if inverse_time { "G93" } else { "G94" }.to_string()])?;
        }
        Ok(())
    }

    /// A move line. In G94, F goes on a line of its own before it if need be,
    /// that of a G0 with its G code: a bare F would be that of G1.
    fn push_with_feed(
        &mut self,
        code: u8,
        mut words: Vec<String>,
        feed: Option<String>,
    ) -> Result<()> {
        if let Some(f_word) = feed {
            words.push(f_word);
            // An F that counts for its line only must stay on it.
            if !self.output.modes.inverse_time && fitted(&words, self.machine).is_none() {
                let mut alone = words.split_off(words.len() - 1);
                if code == 0 && self.machine.dialect.firmware.own_rapid_feed() {
                    alone.insert(0, "G0".to_string());
                }
                self.push_words(&alone)?;
            }
        }
        self.push_words(&words)
    }
}
