//! Puts the controller's modes back after new lines.

use super::line::{fitted, number, plane_code};
use super::{NextLine, Writer};
use crate::gcode::{ControllerState, FWord};
use crate::geom::Result;

impl Writer<'_> {
    /// After new lines: sets what the replaced lines had set, so that the lines
    /// kept from here on mean what they did. `target` is what the controller
    /// remembered after the replaced lines in the input.
    ///
    /// G2 and G3 are left to the next line that relies on them, and so is G1 in
    /// G93, where it may not stand without its own F. F is never on a line with
    /// G0, except to set the speed of G0 where that has its own, see Firmware:
    /// there an F on a G0 line is that of G0 alone. A kept line then finds the
    /// speed it had.
    pub(super) fn restore(&mut self, target: &ControllerState, next: NextLine) -> Result<()> {
        self.set_feed_mode(target.inverse_time)?;
        self.restore_rapid_feed(target)?;

        // The kept lines get the very feed they had.
        let speed = target.feed.map(|f| f.mm).filter(|&f| self.modes.feed.map(|g| g.mm) != Some(f));
        let f_word = speed.map(|speed| {
            let text = number(speed, 6);
            self.modes.feed = text.parse().ok().map(FWord::in_mm);
            format!("F{text}")
        });
        // With a G0, G2 or G3 to come, F goes on a line of its own. A machine
        // with a speed of G0 reads such a line as G1.
        let f_alone = target.motion != Some(1);
        if let Some(word) = f_word.as_ref().filter(|_| f_alone) {
            self.push_words(std::slice::from_ref(word))?;
            self.modes.motion = None;
        }

        // The modes that differ, on one line.
        let mut words = Vec::new();
        let relies = matches!(next, NextLine::MayRelyOnMotion);
        if let Some(code @ (0 | 1)) = target.motion.filter(|_| relies) {
            if self.modes.motion != target.motion && !(code == 1 && target.inverse_time) {
                words.push(format!("G{code}"));
                self.modes.motion = target.motion;
            }
        }
        if !f_alone {
            words.extend(f_word);
        }
        if self.modes.plane != target.plane {
            words.push(plane_code(target.plane).to_string());
            self.modes.plane = target.plane;
        }
        if self.modes.absolute != target.absolute {
            words.push(if target.absolute { "G90" } else { "G91" }.to_string());
            self.modes.absolute = target.absolute;
        }
        self.push_mode_words(words)
    }

    fn restore_rapid_feed(&mut self, target: &ControllerState) -> Result<()> {
        // Known wherever a new G0 has set it.
        let rapid_feed = target.rapid_feed.map(|f| f.mm);
        if let Some(speed) = rapid_feed.filter(|&f| self.modes.rapid_feed.map(|g| g.mm) != Some(f)) {
            let text = number(speed, 6);
            self.modes.rapid_feed = text.parse().ok().map(FWord::in_mm);
            self.push_words(&["G0".to_string(), format!("F{text}")])?;
            self.modes.motion = Some(0);
        }
        Ok(())
    }

    /// On one line if the machine reads it so and it fits, else each on its own.
    fn push_mode_words(&mut self, mut words: Vec<String>) -> Result<()> {
        // A machine with a speed of G0 takes only F from a line that begins with
        // F: the words behind it would be lost.
        let own_rapid_feed = self.machine.dialect.firmware.own_rapid_feed();
        if own_rapid_feed && words.len() > 1 && words[0].starts_with('F') {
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
