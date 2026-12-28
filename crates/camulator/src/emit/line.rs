//! The text of lines: numbers, motion words, line length and line endings.

use crate::gcode::{plane_axes, Feed, Motion, Plane, AXIS_LETTERS, OFFSET_LETTERS};
use crate::geom::{Axes, AxisSet};
use crate::machine::Machine;

/// Decimals of new coordinates, unless the line gets too long. Enough to write
/// what the input says, so that the lines kept after new ones start where they
/// did, to within what the parser takes for the same place.
pub(super) const COORDINATE_DECIMALS: usize = 6;

/// A new motion line.
#[derive(Clone, Copy)]
pub(super) struct MotionLine {
    /// The sweep of an arc is that of this line.
    pub(super) motion: Motion,
    pub(super) from: Axes,
    pub(super) to: Axes,
    /// Axes to write even if they do not change.
    pub(super) stated: AxisSet,
    pub(super) feed: Option<Feed>,
}

impl MotionLine {
    pub(super) fn rapid(from: Axes, to: Axes, stated: AxisSet, feed: Option<Feed>) -> Self {
        MotionLine {
            motion: Motion::Rapid,
            from,
            to,
            stated,
            feed,
        }
    }

    /// The G code and the words of the move, without F. No words if it has
    /// nothing to say. `shift` and `current_plane` are what the controller has.
    /// `same_line` is a word that will have to fit on the line too.
    pub(super) fn words(
        &self,
        machine: &Machine,
        shift: Axes,
        current_plane: Plane,
        same_line: Option<&str>,
    ) -> (u8, Vec<String>) {
        // A line that does not fit gets fewer digits, down to the machine's.
        let mut decimals = COORDINATE_DECIMALS;
        loop {
            let (code, words) = self.words_with(decimals, machine, shift, current_plane);
            let mut all = words.clone();
            all.extend(same_line.map(str::to_string));
            if fitted(&all, machine).is_some() || decimals <= usize::from(machine.decimals) {
                break (code, words);
            }
            decimals -= 1;
        }
    }

    fn words_with(
        &self,
        decimals: usize,
        machine: &Machine,
        shift: Axes,
        current_plane: Plane,
    ) -> (u8, Vec<String>) {
        let mut code = match self.motion {
            Motion::Rapid => 0,
            Motion::Linear => 1,
            Motion::Arc { sweep, .. } if sweep > 0.0 => 3,
            Motion::Arc { .. } => 2,
        };
        let mut axes = Vec::new();
        for k in 0..4 {
            let written = |position: f64| number(position - shift[k], decimals);
            let text = written(self.to[k]);
            if self.stated[k] || text != written(self.from[k]) {
                axes.push((k, text));
            }
        }
        let mut offsets = Vec::new();
        if let Motion::Arc {
            plane,
            center,
            sweep,
        } = self.motion
        {
            let [u, v, _] = plane_axes(plane);
            let in_plane = [u, v];
            // In the order I, J, K.
            let mut by_letter = in_plane;
            by_letter.sort_unstable();
            for k in by_letter {
                let text = number(center[k] - self.from[k], decimals);
                offsets.push(format!("{}{text}", char::from(OFFSET_LETTERS[k])));
            }
            // Ends closer than the controller resolves would read as one.
            let [chord_u, chord_v] = in_plane.map(|k| self.to[k] - self.from[k]);
            if chord_u.hypot(chord_v) < 10.0_f64.powi(-i32::from(machine.decimals)) {
                if sweep.abs() < 180.0 {
                    // It would be read as a full circle.
                    code = 1;
                    offsets.clear();
                } else {
                    // Ends told apart might read as hardly any turn.
                    axes.retain(|word| !in_plane.contains(&word.0));
                }
            }
        }
        if axes.is_empty() && offsets.is_empty() {
            return (code, offsets);
        }

        let mut words = Vec::new();
        if let Motion::Arc { plane, .. } = self.motion {
            if code > 1 && plane != current_plane {
                words.push(plane_code(plane).to_string());
            }
        }
        words.push(format!("G{code}"));
        for (k, text) in axes {
            words.push(format!("{}{text}", char::from(AXIS_LETTERS[k])));
        }
        words.append(&mut offsets);
        (code, words)
    }
}

/// The words joined into a line within the limit, without spaces if needed.
pub(super) fn fitted(words: &[String], machine: &Machine) -> Option<String> {
    let limit = machine.dialect.max_line_length;
    let fits = |line: &String| limit.map_or(true, |longest| line.len() <= longest);
    Some(words.join(" "))
        .filter(fits)
        .or_else(|| Some(words.concat()).filter(fits))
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

/// The text with a G code added. None if it gets too long for the machine.
pub(super) fn with_code(text: &str, code: u8, machine: &Machine) -> Option<String> {
    let (before, after) = text.split_at(code_position(text));
    let length = text.trim_end_matches(['\r', '\n']).len();
    let word = format!("G{code}");
    let limit = machine.dialect.max_line_length;
    let fits = |added: usize| limit.map_or(true, |longest| length + added <= longest);
    if fits(word.len() + 1) {
        Some(format!("{before}{word} {after}"))
    } else if fits(word.len()) {
        Some(format!("{before}{word}{after}"))
    } else {
        None
    }
}

/// The F of a G93 line that takes these minutes, with 6 significant digits
/// whatever its size. None if there is no such number.
pub(super) fn inverse_time(minutes: f64) -> Option<String> {
    let value = 1.0 / minutes;
    if !(value.is_finite() && value > 0.0) {
        return None;
    }
    let decimals = (5.0 - value.log10().floor()).max(0.0) as usize;
    Some(format!("F{}", number(value, decimals)))
}

/// Without trailing zeros and never -0.
pub(super) fn number(value: f64, decimals: usize) -> String {
    let mut text = format!("{value:.decimals$}");
    if text.contains('.') {
        text.truncate(text.trim_end_matches('0').trim_end_matches('.').len());
    }
    if text == "-0" {
        text.remove(0);
    }
    text
}

/// The line ending of a text, empty if it has none.
pub(super) fn ending(text: &str) -> &'static str {
    if text.ends_with("\r\n") {
        "\r\n"
    } else if text.ends_with('\n') {
        "\n"
    } else {
        ""
    }
}

pub(super) fn plane_code(plane: Plane) -> &'static str {
    match plane {
        Plane::XY => "G17",
        Plane::ZX => "G18",
        Plane::YZ => "G19",
    }
}
