//! Which relinks may skip turns of A. Skipped turns must be gone for free
//! before anything depends on where A is. Only the return_a and drop_turns
//! lines do that, and they leave the turns on the table: so only where A is
//! endless.

use crate::gcode::{a_line, after_drop_turns, after_return_a, Program};
use crate::machine::Machine;

/// The next line that matters for turns that are skipped.
#[derive(Clone, Copy)]
enum Next {
    /// The return_a line: it drops them, and goes by what is left.
    Return,
    /// The drop_turns line: it drops them, if both A are left the same.
    Drop,
    /// M6, an unknown M code, G92 A, the end, and G28, G30 and G53 that move A,
    /// as their way depends on all of it: they would have to be turned back.
    Stays,
}

pub(super) struct Turns {
    /// Per line: the first such line from it on.
    next: Vec<Option<(usize, Next)>>,
    /// The last line that homes A.
    last_home: Option<usize>,
    endless: bool,
    /// Turns skipped since the line of `Next` that is named here.
    skipped: (Option<usize>, i32),
}

impl Turns {
    pub(super) fn new(program: &Program, machine: &Machine) -> Turns {
        let mut next = vec![None; program.lines.len()];
        let (mut following, mut last_home) = (None, None);
        for (i, line) in program.lines.iter().enumerate().rev() {
            let a = a_line(&line.text, &machine.dialect);
            let kind = if a.returns {
                Some(Next::Return)
            } else if a.drops_turns {
                Some(Next::Drop)
            } else {
                (a.loses || a.homes || a.renames || a.ends).then_some(Next::Stays)
            };
            if a.homes && last_home.is_none() {
                last_home = Some(i);
            }
            following = kind.map(|kind| (i, kind)).or(following);
            next[i] = following;
        }
        let endless = machine.rotary.as_ref().is_some_and(|a| a.endless);
        Turns { next, last_home, endless, skipped: (None, 0) }
    }

    /// Of `turns` that a relink ending on `line` could leave out, as many as it
    /// may.
    pub(super) fn allowed(&self, program: &Program, line: usize, mut turns: i32) -> i32 {
        let event = self.next.get(line).copied().flatten();
        let before = self.before(event);
        while turns != 0 && !self.gone(program, event, before + turns) {
            turns -= turns.signum();
        }
        turns
    }

    /// A relink ending on `line` leaves out this many turns.
    pub(super) fn skip(&mut self, line: usize, turns: i32) {
        let event = self.next.get(line).copied().flatten();
        self.skipped = (event.map(|e| e.0), self.before(event) + turns);
    }

    fn before(&self, event: Option<(usize, Next)>) -> i32 {
        let same = event.is_some_and(|e| self.skipped.0 == Some(e.0));
        if same {
            self.skipped.1
        } else {
            0
        }
    }

    /// May the output be `behind` turns short of the input from here on?
    fn gone(&self, program: &Program, event: Option<(usize, Next)>, behind: i32) -> bool {
        if behind == 0 {
            return true;
        }
        let Some((at, kind)) = event else {
            return false;
        };
        if !self.endless {
            return false;
        }
        let less = 360.0 * f64::from(behind);
        // What A is to the program before that line.
        let seen = (at.checked_sub(1).and_then(|i| program.lines.get(i)))
            .and_then(|l| l.state_after.position[3].map(|a| a - l.state_after.shift[3]));
        // The return_a and drop_turns lines must leave the same of both.
        let same = |left: fn(f64) -> f64| {
            seen.is_some_and(|seen| (left(seen) - left(seen - less)).abs() < 1.0)
        };
        match kind {
            Next::Stays => false,
            // It goes by A on the machine, which has an offset that is not known
            // here. A turn that stays keeps the sign, and so the way, the same.
            Next::Return => {
                same(after_return_a) && seen.is_some_and(|seen| (seen - less).abs() >= 360.0)
            }
            // Homing later would find the turns again.
            Next::Drop => self.last_home.map_or(true, |home| home < at) && same(after_drop_turns),
        }
    }
}
