//! Which relinks may skip turns of A. Skipped turns must be gone for free
//! before anything depends on where A is. Only the return_a and drop_turns
//! lines do that: the controller forgets the turns, also when it homes later.
//! They stay on the table, so only where A is endless.

use crate::gcode::{a_line, after_drop_turns, after_return_a, OnA, Program};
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

/// A line that matters, and in which way.
#[derive(Clone, Copy)]
struct Event {
    line: usize,
    kind: Next,
}

pub(super) struct SkippedTurns {
    /// Per line: the first event from it on.
    next: Vec<Option<Event>>,
    endless: bool,
    /// The line of the event that `behind` counts up to.
    up_to: Option<usize>,
    /// The turns skipped since the event before that one.
    behind: i32,
}

impl SkippedTurns {
    pub(super) fn new(program: &Program, machine: &Machine) -> SkippedTurns {
        let mut next = vec![None; program.lines.len()];
        let mut following = None;
        for (i, line) in program.lines.iter().enumerate().rev() {
            let a = a_line(&line.text, &machine.dialect);
            let kind = match a.on_a {
                OnA::Returns => Some(Next::Return),
                OnA::DropsTurns => Some(Next::Drop),
                OnA::Homes | OnA::Renames => Some(Next::Stays),
                OnA::MovesTo(_) | OnA::Untouched => {
                    (a.may_move_a || a.ends_program).then_some(Next::Stays)
                }
            };
            following = kind.map(|found| Event { line: i, kind: found }).or(following);
            next[i] = following;
        }
        let endless = machine.rotary.endless;
        SkippedTurns { next, endless, up_to: None, behind: 0 }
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
        self.behind = self.before(event) + turns;
        self.up_to = event.map(|e| e.line);
    }

    /// The turns that are already skipped where the way is to `event`.
    fn before(&self, event: Option<Event>) -> i32 {
        let same = event.is_some_and(|e| self.up_to == Some(e.line));
        if same {
            self.behind
        } else {
            0
        }
    }

    /// May the output be `behind` turns short of the input from here on?
    fn gone(&self, program: &Program, next_event: Option<Event>, behind: i32) -> bool {
        if behind == 0 {
            return true;
        }
        let Some(event) = next_event else {
            return false;
        };
        if !self.endless {
            return false;
        }
        let less = 360.0 * f64::from(behind);
        // What A is to the program before that line.
        let seen = (event.line.checked_sub(1).and_then(|i| program.lines.get(i)))
            .and_then(|l| l.state_after.position[3].map(|a| a - l.state_after.shift[3]));
        // The return_a and drop_turns lines must leave the same of both.
        let same = |left: fn(f64) -> f64| {
            seen.is_some_and(|a| (left(a) - left(a - less)).abs() < 1.0)
        };
        match event.kind {
            Next::Stays => false,
            // It goes by A on the machine, which has an offset that is not known
            // here. A turn that stays keeps the sign, and so the way, the same.
            Next::Return => {
                same(after_return_a) && seen.is_some_and(|a| (a - less).abs() >= 360.0)
            }
            Next::Drop => same(after_drop_turns),
        }
    }
}
