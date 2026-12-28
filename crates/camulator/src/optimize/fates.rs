//! What the plan does to each line, for the before/after view.

use super::{Plan, Replacement, FLOAT_ERROR};
use crate::gcode::Program;

/// What became of an original line. For the before/after view.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LineFate {
    Kept,
    Split,
    MadeRapid,
    Deleted,
    /// At least a part of it got a lower F.
    Slowed,
}

/// What the edits do to the move of one line.
#[derive(Clone, Copy, Default)]
struct Covered {
    /// How much of the move they replace, 0 to 1 in t of Move::at.
    share: f64,
    relinked: bool,
    slowed: bool,
}

/// What the plan does to each line of the program, one entry per line.
pub fn line_fates(program: &Program, plan: &Plan) -> Vec<LineFate> {
    // Per line: what the edits do to its move.
    let mut covered = vec![Covered::default(); program.lines.len()];
    for edit in &plan.edits {
        let relink = matches!(edit.replacement, Replacement::Relink { .. });
        let slow = matches!(edit.replacement, Replacement::Slow { .. });
        for id in edit.from.move_id..=edit.to.move_id {
            let Some(m) = program.moves.get(id as usize) else {
                break;
            };
            let from = if id == edit.from.move_id { edit.from.t } else { 0.0 };
            let to = if id == edit.to.move_id { edit.to.t } else { 1.0 };
            if let Some(line) = covered.get_mut(m.line as usize) {
                line.share += (to - from).max(0.0);
                line.relinked |= relink;
                line.slowed |= slow;
            }
        }
    }
    covered
        .into_iter()
        .map(|line| {
            if line.share <= 0.0 {
                LineFate::Kept
            } else if line.slowed {
                LineFate::Slowed
            } else if line.share < 1.0 - FLOAT_ERROR {
                LineFate::Split
            } else if line.relinked {
                LineFate::Deleted
            } else {
                LineFate::MadeRapid
            }
        })
        .collect()
}
