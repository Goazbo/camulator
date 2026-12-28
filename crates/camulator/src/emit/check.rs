//! Whether an edit plan can be applied to its program at all.

use crate::gcode::{Feed, Motion, Move, Program};
use crate::geom::{Error, LineId, Result};
use crate::machine::Machine;
use crate::optimize::{check_mm, rapid_keeps_to_path, Cursor, Plan, Replacement};

/// Fails unless every edit is in order, covers only lines that may be changed, and
/// asks for something that the machine can do.
pub(super) fn check_plan(program: &Program, plan: &Plan, machine: &Machine) -> Result<()> {
    check_mm(program)?;
    let mut done: Option<Cursor> = None;
    for edit in &plan.edits {
        let (from, to) = (edit.from, edit.to);
        let (Some(first), Some(last)) = (cursor_move(program, from), cursor_move(program, to))
        else {
            return Err(Error::new("an edit names a position that does not exist"));
        };
        let line = first.line;
        if !is_before(from, to) {
            return Err(Error::at(line, "an edit does not end after it starts"));
        }
        if done.is_some_and(|previous_end| is_before(from, previous_end)) {
            return Err(Error::at(line, "edits overlap or are out of order"));
        }
        done = Some(to);
        // As the planner does: part of a G0 might not keep to the path of the
        // whole, and nothing here writes one.
        let cuts_a_g0 = |m: &Move, t: f64, edge: f64| m.motion == Motion::Rapid && t != edge;
        if cuts_a_g0(first, from.t, 0.0) || cuts_a_g0(last, to.t, 1.0) {
            return Err(Error::at(line, "an edit starts or ends inside a G0"));
        }
        check_lines(program, first.line, last.line)?;
        match edit.replacement {
            Replacement::Rapid => {
                if first.id != last.id || matches!(first.motion, Motion::Arc { .. }) {
                    return Err(Error::at(line, "only part of one straight move can become a G0"));
                }
                if !rapid_keeps_to_path(machine, &first.at(from.t), &first.at(to.t)) {
                    return Err(Error::at(line, "the G0 of this machine does not keep to the path"));
                }
            }
            Replacement::Slow { feed } => {
                if first.id != last.id || first.motion == Motion::Rapid {
                    return Err(Error::at(line, "only part of one feed move can be slowed"));
                }
                let usable = |value: f64| value.is_finite() && value > 0.0;
                if !matches!(feed, Feed::Speed(value) | Feed::Minutes(value) if usable(value)) {
                    return Err(Error::at(line, "a slowed part has an unusable feed"));
                }
            }
            Replacement::Relink {
                clear_z,
                plunge_from_z,
                plunge_feed,
                turns,
            } => {
                if turns != 0 && program.keeps_turns {
                    return Err(Error::at(line, "a relink skips turns that must be kept"));
                }
                let usable = clear_z.is_finite() && plunge_from_z.is_finite();
                if !(usable && plunge_feed.is_finite() && plunge_feed > 0.0) {
                    return Err(Error::at(line, "a relink has an unusable height or feed"));
                }
            }
        }
    }
    Ok(())
}

fn cursor_move(program: &Program, cursor: Cursor) -> Option<&Move> {
    let inside = (0.0..=1.0).contains(&cursor.t);
    program.moves.get(cursor.move_id as usize).filter(|_| inside)
}

fn is_before(a: Cursor, b: Cursor) -> bool {
    a.move_id < b.move_id || (a.move_id == b.move_id && a.t < b.t)
}

fn check_lines(program: &Program, first: LineId, last: LineId) -> Result<()> {
    let lines = &program.lines[first as usize..=last as usize];
    match lines.iter().find(|line| line.content.is_blocking()) {
        Some(line) => Err(Error::at(line.id, "an edit covers a line that must be kept")),
        None => Ok(()),
    }
}
