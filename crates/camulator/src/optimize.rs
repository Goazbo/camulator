//! Decides what to change; produces an edit plan, not text (emit writes that).
//!
//! An edit replaces a part of the program, from one point of a move to a later
//! point of the same or a later move. There are two passes:
//!
//! 1. air: each run of segments that cut nothing becomes G0 along the same path,
//!    or one retract, travel and way down ("relink").
//! 2. slow: each part of a feed move with too high a load gets a lower F.
//!
//! For example, where "G1 X30 F500" leaves the stock at X23.5, the plan says
//! "the part of this move from there on: Rapid", and emit writes
//!
//! ```text
//! G1 X23.5 F500
//! G0 X30
//! ```
//!
//! Nothing is changed that the simulation cannot be sure of: see
//! clarified_architecture.txt section 6.

use crate::analysis::Analysis;
use crate::gcode::{Feed, Program};
use crate::geom::{Axes, Error, LineId, MoveId, Result};
use crate::machine::Machine;
use crate::segment::Segment;
use crate::stock::Stock;

mod air;
mod fates;
mod heights;
mod settings;
mod slow;
mod turns;

use air::{editable, Planner};
pub use fates::{line_fates, LineFate};
pub(crate) use heights::{check_retract, MIN_GAP};
pub use heights::{heights, Heights};
pub(crate) use settings::setting_problems;
pub use settings::{OptimizeSettings, SlowDown};

/// A position inside the program: a move and a t of Move::at.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cursor {
    pub move_id: MoveId,
    pub t: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Replacement {
    /// The same path, as G0. Within one straight move; on a machine whose G0 is
    /// not straight, only one axis may change in it.
    Rapid,
    /// Retract to clear_z, travel, go down.
    /// It ends `turns` whole turns of A short of where the replaced moves end.
    Relink { clear_z: f64, plunge_from_z: f64, plunge_feed: f64, turns: i32 },
    /// The same path at this feed, whose minutes are those of this part.
    /// Within one feed move.
    Slow { feed: Feed },
}

#[derive(Clone, Debug, PartialEq)]
pub struct Edit {
    pub from: Cursor,
    pub to: Cursor,
    pub replacement: Replacement,
}

/// Of the line in Plan::stopped_at, to follow its number.
pub const STOPPED: &str =
    "cuts where X, Y, Z or A was never stated, so nothing after it was made faster";

/// In program order, never overlapping. Empty means change nothing.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Plan {
    pub edits: Vec<Edit>,
    /// The line that cuts from a place the program has not stated. What it
    /// removes there may be wrong, so nothing from it on is made G0 or
    /// relinked.
    pub stopped_at: Option<LineId>,
    /// The retract height that the relinks were planned with: the one of the
    /// settings, or else the recommended one.
    pub retract_z: f64,
}

/// The edits that make the program faster. `segments` are those of the program
/// and `analysis` is of them.
pub fn plan(
    program: &Program,
    segments: &[Segment],
    analysis: &Analysis,
    machine: &Machine,
    stock: &Stock,
    settings: &OptimizeSettings,
) -> Result<Plan> {
    check_mm(program)?;
    if let Some((_, error)) = setting_problems(settings).into_iter().next() {
        return Err(error);
    }
    check_retract(program, machine, stock, settings.retract_z)?;
    let recommended = || heights(program, machine, stock).recommended;
    let retract_z = settings.retract_z.unwrap_or_else(recommended);
    if analysis.results.len() != segments.len() || analysis.past_ends.len() != segments.len() {
        return Err(Error::new("the analysis does not belong to these segments"));
    }
    let mut planner = Planner::new(program, segments, analysis, machine, settings, retract_z);
    // Before the runs are looked for: it ends them.
    let stopped_at = planner.stop_at_a_guessed_cut(analysis)?;
    let mut edits = planner.air_edits()?;
    if let Some(slow_down) = &settings.slow_down {
        let slowed = slow::edits(&planner, analysis, &edits, slow_down)?;
        edits.extend(slowed);
        // Neither list overlaps itself or the other.
        edits.sort_by(|a, b| {
            (a.from.move_id.cmp(&b.from.move_id)).then(a.from.t.total_cmp(&b.from.t))
        });
    }
    Ok(Plan { edits, stopped_at, retract_z })
}

/// Where a relink goes after its start: up to the retract height, over, down to
/// where the plunge starts, and the plunge to its end.
pub(crate) struct RelinkPath {
    pub(crate) up: Axes,
    pub(crate) over: Axes,
    pub(crate) down: Axes,
    pub(crate) end: Axes,
}

/// The path of a relink from `start` to `end` that leaves out `turns` whole turns
/// of A.
pub(crate) fn relink_path(
    start: Axes,
    end: Axes,
    turns: i32,
    clear_z: f64,
    plunge_from_z: f64,
) -> RelinkPath {
    let turned = [end[0], end[1], end[2], end[3] - 360.0 * f64::from(turns)];
    let at_height = |[x, y, _, a]: Axes, z: f64| [x, y, z, a];
    RelinkPath {
        up: at_height(start, clear_z),
        over: at_height(turned, clear_z),
        down: at_height(turned, plunge_from_z),
        end: turned,
    }
}

/// The whole turns that a move from A = `start` to `end` can leave out, so that
/// at most half a turn is left to go. Half a turn stays as it is.
fn whole_turns(start: f64, end: f64) -> i32 {
    let turns = (end - start) / 360.0;
    ((turns.abs() - 0.5 - FLOAT_ERROR).ceil().max(0.0) * turns.signum()) as i32
}

/// Only programs in mm throughout are optimized.
pub(crate) fn check_mm(program: &Program) -> Result<()> {
    match program.lines.iter().find(|line| line.state_after.inches) {
        Some(line) => Err(Error::at(line.id, "inch programs can be simulated but not optimized")),
        None => Ok(()),
    }
}

/// What the planner computes (positions, lengths, minutes, shares of a move and
/// of a turn) and finds closer than this differs only by floating point error.
const FLOAT_ERROR: f64 = 1e-9;

/// Does a G0 keep to the straight path between these points? On any machine it
/// does if at most one of X Y Z A changes.
pub(crate) fn rapid_keeps_to_path(machine: &Machine, from: &Axes, to: &Axes) -> bool {
    let changes = |&k: &usize| (to[k] - from[k]).abs() > FLOAT_ERROR;
    machine.rapid_is_straight || (0..4).filter(changes).count() <= 1
}
