//! Writes the lines that replace a group of edits, and what is kept of the moves
//! that they only cover a part of.

use super::line::MotionLine;
use super::{Writer, NO_AXES};
use crate::gcode::{plane_axes, Feed, Line, LineContent, Motion, Move};
use crate::geom::{Axes, AxisSet, Result};
use crate::optimize::{relink_path, Cursor, Edit, RelinkPath, Replacement};

/// The community Makera firmware cuts an arc into pieces that are at most this
/// far off it, mm, and runs one shorter than such a piece at speed 0 in G93.
const ARC_ERROR: f64 = 0.002;

/// Whether that share of the arc is shorter than a piece, so that its chord is
/// within ARC_ERROR of it.
fn too_short_an_arc(m: &Move, share: f64) -> bool {
    let Motion::Arc { plane, center, .. } = m.motion else {
        return false;
    };
    let [u, v, _] = plane_axes(plane);
    let radius = (m.start[u] - center[u]).hypot(m.start[v] - center[v]);
    let piece = 2.0 * (ARC_ERROR * (2.0 * radius - ARC_ERROR)).max(0.0).sqrt();
    m.path_mm() * share < 1.01 * piece
}

impl Writer<'_> {
    /// Writes the lines of a group of edits with no line between them.
    pub(super) fn replace(&mut self, group: &[Edit]) -> Result<()> {
        let program = self.program;
        // Where the last edit ended.
        let mut done: Option<Cursor> = None;
        for edit in group {
            let first = &program.moves[edit.from.move_id as usize];
            let last = &program.moves[edit.to.move_id as usize];

            // What is kept of moves before this edit: the rest of the move where
            // the last one ended, and the start of this one's first.
            if let Some(end) = done.filter(|c| c.move_id != first.id && c.t < 1.0) {
                self.piece(&program.moves[end.move_id as usize], end.t, 1.0)?;
            }
            let kept_from = done.filter(|c| c.move_id == first.id).map_or(0.0, |c| c.t);
            if edit.from.t > kept_from {
                self.piece(first, kept_from, edit.from.t)?;
            }

            self.replacement(edit, first, last)?;

            // Lines without a move within the edit's lines are kept after it.
            for line in &program.lines[first.line as usize..=last.line as usize] {
                if !matches!(line.content, LineContent::Move { .. }) {
                    self.end_wrap()?;
                    if line.content == LineContent::ModeOnly {
                        self.feed_mode_before(line)?;
                    }
                    self.keep(line)?;
                }
            }
            done = Some(edit.to);
        }

        // What is left of the last move, and back to where kept lines expect.
        if let Some(end) = done.filter(|c| c.t < 1.0) {
            self.piece(&program.moves[end.move_id as usize], end.t, 1.0)?;
        }
        self.arrive()?;
        self.end_wrap()
    }

    fn replacement(&mut self, edit: &Edit, first: &Move, last: &Move) -> Result<()> {
        self.set_source(first.line);
        let (start, end) = (first.at(edit.from.t), last.at(edit.to.t));
        match edit.replacement {
            Replacement::Rapid => {
                let stated = self.stated_of(first);
                let speed = self.program.new_rapid(first.line);
                if self.motion_line(MotionLine::rapid(start, end, stated, speed))? {
                    self.stated_written = Some(first.id);
                }
            }
            Replacement::Slow { feed } => {
                self.part(first, edit.from.t, edit.to.t, Some(feed))?;
            }
            Replacement::Relink {
                clear_z,
                plunge_from_z,
                plunge_feed,
                turns,
            } => {
                let path = relink_path(start, end, turns, clear_z, plunge_from_z);
                self.relink(first, last, start, path, plunge_feed, turns)?;
            }
        }
        Ok(())
    }

    /// Writes a relink of the moves `first` to `last`: up, over, down as G0, then
    /// the plunge at its feed.
    fn relink(
        &mut self,
        first: &Move,
        last: &Move,
        start: Axes,
        path: RelinkPath,
        plunge_feed: f64,
        turns: i32,
    ) -> Result<()> {
        // The axes that a replaced line states are stated again, Z on the way up
        // and down, the others on the way over.
        let replaced = &self.program.moves[first.id as usize..=last.id as usize];
        let stated = replaced.iter().fold(NO_AXES, |so_far, m| so_far.or(m.stated));
        let only_z = AxisSet([false, false, stated[2], false]);
        let but_z = AxisSet([stated[0], stated[1], false, stated[3]]);
        let speed = self.program.new_rapid(first.line);
        self.motion_line(MotionLine::rapid(start, path.up, only_z, speed))?;
        self.motion_line(MotionLine::rapid(path.up, path.over, but_z, speed))?;
        self.motion_line(MotionLine::rapid(path.over, path.down, NO_AXES, speed))?;
        self.motion_line(MotionLine {
            motion: Motion::Linear,
            from: path.down,
            to: path.end,
            stated: NO_AXES,
            feed: Some(Feed::Speed(plunge_feed)),
        })?;
        self.stated_written = Some(last.id);
        // Only now: the lines above are written with their turns already off.
        self.output.behind.program += i64::from(turns);
        self.output.behind.machine += i64::from(turns);
        Ok(())
    }

    /// The axes the move's line states, unless a new line has had them already.
    fn stated_of(&self, m: &Move) -> AxisSet {
        if self.stated_written == Some(m.id) {
            NO_AXES
        } else {
            m.stated
        }
    }

    /// Writes the part of a move from a to b that is kept.
    fn piece(&mut self, m: &Move, a: f64, b: f64) -> Result<()> {
        self.part(m, a, b, self.piece_feed(m, a, b))
    }

    /// Writes the part of a move from a to b along its own path.
    fn part(&mut self, m: &Move, a: f64, b: f64, feed: Option<Feed>) -> Result<()> {
        self.set_source(m.line);
        let (from, to) = (m.at(a), m.at(b));
        let mut motion = m.motion;
        if let Motion::Arc { sweep, .. } = &mut motion {
            *sweep *= b - a;
        }
        // The community firmware would run a tiny arc in G93 at speed 0. A
        // straight line is as good there, see ARC_ERROR.
        let stalls = matches!(feed, Some(Feed::Minutes(_)))
            && self.machine.dialect.firmware.stalls_on_short_arcs();
        if stalls && too_short_an_arc(m, b - a) {
            motion = Motion::Linear;
        }
        let line = MotionLine {
            motion,
            from,
            to,
            stated: self.stated_of(m),
            feed,
        };
        if self.motion_line(line)? {
            self.stated_written = Some(m.id);
        }
        Ok(())
    }

    /// The feed that lets a piece of a move keep the speed of the whole.
    fn piece_feed(&self, m: &Move, a: f64, b: f64) -> Option<Feed> {
        match m.feed? {
            Feed::Speed(speed) => Some(Feed::Speed(self.machine.piece_speed(m, a, b, speed))),
            Feed::Minutes(minutes) => Some(Feed::Minutes(minutes * (b - a))),
            other => Some(other),
        }
    }

    /// A mode line that stays inside an edit means what it did only in the
    /// feed mode it had: a bare G1 is refused in G93.
    fn feed_mode_before(&mut self, line: &Line) -> Result<()> {
        let before = (line.id as usize).checked_sub(1);
        let inverse = before.is_some_and(|i| self.program.lines[i].state_after.inverse_time);
        self.set_feed_mode(inverse)
    }
}
