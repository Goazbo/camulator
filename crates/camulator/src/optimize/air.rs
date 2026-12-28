//! Runs of air: segments one after another that cut nothing. Each run becomes a
//! G0 along the same path where that is faster, or one relink: up to the
//! retract height, over, and down again.

use std::collections::HashSet;

use super::turns::SkippedTurns;
use super::{
    rapid_keeps_to_path, relink_path, whole_turns, Cursor, Edit, OptimizeSettings, Replacement, SAME,
};
use crate::analysis::{Analysis, Class};
use crate::gcode::{Feed, Motion, Move, Program};
use crate::geom::{Axes, Error, LineId, MoveId, Result, Vec3};
use crate::machine::Machine;
use crate::segment::{Path, Segment};

/// Looks for the edits that save time on runs of air.
pub(super) struct Planner<'a> {
    pub(super) program: &'a Program,
    pub(super) segments: &'a [Segment],
    pub(super) machine: &'a Machine,
    pub(super) settings: &'a OptimizeSettings,
    /// Per segment: it may be part of a run.
    joinable: Vec<bool>,
    /// Per line: how many lines before it block joining.
    blocked_before: Vec<usize>,
    /// The retract height.
    clear_z: f64,
    /// Whether the program ever turns A, or states it.
    uses_a: bool,
    /// The turns of A that the relinks so far leave out.
    skipped: SkippedTurns,
}

impl<'a> Planner<'a> {
    pub(super) fn new(
        program: &'a Program,
        segments: &'a [Segment],
        analysis: &Analysis,
        machine: &'a Machine,
        settings: &'a OptimizeSettings,
        clear_z: f64,
    ) -> Planner<'a> {
        Planner {
            program,
            segments,
            machine,
            settings,
            joinable: joinable(program, segments, analysis),
            blocked_before: blocked_before(program),
            clear_z,
            uses_a: program.moves.iter().any(|m| m.stated[3] || m.start[3] != m.end[3]),
            skipped: SkippedTurns::new(program, machine),
        }
    }

    /// The edits for all runs of air, in program order.
    pub(super) fn air_edits(&mut self) -> Result<Vec<Edit>> {
        let segments = self.segments;
        let mut edits = Vec::new();
        let mut at = 0;
        while at < segments.len() {
            if !self.joinable[at] {
                at += 1;
                continue;
            }
            let mut end = self.run_end(at);
            let done = edits.len();
            if segments[at].rapid {
                // Only the G0 up to the next feed move, which may start its own
                // run: they are replaced only if that skips turns.
                end = at + segments[at..end].iter().take_while(|s| s.rapid).count();
                edits.extend(self.edits(at, end)?);
            } else {
                edits.extend(self.edits(at, self.end_before_lead_in(at, end))?);
            }
            for edit in &edits[done..] {
                if let Replacement::Relink { turns, .. } = edit.replacement {
                    let line = self.moves(edit.to.move_id, edit.to.move_id)?[0].line;
                    self.skipped.skip(line as usize, turns);
                }
            }
            at = end;
        }
        Ok(edits)
    }

    /// Ends all runs before the first feed segment that cuts from a guessed
    /// place, and gives its line.
    pub(super) fn stop_at_a_guessed_cut(&mut self, analysis: &Analysis) -> Result<Option<LineId>> {
        for (i, (segment, result)) in self.segments.iter().zip(&analysis.results).enumerate() {
            if segment.rapid || result.class != Class::Cutting {
                continue;
            }
            let moves = self.moves(segment.move_id, segment.move_id)?;
            if !self.is_certain(&moves[0]) {
                self.joinable[i..].fill(false);
                return Ok(Some(segment.line));
            }
        }
        Ok(None)
    }

    /// The minutes of a new G0.
    fn rapid_minutes(&self, from: &Axes, to: &Axes, feed: Option<Feed>) -> f64 {
        let mut path = (to[0] - from[0]).hypot(to[1] - from[1]).hypot(to[2] - from[2]);
        // As the written line reads: a hair is no travel, and a turn without
        // travel takes its degrees at the speed.
        if path <= SAME {
            path = 0.0;
        }
        self.machine.duration(from, to, path, feed)
    }

    /// The first segment after the run that starts at `from`.
    fn run_end(&self, from: usize) -> usize {
        let mut end = from + 1;
        while end < self.segments.len() && self.joinable[end] && !self.barrier_before(end) {
            end += 1;
        }
        end
    }

    /// Is there a line that air is not joined across between this segment and
    /// the one before it?
    pub(super) fn barrier_before(&self, segment: usize) -> bool {
        let last = self.segments[segment - 1].line as usize;
        let next = self.segments[segment].line as usize;
        next > last + 1 && self.blocked_before[next] > self.blocked_before[last + 1]
    }

    /// The end of the run once the lead-in has been given back, measured by how
    /// far the tip travels.
    fn end_before_lead_in(&self, from: usize, end: usize) -> usize {
        if !self.segments.get(end).is_some_and(|next| !next.rapid) {
            return end;
        }
        let mut new_end = end;
        let mut length = 0.0;
        while new_end > from
            && length + SAME < self.settings.lead_in
            && !self.segments[new_end - 1].rapid
        {
            new_end -= 1;
            length += tip_travel(&self.segments[new_end]);
        }
        new_end
    }

    /// The edits for the run of segments `from..end`: G0 in place or one
    /// relink, whichever leaves the run shorter. None if neither saves time.
    /// A short run, or one that starts with a G0, only gets a relink that skips
    /// turns.
    fn edits(&self, from: usize, end: usize) -> Result<Vec<Edit>> {
        let run = &self.segments[from..end];
        let feed_travel: f64 = run.iter().filter(|s| !s.rapid).map(|s| s.length).sum();
        if run.is_empty() {
            return Ok(Vec::new());
        }
        let long = !run[0].rapid && feed_travel + SAME >= self.settings.min_air_run;
        let before: f64 = run.iter().map(|s| s.minutes).sum();
        let (in_place, saved) = if long { self.in_place(run)? } else { (Vec::new(), 0.0) };
        Ok(match self.relink(run, before)? {
            Some((relink, minutes))
                if (long || skips_turns(&relink)) && minutes + SAME < before - saved =>
            {
                vec![relink]
            }
            _ => in_place,
        })
    }

    pub(super) fn moves(&self, first: MoveId, last: MoveId) -> Result<&[Move]> {
        match self.program.moves.get(first as usize..=last as usize) {
            Some(moves) if !moves.is_empty() => Ok(moves),
            _ => Err(Error::new("a segment names a move that does not exist")),
        }
    }

    /// Is the machine surely where the program is taken to be when this move
    /// starts? If not, what counts as air may be a cut. An A that the program
    /// never turns is where the user said.
    pub(super) fn is_certain(&self, m: &Move) -> bool {
        m.certain[..3] == [true; 3] && (m.certain[3] || !self.uses_a)
    }

    /// G0 along the path, for each feed move of the run where that is possible
    /// and faster. Also the minutes this saves.
    fn in_place(&self, run: &[Segment]) -> Result<(Vec<Edit>, f64)> {
        let (mut edits, mut saved) = (Vec::new(), 0.0);
        let mut rest = run;
        while let Some(first) = rest.first() {
            let count = rest.iter().take_while(|s| s.move_id == first.move_id).count();
            let (part, after) = rest.split_at(count);
            rest = after;
            let moves = self.moves(first.move_id, first.move_id)?;
            let m = &moves[0];
            let (t0, t1) = (first.t0, part[count - 1].t1);
            let (start, end) = (m.at(t0), m.at(t1));
            if m.motion != Motion::Linear
                || !rapid_keeps_to_path(self.machine, &start, &end)
                || !self.is_certain(m)
            {
                continue;
            }
            let minutes: f64 = part.iter().map(|s| s.minutes).sum();
            let rapid = self.rapid_minutes(&start, &end, self.program.new_rapid(m.line));
            if rapid + SAME < minutes {
                saved += minutes - rapid;
                edits.push(Edit {
                    from: Cursor { move_id: m.id, t: t0 },
                    to: Cursor { move_id: m.id, t: t1 },
                    replacement: Replacement::Rapid,
                });
            }
        }
        Ok((edits, saved))
    }

    /// One relink of the whole run, and its minutes. None if it would not take
    /// less than `before`.
    fn relink(&self, run: &[Segment], before: f64) -> Result<Option<(Edit, f64)>> {
        let (first, last) = (&run[0], &run[run.len() - 1]);
        let moves = self.moves(first.move_id, last.move_id)?;
        if !self.is_certain(&moves[0]) {
            return Ok(None);
        }
        let start = moves[0].at(first.t0);
        let end = moves[moves.len() - 1].at(last.t1);
        let clear_z = self.clear_z.max(start[2]).max(end[2]);
        let plunge_from_z = if last.rapid {
            end[2]
        } else {
            clear_z.min(end[2] + self.settings.plunge_gap)
        };
        let plunge_feed = self.settings.plunge_feed;

        // Where A changes by whole turns, is_certain has asked for A.
        let wanted = if self.program.keeps_turns { 0 } else { whole_turns(start[3], end[3]) };
        let turns = self.skipped.allowed(self.program, last.line as usize, wanted);

        let path = relink_path(start, end, turns, clear_z, plunge_from_z);
        let speed = self.program.new_rapid(first.line);
        let g0 = |from: &Axes, to: &Axes| self.rapid_minutes(from, to, speed);
        let plunge = plunge_from_z - path.end[2];
        let after = g0(&start, &path.up)
            + g0(&path.up, &path.over)
            + g0(&path.over, &path.down)
            + self.machine.duration(&path.down, &path.end, plunge, Some(Feed::Speed(plunge_feed)));
        let edit = Edit {
            from: Cursor { move_id: first.move_id, t: first.t0 },
            to: Cursor { move_id: last.move_id, t: last.t1 },
            replacement: Replacement::Relink { clear_z, plunge_from_z, plunge_feed, turns },
        };
        Ok((after < before).then_some((edit, after)))
    }
}

fn skips_turns(edit: &Edit) -> bool {
    matches!(edit.replacement, Replacement::Relink { turns, .. } if turns != 0)
}

/// How far the tool tip goes, relative to the stock. A turn near the axis
/// moves it far less than the segment's length.
fn tip_travel(segment: &Segment) -> f64 {
    let between = |a: Vec3, b: Vec3| (a[0] - b[0]).hypot(a[1] - b[1]).hypot(a[2] - b[2]);
    match &segment.path {
        Path::Straight { start, end } => between(start.tip, end.tip),
        // Chords fall short of a curve: then a little more is given back.
        Path::Curved(poses) => poses.windows(2).map(|p| between(p[0].tip, p[1].tip)).sum(),
        Path::Unknown => segment.length,
    }
}

/// How many blocking lines come before each line.
fn blocked_before(program: &Program) -> Vec<usize> {
    let mut count = 0;
    program
        .lines
        .iter()
        .map(|line| {
            let before = count;
            count += usize::from(line.content.is_blocking());
            before
        })
        .collect()
}

/// Whether the move of this line may be edited.
pub(super) fn editable(program: &Program, line: LineId) -> bool {
    program
        .lines
        .get(line as usize)
        .is_some_and(|found| !found.content.is_blocking())
}

/// Which segments are air, or a G0 that cuts nothing, on a line that may be
/// edited.
fn joinable(
    program: &Program,
    segments: &[Segment],
    analysis: &Analysis,
) -> Vec<bool> {
    let rapid_cuts: HashSet<_> = analysis.rapid_cuts.iter().collect();
    // A G0 that cuts anywhere stays as it is: split, it might take another path.
    let cutting_rapids: HashSet<MoveId> = segments
        .iter()
        .zip(&analysis.results)
        .filter(|(s, result)| s.rapid && (result.class != Class::Air || rapid_cuts.contains(&s.id)))
        .map(|(s, _)| s.move_id)
        .collect();
    segments
        .iter()
        .zip(&analysis.results)
        .map(|(segment, result)| {
            result.class == Class::Air
                && !cutting_rapids.contains(&segment.move_id)
                && editable(program, segment.line)
        })
        .collect()
}
