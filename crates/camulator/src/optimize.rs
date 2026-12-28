//! Decides what to change; produces an edit plan, not text.

use std::collections::{BTreeMap, HashSet};

use serde::{Deserialize, Serialize};

use crate::analysis::{Analysis, Class};
use crate::gcode::{Motion, Move, Program};
use crate::geom::{positive, sane, zero_or_more, Axes, Error, LineId, MoveId, Result, Vec3};
use crate::gcode::Feed;
use crate::machine::Machine;
use crate::segment::{Path, Segment};
use crate::stock::Stock;

mod slow;
mod turns;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(from = "SettingsRead")]
pub struct OptimizeSettings {
    pub min_air_run: f64,
    pub lead_in: f64,
    /// Where relinks go up and travel, in program coordinates: the zero as it
    /// was at the start, whatever G92 does. None is the recommended height.
    pub retract_z: Option<f64>,
    /// Gap where the rapid down ends and the plunge feed starts.
    pub plunge_gap: f64,
    pub plunge_feed: f64,
    /// None leaves every feed as it is.
    #[serde(default)]
    pub slow_down: Option<SlowDown>,
}

/// As in a job file, which may still have the `clearance` of old.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SettingsRead {
    min_air_run: f64,
    lead_in: f64,
    #[serde(default)]
    retract_z: Option<f64>,
    /// Above the stock. Not used any more.
    #[serde(default, rename = "clearance")]
    _clearance: Option<f64>,
    plunge_gap: f64,
    plunge_feed: f64,
    #[serde(default)]
    slow_down: Option<SlowDown>,
}

impl From<SettingsRead> for OptimizeSettings {
    fn from(read: SettingsRead) -> Self {
        let SettingsRead { min_air_run, lead_in, retract_z, plunge_gap, .. } = read;
        let SettingsRead { plunge_feed, slow_down, .. } = read;
        OptimizeSettings {
            min_air_run,
            lead_in,
            retract_z,
            plunge_gap,
            plunge_feed,
            slow_down,
        }
    }
}

/// The least retract height above the stock, plunge gap and lead-in, in mm.
pub(crate) const MIN_GAP: f64 = 0.5;

/// What the retract height of a job may be and is, in program coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Heights {
    /// Lower is too close to the stock.
    pub lowest: f64,
    /// The highest of `lowest` and `highest`.
    pub recommended: f64,
    /// The highest Z of the original: stated in G90, or reached from a place
    /// that was. None if there is none.
    pub highest: Option<f64>,
}

pub fn heights(program: &Program, machine: &Machine, stock: &Stock) -> Heights {
    let lowest = machine.clearance_z(stock, MIN_GAP, program.rotates());
    let moves = program.moves.iter().filter_map(|m| {
        if m.certain[2] {
            Some(m.extent()[2][1])
        } else {
            m.stated[2].then_some(m.end[2])
        }
    });
    let highest = moves.chain(program.unmoved_z).reduce(f64::max);
    let recommended = highest.map_or(lowest, |highest| highest.max(lowest));
    Heights { lowest, recommended, highest }
}

/// Feed moves with a higher load get a lower F.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SlowDown {
    /// Tool number to mm3/min. A tool without one is not slowed for its load.
    pub max_load: BTreeMap<u32, f64>,
    /// No F is lowered below this.
    pub min_feed: f64,
}

/// A position inside the program: move and t in 0..1.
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
}

/// The points a relink from `start` to `end` goes through: up, over, down and,
/// after the plunge, its end. `turns` whole turns of A are left out.
pub(crate) fn relink_path(
    start: Axes,
    end: Axes,
    turns: i32,
    clear_z: f64,
    plunge_from_z: f64,
) -> [Axes; 4] {
    let end = [end[0], end[1], end[2], end[3] - 360.0 * f64::from(turns)];
    let at_height = |[x, y, _, a]: Axes, z: f64| [x, y, z, a];
    [
        at_height(start, clear_z),
        at_height(end, clear_z),
        at_height(end, plunge_from_z),
        end,
    ]
}

/// The whole turns that a move from A = `start` to `end` can leave out, so that
/// at most half a turn is left to go. Half a turn stays as it is.
fn whole_turns(start: f64, end: f64) -> i32 {
    let turns = (end - start) / 360.0;
    ((turns.abs() - 0.5 - SAME).ceil().max(0.0) * turns.signum()) as i32
}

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
    plan_checked(program, segments, analysis, machine, stock, settings)
}

/// `plan` for a job that Job::check has passed.
pub(crate) fn plan_checked(
    program: &Program,
    segments: &[Segment],
    analysis: &Analysis,
    machine: &Machine,
    stock: &Stock,
    settings: &OptimizeSettings,
) -> Result<Plan> {
    let heights = heights(program, machine, stock);
    let retract_z = settings.retract_z.unwrap_or(heights.recommended);
    if analysis.results.len() != segments.len() {
        return Err(Error::new("the analysis does not belong to these segments"));
    }
    let mut planner = Planner {
        program,
        segments,
        machine,
        settings,
        joinable: joinable(program, segments, analysis, stock),
        blocked_before: blocked_before(program),
        clear_z: retract_z,
        turns: program.moves.iter().any(|m| m.stated[3] || m.start[3] != m.end[3]),
        skipped: turns::Turns::new(program, machine),
        fastest_rapid: program.fastest_rapid(),
    };
    let stopped_at = planner.stop_at_a_guessed_cut(analysis)?;
    let mut edits = Vec::new();
    let mut at = 0;
    while at < segments.len() {
        if !planner.joinable[at] {
            at += 1;
            continue;
        }
        let mut end = planner.run_end(at);
        let done = edits.len();
        if segments[at].rapid {
            // Only the G0 up to the next feed move, which may start its own run:
            // they are replaced only if that skips turns.
            end = at + segments[at..end].iter().take_while(|s| s.rapid).count();
            edits.extend(planner.edits(at, end)?);
        } else {
            edits.extend(planner.edits(at, planner.lead_in(at, end))?);
        }
        for edit in &edits[done..] {
            if let Replacement::Relink { turns, .. } = edit.replacement {
                let line = planner.moves(edit.to.move_id, edit.to.move_id)?[0].line;
                planner.skipped.skip(line as usize, turns);
            }
        }
        at = end;
    }
    if let Some(slow_down) = &settings.slow_down {
        let slowed = slow::edits(&planner, analysis, &edits, slow_down)?;
        edits.extend(slowed);
        // Neither list overlaps itself or the other.
        edits.sort_by(|a, b| {
            (a.from.move_id.cmp(&b.from.move_id)).then(a.from.t.total_cmp(&b.from.t))
        });
    }
    Ok(Plan { edits, stopped_at })
}

/// Only programs in mm throughout are optimized.
pub(crate) fn check_mm(program: &Program) -> Result<()> {
    match program.lines.iter().find(|line| line.state_after.inches) {
        Some(line) => Err(Error::at(line.id, "inch programs can be simulated but not optimized")),
        None => Ok(()),
    }
}

/// One entry per program line.
pub fn line_fates(program: &Program, plan: &Plan) -> Vec<LineFate> {
    // For each line with an edit: how much of its move is covered, and whether
    // any of that is relinked or slowed.
    let mut covered = vec![(0.0, false, false); program.lines.len()];
    for edit in &plan.edits {
        let relink = matches!(edit.replacement, Replacement::Relink { .. });
        let slow = matches!(edit.replacement, Replacement::Slow { .. });
        for id in edit.from.move_id..=edit.to.move_id {
            let Some(m) = program.moves.get(id as usize) else {
                break;
            };
            let from = if id == edit.from.move_id { edit.from.t } else { 0.0 };
            let to = if id == edit.to.move_id { edit.to.t } else { 1.0 };
            if let Some((length, relinked, slowed)) = covered.get_mut(m.line as usize) {
                *length += (to - from).max(0.0);
                *relinked |= relink;
                *slowed |= slow;
            }
        }
    }
    covered
        .into_iter()
        .map(|(length, relinked, slowed)| {
            if length <= 0.0 {
                LineFate::Kept
            } else if slowed {
                LineFate::Slowed
            } else if length < 1.0 - SAME {
                LineFate::Split
            } else if relinked {
                LineFate::Deleted
            } else {
                LineFate::MadeRapid
            }
        })
        .collect()
}

/// Positions and lengths closer than this differ only by rounding.
const SAME: f64 = 1e-9;

/// Does a G0 keep to the straight path between these points? On any machine it
/// does if at most one of X Y Z A changes.
pub(crate) fn rapid_keeps_to_path(machine: &Machine, from: &Axes, to: &Axes) -> bool {
    machine.rapid_is_straight || (0..4).filter(|&k| (to[k] - from[k]).abs() > SAME).count() <= 1
}

struct Planner<'a> {
    program: &'a Program,
    segments: &'a [Segment],
    machine: &'a Machine,
    settings: &'a OptimizeSettings,
    /// Per segment: it may be part of a run.
    joinable: Vec<bool>,
    blocked_before: Vec<usize>,
    /// The retract height.
    clear_z: f64,
    /// Whether the program ever turns A, or states it.
    turns: bool,
    skipped: turns::Turns,
    /// See Program::fastest_rapid.
    fastest_rapid: Option<f64>,
}

impl Planner<'_> {
    /// Ends all runs before the first feed segment that cuts from a guessed
    /// place, and gives its line.
    fn stop_at_a_guessed_cut(&mut self, analysis: &Analysis) -> Result<Option<LineId>> {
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

    /// The speed a new G0 gets where the line `line` of the program is. None
    /// while the program has given G0 none.
    fn new_rapid(&self, line: LineId) -> Option<Feed> {
        let known = self.program.lines.get(line as usize)?.state_after.rapid_feed;
        known.and(self.fastest_rapid).map(Feed::Speed)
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
    fn barrier_before(&self, segment: usize) -> bool {
        let last = self.segments[segment - 1].line as usize;
        let next = self.segments[segment].line as usize;
        next > last + 1 && self.blocked_before[next] > self.blocked_before[last + 1]
    }

    /// The end of the run once the lead-in has been given back, measured by how
    /// far the tip travels.
    fn lead_in(&self, from: usize, end: usize) -> usize {
        if !self.segments.get(end).is_some_and(|next| !next.rapid) {
            return end;
        }
        let mut end = end;
        let mut length = 0.0;
        while end > from && length + SAME < self.settings.lead_in && !self.segments[end - 1].rapid {
            end -= 1;
            length += tip_travel(&self.segments[end]);
        }
        end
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

    fn moves(&self, first: MoveId, last: MoveId) -> Result<&[Move]> {
        match self.program.moves.get(first as usize..=last as usize) {
            Some(moves) if !moves.is_empty() => Ok(moves),
            _ => Err(Error::new("a segment names a move that does not exist")),
        }
    }

    /// Is the machine surely where the program is taken to be when this move
    /// starts? If not, what counts as air may be a cut. An A that the program
    /// never turns is where the user said.
    fn is_certain(&self, m: &Move) -> bool {
        m.certain[..3] == [true; 3] && (m.certain[3] || !self.turns)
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
            let rapid = self.rapid_minutes(&start, &end, self.new_rapid(m.line));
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
        let turns = if self.program.keeps_turns { 0 } else { whole_turns(start[3], end[3]) };
        let at = (last.line as usize, last.move_id as usize);
        let turns = self.skipped.allowed(self.program, at.0, turns);

        let [up, over, down, end] = relink_path(start, end, turns, clear_z, plunge_from_z);
        let speed = self.new_rapid(first.line);
        let g0 = |from: &Axes, to: &Axes| self.rapid_minutes(from, to, speed);
        let plunge = plunge_from_z - end[2];
        let after = g0(&start, &up)
            + g0(&up, &over)
            + g0(&over, &down)
            + self.machine.duration(&down, &end, plunge, Some(Feed::Speed(plunge_feed)));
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

/// Refuses a retract height too close to the stock. None is high enough.
pub(crate) fn check_retract(
    program: &Program,
    machine: &Machine,
    stock: &Stock,
    retract_z: Option<f64>,
) -> Result<()> {
    // None is high enough, and the estimate need not go through the moves.
    let Some(z) = retract_z else { return Ok(()) };
    let heights = heights(program, machine, stock);
    if z < heights.lowest - SAME {
        // Rounded up, so that the named height works.
        let lowest = (heights.lowest * 1000.0 - 1e-6).ceil() / 1000.0;
        return Err(Error::new(format!(
            "a retract height of Z{z} is too low: G0 would come too close to the \
             stock; the lowest that works is Z{lowest}"
        )));
    }
    Ok(())
}

/// Every setting that has a value it cannot have, by its path in the job JSON.
pub(crate) fn setting_problems(settings: &OptimizeSettings) -> Vec<(String, Error)> {
    let mut problems = Vec::new();
    let mut add = |field: String, result: Result<()>| {
        if let Err(error) = result {
            problems.push((format!("optimize.{field}"), error));
        }
    };
    let values = [
        ("minimum air run", "min_air_run", settings.min_air_run),
        ("lead-in", "lead_in", settings.lead_in),
        ("plunge gap", "plunge_gap", settings.plunge_gap),
        ("plunge feed", "plunge_feed", settings.plunge_feed),
    ];
    for (name, field, value) in values {
        add(field.into(), zero_or_more(&format!("the {name}"), value));
    }
    if let Some(z) = settings.retract_z.filter(|&z| !sane(z)) {
        add("retract_z".into(), Err(Error::new(format!("the retract height cannot be {z}"))));
    }
    if settings.plunge_feed == 0.0 {
        let error = Error::new("the plunge feed must be more than zero");
        add("plunge_feed".into(), Err(error));
    }
    if let Some(slow_down) = &settings.slow_down {
        for (tool, &limit) in &slow_down.max_load {
            let valid = positive(&format!("the load limit of T{tool}"), limit);
            add(format!("slow_down.max_load.{tool}"), valid);
        }
        add("slow_down.min_feed".into(), positive("the lowest feed", slow_down.min_feed));
    }
    problems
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

fn editable(program: &Program, line: LineId) -> bool {
    program
        .lines
        .get(line as usize)
        .is_some_and(|line| !line.content.is_blocking())
}

/// Does the tool tip go below the stock, where there may be a spoilboard? Not
/// asked of a table that turns.
fn below(segment: &Segment, stock: &Stock) -> bool {
    let bottom = stock.bounds().min[2] - SAME;
    match &segment.path {
        Path::Straight { start, end } => start.tip[2] < bottom || end.tip[2] < bottom,
        Path::Curved(poses) => poses.iter().any(|p| p.tip[2] < bottom),
        Path::Unknown => false,
    }
}

/// Which segments are air, or a G0 that cuts nothing, on a line that may be
/// edited.
fn joinable(
    program: &Program,
    segments: &[Segment],
    analysis: &Analysis,
    stock: &Stock,
) -> Vec<bool> {
    let flat = !program.rotates();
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
                && !(flat && !segment.rapid && below(segment, stock))
                && editable(program, segment.line)
        })
        .collect()
}
