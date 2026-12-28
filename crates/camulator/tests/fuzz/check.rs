//! What must hold for a job that simulates.

use camulator::analysis::{highest_loads, Class};
use camulator::cut::cut;
use camulator::job::{Job, Limits, Optimized, Simulation, MISSES_STOCK};
use camulator::gcode::Feed;
use camulator::optimize::{heights, Replacement};
use camulator::segment::Segment;
use camulator::sim::Progress;
use camulator::voxel::{create, VoxelGrid, MATERIAL};

use crate::interp::{read, words, LineRead, Step};
use crate::moved;
use crate::truth::{truth, Truth};
use crate::Events;

/// What the seed decides about how a job is checked.
#[derive(Clone, Copy)]
pub struct Extra {
    /// Compare on grids this much finer too.
    pub finer: Option<f64>,
    /// Compare runs with other worker counts and slabs.
    pub split: Option<(usize, u64)>,
    /// Chooses the place the machine is moved to.
    pub seed: u64,
}

struct Quiet;

impl Progress for Quiet {
    fn report(&self, _done: usize, _total: usize) {}
    fn cancelled(&self) -> bool {
        false
    }
}

/// The message without its numbers, to count refusals by reason.
pub fn reason(message: &str) -> String {
    message.chars().filter(|c| !c.is_ascii_digit()).take(70).collect()
}

/// The one error of optimize that a valid job may get: emit cannot make a line
/// short enough. A G0 or G1 line always fits in 75.
fn allowed(job: &Job, message: &str) -> bool {
    job.machine.dialect.max_line_length.is_some_and(|limit| limit < 75)
        && message.contains("longer than the machine's limit")
}

/// Ok(false) when the job is refused, which is counted; an error is a finding,
/// "what: details".
pub fn check(job: &Job, extra: Extra, events: &mut Events) -> Result<bool, String> {
    let before = match job.simulate(&Quiet) {
        Ok(before) => before,
        Err(e) => {
            events.add(format!("refused: {}", reason(&e.message)));
            return Ok(false);
        }
    };
    let done = match job.optimize(&before, &Quiet) {
        Ok(done) => done,
        // Random programs may well be all air.
        Err(e) if allowed(job, &e.message) || (e.message == MISSES_STOCK && before.misses_stock()) => {
            events.add(format!("refused: {}", reason(&e.message)));
            return Ok(false);
        }
        Err(e) => return Err(format!("optimize error: {e}")),
    };
    count(&done, events);
    if words_of(&job.gcode).any(|w| w == ('G', 93.0)) {
        let kind = if done.plan.edits.is_empty() { "unchanged" } else { "edited" };
        events.add(format!("{kind} G93 programs"));
    }

    let input = read(&job.gcode, job).map_err(|e| format!("fuzzer cannot read input: {e}"))?;
    let output = read(&done.gcode, job).map_err(|e| format!("output does not read: {e}"))?;

    // A simulation that depends on the order spoils every comparison below.
    if extra.split.is_some() {
        order(job, &before)?;
    }
    // The stock first: that matters most.
    let texts = [job.gcode.as_str(), done.gcode.as_str()];
    let grids = [&before.grid, &done.simulation.grid];
    stock(job, Some(texts), &input, &output, grids, None, events)?;
    if done.gcode != job.gcode {
        moved::check(job, extra, texts, events)?;
    }
    if !done.report.passed {
        return Err(failed_report(job, &before, &done, &input, &output));
    }
    plan_keeps_cuts(&before, &done)?;
    paths(job, &before, &done, &input, &output)?;
    bounds(job, &done, &input, &output)?;
    lines(job, &input, &output)?;
    time(job, &input, &output)?;
    load(job, &before, &done, events)?;

    if let Some(finer) = extra.finer {
        let mut fine = job.clone();
        fine.voxel = job.voxel * finer;
        let a = fine.simulate(&Quiet).map_err(|e| format!("finer simulation: {e}"))?;
        fine.gcode = done.gcode.clone();
        let b = fine.simulate(&Quiet).map_err(|e| format!("finer simulation of output: {e}"))?;
        events.add("compared on a finer grid".into());
        // Air is decided on the job's voxels, so what is thinner than those may
        // differ on finer ones.
        let thick = Some(0.87 * job.voxel);
        stock(&fine, Some(texts), &input, &output, [&a.grid, &b.grid], thick, events)?;
    }
    if let Some((workers, slab_bytes)) = extra.split {
        same_when_split(job, workers, slab_bytes, &before, &done)?;
    }
    again(job, &done, events)?;
    Ok(true)
}

fn count(done: &Optimized, events: &mut Events) {
    for edit in &done.plan.edits {
        let kind = match edit.replacement {
            Replacement::Rapid => "G0 in place",
            Replacement::Relink { turns: 0, .. } => "relinks",
            Replacement::Relink { .. } => "relinks that skip turns",
            Replacement::Slow { .. } => "slow edits",
        };
        events.add(kind.into());
    }
    let kind = if done.plan.edits.is_empty() { "unchanged programs" } else { "edited programs" };
    events.add(kind.into());
}

/// The two ways a report can fail that need no real damage have kinds of their
/// own.
fn failed_report(
    job: &Job,
    before: &Simulation,
    done: &Optimized,
    input: &[LineRead],
    output: &[LineRead],
) -> String {
    // Is any voxel that a G0 is newly the first to cut really inside its sweep?
    let grazes = || {
        let grid = &done.simulation.grid;
        let [nx, ny, nz] = grid.dims();
        let rapid = |sim: &Simulation, value: u32| {
            sim.segments.get((value as usize).wrapping_sub(1)).filter(|s| s.rapid).map(|s| s.line)
        };
        for x in 0..nx {
            for y in 0..ny {
                for z in 0..nz {
                    let line = rapid(&done.simulation, grid.get(x, y, z));
                    let Some(line) = line else { continue };
                    if rapid(before, before.grid.get(x, y, z)).is_some() {
                        continue;
                    }
                    let v = [x, y, z];
                    let p = [0, 1, 2].map(|i| grid.origin()[i] + v[i] as f64 * grid.size());
                    let alone = std::slice::from_ref(&output[line as usize]);
                    if truth(job, alone, p, 0.004 + tolerance(job)) == Truth::Removed {
                        return false;
                    }
                }
            }
        }
        true
    };
    let report = &done.report;
    let old = |&line: &u32| {
        let kept = &output[line as usize];
        input.iter().any(|i| i.step.is_some_and(|s| s.rapid) && normal(i.text) == normal(kept.text))
    };
    let surface_only = report.deep_differences == 0
        && report.largest_cluster <= 12
        && report.surface_differences * 100 <= report.surface_voxels;
    // Do the exact shapes agree wherever the grids do not?
    let agree = || {
        let (a, b) = (&before.grid, &done.simulation.grid);
        let [nx, ny, nz] = a.dims();
        (0..nx).all(|x| {
            (0..ny).all(|y| {
                (0..nz).all(|z| {
                    if (a.get(x, y, z) == MATERIAL) == (b.get(x, y, z) == MATERIAL) {
                        return true;
                    }
                    let v = [x, y, z];
                    let p = [0, 1, 2].map(|i| a.origin()[i] + v[i] as f64 * a.size());
                    let tol = 0.004 + tolerance(job);
                    let (was, is) = (truth(job, input, p, tol), truth(job, output, p, tol));
                    was == is || was == Truth::Edge || is == Truth::Edge
                })
            })
        })
    };
    let kind = if report.new_rapid_cuts.is_empty() && agree() {
        "report fails for voxels on the surface of a sweep"
    } else if surface_only && report.new_rapid_cuts.iter().all(old) {
        "report calls a G0 of the input new"
    } else if surface_only && !report.new_rapid_cuts.is_empty() && grazes() {
        "report fails for a G0 that only grazes a voxel"
    } else {
        "report failed"
    };
    format!("{kind}: {report:?}")
}

/// Positions closer than this are the same, given how the output is written.
pub fn tolerance(job: &Job) -> f64 {
    // A line that would be too long loses decimals.
    match job.machine.dialect.max_line_length {
        Some(_) => 1.5 * 10f64.powi(-i32::from(job.machine.decimals)),
        None => 5e-6,
    }
}

/// Voxels that are material after one program and not after the other, judged
/// by the exact shapes: a real difference, or a simulation that is wrong. With
/// `thick`, a difference only counts if all that is within that far differs.
/// Without `texts`, the number of a voxel is the line that cut it.
pub fn stock(
    job: &Job,
    texts: Option<[&str; 2]>,
    input: &[LineRead],
    output: &[LineRead],
    [a, b]: [&VoxelGrid; 2],
    thick: Option<f64>,
    events: &mut Events,
) -> Result<(), String> {
    let [nx, ny, nz] = a.dims();
    let mut differ = Vec::new();
    for x in 0..nx {
        for y in 0..ny {
            for z in 0..nz {
                if (a.get(x, y, z) == MATERIAL) != (b.get(x, y, z) == MATERIAL) {
                    differ.push([x, y, z]);
                }
            }
        }
    }
    if differ.is_empty() {
        return Ok(());
    }
    let name = if thick.is_some() { "finer voxels that differ" } else { "voxels that differ" };
    events.add_many(name.into(), differ.len() as u64);
    let tol = 0.004 + tolerance(job);
    // Enough of them, spread over all, to see any real difference.
    let step = differ.len().div_ceil(150);
    for &[x, y, z] in differ.iter().step_by(step) {
        let v = [x, y, z];
        let p = [0, 1, 2].map(|i| a.origin()[i] + v[i] as f64 * a.size());
        let was = truth(job, input, p, tol);
        let is = truth(job, output, p, tol);
        let grid = |g: &VoxelGrid| {
            if g.get(x, y, z) == MATERIAL {
                Truth::Left
            } else {
                Truth::Removed
            }
        };
        let wrong = |exact: Truth, seen: Truth| exact != Truth::Edge && exact != seen;
        let place = format!(
            "voxel at {p:?} of {} mm, {} differ: input exactly {was:?} (simulated {:?}), output \
             exactly {is:?} (simulated {:?}), first cut by input line {} / output line {}",
            a.size(),
            differ.len(),
            grid(a),
            grid(b),
            owner(job, texts.map(|t| t[0]), a.get(x, y, z)),
            owner(job, texts.map(|t| t[1]), b.get(x, y, z)),
        );
        if was != Truth::Edge && is != Truth::Edge && was != is {
            // Past the stock's faces there is nothing to be thick.
            let around = |r: f64| {
                (0..6).all(|i| {
                    let mut q = p;
                    q[i / 2] += if i % 2 == 0 { r } else { -r };
                    job.stock.contains(q)
                        && truth(job, input, q, tol) == was
                        && truth(job, output, q, tol) == is
                })
            };
            match thick {
                Some(r) if !around(r) => events.add("finer: thinner than a voxel".into()),
                _ => return Err(format!("stock differs: {place}")),
            }
        }
        if wrong(was, grid(a)) || wrong(is, grid(b)) {
            return Err(format!("simulation disagrees with the shapes: {place}"));
        }
    }
    Ok(())
}

/// For a message only: the line of the segment that cut a voxel.
fn owner(job: &Job, text: Option<&str>, value: u32) -> String {
    if value == MATERIAL {
        return "none".into();
    }
    let Some(text) = text else { return value.to_string() };
    let program = camulator::gcode::parse(text, job.start, &job.machine.dialect);
    let segments = program.and_then(|p| {
        camulator::segment::split(&p, &job.machine, &job.stock, job.granularity, &|| false)
    });
    let line = segments.ok().and_then(|s| s.get((value as usize).wrapping_sub(1)).map(|s| s.line));
    line.map_or(format!("segment {value}"), |l| format!("{}", l + 1))
}

/// Only air is replaced: nothing that cut or touched.
fn plan_keeps_cuts(before: &Simulation, done: &Optimized) -> Result<(), String> {
    for edit in &done.plan.edits {
        if matches!(edit.replacement, Replacement::Slow { .. }) {
            continue;
        }
        let (from, to) = (edit.from, edit.to);
        for (segment, result) in before.segments.iter().zip(&before.analysis.results) {
            let start = (segment.move_id, segment.t0);
            let end = (segment.move_id, segment.t1);
            let overlaps = end > (from.move_id, from.t + 1e-9) && start < (to.move_id, to.t - 1e-9);
            if overlaps && result.class != Class::Air {
                return Err(format!(
                    "plan removes a cut: line {} is {:?} and inside {edit:?}",
                    segment.line + 1,
                    result.class
                ));
            }
        }
    }
    Ok(())
}

/// A move the output should have.
struct Wanted {
    /// The input line it comes from, from 0.
    line: usize,
    rapid: bool,
    from: [f64; 4],
    delta: [f64; 4],
    /// Center and sweep in radians.
    arc: Option<([f64; 2], f64, f64)>,
    /// Minutes, and whether it may take longer.
    minutes: Option<(f64, bool)>,
    /// Written in G93.
    inverse: bool,
    /// The F of a plunge.
    plunge: Option<f64>,
    new: bool,
    /// Of a G0.
    speed: Speed,
    /// See Step::wobble.
    wobble: f64,
}

/// What speed a G0 must run at, 0 being the machine's own.
#[derive(Clone, Copy)]
enum Speed {
    /// That of the input's G0.
    Kept(f64),
    /// A new one: none unless the input has one there, and then one, but no
    /// faster than the input's fastest.
    New { known: bool, fastest: f64 },
}

/// What the plan does to a part of a step.
#[derive(Clone, Copy, PartialEq)]
enum Change {
    Kept,
    Rapid,
    /// At a lower feed, so it may take longer.
    Slowed,
}

/// The move that the output should have for the part from t = a to b of a step.
fn part(job: &Job, step: &Step, a: f64, b: f64, change: Change) -> Wanted {
    let (from, to) = (step.at(a), step.at(b));
    let rapid = change == Change::Rapid || step.rapid;
    Wanted {
        line: step.line,
        rapid,
        from,
        delta: std::array::from_fn(|k| to[k] - from[k]),
        arc: step.arc.map(|arc| (arc.center, arc.sweep * (b - a), arc.radii[0])),
        // Not a share of the whole: along an arc the axis limits bite unevenly.
        minutes: (!rapid).then(|| (step.minutes(&job.machine, a, b), change == Change::Slowed)),
        inverse: step.inverse,
        wobble: step.wobble(&job.machine),
        plunge: None,
        new: false,
        speed: Speed::Kept(if step.rapid { step.feed } else { 0.0 }),
    }
}

/// The output, move by move, is the input with the planned edits applied.
fn paths(
    job: &Job,
    before: &Simulation,
    done: &Optimized,
    input: &[LineRead],
    output: &[LineRead],
) -> Result<(), String> {
    let wanted = wanted_moves(job, before, done, input)?;
    same_moves(job, &wanted, output)
}

/// The moves of the input with the planned edits applied to them.
fn wanted_moves(
    job: &Job,
    before: &Simulation,
    done: &Optimized,
    input: &[LineRead],
) -> Result<Vec<Wanted>, String> {
    let line_of = |id: u32| before.program.moves[id as usize].line as usize;
    let mut wanted = Vec::new();
    let mut edits = done.plan.edits.iter().peekable();
    // Where a relink that is under way started, and whether G0 had a speed.
    let mut relinking: Option<([f64; 4], bool)> = None;
    let fastest = input.iter().map(|l| l.after.rapid_feed).fold(0.0, f64::max);
    let known = |step: &Step| input[step.line].after.rapid_feed > 0.0;
    let recommended = heights(&before.program, &job.machine, &job.stock).recommended;
    let clear = job.optimize.retract_z.unwrap_or(recommended);
    for step in input.iter().filter_map(|line| line.step) {
        // The step is done up to t. Take the edits that reach into it.
        let mut t = 0.0;
        while let Some(edit) = edits.peek() {
            let (first, last) = (line_of(edit.from.move_id), line_of(edit.to.move_id));
            if first > step.line {
                break;
            }
            let starts = first == step.line;
            let ends = last == step.line;
            let a = if starts { edit.from.t } else { 0.0 };
            let b = if ends { edit.to.t } else { 1.0 };
            if starts && a > t {
                wanted.push(part(job, &step, t, a, Change::Kept));
            }
            match edit.replacement {
                Replacement::Rapid => {
                    let new = part(job, &step, a, b, Change::Rapid);
                    let changed = new.delta.iter().filter(|d| d.abs() > 1e-9).count();
                    if !job.machine.rapid_is_straight && changed > 1 {
                        return Err(format!("crooked G0: input line {}", step.line + 1));
                    }
                    let speed = Speed::New { known: known(&step), fastest };
                    wanted.push(Wanted { new: true, speed, ..new });
                }
                Replacement::Slow { .. } => {
                    wanted.push(part(job, &step, a, b, Change::Slowed));
                }
                Replacement::Relink { clear_z, plunge_from_z, plunge_feed, turns } => {
                    if starts {
                        relinking = Some((step.at(a), known(&step)));
                    }
                    if ends {
                        let (start, known) = relinking.take().unwrap_or((step.from, false));
                        let mut end = step.at(b);
                        end[3] -= 360.0 * f64::from(turns);
                        let heights = Relink { clear_z, plunge_from_z, plunge_feed };
                        // It travels above where it starts and ends.
                        let safe = clear.max(start[2]).max(step.at(b)[2]);
                        if !heights.are_right(job, safe, end[2]) {
                            return Err(format!(
                                "bad relink heights: ends at input line {}, {edit:?}, needs {safe}",
                                step.line + 1
                            ));
                        }
                        let speed = Speed::New { known, fastest };
                        wanted.extend(heights.moves(step.line, start, end, speed));
                    }
                }
            }
            t = b;
            if !ends {
                // It goes on into later steps.
                t = 1.0;
                break;
            }
            edits.next();
        }

        // What no edit took of the step stays.
        let inside = edits.peek().is_some_and(|e| {
            line_of(e.from.move_id) <= step.line && line_of(e.to.move_id) > step.line
        });
        if !inside && t < 1.0 {
            wanted.push(part(job, &step, t, 1.0, Change::Kept));
        }
    }
    Ok(wanted)
}

/// The heights and the feed of a planned relink: up, over, down and plunge.
struct Relink {
    clear_z: f64,
    plunge_from_z: f64,
    plunge_feed: f64,
}

impl Relink {
    fn are_right(&self, job: &Job, safe: f64, end_z: f64) -> bool {
        let tol = tolerance(job);
        let gap_ok = self.plunge_from_z >= end_z - tol
            && self.plunge_from_z <= end_z + job.optimize.plunge_gap + tol;
        (self.clear_z - safe).abs() <= tol
            && gap_ok
            && self.plunge_feed == job.optimize.plunge_feed
    }

    /// Its five moves: up, over, down by G0 and the plunge to the end.
    fn moves(&self, line: usize, start: [f64; 4], end: [f64; 4], speed: Speed) -> Vec<Wanted> {
        let up = [start[0], start[1], self.clear_z, start[3]];
        let over = [end[0], end[1], self.clear_z, end[3]];
        let down = [end[0], end[1], self.plunge_from_z, end[3]];
        let places = [start, up, over, down, end];
        let pairs = places.windows(2).enumerate();
        pairs
            .map(|(i, pair)| {
                let rapid = i < 3;
                Wanted {
                    line,
                    rapid,
                    from: pair[0],
                    delta: std::array::from_fn(|k| pair[1][k] - pair[0][k]),
                    arc: None,
                    minutes: None,
                    inverse: false,
                    wobble: 0.0,
                    plunge: (!rapid).then_some(self.plunge_feed),
                    new: true,
                    speed,
                }
            })
            .collect()
    }
}

/// The output's moves are the wanted ones, in order.
/// The community firmware would run an arc in G93 that is shorter than the
/// pieces it cuts arcs into at speed 0, so emit writes such a piece as a line.
fn stalls(job: &Job, wanted: &Wanted, length: f64, radius: f64) -> bool {
    let piece = 2.0 * (0.002 * (2.0 * radius - 0.002).max(0.002)).sqrt();
    wanted.inverse && job.machine.dialect.firmware.seek_rate().is_some() && length < 1.02 * piece
}

fn same_moves(job: &Job, wanted: &[Wanted], output: &[LineRead]) -> Result<(), String> {
    let tol = tolerance(job);
    // Moves of no length may be left out on either side.
    let small = |d: &[f64; 4], arc: Option<f64>| {
        d.iter().all(|d| d.abs() <= 4.0 * tol) && arc.map_or(true, |s| s.abs() < 3.0)
    };
    let got: Vec<Step> = output.iter().filter_map(|line| line.step).collect();
    let (mut i, mut j) = (0, 0);
    while i < wanted.len() || j < got.len() {
        let (want, step) = (wanted.get(i), got.get(j));
        let problem = match (want, step) {
            (Some(w), Some(s)) => compare(job, w, s, tol),
            _ => Some("one has more moves".to_string()),
        };
        let Some(problem) = problem else {
            i += 1;
            j += 1;
            continue;
        };
        if want.is_some_and(|w| small(&w.delta, w.arc.map(|a| a.1))) {
            i += 1;
        } else if step.is_some_and(|s| {
            let delta = std::array::from_fn(|k| s.to[k] - s.from[k]);
            small(&delta, s.arc.map(|a| a.sweep))
        }) {
            j += 1;
        } else {
            let wanted = want.map(|w| {
                format!(
                    "input line {}: {} from {:?} by {:?} arc {:?} new {}",
                    w.line + 1,
                    if w.rapid { "G0" } else { "feed" },
                    w.from,
                    w.delta,
                    w.arc,
                    w.new
                )
            });
            let found = step.map(|s| {
                format!("output line {}: {:?}", s.line + 1, output[s.line].text.trim_end())
            });
            return Err(format!("path differs: {problem}; wanted {wanted:?}, got {found:?}"));
        }
    }
    Ok(())
}

/// What is wrong with step `s` of the output where `w` is wanted, if anything.
fn compare(job: &Job, w: &Wanted, s: &Step, tol: f64) -> Option<String> {
    if w.rapid != s.rapid {
        return Some("G0 and feed mixed up".into());
    }
    if !w.rapid && w.inverse != s.inverse {
        return Some("G93 and G94 mixed up".into());
    }
    let resolution = 0.51 * 10f64.powi(-i32::from(job.machine.decimals));
    if w.rapid {
        let resolution = 10f64.powi(-i32::from(job.machine.decimals));
        let right = match w.speed {
            // Emit scales the F of a piece whose radius changes.
            Speed::Kept(speed) => (s.feed - speed).abs() <= resolution + 0.013 * speed,
            Speed::New { known, fastest } => {
                (s.feed > 0.0) == known && s.feed <= fastest + resolution
            }
        };
        if !right {
            return Some(format!("G0 speed F{}", s.feed));
        }
    }
    if w.plunge.is_some_and(|plunge| (s.feed - plunge).abs() > resolution) {
        return Some(format!("plunges at F{}", s.feed));
    }
    for k in 0..4 {
        let mut off = s.from[k] - w.from[k];
        let mut slack = 3.0 * tol;
        if k == 3 {
            // Whole turns may have been taken off.
            off -= 360.0 * (off / 360.0).round();
            slack = 3.0 * tol + 1e-6;
        }
        if off.abs() > slack {
            return Some(format!("starts elsewhere on axis {k}: {}", s.from[k]));
        }
        if (s.to[k] - s.from[k] - w.delta[k]).abs() > slack {
            return Some(format!("goes another way on axis {k}: {}", s.to[k] - s.from[k]));
        }
    }
    match (w.arc, s.arc) {
        (None, None) => {}
        (Some((center, sweep, radius)), Some(arc)) => {
            let off = (center[0] - arc.center[0]).hypot(center[1] - arc.center[1]);
            if off > 4.0 * tol + 1e-4 || (sweep - arc.sweep).abs() * radius > 8.0 * tol + 1e-4 {
                return Some(format!("another arc: {:?} sweep {}", arc.center, arc.sweep));
            }
        }
        // A piece whose ends the controller cannot tell apart is written as G1.
        (Some((_, sweep, radius)), None)
            if sweep.abs() * radius < 1.1 * 10f64.powi(-i32::from(job.machine.decimals))
                || stalls(job, w, sweep.abs() * radius, radius) => {}
        _ => return Some("arc and line mixed up".into()),
    }
    if let Some((minutes, slow)) = w.minutes {
        let takes = s.minutes(&job.machine, 0.0, 1.0);
        // emit leaves F alone when it is within 1%, and F has the machine's
        // decimals; rounded ends change a short move's length.
        let length = s.path().max((s.to[3] - s.from[3]).abs() / 60.0);
        // In G93 F has 6 digits and nothing is left alone.
        let rounding = if s.inverse { 1e-5 } else { 0.013 + resolution / s.feed };
        let slack = rounding + 4.0 * tol / length.max(1e-9) + w.wobble;
        if takes < minutes * (1.0 - slack) - 1e-7 || !slow && takes > minutes * (1.0 + slack) + 1e-7
        {
            return Some(format!("speed: takes {takes} min, was {minutes}, F{}", s.feed));
        }
    }
    let tool = |line: u32| job.tools.get(&line).map(|t| &t.shape);
    if !w.rapid && tool(s.tool).is_none() {
        return Some("feed move without its tool".into());
    }
    None
}

/// An A word made comparable, and no G2 or G3, which may be put in front.
fn normal(line: &str) -> String {
    let line = line.trim_end_matches(['\r', '\n']);
    let mut out = String::new();
    let mut chars = line.chars().peekable();
    let mut comment = false;
    while let Some(c) = chars.next() {
        comment |= c == '(' || c == ';';
        comment &= c != ')';
        out.push(c);
        if !comment && (c == 'A' || c == 'a') {
            while chars.next_if(|c| c.is_ascii_digit() || " +-.".contains(*c)).is_some() {}
        }
    }
    for code in ["G2 ", "G3 ", "g2 ", "g3 ", "G2", "G3", "g2", "g3"] {
        out = out.replace(code, "");
    }
    out.trim().to_string()
}

/// The line without a G1 that was put in front of its words.
fn without_g1(line: &str) -> String {
    let next_word = |at: &usize| line[at + 2..].trim_start().starts_with(char::is_alphabetic);
    match line.find("G1").filter(next_word) {
        Some(at) => format!("{}{}", &line[..at], line[at + 2..].trim_start()),
        None => line.to_string(),
    }
}

/// What must hold for the text, besides the moves.
fn lines(job: &Job, input: &[LineRead], output: &[LineRead]) -> Result<(), String> {
    other_lines_stay(input, output)?;
    a_is_left_alike(job, input, output)?;
    same_modes_at_the_end(job, input, output)?;
    new_lines_fit(job, input, output)
}

/// The lines that are not plain moves are all there in order, and the machine is
/// where it was when one that must stay runs.
fn other_lines_stay(input: &[LineRead], output: &[LineRead]) -> Result<(), String> {
    let mut next = 0;
    // A bare G1 cannot be restored in G93, so a later line may get it.
    let inverse = input.iter().any(|line| line.after.inverse);
    for (i, line) in input.iter().enumerate() {
        if line.step.is_some_and(|s| !s.other) {
            continue;
        }
        let stays = line.barrier || line.step.is_some();
        let wanted = normal(line.text);
        let found = output[next..].iter().position(|o| {
            let kept = normal(o.text);
            kept == wanted || inverse && without_g1(&kept) == wanted
        });
        let Some(found) = found else {
            return Err(format!("line lost: input line {} {:?}", i + 1, line.text));
        };
        let other = &output[next + found];
        next += found + 1;
        if !stays {
            continue;
        }
        let (a, b) = (line.after, other.after);
        for k in 0..4 {
            let mut off = a.at[k] - b.at[k];
            if k == 3 {
                off -= 360.0 * (off / 360.0).round();
            }
            // Also after shortened lines, which emit makes up for.
            if a.known[k] && off.abs() > 2e-6 {
                return Err(format!(
                    "state at a kept line: input line {} {:?}, axis {k} is {} not {}",
                    i + 1,
                    line.text,
                    b.at[k],
                    a.at[k]
                ));
            }
        }
    }
    Ok(())
}

/// A, as the program names it, is the very same where it is lost and at the
/// end: skipped turns are not left for what follows.
fn a_is_left_alike(job: &Job, input: &[LineRead], output: &[LineRead]) -> Result<(), String> {
    let lost = |lines: &[LineRead]| -> Vec<Option<f64>> {
        let last = lines.len().saturating_sub(1);
        let loses = |line: &LineRead| {
            words(line.text).iter().any(|&(c, n)| c == 'M' && loses_a(n))
        };
        let visible = |a: &crate::interp::After| a.known[3].then_some(a.at[3] - a.shift[3]);
        // Homing of A goes from where A is: what it was before the line.
        let homes = |line: &LineRead| {
            let words = words(line.text);
            let g = |code: f64| words.iter().any(|&(c, n)| c == 'G' && n == code);
            let axis = |of: &str| words.iter().any(|&(c, _)| of.contains(c));
            (g(28.0) || g(30.0)) && (axis("A") || !axis("XYZ")) || g(53.0) && axis("A")
        };
        (lines.iter().enumerate())
            .flat_map(|(i, line)| {
                let before = (i > 0 && homes(line)).then(|| visible(&lines[i - 1].after));
                let here = (i == last || loses(line)).then(|| visible(&line.after));
                before.into_iter().chain(here)
            })
            .collect()
    };
    let (a, b) = (lost(input), lost(output));
    let same = |(a, b): (&Option<f64>, &Option<f64>)| match (a, b) {
        (Some(a), Some(b)) => (a - b).abs() < 1e-5 + tolerance(job),
        (a, b) => a == b,
    };
    if a.len() != b.len() || !a.iter().zip(&b).all(same) {
        return Err(format!("turns are left: A where lost and at the end {a:?} became {b:?}"));
    }
    Ok(())
}

/// What the controller remembers at the end.
fn same_modes_at_the_end(
    job: &Job,
    input: &[LineRead],
    output: &[LineRead],
) -> Result<(), String> {
    // A bare G1 cannot be restored in G93.
    let inverse = input.iter().any(|line| line.after.inverse);
    if let (Some(a), Some(b)) = (input.last(), output.last()) {
        let (a, b) = (a.after, b.after);
        let step = 10f64.powi(-i32::from(job.machine.decimals));
        let feed = a.inverse != b.inverse || (a.feed - b.feed).abs() > step.max(a.feed * 0.001);
        let motion = matches!((a.motion, b.motion), (Some(0), Some(1)))
            || matches!((a.motion, b.motion), (Some(1), Some(0))) && !inverse;
        let moved = (0..3).any(|k| a.at[k] != b.at[k] && (a.at[k] - b.at[k]).abs() > 2e-6);
        let rapid = (a.rapid_feed - b.rapid_feed).abs() > step.max(a.rapid_feed * 0.001);
        if a.absolute != b.absolute || a.plane != b.plane || feed || rapid || motion || moved {
            return Err(format!("modes at the end: input {a:?}, output {b:?}"));
        }
    }
    Ok(())
}

/// No new line is longer than the controller reads.
fn new_lines_fit(job: &Job, input: &[LineRead], output: &[LineRead]) -> Result<(), String> {
    let length = |text: &str| text.trim_end_matches(['\r', '\n']).len();
    if let Some(limit) = job.machine.dialect.max_line_length {
        for line in output {
            let new = !input.iter().any(|i| normal(i.text) == normal(line.text));
            if new && length(line.text) > limit {
                return Err(format!("line too long: {:?} for {limit}", line.text));
            }
        }
    }
    Ok(())
}

/// Whether an M code may move A: a tool change, or one that is not known.
fn loses_a(code: f64) -> bool {
    ![0.0, 1.0, 2.0, 3.0, 4.0, 5.0, 7.0, 8.0, 9.0, 30.0].contains(&code)
}

/// The output stays in the ranges of the input, and each of its places below
/// the retract height is one of the input or straight above one, at the same
/// X, Y and A.
fn bounds(
    job: &Job,
    done: &Optimized,
    input: &[LineRead],
    output: &[LineRead],
) -> Result<(), String> {
    let tol = 3.0 * tolerance(job) + 1e-5;
    let retract = done.retract_z;
    let endless = job.machine.rotary.endless;
    let steps: Vec<Step> = input.iter().filter_map(|l| l.step).collect();

    // The lowest and highest of each axis that the input goes to.
    let mut range = [[f64::INFINITY, f64::NEG_INFINITY]; 4];
    let samples = |step: &Step| {
        let count = if step.arc.is_some() { 64 } else { 4 };
        let step = *step;
        (0..=count).map(move |i| step.at(f64::from(i) / f64::from(count)))
    };
    // Finer for the ranges: an arc may reach farther than a few samples.
    let fine = |step: &Step| {
        let count = if step.arc.is_some() { 4096 } else { 1 };
        let step = *step;
        (0..=count).map(move |i| step.at(f64::from(i) / f64::from(count)))
    };
    for at in steps.iter().flat_map(fine) {
        for k in 0..4 {
            range[k] = [range[k][0].min(at[k]), range[k][1].max(at[k])];
        }
    }
    range[2][1] = range[2][1].max(retract);

    // Every place of the output is in those, and below the retract height at or
    // above a place of the input.
    for step in output.iter().filter_map(|l| l.step).filter(|s| s.known_way) {
        for at in samples(&step) {
            // Arcs are sampled, and may reach a hair farther than the samples.
            let slack = if step.arc.is_some() { tol + 0.02 } else { tol + 1e-4 };
            for k in 0..4 {
                let limited = k < 3 || !endless;
                if limited && (at[k] < range[k][0] - slack || at[k] > range[k][1] + slack) {
                    return Err(format!(
                        "out of range: output line {} goes to {at:?}, axis {k} of the input is {:?}",
                        step.line + 1,
                        range[k]
                    ));
                }
            }
            // A line for a tiny arc, see stalls(), is this far beside it.
            let community = job.machine.dialect.firmware.seek_rate().is_some();
            let chord = if community && step.inverse && step.arc.is_none() { 0.002 } else { 0.0 };
            if at[2] < retract - tol && !steps.iter().any(|s| is_above(s, at, tol + chord)) {
                return Err(format!(
                    "goes where the input never went: output line {} at {at:?}, below {retract}",
                    step.line + 1
                ));
            }
        }
    }
    Ok(())
}

/// Is `at` on the way of this step, or straight above a place of it?
fn is_above(step: &Step, at: [f64; 4], tol: f64) -> bool {
    // A piece of an arc that is not quite round has a circle of its own.
    let tol = tol + step.arc.map_or(0.0, |a| (a.radii[1] - a.radii[0]).abs());
    // How far the place at t is off in X, Y and A, whole turns aside.
    let off = |t: f64| {
        let p = step.at(t);
        let a = at[3] - p[3];
        (p[0] - at[0]).hypot(p[1] - at[1]).hypot(a - 360.0 * (a / 360.0).round())
    };
    let good = |t: f64| off(t) <= tol && step.at(t)[2] <= at[2] + tol;
    // From a place near enough, is one as far as it stays near low enough? At
    // the edge of an arc many places are near, at other heights.
    let around = |near: f64| {
        [0.0, 1.0].iter().any(|&end| {
            let (mut inside, mut outside) = (near, end);
            for _ in 0..50 {
                let middle = (inside + outside) / 2.0;
                if off(middle) <= tol {
                    inside = middle;
                } else {
                    outside = middle;
                }
            }
            good(inside)
        })
    };
    if good(0.0) || good(1.0) {
        return true;
    }
    let (from, to) = (step.from, step.to);
    if step.arc.is_none() {
        // Linear in t: the nearest, for each count of whole turns in reach.
        let d = [to[0] - from[0], to[1] - from[1], to[3] - from[3]];
        let length = d.iter().map(|d| d * d).sum::<f64>();
        if length == 0.0 {
            return false;
        }
        let turns = |a: f64| ((a - at[3]) / 360.0).round() as i64;
        let (first, last) = (turns(from[3].min(to[3])), turns(from[3].max(to[3])));
        return (first..=last).any(|n| {
            let goal = [at[0], at[1], at[3] + 360.0 * n as f64];
            let start = [from[0], from[1], from[3]];
            let dot: f64 = (0..3).map(|k| (goal[k] - start[k]) * d[k]).sum();
            // Where the line is steep, rounding X or Y moves the nearest place up.
            around((dot / length).clamp(0.0, 1.0))
        });
    }
    // An arc: the best of many places, then closer around it.
    let count = 8192;
    let t = |i: i32| f64::from(i.clamp(0, count)) / f64::from(count);
    (0..=count).any(|i| {
        let near = off(t(i)) <= off(t(i - 1)) && off(t(i)) <= off(t(i + 1));
        near && {
            let (mut low, mut high) = (t(i - 1), t(i + 1));
            for _ in 0..50 {
                let (a, b) = (low + (high - low) / 3.0, high - (high - low) / 3.0);
                if off(a) < off(b) {
                    high = b;
                } else {
                    low = a;
                }
            }
            good(low) || off(low) <= tol && around(low)
        }
    })
}

/// Without slowing down the program must not take longer.
fn time(job: &Job, input: &[LineRead], output: &[LineRead]) -> Result<(), String> {
    if job.optimize.slow_down.is_some() {
        return Ok(());
    }
    let minutes = |lines: &[LineRead]| -> (f64, f64) {
        let steps = lines.iter().filter_map(|l| l.step);
        steps.fold((0.0, 0.0), |(all, feed), s| {
            let m = s.minutes(&job.machine, 0.0, 1.0);
            (all + m, feed + if s.rapid { 0.0 } else { m })
        })
    };
    let ((before, feed), (after, _)) = (minutes(input), minutes(output));
    let wobble: f64 = input
        .iter()
        .filter_map(|l| l.step)
        .map(|s| s.wobble(&job.machine) * s.minutes(&job.machine, 0.0, 1.0))
        .sum();
    // The 1% that emit may be off in F.
    if after > before + 0.011 * feed + wobble + 1e-4 {
        return Err(format!("takes longer: {before} min before, {after} after"));
    }
    Ok(())
}

/// With slowing down, every segment that cut is slow enough for its load, or
/// there is a reason why not.
fn load(
    job: &Job,
    before: &Simulation,
    done: &Optimized,
    events: &mut Events,
) -> Result<(), String> {
    let Some(slow) = &job.optimize.slow_down else { return Ok(()) };
    for edit in &done.plan.edits {
        let limited = |s: &Segment| {
            s.move_id == edit.from.move_id && slow.max_load.contains_key(&s.tool)
        };
        if matches!(edit.replacement, Replacement::Slow { .. })
            && !before.segments.iter().any(limited)
        {
            return Err(format!("slowed a tool without a limit: {edit:?}"));
        }
    }

    // Every segment that cut with too high a load.
    let input = read(&job.gcode, job)?;
    for (segment, result) in before.segments.iter().zip(&before.analysis.results) {
        let Some(&max_load) = slow.max_load.get(&segment.tool) else { continue };
        if segment.rapid || result.class != Class::Cutting || result.load <= max_load {
            continue;
        }
        let step = input[segment.line as usize].step;
        let Some(step) = step else { continue };
        if step.other || !step.certain {
            events.add("loads over the limit on lines that stay".into());
            continue;
        }
        let (factor, lowest) = slowed_time(job, done, segment, &step);
        // The new time as worked out here, finer than the product's segments:
        // where an axis limits part of an arc, the two differ a little.
        let after = result.load * segment.minutes
            / (factor * step.minutes(&job.machine, segment.t0, segment.t1));
        if after > max_load * (1.02 + step.wobble(&job.machine)) {
            // The F that runs just this part as fast as it goes now: where
            // turning, not that of the line.
            let own = |to: f64| {
                let (a, b) = (step.at(segment.t0), step.at(to));
                let path = step.path() * (to - segment.t0);
                job.machine.feed_distance(&a, &b, path) / step.minutes(&job.machine, segment.t0, to)
            };
            // Neighbors slowed as one get one F, which may be too low already
            // where that one ends.
            let ends = (0..=64).map(|i| segment.t1 + (1.0 - segment.t1) * f64::from(i) / 64.0);
            let slowest = ends.map(own).fold(f64::INFINITY, f64::min);
            if lowest || slowest <= slow.min_feed * 1.02 {
                events.add("loads over the limit at the lowest feed".into());
            } else {
                let what = if step.arc.is_some() || step.from[3] != step.to[3] {
                    "load over the limit on an arc or turning move"
                } else {
                    "load over the limit"
                };
                return Err(format!(
                    "{what}: line {} segment {:?}..{:?} has {} before and {after} \
                     after, limit {}",
                    segment.line + 1,
                    segment.t0,
                    segment.t1,
                    result.load,
                    max_load
                ));
            }
        }
    }

    // Splitting lines anew must not make the highest load much higher.
    let now = highest_loads(&done.simulation.analysis, &done.simulation.segments);
    let was = highest_loads(&before.analysis, &before.segments);
    let grew = |(tool, &limit): (&u32, &f64)| {
        let was = was.get(tool).copied().unwrap_or(0.0);
        now.get(tool).is_some_and(|&now| now > 1.5 * limit && now > 1.2 * was)
    };
    if slow.max_load.iter().any(grew) {
        events.add("highest load grew by re-splitting".into());
    }
    Ok(())
}

/// How long the segment takes with the planned feeds, as a share of its time
/// before, and whether one of them is at the lowest feed.
fn slowed_time(job: &Job, done: &Optimized, segment: &Segment, step: &Step) -> (f64, bool) {
    let Some(slow) = &job.optimize.slow_down else { return (1.0, false) };
    let (mut factor, mut lowest) = (0.0, false);
    let mut covered = 0.0;
    for edit in &done.plan.edits {
        let Replacement::Slow { feed } = edit.replacement else { continue };
        let inside = (segment.t1.min(edit.to.t) - segment.t0.max(edit.from.t)).max(0.0);
        if edit.from.move_id != segment.move_id || inside <= 0.0 {
            continue;
        }
        // The new line by itself, with its own F, against the same part of the
        // old one.
        let (a, b) = (edit.from.t, edit.to.t);
        // As emit writes it: a speed, or one over the minutes.
        let (speed, written) = match feed {
            Feed::Speed(speed) | Feed::Rapid(speed) => (speed, speed),
            Feed::Minutes(minutes) => {
                let path = step.path() * (b - a);
                let distance = job.machine.feed_distance(&step.at(a), &step.at(b), path);
                (distance / minutes, 1.0 / minutes)
            }
        };
        let line = step.piece(a, b, written);
        let [from, to] = [segment.t0.max(a), segment.t1.min(b)];
        let takes = line.minutes(&job.machine, (from - a) / (b - a), (to - a) / (b - a));
        factor += inside * takes / step.minutes(&job.machine, from, to);
        covered += inside;
        lowest |= speed <= slow.min_feed * 1.001;
    }
    factor += segment.t1 - segment.t0 - covered;
    factor /= segment.t1 - segment.t0;
    (factor, lowest)
}

/// The same job run with other worker counts and slab sizes gives the same.
fn same_when_split(
    job: &Job,
    workers: usize,
    slab_bytes: u64,
    before: &Simulation,
    done: &Optimized,
) -> Result<(), String> {
    let mut other = job.clone();
    other.analysis.workers = workers;
    let limits = Limits { slab_bytes, view_voxels: 100_000_000 };

    let a = other.simulate_within(&limits, &Quiet).map_err(|e| format!("split run: {e}"))?;
    let b = other.optimize_within(&limits, &a, &Quiet).map_err(|e| format!("split run: {e}"))?;
    let same = |x: &VoxelGrid, y: &VoxelGrid| {
        let [nx, ny, nz] = x.dims();
        x.dims() == y.dims()
            && (0..nx).all(|i| {
                (0..ny).all(|j| (0..nz).all(|k| x.get(i, j, k) == y.get(i, j, k)))
            })
    };
    if a.analysis != before.analysis || !same(&a.grid, &before.grid) {
        return Err(format!("split run: {workers} workers, slabs of {slab_bytes}: other simulation"));
    }
    let same_grid = same(&b.simulation.grid, &done.simulation.grid);
    if b.gcode != done.gcode || b.report != done.report || !same_grid {
        return Err(format!("split run: {workers} workers, slabs of {slab_bytes}: other result"));
    }
    Ok(())
}

/// The workers take the segments in any order, so no order may matter.
fn order(job: &Job, before: &Simulation) -> Result<(), String> {
    let shapes = |s: &Segment| job.tools.get(&s.tool).map(|tool| &tool.shape);
    let run = |reverse: bool| -> Result<VoxelGrid, String> {
        let grid = create(&job.stock, job.voxel).map_err(|e| e.message)?;
        let mut segments: Vec<&Segment> = before.segments.iter().collect();
        if reverse {
            segments.reverse();
        }
        for segment in segments {
            if let Some(shape) = shapes(segment) {
                cut(&grid, segment, shape);
            }
        }
        Ok(grid)
    };
    let (forward, backward) = (run(false)?, run(true)?);
    let [nx, ny, nz] = forward.dims();
    for x in 0..nx {
        for y in 0..ny {
            for z in 0..nz {
                let (a, b) = (forward.get(x, y, z), backward.get(x, y, z));
                if a != b {
                    let id = a.min(b) as usize;
                    return Err(format!(
                        "order of segments changes the grid: voxel {:?} is {a} in program order, \
                         {b} in reverse; input line {}",
                        [x, y, z],
                        before.segments[id - 1].line + 1
                    ));
                }
            }
        }
    }
    Ok(())
}

/// The output optimizes again.
fn again(job: &Job, done: &Optimized, events: &mut Events) -> Result<(), String> {
    let mut next = job.clone();
    next.gcode = done.gcode.clone();
    let before = next.simulate(&Quiet).map_err(|e| format!("output refused: {e}"))?;
    match next.optimize(&before, &Quiet) {
        Ok(twice) if !twice.report.passed => {
            Err(format!("second optimize fails verification: {:?}", twice.report))
        }
        Ok(_) => Ok(()),
        Err(e) if allowed(job, &e.message) => {
            events.add(format!("refused twice: {}", reason(&e.message)));
            Ok(())
        }
        Err(e) => Err(format!("second optimize error: {e}")),
    }
}

fn words_of(text: &str) -> impl Iterator<Item = (char, f64)> + '_ {
    text.lines().flat_map(words)
}

/// Whether a program has any words, for the shrinker.
pub fn is_empty(text: &str) -> bool {
    text.lines().all(|line| words(line).is_empty())
}
