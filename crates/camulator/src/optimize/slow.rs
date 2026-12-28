//! Slowing down for load, clarified_architecture.txt section 6.3.

use std::collections::{BTreeMap, VecDeque};

use super::{editable, Cursor, Edit, Planner, Replacement, SlowDown};
use crate::analysis::Analysis;
use crate::geom::Result;
use crate::gcode::Feed;
use crate::machine::FeedRule;
use crate::segment::Segment;

/// Speeds are whole powers of this share of the present one.
const STEP: f64 = 0.9;

/// Sums of many segment lengths are off by more than one length is.
const SAME_DISTANCE: f64 = 1e-6;

/// The Slow edits for what the `air` edits leave, in program order.
pub(super) fn edits(
    planner: &Planner,
    analysis: &Analysis,
    air: &[Edit],
    slow_down: &SlowDown,
) -> Result<Vec<Edit>> {
    let segments = planner.segments;
    let step_counts = steps(planner, analysis, &slow_down.max_load);
    let in_air_edits = covered(segments, air);
    let slowable = |i: usize| {
        step_counts[i] > 0 && !in_air_edits[i] && editable(planner.program, segments[i].line)
    };
    let mut edits = Vec::new();
    let mut at = 0;
    while at < segments.len() {
        let mut end = at + 1;
        if slowable(at) {
            // Neighbors of one move with the same speed become one edit.
            while end < segments.len()
                && segments[end].move_id == segments[at].move_id
                && step_counts[end] == step_counts[at]
                && slowable(end)
            {
                end += 1;
            }
            edits.extend(edit(planner, &segments[at..end], step_counts[at], slow_down.min_feed)?);
        }
        at = end;
    }
    Ok(edits)
}

/// How many steps of STEP bring a load within the limit.
fn steps_for(load: f64, max_load: f64) -> u32 {
    if load <= max_load {
        return 0;
    }
    // Rounding must not add a step to a load that is exactly a power above.
    let steps = ((max_load / load).ln() / STEP.ln() - 1e-9).ceil();
    // Far beyond any speed that is left, and safe to raise a number to.
    steps.min(10_000.0) as u32
}

/// Per segment: the most steps that it, or a feed segment that starts within the
/// lead-in after its end, needs. 0 for a rapid.
fn steps(planner: &Planner, analysis: &Analysis, max_load: &BTreeMap<u32, f64>) -> Vec<u32> {
    let segments = planner.segments;
    let lead_in = planner.settings.lead_in;
    let mut steps = vec![0; segments.len()];
    // Walking backwards: of the later segments, how far from the end of the
    // walk each starts and the steps it needs. The farthest is in front, and
    // only those that need more than every nearer one are kept, so the front
    // has the most. Each segment goes in and out once.
    let mut ahead: VecDeque<(f64, u32)> = VecDeque::new();
    let mut walked = 0.0;
    for (i, segment) in segments.iter().enumerate().rev() {
        let barrier = i + 1 < segments.len() && planner.barrier_before(i + 1);
        if barrier || segment.rapid {
            ahead.clear();
        }
        if segment.rapid {
            continue;
        }
        while ahead.front().is_some_and(|&(start, _)| walked - start + SAME_DISTANCE >= lead_in) {
            ahead.pop_front();
        }
        let limit = max_load.get(&segment.tool);
        let own = limit.map_or(0, |&most| steps_for(analysis.results[i].load, most));
        steps[i] = ahead.front().map_or(own, |&(_, most)| most.max(own));
        walked += segment.length;
        while ahead.back().is_some_and(|&(_, other)| other <= own) {
            ahead.pop_back();
        }
        ahead.push_back((walked, own));
    }
    steps
}

/// Per segment: it is part of one of these edits, which are in program order.
fn covered(segments: &[Segment], edits: &[Edit]) -> Vec<bool> {
    let mut ahead = edits.iter().peekable();
    segments
        .iter()
        .map(|s| {
            let start = (s.move_id, s.t0);
            while ahead.next_if(|e| (e.to.move_id, e.to.t) <= start).is_some() {}
            ahead.peek().is_some_and(|e| (e.from.move_id, e.from.t) <= start)
        })
        .collect()
}

/// One edit for these segments of one move. None if it may not be edited or
/// would not get slower.
fn edit(planner: &Planner, part: &[Segment], steps: u32, min_feed: f64) -> Result<Option<Edit>> {
    let (first, last) = (&part[0], &part[part.len() - 1]);
    let moves = planner.moves(first.move_id, first.move_id)?;
    let m = &moves[0];
    if !planner.program.starts_certain(m) {
        return Ok(None);
    }
    let (start, end) = (m.at(first.t0), m.at(last.t1));
    let path = m.path_mm() * (last.t1 - first.t0);
    let distance = planner.machine.feed_distance(&start, &end, path);
    if distance == 0.0 {
        return Ok(None);
    }
    // The lowest F that one of the segments needs: an axis limit may have some
    // take longer than others. Each gets its share of the new line's time.
    let slowed = STEP.powi(steps as i32);
    let needs = part.iter().map(|s| {
        let share = (s.t1 - s.t0) / (last.t1 - first.t0);
        (share, s.minutes / slowed)
    });
    let feed = match m.feed {
        Some(Feed::Minutes(_)) => {
            let longest = needs.map(|(share, minutes)| minutes / share).fold(0.0, f64::max);
            Feed::Minutes(longest.min(distance / min_feed))
        }
        _ => {
            let speeds = needs.map(|(share, minutes)| distance * share / minutes);
            let mut speed = speeds.fold(f64::INFINITY, f64::min);
            // With surface speed, the radius of a part is not that of the whole:
            // what is worked out from it could be faster than the F it had.
            let surface = planner.machine.rotary.feed_rule == FeedRule::SurfaceSpeed;
            if let Some(Feed::Speed(had)) = m.feed.filter(|_| surface) {
                speed = speed.min(planner.machine.piece_speed(m, first.t0, last.t1, had) * slowed);
            }
            Feed::Speed(speed.max(min_feed))
        }
    };
    let minutes: f64 = part.iter().map(|s| s.minutes).sum();
    // An axis limit or the lowest feed may leave nothing to gain.
    let takes = planner.machine.duration(&start, &end, path, Some(feed));
    let slower = takes > minutes * (1.0 + 1e-9);
    Ok(slower.then_some(Edit {
        from: Cursor { move_id: m.id, t: first.t0 },
        to: Cursor { move_id: m.id, t: last.t1 },
        replacement: Replacement::Slow { feed },
    }))
}
