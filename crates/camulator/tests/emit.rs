//! Tests for the emit module, written from clarified_architecture.txt section
//! 6.4. Plans are made by hand.
//!
//! The main check, `check`, is semantic: the output is parsed again and its
//! moves and controller states are compared with what the original program and
//! the plan require, within output rounding. A few exact texts pin the format:
//! words separated by one space, in the order G, axes, F, and "0.5" not ".5".
//! A kept line may gain a G2 or G3 in front of its words, and nothing else.

mod common;

use std::path::Path;

use camulator::analysis::{Analysis, Class, SegmentResult};
use camulator::emit::{emit, emit_with_origins, Origin};
use camulator::gcode::{parse, ControllerState, Line, LineContent, Motion, Move, Program};
use camulator::geom::{Axes, Pose};
use camulator::gcode::{Dialect, Feed, Firmware};
use camulator::machine::{FeedRule, Machine, RotaryAxis};
use camulator::optimize::{plan, Edit, OptimizeSettings, Plan, Replacement, SlowDown};
use camulator::segment::{Path as Cut, Segment};
use camulator::stock::{Stock, StockShape};
use common::{edit, machine, seeded, surface_stock, table, Random, UP, ZERO};

/// Coordinates may be off by the output rounding, also after many relative
/// moves.
const NEAR: f64 = 0.003;
const PLUNGE_FEED: f64 = 150.0;

// ---------------------------------------------------------------- fixtures

fn limited(limit: Option<usize>) -> Machine {
    let mut machine = machine();
    machine.dialect.max_line_length = limit;
    machine
}

fn program_on(text: &str, machine: &Machine) -> Program {
    parse(text, ZERO, &machine.dialect).unwrap_or_else(|e| panic!("{e} in {text:?}"))
}

fn program(text: &str) -> Program {
    program_on(text, &machine())
}

fn rapid(from: (u32, f64), to: (u32, f64)) -> Edit {
    edit(from, to, Replacement::Rapid)
}

fn relink_at(from: (u32, f64), to: (u32, f64), clear_z: f64, plunge_from_z: f64) -> Edit {
    let replacement = Replacement::Relink {
        clear_z,
        plunge_from_z,
        plunge_feed: PLUNGE_FEED,
        turns: 0,
    };
    edit(from, to, replacement)
}

/// A relink with the heights the planner would choose: clear_z 10 or the higher
/// end of the run, and a 1 mm plunge unless the run ends with a G0.
fn relink(text: &str, from: (u32, f64), to: (u32, f64)) -> Edit {
    let program = program(text);
    let start = program.moves[from.0 as usize].at(from.1);
    let last = &program.moves[to.0 as usize];
    let end = last.at(to.1);
    let clear = 10.0_f64.max(start[2]).max(end[2]);
    let plunge = if last.motion == Motion::Rapid && to.1 == 1.0 {
        end[2]
    } else {
        clear.min(end[2] + 1.0)
    };
    relink_at(from, to, clear, plunge)
}

fn emitted_on(text: &str, edits: &[Edit], machine: &Machine) -> String {
    let program = program_on(text, machine);
    let plan = Plan { edits: edits.to_vec(), ..Plan::default() };
    emit(&program, &plan, machine).unwrap_or_else(|e| panic!("{e} for {text:?}"))
}

fn emitted(text: &str, edits: &[Edit]) -> String {
    emitted_on(text, edits, &machine())
}

// ---------------------------------------------------------------- the semantic check

#[derive(Debug)]
struct Want {
    motion: Motion,
    start: Axes,
    end: Axes,
    feed: Option<Feed>,
    /// Also right, for a piece whose speed is about 1% off.
    or_feed: Option<Feed>,
    tool: u32,
}

impl Want {
    fn of(m: &Move) -> Want {
        Want::piece(m, 0.0, 1.0)
    }

    /// The part of a move from a to b.
    fn piece(m: &Move, a: f64, b: f64) -> Want {
        let motion = match m.motion {
            Motion::Arc {
                plane,
                center,
                sweep,
            } => Motion::Arc {
                plane,
                center,
                sweep: sweep * (b - a),
            },
            other => other,
        };
        Want {
            motion,
            start: m.at(a),
            end: m.at(b),
            feed: share_of(m.feed, b - a),
            or_feed: share_of(m.feed, b - a),
            tool: m.tool,
        }
    }

    /// A kept part of a split move, with the F that keeps its speed.
    fn kept(m: &Move, a: f64, b: f64, machine: &Machine) -> Want {
        let mut want = Want::piece(m, a, b);
        let whole = machine.feed_distance(&m.start, &m.end, m.path_mm()) * (b - a);
        if let (Some(Feed::Speed(speed)), true) = (m.feed, whole > 0.0) {
            let path = m.path_mm() * (b - a);
            let ratio = machine.feed_distance(&want.start, &want.end, path) / whole;
            let off = (ratio - 1.0).abs();
            if off > 0.0099 {
                want.feed = Some(Feed::Speed(speed * ratio));
                want.or_feed = want.feed;
            }
            if off < 0.0101 {
                want.or_feed = m.feed;
            }
        }
        want
    }

    /// Too small to matter: it goes nowhere after rounding.
    fn is_nothing(&self) -> bool {
        let still = (0..4).all(|i| (self.end[i] - self.start[i]).abs() < NEAR);
        match self.motion {
            Motion::Arc { sweep, .. } => still && sweep.abs() < 1.0,
            _ => still,
        }
    }
}

/// The moves of the output, as the original program and the plan require.
fn wanted(program: &Program, edits: &[Edit], machine: &Machine) -> Vec<Want> {
    let mut want = Vec::new();
    // Where G0 has its own speed, new ones get the fastest that the program
    // gives it, once it has given one.
    let speeds = program.lines.iter().filter_map(|line| line.state_after.rapid_feed.map(|f| f.mm));
    let fastest = speeds.reduce(f64::max);
    let new_rapid = |m: &Move| {
        let known = program.lines[m.line as usize].state_after.rapid_feed;
        known.and(fastest).map(Feed::Speed)
    };
    for m in &program.moves {
        let mut done = 0.0;
        for e in edits
            .iter()
            .filter(|e| e.from.move_id <= m.id && m.id <= e.to.move_id)
        {
            let a = if e.from.move_id == m.id { e.from.t } else { 0.0 };
            let b = if e.to.move_id == m.id { e.to.t } else { 1.0 };
            if a > done {
                want.push(Want::kept(m, done, a, machine));
            }
            done = b;
            if e.to.move_id != m.id {
                continue;
            }
            let start = program.moves[e.from.move_id as usize].at(e.from.t);
            let end = m.at(e.to.t);
            let mut step = |motion, start, end, feed| {
                want.push(Want {
                    motion,
                    start,
                    end,
                    feed,
                    or_feed: feed,
                    tool: m.tool,
                })
            };
            match e.replacement {
                Replacement::Rapid => step(Motion::Rapid, start, end, new_rapid(m)),
                // The same path, at its own F.
                Replacement::Slow { feed } => {
                    want.push(Want {
                        feed: Some(feed),
                        or_feed: Some(feed),
                        ..Want::piece(m, a, b)
                    });
                }
                Replacement::Relink {
                    clear_z,
                    plunge_from_z,
                    plunge_feed,
                    turns,
                } => {
                    let mut end = end;
                    end[3] -= 360.0 * f64::from(turns);
                    let mut up = start;
                    up[2] = clear_z;
                    let mut over = end;
                    over[2] = clear_z;
                    let mut down = end;
                    down[2] = plunge_from_z;
                    let speed = new_rapid(&program.moves[e.from.move_id as usize]);
                    step(Motion::Rapid, start, up, speed);
                    step(Motion::Rapid, up, over, speed);
                    step(Motion::Rapid, over, down, speed);
                    step(Motion::Linear, down, end, Some(Feed::Speed(plunge_feed)));
                }
            }
        }
        if done == 0.0 {
            want.push(Want::of(m));
        } else if done < 1.0 {
            want.push(Want::kept(m, done, 1.0, machine));
        }
    }
    want.retain(|w| !w.is_nothing());
    want
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() < NEAR
}

fn near_axes(a: &Axes, b: &Axes) -> bool {
    (0..4).all(|i| near(a[i], b[i]))
}

fn near_feed(a: Option<f64>, b: Option<f64>) -> bool {
    match (a, b) {
        (Some(a), Some(b)) => (a - b).abs() < 0.01,
        (a, b) => a == b,
    }
}

/// A part of a move takes that share of its minutes, at the same speed.
fn share_of(feed: Option<Feed>, share: f64) -> Option<Feed> {
    feed.map(|feed| match feed {
        Feed::Speed(speed) => Feed::Speed(speed),
        Feed::Minutes(minutes) => Feed::Minutes(minutes * share),
        Feed::Rapid(speed) => Feed::Rapid(speed),
    })
}

fn near_rate(a: Option<Feed>, b: Option<Feed>) -> bool {
    match (a, b) {
        (Some(Feed::Speed(a)), Some(Feed::Speed(b))) => near_feed(Some(a), Some(b)),
        // Written with 6 significant digits.
        (Some(Feed::Minutes(a)), Some(Feed::Minutes(b))) => (a - b).abs() <= 2e-5 * a,
        (a, b) => a == b,
    }
}

/// Is the speed right? Where rounding took a hair of XYZ travel out of a turn, F
/// means something else, so the times must agree. Such a move may take longer
/// if its F is unchanged.
fn same_speed(want: &Want, got: &Want, machine: &Machine) -> bool {
    let same_feed = near_rate(want.feed, got.feed) || near_rate(want.or_feed, got.feed);
    let path = |w: &Want| (0..3).map(|i| w.end[i] - w.start[i]).fold(0.0, f64::hypot);
    let turns = (3..4).any(|i| (got.end[i] - got.start[i]).abs() > 1e-6);
    let lost_travel = want.motion == Motion::Linear && path(want) > 1e-6 && path(got) <= 1e-6;
    let speed = |feed| match feed {
        Some(Feed::Speed(speed)) => Some(speed),
        _ => None,
    };
    let (Some(want_feed), Some(got_feed), true) =
        (speed(want.feed), speed(got.feed), lost_travel && turns)
    else {
        return same_feed;
    };
    let wanted = machine.feed_distance(&want.start, &want.end, path(want)) / want_feed;
    let ratio = machine.feed_distance(&got.start, &got.end, 0.0) / got_feed / wanted;
    ratio > 0.99 && (ratio < 1.01 || same_feed)
}

fn same_motion(want: &Want, got: Motion) -> bool {
    match (want.motion, got) {
        // Ends that round to one point: written as G1.
        (Motion::Arc { sweep, .. }, Motion::Linear) if sweep.abs() < 1.0 => {
            (0..3).filter(|&i| near(want.start[i], want.end[i])).count() >= 2
        }
        (
            Motion::Arc {
                plane: p1,
                center: c1,
                sweep: s1,
            },
            Motion::Arc {
                plane: p2,
                center: c2,
                sweep: s2,
            },
        ) => {
            // The third coordinate of the center is just the start's level.
            let normal = match p1 {
                camulator::gcode::Plane::XY => 2,
                camulator::gcode::Plane::ZX => 1,
                camulator::gcode::Plane::YZ => 0,
            };
            // On a tiny arc, rounding alone turns the ends noticeably.
            let radius = (0..3)
                .filter(|&i| i != normal)
                .map(|i| want.start[i] - c1[i])
                .fold(0.0, f64::hypot);
            let tolerance = 0.2 + (0.0006 / radius).to_degrees();
            p1 == p2
                && (0..3).all(|i| i == normal || near(c1[i], c2[i]))
                && (s1 - s2).abs() < tolerance
        }
        (a, b) => a == b,
    }
}

fn same_position(a: &[Option<f64>; 4], b: &[Option<f64>; 4]) -> bool {
    a.iter().zip(b).all(|pair| match pair {
        (Some(a), Some(b)) => near(*a, *b),
        (a, b) => a == b,
    })
}

/// What the output controller remembers differently, if anything.
fn state_difference(want: &ControllerState, got: &ControllerState) -> Option<String> {
    let same = want.motion == got.motion
        && want.plane == got.plane
        && want.absolute == got.absolute
        && want.inches == got.inches
        && want.inverse_time == got.inverse_time
        && near_feed(want.feed.map(|f| f.mm), got.feed.map(|f| f.mm))
        && near_feed(want.feed.map(|f| f.written), got.feed.map(|f| f.written))
        && want.loaded_tool == got.loaded_tool
        && want.selected_tool == got.selected_tool
        && near_axes(&want.shift, &got.shift)
        && same_position(&want.position, &got.position);
    (!same).then(|| format!("wanted state {want:?}\ngot {got:?}"))
}

/// The line numbers each edit replaces.
fn touched(program: &Program, edits: &[Edit]) -> Vec<bool> {
    let mut touched = vec![false; program.lines.len()];
    for e in edits {
        let first = program.moves[e.from.move_id as usize].line as usize;
        let last = program.moves[e.to.move_id as usize].line as usize;
        touched[first..=last].iter_mut().for_each(|t| *t = true);
    }
    touched
}

/// The line with a G1, G2 or G3 in front of its words, after a line number. Only a
/// move line that relies on an arc mode may look like this.
fn with_arc_code(program: &Program, line: &Line) -> Vec<String> {
    let LineContent::Move { id, .. } = line.content else {
        return Vec::new();
    };
    let state = &line.state_after;
    let code = match state.motion {
        Some(code @ (2 | 3)) if !program.moves[id as usize].states_motion => code,
        // A bare G1 cannot be restored in G93. A later line may get it, also
        // after G94.
        Some(1) if has_inverse_time(program) && !program.moves[id as usize].states_motion => 1,
        _ => return Vec::new(),
    };
    let text = &line.text;
    let mut at = 0;
    if text.starts_with('N') || text.starts_with('n') {
        at = 1 + text[1..].len() - text[1..].trim_start_matches(|c: char| c.is_ascii_digit()).len();
        at = text.len() - text[at..].trim_start().len();
    }
    let (number, words) = text.split_at(at);
    vec![
        format!("{number}G{code} {words}"),
        format!("{number}G{code}{words}"),
    ]
}

fn is_kept_as(program: &Program, line: &Line, out: &str) -> bool {
    line.text == out || with_arc_code(program, line).iter().any(|l| l == out)
}

/// A non-move line may see another motion mode than G2 or G3: that is only
/// restored on the next line that relies on it. So is G1 in a program with G93,
/// where a bare G1 cannot be written.
fn kept_state_difference(line: &Line, got: &ControllerState, inverse: bool) -> Option<String> {
    let mut want = line.state_after.clone();
    let is_move = matches!(line.content, LineContent::Move { .. });
    if !is_move && matches!(want.motion, Some(2 | 3)) || !is_move && unrestorable(&want, got, inverse) {
        want.motion = got.motion;
    }
    state_difference(&want, got)
}

/// Takes over the A of `got` where it is whole turns off.
fn as_turned(want: &mut ControllerState, got: &ControllerState) {
    want.shift = turned_to(want.shift, got.shift);
    if let (Some(a), Some(b)) = (want.position[3], got.position[3]) {
        if same_angle(a, b) {
            want.position[3] = Some(b);
        }
    }
}

fn unrestorable(want: &ControllerState, got: &ControllerState, inverse: bool) -> bool {
    inverse && want.motion == Some(1) && matches!(got.motion, Some(0 | 2 | 3))
}

fn has_inverse_time(program: &Program) -> bool {
    program.lines.iter().any(|line| line.state_after.inverse_time)
}

fn difference_of(line: &Line, got: &ControllerState, turns: bool, inverse: bool) -> Option<String> {
    let mut line = line.clone();
    if turns {
        as_turned(&mut line.state_after, got);
    }
    kept_state_difference(&line, got, inverse)
}

/// Format rules for every line that is not in the input.
fn assert_new_lines_are_well_formed(text: &str, out: &str, machine: &Machine) {
    let old: Vec<&str> = text.split_inclusive('\n').collect();
    let before = program_on(text, machine);
    let coded: Vec<String> = before
        .lines
        .iter()
        .flat_map(|l| with_arc_code(&before, l))
        .collect();
    for line in out.split_inclusive('\n') {
        if old.contains(&line) {
            continue;
        }
        let body = line.trim_end_matches(&['\r', '\n'][..]);
        if coded.iter().any(|l| l == line) {
            // An old line with a code in front: only its length is new.
            if let Some(limit) = machine.dialect.max_line_length {
                assert!(body.len() <= limit, "{} characters: {body:?}", body.len());
            }
            continue;
        }
        let arc = body.split(['G']).skip(1).any(|rest| {
            let digits: String = rest.chars().take_while(char::is_ascii_digit).collect();
            matches!(digits.as_str(), "2" | "3" | "02" | "03")
        });
        let goes = body.contains(['X', 'Y', 'Z', 'I', 'J', 'K', 'R']);
        assert!(!arc || goes, "a bare arc code: {body:?}");
        assert!(body.is_ascii(), "not ASCII: {body:?}");
        assert!(!body.starts_with('N'), "line number: {body:?}");
        if let Some(limit) = machine.dialect.max_line_length {
            assert!(body.len() <= limit, "{} characters: {body:?}", body.len());
        }
        if body.starts_with('(') || body.starts_with(';') {
            continue;
        }
        for (at, c) in body.char_indices() {
            if !c.is_ascii_alphabetic() {
                continue;
            }
            let number: String = body[at + 1..]
                .trim_start()
                .chars()
                .take_while(|c| c.is_ascii_digit() || *c == '.' || *c == '-' || *c == '+')
                .collect();
            if number.contains('.') {
                assert!(
                    !number.ends_with('0') && !number.ends_with('.'),
                    "trailing zero in {body:?}"
                );
            }
            let negative_zero = number.starts_with('-') && number.parse::<f64>() == Ok(0.0);
            assert!(!negative_zero, "-0 in {body:?}");
        }
    }
}

/// The same angle, whole turns apart or not.
fn same_angle(a: f64, b: f64) -> bool {
    near((a - b) - 360.0 * ((a - b) / 360.0).round(), 0.0)
}

/// The same place for the part, and after the same way of A.
fn near_turned(want: &Want, got: &Want) -> bool {
    near_axes(&turned_to(want.start, got.start), &got.start)
        && near(got.end[3] - got.start[3], want.end[3] - want.start[3])
        && near_axes(&turned_to(want.end, got.end), &got.end)
}

/// `axes` with the A of `other`, if that is the same angle.
fn turned_to(mut axes: Axes, other: Axes) -> Axes {
    if same_angle(axes[3], other[3]) {
        axes[3] = other[3];
    }
    axes
}

/// The line without the numbers of its A words, which skipped turns change.
fn without_a(line: &str) -> String {
    let (mut out, mut comment, mut in_a) = (String::new(), false, false);
    for c in line.chars() {
        in_a = in_a && (c.is_ascii_digit() || " +-.".contains(c));
        if !in_a {
            out.push(c);
        }
        comment = (comment || c == '(') && c != ')';
        in_a = in_a || (!comment && (c == 'A' || c == 'a'));
    }
    out
}

/// Each line of the output has an origin, in the order of the input; a kept one
/// is its input line, and every line outside the edits is kept.
#[track_caller]
fn assert_origins_fit(text: &str, edits: &[Edit], machine: &Machine) {
    let before = program_on(text, machine);
    let plan = Plan { edits: edits.to_vec(), ..Plan::default() };
    let emitted = emit_with_origins(&before, &plan, machine).unwrap();
    let out: Vec<&str> = emitted.text.split_inclusive('\n').collect();
    let context = || format!("input:\n{text}\noutput:\n{}\n{:?}", emitted.text, emitted.origins);
    assert_eq!(emitted.origins.len(), out.len(), "{}", context());
    assert!(emitted.origins.windows(2).all(|pair| pair[0].line() <= pair[1].line()), "{}", context());

    // Skipped turns change the A words of kept lines.
    let turns = edits
        .iter()
        .any(|e| matches!(e.replacement, Replacement::Relink { turns, .. } if turns != 0));
    let trimmed = |line: &str| {
        let line = line.trim_end_matches(&['\r', '\n'][..]).to_string();
        if turns { without_a(&line) } else { line }
    };
    let mut kept = vec![0; before.lines.len()];
    for (&origin, line) in emitted.origins.iter().zip(&out) {
        let Origin::Kept(id) = origin else { continue };
        kept[id as usize] += 1;
        let input = &before.lines[id as usize];
        let mut forms = with_arc_code(&before, input);
        forms.push(input.text.clone());
        let same = forms.iter().any(|form| trimmed(form) == trimmed(line));
        assert!(same, "line {id} is not kept as {line:?}\n{}", context());
    }
    let touched = touched(&before, edits);
    for (id, &count) in kept.iter().enumerate() {
        assert!(count <= 1 && (touched[id] || count == 1), "line {id} kept {count} times\n{}", context());
    }
}

/// Parses the output and compares it with the original and the plan.
#[track_caller]
fn check_on(text: &str, edits: &[Edit], machine: &Machine) -> String {
    let before = program_on(text, machine);
    let out = emitted_on(text, edits, machine);
    assert_origins_fit(text, edits, machine);
    let after = parse(&out, ZERO, &machine.dialect)
        .unwrap_or_else(|e| panic!("output does not parse: {e}\n{out}"));
    let context = |what: &str| format!("{what}\ninput:\n{text}\noutput:\n{out}\nedits: {edits:?}");
    // With skipped turns, A may be whole turns off what it was.
    let turns = edits
        .iter()
        .any(|e| matches!(e.replacement, Replacement::Relink { turns, .. } if turns != 0));

    let want = wanted(&before, edits, machine);
    let got: Vec<Want> = after
        .moves
        .iter()
        .map(Want::of)
        .filter(|w| !w.is_nothing())
        .collect();
    let same = |w: &Want, g: &Want| {
        same_motion(w, g.motion)
            && if turns {
                near_turned(w, g)
            } else {
                near_axes(&w.start, &g.start) && near_axes(&w.end, &g.end)
            }
            && same_speed(w, g, machine)
            && w.tool == g.tool
    };
    // A move at the limit of the output's rounding may be on one side only.
    let slight = |w: &Want| {
        !matches!(w.motion, Motion::Arc { .. })
            && (0..4).all(|i| (w.end[i] - w.start[i]).abs() < 2.0 * NEAR)
    };
    let (mut i, mut j) = (0, 0);
    while i < want.len() || j < got.len() {
        match (want.get(i), got.get(j)) {
            (Some(w), Some(g)) if same(w, g) => (i, j) = (i + 1, j + 1),
            (Some(w), _) if slight(w) => i += 1,
            (_, Some(g)) if slight(g) => j += 1,
            (w, g) => panic!("{}", context(&format!("move {i}: wanted {w:?}\ngot {g:?}"))),
        }
    }

    // Lines outside every edit are there unchanged, and mean what they meant.
    let touched = touched(&before, edits);
    let lines: Vec<&str> = after.lines.iter().map(|l| l.text.as_str()).collect();
    let mut cursor = 0;
    let mut i = 0;
    while i < before.lines.len() {
        if touched[i] {
            i += 1;
            continue;
        }
        let end = (i..before.lines.len())
            .find(|&j| touched[j])
            .unwrap_or(before.lines.len());
        let block = &before.lines[i..end];
        let fits = |at: &usize| {
            *at + block.len() <= lines.len()
                && block
                    .iter()
                    .zip(&lines[*at..])
                    .all(|(line, out)| {
                        is_kept_as(&before, line, out)
                            || (turns && without_a(&line.text) == without_a(out))
                    })
        };
        let found = if i == 0 {
            Some(0).filter(fits)
        } else if end == before.lines.len() {
            lines
                .len()
                .checked_sub(block.len())
                .filter(|&at| at >= cursor)
                .filter(fits)
        } else {
            // A new line may read like a kept one, such as "G90": prefer the
            // place where the states agree.
            let means_the_same = |at: &usize| {
                block.iter().enumerate().all(|(k, line)| {
                    difference_of(line, &after.lines[at + k].state_after, turns, has_inverse_time(&before)).is_none()
                })
            };
            let places = || (cursor..lines.len()).filter(fits);
            places().find(means_the_same).or_else(|| places().next())
        };
        let at = found.unwrap_or_else(|| {
            panic!("{}", context(&format!("kept lines {i}..{end} are missing")))
        });
        for (k, line) in before.lines[i..end].iter().enumerate() {
            let inverse = has_inverse_time(&before);
            if let Some(difference) = difference_of(line, &after.lines[at + k].state_after, turns, inverse) {
                let place = format!("{difference}\nafter input line {}", i + k + 1);
                panic!("{}", context(&place));
            }
        }
        cursor = at + block.len();
        i = end;
    }
    if let (Some(a), Some(b)) = (before.lines.last(), after.lines.last()) {
        // With no later move to carry it, G2 or G3 is not restored.
        let mut want = a.state_after.clone();
        let unrestorable = unrestorable(&want, &b.state_after, has_inverse_time(&before));
        if matches!(want.motion, Some(2 | 3)) || unrestorable {
            want.motion = b.state_after.motion;
        }
        if turns {
            as_turned(&mut want, &b.state_after);
        }
        if let Some(difference) = state_difference(&want, &b.state_after) {
            panic!("{}", context(&format!("{difference}\nat the end")));
        }
    }

    // Comments and mode-only lines inside an edit stay, in order.
    let mut from = 0;
    for (i, line) in before.lines.iter().enumerate() {
        let stays = matches!(line.content, LineContent::Passive | LineContent::ModeOnly);
        if touched[i] && stays {
            let at = (from..lines.len()).find(|&at| lines[at] == line.text);
            let at = at.unwrap_or_else(|| {
                panic!("{}", context(&format!("line {} is lost", i + 1)))
            });
            from = at + 1;
        }
    }

    if !turns {
        assert_new_lines_are_well_formed(text, &out, machine);
    }
    out
}

#[track_caller]
fn check(text: &str, edits: &[Edit]) -> String {
    check_on(text, edits, &machine())
}

// ---------------------------------------------------------------- empty plan

#[test]
fn an_empty_plan_returns_the_input() {
    for text in [
        "",
        "\n",
        "G1 X10 F600\n",
        "G1 X10 F600",
        "G1 X10 F600\r\nG0  x1.500 Y-0\r\n",
        "G1 X10 F600\r\nX20\nX30",
        "(tête, Ø6 — 切削)\nN10 G01 X010.000 F600 ; å\n",
        "\u{feff}G0 X1\n",
        "G20\nG91\nG1 X1 F10\nM2\nnot gcode at all (\n",
    ] {
        assert_eq!(emitted(text, &[]), text);
    }
}

#[test]
fn an_empty_plan_does_not_shorten_long_lines() {
    let text = "G0 X-100.000000 Y-100.000000 Z-100.000000 A-3600.000000 (long)\n";
    assert_eq!(emitted_on(text, &[], &limited(Some(8))), text);
}

#[test]
fn an_empty_plan_returns_every_test_data_file() {
    let directory = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data");
    let entries = std::fs::read_dir(directory).expect("tests/data");
    // The generated files are committed, the others need not be there.
    let mut committed = 0;
    let mut machine = machine();
    machine.dialect = Dialect {
        drop_turns: Some("G92.4 A0 S0".into()),
        max_line_length: Some(63), ..Dialect::default() };
    for entry in entries {
        let path = entry.unwrap().path();
        let gcode = path
            .extension()
            .map_or(false, |e| e == "nc" || e == "ngc" || e == "gcode");
        if gcode {
            let text = std::fs::read_to_string(&path).unwrap();
            assert!(
                emitted_on(&text, &[], &machine) == text,
                "{} changed",
                path.display()
            );
            let name = path.file_name().unwrap().to_string_lossy();
            committed += usize::from(name.starts_with("gen_"));
        }
    }
    assert!(committed > 0, "no committed data file was read");
}

// ---------------------------------------------------------------- exact text

/// One edit each: (name, input, edit, the whole output).
#[track_caller]
fn assert_exact_output(cases: &[(&str, &str, Edit, &str)]) {
    for (name, text, edit, expected) in cases {
        assert_eq!(emitted(text, std::slice::from_ref(edit)), *expected, "{name}");
    }
}

// ---------------------------------------------------------------- where the lines come from

/// The origins as "k0 n1 n1 k2": kept, new, and the input line.
fn origins_of(text: &str, edits: &[Edit]) -> (String, String) {
    let plan = Plan { edits: edits.to_vec(), ..Plan::default() };
    let emitted = emit_with_origins(&program(text), &plan, &machine()).unwrap();
    let origins: Vec<String> = emitted
        .origins
        .iter()
        .map(|origin| match origin {
            Origin::Kept(line) => format!("k{line}"),
            Origin::New(line) => format!("n{line}"),
        })
        .collect();
    (emitted.text, origins.join(" "))
}

#[test]
fn every_line_of_the_output_has_its_origin() {
    let slow = |m| edit((m, 0.0), (m, 1.0), Replacement::Slow { feed: Feed::Speed(100.0) });
    let cases: &[(&str, &str, Vec<Edit>, &str, &str)] = &[
        ("no change", "G1 X1 F600\n(a)\nX2\n", vec![], "G1 X1 F600\n(a)\nX2\n", "k0 k1 k2"),
        (
            "G0 in place",
            "F600\nG1 X10\nX20\n",
            vec![rapid((0, 0.0), (0, 1.0))],
            "F600\nG0 X10\nG1\nX20\n",
            "k0 n1 n1 k2",
        ),
        (
            "split into parts",
            "F600\nG1 X10\n",
            vec![rapid((0, 0.25), (0, 0.75))],
            "F600\nG1 X2.5\nG0 X7.5\nG1 X10\n",
            "k0 n1 n1 n1",
        ),
        (
            "slowed",
            "G1 X10 F600\nX20\n",
            vec![slow(0)],
            "G1 X10 F100\nF600\nX20\n",
            "n0 n0 k1",
        ),
        (
            "a relink of several lines, with a comment among them",
            "G0 Z5\nG1 Z0 F600\nX10\n(a)\nX20\nX30\nX40\n",
            vec![relink_at((2, 0.0), (4, 1.0), 10.0, 1.0)],
            "G0 Z5\nG1 Z0 F600\nG0 Z10\nG0 X30\nG0 Z1\nG1 Z0 F150\n(a)\nF600\nX40\n",
            "k0 k1 n2 n2 n2 n2 k3 n3 k6",
        ),
        (
            "CRLF, and a last line without an ending",
            "F600\r\nG1 X10\r\nX20",
            vec![rapid((0, 0.0), (0, 1.0))],
            "F600\r\nG0 X10\r\nG1\r\nX20",
            "k0 n1 n1 k2",
        ),
    ];
    for (name, text, edits, expected, origins) in cases {
        let (out, got) = origins_of(text, edits);
        assert_eq!(out, *expected, "{name}");
        assert_eq!(got, *origins, "{name}");
    }
}

#[test]
fn a_kept_line_with_turns_taken_off_is_still_kept() {
    let text = "G0 Z5\nG1 Z0 F600\nX10 A720\nX20 A730\n";
    let turned = Replacement::Relink { clear_z: 10.0, plunge_from_z: 1.0, plunge_feed: 150.0, turns: 2 };
    let (out, origins) = origins_of(text, &[edit((2, 0.0), (2, 1.0), turned)]);
    assert!(out.ends_with("X20 A10\n"), "{out}");
    assert!(origins.ends_with("k3"), "{origins}");
}

#[test]
fn a_rapid_in_the_middle_of_a_line() {
    let half = |m| rapid((m, 0.25), (m, 0.75));
    assert_exact_output(&[
        ("F on the line", "G1 X10 F600\n", half(0), "G1 X2.5 F600\nG0 X7.5\nG1 X10\n"),
        (
            "F is not written when it does not change",
            "F600\nG1 X10\n",
            half(0),
            "F600\nG1 X2.5\nG0 X7.5\nG1 X10\n",
        ),
        (
            // True X goes 10 to 20 and is called 0 to 10.
            "coordinates are written with the G92 shift",
            "G0 X10\nG92 X0\nG1 X10 F600\n",
            half(1),
            "G0 X10\nG92 X0\nG1 X2.5 F600\nG0 X7.5\nG1 X10\n",
        ),
    ]);
}

#[test]
fn new_coordinates_have_up_to_6_decimals_and_f_the_machine_ones() {
    let text = "G1 X10 F600\n";
    let third = relink_at((0, 1.0 / 3.0), (0, 2.0 / 3.0), 1.0, 1.0);
    let Replacement::Relink {
        clear_z,
        plunge_from_z,
        ..
    } = third.replacement
    else {
        unreachable!()
    };
    let edits = [Edit {
        replacement: Replacement::Relink {
            clear_z,
            plunge_from_z,
            plunge_feed: 100.0 / 3.0,
            turns: 0,
        },
        ..third
    }];
    assert_eq!(
        emitted(text, &edits),
        "G1 X3.333333 F600\nG0 Z1\nG0 X6.666667\nG1 Z0 F33.333\nG1 X10 F600\n"
    );
}

#[test]
fn a_relink_restores_the_feed_and_motion_that_later_lines_need() {
    assert_exact_output(&[
        (
            "the feed is restored",
            "G0 Z5\nG1 Z0 F100\nG1 X20 F600\nG1 X30\n",
            relink_at((2, 0.0), (2, 1.0), 10.0, 1.0),
            "G0 Z5\nG1 Z0 F100\nG0 Z10\nG0 X20\nG0 Z1\nG1 Z0 F150\nF600\nG1 X30\n",
        ),
        (
            // No plunge feed, so F600 of the deleted line must still be set.
            "a relink that ends at a G0 restores motion and feed",
            "G1 X10 F600\nG0 X20\nG1 Z-1\n",
            relink_at((0, 0.0), (1, 1.0), 10.0, 0.0),
            "G0 Z10\nG0 X20\nG0 Z0\nF600\nG1 Z-1\n",
        ),
        (
            // Some controllers would take it for the speed of G0. The G0 comes
            // after, because on those a line with only an F also means G1.
            "a restored feed is never on a G0 line",
            "G0 X5\nG1 X10 F600\nG0 X20\nX30\nG1 Z-1\n",
            relink_at((1, 0.0), (2, 1.0), 10.0, 0.0),
            "G0 X5\nG0 Z10\nG0 X20\nG0 Z0\nF600\nG0\nX30\nG1 Z-1\n",
        ),
    ]);
}

#[test]
fn steps_that_go_nowhere_are_left_out() {
    // Only Z is stated and X Y stay: no travel line.
    let text = "G1 Z-1 F100\nG1 Z-3\nG1 Z-2\n";
    let out = emitted(text, &[relink_at((1, 0.0), (2, 1.0), 5.0, 0.0)]);
    assert_eq!(out, "G1 Z-1 F100\nG0 Z5\nG0 Z0\nG1 Z-2 F150\nF100\n");
}

#[test]
fn a_stated_axis_is_written_although_it_ends_where_it_began() {
    let text = "G1 Z-1 F100\nG1 X20\nG1 X0\n";
    let out = emitted(text, &[relink_at((1, 0.0), (2, 1.0), 5.0, 0.0)]);
    assert_eq!(out, "G1 Z-1 F100\nG0 Z5\nG0 X0\nG0 Z0\nG1 Z-1 F150\nF100\n");
}

#[test]
fn a_retreat_from_clear_z_is_left_out() {
    let text = "G0 Z5\nG1 X20 F600\n";
    let out = emitted(text, &[relink_at((1, 0.0), (1, 1.0), 5.0, 5.0)]);
    let new_moves = program(&out).moves;
    // One travel; no up, no down, no plunge.
    assert_eq!(new_moves.len(), 2, "{out}");
    assert!(out.starts_with("G0 Z5\nG0 X20\n"), "{out}");
}

#[test]
fn kept_lines_follow_the_new_lines_and_the_restore_comes_last() {
    let text = "G1 X10 F600\n(mid)\nG1 X20 (lost)\n";
    let out = emitted(text, &[relink_at((0, 0.0), (1, 1.0), 5.0, 1.0)]);
    assert_eq!(out, "G0 Z5\nG0 X20\nG0 Z1\nG1 Z0 F150\n(mid)\nF600\n");
}

// ---------------------------------------------------------------- line endings

#[test]
fn new_lines_end_like_the_lines_they_replace() {
    let out = emitted("G1 X10 F600\r\n", &[rapid((0, 0.25), (0, 0.75))]);
    assert_eq!(out, "G1 X2.5 F600\r\nG0 X7.5\r\nG1 X10\r\n");
    let out = emitted("F600\nG1 X10\r\nM5\n", &[rapid((0, 0.25), (0, 0.75))]);
    assert_eq!(out, "F600\nG1 X2.5\r\nG0 X7.5\r\nG1 X10\r\nM5\n");
}

#[test]
fn every_line_of_a_crlf_file_stays_crlf() {
    let text = "G1 X10 F600\r\n(mid)\r\nG1 X20\r\nG1 X30\r\n";
    let out = check(text, &[relink(text, (0, 0.5), (1, 1.0))]);
    for line in out.split_inclusive('\n') {
        assert!(line.ends_with("\r\n"), "{line:?} in {out:?}");
    }
}

#[test]
fn a_missing_final_newline_stays_missing() {
    let text = "G1 X10 F600";
    let out = emitted(text, &[rapid((0, 0.25), (0, 0.75))]);
    assert_eq!(out, "G1 X2.5 F600\nG0 X7.5\nG1 X10");
    for edit in [rapid((0, 0.0), (0, 1.0)), relink(text, (0, 0.0), (0, 1.0))] {
        let out = check(text, &[edit]);
        assert!(!out.ends_with('\n'), "{out:?}");
    }
}

/// Without its line ending an empty line would be gone, so then the output
/// keeps the one newline more.
#[test]
fn a_blank_line_before_a_deleted_last_line_stays() {
    for end in ["\n", "\r\n"] {
        let text = ["F600", "G0 Z20", "G1 X10", "", "G0 Z20"].join(end);
        // The relink ends where the program does, so nothing is left to write
        // for the last line.
        let out = emitted(&text, &[relink(&text, (1, 0.0), (2, 1.0))]);
        assert!(out.ends_with(&[end, end].concat()), "{out:?}");
    }
}

#[test]
fn non_ascii_comments_survive_and_new_lines_are_ascii() {
    let text = "(début)\nG1 X10 F600\n(tête Ø6)\nG1 X20 (ß, lost)\n(fin — 切)\n";
    let out = check(text, &[relink(text, (0, 0.0), (1, 1.0))]);
    for comment in ["(début)\n", "(tête Ø6)\n", "(fin — 切)\n"] {
        assert!(out.contains(comment), "{out}");
    }
    assert!(!out.contains('ß'), "{out}");
}

// ---------------------------------------------------------------- the lines after an edit

/// Relinks the given moves and checks the result.
#[track_caller]
fn check_relink(text: &str, first: u32, last: u32) -> String {
    check(text, &[relink(text, (first, 0.0), (last, 1.0))])
}

#[test]
fn bare_axis_words_after_a_relink_keep_their_motion_and_feed() {
    check_relink("G1 X10 F600\nX20\nX30\nY5\n", 1, 1);
    check_relink("G0 X10\nX20\nG1 X30 F300\nX40\n", 2, 2);
}

#[test]
fn a_bare_arc_after_a_relinked_arc_is_still_an_arc() {
    check_relink("G2 X10 I5 F600\nX20 I5\n", 0, 0);
    check_relink("G3 X10 I5 F600\nX20 I5\n", 0, 0);
}

#[test]
fn a_bare_move_after_a_g0_that_ended_a_run_is_still_a_g0() {
    check_relink("G1 X10 F600\nG0 X20\nX30\n", 0, 1);
}

#[test]
fn a_feed_set_on_a_deleted_mode_line_or_move_still_applies() {
    check_relink("G1 X10 F600\nG1 F900\nX20\nX30\n", 0, 1);
    check_relink("G1 X10 F600\nX20 F250\nX30\n", 0, 1);
}

#[test]
fn a_distance_mode_set_on_a_deleted_line_still_applies() {
    check_relink("G1 X10 F600\nG91 X5\nX5\nX5\n", 0, 1);
    check_relink("G91\nG1 X10 F600\nG90 X25\nX30\n", 0, 1);
}

#[test]
fn a_plane_set_on_a_deleted_line_still_applies() {
    // The last line is an arc in the plane the deleted line chose.
    check_relink("G1 X10 F600\nG18 X20\nG2 X30 I5\n", 0, 1);
    check_relink("G1 X10 F600\nG19 X20\nG2 Y10 J5\n", 0, 1);
    check_relink("G18\nG1 X10 F600\nG17 X20\nG2 X30 I5\n", 0, 1);
}

#[test]
fn modes_set_on_a_split_line_apply_to_every_piece() {
    let text = "G1 X10 F600\nG91 G1 X1 F10\nX1\n";
    for (from, to) in [(0.0, 0.5), (0.5, 1.0), (0.25, 0.75)] {
        check(text, &[rapid((1, from), (1, to))]);
        check(text, &[relink(text, (1, from), (1, to))]);
    }
}

#[test]
fn mode_only_lines_inside_an_edit_stay_and_the_state_is_right_after_them() {
    for line in [
        "F100", "G1 F100", "G91", "G18", "G19", "G91 F5", "N7 F80",
    ] {
        // The second move repeats every mode the line may have changed.
        let text = format!("G1 X10 F600\n{line}\nG90 G21 G17 G1 X20 F500\nX30\n");
        let out = check_relink(&text, 0, 1);
        assert!(out.contains(&format!("{line}\n")), "{out}");
    }
}

#[test]
fn comments_inside_an_edit_stay_in_order() {
    let text = "G1 X10 F600\n(one)\nG1 X20\n; two\n\nG1 X30\n(three)\nX40\n";
    let out = check_relink(text, 0, 2);
    let at = |s: &str| out.find(s).unwrap_or_else(|| panic!("no {s:?} in {out}"));
    assert!(at("(one)") < at("; two") && at("; two") < at("(three)"));
}

#[test]
fn barrier_lines_around_an_edit_keep_their_place() {
    let text = "T1 M6\nM3 S9000\nG1 X10 F600\nM8\nG1 X20\n(c)\nG1 X30\nM9\nG1 X40\nM5\nG4 P1\nM30\n";
    let out = check(
        text,
        &[relink(text, (1, 0.0), (2, 1.0)), rapid((3, 0.0), (3, 0.5))],
    );
    let kept = ["T1 M6", "M3 S9000", "M8", "M9", "M5", "G4 P1", "M30"];
    let places: Vec<usize> = kept
        .iter()
        .map(|line| out.find(&format!("{line}\n")).expect(line))
        .collect();
    assert!(places.windows(2).all(|w| w[0] < w[1]), "{out}");
}

#[test]
fn everything_after_the_end_of_the_program_is_kept() {
    let text = "G1 X10 F600\nM30\nG1 X99\ngarbage\n";
    let out = check_relink(text, 0, 0);
    assert!(out.ends_with("M30\nG1 X99\ngarbage\n"), "{out}");
}

#[test]
fn a_line_after_drop_turns_keeps_its_place() {
    let mut machine = machine();
    machine.dialect.drop_turns = Some("G92.4 A0 S0".into());
    let text = "G1 A725 F600\nG1 X5\nG92.4 A0 S0\nG1 X10 A10\nG1 X20 A20\n";
    check_on(
        text,
        &[rapid((1, 0.0), (1, 1.0)), rapid((2, 0.5), (2, 1.0))],
        &machine,
    );
}

#[test]
fn a_kept_line_sets_the_modes_that_the_parser_read_from_it() {
    // The parser is in G1 after it, so X5 stays as it is.
    let out = emitted("G1 X30 F600\nG1 X0\nG1 G80\nX5 M5\n", &[rapid((0, 0.0), (0, 1.0))]);
    assert_eq!(out, "G0 X30\nF600\nG1 X0\nG1 G80\nX5 M5\n");
}

#[test]
fn an_f_that_kept_lines_rely_on_is_not_rounded_to_the_decimals_of_the_machine() {
    let machine = Machine { decimals: 0, ..machine() };
    let edits = [rapid((0, 0.0), (0, 1.0))];
    let out = check_on("G1 X30 F7.5\nG1 X0\n", &edits, &machine);
    assert!(out.contains("F7.5\n"), "{out}");
    let out = check_on("G1 X30 F0.0004\nG1 X0\n", &edits, &machine);
    assert!(out.contains("F0.0004\n"), "{out}");
}

#[test]
fn the_f_of_a_kept_g0_line_is_not_taken_for_the_feed_of_g1() {
    let mut machine = machine();
    machine.dialect.firmware = Firmware::Smoothieware;
    // X30 is a G0 line, and its F is the plunge feed. The plunge must still say it.
    let text = format!("G1 X10 F600\nG0 X20\nX30 F{PLUNGE_FEED}\nG1 X40\n");
    let out = check_on(&text, &[relink(&text, (3, 0.0), (3, 1.0))], &machine);
    assert!(out.contains(&format!("G1 Z0 F{PLUNGE_FEED}\n")), "{out}");
}

#[test]
fn a_plan_for_a_program_with_an_inch_line_is_an_error_that_names_the_first() {
    let program = program("G1 X10 F600\nG1 X20\nG20\nG1 X1\nG21\n");
    let plan = Plan { edits: vec![rapid((0, 0.0), (0, 1.0))], ..Plan::default() };
    let error = emit(&program, &plan, &machine()).expect_err("an inch line");
    assert_eq!(error.line, Some(2), "{error}");
}

// ---------------------------------------------------------------- G91 and G92

const MODES: [&str; 4] = ["", "G91\n", "G92 X1 Y2 Z3\n", "G92 X1 Y2 Z3\nG91\n"];

#[test]
fn rapid_and_relink_in_every_combination_of_g91_and_g92() {
    for modes in MODES {
        let text =
            format!("G0 X1 Y1 Z1\n{modes}G1 X2 F20\nG1 X3 Y2\nG1 Z2\nG1 X4 Y3\nX5\nM5\n");
        // Split at both ends, in the middle, and whole.
        check(&text, &[relink(&text, (1, 0.5), (3, 1.0))]);
        check(&text, &[relink(&text, (1, 0.0), (4, 0.25))]);
        check(&text, &[rapid((2, 0.25), (2, 0.75))]);
        check(&text, &[rapid((1, 0.0), (1, 0.5)), rapid((4, 0.5), (4, 1.0))]);
        check(&text, &[relink(&text, (1, 0.0), (5, 1.0))]);
    }
}

#[test]
fn new_lines_in_a_g91_section_are_wrapped_in_g90_and_g91() {
    let text = "G91\nG1 X10 F600\nG1 X10\nG1 X10\n";
    let out = check(text, &[relink(text, (1, 0.0), (1, 1.0))]);
    let new = &out[out.find("G1 X10 F600\n").unwrap()..];
    let g90 = new.find("G90").expect("no G90");
    let g91 = new.find("G91").expect("no G91");
    assert!(g90 < g91, "{out}");
    let inside = program(&out);
    // Every move of the replacement is absolute.
    for m in inside.moves.iter().skip(1).take(inside.moves.len() - 2) {
        assert!(inside.lines[m.line as usize].state_after.absolute, "{out}");
    }
}

#[test]
fn a_rapid_in_a_g91_section_leaves_the_following_moves_in_place() {
    // Ten thirds do not round evenly.
    let text = format!("G91\nF600\n{}", "G1 X3.3333\n".repeat(10));
    let edits: Vec<Edit> = (0..10)
        .step_by(2)
        .map(|m| rapid((m, 1.0 / 3.0), (m, 2.0 / 3.0)))
        .collect();
    let out = check(&text, &edits);
    // The kept increments that follow each edit add to an exact position.
    let end = program(&out).moves.last().unwrap().end[0];
    assert!((end - 33.333).abs() < 1e-6, "{end}:\n{out}");
}

#[test]
fn a_cancelled_shift_does_not_reach_new_lines() {
    let text = "G0 X10\nG92 X0\nG1 X5 F600\nG92.1\nG1 X30\n";
    check(text, &[rapid((1, 0.5), (1, 1.0)), rapid((2, 0.5), (2, 1.0))]);
}

// ---------------------------------------------------------------- arcs

/// A half circle of radius 5, a full circle and a helix in every plane, by
/// I J K and by R.
const ARCS: &[&str] = &[
    "G2 X10 I5",
    "G3 X10 I5",
    "G2 X10 R5",
    "G3 X10 R5",
    "G2 X5 Y5 R-5",
    "G3 X5 Y5 I0 J5",
    "G2 I5",
    "G3 J-5",
    "G2 X10 Z4 I5",
    "G3 Z-4 I5",
    "G18 G2 X10 I5",
    "G18 G3 X10 K0 I5",
    "G18 G2 X10 R5",
    "G18 G3 Z10 K5",
    "G18 G2 K5",
    "G18 G3 Z10 Y3 K5",
    "G19 G2 Y10 J5",
    "G19 G3 Y10 R5",
    "G19 G2 Z10 K5",
    "G19 G3 J5",
    "G19 G2 Y10 X3 J5",
];

#[test]
fn split_arcs_keep_their_center_direction_and_ends() {
    for arc in ARCS {
        let text = format!("{arc} F20\nG1 X1 Y1 Z1\n");
        for (from, to) in [(0.0, 0.5), (0.5, 1.0), (0.25, 0.75), (0.1, 0.9), (0.0, 1.0)] {
            check(&text, &[relink(&text, (0, from), (0, to))]);
        }
    }
}

#[test]
fn split_arcs_in_g91_and_after_g92() {
    for arc in ARCS {
        let text = format!("G0 X3 Y4 Z5\nG92 X0 Y0 Z0\nG91\n{arc} F600\nG1 X1\n");
        check(&text, &[relink(&text, (1, 0.3), (1, 0.6))]);
    }
}

#[test]
fn split_arcs_are_written_with_offsets_not_r() {
    for arc in ["G2 X10 R5", "G18 G3 X10 R5", "G19 G2 Y10 R5"] {
        let text = format!("{arc} F600\n");
        let out = check(&text, &[relink(&text, (0, 0.25), (0, 0.75))]);
        assert!(!out.contains('R'), "{out}");
    }
}

#[test]
fn an_arc_piece_too_short_to_write_does_not_become_a_full_circle() {
    // After rounding, such a piece ends where it starts, which an I J K arc
    // reads as a whole turn.
    let text = "G2 I5 F600\n";
    for edit in [
        relink(text, (0, 1e-7), (0, 1.0)),
        relink(text, (0, 0.0), (0, 1.0 - 1e-7)),
        relink(text, (0, 0.5), (0, 0.5 + 1e-7)),
    ] {
        let out = emitted(text, &[edit.clone()]);
        let swept: f64 = program(&out)
            .moves
            .iter()
            .map(|m| match m.motion {
                Motion::Arc { sweep, .. } => sweep.abs(),
                _ => 0.0,
            })
            .sum();
        // What is left of the circle is what the edit does not cover.
        let kept = 360.0 * (edit.from.t + 1.0 - edit.to.t);
        assert!((swept - kept).abs() < 1.0, "{swept} degrees:\n{out}");
    }
}

#[test]
fn an_arc_piece_that_is_almost_a_full_circle_stays_an_arc() {
    // Its ends also round to one point, but G1 would drop the circle.
    let text = "G2 I5 F600\n";
    check(text, &[relink(text, (0, 0.0), (0, 1e-7))]);
    check(text, &[relink(text, (0, 1.0 - 1e-7), (0, 1.0))]);
}

#[test]
fn a_tiny_piece_of_a_steep_helix_is_a_g1_not_a_full_circle() {
    // Radius 0.01: after 0.001 of the turn the plane position still rounds to
    // the start, but Z is 0.1 down.
    let text = "G2 I0.01 Z-100 F600\n";
    let out = check(text, &[relink(text, (0, 0.001), (0, 0.5))]);
    let first = &program(&out).moves[0];
    assert_eq!(first.motion, Motion::Linear, "{out}");
    assert!(near(first.end[2], -0.1), "{out}");
}

// ---------------------------------------------------------------- rotary

#[test]
fn rotary_words_are_split_like_the_others() {
    let text = "G0 X0 A10\nG1 X2 A370 F20\nG1 A720\nG1 X4 A-90\nG1 X5\n";
    for (from, to) in [(0.0, 0.5), (0.5, 1.0), (0.25, 0.75), (0.0, 1.0)] {
        for m in 1..3 {
            check(text, &[rapid((m, from), (m, to))]);
            check(text, &[relink(text, (m, from), (m, to))]);
        }
    }
    check(text, &[relink(text, (1, 0.5), (3, 0.5))]);
}

#[test]
fn two_edits_that_touch_are_both_written() {
    let text = "G1 X10 F600\n";
    check(
        text,
        &[rapid((0, 0.0), (0, 0.5)), relink(text, (0, 0.5), (0, 1.0))],
    );
}

// ---------------------------------------------------------------- numbers and line length

#[test]
fn zero_is_never_negative_and_numbers_have_no_trailing_zeros() {
    // The split point is a hair below zero.
    let text = "G0 X-10 Y-10\nG1 X10 Y10 F600.50\n";
    let out = check(text, &[rapid((1, 0.0), (1, 0.499999999))]);
    assert!(!out.contains("-0 ") && !out.contains("-0\n"), "{out}");
    let text = "G1 X0.5 Y100 Z10.05 F600.000\n";
    check(text, &[rapid((0, 0.0), (0, 1.0))]);
    check(text, &[relink(text, (0, 0.0), (0, 1.0))]);
}

const LONG: &str = "\
    G0 X-1234.567 Y-1234.567 Z-1234.567 A-3600.125\n\
    G1 X-2345.678 Y-2345.678 Z-2345.678 A-7200.125 F10\n\
    G1 X1\n";

#[test]
fn four_axes_fit_in_42_characters() {
    // With spaces the G0 is too long; without them it fits. A G1 piece fits
    // only if its F goes on a line of its own. `check_on` measures new lines.
    let machine = limited(Some(42));
    check_on(LONG, &[rapid((1, 0.0), (1, 1.0))], &machine);
    check_on(LONG, &[rapid((1, 0.5), (1, 1.0))], &machine);
    check_on(LONG, &[rapid((1, 0.0), (1, 0.5))], &machine);
    check_on(LONG, &[relink_at((1, 0.0), (1, 1.0), 10.0, 10.0)], &machine);
}

#[test]
fn a_line_that_is_too_long_with_6_decimals_gets_fewer() {
    let text = "G0 X-110 Y-100 Z-10 A-90\nG2 X-90 Z-11 A-80 I10 F600\n";
    // The kept middle starts and ends at split points: X Y Z A I J are long.
    let edits = [
        relink(text, (1, 0.0), (1, 1.0 / 7.0)),
        relink(text, (1, 5.0 / 7.0), (1, 1.0)),
    ];
    let out = check_on(text, &edits, &z1());
    let piece = out.lines().find(|l| l.starts_with("G2")).unwrap();
    assert!(piece.contains('I') && piece.contains('A'), "{out}");
}

#[test]
fn without_a_limit_long_lines_are_fine() {
    check_on(LONG, &[rapid((1, 0.5), (1, 1.0))], &limited(None));
}

/// A relink onto a point with many decimals, on a machine whose lines are too
/// short for them. Every move kept after it must still run as in the input.
#[track_caller]
fn assert_kept_arc_stays(before: &str, kept: &str, turns: i32) {
    let text = format!("F600\nG0 Z20\n{before}\n{kept}\n");
    let machine = limited(Some(18));
    let input = program_on(&text, &machine);
    let mut edit = relink(&text, (1, 0.0), (1, 1.0));
    if let Replacement::Relink { turns: skipped, .. } = &mut edit.replacement {
        *skipped = turns;
    }
    let out = emitted_on(&text, &[edit], &machine);
    let got = program_on(&out, &machine);
    let count = input.moves.len() - 2;
    let pairs = input.moves[2..].iter().zip(&got.moves[got.moves.len() - count..]);
    for (want, got) in pairs {
        let turned = |mut axes: Axes| {
            axes[3] -= 360.0 * f64::from(turns);
            axes
        };
        for (want, got) in [(want.start, got.start), (want.end, got.end)] {
            let off = (0..4).any(|k| (turned(want)[k] - got[k]).abs() > 1e-6);
            assert!(!off, "{got:?} for {:?} in {out}", turned(want));
        }
        match (want.motion, got.motion) {
            (
                Motion::Arc { plane, center, sweep },
                Motion::Arc { plane: p, center: c, sweep: s },
            ) => {
                assert!(plane == p && (sweep - s).abs() < 0.01, "sweep {s} in {out}");
                assert!((0..3).all(|k| (center[k] - c[k]).abs() < 1e-4), "{c:?} in {out}");
            }
            (want, got) => assert_eq!(want, got, "in {out}"),
        }
    }
}

#[test]
fn a_full_circle_after_shortened_lines_stays_a_full_circle() {
    let point = "X11.23456 Y12.34567 Z3.45678";
    let planes = [
        ("G17", "X11.23456 Y12.34567", "I-4"),
        ("G18", "X11.23456 Z3.45678", "I-4"),
        ("G19", "Y12.34567 Z3.45678", "J-4"),
    ];
    for (plane, end, offset) in planes {
        for code in ["G2", "G3"] {
            let before = format!("G1 {point}\n{plane}");
            assert_kept_arc_stays(&before, &format!("{code} {end} {offset}"), 0);
        }
    }
}

#[test]
fn a_full_circle_after_shortened_lines_stays_also_after_skipped_turns_and_in_g91() {
    let turned = "G1 X11.23456 Y12.34567 A360";
    assert_kept_arc_stays(turned, "G2 X11.23456 Y12.34567 I-4 A360", 1);
    let relative = "G91\nG1 X11.23456 Y12.34567";
    assert_kept_arc_stays(relative, "G2 X0 Y0 I-4\nG1 X1.5", 0);
}

#[test]
fn what_shortened_lines_lost_is_made_up_in_g90_also_after_a_kept_g91_line() {
    let text = "F600\nG0 Z20\nG91\nG1 X5\nG91\nG1 X6.23456 Y12.34567\nG1 X1\n";
    let machine = limited(Some(18));
    let out = emitted_on(text, &[relink_at((1, 0.0), (2, 1.0), 20.0, 20.0)], &machine);
    let (want, got) = (program_on(text, &machine), program_on(&out, &machine));
    let [want, got] = [want, got].map(|p| p.moves.last().map(|m| m.end));
    assert!(near_axes(&want.unwrap(), &got.unwrap()), "{out}");
    let last = program_on(&out, &machine).moves.pop().unwrap();
    assert!((last.start[0] - 11.23456).abs() < 1e-6, "{out}");
}

#[test]
fn an_r_arc_after_shortened_lines_keeps_its_center() {
    assert_kept_arc_stays("G1 X11.23456 Y12.34567", "G2 X19.2345 Y12.34567 R4", 0);
}

#[test]
fn a_line_that_cannot_be_made_short_enough_is_an_error() {
    assert_refused_on(LONG, vec![rapid((1, 0.0), (1, 1.0))], &limited(Some(12)));
}

#[test]
fn short_new_lines_pass_a_small_limit() {
    check_on(
        "G1 X10 F600\nG1 X20\n",
        &[rapid((0, 0.25), (0, 0.75))],
        &limited(Some(12)),
    );
}

// ---------------------------------------------------------------- stated axes

/// Where a machine might really be when the program starts.
const ELSEWHERE: Axes = [37.0, -41.0, 23.0, 77.0];

/// The output must bring a machine that is not where the user said to the same
/// places as the original, on every axis the original has stated by then. Only
/// for G90 programs without G92 or arcs.
#[track_caller]
fn check_from_elsewhere(text: &str, edits: &[Edit]) {
    let out = check(text, edits);
    let machine = machine();
    let parsed = |text: &str| parse(text, ELSEWHERE, &machine.dialect).unwrap();
    let (before, after) = (parsed(text), parsed(&out));
    let replaced = touched(&before, edits);
    // The axes stated up to and including each line.
    let stated: Vec<[bool; 4]> = before
        .lines
        .iter()
        .scan([false; 4], |stated, line| {
            if let LineContent::Move { id, .. } = line.content {
                let flags = before.moves[id as usize].stated;
                (0..4).for_each(|axis| stated[axis] |= flags[axis]);
            }
            Some(*stated)
        })
        .collect();
    let wrong = |line: usize, got: &ControllerState| {
        (0..4).filter(|&axis| stated[line][axis]).find_map(|axis| {
            let want = before.lines[line].state_after.position[axis].unwrap();
            let got = got.position[axis].unwrap();
            let message = format!("axis {axis} after line {}: {want} became {got}", line + 1);
            (!near(want, got)).then_some(message)
        })
    };
    // Each stretch of lines outside every edit, found again in the output.
    let mut at = 0;
    let mut i = 0;
    while i < before.lines.len() {
        if replaced[i] {
            i += 1;
            continue;
        }
        let end = (i..before.lines.len())
            .find(|&j| replaced[j])
            .unwrap_or(before.lines.len());
        let block = &before.lines[i..end];
        let places = || {
            (at..after.lines.len()).filter(|&at| {
                let out = after.lines[at..].iter().map(|l| &l.text);
                out.len() >= block.len() && block.iter().map(|l| &l.text).zip(out).all(|(a, b)| a == b)
            })
        };
        let differs = |at: usize| {
            (i..end).find_map(|line| wrong(line, &after.lines[at + line - i].state_after))
        };
        // A new line may read like a kept one: prefer where the positions agree.
        let found = places()
            .find(|&at| differs(at).is_none())
            .or_else(|| places().next())
            .unwrap_or_else(|| panic!("lines {}..{end} are gone:\n{out}", i + 1));
        if let Some(difference) = differs(found) {
            panic!("{difference}\n{out}");
        }
        at = found + block.len();
        i = end;
    }
    if let (Some(line), Some(got)) = (before.lines.len().checked_sub(1), after.lines.last()) {
        if let Some(difference) = wrong(line, &got.state_after) {
            panic!("at the end, {difference}\n{out}");
        }
    }
}

#[test]
fn a_replaced_line_may_be_the_only_one_that_brings_the_machine_there() {
    // Y0 and A0 change nothing from the assumed start.
    let text = "G1 X10 Y0 Z0 A0 F600\nG1 X20 Y0\nM5\nG1 X30\n";
    check_from_elsewhere(text, &[relink(text, (0, 0.0), (1, 1.0))]);
    check_from_elsewhere(text, &[relink(text, (0, 0.0), (0, 1.0))]);
    check_from_elsewhere(text, &[relink(text, (0, 0.5), (1, 0.5))]);
    check_from_elsewhere(text, &[rapid((0, 0.0), (0, 1.0))]);
    check_from_elsewhere(text, &[rapid((0, 0.0), (0, 0.5))]);
    check_from_elsewhere(text, &[rapid((0, 0.5), (0, 1.0))]);
}

#[test]
fn the_first_new_line_of_a_split_line_carries_the_stated_axes() {
    let text = "G0 X0 Y0\nG1 X10 Y0 F600\n";
    for ((from, to), lines) in [
        ((0.25, 0.75), "G1 X2.5 Y0 F600\nG0 X7.5\nG1 X10\n"),
        ((0.0, 0.5), "G0 X5 Y0\nG1 X10 F600\n"),
        ((0.5, 1.0), "G1 X5 Y0 F600\nG0 X10\nG1\n"),
    ] {
        let out = emitted(text, &[rapid((1, from), (1, to))]);
        assert_eq!(out, format!("G0 X0 Y0\n{lines}"));
    }
}

#[test]
fn stated_rotary_axes_go_on_the_travel_line() {
    let text = "G0 A30\nG1 X10 A30 F600\n";
    let out = emitted(text, &[relink_at((1, 0.0), (1, 1.0), 10.0, 1.0)]);
    assert!(out.contains("\nG0 X10 A30\n"), "{out}");
}

#[test]
fn a_stated_axis_is_written_even_where_nothing_moves_it() {
    assert_exact_output(&[
        (
            "a stated Z at clear_z is still written",
            "G0 X5 Y7 Z10\nG1 X25 Y7 Z10 F600\n",
            relink_at((1, 0.0), (1, 1.0), 10.0, 10.0),
            "G0 X5 Y7 Z10\nG0 Z10\nG0 X25 Y7\nG1 F600\n",
        ),
        (
            "a rapid writes the stated axes too",
            "G0 X0 Y0\nG1 X10 Y0 F600\n",
            rapid((1, 0.0), (1, 1.0)),
            "G0 X0 Y0\nG0 X10 Y0\nG1 F600\n",
        ),
        (
            "stated axes are written with the G92 shift",
            "G0 Y5\nG92 Y1\nG1 X10 Y1 F600\n",
            rapid((1, 0.0), (1, 1.0)),
            "G0 Y5\nG92 Y1\nG0 X10 Y1\nG1 F600\n",
        ),
    ]);
}

#[test]
fn axis_words_in_g91_state_nothing() {
    let text = "G91\nG1 X10 Y0 F600\nG1 X10 Y0\nG90\n";
    for edit in [rapid((0, 0.0), (0, 1.0)), relink(text, (0, 0.0), (1, 1.0))] {
        let out = check(text, &[edit]);
        assert!(!out.replace("X10 Y0 F600\n", "").contains("G0 Y"), "{out}");
        let travel = out.lines().filter(|l| l.starts_with("G0 X"));
        travel.for_each(|l| assert!(!l.contains('Y'), "{out}"));
    }
}

// ---------------------------------------------------------------- no bare G2 or G3

/// Relinks the first move, an arc.
fn after_an_arc(rest: &str) -> String {
    let text = format!("G2 X10 I5 F600\n{rest}");
    check(&text, &[relink_at((0, 0.0), (0, 1.0), 10.0, 1.0)])
}

const ARC_RELINKED: &str = "G0 Z10\nG0 X10\nG0 Z1\nG1 Z0 F150\nF600\n";

fn after_the_relink(rest: &str) -> String {
    let out = after_an_arc(rest);
    let tail = out.strip_prefix(ARC_RELINKED);
    tail.unwrap_or_else(|| panic!("{out}")).to_string()
}

#[test]
fn the_next_line_that_relies_on_the_arc_mode_gets_the_code() {
    assert_eq!(after_the_relink("X20 I5\nX30 I5\n"), "G2 X20 I5\nX30 I5\n");
    assert_eq!(after_the_relink("I5\n"), "G2 I5\n");
    let text = "G3 X10 I5 F600\nX20 I5\n";
    let out = check(text, &[relink_at((0, 0.0), (0, 1.0), 10.0, 1.0)]);
    assert!(out.ends_with("\nF600\nG3 X20 I5\n"), "{out}");
}

#[test]
fn the_code_goes_after_a_line_number() {
    assert_eq!(after_the_relink("N7 X20 I5 (c)\n"), "N7 G2 X20 I5 (c)\n");
}

#[test]
fn the_rest_of_the_line_and_its_ending_are_unchanged() {
    assert_eq!(
        after_the_relink("x20.000  i5 ; é\r\n"),
        "G2 x20.000  i5 ; é\r\n"
    );
}

#[test]
fn a_next_line_with_its_own_motion_is_left_alone() {
    for line in [
        "G1 X30\n",
        "G01 X030.0  (c)\n",
        "N5 G3 X20 I5\n",
        "G0 X0\n",
        "G2 X20 I5\n",
    ] {
        let rest = format!("{line}X40 I10\n");
        assert_eq!(after_the_relink(&rest), rest, "{line}");
    }
}

#[test]
fn without_a_later_move_no_arc_code_is_written() {
    for rest in ["", "M5\n", "(end)\nM30\nX20 I5\n"] {
        assert_eq!(after_the_relink(rest), rest);
    }
}

#[test]
fn passive_mode_and_barrier_lines_before_it_are_unchanged() {
    assert_eq!(
        after_the_relink("(c)\n\nF500\nM8\nG17\nX20 I5\n"),
        "(c)\n\nF500\nM8\nG17\nG2 X20 I5\n"
    );
}

#[test]
fn a_mode_line_that_changes_the_motion_needs_no_code() {
    assert_eq!(after_the_relink("G1\nX30\n"), "G1\nX30\n");
    assert_eq!(after_the_relink("G3\nX20 I5\n"), "G3\nX20 I5\n");
}

#[test]
fn a_move_line_with_another_command_gets_the_code_too() {
    assert_eq!(after_the_relink("X20 I5 M8\n"), "G2 X20 I5 M8\n");
}

#[test]
fn an_inserted_code_respects_the_line_length() {
    let text = "G2 X10 I5 F600\nX20.000 I5.000\n";
    let edits = [relink_at((0, 0.0), (0, 1.0), 10.0, 1.0)];
    // 14 characters, 17 with "G2 ", 16 with "G2".
    let out = check_on(text, &edits, &limited(Some(17)));
    assert!(out.ends_with("\nG2 X20.000 I5.000\n"), "{out}");
    let out = check_on(text, &edits, &limited(Some(16)));
    assert!(out.ends_with("\nG2X20.000 I5.000\n"), "{out}");
    assert_refused_on(text, edits.to_vec(), &limited(Some(15)));
}

// ---------------------------------------------------------------- speed of split pieces

fn turn_length() -> Machine {
    let feed_rule = FeedRule::TurnLength { extra: 30.0, min_radius: 1.0, rotary_only_max: 360.0 };
    Machine {
        rotary: RotaryAxis { feed_rule, ..table() },
        ..machine()
    }
}

/// Each kept piece of the split move takes its part of the move's time.
#[track_caller]
fn assert_pieces_keep_their_time(text: &str, edit: Edit) {
    let machine = turn_length();
    let out = check_on(text, &[edit.clone()], &machine);
    let before = program_on(text, &machine);
    let after = program_on(&out, &machine);
    let whole = &before.moves[edit.from.move_id as usize];
    let minutes = |m: &Move| machine.duration(&m.start, &m.end, m.path_mm(), m.feed);
    for (a, b) in [(0.0, edit.from.t), (edit.to.t, 1.0)] {
        if b <= a {
            continue;
        }
        let (start, end) = (whole.at(a), whole.at(b));
        let piece = after
            .moves
            .iter()
            .find(|m| near_axes(&m.start, &start) && near_axes(&m.end, &end))
            .unwrap_or_else(|| panic!("no piece {a}..{b}:\n{out}"));
        let want = minutes(whole) * (b - a);
        let got = minutes(piece);
        assert!(
            (got / want - 1.0).abs() < 0.0102,
            "piece {a}..{b} takes {got}, not {want}:\n{out}"
        );
    }
}

/// Radius 10 to 30, and back, over two turns.
const WIDENING: &str = "G0 Z10\nG1 X10 Z30 A720 F600\nG1 X20\n";
const NARROWING: &str = "G0 Z30\nG1 X10 Z10 A720 F600\nG1 X20\n";

#[test]
fn split_pieces_keep_their_speed_while_the_radius_changes() {
    for text in [WIDENING, NARROWING] {
        for (from, to) in [(0.5, 1.0), (0.0, 0.5), (0.25, 0.75)] {
            assert_pieces_keep_their_time(text, relink(text, (1, from), (1, to)));
            assert_pieces_keep_their_time(text, rapid((1, from), (1, to)));
        }
    }
}

#[test]
fn the_scaled_f_is_written_and_the_old_one_restored() {
    // The head ends at radius 20: P = 155.664 for one turn. The whole move has
    // two turns of P = 218.496. F = 600 * (155.6637 / 436.9911) / 0.5 = 427.4605.
    let out = check_on(WIDENING, &[rapid((1, 0.5), (1, 1.0))], &turn_length());
    assert!(out.contains(" F427.461\n"), "{out}");
    assert!(out.contains("F600\nG1 X20\n"), "{out}");
}

#[test]
fn a_speed_within_1_percent_is_left_alone() {
    let text = "G0 Z10\nG1 X10 Z10.1 A720 F600\n";
    let out = check_on(text, &[rapid((1, 0.5), (1, 1.0))], &turn_length());
    assert_eq!(out.matches('F').count(), 1, "{out}");
}

// ---------------------------------------------------------------- slowing down

fn slow(from: (u32, f64), to: (u32, f64), speed: f64) -> Edit {
    edit(from, to, Replacement::Slow { feed: Feed::Speed(speed) })
}

#[test]
fn a_slowed_part_keeps_the_path_and_the_feed_comes_back_after_it() {
    let cases = [
        (
            "the middle of a line",
            "G1 X10 F600\n",
            slow((0, 0.4), (0, 0.6), 300.0),
            "G1 X4 F600\nG1 X6 F300\nG1 X10 F600\n",
        ),
        (
            "the start, and later lines",
            "G1 X10 F600\nG1 X20\n",
            slow((0, 0.0), (0, 0.5), 300.0),
            "G1 X5 F300\nG1 X10 F600\nG1 X20\n",
        ),
        (
            "a whole move, then F for the next",
            "G1 X10 F600\nG1 X20\n",
            slow((0, 0.0), (0, 1.0), 300.0),
            "G1 X10 F300\nF600\nG1 X20\n",
        ),
    ];
    assert_exact_output(&cases);
}

#[test]
fn slow_edits_of_lines_arcs_turns_g91_and_g92_mean_the_same_path() {
    let texts = [
        "G1 X10 F600\nG1 X20 Y5\nX30\n",
        "G91\nG1 X10 F600\nX10 Y5\nX10\nG90\nX0\n",
        "G0 X0 Y0\nG92 X5 Y1\nG1 X10 F600\nX20 Y5\nX30\n",
        "F600\nG3 X10 I5\nX20 I5\nG1 X30\n",
        "G91\nF600\nG2 X10 I5\nX10 I5\nG1 X10\n",
        "G0 Z10\nG1 X10 A360 F600\nX20 A720\nX30\n",
        "G0 Z10\nG1 X10 Z20 A360 F600\nX20 Z10\nX30\n",
    ];
    for text in texts {
        let program = program(text);
        let first = program.moves.iter().position(|m| m.motion != Motion::Rapid).unwrap() as u32;
        for (a, b) in [(0.0, 1.0), (0.0, 0.5), (0.25, 0.75), (0.5, 1.0)] {
            // One part, two parts of one move, and parts of following moves.
            check(text, &[slow((first, a), (first, b), 200.0)]);
            check(
                text,
                &[slow((first, 0.0), (first, 0.25), 200.0), slow((first, 0.5), (first, b.max(0.75)), 100.0)],
            );
            check(text, &[slow((first, a), (first, b), 200.0), slow((first + 1, a), (first + 1, b), 100.0)]);
        }
    }
}

#[test]
fn slow_edits_beside_a_relink_and_a_rapid() {
    let text = "G0 Z0\nG1 X10 F600\nG1 X20\nG1 X30\n";
    check(text, &[slow((1, 0.0), (1, 0.5), 100.0), relink(text, (1, 0.5), (2, 0.5)), slow((2, 0.5), (2, 1.0), 100.0)]);
    check(text, &[relink(text, (1, 0.0), (1, 1.0)), slow((2, 0.0), (2, 1.0), 100.0)]);
    check(text, &[slow((1, 0.0), (1, 1.0), 100.0), relink(text, (2, 0.0), (3, 1.0))]);
    check(text, &[slow((1, 0.0), (1, 0.5), 100.0), rapid((1, 0.5), (1, 1.0))]);
    check(text, &[rapid((1, 0.0), (1, 0.5)), slow((1, 0.5), (1, 1.0), 100.0)]);
}

#[test]
fn slow_edits_where_g0_has_its_own_feed() {
    let mut smoothie = machine();
    smoothie.dialect.firmware = Firmware::Smoothieware;
    for text in ["G1 X10 F600\nG0 X20 F3000\nG1 X30\n", "G1 X10 F600\nG0 Z5\nX20\n"] {
        check_on(text, &[slow((0, 0.0), (0, 0.5), 100.0)], &smoothie);
        check_on(text, &[slow((0, 0.0), (0, 1.0), 100.0)], &smoothie);
    }
    check_on("G1 X10 F600\nG1 X20\n", &[slow((0, 0.5), (0, 1.0), 100.0)], &limited(Some(12)));
}

#[test]
fn a_slow_edit_of_more_than_one_move_of_a_g0_or_without_a_feed_is_an_error() {
    assert_refused(THREE, vec![slow((0, 0.5), (1, 0.5), 100.0)]);
    assert_refused("G0 X10\n", vec![slow((0, 0.0), (0, 1.0), 100.0)]);
    for feed in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert_refused(THREE, vec![slow((0, 0.0), (0, 1.0), feed)]);
    }
    let of_a_g0 = edit((0, 0.0), (0, 1.0), Replacement::Slow { feed: Feed::Rapid(100.0) });
    assert_refused(THREE, vec![of_a_g0]);
    assert_refused("G1 X10 F600 M5\n", vec![slow((0, 0.0), (0, 1.0), 100.0)]);
}

// ---------------------------------------------------------------- bad plans

const THREE: &str = "G1 X10 F600\nG1 X20\nG1 X30\n";

#[track_caller]
fn assert_refused_on(text: &str, edits: Vec<Edit>, machine: &Machine) {
    let program = program_on(text, machine);
    let plan = Plan { edits, ..Plan::default() };
    match emit(&program, &plan, machine) {
        Ok(out) => panic!("accepted {:?}:\n{out}", plan.edits),
        Err(e) => assert!(!e.message.is_empty()),
    }
}

#[track_caller]
fn assert_refused(text: &str, edits: Vec<Edit>) {
    assert_refused_on(text, edits, &machine());
}

fn any_relink(from: (u32, f64), to: (u32, f64)) -> Edit {
    relink_at(from, to, 10.0, 1.0)
}

#[test]
fn overlapping_edits_are_errors() {
    for (a, b) in [
        (((0, 0.0), (0, 0.6)), ((0, 0.4), (0, 1.0))),
        (((0, 0.0), (1, 0.5)), ((1, 0.25), (2, 1.0))),
        (((0, 0.0), (2, 1.0)), ((1, 0.0), (1, 1.0))),
        (((1, 0.0), (1, 1.0)), ((1, 0.0), (1, 1.0))),
    ] {
        assert_refused(THREE, vec![any_relink(a.0, a.1), any_relink(b.0, b.1)]);
    }
}

#[test]
fn edits_out_of_order_are_errors() {
    assert_refused(
        THREE,
        vec![rapid((1, 0.0), (1, 1.0)), rapid((0, 0.0), (0, 1.0))],
    );
    assert_refused(
        THREE,
        vec![rapid((0, 0.5), (0, 1.0)), rapid((0, 0.0), (0, 0.25))],
    );
}

#[test]
fn an_edit_that_ends_before_it_starts_is_an_error() {
    assert_refused(THREE, vec![rapid((0, 0.75), (0, 0.25))]);
    assert_refused(THREE, vec![any_relink((2, 0.0), (0, 1.0))]);
}

#[test]
fn t_outside_0_to_1_is_an_error() {
    for t in [-0.1, 1.1, f64::NAN, f64::INFINITY] {
        assert_refused(THREE, vec![any_relink((0, t), (1, 1.0))]);
        assert_refused(THREE, vec![any_relink((0, 0.0), (1, t))]);
    }
}

#[test]
fn an_unknown_move_is_an_error() {
    assert_refused(THREE, vec![any_relink((3, 0.0), (3, 1.0))]);
    assert_refused(THREE, vec![any_relink((0, 0.0), (99, 1.0))]);
    assert_refused("", vec![any_relink((0, 0.0), (0, 1.0))]);
}

#[test]
fn an_edit_across_a_barrier_line_is_an_error() {
    for barrier in [
        "M5", "M6", "T2", "S100", "G4 P1", "G54", "G92 X0", "G92.1", "G61", "%",
    ] {
        let text = format!("G1 X10 F600\n{barrier}\nG1 X20\n");
        assert_refused(&text, vec![any_relink((0, 0.0), (1, 1.0))]);
    }
    assert_refused(
        "G1 X10 F600\nG28\nG0 X0 Y0 Z0\nG1 X20\n",
        vec![any_relink((0, 0.0), (1, 1.0))],
    );
}

#[test]
fn an_edit_of_a_move_with_another_command_is_an_error() {
    let text = "G1 X10 F600\nG1 X20 M5\nG1 X30\n";
    assert_refused(text, vec![rapid((1, 0.0), (1, 1.0))]);
    assert_refused(text, vec![rapid((1, 0.25), (1, 0.75))]);
    assert_refused(text, vec![any_relink((0, 0.0), (1, 0.5))]);
    assert_refused(text, vec![any_relink((1, 0.5), (2, 1.0))]);
    assert_refused(text, vec![any_relink((0, 0.0), (2, 1.0))]);
}

#[test]
fn a_relink_with_an_unusable_height_or_feed_is_an_error() {
    // (clear_z, plunge_from_z, plunge_feed), each with one value unusable.
    for (clear_z, plunge_from_z, plunge_feed) in [
        (f64::NAN, 1.0, PLUNGE_FEED),
        (10.0, f64::INFINITY, PLUNGE_FEED),
        (10.0, 1.0, f64::INFINITY),
        (10.0, 1.0, -1.0),
    ] {
        let replacement = Replacement::Relink { clear_z, plunge_from_z, plunge_feed, turns: 0 };
        assert_refused("G1 X10 F600\n", vec![edit((0, 0.0), (0, 1.0), replacement)]);
    }
}

#[test]
fn an_edit_that_starts_or_ends_inside_a_g0_is_an_error() {
    let text = "G1 X10 F600\nG0 X20\nG1 X30\n";
    assert_refused(text, vec![rapid((0, 0.5), (1, 0.5))]);
    assert_refused(text, vec![any_relink((1, 0.5), (2, 1.0))]);
    assert_refused(text, vec![any_relink((0, 0.0), (1, 0.5))]);
    assert_refused("G0 X10 F3000\n", vec![any_relink((0, 0.5), (0, 1.0))]);
}

#[test]
fn a_rapid_over_several_moves_is_an_error() {
    assert_refused(THREE, vec![rapid((0, 0.0), (1, 1.0))]);
}

#[test]
fn a_rapid_along_an_arc_is_an_error() {
    assert_refused("G2 X10 I5 F600\n", vec![rapid((0, 0.0), (0, 1.0))]);
}

fn crooked() -> Machine {
    Machine {
        rapid_is_straight: false,
        ..machine()
    }
}

#[test]
fn a_rapid_along_two_axes_on_a_machine_with_a_crooked_g0_is_an_error() {
    for text in ["G1 X10 Y5 F600\n", "G1 X10 A90 F600\n", "G1 Y5 Z1 F600\n"] {
        assert_refused_on(text, vec![rapid((0, 0.0), (0, 1.0))], &crooked());
        assert_refused_on(text, vec![rapid((0, 0.25), (0, 0.5))], &crooked());
    }
}

#[test]
fn g0_in_place_over_several_lines_restores_the_modes_once() {
    let edits = [
        rapid((0, 0.0), (0, 1.0)),
        rapid((1, 0.0), (1, 1.0)),
        rapid((2, 0.0), (2, 1.0)),
    ];
    for (name, text, expected) in [
        (
            "a bare line follows",
            "G1 X10 F600\nG1 Y1\nG1 X0\nY2\n",
            "G0 X10\nG0 Y1\nG0 X0\nG1 F600\nY2\n",
        ),
        (
            "the next line has its own G1",
            "G1 X10 F600\nG1 Y1\nG1 X0\nG1 Y2\n",
            "G0 X10\nG0 Y1\nG0 X0\nF600\nG1 Y2\n",
        ),
        (
            "the F is on a line of its own, so nothing needs restoring",
            "F600\nG1 X10\nG1 Y1\nG1 X0\nG1 Y2\n",
            "F600\nG0 X10\nG0 Y1\nG0 X0\nG1 Y2\n",
        ),
    ] {
        assert_eq!(check_on(text, &edits, &crooked()), expected, "{name}");
    }
}

#[test]
fn g0_in_place_in_a_g91_section_is_wrapped_once() {
    let text = "G0 X0 Y0 F600\nG91\nG1 X10\nG1 Y1\nG1 X1\n";
    let edits = [rapid((1, 0.0), (1, 1.0)), rapid((2, 0.0), (2, 1.0))];
    assert_eq!(
        check_on(text, &edits, &crooked()),
        "G0 X0 Y0 F600\nG91\nG90\nG0 X10\nG0 Y1\nG91\nG1 X1\n"
    );
}

#[test]
fn g0_in_place_of_parts_of_consecutive_moves_keeps_the_rest() {
    let text = "G1 X10 F600\nG1 Y10\nG1 X0\n";
    let edits = [rapid((0, 0.0), (0, 0.5)), rapid((1, 0.5), (1, 1.0))];
    assert_eq!(
        check_on(text, &edits, &crooked()),
        "G0 X5\nG1 X10 F600\nG1 Y5\nG0 Y10\nG1 X0\n"
    );
}

// ---------------------------------------------------------------- random programs

fn number(value: f64) -> String {
    format!("{value:.6}")
}

/// One random line, given the state of the program so far.
fn random_line(random: &mut Random, state: &ControllerState) -> String {
    use camulator::gcode::Plane;
    let small = 2.0;
    // What the program would have to write to stay where it is.
    let written = |axis: usize| state.position[axis].unwrap() - state.shift[axis];
    match random.below(12) {
        0 => format!("(comment {})", random.below(100)),
        1 => random
            .pick(&["G90", "G91", "G17", "G18", "G19"])
            .to_string(),
        2 if random.chance(2) => "G21".to_string(),
        2 => format!("F{}", 300 + random.below(600)),
        3 => {
            let letter = random.pick(&['X', 'Y', 'Z', 'A']);
            format!("G92 {letter}{}", random.below(9) as i64 - 4)
        }
        4 => "M5".to_string(),
        5 | 6 => {
            let (normal, u, v) = match state.plane {
                Plane::XY => (2, 0, 1),
                Plane::ZX => (1, 2, 0),
                Plane::YZ => (0, 1, 2),
            };
            let letters = ['X', 'Y', 'Z'];
            let offsets = ['I', 'J', 'K'];
            let radius = small * (1 + random.below(3)) as f64;
            let code: u8 = match state.motion {
                Some(code @ (2 | 3)) if !random.chance(4) => code,
                _ => random.pick(&[2, 3]),
            };
            // Half a turn or a full one around a center along u.
            let mut line = format!("{}{}", offsets[u], number(radius));
            if state.motion != Some(code) || random.chance(3) {
                line = format!("G{code} {line}");
            }
            let half = !random.chance(4);
            let mut to = |axis: usize, delta: f64| {
                let value = if state.absolute {
                    written(axis) + delta
                } else {
                    delta
                };
                line.push_str(&format!(" {}{}", letters[axis], number(value)));
            };
            if half {
                to(u, 2.0 * radius);
                to(v, 0.0);
            }
            if random.chance(3) {
                to(normal, small);
            }
            line
        }
        7 => {
            let turn = 30.0 * (random.below(9) as f64 - 4.0);
            format!("G1 A{turn}")
        }
        _ => {
            let mode: u8 = if random.chance(4) { 0 } else { 1 };
            let mut line = String::new();
            if state.motion != Some(mode) || random.chance(2) {
                line = format!("G{mode} ");
            }
            let first = random.below(3);
            for axis in 0..4 {
                if axis == first || random.chance(3) {
                    let step = small * (random.below(9) as f64 - 4.0);
                    let step = if axis == 3 { step * 15.0 } else { step };
                    let value = if state.absolute {
                        written(axis) + step
                    } else {
                        step
                    };
                    line.push_str(&format!("{}{} ", ['X', 'Y', 'Z', 'A'][axis], number(value)));
                }
            }
            line.trim_end().to_string()
        }
    }
}

fn is_motion_line(line: &str) -> bool {
    !(line.starts_with(['(', 'F', 'M']) || line.starts_with("G9") || matches!(line, "G17" | "G18" | "G19" | "G21"))
}

fn random_program(random: &mut Random, machine: &Machine) -> String {
    let mut text = String::from("G0 X0 Y0 Z0 A0\nG1 X1 F600\n");
    for i in 0..30 {
        let state = program_on(&text, machine).lines.last().unwrap().state_after.clone();
        let mut line = random_line(random, &state);
        let smoothie = machine.dialect.firmware.own_rapid_feed();
        if !smoothie && random.chance(10) {
            line = if state.inverse_time {
                format!("G94 F{}", 300 + random.below(600))
            } else {
                "G93".to_string()
            };
        } else if state.inverse_time && is_motion_line(&line) {
            line.push_str(&format!(" F{}", random.pick(&[0.5, 3.0, 40.0, 2500.0])));
        }
        // Smoothieware ignores numbered lines and those that begin with I, J, K
        // or R, and they are refused for it.
        if smoothie && line.starts_with(['I', 'J', 'K', 'R']) {
            line = format!("G{} {line}", state.motion.unwrap());
        }
        let numbered = !smoothie && !line.starts_with('(');
        if numbered && random.chance(5) {
            line = format!("N{} {line}", i * 10);
        }
        // A kept line may need a code in front; where none fits, emit refuses.
        let limit = machine.dialect.max_line_length.filter(|_| !smoothie);
        if limit.map_or(false, |limit| line.len() + "G3 ".len() > limit) {
            continue;
        }
        text.push_str(&line);
        text.push('\n');
    }
    text
}

/// A valid plan: edits of editable moves with no barrier between them.
fn random_plan(random: &mut Random, program: &Program, machine: &Machine) -> Vec<Edit> {
    let editable = |i: usize| {
        let line = &program.lines[program.moves[i].line as usize];
        matches!(
            line.content,
            LineContent::Move {
                has_other_commands: false,
                ..
            }
        )
    };
    let joined = |i: usize| {
        let between = program.moves[i].line as usize + 1..program.moves[i + 1].line as usize;
        program.lines[between]
            .iter()
            .all(|l| l.content != LineContent::Barrier)
    };
    let mut edits = Vec::new();
    let mut i = 0;
    while i < program.moves.len() {
        if !editable(i) || !random.chance(3) {
            i += 1;
            continue;
        }
        let mut j = i;
        while j + 1 < program.moves.len() && editable(j + 1) && joined(j) && !random.chance(3) {
            j += 1;
        }
        let (first, last) = (&program.moves[i], &program.moves[j]);
        // A G0 is taken whole, as the planner does.
        let from = if first.motion == Motion::Rapid {
            0.0
        } else {
            random.pick(&[0.0, 0.25, 0.5])
        };
        let mut to = if last.motion == Motion::Rapid {
            1.0
        } else {
            random.pick(&[0.5, 0.75, 1.0])
        };
        if i == j && to <= from {
            to = 1.0;
        }
        let (start, end) = (first.at(from), last.at(to));
        let from = (first.id, from);
        let straight = i == j && first.motion == Motion::Linear;
        let one_axis = (0..4).filter(|&k| (end[k] - start[k]).abs() > 1e-9).count() <= 1;
        if i == j && first.motion != Motion::Rapid && random.chance(2) {
            let feed = match first.feed {
                Some(Feed::Minutes(_)) => Feed::Minutes(random.pick(&[20.0, 0.25, 0.003])),
                _ => Feed::Speed(random.pick(&[20.0, 250.0, 3000.0])),
            };
            edits.push(edit(from, (last.id, to), Replacement::Slow { feed }));
        } else if straight && (machine.rapid_is_straight || one_axis) && random.chance(2) {
            edits.push(rapid(from, (last.id, to)));
        } else {
            let clear = 50.0_f64.max(start[2]).max(end[2]);
            let plunge = if last.motion == Motion::Rapid {
                end[2]
            } else {
                clear.min(end[2] + 1.0)
            };
            edits.push(relink_at(from, (last.id, to), clear, plunge));
        }
        i = j + 1;
    }
    edits
}

fn random_round_trips(seeds: std::ops::Range<u64>, programs: usize, machine: &Machine) {
    let (mut edits_made, mut tried) = (0, 0);
    for seed in seeds {
        let mut random = seeded(seed);
        for _ in 0..programs {
            let text = random_program(&mut random, machine);
            let edits = random_plan(&mut random, &program_on(&text, machine), machine);
            edits_made += edits.len();
            tried += 1;
            check_on(&text, &edits, machine);
        }
    }
    assert!(
        edits_made > tried,
        "only {edits_made} edits: the generator is too weak"
    );
}

/// The shipped Z1 profile: G0 with its own feed, turn length and a line limit.
fn z1() -> Machine {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines/makera-z1-pro.json");
    Machine::load(&path).unwrap()
}

fn crooked_z1() -> Machine {
    Machine { rapid_is_straight: false, ..z1() }
}

#[test]
fn random_programs_and_plans_survive_the_round_trip() {
    random_round_trips(0..1, 20, &machine());
}

#[test]
#[ignore = "long"]
fn many_random_programs_and_plans_survive_the_round_trip() {
    random_round_trips(0..300, 100, &machine());
}

#[test]
fn random_programs_survive_under_the_turn_length_rule() {
    random_round_trips(1..2, 20, &turn_length());
}

#[test]
#[ignore = "long"]
fn many_random_programs_survive_under_the_turn_length_rule() {
    random_round_trips(1000..1300, 100, &turn_length());
}

#[test]
fn random_programs_survive_on_the_z1_profile() {
    random_round_trips(2..3, 20, &z1());
    random_round_trips(3..4, 20, &crooked_z1());
}

#[test]
fn random_programs_survive_with_short_lines() {
    random_round_trips(4..5, 20, &limited(Some(48)));
}

#[test]
#[ignore = "long"]
fn many_random_programs_survive_with_short_lines() {
    random_round_trips(4000..4300, 100, &limited(Some(48)));
}

#[test]
#[ignore = "long"]
fn many_random_programs_survive_on_the_z1_profile() {
    random_round_trips(2000..2300, 100, &z1());
    random_round_trips(3000..3300, 100, &crooked_z1());
}

// ---------------------------------------------------------------- the test data files

fn data_files() -> Vec<(String, String)> {
    let directory = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data");
    let mut paths: Vec<_> = std::fs::read_dir(directory)
        .into_iter()
        .flatten()
        .map(|entry| entry.unwrap().path())
        .filter(|path| path.extension().map_or(false, |e| e == "nc"))
        .collect();
    paths.sort();
    paths
        .into_iter()
        .map(|path| {
            let name = path.file_name().unwrap().to_string_lossy().into_owned();
            (name, std::fs::read_to_string(path).unwrap())
        })
        .collect()
}

/// Such a program is not edited. One of the public files is.
fn in_inches(program: &Program) -> bool {
    program.lines.iter().any(|line| line.state_after.inches)
}

/// Any valid plan, not only what the planner would choose.
fn random_plans_on(files: &[(String, String)], rounds: u64) {
    let mut made = 0;
    for (name, text) in files {
        // It is in inches, and in lower case, which the Z1 ignores.
        if name == "pub_3axis_arcspiral.nc" {
            continue;
        }
        // Smoothieware knows no G93, and no arc with R.
        let other = text.contains("G93") || name == "gen_3axis_arcs_helix.nc";
        let machine = if other { machine() } else { z1() };
        let program = program_on(text, &machine);
        if in_inches(&program) {
            continue;
        }
        for round in 0..rounds {
            let mut random = seeded(round);
            let edits = random_plan(&mut random, &program, &machine);
            made += edits.len();
            let checked = std::panic::catch_unwind(|| check_on(text, &edits, &machine));
            assert!(checked.is_ok(), "{name}, round {round}");
        }
    }
    assert!(made > 0, "no edit was tried");
}

/// What the planner chooses for a made up analysis: mostly air, in stretches.
fn planned_on(random: &mut Random, program: &Program, machine: &Machine) -> Vec<Edit> {
    let mut segments = Vec::new();
    let mut results = Vec::new();
    let mut class = Class::Air;
    for m in &program.moves {
        let turned = (m.end[3] - m.start[3]).abs();
        let travel = if m.path_mm() > 0.0 { m.path_mm() } else { turned };
        let count = (travel.ceil() as usize).min(12);
        for i in 0..count {
            if random.chance(15) {
                class = random.pick(&[Class::Air, Class::Air, Class::Cutting, Class::Contact]);
            }
            let rapid = m.motion == Motion::Rapid;
            let pose = Pose {
                tip: [0.0; 3],
                axis: UP,
            };
            let (t0, t1) = (i as f64 / count as f64, (i + 1) as f64 / count as f64);
            segments.push(Segment {
                id: segments.len() as u32 + 1,
                move_id: m.id,
                line: m.line,
                t0,
                t1,
                path: Cut::Straight {
                    start: pose,
                    end: pose,
                },
                rapid,
                tool: m.tool,
                length: travel / count as f64,
                minutes: 0.01,
            });
            // A G0 has no margin, so it is air or cutting.
            let class = if rapid && class == Class::Contact {
                Class::Air
            } else {
                class
            };
            results.push(SegmentResult {
                class,
                volume: 0.0,
                load: if class == Class::Cutting && !rapid {
                    random.pick(&[50.0, 110.0, 150.0, 900.0])
                } else {
                    0.0
                },
            });
        }
    }
    let analysis = Analysis {
        past_ends: vec![Class::Air; results.len()],
        results,
        rapid_cuts: Vec::new(),
    };
    let shape = StockShape::Box {
        x: 100.0,
        y: 40.0,
        z: 10.0,
    };
    let stock = Stock {
        xy_zero: [0.0, 20.0],
        ..surface_stock(shape)
    };
    let settings = OptimizeSettings {
        min_air_run: random.pick(&[0.0, 2.0, 5.0]),
        lead_in: random.pick(&[0.0, 1.0, 3.0]),
        retract_z: None,
        plunge_gap: 1.0,
        plunge_feed: 200.0,
        slow_down: random.pick(&[false, true]).then(|| SlowDown {
            max_load: (0..100).map(|tool| (tool, 100.0)).collect(),
            min_feed: 30.0,
        }),
    };
    plan(program, &segments, &analysis, machine, &stock, &settings)
        .unwrap_or_else(|e| panic!("{e}"))
        .edits
}

fn planned_edits_on(files: &[(String, String)], rounds: u64) {
    let mut made = 0;
    for machine in [z1(), machine()] {
        for (name, text) in files {
            // The plain test machine knows no drop-turns line.
            if parse(text, ZERO, &machine.dialect).is_err() {
                continue;
            }
            let program = program_on(text, &machine);
            if in_inches(&program) {
                continue;
            }
            for round in 0..rounds {
                let mut random = seeded(round);
                let edits = planned_on(&mut random, &program, &machine);
                made += edits.len();
                let checked = std::panic::catch_unwind(|| check_on(text, &edits, &machine));
                assert!(checked.is_ok(), "{name}, round {round}");
            }
        }
    }
    assert!(made > 0, "the planner never found anything");
}

fn small_data_file() -> Vec<(String, String)> {
    let mut files = data_files();
    files.retain(|(name, _)| name == "gen_4axis_air_toolchange.nc");
    files
}

#[test]
fn random_plans_on_a_data_file_survive_the_round_trip() {
    random_plans_on(&small_data_file(), 3);
}

#[test]
#[ignore = "long"]
fn many_random_plans_on_every_data_file_survive_the_round_trip() {
    random_plans_on(&data_files(), 300);
}

#[test]
fn planned_edits_on_a_data_file_survive_the_round_trip() {
    planned_edits_on(&small_data_file(), 3);
}

#[test]
#[ignore = "long"]
fn many_planned_edits_on_every_data_file_survive_the_round_trip() {
    planned_edits_on(&data_files(), 200);
}

// ---------------------------------------------------------------- planned edits, machine elsewhere

/// G90 lines only, stating any part of the axes, so that the planner's rule on
/// certain positions decides what may be edited.
fn elsewhere_program(random: &mut Random) -> String {
    let mut text = String::new();
    for i in 0..25 {
        if random.chance(8) {
            text.push_str(random.pick(&["M8\n", "M6\n", "(note)\n"]));
        }
        let mut line = format!("G{}", if random.chance(4) { 0 } else { 1 });
        let mut any = false;
        for (axis, letter) in ["X", "Y", "Z", "A"].iter().enumerate() {
            if random.chance(if i == 0 { 2 } else { 3 }) {
                let value = random.below(5) as i64 * if axis == 3 { 30 } else { 4 };
                line.push_str(&format!(" {letter}{value}"));
                any = true;
            }
        }
        if any {
            text.push_str(&line);
            text.push_str(" F600\n");
        }
    }
    text
}

fn planned_edits_from_elsewhere(seeds: std::ops::Range<u64>, programs: usize) {
    let mut made = 0;
    for seed in seeds {
        let mut random = seeded(seed);
        for _ in 0..programs {
            let text = elsewhere_program(&mut random);
            let edits = planned_on(&mut random, &program(&text), &machine());
            made += edits.len();
            check_from_elsewhere(&text, &edits);
        }
    }
    assert!(made > 0, "the planner never found anything");
}

#[test]
fn planned_edits_end_in_the_same_places_wherever_the_machine_is() {
    planned_edits_from_elsewhere(0..1, 40);
}

#[test]
#[ignore = "long"]
fn many_planned_edits_end_in_the_same_places_wherever_the_machine_is() {
    planned_edits_from_elsewhere(0..300, 200);
}

// ---------------------------------------------------------------- skipped turns

fn drops() -> Machine {
    let mut machine = machine();
    machine.dialect.drop_turns = Some("G92.4 A0 S0".into());
    machine
}

/// A relink to clear_z 10 with a 1 mm plunge that skips `turns`.
fn skipping(from: u32, to: u32, turns: i32) -> Edit {
    let replacement = Replacement::Relink {
        clear_z: 10.0,
        plunge_from_z: 1.0,
        plunge_feed: PLUNGE_FEED,
        turns,
    };
    edit((from, 0.0), (to, 1.0), replacement)
}

/// The A of the moves that turn it, as far as each does.
fn turns_of_a(program: &Program) -> Vec<f64> {
    let turns = program.moves.iter().map(|m| m.end[3] - m.start[3]);
    turns.filter(|&a| a != 0.0).collect()
}

/// The return turns by what is left of A, sign kept. With turns skipped that
/// can be the other way round, and the writer has to go the input's way itself.
#[test]
fn return_a_turns_the_same_way_after_skipped_turns() {
    let mut machine = machine();
    machine.dialect.return_a = Some("G92.4 A0 R0".into());
    for (a, turns) in [(10, 1), (-10, -1), (370, 1), (10, 0)] {
        let text = format!("F600\nG1 X0 Y0 Z10 A0\nG0 A{a}\nG91\nG1\nG92.4 A0 R0\nX1\nG90\nG0 A5\n");
        let program = program_on(&text, &machine);
        let plan = Plan { edits: vec![skipping(1, 1, turns)], ..Plan::default() };
        let out = emit(&program, &plan, &machine).unwrap();
        let got = program_on(&out, &machine);
        // What the return and the lines after it turn: the last two.
        let last = |p: &Program| turns_of_a(p).split_off(turns_of_a(p).len() - 2);
        assert_eq!(last(&got), last(&program), "{out}");
        let m = got.moves.iter().rev().nth(1).unwrap();
        assert_eq!((m.motion, m.end[0] - m.start[0]), (Motion::Linear, 1.0), "{out}");
        assert_eq!(got.lines.last().unwrap().state_after.absolute, true, "{out}");
    }
}

/// The first move turns once in the air, which the relink skips.
const ONE_TURN: &str = "G0 X0 Y0 Z0 A0\nF600\nG1 X10 A360\n";
const ONE_TURN_OUT: &str = "G0 X0 Y0 Z0 A0\nF600\nG0 Z10\nG0 X10 A0\nG0 Z1\nG1 Z0 F150\nF600\n";

#[track_caller]
fn assert_turned(cases: &[(&str, &str)], machine: &Machine) {
    for &(rest, out) in cases {
        let text = format!("{ONE_TURN}{rest}");
        let program = program_on(&text, machine);
        let plan = Plan { edits: vec![skipping(1, 1, 1)], ..Plan::default() };
        let got = emit(&program, &plan, machine).unwrap_or_else(|e| panic!("{e} for {rest:?}"));
        assert_eq!(got, format!("{ONE_TURN_OUT}{out}"), "{rest:?}");
    }
}

#[test]
fn only_the_number_of_a_later_a_word_changes() {
    assert_turned(
        &[
            ("G1 A720\n", "G1 A360\n"),
            ("G1 A360\n", "G1 A0\n"),
            ("G1 A0\n", "G1 A-360\n"),
            ("g1a+730.\n", "g1a370.\n"),
            ("N5  G1 X20 A 750.500 (at A750) ; A750\r\n", "N5  G1 X20 A 390.500 (at A750) ; A750\r\n"),
            ("(A720)G1 A0720.00 F500\n", "(A720)G1 A360.00 F500\n"),
            ("G1 A360.000", "G1 A0.000"),
            ("G0 A5.5\n", "G0 A-354.5\n"),
            ("G1 A720 M8\nG1 A730\n", "G1 A360 M8\nG1 A370\n"),
            ("G0 X10 A720\nX20 A730\n", "G0 X10 A360\nX20 A370\n"),
        ],
        &machine(),
    );
}

#[test]
fn a_words_that_are_no_place_to_go_to_stay() {
    assert_turned(
        &[
            ("G91\nG1 A720\nG90\nG1 A1440\n", "G91\nG1 A720\nG90\nG1 A1080\n"),
            ("G91 G1 A720\n", "G91 G1 A720\n"),
            ("G1 A720 M30\nG0 A720\n", "G1 A360 M30\nG0 A720\n"),
            ("M2\nG0 A720\n", "M2\nG0 A720\n"),
            ("G53 G0 A5\n", "G53 G0 A5\n"),
        ],
        &machine(),
    );
}

#[test]
fn a_line_that_sets_a_anew_sets_the_turns_anew() {
    assert_turned(
        &[
            // G92 gives the same name to both.
            ("G92 A0\nG1 A720\n", "G92 A0\nG1 A720\n"),
            ("G92 X0\nG1 A720\n", "G92 X0\nG1 A360\n"),
            // Homing without an earlier G92 brings both to the same A.
            ("G28\nG0 X0 Y0 Z0 A720\n", "G28\nG0 X0 Y0 Z0 A720\n"),
            ("G30 A0\nG0 A720\n", "G30 A0\nG0 A720\n"),
            ("G53 G0 A0\nG0 A720\n", "G53 G0 A0\nG0 A720\n"),
            // Homing other axes changes nothing.
            ("G28 X0\nG0 X0 A720\n", "G28 X0\nG0 X0 A360\n"),
            ("G53 G0 Z0\nG0 Z0 A720\n", "G53 G0 Z0\nG0 Z0 A360\n"),
            // The output was a turn less wound when G92 named both, so after
            // homing it is a turn ahead in name.
            ("G92 A0\nG28\nG0 X0 Y0 Z0 A0\n", "G92 A0\nG28\nG0 X0 Y0 Z0 A360\n"),
        ],
        &machine(),
    );
}

#[test]
fn drop_turns_leaves_what_is_left_of_each() {
    assert_turned(
        &[
            // 400 leaves 40, the output's 40 stays.
            ("G1 A400\nG92.4 A0 S0\nG1 A50\n", "G1 A40\nG92.4 A0 S0\nG1 A50\n"),
            // 360 stays, the output's 0 too.
            ("G92.4 A0 S0\nG1 A720\n", "G92.4 A0 S0\nG1 A360\n"),
            // 720 leaves 0, the output's 360 stays: a turn the other way.
            ("G1 A720\nG92.4 A0 S0\nG1 A10\n", "G1 A360\nG92.4 A0 S0\nG1 A370\n"),
            // -40 and -400: both leave -40.
            ("G1 A-40\nG92.4 A0 S0\nG1 A0\n", "G1 A-400\nG92.4 A0 S0\nG1 A0\n"),
        ],
        &drops(),
    );
}

#[test]
fn turns_of_several_relinks_add_up() {
    let text = format!("{ONE_TURN}G1 X20 A370 M8\nG1 X30 A1090\nG1 X40 A1100\n");
    let program = program(&text);
    let plan = Plan { edits: vec![skipping(1, 1, 1), skipping(3, 3, 2)], ..Plan::default() };
    let out = emit(&program, &plan, &machine()).unwrap();
    let rest = "G1 X20 A10 M8\nG0 Z10\nG0 X30 A10\nG0 Z1\nG1 Z0 F150\nF600\nG1 X40 A20\n";
    assert_eq!(out, format!("{ONE_TURN_OUT}{rest}"));
}

#[test]
fn new_pieces_after_a_skip_are_written_less_the_turns() {
    let text = format!("{ONE_TURN}G1 X30 A720\n");
    let slow = edit((2, 0.5), (2, 1.0), Replacement::Slow { feed: Feed::Speed(100.0) });
    let program = program(&text);
    for last in [slow, rapid((2, 0.5), (2, 1.0))] {
        let plan = Plan { edits: vec![skipping(1, 1, 1), last], ..Plan::default() };
        let out = emit(&program, &plan, &machine()).unwrap();
        assert!(out.contains("X20 A180"), "{out}");
        assert!(out.contains("X30 A360"), "{out}");
    }
}

#[test]
fn turns_are_not_skipped_where_the_program_needs_them() {
    for rest in ["G92.1\n", "G92.2\n", "G92 A0\nG28\nG92.4 A0 S0\n"] {
        let text = format!("{ONE_TURN}{rest}");
        assert_refused_on(&text, vec![skipping(1, 1, 1)], &drops());
    }
}

#[test]
fn a_kept_line_that_gets_too_long_is_an_error() {
    let text = "G0 X0 Y0 Z0 A0\nF600\nG1 X1 A-360\nG1 A0 M8\n";
    // "G1 A360 M8" has 10 characters.
    assert_refused_on(text, vec![skipping(1, 1, -1)], &limited(Some(9)));
}

/// What the program writes to move to `x`, with all sorts of spelling.
fn random_move(random: &mut Random, x: i64, a: i64, incremental: bool) -> String {
    // In G91 the words are steps.
    let x = if incremental { 10 } else { x };
    let code = if random.chance(4) { 0 } else { 1 };
    match random.below(8) {
        0 => format!("g{code}x{x}a{a}"),
        1 => format!("N{x} G{code} X{x} (turn to A5) A {a}.000"),
        2 => format!("G{code} A{a} X{x} ; A7"),
        3 => format!("G{code} X{x} A{a} M8"),
        4 => format!("G{code} X{x}"),
        _ => format!("G{code} X{x} A{a}"),
    }
}

/// Moves along X only, each to a place of its own, at Z0, with many turns.
fn turning_program(random: &mut Random) -> String {
    let mut text = String::from("G0 X0 Y0 Z0 A0\nF600\n");
    let (mut x, mut incremental) = (0, false);
    for _ in 0..30 {
        let a = 45 * (random.below(65) as i64 - 32);
        let line = match random.below(24) {
            0 => {
                incremental = !incremental;
                format!("G{}", if incremental { 91 } else { 90 })
            }
            1 => "(A900)".to_string(),
            2 => "M5".to_string(),
            3 => format!("G92 A{a}"),
            4 => "G92.4 A0 S0".to_string(),
            5 if !incremental => format!("M6\nG0 X{x} Y0 Z0 A{a}"),
            6 if !incremental => format!("G28\nG0 X{x} Y0 Z0 A{a}"),
            7 if !incremental => format!("G53 G0 A0\nG0 X{x} Y0 Z0 A{a}"),
            8 => "T2".to_string(),
            _ => {
                x += 10;
                random_move(random, x, a, incremental)
            }
        };
        text.push_str(&line);
        text.push('\n');
    }
    text
}

/// The planner's edits where each move is air, but some feed moves cut.
fn turning_plan(random: &mut Random, program: &Program, machine: &Machine) -> Plan {
    let (mut segments, mut results) = (Vec::new(), Vec::new());
    for m in &program.moves {
        let rapid = m.motion == Motion::Rapid;
        let turned = (m.end[3] - m.start[3]).abs();
        let travel = if m.path_mm() > 0.0 { m.path_mm() } else { turned };
        if travel == 0.0 {
            continue;
        }
        let pose = Pose { tip: [0.0; 3], axis: UP };
        segments.push(Segment {
            id: segments.len() as u32 + 1,
            move_id: m.id,
            line: m.line,
            t0: 0.0,
            t1: 1.0,
            path: Cut::Straight { start: pose, end: pose },
            rapid,
            tool: m.tool,
            length: travel,
            minutes: machine.duration(&m.start, &m.end, m.path_mm(), m.feed),
        });
        let class = if !rapid && random.chance(3) { Class::Cutting } else { Class::Air };
        results.push(SegmentResult { class, volume: 0.0, load: 0.0 });
    }
    let analysis = Analysis { past_ends: vec![Class::Air; results.len()], results, rapid_cuts: Vec::new() };
    let stock = surface_stock(StockShape::Box { x: 400.0, y: 40.0, z: 10.0 });
    let settings = OptimizeSettings {
        min_air_run: random.pick(&[0.0, 5.0, 30.0]),
        lead_in: 0.0,
        retract_z: Some(50.0),
        plunge_gap: 1.0,
        plunge_feed: 200.0,
        slow_down: None,
    };
    plan(program, &segments, &analysis, machine, &stock, &settings).unwrap_or_else(|e| panic!("{e}"))
}

/// The parser is the judge of what the output does to the table. Every program
/// move goes from the same angle the same way, and no relink turns farther for
/// the turns it leaves out. Returns how many relinks skipped turns.
fn judge_turns(text: &str, plan: &Plan, machine: &Machine) -> usize {
    let before = program_on(text, machine);
    let out = emit(&before, plan, machine).unwrap_or_else(|e| panic!("{e} for {text}"));
    let after = parse(&out, ZERO, &machine.dialect)
        .unwrap_or_else(|e| panic!("output does not parse: {e}\n{out}"));
    let context = format!("input:\n{text}\noutput:\n{out}\nedits: {plan:?}");
    // Program moves are all at Z0; a relink goes up and down.
    let on_the_ground = |m: &&Move| m.start[2] == 0.0 && m.end[2] == 0.0;
    let moving = |m: &&Move| m.start != m.end;
    let relinked = |id| {
        plan.edits.iter().any(|e| {
            matches!(e.replacement, Replacement::Relink { .. })
                && (e.from.move_id..=e.to.move_id).contains(&id)
        })
    };
    let mut got = after.moves.iter().filter(on_the_ground).filter(moving);
    for m in before.moves.iter().filter(moving).filter(|m| !relinked(m.id)) {
        let g = got.next().unwrap_or_else(|| panic!("{m:?} is missing\n{context}"));
        assert!(near(g.end[0], m.end[0]), "{m:?} became {g:?}\n{context}");
        assert!(same_angle(g.start[3], m.start[3]), "{m:?} became {g:?}\n{context}");
        assert!(near(g.end[3] - g.start[3], m.end[3] - m.start[3]), "{m:?} became {g:?}\n{context}");
    }
    assert_eq!(got.next(), None, "{context}");
    let mut travels = after.moves.iter().filter(|m| m.start[2] > 1.0 && m.end[2] > 1.0);
    let mut skips = 0;
    for e in &plan.edits {
        let Replacement::Relink { turns, .. } = e.replacement else {
            continue;
        };
        skips += usize::from(turns != 0);
        let end = before.moves[e.to.move_id as usize].at(1.0);
        let start = before.moves[e.from.move_id as usize].at(0.0);
        // A relink that goes nowhere but down has no travel.
        let nowhere = near(end[0], start[0]) && same_angle(end[3], start[3]);
        if nowhere {
            continue;
        }
        let travel = travels.next().unwrap_or_else(|| panic!("no travel for {e:?}\n{context}"));
        assert!(near(travel.end[0], end[0]), "{travel:?} for {e:?}\n{context}");
        assert!(same_angle(travel.end[3], end[3]), "{travel:?} for {e:?}\n{context}");
        let full = end[3] - start[3] - 360.0 * f64::from(turns);
        assert!(near(travel.end[3] - travel.start[3], full), "{travel:?}\n{context}");
        // Not all turns may be left out: but leaving some out turns less.
        assert!(full.abs() <= (end[3] - start[3]).abs() + NEAR, "{context}");
    }
    // Where A is lost and where the program ends, it is what the input has.
    let lost = |program: &Program| {
        let last = program.lines.len() - 1;
        (program.lines.iter().enumerate())
            .filter(|(i, l)| *i == last || l.text.contains("M6"))
            .map(|(_, l)| l.state_after.position[3].map(|a| a - l.state_after.shift[3]))
            .collect::<Vec<_>>()
    };
    let (a, b) = (lost(&before), lost(&after));
    assert_eq!(a.len(), b.len(), "{context}");
    for (a, b) in a.into_iter().zip(b) {
        assert!(a.zip(b).map_or(a == b, |(a, b)| near(a, b)), "{a:?} became {b:?}\n{context}");
    }
    skips
}

fn judge_random_turns(seeds: std::ops::Range<u64>, programs: usize) {
    let (mut skips, mut made) = (0, 0);
    for seed in seeds {
        let mut random = seeded(seed);
        for _ in 0..programs {
            // drop_turns at the end, far enough up that the same is left of any
            // A, so that some turns can be left out.
            let text = turning_program(&mut random) + "G90\nG0 X10000 A36000.5\nG92.4 A0 S0\n";
            // The program may rename or home an axis where it cannot.
            if parse(&text, ZERO, &drops().dialect).is_err() {
                continue;
            }
            for machine in [drops(), Machine { rapid_is_straight: false, ..drops() }] {
                let plan = turning_plan(&mut random, &program_on(&text, &machine), &machine);
                skips += judge_turns(&text, &plan, &machine);
                made += 1;
            }
        }
    }
    assert!(skips > made, "only {skips} skips in {made} programs");
}

#[test]
fn random_programs_keep_their_angles_when_turns_are_skipped() {
    judge_random_turns(0..1, 40);
}

#[test]
#[ignore = "long"]
fn many_random_programs_keep_their_angles_when_turns_are_skipped() {
    judge_random_turns(0..200, 100);
}

// ---------------------------------------------------------------- inverse time feed

fn minutes(from: (u32, f64), to: (u32, f64), minutes: f64) -> Edit {
    edit(from, to, Replacement::Slow { feed: Feed::Minutes(minutes) })
}

#[test]
fn a_split_line_in_g93_has_its_own_f_on_every_piece() {
    let text = "G93\nG1 X10 F2\nX20 F4\n";
    assert_exact_output(&[
        (
            "G0 in place",
            text,
            rapid((0, 0.4), (0, 0.6)),
            "G93\nG1 X4 F5\nG0 X6\nG1 X10 F5\nX20 F4\n",
        ),
        (
            "a slowed part",
            text,
            minutes((0, 0.4), (0, 0.6), 1.0),
            "G93\nG1 X4 F5\nG1 X6 F1\nG1 X10 F5\nX20 F4\n",
        ),
        (
            // A bare G1 is refused in G93, so the next line gets it.
            "the next line relies on G1",
            text,
            rapid((0, 0.0), (0, 1.0)),
            "G93\nG0 X10\nG1 X20 F4\n",
        ),
    ]);
}

#[test]
fn the_plunge_of_a_relink_is_in_g94_and_g93_is_restored() {
    let text = "G93\nG0 Z5\nG1 Z0 F2\nX20 F4\nX30 F5\n";
    let out = emitted(text, &[relink_at((2, 0.0), (2, 1.0), 10.0, 1.0)]);
    assert_eq!(out, "G93\nG0 Z5\nG1 Z0 F2\nG0 Z10\nG0 X20\nG0 Z1\nG94\nG1 Z0 F150\nG93\nX30 F5\n");
    check(text, &[relink_at((2, 0.0), (2, 1.0), 10.0, 1.0)]);
}

#[test]
fn g93_switched_on_and_off_between_edits() {
    let text = "G93\nG1 X10 F2\nG94 F600\nG1 X20\nG93\nG1 X30 F4\n";
    let edits = [rapid((0, 0.0), (0, 0.5)), rapid((2, 0.0), (2, 0.5))];
    let out = check(text, &edits);
    assert_eq!(out, "G93\nG0 X5\nG1 X10 F4\nG94 F600\nG1 X20\nG93\nG0 X25\nG1 X30 F8\n");
}

#[test]
fn a_deleted_line_that_set_the_feed_mode_is_made_up_for() {
    assert_exact_output(&[
        (
            "G93",
            "G0 Z5\nG93 G1 X10 F2\nX20 F4\n",
            rapid((1, 0.0), (1, 1.0)),
            "G0 Z5\nG0 X10\nG93\nG1 X20 F4\n",
        ),
        (
            "G94",
            "G93\nG1 X1 F2\nG94 G1 X10 F300\nX20\n",
            rapid((1, 0.0), (1, 1.0)),
            "G93\nG1 X1 F2\nG0 X10\nG94\nG1 F300\nX20\n",
        ),
    ]);
}

#[test]
fn a_mode_line_inside_an_edit_is_kept_in_the_mode_it_was_in() {
    // In G93 the bare G1 would be refused.
    let text = "G93 G1 X1 F2\nG94 G1 X10 F300\nG1\nG0 X20\nX30\n";
    let out = check(text, &[relink(text, (1, 0.0), (2, 1.0))]);
    assert_eq!(out, "G93 G1 X1 F2\nG0 Z10\nG0 X20\nG0 Z0\nG94\nG1\nF300\nG0\nX30\n");
}

#[test]
fn new_lines_in_g93_and_g91_are_wrapped() {
    let out = check("G93\nG91\nG1 X10 F2\nX10 F4\n", &[rapid((0, 0.0), (0, 0.5))]);
    assert_eq!(out, "G93\nG91\nG90\nG0 X5\nG1 X10 F4\nG91\nX10 F4\n");
}

#[test]
fn an_f_in_g93_has_6_significant_digits_whatever_its_size() {
    assert_exact_output(&[
        (
            "huge",
            "G93\nG1 X10 F123456789\n",
            rapid((0, 0.0), (0, 0.5)),
            "G93\nG0 X5\nG1 X10 F246913578\n",
        ),
        (
            "tiny",
            "G93\nG1 X10 F0.000012345678\n",
            rapid((0, 0.0), (0, 0.5)),
            "G93\nG0 X5\nG1 X10 F0.0000246914\n",
        ),
    ]);
}

#[test]
fn f_in_g93_stays_on_its_line_when_lines_are_short() {
    let text = "G93\nG1 X10.123456 Y3.654321 Z1.111111 F7\nG2 X20.123456 I5 F9\n";
    for limit in [30, 36, 48] {
        for edit in [rapid((0, 0.0), (0, 1.0 / 3.0)), minutes((0, 1.0 / 3.0), (0, 0.7), 2.0)] {
            let out = check_on(text, &[edit], &limited(Some(limit)));
            for line in out.lines().filter(|l| l.starts_with("G1") || l.starts_with("G2")) {
                assert!(line.contains('F'), "no F: {line:?}\n{out}");
            }
        }
    }
    assert_refused_on(text, vec![rapid((0, 0.0), (0, 0.5))], &limited(Some(12)));
}

#[test]
fn a_slow_edit_in_g93_needs_usable_minutes() {
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        assert_refused("G93\nG1 X10 F2\n", vec![minutes((0, 0.0), (0, 1.0), bad)]);
    }
}

// ---------------------------------------------------------------- the community Makera firmware

fn community() -> Machine {
    let mut machine = machine();
    machine.dialect.firmware = Firmware::MakeraCommunity { seek_rate: 2000.0 };
    machine
}

/// The output, and its moves as (G0, end X, feed).
#[track_caller]
fn moves_of(text: &str, edits: &[Edit], machine: &Machine) -> (String, Vec<(bool, f64, Option<Feed>)>) {
    let out = emitted_on(text, edits, machine);
    let moves = program_on(&out, machine).moves.iter()
        .map(|m| (m.motion == Motion::Rapid, m.end[0], m.feed))
        .collect();
    (out, moves)
}

#[test]
fn new_g0_lines_have_no_f_and_later_cuts_keep_theirs() {
    let (cut, own) = (Some(Feed::Speed(600.0)), Some(Feed::Rapid(3000.0)));
    let text = "G1 X10 F600\nG1 X20\nG0 X30 F3000\nG0 X40\nG1 X50\n";
    let (out, moves) = moves_of(text, &[rapid((0, 0.0), (0, 1.0))], &community());
    assert_eq!(moves, [(true, 10.0, None), (false, 20.0, cut), (true, 30.0, own), (true, 40.0, None), (false, 50.0, cut)], "{out}");
}

#[test]
fn a_g93_move_keeps_an_f_on_each_of_its_parts() {
    let text = "G93\nG1 X10 F2\nG1 X20 F4\n";
    let minutes = |m| Some(Feed::Minutes(m));
    let (out, moves) = moves_of(text, &[rapid((0, 0.5), (0, 1.0))], &community());
    assert_eq!(moves, [(false, 5.0, minutes(0.25)), (true, 10.0, None), (false, 20.0, minutes(0.25))], "{out}");
    let (out, moves) = moves_of(text, &[slow((0, 0.0), (0, 1.0), 100.0)], &community());
    assert_eq!(moves.len(), 2, "{out}");
    let linuxcnc = emitted_on(text, &[slow((0, 0.0), (0, 1.0), 100.0)], &machine());
    assert_eq!(out, linuxcnc);
}

/// Shorter than one of the pieces that the firmware cuts an arc into, it would
/// be run at speed 0 in G93.
#[test]
fn a_tiny_part_of_a_g93_arc_is_written_as_a_line() {
    let text = "G0 X0 Y0 Z0\nG93\nG3 X20 Y0 I10 F2\n";
    let edits = [rapid_part_of_arc()];
    let out = emitted_on(text, &edits, &community());
    assert!(out.contains("G1 X"), "{out}");
    let usual = emitted_on(text, &edits, &machine());
    assert!(!usual.contains("G1 X"), "{usual}");
}

/// Slows all but the first 0.5 percent of the arc, leaving a piece of 0.16 mm.
fn rapid_part_of_arc() -> Edit {
    slow((1, 0.005), (1, 1.0), 100.0)
}

/// With surface speed the firmware times each 5 mm of a line by its own radius:
/// a part of a long move keeps its F. A short one is timed by the radius where
/// it ends, so the F of a part of it is scaled to that.
#[test]
fn the_f_of_a_part_at_a_surface_speed() {
    let mut machine = community();
    machine.rotary = RotaryAxis { feed_rule: FeedRule::SurfaceSpeed, ..table() };
    let speed_of_rest = |text: &str| {
        let (out, moves) = moves_of(text, &[rapid((1, 0.0), (1, 0.5))], &machine);
        match moves.last() {
            Some(&(false, _, Some(Feed::Speed(speed)))) => speed,
            other => panic!("{other:?}\n{out}"),
        }
    };
    assert_eq!(speed_of_rest("G0 Z20\nG1 X20 Z10 A90 F600\n"), 600.0);
    // r ends at 6; the first half ends at 8, so it was run as if at 6.
    assert_eq!(speed_of_rest("G0 Z10\nG1 Z6 A90 F600\n"), 600.0);
    let (out, moves) = moves_of("G0 Z10\nG1 Z6 A90 F600\n", &[rapid((1, 0.5), (1, 1.0))], &machine);
    assert!(matches!(moves[1], (false, _, Some(Feed::Speed(f))) if (f - 800.0).abs() < 0.01), "{out}");
}
