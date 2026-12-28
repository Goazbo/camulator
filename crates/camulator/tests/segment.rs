mod common;

use std::f64::consts::PI;

use camulator::gcode::{parse, Motion, Program};
use camulator::geom::{Axes, Pose, Vec3};
use camulator::gcode::Dialect;
use camulator::machine::{FeedRule, Machine, RotaryAxis};
use camulator::segment::{split, Path, Segment};
use camulator::stock::{Stock, StockShape};

use common::{centerline_stock, EPS};

/// 30 mm above the centerline, clear of the stock.
const START: Axes = [0.0, 0.0, 30.0, 0.0];
/// Lines, arcs, a rotary move, a rapid and all of them at once.
const MIXED: &str = "G0 X10 Y0 Z30\nG1 Z22 F200\nG1 X20.3 Y4\nG2 X30.3 Y4 I5 J0\n(comment)\n\
                     G1 A90\nG0 Z40\nG1 X5 Z25 A-30\n";

/// A table axis about X through the origin.
fn machine() -> Machine {
    Machine {
        name: "test".to_string(),
        notes: String::new(),
        // A turn counts as more than 360 mm, so a move that only turns A takes
        // F as degrees per minute.
        rotary: Some(RotaryAxis {
            center: [0.0; 2],
            reversed: false,
            feed_rule: FeedRule::TurnLength { extra: 360.0, min_radius: 1.0, rotary_only_max: 360.0 },
            endless: true,
        }),
        max_rate: [1000.0, 1000.0, 600.0, 3600.0],
        rapid_is_straight: true,
        decimals: 3,
        dialect: Dialect::default(),
    }
}

/// Largest radius 20. Program coordinates are stock coordinates.
fn stock() -> Stock {
    centerline_stock(StockShape::Cylinder { length: 100.0, diameter: 40.0 })
}

/// The start position is taken as certain, except in `unsure`.
fn program(text: &str, start: Axes) -> Program {
    let mut program = parse(text, start, &Dialect::default()).expect("valid gcode");
    program.moves.iter_mut().for_each(|m| m.certain = [true; 4]);
    program
}

/// The paths of each move when nobody knows where the machine starts.
fn unsure(text: &str) -> Vec<Vec<Path>> {
    let program = parse(text, START, &Dialect::default()).expect("valid gcode");
    let segments = split(&program, &machine(), &stock(), 1.0, &|| false).expect("segments");
    let of_move = |(_, segments): (usize, Vec<&Segment>)| segments.iter().map(|s| s.path).collect();
    by_move(&program, &segments).into_iter().map(of_move).collect()
}

fn run_on(machine: &Machine, text: &str, start: Axes, granularity: f64) -> (Program, Vec<Segment>) {
    let program = program(text, start);
    let segments = split(&program, machine, &stock(), granularity, &|| false).expect("segments");
    (program, segments)
}

fn run(text: &str, start: Axes, granularity: f64) -> (Program, Vec<Segment>) {
    run_on(&machine(), text, start, granularity)
}

/// The segments of each move that has any, with that move's index.
fn by_move<'a>(program: &Program, segments: &'a [Segment]) -> Vec<(usize, Vec<&'a Segment>)> {
    (0..program.moves.len())
        .map(|i| {
            let id = program.moves[i].id;
            (i, segments.iter().filter(|s| s.move_id == id).collect::<Vec<_>>())
        })
        .filter(|(_, of_move)| !of_move.is_empty())
        .collect()
}

#[track_caller]
fn assert_close(got: f64, expected: f64, tolerance: f64) {
    assert!((got - expected).abs() <= tolerance, "got {got}, expected {expected}");
}

fn distance(a: Vec3, b: Vec3) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

#[track_caller]
fn assert_pose(got: Pose, expected: Pose) {
    assert!(distance(got.tip, expected.tip) < EPS, "got {got:?}, expected {expected:?}");
    assert!(distance(got.axis, expected.axis) < EPS, "got {got:?}, expected {expected:?}");
}

/// The poses a known path starts and ends with.
fn ends(path: Path) -> [Pose; 2] {
    match path {
        Path::Straight { start, end } => [start, end],
        Path::Curved(poses) => [poses[0], poses[4]],
        Path::Unknown => panic!("an unknown path has no ends"),
    }
}

/// The exact pose at a fraction `u` of a segment.
fn exact(program: &Program, segment: &Segment, u: f64) -> Pose {
    let mv = program.moves.iter().find(|m| m.id == segment.move_id).unwrap();
    let at = mv.at(segment.t0 + (segment.t1 - segment.t0) * u);
    machine().pose(&stock(), &at)
}

// where the program has not said yet where the machine is

fn is_known(paths: &[Path]) -> bool {
    paths.iter().all(|&path| path != Path::Unknown)
}

#[test]
fn the_way_from_an_unknown_place_is_unknown_and_only_its_end_counts() {
    for text in ["G0 X5 Y0 Z20 A0\n", "G1 X5 Y0 Z20 F100\n"] {
        let moves = unsure(text);
        let (last, before) = moves[0].split_last().unwrap();
        assert!(before.len() > 5 && before.iter().all(|&path| path == Path::Unknown), "{text}");
        let end = machine().pose(&stock(), &[5.0, 0.0, 20.0, 0.0]);
        assert_eq!(*last, Path::Straight { start: end, end });
    }
}

#[test]
fn an_end_of_which_x_y_or_z_is_unknown_does_not_count() {
    let moves = unsure("G0 X5 Y5\nG0 Z20\nG0 X8\n");
    assert!(moves[0].iter().all(|&path| path == Path::Unknown));
    // Now X and Y are known, so the end of the Z move is, and all after it.
    assert_ne!(moves[1].last(), Some(&Path::Unknown));
    assert_eq!(moves[1][0], Path::Unknown);
    assert!(is_known(&moves[2]));
}

#[test]
fn a_tool_change_makes_the_way_unknown_again() {
    let moves = unsure("G0 X5 Y5 Z20\nG1 X9 F100\nT1 M6\nG0 X5 Y5 Z10\n");
    assert!(is_known(&moves[1]));
    assert_eq!(moves[2][0], Path::Unknown);
}

#[test]
fn an_axis_that_does_not_move_or_moves_by_g91_does_not_make_the_way_unknown() {
    // A is never stated, and G91 moves only have the start position to go by.
    let moves = unsure("G91\nG1 X5 Z-3 F100\nG90\nG0 X8 Y3 Z20\nG1 X4 Y3\n");
    assert!(is_known(&moves[0]));
    assert!(is_known(&moves[2]));
}

// order and joins

#[test]
fn ids_start_at_1_and_are_consecutive() {
    let (_, segments) = run(MIXED, START, 1.0);
    assert!(!segments.is_empty());
    for (i, segment) in segments.iter().enumerate() {
        assert_eq!(segment.id as usize, i + 1);
    }
}

#[test]
fn segments_are_in_program_order() {
    let (_, segments) = run(MIXED, START, 1.0);
    for pair in segments.windows(2) {
        let (a, b) = (&pair[0], &pair[1]);
        assert!((a.move_id, a.t0) < (b.move_id, b.t0), "{} then {}", a.id, b.id);
    }
}

#[test]
fn segments_of_a_move_join_exactly() {
    let (program, segments) = run(MIXED, START, 1.0);
    for (_, of_move) in by_move(&program, &segments) {
        for pair in of_move.windows(2) {
            assert_eq!(pair[0].t1, pair[1].t0);
            assert_eq!(ends(pair[0].path)[1], ends(pair[1].path)[0]);
        }
    }
}

#[test]
fn segments_start_and_end_at_the_ends_of_their_move() {
    let (program, segments) = run(MIXED, START, 1.0);
    let moves = by_move(&program, &segments);
    assert_eq!(moves.len(), program.moves.len());
    for (i, of_move) in moves {
        let (first, last) = (of_move[0], of_move[of_move.len() - 1]);
        assert_eq!((first.t0, last.t1), (0.0, 1.0));
        let pose = |at| machine().pose(&stock(), &at);
        assert_pose(ends(first.path)[0], pose(program.moves[i].start));
        assert_pose(ends(last.path)[1], pose(program.moves[i].end));
    }
}

#[test]
fn segments_of_a_move_have_equal_t_spans() {
    let (program, segments) = run(MIXED, START, 1.0);
    for (_, of_move) in by_move(&program, &segments) {
        for segment in &of_move {
            assert_close(segment.t1 - segment.t0, 1.0 / of_move.len() as f64, EPS);
        }
    }
}

#[test]
fn segment_ends_are_the_move_at_t0_and_t1() {
    let (program, segments) = run(MIXED, START, 1.0);
    for (i, of_move) in by_move(&program, &segments) {
        for segment in of_move {
            let pose = |t| machine().pose(&stock(), &program.moves[i].at(t));
            assert_pose(ends(segment.path)[0], pose(segment.t0));
            assert_pose(ends(segment.path)[1], pose(segment.t1));
        }
    }
}

#[test]
fn segments_carry_their_move_line_tool_and_kind() {
    let text = "T2 M6\nG0 X5\nG1 X8 F100\nT3 M6\nG1 X10\n";
    let (program, segments) = run(text, START, 1.0);
    for (i, of_move) in by_move(&program, &segments) {
        let mv = &program.moves[i];
        for segment in of_move {
            assert_eq!(segment.line, mv.line);
            assert_eq!(segment.tool, mv.tool);
            assert_eq!(segment.rapid, mv.motion == Motion::Rapid);
        }
    }
    // 5 mm rapid, then 3 mm and 2 mm of feed.
    let got: Vec<_> = segments.iter().map(|s| (s.line, s.tool, s.rapid)).collect();
    let mut expected = vec![(1, 2, true); 5];
    expected.extend([(2, 2, false); 3]);
    expected.extend([(4, 3, false); 2]);
    assert_eq!(got, expected);
}

// count and length

#[test]
fn no_segment_is_longer_than_the_granularity() {
    for granularity in [0.3, 1.0, 7.0] {
        let (_, segments) = run(MIXED, START, granularity);
        for s in segments {
            assert!(s.length <= granularity + EPS, "segment {} is {}", s.id, s.length);
        }
    }
}

#[test]
fn a_move_is_cut_into_equal_segments_of_its_length() {
    let turn = "G1 A90 F360\n";
    // Name, program, start, segments, length of each and its tolerance.
    let cases = [
        // 3, 4, 5
        ("the XYZ distance of a straight move", "G1 X3 Y4 F100\n", START, 5, 1.0, EPS),
        ("a remainder is shared out", "G1 X10.1 F100\n", START, 11, 10.1 / 11.0, EPS),
        // A point at radius 20 travels 20 * pi / 2 = 31.4 mm.
        ("a turn with the tip on the centerline",
         turn, [10.0, 0.0, 0.0, 0.0], 32, 10.0 * PI / 32.0, EPS),
        // The tip at radius 40 travels 40 * pi / 2 = 62.8 mm.
        ("a turn with the tip beyond the stock radius",
         turn, [10.0, 0.0, 40.0, 0.0], 63, 20.0 * PI / 63.0, 1e-3),
        // Quarter circle of radius 10: 5 pi = 15.7 mm, the chord only 14.1.
        ("an arc is measured along the arc",
         "G3 X0 Y10 I-10 J0 F100\n", [10.0, 0.0, 30.0, 0.0], 16, 5.0 * PI / 16.0, 1e-3),
        // Only 2 pi 0.15 = 0.9425 mm, but no segment turns more than 30 degrees.
        ("a small circle", "G2 I0.15 F100\n", START, 12, 0.3 * PI / 12.0, 1e-3),
    ];
    for (name, text, start, count, length, tolerance) in cases {
        let (_, segments) = run(text, start, 1.0);
        assert_eq!(segments.len(), count, "{name}");
        for s in segments {
            let off = (s.length - length).abs();
            assert!(off <= tolerance, "{name}: got {}, expected {length}", s.length);
        }
    }
}

#[test]
fn float_error_does_not_add_a_segment() {
    for (name, text, granularity, count) in [
        ("exactly n granularities", "G1 X10 F100\n", 1.0, 10),
        // 2.1 / 0.7 = 3.0000000000000004 in f64
        ("float error in the quotient", "G1 X2.1 F100\n", 0.7, 3),
    ] {
        assert_eq!(run(text, START, granularity).1.len(), count, "{name}");
    }
}

#[test]
fn a_zero_length_move_gives_no_segments() {
    let (program, segments) = run("G1 X0 Y0 Z30 F100\nG1 X1\n", START, 1.0);
    assert_eq!(program.moves.len(), 2);
    assert_eq!(segments.len(), 1);
    assert_eq!((segments[0].id, segments[0].move_id), (1, program.moves[1].id));
}

#[test]
fn a_program_without_moves_gives_no_segments() {
    assert!(run("(nothing)\nM3\n", START, 1.0).1.is_empty());
}

#[test]
fn length_is_the_larger_of_tip_travel_and_surface_travel() {
    // The tip moves 10 mm, a point at radius 20 moves 31.4 mm.
    let (_, segments) = run("G1 X20 A90 F100\n", [10.0, 0.0, 0.0, 0.0], 1.0);
    assert_eq!(segments.len(), 32);
}

#[test]
fn a_bad_granularity_is_an_error() {
    let program = program("G1 X10 F100\n", START);
    for granularity in [0.0, -1.0, f64::NAN] {
        let result = split(&program, &machine(), &stock(), granularity, &|| false);
        assert!(result.is_err(), "accepted {granularity}");
    }
}

/// Each of these would take minutes and gigabytes: they are counted and refused
/// first, also when only all moves together are too many.
#[test]
fn a_program_of_absurdly_many_segments_is_refused_at_once() {
    let huge_a = [0.0, 0.0, 10.0, 4294967296.0];
    for (text, start, line) in [
        // Turns A back by twelve million turns.
        ("G1 A0 F600\n", huge_a, 0),
        ("G1 X11000000 F600\n", START, 0),
        ("G1 X6000000 F600\nX0\n", START, 1),
    ] {
        let program = program(text, start);
        let error = split(&program, &machine(), &stock(), 1.0, &|| false).unwrap_err();
        assert_eq!(error.line, Some(line), "{text}");
        assert!(error.message.contains("too many segments"), "{text}: {error}");
    }
}

#[test]
fn segmenting_stops_when_cancelled() {
    for text in ["G1 X100000 F600\n", "G1 A360000 F600\n"] {
        let program = program(text, START);
        let asked = std::cell::Cell::new(0);
        let cancelled = || {
            asked.set(asked.get() + 1);
            asked.get() > 2
        };
        let error = split(&program, &machine(), &stock(), 1.0, &cancelled).unwrap_err();
        assert_eq!(error.message, "cancelled", "{text}");
        assert_eq!(asked.get(), 3, "{text}");
    }
}

// paths

#[test]
fn a_straight_xyz_move_has_straight_paths_between_its_ends() {
    let (program, segments) = run("G1 X10 Z25 F100\n", START, 1.0);
    assert!(!segments.is_empty());
    for s in &segments {
        let Path::Straight { start, end } = s.path else {
            panic!("curved: {s:?}");
        };
        assert_pose(start, exact(&program, s, 0.0));
        assert_pose(end, exact(&program, s, 1.0));
    }
}

#[test]
fn a_move_with_a_held_at_an_angle_is_straight_in_the_stock_frame() {
    let (program, segments) = run("G0 A90\nG1 X10 F100\n", START, 1.0);
    let feed: Vec<_> = segments.iter().filter(|s| s.move_id == program.moves[1].id).collect();
    assert_eq!(feed.len(), 10);
    let Path::Straight { start, end } = feed[0].path else {
        panic!("curved: {:?}", feed[0]);
    };
    // A90 takes (0, 0, 30) to (0, -30, 0).
    assert_pose(start, Pose { tip: [0.0, -30.0, 0.0], axis: [0.0, -1.0, 0.0] });
    assert_pose(end, Pose { tip: [1.0, -30.0, 0.0], axis: [0.0, -1.0, 0.0] });
}

#[test]
fn arcs_and_rotations_have_curved_paths() {
    let cases = [
        "G2 X10 Y0 I5 J0 F100\n",
        "G2 X10 Y0 Z25 I5 J0 F100\n",
        "G1 A90 F360\n",
        "G1 X10 Z25 A45 F100\n",
        "G0 A90\n",
    ];
    for text in cases {
        let (_, segments) = run(text, START, 1.0);
        assert!(!segments.is_empty(), "{text}");
        for s in segments {
            assert!(matches!(s.path, Path::Curved(_)), "{text}: {s:?}");
        }
    }
}

#[test]
fn curved_paths_store_five_exact_poses() {
    let (program, segments) = run(MIXED, START, 1.0);
    let mut curved = 0;
    for s in &segments {
        if let Path::Curved(poses) = s.path {
            curved += 1;
            for (k, pose) in poses.iter().enumerate() {
                assert_pose(*pose, exact(&program, s, k as f64 / 4.0));
            }
        }
    }
    assert!(curved > 0);
}

#[test]
fn path_at_a_quarter_returns_the_stored_pose() {
    let (_, segments) = run(MIXED, START, 1.0);
    for s in &segments {
        if let Path::Curved(poses) = s.path {
            for (k, pose) in poses.iter().enumerate() {
                assert_pose(s.path.at(k as f64 / 4.0), *pose);
            }
        }
    }
}

#[test]
fn path_at_runs_evenly_along_a_straight_path() {
    let pose = |x| Pose { tip: [x, 2.0, 3.0], axis: [0.0, 0.0, 1.0] };
    let path = Path::Straight { start: pose(1.0), end: pose(5.0) };
    for (t, x) in [(0.0, 1.0), (0.25, 2.0), (0.5, 3.0), (1.0, 5.0)] {
        assert_pose(path.at(t), pose(x));
    }
}

#[test]
fn path_at_gives_a_unit_direction_everywhere() {
    // Sections of 10 mm turn far enough for a plain blend to shorten.
    let (_, segments) = run(MIXED, START, 10.0);
    for s in &segments {
        for i in 0..=64 {
            let [x, y, z] = s.path.at(i as f64 / 64.0).axis;
            assert_close((x * x + y * y + z * z).sqrt(), 1.0, EPS);
        }
    }
}

#[test]
fn fitted_curves_follow_the_exact_path() {
    // 0.005 mm is a twentieth of a 0.1 mm voxel. The direction is allowed to move
    // a point 50 mm up the cutter by the same amount.
    for (name, text, start) in [
        ("an arc", "G2 X0 Y0 I10 J0 F100\n", START),
        ("a tight arc", "G2 X0 Y0 I1 J0 F100\n", START),
        ("a turn at a large radius", "G1 A360 F360\n", [0.0, 0.0, 100.0, 0.0]),
        ("a turn on the centerline", "G1 A360 F360\n", [10.0, 0.0, 0.0, 0.0]),
        ("a spiral", "G1 X20 Y5 Z5 A720 F100\n", START),
    ] {
        let (program, segments) = run(text, start, 1.0);
        assert!(!segments.is_empty(), "{name}");
        for s in &segments {
            for i in 0..=40 {
                let u = i as f64 / 40.0;
                let (got, want) = (s.path.at(u), exact(&program, s, u));
                let tip = distance(got.tip, want.tip);
                let axis = distance(got.axis, want.axis);
                assert!(tip < 0.005, "{name}: segment {} at {u}: tip off by {tip}", s.id);
                assert!(axis < 1e-4, "{name}: segment {} at {u}: axis off by {axis}", s.id);
            }
        }
    }
}

// minutes

/// A curve through 5 poses only follows a turn that is not too large.
#[test]
fn long_segments_follow_the_exact_path_too() {
    for text in ["G1 X-9 Y5 Z22 A720 F600", "G1 A270 F600", "G2 X0 Y0 I60 J0 F600"] {
        let (program, segments) = run(text, [0.0, 0.0, 30.0, 0.0], 1000.0);
        for segment in &segments {
            for step in 0..=40 {
                let u = f64::from(step) / 40.0;
                let off = distance(segment.path.at(u).tip, exact(&program, segment, u).tip);
                assert!(off < 1e-3, "{text}: {off} mm off");
            }
        }
    }
}

fn total_minutes(segments: &[Segment]) -> f64 {
    segments.iter().map(|s| s.minutes).sum()
}

#[track_caller]
fn assert_shared_evenly(name: &str, segments: &[Segment], total: f64) {
    assert!(!segments.is_empty(), "{name}");
    let sum = total_minutes(segments);
    assert!((sum - total).abs() <= EPS, "{name}: {sum} min in all, expected {total}");
    let share = total / segments.len() as f64;
    for s in segments {
        assert!((s.minutes - share).abs() <= EPS, "{name}: {} min, expected {share}", s.minutes);
    }
}

#[test]
fn minutes_follow_the_turn_length_rule_of_the_whole_move() {
    // r = 20 at the end point: 360 degrees * (40 pi + 30) / 360 / 100. The
    // radius at the end of each segment must not be used.
    let mut machine = machine();
    machine.rotary.as_mut().unwrap().feed_rule =
        FeedRule::TurnLength { extra: 30.0, min_radius: 1.0, rotary_only_max: 360.0 };
    let start = [0.0, 0.0, 5.0, 0.0];
    let (_, segments) = run_on(&machine, "G1 Z20 A360 F100\n", start, 1.0);
    assert_shared_evenly("turn length rule", &segments, (40.0 * PI + 30.0) / 100.0);
}

#[test]
fn minutes_of_a_move_are_shared_evenly_by_its_segments() {
    for (name, text, total) in [
        ("a rotary only move", "G1 A360 F360\n", 1.0),
        // 200 / 1000
        ("a rapid takes the time of the slowest axis", "G0 X200\n", 0.2),
        // 100 mm at 1000 mm/min, not at F5000
        ("a move faster than an axis is slowed", "G1 X100 F5000\n", 0.1),
        ("an arc within the limits: length over feed", "G2 X0 Y0 I10 J0 F100\n", 20.0 * PI / 100.0),
    ] {
        let (_, segments) = run(text, START, 1.0);
        assert_shared_evenly(name, &segments, total);
    }
}

#[test]
fn an_arc_faster_than_an_axis_is_slowed_segment_by_segment() {
    // A full circle ends where it starts, so only the segments show the limit.
    // An eighth of it is slow at its start and faster at its end. The integral
    // of max(|cos|, |sin|) around the circle is 4 sqrt 2.
    let eighth = "G2 X2.928932 Y7.071068 I10 J0 F100000\n";
    let whole = 40.0 * 2.0_f64.sqrt();
    for (text, travel) in [("G2 X0 Y0 I10 J0 F100000\n", whole), (eighth, whole / 8.0)] {
        let (program, segments) = run(text, START, 1.0);
        for s in &segments {
            let [start, end] = [s.t0, s.t1].map(|t| program.moves[0].at(t));
            let slowest = (end[0] - start[0]).abs().max((end[1] - start[1]).abs()) / 1000.0;
            assert_close(s.minutes, slowest, EPS);
        }
        assert_close(total_minutes(&segments), travel / 1000.0, 1e-4);
    }
}

#[test]
fn an_a_word_on_a_machine_without_an_a_axis_is_an_error() {
    let machine = Machine { rotary: None, ..machine() };
    // Also where it moves nothing, or is not a move at all.
    for line in ["G0 A90", "G91 G0 A0", "G28 A0"] {
        let text = format!("G0 X1 (A)\n{line}\n");
        let program = parse(&text, START, &machine.dialect).unwrap();
        let error = split(&program, &machine, &stock(), 1.0, &|| false).unwrap_err();
        assert_eq!(error.line, Some(1), "{line}");
        assert!(error.message.contains("no A axis"), "{error}");
    }
}

// ---------------------------------------------------------------- inverse time feed

#[test]
fn the_segments_of_an_inverse_time_move_share_its_minutes() {
    let cases = [
        "G93\nG1 X10 F4\n",
        "G93\nG1 X10 A90 F4\n",
        "G93\nG2 X10 Y0 I5 J0 F4\n",
        "G93\nG3 X0 I5 A45 F4\n",
        "G93\nG1 A180 F4\n",
    ];
    for text in cases {
        let (_, segments) = run(text, START, 1.0);
        assert!(segments.len() > 1, "{text}");
        let total: f64 = segments.iter().map(|s| s.minutes).sum();
        assert_close(total, 0.25, 1e-9);
        for s in &segments {
            assert_close(s.minutes, 0.25 * (s.t1 - s.t0), 1e-9);
        }
    }
}

#[test]
fn an_axis_limit_holds_back_each_segment_of_an_inverse_time_move() {
    // 100 mm at 1000 mm/min takes 0.1 min, not 0.001.
    let (_, segments) = run("G93\nG1 X100 F1000\n", START, 1.0);
    assert_close(segments.iter().map(|s| s.minutes).sum(), 0.1, 1e-9);
    // The half circle moves Y unevenly: the limits count segment by segment.
    let (_, segments) = run("G93\nG2 X200 Y0 I100 J0 F1e0\n".replace("1e0", "100000").as_str(), START, 1.0);
    let total: f64 = segments.iter().map(|s| s.minutes).sum();
    assert!(total > 0.2, "{total}");
    for s in &segments {
        assert!(s.minutes > 0.0 && s.minutes <= s.length / 1000.0 * 1.001, "{}", s.minutes);
    }
}
