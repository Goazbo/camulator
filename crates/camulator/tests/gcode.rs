//! Tests for the gcode module, written from clarified_architecture.txt
//! section 5.

mod common;

use std::f64::consts::PI;
use std::path::Path;

use camulator::gcode::{
    parse, ControllerState, LineContent, Motion, Move, Plane, Program, Warning,
};
use camulator::geom::Axes;
use camulator::machine::{Dialect, Feed};
use common::{seeded, Random, ZERO};

/// A start position with a different value on every axis.
const START: Axes = [1.0, 2.0, 3.0, 4.0];
/// sin 45 degrees = cos 45 degrees
const S: f64 = std::f64::consts::FRAC_1_SQRT_2;

#[test]
fn a_warning_is_shown_with_its_line_counted_from_1() {
    let warning = |line| Warning { line, message: "odd".to_string() };
    assert_eq!(warning(Some(11)).to_string(), "line 12: odd");
    assert_eq!(warning(None).to_string(), "odd");
}

// ---------------------------------------------------------------- helpers

fn parse_with(text: &str, start: Axes, dialect: &Dialect) -> Program {
    parse(text, start, dialect).unwrap_or_else(|e| panic!("{e} in {text:?}"))
}

fn run_from(text: &str, start: Axes) -> Program {
    parse_with(text, start, &Dialect::default())
}

fn run(text: &str) -> Program {
    run_from(text, ZERO)
}

/// The line (counted from 0) that the error for this text points at.
fn error_line(text: &str) -> u32 {
    let error = match parse(text, ZERO, &Dialect::default()) {
        Ok(_) => panic!("accepted: {text:?}"),
        Err(e) => e,
    };
    assert!(!error.message.is_empty(), "no message for {text:?}");
    error
        .line
        .unwrap_or_else(|| panic!("no line for {text:?}: {}", error.message))
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-6
}

#[track_caller]
fn assert_close(actual: &[f64], expected: &[f64]) {
    let same = actual.len() == expected.len()
        && actual.iter().zip(expected).all(|(a, b)| close(*a, *b));
    assert!(same, "got {actual:?}, expected {expected:?}");
}

/// The F of a move in G94.
#[track_caller]
fn speed(m: &Move) -> f64 {
    match m.feed {
        Some(Feed::Speed(speed)) => speed,
        other => panic!("not a speed: {other:?}"),
    }
}

fn last_move(p: &Program) -> &Move {
    p.moves.last().expect("no moves")
}

/// The content of the last line.
fn content(text: &str) -> LineContent {
    run(text).lines.last().expect("no lines").content
}

fn state(p: &Program) -> &ControllerState {
    &p.lines.last().expect("no lines").state_after
}

fn position(p: &Program) -> [Option<f64>; 4] {
    state(p).position
}

/// (plane, center, sweep) of an arc move.
fn arc(m: &Move) -> (Plane, [f64; 3], f64) {
    match m.motion {
        Motion::Arc {
            plane,
            center,
            sweep,
        } => (plane, center, sweep),
        other => panic!("not an arc: {other:?}"),
    }
}

fn axes(x: f64, y: f64, z: f64) -> Axes {
    [x, y, z, 0.0]
}

/// The text of all lines, one after the other.
fn joined(p: &Program) -> String {
    p.lines.iter().map(|l| l.text.as_str()).collect()
}

/// A controller that knows a command to drop whole turns.
fn drop_turns_dialect(command: &str) -> Dialect {
    Dialect { drop_turns: Some(command.to_string()), ..Dialect::default() }
}

/// The letters of the axes that are set, in the order XYZA.
fn letters(flags: [bool; 4]) -> String {
    "XYZA".chars().zip(flags).filter(|(_, set)| *set).map(|(letter, _)| letter).collect()
}

// ---------------------------------------------------------------- lines and text

#[test]
fn joining_the_lines_gives_the_input() {
    for (name, text) in [
        ("LF", "G21\nG0 X1 Y2\n\nM30\n"),
        ("CRLF", "G21\r\nG0 X1 Y2\r\n\r\nM30\r\n"),
        ("mixed line endings", "G21\r\nG0 X1\n  g0   y2  \r\n\t\nM5\n"),
        ("no final newline, LF", "G0 X1\nG0 X2"),
        ("no final newline, CRLF", "G0 X1\r\nG0 X2"),
        ("non-ASCII comments", "(fräser Ø6 — 刀)\nG0 X1 ; µm ✓\r\n(é)"),
    ] {
        assert_eq!(joined(&run(text)), text, "{name}");
    }
}

#[test]
fn empty_input_has_no_lines_moves_or_warnings() {
    let p = run("");
    assert!(p.lines.is_empty());
    assert!(p.moves.is_empty());
    assert!(p.warnings.is_empty());
}

#[test]
fn each_line_keeps_its_own_ending_and_is_numbered_from_zero() {
    let p = run("G0 X1\r\n\nG0 X2");
    let lines: Vec<(u32, &str)> = p.lines.iter().map(|l| (l.id, l.text.as_str())).collect();
    assert_eq!(lines, [(0, "G0 X1\r\n"), (1, "\n"), (2, "G0 X2")]);
}

#[test]
fn every_test_data_file_parses_and_joins_back() {
    /// `read` gets the names of the files that were read.
    fn visit(dir: &Path, read: &mut Vec<String>) {
        let Ok(entries) = std::fs::read_dir(dir) else {
            return; // the directory may be absent
        };
        for entry in entries {
            let path = entry.unwrap().path();
            if path.is_dir() {
                visit(&path, read);
                continue;
            }
            // The directory also holds licenses and scripts.
            let extension = path.extension().and_then(|e| e.to_str()).unwrap_or("");
            let gcode = ["nc", "ngc", "gcode", "gc", "tap", "cnc"];
            if !gcode.contains(&extension.to_ascii_lowercase().as_str()) {
                continue;
            }
            let text = std::fs::read_to_string(&path).unwrap();
            let p = parse(&text, ZERO, &Dialect::default())
                .unwrap_or_else(|e| panic!("{}: {e}", path.display()));
            assert!(joined(&p) == text, "{} changed", path.display());
            read.push(path.file_name().unwrap().to_string_lossy().into_owned());
        }
    }
    let mut read = Vec::new();
    visit(&Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data"), &mut read);
    // The generated files are committed, the others need not be there.
    assert!(read.iter().any(|name| name.starts_with("gen_")), "{read:?}");
}

// ---------------------------------------------------------------- decoding

#[test]
fn g0_is_a_rapid_without_feed() {
    let p = run("F100\nG0 X1 Y2 Z3\n");
    let m = last_move(&p);
    assert_eq!(m.motion, Motion::Rapid);
    assert_eq!(m.feed, None);
    assert_eq!((m.start, m.end), (ZERO, axes(1.0, 2.0, 3.0)));
    assert_eq!(m.line, 1);
}

#[test]
fn g1_is_linear_with_the_feed() {
    let p = run("G1 X1 F250\n");
    let m = last_move(&p);
    assert_eq!(m.motion, Motion::Linear);
    assert_eq!(m.feed, Some(Feed::Speed(250.0)));
    // Slow, but not zero.
    assert_eq!(last_move(&run("G1 X1 F0.5\n")).feed, Some(Feed::Speed(0.5)));
}

#[test]
fn a_bare_axis_word_repeats_the_last_motion() {
    let p = run("G1 X10 F100\nX20\nG0 X30\nX40\n");
    let motions: Vec<Motion> = p.moves.iter().map(|m| m.motion).collect();
    use Motion::{Linear, Rapid};
    assert_eq!(motions, [Linear, Linear, Rapid, Rapid]);
    assert_eq!(p.moves[1].end, axes(20.0, 0.0, 0.0));
    assert_eq!(p.moves[1].feed, Some(Feed::Speed(100.0)));
}

#[test]
fn each_move_starts_where_the_last_one_ended() {
    let p = run_from("G0 X10\nG0 Y20\n", START);
    assert_eq!(p.moves[0].start, START);
    assert_eq!(p.moves[0].end, [10.0, 2.0, 3.0, 4.0]);
    assert_eq!(p.moves[1].start, p.moves[0].end);
    assert_eq!(p.moves[1].end, [10.0, 20.0, 3.0, 4.0]);
}

#[test]
fn move_lines_and_moves_refer_to_each_other() {
    let p = run("(a)\nG0 X1\nM5\nG0 X2\n");
    assert_eq!(p.moves.len(), 2);
    for (m, line) in p.moves.iter().zip([1, 3]) {
        assert_eq!(m.line, line);
        let expected = LineContent::Move {
            id: m.id,
            has_other_commands: false,
        };
        assert_eq!(p.lines[line as usize].content, expected);
    }
    assert!(p.moves[0].id < p.moves[1].id);
}

#[test]
fn a_line_with_axis_words_is_a_move_even_when_it_goes_nowhere() {
    let p = run_from("G0 X1 Y2\n", START);
    assert_eq!(p.moves.len(), 1);
    assert_eq!(p.moves[0].start, p.moves[0].end);
}

#[test]
fn g91_adds_to_the_position_and_g90_returns_to_absolute() {
    let p = run_from("G91\nG0 X10 A-4\nG0 X10\nG90\nG0 X10\n", START);
    let x: Vec<f64> = p.moves.iter().map(|m| m.end[0]).collect();
    assert_eq!(x, [11.0, 21.0, 10.0]); // 1+10, 11+10, 10
    assert_eq!(p.moves[0].end[3], 0.0); // 4-4
    assert_eq!(p.moves[2].start, p.moves[1].end);
}

#[test]
fn a_words_set_the_rotary_axis() {
    let p = run("G0 A90\n");
    assert_eq!(last_move(&p).end, [0.0, 0.0, 0.0, 90.0]);
}

#[test]
fn b_and_c_words_are_refused() {
    for line in ["G0 B1", "G1 X1 C0 F10", "G92 B0", "G28 C0"] {
        let error = parse(&format!("G0 X1\n{line}\n"), ZERO, &Dialect::default()).unwrap_err();
        assert_eq!(error.line, Some(1), "{line}");
        assert!(error.message.contains("only rotary axis is A"), "{error}");
    }
}

#[test]
fn inches_convert_lengths_and_feed_but_not_rotary_words() {
    let p = run("G20\nG1 X1 Y-2 Z0.5 A90 F10\n");
    let m = last_move(&p);
    // 1 in = 25.4 mm
    assert_close(&m.end, &[25.4, -50.8, 12.7, 90.0]);
    assert_close(&[speed(m)], &[254.0]);
    assert!(state(&p).inches);
    assert_close(&[state(&p).feed.unwrap()], &[254.0]);
}

#[test]
fn g21_returns_to_mm() {
    let p = run("G20\nG0 X1\nG21\nG1 X1 F10\n");
    assert_close(&last_move(&p).end, &axes(1.0, 0.0, 0.0));
    assert_eq!(last_move(&p).feed, Some(Feed::Speed(10.0)));
    assert!(!state(&p).inches);
}

#[test]
fn a_feed_set_in_mm_is_not_converted_by_a_later_g20() {
    let p = run("F100\nG20\nG1 X1\n");
    assert_eq!(last_move(&p).feed, Some(Feed::Speed(100.0)));
}

#[test]
fn the_start_position_is_in_mm_also_in_an_inch_program() {
    let start = axes(10.0, 20.0, 0.0);
    let p = run_from("G20\nG91\nG0 X1\n", start);
    assert_eq!(last_move(&p).start, start);
    assert_close(&last_move(&p).end, &axes(35.4, 20.0, 0.0)); // 10 + 25.4
}

#[test]
fn words_can_be_written_in_many_ways() {
    let cases = [
        "G1 X10 Y5 F100",
        "g1 x10 y5 f100",
        "G1X10Y5F100",
        "G01 X010.000 Y05 F0100",
        "g01x+10y5.f100.0",
        "N10 G1 X10 Y5 F100",
        "n0010g1x10y5f100",
        "G1 (to) X10 (ten) Y5 F100",
        "(G92 X1) G1 X10 Y5 F100",
        "G1 X10 Y5 F100 ; G92 X1",
        "G1 X10 Y5 F100;X99",
    ];
    for text in cases {
        let p = run(text);
        assert_eq!(p.moves.len(), 1, "{text}");
        let m = last_move(&p);
        assert_eq!(m.motion, Motion::Linear, "{text}");
        assert_eq!(m.end, axes(10.0, 5.0, 0.0), "{text}");
        assert_eq!(m.feed, Some(Feed::Speed(100.0)), "{text}");
    }
}

#[test]
fn numbers_may_omit_the_leading_zero() {
    let p = run("G0 X.5 Y-.25\n");
    assert_eq!(last_move(&p).end, axes(0.5, -0.25, 0.0));
}

#[test]
fn each_move_carries_the_loaded_tool_and_current_feed() {
    let p = run("T3\nG1 X1 F10\nM6\nG1 X2\nT4\nG1 X3 F20\nM6\nG1 X4\n");
    let got: Vec<(u32, Option<f64>)> = p.moves.iter().map(|m| (m.tool, m.feed.map(|_| speed(m)))).collect();
    let expected = [
        (0, Some(10.0)),
        (3, Some(10.0)),
        (3, Some(20.0)),
        (4, Some(20.0)),
    ];
    assert_eq!(got, expected);
}

// ---------------------------------------------------------------- arcs
//
// Each plane has in-plane axes (u, v) and a normal w, ordered so that +90
// degrees about +w (right-hand rule) turns +u into +v:
//   G17: about +Z, X -> Y.  u = X, v = Y, w = Z.
//   G18: about +Y, Z -> X (not X -> Z).  u = Z, v = X, w = Y.
//   G19: about +X, Y -> Z.  u = Y, v = Z, w = X.
// G3 is counterclockwise seen from +w (positive sweep), G2 clockwise.

struct PlaneCase {
    plane: Plane,
    select: &'static str,
    /// Axis indices of u, v, w.
    index: [usize; 3],
    /// Axis letters of u and v.
    axis: [char; 2],
    /// Center offset letters along u and v.
    offset: [char; 2],
}

const PLANES: [PlaneCase; 3] = [
    PlaneCase {
        plane: Plane::XY,
        select: "G17",
        index: [0, 1, 2],
        axis: ['X', 'Y'],
        offset: ['I', 'J'],
    },
    PlaneCase {
        plane: Plane::ZX,
        select: "G18",
        index: [2, 0, 1],
        axis: ['Z', 'X'],
        offset: ['K', 'I'],
    },
    PlaneCase {
        plane: Plane::YZ,
        select: "G19",
        index: [1, 2, 0],
        axis: ['Y', 'Z'],
        offset: ['J', 'K'],
    },
];

impl PlaneCase {
    fn point(&self, u: f64, v: f64, w: f64) -> Axes {
        let mut p = ZERO;
        p[self.index[0]] = u;
        p[self.index[1]] = v;
        p[self.index[2]] = w;
        p
    }

    /// An arc from (10, 0) around (0, 0) to (0, 10), at w = 5.
    fn quarter(&self, code: &str) -> Program {
        let [u, v] = self.axis;
        let i = self.offset[0];
        let text = format!("{} F100\n{code} {u}0 {v}10 {i}-10\n", self.select);
        run_from(&text, self.point(10.0, 0.0, 5.0))
    }
}

/// Checks center, sweep, at(0), at(0.5), at(1) and path length.
#[track_caller]
fn assert_arc(m: &Move, center: [f64; 3], sweep: f64, mid: Axes, end: Axes) {
    assert_center_sweep(m, center, sweep);
    assert_close(&m.end, &end);
    assert_close(&m.at(0.0), &m.start);
    assert_close(&m.at(0.5), &mid);
    assert_close(&m.at(1.0), &end);
}

#[track_caller]
fn assert_center_sweep(m: &Move, center: [f64; 3], sweep: f64) {
    let (_, got_center, got_sweep) = arc(m);
    assert_close(&got_center, &center);
    assert_close(&[got_sweep], &[sweep]);
}

fn xyz(a: Axes) -> [f64; 3] {
    [a[0], a[1], a[2]]
}

#[test]
fn g3_turns_a_quarter_counterclockwise_in_every_plane() {
    for c in &PLANES {
        let p = c.quarter("G3");
        let m = last_move(&p);
        assert_eq!(arc(m).0, c.plane);
        // from 0 to +90 degrees; midpoint at +45
        assert_arc(
            m,
            xyz(c.point(0.0, 0.0, 5.0)),
            90.0,
            c.point(10.0 * S, 10.0 * S, 5.0),
            c.point(0.0, 10.0, 5.0),
        );
        assert_close(&[m.path_mm()], &[5.0 * PI]); // 2*pi*10 / 4
        assert_eq!(m.feed, Some(Feed::Speed(100.0)));
    }
}

#[test]
fn g2_turns_three_quarters_clockwise_in_every_plane() {
    for c in &PLANES {
        let p = c.quarter("G2");
        let m = last_move(&p);
        assert_eq!(arc(m).0, c.plane);
        // from 0 down to -270 degrees; midpoint at -135
        assert_arc(
            m,
            xyz(c.point(0.0, 0.0, 5.0)),
            -270.0,
            c.point(-10.0 * S, -10.0 * S, 5.0),
            c.point(0.0, 10.0, 5.0),
        );
        assert_close(&[m.path_mm()], &[15.0 * PI]); // 2*pi*10 * 3/4
    }
}

#[test]
fn g18_g2_from_plus_x_to_plus_z_is_a_quarter_turn() {
    // About +Y, Z turns into X, so X -> Z is the negative (G2) direction.
    let p = run_from("G18 F100\nG2 X0 Z10 I-10\n", axes(10.0, 0.0, 0.0));
    assert_eq!(arc(last_move(&p)).0, Plane::ZX);
    assert_center_sweep(last_move(&p), [0.0, 0.0, 0.0], -90.0);
    assert_close(&last_move(&p).at(0.5), &axes(10.0 * S, 0.0, 10.0 * S));
}

#[test]
fn a_full_circle_ends_where_it_starts_in_every_plane() {
    for c in &PLANES {
        for (code, sweep) in [("G2", -360.0), ("G3", 360.0)] {
            let [u, v] = c.axis;
            let i = c.offset[0];
            let text = format!("{} F100\n{code} {u}10 {v}0 {i}-10\n", c.select);
            let start = c.point(10.0, 0.0, 5.0);
            let p = run_from(&text, start);
            let m = last_move(&p);
            let center = xyz(c.point(0.0, 0.0, 5.0));
            // halfway round is the opposite point
            assert_arc(m, center, sweep, c.point(-10.0, 0.0, 5.0), start);
            assert_close(&[m.path_mm()], &[20.0 * PI]);
        }
    }
}

#[test]
fn an_arc_with_only_center_offsets_is_a_full_circle() {
    let p = run_from("F100\nG3 I-10\n", axes(10.0, 0.0, 0.0));
    assert_eq!(p.moves.len(), 1);
    assert_close(&[arc(last_move(&p)).2], &[360.0]);
}

#[test]
fn a_helix_moves_the_third_axis_linearly_in_every_plane() {
    for c in &PLANES {
        let [u, v] = c.axis;
        let w = ['X', 'Y', 'Z'][c.index[2]];
        let i = c.offset[0];
        let text = format!("{} F100\nG3 {u}0 {v}10 {w}9 {i}-10\n", c.select);
        let p = run_from(&text, c.point(10.0, 0.0, 5.0));
        let m = last_move(&p);
        let (_, center, sweep) = arc(m);
        // Only the in-plane part of a helix center is specified.
        assert_close(&[center[c.index[0]], center[c.index[1]]], &[0.0, 0.0]);
        assert_close(&[sweep], &[90.0]);
        assert_close(&m.at(0.5), &c.point(10.0 * S, 10.0 * S, 7.0));
        assert_close(&m.at(1.0), &c.point(0.0, 10.0, 9.0));
        // hypot of the arc 5*pi and the rise 4
        assert_close(&[m.path_mm()], &[(5.0 * PI).hypot(4.0)]);
    }
}

#[test]
fn a_rotary_word_turns_linearly_along_an_arc() {
    let p = run_from("F100\nG3 X0 Y10 I-10 A90\n", axes(10.0, 0.0, 0.0));
    let m = last_move(&p);
    assert_close(&m.at(0.5), &[10.0 * S, 10.0 * S, 0.0, 45.0]);
    assert_close(&m.at(1.0), &[0.0, 10.0, 0.0, 90.0]);
    assert_close(&[m.path_mm()], &[5.0 * PI]); // XYZ only
}

#[test]
fn center_offsets_along_both_axes_are_from_the_start() {
    // start (10,0), offsets (-6,8): center (4,8), radius 10.
    // Opposite point of the start is (-2,16): a half turn.
    let p = run_from("F100\nG3 X-2 Y16 I-6 J8\n", axes(10.0, 0.0, 0.0));
    let (_, center, sweep) = arc(last_move(&p));
    assert_close(&center, &[4.0, 8.0, 0.0]);
    assert_close(&[sweep.abs()], &[180.0]);
}

#[test]
fn g91_arc_end_is_relative_and_offsets_stay_from_the_start() {
    let p = run_from("F100\nG91\nG3 X-10 Y10 I-10\n", axes(10.0, 0.0, 0.0));
    let m = last_move(&p);
    assert_close(&m.end, &axes(0.0, 10.0, 0.0));
    assert_center_sweep(m, [0.0, 0.0, 0.0], 90.0);
}

#[test]
fn arc_offsets_and_radius_in_inches_are_converted() {
    for text in ["G20 F10\nG3 X0 Y1 I-1\n", "G20 F10\nG3 X0 Y1 R1\n"] {
        let p = run_from(text, axes(25.4, 0.0, 0.0));
        let m = last_move(&p);
        assert_close(&m.end, &axes(0.0, 25.4, 0.0));
        assert_center_sweep(m, [0.0, 0.0, 0.0], 90.0);
    }
}

#[test]
fn r_sign_picks_the_short_or_long_arc_in_every_plane() {
    // From (10,0) to (0,10) with radius 10 the center is (0,0) or (10,10).
    let cases = [
        ("G3", 10, 0.0, 90.0),
        ("G2", 10, 10.0, -90.0),
        ("G3", -10, 10.0, 270.0),
        ("G2", -10, 0.0, -270.0),
    ];
    for c in &PLANES {
        for (code, r, center, sweep) in cases {
            let [u, v] = c.axis;
            let text = format!("{} F100\n{code} {u}0 {v}10 R{r}\n", c.select);
            let p = run_from(&text, c.point(10.0, 0.0, 5.0));
            let m = last_move(&p);
            // Midpoint: radius 10 from the center at half the sweep.
            let from: f64 = if center == 0.0 { 0.0 } else { -90.0 };
            let angle = (from + sweep / 2.0).to_radians();
            let mid = c.point(
                center + 10.0 * angle.cos(),
                center + 10.0 * angle.sin(),
                5.0,
            );
            assert_eq!(arc(m).0, c.plane, "{text}");
            assert_arc(
                m,
                xyz(c.point(center, center, 5.0)),
                sweep,
                mid,
                c.point(0.0, 10.0, 5.0),
            );
            // length = radius * angle
            assert_close(&[m.path_mm()], &[10.0 * f64::to_radians(sweep).abs()]);
        }
    }
}

#[test]
fn an_r_arc_of_exactly_half_a_turn_follows_its_direction() {
    // center (10,0); G2 goes from 180 degrees over +Y, G3 under
    for (code, sweep, mid_y) in [("G2", -180.0, 10.0), ("G3", 180.0, -10.0)] {
        let p = run(&format!("F100\n{code} X20 R10\n"));
        assert_arc(
            last_move(&p),
            [10.0, 0.0, 0.0],
            sweep,
            axes(10.0, mid_y, 0.0),
            axes(20.0, 0.0, 0.0),
        );
    }
}

#[test]
fn a_bare_line_after_an_arc_is_another_arc() {
    let p = run_from(
        "F100\nG3 X0 Y10 I-10\nX-10 Y0 J-10\n",
        axes(10.0, 0.0, 0.0),
    );
    assert_eq!(state(&p).motion, Some(3));
    assert_center_sweep(last_move(&p), [0.0, 0.0, 0.0], 90.0);
}

#[test]
fn radii_differing_by_at_most_0_05_mm_are_accepted() {
    // start radius 10, end radius 10.04
    run_from("F100\nG3 X0 Y10.04 I-10\n", axes(10.0, 0.0, 0.0));
    // Exactly 0.05, which comes out a hair more in f64.
    run_from("F100\nG3 X0 Y10.05 I-10\n", axes(10.0, 0.0, 0.0));
    // inches: 0.001 in = 0.0254 mm
    run_from("G20 F10\nG3 X0 Y1.001 I-1\n", axes(25.4, 0.0, 0.0));
}

#[test]
fn a_linear_move_interpolates_all_axes() {
    let p = run("G0 X10 Y-20 Z30 A40\n");
    assert_close(
        &last_move(&p).at(0.25),
        &[2.5, -5.0, 7.5, 10.0],
    );
    assert_close(&last_move(&p).at(0.0), &ZERO);
    assert_close(&last_move(&p).at(1.0), &last_move(&p).end);
}

#[test]
fn path_length_counts_xyz_only() {
    // sqrt(3^2 + 4^2 + 12^2) = 13
    assert_close(&[last_move(&run("G0 X3 Y4 Z12 A90\n")).path_mm()], &[13.0]);
    assert_close(&[last_move(&run("G0 A90\n")).path_mm()], &[0.0]);
}

// ---------------------------------------------------------------- line content

fn assert_move_flag(line: &str, expected: bool) {
    // A first line that provides the feed.
    let text = format!("F100\n{line}\n");
    match content(&text) {
        LineContent::Move {
            has_other_commands, ..
        } => assert_eq!(has_other_commands, expected, "{line}"),
        other => panic!("{line}: not a move but {other:?}"),
    }
}

#[test]
fn a_move_with_another_command_is_flagged() {
    for line in [
        "G1 X10 M5",
        "M3 G0 X1",
        "G1 X10 M8",
        "G1 X10 S12000",
        "T2 G0 X1",
        "G0 X1 M30",
        "G54 G0 X1",
        "G0 G43 H1 Z5",
        "G40 G0 X1",
        "G49 G0 X1",
        "G80 G0 X1",
    ] {
        assert_move_flag(line, true);
    }
}

#[test]
fn comments_line_numbers_feed_and_modes_do_not_flag_a_move() {
    for line in [
        "G1 X10",
        "G1 X10 (M5)",
        "G1 X10 ; M5",
        "N10 G1 X10",
        "G1 X10 F200",
        "G90 G21 G17 G0 X10",
        "G91 G1 X10",
        "G20 G1 X1",
        "G18 G0 X1",
        "G94 G1 X1",
        "G93 G1 X1 F2",
    ] {
        assert_move_flag(line, false);
    }
}

fn assert_contents(lines: &[&str], expected: LineContent) {
    for line in lines {
        assert_eq!(content(&format!("{line}\n")), expected, "{line:?}");
    }
}

#[test]
fn comments_blank_lines_and_line_numbers_are_passive() {
    assert_contents(
        &[
            "",
            "   ",
            "\t",
            "(comment)",
            "; comment",
            "(a) ; b",
            "(G92 X0 #1 [2])",
            "; G81 #",
            "N10",
            "N20 (note)",
        ],
        LineContent::Passive,
    );
}

#[test]
fn lines_that_only_set_modes_or_feed_are_mode_only() {
    assert_contents(
        &[
            "G90",
            "G91",
            "G20",
            "G21",
            "G17",
            "G18",
            "G19",
            "F500",
            "G0",
            "G1",
            "G1 F300",
            "G90 G21",
            "N10 G90 (abs)",
        ],
        LineContent::ModeOnly,
    );
}

#[test]
fn other_commands_without_axis_words_are_barriers() {
    assert_contents(
        &[
            "G15", "G50", "G61", "G61.1", "G64 P0.01", "G69", "G97", "G98", "G99", "M1", "M7", "M10",
            "M48", "M49", "M0", "M3", "M3 S12000", "M5", "M6", "M8", "M9", "M30", "M2", "S12000", "T1",
            "T1 M6", "G4 P1", "G54", "G40", "G43 H1", "G49", "G80", "G91.1", "O1000",
            "%", "G90 M3",
        ],
        LineContent::Barrier,
    );
}

#[test]
fn a_barrier_does_not_add_a_move() {
    let p = run("%\nO1000\nM3 S100\nG4 P1\n%\n");
    assert!(p.moves.is_empty());
}

#[test]
fn an_unknown_m_code_is_a_barrier_with_a_warning() {
    let p = run("G21\nM331 S3\n");
    assert_eq!(p.lines[1].content, LineContent::Barrier);
    assert_eq!(p.warnings.len(), 1);
    assert_eq!(p.warnings[0].line, Some(1));
    assert!(p.warnings[0].message.contains("M331"));
}

#[test]
fn codes_that_can_change_what_later_lines_mean_are_refused() {
    // Offsets, polar, rotation, scaling, units, cutting cycles, saved modes,
    // a tool without M6, probing, and what nobody has heard of.
    assert_refused(&[
        "G59.1", "G54.1 P1", "G43.1 Z1", "G43.4 H1", "G16", "G51 P2", "G68 R45", "G70", "G71",
        "G7", "G12 I10", "G5.5", "G28.1", "G96 S100", "G123", "M61 Q2", "M70", "M71", "M72", "M73",
        "M99", "M495 X0 Y0", "M331 Z1",
    ]);
}

#[test]
fn words_for_other_axes_are_refused() {
    assert_refused(&["G1 U1 F10", "G1 V1 F10", "G1 W-7 F10", "G1 E1 F10"]);
}

#[test]
fn every_line_after_m2_or_m30_is_a_barrier() {
    for end in ["M2", "M02", "M30"] {
        let text = format!("G0 X1\n{end}\nG0 X99\n(c)\n\nG90\nG92 X0\n#1=2\n");
        let p = run(&text);
        assert_eq!(p.moves.len(), 1, "{end}");
        for line in &p.lines[1..] {
            assert_eq!(line.content, LineContent::Barrier, "{end}: {:?}", line.text);
        }
        assert_eq!(position(&p)[0], Some(1.0), "{end}");
    }
}

#[test]
fn a_move_on_the_m30_line_still_moves_and_ends_the_program() {
    let p = run("G0 X1 M30\nG0 X2\n");
    assert_eq!(p.moves.len(), 1);
    assert_eq!(p.lines[1].content, LineContent::Barrier);
}

// ---------------------------------------------------------------- controller state

#[test]
fn state_before_any_command_is_the_default() {
    let p = run_from("(c)\n", START);
    let expected = ControllerState {
        motion: None,
        plane: Plane::XY,
        absolute: true,
        inches: false,
        inverse_time: false,
        feed: None,
        written_feed: None,
        rapid_feed: None,
        written_rapid_feed: None,
        selected_tool: 0,
        loaded_tool: 0,
        position: START.map(Some),
        shift: ZERO,
    };
    assert_eq!(*state(&p), expected);
}

#[test]
fn state_after_each_line_records_every_field() {
    let p = run_from("G18 G91 F200\nT2 M6\nT3\nG1 X10\n", START);
    let mut expected = ControllerState {
        motion: None,
        plane: Plane::ZX,
        absolute: false,
        inches: false,
        inverse_time: false,
        feed: Some(200.0),
        written_feed: Some(200.0),
        rapid_feed: None,
        written_rapid_feed: None,
        selected_tool: 0,
        loaded_tool: 0,
        position: START.map(Some),
        shift: ZERO,
    };
    assert_eq!(p.lines[0].state_after, expected);
    expected.selected_tool = 2;
    expected.loaded_tool = 2;
    assert_eq!(p.lines[1].state_after, expected);
    expected.selected_tool = 3;
    assert_eq!(p.lines[2].state_after, expected);
    expected.motion = Some(1);
    expected.position[0] = Some(11.0);
    assert_eq!(p.lines[3].state_after, expected);
}

#[test]
fn motion_and_plane_follow_the_last_g_code() {
    let p = run("G0\nG1\nG2\nG3\nG19\nG17\n");
    let motions: Vec<Option<u8>> = p.lines.iter().map(|l| l.state_after.motion).collect();
    assert_eq!(motions[..4], [Some(0), Some(1), Some(2), Some(3)]);
    assert_eq!(motions[5], Some(3));
    assert_eq!(p.lines[4].state_after.plane, Plane::YZ);
    assert_eq!(p.lines[5].state_after.plane, Plane::XY);
}

/// (selected, loaded) after the last line.
fn tools(text: &str) -> (u32, u32) {
    let p = run(text);
    (state(&p).selected_tool, state(&p).loaded_tool)
}

#[test]
fn t_selects_a_tool_and_m6_loads_the_selected_one() {
    // (selected, loaded) after the last line.
    for (name, text, expected) in [
        ("T alone selects but does not load", "T1\n", (1, 0)),
        ("a later T leaves the loaded tool", "T01 M06\nT2\n", (2, 1)),
        ("M6 loads the selected tool", "T1\nM6\n", (1, 1)),
        ("T and M6 on one line, M6 written first", "T1 M6\nM6 T2\n", (2, 2)),
        ("T and M6 on one line, T written first", "T1 M6\nT2 M6\n", (2, 2)),
    ] {
        assert_eq!(tools(text), expected, "{name}");
    }
}

// ---------------------------------------------------------------- unknown position

/// A real move that mentions X, Y and Z, so that they can become unknown.
const KNOWN: &str = "G0 X1 Y2 Z3\n";

/// Position after `KNOWN` followed by `rest`, from START.
fn after(rest: &str) -> [Option<f64>; 4] {
    position(&run_from(&format!("{KNOWN}{rest}"), START))
}

#[test]
fn g28_g30_and_g53_without_axis_words_lose_every_mentioned_axis() {
    for code in ["G28", "G30", "G53"] {
        let got = after(&format!("{code}\n"));
        // A is never mentioned, so it keeps the start value.
        let expected = [None, None, None, Some(4.0)];
        assert_eq!(got, expected, "{code}");
    }
}

#[test]
fn g28_g30_and_g53_with_axis_words_lose_only_those_axes() {
    for line in ["G28 Z0", "G30 Z0", "G53 Z0", "G53 G0 Z0", "G91 G28 Z0"] {
        let got = after(&format!("{line}\n"));
        assert_eq!(got[..3], [Some(1.0), Some(2.0), None], "{line}");
    }
}

#[test]
fn an_axis_no_move_mentions_stays_known_even_when_named_by_g28() {
    assert_eq!(after("G28 A0\n")[3], Some(4.0));
}

#[test]
fn an_axis_first_mentioned_after_g28_becomes_unknown_at_the_g28() {
    let p = run_from("G28\nG0 X0 Y0 Z0 A0\nG0 A10\n", START);
    assert_eq!(p.lines[0].state_after.position[3], None);
}

#[test]
fn g28_g30_and_g53_lines_are_barriers_and_not_moves() {
    for line in ["G28", "G30", "G53", "G28 Z0", "G91 G28 Z0", "G53 G0 Z0"] {
        let p = run(&format!("{KNOWN}{line}\n"));
        assert_eq!(p.lines[1].content, LineContent::Barrier, "{line}");
        assert_eq!(p.moves.len(), 1, "{line}");
    }
}

#[test]
fn g0_from_unknown_is_a_barrier_until_every_axis_is_known() {
    let text = format!("{KNOWN}G28\nG0 Z5\nG0 X7 Y8\nG0 X9\n");
    let p = run(&text);
    // Line 2 starts fully unknown, line 3 still has X and Y unknown.
    assert_eq!(p.lines[2].content, LineContent::Barrier);
    assert_eq!(p.lines[3].content, LineContent::Barrier);
    assert_eq!(p.lines[2].state_after.position[..3], [None, None, Some(5.0)]);
    assert_eq!(p.lines[2].state_after.motion, Some(0));
    assert_eq!(
        p.lines[3].state_after.position[..3],
        [Some(7.0), Some(8.0), Some(5.0)]
    );
    assert_eq!(p.moves.len(), 2);
    assert_eq!(p.moves[1].line, 4);
    assert_eq!(p.moves[1].start, axes(7.0, 8.0, 5.0));
    assert_eq!(p.moves[1].end, axes(9.0, 8.0, 5.0));
}

#[test]
fn a_relative_word_does_not_make_an_axis_known() {
    let text = format!("{KNOWN}G28\nG91\nG0 X5 Y5 Z5\n");
    let p = run(&text);
    assert_eq!(position(&p)[..3], [None, None, None]);
    assert_eq!(p.lines[3].content, LineContent::Barrier);
    assert_eq!(p.moves.len(), 1);
}

#[test]
fn a_relative_move_on_a_known_axis_works_while_another_is_unknown() {
    assert_eq!(
        after("G28 Z0\nG91\nG0 X5\n")[..3],
        [Some(6.0), Some(2.0), None]
    );
}

#[test]
fn a_feed_move_works_again_once_the_position_is_known() {
    let text = format!("{KNOWN}G28\nG0 X0 Y0 Z9\nG1 Z1 F10\n");
    let p = run(&text);
    assert_eq!(last_move(&p).start, axes(0.0, 0.0, 9.0));
}

#[test]
fn a_cutting_move_from_an_unknown_position_is_an_error() {
    // (name, what follows KNOWN and G28, the line of the error)
    let cases = [
        ("G1", "G1 X5 F10", 2),
        ("every axis given, but the start is unknown", "G1 X5 Y5 Z5 F10", 2),
        ("G2", "G2 X5 Y5 I1 F10", 2),
        ("G3", "G3 X5 Y5 R9 F10", 2),
        ("Z is still unknown", "G0 X0 Y0\nG1 X5 F10", 3),
        ("relative words did not make anything known", "G91\nG0 X5 Y5 Z5\nG90\nG1 X5 F10", 5),
    ];
    for (name, rest, line) in cases {
        assert_eq!(error_line(&format!("{KNOWN}G28\n{rest}\n")), line, "{name}");
    }
}

// ---------------------------------------------------------------- errors

/// Each bad line is put third in an otherwise good program.
fn assert_refused(lines: &[&str]) {
    for line in lines {
        let text = format!("G21 G90\nG0 X0 Y0 Z0\n{line}\nG0 X1\n");
        assert_eq!(error_line(&text), 2, "{line}");
    }
}

#[test]
fn per_revolution_feed_is_refused() {
    assert_refused(&["G95"]);
}

#[test]
fn cutter_compensation_is_refused() {
    assert_refused(&["G41", "G42", "G41 D1", "G42 G1 X1 F10"]);
}

#[test]
fn drilling_cycles_are_refused() {
    assert_refused(&[
        "G81 X1 Y1 Z-1 R1 F10",
        "G82",
        "G83 X1 Z-1 R1 Q1 F10",
        "G84",
        "G85",
        "G86",
        "G87",
        "G88",
        "G89",
    ]);
}

#[test]
fn other_work_zeros_are_refused() {
    assert_refused(&[
        "G55",
        "G56",
        "G57",
        "G58",
        "G59",
        "G10 L2 P1 X0",
    ]);
}

#[test]
fn absolute_arc_centers_are_refused() {
    assert_refused(&["G90.1"]);
}

#[test]
fn subprogram_calls_are_refused() {
    assert_refused(&["M97 P100", "M98 P100"]);
}

#[test]
fn variables_and_expressions_are_refused() {
    assert_refused(&["#1=5", "G0 X#1", "G0 X[1+2]", "[1]"]);
}

#[test]
fn an_unknown_g_code_with_axis_words_is_refused() {
    assert_refused(&["G5 X1 Y1", "G38.2 Z-5 F10", "G123 A90"]);
}

#[test]
fn malformed_words_are_refused() {
    assert_refused(&[
        "X",
        "G0 X",
        "G0 X1.2.3",
        "G0 X-",
        "G0 X--1",
        "G0 X1 Y",
        "G",
        "M",
        "G1 X1 F",
        "G0 5",
    ]);
}

#[test]
fn a_feed_move_before_any_f_is_refused() {
    assert_refused(&["G1 X1", "G2 X2 I1", "G3 X2 R1"]);
}

#[test]
fn an_arc_without_center_or_radius_is_refused() {
    assert_refused(&["G2 X5 Y5 F10", "G3 X5 F10"]);
}

#[test]
fn an_r_arc_without_travel_in_the_plane_is_refused() {
    // The last one is a helix: it travels, but not in the plane.
    assert_refused(&["G2 R5 F10", "G3 X0 Y0 R5 F10", "G2 Z5 R5 F10"]);
}

#[test]
fn an_arc_with_radii_differing_by_more_than_0_05_mm_is_refused() {
    // start (0,0), center (10,0): radius 10; end radius 10.06
    assert_refused(&["G2 X20.06 I10 F10", "G3 X19.94 I10 F10"]);
    // inches: 0.003 in = 0.0762 mm
    assert_refused(&["G20 G2 X2.003 I1 F10"]);
}

#[test]
fn the_error_line_counts_every_kind_of_line() {
    assert_eq!(error_line("(a)\r\n\r\n%\nM3\nG95"), 4);
    assert_eq!(error_line("G95\n"), 0);
}

// ---------------------------------------------------------------- program

fn tools_used(text: &str) -> Vec<u32> {
    run(text).tools_used()
}

#[test]
fn tools_used_lists_each_cutting_tool_once_ascending() {
    let text = "G0 Z9\nT5 M6\nG1 X1 F10\nT2 M6\nG1 X2\nT5 M6\nG1 X3\nT7 M6\nG0 X4\n";
    assert_eq!(tools_used(text), [2, 5]);
}

#[test]
fn a_tool_that_is_never_loaded_is_not_used() {
    assert_eq!(tools_used("T1 M6\nG1 X1 F10\nT2\nG1 X2\n"), [1]);
}

#[test]
fn a_program_that_turns_a_rotary_axis_rotates() {
    for text in [
        "G0 A90\n",
        "G91\nG0 A360\n",
        "G0 A360\n",
        "F10\nG3 X0 Y0 I5 A90\n",
    ] {
        assert!(run(text).rotates(), "{text:?}");
    }
}

#[test]
fn a_program_that_never_turns_does_not_rotate() {
    assert!(!run("G0 X1 Y2 Z3\n").rotates());
    assert!(!run("G0 X1 A0\n").rotates());
}

#[test]
fn a_rotary_axis_held_away_from_zero_counts_as_rotated() {
    // The stock is tilted, so its top is not where it is at zero.
    let start = [0.0, 0.0, 0.0, 45.0];
    assert!(run_from("G0 X1\n", start).rotates());
}

// ---------------------------------------------------------------- settled details

fn run_with_drop_turns(command: &str, text: &str) -> Program {
    parse_with(text, ZERO, &drop_turns_dialect(command))
}

#[test]
fn the_drop_turns_line_is_recognized_by_its_words() {
    for line in ["G92.4 A0 S0", "g92.4a0s0", "N5 G92.4 S0 A0.0 (unwind)", "G092.40 A00 S0 ; x"] {
        let p = run_with_drop_turns("G92.4 A0 S0", &format!("G0 A725\n{line}\n"));
        assert_eq!(state(&p).shift[3], 720.0, "{line}");
    }
    // Any command.
    let p = run_with_drop_turns("M333 A0", "G0 A-725\nM333 A0\n");
    assert_eq!(p.lines[1].content, LineContent::Barrier);
    assert_eq!(state(&p).shift, [0.0, 0.0, 0.0, -720.0]);
    assert_eq!(p.moves.len(), 1);
}

#[test]
fn drop_turns_on_an_unknown_axis_leaves_the_shift() {
    let p = run_with_drop_turns("G92.4 A0 S0", "G0 A725\nG28\nG92.4 A0 S0\n");
    assert_eq!(state(&p).shift, ZERO);
}

#[test]
fn drop_turns_in_any_other_form_is_refused() {
    let dialect = drop_turns_dialect("G92.4 A0 S0");
    for line in ["G92.4", "G92.4 A5 S0", "G92.4 A0", "G92.4 X0 A0 S0", "G92.4 A0 S0 G0 X1"] {
        assert!(parse(&format!("{line}\n"), ZERO, &dialect).is_err(), "{line}");
    }
}

#[test]
fn a_drop_turns_setting_must_name_the_a_axis() {
    let parsed = |setting| parse("G0 X1\n", ZERO, &drop_turns_dialect(setting));
    assert!(parsed("A0").is_ok());
    assert!(parsed("G92.4 S0").is_err());
}

#[test]
fn drop_turns_drops_whole_turns_without_moving() {
    // (A before, A as the program then sees it). 1090 = 3 * 360 + 10.
    let cases = [(1090.0, 10.0), (-1090.0, -10.0), (360.0, 360.0), (90.0, 90.0), (720.0, 0.0)];
    for (before, seen) in cases {
        let p = run_with_drop_turns("G92.4 A0 S0", &format!("G0 X1 A{before}\nG92.4 A0 S0\nG0 A5\n"));
        assert_eq!(p.lines[1].content, LineContent::Barrier, "{before}");
        let state = &p.lines[1].state_after;
        assert_eq!(state.position[3], Some(before), "the stock did not turn");
        assert_eq!(state.shift[3], before - seen, "{before}");
        assert_eq!(p.moves[1].start[3], before, "{before}");
        assert_eq!(p.moves[1].end[3], 5.0 + before - seen, "{before}");
    }
}

#[test]
fn g92_renames_the_position_without_moving() {
    // At X10 Y20 the program now says X0: X5 is really 15.
    let p = run("G0 X10 Y20\nG92 X0\nG0 X5 Y21\n");
    assert_eq!(p.lines[1].content, LineContent::Barrier);
    assert_eq!(p.moves.len(), 2);
    let state = &p.lines[1].state_after;
    assert_eq!(state.position[..2], [Some(10.0), Some(20.0)]);
    assert_eq!(state.shift, axes(10.0, 0.0, 0.0));
    assert_eq!(p.moves[1].start, axes(10.0, 20.0, 0.0));
    assert_eq!(p.moves[1].end, axes(15.0, 21.0, 0.0));
}

#[test]
fn a_second_g92_replaces_the_shift() {
    // True X 10 is called 0, then true X 15 (called 5) is called 100.
    let p = run("G0 X10\nG92 X0\nG0 X5\nG92 X100\nG0 X101\n");
    assert_eq!(state(&p).shift[0], -85.0); // 15 - 100
    assert_eq!(last_move(&p).end[0], 16.0);
}

#[test]
fn g92_refers_to_where_the_program_has_said_it_is() {
    let p = run_from("G0 X1 Y2 Z3 A4\nG92 X0 Y0 Z0 A0\nG0 X1 A10\n", START);
    assert_eq!(state(&p).shift, [1.0, 2.0, 3.0, 4.0]);
    assert_eq!(last_move(&p).end, [2.0, 2.0, 3.0, 14.0]);
}

/// The position the job starts from is a guess: the zero would be at it.
#[test]
fn g92_on_an_axis_that_was_never_stated_is_refused() {
    for axis in ["X", "Y", "Z", "A"] {
        for before in ["", "G91\nG0 X5 Y5 Z5 A5\n", "G90\n"] {
            let text = format!("{before}G92 {axis}0\n");
            let error = parse(&text, START, &Dialect::default()).expect_err(&text);
            let lines = before.lines().count() as u32;
            assert_eq!(error.line, Some(lines), "{text:?}");
            let wanted = format!("before the program has said where {axis} is");
            assert!(error.message.contains(&wanted), "{text:?}: {}", error.message);
            assert!(error.message.contains("move there in G90 first"), "{}", error.message);
        }
    }
    assert_eq!(error_line("G0 X1 Y1\nG92 X0 Z0\n"), 1);
}

#[test]
fn g92_values_are_absolute_in_g91_and_follow_the_units() {
    let p = run_from("G0 X10\nG91\nG92 X5\nG0 X1\n", axes(10.0, 0.0, 0.0));
    assert_eq!(state(&p).shift[0], 5.0);
    assert_eq!(last_move(&p).end[0], 11.0); // relative: unaffected
    let p = run_from("G0 X25.4 A0\nG20\nG92 X1 A10\n", axes(25.4, 0.0, 0.0));
    assert_close(&state(&p).shift, &[0.0, 0.0, 0.0, -10.0]);
}

#[test]
fn g92_shifts_arcs_as_a_whole() {
    let p = run_from("F100\nG0 X110 Y0\nG92 X10 Y0\nG3 X0 Y10 I-10\n", axes(110.0, 0.0, 0.0));
    let m = last_move(&p);
    assert_center_sweep(m, [100.0, 0.0, 0.0], 90.0);
    assert_close(&m.end, &axes(100.0, 10.0, 0.0));
}

#[test]
fn g92_1_and_g92_2_clear_the_shift() {
    for clear in ["G92.1", "G92.2"] {
        let p = run(&format!("G0 X10 Y10\nG92 X0 Y0\n{clear}\nG0 X1\n"));
        assert_eq!(p.lines[2].content, LineContent::Barrier, "{clear}");
        assert_eq!(state(&p).shift, ZERO, "{clear}");
        assert_eq!(last_move(&p).start, axes(10.0, 10.0, 0.0), "{clear}");
        assert_eq!(last_move(&p).end, axes(1.0, 10.0, 0.0), "{clear}");
    }
}

#[test]
fn an_unknown_axis_becomes_known_in_shifted_coordinates() {
    let p = run("G0 X10\nG92 X0\nG28\nG0 X5\n");
    assert_eq!(position(&p)[0], Some(15.0));
}

#[test]
fn g92_on_an_unknown_position_is_refused() {
    assert_eq!(error_line("G0 X1\nG28\nG92 X0\n"), 2);
}

/// The machine may be elsewhere then, and the new zero with it.
#[test]
fn g92_on_an_axis_that_may_have_moved_is_refused() {
    for line in ["T2 M6", "G43 H1", "G49", "M331"] {
        assert_eq!(error_line(&format!("G0 X1 Z5\n{line}\nG92 Z0\n")), 2, "{line}");
        assert_eq!(error_line(&format!("{line}\nG91\nG0 Z5\nG92 Z0\n")), 3, "{line}");
        run(&format!("G0 X1 Z5\n{line}\nG0 Z5\nG92 Z0\n"));
    }
    assert_eq!(error_line("G0 Z5\nT2 M6 G92 Z0\n"), 1);
    run("G0 X1 Z5\nG43 H1\nG92 X0\n");
    run("G0 X1 Z5\nG43 H1 Z5\nG92 Z0\n");
}

#[test]
fn unclear_forms_of_g92_are_refused() {
    assert_refused(&[
        "G92", "G92.3", "G92 X0 G0", "G92.4", "G92.4 A0 S0",
    ]);
}

#[test]
fn a_line_that_could_move_without_being_simulated_is_refused() {
    assert_refused(&["G4 P1 G1 X5 F10", "G53 G1 Z0 F10", "G53 G2 X1 I1 F10", "G41.1 D1", "G42.1 D1"]);
}

#[test]
fn contradictory_or_repeated_words_are_refused() {
    assert_refused(&[
        "G0 X1 X2",
        "G0 G1 X1 F10",
        "G90 G91",
        "G2 X2 I1 R1 F10",
        "G2 X2 I1 K1 F10",
        "G2 I1 P3 F10",
        "G1 X1 F0",
        "G1 X1 F-5",
        "T-1",
        "T1.5",
        "/G0 X1",
    ]);
}

#[test]
fn a_typical_4_axis_program_end_is_accepted() {
    let p = run_with_drop_turns("G92.4 A0 S0", "G90 G21 G17\nG54\nM5\nT1 M6\nS12000 M3\nG0 X0 Y0 Z45 A0\nG0 Z45\nG92.4 A0 S0\nM5\nG53 G0 Z-3\nG28\nM2\n");
    assert_eq!(p.moves.len(), 2);
    assert_eq!(position(&p)[..4], [None; 4]);
}

#[test]
fn axis_words_without_a_motion_code_are_refused() {
    assert_eq!(error_line("G21\nX5\n"), 1);
    assert_eq!(error_line("G0 X1\nG80\nX5\n"), 2);
    run("G0 X1\nG80\nG0 X5\n");
}

#[test]
fn an_r_too_short_for_the_end_point_is_refused_beyond_the_tolerance() {
    assert_refused(&["G2 X20 R9 F10"]);
    // Half the chord is 10, R is 0.04 short: the center is halfway.
    let p = run("F10\nG2 X20 R9.96\n");
    assert_center_sweep(last_move(&p), [10.0, 0.0, 0.0], -180.0);
}

#[test]
fn a_helix_center_is_at_the_level_of_the_start() {
    let p = run_from("F10\nG3 X0 Y10 Z9 I-10\n", axes(10.0, 0.0, 5.0));
    assert_close(&arc(last_move(&p)).1, &[0.0, 0.0, 5.0]);
}

#[test]
fn an_unclosed_comment_hides_the_rest_of_the_line_with_a_warning() {
    let p = run("G0 X1 (oops X9\nG0 X2\n");
    assert_eq!(p.moves[0].end, axes(1.0, 0.0, 0.0));
    assert_eq!(p.moves.len(), 2);
    assert_eq!(p.warnings.len(), 1);
    assert_eq!(p.warnings[0].line, Some(0));
}

#[test]
fn a_dwell_with_axis_words_is_refused() {
    // Some controllers wait 2 seconds, others move.
    assert_refused(&["G4 X2", "G4 P0.1 Z-2", "G4 P1 A5"]);
}

#[test]
fn a_carriage_return_inside_a_line_is_refused() {
    assert_eq!(error_line("G21\nG1 X-9 F300 ; plunge\rG1 Z-2\n"), 1);
    for ending in ["\r\n", "\r\r\n", "\r"] {
        assert_eq!(run(&format!("G0 X1{ending}")).moves.len(), 1, "{ending:?}");
    }
}

#[test]
fn a_tool_change_on_a_move_line_happens_first() {
    assert_eq!(last_move(&run("G0 X1 T2 M6\n")).tool, 2);
}

#[test]
fn an_axis_mentioned_only_from_unknown_still_becomes_unknown() {
    // A appears only on line 1, which is a barrier.
    let p = run("G28\nG0 X0 Y0 Z0 A0\nG0 X1\n");
    assert_eq!(p.lines[0].state_after.position[3], None);
    assert_eq!(p.moves.len(), 1);
}

#[test]
fn a_rotary_only_feed_in_inches_is_degrees_per_minute() {
    let p = run("G20\nG1 A90 F360\nG1 X1 A0\n");
    assert_close(&[speed(&p.moves[0])], &[360.0]);
    // 360 in/min = 9144 mm/min
    assert_close(&[speed(&p.moves[1])], &[9144.0]);
    assert_close(&[p.lines[1].state_after.feed.unwrap()], &[9144.0]);
}

// ---------------------------------------------------------------- what a move line says itself

/// The stated axes of the last move, as letters.
fn stated(text: &str) -> String {
    letters(last_move(&run(text)).stated)
}

#[test]
fn stated_lists_the_axis_words_of_a_g90_line_changed_or_not() {
    assert_eq!(stated("G0 X10\n"), "X");
    assert_eq!(stated("G0 X0 Y0 Z0\n"), "XYZ");
    assert_eq!(stated("G0 X1\nG1 X1 A0 F10\n"), "XA");
    assert_eq!(stated("F10\nG2 X10 I5\n"), "X");
    // A full circle without axis words states nothing.
    assert_eq!(stated("G0 X1 Y1\nF10\nG2 I5\n"), "");
}

#[test]
fn nothing_is_stated_in_g91() {
    assert_eq!(stated("G91\nG0 X10 Y0\n"), "");
    assert_eq!(stated("G0 G91 X10\n"), "");
    assert_eq!(stated("G91\nG90 G0 X10\n"), "X");
}

#[test]
fn states_motion_tells_a_line_with_its_own_g_code_from_a_bare_one() {
    // One flag per move.
    let cases: [(&str, &str, &[bool]); 3] = [
        (
            "lines with and without a G code",
            "G0 X1\nX2\nG1 X3 F10\nX4\nN5 G01 X5\nG90 X6\n",
            &[true, false, true, false, true, false],
        ),
        ("a bare arc line", "F10\nG2 I5\nI5\n", &[true, false]),
        ("a G code on an earlier mode line is not the move's own", "G1 F10\nX5\n", &[false]),
    ];
    for (name, text, expected) in cases {
        let stated: Vec<bool> = run(text).moves.iter().map(|m| m.states_motion).collect();
        assert_eq!(stated, expected, "{name}");
    }
}

/// (feed, written_feed) after the last line.
fn feeds(text: &str) -> (Option<f64>, Option<f64>) {
    let p = run(text);
    (state(&p).feed, state(&p).written_feed)
}

#[test]
fn written_feed_is_the_f_number_as_written() {
    assert_eq!(feeds("G0 X1\n"), (None, None));
    assert_eq!(feeds("F600\n"), (Some(600.0), Some(600.0)));
    assert_eq!(feeds("G20\nF10\n"), (Some(254.0), Some(10.0)));
    assert_eq!(feeds("G20 F10\n"), (Some(254.0), Some(10.0)));
}

#[test]
fn a_unit_change_leaves_the_written_feed() {
    assert_eq!(feeds("F600\nG20\n"), (Some(600.0), Some(600.0)));
    assert_eq!(feeds("G20\nF10\nG21\n"), (Some(254.0), Some(10.0)));
}

// ---------------------------------------------------------------- certain axes

/// The axes that were certain when the last move started, as letters.
fn certain(text: &str) -> String {
    letters(last_move(&parse_with(text, START, &drop_turns_dialect("G92.4 A0 S0"))).certain)
}

#[test]
fn nothing_is_certain_at_the_start() {
    assert_eq!(certain("G0 X10 Y0 Z5\n"), "");
}

#[test]
fn an_axis_stated_in_g90_is_certain_from_the_next_move_on() {
    assert_eq!(certain("G0 X10\nG0 Y2\n"), "X");
    assert_eq!(certain("G0 X1 A0\nG0 Y2 Z3\nG0 X5\n"), "XYZA");
    // Also when the value is where the program already was.
    assert_eq!(certain("G0 Y2\nG0 X5\n"), "Y");
}

#[test]
fn g91_words_make_nothing_certain_and_take_nothing_away() {
    assert_eq!(certain("G91\nG0 X10 Y1\nG0 X1\n"), "");
    assert_eq!(certain("G0 X10\nG91\nG0 X1 Y1\nG0 X1\n"), "X");
}

#[test]
fn a_tool_change_leaves_nothing_certain() {
    assert_eq!(certain("G0 X1 Y1 Z1\nM6\nG0 X5\n"), "");
    assert_eq!(certain("G0 X1 Y1 Z1\nT2 M6\nG0 Z5\nG0 X5\n"), "Z");
}

#[test]
fn a_tool_change_on_a_move_line_happens_before_the_move() {
    assert_eq!(certain("G0 X1 Y1\nG0 X5 M6\n"), "");
    assert_eq!(certain("G0 X1 Y1\nG0 X5 M6\nG0 Y2\n"), "X");
}

#[test]
fn a_tool_length_leaves_z_uncertain_and_an_unknown_m_code_every_axis() {
    for (line, left) in [("G43 H1", "XY"), ("G49", "XY"), ("M331", ""), ("M8", "XYZ")] {
        assert_eq!(certain(&format!("G0 X1 Y1 Z1\n{line}\nG0 X5\n")), left, "{line}");
    }
    assert_eq!(certain("G0 X1 Y1\nG43 H1 Z5\nG0 X5\n"), "XYZ");
}

#[test]
fn homing_and_machine_coordinates_leave_nothing_certain() {
    // Only Z is moved, but every axis loses its certainty. Restating Z, which
    // is a barrier from an unknown position, brings back only Z.
    for line in ["G28 Z0", "G30 Z0", "G53 G0 Z-3"] {
        let text = format!("G0 X1 Y1 Z1 A0\n{line}\nG0 Z0\nG0 X5\n");
        assert_eq!(certain(&text), "Z", "{line}");
    }
}

#[test]
fn a_g0_from_an_unknown_position_states_its_axes() {
    assert_eq!(certain("G28\nG0 X0 Y0 Z0 A0\nG1 X5 F10\n"), "XYZA");
}

#[test]
fn g92_and_drop_turns_leave_certainty_as_it_is() {
    assert_eq!(certain("G0 X1 Y1\nG92 X0 Y0\nG0 X5\n"), "XY");
    assert_eq!(certain("G0 A725\nG92.4 A0 S0\nG0 X5\n"), "A");
    assert_eq!(certain("G0 X1\nG92.1\nG0 X5\n"), "X");
}

#[test]
fn a_restated_position_in_the_other_unit_leaves_a_turn_rotary_only() {
    // 0.25 in is not exactly 6.35 mm in floating point.
    let p = run("G0 Z6.35\nG20\nG1 Z0.25 A90 F10\n");
    assert_eq!(last_move(&p).feed, Some(Feed::Speed(10.0)));
}

// ---------------------------------------------------------------- random and damaged input

const PIECES: &[&str] = &[
    "G0", "G1", "G2", "G3", "G4", "G10", "G17", "G18", "G19", "G20", "G21", "G28", "G53", "G80",
    "G90", "G91", "G91.1", "G92", "G92.1", "G92.4", "M2", "M6", "M30", "X", "Y", "Z", "A", "B",
    "C", "I", "J", "K", "R", "F", "S", "T", "P", "N", "(", ")", ";", "%", "#", "[", "/", " ", " ",
    " ", " ", "\n", "\n", "\n", "\r\n", "0", "1", "2", "5", "10", "360", "99999999999", ".", "-",
    "+", "e9", "\t", "\u{feff}", "é", "切", "\0",
];

/// A program that parses, to be damaged.
const SOUND: &str = "G21 G90\nG0 X10 Y0 Z5 A0\nG1 Z-1 F100\nG2 X20 I5 F600\nG91\nG1 X1 A720\n\
    G92.4 A0 S0\nG90\nG18 G3 X0 R30\nT2 M6\nG28\nG0 X0 Y0 Z0 A0\n(end)\nM30\n";

fn random_text(random: &mut Random) -> String {
    if random.below(2) == 0 {
        let count = random.below(120);
        return (0..count).map(|_| PIECES[random.below(PIECES.len())]).collect();
    }
    // Cut, doubled or spliced pieces of a sound program.
    let mut chars: Vec<char> = SOUND.chars().collect();
    for _ in 0..=random.below(6) {
        let at = random.below(chars.len().max(1)).min(chars.len());
        match random.below(3) {
            0 => chars.truncate(at),
            1 => {
                let end = (at + random.below(12)).min(chars.len());
                chars.drain(at..end);
            }
            _ => {
                let piece = PIECES[random.below(PIECES.len())];
                chars.splice(at..at, piece.chars());
            }
        }
    }
    chars.into_iter().collect()
}

/// Parsing never panics, and what it accepts it gives back unchanged.
fn survive_random_input(seeds: std::ops::Range<u64>, texts: usize) {
    let dialect = drop_turns_dialect("G92.4 A0 S0");
    let mut accepted = 0;
    let mut tried = 0;
    for seed in seeds {
        let mut random = seeded(seed);
        for _ in 0..texts {
            let text = random_text(&mut random);
            tried += 1;
            let result = std::panic::catch_unwind(|| parse(&text, START, &dialect));
            let result = result.unwrap_or_else(|_| panic!("parse panicked on {text:?}"));
            if let Ok(p) = result {
                accepted += 1;
                assert_eq!(joined(&p), text);
                for m in &p.moves {
                    let _ = (m.at(0.5), m.path_mm());
                }
            }
        }
    }
    assert!(accepted > tried / 20, "only {accepted} of {tried} texts parse");
}

#[test]
fn random_and_damaged_input_does_not_panic() {
    survive_random_input(0..1, 500);
}

#[test]
#[ignore = "long"]
fn much_random_and_damaged_input_does_not_panic() {
    survive_random_input(0..1000, 3000);
}

// ---------------------------------------------------------------- F and G0

fn feeds_if(text: &str, rapid_has_own_feed: bool) -> Vec<Option<f64>> {
    let dialect = Dialect { rapid_has_own_feed, ..Dialect::default() };
    let moves = parse_with(text, ZERO, &dialect).moves;
    moves.iter().map(|m| m.feed.map(|_| speed(m))).collect()
}

#[test]
fn f_on_a_g0_line_is_the_feed_of_g1_only_if_they_share_it() {
    // The G0 is in effect on the third line, though not written there.
    let text = "G1 X1 F500\nG0 X2 F3000\nX3 F2000\nG1 X4\n";
    assert_eq!(feeds_if(text, false), [Some(500.0), None, None, Some(2000.0)]);
    assert_eq!(feeds_if(text, true), [Some(500.0), Some(3000.0), Some(2000.0), Some(500.0)]);
}

#[test]
fn a_line_with_only_f_means_g1_if_g0_has_its_own_feed() {
    let text = "G1 X1 F500\nG0 X2\nF600\nX3\n";
    assert_eq!(feeds_if(text, false), [Some(500.0), None, None]);
    assert_eq!(feeds_if(text, true), [Some(500.0), None, Some(600.0)]);
    // Without axes too, and it holds for every later G0, in mm also in inches.
    let text = "G0 F800\nG1 X1 F500\nG0 X2\nG20\nG0 X1\nG0 A90 F60\n";
    assert_eq!(feeds_if(text, true), [Some(500.0), Some(800.0), Some(800.0), Some(60.0)]);
}

#[test]
fn a_cut_whose_only_f_was_on_a_g0_has_no_feed() {
    let dialect = Dialect { rapid_has_own_feed: true, ..Dialect::default() };
    assert_eq!(parse("G0 X1 F3000\nG1 X2\n", ZERO, &dialect).unwrap_err().line, Some(1));
}

/// Smoothieware cuts a line up at its G, M and T words, and drops words that
/// follow one that has no use for them. Makera's sources were read for these.
#[test]
fn a_line_of_which_smoothieware_drops_a_part_is_refused() {
    let smoothie = Dialect { rapid_has_own_feed: true, ..Dialect::default() };
    let with = |line: &str| parse(&format!("G90 G0 X0\nF100\n{line}\n"), ZERO, &smoothie);
    for line in [
        "G17 X10", "G1 G17 X10", "G90 X10", "G54 X10", "G21 F300", "G90 F300", "M8 X10", "M3 S100 X10",
        "T1 M6 X10", "G1 X10 M8 Y5", "G1 X10 T2 Y5", "G1 X1 S100 Y2 M3", "S100 X10",
        "F300 X10", "g1 X10", "G1 x10", "G1 X10 (to) Y5", "(go) G1 X10", "N10 G1 X10", "I1 J0 X2",
    ] {
        let error = with(line).expect_err(line);
        assert_eq!(error.line, Some(2), "{line}");
        run(&format!("G90 G0 X0 F100\n{line}\n"));
    }
    for line in [
        "G1 X10", "X10 F300", "F300", "G17", "G0 G90 X10", "G90 G1 X10 F300", "G17 G1 X10", "G53 G0 Z5",
        "G28 X0", "G92 X0", "G1 X10 M8", "M3 S100 G1 X10", "T1 M6", "M6 T1", "G1 X10 S100 F50",
        "G1 X10 F300 G90", "G91 G1 X10 M5", "G4 P1", "G2 X2 I1 J0", "G1 X10 (to) ; Y5", "  G1 X10", "(note)", "%", "G1X10Y5",
        "N10", "", "M30",
    ] {
        assert!(with(line).is_ok(), "{line}: {:?}", with(line).err());
    }
}

/// It reads the center from I, J and K alone, and without them goes straight.
#[test]
fn an_arc_with_r_is_refused_for_smoothieware() {
    let smoothie = Dialect { rapid_has_own_feed: true, ..Dialect::default() };
    for (line, good) in [("G2 X10 R5", false), ("G3 X10 Y0 R-8", false), ("G2 X10 I5", true)] {
        let text = format!("G0 X0 Y0 Z0\nG1 F100\n{line}\n");
        assert_eq!(parse(&text, ZERO, &smoothie).is_ok(), good, "{line}");
        assert!(parse(&text, ZERO, &Dialect::default()).is_ok(), "{line}");
    }
}

/// Smoothieware runs the commands of a line in the order written, G90 and G91
/// first. LinuxCNC has an order of its own, in which the move is last.
#[test]
fn what_smoothieware_would_do_after_the_move_is_refused() {
    let smoothie = Dialect { rapid_has_own_feed: true, ..Dialect::default() };
    for line in [
        "G1 X10 F100 G20", "X10 G21", "G2 X10 Y0 I5 F100 G18", "G1 X10 G17", "G0 X10 T1 M6", "G1 X10 M6",
        "G1 X10 F100 G28", "G0 X10 G53", "G1 X10 G54", "G1 X10 G94", "G1 F100 G20", "F100 G20",
        "G92 X0 G1 Y5", "G28 Z0 G0 X5",
    ] {
        let text = format!("G0 X0 Y0 Z0\nG1 F100\n{line}\n");
        let error = parse(&text, ZERO, &smoothie).expect_err(line);
        assert_eq!(error.line, Some(2), "{line}");
    }
    let program = parse("G0 X0 Y0 Z0\nG18 G2 X10 I5 F100\n", ZERO, &smoothie).unwrap();
    assert_eq!(program.moves.len(), 2);
}

#[test]
fn turns_of_a_may_be_skipped_unless_a_line_needs_them() {
    let start = "G0 X0 Y0 Z0 A0\n";
    for (keeps, rest) in [
        (false, "G0 A720\n"),
        (false, "G92 A0\n"),
        (false, "G92 X0\n"),
        (false, "G28\nG92.4 A0 S0\n"),
        (false, "M6\nG0 A0\nG92 A0\n"),
        (true, "G92.1\n"),
        (true, "G92.2\n"),
        (true, "G92 A0\nG28\nG92.4 A0 S0\n"),
    ] {
        let p = run_with_drop_turns("G92.4 A0 S0", &format!("{start}{rest}"));
        assert_eq!(p.keeps_turns, keeps, "{rest:?}");
    }
}

#[test]
fn drop_turns_takes_a_value_a_hair_off_a_whole_turn_as_that_turn() {
    // 360.1 - 0.1 is not 360.
    let p = run_with_drop_turns("G92.4 A0 S0", "G0 A0.1\nG92 A0\nG0 A360\nG92.4 A0 S0\n");
    assert_eq!(state(&p).shift[3], 0.1);
}

/// Makera's "G92.4 A0 R0": whole turns are dropped, then A goes to 0 as a G0,
/// by what is left, the sign kept.
fn returning(text: &str) -> Program {
    let dialect = Dialect { return_a: Some("G92.4 A0 R0".to_string()), ..Dialect::default() };
    parse_with(text, ZERO, &dialect)
}

#[test]
fn the_return_a_line_drops_whole_turns_and_goes_to_a_zero_by_the_rest() {
    // (A before, where it is on the machine after, and so how far it turns)
    for (before, end) in [(725.0, 720.0), (-10.0, 0.0), (-370.0, -360.0), (360.0, 360.0)] {
        let p = returning(&format!("G0 X1 Y2 Z3 A{before}\ng92.4 r0 a0 (home A)\nG0 X2 A0\n"));
        let m = &p.moves[1];
        assert_eq!((m.motion, m.start[3], m.end[3]), (Motion::Rapid, before, end), "{before}");
        assert_eq!((m.start[0], m.end), (1.0, [1.0, 2.0, 3.0, end]), "{before}");
        let content = LineContent::Move { id: 1, has_other_commands: true };
        assert_eq!(p.lines[1].content, content, "never edited or removed");
        assert_eq!((state(&p).shift[3], p.moves[2].end[3]), (end, end), "{before}");
    }
}

#[test]
fn the_return_a_line_from_an_unknown_a_leaves_the_program_at_a_zero() {
    let p = returning("G0 X1 A725\nG28\nG92.4 A0 R0\nG0 X2 Y0 Z0\nG1 A5 F10\n");
    assert_eq!(p.lines[2].content, LineContent::Barrier);
    let m = p.moves.last().unwrap();
    assert_eq!((m.start[3], m.end[3], m.certain[3]), (0.0, 5.0, true));
}

#[test]
fn a_return_a_setting_must_name_a_zero() {
    for setting in ["G92.4 R0", "G92.4 A90 R0"] {
        let dialect = Dialect { return_a: Some(setting.to_string()), ..Dialect::default() };
        assert!(parse("G0 X1\n", ZERO, &dialect).is_err(), "{setting}");
    }
}

// ---------------------------------------------------------------- inverse time feed

fn move_feeds(text: &str) -> Vec<Option<Feed>> {
    run(text).moves.iter().map(|m| m.feed).collect()
}

#[track_caller]
fn assert_error_at(text: &str, line: u32, what: &str) {
    let error = parse(text, ZERO, &Dialect::default()).expect_err(text);
    assert_eq!(error.line, Some(line), "{text:?}");
    assert!(error.message.contains(what), "{text:?}: {}", error.message);
}

#[test]
fn f_in_g93_is_one_over_the_minutes_of_the_move() {
    let text = "G93\nG1 X10 F2\nX20 F4\nG2 X30 I5 F0.5\nG0 X0\nG3 I5 F8\n";
    let minutes = |m| Some(Feed::Minutes(m));
    assert_eq!(move_feeds(text), [minutes(0.5), minutes(0.25), minutes(2.0), None, minutes(0.125)]);
}

#[test]
fn every_feed_line_in_g93_needs_an_f_of_its_own() {
    let cases = [
        ("G1", ["X20", "G1 X20", "G1", "G1 G90", "G2 X20 I5", "A90", "X10"].as_slice()),
        ("G2", ["X20 I5", "G3 I5", "I5", "G1 X10"].as_slice()),
    ];
    for (first, lines) in cases {
        for line in lines {
            let text = format!("G93\n{first} X10 I5 F2\n{line}\n");
            assert_error_at(&text.replace("G1 X10 I5", "G1 X10"), 2, "needs an F of its own in G93");
        }
    }
    assert_error_at("F100\nG93 G1 X1\n", 1, "needs an F of its own in G93");
}

#[test]
fn f_of_zero_or_less_in_g93_is_an_error() {
    assert_error_at("G93\nG1 X1 F0\n", 1, "F");
    assert_error_at("G93\nG1 X1 F-2\n", 1, "F");
    // Its minutes are no number.
    let tiny = format!("G93\nG1 X1 F0.{}1\n", "0".repeat(320));
    assert_error_at(&tiny, 1, "F");
}

#[test]
fn g0_and_lines_that_move_nothing_ignore_f_in_g93() {
    assert_eq!(move_feeds("G93\nF0\nF7\nG0 X1 F0\nG0 X2 F9\n"), [None, None]);
    assert_eq!(content("G93\nF7\n"), LineContent::ModeOnly);
    assert_eq!(state(&run("G93\nF7\n")).feed, None);
    assert_eq!(state(&run("G93\nG1 X1 F7\n")).feed, None);
}

#[test]
fn a_change_of_the_feed_mode_forgets_f() {
    assert_error_at("G1 X1 F100\nG93\nG94\nG1 X2\n", 3, "feed");
    assert_error_at("F100\nG93\nG1 X2\n", 2, "needs an F of its own");
    assert_error_at("G93\nG1 X1 F2\nG94\nX2\n", 3, "feed");
    let p = run("G93\nG1 X1 F2\nG94 F300\nG1 X2\n");
    assert_eq!(p.moves[1].feed, Some(Feed::Speed(300.0)));
    assert!(state(&run("F100\nG93\n")).inverse_time);
    assert_eq!(state(&run("F100\nG93\nG94\n")).feed, None);
    assert_eq!(state(&run("F100\nG93\nG94\n")).written_feed, None);
    // The mode it is in already is no change.
    assert_eq!(state(&run("F100\nG94\n")).feed, Some(100.0));
    assert_eq!(state(&run("G93\nG93\n")).inverse_time, true);
}

#[test]
fn f_in_g93_is_not_converted_from_inches_and_not_by_the_axes() {
    let p = run("G20\nG93\nG1 X1 F2\nA90 F4\nX2 A180 F5\n");
    let got: Vec<Option<Feed>> = p.moves.iter().map(|m| m.feed).collect();
    assert_eq!(got, [0.5, 0.25, 0.2].map(|m| Some(Feed::Minutes(m))));
}

#[test]
fn g93_and_g94_are_modes_not_barriers() {
    for line in ["G93", "G94"] {
        assert_eq!(content(&format!("{line}\n")), LineContent::ModeOnly, "{line}");
        assert_move_flag(&format!("{line} G1 X10 F2"), false);
    }
    assert_refused(&["G93 G94", "G93 G93 G1 X1 F2"]);
}

#[test]
fn g93_is_refused_where_g0_has_its_own_feed() {
    let smoothie = Dialect { rapid_has_own_feed: true, ..Dialect::default() };
    for text in ["G93\n", "G0 X1\nG93 G1 X2 F2\n"] {
        let error = parse(text, ZERO, &smoothie).expect_err(text);
        assert!(error.message.contains("G93"), "{}", error.message);
        assert!(error.message.contains("ignores"), "{}", error.message);
    }
    assert!(parse("G94\nG1 X1 F5\n", ZERO, &smoothie).is_ok());
}

// ---------------------------------------------------------------- the community Makera firmware

/// As the community Carvera firmware: G0 has a speed of its own that no F
/// changes for longer than its line, G93 works and G20 halts.
fn community() -> Dialect {
    Dialect {
        rapid_has_own_feed: true,
        seek_rate: Some(2000.0),
        drop_turns: Some("G92.4 A0 S0".to_string()),
        return_a: Some("G92.4 A0 R0".to_string()),
        ..Dialect::default()
    }
}

#[test]
fn an_f_on_a_g0_line_counts_for_that_line_only() {
    let text = "G1 X1 F500\nG0 X2 F3000\nG0 X3\nX4 F100\nX5\nG1 X6\nG0 F60\nG0 X7\n";
    let program = parse_with(text, ZERO, &community());
    let feeds: Vec<Option<Feed>> = program.moves.iter().map(|m| m.feed).collect();
    let (cut, rapid) = (|f| Some(Feed::Speed(f)), |f| Some(Feed::Rapid(f)));
    assert_eq!(feeds, [cut(500.0), rapid(3000.0), None, rapid(100.0), None, cut(500.0), None]);
    for line in &program.lines {
        assert_eq!(line.state_after.rapid_feed, None, "{}", line.text);
    }
    // A line with only an F is a G1, as in the stock firmware.
    let program = parse_with("G0 X1\nF600\nX2\n", ZERO, &community());
    assert_eq!(program.moves[1].feed, cut(600.0));
}

#[test]
fn g93_is_accepted_where_g0_has_a_seek_rate() {
    let text = "G0 X0 Y0 Z0 A0\nG93\nG1 X10 F2\nA90 F4\nG0 X0\nG2 X10 I5 F1\nG94\nF100\nG1 X20\n";
    let program = parse_with(text, ZERO, &community());
    let feeds: Vec<Option<Feed>> = program.moves.iter().map(|m| m.feed).collect();
    let minutes = |m| Some(Feed::Minutes(m));
    assert_eq!(&feeds[1..], [minutes(0.5), minutes(0.25), None, minutes(1.0), Some(Feed::Speed(100.0))]);
    // A G0 in G93 takes its F as mm/min.
    let program = parse_with("G0 X0 Y0 Z0\nG93\nG0 X9 F900\n", ZERO, &community());
    assert_eq!(program.moves[1].feed, Some(Feed::Rapid(900.0)));
}

#[test]
fn what_the_community_firmware_halts_at_or_drops_is_refused() {
    for line in [
        // G93 without an F of its own, or with F0.
        "G93\nG1 X1", "G93\nX1", "G93\nG2 X10 I5", "G93\nG1", "G1 X1 F0", "G0 X1 F0", "G0 F0",
        // Inches.
        "G20", "G0 X1 G20",
        // Variables, expressions and O-codes.
        "#1=5", "#101 = 2", "G1 X#1 F100", "G1 X[1+2] F100", "G1 X1+2 F100", "G1 X10-5 F100",
        "G1 X2^2 F100", "O100 sub", "O100 endsub", "O100 call", "o100 call", "O1 while [#1 lt 2]",
        "O1 if [1]",
        // Offsets, rotation and cutter compensation.
        "G10 L2 P1 X5", "G10 L2 P1 R90", "G10 L20 P0 A0", "G41 D1", "G42", "G55", "G59.1", "G68 R90",
        "G38.2 Z-5 F100", "G28.3 X0", "G92.3 X0", "G92.4 X0", "G92.4 A0 S1", "G92.4 A5 R0", "M98 P1",
        // A radius is ignored by the firmware, which reads I, J and K alone.
        "G2 X10 R5 F100",
    ] {
        let text = format!("G0 X0 Y0 Z0 A0\nF100\n{line}\n");
        let error = parse(&text, ZERO, &community()).expect_err(&text);
        assert_eq!(error.line, Some(1 + line.lines().count() as u32), "{line}: {error}");
    }
    for line in ["G21", "G1 X1 (a #1)", "G40", "G93\nG1 X1 F1", "G93\nG0 X1", "G93\nF5", "M30", "O100"] {
        let text = format!("G0 X0 Y0 Z0 A0\nF100\n{line}\n");
        assert!(parse(&text, ZERO, &community()).is_ok(), "{line}");
    }
}

/// Robot.cpp of the community firmware: S drops whole turns only where the work
/// A is beyond one, and R turns back to zero by what is left.
#[test]
fn g92_4_means_the_same_in_the_community_firmware() {
    let run = |text: &str| parse_with(text, ZERO, &community());
    let program = run("G0 X0 Y0 Z9 A0\nG0 A100\nG92.4 A0 S0\nG0 A-300\nG92.4 A0 S0\n");
    assert_eq!(state(&program).shift[3], 0.0);
    let program = run("G0 X0 Y0 Z9 A0\nG0 A-730\nG92.4 A0 S0\nG0 A0\n");
    assert_eq!(last_move(&program).start[3], last_move(&program).end[3] - 10.0);
    let program = run("G0 X0 Y0 Z9 A0\nG0 A370\nG92.4 A0 R0\n");
    let back = last_move(&program);
    assert_eq!((back.end[3] - back.start[3], back.feed), (-10.0, None));
}
