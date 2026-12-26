//! Tests for the optimize module, written from clarified_architecture.txt
//! sections 6.1 and 6.2 and interfaces.txt.
//!
//! Segments and analyses are built by hand, so nothing here depends on the
//! segment, cut or sim modules. Each move is described by one string with one
//! letter per equal segment:
//!   a  air (also a G0 that cuts nothing)
//!   o  contact
//!   c  cutting (on a G0: a rapid that cuts)
//! An empty string is a move without segments.

use camulator::analysis::{Analysis, Class, SegmentResult};
use camulator::gcode::{parse, Motion, Program};
use camulator::geom::{Axes, Pose};
use camulator::machine::{Dialect, FeedRule, Machine, RotaryAxis};
use camulator::optimize::{
    line_fates, plan, Cursor, Edit, LineFate, OptimizeSettings, Plan, Replacement,
};
use camulator::segment::{Path, Segment};
use camulator::stock::{Stock, StockShape, ZZero};

const ZERO: Axes = [0.0; 4];
/// Ten one mm segments of air on a 10 mm move.
const AIR10: &str = "aaaaaaaaaa";

// ---------------------------------------------------------------- fixtures

fn table() -> RotaryAxis {
    // A turn counts as the circumference alone, at least that of radius 1.
    let feed_rule = FeedRule { extra: 0.0, min_radius: 1.0, rotary_only_max: 360.0 };
    RotaryAxis { center: [0.0; 2], reversed: false, feed_rule }
}

/// A 4 axis machine whose G0 is straight.
fn machine() -> Machine {
    Machine {
        name: "test".into(),
        notes: String::new(),
        rotary: Some(table()),
        max_rate: [3000.0, 3000.0, 1000.0, 3600.0],
        rapid_is_straight: true,
        decimals: 3,
        dialect: Dialect::default(),
    }
}

/// G0 is not straight, so only a move along one axis can become a G0 in place:
/// runs of moves along two or more are relinked.
fn dogleg() -> Machine {
    Machine {
        rapid_is_straight: false,
        ..machine()
    }
}

/// Program Z0 is the top surface, so the clearance plane is Z = clearance.
fn stock() -> Stock {
    Stock {
        shape: StockShape::Box {
            x: 100.0,
            y: 40.0,
            z: 10.0,
        },
        z_zero: ZZero::Surface,
        xy_zero: [0.0, 20.0],
    }
}

fn settings() -> OptimizeSettings {
    OptimizeSettings {
        min_air_run: 5.0,
        lead_in: 1.0,
        clearance: 5.0,
        plunge_gap: 1.0,
        plunge_feed: 200.0,
    }
}

fn parsed(text: &str, start: Axes) -> Program {
    parse(text, start, &Dialect::default()).unwrap_or_else(|e| panic!("{e} in {text:?}"))
}

/// Most programs here state no start position, so every move is taken to start
/// from a certain one. The rule itself is tested with `parsed`.
fn program_from(text: &str, start: Axes) -> Program {
    let mut program = parsed(text, start);
    program.moves.iter_mut().for_each(|m| m.certain = [true; 4]);
    program
}

fn program(text: &str) -> Program {
    program_from(text, ZERO)
}

fn analysed(program: &Program, classes: &[&str]) -> (Vec<Segment>, Analysis) {
    assert_eq!(
        program.moves.len(),
        classes.len(),
        "one class string per move"
    );
    let mut segments = Vec::new();
    let mut results = Vec::new();
    let mut rapid_cuts = Vec::new();
    for (m, letters) in program.moves.iter().zip(classes) {
        let turned = (m.end[3] - m.start[3]).abs();
        let travel = if m.path_mm() > 0.0 {
            m.path_mm()
        } else {
            turned
        };
        let count = letters.len();
        for (i, letter) in letters.chars().enumerate() {
            let id = segments.len() as u32 + 1;
            let (t0, t1) = (i as f64 / count as f64, (i + 1) as f64 / count as f64);
            let pose = Pose {
                tip: [0.0; 3],
                axis: [0.0, 0.0, 1.0],
            };
            let rapid = m.motion == Motion::Rapid;
            segments.push(Segment {
                id,
                move_id: m.id,
                line: m.line,
                t0,
                t1,
                start: m.at(t0),
                end: m.at(t1),
                path: Path::Straight {
                    start: pose,
                    end: pose,
                },
                rapid,
                tool: m.tool,
                length: travel / count as f64,
                minutes: 0.01,
            });
            let class = match letter {
                'a' => Class::Air,
                'o' => Class::Contact,
                'c' => Class::Cutting,
                other => panic!("unknown class {other}"),
            };
            if rapid && class == Class::Cutting {
                rapid_cuts.push(id);
            }
            let volume = if class == Class::Cutting { 1.0 } else { 0.0 };
            results.push(SegmentResult {
                class,
                volume,
                load: volume * 100.0,
            });
        }
    }
    (
        segments,
        Analysis {
            results,
            rapid_cuts,
        },
    )
}

fn plan_on(
    program: &Program,
    classes: &[&str],
    machine: &Machine,
    stock: &Stock,
    settings: &OptimizeSettings,
) -> Plan {
    let (segments, analysis) = analysed(program, classes);
    plan(program, &segments, &analysis, machine, stock, settings).unwrap_or_else(|e| panic!("{e}"))
}

/// The plan on the straight-G0 machine with the default settings.
fn planned(text: &str, classes: &[&str]) -> Plan {
    plan_on(
        &program(text),
        classes,
        &machine(),
        &stock(),
        &settings(),
    )
}

/// The same on the machine that must relink.
fn relinked(text: &str, classes: &[&str]) -> Plan {
    plan_on(&program(text), classes, &dogleg(), &stock(), &settings())
}

fn edit(from: (u32, f64), to: (u32, f64), replacement: Replacement) -> Edit {
    Edit {
        from: Cursor {
            move_id: from.0,
            t: from.1,
        },
        to: Cursor {
            move_id: to.0,
            t: to.1,
        },
        replacement,
    }
}

fn rapid(from: (u32, f64), to: (u32, f64)) -> Edit {
    edit(from, to, Replacement::Rapid)
}

/// A relink at the default plunge feed.
fn relink(from: (u32, f64), to: (u32, f64), clear_z: f64, plunge_from_z: f64) -> Edit {
    let replacement = Replacement::Relink {
        clear_z,
        plunge_from_z,
        plunge_feed: 200.0,
    };
    edit(from, to, replacement)
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-9
}

fn same_edit(a: &Edit, b: &Edit) -> bool {
    let cursor = |a: Cursor, b: Cursor| a.move_id == b.move_id && close(a.t, b.t);
    let replacement = match (&a.replacement, &b.replacement) {
        (Replacement::Rapid, Replacement::Rapid) => true,
        (
            Replacement::Relink {
                clear_z: c1,
                plunge_from_z: p1,
                plunge_feed: f1,
            },
            Replacement::Relink {
                clear_z: c2,
                plunge_from_z: p2,
                plunge_feed: f2,
            },
        ) => close(*c1, *c2) && close(*p1, *p2) && close(*f1, *f2),
        _ => false,
    };
    cursor(a.from, b.from) && cursor(a.to, b.to) && replacement
}

#[track_caller]
fn assert_plan(actual: Plan, expected: &[Edit]) {
    let same = actual.edits.len() == expected.len()
        && actual
            .edits
            .iter()
            .zip(expected)
            .all(|(a, b)| same_edit(a, b));
    assert!(same, "got {:#?}\nexpected {expected:#?}", actual.edits);
}

// ---------------------------------------------------------------- nothing to do

#[test]
fn a_program_that_only_cuts_gives_an_empty_plan() {
    assert_plan(planned("G1 X10 F600\n", &["cccccccccc"]), &[]);
}

#[test]
fn an_empty_program_gives_an_empty_plan() {
    assert_plan(planned("", &[]), &[]);
}

#[test]
fn contact_is_never_touched() {
    assert_plan(planned("G1 X10 F600\n", &["oooooooooo"]), &[]);
    assert_plan(relinked("G1 X10 F600\n", &["oooooooooo"]), &[]);
}

#[test]
fn rapids_alone_are_not_a_run() {
    let text = "G0 X10\nG0 X20\nG0 Y30\n";
    assert_plan(planned(text, &[AIR10, AIR10, AIR10]), &[]);
    assert_plan(relinked(text, &[AIR10, AIR10, AIR10]), &[]);
}

// ---------------------------------------------------------------- runs

#[test]
fn an_air_move_becomes_one_rapid() {
    assert_plan(planned("G1 X10 F600\n", &[AIR10]), &[rapid((0, 0.0), (0, 1.0))]);
}

#[test]
fn a_run_ends_before_the_first_cutting_segment() {
    // 8 air, 1 mm given back: 7 of 10 segments.
    assert_plan(
        planned("G1 X10 F600\n", &["aaaaaaaacc"]),
        &[rapid((0, 0.0), (0, 0.7))],
    );
}

#[test]
fn a_run_ends_before_the_first_contact_segment() {
    assert_plan(
        planned("G1 X10 F600\n", &["aaaaaaaaoo"]),
        &[rapid((0, 0.0), (0, 0.7))],
    );
}

#[test]
fn a_run_starts_at_the_first_air_segment_after_a_cut() {
    assert_plan(
        planned("G1 X10 F600\n", &["ccaaaaaaaa"]),
        &[rapid((0, 0.2), (0, 1.0))],
    );
}

#[test]
fn contact_between_two_runs_is_kept() {
    // Segments 0-6 air, 7 contact, 8-15 air. The first run gives back one.
    assert_plan(
        planned("G1 X16 F600\n", &["aaaaaaaoaaaaaaaa"]),
        &[
            rapid((0, 0.0), (0, 6.0 / 16.0)),
            rapid((0, 0.5), (0, 1.0)),
        ],
    );
}

#[test]
fn a_g0_that_cuts_ends_a_run_without_lead_in() {
    assert_plan(
        planned(
            "G1 X10 F600\nG0 X20\nG1 X30\n",
            &[AIR10, "aaaaacaaaa", AIR10],
        ),
        &[rapid((0, 0.0), (0, 1.0)), rapid((2, 0.0), (2, 1.0))],
    );
}

#[test]
fn a_g0_joins_a_run() {
    // Three lines, so a relink. End X30 Z0.
    assert_plan(
        planned("G1 X10 F600\nG0 X20\nG1 X30\n", &[AIR10, AIR10, AIR10]),
        &[relink((0, 0.0), (2, 1.0), 5.0, 1.0)],
    );
}

#[test]
fn a_g0_does_not_start_a_run() {
    assert_plan(
        planned("G0 X10\nG1 X20 F600\n", &[AIR10, AIR10]),
        &[rapid((1, 0.0), (1, 1.0))],
    );
    assert_plan(
        planned("G1 X10 F600\nG0 X20\nG1 X30\n", &["cccccccccc", AIR10, AIR10]),
        &[rapid((2, 0.0), (2, 1.0))],
    );
}

#[test]
fn several_runs_give_edits_in_program_order() {
    let classes = [AIR10, "cccccccccc", AIR10, "oooooooooo", AIR10];
    let text = "G1 X10 F600\nG1 X20\nG1 X30\nG1 X40\nG1 X50\n";
    // The runs before a cut and before contact give back 1 mm.
    assert_plan(
        planned(text, &classes),
        &[
            rapid((0, 0.0), (0, 0.9)),
            rapid((2, 0.0), (2, 0.9)),
            rapid((4, 0.0), (4, 1.0)),
        ],
    );
}

// ---------------------------------------------------------------- barriers

const BARRIERS: &[&str] = &[
    "M0", "M3", "M5", "M8", "M9", "T2", "M6 T2", "T2 M6", "S9000", "G4 P1", "G54", "G40", "G43 H1",
    "G49", "G80", "G91.1", "G94", "G61", "G64", "G92 X10", "G92.1", "O100", "%", "G5.5",
];

#[test]
fn air_is_never_joined_across_a_barrier() {
    for barrier in BARRIERS {
        // G80 clears the motion mode, so the second move names it.
        let text = format!("G1 X10 F600\n{barrier}\nG1 X20\n");
        let program = program(&text);
        let actual = plan_on(&program, &[AIR10, AIR10], &machine(), &stock(), &settings());
        // The next segment is a feed, so the first run gives back 1 mm.
        let expected = [rapid((0, 0.0), (0, 0.9)), rapid((1, 0.0), (1, 1.0))];
        assert_eq!(actual.edits.len(), 2, "{barrier}: {:?}", actual.edits);
        assert!(
            actual.edits.iter().zip(&expected).all(|(a, b)| same_edit(a, b)),
            "{barrier}: {:?}",
            actual.edits
        );
    }
}

#[test]
fn a_position_lost_to_g28_separates_runs() {
    // The G0 after G28 is from an unknown position: a barrier, not a move.
    assert_plan(
        planned("G1 X10 F600\nG28\nG0 X0 Y0 Z0\nG1 X10\n", &[AIR10, AIR10]),
        &[rapid((0, 0.0), (0, 0.9)), rapid((1, 0.0), (1, 1.0))],
    );
}

#[test]
fn a_move_with_another_command_is_never_edited() {
    for command in ["M5", "M3", "M8", "S100", "G54", "G94", "T2", "M6"] {
        let program = program(&format!("G1 X10 F600 {command}\n"));
        let actual = plan_on(&program, &[AIR10], &machine(), &stock(), &settings());
        assert!(actual.edits.is_empty(), "{command}: {:?}", actual.edits);
    }
}

#[test]
fn a_move_with_another_command_separates_runs() {
    assert_plan(
        planned("G1 X10 F600\nG1 X20 M5\nG1 X30\n", &[AIR10, AIR10, AIR10]),
        &[rapid((0, 0.0), (0, 0.9)), rapid((2, 0.0), (2, 1.0))],
    );
}

#[test]
fn a_rapid_with_another_command_separates_runs() {
    assert_plan(
        planned("G1 X10 F600\nG0 X20 M8\nG1 X30\n", &[AIR10, AIR10, AIR10]),
        &[rapid((0, 0.0), (0, 1.0)), rapid((2, 0.0), (2, 1.0))],
    );
}

#[test]
fn comments_blank_and_mode_only_lines_do_not_end_a_run() {
    for line in [
        "(a comment)",
        "; another",
        "",
        "N100",
        "F500",
        "G90",
        "G17",
        "G21",
        "G1 F900",
    ] {
        let program = program(&format!("G1 X10 Y1 F600\n{line}\nG1 X20 Y2\n"));
        let actual = plan_on(&program, &[AIR10, AIR10], &dogleg(), &stock(), &settings());
        let expected = relink((0, 0.0), (1, 1.0), 5.0, 1.0);
        assert!(
            actual.edits.len() == 1 && same_edit(&actual.edits[0], &expected),
            "{line:?}: {:?}",
            actual.edits
        );
    }
}

#[test]
fn a_zero_length_move_inside_a_run_does_not_end_it() {
    assert_plan(
        relinked("G1 X10 Y1 F600\nG1 X10\nG1 X20 Y2\n", &[AIR10, "", AIR10]),
        &[relink((0, 0.0), (2, 1.0), 5.0, 1.0)],
    );
}

#[test]
fn a_zero_length_move_beside_a_run_does_not_make_it_several_moves() {
    assert_plan(
        planned("G1 X0 F600\nG1 X10\nG1 X10\n", &["", AIR10, ""]),
        &[rapid((1, 0.0), (1, 1.0))],
    );
}

#[test]
fn a_zero_length_move_does_not_hide_the_cut_after_it() {
    assert_plan(
        planned("G1 X10 F600\nG1 X10\nG1 X20\n", &[AIR10, "", "cccccccccc"]),
        &[rapid((0, 0.0), (0, 0.9))],
    );
}

// ---------------------------------------------------------------- lead-in

fn with_lead_in(lead_in: f64, text: &str, classes: &[&str]) -> Plan {
    let settings = OptimizeSettings {
        lead_in,
        ..settings()
    };
    plan_on(&program(text), classes, &machine(), &stock(), &settings)
}

#[test]
fn lead_in_gives_back_whole_segments() {
    let text = "G1 X12 F600\n";
    // (lead-in, segments left of the 10 air ones out of 12)
    for (lead_in, left) in [(0.0, 10.0), (0.5, 9.0), (1.0, 9.0), (1.5, 8.0), (2.0, 8.0)] {
        let actual = with_lead_in(lead_in, text, &["aaaaaaaaaacc"]);
        assert_plan(actual, &[rapid((0, 0.0), (0, left / 12.0))]);
    }
}

#[test]
fn lead_in_crosses_move_borders() {
    let text = "G1 X8 F600\nG1 X10\nG1 X12\n";
    let classes = ["aaaaaaaa", "aa", "cc"];
    // 3 mm: both of move 1 and one of move 0. What is left is one move.
    assert_plan(
        with_lead_in(3.0, text, &classes),
        &[rapid((0, 0.0), (0, 0.875))],
    );
    // 2 mm: exactly move 1.
    assert_plan(
        with_lead_in(2.0, text, &classes),
        &[rapid((0, 0.0), (0, 1.0))],
    );
}

#[test]
fn lead_in_stops_at_a_g0() {
    // 3 mm wanted, the feed after the G0 has only 1. The run then ends with the
    // G0, so the relink goes down to its end and has no plunge feed.
    let text = "G1 X10 F600\nG0 X12\nG1 X13\nG1 X15\n";
    assert_plan(
        with_lead_in(3.0, text, &[AIR10, "aa", "a", "cc"]),
        &[relink((0, 0.0), (1, 1.0), 5.0, 0.0)],
    );
}

#[test]
fn a_run_that_ends_with_a_g0_keeps_the_g0_before_a_cut() {
    let text = "G1 X10 F600\nG0 X12\nG1 X15\n";
    assert_plan(
        planned(text, &[AIR10, "aa", "ccc"]),
        &[relink((0, 0.0), (1, 1.0), 5.0, 0.0)],
    );
}

#[test]
fn there_is_no_lead_in_at_the_end_of_the_program() {
    assert_plan(
        with_lead_in(3.0, "G1 X10 F600\n", &[AIR10]),
        &[rapid((0, 0.0), (0, 1.0))],
    );
}

#[test]
fn there_is_no_lead_in_before_a_g0() {
    assert_plan(
        with_lead_in(3.0, "G1 X10 F600\nG0 X12\n", &[AIR10, "cc"]),
        &[rapid((0, 0.0), (0, 1.0))],
    );
}

#[test]
fn lead_in_applies_across_a_barrier_line() {
    for barrier in ["M8", "M5\nM3 S100", "T2\nM6", "G4 P1", "G54"] {
        let text = format!("G1 X10 F600\n{barrier}\nG1 X20\n");
        let actual = with_lead_in(3.0, &text, &[AIR10, "cccccccccc"]);
        assert_plan(actual, &[rapid((0, 0.0), (0, 0.7))]);
    }
}

#[test]
fn lead_in_applies_before_a_move_that_is_a_barrier() {
    for classes in ["cccccccccc", "oooooooooo", AIR10] {
        assert_plan(
            with_lead_in(3.0, "G1 X10 F600\nG1 X20 M8\n", &[AIR10, classes]),
            &[rapid((0, 0.0), (0, 0.7))],
        );
    }
}

#[test]
fn lead_in_applies_before_the_feed_after_lines_that_lose_the_position() {
    // Neither G28 nor the G0 after it has segments.
    assert_plan(
        planned(
            "G1 X10 F600\nG28\nG0 X10 Y0 Z0\nG1 X20\n",
            &[AIR10, "cccccccccc"],
        ),
        &[rapid((0, 0.0), (0, 0.9))],
    );
}

#[test]
fn there_is_no_lead_in_before_a_g0_behind_a_barrier() {
    for text in [
        "G1 X10 F600\nM8\nG0 X12\nG1 X20\n",
        "G1 X10 F600\nG0 X12 M8\nG1 X20\n",
    ] {
        assert_plan(
            with_lead_in(3.0, text, &[AIR10, "aa", "cccccccc"]),
            &[rapid((0, 0.0), (0, 1.0))],
        );
    }
}

#[test]
fn there_is_no_lead_in_when_only_barriers_follow() {
    assert_plan(
        with_lead_in(3.0, "G1 X10 F600\nM5\nM2\nG1 X20\n", &[AIR10]),
        &[rapid((0, 0.0), (0, 1.0))],
    );
}

#[test]
fn a_lead_in_across_a_barrier_stops_at_a_g0() {
    // 1 mm of feed is given back, then the G0.
    let text = "G1 X10 F600\nG0 X12\nG1 X13\nM8\nG1 X15\n";
    assert_plan(
        with_lead_in(3.0, text, &[AIR10, "aa", "a", "cc"]),
        &[relink((0, 0.0), (1, 1.0), 5.0, 0.0)],
    );
}

#[test]
fn the_minimum_applies_after_a_lead_in_across_a_barrier() {
    assert_plan(
        planned("G1 X5 F600\nM8\nG1 X15\n", &["aaaaa", "cccccccccc"]),
        &[],
    );
}

#[test]
fn lead_in_applies_before_a_cut_that_follows_a_comment() {
    assert_plan(
        planned("G1 X10 F600\n(next)\nG1 X20\n", &[AIR10, "cccccccccc"]),
        &[rapid((0, 0.0), (0, 0.9))],
    );
}

// ---------------------------------------------------------------- minimum length

#[test]
fn a_run_exactly_at_the_minimum_after_the_lead_in_is_replaced() {
    // 6 air, 1 given back, 5 left.
    assert_plan(
        planned("G1 X10 F600\n", &["aaaaaacccc"]),
        &[rapid((0, 0.0), (0, 0.5))],
    );
}

#[test]
fn a_run_shorter_than_the_minimum_after_the_lead_in_is_ignored() {
    // 5 air is long enough, but only 4 are left after the lead-in.
    assert_plan(planned("G1 X10 F600\n", &["aaaaaccccc"]), &[]);
}

#[test]
fn the_minimum_is_inclusive_without_a_lead_in_too() {
    assert_plan(
        planned("G1 X10 F600\n", &["cccccaaaaa"]),
        &[rapid((0, 0.5), (0, 1.0))],
    );
    assert_plan(planned("G1 X10 F600\n", &["ccccccaaaa"]), &[]);
}

#[test]
fn rapid_travel_does_not_count_toward_the_minimum() {
    // 4 mm of feed and 26 mm of G0.
    assert_plan(planned("G1 X4 F600\nG0 X30\n", &["aaaa", AIR10]), &[]);
}

#[test]
fn the_feed_of_several_moves_adds_up_to_the_minimum() {
    assert_plan(
        planned("G1 X3 F600\nG0 X20\nG1 X22\n", &["aaa", AIR10, "aa"]),
        &[relink((0, 0.0), (2, 1.0), 5.0, 1.0)],
    );
}

#[test]
fn a_lead_in_that_takes_the_whole_run_leaves_no_edit() {
    let settings = OptimizeSettings {
        min_air_run: 0.0,
        lead_in: 20.0,
        ..settings()
    };
    let program = program("G1 X12 F600\n");
    let actual = plan_on(&program, &["aaaaaaaaaacc"], &machine(), &stock(), &settings);
    assert_plan(actual, &[]);
}

// ---------------------------------------------------------------- what replaces a run

#[test]
fn a_straight_move_with_rotation_becomes_a_rapid_along_the_same_path() {
    assert_plan(
        planned("G1 X10 A90 F600\n", &[AIR10]),
        &[rapid((0, 0.0), (0, 1.0))],
    );
}

#[test]
fn a_rotary_only_move_in_air_becomes_a_rapid() {
    assert_plan(
        planned("G1 A90 F600\n", &[AIR10]),
        &[rapid((0, 0.0), (0, 1.0))],
    );
}

#[test]
fn a_crooked_rapid_means_a_relink_even_within_one_move() {
    // End X10 Y1 Z0: travel at 5, plunge from 0 + 1.
    assert_plan(
        relinked("G1 X10 Y1 F600\n", &[AIR10]),
        &[relink((0, 0.0), (0, 1.0), 5.0, 1.0)],
    );
}

#[test]
fn a_relink_that_is_not_faster_is_left_out() {
    // From X0 Y0 to X10 Y1 at Z0: up 5 mm and down 4 mm at 1000 mm/min, across 10 mm
    // at 3000, and a plunge of 1 mm at 200.
    let relinked = 9.0 / 1000.0 + 10.0 / 3000.0 + 1.0 / 200.0;
    let program = program("G1 X10 Y1 F600\n");
    let (mut segments, analysis) = analysed(&program, &[AIR10]);
    let mut plan_of = |minutes: f64| {
        segments.iter_mut().for_each(|s| s.minutes = minutes / 10.0);
        plan(&program, &segments, &analysis, &dogleg(), &stock(), &settings()).unwrap()
    };
    assert_plan(plan_of(relinked - 1e-6), &[]);
    assert_plan(plan_of(relinked + 1e-6), &[relink((0, 0.0), (0, 1.0), 5.0, 1.0)]);
}

#[test]
fn an_arc_in_air_is_relinked() {
    // Half a circle of radius 5: 15.7 mm.
    let classes = ["aaaaaaaaaaaaaaaa"];
    assert_plan(
        planned("G2 X10 I5 F600\n", &classes),
        &[relink((0, 0.0), (0, 1.0), 5.0, 1.0)],
    );
}

#[test]
fn part_of_an_arc_is_relinked() {
    // 16 segments of 0.98 mm; 12 air, 2 given back to reach 1 mm.
    assert_plan(
        planned("G2 X10 I5 F600\n", &["aaaaaaaaaaaacccc"]),
        &[relink((0, 0.0), (0, 10.0 / 16.0), 5.0, 1.0)],
    );
}

#[test]
fn the_plunge_feed_and_gap_come_from_the_settings() {
    let settings = OptimizeSettings {
        plunge_gap: 2.5,
        plunge_feed: 75.0,
        ..settings()
    };
    let program = program("G1 X10 Z-3 F600\n");
    let actual = plan_on(&program, &[AIR10], &dogleg(), &stock(), &settings);
    let replacement = Replacement::Relink {
        clear_z: 5.0,
        plunge_from_z: -0.5, // -3 + 2.5
        plunge_feed: 75.0,
    };
    assert_plan(actual, &[edit((0, 0.0), (0, 1.0), replacement)]);
}

#[test]
fn clear_z_is_the_start_of_the_run_when_that_is_higher() {
    let program = program_from("G1 X10 Z0 F600\n", [0.0, 0.0, 8.0, 0.0]);
    let actual = plan_on(&program, &[AIR10], &dogleg(), &stock(), &settings());
    assert_plan(actual, &[relink((0, 0.0), (0, 1.0), 8.0, 1.0)]);
}

#[test]
fn clear_z_is_the_end_of_the_run_when_that_is_higher() {
    // Plunge from 9 + 1, held down to clear_z.
    assert_plan(
        relinked("G1 X10 Z9 F600\n", &[AIR10]),
        &[relink((0, 0.0), (0, 1.0), 9.0, 9.0)],
    );
}

#[test]
fn clear_z_uses_the_start_of_the_run_not_of_the_move() {
    // Z goes 20 to 0; the run starts half way, at Z10.
    let program = program_from("G1 X10 Z0 F600\n", [0.0, 0.0, 20.0, 0.0]);
    let classes = ["ccccccccccaaaaaaaaaa"];
    let actual = plan_on(&program, &classes, &dogleg(), &stock(), &settings());
    assert_plan(actual, &[relink((0, 0.5), (0, 1.0), 10.0, 1.0)]);
}

#[test]
fn a_height_in_the_middle_of_a_run_does_not_raise_clear_z() {
    assert_plan(
        planned(
            "G1 Z30 F600\nG1 X10 Z0\n",
            &["aaaaaaaaaa", "aaaaaaaaaa"],
        ),
        &[relink((0, 0.0), (1, 1.0), 5.0, 1.0)],
    );
}

#[test]
fn plunge_from_z_is_at_most_clear_z() {
    let settings = OptimizeSettings {
        clearance: 0.5,
        ..settings()
    };
    let program = program("G1 X10 Y1 F600\n");
    let actual = plan_on(&program, &[AIR10], &dogleg(), &stock(), &settings);
    assert_plan(actual, &[relink((0, 0.0), (0, 1.0), 0.5, 0.5)]);
}

#[test]
fn a_run_that_ends_with_a_g0_plunges_from_its_end() {
    assert_plan(
        planned("G1 X10 F600\nG0 X20 Z-2\n", &[AIR10, AIR10]),
        &[relink((0, 0.0), (1, 1.0), 5.0, -2.0)],
    );
}

// ---------------------------------------------------------------- G0 in place

/// Plans on the crooked machine, all air, each move taking these minutes now.
fn crooked_with_minutes(text: &str, minutes: &[f64]) -> Plan {
    let program = program(text);
    let (mut segments, analysis) = analysed(&program, &vec![AIR10; minutes.len()]);
    for s in &mut segments {
        s.minutes = minutes[s.move_id as usize] / 10.0;
    }
    plan(&program, &segments, &analysis, &dogleg(), &stock(), &settings()).unwrap()
}

#[test]
fn moves_along_one_axis_become_g0_in_place_although_g0_is_crooked() {
    // Three G0 of 10 mm at 3000: 0.01 min. A relink to X0 Y10 lifts 5 mm,
    // crosses 10 mm, goes down 4 mm and plunges 1 mm: 0.0173 min.
    assert_plan(
        relinked("G1 X10 F600\nG1 Y10\nG1 X0\n", &[AIR10, AIR10, AIR10]),
        &[
            rapid((0, 0.0), (0, 1.0)),
            rapid((1, 0.0), (1, 1.0)),
            rapid((2, 0.0), (2, 1.0)),
        ],
    );
}

#[test]
fn a_move_that_only_turns_becomes_g0_in_place_too() {
    assert_plan(
        relinked("G1 A90 F600\n", &[AIR10]),
        &[rapid((0, 0.0), (0, 1.0))],
    );
}

#[test]
fn a_relink_that_is_shorter_than_g0_in_place_wins() {
    // Six rows of 10 mm and five steps of 1 mm: 0.0217 min as G0. A relink
    // from X0 Y0 to X0 Y5 takes 0.0157.
    let text = "G1 X10 F600\nG1 Y1\nG1 X0\nG1 Y2\nG1 X10\nG1 Y3\nG1 X0\nG1 Y4\n\
                G1 X10\nG1 Y5\nG1 X0\n";
    assert_plan(
        relinked(text, &[AIR10; 11]),
        &[relink((0, 0.0), (10, 1.0), 5.0, 1.0)],
    );
}

#[test]
fn a_move_along_two_axes_stays_between_the_g0_in_place() {
    assert_plan(
        crooked_with_minutes("G1 X10 F600\nG1 X11 Y1\nG1 Y11\n", &[0.1, 0.001, 0.1]),
        &[rapid((0, 0.0), (0, 1.0)), rapid((2, 0.0), (2, 1.0))],
    );
}

#[test]
fn on_equal_time_the_path_is_kept() {
    // The relink ends at X11 Y11: 0.014 + 11 / 3000 min. In place: two G0 of
    // 10 / 3000 and the diagonal, so they are equal when that takes 0.011.
    let of = |diagonal: f64| {
        crooked_with_minutes("G1 X10 F600\nG1 X11 Y1\nG1 Y11\n", &[0.1, diagonal, 0.1])
    };
    let in_place = [rapid((0, 0.0), (0, 1.0)), rapid((2, 0.0), (2, 1.0))];
    assert_plan(of(0.011 - 1e-6), &in_place);
    assert_plan(of(0.011), &in_place);
    assert_plan(of(0.011 + 1e-6), &[relink((0, 0.0), (2, 1.0), 5.0, 1.0)]);
}

#[test]
fn a_part_whose_g0_would_not_be_faster_stays() {
    // 10 mm as G0 takes 1/300 min.
    assert_plan(
        crooked_with_minutes("G1 X10 F600\nG1 Y10\n", &[0.001, 0.1]),
        &[rapid((1, 0.0), (1, 1.0))],
    );
    assert_plan(
        crooked_with_minutes("G1 X10 F600\nG1 Y10\n", &[0.001, 0.001]),
        &[],
    );
}

#[test]
fn g0_and_arcs_in_a_run_stay_as_they_are() {
    for middle in ["G0 X20", "G2 X20 I5"] {
        let text = format!("G1 X10 F600\n{middle}\nG1 X30\n");
        assert_plan(
            crooked_with_minutes(&text, &[0.1, 0.001, 0.1]),
            &[rapid((0, 0.0), (0, 1.0)), rapid((2, 0.0), (2, 1.0))],
        );
    }
}

#[test]
fn g0_in_place_stops_at_the_lead_in() {
    // 7 of 10 segments of the second move are air, 1 mm is given back.
    assert_plan(
        relinked("G1 X10 F600\nG1 Y10\n", &[AIR10, "aaaaaaaccc"]),
        &[rapid((0, 0.0), (0, 1.0)), rapid((1, 0.0), (1, 0.6))],
    );
}

#[test]
fn the_minimum_is_for_the_run_not_for_each_g0_in_place() {
    assert_plan(
        relinked("G1 X3 F600\nG1 Y3\n", &[AIR10, AIR10]),
        &[rapid((0, 0.0), (0, 1.0)), rapid((1, 0.0), (1, 1.0))],
    );
}

// ---------------------------------------------------------------- rotation

/// The corner of the 40 x 10 cross-section: sqrt(20^2 + 5^2).
fn max_radius() -> f64 {
    425.0_f64.sqrt()
}

#[test]
fn with_rotation_the_clearance_is_from_the_largest_radius() {
    // Surface zero is 5 above the axis: radius + clearance - 5 = radius.
    let program = program("G0 A90\nG1 X10 Y1 F600\n");
    let actual = plan_on(&program, &["a", AIR10], &dogleg(), &stock(), &settings());
    assert_plan(actual, &[relink((1, 0.0), (1, 1.0), max_radius(), 1.0)]);
}

#[test]
fn with_rotation_and_a_centerline_zero() {
    let stock = Stock {
        z_zero: ZZero::Centerline,
        ..stock()
    };
    let program = program("G0 A90\nG1 X10 Y1 F600\n");
    let actual = plan_on(&program, &["a", AIR10], &dogleg(), &stock, &settings());
    assert_plan(
        actual,
        &[relink((1, 0.0), (1, 1.0), max_radius() + 5.0, 1.0)],
    );
}

#[test]
fn without_rotation_and_a_centerline_zero() {
    let stock = Stock {
        z_zero: ZZero::Centerline,
        ..stock()
    };
    // Surface at Z5, clearance plane at Z10. The run is at Z0.
    let program = program("G1 X10 Y1 F600\n");
    let actual = plan_on(&program, &[AIR10], &dogleg(), &stock, &settings());
    assert_plan(actual, &[relink((0, 0.0), (0, 1.0), 10.0, 1.0)]);
}

#[test]
fn rotation_anywhere_in_the_program_raises_every_clear_z() {
    let program = program("G1 X10 Y1 F600\nM5\nG0 A45\n");
    let actual = plan_on(&program, &[AIR10, "a"], &dogleg(), &stock(), &settings());
    assert_plan(actual, &[relink((0, 0.0), (0, 1.0), max_radius(), 1.0)]);
}

#[test]
fn a_start_position_away_from_zero_counts_as_rotation() {
    let program = program_from("G1 X10 Y1 F600\n", [0.0, 0.0, 0.0, 30.0]);
    let actual = plan_on(&program, &[AIR10], &dogleg(), &stock(), &settings());
    assert_plan(actual, &[relink((0, 0.0), (0, 1.0), max_radius(), 1.0)]);
}

// ---------------------------------------------------------------- without an A axis

#[test]
fn a_3_axis_machine_can_be_relinked() {
    let machine = Machine {
        rotary: None,
        rapid_is_straight: false,
        ..machine()
    };
    let program = program("G1 X10 Y1 F600\n");
    let (segments, analysis) = analysed(&program, &[AIR10]);
    let plan = plan(&program, &segments, &analysis, &machine, &stock(), &settings()).unwrap();
    assert_plan(plan, &[relink((0, 0.0), (0, 1.0), 5.0, 1.0)]);
}

// ---------------------------------------------------------------- settings

type Field = fn(&mut OptimizeSettings) -> &mut f64;

const FIELDS: [(&str, Field); 5] = [
    ("min_air_run", |s| &mut s.min_air_run),
    ("lead_in", |s| &mut s.lead_in),
    ("clearance", |s| &mut s.clearance),
    ("plunge_gap", |s| &mut s.plunge_gap),
    ("plunge_feed", |s| &mut s.plunge_feed),
];

fn plan_with(settings: &OptimizeSettings, classes: &str) -> camulator::geom::Result<Plan> {
    let program = program("G1 X10 Y1 F600\n");
    let (segments, analysis) = analysed(&program, &[classes]);
    plan(
        &program,
        &segments,
        &analysis,
        &dogleg(),
        &stock(),
        settings,
    )
}

#[test]
fn an_inch_program_is_refused_naming_the_first_inch_line() {
    for (text, line) in [("G20\nG1 X1 F10\n", 0), ("G1 X10 F600\nG20\nG21\n", 1)] {
        let program = program(text);
        let (segments, analysis) = analysed(&program, &[AIR10]);
        let result = plan(&program, &segments, &analysis, &machine(), &stock(), &settings());
        assert_eq!(result.expect_err(text).line, Some(line));
    }
}

#[test]
fn negative_and_non_finite_settings_are_errors() {
    for (name, field) in FIELDS {
        for value in [-1.0, -1e-9, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut bad = settings();
            *field(&mut bad) = value;
            assert!(plan_with(&bad, AIR10).is_err(), "{name} = {value}");
        }
    }
}

#[test]
fn bad_settings_are_errors_even_with_nothing_to_do() {
    let bad = OptimizeSettings {
        clearance: -1.0,
        ..settings()
    };
    assert!(plan_with(&bad, "cccccccccc").is_err());
}

#[test]
fn a_plunge_feed_of_zero_is_an_error() {
    let bad = OptimizeSettings {
        plunge_feed: 0.0,
        ..settings()
    };
    assert!(plan_with(&bad, AIR10).is_err());
}

#[test]
fn every_other_setting_may_be_zero() {
    for (name, field) in &FIELDS[..4] {
        let mut zero = settings();
        *field(&mut zero) = 0.0;
        assert!(plan_with(&zero, AIR10).is_ok(), "{name}");
    }
}

#[test]
fn a_zero_clearance_and_gap_give_exactly_the_surface() {
    let zero = OptimizeSettings {
        clearance: 0.0,
        plunge_gap: 0.0,
        ..settings()
    };
    assert_plan(
        plan_with(&zero, AIR10).unwrap(),
        &[relink((0, 0.0), (0, 1.0), 0.0, 0.0)],
    );
}

// ---------------------------------------------------------------- start, end, tools

#[test]
fn runs_at_the_very_start_and_the_very_end() {
    let text = "G1 X10 Y1 F600\nG1 X20 Y2\nG1 X30 Y3\n";
    assert_plan(
        relinked(text, &[AIR10, "cccccccccc", AIR10]),
        &[
            relink((0, 0.0), (0, 0.9), 5.0, 1.0),
            relink((2, 0.0), (2, 1.0), 5.0, 1.0),
        ],
    );
}

#[test]
fn air_on_both_sides_of_a_tool_change_is_two_runs() {
    assert_plan(
        relinked("T1 M6\nG1 X10 Y1 F600\nM5\nT2 M6\nM3\nG1 X20 Y2\n", &[AIR10, AIR10]),
        &[
            relink((0, 0.0), (0, 0.9), 5.0, 1.0),
            relink((1, 0.0), (1, 1.0), 5.0, 1.0),
        ],
    );
}

#[test]
fn air_after_the_end_of_the_program_is_not_a_move() {
    let program = program("G1 X10 F600\nM2\nG1 X20\n");
    let actual = plan_on(&program, &[AIR10], &machine(), &stock(), &settings());
    assert_plan(actual, &[rapid((0, 0.0), (0, 1.0))]);
}

#[test]
fn edits_are_ordered_and_do_not_overlap() {
    // A long mix, checked for the invariant of Plan alone.
    let mut text = String::from("G1 X10 F600\n");
    let mut classes = vec![AIR10];
    let pattern = [AIR10, "aacccaaaaa", "aaaaaaaaoa", "cccccccccc", AIR10, AIR10];
    for i in 2..40 {
        text.push_str(&format!("G1 X{}\n", i * 10));
        classes.push(pattern[i % pattern.len()]);
        if i % 7 == 0 {
            text.push_str("M8\n");
        }
    }
    text.push_str("G1 X400\n");
    classes.push(AIR10);
    let plan = relinked(&text, &classes);
    assert!(!plan.edits.is_empty());
    let key = |c: Cursor| (c.move_id, c.t);
    for e in &plan.edits {
        assert!(key(e.from) < key(e.to), "{e:?}");
        assert!((0.0..=1.0).contains(&e.from.t) && (0.0..=1.0).contains(&e.to.t));
    }
    for pair in plan.edits.windows(2) {
        assert!(key(pair[0].to) <= key(pair[1].from), "{pair:?}");
    }
}

// ---------------------------------------------------------------- line fates

use LineFate::{Deleted, Kept, MadeRapid, Split};

fn fates(text: &str, edits: Vec<Edit>) -> Vec<LineFate> {
    line_fates(&program(text), &Plan { edits })
}

#[test]
fn an_empty_plan_keeps_every_line() {
    let text = "(a)\nG1 X10 F600\nM5\n\n";
    assert_eq!(fates(text, vec![]), [Kept; 4]);
}

#[test]
fn an_empty_program_has_no_fates() {
    assert_eq!(fates("", vec![]), []);
}

#[test]
fn a_whole_move_made_rapid() {
    assert_eq!(
        fates("G1 X10 F600\nG1 X20\n", vec![rapid((0, 0.0), (0, 1.0))]),
        [MadeRapid, Kept]
    );
}

#[test]
fn a_move_partly_in_an_edit_is_split() {
    for (from, to) in [(0.0, 0.5), (0.5, 1.0), (0.25, 0.75)] {
        assert_eq!(
            fates("G1 X10 F600\n", vec![rapid((0, from), (0, to))]),
            [Split],
            "{from} {to}"
        );
    }
}

#[test]
fn a_relink_deletes_its_moves_and_keeps_other_lines() {
    let text = "G1 X10 F600\n(note)\nF500\nG0 X20\nG1 X20\nG1 X30\nM5\n";
    assert_eq!(
        fates(text, vec![relink((0, 0.0), (3, 1.0), 5.0, 1.0)]),
        [Deleted, Kept, Kept, Deleted, Deleted, Deleted, Kept]
    );
}

#[test]
fn a_relink_splits_the_moves_at_its_ends() {
    let text = "G1 X10 F600\nG1 X20\nG1 X30\nG1 X40\n";
    assert_eq!(
        fates(text, vec![relink((0, 0.5), (2, 0.5), 5.0, 1.0)]),
        [Split, Deleted, Split, Kept]
    );
}

#[test]
fn two_edits_in_one_move_leave_it_split() {
    let edits = vec![rapid((0, 0.0), (0, 0.25)), rapid((0, 0.5), (0, 1.0))];
    assert_eq!(fates("G1 X10 F600\n", edits), [Split]);
}

// ---------------------------------------------------------------- certain positions

/// Plans a program as parsed. Air on every move that goes anywhere.
fn planned_as_parsed(text: &str, machine: &Machine) -> Plan {
    let program = parsed(text, ZERO);
    let classes: Vec<&str> = program
        .moves
        .iter()
        .map(|m| {
            let goes = m.path_mm() > 0.0 || m.start != m.end;
            if goes {
                AIR10
            } else {
                ""
            }
        })
        .collect();
    plan_on(&program, &classes, machine, &stock(), &settings())
}

#[track_caller]
fn assert_edits(text: &str, rapid_machine: usize, relink_machine: usize) {
    let straight = planned_as_parsed(text, &machine());
    assert_eq!(straight.edits.len(), rapid_machine, "straight G0: {:?}", straight.edits);
    let crooked = planned_as_parsed(text, &dogleg());
    assert_eq!(crooked.edits.len(), relink_machine, "crooked G0: {:?}", crooked.edits);
}

#[test]
fn an_unstated_z_blocks_a_relink_but_not_a_rapid() {
    assert_edits("G0 X0 Y0\nG1 X10 Y1 F600\n", 1, 0);
    // Along X alone G0 in place needs no Z, also when G0 is crooked.
    assert_edits("G0 X0 Y0\nG1 X10 F600\n", 1, 1);
}

#[test]
fn an_unstated_axis_that_the_run_changes_blocks_both() {
    assert_edits("G1 X10 F600\n", 0, 0);
    assert_edits("G0 Y0 Z0\nG1 X10 F600\n", 0, 0);
    assert_edits("G0 X0 Y0 Z0\nG1 X10 A90 F600\n", 0, 0);
    assert_edits("G0 X0 Y0 Z0 A0\nG1 X10 A90 F600\n", 1, 1);
}

#[test]
fn an_unstated_axis_that_the_run_does_not_change_blocks_neither() {
    assert_edits("G0 X0 Z0\nG1 X10 F600\n", 1, 1);
}

#[test]
fn an_arc_changes_both_axes_of_its_plane_even_as_a_full_circle() {
    assert_edits("G0 Z0\nF600\nG2 I5\n", 0, 0);
    assert_edits("G0 X0 Z0\nF600\nG2 I5\n", 0, 0);
    assert_edits("G0 X0 Y0 Z0\nF600\nG2 I5\n", 1, 1);
}

#[test]
fn every_move_of_a_run_counts_and_the_start_of_the_first_decides() {
    // Both lines change Y, which is not certain before the first: no relink.
    // The second line alone can become a G0, where G0 is straight.
    assert_edits("G0 X0 Z0\nG1 X10 Y1 F600\nG1 X20 Y2\n", 1, 0);
    // Stating X in the run itself does not make its start certain.
    assert_edits("G0 Y0 Z0\nG1 X10 Y1 F600\nG1 X20 Y2\n", 1, 0);
}

#[test]
fn g0_in_place_needs_the_axes_certain_at_the_start_of_its_own_move() {
    assert_edits("G0 X0 Z0\nG1 X10 F600\nG1 Y10\n", 1, 1);
    assert_edits("G0 Z0\nG1 X10 F600\nG1 X20\n", 1, 1);
}

#[test]
fn on_a_crooked_machine_a_stated_axis_must_be_certain_too() {
    // The G0 would state Z as well, and the machine may not be there.
    assert_edits("G0 X0 Y0\nG1 X10 Z0 F600\n", 1, 0);
    // A relink does not turn A, so only it is left.
    let text = "G0 X0 Y0 Z0\nG1 X10 A0 F600\n";
    let plan = planned_as_parsed(text, &dogleg());
    assert_plan(plan, &[relink((1, 0.0), (1, 1.0), 5.0, 1.0)]);
}

#[test]
fn g91_air_after_a_g90_positioning_line_is_edited() {
    assert_edits("G0 X0 Y0 Z0\nG91\nG1 X10 F600\n", 1, 1);
}

#[test]
fn after_a_tool_change_nothing_is_edited_until_the_axes_are_stated_again() {
    assert_edits("G0 X0 Y0 Z0\nM6\nG1 X10 F600\n", 0, 0);
    assert_edits("G0 X0 Y0 Z0\nM6\nG91\nG1 X10 F600\n", 0, 0);
    assert_edits("G0 X0 Y0 Z0\nM6\nG0 X0 Z0\nG1 X10 F600\n", 1, 1);
}

#[test]
fn after_homing_the_axes_must_be_stated_again() {
    // Here G0 after G28 is a barrier, not a move.
    assert_edits("G0 X0 Y0 Z0\nG28\nG0 X0 Y0 Z0\nG1 X10 F600\n", 1, 1);
    assert_edits("G0 X0 Y0 Z0\nG53 G0 Z0\nG0 Z0\nG1 X10 F600\n", 0, 0);
}

#[test]
fn a_blocked_run_does_not_block_a_later_one() {
    let text = "G1 X10 Y0 Z0 F600\nM8\nG1 X20\n";
    let plan = planned_as_parsed(text, &machine());
    assert_plan(plan, &[rapid((1, 0.0), (1, 1.0))]);
}

// ---------------------------------------------------------------- random analyses

/// xorshift64.
struct Random(u64);

impl Random {
    fn below(&mut self, n: usize) -> usize {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 % n as u64) as usize
    }
}

fn random_program(random: &mut Random) -> String {
    let mut text = String::from("G0 X0 Y0 Z0 A0\nF600\n");
    for i in 0..40 {
        let x = i * 10 + 10;
        let line = match random.below(14) {
            0 => "M8".to_string(),
            1 => "(note)".to_string(),
            2 => format!("G0 X{x}"),
            3 => format!("G1 X{x} M5"),
            4 => "M6".to_string(),
            5 => format!("G0 X{x} Y0 Z0 A0"),
            6 => "G2 I5".to_string(),
            7 => "G91".to_string(),
            8 => "G90".to_string(),
            9 => format!("G1 A{x}"),
            10 => format!("G1 X{x} Z{}", random.below(5)),
            _ => format!("G1 X{x}"),
        };
        text.push_str(&line);
        text.push('\n');
    }
    text
}

/// What every plan must satisfy, whatever the program and the analysis.
fn assert_sound(program: &Program, segments: &[Segment], analysis: &Analysis, plan: &Plan) {
    let settings = settings();
    let key = |c: Cursor| (c.move_id, c.t);
    for pair in plan.edits.windows(2) {
        assert!(key(pair[0].to) <= key(pair[1].from), "{pair:?}");
    }
    for e in &plan.edits {
        assert!(key(e.from) < key(e.to), "{e:?}");
        let covered: Vec<&Segment> = segments
            .iter()
            .filter(|s| (s.move_id, s.t1) > key(e.from) && (s.move_id, s.t0) < key(e.to))
            .collect();
        let air = |s: &Segment| analysis.results[s.id as usize - 1].class == Class::Air;
        assert!(covered.iter().all(|s| air(s)), "{e:?}");
        // The minimum is for the run, of which a G0 in place covers one move.
        let (mut from, mut to) = (covered[0].id as usize - 1, covered[covered.len() - 1].id as usize);
        while from > 0 && air(&segments[from - 1]) {
            from -= 1;
        }
        while to < segments.len() && air(&segments[to]) {
            to += 1;
        }
        let feed: f64 = segments[from..to].iter().filter(|s| !s.rapid).map(|s| s.length).sum();
        assert!(feed + 1e-6 >= settings.min_air_run, "{e:?}");
        let (first, last) = (covered[0].line as usize, covered[covered.len() - 1].line as usize);
        let kept = program.lines[first..=last].iter().any(|l| {
            matches!(
                l.content,
                camulator::gcode::LineContent::Barrier
                    | camulator::gcode::LineContent::Move { has_other_commands: true, .. }
            )
        });
        assert!(!kept, "an edit over a barrier: {e:?}");
        let start = &program.moves[e.from.move_id as usize];
        let relink = matches!(e.replacement, Replacement::Relink { .. });
        assert!(!relink || start.certain[2], "a relink without a certain Z: {e:?}");
        for m in &program.moves[e.from.move_id as usize..=e.to.move_id as usize] {
            for axis in 0..4 {
                let changes = (m.end[axis] - m.start[axis]).abs() > 1e-9;
                assert!(!changes || start.certain[axis], "axis {axis} is not certain: {e:?}");
            }
        }
    }
    assert_eq!(line_fates(program, plan).len(), program.lines.len());
}

fn plan_random_analyses(seeds: std::ops::Range<u64>, programs: usize) {
    let (mut edits, mut tried) = (0, 0);
    for seed in seeds {
        let mut random = Random(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1);
        for _ in 0..programs {
            let text = random_program(&mut random);
            let program = parsed(&text, ZERO);
            let classes: Vec<String> = program
                .moves
                .iter()
                .map(|m| {
                    if m.path_mm() == 0.0 && m.start == m.end {
                        return String::new();
                    }
                    let mostly = ['a', 'a', 'a', 'c', 'o'][random.below(5)];
                    (0..10)
                        .map(|_| if random.below(8) == 0 { 'c' } else { mostly })
                        .collect()
                })
                .collect();
            let classes: Vec<&str> = classes.iter().map(String::as_str).collect();
            let (segments, analysis) = analysed(&program, &classes);
            for machine in [machine(), dogleg()] {
                let plan = plan(&program, &segments, &analysis, &machine, &stock(), &settings())
                    .unwrap_or_else(|e| panic!("{e} for {text}"));
                assert_sound(&program, &segments, &analysis, &plan);
                for e in &plan.edits {
                    let m = &program.moves[e.from.move_id as usize];
                    let (a, b) = (m.at(e.from.t), m.at(e.to.t));
                    let axes = (0..4).filter(|&k| (b[k] - a[k]).abs() > 1e-9).count();
                    let rapid = e.replacement == Replacement::Rapid;
                    let ok = !rapid || machine.rapid_is_straight || axes <= 1;
                    assert!(ok, "a crooked G0: {e:?} in {text}");
                }
                edits += plan.edits.len();
                tried += 1;
            }
        }
    }
    assert!(edits > tried, "only {edits} edits in {tried} plans");
}

#[test]
fn plans_for_random_analyses_are_sound() {
    plan_random_analyses(0..1, 30);
}

#[test]
#[ignore = "long"]
fn plans_for_many_random_analyses_are_sound() {
    plan_random_analyses(0..500, 200);
}
