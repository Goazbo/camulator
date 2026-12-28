//! Tests for the optimize module, written from clarified_architecture.txt
//! sections 6.1, 6.2 and 6.3.
//!
//! Segments and analyses are built by hand, so nothing here depends on the
//! segment, cut or sim modules. Each move is described by one string with one
//! letter per equal segment:
//!   a  air (also a G0 that cuts nothing)
//!   o  contact
//!   c  cutting (on a G0: a rapid that cuts)
//! An empty string is a move without segments.

mod common;

use std::collections::BTreeMap;

use camulator::analysis::{Analysis, Class, SegmentResult};
use camulator::gcode::{parse, Motion, Program};
use camulator::geom::{Axes, Pose};
use camulator::gcode::{Feed, Dialect};
use camulator::machine::Machine;
use camulator::optimize::{
    line_fates, plan as plan_exactly, Cursor, Edit, LineFate, OptimizeSettings, Plan, Replacement,
    SlowDown,
};
use camulator::segment::{Path, Segment};
use camulator::stock::{Stock, StockShape, ZZero};

use common::{edit, machine, Random, ZERO};

/// Ten one mm segments of air on a 10 mm move.
const AIR10: &str = "aaaaaaaaaa";

// ---------------------------------------------------------------- fixtures

/// G0 is not straight, so only a move along one axis can become a G0 in place:
/// runs of moves along two or more are relinked.
fn dogleg() -> Machine {
    Machine {
        rapid_is_straight: false,
        ..machine()
    }
}

/// Program Z0 is the top surface.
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

/// In `settings`: a retract height of this much above the stock. With the
/// surface zero of `stock` it is at Z = max_radius().
const ABOVE_STOCK: f64 = 5.0;

fn plan(
    program: &Program,
    segments: &[Segment],
    analysis: &Analysis,
    machine: &Machine,
    stock: &Stock,
    settings: &OptimizeSettings,
) -> camulator::geom::Result<Plan> {
    let mut settings = settings.clone();
    if settings.retract_z == Some(ABOVE_STOCK) {
        settings.retract_z = Some(machine.clearance_z(stock, ABOVE_STOCK));
    }
    plan_exactly(program, segments, analysis, machine, stock, &settings)
}

fn settings() -> OptimizeSettings {
    OptimizeSettings {
        min_air_run: 5.0,
        lead_in: 1.0,
        retract_z: Some(ABOVE_STOCK),
        plunge_gap: 1.0,
        plunge_feed: 200.0,
        slow_down: None,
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
            // The tip travels the whole of it.
            let pose = |t: f64| Pose {
                tip: [travel * t, 0.0, 0.0],
                axis: [0.0, 0.0, 1.0],
            };
            let rapid = m.motion == Motion::Rapid;
            segments.push(Segment {
                id,
                move_id: m.id,
                line: m.line,
                t0,
                t1,
                path: Path::Straight {
                    start: pose(t0),
                    end: pose(t1),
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

fn rapid(from: (u32, f64), to: (u32, f64)) -> Edit {
    edit(from, to, Replacement::Rapid)
}

/// A relink at the default plunge feed.
fn relink(from: (u32, f64), to: (u32, f64), clear_z: f64, plunge_from_z: f64) -> Edit {
    let replacement = Replacement::Relink {
        clear_z,
        plunge_from_z,
        plunge_feed: 200.0,
        turns: 0,
    };
    edit(from, to, replacement)
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-9
}

/// The number of a feed, speed or minutes.
fn rate(feed: Feed) -> f64 {
    match feed {
        Feed::Speed(value) | Feed::Minutes(value) | Feed::Rapid(value) => value,
    }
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
                turns: n1,
            },
            Replacement::Relink {
                clear_z: c2,
                plunge_from_z: p2,
                plunge_feed: f2,
                turns: n2,
            },
        ) => close(*c1, *c2) && close(*p1, *p2) && close(*f1, *f2) && n1 == n2,
        (Replacement::Slow { feed: f1 }, Replacement::Slow { feed: f2 }) => close(rate(*f1), rate(*f2)),
        _ => false,
    };
    cursor(a.from, b.from) && cursor(a.to, b.to) && replacement
}

#[track_caller]
fn assert_case(name: &str, actual: Plan, expected: &[Edit]) {
    let same = actual.edits.len() == expected.len()
        && actual
            .edits
            .iter()
            .zip(expected)
            .all(|(a, b)| same_edit(a, b));
    assert!(same, "{name}: got {:#?}\nexpected {expected:#?}", actual.edits);
}

#[track_caller]
fn assert_plan(actual: Plan, expected: &[Edit]) {
    assert_case("", actual, expected);
}

/// Name, program, classes of its moves and the edits expected.
type Case<'a> = (&'a str, &'a str, &'a [&'a str], &'a [Edit]);

/// Each case, planned by `plan_of`: `planned` or `relinked`.
#[track_caller]
fn assert_cases(plan_of: fn(&str, &[&str]) -> Plan, cases: &[Case]) {
    for &(name, text, classes, expected) in cases {
        assert_case(name, plan_of(text, classes), expected);
    }
}

// ---------------------------------------------------------------- nothing to do

#[test]
fn programs_with_nothing_to_remove_give_an_empty_plan() {
    let rapids = "G0 X10\nG0 X20\nG0 Y30\n";
    let cases: &[Case] = &[
        ("only cuts", "G1 X10 F600\n", &["cccccccccc"], &[]),
        ("an empty program", "", &[], &[]),
        ("contact is never touched", "G1 X10 F600\n", &["oooooooooo"], &[]),
        ("rapids alone are not a run", rapids, &[AIR10, AIR10, AIR10], &[]),
    ];
    assert_cases(planned, cases);
    assert_cases(relinked, cases);
}

// ---------------------------------------------------------------- runs

#[test]
fn a_run_is_the_air_between_cuts_and_contact() {
    let five_moves = "G1 X10 F600\nG1 X20\nG1 X30\nG1 X40\nG1 X50\n";
    assert_cases(
        planned,
        &[
            ("an air move becomes one rapid",
             "G1 X10 F600\n", &[AIR10], &[rapid((0, 0.0), (0, 1.0))]),
            // 8 air, 1 mm given back: 7 of 10 segments.
            ("ends before the first cutting segment",
             "G1 X10 F600\n", &["aaaaaaaacc"], &[rapid((0, 0.0), (0, 0.7))]),
            ("ends before the first contact segment",
             "G1 X10 F600\n", &["aaaaaaaaoo"], &[rapid((0, 0.0), (0, 0.7))]),
            ("starts at the first air segment after a cut",
             "G1 X10 F600\n", &["ccaaaaaaaa"], &[rapid((0, 0.2), (0, 1.0))]),
            // Segments 0-6 air, 7 contact, 8-15 air. The first run gives back one.
            (
                "contact between two runs is kept",
                "G1 X16 F600\n",
                &["aaaaaaaoaaaaaaaa"],
                &[rapid((0, 0.0), (0, 6.0 / 16.0)), rapid((0, 0.5), (0, 1.0))],
            ),
            // The runs before a cut and before contact give back 1 mm.
            (
                "several runs give edits in program order",
                five_moves,
                &[AIR10, "cccccccccc", AIR10, "oooooooooo", AIR10],
                &[
                    rapid((0, 0.0), (0, 0.9)),
                    rapid((2, 0.0), (2, 0.9)),
                    rapid((4, 0.0), (4, 1.0)),
                ],
            ),
        ],
    );
}

#[test]
fn a_g0_is_part_of_a_run_but_does_not_start_one() {
    let feed_g0_feed = "G1 X10 F600\nG0 X20\nG1 X30\n";
    assert_cases(
        planned,
        &[
            (
                "a G0 that cuts ends a run without lead-in",
                feed_g0_feed,
                &[AIR10, "aaaaacaaaa", AIR10],
                &[rapid((0, 0.0), (0, 1.0)), rapid((2, 0.0), (2, 1.0))],
            ),
            // Three lines, so a relink. End X30 Z0.
            ("a G0 joins a run",
             feed_g0_feed, &[AIR10, AIR10, AIR10], &[relink((0, 0.0), (2, 1.0), max_radius(), 1.0)]),
            ("a G0 at the start of the program does not start a run",
             "G0 X10\nG1 X20 F600\n", &[AIR10, AIR10], &[rapid((1, 0.0), (1, 1.0))]),
            ("a G0 after a cut does not start a run",
             feed_g0_feed, &["cccccccccc", AIR10, AIR10], &[rapid((2, 0.0), (2, 1.0))]),
        ],
    );
}

// ---------------------------------------------------------------- barriers

const BARRIERS: &[&str] = &[
    "M0", "M3", "M5", "M8", "M9", "T2", "M6 T2", "T2 M6", "S9000", "G4 P1", "G54", "G40", "G43 H1",
    "G49", "G80", "G91.1", "G61", "G64", "G92 X10", "G92.1", "O100", "%", "M331",
];

#[test]
fn air_is_never_joined_across_a_barrier() {
    for barrier in BARRIERS {
        // G80 clears the motion mode, so the second move names it.
        let text = format!("G1 X10 F600\n{barrier}\nG1 X20\n");
        let actual = planned(&text, &[AIR10, AIR10]);
        // The next segment is a feed, so the first run gives back 1 mm.
        let expected = [rapid((0, 0.0), (0, 0.9)), rapid((1, 0.0), (1, 1.0))];
        assert_case(barrier, actual, &expected);
    }
}

#[test]
fn a_move_with_another_command_is_never_edited() {
    for command in ["M5", "M3", "M8", "S100", "G54", "T2", "M6"] {
        let actual = planned(&format!("G1 X10 F600 {command}\n"), &[AIR10]);
        assert_case(command, actual, &[]);
    }
}

#[test]
fn what_cannot_be_edited_separates_runs() {
    assert_cases(
        planned,
        &[
            // The G0 after G28 is from an unknown position: a barrier, not a move.
            (
                "a position lost to G28",
                "G1 X10 F600\nG28\nG0 X0 Y0 Z0\nG1 X10\n",
                &[AIR10, AIR10],
                &[rapid((0, 0.0), (0, 0.9)), rapid((1, 0.0), (1, 1.0))],
            ),
            (
                "a move with another command",
                "G1 X10 F600\nG1 X20 M5\nG1 X30\n",
                &[AIR10, AIR10, AIR10],
                &[rapid((0, 0.0), (0, 0.9)), rapid((2, 0.0), (2, 1.0))],
            ),
            (
                "a rapid with another command",
                "G1 X10 F600\nG0 X20 M8\nG1 X30\n",
                &[AIR10, AIR10, AIR10],
                &[rapid((0, 0.0), (0, 1.0)), rapid((2, 0.0), (2, 1.0))],
            ),
        ],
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
        let text = format!("G1 X10 Y1 F600\n{line}\nG1 X20 Y2\n");
        let actual = relinked(&text, &[AIR10, AIR10]);
        let expected = relink((0, 0.0), (1, 1.0), max_radius(), 1.0);
        assert_case(&format!("{line:?}"), actual, &[expected]);
    }
}

#[test]
fn a_zero_length_move_does_not_change_a_run() {
    for (name, machine, text, classes, expected) in [
        (
            "inside a run it does not end it",
            dogleg(),
            "G1 X10 Y1 F600\nG1 X10\nG1 X20 Y2\n",
            [AIR10, "", AIR10],
            relink((0, 0.0), (2, 1.0), max_radius(), 1.0),
        ),
        ("beside a run it does not make it several moves",
         machine(), "G1 X0 F600\nG1 X10\nG1 X10\n", ["", AIR10, ""], rapid((1, 0.0), (1, 1.0))),
        (
            "it does not hide the cut after it",
            machine(),
            "G1 X10 F600\nG1 X10\nG1 X20\n",
            [AIR10, "", "cccccccccc"],
            rapid((0, 0.0), (0, 0.9)),
        ),
    ] {
        let actual = plan_on(&program(text), &classes, &machine, &stock(), &settings());
        assert_case(name, actual, &[expected]);
    }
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
fn lead_in_is_given_back_from_the_feed_before_a_cut() {
    let three_feeds = "G1 X8 F600\nG1 X10\nG1 X12\n";
    let g0_then_feeds = "G1 X10 F600\nG0 X12\nG1 X13\nG1 X15\n";
    let cases: [(&str, f64, &str, &[&str], Edit); 7] = [
        // Both of move 1 and one of move 0. What is left is one move.
        ("3 mm crosses move borders",
         3.0, three_feeds, &["aaaaaaaa", "aa", "cc"], rapid((0, 0.0), (0, 0.875))),
        ("2 mm is exactly move 1",
         2.0, three_feeds, &["aaaaaaaa", "aa", "cc"], rapid((0, 0.0), (0, 1.0))),
        // 3 mm wanted, the feed after the G0 has only 1. The run then ends with the
        // G0, which stays, and nothing before it is given back.
        ("it stops at a G0",
         3.0, g0_then_feeds, &[AIR10, "aa", "a", "cc"], rapid((0, 0.0), (0, 1.0))),
        (
            "a run that ends with a G0 keeps the G0 before a cut",
            1.0,
            "G1 X10 F600\nG0 X12\nG1 X15\n",
            &[AIR10, "aa", "ccc"],
            rapid((0, 0.0), (0, 1.0)),
        ),
        ("none at the end of the program",
         3.0, "G1 X10 F600\n", &[AIR10], rapid((0, 0.0), (0, 1.0))),
        ("none before a G0",
         3.0, "G1 X10 F600\nG0 X12\n", &[AIR10, "cc"], rapid((0, 0.0), (0, 1.0))),
        ("before a cut that follows a comment",
         1.0, "G1 X10 F600\n(next)\nG1 X20\n", &[AIR10, "cccccccccc"], rapid((0, 0.0), (0, 0.9))),
    ];
    for (name, lead_in, text, classes, expected) in cases {
        assert_case(name, with_lead_in(lead_in, text, classes), &[expected]);
    }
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
fn a_barrier_does_not_change_where_the_lead_in_comes_from() {
    let cases: [(&str, f64, &str, &[&str], Edit); 5] = [
        // Neither G28 nor the G0 after it has segments.
        (
            "before the feed after lines that lose the position",
            1.0,
            "G1 X10 F600\nG28\nG0 X10 Y0 Z0\nG1 X20\n",
            &[AIR10, "cccccccccc"],
            rapid((0, 0.0), (0, 0.9)),
        ),
        (
            "none before a G0 behind a barrier line",
            3.0,
            "G1 X10 F600\nM8\nG0 X12\nG1 X20\n",
            &[AIR10, "aa", "cccccccc"],
            rapid((0, 0.0), (0, 1.0)),
        ),
        (
            "none before a G0 that is a barrier",
            3.0,
            "G1 X10 F600\nG0 X12 M8\nG1 X20\n",
            &[AIR10, "aa", "cccccccc"],
            rapid((0, 0.0), (0, 1.0)),
        ),
        ("none when only barriers follow",
         3.0, "G1 X10 F600\nM5\nM2\nG1 X20\n", &[AIR10], rapid((0, 0.0), (0, 1.0))),
        // 1 mm of feed is given back, then the G0.
        (
            "across a barrier it stops at a G0",
            3.0,
            "G1 X10 F600\nG0 X12\nG1 X13\nM8\nG1 X15\n",
            &[AIR10, "aa", "a", "cc"],
            rapid((0, 0.0), (0, 1.0)),
        ),
    ];
    for (name, lead_in, text, classes, expected) in cases {
        assert_case(name, with_lead_in(lead_in, text, classes), &[expected]);
    }
}

// ---------------------------------------------------------------- minimum length

#[test]
fn a_run_needs_the_minimum_of_feed_after_the_lead_in() {
    let one_move = "G1 X10 F600\n";
    assert_cases(
        planned,
        &[
            // 6 air, 1 given back, 5 left.
            ("exactly at the minimum is replaced",
             one_move, &["aaaaaacccc"], &[rapid((0, 0.0), (0, 0.5))]),
            // 5 air is long enough, but only 4 are left after the lead-in.
            ("shorter after the lead-in is ignored", one_move, &["aaaaaccccc"], &[]),
            ("inclusive without a lead-in too",
             one_move, &["cccccaaaaa"], &[rapid((0, 0.5), (0, 1.0))]),
            ("shorter without a lead-in is ignored", one_move, &["ccccccaaaa"], &[]),
            // 4 mm of feed and 26 mm of G0.
            ("rapid travel does not count", "G1 X4 F600\nG0 X30\n", &["aaaa", AIR10], &[]),
            (
                "the feed of several moves adds up",
                "G1 X3 F600\nG0 X20\nG1 X22\n",
                &["aaa", AIR10, "aa"],
                &[relink((0, 0.0), (2, 1.0), max_radius(), 1.0)],
            ),
            ("after a lead-in across a barrier",
             "G1 X5 F600\nM8\nG1 X15\n", &["aaaaa", "cccccccccc"], &[]),
        ],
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
fn a_run_becomes_a_rapid_in_place_or_a_relink() {
    let arc = "G2 X10 I5 F600\n";
    assert_cases(
        planned,
        &[
            ("a straight move with rotation: a rapid along the same path",
             "G1 X10 A90 F600\n", &[AIR10], &[rapid((0, 0.0), (0, 1.0))]),
            ("a rotary only move: a rapid",
             "G1 A90 F600\n", &[AIR10], &[rapid((0, 0.0), (0, 1.0))]),
            // Half a circle of radius 5: 15.7 mm.
            ("an arc is relinked",
             arc, &["aaaaaaaaaaaaaaaa"], &[relink((0, 0.0), (0, 1.0), max_radius(), 1.0)]),
            // 16 segments of 0.98 mm; 12 air, 2 given back to reach 1 mm.
            ("part of an arc is relinked",
             arc, &["aaaaaaaaaaaacccc"], &[relink((0, 0.0), (0, 10.0 / 16.0), max_radius(), 1.0)]),
            (
                "a run that ends with a G0 plunges from its end",
                "G1 X10 F600\nG0 X20 Z-2\n",
                &[AIR10, AIR10],
                &[relink((0, 0.0), (1, 1.0), max_radius(), -2.0)],
            ),
        ],
    );
}

#[test]
fn a_crooked_rapid_means_a_relink_even_within_one_move() {
    // End X10 Y1 Z0: travel at 5, plunge from 0 + 1.
    assert_plan(
        relinked("G1 X10 Y1 F600\n", &[AIR10]),
        &[relink((0, 0.0), (0, 1.0), max_radius(), 1.0)],
    );
}

#[test]
fn a_relink_that_is_not_faster_is_left_out() {
    // From X0 Y0 to X10 Y1 at Z0: up to max_radius() and down to Z1 at 1000 mm/min,
    // across 10 mm at 3000, and a plunge of 1 mm at 200.
    let relinked = (2.0 * max_radius() - 1.0) / 1000.0 + 10.0 / 3000.0 + 1.0 / 200.0;
    let program = program("G1 X10 Y1 F600\n");
    let (mut segments, analysis) = analysed(&program, &[AIR10]);
    let mut plan_of = |minutes: f64| {
        segments.iter_mut().for_each(|s| s.minutes = minutes / 10.0);
        plan(&program, &segments, &analysis, &dogleg(), &stock(), &settings()).unwrap()
    };
    assert_plan(plan_of(relinked - 1e-6), &[]);
    assert_plan(plan_of(relinked + 1e-6), &[relink((0, 0.0), (0, 1.0), max_radius(), 1.0)]);
}

#[test]
fn the_plunge_feed_and_gap_come_from_the_settings() {
    let settings = OptimizeSettings {
        plunge_gap: 2.5,
        plunge_feed: 75.0,
        slow_down: None,
        ..settings()
    };
    let program = program("G1 X10 Z-3 F600\n");
    let actual = plan_on(&program, &[AIR10], &dogleg(), &stock(), &settings);
    let replacement = Replacement::Relink {
        clear_z: max_radius(),
        plunge_from_z: -0.5, // -3 + 2.5
        plunge_feed: 75.0,
        turns: 0,
    };
    assert_plan(actual, &[edit((0, 0.0), (0, 1.0), replacement)]);
}

#[test]
fn clear_z_is_no_lower_than_the_ends_of_the_run() {
    for (name, start_z, text, classes, expected) in [
        ("the start of the run when that is higher",
         30.0, "G1 X10 Z0 F600\n", AIR10, relink((0, 0.0), (0, 1.0), 30.0, 1.0)),
        // Plunge from 29 + 1, held down to clear_z.
        ("the end of the run when that is higher",
         0.0, "G1 X10 Z29 F600\n", AIR10, relink((0, 0.0), (0, 1.0), 29.0, 29.0)),
        // Z goes 60 to 0; the run starts half way, at Z30.
        ("the start of the run, not of the move",
         60.0, "G1 X10 Z0 F600\n", "ccccccccccaaaaaaaaaa", relink((0, 0.5), (0, 1.0), 30.0, 1.0)),
    ] {
        let program = program_from(text, [0.0, 0.0, start_z, 0.0]);
        let actual = plan_on(&program, &[classes], &dogleg(), &stock(), &settings());
        assert_case(name, actual, &[expected]);
    }
}

#[test]
fn a_height_in_the_middle_of_a_run_does_not_raise_clear_z() {
    assert_plan(
        planned(
            "G1 Z60 F600\nG1 X10 Z0\n",
            &["aaaaaaaaaa", "aaaaaaaaaa"],
        ),
        &[relink((0, 0.0), (1, 1.0), max_radius(), 1.0)],
    );
}

#[test]
fn plunge_from_z_is_at_most_clear_z() {
    let settings = OptimizeSettings {
        retract_z: Some(17.0),
        ..settings()
    };
    let program = program("G1 X10 Y1 Z16.5 F600\n");
    let actual = plan_on(&program, &[AIR10], &dogleg(), &stock(), &settings);
    assert_plan(actual, &[relink((0, 0.0), (0, 1.0), 17.0, 17.0)]);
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
    let rows = "G1 X90 F600\nG1 Y1\nG1 X0\nG1 Y2\nG1 X90\nG1 Y3\nG1 X0\nG1 Y4\n\
                G1 X90\nG1 Y5\nG1 X0\n";
    assert_cases(
        relinked,
        &[
            // Three G0 of 10 mm at 3000: 0.01 min. A relink to X0 Y10 lifts 21 mm,
            // crosses 10 mm, goes down 20 mm and plunges 1 mm: 0.049 min.
            (
                "three moves along one axis each",
                "G1 X10 F600\nG1 Y10\nG1 X0\n",
                &[AIR10, AIR10, AIR10],
                &[
                    rapid((0, 0.0), (0, 1.0)),
                    rapid((1, 0.0), (1, 1.0)),
                    rapid((2, 0.0), (2, 1.0)),
                ],
            ),
            ("a move that only turns", "G1 A90 F600\n", &[AIR10], &[rapid((0, 0.0), (0, 1.0))]),
            // Six rows of 90 mm and five steps of 1 mm: 0.1817 min as G0. A relink
            // from X0 Y0 to X0 Y5 takes 0.047.
            ("a relink that is shorter than G0 in place wins",
             rows, &[AIR10; 11], &[relink((0, 0.0), (10, 1.0), max_radius(), 1.0)]),
            // 7 of 10 segments of the second move are air, 1 mm is given back.
            (
                "G0 in place stops at the lead-in",
                "G1 X10 F600\nG1 Y10\n",
                &[AIR10, "aaaaaaaccc"],
                &[rapid((0, 0.0), (0, 1.0)), rapid((1, 0.0), (1, 0.6))],
            ),
            (
                "the minimum is for the run, not for each G0 in place",
                "G1 X3 F600\nG1 Y3\n",
                &[AIR10, AIR10],
                &[rapid((0, 0.0), (0, 1.0)), rapid((1, 0.0), (1, 1.0))],
            ),
        ],
    );
}

#[test]
fn only_the_parts_that_gain_become_g0_in_place() {
    let diagonal = "G1 X10 F600\nG1 X11 Y1\nG1 Y11\n";
    let around = [rapid((0, 0.0), (0, 1.0)), rapid((2, 0.0), (2, 1.0))];
    // 10 mm as G0 takes 1/300 min.
    let cases: [(&str, &str, &[f64], &[Edit]); 5] = [
        ("a move along two axes stays", diagonal, &[0.1, 0.001, 0.1], &around),
        ("a part whose G0 would not be faster stays",
         "G1 X10 F600\nG1 Y10\n", &[0.001, 0.1], &[rapid((1, 0.0), (1, 1.0))]),
        ("no part would be faster", "G1 X10 F600\nG1 Y10\n", &[0.001, 0.001], &[]),
        ("a G0 in a run stays as it is",
         "G1 X10 F600\nG0 X20\nG1 X30\n", &[0.1, 0.001, 0.1], &around),
        ("an arc in a run stays as it is",
         "G1 X10 F600\nG2 X20 I5\nG1 X30\n", &[0.1, 0.001, 0.1], &around),
    ];
    for (name, text, minutes, expected) in cases {
        assert_case(name, crooked_with_minutes(text, minutes), expected);
    }
}

#[test]
fn on_equal_time_the_path_is_kept() {
    // The relink ends at X11 Y11: up and down, the plunge and 11 / 3000 min. In
    // place: two G0 of 10 / 3000 and the diagonal, equal when that takes `tie`.
    let tie = (2.0 * max_radius() - 1.0) / 1000.0 + 1.0 / 200.0 - 9.0 / 3000.0;
    let of = |diagonal: f64| {
        crooked_with_minutes("G1 X10 F600\nG1 X11 Y1\nG1 Y11\n", &[0.1, diagonal, 0.1])
    };
    let in_place = [rapid((0, 0.0), (0, 1.0)), rapid((2, 0.0), (2, 1.0))];
    assert_plan(of(tie - 1e-6), &in_place);
    assert_plan(of(tie), &in_place);
    assert_plan(of(tie + 1e-6), &[relink((0, 0.0), (2, 1.0), max_radius(), 1.0)]);
}

// ---------------------------------------------------------------- rotation

/// The corner of the 40 x 10 cross-section: sqrt(20^2 + 5^2).
fn max_radius() -> f64 {
    425.0_f64.sqrt()
}

#[test]
fn the_recommended_height_is_above_the_stocks_largest_radius_turning_or_not() {
    use ZZero::{Centerline, Surface};
    let turned = "G0 A90\nG1 X10 Y1 F600\n";
    let flat = "G1 X10 Y1 F600\n";
    let turned_later = "G1 X10 Y1 F600\nM5\nG0 A45\n";
    let cases: [(&str, ZZero, f64, &str, &[&str], Edit); 5] = [
        // Surface zero is 5 above the axis: radius + 0.5 - 5.
        ("rotation, surface zero",
         Surface, 0.0, turned, &["a", AIR10], relink((1, 0.0), (1, 1.0), max_radius() - 4.5, 1.0)),
        (
            "rotation, centerline zero",
            Centerline,
            0.0,
            turned,
            &["a", AIR10],
            relink((1, 0.0), (1, 1.0), max_radius() + 0.5, 1.0),
        ),
        // The same without a turn.
        ("no rotation, centerline zero",
         Centerline, 0.0, flat, &[AIR10], relink((0, 0.0), (0, 1.0), max_radius() + 0.5, 1.0)),
        ("a turn anywhere in the program",
         Surface, 0.0, turned_later, &[AIR10, "a"], relink((0, 0.0), (0, 1.0), max_radius() - 4.5, 1.0)),
        ("a start position away from zero",
         Surface, 30.0, flat, &[AIR10], relink((0, 0.0), (0, 1.0), max_radius() - 4.5, 1.0)),
    ];
    for (name, z_zero, start_a, text, classes, expected) in cases {
        let stock = Stock { z_zero, ..stock() };
        let program = program_from(text, [0.0, 0.0, 0.0, start_a]);
        let recommended = OptimizeSettings { retract_z: None, ..settings() };
        let actual = plan_on(&program, classes, &dogleg(), &stock, &recommended);
        assert_case(name, actual, &[expected]);
    }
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
    assert_plan(plan, &[relink((0, 0.0), (0, 1.0), max_radius(), 1.0)]);
}

// ---------------------------------------------------------------- settings

type Field = fn(&mut OptimizeSettings) -> &mut f64;

const FIELDS: [(&str, Field); 4] = [
    ("min_air_run", |s| &mut s.min_air_run),
    ("lead_in", |s| &mut s.lead_in),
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
        retract_z: Some(f64::NAN),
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
    for (name, field) in &FIELDS[..3] {
        let mut zero = settings();
        *field(&mut zero) = 0.0;
        assert!(plan_with(&zero, AIR10).is_ok(), "{name}");
    }
}

#[test]
fn a_zero_plunge_gap_ends_the_way_down_at_the_surface() {
    let zero = OptimizeSettings {
        retract_z: Some(17.0),
        plunge_gap: 0.0,
        ..settings()
    };
    assert_plan(
        plan_with(&zero, AIR10).unwrap(),
        &[relink((0, 0.0), (0, 1.0), 17.0, 0.0)],
    );
}

// ---------------------------------------------------------------- start, end, tools

#[test]
fn runs_at_the_very_start_and_the_very_end() {
    let text = "G1 X10 Y1 F600\nG1 X20 Y2\nG1 X30 Y3\n";
    assert_plan(
        relinked(text, &[AIR10, "cccccccccc", AIR10]),
        &[
            relink((0, 0.0), (0, 0.9), max_radius(), 1.0),
            relink((2, 0.0), (2, 1.0), max_radius(), 1.0),
        ],
    );
}

#[test]
fn air_on_both_sides_of_a_tool_change_is_two_runs() {
    assert_plan(
        relinked("T1 M6\nG1 X10 Y1 F600\nM5\nT2 M6\nM3\nG1 X20 Y2\n", &[AIR10, AIR10]),
        &[
            relink((0, 0.0), (0, 0.9), max_radius(), 1.0),
            relink((1, 0.0), (1, 1.0), max_radius(), 1.0),
        ],
    );
}

#[test]
fn air_after_the_end_of_the_program_is_not_a_move() {
    let actual = planned("G1 X10 F600\nM2\nG1 X20\n", &[AIR10]);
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

#[test]
fn line_fates_say_what_becomes_of_every_line() {
    let one_move = "G1 X10 F600\n";
    let other_lines = "G1 X10 F600\n(note)\nF500\nG0 X20\nG1 X20\nG1 X30\nM5\n";
    let four_moves = "G1 X10 F600\nG1 X20\nG1 X30\nG1 X40\n";
    let cases: [(&str, &str, &[Edit], &[LineFate]); 9] = [
        ("an empty plan keeps every line", "(a)\nG1 X10 F600\nM5\n\n", &[], &[Kept; 4]),
        ("an empty program has no fates", "", &[], &[]),
        ("a whole move made rapid",
         "G1 X10 F600\nG1 X20\n", &[rapid((0, 0.0), (0, 1.0))], &[MadeRapid, Kept]),
        ("the first half in an edit", one_move, &[rapid((0, 0.0), (0, 0.5))], &[Split]),
        ("the second half in an edit", one_move, &[rapid((0, 0.5), (0, 1.0))], &[Split]),
        ("the middle in an edit", one_move, &[rapid((0, 0.25), (0, 0.75))], &[Split]),
        (
            "a relink deletes its moves and keeps other lines",
            other_lines,
            &[relink((0, 0.0), (3, 1.0), max_radius(), 1.0)],
            &[Deleted, Kept, Kept, Deleted, Deleted, Deleted, Kept],
        ),
        ("a relink splits the moves at its ends",
         four_moves, &[relink((0, 0.5), (2, 0.5), max_radius(), 1.0)], &[Split, Deleted, Split, Kept]),
        ("two edits in one move leave it split",
         one_move, &[rapid((0, 0.0), (0, 0.25)), rapid((0, 0.5), (0, 1.0))], &[Split]),
    ];
    for (name, text, edits, expected) in cases {
        let plan = Plan { edits: edits.to_vec(), ..Plan::default() };
        assert_eq!(line_fates(&program(text), &plan), expected, "{name}");
    }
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

/// What counted as air was judged from where the machine is assumed to be: with
/// Z elsewhere, a move along X alone may be a cut.
#[test]
fn x_y_and_z_must_all_be_certain_whatever_the_move_changes() {
    for unstated in ["X", "Y", "Z"] {
        let stated: String = ["X", "Y", "Z"]
            .iter()
            .filter(|axis| **axis != unstated)
            .map(|axis| format!(" {axis}0"))
            .collect();
        for moved in ["X10", "Y10", "Z10", "X10 Y1"] {
            assert_edits(&format!("G0{stated}\nG1 {moved} F600\n"), 0, 0);
        }
        assert_edits(&format!("G0{stated}\nF600\nG2 I5\n"), 0, 0);
    }
    assert_edits("G0 X0 Y0 Z0\nG1 X10 F600\n", 1, 1);
    assert_edits("G0 X0 Y0 Z0\nF600\nG2 I5\n", 1, 1);
}

/// The start position that the user set holds for an A that never moves.
#[test]
fn a_must_be_certain_if_the_program_turns_it() {
    assert_edits("G0 X0 Y0 Z0\nG1 X10 A90 F600\n", 0, 0);
    assert_edits("G0 X0 Y0 Z0\nG1 X10 F600\nM8\nG0 A90\n", 0, 0);
    assert_edits("G0 X0 Y0 Z0\nG1 X10 F600\nM8\nG91\nG0 A90\n", 0, 0);
    assert_edits("G0 X0 Y0 Z0 A0\nG1 X10 A90 F600\n", 1, 1);
}

#[test]
fn the_start_of_the_first_replaced_move_decides() {
    // Stating Z in the run itself does not make its start certain. The second
    // line alone can be edited.
    assert_edits("G0 X0 Y0\nG1 X10 Z1 F600\nG1 X20\n", 1, 1);
}

/// Found by a review: each made the slot a G0.
#[test]
fn a_guessed_z_does_not_turn_a_slot_into_g0() {
    assert_edits("G0 X-10 Y0\nG91\nG1 Z-2 F300\nG90\nG1 X70\n", 0, 0);
    assert_edits("G0 X-10 Y0 Z5\nT2 M6\nG0 X-10 Y0\nG1 X70 F300\n", 0, 0);
    assert_edits("G0 X-10 Y0 Z5\nG43 H1\nG1 X70 F300\n", 0, 0);
    assert_edits("G0 X-10 Y0 Z5\nM331\nG1 X70 F300\n", 0, 0);
    assert_edits("G0 X-10 Y0\nG43 H1 Z5\nG1 X70 F300\n", 1, 1);
}

#[test]
fn g91_air_after_a_g90_positioning_line_is_edited() {
    assert_edits("G0 X0 Y0 Z0\nG91\nG1 X10 F600\n", 1, 1);
}

#[test]
fn after_a_tool_change_nothing_is_edited_until_the_axes_are_stated_again() {
    assert_edits("G0 X0 Y0 Z0\nM6\nG1 X10 F600\n", 0, 0);
    assert_edits("G0 X0 Y0 Z0\nM6\nG91\nG1 X10 F600\n", 0, 0);
    assert_edits("G0 X0 Y0 Z0\nM6\nG0 X0 Z0\nG1 X10 F600\n", 0, 0);
    assert_edits("G0 X0 Y0 Z0\nM6\nG0 X0 Y0 Z0\nG1 X10 F600\n", 1, 1);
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

// ---------------------------------------------------------------- slowing down for load

/// Each move is split into as many equal segments as it has loads, with the
/// times the machine gives them. No load is air, any other is cutting.
fn loaded(program: &Program, loads: &[&[f64]], machine: &Machine) -> (Vec<Segment>, Analysis) {
    let letters: Vec<String> = loads
        .iter()
        .map(|l| l.iter().map(|&load| if load > 0.0 { 'o' } else { 'a' }).collect())
        .collect();
    let letters: Vec<&str> = letters.iter().map(String::as_str).collect();
    let (mut segments, mut analysis) = analysed(program, &letters);
    for (s, (result, &load)) in segments
        .iter_mut()
        .zip(analysis.results.iter_mut().zip(loads.iter().copied().flatten()))
    {
        let m = &program.moves[s.move_id as usize];
        let count = loads[s.move_id as usize].len() as f64;
        s.minutes = machine.duration(&m.start, &m.end, m.path_mm(), m.feed) / count;
        result.load = load;
        if load > 0.0 {
            // Cutting, so that the air edits leave it alone.
            result.class = Class::Cutting;
            result.volume = load * s.minutes;
        }
    }
    (segments, analysis)
}

/// The same limit for every tool that the programs here have.
fn limits(max_load: f64) -> BTreeMap<u32, f64> {
    (0..8).map(|tool| (tool, max_load)).collect()
}

/// Limit 100, and no lead-in unless a case sets one.
fn slowing() -> OptimizeSettings {
    OptimizeSettings {
        lead_in: 0.0,
        slow_down: Some(SlowDown { max_load: limits(100.0), min_feed: 1.0 }),
        ..settings()
    }
}

fn slow_plan_on(program: &Program, loads: &[&[f64]], machine: &Machine, settings: &OptimizeSettings) -> Plan {
    let (segments, analysis) = loaded(program, loads, machine);
    plan(program, &segments, &analysis, machine, &stock(), settings).unwrap_or_else(|e| panic!("{e}"))
}

fn slow_plan(text: &str, loads: &[&[f64]], lead_in: f64) -> Plan {
    let settings = OptimizeSettings { lead_in, ..slowing() };
    slow_plan_on(&program(text), loads, &machine(), &settings)
}

fn slow(from: (u32, f64), to: (u32, f64), speed: f64) -> Edit {
    edit(from, to, Replacement::Slow { feed: Feed::Speed(speed) })
}

/// F 600 slowed by this many steps.
fn f(steps: i32) -> f64 {
    600.0 * 0.9_f64.powi(steps)
}

/// Ten 1 mm segments with these loads at these places, air or light elsewhere.
fn ten(heavy: &[(usize, f64)]) -> [f64; 10] {
    let mut loads = [50.0; 10];
    for &(at, load) in heavy {
        loads[at] = load;
    }
    loads
}

const LINE: &str = "G1 X10 F600\n";

#[test]
fn without_slow_down_no_feed_is_lowered() {
    let settings = OptimizeSettings { slow_down: None, ..slowing() };
    let plan = slow_plan_on(&program(LINE), &[&ten(&[(4, 1000.0)])], &machine(), &settings);
    assert_plan(plan, &[]);
}

#[test]
fn the_speed_is_a_power_of_0_9_that_keeps_the_load_within_the_limit() {
    let cases = [
        (100.0, None),
        (100.0001, Some(1)),
        (100.0 / 0.9, Some(1)),
        (100.0 / 0.9 + 0.001, Some(2)),
        (100.0 / 0.81, Some(2)),
        (100.0 / 0.81 + 0.001, Some(3)),
        // 0.9^6 is 0.53, 0.9^7 is 0.48.
        (200.0, Some(7)),
    ];
    for (load, steps) in cases {
        let expected: Vec<Edit> =
            steps.map(|n| slow((0, 0.4), (0, 0.5), f(n))).into_iter().collect();
        assert_case(&format!("load {load}"), slow_plan(LINE, &[&ten(&[(4, load)])], 0.0), &expected);
    }
}

#[test]
fn a_segment_slows_for_the_ones_that_start_within_the_lead_in_after_it() {
    let loads = ten(&[(6, 105.0)]);
    for (lead_in, first) in [(0.0, 6), (0.5, 5), (1.0, 5), (1.5, 4), (3.0, 3), (100.0, 0)] {
        let expected = [slow((0, f64::from(first) / 10.0), (0, 0.7), f(1))];
        assert_case(&format!("lead-in {lead_in}"), slow_plan(LINE, &[&loads], lead_in), &expected);
    }
}

#[test]
fn the_lowest_speed_within_reach_counts() {
    // Segments 2 and 3 see only 3, segments 4 and 5 see the heavier 5 or 6.
    let loads = ten(&[(3, 105.0), (6, 120.0)]);
    let expected = [slow((0, 0.1), (0, 0.4), f(1)), slow((0, 0.4), (0, 0.7), f(2))];
    assert_plan(slow_plan(LINE, &[&loads], 2.0), &expected);
    // A heavier place that is nearer wins over a farther lighter one too.
    let loads = ten(&[(3, 120.0), (6, 105.0)]);
    let expected = [slow((0, 0.1), (0, 0.4), f(2)), slow((0, 0.4), (0, 0.7), f(1))];
    assert_plan(slow_plan(LINE, &[&loads], 2.0), &expected);
}

#[test]
fn heavy_places_close_together_and_equal_steps_are_one_edit() {
    let loads = ten(&[(3, 105.0), (5, 110.0)]);
    assert_plan(slow_plan(LINE, &[&loads], 1.0), &[slow((0, 0.2), (0, 0.6), f(1))]);
    let apart = [slow((0, 0.3), (0, 0.4), f(1)), slow((0, 0.5), (0, 0.6), f(1))];
    assert_plan(slow_plan(LINE, &[&loads], 0.0), &apart);
}

#[test]
fn the_look_ahead_reaches_earlier_moves_and_each_move_has_its_own_edit() {
    let loads: [&[f64]; 2] = [&[50.0; 5], &[105.0, 50.0, 50.0, 50.0, 50.0]];
    let expected = [slow((0, 0.6), (0, 1.0), f(1)), slow((1, 0.0), (1, 0.2), f(1))];
    for between in ["", "F600\n", "(note)\n\n", "G90\n"] {
        let text = format!("G1 X5 F600\n{between}G1 X10\n");
        assert_case(between, slow_plan(&text, &loads, 2.0), &expected);
    }
}

#[test]
fn rapids_and_barriers_end_the_look_ahead() {
    let heavy: &[f64] = &[105.0, 50.0, 50.0, 50.0, 50.0];
    for between in ["M8", "M5", "G4 P1", "T2", "G92 X5"] {
        let text = format!("G1 X5 F600\n{between}\nG1 X10\n");
        let plan = slow_plan(&text, &[&[50.0; 5], heavy], 5.0);
        assert_case(between, plan, &[slow((1, 0.0), (1, 0.2), f(1))]);
    }
    let plan = slow_plan("G1 X5 F600\nG0 X6\nG1 X11\n", &[&[50.0; 5], &[0.0], heavy], 5.0);
    assert_plan(plan, &[slow((2, 0.0), (2, 0.2), f(1))]);
}

#[test]
fn a_load_that_cannot_be_slowed_still_slows_what_comes_before() {
    let heavy: &[f64] = &[105.0, 50.0];
    let before = [slow((0, 0.6), (0, 1.0), f(1))];
    // On a line with another command.
    let plan = slow_plan("G1 X5 F600\nG1 X7 M5\n", &[&[50.0; 5], heavy], 2.0);
    assert_plan(plan, &before);
}

#[test]
fn only_moves_from_a_certain_position_are_slowed() {
    let cases: [(&str, usize); 3] = [
        ("G1 X10 F600\n", 0),
        ("G0 X0 Y0\nG1 X10 F600\n", 0),
        ("G0 X0 Y0 Z0\nG1 X10 Y1 F600\n", 1),
    ];
    for (text, edits) in cases {
        let program = parsed(text, ZERO);
        let loads: Vec<&[f64]> = program
            .moves
            .iter()
            .map(|m| if m.motion == Motion::Rapid { &[] as &[f64] } else { &[200.0; 5] })
            .collect();
        let plan = slow_plan_on(&program, &loads, &machine(), &slowing());
        assert_eq!(plan.edits.len(), edits, "{text}: {:?}", plan.edits);
    }
}

#[test]
fn an_inverse_time_move_is_slowed_to_more_minutes_down_to_the_lowest_feed() {
    // 10 mm in 1/60 min is 600 mm/min. The edit covers 1 mm of it.
    let program = program("G93\nG1 X10 F60\n");
    let cases = [
        (105.0, 1.0, Some(600.0 * 0.9)),
        (200.0, 1.0, Some(f(7))),
        (200.0, 300.0, Some(300.0)),
        (200.0, 600.0, None),
        (200.0, 700.0, None),
    ];
    for (load, min_feed, speed) in cases {
        let settings = OptimizeSettings {
            slow_down: Some(SlowDown { max_load: limits(100.0), min_feed }),
            ..slowing()
        };
        let plan = slow_plan_on(&program, &[&ten(&[(4, load)])], &machine(), &settings);
        let expected = speed.map(|speed| {
            let feed = Feed::Minutes(1.0 / speed);
            edit((0, 0.4), (0, 0.5), Replacement::Slow { feed })
        });
        let expected: Vec<Edit> = expected.into_iter().collect();
        assert_case(&format!("load {load}, lowest {min_feed}"), plan, &expected);
    }
}

#[test]
fn f_is_not_lowered_below_the_lowest_feed_and_no_move_gets_faster() {
    for (min_feed, expected) in
        [(100.0, Some(f(7))), (300.0, Some(300.0)), (599.0, Some(599.0)), (600.0, None), (700.0, None)]
    {
        let settings = OptimizeSettings {
            slow_down: Some(SlowDown { max_load: limits(100.0), min_feed }),
            ..slowing()
        };
        let plan = slow_plan_on(&program(LINE), &[&[200.0; 10]], &machine(), &settings);
        let expected: Vec<Edit> =
            expected.map(|feed| slow((0, 0.0), (0, 1.0), feed)).into_iter().collect();
        assert_case(&format!("lowest feed {min_feed}"), plan, &expected);
    }
}

#[test]
fn a_move_that_an_axis_limit_slows_gets_an_f_that_slows_it_further() {
    // Z goes 1000 mm/min at most, so F3000 takes 10 mm / 1000.
    let program = program("G1 Z-10 F3000\n");
    let plan = |min_feed| {
        let settings = OptimizeSettings {
            slow_down: Some(SlowDown { max_load: limits(100.0), min_feed }),
            ..slowing()
        };
        slow_plan_on(&program, &[&[105.0; 10]], &machine(), &settings)
    };
    assert_plan(plan(1.0), &[slow((0, 0.0), (0, 1.0), 900.0)]);
    assert_plan(plan(950.0), &[slow((0, 0.0), (0, 1.0), 950.0)]);
    // At 1000 or more it would take as long as before.
    for min_feed in [1000.0, 2000.0] {
        assert_plan(plan(min_feed), &[]);
    }
}

/// One F for them all must still slow each as much as it needs: a sum of their
/// times would leave the one that already takes longer too fast.
#[test]
fn an_edit_gets_the_lowest_f_that_one_of_its_segments_needs() {
    let program = program(LINE);
    let (mut segments, analysis) = loaded(&program, &[&[105.0; 10]], &machine());
    // As where an axis limit slows a part of an arc to half the speed.
    segments[3].minutes *= 2.0;
    let plan = plan(&program, &segments, &analysis, &machine(), &stock(), &slowing()).unwrap();
    assert_plan(plan, &[slow((0, 0.0), (0, 1.0), f(1) / 2.0)]);
}

#[test]
fn turning_moves_are_slowed_by_the_feed_distance() {
    // At radius 100 a turn counts as 360 mm or more, so F is degrees/min when
    // only A turns. At radius 10 a turn counts as 62.8 mm, more than the X path.
    for text in ["G0 Z100\nG1 A90 F600\n", "G0 Z10\nG1 X10 A360 F600\n"] {
        let program = program(text);
        let loads: [&[f64]; 2] = [&[], &[105.0; 4]];
        let plan = slow_plan_on(&program, &loads, &machine(), &slowing());
        assert_case(text, plan, &[slow((1, 0.0), (1, 1.0), f(1))]);
    }
}

#[test]
fn a_part_of_a_turning_move_gets_an_f_for_its_own_radius() {
    let machine = machine();
    // Where the radius grows the first half counts less than its share. Where it
    // shrinks it counts more, so its F is above that of the line, though slower.
    for (text, above) in
        [("G0 Z10\nG1 X10 Z20 A360 F60\n", false), ("G0 Z20\nG1 X10 Z10 A360 F60\n", true)]
    {
        let program = program(text);
        let m = &program.moves[1];
        let plan = slow_plan_on(&program, &[&[], &[105.0, 50.0]], &machine, &slowing());
        let minutes = machine.duration(&m.start, &m.end, m.path_mm(), m.feed) / 2.0;
        let distance = machine.feed_distance(&m.at(0.0), &m.at(0.5), m.path_mm() / 2.0);
        let feed = distance / (minutes / 0.9);
        assert_eq!(feed > 60.0, above, "{text}: F{feed}");
        assert_case(text, plan, &[slow((1, 0.0), (1, 0.5), feed)]);
    }
}

#[test]
fn a_full_circle_is_slowed() {
    let program = program("F600\nG2 I5\n");
    let plan = slow_plan_on(&program, &[&[105.0; 8]], &machine(), &slowing());
    assert_plan(plan, &[slow((0, 0.0), (0, 1.0), f(1))]);
}

#[test]
fn slow_edits_fill_what_the_air_edits_leave() {
    // X0 to X9 becomes G0; the millimeter of lead-in slows for the cut after it.
    let mut loads = [0.0; 20];
    loads[10..].fill(105.0);
    let settings = OptimizeSettings { lead_in: 1.0, ..slowing() };
    let plan = slow_plan_on(&program("G1 X20 F600\n"), &[&loads], &machine(), &settings);
    assert_plan(plan, &[rapid((0, 0.0), (0, 0.45)), slow((0, 0.45), (0, 1.0), f(1))]);
    // With a long look ahead the air still is rapid, not slowed.
    let text = "G1 X20 F600\nG1 X30\n";
    let settings = OptimizeSettings { lead_in: 5.0, ..slowing() };
    let loads: [&[f64]; 2] = [&[0.0; 20], &[105.0; 10]];
    let plan = slow_plan_on(&program(text), &loads, &machine(), &settings);
    let expected = [
        rapid((0, 0.0), (0, 0.75)),
        slow((0, 0.75), (0, 1.0), f(1)),
        slow((1, 0.0), (1, 1.0), f(1)),
    ];
    assert_plan(plan, &expected);
}

#[test]
fn a_line_with_a_slow_edit_is_slowed() {
    let program = program("G1 X10 F600\nG1 X20\n");
    let edits = vec![
        rapid((0, 0.0), (0, 0.5)),
        slow((0, 0.5), (0, 0.75), 100.0),
        slow((1, 0.0), (1, 1.0), 100.0),
    ];
    let fates = line_fates(&program, &Plan { edits, ..Plan::default() });
    assert_eq!(fates, [LineFate::Slowed, LineFate::Slowed]);
}

#[test]
fn a_load_limit_and_lowest_feed_of_zero_or_less_are_errors() {
    // Also when nothing would be slowed.
    let program = program("G1 X10 F600\n");
    let (segments, analysis) = loaded(&program, &[&[1.0; 2]], &machine());
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for (name, max_load, min_feed) in
            [("the load limit", bad, 50.0), ("the lowest feed", 100.0, bad)]
        {
            let settings = OptimizeSettings {
                slow_down: Some(SlowDown { max_load: limits(max_load), min_feed }),
                ..settings()
            };
            let result = plan(&program, &segments, &analysis, &machine(), &stock(), &settings);
            let error = result.expect_err(name).message;
            assert!(error.starts_with(name), "{error}");
            assert!(name == "the lowest feed" || error.contains("T0"), "{error}");
        }
    }
}

/// The plan of a move of T1 and one of T2, both heavy, with these limits.
fn two_tool_plan(max_load: &[(u32, f64)]) -> Plan {
    let program = program("T1 M6\nG1 X10 F600\nT2 M6\nG1 X20\n");
    let settings = OptimizeSettings {
        slow_down: Some(SlowDown { max_load: max_load.iter().copied().collect(), min_feed: 1.0 }),
        ..slowing()
    };
    let (mut segments, analysis) = loaded(&program, &[&[105.0; 5], &[105.0; 5]], &machine());
    for s in &mut segments {
        s.tool = s.move_id + 1;
    }
    plan(&program, &segments, &analysis, &machine(), &stock(), &settings).unwrap()
}

#[test]
fn each_tool_is_slowed_by_its_own_limit() {
    let first = slow((0, 0.0), (0, 1.0), f(1));
    let second = slow((1, 0.0), (1, 1.0), f(1));
    assert_plan(two_tool_plan(&[(1, 100.0)]), &[first.clone()]);
    assert_plan(two_tool_plan(&[(2, 100.0)]), &[second.clone()]);
    assert_plan(two_tool_plan(&[(1, 100.0), (2, 100.0)]), &[first.clone(), second.clone()]);
    // 105 x 0.9 is above 90.
    assert_plan(two_tool_plan(&[(1, 100.0), (2, 90.0)]), &[first, slow((1, 0.0), (1, 1.0), f(2))]);
    // A limit for a tool that is not used does nothing.
    assert_plan(two_tool_plan(&[(3, 1.0)]), &[]);
    assert_plan(two_tool_plan(&[]), &[]);
}

// ---------------------------------------------------------------- random analyses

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

/// What the slow edits of a plan must satisfy, and that those for air are the
/// same with and without them.
fn assert_slow_sound(program: &Program, plan: &Plan, without: &Plan, slow_down: &SlowDown) {
    let (slows, others): (Vec<&Edit>, Vec<&Edit>) =
        plan.edits.iter().partition(|e| matches!(e.replacement, Replacement::Slow { .. }));
    assert_eq!(others, without.edits.iter().collect::<Vec<_>>());
    for pair in plan.edits.windows(2) {
        assert!((pair[0].to.move_id, pair[0].to.t) <= (pair[1].from.move_id, pair[1].from.t));
    }
    for e in slows {
        let Replacement::Slow { feed } = e.replacement else { unreachable!() };
        let m = &program.moves[e.from.move_id as usize];
        assert_eq!(e.from.move_id, e.to.move_id, "{e:?}");
        assert!(e.from.t < e.to.t && m.motion != Motion::Rapid, "{e:?}");
        assert!(rate(feed) >= slow_down.min_feed && rate(feed) < rate(m.feed.unwrap()), "{e:?}");
        let content = &program.lines[m.line as usize].content;
        assert!(
            matches!(content, camulator::gcode::LineContent::Move { has_other_commands: false, .. }),
            "{e:?}"
        );
        assert!(from_certain(program, m), "{e:?}");
    }
}

/// A counts if the program has any.
fn from_certain(program: &Program, m: &camulator::gcode::Move) -> bool {
    let turns = program.moves.iter().any(|m| m.stated[3] || m.start[3] != m.end[3]);
    (0..3).all(|k| m.certain[k]) && (m.certain[3] || !turns)
}

/// What every plan must satisfy, whatever the program and the analysis.
fn assert_sound(program: &Program, segments: &[Segment], analysis: &Analysis, plan: &Plan) {
    let settings = settings();
    let key = |c: Cursor| (c.move_id, c.t);
    for pair in plan.edits.windows(2) {
        assert!(key(pair[0].to) <= key(pair[1].from), "{pair:?}");
    }
    let for_air = |e: &&Edit| !matches!(e.replacement, Replacement::Slow { .. });
    for e in plan.edits.iter().filter(for_air) {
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
        let skips = matches!(e.replacement, Replacement::Relink { turns, .. } if turns != 0);
        assert!(skips || feed + 1e-6 >= settings.min_air_run, "{e:?}");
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
        assert!(from_certain(program, start), "{e:?}");
    }
    assert_eq!(line_fates(program, plan).len(), program.lines.len());
}

fn plan_random_analyses(seeds: std::ops::Range<u64>, programs: usize) {
    let (mut edits, mut tried, mut slows) = (0, 0, 0);
    let plan_fn = plan;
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

                // Slowing compares F with the time a part takes: real times here.
                let mut timed = segments.clone();
                for s in &mut timed {
                    let m = &program.moves[s.move_id as usize];
                    let minutes = machine.duration(&m.start, &m.end, m.path_mm(), m.feed);
                    s.minutes = minutes * (s.t1 - s.t0);
                }
                let slow_down =
                    SlowDown { max_load: limits([30.0, 99.0, 100.0][random.below(3)]), min_feed: 50.0 };
                let slowing = OptimizeSettings {
                    lead_in: [0.0, 1.0, 7.0][random.below(3)],
                    ..settings()
                };
                let slowed = OptimizeSettings { slow_down: Some(slow_down.clone()), ..slowing.clone() };
                let plan_with = |settings: &OptimizeSettings| {
                    plan_fn(&program, &timed, &analysis, &machine, &stock(), settings)
                        .unwrap_or_else(|e| panic!("{e} for {text}"))
                };
                let (with, without) = (plan_with(&slowed), plan_with(&slowing));
                assert_slow_sound(&program, &with, &without, &slow_down);
                slows += with.edits.len() - without.edits.len();
            }
        }
    }
    assert!(edits > tried, "only {edits} edits in {tried} plans");
    assert!(slows > tried, "only {slows} slow edits in {tried} plans");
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

// ---------------------------------------------------------------- skipped turns

/// The plan where drop_turns takes what is left out of A.
fn relinked_dropping(text: &str, classes: &[&str]) -> Plan {
    let mut machine = dogleg();
    machine.dialect.drop_turns = Some("G92.4 A0 S0".to_string());
    let mut program = parse(text, ZERO, &machine.dialect).unwrap_or_else(|e| panic!("{e}"));
    program.moves.iter_mut().for_each(|m| m.certain = [true; 4]);
    plan_on(&program, classes, &machine, &stock(), &settings())
}

/// The turns of each relink of the plan for this program.
fn turns_of(text: &str, classes: &[&str]) -> Vec<i32> {
    // drop_turns follows, far enough up that the same is left of any A.
    let classes: Vec<&str> = classes.iter().copied().chain(["c"]).collect();
    let plan = relinked_dropping(&format!("{text}G0 X40 A36000.5\nG92.4 A0 S0\n"), &classes);
    plan.edits
        .iter()
        .filter_map(|e| match e.replacement {
            Replacement::Relink { turns, .. } => Some(turns),
            _ => None,
        })
        .collect()
}

#[test]
fn a_relink_leaves_at_most_half_a_turn() {
    for (a, turns) in [
        (90, 0),
        (180, 0),
        (-180, 0),
        (181, 1),
        (-181, -1),
        (360, 1),
        (540, 1),
        (-540, -1),
        (541, 2),
        (10800, 30),
    ] {
        let text = format!("G1 X30 A{a} F600\n");
        assert_eq!(turns_of(&text, &[AIR10]), [turns], "A{a}");
    }
}

#[test]
fn the_shortest_air_run_does_not_apply_where_turns_are_skipped() {
    assert_eq!(turns_of("G1 X1 A3600 F600\n", &[AIR10]), [10]);
    assert_eq!(turns_of("G1 X1 A90 F600\n", &[AIR10]), [] as [i32; 0]);
}

#[test]
fn g0_is_relinked_by_itself_only_to_skip_turns() {
    // After a cut, at the end of the program.
    let unwinding = "G1 X10 A3600 F600\nG0 Z5\nG0 A0\nG0 X40 A36000.5\nG92.4 A0 S0\n";
    let plan = relinked_dropping(unwinding, &["cccccccccc", AIR10, AIR10, "c"]);
    let expected = Replacement::Relink {
        clear_z: max_radius(),
        plunge_from_z: 5.0,
        plunge_feed: 200.0,
        turns: -10,
    };
    assert_plan(plan, &[edit((1, 0.0), (2, 1.0), expected)]);
    // A G0 before air feed that turns nothing is left alone, the feed is not.
    let positioning = "G1 X10 F600\nG0 Z5\nG0 X50\nG1 X80\n";
    let plan = relinked(positioning, &["cccccccccc", AIR10, AIR10, AIR10]);
    assert!(plan.edits.iter().all(|e| e.from.move_id == 3), "{plan:?}");
}

/// Turning them back would cost what leaving them out saves, and would have to
/// be done at a safe height.
#[test]
fn turns_are_not_left_out_where_they_would_have_to_be_turned_back() {
    let long = "a".repeat(20);
    let ends = ["", "M30\n", "M2\n"].map(String::from);
    // Each would have to turn them back before drop_turns is reached.
    let first = ["M6", "M100", "G92 A200", "G28 A0", "G28", "G53 G0 A200"];
    let before_the_drop = first.map(|line| format!("{line}\nG92.4 A0 S0\n"));
    for rest in ends.into_iter().chain(before_the_drop) {
        let text = format!("G0 X0 A0\nG1 X30 A200 F600\n{rest}");
        let classes = ["", &long];
        let plan = relinked_dropping(&text, &classes);
        let turns: Vec<_> = plan.edits.iter().filter(|e| skips(e)).collect();
        assert!(turns.is_empty(), "{rest:?}: {turns:?}");
    }
}

fn skips(edit: &Edit) -> bool {
    matches!(edit.replacement, Replacement::Relink { turns, .. } if turns != 0)
}

#[test]
fn a_program_that_needs_its_turns_keeps_them() {
    // 0.2 min, so that a relink that turns all of A200 is still faster.
    let long = "a".repeat(20);
    assert_eq!(turns_of("G1 X30 A200 F600\n", &[&long]), [1]);
    for rest in ["G92.1\n", "G92.2\n"] {
        // Without the turn left out, the relink still beats the run.
        let text = format!("G1 X30 A200 F600\n{rest}");
        assert_eq!(turns_of(&text, &[&long]), [0], "{rest}");
    }
}

/// A turn that hardly moves the tip is not counted as distance before the
/// material: the tool would arrive too fast, much closer than the lead-in.
#[test]
fn the_lead_in_is_measured_at_the_tip() {
    let program = program("G1 X10 F600\nG1 X20\n");
    let (mut segments, analysis) = analysed(&program, &[AIR10, "cccccccccc"]);
    // The tip travels 0.1 mm in each of the last five, whatever their length.
    for (i, segment) in segments.iter_mut().enumerate().take(10).skip(5) {
        let pose = |x: f64| Pose { tip: [x, 0.0, 0.0], axis: [0.0, 0.0, 1.0] };
        let x = (i - 5) as f64 * 0.1;
        segment.path = Path::Straight { start: pose(x), end: pose(x + 0.1) };
    }
    for i in 0..5 {
        let pose = |x: f64| Pose { tip: [x, 0.0, 0.0], axis: [0.0, 0.0, 1.0] };
        segments[i].path = Path::Straight { start: pose(i as f64), end: pose(i as f64 + 1.0) };
    }
    let settings = OptimizeSettings { lead_in: 0.6, min_air_run: 0.0, ..settings() };
    let plan = plan(&program, &segments, &analysis, &machine(), &stock(), &settings).unwrap();
    // 0.5 mm of the short ones and one long one are given back.
    let end = plan.edits.last().expect("an edit").to;
    assert!((end.t - 0.4).abs() < 1e-9, "{plan:?}");
}

/// Planning must take time in proportion to the program. With a look at all
/// moves for each run, this takes minutes.
#[test]
fn a_million_short_air_moves_are_planned_in_time() {
    const COUNT: usize = 200_000;
    let mut text = String::from("G0 X0 Y0 Z4\n");
    for i in 0..COUNT {
        text.push_str(if i % 2 == 0 { "G1 X1 F600\n" } else { "G1 X0 F600\n" });
    }
    let mut program = program(&text);
    // A has not been stated: whether the program turns it matters.
    program.moves.iter_mut().for_each(|m| m.certain[3] = false);
    let mut classes = vec!["a"; program.moves.len()];
    // A run of five moves, then a cut.
    for class in classes.iter_mut().step_by(6) {
        *class = "c";
    }
    let (segments, analysis) = analysed(&program, &classes);
    let settings = OptimizeSettings { lead_in: 0.5, min_air_run: 0.0, ..settings() };
    let start = std::time::Instant::now();
    let plan = plan(&program, &segments, &analysis, &machine(), &stock(), &settings).unwrap();
    let took = start.elapsed();
    assert!(plan.edits.len() > COUNT / 8);
    assert!(took.as_secs() < 20, "{took:?}");
}
