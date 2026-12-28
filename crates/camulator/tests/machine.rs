mod common;

use std::f64::consts::PI;

use camulator::geom::Axes;
use camulator::gcode::{Dialect, Feed, Firmware};
use camulator::machine::{FeedRule, Machine, RotaryAxis};
use camulator::stock::{Stock, StockShape, ZZero};
use common::{centerline_stock, table, TempDir, EPS, UP, ZERO};

fn machine(rotary: Option<RotaryAxis>) -> Machine {
    // XYZ in mm/min, A in degrees/min.
    let max_rate = [1000.0, 1000.0, 500.0, 3600.0];
    Machine { rotary, max_rate, ..common::machine() }
}

/// Program zero is the stock frame origin.
fn round_stock() -> Stock {
    centerline_stock(StockShape::Cylinder { length: 100.0, diameter: 40.0 })
}

fn axes(x: f64, y: f64, z: f64, a: f64) -> Axes {
    [x, y, z, a]
}

#[track_caller]
fn assert_near(what: &str, got: f64, expected: f64) {
    assert!((got - expected).abs() < EPS, "{what}: got {got}, expected {expected}");
}

// pose. Rotation about +X by 90 takes (y, z) to (-z, y).

#[test]
fn pose_adds_the_program_zero_then_turns_about_the_table_axis() {
    let a = Some(table());
    let reversed = Some(RotaryAxis { reversed: true, ..table() });
    let off_center = Some(RotaryAxis { center: [2.0, 3.0], ..table() });
    let round = round_stock();
    // Program zero = (5, 3, 20) in the stock frame.
    let surface = Stock { z_zero: ZZero::Surface, xy_zero: [5.0, 3.0], ..round_stock() };
    let (back, front) = ([0.0, -1.0, 0.0], [0.0, 1.0, 0.0]);
    let point = |a| [10.0, 5.0, 20.0, a];
    // (rotary axis, stock, position of the axes, tip, direction of the tool)
    for (name, rotary, stock, at, tip, direction) in [
        // A is not an axis of this machine.
        ("without a rotary axis only the program zero is added",
            None, &surface, [10.0, 1.0, -2.0, 90.0], [15.0, 4.0, 18.0], UP),
        ("A0 leaves the point in place",
            a.clone(), &round, point(0.0), [10.0, 5.0, 20.0], UP),
        ("A90 turns the tool right-handed about X",
            a.clone(), &round, point(90.0), [10.0, -20.0, 5.0], back),
        ("A-90 turns the other way",
            a.clone(), &round, point(-90.0), [10.0, 20.0, -5.0], front),
        ("A360 is the same as 0",
            a.clone(), &round, point(360.0), [10.0, 5.0, 20.0], UP),
        ("reversed, A90 acts as -90",
            reversed.clone(), &round, point(90.0), [10.0, 20.0, -5.0], front),
        ("reversed, A-90 acts as 90",
            reversed, &round, point(-90.0), [10.0, -20.0, 5.0], back),
        // Point = (15, 3, 20), turned = (15, -20, 3).
        ("the rotation applies after the program zero is added",
            a, &surface, [10.0, 0.0, 0.0, 90.0], [15.0, -20.0, 3.0], back),
        // Relative to the center (0, 10), turned (-10, 0), plus center (-8, 3).
        ("an off-center axis turns about its center",
            off_center, &round, [10.0, 2.0, 13.0, 90.0], [10.0, -8.0, 3.0], back),
    ] {
        let pose = machine(rotary).pose(stock, &at);
        for i in 0..3 {
            assert_near(&format!("{name}: tip {i}"), pose.tip[i], tip[i]);
            assert_near(&format!("{name}: axis {i}"), pose.axis[i], direction[i]);
        }
    }
}

// duration, in minutes

#[track_caller]
fn assert_minutes(m: &Machine, from: Axes, to: Axes, path_mm: f64, feed: Option<f64>, expected: f64) {
    assert_near("minutes", m.duration(&from, &to, path_mm, feed.map(Feed::Speed)), expected);
}

fn with_rule(feed_rule: FeedRule) -> Machine {
    machine(Some(RotaryAxis { feed_rule, ..table() }))
}

/// With and without an A axis.
fn both_machines() -> [Machine; 2] {
    [machine(None), machine(Some(table()))]
}

#[test]
fn feed_time_is_the_path_length_over_feed() {
    let straight = axes(100.0, 0.0, 0.0, 0.0);
    // (end, path length, feed, minutes)
    for (name, to, path, feed, expected) in [
        ("linear move", straight, 100.0, 200.0, 0.5),
        // Half circle of radius 5 between ends 10 apart.
        ("arc: path, not chord", axes(10.0, 0.0, 0.0, 0.0), 5.0 * PI, 100.0, 5.0 * PI / 100.0),
        ("full circle, whose ends coincide", ZERO, 20.0 * PI, 100.0, PI / 5.0),
        // Segments are often exactly this long. F still counts.
        ("a move of exactly 1 mm", axes(1.0, 0.0, 0.0, 0.0), 1.0, 100.0, 0.01),
    ] {
        for m in both_machines() {
            assert_near(name, m.duration(&ZERO, &to, path, Some(Feed::Speed(feed))), expected);
        }
    }
}

#[test]
fn full_circle_with_rotation_is_not_a_rotary_only_move() {
    let to = axes(0.0, 0.0, 0.0, 40.0);
    assert_minutes(&machine(Some(table())), ZERO, to, 30.0, Some(100.0), 0.3);
}

#[test]
fn feed_time_is_limited_by_each_axis_own_speed() {
    let m = machine(Some(table()));
    let diagonal = 100.0 * 2.0_f64.sqrt();
    // (end, path length, feed, minutes)
    for (name, to, path, feed, expected) in [
        // 100 mm at 1000 mm/min, not at F5000.
        ("a linear axis", axes(100.0, 0.0, 0.0, 0.0), 100.0, 5000.0, 0.1),
        // X needs 100/1000 = 0.1, Z needs 100/500 = 0.2.
        ("the slowest axis of the move", axes(100.0, 0.0, -100.0, 0.0), diagonal, 1e6, 0.2),
        // X and Y each need 0.1 at their own limit.
        ("each axis, not the path", axes(100.0, 100.0, 0.0, 0.0), diagonal, 1e6, 0.1),
        // F alone gives 1/360 min; A needs 360/3600 = 0.1.
        ("a rotary axis", axes(1.0, 0.0, 0.0, 360.0), 1.0, 360.0, 0.1),
        ("a rotary only move", axes(0.0, 0.0, 0.0, -360.0), 0.0, 7200.0, 0.1),
    ] {
        assert_near(name, m.duration(&ZERO, &to, path, Some(Feed::Speed(feed))), expected);
    }
}

#[test]
fn g0_time_is_that_of_the_slowest_axis() {
    // X 200/1000 = 0.2, A 360/3600 = 0.1
    let to = axes(200.0, 0.0, 0.0, 360.0);
    for m in both_machines() {
        assert_minutes(&m, ZERO, to, 200.0, None, 0.2);
    }
}

#[test]
fn g0_time_follows_the_travel_of_each_axis() {
    let m = machine(Some(table()));
    // (start, end, path length, minutes)
    for (name, from, to, path, expected) in [
        // A 720/3600 = 0.2, X 100/1000 = 0.1
        ("each axis has its own limit", ZERO, axes(100.0, 0.0, 0.0, 720.0), 100.0, 0.2),
        ("the direction does not matter", axes(100.0, 0.0, 0.0, 0.0), ZERO, 100.0, 0.1),
        // 350 to -10 is 360 degrees: 360 / 3600
        ("rotary travel is not wrapped at 360",
            axes(0.0, 0.0, 0.0, 350.0), axes(0.0, 0.0, 0.0, -10.0), 0.0, 0.1),
    ] {
        assert_near(name, m.duration(&from, &to, path, None), expected);
    }
}

#[test]
fn a_move_that_goes_nowhere_takes_no_time() {
    for feed in [None, Some(100.0)] {
        for m in both_machines() {
            assert_minutes(&m, ZERO, ZERO, 0.0, feed, 0.0);
        }
    }
}

// clearance_z, in program coordinates

/// Cross-section 30 x 40: top at z = 20, largest radius sqrt(15^2 + 20^2) = 25.
fn square_stock(z_zero: ZZero) -> Stock {
    Stock {
        shape: StockShape::Box { x: 100.0, y: 30.0, z: 40.0 },
        z_zero,
        xy_zero: [0.0, 0.0],
    }
}

fn clearance(center: [f64; 2], z_zero: ZZero, rotates: bool) -> f64 {
    let m = machine(Some(RotaryAxis { center, ..table() }));
    m.clearance_z(&square_stock(z_zero), 5.0, rotates)
}

#[test]
fn clearance_without_rotation_is_above_the_stock_top_whatever_the_rotary_center() {
    // 20 + 5, minus program zero at z = 20 or 0
    for (name, center, z_zero, expected) in [
        ("zero on the surface", [0.0; 2], ZZero::Surface, 5.0),
        ("zero on the centerline", [0.0; 2], ZZero::Centerline, 25.0),
        ("the rotary center is ignored", [4.0, 3.0], ZZero::Centerline, 25.0),
    ] {
        assert_near(name, clearance(center, z_zero, false), expected);
    }
}

#[test]
fn clearance_on_a_machine_without_a_rotary_axis_is_above_the_stock_top() {
    let got = machine(None).clearance_z(&square_stock(ZZero::Centerline), 5.0, false);
    assert_near("no rotary axis", got, 25.0);
}

#[test]
fn clearance_with_rotation_is_above_the_largest_radius_from_the_rotary_center() {
    for (name, center, z_zero, expected) in [
        // 25 + 5, minus program zero
        ("zero on the centerline", [0.0; 2], ZZero::Centerline, 30.0),
        ("zero on the surface", [0.0; 2], ZZero::Surface, 10.0),
        // z = 3 + (25 + 3) + 5
        ("center above the centerline", [0.0, 3.0], ZZero::Centerline, 36.0),
        // z = -5 + (25 + 5) + 5
        ("center below the centerline", [0.0, -5.0], ZZero::Centerline, 30.0),
        // distance sqrt(4^2 + 3^2) = 5; z = 3 + (25 + 5) + 5
        ("the sideways offset of the center counts", [4.0, 3.0], ZZero::Centerline, 38.0),
    ] {
        assert_near(name, clearance(center, z_zero, true), expected);
    }
}

// validate

#[track_caller]
fn assert_invalid(m: Machine) {
    assert!(m.validate().is_err(), "accepted {m:?}");
}

#[test]
fn validate_accepts_three_and_four_axis_machines() {
    assert!(machine(None).validate().is_ok());
    assert!(machine(Some(table())).validate().is_ok());
}

#[test]
fn validate_rejects_a_center_that_is_not_finite() {
    for bad in [f64::NAN, f64::INFINITY] {
        assert_invalid(machine(Some(RotaryAxis { center: [bad, 0.0], ..table() })));
    }
}

#[test]
fn validate_rejects_an_unusable_speed_limit_on_an_axis_the_machine_has() {
    for index in [0, 1, 2, 3] {
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let mut m = machine(Some(table()));
            m.max_rate[index] = bad;
            assert_invalid(m);
        }
    }
}

// machine files

fn shipped() -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines")
}

#[test]
fn every_shipped_machine_file_loads_and_says_where_its_numbers_come_from() {
    let files = std::fs::read_dir(shipped()).unwrap().map(|entry| entry.unwrap().path());
    let profiles: Vec<Machine> = files
        .filter(|path| path.extension().map_or(false, |extension| extension == "json"))
        .map(|path| Machine::load(&path).unwrap())
        .collect();
    assert!(!profiles.is_empty());
    for p in &profiles {
        assert!(p.validate().is_ok(), "{p:?}");
        assert!(!p.notes.is_empty(), "{}", p.name);
    }
}

#[test]
fn a_machine_file_survives_a_round_trip() {
    let dir = TempDir::new();
    let mut m = machine(Some(table()));
    m.rotary = Some(RotaryAxis { feed_rule: TURN_LENGTH, ..table() });
    m.dialect = Dialect { drop_turns: Some("G92.4 A0 S0".to_string()), return_a: Some("G92.4 A0 R0".to_string()), max_line_length: Some(63), firmware: Firmware::MakeraCommunity { seek_rate: 2000.0 } };
    m.save(&dir.file("m.json")).unwrap();
    assert_eq!(Machine::load(&dir.file("m.json")).unwrap(), m);
}

/// The dialect's fields other than the command lines and the line length, and
/// what they mean: None if the file is refused.
#[test]
fn the_firmware_loads_in_every_old_form_and_the_new_one() {
    use Firmware::{MakeraCommunity, Smoothieware, Standard};
    let community = Some(MakeraCommunity { seek_rate: 2000.0 });
    let dir = TempDir::new();
    let path = dir.file("m.json");
    let good = serde_json::to_value(machine(None)).unwrap();
    for (fields, expected) in [
        ("", Some(Standard)),
        (r#""rapid_has_own_feed": false"#, Some(Standard)),
        (r#""rapid_has_own_feed": true"#, Some(Smoothieware)),
        (r#""rapid_has_own_feed": false, "seek_rate": null"#, Some(Standard)),
        (r#""rapid_has_own_feed": true, "seek_rate": null"#, Some(Smoothieware)),
        (r#""rapid_has_own_feed": true, "seek_rate": 2000"#, community),
        (r#""seek_rate": 2000"#, None),
        (r#""rapid_has_own_feed": false, "seek_rate": 2000"#, None),
        (r#""firmware": "Standard""#, Some(Standard)),
        (r#""firmware": "Smoothieware""#, Some(Smoothieware)),
        (r#""firmware": {"MakeraCommunity": {"seek_rate": 2000}}"#, community),
        (r#""firmware": "MakeraCommunity""#, None),
        (r#""firmware": {"MakeraCommunity": {"seek_rate": 2000, "x": 1}}"#, None),
        (r#""firmware": {"MakeraCommunity": {"seek_rate": 0}}"#, None),
        (r#""firmware": "Standard", "rapid_has_own_feed": false"#, None),
        (r#""firmware": "Smoothieware", "seek_rate": 2000"#, None),
        (r#""firmwar": "Standard""#, None),
    ] {
        let mut json = good.clone();
        let dialect = format!(r#"{{"drop_turns": null, "max_line_length": null{}{fields}}}"#,
            if fields.is_empty() { "" } else { ", " });
        json["dialect"] = serde_json::from_str(&dialect).unwrap();
        std::fs::write(&path, json.to_string()).unwrap();
        let loaded = Machine::load(&path);
        assert_eq!(loaded.as_ref().ok().map(|m| m.dialect.firmware), expected, "{fields}: {loaded:?}");
        // Written in the new form, and read back as the same.
        if let Ok(m) = loaded {
            m.save(&path).unwrap();
            let text = std::fs::read_to_string(&path).unwrap();
            assert!(text.contains("firmware") && !text.contains("rapid_has_own_feed"), "{text}");
            assert_eq!(Machine::load(&path).unwrap(), m, "{fields}");
        }
    }
}

#[test]
fn a_bad_machine_file_is_an_error_that_names_the_file() {
    let dir = TempDir::new();
    let good = serde_json::to_value(machine(None)).unwrap();
    let mut misspelled = good.clone();
    misspelled["rapid_is_strait"] = true.into();
    let mut invalid = good.clone();
    invalid["max_rate"][0] = 0.0.into();
    for text in ["{".to_string(), misspelled.to_string(), invalid.to_string()] {
        std::fs::write(dir.file("broken.json"), &text).unwrap();
        let error = Machine::load(&dir.file("broken.json")).unwrap_err();
        assert!(error.message.contains("broken.json"), "{text}: {error}");
    }
}

#[test]
fn validate_rejects_a_bad_feed_rule_or_dialect() {
    for bad in [-1.0, f64::NAN, f64::INFINITY] {
        for rule in [
            FeedRule::TurnLength { extra: bad, min_radius: 1.0, rotary_only_max: 360.0 },
            FeedRule::TurnLength { extra: 30.0, min_radius: bad, rotary_only_max: 360.0 },
            FeedRule::TurnLength { extra: 30.0, min_radius: 1.0, rotary_only_max: bad },
        ] {
            assert_invalid(with_rule(rule));
        }
    }
    let zero_length = FeedRule::TurnLength { extra: 0.0, min_radius: 0.0, rotary_only_max: 360.0 };
    assert_invalid(with_rule(zero_length));
    let zero_max = FeedRule::TurnLength { extra: 30.0, min_radius: 1.0, rotary_only_max: 0.0 };
    assert_invalid(with_rule(zero_max));
    let mut m = machine(Some(table()));
    m.dialect.max_line_length = Some(0);
    assert_invalid(m);
}

/// A line that cannot be read would only fail later, with every program.
#[test]
fn a_command_line_that_is_none_is_not_saved() {
    type Set = fn(&mut Machine, String);
    let drop: Set = |m, line| m.dialect.drop_turns = Some(line);
    let back: Set = |m, line| m.dialect.return_a = Some(line);
    let dir = TempDir::new();
    for (set, line, words) in [
        (drop, "hello", "the line that drops turns"),
        (drop, "G92.4 S0", "the line that drops turns"),
        (drop, "", "the line that drops turns"),
        (back, "hello", "the line that returns A"),
        (back, "G92.4 A5 R0", "the line that returns A"),
    ] {
        let mut m = machine(Some(table()));
        set(&mut m, line.to_string());
        let error = m.save(&dir.file("m.json")).expect_err(line);
        assert!(error.message.starts_with(words), "{line:?}: {error}");
        assert!(!dir.file("m.json").exists(), "{line:?}");
    }
}

// Feed rule: P = 2 pi r + 30, r from the end point's Y and Z

const TURN_LENGTH: FeedRule =
    FeedRule::TurnLength { extra: 30.0, min_radius: 1.0, rotary_only_max: 360.0 };

#[test]
fn turn_length_feed_of_a_mixed_move_uses_the_longer_of_path_and_rotation() {
    let m = with_rule(TURN_LENGTH);
    // r = 10, P = 92.83: 90 degrees count as 23.2 mm, more than the 10 mm path.
    let to = axes(10.0, 6.0, 8.0, 90.0);
    let p = 20.0 * PI + 30.0;
    assert_minutes(&m, axes(0.0, 6.0, 8.0, 0.0), to, 10.0, Some(100.0), 90.0 * p / 360.0 / 100.0);
    // 50 mm of path is more than 23.2.
    let to = axes(50.0, 6.0, 8.0, 90.0);
    assert_minutes(&m, axes(0.0, 6.0, 8.0, 0.0), to, 50.0, Some(100.0), 0.5);
}

#[test]
fn turn_length_feed_of_a_rotary_only_move_is_capped_at_degrees() {
    let m = with_rule(TURN_LENGTH);
    let turn = |z: f64| (axes(0.0, 0.0, z, 0.0), axes(0.0, 0.0, z, 360.0));
    let (from, to) = turn(10.0);
    assert_minutes(&m, from, to, 0.0, Some(360.0), (20.0 * PI + 30.0) / 360.0);
    // r = 60: P = 407, capped at 360, so F is plain degrees per minute.
    let (from, to) = turn(60.0);
    assert_minutes(&m, from, to, 0.0, Some(360.0), 1.0);
}

#[test]
fn turn_length_feed_counts_a_radius_below_1_as_1() {
    let m = with_rule(TURN_LENGTH);
    let to = axes(0.0, 0.0, 0.0, 360.0);
    assert_minutes(&m, ZERO, to, 0.0, Some(100.0), (2.0 * PI + 30.0) / 100.0);
}

#[test]
fn turn_length_feed_uses_the_numbers_from_the_machine_file() {
    let rule = FeedRule::TurnLength { extra: 0.0, min_radius: 5.0, rotary_only_max: 10.0 };
    // r = 5, P = 10 pi, capped at 10: 360 degrees count as 10 mm.
    let to = axes(0.0, 0.0, 0.0, 360.0);
    assert_minutes(&with_rule(rule), ZERO, to, 0.0, Some(10.0), 1.0);
    // Mixed moves are not capped.
    let to = axes(1.0, 0.0, 0.0, 360.0);
    assert_minutes(&with_rule(rule), ZERO, to, 1.0, Some(10.0), PI);
}

#[test]
fn turn_length_feed_without_rotation_is_length_over_feed_and_axis_limits_hold() {
    let m = with_rule(TURN_LENGTH);
    assert_minutes(&m, ZERO, axes(100.0, 0.0, 0.0, 0.0), 100.0, Some(200.0), 0.5);
    // A at 3600 degrees/min
    assert_minutes(&m, ZERO, axes(0.0, 0.0, 0.0, 360.0), 0.0, Some(1e6), 0.1);
}

// feed_distance: what F applies to

#[track_caller]
fn assert_distance(m: &Machine, from: Axes, to: Axes, path_mm: f64, expected: f64) {
    assert_near("distance", m.feed_distance(&from, &to, path_mm), expected);
}

#[test]
fn feed_distance_without_turning_a_is_the_xyz_path() {
    let to = axes(30.0, 0.0, 0.0, 0.0);
    for m in both_machines() {
        assert_distance(&m, ZERO, to, 30.0, 30.0);
    }
    // Degrees mean nothing to a machine without an A axis.
    assert_distance(&machine(None), ZERO, axes(30.0, 0.0, 0.0, 40.0), 30.0, 30.0);
}

#[test]
fn feed_distance_of_an_arc_is_its_path() {
    for m in both_machines() {
        assert_distance(&m, ZERO, ZERO, 20.0 * PI, 20.0 * PI);
    }
}

#[test]
fn feed_distance_of_a_turn_uses_the_radius_at_the_end() {
    let m = with_rule(TURN_LENGTH);
    // r = 10 at the end, 0 at the start: P = 20 pi + 30.
    let to = axes(10.0, 6.0, 8.0, 90.0);
    assert_distance(&m, ZERO, to, 10.0, (20.0 * PI + 30.0) / 4.0);
    // The path is longer than the turn.
    let to = axes(50.0, 6.0, 8.0, 90.0);
    assert_distance(&m, ZERO, to, 50.0, 50.0);
}

#[test]
fn feed_distance_of_a_turn_counts_from_the_angle_it_starts_at() {
    let m = with_rule(TURN_LENGTH);
    // 90 to 180 is a quarter of the turn length at r = 10, not three quarters.
    let (from, to) = (axes(0.0, 0.0, 10.0, 90.0), axes(0.0, 0.0, 10.0, 180.0));
    assert_distance(&m, from, to, 0.0, (20.0 * PI + 30.0) / 4.0);
}

#[test]
fn feed_distance_of_a_rotary_only_move_counts_at_most_the_degrees() {
    let m = with_rule(TURN_LENGTH);
    let turn = |z: f64| (axes(0.0, 0.0, z, 0.0), axes(0.0, 0.0, z, 180.0));
    let (from, to) = turn(10.0);
    assert_distance(&m, from, to, 0.0, (20.0 * PI + 30.0) / 2.0);
    // P = 120 pi + 30 is over the cap of 360.
    let (from, to) = turn(60.0);
    assert_distance(&m, from, to, 0.0, 180.0);
}

#[test]
fn feed_distance_by_path_or_all_axes_does_not_depend_on_the_radius() {
    let [path, all] = [FeedRule::Path, FeedRule::AllAxes].map(with_rule);
    for z in [0.0, 50.0] {
        let turn = axes(30.0, 0.0, z, 40.0);
        let from = axes(0.0, 0.0, z, 0.0);
        assert_distance(&path, from, turn, 30.0, 30.0);
        assert_distance(&all, from, turn, 30.0, 50.0);
        for m in [&path, &all] {
            // Only A: degrees. Nothing turns: the path.
            assert_distance(m, from, axes(0.0, 0.0, z, 40.0), 0.0, 40.0);
            assert_distance(m, from, axes(30.0, 0.0, z, 0.0), 30.0, 30.0);
        }
    }
}

#[test]
fn feed_rules_in_a_machine_file_are_a_name_or_numbers() {
    let numbers = r#"{"extra":30.0,"min_radius":1.0,"rotary_only_max":360.0}"#;
    for (text, rule) in
        [(r#""Path""#, FeedRule::Path), (r#""AllAxes""#, FeedRule::AllAxes), (numbers, TURN_LENGTH)]
    {
        assert_eq!(serde_json::from_str::<FeedRule>(text).unwrap(), rule);
        assert_eq!(serde_json::to_string(&rule).unwrap(), text);
    }
    let typo = numbers.replace("extra", "exta");
    let more = numbers.replace('}', r#","more":1.0}"#);
    for text in [r#""path""#, "3", "{}", &typo, &more] {
        assert!(serde_json::from_str::<FeedRule>(text).is_err(), "{text}");
    }
}

#[test]
fn feed_distance_ignores_the_axis_limits_and_nothing_has_none() {
    for m in both_machines() {
        assert_distance(&m, ZERO, axes(100.0, 0.0, 0.0, 0.0), 100.0, 100.0);
        assert_distance(&m, ZERO, ZERO, 0.0, 0.0);
    }
}

#[test]
fn an_inverse_time_move_takes_its_minutes_but_no_axis_goes_faster_than_its_limit() {
    let rules = [FeedRule::Path, FeedRule::AllAxes, FeedRule::TurnLength {
        extra: 30.0,
        min_radius: 1.0,
        rotary_only_max: 360.0,
    }];
    for feed_rule in rules {
        let m = machine(Some(RotaryAxis { feed_rule, ..table() }));
        let minutes = |to: Axes, path, minutes| m.duration(&ZERO, &to, path, Some(Feed::Minutes(minutes)));
        assert_near("whatever the F rule", minutes(axes(100.0, 0.0, 0.0, 7200.0), 100.0, 3.0), 3.0);
        assert_near("only A", minutes(axes(0.0, 0.0, 0.0, 90.0), 0.0, 0.5), 0.5);
        assert_near("X is slower", minutes(axes(100.0, 0.0, 0.0, 0.0), 100.0, 0.001), 0.1);
        assert_near("A is slower", minutes(axes(1.0, 0.0, 0.0, 7200.0), 1.0, 0.001), 2.0);
        assert_near("nowhere", minutes(ZERO, 0.0, 0.0), 0.0);
    }
}

// The community Makera firmware: surface speed and the speed of G0

/// Its machine: G0 at 2000, the table as that of the Z1.
fn community() -> Machine {
    let mut machine = with_rule(FeedRule::SurfaceSpeed);
    machine.max_rate = [1200.0, 1200.0, 600.0, 3600.0];
    machine.dialect.firmware = Firmware::MakeraCommunity { seek_rate: 2000.0 };
    machine
}

#[test]
fn surface_speed_counts_the_turn_alone_when_a_turns() {
    let m = community();
    let at = |y: f64, z: f64, a: f64| axes(0.0, y, z, a);
    let to = |x: f64, y: f64, z: f64, a: f64| axes(x, y, z, a);
    let p = 20.0 * PI;
    for (name, from, to, path, feed, minutes) in [
        // r = 10: 90 degrees are 15.7 mm of turn.
        ("A alone", at(0.0, 10.0, 0.0), to(0.0, 0.0, 10.0, 90.0), 0.0, 100.0, p / 4.0 / 100.0),
        // P = 2 pi 100 is more than 360: F is plain degrees per minute.
        ("A alone, far out", at(0.0, 100.0, 0.0), to(0.0, 0.0, 100.0, 90.0), 0.0, 100.0, 0.9),
        // Faster than F along XYZ: 40 mm in the time of 15.7.
        ("with XYZ, longer path", at(0.0, 10.0, 0.0), to(4.0, 0.0, 10.0, 90.0), 4.0, 100.0, p / 4.0 / 100.0),
        ("with XYZ, far out: no cap", at(0.0, 100.0, 0.0), to(1.0, 0.0, 100.0, 90.0), 1.0, 1000.0, 50.0 * PI / 1000.0),
        ("A still", at(0.0, 10.0, 5.0), to(4.0, 0.0, 10.0, 5.0), 4.0, 100.0, 0.04),
        // r at or below 0.1 counts as 1.
        ("on the axis", at(0.0, 0.0, 0.0), to(0.0, 0.0, 0.0, 180.0), 0.0, 20.0, PI / 20.0),
        ("just off it", at(0.0, 0.5, 0.0), to(0.0, 0.0, 0.5, 180.0), 0.0, 20.0, 0.5 * PI / 20.0),
    ] {
        let got = m.duration(&from, &to, path, Some(Feed::Speed(feed)));
        assert!((got - minutes).abs() < 1e-9, "{name}: {got} {minutes}");
    }
    // Under the A limit: 360 degrees at 3600 per minute.
    let got = m.duration(&ZERO, &axes(0.0, 0.0, 0.0, 360.0), 0.0, Some(Feed::Speed(1e5)));
    assert_near("A limit", got, 0.1);
}

/// The firmware cuts a line into pieces of 5 mm, each timed by the radius where
/// it ends.
#[test]
fn surface_speed_takes_the_radius_of_each_5_mm_of_a_line() {
    let m = community();
    // From r = 20 down to 10: the pieces end at 15 and 10, 45 degrees each.
    let got = m.duration(&axes(0.0, 0.0, 20.0, 0.0), &axes(0.0, 0.0, 10.0, 90.0), 10.0, Some(Feed::Speed(100.0)));
    assert_near("two pieces", got, (30.0 * PI + 20.0 * PI) / 8.0 / 100.0);
}

#[test]
fn a_g0_with_a_seek_rate_takes_path_over_speed() {
    let mut m = community();
    m.max_rate = [3000.0, 3000.0, 600.0, 3600.0];
    let z = axes(0.0, 0.0, 30.0, 0.0);
    for (name, to, path, feed, minutes) in [
        ("along the path", axes(30.0, 40.0, 30.0, 0.0), 50.0, None, 50.0 / 2000.0),
        ("with A, the path counts", axes(100.0, 0.0, 30.0, 90.0), 100.0, None, 0.05),
        ("A alone, degrees", axes(0.0, 0.0, 30.0, 720.0), 0.0, None, 720.0 / 2000.0),
        ("Z is slower than that", axes(0.0, 0.0, 0.0, 0.0), 30.0, None, 0.05),
        ("its own F", axes(30.0, 40.0, 30.0, 0.0), 50.0, Some(Feed::Rapid(100.0)), 0.5),
        ("own F over the limit", axes(60.0, 0.0, 30.0, 0.0), 60.0, Some(Feed::Rapid(5000.0)), 0.02),
    ] {
        let got = m.duration(&z, &to, path, feed);
        assert!((got - minutes).abs() < 1e-9, "{name}: {got} {minutes}");
    }
}

#[test]
fn surface_speed_has_a_name_in_a_machine_file() {
    let text = r#""SurfaceSpeed""#;
    assert_eq!(serde_json::from_str::<FeedRule>(text).unwrap(), FeedRule::SurfaceSpeed);
    assert_eq!(serde_json::to_string(&FeedRule::SurfaceSpeed).unwrap(), text);
}

#[test]
fn a_seek_rate_must_be_positive() {
    let mut m = community();
    assert!(m.validate().is_ok());
    for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        m.dialect.firmware = Firmware::MakeraCommunity { seek_rate: bad };
        assert!(m.validate().is_err(), "{bad}");
    }
}
