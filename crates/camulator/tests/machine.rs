use std::f64::consts::PI;

use camulator::geom::{Axes, Vec3};
use camulator::machine::{load_profiles, Carries, Dialect, FeedRule, Machine, RotaryAxis};
use camulator::stock::{Stock, StockShape, ZZero};

const EPS: f64 = 1e-9;
const X: Vec3 = [1.0, 0.0, 0.0];
const Y: Vec3 = [0.0, 1.0, 0.0];
const UP: Vec3 = [0.0, 0.0, 1.0];

fn axis(index: usize, direction: Vec3, carries: Carries) -> RotaryAxis {
    RotaryAxis { index, direction, center: [0.0; 3], reversed: false, carries }
}

/// A table axis about X through the origin.
fn table_a() -> RotaryAxis {
    axis(3, X, Carries::Table)
}

fn machine(rotary: Vec<RotaryAxis>) -> Machine {
    Machine {
        name: "test".to_string(),
        notes: String::new(),
        rotary,
        // XYZ in mm/min, ABC in degrees/min.
        max_rate: [1000.0, 1000.0, 500.0, 3600.0, 1800.0, 1800.0],
        feed_rule: FeedRule::XyzOnly,
        rapid_is_straight: true,
        decimals: 3,
        dialect: Dialect::default(),
    }
}

/// Program zero is the stock frame origin.
fn round_stock() -> Stock {
    Stock {
        shape: StockShape::Cylinder { length: 100.0, diameter: 40.0 },
        z_zero: ZZero::Centerline,
        xy_zero: [0.0, 0.0],
    }
}

fn axes(x: f64, y: f64, z: f64, a: f64, b: f64) -> Axes {
    [x, y, z, a, b, 0.0]
}

#[track_caller]
fn assert_pose(m: &Machine, stock: &Stock, at: Axes, tip: Vec3, direction: Vec3) {
    let pose = m.pose(stock, &at);
    for i in 0..3 {
        assert!((pose.tip[i] - tip[i]).abs() < EPS, "tip {:?}, expected {tip:?}", pose.tip);
        assert!(
            (pose.axis[i] - direction[i]).abs() < EPS,
            "axis {:?}, expected {direction:?}",
            pose.axis
        );
    }
}

// pose. Rotation about +X by 90 takes (y, z) to (-z, y).

#[test]
fn pose_without_rotary_axes_adds_the_program_zero() {
    let stock = Stock { z_zero: ZZero::Surface, xy_zero: [5.0, 3.0], ..round_stock() };
    // zero = (5, 3, 20); A is not an axis of this machine.
    let at = axes(10.0, 1.0, -2.0, 90.0, 0.0);
    assert_pose(&machine(vec![]), &stock, at, [15.0, 4.0, 18.0], UP);
}

#[test]
fn table_a_at_0_leaves_the_point_in_place() {
    let m = machine(vec![table_a()]);
    assert_pose(&m, &round_stock(), axes(10.0, 5.0, 20.0, 0.0, 0.0), [10.0, 5.0, 20.0], UP);
}

#[test]
fn table_a_at_90_turns_the_tool_right_handed_about_x() {
    let m = machine(vec![table_a()]);
    let at = axes(10.0, 5.0, 20.0, 90.0, 0.0);
    assert_pose(&m, &round_stock(), at, [10.0, -20.0, 5.0], [0.0, -1.0, 0.0]);
}

#[test]
fn table_a_at_minus_90_turns_the_other_way() {
    let m = machine(vec![table_a()]);
    let at = axes(10.0, 5.0, 20.0, -90.0, 0.0);
    assert_pose(&m, &round_stock(), at, [10.0, 20.0, -5.0], [0.0, 1.0, 0.0]);
}

#[test]
fn table_a_at_360_is_the_same_as_0() {
    let m = machine(vec![table_a()]);
    assert_pose(&m, &round_stock(), axes(10.0, 5.0, 20.0, 360.0, 0.0), [10.0, 5.0, 20.0], UP);
}

#[test]
fn reversed_table_a_at_90_acts_as_minus_90() {
    let m = machine(vec![RotaryAxis { reversed: true, ..table_a() }]);
    let at = axes(10.0, 5.0, 20.0, 90.0, 0.0);
    assert_pose(&m, &round_stock(), at, [10.0, 20.0, -5.0], [0.0, 1.0, 0.0]);
}

#[test]
fn reversed_table_a_at_minus_90_acts_as_90() {
    let m = machine(vec![RotaryAxis { reversed: true, ..table_a() }]);
    let at = axes(10.0, 5.0, 20.0, -90.0, 0.0);
    assert_pose(&m, &round_stock(), at, [10.0, -20.0, 5.0], [0.0, -1.0, 0.0]);
}

#[test]
fn an_axis_pointing_along_minus_x_turns_the_other_way() {
    let m = machine(vec![axis(3, [-1.0, 0.0, 0.0], Carries::Table)]);
    let at = axes(10.0, 5.0, 20.0, 90.0, 0.0);
    assert_pose(&m, &round_stock(), at, [10.0, 20.0, -5.0], [0.0, 1.0, 0.0]);
}

#[test]
fn table_rotation_applies_after_the_program_zero_is_added() {
    let stock = Stock { z_zero: ZZero::Surface, xy_zero: [5.0, 3.0], ..round_stock() };
    // zero = (5, 3, 20), point = (15, 3, 20), turned = (15, -20, 3)
    let m = machine(vec![table_a()]);
    let at = axes(10.0, 0.0, 0.0, 90.0, 0.0);
    assert_pose(&m, &stock, at, [15.0, -20.0, 3.0], [0.0, -1.0, 0.0]);
}

#[test]
fn off_center_table_axis_turns_about_its_center() {
    let m = machine(vec![RotaryAxis { center: [0.0, 2.0, 3.0], ..table_a() }]);
    // Relative to the center (0, 10), turned (-10, 0), plus center (-8, 3).
    let at = axes(10.0, 2.0, 13.0, 90.0, 0.0);
    assert_pose(&m, &round_stock(), at, [10.0, -8.0, 3.0], [0.0, -1.0, 0.0]);
}

#[test]
fn head_axis_turns_the_direction_but_not_the_tip() {
    let head = RotaryAxis { center: [0.0, 0.0, 50.0], ..axis(4, Y, Carries::Head) };
    // About +Y by 90, +Z goes to +X.
    let at = axes(10.0, 5.0, 20.0, 0.0, 90.0);
    assert_pose(&machine(vec![head]), &round_stock(), at, [10.0, 5.0, 20.0], X);
}

#[test]
fn two_table_axes_apply_the_outer_one_first() {
    // Listed from the stock outward: A, then B.
    let m = machine(vec![table_a(), axis(4, Y, Carries::Table)]);
    // B90 takes (0, 0, 10) to (10, 0, 0), which A leaves alone. The other
    // order would give (0, -10, 0).
    let at = axes(0.0, 0.0, 10.0, 90.0, 90.0);
    assert_pose(&m, &round_stock(), at, [10.0, 0.0, 0.0], X);
}

#[test]
fn table_and_head_axes_combine() {
    let m = machine(vec![table_a(), axis(4, Y, Carries::Head)]);
    // Head B90: direction +X, tip unmoved. Table A90: (0, 0, 10) to (0, -10, 0).
    let at = axes(0.0, 0.0, 10.0, 90.0, 90.0);
    assert_pose(&m, &round_stock(), at, [0.0, -10.0, 0.0], X);
}

// duration, in minutes

#[track_caller]
fn assert_minutes(m: &Machine, from: Axes, to: Axes, path_mm: f64, feed: Option<f64>, expected: f64) {
    let got = m.duration(&from, &to, path_mm, feed);
    assert!((got - expected).abs() < EPS, "got {got}, expected {expected}");
}

fn with_rule(rule: FeedRule) -> Machine {
    Machine { feed_rule: rule, ..machine(vec![table_a(), axis(4, Y, Carries::Table)]) }
}

const RULES: [FeedRule; 2] = [FeedRule::XyzOnly, FeedRule::DegreesAsMm];
const HOME: Axes = [0.0; 6];

#[test]
fn feed_time_of_a_linear_move_is_length_over_feed() {
    for rule in RULES {
        let to = axes(100.0, 0.0, 0.0, 0.0, 0.0);
        assert_minutes(&with_rule(rule), HOME, to, 100.0, Some(200.0), 0.5);
    }
}

#[test]
fn xyz_only_feed_ignores_degrees() {
    // 30 / 100
    let to = axes(30.0, 0.0, 0.0, 40.0, 0.0);
    assert_minutes(&with_rule(FeedRule::XyzOnly), HOME, to, 30.0, Some(100.0), 0.3);
}

#[test]
fn degrees_as_mm_counts_degrees_in_the_distance() {
    // sqrt(30^2 + 40^2) / 100
    let to = axes(30.0, 0.0, 0.0, 40.0, 0.0);
    assert_minutes(&with_rule(FeedRule::DegreesAsMm), HOME, to, 30.0, Some(100.0), 0.5);
}

#[test]
fn rotary_only_feed_is_degrees_per_minute() {
    for rule in RULES {
        let to = axes(0.0, 0.0, 0.0, 360.0, 0.0);
        assert_minutes(&with_rule(rule), HOME, to, 0.0, Some(360.0), 1.0);
    }
}

#[test]
fn rotary_only_feed_of_two_axes_uses_the_combined_angle() {
    for rule in RULES {
        // sqrt(30^2 + 40^2) / 100
        let to = axes(0.0, 0.0, 0.0, 30.0, 40.0);
        assert_minutes(&with_rule(rule), HOME, to, 0.0, Some(100.0), 0.5);
    }
}

#[test]
fn arc_time_uses_the_path_length_not_the_chord() {
    for rule in RULES {
        // Half circle of radius 5 between ends 10 apart.
        let to = axes(10.0, 0.0, 0.0, 0.0, 0.0);
        assert_minutes(&with_rule(rule), HOME, to, 5.0 * PI, Some(100.0), 5.0 * PI / 100.0);
    }
}

#[test]
fn full_circle_takes_time_although_its_ends_coincide() {
    for rule in RULES {
        assert_minutes(&with_rule(rule), HOME, HOME, 20.0 * PI, Some(100.0), PI / 5.0);
    }
}

#[test]
fn full_circle_with_rotation_is_not_a_rotary_only_move() {
    let to = axes(0.0, 0.0, 0.0, 40.0, 0.0);
    assert_minutes(&with_rule(FeedRule::XyzOnly), HOME, to, 30.0, Some(100.0), 0.3);
    assert_minutes(&with_rule(FeedRule::DegreesAsMm), HOME, to, 30.0, Some(100.0), 0.5);
}

#[test]
fn feed_time_is_limited_by_a_linear_axis() {
    // 100 mm at 1000 mm/min, not at F5000
    let to = axes(100.0, 0.0, 0.0, 0.0, 0.0);
    assert_minutes(&with_rule(FeedRule::XyzOnly), HOME, to, 100.0, Some(5000.0), 0.1);
}

#[test]
fn feed_time_is_limited_by_the_slowest_axis_of_the_move() {
    // X needs 100/1000 = 0.1, Z needs 100/500 = 0.2
    let to = axes(100.0, 0.0, -100.0, 0.0, 0.0);
    let path = 100.0 * 2.0_f64.sqrt();
    assert_minutes(&with_rule(FeedRule::XyzOnly), HOME, to, path, Some(1e6), 0.2);
}

#[test]
fn axis_limits_apply_to_each_axis_not_to_the_path() {
    // X and Y each need 0.1 at their own limit.
    let to = axes(100.0, 100.0, 0.0, 0.0, 0.0);
    let path = 100.0 * 2.0_f64.sqrt();
    assert_minutes(&with_rule(FeedRule::XyzOnly), HOME, to, path, Some(1e6), 0.1);
}

#[test]
fn feed_time_is_limited_by_a_rotary_axis() {
    // F alone gives 1/360 min; A needs 360/3600 = 0.1.
    let to = axes(1.0, 0.0, 0.0, 360.0, 0.0);
    assert_minutes(&with_rule(FeedRule::XyzOnly), HOME, to, 1.0, Some(360.0), 0.1);
}

#[test]
fn rotary_only_feed_time_is_limited_by_the_axis() {
    let to = axes(0.0, 0.0, 0.0, -360.0, 0.0);
    assert_minutes(&with_rule(FeedRule::DegreesAsMm), HOME, to, 0.0, Some(7200.0), 0.1);
}

#[test]
fn g0_time_is_that_of_the_slowest_axis() {
    // X 200/1000 = 0.2, A 360/3600 = 0.1
    let to = axes(200.0, 0.0, 0.0, 360.0, 0.0);
    for rule in RULES {
        assert_minutes(&with_rule(rule), HOME, to, 200.0, None, 0.2);
    }
}

#[test]
fn g0_time_uses_each_axis_own_limit() {
    // B 360/1800 = 0.2, X 100/1000 = 0.1
    let to = axes(100.0, 0.0, 0.0, 0.0, 360.0);
    assert_minutes(&with_rule(FeedRule::XyzOnly), HOME, to, 100.0, None, 0.2);
}

#[test]
fn g0_time_does_not_depend_on_direction() {
    let from = axes(100.0, 0.0, 0.0, 0.0, 0.0);
    assert_minutes(&with_rule(FeedRule::XyzOnly), from, HOME, 100.0, None, 0.1);
}

#[test]
fn rotary_travel_is_not_wrapped_at_360() {
    // 350 to -10 is 360 degrees: 360 / 3600
    let from = axes(0.0, 0.0, 0.0, 350.0, 0.0);
    let to = axes(0.0, 0.0, 0.0, -10.0, 0.0);
    assert_minutes(&with_rule(FeedRule::XyzOnly), from, to, 0.0, None, 0.1);
}

#[test]
fn a_move_that_goes_nowhere_takes_no_time() {
    for feed in [None, Some(100.0)] {
        for rule in RULES {
            assert_minutes(&with_rule(rule), HOME, HOME, 0.0, feed, 0.0);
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

#[track_caller]
fn assert_clearance(center: Vec3, z_zero: ZZero, rotates: bool, expected: f64) {
    let m = machine(vec![RotaryAxis { center, ..table_a() }]);
    let got = m.clearance_z(&square_stock(z_zero), 5.0, rotates);
    assert!((got - expected).abs() < EPS, "got {got}, expected {expected}");
}

#[test]
fn clearance_without_rotation_is_above_the_stock_top() {
    // 20 + 5, minus program zero at z = 20 or 0
    assert_clearance([0.0; 3], ZZero::Surface, false, 5.0);
    assert_clearance([0.0; 3], ZZero::Centerline, false, 25.0);
}

#[test]
fn clearance_without_rotation_ignores_the_rotary_center() {
    assert_clearance([0.0, 4.0, 3.0], ZZero::Centerline, false, 25.0);
}

#[test]
fn clearance_on_a_machine_without_rotary_axes_is_above_the_stock_top() {
    let got = machine(vec![]).clearance_z(&square_stock(ZZero::Centerline), 5.0, false);
    assert!((got - 25.0).abs() < EPS, "got {got}");
}

#[test]
fn clearance_with_rotation_uses_the_largest_radius() {
    // 25 + 5, minus program zero
    assert_clearance([0.0; 3], ZZero::Centerline, true, 30.0);
    assert_clearance([0.0; 3], ZZero::Surface, true, 10.0);
}

#[test]
fn clearance_is_measured_from_a_rotary_center_above_the_centerline() {
    // z = 3 + (25 + 3) + 5
    assert_clearance([0.0, 0.0, 3.0], ZZero::Centerline, true, 36.0);
}

#[test]
fn clearance_is_measured_from_a_rotary_center_below_the_centerline() {
    // z = -5 + (25 + 5) + 5
    assert_clearance([0.0, 0.0, -5.0], ZZero::Centerline, true, 30.0);
}

#[test]
fn clearance_counts_the_sideways_offset_of_the_rotary_center() {
    // distance sqrt(4^2 + 3^2) = 5; z = 3 + (25 + 5) + 5
    assert_clearance([0.0, 4.0, 3.0], ZZero::Centerline, true, 38.0);
}

#[test]
fn clearance_ignores_where_the_center_is_along_the_axis() {
    assert_clearance([50.0, 0.0, 0.0], ZZero::Centerline, true, 30.0);
}

// tool_tilts

#[test]
fn tool_does_not_tilt_without_head_axes() {
    assert!(!machine(vec![]).tool_tilts());
    assert!(!machine(vec![table_a()]).tool_tilts());
    assert!(!machine(vec![table_a(), axis(4, Y, Carries::Table)]).tool_tilts());
}

#[test]
fn tool_tilts_with_any_head_axis() {
    assert!(machine(vec![axis(4, Y, Carries::Head)]).tool_tilts());
    assert!(machine(vec![table_a(), axis(4, Y, Carries::Head)]).tool_tilts());
}

// validate

#[track_caller]
fn assert_invalid(m: Machine) {
    assert!(m.validate().is_err(), "accepted {m:?}");
}

#[test]
fn validate_accepts_three_four_and_five_axis_machines() {
    assert!(machine(vec![]).validate().is_ok());
    assert!(machine(vec![table_a()]).validate().is_ok());
    assert!(machine(vec![table_a(), axis(4, Y, Carries::Head)]).validate().is_ok());
}

#[test]
fn validate_rejects_a_duplicate_rotary_index() {
    assert_invalid(machine(vec![table_a(), axis(3, Y, Carries::Table)]));
}

#[test]
fn validate_rejects_a_rotary_index_outside_3_to_5() {
    for index in [0, 2, 6, usize::MAX] {
        assert_invalid(machine(vec![axis(index, X, Carries::Table)]));
    }
}

#[test]
fn validate_rejects_a_zero_direction() {
    assert_invalid(machine(vec![axis(3, [0.0; 3], Carries::Table)]));
}

#[test]
fn validate_rejects_a_direction_that_is_not_finite() {
    for bad in [f64::NAN, f64::INFINITY] {
        assert_invalid(machine(vec![axis(3, [bad, 0.0, 0.0], Carries::Table)]));
    }
}

#[test]
fn validate_rejects_a_center_that_is_not_finite() {
    for bad in [f64::NAN, f64::INFINITY] {
        assert_invalid(machine(vec![RotaryAxis { center: [0.0, bad, 0.0], ..table_a() }]));
    }
}

#[test]
fn validate_rejects_an_unusable_speed_limit_on_an_axis_the_machine_has() {
    for index in [0, 1, 2, 3] {
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let mut m = machine(vec![table_a()]);
            m.max_rate[index] = bad;
            assert_invalid(m);
        }
    }
}

// settled details

#[test]
fn a_rotary_direction_is_normalized() {
    let m = machine(vec![axis(3, [2.0, 0.0, 0.0], Carries::Table)]);
    assert!(m.validate().is_ok());
    let at = axes(10.0, 5.0, 20.0, 90.0, 0.0);
    assert_pose(&m, &round_stock(), at, [10.0, -20.0, 5.0], [0.0, -1.0, 0.0]);
}

#[test]
fn clearance_uses_the_highest_of_several_table_axes() {
    let higher = RotaryAxis { center: [0.0, 0.0, 3.0], ..axis(4, X, Carries::Table) };
    for rotary in [vec![table_a(), higher.clone()], vec![higher, table_a()]] {
        // 3 + (25 + 3) + 5, against 0 + 25 + 5
        let got = machine(rotary).clearance_z(&square_stock(ZZero::Centerline), 5.0, true);
        assert!((got - 36.0).abs() < EPS, "got {got}");
    }
}

// machine files

fn shipped() -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../machines")
}

/// An empty directory of its own for one test.
fn temp_dir(test: &str) -> std::path::PathBuf {
    let dir = std::env::temp_dir().join(format!("camulator-machine-{}-{test}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir(&dir).unwrap();
    dir
}

#[test]
fn every_shipped_machine_file_loads_and_says_where_its_numbers_come_from() {
    let profiles = load_profiles(&shipped()).unwrap();
    assert!(!profiles.is_empty());
    for p in &profiles {
        assert!(p.validate().is_ok(), "{p:?}");
        assert!(!p.notes.is_empty(), "{}", p.name);
    }
}

#[test]
fn a_machine_file_survives_a_round_trip() {
    let dir = temp_dir("round-trip");
    let mut m = machine(vec![table_a(), axis(4, Y, Carries::Head)]);
    m.feed_rule = TURN_LENGTH;
    m.dialect = Dialect { drop_turns: Some("G92.4 A0 S0".to_string()), max_line_length: Some(63) };
    m.save(&dir.join("m.json")).unwrap();
    assert_eq!(Machine::load(&dir.join("m.json")).unwrap(), m);
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn profiles_are_sorted_by_name_and_other_files_are_ignored() {
    let dir = temp_dir("sorted");
    for (file, name) in [("1.json", "b"), ("2.json", "a")] {
        Machine { name: name.to_string(), ..machine(vec![]) }.save(&dir.join(file)).unwrap();
    }
    std::fs::write(dir.join("readme.txt"), "not a machine").unwrap();
    let names: Vec<String> = load_profiles(&dir).unwrap().into_iter().map(|m| m.name).collect();
    assert_eq!(names, ["a", "b"]);
    std::fs::remove_dir_all(dir).unwrap();
}

#[test]
fn a_bad_machine_file_is_an_error_that_names_the_file() {
    let dir = temp_dir("bad");
    let good = serde_json::to_value(machine(vec![])).unwrap();
    let mut misspelled = good.clone();
    misspelled["rapid_is_strait"] = true.into();
    let mut invalid = good.clone();
    invalid["max_rate"][0] = 0.0.into();
    for text in ["{".to_string(), misspelled.to_string(), invalid.to_string()] {
        std::fs::write(dir.join("broken.json"), &text).unwrap();
        let error = load_profiles(&dir).unwrap_err();
        assert!(error.message.contains("broken.json"), "{error}");
        assert!(Machine::load(&dir.join("broken.json")).is_err(), "{text}");
    }
    std::fs::remove_dir_all(&dir).unwrap();
    assert!(load_profiles(&dir).is_err(), "missing directory");
}

#[test]
fn validate_rejects_a_bad_feed_rule_or_dialect() {
    for bad in [-1.0, f64::NAN, f64::INFINITY] {
        for rule in [
            FeedRule::TurnLength { extra: bad, min_radius: 1.0, rotary_only_max: 360.0 },
            FeedRule::TurnLength { extra: 30.0, min_radius: bad, rotary_only_max: 360.0 },
            FeedRule::TurnLength { extra: 30.0, min_radius: 1.0, rotary_only_max: bad },
        ] {
            assert_invalid(Machine { feed_rule: rule, ..machine(vec![table_a()]) });
        }
    }
    let zero_length = FeedRule::TurnLength { extra: 0.0, min_radius: 0.0, rotary_only_max: 360.0 };
    assert_invalid(Machine { feed_rule: zero_length, ..machine(vec![table_a()]) });
    let zero_max = FeedRule::TurnLength { extra: 30.0, min_radius: 1.0, rotary_only_max: 0.0 };
    assert_invalid(Machine { feed_rule: zero_max, ..machine(vec![table_a()]) });
    let mut m = machine(vec![table_a()]);
    m.dialect.max_line_length = Some(0);
    assert_invalid(m);
}

// TurnLength feed rule: P = 2 pi r + 30, r from the end point's Y and Z

const TURN_LENGTH: FeedRule =
    FeedRule::TurnLength { extra: 30.0, min_radius: 1.0, rotary_only_max: 360.0 };

#[test]
fn turn_length_feed_of_a_mixed_move_uses_the_longer_of_path_and_rotation() {
    let m = with_rule(TURN_LENGTH);
    // r = 10, P = 92.83: 90 degrees count as 23.2 mm, more than the 10 mm path.
    let to = axes(10.0, 6.0, 8.0, 90.0, 0.0);
    let p = 20.0 * PI + 30.0;
    assert_minutes(&m, axes(0.0, 6.0, 8.0, 0.0, 0.0), to, 10.0, Some(100.0), 90.0 * p / 360.0 / 100.0);
    // 50 mm of path is more than 23.2.
    let to = axes(50.0, 6.0, 8.0, 90.0, 0.0);
    assert_minutes(&m, axes(0.0, 6.0, 8.0, 0.0, 0.0), to, 50.0, Some(100.0), 0.5);
}

#[test]
fn turn_length_feed_of_a_rotary_only_move_is_capped_at_degrees() {
    let m = with_rule(TURN_LENGTH);
    let turn = |z: f64| (axes(0.0, 0.0, z, 0.0, 0.0), axes(0.0, 0.0, z, 360.0, 0.0));
    let (from, to) = turn(10.0);
    assert_minutes(&m, from, to, 0.0, Some(360.0), (20.0 * PI + 30.0) / 360.0);
    // r = 60: P = 407, capped at 360, so F is plain degrees per minute.
    let (from, to) = turn(60.0);
    assert_minutes(&m, from, to, 0.0, Some(360.0), 1.0);
}

#[test]
fn turn_length_feed_counts_a_radius_below_1_as_1() {
    let m = with_rule(TURN_LENGTH);
    let to = axes(0.0, 0.0, 0.0, 360.0, 0.0);
    assert_minutes(&m, HOME, to, 0.0, Some(100.0), (2.0 * PI + 30.0) / 100.0);
}

#[test]
fn turn_length_feed_uses_the_numbers_from_the_machine_file() {
    let rule = FeedRule::TurnLength { extra: 0.0, min_radius: 5.0, rotary_only_max: 10.0 };
    // r = 5, P = 10 pi, capped at 10: 360 degrees count as 10 mm.
    let to = axes(0.0, 0.0, 0.0, 360.0, 0.0);
    assert_minutes(&with_rule(rule), HOME, to, 0.0, Some(10.0), 1.0);
    // Mixed moves are not capped.
    let to = axes(1.0, 0.0, 0.0, 360.0, 0.0);
    assert_minutes(&with_rule(rule), HOME, to, 1.0, Some(10.0), PI);
}

#[test]
fn turn_length_feed_without_rotation_is_length_over_feed_and_axis_limits_hold() {
    let m = with_rule(TURN_LENGTH);
    assert_minutes(&m, HOME, axes(100.0, 0.0, 0.0, 0.0, 0.0), 100.0, Some(200.0), 0.5);
    // A at 3600 degrees/min
    assert_minutes(&m, HOME, axes(0.0, 0.0, 0.0, 360.0, 0.0), 0.0, Some(1e6), 0.1);
}

// feed_distance: what F applies to

#[track_caller]
fn assert_distance(m: &Machine, from: Axes, to: Axes, path_mm: f64, expected: f64) {
    let got = m.feed_distance(&from, &to, path_mm);
    assert!((got - expected).abs() < EPS, "got {got}, expected {expected}");
}

#[test]
fn feed_distance_follows_the_feed_rule() {
    let to = axes(30.0, 0.0, 0.0, 40.0, 0.0);
    assert_distance(&with_rule(FeedRule::XyzOnly), HOME, to, 30.0, 30.0);
    // sqrt(30^2 + 40^2)
    assert_distance(&with_rule(FeedRule::DegreesAsMm), HOME, to, 30.0, 50.0);
}

#[test]
fn feed_distance_of_a_rotary_only_move_is_the_combined_angle() {
    for rule in RULES {
        let to = axes(0.0, 0.0, 0.0, -30.0, 40.0);
        assert_distance(&with_rule(rule), HOME, to, 0.0, 50.0);
    }
}

#[test]
fn feed_distance_of_an_arc_is_its_path() {
    for rule in RULES {
        assert_distance(&with_rule(rule), HOME, HOME, 20.0 * PI, 20.0 * PI);
    }
}

#[test]
fn feed_distance_under_turn_length_uses_the_radius_at_the_end() {
    let m = with_rule(TURN_LENGTH);
    // r = 10 at the end, 0 at the start: P = 20 pi + 30.
    let to = axes(10.0, 6.0, 8.0, 90.0, 0.0);
    assert_distance(&m, HOME, to, 10.0, (20.0 * PI + 30.0) / 4.0);
    // The path is longer than the turn.
    let to = axes(50.0, 6.0, 8.0, 90.0, 0.0);
    assert_distance(&m, HOME, to, 50.0, 50.0);
}

#[test]
fn feed_distance_of_a_rotary_only_turn_length_move_counts_at_most_the_degrees() {
    let m = with_rule(TURN_LENGTH);
    let turn = |z: f64| (axes(0.0, 0.0, z, 0.0, 0.0), axes(0.0, 0.0, z, 180.0, 0.0));
    let (from, to) = turn(10.0);
    assert_distance(&m, from, to, 0.0, (20.0 * PI + 30.0) / 2.0);
    // P = 120 pi + 30 is over the cap of 360.
    let (from, to) = turn(60.0);
    assert_distance(&m, from, to, 0.0, 180.0);
}

#[test]
fn feed_distance_ignores_the_axis_limits_and_nothing_has_none() {
    for rule in RULES {
        assert_distance(&with_rule(rule), HOME, axes(100.0, 0.0, 0.0, 0.0, 0.0), 100.0, 100.0);
        assert_distance(&with_rule(rule), HOME, HOME, 0.0, 0.0);
    }
    assert_distance(&with_rule(TURN_LENGTH), HOME, HOME, 0.0, 0.0);
}
