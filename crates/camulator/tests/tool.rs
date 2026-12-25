use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};

use camulator::tool::{CutterShape, Tool, ToolLibrary};

const EPS: f64 = 1e-9;
/// Values that are never a usable size.
const BAD_SIZES: [f64; 5] = [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY];

fn flat() -> CutterShape {
    CutterShape::Flat { diameter: 6.0 }
}

fn ball() -> CutterShape {
    CutterShape::Ball { diameter: 6.0 }
}

/// 90 degrees included, so the radius grows 1 mm per mm of height.
fn pointed_v() -> CutterShape {
    CutterShape::V { angle: 90.0, tip_diameter: 0.0, diameter: 6.0 }
}

/// Flat of radius 1 at the tip, 90 degrees included.
fn blunt_v() -> CutterShape {
    CutterShape::V { angle: 90.0, tip_diameter: 2.0, diameter: 6.0 }
}

/// Tip radius 1, half angle 30. The cone is tangent to the sphere at
/// height 1 - sin 30 = 0.5, radius cos 30 = sqrt(3)/2.
fn tapered() -> CutterShape {
    CutterShape::TaperedBall { angle: 60.0, tip_radius: 1.0, diameter: 6.0 }
}

#[track_caller]
fn assert_radius(shape: &CutterShape, height: f64, expected: f64) {
    let got = shape.radius_at(height).expect("a radius at this height");
    assert!((got - expected).abs() < EPS, "height {height}: got {got}, expected {expected}");
}

// radius_at

#[test]
fn every_shape_has_no_radius_below_the_tip() {
    for shape in [flat(), ball(), pointed_v(), blunt_v(), tapered()] {
        assert_eq!(shape.radius_at(-0.001), None, "{shape:?}");
    }
}

#[test]
fn flat_radius_is_constant_from_the_tip_up() {
    for height in [0.0, 0.5, 10.0, 1e9] {
        assert_radius(&flat(), height, 3.0);
    }
}

#[test]
fn ball_radius_follows_the_sphere() {
    assert_radius(&ball(), 0.0, 0.0);
    // sqrt(3^2 - (3 - 0.6)^2) = sqrt(9 - 5.76) = 1.8
    assert_radius(&ball(), 0.6, 1.8);
    // sqrt(9 - 1.5^2) = sqrt(6.75)
    assert_radius(&ball(), 1.5, 6.75_f64.sqrt());
    assert_radius(&ball(), 3.0, 3.0);
}

#[test]
fn ball_radius_stays_at_maximum_above_the_sphere_center() {
    // The sphere alone would close again at height 6.
    for height in [4.0, 6.0, 7.0, 1e9] {
        assert_radius(&ball(), height, 3.0);
    }
}

#[test]
fn pointed_v_radius_grows_with_the_half_angle() {
    // tan 45 = 1
    assert_radius(&pointed_v(), 0.0, 0.0);
    assert_radius(&pointed_v(), 1.0, 1.0);
    assert_radius(&pointed_v(), 3.0, 3.0);
}

#[test]
fn v_angle_is_the_full_included_angle() {
    let shape = CutterShape::V { angle: 60.0, tip_diameter: 0.0, diameter: 6.0 };
    // sqrt(3) * tan 30 = 1
    assert_radius(&shape, 3.0_f64.sqrt(), 1.0);
}

#[test]
fn blunt_v_radius_starts_at_the_tip_radius() {
    // 1 + height * tan 45
    assert_radius(&blunt_v(), 0.0, 1.0);
    assert_radius(&blunt_v(), 1.5, 2.5);
    assert_radius(&blunt_v(), 2.0, 3.0);
}

#[test]
fn v_radius_stops_growing_at_the_diameter() {
    assert_radius(&pointed_v(), 3.5, 3.0);
    assert_radius(&blunt_v(), 1e9, 3.0);
}

#[test]
fn tapered_ball_radius_follows_the_sphere_near_the_tip() {
    assert_radius(&tapered(), 0.0, 0.0);
    // sqrt(1 - (1 - 0.2)^2) = 0.6
    assert_radius(&tapered(), 0.2, 0.6);
}

#[test]
fn tapered_ball_radius_follows_the_cone_above_the_tangent_point() {
    // sqrt(3)/2 + (2 - 0.5) * tan 30 = sqrt(3). The sphere would give 0.
    assert_radius(&tapered(), 2.0, 3.0_f64.sqrt());
    // sqrt(3)/2 + 0.5 / sqrt(3). The sphere would give 1.
    assert_radius(&tapered(), 1.0, 3.0_f64.sqrt() / 2.0 + 0.5 / 3.0_f64.sqrt());
}

#[test]
fn tapered_ball_cone_is_tangent_to_the_tip_sphere() {
    let shape = tapered();
    let step = 1e-6;
    let at = |h: f64| shape.radius_at(h).unwrap();
    let middle = 3.0_f64.sqrt() / 2.0;
    assert_radius(&shape, 0.5, middle);
    // Both one-sided slopes equal tan 30.
    let slope = 1.0 / 3.0_f64.sqrt();
    let below = (at(0.5) - at(0.5 - step)) / step;
    let above = (at(0.5 + step) - at(0.5)) / step;
    assert!((below - slope).abs() < 1e-4, "slope below {below}");
    assert!((above - slope).abs() < 1e-4, "slope above {above}");
}

#[test]
fn tapered_ball_radius_stops_growing_at_the_diameter() {
    // 0.5 + (3 - sqrt(3)/2) * sqrt(3) = 3 sqrt(3) - 1
    let full = 3.0 * 3.0_f64.sqrt() - 1.0;
    assert_radius(&tapered(), full, 3.0);
    assert_radius(&tapered(), full + 1.0, 3.0);
    assert_radius(&tapered(), 1e9, 3.0);
}

// max_radius

#[test]
fn max_radius_is_half_the_diameter_for_every_shape() {
    for shape in [flat(), ball(), pointed_v(), blunt_v(), tapered()] {
        assert!((shape.max_radius() - 3.0).abs() < EPS, "{shape:?}");
    }
}

// contains, margin 0

#[test]
fn flat_contains_its_axis_tip_and_side() {
    assert!(flat().contains(0.0, 0.0, 0.0));
    assert!(flat().contains(3.0, 0.0, 0.0));
    assert!(flat().contains(2.999, 5.0, 0.0));
    assert!(!flat().contains(3.001, 5.0, 0.0));
}

#[test]
fn nothing_below_the_tip_is_contained_without_margin() {
    for shape in [flat(), ball(), pointed_v(), blunt_v(), tapered()] {
        assert!(!shape.contains(0.0, -0.001, 0.0), "{shape:?}");
    }
}

#[test]
fn contains_follows_the_radius_of_each_curved_shape() {
    // (shape, height, radius there), taken from the radius_at cases above.
    let cases = [
        (ball(), 0.6, 1.8),
        (pointed_v(), 1.0, 1.0),
        (blunt_v(), 1.5, 2.5),
        (tapered(), 0.2, 0.6),
        (tapered(), 2.0, 3.0_f64.sqrt()),
    ];
    for (shape, height, radius) in cases {
        assert!(shape.contains(radius - 1e-6, height, 0.0), "inside {shape:?} at {height}");
        assert!(!shape.contains(radius + 1e-6, height, 0.0), "outside {shape:?} at {height}");
    }
}

#[test]
fn every_shape_extends_upward_without_end() {
    for shape in [flat(), ball(), pointed_v(), blunt_v(), tapered()] {
        assert!(shape.contains(2.999, 1e9, 0.0), "{shape:?}");
        assert!(!shape.contains(3.001, 1e9, 0.0), "{shape:?}");
    }
}

// contains, with margin: true distance to the solid <= margin

#[test]
fn margin_reaches_below_the_tip_of_every_shape() {
    for shape in [flat(), ball(), pointed_v(), blunt_v(), tapered()] {
        assert!(shape.contains(0.0, -0.4, 0.5), "{shape:?}");
        assert!(!shape.contains(0.0, -0.6, 0.5), "{shape:?}");
    }
}

#[test]
fn margin_widens_the_side_of_every_shape() {
    for shape in [flat(), ball(), pointed_v(), blunt_v(), tapered()] {
        assert!(shape.contains(3.4, 100.0, 0.5), "{shape:?}");
        assert!(!shape.contains(3.6, 100.0, 0.5), "{shape:?}");
    }
}

#[test]
fn margin_rounds_the_bottom_corner_of_a_flat_cutter() {
    // Distance from the corner (3, 0): 0.3 sqrt 2 = 0.424, 0.4 sqrt 2 = 0.566.
    assert!(flat().contains(3.3, -0.3, 0.5));
    assert!(!flat().contains(3.4, -0.4, 0.5));
}

#[test]
fn margin_is_measured_from_the_ball_surface() {
    // Distance from the sphere center (0, 3) minus 3:
    // sqrt(0.81 + 10.89) - 3 = 0.42, sqrt(1.44 + 11.56) - 3 = 0.61
    assert!(ball().contains(0.9, -0.3, 0.5));
    assert!(!ball().contains(1.2, -0.4, 0.5));
}

#[test]
fn margin_is_measured_square_to_the_v_flank() {
    // Flank radial = height; distance = (radial - height) / sqrt 2.
    // 0.6 / sqrt 2 = 0.424, 0.8 / sqrt 2 = 0.566
    assert!(pointed_v().contains(1.6, 1.0, 0.5));
    assert!(!pointed_v().contains(1.8, 1.0, 0.5));
}

#[test]
fn margin_rounds_the_point_of_a_v_cutter() {
    // Nearest point is the apex: 0.424 and 0.566 away.
    assert!(pointed_v().contains(0.3, -0.3, 0.5));
    assert!(!pointed_v().contains(0.4, -0.4, 0.5));
}

#[test]
fn margin_rounds_the_bottom_corner_of_a_blunt_v() {
    // Distance from the corner (1, 0): 0.424 and 0.566.
    assert!(blunt_v().contains(1.3, -0.3, 0.5));
    assert!(!blunt_v().contains(1.4, -0.4, 0.5));
}

#[test]
fn margin_is_measured_square_to_the_tapered_flank() {
    // From the flank point (sqrt 3, 2), along the normal (cos 30, -sin 30).
    let point = |d: f64| (3.0_f64.sqrt() * (1.0 + d / 2.0), 2.0 - d / 2.0);
    let (radial, height) = point(0.45);
    assert!(tapered().contains(radial, height, 0.5));
    let (radial, height) = point(0.55);
    assert!(!tapered().contains(radial, height, 0.5));
}

#[test]
fn margin_is_measured_from_the_tapered_tip_sphere() {
    // 45 degrees down from the sphere center (0, 1), at 1 + d from it.
    let point = |d: f64| {
        let side = (1.0 + d) / 2.0_f64.sqrt();
        (side, 1.0 - side)
    };
    let (radial, height) = point(0.4);
    assert!(tapered().contains(radial, height, 0.5));
    let (radial, height) = point(0.6);
    assert!(!tapered().contains(radial, height, 0.5));
}

// validate

#[track_caller]
fn assert_invalid(shape: CutterShape) {
    assert!(shape.validate().is_err(), "accepted {shape:?}");
}

#[test]
fn validate_accepts_one_of_each_shape() {
    for shape in [flat(), ball(), pointed_v(), blunt_v(), tapered()] {
        assert!(shape.validate().is_ok(), "rejected {shape:?}");
    }
}

#[test]
fn validate_rejects_a_bad_flat_diameter() {
    for diameter in BAD_SIZES {
        assert_invalid(CutterShape::Flat { diameter });
    }
}

#[test]
fn validate_rejects_a_bad_ball_diameter() {
    for diameter in BAD_SIZES {
        assert_invalid(CutterShape::Ball { diameter });
    }
}

#[test]
fn validate_rejects_a_bad_v_diameter() {
    for diameter in BAD_SIZES {
        assert_invalid(CutterShape::V { angle: 90.0, tip_diameter: 0.0, diameter });
    }
}

#[test]
fn validate_rejects_a_bad_v_tip_diameter() {
    // Zero is a sharp point and is fine.
    for tip_diameter in [-1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_invalid(CutterShape::V { angle: 90.0, tip_diameter, diameter: 6.0 });
    }
}

#[test]
fn validate_rejects_a_v_tip_wider_than_the_cutter() {
    assert_invalid(CutterShape::V { angle: 90.0, tip_diameter: 6.5, diameter: 6.0 });
}

#[test]
fn validate_rejects_a_v_angle_outside_0_to_180() {
    for angle in [0.0, -30.0, 180.0, 200.0, f64::NAN, f64::INFINITY] {
        assert_invalid(CutterShape::V { angle, tip_diameter: 0.0, diameter: 6.0 });
    }
}

#[test]
fn validate_rejects_a_bad_tapered_diameter() {
    for diameter in BAD_SIZES {
        assert_invalid(CutterShape::TaperedBall { angle: 60.0, tip_radius: 1.0, diameter });
    }
}

#[test]
fn validate_rejects_a_bad_tapered_tip_radius() {
    for tip_radius in BAD_SIZES {
        assert_invalid(CutterShape::TaperedBall { angle: 60.0, tip_radius, diameter: 6.0 });
    }
}

#[test]
fn validate_rejects_a_tapered_tip_wider_than_the_cutter() {
    // Tip diameter 2 * 4 = 8 > 6
    assert_invalid(CutterShape::TaperedBall { angle: 60.0, tip_radius: 4.0, diameter: 6.0 });
}

#[test]
fn validate_rejects_a_tapered_angle_outside_0_to_180() {
    for angle in [0.0, -30.0, 180.0, 200.0, f64::NAN, f64::INFINITY] {
        assert_invalid(CutterShape::TaperedBall { angle, tip_radius: 1.0, diameter: 6.0 });
    }
}

// library

/// A directory of its own, removed when dropped.
struct TempDir(PathBuf);

impl TempDir {
    fn new() -> TempDir {
        static NEXT: AtomicUsize = AtomicUsize::new(0);
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let name = format!(
            "camulator-tool-{}-{}-{nanos}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::SeqCst)
        );
        let path = std::env::temp_dir().join(name);
        std::fs::create_dir(&path).unwrap();
        TempDir(path)
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn library() -> ToolLibrary {
    let tool = |id: &str, shape| Tool { id: id.to_string(), name: format!("{id} cutter"), shape };
    ToolLibrary {
        tools: vec![
            tool("flat", flat()),
            tool("ball", ball()),
            tool("v", blunt_v()),
            tool("tapered", tapered()),
        ],
    }
}

#[test]
fn library_loads_what_it_saved() {
    let dir = TempDir::new();
    let path = dir.0.join("tools");
    library().save(&path).unwrap();
    assert_eq!(ToolLibrary::load(&path).unwrap(), library());
}

#[test]
fn empty_library_survives_a_round_trip() {
    let dir = TempDir::new();
    let path = dir.0.join("tools");
    ToolLibrary::default().save(&path).unwrap();
    assert_eq!(ToolLibrary::load(&path).unwrap(), ToolLibrary::default());
}

#[test]
fn saving_replaces_the_previous_file() {
    let dir = TempDir::new();
    let path = dir.0.join("tools");
    library().save(&path).unwrap();
    ToolLibrary::default().save(&path).unwrap();
    assert_eq!(ToolLibrary::load(&path).unwrap(), ToolLibrary::default());
}

#[test]
fn loading_a_missing_file_is_an_error() {
    let dir = TempDir::new();
    assert!(ToolLibrary::load(&dir.0.join("absent")).is_err());
}

#[test]
fn loading_a_corrupt_file_is_an_error() {
    let dir = TempDir::new();
    let path = dir.0.join("tools");
    for bytes in [&b""[..], b"{ not a library", b"\xff\xfe\x00garbage"] {
        std::fs::write(&path, bytes).unwrap();
        assert!(ToolLibrary::load(&path).is_err(), "accepted {bytes:?}");
    }
}

#[test]
fn saving_into_a_missing_directory_is_an_error() {
    let dir = TempDir::new();
    assert!(library().save(&dir.0.join("absent").join("tools")).is_err());
}

#[test]
fn get_finds_a_tool_by_id() {
    let library = library();
    assert_eq!(library.get("v").map(|t| &t.shape), Some(&blunt_v()));
}

#[test]
fn get_of_an_unknown_id_is_none() {
    assert!(library().get("v cutter").is_none());
    assert!(ToolLibrary::default().get("v").is_none());
}

#[test]
fn loading_duplicate_ids_or_an_invalid_shape_is_an_error() {
    let dir = TempDir::new();
    let path = dir.0.join("tools");
    let good = library();
    let bad_shape = Tool { shape: CutterShape::Flat { diameter: -1.0 }, ..good.tools[0].clone() };
    for tools in [vec![good.tools[0].clone(), good.tools[0].clone()], vec![bad_shape]] {
        // Written directly, so the test does not depend on what save accepts.
        let text = serde_json::to_string(&ToolLibrary { tools }).unwrap();
        std::fs::write(&path, &text).unwrap();
        assert!(ToolLibrary::load(&path).is_err(), "accepted {text}");
    }
}

#[test]
fn a_tip_as_wide_as_the_cutter_is_valid() {
    let v = CutterShape::V { angle: 90.0, tip_diameter: 6.0, diameter: 6.0 };
    let tapered = CutterShape::TaperedBall { angle: 60.0, tip_radius: 3.0, diameter: 6.0 };
    for shape in [v, tapered] {
        assert!(shape.validate().is_ok(), "rejected {shape:?}");
        assert_radius(&shape, 10.0, 3.0);
    }
}
