use camulator::geom::Vec3;
use camulator::stock::{Stock, StockShape, ZZero};

const EPS: f64 = 1e-9;
const BAD_SIZES: [f64; 5] = [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY];

fn stock(shape: StockShape) -> Stock {
    Stock { shape, z_zero: ZZero::Surface, xy_zero: [0.0, 0.0] }
}

fn boxed() -> Stock {
    stock(StockShape::Box { x: 100.0, y: 50.0, z: 20.0 })
}

fn cylinder() -> Stock {
    stock(StockShape::Cylinder { length: 80.0, diameter: 30.0 })
}

#[track_caller]
fn assert_vec(got: Vec3, expected: Vec3) {
    for i in 0..3 {
        assert!((got[i] - expected[i]).abs() < EPS, "got {got:?}, expected {expected:?}");
    }
}

#[test]
fn box_bounds_start_at_x_0_and_center_the_cross_section() {
    let bounds = boxed().bounds();
    assert_vec(bounds.min, [0.0, -25.0, -10.0]);
    assert_vec(bounds.max, [100.0, 25.0, 10.0]);
}

#[test]
fn cylinder_bounds_start_at_x_0_and_center_the_cross_section() {
    let bounds = cylinder().bounds();
    assert_vec(bounds.min, [0.0, -15.0, -15.0]);
    assert_vec(bounds.max, [80.0, 15.0, 15.0]);
}

#[test]
fn bounds_do_not_depend_on_program_zero() {
    let mut moved = boxed();
    moved.xy_zero = [40.0, -7.0];
    moved.z_zero = ZZero::Centerline;
    assert_eq!(moved.bounds(), boxed().bounds());
}

#[test]
fn box_contains_its_inside_and_faces() {
    for p in [[50.0, 0.0, 0.0], [0.0, 0.0, 0.0], [100.0, 25.0, 10.0], [0.0, -25.0, -10.0]] {
        assert!(boxed().contains(p), "{p:?}");
    }
}

#[test]
fn box_does_not_contain_points_past_any_face() {
    for p in [
        [-0.001, 0.0, 0.0],
        [100.001, 0.0, 0.0],
        [50.0, -25.001, 0.0],
        [50.0, 25.001, 0.0],
        [50.0, 0.0, -10.001],
        [50.0, 0.0, 10.001],
    ] {
        assert!(!boxed().contains(p), "{p:?}");
    }
}

#[test]
fn cylinder_contains_its_inside_and_surface() {
    // sqrt(10^2 + 10^2) = 14.1 < 15; 9^2 + 12^2 = 15^2
    for p in [[40.0, 10.0, 10.0], [0.0, 0.0, 0.0], [80.0, 0.0, 15.0], [40.0, -9.0, 12.0]] {
        assert!(cylinder().contains(p), "{p:?}");
    }
}

#[test]
fn cylinder_does_not_contain_points_outside() {
    // (40, 11, 11) is inside the bounds, but sqrt(242) = 15.6 > 15.
    for p in [
        [40.0, 11.0, 11.0],
        [40.0, 0.0, 15.001],
        [40.0, -15.001, 0.0],
        [-0.001, 0.0, 0.0],
        [80.001, 0.0, 0.0],
    ] {
        assert!(!cylinder().contains(p), "{p:?}");
    }
}

#[test]
fn surface_zero_is_on_top_of_a_box() {
    let mut s = boxed();
    s.xy_zero = [12.0, -3.0];
    assert_vec(s.program_zero(), [12.0, -3.0, 10.0]);
}

#[test]
fn centerline_zero_is_at_z_0_of_a_box() {
    let mut s = boxed();
    s.xy_zero = [12.0, -3.0];
    s.z_zero = ZZero::Centerline;
    assert_vec(s.program_zero(), [12.0, -3.0, 0.0]);
}

#[test]
fn surface_zero_is_on_top_of_a_cylinder() {
    let mut s = cylinder();
    s.xy_zero = [80.0, 0.0];
    assert_vec(s.program_zero(), [80.0, 0.0, 15.0]);
}

#[test]
fn centerline_zero_is_on_the_axis_of_a_cylinder() {
    let mut s = cylinder();
    s.xy_zero = [5.0, 2.0];
    s.z_zero = ZZero::Centerline;
    assert_vec(s.program_zero(), [5.0, 2.0, 0.0]);
}

#[test]
fn box_max_radius_reaches_the_corner() {
    // sqrt((6/2)^2 + (8/2)^2) = 5
    let s = stock(StockShape::Box { x: 100.0, y: 6.0, z: 8.0 });
    assert!((s.max_radius() - 5.0).abs() < EPS);
}

#[test]
fn cylinder_max_radius_is_its_radius() {
    assert!((cylinder().max_radius() - 15.0).abs() < EPS);
}

#[test]
fn validate_accepts_a_box_and_a_cylinder() {
    assert!(boxed().validate().is_ok());
    assert!(cylinder().validate().is_ok());
}

#[test]
fn validate_accepts_a_program_zero_off_the_stock() {
    let mut s = boxed();
    s.xy_zero = [-10.0, 200.0];
    assert!(s.validate().is_ok());
}

#[track_caller]
fn assert_invalid(s: Stock) {
    assert!(s.validate().is_err(), "accepted {s:?}");
}

#[test]
fn validate_rejects_a_bad_box_size_on_any_side() {
    for bad in BAD_SIZES {
        assert_invalid(stock(StockShape::Box { x: bad, y: 1.0, z: 1.0 }));
        assert_invalid(stock(StockShape::Box { x: 1.0, y: bad, z: 1.0 }));
        assert_invalid(stock(StockShape::Box { x: 1.0, y: 1.0, z: bad }));
    }
}

#[test]
fn validate_rejects_a_bad_cylinder_size() {
    for bad in BAD_SIZES {
        assert_invalid(stock(StockShape::Cylinder { length: bad, diameter: 1.0 }));
        assert_invalid(stock(StockShape::Cylinder { length: 1.0, diameter: bad }));
    }
}

#[test]
fn validate_rejects_a_program_zero_that_is_not_finite() {
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        for xy_zero in [[bad, 0.0], [0.0, bad]] {
            let mut s = boxed();
            s.xy_zero = xy_zero;
            assert_invalid(s);
        }
    }
}
