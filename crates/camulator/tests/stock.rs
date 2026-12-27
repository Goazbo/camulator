mod common;

use camulator::stock::{Stock, StockShape, ZZero};

use common::{surface_stock, BAD_SIZES, EPS};

fn boxed() -> Stock {
    surface_stock(StockShape::Box { x: 100.0, y: 50.0, z: 20.0 })
}

fn cylinder() -> Stock {
    surface_stock(StockShape::Cylinder { length: 80.0, diameter: 30.0 })
}

#[test]
fn bounds_start_at_x_0_and_center_the_cross_section() {
    for (name, stock, min, max) in [
        ("box", boxed(), [0.0, -25.0, -10.0], [100.0, 25.0, 10.0]),
        ("cylinder", cylinder(), [0.0, -15.0, -15.0], [80.0, 15.0, 15.0]),
    ] {
        let bounds = stock.bounds();
        assert!((0..3).all(|i| (bounds.min[i] - min[i]).abs() < EPS), "{name}: {bounds:?}");
        assert!((0..3).all(|i| (bounds.max[i] - max[i]).abs() < EPS), "{name}: {bounds:?}");
    }
}

#[test]
fn bounds_do_not_depend_on_program_zero() {
    let mut moved = boxed();
    moved.xy_zero = [40.0, -7.0];
    moved.z_zero = ZZero::Centerline;
    assert_eq!(moved.bounds(), boxed().bounds());
}

#[test]
fn box_contains_its_inside() {
    for p in [[50.0, 0.0, 0.0], [0.001, 0.0, 0.0], [99.999, 24.999, 9.999]] {
        assert!(boxed().contains(p), "{p:?}");
    }
}

#[test]
fn box_does_not_contain_points_on_or_past_any_face() {
    for p in [
        [0.0, 0.0, 0.0],
        [100.0, 25.0, 10.0],
        [50.0, 0.0, 10.0],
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
fn cylinder_contains_its_inside() {
    // sqrt(10^2 + 10^2) = 14.1 < 15
    for p in [[40.0, 10.0, 10.0], [0.001, 0.0, 0.0], [79.999, 0.0, 14.999]] {
        assert!(cylinder().contains(p), "{p:?}");
    }
}

#[test]
fn cylinder_does_not_contain_points_on_its_surface_or_outside() {
    // (40, 11, 11) is inside the bounds, but sqrt(242) = 15.6 > 15.
    // 9^2 + 12^2 = 15^2
    for p in [
        [40.0, -9.0, 12.0],
        [80.0, 0.0, 0.0],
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
fn program_zero_is_at_xy_zero_on_the_top_or_the_centerline() {
    for (name, stock, z_zero, xy_zero, z) in [
        ("surface is on top of a box", boxed(), ZZero::Surface, [12.0, -3.0], 10.0),
        ("centerline is at z 0 of a box", boxed(), ZZero::Centerline, [12.0, -3.0], 0.0),
        ("surface is on top of a cylinder", cylinder(), ZZero::Surface, [80.0, 0.0], 15.0),
        ("centerline is on a cylinder's axis", cylinder(), ZZero::Centerline, [5.0, 2.0], 0.0),
    ] {
        let got = Stock { z_zero, xy_zero, ..stock }.program_zero();
        let expected = [xy_zero[0], xy_zero[1], z];
        assert!((0..3).all(|i| (got[i] - expected[i]).abs() < EPS), "{name}: got {got:?}");
    }
}

#[test]
fn box_max_radius_reaches_the_corner() {
    // sqrt((6/2)^2 + (8/2)^2) = 5
    let s = surface_stock(StockShape::Box { x: 100.0, y: 6.0, z: 8.0 });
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
fn validate_rejects_a_bad_size_on_any_side() {
    for bad in BAD_SIZES {
        for shape in [
            StockShape::Box { x: bad, y: 1.0, z: 1.0 },
            StockShape::Box { x: 1.0, y: bad, z: 1.0 },
            StockShape::Box { x: 1.0, y: 1.0, z: bad },
            StockShape::Cylinder { length: bad, diameter: 1.0 },
            StockShape::Cylinder { length: 1.0, diameter: bad },
        ] {
            assert_invalid(surface_stock(shape));
        }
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
