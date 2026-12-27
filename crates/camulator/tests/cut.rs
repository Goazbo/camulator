mod common;

use std::f64::consts::PI;

use camulator::cut::{cut, touches};
use camulator::gcode::parse;
use camulator::geom::{Pose, SegmentId, Vec3};
use camulator::machine::RotaryAxis;
use camulator::segment::{split, Path, Segment};
use camulator::sim::{run, Progress, ToolMap};
use camulator::stock::{Stock, StockShape};
use camulator::tool::CutterShape;
use camulator::voxel::{blank, create, VoxelGrid, MATERIAL, NEVER};

use common::{
    block, center, centerline_grid, centerline_stock, distance, every_voxel, machine, straight,
    table, values, UP,
};

struct Silent;

impl Progress for Silent {
    fn report(&self, _done: usize, _total: usize) {}
    fn cancelled(&self) -> bool {
        false
    }
}

// A voxel is cut when its center is inside the cutter somewhere along the path.
// Exact sweeping, curve fitting and fine sampling can disagree for centers
// within a hair of the boundary, so the oracle leaves those undecided:
//   must be cut      inside a cutter shrunk by HAIR at some sample
//   must not be cut  not within HAIR of the cutter at any sample
// HAIR covers the fit error (0.005 mm) plus half the sample spacing (0.005 mm).
const HAIR: f64 = 0.01;
/// Largest distance the tip may travel between two samples.
const SPACING: f64 = 0.01;
/// Samples the oracle can rule out together.
const CHUNK: usize = 16;

fn flat(diameter: f64) -> CutterShape {
    CutterShape::Flat { diameter }
}

/// One of each shape, 3 mm across.
fn cutters() -> [CutterShape; 4] {
    [
        flat(3.0),
        CutterShape::Ball { diameter: 3.0 },
        CutterShape::V { angle: 90.0, tip_diameter: 0.5, diameter: 3.0 },
        CutterShape::TaperedBall { angle: 30.0, tip_radius: 0.5, diameter: 3.0 },
    ]
}

fn rod(length: f64, diameter: f64, voxel: f64) -> VoxelGrid {
    centerline_grid(StockShape::Cylinder { length, diameter }, voxel)
}

fn upright(tip: Vec3) -> Pose {
    Pose { tip, axis: UP }
}

/// A segment on any path.
fn segment(id: SegmentId, path: Path, length: f64) -> Segment {
    Segment { path, length, ..straight(id, [0.0; 3], [0.0; 3]) }
}

/// A motion given by its exact pose at t in 0..1, cut into `count` curved
/// segments. `length` is the travel of the whole motion.
fn curved(pose: impl Fn(f64) -> Pose, count: u32, length: f64) -> Vec<Segment> {
    (0..count)
        .map(|i| {
            let at = |k: u32| pose(f64::from(4 * i + k) / f64::from(4 * count));
            let path = Path::Curved([at(0), at(1), at(2), at(3), at(4)]);
            segment(i + 1, path, length / f64::from(count))
        })
        .collect()
}

/// The pose of a program position on a table A axis about X.
fn on_table(x: f64, y: f64, z: f64, a: f64) -> Pose {
    // With centerline zero at the origin, any stock gives the same pose.
    let any = centerline_stock(StockShape::Cylinder { length: 1.0, diameter: 1.0 });
    machine().pose(&any, &[x, y, z, a])
}

fn voxels(grid: &VoxelGrid) -> impl Iterator<Item = ([usize; 3], Vec3)> + '_ {
    every_voxel(grid).into_iter().map(move |v| (v, center(grid, v)))
}

/// The value of the voxel that holds a point.
fn value_at(grid: &VoxelGrid, p: Vec3) -> u32 {
    let (origin, size) = (grid.origin(), grid.size());
    let [x, y, z] = [0, 1, 2].map(|i| ((p[i] - origin[i]) / size).round() as usize);
    grid.get(x, y, z)
}

fn is_cut(value: u32) -> bool {
    value != MATERIAL && value != NEVER
}

fn removed_volume(grid: &VoxelGrid) -> f64 {
    let count = values(grid).into_iter().filter(|&v| is_cut(v)).count();
    count as f64 * grid.size().powi(3)
}

/// (radial, height) of a point, seen from a pose.
fn relative(pose: &Pose, p: Vec3) -> (f64, f64) {
    let d = [0, 1, 2].map(|i| p[i] - pose.tip[i]);
    let height: f64 = (0..3).map(|i| d[i] * pose.axis[i]).sum();
    let squared: f64 = d.iter().map(|c| c * c).sum();
    ((squared - height * height).max(0.0).sqrt(), height)
}

/// Compare every voxel of a freshly cut grid with brute force over `samples`.
#[track_caller]
fn assert_matches_oracle(grid: &VoxelGrid, samples: &[Pose], cutter: &CutterShape) {
    let (mut required, mut undecided, mut missed, mut extra) = (0, 0, Vec::new(), Vec::new());
    for ([x, y, z], center) in voxels(grid) {
        let value = grid.get(x, y, z);
        if value == NEVER {
            continue;
        }
        let (mut inside, mut near) = (false, false);
        'samples: for chunk in samples.chunks(CHUNK) {
            // Skip a run of samples none of which can come within HAIR: the
            // cutter moves less than the slack from the middle one.
            let (radial, height) = relative(&chunk[chunk.len() / 2], center);
            if !cutter.contains(radial, height, HAIR + CHUNK as f64 * SPACING) {
                continue;
            }
            for pose in chunk {
                let (radial, height) = relative(pose, center);
                if !near && cutter.contains(radial, height, HAIR) {
                    near = true;
                }
                if near && cutter.contains(radial + HAIR, height - HAIR, 0.0) {
                    inside = true;
                    break 'samples;
                }
            }
        }
        required += usize::from(inside);
        undecided += usize::from(near && !inside);
        if inside && !is_cut(value) {
            missed.push(center);
        }
        if !near && is_cut(value) {
            extra.push(center);
        }
    }
    assert!(required > 0, "the oracle cuts nothing");
    assert!(undecided * 10 < required, "{undecided} undecided against {required}");
    assert!(missed.is_empty(), "{cutter:?}: {} missed, first {:?}", missed.len(), missed[0]);
    assert!(extra.is_empty(), "{cutter:?}: {} extra, first {:?}", extra.len(), extra[0]);
}

fn samples(pose: impl Fn(f64) -> Pose, length: f64) -> Vec<Pose> {
    let count = (length / SPACING).ceil() as u32;
    (0..=count).map(|i| pose(f64::from(i) / f64::from(count))).collect()
}

fn between(from: Vec3, to: Vec3) -> impl Fn(f64) -> Pose {
    move |t| upright([0, 1, 2].map(|i| from[i] + (to[i] - from[i]) * t))
}

// calculated volumes

/// Depth of cut, volume of the cutter up to that depth, and area of its side
/// view up to that depth.
fn calculated(cutter: &CutterShape) -> (f64, f64, f64) {
    match *cutter {
        CutterShape::Flat { diameter } => {
            let (r, d) = (diameter / 2.0, 1.5);
            (d, PI * r * r * d, 2.0 * r * d)
        }
        // A spherical cap and a circular segment, d below the center.
        CutterShape::Ball { diameter } => {
            let (r, d) = (diameter / 2.0, 1.0);
            let volume = PI * (r * d * d - d * d * d / 3.0);
            let area = r * r * ((r - d) / r).acos() - (r - d) * (2.0 * r * d - d * d).sqrt();
            (d, volume, area)
        }
        // Radius r + h: the cone has not reached full width at d = 1.
        CutterShape::V { tip_diameter, .. } => {
            let (r, d) = (tip_diameter / 2.0, 1.0);
            let volume = PI * (r * r * d + r * d * d + d * d * d / 3.0);
            (d, volume, 2.0 * r * d + d * d)
        }
        // A cap up to the tangent height t, then a frustum from a to b.
        CutterShape::TaperedBall { angle, tip_radius: r, .. } => {
            let half = (angle / 2.0).to_radians();
            let d = 1.5;
            let t = r * (1.0 - half.sin());
            let a = r * half.cos();
            let b = a + (d - t) * half.tan();
            let volume = PI * (r * t * t - t * t * t / 3.0)
                + PI / 3.0 * (d - t) * (a * a + a * b + b * b);
            let segment = r * r * ((r - t) / r).acos() - (r - t) * (2.0 * r * t - t * t).sqrt();
            (d, volume, segment + (d - t) * (a + b))
        }
    }
}

// Tolerance: a surface wrong by one whole voxel changes these volumes by 10%
// or more with 0.1 mm voxels, and twice that with 0.2 mm. Counting centers
// inside a correct surface averages out to well under a third of that.
#[track_caller]
fn assert_volume(grid: &VoxelGrid, expected: f64, cutter: &CutterShape) {
    let got = removed_volume(grid);
    let tolerance = if grid.size() < 0.15 { 0.03 } else { 0.06 };
    assert!((got - expected).abs() < tolerance * expected, "{cutter:?}: {got}, expected {expected}");
}

fn check_plunge_volume(cutter: &CutterShape, voxel: f64) {
    let (depth, volume, _) = calculated(cutter);
    let grid = block(voxel);
    cut(&grid, &straight(1, [4.0, 0.0, 4.0], [4.0, 0.0, 2.0 - depth]), cutter);
    assert_volume(&grid, volume, cutter);
}

#[test]
fn a_plunge_removes_the_calculated_volume_on_a_coarse_grid() {
    check_plunge_volume(&flat(3.0), 0.2);
}

#[test]
#[ignore = "long"]
fn a_plunge_removes_the_calculated_volume() {
    for cutter in cutters() {
        check_plunge_volume(&cutter, 0.1);
    }
}

fn check_slot_volume(cutter: &CutterShape, voxel: f64) {
    let (depth, volume, area) = calculated(cutter);
    let z = 2.0 - depth;
    let grid = block(voxel);
    cut(&grid, &straight(1, [2.5, 0.0, z], [5.5, 0.0, z]), cutter);
    assert_volume(&grid, volume + 3.0 * area, cutter);
}

#[test]
fn a_straight_slot_removes_the_calculated_volume_on_a_coarse_grid() {
    check_slot_volume(&cutters()[1], 0.2);
}

#[test]
#[ignore = "long"]
fn a_straight_slot_removes_the_calculated_volume() {
    for cutter in cutters() {
        check_slot_volume(&cutter, 0.1);
    }
}

/// Height above the tip of the cutter's lower surface at a radius.
fn floor_at(cutter: &CutterShape, radial: f64) -> f64 {
    let sphere = |r: f64| r - (r * r - radial * radial).max(0.0).sqrt();
    match *cutter {
        CutterShape::Flat { .. } => 0.0,
        CutterShape::Ball { diameter } => sphere(diameter / 2.0),
        CutterShape::V { angle, tip_diameter, .. } => {
            (radial - tip_diameter / 2.0).max(0.0) / (angle / 2.0).to_radians().tan()
        }
        CutterShape::TaperedBall { angle, tip_radius: r, .. } => {
            let half = (angle / 2.0).to_radians();
            if radial <= r * half.cos() {
                sphere(r)
            } else {
                r * (1.0 - half.sin()) + (radial - r * half.cos()) / half.tan()
            }
        }
    }
}

/// Volume under the top of the block swept by a ramp along X from x = 2.5 to
/// 5.5, integrated column by column.
fn ramp_volume(cutter: &CutterShape, z0: f64, z1: f64, step: f64) -> f64 {
    let radius = cutter.max_radius();
    let mut volume = 0.0;
    for i in 0..(8.0 / step).round() as u32 {
        for j in 0..(6.0 / step).round() as u32 {
            let x = (f64::from(i) + 0.5) * step;
            let y = -3.0 + (f64::from(j) + 0.5) * step;
            if y.abs() >= radius {
                continue;
            }
            // The part of the move during which the column is under the cutter.
            let reach = (radius * radius - y * y).sqrt();
            let mut low = ((x - reach - 2.5) / 3.0).max(0.0);
            let mut high = ((x + reach - 2.5) / 3.0).min(1.0);
            if low > high {
                continue;
            }
            // The floor is convex in t, so a ternary search finds its minimum.
            let floor = |t: f64| {
                let radial = (x - 2.5 - 3.0 * t).hypot(y);
                z0 + (z1 - z0) * t + floor_at(cutter, radial)
            };
            for _ in 0..40 {
                let third = (high - low) / 3.0;
                if floor(low + third) < floor(high - third) {
                    high -= third;
                } else {
                    low += third;
                }
            }
            volume += (2.0 - floor(low)).max(0.0) * step * step;
        }
    }
    volume
}

/// `step` is the column width of the integration.
fn check_ramp_volume(cutter: &CutterShape, voxel: f64, step: f64) {
    let (depth, _, _) = calculated(cutter);
    let (z0, z1) = (2.0 - depth / 2.0, 2.0 - depth);
    let expected = ramp_volume(cutter, z0, z1, step);
    if let CutterShape::Flat { diameter } = *cutter {
        // pi r^2 d1 + 2 r L (d0 + d1) / 2
        let r = diameter / 2.0;
        let formula = PI * r * r * depth + 2.0 * r * 3.0 * 0.75 * depth;
        assert!((expected - formula).abs() < 0.005 * formula, "{expected} {formula}");
    }
    let grid = block(voxel);
    cut(&grid, &straight(1, [2.5, 0.0, z0], [5.5, 0.0, z1]), cutter);
    assert_volume(&grid, expected, cutter);
}

#[test]
fn a_sloped_move_removes_the_calculated_volume_on_a_coarse_grid() {
    check_ramp_volume(&cutters()[2], 0.2, 0.05);
}

#[test]
#[ignore = "long"]
fn a_sloped_move_removes_the_calculated_volume() {
    for cutter in cutters() {
        check_ramp_volume(&cutter, 0.1, 0.02);
    }
}

// voxel by voxel against brute force

#[track_caller]
fn check_line(from: Vec3, to: Vec3, cutters: &[CutterShape], voxel: f64) {
    for cutter in cutters {
        let grid = block(voxel);
        let segment = straight(1, from, to);
        cut(&grid, &segment, cutter);
        let poses = samples(between(from, to), segment.length);
        assert_matches_oracle(&grid, &poses, cutter);
    }
}

#[test]
fn a_plunge_matches_brute_force_on_a_coarse_grid() {
    check_line([4.03, 0.02, 3.0], [4.03, 0.02, 0.47], &cutters()[1..=1], 0.4);
}

#[test]
#[ignore = "long"]
fn a_plunge_matches_brute_force() {
    check_line([4.03, 0.02, 3.0], [4.03, 0.02, 0.47], &cutters(), 0.2);
}

#[test]
fn a_straight_slot_matches_brute_force_on_a_coarse_grid() {
    check_line([2.03, -0.87, 0.67], [5.51, 1.13, 0.67], &cutters()[0..=0], 0.4);
}

#[test]
#[ignore = "long"]
fn a_straight_slot_matches_brute_force() {
    check_line([2.03, -0.87, 0.67], [5.51, 1.13, 0.67], &cutters(), 0.2);
}

#[test]
fn a_sloped_move_matches_brute_force_on_a_coarse_grid() {
    // Ball and V: the lowest point of each along a slope is found differently.
    check_line([2.03, -0.87, 1.71], [5.51, 1.13, -0.33], &cutters()[1..=2], 0.4);
}

#[test]
#[ignore = "long"]
fn a_sloped_move_matches_brute_force() {
    check_line([2.03, -0.87, 1.71], [5.51, 1.13, -0.33], &cutters(), 0.2);
}

#[test]
fn a_steep_move_matches_brute_force_on_a_coarse_grid() {
    check_line([3.53, 0.02, 2.51], [4.47, 0.31, -0.93], &cutters()[3..=3], 0.4);
}

#[test]
#[ignore = "long"]
fn a_steep_move_matches_brute_force() {
    check_line([3.53, 0.02, 2.51], [4.47, 0.31, -0.93], &cutters(), 0.2);
}

fn check_helix(cutters: &[CutterShape], voxel: f64) {
    for cutter in cutters {
        // Half a turn of radius 1.5 about (4, 0), going down 1 mm.
        let pose = |t: f64| {
            let angle = PI * t;
            upright([4.0 + 1.5 * angle.cos(), 1.5 * angle.sin(), 1.5 - t])
        };
        let length = (1.5 * PI).hypot(1.0);
        let grid = block(voxel);
        for segment in curved(pose, 5, length) {
            cut(&grid, &segment, cutter);
        }
        assert_matches_oracle(&grid, &samples(pose, length), cutter);
    }
}

#[test]
fn a_helix_matches_brute_force_on_a_coarse_grid() {
    check_helix(&cutters()[1..=1], 0.4);
}

#[test]
#[ignore = "long"]
fn a_helix_matches_brute_force() {
    check_helix(&cutters(), 0.2);
}

fn check_turning_move(cutters: &[CutterShape], voxel: f64) {
    for cutter in cutters {
        // 90 degrees while moving along X and in. A point at radius 4 travels
        // 6.3 mm.
        let pose = |t: f64| on_table(2.5 + 3.0 * t, 0.3, 3.0 - t, 90.0 * t);
        let length = 7.0;
        let grid = rod(8.0, 8.0, voxel);
        for segment in curved(pose, 7, length) {
            cut(&grid, &segment, cutter);
        }
        assert_matches_oracle(&grid, &samples(pose, length), cutter);
    }
}

#[test]
fn a_move_that_turns_a_matches_brute_force_on_a_coarse_grid() {
    check_turning_move(&cutters()[2..=2], 0.4);
}

#[test]
#[ignore = "long"]
fn a_move_that_turns_a_matches_brute_force() {
    check_turning_move(&cutters(), 0.2);
}

/// Moves that turn A fast, so that the tool tilts within a segment and what it
/// sweeps in a column of voxels is not one run.
fn tilting_moves() -> (Stock, Vec<Segment>) {
    let mut machine = machine();
    machine.rotary = Some(RotaryAxis { center: [-1.62, 0.86], ..table() });
    let shape = StockShape::Box { x: 10.14, y: 8.9, z: 11.39 };
    let stock = Stock { xy_zero: [5.07, 0.0], ..centerline_stock(shape) };
    let text = "F1421\nG1 Z-6.1 A189\nY-7.7\nY10.2 A-365\n";
    let program = parse(text, [-1.0, -1.0, 21.0, 0.0], &machine.dialect).unwrap();
    let segments = split(&program, &machine, &stock, 0.32, &|| false).unwrap();
    (stock, segments)
}

#[test]
fn a_tilting_tool_cuts_the_same_in_any_order_and_nothing_it_does_not_reach() {
    let cutter = CutterShape::Ball { diameter: 2.58 };
    let (stock, segments) = tilting_moves();
    let forward = create(&stock, 0.29).unwrap();
    let backward = create(&stock, 0.29).unwrap();
    for segment in &segments {
        cut(&forward, segment, &cutter);
    }
    for segment in segments.iter().rev() {
        cut(&backward, segment, &cutter);
    }
    assert!(values(&forward) == values(&backward), "another grid in reverse order");
    let tools = ToolMap::from([(0, cutter.clone())]);
    for workers in [2, 8] {
        let grid = create(&stock, 0.29).unwrap();
        run(&grid, &segments, &tools, workers, &Silent).unwrap();
        assert!(values(&forward) == values(&grid), "another grid with {workers} workers");
    }
    let poses: Vec<Pose> = segments
        .iter()
        .filter(|segment| segment.path != Path::Unknown)
        .flat_map(|segment| samples(|t| segment.path.at(t), segment.length))
        .collect();
    let reached = |p: Vec3| {
        poses.iter().any(|pose| {
            let (radial, height) = relative(pose, p);
            cutter.contains(radial, height, HAIR)
        })
    };
    for ([x, y, z], p) in voxels(&forward) {
        assert!(!is_cut(forward.get(x, y, z)) || reached(p), "cut but not reached: {p:?}");
    }
}

// centers exactly on the surface

/// The grid after one move, with every number of it off by `off`.
fn cut_off_by(cutter: &CutterShape, [from, to]: [Vec3; 2], axis: Vec3, off: f64) -> Vec<u32> {
    let grid = centerline_grid(StockShape::Box { x: 4.0, y: 4.0, z: 4.0 }, 0.1);
    let pose = |p: Vec3| Pose { tip: p.map(|v| v + off), axis };
    let path = Path::Straight { start: pose(from), end: pose(to) };
    cut(&grid, &segment(1, path, distance(from, to)), cutter);
    values(&grid)
}

/// Walls, floors and ends of round numbers go right through voxel centers. A
/// line that is split, and written with 6 decimals, is off by less than a
/// millionth, and that must not decide what is cut.
#[test]
fn round_numbers_do_not_decide_which_voxel_centers_are_on_the_surface() {
    let shapes = [
        flat(1.0),
        CutterShape::Ball { diameter: 1.0 },
        CutterShape::V { angle: 90.0, tip_diameter: 0.2, diameter: 1.0 },
        CutterShape::TaperedBall { angle: 60.0, tip_radius: 0.2, diameter: 1.0 },
    ];
    let moves = [
        ("plunge", [[0.05, 0.05, 2.0], [0.05, 0.05, -0.45]]),
        ("slot", [[-1.05, 0.05, -0.45], [0.95, 0.05, -0.45]]),
        ("ramp", [[-1.05, 0.05, 0.55], [0.95, 0.05, -0.45]]),
    ];
    // Upright, and tilted by 90 degrees of A.
    for axis in [UP, [0.0, -1.0, 0.0]] {
        for cutter in &shapes {
            for (name, ends) in &moves {
                // Also where a fifth decimal, or half of one, puts them beside
                // the centers.
                for (beside, by) in
                    [(0.0, 9e-7), (5e-6, 5e-7), (-5e-6, 5e-7), (1e-5, 5e-7), (-1e-5, 5e-7)]
                {
                    let exact = cut_off_by(cutter, *ends, axis, beside);
                    for off in [beside - by, beside + by] {
                        let other = cut_off_by(cutter, *ends, axis, off);
                        let differing = exact.iter().zip(&other).filter(|(a, b)| a != b).count();
                        assert_eq!(differing, 0, "{cutter:?} {name} along {axis:?} off by {off}");
                    }
                }
            }
        }
    }
}

/// Only rounding is forgiven: a center a fiftieth of a micrometer outside
/// stays.
#[test]
fn a_voxel_center_just_outside_the_cutter_stays() {
    // Walls at y = -0.45 + 0.00002 and 0.55 - 0.00002, floor just above -0.45.
    let grid = centerline_grid(StockShape::Box { x: 4.0, y: 4.0, z: 4.0 }, 0.1);
    let path = Path::Straight {
        start: upright([-1.0, 0.05, -0.45 + 0.00002]),
        end: upright([1.0, 0.05, -0.45 + 0.00002]),
    };
    cut(&grid, &segment(1, path, 2.0), &flat(1.0 - 0.00004));
    assert!(!is_cut(value_at(&grid, [0.05, 0.55, 0.05])), "beside the wall");
    assert!(!is_cut(value_at(&grid, [0.05, 0.05, -0.45])), "below the floor");
    assert!(is_cut(value_at(&grid, [0.05, 0.45, -0.35])), "inside");
}

// rotation

/// `count` segments for the whole turn.
fn check_full_turn(voxel: f64, count: u32) {
    let pose = |t: f64| on_table(4.0, 0.0, 2.5, 360.0 * t);
    let grid = rod(8.0, 8.0, voxel);
    // Flat 4 mm wide, so x 2..6 is turned.
    for segment in curved(pose, count, 8.0 * PI) {
        cut(&grid, &segment, &flat(4.0));
    }
    for ([x, y, z], p) in voxels(&grid) {
        let value = grid.get(x, y, z);
        let radius = p[1].hypot(p[2]);
        if value == NEVER || (radius - 2.5).abs() < HAIR {
            continue;
        }
        let turned_off = (p[0] - 4.0).abs() < 2.0 && radius > 2.5;
        assert_eq!(is_cut(value), turned_off, "at {p:?}");
    }
}

#[test]
fn a_full_turn_of_a_leaves_a_cylinder_of_the_tool_radius_on_a_coarse_grid() {
    check_full_turn(0.4, 12);
}

#[test]
#[ignore = "long"]
fn a_full_turn_of_a_leaves_a_cylinder_of_the_tool_radius() {
    check_full_turn(0.2, 36);
}

#[test]
fn turning_a_to_90_cuts_toward_minus_y() {
    let pose = |t: f64| on_table(4.0, 0.0, 2.5, 90.0 * t);
    let grid = rod(8.0, 8.0, 0.2);
    for segment in curved(pose, 7, 2.0 * PI) {
        cut(&grid, &segment, &flat(4.0));
    }
    // Radius 3.5: at 45 degrees on either side of the start, and opposite.
    assert!(is_cut(value_at(&grid, [4.1, -2.5, 2.5])), "swept side");
    assert!(is_cut(value_at(&grid, [4.1, -3.5, 0.1])), "end of the sweep");
    assert_eq!(value_at(&grid, [4.1, 2.5, 2.5]), MATERIAL, "wrong side");
    assert_eq!(value_at(&grid, [4.1, 0.1, -3.5]), MATERIAL, "opposite");
}

#[test]
fn a_cut_beside_the_axis_lands_on_the_right_side() {
    // A90 takes program (x, 1.5, 3) to (x, -3, 1.5), pointing along -Y.
    let (start, end) = (on_table(2.0, 1.5, 3.0, 90.0), on_table(6.0, 1.5, 3.0, 90.0));
    let grid = rod(8.0, 10.0, 0.2);
    cut(&grid, &segment(1, Path::Straight { start, end }, 4.0), &flat(1.0));
    assert!(is_cut(value_at(&grid, [4.1, -3.9, 1.5])));
    assert_eq!(value_at(&grid, [4.1, -3.9, -1.5]), MATERIAL);
    assert_eq!(value_at(&grid, [4.1, 3.9, 1.5]), MATERIAL);
    assert_eq!(value_at(&grid, [4.1, -2.5, 1.5]), MATERIAL, "behind the tip");
}

// extension, bounds, ids

#[test]
fn material_above_the_tip_is_removed_up_to_the_top() {
    let grid = block(0.2);
    cut(&grid, &straight(1, [3.9, 0.1, -1.5], [4.1, 0.1, -1.5]), &flat(1.0));
    for z in [-1.3, -0.1, 1.1, 1.9] {
        assert!(is_cut(value_at(&grid, [4.1, 0.1, z])), "z {z}");
    }
    assert_eq!(value_at(&grid, [4.1, 0.1, -1.7]), MATERIAL);
}

#[test]
fn a_flat_cutter_going_down_reaches_lowest_right_under_its_path() {
    // Voxel centers are on y = 0.25, so this column passes exactly under the axis.
    let grid = block(0.5);
    cut(&grid, &straight(1, [2.0, 0.25, 1.5], [5.0, 0.25, 0.0]), &flat(4.0));
    // The column at x = 3.25 is under the cutter up to the end of the move, where
    // z = 0. Where the axis passes it, the tip is still at z = 0.875.
    assert!(is_cut(value_at(&grid, [3.25, 0.25, 0.25])));
    assert_eq!(value_at(&grid, [3.25, 0.25, -0.25]), MATERIAL);
}

#[test]
fn a_segment_outside_the_grid_does_nothing() {
    let grid = block(0.2);
    let away = [
        [20.0, 0.0, 0.0],
        [-20.0, 0.0, 0.0],
        [4.0, 20.0, 0.0],
        [4.0, -20.0, 0.0],
        [4.0, 0.0, 5.0],
        [1e12, 1e12, 0.0],
        [-1e12, -1e12, 1e12],
    ];
    for tip in away {
        for cutter in cutters() {
            let segment = straight(1, tip, [tip[0] + 1.0, tip[1], tip[2]]);
            cut(&grid, &segment, &cutter);
        }
    }
    assert!(values(&grid).iter().all(|&v| v == MATERIAL));
}

fn check_corner_plunge(voxel: f64) {
    // A quarter of a plunge at the corner: pi * 1.5^2 * 1.5 / 4
    let grid = block(voxel);
    cut(&grid, &straight(1, [0.0, -3.0, 4.0], [0.0, -3.0, 0.5]), &flat(3.0));
    assert_volume(&grid, PI * 2.25 * 1.5 / 4.0, &flat(3.0));
}

#[test]
fn a_cutter_partly_outside_cuts_the_part_inside_on_a_coarse_grid() {
    check_corner_plunge(0.2);
}

#[test]
#[ignore = "long"]
fn a_cutter_partly_outside_cuts_the_part_inside() {
    check_corner_plunge(0.1);
}

#[test]
fn a_move_that_starts_far_outside_cuts_where_it_enters() {
    let grid = block(0.2);
    cut(&grid, &straight(1, [-50.0, 0.1, 1.0], [4.0, 0.1, 1.0]), &flat(1.0));
    assert!(is_cut(value_at(&grid, [0.1, 0.1, 1.5])));
    assert!(is_cut(value_at(&grid, [4.1, 0.1, 1.5])));
    assert_eq!(value_at(&grid, [5.1, 0.1, 1.5]), MATERIAL);
}

#[test]
fn cut_voxels_hold_the_segment_id() {
    let grid = block(0.2);
    cut(&grid, &straight(7, [3.0, 0.0, 1.0], [5.0, 0.0, 1.0]), &flat(2.0));
    let values = values(&grid);
    assert!(values.contains(&7));
    assert!(values.iter().all(|&v| v == 7 || v == MATERIAL));
}

#[test]
fn the_earlier_id_wins_in_either_order() {
    for order in [[3, 9], [9, 3]] {
        let grid = block(0.2);
        for id in order {
            // Segment 3 is at x = 3.5, segment 9 at x = 4.5.
            let x = if id == 3 { 3.5 } else { 4.5 };
            cut(&grid, &straight(id, [x, 0.0, 3.0], [x, 0.0, 1.0]), &flat(2.0));
        }
        assert_eq!(value_at(&grid, [4.1, 0.1, 1.5]), 3, "overlap, order {order:?}");
        assert_eq!(value_at(&grid, [2.7, 0.1, 1.5]), 3);
        assert_eq!(value_at(&grid, [5.3, 0.1, 1.5]), 9);
    }
}

#[test]
fn cutting_leaves_never_material_voxels_alone() {
    let grid = rod(8.0, 8.0, 0.4);
    let before = values(&grid);
    cut(&grid, &straight(1, [1.0, 0.0, -10.0], [7.0, 0.0, -10.0]), &flat(20.0));
    for (old, new) in before.into_iter().zip(values(&grid)) {
        assert_eq!(new == NEVER, old == NEVER);
    }
}

// no gaps

/// A 1 mm segment along the middle of a grid.
fn check_thin_cutter(grid: &VoxelGrid, cutter: &CutterShape) {
    let (from, to) = ([3.52, 0.03, 1.01], [4.52, 0.03, 1.01]);
    cut(grid, &straight(1, from, to), cutter);
    assert_matches_oracle(grid, &samples(between(from, to), 1.0), cutter);
}

#[test]
fn a_cutter_thinner_than_its_segment_leaves_no_gaps_in_a_narrow_block() {
    let narrow = centerline_grid(StockShape::Box { x: 8.0, y: 1.2, z: 4.0 }, 0.1);
    check_thin_cutter(&narrow, &flat(0.4));
}

#[test]
#[ignore = "long"]
fn a_cutter_thinner_than_its_segment_leaves_no_gaps() {
    for cutter in [flat(0.4), CutterShape::Ball { diameter: 0.4 }] {
        check_thin_cutter(&block(0.1), &cutter);
    }
}

/// One 1 mm segment that only turns A, with a flat cutter 0.4 wide whose tip is
/// 2 mm inside a rod of the given radius.
fn check_turning_gaps(rod_radius: f64, voxel: f64) {
    let tip = rod_radius - 2.0;
    let sweep = (1.0 / rod_radius).to_degrees();
    let pose = |t: f64| on_table(1.0, 0.0, tip, sweep * t);
    let grid = rod(2.0, 2.0 * rod_radius, voxel);
    for segment in curved(pose, 1, 1.0) {
        cut(&grid, &segment, &flat(0.4));
    }
    let mut checked = 0;
    for ([x, y, z], p) in voxels(&grid) {
        let radius = p[1].hypot(p[2]);
        let angle = (-p[1]).atan2(p[2]).to_degrees();
        let swept = (p[0] - 1.0).abs() < 0.18
            && (tip + 0.1..rod_radius - 0.1).contains(&radius)
            && (0.0..=sweep).contains(&angle);
        if swept {
            checked += 1;
            assert!(is_cut(grid.get(x, y, z)), "gap at {p:?}");
        }
    }
    assert!(checked > 50, "only {checked} voxels checked");
}

#[test]
fn turning_leaves_no_gaps_on_a_small_rod() {
    check_turning_gaps(5.0, 0.2);
}

#[test]
#[ignore = "long"]
fn turning_at_a_large_radius_leaves_no_gaps() {
    check_turning_gaps(20.0, 0.1);
}

// touches

/// X 0..6, Y -1.5..1.5, Z -2..2, with 0.1 mm voxels.
fn short_block() -> VoxelGrid {
    centerline_grid(StockShape::Box { x: 6.0, y: 3.0, z: 4.0 }, 0.1)
}

/// A trench 2 wide and 1 deep through the whole block, cut by segment 2. Its
/// floor voxels have centers at z = 0.95, its walls at y = +-1.05.
fn trench() -> VoxelGrid {
    let grid = short_block();
    cut(&grid, &straight(2, [-2.0, 0.0, 1.0], [10.0, 0.0, 1.0]), &flat(2.0));
    grid
}

/// Segment `id`, moving along the middle of the block.
fn pass(id: SegmentId, y: f64, z: f64) -> Segment {
    straight(id, [3.0, y, z], [5.0, y, z])
}

#[test]
fn touches_uncut_material() {
    let grid = short_block();
    assert!(touches(&grid, &pass(1, 0.0, 1.0), &flat(2.0), 0.0));
}

#[test]
fn does_not_touch_material_removed_by_an_earlier_segment() {
    let grid = trench();
    assert!(!touches(&grid, &pass(3, 0.0, 1.0), &flat(2.0), 0.0));
}

#[test]
fn touches_material_removed_by_the_same_or_a_later_segment() {
    let grid = trench();
    for id in [1, 2] {
        assert!(touches(&grid, &pass(id, 0.0, 1.0), &flat(2.0), 0.0), "segment {id}");
    }
}

#[test]
fn margin_reaches_the_floor() {
    // Floor 0.25 below the tip, walls 0.55 from the side.
    let grid = trench();
    let segment = pass(3, 0.0, 1.2);
    assert!(touches(&grid, &segment, &flat(1.0), 0.3));
    assert!(!touches(&grid, &segment, &flat(1.0), 0.2));
    assert!(!touches(&grid, &segment, &flat(1.0), 0.0));
}

#[test]
fn margin_reaches_the_wall() {
    // Wall 1.05 - 0.9 = 0.15 from the side, floor 0.55 below the tip.
    let grid = trench();
    for y in [0.4, -0.4] {
        let segment = pass(3, y, 1.5);
        assert!(touches(&grid, &segment, &flat(1.0), 0.2), "y {y}");
        assert!(!touches(&grid, &segment, &flat(1.0), 0.1), "y {y}");
        assert!(!touches(&grid, &segment, &flat(1.0), 0.0), "y {y}");
    }
}

#[test]
fn margin_reaches_below_a_tip_above_the_stock() {
    // The top voxel centers are at 1.95, 0.35 below the tip.
    let grid = short_block();
    let segment = pass(1, 0.05, 2.3);
    assert!(touches(&grid, &segment, &flat(1.0), 0.4));
    assert!(!touches(&grid, &segment, &flat(1.0), 0.3));
}

#[test]
fn never_material_voxels_are_not_touched() {
    // In the corner of the bounding box, outside the rod of radius 4.
    let grid = rod(8.0, 8.0, 0.2);
    let segment = straight(1, [2.0, 3.6, 3.2], [6.0, 3.6, 3.2]);
    assert!(!touches(&grid, &segment, &flat(0.6), 0.0));
}

#[test]
fn a_segment_outside_the_grid_touches_nothing() {
    let grid = block(0.2);
    for tip in [[20.0, 0.0, 0.0], [4.0, -20.0, 0.0], [1e12, 1e12, 1e12]] {
        let segment = straight(1, tip, [tip[0] + 1.0, tip[1], tip[2]]);
        assert!(!touches(&grid, &segment, &flat(2.0), 0.5), "{tip:?}");
    }
}

#[test]
fn touches_follows_a_curved_segment() {
    // A rod of radius 4, tip at radius 4.3 through a quarter turn.
    let pose = |t: f64| on_table(4.0, 0.0, 4.3, 90.0 * t);
    let grid = rod(8.0, 8.0, 0.2);
    for segment in curved(pose, 7, 6.8) {
        assert!(!touches(&grid, &segment, &flat(1.0), 0.1));
        assert!(touches(&grid, &segment, &flat(1.0), 0.6));
    }
}

#[test]
fn touches_changes_nothing() {
    let grid = trench();
    let before = values(&grid);
    for margin in [0.0, 0.5] {
        touches(&grid, &pass(1, 0.5, 0.0), &flat(2.0), margin);
    }
    assert_eq!(values(&grid), before);
}

// random motions against brute force

/// A grid like `grid` in which only voxel `v` is material, to ask `touches`
/// about it.
fn only(grid: &VoxelGrid, v: [usize; 3]) -> VoxelGrid {
    let alone = blank(grid.size(), grid.dims(), grid.origin()).expect("a small grid");
    for (other, _) in voxels(&alone) {
        if other != v {
            let [x, y, z] = other;
            alone.cut(x, y, z, NEVER);
        }
    }
    alone
}

/// Random straight, plunging, indexed and turning moves of random cutters: what
/// is cut, and which single voxels are touched with a margin.
fn check_random(cases: u32, voxel: f64) {
    let mut state: u64 = 0x2545_F491_4F6C_DD1D;
    let mut random = move |low: f64, high: f64| {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        low + (high - low) * ((state >> 11) as f64 / (1u64 << 53) as f64)
    };
    let (mut cut_cases, mut margin_probes) = (0, 0);
    for case in 0..cases {
        let diameter = random(0.5, 3.0);
        let cutter = match case % 4 {
            0 => flat(diameter),
            1 => CutterShape::Ball { diameter },
            2 => CutterShape::V { angle: random(30.0, 150.0), tip_diameter: 0.2, diameter },
            _ => CutterShape::TaperedBall {
                angle: random(10.0, 90.0),
                tip_radius: diameter / 8.0,
                diameter,
            },
        };
        // Upright, plunging, leaning, turning.
        let kind = case / 4 % 4;
        let from = [random(0.0, 4.0), random(-1.5, 1.5), random(-0.5, 2.5)];
        let mut to = [random(0.0, 4.0), random(-1.5, 1.5), random(-0.5, 2.5)];
        let a0 = match kind {
            0 | 1 => 0.0,
            // Sometimes flat or upside down.
            2 if case % 3 == 0 => 90.0 * random(1.0, 4.0).floor(),
            2 => random(-180.0, 180.0),
            // Half of them turn near or through upright.
            _ if case % 2 == 0 => random(-30.0, 30.0),
            _ => random(-180.0, 180.0),
        };
        let a1 = if kind == 3 { a0 + random(-50.0, 50.0) } else { a0 };
        if kind == 1 {
            to = [from[0], from[1], to[2]];
        }
        let pose = |t: f64| {
            let [x, y, z] = [0, 1, 2].map(|i| from[i] + (to[i] - from[i]) * t);
            on_table(x, y, z, a0 + (a1 - a0) * t)
        };
        let path = if kind == 3 {
            Path::Curved([0.0, 0.25, 0.5, 0.75, 1.0].map(pose))
        } else {
            Path::Straight { start: pose(0.0), end: pose(1.0) }
        };
        let segment = segment(1, path, 1.0);
        // No point within 6 mm of the tip moves farther than this.
        let travel = distance(from, to) + 6.0 * (a1 - a0).to_radians().abs();
        let poses = samples(pose, travel.max(SPACING));

        let grid = rod(4.0, 4.0, voxel);
        let margin = random(0.05, 0.6);
        // Inside the cutter grown by the first and by the second.
        let reaches = |p: Vec3, sure: f64, grown: f64| {
            let (mut near, mut inside) = (false, false);
            for chunk in poses.chunks(CHUNK) {
                let (radial, height) = relative(&chunk[chunk.len() / 2], p);
                if !cutter.contains(radial, height, grown + CHUNK as f64 * SPACING) {
                    continue;
                }
                for pose in chunk {
                    let (radial, height) = relative(pose, p);
                    near |= cutter.contains(radial, height, grown);
                    inside |= cutter.contains(radial + HAIR, height - HAIR, sure);
                }
                if inside {
                    break;
                }
            }
            (inside, near)
        };
        // Single voxels just inside and just outside the margin.
        let mut probes = [0; 2];
        for (i, (v, p)) in voxels(&grid).enumerate() {
            if i % 7 != 0 || probes == [8, 8] {
                continue;
            }
            let (inside, near) = reaches(p, margin, margin + HAIR);
            let close = !reaches(p, 0.0, HAIR).1 && reaches(p, margin + 0.15, margin + 0.15).1;
            if close && inside != near {
                continue;
            }
            let side = usize::from(inside);
            if close && probes[side] < 8 {
                probes[side] += 1;
                margin_probes += 1;
                let alone = only(&grid, v);
                let got = touches(&alone, &segment, &cutter, margin);
                assert_eq!(got, inside, "case {case}: margin {margin} at {p:?}, {segment:?}");
                let [x, y, z] = v;
                assert_eq!(alone.get(x, y, z), MATERIAL, "touches must not cut");
            }
        }

        cut(&grid, &segment, &cutter);
        for ([x, y, z], p) in voxels(&grid) {
            let value = grid.get(x, y, z);
            if value == NEVER {
                continue;
            }
            let (inside, near) = reaches(p, 0.0, HAIR);
            assert!(!inside || is_cut(value), "case {case}: missed {p:?}, {cutter:?} {segment:?}");
            assert!(near || !is_cut(value), "case {case}: extra {p:?}, {cutter:?} {segment:?}");
        }
        cut_cases += u32::from(values(&grid).into_iter().any(is_cut));
    }
    assert!(cut_cases > cases / 2 && margin_probes > 4 * cases, "{cut_cases} {margin_probes}");
}

#[test]
fn random_motions_match_brute_force() {
    check_random(16, 0.4);
}

#[test]
#[ignore = "long"]
fn many_random_motions_match_brute_force() {
    check_random(3000, 0.2);
}
