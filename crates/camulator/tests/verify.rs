mod common;

use std::ops::Range;

use camulator::analysis::{Analysis, Class, SegmentResult};
use camulator::geom::{LineId, Pose, SegmentId};
use camulator::segment::{Path, Segment};
use camulator::sim::{Progress, ToolMap};
use camulator::stock::StockShape;
use camulator::tool::CutterShape;
use camulator::verify::{compare, Comparison, Report, Simulated, HALO};
use camulator::voxel::{blank, create_layers, VoxelGrid, MATERIAL};

use common::{every_voxel, surface_grid, surface_stock, Random, EPS};

// The grids are cut directly, as sim would have. Voxels are 1 mm, so a box of
// x by y by z mm has voxels 0..x, 0..y, 0..z.

type Voxel = [usize; 3];

fn grid_of(x: f64, y: f64, z: f64, voxel: f64) -> VoxelGrid {
    surface_grid(StockShape::Box { x, y, z }, voxel)
}

fn cube(side: usize) -> VoxelGrid {
    let side = side as f64;
    grid_of(side, side, side, 1.0)
}

fn feed(line: LineId) -> Segment {
    let pose = |x| Pose { tip: [x, 0.0, 0.0], axis: [0.0, 0.0, 1.0] };
    Segment {
        id: 0,
        move_id: 0,
        line,
        t0: 0.0,
        t1: 1.0,
        path: Path::Straight { start: pose(0.0), end: pose(1.0) },
        rapid: false,
        tool: 1,
        length: 1.0,
        minutes: 0.5,
    }
}

fn rapid(line: LineId) -> Segment {
    Segment { rapid: true, ..feed(line) }
}

/// A finished simulation of one program.
struct Run {
    grid: VoxelGrid,
    segments: Vec<Segment>,
    analysis: Analysis,
}

/// Each segment cuts the voxels listed with it, in program order.
fn run(grid: VoxelGrid, program: &[(Segment, &[Voxel])]) -> Run {
    let mut segments = vec![];
    for ((segment, voxels), id) in program.iter().zip(1..) {
        for &[x, y, z] in voxels.iter() {
            grid.cut(x, y, z, id);
        }
        segments.push(Segment { id, move_id: id - 1, ..segment.clone() });
    }
    let analysis = analysis_of(&grid, &segments);
    Run { grid, segments, analysis }
}

/// One feed segment that cuts the voxels.
fn one_cut(grid: VoxelGrid, voxels: &[Voxel]) -> Run {
    run(grid, &[(feed(0), voxels)])
}

fn analysis_of(grid: &VoxelGrid, segments: &[Segment]) -> Analysis {
    let owned = |id: SegmentId| {
        every_voxel(grid).into_iter().filter(|&[x, y, z]| grid.get(x, y, z) == id).count()
    };
    let mut analysis = Analysis { results: vec![], rapid_cuts: vec![] };
    for segment in segments {
        let volume = owned(segment.id) as f64 * grid.size().powi(3);
        let class = if volume > 0.0 { Class::Cutting } else { Class::Air };
        let load = if segment.rapid { 0.0 } else { volume / segment.minutes };
        analysis.results.push(SegmentResult { class, volume, load });
        if segment.rapid && volume > 0.0 {
            analysis.rapid_cuts.push(segment.id);
        }
    }
    analysis
}

impl Run {
    fn simulated(&self) -> Simulated<'_> {
        Simulated { grid: &self.grid, segments: &self.segments, analysis: &self.analysis }
    }
}

fn report(before: &Run, after: &Run) -> Report {
    compare(&before.simulated(), &after.simulated(), &ToolMap::new(), &common::recorder()).expect("a report")
}

/// The voxels in a box of indices.
fn voxels(x: Range<usize>, y: Range<usize>, z: Range<usize>) -> Vec<Voxel> {
    x.flat_map(|i| {
        let z = z.clone();
        y.clone().flat_map(move |j| z.clone().map(move |k| [i, j, k]))
    })
    .collect()
}

#[track_caller]
fn assert_differences(r: &Report, surface: u64, deep: u64) {
    assert_eq!((r.surface_differences, r.deep_differences), (surface, deep), "{r:?}");
}

// surface_voxels

#[test]
fn surface_voxels_of_an_uncut_box_are_its_outer_layer() {
    let before = one_cut(cube(4), &[]);
    let after = one_cut(cube(4), &[]);
    // 4^3 - 2^3: outside the grid counts as not material.
    assert_eq!(report(&before, &after).surface_voxels, 56);
}

#[test]
fn surface_voxels_are_counted_on_both_sides_of_the_surface() {
    // The top layer of a 4 x 4 x 4 box removed.
    let top = voxels(0..4, 0..4, 3..4);
    let before = one_cut(cube(4), &top);
    let after = one_cut(cube(4), &top);
    // Material: 48, of which the 2 x 2 x 1 at z = 1 are not at the surface.
    // Removed: all 16 touch material below. 44 + 16.
    assert_eq!(report(&before, &after).surface_voxels, 60);
}

// on the very surface of a sweep

/// A flat cutter of 2 mm whose side passes `off` mm from the center of the
/// voxel, or for a negative `off` that deep past it.
fn beside(grid: &VoxelGrid, [x, y, z]: Voxel, off: f64) -> Segment {
    let center = |i: usize, at: usize| grid.origin()[i] + at as f64 * grid.size();
    let pose = |along: f64| Pose {
        tip: [center(0, x) + along, center(1, y) + 1.0 + off, center(2, z) - 0.5],
        axis: [0.0, 0.0, 1.0],
    };
    Segment { path: Path::Straight { start: pose(-2.0), end: pose(2.0) }, ..feed(0) }
}

/// A block of 3 voxels a side is removed by both programs, but for its center
/// in the second: by its grid, `off` mm beside the sweep of its one move.
fn left_in_the_middle(off: f64) -> Report {
    let grid = cube(8);
    let block = voxels(2..5, 2..5, 2..5);
    let middle = [3, 3, 3];
    let rest: Vec<Voxel> = block.iter().copied().filter(|&v| v != middle).collect();
    let segment = beside(&grid, middle, off);
    let before = run(cube(8), &[(segment.clone(), &block)]);
    let after = run(grid, &[(segment, &rest)]);
    let tools = ToolMap::from([(1, CutterShape::Flat { diameter: 2.0 })]);
    compare(&before.simulated(), &after.simulated(), &tools, &common::recorder()).unwrap()
}

#[test]
fn a_voxel_within_the_curve_tolerance_of_the_other_sweep_is_no_deep_difference() {
    for off in [0.0015, -0.0005] {
        let r = left_in_the_middle(off);
        assert!(r.passed, "{off}: {r:?}");
        assert_differences(&r, 0, 0);
    }
    let r = left_in_the_middle(0.01);
    assert!(!r.passed, "{r:?}");
    assert_differences(&r, 0, 1);
}

/// Both remove the voxel, the second first with a G0, its feed move before
/// that `off` mm beside it.
fn first_by_a_g0(off: f64) -> Report {
    let grid = cube(8);
    let middle = [3, 3, 3];
    let segment = beside(&grid, middle, off);
    let g0 = Segment { rapid: true, ..beside(&grid, middle, -0.5) };
    let before = run(cube(8), &[(segment.clone(), &[middle]), (g0.clone(), &[])]);
    let after = run(grid, &[(segment, &[]), (g0, &[middle])]);
    let tools = ToolMap::from([(1, CutterShape::Flat { diameter: 2.0 })]);
    compare(&before.simulated(), &after.simulated(), &tools, &common::recorder()).unwrap()
}

#[test]
fn a_g0_may_be_first_where_a_feed_move_passes_within_the_curve_tolerance() {
    let r = first_by_a_g0(0.0015);
    assert!(r.passed && r.new_rapid_cuts.is_empty(), "{r:?}");
    let r = first_by_a_g0(0.01);
    assert!(!r.passed && r.new_rapid_cuts.len() == 1, "{r:?}");
}

// identical results

#[test]
fn identical_results_pass() {
    let slot = voxels(0..10, 4..6, 7..10);
    let before = one_cut(cube(10), &slot);
    let after = one_cut(cube(10), &slot);
    let r = report(&before, &after);
    assert_differences(&r, 0, 0);
    assert!(r.new_rapid_cuts.is_empty());
    assert!(r.passed);
}

#[test]
fn only_material_matters_not_which_segment_removed_it() {
    let before = one_cut(cube(5), &[[2, 2, 4], [2, 3, 4]]);
    let after = run(cube(5), &[(feed(3), &[]), (feed(4), &[[2, 3, 4]]), (feed(5), &[[2, 2, 4]])]);
    let r = report(&before, &after);
    assert_differences(&r, 0, 0);
    assert!(r.passed);
}

#[test]
fn removing_everything_in_both_passes() {
    let all = voxels(0..3, 0..3, 0..3);
    let before = one_cut(cube(3), &all);
    let after = one_cut(cube(3), &all);
    let r = report(&before, &after);
    // Nothing is material, so nothing is at a surface.
    assert_eq!(r.surface_voxels, 0);
    assert!(r.passed);
}

// deep and surface differences

#[test]
fn differences_are_deep_or_at_the_surface_of_the_original() {
    let cavity = voxels(2..5, 2..5, 2..5);
    let shell: Vec<Voxel> = cavity.iter().copied().filter(|&v| v != [3, 3, 3]).collect();
    let pass = voxels(0..10, 3..6, 9..10);
    // Name, side of the cube, removed before and after, surface and deep differences, passed.
    let cases: [(&str, usize, &[Voxel], &[Voxel], u64, u64, bool); 6] = [
        ("one extra cut deep in the material", 7, &[], &[[3, 3, 3]], 0, 1, false),
        // A 3 x 3 x 3 cavity, and the same with its middle voxel still there.
        ("one voxel left deep in cleared space", 7, &cavity, &shell, 0, 1, false),
        // Two voxels removed only by the original and two only by the output, all
        // on the top face of 10 x 10 x 10: under 1% of at least 488.
        ("a few surface differences pass and are counted",
         10, &[[2, 2, 9], [2, 7, 9]], &[[7, 2, 9], [7, 7, 9]], 4, 0, true),
        ("a diagonal neighbor makes a surface voxel",
         7, &[[2, 2, 2]], &[[2, 2, 2], [3, 3, 3]], 1, 0, true),
        // In the output (3,3,3) has a removed neighbor, but in the original all
        // of its neighbors are material.
        ("surface is judged in the original result", 9, &[], &[[3, 3, 3], [4, 3, 3]], 0, 2, false),
        ("a missing pass one voxel deep", 10, &pass, &[], 30, 0, false),
    ];
    for (name, side, before, after, surface, deep, passed) in cases {
        let r = report(&one_cut(cube(side), before), &one_cut(cube(side), after));
        assert_eq!((r.surface_differences, r.deep_differences), (surface, deep), "{name}: {r:?}");
        assert_eq!(r.passed, passed, "{name}: {r:?}");
    }
}

/// 25 x 20 x 2 voxels: all 1000 are at the surface.
fn plate() -> VoxelGrid {
    grid_of(25.0, 20.0, 2.0, 1.0)
}

#[test]
fn surface_differences_of_up_to_1_percent_pass() {
    for (name, long, passed) in [("exactly 1 percent", 10, true), ("just over", 11, false)] {
        let before = one_cut(plate(), &[]);
        let after = one_cut(plate(), &voxels(0..long, 0..1, 1..2));
        let r = report(&before, &after);
        assert_eq!(r.surface_voxels, 1000, "{name}");
        assert_eq!((r.surface_differences, r.deep_differences), (long as u64, 0), "{name}: {r:?}");
        assert_eq!(r.passed, passed, "{name}: {r:?}");
    }
}

// clusters

/// 40 x 40 x 4 voxels: 6400 - 38 * 38 * 2 = 3512 at the surface, so 35
/// differences are within 1%.
fn large() -> VoxelGrid {
    grid_of(40.0, 40.0, 4.0, 1.0)
}

#[test]
fn a_small_missing_pass_on_a_large_part_fails() {
    let before = one_cut(large(), &voxels(10..15, 10..15, 3..4));
    let after = one_cut(large(), &[]);
    let r = report(&before, &after);
    assert_differences(&r, 25, 0);
    assert!(r.surface_differences * 100 <= r.surface_voxels, "{r:?}");
    assert_eq!(r.largest_cluster, 25);
    assert!(!r.passed);
}

#[test]
fn a_line_of_differences_two_voxels_wide_passes() {
    let before = one_cut(large(), &[]);
    let after = one_cut(large(), &voxels(10..27, 10..12, 3..4));
    let r = report(&before, &after);
    assert_differences(&r, 34, 0);
    // 5 long, 2 wide
    assert_eq!(r.largest_cluster, 10);
    assert!(r.passed);
}

#[test]
fn a_cluster_of_12_passes_and_13_fails() {
    let mut patch = voxels(10..14, 10..13, 3..4);
    let before = one_cut(large(), &[]);
    let r = report(&before, &one_cut(large(), &patch));
    assert_eq!(r.largest_cluster, 12);
    assert!(r.passed);

    patch.push([10, 13, 3]);
    let r = report(&before, &one_cut(large(), &patch));
    assert_eq!(r.largest_cluster, 13);
    assert!(!r.passed);
}

#[test]
fn a_cluster_counts_both_kinds_of_difference() {
    // 9 left standing beside 9 removed: x 10..13 and 13..16, 5 long in X at
    // most, so 3 x 5 around the middle columns.
    let before = one_cut(large(), &voxels(10..13, 10..13, 3..4));
    let after = one_cut(large(), &voxels(13..16, 10..13, 3..4));
    let r = report(&before, &after);
    assert_eq!(r.largest_cluster, 15);
    assert!(!r.passed);
}

#[test]
fn identical_results_have_no_cluster() {
    let r = report(&one_cut(large(), &[]), &one_cut(large(), &[]));
    assert_eq!(r.largest_cluster, 0);
}

/// Counts the way the spec words it, one voxel at a time.
fn counted_slowly(a: &VoxelGrid, b: &VoxelGrid) -> (u64, u64, u64, u64) {
    let dims = a.dims();
    let material = |g: &VoxelGrid, v: [i64; 3]| {
        (0..3).all(|i| v[i] >= 0 && v[i] < dims[i] as i64)
            && g.get(v[0] as usize, v[1] as usize, v[2] as usize) == MATERIAL
    };
    let differs = |v| material(a, v) != material(b, v);
    let around = |v: [i64; 3], reach: i64| {
        let side = -reach..=reach;
        side.clone().flat_map(move |x| {
            let side = side.clone();
            side.clone().flat_map(move |y| side.clone().map(move |z| [v[0] + x, v[1] + y, v[2] + z]))
        })
    };
    let (mut surface, mut at_surface, mut deep, mut cluster) = (0, 0, 0, 0);
    for v in every_voxel(a) {
        let v = v.map(|i| i as i64);
        let is_surface = around(v, 1).any(|n| material(a, n) != material(a, v));
        surface += u64::from(is_surface);
        if differs(v) {
            *(if is_surface { &mut at_surface } else { &mut deep }) += 1;
            cluster = cluster.max(around(v, 2).filter(|&n| differs(n)).count() as u64);
        }
    }
    (surface, at_surface, deep, cluster)
}

fn random_results_are_counted_right(rounds: u64) {
    let mut random = Random(0x9e37_79b9_7f4a_7c15);
    for round in 0..rounds {
        let [x, y, z] = [0; 3].map(|_| 1 + random.below(12));
        let grids = [0; 2].map(|_| grid_of(x as f64, y as f64, z as f64, 1.0));
        // The same boxes removed from both, then a few voxels from one.
        for _ in 0..random.below(4) {
            let [a, b, c] = [x, y, z].map(|n| random.below(n)..n);
            for [i, j, k] in voxels(a, b, c) {
                grids.iter().for_each(|g| g.cut(i, j, k, 1));
            }
        }
        for _ in 0..random.below(30) {
            grids[random.below(2)].cut(random.below(x), random.below(y), random.below(z), 1);
        }
        let [a, b] = grids;
        let want = counted_slowly(&a, &b);
        let r = report(&one_cut(a, &[]), &one_cut(b, &[]));
        let got = (r.surface_voxels, r.surface_differences, r.deep_differences, r.largest_cluster);
        assert_eq!(got, want, "round {round}, {x} x {y} x {z}");
    }
}

#[test]
fn a_few_random_results_are_counted_right() {
    random_results_are_counted_right(5);
}

#[test]
#[ignore = "long"]
fn many_random_results_are_counted_right() {
    random_results_are_counted_right(20_000);
}

// rapid cuts

#[test]
fn a_g0_may_cut_only_voxels_that_a_g0_cut_in_the_original() {
    type Program<'a> = &'a [(Segment, &'a [Voxel])];
    let v: &[Voxel] = &[[2, 2, 4]];
    let two: &[Voxel] = &[[2, 2, 4], [3, 2, 4]];
    let (one, other): (&[Voxel], &[Voxel]) = (&[[1, 1, 4]], &[[3, 3, 4]]);
    let all: &[Voxel] = &[[0, 0, 4], [1, 0, 4], [2, 0, 4], [3, 0, 4], [4, 0, 4]];
    // Name, original, output, lines of the new rapid cuts, passed.
    let cases: [(&str, Program, Program, &[LineId], bool); 6] = [
        ("cutting what a feed cut is new", &[(feed(0), v)], &[(rapid(7), v)], &[7], false),
        ("cutting the same voxels as a G0 is not new",
         &[(rapid(1), two)], &[(feed(0), &[]), (rapid(7), two)], &[], true),
        // Both programs have one cutting G0, but not through the same voxel.
        ("compared voxel by voxel",
         &[(rapid(1), one), (feed(2), other)], &[(feed(1), one), (rapid(2), other)], &[2], false),
        ("over what a feed already cut is not a cut",
         &[(feed(0), v)], &[(feed(0), v), (rapid(1), v)], &[], true),
        ("a G0 cut replaced by a feed", &[(rapid(0), v)], &[(feed(0), v)], &[], true),
        // Line 9 cuts two voxels with one segment and one with another.
        (
            "lines of the new program, sorted without duplicates",
            &[(feed(0), all)],
            &[
                (rapid(9), &all[0..2]),
                (rapid(3), &all[2..3]),
                (rapid(9), &all[3..4]),
                (rapid(3), &all[4..5]),
            ],
            &[3, 9],
            false,
        ),
    ];
    for (name, before, after, new, passed) in cases {
        let r = report(&run(cube(5), before), &run(cube(5), after));
        // Both remove the same voxels.
        assert_eq!((r.surface_differences, r.deep_differences), (0, 0), "{name}: {r:?}");
        assert_eq!(r.new_rapid_cuts, new, "{name}: {r:?}");
        assert_eq!(r.passed, passed, "{name}: {r:?}");
    }
}

// time

#[test]
fn minutes_are_the_sums_over_all_segments() {
    let with = |segment: Segment, minutes| Segment { minutes, ..segment };
    let before = run(
        cube(3),
        &[(with(feed(0), 1.5), &[]), (with(rapid(1), 0.25), &[]), (with(feed(2), 2.0), &[])],
    );
    let after = run(cube(3), &[(with(rapid(0), 0.5), &[]), (with(feed(1), 0.125), &[])]);
    let r = report(&before, &after);
    assert!((r.minutes_before - 3.75).abs() < EPS, "{r:?}");
    assert!((r.minutes_after - 0.625).abs() < EPS, "{r:?}");
}

// different grids

#[test]
fn grids_that_do_not_match_are_an_error() {
    for (name, other) in [
        ("different dimensions", grid_of(4.0, 4.0, 5.0, 1.0)),
        // Both 4 x 4 x 4 voxels.
        ("different voxel size", grid_of(8.0, 8.0, 8.0, 2.0)),
        // Both 4 x 4 x 4 voxels of 1 mm, but Y starts at -2 and at -1.75.
        ("different positions", grid_of(4.0, 3.5, 4.0, 1.0)),
        // 5 x 4 x 4 voxels at the same position: the X size does not move a voxel.
        ("only the dimensions", grid_of(5.0, 4.0, 4.0, 1.0)),
        // As cube(4), which starts at (0.5, -1.5, -1.5), but with voxels of 2 mm.
        ("only the voxel size", blank(2.0, [4, 4, 4], [0.5, -1.5, -1.5]).unwrap()),
    ] {
        let (a, b) = (one_cut(cube(4), &[]), one_cut(other, &[]));
        assert!(compare(&a.simulated(), &b.simulated(), &ToolMap::new(), &common::recorder()).is_err(), "{name}");
        assert!(compare(&b.simulated(), &a.simulated(), &ToolMap::new(), &common::recorder()).is_err(), "{name}, swapped");
    }
}

// slabs

/// compare, but slab by slab, with `layers` layers to a slab.
fn report_in_slabs(before: &Run, after: &Run, layers: usize) -> Report {
    let [nx, ny, nz] = before.grid.dims();
    let shape = StockShape::Box { x: nx as f64, y: ny as f64, z: nz as f64 };
    let stock = surface_stock(shape);
    let mut comparison = Comparison::default();
    for start in (0..nx).step_by(layers) {
        let core = start..nx.min(start + layers);
        let loaded = start.saturating_sub(HALO)..nx.min(core.end + HALO);
        let [a, b] = [before, after].map(|run| {
            let slab = create_layers(&stock, 1.0, loaded.clone()).unwrap();
            for [x, y, z] in voxels(loaded.clone(), 0..ny, 0..nz) {
                slab.cut(x - loaded.start, y, z, run.grid.get(x, y, z));
            }
            slab
        });
        let local = core.start - loaded.start..core.end - loaded.start;
        comparison
            .add(&a, &b, local, &before.segments, &after.segments, &ToolMap::new(), &common::recorder())
            .unwrap();
    }
    comparison.report(&before.segments, &after.segments)
}

#[track_caller]
fn assert_same_in_slabs(before: &Run, after: &Run) {
    let whole = report(before, after);
    for layers in [1, 2, 3, 5] {
        assert_eq!(report_in_slabs(before, after, layers), whole, "{layers} layers");
    }
}

#[test]
fn a_cluster_across_slab_borders_is_counted_whole() {
    let before = one_cut(large(), &[]);
    // 5 layers thick: no slab of the test holds them all without its halo.
    let after = one_cut(large(), &voxels(9..16, 10..12, 3..4));
    assert_eq!(report(&before, &after).largest_cluster, 10);
    assert_same_in_slabs(&before, &after);
}

#[test]
fn surface_and_deep_differences_on_slab_borders_are_the_same() {
    let before = one_cut(cube(11), &voxels(2..6, 0..11, 5..11));
    let after = one_cut(cube(11), &voxels(3..6, 0..11, 5..11));
    assert_same_in_slabs(&before, &after);
    assert_same_in_slabs(&before, &one_cut(cube(11), &voxels(5..6, 5..6, 2..3)));
}

#[test]
fn random_results_are_the_same_in_slabs() {
    let mut random = Random(0x2545_f491_4f6c_dd1d);
    for _ in 0..20 {
        let [x, y, z] = [0; 3].map(|_| 1 + random.below(12));
        let [before, after] = [0; 2].map(|_| {
            let count = random.below(20);
            let cuts: Vec<Voxel> =
                (0..count).map(|_| [x, y, z].map(|n| random.below(n))).collect();
            let grid = grid_of(x as f64, y as f64, z as f64, 1.0);
            run(grid, &[(rapid(random.below(3) as LineId), &cuts[..])])
        });
        assert_same_in_slabs(&before, &after);
    }
}

#[test]
fn the_looks_at_the_segments_can_be_cancelled() {
    // A voxel in the middle that only one program cuts has to be looked at.
    let before = run(cube(9), &[(feed(0), &[])]);
    let after = run(cube(9), &[(feed(0), &[[4, 4, 4]])]);
    let tools = ToolMap::from([(1, CutterShape::Flat { diameter: 1.0 })]);
    let compared = |progress: &dyn Progress| {
        compare(&before.simulated(), &after.simulated(), &tools, progress).map(|_| ())
    };
    compared(&common::recorder()).expect("a report");
    assert!(compared(&common::Limited::new(0)).is_err());
}
