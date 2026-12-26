use std::ops::Range;

use camulator::analysis::{Analysis, Class, SegmentResult};
use camulator::geom::{LineId, Pose, SegmentId};
use camulator::segment::{Path, Segment};
use camulator::stock::{Stock, StockShape, ZZero};
use camulator::verify::{compare, Comparison, Report, Simulated, HALO};
use camulator::voxel::{create, create_layers, VoxelGrid, MATERIAL};

// The grids are cut directly, as sim would have. Voxels are 1 mm, so a box of
// x by y by z mm has voxels 0..x, 0..y, 0..z.

const EPS: f64 = 1e-9;

type Voxel = [usize; 3];

fn grid_of(x: f64, y: f64, z: f64, voxel: f64) -> Box<dyn VoxelGrid> {
    let shape = StockShape::Box { x, y, z };
    let stock = Stock { shape, z_zero: ZZero::Surface, xy_zero: [0.0, 0.0] };
    create(&stock, voxel).expect("a small grid")
}

fn cube(side: usize) -> Box<dyn VoxelGrid> {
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
        start: [0.0; 4],
        end: [1.0, 0.0, 0.0, 0.0],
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
    grid: Box<dyn VoxelGrid>,
    segments: Vec<Segment>,
    analysis: Analysis,
}

/// Each segment cuts the voxels listed with it, in program order.
fn run(grid: Box<dyn VoxelGrid>, program: &[(Segment, &[Voxel])]) -> Run {
    let mut segments = vec![];
    for ((segment, voxels), id) in program.iter().zip(1..) {
        for &[x, y, z] in voxels.iter() {
            grid.cut(x, y, z, id);
        }
        segments.push(Segment { id, move_id: id - 1, ..segment.clone() });
    }
    let analysis = analysis_of(grid.as_ref(), &segments);
    Run { grid, segments, analysis }
}

/// One feed segment that cuts the voxels.
fn one_cut(grid: Box<dyn VoxelGrid>, voxels: &[Voxel]) -> Run {
    run(grid, &[(feed(0), voxels)])
}

fn analysis_of(grid: &dyn VoxelGrid, segments: &[Segment]) -> Analysis {
    let [nx, ny, nz] = grid.dims();
    let owned = |id: SegmentId| {
        (0..nx)
            .flat_map(|x| (0..ny).flat_map(move |y| (0..nz).map(move |z| (x, y, z))))
            .filter(|&(x, y, z)| grid.get(x, y, z) == id)
            .count()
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
        Simulated { grid: self.grid.as_ref(), segments: &self.segments, analysis: &self.analysis }
    }
}

fn report(before: &Run, after: &Run) -> Report {
    compare(&before.simulated(), &after.simulated()).expect("a report")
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

// deep differences

#[test]
fn one_extra_cut_deep_in_the_material_fails() {
    let before = one_cut(cube(7), &[]);
    let after = one_cut(cube(7), &[[3, 3, 3]]);
    let r = report(&before, &after);
    assert_differences(&r, 0, 1);
    assert!(!r.passed);
}

#[test]
fn one_voxel_left_deep_in_cleared_space_fails() {
    // A 3 x 3 x 3 cavity, and the same with its middle voxel still there.
    let cavity = voxels(2..5, 2..5, 2..5);
    let shell: Vec<Voxel> = cavity.iter().copied().filter(|&v| v != [3, 3, 3]).collect();
    let before = one_cut(cube(7), &cavity);
    let after = one_cut(cube(7), &shell);
    let r = report(&before, &after);
    assert_differences(&r, 0, 1);
    assert!(!r.passed);
}

// surface differences

#[test]
fn a_few_surface_differences_pass_and_are_counted() {
    // Two voxels removed only by the original and two only by the output, all
    // on the top face of 10 x 10 x 10: under 1% of at least 488.
    let before = one_cut(cube(10), &[[2, 2, 9], [2, 7, 9]]);
    let after = one_cut(cube(10), &[[7, 2, 9], [7, 7, 9]]);
    let r = report(&before, &after);
    assert_differences(&r, 4, 0);
    assert!(r.passed);
}

#[test]
fn a_diagonal_neighbor_makes_a_surface_voxel() {
    let before = one_cut(cube(7), &[[2, 2, 2]]);
    let after = one_cut(cube(7), &[[2, 2, 2], [3, 3, 3]]);
    let r = report(&before, &after);
    assert_differences(&r, 1, 0);
    assert!(r.passed);
}

#[test]
fn surface_is_judged_in_the_original_result() {
    // In the output (3,3,3) has a removed neighbor, but in the original all
    // of its neighbors are material.
    let before = one_cut(cube(9), &[]);
    let after = one_cut(cube(9), &[[3, 3, 3], [4, 3, 3]]);
    assert_differences(&report(&before, &after), 0, 2);
}

/// 25 x 20 x 2 voxels: all 1000 are at the surface.
fn plate() -> Box<dyn VoxelGrid> {
    grid_of(25.0, 20.0, 2.0, 1.0)
}

#[test]
fn surface_differences_of_exactly_1_percent_pass() {
    let before = one_cut(plate(), &[]);
    let after = one_cut(plate(), &voxels(0..10, 0..1, 1..2));
    let r = report(&before, &after);
    assert_eq!(r.surface_voxels, 1000);
    assert_differences(&r, 10, 0);
    assert!(r.passed);
}

#[test]
fn surface_differences_just_over_1_percent_fail() {
    let before = one_cut(plate(), &[]);
    let after = one_cut(plate(), &voxels(0..11, 0..1, 1..2));
    let r = report(&before, &after);
    assert_eq!(r.surface_voxels, 1000);
    assert_differences(&r, 11, 0);
    assert!(!r.passed);
}

#[test]
fn a_missing_pass_one_voxel_deep_fails() {
    let pass = voxels(0..10, 3..6, 9..10);
    let before = one_cut(cube(10), &pass);
    let after = one_cut(cube(10), &[]);
    let r = report(&before, &after);
    assert_differences(&r, 30, 0);
    assert!(!r.passed);
}

// clusters

/// 40 x 40 x 4 voxels: 6400 - 38 * 38 * 2 = 3512 at the surface, so 35
/// differences are within 1%.
fn large() -> Box<dyn VoxelGrid> {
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
fn counted_slowly(a: &dyn VoxelGrid, b: &dyn VoxelGrid) -> (u64, u64, u64, u64) {
    let dims = a.dims();
    let material = |g: &dyn VoxelGrid, v: [i64; 3]| {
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
    for v in voxels(0..dims[0], 0..dims[1], 0..dims[2]) {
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
    let mut seed = 0x9e37_79b9_7f4a_7c15_u64;
    let mut below = |n: usize| {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed % n as u64) as usize
    };
    for round in 0..rounds {
        let [x, y, z] = [0; 3].map(|_| 1 + below(12));
        let grids = [0; 2].map(|_| grid_of(x as f64, y as f64, z as f64, 1.0));
        // The same boxes removed from both, then a few voxels from one.
        for _ in 0..below(4) {
            let [a, b, c] = [x, y, z].map(|n| below(n)..n);
            for [i, j, k] in voxels(a, b, c) {
                grids.iter().for_each(|g| g.cut(i, j, k, 1));
            }
        }
        for _ in 0..below(30) {
            grids[below(2)].cut(below(x), below(y), below(z), 1);
        }
        let [a, b] = grids;
        let want = counted_slowly(a.as_ref(), b.as_ref());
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
fn a_g0_cutting_what_a_feed_cut_in_the_original_is_new() {
    let v: &[Voxel] = &[[2, 2, 4]];
    let before = run(cube(5), &[(feed(0), v)]);
    let after = run(cube(5), &[(rapid(7), v)]);
    let r = report(&before, &after);
    assert_differences(&r, 0, 0);
    assert_eq!(r.new_rapid_cuts, [7]);
    assert!(!r.passed);
}

#[test]
fn a_g0_that_cut_the_same_voxels_in_the_original_is_not_new() {
    let v: &[Voxel] = &[[2, 2, 4], [3, 2, 4]];
    let before = run(cube(5), &[(rapid(1), v)]);
    let after = run(cube(5), &[(feed(0), &[]), (rapid(7), v)]);
    let r = report(&before, &after);
    assert!(r.new_rapid_cuts.is_empty(), "{r:?}");
    assert!(r.passed);
}

#[test]
fn rapid_cuts_are_compared_voxel_by_voxel() {
    // Both programs have one cutting G0, but not through the same voxel.
    let before = run(cube(5), &[(rapid(1), &[[1, 1, 4]]), (feed(2), &[[3, 3, 4]])]);
    let after = run(cube(5), &[(feed(1), &[[1, 1, 4]]), (rapid(2), &[[3, 3, 4]])]);
    let r = report(&before, &after);
    assert_eq!(r.new_rapid_cuts, [2]);
    assert!(!r.passed);
}

#[test]
fn a_g0_over_what_a_feed_already_cut_is_not_a_cut() {
    let v: &[Voxel] = &[[2, 2, 4]];
    let before = run(cube(5), &[(feed(0), v)]);
    let after = run(cube(5), &[(feed(0), v), (rapid(1), v)]);
    let r = report(&before, &after);
    assert!(r.new_rapid_cuts.is_empty(), "{r:?}");
    assert!(r.passed);
}

#[test]
fn a_g0_cut_of_the_original_replaced_by_a_feed_passes() {
    let v: &[Voxel] = &[[2, 2, 4]];
    let before = run(cube(5), &[(rapid(0), v)]);
    let after = run(cube(5), &[(feed(0), v)]);
    let r = report(&before, &after);
    assert!(r.new_rapid_cuts.is_empty(), "{r:?}");
    assert!(r.passed);
}

#[test]
fn new_rapid_cuts_are_lines_of_the_new_program_sorted_without_duplicates() {
    let all: &[Voxel] = &[[0, 0, 4], [1, 0, 4], [2, 0, 4], [3, 0, 4], [4, 0, 4]];
    let before = run(cube(5), &[(feed(0), all)]);
    let after = run(
        cube(5),
        &[
            // Line 9 cuts two voxels with one segment and one with another.
            (rapid(9), &all[0..2]),
            (rapid(3), &all[2..3]),
            (rapid(9), &all[3..4]),
            (rapid(3), &all[4..5]),
        ],
    );
    assert_eq!(report(&before, &after).new_rapid_cuts, [3, 9]);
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

#[track_caller]
fn assert_refused(a: Box<dyn VoxelGrid>, b: Box<dyn VoxelGrid>) {
    let (a, b) = (one_cut(a, &[]), one_cut(b, &[]));
    assert!(compare(&a.simulated(), &b.simulated()).is_err());
    assert!(compare(&b.simulated(), &a.simulated()).is_err());
}

#[test]
fn grids_of_different_dimensions_are_an_error() {
    assert_refused(cube(4), grid_of(4.0, 4.0, 5.0, 1.0));
}

#[test]
fn grids_of_different_voxel_size_are_an_error() {
    // Both 4 x 4 x 4 voxels.
    assert_refused(cube(4), grid_of(8.0, 8.0, 8.0, 2.0));
}

#[test]
fn grids_at_different_positions_are_an_error() {
    // Both 4 x 4 x 4 voxels of 1 mm, but Y starts at -2 and at -1.75.
    assert_refused(cube(4), grid_of(4.0, 3.5, 4.0, 1.0));
}

// slabs

/// compare, but slab by slab, with `layers` layers to a slab.
fn report_in_slabs(before: &Run, after: &Run, layers: usize) -> Report {
    let [nx, ny, nz] = before.grid.dims();
    let shape = StockShape::Box { x: nx as f64, y: ny as f64, z: nz as f64 };
    let stock = Stock { shape, z_zero: ZZero::Surface, xy_zero: [0.0, 0.0] };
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
            .add(a.as_ref(), b.as_ref(), local, &before.segments, &after.segments)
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
    let mut seed = 0x2545_f491_4f6c_dd1d_u64;
    let mut below = |n: usize| {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed % n as u64) as usize
    };
    for _ in 0..20 {
        let [x, y, z] = [0; 3].map(|_| 1 + below(12));
        let [before, after] = [0; 2].map(|_| {
            let cuts: Vec<Voxel> = (0..below(20)).map(|_| [below(x), below(y), below(z)]).collect();
            let grid = grid_of(x as f64, y as f64, z as f64, 1.0);
            run(grid, &[(rapid(below(3) as LineId), &cuts[..])])
        });
        assert_same_in_slabs(&before, &after);
    }
}
