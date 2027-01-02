mod common;

use std::collections::{BTreeMap, BTreeSet};
use std::time::Duration;

use camulator::analysis::{
    highest_loads, histogram, lines_in_range, rapid_cut_lines, totals, Analysis, Bin, Class,
    SegmentResult, Settings, Tally, Totals,
};
use camulator::geom::{LineId, SegmentId, Vec3};
use camulator::segment::Segment;
use camulator::sim::{Progress, ToolMap};
use camulator::stock::StockShape;
use camulator::tool::CutterShape;
use camulator::voxel::{create_layers, VoxelGrid, MATERIAL, NEVER};

use common::{
    cancel_at_last_check, center, centerline_grid, centerline_stock, every_voxel, panic_of,
    recorder, straight, Limited, SlowReceiver, Threads, EPS,
};

// Most tests cut the voxels directly, as sim would have. A feed segment that
// owns no voxel can only be classified with cut::touches; the tests that have
// one are marked "needs cut::touches".

/// Side of a voxel, and the margin of one voxel.
const VOXEL: f64 = 0.5;
/// 0.5^3 mm3
const CUBE: f64 = 0.125;

/// X 0..8, Y -3..3, Z -2..2 in 16 x 12 x 8 voxels. Voxel centers are at
/// odd multiples of 0.25.
fn block() -> VoxelGrid {
    common::block(VOXEL)
}

/// Cut every voxel whose center satisfies `inside`.
fn mill(grid: &VoxelGrid, by: SegmentId, inside: impl Fn(Vec3) -> bool) {
    for v in every_voxel(grid) {
        if inside(center(grid, v)) {
            grid.cut(v[0], v[1], v[2], by);
        }
    }
}

/// Cut `count` voxels that are still material.
fn cut_some(grid: &VoxelGrid, by: SegmentId, count: usize) {
    let mut left = count;
    for [x, y, z] in every_voxel(grid) {
        if left > 0 && grid.get(x, y, z) == MATERIAL {
            grid.cut(x, y, z, by);
            left -= 1;
        }
    }
    assert_eq!(left, 0, "the grid ran out of material");
}

/// A straight feed move with the cutter upright, on line id - 1.
fn feed(id: SegmentId, tool: u32, from: Vec3, to: Vec3) -> Segment {
    Segment { move_id: id - 1, line: id - 1, tool, ..straight(id, from, to) }
}

/// A feed segment for tests where only the voxels and the time matter.
fn some_feed(id: SegmentId) -> Segment {
    feed(id, 1, [0.0, 0.0, 0.0], [1.0, 0.0, 0.0])
}

fn some_rapid(id: SegmentId) -> Segment {
    Segment { rapid: true, ..some_feed(id) }
}

/// Along the whole stock in X, running out at both ends.
fn along_x(id: SegmentId, tool: u32, y: f64, z: f64) -> Segment {
    feed(id, tool, [-6.0, y, z], [14.0, y, z])
}

/// The analysis of a whole grid at once.
fn analyze(
    grid: &VoxelGrid,
    segments: &[Segment],
    tools: &ToolMap,
    settings: &Settings,
    progress: &dyn Progress,
) -> camulator::geom::Result<Analysis> {
    let mut tally = Tally::new(segments.len());
    tally.add(grid, 0..grid.dims()[0], segments, tools, settings, progress)?;
    Ok(tally.finish(segments, grid.size()))
}

/// T1, T2, T3, T4: flat cutters 2, 8, 4 and 1 mm across. T5: 2.2 mm.
fn tools() -> ToolMap {
    [(1, 2.0), (2, 8.0), (3, 4.0), (4, 1.0), (5, 2.2)]
        .into_iter()
        .map(|(number, diameter)| (number, CutterShape::Flat { diameter }))
        .collect()
}

fn analyze_with(
    g: &VoxelGrid,
    segments: &[Segment],
    workers: usize,
    progress: &dyn Progress,
) -> camulator::geom::Result<Analysis> {
    let settings = Settings { air_margin: VOXEL, workers };
    analyze(g, segments, &tools(), &settings, progress)
}

/// One worker, with the given margin.
fn run(grid: &VoxelGrid, segments: &[Segment], air_margin: f64) -> Analysis {
    let settings = Settings { air_margin, workers: 1 };
    analyze(grid, segments, &tools(), &settings, &recorder()).expect("an analysis")
}

fn classes(analysis: &Analysis) -> Vec<Class> {
    analysis.results.iter().map(|r| r.class).collect()
}

#[track_caller]
fn assert_close(got: f64, expected: f64) {
    assert!((got - expected).abs() < EPS, "got {got}, expected {expected}");
}

// volume and load

#[test]
fn volume_is_the_owned_voxels_times_the_voxel_volume() {
    let g = block();
    cut_some(&g, 1, 8);
    let a = run(&g, &[some_feed(1)], VOXEL);
    // 8 * 0.125
    assert_close(a.results[0].volume, 1.0);
}

#[test]
fn load_is_the_volume_over_the_segments_minutes() {
    let g = block();
    cut_some(&g, 1, 8);
    let segment = Segment { minutes: 0.02, ..some_feed(1) };
    let a = run(&g, &[segment], VOXEL);
    // 1 mm3 / 0.02 min
    assert_close(a.results[0].load, 50.0);
}

#[test]
fn a_voxel_counts_only_for_the_segment_that_cut_it_first() {
    let g = block();
    cut_some(&g, 1, 8);
    cut_some(&g, 2, 8);
    // Segment 2 also sweeps through segment 1's voxels.
    for [x, y, z] in every_voxel(&g) {
        if g.get(x, y, z) == 1 {
            g.cut(x, y, z, 2);
        }
    }
    let a = run(&g, &[some_feed(1), some_feed(2)], VOXEL);
    assert_close(a.results[0].volume, 8.0 * CUBE);
    assert_close(a.results[1].volume, 8.0 * CUBE);
}

#[test]
fn volumes_add_up_to_all_the_material_removed() {
    // A cylinder, so that some voxels were never material.
    let g = centerline_grid(StockShape::Cylinder { length: 4.0, diameter: 4.0 }, VOXEL);
    let material = every_voxel(&g)
        .iter()
        .filter(|&&[x, y, z]| g.get(x, y, z) != NEVER)
        .count();
    mill(&g, 3, |c| c[0] < 1.0);
    mill(&g, 2, |c| c[1] > 0.0);
    mill(&g, 1, |c| c[2] > 0.0);
    mill(&g, 4, |_| true);
    let segments = [some_feed(1), some_feed(2), some_rapid(3), some_feed(4)];
    let a = run(&g, &segments, VOXEL);
    let total: f64 = a.results.iter().map(|r| r.volume).sum();
    assert_close(total, material as f64 * CUBE);
}

#[test]
fn a_zero_minute_segment_has_no_load() {
    let g = block();
    cut_some(&g, 1, 8);
    let segments = [
        Segment { minutes: 0.0, ..some_feed(1) },
        Segment { minutes: 0.0, ..some_rapid(2) },
    ];
    let a = run(&g, &segments, VOXEL);
    for r in &a.results {
        assert_eq!(r.load, 0.0);
    }
    assert_close(a.results[0].volume, 1.0);
}

// classes

#[test]
fn a_feed_segment_that_cut_a_voxel_first_is_cutting() {
    let g = block();
    cut_some(&g, 1, 1);
    let a = run(&g, &[some_feed(1)], VOXEL);
    assert_eq!(classes(&a), [Class::Cutting]);
}

// needs cut::touches
#[test]
fn a_pass_far_above_the_stock_is_air() {
    let g = block();
    let a = run(&g, &[along_x(1, 1, 0.0, 5.0)], VOXEL);
    assert_eq!(a.results, [SegmentResult { class: Class::Air, volume: 0.0, load: 0.0 }]);
}

// needs cut::touches
#[test]
fn a_repeated_pass_in_open_space_is_air() {
    let g = block();
    // 8 mm across and below the stock: the first pass leaves nothing.
    mill(&g, 1, |_| true);
    let passes = [along_x(1, 2, 0.0, -3.0), along_x(2, 2, 0.0, -3.0)];
    let a = run(&g, &passes, VOXEL);
    assert_eq!(classes(&a), [Class::Cutting, Class::Air]);
}

// needs cut::touches
#[test]
fn a_pass_well_inside_a_cleared_slot_is_air() {
    let g = block();
    // A 4 mm slot with its floor at Z0.
    mill(&g, 1, |c| c[1].abs() < 2.0 && c[2] > 0.0);
    // 1 mm cutter, 1 mm above the floor. Nearest wall center at |y| = 2.25.
    let segments = [along_x(1, 3, 0.0, 0.0), along_x(2, 4, 0.0, 1.0)];
    let a = run(&g, &segments, VOXEL);
    assert_eq!(classes(&a), [Class::Cutting, Class::Air]);
}

/// A 2 mm slot with its floor at Z0, cut by segment 1 with T1. The walls'
/// voxel centers are at |y| = 1.25 and the floor's at z = -0.25.
fn slot() -> VoxelGrid {
    let g = block();
    mill(&g, 1, |c| c[1].abs() < 1.0 && c[2] > 0.0);
    g
}

/// Twice along the middle of the slot with T1, on its floor.
fn same_pass_twice() -> [Segment; 2] {
    [along_x(1, 1, 0.0, 0.0), along_x(2, 1, 0.0, 0.0)]
}

// needs cut::touches
#[test]
fn a_repeated_pass_beside_a_wall_is_contact() {
    let g = slot();
    let a = run(&g, &same_pass_twice(), VOXEL);
    assert_eq!(classes(&a), [Class::Cutting, Class::Contact]);
    assert_eq!(a.results[1].volume, 0.0);
    assert_eq!(a.results[1].load, 0.0);
}

// needs cut::touches
#[test]
fn a_repeated_pass_farther_from_a_wall_than_the_margin_is_air() {
    for (name, margin) in [
        ("margin 0", 0.0),
        // The margin is in mm: the nearest material is 0.25 mm away, more than 0.1.
        ("margin 0.1 mm", 0.1),
    ] {
        let a = run(&slot(), &same_pass_twice(), margin);
        assert_eq!(classes(&a), [Class::Cutting, Class::Air], "{name}");
    }
}

// needs cut::touches
#[test]
fn a_finishing_pass_thinner_than_a_voxel_is_not_air() {
    let g = slot();
    // 0.1 mm off each wall and off the floor: no voxel center is reached.
    let passes = [along_x(1, 1, 0.0, 0.0), along_x(2, 5, 0.0, -0.1)];
    let a = run(&g, &passes, VOXEL);
    assert_eq!(classes(&a), [Class::Cutting, Class::Contact]);
}

// needs cut::touches
#[test]
fn material_removed_later_still_counts_for_contact() {
    let g = block();
    // Segment 1 passes 0.35 mm over the top voxel centers, then segment 2
    // removes everything.
    mill(&g, 2, |_| true);
    let segments = [along_x(1, 1, 0.0, 2.1), along_x(2, 2, 0.0, -3.0)];
    let a = run(&g, &segments, VOXEL);
    assert_eq!(classes(&a), [Class::Contact, Class::Cutting]);
}

// G0

#[test]
fn a_g0_that_cut_a_voxel_first_is_cutting_with_volume_but_no_load() {
    let g = block();
    cut_some(&g, 1, 8);
    let a = run(&g, &[some_rapid(1)], VOXEL);
    assert_eq!(a.results, [SegmentResult { class: Class::Cutting, volume: 1.0, load: 0.0 }]);
}

#[test]
fn a_g0_that_cut_nothing_is_air_whatever_the_margin() {
    let g = slot();
    // Along the walls of the slot, where a feed would be Contact.
    let segments = [some_feed(1), Segment { rapid: true, ..along_x(2, 1, 0.0, 0.0) }];
    let a = run(&g, &segments, 10.0);
    assert_eq!(a.results[1], SegmentResult { class: Class::Air, volume: 0.0, load: 0.0 });
}

#[test]
fn rapid_cuts_lists_the_g0_segments_that_cut_in_order() {
    let g = block();
    for id in [1, 2, 3, 5] {
        cut_some(&g, id, 1);
    }
    let segments =
        [some_feed(1), some_rapid(2), some_feed(3), some_rapid(4), some_rapid(5)];
    let a = run(&g, &segments, VOXEL);
    assert_eq!(a.rapid_cuts, [2, 5]);
}

// order, workers, cancel

#[test]
fn results_are_in_segment_order() {
    let g = block();
    let segments: Vec<_> = (1..=20).map(some_feed).collect();
    for id in 1..=20 {
        cut_some(&g, id, id as usize);
    }
    let a = analyze_with(&g, &segments, 4, &recorder()).unwrap();
    assert_eq!(a.results.len(), 20);
    for (i, r) in a.results.iter().enumerate() {
        assert_close(r.volume, (i + 1) as f64 * CUBE);
    }
}

#[test]
fn one_and_many_workers_give_the_same_analysis() {
    let g = block();
    let segments: Vec<_> = (1..=50)
        .map(|id| if id % 7 == 0 { some_rapid(id) } else { some_feed(id) })
        .collect();
    for id in 1..=50 {
        cut_some(&g, id, 1 + id as usize % 5);
    }
    let with = |workers| analyze_with(&g, &segments, workers, &recorder()).unwrap();
    let one = with(1);
    for workers in [2, 8, 64] {
        assert_eq!(with(workers), one, "{workers} workers");
    }
}

#[test]
fn no_segments_give_an_empty_analysis() {
    let a = run(&block(), &[], VOXEL);
    assert_eq!(a, Analysis { results: vec![], rapid_cuts: vec![], past_ends: vec![] });
}

#[test]
fn cancelling_returns_an_error() {
    let (g, segments) = owners(10);
    for workers in [1, 4] {
        let result = analyze_with(&g, &segments, workers, &Limited::new(0));
        assert!(result.is_err(), "{workers} workers");
    }
}

// unmapped tools; feed segments are the caller's to check

#[test]
fn a_g0_with_an_unmapped_tool_is_air() {
    let segment = Segment { tool: 0, ..some_rapid(1) };
    let a = run(&block(), &[segment], VOXEL);
    assert_eq!(a.results, [SegmentResult { class: Class::Air, volume: 0.0, load: 0.0 }]);
    assert!(a.rapid_cuts.is_empty());
}

// histogram and lines_in_range, on analyses written by hand

/// A segment's line, class, load, minutes and whether it is a G0.
type Row = (LineId, Class, f64, f64, bool);

fn cutting(line: LineId, load: f64, minutes: f64) -> Row {
    (line, Class::Cutting, load, minutes, false)
}

fn made(rows: &[Row]) -> (Analysis, Vec<Segment>) {
    let mut analysis = Analysis { results: vec![], rapid_cuts: vec![], past_ends: vec![] };
    let mut segments = vec![];
    for (&(line, class, load, minutes, is_rapid), id) in rows.iter().zip(1..) {
        // A cutting G0 has a volume but no load.
        let volume = match class {
            Class::Cutting if is_rapid => 1.0,
            _ => load * minutes,
        };
        analysis.results.push(SegmentResult { class, volume, load });
        if is_rapid && class == Class::Cutting {
            analysis.rapid_cuts.push(id);
        }
        segments.push(Segment { line, minutes, rapid: is_rapid, ..some_feed(id) });
    }
    (analysis, segments)
}

/// Loads 10 and 20 are in the lower half of 0..100, 90 and 100 in the upper.
fn four_loads() -> (Analysis, Vec<Segment>) {
    made(&[
        cutting(0, 10.0, 1.0),
        cutting(1, 90.0, 2.0),
        cutting(2, 20.0, 4.0),
        cutting(3, 100.0, 8.0),
    ])
}

fn total(bins: &[Bin]) -> f64 {
    bins.iter().map(|b| b.minutes).sum()
}

#[test]
fn histogram_is_weighted_by_time() {
    let (a, s) = four_loads();
    let bins = histogram(&a, &s, 1, 2);
    assert_eq!(bins.len(), 2);
    // 1 + 4 and 2 + 8
    assert_close(bins[0].minutes, 5.0);
    assert_close(bins[1].minutes, 10.0);
}

#[test]
fn histogram_counts_only_cutting_feed_segments() {
    let (a, s) = made(&[
        cutting(0, 50.0, 1.0),
        (1, Class::Contact, 0.0, 2.0, false),
        (2, Class::Air, 0.0, 4.0, false),
        (3, Class::Cutting, 0.0, 8.0, true),
        (4, Class::Air, 0.0, 16.0, true),
    ]);
    assert_close(total(&histogram(&a, &s, 1, 4)), 1.0);
}

#[test]
fn histogram_bins_are_equal_contiguous_and_cover_the_range() {
    let (a, s) = four_loads();
    let bins = histogram(&a, &s, 1, 7);
    assert_eq!(bins.len(), 7);
    assert_eq!(bins[0].from, 0.0);
    assert_close(bins[6].to, 100.0);
    let width = bins[0].to - bins[0].from;
    assert!(width > 0.0);
    for bin in &bins {
        assert_close(bin.to - bin.from, width);
    }
    for pair in bins.windows(2) {
        assert_close(pair[1].from, pair[0].to);
    }
}

#[test]
fn histogram_puts_the_highest_load_in_the_last_bin() {
    let (a, s) = made(&[cutting(0, 1.0, 1.0), cutting(1, 100.0, 2.0)]);
    let bins = histogram(&a, &s, 1, 10);
    assert_close(bins[9].minutes, 2.0);
}

#[test]
fn histogram_ends_at_the_highest_load_also_when_that_is_below_1() {
    // A light finishing pass removes less than 1 mm3 a minute.
    let (a, s) = made(&[cutting(0, 0.125, 1.0), cutting(1, 0.5, 2.0)]);
    let bins = histogram(&a, &s, 1, 2);
    assert_eq!(bins[1].to, 0.5);
    assert_close(bins[0].minutes, 1.0);
    assert_close(bins[1].minutes, 2.0);
}

#[test]
fn histogram_keeps_the_total_minutes() {
    let rows: Vec<Row> =
        (0..100).map(|i| cutting(i, 0.1 + 0.7 * f64::from(i), 0.001 * f64::from(i + 1))).collect();
    let (a, s) = made(&rows);
    for n in [1, 3, 17, 1000] {
        let bins = histogram(&a, &s, 1, n);
        assert_eq!(bins.len(), n);
        // 0.001 * (1 + 2 + ... + 100)
        assert_close(total(&bins), 5.05);
    }
}

#[test]
fn histogram_without_any_cutting_is_empty() {
    let (a, s) = made(&[(0, Class::Air, 0.0, 1.0, false), (1, Class::Contact, 0.0, 1.0, false)]);
    assert!(histogram(&a, &s, 1, 4).is_empty());
    let (a, s) = made(&[]);
    assert!(histogram(&a, &s, 1, 4).is_empty());
}

#[test]
fn histogram_of_equal_loads_has_them_all_in_the_last_bin() {
    let (a, s) = made(&[cutting(0, 40.0, 1.0), cutting(1, 40.0, 2.0)]);
    let bins = histogram(&a, &s, 1, 5);
    let last = bins.last().expect("a bin");
    assert_close(last.minutes, 3.0);
    assert_close(total(&bins), 3.0);
    assert!(last.from <= 40.0 && last.to >= 40.0, "{last:?}");
    for bin in &bins {
        assert!(bin.from.is_finite() && bin.to.is_finite(), "{bin:?}");
    }
}

#[test]
fn histogram_with_0_bins_is_empty() {
    let (a, s) = four_loads();
    assert!(histogram(&a, &s, 1, 0).is_empty());
}

#[test]
fn the_highest_loads_are_those_of_the_cutting_feeds() {
    let (a, s) = four_loads();
    assert_eq!(highest_loads(&a, &s), BTreeMap::from([(1, 100.0)]));
    let (a, s) = made(&[(0, Class::Cutting, 50.0, 1.0, true), (1, Class::Air, 0.0, 1.0, false)]);
    assert!(highest_loads(&a, &s).is_empty());
    let (a, s) = made(&[]);
    assert!(highest_loads(&a, &s).is_empty());
}

/// Tool 1 cuts 10 and 20, tool 2 1000 and 4000. Line 2 has a segment of each,
/// and tool 3 only moves through air.
fn two_tools() -> (Analysis, Vec<Segment>) {
    let (a, mut s) = made(&[
        cutting(0, 10.0, 1.0),
        cutting(2, 20.0, 2.0),
        cutting(2, 1000.0, 4.0),
        cutting(3, 4000.0, 8.0),
        (4, Class::Air, 0.0, 16.0, false),
    ]);
    for (segment, tool) in s.iter_mut().zip([1, 1, 2, 2, 3]) {
        segment.tool = tool;
    }
    (a, s)
}

#[test]
fn each_tool_has_its_own_bins_and_scale() {
    let (a, s) = two_tools();
    assert_eq!(highest_loads(&a, &s), BTreeMap::from([(1, 20.0), (2, 4000.0)]));
    for (tool, highest, minutes) in [(1, 20.0, [0.0, 3.0]), (2, 4000.0, [4.0, 8.0])] {
        let bins = histogram(&a, &s, tool, 2);
        assert_eq!(bins[1].to, highest, "T{tool}");
        assert_close(bins[0].minutes, minutes[0]);
        assert_close(bins[1].minutes, minutes[1]);
    }
    assert!(histogram(&a, &s, 3, 2).is_empty());
    assert!(histogram(&a, &s, 9, 2).is_empty());
}

#[test]
fn lines_in_range_are_those_of_one_tool() {
    let (a, s) = two_tools();
    assert_eq!(lines_in_range(&a, &s, 1, 0.0, 5000.0), [(2, 20.0), (0, 10.0)]);
    assert_eq!(lines_in_range(&a, &s, 2, 0.0, 5000.0), [(3, 4000.0), (2, 1000.0)]);
    assert!(lines_in_range(&a, &s, 1, 100.0, 5000.0).is_empty());
    assert!(lines_in_range(&a, &s, 9, 0.0, 5000.0).is_empty());
}

#[test]
fn lines_are_listed_highest_load_first() {
    let (a, s) = four_loads();
    assert_eq!(
        lines_in_range(&a, &s, 1, 0.0, 1000.0),
        [(3, 100.0), (1, 90.0), (2, 20.0), (0, 10.0)]
    );
}

#[test]
fn lines_in_range_includes_both_ends() {
    let (a, s) = four_loads();
    assert_eq!(lines_in_range(&a, &s, 1, 20.0, 90.0), [(1, 90.0), (2, 20.0)]);
}

#[test]
fn a_line_is_listed_once_with_its_highest_load_inside_the_range() {
    let (a, s) = made(&[
        cutting(5, 10.0, 1.0),
        cutting(5, 50.0, 1.0),
        cutting(5, 90.0, 1.0),
        cutting(6, 30.0, 1.0),
    ]);
    assert_eq!(lines_in_range(&a, &s, 1, 0.0, 60.0), [(5, 50.0), (6, 30.0)]);
}

#[test]
fn lines_in_range_lists_only_cutting_feed_segments() {
    let (a, s) = made(&[
        (0, Class::Contact, 0.0, 1.0, false),
        (1, Class::Air, 0.0, 1.0, false),
        (2, Class::Cutting, 0.0, 1.0, true),
        cutting(3, 5.0, 1.0),
    ]);
    assert_eq!(lines_in_range(&a, &s, 1, 0.0, 10.0), [(3, 5.0)]);
}

#[test]
fn lines_in_an_empty_part_of_the_range_are_none() {
    let (a, s) = four_loads();
    assert!(lines_in_range(&a, &s, 1, 30.0, 80.0).is_empty());
}

#[test]
fn every_line_in_a_histogram_bin_can_be_listed() {
    let (a, s) = four_loads();
    let upper = histogram(&a, &s, 1, 2)[1];
    let lines: BTreeSet<LineId> =
        lines_in_range(&a, &s, 1, upper.from, upper.to).into_iter().map(|(line, _)| line).collect();
    assert_eq!(lines, BTreeSet::from([1, 3]));
}

// workers: reports, cancel, panics

/// `count` feed segments that each own a voxel, so none needs cut::touches.
fn owners(count: u32) -> (VoxelGrid, Vec<Segment>) {
    let g = block();
    for id in 1..=count {
        cut_some(&g, id, 1);
    }
    (g, (1..=count).map(some_feed).collect())
}

#[test]
fn done_never_goes_down_with_many_workers() {
    let (g, segments) = owners(800);
    let progress = SlowReceiver::new(Duration::from_micros(300));
    analyze_with(&g, &segments, 4, &progress).unwrap();
    let seen = progress.seen.into_inner().unwrap();
    assert!(seen.windows(2).all(|w| w[0].0 <= w[1].0), "{seen:?}");
}

#[test]
fn the_total_is_reported_exactly_once_and_last() {
    let (g, segments) = owners(640);
    for workers in [1, 8] {
        let progress = recorder();
        analyze_with(&g, &segments, workers, &progress).unwrap();
        let seen = progress.seen.into_inner().unwrap();
        assert_eq!(seen.iter().filter(|&&r| r == (640, 640)).count(), 1, "{workers} workers");
        assert_eq!(seen.last(), Some(&(640, 640)), "{workers} workers");
    }
}

#[test]
fn an_analysis_cancelled_at_the_last_moment_never_reports_the_total() {
    let (g, segments) = owners(640);
    for workers in [1, 8] {
        let seen = cancel_at_last_check(|progress| {
            analyze_with(&g, &segments, workers, progress).map(drop)
        });
        assert!(!seen.contains(&(640, 640)), "{workers} workers");
    }
}

#[test]
fn no_more_threads_run_than_workers() {
    // 16 layers of voxels, and as many segments.
    let (g, segments) = owners(16);
    let threads = Threads::default();
    analyze_with(&g, &segments, 2, &threads).unwrap();
    let count = threads.0.into_inner().unwrap().len();
    // The caller, and one more for each of the two passes over the data.
    assert!(count <= 3, "{count} threads");
}

/// A grid of 8 voxels in a row, so that few checks come before the segments.
fn run_with(progress: &dyn Progress) {
    let g = centerline_grid(StockShape::Box { x: 4.0, y: 0.5, z: 0.5 }, VOXEL);
    for id in 1..=8 {
        cut_some(&g, id, 1);
    }
    // 64 segments, of which the first 8 own a voxel; rapids need no touches.
    let segments: Vec<_> =
        (1..=64).map(|id| if id <= 8 { some_feed(id) } else { some_rapid(id) }).collect();
    let _ = analyze_with(&g, &segments, 4, progress);
}

#[test]
fn a_panic_in_report_on_a_worker_reaches_the_caller() {
    assert_eq!(panic_of(true, run_with), "boom in report");
}

#[test]
fn a_panic_in_cancelled_on_a_worker_reaches_the_caller() {
    assert_eq!(panic_of(false, run_with), "boom in cancelled");
}

// totals and rapid_cut_lines

fn result(class: Class, volume: f64) -> SegmentResult {
    SegmentResult { class, volume, load: 0.0 }
}

#[test]
fn totals_split_the_minutes_by_class_with_g0_apart() {
    let timed = |segment: Segment, minutes| Segment { minutes, ..segment };
    let segments = [
        timed(some_feed(1), 1.0),
        timed(some_feed(2), 2.0),
        timed(some_feed(3), 4.0),
        timed(some_feed(4), 8.0),
        // Cutting and air G0: both only G0 time.
        timed(some_rapid(5), 16.0),
        timed(some_rapid(6), 32.0),
    ];
    let results = vec![
        result(Class::Cutting, 0.5),
        result(Class::Contact, 0.0),
        result(Class::Air, 0.0),
        result(Class::Cutting, 0.25),
        result(Class::Cutting, 2.0),
        result(Class::Air, 0.0),
    ];
    let got = totals(&Analysis { results, rapid_cuts: vec![5], past_ends: vec![] }, &segments);
    let expected = Totals {
        rapid_minutes: 48.0,
        cutting_minutes: 9.0,
        contact_minutes: 2.0,
        air_minutes: 4.0,
        volume: 2.75,
    };
    assert_eq!(got, expected);
    assert_eq!(got.minutes(), 63.0);
}

#[test]
fn rapid_cut_lines_are_ascending_and_each_once() {
    let on = |id, line| Segment { line, ..some_rapid(id) };
    let segments = [on(1, 7), on(2, 3), on(3, 3), on(4, 5)];
    let analysis = Analysis { results: vec![], rapid_cuts: vec![1, 2, 3], past_ends: vec![] };
    assert_eq!(rapid_cut_lines(&analysis, &segments), [3, 7]);
}

// slabs

#[test]
fn a_tally_over_slabs_finds_what_one_grid_does() {
    // 16 layers. Segment 1 owns voxels in the first and the last, 2 is a G0
    // that cuts, 3 and 4 only touch material, 5 is in air.
    let segments = [
        some_feed(1),
        some_rapid(2),
        feed(3, 1, [1.25, 0.0, 2.0], [1.25, 0.5, 2.0]),
        feed(4, 1, [7.75, 0.0, 2.0], [7.75, 0.5, 2.0]),
        feed(5, 1, [3.0, 0.0, 9.0], [4.0, 0.0, 9.0]),
    ];
    let tools = ToolMap::from([(1, CutterShape::Flat { diameter: 1.0 })]);
    let settings = Settings { air_margin: VOXEL, workers: 2 };
    let cut = |grid: &VoxelGrid, first: usize| {
        for (x, by) in [(0, 1), (15, 1), (7, 2), (8, 2)] {
            if (first..first + grid.dims()[0]).contains(&x) {
                grid.cut(x - first, 0, 0, by);
            }
        }
    };
    let whole = block();
    cut(&whole, 0);
    let want = analyze(&whole, &segments, &tools, &settings, &recorder()).unwrap();
    use Class::{Air, Contact, Cutting};
    assert_eq!(classes(&want), [Cutting, Cutting, Contact, Contact, Air]);

    let stock = centerline_stock(StockShape::Box { x: 8.0, y: 6.0, z: 4.0 });
    for layers in [1, 3, 16] {
        let mut tally = Tally::new(segments.len());
        for start in (0..16).step_by(layers) {
            let slab = create_layers(&stock, VOXEL, start..16.min(start + layers)).unwrap();
            cut(&slab, start);
            let all = 0..slab.dims()[0];
            tally.add(&slab, all, &segments, &tools, &settings, &recorder()).unwrap();
        }
        assert_eq!(tally.finish(&segments, VOXEL), want, "{layers} layers");
    }
}
