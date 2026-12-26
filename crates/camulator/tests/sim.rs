mod common;

use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Duration;

use camulator::cut::cut;
use camulator::geom::{SegmentId, Vec3};
use camulator::segment::Segment;
use camulator::sim::{run, Progress, ToolMap};
use camulator::tool::CutterShape;
use camulator::voxel::MATERIAL;

use common::{
    block, cancel_at_last_check, panic_of, recorder, straight, values, Limited, SlowReceiver,
    Threads,
};

/// Segment count and voxel size of the short and the long runs.
const FEW: (u32, f64) = (600, 0.4);
const THOUSANDS: (u32, f64) = (3000, 0.2);

fn tools() -> ToolMap {
    ToolMap::from([
        (1, CutterShape::Flat { diameter: 1.0 }),
        (2, CutterShape::Ball { diameter: 2.0 }),
        (3, CutterShape::Flat { diameter: 3.0 }),
    ])
}

fn segment(id: SegmentId, tool: u32, from: Vec3, to: Vec3) -> Segment {
    Segment { move_id: id, line: id + 10, tool, ..straight(id, from, to) }
}

/// Segments of 1 mm that cross each other many times, going deeper as they go,
/// with two tools.
fn many(count: u32) -> Vec<Segment> {
    let point = |i: u32| {
        let x = f64::from(i * 7 % 80) * 0.1;
        let y = f64::from(i * 11 % 50) * 0.1 - 2.5;
        [x, y, 2.0 - 3.0 * f64::from(i) / f64::from(count)]
    };
    (1..=count)
        .map(|i| {
            let from = point(i);
            let to = [from[0] + 0.6, from[1] + 0.8, from[2]];
            segment(i, 1 + i % 2, from, to)
        })
        .collect()
}

/// The grid after cutting one segment after another on this thread.
fn sequential(segments: &[Segment], voxel: f64) -> Vec<u32> {
    let grid = block(voxel);
    let tools = tools();
    for segment in segments {
        cut(&grid, segment, &tools[&segment.tool]);
    }
    values(&grid)
}

fn simulate(segments: &[Segment], workers: usize, voxel: f64) -> Vec<u32> {
    let grid = block(voxel);
    run(&grid, segments, &tools(), workers, &recorder()).expect("a simulation");
    values(&grid)
}

#[track_caller]
fn assert_same(got: &[u32], expected: &[u32], what: &str) {
    assert_eq!(got.len(), expected.len(), "{what}");
    let differing = got.iter().zip(expected).filter(|(a, b)| a != b).count();
    assert_eq!(differing, 0, "{what}: voxels differ");
}

// same result for any worker count

/// Each of the worker counts must give the grid of sequential cutting.
#[track_caller]
fn check_workers((count, voxel): (u32, f64), workers: &[usize]) {
    let segments = many(count);
    let expected = sequential(&segments, voxel);
    for &workers in workers {
        let got = simulate(&segments, workers, voxel);
        assert_same(&got, &expected, &format!("{workers} workers"));
    }
}

fn check_any_order((count, voxel): (u32, f64)) {
    let segments = many(count);
    let mut reversed = segments.clone();
    reversed.reverse();
    let got = simulate(&reversed, 4, voxel);
    assert_same(&got, &sequential(&segments, voxel), "reversed");
}

#[test]
fn any_number_of_workers_matches_sequential_cutting() {
    check_workers(FEW, &[1, 2, 8, 64]);
}

#[test]
#[ignore = "long"]
fn any_number_of_workers_matches_on_thousands_of_segments() {
    check_workers(THOUSANDS, &[1, 2, 8, 64]);
}

#[test]
fn segments_may_be_given_in_any_order() {
    check_any_order(FEW);
}

#[test]
#[ignore = "long"]
fn thousands_of_segments_may_be_given_in_any_order() {
    check_any_order(THOUSANDS);
}

#[test]
fn more_workers_than_segments_is_fine() {
    let segments = [segment(1, 1, [3.0, 0.0, 1.0], [4.0, 0.0, 1.0])];
    let got = simulate(&segments, 16, 0.2);
    assert_same(&got, &sequential(&segments, 0.2), "16 workers");
}

// tools

#[test]
fn each_segment_is_cut_with_its_own_tool() {
    let segments = [
        segment(1, 1, [2.0, 0.1, 3.0], [2.0, 0.1, 1.0]),
        segment(2, 3, [6.0, 0.1, 3.0], [6.0, 0.1, 1.0]),
    ];
    let grid = block(0.2);
    run(&grid, &segments, &tools(), 2, &recorder()).unwrap();
    // Voxel centers: x = 0.1 + 0.2 i, y = -2.9 + 0.2 j, z = -1.9 + 0.2 k.
    // At y = 1.3, 1.2 from the axis: outside radius 0.5, inside radius 1.5.
    assert_eq!(grid.get(10, 21, 17), MATERIAL);
    assert_eq!(grid.get(30, 21, 17), 2);
    assert_eq!(grid.get(10, 15, 17), 1);
}

#[test]
fn a_feed_segment_with_an_unknown_tool_is_an_error_naming_its_line() {
    for workers in [1, 8] {
        let mut segments = many(FEW.0);
        segments[345].tool = 9;
        let line = segments[345].line;
        let grid = block(FEW.1);
        let error = run(&grid, &segments, &tools(), workers, &recorder())
            .expect_err("tool 9 is not defined");
        assert_eq!(error.line, Some(line));
    }
}

#[test]
fn a_rapid_with_an_unknown_tool_is_skipped() {
    let feed = segment(1, 1, [2.0, 0.0, 1.0], [3.0, 0.0, 1.0]);
    let mut rapid = segment(2, 9, [5.0, 0.0, 1.0], [6.0, 0.0, 1.0]);
    rapid.rapid = true;
    let expected = sequential(std::slice::from_ref(&feed), 0.2);
    assert_same(&simulate(&[feed, rapid], 2, 0.2), &expected, "rapid skipped");
}

#[test]
fn a_rapid_with_a_known_tool_cuts() {
    let mut rapid = segment(1, 1, [3.0, 0.0, 1.0], [4.0, 0.0, 1.0]);
    rapid.rapid = true;
    assert!(simulate(&[rapid], 2, 0.2).contains(&1));
}

// cancel

#[test]
fn a_run_cancelled_from_the_start_is_an_error() {
    for workers in [1, 8] {
        let grid = block(FEW.1);
        let result = run(&grid, &many(FEW.0), &tools(), workers, &Limited::new(0));
        assert!(result.is_err(), "{workers} workers");
    }
}

#[test]
fn cancelling_during_a_run_stops_it_with_an_error() {
    for workers in [1, 4] {
        let segments = many(FEW.0);
        let grid = block(FEW.1);
        let result = run(&grid, &segments, &tools(), workers, &Limited::new(1));
        assert!(result.is_err(), "{workers} workers");
        let done = values(&grid) == sequential(&segments, FEW.1);
        assert!(!done, "{workers} workers: every segment was run");
    }
}

/// Says "cancelled" once, as a button that is read and cleared would.
struct CancelOnce(AtomicUsize);

impl Progress for CancelOnce {
    fn report(&self, _done: usize, _total: usize) {}

    fn cancelled(&self) -> bool {
        // The third check: the run is under way.
        self.0.fetch_add(1, Ordering::SeqCst) == 2
    }
}

#[test]
fn a_cancel_that_is_said_only_once_still_stops_the_run() {
    for workers in [1, 4] {
        let once = CancelOnce(AtomicUsize::new(0));
        let result = run(&block(FEW.1), &many(FEW.0), &tools(), workers, &once);
        assert!(result.is_err(), "{workers} workers");
    }
}

// threads

#[test]
fn no_more_threads_run_than_workers() {
    let threads = Threads::default();
    run(&block(FEW.1), &many(FEW.0), &tools(), 2, &threads).unwrap();
    let count = threads.0.into_inner().unwrap().len();
    assert!(count <= 2, "{count} threads");
}

// progress

#[test]
fn the_total_is_reported_exactly_once_and_last_and_never_exceeded() {
    let segments = many(FEW.0);
    let count = segments.len();
    let last = (count, count);
    for workers in [1, 8] {
        let progress = recorder();
        run(&block(FEW.1), &segments, &tools(), workers, &progress).unwrap();
        let seen = progress.seen.into_inner().unwrap();
        assert_eq!(seen.iter().filter(|&&r| r == last).count(), 1, "{workers} workers");
        assert_eq!(seen.last(), Some(&last), "{workers} workers");
        for (done, total) in seen {
            assert_eq!(total, count, "{workers} workers");
            assert!(done <= total, "{workers} workers: {done} of {total}");
        }
    }
}

#[test]
fn progress_total_includes_skipped_rapids() {
    let mut rapid = segment(1, 9, [5.0, 0.0, 1.0], [6.0, 0.0, 1.0]);
    rapid.rapid = true;
    let progress = recorder();
    run(&block(0.2), &[rapid], &tools(), 1, &progress).unwrap();
    // Once: not also as the last item is done.
    assert_eq!(progress.seen.into_inner().unwrap(), [(1, 1)]);
}

// nothing to do, no workers

#[test]
fn zero_workers_runs_like_one() {
    check_workers(FEW, &[0]);
}

#[test]
fn no_segments_succeeds_and_reports_0_of_0() {
    for workers in [0, 1, 8] {
        let progress = recorder();
        let grid = block(0.2);
        run(&grid, &[], &tools(), workers, &progress).unwrap();
        assert!(values(&grid).iter().all(|&v| v == MATERIAL));
        assert_eq!(progress.seen.into_inner().unwrap().last(), Some(&(0, 0)));
    }
}

// workers: reports, cancel, panics

#[test]
fn done_never_goes_down_with_many_workers() {
    let segments = many(800);
    let progress = SlowReceiver::new(Duration::from_micros(500));
    run(&block(FEW.1), &segments, &tools(), 4, &progress).unwrap();
    let seen = progress.seen.into_inner().unwrap();
    assert!(seen.windows(2).all(|w| w[0].0 <= w[1].0), "{seen:?}");
}

#[test]
fn a_run_cancelled_at_the_last_moment_never_reports_the_total() {
    let segments = many(FEW.0);
    let last = (segments.len(), segments.len());
    for workers in [1, 8] {
        let seen = cancel_at_last_check(|progress| {
            run(&block(FEW.1), &segments, &tools(), workers, progress)
        });
        assert!(!seen.contains(&last), "{workers} workers");
    }
}

#[test]
fn of_several_unknown_tools_the_earliest_in_the_program_is_named() {
    let mut segments = many(FEW.0);
    segments[123].tool = 9;
    segments[456].tool = 8;
    let line = segments[123].line;
    segments.reverse();
    let error = run(&block(FEW.1), &segments, &tools(), 8, &recorder())
        .expect_err("tools 8 and 9 are not defined");
    assert_eq!(error.line, Some(line));
}

fn run_with(progress: &dyn Progress) {
    let _ = run(&block(FEW.1), &many(64), &tools(), 4, progress);
}

#[test]
fn a_panic_in_report_on_a_worker_reaches_the_caller() {
    assert_eq!(panic_of(true, run_with), "boom in report");
}

#[test]
fn a_panic_in_cancelled_on_a_worker_reaches_the_caller() {
    assert_eq!(panic_of(false, run_with), "boom in cancelled");
}
