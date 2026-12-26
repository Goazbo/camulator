use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;
use std::thread::ThreadId;
use std::time::Duration;

use camulator::cut::cut;
use camulator::geom::{Pose, SegmentId, Vec3};
use camulator::segment::{Path, Segment};
use camulator::sim::{run, Progress, ToolMap};
use camulator::stock::{Stock, StockShape, ZZero};
use camulator::tool::CutterShape;
use camulator::voxel::{create, VoxelGrid, MATERIAL};

/// Segment count and voxel size of the short and the long runs.
const FEW: (u32, f64) = (600, 0.4);
const THOUSANDS: (u32, f64) = (3000, 0.2);

/// X 0..8, Y -3..3, Z -2..2.
fn block(voxel: f64) -> Box<dyn VoxelGrid> {
    let stock = Stock {
        shape: StockShape::Box { x: 8.0, y: 6.0, z: 4.0 },
        z_zero: ZZero::Centerline,
        xy_zero: [0.0, 0.0],
    };
    create(&stock, voxel).expect("a small grid")
}

fn tools() -> ToolMap {
    ToolMap::from([
        (1, CutterShape::Flat { diameter: 1.0 }),
        (2, CutterShape::Ball { diameter: 2.0 }),
        (3, CutterShape::Flat { diameter: 3.0 }),
    ])
}

fn segment(id: SegmentId, tool: u32, from: Vec3, to: Vec3) -> Segment {
    let pose = |tip| Pose { tip, axis: [0.0, 0.0, 1.0] };
    Segment {
        id,
        move_id: id,
        line: id + 10,
        t0: 0.0,
        t1: 1.0,
        start: [0.0; 6],
        end: [0.0; 6],
        path: Path::Straight { start: pose(from), end: pose(to) },
        rapid: false,
        tool,
        length: (0..3).map(|i| (to[i] - from[i]).powi(2)).sum::<f64>().sqrt(),
        minutes: 0.01,
    }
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

fn values(grid: &dyn VoxelGrid) -> Vec<u32> {
    let [nx, ny, nz] = grid.dims();
    let mut values = Vec::with_capacity(nx * ny * nz);
    for x in 0..nx {
        for y in 0..ny {
            for z in 0..nz {
                values.push(grid.get(x, y, z));
            }
        }
    }
    values
}

/// The grid after cutting one segment after another on this thread.
fn sequential(segments: &[Segment], voxel: f64) -> Vec<u32> {
    let grid = block(voxel);
    let tools = tools();
    for segment in segments {
        cut(grid.as_ref(), segment, &tools[&segment.tool]);
    }
    values(grid.as_ref())
}

#[derive(Default)]
struct Recorder(Mutex<Vec<(usize, usize)>>);

impl Progress for Recorder {
    fn report(&self, done: usize, total: usize) {
        self.0.lock().unwrap().push((done, total));
    }

    fn cancelled(&self) -> bool {
        false
    }
}

/// Says "cancelled" from the call after the first `allowed` ones.
struct CancelAfter {
    allowed: usize,
    calls: AtomicUsize,
}

impl Progress for CancelAfter {
    fn report(&self, _done: usize, _total: usize) {}

    fn cancelled(&self) -> bool {
        self.calls.fetch_add(1, Ordering::SeqCst) >= self.allowed
    }
}

fn simulate(segments: &[Segment], workers: usize, voxel: f64) -> Vec<u32> {
    let grid = block(voxel);
    run(grid.as_ref(), segments, &tools(), workers, &Recorder::default()).expect("a simulation");
    values(grid.as_ref())
}

#[track_caller]
fn assert_same(got: &[u32], expected: &[u32]) {
    assert_eq!(got.len(), expected.len());
    let differing = got.iter().zip(expected).filter(|(a, b)| a != b).count();
    assert_eq!(differing, 0, "voxels differ");
}

// same result for any worker count

/// Each of the worker counts must give the grid of sequential cutting.
#[track_caller]
fn check_workers((count, voxel): (u32, f64), workers: &[usize]) {
    let segments = many(count);
    let expected = sequential(&segments, voxel);
    for &workers in workers {
        assert_same(&simulate(&segments, workers, voxel), &expected);
    }
}

fn check_any_order((count, voxel): (u32, f64)) {
    let segments = many(count);
    let mut reversed = segments.clone();
    reversed.reverse();
    assert_same(&simulate(&reversed, 4, voxel), &sequential(&segments, voxel));
}

#[test]
fn one_worker_matches_sequential_cutting() {
    check_workers(FEW, &[1]);
}

#[test]
fn two_workers_match_sequential_cutting() {
    check_workers(FEW, &[2]);
}

#[test]
fn many_workers_match_sequential_cutting() {
    check_workers(FEW, &[8, 64]);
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
    assert_same(&simulate(&segments, 16, 0.2), &sequential(&segments, 0.2));
}

// tools

#[test]
fn each_segment_is_cut_with_its_own_tool() {
    let segments = [
        segment(1, 1, [2.0, 0.1, 3.0], [2.0, 0.1, 1.0]),
        segment(2, 3, [6.0, 0.1, 3.0], [6.0, 0.1, 1.0]),
    ];
    let grid = block(0.2);
    run(grid.as_ref(), &segments, &tools(), 2, &Recorder::default()).unwrap();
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
        let error = run(grid.as_ref(), &segments, &tools(), workers, &Recorder::default())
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
    assert_same(&simulate(&[feed, rapid], 2, 0.2), &expected);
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
        let progress = CancelAfter { allowed: 0, calls: AtomicUsize::new(0) };
        let grid = block(FEW.1);
        assert!(run(grid.as_ref(), &many(FEW.0), &tools(), workers, &progress).is_err());
    }
}

#[test]
fn cancelling_during_a_run_stops_it_with_an_error() {
    for workers in [1, 4] {
        let segments = many(FEW.0);
        let progress = CancelAfter { allowed: 1, calls: AtomicUsize::new(0) };
        let grid = block(FEW.1);
        assert!(run(grid.as_ref(), &segments, &tools(), workers, &progress).is_err());
        assert!(values(grid.as_ref()) != sequential(&segments, FEW.1), "every segment was run");
    }
}

// progress

#[test]
fn progress_ends_at_the_total_and_never_exceeds_it() {
    let segments = many(FEW.0);
    let count = segments.len();
    for workers in [1, 8] {
        let progress = Recorder::default();
        run(block(FEW.1).as_ref(), &segments, &tools(), workers, &progress).unwrap();
        let reports = progress.0.into_inner().unwrap();
        assert_eq!(reports.last(), Some(&(count, count)));
        for (done, total) in reports {
            assert_eq!(total, count);
            assert!(done <= total, "{done} of {total}");
        }
    }
}

#[test]
fn progress_total_includes_skipped_rapids() {
    let mut rapid = segment(1, 9, [5.0, 0.0, 1.0], [6.0, 0.0, 1.0]);
    rapid.rapid = true;
    let progress = Recorder::default();
    run(block(0.2).as_ref(), &[rapid], &tools(), 1, &progress).unwrap();
    assert_eq!(progress.0.into_inner().unwrap().last(), Some(&(1, 1)));
}

// nothing to do, no workers

#[test]
fn zero_workers_runs_like_one() {
    check_workers(FEW, &[0]);
}

#[test]
fn no_segments_succeeds_and_reports_0_of_0() {
    for workers in [0, 1, 8] {
        let progress = Recorder::default();
        let grid = block(0.2);
        run(grid.as_ref(), &[], &tools(), workers, &progress).unwrap();
        assert!(values(grid.as_ref()).iter().all(|&v| v == MATERIAL));
        assert_eq!(progress.0.into_inner().unwrap().last(), Some(&(0, 0)));
    }
}

// workers: reports, cancel, panics

/// Records the reports as they arrive. Every other one is slow to arrive, and
/// each check for cancelling takes `pause`.
struct SlowReceiver {
    pause: Duration,
    calls: AtomicUsize,
    seen: Mutex<Vec<(usize, usize)>>,
}

impl SlowReceiver {
    fn new(pause: Duration) -> Self {
        SlowReceiver { pause, calls: AtomicUsize::new(0), seen: Mutex::default() }
    }
}

impl Progress for SlowReceiver {
    fn report(&self, done: usize, total: usize) {
        if self.calls.fetch_add(1, Ordering::SeqCst) % 2 == 0 {
            std::thread::sleep(Duration::from_millis(3));
        }
        self.seen.lock().unwrap().push((done, total));
    }

    fn cancelled(&self) -> bool {
        std::thread::sleep(self.pause);
        false
    }
}

/// Says "cancelled" from the call after the first `allowed` ones, and records.
struct Limited {
    allowed: usize,
    calls: AtomicUsize,
    seen: Mutex<Vec<(usize, usize)>>,
}

impl Limited {
    fn new(allowed: usize) -> Self {
        Limited { allowed, calls: AtomicUsize::new(0), seen: Mutex::default() }
    }
}

impl Progress for Limited {
    fn report(&self, done: usize, total: usize) {
        self.seen.lock().unwrap().push((done, total));
    }

    fn cancelled(&self) -> bool {
        self.calls.fetch_add(1, Ordering::SeqCst) >= self.allowed
    }
}

/// Panics on any thread but the one that started the run, which is held back
/// so that the others get work.
struct PanicOnWorker {
    caller: ThreadId,
    in_report: bool,
}

impl Progress for PanicOnWorker {
    fn report(&self, _done: usize, _total: usize) {
        if self.in_report && std::thread::current().id() != self.caller {
            panic!("boom in report");
        }
    }

    fn cancelled(&self) -> bool {
        let caller = std::thread::current().id() == self.caller;
        if !self.in_report && !caller {
            panic!("boom in cancelled");
        }
        std::thread::sleep(Duration::from_millis(if caller { 20 } else { 1 }));
        false
    }
}

/// The message of the panic that comes out of `run`. Fails when it hangs.
#[track_caller]
fn panic_of(in_report: bool, run: fn(&dyn Progress)) -> String {
    let (send, receive) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let progress = PanicOnWorker { caller: std::thread::current().id(), in_report };
        let result = std::panic::catch_unwind(|| run(&progress));
        let message = result.err().and_then(|e| e.downcast_ref::<&str>().map(|m| m.to_string()));
        send.send(message.unwrap_or_else(|| "no panic with a message".to_string())).unwrap();
    });
    receive.recv_timeout(Duration::from_secs(5)).expect("the run hangs")
}

#[test]
fn done_never_goes_down_with_many_workers() {
    let segments = many(800);
    let progress = SlowReceiver::new(Duration::from_micros(500));
    run(block(FEW.1).as_ref(), &segments, &tools(), 4, &progress).unwrap();
    let seen = progress.seen.into_inner().unwrap();
    assert!(seen.windows(2).all(|w| w[0].0 <= w[1].0), "{seen:?}");
}

#[test]
fn the_total_is_reported_exactly_once_and_last() {
    let segments = many(FEW.0);
    let last = (segments.len(), segments.len());
    for workers in [1, 8] {
        let progress = Recorder::default();
        run(block(FEW.1).as_ref(), &segments, &tools(), workers, &progress).unwrap();
        let seen = progress.0.into_inner().unwrap();
        assert_eq!(seen.iter().filter(|&&r| r == last).count(), 1);
        assert_eq!(seen.last(), Some(&last));
    }
}

#[test]
fn a_run_cancelled_at_the_last_moment_never_reports_the_total() {
    let segments = many(FEW.0);
    let last = (segments.len(), segments.len());
    for workers in [1, 8] {
        let counted = Limited::new(usize::MAX);
        run(block(FEW.1).as_ref(), &segments, &tools(), workers, &counted).unwrap();
        // Only the last check for cancelling says so.
        let progress = Limited::new(counted.calls.into_inner() - 1);
        assert!(run(block(FEW.1).as_ref(), &segments, &tools(), workers, &progress).is_err());
        assert!(!progress.seen.into_inner().unwrap().contains(&last));
    }
}

#[test]
fn of_several_unknown_tools_the_earliest_in_the_program_is_named() {
    let mut segments = many(FEW.0);
    segments[123].tool = 9;
    segments[456].tool = 8;
    let line = segments[123].line;
    segments.reverse();
    let error = run(block(FEW.1).as_ref(), &segments, &tools(), 8, &Recorder::default())
        .expect_err("tools 8 and 9 are not defined");
    assert_eq!(error.line, Some(line));
}

fn run_with(progress: &dyn Progress) {
    let _ = run(block(FEW.1).as_ref(), &many(64), &tools(), 4, progress);
}

#[test]
fn a_panic_in_report_on_a_worker_reaches_the_caller() {
    assert_eq!(panic_of(true, run_with), "boom in report");
}

#[test]
fn a_panic_in_cancelled_on_a_worker_reaches_the_caller() {
    assert_eq!(panic_of(false, run_with), "boom in cancelled");
}
