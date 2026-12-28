//! Helpers that more than one test file uses, with `mod common;`.

// Each test file uses only some of them.
#![allow(dead_code)]

use std::collections::HashSet;
use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;
use std::thread::ThreadId;
use std::time::Duration;

use camulator::geom::{Axes, Pose, SegmentId, Vec3};
use camulator::gcode::Dialect;
use camulator::machine::{FeedRule, Machine, RotaryAxis};
use camulator::optimize::{Cursor, Edit, Replacement};
use camulator::segment::{Path, Segment};
use camulator::sim::Progress;
use camulator::stock::{Stock, StockShape, ZZero};
use camulator::voxel::{create, VoxelGrid};

pub const EPS: f64 = 1e-9;
/// All axes at zero.
pub const ZERO: Axes = [0.0; 4];
/// The axis of an upright cutter.
pub const UP: Vec3 = [0.0, 0.0, 1.0];
/// Values that are never a usable size.
pub const BAD_SIZES: [f64; 5] = [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY];

#[track_caller]
pub fn assert_vec(got: Vec3, expected: Vec3) {
    for i in 0..3 {
        assert!((got[i] - expected[i]).abs() < EPS, "got {got:?}, expected {expected:?}");
    }
}

// files

/// A directory of its own, removed when dropped.
pub struct TempDir(pub PathBuf);

impl TempDir {
    pub fn new() -> TempDir {
        static NEXT: AtomicUsize = AtomicUsize::new(0);
        let number = NEXT.fetch_add(1, Ordering::SeqCst);
        let name = format!("camulator-test-{}-{number}", std::process::id());
        let path = std::env::temp_dir().join(name);
        // Left over from an earlier process with the same id.
        let _ = std::fs::remove_dir_all(&path);
        std::fs::create_dir(&path).unwrap();
        TempDir(path)
    }

    pub fn file(&self, name: &str) -> PathBuf {
        self.0.join(name)
    }

    /// The names of the files in it, sorted.
    pub fn names(&self) -> Vec<String> {
        let mut names: Vec<String> = std::fs::read_dir(&self.0)
            .unwrap()
            .map(|entry| entry.unwrap().file_name().into_string().unwrap())
            .collect();
        names.sort();
        names
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

// random numbers

/// xorshift64. The seed must not be zero.
pub struct Random(pub u64);

impl Random {
    /// 0..n
    pub fn below(&mut self, n: usize) -> usize {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 % n as u64) as usize
    }

    pub fn chance(&mut self, one_in: usize) -> bool {
        self.below(one_in) == 0
    }

    pub fn pick<T: Copy>(&mut self, items: &[T]) -> T {
        items[self.below(items.len())]
    }
}

/// A generator for this seed, never zero; neighbouring seeds give unrelated numbers.
pub fn seeded(seed: u64) -> Random {
    Random(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1)
}

// stock and voxels

/// Program zero at X0 Y0 and on the top of the stock.
pub fn surface_stock(shape: StockShape) -> Stock {
    Stock { shape, z_zero: ZZero::Surface, xy_zero: [0.0, 0.0] }
}

/// Program zero at X0 Y0 and on the centerline of the stock.
pub fn centerline_stock(shape: StockShape) -> Stock {
    Stock { shape, z_zero: ZZero::Centerline, xy_zero: [0.0, 0.0] }
}

pub fn surface_grid(shape: StockShape, voxel: f64) -> VoxelGrid {
    create(&surface_stock(shape), voxel).expect("a small grid")
}

pub fn centerline_grid(shape: StockShape, voxel: f64) -> VoxelGrid {
    create(&centerline_stock(shape), voxel).expect("a small grid")
}

/// X 0..8, Y -3..3, Z -2..2: the top is at z = 2.
pub fn block(voxel: f64) -> VoxelGrid {
    centerline_grid(StockShape::Box { x: 8.0, y: 6.0, z: 4.0 }, voxel)
}

pub fn every_voxel(grid: &VoxelGrid) -> Vec<[usize; 3]> {
    let [nx, ny, nz] = grid.dims();
    (0..nx)
        .flat_map(|x| (0..ny).flat_map(move |y| (0..nz).map(move |z| [x, y, z])))
        .collect()
}

// machine and edits

pub fn table() -> RotaryAxis {
    // A turn counts as the circumference alone, at least that of radius 1.
    let feed_rule = FeedRule::TurnLength { extra: 0.0, min_radius: 1.0, rotary_only_max: 360.0 };
    RotaryAxis { center: [0.0; 2], reversed: false, feed_rule, endless: true }
}

/// A 4 axis machine whose G0 is straight.
pub fn machine() -> Machine {
    Machine {
        name: "test".into(),
        notes: String::new(),
        rotary: Some(table()),
        max_rate: [3000.0, 3000.0, 1000.0, 3600.0],
        rapid_is_straight: true,
        decimals: 3,
        dialect: Dialect::default(),
    }
}

/// An edit between two points, each a move and a fraction of it.
pub fn edit(from: (u32, f64), to: (u32, f64), replacement: Replacement) -> Edit {
    let cursor = |(move_id, t)| Cursor { move_id, t };
    Edit { from: cursor(from), to: cursor(to), replacement }
}

// progress of sim and analysis

/// Records which threads ask about cancelling. Each check is slow, so that
/// every thread that is started gets some of the work.
#[derive(Default)]
pub struct Threads(pub Mutex<HashSet<ThreadId>>);

impl Progress for Threads {
    fn report(&self, _done: usize, _total: usize) {}

    fn cancelled(&self) -> bool {
        self.0.lock().unwrap().insert(std::thread::current().id());
        std::thread::sleep(Duration::from_micros(200));
        false
    }
}

/// Records the reports as they arrive. Every other one is slow to arrive, and
/// each check for cancelling takes `pause`.
pub struct SlowReceiver {
    pause: Duration,
    calls: AtomicUsize,
    pub seen: Mutex<Vec<(usize, usize)>>,
}

impl SlowReceiver {
    pub fn new(pause: Duration) -> Self {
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
pub struct Limited {
    allowed: usize,
    pub calls: AtomicUsize,
    pub seen: Mutex<Vec<(usize, usize)>>,
}

impl Limited {
    pub fn new(allowed: usize) -> Self {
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

/// The message of the panic that comes out of `run`, when a worker panics in
/// report or in cancelled. Fails when it hangs.
#[track_caller]
pub fn panic_of(in_report: bool, run: fn(&dyn Progress)) -> String {
    let (send, receive) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let progress = PanicOnWorker { caller: std::thread::current().id(), in_report };
        let result = std::panic::catch_unwind(|| run(&progress));
        let message = result.err().and_then(|e| e.downcast_ref::<&str>().map(|m| m.to_string()));
        send.send(message.unwrap_or_else(|| "no panic with a message".to_string())).unwrap();
    });
    receive.recv_timeout(Duration::from_secs(5)).expect("the run hangs")
}

// segments and voxel values

pub fn distance(from: Vec3, to: Vec3) -> f64 {
    (0..3).map(|i| (to[i] - from[i]).powi(2)).sum::<f64>().sqrt()
}

/// A straight feed move of tool 1 with the cutter upright, on line 0. Tests
/// that need another tool, move or line build on it with `..`.
pub fn straight(id: SegmentId, from: Vec3, to: Vec3) -> Segment {
    let pose = |tip| Pose { tip, axis: UP };
    Segment {
        id,
        move_id: 0,
        line: 0,
        t0: 0.0,
        t1: 1.0,
        path: Path::Straight { start: pose(from), end: pose(to) },
        rapid: false,
        tool: 1,
        length: distance(from, to),
        minutes: 0.01,
    }
}

/// The values of all voxels, in the order of `every_voxel`.
pub fn values(grid: &VoxelGrid) -> Vec<u32> {
    every_voxel(grid).into_iter().map(|[x, y, z]| grid.get(x, y, z)).collect()
}

pub fn center(grid: &VoxelGrid, v: [usize; 3]) -> Vec3 {
    let origin = grid.origin();
    [0, 1, 2].map(|i| origin[i] + v[i] as f64 * grid.size())
}

/// Records the reports and never says "cancelled".
pub fn recorder() -> Limited {
    Limited::new(usize::MAX)
}

/// Does `run` once to count its checks for cancelling, then again with only the
/// last of them saying "cancelled", which must still be an error. Returns what
/// the cancelled run reported.
#[track_caller]
pub fn cancel_at_last_check(
    run: impl Fn(&dyn Progress) -> camulator::geom::Result<()>,
) -> Vec<(usize, usize)> {
    let counted = recorder();
    run(&counted).expect("a run that is not cancelled");
    let progress = Limited::new(counted.calls.into_inner() - 1);
    assert!(run(&progress).is_err(), "cancelled at the last check, yet no error");
    progress.seen.into_inner().unwrap()
}

impl Random {
    /// Anywhere from `low` to `high`, in steps too fine to matter.
    pub fn between(&mut self, low: f64, high: f64) -> f64 {
        low + (high - low) * self.below(1 << 30) as f64 / f64::from(1u32 << 30)
    }
}
