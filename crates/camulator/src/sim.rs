//! Worker pool that runs all the segments through "cut".

use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::Mutex;
use std::time::{Duration, Instant};

use crate::cut::cut;
use crate::geom::{Error, Result};
use crate::segment::Segment;
use crate::tool::CutterShape;
use crate::voxel::VoxelGrid;

/// T number -> cutter.
pub type ToolMap = std::collections::BTreeMap<u32, CutterShape>;

pub trait Progress: Sync {
    fn report(&self, done: usize, total: usize);
    fn cancelled(&self) -> bool;
}

/// Runs every segment, in any order, on `workers` threads. The grid is
/// the same for any worker count. Cancelling returns an error. A rapid whose
/// tool is not in the map is skipped; a feed segment is an error.
pub fn run(
    grid: &dyn VoxelGrid,
    segments: &[Segment],
    tools: &ToolMap,
    workers: usize,
    progress: &dyn Progress,
) -> Result<()> {
    check_tools(segments, tools)?;
    let stop = Stop::new(progress);
    for_each(segments.len(), workers, &stop, |i| {
        let segment = &segments[i];
        // Only a rapid can lack a tool here.
        if let Some(cutter) = tools.get(&segment.tool) {
            cut(grid, segment, cutter);
        }
    })
}

/// Most items a worker takes at a time.
const MAX_BATCH: usize = 16;

/// Shortest time between two progress reports.
const REPORT_EVERY: Duration = Duration::from_millis(50);

/// The error for the first feed segment, in program order, without a cutter.
pub(crate) fn check_tools(segments: &[Segment], tools: &ToolMap) -> Result<()> {
    let unknown = segments.iter().filter(|s| !s.rapid && !tools.contains_key(&s.tool));
    match unknown.min_by_key(|s| s.id) {
        Some(segment) => Err(Error {
            message: format!("no cutter is set for tool {}", segment.tool),
            line: Some(segment.line),
        }),
        None => Ok(()),
    }
}

/// Set by cancelling or a panic, and then stays set, so that all workers stop.
pub(crate) struct Stop<'a> {
    progress: &'a dyn Progress,
    stop: AtomicBool,
}

impl<'a> Stop<'a> {
    pub(crate) fn new(progress: &'a dyn Progress) -> Self {
        Stop { progress, stop: AtomicBool::new(false) }
    }

    pub(crate) fn requested(&self) -> bool {
        let requested = self.stop.load(Ordering::Relaxed) || self.progress.cancelled();
        if requested {
            self.stop.store(true, Ordering::Relaxed);
        }
        requested
    }

    pub(crate) fn check(&self) -> Result<()> {
        if self.requested() {
            Err(Error { message: "cancelled".to_string(), line: None })
        } else {
            Ok(())
        }
    }
}

/// Run `work` on this many threads, one of them the calling one. A panic in
/// any of them stops the others and is passed on with its own message.
pub(crate) fn in_parallel(threads: usize, stop: &Stop, work: impl Fn() + Sync) {
    let work = || {
        let _guard = StopOnPanic(&stop.stop);
        work();
    };
    std::thread::scope(|scope| {
        let others: Vec<_> = (1..threads).map(|_| scope.spawn(&work)).collect();
        work();
        for other in others {
            if let Err(panic) = other.join() {
                std::panic::resume_unwind(panic);
            }
        }
    });
}

struct StopOnPanic<'a>(&'a AtomicBool);

impl Drop for StopOnPanic<'_> {
    fn drop(&mut self) {
        if std::thread::panicking() {
            self.0.store(true, Ordering::Relaxed);
        }
    }
}

/// Call `work` for every index below `total` on up to `workers` threads, with
/// progress reports ending at (total, total). An error when cancelled.
pub(crate) fn for_each(
    total: usize,
    workers: usize,
    stop: &Stop,
    work: impl Fn(usize) + Sync,
) -> Result<()> {
    let workers = workers.max(1);
    // Small, as the cost of an item varies a lot.
    let batch = (total / workers.saturating_mul(8)).clamp(1, MAX_BATCH);
    // First index nobody has taken.
    let next = AtomicUsize::new(0);
    let reports = Reports {
        progress: stop.progress,
        total,
        done: AtomicUsize::new(0),
        reported: Mutex::new(None),
    };
    stop.check()?;
    in_parallel(workers.min(total.div_ceil(batch)), stop, || loop {
        let start = next.fetch_add(batch, Ordering::Relaxed);
        if start >= total {
            return;
        }
        for i in start..total.min(start.saturating_add(batch)) {
            if stop.requested() {
                return;
            }
            work(i);
            reports.finished_one();
        }
    });
    stop.check()?;
    stop.progress.report(total, total);
    Ok(())
}

struct Reports<'a> {
    progress: &'a dyn Progress,
    total: usize,
    done: AtomicUsize,
    /// Time of the last report. Locked while reporting, to keep them in order.
    reported: Mutex<Option<Instant>>,
}

impl Reports<'_> {
    fn finished_one(&self) {
        self.done.fetch_add(1, Ordering::Relaxed);
        // Another worker is reporting: no need to wait for it.
        let Ok(mut reported) = self.reported.try_lock() else { return };
        if reported.map_or(false, |at| at.elapsed() < REPORT_EVERY) {
            return;
        }
        let done = self.done.load(Ordering::Relaxed);
        // The last report waits until the run is known not to be cancelled.
        if done < self.total {
            self.progress.report(done, self.total);
            *reported = Some(Instant::now());
        }
    }
}
