//! Worker pool that runs all the segments through "cut".
//!
//! The workers share nothing but the grid (see voxel.rs for why that needs no
//! lock) and three small things:
//!   - the number of the next segment nobody has taken, an atomic counter from
//!     which each worker takes a few at a time;
//!   - a flag that says stop, set by cancelling or by a panic, never cleared;
//!   - for the progress, a count of the finished ones and a lock that only the
//!     one worker takes that reports. The others do not wait for it.
//! Segments are cut in any order: the grid keeps the smallest id, so the result
//! is the same for any number of workers.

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

/// How a long run tells how far it is, and hears that it should stop. Both are
/// called from several threads.
pub trait Progress: Sync {
    fn report(&self, done: usize, total: usize);
    fn cancelled(&self) -> bool;
}

/// Runs every segment, in any order, on `workers` threads. The grid is
/// the same for any worker count. Cancelling returns an error. A rapid whose
/// tool is not in the map is skipped; a feed segment is an error.
pub fn run(
    grid: &VoxelGrid,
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
fn check_tools(segments: &[Segment], tools: &ToolMap) -> Result<()> {
    let unknown = segments.iter().filter(|s| !s.rapid && !tools.contains_key(&s.tool));
    match unknown.min_by_key(|s| s.id) {
        Some(segment) => {
            Err(Error::at(segment.line, format!("no cutter is set for tool {}", segment.tool)))
        }
        None => Ok(()),
    }
}

/// Should the workers of a run stop? Once cancelled or after a panic the answer
/// stays yes, so that all of them stop.
pub(crate) struct Stop<'a> {
    progress: &'a dyn Progress,
    stopped: AtomicBool,
}

impl<'a> Stop<'a> {
    pub(crate) fn new(progress: &'a dyn Progress) -> Self {
        Stop { progress, stopped: AtomicBool::new(false) }
    }

    pub(crate) fn requested(&self) -> bool {
        let requested = self.stopped.load(Ordering::Relaxed) || self.progress.cancelled();
        if requested {
            self.stopped.store(true, Ordering::Relaxed);
        }
        requested
    }

    /// The same as an error, to end a run.
    pub(crate) fn check(&self) -> Result<()> {
        if self.requested() {
            Err(Error::new("cancelled"))
        } else {
            Ok(())
        }
    }
}

/// Run `work` on this many threads, one of them the calling one. A panic in
/// any of them stops the others and is passed on with its own message.
pub(crate) fn in_parallel(threads: usize, stop: &Stop, work: impl Fn() + Sync) {
    let guarded = || {
        let _guard = StopOnPanic(&stop.stopped);
        work();
    };
    std::thread::scope(|scope| {
        let others: Vec<_> = (1..threads).map(|_| scope.spawn(&guarded)).collect();
        guarded();
        for other in others {
            if let Err(panic) = other.join() {
                std::panic::resume_unwind(panic);
            }
        }
    });
}

/// Sets the flag if the thread that holds this is torn down by a panic.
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
    let threads = workers.max(1);
    // Small, as the cost of an item varies a lot.
    let batch = (total / threads.saturating_mul(8)).clamp(1, MAX_BATCH);
    // First index nobody has taken.
    let next = AtomicUsize::new(0);
    let reports = Reports {
        progress: stop.progress,
        total,
        done: AtomicUsize::new(0),
        reported: Mutex::new(None),
    };
    stop.check()?;
    // No more threads than there are batches.
    in_parallel(threads.min(total.div_ceil(batch)), stop, || loop {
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
    // Cancelled during the last items: some were not done.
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
