//! The voxel grid; each voxel stores the first segment that cut it.
//!
//! A voxel is a small cube of the stock, standing for the point at its center.
//! Its value is MATERIAL while nothing has cut it, the id of the first segment
//! that did, or NEVER where there was no stock. So "there before segment s" is
//! simply value >= s, and one simulation answers that for every s.
//!
//! All workers cut into one grid at the same time, without locks. Each value is
//! an atomic number that is only ever lowered to the smaller id, so whatever the
//! order of the threads, the grid ends up the same. Relaxed ordering is enough:
//! no worker acts on what another has written except to save work, and joining
//! the workers publishes all of it to whoever reads the result.
//!
//! The stock that the user entered may be part of a longer bar, held in the
//! chuck or longer than said. Grids of the bar past its ends have the same
//! lattice and cross-section, and material all along X. Their layers are
//! numbered as those of the stock, so those before its start are negative.
//!
//! Voxels lie in columns along Z, which follow each other in memory. Most of
//! the work runs up or down a column, over voxels that have long been cut. To
//! skip those, each STRETCH of a column has a bound that none of its values
//! exceeds. A bound, too, only ever comes down: the highest value that one
//! thread has seen in a stretch stays a bound whatever the others do, even if
//! it is stored over a lower one. A wrong-looking, too high bound only costs
//! time.

use std::ops::Range;
use std::sync::atomic::{AtomicU32, Ordering};

use crate::geom::{positive, Error, Interval, Result, SegmentId, Vec3};
use crate::stock::Stock;

/// The value where there never was any stock.
pub const NEVER: u32 = 0;
/// The value of stock that nothing has cut.
pub const MATERIAL: u32 = u32::MAX;

/// One number per voxel. Z runs fastest, then Y, then X.
/// Shared by all workers, so every method takes &self.
/// Debug prints a summary, never the voxels.
pub struct VoxelGrid {
    /// The side of a voxel, mm.
    size: f64,
    /// Voxels along X, Y and Z.
    dims: [usize; 3],
    /// Of the whole grid, of which this may be the layers from `first_layer`.
    origin: Vec3,
    first_layer: usize,
    voxels: Vec<AtomicU32>,
    /// For every stretch of every column, see the top of this file.
    stretch_bounds: Vec<AtomicU32>,
}

/// The way along Z.
#[derive(Clone, Copy, Debug)]
pub enum Direction {
    Up,
    Down,
}

/// The stock as a grid of voxels of this size, nothing cut yet. An error, not a
/// crash, when memory cannot be allocated.
pub fn create(stock: &Stock, voxel: f64) -> Result<VoxelGrid> {
    create_layers(stock, voxel, 0..dims(stock, voxel)?[0])
}

/// The voxels along each side of the whole grid. An error when the stock or
/// voxel size is unusable, or there are too many voxels to ever simulate.
pub fn dims(stock: &Stock, voxel: f64) -> Result<[usize; 3]> {
    stock.validate()?;
    positive("voxel size", voxel)?;
    // Enough voxels to cover the stock; the last may stick out.
    let bounds = stock.bounds();
    let dims = [0, 1, 2].map(|i| {
        let exact = (bounds.max[i] - bounds.min[i]) / voxel;
        // 2.1 / 0.7 is slightly more than 3, and must not become 4.
        let nearest = exact.round();
        let count = if (exact - nearest).abs() <= exact * 1e-12 { nearest } else { exact.ceil() };
        // Saturates, so what does not fit is too many below.
        (count as u64).max(1)
    });
    // All of them together must be a number that can be worked with.
    let count = dims.iter().try_fold(1u64, |count, &n| count.checked_mul(n));
    let countable = |n| n <= MAX_VOXELS && usize::try_from(n).is_ok();
    if !count.map_or(false, countable) {
        return Err(Error::new(
            format!("{voxel} mm voxels are too many to simulate; use a larger voxel size"),
        ));
    }
    // No dimension is larger than the count, which fits.
    Ok(dims.map(|n| n as usize))
}

/// The layers along X, in order, cut into slabs whose voxels take at most
/// `bytes`, but at least one layer each. Errors as `dims`.
pub fn slabs(stock: &Stock, voxel: f64, bytes: u64) -> Result<Vec<Range<usize>>> {
    let [nx, ny, nz] = dims(stock, voxel)?;
    let layer = ny as u64 * nz as u64 * BYTES_PER_VOXEL;
    let thickness = (bytes / layer).clamp(1, nx as u64) as usize;
    Ok((0..nx).step_by(thickness).map(|x| x..nx.min(x + thickness)).collect())
}

/// Only these X layers of the grid that `create` would give: its layer
/// `layers.start` is layer 0 here. Its `origin` is that of the whole grid, so
/// centers and values are the same numbers.
pub fn create_layers(stock: &Stock, voxel: f64, layers: Range<usize>) -> Result<VoxelGrid> {
    let [nx, ny, nz] = dims(stock, voxel)?;
    assert!(layers.start < layers.end && layers.end <= nx, "layers {layers:?} of {nx}");
    let origin = stock.bounds().min.map(|min| min + voxel / 2.0);
    let mut grid = VoxelGrid::new(voxel, [layers.len(), ny, nz], origin)?;
    grid.first_layer = layers.start;
    grid.clear_outside(stock);
    // The last layer may stick out past the end.
    for x in 0..layers.len() {
        if !stock.between_the_ends(grid.origin[0] + (layers.start + x) as f64 * voxel) {
            grid.clear_layer(x);
        }
    }
    Ok(grid)
}

/// The X layers of the bar past the start and past the end of the stock that
/// it takes to cover X from `reach.low` to `reach.high`, none where that stays
/// between the ends. Together with those of the stock there is no gap: past the
/// end, the first is the first whose center `create` does not count as stock.
pub fn bar_layers(stock: &Stock, voxel: f64, reach: Interval) -> Result<[Range<i64>; 2]> {
    let [nx, ny, nz] = dims(stock, voxel)?;
    let origin = stock.bounds().min[0] + voxel / 2.0;
    let start = (((reach.low - origin) / voxel).ceil() as i64).min(0);
    let mut first_past = nx as i64;
    while first_past > 0 && !stock.between_the_ends(origin + (first_past - 1) as f64 * voxel) {
        first_past -= 1;
    }
    let end = (((reach.high - origin) / voxel).floor() as i64).saturating_add(1).max(first_past);
    let layers = (end - first_past).saturating_sub(start);
    if (layers as u64).saturating_mul(ny as u64 * nz as u64) > MAX_VOXELS {
        return Err(Error::new(
            "the program goes too far past the ends of the stock to simulate",
        ));
    }
    Ok([start..0, first_past..end])
}

/// These X layers of the bar past one end of the stock, as `bar_layers` gives
/// them: the cross-section of the stock, and material all along X.
pub fn create_bar(stock: &Stock, voxel: f64, layers: Range<i64>) -> Result<VoxelGrid> {
    let [_, ny, nz] = dims(stock, voxel)?;
    assert!(layers.start < layers.end, "layers {layers:?} of the bar");
    let mut origin = stock.bounds().min.map(|min| min + voxel / 2.0);
    // `first_layer` cannot be negative: before the start the origin moves.
    origin[0] += layers.start.min(0) as f64 * voxel;
    let count = (layers.end - layers.start) as usize;
    let mut grid = VoxelGrid::new(voxel, [count, ny, nz], origin)?;
    grid.first_layer = layers.start.max(0) as usize;
    grid.clear_outside(stock);
    Ok(grid)
}

/// A grid of nothing but material, whatever the stock, to copy voxels into.
pub fn blank(size: f64, dims: [usize; 3], origin: Vec3) -> Result<VoxelGrid> {
    VoxelGrid::new(size, dims, origin)
}

/// Where a grid of `count` voxels along an axis is seen as blocks of `step`
/// voxels a side: the voxel that stands for block `i`, its center one.
pub(crate) fn block_voxel(i: usize, step: usize, count: usize) -> usize {
    (i * step).saturating_add(step / 2).min(count - 1)
}

/// About 4 TB as one grid.
const MAX_VOXELS: u64 = 1 << 40;

pub(crate) const BYTES_PER_VOXEL: u64 = std::mem::size_of::<AtomicU32>() as u64;

/// Voxels of a column that share a bound: as many as fill a cache line.
const STRETCH: usize = 16;

/// The part of a run in a column that lies in one stretch.
struct Stretch<'a> {
    bound: &'a AtomicU32,
    first: usize,
    voxels: &'a [AtomicU32],
    /// All of the stretch, so the highest value in it may become the bound.
    whole: bool,
}

impl VoxelGrid {
    /// All material.
    fn new(size: f64, dims: [usize; 3], origin: Vec3) -> Result<VoxelGrid> {
        let [x, y, z] = dims.map(|n| n as u64);
        let bytes = x.saturating_mul(y).saturating_mul(z).saturating_mul(BYTES_PER_VOXEL);
        let too_large = || {
            Error::new(format!(
                "not enough memory for the voxel grid ({bytes} bytes needed); use a larger voxel size"
            ))
        };
        // Asked first, as the system may hand out more than it has.
        if available_memory().map_or(false, |available| bytes > available) {
            return Err(too_large());
        }
        let count = usize::try_from(bytes / BYTES_PER_VOXEL).map_err(|_| too_large())?;
        let mut voxels = Vec::new();
        voxels.try_reserve_exact(count).map_err(|_| too_large())?;
        voxels.resize_with(count, || AtomicU32::new(MATERIAL));
        // Little beside the voxels: one for every STRETCH of them.
        let stretches = dims[0] * dims[1] * dims[2].div_ceil(STRETCH);
        let mut stretch_bounds = Vec::new();
        stretch_bounds.try_reserve_exact(stretches).map_err(|_| too_large())?;
        stretch_bounds.resize_with(stretches, || AtomicU32::new(MATERIAL));
        Ok(VoxelGrid { size, dims, origin, first_layer: 0, voxels, stretch_bounds })
    }

    pub fn size(&self) -> f64 {
        self.size
    }

    pub fn dims(&self) -> [usize; 3] {
        self.dims
    }

    /// Center of voxel 0,0,0 of the whole grid, in the stock frame.
    pub fn origin(&self) -> Vec3 {
        self.origin
    }

    /// The X layer of the whole grid that x = 0 is here, more than 0 only in a
    /// slab. A voxel's center along X is origin + (first_layer + x) * size.
    pub fn first_layer(&self) -> usize {
        self.first_layer
    }

    /// Panics when out of range, as does cut.
    #[inline]
    pub fn get(&self, x: usize, y: usize, z: usize) -> u32 {
        self.voxels[self.index(x, y, z)].load(Ordering::Relaxed)
    }

    /// Segment `by` cuts this voxel: its value becomes the smaller of the two.
    #[inline]
    pub fn cut(&self, x: usize, y: usize, z: usize, by: SegmentId) {
        self.voxels[self.index(x, y, z)].fetch_min(by, Ordering::Relaxed);
    }

    /// `cut` every voxel of a run in a column along Z.
    pub fn cut_run(&self, x: usize, y: usize, run: Range<usize>, by: SegmentId) {
        for stretch in self.stretches(x, y, run) {
            // Nothing here has a value that this would lower.
            if stretch.bound.load(Ordering::Relaxed) <= by {
                continue;
            }
            let mut highest = NEVER;
            for voxel in stretch.voxels {
                // Reading is much cheaper than an atomic update, and most
                // voxels have been cut by a neighboring segment already.
                let mut value = voxel.load(Ordering::Relaxed);
                if value > by {
                    voxel.fetch_min(by, Ordering::Relaxed);
                    value = by;
                }
                highest = highest.max(value);
            }
            if stretch.whole {
                stretch.bound.store(highest, Ordering::Relaxed);
            }
        }
    }

    /// The first z of the run, going the way of `direction`, where the voxel is
    /// material just before segment `at` (its value is >= at) and `wanted`
    /// returns true. `wanted` is only asked about such voxels, so one that always
    /// says no sees every one of them.
    pub fn find(
        &self,
        x: usize,
        y: usize,
        run: Range<usize>,
        at: SegmentId,
        direction: Direction,
        wanted: &mut dyn FnMut(usize) -> bool,
    ) -> Option<usize> {
        for stretch in in_order(self.stretches(x, y, run), direction) {
            if stretch.bound.load(Ordering::Relaxed) < at {
                continue;
            }
            let mut highest = NEVER;
            for (i, voxel) in in_order(stretch.voxels.iter().enumerate(), direction) {
                let value = voxel.load(Ordering::Relaxed);
                if value >= at && wanted(stretch.first + i) {
                    return Some(stretch.first + i);
                }
                highest = highest.max(value);
            }
            if stretch.whole {
                stretch.bound.store(highest, Ordering::Relaxed);
            }
        }
        None
    }

    #[inline]
    fn index(&self, x: usize, y: usize, z: usize) -> usize {
        let [nx, ny, nz] = self.dims;
        // The flat index alone would accept a Y or Z that is too large.
        assert!(x < nx && y < ny && z < nz, "voxel ({x}, {y}, {z}) is outside {:?}", self.dims);
        (x * ny + y) * nz + z
    }

    /// The stretches that a run of a column lies in, from the bottom up.
    fn stretches(
        &self,
        x: usize,
        y: usize,
        run: Range<usize>,
    ) -> impl DoubleEndedIterator<Item = Stretch<'_>> {
        let nz = self.dims[2];
        let start = self.index(x, y, 0);
        let column = &self.voxels[start..][..nz];
        let count = nz.div_ceil(STRETCH);
        let column_bounds = &self.stretch_bounds[start / nz * count..][..count];
        (run.start / STRETCH..run.end.div_ceil(STRETCH)).map(move |i| {
            let all = i * STRETCH..nz.min((i + 1) * STRETCH);
            let part = run.start.max(all.start)..run.end.min(all.end);
            let whole = part == all;
            Stretch { bound: &column_bounds[i], first: part.start, voxels: &column[part], whole }
        })
    }

    /// Mark the voxels whose center is not in the cross-section of the stock,
    /// in every layer, as it is the same all along X.
    fn clear_outside(&mut self, stock: &Stock) {
        let [_, ny, nz] = self.dims;
        let (origin, size) = (self.origin, self.size);
        let at = |axis: usize, i: usize| origin[axis] + i as f64 * size;
        // The first slice is asked voxel by voxel, and the others are like it.
        let (first, rest) = self.voxels.split_at_mut(ny * nz);
        for (i, voxel) in first.iter_mut().enumerate() {
            if !stock.in_cross_section([0.0, at(1, i / nz), at(2, i % nz)]) {
                *voxel.get_mut() = NEVER;
            }
        }
        for slice in rest.chunks_mut(ny * nz) {
            for (voxel, pattern) in slice.iter_mut().zip(first.iter_mut()) {
                *voxel.get_mut() = *pattern.get_mut();
            }
        }
    }

    /// Mark all of the X layer `x` as never stock.
    fn clear_layer(&mut self, x: usize) {
        let [_, ny, nz] = self.dims;
        for voxel in &mut self.voxels[x * ny * nz..][..ny * nz] {
            *voxel.get_mut() = NEVER;
        }
    }
}

impl std::fmt::Debug for VoxelGrid {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("VoxelGrid")
            .field("size", &self.size)
            .field("dims", &self.dims)
            .field("origin", &self.origin)
            .field("first_layer", &self.first_layer)
            .finish()
    }
}

/// The items, from the bottom up as they are or from the top down.
fn in_order<I: DoubleEndedIterator>(
    mut items: I,
    direction: Direction,
) -> impl Iterator<Item = I::Item> {
    std::iter::from_fn(move || match direction {
        Direction::Up => items.next(),
        Direction::Down => items.next_back(),
    })
}

/// Bytes that can be allocated without swapping, where the system tells us.
fn available_memory() -> Option<u64> {
    if !cfg!(target_os = "linux") {
        return None;
    }
    let text = std::fs::read_to_string("/proc/meminfo").ok()?;
    let line = text.lines().find_map(|line| line.strip_prefix("MemAvailable:"))?;
    let kibibytes: u64 = line.split_whitespace().next()?.parse().ok()?;
    kibibytes.checked_mul(1024)
}
