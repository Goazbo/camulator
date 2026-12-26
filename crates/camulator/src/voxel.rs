//! The voxel grid; each voxel stores the first segment that cut it.

use std::ops::Range;
use std::sync::atomic::{AtomicU32, Ordering};

use crate::geom::{Error, Result, SegmentId, Vec3};
use crate::stock::Stock;

pub const NEVER: u32 = 0;
pub const MATERIAL: u32 = u32::MAX;

/// Shared by all workers, so every method takes &self.
/// Debug prints a summary, never the voxels.
pub trait VoxelGrid: Send + Sync + std::fmt::Debug {
    fn size(&self) -> f64;
    fn dims(&self) -> [usize; 3];
    /// Center of voxel 0,0,0 of the whole grid, in the stock frame.
    fn origin(&self) -> Vec3;
    /// The X layer of the whole grid that x = 0 is here, more than 0 only in a
    /// slab. A voxel's center along X is origin + (first_layer + x) * size.
    fn first_layer(&self) -> usize {
        0
    }
    /// Panics when out of range, as does cut.
    fn get(&self, x: usize, y: usize, z: usize) -> u32;
    /// Atomic minimum.
    fn cut(&self, x: usize, y: usize, z: usize, by: SegmentId);
    /// Material just before this segment runs? True when the value is >= at.
    fn present(&self, x: usize, y: usize, z: usize, at: SegmentId) -> bool;

    /// `cut` every voxel of a run in a column along Z.
    fn cut_run(&self, x: usize, y: usize, run: Range<usize>, by: SegmentId) {
        for z in run {
            if self.present(x, y, z, by + 1) {
                self.cut(x, y, z, by);
            }
        }
    }

    /// The first z of the run, going up or down, where the voxel is `present`
    /// just before segment `at` and `wanted` returns true. `wanted` is only
    /// asked about present voxels.
    fn find(
        &self,
        x: usize,
        y: usize,
        run: Range<usize>,
        at: SegmentId,
        downward: bool,
        wanted: &mut dyn FnMut(usize) -> bool,
    ) -> Option<usize> {
        in_order(run, downward).find(|&z| self.present(x, y, z, at) && wanted(z))
    }
}

/// u64::MAX when it does not fit, or when the voxel size is unusable.
pub fn estimate_bytes(stock: &Stock, voxel: f64) -> u64 {
    dims_for(stock, voxel)
        .and_then(|[x, y, z]| x.checked_mul(y)?.checked_mul(z)?.checked_mul(BYTES_PER_VOXEL))
        .unwrap_or(u64::MAX)
}

/// Returns an error, not a crash, when memory cannot be allocated.
pub fn create(stock: &Stock, voxel: f64) -> Result<Box<dyn VoxelGrid>> {
    create_layers(stock, voxel, 0..dims(stock, voxel)?[0])
}

/// The voxels along each side of the whole grid. An error when the stock or
/// voxel size is unusable, or there are too many voxels to ever simulate.
pub fn dims(stock: &Stock, voxel: f64) -> Result<[usize; 3]> {
    stock.validate()?;
    if !(voxel > 0.0 && voxel.is_finite()) {
        return fail(format!("voxel size must be more than zero, not {voxel}"));
    }
    let count = |[x, y, z]: [u64; 3]| x.checked_mul(y)?.checked_mul(z);
    let countable = |n| n <= MAX_VOXELS && usize::try_from(n).is_ok();
    match dims_for(stock, voxel).filter(|&d| count(d).map_or(false, countable)) {
        // No dimension is larger than the count, which fits.
        Some(dims) => Ok(dims.map(|n| n as usize)),
        None => fail(format!("{voxel} mm voxels are too many to simulate; use a larger voxel size")),
    }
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
pub fn create_layers(stock: &Stock, voxel: f64, layers: Range<usize>) -> Result<Box<dyn VoxelGrid>> {
    let [nx, ny, nz] = dims(stock, voxel)?;
    assert!(layers.start < layers.end && layers.end <= nx, "layers {layers:?} of {nx}");
    let origin = stock.bounds().min.map(|min| min + voxel / 2.0);
    let mut grid = DenseGrid::new(voxel, [layers.len(), ny, nz], origin)?;
    grid.first_layer = layers.start;
    grid.clear_outside(stock);
    Ok(Box::new(grid))
}

/// A grid of nothing but material, whatever the stock, to copy voxels into.
pub fn blank(size: f64, dims: [usize; 3], origin: Vec3) -> Result<Box<dyn VoxelGrid>> {
    Ok(Box::new(DenseGrid::new(size, dims, origin)?))
}

/// About 4 TB as one grid.
const MAX_VOXELS: u64 = 1 << 40;

pub(crate) const BYTES_PER_VOXEL: u64 = std::mem::size_of::<AtomicU32>() as u64;

/// Voxels of a column that share a bound: as many as fill a cache line.
const STRETCH: usize = 16;

/// One number per voxel. Z runs fastest, then Y, then X.
struct DenseGrid {
    size: f64,
    dims: [usize; 3],
    /// Of the whole grid, of which this may be the layers from `first_layer`.
    origin: Vec3,
    first_layer: usize,
    voxels: Vec<AtomicU32>,
    /// For every stretch of every column a number that none of its voxels
    /// exceeds, so that what has been cut away is not read again. Values only
    /// ever decrease: the highest value seen in a stretch stays such a number,
    /// whatever other threads do, and even if stored over a lower one.
    bounds: Vec<AtomicU32>,
}

/// The part of a run in a column that lies in one stretch.
struct Stretch<'a> {
    bound: &'a AtomicU32,
    first: usize,
    voxels: &'a [AtomicU32],
    /// All of the stretch, so the highest value in it may become the bound.
    whole: bool,
}

impl DenseGrid {
    /// All material.
    fn new(size: f64, dims: [usize; 3], origin: Vec3) -> Result<DenseGrid> {
        let [x, y, z] = dims.map(|n| n as u64);
        let bytes = x.saturating_mul(y).saturating_mul(z).saturating_mul(BYTES_PER_VOXEL);
        let too_large = || Error {
            message: format!(
                "not enough memory for the voxel grid ({bytes} bytes needed); use a larger voxel size"
            ),
            line: None,
        };
        if available_memory().map_or(false, |available| bytes > available) {
            return Err(too_large());
        }
        let count = usize::try_from(bytes / BYTES_PER_VOXEL).map_err(|_| too_large())?;
        let mut voxels = Vec::new();
        voxels.try_reserve_exact(count).map_err(|_| too_large())?;
        voxels.resize_with(count, || AtomicU32::new(MATERIAL));
        // Little beside the voxels: one for every STRETCH of them.
        let stretches = dims[0] * dims[1] * dims[2].div_ceil(STRETCH);
        let mut bounds = Vec::new();
        bounds.try_reserve_exact(stretches).map_err(|_| too_large())?;
        bounds.resize_with(stretches, || AtomicU32::new(MATERIAL));
        Ok(DenseGrid { size, dims, origin, first_layer: 0, voxels, bounds })
    }

    #[inline]
    fn index(&self, x: usize, y: usize, z: usize) -> usize {
        let [nx, ny, nz] = self.dims;
        // The flat index alone would accept a Y or Z that is too large.
        assert!(x < nx && y < ny && z < nz, "voxel ({x}, {y}, {z}) is outside {:?}", self.dims);
        (x * ny + y) * nz + z
    }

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
        let bounds = &self.bounds[start / nz * count..][..count];
        (run.start / STRETCH..run.end.div_ceil(STRETCH)).map(move |i| {
            let all = i * STRETCH..nz.min((i + 1) * STRETCH);
            let part = run.start.max(all.start)..run.end.min(all.end);
            let whole = part == all;
            Stretch { bound: &bounds[i], first: part.start, voxels: &column[part], whole }
        })
    }

    /// Mark the voxels whose center is not in the stock. Both shapes have the
    /// same cross-section all along X, so the first slice serves for the rest.
    fn clear_outside(&mut self, stock: &Stock) {
        let [_, ny, nz] = self.dims;
        let (origin, size, first_layer) = (self.origin, self.size, self.first_layer);
        let at = |axis: usize, i: usize| origin[axis] + i as f64 * size;
        let (first, rest) = self.voxels.split_at_mut(ny * nz);
        for (i, voxel) in first.iter_mut().enumerate() {
            if !stock.contains([at(0, first_layer), at(1, i / nz), at(2, i % nz)]) {
                *voxel.get_mut() = NEVER;
            }
        }
        let end = stock.bounds().max[0];
        for (x, slice) in (first_layer + 1..).zip(rest.chunks_mut(ny * nz)) {
            let past_the_end = at(0, x) > end;
            for (voxel, pattern) in slice.iter_mut().zip(first.iter_mut()) {
                *voxel.get_mut() = if past_the_end { NEVER } else { *pattern.get_mut() };
            }
        }
    }
}

impl VoxelGrid for DenseGrid {
    fn size(&self) -> f64 {
        self.size
    }

    fn dims(&self) -> [usize; 3] {
        self.dims
    }

    fn origin(&self) -> Vec3 {
        self.origin
    }

    fn first_layer(&self) -> usize {
        self.first_layer
    }

    #[inline]
    fn get(&self, x: usize, y: usize, z: usize) -> u32 {
        self.voxels[self.index(x, y, z)].load(Ordering::Relaxed)
    }

    #[inline]
    fn cut(&self, x: usize, y: usize, z: usize, by: SegmentId) {
        // Relaxed: voxels are independent, the minimum does not depend on the
        // order, and joining the workers publishes the results to the reader.
        self.voxels[self.index(x, y, z)].fetch_min(by, Ordering::Relaxed);
    }

    #[inline]
    fn present(&self, x: usize, y: usize, z: usize, at: SegmentId) -> bool {
        self.get(x, y, z) >= at
    }

    fn cut_run(&self, x: usize, y: usize, run: Range<usize>, by: SegmentId) {
        for stretch in self.stretches(x, y, run) {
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

    fn find(
        &self,
        x: usize,
        y: usize,
        run: Range<usize>,
        at: SegmentId,
        downward: bool,
        wanted: &mut dyn FnMut(usize) -> bool,
    ) -> Option<usize> {
        for stretch in in_order(self.stretches(x, y, run), downward) {
            if stretch.bound.load(Ordering::Relaxed) < at {
                continue;
            }
            let mut highest = NEVER;
            for (i, voxel) in in_order(stretch.voxels.iter().enumerate(), downward) {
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
}

impl std::fmt::Debug for DenseGrid {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("DenseGrid")
            .field("size", &self.size)
            .field("dims", &self.dims)
            .field("origin", &self.origin)
            .field("first_layer", &self.first_layer)
            .finish()
    }
}

fn in_order<I: DoubleEndedIterator>(
    mut items: I,
    downward: bool,
) -> impl Iterator<Item = I::Item> {
    std::iter::from_fn(move || if downward { items.next_back() } else { items.next() })
}

fn fail<T>(message: String) -> Result<T> {
    Err(Error { message, line: None })
}

/// Voxels along each side of the stock's bounding box. None when the stock or
/// voxel size is unusable, or a count does not fit.
fn dims_for(stock: &Stock, voxel: f64) -> Option<[u64; 3]> {
    if stock.validate().is_err() || !(voxel > 0.0 && voxel.is_finite()) {
        return None;
    }
    let bounds = stock.bounds();
    let mut dims = [0; 3];
    for (i, dim) in dims.iter_mut().enumerate() {
        let exact = (bounds.max[i] - bounds.min[i]) / voxel;
        // 2.1 / 0.7 is slightly more than 3, and must not become 4.
        let nearest = exact.round();
        let count = if (exact - nearest).abs() <= exact * 1e-12 { nearest } else { exact.ceil() };
        if !(count < u64::MAX as f64) {
            return None;
        }
        *dim = (count as u64).max(1);
    }
    Some(dims)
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
