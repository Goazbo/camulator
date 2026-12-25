//! The voxel grid; each voxel stores the first segment that cut it.

use crate::geom::{Result, SegmentId, Vec3};
use crate::stock::Stock;

pub const NEVER: u32 = 0;
pub const MATERIAL: u32 = u32::MAX;

/// Shared by all workers, so every method takes &self.
/// Debug prints a summary, never the voxels.
pub trait VoxelGrid: Send + Sync + std::fmt::Debug {
    fn size(&self) -> f64;
    fn dims(&self) -> [usize; 3];
    /// Center of voxel 0,0,0, in the stock frame.
    fn origin(&self) -> Vec3;
    /// Panics when out of range, as does cut.
    fn get(&self, x: usize, y: usize, z: usize) -> u32;
    /// Atomic minimum.
    fn cut(&self, x: usize, y: usize, z: usize, by: SegmentId);
    /// Material just before this segment runs? True when the value is >= at.
    fn present(&self, x: usize, y: usize, z: usize, at: SegmentId) -> bool;
}

/// u64::MAX when it does not fit, or when the voxel size is unusable.
pub fn estimate_bytes(stock: &Stock, voxel: f64) -> u64 {
    todo!()
}

/// Returns an error, not a crash, when memory cannot be allocated.
pub fn create(stock: &Stock, voxel: f64) -> Result<Box<dyn VoxelGrid>> {
    todo!()
}
