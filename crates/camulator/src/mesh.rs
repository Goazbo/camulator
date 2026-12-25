//! Voxel grid -> triangles for the 3D view.

use crate::geom::SegmentId;
use crate::voxel::VoxelGrid;

#[derive(Clone, Debug, PartialEq)]
pub struct Mesh {
    pub positions: Vec<f32>,
    pub indices: Vec<u32>,
    /// Segment that made each vertex's surface, 0 for untouched stock.
    pub owners: Vec<u32>,
}

/// The stock just before segment `at`. `step` > 1 gives a coarser preview.
pub fn build(grid: &dyn VoxelGrid, at: SegmentId, step: usize) -> Mesh {
    todo!()
}
