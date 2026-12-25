//! One segment against the grid: which voxels does it touch.

use crate::segment::Segment;
use crate::tool::CutterShape;
use crate::voxel::VoxelGrid;

/// Remove everything the segment sweeps through.
pub fn cut(grid: &dyn VoxelGrid, segment: &Segment, cutter: &CutterShape) {
    todo!()
}

/// Does the cutter, grown by `margin` mm, touch material that was present
/// just before this segment? Only valid after the whole simulation.
pub fn touches(grid: &dyn VoxelGrid, segment: &Segment, cutter: &CutterShape, margin: f64) -> bool {
    todo!()
}
