//! Worker pool that runs all the segments through "cut".

use crate::geom::Result;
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
    todo!()
}
