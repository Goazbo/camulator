//! Simulates the output and compares it with the original.

use crate::analysis::Analysis;
use crate::geom::{LineId, Result};
use crate::segment::Segment;
use crate::voxel::VoxelGrid;

#[derive(Clone, Debug, PartialEq)]
pub struct Report {
    pub passed: bool,
    /// Differing voxels at the surface. Fails above 1% of surface_voxels.
    pub surface_differences: u64,
    /// In the original's result, see section 7.
    pub surface_voxels: u64,
    /// Any other differing voxels. Fails.
    pub deep_differences: u64,
    /// Most differing voxels in the 5 x 5 x 5 block around any differing one.
    /// Fails above 12.
    pub largest_cluster: u64,
    /// Lines in the new program whose G0 is the first to cut a voxel that no
    /// G0 cut first in the original. Compared voxel by voxel, so it needs no
    /// mapping between the two programs. Fails.
    pub new_rapid_cuts: Vec<LineId>,
    pub minutes_before: f64,
    pub minutes_after: f64,
}

pub struct Simulated<'a> {
    pub grid: &'a dyn VoxelGrid,
    pub segments: &'a [Segment],
    pub analysis: &'a Analysis,
}

/// Grids of different size or position are an error.
pub fn compare(before: &Simulated, after: &Simulated) -> Result<Report> {
    todo!()
}
