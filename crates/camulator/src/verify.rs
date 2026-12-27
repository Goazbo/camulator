//! Simulates the output and compares it with the original.

use std::collections::BTreeSet;
use std::ops::Range;

use crate::analysis::Analysis;
use crate::cut::{touches, CURVE_TOLERANCE};
use crate::geom::{Error, LineId, Result};
use crate::segment::Segment;
use crate::sim::{Progress, ToolMap};
use crate::voxel::{blank, VoxelGrid, MATERIAL};

mod bounds;

pub use bounds::{bounds, Side};

#[derive(Clone, Debug, PartialEq)]
pub struct Report {
    pub passed: bool,
    /// Differing voxels at the surface. Fails above 1% of surface_voxels.
    pub surface_differences: u64,
    /// In the original's result, see section 7.
    pub surface_voxels: u64,
    /// Any other differing voxels. Fails. Neither this nor new_rapid_cuts has
    /// a voxel whose center is within SAME_SURFACE of what the other sweeps.
    pub deep_differences: u64,
    /// Most differing voxels in the 5 x 5 x 5 block around any differing one.
    /// Fails above 12.
    pub largest_cluster: u64,
    /// Lines in the new program whose G0 is the first to cut a voxel that no
    /// G0 cut first in the original. Compared voxel by voxel, so it needs no
    /// mapping between the two programs. Fails.
    pub new_rapid_cuts: Vec<LineId>,
    /// Lines in the new program that go or cut where the original never did:
    /// see `bounds`. Fails. `compare` leaves it empty.
    pub out_of_bounds: Vec<LineId>,
    pub minutes_before: f64,
    pub minutes_after: f64,
}

pub struct Simulated<'a> {
    pub grid: &'a VoxelGrid,
    pub segments: &'a [Segment],
    pub analysis: &'a Analysis,
}

const MAX_CLUSTER: u64 = 12;
/// A cluster reaches this many voxels to each side of its center.
const REACH: usize = 2;
/// Each program's curved moves are cut to within CURVE_TOLERANCE, and their
/// lines are split in other places: a voxel center this close to the surface of
/// a sweep may fall on either side of it.
const SAME_SURFACE: f64 = 2.0 * CURVE_TOLERANCE;
/// Voxels looked at this closely, at most, as each look takes every segment.
/// Those after them count.
const MAX_LOOKS: u32 = 100;
/// How many segments are looked at between two checks for cancelling.
const CANCEL_EVERY: usize = 4096;

/// Grids of different size or position are an error.
pub fn compare(
    before: &Simulated,
    after: &Simulated,
    tools: &ToolMap,
    progress: &dyn Progress,
) -> Result<Report> {
    let mut comparison = Comparison::default();
    let layers = 0..before.grid.dims()[0];
    let (a, b) = (before.segments, after.segments);
    comparison.add(before.grid, after.grid, layers, a, b, tools, progress)?;
    Ok(comparison.report(before.segments, after.segments))
}

/// Layers a slab needs beyond each of its ends, where the whole grid has them.
pub const HALO: usize = REACH;

/// What `compare` finds, gathered from slabs of the two grids.
#[derive(Default)]
pub struct Comparison {
    surface_voxels: u64,
    surface_differences: u64,
    deep_differences: u64,
    largest_cluster: u64,
    rapid_lines: BTreeSet<LineId>,
    looks: u32,
}

impl Comparison {
    /// Takes in the X layers `layers` of the two grids, which hold `HALO` more
    /// on each side unless the whole grid ends there. An error when cancelled.
    #[allow(clippy::too_many_arguments)]
    pub fn add(
        &mut self,
        before: &VoxelGrid,
        after: &VoxelGrid,
        layers: Range<usize>,
        before_segments: &[Segment],
        after_segments: &[Segment],
        tools: &ToolMap,
        progress: &dyn Progress,
    ) -> Result<()> {
        let (a, b) = (before, after);
        if a.dims() != b.dims() || a.size() != b.size() || a.origin() != b.origin() {
            return Err(Error::new("cannot compare: the voxel grids differ in size or position"));
        }
        let [nx, ny, nz] = a.dims();

        let differences_before = self.surface_differences + self.deep_differences;
        // What the 3 x 3 voxels around each (y, z) hold, in three slices along X.
        let outside = vec![EMPTY; ny * nz];
        let mut previous = outside.clone();
        let mut current = outside.clone();
        let mut next = outside.clone();
        let mut scratch = outside.clone();
        if let Some(x) = layers.start.checked_sub(1) {
            neighborhood(a, x, &mut scratch, &mut previous);
        }
        neighborhood(a, layers.start, &mut scratch, &mut current);
        for x in layers.clone() {
            if x + 1 < nx {
                neighborhood(a, x + 1, &mut scratch, &mut next);
            } else {
                next.copy_from_slice(&outside);
            }
            for y in 0..ny {
                for z in 0..nz {
                    let i = y * nz + z;
                    let (was, is) = (a.get(x, y, z), b.get(x, y, z));
                    let material = was == MATERIAL;
                    // At the surface: something around it is of the other kind.
                    let other = if material { EMPTY } else { SOLID };
                    let at_surface = (previous[i] | current[i] | next[i]) & other != 0;
                    self.surface_voxels += u64::from(at_surface);
                    if material != (is == MATERIAL) {
                        if at_surface {
                            self.surface_differences += 1;
                        } else {
                            // By the program that left it.
                            let other = if material { before_segments } else { after_segments };
                            if !self.reaches(a, [x, y, z], other, tools, progress)? {
                                self.deep_differences += 1;
                            }
                        }
                    }
                    if let Some(segment) = rapid(after_segments, is) {
                        if rapid(before_segments, was).is_none()
                            && !self.rapid_lines.contains(&segment.line)
                        {
                            // A feed move cut it in the original, and one before
                            // this G0 all but cuts it now.
                            let feeds = &after_segments[..is as usize - 1];
                            let cut_before = was != MATERIAL
                                && self.reaches(a, [x, y, z], feeds, tools, progress)?;
                            if !cut_before {
                                self.rapid_lines.insert(segment.line);
                            }
                        }
                    }
                }
            }
            std::mem::swap(&mut previous, &mut current);
            std::mem::swap(&mut current, &mut next);
        }

        if self.surface_differences + self.deep_differences > differences_before {
            self.largest_cluster = self.largest_cluster.max(largest_cluster(a, b, layers));
        }
        Ok(())
    }

    /// Does a sweep of these segments, G0 left out, come within SAME_SURFACE
    /// of the center of this voxel? Not asked any more after MAX_LOOKS.
    fn reaches(
        &mut self,
        grid: &VoxelGrid,
        [x, y, z]: [usize; 3],
        segments: &[Segment],
        tools: &ToolMap,
        progress: &dyn Progress,
    ) -> Result<bool> {
        if self.looks == MAX_LOOKS {
            return Ok(false);
        }
        self.looks += 1;
        let at = [grid.first_layer() + x, y, z];
        let center = [0, 1, 2].map(|i| grid.origin()[i] + at[i] as f64 * grid.size());
        // A grid of this voxel alone.
        let alone = blank(grid.size(), [1; 3], center)?;
        for part in segments.chunks(CANCEL_EVERY) {
            if progress.cancelled() {
                return Err(Error::new("cancelled"));
            }
            let found = part.iter().filter(|s| !s.rapid).any(|segment| {
                let cutter = tools.get(&segment.tool);
                cutter.is_some_and(|c| touches(&alone, segment, c, SAME_SURFACE))
            });
            if found {
                return Ok(true);
            }
        }
        Ok(false)
    }

    pub fn report(self, before_segments: &[Segment], after_segments: &[Segment]) -> Report {
        let new_rapid_cuts: Vec<LineId> = self.rapid_lines.into_iter().collect();
        let minutes = |segments: &[Segment]| segments.iter().map(|s| s.minutes).sum();
        Report {
            passed: self.deep_differences == 0
                && self.surface_differences * 100 <= self.surface_voxels
                && self.largest_cluster <= MAX_CLUSTER
                && new_rapid_cuts.is_empty(),
            surface_differences: self.surface_differences,
            surface_voxels: self.surface_voxels,
            deep_differences: self.deep_differences,
            largest_cluster: self.largest_cluster,
            new_rapid_cuts,
            out_of_bounds: Vec::new(),
            minutes_before: minutes(before_segments),
            minutes_after: minutes(after_segments),
        }
    }
}

/// The G0 segment with this id, if the voxel value is one.
fn rapid(segments: &[Segment], value: u32) -> Option<&Segment> {
    // NEVER wraps around and MATERIAL is past the end.
    let index = (value as usize).wrapping_sub(1);
    segments.get(index).filter(|segment| segment.rapid)
}

const SOLID: u8 = 1;
const EMPTY: u8 = 2;

/// For each (y, z) of slice x: which kinds of voxel the 3 x 3 around it has,
/// as SOLID and EMPTY bits. Outside the grid is empty.
fn neighborhood(grid: &VoxelGrid, x: usize, scratch: &mut [u8], out: &mut [u8]) {
    let [_, ny, nz] = grid.dims();
    for y in 0..ny {
        for z in 0..nz {
            out[y * nz + z] = if grid.get(x, y, z) == MATERIAL { SOLID } else { EMPTY };
        }
    }
    // First combine along Z, then along Y.
    for y in 0..ny {
        let row = &out[y * nz..][..nz];
        for z in 0..nz {
            let below = if z > 0 { row[z - 1] } else { EMPTY };
            let above = if z + 1 < nz { row[z + 1] } else { EMPTY };
            scratch[y * nz + z] = below | row[z] | above;
        }
    }
    for y in 0..ny {
        for z in 0..nz {
            let i = y * nz + z;
            let left = if y > 0 { scratch[i - nz] } else { EMPTY };
            let right = if y + 1 < ny { scratch[i + nz] } else { EMPTY };
            out[i] = left | scratch[i] | right;
        }
    }
}

/// The most differing voxels in the block around any differing one of the X
/// layers `layers`.
fn largest_cluster(a: &VoxelGrid, b: &VoxelGrid, layers: Range<usize>) -> u64 {
    const WIDTH: usize = 2 * REACH + 1;
    let [nx, ny, nz] = a.dims();
    // The differences in the last WIDTH slices along X, 1 where they differ,
    // and their sum along X.
    let mut slices = vec![vec![0u8; ny * nz]; WIDTH];
    let mut sums = vec![0u8; ny * nz];
    let mut largest = 0;
    for x in 0..nx + REACH {
        let slice = &mut slices[x % WIDTH];
        for (sum, &old) in sums.iter_mut().zip(slice.iter()) {
            *sum -= old;
        }
        slice.fill(0);
        if x < nx {
            for y in 0..ny {
                for z in 0..nz {
                    let differs = (a.get(x, y, z) == MATERIAL) != (b.get(x, y, z) == MATERIAL);
                    slice[y * nz + z] = u8::from(differs);
                }
            }
        }
        for (sum, &new) in sums.iter_mut().zip(slice.iter()) {
            *sum += new;
        }

        // The slice whose blocks are now complete.
        let center = x.checked_sub(REACH).filter(|center| layers.contains(center));
        let Some(center) = center else { continue };
        for (i, _) in slices[center % WIDTH].iter().enumerate().filter(|(_, &d)| d != 0) {
            let (y, z) = (i / nz, i % nz);
            let count = (y.saturating_sub(REACH)..ny.min(y + REACH + 1))
                .flat_map(|y| &sums[y * nz..][z.saturating_sub(REACH)..nz.min(z + REACH + 1)])
                .map(|&n| u64::from(n))
                .sum();
            largest = largest.max(count);
        }
    }
    largest
}
