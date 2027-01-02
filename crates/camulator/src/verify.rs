//! Compares the stock that the output leaves with the stock that the original
//! leaves, voxel by voxel: does the optimized program cut the same shape?
//!
//! The two cannot be expected to agree in every voxel: the output's lines are
//! split and rounded elsewhere, and a voxel whose center lies on a surface may
//! fall on either side. So a voxel that differs is counted by where it is:
//!
//!   - At the surface of the original's result, that is, something in the 3 x 3 x 3
//!     around it is of the other kind (material or not). Allowed up to 1% of the
//!     surface voxels.
//!   - Anywhere else it is "deep", and fails, unless a sweep of the program that
//!     removed it comes within SAME_SURFACE of its center: then it is only a
//!     surface that the other program's voxels do not show.
//!
//! and differences close together fail even if few: more than MAX_CLUSTER in one
//! block of 5 x 5 x 5. Besides the shape, no voxel may be cut by a G0 in the
//! output that no G0 cut in the original. Where the output goes outside the
//! stock, no voxel shows it: that is checked by bounds.rs.
//!
//! The stock may go on past its X ends: there too, no G0 may cut anew.
//!
//! The grids come in slabs, layers along X, so that a large stock need not be
//! held at once. A slab holds HALO layers more on each side, which the
//! neighborhoods at its ends look into.

use std::collections::BTreeSet;
use std::ops::Range;

use crate::cut::{touches, CURVE_TOLERANCE};
use crate::geom::{Error, LineId, Result};
use crate::segment::Segment;
use crate::sim::{Progress, ToolMap};
use crate::voxel::{blank, VoxelGrid, MATERIAL};

mod bounds;

pub use bounds::{BoundsCheck, Side};

/// The verdict on an optimized program.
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
    /// Lines in the new program whose G0 is the first to cut a voxel, of the
    /// stock or of the bar past its ends, that no G0 cut first in the original.
    /// Compared voxel by voxel, so it needs no mapping between the two
    /// programs. Fails.
    pub new_rapid_cuts: Vec<LineId>,
    /// Lines in the new program that go or cut where the original never did:
    /// see verify/bounds.rs. Fails.
    pub out_of_bounds: Vec<LineId>,
    pub minutes_before: f64,
    pub minutes_after: f64,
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

/// Layers a slab needs beyond each of its ends, where the whole grid has them.
pub const HALO: usize = REACH;

/// The grid that a program left, and its segments, whose ids the grid holds.
#[derive(Clone, Copy)]
pub struct Simulated<'a> {
    pub grid: &'a VoxelGrid,
    pub segments: &'a [Segment],
}

/// One voxel in the two grids: what the original left there, and the output.
#[derive(Clone, Copy)]
struct Compared {
    at: [usize; 3],
    was: u32,
    is: u32,
}

/// What stays the same while the voxels of one slab are compared. The two
/// grids have the same size and position.
struct Slab<'a> {
    original: Simulated<'a>,
    output: Simulated<'a>,
    tools: &'a ToolMap,
    progress: &'a dyn Progress,
}

/// How the stock of the output differs, gathered from slabs of the two grids.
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
    /// on each side unless the whole grid ends there. An error when cancelled,
    /// and for grids of different size or position.
    pub fn add(
        &mut self,
        original: Simulated,
        output: Simulated,
        layers: Range<usize>,
        tools: &ToolMap,
        progress: &dyn Progress,
    ) -> Result<()> {
        let (a, b) = (original.grid, output.grid);
        same_place(a, b)?;
        let compared = Slab { original, output, tools, progress };
        let [nx, ny, nz] = a.dims();
        let differences_before = self.surface_differences + self.deep_differences;

        // What the 3 x 3 voxels around each (y, z) of the original's result
        // hold, in three slices along X: a sliding window.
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
                    let voxel = Compared { at: [x, y, z], was: a.get(x, y, z), is: b.get(x, y, z) };
                    // At the surface: something around it is of the other kind.
                    let material = voxel.was == MATERIAL;
                    let other = if material { EMPTY } else { SOLID };
                    let at_surface = (previous[i] | current[i] | next[i]) & other != 0;
                    self.surface_voxels += u64::from(at_surface);

                    // Only the few voxels that these tests let through take
                    // longer: a grid has hundreds of millions.
                    if material != (voxel.is == MATERIAL) {
                        if at_surface {
                            self.surface_differences += 1;
                        } else {
                            self.look_deeper(&compared, voxel)?;
                        }
                    }
                    if let Some(segment) = rapid(output.segments, voxel.is) {
                        self.note_new_rapid(&compared, segment, voxel)?;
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

    /// Counts a voxel that differs away from the surface, unless the program that
    /// left it all but cuts it.
    fn look_deeper(&mut self, slab: &Slab, voxel: Compared) -> Result<()> {
        // By the program that left it.
        let by_original = voxel.was == MATERIAL;
        let left_by = if by_original { slab.original.segments } else { slab.output.segments };
        if !self.reaches(slab, voxel.at, left_by)? {
            self.deep_differences += 1;
        }
        Ok(())
    }

    /// `segment` is a G0 of the output, the first to cut this voxel. Notes its
    /// line if no G0 was the first there in the original.
    fn note_new_rapid(&mut self, slab: &Slab, segment: &Segment, voxel: Compared) -> Result<()> {
        let Compared { at, was, is } = voxel;
        if rapid(slab.original.segments, was).is_some() || self.rapid_lines.contains(&segment.line) {
            return Ok(());
        }
        // A feed move cut it in the original, and one before this G0 all but
        // cuts it now.
        let feeds = &slab.output.segments[..is as usize - 1];
        let cut_before = was != MATERIAL && self.reaches(slab, at, feeds)?;
        if !cut_before {
            self.rapid_lines.insert(segment.line);
        }
        Ok(())
    }

    /// Does a sweep of these segments, G0 left out, come within SAME_SURFACE
    /// of the center of this voxel? Not asked any more after MAX_LOOKS.
    fn reaches(
        &mut self,
        slab: &Slab,
        [x, y, z]: [usize; 3],
        segments: &[Segment],
    ) -> Result<bool> {
        if self.looks == MAX_LOOKS {
            return Ok(false);
        }
        self.looks += 1;
        let grid = slab.original.grid;
        let at = [grid.first_layer() + x, y, z];
        let center = [0, 1, 2].map(|i| grid.origin()[i] + at[i] as f64 * grid.size());
        // A grid of this voxel alone.
        let alone = blank(grid.size(), [1; 3], center)?;
        for part in segments.chunks(CANCEL_EVERY) {
            if slab.progress.cancelled() {
                return Err(Error::new("cancelled"));
            }
            let found = part.iter().filter(|s| !s.rapid).any(|segment| {
                let cutter = slab.tools.get(&segment.tool);
                cutter.is_some_and(|c| touches(&alone, segment, c, SAME_SURFACE))
            });
            if found {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Takes in a slab of the bar past an end of the stock, in the original and
    /// the output. Its shape is not compared, only that no G0 cuts it anew.
    pub fn add_past_end(
        &mut self,
        original: Simulated,
        output: Simulated,
        tools: &ToolMap,
        progress: &dyn Progress,
    ) -> Result<()> {
        let (a, b) = (original.grid, output.grid);
        same_place(a, b)?;
        let compared = Slab { original, output, tools, progress };
        let [nx, ny, nz] = a.dims();
        for x in 0..nx {
            if progress.cancelled() {
                return Err(Error::new("cancelled"));
            }
            for y in 0..ny {
                for z in 0..nz {
                    let voxel = Compared { at: [x, y, z], was: a.get(x, y, z), is: b.get(x, y, z) };
                    if let Some(segment) = rapid(compared.output.segments, voxel.is) {
                        self.note_new_rapid(&compared, segment, voxel)?;
                    }
                }
            }
        }
        Ok(())
    }

    /// The verdict, after all slabs. `out_of_bounds` is what `bounds` found.
    pub fn report(
        self,
        before_segments: &[Segment],
        after_segments: &[Segment],
        out_of_bounds: Vec<LineId>,
    ) -> Report {
        let new_rapid_cuts: Vec<LineId> = self.rapid_lines.into_iter().collect();
        let minutes = |segments: &[Segment]| segments.iter().map(|s| s.minutes).sum();
        Report {
            passed: self.deep_differences == 0
                && self.surface_differences * 100 <= self.surface_voxels
                && self.largest_cluster <= MAX_CLUSTER
                && new_rapid_cuts.is_empty()
                && out_of_bounds.is_empty(),
            surface_differences: self.surface_differences,
            surface_voxels: self.surface_voxels,
            deep_differences: self.deep_differences,
            largest_cluster: self.largest_cluster,
            new_rapid_cuts,
            out_of_bounds,
            minutes_before: minutes(before_segments),
            minutes_after: minutes(after_segments),
        }
    }
}

/// An error for grids of different size or position.
fn same_place(a: &VoxelGrid, b: &VoxelGrid) -> Result<()> {
    if a.dims() != b.dims() || a.size() != b.size() || a.origin() != b.origin() {
        return Err(Error::new("cannot compare: the voxel grids differ in size or position"));
    }
    Ok(())
}

/// The G0 segment with this id, if the voxel value is one.
fn rapid(segments: &[Segment], value: u32) -> Option<&Segment> {
    // NEVER wraps around and MATERIAL is past the end.
    let index = (value as usize).wrapping_sub(1);
    segments.get(index).filter(|segment| segment.rapid)
}

/// The kinds of voxel, as bits, so that those of a neighborhood can be combined.
const SOLID: u8 = 1;
const EMPTY: u8 = 2;

/// For each (y, z) of slice x: which kinds of voxel the 3 x 3 around it in that
/// slice has, as SOLID and EMPTY bits. Outside the grid is empty.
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
/// layers `layers`. It slides along X: the sum of the last WIDTH slices is kept,
/// and then added up over the square around a differing voxel.
fn largest_cluster(a: &VoxelGrid, b: &VoxelGrid, layers: Range<usize>) -> u64 {
    const WIDTH: usize = 2 * REACH + 1;
    let [nx, ny, nz] = a.dims();
    // The differences in the last WIDTH slices along X, 1 where they differ,
    // and their sum along X.
    let mut slices = vec![vec![0u8; ny * nz]; WIDTH];
    let mut sums = vec![0u8; ny * nz];
    let mut largest = 0;

    for x in 0..nx + REACH {
        // Slice x takes the place of the one that leaves the window.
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
        let complete = x.checked_sub(REACH).filter(|layer| layers.contains(layer));
        let Some(center) = complete else { continue };
        for (i, _) in slices[center % WIDTH].iter().enumerate().filter(|(_, &d)| d != 0) {
            let (y, z) = (i / nz, i % nz);
            let count = (y.saturating_sub(REACH)..ny.min(y + REACH + 1))
                .flat_map(|row| &sums[row * nz..][z.saturating_sub(REACH)..nz.min(z + REACH + 1)])
                .map(|&n| u64::from(n))
                .sum();
            largest = largest.max(count);
        }
    }
    largest
}
