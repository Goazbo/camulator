//! Does the output go or cut where the original never did? Looked at in two
//! ways: the ranges of the axes, and a coarse block around the stock that both
//! programs cut, G0 like feed moves. The voxels of the comparison in verify.rs
//! show only the stock; this shows a tool that goes astray beside or above it.

use std::collections::BTreeSet;

use crate::cut::CURVE_TOLERANCE;
use crate::gcode::{Move, Program};
use crate::geom::{Error, Interval, LineId, Result, Vec3};
use crate::machine::Machine;
use crate::segment::Segment;
use crate::sim::{self, Progress, ToolMap};
use crate::stock::Stock;
use crate::voxel::{blank, VoxelGrid, BYTES_PER_VOXEL, MATERIAL};

/// A program and its segments.
#[derive(Clone, Copy)]
pub struct Side<'a> {
    pub program: &'a Program,
    pub segments: &'a [Segment],
}

/// The largest voxel of the block, in mm. Smaller for small cutters.
const COARSEST_WANTED: f64 = 1.0;
/// The most that one of the two blocks takes, roughly.
const MOST_BYTES: u64 = 64 << 20;

/// The lines of the output that go where the original never did, ascending.
/// `retract_z` is the retract height, up to which the output may go.
#[allow(clippy::too_many_arguments)]
pub fn bounds(
    original: Side,
    output: Side,
    machine: &Machine,
    stock: &Stock,
    tools: &ToolMap,
    retract_z: f64,
    workers: usize,
    progress: &dyn Progress,
) -> Result<Vec<LineId>> {
    // Each of the two ways adds the lines that it finds.
    let mut lines = BTreeSet::new();
    out_of_range(original.program, output.program, machine, retract_z, &mut lines);
    let block = Block { original, machine, stock, tools, retract_z };
    block.cut_outside(output, workers, progress, &mut lines)?;
    Ok(lines.into_iter().collect())
}

/// The lowest and highest of each axis among the places of the program that
/// are certain.
fn ranges(program: &Program) -> [Interval; 4] {
    // Nothing yet: joined with anything, it is that.
    let mut ranges = [Interval { low: f64::INFINITY, high: f64::NEG_INFINITY }; 4];
    for m in &program.moves {
        for (range, certain) in ranges.iter_mut().zip(certain_of(m)) {
            if let Some(way) = certain {
                *range = range.join(way);
            }
        }
    }
    ranges
}

/// Of each axis, the lowest and highest that the move certainly goes to.
fn certain_of(m: &Move) -> [Option<Interval>; 4] {
    let extent = m.extent();
    std::array::from_fn(|k| {
        if m.certain[k] {
            Some(extent[k])
        } else {
            m.stated[k].then_some(Interval::new(m.end[k], m.end[k]))
        }
    })
}

/// Lines that certainly take an axis outside the original's range of it.
fn out_of_range(
    original: &Program,
    output: &Program,
    machine: &Machine,
    retract_z: f64,
    lines: &mut BTreeSet<LineId>,
) {
    let mut allowed = ranges(original);
    // Up to the retract height; A without limits where it may turn without one.
    allowed[2].high = allowed[2].high.max(retract_z);
    let limited_a = !machine.rotary.endless;
    // The output is rounded, more where lines must be short.
    let tolerance = match machine.dialect.max_line_length {
        Some(_) => 1.5 * 10f64.powi(-i32::from(machine.decimals)),
        None => 1e-5,
    };
    for m in &output.moves {

        let outside = certain_of(m).iter().zip(allowed).enumerate().any(|(k, (at, range))| {
            let counts = k < 3 || limited_a;
            // An axis that the original never states has no range.
            counts
                && range.low <= range.high
                && at.is_some_and(|way| {
                    way.low < range.low - tolerance || way.high > range.high + tolerance
                })
        });
        if outside {
            lines.insert(m.line);
        }
    }
}

/// The block of voxels around the stock: what it takes to cut it.
struct Block<'a> {
    original: Side<'a>,
    machine: &'a Machine,
    stock: &'a Stock,
    tools: &'a ToolMap,
    retract_z: f64,
}

/// Where the block is, in the stock frame.
struct Region {
    low: Vec3,
    high: Vec3,
    /// Of the cylinder about the rotary axis, its place in Y and Z and its
    /// radius: only in it is anything looked at.
    axis: [f64; 2],
    radius: f64,
}

impl Block<'_> {
    /// Cuts a block of voxels with both programs, G0 too, and adds the lines of
    /// the output that cut where the original cut nothing.
    fn cut_outside(
        &self,
        output: Side,
        workers: usize,
        progress: &dyn Progress,
        lines: &mut BTreeSet<LineId>,
    ) -> Result<()> {
        // The cutters of the feed moves, and the largest for G0 before them.
        let used = || {
            let feeds = self.original.segments.iter().filter(|s| !s.rapid);
            feeds.filter_map(|s| self.tools.get(&s.tool))
        };
        let largest = used().max_by(|a, b| a.max_radius().total_cmp(&b.max_radius()));
        let Some(largest) = largest else {
            return Ok(());
        };
        let smallest = used().map(|c| 2.0 * c.max_radius()).fold(f64::INFINITY, f64::min);
        let mut voxel = COARSEST_WANTED.min(smallest / 4.0);

        // Larger voxels until the block fits in memory.
        let (region, dims) = loop {
            let Some(region) = self.region(largest.max_radius(), voxel) else {
                return Ok(());
            };
            // Whole voxels, whose centers stay half a voxel below the top.
            let sides = [0, 1, 2].map(|i| {
                (((region.high[i] - region.low[i]) / voxel).floor() as u64).max(1)
            });
            let bytes = sides.iter().fold(BYTES_PER_VOXEL, |n, &d| n.saturating_mul(d));
            if bytes <= MOST_BYTES {
                break (region, sides.map(|d| d as usize));
            }
            voxel *= (bytes as f64 / MOST_BYTES as f64).cbrt().max(1.01);
        };

        // Both programs cut a block each.
        let origin = region.low.map(|low| low + voxel / 2.0);
        let quiet = Quiet(progress);
        let cut = |side: Side| {
            let mut tools = self.tools.clone();
            for segment in side.segments {
                tools.entry(segment.tool).or_insert_with(|| largest.clone());
            }
            let grid = blank(voxel, dims, origin)?;
            sim::run(&grid, side.segments, &tools, workers, &quiet)?;
            Ok::<VoxelGrid, Error>(grid)
        };
        let (before, after) = (cut(self.original)?, cut(output)?);
        cut_only_by_output(&before, &after, &region, output.segments, progress, lines)
    }

    /// None where there is nothing to look at.
    fn region(&self, radius: f64, voxel: f64) -> Option<Region> {
        let zero = self.stock.program_zero();
        let ranges = ranges(self.original.program);
        let margin = radius + 2.0 * voxel;
        if ranges[0].low > ranges[0].high {
            return None;
        }
        let x = Interval {
            low: ranges[0].low + zero[0] - margin,
            high: ranges[0].high + zero[0] + margin,
        };
        let [y, z] = self.machine.rotary.center;
        let r = self.retract_z + zero[2] - z;
        (r > 0.0).then(|| Region {
            low: [x.low, y - r, z - r],
            high: [x.high, y + r, z + r],
            axis: [y, z],
            // Travel at the retract height passes at this radius.
            radius: r - (voxel / 2.0).max(4.0 * CURVE_TOLERANCE),
        })
    }
}

/// Adds the lines that remove a voxel where the original removed neither it nor
/// one of the 26 around it.
fn cut_only_by_output(
    before: &VoxelGrid,
    after: &VoxelGrid,
    region: &Region,
    segments: &[Segment],
    progress: &dyn Progress,
    lines: &mut BTreeSet<LineId>,
) -> Result<()> {
    let [nx, ny, nz] = before.dims();
    let at = |axis: usize, i: usize| before.origin()[axis] + i as f64 * before.size();
    let near = |i: usize, n: usize| i.saturating_sub(1)..n.min(i + 2);
    for x in 0..nx {
        if progress.cancelled() {
            return Err(Error::new("cancelled"));
        }
        for y in 0..ny {
            for z in 0..nz {
                let cut = after.get(x, y, z);
                if cut == MATERIAL || before.get(x, y, z) != MATERIAL {
                    continue;
                }
                let [cy, cz] = region.axis;
                let outside = (at(1, y) - cy).hypot(at(2, z) - cz) > region.radius;
                let original = near(x, nx).any(|i| {
                    near(y, ny)
                        .any(|j| near(z, nz).any(|k| before.get(i, j, k) != MATERIAL))
                });
                if !outside && !original {
                    // Segment ids start at 1.
                    let segment = segments.get((cut as usize).wrapping_sub(1));
                    lines.extend(segment.map(|s| s.line));
                }
            }
        }
    }
    Ok(())
}

/// The progress of the runs is not reported, but they can be cancelled.
struct Quiet<'a>(&'a dyn Progress);

impl Progress for Quiet<'_> {
    fn report(&self, _done: usize, _total: usize) {}
    fn cancelled(&self) -> bool {
        self.0.cancelled()
    }
}
