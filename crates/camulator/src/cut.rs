//! One segment against the grid: which voxels does it touch.
//!
//! WHAT IS SWEPT. The cutter is its outline turned about its axis, continued
//! upward without end at its largest radius. A segment sweeps that solid along
//! its way through the stock. A voxel is cut when its center is in what is
//! swept. The tool only leans in the YZ plane (A turns about X), so in a slice
//! of the grid with fixed X it has one angle.
//!
//! PIECES. A curved way has no formula to test a point against. It is cut into
//! pieces so short that, seen from the tool, every point of the stock moves in a
//! straight line at an even speed during one piece, off by no more than
//! CURVE_TOLERANCE (0.001 mm). Seen from the tool the cutter stands still, and
//! as it is convex, the moment at which the point is deepest in it has a closed
//! form: see profile.rs.
//!
//! COLUMNS. The grid is walked in columns: fixed X and Y, running up Z. With the
//! tool upright, what a piece sweeps in a column is everything from some height
//! up, the floor of the column:
//!
//!       |     |                the cutter, which goes on upward
//!       |     |  ---> feed
//!        \___/
//!     . . . . . . . . .        voxels, seen from the side
//!     . . . . . . . . .
//!             ^ this column: the voxels at and above the floor are cut
//!
//! So one run of voxels is cut, and no voxel has to be tested by itself. With the
//! tool leaning, the same at both ends of a piece, what is swept in a column is
//! still one run, so only its two ends are sought. With the lean changing, a
//! point moves the farther the higher it is, and what is swept may have gaps:
//! then each voxel is tested.

mod profile;

use std::ops::{ControlFlow, Range};

use self::profile::Profile;
use crate::geom::{Interval, Pose, Vec3, ON_SURFACE};
use crate::segment::{Path, Segment};
use crate::tool::CutterShape;
use crate::voxel::{Direction, VoxelGrid};

/// How far, in mm, a point may stray from linear motion within one piece.
pub(crate) const CURVE_TOLERANCE: f64 = 0.001;
/// Accuracy of the search for a point within the margin, in mm.
const MARGIN_TOLERANCE: f64 = 1e-4;
/// Below this a direction counts as +Z and a motion as none.
const TINY: f64 = 1e-9;

/// A part of the way of a segment, by the poses at its ends. As seen from the
/// tool, a point of the stock moves in a straight line between them.
#[derive(Clone, Copy)]
struct Piece {
    from: Pose,
    to: Pose,
}

/// A point as seen from the tool during a piece: across it in X, across it in the
/// YZ plane, and height above the tip. At t from 0 to 1 it is at from + t * step.
#[derive(Clone, Copy)]
struct Motion {
    from: Vec3,
    step: Vec3,
}

/// How the tool leans in the pieces that are looked at together, which decides
/// how a column is walked: see the top of this file.
#[derive(Clone, Copy, PartialEq)]
enum Lean {
    Upright,
    /// Tilted, but by the same angle throughout.
    Steady,
    Changing,
}

/// value + z * rate, for a height z.
#[derive(Clone, Copy)]
struct Linear {
    value: f64,
    rate: f64,
}

/// What it takes to find what one cutter sweeps in one grid.
struct Sweep<'a> {
    cutter: &'a CutterShape,
    profile: Profile,
    /// The cutter is grown by this much in every direction, mm.
    margin: f64,
    /// Nothing farther than this from the axis is ever swept.
    reach: f64,
    // Of the grid, kept here because they are asked for in every column.
    origin: Vec3,
    size: f64,
    dims: [usize; 3],
    /// Index in the whole grid of voxel 0 along each axis: a slab starts
    /// further along X.
    first: [usize; 3],
}

/// Remove everything the segment sweeps through.
pub fn cut(grid: &VoxelGrid, segment: &Segment, cutter: &CutterShape) {
    if segment.path == Path::Unknown {
        return;
    }
    let sweep = Sweep::new(grid, cutter, 0.0);
    // Only what neither this segment nor an earlier one has cut is of interest.
    let open = segment.id + 1;
    // Never stops early: every column has to be cut.
    let _ = sweep.groups(&segment.path, |pieces, lean| {
        sweep.columns(pieces, |x, y, run| {
            let mut swept = |z| sweep.is_swept(pieces, x, y, z);
            match lean {
                Lean::Upright => grid.cut_run(x, y, run, segment.id),
                Lean::Steady => {
                    let lowest =
                        grid.find(x, y, run.clone(), open, Direction::Up, &mut swept);
                    if let Some(first) = lowest {
                        let above = first + 1..run.end;
                        let last = grid.find(x, y, above, open, Direction::Down, &mut swept);
                        grid.cut_run(x, y, first..last.unwrap_or(first) + 1, segment.id);
                    }
                }
                Lean::Changing => {
                    // `find` shows each voxel in turn, as none is ever accepted.
                    grid.find(x, y, run, open, Direction::Up, &mut |z| {
                        if swept(z) {
                            grid.cut(x, y, z, segment.id);
                        }
                        false
                    });
                }
            }
            ControlFlow::Continue(())
        })
    });
}

/// Does the cutter, grown by `margin` mm, touch material that was present
/// just before this segment? Only valid after the whole simulation. Tells a move
/// that only grazes the stock from one in the air.
pub fn touches(grid: &VoxelGrid, segment: &Segment, cutter: &CutterShape, margin: f64) -> bool {
    if segment.path == Path::Unknown {
        return false;
    }
    let sweep = Sweep::new(grid, cutter, margin.max(0.0));
    let found = sweep.groups(&segment.path, |pieces, lean| {
        sweep.columns(pieces, |x, y, run| {
            // The highest voxel of the run that was material and is wanted.
            let highest = |wanted: &mut dyn FnMut(usize) -> bool| {
                grid.find(x, y, run.clone(), segment.id, Direction::Down, wanted)
            };
            let swept = |z| sweep.is_swept(pieces, x, y, z);
            let touched = if lean == Lean::Upright {
                // What is swept reaches up without end, so the highest
                // material is inside if any material is.
                highest(&mut |_| true).is_some_and(swept)
            } else {
                highest(&mut |z| swept(z)).is_some()
            };
            if touched {
                ControlFlow::Break(())
            } else {
                ControlFlow::Continue(())
            }
        })
    });
    found.is_break()
}

impl Piece {
    fn is_upright(&self) -> bool {
        [self.from, self.to]
            .iter()
            .all(|pose| pose.axis[1].abs() <= TINY && pose.axis[2] > 0.0)
    }

    fn keeps_its_tilt(&self) -> bool {
        (1..3).all(|i| (self.from.axis[i] - self.to.axis[i]).abs() <= TINY)
    }

    /// The way of the point `p` of the stock as seen from the tool.
    #[inline]
    fn motion(&self, p: Vec3) -> Motion {
        let (from, to) = (seen(&self.from, p), seen(&self.to, p));
        Motion { from, step: [0, 1, 2].map(|i| to[i] - from[i]) }
    }
}

/// A point of the stock as seen from the tool in this pose, see Motion.
#[inline]
fn seen(pose: &Pose, p: Vec3) -> Vec3 {
    let [dx, dy, dz] = [0, 1, 2].map(|i| p[i] - pose.tip[i]);
    let [_, sin, cos] = pose.axis;
    [dx, cos * dy - sin * dz, sin * dy + cos * dz]
}

impl<'a> Sweep<'a> {
    fn new(grid: &'a VoxelGrid, cutter: &'a CutterShape, margin: f64) -> Sweep<'a> {
        Sweep {
            cutter,
            profile: Profile::new(cutter),
            margin,
            // A little extra for rounding and the curve tolerance.
            reach: cutter.max_radius() + margin + 2.0 * CURVE_TOLERANCE,
            origin: grid.origin(),
            size: grid.size(),
            dims: grid.dims(),
            first: [grid.first_layer(), 0, 0],
        }
    }

    /// Call `visit` with the pieces of the way that can be taken together, and
    /// how the tool leans in them, until it breaks.
    fn groups(
        &self,
        path: &Path,
        visit: impl Fn(&[Piece], Lean) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        let pieces = self.pieces(path);
        // Upright, all that a piece sweeps in a column reaches up without end,
        // so the runs of several pieces join into one. Otherwise they may not.
        // Only a few are joined: the columns of a long path all at once would
        // mostly be far from any one piece.
        let upright = pieces.iter().all(Piece::is_upright);
        pieces.chunks(if upright { 4 } else { 1 }).try_for_each(|group| {
            let lean = if upright {
                Lean::Upright
            } else if group[0].keeps_its_tilt() {
                Lean::Steady
            } else {
                Lean::Changing
            };
            visit(group, lean)
        })
    }

    /// The way cut into equal parts of t, see the top of this file.
    fn pieces(&self, path: &Path) -> Vec<Piece> {
        let poses = [0.0, 0.25, 0.5, 0.75, 1.0].map(|t| path.at(t));
        // The error falls with the square of the number of pieces.
        let curved = (self.stray(&poses) / CURVE_TOLERANCE).sqrt();
        // Long ways are also cut up, so that few columns are far from their
        // piece.
        let [a, b] = [poses[0].tip, poses[4].tip];
        let long = (b[0] - a[0]).hypot(b[1] - a[1]) / (2.0 * self.reach);
        // At most 256, so that a wild way cannot take all memory.
        let count = curved.max(long).ceil().max(1.0).min(256.0) as u32;

        let at = |i: u32| path.at(f64::from(i) / f64::from(count));
        (0..count).map(|i| Piece { from: at(i), to: at(i + 1) }).collect()
    }

    /// How far, mm, a point may be from where linear motion puts it, if the whole
    /// way with these poses at its quarters is taken as one piece.
    fn stray(&self, poses: &[Pose; 5]) -> f64 {
        // The error is affine in the point, so it is largest at a corner of a
        // box around all that is swept.
        let points: Vec<Vec3> = poses.iter().flat_map(|pose| self.axis_ends(pose)).collect();
        let around = [0, 1, 2].map(|i| extent(points.iter().map(|p| p[i]), self.reach));

        let whole = Piece { from: poses[0], to: poses[4] };
        let mut worst_squared: f64 = 0.0;
        for n in 0..8 {
            let corner = [0, 1, 2].map(|i| {
                if n >> i & 1 == 0 {
                    around[i].low
                } else {
                    around[i].high
                }
            });
            let Motion { from, step } = whole.motion(corner);
            for i in 1..4 {
                let is = seen(&poses[i], corner);
                let off = [0, 1, 2].map(|k| is[k] - from[k] - step[k] * i as f64 / 4.0);
                worst_squared = worst_squared.max(off.iter().map(|c| c * c).sum());
            }
        }
        worst_squared.sqrt()
    }

    /// The ends of the part of the tool's axis that matters: from the tip up
    /// to where the cutter has left the grid for good.
    fn axis_ends(&self, pose: &Pose) -> [Vec3; 2] {
        let first_center = self.origin;
        let last_center = [0, 1, 2].map(|i| self.center(i, self.dims[i] - 1));
        // The axis has no X component.
        let top: f64 = (1..3)
            .map(|i| {
                let to = |end: Vec3| (end[i] - pose.tip[i]) * pose.axis[i];
                to(first_center).max(to(last_center))
            })
            .sum::<f64>()
            + self.reach;
        let at = |height: f64| [0, 1, 2].map(|i| pose.tip[i] + pose.axis[i] * height);
        [at(-self.margin), at(top.max(-self.margin))]
    }

    /// The voxels along one axis whose centers are within low..=high.
    fn span(&self, axis: usize, Interval { low, high }: Interval) -> Range<usize> {
        let count = self.dims[axis] as f64;
        let index = |value: f64| (value - self.origin[axis]) / self.size;
        let skipped = self.first[axis] as f64;
        // Clamped while still f64: the values can be far outside the grid.
        let first = (index(low).ceil() - skipped).max(0.0).min(count) as usize;
        let end = (index(high).floor() + 1.0 - skipped).max(0.0).min(count) as usize;
        first..end.max(first)
    }

    /// Where along an axis, in mm, the voxel of this index is.
    fn center(&self, axis: usize, index: usize) -> f64 {
        self.origin[axis] + (self.first[axis] + index) as f64 * self.size
    }

    /// Call `visit` with x, y and the run along Z of every column the pieces may
    /// sweep, the run holding all voxels of it that may be inside, until it
    /// breaks.
    fn columns(
        &self,
        pieces: &[Piece],
        mut visit: impl FnMut(usize, usize, Range<usize>) -> ControlFlow<()>,
    ) -> ControlFlow<()> {
        // The columns of a rectangle around all of the pieces.
        let points: Vec<Vec3> = pieces
            .iter()
            .flat_map(|piece| [piece.from, piece.to])
            .flat_map(|pose| self.axis_ends(&pose))
            .collect();
        let [xs, ys] =
            [0, 1].map(|i| self.span(i, extent(points.iter().map(|p| p[i]), self.reach)));

        for x in xs {
            let px = self.center(0, x);
            for y in ys.clone() {
                let py = self.center(1, y);
                // From the lowest to the highest voxel that any piece may sweep.
                let joined = pieces
                    .iter()
                    .map(|piece| self.run(piece, px, py))
                    .filter(|run| !run.is_empty())
                    .reduce(|a, b| a.start.min(b.start)..a.end.max(b.end));
                if let Some(run) = joined {
                    visit(x, y, run)?;
                }
            }
        }
        ControlFlow::Continue(())
    }

    /// The voxels of the column at (px, py), in mm, that the piece may sweep. In
    /// an upright piece without margin, all of them are swept.
    fn run(&self, piece: &Piece, px: f64, py: f64) -> Range<usize> {
        if self.margin == 0.0 && piece.is_upright() {
            // Seen from height zero, the floor is a height in the grid.
            let floor = self.profile.floor(piece.motion([px, py, 0.0]));
            return floor.map_or(0..0, |height| {
                self.span(2, Interval { low: height, high: f64::INFINITY })
            });
        }

        // How near the axis comes in X, and so how wide the cutter is here.
        let [a, b] = [piece.from, piece.to].map(|pose| pose.tip[0] - px);
        let beside = a.min(b).max(0.0) - a.max(b).min(0.0);
        if beside > self.reach {
            return 0..0;
        }
        let across = (self.reach * self.reach - beside * beside).sqrt();

        // A point of the column at height z is seen from the tool at
        // `value + z * rate`. To be swept it must come within both sides of the
        // cutter and above its tip, each at one end of the piece or the other.
        // That leaves a range of z, maybe a little more than is swept.
        let conditions = [piece.from, piece.to].map(|pose| {
            let at_zero = seen(&pose, [px, py, 0.0]);
            let [_, sin, cos] = pose.axis;
            [
                Linear { value: across - at_zero[1], rate: sin },
                Linear { value: across + at_zero[1], rate: -sin },
                Linear { value: at_zero[2] + self.margin + ON_SURFACE, rate: cos },
            ]
        });
        let mut z = Interval { low: f64::NEG_INFINITY, high: f64::INFINITY };
        for i in 0..3 {
            let either = conditions[0][i].where_positive().join(conditions[1][i].where_positive());
            z = Interval { low: z.low.max(either.low), high: z.high.min(either.high) };
        }
        self.span(2, Interval { low: z.low - TINY, high: z.high + TINY })
    }

    /// Is the voxel within the cutter, or its margin, during one of the pieces?
    fn is_swept(&self, pieces: &[Piece], x: usize, y: usize, z: usize) -> bool {
        let p = [self.center(0, x), self.center(1, y), self.center(2, z)];
        pieces.iter().any(|piece| {
            let motion = piece.motion(p);
            self.profile.floor(motion).is_some_and(|floor| floor <= 0.0)
                || self.margin > 0.0
                    && self.within_margin(motion, Interval { low: 0.0, high: 1.0 })
        })
    }

    /// Does the point come within the margin of the cutter for a t in this range?
    /// The distance to the cutter changes no faster than the point moves, which
    /// rules out whole ranges of t at once; the others are halved.
    fn within_margin(&self, motion: Motion, t: Interval) -> bool {
        let Motion { from, step } = motion;
        let middle = (t.low + t.high) / 2.0;
        let p = [0, 1, 2].map(|i| from[i] + step[i] * middle);
        let radial = p[0].hypot(p[1]);
        // How far the point gets from there, at most, within the range.
        let half = (t.high - t.low) / 2.0 * step.iter().map(|c| c * c).sum::<f64>().sqrt();
        if !self.cutter.contains(radial, p[2], self.margin + half.max(MARGIN_TOLERANCE)) {
            return false;
        }
        half <= MARGIN_TOLERANCE
            || self.cutter.contains(radial, p[2], self.margin + MARGIN_TOLERANCE)
            || self.within_margin(motion, Interval { high: middle, ..t })
            || self.within_margin(motion, Interval { low: middle, ..t })
    }
}

/// The smallest and largest value, widened by `by`.
fn extent(values: impl Iterator<Item = f64>, by: f64) -> Interval {
    let nothing = Interval { low: f64::INFINITY, high: f64::NEG_INFINITY };
    let all = values.fold(nothing, Interval::include);
    Interval { low: all.low - by, high: all.high + by }
}

impl Linear {
    /// The z for which it is zero or more. Empty is (inf, -inf).
    fn where_positive(self) -> Interval {
        let Linear { value, rate } = self;
        if rate > 0.0 {
            Interval { low: -value / rate, high: f64::INFINITY }
        } else if rate < 0.0 {
            Interval { low: f64::NEG_INFINITY, high: -value / rate }
        } else if value >= 0.0 {
            Interval { low: f64::NEG_INFINITY, high: f64::INFINITY }
        } else {
            Interval { low: f64::INFINITY, high: f64::NEG_INFINITY }
        }
    }
}
