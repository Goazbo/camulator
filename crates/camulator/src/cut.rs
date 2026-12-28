//! One segment against the grid: which voxels does it touch.
//!
//! The tool only leans in the YZ plane, so in a slice of the grid with fixed X
//! it has one angle. The path is turned into pieces during which every point
//! moves linearly as seen from the tool. The cutter is convex, so with such a
//! motion the best moment of a point has a closed form. Where the tilt is the
//! same at both ends of a piece, the voxels it sweeps in a column along Z are
//! also a single run. Where the tilt changes, a point moves the farther the
//! higher it is, and they need not be: each is then tested by itself.

mod profile;

use std::ops::Range;

use self::profile::Profile;
use crate::geom::{Interval, Pose, Vec3, ON_SURFACE};
use crate::segment::{Path, Segment};
use crate::tool::CutterShape;
use crate::voxel::{Direction, VoxelGrid};

/// Remove everything the segment sweeps through.
pub fn cut(grid: &VoxelGrid, segment: &Segment, cutter: &CutterShape) {
    if segment.path == Path::Unknown {
        return;
    }
    let sweep = Sweep::new(grid, cutter, 0.0);
    sweep.parts(&segment.path, |pieces, upright| {
        // Pieces that are not upright come one at a time.
        let tilting = !upright && !same_tilt(&pieces[0]);
        sweep.columns(pieces, |x, y, mut run| {
            // Only what no earlier segment has cut is of interest.
            let open = segment.id + 1;
            if tilting {
                grid.find(x, y, run, open, Direction::Up, &mut |z| {
                    if sweep.hit(pieces, x, y, z) {
                        grid.cut(x, y, z, segment.id);
                    }
                    false
                });
                return false;
            }
            if !upright {
                // One run, so only the ends of what is left of it are sought.
                let mut inside = |z| sweep.hit(pieces, x, y, z);
                let first = grid.find(x, y, run.clone(), open, Direction::Up, &mut inside);
                let Some(first) = first else { return false };
                let last = grid.find(x, y, first + 1..run.end, open, Direction::Down, &mut inside);
                run = first..last.unwrap_or(first) + 1;
            }
            grid.cut_run(x, y, run, segment.id);
            false
        })
    });
}

/// Does the cutter, grown by `margin` mm, touch material that was present
/// just before this segment? Only valid after the whole simulation.
pub fn touches(grid: &VoxelGrid, segment: &Segment, cutter: &CutterShape, margin: f64) -> bool {
    if segment.path == Path::Unknown {
        return false;
    }
    let sweep = Sweep::new(grid, cutter, margin.max(0.0));
    sweep.parts(&segment.path, |pieces, upright| {
        sweep.columns(pieces, |x, y, run| {
            let present = |wanted: &mut dyn FnMut(usize) -> bool| {
                grid.find(x, y, run.clone(), segment.id, Direction::Down, wanted)
            };
            if upright {
                // What is swept reaches up without end, so the highest
                // material is inside if any material is.
                present(&mut |_| true).map_or(false, |z| sweep.hit(pieces, x, y, z))
            } else {
                present(&mut |z| sweep.hit(pieces, x, y, z)).is_some()
            }
        })
    })
}

/// How far, in mm, a point may stray from linear motion within one piece.
pub(crate) const CURVE_TOLERANCE: f64 = 0.001;
/// Accuracy of the search for a point within the margin, in mm.
const MARGIN_TOLERANCE: f64 = 1e-4;
/// Below this a direction counts as +Z and a motion as none.
const TINY: f64 = 1e-9;

/// A part of the path, by the poses at its ends. As seen from the tool, a point
/// of the stock moves in a straight line between them.
type Piece = [Pose; 2];

fn upright(piece: &Piece) -> bool {
    piece.iter().all(|pose| pose.axis[1].abs() <= TINY && pose.axis[2] > 0.0)
}

fn same_tilt([from, to]: &Piece) -> bool {
    (1..3).all(|i| (from.axis[i] - to.axis[i]).abs() <= TINY)
}

/// A point as seen from the tool: across it in X, across it in the YZ plane,
/// and along it.
#[inline]
fn seen(pose: &Pose, p: Vec3) -> Vec3 {
    let [dx, dy, dz] = [0, 1, 2].map(|i| p[i] - pose.tip[i]);
    let [_, sin, cos] = pose.axis;
    [dx, cos * dy - sin * dz, sin * dy + cos * dz]
}

/// Where a point is, seen from the tool at the start, and how it moves.
#[inline]
fn motion(piece: &Piece, p: Vec3) -> (Vec3, Vec3) {
    let (from, to) = (seen(&piece[0], p), seen(&piece[1], p));
    (from, [0, 1, 2].map(|i| to[i] - from[i]))
}

struct Sweep<'a> {
    cutter: &'a CutterShape,
    profile: Profile,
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

    /// Call `visit` with the pieces of the path that can be taken together,
    /// and whether the tool is upright in them, until it returns true.
    fn parts(&self, path: &Path, visit: impl Fn(&[Piece], bool) -> bool) -> bool {
        let pieces = self.pieces(path);
        // Upright, all that a piece sweeps in a column reaches up without end,
        // so the runs of several pieces join into one. Otherwise they may not.
        // Only a few are joined: the columns of a long path all at once would
        // mostly be far from any one piece.
        let joined = pieces.iter().all(upright);
        pieces.chunks(if joined { 4 } else { 1 }).any(|group| visit(group, joined))
    }

    fn pieces(&self, path: &Path) -> Vec<Piece> {
        let poses = [0.0, 0.25, 0.5, 0.75, 1.0].map(|t| path.at(t));
        // The largest error of a single piece. It is affine in the point, so it
        // is largest at a corner of a box around all that is swept.
        let points: Vec<Vec3> = poses.iter().flat_map(|pose| self.outline(pose)).collect();
        let limits: [[f64; 2]; 3] =
            [0, 1, 2].map(|i| extent(points.iter().map(|p| p[i]), self.reach).into());
        let mut worst: f64 = 0.0;
        for n in 0..8 {
            let corner = [0, 1, 2].map(|i| limits[i][n >> i & 1]);
            let (from, step) = motion(&[poses[0], poses[4]], corner);
            for i in 1..4 {
                let is = seen(&poses[i], corner);
                let off = [0, 1, 2].map(|k| is[k] - from[k] - step[k] * i as f64 / 4.0);
                worst = worst.max(off.iter().map(|c| c * c).sum());
            }
        }
        // The error falls with the square of the number of pieces. Long paths
        // are also cut up, so that few columns are far from their piece.
        let [a, b] = [poses[0].tip, poses[4].tip];
        let long = (b[0] - a[0]).hypot(b[1] - a[1]) / (2.0 * self.reach);
        let curved = (worst.sqrt() / CURVE_TOLERANCE).sqrt();
        let count = curved.max(long).ceil().max(1.0).min(256.0) as u32;
        let at = |i: u32| path.at(f64::from(i) / f64::from(count));
        (0..count).map(|i| [at(i), at(i + 1)]).collect()
    }

    /// The ends of the part of the tool's axis that matters: from the tip up
    /// to where the cutter has left the grid for good.
    fn outline(&self, pose: &Pose) -> [Vec3; 2] {
        let near = self.origin;
        let far = [0, 1, 2].map(|i| self.center(i, self.dims[i] - 1));
        // The axis has no X component.
        let top: f64 = (1..3)
            .map(|i| {
                let to = |end: Vec3| (end[i] - pose.tip[i]) * pose.axis[i];
                to(near).max(to(far))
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

    fn center(&self, axis: usize, index: usize) -> f64 {
        self.origin[axis] + (self.first[axis] + index) as f64 * self.size
    }

    /// Call `visit` with every column the pieces may sweep and the voxels of it
    /// that may be inside, until it returns true.
    fn columns(
        &self,
        pieces: &[Piece],
        mut visit: impl FnMut(usize, usize, Range<usize>) -> bool,
    ) -> bool {
        let points: Vec<Vec3> =
            pieces.iter().flatten().flat_map(|pose| self.outline(pose)).collect();
        let [xs, ys] =
            [0, 1].map(|i| self.span(i, extent(points.iter().map(|p| p[i]), self.reach)));
        for x in xs {
            let px = self.center(0, x);
            for y in ys.clone() {
                let py = self.center(1, y);
                let run = pieces
                    .iter()
                    .map(|piece| self.run(piece, px, py))
                    .filter(|run| !run.is_empty())
                    .reduce(|a, b| a.start.min(b.start)..a.end.max(b.end));
                if run.map_or(false, |swept| visit(x, y, swept)) {
                    return true;
                }
            }
        }
        false
    }

    /// The voxels of a column that the piece may sweep. All are swept in an
    /// upright piece without margin.
    fn run(&self, piece: &Piece, px: f64, py: f64) -> Range<usize> {
        if self.margin == 0.0 && upright(piece) {
            // Seen from height zero, the floor is a height in the grid.
            let floor = self.floor(motion(piece, [px, py, 0.0]));
            return floor.map_or(0..0, |height| {
                self.span(2, Interval { low: height, high: f64::INFINITY })
            });
        }
        // How near the axis comes in X, and so how wide the cutter is here.
        let [a, b] = piece.map(|pose| pose.tip[0] - px);
        let beside = a.min(b).max(0.0) - a.max(b).min(0.0);
        if beside > self.reach {
            return 0..0;
        }
        let across = (self.reach * self.reach - beside * beside).sqrt();
        // At height z the point is seen at `value + z * rate`. It must come
        // within the cutter's sides and above its tip, at one end or the other.
        let ends = piece.map(|pose| {
            let v = seen(&pose, [px, py, 0.0]);
            let [_, sin, cos] = pose.axis;
            [(across - v[1], sin), (across + v[1], -sin), (v[2] + self.margin + ON_SURFACE, cos)]
        });
        let mut z = Interval { low: f64::NEG_INFINITY, high: f64::INFINITY };
        for i in 0..3 {
            let either = at_least_zero(ends[0][i]).join(at_least_zero(ends[1][i]));
            z = Interval { low: z.low.max(either.low), high: z.high.min(either.high) };
        }
        self.span(2, Interval { low: z.low - TINY, high: z.high + TINY })
    }

    /// The height, seen from the point, above which the piece sweeps the point
    /// at `from` moving by `step`: at or below zero, it is swept.
    #[inline]
    fn floor(&self, (from, step): (Vec3, Vec3)) -> Option<f64> {
        self.profile.lowest([from[0], from[1]], [step[0], step[1]], -from[2], -step[2])
    }

    /// Is the voxel within the cutter, or its margin, during the motion?
    fn hit(&self, pieces: &[Piece], x: usize, y: usize, z: usize) -> bool {
        let p = [self.center(0, x), self.center(1, y), self.center(2, z)];
        pieces.iter().any(|piece| {
            let (from, step) = motion(piece, p);
            self.floor((from, step)).map_or(false, |floor| floor <= 0.0)
                || self.margin > 0.0 && self.within_margin(from, step, Interval { low: 0.0, high: 1.0 })
        })
    }

    /// The distance to the cutter changes no faster than the point moves, which
    /// rules out whole ranges of t at once.
    fn within_margin(&self, from: Vec3, step: Vec3, t: Interval) -> bool {
        let middle = (t.low + t.high) / 2.0;
        let p = [0, 1, 2].map(|i| from[i] + step[i] * middle);
        let radial = p[0].hypot(p[1]);
        let half = (t.high - t.low) / 2.0 * step.iter().map(|c| c * c).sum::<f64>().sqrt();
        if !self.cutter.contains(radial, p[2], self.margin + half.max(MARGIN_TOLERANCE)) {
            return false;
        }
        half <= MARGIN_TOLERANCE
            || self.cutter.contains(radial, p[2], self.margin + MARGIN_TOLERANCE)
            || self.within_margin(from, step, Interval { high: middle, ..t })
            || self.within_margin(from, step, Interval { low: middle, ..t })
    }
}

/// The smallest and largest value, widened by `by`.
fn extent(values: impl Iterator<Item = f64>, by: f64) -> Interval {
    let nothing = Interval { low: f64::INFINITY, high: f64::NEG_INFINITY };
    let all = values.fold(nothing, Interval::include);
    Interval { low: all.low - by, high: all.high + by }
}

/// The z for which `value + z * rate >= 0`. Empty is (inf, -inf).
fn at_least_zero((value, rate): (f64, f64)) -> Interval {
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
