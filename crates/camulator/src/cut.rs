//! One segment against the grid: which voxels does it touch.
//!
//! The tool only leans in the YZ plane, so in a slice of the grid with fixed X
//! it has one angle. The path is turned into pieces during which every point
//! moves linearly as seen from the tool. The cutter is convex, so with such a
//! motion the best moment has a closed form, and the voxels one piece sweeps in
//! a column along Z are a single run.

use std::ops::Range;

use crate::geom::{Pose, Vec3};
use crate::segment::{Path, Segment};
use crate::tool::CutterShape;
use crate::voxel::VoxelGrid;

/// Remove everything the segment sweeps through.
pub fn cut(grid: &dyn VoxelGrid, segment: &Segment, cutter: &CutterShape) {
    if segment.path == Path::Unknown {
        return;
    }
    let sweep = Sweep::new(grid, cutter, 0.0);
    sweep.parts(&segment.path, |pieces, upright| {
        sweep.columns(pieces, |x, y, mut run| {
            // Reading is much cheaper than an atomic update, and most voxels
            // have been cut by a neighboring segment already.
            let open = |z: &usize| grid.get(x, y, *z) > segment.id;
            if !upright {
                // One run, so only its ends are sought.
                let inside = |z: &usize| open(z) && sweep.hit(pieces, x, y, *z);
                let Some(first) = run.clone().find(inside) else { return false };
                let last = (first + 1..run.end).rev().find(inside).unwrap_or(first);
                run = first..last + 1;
            }
            run.filter(open).for_each(|z| grid.cut(x, y, z, segment.id));
            false
        })
    });
}

/// Does the cutter, grown by `margin` mm, touch material that was present
/// just before this segment? Only valid after the whole simulation.
pub fn touches(grid: &dyn VoxelGrid, segment: &Segment, cutter: &CutterShape, margin: f64) -> bool {
    if segment.path == Path::Unknown {
        return false;
    }
    let sweep = Sweep::new(grid, cutter, margin.max(0.0));
    sweep.parts(&segment.path, |pieces, upright| {
        sweep.columns(pieces, |x, y, run| {
            let mut present = run.rev().filter(|&z| grid.present(x, y, z, segment.id));
            if upright {
                // What is swept reaches up without end, so the highest
                // material is inside if any material is.
                present.next().map_or(false, |z| sweep.hit(pieces, x, y, z))
            } else {
                present.any(|z| sweep.hit(pieces, x, y, z))
            }
        })
    })
}

/// How far, in mm, a point may stray from linear motion within one piece.
const CURVE_TOLERANCE: f64 = 0.001;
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

/// The lower surface of the cutter: the height above the tip at each radius.
/// Flat up to `flat`, a sphere up to `join`, a cone up to `radius`.
struct Profile {
    radius: f64,
    flat: f64,
    sphere: f64,
    join: f64,
    join_height: f64,
    /// Rise of the cone per mm outward.
    slope: f64,
}

impl Profile {
    fn new(cutter: &CutterShape) -> Profile {
        let radius = cutter.max_radius();
        let flat_to = |flat, slope| Profile {
            radius,
            flat,
            sphere: 0.0,
            join: flat,
            join_height: 0.0,
            slope,
        };
        let half = |angle: f64| (angle / 2.0).to_radians();
        match *cutter {
            CutterShape::Flat { .. } => flat_to(radius, 0.0),
            CutterShape::Ball { .. } => {
                Profile { sphere: radius, join: radius, ..flat_to(0.0, 0.0) }
            }
            CutterShape::V { angle, tip_diameter, .. } => {
                flat_to(tip_diameter / 2.0, 1.0 / half(angle).tan())
            }
            CutterShape::TaperedBall { angle, tip_radius, .. } => Profile {
                sphere: tip_radius,
                join: tip_radius * half(angle).cos(),
                join_height: tip_radius * (1.0 - half(angle).sin()),
                ..flat_to(0.0, 1.0 / half(angle).tan())
            },
        }
    }

    fn height(&self, radial: f64) -> f64 {
        if radial <= self.flat {
            0.0
        } else if radial <= self.join {
            self.sphere - (self.sphere * self.sphere - radial * radial).max(0.0).sqrt()
        } else {
            self.join_height + (radial - self.join) * self.slope
        }
    }

    /// A column passes the axis at distance `c`, and the tip climbs `k` mm per
    /// mm along the path. Where along the path, measured from the closest
    /// approach and toward the lower tip, does the surface reach lowest?
    fn lowest_at(&self, c: f64, k: f64) -> f64 {
        if k == 0.0 {
            return 0.0;
        }
        if self.sphere > 0.0 && c < self.join {
            let s = k * ((self.sphere * self.sphere - c * c) / (1.0 + k * k)).sqrt();
            if c * c + s * s <= self.join * self.join {
                return s;
            }
        }
        let on_cone = if k < self.slope {
            k * c / (self.slope * self.slope - k * k).sqrt()
        } else {
            f64::INFINITY
        };
        on_cone.max((self.join * self.join - c * c).max(0.0).sqrt())
    }

    /// The column is at `a` from the axis, moving by `e` over the piece, while
    /// the tip goes from height z0 to z0 + dz. The lowest height the cutter
    /// reaches in the column; everything above it is swept too.
    #[inline]
    fn lowest(&self, a: [f64; 2], e: [f64; 2], z0: f64, dz: f64) -> Option<f64> {
        let length = (e[0] * e[0] + e[1] * e[1]).sqrt();
        if !(length > TINY) {
            let radial = (a[0] * a[0] + a[1] * a[1]).sqrt();
            return (radial <= self.radius).then(|| z0 + dz.min(0.0) + self.height(radial));
        }
        let c = (a[0] * e[1] - a[1] * e[0]).abs() / length;
        if !(c <= self.radius) {
            return None;
        }
        let half = (self.radius * self.radius - c * c).sqrt();
        // Position along the path, 0 at the closest approach.
        let start = (a[0] * e[0] + a[1] * e[1]) / length;
        let (low, high) = (start.max(-half), (start + length).min(half));
        if low > high {
            return None;
        }
        // Convex, so the best allowed place is the one nearest the best one.
        let best = self.lowest_at(c, (dz / length).abs());
        let s = if dz > 0.0 { -best } else { best }.max(low).min(high);
        let radial = (c * c + s * s).sqrt().min(self.radius);
        Some(z0 + dz * ((s - start) / length) + self.height(radial))
    }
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
    fn new(grid: &'a dyn VoxelGrid, cutter: &'a CutterShape, margin: f64) -> Sweep<'a> {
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
        let limits = [0, 1, 2].map(|i| extent(points.iter().map(|p| p[i]), self.reach));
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
    fn span(&self, axis: usize, [low, high]: [f64; 2]) -> Range<usize> {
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
                if run.map_or(false, |run| visit(x, y, run)) {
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
            return floor.map_or(0..0, |floor| self.span(2, [floor, f64::INFINITY]));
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
            [(across - v[1], sin), (across + v[1], -sin), (v[2] + self.margin + TINY, cos)]
        });
        let mut z = [f64::NEG_INFINITY, f64::INFINITY];
        for i in 0..3 {
            let [a, b] = [at_least_zero(ends[0][i]), at_least_zero(ends[1][i])];
            z = [z[0].max(a[0].min(b[0])), z[1].min(a[1].max(b[1]))];
        }
        self.span(2, [z[0] - TINY, z[1] + TINY])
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
                || self.margin > 0.0 && self.within_margin(from, step, [0.0, 1.0])
        })
    }

    /// The distance to the cutter changes no faster than the point moves, which
    /// rules out whole ranges of t at once.
    fn within_margin(&self, from: Vec3, step: Vec3, t: [f64; 2]) -> bool {
        let middle = (t[0] + t[1]) / 2.0;
        let p = [0, 1, 2].map(|i| from[i] + step[i] * middle);
        let radial = p[0].hypot(p[1]);
        let half = (t[1] - t[0]) / 2.0 * step.iter().map(|c| c * c).sum::<f64>().sqrt();
        if !self.cutter.contains(radial, p[2], self.margin + half.max(MARGIN_TOLERANCE)) {
            return false;
        }
        half <= MARGIN_TOLERANCE
            || self.cutter.contains(radial, p[2], self.margin + MARGIN_TOLERANCE)
            || self.within_margin(from, step, [t[0], middle])
            || self.within_margin(from, step, [middle, t[1]])
    }
}

/// The smallest and largest value, widened by `by`.
fn extent(values: impl Iterator<Item = f64>, by: f64) -> [f64; 2] {
    let [low, high] = values
        .fold([f64::INFINITY, f64::NEG_INFINITY], |[low, high], v| [low.min(v), high.max(v)]);
    [low - by, high + by]
}

/// The z for which `value + z * rate >= 0`. Empty is (inf, -inf).
fn at_least_zero((value, rate): (f64, f64)) -> [f64; 2] {
    if rate > 0.0 {
        [-value / rate, f64::INFINITY]
    } else if rate < 0.0 {
        [f64::NEG_INFINITY, -value / rate]
    } else if value >= 0.0 {
        [f64::NEG_INFINITY, f64::INFINITY]
    } else {
        [f64::INFINITY, f64::NEG_INFINITY]
    }
}
