//! One segment against the grid: which voxels does it touch.
//!
//! The work is done column by column along Z. The path is first turned into
//! pieces during which every point moves linearly as seen from the tool. The
//! cutter is convex, so with such a motion the best moment has a closed form,
//! and the voxels one piece sweeps in one column are a single run.

use std::ops::Range;

use crate::geom::{Pose, SegmentId, Vec3};
use crate::segment::{Path, Segment};
use crate::tool::CutterShape;
use crate::voxel::VoxelGrid;

/// Remove everything the segment sweeps through.
pub fn cut(grid: &dyn VoxelGrid, segment: &Segment, cutter: &CutterShape) {
    Sweep::new(grid, segment.id, cutter, 0.0, false).run(&segment.path);
}

/// Does the cutter, grown by `margin` mm, touch material that was present
/// just before this segment? Only valid after the whole simulation.
pub fn touches(grid: &dyn VoxelGrid, segment: &Segment, cutter: &CutterShape, margin: f64) -> bool {
    Sweep::new(grid, segment.id, cutter, margin.max(0.0), true).run(&segment.path)
}

/// How far, in mm, a point may stray from linear motion within one piece.
const CURVE_TOLERANCE: f64 = 0.001;
/// Halvings of a curved path, a stop for paths no real program has.
const MAX_DEPTH: u32 = 8;
/// Pieces whose columns are walked together.
const GROUP: usize = 4;
/// Accuracy of the search for a point within the margin, in mm.
const MARGIN_TOLERANCE: f64 = 1e-4;
/// Below this a direction counts as +Z and a motion as none.
const TINY: f64 = 1e-9;

const IDENTITY: Frame = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// Two directions across the tool and the tool's own.
type Frame = [Vec3; 3];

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

/// A part of the path. As seen from the tool, a point of the stock moves in a
/// straight line from its coordinates at the start to those at the end.
struct Piece {
    tips: [Vec3; 2],
    frames: [Frame; 2],
}

impl Piece {
    fn upright(&self) -> bool {
        self.frames == [IDENTITY; 2]
    }

    /// Where a point is, seen from the tool at the start, and how it moves.
    #[inline]
    fn motion(&self, p: Vec3) -> (Vec3, Vec3) {
        let from = coordinates(&self.frames[0], self.tips[0], p);
        let to = coordinates(&self.frames[1], self.tips[1], p);
        (from, sub(to, from))
    }
}

struct Sweep<'a> {
    grid: &'a dyn VoxelGrid,
    id: SegmentId,
    cutter: &'a CutterShape,
    profile: Profile,
    margin: f64,
    /// Look for material instead of removing it.
    find: bool,
    /// Nothing farther than this from the axis is ever swept.
    reach: f64,
    origin: Vec3,
    size: f64,
    dims: [usize; 3],
}

impl<'a> Sweep<'a> {
    fn new(
        grid: &'a dyn VoxelGrid,
        id: SegmentId,
        cutter: &'a CutterShape,
        margin: f64,
        find: bool,
    ) -> Sweep<'a> {
        Sweep {
            grid,
            id,
            cutter,
            profile: Profile::new(cutter),
            margin,
            find,
            // A little extra for rounding and the curve tolerance.
            reach: cutter.max_radius() + margin + 2.0 * CURVE_TOLERANCE,
            origin: grid.origin(),
            size: grid.size(),
            dims: grid.dims(),
        }
    }

    /// True if material was found.
    fn run(&self, path: &Path) -> bool {
        let pieces = self.pieces(path);
        if pieces.iter().all(Piece::upright) {
            self.upright(&pieces)
        } else {
            // Neighboring pieces share most columns, but the columns of a long
            // path taken all at once would be mostly far from any one piece.
            pieces.chunks(GROUP).any(|group| self.tilted(group))
        }
    }

    fn pieces(&self, path: &Path) -> Vec<Piece> {
        match path {
            Path::Straight { start, end } => {
                let frame = frame_for(start.axis);
                vec![Piece { tips: [start.tip, end.tip], frames: [frame; 2] }]
            }
            Path::Curved(_) => {
                let mut pieces = Vec::new();
                self.split(path, [0.0, 1.0], 0, &mut pieces);
                pieces
            }
        }
    }

    /// Halve the part t of the path until each piece is close enough to linear.
    fn split(&self, path: &Path, t: [f64; 2], depth: u32, pieces: &mut Vec<Piece>) {
        let poses: [Pose; 5] =
            [0, 1, 2, 3, 4].map(|i| path.at(t[0] + (t[1] - t[0]) * f64::from(i) / 4.0));
        let mut bounds = Bounds::empty();
        for pose in &poses {
            self.outline(pose.tip, pose.axis).iter().for_each(|&p| bounds.add(p));
        }
        // The part of the grid this piece can reach.
        let Some(corners) = self.clip(&bounds) else { return };

        let (first, last) = (&poses[0], &poses[4]);
        let frame = frame_for(first.axis);
        let piece = Piece {
            tips: [first.tip, last.tip],
            frames: [frame, turned(&frame, first.axis, last.axis)],
        };
        // The largest error, squared. It is affine in the point, so it is
        // largest at a corner.
        let mut worst: f64 = 0.0;
        for i in 1..4 {
            let exact = turned(&frame, first.axis, poses[i].axis);
            for &corner in &corners {
                let (from, step) = piece.motion(corner);
                let is = coordinates(&exact, poses[i].tip, corner);
                let off = sub(is, add(from, scale(step, i as f64 / 4.0)));
                worst = worst.max(dot(off, off));
            }
        }
        // Turned through a right angle or more, the corners can mislead.
        let parts = if !(dot(first.axis, last.axis) > 0.0) {
            2
        } else {
            // The error falls with the square of the number of parts.
            (worst.sqrt() / CURVE_TOLERANCE).sqrt().ceil().min(8.0) as u32
        };
        if parts <= 1 || depth == MAX_DEPTH {
            pieces.push(piece);
        } else {
            let at = |i| t[0] + (t[1] - t[0]) * f64::from(i) / f64::from(parts);
            for i in 0..parts {
                self.split(path, [at(i), at(i + 1)], depth + 1, pieces);
            }
        }
    }

    /// The ends of the part of the tool's axis that matters: from the tip up
    /// to where the cutter has left the grid for good.
    fn outline(&self, tip: Vec3, axis: Vec3) -> [Vec3; 2] {
        let end = self.origin;
        let far = [0, 1, 2].map(|i| end[i] + (self.dims[i] - 1) as f64 * self.size);
        let top: f64 = (0..3)
            .map(|i| ((end[i] - tip[i]) * axis[i]).max((far[i] - tip[i]) * axis[i]))
            .sum::<f64>()
            + self.reach;
        [-self.margin, top.max(-self.margin)].map(|height| add(tip, scale(axis, height)))
    }

    /// The corners of the part of the grid within reach of a box around the
    /// axis, or None.
    fn clip(&self, bounds: &Bounds) -> Option<[Vec3; 8]> {
        let mut limits = [[0.0; 2]; 3];
        for (i, limit) in limits.iter_mut().enumerate() {
            let far = self.origin[i] + (self.dims[i] - 1) as f64 * self.size;
            let low = (bounds.min[i] - self.reach).max(self.origin[i]);
            let high = (bounds.max[i] + self.reach).min(far);
            if !(low <= high) {
                return None;
            }
            *limit = [low, high];
        }
        Some([0, 1, 2, 3, 4, 5, 6, 7].map(|n| [0, 1, 2].map(|i| limits[i][n >> i & 1])))
    }

    /// The voxels along one axis whose centers are within low..=high.
    fn span(&self, axis: usize, low: f64, high: f64) -> Range<usize> {
        let count = self.dims[axis] as f64;
        let index = |value: f64| (value - self.origin[axis]) / self.size;
        // Clamped while still f64: the values can be far outside the grid.
        let first = index(low).ceil().max(0.0).min(count) as usize;
        let end = (index(high).floor() + 1.0).max(0.0).min(count) as usize;
        first..end.max(first)
    }

    fn center(&self, axis: usize, index: usize) -> f64 {
        self.origin[axis] + index as f64 * self.size
    }

    /// The Y range of the columns in slice x that the swept axis comes near.
    /// `points` span the area the axis sweeps, seen from above.
    fn row(&self, points: &[Vec3], x: f64) -> Range<usize> {
        let (left, right) = (x - self.reach, x + self.reach);
        let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
        // Every edge of the area's hull is one of these.
        for (i, &p) in points.iter().enumerate() {
            for &q in &points[i..] {
                let dx = q[0] - p[0];
                let (from, to) = if dx.abs() > TINY {
                    let (a, b) = ((left - p[0]) / dx, (right - p[0]) / dx);
                    (a.min(b).max(0.0), a.max(b).min(1.0))
                } else if p[0] >= left && p[0] <= right {
                    (0.0, 1.0)
                } else {
                    continue;
                };
                if from <= to {
                    for t in [from, to] {
                        let y = p[1] + (q[1] - p[1]) * t;
                        low = low.min(y);
                        high = high.max(y);
                    }
                }
            }
        }
        self.span(1, low - self.reach, high + self.reach)
    }

    fn columns_along_x(&self, points: &[Vec3]) -> Range<usize> {
        let low = points.iter().fold(f64::INFINITY, |low, p| low.min(p[0]));
        let high = points.iter().fold(f64::NEG_INFINITY, |high, p| high.max(p[0]));
        self.span(0, low - self.reach, high + self.reach)
    }

    /// All pieces at once: in each column, everything from a floor upward.
    fn upright(&self, pieces: &[Piece]) -> bool {
        let bottom = pieces
            .iter()
            .flat_map(|piece| piece.tips)
            .fold(f64::INFINITY, |low, tip| low.min(tip[2]));
        for x in hull(pieces.iter().map(|piece| self.columns_along_x(&piece.tips))) {
            let px = self.center(0, x);
            for y in hull(pieces.iter().map(|piece| self.row(&piece.tips, px))) {
                let py = self.center(1, y);
                let found = if self.margin == 0.0 {
                    let floor = pieces.iter().filter_map(|piece| {
                        let [from, to] = piece.tips;
                        let a = [px - from[0], py - from[1]];
                        let e = [from[0] - to[0], from[1] - to[1]];
                        self.profile.lowest(a, e, from[2], to[2] - from[2])
                    });
                    let floor = floor.fold(f64::INFINITY, f64::min);
                    self.apply(x, y, self.span(2, floor, f64::INFINITY))
                } else {
                    // What is swept reaches up without end, so the highest
                    // material is inside if any material is.
                    let range = self.span(2, bottom - self.margin, f64::INFINITY);
                    range.rev().find(|&z| self.present(x, y, z)).map_or(false, |z| {
                        let p = [px, py, self.center(2, z)];
                        pieces.iter().any(|piece| self.hit(piece.motion(p)))
                    })
                };
                if found {
                    return true;
                }
            }
        }
        false
    }

    /// What each piece can reach, as points spanning it.
    fn area(&self, piece: &Piece) -> [Vec3; 4] {
        let [a, b] = self.outline(piece.tips[0], piece.frames[0][2]);
        let [c, d] = self.outline(piece.tips[1], piece.frames[1][2]);
        [a, b, c, d]
    }

    fn tilted(&self, pieces: &[Piece]) -> bool {
        let areas: Vec<([Vec3; 4], [f64; 2])> = pieces
            .iter()
            .map(|piece| {
                let points = self.area(piece);
                let mut bounds = Bounds::empty();
                points.iter().for_each(|&p| bounds.add(p));
                (points, [bounds.min[2] - self.reach, bounds.max[2] + self.reach])
            })
            .collect();
        let slices = hull(areas.iter().map(|(points, _)| self.columns_along_x(points)));
        for x in slices {
            let px = self.center(0, x);
            for y in hull(areas.iter().map(|(points, _)| self.row(points, px))) {
                let py = self.center(1, y);
                // Runs of neighboring pieces mostly overlap, so join them.
                let mut run = 0..0;
                for (piece, &(_, limits)) in pieces.iter().zip(&areas) {
                    let Some(range) = self.column(piece, px, py, limits) else { continue };
                    if run.start <= range.start && range.end <= run.end {
                        continue;
                    }
                    let Some(found) = self.swept(piece, x, y, range) else { continue };
                    if found.start <= run.end && run.start <= found.end && !run.is_empty() {
                        run = run.start.min(found.start)..run.end.max(found.end);
                    } else if self.apply(x, y, std::mem::replace(&mut run, found)) {
                        return true;
                    }
                }
                if self.apply(x, y, run) {
                    return true;
                }
            }
        }
        false
    }

    /// The voxels of a column that a tilted piece might sweep.
    fn column(&self, piece: &Piece, px: f64, py: f64, limits: [f64; 2]) -> Option<Range<usize>> {
        // At height z the point is at a + z b and moves by c + z g.
        let (a, c) = piece.motion([px, py, 0.0]);
        let b = [0, 1, 2].map(|i| piece.frames[0][i][2]);
        let g = [0, 1, 2].map(|i| piece.frames[1][i][2] - b[i]);
        let [mut low, mut high] = limits;
        // The motion depends a little on z while the tool turns. Allow for
        // that over low..high, then again over the narrower range.
        let passes = if g == [0.0; 3] { 1 } else { 2 };
        for _ in 0..passes {
            let (middle, half) = ((low + high) / 2.0, (high - low) / 2.0);
            let step = add(c, scale(g, middle));
            let radius = self.reach + g[0].hypot(g[1]) * half;
            let near = near_segment([a[0], a[1]], [b[0], b[1]], [step[0], step[1]], radius)?;
            // Not below the tip.
            let spare = a[2] + step[2].max(0.0) + g[2].abs() * half + self.margin + TINY;
            let above = at_least_zero(spare, b[2])?;
            low = low.max(near.0).max(above.0);
            high = high.min(near.1).min(above.1);
            if !(low <= high) {
                return None;
            }
        }
        let range = self.span(2, low - TINY, high + TINY);
        (!range.is_empty()).then_some(range)
    }

    /// The swept voxels of a column are one run, so only its ends are sought.
    fn swept(
        &self,
        piece: &Piece,
        x: usize,
        y: usize,
        mut range: Range<usize>,
    ) -> Option<Range<usize>> {
        let (px, py) = (self.center(0, x), self.center(1, y));
        let inside = |z| self.hit(piece.motion([px, py, self.center(2, z)]));
        if self.find {
            // Only material matters, and it often settles the question alone.
            let top = range.clone().rev().find(|&z| self.present(x, y, z))?;
            if inside(top) {
                return Some(top..top + 1);
            }
            let bottom = range.clone().find(|&z| self.present(x, y, z))?;
            range = bottom..top;
        }
        let first = range.clone().find(|&z| inside(z))?;
        let last = (first + 1..range.end).rev().find(|&z| inside(z)).unwrap_or(first);
        Some(first..last + 1)
    }

    /// Is the point within the cutter, or its margin, during the motion?
    fn hit(&self, (from, step): (Vec3, Vec3)) -> bool {
        let lowest =
            self.profile.lowest([from[0], from[1]], [step[0], step[1]], -from[2], -step[2]);
        if lowest.map_or(false, |lowest| lowest <= 0.0) {
            return true;
        }
        self.margin > 0.0 && self.within_margin(from, step, [0.0, 1.0])
    }

    /// The distance to the cutter changes no faster than the point moves, which
    /// rules out whole ranges of t at once.
    fn within_margin(&self, from: Vec3, step: Vec3, t: [f64; 2]) -> bool {
        let middle = (t[0] + t[1]) / 2.0;
        let p = add(from, scale(step, middle));
        let radial = p[0].hypot(p[1]);
        let half = (t[1] - t[0]) / 2.0 * dot(step, step).sqrt();
        if !self.cutter.contains(radial, p[2], self.margin + half.max(MARGIN_TOLERANCE)) {
            return false;
        }
        half <= MARGIN_TOLERANCE
            || self.cutter.contains(radial, p[2], self.margin + MARGIN_TOLERANCE)
            || self.within_margin(from, step, [t[0], middle])
            || self.within_margin(from, step, [middle, t[1]])
    }

    fn present(&self, x: usize, y: usize, z: usize) -> bool {
        self.grid.present(x, y, z, self.id)
    }

    /// Cut a run of a column, or look for material in it.
    #[inline]
    fn apply(&self, x: usize, y: usize, mut range: Range<usize>) -> bool {
        if self.find {
            return range.any(|z| self.present(x, y, z));
        }
        for z in range {
            // Reading first is much cheaper than an atomic update, and most
            // voxels have been cut by a neighboring segment already.
            if self.grid.get(x, y, z) > self.id {
                self.grid.cut(x, y, z, self.id);
            }
        }
        false
    }
}

struct Bounds {
    min: Vec3,
    max: Vec3,
}

impl Bounds {
    fn empty() -> Bounds {
        Bounds { min: [f64::INFINITY; 3], max: [f64::NEG_INFINITY; 3] }
    }

    fn add(&mut self, p: Vec3) {
        for i in 0..3 {
            self.min[i] = self.min[i].min(p[i]);
            self.max[i] = self.max[i].max(p[i]);
        }
    }
}

/// The smallest range holding all of them.
fn hull(ranges: impl Iterator<Item = Range<usize>>) -> Range<usize> {
    ranges
        .filter(|range| !range.is_empty())
        .reduce(|a, b| a.start.min(b.start)..a.end.max(b.end))
        .unwrap_or(0..0)
}

/// The z for which `value + z * rate >= 0`.
fn at_least_zero(value: f64, rate: f64) -> Option<(f64, f64)> {
    if rate > TINY {
        Some((-value / rate, f64::INFINITY))
    } else if rate < -TINY {
        Some((f64::NEG_INFINITY, -value / rate))
    } else {
        // Over a grid such a rate changes nothing that matters.
        (value >= -1e-6).then_some((f64::NEG_INFINITY, f64::INFINITY))
    }
}

/// The z for which the 2D point a + z b is within `radius` of the segment from
/// 0 to -step: two discs and a rectangle, together convex.
fn near_segment(a: [f64; 2], b: [f64; 2], step: [f64; 2], radius: f64) -> Option<(f64, f64)> {
    let disc = |a: [f64; 2]| {
        let square = b[0] * b[0] + b[1] * b[1];
        let slack = radius * radius - (a[0] * a[0] + a[1] * a[1]);
        if square <= TINY * TINY {
            return (slack >= 0.0).then_some((f64::NEG_INFINITY, f64::INFINITY));
        }
        let middle = -(a[0] * b[0] + a[1] * b[1]) / square;
        let cross = (a[0] * b[1] - a[1] * b[0]) / square.sqrt();
        let half = ((radius * radius - cross * cross) / square).sqrt();
        // NaN when the line misses.
        (half >= 0.0).then_some((middle - half, middle + half))
    };
    let rectangle = || {
        let length = step[0].hypot(step[1]);
        if !(length > TINY) {
            return None;
        }
        let along = [-step[0] / length, -step[1] / length];
        let s = (a[0] * along[0] + a[1] * along[1], b[0] * along[0] + b[1] * along[1]);
        let w = (a[0] * along[1] - a[1] * along[0], b[0] * along[1] - b[1] * along[0]);
        let limits = [
            at_least_zero(s.0, s.1)?,
            at_least_zero(length - s.0, -s.1)?,
            at_least_zero(radius + w.0, w.1)?,
            at_least_zero(radius - w.0, -w.1)?,
        ];
        let (low, high) = limits
            .into_iter()
            .fold((f64::NEG_INFINITY, f64::INFINITY), |a, b| (a.0.max(b.0), a.1.min(b.1)));
        (low <= high).then_some((low, high))
    };
    [disc(a), disc([a[0] + step[0], a[1] + step[1]]), rectangle()]
        .into_iter()
        .flatten()
        .reduce(|a, b| (a.0.min(b.0), a.1.max(b.1)))
}

/// Some frame whose third direction is the tool's.
fn frame_for(axis: Vec3) -> Frame {
    if axis[0].abs() <= TINY && axis[1].abs() <= TINY && axis[2] > 0.0 {
        return IDENTITY;
    }
    let other = if axis[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    let first = cross(other, axis);
    let first = scale(first, 1.0 / dot(first, first).sqrt());
    [first, cross(axis, first), axis]
}

/// The frame after the smallest rotation that takes `from` to `to`.
fn turned(frame: &Frame, from: Vec3, to: Vec3) -> Frame {
    if frame_for(to) == IDENTITY && *frame == IDENTITY {
        return IDENTITY;
    }
    let (w, c) = (cross(from, to), dot(from, to));
    let turn = |v| {
        add(add(scale(v, c), cross(w, v)), scale(w, dot(w, v) / (1.0 + c).max(TINY)))
    };
    [turn(frame[0]), turn(frame[1]), to]
}

fn coordinates(frame: &Frame, tip: Vec3, p: Vec3) -> Vec3 {
    let d = sub(p, tip);
    [dot(frame[0], d), dot(frame[1], d), dot(frame[2], d)]
}

fn add(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn scale(a: Vec3, s: f64) -> Vec3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
