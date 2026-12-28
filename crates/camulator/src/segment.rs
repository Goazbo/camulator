//! Program -> segments of about 1 mm, each with its poses.
//!
//! A segment is the piece that is judged as one: it cuts, or is air, as a whole.
//! A pose is where the tool is as seen from the stock: the tip and the direction
//! of the tool.
//!
//! A move along a line without turning A stays a line as seen from the stock,
//! and a segment of it is given by the poses at its two ends. With A turning, or
//! on an arc, the tool goes along a curve with no formula that is simple to
//! sweep. Such a segment keeps the exact poses at 5 evenly spaced places, and
//! stands for the curve of degree 4 through them in each coordinate:
//!
//! ```text
//! pose 0      1       2       3       4
//! t    0     1/4     1/2     3/4      1
//! ```
//!
//! t says how far along the segment, as the machine moves from its start to its
//! end; it is not minutes and not mm. The curve stays close to the real one as
//! long as A and the arc turn little in one segment, at most MAX_TURN.

use crate::gcode::{Motion, Move, Program};
use crate::geom::{positive, Axes, Error, LineId, MoveId, Pose, Result, SegmentId, Vec3};
use crate::machine::Machine;
use crate::stock::Stock;

/// The way of one segment as seen from the stock.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Path {
    /// Constant tool direction, straight in the stock frame.
    Straight { start: Pose, end: Pose },
    /// Exact poses at t = 0, 1/4, 1/2, 3/4, 1.
    Curved([Pose; 5]),
    /// The program has not said where the machine comes from. Cuts nothing.
    Unknown,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Segment {
    /// Its place in the program, from 1.
    pub id: SegmentId,
    pub move_id: MoveId,
    pub line: LineId,
    /// The part of the move it covers: two t of Move::at.
    pub t0: f64,
    pub t1: f64,
    pub path: Path,
    /// Part of a G0.
    pub rapid: bool,
    /// T number.
    pub tool: u32,
    /// Travel of the tip relative to the stock, mm, or what the surface of the
    /// stock turns under it if that is more. See section 3.1.
    pub length: f64,
    pub minutes: f64,
}

/// The most segments of one program. A real program of a million lines needs a
/// few million; ten million already take gigabytes of memory.
pub const MAX_SEGMENTS: u32 = 10_000_000;

/// How many segments are made between two looks at `cancelled`.
const CANCEL_EVERY: u32 = 4096;

/// The most degrees that A and an arc turn in one segment. Its path is a curve
/// through 5 poses, which leaves the real one when they are far apart.
const MAX_TURN: f64 = 30.0;

/// Each move is split into equal sections no longer than `granularity`, and
/// that turn no more than MAX_TURN.
/// `cancelled` is asked now and then; an error once it says yes.
pub fn split(
    program: &Program,
    machine: &Machine,
    stock: &Stock,
    granularity: f64,
    cancelled: &dyn Fn() -> bool,
) -> Result<Vec<Segment>> {
    positive("segment length", granularity)?;
    let stock_radius = stock.max_radius();
    let splitter = Splitter { machine, stock, granularity, stock_radius, cancelled };

    // Count first, so that too many are refused before any memory is taken.
    let mut counts = Vec::with_capacity(program.moves.len());
    let mut total: u64 = 0;
    for mv in &program.moves {
        splitter.check_cancelled(mv.id)?;
        let count = splitter.count(mv)?;
        total += u64::from(count);
        if total > u64::from(MAX_SEGMENTS) {
            return Err(too_many(mv));
        }
        counts.push(count);
    }

    let mut segments = Vec::new();
    segments.try_reserve_exact(total as usize).map_err(|_| {
        Error::new(format!("not enough memory for {total} segments; use a longer segment length"))
    })?;

    for (mv, count) in program.moves.iter().zip(counts) {
        if count > 0 {
            splitter.split_move(mv, count, &mut segments)?;
        }
    }
    Ok(segments)
}

impl Path {
    /// Where the tool is partway along the segment: t is how far along it, not
    /// time, from 0 at its start to 1 at its end. The direction is normalized.
    /// Panics if the path is unknown.
    pub fn at(&self, t: f64) -> Pose {
        let (tip, axis) = match self {
            Path::Straight { start, end } => {
                (blend([start.tip, end.tip], [1.0 - t, t]), blend([start.axis, end.axis], [1.0 - t, t]))
            }
            Path::Curved(poses) => {
                // The polynomial of degree 4 through the poses, which are at
                // s = 0, 1, 2, 3, 4 (Lagrange): each pose has a weight that is
                // 1 at its own s and 0 at those of the others.
                let s = 4.0 * t;
                let [a, b, c, d, e] = [s, s - 1.0, s - 2.0, s - 3.0, s - 4.0];
                let weights = [
                    b * c * d * e / 24.0,
                    -a * c * d * e / 6.0,
                    a * b * d * e / 4.0,
                    -a * b * c * e / 6.0,
                    a * b * c * d / 24.0,
                ];
                (blend(poses.map(|p| p.tip), weights), blend(poses.map(|p| p.axis), weights))
            }
            Path::Unknown => panic!("an unknown path has no poses"),
        };
        // Between the poses the direction comes out a little short.
        let length = distance(axis, [0.0; 3]);
        Pose { tip, axis: axis.map(|v| v / length) }
    }
}

/// A curve is measured in pieces, through 5 points each, which may turn at most
/// this many degrees.
const DEGREES_PER_PIECE: f64 = 10.0;

struct Splitter<'a> {
    machine: &'a Machine,
    stock: &'a Stock,
    /// The longest a segment may be, mm.
    granularity: f64,
    /// Largest distance of the stock from the rotary axis.
    stock_radius: f64,
    cancelled: &'a dyn Fn() -> bool,
}

/// What a segment gets to know about its way.
struct Section {
    path: Path,
    length: f64,
    minutes: f64,
}

impl Splitter<'_> {
    /// Into how many segments the move is cut: equal parts of its t, none longer
    /// than the granularity. 0 for a move that goes nowhere.
    fn count(&self, mv: &Move) -> Result<u32> {
        if is_straight(mv) {
            return self.sections(mv, mv.path_mm());
        }

        // The tip may move unevenly along t, so the sections are measured, and
        // made more until the longest one fits.
        let angle = turned(mv);
        let turn = angle + swept(mv);
        // Measuring takes a step for every few degrees, so refuse first.
        if turn / DEGREES_PER_PIECE > f64::from(MAX_SEGMENTS) {
            return Err(too_many(mv));
        }

        // A first guess from the whole length: of the tip, or of the surface
        // turning under it.
        let surface_mm = self.stock_radius * angle.to_radians();
        // Refused before the tip is measured.
        self.sections(mv, surface_mm)?;
        let tip_mm = self.travel(mv, 0.0, 1.0, pieces(turn));
        let mut count = self.sections(mv, tip_mm.max(surface_mm))?;

        // Then more, as long as the tip goes too far in any one of them.
        while count > 0 {
            let n = f64::from(count);
            let mut longest: f64 = 0.0;
            for k in 0..count {
                self.check_cancelled(k)?;
                let [t0, t1] = [f64::from(k) / n, f64::from(k + 1) / n];
                longest = longest.max(self.travel(mv, t0, t1, pieces(turn / n)));
            }
            if longest <= self.granularity * (1.0 + 1e-9) {
                break;
            }
            count = self.sections(mv, n * longest)?.max(count.saturating_add(1));
        }
        Ok(count)
    }

    /// How many equal parts of a length this long are short enough, and enough
    /// for what the move turns. An error if too many.
    fn sections(&self, mv: &Move, length: f64) -> Result<u32> {
        if length == 0.0 {
            return Ok(0);
        }
        // Rounding error must not add a section.
        let turns = (turned(mv) + swept(mv)) / MAX_TURN;
        let count = ((length / self.granularity).max(turns) - 1e-9).ceil().max(1.0);
        if count <= f64::from(MAX_SEGMENTS) {
            Ok(count as u32)
        } else {
            Err(too_many(mv))
        }
    }

    /// Where the tool is, seen from the stock, with the machine at these axes.
    fn pose(&self, at: &Axes) -> Pose {
        self.machine.pose(self.stock, at)
    }

    /// An error if cancelled. Looks only at every CANCEL_EVERY-th of the
    /// numbers that the caller counts.
    fn check_cancelled(&self, number: u32) -> Result<()> {
        if number % CANCEL_EVERY == 0 && (self.cancelled)() {
            return Err(Error::new("cancelled"));
        }
        Ok(())
    }

    fn split_move(&self, mv: &Move, count: u32, segments: &mut Vec<Segment>) -> Result<()> {
        if is_straight(mv) {
            self.push(mv, count, self.straight(mv, count), segments)
        } else {
            self.push(mv, count, self.curved(mv, count), segments)
        }
    }

    /// The sections of a move along a line without rotation. The tip moves
    /// evenly between the two ends.
    fn straight(&self, mv: &Move, count: u32) -> impl Iterator<Item = Section> {
        let n = f64::from(count);
        let path_mm = mv.path_mm();
        let minutes = self.machine.duration(&mv.start, &mv.end, path_mm, mv.feed) / n;
        let (first, last) = (self.pose(&mv.start), self.pose(&mv.end));
        let mut from = first;
        (0..count).map(move |k| {
            let t1 = f64::from(k + 1) / n;
            let to = if k + 1 == count {
                last
            } else {
                Pose { tip: blend([first.tip, last.tip], [1.0 - t1, t1]), axis: first.axis }
            };
            let path = Path::Straight { start: from, end: to };
            from = to;
            Section { path, length: path_mm / n, minutes }
        })
    }

    /// The sections of a move that turns A or follows an arc.
    fn curved<'a>(&'a self, mv: &'a Move, count: u32) -> impl Iterator<Item = Section> + 'a {
        let n = f64::from(count);
        let angle = turned(mv);
        let arc = matches!(mv.motion, Motion::Arc { .. });
        // An arc's axis limits are looked at section by section, as only there
        // can an axis move unevenly.
        let move_minutes = match mv.feed {
            Some(feed) if arc => {
                self.machine.feed_minutes(&mv.start, &mv.end, mv.path_mm(), feed)
            }
            _ => self.machine.duration(&mv.start, &mv.end, mv.path_mm(), mv.feed),
        };
        let even_minutes = move_minutes / n;
        let surface_mm = self.stock_radius * angle.to_radians() / n;
        let curve_pieces = pieces((angle + swept(mv)) / n);
        let mut from = self.pose(&mv.start);
        (0..count).map(move |k| {
            // The axes and poses at the 5 places of the curve. The first pose is
            // the last of the section before.
            let (t0, t1) = (f64::from(k) / n, f64::from(k + 1) / n);
            let quarter = |j: u32| (f64::from(k) * 4.0 + f64::from(j)) / (n * 4.0);
            let axes = [
                axes_at(mv, t0),
                axes_at(mv, quarter(1)),
                axes_at(mv, quarter(2)),
                axes_at(mv, quarter(3)),
                axes_at(mv, t1),
            ];
            let poses = [
                from,
                self.pose(&axes[1]),
                self.pose(&axes[2]),
                self.pose(&axes[3]),
                self.pose(&axes[4]),
            ];
            from = poses[4];

            // Where it turns little, the 5 poses measure it well enough.
            let tip_mm = if curve_pieces == 1 {
                curve_length(poses.map(|p| p.tip))
            } else {
                self.travel(mv, t0, t1, curve_pieces)
            };

            let minutes = if arc {
                // No section is faster than its axes can go.
                even_minutes.max(self.minutes_at_axis_limits(&axes))
            } else {
                even_minutes
            };
            Section { path: Path::Curved(poses), length: tip_mm.max(surface_mm), minutes }
        })
    }

    /// The time to go through these places with the axes at their fastest.
    fn minutes_at_axis_limits(&self, places: &[Axes]) -> f64 {
        let mut distances = [0.0; 4];
        for pair in places.windows(2) {
            for i in 0..4 {
                distances[i] += (pair[1][i] - pair[0][i]).abs();
            }
        }
        self.machine.limit_minutes(&[0.0; 4], &distances)
    }

    /// Distance the tip travels relative to the stock between t0 and t1, measured
    /// in this many pieces.
    fn travel(&self, mv: &Move, t0: f64, t1: f64, pieces: u32) -> f64 {
        let step = (t1 - t0) / (f64::from(pieces) * 4.0);
        let tip = |i: u32| self.pose(&axes_at(mv, t0 + step * f64::from(i))).tip;
        let mut from = tip(0);
        let mut length = 0.0;
        for piece in 0..pieces {
            let i = piece * 4;
            let points = [from, tip(i + 1), tip(i + 2), tip(i + 3), tip(i + 4)];
            length += curve_length(points);
            from = points[4];
        }
        length
    }

    /// Appends the segments of a move, one for each section.
    fn push(
        &self,
        mv: &Move,
        count: u32,
        sections: impl Iterator<Item = Section>,
        segments: &mut Vec<Segment>,
    ) -> Result<()> {
        let n = f64::from(count);
        let known = comes_from_known_place(mv);
        for (k, Section { path: fitted, length, minutes }) in (0..count).zip(sections) {
            // A move from an unknown place cuts nothing on its way.
            let path = if known {
                fitted
            } else if k + 1 == count && mv.certain.or(mv.stated).has_xyz() {
                // Wherever it came from, it gets here.
                let end = self.pose(&mv.end);
                Path::Straight { start: end, end }
            } else {
                Path::Unknown
            };
            segments.push(Segment {
                id: segments.len() as SegmentId + 1,
                move_id: mv.id,
                line: mv.line,
                t0: f64::from(k) / n,
                t1: f64::from(k + 1) / n,
                path,
                rapid: mv.motion == Motion::Rapid,
                tool: mv.tool,
                length,
                minutes,
            });
            self.check_cancelled(k + 1)?;
        }
        Ok(())
    }
}

/// False if the line says where an axis goes, but no line has said where that
/// axis was. An arc has no meaning without its start, so that is trusted.
fn comes_from_known_place(mv: &Move) -> bool {
    let unknown = |i: usize| mv.stated[i] && !mv.certain[i] && mv.start[i] != mv.end[i];
    matches!(mv.motion, Motion::Arc { .. }) || !(0..4).any(unknown)
}

/// Degrees of A.
fn turned(mv: &Move) -> f64 {
    (mv.end[3] - mv.start[3]).abs()
}

/// Degrees of the arc, 0 for any other move.
fn swept(mv: &Move) -> f64 {
    match mv.motion {
        Motion::Arc { sweep, .. } => sweep.abs(),
        Motion::Rapid | Motion::Linear => 0.0,
    }
}

/// Along a line, without rotation: the path of each section is straight.
fn is_straight(mv: &Move) -> bool {
    turned(mv) == 0.0 && !matches!(mv.motion, Motion::Arc { .. })
}

/// Like Move::at, but exact at both ends.
fn axes_at(mv: &Move, t: f64) -> Axes {
    if t <= 0.0 {
        mv.start
    } else if t >= 1.0 {
        mv.end
    } else {
        mv.at(t)
    }
}

/// How many pieces to measure a curve in that turns this much.
fn pieces(degrees: f64) -> u32 {
    (degrees / DEGREES_PER_PIECE).ceil().max(1.0) as u32
}

/// Length of a smooth curve through 5 evenly spaced points. The chords fall
/// short, and halving them shows by how much (Richardson extrapolation).
fn curve_length(p: [Vec3; 5]) -> f64 {
    let fine: f64 = p.windows(2).map(|pair| distance(pair[0], pair[1])).sum();
    let coarse = distance(p[0], p[2]) + distance(p[2], p[4]);
    fine + (fine - coarse) / 3.0
}

fn distance(a: Vec3, b: Vec3) -> f64 {
    let [x, y, z] = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    (x * x + y * y + z * z).sqrt()
}

/// Weighted sum of points.
fn blend<const N: usize>(points: [Vec3; N], weights: [f64; N]) -> Vec3 {
    let mut sum = [0.0; 3];
    for (point, weight) in points.iter().zip(weights) {
        for i in 0..3 {
            sum[i] += point[i] * weight;
        }
    }
    sum
}

fn too_many(mv: &Move) -> Error {
    let message = format!(
        "too many segments, more than {MAX_SEGMENTS}; use a longer segment length or a shorter program"
    );
    Error::at(mv.line, message)
}
