//! Program -> segments of about 1 mm, each with its poses.

use crate::gcode::{Motion, Move, Program};
use crate::geom::{Axes, Error, LineId, MoveId, Pose, Result, SegmentId, Vec3};
use crate::machine::Machine;
use crate::stock::Stock;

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
    pub id: SegmentId,
    pub move_id: MoveId,
    pub line: LineId,
    /// The part of the move it covers, 0..1.
    pub t0: f64,
    pub t1: f64,
    pub start: Axes,
    pub end: Axes,
    pub path: Path,
    pub rapid: bool,
    pub tool: u32,
    /// Travel relative to the stock, see section 3.1.
    pub length: f64,
    pub minutes: f64,
}

/// Each move is split into equal sections no longer than `granularity`.
pub fn split(program: &Program, machine: &Machine, stock: &Stock, granularity: f64) -> Result<Vec<Segment>> {
    if !(granularity > 0.0 && granularity.is_finite()) {
        let message = format!("segment length must be more than zero, not {granularity}");
        return Err(Error { message, line: None });
    }
    if machine.rotary.is_none() {
        if let Some(line) = program.first_a_word() {
            let message = "the machine has no A axis".to_string();
            return Err(Error { message, line: Some(line) });
        }
    }
    let splitter = Splitter { machine, stock, granularity, radius: stock.max_radius() };

    // Count first, so that too many are refused before any memory is taken.
    let mut counts = Vec::with_capacity(program.moves.len());
    let mut total: u64 = 0;
    for mv in &program.moves {
        let count = splitter.count(mv)?;
        total += u64::from(count);
        if total >= u64::from(SegmentId::MAX) {
            return Err(too_many(mv));
        }
        counts.push(count);
    }
    let mut segments = Vec::new();
    segments.try_reserve_exact(total as usize).map_err(|_| Error {
        message: format!("not enough memory for {total} segments; use a longer segment length"),
        line: None,
    })?;
    for (mv, count) in program.moves.iter().zip(counts) {
        if count > 0 {
            splitter.split_move(mv, count, &mut segments);
        }
    }
    Ok(segments)
}

impl Path {
    /// The fitted curve at t in 0..1. The direction is normalized. Panics if
    /// the path is unknown.
    pub fn at(&self, t: f64) -> Pose {
        let (tip, axis) = match self {
            Path::Straight { start, end } => {
                (blend([start.tip, end.tip], [1.0 - t, t]), blend([start.axis, end.axis], [1.0 - t, t]))
            }
            Path::Curved(poses) => {
                // The polynomial of degree 4 through the poses, at s = 0..4.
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
        let length = distance(axis, [0.0; 3]);
        Pose { tip, axis: axis.map(|v| v / length) }
    }
}

/// The most a curve may turn between the points that measure it, times 4.
const DEGREES_PER_PIECE: f64 = 10.0;

struct Splitter<'a> {
    machine: &'a Machine,
    stock: &'a Stock,
    granularity: f64,
    /// Of the stock.
    radius: f64,
}

impl Splitter<'_> {
    /// Number of sections, 0 for a move that goes nowhere.
    fn count(&self, mv: &Move) -> Result<u32> {
        let angle = turned(mv);
        let sweep = match mv.motion {
            Motion::Arc { sweep, .. } => sweep.abs(),
            Motion::Rapid | Motion::Linear => 0.0,
        };
        if angle == 0.0 && !matches!(mv.motion, Motion::Arc { .. }) {
            return self.sections(mv, mv.path_mm());
        }

        // The tip may move unevenly along t, so the sections are measured, and
        // made more until the longest one fits.
        let turn = angle + sweep;
        let surface = self.radius * angle.to_radians();
        let tip = travel(self, mv, 0.0, 1.0, pieces(turn));
        let mut count = self.sections(mv, tip.max(surface))?;
        while count > 0 {
            let n = f64::from(count);
            let longest = (0..count)
                .map(|k| travel(self, mv, f64::from(k) / n, f64::from(k + 1) / n, pieces(turn / n)))
                .fold(0.0, f64::max);
            if longest <= self.granularity * (1.0 + 1e-9) {
                break;
            }
            count = self.sections(mv, n * longest)?.max(count.saturating_add(1));
        }
        Ok(count)
    }

    fn sections(&self, mv: &Move, length: f64) -> Result<u32> {
        if length == 0.0 {
            return Ok(0);
        }
        // Rounding error must not add a section.
        let count = (length / self.granularity - 1e-9).ceil().max(1.0);
        if count < f64::from(SegmentId::MAX) {
            Ok(count as u32)
        } else {
            Err(too_many(mv))
        }
    }

    fn pose(&self, at: &Axes) -> Pose {
        self.machine.pose(self.stock, at)
    }

    fn split_move(&self, mv: &Move, count: u32, segments: &mut Vec<Segment>) {
        let n = f64::from(count);
        let angle = turned(mv);
        let arc = match mv.motion {
            Motion::Arc { sweep, .. } => Some(sweep.abs()),
            Motion::Rapid | Motion::Linear => None,
        };
        let straight = angle == 0.0 && arc.is_none();
        let path_mm = mv.path_mm();
        let share = self.machine.duration(&mv.start, &mv.end, path_mm, mv.feed) / n;
        let surface = self.radius * angle.to_radians() / n;
        let section_turn = (angle + arc.unwrap_or(0.0)) / n;

        let first = self.pose(&mv.start);
        // Without rotation the tip moves evenly between these two.
        let last = if straight { self.pose(&mv.end) } else { first };
        let known = comes_from_known_place(mv);
        let mut start = mv.start;
        let mut from = first;
        for k in 0..count {
            let (t0, t1) = (f64::from(k) / n, f64::from(k + 1) / n);
            let mut minutes = share;
            let (end, to, path, length) = if straight {
                let end = axes_at(mv, t1);
                let to = if k + 1 == count {
                    last
                } else {
                    Pose { tip: blend([first.tip, last.tip], [1.0 - t1, t1]), axis: first.axis }
                };
                (end, to, Path::Straight { start: from, end: to }, path_mm / n)
            } else {
                let quarter = |j: u32| (f64::from(k) * 4.0 + f64::from(j)) / (n * 4.0);
                let axes = [
                    start,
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
                let pieces = pieces(section_turn);
                let tip = if pieces == 1 {
                    curve_length(poses.map(|p| p.tip))
                } else {
                    travel(self, mv, t0, t1, pieces)
                };
                // Only an arc moves an axis unevenly, so only there can a
                // section need longer than its share.
                if arc.is_some() {
                    let mut moved = [0.0; 4];
                    for pair in axes.windows(2) {
                        for i in 0..4 {
                            moved[i] += (pair[1][i] - pair[0][i]).abs();
                        }
                    }
                    // The time at the axis limits for these distances.
                    let limit = self.machine.duration(&[0.0; 4], &moved, 0.0, None);
                    minutes = minutes.max(limit);
                }
                (axes[4], poses[4], Path::Curved(poses), tip.max(surface))
            };
            let path = if known {
                path
            } else if k + 1 == count && (0..3).all(|i| mv.certain[i] || mv.stated[i]) {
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
                t0,
                t1,
                start,
                end,
                path,
                rapid: mv.motion == Motion::Rapid,
                tool: mv.tool,
                length,
                minutes,
            });
            start = end;
            from = to;
        }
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

/// Distance the tip travels relative to the stock between t0 and t1.
fn travel(splitter: &Splitter, mv: &Move, t0: f64, t1: f64, pieces: u32) -> f64 {
    let step = (t1 - t0) / (f64::from(pieces) * 4.0);
    let tip = |i: u32| splitter.pose(&axes_at(mv, t0 + step * f64::from(i))).tip;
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
    let message = "too many segments; use a longer segment length".to_string();
    Error { message, line: Some(mv.line) }
}
