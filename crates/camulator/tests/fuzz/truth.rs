//! Is a point of the stock removed by a program? Worked out from the fuzzer's
//! own reading of it and the exact cutter shapes, to judge the voxels in which
//! two simulations differ.

use camulator::geom::Pose;
use camulator::job::Job;
use camulator::tool::CutterShape;

use crate::interp::{LineRead, Step};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Truth {
    /// Deeper than `tol` inside what some move sweeps.
    Removed,
    /// Farther than `tol` from everything swept.
    Left,
    /// So close to the surface that rounding decides.
    Edge,
}

/// Radius of the cutter at a height above its tip.
fn radius_at(shape: &CutterShape, h: f64) -> f64 {
    match *shape {
        CutterShape::Flat { diameter } => diameter / 2.0,
        CutterShape::Ball { diameter } => {
            let r = diameter / 2.0;
            if h < r {
                (h * (2.0 * r - h)).max(0.0).sqrt()
            } else {
                r
            }
        }
        CutterShape::V { angle, tip_diameter, diameter } => {
            (tip_diameter / 2.0 + h * (angle / 2.0).to_radians().tan()).min(diameter / 2.0)
        }
        CutterShape::TaperedBall { angle, tip_radius, diameter } => {
            let (sin, cos) = (angle / 2.0).to_radians().sin_cos();
            let join = tip_radius * (1.0 - sin);
            let radius = if h < join {
                (h * (2.0 * tip_radius - h)).max(0.0).sqrt()
            } else {
                tip_radius * cos + (h - join) * sin / cos
            };
            radius.min(diameter / 2.0)
        }
    }
}

/// Tip and tool direction in the stock frame with the machine at `at`.
pub fn pose(job: &Job, at: [f64; 4]) -> Pose {
    let zero = job.stock.program_zero();
    let mut tip = [at[0] + zero[0], at[1] + zero[1], at[2] + zero[2]];
    let a = &job.machine.rotary;
    let degrees = if a.reversed { -at[3] } else { at[3] };
    let (sin, cos) = degrees.to_radians().sin_cos();
    let [y, z] = [tip[1] - a.center[0], tip[2] - a.center[1]];
    tip[1] = a.center[0] + y * cos - z * sin;
    tip[2] = a.center[1] + z * cos + y * sin;
    Pose { tip, axis: [0.0, -sin, cos] }
}

struct Query<'a> {
    job: &'a Job,
    /// Stock frame.
    p: [f64; 3],
    tol: f64,
}

impl Query<'_> {
    /// Height and distance from the axis of the point, seen from the tool.
    fn seen(&self, step: &Step, t: f64) -> (f64, f64) {
        let Pose { tip, axis } = pose(self.job, step.at(t));
        let d = [0, 1, 2].map(|i| self.p[i] - tip[i]);
        let h: f64 = (0..3).map(|i| d[i] * axis[i]).sum();
        let square: f64 = d.iter().map(|c| c * c).sum();
        (h, (square - h * h).max(0.0).sqrt())
    }

    /// Raises `found` for the part a..b of the step. `speed` is how far the
    /// point moves at most, seen from the tool, while t goes from 0 to 1.
    fn visit(
        &self,
        step: &Step,
        shape: &CutterShape,
        speed: f64,
        a: f64,
        b: f64,
        found: &mut Truth,
    ) {
        if *found == Truth::Removed {
            return;
        }
        let half = speed * (b - a) / 2.0;
        let (h, radial) = self.seen(step, (a + b) / 2.0);
        let near = |m: f64| h >= -m && radial <= radius_at(shape, (h + m).max(0.0)) + m;
        if !near(half + self.tol) {
            return;
        }
        if h >= self.tol && radial <= radius_at(shape, h - self.tol) - self.tol {
            *found = Truth::Removed;
            return;
        }
        if half <= self.tol / 2.0 {
            *found = Truth::Edge;
            return;
        }
        let middle = (a + b) / 2.0;
        self.visit(step, shape, speed, a, middle, found);
        self.visit(step, shape, speed, middle, b, found);
    }
}

/// Is the point, in the stock frame, left or removed after the program, judged by
/// the exact shapes? Edge where it is within `tol` of a surface.
pub fn truth(job: &Job, lines: &[LineRead], p: [f64; 3], tol: f64) -> Truth {
    truth_of(job, lines.iter().filter_map(|line| line.step.as_ref()), p, tol)
}

/// The same after these moves alone.
pub fn truth_of<'a>(
    job: &Job,
    steps: impl IntoIterator<Item = &'a Step>,
    p: [f64; 3],
    tol: f64,
) -> Truth {
    let query = Query { job, p, tol };
    let mut found = Truth::Left;
    for step in steps {
        let Some(tool) = job.tools.get(&step.tool) else { continue };
        if (0..4).all(|k| (step.to[k] - step.from[k]).abs() < 1e-12) && step.arc.is_none() {
            continue;
        }
        let mut step = *step;
        // Where the way there is unknown, only the end counts.
        if !step.known_way {
            step.from = step.to;
        }
        let turned = (step.to[3] - step.from[3]).abs().to_radians();
        let [y, z] = job.machine.rotary.center;
        let from_axis = (p[1] - y).hypot(p[2] - z);
        let speed = step.path() + turned * from_axis;
        // In parts, so that a long move is mostly passed over at once.
        let parts = (speed / 2.0).ceil().clamp(1.0, 4000.0) as usize;
        for i in 0..parts {
            let [a, b] = [i, i + 1].map(|i| i as f64 / parts as f64);
            query.visit(&step, &tool.shape, speed, a, b, &mut found);
        }
        if found == Truth::Removed {
            break;
        }
    }
    found
}
