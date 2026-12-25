//! Axis layout, kinematics, how F is interpreted, rapid rates.

use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

use crate::geom::{Axes, Error, Pose, Result, Vec3};
use crate::stock::Stock;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum FeedRule {
    XyzOnly,
    DegreesAsMm,
    /// Makera Z1 firmware, see clarified_architecture.txt section 4.
    Makera,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Carries {
    Table,
    Head,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RotaryAxis {
    /// Index into Axes: 3 = A, 4 = B, 5 = C.
    pub index: usize,
    pub direction: Vec3,
    /// A point on the axis, in the stock frame.
    pub center: Vec3,
    pub reversed: bool,
    pub carries: Carries,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Machine {
    pub name: String,
    /// Ordered from the stock outward.
    pub rotary: Vec<RotaryAxis>,
    /// mm/min or degrees/min.
    pub max_rate: Axes,
    pub feed_rule: FeedRule,
    pub rapid_is_straight: bool,
    pub decimals: u8,
}

/// Profiles that ship with camulator.
pub fn builtin_profiles() -> Vec<Machine> {
    // The speed limits, A direction and F rule were measured on a Makera Z1
    // (not a Z1 Pro) and published by the OpenChuckCAM project. The rotary
    // center and G0 behaviour are assumed.
    vec![Machine {
        name: "Makera Z1 Pro (unconfirmed)".to_string(),
        rotary: vec![RotaryAxis {
            index: 3,
            direction: [1.0, 0.0, 0.0],
            center: [0.0, 0.0, 0.0],
            reversed: true,
            carries: Carries::Table,
        }],
        // There is no B or C axis; those limits repeat A's and are unused.
        max_rate: [1200.0, 1200.0, 600.0, 1800.0, 1800.0, 1800.0],
        feed_rule: FeedRule::Makera,
        // The cautious choice: nothing may rely on the shape of a G0 path.
        rapid_is_straight: false,
        decimals: 3,
    }]
}

impl Machine {
    pub fn validate(&self) -> Result<()> {
        let mut used = [false; 6];
        for axis in &self.rotary {
            let index = axis.index;
            if !(3..6).contains(&index) {
                return fail(format!("rotary axis index must be 3, 4 or 5, not {index}"));
            }
            let letter = AXIS_LETTERS[index];
            if used[index] {
                return fail(format!("rotary axis {letter} is listed twice"));
            }
            used[index] = true;
            let length = length(axis.direction);
            if !(length > 0.0 && length.is_finite()) {
                return fail(format!(
                    "direction of axis {letter} must be a non-zero vector, not {:?}",
                    axis.direction
                ));
            }
            if !axis.center.iter().all(|c| c.is_finite()) {
                return fail(format!("center of axis {letter} is not a point: {:?}", axis.center));
            }
        }
        for index in self.axes() {
            let rate = self.max_rate[index];
            if !(rate > 0.0 && rate.is_finite()) {
                let letter = AXIS_LETTERS[index];
                return fail(format!("speed limit of axis {letter} must be more than zero, not {rate}"));
            }
        }
        Ok(())
    }

    pub fn pose(&self, stock: &Stock, at: &Axes) -> Pose {
        let zero = stock.program_zero();
        let mut tip = [at[0] + zero[0], at[1] + zero[1], at[2] + zero[2]];
        let mut direction = [0.0, 0.0, 1.0];
        // The list starts at the stock, and the outermost axis applies first.
        for axis in self.rotary.iter().rev() {
            let degrees = if axis.reversed { -at[axis.index] } else { at[axis.index] };
            let length = length(axis.direction);
            let unit = axis.direction.map(|d| d / length);
            direction = rotate(direction, unit, degrees);
            if axis.carries == Carries::Table {
                let c = axis.center;
                let turned = rotate([tip[0] - c[0], tip[1] - c[1], tip[2] - c[2]], unit, degrees);
                tip = [c[0] + turned[0], c[1] + turned[1], c[2] + turned[2]];
            }
        }
        Pose { tip, axis: direction }
    }

    /// Minutes. `feed` None means G0. `path_mm` is the XYZ path length, which
    /// for an arc is longer than the distance between its ends.
    pub fn duration(&self, from: &Axes, to: &Axes, path_mm: f64, feed: Option<f64>) -> f64 {
        let travel = |index: usize| (to[index] - from[index]).abs();
        // The time the slowest axis needs at its own limit.
        let fastest = self
            .axes()
            .map(|index| travel(index) / self.max_rate[index])
            .fold(0.0, f64::max);
        let feed = match feed {
            Some(feed) => feed,
            None => return fastest,
        };
        let degrees = self.rotary.iter().map(|axis| travel(axis.index)).fold(0.0, f64::hypot);
        let rotary_only = path_mm == 0.0;
        let distance = match self.feed_rule {
            FeedRule::XyzOnly | FeedRule::DegreesAsMm if rotary_only => degrees,
            FeedRule::XyzOnly => path_mm,
            FeedRule::DegreesAsMm => path_mm.hypot(degrees),
            FeedRule::Makera => makera_distance(to, path_mm, degrees),
        };
        if distance == 0.0 {
            fastest
        } else {
            fastest.max(distance / feed)
        }
    }

    /// Z in program coordinates that is `clearance` above the stock, using the
    /// largest radius when the program turns a rotary axis.
    pub fn clearance_z(&self, stock: &Stock, clearance: f64, rotates: bool) -> f64 {
        let surface = stock.bounds().max[2];
        let top = if rotates {
            let radius = stock.max_radius();
            self.rotary
                .iter()
                .filter(|axis| axis.carries == Carries::Table)
                .map(|axis| {
                    let [_, y, z] = axis.center;
                    z + radius + y.hypot(z)
                })
                // Without a table axis the stock never turns.
                .reduce(f64::max)
                .unwrap_or(surface)
        } else {
            surface
        };
        top + clearance - stock.program_zero()[2]
    }

    /// True if the tool can tilt. Relinking is refused when true.
    pub fn tool_tilts(&self) -> bool {
        self.rotary.iter().any(|axis| axis.carries == Carries::Head)
    }

    /// Indices into Axes of the axes this machine has.
    fn axes(&self) -> impl Iterator<Item = usize> + '_ {
        (0..3).chain(self.rotary.iter().map(|axis| axis.index))
    }
}

const AXIS_LETTERS: [char; 6] = ['X', 'Y', 'Z', 'A', 'B', 'C'];

fn fail<T>(message: String) -> Result<T> {
    Err(Error { message, line: None })
}

fn length(v: Vec3) -> f64 {
    v[0].hypot(v[1]).hypot(v[2])
}

/// The distance the Makera Z1 firmware divides by F. A full turn counts as the
/// circumference at the end point's radius plus 30 mm.
fn makera_distance(to: &Axes, path_mm: f64, degrees: f64) -> f64 {
    let radius = to[1].hypot(to[2]).max(1.0);
    let turn = 2.0 * PI * radius + 30.0;
    if path_mm == 0.0 {
        degrees * turn.min(360.0) / 360.0
    } else {
        path_mm.max(degrees * turn / 360.0)
    }
}

/// Right-hand rotation of `v` about the unit vector `k` through the origin.
fn rotate(v: Vec3, k: Vec3, degrees: f64) -> Vec3 {
    let (sin, cos) = degrees.to_radians().sin_cos();
    let cross = [
        k[1] * v[2] - k[2] * v[1],
        k[2] * v[0] - k[0] * v[2],
        k[0] * v[1] - k[1] * v[0],
    ];
    let along = (k[0] * v[0] + k[1] * v[1] + k[2] * v[2]) * (1.0 - cos);
    [0, 1, 2].map(|i| v[i] * cos + cross[i] * sin + k[i] * along)
}
