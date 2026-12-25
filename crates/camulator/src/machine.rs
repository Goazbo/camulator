//! Axis layout, kinematics, how F is interpreted, rapid rates.

use serde::{Deserialize, Serialize};

use crate::geom::{Axes, Error, Pose, Result, Vec3};
use crate::stock::Stock;

/// See clarified_architecture.txt section 4.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum FeedRule {
    XyzOnly,
    DegreesAsMm,
    /// A full turn counts as the circumference at the tool plus `extra` mm.
    TurnLength { extra: f64, min_radius: f64, rotary_only_max: f64 },
}

/// Where a controller's gcode differs from the usual.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Dialect {
    /// The line that drops whole turns of a rotary axis without moving it.
    pub drop_turns: Option<String>,
    /// Longest line the controller reads, without the line ending.
    pub max_line_length: Option<usize>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Carries {
    Table,
    Head,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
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
#[serde(deny_unknown_fields)]
pub struct Machine {
    pub name: String,
    /// Where the numbers come from. Shown to the user.
    pub notes: String,
    /// Ordered from the stock outward.
    pub rotary: Vec<RotaryAxis>,
    /// mm/min or degrees/min.
    pub max_rate: Axes,
    pub feed_rule: FeedRule,
    pub rapid_is_straight: bool,
    pub decimals: u8,
    pub dialect: Dialect,
}

/// Every .json file in a directory, sorted by name. A bad file is an error that
/// names the file. Nothing about a specific machine is in the code.
pub fn load_profiles(dir: &std::path::Path) -> Result<Vec<Machine>> {
    todo!()
}

impl Machine {
    /// Validates. Unknown fields are errors, to catch typing mistakes.
    pub fn load(path: &std::path::Path) -> Result<Machine> {
        todo!()
    }

    pub fn save(&self, path: &std::path::Path) -> Result<()> {
        todo!()
    }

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
            FeedRule::TurnLength { .. } => todo!(),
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
