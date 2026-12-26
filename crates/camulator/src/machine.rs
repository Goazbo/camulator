//! Axis layout, kinematics, how F is interpreted, rapid rates.

use std::f64::consts::PI;
use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::files::replace_file;
use crate::geom::{Axes, Error, Pose, Result};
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

/// A table that turns the stock about a line along X.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RotaryAxis {
    /// Y and Z of the axis, in the stock frame.
    pub center: [f64; 2],
    pub reversed: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Machine {
    pub name: String,
    /// Where the numbers come from. Shown to the user.
    pub notes: String,
    /// The A axis, if the machine has one.
    pub rotary: Option<RotaryAxis>,
    /// mm/min or degrees/min.
    pub max_rate: Axes,
    pub feed_rule: FeedRule,
    pub rapid_is_straight: bool,
    /// What the controller resolves. F is written with these; emit writes
    /// coordinates with up to 6.
    pub decimals: u8,
    pub dialect: Dialect,
}

/// Every .json file in a directory, sorted by name. A bad file is an error that
/// names the file. Nothing about a specific machine is in the code.
pub fn load_profiles(dir: &Path) -> Result<Vec<Machine>> {
    let cannot_list = |e: std::io::Error| Error {
        message: format!("cannot read machine directory {}: {e}", dir.display()),
        line: None,
    };
    let mut profiles = Vec::new();
    for entry in std::fs::read_dir(dir).map_err(cannot_list)? {
        let path = entry.map_err(cannot_list)?.path();
        if path.extension().map_or(false, |extension| extension == "json") {
            profiles.push(Machine::load(&path)?);
        }
    }
    profiles.sort_by(|a, b| a.name.cmp(&b.name));
    Ok(profiles)
}

impl Machine {
    /// Validates. Unknown fields are errors, to catch typing mistakes.
    pub fn load(path: &Path) -> Result<Machine> {
        let text = std::fs::read_to_string(path).map_err(|e| file_error("read", path, e))?;
        let machine: Machine =
            serde_json::from_str(&text).map_err(|e| file_error("read", path, e))?;
        machine.validate().map_err(|e| file_error("read", path, e.message))?;
        Ok(machine)
    }

    pub fn save(&self, path: &Path) -> Result<()> {
        // An invalid machine could not be loaded again.
        self.validate()?;
        let text = serde_json::to_string_pretty(self).map_err(|e| file_error("save", path, e))?;
        replace_file(path, text.as_bytes()).map_err(|e| file_error("save", path, e))
    }

    pub fn validate(&self) -> Result<()> {
        if let Some(a) = &self.rotary {
            if !a.center.iter().all(|c| c.is_finite()) {
                return fail(format!("center of axis A is not a point: {:?}", a.center));
            }
        }
        for index in self.axes() {
            let rate = self.max_rate[index];
            if !(rate > 0.0 && rate.is_finite()) {
                let letter = ['X', 'Y', 'Z', 'A'][index];
                return fail(format!("speed limit of axis {letter} must be more than zero, not {rate}"));
            }
        }
        self.feed_rule.validate()?;
        if self.dialect.max_line_length == Some(0) {
            return fail("maximum line length must be more than zero".to_string());
        }
        Ok(())
    }

    pub fn pose(&self, stock: &Stock, at: &Axes) -> Pose {
        let zero = stock.program_zero();
        let mut tip = [at[0] + zero[0], at[1] + zero[1], at[2] + zero[2]];
        let mut axis = [0.0, 0.0, 1.0];
        if let Some(a) = &self.rotary {
            let degrees = if a.reversed { -at[3] } else { at[3] };
            let (sin, cos) = degrees.to_radians().sin_cos();
            let [y, z] = [tip[1] - a.center[0], tip[2] - a.center[1]];
            tip[1] = a.center[0] + (y * cos - z * sin);
            tip[2] = a.center[1] + (z * cos + y * sin);
            axis = [0.0, -sin, cos];
        }
        Pose { tip, axis }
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
        let distance = self.feed_distance(from, to, path_mm);
        if distance == 0.0 {
            fastest
        } else {
            fastest.max(distance / feed)
        }
    }

    /// What F divides to give the time, in the unit of the feed rule. Ignores
    /// the axis limits.
    pub fn feed_distance(&self, from: &Axes, to: &Axes, path_mm: f64) -> f64 {
        let degrees = (to[3] - from[3]).abs();
        let rotary_only = path_mm == 0.0;
        match self.feed_rule {
            FeedRule::XyzOnly | FeedRule::DegreesAsMm if rotary_only => degrees,
            FeedRule::XyzOnly => path_mm,
            FeedRule::DegreesAsMm => path_mm.hypot(degrees),
            FeedRule::TurnLength { extra, min_radius, rotary_only_max } => {
                let radius = to[1].hypot(to[2]).max(min_radius);
                let turn = 2.0 * PI * radius + extra;
                if rotary_only {
                    degrees * turn.min(rotary_only_max) / 360.0
                } else {
                    path_mm.max(degrees * turn / 360.0)
                }
            }
        }
    }

    /// Z in program coordinates that is `clearance` above the stock, using the
    /// largest radius when the program turns a rotary axis.
    pub fn clearance_z(&self, stock: &Stock, clearance: f64, rotates: bool) -> f64 {
        let top = match &self.rotary {
            Some(a) if rotates => {
                let [y, z] = a.center;
                z + stock.max_radius() + y.hypot(z)
            }
            // Without an A axis the stock never turns.
            _ => stock.bounds().max[2],
        };
        top + clearance - stock.program_zero()[2]
    }

    /// Indices into Axes of the axes this machine has.
    fn axes(&self) -> std::ops::Range<usize> {
        0..if self.rotary.is_some() { 4 } else { 3 }
    }
}

impl FeedRule {
    fn validate(&self) -> Result<()> {
        let FeedRule::TurnLength { extra, min_radius, rotary_only_max } = *self else {
            return Ok(());
        };
        let numbers =
            [("extra", extra), ("min_radius", min_radius), ("rotary_only_max", rotary_only_max)];
        for (name, value) in numbers {
            if !(value >= 0.0 && value.is_finite()) {
                return fail(format!("feed rule {name} must be zero or more, not {value}"));
            }
        }
        if extra == 0.0 && min_radius == 0.0 {
            return fail("feed rule extra and min_radius cannot both be zero".to_string());
        }
        if rotary_only_max == 0.0 {
            return fail("feed rule rotary_only_max must be more than zero".to_string());
        }
        Ok(())
    }
}

fn fail<T>(message: String) -> Result<T> {
    Err(Error { message, line: None })
}

fn file_error(action: &str, path: &Path, cause: impl std::fmt::Display) -> Error {
    let message = format!("cannot {action} machine file {}: {cause}", path.display());
    Error { message, line: None }
}
