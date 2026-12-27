//! Axis layout, kinematics, how F is interpreted, rapid rates.

use std::f64::consts::PI;
use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::files::{file_error, read_json, write_json};
use crate::geom::{positive, sane, zero_or_more, Axes, Error, Pose, Result};
use crate::stock::Stock;

/// Where a controller's gcode differs from the usual.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Dialect {
    /// The line that drops whole turns of A without moving it.
    pub drop_turns: Option<String>,
    /// The line that drops whole turns of A, then turns A at G0 speed to zero
    /// by what is left, sign kept.
    #[serde(default)]
    pub return_a: Option<String>,
    /// Longest line the controller reads, without the line ending.
    pub max_line_length: Option<usize>,
    /// F on a G0 line sets the speed of G0 only, and a line with only an F
    /// means G1. So it is in Smoothieware, and lines of which that would drop
    /// a part are refused.
    #[serde(default)]
    pub rapid_has_own_feed: bool,
}

/// What an F word says about a move.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Feed {
    /// mm/min, or degrees/min when only A moves.
    Speed(f64),
    /// The minutes that the whole move takes, G93.
    Minutes(f64),
}

/// A table that turns the stock about a line along X.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RotaryAxis {
    /// Y and Z of the axis, in the stock frame.
    pub center: [f64; 2],
    pub reversed: bool,
    pub feed_rule: FeedRule,
    /// A may turn without limit. Else the output keeps A within the range
    /// that the original has.
    #[serde(default)]
    pub endless: bool,
}

/// How F counts turning, see clarified_architecture.txt section 4.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum FeedRule {
    /// Only the XYZ path. Degrees if only A turns. As in LinuxCNC.
    Path,
    /// The length over all axes, a degree as long as a mm. As in GRBL.
    AllAxes,
    /// The longer of the path and the turn. As in Makera's firmware. In a
    /// machine file it has no name, just the numbers.
    #[serde(untagged)]
    TurnLength {
        /// A full turn counts as the circumference at the tool plus this, mm.
        extra: f64,
        min_radius: f64,
        rotary_only_max: f64,
    },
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
    pub rapid_is_straight: bool,
    /// What the controller resolves. F is written with these; emit writes
    /// coordinates with up to 6.
    pub decimals: u8,
    pub dialect: Dialect,
}

impl Machine {
    /// Validates. Unknown fields are errors, to catch typing mistakes.
    pub fn load(path: &Path) -> Result<Machine> {
        let machine: Machine = read_json("machine file", path)?;
        machine.validate().map_err(|e| file_error("read", "machine file", path, e.message))?;
        Ok(machine)
    }

    pub fn save(&self, path: &Path) -> Result<()> {
        // An invalid machine could not be loaded again.
        self.validate()?;
        write_json("machine file", path, self)
    }

    pub fn validate(&self) -> Result<()> {
        if let Some(a) = &self.rotary {
            if !a.center.iter().all(|&c| sane(c)) {
                return Err(Error::new(format!("center of axis A is not a point: {:?}", a.center)));
            }
            a.feed_rule.validate()?;
        }
        for index in self.axes() {
            let letter = ['X', 'Y', 'Z', 'A'][index];
            positive(&format!("speed limit of axis {letter}"), self.max_rate[index])?;
        }
        if self.dialect.max_line_length == Some(0) {
            return Err(Error::new("maximum line length must be more than zero"));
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
    pub fn duration(&self, from: &Axes, to: &Axes, path_mm: f64, feed: Option<Feed>) -> f64 {
        let travel = |index: usize| (to[index] - from[index]).abs();
        // The time the slowest axis needs at its own limit.
        let fastest = self
            .axes()
            .map(|index| travel(index) / self.max_rate[index])
            .fold(0.0, f64::max);
        match feed {
            Some(feed) => fastest.max(self.feed_minutes(from, to, path_mm, feed)),
            None => fastest,
        }
    }

    /// The time that F asks for. Ignores the axis limits.
    pub fn feed_minutes(&self, from: &Axes, to: &Axes, path_mm: f64, feed: Feed) -> f64 {
        match feed {
            Feed::Speed(speed) => match self.feed_distance(from, to, path_mm) {
                distance if distance == 0.0 => 0.0,
                distance => distance / speed,
            },
            Feed::Minutes(minutes) => minutes,
        }
    }

    /// What F divides to give the time: the XYZ path, or more when A turns.
    /// Ignores the axis limits.
    pub fn feed_distance(&self, from: &Axes, to: &Axes, path_mm: f64) -> f64 {
        let a = match &self.rotary {
            Some(a) => a,
            None => return path_mm,
        };
        let degrees = (to[3] - from[3]).abs();
        let (extra, min_radius, rotary_only_max) = match a.feed_rule {
            FeedRule::Path if path_mm > 0.0 => return path_mm,
            FeedRule::Path | FeedRule::AllAxes => return path_mm.hypot(degrees),
            FeedRule::TurnLength { extra, min_radius, rotary_only_max } => {
                (extra, min_radius, rotary_only_max)
            }
        };
        let radius = to[1].hypot(to[2]).max(min_radius);
        let turn = 2.0 * PI * radius + extra;
        if path_mm == 0.0 {
            degrees * turn.min(rotary_only_max) / 360.0
        } else {
            path_mm.max(degrees * turn / 360.0)
        }
    }

    /// Z in program coordinates that is `clearance` above the stock, using the
    /// largest radius when the program turns A.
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
            zero_or_more(&format!("feed rule {name}"), value)?;
        }
        if extra == 0.0 && min_radius == 0.0 {
            return Err(Error::new("feed rule extra and min_radius cannot both be zero"));
        }
        if rotary_only_max == 0.0 {
            return Err(Error::new("feed rule rotary_only_max must be more than zero"));
        }
        Ok(())
    }
}
