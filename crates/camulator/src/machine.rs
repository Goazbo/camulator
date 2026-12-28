//! Axis layout, kinematics, how F is interpreted, rapid rates.

use std::f64::consts::PI;
use std::path::Path;

use serde::de::Error as _;
use serde::{Deserialize, Deserializer, Serialize, Serializer};

use crate::files::{file_error, read_json, write_json};
use crate::gcode::{Dialect, Feed, Motion, Move};
use crate::geom::{positive, sane, zero_or_more, Axes, Error, Pose, Result};
use crate::stock::Stock;

/// The community Makera firmware cuts a line into pieces of this many mm, and
/// times each by the radius where it ends.
const LINE_PIECE: f64 = 5.0;
/// Travel that the firmware takes for none, in mm or degrees.
const NO_TRAVEL: f64 = 1e-5;

/// A table that turns the stock about a line along X.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(remote = "Self", deny_unknown_fields)]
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

impl Serialize for RotaryAxis {
    fn serialize<S: Serializer>(&self, serializer: S) -> std::result::Result<S::Ok, S::Error> {
        // The derived one.
        RotaryAxis::serialize(self, serializer)
    }
}

/// Like the derived one, but a file without the axis, or with null for it, gets
/// a sentence that says why it is refused.
impl<'de> Deserialize<'de> for RotaryAxis {
    fn deserialize<D: Deserializer<'de>>(from: D) -> std::result::Result<Self, D::Error> {
        struct Stated(RotaryAxis);
        impl<'de> Deserialize<'de> for Stated {
            fn deserialize<D: Deserializer<'de>>(from: D) -> std::result::Result<Self, D::Error> {
                RotaryAxis::deserialize(from).map(Stated)
            }
        }
        match Option::<Stated>::deserialize(from)? {
            Some(Stated(axis)) => Ok(axis),
            None => Err(D::Error::custom("camulator needs a machine with an A axis")),
        }
    }
}

/// How F counts turning, see clarified_architecture.txt section 4.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum FeedRule {
    /// Only the XYZ path. Degrees if only A turns. As in LinuxCNC.
    Path,
    /// The length over all axes, a degree as long as a mm. As in GRBL.
    AllAxes,
    /// The turn alone, a full one as the circumference at the tool, also where
    /// that is faster than F along XYZ. The path where A does not turn. As in
    /// the community Makera firmware.
    SurfaceSpeed,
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
    /// The A axis.
    pub rotary: RotaryAxis,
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
        let a = &self.rotary;
        if !a.center.iter().all(|&c| sane(c)) {
            return Err(Error::new(format!("center of axis A is not a point: {:?}", a.center)));
        }
        a.feed_rule.validate()?;
        for (letter, rate) in ['X', 'Y', 'Z', 'A'].iter().zip(self.max_rate) {
            positive(&format!("speed limit of axis {letter}"), rate)?;
        }
        if let Some(rate) = self.dialect.firmware.seek_rate() {
            positive("seek rate", rate)?;
        }
        if self.dialect.max_line_length == Some(0) {
            return Err(Error::new("maximum line length must be more than zero"));
        }
        self.dialect.validate()
    }

    pub fn pose(&self, stock: &Stock, at: &Axes) -> Pose {
        let zero = stock.program_zero();
        let mut tip = [at[0] + zero[0], at[1] + zero[1], at[2] + zero[2]];
        let a = &self.rotary;
        let degrees = if a.reversed { -at[3] } else { at[3] };
        let (sin, cos) = degrees.to_radians().sin_cos();
        let [y, z] = [tip[1] - a.center[0], tip[2] - a.center[1]];
        tip[1] = a.center[0] + (y * cos - z * sin);
        tip[2] = a.center[1] + (z * cos + y * sin);
        Pose { tip, axis: [0.0, -sin, cos] }
    }

    /// Minutes. `feed` None means G0. `path_mm` is the XYZ path length, which
    /// for an arc is longer than the distance between its ends.
    pub fn duration(&self, from: &Axes, to: &Axes, path_mm: f64, feed: Option<Feed>) -> f64 {
        let fastest = self.limit_minutes(from, to);
        match feed.or(self.dialect.firmware.seek_rate().map(Feed::Rapid)) {
            Some(word) => fastest.max(self.feed_minutes(from, to, path_mm, word)),
            None => fastest,
        }
    }

    /// The minutes that the slowest axis needs at its own limit.
    pub fn limit_minutes(&self, from: &Axes, to: &Axes) -> f64 {
        let travel = |index: usize| (to[index] - from[index]).abs();
        (0..4).map(|index| travel(index) / self.max_rate[index]).fold(0.0, f64::max)
    }

    /// The time that F asks for. Ignores the axis limits.
    pub fn feed_minutes(&self, from: &Axes, to: &Axes, path_mm: f64, feed: Feed) -> f64 {
        match feed {
            Feed::Speed(speed) => match self.feed_distance(from, to, path_mm) {
                distance if distance == 0.0 => 0.0,
                distance => distance / speed,
            },
            Feed::Minutes(minutes) => minutes,
            Feed::Rapid(speed) if path_mm > NO_TRAVEL => path_mm / speed,
            Feed::Rapid(speed) => (to[3] - from[3]).abs() / speed,
        }
    }

    /// What F divides to give the time: the XYZ path, or more when A turns.
    /// Ignores the axis limits.
    pub fn feed_distance(&self, from: &Axes, to: &Axes, path_mm: f64) -> f64 {
        let degrees = (to[3] - from[3]).abs();
        let (extra, min_radius, rotary_only_max) = match self.rotary.feed_rule {
            FeedRule::Path if path_mm > 0.0 => return path_mm,
            FeedRule::Path | FeedRule::AllAxes => return path_mm.hypot(degrees),
            FeedRule::SurfaceSpeed => return surface_distance(from, to, path_mm),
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

    /// The F for the part from a to b of a move at F `speed`, to run it as the
    /// whole would.
    pub(crate) fn piece_speed(&self, m: &Move, a: f64, b: f64, speed: f64) -> f64 {
        let path = m.path_mm();
        let surface = self.rotary.feed_rule == FeedRule::SurfaceSpeed;
        // A long move or an arc is cut into pieces by the firmware, each at its
        // own radius: the same F does the same there.
        let cut = matches!(m.motion, Motion::Arc { .. }) || path > LINE_PIECE;
        if surface && cut && (m.end[3] - m.start[3]).abs() > NO_TRAVEL {
            return speed;
        }
        let share = self.feed_distance(&m.start, &m.end, path) * (b - a);
        let (from, to) = (m.at(a), m.at(b));
        let own = self.feed_distance(&from, &to, path * (b - a));
        let ratio = if share > 0.0 { own / share } else { 1.0 };
        if (ratio - 1.0).abs() > 0.01 {
            speed * ratio
        } else {
            speed
        }
    }

    /// Z in program coordinates that is `clearance` above the stock however far
    /// A has turned it: above its largest radius.
    pub fn clearance_z(&self, stock: &Stock, clearance: f64) -> f64 {
        let [y, z] = self.rotary.center;
        z + stock.max_radius() + y.hypot(z) + clearance - stock.program_zero()[2]
    }
}

/// What F divides under FeedRule::SurfaceSpeed.
fn surface_distance(from: &Axes, to: &Axes, path_mm: f64) -> f64 {
    let degrees = (to[3] - from[3]).abs();
    if degrees <= NO_TRAVEL {
        return path_mm;
    }
    // A full turn, at the radius where the share `t` of the way ends.
    let turn = |t: f64| {
        let at = |k: usize| from[k] + (to[k] - from[k]) * t;
        let radius = at(1).hypot(at(2));
        2.0 * PI * if radius > 0.1 { radius } else { 1.0 }
    };
    if path_mm <= NO_TRAVEL {
        return degrees * turn(1.0).min(360.0) / 360.0;
    }
    let pieces = (path_mm / LINE_PIECE).ceil().max(1.0) as u32;
    let around: f64 = (1..=pieces).map(|i| turn(f64::from(i) / f64::from(pieces))).sum();
    degrees * around / f64::from(pieces) / 360.0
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
