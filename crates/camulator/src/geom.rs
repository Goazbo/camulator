//! Vectors, axis values, tool poses, ids, errors and checks of settings.

use serde::Serialize;

pub type Vec3 = [f64; 3];
/// X Y Z A, absolute, in program coordinates.
pub type Axes = [f64; 4];

/// Some of the four axes, asked and set by their place in Axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxisSet(pub [bool; 4]);

impl AxisSet {
    pub const NONE: AxisSet = AxisSet([false; 4]);
    pub const ALL: AxisSet = AxisSet([true; 4]);

    pub fn has_xyz(self) -> bool {
        self.0[..3] == [true; 3]
    }

    /// Those in either set.
    pub fn or(self, other: AxisSet) -> AxisSet {
        AxisSet(std::array::from_fn(|k| self.0[k] || other.0[k]))
    }
}

impl std::ops::Index<usize> for AxisSet {
    type Output = bool;
    fn index(&self, axis: usize) -> &bool {
        &self.0[axis]
    }
}

impl std::ops::IndexMut<usize> for AxisSet {
    fn index_mut(&mut self, axis: usize) -> &mut bool {
        &mut self.0[axis]
    }
}

/// The lowest and highest value of something.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(into = "[f64; 2]")]
pub struct Interval {
    pub low: f64,
    pub high: f64,
}

impl Interval {
    /// Of the two values, in either order.
    pub fn new(a: f64, b: f64) -> Interval {
        Interval { low: a.min(b), high: a.max(b) }
    }

    /// Widened to include the value.
    pub fn include(self, value: f64) -> Interval {
        Interval { low: self.low.min(value), high: self.high.max(value) }
    }

    /// The smallest that includes both.
    pub fn join(self, other: Interval) -> Interval {
        Interval { low: self.low.min(other.low), high: self.high.max(other.high) }
    }
}

impl From<Interval> for [f64; 2] {
    fn from(interval: Interval) -> [f64; 2] {
        [interval.low, interval.high]
    }
}

pub type LineId = u32;
pub type MoveId = u32;
/// Starts at 1, in program order. Comparing ids compares time.
pub type SegmentId = u32;

/// A voxel center counts as inside up to this far outside the cutter, in mm.
/// Programs and stocks are round numbers, so centers often lie right on a swept
/// surface, and the rounding of a 6th decimal must not decide. Not a round
/// number itself, or a 5th decimal puts centers right at this limit. Far below
/// any real size.
pub(crate) const ON_SURFACE: f64 = 1.3e-5;

/// Tool tip and tool direction, in the stock's frame. The direction has length 1
/// and no X component.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub tip: Vec3,
    pub axis: Vec3,
}

/// A box along the axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Aabb {
    pub min: Vec3,
    pub max: Vec3,
}

#[derive(Debug, PartialEq)]
pub struct Error {
    pub message: String,
    pub line: Option<LineId>,
}

pub type Result<T> = std::result::Result<T, Error>;

impl Error {
    /// An error that no one line of the program is at fault for.
    pub fn new(message: impl Into<String>) -> Error {
        Error { message: message.into(), line: None }
    }

    /// An error at a line of the program.
    pub fn at(line: LineId, message: impl Into<String>) -> Error {
        Error { message: message.into(), line: Some(line) }
    }
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self.line {
            Some(line) => write!(f, "line {}: {}", u64::from(line) + 1, self.message),
            None => write!(f, "{}", self.message),
        }
    }
}

impl std::error::Error for Error {}

/// No setting is larger than this. Far above any real one, and small enough to
/// calculate with.
const LARGEST: f64 = 1e9;

/// A number that a place or a size can have, of either sign.
pub(crate) fn sane(value: f64) -> bool {
    value.abs() <= LARGEST
}

/// Refuses a setting that is not a usable size. `what` names it for the user.
pub(crate) fn positive(what: &str, value: f64) -> Result<()> {
    if !(value > 0.0) || !value.is_finite() {
        Err(Error::new(format!("{what} must be more than zero, not {value}")))
    } else if !sane(value) || !sane(1.0 / value) {
        Err(Error::new(format!("{what} cannot be {value:?}")))
    } else {
        Ok(())
    }
}

/// As `positive`, but zero will do.
pub(crate) fn zero_or_more(what: &str, value: f64) -> Result<()> {
    if !(value >= 0.0) || !value.is_finite() {
        Err(Error::new(format!("{what} must be zero or more, not {value}")))
    } else if !sane(value) {
        Err(Error::new(format!("{what} cannot be {value:?}")))
    } else {
        Ok(())
    }
}
