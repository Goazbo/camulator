//! Vectors, axis values, tool poses, ids, errors and checks of settings.

pub type Vec3 = [f64; 3];
/// X Y Z A, absolute, in program coordinates.
pub type Axes = [f64; 4];

pub type LineId = u32;
pub type MoveId = u32;
/// Starts at 1, in program order. Comparing ids compares time.
pub type SegmentId = u32;

/// Tool tip and tool direction, in the stock's frame. The direction has length 1
/// and no X component.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub tip: Vec3,
    pub axis: Vec3,
}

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

pub(crate) fn positive(what: &str, value: f64) -> Result<()> {
    if value > 0.0 && value.is_finite() {
        Ok(())
    } else {
        Err(Error::new(format!("{what} must be more than zero, not {value}")))
    }
}

pub(crate) fn zero_or_more(what: &str, value: f64) -> Result<()> {
    if value >= 0.0 && value.is_finite() {
        Ok(())
    } else {
        Err(Error::new(format!("{what} must be zero or more, not {value}")))
    }
}
