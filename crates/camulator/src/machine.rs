//! Axis layout, kinematics, how F is interpreted, rapid rates.

use serde::{Deserialize, Serialize};

use crate::geom::{Axes, Pose, Result, Vec3};
use crate::stock::Stock;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum FeedRule {
    XyzOnly,
    DegreesAsMm,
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
    todo!()
}

impl Machine {
    pub fn validate(&self) -> Result<()> {
        todo!()
    }

    pub fn pose(&self, stock: &Stock, at: &Axes) -> Pose {
        todo!()
    }

    /// Minutes. `feed` None means G0. `path_mm` is the XYZ path length, which
    /// for an arc is longer than the distance between its ends.
    pub fn duration(&self, from: &Axes, to: &Axes, path_mm: f64, feed: Option<f64>) -> f64 {
        todo!()
    }

    /// Z in program coordinates that is `clearance` above the stock, using the
    /// largest radius when the program turns a rotary axis.
    pub fn clearance_z(&self, stock: &Stock, clearance: f64, rotates: bool) -> f64 {
        todo!()
    }

    /// True if the tool can tilt. Relinking is refused when true.
    pub fn tool_tilts(&self) -> bool {
        todo!()
    }
}
