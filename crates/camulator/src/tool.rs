//! Cutter shape and the tool library.
//!
//! A cutter turns about its axis, so its shape is its outline in a half plane:
//! "radial", the distance from the axis, against "height" above the tip.

use std::collections::BTreeSet;
use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::files::{read_json, write_json};
use crate::geom::{positive, zero_or_more, Error, Result};

/// Sizes are in mm, `diameter` is the widest. Angles are the full included
/// angle of the point, in degrees.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum CutterShape {
    Flat { diameter: f64 },
    Ball { diameter: f64 },
    /// A cone with a flat of `tip_diameter` at the bottom, 0 if pointed.
    V { angle: f64, tip_diameter: f64, diameter: f64 },
    /// A cone that ends in a ball of `tip_radius`.
    TaperedBall { angle: f64, tip_radius: f64, diameter: f64 },
}

/// A cutter in the library or in a job, as the user names it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Tool {
    pub id: String,
    pub name: String,
    pub shape: CutterShape,
}

/// The user's own tools, one file.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ToolLibrary {
    pub tools: Vec<Tool>,
}

/// A point of the half plane in which the outline of a cutter is drawn.
#[derive(Clone, Copy)]
pub(crate) struct OutlinePoint {
    pub radial: f64,
    pub height: f64,
}

impl CutterShape {
    /// Can there be a cutter with these numbers?
    pub fn validate(&self) -> Result<()> {
        match *self {
            CutterShape::Flat { diameter } | CutterShape::Ball { diameter } => {
                positive("diameter", diameter)
            }
            CutterShape::V { angle, tip_diameter, diameter } => {
                included_angle(angle)?;
                positive("diameter", diameter)?;
                zero_or_more("tip diameter", tip_diameter)?;
                tip_fits("tip diameter", tip_diameter, diameter)
            }
            CutterShape::TaperedBall { angle, tip_radius, diameter } => {
                included_angle(angle)?;
                positive("tip radius", tip_radius)?;
                positive("diameter", diameter)?;
                tip_fits("twice the tip radius", 2.0 * tip_radius, diameter)
            }
        }
    }

    /// Half the diameter: nothing farther from the axis is ever cut.
    pub fn max_radius(&self) -> f64 {
        match *self {
            CutterShape::Flat { diameter }
            | CutterShape::Ball { diameter }
            | CutterShape::V { diameter, .. }
            | CutterShape::TaperedBall { diameter, .. } => diameter / 2.0,
        }
    }

    /// Radius at a height above the tip. None below the tip. Above the cutter
    /// it stays at max_radius forever.
    pub fn radius_at(&self, height: f64) -> Option<f64> {
        if !(height >= 0.0) {
            return None;
        }
        let max_radius = self.max_radius();
        let radius = match *self {
            CutterShape::Flat { .. } => max_radius,
            CutterShape::Ball { .. } if height < max_radius => {
                sphere_radius_at(max_radius, height)
            }
            CutterShape::Ball { .. } => max_radius,
            CutterShape::V { angle, tip_diameter, .. } => {
                tip_diameter / 2.0 + height * half_angle(angle).tan()
            }
            CutterShape::TaperedBall { angle, tip_radius, .. } => {
                let tangent = tangent_point(angle, tip_radius);
                if height < tangent.height {
                    sphere_radius_at(tip_radius, height)
                } else {
                    tangent.radial + (height - tangent.height) * half_angle(angle).tan()
                }
            }
        };
        // A cone ends where it has reached the diameter.
        Some(radius.min(max_radius))
    }

    /// Is a point inside the cutter grown by `margin` in every direction?
    /// `radial` is the distance from the axis, `height` is above the tip. Used
    /// to find moves that pass material closely without cutting it.
    pub fn contains(&self, radial: f64, height: f64, margin: f64) -> bool {
        if self.radius_at(height).map_or(false, |radius| radial <= radius) {
            return true;
        }
        // Nothing outside this box can be within the margin.
        if !(margin > 0.0 && radial <= self.max_radius() + margin && height >= -margin) {
            return false;
        }
        self.distance_outside(radial, height) <= margin
    }

    /// Distance to the solid from a point that is not inside it. Every shape
    /// is convex, so this is the distance to the nearest part of its outline in
    /// the (radial, height) half plane.
    fn distance_outside(&self, radial: f64, height: f64) -> f64 {
        let max_radius = self.max_radius();
        let point = OutlinePoint { radial, height };
        match *self {
            CutterShape::Flat { .. } => (radial - max_radius).max(0.0).hypot((-height).max(0.0)),
            CutterShape::Ball { .. } if height < max_radius => {
                radial.hypot(height - max_radius) - max_radius
            }
            CutterShape::Ball { .. } => radial - max_radius,
            // The outline: the flat bottom, the flank, the straight side.
            CutterShape::V { angle, tip_diameter, .. } => {
                let tip_radius = tip_diameter / 2.0;
                let top = (max_radius - tip_radius) / half_angle(angle).tan();
                let bottom = (radial - tip_radius).max(0.0).hypot(height);
                let flank_start = OutlinePoint { radial: tip_radius, height: 0.0 };
                let flank_end = OutlinePoint { radial: max_radius, height: top };
                let flank = distance_to_line(point, flank_start, flank_end);
                bottom.min(flank).min(distance_to_side(point, flank_end))
            }
            // The outline: the ball, the flank, the straight side.
            CutterShape::TaperedBall { angle, tip_radius, .. } => {
                let tangent = tangent_point(angle, tip_radius);
                let top =
                    tangent.height + (max_radius - tangent.radial) / half_angle(angle).tan();
                let ball = distance_to_tip_arc(point, tip_radius, half_angle(angle));
                let flank_end = OutlinePoint { radial: max_radius, height: top };
                let flank = distance_to_line(point, tangent, flank_end);
                ball.min(flank).min(distance_to_side(point, flank_end))
            }
        }
    }
}

impl ToolLibrary {
    /// Duplicate ids and invalid shapes are errors.
    pub fn load(path: &Path) -> Result<ToolLibrary> {
        let library: ToolLibrary = read_json("tool library", path)?;
        library.validate()?;
        Ok(library)
    }

    pub fn save(&self, path: &Path) -> Result<()> {
        // An invalid library could not be loaded again.
        self.validate()?;
        write_json("tool library", path, self)
    }

    /// Duplicate ids and invalid shapes are errors.
    pub fn validate(&self) -> Result<()> {
        let mut ids = BTreeSet::new();
        for tool in &self.tools {
            if !ids.insert(tool.id.as_str()) {
                return Err(Error::new(format!("tool id \"{}\" is used twice", tool.id)));
            }
            if let Err(error) = tool.shape.validate() {
                return Err(Error::new(format!("tool \"{}\": {}", tool.id, error.message)));
            }
        }
        Ok(())
    }
}

fn included_angle(angle: f64) -> Result<()> {
    if angle > 0.0 && angle < 180.0 {
        Ok(())
    } else {
        Err(Error::new(format!("angle must be between 0 and 180 degrees, not {angle}")))
    }
}

fn tip_fits(what: &str, width: f64, diameter: f64) -> Result<()> {
    if width <= diameter {
        Ok(())
    } else {
        Err(Error::new(format!("{what} ({width}) is larger than the diameter ({diameter})")))
    }
}

/// Radians between the axis and the flank.
pub(crate) fn half_angle(included_degrees: f64) -> f64 {
    (included_degrees / 2.0).to_radians()
}

/// Radius of a sphere resting on height 0, below its center.
fn sphere_radius_at(radius: f64, height: f64) -> f64 {
    (height * (2.0 * radius - height)).sqrt()
}

/// Where the flank of a tapered ball leaves the tip sphere.
pub(crate) fn tangent_point(angle: f64, tip_radius: f64) -> OutlinePoint {
    let (sin, cos) = half_angle(angle).sin_cos();
    OutlinePoint { radial: tip_radius * cos, height: tip_radius * (1.0 - sin) }
}

/// Distance to the part of the tip sphere below the tangent point. Infinite
/// where that arc is not the nearest part; its end belongs to the flank too.
fn distance_to_tip_arc(point: OutlinePoint, tip_radius: f64, half_angle: f64) -> f64 {
    let above_center = point.height - tip_radius;
    let from_center = point.radial.hypot(above_center);
    if above_center <= -half_angle.sin() * from_center {
        (from_center - tip_radius).abs()
    } else {
        f64::INFINITY
    }
}

/// Distance to the straight line from `a` to `b`, which may be a single point.
fn distance_to_line(point: OutlinePoint, a: OutlinePoint, b: OutlinePoint) -> f64 {
    let along = (b.radial - a.radial, b.height - a.height);
    let offset = (point.radial - a.radial, point.height - a.height);
    let length_squared = along.0 * along.0 + along.1 * along.1;
    // The nearest place on the line: 0 at `a`, 1 at `b`.
    let t = if length_squared > 0.0 {
        ((offset.0 * along.0 + offset.1 * along.1) / length_squared).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (offset.0 - t * along.0).hypot(offset.1 - t * along.1)
}

/// Distance to the straight side of the cutter, which goes up from `bottom` and
/// has no top.
fn distance_to_side(point: OutlinePoint, bottom: OutlinePoint) -> f64 {
    (point.radial - bottom.radial).hypot((bottom.height - point.height).max(0.0))
}
