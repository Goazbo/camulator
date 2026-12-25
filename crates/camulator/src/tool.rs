//! Cutter shape and the tool library.

use std::collections::BTreeSet;
use std::fs::OpenOptions;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};

use serde::{Deserialize, Serialize};

use crate::geom::{Error, Result};

/// Angles are the full included angle, in degrees.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum CutterShape {
    Flat { diameter: f64 },
    Ball { diameter: f64 },
    V { angle: f64, tip_diameter: f64, diameter: f64 },
    TaperedBall { angle: f64, tip_radius: f64, diameter: f64 },
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Tool {
    pub id: String,
    pub name: String,
    pub shape: CutterShape,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ToolLibrary {
    pub tools: Vec<Tool>,
}

impl CutterShape {
    pub fn validate(&self) -> Result<()> {
        match *self {
            CutterShape::Flat { diameter } | CutterShape::Ball { diameter } => {
                positive("diameter", diameter)
            }
            CutterShape::V { angle, tip_diameter, diameter } => {
                included_angle(angle)?;
                positive("diameter", diameter)?;
                if !(tip_diameter >= 0.0 && tip_diameter.is_finite()) {
                    return fail(format!("tip diameter must be zero or more, not {tip_diameter}"));
                }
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
        let max = self.max_radius();
        let radius = match *self {
            CutterShape::Flat { .. } => max,
            CutterShape::Ball { .. } if height < max => sphere_radius_at(max, height),
            CutterShape::Ball { .. } => max,
            CutterShape::V { angle, tip_diameter, .. } => {
                tip_diameter / 2.0 + height * half_angle(angle).tan()
            }
            CutterShape::TaperedBall { angle, tip_radius, .. } => {
                let (tangent_radius, tangent_height) = tangent_point(angle, tip_radius);
                if height < tangent_height {
                    sphere_radius_at(tip_radius, height)
                } else {
                    tangent_radius + (height - tangent_height) * half_angle(angle).tan()
                }
            }
        };
        Some(radius.min(max))
    }

    /// Is a point inside the cutter grown by `margin` in every direction?
    /// `radial` is the distance from the axis, `height` is above the tip.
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
        let max = self.max_radius();
        let point = (radial, height);
        match *self {
            CutterShape::Flat { .. } => (radial - max).max(0.0).hypot((-height).max(0.0)),
            CutterShape::Ball { .. } if height < max => radial.hypot(height - max) - max,
            CutterShape::Ball { .. } => radial - max,
            CutterShape::V { angle, tip_diameter, .. } => {
                let tip = tip_diameter / 2.0;
                let top = (max - tip) / half_angle(angle).tan();
                let bottom = (radial - tip).max(0.0).hypot(height);
                let flank = distance_to_line(point, (tip, 0.0), (max, top));
                bottom.min(flank).min(distance_to_side(point, max, top))
            }
            CutterShape::TaperedBall { angle, tip_radius, .. } => {
                let tangent = tangent_point(angle, tip_radius);
                let top = tangent.1 + (max - tangent.0) / half_angle(angle).tan();
                let ball = distance_to_tip_arc(point, tip_radius, half_angle(angle));
                let flank = distance_to_line(point, tangent, (max, top));
                ball.min(flank).min(distance_to_side(point, max, top))
            }
        }
    }
}

impl ToolLibrary {
    /// Duplicate ids and invalid shapes are errors.
    pub fn load(path: &std::path::Path) -> Result<ToolLibrary> {
        let text = std::fs::read_to_string(path).map_err(|e| file_error("read", path, e))?;
        let library: ToolLibrary =
            serde_json::from_str(&text).map_err(|e| file_error("read", path, e))?;
        library.validate()?;
        Ok(library)
    }

    pub fn save(&self, path: &std::path::Path) -> Result<()> {
        // An invalid library could not be loaded again.
        self.validate()?;
        let text = serde_json::to_string_pretty(self).map_err(|e| file_error("save", path, e))?;
        replace_file(path, text.as_bytes()).map_err(|e| file_error("save", path, e))
    }

    pub fn get(&self, id: &str) -> Option<&Tool> {
        self.tools.iter().find(|tool| tool.id == id)
    }

    fn validate(&self) -> Result<()> {
        let mut ids = BTreeSet::new();
        for tool in &self.tools {
            if !ids.insert(tool.id.as_str()) {
                return fail(format!("tool id \"{}\" is used twice", tool.id));
            }
            if let Err(error) = tool.shape.validate() {
                return fail(format!("tool \"{}\": {}", tool.id, error.message));
            }
        }
        Ok(())
    }
}

fn fail<T>(message: String) -> Result<T> {
    Err(Error { message, line: None })
}

fn file_error(action: &str, path: &Path, cause: impl std::fmt::Display) -> Error {
    let message = format!("cannot {action} tool library {}: {cause}", path.display());
    Error { message, line: None }
}

/// Write beside the target and rename over it, so that the old file survives a
/// crash.
fn replace_file(path: &Path, bytes: &[u8]) -> std::io::Result<()> {
    static NEXT: AtomicUsize = AtomicUsize::new(0);
    let mut name = path.as_os_str().to_owned();
    let unique = NEXT.fetch_add(1, Ordering::Relaxed);
    name.push(format!(".{}-{unique}.tmp", std::process::id()));
    let temporary = PathBuf::from(name);

    let mut file = OpenOptions::new().write(true).create_new(true).open(&temporary)?;
    let written = file
        .write_all(bytes)
        .and_then(|()| file.sync_all())
        .and_then(|()| std::fs::rename(&temporary, path));
    if written.is_err() {
        // The first error is the one worth reporting.
        let _ = std::fs::remove_file(&temporary);
    }
    written
}

fn positive(what: &str, value: f64) -> Result<()> {
    if value > 0.0 && value.is_finite() {
        Ok(())
    } else {
        fail(format!("{what} must be more than zero, not {value}"))
    }
}

fn included_angle(angle: f64) -> Result<()> {
    if angle > 0.0 && angle < 180.0 {
        Ok(())
    } else {
        fail(format!("angle must be between 0 and 180 degrees, not {angle}"))
    }
}

fn tip_fits(what: &str, width: f64, diameter: f64) -> Result<()> {
    if width <= diameter {
        Ok(())
    } else {
        fail(format!("{what} ({width}) is larger than the diameter ({diameter})"))
    }
}

/// Radians between the axis and the flank.
fn half_angle(included_degrees: f64) -> f64 {
    (included_degrees / 2.0).to_radians()
}

/// Radius of a sphere resting on height 0, below its center.
fn sphere_radius_at(radius: f64, height: f64) -> f64 {
    (height * (2.0 * radius - height)).sqrt()
}

/// (radial, height) where the flank of a tapered ball leaves the tip sphere.
fn tangent_point(angle: f64, tip_radius: f64) -> (f64, f64) {
    let (sin, cos) = half_angle(angle).sin_cos();
    (tip_radius * cos, tip_radius * (1.0 - sin))
}

/// Distance to the part of the tip sphere below the tangent point. Infinite
/// where that arc is not the nearest part; its end belongs to the flank too.
fn distance_to_tip_arc((radial, height): (f64, f64), tip_radius: f64, half_angle: f64) -> f64 {
    let from_center = radial.hypot(height - tip_radius);
    if height - tip_radius <= -half_angle.sin() * from_center {
        (from_center - tip_radius).abs()
    } else {
        f64::INFINITY
    }
}

/// Distance to the straight line from `a` to `b`, which may be a single point.
fn distance_to_line(point: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let along = (b.0 - a.0, b.1 - a.1);
    let offset = (point.0 - a.0, point.1 - a.1);
    let length_squared = along.0 * along.0 + along.1 * along.1;
    let t = if length_squared > 0.0 {
        ((offset.0 * along.0 + offset.1 * along.1) / length_squared).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (offset.0 - t * along.0).hypot(offset.1 - t * along.1)
}

/// Distance to the cylindrical side, which starts at `bottom` and has no top.
fn distance_to_side((radial, height): (f64, f64), radius: f64, bottom: f64) -> f64 {
    (radial - radius).hypot((bottom - height).max(0.0))
}
