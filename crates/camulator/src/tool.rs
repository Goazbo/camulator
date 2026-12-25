//! Cutter shape and the tool library.

use serde::{Deserialize, Serialize};

use crate::geom::Result;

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
        todo!()
    }

    pub fn max_radius(&self) -> f64 {
        todo!()
    }

    /// Radius at a height above the tip. None below the tip. Above the cutter
    /// it stays at max_radius forever.
    pub fn radius_at(&self, height: f64) -> Option<f64> {
        todo!()
    }

    /// Is a point inside the cutter grown by `margin` in every direction?
    /// `radial` is the distance from the axis, `height` is above the tip.
    pub fn contains(&self, radial: f64, height: f64, margin: f64) -> bool {
        todo!()
    }
}

impl ToolLibrary {
    /// Duplicate ids and invalid shapes are errors.
    pub fn load(path: &std::path::Path) -> Result<ToolLibrary> {
        todo!()
    }

    pub fn save(&self, path: &std::path::Path) -> Result<()> {
        todo!()
    }

    pub fn get(&self, id: &str) -> Option<&Tool> {
        todo!()
    }
}
