//! Stock shape and where the program zero is.

use serde::{Deserialize, Serialize};

use crate::cut::ON_SURFACE;
use crate::geom::{positive, sane, Aabb, Error, Result, Vec3};

/// Stock frame: X along the length from 0. For both shapes, Y=0 Z=0 is the
/// center of the cross-section.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum StockShape {
    Box { x: f64, y: f64, z: f64 },
    /// Axis along X.
    Cylinder { length: f64, diameter: f64 },
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum ZZero {
    Surface,
    Centerline,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Stock {
    pub shape: StockShape,
    pub z_zero: ZZero,
    /// Where program X0 Y0 is, in the stock frame.
    pub xy_zero: [f64; 2],
}

impl Stock {
    pub fn validate(&self) -> Result<()> {
        let sizes = match self.shape {
            StockShape::Box { x, y, z } => {
                vec![("stock X size", x), ("stock Y size", y), ("stock Z size", z)]
            }
            StockShape::Cylinder { length, diameter } => {
                vec![("stock length", length), ("stock diameter", diameter)]
            }
        };
        for (what, size) in sizes {
            positive(what, size)?;
        }
        for (what, value) in [("X zero", self.xy_zero[0]), ("Y zero", self.xy_zero[1])] {
            if !sane(value) {
                return Err(Error::new(format!("{what} cannot be {value:?}")));
            }
        }
        Ok(())
    }

    pub fn bounds(&self) -> Aabb {
        let [length, width, height] = match self.shape {
            StockShape::Box { x, y, z } => [x, y, z],
            StockShape::Cylinder { length, diameter } => [length, diameter, diameter],
        };
        Aabb {
            min: [0.0, -width / 2.0, -height / 2.0],
            max: [length, width / 2.0, height / 2.0],
        }
    }

    /// Is there material at this point? Not on the surface itself, nor so close
    /// below it that a cutter that only slides along it would count as cutting.
    pub fn contains(&self, p: Vec3) -> bool {
        let skin = 2.0 * ON_SURFACE;
        let Aabb { min, max } = self.bounds();
        let in_bounds = self.between_the_ends(p[0])
            && (1..3).all(|i| p[i] > min[i] + skin && p[i] < max[i] - skin);
        match self.shape {
            StockShape::Box { .. } => in_bounds,
            StockShape::Cylinder { diameter, .. } => {
                let radius = diameter / 2.0 - skin;
                in_bounds && p[1] * p[1] + p[2] * p[2] < radius * radius
            }
        }
    }

    /// The rule of `contains` for X, which alone differs along the stock.
    pub(crate) fn between_the_ends(&self, x: f64) -> bool {
        let skin = 2.0 * ON_SURFACE;
        let Aabb { min, max } = self.bounds();
        x > min[0] + skin && x < max[0] - skin
    }

    /// Program zero, in the stock frame.
    pub fn program_zero(&self) -> Vec3 {
        let z = match self.z_zero {
            ZZero::Surface => self.bounds().max[2],
            ZZero::Centerline => 0.0,
        };
        [self.xy_zero[0], self.xy_zero[1], z]
    }

    /// Largest distance of any stock point from the X centerline.
    pub fn max_radius(&self) -> f64 {
        match self.shape {
            StockShape::Box { y, z, .. } => (y / 2.0).hypot(z / 2.0),
            StockShape::Cylinder { diameter, .. } => diameter / 2.0,
        }
    }
}
