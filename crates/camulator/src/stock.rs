//! Stock shape and where the program zero is.

use serde::{Deserialize, Serialize};

use crate::geom::{positive, sane, Aabb, Error, Result, Vec3, ON_SURFACE};

/// The block of material before the first cut, sizes in mm. It is placed in the
/// stock frame: X along the length from 0, and for both shapes Y=0 Z=0 in the
/// middle of the cross-section.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub enum StockShape {
    Box { x: f64, y: f64, z: f64 },
    /// Axis along X.
    Cylinder { length: f64, diameter: f64 },
}

/// Where program Z0 is: on top of the stock or in its middle.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum ZZero {
    Surface,
    Centerline,
}

/// The stock and how the user has set the program's zero on it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Stock {
    pub shape: StockShape,
    pub z_zero: ZZero,
    /// Where program X0 Y0 is, in the stock frame.
    pub xy_zero: [f64; 2],
}

impl Stock {
    /// Are the sizes and the zero numbers that a stock can have?
    pub fn validate(&self) -> Result<()> {
        self.validate_by_path().map_err(|(_, error)| error)
    }

    /// `validate`, which also says where in the job JSON the wrong value is,
    /// such as "stock.shape.Box.x", so that the page can show it at its field.
    pub(crate) fn validate_by_path(&self) -> std::result::Result<(), (&'static str, Error)> {
        // Every size must be more than zero.
        let sizes = match self.shape {
            StockShape::Box { x, y, z } => vec![
                ("stock.shape.Box.x", "stock X size", x),
                ("stock.shape.Box.y", "stock Y size", y),
                ("stock.shape.Box.z", "stock Z size", z),
            ],
            StockShape::Cylinder { length, diameter } => vec![
                ("stock.shape.Cylinder.length", "stock length", length),
                ("stock.shape.Cylinder.diameter", "stock diameter", diameter),
            ],
        };
        for (path, what, size) in sizes {
            positive(what, size).map_err(|error| (path, error))?;
        }

        // The zero may be anywhere, also off the stock.
        let zeros = [("stock.xy_zero.0", "X zero"), ("stock.xy_zero.1", "Y zero")];
        for ((path, what), value) in zeros.into_iter().zip(self.xy_zero) {
            if !sane(value) {
                return Err((path, Error::new(format!("{what} cannot be {value:?}"))));
            }
        }
        Ok(())
    }

    /// The smallest box around the stock, in the stock frame.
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
    pub fn contains(&self, point: Vec3) -> bool {
        self.between_the_ends(point[0]) && self.in_cross_section(point)
    }

    /// The rule of `contains` for Y and Z alone, which is the same all along X.
    /// The voxel grid also asks it for the bar past the ends.
    pub(crate) fn in_cross_section(&self, point: Vec3) -> bool {
        let skin = 2.0 * ON_SURFACE;
        let Aabb { min, max } = self.bounds();
        let in_bounds = (1..3).all(|i| point[i] > min[i] + skin && point[i] < max[i] - skin);
        match self.shape {
            StockShape::Box { .. } => in_bounds,
            StockShape::Cylinder { diameter, .. } => {
                let radius = diameter / 2.0 - skin;
                in_bounds && point[1] * point[1] + point[2] * point[2] < radius * radius
            }
        }
    }

    /// The rule of `contains` for X alone. The voxel grid asks it for each of
    /// its slices.
    pub(crate) fn between_the_ends(&self, x: f64) -> bool {
        let skin = 2.0 * ON_SURFACE;
        let Aabb { min, max } = self.bounds();
        x > min[0] + skin && x < max[0] - skin
    }

    /// Where program X0 Y0 Z0 is, in the stock frame.
    pub fn program_zero(&self) -> Vec3 {
        let z = match self.z_zero {
            ZZero::Surface => self.bounds().max[2],
            ZZero::Centerline => 0.0,
        };
        [self.xy_zero[0], self.xy_zero[1], z]
    }

    /// Largest distance of any stock point from the X centerline: how much room
    /// a turning table needs.
    pub fn max_radius(&self) -> f64 {
        match self.shape {
            StockShape::Box { y, z, .. } => (y / 2.0).hypot(z / 2.0),
            StockShape::Cylinder { diameter, .. } => diameter / 2.0,
        }
    }
}
