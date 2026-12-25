//! Stock shape and where the program zero is.

use serde::{Deserialize, Serialize};

use crate::geom::{Aabb, Result, Vec3};

/// Stock frame: X along the length from 0. For both shapes, Y=0 Z=0 is the
/// center of the cross-section.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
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
pub struct Stock {
    pub shape: StockShape,
    pub z_zero: ZZero,
    /// Where program X0 Y0 is, in the stock frame.
    pub xy_zero: [f64; 2],
}

impl Stock {
    pub fn validate(&self) -> Result<()> {
        todo!()
    }

    pub fn bounds(&self) -> Aabb {
        todo!()
    }

    pub fn contains(&self, p: Vec3) -> bool {
        todo!()
    }

    /// Program zero, in the stock frame.
    pub fn program_zero(&self) -> Vec3 {
        todo!()
    }

    /// Largest distance of any stock point from the X centerline.
    pub fn max_radius(&self) -> f64 {
        todo!()
    }
}
