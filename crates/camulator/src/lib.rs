//! Stock-aware 4-axis gcode optimizer.
//!
//! Everything is mm, degrees and minutes internally; inches are converted by the
//! gcode module. Fallible functions return Result<T, Error>.
//!
//! A module may only use modules above it in this list.

// Remove once the bodies are implemented.
#![allow(unused_variables)]

mod files;

pub mod geom;
pub mod tool;
pub mod stock;
pub mod machine;
pub mod gcode;
pub mod segment;
pub mod voxel;
pub mod cut;
pub mod sim;
pub mod analysis;
pub mod optimize;
pub mod emit;
pub mod verify;
pub mod job;
pub mod mesh;
