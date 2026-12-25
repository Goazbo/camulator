//! Air, contact, load, histogram.

use serde::{Deserialize, Serialize};

use crate::geom::{LineId, Result, SegmentId};
use crate::segment::Segment;
use crate::sim::{Progress, ToolMap};
use crate::voxel::VoxelGrid;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Class {
    Cutting,
    Contact,
    Air,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SegmentResult {
    pub class: Class,
    /// mm3
    pub volume: f64,
    /// mm3/min over this segment.
    pub load: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Settings {
    pub air_margin: f64,
    pub workers: usize,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Analysis {
    /// results[i] belongs to segments[i], whose id is i + 1.
    pub results: Vec<SegmentResult>,
    /// G0 segments that cut material.
    pub rapid_cuts: Vec<SegmentId>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bin {
    pub from: f64,
    pub to: f64,
    pub minutes: f64,
}

pub fn analyze(
    grid: &dyn VoxelGrid,
    segments: &[Segment],
    tools: &ToolMap,
    settings: &Settings,
    progress: &dyn Progress,
) -> Result<Analysis> {
    todo!()
}

/// Cutting segments only, weighted by time.
pub fn histogram(analysis: &Analysis, segments: &[Segment], bins: usize) -> Vec<Bin> {
    todo!()
}

/// Lines with load in the range, highest first.
pub fn lines_in_range(analysis: &Analysis, segments: &[Segment], from: f64, to: f64) -> Vec<(LineId, f64)> {
    todo!()
}
