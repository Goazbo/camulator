//! Program + edit plan -> gcode text.

use crate::gcode::Program;
use crate::geom::Result;
use crate::machine::Machine;
use crate::optimize::Plan;

/// An empty plan returns the input byte for byte.
pub fn emit(program: &Program, plan: &Plan, machine: &Machine) -> Result<String> {
    todo!()
}
