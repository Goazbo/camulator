//! The retract height: where a relink goes up to and travels.

use crate::gcode::Program;
use crate::geom::{Error, Result};
use crate::machine::Machine;
use crate::stock::Stock;

/// The least retract height above the stock, plunge gap and lead-in, in mm.
pub(crate) const MIN_GAP: f64 = 0.5;

/// What the retract height of a job may be and is, in program coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Heights {
    /// Lower is too close to the stock.
    pub lowest: f64,
    /// The highest of `lowest` and `highest`.
    pub recommended: f64,
    /// The highest Z of the original: stated in G90, or reached from a place
    /// that was. None if there is none.
    pub highest: Option<f64>,
}

/// The retract heights that a job on this program, machine and stock can have.
pub fn heights(program: &Program, machine: &Machine, stock: &Stock) -> Heights {
    let lowest = machine.clearance_z(stock, MIN_GAP);
    let moves = program.moves.iter().filter_map(|m| {
        if m.certain[2] {
            Some(m.extent()[2].high)
        } else {
            m.stated[2].then_some(m.end[2])
        }
    });
    let highest = moves.chain(program.unmoved_z).reduce(f64::max);
    let recommended = highest.map_or(lowest, |original| original.max(lowest));
    Heights { lowest, recommended, highest }
}

/// Refuses a retract height too close to the stock. No height at all means the
/// recommended one, which is high enough.
pub(crate) fn check_retract(
    program: &Program,
    machine: &Machine,
    stock: &Stock,
    retract_z: Option<f64>,
) -> Result<()> {
    // Returning early, the estimate need not go through the moves.
    let Some(z) = retract_z else { return Ok(()) };
    let heights = heights(program, machine, stock);
    if z < heights.lowest - super::SAME {
        // Rounded up, so that the named height works.
        let lowest = (heights.lowest * 1000.0 - 1e-6).ceil() / 1000.0;
        return Err(Error::new(format!(
            "a retract height of Z{z} is too low: G0 would come too close to the \
             stock; the lowest that works is Z{lowest}"
        )));
    }
    Ok(())
}
