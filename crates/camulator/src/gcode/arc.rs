//! The G2 or G3 of a block: where its center is and how far it turns.

use super::block::{Block, LineResult};
use super::{plane_axes, ControllerState, Motion, SAME};
use crate::geom::Axes;

/// How far the radii of an arc may disagree, in mm.
const ARC_TOLERANCE: f64 = 0.05;

pub(super) fn motion(
    block: &Block,
    state: &ControllerState,
    ccw: bool,
    start: &Axes,
    end: &Axes,
) -> LineResult<Motion> {
    let plane = state.plane;
    let [u, v, w] = plane_axes(plane);
    let from = [start[u], start[v]];
    let to = [end[u], end[v]];
    let closed = (to[0] - from[0]).hypot(to[1] - from[1]) < SAME;

    if block.turns.is_some_and(|turns| turns != 1.0) {
        return Err("arcs of several turns (P) are not supported".into());
    }
    if block.offsets[w].is_some_and(|offset| offset != 0.0) {
        return Err("arc center offset is outside the plane".into());
    }
    let offsets = [block.offsets[u], block.offsets[v]];
    let center = match (offsets, block.radius) {
        ([None, None], None) => return Err("arc without center or radius".into()),
        ([None, None], Some(_)) if closed => {
            return Err("R arc ends where it starts".into())
        }
        ([None, None], Some(radius)) => center_from_radius(from, to, state.mm(radius), ccw)?,
        (_, Some(_)) => return Err("arc has both a center and a radius".into()),
        (_, None) => {
            let [du, dv] = offsets.map(|o| state.mm(o.unwrap_or(0.0)));
            let center = [from[0] + du, from[1] + dv];
            let end_radius = (to[0] - center[0]).hypot(to[1] - center[1]);
            if (du.hypot(dv) - end_radius).abs() > ARC_TOLERANCE + SAME {
                return Err("arc start and end radii differ".into());
            }
            center
        }
    };

    let angle = |p: [f64; 2]| (p[1] - center[1]).atan2(p[0] - center[0]).to_degrees();
    let turn = angle(to) - angle(from);
    let sweep = match (closed, ccw) {
        (true, true) => 360.0,
        (true, false) => -360.0,
        (false, true) => turn.rem_euclid(360.0),
        (false, false) => -(-turn).rem_euclid(360.0),
    };

    let mut point = [0.0; 3];
    point[u] = center[0];
    point[v] = center[1];
    point[w] = start[w];
    Ok(Motion::Arc {
        plane,
        center: point,
        sweep,
    })
}

/// A positive radius gives the arc of at most half a turn.
fn center_from_radius(
    from: [f64; 2],
    to: [f64; 2],
    radius: f64,
    ccw: bool,
) -> LineResult<[f64; 2]> {
    let (du, dv) = (to[0] - from[0], to[1] - from[1]);
    let chord = du.hypot(dv);
    let half = chord / 2.0;
    if half - radius.abs() > ARC_TOLERANCE + SAME {
        return Err("R is too short to reach the end point".into());
    }
    // Distance of the center from the chord, left of travel when positive.
    let height = (radius * radius - half * half).max(0.0).sqrt();
    let rise = if ccw == (radius > 0.0) { height } else { -height };
    Ok([
        from[0] + du / 2.0 - rise * dv / chord,
        from[1] + dv / 2.0 + rise * du / chord,
    ])
}
