//! The G2 or G3 of a block: where its center is and how far it turns.
//!
//! An arc lies in a plane of two axes, here u and v (indices into X Y Z), in the
//! order in which G3 turns u toward v. w is the third axis, along which a helix
//! moves. Pairs such as `from` and `center` are [u, v]; du and dv are
//! differences along u and v.

use super::block::{Block, LineResult};
use super::{plane_axes, ControllerState, Motion, SAME_POSITION};
use crate::geom::Axes;

/// How far the radii of an arc may disagree, in mm.
const ARC_TOLERANCE: f64 = 0.05;

/// The arc from `start` to `end` that the block describes. `ccw` is G3.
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
    // It ends where it starts: a full circle.
    let closed = (to[0] - from[0]).hypot(to[1] - from[1]) < SAME_POSITION;

    if block.turns.is_some_and(|turns| turns != 1.0) {
        return Err("arcs of several turns (P) are not supported".into());
    }
    if block.offsets[w].is_some_and(|offset| offset != 0.0) {
        return Err("arc center offset is outside the plane".into());
    }
    let center = find_center(block, state, from, to, closed, ccw)?;
    let sweep = sweep_degrees(center, from, to, closed, ccw);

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

/// From I, J, K (the way from the start to the center) or from R.
fn find_center(
    block: &Block,
    state: &ControllerState,
    from: [f64; 2],
    to: [f64; 2],
    closed: bool,
    ccw: bool,
) -> LineResult<[f64; 2]> {
    let [u, v, _] = plane_axes(state.plane);
    let offsets = [block.offsets[u], block.offsets[v]];
    match (offsets, block.radius) {
        ([None, None], None) => Err("arc without center or radius".into()),
        // Every circle through the point would do.
        ([None, None], Some(_)) if closed => Err("R arc ends where it starts".into()),
        ([None, None], Some(radius)) => center_from_radius(from, to, state.mm(radius), ccw),
        (_, Some(_)) => Err("arc has both a center and a radius".into()),
        (_, None) => {
            let [du, dv] = offsets.map(|o| state.mm(o.unwrap_or(0.0)));
            let center = [from[0] + du, from[1] + dv];
            let end_radius = (to[0] - center[0]).hypot(to[1] - center[1]);
            if (du.hypot(dv) - end_radius).abs() > ARC_TOLERANCE + SAME_POSITION {
                return Err("arc start and end radii differ".into());
            }
            Ok(center)
        }
    }
}

/// How far the arc turns, signed: positive is counterclockwise.
fn sweep_degrees(center: [f64; 2], from: [f64; 2], to: [f64; 2], closed: bool, ccw: bool) -> f64 {
    let angle = |p: [f64; 2]| (p[1] - center[1]).atan2(p[0] - center[0]).to_degrees();
    let turn = angle(to) - angle(from);
    match (closed, ccw) {
        (true, true) => 360.0,
        (true, false) => -360.0,
        (false, true) => turn.rem_euclid(360.0),
        (false, false) => -(-turn).rem_euclid(360.0),
    }
}

/// A positive radius gives the arc of at most half a turn, a negative one the
/// longer arc.
///
/// The chord is the straight line from `from` to `to`. The center is on the line
/// that crosses the chord at its middle at a right angle:
///
/// ```text
///                 center
///                 /  |  \
///         radius /   |   \
///               /    | height
///           from ----+---- to
///                half chord
/// ```
///
/// The rise is the height with a sign: positive when the center is to the left
/// of the way from `from` to `to`, which is so for G3 with a positive radius.
fn center_from_radius(
    from: [f64; 2],
    to: [f64; 2],
    radius: f64,
    ccw: bool,
) -> LineResult<[f64; 2]> {
    let (du, dv) = (to[0] - from[0], to[1] - from[1]);
    let chord = du.hypot(dv);
    let half = chord / 2.0;
    if half - radius.abs() > ARC_TOLERANCE + SAME_POSITION {
        return Err("R is too short to reach the end point".into());
    }
    let height = (radius * radius - half * half).max(0.0).sqrt();
    let rise = if ccw == (radius > 0.0) { height } else { -height };
    // From the middle of the chord, by the rise to the left: along (-dv, du).
    Ok([
        from[0] + du / 2.0 - rise * dv / chord,
        from[1] + dv / 2.0 + rise * du / chord,
    ])
}
