//! The lower surface of the cutter, and where it reaches lowest along a slope:
//! the floor that a piece leaves in one column of voxels.

use super::{Motion, ON_SURFACE, TINY};
use crate::tool::{half_angle, tangent_point, CutterShape};

/// The lower surface of the cutter: the height above the tip at each radius.
/// Flat up to `flat`, a sphere up to `join`, a cone up to `radius`, each part
/// only where the shape has it.
///
/// ```text
///    |                 |
///     \               /     cone, from join to radius
///       '.__       __.'       sphere, from flat to join
///           '-----'           flat
/// ```
///
/// All of it lies ON_SURFACE outside the cutter, outward and downward.
pub(super) struct Profile {
    radius: f64,
    flat: f64,
    /// Radius of the sphere, 0 if there is none.
    sphere: f64,
    join: f64,
    join_height: f64,
    /// Rise of the cone per mm outward.
    slope: f64,
}

impl Profile {
    pub(super) fn new(cutter: &CutterShape) -> Profile {
        let exact = Profile::exact(cutter);
        let sphere = if exact.sphere > 0.0 { exact.sphere + ON_SURFACE } else { 0.0 };
        Profile {
            radius: exact.radius + ON_SURFACE,
            flat: exact.flat + ON_SURFACE,
            sphere,
            join: exact.join + ON_SURFACE,
            ..exact
        }
    }

    /// The surface of the cutter as it is.
    fn exact(cutter: &CutterShape) -> Profile {
        let radius = cutter.max_radius();
        // A flat bottom up to `flat`, then a cone; the other shapes change this.
        let flat_to = |flat, slope| Profile {
            radius,
            flat,
            sphere: 0.0,
            join: flat,
            join_height: 0.0,
            slope,
        };
        match *cutter {
            CutterShape::Flat { .. } => flat_to(radius, 0.0),
            CutterShape::Ball { .. } => {
                Profile { sphere: radius, join: radius, ..flat_to(0.0, 0.0) }
            }
            CutterShape::V { angle, tip_diameter, .. } => {
                flat_to(tip_diameter / 2.0, 1.0 / half_angle(angle).tan())
            }
            CutterShape::TaperedBall { angle, tip_radius, .. } => {
                let tangent = tangent_point(angle, tip_radius);
                let cone = flat_to(0.0, 1.0 / half_angle(angle).tan());
                Profile {
                    sphere: tip_radius,
                    join: tangent.radial,
                    join_height: tangent.height,
                    ..cone
                }
            }
        }
    }

    /// The height of the surface above the tip at this distance from the axis.
    fn height(&self, radial: f64) -> f64 {
        let exact = if radial <= self.flat {
            0.0
        } else if radial <= self.join {
            self.sphere - (self.sphere * self.sphere - radial * radial).max(0.0).sqrt()
        } else {
            self.join_height + (radial - self.join) * self.slope
        };
        exact - ON_SURFACE
    }

    /// A column passes the axis at distance `c`, and the tip climbs `k` mm per
    /// mm along the path. Where along the path, measured from the closest
    /// approach and toward the lower tip, does the surface reach lowest?
    fn lowest_along(&self, c: f64, k: f64) -> f64 {
        if k == 0.0 {
            return 0.0;
        }
        // It is where the surface rises along the path as fast as the tip
        // climbs: on the sphere if there is such a place,
        if self.sphere > 0.0 && c < self.join {
            let s = k * ((self.sphere * self.sphere - c * c) / (1.0 + k * k)).sqrt();
            if c * c + s * s <= self.join * self.join {
                return s;
            }
        }
        // else on the cone, or at the rim if the tip climbs faster than it.
        let on_cone = if k < self.slope {
            k * c / (self.slope * self.slope - k * k).sqrt()
        } else {
            f64::INFINITY
        };
        on_cone.max((self.join * self.join - c * c).max(0.0).sqrt())
    }

    /// How low, seen from a point of the stock, the piece brings the lower
    /// surface above or below it: the floor, everything above which is swept too.
    /// At zero or below, the point itself is swept. None if the cutter never
    /// comes over or under the point.
    // The innermost step of all: a call here makes a simulation a fifth slower.
    #[inline(always)]
    pub(super) fn floor(&self, point: Motion) -> Option<f64> {
        // Across the tool: the point is at `a` from the axis and moves by `e`.
        // Along it: the tip is, seen from the point, at z0 and goes to z0 + dz.
        let Motion { from: [ax, ay, above_tip], step: [ex, ey, rise] } = point;
        let (a, e, z0, dz) = ([ax, ay], [ex, ey], -above_tip, -rise);
        let length = (e[0] * e[0] + e[1] * e[1]).sqrt();
        // The point does not move across the tool: a plunge, or nothing.
        if !(length > TINY) {
            let radial = (a[0] * a[0] + a[1] * a[1]).sqrt();
            return (radial <= self.radius).then(|| z0 + dz.min(0.0) + self.height(radial));
        }
        // The line on which the point moves passes the axis at distance c, and
        // is within the radius for `half` to each side of the closest approach.
        let c = (a[0] * e[1] - a[1] * e[0]).abs() / length;
        if !(c <= self.radius) {
            return None;
        }
        let half = (self.radius * self.radius - c * c).sqrt();
        // Position along the path, 0 at the closest approach.
        let start = (a[0] * e[0] + a[1] * e[1]) / length;
        let (low, high) = (start.max(-half), (start + length).min(half));
        if low > high {
            return None;
        }
        // Convex, so the best allowed place is the one nearest the best one.
        let best = self.lowest_along(c, (dz / length).abs());
        let s = if dz > 0.0 { -best } else { best }.max(low).min(high);
        let radial = (c * c + s * s).sqrt().min(self.radius);
        Some(z0 + dz * ((s - start) / length) + self.height(radial))
    }
}
