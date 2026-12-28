//! The lower surface of the cutter, and where it reaches lowest along a slope.

use super::{ON_SURFACE, TINY};
use crate::tool::{half_angle, tangent_point, CutterShape};

/// The lower surface of the cutter: the height above the tip at each radius.
/// Flat up to `flat`, a sphere up to `join`, a cone up to `radius`.
/// All of it lies ON_SURFACE outside the cutter, outward and downward.
pub(super) struct Profile {
    radius: f64,
    flat: f64,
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
    fn lowest_at(&self, c: f64, k: f64) -> f64 {
        if k == 0.0 {
            return 0.0;
        }
        if self.sphere > 0.0 && c < self.join {
            let s = k * ((self.sphere * self.sphere - c * c) / (1.0 + k * k)).sqrt();
            if c * c + s * s <= self.join * self.join {
                return s;
            }
        }
        let on_cone = if k < self.slope {
            k * c / (self.slope * self.slope - k * k).sqrt()
        } else {
            f64::INFINITY
        };
        on_cone.max((self.join * self.join - c * c).max(0.0).sqrt())
    }

    /// The column is at `a` from the axis, moving by `e` over the piece, while
    /// the tip goes from height z0 to z0 + dz. The lowest height the cutter
    /// reaches in the column; everything above it is swept too.
    #[inline]
    pub(super) fn lowest(&self, a: [f64; 2], e: [f64; 2], z0: f64, dz: f64) -> Option<f64> {
        let length = (e[0] * e[0] + e[1] * e[1]).sqrt();
        if !(length > TINY) {
            let radial = (a[0] * a[0] + a[1] * a[1]).sqrt();
            return (radial <= self.radius).then(|| z0 + dz.min(0.0) + self.height(radial));
        }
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
        let best = self.lowest_at(c, (dz / length).abs());
        let s = if dz > 0.0 { -best } else { best }.max(low).min(high);
        let radial = (c * c + s * s).sqrt().min(self.radius);
        Some(z0 + dz * ((s - start) / length) + self.height(radial))
    }
}
