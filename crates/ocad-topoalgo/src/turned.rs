//! Exact sections of turned surfaces by planes.
//!
//! A meridian point keeps its height and its distance from the axis as it
//! turns, so the plane meets its circle at two places given in closed form. A
//! cylinder lying across the axis is two level lines at that height, and each
//! meets the circle likewise.

use ocad_brep::RevolutionSurface;
use ocad_geom::{Circle3, Cylinder};
use ocad_geomalgo::SectionCurve;
use ocad_kernel::fast_path::{self, PathId};
use ocad_math::Tolerances;

use crate::domain::{DomainError, crossings_between};
use crate::paired::{Pair, carrier_domain, paired_curves};
use crate::ruled::stops;

/// The curves in which `plane` cuts a turned surface over the meridian's
/// `window`, or `None` where it touches the surface too nearly to tell.
pub(crate) fn revolution_plane_curves(
    wall: &RevolutionSurface,
    window: (f64, f64),
    plane: &ocad_geom::Plane,
    t: &Tolerances,
) -> Option<Vec<SectionCurve>> {
    let domain = carrier_domain(&wall.basis, window)?;
    let normal = plane.normal();
    let rise = normal.dot(&wall.dir);
    let flat = normal - wall.dir * rise;
    let distance = normal.dot(&(plane.origin() - wall.origin));
    let lean = flat.norm();
    if lean <= 1.0e-9 {
        return level_circles(wall, domain, distance / rise, t);
    }
    // Off the axis along the plane's normal, and across it.
    let out = flat / lean;
    let across = wall.dir.cross(&out);
    let place = |v: f64| {
        let q = wall.basis.point(v).ok()? - wall.origin;
        let height = q.dot(&wall.dir);
        let radius = (q - wall.dir * height).norm();
        let reach = (distance - rise * height) / lean;
        Some(Pair {
            middle: wall.origin + wall.dir * height + out * reach,
            across,
            square: (radius - reach) * (radius + reach),
        })
    };
    paired_curves(&wall.basis, domain, &place, t)
}

/// The curves in which a cylinder lying square across the axis cuts a turned
/// surface, or `None` where it stands otherwise, reaches past the surface's
/// side, or touches it too nearly to tell.
pub(crate) fn revolution_cylinder_curves(
    wall: &RevolutionSurface,
    window: (f64, f64),
    tube: &Cylinder,
    t: &Tolerances,
) -> Option<Vec<SectionCurve>> {
    /// The least part of a circle's squared radius a line may leave ahead: the
    /// two places it meets the circle at run together as this goes to zero.
    const CLEAR: f64 = 1.0e-4;
    let along = tube.axis();
    if along.dot(&wall.dir).abs() > 1.0e-12 {
        return None;
    }
    let domain = carrier_domain(&wall.basis, window)?;
    let side = wall.dir.cross(&along);
    let from = tube.origin() - wall.origin;
    let (aside, level) = (from.dot(&side), from.dot(&wall.dir));
    let place = |v: f64, way: f64| {
        let q = wall.basis.point(v).ok()? - wall.origin;
        let height = q.dot(&wall.dir);
        let reach = (q - wall.dir * height).norm_squared();
        let square = (tube.radius() - height + level) * (tube.radius() + height - level);
        let half = square.max(0.0).sqrt();
        let ahead = |line: f64| {
            let left = reach - line * line;
            (left > CLEAR * reach).then(|| left.sqrt())
        };
        let centre = wall.origin + wall.dir * height + side * aside;
        let Some(sum) = ahead(aside + half).zip(ahead(aside - half)) else {
            // Clear of the cylinder nothing is asked of the two places.
            return (square < 0.0).then_some(Pair {
                middle: centre,
                across: side,
                square,
            });
        };
        let sum = sum.0 + sum.1;
        Some(Pair {
            middle: centre + along * (0.5 * way * sum),
            across: side - along * (2.0 * way * aside / sum),
            square,
        })
    };
    fast_path::attempt(PathId::TurnedCylinderSection, || {
        let mut curves = Vec::new();
        for way in [1.0, -1.0] {
            curves.extend(paired_curves(&wall.basis, domain, &|v| place(v, way), t)?);
        }
        Some(curves)
    })
}

/// The circles of a turned surface at one height.
fn level_circles(
    wall: &RevolutionSurface,
    domain: (f64, f64),
    height: f64,
    t: &Tolerances,
) -> Option<Vec<SectionCurve>> {
    let off = |v: f64| {
        let q = wall.basis.point(v).ok()?;
        Some((q - wall.origin).dot(&wall.dir) - height)
    };
    let clear = 10.0 * t.linear.max(1.0e-9);
    let mut places = crossings_between(
        &stops(Some(&wall.basis), domain),
        &|v| off(v).ok_or(DomainError::Unsupported),
        &|_, left| Ok(left.abs() < clear),
    )
    .ok()?;
    places.dedup();
    let centre = wall.origin + wall.dir * height;
    let mut circles = Vec::new();
    for v in places {
        let q = wall.basis.point(v).ok()? - wall.origin;
        let arm = q - wall.dir * q.dot(&wall.dir);
        if arm.norm() <= clear {
            continue;
        }
        let x = arm.normalize();
        let circle = Circle3::try_new(centre, x, wall.dir.cross(&x), arm.norm()).ok()?;
        circles.push(SectionCurve::Circle(circle));
    }
    Some(circles)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::{Point3, Vector3, Vector4};
    use ocad_brep::Curve3;

    /// Bores through the axis and beside it leave two closed sections, one on
    /// each side; one that breaks out of the wall's side is left to marching.
    #[test]
    fn a_cross_bore_cuts_a_turned_wall_to_the_last_digits() {
        let at = |x: f64, z: f64| Vector4::new(x, 0.0, z, 1.0);
        let meridian = ocad_geom::BSplineCurve::try_new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![at(5.5, 0.0), at(6.5, 4.5), at(5.5, 9.0)],
        )
        .unwrap();
        let wall =
            RevolutionSurface::try_new(Curve3::Spline(meridian), Point3::origin(), Vector3::z())
                .unwrap();
        let t = Tolerances {
            linear: 1.0e-7,
            angular: 1.0e-12,
        };
        let along = Vector3::new(0.8, 0.6, 0.0);
        let side = Vector3::z().cross(&along);
        let cut = |aside: f64| {
            let origin = side * aside + Vector3::z() * 5.0;
            let tube =
                Cylinder::try_new(origin.into(), along, side, along.cross(&side), 1.3).unwrap();
            revolution_cylinder_curves(&wall, (0.0, 1.0), &tube, &t)
        };
        for aside in [0.0, 2.5] {
            let curves = cut(aside).unwrap();
            assert_eq!(curves.len(), 2);
            for curve in curves {
                let SectionCurve::Spline(curve) = curve else {
                    panic!("a spline");
                };
                let (lo, hi) = curve.domain();
                for k in 0..=997 {
                    let p = curve.point(lo + (hi - lo) * f64::from(k) / 997.0).unwrap();
                    let off_tube = (p.coords.dot(&side) - aside).hypot(p.z - 5.0) - 1.3;
                    let s = p.z / 9.0;
                    let off_wall = p.x.hypot(p.y) - (5.5 + 2.0 * s * (1.0 - s));
                    assert!(off_tube.abs() < 1.0e-8, "{off_tube:e}");
                    assert!(off_wall.abs() < 1.0e-8, "{off_wall:e}");
                }
            }
        }
        assert!(cut(5.5).is_none());
    }
}
