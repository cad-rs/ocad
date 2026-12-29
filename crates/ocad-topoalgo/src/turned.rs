//! Exact sections of turned surfaces by planes.
//!
//! A meridian point keeps its height and its distance from the axis as it
//! turns, so the plane meets its circle at two places given in closed form.

use ocad_brep::RevolutionSurface;
use ocad_geom::Circle3;
use ocad_geomalgo::SectionCurve;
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
