//! Per-parameter surface and curve resolutions: the parameter increments
//! that move the geometric point by a given 3D distance, following the
//! reference adaptor's type-specific resolution rules.

use ocad_brep::{Curve3, Surface};

use crate::shrink::CONFUSION;

fn angle_resolution(r3d: f64, radius: f64) -> f64 {
    if radius > CONFUSION {
        let res = r3d / (2.0 * radius);
        if res <= 1.0 {
            2.0 * res.asin()
        } else {
            std::f64::consts::TAU
        }
    } else {
        0.0
    }
}

fn bspline_curve_resolution(curve: &ocad_geom::BSplineCurve, r3d: f64) -> f64 {
    let controls = curve.controls();
    let degree = curve.degree();
    let knots = curve.knots();
    let n = controls.len();
    if n < 2 || degree == 0 {
        return r3d * 0.01;
    }
    let rational = controls.iter().any(|c| (c.w - 1.0).abs() > 1.0e-12);
    let min_weight = controls.iter().map(|c| c.w).fold(f64::INFINITY, f64::min);
    let mut max_derivative = 0.0f64;
    for i in 1..n {
        let d = knots[i + degree] - knots[i];
        let inv = if d.abs() > 0.0 { 1.0 / d } else { 0.0 };
        if !rational {
            let a = controls[i];
            let b = controls[i - 1];
            let v = (a.x - b.x).abs() + (a.y - b.y).abs() + (a.z - b.z).abs();
            max_derivative = max_derivative.max(v * inv);
        } else {
            let lo = i.saturating_sub(degree + 1);
            let hi = (i + 2 * degree + 1).min(n - 1);
            let a = controls[i];
            let b = controls[i - 1];
            for &p in &controls[lo..=hi] {
                let dx = ((p.x - a.x) * a.w - (p.x - b.x) * b.w).abs();
                let dy = ((p.y - a.y) * a.w - (p.y - b.y) * b.w).abs();
                let dz = ((p.z - a.z) * a.w - (p.z - b.z) * b.w).abs();
                max_derivative = max_derivative.max((dx + dy + dz) * inv);
            }
        }
    }
    if rational && min_weight > 0.0 {
        max_derivative /= min_weight;
    }
    max_derivative *= degree as f64;
    if max_derivative > 0.0 {
        r3d / max_derivative
    } else {
        0.0
    }
}

pub(crate) fn curve_resolution_basis(curve: &Curve3, r3d: f64) -> f64 {
    match curve {
        Curve3::Line(_) => r3d,
        Curve3::Circle(c) => angle_resolution(r3d, c.radius()),
        Curve3::Ellipse(e) => r3d / e.major_radius(),
        Curve3::Spline(c) => bspline_curve_resolution(c, r3d),
        Curve3::Trimmed(t) => curve_resolution_basis(&t.basis, r3d),
        Curve3::Offset(o) => curve_resolution_basis(&o.basis, r3d),
        _ => r3d * 0.01,
    }
}

/// The `(u, v)` parameter increments moving the surface point by `r3d`:
/// the reference adaptor's surface-type resolution rules, with the
/// caller's parameter window for the cone's radius extent.
pub fn surface_resolution(
    surface: &Surface,
    win: ((f64, f64), (f64, f64)),
    r3d: f64,
) -> (f64, f64) {
    match surface {
        Surface::Plane(_) => (r3d, r3d),
        Surface::Cylinder(c) => (angle_resolution(r3d, c.radius()), r3d),
        Surface::Cone(c) => {
            let (v0, v1) = win.1;
            if !v0.is_finite() || !v1.is_finite() || (v1 - v0).abs() > 1.0e10 {
                return (r3d * 0.01, r3d);
            }
            let radius =
                v0.abs().max(v1.abs()) * ocad_math::deterministic::tan(c.semi_angle()).abs();
            let u = if radius > CONFUSION {
                r3d / radius
            } else {
                0.0
            };
            (u, r3d * ocad_math::deterministic::cos(c.semi_angle()).abs())
        }
        Surface::Sphere(s) => {
            let r = angle_resolution(r3d, s.radius());
            (r, r)
        }
        Surface::Torus(t) => (
            angle_resolution(r3d, t.major_radius() + t.minor_radius()),
            angle_resolution(r3d, t.minor_radius()),
        ),
        Surface::Extrusion(e) => (curve_resolution_basis(&e.basis, r3d), r3d),
        Surface::Revolution(rev) => (r3d * 0.01, curve_resolution_basis(&rev.basis, r3d)),
        Surface::Spline(s) => s.resolution(r3d),
        Surface::Offset(o) => surface_resolution(&o.basis, win, r3d),
    }
}
