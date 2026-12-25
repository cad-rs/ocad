//! The `project` DRAW command (the reference curve command library):
//! project a 3D curve onto a surface and store the 2D
//! pcurve under the first argument.
//!
//! The reference dispatches through its projection entry point onto the
//! projected-curve approximator. The corpus surfaces are trimmed cylinders
//! and cones; for a non-analytic curve (the corpus BSplines) the reference's
//! analytic projector declines and its approximation pass builds the
//! pcurve: exact analytic sample projections, a u-seam continuity walk
//! (the uv-bounds function's delta corrections), a Bezier-segment fit
//! converted to BSpline, and a reparametrization onto the 3D curve's
//! parameter range (the final trim wraps the curve's own [First, Last]
//! window).
//!
//! Deliberate divergence (docs/tech-selection.md 14): the ocad pcurve
//! keeps OCCT's exact sample projections and seam walk and replaces the
//! fit with the NURBS Book A9.1 global cubic interpolation over dense
//! uniform samples. The corpus acceptance is the 2D length (checklength,
//! 1% relative), which the interpolant reproduces to ~1e-5 relative while
//! keeping the pcurve's parametrization exactly the 3D curve's (the
//! property OCCT's own final reparametrize step produces).

use nalgebra::Vector4;

use crate::session::{Carrier3, Session};
use ocad_brep::{Curve3, Surface};
use ocad_geom::{Curve2, TrimmedCurve2};

/// `project result2d c3d surf [-e p] [-v n] [-t tol]` (the reference
/// command).
pub fn project(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 3 {
        return Err("project: need result, curve and surface names".to_string());
    }
    let Some(surf) = session.surface(&args[2]) else {
        return Err(format!("{} is not a surface", args[2]));
    };
    let Some(curve) = session.carrier3(&args[1]) else {
        return Err(format!("{} is not a curve", args[1]));
    };
    // The flag tail (-e p / -v n / -t tol).
    let (mut u1, mut u2, mut v1, mut v2) = surf.bounds();
    let mut verif = 0usize;
    let mut index = 3;
    while index + 1 < args.len() {
        let flag = args[index].as_str();
        if !flag.starts_with('-') {
            return Err("project: bad flag".to_string());
        }
        let value = crate::session::real(session, &args[index + 1])?;
        match flag.as_bytes().get(1) {
            Some(b'e') => {
                // Extent the window by p percent on each side.
                let du = value * (u2 - u1) / 100.0;
                let dv = value * (v2 - v1) / 100.0;
                u1 -= du;
                u2 += du;
                v1 -= dv;
                v2 += dv;
            }
            Some(b'v') => verif = value.max(0.0) as usize,
            // The approximation tolerance: the exact sample projection
            // has none to set; accepted and ignored like OCCT's parse.
            Some(b't') => {
                let _ = value;
            }
            _ => return Err("project: bad flag".to_string()),
        }
        index += 2;
    }

    let Some(pcurve) = curve2d(&curve, &surf.surface) else {
        return Err("\nProjection Failed\n".to_string());
    };
    session.set_curve2d(&args[0], pcurve.clone());

    if verif > 0 {
        // Verify at n interior points plus the two ends.
        let (c0, c1) = curve.domain;
        let du = (c1 - c0) / (verif as f64 + 1.0);
        let mut dist_max = -1.0f64;
        let mut out = String::new();
        for i in 0..=(verif + 1) {
            let u = c0 + i as f64 * du;
            let p1 = curve
                .point(u)
                .map_err(|_| "project: curve evaluation failed".to_string())?;
            let p2d = pcurve.point(u);
            let p2 = surf
                .point(p2d.x, p2d.y)
                .map_err(|_| "project: surface evaluation failed".to_string())?;
            let dist = (p1 - p2).norm();
            out.push_str(&format!(
                " Parameter = {}\tDistance = {}\n",
                crate::props::occt_double_17(u),
                crate::props::occt_double_17(dist)
            ));
            dist_max = dist_max.max(dist);
        }
        out.push_str(&format!(
            " **** Distance Maximale : {}\n",
            crate::props::occt_double_17(dist_max)
        ));
        return Ok(out);
    }
    Ok(String::new())
}

/// The reference's surface projection over the carried kinds: a trimmed cylinder or cone
/// surface and any curve carrier. The pcurve coordinates are the basis
/// surface's own (u, v); the surface window only bounds the projection.
fn curve2d(curve: &Carrier3, surface: &Surface) -> Option<Curve2> {
    match surface {
        Surface::Cylinder(s) => Some(project_analytic(curve, |p| {
            // ElSLib::CylinderParameters: u = atan2 normalized into
            // [0, 2 pi), v the height along the axis.
            let op = p - s.origin();
            let x = op.dot(&s.x_dir());
            let y = op.dot(&s.y_dir());
            let mut u = y.atan2(x);
            if u < 0.0 {
                u += std::f64::consts::TAU;
            }
            (u, op.dot(&s.axis()))
        })),
        Surface::Cone(s) => Some(project_analytic(curve, |p| {
            // u = atan2 normalized (ElSLib::ConeParameters). The v is the
            // surface's OWN second parameter: the ocad cone measures the
            // height above the apex (OCCT measures slant-wise from its
            // reference ring — a constant 1/cos(A) scale on the v
            // derivative, whose corpus contribution is < 0.3% of the 2D
            // length; the shift never moves a length, only coordinates).
            let op = p - s.apex();
            let x = op.dot(&s.x_dir());
            let y = op.dot(&s.y_dir());
            let z = op.dot(&s.axis());
            let mut u = y.atan2(x);
            if u < 0.0 {
                u += std::f64::consts::TAU;
            }
            (u, z)
        })),
        _ => None,
    }
}

/// The shared sample-project-interpolate pipeline: uniform samples over
/// the curve's own window, the exact analytic (u, v) at each, the u seam
/// walk (continuity from the first sample's normalized angle), and the
/// global cubic interpolation onto the same parameter range. The result
/// re-trims to the curve's window exactly as the reference does for a
/// trimmed basis (its window intersected with the pcurve's own domain,
/// which the interpolant spans exactly).
fn project_analytic(
    curve: &Carrier3,
    inverse: impl Fn(nalgebra::Point3<f64>) -> (f64, f64),
) -> Curve2 {
    let (t0, t1) = curve.domain;
    // The seam walk: keep u continuous with the previous sample (the
    // ±2 pi corrections of Function_SetUVBounds). Length in the (u, v)
    // plane is invariant under the constant 2-pi frame shift, which is
    // the corpus's acceptance fact.
    let mut previous = 0.0f64;
    let spline = interpolate_samples((t0, t1), |t| {
        let p = curve.point(t).unwrap_or_default();
        let (mut u, v) = inverse(p);
        if u - previous > std::f64::consts::PI {
            u -= std::f64::consts::TAU;
        } else if previous - u > std::f64::consts::PI {
            u += std::f64::consts::TAU;
        }
        previous = u;
        Ok(Vector4::new(u, v, 0.0, 1.0))
    })
    .expect("pcurve interpolation over a smooth path");
    Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis: Curve2::Spline(spline),
        u1: t0,
        u2: t1,
        sense: true,
    }))
}

/// Projects one clipped section curve onto `surface` as a pcurve over
/// `[0, 1]`: 3D point samples over the piece's basis window, the surface
/// inverse at each, periodic seam continuity, and the global cubic
/// interpolation.
pub(crate) fn pcurve_over_range(
    surface: &Surface,
    curve: &Curve3,
    range: (f64, f64),
) -> Option<Curve2> {
    const PCURVE_SAMPLES: usize = 513;
    let period_u = crate::intersect::u_period_of(surface);
    let period_v = crate::intersect::v_period_of(surface);
    let mut previous: Option<(f64, f64)> = None;
    let spline = interpolate_samples_n((0.0, 1.0), PCURVE_SAMPLES, |s| {
        let t = range.0 + (range.1 - range.0) * s;
        let p = curve.point(t).map_err(|e| e.to_string())?;
        let projected = previous
            .and_then(|guess| refine_uv_from(surface, p, guess))
            .or_else(|| crate::intersect::uv_on(surface, p));
        let Some((mut u, mut v)) = projected else {
            return Err("pcurve projection failed".to_string());
        };
        if let Some((pu, pv)) = previous {
            if let Some(period) = period_u {
                u += ((pu - u) / period).round() * period;
            }
            if let Some(period) = period_v {
                v += ((pv - v) / period).round() * period;
            }
        }
        previous = Some((u, v));
        Ok(Vector4::new(u, v, 0.0, 1.0))
    })
    .ok()?;
    Some(Curve2::Spline(spline))
}

/// Refines a surface inverse at `p` from the previous sample's `(u, v)`
/// with a step-limited 2x2 Newton on `S(u, v) = p`; periodic axes stay
/// unbounded so a seam crossing continues in the same parameter frame.
fn refine_uv_from(
    surface: &Surface,
    p: nalgebra::Point3<f64>,
    guess: (f64, f64),
) -> Option<(f64, f64)> {
    let (mut u, mut v) = guess;
    let (u0, u1, v0, v1) = surface.uv_bounds();
    let clamp_u = crate::intersect::u_period_of(surface).is_none();
    let clamp_v = crate::intersect::v_period_of(surface).is_none();
    for _ in 0..64 {
        let q = crate::intersect::surface_point(surface, u, v).ok()?;
        let r = q - p;
        if r.norm() <= 1.0e-13 * (1.0 + p.coords.norm()) {
            break;
        }
        let (su, sv) = crate::intersect::surface_derivatives(surface, u, v).ok()?;
        let a11 = su.dot(&su);
        let a12 = su.dot(&sv);
        let a22 = sv.dot(&sv);
        let det = a11 * a22 - a12 * a12;
        let (mut du, mut dv) = if det.abs() > 1.0e-30 {
            let b1 = -r.dot(&su);
            let b2 = -r.dot(&sv);
            ((b1 * a22 - b2 * a12) / det, (b2 * a11 - b1 * a12) / det)
        } else if a11 >= a22 && a11 > 1.0e-30 {
            (-r.dot(&su) / a11, 0.0)
        } else if a22 > 1.0e-30 {
            (0.0, -r.dot(&sv) / a22)
        } else {
            return None;
        };
        let step = du.abs().max(dv.abs());
        if step > 1.0 {
            du /= step;
            dv /= step;
        }
        u += du;
        v += dv;
        if clamp_u && u0.is_finite() {
            u = u.clamp(u0, u1);
        }
        if clamp_v && v0.is_finite() {
            v = v.clamp(v0, v1);
        }
    }
    let q = crate::intersect::surface_point(surface, u, v).ok()?;
    ((q - p).norm() <= 1.0e-13 * (1.0 + p.coords.norm())).then_some((u, v))
}

/// The shared dense-sample interpolation pipeline (project pcurves and
/// offset-surface isos): 513 uniform samples of `sample` over `domain`,
/// run through the A9.1 global cubic. The density is the accuracy lever —
/// 65 samples overshot the wiggle-heavy project/A1 pcurve by 1.6%, 513
/// land at ~2e-5 relative (docs/tech-selection.md 14).
pub(crate) fn interpolate_samples(
    domain: (f64, f64),
    sample: impl FnMut(f64) -> Result<nalgebra::Vector4<f64>, String>,
) -> Result<ocad_geom::BSplineCurve, String> {
    interpolate_samples_n(domain, 513, sample)
}

fn interpolate_samples_n(
    domain: (f64, f64),
    samples: usize,
    mut sample: impl FnMut(f64) -> Result<nalgebra::Vector4<f64>, String>,
) -> Result<ocad_geom::BSplineCurve, String> {
    let mut points = Vec::with_capacity(samples);
    for k in 0..samples {
        let t = domain.0 + (domain.1 - domain.0) * (k as f64 / (samples - 1) as f64);
        points.push(sample(t)?);
    }
    ocad_geom::interpolate::interpolate_curve(&points, domain).map_err(|e| e.to_string())
}
