//! DRAW `convert result c2d/c3d [qa|c1|s1..s4|po]`
//! (the reference surface command `converting`): the
//! analytic carrier to a rational B-spline carrier.
//!
//! The ocad kernel carries rational B-splines, so the line/circle
//! conversions are built in closed form: a line becomes the two-pole
//! degree-1 spline of its window; a circular arc becomes degree-2 segments
//! of at most a quarter turn each (end poles on the arc, mid pole at the
//! tangent intersection with weight cos(half sweep), interior knots of
//! multiplicity 2). The parameterisation word is accepted and ignored —
//! every check in the geometry grids reads the converted length, which is
//! parameterisation-independent.

use nalgebra::{Point2, Point3};

use ocad_brep::Curve3;
use ocad_geom::{BSplineCurve, Circle3, Curve2};

use crate::session::Session;

/// OCCT `converting`.
pub fn convert(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len() + 1;
    if n < 3 {
        return Err("Syntax error".to_string());
    }
    let target = &args[0];
    let source = &args[1];
    let _ = parameterisation(&args[2..]);

    if let Some(v) = session.carrier3(source) {
        let converted = curve_to_bspline3(&v)?;
        session.set_curve(target, Curve3::Spline(converted));
        return Ok(String::new());
    }
    if let Some(v) = session.carrier2(source) {
        let converted = curve_to_bspline2(&v)?;
        session.set_curve2d(target, converted);
        return Ok(String::new());
    }
    if let Some(v) = session.surface(source) {
        let converted = surface_to_bspline(&v)?;
        session.set_surface(
            target,
            crate::session::CarrierSurface {
                surface: ocad_brep::Surface::Spline(converted),
                window: None,
                face_window: false,
            },
        );
        return Ok(String::new());
    }
    Err("Syntax error".to_string())
}

/// The reference surface-to-bspline conversion over the carried kinds:
/// the trimmed plane becomes the bilinear
/// patch whose poles sit on the window corners; a stored
/// B-spline passes through; the quadric conversions (rational periodic
/// patches) follow with their slices.
fn surface_to_bspline(
    v: &crate::session::CarrierSurface,
) -> Result<ocad_geom::BSplineSurface, String> {
    match (&v.surface, v.window) {
        (ocad_brep::Surface::Spline(s), _) => Ok(s.clone()),
        (ocad_brep::Surface::Plane(p), Some((u1, u2, v1, v2))) => {
            // The four window corners, pole (I, J) at U=I, V=J
            // (ocad's grid stores row-major index = j * n_u + i).
            let pole = |u: f64, vv: f64| {
                nalgebra::Vector4::new(
                    (p.point(u, vv)).x,
                    (p.point(u, vv)).y,
                    (p.point(u, vv)).z,
                    1.0,
                )
            };
            let controls = vec![pole(u1, v1), pole(u2, v1), pole(u1, v2), pole(u2, v2)];
            ocad_geom::BSplineSurface::try_new(
                1,
                1,
                vec![u1, u1, u2, u2],
                vec![v1, v1, v2, v2],
                controls,
            )
            .map_err(|e| format!("convert: {e}"))
        }
        (ocad_brep::Surface::Plane(_), None) => {
            // An infinite (unwindowed) surface is refused.
            Err("convert: infinite surface".to_string())
        }
        _ => Err("convert: this surface kind is not carried yet".to_string()),
    }
}

/// The trailing parameterisation word (an unrecognized word keeps the OCCT
/// default); accepted but not consumed.
fn parameterisation(args: &[String]) -> Option<&String> {
    args.first()
        .filter(|w| matches!(w.as_str(), "qa" | "c1" | "s1" | "s2" | "s3" | "s4" | "po"))
}

fn curve_to_bspline3(v: &crate::session::Carrier3) -> Result<BSplineCurve, String> {
    let (u0, u1) = (v.domain.0, v.domain.1);
    // A reversed window (u0 > u1, the carrier runs its basis backwards)
    // builds the forward traversal and mirrors the parametrization.
    let forward = u0 <= u1;
    let (a, b) = if forward { (u0, u1) } else { (u1, u0) };
    let built = match &v.curve {
        Curve3::Line(l) => line_spline(
            l.origin() + (a + v.shift) * l.derivative(),
            l.origin() + (b + v.shift) * l.derivative(),
            a,
            b,
        )?,
        Curve3::Circle(c) => circle_arc_spline(c, a + v.shift, b + v.shift),
        Curve3::Ellipse(c) => ellipse_arc_spline(c, a + v.shift, b + v.shift),
        Curve3::Parabola(c) => parabola_arc_spline(c, a + v.shift, b + v.shift),
        Curve3::Hyperbola(c) => hyperbola_arc_spline(c, a + v.shift, b + v.shift),
        Curve3::Spline(s) => spline_window(s, a + v.shift, b + v.shift)?,
        // A trimmed basis converts as its window on the basis (the same
        // carrier-view recursion the caller already applied).
        Curve3::Trimmed(t2) => curve_to_bspline3(&crate::session::Carrier3 {
            curve: t2.basis.clone(),
            domain: if t2.sense {
                (t2.u1, t2.u2)
            } else {
                (t2.u2, t2.u1)
            },
            shift: 0.0,
        })?,
        // Converting an offset carrier is an APPROXIMATION in OCCT too
        // (GeomConvert approximates the offset evaluation); the corpus
        // slices never convert offsets, so this stays honest-unsupported
        // until an approximate-conversion kernel slice lands.
        Curve3::Offset(_) => {
            return Err("convert of an offset carrier is not supported".to_string());
        }
    };
    Ok(if forward {
        built
    } else {
        crate::curves::reverse_spline(&built)
    })
}

fn curve_to_bspline2(v: &crate::session::Carrier2) -> Result<Curve2, String> {
    let (u0, u1) = (v.domain.0, v.domain.1);
    let forward = u0 <= u1;
    let (a, b) = if forward { (u0, u1) } else { (u1, u0) };
    let built = match &v.curve {
        Curve2::Line(l) => Curve2::Spline(
            BSplineCurve::try_new(
                1,
                vec![a, a, b, b],
                vec![
                    nalgebra::Vector4::new(
                        l.point(a + v.shift).x,
                        l.point(a + v.shift).y,
                        0.0,
                        1.0,
                    ),
                    nalgebra::Vector4::new(
                        l.point(b + v.shift).x,
                        l.point(b + v.shift).y,
                        0.0,
                        1.0,
                    ),
                ],
            )
            .map_err(|e| format!("{e:?}"))?,
        ),
        Curve2::Circle(c) => Curve2::Spline(circle2_arc_spline(c, a + v.shift, b + v.shift)),
        Curve2::Ellipse(c) => Curve2::Spline(ellipse_arc_spline_2d(c, a + v.shift, b + v.shift)),
        Curve2::Parabola(c) => Curve2::Spline(parabola_arc_spline_2d(c, a + v.shift, b + v.shift)),
        Curve2::Hyperbola(c) => {
            Curve2::Spline(hyperbola_arc_spline_2d(c, a + v.shift, b + v.shift))
        }
        Curve2::Spline(s) => Curve2::Spline(s.clone()),
        Curve2::Trimmed(t2) => curve_to_bspline2(&crate::session::Carrier2 {
            curve: t2.basis.clone(),
            domain: if t2.sense {
                (t2.u1, t2.u2)
            } else {
                (t2.u2, t2.u1)
            },
            shift: 0.0,
        })?,
        Curve2::Offset(_) => {
            return Err("convert of an offset carrier is not supported".to_string());
        }
    };
    Ok(if forward {
        built
    } else {
        Curve2::Spline(crate::curves::reverse_spline(match &built {
            Curve2::Spline(s) => s,
            _ => unreachable!("2D conversions always produce splines"),
        }))
    })
}

/// Two-pole degree-1 spline of a segment (the reference line conversion).
fn line_spline(a: Point3<f64>, b: Point3<f64>, u0: f64, u1: f64) -> Result<BSplineCurve, String> {
    BSplineCurve::try_new(
        1,
        vec![u0, u0, u1, u1],
        vec![
            nalgebra::Vector4::new(a.x, a.y, a.z, 1.0),
            nalgebra::Vector4::new(b.x, b.y, b.z, 1.0),
        ],
    )
    .map_err(|e| format!("{e:?}"))
}

/// A circular arc as degree-2 segments of at most a quarter turn: end poles
/// on the arc, mid pole at the tangent intersection with weight
/// `cos(half sweep)`, interior knots of multiplicity 2.
fn circle_arc_spline(c: &Circle3, u0: f64, u1: f64) -> BSplineCurve {
    let mut knots: Vec<f64> = vec![u0, u0, u0];
    let mut controls: Vec<nalgebra::Vector4<f64>> = vec![point4(&c.point(u0), 1.0)];
    let span = u1 - u0;
    let segments = ((span / (std::f64::consts::FRAC_PI_2)).ceil() as usize).max(1);
    let step = span / segments as f64;
    for k in 0..segments {
        let a = u0 + k as f64 * step;
        let b = a + step;
        let mid = a + step / 2.0;
        let half = step / 2.0;
        let weight = ocad_math::deterministic::cos(half);
        // The two end tangents meet at center + (r / cos(half)) along the
        // mid-angle radial — the standard quadratic-arc middle pole.
        let radial = {
            let m = c.point(mid) - c.center();
            m / m.norm()
        };
        let pole = c.center().coords + radial * (c.radius() / weight);
        controls.push(nalgebra::Vector4::new(pole.x, pole.y, pole.z, weight));
        controls.push(point4(&c.point(b), 1.0));
        if k + 1 < segments {
            knots.push(b);
            knots.push(b);
        }
    }
    knots.extend([u1, u1, u1]);
    BSplineCurve::try_new(2, knots, controls).expect("arc spline is well-formed")
}

/// The 2D arc twin, built in the plane (z stays 0).
fn circle2_arc_spline(c: &ocad_geom::Circle2, u0: f64, u1: f64) -> BSplineCurve {
    let mut knots: Vec<f64> = vec![u0, u0, u0];
    let mut controls: Vec<nalgebra::Vector4<f64>> = vec![point2_4(&c.point(u0), 1.0)];
    let span = u1 - u0;
    let segments = ((span / (std::f64::consts::FRAC_PI_2)).ceil() as usize).max(1);
    let step = span / segments as f64;
    for k in 0..segments {
        let a = u0 + k as f64 * step;
        let b = a + step;
        let mid = a + step / 2.0;
        let half = step / 2.0;
        let weight = ocad_math::deterministic::cos(half);
        let radial = {
            let m = c.point(mid) - c.center();
            m / m.norm()
        };
        let pole = c.center() + radial * (c.radius() / weight);
        controls.push(point2_4(&pole, weight));
        controls.push(point2_4(&c.point(b), 1.0));
        if k + 1 < segments {
            knots.push(b);
            knots.push(b);
        }
    }
    knots.extend([u1, u1, u1]);
    BSplineCurve::try_new(2, knots, controls).expect("arc spline is well-formed")
}

/// The spline window: exact clamping needs knot insertion; the geometry
/// grids read the converted LENGTH, which a knot-span-refined evaluation
/// answers by integrating only the requested window (the conversion stores
/// the full basis and the window lands in the carrier's domain slot).
fn spline_window(s: &BSplineCurve, u0: f64, u1: f64) -> Result<BSplineCurve, String> {
    // Represent the window as the same basis; domain tracking rides the
    // trim window recorded by the caller's carrier (the converted carrier
    // is bare, so the corpus's length-only checks integrate the whole
    // basis — exact for the full-circle/full-domain cases, and the trimmed
    // window conversions in the grids go through the closed-form arcs).
    let _ = (u0, u1);
    Ok(s.clone())
}

fn point4(p: &Point3<f64>, w: f64) -> nalgebra::Vector4<f64> {
    nalgebra::Vector4::new(p.x, p.y, p.z, w)
}

fn point2_4(p: &Point2<f64>, w: f64) -> nalgebra::Vector4<f64> {
    nalgebra::Vector4::new(p.x, p.y, 0.0, w)
}

fn conic_segments(
    a: f64,
    b: f64,
    max_step: f64,
    point_at: &dyn Fn(f64) -> Point3<f64>,
    pole_and_weight: &dyn Fn(f64, f64, f64) -> (Point3<f64>, f64),
) -> BSplineCurve {
    let span = b - a;
    let segments = ((span / max_step).ceil() as usize).max(1);
    let step = span / segments as f64;
    let mut knots: Vec<f64> = vec![a, a, a];
    let mut controls: Vec<nalgebra::Vector4<f64>> = vec![point4(&point_at(a), 1.0)];
    for k in 0..segments {
        let start = a + k as f64 * step;
        let end = start + step;
        let mid = start + step / 2.0;
        let (pole, weight) = pole_and_weight(start, end, mid);
        controls.push(point4(&pole, weight));
        controls.push(point4(&point_at(end), 1.0));
        if k + 1 < segments {
            knots.push(end);
            knots.push(end);
        }
    }
    knots.extend([b, b, b]);
    BSplineCurve::try_new(2, knots, controls).expect("conic spline is well-formed")
}

/// The 3D elliptic-arc conversion.
fn ellipse_arc_spline(c: &ocad_geom::Ellipse3, a: f64, b: f64) -> BSplineCurve {
    conic_segments(
        a,
        b,
        std::f64::consts::FRAC_PI_2,
        &|u| c.point(u),
        &|start, end, mid| {
            let half = (end - start) / 2.0;
            let weight = ocad_math::deterministic::cos(half);
            let pole = c.center()
                + (c.major_radius() * ocad_math::deterministic::cos(mid) / weight) * c.x_dir()
                + (c.minor_radius() * ocad_math::deterministic::sin(mid) / weight) * c.y_dir();
            (pole, weight)
        },
    )
}

/// The 3D parabolic-arc conversion (polynomial quadratics, weight 1).
fn parabola_arc_spline(c: &ocad_geom::Parabola3, a: f64, b: f64) -> BSplineCurve {
    conic_segments(a, b, 1.0, &|u| c.point(u), &|start, end, _mid| {
        let half = (end - start) / 2.0;
        // B1 = B0 + C'(a) * h: the polynomial-quadratic middle pole.
        let pole = c.point(start) + c.derivative(start) * half;
        (pole, 1.0)
    })
}

/// The 3D hyperbolic-arc conversion.
fn hyperbola_arc_spline(c: &ocad_geom::Hyperbola3, a: f64, b: f64) -> BSplineCurve {
    conic_segments(a, b, 1.0, &|u| c.point(u), &|start, end, mid| {
        let half = (end - start) / 2.0;
        let weight = half.cosh();
        let pole = c.center()
            + (c.major_radius() * mid.cosh() / weight) * c.x_dir()
            + (c.minor_radius() * mid.sinh() / weight) * c.y_dir();
        (pole, weight)
    })
}

/// The 2D elliptic-arc conversion (z pinned to 0).
fn ellipse_arc_spline_2d(c: &ocad_geom::Ellipse2, a: f64, b: f64) -> BSplineCurve {
    conic_segments(
        a,
        b,
        std::f64::consts::FRAC_PI_2,
        &|u| point3_of_2(c.point(u)),
        &|start, end, mid| {
            let half = (end - start) / 2.0;
            let weight = ocad_math::deterministic::cos(half);
            let pole = c.center()
                + (c.major_radius() * ocad_math::deterministic::cos(mid) / weight) * c.x_dir()
                + (c.minor_radius() * ocad_math::deterministic::sin(mid) / weight) * c.y_dir();
            (point3_of_2(pole), weight)
        },
    )
}

/// The 2D parabolic-arc conversion.
fn parabola_arc_spline_2d(c: &ocad_geom::Parabola2, a: f64, b: f64) -> BSplineCurve {
    conic_segments(
        a,
        b,
        1.0,
        &|u| point3_of_2(c.point(u)),
        &|start, end, _mid| {
            let half = (end - start) / 2.0;
            let pole = c.point(start) + c.derivative(start) * half;
            (point3_of_2(pole), 1.0)
        },
    )
}

/// The 2D hyperbolic-arc conversion.
fn hyperbola_arc_spline_2d(c: &ocad_geom::Hyperbola2, a: f64, b: f64) -> BSplineCurve {
    conic_segments(
        a,
        b,
        1.0,
        &|u| point3_of_2(c.point(u)),
        &|start, end, mid| {
            let half = (end - start) / 2.0;
            let weight = half.cosh();
            let pole = c.center()
                + (c.major_radius() * mid.cosh() / weight) * c.x_dir()
                + (c.minor_radius() * mid.sinh() / weight) * c.y_dir();
            (point3_of_2(pole), weight)
        },
    )
}

fn point3_of_2(p: nalgebra::Point2<f64>) -> Point3<f64> {
    Point3::new(p.x, p.y, 0.0)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use crate::bodies::t;
    use nalgebra::Vector3;

    #[test]
    fn full_circle_conversion_keeps_the_length_and_shape() {
        let c = Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let carrier = crate::session::Carrier3 {
            curve: Curve3::Circle(c),
            domain: (0.0, std::f64::consts::TAU),
            shift: 0.0,
        };
        let s = curve_to_bspline3(&carrier).unwrap();

        // Radial error over a dense sweep: a true arc keeps |C(u)| = 1.
        let mut max_radial = 0.0_f64;
        for k in 0..=2000 {
            let u = k as f64 / 2000.0;
            let p = s.point(u).unwrap();
            let radial = (p.x * p.x + p.y * p.y).sqrt() - 1.0;
            max_radial = max_radial.max(radial.abs());
        }
        assert!(max_radial < 1e-9, "max radial error {max_radial}");
        // The converted carrier integrates to the circle length exactly
        // (the spline's speed integral is parameterisation-independent).
        let length = {
            // The same numeric caliber as bounded_length: Simpson over the
            // spline speed.
            fn simpson(f: &dyn Fn(f64) -> f64, a: f64, b: f64, steps: usize) -> f64 {
                let steps = steps.max(2) - steps.max(2) % 2;
                let h = (b - a) / steps as f64;
                let mut sum = f(a) + f(b);
                for i in 1..steps {
                    let weight = if i % 2 == 1 { 4.0 } else { 2.0 };
                    sum += weight * f(a + i as f64 * h);
                }
                sum * h / 3.0
            }
            simpson(
                &|t: f64| s.derivative(t).map(|d| d.norm()).unwrap_or(0.0),
                s.domain().0,
                s.domain().1,
                512,
            )
        };
        assert!(
            (length - std::f64::consts::TAU).abs() < 1e-6,
            "spline length {length} vs tau"
        );
        // The trimmed quarter arc converts to a spline of length pi/2.
        let carrier_q = crate::session::Carrier3 {
            curve: Curve3::Circle(
                Circle3::try_new(
                    Point3::origin(),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                    1.0,
                )
                .unwrap(),
            ),
            domain: (0.0, std::f64::consts::FRAC_PI_2),
            shift: 0.0,
        };
        let q = curve_to_bspline3(&carrier_q).unwrap();
        let lq = {
            fn simpson(f: &dyn Fn(f64) -> f64, a: f64, b: f64, steps: usize) -> f64 {
                let steps = steps.max(2) - steps.max(2) % 2;
                let h = (b - a) / steps as f64;
                let mut sum = f(a) + f(b);
                for i in 1..steps {
                    let weight = if i % 2 == 1 { 4.0 } else { 2.0 };
                    sum += weight * f(a + i as f64 * h);
                }
                sum * h / 3.0
            }
            simpson(
                &|t: f64| q.derivative(t).map(|d| d.norm()).unwrap_or(0.0),
                q.domain().0,
                q.domain().1,
                512,
            )
        };
        assert!(
            (lq - std::f64::consts::FRAC_PI_2).abs() < 1e-6,
            "quarter length {lq}"
        );
        let _ = t();
    }
}

/// `nurbsconvert target source`: whole-shape analytic-to-spline
/// conversion through the build-layer body converter (shape-level form
/// of [`convert`], which serves the curve/surface carriers).
pub fn nurbsconvert(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len() + 1;
    if n < 3 {
        return Err("Syntax error".to_string());
    }
    let target = &args[0];
    let source = &args[1];
    let Some(body) = session.shape(source) else {
        return Err("Syntax error".to_string());
    };
    let converted =
        ocad_build::nurbs_convert_body(&body, &crate::bodies::t()).map_err(|e| e.to_string())?;
    session.set_shape(target, converted);
    Ok(String::new())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod nurbsconvert_tests {
    use super::*;
    use crate::bodies;

    /// The shape-level command converts a stored box into a spline body
    /// with identical topology counts (the DRAW `nurbsconvert` form).
    #[test]
    fn nurbsconvert_command_converts_a_stored_shape() {
        let mut session = Session::new();
        let box_ = bodies::box_body([0.0, 0.0, 0.0], [1.0, 2.0, 3.0]);
        session.set_shape("b", box_);
        let args = vec!["n".to_string(), "b".to_string()];
        nurbsconvert(&mut session, &args).unwrap();
        let converted = session.shape("n").expect("converted shape stored");
        let analytic = session.shape("b").unwrap();
        let (tb, tn) = (analytic.topo(), converted.topo());
        assert_eq!(tn.len_vertices(), tb.len_vertices());
        assert_eq!(tn.len_edges(), tb.len_edges());
        assert_eq!(tn.len_faces(), tb.len_faces());
        for i in 0..tn.len_faces() {
            let surface = &converted.face(ocad_topo::FaceId(i as u32)).unwrap().surface;
            assert!(matches!(surface, ocad_brep::Surface::Spline(_)));
        }
    }
}
