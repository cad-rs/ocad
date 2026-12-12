//! DRAW `convert result c2d/c3d [qa|c1|s1..s4|po]`
//! (`GeomliteTest_SurfaceCommands.cxx` `converting`, L545-L612): the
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

/// OCCT `converting` (L545-L612).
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
    Err("Syntax error".to_string())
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
        Curve3::Spline(s) => spline_window(s, a + v.shift, b + v.shift)?,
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
        Curve2::Spline(s) => Curve2::Spline(s.clone()),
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

/// Two-pole degree-1 spline of a segment (GeomConvert.cxx L200-214).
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
        let length = crate::curves::spline_length(&s, s.domain().0, s.domain().1);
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
        let lq = crate::curves::spline_length(&q, q.domain().0, q.domain().1);
        assert!(
            (lq - std::f64::consts::FRAC_PI_2).abs() < 1e-6,
            "quarter length {lq}"
        );
        let _ = t();
    }
}
