//! The law commands and the 2D point projection (the final geometry-grid
//! slice):
//!
//!   * `law` — GeometryTest_CurveCommands.cxx `polelaw` L106-L158:
//!     `law name degree nbknots (knot mult)... value...` builds the 2D
//!     B-spline whose poles ride the Schoenberg abscissae with the
//!     arguments' values as y (the Law grid 1D spline, Law_BSpline's own
//!     construction).
//!   * `movelaw` — the same file L829-L882: Law_BSpline::MovePointAndTangent
//!     on the y poles (the OCCT handler lifts the y coordinate out, moves
//!     the 1D law, and writes it back; the 2D carrier with x pinned to the
//!     Schoenberg abscissae moves identically under a purely-y delta).
//!   * `2dproj` — GeomliteTest_API2dCommands.cxx `proj` L57-L100: the
//!     perpendicular projections of a 2D point onto a 2D curve; each
//!     extremum stores a point drawable when it coincides with the queried
//!     point (distance under PConfusion) or a trimmed line toward it.

use nalgebra::Point2;

use crate::session::{Session, Var};
use ocad_geom::{Curve2, Line2};

/// `law name degree nbknots (knot mult)... value...` (polelaw, L106).
pub fn law(session: &mut Session, args: &[String]) -> Result<String, String> {
    // OCCT n counts the command word; the parse needs at least name,
    // degree, nbknots (a[1..3]).
    if args.len() < 3 {
        return Err("law: need name, degree and knot count".to_string());
    }
    let degree = int_arg(session, &args[1])?;
    let nbknots = int_arg(session, &args[2])?;
    let mut at = 3usize;
    let mut knots = Vec::with_capacity(nbknots.max(0) as usize);
    let mut mults = Vec::with_capacity(nbknots.max(0) as usize);
    let mut sigma = 0usize;
    for _ in 0..nbknots.max(0) {
        let knot = crate::session::real(session, args.get(at).ok_or("law: missing knot")?)?;
        let mult = int_arg(
            session,
            args.get(at + 1).ok_or("law: missing multiplicity")?,
        )?;
        knots.push(knot);
        mults.push(mult);
        sigma += mult.max(0) as usize;
        at += 2;
    }
    // np = Sigma - degree - 1 (L36); the tail values fill the y slots.
    let nb_poles = sigma
        .checked_sub((degree + 1).max(0) as usize)
        .ok_or("law: knot sigma too small")?;
    let mut flat = Vec::with_capacity(sigma);
    for (&k, &m) in knots.iter().zip(&mults) {
        flat.extend(std::iter::repeat_n(k, m.max(0) as usize));
    }
    // BSplCLib::BuildSchoenbergPoints (BSplCLib.cxx L3340-L3358): pole ii
    // (1-based) averages FlatKnots(ii+1)..FlatKnots(ii+degree), which is
    // the 0-based window flat[i+1..i+1+degree] for i = ii - 1.
    if degree < 1 {
        return Err("law: zero degree".to_string());
    }
    let schoenberg: Vec<f64> = (0..nb_poles)
        .map(|i| {
            let sum: f64 = flat[i + 1..i + 1 + degree as usize].iter().sum();
            sum / degree as f64
        })
        .collect();
    let mut controls = Vec::with_capacity(nb_poles);
    for &x in &schoenberg {
        let y = crate::session::real(session, args.get(at).ok_or("law: missing pole value")?)?;
        controls.push(nalgebra::Vector4::new(x, y, 0.0, 1.0));
        at += 1;
    }
    let degree_u = degree.max(0) as usize;
    let spline = ocad_geom::BSplineCurve::try_new(degree_u, flat, controls)
        .map_err(|e| format!("law: {e}"))?;
    session.set_curve2d(&args[0], Curve2::Spline(spline));
    Ok(String::new())
}

/// `movelaw name u x tx [constraint]` (L829-L882): move the law value at
/// `u` to `x` with tangent `tx` (a purely-y MovePointAndTangent on the 2D
/// carrier; the x poles stay at the Schoenberg abscissae).
pub fn movelaw(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 4 {
        return Err("movelaw: need name, u, x and tx".to_string());
    }
    let u = crate::session::real(session, &args[1])?;
    let x = crate::session::real(session, &args[2])?;
    let tx = crate::session::real(session, &args[3])?;
    let key = session.resolve_name(&args[0]);
    let Some(Var::Curve2(Curve2::Spline(spline))) = session.vars.get(&key) else {
        // L841: a non-BSpline 2d carrier answers 0 with no output.
        return Ok(String::new());
    };
    let mut spline = spline.clone();
    // L848-852: the constraint clamps onto [max(-1, arg), degree - 1].
    let condition = if args.len() == 5 {
        let raw = int_arg(session, &args[4])?;
        (raw.max(-1)).min(spline.degree() as i32 - 1)
    } else {
        0
    };
    let here = spline.point(u).map_err(|e| format!("movelaw: {e}"))?;
    let speed = spline.derivative(u).map_err(|e| format!("movelaw: {e}"))?;
    let status = spline.move_point_and_tangent(
        u,
        nalgebra::Vector3::new(0.0, x - here.y, 0.0),
        nalgebra::Vector3::new(0.0, tx - speed.y, 0.0),
        1.0e-5,
        condition,
        condition,
    );
    session
        .vars
        .insert(key, Var::Curve2(Curve2::Spline(spline)));
    if status != 0 {
        session
            .out
            .push_str("Not enough degree of freedom increase degree please\n");
    }
    Ok(String::new())
}

fn int_arg(session: &mut Session, text: &str) -> Result<i32, String> {
    let v = crate::session::real(session, text)?;
    if !v.is_finite() {
        return Err(format!("expected an integer, got {v:?}"));
    }
    Ok(v as i32)
}

/// `2dproj curve x y` (`proj`, GeomliteTest_API2dCommands.cxx L57-L100):
/// the perpendicular projections of the point onto the curve, stored as
/// `ext_1`, `ext_2`, ... — a point drawable when the queried point
/// coincides (distance under PConfusion), otherwise a trimmed line from
/// the point toward the extremum.
pub fn proj2d(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 3 {
        return Err("Syntax error: wrong number of arguments".to_string());
    }
    let Some(curve) = session.carrier2(&args[0]) else {
        return Err(format!("Syntax error: '{}' is NULL", args[0]));
    };
    let p = Point2::new(
        crate::session::real(session, &args[1])?,
        crate::session::real(session, &args[2])?,
    );
    // The perpendicular minima of the distance |C(t) - P| over the
    // carrier's window: dense local minima refined by Newton steps (the
    // Extrema_PCLoc caliber at corpus scale; the corpus case resolves to
    // the exact on-line projection).
    //
    // A straight carrier resolves analytically (the foot of the
    // perpendicular on the arc-length parametrization); a finite window
    // samples as-is, an unbounded one clips to a neighborhood of the
    // queried point (only the line is unbounded in the carried kinds that
    // can answer a projection).
    if let Curve2::Line(l) = &curve.curve {
        let d = nalgebra::Vector2::new(p.x - l.origin().x, p.y - l.origin().y);
        let t_star = d.dot(&l.derivative());
        let foot = l.point(t_star);
        let mut out = String::new();
        let dist = ((foot.x - p.x) * (foot.x - p.x) + (foot.y - p.y) * (foot.y - p.y)).sqrt();
        store_extremum(session, &p, &foot, dist, 1);
        out.push_str("ext_1 ");
        return Ok(out);
    }
    let (t0, t1) = {
        let raw = curve.domain;
        if raw.0.is_finite() && raw.1.is_finite() {
            raw
        } else {
            let radius = 10.0 * (1.0 + p.x.abs() + p.y.abs());
            (-radius, radius)
        }
    };
    let samples = 1024usize;
    let h = (t1 - t0) / samples as f64;
    let dist = |t: f64| -> f64 {
        let q = curve.point(t);
        ((q.x - p.x) * (q.x - p.x) + (q.y - p.y) * (q.y - p.y)).sqrt()
    };
    let mut minima: Vec<f64> = Vec::new();
    let mut previous = dist(t0);
    let mut before = previous;
    for k in 1..=samples {
        let t = t0 + h * k as f64;
        let d = dist(t);
        if d >= previous && previous <= before && k >= 2 {
            minima.push(t0 + h * (k - 1) as f64);
        }
        before = previous;
        previous = d;
    }
    // Interior bracket minima plus the two window ends.
    let mut candidates = minima;
    if dist(t0) <= dist(t0 + h) {
        candidates.push(t0);
    }
    if dist(t1) <= dist(t1 - h) {
        candidates.push(t1);
    }
    // Newton polish (distance-square stationary: C' . (C - P) = 0).
    let mut extrema: Vec<(f64, Point2<f64>)> = Vec::new();
    for t in candidates {
        let mut t = t;
        for _ in 0..24 {
            let c = curve.point(t);
            let d = curve.derivative(t);
            let dd = curve.second_derivative(t);
            let f = d.x * (c.x - p.x) + d.y * (c.y - p.y);
            let df = dd.dot(&(nalgebra::Vector2::new(c.x, c.y) - nalgebra::Vector2::new(p.x, p.y)))
                + d.dot(&d);
            if df.abs() < 1e-30 {
                break;
            }
            let step = f / df;
            t -= step;
            if t < t0 || t > t1 || step.abs() < 1e-14 {
                break;
            }
        }
        let t = t.clamp(t0, t1);
        let q = curve.point(t);
        if extrema
            .iter()
            .all(|(_, e)| (e.x - q.x).abs() > 1e-9 || (e.y - q.y).abs() > 1e-9)
        {
            extrema.push((t, q));
        }
    }
    extrema.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
    // L65-88: name, store, and echo each extremum.
    let mut out = String::new();
    for (i, (_, q)) in extrema.iter().enumerate() {
        let dist = ((q.x - p.x) * (q.x - p.x) + (q.y - p.y) * (q.y - p.y)).sqrt();
        store_extremum(session, &p, q, dist, i + 1);
        out.push_str(&format!("ext_{} ", i + 1));
    }
    Ok(out)
}

/// Stores one extremum under `ext_<index>`: the point drawable when it
/// coincides with the queried point (distance under PConfusion =
/// Confusion * 0.01, Precision.hxx L334), otherwise the trimmed line
/// from the point toward it.
fn store_extremum(
    session: &mut Session,
    p: &Point2<f64>,
    q: &Point2<f64>,
    dist: f64,
    index: usize,
) {
    let name = format!("ext_{index}");
    let pconfusion = 1.0e-9;
    if dist > pconfusion {
        let dir = nalgebra::Vector2::new(q.x - p.x, q.y - p.y);
        if let Ok(line) = Line2::try_new(*p, dir) {
            session.set_curve2d(
                &name,
                Curve2::Trimmed(Box::new(ocad_geom::TrimmedCurve2 {
                    basis: Curve2::Line(line),
                    u1: 0.0,
                    u2: dist,
                    sense: true,
                })),
            );
        }
    } else {
        session.set_point2d(&name, *q);
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::session::Var;

    /// law/A1's construction and first movelaw step, DRAWEXE-8.0.2
    /// anchored: the Schoenberg poles (0, 0.2, 0.6, 1.2, 1.8, 2.4, 2.8, 3)
    /// carry the argument values; one movelaw(1.5, 1.0, 1.0, cond 0)
    /// displaces poles 2..7 exactly as the DRAWEXE dump answers.
    #[test]
    fn law_construction_and_first_move_match_the_drawexe_dump() {
        let mut s = Session::new();
        law(
            &mut s,
            &[
                "law1".into(),
                "5".into(),
                "4".into(),
                "0.0e0".into(),
                "6".into(),
                "1.0e0".into(),
                "1".into(),
                "2.0e0".into(),
                "1".into(),
                "3.0e0".into(),
                "6".into(),
                "0".into(),
                "0".into(),
                "0.1".into(),
                "0.2".into(),
                "0.7".into(),
                "0.3".into(),
                "1".into(),
                "1".into(),
            ],
        )
        .unwrap();
        let key = s.resolve_name("law1");
        let Some(Var::Curve2(Curve2::Spline(spline))) = s.vars.get(&key) else {
            panic!("law1 must hold a 2d spline");
        };
        let want_x = [0.0, 0.2, 0.6, 1.2, 1.8, 2.4, 2.8, 3.0];
        let want_y = [0.0, 0.0, 0.1, 0.2, 0.7, 0.3, 1.0, 1.0];
        for (i, pole) in spline.controls().iter().enumerate() {
            assert!((pole.x - want_x[i]).abs() < 1e-12, "pole {i} x {pole:?}");
            assert!((pole.y - want_y[i]).abs() < 1e-12, "pole {i} y {pole:?}");
        }
        // y(1.5) = 0.3828125, the DRAWEXE echoed movelaw argument.
        let here = spline.point(1.5).unwrap();
        assert!((here.y - 0.3828125).abs() < 1e-12, "y(1.5) {}", here.y);
        // One move: value 1.0, tangent 1.0, condition 0. The DRAWEXE dump
        // of the moved poles (all eight x abscissae unchanged).
        let mut moved = spline.clone();
        let speed = moved.derivative(1.5).unwrap();
        let status = moved.move_point_and_tangent(
            1.5,
            nalgebra::Vector3::new(0.0, 1.0 - here.y, 0.0),
            nalgebra::Vector3::new(0.0, 1.0 - speed.y, 0.0),
            1.0e-5,
            0,
            0,
        );
        assert_eq!(status, 0, "the move must succeed");
        let want_moved = [
            0.0,
            -0.00039338016115284,
            0.0893787356488733,
            0.115029885190987,
            2.40856668949978,
            0.513570836187473,
            1.00791003096991,
            1.0,
        ];
        for (i, pole) in moved.controls().iter().enumerate() {
            assert!(
                (pole.y - want_moved[i]).abs() < 1e-9,
                "moved pole {i} y: {} vs {}",
                pole.y,
                want_moved[i]
            );
        }
    }
}
