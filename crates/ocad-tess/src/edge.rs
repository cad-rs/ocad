//! Edge discretisation: the parameter samples of an edge curve at the
//! linear and angular deflection limits.
//!
//! Lines take their two endpoints; circles use the closed-form chord step;
//! all other carriers subdivide adaptively at their knot breaks, testing
//! the midpoint and quarter-point sag against the chord and the tangent turn
//! at the interval ends.

use nalgebra::Point3;
use ocad_brep::Curve3;

use crate::cancel::CancelToken;
use crate::predicates::{angle_between, chord_step_angle, point_segment_distance};
use crate::{TessError, TessellationParams};

const MAX_DEPTH: usize = 28;
/// A curve of more knots than this was fitted closely, and they say nothing
/// of how it bends.
const MANY_KNOTS: usize = 64;

/// Sample parameters of one edge curve over its range, ascending.
pub(crate) fn sample_parameters(
    curve: &Curve3,
    range: (f64, f64),
    params: &TessellationParams,
    cancel: &CancelToken,
) -> Result<Vec<f64>, TessError> {
    cancel.check()?;
    let (t0, t1) = if range.0 <= range.1 {
        range
    } else {
        (range.1, range.0)
    };
    if !t0.is_finite() || !t1.is_finite() {
        return Err(TessError::UnsupportedCurve);
    }
    let span = t1 - t0;
    if span <= 1e-15 * (1.0 + t0.abs() + t1.abs()) {
        return Ok(vec![t0, t1]);
    }
    match curve {
        Curve3::Line(_) => Ok(vec![t0, t1]),
        Curve3::Circle(circle) => {
            let chord_step = chord_step_angle(circle.radius(), params.linear_deflection);
            let step = chord_step.min(params.angular_deflection).max(1e-6);
            let mut n = (span / step).ceil().max(1.0) as usize;
            if (span - std::f64::consts::TAU).abs() <= 1e-9 {
                n = n.max(4);
            }
            let mut out = Vec::with_capacity(n + 1);
            for i in 0..=n {
                if i.is_multiple_of(1024) {
                    cancel.check()?;
                }
                let t = if i == n {
                    t1
                } else {
                    t0 + span * i as f64 / n as f64
                };
                out.push(t);
            }
            Ok(out)
        }
        _ => adaptive_parameters(curve, t0, t1, params, cancel),
    }
}

fn breakpoints(curve: &Curve3, t0: f64, t1: f64) -> Vec<f64> {
    let mut cuts = vec![t0];
    if let Curve3::Spline(spline) = curve {
        let margin = 1e-9 * (t1 - t0);
        for &knot in spline.knots() {
            if knot > t0 + margin
                && knot < t1 - margin
                && cuts.last().is_none_or(|&last| knot - last > margin)
            {
                cuts.push(knot);
            }
        }
    }
    cuts.push(t1);
    cuts
}

fn adaptive_parameters(
    curve: &Curve3,
    t0: f64,
    t1: f64,
    params: &TessellationParams,
    cancel: &CancelToken,
) -> Result<Vec<f64>, TessError> {
    let cuts = breakpoints(curve, t0, t1);
    let mut out = vec![t0];
    for window in cuts.windows(2) {
        cancel.check()?;
        let a = window[0];
        let b = window[1];
        if b <= a {
            continue;
        }
        let pa = curve.point(a).map_err(|_| TessError::Evaluation)?;
        let pb = curve.point(b).map_err(|_| TessError::Evaluation)?;
        let da = curve.derivative(a).map_err(|_| TessError::Evaluation)?;
        let db = curve.derivative(b).map_err(|_| TessError::Evaluation)?;
        subdivide(curve, a, b, pa, pb, da, db, params, cancel, 0, &mut out)?;
        if out.last().is_none_or(|&last| last != b) {
            out.push(b);
        }
    }
    if cuts.len() > MANY_KNOTS {
        return thinned(curve, &out, params);
    }
    Ok(out)
}

/// The samples a curve needs of those it has: each chord goes on as long as
/// the samples under it stay near and the curve has not turned too far.
fn thinned(
    curve: &Curve3,
    samples: &[f64],
    params: &TessellationParams,
) -> Result<Vec<f64>, TessError> {
    let places = samples
        .iter()
        .map(|&t| {
            let point = curve.point(t).map_err(|_| TessError::Evaluation)?;
            let along = curve.derivative(t).map_err(|_| TessError::Evaluation)?;
            Ok((point, along))
        })
        .collect::<Result<Vec<_>, TessError>>()?;
    let middles = samples
        .windows(2)
        .map(|pair| curve.point(0.5 * (pair[0] + pair[1])))
        .collect::<Result<Vec<_>, _>>()
        .map_err(|_| TessError::Evaluation)?;
    let reaches = |from: usize, to: usize| {
        let near =
            |p| point_segment_distance(p, places[from].0, places[to].0) <= params.linear_deflection;
        let along = places[from].1;
        places[from + 1..=to]
            .iter()
            .all(|&(_, turned)| angle_between(along, turned) <= params.angular_deflection)
            && places[from + 1..to].iter().all(|&(p, _)| near(p))
            && middles[from..to].iter().all(|&p| near(p))
    };
    let last = samples.len() - 1;
    let mut kept = vec![samples[0]];
    let mut from = 0;
    while from < last {
        let mut to = from + 1;
        while to < last && reaches(from, to + 1) {
            to += 1;
        }
        kept.push(samples[to]);
        from = to;
    }
    Ok(kept)
}

#[allow(clippy::too_many_arguments)]
fn subdivide(
    curve: &Curve3,
    a: f64,
    b: f64,
    pa: Point3<f64>,
    pb: Point3<f64>,
    da: nalgebra::Vector3<f64>,
    db: nalgebra::Vector3<f64>,
    params: &TessellationParams,
    cancel: &CancelToken,
    depth: usize,
    out: &mut Vec<f64>,
) -> Result<(), TessError> {
    cancel.check()?;
    let mut deviation = 0.0f64;
    for &s in &[0.25, 0.5, 0.75] {
        let t = a + (b - a) * s;
        let p = curve.point(t).map_err(|_| TessError::Evaluation)?;
        deviation = deviation.max(point_segment_distance(p, pa, pb));
    }
    let chord = (pb - pa).norm();
    let turn = angle_between(da, db);
    let flat = deviation <= params.linear_deflection;
    let angular_ok = turn <= params.angular_deflection;
    let tiny = chord <= params.linear_deflection * 1e-6;
    let span = b - a;
    if (flat && (angular_ok || tiny))
        || depth >= MAX_DEPTH
        || span <= 1e-14 * (1.0 + a.abs() + b.abs())
    {
        if out.last().is_none_or(|&last| b > last) {
            out.push(b);
        }
        return Ok(());
    }
    let m = a + (b - a) * 0.5;
    let pm = curve.point(m).map_err(|_| TessError::Evaluation)?;
    let dm = curve.derivative(m).map_err(|_| TessError::Evaluation)?;
    subdivide(curve, a, m, pa, pm, da, dm, params, cancel, depth + 1, out)?;
    subdivide(curve, m, b, pm, pb, dm, db, params, cancel, depth + 1, out)?;
    Ok(())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::Vector3;
    use ocad_brep::Curve3;
    use ocad_geom::{Circle3, Line3};

    fn params(line: f64, angle: f64) -> TessellationParams {
        TessellationParams::new(line, angle)
    }

    #[test]
    fn line_takes_two_endpoints() {
        let curve = Curve3::Line(Line3::try_new(Point3::origin(), Vector3::x()).unwrap());
        let ts = sample_parameters(&curve, (0.0, 5.0), &params(0.1, 0.5), &CancelToken::never())
            .unwrap();
        assert_eq!(ts, vec![0.0, 5.0]);
    }

    #[test]
    fn circle_chord_step_bounds_the_sagitta() {
        let circle = Circle3::try_new(Point3::origin(), Vector3::x(), Vector3::y(), 10.0).unwrap();
        let curve = Curve3::Circle(circle);
        let linear = 0.05;
        let ts = sample_parameters(
            &curve,
            (0.0, std::f64::consts::TAU),
            &params(linear, 1.0),
            &CancelToken::never(),
        )
        .unwrap();
        assert!(ts.len() >= 4);
        for w in ts.windows(2) {
            let mid = 0.5 * (w[0] + w[1]);
            let pa = curve.point(w[0]).unwrap();
            let pb = curve.point(w[1]).unwrap();
            let pm = curve.point(mid).unwrap();
            let deviation = point_segment_distance(pm, pa, pb);
            assert!(deviation <= linear + 1e-9, "deviation {deviation}");
        }
    }

    #[test]
    fn spline_is_subdivided_to_deflection() {
        let curve = Curve3::Spline(
            ocad_geom::BSplineCurve::try_new(
                3,
                vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
                vec![
                    nalgebra::Vector4::new(0.0, 0.0, 0.0, 1.0),
                    nalgebra::Vector4::new(1.0, 3.0, 0.0, 1.0),
                    nalgebra::Vector4::new(2.0, -3.0, 0.0, 1.0),
                    nalgebra::Vector4::new(3.0, 0.0, 0.0, 1.0),
                ],
            )
            .unwrap(),
        );
        let ts = sample_parameters(
            &curve,
            (0.0, 1.0),
            &params(0.02, 0.2),
            &CancelToken::never(),
        )
        .unwrap();
        assert!(ts.len() > 2);
        for w in ts.windows(2) {
            let pa = curve.point(w[0]).unwrap();
            let pb = curve.point(w[1]).unwrap();
            for s in [0.25, 0.5, 0.75] {
                let t = w[0] + (w[1] - w[0]) * s;
                let p = curve.point(t).unwrap();
                assert!(point_segment_distance(p, pa, pb) <= 0.02 + 1e-9);
            }
        }
    }
}
