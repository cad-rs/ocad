//! Stage 4: the strips' ends.
//!
//! An open strip runs on past the face across its end; where the two meet is
//! the new edge there, from one rail to the other. Where the edge's own faces
//! come to touch, the strip closes on that point by itself.

use super::classify::{End, Rim, Wall};
use super::sections::Strip;
use super::*;
use nalgebra::Vector4;
use ocad_geom::BSplineCurve;

/// The edge an end face cuts across a strip.
pub(super) struct Cut {
    /// From the first side's rail to the second's, over `[0, 1]`; nothing
    /// where the strip closes on a point.
    pub curve: Option<Curve3>,
    /// Where along the strip it leaves each rail.
    pub rails: [f64; 2],
}

/// Points an end edge may take.
const LIMIT: usize = 1025;
const DEGREE: usize = 5;

/// Both cuts of an open rim's strip, none for a closed one. `None` where an
/// end face does not cut the strip across.
pub(super) fn cuts(
    rim: &Rim,
    strip: &Strip,
    t: &Tolerances,
) -> Result<Option<Vec<Cut>>, BlendError> {
    let Some(ends) = &rim.ends else {
        return Ok(Some(Vec::new()));
    };
    let mut cuts = Vec::with_capacity(2);
    for (k, end) in ends.iter().enumerate() {
        let Some(cut) = cut(strip, end, k == 1, t)? else {
            return Ok(None);
        };
        cuts.push(cut);
    }
    let runs = (0..2).all(|side| cuts[0].rails[side] < cuts[1].rails[side]);
    Ok(runs.then_some(cuts))
}

fn cut(strip: &Strip, end: &End, last: bool, t: &Tolerances) -> Result<Option<Cut>, BlendError> {
    let Some(wall) = &end.wall else {
        let rails = [if last { 1.0 } else { 0.0 }; 2];
        return Ok(Some(Cut { curve: None, rails }));
    };
    let spread = spread(strip, if last { 1.0 } else { 0.0 });
    let cut = through(|s| crossing(strip, wall, last, spread(s)), t)?;
    Ok(cut.map(|(curve, rails)| Cut {
        curve: Some(curve),
        rails,
    }))
}

/// A curve over `[0, 1]` through the points `find` gives there, each with a
/// value, and the values at its two ends. `None` where `find` has no point.
pub(super) fn through(
    find: impl Fn(f64) -> Option<(f64, Point3<f64>)>,
    t: &Tolerances,
) -> Result<Option<(Curve3, [f64; 2])>, BlendError> {
    let mut count = 16;
    let mut found: Vec<(f64, Point3<f64>)> = Vec::new();
    for k in 0..=count {
        let Some(point) = find(k as f64 / count as f64) else {
            return Ok(None);
        };
        found.push(point);
    }
    let failed = || BlendError::Degenerate("an edge across the blend cannot be fitted".to_string());
    loop {
        let row: Vec<Vector4<f64>> = found
            .iter()
            .map(|(_, p)| Vector4::new(p.x, p.y, p.z, 1.0))
            .collect();
        let params: Vec<f64> = (0..=count).map(|k| k as f64 / count as f64).collect();
        let fitted = ocad_geom::interpolate::interpolate_curve_of_degree(&row, &params, DEGREE)
            .map_err(|_| failed())?;
        let curve = BSplineCurve::try_new(
            fitted.degree(),
            fitted.knots().to_vec(),
            fitted.controls().to_vec(),
        )
        .map(Curve3::Spline)
        .map_err(|_| failed())?;
        let mut finer = Vec::with_capacity(2 * count + 1);
        let mut miss = 0.0_f64;
        for (k, &point) in found.iter().enumerate().take(count) {
            let s = (k as f64 + 0.5) / count as f64;
            let Some(middle) = find(s) else {
                return Ok(None);
            };
            miss = miss.max((curve.point(s).map_err(|_| failed())? - middle.1).norm());
            finer.push(point);
            finer.push(middle);
        }
        finer.push(found[count]);
        if miss <= 1.0e-10 || 2 * count + 1 > LIMIT {
            return if miss <= t.linear {
                Ok(Some((curve, [found[0].0, found[count].0])))
            } else {
                Err(failed())
            };
        }
        (found, count) = (finer, 2 * count);
    }
}

/// Even steps of the section's angle as places across the strip: a section of
/// two arcs has a kink in its own parameter, not in its angle.
pub(super) fn spread(strip: &Strip, x: f64) -> impl Fn(f64) -> f64 + use<> {
    let at = |v: f64| strip.surface.point(x, v).ok();
    // The half arc's turn, from its chord and its rise.
    let half = (!strip.flat && strip.arcs == 2)
        .then(|| {
            let (a, m, b) = (at(0.0)?, at(0.25)?, at(0.5)?);
            let chord = 0.5 * (b - a).norm();
            Some(4.0 * ((m - nalgebra::center(&a, &b)).norm() / chord).atan())
        })
        .flatten();
    move |s: f64| {
        let Some(turn) = half else {
            return s;
        };
        let (k, f) = if s < 0.5 {
            (0.0, 2.0 * s)
        } else {
            (1.0, 2.0 * s - 1.0)
        };
        let (a, b) = ((0.5 * turn * f).sin(), (0.5 * turn * (1.0 - f)).sin());
        0.5 * (k + a / (a + b))
    }
}

/// Where the strip's line at `v` goes through the end face, the first time
/// coming in from outside it.
fn crossing(strip: &Strip, end: &Wall, last: bool, v: f64) -> Option<(f64, Point3<f64>)> {
    let at = |x: f64| {
        let p = strip.surface.point(x, v).ok()?;
        Some((end.beyond(p)?, p))
    };
    let count = strip.stations.len();
    let place = |k: usize| {
        if last {
            strip.stations[count - 1 - k].x
        } else {
            strip.stations[k].x
        }
    };
    let mut out = place(0);
    if at(out)?.0 <= 0.0 {
        return None;
    }
    let mut inside = None;
    for k in 1..count {
        let x = place(k);
        if at(x)?.0 <= 0.0 {
            inside = Some(x);
            break;
        }
        out = x;
    }
    let x = zero(|x| Some(at(x)?.0), out, inside?)?;
    Some((x, at(x)?.1))
}

/// Where `f` crosses zero between `out`, where it is positive, and `inside`,
/// where it is not.
pub(super) fn zero(f: impl Fn(f64) -> Option<f64>, mut out: f64, mut inside: f64) -> Option<f64> {
    let (mut f_out, mut f_in) = (f(out)?, f(inside)?);
    let mut side = 0;
    // False position with the stale end's weight halved.
    for _ in 0..100 {
        let x = (out * f_in - inside * f_out) / (f_in - f_out);
        if (out - inside).abs() <= 1.0e-15 || x == out || x == inside {
            break;
        }
        let here = f(x)?;
        if here > 0.0 {
            (out, f_out) = (x, here);
            if side == 1 {
                f_in *= 0.5;
            }
            side = 1;
        } else {
            (inside, f_in) = (x, here);
            if side == -1 {
                f_out *= 0.5;
            }
            side = -1;
        }
        if here.abs() <= 1.0e-15 {
            break;
        }
    }
    Some(if f(out)?.abs() < f(inside)?.abs() {
        out
    } else {
        inside
    })
}
