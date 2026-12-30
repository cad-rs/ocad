//! Free-form profile pieces: a B-spline run over its whole domain, in the
//! direction of its parameter. Conic arcs come here as rational quadratics.

use nalgebra::{Point2, Vector2, Vector4};
use ocad_geom::BSplineCurve;

use super::{Piece, invalid};
use crate::operations::OperationError;

/// Samples a knot span is looked at with.
const SAMPLES: usize = 16;

/// The curve's distinct knots.
fn breaks(curve: &BSplineCurve) -> Vec<f64> {
    curve.knots_mults().0
}

/// The curve with its controls moved by `f` in the profile plane.
pub(crate) fn mapped(
    curve: &BSplineCurve,
    f: impl Fn(&Vector4<f64>) -> Vector4<f64>,
) -> BSplineCurve {
    let controls = curve.controls().iter().map(f).collect();
    BSplineCurve::try_new(curve.degree(), curve.knots().to_vec(), controls)
        .unwrap_or_else(|_| curve.clone())
}

/// The curve run the other way over the same domain.
pub(super) fn reversed(curve: &BSplineCurve) -> BSplineCurve {
    let (lo, hi) = curve.domain();
    let knots = curve.knots().iter().rev().map(|k| lo + (hi - k)).collect();
    let controls = curve.controls().iter().rev().copied().collect();
    BSplineCurve::try_new(curve.degree(), knots, controls).unwrap_or_else(|_| curve.clone())
}

/// The point and the derivative by `s`, `s` in `[0, 1]` over the domain.
pub(super) fn at(curve: &BSplineCurve, s: f64) -> (Point2<f64>, Vector2<f64>) {
    let (lo, hi) = curve.domain();
    let t = (lo + (hi - lo) * s).clamp(lo, hi);
    curve
        .point_and_derivative(t)
        .map_or((Point2::origin(), Vector2::zeros()), |(p, d)| {
            (p.xy(), d.xy() * (hi - lo))
        })
}

/// The curve's share of its loop's signed area, `∫ x dy − y dx / 2`.
pub(super) fn area(curve: &BSplineCurve) -> f64 {
    const NODES: [(f64, f64); 5] = [
        (0.0, 0.568_888_888_888_888_9),
        (-0.538_469_310_105_683_1, 0.478_628_670_499_366_5),
        (0.538_469_310_105_683_1, 0.478_628_670_499_366_5),
        (-0.906_179_845_938_664, 0.236_926_885_056_189_1),
        (0.906_179_845_938_664, 0.236_926_885_056_189_1),
    ];
    let stops = fractions(curve, 4);
    let mut sum = 0.0;
    for pair in stops.windows(2) {
        let half = 0.5 * (pair[1] - pair[0]);
        for (x, w) in NODES {
            let (p, d) = at(curve, pair[0] + half * (1.0 + x));
            sum += 0.5 * half * w * p.coords.perp(&d);
        }
    }
    sum
}

/// Fractions along the curve: every knot, and `parts` steps between two.
fn fractions(curve: &BSplineCurve, parts: usize) -> Vec<f64> {
    let (lo, hi) = curve.domain();
    let knots = breaks(curve);
    let mut stops = vec![0.0];
    for pair in knots.windows(2) {
        for k in 1..=parts {
            let t = pair[0] + (pair[1] - pair[0]) * k as f64 / parts as f64;
            stops.push(((t - lo) / (hi - lo)).min(1.0));
        }
    }
    stops
}

/// Where a piece is looked at along its way.
pub(super) fn stops(piece: &Piece) -> Vec<f64> {
    match piece {
        Piece::Line { .. } => vec![0.0, 1.0],
        Piece::Arc { .. } => (0..=32).map(|k| k as f64 / 32.0).collect(),
        Piece::Spline(curve) => fractions(curve, SAMPLES),
    }
}

/// The fraction along the curve nearest `p`.
pub(super) fn nearest(curve: &BSplineCurve, p: Point2<f64>) -> f64 {
    let stops = fractions(curve, SAMPLES);
    let far = |s: f64| (at(curve, s).0 - p).norm_squared();
    let mut best = stops
        .iter()
        .copied()
        .min_by(|a, b| far(*a).total_cmp(&far(*b)))
        .unwrap_or(0.0);
    for _ in 0..40 {
        let (q, d) = at(curve, best);
        let speed = d.norm_squared();
        if speed == 0.0 {
            break;
        }
        let next = (best - (q - p).dot(&d) / speed).clamp(0.0, 1.0);
        if far(next) >= far(best) {
            break;
        }
        best = next;
    }
    best
}

/// The curve cut wherever it turns a corner at a repeated knot, its straight
/// parts as lines.
pub(super) fn pieces(curve: &BSplineCurve) -> Result<Vec<Piece>, OperationError> {
    let cut = || invalid("a profile spline cannot be cut at its corners");
    let (knots, mults) = curve.knots_mults();
    let (lo, hi) = curve.domain();
    let mut parts = vec![curve.clone()];
    for (knot, mult) in knots.into_iter().zip(mults) {
        if knot <= lo || knot >= hi || (mult as usize) < curve.degree() {
            continue;
        }
        let Some(last) = parts.pop() else { break };
        let from = last.domain().0;
        let before = last.segment(from, knot).map_err(|_| cut())?;
        let after = last.segment(knot, hi).map_err(|_| cut())?;
        let (a, b) = (at(&before, 1.0).1, at(&after, 0.0).1);
        if a.perp(&b).abs() > 1.0e-9 * a.norm() * b.norm() || a.dot(&b) < 0.0 {
            parts.extend([before, after]);
        } else {
            parts.push(last);
        }
    }
    Ok(parts.into_iter().map(piece).collect())
}

fn piece(curve: BSplineCurve) -> Piece {
    let (a, b) = (at(&curve, 0.0).0, at(&curve, 1.0).0);
    let chord = b - a;
    let length = chord.norm();
    let straight = length > 0.0
        && curve.controls().iter().all(|c| {
            let arm = Point2::new(c.x, c.y) - a;
            let along = arm.dot(&chord) / length;
            arm.perp(&chord).abs() <= 1.0e-12 * length * length
                && (-1.0e-12 * length..=length * (1.0 + 1.0e-12)).contains(&along)
        });
    if straight {
        Piece::Line { a, b }
    } else {
        Piece::Spline(curve)
    }
}

/// Splines that run on smoothly into each other, as one: an ellipse drawn in
/// four arcs is one wall, not four. The loop then starts at a corner, if it
/// has one.
pub(super) fn joined(mut pieces: Vec<Piece>) -> Vec<Piece> {
    let n = pieces.len();
    if n < 2 {
        return pieces;
    }
    if let Some(corner) = (0..n).find(|&k| run_on(&pieces[(k + n - 1) % n], &pieces[k]).is_none()) {
        pieces.rotate_left(corner);
    }
    let mut whole: Vec<Piece> = Vec::with_capacity(n);
    for piece in pieces {
        let longer = whole.last().and_then(|last| run_on(last, &piece));
        match (longer, whole.last_mut()) {
            (Some(longer), Some(last)) => *last = Piece::Spline(longer),
            _ => whole.push(piece),
        }
    }
    whole
}

/// Two splines of one degree as one curve, its parameter as fast on both
/// sides of where they meet, or `None` where they turn there.
pub(crate) fn run_on(first: &Piece, second: &Piece) -> Option<BSplineCurve> {
    let (Piece::Spline(first), Piece::Spline(second)) = (first, second) else {
        return None;
    };
    let ((p, a), (q, b)) = (at(first, 1.0), at(second, 0.0));
    let (last, next) = (first.controls().last()?, second.controls().first()?);
    if first.degree() != second.degree()
        || (p - q).norm() > 1.0e-12 * (1.0 + p.coords.norm())
        || last.w != next.w
        || a.perp(&b).abs() > 1.0e-9 * a.norm() * b.norm()
        || a.dot(&b) <= 0.0
    {
        return None;
    }
    let ((lo, hi), (from, to)) = (first.domain(), second.domain());
    let span = (hi - lo) * b.norm() / a.norm();
    let degree = first.degree();
    let mut knots = first.knots()[..first.knots().len() - 1].to_vec();
    let moved = |k: &f64| hi + span * (k - from) / (to - from);
    knots.extend(second.knots()[degree + 1..].iter().map(moved));
    let mut controls = first.controls().to_vec();
    controls.extend(&second.controls()[1..]);
    BSplineCurve::try_new(degree, knots, controls).ok()
}
