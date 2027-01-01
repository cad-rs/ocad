//! Sections whose points come in pairs.
//!
//! Where every place on one curve, the carrier, gives a section two points,
//! equally far to either side of a middle, the section is known in closed
//! form. It is followed along the carrier and turns back where the two points
//! are one.

use std::f64::consts::{PI, TAU};

use nalgebra::{Point3, Vector3, Vector4};
use ocad_brep::Curve3;
use ocad_geom::BSplineCurve;
use ocad_geom::interpolate::interpolate_curve_of_degree;
use ocad_geomalgo::SectionCurve;
use ocad_math::Tolerances;

use crate::domain::{DomainError, closed_carrier_period, crossings_between};
use crate::ruled::stops;

/// Degree of the curves fitted through a section's points.
const DEGREE: usize = 5;
/// The most points one smooth stretch of a section takes.
const LIMIT: usize = 1025;

/// Two points of a section: `middle` and the vector `across`, times plus or
/// minus the root of `square`. A negative square is no point at all.
pub(crate) struct Pair {
    pub(crate) middle: Point3<f64>,
    pub(crate) across: Vector3<f64>,
    pub(crate) square: f64,
}

impl Pair {
    fn point(&self, side: f64) -> Point3<f64> {
        self.middle + self.across * (side * self.square.max(0.0).sqrt())
    }
}

/// The part of a carrier a section is followed over: all of a spline, for
/// which a closed one is walked past its seam, and `window` of any other.
pub(crate) fn carrier_domain(carrier: &Curve3, window: (f64, f64)) -> Option<(f64, f64)> {
    let domain = match carrier {
        Curve3::Spline(_) => carrier.domain(),
        _ => window,
    };
    (domain.0.is_finite() && domain.1.is_finite() && domain.1 > domain.0).then_some(domain)
}

/// A section and the way it was followed.
pub(crate) struct Followed {
    pub(crate) curve: BSplineCurve,
    way: Way,
    lap: Option<(f64, f64)>,
}

impl Followed {
    /// Where on the carrier the section is at its own parameter.
    pub(crate) fn carrier_at(&self, s: f64) -> f64 {
        let (v, _) = self.way.at(s);
        match self.lap {
            Some((hi, period)) if v > hi => v - period,
            _ => v,
        }
    }
}

/// How a stretch of the section is followed along the carrier.
enum Way {
    /// Round, by an angle, between two turns.
    Round { middle: f64, half: f64 },
    /// From an end of the carrier to a turn and back.
    Back { turn: f64, reach: f64 },
    /// Along one side.
    Along { side: f64 },
}

impl Way {
    fn at(&self, s: f64) -> (f64, f64) {
        match *self {
            Way::Round { middle, half } => {
                let side = if s <= 0.0 || s >= TAU || s == PI {
                    0.0
                } else {
                    (PI - s).signum()
                };
                (middle - half * s.cos(), side)
            }
            Way::Back { turn, reach } => {
                let side = if s == 0.0 { 0.0 } else { s.signum() };
                (turn + reach * s * s, side)
            }
            Way::Along { side } => (s, side),
        }
    }

    /// The range, parted where the carrier is at one of `corners`.
    fn stretches(&self, along: (f64, f64), corners: &[f64]) -> Vec<f64> {
        let mut ends = Vec::new();
        match *self {
            Way::Round { middle, half } => {
                ends.extend([0.0, TAU]);
                for v in corners {
                    let s = ((middle - v) / half).acos();
                    ends.extend([s, TAU - s]);
                }
            }
            Way::Back { turn, reach } => {
                ends.extend([-1.0, 1.0]);
                for v in corners {
                    let s = ((v - turn) / reach).sqrt();
                    ends.extend([-s, s]);
                }
            }
            Way::Along { .. } => {
                ends.extend([along.0, along.1]);
                ends.extend(corners);
            }
        }
        ends.sort_by(f64::total_cmp);
        let whole = ends[ends.len() - 1] - ends[0];
        ends.dedup_by(|b, a| *b - *a <= 1.0e-9 * whole);
        ends
    }
}

/// The section whose points `place` gives over the `domain` of `carrier`, or
/// `None` where the two points come too near each other to tell a touch from
/// a turn.
pub(crate) fn paired_curves(
    carrier: &Curve3,
    domain: (f64, f64),
    place: &dyn Fn(f64) -> Option<Pair>,
    t: &Tolerances,
) -> Option<Vec<SectionCurve>> {
    let followed = followed_curves(carrier, domain, place, t)?;
    let curves = followed.into_iter().map(|f| SectionCurve::Spline(f.curve));
    Some(curves.collect())
}

/// [`paired_curves`], each with its place on the carrier.
pub(crate) fn followed_curves(
    carrier: &Curve3,
    domain: (f64, f64),
    place: &dyn Fn(f64) -> Option<Pair>,
    t: &Tolerances,
) -> Option<Vec<Followed>> {
    // A carrier may end in a turn, so the ends are judged by what is just
    // inside them.
    let (lo, hi) = domain;
    let whole = hi - lo;
    let period =
        closed_carrier_period(carrier).filter(|period| (whole - period).abs() <= 1.0e-12 * period);
    let place = |v: f64| match period {
        Some(period) if v > hi => place(v - period),
        _ => place(v.clamp(lo, hi)),
    };
    let square = |v: f64| Some(place(v)?.square);
    let inset = 1.0e-7 * whole;
    let mut samples = stops(Some(carrier), domain);
    let last = samples.len() - 1;
    (samples[0], samples[last]) = (lo + inset, hi - inset);
    let near_end = |v: f64| v - lo < 1.0e-5 * whole || hi - v < 1.0e-5 * whole;
    let apart =
        |v: f64, square: f64| place(v).map_or(0.0, |pair| pair.across.norm() * square.abs().sqrt());
    let clear = 10.0 * t.linear.max(1.0e-9);
    let roots = crossings_between(
        &samples,
        &|v| square(v).ok_or(DomainError::Unsupported),
        &|v, left| Ok(!near_end(v) && apart(v, left) < clear),
    )
    .ok()?;

    let mut spans: Vec<[(f64, bool); 2]> = Vec::new();
    let mut from = (square(lo + inset)? > 0.0).then_some((lo, false));
    for root in roots {
        from = match from {
            Some(start) => {
                spans.push([start, (root, true)]);
                None
            }
            None => Some((root, true)),
        };
    }
    if let Some(start) = from {
        spans.push([start, (hi, false)]);
    }
    if let Some(period) = period
        && spans.len() > 1
        && !spans[0][0].1
        && !spans[spans.len() - 1][1].1
    {
        let first = spans.remove(0);
        let end = spans.len() - 1;
        spans[end][1] = (first[1].0 + period, first[1].1);
    }

    let corners = corners(carrier, domain, period);
    let mut curves = Vec::new();
    for [(a, a_turn), (b, b_turn)] in spans {
        let ways = match (a_turn, b_turn) {
            (true, true) => vec![Way::Round {
                middle: 0.5 * (a + b),
                half: 0.5 * (b - a),
            }],
            (true, false) => vec![Way::Back {
                turn: a,
                reach: b - a,
            }],
            (false, true) => vec![Way::Back {
                turn: b,
                reach: a - b,
            }],
            (false, false) => vec![Way::Along { side: 1.0 }, Way::Along { side: -1.0 }],
        };
        let within: Vec<f64> = corners
            .iter()
            .copied()
            .filter(|&v| v > a && v < b)
            .collect();
        for way in ways {
            let ends = way.stretches((a, b), &within);
            let at = |s: f64| {
                let (v, side) = way.at(s);
                Some(place(v)?.point(side))
            };
            curves.push(Followed {
                curve: joined(&ends, &at)?,
                way,
                lap: period.map(|period| (hi, period)),
            });
        }
    }
    Some(curves)
}

/// Where a spline carrier passes from piece to piece, which no one fitted
/// stretch may run over; two turns of a closed one.
fn corners(basis: &Curve3, (lo, hi): (f64, f64), period: Option<f64>) -> Vec<f64> {
    let Curve3::Spline(spline) = basis else {
        return Vec::new();
    };
    let mut found: Vec<f64> = spline
        .knots()
        .iter()
        .copied()
        .filter(|&k| k > lo && k < hi)
        .collect();
    if let Some(period) = period {
        let again: Vec<f64> = found.iter().map(|k| k + period).collect();
        found.push(hi);
        found.extend(again);
    }
    found.dedup();
    found
}

/// One spline through the stretches of a curve between `ends`, each fitted
/// until it keeps to `at` between its points.
fn joined(ends: &[f64], at: &dyn Fn(f64) -> Option<Point3<f64>>) -> Option<BSplineCurve> {
    let mut knots: Vec<f64> = Vec::new();
    let mut controls: Vec<Vector4<f64>> = Vec::new();
    for pair in ends.windows(2) {
        let piece = stretch((pair[0], pair[1]), at)?;
        if knots.is_empty() {
            knots.extend(piece.knots());
            controls.extend(piece.controls());
        } else {
            knots.pop();
            knots.extend(&piece.knots()[DEGREE + 1..]);
            controls.extend(&piece.controls()[1..]);
        }
    }
    BSplineCurve::try_new(DEGREE, knots, controls).ok()
}

fn stretch((a, b): (f64, f64), at: &dyn Fn(f64) -> Option<Point3<f64>>) -> Option<BSplineCurve> {
    let place = |k: usize, n: usize| {
        if k == n {
            b
        } else {
            a + (b - a) * k as f64 / n as f64
        }
    };
    let mut n = 16;
    let mut points = (0..=n)
        .map(|k| at(place(k, n)))
        .collect::<Option<Vec<_>>>()?;
    loop {
        let params: Vec<f64> = (0..=n).map(|k| place(k, n)).collect();
        let poles: Vec<Vector4<f64>> = points
            .iter()
            .map(|p| Vector4::new(p.x, p.y, p.z, 1.0))
            .collect();
        let curve = interpolate_curve_of_degree(&poles, &params, DEGREE).ok()?;
        let mut finer = Vec::with_capacity(2 * n + 1);
        let mut worst = 0.0_f64;
        let mut scale = 1.0_f64;
        for (k, &point) in points[..n].iter().enumerate() {
            let s = place(2 * k + 1, 2 * n);
            let q = at(s)?;
            worst = worst.max((curve.point(s).ok()? - q).norm());
            scale = scale.max(q.coords.norm());
            finer.extend([point, q]);
        }
        finer.push(points[n]);
        if worst <= 1.0e-10 * scale {
            return Some(curve);
        }
        if 2 * n > LIMIT {
            return (worst <= 1.0e-8 * scale).then_some(curve);
        }
        (points, n) = (finer, 2 * n);
    }
}

/// A closed curve begun and ended at `at` instead. `None` where it does not
/// close, or `at` is one of its ends.
pub(crate) fn begun_at(curve: &BSplineCurve, at: f64) -> Option<BSplineCurve> {
    let degree = curve.degree();
    let (lo, hi) = curve.domain();
    let (first, last) = (curve.controls().first()?, curve.controls().last()?);
    if at <= lo || at >= hi || (first - last).norm() > 1.0e-9 * (1.0 + first.norm()) {
        return None;
    }
    let head = curve.segment(lo, at).ok()?;
    let tail = curve.segment(at, hi).ok()?;
    let mut controls = tail.controls().to_vec();
    controls.extend(&head.controls()[1..]);
    let mut knots = tail.knots().to_vec();
    knots.pop();
    let again = &head.knots()[degree + 1..];
    knots.extend(again.iter().map(|k| k + (hi - lo)));
    BSplineCurve::try_new(degree, knots, controls).ok()
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::ruled::extrusion_quadric_curves;
    use ocad_brep::ExtrusionSurface;
    use ocad_geom::{AnalyticSurface, Cone, Cylinder, Sphere};
    use ocad_geomalgo::implicit_value_gradient;

    fn bowed_wall() -> ExtrusionSurface {
        let points = [
            (0.0, 0.0),
            (4.0, 1.5),
            (9.0, 2.0),
            (14.0, 0.5),
            (20.0, -1.0),
        ];
        let poles = points.map(|(x, y)| Vector4::new(x, y, 0.0, 1.0));
        let params = [0.0, 0.2, 0.45, 0.7, 1.0];
        let basis = interpolate_curve_of_degree(&poles, &params, 3).unwrap();
        ExtrusionSurface {
            basis: Curve3::Spline(basis),
            dir: Vector3::z(),
        }
    }

    /// The farthest a section strays from the quadric and from the wall.
    fn strays(wall: &ExtrusionSurface, quadric: &AnalyticSurface, curve: &SectionCurve) -> f64 {
        let SectionCurve::Spline(curve) = curve else {
            panic!("a spline");
        };
        let (lo, hi) = curve.domain();
        let mut worst = 0.0_f64;
        for k in 0..=997 {
            let p = curve.point(lo + (hi - lo) * f64::from(k) / 997.0).unwrap();
            let (value, slope) = implicit_value_gradient(quadric, p).unwrap();
            let foot = Point3::new(p.x, p.y, 0.0);
            let (_, off) =
                ocad_geom::project::curve_closest_point(&wall.basis, wall.basis.domain(), foot)
                    .unwrap();
            worst = worst.max(value.abs() / slope.norm()).max(off);
        }
        worst
    }

    #[test]
    fn quadrics_cut_an_extruded_wall_to_the_last_digits() {
        let wall = bowed_wall();
        let t = Tolerances {
            linear: 1.0e-7,
            angular: 1.0e-12,
        };
        let axis = Vector3::new(0.3, 1.0, 0.4).normalize();
        let x = axis.cross(&Vector3::z()).normalize();
        let y = axis.cross(&x);
        let centre = Point3::new(9.0, 2.0, 5.0);
        let apex = centre - axis * 6.0;
        let cases = [
            AnalyticSurface::Cylinder(Cylinder::try_new(centre, axis, x, y, 2.0).unwrap()),
            AnalyticSurface::Cone(Cone::try_new(apex, axis, x, y, 0.3).unwrap()),
            AnalyticSurface::Sphere(Sphere::try_new(centre, x, y, axis, 2.5).unwrap()),
        ];
        for quadric in &cases {
            let curves = extrusion_quadric_curves(&wall, (0.0, 1.0), quadric, &t).unwrap();
            assert_eq!(curves.len(), 1);
            let off = strays(&wall, quadric, &curves[0]);
            assert!(off < 1.0e-8, "{off:e}");
        }
    }

    #[test]
    fn a_closed_curve_begins_where_it_is_told() {
        let centre = Point3::new(1.0, 0.5, 2.0);
        let axis = Vector3::z();
        let (x, y) = (Vector3::x(), Vector3::y());
        let tube = Cylinder::try_new(Point3::new(0.0, 0.0, 0.0), axis, x, y, 1.0).unwrap();
        let ball = Sphere::try_new(centre, x, y, axis, 2.5).unwrap();
        let curves = crate::ruled::round_sphere_curves(
            &AnalyticSurface::Cylinder(tube),
            &AnalyticSurface::Sphere(ball),
            &Tolerances::spike(),
        );
        for curve in curves.unwrap() {
            let SectionCurve::Spline(curve) = curve else {
                panic!("a spline");
            };
            let (lo, hi) = curve.domain();
            let at = lo + 0.37 * (hi - lo);
            let turned = begun_at(&curve, at).unwrap();
            assert_eq!(turned.domain().0, at);
            for k in 0..=100 {
                let s = at + (hi - lo) * f64::from(k) / 100.0;
                let from = if s > hi { s - (hi - lo) } else { s };
                let gap = turned.point(s).unwrap() - curve.point(from).unwrap();
                assert!(gap.norm() < 1.0e-12, "{s} {gap:?}");
            }
        }
    }
}
