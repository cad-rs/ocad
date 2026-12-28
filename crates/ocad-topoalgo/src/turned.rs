//! Exact sections of turned surfaces by planes.
//!
//! A meridian point keeps its height and its distance from the axis as it
//! turns, so the plane meets its circle at two places given in closed form.
//! Followed along the meridian those make the section, joined where the plane
//! only touches the circle.

use std::f64::consts::{PI, TAU};

use nalgebra::{Point3, Vector3, Vector4};
use ocad_brep::{Curve3, RevolutionSurface};
use ocad_geom::interpolate::interpolate_curve_of_degree;
use ocad_geom::{BSplineCurve, Circle3};
use ocad_geomalgo::SectionCurve;
use ocad_math::Tolerances;

use crate::domain::{DomainError, closed_carrier_period, crossings_between};
use crate::ruled::stops;

/// Degree of the curves fitted through a section's points.
const DEGREE: usize = 5;
/// The most points one smooth stretch of a section takes.
const LIMIT: usize = 1025;

/// A plane against a turned surface: where each meridian point's circle meets
/// it, on either side of the plane through the axis and square to the cut.
struct Cut<'a> {
    wall: &'a RevolutionSurface,
    /// The meridian's own domain, and its length when it closes.
    domain: (f64, f64),
    period: Option<f64>,
    /// Off the axis along the plane's normal, and across it.
    out: Vector3<f64>,
    across: Vector3<f64>,
    /// The normal's parts along and off the axis, and the plane's distance.
    rise: f64,
    lean: f64,
    distance: f64,
}

impl Cut<'_> {
    fn home(&self, v: f64) -> f64 {
        let (lo, hi) = self.domain;
        match self.period {
            Some(period) if v > hi => v - period,
            _ => v.clamp(lo, hi),
        }
    }

    /// Height and distance from the axis.
    fn meridian(&self, v: f64) -> Option<(f64, f64)> {
        let q = self.wall.basis.point(self.home(v)).ok()? - self.wall.origin;
        let height = q.dot(&self.wall.dir);
        Some((height, (q - self.wall.dir * height).norm()))
    }

    /// Height, the way out to the plane, and the square of the way across.
    fn place(&self, v: f64) -> Option<(f64, f64, f64)> {
        let (height, radius) = self.meridian(v)?;
        let out = (self.distance - self.rise * height) / self.lean;
        Some((height, out, (radius - out) * (radius + out)))
    }

    fn point(&self, v: f64, side: f64) -> Option<Point3<f64>> {
        let (height, out, square) = self.place(v)?;
        let across = side * square.max(0.0).sqrt();
        Some(self.wall.origin + self.wall.dir * height + self.out * out + self.across * across)
    }
}

/// How a stretch of the section is followed along the meridian.
enum Way {
    /// Round, by an angle, between two touched circles.
    Round { middle: f64, half: f64 },
    /// From an end of the meridian to a touched circle and back.
    Back { touched: f64, reach: f64 },
    /// Along one side of the axis.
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
            Way::Back { touched, reach } => {
                let side = if s == 0.0 { 0.0 } else { s.signum() };
                (touched + reach * s * s, side)
            }
            Way::Along { side } => (s, side),
        }
    }

    /// The range, parted where the meridian is at one of `corners`.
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
            Way::Back { touched, reach } => {
                ends.extend([-1.0, 1.0]);
                for v in corners {
                    let s = ((v - touched) / reach).sqrt();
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

/// The curves in which `plane` cuts a turned surface over the meridian's
/// `window`, or `None` where it touches the surface too nearly to tell.
pub(crate) fn revolution_plane_curves(
    wall: &RevolutionSurface,
    window: (f64, f64),
    plane: &ocad_geom::Plane,
    t: &Tolerances,
) -> Option<Vec<SectionCurve>> {
    let spline = matches!(wall.basis, Curve3::Spline(_));
    let domain = if spline { wall.basis.domain() } else { window };
    if !(domain.0.is_finite() && domain.1.is_finite() && domain.1 > domain.0) {
        return None;
    }
    let normal = plane.normal();
    let rise = normal.dot(&wall.dir);
    let flat = normal - wall.dir * rise;
    let distance = normal.dot(&(plane.origin() - wall.origin));
    if flat.norm() <= 1.0e-9 {
        return level_circles(wall, domain, distance / rise, t);
    }
    let out = flat.normalize();
    let period = closed_carrier_period(&wall.basis)
        .filter(|period| (domain.1 - domain.0 - period).abs() <= 1.0e-12 * period);
    let cut = Cut {
        wall,
        domain,
        period,
        out,
        across: wall.dir.cross(&out),
        rise,
        lean: flat.norm(),
        distance,
    };

    // A meridian may end on the axis with the plane through that very point,
    // so the ends are judged by what is just inside them.
    let (lo, hi) = domain;
    let whole = hi - lo;
    let inset = 1.0e-7 * whole;
    let mut samples = stops(Some(&wall.basis), domain);
    let last = samples.len() - 1;
    (samples[0], samples[last]) = (lo + inset, hi - inset);
    let square = |v: f64| Some(cut.place(v)?.2);
    let near_end = |v: f64| v - lo < 1.0e-5 * whole || hi - v < 1.0e-5 * whole;
    let clear = 10.0 * t.linear.max(1.0e-9);
    let roots = crossings_between(
        &samples,
        &|v| square(v).ok_or(DomainError::Unsupported),
        &|v, left| Ok(!near_end(v) && left.abs().sqrt() < clear),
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
    if let Some(period) = cut.period
        && spans.len() > 1
        && !spans[0][0].1
        && !spans[spans.len() - 1][1].1
    {
        let first = spans.remove(0);
        let end = spans.len() - 1;
        spans[end][1] = (first[1].0 + period, first[1].1);
    }

    let corners = corners(&wall.basis, domain, cut.period);
    let mut curves = Vec::new();
    for [(a, a_touched), (b, b_touched)] in spans {
        let ways = match (a_touched, b_touched) {
            (true, true) => vec![Way::Round {
                middle: 0.5 * (a + b),
                half: 0.5 * (b - a),
            }],
            (true, false) => vec![Way::Back {
                touched: a,
                reach: b - a,
            }],
            (false, true) => vec![Way::Back {
                touched: b,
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
                cut.point(v, side)
            };
            curves.push(SectionCurve::Spline(joined(&ends, &at)?));
        }
    }
    Some(curves)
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

/// Where a spline meridian passes from piece to piece, which no one fitted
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
