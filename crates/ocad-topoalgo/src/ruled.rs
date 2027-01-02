//! Exact sections of extruded walls.
//!
//! An extruded wall is its basis curve times a line, so three of its sections
//! need no marching: a plane cuts it in an image of the basis or in rulings,
//! a wall extruded the same way meets it in the rulings through the points
//! where the two bases, seen along the rulings, cross, and each ruling meets
//! a quadric at the roots of a quadratic.

use nalgebra::{Point3, Vector3};
use ocad_brep::{Curve3, ExtrusionSurface, Surface};
use ocad_geom::{AnalyticSurface, BSplineSurface};
use ocad_geomalgo::{QuadricForm, SectionCurve};
use ocad_kernel::fast_path::{self, PathId};
use ocad_math::Tolerances;

use crate::domain::{DomainError, crossings_between};
use crate::paired::{Followed, Pair, carrier_domain, followed_curves};

/// Exact section curves between a linear extrusion and a plane: an affine
/// slice of the extrusion basis when the plane crosses the extrusion
/// direction (`n . dir != 0`), and lines along the extrusion direction
/// through the basis/plane crossings when the plane is parallel to it.
/// `None` leaves an unsupported case to the generic surface-pair ladder.
pub fn extrusion_plane_curves(
    extrusion: &ExtrusionSurface,
    plane: &ocad_geom::Plane,
    t: &Tolerances,
) -> Option<Vec<SectionCurve>> {
    let dir = extrusion.dir;
    let normal = plane.normal();
    let origin = plane.origin();
    let nd = normal.dot(&dir);
    if nd.abs() > t.angular {
        return match &extrusion.basis {
            Curve3::Spline(spline) => {
                let mut controls = Vec::with_capacity(spline.controls().len());
                for c in spline.controls() {
                    let p = Point3::new(c.x, c.y, c.z);
                    let v = normal.dot(&(origin - p)) / nd;
                    let q = p + dir * v;
                    controls.push(nalgebra::Vector4::new(q.x, q.y, q.z, c.w));
                }
                let mapped = ocad_geom::BSplineCurve::try_new(
                    spline.degree(),
                    spline.knots().to_vec(),
                    controls,
                )
                .ok()?;
                Some(vec![SectionCurve::Spline(mapped)])
            }
            Curve3::Line(line) => {
                let q0 = line.point(0.0);
                let q1 = line.point(1.0);
                let a = q0 + dir * (-normal.dot(&(q0 - origin)) / nd);
                let b = q1 + dir * (-normal.dot(&(q1 - origin)) / nd);
                let d = b - a;
                let len = d.norm();
                if len <= 1.0e-12 {
                    Some(Vec::new())
                } else {
                    let line = ocad_geom::Line3::try_new(a, d / len).ok()?;
                    Some(vec![SectionCurve::Line(line)])
                }
            }
            _ => None,
        };
    }
    const SAMPLE: usize = 256;
    match &extrusion.basis {
        Curve3::Spline(spline) => {
            let (lo, hi) = spline.domain();
            if !(lo.is_finite() && hi.is_finite() && hi > lo) {
                return None;
            }
            let eval =
                |u: f64| -> Option<f64> { spline.point(u).ok().map(|p| normal.dot(&(p - origin))) };
            let tol_f = t.linear.max(1.0e-9);
            let mut roots = Vec::new();
            let mut prev_u = lo;
            let mut prev_f = eval(lo)?;
            let mut all_zero = prev_f.abs() <= tol_f;
            if prev_f.abs() <= tol_f {
                roots.push(lo);
            }
            for k in 1..=SAMPLE {
                let u = lo + (hi - lo) * k as f64 / SAMPLE as f64;
                let cur = eval(u)?;
                if cur.abs() > tol_f {
                    all_zero = false;
                }
                if cur.abs() <= tol_f {
                    roots.push(u);
                } else if prev_f * cur < 0.0 {
                    let (mut lo_b, mut hi_b, mut fa) = (prev_u, u, prev_f);
                    for _ in 0..80 {
                        let m = 0.5 * (lo_b + hi_b);
                        let Some(fm) = eval(m) else { break };
                        if (fa <= 0.0) == (fm <= 0.0) {
                            lo_b = m;
                            fa = fm;
                        } else {
                            hi_b = m;
                        }
                        if (hi_b - lo_b).abs() <= 1.0e-14 * (1.0 + m.abs()) {
                            break;
                        }
                    }
                    roots.push(0.5 * (lo_b + hi_b));
                }
                prev_u = u;
                prev_f = cur;
            }
            if all_zero {
                return None;
            }
            let mut lines = Vec::new();
            let mut points: Vec<Point3<f64>> = Vec::new();
            for u in roots {
                let p = spline.point(u).ok()?;
                if points.iter().any(|q| (*q - p).norm() <= tol_f * 10.0) {
                    continue;
                }
                points.push(p);
                lines.push(SectionCurve::Line(ocad_geom::Line3::try_new(p, dir).ok()?));
            }
            Some(lines)
        }
        Curve3::Line(line) => {
            let q0 = line.point(0.0);
            let q1 = line.point(1.0);
            let f0 = normal.dot(&(q0 - origin));
            let f1 = normal.dot(&(q1 - origin));
            if f0.abs() <= 1.0e-12 && f1.abs() <= 1.0e-12 {
                return None;
            }
            if (f1 - f0).abs() <= 1.0e-14 {
                return Some(Vec::new());
            }
            let s = -f0 / (f1 - f0);
            let p = q0 + (q1 - q0) * s;
            Some(vec![SectionCurve::Line(
                ocad_geom::Line3::try_new(p, dir).ok()?,
            )])
        }
        _ => None,
    }
}

/// A line seen along the rulings of a wall: across a wall, or a free curve.
enum Profile<'a> {
    Wall(&'a ExtrusionSurface),
    Round(&'a ocad_geom::Cylinder),
    Free(&'a Curve3),
}

impl<'a> Profile<'a> {
    fn of(surface: &'a Surface) -> Option<Self> {
        match surface {
            Surface::Extrusion(wall) => Some(Self::Wall(wall)),
            Surface::Cylinder(cylinder) => Some(Self::Round(cylinder)),
            _ => None,
        }
    }

    fn along(&self) -> Option<Vector3<f64>> {
        match self {
            Self::Wall(wall) => Some(wall.dir),
            Self::Round(cylinder) => Some(cylinder.axis()),
            Self::Free(_) => None,
        }
    }

    /// Position and velocity, with the part along the rulings taken off.
    fn at(&self, u: f64, along: &Vector3<f64>) -> Option<(Vector3<f64>, Vector3<f64>)> {
        let (point, velocity) = match self {
            Self::Wall(wall) => (wall.point(u, 0.0).ok()?, wall.u_derivative(u).ok()?),
            Self::Round(cylinder) => {
                let (sin, cos) = (
                    ocad_math::deterministic::sin(u),
                    ocad_math::deterministic::cos(u),
                );
                let (x, y) = (cylinder.x_dir(), cylinder.y_dir());
                let r = cylinder.radius();
                (cylinder.point(u, 0.0), (y * cos - x * sin) * r)
            }
            Self::Free(curve) => (curve.point(u).ok()?, curve.derivative(u).ok()?),
        };
        let flat = |v: Vector3<f64>| v - along * v.dot(along);
        Some((flat(point.coords), flat(velocity)))
    }

    /// Parameters that part the profile, over `window`, into short arcs.
    fn stops(&self, window: (f64, f64)) -> Vec<f64> {
        match self {
            Self::Wall(wall) => stops(Some(&wall.basis), window),
            Self::Free(curve) => stops(Some(curve), window),
            Self::Round(_) => stops(None, window),
        }
    }
}

/// Parameters that part a curve, over `window`, into short arcs: a few to
/// each knot span, whole turns of a closed spline included.
pub(crate) fn stops(curve: Option<&Curve3>, window: (f64, f64)) -> Vec<f64> {
    const PER_SPAN: usize = 6;
    let (lo, hi) = window;
    let mut ends = vec![lo, hi];
    if let Some(Curve3::Spline(spline)) = curve {
        let (from, to) = spline.domain();
        let turn_of = |t: f64| (t - from) / (to - from);
        for turn in turn_of(lo).floor() as i64..=turn_of(hi).ceil() as i64 {
            let shift = turn as f64 * (to - from);
            let shifted = spline.knots().iter().map(|k| k + shift);
            ends.extend(shifted.filter(|&k| k > lo && k < hi));
        }
        ends.sort_by(f64::total_cmp);
        ends.dedup_by(|a, b| (*a - *b).abs() <= 1.0e-12 * (hi - lo));
    }
    let pieces = (24 / (ends.len() - 1)).max(PER_SPAN);
    let mut stops = vec![lo];
    for pair in ends.windows(2) {
        let step = (pair[1] - pair[0]) / pieces as f64;
        stops.extend((1..=pieces).map(|k| pair[0] + step * k as f64));
    }
    stops
}

/// A short arc of a profile, in the box of its chord grown by its bow.
struct Arc {
    from: f64,
    to: f64,
    low: Vector3<f64>,
    high: Vector3<f64>,
    chord: Vector3<f64>,
    bow: f64,
}

fn arcs(
    profile: &Profile<'_>,
    along: &Vector3<f64>,
    window: (f64, f64),
    tol: f64,
) -> Option<Vec<Arc>> {
    let stops = profile.stops(window);
    let arc = |pair: &[f64]| {
        let (from, to) = (pair[0], pair[1]);
        let (a, b) = (profile.at(from, along)?.0, profile.at(to, along)?.0);
        let mut bow = 0.0_f64;
        for f in [0.25, 0.5, 0.75] {
            let p = profile.at(from + (to - from) * f, along)?.0;
            bow = bow.max((p - a - (b - a) * f).norm());
        }
        let grow = Vector3::repeat(tol + 2.0 * bow);
        Some(Arc {
            from,
            to,
            low: a.inf(&b) - grow,
            high: a.sup(&b) + grow,
            chord: b - a,
            bow,
        })
    };
    stops.windows(2).map(arc).collect()
}

/// Where two profiles meet.
struct Meeting {
    /// The place, with its height along the rulings taken off.
    at: Vector3<f64>,
    parameters: (f64, f64),
    gap: f64,
    /// Whether the profiles touch there rather than cross.
    touching: bool,
    /// Whether the arc it was found on lies on the other profile throughout.
    lying: bool,
}

/// Where two profiles come nearest each other near the middles of two arcs.
fn nearest(
    (p, q): (&Profile<'_>, &Profile<'_>),
    along: &Vector3<f64>,
    (a, b): (&Arc, &Arc),
    windows: ((f64, f64), (f64, f64)),
) -> Option<Meeting> {
    let (mut s, mut u) = (0.5 * (a.from + a.to), 0.5 * (b.from + b.to));
    let (reach_s, reach_u) = (a.to - a.from, b.to - b.from);
    let mut best: Option<Meeting> = None;
    for _ in 0..40 {
        let ((x, v), (y, w)) = (p.at(s, along)?, q.at(u, along)?);
        let d = x - y;
        let gap = d.norm();
        if best.as_ref().is_none_or(|known| gap < known.gap) {
            let sine = v.cross(&w).norm() / (v.norm() * w.norm()).max(f64::MIN_POSITIVE);
            best = Some(Meeting {
                at: y,
                parameters: (s, u),
                gap,
                touching: sine <= 1.0e-3,
                lying: false,
            });
        }
        // Least squares, held back a little where the arcs run parallel.
        let vv = v.norm_squared() * (1.0 + 1.0e-9);
        let ww = w.norm_squared() * (1.0 + 1.0e-9);
        let vw = v.dot(&w);
        let det = vv * ww - vw * vw;
        if det <= 0.0 {
            break;
        }
        let (dv, dw) = (d.dot(&v), d.dot(&w));
        let step_s = ((vw * dw - ww * dv) / det).clamp(-reach_s, reach_s);
        let step_u = ((vv * dw - vw * dv) / det).clamp(-reach_u, reach_u);
        let next = (
            (s + step_s).clamp(windows.0.0, windows.0.1),
            (u + step_u).clamp(windows.1.0, windows.1.1),
        );
        if next == (s, u) {
            break;
        }
        (s, u) = next;
    }
    best
}

/// Where two arcs that run much the same way cross or touch: where the
/// distance of one from the other, signed by its side, changes sign. That
/// holds at any angle, while the nearest approach of [`nearest`] is lost once
/// the arcs are all but parallel.
fn side_changes(
    (p, q): (&Profile<'_>, &Profile<'_>),
    along: &Vector3<f64>,
    (a, b): (&Arc, &Arc),
    windows: ((f64, f64), (f64, f64)),
    tol: f64,
) -> Option<Vec<Meeting>> {
    const PIECES: usize = 4;
    let middle = (b.to - b.from) / b.chord.norm_squared();
    let start = q.at(b.from, along)?.0;
    // The other arc's foot of a place, and the side the place lies on.
    let foot = |s: f64| -> Option<(f64, f64, Vector3<f64>)> {
        let x = p.at(s, along)?.0;
        let mut u = b.from + (x - start).dot(&b.chord) * middle;
        let reach = b.to - b.from;
        for _ in 0..20 {
            u = u.clamp(b.from - reach, b.to + reach);
            u = u.clamp(windows.1.0, windows.1.1);
            let (y, w) = q.at(u, along)?;
            let step = (x - y).dot(&w) / w.norm_squared();
            u += step;
            if step.abs() <= 1.0e-13 * reach {
                break;
            }
        }
        u = u.clamp(windows.1.0, windows.1.1);
        let (y, w) = q.at(u, along)?;
        Some((u, (x - y).dot(&along.cross(&w)) / w.norm(), y))
    };
    let step = (a.to - a.from) / PIECES as f64;
    let mut stops = Vec::with_capacity(PIECES + 3);
    // A little of the arcs on either side, for a touch where two arcs join.
    if a.from - 0.5 * step > windows.0.0 {
        stops.push(a.from - 0.5 * step);
    }
    stops.extend((0..=PIECES).map(|k| a.from + step * k as f64));
    if a.to + 0.5 * step < windows.0.1 {
        stops.push(a.to + 0.5 * step);
    }
    let sides: Vec<f64> = stops
        .iter()
        .map(|&s| foot(s).map(|found| found.1))
        .collect::<Option<_>>()?;
    let nearest = sides
        .iter()
        .fold(f64::INFINITY, |d, side| d.min(side.abs()));
    let lying = sides.iter().all(|side| side.abs() <= tol);
    let turned = sides.iter().any(|side| (*side > 0.0) != (sides[0] > 0.0));
    if !turned && nearest > 2.0 * (a.bow + b.bow) + tol {
        return Some(Vec::new());
    }
    let touched = std::cell::RefCell::new(Vec::new());
    let side = |s: f64| Ok(foot(s).ok_or(DomainError::Missing)?.1);
    let ends = (stops[0], stops[stops.len() - 1]);
    let touches = |s: f64, gap: f64| {
        let inside = 1.0e-3 * step;
        if gap.abs() <= tol && s > ends.0 + inside && s < ends.1 - inside {
            touched.borrow_mut().push(s);
        }
        Ok(false)
    };
    let crossed = crossings_between(&stops, &side, &touches).ok()?;
    let crossed = crossed.into_iter().map(|s| (s, false));
    let touched = touched.take().into_iter().map(|s| (s, true));
    crossed
        .chain(touched)
        .map(|(s, touching)| {
            let (u, _, at) = foot(s)?;
            Some(Meeting {
                at,
                parameters: (s, u),
                gap: (p.at(s, along)?.0 - at).norm(),
                touching,
                lying,
            })
        })
        .collect()
}

/// Every place where two profiles come within `tol` of each other, from every
/// two arcs whose boxes overlap.
fn meetings(
    profiles: (&Profile<'_>, &Profile<'_>),
    along: &Vector3<f64>,
    windows: ((f64, f64), (f64, f64)),
    tol: f64,
) -> Option<Vec<Meeting>> {
    /// Lines that cross at a small angle lie together for an arc or two.
    const MOST_LYING: usize = 3;
    let finite = |w: (f64, f64)| w.0.is_finite() && w.1.is_finite() && w.1 > w.0;
    if !finite(windows.0) || !finite(windows.1) {
        return None;
    }
    let left = arcs(profiles.0, along, windows.0, tol)?;
    let right = arcs(profiles.1, along, windows.1, tol)?;
    let mut met: Vec<Meeting> = Vec::new();
    let mut lying = 0;
    for a in &left {
        let mut lies = false;
        for b in &right {
            if (0..3).any(|k| a.low[k] > b.high[k] || b.low[k] > a.high[k]) {
                continue;
            }
            let across = a.chord.cross(&b.chord).norm();
            let level = across <= 0.5 * a.chord.norm() * b.chord.norm();
            let found = if level && b.chord.norm() > tol {
                side_changes(profiles, along, (a, b), windows, tol)?
            } else {
                vec![nearest(profiles, along, (a, b), windows)?]
            };
            for found in found {
                if found.gap > tol {
                    continue;
                }
                lies |= found.lying;
                // Arcs that touch stay within the tolerance for some way.
                let near = if found.touching {
                    (b.high - b.low).norm() * 0.1
                } else {
                    10.0 * tol
                };
                // A line that meets itself does so at two parameters.
                let apart = 2.0 * (a.to - a.from);
                let same = |known: &&mut Meeting| {
                    (found.at - known.at).norm() <= near
                        && (found.parameters.0 - known.parameters.0).abs() <= apart
                };
                let rank = |m: &Meeting| (m.touching, m.gap);
                match met.iter_mut().find(same) {
                    Some(known) if rank(&found) < rank(known) => *known = found,
                    Some(_) => {}
                    None => met.push(found),
                }
            }
        }
        lying += usize::from(lies);
    }
    // Which side a line lies of one it runs along is down to rounding.
    if lying > MOST_LYING {
        met.retain(|found| !found.lying);
    }
    // Smooth lines touch at a point or two; more is one lying on the other,
    // which is no meeting.
    if met.iter().filter(|found| found.touching).count() > 4 {
        met.retain(|found| !found.touching);
    }
    Some(met)
}

/// The rulings two walls extruded the same way share; `None` where the
/// surfaces are no such pair. Walls that run along each other share an area,
/// which is no section: only the rulings where they cross are answered.
pub(crate) fn shared_rulings(
    surfaces: (&Surface, &Surface),
    windows: ((f64, f64), (f64, f64)),
    t: &Tolerances,
) -> Option<Vec<SectionCurve>> {
    const PARALLEL: f64 = 1.0e-12;
    let (p, q) = (Profile::of(surfaces.0)?, Profile::of(surfaces.1)?);
    let along = p.along()?.normalize();
    if along.cross(&q.along()?.normalize()).norm() > PARALLEL {
        return None;
    }
    let mut lines: Vec<ocad_geom::Line3> = Vec::new();
    for found in meetings((&p, &q), &along, windows, t.linear)? {
        // The two sides of a closed wall's seam are one place.
        let known =
            |line: &ocad_geom::Line3| (line.origin().coords - found.at).norm() <= 10.0 * t.linear;
        if !lines.iter().any(known) {
            lines.push(ocad_geom::Line3::try_new(Point3::from(found.at), along).ok()?);
        }
    }
    Some(lines.into_iter().map(SectionCurve::Line).collect())
}

/// The curves in which a cylinder, cone or sphere cuts an extruded wall over
/// the `window` of its basis. `None` where the rulings all but run along the
/// quadric, or it touches the wall too nearly to tell.
pub(crate) fn extrusion_quadric_curves(
    wall: &ExtrusionSurface,
    window: (f64, f64),
    quadric: &AnalyticSurface,
    t: &Tolerances,
) -> Option<Vec<SectionCurve>> {
    let along = wall.dir.normalize();
    let domain = carrier_domain(&wall.basis, window)?;
    let ruling = |u: f64| Some((wall.basis.point(u).ok()?, along));
    rulings_through(&wall.basis, domain, &ruling, quadric, t)
}

/// The curves in which a cylinder, cone or sphere cuts a spline surface that
/// is straight one way, such as the flank of a thread, as
/// [`extrusion_quadric_curves`].
pub(crate) fn straight_spline_quadric_curves(
    wall: &BSplineSurface,
    quadric: &AnalyticSurface,
    t: &Tolerances,
) -> Option<Vec<SectionCurve>> {
    /// How far past the wall, in its widths, still counts as beside it.
    const BESIDE: f64 = 0.05;
    let ((u0, u1), (v0, v1)) = wall.domain();
    let straight = |degree: usize, knots: &[f64]| degree == 1 && knots.len() == 4;
    let (near, far) = if straight(wall.degree_u(), wall.knots_u()) {
        (wall.iso_curve_u(u0).ok()?, wall.iso_curve_u(u1).ok()?)
    } else if straight(wall.degree_v(), wall.knots_v()) {
        (wall.iso_curve_v(v0).ok()?, wall.iso_curve_v(v1).ok()?)
    } else {
        return None;
    };
    let span = |at: f64| {
        let base = near.point(at).ok()?;
        let along = far.point(at).ok()? - base;
        let length = along.norm();
        (length > t.linear).then(|| (base, along / length, length))
    };
    let domain = near.domain();
    let carrier = Curve3::Spline(near.clone());
    let ruling = |at: f64| span(at).map(|(base, along, _)| (base, along));
    let found = followed_through(&carrier, domain, &ruling, quadric, t)?;
    // Each ruling goes on past the wall and may meet the quadric out there,
    // turn after turn.
    let mut kept = Vec::new();
    for followed in found {
        let curve = &followed.curve;
        let (lo, hi) = curve.domain();
        let mut places = curve.knots().to_vec();
        places.retain(|at| (lo..=hi).contains(at));
        places.dedup();
        let mut sides = Vec::with_capacity(places.len());
        for &at in &places {
            let (base, along, length) = span(followed.carrier_at(at))?;
            let reached = (curve.point(at).ok()? - base).dot(&along) / length;
            sides.push(if reached < -BESIDE {
                -1
            } else {
                i32::from(reached > 1.0 + BESIDE)
            });
        }
        let beside = |k: usize| sides[k] == sides[k + 1] && sides[k] != 0;
        let mut k = 0;
        while k + 1 < places.len() {
            if beside(k) {
                k += 1;
                continue;
            }
            let from = k;
            while k + 1 < places.len() && !beside(k) {
                k += 1;
            }
            kept.push(SectionCurve::Spline(
                if from == 0 && k + 1 == places.len() {
                    curve.clone()
                } else {
                    curve.segment(places[from], places[k]).ok()?
                },
            ));
        }
    }
    Some(kept)
}

/// The curves in which a sphere cuts a whole cylinder or cone, as
/// [`extrusion_quadric_curves`].
pub(crate) fn round_sphere_curves(
    wall: &AnalyticSurface,
    sphere: &AnalyticSurface,
    t: &Tolerances,
) -> Option<Vec<SectionCurve>> {
    use ocad_math::deterministic::{cos, sin};
    if !matches!(sphere, AnalyticSurface::Sphere(_)) {
        return None;
    }
    let (origin, x, y, along, radius, tilt) = match wall {
        AnalyticSurface::Cylinder(tube) => {
            let frame = (tube.x_dir(), tube.y_dir());
            (
                tube.origin(),
                frame.0,
                frame.1,
                tube.axis(),
                tube.radius(),
                0.0,
            )
        }
        AnalyticSurface::Cone(cone) => {
            let frame = (cone.x_dir(), cone.y_dir());
            (
                cone.apex(),
                frame.0,
                frame.1,
                cone.axis(),
                0.0,
                cone.semi_angle(),
            )
        }
        _ => return None,
    };
    let turn = ocad_geom::Circle3::try_new(origin, x, y, 1.0).ok()?;
    let ruling = |u: f64| {
        let arm = x * cos(u) + y * sin(u);
        Some((origin + arm * radius, along * cos(tilt) + arm * sin(tilt)))
    };
    let whole = (0.0, std::f64::consts::TAU);
    rulings_through(&Curve3::Circle(turn), whole, &ruling, sphere, t)
}

/// Where rulings, each a point and a unit direction over the `domain` of
/// `carrier`, pass through a quadric.
fn rulings_through(
    carrier: &Curve3,
    domain: (f64, f64),
    ruling: &dyn Fn(f64) -> Option<(Point3<f64>, Vector3<f64>)>,
    quadric: &AnalyticSurface,
    t: &Tolerances,
) -> Option<Vec<SectionCurve>> {
    let followed = followed_through(carrier, domain, ruling, quadric, t)?;
    let curves = followed.into_iter().map(|f| SectionCurve::Spline(f.curve));
    Some(curves.collect())
}

/// [`rulings_through`], each section with its place on the carrier.
fn followed_through(
    carrier: &Curve3,
    domain: (f64, f64),
    ruling: &dyn Fn(f64) -> Option<(Point3<f64>, Vector3<f64>)>,
    quadric: &AnalyticSurface,
    t: &Tolerances,
) -> Option<Vec<Followed>> {
    /// Below this a ruling's far root is too far off to be placed well.
    const LEVEL: f64 = 1.0e-6;
    let form = QuadricForm::of(quadric)?;
    let place = |u: f64| {
        let (base, along) = ruling(u)?;
        let bend = along.dot(&form.apply(along));
        if bend.abs() <= LEVEL {
            return None;
        }
        let from = base - form.origin();
        let middle = -along.dot(&form.apply(from)) / bend;
        Some(Pair {
            middle: base + along * middle,
            across: along,
            square: form.discriminant(from, along) / (bend * bend),
        })
    };
    fast_path::attempt(PathId::RuledQuadricSection, || {
        followed_curves(carrier, domain, &place, t)
    })
}

/// Where a curve meets an extruded wall, as its own parameter and the wall's
/// two; `None` for a curve that runs along the rulings.
pub(crate) fn curve_through_wall(
    curve: &Curve3,
    range: (f64, f64),
    wall: &ExtrusionSurface,
    window: (f64, f64),
    tol: f64,
) -> Option<Vec<(f64, (f64, f64))>> {
    let along = wall.dir.normalize();
    let (p, q) = (Profile::Free(curve), Profile::Wall(wall));
    if let Curve3::Line(line) = curve {
        let d = line.derivative();
        if d.cross(&along).norm() <= 1.0e-9 * d.norm() {
            return None;
        }
    }
    let range = (range.0.min(range.1), range.0.max(range.1));
    let met = meetings((&p, &q), &along, (range, window), tol)?;
    met.into_iter()
        .map(|found| {
            let (t, u) = found.parameters;
            let height = (curve.point(t).ok()? - wall.point(u, 0.0).ok()?).dot(&along);
            Some((t, (u, height / wall.dir.norm())))
        })
        .collect()
}
