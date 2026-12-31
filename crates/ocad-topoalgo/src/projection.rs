//! Curve-on-surface images: the 2D parameter-space image of a bounded 3D
//! curve on a face carrier (tech-selection §27.21).
//!
//! An image keeps the 3D curve's own parameter — evaluated at the curve
//! parameter it answers the surface parameters of that curve point — so
//! one parameterization drives both carriers and the edge range is the
//! image range. Closed forms cover the table the reference projects
//! analytically (lines and circles whose image is an iso-line, and the
//! plane conics); every other image is a cubic B-spline interpolated
//! through inverse-evaluated samples, refined until the lifted image
//! meets the 3D curve within the fit target.
//!
//! Kernel crate: pure computation (chapter 6, rule 4).

use std::f64::consts::TAU;

use nalgebra::{Point2, Point3, Vector2, Vector3, Vector4};
use ocad_brep::{Curve3, Surface};
use ocad_geom::{
    BSplineCurve, Circle2, Circle3, Curve2, Ellipse2, Line2, Line3, ParamCurve2, Plane,
};

use crate::domain::surface_to_uv_seeded;

/// The image of one curve on one surface.
#[derive(Debug, Clone)]
pub struct CurveImage {
    /// The 2D carrier, evaluated at the 3D curve's own parameter.
    pub curve: Curve2,
    /// The reached 3D deviation between the curve and its lifted image.
    pub tolerance: f64,
}

/// The angular bound of the closed-form table's direction tests (the
/// reference's angular precision).
const ANGULAR: f64 = 1.0e-12;
/// The real-space confusion floor: the fit target of a tight edge and the
/// scale of the target cap.
const CONFUSION: f64 = 1.0e-7;
/// The relative margin kept on a measured deviation (the reference's
/// allowance for the numeric minimum).
const DEVIATION_MARGIN: f64 = 1.0 + 1.0e-5;
/// The sample ladder of a fitted image: 16 samples doubling to 512.
const FIT_START_SAMPLES: usize = 16;
const FIT_MAX_SAMPLES: usize = 512;

/// The period of a closed basis curve; zero for open carriers.
fn curve_period(curve: &Curve3) -> f64 {
    match curve {
        Curve3::Trimmed(trimmed) => curve_period(&trimmed.basis),
        Curve3::Offset(offset) => curve_period(&offset.basis),
        _ => crate::domain::closed_carrier_period(curve).unwrap_or(0.0),
    }
}

/// The periods of the carrier's two parameter axes; `0.0` on an axis
/// that does not wrap.
pub fn surface_periods(surface: &Surface) -> (f64, f64) {
    match surface {
        Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) => (TAU, 0.0),
        Surface::Revolution(s) => (TAU, curve_period(&s.basis)),
        Surface::Torus(_) => (TAU, TAU),
        Surface::Extrusion(s) => (curve_period(&s.basis), 0.0),
        Surface::Spline(s) => (s.u_period().unwrap_or(0.0), s.v_period().unwrap_or(0.0)),
        Surface::Offset(offset) => surface_periods(&offset.basis),
        _ => (0.0, 0.0),
    }
}

/// The torus closed-form inverse retained as a fast path.
fn torus_uv(surface: &Surface, p: Point3<f64>) -> Option<(f64, f64)> {
    let Surface::Torus(t) = surface else {
        return None;
    };
    let d = p - t.center();
    let x = d.dot(&t.x_dir());
    let y = d.dot(&t.y_dir());
    let u = ocad_math::deterministic::atan2(y, x).rem_euclid(TAU);
    let v = ocad_math::deterministic::atan2(d.dot(&t.z_dir()), x.hypot(y) - t.major_radius())
        .rem_euclid(TAU);
    Some((u, v))
}

/// The parameters of a point on (or near) the carrier: the analytic
/// table plus the retained torus closed form, both over the canonical
/// period window; `None` on carriers without an inverse evaluation.
pub fn point_to_uv(surface: &Surface, p: Point3<f64>) -> Option<(f64, f64)> {
    point_to_uv_seeded(surface, p, None)
}

/// [`point_to_uv`] taking a previous parameter as the starting guess of
/// the carried surfaces' local inverse (used by ordered curve sampling).
pub fn point_to_uv_seeded(
    surface: &Surface,
    p: Point3<f64>,
    seed: Option<(f64, f64)>,
) -> Option<(f64, f64)> {
    if let Some(uv) =
        ocad_kernel::fast_path::attempt(ocad_kernel::fast_path::PathId::TorusUv, || {
            torus_uv(surface, p)
        })
    {
        return Some(uv);
    }
    surface_to_uv_seeded(surface, p, seed).ok()
}

/// Whether the point sits on a parameterization pole where its first
/// parameter is undefined (a sphere pole, a cone apex, a torus on its axis).
fn on_pole(surface: &Surface, p: Point3<f64>) -> bool {
    match surface {
        Surface::Sphere(s) => {
            let d = p - s.center();
            d.dot(&s.x_dir()).hypot(d.dot(&s.y_dir())) <= 1.0e-12 * s.radius()
        }
        Surface::Cone(s) => (p - s.apex()).norm() <= 1.0e-10 * (1.0 + p.coords.norm()),
        Surface::Torus(s) => {
            let d = p - s.center();
            d.dot(&s.x_dir()).hypot(d.dot(&s.y_dir())) <= 1.0e-10 * (1.0 + p.coords.norm())
        }
        Surface::Revolution(s) => {
            let d = p - s.origin;
            let axial = d.dot(&s.dir);
            let radial = d - axial * s.dir;
            radial.norm() <= 1.0e-10 * (1.0 + p.coords.norm())
        }
        _ => false,
    }
}

/// The sign of `x` (+1 at zero).
fn sign(x: f64) -> f64 {
    if x < 0.0 { -1.0 } else { 1.0 }
}

/// Whether two directions are parallel in either sense.
fn parallel(a: &Vector3<f64>, b: &Vector3<f64>) -> bool {
    a.cross(b).norm_squared() <= ANGULAR * ANGULAR * a.norm_squared() * b.norm_squared()
}

/// The orthonormal `(x, y, axis)` frame of a carrier of revolution.
fn revolution_frame(surface: &Surface) -> Option<(Vector3<f64>, Vector3<f64>, Vector3<f64>)> {
    match surface {
        Surface::Cylinder(s) => Some((s.x_dir(), s.y_dir(), s.axis())),
        Surface::Cone(s) => Some((s.x_dir(), s.y_dir(), s.axis())),
        Surface::Sphere(s) => Some((s.x_dir(), s.y_dir(), s.z_dir())),
        Surface::Torus(s) => Some((s.x_dir(), s.y_dir(), s.z_dir())),
        _ => None,
    }
}

/// Unwraps `current` to the representative nearest `previous` along a
/// periodic axis.
fn unwrap(previous: f64, current: f64, period: f64) -> f64 {
    if period <= 0.0 {
        return current;
    }
    let mut value = current;
    while value - previous > 0.5 * period {
        value -= period;
    }
    while previous - value > 0.5 * period {
        value += period;
    }
    value
}

/// The straight image that passes `at_zero` (the image of the curve
/// point at parameter zero) and advances by `dir` per unit curve
/// parameter: a 2D line when the image keeps unit speed, a degree-one
/// spline over the curve range otherwise (a 2D line is arc-length
/// parameterized and would rescale the edge parameter).
fn straight_image(at_zero: Vector2<f64>, dir: Vector2<f64>, range: (f64, f64)) -> Option<Curve2> {
    let speed = dir.norm();
    if !speed.is_finite() || speed <= 1.0e-12 {
        return None;
    }
    if (speed - 1.0).abs() <= 1.0e-12 {
        return Line2::try_new(Point2::from(at_zero), dir)
            .ok()
            .map(Curve2::Line);
    }
    let pole = |t: f64| Vector4::new(at_zero.x + t * dir.x, at_zero.y + t * dir.y, 0.0, 1.0);
    BSplineCurve::try_new(
        1,
        vec![range.0, range.0, range.1, range.1],
        vec![pole(range.0), pole(range.1)],
    )
    .ok()
    .map(Curve2::Spline)
}

/// The image of a circle around the carrier's axis of revolution (an
/// iso-v line): the circle's point at parameter zero fixes the origin,
/// the product of the two frames' handedness fixes the direction.
fn parallel_circle_image(surface: &Surface, c: &Circle3, range: (f64, f64)) -> Option<Curve2> {
    let (x, y, _) = revolution_frame(surface)?;
    let (u0, v0) = point_to_uv(surface, c.point(0.0))?;
    let hand = c.x_dir().cross(&c.y_dir()).dot(&x.cross(&y));
    straight_image(Vector2::new(u0, v0), Vector2::new(sign(hand), 0.0), range)
}

/// The image of a circle whose plane holds the carrier's axis of
/// revolution and whose center lies on it (an iso-u line): a meridian.
/// Over the plane's `(radial, axial)` basis the circle point reads as
/// `(cos, sin)` of the parameter turned by a phase and taken with a
/// handedness, so the second parameter — the angle `atan2(axial, radial)`
/// — is affine in the circle parameter: the phase at zero, the
/// handedness as its slope.
fn meridian_circle_image(
    surface: &Surface,
    c: &Circle3,
    axial: &Vector3<f64>,
    range: (f64, f64),
) -> Option<Curve2> {
    let (x, y, _) = revolution_frame(surface)?;
    let in_plane = |v: &Vector3<f64>| v - v.dot(axial) * axial;
    let mut radial = in_plane(&c.x_dir());
    if radial.norm() <= 1.0e-12 {
        radial = in_plane(&c.y_dir());
    }
    if radial.norm() <= 1.0e-12 {
        return None;
    }
    let radial = radial.normalize();
    let (a_r, a_z) = (c.x_dir().dot(&radial), c.x_dir().dot(axial));
    let (b_r, b_z) = (c.y_dir().dot(&radial), c.y_dir().dot(axial));
    let hand = sign(a_r * b_z - a_z * b_r);
    let phase = ocad_math::deterministic::atan2(a_z, a_r);
    let u0 = ocad_math::deterministic::atan2(radial.dot(&y), radial.dot(&x)).rem_euclid(TAU);
    let mut image = straight_image(Vector2::new(u0, phase), Vector2::new(0.0, hand), range)?;
    if matches!(surface, Surface::Sphere(_)) {
        let mid_param = 0.5 * (range.0 + range.1);
        if let Ok(mid) = image.value(mid_param) {
            let k = (mid.y / TAU).round();
            if k != 0.0
                && let Some(moved) = translate_curve2(&image, 0.0, -k * TAU)
            {
                image = moved;
            }
        }
        let (_, _, v0, v1) = surface.uv_bounds();
        for t in [range.0, mid_param, range.1] {
            if let Ok(p) = image.value(t)
                && (p.y < v0 - 1.0e-9 || p.y > v1 + 1.0e-9)
            {
                return None;
            }
        }
    }
    Some(image)
}

/// A line on a plane: the orthogonal projection of both the anchor and
/// the direction onto the plane frame.
fn plane_line_image(pl: &Plane, l: &Line3, range: (f64, f64)) -> Option<Curve2> {
    let image = |p: Point3<f64>| {
        let d = p - pl.origin();
        Vector2::new(d.dot(&pl.u_dir()), d.dot(&pl.v_dir()))
    };
    let origin = image(l.origin());
    let dir = image(l.origin() + l.derivative()) - origin;
    straight_image(origin, dir, range)
}

/// The closed-form image where the reference's analytic table has one:
/// plane conics, lines along a cylinder axis or a cone generatrix, and
/// the circles whose image is an iso-line. `None` everywhere else.
fn closed_form_image(surface: &Surface, curve: &Curve3, range: (f64, f64)) -> Option<Curve2> {
    match (surface, curve) {
        (Surface::Plane(pl), Curve3::Line(l)) => plane_line_image(pl, l, range),
        (Surface::Plane(pl), Curve3::Circle(c)) => {
            if !parallel(&c.normal(), &pl.normal()) {
                return None;
            }
            let image = |v: Vector3<f64>| Vector2::new(v.dot(&pl.u_dir()), v.dot(&pl.v_dir()));
            let d = c.center() - pl.origin();
            Circle2::try_new(
                Point2::new(d.dot(&pl.u_dir()), d.dot(&pl.v_dir())),
                image(c.x_dir()),
                Some(image(c.y_dir())),
                c.radius(),
            )
            .ok()
            .map(Curve2::Circle)
        }
        (Surface::Plane(pl), Curve3::Ellipse(e)) => {
            if !parallel(&e.normal(), &pl.normal()) {
                return None;
            }
            let image = |v: Vector3<f64>| Vector2::new(v.dot(&pl.u_dir()), v.dot(&pl.v_dir()));
            let d = e.center() - pl.origin();
            Ellipse2::try_new(
                Point2::new(d.dot(&pl.u_dir()), d.dot(&pl.v_dir())),
                image(e.x_dir()),
                Some(image(e.y_dir())),
                e.major_radius(),
                e.minor_radius(),
            )
            .ok()
            .map(Curve2::Ellipse)
        }
        (Surface::Cylinder(cy), Curve3::Line(l)) if parallel(&l.derivative(), &cy.axis()) => {
            let (u0, v0) = point_to_uv(surface, l.origin())?;
            straight_image(
                Vector2::new(u0, v0),
                Vector2::new(0.0, l.derivative().dot(&cy.axis())),
                range,
            )
        }
        (Surface::Cone(co), Curve3::Line(l)) => {
            // The longitude is read off the apex, where there is none.
            let off = |t: f64| (l.point(t) - co.apex()).norm();
            let far = if off(range.0) > off(range.1) {
                range.0
            } else {
                range.1
            };
            let (u0, _) = point_to_uv(surface, l.point(far))?;
            let v0 = (l.origin() - co.apex()).dot(&co.axis());
            let (x, y, _) = revolution_frame(surface)?;
            let radial =
                ocad_math::deterministic::cos(u0) * x + ocad_math::deterministic::sin(u0) * y;
            let generatrix = co.axis() + co.semi_angle().tan() * radial;
            if !parallel(&l.derivative(), &generatrix) {
                return None;
            }
            straight_image(
                Vector2::new(u0, v0),
                Vector2::new(0.0, l.derivative().dot(&co.axis())),
                range,
            )
        }
        (Surface::Cylinder(_) | Surface::Cone(_), Curve3::Circle(c)) => {
            let (_, _, axis) = revolution_frame(surface)?;
            if !parallel(&c.normal(), &axis) {
                return None;
            }
            parallel_circle_image(surface, c, range)
        }
        (Surface::Sphere(sp), Curve3::Circle(c)) => {
            if (c.center() - sp.center()).norm() <= CONFUSION {
                // A great circle: the equator when its plane is normal to
                // the polar axis, a meridian when the plane holds the axis
                // (normal perpendicular to it); a tilted great circle has
                // no affine image.
                if parallel(&c.normal(), &sp.z_dir()) {
                    return parallel_circle_image(surface, c, range);
                }
                let normal_dot = c.normal().dot(&sp.z_dir());
                if normal_dot.abs() <= ANGULAR {
                    return meridian_circle_image(surface, c, &sp.z_dir(), range);
                }
                return None;
            }
            if !parallel(&c.normal(), &sp.z_dir()) {
                return None;
            }
            parallel_circle_image(surface, c, range)
        }
        (Surface::Torus(to), Curve3::Circle(c)) => {
            let offset = c.center() - to.center();
            let off_axis = offset - offset.dot(&to.z_dir()) * to.z_dir();
            if off_axis.norm() <= CONFUSION || parallel(&c.normal(), &to.z_dir()) {
                return parallel_circle_image(surface, c, range);
            }
            // A meridian: the center rides the center circle and the
            // plane holds both the axis and the center's radial line.
            let on_center_circle = (offset.norm() - to.major_radius()).abs() <= CONFUSION && {
                let radial = off_axis.normalize();
                parallel(&c.normal(), &to.z_dir().cross(&radial))
            };
            if !on_center_circle {
                return None;
            }
            meridian_circle_image(surface, c, &to.z_dir(), range)
        }
        _ => None,
    }
}

/// The fit target of a fitted image for an edge of tolerance
/// `edge_tolerance` (the reference's ladder): a tenth of a loose edge
/// tolerance capped at a thousand confusions, else the confusion floor.
pub fn fit_target(edge_tolerance: f64) -> f64 {
    if edge_tolerance >= 10.0 * CONFUSION {
        (0.1 * edge_tolerance).min(1.0e3 * CONFUSION)
    } else {
        CONFUSION
    }
}

/// The world point of a `(u, v)` pair, tolerating a parameter a
/// rounding step outside a finite domain.
fn surface_point_near(surface: &Surface, u: f64, v: f64) -> Option<Point3<f64>> {
    if let Ok(point) = surface.point(u, v) {
        return Some(point);
    }
    let (u0, u1, v0, v1) = surface.uv_bounds();
    let clamp = |value: f64, lo: f64, hi: f64| -> Option<f64> {
        if !(lo.is_finite() && hi.is_finite()) {
            return None;
        }
        let slack = 1.0e-9 * (1.0 + (hi - lo).abs());
        if value < lo - slack || value > hi + slack {
            return None;
        }
        Some(value.clamp(lo, hi))
    };
    surface.point(clamp(u, u0, u1)?, clamp(v, v0, v1)?).ok()
}

/// The parameter `step` of `count` even steps along a range. The last is the
/// range's own end: worked out, it can round past it, off a spline's domain.
pub fn parameter_at(range: (f64, f64), step: usize, count: usize) -> f64 {
    if step == count {
        range.1
    } else {
        range.0 + (range.1 - range.0) * step as f64 / count as f64
    }
}

/// The largest distance between the curve and the lifted image over
/// `count` uniform parameter steps; `None` where either carrier fails
/// to evaluate.
pub fn image_deviation(
    surface: &Surface,
    curve: &Curve3,
    range: (f64, f64),
    image: &Curve2,
    count: usize,
) -> Option<f64> {
    let mut worst = 0.0f64;
    for step in 0..=count {
        let t = parameter_at(range, step, count);
        let on_curve = curve.point(t).ok()?;
        let uv = image.value(t).ok()?;
        let on_surface = surface_point_near(surface, uv.x, uv.y)?;
        let gap = (on_surface - on_curve).norm();
        if !gap.is_finite() {
            return None;
        }
        worst = worst.max(gap);
    }
    Some(worst)
}

/// The inverse image at `count + 1` uniform parameters, unwrapped along
/// the periodic axes; a sample on a pole inherits the longitude of its
/// neighbour, since the pole carries none of its own.
fn sampled_image(
    surface: &Surface,
    curve: &Curve3,
    range: (f64, f64),
    count: usize,
) -> Option<Vec<Vector4<f64>>> {
    let (period_u, period_v) = surface_periods(surface);
    let mut out: Vec<Vector4<f64>> = Vec::with_capacity(count + 1);
    let mut previous: Option<(f64, f64)> = None;
    let mut leading_pole: Option<usize> = None;
    for step in 0..=count {
        let t = parameter_at(range, step, count);
        let p = curve.point(t).ok()?;
        let (raw_u, raw_v) = point_to_uv_seeded(surface, p, previous)?;
        let (mut u, v) = match previous {
            Some((pu, pv)) => (unwrap(pu, raw_u, period_u), unwrap(pv, raw_v, period_v)),
            None => (raw_u, raw_v),
        };
        if on_pole(surface, p) {
            match previous {
                Some((pu, _)) => u = pu,
                None => leading_pole = Some(step),
            }
        }
        previous = Some((u, v));
        out.push(Vector4::new(u, v, 0.0, 1.0));
    }
    if let Some(last_leading) = leading_pole
        && let Some(first_defined) = out.get(last_leading + 1)
    {
        let inherited = first_defined.x;
        for sample in &mut out[..=last_leading] {
            sample.x = inherited;
        }
    }
    Some(out)
}

/// The fitted image through uniform samples, refined along the sample
/// ladder until the lifted deviation meets `target` or stops improving.
fn fitted_image(
    surface: &Surface,
    curve: &Curve3,
    range: (f64, f64),
    target: f64,
) -> Option<CurveImage> {
    let mut samples = FIT_START_SAMPLES;
    let mut best: Option<CurveImage> = None;
    loop {
        let Some(points) = sampled_image(surface, curve, range, samples) else {
            return best;
        };
        let Ok(spline) = ocad_geom::interpolate::interpolate_curve(&points, range) else {
            return best;
        };
        let image = Curve2::Spline(spline);
        let Some(deviation) = image_deviation(surface, curve, range, &image, 2 * samples) else {
            return best;
        };
        let tolerance = deviation * DEVIATION_MARGIN;
        let improved = best.as_ref().is_none_or(|b| tolerance < b.tolerance);
        if improved {
            best = Some(CurveImage {
                curve: image,
                tolerance,
            });
        }
        if deviation <= target || !improved || samples >= FIT_MAX_SAMPLES {
            return best;
        }
        samples *= 2;
    }
}

/// Projects the curve onto the surface: the closed form when the table
/// has one and it meets `target`, the refined fit otherwise (and the
/// better of the two when the curve is not quite on the carrier).
/// `None` when the carrier has no inverse evaluation.
pub fn project_curve(
    surface: &Surface,
    curve: &Curve3,
    range: (f64, f64),
    target: f64,
) -> Option<CurveImage> {
    let closed = closed_form_image(surface, curve, range).and_then(|image| {
        image_deviation(surface, curve, range, &image, 64).map(|deviation| CurveImage {
            curve: image,
            tolerance: deviation * DEVIATION_MARGIN,
        })
    });
    if closed.as_ref().is_some_and(|c| c.tolerance <= target) {
        return closed;
    }
    let fitted = fitted_image(surface, curve, range, target);
    match (closed, fitted) {
        (Some(c), Some(f)) if f.tolerance < c.tolerance => Some(f),
        (Some(c), _) => Some(c),
        (None, f) => f,
    }
}

/// The image translated by `(du, dv)`; carriers that cannot move answer
/// `None`.
pub fn translate_curve2(image: &Curve2, du: f64, dv: f64) -> Option<Curve2> {
    let shift = Vector2::new(du, dv);
    match image {
        Curve2::Line(l) => Line2::try_new(l.origin() + shift, l.derivative())
            .ok()
            .map(Curve2::Line),
        Curve2::Circle(c) => {
            Circle2::try_new(c.center() + shift, c.x_dir(), Some(c.y_dir()), c.radius())
                .ok()
                .map(Curve2::Circle)
        }
        Curve2::Ellipse(e) => Ellipse2::try_new(
            e.center() + shift,
            e.x_dir(),
            Some(e.y_dir()),
            e.major_radius(),
            e.minor_radius(),
        )
        .ok()
        .map(Curve2::Ellipse),
        Curve2::Spline(s) => {
            let controls: Vec<Vector4<f64>> = s
                .controls()
                .iter()
                .map(|p| Vector4::new(p.x + du, p.y + dv, p.z, p.w))
                .collect();
            BSplineCurve::try_new(s.degree(), s.knots().to_vec(), controls)
                .ok()
                .map(Curve2::Spline)
        }
        _ => None,
    }
}

/// Shifts a periodic image by whole periods so that its midpoint
/// parameter lands inside the face's parameter window (the carrier's
/// natural window when the face carries none) — the placement fixed
/// before an image is attached. An image no single-period move can
/// place inside settles on the representative nearest the window center.
/// Non-periodic carriers and carriers that cannot move answer the image
/// unchanged.
pub fn adjust_to_window(
    surface: &Surface,
    image: &Curve2,
    range: (f64, f64),
    window: Option<(f64, f64, f64, f64)>,
) -> Curve2 {
    let (period_u, period_v) = surface_periods(surface);
    if period_u <= 0.0 && period_v <= 0.0 {
        return image.clone();
    }
    let Ok(mid) = image.value(0.5 * (range.0 + range.1)) else {
        return image.clone();
    };
    let (u0, u1, v0, v1) = window.unwrap_or_else(|| surface.uv_bounds());
    let shift = |value: f64, lo: f64, hi: f64, period: f64| -> f64 {
        if period <= 0.0 {
            return 0.0;
        }
        for k in [0.0, -1.0, 1.0, -2.0, 2.0] {
            let moved = value + k * period;
            if moved >= lo && moved <= hi {
                return k * period;
            }
        }
        let center = if lo.is_finite() && hi.is_finite() {
            0.5 * (lo + hi)
        } else {
            0.0
        };
        -((value - center) / period).round() * period
    };
    let du = shift(mid.x, u0, u1, period_u);
    let dv = shift(mid.y, v0, v1, period_v);
    if du == 0.0 && dv == 0.0 {
        return image.clone();
    }
    translate_curve2(image, du, dv).unwrap_or_else(|| image.clone())
}

/// The points between the samples of a boundary curve where either surface
/// parameter turns back, found from the samples `(t, uv)` in curve order.
///
/// The samples alone put a curved boundary's extent short by the curve's sag
/// between them; whatever is clipped or clamped to that window stops short of
/// the boundary. `periods` are the surface's, zero where it has none.
pub fn boundary_turns(
    samples: &[(f64, (f64, f64))],
    periods: (f64, f64),
    mut uv_at: impl FnMut(f64, (f64, f64)) -> Option<(f64, f64)>,
) -> Vec<(f64, f64)> {
    const GOLDEN: f64 = 0.618_033_988_749_894_9;
    let mut turns = Vec::new();
    let last = samples.len().saturating_sub(1);
    for axis in 0..2 {
        let coordinate = |uv: (f64, f64)| if axis == 0 { uv.0 } else { uv.1 };
        let period = if axis == 0 { periods.0 } else { periods.1 };
        let jump = if period > 0.0 {
            0.5 * period
        } else {
            f64::INFINITY
        };
        for sign in [1.0f64, -1.0] {
            for i in 0..samples.len() {
                let (t, uv) = samples[i];
                let height = sign * coordinate(uv);
                let (before, after) = (i.saturating_sub(1), (i + 1).min(last));
                let neighbours = [before, after].map(|j| sign * coordinate(samples[j].1));
                // Higher than a neighbour, lower than none; a jump is a
                // periodic seam, not a turn.
                if neighbours.iter().any(|&n| n > height || height - n > jump)
                    || neighbours.iter().all(|&n| height - n <= 1.0e-12)
                {
                    continue;
                }
                let (mut lo, mut hi) = (samples[before].0, samples[after].0);
                // A curve that already falls away from its end turns nowhere.
                if before == i || after == i {
                    let probe = t + 1.0e-3 * if before == i { hi - lo } else { lo - hi };
                    if uv_at(probe, uv).is_none_or(|p| sign * coordinate(p) <= height) {
                        continue;
                    }
                }
                let mut best = uv;
                let mut climb = |t: f64| -> f64 {
                    let Some(uv) = uv_at(t, best) else {
                        return f64::NEG_INFINITY;
                    };
                    let value = sign * coordinate(uv);
                    if value > sign * coordinate(best) && value - height < jump {
                        best = uv;
                    }
                    value
                };
                let mut x1 = hi - GOLDEN * (hi - lo);
                let mut x2 = lo + GOLDEN * (hi - lo);
                let (mut f1, mut f2) = (climb(x1), climb(x2));
                for _ in 0..32 {
                    if f1 > f2 {
                        (hi, x2, f2) = (x2, x1, f1);
                        x1 = hi - GOLDEN * (hi - lo);
                        f1 = climb(x1);
                    } else {
                        (lo, x1, f1) = (x1, x2, f2);
                        x2 = lo + GOLDEN * (hi - lo);
                        f2 = climb(x2);
                    }
                }
                turns.push(best);
            }
        }
    }
    turns
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use ocad_geom::{Circle3, Cone, Sphere, Torus};

    const TIGHT: f64 = 1.0e-9;

    fn frame() -> (Vector3<f64>, Vector3<f64>, Vector3<f64>) {
        (
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
        )
    }

    fn circle(center: Point3<f64>, x: Vector3<f64>, y: Vector3<f64>, radius: f64) -> Curve3 {
        Curve3::Circle(Circle3::try_new(center, x, y, radius).unwrap())
    }

    fn assert_lifted(surface: &Surface, curve: &Curve3, range: (f64, f64), image: &CurveImage) {
        let deviation = image_deviation(surface, curve, range, &image.curve, 200).unwrap();
        assert!(
            deviation <= TIGHT,
            "lifted deviation {deviation:e} over {image:?}"
        );
    }

    #[test]
    fn line_on_plane_is_a_line_image() {
        let (_, y, z) = frame();
        let plane = Surface::Plane(Plane::try_new(Point3::new(1.0, 2.0, 3.0), y, z).unwrap());
        let line = Curve3::Line(
            Line3::try_new(
                Point3::new(1.0, 5.0, 4.0),
                Vector3::new(0.0, 3.0, 4.0).normalize(),
            )
            .unwrap(),
        );
        let image = project_curve(&plane, &line, (-1.0, 2.0), TIGHT).unwrap();
        assert!(matches!(image.curve, Curve2::Line(_)));
        assert_lifted(&plane, &line, (-1.0, 2.0), &image);
    }

    #[test]
    fn circle_on_plane_is_a_circle_image() {
        let (x, y, _) = frame();
        let plane = Surface::Plane(Plane::try_new(Point3::origin(), x, y).unwrap());
        let c = circle(Point3::new(1.0, 1.0, 0.0), x, y, 2.0);
        let image = project_curve(&plane, &c, (0.2, 2.0), TIGHT).unwrap();
        assert!(matches!(image.curve, Curve2::Circle(_)));
        assert_lifted(&plane, &c, (0.2, 2.0), &image);
    }

    #[test]
    fn axial_line_on_cylinder_is_a_meridian_image() {
        let (x, y, z) = frame();
        let cylinder = Surface::Cylinder(
            ocad_geom::Cylinder::try_new(Point3::origin(), z, x, y, 2.0).unwrap(),
        );
        let line = Curve3::Line(Line3::try_new(Point3::new(0.0, 2.0, -1.0), -z).unwrap());
        let image = project_curve(&cylinder, &line, (0.0, 3.0), TIGHT).unwrap();
        let Curve2::Line(l2) = &image.curve else {
            panic!("expected a line image, got {:?}", image.curve);
        };
        assert!((l2.origin().x - std::f64::consts::FRAC_PI_2).abs() < 1.0e-12);
        assert!((l2.origin().y + 1.0).abs() < 1.0e-12);
        assert_lifted(&cylinder, &line, (0.0, 3.0), &image);
    }

    #[test]
    fn ring_on_cylinder_is_a_parallel_image() {
        let (x, y, z) = frame();
        let cylinder = Surface::Cylinder(
            ocad_geom::Cylinder::try_new(Point3::origin(), z, x, y, 2.0).unwrap(),
        );
        // Clockwise ring (the frame handedness product flips the image direction).
        let c = circle(Point3::new(0.0, 0.0, 4.0), y, x, 2.0);
        let image = project_curve(&cylinder, &c, (0.5, 2.5), TIGHT).unwrap();
        let Curve2::Line(l2) = &image.curve else {
            panic!("expected a line image, got {:?}", image.curve);
        };
        assert!((l2.origin().y - 4.0).abs() < 1.0e-12);
        assert!((l2.derivative().x + 1.0).abs() < 1.0e-12);
        assert_lifted(&cylinder, &c, (0.5, 2.5), &image);
    }

    #[test]
    fn cone_generatrix_keeps_the_edge_parameter() {
        let (x, y, z) = frame();
        let cone = Surface::Cone(
            Cone::try_new(Point3::origin(), z, x, y, std::f64::consts::FRAC_PI_4).unwrap(),
        );
        let generatrix = (z + x).normalize();
        let line = Curve3::Line(Line3::try_new(Point3::origin(), generatrix).unwrap());
        let range = (1.0, 4.0);
        let image = project_curve(&cone, &line, range, TIGHT).unwrap();
        assert!(
            matches!(image.curve, Curve2::Spline(_)),
            "a non-unit image speed must not rescale the parameter"
        );
        let uv = image.curve.value(2.0 * 2.0f64.sqrt()).unwrap();
        assert!((uv.y - 2.0).abs() < 1.0e-12, "image {uv:?}");
        assert_lifted(&cone, &line, range, &image);
    }

    #[test]
    fn sphere_meridian_and_latitude_are_line_images() {
        let (x, y, z) = frame();
        let sphere = Surface::Sphere(Sphere::try_new(Point3::origin(), x, y, z, 5.0).unwrap());
        // Meridian starting at the pole: the x direction is axial.
        let meridian = circle(Point3::origin(), z, y, 5.0);
        let range = (0.0, std::f64::consts::PI);
        let image = project_curve(&sphere, &meridian, range, TIGHT).unwrap();
        assert!(matches!(image.curve, Curve2::Line(_)));
        let uv = image.curve.value(std::f64::consts::FRAC_PI_2).unwrap();
        assert!(
            (uv.x - std::f64::consts::FRAC_PI_2).abs() < 1.0e-12,
            "{uv:?}"
        );
        assert!((uv.y).abs() < 1.0e-12, "{uv:?}");
        assert_lifted(&sphere, &meridian, range, &image);

        let latitude = circle(Point3::new(0.0, 0.0, 3.0), x, y, 4.0);
        let range = (0.0, 4.0);
        let image = project_curve(&sphere, &latitude, range, TIGHT).unwrap();
        assert!(matches!(image.curve, Curve2::Line(_)));
        let uv = image.curve.value(1.0).unwrap();
        assert!((uv.x - 1.0).abs() < 1.0e-12 && (uv.y - 0.6435011087932844).abs() < 1.0e-12);
        assert_lifted(&sphere, &latitude, range, &image);

        let equator = circle(Point3::origin(), x, y, 5.0);
        let image = project_curve(&sphere, &equator, (0.3, 2.0), TIGHT).unwrap();
        assert!(matches!(image.curve, Curve2::Line(_)));
        let uv = image.curve.value(0.7).unwrap();
        assert!(
            (uv.x - 0.7).abs() < 1.0e-12 && uv.y.abs() < 1.0e-12,
            "{uv:?}"
        );
        assert_lifted(&sphere, &equator, (0.3, 2.0), &image);
    }

    #[test]
    fn tilted_great_circle_fits_a_spline_image() {
        let (x, y, z) = frame();
        let sphere = Surface::Sphere(Sphere::try_new(Point3::origin(), x, y, z, 5.0).unwrap());
        // Through the equator point at longitude zero, neither a meridian
        // nor a latitude: the image is a smooth non-affine curve.
        let tilted = circle(Point3::origin(), x, (y + z).normalize(), 5.0);
        let range = (0.0, std::f64::consts::PI);
        let image = project_curve(&sphere, &tilted, range, TIGHT).unwrap();
        assert!(matches!(image.curve, Curve2::Spline(_)));
        assert!(image.tolerance <= TIGHT, "tolerance {}", image.tolerance);
        assert_lifted(&sphere, &tilted, range, &image);
    }

    #[test]
    fn torus_circles_take_the_iso_line_images() {
        let (x, y, z) = frame();
        let torus = Surface::Torus(Torus::try_new(Point3::origin(), x, y, z, 10.0, 2.0).unwrap());
        // Around the axis, on the outside of the tube.
        let around = circle(Point3::origin(), x, y, 12.0);
        let image = project_curve(&torus, &around, (0.0, 1.0), TIGHT).unwrap();
        assert!(matches!(image.curve, Curve2::Line(_)));
        assert_lifted(&torus, &around, (0.0, 1.0), &image);

        // A meridian through the tube, centered on the center circle.
        let center = Point3::new(10.0, 0.0, 0.0);
        let cross = circle(center, x, z, 2.0);
        let range = (0.0, std::f64::consts::PI);
        let image = project_curve(&torus, &cross, range, TIGHT).unwrap();
        assert!(matches!(image.curve, Curve2::Line(_)));
        assert_lifted(&torus, &cross, range, &image);
    }

    #[test]
    fn fit_target_follows_the_ladder() {
        assert_eq!(fit_target(1.0e-7), 1.0e-7);
        assert!((fit_target(6.0e-7) - 1.0e-7).abs() < 1.0e-15);
        assert!((fit_target(1.0e-5) - 1.0e-6).abs() < 1.0e-15);
        assert!((fit_target(1.0) - 1.0e-4).abs() < 1.0e-15);
    }

    #[test]
    fn adjust_to_window_moves_a_periodic_image_into_the_window() {
        let (x, y, z) = frame();
        let sphere = Surface::Sphere(Sphere::try_new(Point3::origin(), x, y, z, 5.0).unwrap());
        // Heading south-east from the equator point at longitude zero:
        // the longitude runs down through the seam.
        let seam = circle(Point3::origin(), x, (z - y).normalize(), 5.0);
        let range = (-0.14, 0.72);
        let image = project_curve(&sphere, &seam, range, 1.0e-8).unwrap();
        let raw = image.curve.value(0.0).unwrap();
        assert!(raw.x.abs() < 1.0e-9 && raw.y.abs() < 1.0e-9, "{raw:?}");
        assert!(image.curve.value(-0.1).unwrap().x > 0.0);
        assert!(
            image.curve.value(0.3).unwrap().x < 0.0,
            "crosses the seam downward"
        );

        let natural = adjust_to_window(&sphere, &image.curve, range, None);
        let longitude = |t: f64| (-(t.sin()) / std::f64::consts::SQRT_2).atan2(t.cos());
        let mid = natural.value(0.29).unwrap();
        assert!(
            (mid.x - (std::f64::consts::TAU + longitude(0.29))).abs() < 1.0e-6,
            "the canonical window takes the lifted copy: {mid:?}"
        );
        let end = natural.value(0.72).unwrap();
        assert!((end.x - (std::f64::consts::TAU + longitude(0.72))).abs() < 1.0e-6);
        let start = natural.value(-0.14).unwrap();
        assert!(start.x > std::f64::consts::TAU, "{start:?}");

        // An explicit window holding the raw band leaves it in place.
        let kept = adjust_to_window(
            &sphere,
            &image.curve,
            range,
            Some((-std::f64::consts::TAU, 0.0, -1.0, 1.0)),
        );
        assert_eq!(kept, image.curve);
    }

    #[test]
    fn boundary_turns_reach_the_extremes_between_samples() {
        // An arc whose top and right-hand turn fall between its samples.
        let at = |t: f64| (30.0 * (t - 0.1).cos(), 20.0 * (t - 0.1).sin());
        let samples: Vec<_> = (0..=8)
            .map(|k| f64::from(k) * 0.35)
            .map(|t| (t, at(t)))
            .collect();
        let turns = boundary_turns(&samples, (0.0, 0.0), |t, _| Some(at(t)));
        let most = |f: fn(&(f64, f64)) -> f64| turns.iter().map(f).fold(f64::MIN, f64::max);
        assert!((most(|p| p.0) - 30.0).abs() < 1.0e-12, "{turns:?}");
        assert!((most(|p| p.1) - 20.0).abs() < 1.0e-12, "{turns:?}");
        // A straight run turns nowhere.
        let line: Vec<_> = (0..=8).map(f64::from).map(|t| (t, (t, -t))).collect();
        assert!(boundary_turns(&line, (0.0, 0.0), |t, _| Some((t, -t))).is_empty());
    }
}
