//! The surfaces of elliptic cylinders and of spheroids, whole: a face on part
//! of one runs on round the rest of it when a gap beside it is closed.

use nalgebra::{DMatrix, DVector, Point2, Point3, Vector2, Vector3};
use ocad_brep::{Body, Curve3, ExtrusionSurface, RevolutionSurface, Surface};
use ocad_geom::convert_curve::{ellipse_arc_to_bspline, ellipse_to_bspline};
use ocad_geom::{Circle2, Curve2, Ellipse3, Line2, Plane, TrimmedCurve2};
use ocad_math::Tolerances;

use crate::delete::{Made, unsupported};
use crate::operations::{ExtrudeOptions, Profile};

/// How far off the conic, over its size, the points it is read from may lie.
const FIT: f64 = 1.0e-10;

/// An extruded or turned surface with its generator, part of an ellipse,
/// made the whole ellipse. An extruded one's is square to its direction, a
/// turned one's has its first axis square to the axis it is turned about.
/// `None` for any other surface.
pub(crate) fn whole(surface: &Surface) -> Option<Surface> {
    const PLACES: usize = 32;
    let places = |curve: &Curve3, (from, to): (f64, f64)| {
        (0..PLACES)
            .map(|k| {
                let s = (k as f64 + 0.5) / PLACES as f64;
                curve.point(from + (to - from) * s).ok()
            })
            .collect::<Option<Vec<_>>>()
    };
    match surface {
        Surface::Extrusion(s) => {
            let points = places(&s.basis, s.u_domain())?;
            let origin = points[0];
            let x = square_to(s.dir)?;
            let y = s.dir.cross(&x);
            let flat = |p: &Point3<f64>| Vector2::new((p - origin).dot(&x), (p - origin).dot(&y));
            let flat: Vec<_> = points.iter().map(flat).collect();
            let (center, major, radii) = ellipse(&flat)?;
            let major = x * major.x + y * major.y;
            let center = origin + x * center.x + y * center.y;
            let ellipse =
                Ellipse3::try_new(center, major, s.dir.cross(&major), radii[0], radii[1]).ok()?;
            let whole = ExtrusionSurface::try_new(Curve3::Ellipse(ellipse), s.dir).ok()?;
            Some(Surface::Extrusion(whole))
        }
        Surface::Revolution(s) => {
            let points = places(&s.basis, s.v_domain())?;
            let seen = |p: &Point3<f64>| {
                let v = p - s.origin;
                let along = v.dot(&s.dir);
                Vector2::new((v - s.dir * along).norm(), along)
            };
            let seen: Vec<_> = points.iter().map(seen).collect();
            let (up, radii) = spheroid(&seen)?;
            let out = points.iter().find_map(|p| {
                let v = p - s.origin;
                (v - s.dir * v.dot(&s.dir)).try_normalize(1.0e-9)
            })?;
            let ellipse =
                Ellipse3::try_new(s.origin + s.dir * up, out, s.dir, radii[0], radii[1]).ok()?;
            let whole =
                RevolutionSurface::try_new(Curve3::Ellipse(ellipse), s.origin, s.dir).ok()?;
            Some(Surface::Revolution(whole))
        }
        _ => None,
    }
}

/// The signed distance of `p`, to first order, from a surface [`whole`] made,
/// positive outside it.
pub(crate) fn height(surface: &Surface, p: Point3<f64>) -> Option<f64> {
    let (ellipse, place) = match surface {
        Surface::Extrusion(s) => {
            let Curve3::Ellipse(ellipse) = &s.basis else {
                return None;
            };
            let v = p - ellipse.center();
            let place = Vector2::new(v.dot(&ellipse.x_dir()), v.dot(&ellipse.y_dir()));
            (ellipse, place)
        }
        Surface::Revolution(s) => {
            let Curve3::Ellipse(ellipse) = &s.basis else {
                return None;
            };
            let v = p - ellipse.center();
            let along = v.dot(&s.dir);
            (ellipse, Vector2::new((v - s.dir * along).norm(), along))
        }
        _ => return None,
    };
    let scaled = Vector2::new(
        place.x / ellipse.major_radius(),
        place.y / ellipse.minor_radius(),
    );
    let slope = Vector2::new(
        scaled.x / ellipse.major_radius(),
        scaled.y / ellipse.minor_radius(),
    );
    let least = ellipse.major_radius().min(ellipse.minor_radius());
    // The slope dies out at the centre.
    let slope = slope.norm().max(0.5 / least);
    Some((scaled.norm_squared() - 1.0) / (2.0 * slope))
}

/// The solid inside a surface [`whole`] made, `reach` either way from
/// `middle` where it has no end of its own.
pub(crate) fn inside(
    surface: &Surface,
    middle: Point3<f64>,
    reach: f64,
    t: &Tolerances,
) -> Made<Body> {
    let refused = || unsupported("no tool can be built");
    match surface {
        Surface::Extrusion(s) => {
            let Curve3::Ellipse(e) = &s.basis else {
                return Err(refused());
            };
            let foot = e.center() + s.dir * ((middle - e.center()).dot(&s.dir) - reach);
            let sketch = Plane::try_new(foot, e.x_dir(), e.y_dir()).map_err(|_| refused())?;
            let (x, y) = (Vector3::x(), Vector3::y());
            let flat =
                Ellipse3::try_new(Point3::origin(), x, y, e.major_radius(), e.minor_radius());
            let outline = flat
                .and_then(|flat| ellipse_to_bspline(&flat))
                .map_err(|_| refused())?;
            let profile = Profile::new(sketch, vec![vec![Curve2::Spline(outline)]]);
            crate::extrude(&profile, s.dir, 2.0 * reach, &ExtrudeOptions::default(), t)
        }
        Surface::Revolution(s) => {
            let Curve3::Ellipse(e) = &s.basis else {
                return Err(refused());
            };
            let sketch = Plane::try_new(e.center(), e.x_dir(), s.dir).map_err(|_| refused())?;
            let (out, up) = (e.major_radius(), e.minor_radius());
            let quarter = std::f64::consts::FRAC_PI_2;
            // As a circle where it is one, for the turned face to be a sphere.
            let half = if (out - up).abs() <= t.linear {
                Circle2::try_new(Point2::origin(), Vector2::x(), None, out)
                    .map(|circle| part(Curve2::Circle(circle), -quarter, quarter))
            } else {
                Ellipse3::try_new(Point3::origin(), Vector3::x(), Vector3::y(), out, up)
                    .and_then(|flat| ellipse_arc_to_bspline(&flat, -quarter, quarter))
                    .map(Curve2::Spline)
            };
            let half = half.map_err(|_| refused())?;
            let axis = Line2::try_new(Point2::new(0.0, up), -Vector2::y());
            let axis = part(Curve2::Line(axis.map_err(|_| refused())?), 0.0, 2.0 * up);
            let profile = Profile::new(sketch, vec![vec![half, axis]]);
            crate::revolve(&profile, e.center(), s.dir, std::f64::consts::TAU, t)
        }
        _ => Err(refused()),
    }
}

fn part(basis: Curve2, u1: f64, u2: f64) -> Curve2 {
    Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis,
        u1,
        u2,
        sense: true,
    }))
}

fn square_to(dir: Vector3<f64>) -> Option<Vector3<f64>> {
    let least = [Vector3::x(), Vector3::y(), Vector3::z()]
        .into_iter()
        .min_by(|a, b| a.dot(&dir).abs().total_cmp(&b.dot(&dir).abs()))?;
    (least - dir * least.dot(&dir)).try_normalize(1.0e-9)
}

/// The least squares answer to `row(p) · x = value(p)` over the points, if it
/// holds at each of them.
fn solved<const N: usize>(
    points: &[Vector2<f64>],
    row: impl Fn(Vector2<f64>) -> ([f64; N], f64),
) -> Option<[f64; N]> {
    let rows: Vec<_> = points.iter().map(|&p| row(p)).collect();
    let matrix = DMatrix::from_fn(rows.len(), N, |i, j| rows[i].0[j]);
    let values = DVector::from_fn(rows.len(), |i, _| rows[i].1);
    let svd = matrix.clone().svd(true, true);
    if svd.singular_values.min() <= 1.0e-9 * svd.singular_values.max() {
        return None;
    }
    let answer = svd.solve(&values, 0.0).ok()?;
    ((matrix * &answer - values).amax() <= FIT).then(|| std::array::from_fn(|k| answer[k]))
}

/// Centre, first axis and radii of the ellipse the points lie on.
fn ellipse(points: &[Vector2<f64>]) -> Option<(Vector2<f64>, Vector2<f64>, [f64; 2])> {
    let middle = points.iter().sum::<Vector2<f64>>() / points.len() as f64;
    let size = points
        .iter()
        .map(|p| (p - middle).norm())
        .fold(0.0, f64::max);
    let scaled: Vec<_> = points.iter().map(|p| (p - middle) / size).collect();
    let [xy, yy, x, y, one] = solved(&scaled, |p| {
        ([p.x * p.y, p.y * p.y, p.x, p.y, 1.0], -p.x * p.x)
    })?;
    let det = yy - 0.25 * xy * xy;
    if det <= 1.0e-9 {
        return None;
    }
    let center = Vector2::new(
        (0.25 * xy * y - 0.5 * yy * x) / det,
        (0.25 * xy * x - 0.5 * y) / det,
    );
    let rest = -(one + 0.5 * (x * center.x + y * center.y));
    let form = nalgebra::Matrix2::new(1.0, 0.5 * xy, 0.5 * xy, yy).symmetric_eigen();
    let radius = |k: usize| (rest / form.eigenvalues[k]).sqrt() * size;
    let long = usize::from(form.eigenvalues[1] < form.eigenvalues[0]);
    let radii = [radius(long), radius(1 - long)];
    let major = form.eigenvectors.column(long).into_owned();
    radii.iter().all(|r| r.is_finite() && *r > 0.0).then_some((
        middle + center * size,
        major,
        radii,
    ))
}

/// Height of the centre and the radii, across and along, of the ellipse about
/// the axis that points given by distance from it and height lie on.
fn spheroid(points: &[Vector2<f64>]) -> Option<(f64, [f64; 2])> {
    let middle = points.iter().map(|p| p.y).sum::<f64>() / points.len() as f64;
    let size = points
        .iter()
        .map(|p| p.x.abs().max((p.y - middle).abs()))
        .fold(0.0, f64::max);
    let scaled: Vec<_> = points
        .iter()
        .map(|p| Vector2::new(p.x, p.y - middle) / size)
        .collect();
    let [yy, y, one] = solved(&scaled, |p| ([p.y * p.y, p.y, 1.0], -p.x * p.x))?;
    if yy <= 1.0e-9 {
        return None;
    }
    let up = -0.5 * y / yy;
    let across = (yy * up * up - one).sqrt();
    let radii = [across * size, across / yy.sqrt() * size];
    radii
        .iter()
        .all(|r| r.is_finite() && *r > 0.0)
        .then_some((middle + up * size, radii))
}
