//! Brings a fitted section onto the two surfaces it is the meeting of.

use nalgebra::{Matrix4, Point3, Vector3, Vector4};
use ocad_brep::Surface;
use ocad_geom::BSplineCurve;
use ocad_geom::interpolate::interpolate_curve_held;
use ocad_kernel::precision::LINEAR;

use crate::domain::surface_to_uv;

/// How far off its surfaces a fit may be. At half the tolerance at the
/// quarters of every span, a cubic is within it all along.
const WITHIN: f64 = 0.5 * LINEAR;
/// A span this far off is cut along with a failing neighbour: cutting only
/// the worst leaves uneven spacing, which moves the error beside it.
const NEARLY: f64 = 0.125 * LINEAR;
const ROUNDS: usize = 16;
const MOST_POINTS: usize = 8192;
/// The least sine between two surfaces whose normals give the way their
/// meeting runs.
const CROSSING: f64 = 1.0e-3;

/// The sine about which a section may be near a place where the surfaces
/// touch.
const NEARLY_TOUCHING: f64 = 0.1;

type Seeds = [(f64, f64); 2];

/// A point on both surfaces.
#[derive(Clone, Copy)]
struct Meeting {
    point: Point3<f64>,
    at: Seeds,
    normals: [Vector3<f64>; 2],
}

impl Meeting {
    /// How far `from`, beside this meeting, is off the farther surface.
    fn off(&self, from: Point3<f64>) -> f64 {
        let step = self.point - from;
        self.normals
            .iter()
            .map(|normal| normal.dot(&step).abs())
            .fold(0.0, f64::max)
    }

    /// The sine between the surfaces.
    fn sine(&self) -> f64 {
        self.normals[0].cross(&self.normals[1]).norm()
    }

    fn heading(&self, way: Vector3<f64>) -> Option<Vector3<f64>> {
        let along = self.normals[0].cross(&self.normals[1]);
        let sine = along.norm();
        (sine > CROSSING).then(|| along / sine * along.dot(&way).signum())
    }
}

/// The meeting of both surfaces in the plane through `from` across `way`,
/// by Newton steps in the parameters of both from `seeds`.
fn meet(
    surfaces: [&Surface; 2],
    from: Point3<f64>,
    way: Vector3<f64>,
    mut seeds: Seeds,
) -> Option<Meeting> {
    let way = way.try_normalize(0.0)?;
    let rounding = 1.0e-14 * (1.0 + from.coords.norm());
    for _ in 0..12 {
        let [(u0, v0), (u1, v1)] = seeds;
        let (p, pu, pv) = surfaces[0].point_and_derivatives_extended(u0, v0).ok()?;
        let (q, qu, qv) = surfaces[1].point_and_derivatives_extended(u1, v1).ok()?;
        let apart = p - q;
        let middle = nalgebra::center(&p, &q);
        let ahead = way.dot(&(middle - from));
        if apart.norm() <= 1.0e-3 * LINEAR + rounding && ahead.abs() <= 1.0e-3 * LINEAR + rounding {
            let normals = [
                pu.cross(&pv).try_normalize(f64::MIN_POSITIVE)?,
                qu.cross(&qv).try_normalize(f64::MIN_POSITIVE)?,
            ];
            return Some(Meeting {
                point: middle,
                at: seeds,
                normals,
            });
        }
        let column = |d: Vector3<f64>, sign: f64| {
            Vector4::new(sign * d.x, sign * d.y, sign * d.z, 0.5 * way.dot(&d))
        };
        let slopes = Matrix4::from_columns(&[
            column(pu, 1.0),
            column(pv, 1.0),
            column(qu, -1.0),
            column(qv, -1.0),
        ]);
        let step = slopes
            .lu()
            .solve(&Vector4::new(apart.x, apart.y, apart.z, ahead))?;
        if !step.iter().all(|x| x.is_finite()) {
            return None;
        }
        seeds = [(u0 - step.x, v0 - step.y), (u1 - step.z, v1 - step.w)];
    }
    None
}

/// [`meet`] near `from`, from the neighbour's parameters or else its own.
fn meet_near(
    surfaces: [&Surface; 2],
    from: Point3<f64>,
    way: Vector3<f64>,
    beside: Option<Seeds>,
    reach: f64,
) -> Option<Meeting> {
    let near = |seeds| {
        meet(surfaces, from, way, seeds).filter(|found| (found.point - from).norm() <= reach)
    };
    beside.and_then(near).or_else(|| {
        near([
            surface_to_uv(surfaces[0], from).ok()?,
            surface_to_uv(surfaces[1], from).ok()?,
        ])
    })
}

/// The parameters of the point of `surface` nearest `point`, which lies
/// beside it, from `seed`.
fn foot(surface: &Surface, point: Point3<f64>, seed: (f64, f64)) -> Option<(f64, f64)> {
    let (mut u, mut v) = seed;
    for _ in 0..12 {
        let (at, du, dv) = surface.point_and_derivatives_extended(u, v).ok()?;
        let gap = point - at;
        let (uu, uv, vv) = (du.dot(&du), du.dot(&dv), dv.dot(&dv));
        let det = uu * vv - uv * uv;
        if det <= 1.0e-18 * uu * vv {
            return None;
        }
        let (x, y) = (gap.dot(&du), gap.dot(&dv));
        let (su, sv) = ((vv * x - uv * y) / det, (uu * y - uv * x) / det);
        (u, v) = (u + su, v + sv);
        if (du * su + dv * sv).norm() <= 1.0e-3 * LINEAR {
            break;
        }
    }
    Some((u, v))
}

/// Where the surfaces touch near `from`: the point of the first at which
/// its normal is the second's, by Newton steps in its parameters. Two
/// passes of the section cross there. `None` where they stand apart.
fn touching(surfaces: [&Surface; 2], from: &Meeting, reach: f64) -> Option<Point3<f64>> {
    let [(mut u, mut v), mut beside] = from.at;
    // How far the second's normal tilts out of the first's, along each of
    // the first's parameters, with the speed along each.
    let tilt = |u: f64, v: f64, beside: (f64, f64)| {
        let (at, du, dv) = surfaces[0].point_and_derivatives_extended(u, v).ok()?;
        let (lu, lv) = (du.norm(), dv.norm());
        if lu <= f64::EPSILON || lv <= f64::EPSILON {
            return None;
        }
        let there = foot(surfaces[1], at, beside)?;
        let (_, qu, qv) = surfaces[1]
            .point_and_derivatives_extended(there.0, there.1)
            .ok()?;
        let normal = qu.cross(&qv).try_normalize(f64::MIN_POSITIVE)?;
        Some((
            nalgebra::Vector2::new(du.dot(&normal) / lu, dv.dot(&normal) / lv),
            (lu, lv),
            at,
            there,
        ))
    };
    for _ in 0..24 {
        let (off, (lu, lv), at, there) = tilt(u, v, beside)?;
        beside = there;
        if (at - from.point).norm() > reach {
            return None;
        }
        if off.amax() <= 1.0e-12 {
            let (other, ..) = surfaces[1]
                .point_and_derivatives_extended(there.0, there.1)
                .ok()?;
            return ((other - at).norm() <= WITHIN).then(|| nalgebra::center(&at, &other));
        }
        // Steps of a micrometre: the normals turn measurably.
        let (su, sv) = (1.0e-6 / lu, 1.0e-6 / lv);
        let along_u = (tilt(u + su, v, beside)?.0 - off) / su;
        let along_v = (tilt(u, v + sv, beside)?.0 - off) / sv;
        let step = nalgebra::Matrix2::from_columns(&[along_u, along_v])
            .lu()
            .solve(&off)?;
        if !step.iter().all(|x| x.is_finite()) {
            return None;
        }
        if (step.x * lu).abs().max((step.y * lv).abs()) <= 1.0e-12 * (1.0 + at.coords.norm()) {
            let (other, ..) = surfaces[1]
                .point_and_derivatives_extended(there.0, there.1)
                .ok()?;
            return ((other - at).norm() <= WITHIN).then(|| nalgebra::center(&at, &other));
        }
        (u, v) = (u - step.x, v - step.y);
    }
    None
}

/// `fit`, a section of `first` and `second` interpolated through points
/// near both, fitted again through points on both, and through more of them
/// where it still leaves either by more than the tolerance allows. `None`
/// where it holds as it is, or cannot be brought nearer.
pub(crate) fn seated(
    fit: &BSplineCurve,
    first: &Surface,
    second: &Surface,
) -> Option<BSplineCurve> {
    let surfaces = [first, second];
    let (mut params, _) = fit.knots_mults();
    if fit.degree() != 3 || params.len() < 4 {
        return None;
    }
    let ends = fit.domain();
    let closed = (fit.point(ends.0).ok()? - fit.point(ends.1).ok()?).norm() <= LINEAR;
    let length = ends.1 - ends.0;
    // A node moves far less than to another branch.
    let reach = |from: f64, to: f64| (0.5 * (to - from)).min(1.0e-3 * length).max(10.0 * LINEAR);
    let measure = |curve: &BSplineCurve, nodes: &[Option<Meeting>], params: &[f64]| {
        let mut off = Vec::with_capacity(params.len() - 1);
        for (span, held) in params.windows(2).zip(nodes.windows(2)) {
            let mut worst = 0.0f64;
            for part in [0.25, 0.5, 0.75] {
                let t = span[0] + (span[1] - span[0]) * part;
                let (point, way) = curve.point_and_derivative(t).ok()?;
                let beside = held[usize::from(part > 0.5)].or(held[0]).or(held[1]);
                let found = meet_near(
                    surfaces,
                    point,
                    way,
                    beside.map(|node| node.at),
                    reach(span[0], span[1]),
                );
                worst = worst.max(found.map_or(0.0, |found| found.off(point)));
            }
            off.push(worst);
        }
        Some(off)
    };
    let mut points = Vec::with_capacity(params.len());
    let mut nodes: Vec<Option<Meeting>> = Vec::with_capacity(params.len());
    let mut moved = 0.0f64;
    for (index, &t) in params.iter().enumerate() {
        let (point, way) = fit.point_and_derivative(t).ok()?;
        let gap = if index == 0 {
            params[1] - t
        } else {
            t - params[index - 1]
        };
        let beside = nodes.last().copied().flatten().map(|node| node.at);
        let node = meet_near(surfaces, point, way, beside, reach(0.0, gap));
        moved = moved.max(node.map_or(0.0, |node| node.off(point)));
        points.push(node.map_or(point, |node| node.point));
        nodes.push(node);
    }
    // Surfaces that touch all along have no meeting to step onto.
    let told = nodes.iter().flatten();
    let crossing = told.filter(|node| node.sine() > CROSSING).count();
    if 2 * crossing < nodes.len() {
        return None;
    }
    let mut before = measure(fit, &nodes, &params)?
        .into_iter()
        .fold(moved, f64::max);
    for (t, crossing, missed) in self_crossings(fit, surfaces, &params, &nodes) {
        before = before.max(missed);
        // The nodes about it stand where the surfaces' meeting is hardly
        // told, and would bend the curve on its way through.
        let clear = 1.0e-4 * length;
        let t = [ends.0, ends.1]
            .into_iter()
            .find(|end| (end - t).abs() <= clear)
            .unwrap_or(t);
        let first = params.partition_point(|&at| at < t - clear);
        let past = params.partition_point(|&at| at <= t + clear);
        params.splice(first..past, [t]);
        points.splice(first..past, [crossing]);
        nodes.splice(first..past, [None]);
    }
    if before <= WITHIN {
        return None;
    }
    let mut best: Option<(f64, BSplineCurve)> = None;
    for _ in 0..ROUNDS {
        let last = points.len() - 1;
        if closed {
            points[last] = points[0];
        }
        let homogeneous: Vec<Vector4<f64>> = points.iter().map(|p| p.to_homogeneous()).collect();
        let heading = |at: usize, way: Vector3<f64>| nodes[at].and_then(|node| node.heading(way));
        let made = interpolate_curve_held(
            &homogeneous,
            &params,
            [
                heading(0, points[1] - points[0]),
                heading(last, points[last] - points[last - 1]),
            ],
        )
        .ok()?;
        let off = measure(&made, &nodes, &params)?;
        let worst = off.iter().copied().fold(0.0, f64::max);
        let holds = worst <= WITHIN;
        if best.as_ref().is_none_or(|(least, _)| worst < *least) {
            best = Some((worst, made.clone()));
        }
        if holds {
            break;
        }
        let mut cut: Vec<bool> = (0..off.len())
            .map(|i| {
                off[i.saturating_sub(1)..(i + 2).min(off.len())]
                    .iter()
                    .any(|&d| d > NEARLY)
            })
            .collect();
        // A span far longer than a cut one beside it would swing.
        let span = |i: usize| params[i + 1] - params[i];
        loop {
            let grown: Vec<usize> = (0..cut.len())
                .filter(|&i| {
                    let beside = |k: usize| cut[k] && span(i) > 1.5 * span(k);
                    !cut[i] && ((i > 0 && beside(i - 1)) || (i + 1 < cut.len() && beside(i + 1)))
                })
                .collect();
            if grown.is_empty() {
                break;
            }
            for i in grown {
                cut[i] = true;
            }
        }
        let added = cut.iter().filter(|&&c| c).count();
        if points.len() + added > MOST_POINTS {
            break;
        }
        let mut next = (Vec::new(), Vec::new(), Vec::new());
        for i in 0..points.len() {
            next.0.push(params[i]);
            next.1.push(points[i]);
            next.2.push(nodes[i]);
            if i == last || !cut[i] || span(i) <= LINEAR {
                continue;
            }
            let t = 0.5 * (params[i] + params[i + 1]);
            let (point, way) = made.point_and_derivative(t).ok()?;
            let beside = nodes[i].or(nodes[i + 1]).map(|node| node.at);
            if let Some(node) = meet_near(surfaces, point, way, beside, reach(0.0, span(i))) {
                next.0.push(t);
                next.1.push(node.point);
                next.2.push(Some(node));
            }
        }
        if next.0.len() == params.len() {
            break;
        }
        (params, points, nodes) = next;
    }
    best.filter(|(worst, _)| *worst < before)
        .map(|(_, curve)| curve)
}

/// The points where the surfaces touch and the section crosses itself: the
/// parameter `fit` passes each at, and by how much it misses it.
fn self_crossings(
    fit: &BSplineCurve,
    surfaces: [&Surface; 2],
    params: &[f64],
    nodes: &[Option<Meeting>],
) -> Vec<(f64, Point3<f64>, f64)> {
    let sine = |k: usize| nodes[k].map_or(f64::INFINITY, |node| node.sine());
    let (from, to) = fit.domain();
    let reach = 1.0e-2 * (to - from);
    let curve = ocad_brep::Curve3::Spline(fit.clone());
    let closed = fit
        .point(from)
        .ok()
        .zip(fit.point(to).ok())
        .is_some_and(|(a, b)| (a - b).norm() <= LINEAR);
    let mut found: Vec<(f64, Point3<f64>, f64)> = Vec::new();
    for k in 0..nodes.len() {
        let least = sine(k);
        let lower = |beside: Option<usize>| beside.is_none_or(|b| sine(b) >= least);
        let Some(node) = nodes[k].filter(|_| {
            least < NEARLY_TOUCHING
                && lower(k.checked_sub(1))
                && lower((k + 1 < nodes.len()).then_some(k + 1))
        }) else {
            continue;
        };
        let Some(crossing) = touching(surfaces, &node, reach) else {
            continue;
        };
        let near = ((params[k] - reach).max(from), (params[k] + reach).min(to));
        let Ok((t, missed)) = ocad_geom::project::curve_closest_point(&curve, near, crossing)
        else {
            continue;
        };
        // A hair short of touching, a branch comes up to the place and
        // turns away: it does not go through.
        let way = |t: f64| {
            let t = match closed {
                true => from + (t - from).rem_euclid(to - from),
                false => t.clamp(from, to),
            };
            fit.derivative(t).ok()
        };
        let straight = way(t - 0.1 * reach)
            .zip(way(t + 0.1 * reach))
            .is_some_and(|(before, after)| before.angle(&after) < 0.5);
        if straight
            && missed <= 1.0e-2 * reach
            && found.iter().all(|(other, ..)| (t - other).abs() > reach)
        {
            found.push((t, crossing, missed));
        }
    }
    found
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use ocad_geom::interpolate::interpolate_curve_chord;

    #[test]
    fn a_loose_circle_is_brought_onto_its_ball_and_cylinder() {
        // A ball of radius 5 and a cylinder of radius 3 on one axis meet in
        // a circle at height 4.
        let x = Vector3::x();
        let ball = Surface::Sphere(
            ocad_geom::Sphere::try_new(Point3::origin(), x, Vector3::y(), Vector3::z(), 5.0)
                .unwrap(),
        );
        let tube = Surface::Cylinder(
            ocad_geom::Cylinder::try_new(Point3::origin(), Vector3::z(), x, Vector3::y(), 3.0)
                .unwrap(),
        );
        let count = 24;
        let loose: Vec<Vector4<f64>> = (0..=count)
            .map(|k| {
                let turn = std::f64::consts::TAU * f64::from(k % count) / f64::from(count);
                let out = 3.0 + 1.0e-5 * f64::from(k % 3);
                Vector4::new(out * turn.cos(), out * turn.sin(), 4.0, 1.0)
            })
            .collect();
        let fit = interpolate_curve_chord(&loose, (0.0, 18.8)).unwrap();
        let held = seated(&fit, &ball, &tube).expect("brought nearer");
        for k in 0..=1000 {
            let p = held.point(18.8 * f64::from(k) / 1000.0).unwrap();
            assert!((p.z - 4.0).abs() <= LINEAR, "{k}: {p:?}");
            assert!((p.x.hypot(p.y) - 3.0).abs() <= LINEAR, "{k}: {p:?}");
        }
        assert!(seated(&held, &ball, &tube).is_none());
    }
}
