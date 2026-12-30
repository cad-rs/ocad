//! Parameter curves telling apart the two sides of a closed spline's seam.
//!
//! A cone, sphere or torus written as a clamped rational spline meets itself
//! along a seam that both ends of its parameters map to, so a point there
//! does not say which side is meant. The face's own parameter curves do.

use nalgebra::{Point3, Vector3, Vector4};
use ocad_brep::{Body, Pcurve, Surface};
use ocad_geom::{BSplineCurve, Curve2};
use ocad_math::deterministic::{asin, atan2};
use ocad_topo::{EdgeId, FaceId, Sense};

const TURN: f64 = std::f64::consts::TAU;

/// The parameters of `p` on a cone, sphere or torus, angles up to whole turns.
fn parameters(surface: &Surface, p: Point3<f64>) -> Option<(f64, f64)> {
    let longitude = |d: Vector3<f64>, x: Vector3<f64>, y: Vector3<f64>| atan2(d.dot(&y), d.dot(&x));
    Some(match surface {
        Surface::Cone(s) => {
            let d = p - s.apex();
            (longitude(d, s.x_dir(), s.y_dir()), d.dot(&s.axis()))
        }
        Surface::Sphere(s) => {
            let d = p - s.center();
            let up = (d.dot(&s.z_dir()) / s.radius()).clamp(-1.0, 1.0);
            (longitude(d, s.x_dir(), s.y_dir()), asin(up))
        }
        Surface::Torus(s) => {
            let d = p - s.center();
            let up = d.dot(&s.z_dir());
            let out = (d - s.z_dir() * up).norm() - s.major_radius();
            (longitude(d, s.x_dir(), s.y_dir()), atan2(up, out))
        }
        _ => return None,
    })
}

/// `angle` in `[0, turn)`, rounding just below a whole turn going to zero.
fn wrapped(angle: f64) -> f64 {
    let turns = (angle / TURN + 1.0e-10).floor();
    angle - turns * TURN
}

/// The straight parameter curves of `face`'s edges once its cone, sphere or
/// torus is `made`, a spline of the same parameters: of the seams, one for each side,
/// and of the circles round the axis. `sense` is the converted face's, and
/// `range` the converted edge's.
///
/// `None` when no edge of the face runs along both sides of a seam lying
/// where the spline's parameters begin.
pub(crate) fn seam_pcurves(
    body: &Body,
    face: FaceId,
    (made, sense): (&Surface, bool),
    range: impl Fn(EdgeId) -> Option<(f64, f64)>,
) -> Option<Vec<Pcurve>> {
    let surface = &body.face(face).ok()?.surface;
    let Surface::Spline(made) = made else {
        return None;
    };
    let (_, (v_least, v_most)) = made.domain();
    let round = matches!(surface, Surface::Torus(_));
    let uses: Vec<_> = body
        .topo()
        .face_loops(face)?
        .iter()
        .flat_map(|loop_| &loop_.uses)
        .collect();
    let mut out = Vec::new();
    let mut seamed = false;
    for use_ in &uses {
        let edge = body.edge(use_.edge).ok()?;
        if edge.degenerated {
            continue;
        }
        let twice = uses.iter().filter(|other| other.edge == use_.edge).count() == 2;
        let (t0, t1) = edge.range;
        // Away from the ends, which may be poles.
        let at = |along: f64| {
            let p = edge.curve.point(t0 + (t1 - t0) * along).ok()?;
            parameters(surface, p)
        };
        let (a, b) = (at(0.25)?, at(0.5)?);
        let near = |x: f64| x - (x / TURN).round() * TURN;
        let du = near(b.0 - a.0);
        let dv = if round { near(b.1 - a.1) } else { b.1 - a.1 };
        let (along_v, step) = if du.abs() <= 1.0e-9 {
            (true, dv)
        } else if dv.abs() <= 1.0e-9 {
            (false, du)
        } else if twice {
            return None;
        } else {
            continue;
        };
        let (middle, level) = if along_v { (b.1, b.0) } else { (b.0, b.1) };
        let (mut from, mut to) = (middle - 2.0 * step, middle + 2.0 * step);
        if !along_v || round {
            let low = from.min(to);
            let shift = wrapped(low) - low;
            (from, to) = (from + shift, to + shift);
        }
        if along_v {
            // Rounding must not carry a pole off the spline.
            (from, to) = (from.clamp(v_least, v_most), to.clamp(v_least, v_most));
        }
        let mut level = if along_v || round {
            wrapped(level)
        } else {
            level.clamp(v_least, v_most)
        };
        if twice {
            if level.abs() > 1.0e-9 {
                return None;
            }
            seamed = true;
            // The face lies to the left of its loops as its normal sees them,
            // so the far side of the turn is walked with `v` growing, and the
            // near side of the tube with `u` growing.
            let grows = (to > from) == use_.sense.is_forward();
            let far = (grows == along_v) == sense;
            level = if far { TURN } else { 0.0 };
        }
        let point = |x: f64| {
            let (u, v) = if along_v { (level, x) } else { (x, level) };
            Vector4::new(u, v, 0.0, 1.0)
        };
        let (r0, r1) = range(use_.edge)?;
        let line =
            BSplineCurve::try_new(1, vec![r0, r0, r1, r1], vec![point(from), point(to)]).ok()?;
        out.push(Pcurve {
            edge: use_.edge,
            curve: Curve2::Spline(line),
            range: (r0, r1),
            sense: twice.then(|| Sense::from_bool(use_.sense.is_forward())),
        });
    }
    seamed.then_some(out)
}

/// Whether every one of `pcurves` keeps to its edge of `body` on `surface`,
/// parameter by parameter.
pub(crate) fn follow_their_edges(
    body: &Body,
    surface: &Surface,
    pcurves: &[Pcurve],
    tolerance: f64,
) -> bool {
    let Surface::Spline(spline) = surface else {
        return false;
    };
    let ((u0, u1), (v0, v1)) = spline.domain();
    pcurves.iter().all(|pcurve| {
        (0..=16).all(|k| {
            let t = pcurve.range.0 + (pcurve.range.1 - pcurve.range.0) * f64::from(k) / 16.0;
            let uv = pcurve.curve.point(t);
            // Rounding can carry a point of the seam just off the spline.
            let on = surface.point(uv.x.clamp(u0, u1), uv.y.clamp(v0, v1));
            let along = body.edge_point(pcurve.edge, t);
            matches!((on, along), (Ok(p), Ok(q)) if (p - q).norm() <= tolerance)
        })
    })
}
