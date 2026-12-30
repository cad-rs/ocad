//! Solids swept by a profile whose every point runs along a smooth track.
//!
//! No spline follows such a motion exactly, so each pole of a profile
//! segment runs along Hermite pieces through its true track. A wall's point
//! is a mean of its poles with positive weights, so the wall strays from the
//! true one no farther than they do.

use nalgebra::{Point2, Point3, Vector3, Vector4};
use ocad_brep::{Body, Surface};
use ocad_geom::{BSplineCurve, BSplineSurface};
use ocad_math::Tolerances;

use super::{
    BSplineCurve2, Frame, OperationError, Piece, Profile, Rail, Side, Skin, end_caps, frame_along,
    invalid, region, turn, unsupported,
};
use crate::extrude::spline;

/// The degree of the Hermite pieces: a track's point and first three
/// derivatives at both ends.
const DEGREE: usize = 7;

/// How far a track may stray, as a share of the linear tolerance.
pub(super) const STRAY: f64 = 1.0e-2;

/// The Bézier points after the first of a piece of length `h` from its ends'
/// points and first three derivatives.
pub(super) fn hermite(
    a: &[Vector3<f64>; 4],
    b: &[Vector3<f64>; 4],
    h: f64,
) -> [Vector3<f64>; DEGREE] {
    let (k1, k2, k3) = (h / 7.0, h * h / 42.0, h * h * h / 210.0);
    let p1 = a[0] + a[1] * k1;
    let p2 = p1 * 2.0 - a[0] + a[2] * k2;
    let p3 = (p2 - p1) * 3.0 + a[0] + a[3] * k3;
    let q1 = b[0] - b[1] * k1;
    let q2 = q1 * 2.0 - b[0] + b[2] * k2;
    let q3 = (q2 - q1) * 3.0 + b[0] - b[3] * k3;
    [p1, p2, p3, q3, q2, q1, b[0]]
}

fn knots(nodes: &[f64]) -> Vec<f64> {
    let last = nodes.len() - 1;
    let mut knots = vec![nodes[0]];
    for &node in nodes {
        knots.extend([node; DEGREE]);
    }
    knots.push(nodes[last]);
    knots
}

/// The solid the loops sweep between two frames, `track` giving a point's
/// place and first three derivatives at the start (0) or end (1) of a piece
/// between two nodes.
pub(super) fn swept(
    ends: [Frame; 2],
    loops: &[Vec<Piece>],
    nodes: &[f64],
    track: impl Fn(Point3<f64>, usize, usize) -> [Vector3<f64>; 4],
    tolerances: &Tolerances,
) -> Result<Body, OperationError> {
    let knots = knots(nodes);
    let run = |pole: Vector4<f64>| -> Vec<Vector4<f64>> {
        let at = |piece, end| track(Point3::from(pole.xyz()), piece, end);
        let mut poles = vec![at(0, 0)[0].push(pole.w)];
        for (k, w) in nodes.windows(2).enumerate() {
            let piece = hermite(&at(k, 0), &at(k, 1), w[1] - w[0]);
            poles.extend(piece.map(|p| p.push(pole.w)));
        }
        poles
    };
    let mut sides = Vec::with_capacity(loops.len());
    for pieces in loops {
        let mut side = Side::default();
        let (mut laterals, mut walls) = (Vec::new(), Vec::new());
        for piece in pieces {
            let section = BSplineCurve2::of(piece);
            let strings: Vec<_> = section.lifted(&ends[0]).into_iter().map(run).collect();
            let edge = strings[0].iter().map(|p| p.xyz().push(1.0)).collect();
            let edge = BSplineCurve::try_new(DEGREE, knots.clone(), edge)
                .map_err(|_| invalid("a profile corner sweeps no edge"))?;
            laterals.push(Rail::spline(edge));
            let net = (0..strings[0].len())
                .flat_map(|k| strings.iter().map(move |string| string[k]))
                .collect();
            let wall =
                BSplineSurface::try_new(section.degree, DEGREE, section.knots, knots.clone(), net)
                    .map_err(|_| invalid("a profile segment sweeps no wall"))?;
            walls.push(Surface::Spline(wall));
        }
        for frame in &ends {
            let rails = pieces.iter().map(|p| Rail::drawn(frame, p));
            side.rails.push(rails.collect::<Result<_, _>>()?);
            let corners = pieces.iter().map(|p| frame.at(p.start(), Vector3::zeros()));
            side.corners.push(corners.collect());
        }
        side.laterals.push(laterals);
        side.walls.push(walls);
        sides.push(side);
    }
    let caps = end_caps(&ends)?;
    Skin { sides, caps }.assemble(tolerances)
}

/// The least first coordinate of a piece turned a quarter, `turn` being 1 or
/// −1: the least or, negated, the greatest second coordinate.
fn least_up(piece: &Piece, turn: f64) -> f64 {
    let turned = |p: Point2<f64>| Point2::new(turn * p.y, -turn * p.x);
    let piece = match *piece {
        Piece::Line { a, b } => Piece::Line {
            a: turned(a),
            b: turned(b),
        },
        Piece::Arc {
            center,
            radius,
            start,
            sweep,
        } => Piece::Arc {
            center: turned(center),
            radius,
            start: start - turn * std::f64::consts::FRAC_PI_2,
            sweep,
        },
        Piece::Spline(ref curve) => {
            let turned = |c: &Vector4<f64>| Vector4::new(turn * c.y, -turn * c.x, c.z, c.w);
            return Piece::Spline(spline::mapped(curve, turned)).least_x();
        }
    };
    crate::revolve::least_radius(&piece)
}

/// The profile turned through `angle` about an axis in its plane while it
/// rises `rise` a radian along it.
pub(crate) fn screw_profile(
    profile: &Profile,
    hub: Point3<f64>,
    axis: Vector3<f64>,
    rise: f64,
    angle: f64,
    tolerances: &Tolerances,
) -> Result<Body, OperationError> {
    let axis = axis
        .try_normalize(0.0)
        .ok_or_else(|| invalid("a screw needs an axis"))?;
    if !(rise.is_finite() && angle.is_finite() && angle > 0.0) {
        return Err(invalid("a screw turns through a positive angle"));
    }
    if rise == 0.0 {
        return crate::revolve::revolve_profile(profile, hub, axis, angle, tolerances);
    }
    let plane = &profile.plane;
    let (out, normal) = (plane.u_dir().normalize(), plane.normal());
    let arm = plane.origin() - hub;
    if normal.dot(&axis).abs() > 1.0e-9
        || out.dot(&axis).abs() > 1.0e-9
        || arm.dot(&normal).abs() > tolerances.linear
    {
        return Err(invalid(
            "a screw's profile lies in a plane through the axis, its u direction outward",
        ));
    }
    let (frame, flip) = frame_along(profile, &axis.cross(&out))?;
    let loops = region(profile, flip, tolerances)?;
    let pieces = || loops.iter().flatten();
    let least = |of: &dyn Fn(&Piece) -> f64| pieces().map(of).fold(f64::INFINITY, f64::min);
    let nearest = arm.dot(&out) + least(&crate::revolve::least_radius);
    if nearest < -tolerances.linear {
        return Err(invalid("the profile crosses the screw's axis"));
    }
    if nearest <= tolerances.linear {
        return Err(unsupported(
            "a screw whose profile reaches its axis is not built yet",
        ));
    }
    let tall = -least(&|p| least_up(p, 1.0)) - least(&|p| least_up(p, -1.0));
    let turn_around = std::f64::consts::TAU;
    if angle >= turn_around && turn_around * rise.abs() < tall - tolerances.linear {
        return Err(invalid("the screw's turns run into each other"));
    }
    let radius = pieces()
        .flat_map(|p| BSplineCurve2::of(p).lifted(&frame))
        .map(|pole| axis.cross(&(pole.xyz() - hub.coords)).norm())
        .fold(0.0, f64::max);
    // A piece of length `h` strays from a helix by at most
    // `radius (h / 2)^8 / 8!`.
    let stray = 40320.0 * STRAY * tolerances.linear / radius;
    let count = (0.5 * angle / stray.sqrt().sqrt().sqrt()).ceil().max(1.0) as usize;
    let nodes: Vec<f64> = (0..=count)
        .map(|k| angle * k as f64 / count as f64)
        .collect();
    let track = |p: Point3<f64>, piece: usize, end: usize| {
        let k = piece + end;
        let up = axis * axis.dot(&(p - hub));
        let x = turn(p - hub - up, axis, nodes[k]);
        let y = axis.cross(&x);
        let lift = hub.coords + up + axis * (rise * nodes[k]);
        [lift + x, y + axis * rise, -x, -y]
    };
    let turned = |v| turn(v, axis, angle);
    let end = Frame {
        origin: hub + turned(frame.origin - hub) + axis * (rise * angle),
        x: turned(frame.x),
        y: turned(frame.y),
        z: turned(frame.z),
    };
    swept([frame, end], &loops, &nodes, track, tolerances)
}
