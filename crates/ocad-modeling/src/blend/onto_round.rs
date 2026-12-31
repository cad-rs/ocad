//! A round that reaches just to one made earlier along the next parallel edge
//! and turning the other way, or onto it: nothing is left of the plane between
//! them, and the ball ends on the first round instead.

use super::faces::{into_face, sides, turns_out};
use super::*;
use crate::BoolOp;
use nalgebra::{Point2, Vector2};
use ocad_geom::{Circle2, Curve2, Line2, TrimmedCurve2};

/// The cylinder of the earlier round, seen along its axis.
struct Hub {
    center: Point2<f64>,
    radius: f64,
}

/// Rounds one straight edge between plane faces whose ball reaches over one
/// of them to the round past it. What lies between the solid's faces and the
/// ball is a prism along the edge, taken off or put on.
pub(super) fn onto_round(
    body: &Body,
    edges: &[EdgeId],
    radius: f64,
    t: &Tolerances,
) -> Option<Body> {
    let &[edge] = edges else {
        return None;
    };
    let beside = sides(body);
    let convex = turns_out(body, edge, &beside)?;
    let geometry = body.edge(edge).ok()?;
    let Curve3::Line(line) = &geometry.curve else {
        return None;
    };
    let (from, to) = (
        line.point(geometry.range.0.min(geometry.range.1)),
        line.point(geometry.range.0.max(geometry.range.1)),
    );
    let (along, length) = (line.derivative(), (to - from).norm());
    let faces: Vec<FaceId> = beside.get(&edge)?.iter().copied().collect();
    let &[one, two] = &faces[..] else {
        return None;
    };
    [(one, two), (two, one)]
        .into_iter()
        .find_map(|(floor, narrow)| {
            let round = past(body, narrow, edge, along, length, &beside)?;
            let Surface::Cylinder(wall) = &body.face(round).ok()?.surface else {
                return None;
            };
            let way = |face| {
                into_face(
                    body,
                    face,
                    edge,
                    0.5 * (geometry.range.0 + geometry.range.1),
                )
            };
            let (x, step) = (way(floor)?, way(narrow)?);
            let y = along.cross(&x).try_normalize(1.0e-12)?;
            let seen = |v: Vector3<f64>| Vector2::new(v.dot(&x), v.dot(&y));
            // The first round curves toward the ball.
            let hub = Hub {
                center: Point2::from(seen(wall.origin() - from)),
                radius: wall.radius(),
            };
            let normal = ocad_topoalgo::face_normal_at(body, round, touch(wall, from, step)?)?;
            let hollow = seen(normal).dot(&(hub.center - seen_touch(&hub, seen(step)))) > 0.0;
            if hollow != convex {
                return None;
            }
            let profile = section(seen(step), hub, radius, t)?;
            let sketch = Plane::try_new(from, x, y).ok()?;
            let options = crate::ExtrudeOptions::default();
            let between = crate::extrude(
                &crate::Profile::new(sketch, vec![profile.0]),
                along,
                length,
                &options,
                t,
            )
            .ok()?;
            // On the faces it is to end on, and not past them.
            let middle = from + along * (0.5 * length);
            for (face, place) in [(floor, profile.1[0]), (round, profile.1[1])] {
                let point = middle + x * place.x + y * place.y;
                let (u, v) =
                    ocad_topoalgo::surface_to_uv(&body.face(face).ok()?.surface, point).ok()?;
                let place = ocad_topoalgo::point_in_domain(body, face, u, v, t).ok()?;
                if place == ocad_topoalgo::DomainSide::Outside {
                    return None;
                }
            }
            let op = if convex { BoolOp::Cut } else { BoolOp::Fuse };
            let made = crate::delete::run(op, body, &between, t).ok()?;
            // Whatever else stood in the ball's way shows in the volume.
            let volume = |body: &Body| crate::delete::volume_of(body, t).ok();
            let (before, after, moved) = (volume(body)?, volume(&made)?, volume(&between)?);
            let slack = 1.0e-7 * before.abs();
            ((after - before).abs() - moved.abs())
                .abs()
                .le(&slack)
                .then_some(made)
        })
}

fn touch(wall: &Cylinder, from: Point3<f64>, step: Vector3<f64>) -> Option<Point3<f64>> {
    let off = wall.origin() - from;
    Some(from + step * off.dot(&step))
}

fn seen_touch(hub: &Hub, step: Vector2<f64>) -> Point2<f64> {
    Point2::from(step * hub.center.coords.dot(&step))
}

/// The face `narrow` runs on into over its edge opposite `edge`, where it is
/// a rectangle between the two, square across.
fn past(
    body: &Body,
    narrow: FaceId,
    edge: EdgeId,
    along: Vector3<f64>,
    length: f64,
    beside: &BTreeMap<EdgeId, BTreeSet<FaceId>>,
) -> Option<FaceId> {
    let [loop_] = body.topo().face_loops(narrow)? else {
        return None;
    };
    if loop_.uses.len() != 4 || !matches!(body.face(narrow).ok()?.surface, Surface::Plane(_)) {
        return None;
    }
    let mut far = None;
    for use_ in loop_.uses.iter().filter(|use_| use_.edge != edge) {
        let geometry = body.edge(use_.edge).ok()?;
        let Curve3::Line(line) = &geometry.curve else {
            return None;
        };
        let turn = line.derivative().dot(&along).abs();
        if turn > 1.0 - 1.0e-12 {
            let long = (geometry.range.1 - geometry.range.0).abs();
            if (long - length).abs() > 1.0e-9 * (1.0 + length) || far.replace(use_.edge).is_some() {
                return None;
            }
            continue;
        }
        let others = beside.get(&use_.edge)?.iter().filter(|&&f| f != narrow);
        for &face in others {
            let Surface::Plane(end) = &body.face(face).ok()?.surface else {
                return None;
            };
            if end.normal().normalize().cross(&along).norm() > 1.0e-9 {
                return None;
            }
        }
    }
    let mut others = beside.get(&far?)?.iter().filter(|&&f| f != narrow);
    let round = others.next().copied().filter(|_| others.next().is_none())?;
    let Surface::Cylinder(wall) = &body.face(round).ok()?.surface else {
        return None;
    };
    (wall.axis().cross(&along).norm() <= 1.0e-9).then_some(round)
}

/// What the ball leaves between the first face, which runs along x from the
/// origin, the plane that runs along `step`, and the round past it; and where
/// it touches the first and the last of them.
#[allow(clippy::type_complexity)]
fn section(
    step: Vector2<f64>,
    hub: Hub,
    radius: f64,
    t: &Tolerances,
) -> Option<(Vec<Curve2>, [Point2<f64>; 2])> {
    let corner = Point2::origin();
    let joint = seen_touch(&hub, step);
    // Tangent to the plane, and past the edge's own ball's reach.
    let foot = hub.center - joint;
    if (foot.norm() - hub.radius).abs() > 10.0 * t.linear {
        return None;
    }
    let side = step.y.signum();
    let reach = hub.radius + radius;
    let height = side * radius;
    let rise = hub.center.y - height;
    let run = (reach * reach - rise * rise).max(0.0).sqrt();
    let candidates = [hub.center.x - run, hub.center.x + run];
    let x = candidates
        .into_iter()
        .filter(|&x| x > t.linear)
        .min_by(f64::total_cmp)?;
    let center = Point2::new(x, height);
    let first = Point2::new(x, 0.0);
    let last = center + (hub.center - center) * (radius / reach);
    // Where the rounds just meet, nothing is left between them.
    let meets = (last - joint).norm() <= 10.0 * t.linear;
    let arc = |middle: Point2<f64>, from: Point2<f64>, to: Point2<f64>| {
        let (a, b) = (from - middle, to - middle);
        let turn = (a.x * b.y - a.y * b.x).atan2(a.dot(&b));
        let square = Vector2::new(-a.y, a.x) * turn.signum();
        let circle = Circle2::try_new(middle, a, Some(square), a.norm()).ok()?;
        Some(trimmed(Curve2::Circle(circle), turn.abs()))
    };
    let straight = |from: Point2<f64>, to: Point2<f64>| {
        let line = Line2::try_new(from, to - from).ok()?;
        Some(trimmed(Curve2::Line(line), (to - from).norm()))
    };
    let last = if meets { joint } else { last };
    let mut profile = vec![straight(corner, first)?, arc(center, first, last)?];
    if !meets {
        profile.push(arc(hub.center, last, joint)?);
    }
    profile.push(straight(joint, corner)?);
    Some((profile, [first, last]))
}

pub(super) fn trimmed(basis: Curve2, end: f64) -> Curve2 {
    Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis,
        u1: 0.0,
        u2: end,
        sense: true,
    }))
}
