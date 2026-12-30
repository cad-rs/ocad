//! Three rounds that stop short of the square corner they would meet at, the
//! corner between them closed by a patch that runs on smoothly from each.
//!
//! A cube as wide as the setback is cut out of the corner first. The rounds
//! then end on its sides, clear of each other, and the patch takes the place
//! of those sides.
//!
//! With the distances `u` in from the three planes as coordinates, a round's
//! ball runs with its centre `r` in from two of them. Within the setback `s`
//! the centre leaves that line for the circle `r` beneath a plane, about
//! `(s, s)` with radius `s - r`, which sweeps a quarter of a ring touching
//! the plane; and the three circles lie on one sphere about `(s, s, s)` of
//! radius `√2 (s - r)`, so a ball `r` larger touches all three rings and
//! fills what is left between them.

use nalgebra::{Matrix3, Point2, Vector2};
use ocad_geom::{Curve2, Line2};
use ocad_math::Rigid3;

use super::*;
use crate::boolean::BoolOp;
use crate::builder::boolean_with_builder;

/// A corner where three square planes of a convex solid meet.
pub(super) struct Corner {
    pub(super) vertex: VertexId,
    pub(super) at: Point3<f64>,
    /// The edges' directions away from the corner, turning right-handed. Each
    /// is also the way into the solid from the plane the other two lie in.
    pub(super) into: [Vector3<f64>; 3],
}

impl Corner {
    /// The point `u` in from the planes, the distances given from `k` on.
    pub(super) fn point(&self, k: usize, u: [f64; 3]) -> Point3<f64> {
        (0..3).fold(self.at, |p, i| p + self.into[(k + i) % 3] * u[i])
    }
}

fn unsupported(reason: &str) -> BlendError {
    BlendError::Unsupported(reason.to_string())
}

fn invalid(reason: &str) -> BlendError {
    BlendError::InvalidInput(reason.to_string())
}

pub(super) fn broken(_: impl std::fmt::Debug) -> BlendError {
    BlendError::Missing
}

fn ends(body: &Body, edge: EdgeId) -> Result<[VertexId; 2], BlendError> {
    let topo = body.topo();
    let ends = topo.edge_start(edge).zip(topo.edge_end(edge));
    ends.map(|(a, b)| [a, b]).ok_or(BlendError::Missing)
}

/// The vertices where three of `edges` meet.
fn corners(body: &Body, edges: &[EdgeId]) -> Result<Vec<Corner>, BlendError> {
    let mut meeting: BTreeMap<VertexId, Vec<EdgeId>> = BTreeMap::new();
    for &edge in edges {
        let [a, b] = ends(body, edge)?;
        meeting.entry(a).or_default().push(edge);
        if a != b {
            meeting.entry(b).or_default().push(edge);
        }
    }
    let crowded = meeting.into_iter().filter(|(_, edges)| edges.len() > 2);
    crowded
        .map(|(vertex, edges)| corner(body, vertex, &edges))
        .collect()
}

fn corner(body: &Body, vertex: VertexId, edges: &[EdgeId]) -> Result<Corner, BlendError> {
    let not_square = || unsupported("a set-back corner other than three square planes'");
    let &[a, b, c] = edges else {
        return Err(not_square());
    };
    let at = body.point(vertex).map_err(broken)?;
    let mut into = [Vector3::zeros(); 3];
    for (edge, into) in [a, b, c].into_iter().zip(&mut into) {
        if !matches!(body.edge(edge).map_err(broken)?.curve, Curve3::Line(_)) {
            return Err(not_square());
        }
        let [start, end] = ends(body, edge)?;
        let far = body
            .point(if start == vertex { end } else { start })
            .map_err(broken)?;
        *into = (far - at).try_normalize(1.0e-12).ok_or_else(not_square)?;
    }
    if (0..3).any(|i| into[i].dot(&into[(i + 1) % 3]).abs() > 1.0e-9) {
        return Err(not_square());
    }
    if into[0].cross(&into[1]).dot(&into[2]) < 0.0 {
        into.swap(1, 2);
    }
    // The solid fills the octant between the edges and nothing else there.
    let mut beside = 0;
    for face in (0..body.topo().len_faces() as u32).map(FaceId) {
        let loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        let mut uses = loops.iter().flat_map(|l| &l.uses);
        if !uses.any(|use_| ends(body, use_.edge).is_ok_and(|e| e.contains(&vertex))) {
            continue;
        }
        beside += 1;
        let Surface::Plane(plane) = &body.face(face).map_err(broken)?.surface else {
            return Err(not_square());
        };
        let out = body.face_outward_normal(face, plane.normal());
        if !into.iter().any(|way| (out + way).norm() <= 1.0e-9) {
            return Err(not_square());
        }
    }
    if beside != 3 {
        return Err(not_square());
    }
    Ok(Corner { vertex, at, into })
}

/// Rounds `edges` by `round`, their rounds ending `setback` from each corner
/// three of them meet at, and closes the corners by `patch`.
pub(super) fn set_back(
    body: &Body,
    edges: &[EdgeId],
    [radius, setback]: [f64; 2],
    t: &Tolerances,
    round: impl Fn(&Body, &[EdgeId]) -> Result<Body, BlendError>,
    patch: impl Fn(&Corner) -> Result<Patch, BlendError>,
) -> Result<Body, BlendError> {
    if ![radius, setback].iter().all(|x| x.is_finite() && *x > 0.0) {
        return Err(invalid(
            "a set-back fillet needs a positive radius and setback",
        ));
    }
    let mut named = edges.to_vec();
    named.sort_unstable();
    named.dedup();
    let corners = corners(body, &named)?;
    if corners.is_empty() {
        return round(body, &named);
    }
    if setback - radius <= t.linear {
        return Err(invalid("a corner set back no further than its radius"));
    }
    // A place on what the cubes leave of each edge, to know it by.
    let mut places = Vec::with_capacity(named.len());
    for &edge in &named {
        let geometry = body.edge(edge).map_err(broken)?;
        let (mut from, mut to) = geometry.range;
        let [start, end] = ends(body, edge)?;
        let cut = |v: VertexId| corners.iter().any(|corner| corner.vertex == v);
        from += if cut(start) { setback } else { 0.0 };
        to -= if cut(end) { setback } else { 0.0 };
        if (cut(start) || cut(end)) && to - from <= t.linear {
            return Err(invalid("an edge no longer than its corners' setbacks"));
        }
        places.push(geometry.curve.point(0.5 * (from + to)).map_err(broken)?);
    }
    let mut result = body.clone();
    for corner in &corners {
        let cube =
            ocad_build::prim::box_solid([0.0; 3], setback, setback, setback).map_err(broken)?;
        let place = Rigid3::new(Matrix3::from_columns(&corner.into), corner.at.coords);
        let cube = ocad_build::transformed_body(&cube, &place);
        result = boolean_with_builder(BoolOp::Cut, &result, &cube, t)
            .map_err(|error| BlendError::InvalidResult(error.to_string()))?;
    }
    let found = places
        .iter()
        .map(|&p| {
            ocad_topoalgo::edge_at(&result, p, 10.0 * t.linear)
                .ok()
                .flatten()
        })
        .collect::<Option<Vec<_>>>()
        .ok_or_else(|| unsupported("an edge is lost with its corner"))?;
    result = round(&result, &found)?;
    for corner in &corners {
        result = patched(&result, corner, setback, patch(corner)?, t)?;
    }
    Ok(result)
}

/// Edges in turn, each run through forward or not.
type Run = Vec<(usize, bool)>;

/// The faces that close a corner, by indices into their own points and edges.
pub(super) struct Patch {
    pub(super) points: Vec<Point3<f64>>,
    pub(super) edges: Vec<(Curve3, (f64, f64), [usize; 2])>,
    pub(super) faces: Vec<Side>,
    /// What takes the place of an edge the cube left, given by its ends and
    /// run through from the first to the second.
    pub(super) instead: Vec<([Point3<f64>; 2], Run)>,
}

/// One face of a patch.
pub(super) struct Side {
    pub(super) surface: Surface,
    pub(super) sense: bool,
    pub(super) uses: Run,
    /// The edges' lines in the surface's parameters, where a projection onto
    /// it would be slow: where each starts and which way it goes, at the
    /// edge's own parameter.
    pub(super) lines: Vec<(Point2<f64>, Vector2<f64>)>,
}

/// `body` with the sides of the cube cut from `corner` replaced by `patch`.
fn patched(
    body: &Body,
    corner: &Corner,
    setback: f64,
    patch: Patch,
    t: &Tolerances,
) -> Result<Body, BlendError> {
    let topo = body.topo();
    let slack = 10.0 * t.linear;
    let side = |face: FaceId| -> Result<bool, BlendError> {
        let geometry = body.face(face).map_err(broken)?;
        let Surface::Plane(plane) = &geometry.surface else {
            return Ok(false);
        };
        let out = body.face_outward_normal(face, plane.normal());
        let Some(k) = (0..3).find(|&k| (out + corner.into[k]).norm() <= 1.0e-9) else {
            return Ok(false);
        };
        let depth = (plane.origin() - corner.at).dot(&corner.into[k]);
        let loops = topo.face_loops(face).ok_or(BlendError::Missing)?;
        let near = |v: VertexId| {
            body.point(v).is_ok_and(|p| {
                (0..3).all(|k| {
                    let u = (p - corner.at).dot(&corner.into[k]);
                    (-slack..=setback + slack).contains(&u)
                })
            })
        };
        let inside = loops
            .iter()
            .flat_map(|l| &l.uses)
            .all(|use_| ends(body, use_.edge).is_ok_and(|e| e.into_iter().all(near)));
        Ok((depth - setback).abs() <= slack && inside)
    };
    let mut out = BodyBuilder::new();
    let mut vertices: BTreeMap<VertexId, VertexId> = BTreeMap::new();
    let mut edges: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    // The body's own vertices serve the patch where they are at its points.
    let kept = |p: Point3<f64>| {
        (0..topo.len_vertices() as u32)
            .map(VertexId)
            .find(|&v| body.point(v).is_ok_and(|q| (p - q).norm() <= slack))
    };
    let copy_vertex = |out: &mut BodyBuilder,
                       vertices: &mut BTreeMap<VertexId, VertexId>,
                       v: VertexId|
     -> Result<VertexId, BlendError> {
        if let Some(&made) = vertices.get(&v) {
            return Ok(made);
        }
        let tolerance = body.vertex_tolerance(v).unwrap_or(t.linear);
        let point = body.point(v).map_err(broken)?;
        let made = out.add_vertex_with_tolerance(point, tolerance);
        vertices.insert(v, made);
        Ok(made)
    };
    let mut points = Vec::with_capacity(patch.points.len());
    for &p in &patch.points {
        points.push(match kept(p) {
            Some(v) => copy_vertex(&mut out, &mut vertices, v)?,
            None => out.add_vertex_with_tolerance(p, t.linear),
        });
    }
    let mut made = Vec::with_capacity(patch.edges.len());
    for (curve, range, [a, b]) in patch.edges {
        let edge = out.add_edge_unchecked(curve, range, points[a], points[b], t.linear);
        made.push(edge.map_err(broken)?);
    }
    let use_of = |&(edge, forward): &(usize, bool)| EdgeUse {
        edge: made[edge],
        sense: if forward {
            Sense::Forward
        } else {
            Sense::Reversed
        },
    };
    let instead = |from: Point3<f64>, to: Point3<f64>| {
        patch.instead.iter().find_map(|([a, b], uses)| {
            let same = |p: Point3<f64>, q: Point3<f64>| (p - q).norm() <= slack;
            if same(from, *a) && same(to, *b) {
                return Some(uses.clone());
            }
            let back = || uses.iter().rev().map(|&(edge, way)| (edge, !way)).collect();
            (same(from, *b) && same(to, *a)).then(back)
        })
    };
    let shell = topo.solid_shell(SolidId(0)).ok_or(BlendError::Missing)?;
    let mut faces = Vec::new();
    let mut gone = 0;
    for use_ in topo.shell_faces(shell).ok_or(BlendError::Missing)? {
        if side(use_.face)? {
            gone += 1;
            continue;
        }
        let geometry = body.face(use_.face).map_err(broken)?;
        let mut loops = Vec::new();
        for loop_ in topo.face_loops(use_.face).ok_or(BlendError::Missing)? {
            let mut uses = Vec::new();
            for edge_use in &loop_.uses {
                let source = body.edge(edge_use.edge).map_err(broken)?;
                let [mut from, mut to] = ends(body, edge_use.edge)?;
                if edge_use.sense == Sense::Reversed {
                    std::mem::swap(&mut from, &mut to);
                }
                let at = |v: VertexId| body.point(v).map_err(broken);
                let near = [at(from)?, at(to)?];
                if !source.degenerated
                    && let Some(new) = instead(near[0], near[1])
                {
                    uses.extend(new.iter().map(use_of));
                    continue;
                }
                let edge = match edges.get(&edge_use.edge) {
                    Some(&edge) => edge,
                    None => {
                        let [a, b] = ends(body, edge_use.edge)?;
                        let a = copy_vertex(&mut out, &mut vertices, a)?;
                        let b = copy_vertex(&mut out, &mut vertices, b)?;
                        let held = Tolerances {
                            linear: source.tolerance,
                            angular: t.angular,
                        };
                        let edge = if source.degenerated {
                            out.add_degenerated_edge(a, &held)
                        } else {
                            let curve = source.curve.clone();
                            out.add_edge_unchecked(curve, source.range, a, b, held.linear)
                        };
                        let edge = edge.map_err(broken)?;
                        edges.insert(edge_use.edge, edge);
                        edge
                    }
                };
                uses.push(EdgeUse {
                    edge,
                    sense: edge_use.sense,
                });
            }
            loops.push(Loop { uses });
        }
        let held = Tolerances {
            linear: geometry.tolerance,
            angular: t.angular,
        };
        let face = out
            .add_face(geometry.surface.clone(), geometry.sense, loops, &held)
            .map_err(|error| BlendError::InvalidResult(error.to_string()))?;
        out.set_face_window(face, geometry.window)
            .and_then(|()| out.set_face_outer(face, geometry.outer.clone()))
            .map_err(broken)?;
        for image in &geometry.pcurves {
            if let Some(&edge) = edges.get(&image.edge) {
                out.add_face_pcurve_with_sense(
                    face,
                    edge,
                    image.curve.clone(),
                    image.range,
                    image.sense,
                )
                .map_err(broken)?;
            }
        }
        faces.push(FaceUse {
            face,
            sense: use_.sense,
        });
    }
    if gone != 3 {
        return Err(unsupported("the rounds do not end clear of each other"));
    }
    for Side {
        surface,
        sense,
        uses,
        lines,
    } in patch.faces
    {
        let loops = vec![Loop {
            uses: uses.iter().map(use_of).collect(),
        }];
        let face = out
            .add_face(surface, sense, loops, t)
            .map_err(|error| BlendError::InvalidResult(error.to_string()))?;
        for (&(edge, _), (origin, way)) in uses.iter().zip(lines) {
            let edge = made[edge];
            let range = out.peek().edge(edge).map_err(broken)?.range;
            // The line runs from the edge's own zero.
            let line = Line2::try_new(origin, way).map_err(broken)?;
            out.add_face_pcurve(face, edge, Curve2::Line(line), range)
                .map_err(broken)?;
        }
        faces.push(FaceUse {
            face,
            sense: Sense::Forward,
        });
    }
    let shell = out.add_shell(faces, t).map_err(broken)?;
    out.add_solid(shell).map_err(broken)?;
    Ok(out.build())
}

/// The quarter circle about `center` from `from` toward `to`, or the part of
/// it up to `angle`.
fn arc(
    center: Point3<f64>,
    from: Vector3<f64>,
    to: Vector3<f64>,
    radius: f64,
    range: (f64, f64),
) -> Result<(Curve3, (f64, f64)), BlendError> {
    let circle = Circle3::try_new(center, from, to, radius).map_err(broken)?;
    Ok((Curve3::Circle(circle), range))
}

/// A ball and three quarter rings, for rounds of radius `r` set back `s`.
fn round_patch(corner: &Corner, r: f64, s: f64) -> Result<Patch, BlendError> {
    use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_4, SQRT_2};
    let into = &corner.into;
    let low = r * (1.0 - FRAC_1_SQRT_2);
    let mut points = Vec::new();
    // Where round `j` ends: on the plane after it, on the one before it, and
    // halfway between.
    for j in 0..3 {
        points.push(corner.point(j, [s, 0.0, r]));
        points.push(corner.point(j, [s, r, 0.0]));
        points.push(corner.point(j, [s, low, low]));
    }
    let on = |j: usize, plane: usize| 3 * j + usize::from(plane != (j + 1) % 3);
    let middle = |j: usize| 3 * j + 2;
    let mut edges = Vec::new();
    let mut instead = Vec::new();
    for j in 0..3 {
        let (next, prev) = ((j + 1) % 3, (j + 2) % 3);
        let hub = corner.point(j, [s, r, r]);
        let (curve, range) = arc(hub, -into[next], -into[prev], r, (0.0, FRAC_PI_4))?;
        edges.push((curve.clone(), range, [on(j, next), middle(j)]));
        edges.push((curve, (FRAC_PI_4, FRAC_PI_2), [middle(j), on(j, prev)]));
        let whole = [points[on(j, next)], points[on(j, prev)]];
        instead.push((whole, vec![(2 * j, true), (2 * j + 1, true)]));
    }
    // Along each plane: where the ring touches it, and where the ball.
    for k in 0..3 {
        let (a, b) = ((k + 1) % 3, (k + 2) % 3);
        let quarter = (0.0, FRAC_PI_2);
        let hub = corner.point(k, [0.0, s, s]);
        let (curve, range) = arc(hub, -into[b], -into[a], s - r, quarter)?;
        edges.push((curve, range, [on(a, k), on(b, k)]));
        let hub = corner.point(k, [low, s, s]);
        let wide = s - r + r * FRAC_1_SQRT_2;
        let (curve, range) = arc(hub, -into[b], -into[a], wide, quarter)?;
        edges.push((curve, range, [middle(a), middle(b)]));
        // The two lines the cube left on the plane give way to the arc.
        let out = corner.point(k, [0.0, s, s]);
        instead.push(([points[on(a, k)], out], vec![(6 + 2 * k, true)]));
        instead.push(([out, points[on(b, k)]], Vec::new()));
    }
    // The half of round `j`'s end beside plane `k`, from the plane.
    let half = |j: usize, k: usize| {
        if k == (j + 1) % 3 {
            (2 * j, true)
        } else {
            (2 * j + 1, false)
        }
    };
    let back = |(edge, way): (usize, bool)| (edge, !way);
    let mut faces = Vec::new();
    for k in 0..3 {
        let (a, b) = ((k + 1) % 3, (k + 2) % 3);
        let hub = corner.point(k, [r, s, s]);
        let ring = Torus::try_new(hub, into[a], into[b], into[k], s - r, r).map_err(broken)?;
        let sides = vec![
            half(a, k),
            (7 + 2 * k, true),
            back(half(b, k)),
            (6 + 2 * k, false),
        ];
        faces.push(Side {
            surface: Surface::Torus(ring),
            sense: true,
            uses: sides,
            lines: Vec::new(),
        });
    }
    // Its seam and poles are on the ball's far side.
    let axis = (into[0] + into[1] + into[2]).normalize();
    let across = (into[0] - into[1]).normalize();
    let hub = corner.point(0, [s; 3]);
    let radius = SQRT_2 * (s - r) + r;
    let ball = Sphere::try_new(hub, axis, across, axis.cross(&across), radius).map_err(broken)?;
    faces.push(Side {
        surface: Surface::Sphere(ball),
        sense: true,
        uses: vec![(11, false), (9, false), (7, false)],
        lines: Vec::new(),
    });
    Ok(Patch {
        points,
        edges,
        faces,
        instead,
    })
}

/// Balls of `radius`, the corners closed by balls and rings.
pub(super) fn round(
    body: &Body,
    edges: &[EdgeId],
    radius: f64,
    setback: f64,
    t: &Tolerances,
) -> Result<Body, BlendError> {
    set_back(
        body,
        edges,
        [radius, setback],
        t,
        |body, edges| fillet(body, edges, radius, t),
        |corner| round_patch(corner, radius, setback),
    )
}
