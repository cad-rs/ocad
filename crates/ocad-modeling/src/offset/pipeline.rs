//! The staged offset with round joins: every point within the distance of the
//! walls is nearest to a face, an edge or a vertex, so the offset region is
//! the union of one closed piece per element.
//!
//! 1. slabs: each wall face swept along its normal;
//! 2. joins: a wedge at each edge the slabs open at, a ball sector at each
//!    vertex the wedges open at;
//! 3. arrangement: the solid and all the pieces split by one another;
//! 4. selection of the cells by the pieces that hold them;
//! 5. extraction of the boundary between kept and dropped cells.
//!
//! Neighbouring pieces share whole sides, so none meets another tangentially.
//!
//! With extended joins no joins are built: the slabs themselves run on, or
//! stop short, to where the moved faces meet each other and the openings.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use nalgebra::{Point2, Point3, Vector2, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{Circle2, Circle3, Curve2, Line2, Line3, Sphere, TrimmedCurve2};
use ocad_geomalgo::OffsetAccuracy;
use ocad_math::Tolerances;
use ocad_math::deterministic::atan2;
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, SolidId, VertexId};

use super::solid::{plane_with_normal, same_support_surface, sector_prism, thicken_single_face};
use super::{
    EntityRef, OffsetError, OffsetJoin, OffsetOptions, OffsetSheetRecord, SheetRole,
    base_surface_normal, plan_face,
};
use crate::boolean::Side;
use crate::builder::merge_cells;
use crate::extrude::extrude_profile;
use crate::operations::{ExtrudeOptions, Profile};

/// One closed piece of the offset region and the carrier it adds to the
/// result's boundary.
struct Piece {
    body: Body,
    carrier: Surface,
    source: FaceId,
    role: SheetRole,
}

/// A wall face as seen along one of its boundary edges.
struct WallSide {
    face: FaceId,
    /// Unit normal towards the offset side.
    normal: Vector3<f64>,
    /// Unit direction into the face, normal to the edge.
    inward: Vector3<f64>,
}

fn invalid(reason: &'static str) -> OffsetError {
    OffsetError::InvalidResult { reason }
}

fn missing(entity: EntityRef) -> OffsetError {
    OffsetError::MissingGeometry { entity }
}

/// The unit tangent of an edge at `parameter`.
fn unit_tangent(body: &Body, edge: EdgeId, parameter: f64) -> Result<Vector3<f64>, OffsetError> {
    let geometry = body
        .edge(edge)
        .map_err(|_| missing(EntityRef::Edge(edge)))?;
    geometry
        .curve
        .derivative(parameter)
        .ok()
        .and_then(|d| d.try_normalize(1.0e-300))
        .ok_or(missing(EntityRef::Edge(edge)))
}

/// Every wall and opening bordering each edge, seen at the edge's middle.
fn sides_by_edge(body: &Body, sign: f64) -> Result<BTreeMap<EdgeId, Vec<WallSide>>, OffsetError> {
    let mut sides: BTreeMap<EdgeId, Vec<WallSide>> = BTreeMap::new();
    for face in (0..body.topo().len_faces() as u32).map(FaceId) {
        for use_ in body.topo().iter_face_edge_uses(face) {
            let edge = body
                .edge(use_.edge)
                .map_err(|_| missing(EntityRef::Edge(use_.edge)))?;
            if edge.degenerated {
                continue;
            }
            let middle = 0.5 * (edge.range.0 + edge.range.1);
            let point = edge
                .curve
                .point(middle)
                .map_err(|_| missing(EntityRef::Edge(use_.edge)))?;
            let outward = ocad_topoalgo::face_normal_at(body, face, point)
                .ok_or(missing(EntityRef::Face(face)))?;
            let along = unit_tangent(body, use_.edge, middle)?;
            let along = if use_.sense.is_forward() {
                along
            } else {
                -along
            };
            sides.entry(use_.edge).or_default().push(WallSide {
                face,
                normal: outward * sign,
                inward: outward.cross(&along),
            });
        }
    }
    Ok(sides)
}

/// The wedges between two directions of one edge, none as wide as a half
/// turn. `None` for an edge that is not straight.
fn wedges(
    body: &Body,
    edge: EdgeId,
    from: Vector3<f64>,
    towards: Vector3<f64>,
    width: f64,
    radius: f64,
    tolerances: &Tolerances,
) -> Result<Option<Vec<Body>>, OffsetError> {
    let geometry = body
        .edge(edge)
        .map_err(|_| missing(EntityRef::Edge(edge)))?;
    if !matches!(geometry.curve, Curve3::Line(_)) {
        return Ok(None);
    }
    let end = |t: f64| {
        geometry
            .curve
            .point(t)
            .map_err(|_| missing(EntityRef::Edge(edge)))
    };
    let (a, b) = (end(geometry.range.0)?, end(geometry.range.1)?);
    let axis = from.cross(&towards).normalize();
    let start = if (b - a).dot(&axis) > 0.0 { a } else { b };
    let parts = if width > 0.75 * PI { 2 } else { 1 };
    let ray = |k: usize| {
        let (sin, cos) = (width * k as f64 / parts as f64).sin_cos();
        from * cos + axis.cross(&from) * sin
    };
    (0..parts)
        .map(|k| {
            // The sector is told by the normals of its two flat sides.
            sector_prism(
                start,
                axis,
                ray(k + 1).cross(&axis),
                axis.cross(&ray(k)),
                radius,
                (b - a).norm(),
                tolerances,
            )
        })
        .collect::<Result<Vec<_>, _>>()
        .map(Some)
}

/// The sector of a ball between the planes through its centre and each two
/// successive `corners`, which turn anticlockwise seen from outside.
fn ball_sector(
    centre: Point3<f64>,
    corners: &[Vector3<f64>],
    radius: f64,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    let build = || -> Result<Body, Box<dyn std::error::Error>> {
        let mut builder = BodyBuilder::new();
        let count = corners.len();
        let hub = builder.add_vertex(centre);
        let tips: Vec<VertexId> = corners
            .iter()
            .map(|c| builder.add_vertex(centre + c * radius))
            .collect();
        let mut spokes = Vec::new();
        let mut arcs = Vec::new();
        for (k, corner) in corners.iter().enumerate() {
            let next = (k + 1) % count;
            let line = Line3::try_new(centre, *corner)?;
            spokes.push(builder.add_edge(
                Curve3::Line(line),
                (0.0, radius),
                hub,
                tips[k],
                tolerances,
            )?);
            let axis = corner.cross(&corners[next]);
            let circle = Circle3::try_new(centre, *corner, axis.normalize().cross(corner), radius)?;
            let turn = atan2(axis.norm(), corner.dot(&corners[next]));
            arcs.push(builder.add_edge(
                Curve3::Circle(circle),
                (0.0, turn),
                tips[k],
                tips[next],
                tolerances,
            )?);
        }
        let ahead = |edge| EdgeUse {
            edge,
            sense: Sense::Forward,
        };
        let back = |edge| EdgeUse {
            edge,
            sense: Sense::Reversed,
        };
        let mut faces = Vec::new();
        for (k, corner) in corners.iter().enumerate() {
            let next = (k + 1) % count;
            let outward = corners[next].cross(corner);
            let Ok(plane) = plane_with_normal(centre, outward, *corner) else {
                continue;
            };
            faces.push(builder.add_face(
                Surface::Plane(plane),
                true,
                vec![Loop {
                    uses: vec![ahead(spokes[next]), back(arcs[k]), back(spokes[k])],
                }],
                tolerances,
            )?);
        }
        // The frame keeps the sphere's poles and seam clear of the sector.
        let middle = corners.iter().sum::<Vector3<f64>>().normalize();
        let pole = middle.cross(&corners[0]).normalize();
        let sphere = Sphere::try_new(centre, middle, pole.cross(&middle), pole, radius)?;
        faces.push(builder.add_face(
            Surface::Sphere(sphere),
            true,
            vec![Loop {
                uses: arcs.iter().map(|&arc| ahead(arc)).collect(),
            }],
            tolerances,
        )?);
        let uses = faces
            .into_iter()
            .map(|face| FaceUse {
                face,
                sense: Sense::Forward,
            })
            .collect();
        let shell = builder.add_shell(uses, tolerances)?;
        builder.add_solid(shell)?;
        Ok(builder.build())
    };
    build().map_err(|_| invalid("ball sector construction failed"))
}

/// The corners of the cone of directions leading away from every wall edge at
/// a vertex, anticlockwise about its middle.
fn normal_cone(edges: &[Vector3<f64>]) -> Vec<Vector3<f64>> {
    let mut corners: Vec<Vector3<f64>> = Vec::new();
    for (i, a) in edges.iter().enumerate() {
        for b in &edges[i + 1..] {
            let Some(corner) = a.cross(b).try_normalize(1.0e-9) else {
                continue;
            };
            for corner in [corner, -corner] {
                if edges.iter().all(|e| e.dot(&corner) <= 1.0e-9)
                    && corners.iter().all(|c| (c - corner).norm() > 1.0e-9)
                {
                    corners.push(corner);
                }
            }
        }
    }
    let Some(middle) = corners.iter().sum::<Vector3<f64>>().try_normalize(1.0e-9) else {
        return corners;
    };
    if let Some(&first) = corners.first() {
        let x = first - middle * first.dot(&middle);
        let y = middle.cross(&x);
        let angle = |c: &Vector3<f64>| atan2(c.dot(&y), c.dot(&x)).rem_euclid(TAU);
        corners[1..].sort_by(|a, b| angle(a).total_cmp(&angle(b)));
    }
    corners
}

/// The walls meeting at each vertex: the unit directions of their edges
/// leaving it, the sum of their normals, and whether one of them covers half
/// a turn or more there, which leaves the vertex nearest to no point off it.
#[derive(Default)]
struct Corner {
    edges: Vec<Vector3<f64>>,
    normals: Vector3<f64>,
    covered: bool,
    source: Option<FaceId>,
}

fn corners_of_walls(
    body: &Body,
    walls: &BTreeSet<FaceId>,
    sign: f64,
    tolerances: &Tolerances,
) -> Result<BTreeMap<VertexId, Corner>, OffsetError> {
    let mut corners: BTreeMap<VertexId, Corner> = BTreeMap::new();
    for &face in walls {
        let geometry = body
            .face(face)
            .map_err(|_| missing(EntityRef::Face(face)))?;
        let loops = body
            .topo()
            .face_loops(face)
            .ok_or(missing(EntityRef::Face(face)))?;
        for loop_ in loops {
            let count = loop_.uses.len();
            for (k, leaving) in loop_.uses.iter().enumerate() {
                let arriving = &loop_.uses[(k + count - 1) % count];
                let range = |use_: &EdgeUse| {
                    body.edge(use_.edge)
                        .map(|g| (g.range, g.degenerated))
                        .map_err(|_| missing(EntityRef::Edge(use_.edge)))
                };
                let ((r0, d0), (r1, d1)) = (range(arriving)?, range(leaving)?);
                let vertex = if leaving.sense.is_forward() {
                    body.topo().edge_start(leaving.edge)
                } else {
                    body.topo().edge_end(leaving.edge)
                }
                .ok_or(missing(EntityRef::Edge(leaving.edge)))?;
                let corner = corners.entry(vertex).or_default();
                if d0 || d1 {
                    corner.covered = true;
                    continue;
                }
                let out = if leaving.sense.is_forward() {
                    unit_tangent(body, leaving.edge, r1.0)?
                } else {
                    -unit_tangent(body, leaving.edge, r1.1)?
                };
                let back = if arriving.sense.is_forward() {
                    -unit_tangent(body, arriving.edge, r0.1)?
                } else {
                    unit_tangent(body, arriving.edge, r0.0)?
                };
                let point = body
                    .point(vertex)
                    .map_err(|_| missing(EntityRef::Vertex(vertex)))?;
                let natural = base_surface_normal(&geometry.surface, point, tolerances)?;
                let outward = body.face_outward_normal(face, natural);
                let turn = atan2(outward.dot(&out.cross(&back)), out.dot(&back)).rem_euclid(TAU);
                corner.covered |= !(1.0e-9..PI - 1.0e-9).contains(&turn);
                corner.normals += outward * sign;
                corner.source.get_or_insert(face);
                for edge in [out, back] {
                    if corner.edges.iter().all(|e| (e - edge).norm() > 1.0e-9) {
                        corner.edges.push(edge);
                    }
                }
            }
        }
    }
    Ok(corners)
}

/// The body between a face and its offset at `distance`.
fn slab(
    body: &Body,
    face: FaceId,
    distance: f64,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    thicken_single_face(
        body,
        face,
        distance.min(0.0),
        distance.max(0.0),
        options,
        tolerances,
    )
}

/// The slab of a flat face bounded by lines and circles, as an extrusion.
pub(super) fn upright_slab(
    body: &Body,
    face: FaceId,
    distance: f64,
    tolerances: &Tolerances,
) -> Option<Body> {
    let Surface::Plane(plane) = &body.face(face).ok()?.surface else {
        return None;
    };
    let normal = body.face_outward_normal(face, plane.normal());
    let flat = |v: Vector3<f64>| Vector2::new(v.dot(&plane.u_dir()), v.dot(&plane.v_dir()));
    let at = |p: Point3<f64>| Point2::from(flat(p - plane.origin()));
    let mut loops = Vec::new();
    for loop_ in body.topo().face_loops(face)? {
        let mut segments = Vec::new();
        for use_ in &loop_.uses {
            let edge = body.edge(use_.edge).ok()?;
            let (u1, u2) = edge.range;
            let (basis, u1, u2) = match &edge.curve {
                Curve3::Line(_) => {
                    let a = at(edge.curve.point(u1).ok()?);
                    let b = at(edge.curve.point(u2).ok()?);
                    let line = Line2::try_new(a, b - a).ok()?;
                    (Curve2::Line(line), 0.0, (b - a).norm())
                }
                Curve3::Circle(circle) => {
                    let (x, y) = (flat(circle.x_dir()), flat(circle.y_dir()));
                    let flat_circle =
                        Circle2::try_new(at(circle.center()), x, Some(y), circle.radius());
                    (Curve2::Circle(flat_circle.ok()?), u1, u2)
                }
                _ => return None,
            };
            segments.push(Curve2::Trimmed(Box::new(TrimmedCurve2 {
                basis,
                u1,
                u2,
                sense: use_.sense.is_forward(),
            })));
        }
        loops.push(segments);
    }
    let profile = Profile::new(plane.clone(), loops);
    let options = ExtrudeOptions::default();
    extrude_profile(
        &profile,
        normal * distance.signum(),
        distance.abs(),
        &options,
        tolerances,
    )
    .ok()
}

/// The pieces covering the points within `distance` of the `walls`, on the
/// outer side for a positive distance and inside the solid for a negative
/// one. `None` when an element needs a piece not built yet.
fn pieces(
    body: &Body,
    walls: &BTreeSet<FaceId>,
    distance: f64,
    tolerances: &Tolerances,
) -> Result<Option<Vec<Piece>>, OffsetError> {
    let (sign, radius) = (distance.signum(), distance.abs());
    let options = OffsetOptions {
        join: OffsetJoin::Round,
        certify: false,
    };
    // Only the faces with a slab built for them; the swept and free-form ones
    // are left to the direct constructions.
    let mut pieces = Vec::new();
    for &face in walls {
        let geometry = body
            .face(face)
            .map_err(|_| missing(EntityRef::Face(face)))?;
        if !matches!(geometry.surface, Surface::Plane(_) | Surface::Cylinder(_)) {
            return Ok(None);
        }
        let plan = plan_face(body, face, distance, &options, tolerances)?;
        pieces.push(Piece {
            body: slab(body, face, distance, &options, tolerances)?,
            carrier: plan.offset_surface,
            source: face,
            role: SheetRole::OffsetFace {
                source: face,
                displacement: distance,
                class: plan.class,
            },
        });
    }
    // The vertices whose edges have a wedge beside an opening.
    let mut open_ended = BTreeSet::new();
    for (edge, sides) in sides_by_edge(body, sign)? {
        let [first, second] = &sides[..] else {
            return Ok(None);
        };
        if first.face == second.face {
            continue;
        }
        let (wall, from, towards, width) =
            match (walls.contains(&first.face), walls.contains(&second.face)) {
                (false, false) => continue,
                (true, true) => {
                    if second.inward.dot(&first.normal) >= -1.0e-9 {
                        continue;
                    }
                    let (from, towards) = (first.normal, second.normal);
                    let width = atan2(from.cross(&towards).norm(), from.dot(&towards));
                    (first, from, towards, width)
                }
                (wall_first, _) => {
                    let (wall, opening) = if wall_first {
                        (first, second)
                    } else {
                        (second, first)
                    };
                    let turn = atan2(
                        opening.inward.dot(&wall.normal),
                        opening.inward.dot(&wall.inward),
                    )
                    .rem_euclid(TAU);
                    let width = turn.min(PI + FRAC_PI_2) - FRAC_PI_2;
                    if width <= 1.0e-9 {
                        continue;
                    }
                    open_ended.extend(body.topo().edge_start(edge));
                    open_ended.extend(body.topo().edge_end(edge));
                    (wall, wall.normal, -wall.inward, width)
                }
            };
        let Some(bodies) = wedges(body, edge, from, towards, width, radius, tolerances)? else {
            return Ok(None);
        };
        for wedge in bodies {
            let carrier = (0..wedge.topo().len_faces() as u32)
                .filter_map(|k| wedge.face(FaceId(k)).ok())
                .map(|g| g.surface.clone())
                .find(|s| matches!(s, Surface::Cylinder(_)))
                .ok_or(invalid("wedge has no round face"))?;
            pieces.push(Piece {
                body: wedge,
                carrier,
                source: wall.face,
                role: SheetRole::RoundEdge { edge },
            });
        }
    }
    for (vertex, corner) in corners_of_walls(body, walls, sign, tolerances)? {
        let Some(source) = corner.source.filter(|_| !corner.covered) else {
            continue;
        };
        let cone = normal_cone(&corner.edges);
        if cone.len() < 3 {
            if open_ended.contains(&vertex) {
                return Ok(None);
            }
            continue;
        }
        if cone.iter().sum::<Vector3<f64>>().dot(&corner.normals) <= 0.0 {
            continue;
        }
        let centre = body
            .point(vertex)
            .map_err(|_| missing(EntityRef::Vertex(vertex)))?;
        let sector = ball_sector(centre, &cone, radius, tolerances)?;
        let carrier = (0..sector.topo().len_faces() as u32)
            .filter_map(|k| sector.face(FaceId(k)).ok())
            .map(|g| g.surface.clone())
            .find(|s| matches!(s, Surface::Sphere(_)))
            .ok_or(invalid("ball sector has no round face"))?;
        pieces.push(Piece {
            body: sector,
            carrier,
            source,
            role: SheetRole::RoundVertex { vertex },
        });
    }
    Ok(Some(pieces))
}

fn bodies(pieces: &[Piece]) -> Vec<&Body> {
    pieces.iter().map(|piece| &piece.body).collect()
}

/// Splits the solid and the pieces by one another and keeps the cells of the
/// offset solid: everything for growth, the solid clear of all pieces for
/// shrinking.
fn arranged(
    body: &Body,
    pieces: &[&Body],
    grows: bool,
    tolerances: &Tolerances,
) -> Result<Body, OffsetError> {
    let operands: Vec<&Body> = std::iter::once(body)
        .chain(pieces.iter().copied())
        .collect();
    let keep =
        |holders: &BTreeSet<Side>| grows || (holders.len() == 1 && holders.contains(&Side::A));
    merge_cells(&operands, &keep, tolerances).map_err(|error| {
        crate::trace!("offset", "arrangement rejected: {error}");
        invalid("offset arrangement failed")
    })
}

/// How far the moved wall reaches past an edge of its own face, towards the
/// far side of the edge, for the moved faces to meet: on the bisecting plane
/// of two walls, or in the surface of an opening. `None` where they never do.
fn reach(wall: &WallSide, other: &WallSide, opening: bool, thickness: f64) -> Option<f64> {
    let turn = atan2(
        other.inward.dot(&wall.normal),
        other.inward.dot(&wall.inward),
    )
    .rem_euclid(TAU);
    let turn = if opening {
        turn
    } else if turn <= PI + 1.0e-9 {
        // The slabs of a convex edge overlap as they are.
        return Some(0.0);
    } else {
        0.5 * turn
    };
    let (sin, cos) = turn.sin_cos();
    if sin.abs() < 1.0e-3 {
        return None;
    }
    let reach = -thickness * cos / sin;
    Some(if reach.abs() < 1.0e-9 * thickness {
        0.0
    } else {
        reach
    })
}

/// The slab under a flat face, its far side's edges moved out by `reaches`.
/// `None` for a face not bounded by straight edges, or whose far side the
/// moves turn over.
fn flared_slab(
    body: &Body,
    face: FaceId,
    normal: Vector3<f64>,
    thickness: f64,
    reaches: &BTreeMap<EdgeId, f64>,
    tolerances: &Tolerances,
) -> Result<Option<Body>, OffsetError> {
    let loops = body
        .topo()
        .face_loops(face)
        .ok_or(missing(EntityRef::Face(face)))?;
    let Surface::Plane(plane) = &body
        .face(face)
        .map_err(|_| missing(EntityRef::Face(face)))?
        .surface
    else {
        return Ok(None);
    };
    let outside = body.face_outward_normal(face, plane.normal()).dot(&normal) > 0.0;
    // Each loop's corners, near and far, run with the face on the left seen
    // against `normal`: the face's own way round is that seen from outside.
    let mut outlines = Vec::new();
    for loop_ in loops {
        let mut sides = Vec::new();
        let mut uses = loop_.uses.clone();
        if outside {
            uses.reverse();
            for use_ in &mut uses {
                use_.sense = use_.sense.flipped();
            }
        }
        for use_ in &uses {
            let geometry = body
                .edge(use_.edge)
                .map_err(|_| missing(EntityRef::Edge(use_.edge)))?;
            if !matches!(geometry.curve, Curve3::Line(_)) {
                return Ok(None);
            }
            let (at, sign) = if use_.sense.is_forward() {
                (geometry.range.0, 1.0)
            } else {
                (geometry.range.1, -1.0)
            };
            let start = geometry
                .curve
                .point(at)
                .map_err(|_| missing(EntityRef::Edge(use_.edge)))?;
            let along = unit_tangent(body, use_.edge, at)? * sign;
            let out = normal.cross(&along);
            let moved = reaches.get(&use_.edge).copied().unwrap_or(0.0);
            sides.push((start, along, out, moved));
        }
        let count = sides.len();
        let mut outline = Vec::new();
        for k in 0..count {
            let (start, along, out, moved) = sides[k];
            let (_, before, out_before, moved_before) = sides[(k + count - 1) % count];
            let sin =
                before.cross(&along).dot(&out.cross(&along)).signum() * before.cross(&along).norm();
            let slide = if sin.abs() > 1.0e-9 {
                // Along this side to where the two moved lines cross.
                (moved_before - moved * out.dot(&out_before)) / along.dot(&out_before)
            } else if (moved - moved_before).abs() <= tolerances.linear {
                0.0
            } else {
                return Ok(None);
            };
            let near = start;
            let far = start + out * moved + along * slide + normal * thickness;
            outline.push((near, far));
        }
        for k in 0..count {
            let next = (k + 1) % count;
            if (outline[next].1 - outline[k].1).dot(&sides[k].1) <= tolerances.linear {
                return Ok(None);
            }
        }
        outlines.push(outline);
    }
    let build = || -> Result<Body, Box<dyn std::error::Error>> {
        let mut builder = BodyBuilder::new();
        let straight = |builder: &mut BodyBuilder,
                        (p, from): (Point3<f64>, VertexId),
                        (q, to): (Point3<f64>, VertexId)|
         -> Result<EdgeId, Box<dyn std::error::Error>> {
            let line = Line3::try_new(p, (q - p).normalize())?;
            Ok(builder.add_edge(
                Curve3::Line(line),
                (0.0, (q - p).norm()),
                from,
                to,
                tolerances,
            )?)
        };
        let mut faces = Vec::new();
        let (mut near_loops, mut far_loops) = (Vec::new(), Vec::new());
        for outline in &outlines {
            let count = outline.len();
            let corners: Vec<_> = outline
                .iter()
                .map(|&(near, far)| {
                    (
                        (near, builder.add_vertex(near)),
                        (far, builder.add_vertex(far)),
                    )
                })
                .collect();
            let (mut near, mut far, mut rise) = (Vec::new(), Vec::new(), Vec::new());
            for k in 0..count {
                let next = (k + 1) % count;
                near.push(straight(&mut builder, corners[k].0, corners[next].0)?);
                far.push(straight(&mut builder, corners[k].1, corners[next].1)?);
                rise.push(straight(&mut builder, corners[k].0, corners[k].1)?);
            }
            let use_ = |edge, sense| EdgeUse { edge, sense };
            for k in 0..count {
                let next = (k + 1) % count;
                let along = outline[next].0 - outline[k].0;
                let outward = (outline[k].1 - outline[k].0).cross(&along);
                let plane = plane_with_normal(outline[k].0, outward, along)
                    .map_err(|_| "a side of the slab is degenerate")?;
                faces.push(builder.add_face(
                    Surface::Plane(plane),
                    true,
                    vec![Loop {
                        uses: vec![
                            use_(rise[k], Sense::Forward),
                            use_(far[k], Sense::Forward),
                            use_(rise[next], Sense::Reversed),
                            use_(near[k], Sense::Reversed),
                        ],
                    }],
                    tolerances,
                )?);
            }
            near_loops.push(Loop {
                uses: near.iter().map(|&e| use_(e, Sense::Forward)).collect(),
            });
            far_loops.push(Loop {
                uses: far
                    .iter()
                    .rev()
                    .map(|&e| use_(e, Sense::Reversed))
                    .collect(),
            });
        }
        let first = &outlines[0];
        let across = first[1].0 - first[0].0;
        for (origin, outward, loops) in [
            (first[0].0, -normal, near_loops),
            (first[0].1, normal, far_loops),
        ] {
            let plane = plane_with_normal(origin, outward, across)
                .map_err(|_| "a side of the slab is degenerate")?;
            faces.push(builder.add_face(Surface::Plane(plane), true, loops, tolerances)?);
        }
        let uses = faces
            .into_iter()
            .map(|face| FaceUse {
                face,
                sense: Sense::Forward,
            })
            .collect();
        let shell = builder.add_shell(uses, tolerances)?;
        builder.add_solid(shell)?;
        Ok(builder.build())
    };
    build()
        .map(Some)
        .map_err(|_| invalid("slab construction failed"))
}

/// The solid the `faces` sweep as they move by `distance`, their moved faces
/// run on or stopped to meet at the edges they share. `None` when a face needs
/// a slab not built yet.
pub(super) fn thickened(
    body: &Body,
    faces: &BTreeSet<FaceId>,
    distance: f64,
    tolerances: &Tolerances,
) -> Result<Option<Body>, OffsetError> {
    let mut reaches: BTreeMap<FaceId, BTreeMap<EdgeId, f64>> = BTreeMap::new();
    let mut normals: BTreeMap<FaceId, Vector3<f64>> = BTreeMap::new();
    for (edge, sides) in sides_by_edge(body, distance.signum())? {
        for side in &sides {
            normals.insert(side.face, side.normal);
        }
        let [first, second] = &sides[..] else {
            return Ok(None);
        };
        if first.face == second.face || ![first, second].iter().all(|s| faces.contains(&s.face)) {
            continue;
        }
        for (wall, other) in [(first, second), (second, first)] {
            // Both slabs end in the plane halfway between the faces.
            let turn = atan2(
                other.inward.dot(&wall.normal),
                other.inward.dot(&wall.inward),
            )
            .rem_euclid(TAU);
            let (sin, cos) = (0.5 * turn).sin_cos();
            if sin.abs() < 1.0e-3 {
                return Ok(None);
            }
            let moved = -distance.abs() * cos / sin;
            if moved.abs() > 1.0e-9 * distance.abs() {
                reaches.entry(wall.face).or_default().insert(edge, moved);
            }
        }
    }
    let options = OffsetOptions {
        join: OffsetJoin::Sharp,
        certify: false,
    };
    let mut slabs = Vec::new();
    for &face in faces {
        let geometry = body
            .face(face)
            .map_err(|_| missing(EntityRef::Face(face)))?;
        slabs.push(
            match (&geometry.surface, reaches.get(&face), normals.get(&face)) {
                (Surface::Plane(_), Some(reaches), Some(&normal)) => {
                    let thickness = distance.abs();
                    let Some(slab) =
                        flared_slab(body, face, normal, thickness, reaches, tolerances)?
                    else {
                        return Ok(None);
                    };
                    slab
                }
                (_, None, _) => slab(body, face, distance, &options, tolerances)?,
                _ => return Ok(None),
            },
        );
    }
    let operands: Vec<&Body> = slabs.iter().collect();
    let result = merge_cells(&operands, &|_| true, tolerances).map_err(|error| {
        crate::trace!("offset", "arrangement rejected: {error}");
        invalid("thickened faces do not join")
    })?;
    super::validate_closed_result(&result, tolerances)?;
    Ok(Some(result))
}

/// What is left of the solid when every wall moves in by `thickness` and the
/// moved faces run on to meet each other and the openings. `None` when a wall
/// needs a slab not built yet.
pub(super) fn extended_cavity(
    body: &Body,
    walls: &BTreeSet<FaceId>,
    thickness: f64,
    tolerances: &Tolerances,
) -> Result<Option<Body>, OffsetError> {
    let mut reaches: BTreeMap<FaceId, BTreeMap<EdgeId, f64>> = BTreeMap::new();
    let mut normals: BTreeMap<FaceId, Vector3<f64>> = BTreeMap::new();
    for (edge, sides) in sides_by_edge(body, -1.0)? {
        let [first, second] = &sides[..] else {
            return Ok(None);
        };
        if first.face == second.face {
            continue;
        }
        for (wall, other) in [(first, second), (second, first)] {
            if !walls.contains(&wall.face) {
                continue;
            }
            normals.insert(wall.face, wall.normal);
            let opening = !walls.contains(&other.face);
            match reach(wall, other, opening, thickness) {
                Some(0.0) => {}
                Some(moved) => {
                    reaches.entry(wall.face).or_default().insert(edge, moved);
                }
                None => return Ok(None),
            }
        }
    }
    let options = OffsetOptions {
        join: OffsetJoin::Sharp,
        certify: false,
    };
    let mut slabs = Vec::new();
    for &face in walls {
        let geometry = body
            .face(face)
            .map_err(|_| missing(EntityRef::Face(face)))?;
        let slab = match (&geometry.surface, reaches.get(&face), normals.get(&face)) {
            (Surface::Plane(_), Some(reaches), Some(&normal)) => {
                let slab = flared_slab(body, face, normal, thickness, reaches, tolerances)?;
                let Some(slab) = slab else { return Ok(None) };
                slab
            }
            (Surface::Plane(_) | Surface::Cylinder(_), None, _) => {
                slab(body, face, -thickness, &options, tolerances)?
            }
            _ => return Ok(None),
        };
        slabs.push(slab);
    }
    let left = arranged(body, &slabs.iter().collect::<Vec<_>>(), false, tolerances)?;
    if left.topo().len_solids() == 0 {
        return Err(OffsetError::NoCavity { thickness });
    }
    Ok(Some(left))
}

/// The solid with every face moved in by `thickness`, the moved faces run on
/// to meet and those that close up gone. `None` when a face needs a slab not
/// built yet.
pub(super) fn sharp_shrink(
    body: &Body,
    thickness: f64,
    tolerances: &Tolerances,
) -> Result<Option<(Body, Vec<OffsetSheetRecord>)>, OffsetError> {
    let faces: BTreeSet<FaceId> = (0..body.topo().len_faces() as u32).map(FaceId).collect();
    let Some(result) = extended_cavity(body, &faces, thickness, tolerances)? else {
        return Ok(None);
    };
    match result.topo().len_solids() {
        1 => {}
        components => return Err(OffsetError::DisconnectedResult { components }),
    }
    super::validate_closed_result(&result, tolerances)?;
    let options = OffsetOptions {
        join: OffsetJoin::Sharp,
        certify: false,
    };
    let mut records = Vec::new();
    for output_face in (0..result.topo().len_faces() as u32).map(FaceId) {
        let geometry = result
            .face(output_face)
            .map_err(|_| missing(EntityRef::Face(output_face)))?;
        let (source, class) = faces
            .iter()
            .find_map(|&face| {
                let plan = plan_face(body, face, -thickness, &options, tolerances).ok()?;
                same_support_surface(&geometry.surface, &plan.offset_surface, tolerances)
                    .then_some((face, plan.class))
            })
            .ok_or(invalid("offset face comes from no wall"))?;
        records.push(OffsetSheetRecord {
            output_face,
            source_face: source,
            role: SheetRole::OffsetFace {
                source,
                displacement: -thickness,
                class,
            },
            accuracy: OffsetAccuracy::Exact,
            bound: 0.0,
            tolerance: geometry.tolerance,
        });
    }
    Ok(Some((result, records)))
}

/// What is left of the solid at `thickness` and more from every wall.
/// `None` when an element needs a piece not built yet.
pub(super) fn cavity(
    body: &Body,
    walls: &BTreeSet<FaceId>,
    thickness: f64,
    tolerances: &Tolerances,
) -> Result<Option<Body>, OffsetError> {
    let Some(pieces) = pieces(body, walls, -thickness, tolerances)? else {
        return Ok(None);
    };
    let left = arranged(body, &bodies(&pieces), false, tolerances)?;
    if left.topo().len_solids() == 0 {
        return Err(OffsetError::NoCavity { thickness });
    }
    Ok(Some(left))
}

/// The solid with every face offset by `distance` and round joins. `None`
/// when an element needs a piece not built yet.
pub(super) fn round_offset(
    body: &Body,
    distance: f64,
    tolerances: &Tolerances,
) -> Result<Option<(Body, Vec<OffsetSheetRecord>)>, OffsetError> {
    let walls: BTreeSet<FaceId> = body
        .solid_all_faces(SolidId(0))
        .map_err(|_| missing(EntityRef::Solid(SolidId(0))))?
        .iter()
        .map(|use_| use_.face)
        .collect();
    let Some(pieces) = pieces(body, &walls, distance, tolerances)? else {
        return Ok(None);
    };
    let result = arranged(body, &bodies(&pieces), distance > 0.0, tolerances)?;
    match result.topo().len_solids() {
        0 => return Err(OffsetError::NoMaterial { distance }),
        1 => {}
        components => return Err(OffsetError::DisconnectedResult { components }),
    }
    super::validate_closed_result(&result, tolerances)?;
    let mut records = Vec::new();
    for output_face in (0..result.topo().len_faces() as u32).map(FaceId) {
        let geometry = result
            .face(output_face)
            .map_err(|_| missing(EntityRef::Face(output_face)))?;
        let piece = pieces
            .iter()
            .find(|piece| same_support_surface(&geometry.surface, &piece.carrier, tolerances))
            .ok_or(invalid("offset face comes from no piece"))?;
        records.push(OffsetSheetRecord {
            output_face,
            source_face: piece.source,
            role: piece.role.clone(),
            accuracy: OffsetAccuracy::Exact,
            bound: 0.0,
            tolerance: geometry.tolerance,
        });
    }
    Ok(Some((result, records)))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::super::{ShellOptions, ThickenSide, offset_solid, shell, thicken};
    use super::*;
    use ocad_topoalgo::solid_volume;

    const T: Tolerances = Tolerances {
        linear: 1.0e-7,
        angular: 1.0e-12,
    };
    const ROUND: OffsetOptions = OffsetOptions {
        join: OffsetJoin::Round,
        certify: false,
    };

    /// Arms 8 × 3 and 3 × 7 on a common 3 × 3 foot, 4 high.
    fn l_prism() -> Body {
        let outline = [(0., 0.), (8., 0.), (8., 3.), (3., 3.), (3., 7.), (0., 7.)]
            .map(|(x, y)| Point3::new(x, y, 0.0));
        super::super::solid::polygon_prism(&outline, Vector3::z(), 4.0, &T).unwrap()
    }

    fn volume(body: &Body) -> f64 {
        solid_volume(body, SolidId(0), &T).unwrap()
    }

    /// Volume of a box grown by `d` with round joins.
    fn grown(w: f64, b: f64, h: f64, d: f64) -> f64 {
        w * b * h
            + 2.0 * d * (w * b + b * h + h * w)
            + PI * d * d * (w + b + h)
            + 4.0 / 3.0 * PI * d.powi(3)
    }

    /// The prism's section `t` from its sides: the arms less `t` all round,
    /// and what a round about the inner edge leaves of the corner square.
    fn inner_section(t: f64) -> f64 {
        let u = 3.0 - 2.0 * t;
        (8.0 - 2.0 * t) * u + u * (7.0 - 2.0 * t) - u * u + (1.0 - PI / 4.0) * t * t
    }

    #[test]
    fn l_prism_grows_round_with_a_sharp_inner_edge() {
        let d = 0.8;
        let result = offset_solid(&l_prism(), d, &ROUND, &T).unwrap();
        // The arms' overlap past the foot is a square bar where the foot's
        // own growth has a quarter round and two eighths of a ball.
        let k = 1.0 - PI / 4.0;
        let want = grown(8.0, 3.0, 4.0, d) + grown(3.0, 7.0, 4.0, d)
            - grown(3.0, 3.0, 4.0, d)
            - k * (4.0 * d * d + 4.0 / 3.0 * d.powi(3));
        let got = volume(&result);
        assert!((got - want).abs() < 1.0e-6, "{got} against {want}");
    }

    #[test]
    fn a_turned_prism_grows_as_it_does_upright() {
        let (w, b, h, d) = (
            8.297863633945543,
            9.586333521245809,
            7.190499523380084,
            0.6191014696371469,
        );
        let a = 2.933310996890773;
        let x = Vector3::new(0.68467639440309, -0.538747126482722, 0.4908867167216832);
        let y = Vector3::new(
            0.5667104431243378,
            -0.030010872782513243,
            -0.8233702819319195,
        );
        let z = Vector3::new(0.45832031222825037, 0.8419328246489988, 0.28476588661136626);
        let o = Point3::new(-23.3932293699614, 6.488744364759484, -28.591456354280965);
        let outline = [(0., 0.), (w, 0.), (w, a), (a, a), (a, b), (0., b)];
        let k = 1.0 - PI / 4.0;
        let want = grown(w, a, h, d) + grown(a, b, h, d)
            - grown(a, a, h, d)
            - k * (h * d * d + 4.0 / 3.0 * d.powi(3));
        let turned = outline.map(|(u, v)| o + x * u + y * v);
        let prism = super::super::solid::polygon_prism(&turned, z, h, &T).unwrap();
        let got = volume(&offset_solid(&prism, d, &ROUND, &T).unwrap());
        assert!((got - want).abs() < 1.0e-5, "{got} against {want}");
    }

    #[test]
    fn l_prism_shrinks_with_a_round_about_its_inner_edge() {
        let d = 0.5;
        let result = offset_solid(&l_prism(), -d, &ROUND, &T).unwrap();
        let want = 3.0 * inner_section(d);
        let got = volume(&result);
        assert!((got - want).abs() < 1.0e-6, "{got} against {want}");
    }

    /// The prism open at one arm's inner wall: the other's cavity has a sharp
    /// corner, and the wall ends flush with the opening.
    #[test]
    fn l_prism_open_at_its_step_has_a_sharp_cavity() {
        let body = l_prism();
        let step = (0..8)
            .map(FaceId)
            .find(|&f| match &body.face(f).unwrap().surface {
                Surface::Plane(p) => {
                    p.normal().y.abs() > 0.9 && (p.origin().y - 3.0).abs() < 1.0e-9
                }
                _ => false,
            })
            .unwrap();
        let t = 0.5;
        let got = volume(&shell(&body, &[step], t, &ShellOptions::default(), &T).unwrap());
        let cavity = 3.0 * (7.0 * 2.5 + 2.0 * 3.5);
        let whole = 4.0 * (24.0 + 21.0 - 9.0);
        assert!((got - (whole - cavity)).abs() < 1.0e-6, "{got}");
    }

    /// A step prism whose wall leans back from the step or over it, open at
    /// the step: the wall's inner face runs to the step's plane.
    #[test]
    fn a_leaning_wall_ends_flush_with_the_opening() {
        let (a, c, low, high, w, t) = (10.0, 5.0, 3.0, 6.0, 4.0, 0.4);
        for lean in [0.75 * PI, 0.25 * PI] {
            let shift = (high - low) / lean.tan();
            let outline = [
                (0., 0.),
                (a, 0.),
                (a, low),
                (c, low),
                (c + shift, high),
                (0., high),
            ]
            .map(|(x, y)| Point3::new(x, y, 0.0));
            let body = super::super::solid::polygon_prism(&outline, Vector3::z(), w, &T).unwrap();
            let step = (0..8)
                .map(FaceId)
                .find(|&f| match &body.face(f).unwrap().surface {
                    Surface::Plane(p) => {
                        p.normal().y.abs() > 0.99 && (p.origin().y - low).abs() < 1.0e-9
                    }
                    _ => false,
                })
                .unwrap();
            let foot = c - t / lean.sin();
            let head = foot + (high - t - low) / lean.tan();
            let section = (a - 2.0 * t) * (low - t) + (0.5 * (foot + head) - t) * (high - t - low);
            let want = volume(&body) - section * (w - 2.0 * t);
            let got = volume(&shell(&body, &[step], t, &ShellOptions::default(), &T).unwrap());
            assert!((got - want).abs() < 1.0e-6, "{lean}: {got} against {want}");
        }
    }

    /// Openings that share an edge leave no wall between them.
    #[test]
    fn a_box_open_at_two_neighbours_or_two_ends() {
        let outline =
            [(0., 0.), (10., 0.), (10., 8.), (0., 8.)].map(|(x, y)| Point3::new(x, y, 0.0));
        let body = super::super::solid::polygon_prism(&outline, Vector3::z(), 6.0, &T).unwrap();
        let facing = |towards: Vector3<f64>| {
            (0..6)
                .map(FaceId)
                .find(|&f| match &body.face(f).unwrap().surface {
                    Surface::Plane(p) => {
                        body.face_outward_normal(f, p.normal()).dot(&towards) > 0.9
                    }
                    _ => false,
                })
                .unwrap()
        };
        let top = facing(Vector3::z());
        for (other, cavity) in [
            (facing(Vector3::x()), 9.0 * 6.0 * 5.0),
            (facing(-Vector3::z()), 8.0 * 6.0 * 6.0),
        ] {
            let result = shell(&body, &[top, other], 1.0, &ShellOptions::default(), &T);
            let got = volume(&result.unwrap());
            assert!((got - (480.0 - cavity)).abs() < 1.0e-6, "{got}");
        }
    }

    const TURNED: [[[f64; 3]; 4]; 6] = [
        [
            [3.553680010654535, -2.766778270340171, -0.9786293254396945],
            [0.46990478563733706, 0.8622919954415722, 0.18879090823585779],
            [
                0.8714278720964972,
                -0.48725702384508307,
                0.05651598399570906,
            ],
            [
                0.14072297669001818,
                0.13796052809055176,
                -0.9803896860537022,
            ],
        ],
        [
            [-47.24663221198879, 27.17661317012922, -14.775077290491316],
            [-0.8207652352998545, 0.569074526266654, 0.04998611884871765],
            [-0.5552464241637634, -0.774113813253557, -0.3040546210525199],
            [
                -0.13433479436292342,
                -0.27731207634075494,
                0.9513423018761705,
            ],
        ],
        [
            [-1.3579167730467567, 3.4114301317525015, -3.358438149972657],
            [0.2632276051545853, 0.8438865171060755, 0.46751125561975415],
            [
                -0.9344625456700056,
                0.34347128498427915,
                -0.09384682802940594,
            ],
            [
                -0.23977276455951893,
                -0.4121686822622814,
                0.8789914668173179,
            ],
        ],
        [
            [22.10524397975101, -8.158760945852368, 32.68440243762306],
            [0.3150451201172713, -0.799841095349742, 0.5108823685350857],
            [
                -0.9358762775060626,
                -0.1723467552187649,
                0.30729820885738723,
            ],
            [
                -0.15774081745600715,
                -0.5749354904293943,
                -0.8028493111120059,
            ],
        ],
        [
            [3.276933687757518, -3.9991940211338592, 4.243141567615128],
            [
                -0.0030333843428316243,
                0.9876822155041283,
                0.1564437271234777,
            ],
            [
                0.9736421812861693,
                0.038596078629921315,
                -0.22479156019455676,
            ],
            [
                -0.22806074059280512,
                0.15163833252594616,
                -0.9617661434616065,
            ],
        ],
        [
            [5.4488845054511, -7.707212184349703, 34.40296423094232],
            [0.4493125891032409, 0.33719274038998204, 0.8272963514374013],
            [0.4097832179141315, 0.7450826603752307, -0.5262409557646648],
            [-0.7938487964274314, 0.5754588473874243, 0.19659909301483425],
        ],
    ];

    /// The cavity of a drilled plate stops a wall short of the bore.
    #[test]
    fn a_drilled_plate_opens_at_its_face() {
        use crate::boolean::{BoolOp, boolean, test_bodies::cylinder_body};
        let outline =
            [(0., 0.), (10., 0.), (10., 4.), (0., 4.)].map(|(x, y)| Point3::new(x, y, 0.0));
        let plate = super::super::solid::polygon_prism(&outline, Vector3::z(), 2.0, &T).unwrap();
        // One with its bore in two halves, one with a single seam.
        let halves = boolean(
            BoolOp::Cut,
            &plate,
            &cylinder_body(5.0, 2.0, 1.0, -1.0, 3.0),
            &T,
        )
        .unwrap();
        let mut bodies = vec![halves];
        for frame in TURNED {
            let [at, x, y, z] = frame.map(Vector3::from);
            let plane = ocad_geom::Plane::try_new(at.into(), x, y).unwrap();
            let line = |a: [f64; 2], b: [f64; 2]| {
                let (a, b) = (Point2::from(a), Point2::from(b));
                Curve2::Trimmed(Box::new(TrimmedCurve2 {
                    basis: Curve2::Line(Line2::try_new(a, b - a).unwrap()),
                    u1: 0.0,
                    u2: (b - a).norm(),
                    sense: true,
                }))
            };
            let corners = [[0., 0.], [10., 0.], [10., 4.], [0., 4.]];
            let outer = (0..4)
                .map(|k| line(corners[k], corners[(k + 1) % 4]))
                .collect();
            let bore = Circle2::try_new([5.0, 2.0].into(), Vector2::x(), None, 1.0);
            let hole = vec![Curve2::Circle(bore.unwrap())];
            let profile = Profile::new(plane, vec![outer, hole]);
            bodies.push(extrude_profile(&profile, z, 2.0, &ExtrudeOptions::default(), &T).unwrap());
        }
        let want = 2.0 * (40.0 - PI) - 1.6 * (9.2 * 3.2 - PI * 1.96);
        for (k, body) in bodies.iter().enumerate() {
            let is_end = |&f: &FaceId| {
                body.topo().face_loops(f).unwrap().len() == 2
                    && matches!(body.face(f).unwrap().surface, Surface::Plane(_))
            };
            let open = (0..body.topo().len_faces() as u32)
                .map(FaceId)
                .rfind(is_end)
                .unwrap();
            let result = shell(body, &[open], 0.4, &ShellOptions::default(), &T);
            let got = volume(&result.unwrap_or_else(|e| panic!("{k}: {e}")));
            assert!((got - want).abs() < 1.0e-6, "{k}: {got} against {want}");
        }
    }

    /// A cone open at its base keeps an even wall up to its apex.
    #[test]
    fn a_cone_opens_at_its_base() {
        for (radius, height, t) in [
            (3.066788346850148, 5.066763852925367, 0.5477599987625191),
            (6.717966001291812, 6.963226649901898, 1.2063432675960017),
            (4.536547583096613, 5.017387778205908, 0.41457823310199304),
            (6.434543401816543, 5.197666389845589, 0.7963227012869626),
        ] {
            let body = ocad_build::prim::cone_solid(radius, 0.0, height).unwrap();
            let base = (0..body.topo().len_faces() as u32)
                .map(FaceId)
                .find(|&f| matches!(body.face(f).unwrap().surface, Surface::Plane(_)))
                .unwrap();
            let inner = radius - t * radius.hypot(height) / height;
            let ratio = inner / radius;
            let want = PI / 3.0 * radius * radius * height * (1.0 - ratio.powi(3));
            let result = shell(&body, &[base], t, &ShellOptions::default(), &T);
            let got = volume(&result.unwrap_or_else(|e| panic!("{radius}: {e}")));
            assert!(
                (got - want).abs() < 1.0e-6,
                "{radius}: {got} against {want}"
            );
        }
    }

    /// A chamfered box shrunk until the chamfer closes is a plain box.
    #[test]
    fn a_chamfer_closes_as_its_box_shrinks() {
        let corners = [[0.0, 0.0], [4.0, 0.0], [4.0, 2.4], [3.4, 3.0], [0.0, 3.0]];
        let at = |k: usize| Point2::new(corners[k % 5][0], corners[k % 5][1]);
        let sides = (0..5)
            .map(|k| {
                let (a, b) = (at(k), at(k + 1));
                Curve2::Trimmed(Box::new(TrimmedCurve2 {
                    basis: Curve2::Line(Line2::try_new(a, b - a).unwrap()),
                    u1: 0.0,
                    u2: (b - a).norm(),
                    sense: true,
                }))
            })
            .collect();
        let plane =
            ocad_geom::Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
        let body = extrude_profile(
            &Profile::new(plane, vec![sides]),
            Vector3::z(),
            2.5,
            &ExtrudeOptions::default(),
            &T,
        )
        .unwrap();
        let options = OffsetOptions {
            join: OffsetJoin::Sharp,
            certify: false,
        };
        for t in [0.9f64, 1.1] {
            let leg = (0.6 - (2.0 - 2.0f64.sqrt()) * t).max(0.0);
            let want = ((4.0 - 2.0 * t) * (3.0 - 2.0 * t) - 0.5 * leg * leg) * (2.5 - 2.0 * t);
            let moves = (0..7).map(|k| (FaceId(k), -t)).collect();
            let got = volume(&super::super::offset_per_face(&body, &moves, &options, &T).unwrap());
            assert!((got - want).abs() < 1.0e-9, "{t}: {got} against {want}");
        }
    }

    /// The two walls at an L's step, thickened together either way, join with
    /// no notch and no overlap.
    #[test]
    fn walls_sharing_an_edge_thicken_together() {
        let corners = [
            [0.0, 0.0],
            [9.0, 0.0],
            [9.0, 3.0],
            [3.0, 3.0],
            [3.0, 8.0],
            [0.0, 8.0],
        ];
        let at = |k: usize| Point2::new(corners[k % 6][0], corners[k % 6][1]);
        let sides = (0..6)
            .map(|k| {
                let (a, b) = (at(k), at(k + 1));
                Curve2::Trimmed(Box::new(TrimmedCurve2 {
                    basis: Curve2::Line(Line2::try_new(a, b - a).unwrap()),
                    u1: 0.0,
                    u2: (b - a).norm(),
                    sense: true,
                }))
            })
            .collect();
        let plane =
            ocad_geom::Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
        let body = extrude_profile(
            &Profile::new(plane, vec![sides]),
            Vector3::z(),
            5.0,
            &ExtrudeOptions::default(),
            &T,
        )
        .unwrap();
        let faces: Vec<FaceId> = [[6.0, 3.0, 2.5], [3.0, 5.5, 2.5]]
            .iter()
            .map(|&p| {
                ocad_topoalgo::face_at(&body, Point3::from(p), 1.0e-6, &T)
                    .unwrap()
                    .unwrap()
            })
            .collect();
        for (side, want) in [(ThickenSide::Along, 50.0), (ThickenSide::Against, 60.0)] {
            let options = OffsetOptions {
                join: OffsetJoin::Sharp,
                certify: false,
            };
            let got = volume(&thicken(&body, &faces, 1.0, side, &options, &T).unwrap());
            assert!((got - want).abs() < 1.0e-9, "{got} against {want}");
        }
    }

    #[test]
    fn l_prism_hollows_with_and_without_an_opening() {
        let body = l_prism();
        let t = 0.5;
        let options = ShellOptions {
            join: OffsetJoin::Round,
            ..ShellOptions::default()
        };
        let section = inner_section(t);
        let top = (0..8)
            .map(FaceId)
            .find(|&f| match &body.face(f).unwrap().surface {
                Surface::Plane(p) => p.normal().z.abs() > 0.9 && p.origin().z > 3.9,
                _ => false,
            })
            .unwrap();
        let whole = 4.0 * (24.0 + 21.0 - 9.0);
        for (open, height) in [(vec![], 3.0), (vec![top], 3.5)] {
            let got = volume(&shell(&body, &open, t, &options, &T).unwrap());
            let want = whole - section * height;
            assert!((got - want).abs() < 1.0e-6, "{got} against {want}");
        }
    }
}
