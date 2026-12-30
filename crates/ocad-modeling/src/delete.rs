// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Springcraft, Inc.
//
// Adapted from `src/edit/delete.rs` of
// https://github.com/springcraft-ai/springrep at commit
// 701a81715b666a9ba2c40cef1ce7b8176f749517 (MIT OR Apache-2.0, used under
// MIT). Changed: built on this workspace's bodies and booleans; faces are told
// apart by where they lie instead of by name marks; volumes must add up; only
// the general way is kept, without its in-place closings.

//! Faces taken out of a solid, the gap closed by the faces round it run on
//! along their own surfaces until they meet.
//!
//! Where the deleted faces lie in a neighbour's material, that neighbour
//! bounds what the gap gains; where they lie out of it, it bounds what the
//! gap loses. The region all the neighbours bound together is built as a
//! solid, and its pieces at the deleted faces are added or cut. A piece
//! bounded by anything but deleted faces and the neighbours' surfaces shows
//! that the neighbours do not close the gap, and the call is refused.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{Cone, Plane};
use ocad_math::{Rigid3, Tolerances};
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, ShellId, SolidId, VertexId};
use ocad_topoalgo::{
    DomainSide, body_bounds_tight, face_normal_at, face_samples, point_in_domain, solid_volume,
    surface_to_uv, uv_to_surface_point,
};

use crate::boolean::BoolOp;
use crate::builder::boolean_with_builder;
use crate::operations::OperationError;

pub(crate) type Made<T> = Result<T, OperationError>;

pub(crate) fn unsupported(reason: impl Into<String>) -> OperationError {
    OperationError::UnsupportedGeometry {
        reason: reason.into(),
    }
}

/// Which side of a neighbour's surface the deleted faces beside it lie on.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Side {
    /// In its material: the surface runs on to fill the gap.
    Within,
    /// Out of it: the surface runs on to cut the deleted faces off.
    Beyond,
}

/// A face across an edge of the deleted ones.
struct Neighbour {
    face: FaceId,
    side: Side,
    surface: Surface,
    /// Whether its material lies on the inner side of [`height`].
    material_inside: bool,
    samples: Vec<Point3<f64>>,
}

/// The bounded room everything is built in.
pub(crate) struct Room {
    centre: Point3<f64>,
    /// Longer than any line in the room.
    reach: f64,
    block: Body,
}

pub(crate) fn delete_faces(body: &Body, faces: &[FaceId], t: &Tolerances) -> Made<Body> {
    let gone: BTreeSet<FaceId> = faces.iter().copied().collect();
    let topo = body.topo();
    if gone.is_empty() {
        return Err(OperationError::InvalidInput {
            reason: "no faces to delete".into(),
        });
    }
    if gone.iter().any(|f| f.0 as usize >= topo.len_faces()) {
        return Err(OperationError::InvalidInput {
            reason: "a face to delete is not of the solid".into(),
        });
    }
    if topo.len_solids() != 1 {
        return Err(unsupported("deleting faces takes a single solid"));
    }
    let bounds = body_bounds_tight(body).ok_or_else(|| unsupported("the solid has no bounds"))?;
    let size = (bounds.max - bounds.min).norm();
    let near = neighbours(body, &gone, size, t)?;
    let room = Room::new(bounds.min, bounds.max)?;

    let filled = region(body, &gone, &near, Side::Within, &room, t)?;
    let shorn = region(body, &gone, &near, Side::Beyond, &room, t)?;
    let marks = Marks {
        body,
        gone: &gone,
        near: &near,
        eps: 1.0e-7 * size.max(1.0),
        t,
    };
    let (lost, gained) = match (filled, shorn) {
        (Some(filled), None) => (
            Vec::new(),
            marks.pieces(&run(BoolOp::Cut, &filled, body, t)?)?,
        ),
        (None, Some(shorn)) => (
            marks.pieces(&run(BoolOp::Common, body, &shorn, t)?)?,
            Vec::new(),
        ),
        (Some(filled), Some(shorn)) => {
            let bounded = run(BoolOp::Cut, &filled, &shorn, t)?;
            (
                marks.pieces(&run(BoolOp::Cut, body, &bounded, t)?)?,
                marks.pieces(&run(BoolOp::Cut, &bounded, body, t)?)?,
            )
        }
        (None, None) => {
            return Err(unsupported("the faces to delete border no other face"));
        }
    };
    if lost.is_empty() && gained.is_empty() {
        return Err(unsupported(
            "the faces round the gap run on along the deleted faces themselves",
        ));
    }
    let mut out = body.clone();
    let mut volume = volume_of(body, t)?;
    for piece in &lost {
        volume -= volume_of(piece, t)?;
        out = run(BoolOp::Cut, &out, piece, t)?;
    }
    for piece in &gained {
        volume += volume_of(piece, t)?;
        out = run(BoolOp::Fuse, &out, piece, t)?;
    }
    let made = volume_of(&out, t)?;
    if out.topo().len_solids() == 0 || made <= 0.0 {
        return Err(unsupported("closing the gap leaves no solid"));
    }
    if (made - volume).abs() > 1.0e-6 * size.powi(3).max(1.0) {
        return Err(unsupported("the closed solid does not add up"));
    }
    for index in 0..out.topo().len_faces() as u32 {
        if marks.is_gone(&samples_of(&out, FaceId(index), t)?) {
            return Err(unsupported(
                "the faces round the gap do not close it: part of a deleted face is left",
            ));
        }
    }
    Ok(out)
}

pub(crate) fn run(op: BoolOp, a: &Body, b: &Body, t: &Tolerances) -> Made<Body> {
    boolean_with_builder(op, a, b, t).map_err(|e| unsupported(format!("closing the gap: {e}")))
}

pub(crate) fn volume_of(body: &Body, t: &Tolerances) -> Made<f64> {
    (0..body.topo().len_solids() as u32)
        .map(|solid| {
            solid_volume(body, SolidId(solid), t)
                .map_err(|e| unsupported(format!("measuring a closed gap: {e}")))
        })
        .sum()
}

pub(crate) fn samples_of(body: &Body, face: FaceId, t: &Tolerances) -> Made<Vec<Point3<f64>>> {
    for per_side in [7, 31] {
        let samples = face_samples(body, face, per_side, t)
            .map_err(|e| unsupported(format!("a face cannot be sampled: {e}")))?;
        if !samples.is_empty() {
            return Ok(samples);
        }
    }
    Err(unsupported("a face is too narrow to sample"))
}

/// `surface` as the closing works with it: a cone opening along its axis
/// towards the `samples` of the face on it.
fn towards(surface: &Surface, samples: &[Point3<f64>]) -> Surface {
    let (Surface::Cone(cone), Some(&p)) = (surface, samples.first()) else {
        return surface.clone();
    };
    let up = (p - cone.apex()).dot(&cone.axis()) >= 0.0;
    if up && cone.semi_angle() > 0.0 {
        return surface.clone();
    }
    let axis = if up { cone.axis() } else { -cone.axis() };
    let y = axis.cross(&cone.x_dir());
    Cone::try_new(cone.apex(), axis, cone.x_dir(), y, cone.semi_angle().abs())
        .map_or_else(|_| surface.clone(), Surface::Cone)
}

/// The signed distance of `p` from an analytic surface, positive away from
/// its axis, centre or tube, or along a plane's normal.
pub(crate) fn height(surface: &Surface, p: Point3<f64>) -> Option<f64> {
    let split = |origin: Point3<f64>, axis: Vector3<f64>| {
        let v = p - origin;
        let along = v.dot(&axis);
        ((v - axis * along).norm(), along)
    };
    Some(match surface {
        Surface::Plane(s) => (p - s.origin()).dot(&s.normal()),
        Surface::Cylinder(s) => split(s.origin(), s.axis()).0 - s.radius(),
        Surface::Cone(s) => {
            let (out, along) = split(s.apex(), s.axis());
            out * s.semi_angle().cos() - along * s.semi_angle().sin()
        }
        Surface::Sphere(s) => (p - s.center()).norm() - s.radius(),
        Surface::Torus(s) => {
            let (out, along) = split(s.center(), s.z_dir());
            (out - s.major_radius()).hypot(along) - s.minor_radius()
        }
        _ => return None,
    })
}

/// How far `p` lies from `surface`.
fn gap(surface: &Surface, p: Point3<f64>) -> f64 {
    height(surface, p).map_or_else(
        || {
            surface_to_uv(surface, p)
                .and_then(|(u, v)| uv_to_surface_point(surface, u, v))
                .map_or(f64::INFINITY, |q| (q - p).norm())
        },
        f64::abs,
    )
}

fn neighbours(
    body: &Body,
    gone: &BTreeSet<FaceId>,
    size: f64,
    t: &Tolerances,
) -> Made<Vec<Neighbour>> {
    let topo = body.topo();
    let mut users: BTreeMap<EdgeId, BTreeSet<FaceId>> = BTreeMap::new();
    for index in 0..topo.len_faces() as u32 {
        for use_ in topo.iter_face_edge_uses(FaceId(index)) {
            users.entry(use_.edge).or_default().insert(FaceId(index));
        }
    }
    let mut beside: BTreeMap<FaceId, BTreeSet<FaceId>> = BTreeMap::new();
    for faces in users.values() {
        for &kept in faces.difference(gone) {
            for &lost in faces.intersection(gone) {
                beside.entry(kept).or_default().insert(lost);
            }
        }
    }
    let eps = 1.0e-7 * size.max(1.0);
    let mut out = Vec::new();
    for (face, lost) in beside {
        let surface = body
            .face(face)
            .map_err(|_| unsupported("a face has no geometry"))?
            .surface
            .clone();
        let samples = samples_of(body, face, t)?;
        let surface = towards(&surface, &samples);
        let away = |p: Point3<f64>| {
            let normal = face_normal_at(body, face, p)?;
            let step = 1.0e-4 * size;
            Some(height(&surface, p + normal * step)? - height(&surface, p - normal * step)? > 0.0)
        };
        let votes: Vec<bool> = samples.iter().filter_map(|&p| away(p)).collect();
        let Some(&material_inside) = votes.first() else {
            return Err(unsupported(
                "closing a gap against a face that is not a plane, cylinder, cone, sphere or torus",
            ));
        };
        if votes.iter().any(|&vote| vote != material_inside) {
            return Err(unsupported("a face beside the gap has no clear outside"));
        }
        let (mut within, mut beyond) = (false, false);
        for &d in &lost {
            for p in samples_of(body, d, t)? {
                let h = height(&surface, p).unwrap_or(0.0);
                let out = if material_inside { h } else { -h };
                within |= out < -eps;
                beyond |= out > eps;
            }
        }
        let side = match (within, beyond) {
            (true, false) => Side::Within,
            (false, true) => Side::Beyond,
            (true, true) => {
                return Err(unsupported(
                    "deleting faces that cross the surface of a face beside them",
                ));
            }
            (false, false) => {
                return Err(unsupported(
                    "deleting faces that lie on the surface of a face beside them",
                ));
            }
        };
        out.push(Neighbour {
            face,
            side,
            surface,
            material_inside,
            samples,
        });
    }
    Ok(out)
}

impl Room {
    pub(crate) fn new(min: Point3<f64>, max: Point3<f64>) -> Made<Room> {
        let pad = 0.5 * (max - min).norm() + 1.0;
        let pad = Vector3::new(pad, pad, pad);
        let (min, max) = (min - pad, max + pad);
        let size = max - min;
        let block = ocad_build::prim::box_solid([min.x, min.y, min.z], size.x, size.y, size.z)
            .map_err(|_| unsupported("no room can be built round the solid"))?;
        Ok(Room {
            centre: nalgebra::center(&min, &max),
            reach: 1.5 * size.norm(),
            block,
        })
    }

    /// The part of `held` on the inner or the outer side of `surface`.
    pub(crate) fn clip(
        &self,
        held: &Body,
        surface: &Surface,
        inner: bool,
        t: &Tolerances,
    ) -> Made<Body> {
        let op = if inner { BoolOp::Common } else { BoolOp::Cut };
        run(op, held, &self.inner(surface)?, t)
    }

    /// The solid on the inner side of `surface`, past the room's walls
    /// wherever the surface runs that far.
    fn inner(&self, surface: &Surface) -> Made<Body> {
        let built = |body: Result<Body, _>, origin: Point3<f64>, z: Vector3<f64>, x| {
            let body: Body =
                body.map_err(|_: ocad_build::BuildError| unsupported("no tool can be built"))?;
            let x: Vector3<f64> = x;
            let rotation = Matrix3::from_columns(&[x, z.cross(&x), z]);
            Ok(ocad_build::transformed_body(
                &body,
                &Rigid3::new(rotation, origin.coords),
            ))
        };
        let r = self.reach;
        match surface {
            Surface::Plane(s) => {
                let n = s.normal();
                let foot = self.centre - n * (self.centre - s.origin()).dot(&n);
                let block = ocad_build::prim::box_solid([-r, -r, -r], 2.0 * r, 2.0 * r, r);
                built(block, foot, n, s.u_dir())
            }
            Surface::Cylinder(s) => {
                let along = (self.centre - s.origin()).dot(&s.axis());
                let base = s.origin() + s.axis() * (along - r);
                let tool = ocad_build::prim::cylinder_solid(s.radius(), 2.0 * r);
                built(tool, base, s.axis(), s.x_dir())
            }
            Surface::Cone(s) => {
                let len = r + (self.centre - s.apex()).norm();
                let base = s.apex() + s.axis() * len;
                let tool = ocad_build::prim::cone_solid(len * s.semi_angle().tan(), 0.0, len);
                built(tool, base, -s.axis(), s.x_dir())
            }
            Surface::Sphere(s) => {
                let z = s.z_dir();
                let tool = ocad_build::prim::sphere_solid(s.radius());
                built(tool, s.center(), z, s.x_dir())
            }
            Surface::Torus(s) if s.major_radius() > s.minor_radius() => {
                let tool = ocad_build::prim::torus_solid(s.major_radius(), s.minor_radius());
                built(tool, s.center(), s.z_dir(), s.x_dir())
            }
            _ => Err(unsupported("closing a gap against a surface of this kind")),
        }
    }
}

/// What the neighbours with the gap on `side` bound together: for
/// [`Side::Within`] the room in the material of all of them, for
/// [`Side::Beyond`] the room outside the material of all of them. `None`
/// without such a neighbour.
fn region(
    body: &Body,
    gone: &BTreeSet<FaceId>,
    near: &[Neighbour],
    side: Side,
    room: &Room,
    t: &Tolerances,
) -> Made<Option<Body>> {
    let mut held: Option<Body> = None;
    let mut done: Vec<&Neighbour> = Vec::new();
    for n in near.iter().filter(|n| n.side == side) {
        let from = held.take().unwrap_or_else(|| room.block.clone());
        if side == Side::Within
            && let Some(sector) = sector(body, gone, n, room, t)?
        {
            let outside = room.clip(&sector, &n.surface, false, t)?;
            held = Some(run(BoolOp::Cut, &from, &outside, t)?);
            continue;
        }
        let eps = 10.0 * t.linear;
        let again = done.iter().any(|d| {
            d.material_inside == n.material_inside
                && n.samples.iter().all(|&p| gap(&d.surface, p) <= eps)
        });
        held = Some(if again {
            from
        } else {
            let inner = n.material_inside == (side == Side::Within);
            room.clip(&from, &n.surface, inner, t)?
        });
        done.push(n);
    }
    Ok(held)
}

/// For a cylinder that bounds its material from outside and has straight
/// edges off the gap, the room between those edges: the cylinder runs on
/// only there, and past the edges the faces across them bound the solid.
fn sector(
    body: &Body,
    gone: &BTreeSet<FaceId>,
    n: &Neighbour,
    room: &Room,
    t: &Tolerances,
) -> Made<Option<Body>> {
    let Surface::Cylinder(cylinder) = &n.surface else {
        return Ok(None);
    };
    if !n.material_inside {
        return Ok(None);
    }
    let topo = body.topo();
    let mut held: Option<Body> = None;
    for use_ in topo.iter_face_edge_uses(n.face) {
        let edge = body
            .edge(use_.edge)
            .map_err(|_| unsupported("an edge has no geometry"))?;
        if edge.degenerated || !straight(&edge.curve) {
            continue;
        }
        let across: Vec<FaceId> = (0..topo.len_faces() as u32)
            .map(FaceId)
            .filter(|&f| f != n.face && topo.iter_face_edge_uses(f).any(|u| u.edge == use_.edge))
            .collect();
        if across.is_empty() || across.iter().any(|f| gone.contains(f)) {
            continue;
        }
        let on = edge
            .curve
            .point(edge.range.0)
            .map_err(|_| unsupported("an edge has no start"))?;
        let Some(m) = cylinder
            .axis()
            .cross(&(on - cylinder.origin()))
            .try_normalize(0.0)
        else {
            continue;
        };
        let at = |p: &Point3<f64>| (p - cylinder.origin()).dot(&m);
        let eps = 1.0e-9 * room.reach;
        let up = n.samples.iter().any(|p| at(p) > eps);
        let down = n.samples.iter().any(|p| at(p) < -eps);
        if up == down {
            return Err(unsupported(
                "closing a gap against a cylinder that turns more than half way round between its straight edges",
            ));
        }
        let outward = if up { -m } else { m };
        let half = Plane::try_new(
            cylinder.origin(),
            cylinder.axis(),
            outward.cross(&cylinder.axis()),
        )
        .map_err(|_| unsupported("no half space can be built"))?;
        let from = held.take().unwrap_or_else(|| room.block.clone());
        held = Some(room.clip(&from, &Surface::Plane(half), true, t)?);
    }
    Ok(held)
}

fn straight(curve: &Curve3) -> bool {
    match curve {
        Curve3::Line(_) => true,
        Curve3::Trimmed(trimmed) => straight(&trimmed.basis),
        _ => false,
    }
}

/// Whether a face with these `samples` is part of `face` of `body`.
pub(crate) fn on_face(
    body: &Body,
    face: FaceId,
    samples: &[Point3<f64>],
    eps: f64,
    t: &Tolerances,
) -> bool {
    let Ok(geometry) = body.face(face) else {
        return false;
    };
    samples.iter().all(|&p| gap(&geometry.surface, p) <= eps)
        && samples.iter().any(|&p| {
            surface_to_uv(&geometry.surface, p).is_ok_and(|(u, v)| {
                point_in_domain(body, face, u, v, t).is_ok_and(|side| side == DomainSide::Inside)
            })
        })
}

/// Tells the faces of a boolean's result by where they lie.
struct Marks<'a> {
    body: &'a Body,
    gone: &'a BTreeSet<FaceId>,
    near: &'a [Neighbour],
    eps: f64,
    t: &'a Tolerances,
}

impl Marks<'_> {
    /// Whether a face with these `samples` is part of a deleted face.
    fn is_gone(&self, samples: &[Point3<f64>]) -> bool {
        self.gone
            .iter()
            .any(|&face| on_face(self.body, face, samples, self.eps, self.t))
    }

    fn is_run_on(&self, samples: &[Point3<f64>]) -> bool {
        self.near
            .iter()
            .any(|n| samples.iter().all(|&p| gap(&n.surface, p) <= self.eps))
    }

    /// The solids of `made` that hold part of a deleted face.
    fn pieces(&self, made: &Body) -> Made<Vec<Body>> {
        let topo = made.topo();
        let mut out = Vec::new();
        for index in 0..topo.len_solids() as u32 {
            let solid = SolidId(index);
            let shells = shells_of(made, solid);
            let (mut touches, mut stray) = (false, false);
            for use_ in shells.iter().filter_map(|&s| topo.shell_faces(s)).flatten() {
                let samples = samples_of(made, use_.face, self.t)?;
                if self.is_gone(&samples) {
                    touches = true;
                } else if !self.is_run_on(&samples) {
                    stray = true;
                }
            }
            if touches && stray {
                return Err(unsupported(
                    "the faces round the gap do not close it alone: their surfaces run on into other faces of the solid",
                ));
            }
            if touches {
                out.push(alone(made, solid, self.t)?);
            }
        }
        Ok(out)
    }
}

fn shells_of(body: &Body, solid: SolidId) -> Vec<ShellId> {
    let topo = body.topo();
    let voids = topo.solid_voids(solid).unwrap_or_default();
    topo.solid_shell(solid)
        .into_iter()
        .chain(voids.iter().copied())
        .collect()
}

/// The solids of `body`, each a body of its own.
pub(crate) fn solids_of(body: &Body, t: &Tolerances) -> Made<Vec<Body>> {
    (0..body.topo().len_solids() as u32)
        .map(|solid| alone(body, SolidId(solid), t))
        .collect()
}

/// `solid` of `body` as a body of its own.
fn alone(body: &Body, solid: SolidId, t: &Tolerances) -> Made<Body> {
    if body.topo().len_solids() == 1 {
        return Ok(body.clone());
    }
    let broken = || unsupported("a piece of the gap cannot be taken apart");
    let topo = body.topo();
    let mut out = BodyBuilder::new();
    let mut vertices: BTreeMap<VertexId, VertexId> = BTreeMap::new();
    let mut edges: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    let mut shells = Vec::new();
    for shell in shells_of(body, solid) {
        let mut uses = Vec::new();
        for use_ in topo.shell_faces(shell).ok_or_else(broken)? {
            let geometry = body.face(use_.face).map_err(|_| broken())?;
            let mut loops = Vec::new();
            for loop_ in topo.face_loops(use_.face).ok_or_else(broken)? {
                let mut mapped = Vec::new();
                for edge_use in &loop_.uses {
                    let edge = match edges.get(&edge_use.edge) {
                        Some(&edge) => edge,
                        None => {
                            let source = body.edge(edge_use.edge).map_err(|_| broken())?;
                            let mut end = |v: Option<VertexId>| -> Made<VertexId> {
                                let v = v.ok_or_else(broken)?;
                                if let Some(&mapped) = vertices.get(&v) {
                                    return Ok(mapped);
                                }
                                let point = body.point(v).map_err(|_| broken())?;
                                let tol = body.vertex_tolerance(v).unwrap_or(t.linear);
                                let mapped = out.add_vertex_with_tolerance(point, tol);
                                vertices.insert(v, mapped);
                                Ok(mapped)
                            };
                            let start = end(topo.edge_start(edge_use.edge))?;
                            let stop = end(topo.edge_end(edge_use.edge))?;
                            let edge = if source.degenerated {
                                let t = Tolerances {
                                    linear: source.tolerance,
                                    angular: t.angular,
                                };
                                out.add_degenerated_edge(start, &t)
                            } else {
                                out.add_edge_unchecked(
                                    source.curve.clone(),
                                    source.range,
                                    start,
                                    stop,
                                    source.tolerance,
                                )
                            }
                            .map_err(|_| broken())?;
                            edges.insert(edge_use.edge, edge);
                            edge
                        }
                    };
                    mapped.push(EdgeUse {
                        edge,
                        sense: edge_use.sense,
                    });
                }
                loops.push(Loop { uses: mapped });
            }
            let face = out.add_face_unchecked(geometry.surface.clone(), geometry.sense, loops, t);
            out.set_face_window(face, geometry.window)
                .and_then(|()| out.set_face_outer(face, geometry.outer.clone()))
                .map_err(|_| broken())?;
            for image in &geometry.pcurves {
                if let Some(&edge) = edges.get(&image.edge) {
                    out.add_face_pcurve_with_sense(
                        face,
                        edge,
                        image.curve.clone(),
                        image.range,
                        image.sense,
                    )
                    .map_err(|_| broken())?;
                }
            }
            uses.push(FaceUse {
                face,
                sense: use_.sense,
            });
        }
        shells.push(out.add_shell(uses, t).map_err(|_| broken())?);
    }
    let outer = shells.remove(0);
    out.add_solid_with_voids(outer, shells)
        .map_err(|_| broken())?;
    Ok(out.build())
}
