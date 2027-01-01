//! Faces offset so far that some of them close: a round shrinks to nothing, a
//! flat no longer reaches the faces round it, two holes run into each other.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Surface};
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, FaceId};

use super::{OffsetOptions, offset_per_face_with_records};
use crate::boolean::BoolOp;
use crate::delete::{on_face, run, samples_of, volume_of};

type Moves = BTreeMap<FaceId, f64>;

/// The solid with its faces moved by `moves` where the moved faces cannot all
/// be kept. Those that close are deleted first, for the faces round them to run
/// on and meet. Groups of faces that share no edge are moved apart and what
/// each leaves, or adds, is taken together. `None` where neither way holds.
pub(super) fn offset_closing(
    body: &Body,
    moves: &Moves,
    options: &OffsetOptions,
    t: &Tolerances,
) -> Option<Body> {
    /// The most faces of a solid for each to be tried as the one that goes.
    const TRIED: u32 = 24;
    if body.topo().len_solids() != 1 {
        return None;
    }
    let moves: Moves = moves
        .iter()
        .filter(|(_, d)| **d != 0.0)
        .map(|(&face, &d)| (face, d))
        .collect();
    let plain = |body: &Body, moves: &Moves| -> Option<Body> {
        let made = match offset_per_face_with_records(body, moves, options, t) {
            Ok((made, _)) => made,
            Err(_) => super::revolved::sharp_revolved(body, moves, t)
                .or_else(|| put_on_offsets(body, moves, options, t))?,
        };
        (made.topo().len_solids() == 1 && volume_of(&made, t).ok()? > 0.0).then_some(made)
    };
    // A section run on drops the pieces that close by itself.
    if let Some(made) = super::revolved::sharp_revolved(body, &moves, t) {
        return Some(made);
    }
    let mut closed = Vec::new();
    for (&face, &d) in &moves {
        if closes(body, face, d, t)? {
            closed.push(face);
        }
    }
    if !closed.is_empty() {
        let (left, moves) = without(body, &closed, &moves, t)?;
        return plain(&left, &moves).or_else(|| in_groups(&left, &moves, &plain, t));
    }
    put_on_offsets(body, &moves, options, t)
        .or_else(|| in_groups(body, &moves, &plain, t))
        .or_else(|| {
            let faces = body.topo().len_faces() as u32;
            (0..faces.min(TRIED)).map(FaceId).find_map(|face| {
                let Surface::Plane(plane) = &body.face(face).ok()?.surface else {
                    return None;
                };
                let outward = body.face_outward_normal(face, plane.normal()).normalize();
                let own = moves.get(&face).copied().unwrap_or(0.0);
                let at = plane.origin() + outward * own;
                let (left, moves) = without(body, &[face], &moves, t)?;
                let made = plain(&left, &moves)?;
                below(&made, at, outward, t).then_some(made)
            })
        })
}

/// The solid with each moved face on the surface offset from its own.
fn put_on_offsets(
    body: &Body,
    moves: &Moves,
    options: &OffsetOptions,
    t: &Tolerances,
) -> Option<Body> {
    let anew = moves
        .iter()
        .map(|(&face, &d)| {
            let plan = super::plan_face(body, face, d, options, t).ok()?;
            (plan.class == super::SheetClass::Regular).then_some((face, plan.offset_surface))
        })
        .collect::<Option<BTreeMap<_, _>>>()?;
    crate::reshape::put_on(body, &anew, t).ok()
}

/// Whether a round face moved by `d` along its outward normal has no radius
/// left.
fn closes(body: &Body, face: FaceId, d: f64, t: &Tolerances) -> Option<bool> {
    let surface = &body.face(face).ok()?.surface;
    let radius = match surface {
        Surface::Cylinder(s) => s.radius(),
        Surface::Sphere(s) => s.radius(),
        Surface::Torus(s) => s.minor_radius(),
        _ => return Some(false),
    };
    let p = *samples_of(body, face, t).ok()?.first()?;
    let from_middle: Vector3<f64> = match surface {
        Surface::Cylinder(s) => {
            let off = p - s.origin();
            off - s.axis() * off.dot(&s.axis())
        }
        Surface::Sphere(s) => p - s.center(),
        Surface::Torus(s) => {
            let off = p - s.center();
            let flat = off - s.z_dir() * off.dot(&s.z_dir());
            off - flat.normalize() * s.major_radius()
        }
        _ => return Some(false),
    };
    let outward = ocad_topoalgo::face_normal_at(body, face, p)?;
    let left = radius + d * outward.dot(&from_middle).signum();
    Some(left <= t.linear)
}

/// The solid without `gone`, and the moves of the faces it keeps.
fn without(body: &Body, gone: &[FaceId], moves: &Moves, t: &Tolerances) -> Option<(Body, Moves)> {
    let left = crate::delete::delete_faces(body, gone, t).ok()?;
    let left = ocad_healing::unify_same_domain(&left, &ocad_healing::HealingOptions::new(*t))
        .map_or(left, |unified| unified.body);
    let size = ocad_topoalgo::body_bounds(body).map(|b| (b.max - b.min).norm())?;
    let eps = 1.0e-7 * size.max(1.0);
    let mut kept: Moves = Moves::new();
    for face in (0..body.topo().len_faces() as u32).map(FaceId) {
        if gone.contains(&face) {
            continue;
        }
        let d = moves.get(&face).copied().unwrap_or(0.0);
        let samples = samples_of(body, face, t).ok()?;
        let mut found = false;
        for on in (0..left.topo().len_faces() as u32).map(FaceId) {
            if on_face(&left, on, &samples, eps, t) {
                found = true;
                if *kept.entry(on).or_insert(d) != d {
                    return None;
                }
            }
        }
        if !found {
            return None;
        }
    }
    kept.retain(|_, d| *d != 0.0);
    Some((left, kept))
}

/// Each group of moved faces joined by edges moved by itself, and the results
/// put together; `None` for one group, or where some move in and some out.
fn in_groups(
    body: &Body,
    moves: &Moves,
    plain: &dyn Fn(&Body, &Moves) -> Option<Body>,
    t: &Tolerances,
) -> Option<Body> {
    let inward = moves.values().all(|&d| d < 0.0);
    if !inward && !moves.values().all(|&d| d > 0.0) {
        return None;
    }
    let vertices = |face: FaceId| -> BTreeSet<_> {
        let topo = body.topo();
        topo.iter_face_edge_uses(face)
            .flat_map(|use_| [topo.edge_start(use_.edge), topo.edge_end(use_.edge)])
            .flatten()
            .collect()
    };
    let mut groups: Vec<(BTreeSet<_>, Moves)> = Vec::new();
    for (&face, &d) in moves {
        let mut group = (vertices(face), Moves::from([(face, d)]));
        let (touching, apart): (Vec<_>, Vec<_>) = groups
            .into_iter()
            .partition(|(other, _)| !other.is_disjoint(&group.0));
        for (more, moves) in touching {
            group.0.extend(more);
            group.1.extend(moves);
        }
        groups = apart;
        groups.push(group);
    }
    if groups.len() < 2 {
        return None;
    }
    let op = if inward { BoolOp::Common } else { BoolOp::Fuse };
    let mut made: Option<Body> = None;
    for (_, moves) in &groups {
        let part = plain(body, moves)?;
        made = Some(match made {
            Some(other) => run(op, &other, &part, t).ok()?,
            None => part,
        });
    }
    let made = made.filter(|made| made.topo().len_solids() == 1)?;
    let options = ocad_healing::HealingOptions::new(*t);
    Some(ocad_healing::unify_same_domain(&made, &options).map_or(made, |unified| unified.body))
}

/// Whether `body` keeps below the plane through `at` with the normal `up`.
fn below(body: &Body, at: Point3<f64>, up: Vector3<f64>, t: &Tolerances) -> bool {
    const PLACES: u32 = 16;
    let faces = (0..body.topo().len_faces() as u32).map(FaceId);
    let inside = faces.map(|face| samples_of(body, face, t).unwrap_or_default());
    let edges = (0..body.topo().len_edges() as u32).filter_map(|edge| {
        let edge = body.edge(EdgeId(edge)).ok()?;
        let (a, b) = edge.range;
        let along = |k| a + (b - a) * f64::from(k) / f64::from(PLACES);
        Some(
            (0..=PLACES)
                .filter_map(|k| edge.curve.point(along(k)).ok())
                .collect(),
        )
    });
    inside
        .chain(edges)
        .flat_map(|points: Vec<Point3<f64>>| points)
        .all(|p| (p - at).dot(&up) <= 10.0 * t.linear)
}
