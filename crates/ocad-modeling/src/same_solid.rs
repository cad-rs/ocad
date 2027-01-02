// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Springcraft, Inc.
//
// Adapted from `src/boolean/same.rs` of
// https://github.com/springcraft-ai/springrep at commit
// 701a81715b666a9ba2c40cef1ce7b8176f749517 (MIT OR Apache-2.0, used under
// MIT). Changed: works on this crate's bodies and face domains, and reads a
// face on a grid of its parameters.

//! Whether two solids are one: each vertex, edge and face of one coincides
//! with one of the other's, decided in that order. Faces that lie on each
//! other everywhere are where a section between them means least.

use std::collections::BTreeMap;

use nalgebra::Point3;
use ocad_brep::{Body, EdgeGeometry};
use ocad_geom::project::curve_closest_point;
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, FaceId, SolidId, VertexId};
use ocad_topoalgo::{DomainSide, face_normal_at, point_in_domain, uv_to_surface_point};

/// Whether `a` and `b` are the same one solid, and nothing else.
pub(crate) fn same_solid(a: &Body, b: &Body, t: &Tolerances) -> bool {
    let counts = |body: &Body| {
        let topo = body.topo();
        (
            topo.len_solids(),
            topo.len_shells(),
            topo.len_faces(),
            topo.len_edges(),
            topo.len_vertices(),
        )
    };
    let all_held = |body: &Body| {
        let faces = body.solid_all_faces(SolidId(0));
        faces.is_ok_and(|faces| faces.len() == body.topo().len_faces())
    };
    counts(a) == counts(b)
        && counts(a).0 == 1
        && all_held(a)
        && all_held(b)
        && paired_vertices(a, b)
            .and_then(|vertices| paired_edges(a, b, &vertices, t))
            .is_some_and(|edges| faces_pair(a, b, &edges, t))
}

/// Each vertex of `a` with the nearest of `b` not yet taken, in order.
fn paired_vertices(a: &Body, b: &Body) -> Option<Vec<VertexId>> {
    let places = |body: &Body| -> Option<Vec<(Point3<f64>, f64)>> {
        (0..body.topo().len_vertices() as u32)
            .map(VertexId)
            .map(|v| Some((body.point(v).ok()?, body.vertex_tolerance(v).ok()?)))
            .collect()
    };
    let theirs = places(b)?;
    let widest = theirs.iter().map(|place| place.1).fold(0.0, f64::max);
    let mut by_x = Vec::from_iter(0..theirs.len());
    by_x.sort_by(|&i, &j| theirs[i].0.x.total_cmp(&theirs[j].0.x));
    let mut taken = vec![false; theirs.len()];
    places(a)?
        .into_iter()
        .map(|(p, own)| {
            let reach = own + widest;
            let from = by_x.partition_point(|&k| theirs[k].0.x < p.x - reach);
            let near = by_x[from..]
                .iter()
                .take_while(|&&k| theirs[k].0.x <= p.x + reach)
                .filter(|&&k| !taken[k])
                .map(|&k| ((theirs[k].0 - p).norm(), k))
                .filter(|&(off, k)| off <= own + theirs[k].1)
                .min_by(|one, two| one.0.total_cmp(&two.0))?;
            taken[near.1] = true;
            Some(VertexId(near.1 as u32))
        })
        .collect()
}

/// Each edge of `a` with one of `b` between the paired vertices that runs
/// along it, in order.
fn paired_edges(a: &Body, b: &Body, vertices: &[VertexId], t: &Tolerances) -> Option<Vec<EdgeId>> {
    let ends = |body: &Body, edge: EdgeId| {
        Some((body.topo().edge_start(edge)?, body.topo().edge_end(edge)?))
    };
    let either_way = |one: VertexId, two: VertexId| (one.min(two), one.max(two));
    let mut between: BTreeMap<(VertexId, VertexId), Vec<EdgeId>> = BTreeMap::new();
    for edge in (0..b.topo().len_edges() as u32).map(EdgeId) {
        let (start, end) = ends(b, edge)?;
        between
            .entry(either_way(start, end))
            .or_default()
            .push(edge);
    }
    (0..a.topo().len_edges() as u32)
        .map(EdgeId)
        .map(|edge| {
            let (start, end) = ends(a, edge)?;
            let start = *vertices.get(start.0 as usize)?;
            let end = *vertices.get(end.0 as usize)?;
            let candidates = between.get_mut(&either_way(start, end))?;
            let own = a.edge(edge).ok()?;
            let k = candidates.iter().position(|&other| {
                b.edge(other).is_ok_and(|other| {
                    let reach = (own.tolerance + other.tolerance).max(t.linear);
                    own.degenerated == other.degenerated
                        && (own.degenerated
                            || (runs_on(own, other, reach) && runs_on(other, own, reach)))
                })
            })?;
            Some(candidates.swap_remove(k))
        })
        .collect()
}

fn runs_on(edge: &EdgeGeometry, other: &EdgeGeometry, reach: f64) -> bool {
    const PARTS: usize = 8;
    let (from, to) = edge.range;
    (1..PARTS).all(|k| {
        let s = from + (to - from) * k as f64 / PARTS as f64;
        edge.curve.point(s).is_ok_and(|p| {
            curve_closest_point(&other.curve, other.range, p).is_ok_and(|(_, off)| off <= reach)
        })
    })
}

/// Whether each face of `a` has one of `b` within the paired edges that lies
/// on it and faces the same way.
fn faces_pair(a: &Body, b: &Body, edges: &[EdgeId], t: &Tolerances) -> bool {
    let bounds = |body: &Body, face: FaceId, map: &dyn Fn(EdgeId) -> EdgeId| {
        let mut bounds: Vec<EdgeId> = body
            .topo()
            .iter_face_edge_uses(face)
            .map(|use_| map(use_.edge))
            .collect();
        bounds.sort();
        bounds
    };
    let mut within: BTreeMap<Vec<EdgeId>, Vec<FaceId>> = BTreeMap::new();
    for face in (0..b.topo().len_faces() as u32).map(FaceId) {
        let bounds = bounds(b, face, &|edge| edge);
        within.entry(bounds).or_default().push(face);
    }
    (0..a.topo().len_faces() as u32).map(FaceId).all(|face| {
        let bounds = bounds(a, face, &|edge| edges[edge.0 as usize]);
        let Some(candidates) = within.get_mut(&bounds) else {
            return false;
        };
        let found = candidates
            .iter()
            .position(|&other| lies_on(a, face, b, other, t) && lies_on(b, other, a, face, t));
        found.is_some_and(|k| {
            candidates.swap_remove(k);
            true
        })
    })
}

/// Whether places inside a face are on another and face the same way there.
/// The boundaries coincide already, so this tells one surface from two that
/// share their edges.
fn lies_on(body: &Body, face: FaceId, other: &Body, on: FaceId, t: &Tolerances) -> bool {
    /// The grid's places a side; none falls on a line of symmetry.
    const PARTS: usize = 6;
    let Some((u0, u1, v0, v1)) = crate::boolean::face_uv_window(body, face, t) else {
        return false;
    };
    let Ok(geometry) = body.face(face) else {
        return false;
    };
    let at = |lo: f64, hi: f64, k: usize| lo + (hi - lo) * (k as f64 + 0.47) / PARTS as f64;
    let inside = (0..PARTS * PARTS)
        .map(|k| (at(u0, u1, k % PARTS), at(v0, v1, k / PARTS)))
        .filter(|&(u, v)| point_in_domain(body, face, u, v, t) == Ok(DomainSide::Inside))
        .filter_map(|(u, v)| uv_to_surface_point(&geometry.surface, u, v).ok());
    let mut read = 0;
    for p in inside {
        let ways = (face_normal_at(body, face, p), face_normal_at(other, on, p));
        let (Some(way), Some(theirs)) = ways else {
            return false;
        };
        if way.dot(&theirs) <= 0.0 || !crate::boolean::inside_face(other, on, p, t) {
            return false;
        }
        read += 1;
    }
    read > 0
}
