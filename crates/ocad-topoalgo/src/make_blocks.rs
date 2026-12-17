//! The face-zone (MakeBlocks) phase: section edge construction from the
//! face/face intersection curves (tech-selection §27.3, slice 4).
//!
//! This landing carries the first stage of the phase: face/face touch
//! points promoted to vertices, the existing face-book vertices put on
//! each section curve as paves, the curve bounds closed with bound
//! vertices, and the valid block intervals emitted as section edge rows.
//! Post-treatment (vertex/edge merging, face section books and the
//! other-face distribution) lands in the following stages; the staged
//! expectation for `after_MakeBlocks` stays gated until the phase is
//! complete.

use nalgebra::Point3;
use ocad_brep::Curve3;
use ocad_math::Tolerances;

use crate::domain::{DomainSide, point_in_domain, surface_to_uv, uv_to_surface_point};
use crate::engine::SplitEngine;
use crate::ledger::RowId;
use crate::shrink::{CONFUSION, P_CONFUSION};

/// A vertex placed on a section curve at parameter `t`.
#[derive(Debug, Clone, Copy)]
struct CurvePave {
    t: f64,
    vertex: RowId,
}

/// Whether `p` lies on `face` within `tol` (its surface projection is
/// within the tolerance band and its parameter is inside the trimmed
/// domain, boundary included).
fn point_on_face(engine: &SplitEngine, face: RowId, p: Point3<f64>, tol: f64) -> bool {
    let row = engine.table.row(face);
    let Some(body) = engine.bodies.get(row.operand as usize) else {
        return false;
    };
    let Ok(geo) = body.face(ocad_topo::FaceId(row.source)) else {
        return false;
    };
    let Ok((u, v)) = surface_to_uv(&geo.surface, p) else {
        return false;
    };
    let Ok(foot) = uv_to_surface_point(&geo.surface, u, v) else {
        return false;
    };
    if (foot - p).norm() > tol {
        return false;
    }
    let t = Tolerances {
        linear: tol,
        angular: 1.0e-12,
    };
    matches!(
        point_in_domain(body, ocad_topo::FaceId(row.source), u, v, &t),
        Ok(side) if side != DomainSide::Outside
    )
}

/// Whether a curve block `[t0, t1]` is valid for both faces: its end and
/// middle points classify on both face domains within `tol`.
fn block_valid(
    engine: &SplitEngine,
    f1: RowId,
    f2: RowId,
    curve: &Curve3,
    t0: f64,
    t1: f64,
    tol: f64,
) -> bool {
    let tm = 0.5 * (t0 + t1);
    for t in [t0, tm, t1] {
        let Ok(p) = curve.point(t) else {
            return false;
        };
        if !point_on_face(engine, f1, p, tol) || !point_on_face(engine, f2, p, tol) {
            return false;
        }
    }
    true
}

/// Puts one pave on the curve unless the vertex already has one; keeps
/// the parameter inside the curve range.
fn add_pave(paves: &mut Vec<CurvePave>, t: f64, vertex: RowId) {
    if paves.iter().any(|p| p.vertex == vertex) {
        return;
    }
    paves.push(CurvePave { t, vertex });
}

/// Promotes the face/face touch points to vertices: each point reuses an
/// existing ON/IN vertex of the pair within the tolerance sum, or gets a
/// new row with `max(tol_f1, tol_f2)`.
fn treat_points(engine: &mut SplitEngine) {
    let contacts = engine.table.contacts_ff().to_vec();
    let fuzzy = engine.table.tolerance().fuzzy;
    for (ci, contact) in contacts.iter().enumerate() {
        if contact.points.is_empty() {
            continue;
        }
        let tol_f = engine
            .table
            .tolerance_of(contact.f1)
            .max(engine.table.tolerance_of(contact.f2));
        let coll = engine.table.sub_shapes_on_in(contact.f1, contact.f2);
        let mut updates: Vec<(usize, RowId)> = Vec::new();
        for (pi, pt) in contact.points.iter().enumerate() {
            if pt.vertex.is_some() {
                continue;
            }
            let existing = coll.on_in_vertices.iter().copied().find(|&v| {
                let sum = tol_f + fuzzy + engine.table.tolerance_of(v);
                (engine.table.vertex_point(v) - pt.point).norm() <= sum
            });
            let vertex = match existing {
                Some(v) => v,
                None => engine.table.push_vertex(pt.point, tol_f),
            };
            updates.push((pi, vertex));
        }
        if !updates.is_empty()
            && let Some(slot) = engine.table.contacts_ff_mut().get_mut(ci)
        {
            for (pi, vertex) in updates {
                if let Some(p) = slot.points.get_mut(pi) {
                    p.vertex = Some(vertex);
                }
            }
        }
    }
}

/// Emits the section edge rows of one face/face pair's curves.
fn process_pair(engine: &mut SplitEngine, ci: usize) {
    let contact = engine.table.contacts_ff()[ci].clone();
    if contact.curves.is_empty() {
        return;
    }
    let fuzzy = engine.table.tolerance().fuzzy;
    let coll = engine.table.sub_shapes_on_in(contact.f1, contact.f2);
    let shared = engine.table.shared_edges(contact.f1, contact.f2);
    for cid in contact.curves {
        let Some(sc) = engine.table.section_curves().get(cid).cloned() else {
            continue;
        };
        let tol_r3d = sc.tolerance.max(sc.tang_tolerance);
        let curve = sc.curve.clone();
        let (t0, t1) = sc.t_range;
        if !t0.is_finite() || !t1.is_finite() {
            continue;
        }
        let mut paves: Vec<CurvePave> = Vec::new();
        // Existing ON/IN vertices of the pair: shared vertices are all
        // eligible, private ones only when they are new shapes (the
        // reference's box prefilter).
        for &v in &coll.on_in_vertices {
            if !coll.common_vertices.contains(&v) && !engine.table.is_new_row(v) {
                continue;
            }
            let p = engine.table.vertex_point(v);
            let tol_v = engine.table.tolerance_of(v);
            if let Ok((t, dist)) = ocad_geom::project::curve_closest_point(&curve, (t0, t1), p)
                && dist <= tol_v + tol_r3d + fuzzy
                && t > t0 - 1.0e-9
                && t < t1 + 1.0e-9
            {
                add_pave(&mut paves, t.clamp(t0, t1), v);
            }
        }
        // Curve bounds: close each end without a bound vertex already
        // covering it, creating a vertex when the end is valid on both
        // faces.
        let p_bounds = [curve.point(t0).ok(), curve.point(t1).ok()];
        let closed = match (p_bounds[0], p_bounds[1]) {
            (Some(a), Some(b)) => (a - b).norm() <= CONFUSION,
            _ => false,
        };
        for (j, &maybe_p) in p_bounds.iter().enumerate() {
            let Some(p) = maybe_p else { continue };
            let tj = if j == 0 { t0 } else { t1 };
            let covered = paves.iter().any(|pv| {
                let vp = engine.table.vertex_point(pv.vertex);
                let vt = engine.table.tolerance_of(pv.vertex);
                (pv.t - tj).abs() <= P_CONFUSION || (vp - p).norm() <= vt + tol_r3d + CONFUSION
            });
            if covered {
                continue;
            }
            if j == 1
                && closed
                && let Some(start) = paves
                    .iter()
                    .find(|pv| (pv.t - t0).abs() <= P_CONFUSION)
                    .copied()
            {
                // The closed curve shares the start vertex at its end.
                add_pave(&mut paves, t1, start.vertex);
                continue;
            }
            if !point_on_face(engine, contact.f1, p, tol_r3d)
                || !point_on_face(engine, contact.f2, p, tol_r3d)
            {
                continue;
            }
            let v = engine.table.push_vertex(p, tol_r3d);
            add_pave(&mut paves, tj, v);
        }
        paves.sort_by(|a, b| a.t.partial_cmp(&b.t).unwrap_or(std::cmp::Ordering::Equal));
        // Merge paves sharing a parameter slot.
        let mut distinct: Vec<CurvePave> = Vec::new();
        for pv in paves {
            if distinct
                .last()
                .is_none_or(|p| (pv.t - p.t).abs() > P_CONFUSION)
            {
                distinct.push(pv);
            }
        }
        if distinct.len() < 2 {
            continue;
        }
        for w in distinct.windows(2) {
            let (a, b) = (w[0], w[1]);
            if (b.t - a.t).abs() <= P_CONFUSION {
                continue;
            }
            if !block_valid(engine, contact.f1, contact.f2, &curve, a.t, b.t, tol_r3d) {
                continue;
            }
            // Existing face-book or shared edge covering the whole block:
            // reuse it instead of creating a new section edge.
            let tm = 0.5 * (a.t + b.t);
            let mut candidates: Vec<RowId> = Vec::new();
            for &sid in &coll.on_in_blocks {
                let rep = engine.table.real_segment(sid);
                let seg = engine.table.segment(rep);
                let e = seg.edge.unwrap_or(seg.original_edge);
                if !candidates.contains(&e) {
                    candidates.push(e);
                }
            }
            for &e in &shared {
                if !candidates.contains(&e) {
                    candidates.push(e);
                }
            }
            let mut reused = None;
            let v_tol = engine
                .table
                .tolerance_of(a.vertex)
                .max(engine.table.tolerance_of(b.vertex));
            let real_tol = tol_r3d.max(v_tol) + fuzzy;
            let mut block_pts = Vec::new();
            let mut pts_ok = true;
            for t in [a.t, tm, b.t] {
                match curve.point(t) {
                    Ok(p) => block_pts.push(p),
                    Err(_) => {
                        pts_ok = false;
                        break;
                    }
                }
            }
            if pts_ok {
                for e in candidates {
                    let Some(ec) = engine.table.edge_curve(e) else {
                        continue;
                    };
                    let Some(er) = engine.table.row(e).edge_range else {
                        continue;
                    };
                    let mut max_dist = 0.0f64;
                    let mut ok = true;
                    for &p in &block_pts {
                        match ocad_geom::project::curve_closest_point(ec, er, p) {
                            Ok((_, dist)) if dist <= real_tol => max_dist = max_dist.max(dist),
                            _ => {
                                ok = false;
                                break;
                            }
                        }
                    }
                    if ok {
                        reused = Some((e, max_dist));
                        break;
                    }
                }
            }
            if let Some((e, tol_new)) = reused {
                if tol_new > engine.table.tolerance_of(e) {
                    engine.table.grow_edge_tolerance(e, tol_new);
                    let verts: Vec<RowId> = engine
                        .table
                        .row(e)
                        .sub_rows
                        .iter()
                        .copied()
                        .filter(|&r| engine.table.row(r).kind == crate::ledger::RowKind::Vertex)
                        .collect();
                    for v in verts {
                        engine.table.grow_vertex_tolerance(v, tol_new);
                    }
                }
                continue;
            }
            let Ok(_new_row) = engine.table.push_split_edge(
                curve.clone(),
                (a.t, b.t),
                a.vertex,
                b.vertex,
                tol_r3d,
            ) else {
                continue;
            };
            // The edge creation raises its endpoint vertices to the
            // curve tolerance plus the precision offset.
            for v in [a.vertex, b.vertex] {
                let need = tol_r3d + 1.0e-12;
                engine.table.grow_vertex_tolerance(v, need);
            }
        }
    }
}

/// The face-zone phase body: currently the first stage (touch points,
/// curve paving and section edge rows).
pub(crate) fn run_make_blocks(engine: &mut SplitEngine) {
    if engine.table.contacts_ff().is_empty() {
        return;
    }
    treat_points(engine);
    let count = engine.table.contacts_ff().len();
    for ci in 0..count {
        process_pair(engine, ci);
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::engine::{Phase, SplitEngine};
    use crate::ledger::SplitTolerance;
    use nalgebra::{Matrix3, Rotation3, Vector3};
    use ocad_build::prim;
    use ocad_math::Rigid3;

    #[test]
    fn rotated_boxes_emit_the_section_edge_row() {
        let a = prim::box_solid([0.0; 3], 1.0, 1.0, 1.0).unwrap();
        let b0 = prim::box_solid([0.0; 3], 1.0, 1.0, 1.0).unwrap();
        let rot: Matrix3<f64> = Rotation3::from_axis_angle(
            &nalgebra::Unit::new_normalize(Vector3::new(0.0, 0.0, 1.0)),
            45.0f64.to_radians(),
        )
        .into_inner();
        let b = ocad_build::transformed_body(&b0, &Rigid3::new(rot, Vector3::zeros()));
        let mut before_engine = SplitEngine::load(
            &a,
            &b,
            SplitTolerance {
                vertex: 1.0e-7,
                fuzzy: 0.0,
            },
        )
        .unwrap();
        before_engine.stop_after = Some(Phase::MakeSplitEdges);
        let before = before_engine
            .run()
            .unwrap()
            .summaries
            .last()
            .unwrap()
            .1
            .clone();
        let mut engine = SplitEngine::load(
            &a,
            &b,
            SplitTolerance {
                vertex: 1.0e-7,
                fuzzy: 0.0,
            },
        )
        .unwrap();
        engine.stop_after = Some(Phase::MakeBlocks);
        let report = engine.run().unwrap();
        let after = report.summaries.last().unwrap().1.clone();
        assert_eq!(after.counts.n_e, before.counts.n_e + 1);
        assert_eq!(after.counts.n_v, before.counts.n_v);
        let first_new = before_engine.table.nb_rows() as u32;
        let new_edges: Vec<RowId> = (first_new..engine.table.nb_rows() as u32)
            .map(RowId)
            .filter(|&r| {
                engine.table.row(r).kind == crate::ledger::RowKind::Edge
                    && engine.table.is_new_row(r)
            })
            .collect();
        assert_eq!(new_edges.len(), 1);
        let row = engine.table.row(new_edges[0]);
        assert!(row.curve.is_some());
        let (t0, t1) = row.edge_range.unwrap();
        assert!(t0 < t1);
        assert_eq!(
            row.sub_rows
                .iter()
                .filter(|&&r| engine.table.row(r).kind == crate::ledger::RowKind::Vertex)
                .count(),
            2
        );
    }
}
