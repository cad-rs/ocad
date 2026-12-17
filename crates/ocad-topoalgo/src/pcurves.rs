//! The face-pcurve phase (tech-selection §27.3, §27.21): the
//! untouched-edge release, the boundary-book refine, the micro-edge
//! removal, and the pcurve pass over the interior, boundary, and
//! section blocks.
//!
//! Kernel crate: pure computation (chapter 6, rule 4).

use std::collections::BTreeSet;

use ocad_brep::Surface;
use ocad_geom::{Curve2, ParamCurve2, TrimmedCurve2};

use crate::engine::SplitEngine;
use crate::ledger::{NO_EDGE, RowId, RowKind, SegmentId, SplitTable};
use crate::projection::{adjust_to_window, fit_target, image_deviation, project_curve};
use crate::shrink::P_CONFUSION;

/// The real-space margin added to a vertex tolerance grown to a
/// measured distance.
const D_TOLERANCE: f64 = 1.0e-12;
/// The relative margin kept on the deviation measured for a copied
/// image.
const DEVIATION_MARGIN: f64 = 1.0 + 1.0e-5;
/// The sample count of the lift check that admits a copied image.
const COPY_CHECK_SAMPLES: usize = 32;

/// The phase body, in the reference order: the interference records
/// follow the same-surface vertex chains, untouched edges release their
/// pool, every boundary book is rebuilt from its face's own sub-rows,
/// micro edges drop out of every book, and the pcurves are attached.
pub(crate) fn run_make_pcurves(engine: &mut SplitEngine) {
    crate::phases::update_interfs_with_sd_vertices(&mut engine.table);
    engine.table.release_segments();
    engine.table.refine_face_on();
    remove_micro_edges(engine);
    make_face_pcurves(engine);
}

/// One prepared plane image awaiting attachment.
struct PreparedImage {
    edge: RowId,
    face: RowId,
    curve: Curve2,
    tolerance: f64,
    range: (f64, f64),
}

/// The prepare pass: planar faces met by a candidate pair get exact
/// 2D images for their boundary edges ahead of the tolerance-sensitive
/// phases, so later passes see the images as stored workspace data.
/// Faces whose edges already carry a stored image (or an attached one)
/// stay untouched, and curved faces wait for the pcurve phase.
pub(crate) fn run_prepare(engine: &mut SplitEngine) {
    let mut faces: BTreeSet<RowId> = BTreeSet::new();
    for (k1, k2) in [
        (RowKind::Vertex, RowKind::Face),
        (RowKind::Edge, RowKind::Face),
        (RowKind::Face, RowKind::Face),
    ] {
        for (a, b) in crate::pairscan::scan(&engine.table, k1, k2) {
            for r in [a, b] {
                if engine.table.row(r).kind == RowKind::Face {
                    faces.insert(r);
                }
            }
        }
    }
    let mut attachments: Vec<PreparedImage> = Vec::new();
    for face in faces {
        let Some(surface) = face_carrier(engine, face) else {
            continue;
        };
        if !matches!(surface, Surface::Plane(_)) {
            continue;
        }
        let window = face_window(engine, face);
        let sub = engine.table.row(face).sub_rows.clone();
        for r in sub {
            if engine.table.row(r).kind != RowKind::Edge || engine.table.row(r).flag.is_some() {
                continue;
            }
            if engine.table.pcurve_of(r, face).is_some()
                || input_image(engine, r, face, None).is_some()
            {
                continue;
            }
            let Some(range) = engine.table.row(r).edge_range else {
                continue;
            };
            let Some(curve) = engine.table.edge_curve(r).cloned() else {
                continue;
            };
            let edge_tolerance = engine.table.tolerance_of(r);
            let Some(image) = project_curve(&surface, &curve, range, fit_target(edge_tolerance))
            else {
                continue;
            };
            let placed = adjust_to_window(&surface, &image.curve, range, window);
            attachments.push(PreparedImage {
                edge: r,
                face,
                curve: placed,
                tolerance: image.tolerance,
                range,
            });
        }
    }
    for image in attachments {
        engine.table.attach_pcurve(
            image.edge,
            image.face,
            image.curve,
            image.tolerance,
            image.range,
        );
    }
}

/// One pcurve request: an edge row on a face row, through the segment
/// it was booked with.
#[derive(Debug, Clone, Copy)]
struct PcurveRequest {
    edge: RowId,
    face: RowId,
    segment: Option<SegmentId>,
    /// A section-edge request: the end vertices are re-checked against
    /// the attached image.
    section: bool,
}

/// Attaches the pcurves in the reference order: every face's interior
/// and boundary blocks first, then the section edges on both faces of
/// their curve.
fn make_face_pcurves(engine: &mut SplitEngine) {
    let requests = collect_requests(engine);
    for request in requests {
        attach(engine, &request);
    }
}

/// The requests: the interior blocks unconditionally, the boundary
/// blocks that carry no pcurve yet, and one section request per
/// (edge, face) pair of the face/face curves.
fn collect_requests(engine: &SplitEngine) -> Vec<PcurveRequest> {
    let table = &engine.table;
    let mut requests = Vec::new();
    for i in 0..table.nb_source() {
        let face = RowId(i as u32);
        if table.row(face).kind != RowKind::Face {
            continue;
        }
        let Some(sides) = table.sides_of(face) else {
            continue;
        };
        for &sid in sides.blocks_in.iter().chain(sides.blocks_on.iter()) {
            let Some(edge) = table.segment(sid).edge else {
                continue;
            };
            let on_boundary = sides.blocks_on.contains(&sid);
            if on_boundary && has_pcurve(engine, edge, face, Some(sid)) {
                continue;
            }
            requests.push(PcurveRequest {
                edge,
                face,
                segment: Some(sid),
                section: false,
            });
        }
    }
    let mut seen: BTreeSet<(RowId, RowId)> = BTreeSet::new();
    for contact in table.contacts_ff() {
        for &ci in &contact.curves {
            for &sid in &table.section_curves()[ci].segments {
                let Some(edge) = table.segment(sid).edge else {
                    continue;
                };
                for face in [contact.f1, contact.f2] {
                    if seen.insert((edge, face)) {
                        requests.push(PcurveRequest {
                            edge,
                            face,
                            segment: Some(sid),
                            section: true,
                        });
                    }
                }
            }
        }
    }
    requests
}

/// Whether the edge row already carries a pcurve on the face row:
/// attached in the table, or stored on the input body for the segment's
/// original edge.
fn has_pcurve(engine: &SplitEngine, edge: RowId, face: RowId, segment: Option<SegmentId>) -> bool {
    engine.table.pcurve_of(edge, face).is_some()
        || input_image(engine, edge, face, segment).is_some()
}

/// The pcurve the input body stores for the edge row's source edge on
/// the face, trimmed to the row's parameter range: the rows of split
/// edges inherit their original edge's pcurve on its own faces.
fn input_image(
    engine: &SplitEngine,
    edge: RowId,
    face: RowId,
    segment: Option<SegmentId>,
) -> Option<Curve2> {
    let table = &engine.table;
    let source = if table.row(edge).operand < 2 {
        edge
    } else {
        let original = table.segment(segment?).original_edge;
        if original == NO_EDGE {
            return None;
        }
        original
    };
    if table.row(face).operand >= 2 || table.row(source).operand != table.row(face).operand {
        return None;
    }
    let body = &engine.bodies[table.row(face).operand as usize];
    let stored = body.face_pcurve(
        ocad_topo::FaceId(table.row(face).source),
        ocad_topo::EdgeId(table.row(source).source),
    )?;
    let range = table.row(edge).edge_range?;
    if (range.0 - stored.range.0).abs() <= P_CONFUSION
        && (range.1 - stored.range.1).abs() <= P_CONFUSION
    {
        return Some(stored.curve.clone());
    }
    Some(Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis: stored.curve.clone(),
        u1: range.0,
        u2: range.1,
        sense: true,
    })))
}

/// The image a common-group member already carries on the face's
/// carrier: the group's geometry is one, so the member's pcurve
/// transfers to this edge.
fn copy_source(engine: &SplitEngine, segment: Option<SegmentId>, face: RowId) -> Option<Curve2> {
    let table = &engine.table;
    let sid = segment?;
    let group = table.group_of(sid)?;
    if table.group(group).members().len() < 2 {
        return None;
    }
    for &member in table.group(group).members() {
        if member == sid {
            continue;
        }
        let edge = table.segment(member).edge?;
        if let Some(attached) = table.pcurve_of(edge, face) {
            return Some(attached.curve.clone());
        }
        if let Some(image) = input_image(engine, edge, face, Some(member)) {
            return Some(image);
        }
    }
    None
}

/// The carrier of a face row.
fn face_carrier(engine: &SplitEngine, face: RowId) -> Option<Surface> {
    let row = engine.table.row(face);
    let body = engine.bodies.get(row.operand as usize)?;
    body.face(ocad_topo::FaceId(row.source))
        .ok()
        .map(|g| g.surface.clone())
}

/// The face's explicit parameter window, when it carries one.
fn face_window(engine: &SplitEngine, face: RowId) -> Option<(f64, f64, f64, f64)> {
    let row = engine.table.row(face);
    let body = engine.bodies.get(row.operand as usize)?;
    body.face(ocad_topo::FaceId(row.source))
        .ok()
        .and_then(|g| g.window)
}

/// Attaches one pcurve. An attached or input-stored image is kept (the
/// reference only re-checks it); a common-group member's image is copied
/// onto a boundary block when it fits the edge; everything else is
/// projected onto the carrier and placed in the face's parameter window.
/// The edge tolerance never drops below the image deviation, and a
/// section edge's end vertices grow to the lifted endpoint gaps.
fn attach(engine: &mut SplitEngine, request: &PcurveRequest) {
    let PcurveRequest {
        edge,
        face,
        segment,
        section,
    } = *request;
    if engine.table.pcurve_of(edge, face).is_some() {
        if section {
            update_vertices(engine, edge, face);
        }
        return;
    }
    if let Some(image) = input_image(engine, edge, face, segment) {
        let tolerance = engine.table.tolerance_of(edge);
        let range = engine.table.row(edge).edge_range.unwrap_or((0.0, 0.0));
        engine
            .table
            .attach_pcurve(edge, face, image, tolerance, range);
        if section {
            update_vertices(engine, edge, face);
        }
        return;
    }
    let Some(surface) = face_carrier(engine, face) else {
        return;
    };
    let Some(range) = engine.table.row(edge).edge_range else {
        return;
    };
    let Some(curve) = engine.table.edge_curve(edge).cloned() else {
        return;
    };
    let edge_tolerance = engine.table.tolerance_of(edge);
    if !section
        && let Some(image) = copy_source(engine, segment, face)
        && let Some(deviation) =
            image_deviation(&surface, &curve, range, &image, COPY_CHECK_SAMPLES)
    {
        let tolerance = edge_tolerance.max(deviation * DEVIATION_MARGIN);
        engine.table.grow_edge_tolerance(edge, tolerance);
        let vertices = engine.table.row(edge).sub_rows.clone();
        for v in vertices {
            engine.table.grow_vertex_tolerance(v, tolerance);
        }
        engine
            .table
            .attach_pcurve(edge, face, image, tolerance, range);
        return;
    }
    let window = face_window(engine, face);
    let Some(image) = project_curve(&surface, &curve, range, fit_target(edge_tolerance)) else {
        return;
    };
    let placed = adjust_to_window(&surface, &image.curve, range, window);
    engine.table.grow_edge_tolerance(edge, image.tolerance);
    engine
        .table
        .attach_pcurve(edge, face, placed, image.tolerance, range);
    if section {
        update_vertices(engine, edge, face);
    }
}

/// Grows the tolerance of the edge's end vertices to the gap between
/// the 3D curve and the lifted image at the range ends (the reference's
/// endpoint check on section edges).
fn update_vertices(engine: &mut SplitEngine, edge: RowId, face: RowId) {
    let Some(surface) = face_carrier(engine, face) else {
        return;
    };
    let table = &engine.table;
    let Some(image) = table.pcurve_of(edge, face).map(|p| p.curve.clone()) else {
        return;
    };
    let Some(curve) = table.edge_curve(edge).cloned() else {
        return;
    };
    let Some(range) = table.row(edge).edge_range else {
        return;
    };
    let row = table.row(edge);
    let Some(first) = row.sub_rows.first().copied() else {
        return;
    };
    let last = row.sub_rows.last().copied().unwrap_or(first);
    let mut gaps: Vec<(RowId, f64)> = Vec::new();
    for (t, vertex) in [(range.0, first), (range.1, last)] {
        let (Ok(on_curve), Ok(uv)) = (curve.point(t), image.value(t)) else {
            continue;
        };
        let Ok(lifted) = surface.point(uv.x, uv.y) else {
            continue;
        };
        let gap = (lifted - on_curve).norm();
        if gap > table.tolerance_of(vertex) {
            gaps.push((vertex, gap + D_TOLERANCE));
        }
    }
    let table = &mut engine.table;
    for (vertex, tolerance) in gaps {
        table.grow_vertex_tolerance(vertex, tolerance);
    }
}

/// Removes the pave blocks of closed micro edges: over edges that were
/// split, a block whose two endpoints are the same vertex and whose
/// range cannot be shrunk collapses to a point and is dropped from the
/// pools, the section curves, and every face book.
fn remove_micro_edges(engine: &mut SplitEngine) {
    let fuzzy = engine.table.tolerance().fuzzy;
    let mut fence: BTreeSet<SegmentId> = BTreeSet::new();
    let mut candidates: Vec<(RowId, SegmentId)> = Vec::new();
    {
        let table = &engine.table;
        for i in 0..table.nb_source() {
            let edge = RowId(i as u32);
            if table.row(edge).kind != RowKind::Edge {
                continue;
            }
            let pool = table.segments_of(edge);
            if pool.len() < 2 {
                continue;
            }
            let original = table.segment(pool[0]).original_edge;
            if table.row(original).flag.is_some() {
                continue;
            }
            for &sid in pool {
                let real = table.real_segment(sid);
                if fence.insert(real) {
                    candidates.push((edge, real));
                }
            }
        }
    }
    let mut micro: BTreeSet<RowId> = BTreeSet::new();
    for (edge, sid) in candidates {
        let (v1, v2) = engine.table.segment(sid).indices();
        if v1 != v2 {
            continue;
        }
        crate::phases::fill_shrunk_data(&mut engine.table, &[(edge, edge)], fuzzy);
        if !engine.table.segment(sid).has_shrunk_data()
            && let Some(e) = engine.table.segment(sid).edge
        {
            micro.insert(e);
        }
    }
    if micro.is_empty() {
        return;
    }
    remove_pave_blocks(&mut engine.table, &micro);
}

/// Drops every segment attached to one of `edges` from the pools, the
/// section curves, and the three block books of every face.
fn remove_pave_blocks(table: &mut SplitTable, edges: &BTreeSet<RowId>) {
    let attached = |table: &SplitTable, sid: SegmentId| {
        table.segment(sid).edge.is_some_and(|e| edges.contains(&e))
    };
    let mut pools: Vec<(RowId, Vec<SegmentId>)> = Vec::new();
    let mut curves: Vec<(usize, Vec<SegmentId>)> = Vec::new();
    let mut books: Vec<(RowId, [Vec<SegmentId>; 3])> = Vec::new();
    {
        for i in 0..table.nb_rows() {
            let row = RowId(i as u32);
            if table.row(row).kind != RowKind::Edge {
                continue;
            }
            let kept: Vec<SegmentId> = table
                .segments_of(row)
                .iter()
                .copied()
                .filter(|&sid| !attached(table, sid))
                .collect();
            if kept.len() != table.segments_of(row).len() {
                pools.push((row, kept));
            }
        }
        for (ci, curve) in table.section_curves().iter().enumerate() {
            let kept: Vec<SegmentId> = curve
                .segments
                .iter()
                .copied()
                .filter(|&sid| !attached(table, sid))
                .collect();
            if kept.len() != curve.segments.len() {
                curves.push((ci, kept));
            }
        }
        for i in 0..table.nb_source() {
            let row = RowId(i as u32);
            if table.row(row).kind != RowKind::Face {
                continue;
            }
            let Some(sides) = table.sides_of(row) else {
                continue;
            };
            let books_of = [
                sides.blocks_in.clone(),
                sides.blocks_on.clone(),
                sides.blocks_sc.clone(),
            ];
            let kept: Vec<Vec<SegmentId>> = books_of
                .iter()
                .map(|b| {
                    b.iter()
                        .copied()
                        .filter(|&sid| !attached(table, sid))
                        .collect()
                })
                .collect();
            if kept
                .iter()
                .zip(books_of.iter())
                .any(|(k, b)| k.len() != b.len())
            {
                books.push((row, [kept[0].clone(), kept[1].clone(), kept[2].clone()]));
            }
        }
    }
    for (row, kept) in pools {
        table.pool_replace(row, kept);
    }
    for (ci, kept) in curves {
        table.section_curves_mut()[ci].segments = kept;
    }
    for (row, kept) in books {
        let sides = table.sides_mut(row);
        sides.blocks_in = kept[0].iter().copied().collect();
        sides.blocks_on = kept[1].iter().copied().collect();
        sides.blocks_sc = kept[2].iter().copied().collect();
    }
    table.remove_pcurves_of(edges);
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::ledger::RowKind;
    use crate::{Phase, SplitTolerance, image_deviation, surface_to_uv};
    use nalgebra::{Vector3, Vector4};
    use ocad_brep::{Body, Pcurve, Surface};
    use ocad_build::{prim, transformed_body};
    use ocad_math::Rigid3;
    use ocad_topo::{EdgeId, FaceId};

    const VERTEX_TOL: f64 = 1.0e-7;

    fn run_to(a: &Body, b: &Body, phase: Phase) -> SplitEngine {
        let mut engine = SplitEngine::load(
            a,
            b,
            SplitTolerance {
                vertex: VERTEX_TOL,
                fuzzy: 0.0,
            },
        )
        .unwrap();
        engine.stop_after = Some(phase);
        let _ = engine.run().unwrap();
        engine
    }

    fn rotated_boxes() -> (Body, Body) {
        let a = prim::box_solid([0.0; 3], 1.0, 1.0, 1.0).unwrap();
        let b0 = prim::box_solid([0.0; 3], 1.0, 1.0, 1.0).unwrap();
        let angle = std::f64::consts::FRAC_PI_4;
        let rot = nalgebra::Rotation3::from_axis_angle(
            &nalgebra::Unit::new_normalize(Vector3::new(0.0, 0.0, 1.0)),
            angle,
        )
        .into_inner();
        let b = transformed_body(&b0, &Rigid3::new(rot, Vector3::zeros()));
        (a, b)
    }

    /// The lifted image of `pcurve` over the edge row, checked against the
    /// edge curve.
    fn deviation(engine: &SplitEngine, edge: RowId, face: RowId) -> f64 {
        let table = &engine.table;
        let pcurve = table.pcurve_of(edge, face).unwrap();
        let row = table.row(face);
        let surface = engine.bodies[row.operand as usize]
            .face(FaceId(row.source))
            .unwrap()
            .surface
            .clone();
        image_deviation(
            &surface,
            table.edge_curve(edge).unwrap(),
            table.row(edge).edge_range.unwrap(),
            &pcurve.curve,
            64,
        )
        .unwrap()
    }

    #[test]
    fn section_edges_carry_a_line_image_on_both_faces() {
        let (a, b) = rotated_boxes();
        let engine = run_to(&a, &b, Phase::MakePcurves);
        let table = &engine.table;
        let mut booked: Vec<(RowId, RowId)> = Vec::new();
        for contact in table.contacts_ff() {
            for &ci in &contact.curves {
                for &sid in &table.section_curves()[ci].segments {
                    let Some(edge) = table.segment(sid).edge else {
                        continue;
                    };
                    for face in [contact.f1, contact.f2] {
                        let pcurve = table
                            .pcurve_of(edge, face)
                            .expect("a section edge carries an image on both faces");
                        assert!(
                            matches!(pcurve.curve, Curve2::Line(_)),
                            "{:?}",
                            pcurve.curve
                        );
                        assert!(deviation(&engine, edge, face) < 1.0e-9);
                        booked.push((edge, face));
                    }
                }
            }
        }
        assert!(!booked.is_empty(), "the rotated boxes emit a section edge");
        // Every ON block of the input faces was booked too, so the table
        // holds at least the section images plus the boundary images.
        assert!(table.pcurves().len() > booked.len());
    }

    #[test]
    fn untouched_edges_release_their_pool_and_leave_the_boundary_books() {
        let (a, b) = rotated_boxes();
        let before = run_to(&a, &b, Phase::MakeBlocks);
        let after = run_to(&a, &b, Phase::MakePcurves);
        let mut released = 0usize;
        for i in 0..after.table.nb_source() {
            let edge = RowId(i as u32);
            if after.table.row(edge).kind != RowKind::Edge || after.table.row(edge).flag.is_some() {
                continue;
            }
            let before_pool = before.table.segments_of(edge);
            let is_released = before.table.row(edge).segments_slot.is_some()
                && after.table.row(edge).segments_slot.is_none();
            if is_released {
                assert_eq!(before_pool.len(), 1);
                assert!(after.table.group_of(before_pool[0]).is_none());
                let (v1, v2) = before.table.segment(before_pool[0]).indices();
                assert!(!after.table.is_new_row(v1) && !after.table.is_new_row(v2));
                released += 1;
            } else {
                assert_eq!(
                    before_pool.len(),
                    after.table.segments_of(edge).len(),
                    "a touched edge keeps its pool"
                );
            }
        }
        assert!(released > 0);
        for i in 0..after.table.nb_source() {
            let face = RowId(i as u32);
            if after.table.row(face).kind != RowKind::Face {
                continue;
            }
            if let Some(sides) = after.table.sides_of(face) {
                for sid in sides.blocks_on.iter() {
                    assert!(after.table.segment(*sid).has_edge());
                }
            }
        }
    }

    /// A unit box whose faces carry degree-one spline pcurves for every
    /// edge: a kind the projection never produces for a line, so an
    /// inherited image is told apart from a projected one.
    fn box_with_pcurves() -> Body {
        let mut body = prim::box_solid([0.0; 3], 1.0, 1.0, 1.0).unwrap();
        for f in 0..body.topo().len_faces() {
            let face = FaceId(f as u32);
            let surface = body.face(face).unwrap().surface.clone();
            let uses: Vec<_> = body.topo().iter_face_edge_uses(face).collect();
            for use_ in uses {
                let edge = body.edge(use_.edge).unwrap().clone();
                let uv = |t: f64| {
                    let (u, v) = surface_to_uv(&surface, edge.curve.point(t).unwrap()).unwrap();
                    Vector4::new(u, v, 0.0, 1.0)
                };
                let spline = ocad_geom::interpolate::interpolate_curve(
                    &[uv(edge.range.0), uv(edge.range.1)],
                    edge.range,
                )
                .unwrap();
                body.add_face_pcurve(
                    face,
                    Pcurve {
                        edge: use_.edge,
                        curve: Curve2::Spline(spline),
                        range: edge.range,
                        sense: None,
                    },
                )
                .unwrap();
            }
        }
        body
    }

    #[test]
    fn common_groups_copy_the_input_pcurve_onto_the_shared_face() {
        let a = box_with_pcurves();
        let b = transformed_body(
            &a,
            &Rigid3::new(nalgebra::Matrix3::identity(), Vector3::new(1.0, 0.0, 0.0)),
        );
        assert!(
            !b.face(FaceId(0)).unwrap().pcurves.is_empty(),
            "rows survive the transform"
        );
        let engine = run_to(&a, &b, Phase::MakePcurves);
        let table = &engine.table;
        assert!(table.group_count() > 0, "coincident faces pair their edges");
        // The shared face of the second box: the plane x = 1.
        let shared = (0..table.nb_source())
            .map(|i| RowId(i as u32))
            .find(|&face| {
                table.row(face).kind == RowKind::Face
                    && table.row(face).operand == 1
                    && matches!(
                        engine.bodies[1].face(FaceId(table.row(face).source)),
                        Ok(g) if matches!(&g.surface, Surface::Plane(pl) if (pl.origin().x - 1.0).abs() < 1.0e-12)
                    )
            })
            .expect("the translated box has its face on the shared plane");
        let sides = table.sides_of(shared).unwrap();
        let mut copied = 0usize;
        for sid in sides.blocks_on.iter() {
            let segment = table.segment(*sid);
            let Some(edge) = segment.edge else {
                continue;
            };
            if table.row(segment.original_edge).operand != 0 {
                continue;
            }
            let pcurve = table
                .pcurve_of(edge, shared)
                .expect("the first box's edge carries its image on the shared face");
            assert!(
                matches!(pcurve.curve, Curve2::Spline(_)),
                "the image is the second box's own spline row, not a projection: {:?}",
                pcurve.curve
            );
            assert!(deviation(&engine, edge, shared) < 1.0e-9);
            copied += 1;
        }
        assert!(copied > 0, "the shared face lists the first box's edges");
    }

    #[test]
    fn prepare_attaches_plane_images_to_encountered_faces() {
        let a = prim::box_solid([0.0; 3], 1.0, 1.0, 1.0).unwrap();
        let b0 = prim::box_solid([0.0; 3], 1.0, 1.0, 1.0).unwrap();
        let b = transformed_body(
            &b0,
            &Rigid3::new(nalgebra::Matrix3::identity(), Vector3::new(1.0, 0.0, 0.0)),
        );
        let engine = run_to(&a, &b, Phase::Prepare);
        let table = &engine.table;
        assert!(
            !table.pcurves().is_empty(),
            "touching plane faces build images"
        );
        for pcurve in table.pcurves() {
            let row = table.row(pcurve.face);
            let surface = engine.bodies[row.operand as usize]
                .face(FaceId(row.source))
                .unwrap()
                .surface
                .clone();
            assert!(matches!(surface, Surface::Plane(_)));
            assert_eq!(pcurve.range, table.row(pcurve.edge).edge_range.unwrap());
            let curve = table.edge_curve(pcurve.edge).unwrap();
            let range = table.row(pcurve.edge).edge_range.unwrap();
            let dev = image_deviation(&surface, curve, range, &pcurve.curve, 32).unwrap();
            assert!(dev < 1.0e-9, "plane image deviates {dev:e}");
        }
    }

    #[test]
    fn prepare_skips_far_faces_stored_rows_and_curved_faces() {
        let a = prim::box_solid([0.0; 3], 1.0, 1.0, 1.0).unwrap();
        let far = prim::box_solid([5.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let far_engine = run_to(&a, &far, Phase::Prepare);
        assert!(
            far_engine.table.pcurves().is_empty(),
            "no candidate pair, no build"
        );

        let stored = box_with_pcurves();
        let moved = transformed_body(
            &stored,
            &Rigid3::new(nalgebra::Matrix3::identity(), Vector3::new(1.0, 0.0, 0.0)),
        );
        let stored_engine = run_to(&stored, &moved, Phase::Prepare);
        assert!(
            stored_engine.table.pcurves().is_empty(),
            "stored input rows win over the pre-build"
        );

        let sphere = prim::sphere_solid(1.0).unwrap();
        let box_near = prim::box_solid([0.5, -0.5, 0.5], 0.5, 0.5, 0.5).unwrap();
        let curved_engine = run_to(&sphere, &box_near, Phase::Prepare);
        let table = &curved_engine.table;
        for pcurve in table.pcurves() {
            let row = table.row(pcurve.face);
            let surface = curved_engine.bodies[row.operand as usize]
                .face(FaceId(row.source))
                .unwrap()
                .surface
                .clone();
            assert!(matches!(surface, Surface::Plane(_)));
        }
        let sphere_face = table.face_row(0, FaceId(0));
        let seam = table.edge_row(0, EdgeId(1));
        assert!(
            table.pcurve_of(seam, sphere_face).is_none(),
            "the curved face waits for the pcurve phase"
        );
        let pole = table.edge_row(0, EdgeId(0));
        assert!(table.pcurve_of(pole, sphere_face).is_none());
    }
}
