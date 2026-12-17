//! The face-pcurve phase (tech-selection §27.3, §27.21): the
//! untouched-edge release, the boundary-book refine, the micro-edge
//! removal, and the pcurve pass over the interior, boundary, and
//! section blocks.
//!
//! Kernel crate: pure computation (chapter 6, rule 4).

use std::collections::BTreeSet;

use nalgebra::Vector4;
use ocad_brep::{Curve3, Surface};
use ocad_geom::{Curve2, ParamCurve2, TrimmedCurve2};

use crate::domain::{DomainSide, point_in_domain};
use crate::engine::SplitEngine;
use crate::ledger::{NO_EDGE, RowId, RowKind, SegmentId, SplitTable};
use crate::projection::{
    fit_target, image_deviation, project_curve, surface_periods, translate_curve2,
};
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
            let placed = adjust_pcurve_on_face(engine, face, &image.curve, range);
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
    /// A boundary (ON book) request: a common-group member's image may
    /// be copied in place of a projection.
    boundary: bool,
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
                boundary: on_boundary,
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
                            boundary: false,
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
/// transfers to this edge. The image is parameterized in the original
/// edge's parameter over the member block's range; `edge` names the
/// member's original edge for the direction comparison.
struct CopySource {
    curve: Curve2,
    range: (f64, f64),
    edge: RowId,
}

fn copy_source(
    engine: &SplitEngine,
    segment: Option<SegmentId>,
    face: RowId,
) -> Option<CopySource> {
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
        let segment = table.segment(member);
        let Some(edge) = segment.edge else {
            continue;
        };
        let (a, b) = segment.range();
        let range = (a.min(b), a.max(b));
        let original = segment.original_edge;
        if original == NO_EDGE || table.row(original).operand >= 2 {
            continue;
        }
        if let Some(attached) = table.pcurve_of(edge, face) {
            return Some(CopySource {
                curve: attached.curve.clone(),
                range,
                edge: original,
            });
        }
        if let Some(attached) = table.pcurve_of(original, face) {
            return Some(CopySource {
                curve: attached.curve.clone(),
                range,
                edge: original,
            });
        }
        if let Some(image) = input_image(engine, edge, face, Some(member)) {
            return Some(CopySource {
                curve: image,
                range,
                edge: original,
            });
        }
    }
    None
}

/// Whether the destination and source 3D edges run in opposite
/// directions: sample points along the destination and compare the
/// tangent with the source tangent at the projected foot.
fn edges_reverse(dst: &Curve3, dst_range: (f64, f64), src: &Curve3, src_range: (f64, f64)) -> bool {
    let (lo, hi) = (dst_range.0.min(dst_range.1), dst_range.0.max(dst_range.1));
    let src_range = (src_range.0.min(src_range.1), src_range.0.max(src_range.1));
    if hi - lo <= P_CONFUSION {
        return false;
    }
    const STEPS: usize = 11;
    let dt = (hi - lo) / STEPS as f64;
    for i in 1..STEPS {
        let t = lo + i as f64 * dt;
        let (Ok(p), Ok(d)) = (dst.point(t), dst.derivative(t)) else {
            continue;
        };
        if d.norm() <= 1.0e-12 {
            continue;
        }
        let Ok((s_t, _)) = ocad_geom::project::curve_closest_point(src, src_range, p) else {
            continue;
        };
        let Ok(sd) = src.derivative(s_t) else {
            continue;
        };
        if sd.norm() <= 1.0e-12 {
            continue;
        }
        return d.dot(&sd) < 0.0;
    }
    false
}

/// Re-parameterizes `curve` from `src` onto `dst`, reversing the
/// traversal when requested: equal parameter spans keep the carrier in
/// closed form (a line translate/flip, a circle/ellipse frame rotation
/// or reflection), every other case is sampled and interpolated onto the
/// destination range.
fn rebase_oriented(
    curve: &Curve2,
    src: (f64, f64),
    dst: (f64, f64),
    reverse: bool,
) -> Option<Curve2> {
    let (s0, s1) = (src.0.min(src.1), src.0.max(src.1));
    let (d0, d1) = (dst.0.min(dst.1), dst.0.max(dst.1));
    if d1 <= d0 || s1 <= s0 {
        return None;
    }
    if !reverse && (s0 - d0).abs() <= P_CONFUSION && (s1 - d1).abs() <= P_CONFUSION {
        return Some(curve.clone());
    }
    let equal_span = ((s1 - s0) - (d1 - d0)).abs() <= P_CONFUSION;
    if equal_span {
        // t_src = t_dst + c (or c - t_dst when reversed).
        let c = if reverse { s1 + d0 } else { s0 - d0 };
        let (sin_c, cos_c) = (
            ocad_math::deterministic::sin(c),
            ocad_math::deterministic::cos(c),
        );
        match curve {
            Curve2::Line(line) => {
                let origin = line.point(c);
                let dir = line.derivative();
                let dir = if reverse { -dir } else { dir };
                return ocad_geom::Line2::try_new(origin, dir)
                    .ok()
                    .map(Curve2::Line);
            }
            Curve2::Circle(circle) => {
                let x = circle.x_dir();
                let y = circle.y_dir();
                let nx = cos_c * x + sin_c * y;
                let ny = if reverse {
                    sin_c * x - cos_c * y
                } else {
                    -sin_c * x + cos_c * y
                };
                return ocad_geom::Circle2::try_new(circle.center(), nx, Some(ny), circle.radius())
                    .ok()
                    .map(Curve2::Circle);
            }
            Curve2::Ellipse(ellipse) => {
                let x = ellipse.x_dir();
                let y = ellipse.y_dir();
                let nx = cos_c * x + sin_c * y;
                let ny = if reverse {
                    sin_c * x - cos_c * y
                } else {
                    -sin_c * x + cos_c * y
                };
                return ocad_geom::Ellipse2::try_new(
                    ellipse.center(),
                    nx,
                    Some(ny),
                    ellipse.major_radius(),
                    ellipse.minor_radius(),
                )
                .ok()
                .map(Curve2::Ellipse);
            }
            _ => {}
        }
    }
    let map = |t: f64| -> f64 {
        let frac = (t - d0) / (d1 - d0);
        if reverse {
            s1 - frac * (s1 - s0)
        } else {
            s0 + frac * (s1 - s0)
        }
    };
    const SAMPLES: usize = 33;
    let mut points = Vec::with_capacity(SAMPLES);
    for i in 0..SAMPLES {
        let t = d0 + (d1 - d0) * i as f64 / (SAMPLES - 1) as f64;
        let p = curve.value(map(t)).ok()?;
        points.push(Vector4::new(p.x, p.y, 0.0, 1.0));
    }
    ocad_geom::interpolate::interpolate_curve(&points, (d0, d1))
        .ok()
        .map(Curve2::Spline)
}

/// The reference copy guard: a copied image whose lifted deviation
/// exceeds ten edge tolerances and a tenth of a unit is rejected in
/// favour of a fresh projection.
fn copy_deviation_ok(deviation: f64, edge_tolerance: f64) -> bool {
    !(deviation > 10.0 * edge_tolerance && deviation > 0.1)
}

/// The reference's periodic parameter adjustment: shift `par` by whole
/// periods so it lands inside `[par_min, par_max]`; answers the new
/// parameter and the applied offset. Truncation toward zero matches the
/// reference's integer-part conversion.
fn adjust_periodic(par: f64, par_min: f64, par_max: f64, period: f64, eps: f64) -> (f64, f64) {
    let b_min = par_min - par > eps;
    let b_max = par - par_max > eps;
    if b_min || b_max {
        let dp = if b_min { par_max - par } else { par_min - par };
        let count = (dp / period).trunc();
        let offset = count * period;
        return (par + offset, offset);
    }
    (par, 0.0)
}

/// The largest tolerance among the face's boundary edge rows.
fn max_tolerance_edge(engine: &SplitEngine, face: RowId) -> f64 {
    let mut tol = 0.0f64;
    for &r in &engine.table.row(face).sub_rows {
        if engine.table.row(r).kind == RowKind::Edge {
            tol = tol.max(engine.table.tolerance_of(r));
        }
    }
    tol
}

/// Whether the face's own domain classifies the parameter point as
/// outside (the reference's face-classifier check).
fn face_side_outside(engine: &SplitEngine, face: RowId, u: f64, v: f64) -> bool {
    let row = engine.table.row(face);
    let Some(body) = engine.bodies.get(row.operand as usize) else {
        return false;
    };
    matches!(
        point_in_domain(
            body,
            ocad_topo::FaceId(row.source),
            u,
            v,
            &ocad_math::Tolerances::spike(),
        ),
        Ok(DomainSide::Outside)
    )
}

/// Places a 2D image on the face's periodic frame (the reference's
/// `AdjustPCurveOnSurf`): the image midpoint is shifted by whole periods
/// into the face window (explicit window or the carrier's natural
/// window); a cylinder midpoint just outside the window beyond a
/// tolerance-derived angular step moves one period; on a narrower
/// periodic axis the nearer window side wins; and when the window spans
/// more than a period, the face classifier decides a further period move
/// when the adjusted point falls outside the face's domain.
fn adjust_pcurve_on_face(
    engine: &SplitEngine,
    face: RowId,
    image: &Curve2,
    range: (f64, f64),
) -> Curve2 {
    let Some(surface) = face_carrier(engine, face) else {
        return image.clone();
    };
    let (period_u, period_v) = surface_periods(&surface);
    if period_u <= 0.0 && period_v <= 0.0 {
        return image.clone();
    }
    let (u_min, u_max, v_min, v_max) =
        face_window(engine, face).unwrap_or_else(|| surface.uv_bounds());
    let mid = 0.5 * (range.0 + range.1);
    let Ok(point) = image.value(mid) else {
        return image.clone();
    };
    let delta = P_CONFUSION;
    let (mut u2, v2) = (point.x, point.y);
    let mut du = 0.0f64;
    if period_u > 0.0 && u_min.is_finite() && u_max.is_finite() {
        if (u2 - u_min).abs() < delta {
            u2 = u_min;
        } else if (u2 - u_min - period_u).abs() < delta {
            u2 = u_min + period_u;
        }
        let (new_u2, offset) = adjust_periodic(u2, u_min, u_max, period_u, 0.0);
        u2 = new_u2;
        du = offset;
        if du == 0.0
            && let Surface::Cylinder(cylinder) = &surface
        {
            let radius = cylinder.radius();
            let mut d_fi = max_tolerance_edge(engine, face) / radius;
            if d_fi < delta {
                d_fi = delta;
            }
            let mincond = u_min - u2 > d_fi;
            let maxcond = u2 - u_max > d_fi;
            if mincond || maxcond {
                du = if mincond { period_u } else { -period_u };
            }
        }
    }
    let mut dv = 0.0f64;
    if period_v > 0.0 && v_min.is_finite() && v_max.is_finite() {
        let mincond = v_min - v2 > delta;
        let maxcond = v2 - v_max > delta;
        if mincond || maxcond {
            dv = if mincond { period_v } else { -period_v };
        }
        if (v_max - v_min < period_v) && dv != 0.0 {
            let vm = v2;
            let vr = v2 + dv;
            let vmid = 0.5 * (v_min + v_max);
            if (vm - vmid).abs() < (vr - vmid).abs() {
                dv = 0.0;
            }
        }
    }
    {
        let u = u2 + du;
        let v = v2 + dv;
        if period_u > 0.0
            && u_min.is_finite()
            && u_max.is_finite()
            && (u_max - u_min - 2.0 * delta) > period_u
            && (u > u_min + delta + period_u || u < u_max - delta - period_u)
            && face_side_outside(engine, face, u, v)
        {
            du += if u > u_min + delta + period_u {
                -period_u
            } else {
                period_u
            };
        }
        let u = u2 + du;
        if period_v > 0.0
            && v_min.is_finite()
            && v_max.is_finite()
            && (v_max - v_min - 2.0 * delta) > period_v
            && (v > v_min + delta + period_v || v < v_max - delta - period_v)
            && face_side_outside(engine, face, u, v)
        {
            dv += if v > v_min + delta + period_v {
                -period_v
            } else {
                period_v
            };
        }
    }
    if du == 0.0 && dv == 0.0 {
        return image.clone();
    }
    translate_curve2(image, du, dv).unwrap_or_else(|| image.clone())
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

/// Attaches one pcurve. An attached image is re-placed on a periodic
/// face; an input-stored image is inherited; a common-group member's
/// image is copied onto a boundary block when it fits the edge; everything
/// else is projected onto the carrier and placed in the face's parameter
/// window. A seam edge on a periodic face also gets its twin placement.
/// The edge tolerance never drops below the image deviation, and a
/// section edge's end vertices grow to the lifted endpoint gaps.
fn attach(engine: &mut SplitEngine, request: &PcurveRequest) {
    let PcurveRequest {
        edge,
        face,
        segment,
        boundary,
        section,
    } = *request;
    // Degenerate pole edges carry their own horizontal pole image built
    // by the degenerate-edge phase; projecting the collapsed placeholder
    // curve would attach a spurious image first.
    if engine.table.row(edge).flag.is_some() {
        return;
    }
    if engine.table.pcurve_of(edge, face).is_some() {
        adjust_existing_pcurve(engine, edge, face);
        ensure_seam_twin(engine, edge, face);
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
        ensure_seam_twin(engine, edge, face);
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
        && boundary
        && let Some(src) = copy_source(engine, segment, face)
        && let Some(src_curve) = engine.table.edge_curve(src.edge).cloned()
        && let Some(src_edge_range) = engine.table.row(src.edge).edge_range
        && let reverse = edges_reverse(&curve, range, &src_curve, src_edge_range)
        && let Some(image) = rebase_oriented(&src.curve, src.range, range, reverse)
        && let Some(deviation) =
            image_deviation(&surface, &curve, range, &image, COPY_CHECK_SAMPLES)
        && copy_deviation_ok(deviation * DEVIATION_MARGIN, edge_tolerance)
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
        ensure_seam_twin(engine, edge, face);
        return;
    }
    let Some(image) = project_curve(&surface, &curve, range, fit_target(edge_tolerance)) else {
        return;
    };
    let placed = adjust_pcurve_on_face(engine, face, &image.curve, range);
    engine.table.grow_edge_tolerance(edge, image.tolerance);
    engine
        .table
        .attach_pcurve(edge, face, placed, image.tolerance, range);
    ensure_seam_twin(engine, edge, face);
    if section {
        update_vertices(engine, edge, face);
    }
}

/// Re-places an already attached image on a periodic face: the same
/// placement rule the projection path uses, applied to stored or earlier
/// images; a changed curve replaces the entry with the edge's tolerance.
fn adjust_existing_pcurve(engine: &mut SplitEngine, edge: RowId, face: RowId) {
    let Some(existing) = engine.table.pcurve_of(edge, face).cloned() else {
        return;
    };
    let Some(surface) = face_carrier(engine, face) else {
        return;
    };
    let (period_u, period_v) = surface_periods(&surface);
    if period_u <= 0.0 && period_v <= 0.0 {
        return;
    }
    let placed = adjust_pcurve_on_face(engine, face, &existing.curve, existing.range);
    if placed != existing.curve {
        let tolerance = engine.table.tolerance_of(edge);
        engine
            .table
            .attach_pcurve(edge, face, placed, tolerance, existing.range);
    }
}

/// Whether the edge row is a closed seam of the face: its boundary
/// traversal visits the source edge twice.
fn is_seam_edge(engine: &SplitEngine, edge: RowId, face: RowId) -> bool {
    let table = &engine.table;
    let source = table.original_edge_of(edge);
    let frow = table.row(face);
    let erow = table.row(source);
    if frow.operand != erow.operand || erow.operand >= 2 {
        return false;
    }
    let Some(body) = engine.bodies.get(erow.operand as usize) else {
        return false;
    };
    let Some(loops) = body.topo().face_loops(ocad_topo::FaceId(frow.source)) else {
        return false;
    };
    let edge_id = ocad_topo::EdgeId(erow.source);
    let mut count = 0usize;
    for lp in loops {
        for use_ in &lp.uses {
            if use_.edge == edge_id {
                count += 1;
            }
        }
    }
    count >= 2
}

/// Adds the twin placement of a closed edge on a periodic face: the
/// primary image shifted by one period toward the opposite side of the
/// face's frame. The shift axis is the one the seam does not run along
/// (the image tangent's smaller component selects the periodic axis).
fn ensure_seam_twin(engine: &mut SplitEngine, edge: RowId, face: RowId) {
    let Some(entry) = engine.table.pcurve_of(edge, face).cloned() else {
        return;
    };
    if entry.twin.is_some() || !is_seam_edge(engine, edge, face) {
        return;
    }
    let Some(surface) = face_carrier(engine, face) else {
        return;
    };
    let (period_u, period_v) = crate::projection::surface_periods(&surface);
    if period_u <= 0.0 && period_v <= 0.0 {
        return;
    }
    let (lo, hi) = (
        entry.range.0.min(entry.range.1),
        entry.range.0.max(entry.range.1),
    );
    let mid = 0.5 * (lo + hi);
    let (Ok(m), Ok(d)) = (entry.curve.value(mid), entry.curve.d1(mid)) else {
        return;
    };
    let shift_u = period_u > 0.0 && (period_v <= 0.0 || d.x.abs() <= d.y.abs());
    let (u0, u1, v0, v1) = face_window(engine, face).unwrap_or_else(|| surface.uv_bounds());
    let (period, value, bounds) = if shift_u {
        (period_u, m.x, (u0, u1))
    } else {
        (period_v, m.y, (v0, v1))
    };
    if period <= 0.0 {
        return;
    }
    let delta = if bounds.0.is_finite() && bounds.1.is_finite() {
        let center = 0.5 * (bounds.0 + bounds.1);
        if value <= center { period } else { -period }
    } else if value < 0.0 {
        period
    } else {
        -period
    };
    let (du, dv) = if shift_u { (delta, 0.0) } else { (0.0, delta) };
    if let Some(twin) = crate::projection::translate_curve2(&entry.curve, du, dv) {
        engine.table.set_pcurve_twin(edge, face, twin);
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

    /// The cylinder wall's seam edge and a non-seam boundary edge of it.
    fn cylinder_wall_seams() -> (Body, FaceId, EdgeId, EdgeId) {
        let cyl = prim::cylinder_solid(1.0, 2.0).unwrap();
        let face_id = (0..cyl.topo().len_faces())
            .map(|i| FaceId(i as u32))
            .find(|f| matches!(cyl.face(*f).unwrap().surface, Surface::Cylinder(_)))
            .unwrap();
        let loops = cyl.topo().face_loops(face_id).unwrap();
        let uses: Vec<EdgeId> = loops
            .iter()
            .flat_map(|l| l.uses.iter())
            .map(|u| u.edge)
            .collect();
        let seam = uses
            .iter()
            .copied()
            .find(|e| uses.iter().filter(|x| *x == e).count() >= 2)
            .unwrap();
        let other = uses.iter().copied().find(|e| *e != seam).unwrap();
        (cyl, face_id, seam, other)
    }

    #[test]
    fn seam_twin_is_the_opposite_branch_of_the_periodic_frame() {
        let (cyl, face_id, seam_id, other_id) = cylinder_wall_seams();
        let far = prim::box_solid([5.0, 0.0, 0.0], 0.2, 0.2, 0.2).unwrap();
        let mut engine = SplitEngine::load(
            &cyl,
            &far,
            SplitTolerance {
                vertex: VERTEX_TOL,
                fuzzy: 0.0,
            },
        )
        .unwrap();
        let face = engine.table.face_row(0, face_id);
        let seam = engine.table.edge_row(0, seam_id);
        let other = engine.table.edge_row(0, other_id);
        let line = Curve2::Line(
            ocad_geom::Line2::try_new(
                nalgebra::Point2::new(0.0, 0.0),
                nalgebra::Vector2::new(0.0, 1.0),
            )
            .unwrap(),
        );
        engine
            .table
            .attach_pcurve(seam, face, line.clone(), VERTEX_TOL, (0.0, 2.0));
        assert!(is_seam_edge(&engine, seam, face));
        assert!(!is_seam_edge(&engine, other, face));
        ensure_seam_twin(&mut engine, seam, face);
        let entry = engine.table.pcurve_of(seam, face).unwrap();
        let twin = entry.twin.clone().expect("seam twin");
        let m0 = entry.curve.value(1.0).unwrap();
        let m1 = twin.value(1.0).unwrap();
        assert!(
            (m1.x - m0.x - std::f64::consts::TAU).abs() < 1.0e-9,
            "{m0:?} {m1:?}"
        );
        assert!((m1.y - m0.y).abs() < 1.0e-12);
        let forward = engine
            .table
            .pcurve_branch(seam, face, ocad_topo::Sense::Forward)
            .unwrap();
        let reversed = engine
            .table
            .pcurve_branch(seam, face, ocad_topo::Sense::Reversed)
            .unwrap();
        assert_eq!(forward, &twin);
        assert_eq!(reversed, &entry.curve);
        let surface = face_carrier(&engine, face).unwrap();
        for t in [0.2, 1.0, 1.8] {
            let a = surface.point(m0.x, t).unwrap();
            let b = surface.point(m1.x, t).unwrap();
            assert!((a - b).norm() < 1.0e-12, "branch lift at t={t}");
        }
    }

    #[test]
    fn existing_periodic_image_moves_into_the_face_window() {
        let (cyl, face_id, seam_id, _) = cylinder_wall_seams();
        let far = prim::box_solid([5.0, 0.0, 0.0], 0.2, 0.2, 0.2).unwrap();
        let mut engine = SplitEngine::load(
            &cyl,
            &far,
            SplitTolerance {
                vertex: VERTEX_TOL,
                fuzzy: 0.0,
            },
        )
        .unwrap();
        let face = engine.table.face_row(0, face_id);
        let seam = engine.table.edge_row(0, seam_id);
        let line = Curve2::Line(
            ocad_geom::Line2::try_new(
                nalgebra::Point2::new(3.0 * std::f64::consts::PI, 0.0),
                nalgebra::Vector2::new(0.0, 1.0),
            )
            .unwrap(),
        );
        engine
            .table
            .attach_pcurve(seam, face, line, VERTEX_TOL, (0.0, 2.0));
        adjust_existing_pcurve(&mut engine, seam, face);
        let entry = engine.table.pcurve_of(seam, face).unwrap();
        let mid = entry.curve.value(1.0).unwrap();
        assert!((mid.x - std::f64::consts::PI).abs() < 1.0e-9, "{mid:?}");
    }

    #[test]
    fn rebase_oriented_keeps_endpoints_and_handles_reversal() {
        let line = Curve2::Line(
            ocad_geom::Line2::try_new(
                nalgebra::Point2::new(1.0, 2.0),
                nalgebra::Vector2::new(1.0, 1.0),
            )
            .unwrap(),
        );
        let moved = rebase_oriented(&line, (0.0, 2.0), (5.0, 7.0), false).unwrap();
        assert!((moved.value(5.0).unwrap() - line.value(0.0).unwrap()).norm() < 1.0e-12);
        assert!((moved.value(7.0).unwrap() - line.value(2.0).unwrap()).norm() < 1.0e-12);
        let flipped = rebase_oriented(&line, (0.0, 2.0), (5.0, 7.0), true).unwrap();
        assert!((flipped.value(5.0).unwrap() - line.value(2.0).unwrap()).norm() < 1.0e-12);
        assert!((flipped.value(7.0).unwrap() - line.value(0.0).unwrap()).norm() < 1.0e-12);

        let circle = Curve2::Circle(
            ocad_geom::Circle2::try_new(
                nalgebra::Point2::new(0.0, 0.0),
                nalgebra::Vector2::new(1.0, 0.0),
                None,
                2.0,
            )
            .unwrap(),
        );
        let reversed = rebase_oriented(
            &circle,
            (0.0, std::f64::consts::TAU),
            (0.0, std::f64::consts::TAU),
            true,
        )
        .unwrap();
        for t in [0.3, 1.7, 4.2] {
            let got = reversed.value(t).unwrap();
            let want = circle.value(std::f64::consts::TAU - t).unwrap();
            assert!((got - want).norm() < 1.0e-9, "t={t}: {got:?} vs {want:?}");
        }
        let stretched = rebase_oriented(&line, (0.0, 2.0), (0.0, 1.0), false).unwrap();
        assert!((stretched.value(0.0).unwrap() - line.value(0.0).unwrap()).norm() < 1.0e-9);
        assert!((stretched.value(1.0).unwrap() - line.value(2.0).unwrap()).norm() < 1.0e-9);
        assert!((stretched.value(0.5).unwrap() - line.value(1.0).unwrap()).norm() < 1.0e-9);
    }

    #[test]
    fn copy_deviation_guard_follows_the_reference_thresholds() {
        assert!(!copy_deviation_ok(1.0, VERTEX_TOL));
        assert!(copy_deviation_ok(0.05, VERTEX_TOL));
        assert!(copy_deviation_ok(5.0e-7, VERTEX_TOL));
        assert!(copy_deviation_ok(2.0e-6, VERTEX_TOL));
        assert!(!copy_deviation_ok(0.2, 1.0e-3));
    }

    #[test]
    fn make_pcurves_places_the_seam_twin_on_an_intersected_cylinder() {
        let (cyl, face_id, seam_id, _) = cylinder_wall_seams();
        let bx = prim::box_solid([0.5, -0.5, 0.5], 0.5, 1.0, 0.5).unwrap();
        let engine = run_to(&cyl, &bx, Phase::MakePcurves);
        let table = &engine.table;
        let face = table.face_row(0, face_id);
        let seam = table.edge_row(0, seam_id);
        let original = table.original_edge_of(seam);
        let entry = table
            .pcurve_of(seam, face)
            .or_else(|| {
                table
                    .pcurves()
                    .iter()
                    .find(|p| p.face == face && table.original_edge_of(p.edge) == original)
            })
            .expect("the seam edge is booked on its wall face");
        assert!(entry.twin.is_some(), "seam image carries its twin");
        let curve = table.edge_curve(entry.edge).unwrap();
        let range = table.row(entry.edge).edge_range.unwrap();
        let surface = face_carrier(&engine, face).unwrap();
        let dev = image_deviation(&surface, curve, range, &entry.curve, 32).unwrap();
        let twin = entry.twin.as_ref().unwrap();
        let dev_twin = image_deviation(&surface, curve, range, twin, 32).unwrap();
        assert!(dev < 1.0e-9 && dev_twin < 1.0e-9, "{dev:e} {dev_twin:e}");
    }

    #[test]
    fn adjust_periodic_follows_the_truncation_rule() {
        let tau = std::f64::consts::TAU;
        let (u, off) = adjust_periodic(-0.1, 0.0, tau, tau, 0.0);
        assert!((off - tau).abs() < 1.0e-12 && (u - (tau - 0.1)).abs() < 1.0e-12);
        let (u, off) = adjust_periodic(3.0 * std::f64::consts::PI, 0.0, tau, tau, 0.0);
        assert!((off + tau).abs() < 1.0e-12 && (u - std::f64::consts::PI).abs() < 1.0e-12);
        let (u, off) = adjust_periodic(1.0, 0.0, tau, tau, 0.0);
        assert_eq!((u, off), (1.0, 0.0));
    }

    #[test]
    fn operand_with_pcurves_writes_plane_images_onto_the_body() {
        let (a, b) = rotated_boxes();
        let engine = run_to(&a, &b, Phase::MakePcurves);
        let body = engine.operand_with_pcurves(0).unwrap();
        let table = &engine.table;
        let mut checked = 0usize;
        for entry in table.pcurves() {
            let frow = table.row(entry.face);
            let erow = table.row(entry.edge);
            if frow.operand != 0 || erow.operand != 0 || entry.twin.is_some() {
                continue;
            }
            let fid = FaceId(frow.source);
            let eid = EdgeId(erow.source);
            let got = body.face_pcurve(fid, eid).expect("exported row");
            assert_eq!(got.range, entry.range);
            assert_eq!(got.sense, None);
            let surface = engine.bodies[0].face(fid).unwrap().surface.clone();
            for t in [
                entry.range.0,
                0.5 * (entry.range.0 + entry.range.1),
                entry.range.1,
            ] {
                let a = entry.curve.value(t).unwrap();
                let b = got.curve.value(t).unwrap();
                assert!((a - b).norm() < 1.0e-12, "{a:?} vs {b:?}");
                let pa = surface.point(a.x, a.y).unwrap();
                let pb = surface.point(b.x, b.y).unwrap();
                assert!((pa - pb).norm() < 1.0e-12);
            }
            checked += 1;
        }
        assert!(checked > 0, "plane images exported");
    }

    #[test]
    fn operand_with_pcurves_writes_seam_branches_with_sense() {
        let (cyl, face_id, seam_id, _) = cylinder_wall_seams();
        let far = prim::box_solid([5.0, 0.0, 0.0], 0.2, 0.2, 0.2).unwrap();
        let mut engine = SplitEngine::load(
            &cyl,
            &far,
            SplitTolerance {
                vertex: VERTEX_TOL,
                fuzzy: 0.0,
            },
        )
        .unwrap();
        let face = engine.table.face_row(0, face_id);
        let seam = engine.table.edge_row(0, seam_id);
        let line = Curve2::Line(
            ocad_geom::Line2::try_new(
                nalgebra::Point2::new(0.0, 0.0),
                nalgebra::Vector2::new(0.0, 1.0),
            )
            .unwrap(),
        );
        engine
            .table
            .attach_pcurve(seam, face, line, VERTEX_TOL, (0.0, 2.0));
        ensure_seam_twin(&mut engine, seam, face);
        let entry = engine.table.pcurve_of(seam, face).unwrap().clone();
        let body = engine.operand_with_pcurves(0).unwrap();
        let rows: Vec<Pcurve> = body.face_pcurves(face_id, seam_id).cloned().collect();
        assert_eq!(rows.len(), 2, "two oriented seam rows");
        let forward = body
            .face_pcurve_for_use(face_id, seam_id, ocad_topo::Sense::Forward)
            .expect("forward branch");
        let reversed = body
            .face_pcurve_for_use(face_id, seam_id, ocad_topo::Sense::Reversed)
            .expect("reversed branch");
        assert_eq!(forward.sense, Some(ocad_topo::Sense::Forward));
        assert_eq!(reversed.sense, Some(ocad_topo::Sense::Reversed));
        let mid = 0.5 * (entry.range.0 + entry.range.1);
        let high = engine
            .table
            .pcurve_branch(seam, face, ocad_topo::Sense::Forward)
            .unwrap()
            .value(mid)
            .unwrap();
        let low = engine
            .table
            .pcurve_branch(seam, face, ocad_topo::Sense::Reversed)
            .unwrap()
            .value(mid)
            .unwrap();
        assert!((forward.curve.value(mid).unwrap() - high).norm() < 1.0e-12);
        assert!((reversed.curve.value(mid).unwrap() - low).norm() < 1.0e-12);
        let uv_f = body
            .edge_parameter_to_uv_for_use(face_id, seam_id, ocad_topo::Sense::Forward, mid)
            .unwrap();
        let uv_r = body
            .edge_parameter_to_uv_for_use(face_id, seam_id, ocad_topo::Sense::Reversed, mid)
            .unwrap();
        assert!((uv_f - high).norm() < 1.0e-12 && (uv_r - low).norm() < 1.0e-12);
        let surface = face_carrier(&engine, face).unwrap();
        let pf = surface.point(uv_f.x, uv_f.y).unwrap();
        let pr = surface.point(uv_r.x, uv_r.y).unwrap();
        assert!((pf - pr).norm() < 1.0e-9);
    }

    #[test]
    fn operand_with_pcurves_keeps_unbooked_stored_rows() {
        let stored = box_with_pcurves();
        let far = prim::box_solid([5.0, 0.0, 0.0], 0.2, 0.2, 0.2).unwrap();
        let engine = run_to(&stored, &far, Phase::ProcessDe);
        let body = engine.operand_with_pcurves(0).unwrap();
        for f in 0..stored.topo().len_faces() {
            let fid = FaceId(f as u32);
            let before: Vec<Pcurve> = stored.face(fid).unwrap().pcurves.clone();
            let after: Vec<Pcurve> = body.face(fid).unwrap().pcurves.clone();
            assert_eq!(before.len(), after.len());
            assert!(after.iter().all(|p| matches!(p.curve, Curve2::Spline(_))));
        }
    }
}
