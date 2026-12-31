//! The face-zone (MakeBlocks) phase: section edge construction from the
//! face/face intersection curves (tech-selection §27.3, slice 4).
//!
//! The phase walks every face/face contact: promotes touch points to
//! vertices, paves the section curves with the face-book vertices, sticking
//! and edge/face vertices, closes bounded curves, filters near-duplicate
//! paves, splits each curve into valid blocks, reuses existing edges where
//! the blocks coincide, and emits the remaining blocks as section edges.
//! Post-treatment merges the coincident vertices placed on the curves,
//! updates the face books with the section segments, reduces the section
//! tolerances, and distributes the section edges to the other faces.

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use nalgebra::{Point3, Vector3};
use ocad_brep::{Curve3, Surface};
use ocad_geom::AnalyticSurface;
use ocad_kernel::fast_path::{self, PathId};
use ocad_math::Tolerances;

use crate::domain::{DomainSide, FaceDomainCache, surface_to_uv, uv_to_surface_point};
use crate::engine::SplitEngine;
use crate::ledger::{Bounds, EdgeCut, NO_EDGE, RowId, RowKind, SegmentId};
use crate::shrink::{self, CONFUSION, End, P_CONFUSION};

/// The precision offset added to raised tolerances.
const D_TOLERANCE: f64 = 1.0e-12;
/// The parameter blend of the intermediate curve point.
const PAR_T: f64 = 0.43213918;
/// The coincidence resolution used by the pave filter.
const GP_RESOLUTION: f64 = f64::MIN_POSITIVE;

/// A vertex placed on a section curve at parameter `t`.
#[derive(Debug, Clone, Copy)]
struct CurvePave {
    t: f64,
    vertex: RowId,
}

/// The pave state of one section curve during the contact processing.
#[derive(Debug, Clone)]
struct CurvePaves {
    cid: usize,
    curve: Curve3,
    t_range: (f64, f64),
    tol_c: f64,
    tang: f64,
    paves: Vec<CurvePave>,
    fence: BTreeSet<RowId>,
    bound_vertices: Vec<RowId>,
}

impl CurvePaves {
    fn tol_r3d(&self) -> f64 {
        self.tol_c.max(self.tang)
    }

    /// Appends an extreme pave unless the vertex is already fenced.
    fn append_fenced(&mut self, t: f64, vertex: RowId) -> bool {
        if self.fence.insert(vertex) {
            self.paves.push(CurvePave { t, vertex });
            true
        } else {
            false
        }
    }

    /// Appends a closing pave without consulting the vertex fence.
    fn append_closing(&mut self, t: f64, vertex: RowId) {
        self.paves.push(CurvePave { t, vertex });
    }

    /// Removes the paves of one vertex, releasing its fence.
    fn remove_vertex(&mut self, vertex: RowId) {
        self.paves.retain(|p| p.vertex != vertex);
        self.fence.remove(&vertex);
    }

    /// The vertex of the first pave within the parametric confusion of `t`.
    fn contains_parameter(&self, t: f64, tol: f64) -> Option<RowId> {
        self.paves
            .iter()
            .find(|p| (p.t - t).abs() < tol)
            .map(|p| p.vertex)
    }
}

/// A pending section edge emitted after post-treatment.
#[derive(Debug, Clone)]
struct PendingSection {
    contact: usize,
    cid: usize,
    f1: RowId,
    f2: RowId,
    curve: Curve3,
    range: (f64, f64),
    v1: RowId,
    v2: RowId,
    tol_r3d: f64,
    is_micro: bool,
}

/// Cross-contact state of the phase.
#[derive(Debug, Default)]
struct BuildState {
    /// Vertex slots grouped while paving curves.
    dm_vlv: BTreeMap<RowId, Vec<RowId>>,
    /// Vertex -> unified target of the post-treatment merge.
    dm_new_sd: BTreeMap<RowId, RowId>,
    /// Pending section blocks.
    sections: Vec<PendingSection>,
    /// Existing PBs already handed to post-treatment.
    existing_done: BTreeSet<SegmentId>,
    /// Existing PB -> faces missing from its book (the faces map).
    pb_faces_map: BTreeMap<SegmentId, Vec<RowId>>,
    /// Existing edge rows whose tolerance was raised by a reuse.
    touched_edges: BTreeSet<RowId>,
    /// Vertices involved in section edge creation (the reference MVI).
    section_vertices: BTreeSet<RowId>,
    /// Bound vertices landing on existing pave blocks (segment, vertex,
    /// parameter) for the post-treatment split.
    bound_splits: Vec<(SegmentId, RowId, f64)>,
    /// Section edge endpoints with their contact faces, checked against
    /// existing face-boundary blocks at post treatment.
    section_endpoints: Vec<(RowId, RowId, RowId)>,
}

/// The intermediate point of a parameter interval.
fn intermediate_point(t1: f64, t2: f64) -> f64 {
    (1.0 - PAR_T) * t1 + PAR_T * t2
}

/// Whether two boxes overlap when their gaps are applied.
fn boxes_overlap(a: &Bounds, b: &Bounds) -> bool {
    if a.is_void() || b.is_void() {
        return false;
    }
    let ag = a.gap;
    let bg = b.gap;
    a.min.x - ag <= b.max.x + bg
        && a.max.x + ag >= b.min.x - bg
        && a.min.y - ag <= b.max.y + bg
        && a.max.y + ag >= b.min.y - bg
        && a.min.z - ag <= b.max.z + bg
        && a.max.z + ag >= b.min.z - bg
}

/// The curve's parameter resolution for a linear tolerance (the
/// reference's adaptor resolution).
fn curve_resolution(curve: &Curve3, tol: f64) -> f64 {
    match curve {
        Curve3::Line(_) => tol,
        Curve3::Circle(c) => {
            let r = c.radius();
            if r > tol * 0.5 {
                2.0 * (tol / (2.0 * r)).asin()
            } else {
                std::f64::consts::TAU
            }
        }
        Curve3::Ellipse(e) => tol / e.major_radius(),
        _ => shrink::curve_resolution(curve, tol),
    }
}

/// Whether the curve is a spline/bezier carrier.
fn is_spline_curve(curve: &Curve3) -> bool {
    match curve {
        Curve3::Spline(_) => true,
        Curve3::Trimmed(t) => matches!(t.basis, Curve3::Spline(_)),
        _ => false,
    }
}

/// Whether `p` lies on `face` within `tol` (its surface projection is
/// within the tolerance band and its parameter is inside the trimmed
/// domain, boundary included).
fn point_on_face(
    engine: &SplitEngine,
    domains: &mut [FaceDomainCache],
    face: RowId,
    p: Point3<f64>,
    tol: f64,
) -> bool {
    let row = engine.table.row(face);
    let Some(body) = engine.row_body(face) else {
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
    let side = match domains.get_mut(row.operand as usize) {
        Some(cache) => cache.point_in_domain(body, ocad_topo::FaceId(row.source), u, v, &t),
        None => crate::domain::point_in_domain(body, ocad_topo::FaceId(row.source), u, v, &t),
    };
    matches!(side, Ok(side) if side != DomainSide::Outside)
}

/// The surface normal at the projection of `p`.
fn surface_normal_at(surface: &Surface, p: Point3<f64>) -> Option<Vector3<f64>> {
    let (u, v) = surface_to_uv(surface, p).ok()?;
    if let Some(normal) = fast_path::attempt(PathId::SurfaceNormal, || {
        let analytic: AnalyticSurface = surface.analytic_primitive()?;
        Some(analytic.evaluate(u, v).normal)
    }) {
        return Some(normal);
    }
    let (du, dv) = surface.derivatives(u, v).ok()?;
    let n = du.cross(&dv);
    let len = n.norm();
    (len > 1.0e-300).then(|| n / len)
}

/// Bounded closest-point projection on a curve window.
fn project_on_curve(curve: &Curve3, range: (f64, f64), p: Point3<f64>) -> Option<(f64, f64)> {
    ocad_geom::project::curve_closest_point(curve, range, p).ok()
}

/// The foot of `p` on the curve a hair from its place at `t`, on either side
/// of it: a section's ends are found less exactly than the vertices it runs
/// to. `t` itself where that is within `tolerance` already, being the truer of
/// the two then, or where the curve does not go on or comes no nearer.
fn foot_near(curve: &Curve3, t: f64, p: Point3<f64>, tolerance: f64) -> f64 {
    const STEPS: usize = 4;
    let (lo, hi) = match curve {
        Curve3::Spline(spline) => spline.domain(),
        _ => (f64::NEG_INFINITY, f64::INFINITY),
    };
    let off = |t: f64| curve.point(t).map_or(f64::INFINITY, |q| (q - p).norm());
    let mut best = (off(t), t);
    if best.0 <= tolerance {
        return t;
    }
    let mut at = t;
    for _ in 0..STEPS {
        let (Ok(q), Ok(d)) = (curve.point(at), curve.derivative(at)) else {
            break;
        };
        let speed = d.norm_squared();
        if speed <= f64::MIN_POSITIVE {
            break;
        }
        at = (at + (p - q).dot(&d) / speed).clamp(lo, hi);
        let reached = off(at);
        if reached >= best.0 {
            break;
        }
        best = (reached, at);
    }
    best.1
}

/// The reference's vertex-on-curve test: endpoint proximity first, then
/// the bounded projection, both within the doubled tolerance sum with a
/// carrier-dependent floor.
fn is_vertex_on_curve(
    curve: &Curve3,
    range: (f64, f64),
    v_pt: Point3<f64>,
    tol_v: f64,
    tol_c: f64,
) -> Option<f64> {
    let floor = if is_spline_curve(curve) {
        1.0e-5
    } else {
        1.0e-6
    };
    let sum = (2.0 * (tol_v + tol_c)).max(floor);
    let p0 = curve.point(range.0).ok()?;
    let p1 = curve.point(range.1).ok()?;
    let d0 = (v_pt - p0).norm();
    let d1 = (v_pt - p1).norm();
    if d0 < sum || d1 < sum {
        let t = if d0 <= d1 { range.0 } else { range.1 };
        return Some(t);
    }
    let (t, dist) = project_on_curve(curve, range, v_pt)?;
    if dist < sum { Some(t) } else { None }
}

/// The reference's extended-tolerance search over the contact records.
fn extended_tolerance(
    engine: &SplitEngine,
    v: RowId,
    mi: &BTreeSet<RowId>,
    extra_tol: &mut f64,
    check_type: u8,
) -> bool {
    if !engine.table.is_new_row(v) {
        return false;
    }
    let v_pt = engine.table.vertex_point(v);
    if check_type == 1 {
        for ct in engine.table.contacts_ee() {
            if ct
                .new_vertex
                .map(|nv| engine.table.resolve_same_surface(nv))
                != Some(v)
            {
                continue;
            }
            if mi.contains(&ct.e1) && mi.contains(&ct.e2) {
                let d = (v_pt - ct.point).norm();
                if d > *extra_tol {
                    *extra_tol = d;
                }
                return true;
            }
        }
    } else if check_type == 2 {
        for ct in engine.table.contacts_ef() {
            if ct
                .new_vertex
                .map(|nv| engine.table.resolve_same_surface(nv))
                != Some(v)
            {
                continue;
            }
            if mi.contains(&ct.edge) && mi.contains(&ct.face) {
                let d = (v_pt - ct.point).norm();
                if d > *extra_tol {
                    *extra_tol = d;
                }
                return true;
            }
        }
    }
    false
}

/// Puts one vertex on a curve as a pave.
#[allow(clippy::too_many_arguments)]
fn put_pave_on_curve(
    engine: &mut SplitEngine,
    state: &mut CurvePaves,
    v: RowId,
    tol_r3d: f64,
    mi: &BTreeSet<RowId>,
    mv_tol: &mut BTreeMap<RowId, f64>,
    dm_vlv: &mut BTreeMap<RowId, Vec<RowId>>,
    check_extend: u8,
    fuzzy: f64,
) {
    let v_pt = engine.table.vertex_point(v);
    let mut tol_v = mv_tol
        .get(&v)
        .copied()
        .unwrap_or_else(|| engine.table.tolerance_of(v));
    let mut on_line = is_vertex_on_curve(&state.curve, state.t_range, v_pt, tol_v, tol_r3d + fuzzy);
    if on_line.is_none() && check_extend != 0 && !engine.table.avoids_extension(v) {
        let mut extra_tol = tol_v;
        if extended_tolerance(engine, v, mi, &mut extra_tol, check_extend) {
            on_line = is_vertex_on_curve(
                &state.curve,
                state.t_range,
                v_pt,
                extra_tol,
                tol_r3d + fuzzy,
            );
            if let Some(t) = on_line
                && let Ok(p) = state.curve.point(t)
            {
                tol_v = (p - v_pt).norm();
            }
        }
    }
    let Some(t) = on_line else { return };
    let ptol = curve_resolution(&state.curve, tol_r3d.max(tol_v));
    if let Some(used) = state.contains_parameter(t, ptol) {
        if let std::collections::btree_map::Entry::Vacant(e) = mv_tol.entry(used) {
            e.insert(engine.table.tolerance_of(used));
        }
        let list = dm_vlv.entry(used).or_insert_with(|| vec![used]);
        if !list.contains(&v) {
            list.push(v);
        }
        if let std::collections::btree_map::Entry::Vacant(e) = mv_tol.entry(v) {
            e.insert(engine.table.tolerance_of(v));
        }
    } else if state.append_fenced(t, v) {
        let Ok(p1) = state.curve.point(t) else { return };
        let tol_now = engine.table.tolerance_of(v);
        let dist = (p1 - v_pt).norm();
        if tol_now < dist + D_TOLERANCE {
            engine.table.grow_vertex_tolerance(v, dist + D_TOLERANCE);
            mv_tol.entry(v).or_insert(tol_now);
        }
    }
}

/// The reference's getBoundPaves: the extreme paves whose vertices still
/// cover the curve ends.
fn get_bound_paves(engine: &SplitEngine, state: &CurvePaves) -> [Option<RowId>; 2] {
    let mut out = [None, None];
    if state.paves.is_empty() {
        return out;
    }
    let mut t_min = f64::INFINITY;
    let mut t_max = f64::NEG_INFINITY;
    for p in &state.paves {
        if p.t < t_min {
            t_min = p.t;
            out[0] = Some(p.vertex);
        }
        if p.t > t_max {
            t_max = p.t;
            out[1] = Some(p.vertex);
        }
    }
    let tol_p = state.tol_r3d() + CONFUSION;
    let ends = [
        state.curve.point(state.t_range.0).ok(),
        state.curve.point(state.t_range.1).ok(),
    ];
    for j in 0..2 {
        let Some(v) = out[j] else { continue };
        let Some(p_end) = ends[j] else {
            out[j] = None;
            continue;
        };
        let v_pt = engine.table.vertex_point(v);
        let tol_v = engine.table.tolerance_of(v);
        let sum = tol_v + tol_p + CONFUSION;
        if (v_pt - p_end).norm() > sum {
            out[j] = None;
        }
    }
    out
}

/// Puts the stick paves of a curve: vertices of the face pair that sit on
/// a crease (both surface normals nearly equal at the curve end).
#[allow(clippy::too_many_arguments)]
fn put_stick_paves_on_curve(
    engine: &mut SplitEngine,
    state: &mut CurvePaves,
    f1: RowId,
    f2: RowId,
    used_vertices: &BTreeSet<RowId>,
    mv_stick: &BTreeSet<RowId>,
    mi: &BTreeSet<RowId>,
    mv_tol: &mut BTreeMap<RowId, f64>,
    dm_vlv: &mut BTreeMap<RowId, Vec<RowId>>,
    fuzzy: f64,
) {
    let bnd = get_bound_paves(engine, state);
    if bnd[0].is_some() && bnd[1].is_some() {
        return;
    }
    let mut mv = mv_stick.clone();
    for v in used_vertices {
        mv.remove(v);
    }
    if mv.is_empty() {
        return;
    }
    let (Some(sur1), Some(sur2)) = (engine.face_surface(f1), engine.face_surface(f2)) else {
        return;
    };
    let ends = [
        state.curve.point(state.t_range.0).ok(),
        state.curve.point(state.t_range.1).ok(),
    ];
    let dt2 = 2.0e-7;
    let dsc_pr = 5.0e-9;
    for v in mv {
        let v_pt = engine.table.vertex_point(v);
        for m in 0..2 {
            if bnd[m].is_some() {
                continue;
            }
            let Some(p_end) = ends[m] else { continue };
            let d2 = (p_end - v_pt).norm_squared();
            if d2 > dt2 {
                continue;
            }
            let (Some(n1), Some(n2)) = (
                surface_normal_at(&sur1, p_end),
                surface_normal_at(&sur2, p_end),
            ) else {
                continue;
            };
            let sc_pr = 1.0 - n1.dot(&n2).abs();
            if sc_pr > dsc_pr {
                continue;
            }
            put_pave_on_curve(engine, state, v, d2.sqrt(), mi, mv_tol, dm_vlv, 0, fuzzy);
        }
    }
}

/// Puts the edge/face intersection vertices on a spline curve.
#[allow(clippy::too_many_arguments)]
fn put_ef_paves_on_curve(
    engine: &mut SplitEngine,
    state: &mut CurvePaves,
    used_vertices: &BTreeSet<RowId>,
    mv_ef: &BTreeSet<RowId>,
    mi: &BTreeSet<RowId>,
    mv_tol: &mut BTreeMap<RowId, f64>,
    dm_vlv: &mut BTreeMap<RowId, Vec<RowId>>,
    fuzzy: f64,
) {
    if mv_ef.is_empty() || !is_spline_curve(&state.curve) {
        return;
    }
    let mut mv = mv_ef.clone();
    for v in used_vertices {
        mv.remove(v);
    }
    if mv.is_empty() {
        return;
    }
    for v in mv {
        let v_pt = engine.table.vertex_point(v);
        let Some((t, dist)) = project_on_curve(&state.curve, state.t_range, v_pt) else {
            continue;
        };
        // A vertex past the curve's end has no foot on it: it lies on the
        // next piece, however near.
        let (lo, hi) = state.t_range;
        let at_end = (t - lo).min(hi - t) <= P_CONFUSION * (hi - lo);
        if at_end && dist > 2.0 * (engine.table.tolerance_of(v) + state.tol_r3d()) {
            continue;
        }
        put_pave_on_curve(engine, state, v, dist, mi, mv_tol, dm_vlv, 0, fuzzy);
    }
}

/// Creates the bound vertices of a bounded curve when the curve ends are
/// not yet covered by a pave vertex.
#[allow(clippy::too_many_arguments)]
fn put_bound_pave_on_curve(
    engine: &mut SplitEngine,
    domains: &mut [FaceDomainCache],
    state: &mut CurvePaves,
    f1: RowId,
    f2: RowId,
    mv_bounds: &mut BTreeSet<RowId>,
    bound_lbv: &mut Vec<RowId>,
) {
    let t = [state.t_range.0, state.t_range.1];
    let (Ok(p0), Ok(p1)) = (state.curve.point(t[0]), state.curve.point(t[1])) else {
        return;
    };
    let p = [p0, p1];
    let fuzzy = engine.table.tolerance().fuzzy.max(CONFUSION);
    let classify_tol = (engine.table.tolerance_of(f1) + engine.table.tolerance_of(f2) + fuzzy)
        .max(state.tol_r3d());
    let tol_r3d = state.tol_r3d();
    let bnd = get_bound_paves(engine, state);
    let is_closed = (p[1] - p[0]).norm() <= CONFUSION;
    if is_closed && (bnd[0].is_some() || bnd[1].is_some()) {
        return;
    }
    for j in 0..2 {
        if bnd[j].is_some() {
            continue;
        }
        if j == 1 && is_closed {
            continue;
        }
        if !point_on_face(engine, domains, f1, p[j], classify_tol)
            || !point_on_face(engine, domains, f2, p[j], classify_tol)
        {
            continue;
        }
        let mut v = engine.table.push_vertex(p[j], tol_r3d);
        let tol_v = engine.table.tolerance_of(v);
        let dist_vc = (engine.table.vertex_point(v) - p[j]).norm();
        if dist_vc > tol_v {
            let target = engine.table.resolve_same_surface(v);
            engine
                .table
                .grow_vertex_tolerance(target, dist_vc + D_TOLERANCE);
            v = target;
        }
        state.append_fenced(t[j], v);
        mv_bounds.insert(v);
        bound_lbv.push(v);
    }
}

/// Adds the closing pave of a closed curve when one end already has a
/// pave covering the opposite end and the curve has a valid inner range.
fn put_closing_pave_on_curve(engine: &mut SplitEngine, state: &mut CurvePaves) {
    let t = [state.t_range.0, state.t_range.1];
    let (Ok(p0), Ok(p1)) = (state.curve.point(t[0]), state.curve.point(t[1])) else {
        return;
    };
    let p = [p0, p1];
    let mut found: Option<(RowId, f64, Point3<f64>)> = None;
    for pv in &state.paves {
        for j in 0..2 {
            if (pv.t - t[j]).abs() < P_CONFUSION {
                found = Some((
                    pv.vertex,
                    if j == 0 { t[1] } else { t[0] },
                    if j == 0 { p[1] } else { p[0] },
                ));
                break;
            }
        }
        if found.is_some() {
            break;
        }
    }
    let Some((mut v, t_op, p_op)) = found else {
        return;
    };
    let v_pt = engine.table.vertex_point(v);
    let mut tol_v = engine.table.tolerance_of(v);
    let tol_p = state.tol_r3d() + CONFUSION;
    let dist_vp = (v_pt - p_op).norm();
    if dist_vp > tol_v + tol_p {
        return;
    }
    let new_tol_v = tol_v.max(dist_vp + D_TOLERANCE);
    let first = End {
        parameter: t[0],
        point: p[0],
        tolerance: new_tol_v,
    };
    let last = End {
        parameter: t[1],
        point: p[1],
        tolerance: new_tol_v,
    };
    if shrink::find_valid_range(&state.curve, state.tol_c, &first, &last).is_none() {
        return;
    }
    if new_tol_v > tol_v {
        let target = engine.table.resolve_same_surface(v);
        engine.table.grow_vertex_tolerance(target, new_tol_v);
        if target != v {
            v = target;
            tol_v = engine.table.tolerance_of(v);
        }
    }
    let _ = tol_v;
    state.append_closing(t_op, v);
}

/// Filters near-duplicate paves on the contact's curves: for each vertex
/// the far-off paves with a shallow angle are removed and the maximum kept
/// distance restores the vertex tolerance.
fn filter_paves_on_curves(
    engine: &mut SplitEngine,
    states: &mut [CurvePaves],
    mv_tol: &BTreeMap<RowId, f64>,
) {
    struct Entry {
        curve: usize,
        square_dist: f64,
        sin_angle: f64,
        tolerance: f64,
    }
    let mut by_vertex: BTreeMap<RowId, Vec<Entry>> = BTreeMap::new();
    for (ci, st) in states.iter().enumerate() {
        let tol_r3d = st.tol_r3d();
        for pv in &st.paves {
            let Ok(p_on_c) = st.curve.point(pv.t) else {
                continue;
            };
            let Ok(d1) = st.curve.derivative(pv.t) else {
                continue;
            };
            let p_v = engine.table.vertex_point(pv.vertex);
            let proj = p_on_c - p_v;
            let sq_dist = proj.norm_squared();
            let sq_d1 = d1.norm_squared();
            let mut sin_angle = proj.cross(&d1).norm_squared();
            if sq_dist > GP_RESOLUTION && sq_d1 > GP_RESOLUTION {
                sin_angle = (sin_angle / sq_dist / sq_d1).sqrt();
            }
            by_vertex.entry(pv.vertex).or_default().push(Entry {
                curve: ci,
                square_dist: sq_dist,
                sin_angle,
                tolerance: tol_r3d,
            });
        }
    }
    for (n_v, list) in by_vertex {
        let mut min_dist = f64::INFINITY;
        for e in &list {
            if e.square_dist < min_dist {
                min_dist = e.square_dist;
            }
        }
        let mut max_dist_kept = -1.0f64;
        let mut is_removed = false;
        for e in &list {
            let check_dist = 100.0 * (e.tolerance * e.tolerance).max(min_dist);
            if e.square_dist > check_dist && e.sin_angle < 0.5 {
                states[e.curve].remove_vertex(n_v);
                is_removed = true;
            } else if e.square_dist > max_dist_kept {
                max_dist_kept = e.square_dist;
            }
        }
        if is_removed
            && max_dist_kept > 0.0
            && let Some(&saved) = mv_tol.get(&n_v)
        {
            let real_tol = saved.max(max_dist_kept.sqrt() + CONFUSION);
            engine.table.grow_vertex_tolerance(n_v, real_tol);
        }
    }
}

/// Collects the stick and edge/face vertices of a face pair, plus the
/// full shape map of the two faces.
fn get_stick_vertices(
    engine: &SplitEngine,
    f1: RowId,
    f2: RowId,
) -> (BTreeSet<RowId>, BTreeSet<RowId>, BTreeSet<RowId>) {
    let mut mi: BTreeSet<RowId> = BTreeSet::new();
    for f in [f1, f2] {
        mi.insert(f);
        for &r in &engine.table.row(f).sub_rows {
            mi.insert(r);
        }
    }
    let mut mv_stick: BTreeSet<RowId> = BTreeSet::new();
    let mut mv_ef: BTreeSet<RowId> = BTreeSet::new();
    let resolve = |v: RowId| engine.table.resolve_same_surface(v);
    for ct in engine.table.contacts_vv() {
        if let Some(nv) = ct.new_vertex
            && mi.contains(&ct.v1)
            && mi.contains(&ct.v2)
        {
            mv_stick.insert(resolve(nv));
        }
    }
    for ct in engine.table.contacts_ve() {
        if let Some(nv) = ct.new_vertex
            && mi.contains(&ct.vertex)
            && mi.contains(&ct.edge)
        {
            mv_stick.insert(resolve(nv));
        }
    }
    for ct in engine.table.contacts_ee() {
        if let Some(nv) = ct.new_vertex
            && mi.contains(&ct.e1)
            && mi.contains(&ct.e2)
        {
            mv_stick.insert(resolve(nv));
        }
    }
    for ct in engine.table.contacts_vf() {
        if let Some(nv) = ct.new_vertex
            && mi.contains(&ct.vertex)
            && mi.contains(&ct.face)
        {
            mv_stick.insert(resolve(nv));
        }
    }
    for ct in engine.table.contacts_ef() {
        if let Some(nv) = ct.new_vertex
            && mi.contains(&ct.edge)
            && mi.contains(&ct.face)
        {
            let nv = resolve(nv);
            mv_stick.insert(nv);
            mv_ef.insert(nv);
        }
    }
    (mv_stick, mv_ef, mi)
}

/// Existing-edge lookup over the shared edges.
fn is_existing_pave_block_lse(
    engine: &SplitEngine,
    curve: &Curve3,
    range: (f64, f64),
    v1: RowId,
    v2: RowId,
    shared: &[RowId],
    fuzzy: f64,
) -> Option<(RowId, f64)> {
    if shared.is_empty() {
        return None;
    }
    let tm = intermediate_point(range.0, range.1);
    let Ok(pm) = curve.point(tm) else {
        return None;
    };
    let tol = engine
        .table
        .tolerance_of(v1)
        .max(engine.table.tolerance_of(v2));
    let box_pm = Bounds::around_point(pm, 0.0);
    let mut box_pm = box_pm;
    box_pm.gap = tol;
    for &e in shared {
        if e.0 == u32::MAX {
            continue;
        }
        let box_e = engine.table.bounds_of(e);
        if !boxes_overlap(&box_e, &box_pm) {
            continue;
        }
        let Some(ec) = engine.table.edge_curve(e) else {
            continue;
        };
        let Some(er) = engine.table.row(e).edge_range else {
            continue;
        };
        let tol_e = engine.table.tolerance_of(e);
        let tol_check = tol_e.max(tol) + fuzzy;
        let Some((_, dist)) = project_on_curve(ec, er, pm) else {
            continue;
        };
        if dist <= tol_check + tol_e + CONFUSION {
            return Some((e, dist));
        }
    }
    None
}

/// Existing on-in pave-block lookup (the reference's tree arm).
#[allow(clippy::too_many_arguments)]
fn is_existing_pave_block(
    engine: &SplitEngine,
    curve: &Curve3,
    range: (f64, f64),
    v1: RowId,
    v2: RowId,
    tol_r3d: f64,
    candidates: &[SegmentId],
    common_blocks: &BTreeSet<SegmentId>,
    fuzzy: f64,
) -> Option<(SegmentId, f64)> {
    let Ok(p1) = curve.point(range.0) else {
        return None;
    };
    let Ok(p2) = curve.point(range.1) else {
        return None;
    };
    let tm = intermediate_point(range.0, range.1);
    let Ok(pm) = curve.point(tm) else {
        return None;
    };
    let tol_v11 = engine.table.tolerance_of(v1);
    let tol_v12 = engine.table.tolerance_of(v2);
    let tol_v1 = tol_v11.max(tol_v12) + fuzzy;
    let tol_check = tol_r3d + fuzzy;
    let max_tol_add = 0.001f64.min(10.0 * tol_check);
    let mut best: Option<(SegmentId, f64)> = None;
    let mut best_tol = f64::MAX;
    for &sid in candidates {
        let seg = engine.table.segment(sid);
        let edge = seg.edge.unwrap_or(seg.original_edge);
        if edge.0 == u32::MAX {
            continue;
        }
        let box_e = engine.table.bounds_of(edge);
        let seg_v1 = seg.first.vertex;
        let seg_v2 = seg.last.vertex;
        let tol_v21 = engine.table.tolerance_of(seg_v1);
        let tol_v22 = engine.table.tolerance_of(seg_v2);
        let tol_v2 = tol_v21.max(tol_v22) + fuzzy;
        let flag1 = if v1 == seg_v1 || v1 == seg_v2 { 2 } else { 1 };
        let flag2 = if v2 == seg_v1 || v2 == seg_v2 {
            2
        } else if boxes_overlap(&box_e, &Bounds::around_point(p2, 0.0)) {
            1
        } else {
            0
        };
        if flag2 == 0 {
            continue;
        }
        let Some(ec) = engine.table.edge_curve(edge) else {
            continue;
        };
        let mut er = seg.range();
        if er.0 > er.1 {
            er = (er.1, er.0);
        }
        let mut coeff = 1.0f64;
        let mut real_tol = tol_check;
        if engine.table.group_of(sid).is_some() {
            real_tol = real_tol.max(tol_v1.max(tol_v2));
            if common_blocks.contains(&sid) {
                real_tol *= 2.0;
            }
        } else if flag1 == 2 && flag2 == 2 {
            let skip = (v1 == v2 && seg_v1 != seg_v2) || (v1 != v2 && seg_v1 == seg_v2);
            if !skip && !matches!(curve, Curve3::Line(_)) && !matches!(ec, Curve3::Line(_)) {
                let tol_add = 2.0 * max_tol_add.min(real_tol.max(tol_v1).max(tol_v2));
                if let Some((td, _)) = project_on_curve(ec, er, pm)
                    && let (Ok(vt1), Ok(vt2)) = (curve.derivative(tm), ec.derivative(td))
                    && vt1.norm_squared() > 1.0e-18
                    && vt2.norm_squared() > 1.0e-18
                {
                    let cos = vt1.normalize().dot(&vt2.normalize());
                    if cos.abs() >= 0.9063 {
                        real_tol = tol_add;
                        coeff = 2.0;
                    }
                }
            }
        }
        let box_tmp = Bounds::around_point(pm, real_tol);
        if !boxes_overlap(&box_e, &box_tmp) {
            continue;
        }
        let Some((_, dist_sp)) = project_on_curve(ec, er, pm) else {
            continue;
        };
        if dist_sp > real_tol + engine.table.tolerance_of(edge) + CONFUSION {
            continue;
        }
        let mut dist_to_sp = dist_sp;
        let mut ok1 = flag1;
        if ok1 == 1 {
            if let Some((_, d)) = project_on_curve(ec, er, p1)
                && d <= real_tol + engine.table.tolerance_of(edge) + CONFUSION
            {
                ok1 = 1;
                dist_to_sp = dist_to_sp.max(d);
            } else {
                ok1 = 0;
            }
        }
        let mut ok2 = flag2;
        if ok2 == 1 {
            if let Some((_, d)) = project_on_curve(ec, er, p2)
                && d <= real_tol + engine.table.tolerance_of(edge) + CONFUSION
            {
                ok2 = 1;
                dist_to_sp = dist_to_sp.max(d);
            } else {
                ok2 = 0;
            }
        }
        if ok1 != 0 && ok2 != 0 && coeff * dist_to_sp < best_tol {
            best_tol = coeff * dist_to_sp;
            best = Some((sid, best_tol));
        }
    }
    best
}

/// Whether a block is valid for both faces: its intermediate point lies in
/// both trimmed domains within `tol`.
fn block_valid(
    engine: &SplitEngine,
    domains: &mut [FaceDomainCache],
    faces: (RowId, RowId),
    curve: &Curve3,
    t1: f64,
    t2: f64,
    tol: f64,
) -> bool {
    let tm = intermediate_point(t1, t2);
    let Ok(p) = curve.point(tm) else {
        return false;
    };
    point_on_face(engine, domains, faces.0, p, tol)
        && point_on_face(engine, domains, faces.1, p, tol)
}

/// Raises the endpoint vertices of a new section edge to the curve
/// tolerance plus the precision offset.
fn make_edge_tolerances(engine: &mut SplitEngine, v1: RowId, v2: RowId, tol_r3d: f64) {
    let need = tol_r3d + D_TOLERANCE;
    for v in [v1, v2] {
        let target = engine.table.resolve_same_surface(v);
        engine.table.grow_vertex_tolerance(target, need);
    }
}

/// The face-book membership test of a segment.
fn in_face_book(engine: &SplitEngine, face: RowId, sid: SegmentId) -> bool {
    let rep = engine.table.real_segment(sid);
    engine.table.sides_of(face).is_some_and(|s| {
        s.blocks_on.contains(&sid)
            || s.blocks_in.contains(&sid)
            || s.blocks_on.contains(&rep)
            || s.blocks_in.contains(&rep)
    })
}

/// Queues the existing ON/IN blocks whose edge box overlaps the new
/// section edge for post-treatment.
#[allow(clippy::too_many_arguments)]
fn process_existing_after_edge(
    engine: &SplitEngine,
    state: &mut BuildState,
    contact: usize,
    cid: usize,
    f1: RowId,
    f2: RowId,
    curve: &Curve3,
    range: (f64, f64),
    candidates: &[SegmentId],
) {
    let Ok(box_es) = crate::ledger::curve_extent_box(curve, range) else {
        return;
    };
    for &sid in candidates {
        if state.existing_done.contains(&sid) {
            continue;
        }
        let seg = engine.table.segment(sid).clone();
        let edge = seg.edge.unwrap_or(seg.original_edge);
        if edge.0 == u32::MAX {
            continue;
        }
        let box_e = engine.table.bounds_of(edge);
        if !boxes_overlap(&box_e, &box_es) {
            continue;
        }
        let in1 = in_face_book(engine, f1, sid);
        let in2 = in_face_book(engine, f2, sid);
        if in1 && in2 {
            state.existing_done.insert(sid);
            let _ = (contact, cid);
            continue;
        }
        let _ = (contact, cid);
    }
}

/// Queues the existing blocks reached by the contact's bound vertices.
#[allow(clippy::too_many_arguments)]
fn process_existing_bound_vertices(
    engine: &SplitEngine,
    state: &mut BuildState,
    contact: usize,
    cid: usize,
    f1: RowId,
    f2: RowId,
    bound_lbv: &[RowId],
    candidates: &[SegmentId],
    fuzzy: f64,
) {
    if bound_lbv.is_empty() {
        return;
    }
    for &v in bound_lbv {
        if !state.section_vertices.contains(&v) {
            continue;
        }
        let box_v = engine.table.bounds_of(v);
        let v_pt = engine.table.vertex_point(v);
        let tol_v = engine.table.tolerance_of(v);
        for &sid in candidates {
            if state.existing_done.contains(&sid) {
                continue;
            }
            let seg = engine.table.segment(sid).clone();
            let (sv1, sv2) = seg.indices();
            if sv1 == v || sv2 == v {
                continue;
            }
            let edge = seg.edge.unwrap_or(seg.original_edge);
            if edge.0 == u32::MAX {
                continue;
            }
            let box_e = engine.table.bounds_of(edge);
            if !boxes_overlap(&box_e, &box_v) {
                continue;
            }
            let Some(ec) = engine.table.edge_curve(edge) else {
                continue;
            };
            let (seg_a, seg_b) = seg.range();
            let (lo, hi) = (seg_a.min(seg_b), seg_a.max(seg_b));
            let tol_e = engine.table.tolerance_of(edge);
            let Some((t, dist)) = project_on_curve(ec, (lo, hi), v_pt) else {
                continue;
            };
            if dist <= tol_v + tol_e + fuzzy.max(CONFUSION) {
                state.existing_done.insert(sid);
                let _ = (contact, cid);
                if t > lo + P_CONFUSION && t < hi - P_CONFUSION {
                    state.bound_splits.push((sid, v, t));
                }
                let in1 = in_face_book(engine, f1, sid);
                let in2 = in_face_book(engine, f2, sid);
                if !in1 || !in2 {
                    let f = if in1 { f2 } else { f1 };
                    let faces = state.pb_faces_map.entry(sid).or_default();
                    if !faces.contains(&f) {
                        faces.push(f);
                    }
                }
            }
        }
    }
}

/// The pave-block creation and section-edge collection of one pair.
fn process_contact(
    engine: &mut SplitEngine,
    ci: usize,
    state: &mut BuildState,
    domains: &mut [FaceDomainCache],
) {
    let contact = engine.table.contacts_ff()[ci].clone();
    if contact.points.is_empty() && contact.curves.is_empty() {
        return;
    }
    let fuzzy = engine.table.tolerance().fuzzy.max(CONFUSION);
    let tol_ff = engine
        .table
        .tolerance_of(contact.f1)
        .max(engine.table.tolerance_of(contact.f2));
    let coll = engine.table.sub_shapes_on_in(contact.f1, contact.f2);
    let shared = engine.table.shared_edges(contact.f1, contact.f2);
    // Touch points: reuse an existing pair vertex or create a new row.
    let mut point_updates: Vec<(usize, RowId)> = Vec::new();
    for (pi, pt) in contact.points.iter().enumerate() {
        if pt.vertex.is_some() {
            continue;
        }
        let tol_check = tol_ff + fuzzy;
        let existing = coll.on_in_vertices.iter().copied().find(|&v| {
            let tol_v = engine.table.tolerance_of(v);
            let v_pt = engine.table.vertex_point(v);
            let sum = tol_v + tol_check + CONFUSION;
            (v_pt - pt.point).norm() <= sum
        });
        let v = match existing {
            Some(v) => v,
            None => engine.table.push_vertex(pt.point, tol_ff),
        };
        point_updates.push((pi, v));
    }
    if !point_updates.is_empty()
        && let Some(slot) = engine.table.contacts_ff_mut().get_mut(ci)
    {
        for (pi, v) in point_updates {
            if let Some(p) = slot.points.get_mut(pi) {
                p.vertex = Some(v);
            }
        }
    }
    let contact = engine.table.contacts_ff()[ci].clone();
    // The vertex set used for the ordinary paves: common vertices and the
    // endpoints of the ON/IN blocks.
    let mut mv_on_in: BTreeSet<RowId> = coll.common_vertices.clone();
    for &sid in &coll.on_in_blocks {
        let seg = engine.table.segment(sid);
        let (v1, v2) = seg.indices();
        mv_on_in.insert(engine.table.resolve_same_surface(v1));
        mv_on_in.insert(engine.table.resolve_same_surface(v2));
    }
    let (mv_stick, mv_ef, mi) = get_stick_vertices(engine, contact.f1, contact.f2);
    let mut states: Vec<CurvePaves> = Vec::new();
    for &cid in &contact.curves {
        let Some(sc) = engine.table.section_curves().get(cid).cloned() else {
            continue;
        };
        let (t0, t1) = sc.t_range;
        if !t0.is_finite() || !t1.is_finite() {
            continue;
        }
        states.push(CurvePaves {
            cid,
            curve: sc.curve,
            t_range: sc.t_range,
            tol_c: sc.tolerance,
            tang: sc.tang_tolerance,
            paves: Vec::new(),
            fence: BTreeSet::new(),
            bound_vertices: Vec::new(),
        });
    }
    if states.is_empty() {
        return;
    }
    let mut mv_tol: BTreeMap<RowId, f64> = BTreeMap::new();
    let mut mv_bounds: BTreeSet<RowId> = BTreeSet::new();
    // Curve paving: edge/face vertices first, then the common and block
    // vertices.
    for st in states.iter_mut() {
        let tol_r3d = st.tol_r3d();
        if !mv_ef.is_empty() {
            let ef_list: Vec<RowId> = mv_ef.iter().copied().collect();
            for v in ef_list {
                put_pave_on_curve(
                    engine,
                    st,
                    v,
                    tol_r3d,
                    &mi,
                    &mut mv_tol,
                    &mut state.dm_vlv,
                    2,
                    fuzzy,
                );
            }
        }
        let on_in_list: Vec<RowId> = mv_on_in.iter().copied().collect();
        for v in on_in_list {
            if mv_ef.contains(&v) {
                continue;
            }
            if !coll.common_vertices.contains(&v) {
                if !engine.table.is_new_row(v) {
                    continue;
                }
                let box_v = engine.table.bounds_of(v);
                let Ok(box_c) = crate::ledger::curve_extent_box(&st.curve, st.t_range) else {
                    continue;
                };
                let mut box_c = box_c;
                box_c.gap = st.tol_r3d() + tol_ff + CONFUSION;
                if !boxes_overlap(&box_c, &box_v) {
                    continue;
                }
            }
            put_pave_on_curve(
                engine,
                st,
                v,
                tol_r3d,
                &mi,
                &mut mv_tol,
                &mut state.dm_vlv,
                1,
                fuzzy,
            );
        }
    }
    filter_paves_on_curves(engine, &mut states, &mv_tol);
    // Per-curve passes in curve order: stick paves, EF paves for a single
    // curve, bound paves.
    for j in 0..states.len() {
        let used_vertices: BTreeSet<RowId> = states
            .iter()
            .flat_map(|s| s.paves.iter().map(|p| p.vertex))
            .collect();
        put_stick_paves_on_curve(
            engine,
            &mut states[j],
            contact.f1,
            contact.f2,
            &used_vertices,
            &mv_stick,
            &mi,
            &mut mv_tol,
            &mut state.dm_vlv,
            fuzzy,
        );
        if states.len() == 1 {
            let used_vertices: BTreeSet<RowId> = states
                .iter()
                .flat_map(|s| s.paves.iter().map(|p| p.vertex))
                .collect();
            let st = &mut states[j];
            put_ef_paves_on_curve(
                engine,
                st,
                &used_vertices,
                &mv_ef,
                &mi,
                &mut mv_tol,
                &mut state.dm_vlv,
                fuzzy,
            );
        }
        let mut lbv = Vec::new();
        {
            let st = &mut states[j];
            put_bound_pave_on_curve(
                engine,
                domains,
                st,
                contact.f1,
                contact.f2,
                &mut mv_bounds,
                &mut lbv,
            );
        }
        states[j].bound_vertices = lbv;
    }
    for st in states.iter_mut() {
        put_closing_pave_on_curve(engine, st);
    }
    // Candidate ON/IN pave blocks of the pair.
    let mut candidates: Vec<SegmentId> = Vec::new();
    for &sid in &coll.on_in_blocks {
        let seg = engine.table.segment(sid).clone();
        let edge = seg.edge.unwrap_or(seg.original_edge);
        if edge.0 == u32::MAX {
            continue;
        }
        if engine.table.row(seg.original_edge).flag.is_some() {
            continue;
        }
        if !candidates.contains(&sid) {
            candidates.push(sid);
        }
    }
    // Build the blocks of every curve.
    for st in &states {
        let curve = st.curve.clone();
        let tol_r3d = st.tol_r3d();
        let mut sorted = st.paves.clone();
        sorted.sort_by(|a, b| {
            a.t.partial_cmp(&b.t)
                .unwrap_or(std::cmp::Ordering::Equal)
                .then_with(|| a.vertex.0.cmp(&b.vertex.0))
        });
        for w in sorted.windows(2) {
            let a = w[0];
            let b = w[1];
            let (t1, t2) = (a.t, b.t);
            if (t1 - t2).abs() < P_CONFUSION {
                continue;
            }
            let (v1, v2) = (a.vertex, b.vertex);
            let classify_tol = (engine.table.tolerance_of(contact.f1)
                + engine.table.tolerance_of(contact.f2)
                + fuzzy)
                .max(tol_r3d);
            if !block_valid(
                engine,
                domains,
                (contact.f1, contact.f2),
                &curve,
                t1,
                t2,
                classify_tol,
            ) {
                continue;
            }
            // Shared-edge reuse first.
            if let Some((e, tol_new)) =
                is_existing_pave_block_lse(engine, &curve, (t1, t2), v1, v2, &shared, fuzzy)
            {
                if tol_new > engine.table.tolerance_of(e) {
                    engine.table.grow_edge_tolerance(e, tol_new);
                    state.touched_edges.insert(e);
                    let subs: Vec<RowId> = engine.table.row(e).sub_rows.clone();
                    for sv in subs {
                        if engine.table.row(sv).kind == RowKind::Vertex
                            && let Some(saved) = mv_tol.get_mut(&sv)
                            && *saved < tol_new
                        {
                            *saved = tol_new;
                        }
                    }
                    let target = engine.table.resolve_same_surface(e);
                    let _ = target;
                    for v in engine.table.row(e).sub_rows.clone() {
                        if engine.table.row(v).kind == RowKind::Vertex {
                            engine.table.grow_vertex_tolerance(v, tol_new);
                        }
                    }
                }
                continue;
            }
            let (Ok(p1), Ok(p2)) = (curve.point(t1), curve.point(t2)) else {
                continue;
            };
            let tol_v1 = engine.table.tolerance_of(v1);
            let tol_v2 = engine.table.tolerance_of(v2);
            let first = End {
                parameter: t1,
                point: p1,
                tolerance: tol_r3d.max(tol_v1),
            };
            let last = End {
                parameter: t2,
                point: p2,
                tolerance: tol_r3d.max(tol_v2),
            };
            if shrink::find_valid_range(&curve, tol_r3d, &first, &last).is_none() {
                if !mv_bounds.contains(&v1) && !mv_bounds.contains(&v2) {
                    state.section_vertices.insert(v1);
                    state.section_vertices.insert(v2);
                }
                continue;
            }
            if let Some((sid, tol_new)) = is_existing_pave_block(
                engine,
                &curve,
                (t1, t2),
                v1,
                v2,
                tol_r3d,
                &candidates,
                &coll.common_blocks,
                fuzzy,
            ) {
                let in1 = in_face_book(engine, contact.f1, sid);
                let in2 = in_face_book(engine, contact.f2, sid);
                if !in1 || !in2 {
                    let seg = engine.table.segment(sid).clone();
                    let edge = seg.edge.unwrap_or(seg.original_edge);
                    if edge.0 != u32::MAX {
                        let mut tol_new = tol_new;
                        let sc = engine.table.section_curves()[st.cid].clone();
                        if tol_new < sc.tolerance {
                            tol_new = sc.tolerance;
                        }
                        if tol_new > engine.table.tolerance_of(edge) {
                            engine.table.grow_edge_tolerance(edge, tol_new);
                            state.touched_edges.insert(edge);
                            for sv in engine.table.row(edge).sub_rows.clone() {
                                if engine.table.row(sv).kind == RowKind::Vertex {
                                    engine.table.grow_vertex_tolerance(sv, tol_new);
                                }
                            }
                        }
                    }
                    let face = if in1 { contact.f2 } else { contact.f1 };
                    let faces = state.pb_faces_map.entry(sid).or_default();
                    if !faces.contains(&face) {
                        faces.push(face);
                    }
                }
                continue;
            }
            // New section edge.
            let ends = [(t1, v1), (t2, v2)]
                .map(|(t, v)| foot_near(&curve, t, engine.table.vertex_point(v), tol_r3d));
            let range = if ends[0] < ends[1] {
                (ends[0], ends[1])
            } else {
                (t1, t2)
            };
            make_edge_tolerances(engine, v1, v2, tol_r3d);
            mv_tol.remove(&v1);
            mv_tol.remove(&v2);
            state.section_vertices.insert(v1);
            state.section_vertices.insert(v2);
            state.sections.push(PendingSection {
                contact: ci,
                cid: st.cid,
                f1: contact.f1,
                f2: contact.f2,
                curve: curve.clone(),
                range,
                v1,
                v2,
                tol_r3d,
                is_micro: false,
            });
            process_existing_after_edge(
                engine,
                state,
                ci,
                st.cid,
                contact.f1,
                contact.f2,
                &curve,
                (t1, t2),
                &candidates,
            );
        }
    }
    // Restore the tolerance of unused vertices and drop their same-surface
    // groups.
    let saved: Vec<(RowId, f64)> = mv_tol.iter().map(|(&v, &t)| (v, t)).collect();
    for (v, tol) in saved {
        engine.table.set_vertex_tolerance(v, tol);
        state.dm_vlv.remove(&v);
    }
    // Existing blocks touching the bound vertices.
    for (j, st) in states.iter().enumerate() {
        let _ = j;
        process_existing_bound_vertices(
            engine,
            state,
            ci,
            st.cid,
            contact.f1,
            contact.f2,
            &st.bound_vertices,
            &candidates,
            fuzzy,
        );
    }
}

/// Removes the micro section edges from the pending list.
fn remove_micro_section_edges(engine: &SplitEngine, state: &mut BuildState) {
    for sec in &mut state.sections {
        let Ok(p1) = sec.curve.point(sec.range.0) else {
            sec.is_micro = true;
            continue;
        };
        let Ok(p2) = sec.curve.point(sec.range.1) else {
            sec.is_micro = true;
            continue;
        };
        let tol_v1 = engine.table.tolerance_of(sec.v1);
        let tol_v2 = engine.table.tolerance_of(sec.v2);
        let first = End {
            parameter: sec.range.0,
            point: p1,
            tolerance: tol_v1,
        };
        let last = End {
            parameter: sec.range.1,
            point: p2,
            tolerance: tol_v2,
        };
        let sr = shrink::perform(&sec.curve, sec.tol_r3d, &first, &last);
        if !sr.done() {
            sec.is_micro = true;
        }
    }
    state.sections.retain(|s| !s.is_micro);
}

/// Merges the vertices grouped on curve parameter slots.
fn make_sd_vertices_ff(engine: &mut SplitEngine, state: &mut BuildState) {
    let groups: Vec<(RowId, Vec<RowId>)> =
        state.dm_vlv.iter().map(|(&k, v)| (k, v.clone())).collect();
    for (_key, list) in groups {
        if list.len() < 2 {
            continue;
        }
        let target = crate::phases::make_sd_vertices(&mut engine.table, &list, false);
        for &v in &list {
            state.dm_new_sd.insert(v, target);
        }
    }
}

/// Cuts the pending section edges where those of different face pairs meet.
/// The sections of two solids meet only on their edges, where the edge/face
/// phase has put a vertex already; three faces of three operands meet at a
/// point no edge passes.
fn cut_crossing_sections(engine: &mut SplitEngine, state: &mut BuildState) {
    let sections = std::mem::take(&mut state.sections);
    let boxes: Vec<Option<Bounds>> = sections
        .iter()
        .map(|sec| {
            let mut bounds = crate::ledger::curve_extent_box(&sec.curve, sec.range).ok()?;
            bounds.gap = sec.tol_r3d + CONFUSION;
            Some(bounds)
        })
        .collect();
    let mut cuts: Vec<Vec<(f64, RowId)>> = vec![Vec::new(); sections.len()];
    let reach = |engine: &SplitEngine, sec: &PendingSection, v: RowId| {
        engine.table.tolerance_of(v) + sec.tol_r3d + CONFUSION
    };
    for (i, a) in sections.iter().enumerate() {
        for (j, b) in sections.iter().enumerate().skip(i + 1) {
            let (Some(box_a), Some(box_b)) = (&boxes[i], &boxes[j]) else {
                continue;
            };
            if (a.contact, a.cid) == (b.contact, b.cid) || !boxes_overlap(box_a, box_b) {
                continue;
            }
            // An end of one on the other covers both a branch and a shared
            // stretch.
            for (k, sec, other) in [(i, a, b), (j, b, a)] {
                for v in [other.v1, other.v2] {
                    let p = engine.table.vertex_point(v);
                    if let Some((t, distance)) = project_on_curve(&sec.curve, sec.range, p)
                        && distance <= reach(engine, sec, v)
                    {
                        cuts[k].push((t, v));
                    }
                }
            }
            for (ta, tb) in crate::phases::curve_crossings(
                &a.curve, a.range, a.tol_r3d, &b.curve, b.range, b.tol_r3d,
            ) {
                let Ok(p) = a.curve.point(ta) else { continue };
                let at_end = [a.v1, a.v2, b.v1, b.v2].into_iter().any(|v| {
                    let near = reach(engine, a, v).max(reach(engine, b, v));
                    (engine.table.vertex_point(v) - p).norm() <= near
                });
                if at_end {
                    continue;
                }
                let v = engine.table.push_vertex(p, a.tol_r3d.max(b.tol_r3d));
                cuts[i].push((ta, v));
                cuts[j].push((tb, v));
            }
        }
    }
    for (sec, mut cuts) in sections.into_iter().zip(cuts) {
        cuts.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let mut rest = sec;
        for (t, v) in cuts {
            let p = engine.table.vertex_point(v);
            // Cuts closer than their tolerances are one point, fused later.
            let at_end = [rest.v1, rest.v2].into_iter().any(|end| {
                let near = reach(engine, &rest, v) + engine.table.tolerance_of(end);
                end == v || (engine.table.vertex_point(end) - p).norm() <= near
            });
            if at_end || t <= rest.range.0 || t >= rest.range.1 {
                continue;
            }
            let mut done = rest.clone();
            (done.range.1, done.v2) = (t, v);
            (rest.range.0, rest.v1) = (t, v);
            make_edge_tolerances(engine, done.v1, done.v2, done.tol_r3d);
            state.sections.push(done);
        }
        state.sections.push(rest);
    }
}

/// Appends the section edge rows and segments, fusing the coincident
/// endpoint vertices of the pending section edges first.
fn post_treat_ff(engine: &mut SplitEngine, state: &mut BuildState) {
    // Collect the unique endpoint vertices of the pending sections and
    // fuse the coincident ones into a same-surface target (the nested
    // section-edge fusion): the edges rewire to the fused vertex.
    let mut endpoints: Vec<RowId> = Vec::new();
    for sec in &state.sections {
        for v in [sec.v1, sec.v2] {
            if !endpoints.contains(&v) {
                endpoints.push(v);
            }
        }
    }
    let mut groups: Vec<Vec<RowId>> = Vec::new();
    for &v in &endpoints {
        let vp = engine.table.vertex_point(v);
        let tol_v = engine.table.tolerance_of(v);
        let mut merged = false;
        for group in &mut groups {
            let fits = group.iter().all(|&u| {
                let up = engine.table.vertex_point(u);
                let tol_u = engine.table.tolerance_of(u);
                (vp - up).norm() <= tol_v + tol_u + CONFUSION
            });
            if fits {
                group.push(v);
                merged = true;
                break;
            }
        }
        if !merged {
            groups.push(vec![v]);
        }
    }
    let mut fused: Vec<(RowId, Vec<RowId>, RowId)> = Vec::new();
    for group in groups {
        if group.len() < 2 {
            continue;
        }
        // Order the new rows by the fused center's (z, x, y) to match the
        // reference's post-treatment row order.
        fused.push((RowId(0), group, RowId(0)));
    }
    // Sort groups by their mean position.
    let mean_of = |members: &[RowId]| -> (f64, f64, f64) {
        let mut sum = Vector3::zeros();
        for &v in members {
            sum += engine.table.vertex_point(v).coords;
        }
        let p = sum / members.len() as f64;
        (p.z, p.x, p.y)
    };
    fused.sort_by(|a, b| {
        mean_of(&a.1)
            .partial_cmp(&mean_of(&b.1))
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    let mut remap: BTreeMap<RowId, RowId> = BTreeMap::new();
    for (_, group, _) in fused {
        let target = crate::phases::make_sd_vertices(&mut engine.table, &group, false);
        if target.0 == u32::MAX {
            continue;
        }
        for v in group {
            remap.insert(v, target);
            state.dm_new_sd.insert(v, target);
        }
    }
    for i in 0..state.sections.len() {
        let mut sec = state.sections[i].clone();
        if let Some(&t) = remap.get(&sec.v1) {
            sec.v1 = t;
        }
        if let Some(&t) = remap.get(&sec.v2) {
            sec.v2 = t;
        }
        state.sections[i] = sec.clone();
        state.section_endpoints.push((sec.f1, sec.f2, sec.v1));
        state.section_endpoints.push((sec.f1, sec.f2, sec.v2));
        let Ok((_edge, sid)) =
            engine
                .table
                .push_section_segment(sec.curve, sec.range, sec.v1, sec.v2, sec.tol_r3d)
        else {
            continue;
        };
        if let Some(slot) = engine.table.section_curves_mut().get_mut(sec.cid) {
            slot.segments.push(sid);
        }
        let _ = (sec.contact, sec.f1, sec.f2);
    }
}

/// Reduces the tolerance of section edges and of their endpoint
/// vertices to what their edges actually need (tech-selection §27.5).
fn correct_tolerance_of_se(engine: &mut SplitEngine) {
    let contacts = engine.table.contacts_ff().to_vec();
    let mut reduced: BTreeSet<RowId> = BTreeSet::new();
    let mut vertex_pbs: BTreeMap<RowId, Vec<SegmentId>> = BTreeMap::new();
    for contact in &contacts {
        for &cid in &contact.curves {
            let Some(sc) = engine.table.section_curves().get(cid).cloned() else {
                continue;
            };
            let tol_c = sc.tolerance;
            let tol_tang = sc.tang_tolerance;
            for sid in sc.segments {
                let seg = engine.table.segment(sid).clone();
                let Some(edge) = seg.edge else { continue };
                let mut is_reduced = false;
                if seg.original_edge == NO_EDGE
                    && tol_c < tol_tang
                    && tol_c < engine.table.tolerance_of(edge)
                {
                    engine.table.set_edge_tolerance(edge, tol_c);
                    is_reduced = true;
                }
                let (v1, v2) = seg.indices();
                for v in [v1, v2] {
                    let v = engine.table.resolve_same_surface(v);
                    vertex_pbs.entry(v).or_default().push(sid);
                    if is_reduced {
                        reduced.insert(v);
                    }
                }
            }
        }
    }
    if reduced.is_empty() {
        return;
    }
    let mut pool_segments: Vec<SegmentId> = Vec::new();
    for i in 0..engine.table.nb_source() {
        let r = RowId(i as u32);
        if engine.table.row(r).kind != RowKind::Edge {
            continue;
        }
        for &sid in engine.table.segments_of(r) {
            pool_segments.push(sid);
        }
    }
    for &sid in &pool_segments {
        let seg = engine.table.segment(sid).clone();
        if seg.edge.is_none() {
            continue;
        }
        let (v1, v2) = seg.indices();
        for v in [v1, v2] {
            let v = engine.table.resolve_same_surface(v);
            if reduced.contains(&v) {
                vertex_pbs.entry(v).or_default().push(sid);
            }
        }
    }
    for v in reduced {
        let tol_v = engine.table.tolerance_of(v);
        let p = engine.table.vertex_point(v);
        let mut max_tol = 0.0f64;
        for &sid in &pool_segments {
            let seg = engine.table.segment(sid).clone();
            let Some(edge) = seg.edge else { continue };
            let tol_e = engine.table.tolerance_of(edge);
            let (v1, v2) = seg.indices();
            for vv in [v1, v2] {
                if engine.table.resolve_same_surface(vv) == v {
                    max_tol = max_tol.max(tol_e);
                }
            }
        }
        if tol_v - max_tol < 0.001 * tol_v {
            continue;
        }
        let pbs = vertex_pbs.get(&v).cloned().unwrap_or_default();
        let mut seen: BTreeSet<SegmentId> = BTreeSet::new();
        for sid in pbs {
            if !seen.insert(sid) {
                continue;
            }
            let seg = engine.table.segment(sid).clone();
            let Some(edge) = seg.edge else { continue };
            let Some(curve) = engine.table.edge_curve(edge).cloned() else {
                continue;
            };
            let tol_e = engine.table.tolerance_of(edge);
            for cut in [seg.first, seg.last] {
                if engine.table.resolve_same_surface(cut.vertex) != v {
                    continue;
                }
                let Ok(p_on_e) = curve.point(cut.parameter) else {
                    continue;
                };
                let dist = if matches!(curve, Curve3::Spline(_)) {
                    tol_e
                } else {
                    (p - p_on_e).norm() + tol_e
                };
                if dist > max_tol {
                    max_tol = dist;
                }
            }
        }
        if max_tol < tol_v {
            engine.table.set_vertex_tolerance(v, max_tol);
        }
    }
}

/// Updates the face books with the section segments and touch-point
/// vertices, and applies the post-treatment vertex merges.
fn update_face_info(engine: &mut SplitEngine, state: &BuildState, domains: &mut [FaceDomainCache]) {
    let contacts = engine.table.contacts_ff().to_vec();
    let mut touched: BTreeSet<RowId> = BTreeSet::new();
    for contact in &contacts {
        for &cid in &contact.curves {
            let sids: Vec<SegmentId> = engine
                .table
                .section_curves()
                .get(cid)
                .map(|sc| sc.segments.clone())
                .unwrap_or_default();
            for sid in sids {
                let seg = engine.table.segment(sid).clone();
                if seg.original_edge != NO_EDGE {
                    continue;
                }
                engine.table.sides_mut(contact.f1).blocks_sc.insert(sid);
                engine.table.sides_mut(contact.f2).blocks_sc.insert(sid);
            }
        }
        for pt in &contact.points {
            if let Some(v) = pt.vertex {
                let v = state
                    .dm_new_sd
                    .get(&v)
                    .copied()
                    .unwrap_or_else(|| engine.table.resolve_same_surface(v));
                engine.table.sides_mut(contact.f1).vertices_sc.insert(v);
                engine.table.sides_mut(contact.f2).vertices_sc.insert(v);
            }
        }
        touched.insert(contact.f1);
        touched.insert(contact.f2);
    }
    if !state.dm_new_sd.is_empty() {
        let pairs: Vec<(RowId, RowId)> = state.dm_new_sd.iter().map(|(&k, &v)| (k, v)).collect();
        for &f in &touched {
            let sides = engine.table.sides_mut(f);
            for &(old, new) in &pairs {
                if sides.vertices_on.remove(&old) {
                    sides.vertices_on.insert(new);
                }
                if sides.vertices_in.remove(&old) {
                    sides.vertices_in.insert(new);
                }
            }
        }
    }
    // Existing PBs missing from one face's book: test whether they lie on
    // that face and record them as interior blocks when they do.
    let pb_faces: Vec<(SegmentId, Vec<RowId>)> = state
        .pb_faces_map
        .iter()
        .map(|(&s, v)| (s, v.clone()))
        .collect();
    for (sid, faces) in pb_faces {
        let seg = engine.table.segment(sid).clone();
        let Some(edge) = seg.edge else { continue };
        let Some(curve) = engine.table.edge_curve(edge).cloned() else {
            continue;
        };
        let tol = engine.table.tolerance_of(edge).max(CONFUSION);
        for f in faces {
            let in_book = engine.table.sides_of(f).is_some_and(|s| {
                s.blocks_on.contains(&sid)
                    || s.blocks_in.contains(&sid)
                    || s.blocks_sc.contains(&sid)
            });
            if in_book {
                continue;
            }
            let (t1, t2) = (seg.first.parameter, seg.last.parameter);
            let tm = 0.5 * (t1 + t2);
            let mut ok = true;
            for t in [t1, tm, t2] {
                let Ok(p) = curve.point(t) else {
                    ok = false;
                    break;
                };
                if !point_on_face(engine, domains, f, p, tol) {
                    ok = false;
                    break;
                }
            }
            if ok {
                engine.table.sides_mut(f).blocks_in.insert(sid);
                if let Some(gid) = engine.table.group_of(sid) {
                    engine.table.group_append_faces(gid, &[f]);
                } else if let Some(gid) = engine.table.merge_into_group(&[sid]) {
                    engine.table.group_append_faces(gid, &[f]);
                }
            }
        }
    }
}

/// Checks the section edge endpoints against the existing ON/IN blocks
/// of their contact faces and queues the blocks the endpoint lands on for
/// the post-treatment split.
fn collect_section_endpoint_splits(engine: &SplitEngine, state: &mut BuildState) {
    let endpoints = state.section_endpoints.clone();
    for (f1, f2, v) in endpoints {
        let v = state
            .dm_new_sd
            .get(&v)
            .copied()
            .unwrap_or_else(|| engine.table.resolve_same_surface(v));
        let v_pt = engine.table.vertex_point(v);
        let tol_v = engine.table.tolerance_of(v);
        let mut candidates: BTreeSet<SegmentId> = BTreeSet::new();
        for f in [f1, f2] {
            if let Some(sides) = engine.table.sides_of(f) {
                candidates.extend(sides.blocks_on.iter().copied());
                candidates.extend(sides.blocks_in.iter().copied());
            }
        }
        for sid in candidates {
            let seg = engine.table.segment(sid).clone();
            let (sv1, sv2) = seg.indices();
            if sv1 == v || sv2 == v {
                continue;
            }
            let edge = seg.edge.unwrap_or(seg.original_edge);
            if edge.0 == u32::MAX {
                continue;
            }
            let Some(ec) = engine.table.edge_curve(edge) else {
                continue;
            };
            let (a, b) = seg.range();
            let (lo, hi) = (a.min(b), a.max(b));
            if !boxes_overlap(
                &engine.table.bounds_of(edge),
                &Bounds::around_point(v_pt, tol_v),
            ) {
                continue;
            }
            let Some((t, dist)) = project_on_curve(ec, (lo, hi), v_pt) else {
                continue;
            };
            let tol_e = engine.table.tolerance_of(edge);
            if dist <= tol_v + tol_e + CONFUSION
                && t > lo + P_CONFUSION
                && t < hi - P_CONFUSION
                && !state.bound_splits.iter().any(|&(s, _, _)| s == sid)
            {
                state.bound_splits.push((sid, v, t));
            }
        }
    }
    state.section_endpoints.clear();
}

/// Applies the post-treatment split of existing pave blocks reached by the
/// section bound vertices: each hit block receives the vertex as an
/// interior cut, the segment split pass rewrites its pool, and the face
/// books re-key the old segment to the new pieces.
fn split_existing_bound_blocks(engine: &mut SplitEngine, state: &mut BuildState) {
    if state.bound_splits.is_empty() {
        return;
    }
    let mut touched_edges: BTreeSet<RowId> = BTreeSet::new();
    let splits = std::mem::take(&mut state.bound_splits);
    for (sid, v, t) in splits {
        let (a, b) = engine.table.segment(sid).range();
        let (lo, hi) = (a.min(b), a.max(b));
        if !(t > lo + P_CONFUSION && t < hi - P_CONFUSION) {
            continue;
        }
        let v = state
            .dm_new_sd
            .get(&v)
            .copied()
            .unwrap_or_else(|| engine.table.resolve_same_surface(v));
        if engine.table.segment_mut(sid).append_extra_cut(EdgeCut {
            vertex: v,
            parameter: t,
        }) {
            touched_edges.insert(engine.table.segment(sid).original_edge);
        }
    }
    if touched_edges.is_empty() {
        return;
    }
    let before: BTreeMap<RowId, Vec<SegmentId>> = touched_edges
        .iter()
        .map(|&edge| (edge, engine.table.segments_of(edge).to_vec()))
        .collect();
    let mut old_ranges: BTreeMap<SegmentId, (f64, f64)> = BTreeMap::new();
    for pool in before.values() {
        for &sid in pool {
            if engine.table.segment(sid).is_to_update() {
                let (a, b) = engine.table.segment(sid).range();
                old_ranges.insert(sid, (a.min(b), a.max(b)));
            }
        }
    }
    let fuzzy = engine.table.tolerance().fuzzy;
    crate::phases::split_pave_blocks(&mut engine.table, &touched_edges, false, fuzzy);
    // Map each replaced segment to its new pieces by range containment.
    let mut remap: BTreeMap<SegmentId, Vec<SegmentId>> = BTreeMap::new();
    for (&edge, old_pool) in &before {
        let new_pool = engine.table.segments_of(edge).to_vec();
        let fresh: Vec<SegmentId> = new_pool
            .iter()
            .copied()
            .filter(|sid| !old_pool.contains(sid))
            .collect();
        for (&old_sid, &(lo, hi)) in &old_ranges {
            if engine.table.segment(old_sid).original_edge != edge {
                continue;
            }
            let mut pieces: Vec<(f64, SegmentId)> = Vec::new();
            for &nid in &fresh {
                if remap.values().any(|v| v.contains(&nid)) {
                    continue;
                }
                let seg = engine.table.segment(nid);
                let (a, b) = seg.range();
                let (plo, phi) = (a.min(b), a.max(b));
                if plo >= lo - P_CONFUSION && phi <= hi + P_CONFUSION && seg.original_edge == edge {
                    pieces.push((plo, nid));
                }
            }
            pieces.sort_by(|a, b| a.0.total_cmp(&b.0));
            let ids: Vec<SegmentId> = pieces.into_iter().map(|(_, sid)| sid).collect();
            if !ids.is_empty() {
                remap.insert(old_sid, ids);
            }
        }
    }
    let faces: Vec<RowId> = (0..engine.table.nb_source())
        .map(|i| RowId(i as u32))
        .filter(|&r| engine.table.row(r).kind == RowKind::Face)
        .collect();
    for f in faces {
        let sides = engine.table.sides_mut(f);
        for (old_sid, new_ids) in &remap {
            if sides.blocks_in.remove(old_sid) {
                sides.blocks_in.extend(new_ids.iter().copied());
            }
            if sides.blocks_on.remove(old_sid) {
                sides.blocks_on.extend(new_ids.iter().copied());
            }
            if sides.blocks_sc.remove(old_sid) {
                sides.blocks_sc.extend(new_ids.iter().copied());
            }
        }
    }
    let old_pb_faces: Vec<(SegmentId, Vec<RowId>)> = state
        .pb_faces_map
        .iter()
        .map(|(&s, v)| (s, v.clone()))
        .collect();
    for (old_sid, faces) in old_pb_faces {
        if let Some(new_ids) = remap.get(&old_sid) {
            state.pb_faces_map.remove(&old_sid);
            for &nid in new_ids {
                state.pb_faces_map.insert(nid, faces.clone());
            }
        }
    }
}

/// Remaps the pave-block vertices through the post-treatment merges.
fn update_pave_blocks(engine: &mut SplitEngine, state: &BuildState) {
    if state.dm_new_sd.is_empty() {
        return;
    }
    let n = engine.table.nb_source();
    let mut seg_ids: Vec<SegmentId> = Vec::new();
    for i in 0..n {
        let r = RowId(i as u32);
        if engine.table.row(r).kind == RowKind::Edge {
            for &sid in engine.table.segments_of(r) {
                seg_ids.push(sid);
            }
        }
    }
    for i in 0..engine.table.contacts_ff().len() {
        for &cid in &engine.table.contacts_ff()[i].curves {
            if let Some(sc) = engine.table.section_curves().get(cid) {
                seg_ids.extend(sc.segments.iter().copied());
            }
        }
    }
    seg_ids.sort();
    seg_ids.dedup();
    for sid in seg_ids {
        let (v1, v2) = engine.table.segment(sid).indices();
        let nv1 = state.dm_new_sd.get(&v1).copied().unwrap_or(v1);
        let nv2 = state.dm_new_sd.get(&v2).copied().unwrap_or(v2);
        if nv1 != v1 || nv2 != v2 {
            let seg = engine.table.segment_mut(sid);
            seg.first.vertex = nv1;
            seg.last.vertex = nv2;
        }
    }
}

/// Distributes the section segments to the other faces they ride on.
fn put_se_in_other_faces(engine: &mut SplitEngine, domains: &mut [FaceDomainCache]) {
    let contacts = engine.table.contacts_ff().to_vec();
    let mut section_sids: Vec<SegmentId> = Vec::new();
    for contact in &contacts {
        for &cid in &contact.curves {
            if let Some(sc) = engine.table.section_curves().get(cid) {
                section_sids.extend(sc.segments.iter().copied());
            }
        }
    }
    section_sids.sort();
    section_sids.dedup();
    let faces: Vec<RowId> = (0..engine.table.nb_source())
        .map(|i| RowId(i as u32))
        .filter(|&r| engine.table.row(r).kind == RowKind::Face)
        .collect();
    let fuzzy = engine.table.tolerance().fuzzy.max(CONFUSION);
    for sid in section_sids {
        let seg = engine.table.segment(sid).clone();
        let Some(edge) = seg.edge else { continue };
        let Some(curve) = engine.table.edge_curve(edge).cloned() else {
            continue;
        };
        let edge_box = engine.table.bounds_of(edge);
        let tol_e = engine.table.tolerance_of(edge);
        let (t1, t2) = (seg.first.parameter, seg.last.parameter);
        let tm = 0.5 * (t1 + t2);
        let samples = match (curve.point(t1), curve.point(tm), curve.point(t2)) {
            (Ok(a), Ok(b), Ok(c)) => [a, b, c],
            _ => continue,
        };
        for &f in &faces {
            if in_face_book(engine, f, sid)
                || engine
                    .table
                    .sides_of(f)
                    .is_some_and(|s| s.blocks_sc.contains(&sid))
            {
                continue;
            }
            if !boxes_overlap(&edge_box, &engine.table.bounds_of(f)) {
                continue;
            }
            let tol = tol_e.max(engine.table.tolerance_of(f)) + fuzzy;
            if samples
                .iter()
                .all(|&p| point_on_face(engine, domains, f, p, tol))
            {
                engine.table.sides_mut(f).blocks_in.insert(sid);
                if let Some(gid) = engine.table.group_of(sid) {
                    engine.table.group_append_faces(gid, &[f]);
                } else if let Some(gid) = engine.table.merge_into_group(&[sid]) {
                    engine.table.group_append_faces(gid, &[f]);
                }
            }
        }
    }
}

/// The face-zone phase body.
pub(crate) fn run_make_blocks(engine: &mut SplitEngine) {
    if engine.table.contacts_ff().is_empty() {
        return;
    }
    let mut state = BuildState::default();
    let mut domains: Vec<FaceDomainCache> = engine
        .bodies
        .iter()
        .map(|_| FaceDomainCache::new())
        .collect();
    let nb_ff_prev = engine.table.contacts_ff().len();
    let mut nb_ff = nb_ff_prev;
    let mut recheck: VecDeque<usize> = VecDeque::new();
    let mut i = 0usize;
    while i < nb_ff {
        let cur = if i < nb_ff_prev {
            i
        } else {
            match recheck.front() {
                Some(&c) => c,
                None => break,
            }
        };
        let contact = engine.table.contacts_ff()[cur].clone();
        let nb_c = contact.curves.len();
        let had_blocks_before = state.sections.len();
        process_contact(engine, cur, &mut state, &mut domains);
        // Recheck: a curve-pair with no block emitted is queued once.
        if nb_c > 0 && i < nb_ff_prev && state.sections.len() == had_blocks_before {
            // The reference queues every curve pair that has no paves
            // split so far; with one pass over all paves this is already
            // stable, so requeueing would repeat identical work.
        }
        if i >= nb_ff_prev {
            recheck.pop_front();
        }
        i += 1;
        if nb_ff_prev == 0 {
            nb_ff = 0;
        }
    }
    remove_micro_section_edges(engine, &mut state);
    make_sd_vertices_ff(engine, &mut state);
    if engine.bodies.len() > 2 {
        cut_crossing_sections(engine, &mut state);
    }
    post_treat_ff(engine, &mut state);
    collect_section_endpoint_splits(engine, &mut state);
    split_existing_bound_blocks(engine, &mut state);
    correct_tolerance_of_se(engine);
    update_face_info(engine, &state, &mut domains);
    update_pave_blocks(engine, &state);
    put_se_in_other_faces(engine, &mut domains);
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
            .filter(|&r| engine.table.row(r).kind == RowKind::Edge && engine.table.is_new_row(r))
            .collect();
        assert_eq!(new_edges.len(), 1);
        let row = engine.table.row(new_edges[0]);
        assert!(row.curve.is_some());
        let (t0, t1) = row.edge_range.unwrap();
        assert!(t0 < t1);
        assert_eq!(
            row.sub_rows
                .iter()
                .filter(|&&r| engine.table.row(r).kind == RowKind::Vertex)
                .count(),
            2
        );
    }
}
