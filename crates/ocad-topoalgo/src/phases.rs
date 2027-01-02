//! The phase bodies of the intersection stage (tech-selection §27.3).
//!
//! Slice 2 lands `phase_vv`, `phase_ve`, and `phase_ee` plus the
//! machinery they share: the shrunk-data fill at the phase heads, the
//! segment split pass, the VE intersection pass, and the vertex fusion.
//! The semantics follow the reference phase implementations; the specs
//! in §27 are the input and the sources the cross-check (rule 6
//! provenance lives there). `Prepare` stays a counts-blind stub until
//! the pcurve carrier lands (slice 5); later phases remain stubs.
//!
//! The edge/edge geometry core is the closed form the spec prescribes
//! for the analytic subset (line/line, line/circle, circle/circle);
//! the reference reaches the same decisions through its numerical
//! subdivision on these carriers, and the divergence is recorded in
//! §27.
//!
//! Kernel crate: pure computation (chapter 6, rule 4).

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Point3, Vector3};
use ocad_brep::Curve3;
use ocad_geom::{Circle3, Line3};
use ocad_kernel::fast_path::{self, PathId};

use crate::ledger::{
    ContactEe, ContactVe, ContactVf, ContactVv, EdgeCut, GroupId, RowId, RowKind, SegmentId,
    SplitTable, curve_extent_box,
};
use crate::pairscan;
use crate::shrink::{self, ShrunkRange};

/// The real-space confusion floor the phase decisions ride on.
const CONFUSION: f64 = shrink::CONFUSION;
/// The parametric confusion floor.
const P_CONFUSION: f64 = shrink::P_CONFUSION;
/// The angular equality bound (the reference's angular precision).
const ANGULAR: f64 = 1.0e-12;
/// The intersection precision (the reference's point-touch bound).
const INTERSECTION: f64 = 1.0e-9;

/// Point distance.
fn pdist(a: Point3<f64>, b: Point3<f64>) -> f64 {
    (a - b).norm()
}

/// Squared point distance.
fn pdist_sq(a: Point3<f64>, b: Point3<f64>) -> f64 {
    (a - b).norm_squared()
}

/// Point onto vector projection.
fn pdot(p: Point3<f64>, v: Vector3<f64>) -> f64 {
    p.coords.dot(&v)
}

/// Dispatches one phase body. Unlanded phases answer as no-ops; the
/// skeleton never fabricates results (§27.7).
pub(crate) fn run_phase(engine: &mut crate::engine::SplitEngine, phase: crate::engine::Phase) {
    let table = &mut engine.table;
    match phase {
        crate::engine::Phase::Prepare => crate::pcurves::run_prepare(engine),
        crate::engine::Phase::Vv => phase_vv(table),
        crate::engine::Phase::Ve => phase_ve(table),
        crate::engine::Phase::Ee => phase_ee(table),
        crate::engine::Phase::Vf => phase_vf(engine),
        crate::engine::Phase::Ef => phase_ef(engine),
        crate::engine::Phase::RepeatIntersection => phase_repeat_intersection(engine),
        crate::engine::Phase::ForceEe => phase_force_ee(engine),
        crate::engine::Phase::ForceEf => phase_force_ef(engine),
        crate::engine::Phase::Ff => crate::ff::run_ff(engine),
        crate::engine::Phase::MakeSplitEdges => phase_make_split_edges(engine),
        crate::engine::Phase::MakeBlocks => crate::make_blocks::run_make_blocks(engine),
        crate::engine::Phase::MakePcurves => crate::pcurves::run_make_pcurves(engine),
        crate::engine::Phase::ProcessDe => crate::process_de::run_process_de(engine),
        _ => {}
    }
}

// ---------------------------------------------------------------------------
// Coincidence primitives
// ---------------------------------------------------------------------------

/// Whether two vertex spheres interfere: distance within the tolerance sum
/// plus the confusion floor (the vertex/vertex test).
fn compute_vv(p1: Point3<f64>, tol1: f64, p2: Point3<f64>, tol2: f64, fuzzy: f64) -> bool {
    let sum = tol1 + tol2 + fuzzy.max(CONFUSION);
    pdist(p1, p2) <= sum
}

/// The bounded projection of a point onto an edge curve: `(parameter,
/// distance)` of the lowest-distance projection inside the curve's range
/// (endpoints included). `None` when the evaluation fails.
fn project_on_curve(curve: &Curve3, range: (f64, f64), p: Point3<f64>) -> Option<(f64, f64)> {
    match curve {
        Curve3::Line(line) => {
            // The bounded projection of a line parameter clamps to the
            // window ends.
            let d = line.derivative();
            let t = (p - line.origin()).dot(&d).clamp(range.0, range.1);
            let q = line.point(t);
            Some((t, pdist(q, p)))
        }
        Curve3::Circle(circle) => {
            let w = p - circle.center();
            if w.norm_squared() < 1e-24 {
                // At the center every rim point ties; take the window end.
                let t = range.0;
                return Some((t, pdist(circle.point(t), p)));
            }
            let angle = (w.dot(&circle.y_dir())).atan2(w.dot(&circle.x_dir()));
            let mut best: Option<(f64, f64)> = None;
            for turn in crate::ledger::turns_into(angle, range) {
                let cand = angle + turn;
                let q = circle.point(cand);
                let dist = pdist(q, p);
                if best.is_none_or(|(_, d0)| dist < d0) {
                    best = Some((cand, dist));
                }
            }
            if best.is_some() {
                return best;
            }
            // Outside the arc: the projection lands on an endpoint.
            for t in [range.0, range.1] {
                let q = circle.point(t);
                let dist = pdist(q, p);
                if best.is_none_or(|(_, d0)| dist < d0) {
                    best = Some((t, dist));
                }
            }
            best
        }
        _ => {
            // Over the edge's own stretch: an ellipse arc may run past a full
            // turn, and a hyperbola has no finite domain to search.
            ocad_geom::project::curve_closest_point(curve, range, p).ok()
        }
    }
}

/// The vertex/edge test: `(parameter, distance, within tolerance)` for the
/// bounded projection of the vertex point; the tolerance arm is
/// `tolV + tolE + floor`.
fn compute_ve(
    curve: &Curve3,
    range: (f64, f64),
    edge_tol: f64,
    p: Point3<f64>,
    tol_v: f64,
    fuzzy: f64,
) -> Option<(f64, f64, bool)> {
    let (t, dist) = project_on_curve(curve, range, p)?;
    let limit = tol_v + edge_tol + fuzzy.max(CONFUSION);
    let within = dist <= limit;
    Some((t, dist, within))
}

/// The parameter window a crossing vertex covers on each edge, from the
/// meeting angle (the reference's intersection-range rule).
fn compute_int_range(tol_own: f64, tol_other: f64, angle: f64) -> f64 {
    let half_pi = std::f64::consts::FRAC_PI_2;
    if (half_pi - angle).abs() < ANGULAR {
        return tol_other;
    }
    let angle = if angle > half_pi {
        std::f64::consts::PI - angle
    } else {
        angle
    };
    let a1 = tol_own * (half_pi - angle).tan();
    let a2 = tol_other / angle.sin();
    a1 + a2
}

/// The crossing window capped at the merge scale: the closed form's
/// window grows unbounded at tangential meetings, where the reference's
/// numerical merge keeps a resolution-scale span; the cap preserves the
/// endpoint tolerance arms' behavior (recorded in §27).
fn capped_window(dt: f64, curve: &Curve3, tol: f64) -> f64 {
    let cap = 20.0 * shrink::curve_resolution(curve, tol);
    dt.min(cap)
}

/// Maps a principal angle into the circle's parameter window by whole
/// turns; `None` when the angle misses the arc.
fn angle_into_range(angle: f64, range: (f64, f64)) -> Option<f64> {
    const RANGE_EPS: f64 = 1.0e-9;
    crate::ledger::turns_into(angle, (range.0 - RANGE_EPS, range.1 + RANGE_EPS))
        .next()
        .map(|turn| (angle + turn).clamp(range.0, range.1))
}

// ---------------------------------------------------------------------------
// Vertex fusion
// ---------------------------------------------------------------------------

/// The fused point and tolerance of coincident vertex spheres (the
/// reference's bounding-vertex rule): a containing sphere wins wholesale,
/// two separate spheres take the minimal enclosing one, larger sets take
/// the sorted mean with the covering radius.
fn bounding_vertex(members: &[(Point3<f64>, f64)]) -> (Point3<f64>, f64) {
    if members.len() == 1 {
        return members[0];
    }
    if members.len() == 2 {
        let (pa, ra) = members[0];
        let (pb, rb) = members[1];
        let (p_big, r_big, p_small, r_small) = if ra >= rb {
            (pa, ra, pb, rb)
        } else {
            (pb, rb, pa, ra)
        };
        let d = pdist(p_big, p_small);
        let dr = r_big - r_small;
        if d <= dr || d < f64::EPSILON {
            return (p_big, r_big);
        }
        let vd = p_small - p_big;
        let center = p_big + vd * (0.5 - dr / d * 0.5);
        return (center, 0.5 * (r_big + r_small + d));
    }
    // Sorted mean for order-stable summation; the tolerance covers every
    // member sphere.
    let mut pts: Vec<(Point3<f64>, f64)> = members.to_vec();
    pts.sort_by(|a, b| {
        (a.0.x, a.0.y, a.0.z)
            .partial_cmp(&(b.0.x, b.0.y, b.0.z))
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    let mut sum = Vector3::zeros();
    for (p, _) in &pts {
        sum += p.coords;
    }
    let mean = Point3::from(sum / pts.len() as f64);
    let mut tol = 0.0f64;
    for (p, r) in &pts {
        tol = tol.max(pdist(mean, *p) + r);
    }
    (mean, tol)
}

/// Fuses one component of coincident vertices into a same-surface target:
/// an existing target row survives and moves, a fresh component appends
/// one row. With `add_interfs`, the pair records and interferences land
/// as well (the vertex/vertex phase keeps them off; the forced paths
/// switch them on).
pub(crate) fn make_sd_vertices(
    table: &mut SplitTable,
    members: &[RowId],
    add_interfs: bool,
) -> RowId {
    if members.is_empty() {
        return RowId(u32::MAX);
    }
    // The fused shape: the first member carrying a same-surface target
    // selects that row (it survives and absorbs); every later member with
    // a target contributes the target's sphere as well, and every member
    // contributes its own sphere.
    let mut target: Option<RowId> = None;
    let mut shapes: Vec<(Point3<f64>, f64)> = Vec::new();
    for &m in members {
        let sd = table.resolve_same_surface(m);
        if sd != m {
            match target {
                None => target = Some(sd),
                Some(_) => {
                    shapes.push((table.vertex_point(sd), table.tolerance_of(sd)));
                }
            }
        }
        shapes.push((table.vertex_point(m), table.tolerance_of(m)));
    }
    let fused = bounding_vertex(&shapes);
    let new_row = match target {
        Some(row) => {
            table.set_vertex_point(row, fused.0, fused.1);
            row
        }
        None => table.push_vertex(fused.0, fused.1),
    };
    for &m in members {
        table.add_same_surface(m, new_row);
    }
    if add_interfs {
        for (i, &a) in members.iter().enumerate() {
            for &b in members.iter().skip(i + 1) {
                if table.add_interference(a, b) {
                    table.contacts_vv_mut().push(ContactVv {
                        v1: a,
                        v2: b,
                        new_vertex: Some(new_row),
                    });
                }
            }
        }
    }
    new_row
}

/// The vertex update of the reference's destructive mode: resolve the
/// same-surface chain and grow that row in place; no new row is appended
/// here. A grown vertex marks the argument row in the increased set (the
/// repeat-intersection trigger, §27.5). Answers the row the consumers
/// must reference.
fn update_vertex(table: &mut SplitTable, row: RowId, new_tolerance: f64) -> RowId {
    let target = table.resolve_same_surface(row);
    if table.grow_vertex_tolerance(target, new_tolerance) {
        table.mark_increased(row);
    }
    target
}

/// The common-block tolerance (the reference's ComputeToleranceOfCB,
/// §27.5): the representative original edge's tolerance grown by the
/// largest sampled distance, over the representative block's 11 interior
/// samples, to each member edge's curve and each shared face's surface.
fn compute_tolerance_of_cb<F>(table: &SplitTable, gid: GroupId, face_surface: &F) -> f64
where
    F: Fn(RowId) -> Option<ocad_brep::Surface>,
{
    let group = table.group(gid);
    let Some(rep) = group.representative() else {
        return 0.0;
    };
    let rep_edge = table.segment(rep).original_edge;
    let mut tol_max = table.tolerance_of(rep_edge);
    let members = group.members().to_vec();
    let faces = group.faces.clone();
    if members.len() < 2 && faces.is_empty() {
        return tol_max;
    }
    let Some(rep_curve) = table.edge_curve(rep_edge).cloned() else {
        return tol_max;
    };
    let (t1, t2) = table.segment(rep).range();
    let samples: Vec<f64> = (1..=11)
        .map(|i| t1 + (t2 - t1) * (i as f64) / 12.0)
        .collect();
    let points: Vec<Point3<f64>> = samples
        .iter()
        .filter_map(|&t| rep_curve.point(t).ok())
        .collect();
    if members.len() > 1 {
        for &m in &members {
            if m == rep {
                continue;
            }
            let edge = table.segment(m).original_edge;
            let tol = table.tolerance_of(edge);
            let Some(curve) = table.edge_curve(edge) else {
                continue;
            };
            let range = table.row(edge).edge_range.unwrap_or((0.0, 0.0));
            for &p in &points {
                if let Ok((_, dist)) = ocad_geom::project::curve_closest_point(curve, range, p) {
                    tol_max = tol_max.max(tol + dist);
                }
            }
        }
    }
    for &f in &faces {
        let tol = table.tolerance_of(f);
        let Some(surface) = face_surface(f) else {
            continue;
        };
        for &p in &points {
            let Ok((u, v)) = crate::domain::surface_to_uv(&surface, p) else {
                continue;
            };
            let Ok(foot) = crate::domain::uv_to_surface_point(&surface, u, v) else {
                continue;
            };
            tol_max = tol_max.max(tol + pdist(foot, p));
        }
    }
    tol_max
}

/// Recomputes every live group's tolerance (the reference's
/// PerformCommonBlocks tail after adding members and shared faces).
fn recompute_group_tolerances(engine: &mut crate::engine::SplitEngine) {
    let mut updates: Vec<(GroupId, f64)> = Vec::new();
    {
        let table = &engine.table;
        let bodies = &engine.bodies;
        for g in 0..table.group_count() {
            let gid = GroupId(g as u32);
            if table.group(gid).representative().is_none() {
                continue;
            }
            let tol = compute_tolerance_of_cb(table, gid, &|f| {
                let row = table.row(f);
                bodies
                    .get(row.operand as usize)?
                    .face(ocad_topo::FaceId(row.source))
                    .ok()
                    .map(|g| g.surface.clone())
            });
            updates.push((gid, tol));
        }
    }
    for (gid, tol) in updates {
        engine.table.set_group_tolerance(gid, tol);
    }
}

/// Grows the endpoint vertices of every common group whose tolerance is
/// positive to the group tolerance (the reference's UpdateVerticesOfCB).
fn update_vertices_of_cb(table: &mut SplitTable) {
    let count = table.group_count();
    for gid in 0..count {
        let group = table.group(crate::ledger::GroupId(gid as u32));
        let tol = group.tolerance;
        if tol <= 0.0 {
            continue;
        }
        let Some(rep) = group.representative() else {
            continue;
        };
        let (v1, v2) = table.segment(rep).indices();
        update_vertex(table, v1, tol);
        if v2 != v1 {
            update_vertex(table, v2, tol);
        }
    }
}

// ---------------------------------------------------------------------------
// Shrunk data
// ---------------------------------------------------------------------------

/// Fills the shrunk data of every edge in the pair list (the phase-head
/// pass): pools initialize lazily on first touch, and each segment
/// without valid data gets its window computed and analyzed.
pub(crate) fn fill_shrunk_data(table: &mut SplitTable, pairs: &[(RowId, RowId)], fuzzy: f64) {
    let mut fence = BTreeSet::new();
    let mut edges = Vec::new();
    for &(a, b) in pairs {
        for &r in [&a, &b] {
            if table.row(r).kind != RowKind::Edge {
                continue;
            }
            if fence.insert(r) {
                edges.push(r);
            }
        }
    }
    for edge in edges {
        if table.row(edge).flag.is_some() {
            continue;
        }
        table.init_segments(edge);
        let segs = table.segments_of(edge).to_vec();
        for sid in segs {
            let has = table.segment(sid).has_shrunk_data();
            let valid = has && valid_shrunk_data(table, sid);
            if has && valid {
                continue;
            }
            let sr = compute_shrunk_range(table, sid);
            analyze_shrunk_data(table, sid, &sr);
        }
    }
    let _ = fuzzy;
}

/// The shrunk range of one segment against its original edge.
fn compute_shrunk_range(table: &SplitTable, sid: SegmentId) -> ShrunkRange {
    let seg = table.segment(sid);
    let edge = seg.original_edge;
    let Some(curve) = table.edge_curve(edge) else {
        return ShrunkRange {
            ts1: 0.0,
            ts2: 0.0,
            bounds: None,
            splittable: false,
        };
    };
    let curve = curve.clone();
    let tol_e = table.tolerance_of(edge);
    let (v1, v2) = seg.indices();
    let first = shrink::End {
        parameter: seg.first.parameter,
        point: table.vertex_point(v1),
        tolerance: table.tolerance_of(v1),
    };
    let last = shrink::End {
        parameter: seg.last.parameter,
        point: table.vertex_point(v2),
        tolerance: table.tolerance_of(v2),
    };
    shrink::perform(&curve, tol_e, &first, &last)
}

/// The validity margin check on stored shrunk data.
fn valid_shrunk_data(table: &SplitTable, sid: SegmentId) -> bool {
    let seg = table.segment(sid);
    let Some(curve) = table.edge_curve(seg.original_edge) else {
        return false;
    };
    let tol_e = table.tolerance_of(seg.original_edge);
    let (v1, v2) = seg.indices();
    let first = shrink::End {
        parameter: seg.first.parameter,
        point: table.vertex_point(v1),
        tolerance: table.tolerance_of(v1),
    };
    let last = shrink::End {
        parameter: seg.last.parameter,
        point: table.vertex_point(v2),
        tolerance: table.tolerance_of(v2),
    };
    shrink::is_valid_shrunk_data(curve, &first, &last, seg.ts1, seg.ts2, tol_e)
}

/// Records the computed shrunk data (the analyze step): a failed window
/// leaves the segment without data, so intersection windows fall back to
/// the full range and the segment stays in place (§27.4).
fn analyze_shrunk_data(table: &mut SplitTable, sid: SegmentId, sr: &ShrunkRange) {
    let seg = table.segment_mut(sid);
    if sr.done() {
        seg.set_shrunk_data(sr.ts1, sr.ts2, sr.bounds, sr.splittable);
    } else {
        let (t1, t2) = seg.range();
        seg.set_shrunk_data(t1, t2, None, false);
    }
}

// ---------------------------------------------------------------------------
// Segment split pass
// ---------------------------------------------------------------------------

/// Whether two pieces of one group cover the same stretch: the same ends,
/// and not the two ways round a closed curve.
fn pieces_coincide(table: &SplitTable, a: SegmentId, b: SegmentId) -> bool {
    let (a, b) = (table.segment(a), table.segment(b));
    let (a1, a2) = a.indices();
    let (b1, b2) = b.indices();
    if (a1, a2) != (b1, b2) && (a1, a2) != (b2, b1) {
        return false;
    }
    let (Some(curve_a), Some(curve_b)) = (
        table.edge_curve(a.original_edge),
        table.edge_curve(b.original_edge),
    ) else {
        return false;
    };
    let ((start, end), (from, to)) = (a.range(), b.range());
    let Ok(middle) = curve_a.point(0.5 * (start + end)) else {
        return false;
    };
    let reach = [a1, a2]
        .map(|v| table.tolerance_of(v))
        .into_iter()
        .fold(CONFUSION, f64::max)
        + table.tolerance_of(a.original_edge)
        + table.tolerance_of(b.original_edge);
    project_on_curve(curve_b, (from.min(to), from.max(to)), middle)
        .is_some_and(|(_, distance)| distance <= reach)
}

/// Splits the pending cuts of every modified edge's segments: each pending
/// segment replaces itself with its full window's consecutive pieces, each
/// piece gets its shrunk data, and pieces without a valid range fuse
/// their endpoint vertices (which re-initializes their edges' pools).
pub(crate) fn split_pave_blocks(
    table: &mut SplitTable,
    edges: &BTreeSet<RowId>,
    add_interfs: bool,
    _fuzzy: f64,
) {
    let mut unify_fence: BTreeSet<(u32, u32)> = BTreeSet::new();
    let mut vertices_to_init: BTreeSet<RowId> = BTreeSet::new();
    let mut regroup: BTreeMap<crate::ledger::GroupId, (Vec<SegmentId>, Vec<SegmentId>)> =
        BTreeMap::new();
    for &edge in edges {
        let segs = table.segments_of(edge).to_vec();
        // The survivors keep their places; each pending segment's valid
        // pieces take its slot in order (the reference's list rewrite).
        let mut new_pool: Vec<SegmentId> = Vec::new();
        for sid in segs {
            if !table.segment(sid).is_to_update() {
                new_pool.push(sid);
                continue;
            }
            let group = table.group_of(sid);
            if let Some(gid) = group {
                regroup.entry(gid).or_default().0.push(sid);
            }
            let mut scratch: Vec<crate::ledger::EdgeSegment> = Vec::new();
            let _ = table.segment_mut(sid).update(&mut scratch, true);
            let new_ids = table.extend_segments(scratch);
            for &nid in &new_ids {
                // Same-surface rewrite of the piece's endpoints, then its
                // own shrunk data.
                let (v1, v2) = table.segment(nid).indices();
                let r1 = table.resolve_same_surface(v1);
                let r2 = table.resolve_same_surface(v2);
                {
                    let seg = table.segment_mut(nid);
                    seg.first.vertex = r1;
                    seg.last.vertex = r2;
                }
                let sr = compute_shrunk_range(table, nid);
                analyze_shrunk_data(table, nid, &sr);
                // Valid-range arm: pieces that cannot split fuse their
                // endpoint vertices and drop out of the pool.
                let seg = table.segment(nid);
                let has = seg.has_shrunk_data();
                let check_dist = has && !seg.splittable;
                let (v1, v2) = seg.indices();
                if v1 == v2 {
                    continue;
                }
                let mut valid = has;
                if check_dist
                    && compute_vv(
                        table.vertex_point(v1),
                        table.tolerance_of(v1),
                        table.vertex_point(v2),
                        table.tolerance_of(v2),
                        _fuzzy,
                    )
                {
                    valid = false;
                }
                if !valid {
                    let key = if v1.0 <= v2.0 {
                        (v1.0, v2.0)
                    } else {
                        (v2.0, v1.0)
                    };
                    if unify_fence.insert(key) {
                        make_sd_vertices(table, &[v1, v2], add_interfs);
                        vertices_to_init.insert(v1);
                        vertices_to_init.insert(v2);
                    }
                    continue;
                }
                if let Some(gid) = group {
                    regroup.entry(gid).or_default().1.push(nid);
                }
                new_pool.push(nid);
            }
        }
        table.pool_replace(edge, new_pool);
    }
    // The pieces along a group are not one another's match: each stretch gets
    // a group of its own, on the same faces.
    for (gid, (split, pieces)) in regroup {
        let faces = table.group(gid).faces.clone();
        let tolerance = table.group(gid).tolerance;
        table.remove_group_members(gid, &split);
        let mut stretches: Vec<Vec<SegmentId>> = Vec::new();
        for piece in pieces {
            match stretches
                .iter_mut()
                .find(|stretch| pieces_coincide(table, stretch[0], piece))
            {
                Some(stretch) => stretch.push(piece),
                None => stretches.push(vec![piece]),
            }
        }
        for stretch in stretches {
            let mut group = None;
            for piece in stretch {
                group = Some(table.add_group_member(group, piece));
            }
            if let Some(group) = group {
                table.group_append_faces(group, &faces);
                table.set_group_tolerance(group, tolerance);
            }
        }
    }
    for v in vertices_to_init {
        for e in table.edges_of_vertex(v).to_vec() {
            table.init_segments(e);
        }
    }
}

// ---------------------------------------------------------------------------
// Shared VE intersection pass
// ---------------------------------------------------------------------------

/// The vertex/edge intersection pass over a segment-to-vertices map: per
/// edge, the fenced projections append cuts to the containing segments;
/// with `add_interfs`, vertex/edge contacts and interference pairs land.
/// Answers the modified edges.
fn intersect_ve(
    table: &mut SplitTable,
    targets: &BTreeMap<SegmentId, Vec<RowId>>,
    add_interfs: bool,
    fuzzy: f64,
) -> BTreeSet<RowId> {
    let mut modified = BTreeSet::new();
    // Per-edge vertex groups (the reference groups by the edge's first
    // segment, which folds to the edge itself).
    let mut by_edge: BTreeMap<RowId, Vec<RowId>> = BTreeMap::new();
    for (seg, rows) in targets {
        let edge = table.segment(*seg).original_edge;
        by_edge
            .entry(edge)
            .or_default()
            .extend(rows.iter().copied());
    }
    for (edge, rows) in by_edge {
        let Some(curve) = table.edge_curve(edge) else {
            continue;
        };
        let curve = curve.clone();
        let range = table.row(edge).edge_range.unwrap_or((0.0, 0.0));
        let tol_e = table.tolerance_of(edge);
        // Fence: every vertex row already cutting this edge.
        let mut cut_fence: BTreeSet<u32> = BTreeSet::new();
        for &sid in table.segments_of(edge) {
            let seg = table.segment(sid);
            cut_fence.insert(seg.first.vertex.0);
            cut_fence.insert(seg.last.vertex.0);
        }
        let mut pair_fence: BTreeSet<(u32, u32)> = BTreeSet::new();
        for row in rows {
            let sd = table.resolve_same_surface(row);
            if cut_fence.contains(&sd.0) {
                continue;
            }
            if !pair_fence.insert((sd.0, edge.0)) {
                continue;
            }
            let Some((t, dist, within)) = compute_ve(
                &curve,
                range,
                tol_e,
                table.vertex_point(sd),
                table.tolerance_of(sd),
                fuzzy,
            ) else {
                continue;
            };
            if !within {
                continue;
            }
            let nvx = update_vertex(table, sd, dist + tol_e);
            // Land the cut on the segment strictly containing t.
            let mut landed = false;
            for &sid in table.segments_of(edge) {
                let seg = table.segment(sid);
                let (t1, t2) = seg.range();
                if t > t1 && t < t2 {
                    table.segment_mut(sid).append_extra_cut(EdgeCut {
                        vertex: nvx,
                        parameter: t,
                    });
                    landed = true;
                    break;
                }
            }
            if !landed {
                continue;
            }
            modified.insert(edge);
            if add_interfs {
                let is_new = table.is_new_row(nvx);
                table.contacts_ve_mut().push(ContactVe {
                    vertex: row,
                    edge,
                    parameter: t,
                    new_vertex: if is_new { Some(nvx) } else { None },
                });
                table.add_interference(row, edge);
            }
        }
    }
    modified
}

/// The forced vertex/edge pass (the arm that turns endpoint-side edge/edge
/// crossings into cuts): answers whether the vertex counts as existing on
/// the other edge. More permissive than the plain test: an over-tolerance
/// projection still counts (the forced arm records it).
fn force_interf_ve(
    table: &mut SplitTable,
    row: RowId,
    sid: SegmentId,
    modified: &mut BTreeSet<RowId>,
    fuzzy: f64,
) -> bool {
    let edge = table.segment(sid).original_edge;
    if table.row(edge).sub_rows.contains(&row) {
        return true;
    }
    if table.has_interference(row, edge) {
        return true;
    }
    if table.interfered_shape_subshapes(row, edge) {
        return true;
    }
    let (first_vertex, last_vertex) = {
        let seg = table.segment(sid);
        (seg.first.vertex, seg.last.vertex)
    };
    if first_vertex == row || last_vertex == row {
        return true;
    }
    let sd = table.resolve_same_surface(row);
    let Some(curve) = table.edge_curve(edge) else {
        return false;
    };
    let curve = curve.clone();
    let range = table.row(edge).edge_range.unwrap_or((0.0, 0.0));
    let tol_e = table.tolerance_of(edge);
    let Some((t, dist, _)) = compute_ve(
        &curve,
        range,
        tol_e,
        table.vertex_point(sd),
        table.tolerance_of(sd),
        fuzzy,
    ) else {
        return false;
    };
    let nvx = update_vertex(table, row, dist + tol_e);
    let is_new = table.is_new_row(nvx);
    table.contacts_ve_mut().push(ContactVe {
        vertex: row,
        edge,
        parameter: t,
        new_vertex: if is_new { Some(nvx) } else { None },
    });
    table.add_interference(row, edge);
    table.segment_mut(sid).append_extra_cut(EdgeCut {
        vertex: nvx,
        parameter: t,
    });
    modified.insert(edge);
    true
}

// ---------------------------------------------------------------------------
// Phase bodies
// ---------------------------------------------------------------------------

/// Vertex/vertex coincidence (§27.3): scan pairs, sphere tests on the
/// same-surface-resolved shapes, connected components, one fused row per
/// component (no contact records — the phase's fusion runs with records
/// off), and pool initialization for every vertex that acquired a target.
fn phase_vv(table: &mut SplitTable) {
    let pairs = pairscan::scan(table, RowKind::Vertex, RowKind::Vertex);
    vv_core(table, pairs);
}

/// The vertex/vertex core over an explicit pair list (the initial scan
/// and the repeat-intersection extra pairs share it).
fn vv_core(table: &mut SplitTable, pairs: Vec<(RowId, RowId)>) {
    let fuzzy = table.tolerance().fuzzy;
    let mut links: BTreeMap<u32, BTreeSet<u32>> = BTreeMap::new();
    let connect = |links: &mut BTreeMap<u32, BTreeSet<u32>>, a: RowId, b: RowId| {
        links.entry(a.0).or_default().insert(b.0);
        links.entry(b.0).or_default().insert(a.0);
    };
    for (n1, n2) in pairs {
        if table.has_interference(n1, n2) {
            connect(&mut links, n1, n2);
            continue;
        }
        let s1 = table.resolve_same_surface(n1);
        let s2 = table.resolve_same_surface(n2);
        if compute_vv(
            table.vertex_point(s1),
            table.tolerance_of(s1),
            table.vertex_point(s2),
            table.tolerance_of(s2),
            fuzzy,
        ) {
            connect(&mut links, n1, n2);
        }
    }
    // Connected components, key order deterministic.
    let mut visited: BTreeSet<u32> = BTreeSet::new();
    for &k in links.keys() {
        if visited.contains(&k) {
            continue;
        }
        let mut members: Vec<RowId> = Vec::new();
        let mut queue = vec![k];
        while let Some(cur) = queue.pop() {
            if !visited.insert(cur) {
                continue;
            }
            members.push(RowId(cur));
            if let Some(nexts) = links.get(&cur) {
                for &n in nexts {
                    if !visited.contains(&n) {
                        queue.push(n);
                    }
                }
            }
        }
        members.sort_by_key(|r| r.0);
        // The phase's fusion records the pairs (the reference's default
        // add-interference arm).
        make_sd_vertices(table, &members, true);
    }
    // Every vertex that acquired a same-surface target re-initializes its
    // edges' pools.
    let mut with_sd = Vec::new();
    for i in 0..table.nb_rows() {
        let row = RowId(i as u32);
        if table.has_same_surface(row).is_some() {
            with_sd.push(row);
        }
    }
    for row in with_sd {
        for e in table.edges_of_vertex(row).to_vec() {
            table.init_segments(e);
        }
    }
}

/// Vertex/edge (§27.3): the phase-head shrunk fill, the fenced pair
/// grouping, the shared VE pass, and the split.
fn phase_ve(table: &mut SplitTable) {
    let pairs = pairscan::scan(table, RowKind::Vertex, RowKind::Edge);
    ve_core(table, pairs);
}

/// The vertex/edge core over an explicit pair list (the initial scan and
/// the repeat-intersection extra pairs share it).
fn ve_core(table: &mut SplitTable, pairs: Vec<(RowId, RowId)>) {
    let fuzzy = table.tolerance().fuzzy;
    fill_shrunk_data(table, &pairs, fuzzy);
    let mut by_edge: BTreeMap<RowId, Vec<RowId>> = BTreeMap::new();
    for (a, b) in pairs {
        // The scan emits sorted index pairs; the vertex leads by kind,
        // not necessarily by index.
        let (v, e) = if table.row(a).kind == RowKind::Vertex {
            (a, b)
        } else {
            (b, a)
        };
        if table.row(e).sub_rows.contains(&v) {
            continue;
        }
        if table.row(e).flag.is_some() {
            continue;
        }
        if table.has_interference(v, e) {
            continue;
        }
        if table.interfered_shape_subshapes(v, e) {
            continue;
        }
        let segs = table.segments_of(e);
        if segs.is_empty() || !table.segment(segs[0]).splittable {
            // A micro edge (or one without a splittable head segment) is
            // ignored.
            continue;
        }
        by_edge.entry(e).or_default().push(v);
    }
    let mut targets: BTreeMap<SegmentId, Vec<RowId>> = BTreeMap::new();
    for (e, rows) in by_edge {
        let first = table.segments_of(e)[0];
        targets.entry(first).or_default().extend(rows);
    }
    let modified = intersect_ve(table, &targets, true, fuzzy);
    split_pave_blocks(table, &modified, true, fuzzy);
}

/// Edge/edge (§27.3): the phase-head shrunk fill, the segment-pair
/// closed-form intersections with the endpoint tolerance arms, the
/// common blocks of the riding pairs, and the fused crossing vertices.
fn phase_ee(table: &mut SplitTable) {
    let fuzzy = table.tolerance().fuzzy;
    let pairs = pairscan::scan(table, RowKind::Edge, RowKind::Edge);
    fill_shrunk_data(table, &pairs, fuzzy);
    let mut cb_links: BTreeMap<SegmentId, BTreeSet<SegmentId>> = BTreeMap::new();
    let mut modified: BTreeSet<RowId> = BTreeSet::new();
    let mut cpbs: Vec<Cpb> = Vec::new();
    for (e1, e2) in pairs {
        if table.row(e1).flag.is_some() || table.row(e2).flag.is_some() {
            continue;
        }
        let segs1 = table.segments_of(e1).to_vec();
        let segs2 = table.segments_of(e2).to_vec();
        if segs1.is_empty() || segs2.is_empty() {
            continue;
        }
        for &s1 in &segs1 {
            let Some(win1) = segment_window(table, s1) else {
                continue;
            };
            for &s2 in &segs2 {
                let Some(win2) = segment_window(table, s2) else {
                    continue;
                };
                if !bounds_overlap(&win1.bounds, &win2.bounds) {
                    continue;
                }
                let parts = intersect_segments(table, s1, s2, fuzzy);
                for part in &parts {
                    match part.kind {
                        PrtKind::Ride => {
                            if parts.len() > 1 {
                                break;
                            }
                            if !same_bounds(table, s1, s2) {
                                continue;
                            }
                            let curve1 = table.edge_curve(e1).cloned();
                            let point = table.segment(s1).range();
                            let mid = 0.5 * (point.0 + point.1);
                            let p = curve1
                                .and_then(|c| c.point(mid).ok())
                                .unwrap_or(Point3::origin());
                            table.contacts_ee_mut().push(ContactEe {
                                e1,
                                e2,
                                point: p,
                                param1: 0.5 * part.r1.0 + 0.5 * part.r1.1,
                                param2: 0.5 * part.r2.0 + 0.5 * part.r2.1,
                                new_vertex: None,
                            });
                            table.add_interference(e1, e2);
                            cb_links.entry(s1).or_default().insert(s2);
                            cb_links.entry(s2).or_default().insert(s1);
                        }
                        PrtKind::Point => {
                            let contact_index = table.contacts_ee().len();
                            if !vertex_arm(
                                table,
                                s1,
                                s2,
                                e1,
                                e2,
                                part,
                                &mut modified,
                                &mut cpbs,
                                contact_index,
                                fuzzy,
                            ) {
                                continue;
                            }
                        }
                    }
                }
            }
        }
    }
    perform_common_blocks(table, &cb_links);
    update_vertices_of_cb(table);
    perform_new_vertices(table, &mut cpbs, fuzzy);
    for cpb in &cpbs {
        modified.remove(&table.segment(cpb.s1).original_edge);
        modified.remove(&table.segment(cpb.s2).original_edge);
    }
    if !modified.is_empty() {
        split_pave_blocks(table, &modified, false, fuzzy);
    }
}

// ---------------------------------------------------------------------------
// Vertex/face
// ---------------------------------------------------------------------------

/// The vertex/face test: `(u, v, distance)` of the vertex point's foot on
/// the face's surface when the foot sits inside the face's domain and the
/// distance stays within `tolV + tolF + floor` (the reference's
/// compute-VF rule; boundary feet are rejected by the IN-only domain
/// arm).
fn compute_vf(
    engine: &crate::engine::SplitEngine,
    face: RowId,
    point: Point3<f64>,
    tol_v: f64,
    tol_f: f64,
    fuzzy: f64,
) -> Option<(f64, f64, f64)> {
    let row = engine.table.row(face);
    let surface = engine
        .bodies
        .get(row.operand as usize)?
        .face(ocad_topo::FaceId(row.source))
        .ok()?
        .surface
        .clone();
    let (u, v) = crate::domain::surface_to_uv(&surface, point).ok()?;
    let foot = crate::domain::uv_to_surface_point(&surface, u, v).ok()?;
    let dist = pdist(foot, point);
    if dist > tol_v + tol_f + fuzzy.max(CONFUSION) {
        return None;
    }
    let inside = engine
        .point_in_domain_cached(face, u, v, &ocad_math::Tolerances::spike())
        .ok()?;
    if inside != crate::domain::DomainSide::Inside {
        return None;
    }
    Some((u, v, dist))
}

/// Vertex/face (§27.3): fenced pairs, the IN-only domain test, the
/// contacts per original vertex, the in-place tolerance growth, and the
/// face's IN-vertex bookkeeping. The EE-fused vertices then get their
/// forced pass against the faces (the reference's TreatVerticesEE).
fn phase_vf(engine: &mut crate::engine::SplitEngine) {
    let pairs = pairscan::scan(&engine.table, RowKind::Vertex, RowKind::Face);
    vf_core(engine, pairs);
}

/// The vertex/face core over an explicit pair list (the initial scan and
/// the repeat-intersection extra pairs share it).
fn vf_core(engine: &mut crate::engine::SplitEngine, pairs: Vec<(RowId, RowId)>) {
    let fuzzy = engine.table.tolerance().fuzzy;
    let mut targets: BTreeMap<RowId, Vec<RowId>> = BTreeMap::new();
    for (a, b) in pairs {
        let (v, f) = if engine.table.row(a).kind == RowKind::Vertex {
            (a, b)
        } else {
            (b, a)
        };
        if engine.table.row(f).sub_rows.contains(&v) {
            continue;
        }
        if engine.table.has_interference(v, f) {
            continue;
        }
        engine.table.sides_mut(f);
        if engine.table.interfered_shape_subshapes(v, f) {
            continue;
        }
        let sdv = engine.table.resolve_same_surface(v);
        targets.entry(f).or_default().push(v);
        let _ = sdv;
    }
    // Group by the same-surface vertex per face (the fence).
    let mut fenced: BTreeMap<(RowId, RowId), Vec<RowId>> = BTreeMap::new();
    for (f, rows) in &targets {
        for &v in rows {
            let sdv = engine.table.resolve_same_surface(v);
            fenced.entry((*f, sdv)).or_default().push(v);
        }
    }
    for ((f, sdv), rows) in fenced {
        let tol_v = engine.table.tolerance_of(sdv);
        let tol_f = engine.table.tolerance_of(f);
        let point = engine.table.vertex_point(sdv);
        let Some((u, v, dist)) = compute_vf(engine, f, point, tol_v, tol_f, fuzzy) else {
            continue;
        };
        for &row in &rows {
            engine.table.contacts_vf_mut().push(ContactVf {
                vertex: row,
                face: f,
                u,
                v,
                new_vertex: None,
            });
            engine.table.add_interference(row, f);
            // The update arm grows the row in place (destructive mode).
            update_vertex(&mut engine.table, row, dist + tol_f);
        }
        engine.table.sides_mut(f).vertices_in.insert(sdv);
    }
    treat_vertices_ee(engine, fuzzy);
}

/// The bounded repeat intersection (§27.5): source vertices whose
/// tolerance grew (directly or through their same-surface target) get
/// their boxes re-scanned, and the extra pairs run one vertex/vertex,
/// vertex/edge, and vertex/face pass — no iteration, so the pass is
/// bounded. The segment endpoints are rewritten through the same-surface
/// chain between the passes (the reference's update-pave-blocks step) and
/// the contacts' new-vertex indices are re-resolved at the end.
fn phase_repeat_intersection(engine: &mut crate::engine::SplitEngine) {
    let extra_sources: BTreeSet<RowId> = {
        let table = &engine.table;
        let mut set = BTreeSet::new();
        for i in 0..table.nb_source() as u32 {
            let row = RowId(i);
            if table.row(row).kind != RowKind::Vertex {
                continue;
            }
            if table.is_increased(row) {
                set.insert(row);
                continue;
            }
            let sd = table.resolve_same_surface(row);
            if sd != row && table.is_increased(sd) {
                set.insert(row);
            }
        }
        set
    };
    if extra_sources.is_empty() {
        return;
    }
    let extra = pairscan::extra_pairs(&engine.table, &extra_sources);
    vv_core(&mut engine.table, extra.vv);
    engine.table.update_segments_with_sd_vertices();
    ve_core(&mut engine.table, extra.ve);
    engine.table.update_segments_with_sd_vertices();
    vf_core(engine, extra.vf);
    engine.table.update_segments_with_sd_vertices();
    update_interfs_with_sd_vertices(&mut engine.table);
}

/// Rewrites each contact's new-vertex index through the same-surface
/// chain (the reference's update-interferences step).
pub(crate) fn update_interfs_with_sd_vertices(table: &mut SplitTable) {
    let vv: Vec<Option<RowId>> = table
        .contacts_vv()
        .iter()
        .map(|c| c.new_vertex.map(|v| table.resolve_same_surface(v)))
        .collect();
    for (c, nv) in table.contacts_vv_mut().iter_mut().zip(vv) {
        c.new_vertex = nv;
    }
    let ve: Vec<Option<RowId>> = table
        .contacts_ve()
        .iter()
        .map(|c| c.new_vertex.map(|v| table.resolve_same_surface(v)))
        .collect();
    for (c, nv) in table.contacts_ve_mut().iter_mut().zip(ve) {
        c.new_vertex = nv;
    }
    let ee: Vec<Option<RowId>> = table
        .contacts_ee()
        .iter()
        .map(|c| c.new_vertex.map(|v| table.resolve_same_surface(v)))
        .collect();
    for (c, nv) in table.contacts_ee_mut().iter_mut().zip(ee) {
        c.new_vertex = nv;
    }
    let vf: Vec<Option<RowId>> = table
        .contacts_vf()
        .iter()
        .map(|c| c.new_vertex.map(|v| table.resolve_same_surface(v)))
        .collect();
    for (c, nv) in table.contacts_vf_mut().iter_mut().zip(vf) {
        c.new_vertex = nv;
    }
    let ef: Vec<Option<RowId>> = table
        .contacts_ef()
        .iter()
        .map(|c| c.new_vertex.map(|v| table.resolve_same_surface(v)))
        .collect();
    for (c, nv) in table.contacts_ef_mut().iter_mut().zip(ef) {
        c.new_vertex = nv;
    }
}

/// The EE-fused vertices' forced pass against the faces (the reference's
/// TreatVerticesEE): a box-driven sub-iteration over every source face
/// and every fused vertex (new rows included, no operand filter); the
/// face book exists before the ON gate (the reference's ChangeFaceInfo
/// per pair), and only a vertex not already ON the face reaches the
/// compute-VF — no tolerance growth, the contacts and the IN
/// bookkeeping only.
fn treat_vertices_ee(engine: &mut crate::engine::SplitEngine, fuzzy: f64) {
    let mut news: Vec<RowId> = engine
        .table
        .contacts_ee()
        .iter()
        .filter_map(|c| c.new_vertex)
        .collect();
    news.sort_by_key(|r| r.0);
    news.dedup();
    if news.is_empty() {
        return;
    }
    let face_rows: Vec<RowId> = (0..engine.table.nb_source())
        .map(|i| RowId(i as u32))
        .filter(|&r| engine.table.row(r).kind == RowKind::Face)
        .collect();
    for nv in news {
        for f in &face_rows {
            if !pairscan::interfere(&engine.table, nv, *f) {
                continue;
            }
            // The book exists before the ON gate (the reference's
            // ChangeFaceInfo per candidate pair).
            engine.table.sides_mut(*f);
            if engine
                .table
                .sides_of(*f)
                .is_some_and(|s| s.vertices_on.contains(&nv))
            {
                continue;
            }
            if engine.table.has_interference(nv, *f) {
                continue;
            }
            let tol_v = engine.table.tolerance_of(nv);
            let tol_f = engine.table.tolerance_of(*f);
            let point = engine.table.vertex_point(nv);
            let Some((u, v, _)) = compute_vf(engine, *f, point, tol_v, tol_f, fuzzy) else {
                continue;
            };
            engine.table.contacts_vf_mut().push(ContactVf {
                vertex: nv,
                face: *f,
                u,
                v,
                new_vertex: None,
            });
            engine.table.add_interference(nv, *f);
            engine.table.sides_mut(*f).vertices_in.insert(nv);
        }
    }
}

// ---------------------------------------------------------------------------
// Edge/edge geometry core (closed form, analytic subset)
// ---------------------------------------------------------------------------

/// The kind of a common part: a crossing point or a riding overlap.
#[derive(Debug, Clone, Copy, PartialEq)]
enum PrtKind {
    Point,
    Ride,
}

/// One common part of an edge/edge intersection, in input order.
#[derive(Debug, Clone)]
struct CommonPrt {
    kind: PrtKind,
    /// Parameter window on the first edge.
    r1: (f64, f64),
    /// Parameter window on the second edge.
    r2: (f64, f64),
    /// Best parameters at the crossing point.
    t1: f64,
    t2: f64,
    /// The line side's window when one edge is a line and the other a
    /// circle (the analytical tolerance bump arm).
    mix_line_range: Option<(f64, f64)>,
}

/// One candidate crossing vertex pending fusion (the reference's
/// pave-block couple); `is_ef` routes the backfill to the edge/face
/// contacts (the reference's EE/EF switch).
struct Cpb {
    point: Point3<f64>,
    /// The pave-block couple's tolerance: clustering radius and the
    /// duplicate screen, carrying the analytical mix bump.
    tolerance: f64,
    /// The candidate vertex shape's own tolerance (the unbumped
    /// construction sphere; the fused row takes the bounding vertex of
    /// these).
    vertex_tolerance: f64,
    s1: SegmentId,
    s2: SegmentId,
    contact: usize,
    is_ef: bool,
}

/// The intersection window of a segment: full range and box when the
/// shrunk data is missing, the shrunk window otherwise.
struct SegmentWindow {
    range: (f64, f64),
    shrunk: (f64, f64),
    bounds: crate::ledger::Bounds,
    splittable: bool,
}

/// The segment's intersection window (the reference's pave-block box).
fn segment_window(table: &SplitTable, sid: SegmentId) -> Option<SegmentWindow> {
    let seg = table.segment(sid);
    let range = seg.range();
    if range.1 - range.0 <= P_CONFUSION {
        return None;
    }
    if let Some(bounds) = seg.shrunk_bounds {
        return Some(SegmentWindow {
            range,
            shrunk: (seg.ts1, seg.ts2),
            bounds,
            splittable: seg.splittable,
        });
    }
    let edge = seg.original_edge;
    let curve = table.edge_curve(edge)?;
    let mut bounds = curve_extent_box(curve, range).ok()?;
    bounds.set_gap(table.tolerance_of(edge) + CONFUSION);
    Some(SegmentWindow {
        range,
        shrunk: range,
        bounds,
        splittable: false,
    })
}

/// Gap-inclusive box overlap.
fn bounds_overlap(a: &crate::ledger::Bounds, b: &crate::ledger::Bounds) -> bool {
    (a.min.x - a.gap <= b.max.x + b.gap)
        && (b.min.x - b.gap <= a.max.x + a.gap)
        && (a.min.y - a.gap <= b.max.y + b.gap)
        && (b.min.y - b.gap <= a.max.y + a.gap)
        && (a.min.z - a.gap <= b.max.z + b.gap)
        && (b.min.z - b.gap <= a.max.z + a.gap)
}

/// Whether two segments carry the same endpoint vertex pair (either
/// orientation).
fn same_bounds(table: &SplitTable, s1: SegmentId, s2: SegmentId) -> bool {
    let (a1, a2) = table.segment(s1).indices();
    let (b1, b2) = table.segment(s2).indices();
    (a1 == b1 && a2 == b2) || (a1 == b2 && a2 == b1)
}

/// The closed-form common parts of two segments (line/line, line/circle,
/// circle/circle over the segment windows).
fn intersect_segments(
    table: &SplitTable,
    s1: SegmentId,
    s2: SegmentId,
    fuzzy: f64,
) -> Vec<CommonPrt> {
    let seg1 = table.segment(s1);
    let seg2 = table.segment(s2);
    let edge1 = seg1.original_edge;
    let edge2 = seg2.original_edge;
    let (Some(c1), Some(c2)) = (table.edge_curve(edge1), table.edge_curve(edge2)) else {
        return Vec::new();
    };
    let tol1 = table.tolerance_of(edge1) + fuzzy * 0.5;
    let tol2 = table.tolerance_of(edge2) + fuzzy * 0.5;
    intersect_curves(c1, seg1.range(), tol1, c2, seg2.range(), tol2)
}

/// The parameters at which two bounded curves cross; a shared stretch has
/// none.
pub(crate) fn curve_crossings(
    c1: &Curve3,
    r1: (f64, f64),
    tol1: f64,
    c2: &Curve3,
    r2: (f64, f64),
    tol2: f64,
) -> Vec<(f64, f64)> {
    intersect_curves(c1, r1, tol1, c2, r2, tol2)
        .into_iter()
        .filter(|part| matches!(part.kind, PrtKind::Point))
        .map(|part| (part.t1, part.t2))
        .collect()
}

/// The common parts of two bounded curves.
fn intersect_curves(
    c1: &Curve3,
    r1: (f64, f64),
    tol1: f64,
    c2: &Curve3,
    r2: (f64, f64),
    tol2: f64,
) -> Vec<CommonPrt> {
    // A trimmed carrier keeps its basis parameterization: unwrap it so the
    // carrier-pair dispatch sees the analytic curve (the reference trims
    // the basis result, preserving the parameters).
    fn carrier(mut curve: &Curve3) -> &Curve3 {
        while let Curve3::Trimmed(trimmed) = curve {
            curve = &trimmed.basis;
        }
        curve
    }
    let c1 = carrier(c1);
    let c2 = carrier(c2);
    // Two straight segments meet as lines whatever their carriers: a
    // degree-one two-pole spline is a line under an affine change of
    // parameter, so the range, the tolerance and the results map through
    // the scale (the reference's line/line path does not look at the
    // carrier type).
    let straight = |curve: &Curve3| -> Option<(Line3, f64, f64)> {
        match curve {
            Curve3::Line(line) => Some((line.clone(), 1.0, 0.0)),
            Curve3::Spline(spline) => spline
                .straight()
                .map(|(line, scale)| (line, scale, spline.domain().0)),
            _ => None,
        }
    };
    if let Some(parts) = fast_path::attempt(PathId::StraightEdgesMeet, || {
        let ((l1, k1, u1), (l2, k2, u2)) = (straight(c1)?, straight(c2)?);
        let to_line = |k: f64, u0: f64, p: f64| k * (p - u0);
        let to_own = |k: f64, u0: f64, p: f64| p / k + u0;
        Some(
            intersect_line_line(
                &l1,
                (to_line(k1, u1, r1.0), to_line(k1, u1, r1.1)),
                tol1 * k1,
                &l2,
                (to_line(k2, u2, r2.0), to_line(k2, u2, r2.1)),
                tol2 * k2,
            )
            .into_iter()
            .map(|part| CommonPrt {
                kind: part.kind,
                r1: (to_own(k1, u1, part.r1.0), to_own(k1, u1, part.r1.1)),
                r2: (to_own(k2, u2, part.r2.0), to_own(k2, u2, part.r2.1)),
                t1: to_own(k1, u1, part.t1),
                t2: to_own(k2, u2, part.t2),
                mix_line_range: None,
            })
            .collect(),
        )
    }) {
        return parts;
    }
    match (c1, c2) {
        (Curve3::Line(l1), Curve3::Line(l2)) => intersect_line_line(l1, r1, tol1, l2, r2, tol2),
        (Curve3::Line(l), Curve3::Circle(c)) => intersect_line_circle(l, r1, tol1, c, r2, tol2),
        (Curve3::Circle(c), Curve3::Line(l)) => {
            swap_part_roles(intersect_line_circle(l, r2, tol2, c, r1, tol1))
        }
        (Curve3::Circle(a), Curve3::Circle(b)) => intersect_circle_circle(a, r1, tol1, b, r2, tol2),
        (Curve3::Line(l), Curve3::Spline(b)) => {
            if fast_path::choose(PathId::SplineEdgesMeet) {
                intersect_line_spline(l, r1, tol1, b, r2, tol2)
            } else {
                general_curve_common_parts(c1, r1, tol1, c2, r2, tol2)
            }
        }
        (Curve3::Spline(a), Curve3::Line(l)) => {
            if fast_path::choose(PathId::SplineEdgesMeet) {
                swap_part_roles(intersect_line_spline(l, r2, tol2, a, r1, tol1))
            } else {
                general_curve_common_parts(c1, r1, tol1, c2, r2, tol2)
            }
        }
        (Curve3::Spline(a), Curve3::Spline(b)) => {
            if fast_path::choose(PathId::SplineEdgesMeet) {
                intersect_spline_spline(a, r1, tol1, b, r2, tol2)
            } else {
                general_curve_common_parts(c1, r1, tol1, c2, r2, tol2)
            }
        }
        _ => intersect_any_curves(c1, r1, tol1, c2, r2, tol2),
    }
}

/// Common parts of a pair of curves no closed form covers: one shared stretch
/// when they run together, else their crossings.
fn intersect_any_curves(
    c1: &Curve3,
    r1: (f64, f64),
    tol1: f64,
    c2: &Curve3,
    r2: (f64, f64),
    tol2: f64,
) -> Vec<CommonPrt> {
    let tol = tol1 + tol2;
    let middle = |r: (f64, f64)| 0.5 * (r.0 + r.1);
    if run_together(c1, r1, c2, r2, tol) {
        return vec![CommonPrt {
            kind: PrtKind::Ride,
            r1,
            r2,
            t1: middle(r1),
            t2: middle(r2),
            mix_line_range: None,
        }];
    }
    ocad_geom::project::curves_crossings(c1, r1, c2, r2, tol)
        .into_iter()
        .map(|(t1, t2)| {
            let angle = match (c1.derivative(t1), c2.derivative(t2)) {
                (Ok(d1), Ok(d2)) if d1.norm() > 1.0e-300 && d2.norm() > 1.0e-300 => d1.angle(&d2),
                _ => 0.0,
            };
            let dt1 = capped_window(compute_int_range(tol1, tol2, angle), c1, tol);
            let dt2 = capped_window(compute_int_range(tol2, tol1, angle), c2, tol);
            CommonPrt {
                kind: PrtKind::Point,
                r1: (t1 - dt1, t1 + dt1),
                r2: (t2 - dt2, t2 + dt2),
                t1,
                t2,
                mix_line_range: None,
            }
        })
        .collect()
}

/// Whether two curves share a stretch: a few places in a row along one of
/// them lie on the other.
fn run_together(c1: &Curve3, r1: (f64, f64), c2: &Curve3, r2: (f64, f64), tol: f64) -> bool {
    const PLACES: usize = 16;
    const IN_A_ROW: usize = 3;
    let along = |a: &Curve3, ra: (f64, f64), b: &Curve3, rb: (f64, f64)| {
        let mut row = 0;
        (1..PLACES).any(|k| {
            let t = ra.0 + (ra.1 - ra.0) * k as f64 / PLACES as f64;
            let on = a.point(t).is_ok_and(|p| {
                ocad_geom::project::curve_closest_point(b, rb, p).is_ok_and(|(_, d)| d <= tol)
            });
            row = if on { row + 1 } else { 0 };
            row >= IN_A_ROW
        })
    };
    along(c1, r1, c2, r2) || along(c2, r2, c1, r1)
}

/// Swaps the two role slots of every part (input roles reversed).
fn swap_part_roles(parts: Vec<CommonPrt>) -> Vec<CommonPrt> {
    parts
        .into_iter()
        .map(|mut part| {
            std::mem::swap(&mut part.r1, &mut part.r2);
            std::mem::swap(&mut part.t1, &mut part.t2);
            part
        })
        .collect()
}

/// Intersections of a spline pair in input role order.
fn intersect_spline_spline(
    a: &ocad_geom::BSplineCurve,
    r1: (f64, f64),
    tol1: f64,
    b: &ocad_geom::BSplineCurve,
    r2: (f64, f64),
    tol2: f64,
) -> Vec<CommonPrt> {
    // Converted straight splines collapse to their lines; other rational
    // pairs run the general crossing primitive.
    match (a.line_view(), b.line_view()) {
        (Some(l1), Some(l2)) => intersect_line_line(&l1, r1, tol1, &l2, r2, tol2),
        (Some(l), None) => match b.degree() {
            2 => intersect_spline_rational_line(b, r2, tol2, &l, r1, tol1),
            _ => intersect_any_curves(
                &Curve3::Line(l),
                r1,
                tol1,
                &Curve3::Spline(b.clone()),
                r2,
                tol2,
            ),
        },
        (None, Some(l)) => match a.degree() {
            2 => intersect_spline_rational_line(a, r1, tol1, &l, r2, tol2),
            _ => intersect_any_curves(
                &Curve3::Spline(a.clone()),
                r1,
                tol1,
                &Curve3::Line(l),
                r2,
                tol2,
            ),
        },
        (None, None) => {
            let tol = tol1 + tol2;
            let crossings = ocad_geom::project::curves_crossings(a, r1, b, r2, tol);
            crossings
                .iter()
                .map(|&(t1, t2)| {
                    let tangent1 = a.derivative(t1).unwrap_or(Vector3::x());
                    let tangent2 = b.derivative(t2).unwrap_or(Vector3::x());
                    let angle = tangent1.angle(&tangent2);
                    let dt1 = capped_window(
                        compute_int_range(tol1, tol2, angle),
                        &Curve3::Spline(a.clone()),
                        tol,
                    );
                    let dt2 = capped_window(
                        compute_int_range(tol2, tol1, angle),
                        &Curve3::Spline(b.clone()),
                        tol,
                    );
                    CommonPrt {
                        kind: PrtKind::Point,
                        r1: (t1 - dt1, t1 + dt1),
                        r2: (t2 - dt2, t2 + dt2),
                        t1,
                        t2,
                        mix_line_range: None,
                    }
                })
                .collect()
        }
    }
}

/// Intersections of a line and a spline in `(line, spline)` role order.
fn intersect_line_spline(
    line: &Line3,
    line_range: (f64, f64),
    line_tol: f64,
    spline: &ocad_geom::BSplineCurve,
    spline_range: (f64, f64),
    spline_tol: f64,
) -> Vec<CommonPrt> {
    if let Some(carried) = spline.line_view() {
        return intersect_line_line(
            line,
            line_range,
            line_tol,
            &carried,
            spline_range,
            spline_tol,
        );
    }
    if spline.degree() == 2 {
        return swap_part_roles(intersect_spline_rational_line(
            spline,
            spline_range,
            spline_tol,
            line,
            line_range,
            line_tol,
        ));
    }
    intersect_any_curves(
        &Curve3::Line(line.clone()),
        line_range,
        line_tol,
        &Curve3::Spline(spline.clone()),
        spline_range,
        spline_tol,
    )
}

/// Rational-spline × line crossings: the line arm from the spline side,
/// with the input order matching `(spline, line)` - the crossing
/// parameters come back in the caller's role order.
fn intersect_spline_rational_line(
    spline: &ocad_geom::BSplineCurve,
    rs: (f64, f64),
    tols: f64,
    line: &Line3,
    rl: (f64, f64),
    toll: f64,
) -> Vec<CommonPrt> {
    // Reuse the closed-form line arm by evaluating the spline's rational
    // representation as an equivalent analytic carrier is not available
    // here; run the general crossing primitive against the line's
    // pole-borne linear carrier instead.
    let mut parts = Vec::new();
    let tol = tols + toll;
    let crossings = ocad_geom::project::curves_crossings(spline, rs, line, rl, tol);
    for &(t1, t2) in &crossings {
        let tangent1 = spline.derivative(t1).unwrap_or(Vector3::x());
        let angle = tangent1.angle(&line.derivative());
        let dt1 = capped_window(
            compute_int_range(tols, toll, angle),
            &Curve3::Spline(spline.clone()),
            tol,
        );
        let dt2 = capped_window(
            compute_int_range(toll, tols, angle),
            &Curve3::Line(line.clone()),
            tol,
        );
        parts.push(CommonPrt {
            kind: PrtKind::Point,
            r1: (t1 - dt1, t1 + dt1),
            r2: (t2 - dt2, t2 + dt2),
            t1,
            t2,
            mix_line_range: None,
        });
    }
    parts
}

/// General bounded-carrier common parts for pairs the closed-form ladder
/// does not cover: the curve-curve extrema search supplies the minimum
/// distance parameter pairs; a zero-distance parallel band becomes a riding
/// overlap, and each isolated zero becomes a crossing point with the
/// tolerance window.
fn general_curve_common_parts(
    a: &Curve3,
    r1: (f64, f64),
    tol1: f64,
    b: &Curve3,
    r2: (f64, f64),
    tol2: f64,
) -> Vec<CommonPrt> {
    struct WindowCurve<'a> {
        curve: &'a Curve3,
        range: (f64, f64),
    }
    impl ocad_geom::ParamCurve3 for WindowCurve<'_> {
        fn value(&self, t: f64) -> Result<Point3<f64>, ocad_geom::GeomError> {
            self.curve
                .point(t)
                .map_err(|_| ocad_geom::GeomError::OutOfDomain)
        }
        fn d1(&self, t: f64) -> Result<Vector3<f64>, ocad_geom::GeomError> {
            self.curve
                .derivative(t)
                .map_err(|_| ocad_geom::GeomError::OutOfDomain)
        }
        fn d2(&self, t: f64) -> Result<Vector3<f64>, ocad_geom::GeomError> {
            self.curve
                .second_derivative(t)
                .map_err(|_| ocad_geom::GeomError::OutOfDomain)
        }
        fn bounds(&self) -> (f64, f64) {
            self.range
        }
        fn kind(&self) -> ocad_geom::CurveKind {
            ocad_geom::ParamCurve3::kind(self.curve)
        }
    }
    let wa = WindowCurve {
        curve: a,
        range: r1,
    };
    let wb = WindowCurve {
        curve: b,
        range: r2,
    };
    let ca = ocad_geomalgo::extrema::CurveCarrier::Generic(&wa);
    let cb = ocad_geomalgo::extrema::CurveCarrier::Generic(&wb);
    let tol = tol1 + tol2;
    let mut parts = Vec::new();
    match ocad_geomalgo::extrema::curve_curve(&ca, &cb) {
        ocad_geomalgo::extrema::PairExtrema::Parallel { sq_dist } if sq_dist.sqrt() <= tol => {
            let win1 = (r1.0.min(r1.1), r1.0.max(r1.1));
            let win2 = (r2.0.min(r2.1), r2.0.max(r2.1));
            parts.push(CommonPrt {
                kind: PrtKind::Ride,
                r1: win1,
                r2: win2,
                t1: 0.5 * (win1.0 + win1.1),
                t2: 0.5 * (win2.0 + win2.1),
                mix_line_range: None,
            });
        }
        ocad_geomalgo::extrema::PairExtrema::Points(points) => {
            for extremum in points {
                if extremum.sq_dist.sqrt() > tol {
                    continue;
                }
                let t1 = extremum.param_a();
                let t2 = extremum.param_b();
                let angle = match (a.derivative(t1), b.derivative(t2)) {
                    (Ok(d1), Ok(d2)) if d1.norm() > 1.0e-300 && d2.norm() > 1.0e-300 => {
                        d1.angle(&d2)
                    }
                    _ => 0.0,
                };
                let dt1 = capped_window(compute_int_range(tol1, tol2, angle), a, tol);
                let dt2 = capped_window(compute_int_range(tol2, tol1, angle), b, tol);
                parts.push(CommonPrt {
                    kind: PrtKind::Point,
                    r1: (t1 - dt1, t1 + dt1),
                    r2: (t2 - dt2, t2 + dt2),
                    t1,
                    t2,
                    mix_line_range: None,
                });
            }
        }
        _ => {}
    }
    parts
}

/// Line/line (the reference's closed-form line arm): collinear overlap or
/// a single crossing, in input order.
fn intersect_line_line(
    l1: &Line3,
    r1: (f64, f64),
    tol1: f64,
    l2: &Line3,
    r2: (f64, f64),
    tol2: f64,
) -> Vec<CommonPrt> {
    let tol = tol1 + tol2;
    let d1 = l1.derivative();
    let d2 = l2.derivative();
    let cross = d1.cross(&d2);
    let angle = d1.angle(&d2);
    let mut coincide = angle < ANGULAR;
    if coincide {
        // Parallel carriers: the second origin's distance to the first
        // line decides.
        let w = l2.origin() - l1.origin();
        let perp = w - d1 * w.dot(&d1);
        if perp.norm() > tol {
            return Vec::new();
        }
    }
    let p11 = l1.point(r1.0);
    let p12 = l1.point(r1.1);
    if !coincide {
        let o2 = l2.point(0.5 * (r2.0 + r2.1));
        let v1 = (p11 - o2).cross(&d2);
        let v2 = (p12 - o2).cross(&d2);
        coincide = v1.norm_squared() <= tol * tol && v2.norm_squared() <= tol * tol;
        if !coincide && v1.dot(&v2) > 0.0 {
            // Both ends on the same side: no crossing.
            return Vec::new();
        }
    }
    if coincide {
        let t21 = (p11 - l2.origin()).dot(&d2);
        let t22 = (p12 - l2.origin()).dot(&d2);
        if (t21 > r2.1 && t22 > r2.1) || (t21 < r2.0 && t22 < r2.0) {
            return Vec::new();
        }
        let (ta, tb) = if t21 <= t22 { (t21, t22) } else { (t22, t21) };
        let (win1, win2) = if ta >= r2.0 && tb <= r2.1 {
            (r1, (ta, tb))
        } else if ta >= r2.0 {
            ((r1.0, r1.1 - (tb - r2.1)), (ta, r2.1))
        } else {
            ((r1.0 + (r2.0 - ta), r1.1), (r2.0, tb))
        };
        return vec![CommonPrt {
            kind: PrtKind::Ride,
            r1: win1,
            r2: win2,
            t1: 0.5 * (win1.0 + win1.1),
            t2: 0.5 * (win2.0 + win2.1),
            mix_line_range: None,
        }];
    }
    // Skew distance of the carriers.
    let o1o2 = l2.origin() - l1.origin();
    let Some(normal) = cross.try_normalize(1e-14) else {
        return Vec::new();
    };
    if o1o2.dot(&normal).abs() > tol {
        return Vec::new();
    }
    // The crossing parameters.
    let sq_sin = cross.norm_squared();
    if sq_sin < 1e-24 {
        return Vec::new();
    }
    let t2 = (d1 * o1o2.dot(&d1) - o1o2).dot(&d2) / sq_sin;
    if t2 < r2.0 || t2 > r2.1 {
        return Vec::new();
    }
    let p2 = l2.point(t2);
    let t1 = (p2 - l1.origin()).dot(&d1);
    if t1 < r1.0 || t1 > r1.1 {
        return Vec::new();
    }
    if pdist_sq(l1.point(t1), p2) > tol * tol {
        return Vec::new();
    }
    let dt1 = capped_window(
        compute_int_range(tol1, tol2, angle),
        &Curve3::Line(l1.clone()),
        tol,
    );
    let dt2 = capped_window(
        compute_int_range(tol2, tol1, angle),
        &Curve3::Line(l2.clone()),
        tol,
    );
    vec![CommonPrt {
        kind: PrtKind::Point,
        r1: (t1 - dt1, t1 + dt1),
        r2: (t2 - dt2, t2 + dt2),
        t1,
        t2,
        mix_line_range: None,
    }]
}

/// Line/circle crossings (the line's parameter solved from the circle's
/// plane geometry; the tangent cases fall to the discriminant floor).
fn intersect_line_circle(
    line: &Line3,
    r1: (f64, f64),
    tol1: f64,
    circle: &Circle3,
    r2: (f64, f64),
    tol2: f64,
) -> Vec<CommonPrt> {
    let tol = tol1 + tol2;
    let radius = circle.radius();
    let w = line.origin() - circle.center();
    let x = circle.x_dir();
    let y = circle.y_dir();
    let n = circle.normal();
    let d = line.derivative();
    let d2x = d.dot(&x);
    let d2y = d.dot(&y);
    let dn = d.dot(&n);
    let mut out = Vec::new();
    if dn.abs() > 1.0e-12 * d.norm() {
        // A line crossing the circle plane meets the circle only at the
        // unique piercing point; projecting the line onto the plane first
        // would invent near-miss intersections off the plane.
        let s = -w.dot(&n) / dn;
        if s < r1.0 || s > r1.1 {
            return out;
        }
        let p = line.point(s);
        // Piercing the disc is not crossing the rim: the point must sit
        // on the circle.
        if ((p - circle.center()).norm() - radius).abs() > tol {
            return out;
        }
        let Some(t) = circle_parameter(circle, r2, p) else {
            return out;
        };
        let tangent = circle.derivative(t).normalize();
        let angle = d.angle(&tangent);
        let dt1 = capped_window(
            compute_int_range(tol1, tol2, angle),
            &Curve3::Line(line.clone()),
            tol,
        );
        let dt2 = capped_window(
            compute_int_range(tol2, tol1, angle),
            &Curve3::Circle(circle.clone()),
            tol,
        );
        out.push(CommonPrt {
            kind: PrtKind::Point,
            r1: (s - dt1, s + dt1),
            r2: (t - dt2, t + dt2),
            t1: s,
            t2: t,
            mix_line_range: Some((s - dt1, s + dt1)),
        });
        return out;
    }
    let w2x = w.dot(&x);
    let w2y = w.dot(&y);
    let h = w.dot(&n);
    let a = d2x * d2x + d2y * d2y;
    let b = 2.0 * (w2x * d2x + w2y * d2y);
    let c = w2x * w2x + w2y * w2y + h * h - radius * radius;
    let disc = b * b - 4.0 * a * c;
    // A tangent touch zeroes the discriminant; rounding can push it to
    // either side (the line's own parametrization decides), so the
    // negative side accepts the tangency band of the summed tolerance
    // instead of requiring an exact zero.
    let tangent_band = 4.0 * a * (2.0 * radius * tol + tol * tol);
    if disc < -tangent_band {
        return out;
    }
    let sq = disc.max(0.0).sqrt();
    let mut roots = [(-b - sq) / (2.0 * a), (-b + sq) / (2.0 * a)];
    if disc <= 0.0 {
        // A tangent touch is one point; the equal roots collapse.
        roots[1] = f64::NAN;
    }
    for s in roots {
        if s.is_nan() {
            continue;
        }
        if s < r1.0 || s > r1.1 {
            continue;
        }
        let p = line.point(s);
        let Some(t) = circle_parameter(circle, r2, p) else {
            continue;
        };
        // A line beside the circle's plane can keep the radius from the
        // centre and still pass clear of the rim.
        if pdist(p, circle.point(t)) > tol {
            continue;
        }
        let tangent = circle.derivative(t).normalize();
        let angle = d.angle(&tangent);
        let dt1 = capped_window(
            compute_int_range(tol1, tol2, angle),
            &Curve3::Line(line.clone()),
            tol,
        );
        let dt2 = capped_window(
            compute_int_range(tol2, tol1, angle),
            &Curve3::Circle(circle.clone()),
            tol,
        );
        out.push(CommonPrt {
            kind: PrtKind::Point,
            r1: (s - dt1, s + dt1),
            r2: (t - dt2, t + dt2),
            t1: s,
            t2: t,
            mix_line_range: Some((s - dt1, s + dt1)),
        });
    }
    out
}

/// The circle parameter of a rim point, mapped into the arc window.
fn circle_parameter(circle: &Circle3, range: (f64, f64), p: Point3<f64>) -> Option<f64> {
    let q = p - circle.center();
    let angle = (q.dot(&circle.y_dir())).atan2(q.dot(&circle.x_dir()));
    angle_into_range(angle, range)
}

/// Circle/circle: coincident arcs (riding overlap pieces), coplanar
/// crossings, or the two-plane line candidates.
fn intersect_circle_circle(
    c1: &Circle3,
    r1: (f64, f64),
    tol1: f64,
    c2: &Circle3,
    r2: (f64, f64),
    tol2: f64,
) -> Vec<CommonPrt> {
    let tol = tol1 + tol2;
    let n1 = c1.normal();
    let n2 = c2.normal();
    let cross_n = n1.cross(&n2);
    let sin_planes = cross_n.norm();
    let mut out = Vec::new();
    if sin_planes < 1e-12 {
        let gap = (c2.center() - c1.center()).dot(&n1).abs();
        if gap > tol {
            // Parallel planes, different heights.
            return out;
        }
        let d = (c2.center() - c1.center()).norm();
        if d <= tol && (c1.radius() - c2.radius()).abs() <= tol {
            // The same circle: riding overlap pieces between the windows.
            return coincident_circle_parts(c1, r1, c2, r2, tol);
        }
        // Coplanar crossing: the 2D circle/circle solution in the first
        // frame.
        let w = c2.center() - c1.center();
        let wx = w.dot(&c1.x_dir());
        let wy = w.dot(&c1.y_dir());
        let dist = wx.hypot(wy);
        let (r_a, r_b) = (c1.radius(), c2.radius());
        if dist <= 1e-12 || dist > r_a + r_b + tol || dist < (r_a - r_b).abs() - tol {
            return out;
        }
        let along = (r_a * r_a - r_b * r_b + dist * dist) / (2.0 * dist);
        let h_sq = r_a * r_a - along * along;
        // Circles that touch meet twice by rounding alone, as far apart as its
        // root; the nearer their centres, the more of it there is.
        let places = c1.center().coords.norm() + c2.center().coords.norm();
        let squares = r_a * r_a + r_b * r_b + dist * dist + places * dist;
        let rounding = 4.0 * f64::EPSILON * squares / dist;
        let h = if h_sq.abs() <= 2.0 * r_a * rounding {
            0.0
        } else if h_sq < 0.0 {
            if -h_sq > tol * tol {
                return out;
            }
            0.0
        } else {
            h_sq.sqrt()
        };
        let ux = wx / dist;
        let uy = wy / dist;
        let mut cands = Vec::new();
        let px = ux * along;
        let py = uy * along;
        if h > 0.0 {
            cands.push((px - uy * h, py + ux * h));
            cands.push((px + uy * h, py - ux * h));
        } else {
            cands.push((px, py));
        }
        for (px, py) in cands {
            let p = c1.center() + c1.x_dir() * px + c1.y_dir() * py;
            if ((p - c2.center()).norm() - r_b).abs() > tol {
                continue;
            }
            let Some(t1) = circle_parameter(c1, r1, p) else {
                continue;
            };
            let Some(t2) = circle_parameter(c2, r2, p) else {
                continue;
            };
            let tang1 = c1.derivative(t1).normalize();
            let tang2 = c2.derivative(t2).normalize();
            let angle = tang1.angle(&tang2);
            let dt1 = capped_window(
                compute_int_range(tol1, tol2, angle),
                &Curve3::Circle(c1.clone()),
                tol,
            );
            let dt2 = capped_window(
                compute_int_range(tol2, tol1, angle),
                &Curve3::Circle(c2.clone()),
                tol,
            );
            out.push(CommonPrt {
                kind: PrtKind::Point,
                r1: (t1 - dt1, t1 + dt1),
                r2: (t2 - dt2, t2 + dt2),
                t1,
                t2,
                mix_line_range: None,
            });
        }
        return out;
    }
    // Intersecting planes: the crossing candidates sit on the planes'
    // common line.
    let m = cross_n / sin_planes;
    let h2 = pdot(c2.center(), n2);
    // A point on the common line: shift from the first center along an
    // in-plane direction until the second plane equation holds.
    let mut anchor = None;
    for dir in [c1.x_dir(), c1.y_dir()] {
        let dn = dir.dot(&n2);
        if dn.abs() < 1e-12 {
            continue;
        }
        let shift = (c2.center() - c1.center()).dot(&n2) / dn;
        let q = c1.center() + dir * shift;
        if (pdot(q, n2) - h2).abs() < 1e-9 {
            anchor = Some(q);
            break;
        }
    }
    let Some(q0) = anchor else {
        return out;
    };
    // Circle 1 against the common line, then the circle 2 distance check.
    let w = q0 - c1.center();
    let m2x = m.dot(&c1.x_dir());
    let m2y = m.dot(&c1.y_dir());
    let w2x = w.dot(&c1.x_dir());
    let w2y = w.dot(&c1.y_dir());
    let a = m2x * m2x + m2y * m2y;
    if a < 1e-14 {
        return out;
    }
    let b = 2.0 * (w2x * m2x + w2y * m2y);
    let c = w2x * w2x + w2y * w2y - c1.radius() * c1.radius();
    let disc = b * b - 4.0 * a * c;
    if disc < 0.0 {
        return out;
    }
    let sq = disc.sqrt();
    for s in [(-b - sq) / (2.0 * a), (-b + sq) / (2.0 * a)] {
        let p = q0 + m * s;
        // On-rim check against the second circle.
        if ((p - c2.center()).norm() - c2.radius()).abs() > tol {
            continue;
        }
        let Some(t1) = circle_parameter(c1, r1, p) else {
            continue;
        };
        let Some(t2) = circle_parameter(c2, r2, p) else {
            continue;
        };
        let tang1 = c1.derivative(t1).normalize();
        let tang2 = c2.derivative(t2).normalize();
        let angle = tang1.angle(&tang2);
        let dt1 = capped_window(
            compute_int_range(tol1, tol2, angle),
            &Curve3::Circle(c1.clone()),
            tol,
        );
        let dt2 = capped_window(
            compute_int_range(tol2, tol1, angle),
            &Curve3::Circle(c2.clone()),
            tol,
        );
        out.push(CommonPrt {
            kind: PrtKind::Point,
            r1: (t1 - dt1, t1 + dt1),
            r2: (t2 - dt2, t2 + dt2),
            t1,
            t2,
            mix_line_range: None,
        });
    }
    out
}

/// The riding overlap pieces of two windows on the same circle: both
/// windows mapped into the first frame, whole-turn shifts reconciled, and
/// each piece mapped back to its own parameters. Pieces shorter than the
/// contact tolerance are touchings, not rides, and are dropped.
fn coincident_circle_parts(
    c1: &Circle3,
    r1: (f64, f64),
    c2: &Circle3,
    r2: (f64, f64),
    tol: f64,
) -> Vec<CommonPrt> {
    let n = c1.normal();
    let x1 = c1.x_dir();
    let x2 = c2.x_dir();
    // Angle from the first frame's x axis to the second's.
    let phi = (x1.cross(&x2)).dot(&n).atan2(x1.dot(&x2));
    // The second frame either rotates with the first normal or reflects when
    // the two circle normals point in opposite directions.
    let same_sense = n.dot(&c2.normal()) >= 0.0;
    let (w2_a, w2_b) = if same_sense {
        (r2.0 + phi, r2.1 + phi)
    } else {
        (phi - r2.1, phi - r2.0)
    };
    let mut out = Vec::new();
    for shift in crate::ledger::turns_into(w2_a, (r1.0 - (w2_b - w2_a), r1.1)) {
        let (a2, b2) = (w2_a + shift, w2_b + shift);
        let lo = r1.0.max(a2);
        let hi = r1.1.min(b2);
        if hi - lo <= 0.0 {
            continue;
        }
        if c1.radius() * (hi - lo) <= tol {
            // A touching piece: left to the point arms (which drop it at
            // the endpoint tolerance).
            continue;
        }
        // Map the piece back to the second circle's parameters.
        let to_second = |theta: f64| if same_sense { theta - phi } else { phi - theta };
        let Some(ta) = angle_into_range(to_second(lo), r2) else {
            continue;
        };
        let Some(tb) = angle_into_range(to_second(hi), r2) else {
            continue;
        };
        out.push(CommonPrt {
            kind: PrtKind::Ride,
            r1: (lo, hi),
            r2: (ta, tb),
            t1: 0.5 * (lo + hi),
            t2: 0.5 * (ta + tb),
            mix_line_range: None,
        });
    }
    out.sort_by(|a, b| a.r1.partial_cmp(&b.r1).unwrap_or(std::cmp::Ordering::Equal));
    out
}

// ---------------------------------------------------------------------------
// Edge/face
// ---------------------------------------------------------------------------

/// Whether a parameter window reaches a zone within the deciding tolerance.
/// A window may hold the whole zone: near a tangency the curve stays by the
/// face well past the edge's end.
fn is_in_range(zone: (f64, f64), window: (f64, f64), tol: f64) -> bool {
    window.0 <= zone.1 + tol && window.1 >= zone.0 - tol
}

/// Vertex/face forced pass (the reference's ForceInterfVF): a projection
/// that reaches the face's domain records the contact even when the
/// distance overshoots the band (the -2 arm). Answers whether the vertex
/// counts as interfering.
fn force_vf(engine: &mut crate::engine::SplitEngine, row: RowId, face: RowId, fuzzy: f64) -> bool {
    if engine.table.has_interference(row, face) {
        return true;
    }
    let sdv = engine.table.resolve_same_surface(row);
    let tol_v = engine.table.tolerance_of(sdv);
    let tol_f = engine.table.tolerance_of(face);
    let point = engine.table.vertex_point(sdv);
    let Some((u, v, dist)) = compute_vf(engine, face, point, tol_v, tol_f, fuzzy) else {
        // The forced arm also accepts an over-band projection whose foot
        // still lands inside the face.
        let inside_only = compute_vf_over_band(engine, face, point);
        let Some((u, v)) = inside_only else {
            return false;
        };
        engine.table.contacts_vf_mut().push(ContactVf {
            vertex: row,
            face,
            u,
            v,
            new_vertex: None,
        });
        engine.table.add_interference(row, face);
        engine.table.sides_mut(face).vertices_in.insert(sdv);
        return true;
    };
    engine.table.contacts_vf_mut().push(ContactVf {
        vertex: row,
        face,
        u,
        v,
        new_vertex: None,
    });
    engine.table.add_interference(row, face);
    let nvx = update_vertex(&mut engine.table, row, dist + tol_f);
    engine.table.sides_mut(face).vertices_in.insert(nvx);
    true
}

/// The over-band projection of a point onto a face (the forced arm's
/// -2 acceptance): the foot's parameters when it lands inside the face.
fn compute_vf_over_band(
    engine: &crate::engine::SplitEngine,
    face: RowId,
    point: Point3<f64>,
) -> Option<(f64, f64)> {
    let row = engine.table.row(face);
    let surface = engine
        .bodies
        .get(row.operand as usize)?
        .face(ocad_topo::FaceId(row.source))
        .ok()?
        .surface
        .clone();
    let (u, v) = crate::domain::surface_to_uv(&surface, point).ok()?;
    let inside = engine
        .point_in_domain_cached(face, u, v, &ocad_math::Tolerances::spike())
        .ok()?;
    if inside != crate::domain::DomainSide::Inside {
        return None;
    }
    Some((u, v))
}

/// Edge/face (§27.3): the phase-head shrunk fill, the closed-form
/// common-part judgment over the face's domain, the on-pave arms, the
/// riding blocks with their faces, the fused crossing vertices, and the
/// IN bookkeeping rebuild.
fn phase_ef(engine: &mut crate::engine::SplitEngine) {
    let fuzzy = engine.table.tolerance().fuzzy;
    let pairs = pairscan::scan(&engine.table, RowKind::Edge, RowKind::Face);
    fill_shrunk_data(&mut engine.table, &pairs, fuzzy);

    // The faces' sides exist before the walk (the reference's
    // ChangeFaceInfo per pair).
    let mut face_rows = Vec::new();
    for &(a, b) in &pairs {
        // The pairs are normalized by row id, not by kind: the face sits
        // first whenever its row precedes the edge's (the depth-first
        // registration interleaves them).
        let f = if engine.table.row(a).kind == RowKind::Face {
            a
        } else {
            b
        };
        if !face_rows.contains(&f) {
            face_rows.push(f);
        }
    }
    for f in &face_rows {
        engine.table.sides_mut(*f);
    }

    // Pass one (immutable): the candidates' common parts.
    struct Candidate {
        edge: RowId,
        face: RowId,
        seg: SegmentId,
        parts: Vec<crate::ef::EfPart>,
        line_plane: bool,
    }
    let mut cands: Vec<Candidate> = Vec::new();
    let mut submitted: Vec<(RowId, SegmentId)> = Vec::new();
    {
        let table = &engine.table;
        let bodies = &engine.bodies;
        let spike = ocad_math::Tolerances::spike();
        let mut swept_cache: BTreeMap<RowId, Option<crate::domain::SweptFaceDomain>> =
            BTreeMap::new();
        for (a, b) in pairs {
            let (e, f) = if table.row(a).kind == RowKind::Edge {
                (a, b)
            } else {
                (b, a)
            };
            if table.row(e).flag.is_some() {
                continue;
            }
            let on_segs = match table.sides_of(f) {
                Some(sides) => sides.blocks_on.clone(),
                None => continue,
            };
            let tol_e = table.tolerance_of(e);
            let tol_f = table.tolerance_of(f);
            let surface = bodies[table.row(f).operand as usize]
                .face(ocad_topo::FaceId(table.row(f).source))
                .ok()
                .map(|g| g.surface.clone());
            let Some(surface) = surface else { continue };
            let face_id = ocad_topo::FaceId(table.row(f).source);
            let body = &bodies[table.row(f).operand as usize];
            let swept = swept_cache
                .entry(f)
                .or_insert_with(|| crate::domain::SweptFaceDomain::new(body, face_id).ok());
            let swept_ref = swept.as_ref();
            let uv_window = swept_ref.map(|d| d.parameter_bounds());
            let domain = |u: f64, v: f64| match swept_ref {
                Some(d) => matches!(
                    d.classify(u, v, &spike),
                    Ok(side) if side != crate::domain::DomainSide::Outside
                ),
                None => matches!(
                    crate::domain::point_in_domain(body, face_id, u, v, &spike),
                    Ok(side) if side != crate::domain::DomainSide::Outside
                ),
            };
            for &sid in table.segments_of(e) {
                let rep = table.real_segment(sid);
                if on_segs.contains(&rep) {
                    continue;
                }
                let Some(win) = segment_window(table, sid) else {
                    continue;
                };
                if !bounds_overlap(&win.bounds, &table.bounds_of(f)) {
                    continue;
                }
                submitted.push((f, sid));
                let Some(curve) = table.edge_curve(table.segment(sid).original_edge).cloned()
                else {
                    continue;
                };
                let line_plane = matches!(curve, Curve3::Line(_))
                    && matches!(surface, ocad_brep::Surface::Plane(_));
                let parts = crate::ef::edge_face_parts_in(
                    &curve,
                    win.range,
                    tol_e + tol_f,
                    &surface,
                    uv_window,
                    &domain,
                );
                if parts.is_empty() {
                    continue;
                }
                cands.push(Candidate {
                    edge: e,
                    face: f,
                    seg: sid,
                    parts,
                    line_plane,
                });
            }
        }
    }
    engine.ef_done.extend(submitted);

    // Pass two (mutable): the records, the on-pave arms, the candidates.
    let mut cpbs: Vec<Cpb> = Vec::new();
    let mut block_faces: BTreeMap<SegmentId, Vec<RowId>> = BTreeMap::new();
    let mut touched: BTreeSet<RowId> = BTreeSet::new();
    for cand in cands {
        let seg = engine.table.segment(cand.seg);
        let (n0, n1) = seg.indices();
        let range = seg.range();
        let splittable = seg.splittable;
        let shrunk = if seg.has_shrunk_data() {
            (seg.ts1, seg.ts2)
        } else {
            range
        };
        let curve = engine.table.edge_curve(seg.original_edge).cloned();
        let (on_v, in_v) = match engine.table.sides_of(cand.face) {
            Some(s) => (s.vertices_on.clone(), s.vertices_in.clone()),
            None => continue,
        };
        let is_face_pave = |v: RowId| on_v.contains(&v) || in_v.contains(&v);
        for part in &cand.parts {
            touched.insert(cand.face);
            match *part {
                crate::ef::EfPart::Ride { window } => {
                    let mid = 0.5 * (window.0 + window.1);
                    let point = curve
                        .as_ref()
                        .and_then(|c| c.point(mid).ok())
                        .unwrap_or(Point3::origin());
                    let both = is_face_pave(n0) && is_face_pave(n1);
                    engine
                        .table
                        .contacts_ef_mut()
                        .push(crate::ledger::ContactEf {
                            edge: cand.edge,
                            face: cand.face,
                            point,
                            edge_parameter: mid,
                            new_vertex: None,
                            common: Some(crate::ledger::CommonPart::Ride),
                        });
                    engine.table.add_interference(cand.edge, cand.face);
                    if both {
                        block_faces.entry(cand.seg).or_default().push(cand.face);
                    }
                }
                crate::ef::EfPart::Point { t, window } => {
                    let mut on_pave = [
                        is_in_range((range.0, shrunk.0), window, 5.0e-8),
                        is_in_range((shrunk.1, range.1), window, 5.0e-8),
                    ];
                    let bv = [is_face_pave(n0), is_face_pave(n1)];
                    // The line/plane arm widens the acceptance: either
                    // end suffices when both sit on face paves.
                    let both_paves = (on_pave[0] && on_pave[1])
                        || (cand.line_plane && (on_pave[0] || on_pave[1]));
                    if both_paves && bv[0] && bv[1] {
                        let point = curve
                            .as_ref()
                            .and_then(|c| c.point(t).ok())
                            .unwrap_or(Point3::origin());
                        engine
                            .table
                            .contacts_ef_mut()
                            .push(crate::ledger::ContactEf {
                                edge: cand.edge,
                                face: cand.face,
                                point,
                                edge_parameter: t,
                                new_vertex: None,
                                common: Some(crate::ledger::CommonPart::Ride),
                            });
                        engine.table.add_interference(cand.edge, cand.face);
                        block_faces.entry(cand.seg).or_default().push(cand.face);
                        continue;
                    }
                    if !splittable {
                        continue;
                    }
                    let endpoints = [n0, n1];
                    for (j, pave) in on_pave.iter_mut().enumerate() {
                        if *pave && !bv[j] {
                            *pave = force_vf(engine, endpoints[j], cand.face, fuzzy);
                        }
                    }
                    if on_pave[0] || on_pave[1] {
                        // Touching near a pave: grow the existing vertex
                        // when the meeting is real, then stop.
                        let pnew = curve
                            .as_ref()
                            .and_then(|c| c.point(t).ok())
                            .unwrap_or(Point3::origin());
                        let foot_dist =
                            compute_vf(engine, cand.face, pnew, 0.0, 0.0, -f64::INFINITY)
                                .map(|(_, _, d)| d)
                                .unwrap_or(f64::INFINITY);
                        if foot_dist < 1.0e-9 {
                            for (j, pave) in on_pave.iter().enumerate() {
                                if *pave {
                                    let v = endpoints[j];
                                    let dist = pdist(engine.table.vertex_point(v), pnew);
                                    let tol_v = engine.table.tolerance_of(v);
                                    let max_dist = if tol_v < 0.01 {
                                        (1.0e4 * tol_v).min(0.1)
                                    } else {
                                        1.0e4 * tol_v
                                    };
                                    if dist < max_dist {
                                        update_vertex(&mut engine.table, v, dist);
                                        engine.table.mark_avoid_extension(v);
                                    }
                                }
                            }
                        }
                        continue;
                    }
                    let pnew = curve
                        .as_ref()
                        .and_then(|c| c.point(t).ok())
                        .unwrap_or(Point3::origin());
                    let tol_e = engine.table.tolerance_of(cand.edge);
                    let tol_f = engine.table.tolerance_of(cand.face);
                    let vertex_tolerance = (tol_e + tol_f + 1.0e-12).max(tol_e.max(tol_f));
                    let mut tol_new = vertex_tolerance;
                    if cand.line_plane {
                        tol_new = tol_new.max(0.5 * (window.1 - window.0));
                    }
                    if !in_domain_tol(engine, cand.face, pnew, tol_new) {
                        continue;
                    }
                    let dup = on_v.iter().any(|&v| {
                        let sum = tol_new + engine.table.tolerance_of(v);
                        pdist_sq(pnew, engine.table.vertex_point(v)) < sum * sum
                    });
                    if dup {
                        continue;
                    }
                    engine
                        .table
                        .contacts_ef_mut()
                        .push(crate::ledger::ContactEf {
                            edge: cand.edge,
                            face: cand.face,
                            point: pnew,
                            edge_parameter: t,
                            new_vertex: None,
                            common: Some(crate::ledger::CommonPart::Point),
                        });
                    engine.table.add_interference(cand.edge, cand.face);
                    cpbs.push(Cpb {
                        point: pnew,
                        tolerance: tol_new,
                        vertex_tolerance,
                        s1: cand.seg,
                        s2: cand.seg,
                        contact: engine.table.contacts_ef().len() - 1,
                        is_ef: true,
                    });
                }
            }
        }
    }

    // The riding blocks join groups that carry their faces.
    for (seg, faces) in &block_faces {
        let gid = match engine.table.group_of(*seg) {
            Some(gid) => gid,
            None => engine.table.add_group_member(None, *seg),
        };
        engine.table.group_append_faces(gid, faces);
    }
    recompute_group_tolerances(engine);
    update_vertices_of_cb(&mut engine.table);
    perform_new_vertices(&mut engine.table, &mut cpbs, fuzzy);
    rebuild_face_info_in(engine, &touched);
}

/// The face's domain test at a tolerance (the reference's
/// IsPointInFace(point, face, tol)).
fn in_domain_tol(
    engine: &crate::engine::SplitEngine,
    face: RowId,
    point: Point3<f64>,
    tol: f64,
) -> bool {
    let row = engine.table.row(face);
    let Some(body) = engine.row_body(face) else {
        return false;
    };
    let Ok(geo) = body.face(ocad_topo::FaceId(row.source)) else {
        return false;
    };
    let Ok((u, v)) = crate::domain::surface_to_uv(&geo.surface, point) else {
        return false;
    };
    engine.point_in_domain_cached(
        face,
        u,
        v,
        &ocad_math::Tolerances {
            linear: tol,
            angular: 1.0e-12,
        },
    ) == Ok(crate::domain::DomainSide::Inside)
}

/// Rebuilds the IN bookkeeping of the touched faces from the contacts
/// (the reference's UpdateFaceInfoIn). The ON side is untouched: it
/// keeps the creation-time snapshot until the face/face refresh.
fn rebuild_face_info_in(engine: &mut crate::engine::SplitEngine, faces: &BTreeSet<RowId>) {
    for &f in faces {
        // Collect the IN members from the contacts first, then write.
        let mut in_v: Vec<RowId> = Vec::new();
        let mut in_b: Vec<SegmentId> = Vec::new();
        for ct in engine.table.contacts_vf() {
            if ct.face == f {
                in_v.push(engine.table.resolve_same_surface(ct.vertex));
            }
        }
        for ct in engine.table.contacts_ef() {
            if ct.face != f {
                continue;
            }
            if let Some(nv) = ct.new_vertex {
                in_v.push(engine.table.resolve_same_surface(nv));
            } else if ct.common == Some(crate::ledger::CommonPart::Ride) {
                // The riding segments sit in the groups carrying this
                // face.
                for &sid in engine.table.segments_of(ct.edge) {
                    let rep = engine.table.real_segment(sid);
                    if let Some(gid) = engine.table.group_of(rep) {
                        if engine.table.group(gid).faces.contains(&f) {
                            in_b.push(rep);
                        }
                    }
                }
            }
        }
        let sides = engine.table.sides_mut(f);
        sides.clear_in();
        for v in in_v {
            sides.vertices_in.insert(v);
        }
        for sid in in_b {
            sides.blocks_in.insert(sid);
        }
    }
}

// ---------------------------------------------------------------------------
// Forced edge/edge and edge/face passes
// ---------------------------------------------------------------------------

/// Projects a world point onto a face's surface: `(u, v, foot, distance)`.
fn project_on_face_surface(
    surface: &ocad_brep::Surface,
    p: Point3<f64>,
) -> Option<(f64, f64, Point3<f64>, f64)> {
    let (u, v) = crate::domain::surface_to_uv(surface, p).ok()?;
    let foot = crate::domain::uv_to_surface_point(surface, u, v).ok()?;
    Some((u, v, foot, pdist(p, foot)))
}

/// Forced edge/edge (§27.3): the post-repeat common-block pass. Pave
/// blocks sharing their bounding vertex pair are paired up and checked
/// for a riding common part (exactly one edge-type common part); each hit
/// records an edge/edge contact, marks the interference, and merges the
/// pair's common groups. Same-argument edge pairs are skipped unless the
/// shared vertices were acquired during the operation, as in the
/// reference.
fn phase_force_ee(engine: &mut crate::engine::SplitEngine) {
    let fuzzy = engine.table.tolerance().fuzzy.max(CONFUSION);
    let table = &mut engine.table;
    // Pave blocks initialize for every interfered source vertex first.
    let interfered_vertices: Vec<RowId> = (0..table.nb_source())
        .map(|i| RowId(i as u32))
        .filter(|&r| table.row(r).kind == RowKind::Vertex && table.is_interfered(r))
        .collect();
    for v in interfered_vertices {
        for e in table.edges_of_vertex(v).to_vec() {
            table.init_segments(e);
        }
    }
    // Group real pave blocks by their bounding vertex pair.
    struct Bucket {
        key: (u32, u32),
        pbs: Vec<SegmentId>,
    }
    let mut buckets: Vec<Bucket> = Vec::new();
    let mut fence: BTreeSet<u32> = BTreeSet::new();
    for i in 0..table.nb_source() {
        let e = RowId(i as u32);
        if table.row(e).kind != RowKind::Edge || table.row(e).flag.is_some() {
            continue;
        }
        let segs = table.segments_of(e).to_vec();
        for sid in segs {
            let pbr = table.real_segment(sid);
            if !fence.insert(pbr.0) {
                continue;
            }
            let (v1, v2) = table.segment(pbr).indices();
            let key = if v1.0 <= v2.0 {
                (v1.0, v2.0)
            } else {
                (v2.0, v1.0)
            };
            if let Some(bucket) = buckets.iter_mut().find(|b| b.key == key) {
                bucket.pbs.push(pbr);
            } else {
                buckets.push(Bucket {
                    key,
                    pbs: vec![pbr],
                });
            }
        }
    }
    struct ForcePair {
        pb1: SegmentId,
        pb2: SegmentId,
        fuzzy: f64,
    }
    let mut cands: Vec<ForcePair> = Vec::new();
    for bucket in &buckets {
        if bucket.pbs.len() < 2 {
            continue;
        }
        let v1 = RowId(bucket.key.0);
        let v2 = RowId(bucket.key.1);
        let tol_add = 2.0 * table.tolerance_of(v1).max(table.tolerance_of(v2));
        for i in 0..bucket.pbs.len() {
            for j in i + 1..bucket.pbs.len() {
                let pb1 = bucket.pbs[i];
                let pb2 = bucket.pbs[j];
                if let (Some(g1), Some(g2)) = (table.group_of(pb1), table.group_of(pb2))
                    && g1 == g2
                {
                    continue;
                }
                let e1 = table.segment(pb1).original_edge;
                let e2 = table.segment(pb2).original_edge;
                let r1 = table.row(e1).operand;
                let r2 = table.row(e2).operand;
                if r1 == r2 {
                    let v1_same = !table.is_new_row(v1) && table.row(v1).operand == r1;
                    let v2_same = !table.is_new_row(v2) && table.row(v2).operand == r2;
                    if v1_same || v2_same {
                        continue;
                    }
                }
                let (Some(c1), Some(c2)) =
                    (table.edge_curve(e1).cloned(), table.edge_curve(e2).cloned())
                else {
                    continue;
                };
                let (t11, t12) = table.segment(pb1).range();
                let mid1 = 0.5 * (t11 + t12);
                let Ok(pm) = c1.point(mid1) else {
                    continue;
                };
                let Ok(d1) = c1.derivative(mid1) else {
                    continue;
                };
                if d1.norm_squared() < 1.0e-300 {
                    continue;
                }
                let tgt1 = d1.normalize();
                let mut use_add_tol = true;
                if !(matches!(c1, Curve3::Line(_)) && matches!(c2, Curve3::Line(_))) {
                    let range2 = table.row(e2).edge_range.unwrap_or((0.0, 0.0));
                    let Some((t2, _)) = project_on_curve(&c2, range2, pm) else {
                        continue;
                    };
                    let Ok(d2) = c2.derivative(t2) else {
                        continue;
                    };
                    if d2.norm_squared() < 1.0e-300 {
                        continue;
                    }
                    if tgt1.dot(&d2.normalize()).abs() < 0.9063 {
                        use_add_tol = false;
                    }
                }
                let pair_fuzzy = if use_add_tol { fuzzy + tol_add } else { fuzzy };
                cands.push(ForcePair {
                    pb1,
                    pb2,
                    fuzzy: pair_fuzzy,
                });
            }
        }
    }
    struct Hit {
        pb1: SegmentId,
        pb2: SegmentId,
        e1: RowId,
        e2: RowId,
        point: Point3<f64>,
        param1: f64,
        param2: f64,
    }
    let mut hits: Vec<Hit> = Vec::new();
    for cand in &cands {
        let parts = intersect_segments(table, cand.pb1, cand.pb2, cand.fuzzy);
        if parts.len() != 1 || parts[0].kind != PrtKind::Ride {
            continue;
        }
        let part = &parts[0];
        let e1 = table.segment(cand.pb1).original_edge;
        let e2 = table.segment(cand.pb2).original_edge;
        let point = table
            .edge_curve(e1)
            .and_then(|c| c.point(part.t1).ok())
            .unwrap_or(Point3::origin());
        hits.push(Hit {
            pb1: cand.pb1,
            pb2: cand.pb2,
            e1,
            e2,
            point,
            param1: part.t1,
            param2: part.t2,
        });
    }
    for hit in hits {
        table.contacts_ee_mut().push(ContactEe {
            e1: hit.e1,
            e2: hit.e2,
            point: hit.point,
            param1: hit.param1,
            param2: hit.param2,
            new_vertex: None,
        });
        table.add_interference(hit.e1, hit.e2);
        table.merge_into_group(&[hit.pb1, hit.pb2]);
    }
    recompute_group_tolerances(engine);
}

/// Forced edge/face (§27.3): once the vertices have grown and unified,
/// pave blocks whose two vertices belong to a face's book and lie near
/// its surface are re-checked for a riding common part. The reference's
/// done fence skips pairs the regular edge/face phase already submitted
/// unless the endpoint distance adds tolerance beyond the edge and face
/// own tolerances. Each hit records the riding contact, marks the
/// interference, adds the pave block to the face's IN book, and appends
/// the face to the block's common group.
fn phase_force_ef(engine: &mut crate::engine::SplitEngine) {
    let fuzzy = engine.table.tolerance().fuzzy.max(CONFUSION);
    // Collect the real pave blocks of the source edges (first-seen order).
    let mut pbs: Vec<SegmentId> = Vec::new();
    let mut seen: BTreeSet<u32> = BTreeSet::new();
    for i in 0..engine.table.nb_source() {
        let e = RowId(i as u32);
        if engine.table.row(e).kind != RowKind::Edge || engine.table.row(e).flag.is_some() {
            continue;
        }
        for sid in engine.table.segments_of(e).to_vec() {
            let pbr = engine.table.real_segment(sid);
            if seen.insert(pbr.0) {
                pbs.push(pbr);
            }
        }
    }
    if pbs.is_empty() {
        return;
    }
    // Refresh missing or stale shrunk data before the box filter.
    let mut kept: Vec<(SegmentId, crate::ledger::Bounds)> = Vec::new();
    for pb in pbs {
        let seg = engine.table.segment(pb);
        let has = seg.has_shrunk_data();
        if !has || !valid_shrunk_data(&engine.table, pb) {
            let sr = compute_shrunk_range(&engine.table, pb);
            analyze_shrunk_data(&mut engine.table, pb, &sr);
        }
        let Some(bounds) = engine.table.segment(pb).shrunk_bounds else {
            continue;
        };
        kept.push((pb, bounds));
    }
    if kept.is_empty() {
        return;
    }
    struct ForceEfCand {
        edge: RowId,
        face: RowId,
        pb: SegmentId,
        fuzzy: f64,
    }
    let mut cands: Vec<ForceEfCand> = Vec::new();
    {
        let engine_ref: &crate::engine::SplitEngine = &*engine;
        let table = &engine_ref.table;
        for i in 0..table.nb_source() {
            let f = RowId(i as u32);
            if table.row(f).kind != RowKind::Face {
                continue;
            }
            let Some(sides) = table.sides_of(f) else {
                continue;
            };
            let face_vertices: BTreeSet<u32> = sides
                .vertices_on
                .iter()
                .chain(sides.vertices_in.iter())
                .chain(sides.vertices_sc.iter())
                .map(|v| v.0)
                .chain(
                    sides
                        .blocks_on
                        .iter()
                        .chain(sides.blocks_in.iter())
                        .chain(sides.blocks_sc.iter())
                        .flat_map(|&sid| {
                            let (v1, v2) = table.segment(sid).indices();
                            [v1.0, v2.0]
                        }),
                )
                .collect();
            let face_blocks: BTreeSet<SegmentId> = sides
                .blocks_on
                .iter()
                .chain(sides.blocks_in.iter())
                .chain(sides.blocks_sc.iter())
                .copied()
                .collect();
            let Some(surface) = engine_ref.face_surface(f) else {
                continue;
            };
            let row_f = table.row(f);
            let face_bounds = table.bounds_of(f);
            let tol_f = table.tolerance_of(f);
            for &(pb, pb_box) in &kept {
                if !bounds_overlap(&pb_box, &face_bounds) || face_blocks.contains(&pb) {
                    continue;
                }
                let (v1, v2) = table.segment(pb).indices();
                if !face_vertices.contains(&v1.0) || !face_vertices.contains(&v2.0) {
                    continue;
                }
                let seg = table.segment(pb);
                let attached = seg.edge.filter(|&e| e != seg.original_edge);
                let (n_e, has_attached) = match attached {
                    Some(e) => (e, true),
                    None => (seg.original_edge, false),
                };
                if !has_attached && table.row(n_e).operand == row_f.operand {
                    continue;
                }
                let Some(curve) = table.edge_curve(n_e).cloned() else {
                    continue;
                };
                let (ts1, ts2) = (seg.ts1, seg.ts2);
                let mid = (1.0 - 0.43213918) * ts1 + 0.43213918 * ts2;
                let Ok(p_on_e) = curve.point(mid) else {
                    continue;
                };
                let Ok(tgt) = curve.derivative(mid) else {
                    continue;
                };
                if tgt.norm_squared() < 1.0e-300 {
                    continue;
                }
                let Some((u, v, p_on_s, dist)) = project_on_face_surface(&surface, p_on_e) else {
                    continue;
                };
                let tol_check = 2.0 * table.tolerance_of(v1).max(table.tolerance_of(v2));
                if dist > tol_check + fuzzy {
                    continue;
                }
                let inside = engine_ref.point_in_domain_cached(
                    f,
                    u,
                    v,
                    &ocad_math::Tolerances {
                        linear: tol_f,
                        angular: 1.0e-12,
                    },
                ) == Ok(crate::domain::DomainSide::Inside);
                if !inside {
                    continue;
                }
                let tol_e = table.tolerance_of(n_e);
                let mut use_add_tol = true;
                let line = matches!(curve, Curve3::Line(_));
                let plane = matches!(surface, ocad_brep::Surface::Plane(_));
                if !(plane && line) {
                    let vf = p_on_e - p_on_s;
                    if vf.norm_squared() > 1.0e-300 {
                        let cos = vf.normalize().dot(&tgt.normalize()).abs();
                        if cos > 0.4226 {
                            use_add_tol = false;
                        }
                    }
                }
                let mut tol_add = 0.0;
                if use_add_tol {
                    for ts in [ts1, ts2] {
                        let Ok(p) = curve.point(ts) else {
                            continue;
                        };
                        if let Some((_, _, _, d)) = project_on_face_surface(&surface, p)
                            && d < tol_check
                            && d > tol_add
                        {
                            tol_add = d;
                        }
                    }
                    if tol_add > 0.0 {
                        tol_add -= tol_e + tol_f;
                        if tol_add < 0.0 {
                            tol_add = 0.0;
                        }
                    }
                }
                let mut intersects = tol_add > 0.0;
                if !intersects {
                    intersects = !engine_ref.ef_done.contains(&(f, pb));
                }
                if !intersects {
                    continue;
                }
                let fuzzy_solver = (fuzzy + tol_add).max(CONFUSION);
                cands.push(ForceEfCand {
                    edge: n_e,
                    face: f,
                    pb,
                    fuzzy: fuzzy_solver,
                });
            }
        }
    }
    let swept_by_face: BTreeMap<RowId, Option<crate::domain::SweptFaceDomain>> = {
        let mut map: BTreeMap<RowId, Option<crate::domain::SweptFaceDomain>> = BTreeMap::new();
        for cand in &cands {
            if map.contains_key(&cand.face) {
                continue;
            }
            let row = engine.table.row(cand.face);
            let swept = engine.bodies.get(row.operand as usize).and_then(|body| {
                crate::domain::SweptFaceDomain::new(body, ocad_topo::FaceId(row.source)).ok()
            });
            map.insert(cand.face, swept);
        }
        map
    };
    let spike = ocad_math::Tolerances::spike();
    for cand in cands {
        let Some(surface) = engine.face_surface(cand.face) else {
            continue;
        };
        let Some(curve) = engine.table.edge_curve(cand.edge).cloned() else {
            continue;
        };
        let range = engine.table.segment(cand.pb).range();
        let tol_e = engine.table.tolerance_of(cand.edge);
        let tol_f = engine.table.tolerance_of(cand.face);
        let row = engine.table.row(cand.face);
        let Some(body) = engine.row_body(cand.face) else {
            continue;
        };
        let face_id = ocad_topo::FaceId(row.source);
        let swept = swept_by_face
            .get(&cand.face)
            .and_then(|entry| entry.as_ref());
        let uv_window = swept.map(|d| d.parameter_bounds());
        let parts = {
            let domain = |u: f64, v: f64| match swept {
                Some(d) => matches!(
                    d.classify(u, v, &spike),
                    Ok(side) if side != crate::domain::DomainSide::Outside
                ),
                None => matches!(
                    crate::domain::point_in_domain(body, face_id, u, v, &spike),
                    Ok(side) if side != crate::domain::DomainSide::Outside
                ),
            };
            crate::ef::edge_face_parts_in(
                &curve,
                range,
                tol_e + tol_f + cand.fuzzy,
                &surface,
                uv_window,
                &domain,
            )
        };
        if parts.len() != 1 {
            continue;
        }
        let crate::ef::EfPart::Ride { window } = parts[0] else {
            continue;
        };
        let mid = 0.5 * (window.0 + window.1);
        let point = curve.point(mid).unwrap_or(Point3::origin());
        engine
            .table
            .contacts_ef_mut()
            .push(crate::ledger::ContactEf {
                edge: cand.edge,
                face: cand.face,
                point,
                edge_parameter: mid,
                new_vertex: None,
                common: Some(crate::ledger::CommonPart::Ride),
            });
        engine.table.add_interference(cand.edge, cand.face);
        engine.table.sides_mut(cand.face).blocks_in.insert(cand.pb);
        let gid = match engine.table.group_of(cand.pb) {
            Some(gid) => gid,
            None => engine.table.add_group_member(None, cand.pb),
        };
        engine.table.group_append_faces(gid, &[cand.face]);
    }
    recompute_group_tolerances(engine);
}

// ---------------------------------------------------------------------------
// Edge/edge phase helpers
// ---------------------------------------------------------------------------

/// The point-arm of the edge/edge phase (the reference's vertex branch):
/// the endpoint tolerance arms, the forced vertex/edge passes, the fused
/// vertex candidate, and the duplicate screen. Appends the contact and
/// the candidate when kept.
#[allow(clippy::too_many_arguments)]
fn vertex_arm(
    table: &mut SplitTable,
    s1: SegmentId,
    s2: SegmentId,
    e1: RowId,
    e2: RowId,
    part: &CommonPrt,
    modified: &mut BTreeSet<RowId>,
    cpbs: &mut Vec<Cpb>,
    contact_index: usize,
    fuzzy: f64,
) -> bool {
    let Some(win1) = segment_window(table, s1) else {
        return false;
    };
    let Some(win2) = segment_window(table, s2) else {
        return false;
    };
    if !win1.splittable || !win2.splittable {
        return false;
    }
    let t1 = part.t1;
    let t2 = part.t2;
    let tol = CONFUSION;
    let cr1 = part.r1;
    let cr2 = part.r2;
    let r11 = (win1.range.0, win1.shrunk.0);
    let r12 = (win1.shrunk.1, win1.range.1);
    let r21 = (win2.range.0, win2.shrunk.0);
    let r22 = (win2.shrunk.1, win2.range.1);
    let mut on = [
        on_pave(t1, r11, tol) || on_pave(r11.0, cr1, tol),
        on_pave(t1, r12, tol) || on_pave(r12.1, cr1, tol),
        on_pave(t2, r21, tol) || on_pave(r21.0, cr2, tol),
        on_pave(t2, r22, tol) || on_pave(r22.1, cr2, tol),
    ];
    let (n0, n1v, n2v, n3) = {
        let seg = table.segment(s1);
        let seg2 = table.segment(s2);
        (
            seg.first.vertex,
            seg.last.vertex,
            seg2.first.vertex,
            seg2.last.vertex,
        )
    };
    if (on[0] && on[2]) || (on[0] && on[3]) || (on[1] && on[2]) || (on[1] && on[3]) {
        // The crossing sits at both edges' endpoints: a touching.
        return false;
    }
    let endpoints = [n0, n1v, n2v, n3];
    let mut is_v_exists = false;
    for j in 0..4 {
        if !on[j] {
            continue;
        }
        let other = if j < 2 { s2 } else { s1 };
        on[j] = force_interf_ve(table, endpoints[j], other, modified, fuzzy);
        if on[j] {
            is_v_exists = true;
        }
    }
    // The candidate vertex: midpoint of the two curve points.
    let (Some(curve1), Some(curve2)) = (table.edge_curve(e1), table.edge_curve(e2)) else {
        return false;
    };
    let (Ok(p1), Ok(p2)) = (curve1.point(t1), curve2.point(t2)) else {
        return false;
    };
    let pnew = Point3::from((p1.coords + p2.coords) * 0.5);
    let vertex_tolerance = table.tolerance_of(e1).max(table.tolerance_of(e2)) + 0.5 * pdist(p1, p2);
    let mut tol_new = vertex_tolerance;
    if is_v_exists {
        if pdist(p1, p2) > INTERSECTION {
            return false;
        }
        for j in 0..4 {
            if !on[j] {
                continue;
            }
            let v = endpoints[j];
            let dist = pdist(table.vertex_point(v), pnew);
            update_vertex(table, v, dist);
        }
    }
    // The analytical mix bump: a line against a circle takes half the
    // line side's crossing window.
    if let Some(lr) = part.mix_line_range {
        tol_new = tol_new.max(0.5 * (lr.1 - lr.0));
    }
    // Duplicate screen: a candidate sitting on the other segment's
    // endpoint vertices is not a new crossing.
    let mut dup = false;
    for &v in &[n2v, n3] {
        let a = v.0 == n0.0 || v.0 == n1v.0;
        if !a {
            continue;
        }
        let px = table.vertex_point(v);
        let dtol = tol_new + table.tolerance_of(v);
        if pdist_sq(pnew, px) < 100.0 * dtol * dtol {
            dup = true;
            break;
        }
    }
    if dup {
        return false;
    }
    table.contacts_ee_mut().push(ContactEe {
        e1,
        e2,
        point: pnew,
        param1: t1,
        param2: t2,
        new_vertex: None,
    });
    table.add_interference(e1, e2);
    cpbs.push(Cpb {
        point: pnew,
        tolerance: tol_new,
        vertex_tolerance,
        s1,
        s2,
        contact: contact_index,
        is_ef: false,
    });
    true
}

/// The endpoint tolerance arm: inside the range, or within `tol` of
/// either end.
fn on_pave(t: f64, r: (f64, f64), tol: f64) -> bool {
    (t >= r.0 && t <= r.1) || (t - r.0).abs() <= tol || (t - r.1).abs() <= tol
}

/// Creates the common groups of the riding segment pairs (connected
/// components over the pair links, smallest original edge first; the
/// group tolerance arrives with the tolerance events, slice 3).
fn perform_common_blocks(table: &mut SplitTable, links: &BTreeMap<SegmentId, BTreeSet<SegmentId>>) {
    if links.is_empty() {
        return;
    }
    let mut visited: BTreeSet<SegmentId> = BTreeSet::new();
    for &k in links.keys() {
        if visited.contains(&k) {
            continue;
        }
        let mut members: Vec<SegmentId> = Vec::new();
        let mut queue = vec![k];
        while let Some(cur) = queue.pop() {
            if !visited.insert(cur) {
                continue;
            }
            members.push(cur);
            if let Some(nexts) = links.get(&cur) {
                for &n in nexts {
                    if !visited.contains(&n) {
                        queue.push(n);
                    }
                }
            }
        }
        if members.len() < 2 {
            continue;
        }
        let mut gid = None;
        for m in members {
            gid = Some(table.add_group_member(gid, m));
        }
        if let Some(gid) = gid {
            let tol = compute_tolerance_of_cb(table, gid, &|_| None);
            table.set_group_tolerance(gid, tol);
        }
    }
}

/// Fuses the crossing-vertex candidates into rows (the reference's
/// new-vertex pass): tolerance-sum clustering, one row per chain, the
/// contacts back-filled, and the cuts landed through the VE pass with
/// records off.
fn perform_new_vertices(table: &mut SplitTable, cpbs: &mut [Cpb], fuzzy: f64) {
    if cpbs.is_empty() {
        return;
    }
    // Cluster candidates whose spheres interfere.
    let mut links: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
    for i in 0..cpbs.len() {
        for j in i + 1..cpbs.len() {
            let sum = cpbs[i].tolerance + cpbs[j].tolerance + fuzzy;
            if pdist_sq(cpbs[i].point, cpbs[j].point) < sum * sum {
                links.entry(i).or_default().insert(j);
                links.entry(j).or_default().insert(i);
            }
        }
    }
    let mut chain_of: Vec<Option<usize>> = vec![None; cpbs.len()];
    let mut chains: Vec<Vec<usize>> = Vec::new();
    let mut visited: BTreeSet<usize> = BTreeSet::new();
    for i in 0..cpbs.len() {
        if visited.contains(&i) {
            continue;
        }
        let mut chain = vec![i];
        let mut queue = vec![i];
        while let Some(cur) = queue.pop() {
            if !visited.insert(cur) {
                continue;
            }
            if let Some(nexts) = links.get(&cur) {
                for &n in nexts {
                    if !visited.contains(&n) {
                        chain.push(n);
                        queue.push(n);
                    }
                }
            }
        }
        chain.sort();
        for &m in &chain {
            chain_of[m] = Some(chains.len());
        }
        chains.push(chain);
    }
    // One row per chain; contacts back-filled.
    let mut row_of: Vec<Option<RowId>> = vec![None; cpbs.len()];
    for chain in &chains {
        let spheres: Vec<(Point3<f64>, f64)> = chain
            .iter()
            .map(|&i| (cpbs[i].point, cpbs[i].vertex_tolerance))
            .collect();
        let (p, tol) = bounding_vertex(&spheres);
        let row = table.push_vertex(p, tol);
        for &i in chain {
            row_of[i] = Some(row);
            let contact = cpbs[i].contact;
            if cpbs[i].is_ef {
                table.contacts_ef_mut()[contact].new_vertex = Some(row);
            } else {
                table.contacts_ee_mut()[contact].new_vertex = Some(row);
            }
        }
    }
    // Segment-to-vertices map for the cut pass.
    let mut targets: BTreeMap<SegmentId, Vec<RowId>> = BTreeMap::new();
    for (i, cpb) in cpbs.iter().enumerate() {
        let Some(row) = row_of[i] else {
            continue;
        };
        targets.entry(cpb.s1).or_default().push(row);
        if cpb.s2 != cpb.s1 {
            targets.entry(cpb.s2).or_default().push(row);
        }
    }
    // The cut pass splits as it goes (the reference's intersect-VE tail).
    let modified = intersect_ve(table, &targets, false, fuzzy);
    if !modified.is_empty() {
        split_pave_blocks(table, &modified, false, fuzzy);
    }
}

/// A split-edge action collected during the table scan: either a single
/// pave block or a common block's representative block.
struct SplitAction {
    original_edge: RowId,
    segment: SegmentId,
    group: Option<GroupId>,
    paves: (RowId, RowId),
    range: (f64, f64),
    curve: Curve3,
}

/// Emits the split edges of the segment pools (the reference's
/// MakeSplitEdges, §27.3): degenerated edges and common groups with a
/// single-block edge are left in place (the representative block moves
/// to its front and the edge tolerance grows), single-block edges with
/// old endpoints stay bound to their source edge, and every other block
/// (or a group's representative) becomes a new edge row over its
/// parameter range.
fn phase_make_split_edges(engine: &mut crate::engine::SplitEngine) {
    engine.table.refine_face_info_in();
    engine.table.update_segments_with_sd_vertices();
    let mut seen_groups: BTreeSet<GroupId> = BTreeSet::new();
    let mut actions: Vec<SplitAction> = Vec::new();
    let mut skipped_cb: Vec<(GroupId, SegmentId, RowId)> = Vec::new();
    let mut bind_source: Vec<(SegmentId, RowId)> = Vec::new();
    {
        let table = &engine.table;
        for i in 0..table.nb_source() {
            let edge = RowId(i as u32);
            if table.row(edge).kind != RowKind::Edge || table.row(edge).flag.is_some() {
                continue;
            }
            let pool = table.segments_of(edge).to_vec();
            for sid in pool {
                let seg = table.segment(sid);
                let orig = seg.original_edge;
                if table.row(orig).flag.is_some() {
                    continue;
                }
                let gid = table.group_of(sid);
                if let Some(g) = gid
                    && !seen_groups.insert(g)
                {
                    continue;
                }
                let (v1, v2) = seg.indices();
                let both_old = !table.is_new_row(v1) && !table.is_new_row(v2);
                if both_old {
                    if let Some(g) = gid {
                        let mut chosen = None;
                        for &m in table.group(g).members() {
                            let me = table.segment(m).original_edge;
                            if table.segments_of(me).len() == 1 {
                                chosen = Some((m, me));
                                break;
                            }
                        }
                        if let Some((m, me)) = chosen {
                            skipped_cb.push((g, m, me));
                            continue;
                        }
                    } else if table.segments_of(orig).len() == 1 {
                        bind_source.push((sid, orig));
                        continue;
                    }
                }
                let (pb_sid, paves, range, pb_orig) = match gid {
                    Some(g) => {
                        let rep = table.group(g).representative().unwrap_or(sid);
                        let rseg = table.segment(rep);
                        let r1 = rseg.first;
                        let r2 = rseg.last;
                        (
                            rep,
                            (r1.vertex, r2.vertex),
                            (r1.parameter, r2.parameter),
                            rseg.original_edge,
                        )
                    }
                    None => {
                        let r1 = seg.first;
                        let r2 = seg.last;
                        (
                            sid,
                            (r1.vertex, r2.vertex),
                            (r1.parameter, r2.parameter),
                            orig,
                        )
                    }
                };
                let Some(curve) = table.edge_curve(pb_orig).cloned() else {
                    continue;
                };
                actions.push(SplitAction {
                    original_edge: pb_orig,
                    segment: pb_sid,
                    group: gid,
                    paves,
                    range,
                    curve,
                });
            }
        }
    }
    for (sid, orig) in bind_source {
        engine.table.segment_mut(sid).edge = Some(orig);
    }
    // Skipped common blocks move their single-block member to the front
    // and grow its edge/vertex tolerances.
    for (gid, member, edge) in skipped_cb {
        engine.table.set_group_representative(gid, member);
        let members = engine.table.group(gid).members().to_vec();
        let tol = {
            let table = &engine.table;
            let bodies = &engine.bodies;
            compute_tolerance_of_cb(table, gid, &|f| {
                let row = table.row(f);
                bodies
                    .get(row.operand as usize)?
                    .face(ocad_topo::FaceId(row.source))
                    .ok()
                    .map(|g| g.surface.clone())
            })
        };
        for &m in &members {
            engine.table.segment_mut(m).edge = Some(edge);
        }
        grow_edge_tolerance_and_vertices(&mut engine.table, edge, tol);
    }
    // Emit the split edges over the collected actions.
    for act in actions {
        let cb_tol = act.group.map(|gid| {
            let table = &engine.table;
            let bodies = &engine.bodies;
            compute_tolerance_of_cb(table, gid, &|f| {
                let row = table.row(f);
                bodies
                    .get(row.operand as usize)?
                    .face(ocad_topo::FaceId(row.source))
                    .ok()
                    .map(|g| g.surface.clone())
            })
        });
        let initial_tol = engine.table.tolerance_of(act.original_edge);
        let low_high = if act.range.0 <= act.range.1 {
            (act.paves.0, act.paves.1)
        } else {
            (act.paves.1, act.paves.0)
        };
        let range = if act.range.0 <= act.range.1 {
            act.range
        } else {
            (act.range.1, act.range.0)
        };
        let Ok(new_row) =
            engine
                .table
                .push_split_edge(act.curve, range, low_high.0, low_high.1, initial_tol)
        else {
            continue;
        };
        if let Some(tol) = cb_tol {
            grow_edge_tolerance_and_vertices(&mut engine.table, new_row, tol);
        }
        match act.group {
            Some(gid) => {
                let members = engine.table.group(gid).members().to_vec();
                for m in members {
                    engine.table.segment_mut(m).edge = Some(new_row);
                }
            }
            None => {
                engine.table.segment_mut(act.segment).edge = Some(new_row);
            }
        }
    }
}

/// Grows an edge row's tolerance and propagates it to its vertex
/// sub-shapes (the reference's UpdateEdgeTolerance).
fn grow_edge_tolerance_and_vertices(table: &mut SplitTable, edge: RowId, tol: f64) {
    table.grow_edge_tolerance(edge, tol);
    let verts: Vec<RowId> = table
        .row(edge)
        .sub_rows
        .iter()
        .copied()
        .filter(|&r| table.row(r).kind == RowKind::Vertex)
        .collect();
    for v in verts {
        update_vertex(table, v, tol);
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::engine::{Phase, SplitEngine};

    #[test]
    fn a_line_beside_the_circles_plane_misses_its_rim() {
        let circle = Circle3::try_new(Point3::origin(), Vector3::x(), Vector3::y(), 1.0).unwrap();
        // The unit sphere is met at (0, 0, 1), the circle nowhere.
        let above = Line3::try_new(Point3::new(-2.0, 0.0, 1.0), Vector3::x()).unwrap();
        let across = Line3::try_new(Point3::new(-2.0, 0.0, 0.0), Vector3::x()).unwrap();
        let hits = |line: &Line3| {
            intersect_line_circle(line, (0.0, 4.0), 1e-7, &circle, (0.0, 6.0), 1e-7).len()
        };
        assert_eq!((hits(&above), hits(&across)), (0, 2));
    }

    #[test]
    fn a_vertex_lands_on_the_stretch_its_edge_runs_over() {
        // The arc runs on past a full turn of its ellipse.
        let ellipse =
            ocad_geom::Ellipse3::try_new(Point3::origin(), Vector3::x(), Vector3::y(), 3.0, 1.0)
                .unwrap();
        let curve = Curve3::Ellipse(ellipse);
        let (t, _) = project_on_curve(&curve, (6.6, 7.5), curve.point(7.2).unwrap()).unwrap();
        assert!((t - 7.2).abs() < 1.0e-9, "{t}");
        let hyperbola =
            ocad_geom::Hyperbola3::try_new(Point3::origin(), Vector3::x(), Vector3::y(), 2.0, 1.0)
                .unwrap();
        let curve = Curve3::Hyperbola(hyperbola);
        let (t, _) = project_on_curve(&curve, (-0.3, 0.1), curve.point(-0.05).unwrap()).unwrap();
        assert!((t + 0.05).abs() < 1.0e-9, "{t}");
    }
    use crate::ledger::SplitTolerance;
    use ocad_build::prim;
    use ocad_math::Rigid3;

    fn load(a: &ocad_brep::Body, b: &ocad_brep::Body) -> SplitEngine {
        SplitEngine::load(
            a,
            b,
            SplitTolerance {
                vertex: 1.0e-7,
                fuzzy: 0.0,
            },
        )
        .unwrap()
    }

    #[test]
    fn repeat_intersection_reruns_vertex_face_on_grown_vertices() {
        // A thin slab spans x in [1 - 2.5e-7, 1]; the small box's left face
        // sits at x = 1 + 1e-7, so its four corners project into the
        // slab's near face at distance 1e-7 and grow their tolerance to
        // 2e-7 in the vertex/face phase. The second slab face sits 3.5e-7
        // away: outside the initial band (3e-7) but inside the grown one
        // (4e-7), so the bounded repeat pass records the four extra
        // vertex/face contacts and nothing else changes.
        let a = prim::box_solid([1.0 - 2.5e-7, -1.0, -1.0], 2.5e-7, 3.0, 3.0).unwrap();
        let b = prim::box_solid([1.0 + 1.0e-7, 0.5, 0.5], 0.5, 0.5, 0.5).unwrap();
        let mut at_ef = load(&a, &b);
        at_ef.stop_after = Some(Phase::Ef);
        let ef_summary = at_ef.run().unwrap().summaries.last().unwrap().1.clone();
        assert_eq!(ef_summary.n_vf, 4);
        let mut at_repeat = load(&a, &b);
        at_repeat.stop_after = Some(Phase::RepeatIntersection);
        let repeat_summary = at_repeat.run().unwrap().summaries.last().unwrap().1.clone();
        assert_eq!(repeat_summary.n_vf, 8);
        assert_eq!(repeat_summary.n_vv, ef_summary.n_vv);
        assert_eq!(repeat_summary.n_ve, ef_summary.n_ve);
        assert_eq!(repeat_summary.n_ee, ef_summary.n_ee);
        assert_eq!(repeat_summary.n_ef, ef_summary.n_ef);
        assert_eq!(repeat_summary.n_segments, ef_summary.n_segments);
        let grown = repeat_summary
            .vertices
            .iter()
            .filter(|v| (v.tolerance - 4.5e-7).abs() < 1.0e-12)
            .count();
        assert_eq!(grown, 4, "the four corners grew to dist + face tolerance");
    }

    #[test]
    fn repeat_intersection_re_fuses_increased_same_surface_vertices() {
        // Two boxes with one rotated by 45 degrees share four corner
        // pairs fused by the vertex/vertex phase into new rows. Growing
        // one fused row's tolerance and marking it increased makes the
        // repeat pass re-fuse its two source vertices together with the
        // surviving target row: the point moves to the three-sphere mean
        // and the tolerance covers the grown sphere. The fused row is
        // first moved off its sources' midpoint, or the mean would be
        // where it already is.
        let side = std::f64::consts::FRAC_1_SQRT_2;
        let s1 = prim::box_solid([0.0; 3], side, side, 1.0).unwrap();
        let rot: nalgebra::Matrix3<f64> = nalgebra::Rotation3::from_axis_angle(
            &nalgebra::Unit::new_normalize(nalgebra::Vector3::new(0.0, 0.0, 1.0)),
            45.0f64.to_radians(),
        )
        .into_inner();
        let a = ocad_build::transformed_body(&s1, &Rigid3::new(rot, nalgebra::Vector3::zeros()));
        let b = prim::box_solid([0.0; 3], 1.0, 1.0, 1.0).unwrap();
        let mut engine = load(&a, &b);
        engine.stop_after = Some(Phase::Ef);
        let _ = engine.run().unwrap();
        let pair = (0..engine.table.nb_source())
            .map(|i| RowId(i as u32))
            .filter(|&r| engine.table.row(r).kind == RowKind::Vertex)
            .find_map(|row| {
                let sd = engine.table.resolve_same_surface(row);
                if sd == row {
                    return None;
                }
                let p = engine.table.vertex_point(row);
                (0..engine.table.nb_source())
                    .map(|j| RowId(j as u32))
                    .filter(|&other| other != row)
                    .find_map(|other| {
                        if engine.table.row(other).kind != RowKind::Vertex
                            || engine.table.resolve_same_surface(other) != sd
                        {
                            return None;
                        }
                        let q = engine.table.vertex_point(other);
                        if (p - q).norm() > 0.0 {
                            Some((row, other, sd))
                        } else {
                            None
                        }
                    })
            })
            .expect("a fused corner pair with distinct points");
        let (row, other, target) = pair;
        let grown = 1.1e-6;
        update_vertex(&mut engine.table, target, grown);
        assert!(engine.table.is_increased(target));
        let pa = engine.table.vertex_point(row);
        let pb = engine.table.vertex_point(other);
        let old_target =
            engine.table.vertex_point(target) + nalgebra::Vector3::new(3.0e-7, 0.0, 0.0);
        engine.table.set_vertex_point(target, old_target, grown);
        phase_repeat_intersection(&mut engine);
        let new_target = engine
            .table
            .vertex_point(engine.table.resolve_same_surface(row));
        let expected = Point3::from((pa.coords + old_target.coords + pb.coords) / 3.0);
        assert!(
            (new_target - expected).norm() < 1.0e-14,
            "three-sphere mean: got {new_target:?}, expected {expected:?}"
        );
        assert!((new_target - old_target).norm() > 1.0e-7);
        assert!(engine.table.tolerance_of(target) >= grown);
    }

    #[test]
    fn force_edge_edge_records_riding_pairs_after_tolerance_growth() {
        // Two boxes overlap by 2.5e-7 in x. Their four corner pairs merge
        // in the vertex/vertex phase (distance below the 3e-7 coincidence
        // sum), so the vertical edges at x = 1 and x = 1 - 2.5e-7 end up
        // sharing both bounding vertex rows while lying 2.5e-7 apart.
        // The regular edge/edge pass leaves them alone; the forced pass
        // widens the edge fuzzy by twice the fused vertex tolerance
        // (2.25e-7), finds the four riding pairs, and merges their groups.
        let a = prim::box_solid([0.0; 3], 1.0, 1.0, 1.0).unwrap();
        let b = prim::box_solid([1.0 - 2.5e-7, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let mut at_repeat = load(&a, &b);
        at_repeat.stop_after = Some(Phase::RepeatIntersection);
        let before = at_repeat.run().unwrap().summaries.last().unwrap().1.clone();
        assert_eq!(before.n_ee, 0);
        let mut at_force = load(&a, &b);
        at_force.stop_after = Some(Phase::ForceEe);
        let after = at_force.run().unwrap().summaries.last().unwrap().1.clone();
        assert_eq!(after.n_ee, 4);
        assert_eq!(after.n_vv, before.n_vv);
        assert_eq!(after.n_vf, before.n_vf);
        assert_eq!(after.n_ef, before.n_ef);
        assert_eq!(after.n_segments, before.n_segments);
        let mut pairs: Vec<(usize, usize, usize, usize)> = at_force
            .table
            .contacts_ee()
            .iter()
            .map(|c| {
                let e1 = at_force.table.row(c.e1);
                let e2 = at_force.table.row(c.e2);
                (
                    e1.operand as usize,
                    e1.source as usize,
                    e2.operand as usize,
                    e2.source as usize,
                )
            })
            .collect();
        pairs.sort();
        assert_eq!(
            pairs,
            vec![(0, 4, 1, 0), (0, 5, 1, 1), (0, 6, 1, 2), (0, 7, 1, 3)]
        );
        for c in at_force.table.contacts_ee() {
            let s1 = at_force.table.segments_of(c.e1)[0];
            let s2 = at_force.table.segments_of(c.e2)[0];
            let g1 = at_force
                .table
                .group_of(s1)
                .expect("riding pair joins a common group");
            assert_eq!(Some(g1), at_force.table.group_of(s2));
            assert!(
                !at_force.table.group(g1).faces.is_empty(),
                "the merged group keeps the shared faces"
            );
        }
    }

    #[test]
    fn common_block_tolerance_covers_member_edges_and_host_faces() {
        // A is the unit box at the origin; B is the same box lifted by
        // gap along z. A horizontal edge at z = 0 and B's z = gap face
        // sit exactly gap apart, so the common-block tolerance grows to
        // the edge/face tolerance plus the gap.
        let gap = 0.01;
        let a = prim::box_solid([0.0; 3], 1.0, 1.0, 1.0).unwrap();
        let b0 = prim::box_solid([0.0; 3], 1.0, 1.0, 1.0).unwrap();
        let b = ocad_build::transformed_body(
            &b0,
            &Rigid3::new(nalgebra::Matrix3::identity(), Vector3::new(0.0, 0.0, gap)),
        );
        let choose_edge = |engine: &SplitEngine| -> u32 {
            for i in 0..engine.table.nb_source() {
                let r = RowId(i as u32);
                let row = engine.table.row(r);
                if row.kind != RowKind::Edge || row.operand != 0 {
                    continue;
                }
                let (Some(curve), Some((t0, t1))) = (engine.table.edge_curve(r), row.edge_range)
                else {
                    continue;
                };
                let (Ok(p0), Ok(p1)) = (curve.point(t0), curve.point(t1)) else {
                    continue;
                };
                let horizontal = (p0.z.abs() < 1.0e-12 && p1.z.abs() < 1.0e-12)
                    || ((p0.z - 1.0).abs() < 1.0e-12 && (p1.z - 1.0).abs() < 1.0e-12);
                if horizontal && p0.z.abs() < 1.0e-12 && (p0 - p1).norm() > 0.5 {
                    return row.source;
                }
            }
            panic!("a horizontal box edge at z = 0");
        };

        // Face arm: one member and B's z = gap face.
        let mut engine = load(&a, &b);
        let src = choose_edge(&engine);
        let e_a = engine.table.edge_row(0, ocad_topo::EdgeId(src));
        let e_b = engine.table.edge_row(1, ocad_topo::EdgeId(src));
        engine.table.init_segments(e_a);
        engine.table.init_segments(e_b);
        let sa = engine.table.segments_of(e_a)[0];
        let face_b = (0..engine.table.nb_source())
            .map(|i| RowId(i as u32))
            .find(|&r| {
                let row = engine.table.row(r);
                if row.kind != RowKind::Face || row.operand != 1 {
                    return false;
                }
                let Ok(geo) = engine.bodies[1].face(ocad_topo::FaceId(row.source)) else {
                    return false;
                };
                match &geo.surface {
                    ocad_brep::Surface::Plane(pl) => {
                        pl.normal().z.abs() > 0.99 && (pl.origin().z - gap).abs() < 1.0e-12
                    }
                    _ => false,
                }
            })
            .expect("B's face at z = gap");
        let gid = engine.table.add_group_member(None, sa);
        recompute_group_tolerances(&mut engine);
        let tol_edge_only = engine.table.group(gid).tolerance;
        assert!(
            (tol_edge_only - engine.table.tolerance_of(e_a)).abs() < 1.0e-15,
            "a lone member without faces keeps the edge tolerance"
        );
        engine.table.group_append_faces(gid, &[face_b]);
        recompute_group_tolerances(&mut engine);
        let tol_face = engine.table.group(gid).tolerance;
        let expected_face = engine.table.tolerance_of(face_b) + gap;
        assert!(
            (tol_face - expected_face).abs() < 1.0e-9,
            "face term: got {tol_face}, expected {expected_face}"
        );
        let (v1, v2) = engine.table.segment(sa).indices();
        update_vertices_of_cb(&mut engine.table);
        for v in [v1, v2] {
            assert!(
                (engine.table.tolerance_of(v) - tol_face).abs() < 1.0e-12,
                "the representative endpoint grows to the group tolerance"
            );
        }

        // Edge arm: two members and no faces.
        let mut engine = load(&a, &b);
        let src = choose_edge(&engine);
        let e_a = engine.table.edge_row(0, ocad_topo::EdgeId(src));
        let e_b = engine.table.edge_row(1, ocad_topo::EdgeId(src));
        engine.table.init_segments(e_a);
        engine.table.init_segments(e_b);
        let sa = engine.table.segments_of(e_a)[0];
        let sb = engine.table.segments_of(e_b)[0];
        let gid = engine.table.add_group_member(None, sa);
        engine.table.add_group_member(Some(gid), sb);
        recompute_group_tolerances(&mut engine);
        let tol_edge = engine.table.group(gid).tolerance;
        let expected_edge = engine.table.tolerance_of(e_b) + gap;
        assert!(
            (tol_edge - expected_edge).abs() < 1.0e-9,
            "edge term: got {tol_edge}, expected {expected_edge}"
        );
        let (v1, v2) = engine.table.segment(sa).indices();
        update_vertices_of_cb(&mut engine.table);
        for v in [v1, v2] {
            assert!(
                (engine.table.tolerance_of(v) - tol_edge).abs() < 1.0e-12,
                "both representative endpoints grow to the group tolerance"
            );
        }
    }

    #[test]
    fn make_split_edges_emits_rows_and_binds_every_segment() {
        // Two overlapping boxes intersect through all three axes: the
        // split-edge phase emits one new edge row per split block, keeps
        // the segment/interference counts, and leaves every pooled
        // segment bound to an existing edge row.
        let a = prim::box_solid([0.0; 3], 1.0, 1.0, 1.0).unwrap();
        let b = prim::box_solid([0.5, 0.25, 0.75], 1.0, 1.0, 1.0).unwrap();
        let mut at_ff = load(&a, &b);
        at_ff.stop_after = Some(Phase::Ff);
        let before = at_ff.run().unwrap().summaries.last().unwrap().1.clone();
        let mut at_split = load(&a, &b);
        at_split.stop_after = Some(Phase::MakeSplitEdges);
        let report = at_split.run().unwrap();
        let after = report.summaries.last().unwrap().1.clone();
        assert!(after.counts.n_new_e > 0);
        assert_eq!(after.counts.n_e, before.counts.n_e + after.counts.n_new_e);
        assert_eq!(after.counts.n_v, before.counts.n_v);
        assert_eq!(after.counts.n_new_v, before.counts.n_new_v);
        assert_eq!(after.n_segments, before.n_segments);
        assert_eq!(after.n_ff, before.n_ff);
        assert_eq!(after.n_ee, before.n_ee);
        assert_eq!(after.n_ef, before.n_ef);
        let new_edges: Vec<RowId> = (at_split.table.nb_source() as u32
            ..at_split.table.nb_rows() as u32)
            .map(RowId)
            .filter(|&r| {
                at_split.table.row(r).kind == RowKind::Edge && at_split.table.is_new_row(r)
            })
            .collect();
        assert_eq!(new_edges.len(), after.counts.n_new_e);
        for &e in &new_edges {
            let row = at_split.table.row(e);
            assert!(row.curve.is_some() && row.edge_range.is_some());
            assert!(!row.sub_rows.is_empty());
            let (t0, t1) = row.edge_range.unwrap();
            assert!(t0 <= t1);
        }
        for i in 0..at_split.table.nb_source() {
            let edge = RowId(i as u32);
            if at_split.table.row(edge).kind != RowKind::Edge {
                continue;
            }
            for &sid in at_split.table.segments_of(edge) {
                let bound = at_split
                    .table
                    .segment(sid)
                    .edge
                    .expect("every pooled segment carries a split or source edge");
                assert_eq!(at_split.table.row(bound).kind, RowKind::Edge);
            }
        }
    }

    #[test]
    fn force_edge_face_records_riding_pairs_reached_by_grown_tolerance() {
        // The thin-slab case from the repeat test: after the four corners
        // grow to 4.5e-7, the slab's far face is within the forced
        // edge/face criteria (1e-7 + 1e-7 + (1e-7 + 1.5e-7) = 4.5e-7 for
        // the 3.5e-7 gap), so the forced pass adds the four riding
        // contacts and registers the blocks in that face's IN book.
        let a = prim::box_solid([1.0 - 2.5e-7, -1.0, -1.0], 2.5e-7, 3.0, 3.0).unwrap();
        let b = prim::box_solid([1.0 + 1.0e-7, 0.5, 0.5], 0.5, 0.5, 0.5).unwrap();
        let mut at_repeat = load(&a, &b);
        at_repeat.stop_after = Some(Phase::RepeatIntersection);
        let before = at_repeat.run().unwrap().summaries.last().unwrap().1.clone();
        assert_eq!(before.n_ef, 4);
        let mut at_force = load(&a, &b);
        at_force.stop_after = Some(Phase::ForceEf);
        let report = at_force.run().unwrap();
        let after = report.summaries.last().unwrap().1.clone();
        assert_eq!(after.n_ef, 8);
        assert_eq!(after.n_vv, before.n_vv);
        assert_eq!(after.n_ve, before.n_ve);
        assert_eq!(after.n_vf, before.n_vf);
        assert_eq!(after.n_ee, before.n_ee);
        let contacts = at_force.table.contacts_ef();
        assert_eq!(contacts.len(), 8);
        let extra = &contacts[4..];
        let face = extra[0].face;
        for c in extra {
            assert_eq!(c.face, face);
            assert_eq!(
                c.common,
                Some(crate::ledger::CommonPart::Ride),
                "the forced hit is a riding common part"
            );
            assert!(c.new_vertex.is_none());
            assert_eq!(at_force.table.row(c.edge).operand, 1);
        }
        assert!(
            !at_force
                .table
                .sides_of(face)
                .expect("face sides exist")
                .blocks_in
                .is_empty()
        );
    }
}
