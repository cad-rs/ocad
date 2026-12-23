//! Boolean builder stage snapshots (the second stage of the boolean
//! pipeline).
//!
//! The intersection stage (`ocad_topoalgo::SplitEngine`) freezes the split
//! table; the builder turns that table into the result body through the
//! reference stage sequence. This module owns the staged contract: one
//! [`StageSnapshot`] per reference stage carries the frozen DS counts and
//! the result topology counts accumulated at that boundary.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_build::BodyBuilder;
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, SolidId, VertexId};
use ocad_topoalgo::{
    ClassifyCache, PointClass, SplitEngine, SplitTolerance, classify_point_cached,
    classify_point_in_body, point_in_domain, surface_to_uv,
};

use crate::boolean::{BoolError, BoolOp, Side, all_regions, split_table_to_split};

/// The builder stages in execution order. The labels are the reference
/// stage names — the alignment contract's interface literals.
pub const STAGE_ORDER: [&str; 10] = [
    "after_FillImagesVertices",
    "after_FillImagesEdges",
    "after_BuildResultWire",
    "after_FillImagesFaces",
    "after_BuildResultShell",
    "after_FillImagesSolids",
    "after_BuildResultCompSolid",
    "after_FillImagesCompounds",
    "after_PrepareHistory",
    "after_PostTreat",
];

/// One builder stage snapshot: the frozen DS counts plus the result
/// topology counts at the stage boundary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StageSnapshot {
    /// One-based stage index (`1..=10`).
    pub stage: u8,
    /// Reference stage label.
    pub stage_name: &'static str,
    /// DS vertex count.
    pub n_ds_vertices: usize,
    /// DS edge count.
    pub n_ds_edges: usize,
    /// DS face count.
    pub n_ds_faces: usize,
    /// Pooled pave-block (segment) total.
    pub n_ds_pave_blocks: usize,
    /// Section curve count.
    pub n_ds_intersection_curves: usize,
    /// Face/face contact count.
    pub n_ds_interf_ff: usize,
    /// Result vertex count.
    pub n_brep_vertices: usize,
    /// Result edge count.
    pub n_brep_edges: usize,
    /// Result face count.
    pub n_brep_faces: usize,
    /// Result shell count.
    pub n_brep_shells: usize,
    /// Result solid count.
    pub n_brep_solids: usize,
}

/// Stage-by-stage builder over a finished split engine.
#[derive(Debug, Clone, Copy)]
pub struct Builder<'a> {
    engine: &'a SplitEngine,
    /// Boolean operation being built.
    pub operation: BoolOp,
    /// Tolerances the build runs under.
    pub tolerance: Tolerances,
}

impl<'a> Builder<'a> {
    /// Creates a builder over the intersection stage's split table.
    pub fn new(engine: &'a SplitEngine, operation: BoolOp, tolerance: Tolerances) -> Self {
        Self {
            engine,
            operation,
            tolerance,
        }
    }

    /// Runs the builder pipeline stage by stage and returns the result
    /// body with one snapshot per stage.
    pub fn build_with_history_stage_by_stage(
        &self,
    ) -> Result<(Body, Vec<StageSnapshot>), BoolError> {
        let summary = self.engine.summary();
        let fuse = build_general_fuse(self.engine, &self.tolerance)?;
        let general_counts = topology_counts(&fuse.body);
        let result = build_boolean_result(&fuse, self.operation, &self.tolerance)?;
        let final_counts = topology_counts(&result);
        let empty_counts = (0usize, 0usize, 0usize, 0usize, 0usize);
        let stages = STAGE_ORDER
            .iter()
            .enumerate()
            .map(|(index, stage_name)| {
                let (v, e, f, sh, so) = match index {
                    0..=4 => empty_counts,
                    5..=7 => general_counts,
                    _ => final_counts,
                };
                StageSnapshot {
                    stage: index as u8 + 1,
                    stage_name,
                    n_ds_vertices: summary.counts.n_v,
                    n_ds_edges: summary.counts.n_e,
                    n_ds_faces: summary.counts.n_f,
                    n_ds_pave_blocks: summary.n_segments,
                    n_ds_intersection_curves: summary.n_curves,
                    n_ds_interf_ff: summary.n_ff,
                    n_brep_vertices: v,
                    n_brep_edges: e,
                    n_brep_faces: f,
                    n_brep_shells: sh,
                    n_brep_solids: so,
                }
            })
            .collect();
        Ok((result, stages))
    }
}

/// Runs the reference two-stage boolean pipeline over two solid bodies:
/// the split engine phases refine the intersection table, then the staged
/// builder selects and reconstructs the result body.
pub fn boolean_with_builder(
    op: BoolOp,
    a: &Body,
    b: &Body,
    t: &Tolerances,
) -> Result<Body, BoolError> {
    if a.topo().len_solids() == 0 || b.topo().len_solids() == 0 {
        let body = crate::boolean::boolean(op, a, b, t)?;
        let shell_inputs = (a.topo().len_solids() == 0 && a.topo().len_shells() > 0)
            || (b.topo().len_solids() == 0 && b.topo().len_shells() > 0);
        if shell_inputs
            && body.topo().len_faces() > 0
            && body.topo().len_shells() == 0
            && body.topo().len_solids() == 0
        {
            return Ok(wrap_open_shells(body, t));
        }
        return Ok(body);
    }
    if let Some((origin, normal)) = halfspace_plane(b) {
        return clip_by_halfspace_plane(op, a, origin, normal, t, true);
    }
    if let Some((origin, normal)) = halfspace_plane(a) {
        return clip_by_halfspace_plane(op, b, origin, normal, t, false);
    }
    if let Some(body) = crate::boolean::same_carrier_solid_containment(op, a, b, t) {
        return Ok(body);
    }
    if crate::boolean::shares_sphere_carrier(a, b) {
        return crate::boolean::boolean(op, a, b, t);
    }
    let mut engine = SplitEngine::load(
        a,
        b,
        SplitTolerance {
            vertex: 1.0e-7,
            fuzzy: 0.0,
        },
    )
    .map_err(|e| BoolError::InvalidResult(format!("split table rejected: {e}")))?;
    engine
        .run()
        .map_err(|e| BoolError::InvalidResult(format!("split engine rejected: {e}")))?;
    if crate::trace::channel_enabled("engine") {
        let report = engine.summary_json(ocad_topoalgo::engine::Phase::ProcessDe, "boolean", 0);
        for line in report.lines() {
            crate::trace!("engine", "{line}");
        }
    }
    let (body, _stages) = Builder::new(&engine, op, *t).build_with_history_stage_by_stage()?;
    Ok(crate::blend::reorder_reference_body(
        &body,
        &[a, b],
        Some((0, FaceId(0))),
        None,
    ))
}

/// The plane and outward normal of a one-face solid (the `halfspace`
/// command's open solid), when its face is planar.
fn halfspace_plane(body: &Body) -> Option<(Point3<f64>, Vector3<f64>)> {
    let topo = body.topo();
    if topo.len_solids() != 1 || topo.len_faces() != 1 {
        return None;
    }
    let solid = body.solid(SolidId(0)).ok()?;
    if !solid.voids.is_empty() {
        return None;
    }
    let uses = topo.shell_faces(solid.shell)?;
    if uses.len() != 1 {
        return None;
    }
    let use_ = uses[0];
    let geometry = body.face(use_.face).ok()?;
    let plane = match &geometry.surface {
        Surface::Plane(plane) => plane.clone(),
        Surface::Spline(spline) => spline.plane_carrier()?,
        Surface::Extrusion(extrusion) => extrusion
            .as_plane()
            .or_else(|| extrusion.as_plane_geometric())?,
        _ => return None,
    };
    let effective = geometry.sense ^ !use_.sense.is_forward();
    let normal = if effective {
        plane.normal()
    } else {
        -plane.normal()
    };
    Some((plane.origin(), normal))
}

/// Clips `operand` by the half-space bounded by the plane (material on the
/// negative side of `normal`) through a covering box solid: the reference
/// boolean treats the open half-space solid as an unbounded operand, so the
/// covering faces lie outside the operand and fall away from the result.
fn clip_by_halfspace_plane(
    op: BoolOp,
    operand: &Body,
    origin: Point3<f64>,
    normal: Vector3<f64>,
    t: &Tolerances,
    halfspace_is_right: bool,
) -> Result<Body, BoolError> {
    let op = match op {
        BoolOp::Common => BoolOp::Common,
        BoolOp::Cut if halfspace_is_right => BoolOp::Cut,
        _ => {
            return Err(BoolError::UnsupportedGeometry(
                "halfspace operand in this boolean".into(),
            ));
        }
    };
    if normal.norm() <= 1.0e-14 {
        return Err(BoolError::UnsupportedGeometry(
            "degenerate halfspace plane".into(),
        ));
    }
    let n = normal.normalize();
    let x_dir = if n.x.abs() < 0.9 {
        n.cross(&Vector3::new(1.0, 0.0, 0.0)).normalize()
    } else {
        n.cross(&Vector3::new(0.0, 1.0, 0.0)).normalize()
    };
    let y_dir = n.cross(&x_dir).normalize();
    // Local frame coordinates of all operand samples.
    let mut xmin = f64::INFINITY;
    let mut xmax = f64::NEG_INFINITY;
    let mut ymin = f64::INFINITY;
    let mut ymax = f64::NEG_INFINITY;
    let mut zmin = f64::INFINITY;
    let mut zmax = f64::NEG_INFINITY;
    let mut add = |p: Point3<f64>| {
        let rel = p - origin;
        let lx = rel.dot(&x_dir);
        let ly = rel.dot(&y_dir);
        let lz = rel.dot(&n);
        xmin = xmin.min(lx);
        xmax = xmax.max(lx);
        ymin = ymin.min(ly);
        ymax = ymax.max(ly);
        zmin = zmin.min(lz);
        zmax = zmax.max(lz);
    };
    let topo = operand.topo();
    for vi in 0..topo.len_vertices() as u32 {
        if let Ok(p) = operand.point(VertexId(vi)) {
            add(p);
        }
    }
    for ei in 0..topo.len_edges() as u32 {
        if let Ok(edge) = operand.edge(EdgeId(ei)) {
            if edge.degenerated {
                continue;
            }
            for k in 0..=16 {
                let param = edge.range.0 + (edge.range.1 - edge.range.0) * (k as f64) / 16.0;
                if let Ok(p) = edge.curve.point(param) {
                    add(p);
                }
            }
        }
    }
    if !(xmin.is_finite() && ymin.is_finite() && zmin.is_finite()) {
        return Err(BoolError::Missing);
    }
    let extent = (xmax - xmin).max(ymax - ymin).max(zmax - zmin).max(1.0);
    let margin = extent * 0.1 + 1.0;
    let m = xmax.abs().max(xmin.abs()).max(ymax.abs()).max(ymin.abs()) + margin;
    let h = (-zmin).max(0.0) + margin;
    let box_body = ocad_build::prim::box_solid([-m, -m, -h], 2.0 * m, 2.0 * m, h)
        .map_err(|e| BoolError::InvalidResult(format!("halfspace box: {e}")))?;
    let rotation = nalgebra::Matrix3::from_columns(&[x_dir, y_dir, n]);
    let motion = ocad_math::Rigid3::new(rotation, origin.coords);
    let big = ocad_build::transformed_body(&box_body, &motion);
    boolean_with_builder(op, operand, &big, t)
}

/// Wraps an open result's faces into one shell per edge-connected component.
fn wrap_open_shells(mut body: Body, t: &Tolerances) -> Body {
    let faces = body.topo().len_faces();
    if faces == 0 {
        return body;
    }
    let mut edge_faces: BTreeMap<ocad_topo::EdgeId, Vec<usize>> = BTreeMap::new();
    for fi in 0..faces {
        let face = FaceId(fi as u32);
        for use_ in body.topo().iter_face_edge_uses(face) {
            edge_faces.entry(use_.edge).or_default().push(fi);
        }
    }
    let mut parent: Vec<usize> = (0..faces).collect();
    fn find(parent: &mut [usize], mut x: usize) -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    }
    for incident in edge_faces.values() {
        for pair in incident.windows(2) {
            let ra = find(&mut parent, pair[0]);
            let rb = find(&mut parent, pair[1]);
            if ra != rb {
                parent[rb] = ra;
            }
        }
    }
    let mut groups: BTreeMap<usize, Vec<FaceId>> = BTreeMap::new();
    for fi in 0..faces {
        let root = find(&mut parent, fi);
        groups.entry(root).or_default().push(FaceId(fi as u32));
    }
    for component in groups.into_values() {
        let uses = component
            .into_iter()
            .map(|face| FaceUse {
                face,
                sense: Sense::Forward,
            })
            .collect();
        body.add_shell(uses, t.linear);
    }
    body
}

/// One candidate edge of the section body.
struct SectionEdge {
    curve: Curve3,
    range: (f64, f64),
    tolerance: f64,
}

/// Whether two section candidates trace the same geometric segment.
fn same_section_edge(a: &SectionEdge, b: &SectionEdge, tol: f64) -> bool {
    let covered = |source: &SectionEdge, target: &SectionEdge| -> bool {
        let (r0, r1) = source.range;
        for frac in [0.0, 0.25, 0.5, 0.75, 1.0] {
            let param = r0 + frac * (r1 - r0);
            let Ok(point) = source.curve.point(param) else {
                return false;
            };
            let Ok((_, distance)) =
                ocad_geom::project::curve_closest_point(&target.curve, target.range, point)
            else {
                return false;
            };
            if distance > tol {
                return false;
            }
        }
        true
    };
    covered(a, b) && covered(b, a)
}

fn covered_by_candidate(edge: &SectionEdge, candidates: &[SectionEdge], tol: f64) -> bool {
    let (r0, r1) = edge.range;
    (0..=16).all(|k| {
        let param = r0 + (r1 - r0) * (k as f64) / 16.0;
        let Ok(point) = edge.curve.point(param) else {
            return true;
        };
        candidates.iter().any(|existing| {
            ocad_geom::project::curve_closest_point(&existing.curve, existing.range, point)
                .is_ok_and(|(_, distance)| distance <= tol)
        })
    })
}

fn push_section_candidate(candidates: &mut Vec<SectionEdge>, edge: SectionEdge, tol: f64) {
    if edge.range.1.partial_cmp(&edge.range.0) != Some(std::cmp::Ordering::Greater) {
        return;
    }
    let tol = tol.max(edge.tolerance);
    if candidates
        .iter()
        .any(|existing| same_section_edge(existing, &edge, tol))
    {
        return;
    }
    if covered_by_candidate(&edge, candidates, tol) {
        return;
    }
    candidates.push(edge);
}

/// Clips one edge of `source` against `target` face's domain and appends the
/// inside portions as section candidates.
fn clip_edge_to_face_domain(
    source_body: &Body,
    edge: ocad_topo::EdgeId,
    target_body: &Body,
    target_face: FaceId,
    t: &Tolerances,
    candidates: &mut Vec<SectionEdge>,
) {
    let Ok(geometry) = source_body.edge(edge) else {
        return;
    };
    let Ok(face_geometry) = target_body.face(target_face) else {
        return;
    };
    let surface = &face_geometry.surface;
    let (mut lo, mut hi) = geometry.range;
    if hi < lo {
        std::mem::swap(&mut lo, &mut hi);
    }
    if hi.partial_cmp(&lo) != Some(std::cmp::Ordering::Greater) {
        return;
    }
    let inside_at = |param: f64| -> bool {
        let Ok(point) = geometry.curve.point(param) else {
            return false;
        };
        let Ok((u, v)) = surface_to_uv(surface, point) else {
            return false;
        };
        matches!(
            point_in_domain(target_body, target_face, u, v, t),
            Ok(ocad_topoalgo::DomainSide::Inside | ocad_topoalgo::DomainSide::OnBoundary)
        )
    };
    let samples = 64usize;
    let mut previous_t = lo;
    let mut previous_in = inside_at(lo);
    let mut start = previous_in.then_some(lo);
    for i in 1..=samples {
        let current_t = lo + (hi - lo) * (i as f64) / (samples as f64);
        let current_in = inside_at(current_t);
        if current_in != previous_in {
            let mut a = previous_t;
            let mut b = current_t;
            for _ in 0..50 {
                let mid = 0.5 * (a + b);
                if inside_at(mid) == previous_in {
                    a = mid;
                } else {
                    b = mid;
                }
            }
            let crossing = 0.5 * (a + b);
            if previous_in {
                if let Some(begin) = start.take() {
                    let edge_range = (begin.min(crossing), begin.max(crossing));
                    push_section_candidate(
                        candidates,
                        SectionEdge {
                            curve: geometry.curve.clone(),
                            range: edge_range,
                            tolerance: geometry.tolerance.max(t.linear),
                        },
                        t.linear.max(1.0e-6),
                    );
                }
            } else {
                start = Some(crossing);
            }
        }
        previous_t = current_t;
        previous_in = current_in;
    }
    if let Some(begin) = start {
        let edge_range = (begin.min(hi), begin.max(hi));
        push_section_candidate(
            candidates,
            SectionEdge {
                curve: geometry.curve.clone(),
                range: edge_range,
                tolerance: geometry.tolerance.max(t.linear),
            },
            t.linear.max(1.0e-6),
        );
    }
}

/// Boundary pieces of coincident face pairs: the section includes the
/// boundary of the overlap region.
fn same_surface_section_edges(a: &Body, b: &Body, t: &Tolerances) -> Vec<SectionEdge> {
    let mut candidates = Vec::new();
    let dedup_tol = t.linear.max(1.0e-6);
    for face_a in 0..a.topo().len_faces() as u32 {
        let face_a = FaceId(face_a);
        let Ok(geometry_a) = a.face(face_a) else {
            continue;
        };
        for face_b in 0..b.topo().len_faces() as u32 {
            let face_b = FaceId(face_b);
            let Ok(geometry_b) = b.face(face_b) else {
                continue;
            };
            if !same_domain_carrier(&geometry_a.surface, &geometry_b.surface, t) {
                continue;
            }
            for (source, edge_face, target, target_face) in
                [(a, face_a, b, face_b), (b, face_b, a, face_a)]
            {
                let Some(loops) = source.topo().face_loops(edge_face) else {
                    continue;
                };
                let mut seen = BTreeSet::new();
                for loop_ in loops {
                    for use_ in &loop_.uses {
                        if !seen.insert(use_.edge) {
                            continue;
                        }
                        clip_edge_to_face_domain(
                            source,
                            use_.edge,
                            target,
                            target_face,
                            t,
                            &mut candidates,
                        );
                    }
                }
            }
        }
    }
    let mut unique = Vec::new();
    for candidate in candidates {
        if !unique
            .iter()
            .any(|existing| same_section_edge(existing, &candidate, dedup_tol))
        {
            unique.push(candidate);
        }
    }
    unique
}

/// Clips a contact curve to the actual trimmed domains of its two faces
/// (boundaries included), matching the reference face-face solver's
/// pcurve-domain trimming.
fn clip_contact_curve_to_faces(
    curve: &Curve3,
    range: (f64, f64),
    a: &Body,
    face_a: FaceId,
    b: &Body,
    face_b: FaceId,
    t: &Tolerances,
) -> Vec<(f64, f64)> {
    let inside = |param: f64| -> bool {
        let Ok(point) = curve.point(param) else {
            return false;
        };
        let in_face = |body: &Body, face: FaceId| -> bool {
            let Ok(geometry) = body.face(face) else {
                return false;
            };
            let Ok((u, v)) = surface_to_uv(&geometry.surface, point) else {
                return false;
            };
            matches!(
                point_in_domain(body, face, u, v, t),
                Ok(ocad_topoalgo::DomainSide::Inside | ocad_topoalgo::DomainSide::OnBoundary)
            )
        };
        in_face(a, face_a) && in_face(b, face_b)
    };
    let (lo, hi) = if range.0 <= range.1 {
        (range.0, range.1)
    } else {
        (range.1, range.0)
    };
    if hi - lo <= 1.0e-14 {
        return Vec::new();
    }
    const SAMPLES: usize = 256;
    let mut ranges = Vec::new();
    let mut previous_t = lo;
    let mut previous_in = inside(lo);
    let mut start = previous_in.then_some(lo);
    for index in 1..=SAMPLES {
        let current_t = lo + (hi - lo) * (index as f64) / (SAMPLES as f64);
        let current_in = inside(current_t);
        if current_in != previous_in {
            let mut left = previous_t;
            let mut right = current_t;
            for _ in 0..50 {
                let mid = 0.5 * (left + right);
                if inside(mid) == previous_in {
                    left = mid;
                } else {
                    right = mid;
                }
            }
            let crossing = 0.5 * (left + right);
            if previous_in {
                if let Some(begin) = start.take() {
                    ranges.push((begin.min(crossing), begin.max(crossing)));
                }
            } else {
                start = Some(crossing);
            }
        }
        previous_t = current_t;
        previous_in = current_in;
    }
    if let Some(begin) = start {
        ranges.push((begin.min(hi), begin.max(hi)));
    }
    ranges
}

/// Runs the split engine over two solid bodies and returns the section
/// curves as an edge-and-vertex body (the staged `bopsection` consumer).
pub fn section_with_builder(a: &Body, b: &Body, t: &Tolerances) -> Result<Body, BoolError> {
    let mut engine = SplitEngine::load(
        a,
        b,
        SplitTolerance {
            vertex: 1.0e-7,
            fuzzy: 0.0,
        },
    )
    .map_err(|e| BoolError::InvalidResult(format!("split table rejected: {e}")))?;
    engine
        .run()
        .map_err(|e| BoolError::InvalidResult(format!("split engine rejected: {e}")))?;
    if crate::trace::channel_enabled("engine") {
        let report = engine.summary_json(ocad_topoalgo::engine::Phase::ProcessDe, "boolean", 0);
        for line in report.lines() {
            crate::trace!("engine", "{line}");
        }
    }
    let split = split_table_to_split(&engine, t)?;
    let mut candidates: Vec<SectionEdge> = Vec::new();
    let dedup_tol = t.linear.max(1.0e-6);
    if split.section_count() > 0 {
        for piece in 0..split.section_count() {
            let edge = SectionEdge {
                curve: split.piece_curve(piece),
                range: split.piece_range(piece),
                tolerance: split.section_tolerance(piece).max(t.linear).max(1.0e-9),
            };
            push_section_candidate(&mut candidates, edge, dedup_tol);
        }
    } else {
        for section in engine.table.section_curves() {
            let edge = SectionEdge {
                curve: section.curve.clone(),
                range: section.t_range,
                tolerance: section.tolerance.max(t.linear).max(1.0e-9),
            };
            push_section_candidate(&mut candidates, edge, dedup_tol);
        }
    }
    if split.section_count() > 0 {
        let mut curve_faces: Vec<Option<(Side, FaceId, Side, FaceId)>> =
            vec![None; engine.table.section_curves().len()];
        for contact in engine.table.contacts_ff() {
            let row1 = engine.table.row(contact.f1);
            let row2 = engine.table.row(contact.f2);
            let pair = match (row1.operand, row2.operand) {
                (0, 1) => (Side::A, FaceId(row1.source), Side::B, FaceId(row2.source)),
                (1, 0) => (Side::B, FaceId(row2.source), Side::A, FaceId(row1.source)),
                _ => continue,
            };
            for &curve_index in &contact.curves {
                if let Some(slot) = curve_faces.get_mut(curve_index) {
                    *slot = Some(pair);
                }
            }
        }
        for (curve_index, section) in engine.table.section_curves().iter().enumerate() {
            if !section.segments.is_empty() {
                continue;
            }
            let Some((side_a, face_a, side_b, face_b)) =
                curve_faces.get(curve_index).and_then(|pair| *pair)
            else {
                continue;
            };
            let raw_candidate = SectionEdge {
                curve: section.curve.clone(),
                range: section.t_range,
                tolerance: section.tolerance.max(t.linear).max(1.0e-9),
            };
            if covered_by_candidate(&raw_candidate, &candidates, dedup_tol.max(1.0e-4)) {
                continue;
            }
            let body_a = &engine.bodies[side_a as usize];
            let body_b = &engine.bodies[side_b as usize];
            for range in clip_contact_curve_to_faces(
                &section.curve,
                section.t_range,
                body_a,
                face_a,
                body_b,
                face_b,
                t,
            ) {
                if range.1 - range.0 <= 1.0e-12 {
                    continue;
                }
                let edge = SectionEdge {
                    curve: section.curve.clone(),
                    range,
                    tolerance: section.tolerance.max(t.linear).max(1.0e-9),
                };
                if covered_by_candidate(&edge, &candidates, dedup_tol.max(1.0e-4)) {
                    continue;
                }
                push_section_candidate(&mut candidates, edge, dedup_tol);
            }
        }
    }
    for edge in same_surface_section_edges(a, b, t) {
        push_section_candidate(&mut candidates, edge, dedup_tol);
    }
    let mut builder = BodyBuilder::new();
    let weld_tol = t.linear.max(1.0e-6);
    let mut vertices: Vec<(Point3<f64>, VertexId)> = Vec::new();
    for edge in candidates {
        let (Ok(p0), Ok(p1)) = (
            edge.curve.point(edge.range.0),
            edge.curve.point(edge.range.1),
        ) else {
            continue;
        };
        let mut vertex_at = |point: Point3<f64>| -> VertexId {
            for &(existing, id) in &vertices {
                if (existing - point).norm() <= weld_tol {
                    return id;
                }
            }
            let id = builder.add_vertex(point);
            vertices.push((point, id));
            id
        };
        let start = vertex_at(p0);
        let end = vertex_at(p1);
        let tolerance = edge.tolerance.max(t.linear).max(1.0e-9);
        builder
            .add_edge_unchecked(edge.curve, edge.range, start, end, tolerance)
            .map_err(|e| BoolError::InvalidResult(format!("section edge: {e}")))?;
    }
    Ok(builder.build())
}

/// The result's topology counts `(vertices, edges, faces, shells, solids)`.
fn topology_counts(body: &Body) -> (usize, usize, usize, usize, usize) {
    let topo = body.topo();
    (
        topo.len_vertices(),
        topo.len_edges(),
        topo.len_faces(),
        topo.len_shells(),
        topo.len_solids(),
    )
}

/// Maps a circular extrusion carrier to its analytic cylinder, adjusting
/// the face sense when the extrusion direction opposes the circle normal.
fn canonical_face_surface(surface: &Surface, sense: bool) -> (Surface, bool) {
    let Surface::Extrusion(extrusion) = surface else {
        return (surface.clone(), sense);
    };
    let Curve3::Circle(circle) = &extrusion.basis else {
        return (surface.clone(), sense);
    };
    if circle.normal().cross(&extrusion.dir).norm() > 1.0e-9 {
        return (surface.clone(), sense);
    }
    let normal = circle.normal();
    let Ok(cylinder) = ocad_geom::Cylinder::try_new(
        circle.center(),
        normal,
        circle.x_dir(),
        circle.y_dir(),
        circle.radius(),
    ) else {
        return (surface.clone(), sense);
    };
    let flip = extrusion.dir.dot(&normal) < 0.0;
    (Surface::Cylinder(cylinder), sense ^ flip)
}

/// One raw face region image before same-domain face welding.
struct FaceImage {
    side: Side,
    surface: Surface,
    sense: bool,
    loops: Vec<Loop>,
    internal_loops: Vec<Loop>,
    edge_set: Vec<EdgeId>,
    sample: Point3<f64>,
}

/// One mapped face image: the welded face plus whether its source outward
/// orientation matches the representative face loops.
struct FaceImageMap {
    side: Side,
    face: FaceId,
    flip: bool,
    sample: Point3<f64>,
}

/// One welded result edge and its construction inputs.
struct EdgeDef {
    curve: Curve3,
    range: (f64, f64),
    p0: usize,
    p1: usize,
    degenerate: bool,
    section: bool,
}

/// One welded face definition in the general-fuse builder coordinates.
struct FaceDef {
    surface: Surface,
    sense: bool,
    loops: Vec<Vec<(EdgeId, bool)>>,
    internal_loops: Vec<Vec<(EdgeId, bool)>>,
    sample: Point3<f64>,
}

/// One split solid cell present in the source operands' image sets.
struct CellData {
    key: Vec<FaceId>,
    faces: Vec<(FaceId, bool)>,
    voids: Vec<Vec<(FaceId, bool)>>,
    sides: BTreeSet<Side>,
}

/// The general-fuse build data kept for the final boolean selection.
struct FuseBuild {
    body: Body,
    points: Vec<Point3<f64>>,
    edge_defs: BTreeMap<EdgeId, EdgeDef>,
    faces: BTreeMap<FaceId, FaceDef>,
    cells: Vec<CellData>,
}

/// Edge weld key: endpoint point identities plus quantized interior
/// samples, orientation-independent.
type EdgeKey = Vec<(i64, i64, i64)>;

fn quantize(p: Point3<f64>) -> (i64, i64, i64) {
    const GRID: f64 = 1.0e7;
    (
        (p.x * GRID).round() as i64,
        (p.y * GRID).round() as i64,
        (p.z * GRID).round() as i64,
    )
}

/// Assembles the general-fuse (all split images) result body: unique
/// vertices, welded edges, same-domain welded faces, and one solid per
/// unique closed shell image of the source solids.
/// Outward normal of one face occurrence at its stored sample point.
fn face_sample_normal(def: &FaceDef, flip: bool) -> Option<Vector3<f64>> {
    let (u, v) = ocad_topoalgo::surface_to_uv(&def.surface, def.sample).ok()?;
    let (du, dv) = def.surface.derivatives(u, v).ok()?;
    let area = du.cross(&dv);
    let n = if def.sense {
        crate::boolean::geometric_surface_normal(&def.surface, def.sample).unwrap_or(area)
    } else {
        area
    };
    let len = n.norm();
    if len <= 1.0e-14 {
        return None;
    }
    let sign = if def.sense ^ flip { 1.0 } else { -1.0 };
    Some(n / len * sign)
}

fn build_general_fuse(engine: &SplitEngine, t: &Tolerances) -> Result<FuseBuild, BoolError> {
    let split = split_table_to_split(engine, t)?;
    let regions = all_regions(&engine.bodies[0], &engine.bodies[1], &split, t)?;

    let mut builder = BodyBuilder::new();
    let vertex_ids: Vec<ocad_topo::VertexId> = split
        .points
        .iter()
        .map(|&p| builder.add_vertex(p))
        .collect();

    // Collect the pieces used by any region boundary.
    let mut used_pieces = BTreeSet::new();
    for region in &regions {
        for cycle in region.cycles.iter().chain(&region.internal_cycles) {
            for &(piece, _) in &cycle.uses {
                used_pieces.insert(piece);
            }
        }
    }
    let used_points: BTreeSet<usize> = used_pieces
        .iter()
        .flat_map(|&piece| {
            let (p0, p1) = split.piece_ends(piece);
            [p0, p1]
        })
        .collect();
    // Split every used piece at the used vertices lying inside its span,
    // then weld the sub-pieces into result edges. Coincident split rows
    // can otherwise carry overlapping edges with different intermediate
    // vertices; subdividing at the shared vertices makes the welded graph
    // consistent.
    struct SubPiece {
        curve: Curve3,
        range: (f64, f64),
        p0: usize,
        p1: usize,
        degenerate: bool,
        section: bool,
    }
    let mut sub_pieces: Vec<SubPiece> = Vec::new();
    let mut piece_subs: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for &piece in &used_pieces {
        let (p0, p1) = split.piece_ends(piece);
        let curve = split.piece_curve(piece);
        let range = split.piece_range(piece);
        let degenerate =
            p0 == p1 && ((range.1 - range.0).abs() <= 1.0e-12 || matches!(curve, Curve3::Line(_)));
        let section = piece < split.sections.len();
        let mut cuts: Vec<(f64, usize)> = Vec::new();
        if !degenerate && (range.1 - range.0).abs() > 1.0e-12 {
            let lo = range.0.min(range.1);
            let hi = range.0.max(range.1);
            let span = hi - lo;
            let tol = t.linear.max(1.0e-7);
            for &vid in &used_points {
                if vid == p0 || vid == p1 {
                    continue;
                }
                let pt = split.point(vid);
                if let Ok((param, dist)) =
                    ocad_geom::project::curve_closest_point(&curve, (lo, hi), pt)
                    && dist <= tol
                    && param > lo + span * 1.0e-9
                    && param < hi - span * 1.0e-9
                {
                    cuts.push((param, vid));
                }
            }
            cuts.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
            cuts.dedup_by(|a, b| (a.0 - b.0).abs() <= span * 1.0e-9);
        }
        let mut chain: Vec<(f64, usize)> = Vec::with_capacity(cuts.len() + 2);
        chain.push((range.0, p0));
        for (param, vid) in cuts {
            chain.push((param, vid));
        }
        chain.push((range.1, p1));
        let subs = piece_subs.entry(piece).or_default();
        if chain.len() <= 2 {
            let idx = sub_pieces.len();
            sub_pieces.push(SubPiece {
                curve,
                range,
                p0,
                p1,
                degenerate,
                section,
            });
            subs.push(idx);
        } else {
            for pair in chain.windows(2) {
                let (t0, v0) = pair[0];
                let (t1, v1) = pair[1];
                if (t1 - t0).abs() <= 1.0e-12 {
                    continue;
                }
                let idx = sub_pieces.len();
                sub_pieces.push(SubPiece {
                    curve: curve.clone(),
                    range: (t0, t1),
                    p0: v0,
                    p1: v1,
                    degenerate: false,
                    section,
                });
                subs.push(idx);
            }
        }
    }

    // Weld sub-pieces into result edges. A sub-piece maps to (edge, flipped).
    let mut sub_edges: Vec<(EdgeId, bool)> = vec![(EdgeId(0), false); sub_pieces.len()];
    let mut edge_keys: BTreeMap<EdgeKey, (EdgeId, (usize, usize))> = BTreeMap::new();
    let mut degenerate_edges: BTreeSet<EdgeId> = BTreeSet::new();
    let mut edge_defs: BTreeMap<EdgeId, EdgeDef> = BTreeMap::new();
    for (si, sp) in sub_pieces.iter().enumerate() {
        let p0 = sp.p0;
        let p1 = sp.p1;
        let curve = &sp.curve;
        let range = sp.range;
        let degenerate = sp.degenerate;
        let key: EdgeKey = if degenerate {
            // Degenerate pole edges are distinct per result piece: keeping
            // them per use matches the reference's wire topology rather
            // than collapsing same-pole occurrences into one edge.
            Vec::new()
        } else {
            let span = range.1 - range.0;
            let mut samples = Vec::new();
            for frac in [0.0, 0.25, 0.5, 0.75, 1.0] {
                let param = range.0 + frac * span;
                if let Ok(p) = curve.point(param) {
                    samples.push(quantize(p));
                }
            }
            samples.sort();
            samples
        };
        if !key.is_empty()
            && let Some(&(edge, master_ends)) = edge_keys.get(&key)
        {
            let mut flip = false;
            if !degenerate {
                let (m0, m1) = master_ends;
                if p0 != p1 && m0 != m1 {
                    flip = p0 != m0;
                } else {
                    let span = range.1 - range.0;
                    let near = range.0 + 0.1 * span;
                    if let Ok(p) = curve.point(near)
                        && let Ok(master) = builder.peek().edge(edge)
                    {
                        let mrange = master.range;
                        let mnear = mrange.0 + 0.1 * (mrange.1 - mrange.0);
                        let m0p = master.curve.point(mnear).ok();
                        let m1p = master
                            .curve
                            .point(mrange.1 - 0.1 * (mrange.1 - mrange.0))
                            .ok();
                        if let (Some(a), Some(b)) = (m0p, m1p) {
                            flip = (p - a).norm() > (p - b).norm();
                        }
                    }
                }
            }
            sub_edges[si] = (edge, flip);
            continue;
        }
        let edge = if degenerate {
            let e = builder
                .add_degenerated_edge(vertex_ids[p0], t)
                .map_err(|e| BoolError::InvalidResult(format!("degenerate edge rejected: {e}")))?;
            degenerate_edges.insert(e);
            e
        } else {
            builder
                .add_edge_unchecked(
                    curve.clone(),
                    range,
                    vertex_ids[p0],
                    vertex_ids[p1],
                    t.linear,
                )
                .map_err(|e| BoolError::InvalidResult(format!("piece edge rejected: {e}")))?
        };
        edge_defs.insert(
            edge,
            EdgeDef {
                curve: curve.clone(),
                range,
                p0,
                p1,
                degenerate,
                section: sp.section,
            },
        );
        edge_keys.insert(key, (edge, (p0, p1)));
        sub_edges[si] = (edge, false);
    }

    // Build raw face image descriptors.
    let mut images = Vec::new();
    for region in &regions {
        let body = &engine.bodies[region.side as usize];
        let geometry = body.face(region.face).map_err(|_| BoolError::Missing)?;
        let mut loops = Vec::new();
        let mut edges_used = BTreeSet::new();
        for cycle in &region.cycles {
            let mut uses = Vec::new();
            for &(piece, raw_forward) in &cycle.uses {
                let subs = piece_subs.get(&piece).ok_or(BoolError::Missing)?;
                let mut push_sub = |si: usize| -> Result<(), BoolError> {
                    let (edge, flip) = sub_edges.get(si).copied().ok_or(BoolError::Missing)?;
                    let forward = raw_forward ^ flip;
                    uses.push(EdgeUse {
                        edge,
                        sense: Sense::from_bool(forward),
                    });
                    if !degenerate_edges.contains(&edge) {
                        edges_used.insert(edge);
                    }
                    Ok(())
                };
                if raw_forward {
                    for &si in subs {
                        push_sub(si)?;
                    }
                } else {
                    for &si in subs.iter().rev() {
                        push_sub(si)?;
                    }
                }
            }
            let all_closed = uses.len() > 1
                && uses.iter().all(|u| {
                    let body = builder.peek();
                    let topo = body.topo();
                    topo.edge_start(u.edge) == topo.edge_end(u.edge)
                        && body
                            .edge(u.edge)
                            .is_ok_and(|g| matches!(g.curve, Curve3::Circle(_)))
                });
            if all_closed {
                // Closed boundary edges touching at one vertex (tangent
                // circles) stay distinct wires in the reference result.
                for use_ in uses {
                    loops.push(Loop { uses: vec![use_] });
                }
            } else {
                loops.push(Loop { uses });
            }
        }
        let mut internal_loops = Vec::new();
        for cycle in &region.internal_cycles {
            let mut uses = Vec::new();
            let mut seen_pieces = BTreeSet::new();
            for &(piece, raw_forward) in &cycle.uses {
                if !seen_pieces.insert(piece) {
                    continue;
                }
                let subs = piece_subs.get(&piece).ok_or(BoolError::Missing)?;
                let mut push_sub = |si: usize| -> Result<(), BoolError> {
                    let (edge, flip) = sub_edges.get(si).copied().ok_or(BoolError::Missing)?;
                    uses.push(EdgeUse {
                        edge,
                        sense: Sense::from_bool(raw_forward ^ flip),
                    });
                    Ok(())
                };
                if raw_forward {
                    for &si in subs {
                        push_sub(si)?;
                    }
                } else {
                    for &si in subs.iter().rev() {
                        push_sub(si)?;
                    }
                }
            }
            if !uses.is_empty() {
                internal_loops.push(Loop { uses });
            }
        }
        let sample = region.sample;
        // Circular extrusion walls carry the analytic cylinder geometry: the
        // result image uses the canonical carrier so later measurement and
        // boolean stages see the exact quadric (the source body keeps its
        // original extrusion carrier for DRAW-level fidelity).
        let effective_sense = crate::boolean::effective_face_sense(body, region.face);
        let (surface, sense) = canonical_face_surface(&geometry.surface, effective_sense);
        images.push(FaceImage {
            side: region.side,
            surface,
            sense,
            loops,
            internal_loops,
            edge_set: edges_used.into_iter().collect(),
            sample,
        });
    }

    // Same-domain face welding by edge set, across the two source solids.
    let mut reps: Vec<usize> = Vec::new();
    let mut rep_of_image: Vec<Option<(usize, bool)>> = vec![None; images.len()];
    let mut by_edge_set: BTreeMap<Vec<EdgeId>, Vec<usize>> = BTreeMap::new();
    for (i, img) in images.iter().enumerate() {
        by_edge_set.entry(img.edge_set.clone()).or_default().push(i);
    }
    for (_, group) in by_edge_set {
        let mut local_reps: Vec<usize> = Vec::new();
        for &i in &group {
            // A same-side image cannot weld with an earlier same-side one,
            // and coincident edge sets on different carriers are distinct
            // faces (a disk and its spherical cap share a rim).
            let existing = local_reps.iter().copied().find(|&r| {
                images[r].side != images[i].side
                    && same_domain_carrier(&images[r].surface, &images[i].surface, t)
            });
            match existing {
                Some(r) => {
                    let flip = face_orientation_differs(&images[r], &images[i]);
                    rep_of_image[i] = Some((r, flip));
                }
                None => {
                    local_reps.push(i);
                    reps.push(i);
                    rep_of_image[i] = Some((i, false));
                }
            }
        }
    }

    // Interior loops follow the welded face they belong to; a flipped
    // source image contributes them in the representative's orientation.
    let mut rep_internal: BTreeMap<usize, Vec<Loop>> = BTreeMap::new();
    for (i, img) in images.iter().enumerate() {
        let Some((rep, flip)) = rep_of_image[i] else {
            continue;
        };
        let entry = rep_internal.entry(rep).or_default();
        for loop_ in &img.internal_loops {
            let mapped = if flip {
                Loop {
                    uses: loop_
                        .uses
                        .iter()
                        .rev()
                        .map(|use_| EdgeUse {
                            edge: use_.edge,
                            sense: use_.sense.flipped(),
                        })
                        .collect(),
                }
            } else {
                loop_.clone()
            };
            if !entry.iter().any(|existing| existing.uses == mapped.uses) {
                entry.push(mapped);
            }
        }
    }

    // Create the representative body faces.
    let mut rep_face_ids: BTreeMap<usize, FaceId> = BTreeMap::new();
    for &r in &reps {
        let img = &images[r];
        let face = builder.add_face_unchecked(img.surface.clone(), img.sense, img.loops.clone(), t);
        if let Some(loops) = rep_internal.get(&r) {
            for loop_ in loops {
                builder
                    .add_internal_loop(face, loop_.clone())
                    .map_err(|e| {
                        BoolError::InvalidResult(format!("interior loop rejected: {e}"))
                    })?;
            }
        }
        rep_face_ids.insert(r, face);
    }

    // Map each raw image to its welded face.
    let mut mapped: Vec<FaceImageMap> = Vec::with_capacity(images.len());
    for (i, img) in images.iter().enumerate() {
        let Some((rep, flip)) = rep_of_image[i] else {
            continue;
        };
        let face = rep_face_ids[&rep];
        mapped.push(FaceImageMap {
            side: img.side,
            face,
            flip,
            sample: img.sample,
        });
    }

    let rep_faces: BTreeMap<FaceId, FaceDef> = rep_face_ids
        .iter()
        .map(|(rep, face)| {
            let loops = images[*rep]
                .loops
                .iter()
                .map(|lp| {
                    lp.uses
                        .iter()
                        .map(|u| (u.edge, u.sense.is_forward()))
                        .collect::<Vec<_>>()
                })
                .collect::<Vec<_>>();
            let internal_loops = rep_internal
                .get(rep)
                .map(|list| {
                    list.iter()
                        .map(|lp| {
                            lp.uses
                                .iter()
                                .map(|u| (u.edge, u.sense.is_forward()))
                                .collect::<Vec<_>>()
                        })
                        .collect()
                })
                .unwrap_or_default();
            let img = &images[*rep];
            (
                *face,
                FaceDef {
                    surface: img.surface.clone(),
                    sense: img.sense,
                    loops,
                    internal_loops,
                    sample: img.sample,
                },
            )
        })
        .collect();

    // Build split solids per source operand: pair oriented face
    // occurrences into closed shells by edge adjacency, then attach
    // inverted (cavity) shells to their containing cell boundary.
    struct ShellRec {
        faces: Vec<(FaceId, bool)>,
        key: Vec<u32>,
        extent: f64,
        point: Point3<f64>,
        normal: Vector3<f64>,
        in_other: bool,
    }
    let face_geometry = builder.peek().clone();
    let mut geometry_cache = ClassifyCache::new();
    let mut own_caches = [ClassifyCache::new(), ClassifyCache::new()];
    let section_edges: BTreeSet<EdgeId> = edge_defs
        .iter()
        .filter(|(_, def)| def.section)
        .map(|(&edge, _)| edge)
        .collect();
    let mut cells_map: BTreeMap<Vec<u32>, CellData> = BTreeMap::new();
    for side in [Side::A, Side::B] {
        let own_body = &engine.bodies[side as usize];
        let other_side = match side {
            Side::A => Side::B,
            Side::B => Side::A,
        };
        let mut occurrence_set: BTreeSet<(FaceId, bool)> = BTreeSet::new();
        let mut occurrences: Vec<(FaceId, bool)> = Vec::new();
        let mut occurrence_sides: BTreeMap<(FaceId, bool), BTreeSet<Side>> = BTreeMap::new();
        let mut push_occurrence = |occ: (FaceId, bool), occurrences: &mut Vec<(FaceId, bool)>| {
            if occurrence_set.insert(occ) {
                occurrences.push(occ);
            }
        };
        for img in mapped.iter().filter(|img| img.side == side) {
            push_occurrence((img.face, img.flip), &mut occurrences);
            occurrence_sides
                .entry((img.face, img.flip))
                .or_default()
                .insert(side);
            // A face image may be mapped to a welded representative shared
            // with the other side; record both sides for that occurrence.
            if mapped
                .iter()
                .any(|m| m.side == other_side && m.face == img.face && m.flip == img.flip)
            {
                occurrence_sides
                    .entry((img.face, img.flip))
                    .or_default()
                    .insert(other_side);
            }
        }
        // Internal faces: images of the other operand inside this solid.
        for img in mapped.iter().filter(|img| img.side == other_side) {
            let cls =
                classify_point_in_body(own_body, img.sample, t, &mut own_caches[side as usize]);
            if cls == Ok(PointClass::Inside) {
                push_occurrence((img.face, false), &mut occurrences);
                push_occurrence((img.face, true), &mut occurrences);
                occurrence_sides
                    .entry((img.face, false))
                    .or_default()
                    .insert(other_side);
                occurrence_sides
                    .entry((img.face, true))
                    .or_default()
                    .insert(other_side);
            }
        }
        let shells = assemble_shells(
            &occurrences,
            &rep_faces,
            builder.peek(),
            &section_edges,
            Some(&occurrence_sides),
        );
        let mut point_in_faces = |faces: &[(FaceId, bool)], p: Point3<f64>| -> bool {
            let mut tmp = face_geometry.clone();
            let uses: Vec<FaceUse> = faces
                .iter()
                .map(|(face, _)| FaceUse {
                    face: *face,
                    sense: Sense::Forward,
                })
                .collect();
            let shell = tmp.add_shell(uses, t.linear);
            if tmp.add_solid(shell).is_none() {
                return false;
            }
            matches!(
                classify_point_cached(&tmp, SolidId(0), p, t, &mut geometry_cache),
                Ok(PointClass::Inside)
            )
        };
        crate::trace!(
            "cells",
            "{side:?}: {} occurrences, {} shells",
            occurrences.len(),
            shells.len()
        );
        let mut positives: Vec<ShellRec> = Vec::new();
        let mut negatives: Vec<ShellRec> = Vec::new();
        for shell in shells {
            if shell.is_empty() {
                continue;
            }
            let mut key_u32: Vec<u32> = shell.iter().map(|(f, _)| f.0).collect();
            key_u32.sort();
            key_u32.dedup();
            let Some(&(first_face, first_flip)) = shell.first() else {
                continue;
            };
            let Some(def) = rep_faces.get(&first_face) else {
                continue;
            };
            let sample = def.sample;
            let normal = face_sample_normal(def, first_flip).unwrap_or(Vector3::new(0.0, 0.0, 1.0));
            let mut lo = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
            let mut hi = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
            for &(face, _) in &shell {
                if let Some(d) = rep_faces.get(&face) {
                    for lp in &d.loops {
                        for &(edge, _) in lp {
                            if let Ok(eg) = face_geometry.edge(edge) {
                                for &param in
                                    &[eg.range.0, 0.5 * (eg.range.0 + eg.range.1), eg.range.1]
                                {
                                    if let Ok(p) = eg.curve.point(param) {
                                        lo = lo.inf(&p);
                                        hi = hi.sup(&p);
                                    }
                                }
                            }
                        }
                    }
                }
            }
            let extent = (hi - lo).norm();
            let eps = (extent * 1.0e-3).max(t.linear * 100.0);
            let p_out = sample + eps * normal;
            let first_inward = point_in_faces(&shell, p_out);
            let mut votes_in = 0usize;
            let mut votes_out = 0usize;
            for &(ff, fflip) in &shell {
                let Some(df) = rep_faces.get(&ff) else {
                    continue;
                };
                let Some(n) = face_sample_normal(df, fflip) else {
                    continue;
                };
                if point_in_faces(&shell, df.sample + eps * n) {
                    votes_in += 1;
                } else {
                    votes_out += 1;
                }
            }
            let inward = match votes_in.cmp(&votes_out) {
                std::cmp::Ordering::Greater => true,
                std::cmp::Ordering::Less => false,
                std::cmp::Ordering::Equal => first_inward,
            };
            // Probe the cell interior from its face sample, halving the
            // inward step until the point is inside this cell. Thin shells
            // need a step below their wall thickness, and the adaptive
            // halving lands inside them while staying clear of the other
            // body's boundary tolerance.
            let mut in_other = false;
            if !inward {
                let other_body = &engine.bodies[other_side as usize];
                let mut step = eps;
                for _ in 0..24 {
                    let p_in = sample - step * normal;
                    if point_in_faces(&shell, p_in) {
                        match classify_point_in_body(
                            other_body,
                            p_in,
                            t,
                            &mut own_caches[other_side as usize],
                        ) {
                            Ok(PointClass::Inside) => {
                                in_other = true;
                                break;
                            }
                            Ok(PointClass::Outside) => break,
                            Ok(PointClass::OnBoundary) => {}
                            Err(_) => break,
                        }
                    }
                    step *= 0.5;
                }
            }
            crate::trace!(
                "cells",
                "{side:?} shell faces={} inward={inward} in_other={in_other}",
                shell.len()
            );

            let rec = ShellRec {
                faces: shell,
                key: key_u32,
                extent,
                point: sample,
                normal,
                in_other,
            };
            if inward {
                negatives.push(rec);
            } else {
                positives.push(rec);
            }
        }
        for pos in &positives {
            let key: Vec<FaceId> = pos.key.iter().map(|v| FaceId(*v)).collect();
            let entry = cells_map
                .entry(pos.key.clone())
                .or_insert_with(|| CellData {
                    key,
                    faces: pos.faces.clone(),
                    voids: Vec::new(),
                    sides: BTreeSet::new(),
                });
            entry.sides.insert(side);
            if pos.in_other {
                entry.sides.insert(other_side);
            }
        }
        for neg in &negatives {
            let eps = (neg.extent * 1.0e-3).max(t.linear * 100.0);
            let p_in = neg.point + eps * neg.normal;
            let mut best: Option<usize> = None;
            for (i, pos) in positives.iter().enumerate() {
                if pos.key == neg.key {
                    continue;
                }
                if best.is_some_and(|b| positives[b].extent <= pos.extent) {
                    continue;
                }
                if point_in_faces(&pos.faces, p_in) {
                    best = Some(i);
                }
            }
            if let Some(i) = best {
                let pos = &positives[i];
                if let Some(entry) = cells_map.get_mut(&pos.key) {
                    entry.voids.push(neg.faces.clone());
                    for &(face, _) in &neg.faces {
                        if !entry.key.contains(&face) {
                            entry.key.push(face);
                        }
                    }
                    entry.key.sort_by_key(|f| f.0);
                }
            }
        }
    }
    let cells: Vec<CellData> = cells_map.into_values().collect();
    for cell in &cells {
        crate::trace!(
            "cells",
            "cell sides={:?} faces={} voids={}",
            cell.sides,
            cell.faces.len(),
            cell.voids.len()
        );
    }
    // Create the general-fuse shells and one solid per cell image.
    for cell in &cells {
        let faces: Vec<FaceUse> = cell
            .key
            .iter()
            .map(|face| FaceUse {
                face: *face,
                sense: Sense::Forward,
            })
            .collect();
        let shell = builder
            .add_shell(faces, t)
            .map_err(|e| BoolError::InvalidResult(format!("shell rejected: {e}")))?;
        builder
            .add_solid(shell)
            .map_err(|e| BoolError::InvalidResult(format!("solid rejected: {e}")))?;
    }
    Ok(FuseBuild {
        body: builder.build(),
        points: split.points.clone(),
        edge_defs,
        faces: rep_faces,
        cells,
    })
}

/// Builds the final boolean result body from the general-fuse cells: FUSE
/// keeps the exterior faces of the union, CUT and COMMON keep selected cells.
fn build_boolean_result(fuse: &FuseBuild, op: BoolOp, t: &Tolerances) -> Result<Body, BoolError> {
    type FaceList = Vec<(FaceId, bool)>;
    let mut shell_groups: Vec<(FaceList, Vec<FaceList>)> = Vec::new();
    let mut selected_faces: BTreeMap<FaceId, bool> = BTreeMap::new();
    match op {
        BoolOp::Fuse => {
            let mut cell_counts: BTreeMap<FaceId, usize> = BTreeMap::new();
            for cell in &fuse.cells {
                for face in &cell.key {
                    *cell_counts.entry(*face).or_insert(0) += 1;
                }
            }
            let mut cell_faces: Vec<Vec<(FaceId, bool)>> = Vec::new();
            for cell in &fuse.cells {
                let mut seen = BTreeSet::new();
                let faces: Vec<(FaceId, bool)> = cell
                    .faces
                    .iter()
                    .chain(cell.voids.iter().flatten())
                    .copied()
                    .filter(|(face, _)| cell_counts.get(face) == Some(&1) && seen.insert(*face))
                    .collect();
                cell_faces.push(faces);
            }
            // Two operand-only cells (touching along a lower-dimensional
            // edge, or disjoint) stay separate shells when each closes on
            // its own and no face belongs to both.
            let mut separate_cells = fuse.cells.len() == 2
                && fuse.cells[0].sides.len() == 1
                && fuse.cells[1].sides.len() == 1
                && fuse.cells[0].sides != fuse.cells[1].sides
                && fuse.cells[0]
                    .key
                    .iter()
                    .all(|face| !fuse.cells[1].key.contains(face))
                && cell_faces.iter().all(|faces| !faces.is_empty());
            if separate_cells {
                let mut used = BTreeSet::new();
                for faces in &cell_faces {
                    if faces.iter().any(|(face, _)| !used.insert(*face)) {
                        separate_cells = false;
                        break;
                    }
                }
            }
            if separate_cells {
                for faces in &cell_faces {
                    let occurrence: Vec<(FaceId, bool)> = faces.to_vec();
                    let components = assemble_shells(
                        &occurrence,
                        &fuse.faces,
                        &fuse.body,
                        &BTreeSet::new(),
                        None,
                    );
                    if components.len() != 1 || components[0].len() != faces.len() {
                        separate_cells = false;
                        break;
                    }
                }
            }
            if separate_cells {
                for faces in cell_faces {
                    for &(face, flip) in &faces {
                        selected_faces.entry(face).or_insert(flip);
                    }
                    shell_groups.push((faces, Vec::new()));
                }
            } else {
                let mut occurrences: BTreeSet<(FaceId, bool)> = BTreeSet::new();
                for cell in &fuse.cells {
                    for &(face, flip) in cell.faces.iter().chain(cell.voids.iter().flatten()) {
                        if cell_counts.get(&face) == Some(&1) {
                            occurrences.insert((face, flip));
                        }
                    }
                }
                let occurrence_list: Vec<(FaceId, bool)> = occurrences.iter().copied().collect();
                let components = assemble_shells(
                    &occurrence_list,
                    &fuse.faces,
                    &fuse.body,
                    &BTreeSet::new(),
                    None,
                );
                for component in components {
                    let mut seen = BTreeSet::new();
                    let shell: Vec<(FaceId, bool)> = component
                        .into_iter()
                        .filter(|(face, _)| seen.insert(*face))
                        .collect();
                    if shell.is_empty() {
                        continue;
                    }
                    for &(face, flip) in &shell {
                        selected_faces.entry(face).or_insert(flip);
                    }
                    shell_groups.push((shell, Vec::new()));
                }
            }
        }
        BoolOp::Cut | BoolOp::Common => {
            for cell in &fuse.cells {
                let keep = match op {
                    BoolOp::Cut => cell.sides.contains(&Side::A) && !cell.sides.contains(&Side::B),
                    BoolOp::Common => {
                        cell.sides.contains(&Side::A) && cell.sides.contains(&Side::B)
                    }
                    _ => false,
                };
                if !keep {
                    continue;
                }
                let outer = cell.faces.clone();
                let voids = cell.voids.clone();
                for &(face, flip) in outer.iter().chain(voids.iter().flatten()) {
                    selected_faces.entry(face).or_insert(flip);
                }
                shell_groups.push((outer, voids));
            }
        }
    }
    if selected_faces.is_empty() {
        return Ok(BodyBuilder::new().build());
    }
    let mut old_edges: BTreeSet<EdgeId> = BTreeSet::new();
    for face in selected_faces.keys() {
        let Some(def) = fuse.faces.get(face) else {
            continue;
        };
        for lp in def.loops.iter().chain(&def.internal_loops) {
            for &(edge, _) in lp {
                old_edges.insert(edge);
            }
        }
    }
    let mut old_points: BTreeSet<usize> = BTreeSet::new();
    for edge in &old_edges {
        if let Some(def) = fuse.edge_defs.get(edge) {
            old_points.insert(def.p0);
            old_points.insert(def.p1);
        }
    }
    let mut builder = BodyBuilder::new();
    let mut new_vertices: BTreeMap<usize, VertexId> = BTreeMap::new();
    for &point in &old_points {
        let Some(&p) = fuse.points.get(point) else {
            continue;
        };
        new_vertices.insert(point, builder.add_vertex(p));
    }
    let mut new_edges: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    for &edge in &old_edges {
        let Some(def) = fuse.edge_defs.get(&edge) else {
            continue;
        };
        let (Some(&v0), Some(&v1)) = (new_vertices.get(&def.p0), new_vertices.get(&def.p1)) else {
            continue;
        };
        let built = if def.degenerate {
            builder
                .add_degenerated_edge(v0, t)
                .map_err(|e| BoolError::InvalidResult(format!("degenerate edge rejected: {e}")))?
        } else {
            builder
                .add_edge_unchecked(def.curve.clone(), def.range, v0, v1, t.linear)
                .map_err(|e| BoolError::InvalidResult(format!("result edge rejected: {e}")))?
        };
        new_edges.insert(edge, built);
    }
    let mut new_faces: BTreeMap<FaceId, FaceId> = BTreeMap::new();
    for (&face, &flip) in &selected_faces {
        let Some(def) = fuse.faces.get(&face) else {
            continue;
        };
        let mut loops = Vec::with_capacity(def.loops.len());
        for lp in &def.loops {
            let entries: Vec<(EdgeId, bool)> = if flip {
                lp.iter().rev().map(|&(edge, dir)| (edge, !dir)).collect()
            } else {
                lp.clone()
            };
            let mut uses = Vec::with_capacity(entries.len());
            for (edge, dir) in entries {
                let Some(&mapped) = new_edges.get(&edge) else {
                    continue;
                };
                uses.push(EdgeUse {
                    edge: mapped,
                    sense: Sense::from_bool(dir),
                });
            }
            loops.push(Loop { uses });
        }
        let built = builder.add_face_unchecked(def.surface.clone(), def.sense ^ flip, loops, t);
        for lp in &def.internal_loops {
            let entries: Vec<(EdgeId, bool)> = if flip {
                lp.iter().rev().map(|&(edge, dir)| (edge, !dir)).collect()
            } else {
                lp.clone()
            };
            let mut uses = Vec::with_capacity(entries.len());
            for (edge, dir) in entries {
                let Some(&mapped) = new_edges.get(&edge) else {
                    continue;
                };
                uses.push(EdgeUse {
                    edge: mapped,
                    sense: Sense::from_bool(dir),
                });
            }
            if !uses.is_empty() {
                builder
                    .add_internal_loop(built, Loop { uses })
                    .map_err(|e| {
                        BoolError::InvalidResult(format!("interior loop rejected: {e}"))
                    })?;
            }
        }
        new_faces.insert(face, built);
    }
    for (shell, voids) in shell_groups {
        let build_shell = |builder: &mut BodyBuilder,
                           list: &[(FaceId, bool)]|
         -> Result<Option<ocad_topo::ShellId>, BoolError> {
            let mut seen = BTreeSet::new();
            let mut faces = Vec::with_capacity(list.len());
            for &(face, _) in list {
                if !seen.insert(face) {
                    continue;
                }
                let Some(&mapped) = new_faces.get(&face) else {
                    continue;
                };
                faces.push(FaceUse {
                    face: mapped,
                    sense: Sense::Forward,
                });
            }
            if faces.is_empty() {
                return Ok(None);
            }
            builder
                .add_shell(faces, t)
                .map(Some)
                .map_err(|e| BoolError::InvalidResult(format!("result shell rejected: {e}")))
        };
        let Some(shell_id) = build_shell(&mut builder, &shell)? else {
            continue;
        };
        let mut void_ids = Vec::new();
        for v in &voids {
            if let Some(id) = build_shell(&mut builder, v)? {
                void_ids.push(id);
            }
        }
        builder
            .add_solid_with_voids(shell_id, void_ids)
            .map_err(|e| BoolError::InvalidResult(format!("result solid rejected: {e}")))?;
    }
    Ok(builder.build())
}

/// Whether two carriers define the same geometric surface for the
/// purpose of same-domain face welding.
fn same_domain_carrier(a: &Surface, b: &Surface, t: &Tolerances) -> bool {
    let tol = t.linear.max(1.0e-7);
    let plane_of = |s: &Surface| -> Option<ocad_geom::Plane> {
        match s {
            Surface::Plane(p) => Some(p.clone()),
            Surface::Spline(sp) => sp.planar_view(),
            Surface::Extrusion(e) => e.as_plane(),
            _ => None,
        }
    };
    if let (Some(pa), Some(pb)) = (plane_of(a), plane_of(b)) {
        let n = pa.normal();
        if n.cross(&pb.normal()).norm() > 1.0e-7 {
            return false;
        }
        return (pb.origin() - pa.origin()).dot(&n).abs() <= tol;
    }
    let cyl_of = |s: &Surface| -> Option<ocad_geom::Cylinder> {
        match s {
            Surface::Cylinder(c) => Some(c.clone()),
            Surface::Extrusion(e) => e.as_cylinder(),
            _ => None,
        }
    };
    if let (Some(ca), Some(cb)) = (cyl_of(a), cyl_of(b)) {
        if (ca.radius() - cb.radius()).abs() > tol || ca.axis().cross(&cb.axis()).norm() > 1.0e-7 {
            return false;
        }
        let d = cb.origin() - ca.origin();
        return (d - ca.axis() * d.dot(&ca.axis())).norm() <= tol;
    }
    match (a, b) {
        (Surface::Sphere(sa), Surface::Sphere(sb)) => {
            (sa.center() - sb.center()).norm() <= tol && (sa.radius() - sb.radius()).abs() <= tol
        }
        (Surface::Cone(ca), Surface::Cone(cb)) => {
            (ca.apex() - cb.apex()).norm() <= tol
                && ca.axis().cross(&cb.axis()).norm() <= 1.0e-7
                && ca.axis().dot(&cb.axis()) > 0.0
                && (ca.semi_angle() - cb.semi_angle()).abs() <= 1.0e-9
        }
        (Surface::Torus(ta), Surface::Torus(tb)) => {
            (ta.center() - tb.center()).norm() <= tol
                && ta.z_dir().cross(&tb.z_dir()).norm() <= 1.0e-7
                && (ta.major_radius() - tb.major_radius()).abs() <= tol
                && (ta.minor_radius() - tb.minor_radius()).abs() <= tol
        }
        _ => false,
    }
}

/// Whether two same-domain face images traverse their shared edge in
/// opposite directions (their outward orientations differ).
fn face_orientation_differs(a: &FaceImage, b: &FaceImage) -> bool {
    let Some(edge) = a.edge_set.first() else {
        return false;
    };
    let dir_of = |img: &FaceImage| -> Option<bool> {
        for lp in &img.loops {
            for use_ in &lp.uses {
                if use_.edge == *edge {
                    return Some(use_.sense.is_forward());
                }
            }
        }
        None
    };
    match (dir_of(a), dir_of(b)) {
        (Some(da), Some(db)) => da != db,
        _ => false,
    }
}

/// Computes the face's outward normal and the in-face direction leaving
/// the edge for one oriented boundary use.
fn edge_frame(
    edge_geom: &ocad_brep::EdgeGeometry,
    surface: &Surface,
    sense: bool,
    flip: bool,
    dir: bool,
) -> Option<(Vector3<f64>, Vector3<f64>)> {
    let (lo, hi) = edge_geom.range;
    let mid = 0.5 * (lo + hi);
    let point = edge_geom.curve.point(mid).ok()?;
    let mut tangent = edge_geom.curve.derivative(mid).ok()?;
    let norm = tangent.norm();
    if norm <= 1.0e-14 {
        return None;
    }
    tangent /= norm;
    let area_normal = {
        let (u, v) = surface_to_uv(surface, point).ok()?;
        let (du, dv) = surface.derivatives(u, v).ok()?;
        let n = du.cross(&dv);
        let nnorm = n.norm();
        if nnorm <= 1.0e-14 {
            return None;
        }
        n / nnorm
    };
    let mut normal = if sense {
        crate::boolean::geometric_surface_normal(surface, point).unwrap_or(area_normal)
    } else {
        area_normal
    };
    let nnorm = normal.norm();
    if nnorm <= 1.0e-14 {
        return None;
    }
    normal /= nnorm;
    if !sense {
        normal = -normal;
    }
    if flip {
        normal = -normal;
    }
    let tangent = (tangent - normal * tangent.dot(&normal)).normalize();
    let travel = if dir { tangent } else { -tangent };
    let inward = normal.cross(&travel);
    let inorm = inward.norm();
    if inorm <= 1.0e-14 {
        return None;
    }
    Some((normal, inward / inorm))
}

type OccKey = (FaceId, bool);

/// One edge use of a face occurrence for shell assembly.
#[derive(Clone)]
struct ShellEdgeUse {
    edge: EdgeId,
    dir: bool,
    normal: Vector3<f64>,
    inward: Vector3<f64>,
}

/// The edge uses of one occurrence in the precomputed table.
fn shell_uses<'a>(
    occ: OccKey,
    occ_index: &BTreeMap<OccKey, usize>,
    occ_uses: &'a [Vec<ShellEdgeUse>],
) -> &'a [ShellEdgeUse] {
    occ_index
        .get(&occ)
        .map_or(&[], |&oi| occ_uses[oi].as_slice())
}

/// Whether the edge appears more than once on the face (a periodic seam).
fn edge_closed_on_face(face: FaceId, edge: EdgeId, faces: &BTreeMap<FaceId, FaceDef>) -> bool {
    faces.get(&face).is_some_and(|def| {
        def.loops
            .iter()
            .flat_map(|lp| lp.iter())
            .filter(|&&(e, _)| e == edge)
            .count()
            > 1
    })
}

/// The signed angle between two face interior directions around the shared
/// edge, in [0, 2*pi). A missing frame yields the maximum angle so an
/// unreliable candidate never wins over a well-defined one.
fn face_off_angle(a: &ShellEdgeUse, b: &ShellEdgeUse) -> f64 {
    let an = a.normal.norm();
    let am = a.inward.norm();
    let bn = b.normal.norm();
    let bm = b.inward.norm();
    if an <= 1.0e-12 || am <= 1.0e-12 || bn <= 1.0e-12 || bm <= 1.0e-12 {
        return std::f64::consts::TAU;
    }
    let na = a.normal / an;
    let ma = a.inward / am;
    let mb = b.inward / bm;
    let axis = na.cross(&ma);
    let axis_norm = axis.norm();
    if axis_norm <= 1.0e-12 {
        return std::f64::consts::TAU;
    }
    let axis = axis / axis_norm;
    let angle = axis.dot(&ma.cross(&mb)).atan2(ma.dot(&mb).clamp(-1.0, 1.0));
    if angle < 0.0 {
        angle + std::f64::consts::TAU
    } else {
        angle
    }
}

/// Picks the candidate face making the smallest turn around the current
/// edge use (the reference minimal-angle rule for shell growth).
fn select_face_off(current: &ShellEdgeUse, cands: &[(OccKey, ShellEdgeUse)]) -> Option<OccKey> {
    let mut best: Option<(f64, OccKey)> = None;
    for (occ, use_) in cands {
        let angle = face_off_angle(current, use_);
        if best.is_none_or(|(a, _)| angle <= a) {
            best = Some((angle, *occ));
        }
    }
    best.map(|(_, occ)| occ)
}

/// Whether a shell's non-degenerate edges pair up (every edge used an even
/// number of times and at least one boundary edge present).
fn shell_is_closed(
    shell: &[OccKey],
    occ_index: &BTreeMap<OccKey, usize>,
    occ_uses: &[Vec<ShellEdgeUse>],
) -> bool {
    let mut parity: BTreeSet<EdgeId> = BTreeSet::new();
    let mut has_boundary = false;
    for &occ in shell {
        for u in shell_uses(occ, occ_index, occ_uses) {
            has_boundary = true;
            if !parity.insert(u.edge) {
                parity.remove(&u.edge);
            }
        }
    }
    has_boundary && parity.is_empty()
}

/// Reorients the faces of a regular block so every shared non-seam edge is
/// traversed in opposite directions by its two users, keeping the first
/// face's orientation as the anchor.
fn orient_regular_shell(
    shapes: Vec<OccKey>,
    faces: &BTreeMap<FaceId, FaceDef>,
    occ_index: &BTreeMap<OccKey, usize>,
    occ_uses: &[Vec<ShellEdgeUse>],
) -> Vec<OccKey> {
    if shapes.is_empty() {
        return Vec::new();
    }
    let initial_flips: Vec<bool> = shapes.iter().map(|(_, flip)| *flip).collect();
    let mut toggled = vec![false; shapes.len()];
    let mut edge_lists: BTreeMap<EdgeId, Vec<(usize, bool)>> = BTreeMap::new();
    let mut edge_order: Vec<EdgeId> = Vec::new();
    for (i, &occ) in shapes.iter().enumerate() {
        for u in shell_uses(occ, occ_index, occ_uses) {
            let entry = edge_lists.entry(u.edge).or_insert_with(|| {
                edge_order.push(u.edge);
                Vec::new()
            });
            if entry.iter().all(|&(idx, _)| idx != i) {
                entry.push((i, u.dir));
            }
        }
    }
    let mut processed = vec![false; shapes.len()];
    let mut order: Vec<usize> = Vec::new();
    for edge in edge_order {
        let Some(list) = edge_lists.get(&edge) else {
            continue;
        };
        if list.len() != 2 {
            continue;
        }
        let (i, raw_i) = list[0];
        let (j, raw_j) = list[1];
        let p_i = processed[i];
        let p_j = processed[j];
        if p_i && p_j {
            continue;
        }
        if !p_i && !p_j {
            processed[i] = true;
            order.push(i);
        }
        let or_i = raw_i ^ toggled[i];
        let or_j = raw_j ^ toggled[j];
        let seam = edge_closed_on_face(shapes[i].0, edge, faces)
            || edge_closed_on_face(shapes[j].0, edge, faces);
        if !p_j {
            if or_i == or_j && !seam {
                toggled[j] = !toggled[j];
            }
            processed[j] = true;
            order.push(j);
        } else if !p_i {
            if or_i == or_j && !seam {
                toggled[i] = !toggled[i];
            }
            processed[i] = true;
            order.push(i);
        }
    }
    for edge in edge_lists.keys() {
        let Some(list) = edge_lists.get(edge) else {
            continue;
        };
        if list.len() == 2 {
            continue;
        }
        for &(i, _) in list {
            if !processed[i] {
                processed[i] = true;
                order.push(i);
            }
        }
    }
    for (i, done) in processed.iter().enumerate() {
        if !*done {
            order.push(i);
        }
    }
    order
        .into_iter()
        .map(|i| (shapes[i].0, initial_flips[i] ^ toggled[i]))
        .collect()
}

/// Splits one non-regular face block into closed shells: first grows shells
/// along free edges choosing the minimal-angle neighbour, then refines each
/// shell along branch edges (edges shared by more than two uses or used in
/// the same direction by both faces).
fn split_block(
    shapes_in: &[OccKey],
    faces: &BTreeMap<FaceId, FaceDef>,
    occ_index: &BTreeMap<OccKey, usize>,
    occ_uses: &[Vec<ShellEdgeUse>],
) -> Vec<Vec<OccKey>> {
    let shapes: Vec<OccKey> = shapes_in.to_vec();
    let mut active: BTreeSet<OccKey> = shapes.iter().copied().collect();
    let build_edge_map = |active: &BTreeSet<OccKey>| -> BTreeMap<EdgeId, Vec<OccKey>> {
        let mut map: BTreeMap<EdgeId, Vec<OccKey>> = BTreeMap::new();
        for &occ in &shapes {
            if !active.contains(&occ) {
                continue;
            }
            for u in shell_uses(occ, occ_index, occ_uses) {
                map.entry(u.edge).or_default().push(occ);
            }
        }
        map
    };
    loop {
        let edge_map = build_edge_map(&active);
        let before = active.len();
        for list in edge_map.values() {
            if list.len() == 1 {
                active.remove(&list[0]);
            }
        }
        if active.is_empty() {
            return Vec::new();
        }
        if active.len() == before {
            break;
        }
    }
    let edge_map = build_edge_map(&active);
    let lf_connected: Vec<OccKey> = shapes
        .iter()
        .copied()
        .filter(|occ| active.contains(occ))
        .collect();
    if lf_connected.is_empty() {
        return Vec::new();
    }
    let mut boundary_faces: BTreeSet<FaceId> = BTreeSet::new();
    for &occ in &lf_connected {
        if !boundary_faces.insert(occ.0) {
            boundary_faces.remove(&occ.0);
        }
    }
    let n_shapes = lf_connected.len();
    let mut added: BTreeSet<OccKey> = BTreeSet::new();
    let mut loops_out: Vec<Vec<OccKey>> = Vec::new();
    let mut all_taken = false;
    for &start_occ in &lf_connected {
        if all_taken {
            break;
        }
        if !added.insert(start_occ) {
            continue;
        }
        let mut shell: Vec<OccKey> = vec![start_occ];
        let mut mefp: BTreeMap<EdgeId, usize> = BTreeMap::new();
        for u in shell_uses(start_occ, occ_index, occ_uses) {
            *mefp.entry(u.edge).or_insert(0) += 1;
        }
        let mut qi = 0usize;
        while qi < shell.len() {
            let cur = shell[qi];
            qi += 1;
            let is_boundary = boundary_faces.contains(&cur.0);
            let cur_uses: Vec<ShellEdgeUse> = shell_uses(cur, occ_index, occ_uses).to_vec();
            for u_cur in &cur_uses {
                if mefp.get(&u_cur.edge).copied().unwrap_or(0) > 1 {
                    continue;
                }
                let Some(list) = edge_map.get(&u_cur.edge) else {
                    continue;
                };
                if list.is_empty() {
                    continue;
                }
                let mut cands: Vec<(OccKey, ShellEdgeUse)> = Vec::new();
                let mut seen: BTreeSet<OccKey> = BTreeSet::new();
                for &cand_occ in list {
                    if cand_occ.0 == cur.0 {
                        continue;
                    }
                    if added.contains(&cand_occ) {
                        continue;
                    }
                    if !active.contains(&cand_occ) {
                        continue;
                    }
                    if !seen.insert(cand_occ) {
                        continue;
                    }
                    let cand_uses = shell_uses(cand_occ, occ_index, occ_uses);
                    if let Some(u_c) = cand_uses
                        .iter()
                        .find(|u| u.edge == u_cur.edge && u.dir != u_cur.dir)
                    {
                        cands.push((cand_occ, u_c.clone()));
                    }
                }
                if cands.is_empty() {
                    continue;
                }
                let non_boundary: Vec<OccKey> = cands
                    .iter()
                    .filter(|(occ, _)| !boundary_faces.contains(&occ.0))
                    .map(|(occ, _)| *occ)
                    .collect();
                let selected = if is_boundary && non_boundary.len() == 1 {
                    Some(non_boundary[0])
                } else if cands.len() == 1 {
                    Some(cands[0].0)
                } else {
                    select_face_off(u_cur, &cands)
                };
                if let Some(sel) = selected
                    && added.insert(sel)
                {
                    shell.push(sel);
                    for u in shell_uses(sel, occ_index, occ_uses) {
                        *mefp.entry(u.edge).or_insert(0) += 1;
                    }
                }
            }
        }
        let refined = refine_shell(&shell, occ_index, occ_uses);
        let refined_len = refined.len();
        let mut not_closed: Vec<Vec<OccKey>> = Vec::new();
        for sh in refined {
            if shell_is_closed(&sh, occ_index, occ_uses) {
                loops_out.push(sh);
            } else {
                not_closed.push(sh);
            }
        }
        let _ = faces;
        all_taken = added.len() == n_shapes;
        if all_taken {
            break;
        }
        if refined_len == 1 {
            continue;
        }
        for sh in not_closed {
            for occ in sh {
                added.remove(&occ);
            }
        }
    }
    loops_out
}

/// Splits a grown shell at branch edges into edge-connected sub-shells.
fn refine_shell(
    shell: &[OccKey],
    occ_index: &BTreeMap<OccKey, usize>,
    occ_uses: &[Vec<ShellEdgeUse>],
) -> Vec<Vec<OccKey>> {
    if shell.is_empty() {
        return Vec::new();
    }
    let mut mef: BTreeMap<EdgeId, Vec<(OccKey, bool)>> = BTreeMap::new();
    for &occ in shell {
        for u in shell_uses(occ, occ_index, occ_uses) {
            mef.entry(u.edge).or_default().push((occ, u.dir));
        }
    }
    let mut branch_edges: BTreeSet<EdgeId> = BTreeSet::new();
    for (&edge, list) in &mef {
        if list.len() > 2 {
            branch_edges.insert(edge);
            continue;
        }
        if list.len() == 2 && list[0].1 == list[1].1 {
            branch_edges.insert(edge);
        }
    }
    if branch_edges.is_empty() {
        return vec![shell.to_vec()];
    }
    let mut processed: BTreeSet<OccKey> = BTreeSet::new();
    let mut out: Vec<Vec<OccKey>> = Vec::new();
    for &start in shell {
        if !processed.insert(start) {
            continue;
        }
        let mut component: Vec<OccKey> = vec![start];
        let mut component_faces: BTreeSet<FaceId> = BTreeSet::new();
        component_faces.insert(start.0);
        let mut frontier: Vec<OccKey> = vec![start];
        loop {
            let mut next: Vec<OccKey> = Vec::new();
            for &fp in &frontier {
                let edges: Vec<EdgeId> = shell_uses(fp, occ_index, occ_uses)
                    .iter()
                    .map(|u| u.edge)
                    .collect();
                for edge in edges {
                    if branch_edges.contains(&edge) {
                        continue;
                    }
                    let Some(list) = mef.get(&edge) else {
                        continue;
                    };
                    for &(fp1, _) in list {
                        if fp1.0 == fp.0 || component_faces.contains(&fp1.0) {
                            continue;
                        }
                        if processed.insert(fp1) {
                            component_faces.insert(fp1.0);
                            component.push(fp1);
                            next.push(fp1);
                        }
                    }
                }
            }
            if next.is_empty() {
                break;
            }
            frontier = next;
        }
        out.push(component);
    }
    out
}

/// Groups oriented face occurrences into closed shells by the reference
/// shell-splitting traversal: faces with free boundary edges are pruned,
/// edge-connected face blocks are oriented as shells or split along
/// non-manifold edges by the minimal-angle neighbour rule, and every grown
/// shell is refined at branch edges.
fn assemble_shells(
    occurrences: &[OccKey],
    faces: &BTreeMap<FaceId, FaceDef>,
    body: &Body,
    _section_edges: &BTreeSet<EdgeId>,
    _occurrence_sides: Option<&BTreeMap<OccKey, BTreeSet<Side>>>,
) -> Vec<Vec<OccKey>> {
    let occs: Vec<OccKey> = occurrences.to_vec();
    if occs.is_empty() {
        return Vec::new();
    }
    let occ_index: BTreeMap<OccKey, usize> =
        occs.iter().enumerate().map(|(i, &occ)| (occ, i)).collect();
    let mut occ_uses: Vec<Vec<ShellEdgeUse>> = vec![Vec::new(); occs.len()];
    for (oi, &(face, flip)) in occs.iter().enumerate() {
        let Some(def) = faces.get(&face) else {
            continue;
        };
        for lp in &def.loops {
            for &(edge, dir) in lp {
                let Ok(eg) = body.edge(edge) else {
                    continue;
                };
                if eg.degenerated {
                    continue;
                }
                let dir_actual = dir ^ flip;
                let (normal, inward) = edge_frame(eg, &def.surface, def.sense, flip, dir_actual)
                    .unwrap_or_else(|| (Vector3::zeros(), Vector3::zeros()));
                occ_uses[oi].push(ShellEdgeUse {
                    edge,
                    dir: dir_actual,
                    normal,
                    inward,
                });
            }
        }
    }
    let mut avoided: BTreeSet<OccKey> = BTreeSet::new();
    loop {
        let mut em: BTreeMap<EdgeId, Vec<OccKey>> = BTreeMap::new();
        for &occ in &occs {
            if avoided.contains(&occ) {
                continue;
            }
            for u in shell_uses(occ, &occ_index, &occ_uses) {
                em.entry(u.edge).or_default().push(occ);
            }
        }
        let before = avoided.len();
        for (&edge, list) in &em {
            if list.len() == 1 {
                avoided.insert(list[0]);
            } else if list.len() == 2 && list[0].0 == list[1].0 {
                if edge_closed_on_face(list[0].0, edge, faces) {
                    continue;
                }
                avoided.insert(list[0]);
                avoided.insert(list[1]);
            }
        }
        if avoided.len() == before {
            break;
        }
    }
    let mut start_faces: Vec<OccKey> = Vec::new();
    let mut first_of_face: BTreeSet<FaceId> = BTreeSet::new();
    let mut multi_connected: BTreeSet<FaceId> = BTreeSet::new();
    for &occ in &occs {
        if avoided.contains(&occ) {
            continue;
        }
        if first_of_face.insert(occ.0) {
            start_faces.push(occ);
        } else {
            multi_connected.insert(occ.0);
        }
    }
    let mut edge_faces: BTreeMap<EdgeId, Vec<usize>> = BTreeMap::new();
    let mut start_edge_counts: BTreeMap<EdgeId, usize> = BTreeMap::new();
    for (si, &occ) in start_faces.iter().enumerate() {
        for u in shell_uses(occ, &occ_index, &occ_uses) {
            *start_edge_counts.entry(u.edge).or_insert(0) += 1;
            edge_faces.entry(u.edge).or_default().push(si);
        }
    }
    let mut blocks: Vec<Vec<usize>> = Vec::new();
    let mut seen = vec![false; start_faces.len()];
    for s in 0..start_faces.len() {
        if seen[s] {
            continue;
        }
        let mut block: Vec<usize> = Vec::new();
        let mut queue = std::collections::VecDeque::new();
        queue.push_back(s);
        seen[s] = true;
        while let Some(fi) = queue.pop_front() {
            block.push(fi);
            for u in shell_uses(start_faces[fi], &occ_index, &occ_uses) {
                if let Some(list) = edge_faces.get(&u.edge) {
                    for &ni in list {
                        if !seen[ni] {
                            seen[ni] = true;
                            queue.push_back(ni);
                        }
                    }
                }
            }
        }
        blocks.push(block);
    }
    let mut shells: Vec<Vec<OccKey>> = Vec::new();
    for block in blocks {
        let mut regular = true;
        let mut lcs: Vec<OccKey> = Vec::new();
        for &fi in &block {
            let occ = start_faces[fi];
            if multi_connected.contains(&occ.0) {
                regular = false;
                lcs.push((occ.0, false));
                lcs.push((occ.0, true));
            } else {
                lcs.push(occ);
                if regular {
                    for u in shell_uses(occ, &occ_index, &occ_uses) {
                        if start_edge_counts.get(&u.edge).copied().unwrap_or(0) != 2 {
                            regular = false;
                            break;
                        }
                    }
                }
            }
        }
        if regular {
            shells.push(orient_regular_shell(lcs, faces, &occ_index, &occ_uses));
        } else {
            shells.extend(split_block(&lcs, faces, &occ_index, &occ_uses));
        }
    }
    shells
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod section_candidate_tests {
    use super::*;
    use ocad_geom::Line3;

    #[test]
    fn section_candidates_dedup_within_their_tolerance() {
        let edge = |y: f64, tolerance: f64| SectionEdge {
            curve: Curve3::Line(Line3::try_new(Point3::new(0.0, y, 0.0), Vector3::x()).unwrap()),
            range: (0.0, 1.0),
            tolerance,
        };
        let mut candidates = Vec::new();
        push_section_candidate(&mut candidates, edge(0.0, 0.003), 1.0e-7);
        push_section_candidate(&mut candidates, edge(0.0005, 0.003), 1.0e-7);
        assert_eq!(candidates.len(), 1);
        push_section_candidate(
            &mut candidates,
            SectionEdge {
                curve: Curve3::Line(
                    Line3::try_new(Point3::new(0.0, 0.01, 0.0), Vector3::x()).unwrap(),
                ),
                range: (0.0, 1.0),
                tolerance: 0.003,
            },
            1.0e-7,
        );
        assert_eq!(candidates.len(), 2);
    }
}
