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
use ocad_brep::{Body, Curve3, DEFAULT_VERTEX_TOLERANCE, Surface};
use ocad_build::BodyBuilder;
use ocad_kernel::fast_path::{self, PathId};
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, SolidId, VertexId};
use ocad_topoalgo::{
    ClassifyCache, PointClass, SplitEngine, SplitTolerance, classify_point_cached, surface_to_uv,
};

use crate::boolean::{BoolError, BoolOp, Side, all_regions, split_table_to_split};
use crate::settle::Reach;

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
        if let [a, b] = self.engine.bodies.as_slice()
            && !fuse.cells.iter().any(|cell| cell.sides.len() > 1)
            && share_material(a, b)
        {
            return Err(BoolError::InvalidResult(
                "the operands overlap, but no common part was found: an intersection was missed"
                    .into(),
            ));
        }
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

/// Whether a vertex or the middle of an edge of one solid is well inside the
/// other. Only such points are read: an overlap they all miss is not found.
fn share_material(a: &Body, b: &Body) -> bool {
    /// How many times the bodies' own tolerance a point must be clear of the
    /// other's faces.
    const CLEAR: f64 = 10.0;
    let edges = |body: &Body| (0..body.topo().len_edges() as u32).map(EdgeId);
    let widest = [a, b].iter().fold(PRECISION_CONFUSION, |widest, body| {
        edges(body)
            .filter_map(|edge| body.edge(edge).ok())
            .fold(widest, |widest, edge| widest.max(edge.tolerance))
    });
    let deep = Tolerances {
        linear: CLEAR * widest,
        angular: PRECISION_ANGULAR,
    };
    let within = |of: &Body, other: &Body| {
        let vertices = (0..of.topo().len_vertices() as u32).map(ocad_topo::VertexId);
        let middles = edges(of).filter_map(|edge| {
            let edge = of.edge(edge).ok().filter(|edge| !edge.degenerated)?;
            edge.curve.point(0.5 * (edge.range.0 + edge.range.1)).ok()
        });
        let mut cache = ClassifyCache::new();
        vertices
            .filter_map(|vertex| of.point(vertex).ok())
            .chain(middles)
            .any(|p| {
                ocad_topoalgo::classify_point_in_body(other, p, &deep, &mut cache)
                    == Ok(PointClass::Inside)
            })
    };
    within(a, b) || within(b, a)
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
    if let Some(body) = crate::boolean::with_an_empty_operand(op, a, b) {
        return Ok(body);
    }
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
    // Whichever of the two can be moved without the other.
    let settled = |reach: Reach| {
        let moved = crate::settle::settled_on(b, a, reach, t).map(|moved| (None, Some(moved)));
        moved.or_else(|| crate::settle::settled_on(a, b, reach, t).map(|moved| (Some(moved), None)))
    };
    let near = settled(Reach::Hair).unwrap_or_default();
    let (near_a, near_b) = (near.0.as_ref().unwrap_or(a), near.1.as_ref().unwrap_or(b));
    let made = combined(op, near_a, near_b, t);
    let Some(wide) = settled(Reach::Grazing) else {
        return made;
    };
    let holds = |body: &Body| holds_up(op, a, b, body, t);
    if made.as_ref().is_ok_and(holds) {
        return made;
    }
    let (wide_a, wide_b) = (wide.0.as_ref().unwrap_or(a), wide.1.as_ref().unwrap_or(b));
    match combined(op, wide_a, wide_b, t) {
        Ok(body) if holds(&body) => Ok(body),
        _ => made,
    }
}

/// Whether `made` has no defects, and as much of it in common to both as a
/// grid of points finds.
fn holds_up(op: BoolOp, a: &Body, b: &Body, made: &Body, t: &Tolerances) -> bool {
    const PARTS: usize = 10;
    let options = ocad_healing::HealingOptions::new(*t);
    if !ocad_healing::analyze(made, &options).is_valid() {
        return false;
    }
    let volume = |body: &Body| -> Option<f64> {
        (0..body.topo().len_solids() as u32)
            .map(|solid| ocad_topoalgo::solid_volume(body, SolidId(solid), t).ok())
            .sum()
    };
    let (Some(of_a), Some(of_b), Some(of_made)) = (volume(a), volume(b), volume(made)) else {
        return true;
    };
    let common = match op {
        BoolOp::Fuse => of_a + of_b - of_made,
        BoolOp::Common => of_made,
        BoolOp::Cut => of_a - of_made,
    };
    let bounds = [a, b].map(ocad_topoalgo::body_bounds_tight);
    let [Some(one), Some(two)] = bounds else {
        return true;
    };
    let (low, high) = (one.min.sup(&two.min), one.max.inf(&two.max));
    let sides = high - low;
    if sides.min() <= 0.0 {
        return true;
    }
    let mut caches = [ClassifyCache::new(), ClassifyCache::new()];
    let mut inside = 0;
    for k in 0..PARTS.pow(3) {
        let place = [k % PARTS, k / PARTS % PARTS, k / PARTS.pow(2)];
        let at = |n: usize| low[n] + sides[n] * (place[n] as f64 + 0.5) / PARTS as f64;
        let p = Point3::new(at(0), at(1), at(2));
        let both = [a, b].iter().zip(&mut caches).all(|(body, cache)| {
            ocad_topoalgo::classify_point_in_body(body, p, t, cache) == Ok(PointClass::Inside)
        });
        inside += usize::from(both);
    }
    let all = sides.x * sides.y * sides.z;
    let count = PARTS.pow(3) as f64;
    let share = inside as f64 / count;
    // Three deviations of as many random points, and a few points more.
    let spread = 3.0 * (share * (1.0 - share) / count).sqrt() + 4.0 / count;
    (common - share * all).abs() <= spread * all
}

/// The boolean of two solids, neither empty, as they stand.
fn combined(op: BoolOp, a: &Body, b: &Body, t: &Tolerances) -> Result<Body, BoolError> {
    let turned = (
        crate::ball_frame::turned_clear_of(a, b)
            .or_else(|| crate::ball_frame::turned_off_crossing_of(a, b)),
        crate::ball_frame::turned_clear_of(b, a)
            .or_else(|| crate::ball_frame::turned_to_meridian_of(b, a))
            .or_else(|| crate::ball_frame::turned_off_crossing_of(b, a)),
    );
    let (a, b) = (
        turned.0.as_ref().unwrap_or(a),
        turned.1.as_ref().unwrap_or(b),
    );
    if let Some(body) = fast_boolean(op, a, b, t)? {
        return Ok(body);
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
    let body = crate::blend::reorder_reference_body(&body, &[a, b], Some((0, FaceId(0))), None);
    let body = without_bare_edges(body, t);
    Ok(crate::pinch::parted(&body, t).unwrap_or(body))
}

/// `body` rid of edges no face uses, such as a line two solids only touch
/// along: they bound nothing of a solid.
fn without_bare_edges(body: Body, t: &Tolerances) -> Body {
    let topo = body.topo();
    let faces = (0..topo.len_faces() as u32).filter_map(|face| topo.face_loops(FaceId(face)));
    let used: std::collections::BTreeSet<_> = faces
        .flatten()
        .flat_map(|loop_| loop_.uses.iter().map(|use_| use_.edge))
        .collect();
    if topo.len_solids() == 0 || used.len() == topo.len_edges() {
        return body;
    }
    match crate::solids::gathered(std::slice::from_ref(&body), t) {
        Ok(kept) if kept.topo().len_faces() == topo.len_faces() => kept,
        // Loose faces or edges held by no solid stay as they are.
        _ => body,
    }
}

/// The boolean of two solids one of which lies inside the other, their faces
/// nowhere near each other, where it is one of them or nothing: then one
/// holds the other whole as soon as it holds one point of it. Left to the
/// general fuse are solids apart and a cavity the size of the whole tool.
fn solid_within(op: BoolOp, a: &Body, b: &Body, t: &Tolerances) -> Option<Body> {
    let whole = |body: &Body| {
        let held = body
            .solid_all_faces(SolidId(0))
            .map_or(0, |faces| faces.len());
        body.topo().len_solids() == 1 && held == body.topo().len_faces()
    };
    if !(whole(a) && whole(b) && ocad_topoalgo::boundaries_apart(a, b, t)) {
        return None;
    }
    let holds = |outer: &Body, inner: &Body| {
        let first = (0..inner.topo().len_edges() as u32)
            .find_map(|edge| inner.topo().edge_start(EdgeId(edge)))?;
        let point = inner.point(first).ok()?;
        let class = classify_point_cached(outer, SolidId(0), point, t, &mut ClassifyCache::new());
        Some(class.ok()? == PointClass::Inside)
    };
    if holds(b, a)? {
        return Some(match op {
            BoolOp::Fuse => b.clone(),
            BoolOp::Common => a.clone(),
            BoolOp::Cut => Body::new(),
        });
    }
    match op {
        BoolOp::Cut => None,
        _ if !holds(a, b)? => None,
        BoolOp::Fuse => Some(a.clone()),
        BoolOp::Common => Some(b.clone()),
    }
}

/// The fast paths of a boolean of two solids, in the order they are tried
/// before the general fuse. Each declines with `None`, leaving the case to
/// the next and at last to the general fuse; an error is a real failure.
fn fast_boolean(op: BoolOp, a: &Body, b: &Body, t: &Tolerances) -> Result<Option<Body>, BoolError> {
    if let Some(body) =
        fast_path::attempt_result(PathId::HalfSpaceClip, || half_space_clip(op, a, b, t))?
    {
        return Ok(Some(body));
    }
    let same = || crate::same_solid::same_solid(a, b, t).then_some(());
    if fast_path::attempt(PathId::SameSolid, same).is_some() {
        return Ok(Some(match op {
            BoolOp::Fuse | BoolOp::Common => a.clone(),
            BoolOp::Cut => Body::new(),
        }));
    }
    if let Some(body) = fast_path::attempt(PathId::SolidWithin, || solid_within(op, a, b, t)) {
        return Ok(Some(body));
    }
    if let Some(body) = fast_path::attempt(PathId::SolidSameCarrier, || {
        crate::boolean::same_carrier_solid_containment(op, a, b, t)
    }) {
        return Ok(Some(body));
    }
    Ok(fast_path::attempt(PathId::SharedSphereCarrier, || {
        if !(balls_and_planes(a) && balls_and_planes(b))
            || !crate::boolean::shares_sphere_carrier(a, b)
        {
            return None;
        }
        crate::boolean::boolean(op, a, b, t).ok()
    }))
}

/// Whether spheres and planes are all that bounds `body`: the region pipeline
/// spends seconds on other walls before it gives up.
fn balls_and_planes(body: &Body) -> bool {
    (0..body.topo().len_faces() as u32).all(|face| {
        body.face(FaceId(face)).is_ok_and(|geometry| {
            matches!(geometry.surface, Surface::Sphere(_) | Surface::Plane(_))
        })
    })
}

/// A solid clipped by a one-face half-space on a plane, either operand
/// the half-space; `None` when neither is one.
fn half_space_clip(
    op: BoolOp,
    a: &Body,
    b: &Body,
    t: &Tolerances,
) -> Result<Option<Body>, BoolError> {
    if let Some((origin, normal)) = halfspace_plane(b) {
        return clip_by_halfspace_plane(op, a, origin, normal, t, true).map(Some);
    }
    if let Some((origin, normal)) = halfspace_plane(a) {
        return clip_by_halfspace_plane(op, b, origin, normal, t, false).map(Some);
    }
    Ok(None)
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
        Surface::Spline(spline) => {
            fast_path::attempt(PathId::HalfSpaceCarrier, || spline.plane_carrier())?
        }
        Surface::Extrusion(extrusion) => fast_path::attempt(PathId::HalfSpaceCarrier, || {
            extrusion
                .as_plane()
                .or_else(|| extrusion.as_plane_geometric())
        })?,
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
pub(crate) struct SectionEdge {
    pub curve: Curve3,
    pub range: (f64, f64),
    tolerance: f64,
    ends: Option<(Point3<f64>, Point3<f64>)>,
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

/// Runs the split engine over two solid bodies and returns the section
/// curves as an edge-and-vertex body (the staged `bopsection` consumer).
pub fn section_with_builder(a: &Body, b: &Body, t: &Tolerances) -> Result<Body, BoolError> {
    section_with_builder_ff(a, b, t).map(|(body, _)| body)
}

/// [`section_with_builder`] that also reports whether any section curve
/// came from the face/face intersection stage (rather than only boundary
/// or shared-edge images).
pub fn section_with_builder_ff(
    a: &Body,
    b: &Body,
    t: &Tolerances,
) -> Result<(Body, bool), BoolError> {
    let (edges, from_ff) = section_edges(a, b, t.linear.max(1.0e-6), t)?;
    Ok((section_body(edges, t)?, from_ff))
}

/// The section curves of two bodies with their ranges, and whether any came
/// from the face/face intersection stage. Curves within `apart` of each other
/// all along count as one.
pub(crate) fn section_edges(
    a: &Body,
    b: &Body,
    apart: f64,
    t: &Tolerances,
) -> Result<(Vec<SectionEdge>, bool), BoolError> {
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
    let table = &engine.table;
    let mut candidates: Vec<SectionEdge> = Vec::new();
    let mut seen_segments: BTreeSet<ocad_topoalgo::SegmentId> = BTreeSet::new();
    let mut add_segment = |sid: ocad_topoalgo::SegmentId, candidates: &mut Vec<SectionEdge>| {
        if !seen_segments.insert(sid) {
            return;
        }
        let segment = table.segment(sid);
        let edge_row = segment.edge.unwrap_or(segment.original_edge);
        if edge_row.0 == u32::MAX {
            return;
        }
        let Some(curve) = table.edge_curve(edge_row).cloned() else {
            return;
        };
        let mut range = segment.range();
        let (v0, v1) = segment.indices();
        let mut ends = (table.vertex_point(v0), table.vertex_point(v1));
        if range.0 > range.1 {
            range = (range.1, range.0);
            ends = (ends.1, ends.0);
        }
        if range.1 - range.0 <= 1.0e-14 {
            return;
        }
        candidates.push(SectionEdge {
            curve,
            range,
            tolerance: table.tolerance_of(edge_row).max(t.linear).max(1.0e-9),
            ends: Some(ends),
        });
    };
    // Section edges from the faces' section block books.
    for i in 0..table.nb_source() {
        let face_row = ocad_topoalgo::RowId(i as u32);
        if table.row(face_row).kind != ocad_topoalgo::RowKind::Face {
            continue;
        }
        if !matches!(table.row(face_row).operand, 0 | 1) {
            continue;
        }
        let Some(sides) = table.sides_of(face_row) else {
            continue;
        };
        for &sid in &sides.blocks_sc {
            add_segment(sid, &mut candidates);
        }
    }
    // Common-block representative edges (the reference's edge/face blocks).
    for gi in 0..table.group_count() {
        let group = table.group(ocad_topoalgo::GroupId(gi as u32));
        if group.faces.is_empty() {
            continue;
        }
        if let Some(rep) = group.representative() {
            add_segment(rep, &mut candidates);
        }
    }
    // Shared argument edges: images of source edges that appear in both
    // arguments (the reference's argument-boundary image census).
    let mut operand_images: [BTreeSet<ocad_topoalgo::RowId>; 2] =
        [BTreeSet::new(), BTreeSet::new()];
    for i in 0..table.nb_source() {
        let row_id = ocad_topoalgo::RowId(i as u32);
        let row = table.row(row_id);
        if row.kind != ocad_topoalgo::RowKind::Edge || row.operand > 1 {
            continue;
        }
        let segments = table.segments_of(row_id);
        if segments.is_empty() {
            operand_images[row.operand as usize].insert(row_id);
        } else {
            for &sid in segments {
                let segment = table.segment(sid);
                operand_images[row.operand as usize]
                    .insert(segment.edge.unwrap_or(segment.original_edge));
            }
        }
    }
    for &row_id in operand_images[0].intersection(&operand_images[1]) {
        let Some(curve) = table.edge_curve(row_id).cloned() else {
            continue;
        };
        let Some(mut range) = table.row(row_id).edge_range else {
            continue;
        };
        if range.0 > range.1 {
            range = (range.1, range.0);
        }
        if range.1 - range.0 <= 1.0e-14 {
            continue;
        }
        let edge = SectionEdge {
            curve,
            range,
            tolerance: table.tolerance_of(row_id).max(t.linear).max(1.0e-9),
            ends: None,
        };
        push_section_candidate(&mut candidates, edge, apart);
    }
    let from_ff = table.contacts_ff().iter().any(|contact| {
        contact.curves.iter().any(|&ci| {
            table
                .section_curves()
                .get(ci)
                .is_some_and(|sc| !sc.segments.is_empty())
        })
    });
    Ok((candidates, from_ff))
}

fn section_body(edges: Vec<SectionEdge>, t: &Tolerances) -> Result<Body, BoolError> {
    let mut builder = BodyBuilder::new();
    let weld_tol = t.linear.max(1.0e-6);
    let mut vertices: Vec<(Point3<f64>, VertexId)> = Vec::new();
    for edge in edges {
        let (p0, p1) = match edge.ends {
            Some(ends) => ends,
            None => {
                let (Ok(p0), Ok(p1)) = (
                    edge.curve.point(edge.range.0),
                    edge.curve.point(edge.range.1),
                ) else {
                    continue;
                };
                (p0, p1)
            }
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
    /// The edges that bound the image: a seam, walked both ways, is none.
    boundary: Vec<EdgeId>,
    sample: Point3<f64>,
    tolerance: f64,
    max_edge_tolerance: f64,
}

/// One mapped face image: the welded face plus whether its source outward
/// orientation matches the representative face loops.
struct FaceImageMap {
    side: Side,
    face: FaceId,
    flip: bool,
}

/// One welded result edge and its construction inputs.
struct EdgeDef {
    curve: Curve3,
    range: (f64, f64),
    p0: usize,
    p1: usize,
    degenerate: bool,
    section: bool,
    tolerance: f64,
}

/// One welded face definition in the general-fuse builder coordinates.
struct FaceDef {
    surface: Surface,
    sense: bool,
    forward: bool,
    loops: Vec<Vec<(EdgeId, bool)>>,
    internal_loops: Vec<Vec<(EdgeId, bool)>>,
    sample: Point3<f64>,
    tolerance: f64,
}

/// One split solid cell present in the source operands' image sets.
struct CellData {
    key: Vec<FaceId>,
    faces: Vec<(FaceId, bool)>,
    voids: Vec<Vec<(FaceId, bool)>>,
    /// The faces of each of `voids`, in order.
    void_keys: BTreeSet<Vec<u32>>,
    sides: BTreeSet<Side>,
}

/// The general-fuse build data kept for the final boolean selection.
struct FuseBuild {
    body: Body,
    /// Each point with the tolerance that holds its edges' ends.
    points: Vec<(Point3<f64>, f64)>,
    edge_defs: BTreeMap<EdgeId, EdgeDef>,
    faces: BTreeMap<FaceId, FaceDef>,
    cells: Vec<CellData>,
}

/// Whether the stretch of one curve runs along the other's all the way,
/// given that both end at the same two vertices: three places inside the
/// first lie on the second within `within`. Measured, not looked up by
/// rounded coordinates, which tell two edges a rounding apart from each
/// other wherever they lie on both sides of a step of the rounding.
fn runs_along(first: (&Curve3, (f64, f64)), second: (&Curve3, (f64, f64)), within: f64) -> bool {
    let (curve, (from, to)) = first;
    let (other, (a, b)) = second;
    [0.25, 0.5, 0.75].iter().all(|place| {
        curve
            .point(from + place * (to - from))
            .ok()
            .and_then(|p| {
                ocad_geom::project::curve_closest_point(other, (a.min(b), a.max(b)), p).ok()
            })
            .is_some_and(|(_, distance)| distance <= within)
    })
}

/// Geometric outward normal of one face occurrence at its stored sample
/// point (used by the shell-orientation point classification).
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

const PRECISION_CONFUSION: f64 = 1.0e-7;
const PRECISION_ANGULAR: f64 = 1.0e-12;
const PRECISION_SQ_CONFUSION: f64 = 1.0e-14;
const INTERMEDIATE_PARAM: f64 = 0.43213918;

fn intermediate_point(first: f64, last: f64) -> f64 {
    (1.0 - INTERMEDIATE_PARAM) * first + INTERMEDIATE_PARAM * last
}

#[derive(Clone, Copy, PartialEq, Eq)]
struct FaceOcc {
    face: FaceId,
    flip: bool,
}

fn occurrence_edge_uses(def: &FaceDef, flip: bool) -> Vec<(EdgeId, bool)> {
    def.loops
        .iter()
        .chain(&def.internal_loops)
        .flat_map(|lp| lp.iter().map(move |&(edge, dir)| (edge, dir ^ flip)))
        .collect()
}

fn nearest_uv_to(surface: &Surface, uv: (f64, f64), near: (f64, f64)) -> (f64, f64) {
    let (pu, pv) = ocad_topoalgo::projection::surface_periods(surface);
    let mut u = uv.0;
    let mut v = uv.1;
    if pu > 0.0 {
        while u - near.0 > 0.5 * pu {
            u -= pu;
        }
        while near.0 - u > 0.5 * pu {
            u += pu;
        }
    }
    if pv > 0.0 {
        while v - near.1 > 0.5 * pv {
            v -= pv;
        }
        while near.1 - v > 0.5 * pv {
            v += pv;
        }
    }
    (u, v)
}

fn surface_uv_near(def: &FaceDef, point: Point3<f64>) -> Option<(f64, f64)> {
    let uv = surface_to_uv(&def.surface, point).ok()?;
    let near = surface_to_uv(&def.surface, def.sample).ok()?;
    Some(nearest_uv_to(&def.surface, uv, near))
}

fn face_normal_at_uv(def: &FaceDef, flip: bool, uv: (f64, f64)) -> Option<Vector3<f64>> {
    let (du, dv) = def.surface.derivatives(uv.0, uv.1).ok()?;
    let area = du.cross(&dv);
    let len = area.norm();
    if len <= 1.0e-14 {
        return None;
    }
    let area = area / len;
    let forward = def.forward ^ flip;
    Some(if forward { area } else { -area })
}

fn face_normal_at_edge(
    body: &Body,
    def: &FaceDef,
    flip: bool,
    edge: EdgeId,
    t: f64,
) -> Option<Vector3<f64>> {
    let eg = body.edge(edge).ok()?;
    let p = eg.curve.point(t).ok()?;
    let uv = surface_uv_near(def, p)?;
    face_normal_at_uv(def, flip, uv)
}

#[derive(Clone, Copy, Debug)]
struct FaceBounds {
    u: (f64, f64),
    v: (f64, f64),
}

/// A face's boundary loops as uv polylines, shared between the tests.
type UvPolylines = std::rc::Rc<Vec<Vec<(f64, f64)>>>;

/// What the internal-face tests already found of each face occurrence in
/// one build: its uv bounds, its boundary polylines where the carrier is not
/// periodic (only then are they the same from every starting point), and
/// its domain tables for membership tests. Each samples every edge of every
/// loop, and the tests asked again for the same big face (a plate drilled
/// with hundreds of holes) at each of its edges.
#[derive(Default)]
struct FaceMemo {
    bounds: std::cell::RefCell<BTreeMap<(FaceId, bool), Option<FaceBounds>>>,
    polylines: std::cell::RefCell<BTreeMap<(FaceId, bool), UvPolylines>>,
    domains: std::cell::RefCell<ocad_topoalgo::FaceDomainCache>,
}

fn memo_face_uv_bounds(
    memo: &FaceMemo,
    body: &Body,
    def: &FaceDef,
    face: FaceId,
    flip: bool,
) -> Option<FaceBounds> {
    if let Some(known) = memo.bounds.borrow().get(&(face, flip)) {
        return *known;
    }
    let bounds = face_uv_bounds(body, def, flip);
    memo.bounds.borrow_mut().insert((face, flip), bounds);
    bounds
}

/// [`face_boundary_polylines`] from `near`, kept for a face whose carrier
/// has no period.
fn memo_face_boundary_polylines(
    memo: &FaceMemo,
    body: &Body,
    def: &FaceDef,
    face: FaceId,
    flip: bool,
    near: (f64, f64),
) -> UvPolylines {
    let (pu, pv) = ocad_topoalgo::projection::surface_periods(&def.surface);
    if pu > 0.0 || pv > 0.0 {
        return std::rc::Rc::new(face_boundary_polylines(body, def, flip, near));
    }
    if let Some(known) = memo.polylines.borrow().get(&(face, flip)) {
        return known.clone();
    }
    let polylines = std::rc::Rc::new(face_boundary_polylines(body, def, flip, near));
    memo.polylines
        .borrow_mut()
        .insert((face, flip), polylines.clone());
    polylines
}

fn face_uv_bounds(body: &Body, def: &FaceDef, flip: bool) -> Option<FaceBounds> {
    let (pu, pv) = ocad_topoalgo::projection::surface_periods(&def.surface);
    let mut lo_u = f64::INFINITY;
    let mut hi_u = f64::NEG_INFINITY;
    let mut lo_v = f64::INFINITY;
    let mut hi_v = f64::NEG_INFINITY;
    let mut any = false;
    for lp in def.loops.iter().chain(&def.internal_loops) {
        let mut prev: Option<(f64, f64)> = None;
        for &(edge, dir) in lp {
            let Ok(eg) = body.edge(edge) else {
                continue;
            };
            if eg.degenerated {
                continue;
            }
            let dir_eff = dir ^ flip;
            let samples = 16usize;
            let mut seen = Vec::with_capacity(samples + 1);
            for k in 0..=samples {
                let mut f = k as f64 / samples as f64;
                if !dir_eff {
                    f = 1.0 - f;
                }
                let param = eg.range.0 + (eg.range.1 - eg.range.0) * f;
                let Ok(p) = eg.curve.point(param) else {
                    continue;
                };
                let Ok(raw) = surface_to_uv(&def.surface, p) else {
                    continue;
                };
                let (mut u, mut v) = raw;
                if let Some((lu, lv)) = prev {
                    if pu > 0.0 {
                        while u - lu > 0.5 * pu {
                            u -= pu;
                        }
                        while lu - u > 0.5 * pu {
                            u += pu;
                        }
                    }
                    if pv > 0.0 {
                        while v - lv > 0.5 * pv {
                            v -= pv;
                        }
                        while lv - v > 0.5 * pv {
                            v += pv;
                        }
                    }
                }
                prev = Some((u, v));
                any = true;
                seen.push((param, (u, v)));
            }
            let turns = ocad_topoalgo::boundary_turns(&seen, (pu, pv), |param, near| {
                let p = eg.curve.point(param).ok()?;
                let uv = surface_to_uv(&def.surface, p).ok()?;
                Some(nearest_uv_to(&def.surface, uv, near))
            });
            for (u, v) in seen.into_iter().map(|(_, uv)| uv).chain(turns) {
                lo_u = lo_u.min(u);
                hi_u = hi_u.max(u);
                lo_v = lo_v.min(v);
                hi_v = hi_v.max(v);
            }
        }
    }
    if !any {
        return None;
    }
    Some(FaceBounds {
        u: (lo_u, hi_u),
        v: (lo_v, hi_v),
    })
}

fn surface_resolution(surface: &Surface, bounds: &FaceBounds, r3d: f64, axis_u: bool) -> f64 {
    let angular_res = |radius: f64| -> f64 {
        if radius <= PRECISION_CONFUSION {
            0.0
        } else {
            let res = r3d / (2.0 * radius);
            if res <= 1.0 {
                2.0 * res.asin()
            } else {
                std::f64::consts::TAU
            }
        }
    };
    match surface {
        Surface::Plane(_) => r3d,
        Surface::Cylinder(c) => {
            if axis_u {
                angular_res(c.radius())
            } else {
                r3d
            }
        }
        Surface::Sphere(s) => angular_res(s.radius()),
        Surface::Torus(t) => {
            if axis_u {
                angular_res(t.major_radius() + t.minor_radius())
            } else {
                angular_res(t.minor_radius())
            }
        }
        Surface::Cone(c) => {
            if axis_u {
                let span = bounds.v.1 - bounds.v.0;
                if span > 1.0e10 {
                    r3d * 0.01
                } else {
                    let mut radius = 0.0f64;
                    for v in [bounds.v.0, bounds.v.1] {
                        let u = 0.5 * (bounds.u.0 + bounds.u.1);
                        if let Ok(p) = surface.point(u, v) {
                            let w = p - c.apex();
                            let ax = c.axis();
                            radius = radius.max((w - ax * w.dot(&ax)).norm());
                        }
                    }
                    if radius > PRECISION_CONFUSION {
                        r3d / radius
                    } else {
                        0.0
                    }
                }
            } else {
                r3d
            }
        }
        Surface::Spline(s) => {
            let (ru, rv) = s.resolution(r3d);
            if axis_u { ru } else { rv }
        }
        _ => {
            let u = 0.5 * (bounds.u.0 + bounds.u.1);
            let v = 0.5 * (bounds.v.0 + bounds.v.1);
            if let Ok((du, dv)) = surface.derivatives(u, v) {
                let mag = if axis_u { du.norm() } else { dv.norm() };
                if mag > PRECISION_ANGULAR {
                    return r3d / mag;
                }
            }
            r3d * 0.01
        }
    }
}

/// The reference face-off comparison step: the tolerance-scaled 3D step and
/// whether any participating face is too small to locate an interior point
/// by projection.
fn min_step_3d(
    body: &Body,
    faces: &BTreeMap<FaceId, FaceDef>,
    base_face: FaceOcc,
    base_edge: EdgeId,
    entries: &[FaceOcc],
    p: Point3<f64>,
    memo: &FaceMemo,
) -> (f64, bool) {
    let tol_e = body
        .edge(base_edge)
        .map(|g| g.tolerance)
        .unwrap_or(PRECISION_CONFUSION);
    let mut dt_max = -1.0f64;
    let mut dt_min = 5.0e-6f64;
    let all = entries.iter().copied().chain(std::iter::once(base_face));
    for occ in all.clone() {
        let Some(def) = faces.get(&occ.face) else {
            continue;
        };
        let tol_f = def.tolerance;
        let dt = 2.0 * (tol_e + tol_f);
        if dt > dt_max {
            dt_max = dt;
        }
        let radius = match &def.surface {
            Surface::Cylinder(c) => c.radius(),
            Surface::Cone(c) => {
                let w = p - c.apex();
                let ax = c.axis();
                (w - ax * w.dot(&ax)).norm()
            }
            Surface::Sphere(s) => {
                dt_min = dt_min.max(5.0e-4);
                s.radius()
            }
            Surface::Torus(t) => t.major_radius(),
            _ => {
                dt_min = dt_min.max(5.0e-4);
                0.0
            }
        };
        if radius > 100.0 {
            let d = 10.0 * 1.0e-9;
            dt_min = dt_min.max((d * d + 2.0 * d * radius).sqrt());
        }
    }
    if dt_max < dt_min {
        dt_max = dt_min;
    }
    let mut small = false;
    for occ in all {
        let Some(def) = faces.get(&occ.face) else {
            continue;
        };
        let Some(bounds) = memo_face_uv_bounds(memo, body, def, occ.face, occ.flip) else {
            continue;
        };
        let du = bounds.u.1 - bounds.u.0;
        if du > 0.0 {
            let ur = surface_resolution(&def.surface, &bounds, dt_max, true);
            if 2.0 * ur > du {
                small = true;
                break;
            }
        }
        let dv = bounds.v.1 - bounds.v.0;
        if dv > 0.0 {
            let vr = surface_resolution(&def.surface, &bounds, dt_max, false);
            if 2.0 * vr > dv {
                small = true;
                break;
            }
        }
    }
    (dt_max, small)
}

fn project_to_face(
    def: &FaceDef,
    bounds: FaceBounds,
    p: Point3<f64>,
) -> Option<(Point3<f64>, (f64, f64), f64)> {
    let (u, v) = surface_uv_near(def, p)?;
    // A periodic parameter reads on the face's own window first (a sphere
    // piece spanning u in [5.5, 12.6] holds u = 2.7 as 9.0): clamped raw,
    // the foot jumped to the far side of the carrier.
    let (period_u, period_v) = ocad_topoalgo::projection::surface_periods(&def.surface);
    let onto = |x: f64, (lo, hi): (f64, f64), period: f64| -> f64 {
        if !(lo.is_finite() && hi.is_finite()) {
            return x;
        }
        let x = if period > 0.0 {
            x + ((0.5 * (lo + hi) - x) / period).round() * period
        } else {
            x
        };
        x.clamp(lo, hi)
    };
    let (u, v) = (onto(u, bounds.u, period_u), onto(v, bounds.v, period_v));
    let foot = def.surface.point(u, v).ok()?;
    let dist = (foot - p).norm();
    Some((foot, (u, v), dist))
}

fn project_to_plane(p: Point3<f64>, origin: Point3<f64>, normal: Vector3<f64>) -> Point3<f64> {
    p - normal * (p - origin).dot(&normal)
}

fn uv_in_on_face(
    body: &Body,
    face: FaceId,
    uv: (f64, f64),
    face_tol: f64,
    memo: &FaceMemo,
) -> bool {
    let t = Tolerances {
        linear: face_tol,
        angular: PRECISION_ANGULAR,
    };
    matches!(
        memo.domains.borrow_mut().point_in_domain(body, face, uv.0, uv.1, &t),
        Ok(side) if side != ocad_topoalgo::DomainSide::Outside
    )
}

fn edge_uv_direction(
    body: &Body,
    def: &FaceDef,
    flip: bool,
    edge: EdgeId,
    edge_dir: bool,
    t: f64,
) -> Option<((f64, f64), (f64, f64))> {
    let eg = body.edge(edge).ok()?;
    let p = eg.curve.point(t).ok()?;
    let uv = surface_uv_near(def, p)?;
    let (du, dv) = def.surface.derivatives(uv.0, uv.1).ok()?;
    let tangent = eg.curve.derivative(t).ok()?;
    let a = du.dot(&du);
    let b = du.dot(&dv);
    let c = dv.dot(&dv);
    let r1 = du.dot(&tangent);
    let r2 = dv.dot(&tangent);
    let det = a * c - b * b;
    let (mut vu, mut vv) = if det.abs() > 1.0e-18 {
        ((r1 * c - b * r2) / det, (a * r2 - b * r1) / det)
    } else {
        (0.0, 0.0)
    };
    let mut norm = vu.hypot(vv);
    if norm <= 1.0e-14 {
        let delta = (eg.range.1 - eg.range.0).abs().max(1.0) * 1.0e-6;
        let p0 = eg.curve.point((t - delta).max(eg.range.0)).ok()?;
        let p1 = eg.curve.point((t + delta).min(eg.range.1)).ok()?;
        let _uv0 = surface_uv_near(def, p0)?;
        let uv1 = surface_uv_near(def, p1)?;
        let (u1, v1) = nearest_uv_to(&def.surface, uv1, uv);
        vu = u1 - uv.0;
        vv = v1 - uv.1;
        norm = vu.hypot(vv);
        if norm <= 1.0e-14 {
            return None;
        }
    }
    vu /= norm;
    vv /= norm;
    let mut dp_u = -vv;
    let mut dp_v = vu;
    if !edge_dir {
        dp_u = -dp_u;
        dp_v = -dp_v;
    }
    let face_reversed = !(def.forward ^ flip);
    if face_reversed {
        dp_u = -dp_u;
        dp_v = -dp_v;
    }
    Some((uv, (dp_u, dp_v)))
}

fn point_near_edge_base(
    body: &Body,
    def: &FaceDef,
    flip: bool,
    edge: EdgeId,
    edge_dir: bool,
    t: f64,
    step: f64,
) -> Option<((f64, f64), Point3<f64>)> {
    let (uv, (dp_u, dp_v)) = edge_uv_direction(body, def, flip, edge, edge_dir, t)?;
    let edge_tol = body
        .edge(edge)
        .map(|g| g.tolerance)
        .unwrap_or(PRECISION_CONFUSION);
    let mut face_tol = def.tolerance;
    let is_bspline = matches!(def.surface, Surface::Spline(_));
    if is_bspline && edge_tol > 1.0e-5 {
        face_tol = edge_tol;
    }
    let mut u = uv.0;
    let mut v = uv.1;
    if edge_tol > 1.0e-5 || face_tol > 1.0e-5 {
        if matches!(def.surface, Surface::Sphere(_)) {
            u += step * dp_u;
            v += step * dp_v;
        } else {
            let mut trans = step + edge_tol + face_tol;
            if let Surface::Cylinder(c) = &def.surface {
                let r = c.radius();
                if r > 0.0 {
                    let dt = 1.0 - trans / r;
                    if (-1.0..=1.0).contains(&dt) {
                        trans = dt.acos();
                    }
                }
            }
            u += dp_u * trans;
            v += dp_v * trans;
        }
    } else {
        u += step * dp_u;
        v += step * dp_v;
    }
    let p3 = def.surface.point(u, v).ok()?;
    Some(((u, v), p3))
}

fn edge_uv_polyline(
    body: &Body,
    surface: &Surface,
    edge: EdgeId,
    dir: bool,
    near: (f64, f64),
) -> Option<Vec<(f64, f64)>> {
    let eg = body.edge(edge).ok()?;
    if eg.degenerated {
        return None;
    }
    // The longitude at a cone's apex is rounding: an end there takes its
    // neighbour's.
    let at_apex = |p: Point3<f64>| match surface {
        Surface::Cone(cone) => (p - cone.apex()).norm() <= PRECISION_CONFUSION,
        _ => false,
    };
    let samples = 64usize;
    let mut out = Vec::with_capacity(samples + 1);
    let mut prev = near;
    let mut leaves_apex = false;
    for k in 0..=samples {
        let mut f = k as f64 / samples as f64;
        if !dir {
            f = 1.0 - f;
        }
        let param = eg.range.0 + (eg.range.1 - eg.range.0) * f;
        let p = eg.curve.point(param).ok()?;
        let mut uv = surface_to_uv(surface, p).ok()?;
        if at_apex(p) {
            uv.0 = prev.0;
            leaves_apex |= k == 0;
        }
        let next = nearest_uv_to(surface, uv, prev);
        out.push(next);
        prev = next;
    }
    if leaves_apex {
        out[0].0 = out[1].0;
    }
    Some(out)
}

fn face_boundary_polylines(
    body: &Body,
    def: &FaceDef,
    flip: bool,
    near: (f64, f64),
) -> Vec<Vec<(f64, f64)>> {
    let mut out = Vec::new();
    for lp in def.loops.iter().chain(&def.internal_loops) {
        let mut chain: Vec<(f64, f64)> = Vec::new();
        for &(edge, dir) in lp {
            let dir_eff = dir ^ flip;
            let anchor = chain.last().copied().unwrap_or(near);
            if let Some(mut pts) = edge_uv_polyline(body, &def.surface, edge, dir_eff, anchor) {
                if !chain.is_empty() {
                    pts.remove(0);
                }
                chain.extend(pts);
            }
        }
        if chain.len() >= 2 {
            out.push(chain);
        }
    }
    out
}

/// Whether the face's outer wire winds counter-clockwise in the surface
/// parameter plane (the reference forward-face convention); spheres, and
/// turned faces that reach their axis, keep their source sense because pole
/// meridians jump parameter branches.
fn face_loop_forward(body: &Body, def: &FaceDef) -> bool {
    let at_pole = || {
        let mut edges = def.loops.iter().flatten();
        edges.any(|&(edge, _)| body.edge(edge).is_ok_and(|e| e.degenerated))
    };
    if matches!(def.surface, Surface::Sphere(_))
        || (matches!(def.surface, Surface::Revolution(_)) && at_pole())
    {
        return def.sense;
    }
    let period = match def.surface {
        Surface::Cone(_) => std::f64::consts::TAU,
        _ => 0.0,
    };
    let mut best_area = 0.0f64;
    let mut best_forward = def.sense;
    for lp in &def.loops {
        let mut chain: Vec<(f64, f64)> = Vec::new();
        let mut apex = None;
        for &(edge, dir) in lp {
            let anchor = chain.last().copied().unwrap_or((0.0, 0.0));
            if period > 0.0 && !chain.is_empty() && body.edge(edge).is_ok_and(|e| e.degenerated) {
                apex = Some(chain.len());
                chain.push(anchor);
            }
            if let Some(mut pts) = edge_uv_polyline(body, &def.surface, edge, dir, anchor) {
                if !chain.is_empty() {
                    pts.remove(0);
                }
                chain.extend(pts);
            }
        }
        if chain.len() < 3 {
            continue;
        }
        // An edge collapsed at an apex runs over the turns the rest of the
        // loop makes, before it or after.
        if let Some(apex) = apex {
            let turns = ((chain[chain.len() - 1].0 - chain[0].0) / period).round();
            for point in &mut chain[apex..] {
                point.0 -= turns * period;
            }
        }
        let mut twice = 0.0f64;
        for pair in chain.windows(2) {
            twice += pair[0].0 * pair[1].1 - pair[1].0 * pair[0].1;
        }
        let first = chain[0];
        let last = chain[chain.len() - 1];
        twice += last.0 * first.1 - first.0 * last.1;
        let area = 0.5 * twice;
        if area.abs() > best_area.abs() {
            best_area = area;
            best_forward = area > 0.0;
        }
    }
    best_forward
}

fn loop_uv_shifts(surface: &Surface, poly: &[(f64, f64)], near: (f64, f64)) -> Vec<(f64, f64)> {
    let (pu, pv) = ocad_topoalgo::projection::surface_periods(surface);
    let base_u = if pu > 0.0 && !poly.is_empty() {
        ((near.0 - poly[0].0) / pu).round() * pu
    } else {
        0.0
    };
    let base_v = if pv > 0.0 && !poly.is_empty() {
        ((near.1 - poly[0].1) / pv).round() * pv
    } else {
        0.0
    };
    let us: Vec<f64> = if pu > 0.0 {
        vec![base_u - pu, base_u, base_u + pu]
    } else {
        vec![0.0]
    };
    let vs: Vec<f64> = if pv > 0.0 {
        vec![base_v - pv, base_v, base_v + pv]
    } else {
        vec![0.0]
    };
    let mut out = Vec::with_capacity(us.len() * vs.len());
    for &du in &us {
        for &dv in &vs {
            out.push((du, dv));
        }
    }
    out
}

/// The reference hatch fallback: walk the face boundary along the boundary
/// edge's inward normal to the first exit and return an interior sample.
#[allow(clippy::too_many_arguments)]
fn point_in_face_by_edge(
    body: &Body,
    def: &FaceDef,
    (face, flip): (FaceId, bool),
    edge: EdgeId,
    edge_dir: bool,
    t: f64,
    step: f64,
    memo: &FaceMemo,
) -> Option<((f64, f64), Point3<f64>)> {
    let ((u0, v0), (du_dir, dv_dir)) = edge_uv_direction(body, def, flip, edge, edge_dir, t)?;
    let polylines = memo_face_boundary_polylines(memo, body, def, face, flip, (u0, v0));
    let mut exit: Option<f64> = None;
    for poly in polylines.iter() {
        for (shift_u, shift_v) in loop_uv_shifts(&def.surface, poly, (u0, v0)) {
            for pair in poly.windows(2) {
                let a = (pair[0].0 + shift_u, pair[0].1 + shift_v);
                let b = (pair[1].0 + shift_u, pair[1].1 + shift_v);
                let wx = a.0 - u0;
                let wy = a.1 - v0;
                let rx = b.0 - a.0;
                let ry = b.1 - a.1;
                let denom = du_dir * ry - dv_dir * rx;
                if denom.abs() <= 1.0e-18 {
                    continue;
                }
                let s = (wx * ry - wy * rx) / denom;
                let seg = (wx * dv_dir - wy * du_dir) / denom;
                if seg < -1.0e-9 || seg > 1.0 + 1.0e-9 {
                    continue;
                }
                if s <= 1.0e-9 {
                    continue;
                }
                if exit.is_none_or(|e| s < e) {
                    exit = Some(s);
                }
            }
        }
    }
    let exit = exit?;
    let v1 = 0.0;
    let v2 = exit;
    let vx = if step > 0.0 && (v2 - v1) > step {
        v1 + step
    } else {
        intermediate_point(v1, v2)
    };
    let uv = (u0 + vx * du_dir, v0 + vx * dv_dir);
    let p3 = def.surface.point(uv.0, uv.1).ok()?;
    Some((uv, p3))
}

#[allow(clippy::too_many_arguments)]
fn get_approx_normal_to_face_on_edge(
    body: &Body,
    def: &FaceDef,
    face: FaceId,
    flip: bool,
    edge: EdgeId,
    edge_dir: bool,
    t: f64,
    step: f64,
    memo: &FaceMemo,
) -> (bool, Point3<f64>, Vector3<f64>) {
    let near_res = point_near_edge_base(body, def, flip, edge, edge_dir, t, step);
    let Some((base_uv, base_p)) = near_res else {
        let dn =
            face_normal_at_edge(body, def, flip, edge, t).unwrap_or(Vector3::new(0.0, 0.0, 1.0));
        return (false, Point3::origin(), dn);
    };
    let mut uv = base_uv;
    let mut p3 = base_p;
    let mut ok = true;
    if !uv_in_on_face(body, face, uv, def.tolerance, memo) {
        if let Some((uv2, p2)) =
            point_in_face_by_edge(body, def, (face, flip), edge, edge_dir, t, step, memo)
        {
            uv = uv2;
            p3 = p2;
        } else {
            ok = false;
        }
    }
    let dn = face_normal_at_uv(def, flip, uv)
        .or_else(|| face_normal_at_edge(body, def, flip, edge, t))
        .unwrap_or(Vector3::new(0.0, 0.0, 1.0));
    (ok, p3, dn)
}

#[allow(clippy::approx_constant)]
fn angle_with_ref(a: Vector3<f64>, b: Vector3<f64>, vref: Vector3<f64>) -> f64 {
    let xyz = a.cross(&b);
    let cosinus = a.dot(&b);
    let sinus = xyz.norm();
    let mut ang = if cosinus > -0.70710678118655 && cosinus < 0.70710678118655 {
        cosinus.acos()
    } else if cosinus < 0.0 {
        std::f64::consts::PI - sinus.asin()
    } else {
        sinus.asin()
    };
    if xyz.dot(&vref) < 0.0 {
        ang = -ang;
    }
    ang
}

#[allow(clippy::too_many_arguments)]
fn find_point_in_face(
    def: &FaceDef,
    bounds: FaceBounds,
    p: Point3<f64>,
    tangent: Vector3<f64>,
    db: &mut Vector3<f64>,
    p_out: &mut Point3<f64>,
    dt: f64,
    tol_e: f64,
) -> bool {
    // Every step stays in the plane through `p` across the edge (normal
    // the edge tangent), where the face's interior direction is measured.
    let mut p_s = p;
    let Some((foot, _, _)) = project_to_face(def, bounds, p_s) else {
        return false;
    };
    p_s = foot;
    p_s = project_to_plane(p_s, p, tangent);
    p_s += 2.0 * tol_e * (*db);
    let Some((foot, _, _)) = project_to_face(def, bounds, p_s) else {
        return false;
    };
    p_s = foot;
    p_s = project_to_plane(p_s, p, tangent);
    let norm = p.coords.norm();
    let dtol = if norm > 1000.0 {
        5.0e-16 * norm
    } else {
        PRECISION_ANGULAR
    };
    let eps_sq = PRECISION_SQ_CONFUSION;
    let mut iterations = 15usize;
    let mut dist: f64;
    loop {
        let p1 = p_s + dt * (*db);
        let Some((foot, _, d)) = project_to_face(def, bounds, p1) else {
            return false;
        };
        *p_out = project_to_plane(foot, p, tangent);
        dist = d;
        let v = *p_out - p_s;
        if v.norm_squared() < eps_sq {
            return false;
        }
        *db = v.normalize();
        if !(dist > dtol && {
            iterations -= 1;
            iterations > 0
        }) {
            break;
        }
    }
    dist < dtol
}

struct FaceDirResult {
    computed: bool,
    dn: Vector3<f64>,
    dbf: Vector3<f64>,
}

#[allow(clippy::too_many_arguments)]
fn get_face_dir(
    body: &Body,
    def: &FaceDef,
    face: FaceId,
    flip: bool,
    edge: EdgeId,
    edge_dir: bool,
    edge_tol: f64,
    p: Point3<f64>,
    t_param: f64,
    tangent: Vector3<f64>,
    small_faces: bool,
    dt: f64,
    bounds: FaceBounds,
    memo: &FaceMemo,
) -> FaceDirResult {
    let mut dn =
        face_normal_at_edge(body, def, flip, edge, t_param).unwrap_or(Vector3::new(0.0, 0.0, 1.0));
    let db_cross = dn.cross(&tangent);
    let mut db = if db_cross.norm() > 1.0e-14 {
        db_cross.normalize()
    } else {
        Vector3::zeros()
    };
    let mut px = p;
    let mut found = false;
    if !small_faces {
        found = find_point_in_face(def, bounds, p, tangent, &mut db, &mut px, dt, edge_tol);
    }
    if !found {
        let (ok, px_approx, dn_approx) = get_approx_normal_to_face_on_edge(
            body, def, face, flip, edge, edge_dir, t_param, dt, memo,
        );
        dn = dn_approx;
        px = project_to_plane(px_approx, p, tangent);
        let v = px - p;
        if v.norm() > 1.0e-14 {
            db = v.normalize();
        }
        found = ok;
    }
    FaceDirResult {
        computed: found,
        dn,
        dbf: db,
    }
}

fn edge_occurrence_dirs(def: &FaceDef, flip: bool, edge: EdgeId) -> Vec<bool> {
    occurrence_edge_uses(def, flip)
        .into_iter()
        .filter(|&(e, _)| e == edge)
        .map(|(_, d)| d)
        .collect()
}

#[allow(clippy::too_many_arguments)]
/// The reference face-off angle test around one shared edge: the face whose
/// interior direction is minimal relative to the anchor face; ties are
/// ambiguous (unknown) so the point classifier decides.
fn is_internal_face_edge(
    body: &Body,
    faces: &BTreeMap<FaceId, FaceDef>,
    candidate: FaceOcc,
    edge: EdgeId,
    cand_dir: bool,
    f1: FaceOcc,
    f1_dir: bool,
    f2: FaceOcc,
    f2_dir: bool,
    memo: &FaceMemo,
) -> u8 {
    let (Some(def_cand), Some(def_f1), Some(def_f2)) = (
        faces.get(&candidate.face),
        faces.get(&f1.face),
        faces.get(&f2.face),
    ) else {
        return 2;
    };
    let Ok(eg) = body.edge(edge) else {
        return 2;
    };
    let t_param = intermediate_point(eg.range.0, eg.range.1);
    let Ok(p) = eg.curve.point(t_param) else {
        return 2;
    };
    let Ok(deriv) = eg.curve.derivative(t_param) else {
        return 2;
    };
    let len = deriv.norm();
    if len <= 1.0e-14 {
        return 2;
    }
    let tangent = deriv / len;
    let tangent_for = |dir: bool| if dir { tangent } else { -tangent };
    let base_tangent = tangent_for(f1_dir);
    // Where the faces part clearly at the edge itself, their tangent planes
    // there say which comes first. A step off the edge, as wide as its
    // tolerance, bends by more than thin faces part.
    let into = |def: &FaceDef, flip: bool, dir: bool| {
        let normal = face_normal_at_edge(body, def, flip, edge, t_param)?;
        normal.cross(&tangent_for(dir)).try_normalize(1.0e-14)
    };
    if let (Some(first), Some(second), Some(between)) = (
        into(def_f1, f1.flip, f1_dir),
        into(def_f2, f2.flip, f2_dir),
        into(def_cand, candidate.flip, cand_dir),
    ) && let Some(normal) = face_normal_at_edge(body, def_f1, f1.flip, edge, t_param)
        && let Some(axis) = normal.cross(&first).try_normalize(1.0e-14)
    {
        const CLEAR: f64 = 1.0e-3;
        let turn = |way| angle_with_ref(first, way, axis).rem_euclid(std::f64::consts::TAU);
        let (reached, whole) = (turn(between), turn(second));
        let clear = |a: f64, b: f64| (a - b).abs() > CLEAR;
        if [0.0, whole, std::f64::consts::TAU]
            .iter()
            .all(|&other| clear(reached, other))
            && clear(whole, 0.0)
            && clear(whole, std::f64::consts::TAU)
        {
            return u8::from(reached < whole);
        }
    }
    let entries = [(candidate, def_cand, cand_dir), (f2, def_f2, f2_dir)];
    let (dt3d, small_faces) = min_step_3d(body, faces, f1, edge, &[candidate, f2], p, memo);
    let bounds_f1 = match memo_face_uv_bounds(memo, body, def_f1, f1.face, f1.flip) {
        Some(b) => b,
        None => return 2,
    };
    let edge_tol = eg.tolerance;
    let dir1 = get_face_dir(
        body,
        def_f1,
        f1.face,
        f1.flip,
        edge,
        f1_dir,
        edge_tol,
        p,
        t_param,
        base_tangent,
        small_faces,
        dt3d,
        bounds_f1,
        memo,
    );
    let dtf_vec = dir1.dn.cross(&dir1.dbf);
    let dtf_len = dtf_vec.norm();
    if dtf_len <= 1.0e-14 {
        return 2;
    }
    let dtf = dtf_vec / dtf_len;
    let mut angle_min = 100.0f64;
    let mut ret = true;
    let mut f_off: Option<FaceOcc> = None;
    for (occ, def, dir) in entries {
        let bounds = match memo_face_uv_bounds(memo, body, def, occ.face, occ.flip) {
            Some(b) => b,
            None => {
                ret = false;
                continue;
            }
        };
        let entry_tangent = tangent_for(dir);
        let res = get_face_dir(
            body,
            def,
            occ.face,
            occ.flip,
            edge,
            dir,
            edge_tol,
            p,
            t_param,
            entry_tangent,
            small_faces,
            dt3d,
            bounds,
            memo,
        );
        let mut angle = angle_with_ref(dir1.dbf, res.dbf, dtf);
        if angle.abs() < PRECISION_ANGULAR {
            if occ.face == f1.face && occ.flip == f1.flip {
                angle = std::f64::consts::PI;
            } else if occ.face == f1.face || !res.computed {
                angle = std::f64::consts::TAU;
            }
        }
        if angle.abs() < PRECISION_CONFUSION || (angle - angle_min).abs() < PRECISION_CONFUSION {
            ret = false;
        }
        if angle < 0.0 {
            angle += std::f64::consts::TAU;
        }
        if angle < angle_min {
            angle_min = angle;
            f_off = Some(occ);
        }
    }
    if !ret {
        return 2;
    }
    match f_off {
        Some(occ) if occ.face == candidate.face && occ.flip == candidate.flip => 1,
        _ => 0,
    }
}

fn point_in_face_center(
    body: &Body,
    def: &FaceDef,
    face: FaceId,
    flip: bool,
) -> Option<Point3<f64>> {
    let bounds = face_uv_bounds(body, def, flip)?;
    let ux = intermediate_point(bounds.u.0, bounds.u.1);
    let polylines = face_boundary_polylines(body, def, flip, (ux, 0.0));
    for attempt in 0..2 {
        let u = if attempt == 0 {
            ux
        } else {
            bounds.u.1 - (ux - bounds.u.0)
        };
        let mut crossings: Vec<f64> = Vec::new();
        for poly in &polylines {
            for pair in poly.windows(2) {
                let a = pair[0];
                let b = pair[1];
                if (a.0 - u) * (b.0 - u) > 0.0 {
                    continue;
                }
                let du = b.0 - a.0;
                if du.abs() <= 1.0e-18 {
                    continue;
                }
                let frac = (u - a.0) / du;
                if (-1.0e-9..=1.0 + 1.00e-9).contains(&frac) {
                    crossings.push(a.1 + frac * (b.1 - a.1));
                }
            }
        }
        crossings.sort_by(|a, b| a.total_cmp(b));
        crossings.dedup_by(|a, b| (*a - *b).abs() <= 1.0e-9);
        for pair in crossings.windows(2) {
            let v1 = pair[0];
            let v2 = pair[1];
            if v2 <= v1 {
                continue;
            }
            let t = Tolerances {
                linear: def.tolerance,
                angular: PRECISION_ANGULAR,
            };
            let mid = 0.5 * (v1 + v2);
            if matches!(
                ocad_topoalgo::point_in_domain(body, face, u, mid, &t),
                Ok(side) if side != ocad_topoalgo::DomainSide::Outside
            ) {
                let v = intermediate_point(v1, v2);
                if let Ok(p) = def.surface.point(u, v) {
                    return Some(p);
                }
            }
        }
    }
    None
}

fn compute_state_face(
    body: &Body,
    faces: &BTreeMap<FaceId, FaceDef>,
    candidate: FaceOcc,
    solid_edges: &OccurrenceEdges,
    draft_body: Option<&Body>,
    draft_cache: &mut ClassifyCache,
) -> bool {
    let Some(def) = faces.get(&candidate.face) else {
        return false;
    };
    // The draft solid's face tables are built once for every candidate of
    // the side (a fresh cache per probe prepared every face of the draft
    // again: most of a cut through a plate of hundreds of holes).
    let mut classify = |p: Point3<f64>| -> Option<PointClass> {
        let draft = draft_body?;
        let tol = Tolerances {
            linear: PRECISION_CONFUSION,
            angular: PRECISION_ANGULAR,
        };
        classify_point_cached(draft, SolidId(0), p, &tol, draft_cache).ok()
    };
    for (edge, _) in occurrence_edge_uses(def, candidate.flip) {
        if body.edge(edge).is_ok_and(|g| g.degenerated) {
            continue;
        }
        if solid_edges.contains_key(&edge) {
            continue;
        }
        let Ok(eg) = body.edge(edge) else {
            continue;
        };
        let t = intermediate_point(eg.range.0, eg.range.1);
        if let Ok(p) = eg.curve.point(t)
            && classify(p) == Some(PointClass::Inside)
        {
            return true;
        }
        return false;
    }
    if let Some(p) = point_in_face_center(body, def, candidate.face, candidate.flip) {
        return classify(p) == Some(PointClass::Inside);
    }
    false
}

/// `faces` added to `body` as one shell and the solid it bounds, for point
/// probes against that shell alone.
fn add_probe_solid(body: &mut Body, faces: &[(FaceId, bool)], tolerance: f64) -> Option<SolidId> {
    let uses: Vec<FaceUse> = faces
        .iter()
        .map(|(face, _)| FaceUse {
            face: *face,
            sense: Sense::Forward,
        })
        .collect();
    let shell = body.add_shell(uses, tolerance);
    body.add_solid(shell)
}

/// Each edge of a solid's face occurrences, with the occurrences that use
/// it and their directions, in occurrence order.
type OccurrenceEdges = BTreeMap<EdgeId, Vec<(FaceOcc, bool)>>;

/// The [`OccurrenceEdges`] of `solid_faces`: built once per solid and read
/// for every candidate face, where building it per candidate made the
/// internal-face test quadratic in the operands' face count.
fn occurrence_edges(faces: &BTreeMap<FaceId, FaceDef>, solid_faces: &[FaceOcc]) -> OccurrenceEdges {
    let mut edge_map: OccurrenceEdges = BTreeMap::new();
    for &occ in solid_faces {
        let Some(df) = faces.get(&occ.face) else {
            continue;
        };
        for (edge, dir) in occurrence_edge_uses(df, occ.flip) {
            edge_map.entry(edge).or_default().push((occ, dir));
        }
    }
    edge_map
}

#[allow(clippy::too_many_arguments)]
/// The reference internal-face test: try shared-edge angle tests, then fall
/// back to classifying a point of the face against the draft solid.
fn is_internal_face(
    body: &Body,
    faces: &BTreeMap<FaceId, FaceDef>,
    candidate: FaceOcc,
    edge_map: &OccurrenceEdges,
    draft_body: Option<&Body>,
    draft_cache: &mut ClassifyCache,
    memo: &FaceMemo,
) -> bool {
    let Some(def) = faces.get(&candidate.face) else {
        return false;
    };
    for (edge, cand_dir) in occurrence_edge_uses(def, candidate.flip) {
        if body.edge(edge).is_ok_and(|g| g.degenerated) {
            continue;
        }
        let Some(list) = edge_map.get(&edge) else {
            continue;
        };
        let ret = if list.len() == 1 {
            let (f1, _) = list[0];
            let Some(df1) = faces.get(&f1.face) else {
                continue;
            };
            if edge_occurrence_dirs(df1, f1.flip, edge).len() <= 1 {
                continue;
            }
            is_internal_face_edge(
                body, faces, candidate, edge, cand_dir, f1, true, f1, false, memo,
            )
        } else if list.len() == 2 {
            let (f1, d1) = list[0];
            let (f2, d2) = list[1];
            if f1.face == f2.face && f1.flip == f2.flip {
                is_internal_face_edge(
                    body, faces, candidate, edge, cand_dir, f1, true, f2, false, memo,
                )
            } else {
                is_internal_face_edge(body, faces, candidate, edge, cand_dir, f1, d1, f2, d2, memo)
            }
        } else {
            continue;
        };
        match ret {
            1 => return true,
            0 => return false,
            _ => continue,
        }
    }
    compute_state_face(body, faces, candidate, edge_map, draft_body, draft_cache)
}

fn classify_point_in_shell(
    body: &Body,
    face_list: &[(FaceId, bool)],
    p: Point3<f64>,
    tol: f64,
) -> Option<PointClass> {
    let mut tmp = body.clone();
    let uses: Vec<FaceUse> = face_list
        .iter()
        .map(|&(face, _)| FaceUse {
            face,
            sense: Sense::Forward,
        })
        .collect();
    let shell = tmp.add_shell(uses, tol);
    tmp.add_solid(shell)?;
    let t = Tolerances {
        linear: tol,
        angular: PRECISION_ANGULAR,
    };
    let mut cache = ClassifyCache::new();
    classify_point_cached(&tmp, SolidId(0), p, &t, &mut cache).ok()
}

/// The reference shell-in-solid check: classify one point of the shell
/// (a midpoint of its first non-degenerate edge not belonging to the solid,
/// else an interior point of its first face) against the solid shell.
fn is_inside_hole_shell(
    body: &Body,
    faces: &BTreeMap<FaceId, FaceDef>,
    hole: &[(FaceId, bool)],
    solid: &[(FaceId, bool)],
) -> bool {
    let Some(&(first_face, first_flip)) = hole.first() else {
        return false;
    };
    let Some(def) = faces.get(&first_face) else {
        return false;
    };
    let mut solid_edges: BTreeSet<EdgeId> = BTreeSet::new();
    for &(face, flip) in solid {
        let Some(df) = faces.get(&face) else {
            continue;
        };
        for (edge, _) in occurrence_edge_uses(df, flip) {
            solid_edges.insert(edge);
        }
    }
    for (edge, _) in occurrence_edge_uses(def, first_flip) {
        if body.edge(edge).is_ok_and(|g| g.degenerated) {
            continue;
        }
        if solid_edges.contains(&edge) {
            continue;
        }
        let Ok(eg) = body.edge(edge) else {
            continue;
        };
        let t = intermediate_point(eg.range.0, eg.range.1);
        let Ok(p) = eg.curve.point(t) else {
            continue;
        };
        return matches!(
            classify_point_in_shell(body, solid, p, PRECISION_CONFUSION),
            Some(PointClass::Inside)
        );
    }
    if let Some(p) = point_in_face_center(body, def, first_face, first_flip) {
        return matches!(
            classify_point_in_shell(body, solid, p, PRECISION_CONFUSION),
            Some(PointClass::Inside)
        );
    }
    false
}

/// For every point the first of those `used` that lies within `near` of it,
/// or itself.
fn first_at_each_place(points: &[Point3<f64>], used: &BTreeSet<usize>, near: f64) -> Vec<usize> {
    let mut one: Vec<usize> = (0..points.len()).collect();
    let mut along: Vec<usize> = used.iter().copied().collect();
    along.sort_by(|&a, &b| points[a].x.total_cmp(&points[b].x).then(a.cmp(&b)));
    for (k, &a) in along.iter().enumerate() {
        for &b in &along[k + 1..] {
            if points[b].x - points[a].x > near {
                break;
            }
            if (points[b] - points[a]).norm() <= near {
                let (low, high) = (one[a].min(one[b]), one[a].max(one[b]));
                one[a] = low;
                one[b] = low;
                one[high] = low;
            }
        }
    }
    one
}

/// Assembles the general-fuse (all split images) result body: unique
/// vertices, welded edges, same-domain welded faces, and one solid per
/// unique closed shell image of the source solids.
fn build_general_fuse(engine: &SplitEngine, t: &Tolerances) -> Result<FuseBuild, BoolError> {
    let split = split_table_to_split(engine, t)?;
    let regions = all_regions(&engine.bodies, &split, t)?;

    // Collect the pieces used by any region boundary.
    let mut used_pieces = BTreeSet::new();
    for region in &regions {
        for cycle in region.cycles.iter().chain(&region.internal_cycles) {
            for &(piece, _) in &cycle.uses {
                used_pieces.insert(piece);
            }
        }
    }

    // A vertex holds the ends of its edges. One left outside its tolerance
    // makes the next operation take the edge for one it cannot split.
    let mut reaches: Vec<f64> = (0..split.points.len())
        .map(|index| split.point_tolerance(index).max(DEFAULT_VERTEX_TOLERANCE))
        .collect();
    for &piece in &used_pieces {
        let (curve, range) = (split.piece_curve(piece), split.piece_range(piece));
        let (p0, p1) = split.piece_ends(piece);
        // A pole's edge has a line standing in for its curve.
        if p0 == p1 && matches!(curve, Curve3::Line(_)) {
            continue;
        }
        for (point, at) in [(p0, range.0), (p1, range.1)] {
            if let Ok(end) = curve.point(at) {
                reaches[point] = reaches[point].max((end - split.point(point)).norm());
            }
        }
    }
    let mut builder = BodyBuilder::new();
    let vertex_ids: Vec<ocad_topo::VertexId> = split
        .points
        .iter()
        .zip(&reaches)
        .map(|(&p, &reach)| builder.add_vertex_with_tolerance(p, reach))
        .collect();

    let used_points: BTreeSet<usize> = used_pieces
        .iter()
        .flat_map(|&piece| {
            let (p0, p1) = split.piece_ends(piece);
            [p0, p1]
        })
        .collect();
    // An operand's solids that touch bring a vertex each to one place, and
    // edges of both are welded into one here: it needs the one vertex.
    let one = first_at_each_place(&split.points, &used_points, 1.0e-2 * t.linear);
    let used_points: BTreeSet<usize> = used_points.iter().map(|&v| one[v]).collect();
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
        tolerance: f64,
    }
    let mut sub_pieces: Vec<SubPiece> = Vec::new();
    let mut piece_subs: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for &piece in &used_pieces {
        let (p0, p1) = split.piece_ends(piece);
        let (p0, p1) = (one[p0], one[p1]);
        let curve = split.piece_curve(piece);
        let range = split.piece_range(piece);
        let degenerate =
            p0 == p1 && ((range.1 - range.0).abs() <= 1.0e-12 || matches!(curve, Curve3::Line(_)));
        let section = piece < split.sections.len();
        let piece_tolerance = split.piece_tolerance(piece).max(t.linear);
        let mut cuts: Vec<(f64, usize)> = Vec::new();
        if !degenerate && (range.1 - range.0).abs() > 1.0e-12 {
            let lo = range.0.min(range.1);
            let hi = range.0.max(range.1);
            let span = hi - lo;
            let tol = t.linear.max(1.0e-7);
            // A box round the piece, where its curve type gives one that
            // holds it, rules out the far points before any projection: one
            // projection per piece and point was quadratic in the operands'
            // size.
            let reach = crate::boolean::curve_span_box(&curve, lo, hi);
            for &vid in &used_points {
                if vid == p0 || vid == p1 {
                    continue;
                }
                let pt = split.point(vid);
                if let Some((low, high)) = reach
                    && (0..3).any(|axis| pt[axis] < low[axis] - tol || pt[axis] > high[axis] + tol)
                {
                    continue;
                }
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
                tolerance: piece_tolerance,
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
                    tolerance: piece_tolerance,
                });
                subs.push(idx);
            }
        }
    }

    // Weld sub-pieces into result edges. A sub-piece maps to (edge, flipped).
    let mut sub_edges: Vec<(EdgeId, bool)> = vec![(EdgeId(0), false); sub_pieces.len()];
    let mut between_ends: BTreeMap<(usize, usize), Vec<EdgeId>> = BTreeMap::new();
    let mut degenerate_edges: BTreeSet<EdgeId> = BTreeSet::new();
    let mut edge_defs: BTreeMap<EdgeId, EdgeDef> = BTreeMap::new();
    for (si, sp) in sub_pieces.iter().enumerate() {
        let p0 = sp.p0;
        let p1 = sp.p1;
        let curve = &sp.curve;
        let range = sp.range;
        let degenerate = sp.degenerate;
        // Degenerate pole edges are distinct per result piece: keeping them
        // per use matches the reference's wire topology rather than
        // collapsing same-pole occurrences into one edge.
        let ends = (p0.min(p1), p0.max(p1));
        let welded = between_ends
            .get(&ends)
            .filter(|_| !degenerate)
            .and_then(|edges| {
                edges.iter().copied().find(|edge| {
                    edge_defs.get(edge).is_some_and(|def| {
                        let within = (def.tolerance + sp.tolerance - t.linear).max(t.linear);
                        runs_along((curve, range), (&def.curve, def.range), within)
                    })
                })
            });
        if let Some(edge) = welded {
            let master_ends = edge_defs
                .get(&edge)
                .map_or((p0, p1), |def| (def.p0, def.p1));
            if sp.tolerance > edge_defs.get(&edge).map_or(0.0, |def| def.tolerance) {
                if let Some(def) = edge_defs.get_mut(&edge) {
                    def.tolerance = sp.tolerance;
                }
                builder.set_edge_tolerance(edge, sp.tolerance);
            }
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
        let edge_tolerance = sp.tolerance.max(t.linear);
        let edge = if degenerate {
            let e = builder
                .add_degenerated_edge(
                    vertex_ids[p0],
                    &Tolerances {
                        linear: edge_tolerance,
                        ..*t
                    },
                )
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
                    edge_tolerance,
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
                tolerance: edge_tolerance,
            },
        );
        if !degenerate {
            between_ends.entry(ends).or_default().push(edge);
        }
        sub_edges[si] = (edge, false);
    }

    // Build raw face image descriptors.
    let mut images = Vec::new();
    for region in &regions {
        let body = &engine.bodies[region.side.0 as usize];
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
            let mut distinct = BTreeSet::new();
            let all_closed = uses.len() > 1
                && uses.iter().all(|u| distinct.insert(u.edge))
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
                // circles) stay distinct wires in the reference result. An
                // edge used twice is a seam: its wire bounds the face whole.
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
        let mut boundary: BTreeSet<EdgeId> = BTreeSet::new();
        for use_ in loops.iter().flat_map(|lp: &Loop| &lp.uses) {
            if !degenerate_edges.contains(&use_.edge) && !boundary.remove(&use_.edge) {
                boundary.insert(use_.edge);
            }
        }
        let max_edge_tolerance = edges_used
            .iter()
            .filter_map(|edge| edge_defs.get(edge).map(|def| def.tolerance))
            .fold(t.linear, f64::max);
        images.push(FaceImage {
            side: region.side,
            surface,
            sense,
            loops,
            internal_loops,
            boundary: boundary.into_iter().collect(),
            sample,
            tolerance: geometry.tolerance.max(t.linear),
            max_edge_tolerance,
        });
    }

    // Same-domain face welding by boundary, across the two source solids.
    let mut reps: Vec<usize> = Vec::new();
    let mut rep_of_image: Vec<Option<(usize, bool)>> = vec![None; images.len()];
    let mut by_boundary: BTreeMap<Vec<EdgeId>, Vec<usize>> = BTreeMap::new();
    for (i, img) in images.iter().enumerate() {
        by_boundary.entry(img.boundary.clone()).or_default().push(i);
    }
    for (_, group) in by_boundary {
        let mut local_reps: Vec<usize> = Vec::new();
        for &i in &group {
            // A same-side image cannot weld with an earlier same-side one,
            // and coincident edge sets on different carriers are distinct
            // faces (a disk and its spherical cap share a rim).
            let existing = local_reps.iter().copied().find(|&r| {
                if images[r].side == images[i].side {
                    return false;
                }
                same_domain_pair(&images[r], &images[i], t)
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
        // One side's interior edge may be the other's seam.
        let taken: BTreeSet<EdgeId> = images[rep]
            .loops
            .iter()
            .flat_map(|lp| lp.uses.iter().map(|use_| use_.edge))
            .collect();
        for loop_ in &img.internal_loops {
            if loop_.uses.iter().any(|use_| taken.contains(&use_.edge)) {
                continue;
            }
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
        let face = builder.add_face_unchecked(
            img.surface.clone(),
            img.sense,
            img.loops.clone(),
            &Tolerances {
                linear: img.tolerance,
                ..*t
            },
        );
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
        });
    }

    let mut rep_faces: BTreeMap<FaceId, FaceDef> = rep_face_ids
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
                    forward: img.sense,
                    loops,
                    internal_loops,
                    sample: img.sample,
                    tolerance: img.tolerance,
                },
            )
        })
        .collect();

    {
        let body_for_orientation = builder.peek();
        for def in rep_faces.values_mut() {
            def.forward = face_loop_forward(body_for_orientation, def);
        }
    }

    // Build split solids per source operand: pair oriented face
    // occurrences into closed shells by edge adjacency, then attach
    // inverted (cavity) shells to their containing cell boundary.
    struct ShellRec {
        faces: Vec<(FaceId, bool)>,
        key: Vec<u32>,
        extent: f64,
    }
    let face_geometry = builder.peek().clone();
    let mut geometry_cache = ClassifyCache::new();
    let section_edges: BTreeSet<EdgeId> = edge_defs
        .iter()
        .filter(|(_, def)| def.section)
        .map(|(&edge, _)| edge)
        .collect();
    let mut cells_map: BTreeMap<Vec<u32>, CellData> = BTreeMap::new();
    let mut face_volumes: BTreeMap<FaceId, Option<f64>> = BTreeMap::new();
    for side in (0..engine.bodies.len() as u8).map(Side) {
        let mut occurrence_set: BTreeSet<(FaceId, bool)> = BTreeSet::new();
        let mut occurrences: Vec<(FaceId, bool)> = Vec::new();
        let mut self_occurrences: Vec<FaceOcc> = Vec::new();
        let mut self_faces: BTreeSet<FaceId> = BTreeSet::new();
        let mut occurrence_sides: BTreeMap<(FaceId, bool), BTreeSet<Side>> = BTreeMap::new();
        let mut push_occurrence = |occ: (FaceId, bool), occurrences: &mut Vec<(FaceId, bool)>| {
            if occurrence_set.insert(occ) {
                occurrences.push(occ);
            }
        };
        for img in mapped.iter().filter(|img| img.side == side) {
            push_occurrence((img.face, img.flip), &mut occurrences);
            self_occurrences.push(FaceOcc {
                face: img.face,
                flip: img.flip,
            });
            self_faces.insert(img.face);
            occurrence_sides
                .entry((img.face, img.flip))
                .or_default()
                .insert(side);
            // A face image may be mapped to a welded representative shared
            // with other sides; record every side of that occurrence.
            occurrence_sides
                .entry((img.face, img.flip))
                .or_default()
                .extend(
                    mapped
                        .iter()
                        .filter(|m| m.face == img.face && m.flip == img.flip)
                        .map(|m| m.side),
                );
        }
        let draft_body = {
            let mut tmp = face_geometry.clone();
            let uses: Vec<FaceUse> = self_occurrences
                .iter()
                .map(|occ| FaceUse {
                    face: occ.face,
                    sense: Sense::Forward,
                })
                .collect();
            let shell = tmp.add_shell(uses, t.linear);
            if tmp.add_solid(shell).is_some() {
                Some(tmp)
            } else {
                None
            }
        };
        // Internal faces: images of the other operands inside this draft solid
        // (the reference ClassifyFaces / IsInternalFace test). Faces already
        // present in the draft solid (same-domain welds) are skipped by the
        // face-set filter of the reference.
        let self_edges = occurrence_edges(&rep_faces, &self_occurrences);
        let mut draft_cache = ClassifyCache::new();
        let bounds_memo = FaceMemo::default();
        let mut judged: BTreeSet<FaceId> = BTreeSet::new();
        for img in mapped.iter().filter(|img| img.side != side) {
            if self_faces.contains(&img.face) || !judged.insert(img.face) {
                continue;
            }
            let candidate = FaceOcc {
                face: img.face,
                flip: img.flip,
            };
            if is_internal_face(
                &face_geometry,
                &rep_faces,
                candidate,
                &self_edges,
                draft_body.as_ref(),
                &mut draft_cache,
                &bounds_memo,
            ) {
                push_occurrence((img.face, false), &mut occurrences);
                push_occurrence((img.face, true), &mut occurrences);
                occurrence_sides
                    .entry((img.face, false))
                    .or_default()
                    .insert(img.side);
                occurrence_sides
                    .entry((img.face, true))
                    .or_default()
                    .insert(img.side);
            }
        }
        let shells = assemble_shells(
            &occurrences,
            &rep_faces,
            builder.peek(),
            &section_edges,
            Some(&occurrence_sides),
        );
        // One copy of the face geometry carries each shell as a solid of its
        // own for the orientation probes; a copy per probe point cost the
        // whole body's geometry each time.
        let mut probe_body = face_geometry.clone();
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
            // A shell whose faces enclose negative volume bounds a cavity.
            // What the loops' gaps leave open can turn the sign of a volume
            // small against them, and there points beside the faces tell.
            let reach = extent + 0.5 * (lo.coords + hi.coords).norm();
            let doubt = 10.0 * t.linear * extent * reach;
            let enclosed: Option<f64> = shell
                .iter()
                .map(|&(face, flip)| {
                    let volume = *face_volumes.entry(face).or_insert_with(|| {
                        let use_ = FaceUse {
                            face,
                            sense: Sense::Forward,
                        };
                        ocad_topoalgo::face_volume(&face_geometry, &use_, t).ok()
                    });
                    volume.map(|volume| if flip { -volume } else { volume })
                })
                .sum();
            let by_volume = enclosed
                .filter(|volume| volume.abs() > doubt)
                .map(|volume| volume < 0.0);
            let by_points = || {
                let eps = (extent * 1.0e-3).max(t.linear * 100.0);
                let p_out = sample + eps * normal;
                let solid = add_probe_solid(&mut probe_body, &shell, t.linear);
                let mut point_in_faces = |_: &[(FaceId, bool)], p: Point3<f64>| -> bool {
                    solid.is_some_and(|solid| {
                        matches!(
                            classify_point_cached(&probe_body, solid, p, t, &mut geometry_cache),
                            Ok(PointClass::Inside)
                        )
                    })
                };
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
                match votes_in.cmp(&votes_out) {
                    std::cmp::Ordering::Greater => true,
                    std::cmp::Ordering::Less => false,
                    std::cmp::Ordering::Equal => first_inward,
                }
            };
            let inward = by_volume.unwrap_or_else(by_points);
            crate::trace!(
                "cells",
                "{side:?} shell faces={} inward={inward}",
                shell.len()
            );

            let rec = ShellRec {
                faces: shell,
                key: key_u32,
                extent,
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
                    void_keys: BTreeSet::new(),
                    sides: BTreeSet::new(),
                });
            entry.sides.insert(side);
        }
        for neg in &negatives {
            let mut best: Option<usize> = None;
            for (i, pos) in positives.iter().enumerate() {
                if pos.key == neg.key {
                    continue;
                }
                if best.is_some_and(|b| positives[b].extent <= pos.extent) {
                    continue;
                }
                if is_inside_hole_shell(&face_geometry, &rep_faces, &neg.faces, &pos.faces) {
                    best = Some(i);
                }
            }
            if let Some(i) = best {
                let pos = &positives[i];
                if let Some(entry) = cells_map.get_mut(&pos.key) {
                    // Both operands find the cavity of the cell they share.
                    if !entry.void_keys.insert(neg.key.clone()) {
                        continue;
                    }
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
        points: split.points.iter().copied().zip(reaches).collect(),
        edge_defs,
        faces: rep_faces,
        cells,
    })
}

/// Which cells of a general fuse make the result, told by the operands
/// that hold each cell.
enum Selection<'a> {
    /// The kept cells joined: a face between two of them disappears.
    Merged(&'a dyn Fn(&BTreeSet<Side>) -> bool),
    /// Each kept cell a solid of its own.
    Cells(&'a dyn Fn(&BTreeSet<Side>) -> bool),
}

/// Splits any number of solids by one another and joins the cells `keep`
/// accepts, told by the ordinals of the solids that hold each cell.
pub(crate) fn merge_cells(
    operands: &[&Body],
    keep: &dyn Fn(&BTreeSet<Side>) -> bool,
    t: &Tolerances,
) -> Result<Body, BoolError> {
    let mut engine = SplitEngine::load_many(
        operands,
        SplitTolerance {
            vertex: 1.0e-7,
            fuzzy: 0.0,
        },
    )
    .map_err(|e| BoolError::InvalidResult(format!("split table rejected: {e}")))?;
    engine
        .run()
        .map_err(|e| BoolError::InvalidResult(format!("split engine rejected: {e}")))?;
    let fuse = build_general_fuse(&engine, t)?;
    build_selection(&fuse, &Selection::Merged(keep), t)
}

/// Builds the final boolean result body from the general-fuse cells: FUSE
/// keeps the exterior faces of the union, CUT and COMMON keep selected cells.
fn build_boolean_result(fuse: &FuseBuild, op: BoolOp, t: &Tolerances) -> Result<Body, BoolError> {
    let (a, b) = (Side::A, Side::B);
    let selection = match op {
        BoolOp::Fuse => Selection::Merged(&|_| true),
        BoolOp::Cut => Selection::Cells(&|sides| sides.contains(&a) && !sides.contains(&b)),
        BoolOp::Common => Selection::Cells(&|sides| sides.contains(&a) && sides.contains(&b)),
    };
    build_selection(fuse, &selection, t)
}

/// Builds the body bounded by the selected cells.
fn build_selection(
    fuse: &FuseBuild,
    selection: &Selection,
    t: &Tolerances,
) -> Result<Body, BoolError> {
    type FaceList = Vec<(FaceId, bool)>;
    let mut shell_groups: Vec<(FaceList, Vec<FaceList>)> = Vec::new();
    let mut selected_faces: BTreeMap<FaceId, bool> = BTreeMap::new();
    match *selection {
        Selection::Merged(keep) => {
            let cells: Vec<&CellData> =
                fuse.cells.iter().filter(|cell| keep(&cell.sides)).collect();
            let mut cell_counts: BTreeMap<FaceId, usize> = BTreeMap::new();
            for &cell in &cells {
                for face in &cell.key {
                    *cell_counts.entry(*face).or_insert(0) += 1;
                }
            }
            let mut cell_faces: Vec<Vec<(FaceId, bool)>> = Vec::new();
            for &cell in &cells {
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
            let mut separate_cells = cells.len() == 2
                && cells[0].sides.len() == 1
                && cells[1].sides.len() == 1
                && cells[0].sides != cells[1].sides
                && cells[0].key.iter().all(|face| !cells[1].key.contains(face))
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
                for &cell in &cells {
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
                let mut shells: Vec<FaceList> = Vec::new();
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
                    shells.push(shell);
                }
                shell_groups.extend(attach_voids(fuse, shells, t));
            }
        }
        Selection::Cells(keep) => {
            for cell in &fuse.cells {
                if !keep(&cell.sides) {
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
        let Some(&(p, reach)) = fuse.points.get(point) else {
            continue;
        };
        new_vertices.insert(point, builder.add_vertex_with_tolerance(p, reach));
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
                .add_edge_unchecked(
                    def.curve.clone(),
                    def.range,
                    v0,
                    v1,
                    def.tolerance.max(t.linear),
                )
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
        let built = builder.add_face_unchecked(
            def.surface.clone(),
            def.sense ^ flip,
            loops,
            &Tolerances {
                linear: def.tolerance.max(t.linear),
                ..*t
            },
        );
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

/// One shell's face occurrences, each face with whether it is flipped.
type ShellFaces = Vec<(FaceId, bool)>;

/// A solid's outer shell and its cavities.
type ShellGroup = (ShellFaces, Vec<ShellFaces>);

/// The fused result's shells as solids: an inward shell (its signed volume
/// negative, a cavity wall) becomes a void of the smallest outward shell
/// that holds it, as the general fuse attaches its cells' cavities; every
/// other shell bounds a solid of its own. Without this a cavity of an
/// operand, kept by a union with a body inside it (a ball in a hollow box),
/// came out as a solid of negative volume.
fn attach_voids(fuse: &FuseBuild, shells: Vec<ShellFaces>, t: &Tolerances) -> Vec<ShellGroup> {
    let volume = |shell: &[(FaceId, bool)]| -> Option<f64> {
        shell.iter().try_fold(0.0, |sum, &(face, flip)| {
            let use_ = FaceUse {
                face,
                sense: if flip {
                    Sense::Reversed
                } else {
                    Sense::Forward
                },
            };
            ocad_topoalgo::face_volume(&fuse.body, &use_, t)
                .ok()
                .map(|v| sum + v)
        })
    };
    let volumes: Vec<Option<f64>> = shells.iter().map(|shell| volume(shell)).collect();
    if !volumes.iter().any(|v| v.is_some_and(|v| v < 0.0)) {
        return shells
            .into_iter()
            .map(|shell| (shell, Vec::new()))
            .collect();
    }
    let mut probe = fuse.body.clone();
    let solids: Vec<Option<SolidId>> = shells
        .iter()
        .zip(&volumes)
        .map(|(shell, v)| {
            v.is_some_and(|v| v > 0.0)
                .then(|| add_probe_solid(&mut probe, shell, t.linear))
                .flatten()
        })
        .collect();
    let mut cache = ClassifyCache::new();
    let mut voids: Vec<Vec<usize>> = vec![Vec::new(); shells.len()];
    let mut attached = vec![false; shells.len()];
    for (index, shell) in shells.iter().enumerate() {
        if !volumes[index].is_some_and(|v| v < 0.0) {
            continue;
        }
        let Some(sample) = shell
            .first()
            .and_then(|(face, _)| fuse.faces.get(face))
            .map(|def| def.sample)
        else {
            continue;
        };
        let holder = solids
            .iter()
            .enumerate()
            .filter_map(|(i, solid)| Some((i, (*solid)?)))
            .filter(|&(_, solid)| {
                matches!(
                    classify_point_cached(&probe, solid, sample, t, &mut cache),
                    Ok(PointClass::Inside)
                )
            })
            .min_by(|a, b| {
                let (va, vb) = (volumes[a.0].unwrap_or(0.0), volumes[b.0].unwrap_or(0.0));
                va.total_cmp(&vb).then(a.0.cmp(&b.0))
            });
        if let Some((holder, _)) = holder {
            voids[holder].push(index);
            attached[index] = true;
        }
    }
    let mut groups = Vec::new();
    for (index, shell) in shells.iter().enumerate() {
        if attached[index] {
            continue;
        }
        let cavities = voids[index].iter().map(|&v| shells[v].clone()).collect();
        groups.push((shell.clone(), cavities));
    }
    groups
}

/// Whether two face images with equal edge sets are the same domain. The
/// reference groups same-edge-set faces and checks that a point inside the
/// first lies on the second within the sum of the face tolerances (grown by
/// the largest boundary edge tolerance), plus geometric confusion; bounded
/// planar faces sharing an edge set are accepted without the carrier check.
fn same_domain_pair(a: &FaceImage, b: &FaceImage, t: &Tolerances) -> bool {
    let bounded_planar = |img: &FaceImage| -> bool {
        matches!(img.surface, Surface::Plane(_))
            && !img.loops.is_empty()
            && img.loops.iter().all(|lp| !lp.uses.is_empty())
    };
    if bounded_planar(a) && bounded_planar(b) {
        return true;
    }
    let edge_max = a.max_edge_tolerance;
    let tol_a = a.tolerance.max(edge_max);
    let tol_b = b.tolerance.max(edge_max);
    let tolerance = tol_a + tol_b + t.linear.max(1.0e-7);
    if !same_domain_carrier(&a.surface, &b.surface, a.sample, tolerance) {
        return false;
    }
    // One ring bounds two parts of a closed carrier, and only of such a one.
    // Walked the same way under the same normal, it bounds the same part.
    let closed = |s: &Surface| matches!(s, Surface::Sphere(_) | Surface::Torus(_));
    if !closed(&a.surface) && !closed(&b.surface) {
        return true;
    }
    match (boundary_differs(a, b), normals_agree(a, b)) {
        (Some(differs), Some(agree)) => differs != agree,
        _ => true,
    }
}

/// Whether the outward normals of two images on one carrier agree.
fn normals_agree(a: &FaceImage, b: &FaceImage) -> Option<bool> {
    let normal = |img: &FaceImage| -> Option<Vector3<f64>> {
        let (u, v) = surface_to_uv(&img.surface, a.sample).ok()?;
        let (du, dv) = img.surface.derivatives(u, v).ok()?;
        let normal = du.cross(&dv);
        Some(if img.sense { normal } else { -normal })
    };
    let along = normal(a)?.dot(&normal(b)?);
    (along != 0.0).then_some(along > 0.0)
}

/// Whether two carriers define the same geometric surface for the
/// purpose of same-domain face welding: by their parameters where both are
/// of one analytic kind, else by projecting a sample point of one onto
/// the other.
fn same_domain_carrier(a: &Surface, b: &Surface, sample: Point3<f64>, tolerance: f64) -> bool {
    if let Some(same) = fast_path::attempt(PathId::SameDomainCarrier, || {
        same_domain_by_parameters(a, b, tolerance)
    }) {
        return same;
    }
    let Ok((u, v)) = surface_to_uv(b, sample) else {
        return false;
    };
    let Ok(foot) = b.point(u, v) else {
        return false;
    };
    (foot - sample).norm() <= tolerance
}

/// [`same_domain_carrier`] by the carriers' parameters, for two planes
/// (planar splines and extrusions included), two cylinders, spheres,
/// cones or tori; `None` for any other pair.
fn same_domain_by_parameters(a: &Surface, b: &Surface, tolerance: f64) -> Option<bool> {
    let tol = tolerance.max(1.0e-7);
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
            return Some(false);
        }
        return Some((pb.origin() - pa.origin()).dot(&n).abs() <= tol);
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
            return Some(false);
        }
        let d = cb.origin() - ca.origin();
        return Some((d - ca.axis() * d.dot(&ca.axis())).norm() <= tol);
    }
    let same = match (a, b) {
        (Surface::Sphere(sa), Surface::Sphere(sb)) => {
            (sa.center() - sb.center()).norm() <= tol && (sa.radius() - sb.radius()).abs() <= tol
        }
        (Surface::Cone(ca), Surface::Cone(cb)) => {
            (ca.apex() - cb.apex()).norm() <= tol
                && ca.axis().cross(&cb.axis()).norm() <= 1.0e-7
                // Turning the axis over with the angle's sign gives the same
                // cone.
                && (ca.semi_angle().abs() - cb.semi_angle().abs()).abs() <= 1.0e-9
        }
        (Surface::Torus(ta), Surface::Torus(tb)) => {
            (ta.center() - tb.center()).norm() <= tol
                && ta.z_dir().cross(&tb.z_dir()).norm() <= 1.0e-7
                && (ta.major_radius() - tb.major_radius()).abs() <= tol
                && (ta.minor_radius() - tb.minor_radius()).abs() <= tol
        }
        // Carriers of other kinds, or of two kinds: the projection decides.
        _ => return None,
    };
    Some(same)
}

/// Whether two same-domain face images traverse their shared edge in
/// opposite directions (their outward orientations differ).
fn face_orientation_differs(a: &FaceImage, b: &FaceImage) -> bool {
    boundary_differs(a, b)
        .or_else(|| normals_agree(a, b).map(|agree| !agree))
        .unwrap_or(false)
}

/// Whether two images of one boundary walk it opposite ways; `None` for
/// images that cover a closed carrier whole.
fn boundary_differs(a: &FaceImage, b: &FaceImage) -> Option<bool> {
    let edge = a.boundary.first()?;
    let way = |img: &FaceImage| {
        img.loops
            .iter()
            .flat_map(|lp| &lp.uses)
            .find(|use_| use_.edge == *edge)
            .map(|use_| use_.sense.is_forward())
    };
    Some(way(a)? != way(b)?)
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
mod tests {
    use super::*;
    use ocad_build::prim::box_solid;

    #[test]
    fn edges_a_rounding_apart_run_along_each_other() {
        let arc = |radius: f64| {
            let center = Point3::origin();
            let (x, y) = (Vector3::x(), Vector3::y());
            Curve3::Circle(ocad_geom::Circle3::try_new(center, x, y, radius).unwrap())
        };
        // Whatever the rounding step, some of these lie on both sides of one.
        let range = (0.0, 1.0);
        for k in 0..200 {
            let radius = 3.0 + 1.0e-9 * f64::from(k);
            let (one, other) = (arc(radius), arc(radius + 1.0e-9));
            assert!(runs_along((&one, range), (&other, range), 1.0e-7));
        }
        let (one, apart) = (arc(3.0), arc(3.000_001));
        assert!(!runs_along((&one, range), (&apart, range), 1.0e-7));
    }

    #[test]
    fn solids_share_material_only_where_they_overlap() {
        let at = |x: f64, size: f64| {
            let motion = ocad_math::Rigid3::new(nalgebra::Matrix3::identity(), Vector3::repeat(x));
            ocad_build::transformed_body(&box_solid([0.0; 3], size, size, size).unwrap(), &motion)
        };
        let whole = at(0.0, 2.0);
        assert!(share_material(&whole, &at(1.0, 2.0)));
        assert!(!share_material(&whole, &at(2.0, 2.0)));
        assert!(!share_material(&whole, &at(2.0 - 1.0e-7, 2.0)));
        assert!(!share_material(&whole, &at(3.0, 2.0)));
        assert!(share_material(&whole, &at(0.5, 1.0)));
    }
}
