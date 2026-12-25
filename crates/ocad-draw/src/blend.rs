//! DRAW `blend` command: constant-radius fillet of straight edges.
//!
//! The corpus `blend result shape radius edge` form names straight edges
//! between planar faces. Equal-radius selections are routed to the exact
//! edge-blend engine, which rebuilds corners and mitres; single-edge
//! requests outside that engine's scope fall back to the right-angle
//! corner-block cut and fuse construction.

use nalgebra::{Matrix3, Point3, Vector3};

use ocad_brep::{Body, Curve3, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{Line3, Plane};
use ocad_modeling::{BoolError, BoolOp, boolean_with_builder};
use ocad_topo::{EdgeId, EdgeUse, Loop, Sense, VertexId};

use crate::bodies::{cylinder_body, finish};
use crate::session::{Session, real};

/// Fillet surface representation selected by the trailing `blend` option.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FilletShape {
    /// Rational representation (the default).
    #[default]
    Rational,
    /// Quasi-angular representation (`Q`).
    QuasiAngular,
    /// Polynomial representation (`P`).
    Polynomial,
}

impl FilletShape {
    /// Parses the trailing representation token (`Q`/`P`; anything else is
    /// rational, matching the reference option handling).
    #[must_use]
    pub fn parse(token: &str) -> Self {
        if token.eq_ignore_ascii_case("Q") {
            Self::QuasiAngular
        } else if token.eq_ignore_ascii_case("P") {
            Self::Polynomial
        } else {
            Self::Rational
        }
    }

    /// The DRAW option spelling.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::Rational => "R",
            Self::QuasiAngular => "Q",
            Self::Polynomial => "P",
        }
    }
}

/// Blend continuity selected by `continuityblend`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum BlendContinuity {
    /// Position continuity (`C0`).
    C0,
    /// Tangent continuity (`C1`, the reference default).
    #[default]
    C1,
    /// Curvature continuity (`C2`).
    C2,
}

impl BlendContinuity {
    /// Parses the continuity token by its second character (`C0`/`C1`/`C2`;
    /// the default arm selects `C1`, matching the reference command).
    #[must_use]
    pub fn parse(token: &str) -> Self {
        match token.chars().nth(1) {
            Some('0') => Self::C0,
            Some('2') => Self::C2,
            _ => Self::C1,
        }
    }

    /// The DRAW label.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::C0 => "C0",
            Self::C1 => "C1",
            Self::C2 => "C2",
        }
    }
}

/// Persistent DRAW blend parameters (`tolblend` / `continuityblend`).
#[derive(Debug, Clone)]
pub struct BlendState {
    tolerance_angular: f64,
    tolerance_3d: f64,
    tolerance_2d: f64,
    fleche: f64,
    shape: FilletShape,
    continuity: BlendContinuity,
    application_angle: f64,
}

impl Default for BlendState {
    fn default() -> Self {
        Self {
            tolerance_angular: 1.0e-2,
            tolerance_3d: 1.0e-4,
            tolerance_2d: 1.0e-5,
            fleche: 1.0e-3,
            shape: FilletShape::Rational,
            continuity: BlendContinuity::C1,
            application_angle: 1.0e-2,
        }
    }
}

impl BlendState {
    /// Angular tolerance.
    #[must_use]
    pub fn tolerance_angular(&self) -> f64 {
        self.tolerance_angular
    }

    /// 3D tolerance.
    #[must_use]
    pub fn tolerance_3d(&self) -> f64 {
        self.tolerance_3d
    }

    /// 2D tolerance.
    #[must_use]
    pub fn tolerance_2d(&self) -> f64 {
        self.tolerance_2d
    }

    /// Approximation fleche.
    #[must_use]
    pub fn fleche(&self) -> f64 {
        self.fleche
    }

    /// Fillet surface representation.
    #[must_use]
    pub fn shape(&self) -> FilletShape {
        self.shape
    }

    /// Blend continuity.
    #[must_use]
    pub fn continuity(&self) -> BlendContinuity {
        self.continuity
    }

    /// Continuity application angle tolerance.
    #[must_use]
    pub fn application_angle(&self) -> f64 {
        self.application_angle
    }

    /// Sets the surface representation.
    pub fn set_shape(&mut self, shape: FilletShape) {
        self.shape = shape;
    }

    /// Returns a copy with the given surface representation.
    #[must_use]
    pub fn with_shape(&self, shape: FilletShape) -> Self {
        let mut copy = self.clone();
        copy.shape = shape;
        copy
    }

    /// Applies the four `tolblend` parameters in reference order:
    /// angular, 3D, 2D, fleche.
    pub fn configure_tolblend(
        &mut self,
        tolerance_angular: f64,
        tolerance_3d: f64,
        tolerance_2d: f64,
        fleche: f64,
    ) {
        self.tolerance_angular = tolerance_angular;
        self.tolerance_3d = tolerance_3d;
        self.tolerance_2d = tolerance_2d;
        self.fleche = fleche;
    }

    /// Applies the `continuityblend` arguments.
    pub fn configure_continuity(&mut self, token: &str, application_angle: Option<f64>) {
        if let Some(angle) = application_angle {
            self.application_angle = angle.abs();
        }
        self.continuity = BlendContinuity::parse(token);
    }

    /// The `tolblend` no-argument report.
    #[must_use]
    pub fn describe_tolblend(&self) -> String {
        format!(
            "tolerance ang : {}\ntolerance 3d  : {}\ntolerance 2d  : {}\nfleche        : {}\ntolblend {} {} {} {}\n",
            self.tolerance_angular,
            self.tolerance_3d,
            self.tolerance_2d,
            self.fleche,
            self.tolerance_angular,
            self.tolerance_3d,
            self.tolerance_2d,
            self.fleche
        )
    }

    /// The `continuityblend` no-argument report.
    #[must_use]
    pub fn describe_continuity(&self) -> String {
        format!(
            "tolerance angular of approximation  : {}\ninternal continuity                 : {}\n",
            self.application_angle,
            self.continuity.label()
        )
    }
}

/// One parsed `blend` selection: a fillet radius and the selected edge
/// sub-shape (`None` when the name did not resolve to an edge body).
#[derive(Debug, Clone)]
pub struct FilletSelection {
    /// Requested fillet radius.
    pub radius: f64,
    /// Selected edge sub-shape.
    pub edge: Option<Body>,
}

/// Applies parsed `blend` selections to a target body.
///
/// Equal-radius selections route to the exact kernel fillet engine; otherwise
/// each selection is applied in order with the local corner-block fallback.
/// `state` records the DRAW `tolblend`/`continuityblend` settings; the current
/// kernel consumes constant-radius C1 rational blends, while the remaining
/// settings are recorded placeholders.
///
/// # Errors
///
/// Returns a command-level error string when no selection resolves an edge
/// or the blend fails.
pub fn execute_blend(
    target: &Body,
    selections: &[FilletSelection],
    state: &BlendState,
) -> Result<Body, String> {
    let _ = state;
    if selections.is_empty() {
        return Err("blend: no edge to fillet".to_string());
    }
    if let Some(first) = selections.first() {
        let radius = first.radius;
        let all_same = selections
            .iter()
            .all(|selection| selection.radius == radius);
        let resolved: Option<Vec<ocad_topo::EdgeId>> = selections
            .iter()
            .map(|selection| {
                selection
                    .edge
                    .as_ref()
                    .and_then(|shape| find_target_edge(target, shape))
            })
            .collect();
        if all_same && radius.is_finite() && radius > 0.0 {
            if let Some(edges) = resolved {
                if !edges.is_empty() {
                    let tol = crate::bodies::t();
                    if let Ok(result) = ocad_modeling::fillet(target, &edges, radius, &tol) {
                        return Ok(result);
                    }
                }
            }
        }
    }
    // Earlier selected edges can consume a later one through tangent-chain
    // propagation; skip a later edge that was present initially and is now
    // covered by the blended result.
    let initially_present: Vec<bool> = selections
        .iter()
        .map(|selection| {
            selection
                .edge
                .as_ref()
                .is_some_and(|shape| find_target_edge(target, shape).is_some())
        })
        .collect();
    let mut result = target.clone();
    let mut applied = false;
    for (index, selection) in selections.iter().enumerate() {
        if let Some(edge_shape) = &selection.edge {
            if applied
                && initially_present[index]
                && find_target_edge(&result, edge_shape).is_none()
            {
                continue;
            }
            result = make_fillet(&result, edge_shape, selection.radius)?;
            applied = true;
        }
    }
    if !applied {
        return Err("blend: no edge to fillet".to_string());
    }
    Ok(result)
}

fn unwrap_curve(curve: &Curve3) -> &Curve3 {
    match curve {
        Curve3::Trimmed(trimmed) => unwrap_curve(&trimmed.basis),
        Curve3::Offset(offset) => unwrap_curve(&offset.basis),
        other => other,
    }
}

pub(crate) fn find_target_edge(body: &Body, edge_shape: &Body) -> Option<ocad_topo::EdgeId> {
    let source = edge_shape.edge(ocad_topo::EdgeId(0)).ok()?;
    let source_range = source.range;
    let p0 = source.curve.point(source_range.0).ok()?;
    let p1 = source.curve.point(source_range.1).ok()?;
    let topo = body.topo();
    let same_kind = |curve: &Curve3| -> bool {
        match (curve_kind(&source.curve), curve_kind(curve)) {
            (CurveKind::Trimmed, _) | (_, CurveKind::Trimmed) => true,
            (a, b) => a == b,
        }
    };
    let matches_endpoints = |a: &Point3<f64>, b: &Point3<f64>| {
        ((*a - p0).norm() <= 1.0e-6 && (*b - p1).norm() <= 1.0e-6)
            || ((*a - p1).norm() <= 1.0e-6 && (*b - p0).norm() <= 1.0e-6)
    };
    let mut endpoint_fallback = None;
    for i in 0..topo.len_edges() as u32 {
        let id = ocad_topo::EdgeId(i);
        let g = body.edge(id).ok()?;
        let (Ok(a), Ok(b)) = (g.curve.point(g.range.0), g.curve.point(g.range.1)) else {
            continue;
        };
        if matches_endpoints(&a, &b) {
            if same_kind(&g.curve) {
                return Some(id);
            }
            endpoint_fallback.get_or_insert(id);
        }
    }
    // A previous blend in the same command may trim the selected edge to a
    // sub-segment on the same support line; match that residual segment.
    let delta = p1 - p0;
    let length = delta.norm();
    if length <= 1.0e-9 {
        return None;
    }
    let direction = delta / length;
    let mut best: Option<(f64, ocad_topo::EdgeId)> = None;
    for i in 0..topo.len_edges() as u32 {
        let id = ocad_topo::EdgeId(i);
        let Ok(g) = body.edge(id) else {
            continue;
        };
        let Curve3::Line(line) = unwrap_curve(&g.curve) else {
            continue;
        };
        if line.derivative().dot(&direction).abs() < 1.0 - 1.0e-7 {
            continue;
        }
        let a = line.point(g.range.0);
        let b = line.point(g.range.1);
        let tol = 1.0e-6 * length.max(1.0);
        let distance = |point: Point3<f64>| (point - p0).cross(&direction).norm();
        if distance(a) > tol || distance(b) > tol {
            continue;
        }
        let sa = (a - p0).dot(&direction);
        let sb = (b - p0).dot(&direction);
        let (lo, hi) = (sa.min(sb), sa.max(sb));
        if lo < -tol || hi > length + tol || hi - lo <= tol {
            continue;
        }
        let overlap = hi - lo;
        if best.is_none_or(|(best_overlap, _)| overlap > best_overlap) {
            best = Some((overlap, id));
        }
    }
    // A previous blend in the same command may also trim an arc edge on the
    // same carrier; match a residual arc whose endpoints lie on the source
    // circle and inside the original angular range.
    if let Curve3::Circle(source_circle) = unwrap_curve(&source.curve) {
        let s0 = source_range.0;
        let s1 = source_range.1;
        let span = s1 - s0;
        if span > 1.0e-9 {
            let scale = source_circle.radius().max(1.0);
            let tol = 1.0e-6 * scale;
            let angle_tol = 1.0e-6;
            let mut best_arc: Option<(f64, ocad_topo::EdgeId)> = None;
            for i in 0..topo.len_edges() as u32 {
                let id = ocad_topo::EdgeId(i);
                let Ok(g) = body.edge(id) else {
                    continue;
                };
                let Curve3::Circle(circle) = unwrap_curve(&g.curve) else {
                    continue;
                };
                if (circle.center() - source_circle.center()).norm() > tol
                    || (circle.radius() - source_circle.radius()).abs() > tol
                    || circle.normal().cross(&source_circle.normal()).norm() > 1.0e-5
                {
                    continue;
                }
                let start = topo.edge_start(id);
                let end = topo.edge_end(id);
                let (Some(start), Some(end)) = (start, end) else {
                    continue;
                };
                let (Ok(a), Ok(b)) = (body.point(start), body.point(end)) else {
                    continue;
                };
                let angle_of = |point: Point3<f64>| -> Option<f64> {
                    let rel = point - source_circle.center();
                    if (rel.norm() - source_circle.radius()).abs() > tol {
                        return None;
                    }
                    let base = ocad_math::deterministic::atan2(
                        rel.dot(&source_circle.y_dir()),
                        rel.dot(&source_circle.x_dir()),
                    );
                    let mid = 0.5 * (s0 + s1);
                    let mut wrapped = base;
                    while wrapped - mid > std::f64::consts::PI {
                        wrapped -= std::f64::consts::TAU;
                    }
                    while wrapped - mid < -std::f64::consts::PI {
                        wrapped += std::f64::consts::TAU;
                    }
                    let mut best: Option<f64> = None;
                    for shift in -2..=2 {
                        let candidate = wrapped + shift as f64 * std::f64::consts::TAU;
                        if candidate >= s0 - angle_tol
                            && candidate <= s1 + angle_tol
                            && best.is_none_or(|old| (candidate - mid).abs() < (old - mid).abs())
                        {
                            best = Some(candidate);
                        }
                    }
                    best
                };
                let (Some(ta), Some(tb)) = (angle_of(a), angle_of(b)) else {
                    continue;
                };
                let lo = ta.min(tb);
                let hi = ta.max(tb);
                let overlap = hi.min(s1) - lo.max(s0);
                if overlap <= angle_tol {
                    continue;
                }
                if best_arc.is_none_or(|(best_overlap, _)| overlap > best_overlap) {
                    best_arc = Some((overlap, id));
                }
            }
            if let Some((_, id)) = best_arc {
                return Some(id);
            }
        }
    }
    // A previous blend can also trim a curved edge on an arbitrary carrier;
    // match a residual target sub-curve lying on the source curve window.
    let mut source_samples = Vec::with_capacity(5);
    for k in 0..=4 {
        let t = source_range.0 + (source_range.1 - source_range.0) * k as f64 / 4.0;
        if let Ok(point) = source.curve.point(t) {
            source_samples.push(point);
        }
    }
    if source_samples.len() >= 2 {
        let source_scale = source_samples
            .iter()
            .map(|point| (*point - p0).norm())
            .fold(0.0f64, f64::max)
            .max(1.0);
        let tol = 1.0e-6 * source_scale;
        let mut best_curve: Option<(f64, ocad_topo::EdgeId)> = None;
        for i in 0..topo.len_edges() as u32 {
            let id = ocad_topo::EdgeId(i);
            let Ok(g) = body.edge(id) else {
                continue;
            };
            if g.degenerated {
                continue;
            }
            let mut inside = true;
            let mut previous: Option<Point3<f64>> = None;
            let mut length = 0.0f64;
            let mut min_t = f64::INFINITY;
            let mut max_t = f64::NEG_INFINITY;
            for k in 0..=8 {
                let t = g.range.0 + (g.range.1 - g.range.0) * k as f64 / 8.0;
                let Ok(point) = g.curve.point(t) else {
                    inside = false;
                    break;
                };
                let Ok((source_t, distance)) =
                    ocad_geom::project::curve_closest_point(&source.curve, source_range, point)
                else {
                    inside = false;
                    break;
                };
                if distance > tol {
                    inside = false;
                    break;
                }
                min_t = min_t.min(source_t);
                max_t = max_t.max(source_t);
                if let Some(prev) = previous {
                    length += (point - prev).norm();
                }
                previous = Some(point);
            }
            if !inside || max_t - min_t <= 1.0e-9 || length <= tol {
                continue;
            }
            if best_curve.is_none_or(|(best_length, _)| length > best_length) {
                best_curve = Some((length, id));
            }
        }
        if let Some((_, id)) = best_curve {
            return Some(id);
        }
    }
    let _ = source_range;
    best.map(|(_, id)| id).or(endpoint_fallback)
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum CurveKind {
    Line,
    Circle,
    Ellipse,
    Parabola,
    Hyperbola,
    Spline,
    Trimmed,
}

fn curve_kind(curve: &Curve3) -> CurveKind {
    match curve {
        Curve3::Line(_) => CurveKind::Line,
        Curve3::Circle(_) => CurveKind::Circle,
        Curve3::Ellipse(_) => CurveKind::Ellipse,
        Curve3::Parabola(_) => CurveKind::Parabola,
        Curve3::Hyperbola(_) => CurveKind::Hyperbola,
        Curve3::Spline(_) => CurveKind::Spline,
        Curve3::Trimmed(_) => CurveKind::Trimmed,
        Curve3::Offset(_) => CurveKind::Trimmed,
    }
}

fn face_center(body: &Body, face: ocad_topo::FaceId) -> Option<Vector3<f64>> {
    let topo = body.topo();
    let mut sum = Vector3::zeros();
    let mut count = 0usize;
    for lp in topo.face_loops(face)? {
        for use_ in &lp.uses {
            let g = body.edge(use_.edge).ok()?;
            for k in 0..=8 {
                let t = g.range.0 + (g.range.1 - g.range.0) * k as f64 / 8.0;
                if let Ok(p) = g.curve.point(t) {
                    sum += p.coords;
                    count += 1;
                }
            }
        }
    }
    (count > 0).then(|| sum / count as f64)
}

fn planar_loop_outward_normal(
    body: &Body,
    face: ocad_topo::FaceId,
    tol: f64,
) -> Option<Vector3<f64>> {
    let geometry = body.face(face).ok()?;
    let plane = match &geometry.surface {
        Surface::Plane(plane) => plane,
        _ => return None,
    };
    let plane_normal = plane.normal().try_normalize(1.0e-9)?;
    let loops = body.topo().face_loops(face)?;
    let outer_index = geometry.outer.iter().position(|&flag| flag).unwrap_or(0);
    let loop_ = loops.get(outer_index)?;
    if loop_.uses.is_empty() {
        return None;
    }
    let mut points = Vec::new();
    for edge_use in &loop_.uses {
        let edge = edge_use.edge;
        let eg = body.edge(edge).ok()?;
        if eg.degenerated {
            continue;
        }
        let start = body.point(body.topo().edge_start(edge)?).ok()?;
        let end = body.point(body.topo().edge_end(edge)?).ok()?;
        let curve_start = eg.curve.point(eg.range.0).ok()?;
        let curve_end = eg.curve.point(eg.range.1).ok()?;
        let closed = (curve_start - curve_end).norm() <= 10.0 * tol;
        let start_matches_range0 = closed
            || ((start - curve_start).norm() <= 10.0 * tol
                && (end - curve_end).norm() <= 10.0 * tol);
        let forward = if start_matches_range0 {
            edge_use.sense.is_forward()
        } else if (start - curve_end).norm() <= 10.0 * tol
            && (end - curve_start).norm() <= 10.0 * tol
        {
            !edge_use.sense.is_forward()
        } else {
            return None;
        };
        let (t0, t1) = if forward {
            (eg.range.0, eg.range.1)
        } else {
            (eg.range.1, eg.range.0)
        };
        const SAMPLES: usize = 8;
        for k in 0..SAMPLES {
            let t = t0 + (t1 - t0) * k as f64 / SAMPLES as f64;
            if let Ok(point) = eg.curve.point(t) {
                points.push(point);
            }
        }
    }
    if points.len() < 3 {
        return None;
    }
    let base = points[0];
    let mut area = Vector3::zeros();
    for i in 0..points.len() {
        let a = points[i] - base;
        let b = points[(i + 1) % points.len()] - base;
        area += a.cross(&b);
    }
    let normal = area.try_normalize(1.0e-9)?;
    let agreement = normal.dot(&plane_normal);
    if agreement.abs() < 1.0 - 1.0e-6 {
        return None;
    }
    Some(if agreement > 0.0 {
        plane_normal
    } else {
        -plane_normal
    })
}

fn face_inward_direction(
    body: &Body,
    face: ocad_topo::FaceId,
    edge: ocad_topo::EdgeId,
    outward: &Vector3<f64>,
) -> Option<Vector3<f64>> {
    let topo = body.topo();
    let start = body.point(topo.edge_start(edge)?).ok()?;
    let end = body.point(topo.edge_end(edge)?).ok()?;
    let topo_forward = (end - start).try_normalize(1.0e-9)?;
    for lp in topo.face_loops(face)? {
        for use_ in &lp.uses {
            if use_.edge == edge {
                let directed = if use_.sense.is_forward() {
                    topo_forward
                } else {
                    -topo_forward
                };
                return outward.cross(&directed).try_normalize(1.0e-9);
            }
        }
    }
    None
}

fn make_fillet(body: &Body, edge_shape: &Body, radius: f64) -> Result<Body, String> {
    if !(radius.is_finite() && radius > 0.0) {
        return Err("blend: invalid radius".to_string());
    }
    let edge = find_target_edge(body, edge_shape).ok_or("blend: edge not found in shape")?;
    let tol = crate::bodies::t();
    if let Ok(result) = ocad_modeling::fillet(body, &[edge], radius, &tol) {
        return Ok(result);
    }
    make_fillet_tool(body, edge, radius)
}

fn make_fillet_tool(body: &Body, edge: ocad_topo::EdgeId, radius: f64) -> Result<Body, String> {
    let geometry = body.edge(edge).map_err(|e| e.to_string())?;
    let Curve3::Line(line) = &geometry.curve else {
        return Err("blend: only straight edges are supported".to_string());
    };
    let p0 = line.point(geometry.range.0);
    let p1 = line.point(geometry.range.1);
    let length = (p1 - p0).norm();
    if length <= 1.0e-9 {
        return Err("blend: degenerate edge".to_string());
    }
    let t = (p1 - p0) / length;
    let topo = body.topo();
    let mut adjacent = Vec::new();
    for fi in 0..topo.len_faces() as u32 {
        let face = ocad_topo::FaceId(fi);
        if let Some(loops) = topo.face_loops(face) {
            if loops
                .iter()
                .any(|lp| lp.uses.iter().any(|u| u.edge == edge))
            {
                adjacent.push(face);
            }
        }
    }
    if adjacent.len() != 2 {
        return Err("blend: edge must join two faces".to_string());
    }
    let tol = crate::bodies::t();
    let mut normals = Vec::new();
    let mut inward = Vec::new();
    for &face in &adjacent {
        let g = body.face(face).map_err(|e| e.to_string())?;
        let ocad_brep::Surface::Plane(pl) = &g.surface else {
            return Err("blend: only planar adjacent faces are supported".to_string());
        };
        let n = planar_loop_outward_normal(body, face, tol.linear)
            .or_else(|| {
                body.face_outward_normal(face, pl.normal())
                    .try_normalize(1.0e-9)
            })
            .ok_or("blend: degenerate face normal")?;
        normals.push(n);
        let center = face_center(body, face);
        let mid = 0.5 * (p0.coords + p1.coords);
        let center_u = center.and_then(|center| {
            let raw = center - mid;
            (raw - t * raw.dot(&t)).try_normalize(1.0e-9)
        });
        let loop_u = face_inward_direction(body, face, edge, &n);
        // Inward directions agree on ordinary convex faces; the boundary
        // average keeps the cleaner value there, while a genuine
        // disagreement (a concave loop, or an average off the face) leaves
        // the loop orientation authoritative.
        let u = match (center_u, loop_u) {
            (Some(center), Some(loop_)) if (center - loop_).norm() <= 1.0e-12 => center,
            (_, Some(loop_)) => loop_,
            (Some(center), None) => center,
            (None, None) => return Err("blend: cannot determine face interior".to_string()),
        };
        inward.push(u);
    }
    let n1 = normals[0];
    let n2 = normals[1];
    let u1 = inward[0];
    let u2 = inward[1];
    let cos_beta = u1.dot(&u2).clamp(-1.0, 1.0);
    let beta = cos_beta.acos();
    let half = 0.5 * beta;
    if half <= 1.0e-7 || (std::f64::consts::FRAC_PI_2 - half) <= 1.0e-7 {
        return Err("blend: degenerate dihedral angle".to_string());
    }
    let (sin_half, tan_half) = (half.sin(), half.tan());
    if sin_half <= 1.0e-12 || tan_half <= 1.0e-12 {
        return Err("blend: degenerate dihedral angle".to_string());
    }
    let bisector = (u1 + u2)
        .try_normalize(1.0e-9)
        .ok_or("blend: opposite face interiors")?;
    let tangent_distance = radius / tan_half;
    let center = p0 + bisector * (radius / sin_half);
    let tangent1 = p0 + u1 * tangent_distance;
    let tangent2 = p0 + u2 * tangent_distance;

    // The corner prism is the kite [edge point, tangent point, center,
    // tangent point] extruded along the edge; the tangent cylinder around
    // the center trims it for the convex edge and fills it for the
    // concave one.
    let corner_vertices = [p0, tangent1, center, tangent2];
    let sweep = p1 - p0;
    let top_vertices = [
        Point3::from(p0.coords + sweep),
        Point3::from(tangent1.coords + sweep),
        Point3::from(center.coords + sweep),
        Point3::from(tangent2.coords + sweep),
    ];
    let corner_block = quad_prism_body(corner_vertices, top_vertices)?;

    let x_dir = u2;
    let y_dir = t.cross(&x_dir).normalize();
    let cyl_rotation = Matrix3::from_columns(&[x_dir, y_dir, t]);
    let local_cyl = cylinder_body(0.0, 0.0, radius, 0.0, length);
    let cyl_shift = ocad_math::Rigid3::new(cyl_rotation, center.coords);
    let cylinder = ocad_build::transformed_body(&local_cyl, &cyl_shift);

    let concavity = n2.dot(&u1);
    let other = n1.dot(&u2);
    let concave = concavity > 1.0e-6 && other > 1.0e-6;
    let fused = if concave {
        let filler = boolean_with_builder(BoolOp::Cut, &corner_block, &cylinder, &tol)
            .map_err(|e: BoolError| format!("blend: {e}"))?;
        boolean_with_builder(BoolOp::Fuse, body, &filler, &tol)
            .map_err(|e: BoolError| format!("blend: {e}"))?
    } else {
        let base = boolean_with_builder(BoolOp::Cut, body, &corner_block, &tol)
            .map_err(|e: BoolError| format!("blend: {e}"))?;
        boolean_with_builder(BoolOp::Fuse, &base, &cylinder, &tol)
            .map_err(|e: BoolError| format!("blend: {e}"))?
    };
    let options = ocad_healing::HealingOptions::new(tol);
    let unified = ocad_healing::unify_same_domain(&fused, &options)
        .ok()
        .map(|repair| repair.body)
        .filter(|body| body.topo().len_faces() > 0)
        .unwrap_or_else(|| fused.clone());
    if unified.topo().len_faces() == 0 {
        return Err("blend: boolean tool lost the result material".to_string());
    }
    Ok(unified)
}

fn quad_prism_body(bottom: [Point3<f64>; 4], top: [Point3<f64>; 4]) -> Result<Body, String> {
    let mut builder = BodyBuilder::new();
    let mut ids = [VertexId(0); 8];
    for (index, point) in bottom.iter().chain(top.iter()).enumerate() {
        ids[index] = builder.add_vertex(*point);
    }
    let points: Vec<Point3<f64>> = bottom.iter().chain(top.iter()).copied().collect();
    let cycles: [[usize; 4]; 6] = [
        [0, 1, 2, 3],
        [4, 5, 6, 7],
        [0, 1, 5, 4],
        [1, 2, 6, 5],
        [2, 3, 7, 6],
        [3, 0, 4, 7],
    ];
    let mut edges: std::collections::BTreeMap<(u32, u32), (EdgeId, VertexId, VertexId)> =
        std::collections::BTreeMap::new();
    let tolerances = crate::bodies::t();
    for cycle in cycles {
        for i in 0..4 {
            let a = ids[cycle[i]];
            let b = ids[cycle[(i + 1) % 4]];
            if a == b {
                continue;
            }
            let key = if a.0 < b.0 { (a.0, b.0) } else { (b.0, a.0) };
            if edges.contains_key(&key) {
                continue;
            }
            let p0 = points[cycle[i]];
            let p1 = points[cycle[(i + 1) % 4]];
            let delta = p1 - p0;
            let length = delta.norm();
            if length <= 1.0e-12 {
                return Err("blend: degenerate corner prism edge".to_string());
            }
            let line = Line3::try_new(p0, delta / length)
                .map_err(|e| format!("blend: corner prism edge: {e}"))?;
            let edge = builder
                .add_edge(Curve3::Line(line), (0.0, length), a, b, &tolerances)
                .map_err(|e| format!("blend: corner prism edge: {e}"))?;
            edges.insert(key, (edge, a, b));
        }
    }
    let solid_centroid: Vector3<f64> = points
        .iter()
        .map(|point| point.coords)
        .sum::<Vector3<f64>>()
        / points.len() as f64;
    let mut faces = Vec::new();
    for cycle in cycles {
        let mut ring = cycle.to_vec();
        let face_points: Vec<Point3<f64>> = ring.iter().map(|&index| points[index]).collect();
        let mut normal = Vector3::zeros();
        let face_centroid: Vector3<f64> = face_points
            .iter()
            .map(|point| point.coords)
            .sum::<Vector3<f64>>()
            / 4.0;
        for i in 0..4 {
            let a = face_points[i].coords - face_centroid;
            let b = face_points[(i + 1) % 4].coords - face_centroid;
            normal += a.cross(&b);
        }
        let norm = normal.norm();
        if !norm.is_finite() || norm <= 1.0e-12 {
            return Err("blend: degenerate corner prism face".to_string());
        }
        normal /= norm;
        if normal.dot(&(face_centroid - solid_centroid)) < 0.0 {
            ring.reverse();
            normal = -normal;
        }
        let p0 = face_points[0];
        let p1 = face_points[1];
        let u_raw = p1 - p0;
        let u_dir = (u_raw - normal * u_raw.dot(&normal))
            .try_normalize(1.0e-12)
            .ok_or("blend: degenerate corner prism frame")?;
        let v_dir = normal.cross(&u_dir);
        let plane = Plane::try_new(p0, u_dir, v_dir)
            .map_err(|e| format!("blend: corner prism plane: {e}"))?;
        let mut uses = Vec::with_capacity(4);
        for i in 0..4 {
            let a = ids[ring[i]];
            let b = ids[ring[(i + 1) % 4]];
            let key = if a.0 < b.0 { (a.0, b.0) } else { (b.0, a.0) };
            let (edge, start, end) = *edges.get(&key).ok_or("blend: corner prism edge missing")?;
            let sense = if start == a && end == b {
                Sense::Forward
            } else {
                Sense::Reversed
            };
            uses.push(EdgeUse { edge, sense });
        }
        let face = builder
            .add_face(
                Surface::Plane(plane),
                true,
                vec![Loop { uses }],
                &tolerances,
            )
            .map_err(|e| format!("blend: corner prism face: {e}"))?;
        faces.push(face);
    }
    Ok(finish(builder, faces))
}

pub fn blend(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 4 {
        return Err("Syntax error".to_string());
    }
    let Some(target) = session.shape(&args[1]) else {
        return Err("Syntax error".to_string());
    };
    let mut end = args.len();
    let mut state = session.blend.clone();
    if end % 2 == 1 {
        if let Some(last) = args.last() {
            if last.eq_ignore_ascii_case("Q")
                || last.eq_ignore_ascii_case("P")
                || last.eq_ignore_ascii_case("R")
            {
                state.set_shape(FilletShape::parse(last));
                end -= 1;
            }
        }
    }
    let mut selections = Vec::new();
    let mut i = 2usize;
    while i + 1 < end {
        let radius = real(session, &args[i]).map_err(|_| "Syntax error".to_string())?;
        let edge_shape = session
            .shape(&args[i + 1])
            .filter(|shape| shape.topo().len_edges() > 0);
        selections.push(FilletSelection {
            radius,
            edge: edge_shape,
        });
        i += 2;
    }
    let result = execute_blend(&target, &selections, &state)?;
    session.set_shape(&args[0], result);
    Ok(String::new())
}

/// `tolblend [ta t3d t2d fl]`: prints or sets the blend tolerances.
pub fn tolblend(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Ok(session.blend.describe_tolblend());
    }
    if args.len() != 4 {
        return Err(String::new());
    }
    let tolerance_angular = real(session, &args[0])?;
    let tolerance_3d = real(session, &args[1])?;
    let tolerance_2d = real(session, &args[2])?;
    let fleche = real(session, &args[3])?;
    session
        .blend
        .configure_tolblend(tolerance_angular, tolerance_3d, tolerance_2d, fleche);
    Ok(String::new())
}

/// `continuityblend C0/C1/C2 [tangle]`: prints or sets blend continuity.
pub fn continuityblend(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Ok(session.blend.describe_continuity());
    }
    if args.len() > 2 {
        return Err(String::new());
    }
    let application_angle = if args.len() == 2 {
        Some(real(session, &args[1])?)
    } else {
        None
    };
    session
        .blend
        .configure_continuity(&args[0], application_angle);
    Ok(String::new())
}

/// Shared API placeholder for `bfuseblend`/`bcutblend`: boolean blend is
/// exposed at the command layer but its implementation is not present yet.
///
/// # Errors
///
/// Always returns the typed not-implemented placeholder text.
pub fn boolean_blend(session: &mut Session, args: &[String], fuse: bool) -> Result<String, String> {
    let _ = (session, args, fuse);
    Err("boolean blend is not implemented".to_string())
}

/// `bfuseblend result shape1 shape2 radius [-d]`.
pub fn bfuseblend(session: &mut Session, args: &[String]) -> Result<String, String> {
    boolean_blend(session, args, true)
}

/// `bcutblend result shape1 tool radius [-d]`.
pub fn bcutblend(session: &mut Session, args: &[String]) -> Result<String, String> {
    boolean_blend(session, args, false)
}

/// Shared placeholder for the evolutive fillet command family
/// (`mkevol`/`updatevol`/`buildevol`, variable radius O-403).
fn evolutive_fillet_placeholder(command: &str) -> Result<String, String> {
    Err(format!("{command} is not implemented"))
}

/// `mkevol result object [R/Q/P]`: starts an evolutive fillet (placeholder).
pub fn mkevol(session: &mut Session, args: &[String]) -> Result<String, String> {
    let _ = (session, args);
    evolutive_fillet_placeholder("mkevol")
}

/// `updatevol edge u1 rad1 u2 rad2 ...` (placeholder).
pub fn updatevol(session: &mut Session, args: &[String]) -> Result<String, String> {
    let _ = (session, args);
    evolutive_fillet_placeholder("updatevol")
}

/// `buildevol`: ends an evolutive fillet (placeholder).
pub fn buildevol(session: &mut Session, args: &[String]) -> Result<String, String> {
    let _ = (session, args);
    evolutive_fillet_placeholder("buildevol")
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::shapes::explode;

    #[test]
    fn cylinder_wedge_axis_plane_fillet_matches_reference_area() {
        let body =
            crate::bodies::cylinder_wedge_body(50.0, 100.0, 270.0 * std::f64::consts::PI / 180.0)
                .unwrap();
        let out = ocad_modeling::fillet(&body, &[EdgeId(8)], 10.0, &crate::bodies::t()).unwrap();
        let area =
            ocad_topoalgo::solid_area(&out, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 44956.6).abs() < 44956.6 * 1.0e-3,
            "area={area} expected 44956.6"
        );
    }

    #[test]
    fn partial_cylinder_wedge_seam_fillet_matches_reference_area() {
        let body =
            crate::bodies::cylinder_wedge_body(50.0, 100.0, 270.0 * std::f64::consts::PI / 180.0)
                .unwrap();
        let out = ocad_modeling::fillet(&body, &[EdgeId(1)], 10.0, &crate::bodies::t()).unwrap();
        let area =
            ocad_topoalgo::solid_area(&out, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 44713.9).abs() < 44713.9 * 1.0e-3,
            "area={area} expected 44713.9"
        );
    }

    /// Filleting a straight edge between non-right-angle planar faces:
    /// the reference area for the seven-number wedge with an oblique edge.
    #[test]
    fn oblique_planar_edge_fillet_matches_reference_area() {
        let mut s = Session::new();
        crate::primitives::wedge(
            &mut s,
            &[
                "s".into(),
                "40".into(),
                "100".into(),
                "100".into(),
                "20".into(),
                "20".into(),
                "70".into(),
                "70".into(),
            ],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "10".into(), "s_5".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!((area - 31032.9).abs() < 0.5, "area {area}");
    }

    /// A partial revolution of an elliptical profile: the axis edge joins
    /// the two planar end caps and ends on the curved revolution wall,
    /// whose face loop is trimmed by the cylinder-wall intersection.
    #[test]
    fn partial_revolution_axis_edge_fillet_matches_reference_area() {
        let mut s = Session::new();
        crate::curves::ellipse(
            &mut s,
            &[
                "w1".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "15".into(),
                "10".into(),
            ],
        )
        .unwrap();
        crate::shapes::mkedge(
            &mut s,
            &["w1".into(), "w1".into(), "0".into(), "pi/2".into()],
        )
        .unwrap();
        crate::transform::trotate(
            &mut s,
            &[
                "w1".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "0".into(),
                "0".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::topology::polyline(
            &mut s,
            &[
                "w2".into(),
                "0".into(),
                "0".into(),
                "10".into(),
                "0".into(),
                "0".into(),
                "-10".into(),
                "25".into(),
                "0".into(),
                "-10".into(),
                "15".into(),
                "0".into(),
                "0".into(),
            ],
        )
        .unwrap();
        crate::boptest::wire(&mut s, &["w".into(), "w1".into(), "w2".into()]).unwrap();
        crate::topology::mkplane(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::revol::revol(
            &mut s,
            &[
                "s".into(),
                "w".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "270".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "10".into(), "s_10".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let tol = crate::bodies::t();
        let area = ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &tol).unwrap();
        assert!(
            (area - 426548.0).abs() < 426548.0 * 1.0e-3,
            "area={area} expected 426548"
        );
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &tol).unwrap();
        assert!(
            (volume - 13_151_300.0).abs() < 13_151_300.0 * 2.0e-3,
            "volume={volume} expected about 13151300"
        );
    }

    /// A circular edge between a partial sphere cap and a coaxial plane:
    /// the rolling-ball fillet is an exact torus bounded by the meridian
    /// plane at each end.
    #[test]
    fn sphere_wedge_circle_edge_fillet_matches_reference_area_d4() {
        let mut s = Session::new();
        crate::shapes::psphere(
            &mut s,
            &[
                "s".into(),
                "15".into(),
                "-60".into(),
                "60".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::transform::trotate(
            &mut s,
            &[
                "s".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "10".into(), "s_2".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 135107.0).abs() < 135107.0 * 1.0e-3,
            "area={area} expected 135107"
        );
    }

    /// Same sphere wedge family as D4 with the wider latitude range.
    #[test]
    fn sphere_wedge_circle_edge_fillet_matches_reference_area_e3() {
        let mut s = Session::new();
        crate::shapes::psphere(
            &mut s,
            &[
                "s".into(),
                "15".into(),
                "-90".into(),
                "60".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::transform::trotate(
            &mut s,
            &[
                "s".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "10".into(), "s_2".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 137105.0).abs() < 137105.0 * 1.0e-3,
            "area={area} expected 137105"
        );
    }

    /// A partial revolution of the elliptical profile with the other circular
    /// rim edge selected; both adjacent walls are coaxial surfaces of
    /// revolution and the blend patch is an exact torus.
    #[test]
    fn partial_revolution_circle_edge_fillet_matches_reference_area_h2() {
        let mut s = Session::new();
        crate::curves::ellipse(
            &mut s,
            &[
                "w1".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "15".into(),
                "10".into(),
            ],
        )
        .unwrap();
        crate::shapes::mkedge(
            &mut s,
            &["w1".into(), "w1".into(), "0".into(), "pi/2".into()],
        )
        .unwrap();
        crate::transform::trotate(
            &mut s,
            &[
                "w1".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "0".into(),
                "0".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::topology::polyline(
            &mut s,
            &[
                "w2".into(),
                "0".into(),
                "0".into(),
                "10".into(),
                "0".into(),
                "0".into(),
                "-10".into(),
                "25".into(),
                "0".into(),
                "-10".into(),
                "15".into(),
                "0".into(),
                "0".into(),
            ],
        )
        .unwrap();
        crate::boptest::wire(&mut s, &["w".into(), "w1".into(), "w2".into()]).unwrap();
        crate::topology::mkplane(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::revol::revol(
            &mut s,
            &[
                "s".into(),
                "w".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "270".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "10".into(), "s_1".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 427289.0).abs() < 427289.0 * 1.0e-3,
            "area={area} expected 427289"
        );
    }

    /// A partial revolution of a polyline profile whose selected circular
    /// edge ends on coaxial planar side caps.
    #[test]
    fn partial_revolution_polyline_circle_edge_fillet_matches_reference_area_h6() {
        let mut s = Session::new();
        crate::topology::polyline(
            &mut s,
            &[
                "w".into(),
                "0".into(),
                "0".into(),
                "25".into(),
                "20".into(),
                "0".into(),
                "5".into(),
                "5".into(),
                "0".into(),
                "5".into(),
                "5".into(),
                "0".into(),
                "-5".into(),
                "20".into(),
                "0".into(),
                "-5".into(),
                "0".into(),
                "0".into(),
                "-25".into(),
                "0".into(),
                "0".into(),
                "25".into(),
            ],
        )
        .unwrap();
        crate::topology::mkplane(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::revol::revol(
            &mut s,
            &[
                "s".into(),
                "w".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "270".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "10".into(), "s_8".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 555915.0).abs() < 555915.0 * 1.0e-3,
            "area={area} expected 555915"
        );
    }

    /// Three convex straight edges meeting at a planar trihedral vertex on
    /// an ellipse-profile prism: the strips stop on a spherical corner patch.
    #[test]
    fn ellipse_prism_trihedral_corner_fillet_matches_reference_area() {
        let mut s = Session::new();
        crate::curves::ellipse(
            &mut s,
            &[
                "w1".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "15".into(),
                "10".into(),
            ],
        )
        .unwrap();
        crate::shapes::mkedge(&mut s, &["w1".into(), "w1".into(), "0".into(), "pi".into()])
            .unwrap();
        crate::topology::polyline(
            &mut s,
            &[
                "w2".into(),
                "-15".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "-5".into(),
                "0".into(),
                "15".into(),
                "0".into(),
                "0".into(),
            ],
        )
        .unwrap();
        crate::boptest::wire(&mut s, &["w".into(), "w1".into(), "w2".into()]).unwrap();
        crate::topology::mkplane(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::topology::prism(
            &mut s,
            &["s".into(), "w".into(), "2".into(), "0".into(), "10".into()],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_5".into(),
                "10".into(),
                "s_7".into(),
                "10".into(),
                "s_9".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 132307.0).abs() < 132307.0 * 1.0e-3,
            "area={area} expected 132307"
        );
    }

    /// Three convex straight edges of a partial cylinder wedge meeting at
    /// one vertex of its planar cap and side faces.
    #[test]
    fn cylinder_wedge_trihedral_corner_fillet_matches_reference_area() {
        let mut s = Session::new();
        crate::primitives::pcylinder(
            &mut s,
            &["s".into(), "50".into(), "100".into(), "90".into()],
        )
        .unwrap();
        crate::transform::trotate(
            &mut s,
            &[
                "s".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "90".into(),
            ],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_9".into(),
                "10".into(),
                "s_6".into(),
                "10".into(),
                "s_5".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 20843.5).abs() < 20843.5 * 1.0e-3,
            "area={area} expected 20843.5"
        );
    }

    /// Three convex straight edges at a corner of a partial sphere wedge
    /// with planar faces.
    #[test]
    fn sphere_wedge_trihedral_corner_fillet_matches_reference_area() {
        let mut s = Session::new();
        crate::shapes::psphere(
            &mut s,
            &[
                "s".into(),
                "15".into(),
                "-60".into(),
                "60".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::transform::trotate(
            &mut s,
            &[
                "s".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_9".into(),
                "10".into(),
                "s_6".into(),
                "10".into(),
                "s_5".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 134808.0).abs() < 134808.0 * 1.0e-3,
            "area={area} expected 134808"
        );
    }

    /// A sphere wedge reaching a pole has a collapsed pole edge at the free
    /// end of the axis edge; the trihedral corner blend skips that collapsed
    /// edge in the pole face loop and inserts its end arc there.
    #[test]
    fn sphere_pole_wedge_trihedral_corner_fillet_matches_reference_area() {
        let mut s = Session::new();
        crate::shapes::psphere(
            &mut s,
            &[
                "s".into(),
                "15".into(),
                "-90".into(),
                "60".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::transform::trotate(
            &mut s,
            &[
                "s".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_7".into(),
                "10".into(),
                "s_6".into(),
                "10".into(),
                "s_5".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 137076.0).abs() < 137076.0 * 1.0e-3,
            "area={area} expected 137076"
        );
    }

    /// A corner where a circular rim and two straight edges meet on a
    /// partial cylinder wedge: two planar faces and the cylindrical wall
    /// share a common vertex.
    #[test]
    fn cylinder_wedge_circle_corner_fillet_matches_reference_area() {
        let mut s = Session::new();
        crate::primitives::pcylinder(
            &mut s,
            &["s".into(), "50".into(), "100".into(), "90".into()],
        )
        .unwrap();
        crate::transform::trotate(
            &mut s,
            &[
                "s".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "270".into(),
            ],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_1".into(),
                "10".into(),
                "s_4".into(),
                "10".into(),
                "s_5".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 20559.5).abs() < 20559.5 * 1.0e-3,
            "area={area} expected 20559.5"
        );
    }

    /// A corner where the straight radial edge ends at the reflex axis
    /// vertex of a wide partial cylinder wedge: the free rail crosses past
    /// the adjacent radial edge and extends the third face loop.
    #[test]
    fn wide_cylinder_wedge_circle_corner_fillets_extend_reflex_vertex() {
        let mut s = Session::new();
        crate::primitives::pcylinder(
            &mut s,
            &["s".into(), "50".into(), "100".into(), "270".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_2".into(),
                "10".into(),
                "s_1".into(),
                "10".into(),
                "s_6".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 43467.9).abs() < 43467.9 * 1.0e-3,
            "area={area} expected 43467.9"
        );
    }

    /// The same reflex-vertex extension on a wide partial sphere wedge.
    #[test]
    fn wide_sphere_wedge_circle_corner_fillets_extend_reflex_vertex() {
        let mut s = Session::new();
        crate::shapes::psphere(
            &mut s,
            &[
                "s".into(),
                "15".into(),
                "-60".into(),
                "60".into(),
                "270".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_1".into(),
                "10".into(),
                "s_6".into(),
                "10".into(),
                "s_2".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 274895.0).abs() < 274895.0 * 1.0e-3,
            "area={area} expected 274895"
        );
    }

    /// A corner where two circular rims and one straight radial edge meet
    /// on a partial sphere wedge with two planar faces and the spherical
    /// wall.
    #[test]
    fn sphere_wedge_circle_corner_fillet_matches_reference_area_d5() {
        let mut s = Session::new();
        crate::shapes::psphere(
            &mut s,
            &[
                "s".into(),
                "15".into(),
                "-60".into(),
                "60".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::transform::trotate(
            &mut s,
            &[
                "s".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_2".into(),
                "10".into(),
                "s_1".into(),
                "10".into(),
                "s_6".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 134780.0).abs() < 134780.0 * 1.0e-3,
            "area={area} expected 134780"
        );
    }

    /// Two meridian rims and the axis edge meet at the pole of a partial
    /// sphere wedge, with the spherical wall as the third corner face.
    #[test]
    fn sphere_wedge_circle_corner_fillet_matches_reference_area_e4() {
        let mut s = Session::new();
        crate::shapes::psphere(
            &mut s,
            &[
                "s".into(),
                "15".into(),
                "-90".into(),
                "60".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::transform::trotate(
            &mut s,
            &[
                "s".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_2".into(),
                "10".into(),
                "s_7".into(),
                "10".into(),
                "s_4".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 134002.0).abs() < 134002.0 * 1.0e-3,
            "area={area} expected 134002"
        );
    }

    /// Sequential blends on adjacent box edges select the residual trimmed
    /// segment on the original support line after the first blend.
    #[test]
    fn sequential_blend_matches_trimmed_edges_on_the_support_line() {
        let mut s = Session::new();
        crate::commands::box_cmd(&mut s, &["s".into(), "5".into(), "5".into(), "5".into()])
            .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "1".into(),
                "s_6".into(),
                "0.5".into(),
                "s_10".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 146.393).abs() < 146.393 * 1.0e-2,
            "area {area} vs reference 146.393"
        );
    }

    /// A vertical corner edge of an oblique prism on a half-ellipse
    /// profile: the curved wall is a ruled extrusion, and the caps are
    /// oblique end faces of the rolling-ball cylinder.
    #[test]
    fn ellipse_prism_corner_fillet_matches_reference_area() {
        let mut s = Session::new();
        crate::curves::ellipse(
            &mut s,
            &[
                "w1".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "15".into(),
                "10".into(),
            ],
        )
        .unwrap();
        crate::shapes::mkedge(&mut s, &["w1".into(), "w1".into(), "0".into(), "pi".into()])
            .unwrap();
        crate::topology::polyline(
            &mut s,
            &[
                "w2".into(),
                "-15".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "-5".into(),
                "0".into(),
                "15".into(),
                "0".into(),
                "0".into(),
            ],
        )
        .unwrap();
        crate::boptest::wire(&mut s, &["w".into(), "w1".into(), "w2".into()]).unwrap();
        crate::topology::mkplane(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::topology::prism(
            &mut s,
            &["s".into(), "w".into(), "2".into(), "0".into(), "10".into()],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "10".into(), "s_1".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 133501.0).abs() < 133501.0 * 1.0e-3,
            "area={area} expected 133501"
        );
    }

    /// A cap-edge blend on a Bezier-profile prism: the third face is the
    /// curved extrusion wall, so the end arcs and the incident profile
    /// edges are trimmed against that face.
    #[test]
    fn bezier_prism_cap_edge_fillet_matches_reference_area() {
        let mut s = Session::new();
        let args: Vec<String> = [
            "w1", "5", "0", "0", "0", "20", "0", "0", "20", "5", "0", "25", "10", "0", "10", "20",
            "0",
        ]
        .iter()
        .map(|value| value.to_string())
        .collect();
        crate::polecurves::beziercurve(&mut s, &args).unwrap();
        crate::shapes::mkedge(&mut s, &["w1".into(), "w1".into()]).unwrap();
        crate::topology::polyline(
            &mut s,
            &[
                "w2".into(),
                "10".into(),
                "20".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
            ],
        )
        .unwrap();
        crate::boptest::wire(&mut s, &["w".into(), "w1".into(), "w2".into()]).unwrap();
        crate::topology::mkplane(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::topology::prism(
            &mut s,
            &["s".into(), "w".into(), "0".into(), "2".into(), "10".into()],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "10".into(), "s_6".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 107294.0).abs() < 107294.0 * 1.0e-3,
            "area={area} expected 107294"
        );
    }

    /// An axis edge of an apex cone wedge ends at the pole vertex, where
    /// the collapsed apex edge leaves the lateral loop; the trimmed cone
    /// face is measured by its loop boundary integral.
    #[test]
    fn apex_cone_wedge_axis_edge_fillet_matches_reference_area() {
        let mut s = Session::new();
        crate::primitives::pcone(
            &mut s,
            &[
                "s".into(),
                "50".into(),
                "0".into(),
                "120".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::transform::trotate(
            &mut s,
            &[
                "s".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "90".into(),
            ],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "10".into(), "s_7".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 12471.9).abs() < 12471.9 * 1.0e-3,
            "area={area} expected 12471.9"
        );
    }

    /// A straight edge between two planes ending on a torus wedge wall:
    /// the end arc is the cylinder-torus intersection tracked on the third
    /// face.
    #[test]
    fn torus_wedge_straight_edge_fillet_matches_reference_area() {
        let mut s = Session::new();
        crate::shapes::ptorus(
            &mut s,
            &[
                "s".into(),
                "20".into(),
                "5".into(),
                "0".into(),
                "160".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "10".into(), "s_8".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 124586.0).abs() < 124586.0 * 1.0e-3,
            "area={area} expected 124586"
        );
    }

    /// The pyramid edge fillet exercises an acute dihedral angle on a
    /// non-rectangular wedge body.
    #[test]
    fn pyramid_edge_fillet_matches_reference_area() {
        let mut s = Session::new();
        crate::primitives::wedge(
            &mut s,
            &[
                "s".into(),
                "10".into(),
                "7".into(),
                "10".into(),
                "5".into(),
                "5".into(),
                "5".into(),
                "5".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "5".into(), "s_2".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 27107.8).abs() < 27107.8 * 1.0e-2,
            "area {area} vs reference 27107.8"
        );
    }

    /// A straight corner edge on a restored stepped block: the rolling
    /// ball contact falls past the short radial edge ending at each end,
    /// so the third faces keep the old vertices with extension edges.
    #[test]
    fn restored_block_corner_fillet_extends_past_short_radial_edge() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("CFI_e5678fil.rle");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "e".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "5".into(), "s_4".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 64521.3).abs() < 64521.3 * 1.0e-3,
            "area={area} expected 64521.3"
        );
    }

    /// A restored two-cylinder corner edge: the extended rail ends on a
    /// circular adjacent edge, so the extension edge follows that circle
    /// carrier instead of cutting a chord across the cylinder face.
    #[test]
    fn restored_cylinder_corner_fillet_extends_along_circular_edge() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("CFI_i1234fis.rle");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "e".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "5".into(), "s_3".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 61058.6).abs() < 61058.6 * 1.0e-3,
            "area={area} expected 61058.6"
        );
    }

    /// The same restored two-cylinder body with two adjacent corner edges:
    /// the second circular rim fillet ends on the first fillet cylinder,
    /// where the torus and third surface are tangent at one rail contact,
    /// so the intersection arc traces back from the transverse end.
    #[test]
    fn restored_cylinder_corner_sequential_fillets_meet_on_tangent_cylinder() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("CFI_i1234fis.rle");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "e".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "5".into(),
                "s_3".into(),
                "5".into(),
                "s_1".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 60665.6).abs() < 60665.6 * 1.0e-3,
            "area={area} expected 60665.6"
        );
    }

    /// A closed circular rim on a cylinder face that carries additional
    /// feature loops from a side opening: the rim patch rebuilds only the
    /// rim loop and preserves the wall face's other loops.
    #[test]
    fn restored_pierced_cylinder_rim_fillet_preserves_extra_wall_loops() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("CFI_6_i12fhh.rle");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "3".into(), "s_1".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 599.597).abs() < 599.597 * 1.0e-3,
            "area={area} expected 599.597"
        );
    }

    /// A circular rim between a plane cap and a cone whose stored semi-angle
    /// is negative: the support frame is normalized to the opposite axis
    /// and positive half-angle before solving the section.
    #[test]
    fn restored_obtuse_cone_rim_fillet_normalizes_negative_semi_angle() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("CFI_6_b12fgt.rle");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "8".into(), "s_7".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 4237.39).abs() < 4237.39 * 1.0e-3,
            "area={area} expected 4237.39"
        );
    }

    /// Three straight planar edges meeting at one vertex with two convex
    /// edges and one concave edge: the corner patch is a torus tangent to
    /// the two convex strips and the concave strip.
    #[test]
    fn mixed_planar_trihedral_corner_on_cylinder_wedge_matches_reference_area() {
        let mut s = Session::new();
        crate::primitives::pcylinder(
            &mut s,
            &["s".into(), "50".into(), "100".into(), "270".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_9".into(),
                "10".into(),
                "s_6".into(),
                "10".into(),
                "s_5".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 44513.5).abs() < 44513.5 * 1.0e-3,
            "area={area} expected 44513.5"
        );
    }

    /// The same mixed planar corner on a rotated conical wedge, and on an
    /// unrotated frustum whose trimmed lateral cone loop is measured by
    /// its handedness-aware boundary integral.
    #[test]
    fn mixed_planar_trihedral_corner_on_cone_wedge_matches_reference_area() {
        for (angle, rotate, expected) in [(90.0, true, 42198.1), (270.0, false, 89830.3)] {
            let mut s = Session::new();
            crate::primitives::pcone(
                &mut s,
                &[
                    "s".into(),
                    "90".into(),
                    "40".into(),
                    "150".into(),
                    angle.to_string(),
                ],
            )
            .unwrap();
            if rotate {
                crate::transform::trotate(
                    &mut s,
                    &[
                        "s".into(),
                        "0".into(),
                        "0".into(),
                        "0".into(),
                        "0".into(),
                        "0".into(),
                        "1".into(),
                        "90".into(),
                    ],
                )
                .unwrap();
            }
            explode(&mut s, &["s".into(), "E".into()]).unwrap();
            blend(
                &mut s,
                &[
                    "result".into(),
                    "s".into(),
                    "10".into(),
                    "s_9".into(),
                    "10".into(),
                    "s_6".into(),
                    "10".into(),
                    "s_5".into(),
                ],
            )
            .unwrap();
            let body = s.shape("result").unwrap();
            let area = ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t())
                .unwrap();
            assert!(
                (area - expected).abs() < expected * 1.0e-3,
                "angle={angle} area={area} expected={expected}"
            );
        }
    }

    /// A parabolic prism cap edge (an open curved edge between the planar cap
    /// and the extruded wall) uses the generic rolling ball section strip and
    /// trims both adjacent faces and the planar end faces.
    #[test]
    fn parabola_prism_cap_edge_fillet_matches_reference_area() {
        let mut s = Session::new();
        let parabola: Vec<String> = ["w1", "0", "0", "0", "1", "0", "0", "0", "0", "1", "50"]
            .iter()
            .map(|value| value.to_string())
            .collect();
        crate::curves::parabola(&mut s, &parabola).unwrap();
        crate::shapes::mkedge(
            &mut s,
            &["w1".into(), "w1".into(), "-100".into(), "100".into()],
        )
        .unwrap();
        crate::topology::polyline(
            &mut s,
            &[
                "w2".into(),
                "0".into(),
                "-100".into(),
                "50".into(),
                "0".into(),
                "100".into(),
                "50".into(),
            ],
        )
        .unwrap();
        crate::boptest::wire(&mut s, &["w".into(), "w1".into(), "w2".into()]).unwrap();
        crate::topology::mkplane(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::topology::prism(
            &mut s,
            &[
                "s".into(),
                "w".into(),
                "20".into(),
                "0".into(),
                "100".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "1000".into(), "s_4".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 5.39801e6).abs() < 5.39801e6 * 1.0e-3,
            "area={area} expected 5.39801e6"
        );
    }

    /// A closed elliptical prism rim closes into a shell-only fillet band on
    /// a shell input while preserving the shell (not adding a solid).
    #[test]
    fn restored_revolved_curved_profile_rim_fillet_matches_reference_area() {
        let mut s = Session::new();
        crate::curves::ellipse(
            &mut s,
            &[
                "w1".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "15".into(),
                "10".into(),
            ],
        )
        .unwrap();
        crate::shapes::mkedge(
            &mut s,
            &["w1".into(), "w1".into(), "0".into(), "pi/2".into()],
        )
        .unwrap();
        crate::transform::trotate(
            &mut s,
            &[
                "w1".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "0".into(),
                "0".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::topology::polyline(
            &mut s,
            &[
                "w2".into(),
                "15".into(),
                "0".into(),
                "0".into(),
                "25".into(),
                "0".into(),
                "-10".into(),
                "0".into(),
                "0".into(),
                "-10".into(),
                "0".into(),
                "0".into(),
                "10".into(),
            ],
        )
        .unwrap();
        crate::orientation::orientation(&mut s, &["w2".into(), "R".into()]).unwrap();
        crate::boptest::wire(&mut s, &["w".into(), "w1".into(), "w2".into()]).unwrap();
        crate::revol::revol(
            &mut s,
            &[
                "s".into(),
                "w".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "360".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "10".into(), "s_4".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        assert_eq!(body.topo().len_solids(), 0);
        assert_eq!(body.topo().len_shells(), 1);
        let shell_faces = body.topo().shell_faces(ocad_topo::ShellId(0)).unwrap();
        let t = crate::bodies::t();
        let mut area = 0.0;
        for face_use in shell_faces {
            area += ocad_topoalgo::face_area(&body, face_use, &t).unwrap();
        }
        assert!(
            (area - 447106.0).abs() < 447106.0 * 1.0e-3,
            "area={area} expected 447106"
        );
        let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    /// A curved meridian edge on a partial torus wedge whose fillet rails leave
    /// the edge past its top end and one rail lands on the extension of the
    /// third face's radial edge.
    #[test]
    fn partial_torus_curved_edge_fillet_matches_reference_area() {
        let mut s = Session::new();
        crate::shapes::ptorus(
            &mut s,
            &[
                "s".into(),
                "20".into(),
                "5".into(),
                "0".into(),
                "160".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "10".into(), "s_4".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        assert_eq!(body.topo().len_faces(), 6);
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 125078.0).abs() < 125078.0 * 1.0e-3,
            "area={area} expected 125078"
        );
    }

    /// A closed curved rim on a partial torus wedge: the torus lateral seam
    /// bounds the rolling rail and the rim's convexity follows the local
    /// coedge directions, not the loop-centroid projection.
    #[test]
    fn partial_torus_closed_rim_fillet_matches_reference_area() {
        let mut s = Session::new();
        crate::shapes::ptorus(&mut s, &["s".into(), "20".into(), "5".into(), "270".into()])
            .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "10".into(), "s_2".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 310413.0).abs() < 310413.0 * 1.0e-3,
            "area={area} expected 310413"
        );
    }

    /// The curved cap edge of a Bezier-profile prism reaches slightly outside
    /// the extrusion surface's basis parameter range at its ends.
    #[test]
    fn bezier_prism_curved_cap_edge_fillet_matches_reference_area() {
        let mut s = Session::new();
        let args: Vec<String> = [
            "w1", "5", "0", "0", "0", "20", "0", "0", "20", "5", "0", "25", "10", "0", "10", "20",
            "0",
        ]
        .iter()
        .map(|value| value.to_string())
        .collect();
        crate::polecurves::beziercurve(&mut s, &args).unwrap();
        crate::shapes::mkedge(&mut s, &["w1".into(), "w1".into()]).unwrap();
        crate::topology::polyline(
            &mut s,
            &[
                "w2".into(),
                "10".into(),
                "20".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
            ],
        )
        .unwrap();
        crate::boptest::wire(&mut s, &["w".into(), "w1".into(), "w2".into()]).unwrap();
        crate::topology::mkplane(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::topology::prism(
            &mut s,
            &["s".into(), "w".into(), "0".into(), "2".into(), "10".into()],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "10".into(), "s_4".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 106867.0).abs() < 106867.0 * 1.0e-3,
            "area={area} expected 106867"
        );
    }

    /// Closed intersection loops between two cylinder walls: neither side is
    /// planar, so the rim face with the surface seam is the wall face and the
    /// other cylinder face carries the second rail.
    #[test]
    fn cylinder_cut_closed_rim_fillets_match_reference_areas() {
        for (edge_name, expected) in [("s_1", 72564.2), ("s_4", 72440.6)] {
            let mut s = Session::new();
            crate::primitives::pcylinder(&mut s, &["s1".into(), "5".into(), "15".into()]).unwrap();
            crate::primitives::pcylinder(&mut s, &["s2".into(), "3".into(), "15".into()]).unwrap();
            crate::transform::trotate(
                &mut s,
                &[
                    "s2".into(),
                    "0".into(),
                    "0".into(),
                    "0".into(),
                    "1".into(),
                    "0".into(),
                    "0".into(),
                    "90".into(),
                ],
            )
            .unwrap();
            crate::transform::ttranslate(
                &mut s,
                &["s2".into(), "0".into(), "7".into(), "7".into()],
            )
            .unwrap();
            crate::transform::ttranslate(
                &mut s,
                &["s1".into(), "s2".into(), "5".into(), "5".into(), "0".into()],
            )
            .unwrap();
            crate::booleans::bcut(&mut s, &["s".into(), "s1".into(), "s2".into()]).unwrap();
            crate::transform::tscale(
                &mut s,
                &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
            )
            .unwrap();
            crate::shapes::nexplode(&mut s, &["s".into(), "e".into()]).unwrap();
            blend(
                &mut s,
                &["result".into(), "s".into(), "5".into(), edge_name.into()],
            )
            .unwrap();
            let body = s.shape("result").unwrap();
            let area = ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t())
                .unwrap();
            assert!(
                (area - expected).abs() < expected * 1.0e-2,
                "{edge_name}: area={area} expected={expected}"
            );
        }
    }

    /// A restored swept solid stored with inverted shell orientation:
    /// the fillet must preserve its input orientation sign, and the checker
    /// accepts the closed non-zero-volume solid the way the reference does.
    #[test]
    fn restored_inverted_sweep_edge_fillet_matches_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("8_I1.draw");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "20".into(), "s_2".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let t = crate::bodies::t();
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t).unwrap();
        assert!(
            volume < 0.0,
            "inverted input orientation not preserved: {volume}"
        );
        let area = ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &t).unwrap();
        assert!(
            (area - 263402.0).abs() < 263402.0 * 1.0e-2,
            "area={area} expected 263402"
        );
        let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    /// Three curved-edge fillet strips meeting at a convex torus-wedge
    /// corner: the corner ball is solved numerically against the torus and
    /// the two planes, and a spherical corner patch closes the strips.
    #[test]
    fn partial_torus_trihedral_corner_fillets_match_reference_area() {
        let mut s = Session::new();
        crate::shapes::ptorus(
            &mut s,
            &[
                "s".into(),
                "10".into(),
                "10".into(),
                "0".into(),
                "45".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_4".into(),
                "10".into(),
                "s_8".into(),
                "10".into(),
                "s_3".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 101890.0).abs() < 101890.0 * 1.0e-2,
            "area={area} expected 101890"
        );
    }

    /// A three-edge corner on a partial cone wedge mixes a circular cone
    /// rim with two straight edges on the cone and planar faces; the cone
    /// edge takes the generic rolling-ball strip path.
    #[test]
    fn partial_cone_trihedral_corner_fillets_match_reference_area() {
        let mut s = Session::new();
        crate::primitives::pcone(
            &mut s,
            &[
                "s".into(),
                "90".into(),
                "40".into(),
                "150".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::transform::trotate(
            &mut s,
            &[
                "s".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "270".into(),
            ],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_3".into(),
                "10".into(),
                "s_2".into(),
                "10".into(),
                "s_7".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 40663.6).abs() < 40663.6 * 1.0e-2,
            "area={area} expected 40663.6"
        );
    }

    /// A restored glued block whose selected edge ends at a five-edge vertex:
    /// the fillet cut crosses the fan faces between the two support faces.
    #[test]
    fn restored_high_valence_planar_end_fan_matches_reference_area() {
        for (file, expected) in [("CFI_8_e1_fhw.rle", 33506.8), ("CFI_5_i12fgn.rle", 24551.4)] {
            let Some(root) = crate::corpus::data_root() else {
                return;
            };
            let path = root.join("brep").join(file);
            if !path.exists() {
                continue;
            }
            let mut s = Session::new();
            crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
                .unwrap();
            crate::transform::tscale(
                &mut s,
                &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
            )
            .unwrap();
            explode(&mut s, &["s".into(), "E".into()]).unwrap();
            blend(
                &mut s,
                &["result".into(), "s".into(), "5".into(), "s_2".into()],
            )
            .unwrap();
            let body = s.shape("result").unwrap();
            let area = ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t())
                .unwrap();
            assert!(
                (area - expected).abs() < expected * 1.0e-2,
                "{file}: area={area} expected={expected}"
            );
        }
    }

    /// Trihedral corners whose three selected edges do not all convexly
    /// meet: one concave edge with two convex ones, and a revolved wire
    /// whose third face is not planar.
    #[test]
    fn mixed_convexity_trihedral_corners_match_reference_areas() {
        let mut s = Session::new();
        crate::shapes::ptorus(
            &mut s,
            &[
                "s".into(),
                "20".into(),
                "5".into(),
                "0".into(),
                "160".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_4".into(),
                "10".into(),
                "s_1".into(),
                "10".into(),
                "s_5".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 124044.0).abs() < 124044.0 * 1.0e-2,
            "partial torus mixed corner: area={area} expected 124044"
        );

        let mut s = Session::new();
        let mut args: Vec<String> = vec!["w".into()];
        for value in [
            "0", "0", "25", "20", "0", "5", "5", "0", "5", "5", "0", "-5", "20", "0", "-5", "0",
            "0", "-25", "0", "0", "25",
        ] {
            args.push(value.into());
        }
        crate::topology::polyline(&mut s, &args).unwrap();
        crate::topology::mkplane(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::revol::revol(
            &mut s,
            &[
                "s".into(),
                "w".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "270".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_8".into(),
                "10".into(),
                "s_10".into(),
                "10".into(),
                "s_13".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 554732.0).abs() < 554732.0 * 1.0e-2,
            "revolved wire mixed corner: area={area} expected 554732"
        );
    }

    /// A restored box with a cylindrical cut whose convex trihedral corner
    /// joins an elliptical intersection edge to planar edges: the analytic
    /// corner path declines it and the generic rolling-strip patch closes it.
    #[test]
    fn restored_convex_curved_faces_corner_fillet_matches_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("CFI_c1234fig.rle");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "5".into(),
                "s_4".into(),
                "5".into(),
                "s_2".into(),
                "5".into(),
                "s_12".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 61832.4).abs() < 61832.4 * 1.0e-2,
            "restored convex curved corner: area={area} expected 61832.4"
        );
    }

    /// A six-edge vertex on a restored solid: the patched corner fan has one
    /// strip per edge and as many Coons quads around a shared center point.
    #[test]
    fn restored_high_valence_curved_corner_fillet_matches_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("CCV_1_i12gsl.rle");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        crate::transform::trotate(
            &mut s,
            &[
                "s".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "-85".into(),
            ],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_22".into(),
                "10".into(),
                "s_20".into(),
                "10".into(),
                "s_25".into(),
                "10".into(),
                "s_16".into(),
                "10".into(),
                "s_15".into(),
                "10".into(),
                "s_18".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 177551.0).abs() < 177551.0 * 1.0e-2,
            "restored high valence corner: area={area} expected 177551"
        );
    }

    /// An open curved edge whose end arc crosses the strip surface just beyond
    /// its base parameter span needs the extended strip attempt, not the
    /// zero-margin one.
    #[test]
    fn restored_curved_edge_end_arc_uses_extended_strip_matches_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("G5678.draw");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "5".into(), "s_6".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 67334.8).abs() < 67334.8 * 1.0e-2,
            "restored curved end arc: area={area} expected 67334.8"
        );
    }

    /// Two convex edges meeting at one vertex of a curved prism: the strips
    /// are trimmed by a traced mitre seam, with an extra cut curve on the
    /// face beyond the third edge when the two outer rails meet it apart.
    #[test]
    #[ignore = "slow: about a minute or more in debug; run with cargo xtask ci --full"]
    fn two_edge_curved_prism_corners_match_reference_areas() {
        let mut s = Session::new();
        let args: Vec<String> = [
            "w1", "5", "0", "0", "0", "20", "0", "0", "20", "5", "0", "25", "10", "0", "10", "20",
            "0",
        ]
        .iter()
        .map(|value| value.to_string())
        .collect();
        crate::polecurves::beziercurve(&mut s, &args).unwrap();
        crate::shapes::mkedge(&mut s, &["w1".into(), "w1".into()]).unwrap();
        crate::topology::polyline(
            &mut s,
            &[
                "w2".into(),
                "10".into(),
                "20".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
            ],
        )
        .unwrap();
        crate::boptest::wire(&mut s, &["w".into(), "w1".into(), "w2".into()]).unwrap();
        crate::topology::mkplane(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::topology::prism(
            &mut s,
            &["s".into(), "w".into(), "0".into(), "2".into(), "10".into()],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_6".into(),
                "10".into(),
                "s_1".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 105974.0).abs() < 105974.0 * 1.0e-2,
            "bezier prism two-edge corner: area={area} expected 105974"
        );

        let mut s = Session::new();
        let parabola: Vec<String> = ["w1", "0", "0", "0", "1", "0", "0", "0", "0", "1", "50"]
            .iter()
            .map(|value| value.to_string())
            .collect();
        crate::curves::parabola(&mut s, &parabola).unwrap();
        crate::shapes::mkedge(
            &mut s,
            &["w1".into(), "w1".into(), "-100".into(), "100".into()],
        )
        .unwrap();
        crate::topology::polyline(
            &mut s,
            &[
                "w2".into(),
                "0".into(),
                "-100".into(),
                "50".into(),
                "0".into(),
                "100".into(),
                "50".into(),
            ],
        )
        .unwrap();
        crate::boptest::wire(&mut s, &["w".into(), "w1".into(), "w2".into()]).unwrap();
        crate::topology::mkplane(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::topology::prism(
            &mut s,
            &[
                "s".into(),
                "w".into(),
                "20".into(),
                "0".into(),
                "100".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_2".into(),
                "10".into(),
                "s_6".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 4_895_180.0).abs() < 4_895_180.0 * 1.0e-2,
            "parabola prism two-edge corner: area={area} expected 4895180"
        );
    }

    /// Three selected edges on a curved prism: a three-strip corner patch at
    /// one vertex, a two-edge mitre at the far vertex they share, and a free
    /// end arc at the remaining vertical edge end.
    #[test]
    #[ignore = "slow: about a minute or more in debug; run with cargo xtask ci --full"]
    fn multi_edge_curved_prism_corners_match_reference_areas() {
        let mut s = Session::new();
        let args: Vec<String> = [
            "w1", "5", "0", "0", "0", "20", "0", "0", "20", "5", "0", "25", "10", "0", "10", "20",
            "0",
        ]
        .iter()
        .map(|value| value.to_string())
        .collect();
        crate::polecurves::beziercurve(&mut s, &args).unwrap();
        crate::shapes::mkedge(&mut s, &["w1".into(), "w1".into()]).unwrap();
        crate::topology::polyline(
            &mut s,
            &[
                "w2".into(),
                "10".into(),
                "20".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
            ],
        )
        .unwrap();
        crate::boptest::wire(&mut s, &["w".into(), "w1".into(), "w2".into()]).unwrap();
        crate::topology::mkplane(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::topology::prism(
            &mut s,
            &["s".into(), "w".into(), "0".into(), "2".into(), "10".into()],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_4".into(),
                "10".into(),
                "s_1".into(),
                "10".into(),
                "s_6".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 104367.0).abs() < 104367.0 * 1.0e-2,
            "bezier prism three-edge corner: area={area} expected 104367"
        );

        let mut s = Session::new();
        let parabola: Vec<String> = ["w1", "0", "0", "0", "1", "0", "0", "0", "0", "1", "50"]
            .iter()
            .map(|value| value.to_string())
            .collect();
        crate::curves::parabola(&mut s, &parabola).unwrap();
        crate::shapes::mkedge(
            &mut s,
            &["w1".into(), "w1".into(), "-100".into(), "100".into()],
        )
        .unwrap();
        crate::topology::polyline(
            &mut s,
            &[
                "w2".into(),
                "0".into(),
                "-100".into(),
                "50".into(),
                "0".into(),
                "100".into(),
                "50".into(),
            ],
        )
        .unwrap();
        crate::boptest::wire(&mut s, &["w".into(), "w1".into(), "w2".into()]).unwrap();
        crate::topology::mkplane(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::topology::prism(
            &mut s,
            &[
                "s".into(),
                "w".into(),
                "20".into(),
                "0".into(),
                "100".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_4".into(),
                "10".into(),
                "s_6".into(),
                "10".into(),
                "s_1".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 4_895_060.0).abs() < 4_895_060.0 * 1.0e-2,
            "parabola prism three-edge corner: area={area} expected 4895060"
        );

        let mut s = Session::new();
        let bspline: Vec<String> = [
            "w1", "3", "2", "-1.0", "4", "1.0", "4", "0", "0", "0", "1", "2", "10", "0", "1", "4",
            "6", "0", "1", "10", "0", "0", "1",
        ]
        .iter()
        .map(|value| value.to_string())
        .collect();
        crate::polecurves::bsplinecurve(&mut s, &bspline).unwrap();
        crate::shapes::mkedge(&mut s, &["w1".into(), "w1".into()]).unwrap();
        crate::topology::polyline(
            &mut s,
            &[
                "w2".into(),
                "10".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
            ],
        )
        .unwrap();
        crate::boptest::wire(&mut s, &["w".into(), "w1".into(), "w2".into()]).unwrap();
        crate::topology::mkplane(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::topology::prism(
            &mut s,
            &["s".into(), "w".into(), "0".into(), "2".into(), "10".into()],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "5".into(),
                "s_4".into(),
                "5".into(),
                "s_6".into(),
                "5".into(),
                "s_2".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 32438.8).abs() < 32438.8 * 1.0e-2,
            "bspline prism three-edge corner: area={area} expected 32438.8"
        );
    }

    /// A closed loop of four selected edges around a cylindrical face: every
    /// vertex is a two-edge mitre and every strip has a corner at both ends.
    #[test]
    fn restored_cylinder_loop_fillet_matches_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("CFI_f1234fim.rle");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "5".into(),
                "s_5".into(),
                "5".into(),
                "s_4".into(),
                "5".into(),
                "s_6".into(),
                "5".into(),
                "s_7".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 60404.6).abs() < 60404.6 * 1.0e-2,
            "restored cylinder loop: area={area} expected 60404.6"
        );
    }

    /// A closed loop of four concave edges around a cylindrical face where
    /// the third edge at each vertex turns the other way: each corner is a
    /// three-sided patch bounded by the two strip sections, a bridge on the
    /// common face, and the trimmed third edge.
    #[test]
    fn restored_cylinder_ring_tri_corners_match_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("CFI_f5678fin.rle");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "5".into(),
                "s_4".into(),
                "5".into(),
                "s_5".into(),
                "5".into(),
                "s_6".into(),
                "5".into(),
                "s_7".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 65009.8).abs() < 65009.8 * 1.0e-2,
            "restored cylinder ring: area={area} expected 65009.8"
        );
    }

    /// A convex and a concave edge meeting at one vertex: the strip matching
    /// the third edge's convexity stops at its section, the other runs to the
    /// third edge, and three quad patches fill the corner.
    #[test]
    fn restored_mixed_convexity_two_edge_knee_matches_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("CFI_h5678fir.rle");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "5".into(),
                "s_3".into(),
                "5".into(),
                "s_1".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 98102.8).abs() < 98102.8 * 1.0e-2,
            "restored mixed two-edge knee: area={area} expected 98102.8"
        );
    }

    #[test]
    fn restored_two_edge_curved_corner_fillet_matches_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("CCV_1_c12gsf.rle");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "0.2".into(),
                "s_2".into(),
                "0.2".into(),
                "s_1".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 11.5416).abs() < 11.5416 * 1.0e-2,
            "restored two-edge curved corner: area={area} expected 11.5416"
        );
    }

    fn shell_surface_area(body: &ocad_brep::Body) -> f64 {
        let t = crate::bodies::t();
        body.topo()
            .shell_faces(ocad_topo::ShellId(0))
            .unwrap()
            .iter()
            .map(|face_use| ocad_topoalgo::face_area(body, face_use, &t).unwrap())
            .sum()
    }

    /// An open shell whose selected edge runs on smoothly through tangent
    /// neighbours with changing support faces: the fillet propagates along
    /// the whole four-edge chain between the free boundary corners.
    #[test]
    fn restored_open_smooth_chain_free_boundary_matches_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("4_K1(hlacg01).draw");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        crate::transform::tscale(
            &mut s,
            &[
                "s".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1000".into(),
            ],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "2.5".into(), "s_6".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area = shell_surface_area(&body);
        assert!(
            (area - 1497.77).abs() < 1497.77 * 1.0e-2,
            "open smooth chain: area={area} expected 1497.77"
        );
        let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    /// A closed smooth spine chain crossing two neighbour face pairs: the
    /// propagated fillet closes the loop with one strip per support pair.
    #[test]
    fn restored_closed_smooth_chain_matches_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("4_M1(hlacg04).draw");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        crate::transform::tscale(
            &mut s,
            &[
                "s".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1000".into(),
            ],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "11".into(), "s_6".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area = shell_surface_area(&body);
        assert!(
            (area - 15530.0).abs() < 15530.0 * 1.0e-2,
            "closed smooth chain: area={area} expected 15530"
        );
        let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    /// A nine-edge open smooth chain whose support faces change at every
    /// vertex: the chain walker propagates through the smooth vertices and
    /// trims each neighbour edge at the rail exits.
    #[test]
    fn restored_open_smooth_chain_multi_face_matches_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("4_O1(hlacg06).draw");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        crate::transform::tscale(
            &mut s,
            &[
                "s".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1000".into(),
            ],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "0.5".into(), "s_25".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area = shell_surface_area(&body);
        assert!(
            (area - 2929.37).abs() < 2929.37 * 1.0e-2,
            "multi-face smooth chain: area={area} expected 2929.37"
        );
        let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    /// A restored solid whose circular rim is split into two tangent edges:
    /// the propagation closes the contour and fillets the whole rim.
    #[test]
    fn restored_solid_split_edge_rim_matches_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("CFI_6_i12fhh.rle");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "2.5".into(), "s_6".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 638.478).abs() < 638.478 * 1.0e-2,
            "split edge rim: area={area} expected 638.478"
        );
        let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    /// A single open curved edge whose free-boundary end meets a trihedral
    /// nonplanar third face: the strip end arc is inserted into that face.
    #[test]
    fn restored_nonplanar_third_face_chain_matches_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("8_B1.draw");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        crate::transform::tscale(
            &mut s,
            &[
                "s".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1000".into(),
            ],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "150".into(), "s_1".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area = shell_surface_area(&body);
        assert!(
            (area - 1.77169e6).abs() < 1.77169e6 * 1.0e-2,
            "nonplanar third face chain: area={area} expected 1.77169e6"
        );
        let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    /// A partial revolution of an elliptical profile whose three selected
    /// edges meet through a tangent chain at the pole: the chain consumes
    /// the later line edge and the rebuilt solid stays within the reference
    /// area tolerance.
    #[test]
    fn revolved_ellipse_three_edge_chain_matches_reference_area() {
        let mut s = Session::new();
        crate::curves::ellipse(
            &mut s,
            &[
                "w1".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "15".into(),
                "10".into(),
            ],
        )
        .unwrap();
        crate::shapes::mkedge(
            &mut s,
            &["w1".into(), "w1".into(), "0".into(), "pi/2".into()],
        )
        .unwrap();
        crate::transform::trotate(
            &mut s,
            &[
                "w1".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "0".into(),
                "0".into(),
                "90".into(),
            ],
        )
        .unwrap();
        crate::topology::polyline(
            &mut s,
            &[
                "w2".into(),
                "0".into(),
                "0".into(),
                "10".into(),
                "0".into(),
                "0".into(),
                "-10".into(),
                "25".into(),
                "0".into(),
                "-10".into(),
                "15".into(),
                "0".into(),
                "0".into(),
            ],
        )
        .unwrap();
        crate::boptest::wire(&mut s, &["w".into(), "w1".into(), "w2".into()]).unwrap();
        crate::topology::mkplane(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::revol::revol(
            &mut s,
            &[
                "s".into(),
                "w".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "270".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_1".into(),
                "10".into(),
                "s_4".into(),
                "10".into(),
                "s_9".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 425726.0).abs() < 425726.0 * 1.0e-2,
            "area={area} expected 425726"
        );
        let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    /// A restored pipe fused into a box face: the closed circular rim is
    /// filleted between a plane and a closed rational B-spline pipe wall;
    /// the section contacts stay in the tangent-normal plane.
    #[test]
    fn restored_closed_rim_on_pipe_wall_matches_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("CFI_6_g12fhd.rle");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "1".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "6".into(), "s_13".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area = shell_surface_area(&body);
        assert!(
            (area - 4838.12).abs() < 4838.12 * 1.0e-2,
            "closed curved rim: area={area} expected 4838.12"
        );
        let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    /// An open shell with a curved corner edge: one support side edge ends
    /// before the rail contact, so the trim closes the gap with a shared
    /// connector edge and the result follows the reference area.
    #[test]
    fn restored_open_shell_boundary_connector_matches_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("8_J1.draw");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        crate::transform::tscale(
            &mut s,
            &[
                "s".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1000".into(),
            ],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "50".into(), "s_3".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area = shell_surface_area(&body);
        assert!(
            (area - 1.65112e6).abs() < 1.65112e6 * 1.0e-2,
            "open shell boundary connector: area={area} expected 1.65112e6"
        );
        let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    /// A second blend selects an edge created by the first: the result
    /// face and edge storage must follow the reference shell-block walk so
    /// `explode E` names the same arc.
    #[test]
    fn box_sequential_blend_edge_order_matches_reference_area() {
        let mut s = Session::new();
        crate::commands::box_cmd(&mut s, &["b".into(), "5".into(), "5".into(), "5".into()])
            .unwrap();
        explode(&mut s, &["b".into(), "E".into()]).unwrap();
        blend(&mut s, &["s".into(), "b".into(), "2".into(), "b_6".into()]).unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "2".into(), "s_10".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 133.982).abs() < 0.01,
            "sequential box blend: area={area} expected 133.982"
        );
    }

    /// The reference tangent-chain walk also orders a restored solid's
    /// first blend so a follow-up blend on three exploded edges selects the
    /// same arcs and cylinders.
    #[test]
    fn restored_sequential_blend_edge_order_matches_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("CCV_1_o12gsr.rle");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "tmp".into()])
            .unwrap();
        explode(&mut s, &["tmp".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["s".into(), "tmp".into(), "5".into(), "tmp_5".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_1".into(),
                "10".into(),
                "s_5".into(),
                "10".into(),
                "s_7".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area = shell_surface_area(&body);
        assert!(
            (area - 6483.21).abs() < 6483.21 * 1.0e-2,
            "restored sequential blend: area={area} expected 6483.21"
        );
        let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    /// A fused cylinder's result shell-block walk controls the edge names
    /// used by a follow-up blend on the intersection circle.
    #[test]
    fn fused_cylinder_edge_order_matches_reference_area() {
        let mut s = Session::new();
        crate::commands::box_cmd(&mut s, &["b".into(), "5".into(), "5".into(), "5".into()])
            .unwrap();
        explode(&mut s, &["b".into(), "E".into()]).unwrap();
        blend(&mut s, &["b".into(), "b".into(), "1".into(), "b_6".into()]).unwrap();
        crate::primitives::pcylinder(&mut s, &["c".into(), "1".into(), "10".into()]).unwrap();
        crate::transform::ttranslate(
            &mut s,
            &["c".into(), "2.5".into(), "2.5".into(), "2.5".into()],
        )
        .unwrap();
        crate::booleans::bfuse(&mut s, &["s".into(), "c".into(), "b".into()]).unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "1".into(), "s_2".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 192.343).abs() < 192.343 * 1.0e-2,
            "fused cylinder blend: area={area} expected 192.343"
        );
    }

    /// A selected top arc tangent to two straight top edges must run the
    /// smooth-chain pass so both tangent continuations are rounded too.
    #[test]
    fn fused_box_cylinder_tangent_chain_blend_matches_reference_area() {
        let mut s = Session::new();
        crate::commands::box_cmd(
            &mut s,
            &[
                "b".into(),
                "-50".into(),
                "-50".into(),
                "0".into(),
                "100".into(),
                "100".into(),
                "100".into(),
            ],
        )
        .unwrap();
        crate::primitives::pcylinder(&mut s, &["cyl".into(), "30".into(), "105".into()]).unwrap();
        crate::transform::ttranslate(&mut s, &["cyl".into(), "0".into(), "0".into(), "10".into()])
            .unwrap();
        crate::booleans::bfuse(&mut s, &["tmp".into(), "b".into(), "cyl".into()]).unwrap();
        explode(&mut s, &["tmp".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["resultat".into(), "tmp".into(), "10".into(), "tmp_3".into()],
        )
        .unwrap();
        explode(&mut s, &["resultat".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "resultat".into(),
                "15".into(),
                "resultat_5".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area =
            ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        assert!(
            (area - 60963.9).abs() < 60963.9 * 1.0e-2,
            "tangent chain blend: area={area} expected 60963.9"
        );
        let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    /// An open planar shell whose three selected edges meet at a mixed
    /// convexity corner: the planar spline carriers canonicalize, the
    /// boundary ends are free, and the mixed corner closes with a patch.
    #[test]
    fn restored_open_planar_mixed_corner_matches_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("4_L1(hlacg03).draw");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        crate::transform::tscale(
            &mut s,
            &[
                "s".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1000".into(),
            ],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "11".into(),
                "s_6".into(),
                "11".into(),
                "s_5".into(),
                "11".into(),
                "s_9".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area = shell_surface_area(&body);
        assert!(
            (area - 15418.1).abs() < 15418.1 * 1.0e-2,
            "open planar mixed corner: area={area} expected 15418.1"
        );
        let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    /// Multi-edge blends on a circular pipe with an analytic profile: the
    /// selected cap edges and seam share vertices of mixed convexity.
    #[test]
    #[ignore = "slow: about a minute or more in debug; run with cargo xtask ci --full"]
    fn analytic_pipe_multi_edge_blends_match_reference_areas() {
        for (edges, expected) in [
            (["s_4", "s_2", "s_1"], 90904.5),
            (["s_6", "s_9", "s_4"], 90939.5),
        ] {
            let mut s = Session::new();
            crate::curves::circle(
                &mut s,
                &[
                    "w".into(),
                    "-20".into(),
                    "0".into(),
                    "0".into(),
                    "20".into(),
                ],
            )
            .unwrap();
            crate::shapes::mkedge(&mut s, &["w".into(), "w".into(), "0".into(), "pi/2".into()])
                .unwrap();
            crate::boptest::wire(&mut s, &["w".into(), "w".into()]).unwrap();
            crate::topology::polyline(
                &mut s,
                &[
                    "profile".into(),
                    "0".into(),
                    "0".into(),
                    "0".into(),
                    "10".into(),
                    "0".into(),
                    "0".into(),
                    "5".into(),
                    "0".into(),
                    "5".into(),
                    "0".into(),
                    "0".into(),
                    "0".into(),
                ],
            )
            .unwrap();
            crate::topology::mkplane(&mut s, &["profile".into(), "profile".into()]).unwrap();
            crate::pipe::pipe(&mut s, &["s".into(), "w".into(), "profile".into()]).unwrap();
            crate::transform::tscale(
                &mut s,
                &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
            )
            .unwrap();
            explode(&mut s, &["s".into(), "E".into()]).unwrap();
            let mut args = vec!["result".to_string(), "s".to_string()];
            for edge in edges {
                args.push("10".to_string());
                args.push(edge.to_string());
            }
            blend(&mut s, &args).unwrap();
            let body = s.shape("result").unwrap();
            let area = ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &crate::bodies::t())
                .unwrap();
            assert!(
                (area - expected).abs() < expected * 1.0e-2,
                "pipe blend {edges:?}: area={area} expected {expected}"
            );
            let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
            assert!(check.contains("valid"), "checkshape={check}");
        }
    }

    /// A straight top-front edge of a notched prism: the rail crosses the
    /// non-convex face outline, so the planar fallback cuts the exact
    /// rolling-ball corner prism through a Boolean difference.
    #[test]
    fn restored_notched_prism_fillet_matches_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("CCV_1_n12gsq.rle");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "25".into(), "s_7".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area = shell_surface_area(&body);
        assert!(
            (area - 60393.2).abs() < 60393.2 * 1.0e-2,
            "notched prism fillet: area={area} expected 60393.2"
        );
        let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    /// A multi-edge blend network on two intersecting cylinders: the
    /// selected top arc touches its seam continuation, so tangent-chain
    /// propagation expands the network before the patch solve.
    #[test]
    fn restored_multi_edge_curved_network_matches_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("CFI_h5678fir.rle");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "5".into(),
                "s_3".into(),
                "5".into(),
                "s_1".into(),
                "5".into(),
                "s_5".into(),
                "5".into(),
                "s_2".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area = shell_surface_area(&body);
        assert!(
            (area - 97351.9).abs() < 97351.9 * 1.0e-2,
            "multi-edge curved network: area={area} expected 97351.9"
        );
        let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    /// Two curved top-rim edges of opposite convexity meet on a shared
    /// seam vertex; the tangent chains propagate across both seams and the
    /// mixed-convexity vertex closes through a three-edge corner patch.
    #[test]
    fn restored_mixed_convexity_curved_network_matches_reference_area() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        let path = root.join("brep").join("I5678.draw");
        if !path.exists() {
            return;
        }
        let mut s = Session::new();
        crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
            .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "5".into(),
                "s_4".into(),
                "5".into(),
                "s_5".into(),
                "5".into(),
                "s_13".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area = shell_surface_area(&body);
        assert!(
            (area - 99977.0).abs() < 99977.0 * 1.0e-2,
            "mixed-convexity curved network: area={area} expected 99977"
        );
        let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    /// Open-shell curved edges whose endpoints lie on a free boundary (V2)
    /// or on a higher-valence face fan (V2/V4).
    #[test]
    fn restored_open_shell_curved_edges_match_reference_areas() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        for (fixture, radius, edge, expected) in [
            ("CFI_5_c12fgh.rle", "20", "s_2", 87763.8),
            ("CFI_5_g12fgl.rle", "80", "s_4", 5.05104e6),
        ] {
            let path = root.join("brep").join(fixture);
            if !path.exists() {
                continue;
            }
            let mut s = Session::new();
            crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
                .unwrap();
            crate::transform::tscale(
                &mut s,
                &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
            )
            .unwrap();
            explode(&mut s, &["s".into(), "E".into()]).unwrap();
            blend(
                &mut s,
                &["result".into(), "s".into(), radius.into(), edge.into()],
            )
            .unwrap();
            let body = s.shape("result").unwrap();
            let area = shell_surface_area(&body);
            assert!(
                (area - expected).abs() < expected * 1.0e-2,
                "open-shell curved edge {edge} in {fixture}: area={area} expected {expected}"
            );
            let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
            assert!(check.contains("valid"), "checkshape={check}");
        }
    }

    /// A straight cone generator ending at the apex: the rolling ball strip
    /// starts where its rail crosses the end plane on the opposite generator.
    #[test]
    fn singular_cone_apex_generator_fillet_matches_reference_area() {
        let mut s = Session::new();
        let mut args: Vec<String> = vec!["w".into()];
        for value in [
            "0", "0", "25", "20", "0", "5", "5", "0", "5", "5", "0", "-5", "20", "0", "-5", "0",
            "0", "-25", "0", "0", "25",
        ] {
            args.push(value.into());
        }
        crate::topology::polyline(&mut s, &args).unwrap();
        crate::topology::mkplane(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::revol::revol(
            &mut s,
            &[
                "s".into(),
                "w".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "270".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &["result".into(), "s".into(), "10".into(), "s_4".into()],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area = shell_surface_area(&body);
        assert!(
            (area - 555352.0).abs() < 555352.0 * 1.0e-2,
            "singular cone apex generator: area={area} expected 555352"
        );
        let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    /// Three edges around a cone-base corner, including the cone generator
    /// whose blend terminates at the singular apex through a closure edge.
    #[test]
    fn singular_cone_apex_trihedral_corner_matches_reference_area() {
        let mut s = Session::new();
        let mut args: Vec<String> = vec!["w".into()];
        for value in [
            "0", "0", "25", "20", "0", "5", "5", "0", "5", "5", "0", "-5", "20", "0", "-5", "0",
            "0", "-25", "0", "0", "25",
        ] {
            args.push(value.into());
        }
        crate::topology::polyline(&mut s, &args).unwrap();
        crate::topology::mkplane(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::revol::revol(
            &mut s,
            &[
                "s".into(),
                "w".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "270".into(),
            ],
        )
        .unwrap();
        crate::transform::tscale(
            &mut s,
            &["s".into(), "0".into(), "0".into(), "0".into(), "10".into()],
        )
        .unwrap();
        explode(&mut s, &["s".into(), "E".into()]).unwrap();
        blend(
            &mut s,
            &[
                "result".into(),
                "s".into(),
                "10".into(),
                "s_4".into(),
                "10".into(),
                "s_2".into(),
                "10".into(),
                "s_7".into(),
            ],
        )
        .unwrap();
        let body = s.shape("result").unwrap();
        let area = shell_surface_area(&body);
        assert!(
            (area - 531771.0).abs() < 531771.0 * 1.0e-2,
            "singular cone apex trihedral corner: area={area} expected 531771"
        );
        let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    /// Closed curved rims whose rolling-ball rail leaves the planar support
    /// face: the blend is trimmed at the face boundary and the support and
    /// wall faces are rebuilt around it.
    #[test]
    fn overflowing_closed_rim_fillets_match_reference_areas() {
        let Some(root) = crate::corpus::data_root() else {
            return;
        };
        for (fixture, scale, radius, edge, expected) in [
            ("CFI_6_h12fhf.rle", "1", "5", "s_14", 4328.2),
            ("CFI_4_h1_ffu.rle", "1000", "2000", "s_5", 1.65391e8),
        ] {
            let path = root.join("brep").join(fixture);
            if !path.exists() {
                continue;
            }
            let mut s = Session::new();
            crate::restore::restore(&mut s, &[path.to_string_lossy().into_owned(), "s".into()])
                .unwrap();
            crate::transform::tscale(
                &mut s,
                &["s".into(), "0".into(), "0".into(), "0".into(), scale.into()],
            )
            .unwrap();
            explode(&mut s, &["s".into(), "E".into()]).unwrap();
            blend(
                &mut s,
                &["result".into(), "s".into(), radius.into(), edge.into()],
            )
            .unwrap();
            let body = s.shape("result").unwrap();
            let area = shell_surface_area(&body);
            assert!(
                (area - expected).abs() < expected * 1.0e-2,
                "overflowing closed rim {edge} in {fixture}: area={area} expected {expected}"
            );
            let check = crate::checks::checkshape(&mut s, &["result".into()]).unwrap();
            assert!(check.contains("valid"), "checkshape={check}");
        }
    }
    #[test]
    fn blend_state_api_and_parameter_commands() {
        let mut session = Session::new();
        assert_eq!(session.blend.tolerance_angular(), 1.0e-2);
        assert_eq!(session.blend.tolerance_3d(), 1.0e-4);
        assert_eq!(session.blend.tolerance_2d(), 1.0e-5);
        assert_eq!(session.blend.fleche(), 1.0e-3);
        assert_eq!(session.blend.shape(), FilletShape::Rational);
        assert_eq!(session.blend.continuity(), BlendContinuity::C1);
        assert_eq!(session.blend.application_angle(), 1.0e-2);

        let report = tolblend(&mut session, &[]).unwrap();
        assert!(
            report.contains("tolblend 0.01 0.0001 0.00001 0.001"),
            "{report}"
        );
        let words = |items: &[&str]| -> Vec<String> {
            items.iter().map(|item| (*item).to_string()).collect()
        };
        tolblend(&mut session, &words(&["0.02", "2e-4", "2e-5", "2e-3"])).unwrap();
        assert_eq!(session.blend.tolerance_angular(), 0.02);
        assert_eq!(session.blend.tolerance_3d(), 2.0e-4);
        assert_eq!(session.blend.tolerance_2d(), 2.0e-5);
        assert_eq!(session.blend.fleche(), 2.0e-3);
        assert!(tolblend(&mut session, &words(&["1", "2"])).is_err());

        let report = continuityblend(&mut session, &[]).unwrap();
        assert!(
            report.contains("internal continuity                 : C1"),
            "{report}"
        );
        continuityblend(&mut session, &words(&["C2", "0.05"])).unwrap();
        assert_eq!(session.blend.continuity(), BlendContinuity::C2);
        assert!((session.blend.application_angle() - 0.05).abs() < 1.0e-12);
        continuityblend(&mut session, &words(&["CX"])).unwrap();
        assert_eq!(session.blend.continuity(), BlendContinuity::C1);
        assert!(continuityblend(&mut session, &words(&["C1", "0.1", "extra"])).is_err());

        assert_eq!(FilletShape::parse("q"), FilletShape::QuasiAngular);
        assert_eq!(FilletShape::parse("P"), FilletShape::Polynomial);
        assert_eq!(FilletShape::parse("R"), FilletShape::Rational);
        assert_eq!(BlendContinuity::parse("C0"), BlendContinuity::C0);
        assert_eq!(BlendContinuity::parse("C2"), BlendContinuity::C2);
        assert_eq!(BlendContinuity::parse("C1"), BlendContinuity::C1);
    }

    #[test]
    fn blend_command_api_fillets_a_box_and_keeps_stubs_typed() {
        let mut session = Session::new();
        crate::commands::box_cmd(
            &mut session,
            &["s".into(), "10".into(), "10".into(), "10".into()],
        )
        .unwrap();
        explode(&mut session, &["s".into(), "E".into()]).unwrap();
        let target = session.shape("s").unwrap();
        let edge = session.shape("s_1").unwrap();
        let state = BlendState::default();
        let body = execute_blend(
            &target,
            &[FilletSelection {
                radius: 1.0,
                edge: Some(edge),
            }],
            &state,
        )
        .unwrap();
        let volume =
            ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &crate::bodies::t()).unwrap();
        let expected = 1000.0 - 10.0 * (1.0 - std::f64::consts::PI / 4.0);
        assert!((volume - expected).abs() < 1.0e-6, "{volume} vs {expected}");

        blend(
            &mut session,
            &[
                "result".into(),
                "s".into(),
                "1".into(),
                "s_1".into(),
                "Q".into(),
            ],
        )
        .unwrap();
        assert!(session.shape("result").is_some());

        assert!(
            bfuseblend(&mut session, &[])
                .unwrap_err()
                .contains("not implemented")
        );
        assert!(
            bcutblend(&mut session, &[])
                .unwrap_err()
                .contains("not implemented")
        );
        assert!(
            mkevol(&mut session, &[])
                .unwrap_err()
                .contains("not implemented")
        );
        assert!(
            updatevol(&mut session, &[])
                .unwrap_err()
                .contains("not implemented")
        );
        assert!(
            buildevol(&mut session, &[])
                .unwrap_err()
                .contains("not implemented")
        );
    }
}
