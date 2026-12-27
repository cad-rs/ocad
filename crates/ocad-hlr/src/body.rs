//! Exact hidden-line strokes of a body seen along a view (E-08).
//!
//! Builds the drawing strokes of a B-rep body — its sharp and smooth edge
//! polylines plus the silhouettes of its curved faces — and hands them to
//! the hidden-line classifier, which splits projected crossings and
//! classifies every piece by exact rays. The view may be parallel or
//! perspective; the silhouette extraction is the same one used by
//! `ocad_tess::silhouette_lines`.

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_math::Rigid3;
use ocad_tess::{
    CancelToken, EdgeClass, EdgeSampler, SilhouetteParams, SilhouetteView, TessError,
    TessellationParams, edge_classes, silhouette_lines,
};
use ocad_topo::EdgeId;
use ocad_topo::FaceId;

use crate::hidden::{
    HlrCurve, HlrError, HlrExactCurve, HlrLineKind, HlrParams, HlrPlacedBody, HlrSource, HlrStats,
    HlrStroke, HlrView, hidden_lines_scene_with_stats, placement_local_dir, placement_local_point,
    validate_placement,
};

/// Hidden-line extraction failures.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum HlrLinesError {
    /// Tessellation/silhouette preparation failed.
    #[error(transparent)]
    Tess(#[from] TessError),
    /// Hidden-line classification failed.
    #[error(transparent)]
    Hlr(#[from] HlrError),
}

/// Extracts visible, hidden and uncertain drawing curves of `body` for
/// `view`.
///
/// Edges and curved-face silhouettes are sampled within `params.tolerance`
/// and classified against the body's trimmed faces. Planar faces contribute
/// only their edges; curved faces add their silhouettes. Cancellation is
/// polled between bounded work units.
///
/// # Errors
/// [`HlrLinesError`] for invalid parameters, cancelled runs, or missing
/// geometry.
pub fn hlr_lines(
    body: &Body,
    view: &HlrView,
    params: &HlrParams,
    cancel: &CancelToken,
) -> Result<Vec<HlrCurve>, HlrLinesError> {
    hlr_scene_lines(
        &[HlrPlacedBody {
            body,
            placement: Rigid3::identity(),
        }],
        view,
        params,
        cancel,
    )
}

/// Extracts visible, hidden and uncertain drawing curves of a placed scene.
///
/// Each body is sampled and silhouetted in its local frame and placed into
/// world coordinates by its rigid placement; the hidden-line classifier then
/// tests rays against every placed body. Output curve points are in world
/// coordinates and `body` indexes the input slice.
///
/// # Errors
/// [`HlrLinesError`] for invalid parameters, placements, cancelled runs, or
/// missing geometry.
pub fn hlr_scene_lines(
    bodies: &[HlrPlacedBody<'_>],
    view: &HlrView,
    params: &HlrParams,
    cancel: &CancelToken,
) -> Result<Vec<HlrCurve>, HlrLinesError> {
    hlr_scene_lines_with_stats(bodies, view, params, cancel).map(|(curves, _)| curves)
}

/// Extracts a placed scene's exact hidden lines and returns run counters.
///
/// # Errors
/// [`HlrLinesError`] for invalid parameters, placements, cancelled runs,
/// missing geometry or an exceeded budget.
pub fn hlr_scene_lines_with_stats(
    bodies: &[HlrPlacedBody<'_>],
    view: &HlrView,
    params: &HlrParams,
    cancel: &CancelToken,
) -> Result<(Vec<HlrCurve>, HlrStats), HlrLinesError> {
    for placed in bodies {
        validate_placement(&placed.placement, params).map_err(HlrLinesError::Hlr)?;
    }
    let mut strokes = Vec::new();
    for (index, placed) in bodies.iter().enumerate() {
        strokes.extend(build_strokes(
            placed.body,
            &placed.placement,
            index,
            view,
            params,
            cancel,
        )?);
    }
    Ok(hidden_lines_scene_with_stats(
        bodies, view, &strokes, params,
    )?)
}

pub(crate) fn silhouette_view(view: &HlrView, placement: &Rigid3) -> Option<SilhouetteView> {
    if let Some(direction) = view.parallel_direction() {
        let local = placement_local_dir(placement, direction);
        Some(SilhouetteView::Parallel([local.x, local.y, local.z]))
    } else {
        view.eye().map(|eye| {
            let local = placement_local_point(placement, eye);
            SilhouetteView::Perspective([local.x, local.y, local.z])
        })
    }
}

fn skip_planar_silhouette(surface: &ocad_brep::Surface) -> bool {
    use ocad_kernel::fast_path::{self, PathId};
    fast_path::attempt(PathId::PlanarSilhouette, || {
        ocad_topoalgo::domain::geometric_plane(surface).map(|_| ())
    })
    .is_some()
}

fn build_strokes(
    body: &Body,
    placement: &Rigid3,
    body_index: usize,
    view: &HlrView,
    params: &HlrParams,
    cancel: &CancelToken,
) -> Result<Vec<HlrStroke>, HlrLinesError> {
    if !params.tolerance.is_finite() || params.tolerance <= 0.0 {
        return Err(HlrLinesError::Tess(TessError::InvalidParameter(
            "hidden-line tolerance",
        )));
    }
    let tess_params = TessellationParams::new(params.tolerance, 0.5);
    let classes = edge_classes(body);
    let sampler = EdgeSampler::new(body, &tess_params).map_err(HlrLinesError::Tess)?;
    let mut strokes = Vec::new();
    for index in 0..body.topo().len_edges() {
        if cancel.is_canceled() {
            return Err(HlrLinesError::Tess(TessError::Canceled));
        }
        let edge_id = EdgeId(index as u32);
        let geometry = body.edge(edge_id).map_err(|_| TessError::Missing)?;
        if geometry.degenerated {
            continue;
        }
        let kind = match classes.get(index).copied().unwrap_or(EdgeClass::Boundary) {
            EdgeClass::Seam => continue,
            EdgeClass::Smooth => HlrLineKind::Smooth,
            EdgeClass::Boundary | EdgeClass::Sharp => HlrLineKind::Sharp,
        };
        let samples = sampler
            .sample(edge_id, cancel)
            .map_err(HlrLinesError::Tess)?;
        let mut points = Vec::with_capacity(samples.len());
        for &t in &samples {
            let point = geometry.curve.point(t).map_err(|_| TessError::Evaluation)?;
            points.push(placement.apply_point(point));
        }
        if points.len() < 2 {
            continue;
        }
        let closed = (points[0] - points[points.len() - 1]).norm() <= params.tolerance;
        strokes.push(HlrStroke {
            body: body_index,
            source: HlrSource::Edge(edge_id),
            kind,
            points,
            closed,
            exact: exact_edge_curve(&geometry.curve.transformed(placement), geometry.range),
        });
    }
    let Some(silhouette_view) = silhouette_view(view, placement) else {
        return Err(HlrLinesError::Hlr(HlrError::InvalidParameter("view")));
    };
    let silhouette_params = SilhouetteParams::new(params.tolerance, 128);
    let curves = silhouette_lines(body, &silhouette_view, &silhouette_params, cancel)?;
    for curve in curves {
        if cancel.is_canceled() {
            return Err(HlrLinesError::Tess(TessError::Canceled));
        }
        let geometry = body.face(curve.face).map_err(|_| TessError::Missing)?;
        if skip_planar_silhouette(&geometry.surface) {
            continue;
        }
        if curve.points.len() < 2 {
            continue;
        }
        let local_points: Vec<Point3<f64>> = curve
            .points
            .iter()
            .map(|p| Point3::new(p[0], p[1], p[2]))
            .collect();
        let points: Vec<Point3<f64>> = local_points
            .iter()
            .map(|p| placement.apply_point(*p))
            .collect();
        if curve_lies_on_face_edges(
            body,
            curve.face,
            &points,
            &strokes,
            params.tolerance.max(params.tolerances.linear),
        ) {
            continue;
        }
        let exact = exact_silhouette_curve(
            &geometry.surface,
            &silhouette_view,
            &local_points,
            curve.closed,
            placement,
            params,
        );
        strokes.push(HlrStroke {
            body: body_index,
            source: HlrSource::Face(curve.face),
            kind: HlrLineKind::Outline,
            points,
            closed: curve.closed,
            exact,
        });
    }
    Ok(strokes)
}

/// Whether a face's silhouette curve is just its boundary loop seen
/// edge-on (for example a cylinder wall viewed along its axis).
fn curve_lies_on_face_edges(
    body: &Body,
    face: FaceId,
    points: &[Point3<f64>],
    strokes: &[HlrStroke],
    tolerance: f64,
) -> bool {
    if points.is_empty() {
        return false;
    }
    let mut face_edges: Vec<EdgeId> = Vec::new();
    let loops = body
        .topo()
        .face_loops(face)
        .into_iter()
        .flatten()
        .chain(body.topo().face_internal_loops(face).into_iter().flatten());
    for lp in loops {
        for use_ in &lp.uses {
            if !face_edges.contains(&use_.edge) {
                face_edges.push(use_.edge);
            }
        }
    }
    // Check along each segment as well as at its vertices: a silhouette
    // whose two endpoints sit on cap circles must not be mistaken for a
    // curve running on the face boundary.
    let mut probes: Vec<Point3<f64>> = Vec::with_capacity(points.len() * 5);
    if points.len() == 1 {
        probes.push(points[0]);
    } else {
        for pair in points.windows(2) {
            for k in 0..4 {
                let f = k as f64 / 4.0;
                probes.push(pair[0] + (pair[1] - pair[0]) * f);
            }
        }
        if let Some(&last) = points.last() {
            probes.push(last);
        }
    }
    let mut covered = vec![false; probes.len()];
    for stroke in strokes {
        let HlrSource::Edge(edge) = stroke.source else {
            continue;
        };
        if !face_edges.contains(&edge) {
            continue;
        }
        for pair in stroke.points.windows(2) {
            for (index, point) in probes.iter().enumerate() {
                if !covered[index] && point_segment_distance(*point, pair[0], pair[1]) <= tolerance
                {
                    covered[index] = true;
                }
            }
        }
    }
    covered.into_iter().all(|hit| hit)
}

fn point_segment_distance(p: Point3<f64>, a: Point3<f64>, b: Point3<f64>) -> f64 {
    let ab = b - a;
    let len2 = ab.norm_squared();
    let t = if len2 > 0.0 {
        ((p - a).dot(&ab) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    (p - (a + ab * t)).norm()
}

pub(crate) fn exact_edge_curve(curve: &Curve3, range: (f64, f64)) -> Option<HlrExactCurve> {
    match curve {
        Curve3::Line(_) => Some(HlrExactCurve::Line {
            start: curve.point(range.0).ok()?,
            end: curve.point(range.1).ok()?,
        }),
        Curve3::Circle(circle) => Some(HlrExactCurve::Circle {
            center: circle.center(),
            x_axis: circle.x_dir(),
            y_axis: circle.y_dir(),
            radius: circle.radius(),
            start_angle: range.0,
            sweep_angle: range.1 - range.0,
        }),
        Curve3::Ellipse(ellipse) => Some(HlrExactCurve::Ellipse {
            center: ellipse.center(),
            x_axis: ellipse.x_dir(),
            y_axis: ellipse.y_dir(),
            x_radius: ellipse.major_radius(),
            y_radius: ellipse.minor_radius(),
            start_angle: range.0,
            sweep_angle: range.1 - range.0,
        }),
        _ => None,
    }
}

fn perpendicular(v: Vector3<f64>) -> Vector3<f64> {
    let v = v.normalize();
    let axis = if v.x.abs() < 0.9 {
        Vector3::x()
    } else {
        Vector3::y()
    };
    let x = v.cross(&axis);
    let len = x.norm();
    if len > 1e-12 { x / len } else { Vector3::x() }
}

fn exact_line_from_points(
    points: &[Point3<f64>],
    placement: &Rigid3,
    tolerance: f64,
) -> Option<HlrExactCurve> {
    let first = *points.first()?;
    let last = *points.last()?;
    let delta = last - first;
    let length = delta.norm();
    if length <= tolerance {
        return None;
    }
    let dir = delta / length;
    for &point in points {
        let offset = point - first;
        let distance = (offset - dir * offset.dot(&dir)).norm();
        if distance > tolerance {
            return None;
        }
    }
    Some(HlrExactCurve::Line {
        start: placement.apply_point(first),
        end: placement.apply_point(last),
    })
}

#[allow(clippy::too_many_arguments)]
fn conic_arc_angles(
    points: &[Point3<f64>],
    center: Point3<f64>,
    x_axis: Vector3<f64>,
    y_axis: Vector3<f64>,
    x_radius: f64,
    y_radius: f64,
    closed: bool,
    tolerance: f64,
) -> Option<(f64, f64)> {
    if points.len() < 2
        || !x_radius.is_finite()
        || !y_radius.is_finite()
        || x_radius <= 0.0
        || y_radius <= 0.0
        || x_axis.cross(&y_axis).norm() <= f64::EPSILON
    {
        return None;
    }
    let x = x_axis.normalize();
    let y = y_axis.normalize();
    let mut angles = Vec::with_capacity(points.len());
    for &point in points {
        let d = point - center;
        let cx = d.dot(&x) / x_radius;
        let sy = d.dot(&y) / y_radius;
        let angle = ocad_math::deterministic::atan2(sy, cx);
        let (sin, cos) = (
            ocad_math::deterministic::sin(angle),
            ocad_math::deterministic::cos(angle),
        );
        let on_curve = center + (x * (x_radius * cos) + y * (y_radius * sin));
        if (point - on_curve).norm() > tolerance {
            return None;
        }
        angles.push(angle);
    }
    let start_angle = angles[0];
    let mut previous = start_angle;
    let mut sweep_angle = 0.0;
    for &angle in &angles[1..] {
        let mut delta = angle - previous;
        while delta > std::f64::consts::PI {
            delta -= std::f64::consts::TAU;
        }
        while delta < -std::f64::consts::PI {
            delta += std::f64::consts::TAU;
        }
        sweep_angle += delta;
        previous = angle;
    }
    if closed {
        let mut delta = start_angle - previous;
        while delta > std::f64::consts::PI {
            delta -= std::f64::consts::TAU;
        }
        while delta < -std::f64::consts::PI {
            delta += std::f64::consts::TAU;
        }
        sweep_angle += delta;
    }
    if !sweep_angle.is_finite() || sweep_angle.abs() <= 1.0e-12 {
        return None;
    }
    Some((start_angle, sweep_angle))
}

struct CircleCandidate {
    center: Point3<f64>,
    x_axis: Vector3<f64>,
    y_axis: Vector3<f64>,
    radius: f64,
}

fn sphere_silhouette_circle(
    center: Point3<f64>,
    radius: f64,
    view: &SilhouetteView,
) -> Option<(Point3<f64>, Vector3<f64>, f64)> {
    if !radius.is_finite() || radius <= 0.0 {
        return None;
    }
    match view {
        SilhouetteView::Parallel(v) => {
            let d = Vector3::new(v[0], v[1], v[2]).normalize();
            Some((center, d, radius))
        }
        SilhouetteView::Perspective(eye) => {
            let eye = Point3::new(eye[0], eye[1], eye[2]);
            let w = eye - center;
            let dist = w.norm();
            if dist <= radius * (1.0 + 1.0e-12) {
                return None;
            }
            let wn = w / dist;
            let circle_center = center + wn * (radius * radius / dist);
            let circle_radius = radius * (dist * dist - radius * radius).sqrt() / dist;
            Some((circle_center, wn, circle_radius))
        }
    }
}

fn torus_circle_candidates(
    center: Point3<f64>,
    axis: Vector3<f64>,
    major: f64,
    minor: f64,
    view: &SilhouetteView,
) -> Vec<CircleCandidate> {
    let mut out = Vec::new();
    if !major.is_finite() || !minor.is_finite() || minor <= 0.0 {
        return out;
    }
    let axis = axis.normalize();
    let (x, y) = {
        let x = perpendicular(axis);
        let y = axis.cross(&x).normalize();
        (x, y)
    };
    let angular = 1.0e-9;
    match view {
        SilhouetteView::Parallel(v) => {
            let d = Vector3::new(v[0], v[1], v[2]).normalize();
            let axial = d.dot(&axis).abs();
            if axial >= 1.0 - angular {
                for radius in [major + minor, (major - minor).abs()] {
                    if radius > 1.0e-12 {
                        out.push(CircleCandidate {
                            center,
                            x_axis: x,
                            y_axis: y,
                            radius,
                        });
                    }
                }
            } else if axial <= angular {
                let radial = axis.cross(&d);
                let norm = radial.norm();
                if norm > 1.0e-12 {
                    let radial = radial / norm;
                    for sign in [1.0, -1.0] {
                        if major > 1.0e-12 {
                            out.push(CircleCandidate {
                                center: center + axis * (sign * minor),
                                x_axis: x,
                                y_axis: y,
                                radius: major,
                            });
                        }
                        out.push(CircleCandidate {
                            center: center + radial * (sign * major),
                            x_axis: radial,
                            y_axis: axis,
                            radius: minor,
                        });
                    }
                }
            }
        }
        SilhouetteView::Perspective(eye) => {
            let eye = Point3::new(eye[0], eye[1], eye[2]);
            let w = eye - center;
            let h = w.dot(&axis);
            let radial = w - axis * h;
            if radial.norm() <= 1.0e-9 * (1.0 + w.norm()) {
                let amplitude = major.hypot(h);
                if amplitude > 1.0e-14 {
                    let ratio = -minor / amplitude;
                    if ratio.abs() <= 1.0 + 1.0e-12 {
                        let phi = ocad_math::deterministic::atan2(-h, major);
                        let alpha = ocad_math::deterministic::acos(ratio.clamp(-1.0, 1.0));
                        let mut roots = vec![phi + alpha];
                        if alpha > angular && std::f64::consts::PI - alpha > angular {
                            roots.push(phi - alpha);
                        }
                        for v in roots {
                            let ring = major + minor * ocad_math::deterministic::cos(v);
                            let radius = ring.abs();
                            if radius <= 1.0e-12 {
                                continue;
                            }
                            out.push(CircleCandidate {
                                center: center + axis * (minor * ocad_math::deterministic::sin(v)),
                                x_axis: x,
                                y_axis: y,
                                radius,
                            });
                        }
                    }
                }
            }
        }
    }
    out
}

fn axis_in_plane(
    origin: Point3<f64>,
    axis: Vector3<f64>,
    center: Point3<f64>,
    normal: Vector3<f64>,
) -> bool {
    let angular = 1.0e-9;
    let w = center - origin;
    normal.dot(&axis).abs() <= angular && normal.dot(&w).abs() <= angular * (1.0 + w.norm())
}

fn spheroid_map(axis: Vector3<f64>, radial: f64, axial: f64, v: Vector3<f64>) -> Vector3<f64> {
    let along = v.dot(&axis);
    let perp = v - axis * along;
    axis * (along / (axial * axial)) + perp / (radial * radial)
}

fn principal_axes(
    u: Vector3<f64>,
    v: Vector3<f64>,
) -> Option<(Vector3<f64>, f64, Vector3<f64>, f64)> {
    let a = u.dot(&u);
    let b = u.dot(&v);
    let c = v.dot(&v);
    if !a.is_finite() || !b.is_finite() || !c.is_finite() || a <= 0.0 || c <= 0.0 {
        return None;
    }
    let phi = 0.5 * ocad_math::deterministic::atan2(2.0 * b, a - c);
    let (sin, cos) = (
        ocad_math::deterministic::sin(phi),
        ocad_math::deterministic::cos(phi),
    );
    let first = u * cos + v * sin;
    let second = v * cos - u * sin;
    let r1 = first.norm();
    let r2 = second.norm();
    if r1 <= 1.0e-12 || r2 <= 1.0e-12 {
        return None;
    }
    Some((first / r1, r1, second / r2, r2))
}

enum SurfaceCandidate {
    Line {
        origin: Point3<f64>,
        direction: Vector3<f64>,
    },
    Circle {
        center: Point3<f64>,
        x_axis: Vector3<f64>,
        y_axis: Vector3<f64>,
        radius: f64,
    },
    Ellipse {
        center: Point3<f64>,
        x_axis: Vector3<f64>,
        y_axis: Vector3<f64>,
        x_radius: f64,
        y_radius: f64,
    },
}

fn sine_equation_roots(a: f64, b: f64, c: f64) -> Vec<f64> {
    let amplitude = a.hypot(b);
    if amplitude <= 1.0e-12 {
        return Vec::new();
    }
    let ratio = c / amplitude;
    if !(-1.0..=1.0).contains(&ratio) {
        return Vec::new();
    }
    let phi = ocad_math::deterministic::atan2(b, a);
    let alpha = ocad_math::deterministic::acos(ratio.clamp(-1.0, 1.0));
    let angular = 1.0e-9;
    let mut roots = vec![phi + alpha];
    if alpha > angular && std::f64::consts::PI - alpha > angular {
        roots.push(phi - alpha);
    }
    roots
}

fn circle_candidate(
    center: Point3<f64>,
    normal: Vector3<f64>,
    radius: f64,
) -> Option<SurfaceCandidate> {
    if normal.norm() <= f64::EPSILON || !radius.is_finite() || radius <= 0.0 {
        return None;
    }
    let n = normal.normalize();
    let x = perpendicular(n);
    let y = n.cross(&x);
    Some(SurfaceCandidate::Circle {
        center,
        x_axis: x,
        y_axis: y,
        radius,
    })
}

fn cylinder_line_candidates(
    origin: Point3<f64>,
    axis: Vector3<f64>,
    x: Vector3<f64>,
    y: Vector3<f64>,
    radius: f64,
    view: &SilhouetteView,
) -> Vec<SurfaceCandidate> {
    let axis = axis.normalize();
    let mut out = Vec::new();
    let (a, b, c) = match view {
        SilhouetteView::Parallel(v) => {
            let d = Vector3::new(v[0], v[1], v[2]).normalize();
            (x.dot(&d), y.dot(&d), 0.0)
        }
        SilhouetteView::Perspective(eye) => {
            let eye = Point3::new(eye[0], eye[1], eye[2]);
            let w = origin - eye;
            (x.dot(&w), y.dot(&w), -radius)
        }
    };
    for u in sine_equation_roots(a, b, c) {
        let radial = x * ocad_math::deterministic::cos(u) + y * ocad_math::deterministic::sin(u);
        out.push(SurfaceCandidate::Line {
            origin: origin + radial * radius,
            direction: axis,
        });
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn cone_line_candidates(
    apex: Point3<f64>,
    axis: Vector3<f64>,
    x: Vector3<f64>,
    y: Vector3<f64>,
    semi_angle: f64,
    view: &SilhouetteView,
) -> Vec<SurfaceCandidate> {
    let axis = axis.normalize();
    let tangent = ocad_math::deterministic::tan(semi_angle);
    let (a, b, c) = match view {
        SilhouetteView::Parallel(v) => {
            let d = Vector3::new(v[0], v[1], v[2]).normalize();
            (x.dot(&d), y.dot(&d), tangent * axis.dot(&d))
        }
        SilhouetteView::Perspective(eye) => {
            let eye = Point3::new(eye[0], eye[1], eye[2]);
            let w = apex - eye;
            (x.dot(&w), y.dot(&w), tangent * axis.dot(&w))
        }
    };
    let mut out = Vec::new();
    for u in sine_equation_roots(a, b, c) {
        let radial = x * ocad_math::deterministic::cos(u) + y * ocad_math::deterministic::sin(u);
        let direction = axis + radial * tangent;
        if direction.norm() > 1.0e-12 {
            out.push(SurfaceCandidate::Line {
                origin: apex,
                direction: direction.normalize(),
            });
        }
    }
    out
}

#[allow(clippy::type_complexity)]
fn extrusion_profile_conic(
    ext: &ocad_brep::ExtrusionSurface,
) -> Option<(Point3<f64>, Vector3<f64>, Vector3<f64>, f64, f64)> {
    match &ext.basis {
        Curve3::Circle(circle) => Some((
            circle.center(),
            circle.x_dir(),
            circle.y_dir(),
            circle.radius(),
            circle.radius(),
        )),
        Curve3::Ellipse(ellipse) => Some((
            ellipse.center(),
            ellipse.x_dir(),
            ellipse.y_dir(),
            ellipse.major_radius(),
            ellipse.minor_radius(),
        )),
        _ => None,
    }
}

#[allow(clippy::too_many_arguments)]
fn conic_profile_point_deriv(
    center: Point3<f64>,
    x_axis: Vector3<f64>,
    y_axis: Vector3<f64>,
    x_radius: f64,
    y_radius: f64,
    u: f64,
) -> (Point3<f64>, Vector3<f64>) {
    let (sin, cos) = (
        ocad_math::deterministic::sin(u),
        ocad_math::deterministic::cos(u),
    );
    let point = center + (x_axis * (x_radius * cos) + y_axis * (y_radius * sin));
    let tangent = x_axis * (-x_radius * sin) + y_axis * (y_radius * cos);
    (point, tangent)
}

#[allow(clippy::too_many_arguments)]
fn extrusion_perspective_roots(
    center: Point3<f64>,
    x_axis: Vector3<f64>,
    y_axis: Vector3<f64>,
    x_radius: f64,
    y_radius: f64,
    dir: Vector3<f64>,
    eye: Point3<f64>,
) -> Vec<f64> {
    const SAMPLES: usize = 720;
    let tau = std::f64::consts::TAU;
    let f = |u: f64| -> f64 {
        let (point, tangent) =
            conic_profile_point_deriv(center, x_axis, y_axis, x_radius, y_radius, u);
        tangent.cross(&dir).dot(&(point - eye))
    };
    let mut values = Vec::with_capacity(SAMPLES);
    let mut max_value = 0.0f64;
    let mut max_scale = 0.0f64;
    for i in 0..SAMPLES {
        let u = tau * i as f64 / SAMPLES as f64;
        let value = f(u);
        max_value = max_value.max(value.abs());
        let (point, tangent) =
            conic_profile_point_deriv(center, x_axis, y_axis, x_radius, y_radius, u);
        max_scale = max_scale.max(tangent.norm() * (point - eye).norm());
        values.push(value);
    }
    if max_value <= 1.0e-12 * max_scale.max(1e-300) {
        return Vec::new();
    }
    let mut roots: Vec<f64> = Vec::new();
    for i in 0..SAMPLES {
        let j = (i + 1) % SAMPLES;
        let a = values[i];
        let b = values[j];
        if !(a.is_finite() && b.is_finite()) || (a >= 0.0) == (b >= 0.0) {
            continue;
        }
        let mut lo = tau * i as f64 / SAMPLES as f64;
        let mut hi = tau * (i + 1) as f64 / SAMPLES as f64;
        let mut left = a;
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            let fm = f(mid);
            if !fm.is_finite() {
                break;
            }
            if (fm >= 0.0) == (left >= 0.0) {
                lo = mid;
                left = fm;
            } else {
                hi = mid;
            }
        }
        let root = (0.5 * (lo + hi)).rem_euclid(tau);
        if roots.iter().all(|q| {
            (*q - root).abs() > 1.0e-9 * tau && ((*q - root).abs() - tau).abs() > 1.0e-9 * tau
        }) {
            roots.push(root);
        }
    }
    roots
}

fn surface_silhouette_candidates(
    surface: &Surface,
    view: &SilhouetteView,
) -> Vec<SurfaceCandidate> {
    let mut out = Vec::new();
    match surface {
        Surface::Cylinder(cylinder) => {
            out.extend(cylinder_line_candidates(
                cylinder.origin(),
                cylinder.axis(),
                cylinder.x_dir(),
                cylinder.y_dir(),
                cylinder.radius(),
                view,
            ));
        }
        Surface::Cone(cone) => {
            out.extend(cone_line_candidates(
                cone.apex(),
                cone.axis(),
                cone.x_dir(),
                cone.y_dir(),
                cone.semi_angle(),
                view,
            ));
        }
        Surface::Extrusion(ext) => {
            let Some((center, x_axis, y_axis, x_radius, y_radius)) = extrusion_profile_conic(ext)
            else {
                return out;
            };
            let roots = match view {
                SilhouetteView::Parallel(v) => {
                    let d = Vector3::new(v[0], v[1], v[2]).normalize();
                    let w = ext.dir.cross(&d);
                    let a = x_radius * x_axis.dot(&w);
                    let b = y_radius * y_axis.dot(&w);
                    if a.hypot(b) <= 1.0e-12 {
                        Vec::new()
                    } else {
                        let base = ocad_math::deterministic::atan2(b, a);
                        vec![base, base + std::f64::consts::PI]
                    }
                }
                SilhouetteView::Perspective(eye) => {
                    let eye = Point3::new(eye[0], eye[1], eye[2]);
                    extrusion_perspective_roots(
                        center, x_axis, y_axis, x_radius, y_radius, ext.dir, eye,
                    )
                }
            };
            for u in roots {
                let (point, _) =
                    conic_profile_point_deriv(center, x_axis, y_axis, x_radius, y_radius, u);
                out.push(SurfaceCandidate::Line {
                    origin: point,
                    direction: ext.dir,
                });
            }
        }
        Surface::Sphere(sphere) => {
            if let Some((center, normal, radius)) =
                sphere_silhouette_circle(sphere.center(), sphere.radius(), view)
                && let Some(candidate) = circle_candidate(center, normal, radius)
            {
                out.push(candidate);
            }
        }
        Surface::Torus(torus) => {
            for candidate in torus_circle_candidates(
                torus.center(),
                torus.z_dir(),
                torus.major_radius(),
                torus.minor_radius(),
                view,
            ) {
                out.push(SurfaceCandidate::Circle {
                    center: candidate.center,
                    x_axis: candidate.x_axis,
                    y_axis: candidate.y_axis,
                    radius: candidate.radius,
                });
            }
        }
        Surface::Revolution(rev) => match &rev.basis {
            Curve3::Line(line) => {
                let axis = rev.dir.normalize();
                let derivative = line.derivative();
                let len = derivative.norm();
                if len <= 1.0e-12 {
                    return out;
                }
                let d = derivative / len;
                let w = line.origin() - rev.origin;
                let x = perpendicular(axis);
                let y = axis.cross(&x).normalize();
                if d.cross(&axis).norm() <= 1.0e-9 {
                    let radial = w - axis * w.dot(&axis);
                    let radius = radial.norm();
                    if radius > 1.0e-9 {
                        out.extend(cylinder_line_candidates(
                            rev.origin, axis, x, y, radius, view,
                        ));
                    }
                } else {
                    let w_perp = w - axis * w.dot(&axis);
                    let d_perp = d - axis * d.dot(&axis);
                    let denom = d_perp.norm_squared();
                    if denom > 1.0e-18 {
                        let s = -w_perp.dot(&d_perp) / denom;
                        let apex = line.origin() + d * s;
                        let off_axis = (apex - rev.origin) - axis * (apex - rev.origin).dot(&axis);
                        if off_axis.norm() <= 1.0e-8 * (1.0 + w.norm()) {
                            let mut cone_axis = axis;
                            if d.dot(&cone_axis) < 0.0 {
                                cone_axis = -cone_axis;
                            }
                            let cos_half = d.dot(&cone_axis).clamp(-1.0, 1.0);
                            let half = ocad_math::deterministic::acos(cos_half);
                            if half > 1.0e-9 && half < std::f64::consts::FRAC_PI_2 - 1.0e-9 {
                                let cx = perpendicular(cone_axis);
                                let cy = cone_axis.cross(&cx).normalize();
                                out.extend(cone_line_candidates(
                                    apex, cone_axis, cx, cy, half, view,
                                ));
                            }
                        }
                    }
                }
            }
            Curve3::Circle(circle) => {
                if !axis_in_plane(rev.origin, rev.dir, circle.center(), circle.normal()) {
                    return out;
                }
                let w = circle.center() - rev.origin;
                let h = w.dot(&rev.dir);
                let axis_center = Point3::from(rev.origin.coords + rev.dir * h);
                let major = (circle.center() - axis_center).norm();
                if major <= 1.0e-9 * (1.0 + circle.radius() + w.norm()) {
                    if let Some((center, normal, radius)) =
                        sphere_silhouette_circle(circle.center(), circle.radius(), view)
                        && let Some(candidate) = circle_candidate(center, normal, radius)
                    {
                        out.push(candidate);
                    }
                } else {
                    for candidate in
                        torus_circle_candidates(axis_center, rev.dir, major, circle.radius(), view)
                    {
                        out.push(SurfaceCandidate::Circle {
                            center: candidate.center,
                            x_axis: candidate.x_axis,
                            y_axis: candidate.y_axis,
                            radius: candidate.radius,
                        });
                    }
                }
            }
            Curve3::Ellipse(ellipse) => {
                if !axis_in_plane(rev.origin, rev.dir, ellipse.center(), ellipse.normal()) {
                    return out;
                }
                let w = ellipse.center() - rev.origin;
                let h = w.dot(&rev.dir);
                let axis_center = Point3::from(rev.origin.coords + rev.dir * h);
                if (ellipse.center() - axis_center).norm()
                    > 1.0e-9 * (1.0 + w.norm() + ellipse.major_radius())
                {
                    return out;
                }
                let angular = 1.0e-9;
                let ax = ellipse.x_dir().dot(&rev.dir).abs();
                let ay = ellipse.y_dir().dot(&rev.dir).abs();
                let (radial, axial) = if (ax - 1.0).abs() <= angular {
                    (ellipse.minor_radius(), ellipse.major_radius())
                } else if (ay - 1.0).abs() <= angular {
                    (ellipse.major_radius(), ellipse.minor_radius())
                } else {
                    return out;
                };
                if !radial.is_finite() || !axial.is_finite() || radial <= 0.0 || axial <= 0.0 {
                    return out;
                }
                let axis = rev.dir;
                let (plane_center, normal, rhs) = match view {
                    SilhouetteView::Parallel(v) => {
                        let d = Vector3::new(v[0], v[1], v[2]).normalize();
                        (ellipse.center(), spheroid_map(axis, radial, axial, d), 1.0)
                    }
                    SilhouetteView::Perspective(eye) => {
                        let eye = Point3::new(eye[0], eye[1], eye[2]);
                        let w = eye - ellipse.center();
                        let m = spheroid_map(axis, radial, axial, w);
                        let s = w.dot(&m);
                        if !s.is_finite() || s <= 1.0 {
                            return out;
                        }
                        let rhs = 1.0 - 1.0 / s;
                        if !rhs.is_finite() || rhs <= 0.0 {
                            return out;
                        }
                        (ellipse.center() + w / s, m, rhs)
                    }
                };
                if normal.norm() <= 1e-300 || rhs <= 1e-30 {
                    return out;
                }
                let u = perpendicular(normal);
                let v = normal.cross(&u).normalize();
                let q00 = u.dot(&spheroid_map(axis, radial, axial, u));
                let q01 = u.dot(&spheroid_map(axis, radial, axial, v));
                let q11 = v.dot(&spheroid_map(axis, radial, axial, v));
                if q00 <= 0.0 || q11 <= 0.0 {
                    return out;
                }
                let l11 = q00.sqrt();
                let l21 = q01 / l11;
                let rem = q11 - l21 * l21;
                if rem <= 0.0 {
                    return out;
                }
                let l22 = rem.sqrt();
                let scale = rhs.sqrt();
                let u_coef = u * (scale / l11);
                let v_coef = v * (scale / l22) - u * (scale * l21 / (l11 * l22));
                if let Some((x_axis, x_radius, y_axis, y_radius)) = principal_axes(u_coef, v_coef) {
                    out.push(SurfaceCandidate::Ellipse {
                        center: plane_center,
                        x_axis,
                        y_axis,
                        x_radius,
                        y_radius,
                    });
                }
            }
            _ => {}
        },
        _ => {}
    }
    out
}

fn match_surface_candidate(
    candidate: SurfaceCandidate,
    points: &[Point3<f64>],
    closed: bool,
    placement: &Rigid3,
    tolerance: f64,
) -> Option<HlrExactCurve> {
    match candidate {
        SurfaceCandidate::Line { origin, direction } => {
            if direction.norm() <= f64::EPSILON {
                return None;
            }
            let dir = direction.normalize();
            for &point in points {
                let offset = point - origin;
                let along = offset.dot(&dir);
                if (offset - dir * along).norm() > tolerance {
                    return None;
                }
            }
            let first = *points.first()?;
            let last = *points.last()?;
            let mut t0 = (first - origin).dot(&dir);
            let mut t1 = (last - origin).dot(&dir);
            if closed && (t1 - t0).abs() <= tolerance {
                let mut min = f64::INFINITY;
                let mut max = f64::NEG_INFINITY;
                for &point in points {
                    let t = (point - origin).dot(&dir);
                    min = min.min(t);
                    max = max.max(t);
                }
                t0 = min;
                t1 = max;
            }
            if (t1 - t0).abs() <= 1.0e-12 {
                return None;
            }
            Some(HlrExactCurve::Line {
                start: placement.apply_point(origin + dir * t0),
                end: placement.apply_point(origin + dir * t1),
            })
        }
        SurfaceCandidate::Circle {
            center,
            x_axis,
            y_axis,
            radius,
        } => {
            let (start_angle, sweep_angle) = conic_arc_angles(
                points, center, x_axis, y_axis, radius, radius, closed, tolerance,
            )?;
            Some(HlrExactCurve::Circle {
                center: placement.apply_point(center),
                x_axis: placement.apply_vector(x_axis.normalize()),
                y_axis: placement.apply_vector(y_axis.normalize()),
                radius,
                start_angle,
                sweep_angle,
            })
        }
        SurfaceCandidate::Ellipse {
            center,
            x_axis,
            y_axis,
            x_radius,
            y_radius,
        } => {
            let (start_angle, sweep_angle) = conic_arc_angles(
                points, center, x_axis, y_axis, x_radius, y_radius, closed, tolerance,
            )?;
            if (x_radius - y_radius).abs() <= 1.0e-9 * x_radius.max(y_radius) {
                let x = x_axis.normalize();
                let normal = x_axis.cross(&y_axis).normalize();
                let y = normal.cross(&x);
                return Some(HlrExactCurve::Circle {
                    center: placement.apply_point(center),
                    x_axis: placement.apply_vector(x),
                    y_axis: placement.apply_vector(y),
                    radius: x_radius,
                    start_angle,
                    sweep_angle,
                });
            }
            Some(HlrExactCurve::Ellipse {
                center: placement.apply_point(center),
                x_axis: placement.apply_vector(x_axis.normalize()),
                y_axis: placement.apply_vector(y_axis.normalize()),
                x_radius,
                y_radius,
                start_angle,
                sweep_angle,
            })
        }
    }
}

fn exact_silhouette_curve(
    surface: &Surface,
    view: &SilhouetteView,
    points: &[Point3<f64>],
    closed: bool,
    placement: &Rigid3,
    params: &HlrParams,
) -> Option<HlrExactCurve> {
    if points.len() < 2 {
        return None;
    }
    let scale = points
        .iter()
        .fold(0.0f64, |m, p| m.max(p.coords.norm()))
        .max(1.0);
    if let Some(line) = exact_line_from_points(points, placement, 1.0e-6 * scale) {
        return Some(line);
    }
    let tolerance = params
        .tolerance
        .max(params.tolerances.linear)
        .max(1.0e-4 * scale);
    surface_silhouette_candidates(surface, view)
        .into_iter()
        .find_map(|candidate| {
            match_surface_candidate(candidate, points, closed, placement, tolerance)
        })
}

pub(crate) fn exact_mesh_silhouette_curve(
    surface: &Surface,
    view: &SilhouetteView,
    points: &[Point3<f64>],
    closed: bool,
    placement: &Rigid3,
    tolerance: f64,
) -> Option<HlrExactCurve> {
    if points.len() < 2 {
        return None;
    }
    surface_silhouette_candidates(surface, view)
        .into_iter()
        .find_map(|candidate| {
            match_surface_candidate(candidate, points, closed, placement, tolerance)
        })
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::hidden::HlrVisibility;
    use ocad_build::prim;

    #[test]
    fn box_edges_report_exact_line_shapes() {
        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::parallel(
            nalgebra::Vector3::new(-1.0, -1.0, -1.0),
            nalgebra::Vector3::z(),
        )
        .unwrap();
        let curves = hlr_lines(&body, &view, &HlrParams::new(1.0e-4), &CancelToken::new()).unwrap();
        assert!(!curves.is_empty());
        for curve in &curves {
            assert!(
                matches!(curve.shape, crate::HlrCurveShape::Line { .. }),
                "box edge must project as an exact line: {:?}",
                curve.shape
            );
        }
    }

    #[test]
    fn cylinder_axis_view_reports_arc_shapes() {
        let body = prim::cylinder_solid(1.0, 2.0).unwrap();
        let view = HlrView::parallel(
            nalgebra::Vector3::new(0.0, 0.0, -1.0),
            nalgebra::Vector3::y(),
        )
        .unwrap();
        let curves = hlr_lines(&body, &view, &HlrParams::new(1.0e-3), &CancelToken::new()).unwrap();
        let arcs: Vec<_> = curves
            .iter()
            .filter_map(|curve| match curve.shape {
                crate::HlrCurveShape::Arc {
                    center,
                    radius,
                    full,
                    ..
                } => Some((center, radius, full)),
                _ => None,
            })
            .collect();
        assert!(
            !arcs.is_empty(),
            "cylinder cap circle must report an arc: {:?}",
            curves
                .iter()
                .map(|c| (c.kind, c.visibility, c.shape, c.screen.len()))
                .collect::<Vec<_>>()
        );
        assert!(arcs.iter().any(|(center, radius, _)| {
            center[0].abs() < 1.0e-6 && center[1].abs() < 1.0e-6 && (radius - 1.0).abs() < 1.0e-6
        }));
    }

    #[test]
    fn oblique_cylinder_caps_report_ellipse_shapes() {
        let body = prim::cylinder_solid(1.0, 2.0).unwrap();
        let view = HlrView::parallel(
            nalgebra::Vector3::new(1.0, -1.0, -0.5),
            nalgebra::Vector3::z(),
        )
        .unwrap();
        let curves = hlr_lines(&body, &view, &HlrParams::new(1.0e-3), &CancelToken::new()).unwrap();
        let forward = view.parallel_direction().unwrap();
        let minor = forward.z.abs();
        let mut full_ellipses = 0;
        let mut ellipses = 0;
        for curve in &curves {
            let crate::HlrCurveShape::Ellipse {
                center,
                x_axis,
                y_axis,
                sweep_angle,
                full,
                ..
            } = curve.shape
            else {
                continue;
            };
            ellipses += 1;
            if full {
                full_ellipses += 1;
            }
            assert!(
                ((sweep_angle.abs() - std::f64::consts::TAU).abs() < 1.0e-3) == full,
                "full flag must reflect a whole ellipse"
            );
            let det = x_axis[0] * y_axis[1] - x_axis[1] * y_axis[0];
            assert!(det.abs() > 1.0e-6, "projected cap must not be edge-on");
            for point in &curve.screen {
                let d = [point[0] - center[0], point[1] - center[1]];
                let a = (d[0] * y_axis[1] - d[1] * y_axis[0]) / det;
                let b = (x_axis[0] * d[1] - x_axis[1] * d[0]) / det;
                let radius = (a * a + b * b).sqrt();
                assert!(
                    (radius - 1.0).abs() < 1.0e-3,
                    "cap point off the unit-circle preimage: radius {radius}"
                );
            }
            let uu = x_axis[0] * x_axis[0] + x_axis[1] * x_axis[1];
            let vv = y_axis[0] * y_axis[0] + y_axis[1] * y_axis[1];
            let trace = uu + vv;
            let disc = (trace * trace - 4.0 * det * det).max(0.0).sqrt();
            let major = (0.5 * (trace + disc)).sqrt();
            let minor_axis = (0.5 * (trace - disc).max(0.0)).sqrt();
            assert!(
                (major - 1.0).abs() < 1.0e-6,
                "cap major semi-axis must equal the circle radius: {major}"
            );
            assert!(
                (minor_axis - minor).abs() < 1.0e-6,
                "cap minor semi-axis must equal r*|n.f|: {minor_axis} vs {minor}"
            );
        }
        assert!(
            ellipses > 0,
            "oblique cylinder caps must report ellipse shapes: {:?}",
            curves
                .iter()
                .map(|c| (c.kind, c.visibility, c.shape))
                .collect::<Vec<_>>()
        );
        assert!(full_ellipses > 0, "a cap circle must stay a full ellipse");
    }

    #[test]
    fn mesh_candidates_cover_extrusion_perspective_and_revolution_lines() {
        let circle =
            ocad_geom::Circle3::try_new(Point3::origin(), Vector3::x(), Vector3::y(), 1.0).unwrap();
        let extrusion =
            ocad_brep::ExtrusionSurface::try_new(Curve3::Circle(circle), Vector3::z()).unwrap();
        let surface = Surface::Extrusion(extrusion);
        let expected_x: f64 = 0.25;
        let expected_y = (1.0 - expected_x * expected_x).sqrt();
        let points = vec![
            Point3::new(expected_x, expected_y, 0.0),
            Point3::new(expected_x, expected_y, 1.0),
            Point3::new(expected_x, expected_y, 2.0),
        ];
        let exact = exact_mesh_silhouette_curve(
            &surface,
            &SilhouetteView::Perspective([4.0, 0.0, 0.0]),
            &points,
            false,
            &Rigid3::identity(),
            1.0e-6,
        )
        .expect("perspective extrusion generator must match a line candidate");
        let HlrExactCurve::Line { start, end } = exact else {
            panic!("expected a line: {exact:?}");
        };
        assert!((start.x - expected_x).abs() < 1.0e-6);
        assert!((start.y - expected_y).abs() < 1.0e-6);
        assert!((end.z - 2.0).abs() < 1.0e-6);

        let line = ocad_geom::Line3::try_new(Point3::new(2.0, 0.0, 0.0), Vector3::z()).unwrap();
        let revolution = ocad_brep::RevolutionSurface::try_new(
            Curve3::Line(line),
            Point3::origin(),
            Vector3::z(),
        )
        .unwrap();
        let surface = Surface::Revolution(revolution);
        let points = vec![
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 1.0),
            Point3::new(2.0, 0.0, 2.0),
        ];
        let exact = exact_mesh_silhouette_curve(
            &surface,
            &SilhouetteView::Parallel([0.0, -1.0, 0.0]),
            &points,
            false,
            &Rigid3::identity(),
            1.0e-6,
        )
        .expect("revolution cylinder generator must match a line candidate");
        let HlrExactCurve::Line { start, end } = exact else {
            panic!("expected a line: {exact:?}");
        };
        assert!((start.x - 2.0).abs() < 1.0e-6);
        assert!((start.y).abs() < 1.0e-6);
        assert!((end.z - 2.0).abs() < 1.0e-6);
    }

    #[test]
    fn exact_edge_curve_maps_ellipses() {
        let ellipse = ocad_geom::Ellipse3::try_new(
            Point3::new(1.0, 2.0, 3.0),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            2.0,
            0.5,
        )
        .unwrap();
        let curve = Curve3::Ellipse(ellipse);
        let exact = exact_edge_curve(&curve, (0.25, 1.25)).unwrap();
        match exact {
            HlrExactCurve::Ellipse {
                center,
                x_axis,
                y_axis,
                x_radius,
                y_radius,
                start_angle,
                sweep_angle,
            } => {
                assert_eq!(center, Point3::new(1.0, 2.0, 3.0));
                assert_eq!(x_axis, nalgebra::Vector3::x());
                assert_eq!(y_axis, nalgebra::Vector3::y());
                assert_eq!(x_radius, 2.0);
                assert_eq!(y_radius, 0.5);
                assert_eq!(start_angle, 0.25);
                assert_eq!(sweep_angle, 1.0);
            }
            other => panic!("expected an ellipse carrier: {other:?}"),
        }
    }

    #[test]
    fn box_oblique_view_has_nine_visible_and_three_hidden_edges() {
        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::parallel(
            nalgebra::Vector3::new(-1.0, -1.0, -1.0),
            nalgebra::Vector3::z(),
        )
        .unwrap();
        let curves = hlr_lines(&body, &view, &HlrParams::new(1.0e-4), &CancelToken::new()).unwrap();
        let visible = curves
            .iter()
            .filter(|c| c.visibility == HlrVisibility::Visible)
            .count();
        let hidden = curves
            .iter()
            .filter(|c| c.visibility == HlrVisibility::Hidden)
            .count();
        let uncertain = curves
            .iter()
            .filter(|c| c.visibility == HlrVisibility::Uncertain)
            .count();
        assert_eq!(
            visible, 9,
            "visible {visible} hidden {hidden} uncertain {uncertain}"
        );
        assert_eq!(
            hidden, 3,
            "visible {visible} hidden {hidden} uncertain {uncertain}"
        );
        assert_eq!(uncertain, 0);
        assert!(
            curves.iter().all(|c| c.kind == HlrLineKind::Sharp),
            "planar faces add no outlines"
        );
    }

    #[test]
    fn cylinder_side_view_keeps_its_silhouette_generators() {
        let body = prim::cylinder_solid(1.0, 2.0).unwrap();
        let view = HlrView::parallel(
            nalgebra::Vector3::new(0.0, -1.0, 0.0),
            nalgebra::Vector3::z(),
        )
        .unwrap();
        let curves = hlr_lines(&body, &view, &HlrParams::new(1.0e-3), &CancelToken::new()).unwrap();
        let outlines: Vec<_> = curves
            .iter()
            .filter(|c| c.kind == HlrLineKind::Outline)
            .collect();
        assert!(!outlines.is_empty(), "cylinder outline missing");
        for curve in &outlines {
            for &[x, _, z] in &curve.points {
                assert!((x.abs() - 1.0).abs() < 1.0e-3, "outline off radius: {x}");
                assert!(
                    (-1.0e-6..=2.0 + 1.0e-6).contains(&z),
                    "outline off height: {z}"
                );
            }
        }
        assert!(
            outlines
                .iter()
                .any(|c| c.visibility == HlrVisibility::Visible)
        );
    }

    #[test]
    fn oblique_torus_contour_is_visible() {
        let body = prim::torus_solid(30.0, 10.0).unwrap();
        let view = HlrView::parallel(
            nalgebra::Vector3::new(-1.0, 1.0, -1.0),
            nalgebra::Vector3::new(-1.0, 1.0, 2.0),
        )
        .unwrap();
        let curves = hlr_lines(&body, &view, &HlrParams::new(0.01), &CancelToken::new()).unwrap();
        let outlines: Vec<_> = curves
            .iter()
            .filter(|curve| curve.kind == HlrLineKind::Outline)
            .collect();
        assert!(!outlines.is_empty(), "oblique torus contour missing");
        assert!(
            outlines
                .iter()
                .all(|curve| curve.visibility == HlrVisibility::Visible),
            "oblique torus contour self-occludes: {outlines:?}"
        );
        let visible: f64 = curves
            .iter()
            .filter(|curve| curve.visibility == HlrVisibility::Visible)
            .map(|curve| {
                curve
                    .screen
                    .windows(2)
                    .map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]))
                    .sum::<f64>()
            })
            .sum();
        assert!(
            (visible - 302.685).abs() < 1.0,
            "torus contour length {visible}"
        );
    }

    #[test]
    fn full_sphere_body_draws_its_visible_silhouette_circle() {
        let body = prim::sphere_solid(10.0).unwrap();
        let view = HlrView::parallel(Vector3::new(0.0, -1.0, 0.0), Vector3::z()).unwrap();
        let curves = hlr_lines(&body, &view, &HlrParams::new(1.0e-3), &CancelToken::new()).unwrap();
        let outlines: Vec<_> = curves
            .iter()
            .filter(|curve| curve.kind == HlrLineKind::Outline)
            .collect();
        assert_eq!(outlines.len(), 1, "full sphere has one silhouette circle");
        assert_eq!(outlines[0].visibility, HlrVisibility::Visible);
        let crate::HlrCurveShape::Arc {
            center,
            radius,
            full,
            ..
        } = outlines[0].shape
        else {
            panic!(
                "sphere silhouette must stay an exact arc: {:?}",
                outlines[0].shape
            );
        };
        assert!(center[0].abs() < 1.0e-6 && center[1].abs() < 1.0e-6);
        assert!((radius - 10.0).abs() < 1.0e-6);
        assert!(full);
    }

    #[test]
    fn cylinder_side_generators_carry_exact_line_shapes() {
        let body = prim::cylinder_solid(1.0, 2.0).unwrap();
        let view = HlrView::parallel(
            nalgebra::Vector3::new(0.0, -1.0, 0.0),
            nalgebra::Vector3::z(),
        )
        .unwrap();
        let curves = hlr_lines(&body, &view, &HlrParams::new(1.0e-3), &CancelToken::new()).unwrap();
        let outlines: Vec<_> = curves
            .iter()
            .filter(|c| c.kind == HlrLineKind::Outline)
            .collect();
        assert!(!outlines.is_empty(), "cylinder outline missing");
        for curve in &outlines {
            let crate::HlrCurveShape::Line { start, end } = curve.shape else {
                panic!(
                    "cylinder generator must report an exact line: {:?}",
                    curve.shape
                );
            };
            assert!(
                (start[0] - end[0]).abs() < 1.0e-6,
                "side-view generator must stay vertical on screen"
            );
            assert!(
                ((end[1] - start[1]).abs() - 2.0).abs() < 1.0e-6,
                "generator must span the cylinder height: {:?} {:?}",
                start,
                end
            );
        }
    }

    fn sphere_patch_body() -> Body {
        let mut b = ocad_build::BodyBuilder::new();
        let v = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let circle = ocad_geom::Circle3::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            1.0,
        )
        .unwrap();
        let edge = b
            .add_edge(
                ocad_brep::Curve3::Circle(circle),
                (0.0, std::f64::consts::TAU),
                v,
                v,
                &ocad_math::Tolerances::spike(),
            )
            .unwrap();
        let sphere = ocad_geom::Sphere::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            nalgebra::Vector3::z(),
            1.0,
        )
        .unwrap();
        b.add_face(
            ocad_brep::Surface::Sphere(sphere),
            true,
            vec![ocad_topo::Loop {
                uses: vec![ocad_topo::EdgeUse {
                    edge,
                    sense: ocad_topo::Sense::Forward,
                }],
            }],
            &ocad_math::Tolerances::spike(),
        )
        .unwrap();
        b.build()
    }

    #[test]
    fn sphere_outline_reports_an_exact_arc_shape() {
        let body = sphere_patch_body();
        let view = HlrView::parallel(
            nalgebra::Vector3::new(-1.0, -2.0, -3.0),
            nalgebra::Vector3::z(),
        )
        .unwrap();
        let curves = hlr_lines(&body, &view, &HlrParams::new(1.0e-3), &CancelToken::new()).unwrap();
        let arcs: Vec<_> = curves
            .iter()
            .filter_map(|curve| match curve.shape {
                crate::HlrCurveShape::Arc {
                    center,
                    radius,
                    full,
                    ..
                } if curve.kind == HlrLineKind::Outline => Some((center, radius, full)),
                _ => None,
            })
            .collect();
        assert!(
            !arcs.is_empty(),
            "sphere outline must report an exact arc: {:?}",
            curves
                .iter()
                .map(|c| (c.kind, c.visibility, c.shape))
                .collect::<Vec<_>>()
        );
        assert!(arcs.iter().all(|(center, radius, _)| {
            center[0].abs() < 1.0e-6 && center[1].abs() < 1.0e-6 && (radius - 1.0).abs() < 1.0e-6
        }));
    }

    #[test]
    fn torus_axis_view_reports_exact_circle_shapes() {
        let body = prim::torus_solid(2.0, 0.5).unwrap();
        let view = HlrView::parallel(
            nalgebra::Vector3::new(0.0, 0.0, -1.0),
            nalgebra::Vector3::y(),
        )
        .unwrap();
        let curves = hlr_lines(&body, &view, &HlrParams::new(1.0e-3), &CancelToken::new()).unwrap();
        let radii: Vec<f64> = curves
            .iter()
            .filter_map(|curve| match curve.shape {
                crate::HlrCurveShape::Arc { radius, .. } => Some(radius),
                _ => None,
            })
            .collect();
        assert!(!radii.is_empty(), "torus equators must report exact arcs");
        assert!(radii.iter().any(|r| (r - 2.5).abs() < 1.0e-6));
        assert!(radii.iter().any(|r| (r - 1.5).abs() < 1.0e-6));
    }

    #[test]
    fn revolution_spheroid_silhouette_reports_an_exact_ellipse_carrier() {
        let ellipse = ocad_geom::Ellipse3::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::z(),
            2.0,
            1.5,
        )
        .unwrap();
        let rev = ocad_brep::RevolutionSurface::try_new(
            Curve3::Ellipse(ellipse),
            Point3::origin(),
            nalgebra::Vector3::z(),
        )
        .unwrap();
        let surface = Surface::Revolution(rev);
        let points: Vec<Point3<f64>> = (0..32)
            .map(|k| {
                let angle = std::f64::consts::TAU * k as f64 / 32.0;
                Point3::new(0.0, 2.0 * angle.cos(), 1.5 * angle.sin())
            })
            .collect();
        let exact = exact_silhouette_curve(
            &surface,
            &SilhouetteView::Parallel([1.0, 0.0, 0.0]),
            &points,
            true,
            &Rigid3::identity(),
            &HlrParams::new(1.0e-3),
        )
        .expect("spheroid silhouette must carry an exact ellipse");
        let HlrExactCurve::Ellipse {
            center,
            x_axis,
            y_axis,
            x_radius,
            y_radius,
            start_angle,
            sweep_angle,
        } = exact
        else {
            panic!("expected an ellipse carrier: {exact:?}");
        };
        assert!((center - Point3::origin()).norm() < 1.0e-9);
        assert!(x_axis.dot(&nalgebra::Vector3::x()).abs() < 1.0e-9);
        assert!(y_axis.dot(&nalgebra::Vector3::x()).abs() < 1.0e-9);
        let mut radii = [x_radius, y_radius];
        radii.sort_by(f64::total_cmp);
        assert!((radii[0] - 1.5).abs() < 1.0e-6, "minor {radii:?}");
        assert!((radii[1] - 2.0).abs() < 1.0e-6, "major {radii:?}");
        assert!(
            (start_angle.is_finite() && (sweep_angle.abs() - std::f64::consts::TAU).abs() < 1.0e-6)
        );
        for &point in &points {
            let d = point - center;
            let cx = d.dot(&x_axis) / x_radius;
            let sy = d.dot(&y_axis) / y_radius;
            let angle = ocad_math::deterministic::atan2(sy, cx);
            let (sin, cos) = (
                ocad_math::deterministic::sin(angle),
                ocad_math::deterministic::cos(angle),
            );
            let on = center + (x_axis * (x_radius * cos) + y_axis * (y_radius * sin));
            assert!((point - on).norm() < 1.0e-6, "point off carrier: {point:?}");
        }
    }

    #[test]
    fn perspective_sphere_outline_is_drawn() {
        let mut b = ocad_build::BodyBuilder::new();
        let v = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let circle = ocad_geom::Circle3::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            1.0,
        )
        .unwrap();
        let edge = b
            .add_edge(
                ocad_brep::Curve3::Circle(circle),
                (0.0, std::f64::consts::TAU),
                v,
                v,
                &ocad_math::Tolerances::spike(),
            )
            .unwrap();
        let sphere = ocad_geom::Sphere::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            nalgebra::Vector3::z(),
            1.0,
        )
        .unwrap();
        b.add_face(
            ocad_brep::Surface::Sphere(sphere),
            true,
            vec![ocad_topo::Loop {
                uses: vec![ocad_topo::EdgeUse {
                    edge,
                    sense: ocad_topo::Sense::Forward,
                }],
            }],
            &ocad_math::Tolerances::spike(),
        )
        .unwrap();
        let body = b.build();
        let view = HlrView::perspective(
            Point3::new(4.0, 0.0, 0.0),
            Point3::origin(),
            nalgebra::Vector3::z(),
        )
        .unwrap();
        let curves = hlr_lines(&body, &view, &HlrParams::new(1.0e-3), &CancelToken::new()).unwrap();
        assert!(
            curves
                .iter()
                .any(|c| c.kind == HlrLineKind::Outline && !c.points.is_empty()),
            "sphere outline missing"
        );
    }

    #[test]
    fn placed_scene_rotates_and_translates_strokes() {
        let body = prim::box_solid([-0.5, -0.5, -0.5], 1.0, 1.0, 1.0).unwrap();
        let angle = std::f64::consts::FRAC_PI_2;
        let (s, c) = (angle.sin(), angle.cos());
        let rotation = nalgebra::Matrix3::new(c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0);
        let placement = Rigid3::new(rotation, nalgebra::Vector3::new(10.0, 0.0, 0.0));
        let view = HlrView::parallel(
            nalgebra::Vector3::new(-1.0, -1.0, -1.0),
            nalgebra::Vector3::z(),
        )
        .unwrap();
        let curves = hlr_scene_lines(
            &[HlrPlacedBody {
                body: &body,
                placement,
            }],
            &view,
            &HlrParams::new(1.0e-4),
            &CancelToken::new(),
        )
        .unwrap();
        let visible = curves
            .iter()
            .filter(|c| c.visibility == HlrVisibility::Visible)
            .count();
        let hidden = curves
            .iter()
            .filter(|c| c.visibility == HlrVisibility::Hidden)
            .count();
        assert_eq!(visible, 9);
        assert_eq!(hidden, 3);
        for curve in &curves {
            for p in &curve.points {
                assert!((9.5..=10.5).contains(&p[0]), "x out of placed box: {p:?}");
                assert!((-0.5 - 1.0e-9..=0.5 + 1.0e-9).contains(&p[1]));
                assert!((-0.5 - 1.0e-9..=0.5 + 1.0e-9).contains(&p[2]));
            }
        }
    }

    #[test]
    fn placed_scene_hides_the_rear_body() {
        let front = prim::box_solid([-1.0, -1.0, 2.0], 4.0, 4.0, 1.0).unwrap();
        let rear = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::parallel(
            nalgebra::Vector3::new(0.0, 0.0, -1.0),
            nalgebra::Vector3::y(),
        )
        .unwrap();
        let curves = hlr_scene_lines(
            &[
                HlrPlacedBody {
                    body: &front,
                    placement: Rigid3::identity(),
                },
                HlrPlacedBody {
                    body: &rear,
                    placement: Rigid3::identity(),
                },
            ],
            &view,
            &HlrParams::new(1.0e-4),
            &CancelToken::new(),
        )
        .unwrap();
        let rear_curves: Vec<_> = curves.iter().filter(|c| c.body == 1).collect();
        assert!(!rear_curves.is_empty(), "rear body curves missing");
        assert!(
            rear_curves
                .iter()
                .all(|c| c.visibility == HlrVisibility::Hidden),
            "rear body must be hidden by the front body"
        );
        assert!(curves.iter().any(|c| c.body == 0));
    }

    #[test]
    fn invalid_placement_is_rejected() {
        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let placed = HlrPlacedBody {
            body: &body,
            placement: Rigid3::new(
                nalgebra::Matrix3::identity() * 2.0,
                nalgebra::Vector3::zeros(),
            ),
        };
        let view = HlrView::parallel(
            nalgebra::Vector3::new(0.0, 0.0, -1.0),
            nalgebra::Vector3::y(),
        )
        .unwrap();
        let result = hlr_scene_lines(
            &[placed],
            &view,
            &HlrParams::new(1.0e-4),
            &CancelToken::new(),
        );
        assert!(matches!(result, Err(HlrLinesError::Hlr(_))));
    }
}
