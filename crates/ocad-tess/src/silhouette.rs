//! View-dependent silhouette curves of a body's faces (T-08).
//!
//! A silhouette is the curve on a face where its surface normal turns from
//! facing the viewer to facing away. Planes, cylinders, cones, spheres and
//! axis-viewed tori use closed-form solutions; other faces trace the zero
//! set of `normal . sight` over the face's trimmed parameter domain by
//! grid contouring, Newton refinement onto the exact zero, and clipping to
//! the face boundary. Points are returned as polylines with their surface
//! parameters. Sharp and smooth edges are reported separately by the
//! tessellation edge polylines (T-05); these curves are the face outlines.
//! Faces whose trimmed domain cannot be built are skipped.

use std::collections::BTreeMap;

use nalgebra::{Point3, Vector2, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_geom::{Circle3, Ellipse3};
use ocad_topo::FaceId;

use crate::cancel::CancelToken;
use crate::face::{self, FacePoints, FaceRegion, UvCache};
use crate::mapping::{SurfaceEval, period_shift, unwrap_periodic};
use crate::predicates::chord_step_angle;
use crate::{Sampling, TessError, TessellationParams};
use ocad_math::deterministic;

const TAU: f64 = std::f64::consts::TAU;
const PI: f64 = std::f64::consts::PI;
const ANGULAR_EPS: f64 = 1e-9;

/// How a body is seen for silhouette extraction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SilhouetteView {
    /// Parallel projection along a finite non-zero direction.
    Parallel([f64; 3]),
    /// Perspective projection from a finite eye point.
    Perspective([f64; 3]),
}

/// Silhouette extraction controls.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SilhouetteParams {
    /// Largest allowed distance from an output segment to the exact
    /// silhouette, in model units.
    pub tolerance: f64,
    /// Grid cells along the longer parameter direction for traced surfaces.
    pub grid: usize,
}

impl Default for SilhouetteParams {
    fn default() -> Self {
        Self {
            tolerance: 0.05,
            grid: 128,
        }
    }
}

impl SilhouetteParams {
    /// Builds explicit controls.
    pub const fn new(tolerance: f64, grid: usize) -> Self {
        Self { tolerance, grid }
    }
}

/// One view-dependent silhouette polyline on a face.
#[derive(Debug, Clone, PartialEq)]
pub struct SilhouetteCurve {
    /// The face the curve lies on.
    pub face: FaceId,
    /// Polyline points in the face's surface parameter order.
    pub points: Vec<[f64; 3]>,
    /// Surface parameters of each point in the face's own `(u, v)` frame.
    pub uv: Vec<[f64; 2]>,
    /// Whether the curve closes onto its first point.
    pub closed: bool,
}

impl SilhouetteCurve {
    /// Total polyline length in model units.
    pub fn length(&self) -> f64 {
        self.points
            .windows(2)
            .map(|w| {
                let d = [w[1][0] - w[0][0], w[1][1] - w[0][1], w[1][2] - w[0][2]];
                (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt()
            })
            .sum()
    }
}

#[derive(Clone, Copy)]
enum View {
    Parallel(Vector3<f64>),
    Perspective(Point3<f64>),
}

impl View {
    fn sight(&self, p: Point3<f64>) -> Vector3<f64> {
        match self {
            View::Parallel(d) => *d,
            View::Perspective(eye) => {
                let w = p - eye;
                let len = w.norm();
                if len > 1e-300 {
                    w / len
                } else {
                    Vector3::zeros()
                }
            }
        }
    }

    /// `normal . sight` without normalizing the sight vector; analytic
    /// generators use this form because it stays sinusoidal around the axis.
    fn raw_dot(&self, normal: Vector3<f64>, p: Point3<f64>) -> f64 {
        match self {
            View::Parallel(d) => normal.dot(d),
            View::Perspective(eye) => normal.dot(&(p - eye)),
        }
    }

    fn scale_at(&self, p: Point3<f64>) -> f64 {
        match self {
            View::Parallel(_) => 1.0,
            View::Perspective(eye) => 1.0 + (p - eye).norm(),
        }
    }
}

fn parse_view(view: &SilhouetteView) -> Result<View, TessError> {
    match view {
        SilhouetteView::Parallel(v) => {
            let vector = Vector3::new(v[0], v[1], v[2]);
            if !vector.iter().all(|x| x.is_finite()) || vector.norm() <= 1e-12 {
                return Err(TessError::InvalidParameter("silhouette view direction"));
            }
            Ok(View::Parallel(vector.normalize()))
        }
        SilhouetteView::Perspective(p) => {
            if !p.iter().all(|x| x.is_finite()) {
                return Err(TessError::InvalidParameter("silhouette view point"));
            }
            Ok(View::Perspective(Point3::new(p[0], p[1], p[2])))
        }
    }
}

#[derive(Clone, Debug)]
struct UvCurve {
    uv: Vec<Vector2<f64>>,
    closed: bool,
}

/// A silhouette computation prepared through shared edge sampling and
/// boundary uncrossing, ready for independent per-face work items.
///
/// The kernel itself does not spawn threads. Callers may run
/// [`PreparedSilhouette::silhouette_face`] for the face indices in any order
/// on any executor (for example `std::thread::scope` or rayon), then call
/// [`PreparedSilhouette::finish`] with the outputs in face order. Output is
/// deterministic and identical to the serial path.
pub struct PreparedSilhouette<'a> {
    body: &'a Body,
    view: View,
    params: SilhouetteParams,
    sampling: Sampling,
    face_caches: Vec<UvCache>,
}

impl<'a> PreparedSilhouette<'a> {
    /// Samples every edge, uncrosses shared boundary chords, and prepares
    /// the per-face silhouette work items.
    pub fn prepare(
        body: &'a Body,
        view: &SilhouetteView,
        params: &SilhouetteParams,
        cancel: &CancelToken,
    ) -> Result<Self, TessError> {
        if !params.tolerance.is_finite() || params.tolerance <= 0.0 {
            return Err(TessError::InvalidParameter("silhouette tolerance"));
        }
        if params.grid < 2 {
            return Err(TessError::InvalidParameter("silhouette grid"));
        }
        let parsed_view = parse_view(view)?;
        cancel.check()?;
        let boundary_params = TessellationParams::new(params.tolerance, 0.5);
        let mut sampling = Sampling::prepare(body, &boundary_params, None, cancel)?;
        let face_count = body.topo().len_faces();
        let face_caches = sampling.uv_cache.split_by_face(face_count);
        Ok(Self {
            body,
            view: parsed_view,
            params: *params,
            sampling,
            face_caches,
        })
    }

    /// Number of face work items; indices run `0..face_count()`.
    pub fn face_count(&self) -> usize {
        self.face_caches.len()
    }

    /// Runs one face's silhouette work item against the frozen shared
    /// samples. Faces whose trimmed domain cannot be built return no curves;
    /// cancellation returns [`TessError::Canceled`].
    pub fn silhouette_face(
        &self,
        face_index: usize,
        cancel: &CancelToken,
    ) -> Result<Vec<SilhouetteCurve>, TessError> {
        if face_index >= self.face_caches.len() {
            return Err(TessError::Missing);
        }
        cancel.check()?;
        let face = FaceId(face_index as u32);
        let geometry = self.body.face(face).map_err(|_| TessError::Missing)?;
        let boundary_params = TessellationParams::new(self.params.tolerance, 0.5);
        let mut points = FacePoints::new(&self.sampling.pool.points);
        let mut cache = self
            .face_caches
            .get(face_index)
            .cloned()
            .unwrap_or_default();
        let region = match face::build_face_domain(
            self.body,
            face,
            &self.sampling.samples,
            &mut points,
            &boundary_params,
            &mut cache,
            cancel,
        ) {
            Ok(region) => region,
            Err(TessError::Canceled) => return Err(TessError::Canceled),
            Err(_) => return Ok(Vec::new()),
        };
        if region.loops.is_empty() {
            return Ok(Vec::new());
        }
        let region = if matches!(geometry.surface, Surface::Sphere(_))
            && region
                .bbox()
                .is_none_or(|(lo, hi)| hi.x - lo.x <= 1e-9 && hi.y - lo.y > 1e-9)
        {
            full_sphere_region()
        } else {
            region
        };
        let transposed = region.transposed;
        let eval = if transposed {
            SurfaceEval::new_transposed(&geometry.surface)
        } else {
            SurfaceEval::new(&geometry.surface)
        };
        let curves = face_silhouettes(
            &geometry.surface,
            &eval,
            &region,
            transposed,
            &self.view,
            &self.params,
            cancel,
        )?;
        let curves = merge_seam_curves(&eval, &region, curves, cancel)?;
        let mut out = Vec::new();
        for curve in curves {
            cancel.check()?;
            let mut curve_points = Vec::with_capacity(curve.uv.len());
            let mut curve_uv = Vec::with_capacity(curve.uv.len());
            let mut ok = true;
            for uv in &curve.uv {
                match eval.point(uv.x, uv.y) {
                    Ok(p) => curve_points.push([p.x, p.y, p.z]),
                    Err(_) => {
                        ok = false;
                        break;
                    }
                }
                curve_uv.push(if transposed {
                    [uv.y, uv.x]
                } else {
                    [uv.x, uv.y]
                });
            }
            if !ok || curve_points.len() < 2 {
                continue;
            }
            out.push(SilhouetteCurve {
                face,
                points: curve_points,
                uv: curve_uv,
                closed: curve.closed,
            });
        }
        Ok(out)
    }

    /// Assembles the body's silhouette curves from per-face outputs in
    /// topology face order. The vector must have one entry per face, in face
    /// order.
    pub fn finish(
        self,
        outputs: Vec<Vec<SilhouetteCurve>>,
    ) -> Result<Vec<SilhouetteCurve>, TessError> {
        self.finish_cancellable(outputs, &CancelToken::never())
    }

    /// Cancellable form of [`PreparedSilhouette::finish`].
    pub fn finish_cancellable(
        self,
        outputs: Vec<Vec<SilhouetteCurve>>,
        cancel: &CancelToken,
    ) -> Result<Vec<SilhouetteCurve>, TessError> {
        if outputs.len() != self.face_caches.len() {
            return Err(TessError::InvalidTaskOutputs);
        }
        let mut out = Vec::new();
        for (index, curves) in outputs.into_iter().enumerate() {
            cancel.check()?;
            let face = FaceId(index as u32);
            for curve in curves {
                if curve.face != face {
                    return Err(TessError::InvalidTaskOutputs);
                }
                out.push(curve);
            }
        }
        Ok(out)
    }
}

/// OCCT-style baseline sample counts along the two surface parameters for a
/// parameter window: planar faces need two, torus 20 by 15, other swept
/// surfaces 10 by 15, and splines `distinct_knots * degree` (at least two)
/// scaled by the window fraction, with windows on coarse grids clamped to at
/// least five samples.
pub fn surface_sample_counts(
    surface: &Surface,
    u_range: (f64, f64),
    v_range: (f64, f64),
) -> (usize, usize) {
    let distinct = |knots: &[f64]| -> usize {
        let mut count = 0usize;
        let mut previous: Option<f64> = None;
        for &knot in knots {
            if previous.is_none_or(|p| (knot - p).abs() > 1.0e-12) {
                count += 1;
                previous = Some(knot);
            }
        }
        count
    };
    let (base_u, base_v) = match surface {
        Surface::Plane(_) => (2, 2),
        Surface::Spline(surface) => (
            (distinct(surface.knots_u()) * surface.degree_u()).max(2),
            (distinct(surface.knots_v()) * surface.degree_v()).max(2),
        ),
        Surface::Torus(_) => (20, 15),
        Surface::Cylinder(_)
        | Surface::Cone(_)
        | Surface::Sphere(_)
        | Surface::Extrusion(_)
        | Surface::Revolution(_) => (10, 15),
        _ => (10, 10),
    };
    if base_u <= 10 && base_v <= 10 {
        return (base_u, base_v);
    }
    let ((du0, du1), (dv0, dv1)) = match surface {
        Surface::Spline(surface) => surface.domain(),
        Surface::Torus(_) => ((0.0, TAU), (0.0, TAU)),
        _ => return (base_u, base_v),
    };
    let windowed = |base: usize, range: (f64, f64), domain: (f64, f64)| -> usize {
        if base <= 10 {
            return base;
        }
        let full = domain.1 - domain.0;
        if full <= 1.0e-12 {
            return base;
        }
        let ratio = ((range.1 - range.0) / full).min(1.0);
        let count = (base as f64 * ratio) as usize;
        count.max(5)
    };
    (
        windowed(base_u, u_range, (du0, du1)),
        windowed(base_v, v_range, (dv0, dv1)),
    )
}

/// Extracts view-dependent silhouette curves from every face of `body`.
///
/// The returned curves are ordered by face and within each face by curve
/// discovery order, which is deterministic.
pub fn silhouette_lines(
    body: &Body,
    view: &SilhouetteView,
    params: &SilhouetteParams,
    cancel: &CancelToken,
) -> Result<Vec<SilhouetteCurve>, TessError> {
    let prepared = PreparedSilhouette::prepare(body, view, params, cancel)?;
    let mut outputs = Vec::with_capacity(prepared.face_count());
    for face_index in 0..prepared.face_count() {
        cancel.check()?;
        outputs.push(prepared.silhouette_face(face_index, cancel)?);
    }
    prepared.finish_cancellable(outputs, cancel)
}

fn full_sphere_region() -> FaceRegion {
    let half = std::f64::consts::FRAC_PI_2;
    let node = |u: f64, v: f64| crate::face::FaceNode {
        uv: Vector2::new(u, v),
        gid: 0,
        pos: Point3::origin(),
        source: None,
        normal: None,
    };
    FaceRegion {
        transposed: false,
        loops: vec![vec![
            node(0.0, -half),
            node(TAU, -half),
            node(TAU, half),
            node(0.0, half),
        ]],
    }
}

enum Special {
    None,
    Whole,
    Curves(Vec<UvCurve>),
}

fn face_silhouettes(
    surface: &Surface,
    eval: &SurfaceEval<'_>,
    region: &FaceRegion,
    transposed: bool,
    view: &View,
    params: &SilhouetteParams,
    cancel: &CancelToken,
) -> Result<Vec<UvCurve>, TessError> {
    if !transposed {
        match surface {
            Surface::Plane(plane) => {
                let edge_on = match view {
                    View::Parallel(d) => plane.normal().dot(d).abs() <= ANGULAR_EPS,
                    View::Perspective(eye) => {
                        let w = plane.origin() - eye;
                        plane.normal().dot(&w).abs() <= 1e-9 * (1.0 + w.norm())
                    }
                };
                return if edge_on {
                    Ok(region_boundary_curves(region))
                } else {
                    Ok(Vec::new())
                };
            }
            Surface::Cylinder(_) | Surface::Cone(_) => {
                return match generators(eval, region, view, cancel)? {
                    Special::None => Ok(Vec::new()),
                    Special::Whole => Ok(region_boundary_curves(region)),
                    Special::Curves(curves) => Ok(curves),
                };
            }
            Surface::Sphere(sphere) => {
                let curves = sphere_silhouette(
                    eval,
                    region,
                    sphere.center(),
                    sphere.radius(),
                    view,
                    params,
                    cancel,
                )?;
                return Ok(curves);
            }
            Surface::Torus(torus) => {
                let geometry = TorusGeom {
                    center: torus.center(),
                    axis: torus.z_dir(),
                    major: torus.major_radius(),
                    minor: torus.minor_radius(),
                };
                if let Some(curves) =
                    torus_silhouette(eval, region, &geometry, view, params, cancel)?
                {
                    return Ok(curves);
                }
            }
            Surface::Extrusion(ext) => match &ext.basis {
                Curve3::Line(_) => {
                    return Ok(if planar_extrusion_edge_on(eval, region, view) {
                        region_boundary_curves(region)
                    } else {
                        Vec::new()
                    });
                }
                Curve3::Circle(circle) => {
                    if let Some(curves) =
                        extrusion_conic_generators(eval, region, ext, circle.into(), view, cancel)?
                    {
                        return Ok(curves);
                    }
                }
                Curve3::Ellipse(ellipse) => {
                    if let Some(curves) =
                        extrusion_conic_generators(eval, region, ext, ellipse.into(), view, cancel)?
                    {
                        return Ok(curves);
                    }
                }
                _ => {}
            },
            Surface::Revolution(rev) => {
                if revolution_line_is_quadric(rev) {
                    return match generators(eval, region, view, cancel)? {
                        Special::None => Ok(Vec::new()),
                        Special::Whole => Ok(region_boundary_curves(region)),
                        Special::Curves(curves) => Ok(curves),
                    };
                }
                match &rev.basis {
                    Curve3::Circle(circle) => {
                        if let Some(shape) = revolution_circle_analytic(rev, circle) {
                            match shape {
                                RevolutionAnalytic::Sphere { center, radius } => {
                                    return sphere_silhouette(
                                        eval, region, center, radius, view, params, cancel,
                                    );
                                }
                                RevolutionAnalytic::Torus(torus) => {
                                    if let Some(curves) = torus_silhouette(
                                        eval, region, &torus, view, params, cancel,
                                    )? {
                                        return Ok(curves);
                                    }
                                }
                            }
                        }
                    }
                    Curve3::Ellipse(ellipse) => {
                        if let Some(spheroid) = revolution_ellipse_analytic(rev, ellipse) {
                            return spheroid_silhouette(
                                eval, region, &spheroid, view, params, cancel,
                            );
                        }
                    }
                    _ => {}
                }
                if let Some(curves) =
                    revolution_profile_silhouette(eval, region, rev, view, params, cancel)?
                {
                    return Ok(curves);
                }
            }
            _ => {}
        }
    }
    let tracer = Tracer::new(eval, region, *view, params);
    match tracer.trace(cancel)? {
        Traced::None => Ok(Vec::new()),
        Traced::Whole => Ok(region_boundary_curves(region)),
        Traced::Curves(curves) => Ok(curves),
    }
}

/// Whether the view lies in a plane produced by extruding a line: the face
/// is seen edge-on, so its whole boundary is the silhouette.
fn planar_extrusion_edge_on(eval: &SurfaceEval<'_>, region: &FaceRegion, view: &View) -> bool {
    let Some((lo, hi)) = region.bbox() else {
        return false;
    };
    let center = Vector2::new(0.5 * (lo.x + hi.x), 0.5 * (lo.y + hi.y));
    let point = eval
        .point(center.x, center.y)
        .or_else(|_| eval.point(0.0, 0.0));
    let normal = eval
        .normal(center.x, center.y)
        .or_else(|_| eval.normal(0.0, 0.0));
    let (Ok(point), Ok(normal)) = (point, normal) else {
        return false;
    };
    match view {
        View::Parallel(d) => normal.dot(d).abs() <= ANGULAR_EPS,
        View::Perspective(eye) => {
            let w = point - eye;
            normal.dot(&w).abs() <= 1e-9 * (1.0 + w.norm())
        }
    }
}

/// Whether a line-profile revolution surface is a cone or cylinder: the
/// profile line is parallel to the axis or meets it. Their normal is
/// constant along every generator and their sight dot is sinusoidal in the
/// revolution angle, which the generator root solver fits exactly.
fn revolution_line_is_quadric(rev: &ocad_brep::RevolutionSurface) -> bool {
    let Curve3::Line(line) = &rev.basis else {
        return false;
    };
    let axis = rev.dir;
    let d = line.derivative();
    let len = d.norm();
    if len <= 1e-12 {
        return false;
    }
    let d = d / len;
    if d.cross(&axis).norm() <= 1e-9 {
        return true;
    }
    let w = line.origin() - rev.origin;
    let w_perp = w - w.dot(&axis) * axis;
    let w_away = w_perp - w_perp.dot(&d) * d;
    w_away.norm() <= 1e-9 * (1.0 + w.norm())
}

fn region_boundary_curves(region: &FaceRegion) -> Vec<UvCurve> {
    let mut out = Vec::new();
    for loop_nodes in &region.loops {
        if loop_nodes.len() < 2 {
            continue;
        }
        let mut uv: Vec<Vector2<f64>> = loop_nodes.iter().map(|node| node.uv).collect();
        if let Some(last) = uv.last().copied() {
            if (last - uv[0]).norm() > 1e-12 {
                uv.push(uv[0]);
            }
        }
        out.push(UvCurve { uv, closed: true });
    }
    out
}

fn generators(
    eval: &SurfaceEval<'_>,
    region: &FaceRegion,
    view: &View,
    cancel: &CancelToken,
) -> Result<Special, TessError> {
    let Some((lo, hi)) = region.bbox() else {
        return Ok(Special::None);
    };
    if hi.x <= lo.x || hi.y <= lo.y {
        return Ok(Special::None);
    }
    let mut vm = 0.5 * (lo.y + hi.y);
    if lo.y <= 0.0 && hi.y >= 0.0 && vm.abs() < 1e-12 {
        if hi.y > 0.0 {
            vm = hi.y * 0.5;
        } else if lo.y < 0.0 {
            vm = lo.y * 0.5;
        }
    }
    let g = |u: f64| -> Option<f64> {
        let p = eval.point(u, vm).ok()?;
        let n = eval.normal(u, vm).ok()?;
        Some(view.raw_dot(n, p))
    };
    let (Some(g0), Some(g1), Some(g2)) = (g(0.0), g(0.5 * PI), g(PI)) else {
        return Ok(Special::None);
    };
    let c = 0.5 * (g0 + g2);
    let a = 0.5 * (g0 - g2);
    let b = g1 - c;
    let r = a.hypot(b);
    let p0 = match eval.point(0.0, vm) {
        Ok(p) => p,
        Err(_) => return Ok(Special::None),
    };
    let scale = view.scale_at(p0).max(1e-300);
    let eps = 1e-9 * scale;
    if r <= eps {
        return Ok(if c.abs() <= eps {
            Special::Whole
        } else {
            Special::None
        });
    }
    if c.abs() > r * (1.0 + 1e-12) + eps {
        return Ok(Special::None);
    }
    let phi = deterministic::atan2(b, a);
    let alpha = deterministic::acos((-c / r).clamp(-1.0, 1.0));
    let mut roots = vec![phi + alpha];
    if alpha > ANGULAR_EPS && PI - alpha > ANGULAR_EPS {
        roots.push(phi - alpha);
    }
    let period = eval.periods().0.unwrap_or(TAU);
    let mut curves = Vec::new();
    for root in roots {
        let root = root - period * (root / period).floor();
        let k0 = ((lo.x - root) / period).floor() as i64;
        let k1 = ((hi.x - root) / period).ceil() as i64;
        for k in k0..=k1 {
            cancel.check()?;
            let u = root + k as f64 * period;
            if u < lo.x - 1e-9 || u > hi.x + 1e-9 {
                continue;
            }
            let full_period = (hi.x - lo.x - period).abs() <= 1e-6 * period;
            if full_period && u > hi.x - 1e-9 && u - period >= lo.x - 1e-9 {
                continue;
            }
            let a_uv = Vector2::new(u, lo.y);
            let b_uv = Vector2::new(u, hi.y);
            curves.extend(clip_line_segment(region, a_uv, b_uv, cancel)?);
        }
    }
    Ok(Special::Curves(curves))
}

fn clip_line_segment(
    region: &FaceRegion,
    a: Vector2<f64>,
    b: Vector2<f64>,
    cancel: &CancelToken,
) -> Result<Vec<UvCurve>, TessError> {
    const STEPS: usize = 256;
    let val_at = |s: f64| region.contains_near(a + (b - a) * s, 1.0e-9);
    let states: Vec<bool> = (0..=STEPS)
        .map(|i| {
            if i.is_multiple_of(64) {
                cancel.check().map(|_| val_at(i as f64 / STEPS as f64))
            } else {
                Ok(val_at(i as f64 / STEPS as f64))
            }
        })
        .collect::<Result<_, _>>()?;
    if states.iter().all(|&inside| inside) {
        return Ok(vec![UvCurve {
            uv: vec![a, b],
            closed: false,
        }]);
    }
    if !states.iter().any(|&inside| inside) {
        return Ok(Vec::new());
    }
    let mut out = Vec::new();
    let mut start = states[0].then_some(0.0);
    for i in 1..=STEPS {
        if states[i] == states[i - 1] {
            continue;
        }
        let mut lo = (i - 1) as f64 / STEPS as f64;
        let mut hi = i as f64 / STEPS as f64;
        for _ in 0..50 {
            let mid = 0.5 * (lo + hi);
            if val_at(mid) == states[i - 1] {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let cut = 0.5 * (lo + hi);
        if states[i - 1] {
            if let Some(s0) = start.take() {
                if cut - s0 > 1e-12 {
                    out.push(UvCurve {
                        uv: vec![a + (b - a) * s0, a + (b - a) * cut],
                        closed: false,
                    });
                }
            }
        } else {
            start = Some(cut);
        }
    }
    if let Some(s0) = start {
        if 1.0 - s0 > 1e-12 {
            out.push(UvCurve {
                uv: vec![a + (b - a) * s0, b],
                closed: false,
            });
        }
    }
    Ok(out)
}

fn perpendicular(v: Vector3<f64>) -> Vector3<f64> {
    let axis = if v.x.abs() < 0.9 {
        Vector3::x()
    } else {
        Vector3::y()
    };
    let x = v.cross(&axis);
    let len = x.norm();
    if len > 1e-12 {
        x / len
    } else {
        Vector3::new(1.0, 0.0, 0.0)
    }
}

fn circle_sample_count(radius: f64, span: f64, tolerance: f64) -> usize {
    let step = chord_step_angle(radius, tolerance).clamp(1e-4, PI / 2.0);
    ((span / step).ceil() as usize).clamp(16, 16384)
}

#[allow(clippy::too_many_arguments)]
fn sample_uv_circle(
    eval: &SurfaceEval<'_>,
    center: Point3<f64>,
    x: Vector3<f64>,
    y: Vector3<f64>,
    radius: f64,
    region: &FaceRegion,
    tolerance: f64,
    cancel: &CancelToken,
) -> Result<Vec<Vector2<f64>>, TessError> {
    let n = circle_sample_count(radius, TAU, tolerance);
    sample_uv_closed(
        eval,
        region,
        n,
        |t| center + (x * deterministic::cos(t) + y * deterministic::sin(t)) * radius,
        cancel,
    )
}

/// Samples a closed 3D curve at `sample_count` equal parameter steps and
/// returns its continuous parameter-plane image: projections are seeded with
/// the previous point, periodic axes unwrapped, and the chain shifted into
/// the face region's window.
fn sample_uv_closed<F>(
    eval: &SurfaceEval<'_>,
    region: &FaceRegion,
    sample_count: usize,
    point_at: F,
    cancel: &CancelToken,
) -> Result<Vec<Vector2<f64>>, TessError>
where
    F: Fn(f64) -> Point3<f64>,
{
    let n = sample_count.max(1);
    let (u_period, v_period) = eval.periods();
    let mut uvs = Vec::with_capacity(n + 1);
    let mut prev: Option<Vector2<f64>> = None;
    for k in 0..=n {
        if k.is_multiple_of(256) {
            cancel.check()?;
        }
        let t = TAU * k as f64 / n as f64;
        let p = point_at(t);
        let (u, v) = eval.project(p, prev.map(|q| (q.x, q.y)))?;
        let uv = if let Some(q) = prev {
            Vector2::new(
                unwrap_periodic(u, q.x, u_period),
                unwrap_periodic(v, q.y, v_period),
            )
        } else {
            Vector2::new(u, v)
        };
        uvs.push(uv);
        prev = Some(uv);
    }
    align_uv_chain(&mut uvs, eval, region);
    Ok(uvs)
}

fn align_uv_chain(uvs: &mut [Vector2<f64>], eval: &SurfaceEval<'_>, region: &FaceRegion) {
    let Some((lo, hi)) = region.bbox() else {
        return;
    };
    let Some(first) = uvs.first().copied() else {
        return;
    };
    let mut min = first;
    let mut max = first;
    for &uv in uvs.iter() {
        min.x = min.x.min(uv.x);
        min.y = min.y.min(uv.y);
        max.x = max.x.max(uv.x);
        max.y = max.y.max(uv.y);
    }
    let center = (min + max) * 0.5;
    let target = (lo + hi) * 0.5;
    let (u_period, v_period) = eval.periods();
    let du = u_period
        .map(|period| ((target.x - center.x) / period).round() * period)
        .unwrap_or(0.0);
    let dv = v_period
        .map(|period| ((target.y - center.y) / period).round() * period)
        .unwrap_or(0.0);
    if du != 0.0 || dv != 0.0 {
        for uv in uvs {
            uv.x += du;
            uv.y += dv;
        }
    }
}

fn sphere_silhouette(
    eval: &SurfaceEval<'_>,
    region: &FaceRegion,
    center: Point3<f64>,
    radius: f64,
    view: &View,
    params: &SilhouetteParams,
    cancel: &CancelToken,
) -> Result<Vec<UvCurve>, TessError> {
    let (circle_center, circle_radius, x, y) = match view {
        View::Parallel(d) => {
            let x = perpendicular(*d);
            let y = d.cross(&x);
            (center, radius, x, y)
        }
        View::Perspective(eye) => {
            let w = *eye - center;
            let dist = w.norm();
            if dist <= radius * (1.0 + 1e-12) {
                return Ok(Vec::new());
            }
            let wn = w / dist;
            let x = perpendicular(wn);
            let y = wn.cross(&x);
            let c = Point3::from(center.coords + wn * (radius * radius / dist));
            let r = radius * (dist * dist - radius * radius).sqrt() / dist;
            (c, r, x, y)
        }
    };
    if !circle_radius.is_finite() || circle_radius <= 1e-12 {
        return Ok(Vec::new());
    }
    circle_contour(
        eval,
        region,
        circle_center,
        x,
        y,
        circle_radius,
        params.tolerance,
        cancel,
    )
}

#[allow(clippy::too_many_arguments)]
fn circle_contour(
    eval: &SurfaceEval<'_>,
    region: &FaceRegion,
    center: Point3<f64>,
    x: Vector3<f64>,
    y: Vector3<f64>,
    radius: f64,
    tolerance: f64,
    cancel: &CancelToken,
) -> Result<Vec<UvCurve>, TessError> {
    let uv = sample_uv_circle(eval, center, x, y, radius, region, tolerance, cancel)?;
    clip_uv_chain(region, &uv, true, cancel)
}

struct TorusGeom {
    center: Point3<f64>,
    axis: Vector3<f64>,
    major: f64,
    minor: f64,
}

fn torus_frame(axis: Vector3<f64>) -> (Vector3<f64>, Vector3<f64>) {
    let x = perpendicular(axis);
    let y = axis.cross(&x).normalize();
    (x, y)
}

/// Exact contours of a torus for views aligned with its axis: along the
/// axis the two equators, square to it the two latitude circles and two
/// meridians, and from an eye on the axis the circles where
/// `major cos v - h sin v + minor = 0`. Any other direction is left to the
/// tracer.
fn torus_silhouette(
    eval: &SurfaceEval<'_>,
    region: &FaceRegion,
    torus: &TorusGeom,
    view: &View,
    params: &SilhouetteParams,
    cancel: &CancelToken,
) -> Result<Option<Vec<UvCurve>>, TessError> {
    if !torus.minor.is_finite() || torus.minor <= 0.0 || !torus.major.is_finite() {
        return Ok(None);
    }
    let tolerance = params.tolerance;
    match view {
        View::Parallel(d) => {
            let axial = d.dot(&torus.axis).abs();
            let mut out = Vec::new();
            if axial >= 1.0 - ANGULAR_EPS {
                let (x, y) = torus_frame(torus.axis);
                for radius in [torus.major + torus.minor, (torus.major - torus.minor).abs()] {
                    if radius > 1e-12 {
                        out.extend(circle_contour(
                            eval,
                            region,
                            torus.center,
                            x,
                            y,
                            radius,
                            tolerance,
                            cancel,
                        )?);
                    }
                }
                Ok(Some(out))
            } else if axial <= ANGULAR_EPS {
                let radial = torus.axis.cross(d);
                let norm = radial.norm();
                if norm <= 1e-12 {
                    return Ok(None);
                }
                let radial = radial / norm;
                let (x, y) = torus_frame(torus.axis);
                for sign in [1.0, -1.0] {
                    let cap_center = torus.center + torus.axis * (sign * torus.minor);
                    if torus.major > 1e-12 {
                        out.extend(circle_contour(
                            eval,
                            region,
                            cap_center,
                            x,
                            y,
                            torus.major,
                            tolerance,
                            cancel,
                        )?);
                    }
                    let meridian_center = torus.center + radial * (sign * torus.major);
                    out.extend(circle_contour(
                        eval,
                        region,
                        meridian_center,
                        radial,
                        torus.axis,
                        torus.minor,
                        tolerance,
                        cancel,
                    )?);
                }
                Ok(Some(out))
            } else {
                Ok(None)
            }
        }
        View::Perspective(eye) => {
            let w = *eye - torus.center;
            let h = w.dot(&torus.axis);
            let radial = w - torus.axis * h;
            if radial.norm() > 1e-9 * (1.0 + w.norm()) {
                return Ok(None);
            }
            let amplitude = torus.major.hypot(h);
            if amplitude <= 1e-14 {
                return Ok(Some(Vec::new()));
            }
            let ratio = -torus.minor / amplitude;
            if ratio.abs() > 1.0 + 1e-12 {
                return Ok(Some(Vec::new()));
            }
            let phi = deterministic::atan2(-h, torus.major);
            let alpha = deterministic::acos(ratio.clamp(-1.0, 1.0));
            let mut roots = vec![phi + alpha];
            if alpha > ANGULAR_EPS && PI - alpha > ANGULAR_EPS {
                roots.push(phi - alpha);
            }
            let (x, y) = torus_frame(torus.axis);
            let mut out = Vec::new();
            for v in roots {
                let ring = torus.major + torus.minor * deterministic::cos(v);
                let radius = ring.abs();
                if radius <= 1e-12 {
                    continue;
                }
                let center = torus.center + torus.axis * (torus.minor * deterministic::sin(v));
                out.extend(circle_contour(
                    eval, region, center, x, y, radius, tolerance, cancel,
                )?);
            }
            Ok(Some(out))
        }
    }
}

enum RevolutionAnalytic {
    Sphere { center: Point3<f64>, radius: f64 },
    Torus(TorusGeom),
}

fn axis_in_plane(
    origin: Point3<f64>,
    axis: Vector3<f64>,
    center: Point3<f64>,
    normal: Vector3<f64>,
) -> bool {
    let w = center - origin;
    normal.dot(&axis).abs() <= ANGULAR_EPS && normal.dot(&w).abs() <= ANGULAR_EPS * (1.0 + w.norm())
}

/// A circle profile whose plane holds the revolution axis sweeps a torus
/// (or a sphere when its centre sits on the axis).
fn revolution_circle_analytic(
    rev: &ocad_brep::RevolutionSurface,
    circle: &Circle3,
) -> Option<RevolutionAnalytic> {
    let center = circle.center();
    if !axis_in_plane(rev.origin, rev.dir, center, circle.normal()) {
        return None;
    }
    let w = center - rev.origin;
    let h = w.dot(&rev.dir);
    let axis_center = Point3::from(rev.origin.coords + rev.dir * h);
    let major = (center - axis_center).norm();
    if major <= 1e-9 * (1.0 + circle.radius() + w.norm()) {
        Some(RevolutionAnalytic::Sphere {
            center,
            radius: circle.radius(),
        })
    } else {
        Some(RevolutionAnalytic::Torus(TorusGeom {
            center: axis_center,
            axis: rev.dir,
            major,
            minor: circle.radius(),
        }))
    }
}

struct Spheroid {
    center: Point3<f64>,
    axis: Vector3<f64>,
    radial: f64,
    axial: f64,
}

/// An ellipse profile whose plane holds the revolution axis, centred on it
/// and with one principal axis along it sweeps a spheroid.
fn revolution_ellipse_analytic(
    rev: &ocad_brep::RevolutionSurface,
    ellipse: &Ellipse3,
) -> Option<Spheroid> {
    let center = ellipse.center();
    if !axis_in_plane(rev.origin, rev.dir, center, ellipse.normal()) {
        return None;
    }
    let w = center - rev.origin;
    let h = w.dot(&rev.dir);
    let axis_center = Point3::from(rev.origin.coords + rev.dir * h);
    if (center - axis_center).norm() > 1e-9 * (1.0 + w.norm() + ellipse.major_radius()) {
        return None;
    }
    let ax = ellipse.x_dir().dot(&rev.dir).abs();
    let ay = ellipse.y_dir().dot(&rev.dir).abs();
    let (radial, axial) = if (ax - 1.0).abs() <= ANGULAR_EPS {
        (ellipse.minor_radius(), ellipse.major_radius())
    } else if (ay - 1.0).abs() <= ANGULAR_EPS {
        (ellipse.major_radius(), ellipse.minor_radius())
    } else {
        return None;
    };
    if !radial.is_finite() || !axial.is_finite() || radial <= 0.0 || axial <= 0.0 {
        return None;
    }
    Some(Spheroid {
        center,
        axis: rev.dir,
        radial,
        axial,
    })
}

fn spheroid_a(spheroid: &Spheroid, v: Vector3<f64>) -> Vector3<f64> {
    let along = v.dot(&spheroid.axis);
    let perp = v - spheroid.axis * along;
    spheroid.axis * (along / (spheroid.axial * spheroid.axial))
        + perp / (spheroid.radial * spheroid.radial)
}

struct SectionEllipse {
    center: Point3<f64>,
    u: Vector3<f64>,
    v: Vector3<f64>,
}

impl SectionEllipse {
    fn point(&self, t: f64) -> Point3<f64> {
        Point3::from(
            self.center.coords + self.u * deterministic::cos(t) + self.v * deterministic::sin(t),
        )
    }
}

fn section_ellipse(
    spheroid: &Spheroid,
    center: Point3<f64>,
    normal: Vector3<f64>,
    rhs: f64,
) -> Option<SectionEllipse> {
    if normal.norm() <= 1e-300 || !rhs.is_finite() || rhs <= 1e-30 {
        return None;
    }
    let u = perpendicular(normal);
    let v = normal.cross(&u);
    let norm = v.norm();
    if norm <= 1e-12 {
        return None;
    }
    let v = v / norm;
    let q00 = u.dot(&spheroid_a(spheroid, u));
    let q01 = u.dot(&spheroid_a(spheroid, v));
    let q11 = v.dot(&spheroid_a(spheroid, v));
    if !q00.is_finite() || !q11.is_finite() || q00 <= 0.0 || q11 <= 0.0 {
        return None;
    }
    let l11 = q00.sqrt();
    let l21 = q01 / l11;
    let rem = q11 - l21 * l21;
    if !rem.is_finite() || rem <= 0.0 {
        return None;
    }
    let l22 = rem.sqrt();
    let scale = rhs.sqrt();
    let u_coef = u * (scale / l11);
    let v_coef = v * (scale / l22) - u * (scale * l21 / (l11 * l22));
    Some(SectionEllipse {
        center,
        u: u_coef,
        v: v_coef,
    })
}

/// The spheroid's contour is the plane section of its quadric:
/// `(A d) . (p - c) = 0` in parallel view and `(A e) . (p - c) = 1` from an
/// eye point, where `A` is the ellipsoid's inverse-squares matrix.
fn spheroid_silhouette(
    eval: &SurfaceEval<'_>,
    region: &FaceRegion,
    spheroid: &Spheroid,
    view: &View,
    params: &SilhouetteParams,
    cancel: &CancelToken,
) -> Result<Vec<UvCurve>, TessError> {
    let (plane_center, normal, rhs) = match view {
        View::Parallel(d) => (spheroid.center, spheroid_a(spheroid, *d), 1.0),
        View::Perspective(eye) => {
            let w = *eye - spheroid.center;
            let m = spheroid_a(spheroid, w);
            let s = w.dot(&m);
            if !s.is_finite() || s <= 1.0 {
                return Ok(Vec::new());
            }
            let rhs = 1.0 - 1.0 / s;
            if !rhs.is_finite() || rhs <= 0.0 {
                return Ok(Vec::new());
            }
            let center = Point3::from(spheroid.center.coords + w / s);
            (center, m, rhs)
        }
    };
    let Some(ellipse) = section_ellipse(spheroid, plane_center, normal, rhs) else {
        return Ok(Vec::new());
    };
    let bound = (ellipse.u.norm_squared() + ellipse.v.norm_squared()).sqrt();
    if !bound.is_finite() || bound <= 1e-12 {
        return Ok(Vec::new());
    }
    let n = circle_sample_count(bound, TAU, params.tolerance);
    let uv = sample_uv_closed(eval, region, n, |t| ellipse.point(t), cancel)?;
    clip_uv_chain(region, &uv, true, cancel)
}

enum ConicProfile<'a> {
    Circle(&'a Circle3),
    Ellipse(&'a Ellipse3),
}

impl<'a> From<&'a Circle3> for ConicProfile<'a> {
    fn from(circle: &'a Circle3) -> Self {
        ConicProfile::Circle(circle)
    }
}

impl<'a> From<&'a Ellipse3> for ConicProfile<'a> {
    fn from(ellipse: &'a Ellipse3) -> Self {
        ConicProfile::Ellipse(ellipse)
    }
}

impl ConicProfile<'_> {
    fn point(&self, u: f64) -> Point3<f64> {
        match self {
            ConicProfile::Circle(circle) => circle.point(u),
            ConicProfile::Ellipse(ellipse) => ellipse.point(u),
        }
    }

    fn derivative(&self, u: f64) -> Vector3<f64> {
        match self {
            ConicProfile::Circle(circle) => circle.derivative(u),
            ConicProfile::Ellipse(ellipse) => ellipse.derivative(u),
        }
    }

    fn size(&self) -> f64 {
        match self {
            ConicProfile::Circle(circle) => circle.radius(),
            ConicProfile::Ellipse(ellipse) => ellipse.major_radius().max(ellipse.minor_radius()),
        }
    }

    /// Coefficients `(a, b)` of the profile tangent's dot with `w`:
    /// `b cos u - a sin u`.
    fn tangent_coefficients(&self, w: &Vector3<f64>) -> (f64, f64) {
        match self {
            ConicProfile::Circle(circle) => {
                let r = circle.radius();
                (r * circle.x_dir().dot(w), r * circle.y_dir().dot(w))
            }
            ConicProfile::Ellipse(ellipse) => (
                ellipse.major_radius() * ellipse.x_dir().dot(w),
                ellipse.minor_radius() * ellipse.y_dir().dot(w),
            ),
        }
    }
}

/// Roots of the perspective silhouette condition over one profile period,
/// or `None` when every profile point lies on the silhouette.
fn perspective_conic_roots(
    profile: &ConicProfile<'_>,
    dir: Vector3<f64>,
    eye: Point3<f64>,
) -> Option<Vec<f64>> {
    const SAMPLES: usize = 720;
    let f = |u: f64| -> f64 {
        let p = profile.point(u);
        let t = profile.derivative(u);
        t.cross(&dir).dot(&(p - eye))
    };
    let mut values = Vec::with_capacity(SAMPLES);
    let mut max_deriv = 0.0f64;
    let mut max_dist = 0.0f64;
    for i in 0..SAMPLES {
        let u = TAU * i as f64 / SAMPLES as f64;
        let p = profile.point(u);
        max_deriv = max_deriv.max(profile.derivative(u).norm());
        max_dist = max_dist.max((p - eye).norm());
        values.push(f(u));
    }
    let max_value = values.iter().fold(0.0f64, |m, &v| m.max(v.abs()));
    let scale = (max_deriv * max_dist).max(1e-300);
    if max_value <= 1e-12 * scale {
        return None;
    }
    let positive = |x: f64| x >= 0.0;
    let mut roots: Vec<f64> = Vec::new();
    for i in 0..SAMPLES {
        let j = (i + 1) % SAMPLES;
        let a = values[i];
        let b = values[j];
        if !(a.is_finite() && b.is_finite()) || positive(a) == positive(b) {
            continue;
        }
        let mut lo = TAU * i as f64 / SAMPLES as f64;
        let mut hi = TAU * (i + 1) as f64 / SAMPLES as f64;
        let mut left = a;
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            let fm = f(mid);
            if !fm.is_finite() {
                break;
            }
            if positive(fm) == positive(left) {
                lo = mid;
                left = fm;
            } else {
                hi = mid;
            }
        }
        let root = (0.5 * (lo + hi)).rem_euclid(TAU);
        if roots
            .iter()
            .all(|q| (*q - root).abs() > 1e-9 * TAU && ((*q - root).abs() - TAU).abs() > 1e-9 * TAU)
        {
            roots.push(root);
        }
    }
    Some(roots)
}

/// Generators of an extrusion with a conic profile. The normal along a
/// generator is `profile'(u) x dir`, so the parallel condition is
/// `profile'(u) . (dir x d) = 0`, exact `A cos u + B sin u = 0` for circles
/// and ellipses; from an eye point the condition is
/// `(profile'(u) x dir) . (profile(u) - eye) = 0`, a degree-two trig
/// polynomial solved on a dense grid with bisection.
fn extrusion_conic_generators(
    eval: &SurfaceEval<'_>,
    region: &FaceRegion,
    ext: &ocad_brep::ExtrusionSurface,
    profile: ConicProfile<'_>,
    view: &View,
    cancel: &CancelToken,
) -> Result<Option<Vec<UvCurve>>, TessError> {
    let Some((lo, hi)) = region.bbox() else {
        return Ok(Some(Vec::new()));
    };
    if hi.x <= lo.x || hi.y <= lo.y {
        return Ok(Some(Vec::new()));
    }
    let period = eval.periods().0.unwrap_or(TAU);
    let dir = ext.dir;
    let roots: Vec<f64> = match view {
        View::Parallel(d) => {
            let w = dir.cross(d);
            if w.norm() <= 1e-12 {
                return Ok(Some(region_boundary_curves(region)));
            }
            let (a, b) = profile.tangent_coefficients(&w);
            if a.hypot(b) <= 1e-12 * profile.size() * w.norm() {
                return Ok(Some(region_boundary_curves(region)));
            }
            let base = deterministic::atan2(b, a);
            vec![base, base + PI]
        }
        View::Perspective(eye) => match perspective_conic_roots(&profile, dir, *eye) {
            Some(roots) => roots,
            None => return Ok(Some(region_boundary_curves(region))),
        },
    };
    let mut curves = Vec::new();
    let mut seen: Vec<f64> = Vec::new();
    for root in roots {
        let r = root.rem_euclid(TAU);
        if seen
            .iter()
            .any(|q| (q - r).abs() <= 1e-9 * TAU || ((q - r).abs() - TAU).abs() <= 1e-9 * TAU)
        {
            continue;
        }
        seen.push(r);
        let k0 = ((lo.x - r) / period).floor() as i64;
        let k1 = ((hi.x - r) / period).ceil() as i64;
        for k in k0..=k1 {
            cancel.check()?;
            let u = r + k as f64 * period;
            if u < lo.x - 1e-9 || u > hi.x + 1e-9 {
                continue;
            }
            let full_period = (hi.x - lo.x - period).abs() <= 1e-6 * period;
            if full_period && u > hi.x - 1e-9 && u - period >= lo.x - 1e-9 {
                continue;
            }
            let a_uv = Vector2::new(u, lo.y);
            let b_uv = Vector2::new(u, hi.y);
            curves.extend(clip_line_segment(region, a_uv, b_uv, cancel)?);
        }
    }
    Ok(Some(curves))
}

/// The normal dot-view coefficients around the revolution axis at one
/// profile parameter: `g(u) = normal(u, v) . d = c + a cos u + b sin u`.
#[derive(Clone, Copy)]
struct ProfileCoeff {
    c: f64,
    a: f64,
    b: f64,
}

impl ProfileCoeff {
    fn amplitude(&self) -> f64 {
        self.a.hypot(self.b)
    }

    fn inside(&self) -> bool {
        let r = self.amplitude();
        r > 1e-14 && (-self.c / r).abs() <= 1.0
    }

    fn branch_u(&self, sign: f64) -> Option<f64> {
        let r = self.amplitude();
        if !r.is_finite() || r <= 1e-14 {
            return None;
        }
        let ratio = (-self.c / r).clamp(-1.0, 1.0);
        Some(deterministic::atan2(self.b, self.a) + sign * deterministic::acos(ratio))
    }
}

fn profile_coeff(
    eval: &SurfaceEval<'_>,
    axis: &Vector3<f64>,
    d: &Vector3<f64>,
    v: f64,
) -> Option<ProfileCoeff> {
    let n = eval.normal(0.0, v).ok()?;
    let da = d.dot(axis);
    let c = n.dot(axis) * da;
    let a = n.dot(d) - c;
    let b = n.cross(d).dot(axis);
    let coeff = ProfileCoeff { c, a, b };
    (coeff.c.is_finite() && coeff.a.is_finite() && coeff.b.is_finite()).then_some(coeff)
}

fn profile_coeff_perspective(
    eval: &SurfaceEval<'_>,
    origin: Point3<f64>,
    axis: Vector3<f64>,
    eye: Point3<f64>,
    v: f64,
) -> Option<ProfileCoeff> {
    let n0 = eval.normal(0.0, v).ok()?;
    let p0 = eval.point(0.0, v).ok()?;
    let w0 = p0 - origin;
    let e = eye - origin;
    let n_axis = n0.dot(&axis);
    let e_axis = e.dot(&axis);
    let c = n0.dot(&w0) - n_axis * e_axis;
    let a = -(n0.dot(&e) - n_axis * e_axis);
    let b = -(axis.cross(&n0)).dot(&e);
    let coeff = ProfileCoeff { c, a, b };
    (coeff.c.is_finite() && coeff.a.is_finite() && coeff.b.is_finite()).then_some(coeff)
}

fn profile_perp_frame(axis: Vector3<f64>) -> (Vector3<f64>, Vector3<f64>) {
    let e1 = perpendicular(axis);
    let e2 = axis.cross(&e1);
    (e1, e2)
}

fn profile_scalar_roots<F>(base_vs: &[f64], values: &[Option<f64>], mut value_at: F) -> Vec<f64>
where
    F: FnMut(f64) -> Option<f64>,
{
    let finite: Vec<f64> = values.iter().flatten().copied().collect();
    if finite.is_empty() {
        return Vec::new();
    }
    let scale = finite.iter().fold(0.0f64, |m, &v| m.max(v.abs()));
    let zero = |v: f64| v.abs() <= 1e-12 * scale.max(1e-300);
    if finite.iter().all(|&v| zero(v)) {
        return Vec::new();
    }
    let mut out = Vec::new();
    for (i, &v) in base_vs.iter().enumerate() {
        if let Some(val) = values.get(i).copied().flatten() {
            if zero(val) {
                out.push(v);
            }
        }
    }
    for i in 0..base_vs.len().saturating_sub(1) {
        let (Some(a), Some(b)) = (
            values.get(i).copied().flatten(),
            values.get(i + 1).copied().flatten(),
        ) else {
            continue;
        };
        if zero(a) || zero(b) || a.signum() == b.signum() {
            continue;
        }
        let mut lo = base_vs[i];
        let mut hi = base_vs[i + 1];
        let mut flo = a;
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            let Some(fm) = value_at(mid) else {
                break;
            };
            if fm.signum() == flo.signum() && !zero(fm) {
                lo = mid;
                flo = fm;
            } else {
                hi = mid;
            }
        }
        out.push(0.5 * (lo + hi));
    }
    let span =
        (base_vs.last().copied().unwrap_or(0.0) - base_vs.first().copied().unwrap_or(0.0)).abs();
    out.sort_by(f64::total_cmp);
    out.dedup_by(|a, b| (*a - *b).abs() <= 1e-9 * span.max(1e-300));
    out
}

fn profile_edge(a: f64, b: f64, inside_at: &dyn Fn(f64) -> bool) -> Option<f64> {
    let ia = inside_at(a);
    let ib = inside_at(b);
    if ia == ib {
        return None;
    }
    let (mut lo, mut hi) = if ia { (a, b) } else { (b, a) };
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if inside_at(mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    Some(0.5 * (lo + hi))
}

#[allow(clippy::too_many_arguments)]
fn refine_profile_segment(
    eval: &SurfaceEval<'_>,
    coeff_at: &dyn Fn(f64) -> Option<ProfileCoeff>,
    sign: f64,
    period: f64,
    tolerance: f64,
    a: (f64, f64),
    b: (f64, f64),
    pa: Point3<f64>,
    pb: Point3<f64>,
    depth: usize,
    out: &mut Vec<Vector2<f64>>,
    cancel: &CancelToken,
) -> Result<(), TessError> {
    if depth >= 12 {
        return Ok(());
    }
    if depth == 0 {
        cancel.check()?;
    }
    let v_mid = 0.5 * (a.0 + b.0);
    let Some(co) = coeff_at(v_mid) else {
        return Ok(());
    };
    if !co.inside() {
        return Ok(());
    }
    let Some(raw) = co.branch_u(sign) else {
        return Ok(());
    };
    let target = 0.5 * (a.1 + b.1);
    let u_mid = raw + period * ((target - raw) / period).round();
    let Ok(pm) = eval.point(u_mid, v_mid) else {
        return Ok(());
    };
    let chord_mid = Point3::from((pa.coords + pb.coords) * 0.5);
    if (pm - chord_mid).norm() <= tolerance {
        return Ok(());
    }
    refine_profile_segment(
        eval,
        coeff_at,
        sign,
        period,
        tolerance,
        a,
        (v_mid, u_mid),
        pa,
        pm,
        depth + 1,
        out,
        cancel,
    )?;
    out.push(Vector2::new(u_mid, v_mid));
    refine_profile_segment(
        eval,
        coeff_at,
        sign,
        period,
        tolerance,
        (v_mid, u_mid),
        b,
        pm,
        pb,
        depth + 1,
        out,
        cancel,
    )
}

#[allow(clippy::too_many_arguments)]
fn build_profile_run(
    eval: &SurfaceEval<'_>,
    coeff_at: &dyn Fn(f64) -> Option<ProfileCoeff>,
    sign: f64,
    period: f64,
    tolerance: f64,
    run_vs: &[f64],
    cancel: &CancelToken,
) -> Result<Vec<Vector2<f64>>, TessError> {
    let mut points: Vec<(f64, f64)> = Vec::with_capacity(run_vs.len());
    let mut last_u: Option<f64> = None;
    for (index, &v) in run_vs.iter().enumerate() {
        if index.is_multiple_of(128) {
            cancel.check()?;
        }
        let Some(co) = coeff_at(v) else {
            continue;
        };
        let Some(raw) = co.branch_u(sign) else {
            continue;
        };
        let u = match last_u {
            Some(previous) => unwrap_periodic(raw, previous, Some(period)),
            None => raw,
        };
        last_u = Some(u);
        if points
            .last()
            .is_some_and(|last| (last.0 - v).abs() <= 1e-14 && (last.1 - u).abs() <= 1e-12)
        {
            continue;
        }
        points.push((v, u));
    }
    if points.len() < 2 {
        return Ok(Vec::new());
    }
    let mut out = Vec::with_capacity(points.len());
    let (mut prev_v, mut prev_u) = points[0];
    let Ok(mut prev_pos) = eval.point(prev_u, prev_v) else {
        return Ok(Vec::new());
    };
    out.push(Vector2::new(prev_u, prev_v));
    for &(v, u) in &points[1..] {
        let Ok(pos) = eval.point(u, v) else {
            continue;
        };
        refine_profile_segment(
            eval,
            coeff_at,
            sign,
            period,
            tolerance,
            (prev_v, prev_u),
            (v, u),
            prev_pos,
            pos,
            0,
            &mut out,
            cancel,
        )?;
        out.push(Vector2::new(u, v));
        prev_v = v;
        prev_u = u;
        prev_pos = pos;
    }
    Ok(out)
}

fn profile_chain_closed(eval: &SurfaceEval<'_>, uv: &[Vector2<f64>]) -> bool {
    if uv.len() < 3 {
        return false;
    }
    let (Some(first), Some(last)) = (uv.first(), uv.last()) else {
        return false;
    };
    let (Ok(p0), Ok(p1)) = (eval.point(first.x, first.y), eval.point(last.x, last.y)) else {
        return false;
    };
    let scale = 1.0 + p0.coords.norm().max(p1.coords.norm());
    (p0 - p1).norm() <= 1e-6 * scale
}

#[allow(clippy::too_many_arguments)]
fn profile_latitude_circle(
    eval: &SurfaceEval<'_>,
    region: &FaceRegion,
    origin: Point3<f64>,
    axis: Vector3<f64>,
    v: f64,
    tolerance: f64,
    cancel: &CancelToken,
) -> Result<Vec<UvCurve>, TessError> {
    let Some((lo, hi)) = region.bbox() else {
        return Ok(Vec::new());
    };
    let Ok(p) = eval.point(0.0, v) else {
        return Ok(Vec::new());
    };
    let w = p - origin;
    let radial = w - axis * w.dot(&axis);
    let radius = radial.norm();
    if !radius.is_finite() || radius <= 1e-12 {
        return Ok(Vec::new());
    }
    let span = hi.x - lo.x;
    if span <= 0.0 {
        return Ok(Vec::new());
    }
    let n = circle_sample_count(radius, span, tolerance);
    let mut uv = Vec::with_capacity(n + 1);
    for k in 0..=n {
        if k.is_multiple_of(256) {
            cancel.check()?;
        }
        uv.push(Vector2::new(lo.x + span * k as f64 / n as f64, v));
    }
    let closed = eval
        .periods()
        .0
        .is_some_and(|p| p > 0.0 && (span - p).abs() <= 1e-6 * p);
    clip_uv_chain(region, &uv, closed, cancel)
}

/// The radial direction of a revolution profile lying in one meridian
/// half-plane, when every sampled point's radial vector points the same way;
/// `None` for a profile that turns off its meridian or crosses the axis.
fn revolution_profile_meridian(
    rev: &ocad_brep::RevolutionSurface,
    v_lo: f64,
    v_hi: f64,
) -> Option<Vector3<f64>> {
    const SAMPLES: usize = 33;
    let origin = rev.origin;
    let axis = rev.dir;
    let mut reference: Option<Vector3<f64>> = None;
    for i in 0..SAMPLES {
        let v = v_lo + (v_hi - v_lo) * i as f64 / (SAMPLES - 1) as f64;
        let point = rev.basis.point(v).ok()?;
        let w = point - origin;
        let h = w.dot(&axis);
        let radial = w - axis * h;
        let len = radial.norm();
        if !len.is_finite() {
            return None;
        }
        if len <= 1e-12 * (1.0 + w.norm()) {
            continue;
        }
        let dir = radial / len;
        match reference {
            None => reference = Some(dir),
            Some(e) => {
                if e.cross(&dir).norm() > 1e-6 || e.dot(&dir) < -1e-6 {
                    return None;
                }
            }
        }
    }
    reference
}

#[allow(clippy::too_many_arguments)]
fn refine_meridian_segment(
    eval: &SurfaceEval<'_>,
    u: f64,
    v_a: f64,
    v_b: f64,
    pa: Point3<f64>,
    pb: Point3<f64>,
    tolerance: f64,
    depth: usize,
    out: &mut Vec<Vector2<f64>>,
    cancel: &CancelToken,
) -> Result<(), TessError> {
    if depth >= 12 {
        return Ok(());
    }
    if depth == 0 {
        cancel.check()?;
    }
    let v_mid = 0.5 * (v_a + v_b);
    let Ok(pm) = eval.point(u, v_mid) else {
        return Ok(());
    };
    let chord_mid = Point3::from((pa.coords + pb.coords) * 0.5);
    if (pm - chord_mid).norm() <= tolerance {
        return Ok(());
    }
    refine_meridian_segment(
        eval,
        u,
        v_a,
        v_mid,
        pa,
        pm,
        tolerance,
        depth + 1,
        out,
        cancel,
    )?;
    out.push(Vector2::new(u, v_mid));
    refine_meridian_segment(
        eval,
        u,
        v_mid,
        v_b,
        pm,
        pb,
        tolerance,
        depth + 1,
        out,
        cancel,
    )
}

fn build_meridian_chain(
    eval: &SurfaceEval<'_>,
    u: f64,
    v_lo: f64,
    v_hi: f64,
    tolerance: f64,
    cancel: &CancelToken,
) -> Result<Vec<Vector2<f64>>, TessError> {
    const SEEDS: usize = 64;
    let mut samples: Vec<(f64, Point3<f64>)> = Vec::with_capacity(SEEDS + 1);
    for i in 0..=SEEDS {
        if i.is_multiple_of(16) {
            cancel.check()?;
        }
        let v = v_lo + (v_hi - v_lo) * i as f64 / SEEDS as f64;
        if let Ok(point) = eval.point(u, v) {
            samples.push((v, point));
        }
    }
    if samples.len() < 2 {
        return Ok(Vec::new());
    }
    let mut out = Vec::with_capacity(samples.len());
    out.push(Vector2::new(u, samples[0].0));
    for pair in samples.windows(2) {
        refine_meridian_segment(
            eval, u, pair[0].0, pair[1].0, pair[0].1, pair[1].1, tolerance, 0, &mut out, cancel,
        )?;
        out.push(Vector2::new(u, pair[1].0));
    }
    Ok(out)
}

/// Silhouette of a revolution surface from its profile: at each profile
/// parameter the normal dot sight is `c + a cos u + b sin u` (parallel or
/// perspective), so its zeros are two explicit branches over the profile
/// parameter. Sample the profile, add critical profile parameters where the
/// normal axis/radial components vanish (narrow intervals near axis-aligned
/// views), bisect the branch ends where `|c| = amplitude`, and refine each
/// branch's chords to the tolerance.
#[allow(clippy::too_many_arguments)]
fn revolution_profile_silhouette(
    eval: &SurfaceEval<'_>,
    region: &FaceRegion,
    rev: &ocad_brep::RevolutionSurface,
    view: &View,
    params: &SilhouetteParams,
    cancel: &CancelToken,
) -> Result<Option<Vec<UvCurve>>, TessError> {
    let Some((lo, hi)) = region.bbox() else {
        return Ok(Some(Vec::new()));
    };
    if !(hi.x > lo.x && hi.y > lo.y) {
        return Ok(Some(Vec::new()));
    }
    let origin = rev.origin;
    let axis = rev.dir;
    const PROFILE_SAMPLES: usize = 720;
    let span_v = hi.y - lo.y;
    let base_vs: Vec<f64> = (0..=PROFILE_SAMPLES)
        .map(|i| lo.y + span_v * i as f64 / PROFILE_SAMPLES as f64)
        .collect();
    let base_normals: Vec<Option<Vector3<f64>>> =
        base_vs.iter().map(|&v| eval.normal(0.0, v).ok()).collect();
    let period = eval.periods().0.unwrap_or(TAU);
    let closed_profile = eval
        .periods()
        .1
        .is_some_and(|p| p > 0.0 && (span_v - p).abs() <= 1e-6 * p);
    match *view {
        View::Parallel(d) => {
            let d_norm = d.norm();
            if d_norm <= 1e-12 {
                return Ok(None);
            }
            let d = d / d_norm;
            let da = d.dot(&axis);
            let dn = (d - axis * da).norm();
            if dn <= 1e-12 {
                let values: Vec<Option<f64>> = base_normals
                    .iter()
                    .map(|normal| normal.map(|n| n.dot(&axis)))
                    .collect();
                let finite: Vec<f64> = values.iter().flatten().copied().collect();
                if finite.is_empty() {
                    return Ok(None);
                }
                if finite.iter().all(|v| v.abs() <= 1e-12) {
                    return Ok(Some(region_boundary_curves(region)));
                }
                let roots = profile_scalar_roots(&base_vs, &values, |v| {
                    eval.normal(0.0, v).ok().map(|n| n.dot(&axis))
                });
                let mut out = Vec::new();
                for v0 in roots {
                    out.extend(profile_latitude_circle(
                        eval,
                        region,
                        origin,
                        axis,
                        v0,
                        params.tolerance,
                        cancel,
                    )?);
                }
                return Ok(Some(out));
            }
            if da.abs() <= 1e-12 {
                let Some(e_profile) = revolution_profile_meridian(rev, lo.y, hi.y) else {
                    return Ok(None);
                };
                let dh_at = |v: f64| {
                    rev.basis
                        .derivative(v)
                        .ok()
                        .map(|tangent| tangent.dot(&axis))
                };
                let dh_values: Vec<Option<f64>> = base_vs.iter().map(|&v| dh_at(v)).collect();
                let finite: Vec<f64> = dh_values.iter().flatten().copied().collect();
                if finite.is_empty() {
                    return Ok(None);
                }
                if finite.iter().all(|value| value.abs() <= 1e-12) {
                    return Ok(Some(region_boundary_curves(region)));
                }
                let dh_roots = profile_scalar_roots(&base_vs, &dh_values, dh_at);
                let mut out = Vec::new();
                for v0 in dh_roots {
                    out.extend(profile_latitude_circle(
                        eval,
                        region,
                        origin,
                        axis,
                        v0,
                        params.tolerance,
                        cancel,
                    )?);
                }
                let a = e_profile.dot(&d);
                let b = axis.cross(&e_profile).dot(&d);
                if a.hypot(b) > 1e-14 {
                    let phi = deterministic::atan2(b, a);
                    for offset in [-0.5 * PI, 0.5 * PI] {
                        let root = phi + offset;
                        let k0 = ((lo.x - root) / period).floor() as i64;
                        let k1 = ((hi.x - root) / period).ceil() as i64;
                        for k in k0..=k1 {
                            cancel.check()?;
                            let u = root + k as f64 * period;
                            if u < lo.x - 1e-9 || u > hi.x + 1e-9 {
                                continue;
                            }
                            let uv = build_meridian_chain(
                                eval,
                                u,
                                lo.y,
                                hi.y,
                                params.tolerance,
                                cancel,
                            )?;
                            if uv.len() < 2 {
                                continue;
                            }
                            let closed = closed_profile && profile_chain_closed(eval, &uv);
                            out.extend(clip_uv_chain(region, &uv, closed, cancel)?);
                        }
                    }
                }
                return Ok(Some(out));
            }
            let coeff_at = |v: f64| profile_coeff(eval, &axis, &d, v);
            Ok(Some(profile_generic_curves(
                eval,
                region,
                axis,
                span_v,
                &base_vs,
                &base_normals,
                &coeff_at,
                period,
                closed_profile,
                params,
                cancel,
            )?))
        }
        View::Perspective(eye) => {
            let e = eye - origin;
            let radial = e - axis * e.dot(&axis);
            if radial.norm() <= 1e-9 * (1.0 + e.norm()) {
                let coeff_at = |v: f64| profile_coeff_perspective(eval, origin, axis, eye, v);
                let values: Vec<Option<f64>> = base_vs
                    .iter()
                    .map(|&v| coeff_at(v).map(|co| co.c))
                    .collect();
                let finite: Vec<f64> = values.iter().flatten().copied().collect();
                if finite.is_empty() {
                    return Ok(None);
                }
                if finite.iter().all(|value| value.abs() <= 1e-12) {
                    return Ok(Some(region_boundary_curves(region)));
                }
                let roots = profile_scalar_roots(&base_vs, &values, |v| coeff_at(v).map(|co| co.c));
                let mut out = Vec::new();
                for v0 in roots {
                    out.extend(profile_latitude_circle(
                        eval,
                        region,
                        origin,
                        axis,
                        v0,
                        params.tolerance,
                        cancel,
                    )?);
                }
                return Ok(Some(out));
            }
            let coeff_at = |v: f64| profile_coeff_perspective(eval, origin, axis, eye, v);
            Ok(Some(profile_generic_curves(
                eval,
                region,
                axis,
                span_v,
                &base_vs,
                &base_normals,
                &coeff_at,
                period,
                closed_profile,
                params,
                cancel,
            )?))
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn profile_generic_curves(
    eval: &SurfaceEval<'_>,
    region: &FaceRegion,
    axis: Vector3<f64>,
    span_v: f64,
    base_vs: &[f64],
    base_normals: &[Option<Vector3<f64>>],
    coeff_at: &dyn Fn(f64) -> Option<ProfileCoeff>,
    period: f64,
    closed_profile: bool,
    params: &SilhouetteParams,
    cancel: &CancelToken,
) -> Result<Vec<UvCurve>, TessError> {
    let (e1, e2) = profile_perp_frame(axis);
    let mut ss = base_vs.to_vec();
    let axis_values: Vec<Option<f64>> = base_normals
        .iter()
        .map(|normal| normal.map(|n| n.dot(&axis)))
        .collect();
    ss.extend(profile_scalar_roots(base_vs, &axis_values, |v| {
        eval.normal(0.0, v).ok().map(|n| n.dot(&axis))
    }));
    for e in [e1, e2] {
        let values: Vec<Option<f64>> = base_normals
            .iter()
            .map(|normal| normal.map(|n| n.dot(&e)))
            .collect();
        ss.extend(profile_scalar_roots(base_vs, &values, move |v| {
            eval.normal(0.0, v).ok().map(|n| n.dot(&e))
        }));
    }
    ss.sort_by(f64::total_cmp);
    ss.dedup_by(|a, b| (*a - *b).abs() <= 1e-9 * span_v.max(1e-300));
    let inside_at = |v: f64| coeff_at(v).is_some_and(|co| co.inside());
    let mut curves = Vec::new();
    for sign in [1.0_f64, -1.0_f64] {
        let mut runs: Vec<Vec<f64>> = Vec::new();
        let mut run: Vec<f64> = Vec::new();
        let mut prev_v: Option<f64> = None;
        let mut prev_inside = false;
        for &v in &ss {
            cancel.check()?;
            let inside = inside_at(v);
            if inside {
                if !prev_inside {
                    let start = match prev_v {
                        Some(previous) => profile_edge(previous, v, &inside_at).unwrap_or(v),
                        None => v,
                    };
                    run.clear();
                    run.push(start);
                    if (v - start).abs() > 1e-14 * span_v.max(1.0) {
                        run.push(v);
                    }
                } else {
                    run.push(v);
                }
                prev_inside = true;
            } else {
                if prev_inside {
                    if let Some(previous) = prev_v {
                        if let Some(edge) = profile_edge(previous, v, &inside_at) {
                            if run
                                .last()
                                .is_none_or(|last| (last - edge).abs() > 1e-14 * span_v.max(1.0))
                            {
                                run.push(edge);
                            }
                        }
                    }
                    if run.len() >= 2 {
                        runs.push(std::mem::take(&mut run));
                    } else {
                        run.clear();
                    }
                }
                prev_inside = false;
            }
            prev_v = Some(v);
        }
        if prev_inside && run.len() >= 2 {
            runs.push(run);
        }
        for run_vs in runs {
            cancel.check()?;
            let mut uv = build_profile_run(
                eval,
                coeff_at,
                sign,
                period,
                params.tolerance,
                &run_vs,
                cancel,
            )?;
            if uv.len() < 2 {
                continue;
            }
            align_uv_chain(&mut uv, eval, region);
            let closed = closed_profile && profile_chain_closed(eval, &uv);
            curves.extend(clip_uv_chain(region, &uv, closed, cancel)?);
        }
    }
    Ok(curves)
}

enum Traced {
    None,
    Whole,
    Curves(Vec<UvCurve>),
}

struct Tracer<'a, 'b> {
    eval: &'a SurfaceEval<'b>,
    region: &'a FaceRegion,
    view: View,
    tolerance: f64,
    lo: Vector2<f64>,
    hi: Vector2<f64>,
    step: Vector2<f64>,
    center: Vector2<f64>,
    grid: usize,
}

impl<'a, 'b> Tracer<'a, 'b> {
    fn new(
        eval: &'a SurfaceEval<'b>,
        region: &'a FaceRegion,
        view: View,
        params: &SilhouetteParams,
    ) -> Self {
        let (lo, hi) = region
            .bbox()
            .unwrap_or_else(|| (Vector2::new(0.0, 0.0), Vector2::new(1.0, 1.0)));
        let t = params.tolerance;
        Tracer {
            eval,
            region,
            view,
            tolerance: t,
            lo,
            hi,
            step: Vector2::new((hi.x - lo.x).max(1e-12), (hi.y - lo.y).max(1e-12)),
            center: (lo + hi) * 0.5,
            grid: params.grid,
        }
    }

    fn g(&self, uv: Vector2<f64>) -> f64 {
        self.g_raw(uv).unwrap_or(f64::NAN)
    }

    fn g_raw(&self, uv: Vector2<f64>) -> Option<f64> {
        let p = self.eval.point(uv.x, uv.y).ok()?;
        let n = match self.eval.normal(uv.x, uv.y) {
            Ok(n) => n,
            Err(_) => {
                let q = Vector2::new(
                    uv.x + (self.center.x - uv.x) * 1e-4,
                    uv.y + (self.center.y - uv.y) * 1e-4,
                );
                let pq = self.eval.point(q.x, q.y).ok()?;
                let nq = self.eval.normal(q.x, q.y).ok()?;
                return Some(nq.dot(&self.view.sight(pq)));
            }
        };
        Some(n.dot(&self.view.sight(p)))
    }

    fn axis_length(&self, along_u: bool) -> f64 {
        let mut best = 0.0f64;
        for k in 0..3 {
            let c = 0.2 + 0.3 * k as f64;
            let mut sum = 0.0f64;
            let mut prev: Option<Point3<f64>> = None;
            for i in 0..=16 {
                let a = i as f64 / 16.0;
                let (u, v) = if along_u {
                    (
                        self.lo.x + (self.hi.x - self.lo.x) * a,
                        self.lo.y + (self.hi.y - self.lo.y) * c,
                    )
                } else {
                    (
                        self.lo.x + (self.hi.x - self.lo.x) * c,
                        self.lo.y + (self.hi.y - self.lo.y) * a,
                    )
                };
                match self.eval.point(u, v) {
                    Ok(p) => {
                        if let Some(q) = prev {
                            sum += (p - q).norm();
                        }
                        prev = Some(p);
                    }
                    Err(_) => prev = None,
                }
            }
            best = best.max(sum);
        }
        best
    }

    fn trace(&self, cancel: &CancelToken) -> Result<Traced, TessError> {
        if self.hi.x <= self.lo.x || self.hi.y <= self.lo.y {
            return Ok(Traced::None);
        }
        let lu = self.axis_length(true);
        let lv = self.axis_length(false);
        let lmax = lu.max(lv).max(1e-12);
        let cells = self.grid.clamp(4, 1024);
        let cells_u = ((cells as f64 * lu / lmax).ceil() as usize).clamp(4, cells);
        let cells_v = ((cells as f64 * lv / lmax).ceil() as usize).clamp(4, cells);
        let nu = cells_u + 1;
        let nv = cells_v + 1;
        let du = (self.hi.x - self.lo.x) / cells_u as f64;
        let dv = (self.hi.y - self.lo.y) / cells_v as f64;
        let uv_at =
            |i: usize, j: usize| Vector2::new(self.lo.x + du * i as f64, self.lo.y + dv * j as f64);
        let mut vals = Vec::with_capacity(nu * nv);
        for j in 0..nv {
            if j.is_multiple_of(16) {
                cancel.check()?;
            }
            for i in 0..nu {
                cancel.check()?;
                vals.push(self.g(uv_at(i, j)));
            }
        }
        let finite = vals.iter().all(|v| v.is_finite());
        if finite && vals.iter().all(|v| v.abs() < 1e-12) {
            return Ok(Traced::Whole);
        }
        let value_at = |i: usize, j: usize| vals[j * nu + i];
        let positive = |x: f64| x >= 0.0;
        let node = |i: usize, j: usize| j * nu + i;
        let mut segs: Vec<(usize, usize)> = Vec::new();
        let mut saddles: BTreeMap<usize, Vector2<f64>> = BTreeMap::new();
        for j in 0..cells_v {
            if j.is_multiple_of(16) {
                cancel.check()?;
            }
            for i in 0..cells_u {
                let corners = [
                    value_at(i, j),
                    value_at(i + 1, j),
                    value_at(i + 1, j + 1),
                    value_at(i, j + 1),
                ];
                if corners.iter().any(|v| !v.is_finite()) {
                    continue;
                }
                let keys = [
                    2 * node(i, j),
                    2 * node(i + 1, j) + 1,
                    2 * node(i, j + 1),
                    2 * node(i, j) + 1,
                ];
                let sg = corners.map(positive);
                let cross = [
                    sg[0] != sg[1],
                    sg[1] != sg[2],
                    sg[3] != sg[2],
                    sg[0] != sg[3],
                ];
                let list: Vec<usize> = (0..4).filter(|&k| cross[k]).collect();
                match list.len() {
                    2 => segs.push((keys[list[0]], keys[list[1]])),
                    4 => {
                        let centre =
                            Vector2::new(uv_at(i, j).x + 0.5 * du, uv_at(i, j).y + 0.5 * dv);
                        let saddle = self.saddle(centre, du, dv);
                        match saddle {
                            // A saddle point with g this near zero is a crossing
                            // of the silhouette: all four edges meet there.
                            Some((point, gs)) if gs.abs() < 1e-8 => {
                                let key = 2 * nu * nv + j * nu + i;
                                saddles.insert(key, point);
                                for edge in keys {
                                    segs.push((edge, key));
                                }
                            }
                            _ => {
                                let gc = saddle.map_or_else(|| self.g(centre), |s| s.1);
                                if !gc.is_finite() {
                                    continue;
                                }
                                if positive(gc) == sg[0] {
                                    segs.push((keys[0], keys[1]));
                                    segs.push((keys[2], keys[3]));
                                } else {
                                    segs.push((keys[3], keys[0]));
                                    segs.push((keys[1], keys[2]));
                                }
                            }
                        }
                    }
                    _ => {}
                }
            }
        }
        if segs.is_empty() {
            return Ok(Traced::None);
        }
        let edge_uv = |key: usize| -> (Vector2<f64>, Vector2<f64>) {
            let index = key / 2;
            let i = index % nu;
            let j = index / nu;
            if key.is_multiple_of(2) {
                (uv_at(i, j), uv_at(i + 1, j))
            } else {
                (uv_at(i, j), uv_at(i, j + 1))
            }
        };
        let mut crossings: BTreeMap<usize, Vector2<f64>> = BTreeMap::new();
        let mut incident: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for (edge_index, &(a, b)) in segs.iter().enumerate() {
            incident.entry(a).or_default().push(edge_index);
            incident.entry(b).or_default().push(edge_index);
        }
        let crossing =
            |key: usize, cache: &mut BTreeMap<usize, Vector2<f64>>| -> Option<Vector2<f64>> {
                if let Some(&point) = saddles.get(&key) {
                    return Some(point);
                }
                if let Some(&point) = cache.get(&key) {
                    return Some(point);
                }
                let (a, b) = edge_uv(key);
                let fa = self.g(a);
                let fb = self.g(b);
                if !fa.is_finite() || !fb.is_finite() {
                    return None;
                }
                let mut lo = a;
                let mut hi = b;
                let neg = fa >= 0.0;
                for _ in 0..50 {
                    let mid = (lo + hi) * 0.5;
                    let fm = self.g(mid);
                    if !fm.is_finite() {
                        break;
                    }
                    if (fm >= 0.0) == neg {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                let point = (lo + hi) * 0.5;
                cache.insert(key, point);
                Some(point)
            };
        let mut used = vec![false; segs.len()];
        let mut starts: Vec<usize> = incident
            .iter()
            .filter(|(_, edges)| edges.len() % 2 == 1)
            .map(|(&key, _)| key)
            .collect();
        starts.extend(incident.keys().copied());
        let mut curves = Vec::new();
        for start in starts {
            let Some(edges) = incident.get(&start) else {
                continue;
            };
            if !edges.iter().any(|&e| !used[e]) {
                continue;
            }
            let first_unused = edges.iter().copied().find(|&e| !used[e]);
            let mut next = first_unused;
            let mut chain = vec![start];
            let mut cur = start;
            while let Some(edge_index) = next {
                if used[edge_index] {
                    break;
                }
                used[edge_index] = true;
                let (a, b) = segs[edge_index];
                let nxt = if a == cur { b } else { a };
                chain.push(nxt);
                cur = nxt;
                next = incident
                    .get(&cur)
                    .and_then(|list| list.iter().copied().find(|&e| !used[e]));
            }
            let closed = chain.len() > 2 && chain[0] == chain[chain.len() - 1];
            let mut uvs = Vec::with_capacity(chain.len());
            let mut ok = true;
            for &key in &chain {
                match crossing(key, &mut crossings) {
                    Some(point) => uvs.push(point),
                    None => {
                        ok = false;
                        break;
                    }
                }
            }
            if !ok || uvs.len() < 2 {
                continue;
            }
            let refined = self.refine_chain(&uvs, cancel)?;
            curves.extend(clip_uv_chain(self.region, &refined, closed, cancel)?);
        }
        if curves.is_empty() {
            Ok(Traced::None)
        } else {
            Ok(Traced::Curves(curves))
        }
    }

    fn refine_chain(
        &self,
        uvs: &[Vector2<f64>],
        cancel: &CancelToken,
    ) -> Result<Vec<Vector2<f64>>, TessError> {
        let Some(&first) = uvs.first() else {
            return Ok(Vec::new());
        };
        let mut out = Vec::with_capacity(uvs.len());
        out.push(first);
        for (index, w) in uvs.windows(2).enumerate() {
            if index.is_multiple_of(128) {
                cancel.check()?;
            }
            let a = w[0];
            let b = w[1];
            if (b - a).norm() > 1e-14 {
                let pa = self
                    .eval
                    .point(a.x, a.y)
                    .map_err(|_| TessError::Evaluation)?;
                let pb = self
                    .eval
                    .point(b.x, b.y)
                    .map_err(|_| TessError::Evaluation)?;
                self.refine_seg(a, b, pa, pb, 0, &mut out);
            }
            out.push(b);
        }
        Ok(out)
    }

    fn refine_seg(
        &self,
        a: Vector2<f64>,
        b: Vector2<f64>,
        pa: Point3<f64>,
        pb: Point3<f64>,
        depth: usize,
        out: &mut Vec<Vector2<f64>>,
    ) {
        if depth >= 12 {
            return;
        }
        let reach = (b - a).norm();
        let mid = (a + b) * 0.5;
        let Some(zero) = self.to_zero(mid, reach) else {
            return;
        };
        let Ok(pm) = self.eval.point(zero.x, zero.y) else {
            return;
        };
        let chord_mid = Point3::from((pa.coords + pb.coords) * 0.5);
        if (pm - chord_mid).norm() <= self.tolerance {
            return;
        }
        self.refine_seg(a, zero, pa, pm, depth + 1, out);
        out.push(zero);
        self.refine_seg(zero, b, pm, pb, depth + 1, out);
    }

    fn to_zero(&self, m: Vector2<f64>, reach: f64) -> Option<Vector2<f64>> {
        let hu = (self.step.x * 1e-4).max(1e-10);
        let hv = (self.step.y * 1e-4).max(1e-10);
        let mut q = m;
        for _ in 0..8 {
            let g0 = self.g(q);
            if !g0.is_finite() {
                return None;
            }
            if g0.abs() < 1e-12 {
                break;
            }
            let gx = (self.g(Vector2::new(q.x + hu, q.y)) - self.g(Vector2::new(q.x - hu, q.y)))
                / (2.0 * hu);
            let gy = (self.g(Vector2::new(q.x, q.y + hv)) - self.g(Vector2::new(q.x, q.y - hv)))
                / (2.0 * hv);
            let gg = gx * gx + gy * gy;
            if !gg.is_finite() || gg < 1e-24 {
                return None;
            }
            q.x -= g0 * gx / gg;
            q.y -= g0 * gy / gg;
            if (q - m).norm() > reach {
                return None;
            }
        }
        let residual = self.g(q);
        (residual.is_finite() && residual.abs() < 1e-7).then_some(q)
    }

    /// The saddle point of g near `center` (Newton on ∇g = 0 with finite
    /// differences), kept inside the cell grown by half a cell, and g there.
    fn saddle(&self, center: Vector2<f64>, du: f64, dv: f64) -> Option<(Vector2<f64>, f64)> {
        let hu = 1e-3 * du;
        let hv = 1e-3 * dv;
        let mut q = center;
        for _ in 0..12 {
            let g = |du_: f64, dv_: f64| self.g(Vector2::new(q.x + du_, q.y + dv_));
            let g0 = g(0.0, 0.0);
            let (gpu, gmu, gpv, gmv) = (g(hu, 0.0), g(-hu, 0.0), g(0.0, hv), g(0.0, -hv));
            let gx = (gpu - gmu) / (2.0 * hu);
            let gy = (gpv - gmv) / (2.0 * hv);
            let gxx = (gpu - 2.0 * g0 + gmu) / (hu * hu);
            let gyy = (gpv - 2.0 * g0 + gmv) / (hv * hv);
            let gxy = (g(hu, hv) - g(hu, -hv) - g(-hu, hv) + g(-hu, -hv)) / (4.0 * hu * hv);
            if !(gx.is_finite()
                && gy.is_finite()
                && gxx.is_finite()
                && gyy.is_finite()
                && gxy.is_finite())
            {
                return None;
            }
            let det = gxx * gyy - gxy * gxy;
            if det.abs() < 1e-30 {
                return None;
            }
            let dx = (-gx * gyy + gxy * gy) / det;
            let dy = (gxy * gx - gy * gxx) / det;
            q = Vector2::new(q.x + dx, q.y + dy);
            if (q.x - center.x).abs() > du || (q.y - center.y).abs() > dv {
                return None;
            }
            if dx.abs() < 1e-12 * du && dy.abs() < 1e-12 * dv {
                break;
            }
        }
        Some((q, self.g(q)))
    }
}

/// Joins the pieces a periodic seam split. A face's window spanning one
/// full period along a periodic axis identifies its two sides: a silhouette
/// crossing the seam leaves the domain on one side and re-enters on the
/// other at the same point, and the matching ends are joined across the
/// period (a chain whose two ends then meet closes).
fn merge_seam_curves(
    eval: &SurfaceEval<'_>,
    region: &FaceRegion,
    curves: Vec<UvCurve>,
    cancel: &CancelToken,
) -> Result<Vec<UvCurve>, TessError> {
    let Some((lo, hi)) = region.bbox() else {
        return Ok(curves);
    };
    let (u_period, v_period) = eval.periods();
    let span = |a: f64, b: f64| (b - a).max(0.0);
    let full_period = |width: f64, p: f64| -> bool {
        if !p.is_finite() || p <= 0.0 || width < p - 1e-6 * p {
            return false;
        }
        let k = (width / p).round();
        k >= 1.0 && (width - k * p).abs() <= 1e-6 * p
    };
    let u_seam = u_period.filter(|&p| full_period(span(lo.x, hi.x), p));
    let v_seam = v_period.filter(|&p| full_period(span(lo.y, hi.y), p));
    if u_seam.is_none() && v_seam.is_none() {
        return Ok(curves);
    }
    let eps_u = u_seam.map_or_else(|| 1e-6 * span(lo.x, hi.x).max(1.0), |p| 1e-6 * p);
    let eps_v = v_seam.map_or_else(|| 1e-6 * span(lo.y, hi.y).max(1.0), |p| 1e-6 * p);
    let on_seam = |p: Vector2<f64>| -> bool {
        let u_end =
            u_seam.is_some_and(|_| (p.x - lo.x).abs() <= eps_u || (p.x - hi.x).abs() <= eps_u);
        let v_end =
            v_seam.is_some_and(|_| (p.y - lo.y).abs() <= eps_v || (p.y - hi.y).abs() <= eps_v);
        u_end || v_end
    };
    // The shift that lands `b` on `a`'s sheet when both are the same seam
    // point on opposite sides; `None` otherwise.
    let seam_shift = |a: Vector2<f64>, b: Vector2<f64>| -> Option<Vector2<f64>> {
        if !on_seam(a) || !on_seam(b) {
            return None;
        }
        let pa = eval.point(a.x, a.y).ok()?;
        let pb = eval.point(b.x, b.y).ok()?;
        let join_tol = 1e-7 * (1.0 + pa.coords.norm().max(pb.coords.norm()));
        if (pa - pb).norm() > join_tol {
            return None;
        }
        let mut shift = Vector2::zeros();
        let mut crossed = false;
        match u_seam {
            Some(p) => {
                let offset = period_shift(a.x - b.x, p);
                if ((a.x - b.x) - offset).abs() > eps_u {
                    return None;
                }
                crossed |= offset != 0.0;
                shift.x = offset;
            }
            None => {
                if (a.x - b.x).abs() > eps_u {
                    return None;
                }
            }
        }
        match v_seam {
            Some(p) => {
                let offset = period_shift(a.y - b.y, p);
                if ((a.y - b.y) - offset).abs() > eps_v {
                    return None;
                }
                crossed |= offset != 0.0;
                shift.y = offset;
            }
            None => {
                if (a.y - b.y).abs() > eps_v {
                    return None;
                }
            }
        }
        crossed.then_some(shift)
    };
    let mut used = vec![false; curves.len()];
    let mut out: Vec<UvCurve> = Vec::new();
    for (index, curve) in curves.iter().enumerate() {
        if curve.closed {
            used[index] = true;
            out.push(curve.clone());
        }
    }
    for start in 0..curves.len() {
        if used[start] {
            continue;
        }
        cancel.check()?;
        used[start] = true;
        let mut chain = curves[start].uv.clone();
        loop {
            cancel.check()?;
            let mut changed = false;
            if let Some(&tail) = chain.last() {
                for index in 0..curves.len() {
                    if used[index] || curves[index].closed {
                        continue;
                    }
                    let other = &curves[index].uv;
                    let (Some(&c0), Some(&c1)) = (other.first(), other.last()) else {
                        continue;
                    };
                    if let Some(shift) = seam_shift(tail, c0) {
                        used[index] = true;
                        chain.extend(other[1..].iter().map(|&p| p + shift));
                        changed = true;
                        break;
                    }
                    if let Some(shift) = seam_shift(tail, c1) {
                        used[index] = true;
                        chain.extend(other[..other.len() - 1].iter().rev().map(|&p| p + shift));
                        changed = true;
                        break;
                    }
                }
            }
            if changed {
                continue;
            }
            let head = chain[0];
            for index in 0..curves.len() {
                if used[index] || curves[index].closed {
                    continue;
                }
                let other = &curves[index].uv;
                let (Some(&c0), Some(&c1)) = (other.first(), other.last()) else {
                    continue;
                };
                if let Some(shift) = seam_shift(head, c1) {
                    used[index] = true;
                    let mut prefix: Vec<Vector2<f64>> = other[..other.len() - 1]
                        .iter()
                        .map(|&p| p + shift)
                        .collect();
                    prefix.extend_from_slice(&chain);
                    chain = prefix;
                    changed = true;
                    break;
                }
                if let Some(shift) = seam_shift(head, c0) {
                    used[index] = true;
                    let mut prefix: Vec<Vector2<f64>> =
                        other[1..].iter().rev().map(|&p| p + shift).collect();
                    prefix.extend_from_slice(&chain);
                    chain = prefix;
                    changed = true;
                    break;
                }
            }
            if !changed {
                break;
            }
        }
        let closed =
            chain.len() >= 2 && seam_shift(chain[0], *chain.last().unwrap_or(&chain[0])).is_some();
        out.push(UvCurve { uv: chain, closed });
    }
    Ok(out)
}

fn clip_uv_chain(
    region: &FaceRegion,
    uv: &[Vector2<f64>],
    closed: bool,
    cancel: &CancelToken,
) -> Result<Vec<UvCurve>, TessError> {
    if uv.len() < 2 {
        return Ok(Vec::new());
    }
    cancel.check()?;
    let inside: Vec<bool> = uv
        .iter()
        .map(|p| region.contains_near(*p, 1.0e-9))
        .collect();
    if inside.iter().all(|&x| x) {
        return Ok(vec![UvCurve {
            uv: uv.to_vec(),
            closed,
        }]);
    }
    if !inside.iter().any(|&x| x) {
        return Ok(Vec::new());
    }
    let bisect = |a: Vector2<f64>, b: Vector2<f64>, inside_a: bool| -> Vector2<f64> {
        let mut lo = a;
        let mut hi = b;
        for _ in 0..50 {
            let mid = (lo + hi) * 0.5;
            if region.contains_near(mid, 1.0e-9) == inside_a {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        (lo + hi) * 0.5
    };
    let mut runs: Vec<Vec<Vector2<f64>>> = Vec::new();
    let mut run: Vec<Vector2<f64>> = Vec::new();
    if inside[0] {
        run.push(uv[0]);
    }
    for i in 0..uv.len() - 1 {
        let a = uv[i];
        let b = uv[i + 1];
        let ia = inside[i];
        let ib = inside[i + 1];
        if ia && ib {
            if run.is_empty() {
                run.push(a);
            }
            run.push(b);
        } else if ia && !ib {
            if run.is_empty() {
                run.push(a);
            }
            run.push(bisect(a, b, true));
            runs.push(std::mem::take(&mut run));
        } else if !ia && ib {
            run.clear();
            run.push(bisect(a, b, false));
            run.push(b);
        }
    }
    if !run.is_empty() {
        runs.push(run);
    }
    if closed && runs.len() >= 2 && inside[0] && inside[uv.len() - 1] {
        // The last run continues into the first through the closing point.
        let first = runs.remove(0);
        if let Some(last) = runs.last_mut() {
            last.extend(first.into_iter().skip(1));
        }
    }
    let mut out = Vec::new();
    for run in runs {
        let mut cleaned: Vec<Vector2<f64>> = Vec::new();
        for p in run {
            if cleaned.last().is_none_or(|&q| (q - p).norm() > 1e-14) {
                cleaned.push(p);
            }
        }
        if cleaned.len() >= 2 {
            out.push(UvCurve {
                uv: cleaned,
                closed: false,
            });
        }
    }
    Ok(out)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::face::FaceNode;
    use ocad_brep::RevolutionSurface;

    type CurveSamples = Vec<Vec<(Point3<f64>, Option<Vector3<f64>>)>>;

    fn rectangle_region(u0: f64, u1: f64, v0: f64, v1: f64) -> FaceRegion {
        let node = |x: f64, y: f64| FaceNode {
            uv: Vector2::new(x, y),
            gid: 0,
            pos: Point3::origin(),
            source: None,
            normal: None,
        };
        FaceRegion {
            transposed: false,
            loops: vec![vec![node(u0, v0), node(u1, v0), node(u1, v1), node(u0, v1)]],
        }
    }

    fn surfaces_curves(
        surface: &Surface,
        region: &FaceRegion,
        view: View,
        params: &SilhouetteParams,
    ) -> CurveSamples {
        let eval = SurfaceEval::new(surface);
        let cancel = CancelToken::new();
        let curves =
            face_silhouettes(surface, &eval, region, false, &view, params, &cancel).unwrap();
        curves
            .into_iter()
            .map(|curve| {
                curve
                    .uv
                    .iter()
                    .map(|uv| {
                        (
                            eval.point(uv.x, uv.y).unwrap(),
                            eval.normal(uv.x, uv.y).ok(),
                        )
                    })
                    .collect()
            })
            .collect()
    }

    fn full_region() -> FaceRegion {
        rectangle_region(-4.0, TAU + 4.0, -4.0, TAU + 4.0)
    }

    #[test]
    fn revolution_circle_profile_uses_sphere_and_torus_analytic_silhouettes() {
        let params = SilhouetteParams::new(0.02, 32);
        let region = full_region();
        // A circle centred on the axis sweeps a sphere of radius 2.
        let sphere_circle =
            Circle3::try_new(Point3::origin(), Vector3::x(), Vector3::z(), 2.0).unwrap();
        let sphere_rev = Surface::Revolution(
            RevolutionSurface::try_new(
                Curve3::Circle(sphere_circle),
                Point3::origin(),
                Vector3::z(),
            )
            .unwrap(),
        );
        let view = View::Parallel(Vector3::y());
        let curves = surfaces_curves(&sphere_rev, &region, view, &params);
        assert!(!curves.is_empty(), "no revolution-sphere silhouette");
        for curve in &curves {
            for (p, _) in curve {
                assert!((p.coords.norm() - 2.0).abs() < 1e-6, "off sphere: {p:?}");
                assert!(p.y.abs() < 1e-6, "not the great circle: {p:?}");
                let radial = p.coords / 2.0;
                assert!(
                    radial.dot(&Vector3::y()).abs() < 1e-6,
                    "not silhouette: {p:?}"
                );
            }
        }

        // A circle of radius 1 centred at distance 5 sweeps a torus R=5, r=1.
        let torus_circle =
            Circle3::try_new(Point3::new(5.0, 0.0, 0.0), Vector3::x(), Vector3::z(), 1.0).unwrap();
        let torus_rev = Surface::Revolution(
            RevolutionSurface::try_new(
                Curve3::Circle(torus_circle),
                Point3::origin(),
                Vector3::z(),
            )
            .unwrap(),
        );
        let axis_view = View::Parallel(Vector3::z());
        let curves = surfaces_curves(&torus_rev, &region, axis_view, &params);
        let mut radii: Vec<f64> = curves
            .iter()
            .map(|curve| {
                let mut radius: Option<f64> = None;
                for (p, n) in curve {
                    assert!(p.z.abs() < 1e-6, "axis equator not flat: {p:?}");
                    let rho = p.x.hypot(p.y);
                    if let Some(expected) = radius {
                        assert!((rho - expected).abs() < 1e-4, "not a circle: {p:?}");
                    } else {
                        radius = Some(rho);
                    }
                    let n = n.expect("torus normal");
                    assert!(n.dot(&Vector3::z()).abs() < 1e-5, "not silhouette: {p:?}");
                }
                radius.unwrap()
            })
            .collect();
        radii.sort_by(f64::total_cmp);
        assert_eq!(radii.len(), 2, "equators: {radii:?}");
        assert!((radii[0] - 4.0).abs() < 1e-5 && (radii[1] - 6.0).abs() < 1e-5);

        // Square to the axis: two latitude circles and two meridians.
        let side_view = View::Parallel(Vector3::x());
        let curves = surfaces_curves(&torus_rev, &region, side_view, &params);
        assert_eq!(curves.len(), 4, "side-on torus curves: {}", curves.len());
        for curve in &curves {
            for (p, n) in curve {
                let rho = p.x.hypot(p.y);
                let off = ((rho - 5.0).powi(2) + p.z * p.z).sqrt() - 1.0;
                assert!(off.abs() < 1e-5, "off torus: {p:?} off={off}");
                let n = n.expect("torus normal");
                assert!(n.dot(&Vector3::x()).abs() < 1e-5, "not silhouette: {p:?}");
            }
        }

        // From an eye on the axis the two contour circles are where the
        // profile normal faces the eye.
        let eye = Point3::new(0.0, 0.0, 10.0);
        let curves = surfaces_curves(&torus_rev, &region, View::Perspective(eye), &params);
        assert!(!curves.is_empty(), "no perspective torus silhouette");
        for curve in &curves {
            for (p, n) in curve {
                let rho = p.x.hypot(p.y);
                let off = ((rho - 5.0).powi(2) + p.z * p.z).sqrt() - 1.0;
                assert!(off.abs() < 1e-5, "off torus: {p:?} off={off}");
                let n = n.expect("torus normal");
                assert!(n.dot(&(p - eye)).abs() < 1e-4, "not silhouette: {p:?}");
            }
        }
    }

    #[test]
    fn revolution_ellipse_profile_uses_spheroid_plane_sections() {
        let params = SilhouetteParams::new(0.01, 32);
        let ellipse =
            Ellipse3::try_new(Point3::origin(), Vector3::x(), Vector3::z(), 3.0, 2.0).unwrap();
        let surface = Surface::Revolution(
            RevolutionSurface::try_new(Curve3::Ellipse(ellipse), Point3::origin(), Vector3::z())
                .unwrap(),
        );
        let region = full_region();
        let on_ellipsoid =
            |p: Point3<f64>| p.x * p.x / 9.0 + p.y * p.y / 9.0 + p.z * p.z / 4.0 - 1.0;
        let normal = |p: Point3<f64>| Vector3::new(p.x / 9.0, p.y / 9.0, p.z / 4.0);
        let axis_view = View::Parallel(Vector3::z());
        let curves = surfaces_curves(&surface, &region, axis_view, &params);
        assert!(!curves.is_empty(), "no spheroid silhouette");
        for curve in &curves {
            for (p, _) in curve {
                assert!(on_ellipsoid(*p).abs() < 1e-6, "off spheroid: {p:?}");
                assert!(p.z.abs() < 1e-6, "axis view not the equator: {p:?}");
                assert!((p.x * p.x + p.y * p.y).sqrt() - 3.0 < 1e-5);
            }
        }
        let d = Vector3::new(1.0, 0.0, 1.0).normalize();
        let curves = surfaces_curves(&surface, &region, View::Parallel(d), &params);
        assert!(!curves.is_empty(), "no oblique spheroid silhouette");
        for curve in &curves {
            for (p, _) in curve {
                assert!(on_ellipsoid(*p).abs() < 1e-6, "off spheroid: {p:?}");
                assert!(normal(*p).dot(&d).abs() < 1e-6, "not silhouette: {p:?}");
            }
        }
        let eye = Point3::new(0.0, 0.0, 10.0);
        let curves = surfaces_curves(&surface, &region, View::Perspective(eye), &params);
        assert!(!curves.is_empty(), "no perspective spheroid silhouette");
        for curve in &curves {
            for (p, _) in curve {
                assert!(on_ellipsoid(*p).abs() < 1e-6, "off spheroid: {p:?}");
                assert!(
                    normal(*p).dot(&(*p - eye)).abs() < 1e-5,
                    "not silhouette: {p:?}"
                );
            }
        }
    }

    #[test]
    fn oblique_extrusion_conic_generators_are_solved_analytically() {
        let params = SilhouetteParams::new(0.02, 32);
        let circle = Circle3::try_new(Point3::origin(), Vector3::x(), Vector3::y(), 2.0).unwrap();
        let dir = Vector3::new(0.0, 1.0, 0.5).normalize();
        let ext = ocad_brep::ExtrusionSurface::try_new(Curve3::Circle(circle), dir).unwrap();
        let surface = Surface::Extrusion(ext);
        let region = rectangle_region(-0.5, TAU - 0.5, -2.0, 3.0);
        let view_dir = Vector3::x();
        let curves = surfaces_curves(&surface, &region, View::Parallel(view_dir), &params);
        assert_eq!(curves.len(), 2, "oblique generators: {}", curves.len());
        for curve in &curves {
            assert_eq!(curve.len(), 2, "generator clipped into one segment");
            for (p, n) in curve {
                let n = n.expect("extrusion normal");
                assert!(n.dot(&view_dir).abs() < 1e-6, "not silhouette: {p:?}");
                let v = p.z / dir.z;
                let c = p.coords - dir * v;
                assert!(c.z.abs() < 1e-6, "off profile plane: {p:?}");
                assert!((c.x.hypot(c.y) - 2.0).abs() < 1e-5, "off extrusion: {p:?}");
            }
        }
        let eye = Point3::new(5.0, 0.0, 2.0);
        let curves = surfaces_curves(&surface, &region, View::Perspective(eye), &params);
        assert!(!curves.is_empty(), "no perspective extrusion silhouette");
        for curve in &curves {
            for (p, n) in curve {
                let n = n.expect("extrusion normal");
                assert!(n.dot(&(*p - eye)).abs() < 1e-4, "not silhouette: {p:?}");
            }
        }
        // Looking along the extrusion direction leaves normals square to the view.
        let along_view = View::Parallel(dir);
        let curves = surfaces_curves(&surface, &region, along_view, &params);
        assert_eq!(curves.len(), 1, "whole extrusion boundary expected");
        assert_eq!(curves[0].len(), 5, "closed rectangle chain");
    }

    #[test]
    fn revolution_normal_dot_view_is_sinusoidal_around_the_axis() {
        let circle =
            Circle3::try_new(Point3::new(5.0, 0.0, 0.0), Vector3::x(), Vector3::z(), 1.0).unwrap();
        let surface = Surface::Revolution(
            RevolutionSurface::try_new(Curve3::Circle(circle), Point3::origin(), Vector3::z())
                .unwrap(),
        );
        let eval = SurfaceEval::new(&surface);
        let axis = Vector3::z();
        let d = Vector3::new(1.0, 0.3, 0.2).normalize();
        for v in [-1.0, 0.0, 0.7, 2.3, 4.1] {
            let coeff = profile_coeff(&eval, &axis, &d, v).unwrap();
            for u in [-2.0, 0.3, 1.7, 4.0] {
                let expected = eval.normal(u, v).unwrap().dot(&d);
                let got =
                    coeff.c + coeff.a * deterministic::cos(u) + coeff.b * deterministic::sin(u);
                assert!(
                    (got - expected).abs() < 1e-9,
                    "u={u} v={v}: {got} vs {expected}"
                );
            }
        }
        let eye = Point3::new(3.0, -2.0, 1.5);
        for v in [-1.0, 0.0, 0.7, 2.3, 4.1] {
            let coeff = profile_coeff_perspective(&eval, Point3::origin(), axis, eye, v).unwrap();
            for u in [-2.0, 0.3, 1.7, 4.0] {
                let p = eval.point(u, v).unwrap();
                let expected = eval.normal(u, v).unwrap().dot(&(p - eye));
                let got =
                    coeff.c + coeff.a * deterministic::cos(u) + coeff.b * deterministic::sin(u);
                assert!(
                    (got - expected).abs() < 1e-9,
                    "perspective u={u} v={v}: {got} vs {expected}"
                );
            }
        }
    }

    #[test]
    fn revolution_profile_solver_handles_oblique_and_near_axis_torus_views() {
        let params = SilhouetteParams::new(0.02, 48);
        let circle =
            Circle3::try_new(Point3::new(5.0, 0.0, 0.0), Vector3::x(), Vector3::z(), 1.0).unwrap();
        let surface = Surface::Revolution(
            RevolutionSurface::try_new(Curve3::Circle(circle), Point3::origin(), Vector3::z())
                .unwrap(),
        );
        let region = rectangle_region(-PI, PI, -PI, PI);
        for direction in [
            Vector3::new(1.0, 0.3, 0.2).normalize(),
            Vector3::new(0.0002, 0.0, 1.0).normalize(),
        ] {
            let curves = surfaces_curves(&surface, &region, View::Parallel(direction), &params);
            assert!(!curves.is_empty(), "no silhouette for {direction:?}");
            for curve in &curves {
                for (p, n) in curve {
                    let rho = p.x.hypot(p.y);
                    let off = ((rho - 5.0).powi(2) + p.z * p.z).sqrt() - 1.0;
                    assert!(off.abs() < 2e-4, "off torus: {p:?} off={off}");
                    let n = n.expect("torus normal");
                    assert!(
                        n.dot(&direction).abs() < 2e-4,
                        "not silhouette: {p:?} dot={}",
                        n.dot(&direction)
                    );
                }
            }
        }
        let eye = Point3::new(8.0, 3.0, 2.0);
        let wide = rectangle_region(-PI - 1.0, PI + 1.0, -PI - 1.0, PI + 1.0);
        let curves = surfaces_curves(&surface, &wide, View::Perspective(eye), &params);
        assert!(!curves.is_empty(), "no perspective torus silhouette");
        for curve in &curves {
            for (p, n) in curve {
                let rho = p.x.hypot(p.y);
                let off = ((rho - 5.0).powi(2) + p.z * p.z).sqrt() - 1.0;
                assert!(off.abs() < 2e-4, "off torus: {p:?} off={off}");
                let n = n.expect("torus normal");
                assert!(
                    n.dot(&(p - eye)).abs() < 2e-4,
                    "not perspective silhouette: {p:?} dot={}",
                    n.dot(&(p - eye))
                );
            }
        }
    }

    #[test]
    fn revolution_profile_solver_handles_a_spline_profile() {
        use nalgebra::Vector4;
        let params = SilhouetteParams::new(0.01, 48);
        let controls = vec![
            Vector4::new(4.0, 0.0, 0.0, 1.0),
            Vector4::new(6.0, 0.0, 2.0, 1.0),
            Vector4::new(3.0, 0.0, 5.0, 1.0),
        ];
        let spline =
            ocad_geom::BSplineCurve::try_new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], controls)
                .unwrap();
        let surface = Surface::Revolution(
            RevolutionSurface::try_new(Curve3::Spline(spline), Point3::origin(), Vector3::z())
                .unwrap(),
        );
        let region = rectangle_region(-PI, PI, 0.0, 1.0);
        let direction = Vector3::new(1.0, 0.4, 0.3).normalize();
        let curves = surfaces_curves(&surface, &region, View::Parallel(direction), &params);
        assert!(!curves.is_empty(), "no spline profile silhouette");
        for curve in &curves {
            assert!(curve.len() >= 2);
            for (p, n) in curve {
                let n = n.expect("spline revolution normal");
                assert!(
                    n.dot(&direction).abs() < 1e-4,
                    "not silhouette: {p:?} dot={}",
                    n.dot(&direction)
                );
            }
        }
        // Viewed along the revolution axis the contour is the latitude
        // circle where the profile's radius turns.
        let axis_view = Vector3::z();
        let curves = surfaces_curves(&surface, &region, View::Parallel(axis_view), &params);
        assert!(!curves.is_empty(), "no axis-view spline silhouette");
        for curve in &curves {
            for (p, n) in curve {
                let n = n.expect("spline revolution normal");
                assert!(
                    n.dot(&axis_view).abs() < 1e-4,
                    "not silhouette: {p:?} dot={}",
                    n.dot(&axis_view)
                );
            }
        }
        for eye in [Point3::new(6.0, 2.0, 7.0), Point3::new(0.0, 0.0, 10.0)] {
            let curves = surfaces_curves(&surface, &region, View::Perspective(eye), &params);
            assert!(!curves.is_empty(), "no perspective spline silhouette");
            for curve in &curves {
                for (p, n) in curve {
                    let n = n.expect("spline revolution normal");
                    assert!(
                        n.dot(&(p - eye)).abs() < 1e-4,
                        "not perspective silhouette: {p:?} dot={}",
                        n.dot(&(p - eye))
                    );
                }
            }
        }
        // Square to the axis the profile's meridians lie edge-on at the two
        // parameter angles perpendicular to the view.
        let side_view = Vector3::x();
        let curves = surfaces_curves(&surface, &region, View::Parallel(side_view), &params);
        assert!(!curves.is_empty(), "no side-view spline silhouette");
        for curve in &curves {
            for (p, n) in curve {
                let n = n.expect("spline revolution normal");
                assert!(
                    n.dot(&side_view).abs() < 1e-4,
                    "not silhouette: {p:?} dot={}",
                    n.dot(&side_view)
                );
                assert!(p.x.abs() < 1e-4, "not a meridian: {p:?}");
            }
        }
    }

    #[test]
    fn revolution_profile_solver_finds_perpendicular_latitude_circles() {
        use nalgebra::Vector4;
        let params = SilhouetteParams::new(0.01, 48);
        let controls = vec![
            Vector4::new(4.0, 0.0, 0.0, 1.0),
            Vector4::new(6.0, 0.0, 3.0, 1.0),
            Vector4::new(3.0, 0.0, 1.0, 1.0),
        ];
        let spline =
            ocad_geom::BSplineCurve::try_new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], controls)
                .unwrap();
        let surface = Surface::Revolution(
            RevolutionSurface::try_new(Curve3::Spline(spline), Point3::origin(), Vector3::z())
                .unwrap(),
        );
        let region = rectangle_region(-PI, PI, 0.0, 1.0);
        let view = Vector3::x();
        let curves = surfaces_curves(&surface, &region, View::Parallel(view), &params);
        assert!(!curves.is_empty(), "no perpendicular spline silhouette");
        let mut latitude = false;
        let mut meridian = false;
        for curve in &curves {
            if curve.len() < 2 {
                continue;
            }
            let on_meridian = curve.iter().all(|(p, _)| p.x.abs() < 1e-4);
            let on_latitude = curve.len() >= 8
                && curve.iter().all(|(p, _)| {
                    let rho = p.x.hypot(p.y);
                    (p.z - 1.8).abs() < 1e-3 && (rho - 4.6).abs() < 1e-3
                });
            for (p, n) in curve {
                let n = n.expect("spline revolution normal");
                assert!(
                    n.dot(&view).abs() < 1e-4,
                    "not silhouette: {p:?} dot={}",
                    n.dot(&view)
                );
            }
            latitude |= on_latitude;
            meridian |= on_meridian;
        }
        assert!(meridian, "no meridian in {curves:?}");
        assert!(latitude, "no latitude circle in {curves:?}");
    }

    #[test]
    fn closed_curve_clipped_by_a_hole_joins_through_its_closing_point() {
        let node = |x: f64, y: f64| FaceNode {
            uv: Vector2::new(x, y),
            gid: 0,
            pos: Point3::origin(),
            source: None,
            normal: None,
        };
        let outer = vec![
            node(-3.0, -3.0),
            node(3.0, -3.0),
            node(3.0, 3.0),
            node(-3.0, 3.0),
        ];
        let hole = vec![
            node(-2.0, -2.0),
            node(-2.0, 2.0),
            node(-0.5, 2.0),
            node(-0.5, -2.0),
        ];
        let region = FaceRegion {
            transposed: false,
            loops: vec![outer, hole],
        };
        let n = 96usize;
        let uv: Vec<Vector2<f64>> = (0..=n)
            .map(|k| {
                let t = TAU * k as f64 / n as f64;
                Vector2::new(1.5 * deterministic::cos(t), 1.5 * deterministic::sin(t))
            })
            .collect();
        let cancel = CancelToken::new();
        let curves = clip_uv_chain(&region, &uv, true, &cancel).unwrap();
        assert_eq!(curves.len(), 1, "split at the closing point: {curves:?}");
        assert!(!curves[0].closed);
        let inner = &curves[0].uv;
        assert!(inner.len() > n / 2);
        for end in [inner.first().unwrap(), inner.last().unwrap()] {
            assert!((end.x + 0.5).abs() < 1e-6, "end not on hole: {end:?}");
        }
    }

    #[test]
    fn seam_merge_joins_across_a_multi_period_window() {
        let circle = Circle3::try_new(Point3::origin(), Vector3::x(), Vector3::y(), 1.0).unwrap();
        let ext =
            ocad_brep::ExtrusionSurface::try_new(Curve3::Circle(circle), Vector3::z()).unwrap();
        let surface = Surface::Extrusion(ext);
        let eval = SurfaceEval::new(&surface);
        let region = rectangle_region(0.0, 2.0 * TAU, 0.0, 1.0);
        let cancel = CancelToken::new();
        let curves = vec![
            UvCurve {
                uv: vec![Vector2::new(1.0, 0.2), Vector2::new(0.0, 0.4)],
                closed: false,
            },
            UvCurve {
                uv: vec![Vector2::new(2.0 * TAU, 0.4), Vector2::new(3.0, 0.7)],
                closed: false,
            },
        ];
        let merged = merge_seam_curves(&eval, &region, curves, &cancel).unwrap();
        assert_eq!(merged.len(), 1, "curves did not merge: {merged:?}");
        let uv = &merged[0].uv;
        assert_eq!(uv.len(), 3);
        assert!((uv[0] - Vector2::new(1.0, 0.2)).norm() < 1e-12);
        assert!((uv[1] - Vector2::new(0.0, 0.4)).norm() < 1e-12);
        let expected = Vector2::new(3.0 - 2.0 * TAU, 0.7);
        assert!((uv[2] - expected).norm() < 1e-9, "third point {:?}", uv[2]);
    }

    #[test]
    fn full_sphere_body_silhouette_is_a_full_circle() {
        let body = ocad_build::prim::sphere_solid(10.0).unwrap();
        let params = SilhouetteParams::new(0.02, 32);
        let curves = silhouette_lines(
            &body,
            &SilhouetteView::Parallel([0.0, -1.0, 0.0]),
            &params,
            &CancelToken::new(),
        )
        .unwrap();
        assert_eq!(curves.len(), 1, "one silhouette circle: {}", curves.len());
        let curve = &curves[0];
        assert!(curve.closed, "sphere silhouette is closed");
        assert!(curve.points.len() > 32);
        for point in &curve.points {
            let radius = (point[0] * point[0] + point[1] * point[1] + point[2] * point[2]).sqrt();
            assert!((radius - 10.0).abs() < 1.0e-6, "off sphere: {point:?}");
            assert!(point[1].abs() < 1.0e-6, "off silhouette plane: {point:?}");
        }
        let length = curve.length();
        let expected = std::f64::consts::TAU * 10.0;
        assert!(
            (length - expected).abs() < 0.01 * expected,
            "length {length} vs {expected}"
        );
    }

    #[test]
    fn occt_gtest_spline_sampling_and_edge_on_projection() {
        use nalgebra::Vector4;
        use ocad_geom::BSplineSurface;

        let a_y = [0.0, 0.25, -0.25, 0.0];
        let controls: Vec<Vector4<f64>> = (0..2)
            .flat_map(|j| (0..4).map(move |i| Vector4::new(i as f64 / 3.0, a_y[i], j as f64, 1.0)))
            .collect();
        let knots_u = vec![0.0; 4]
            .into_iter()
            .chain(vec![1.0; 4])
            .collect::<Vec<f64>>();
        let knots_v = vec![0.0, 0.0, 1.0, 1.0];
        let surface = BSplineSurface::try_new(3, 1, knots_u, knots_v, controls).unwrap();
        assert_eq!((surface.degree_u(), surface.degree_v()), (3, 1));
        assert_eq!(surface.domain(), ((0.0, 1.0), (0.0, 1.0)));

        let spline = Surface::Spline(surface.clone());
        let original_box = surface_sample_counts(&spline, (0.0, 1.0), (0.0, 1.0));
        assert_eq!(original_box, (6, 2));

        // Degree elevation to (6, 11) and knot-domain change to [-2,6] x
        // [100,104], as in the reference surface test.
        let mut elevated = surface.clone();
        elevated.increase_degree_u(6).unwrap();
        elevated.increase_degree_v(11).unwrap();
        let mapped_u: Vec<f64> = elevated.knots_u().iter().map(|k| -2.0 + 8.0 * k).collect();
        let mapped_v: Vec<f64> = elevated.knots_v().iter().map(|k| 100.0 + 4.0 * k).collect();
        let high = BSplineSurface::try_new(6, 11, mapped_u, mapped_v, elevated.controls().to_vec())
            .unwrap();
        assert_eq!(high.degree_u(), 6);
        assert_eq!(high.degree_v(), 11);
        assert_eq!(high.domain(), ((-2.0, 6.0), (100.0, 104.0)));
        let high_surface = Surface::Spline(high.clone());
        let usamples = 2 * 6;
        let vsamples = 2 * 11;
        assert_eq!(
            surface_sample_counts(&high_surface, (-2.0, 6.0), (100.0, 104.0)),
            (usamples, vsamples)
        );
        assert_eq!(
            surface_sample_counts(&high_surface, (-2.0, 2.0), (102.0, 104.0)),
            (usamples / 2, vsamples / 2)
        );
        assert_eq!(
            surface_sample_counts(&high_surface, (-2.0, -1.5), (100.0, 100.25)),
            (5, 5)
        );
        assert_eq!(
            surface_sample_counts(&high_surface, (-4.0, 8.0), (98.0, 106.0)),
            (usamples, vsamples)
        );

        // Geometry survives elevation and knot-domain rescaling.
        for &(u, v) in &[(0.0, 0.0), (0.25, 0.5), (0.5, 0.75), (1.0, 1.0)] {
            let before = surface.point(u, v).unwrap();
            let after = high.point(-2.0 + 8.0 * u, 100.0 + 4.0 * v).unwrap();
            assert!(
                (before - after).norm() < 1.0e-9,
                "geometry moved: {before:?} {after:?}"
            );
        }

        // Edge-on projection: every pole row collapses along the projection
        // axis, so the whole boundary is the silhouette.
        let params = SilhouetteParams::new(0.01, 32);
        let region = rectangle_region(0.0, 1.0, 0.0, 1.0);
        let curves = surfaces_curves(&spline, &region, View::Parallel(Vector3::z()), &params);
        assert!(!curves.is_empty(), "edge-on spline silhouette missing");
        for curve in &curves {
            for pair in curve.windows(2) {
                assert!((pair[0].0 - pair[1].0).norm() > 0.0);
            }
            for (point, _) in curve {
                assert!((-1.0e-6..=1.0 + 1.0e-6).contains(&point.z));
                assert!(point.x.abs() <= 1.0 + 1.0e-6);
            }
        }
        let high_region = rectangle_region(-2.0, 6.0, 100.0, 104.0);
        let high_curves = surfaces_curves(
            &high_surface,
            &high_region,
            View::Parallel(Vector3::z()),
            &params,
        );
        assert!(
            !high_curves.is_empty(),
            "elevated edge-on spline silhouette missing"
        );
    }
}
