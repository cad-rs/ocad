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
use ocad_topo::FaceId;

use crate::cancel::CancelToken;
use crate::face::{self, FacePoints, FaceRegion};
use crate::mapping::SurfaceEval;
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

#[derive(Clone)]
struct UvCurve {
    uv: Vec<Vector2<f64>>,
    closed: bool,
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
    if !params.tolerance.is_finite() || params.tolerance <= 0.0 {
        return Err(TessError::InvalidParameter("silhouette tolerance"));
    }
    if params.grid < 2 {
        return Err(TessError::InvalidParameter("silhouette grid"));
    }
    let parsed_view = parse_view(view)?;
    cancel.check()?;
    let boundary_params = TessellationParams::new(params.tolerance, 0.5);
    let mut sampling = Sampling::new(body, &boundary_params, cancel)?;
    crate::uncross::refine_shared_samples(body, &mut sampling, cancel)?;
    crate::drop_unresolved_samples(body, &mut sampling, &boundary_params, cancel)?;
    let face_count = body.topo().len_faces();
    let caches = sampling.uv_cache.split_by_face(face_count);
    let mut out = Vec::new();
    for fi in 0..face_count {
        cancel.check()?;
        let face = FaceId(fi as u32);
        let geometry = body.face(face).map_err(|_| TessError::Missing)?;
        let mut points = FacePoints::new(&sampling.pool.points);
        let mut cache = caches.get(fi).cloned().unwrap_or_default();
        let region = match face::build_face_domain(
            body,
            face,
            &sampling.samples,
            &mut points,
            &boundary_params,
            &mut cache,
            cancel,
        ) {
            Ok(region) => region,
            Err(TessError::Canceled) => return Err(TessError::Canceled),
            Err(_) => continue,
        };
        if region.loops.is_empty() {
            continue;
        }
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
            &parsed_view,
            params,
            cancel,
        )?;
        let curves = merge_seam_curves(&eval, &region, curves, cancel)?;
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
    }
    Ok(out)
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
                if let Some(curves) = sphere_silhouette(eval, region, sphere, view, params, cancel)?
                {
                    return Ok(curves);
                }
            }
            Surface::Torus(torus) => {
                if let Some(curves) =
                    torus_axis_silhouette(eval, region, torus, view, params, cancel)?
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
                Curve3::Circle(circle) if circle.normal().dot(&ext.dir).abs() >= 1.0 - 1e-9 => {
                    return match generators(eval, region, view, cancel)? {
                        Special::None => Ok(Vec::new()),
                        Special::Whole => Ok(region_boundary_curves(region)),
                        Special::Curves(curves) => Ok(curves),
                    };
                }
                _ => {}
            },
            Surface::Revolution(rev) if revolution_line_is_quadric(rev) => {
                return match generators(eval, region, view, cancel)? {
                    Special::None => Ok(Vec::new()),
                    Special::Whole => Ok(region_boundary_curves(region)),
                    Special::Curves(curves) => Ok(curves),
                };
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
    let val_at = |s: f64| region.contains(a + (b - a) * s);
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
    let step = if radius > tolerance {
        let x = (1.0 - tolerance / radius).clamp(-1.0, 1.0);
        2.0 * deterministic::acos(x)
    } else {
        PI
    }
    .clamp(1e-4, PI / 2.0);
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
    let (u_period, v_period) = eval.periods();
    let mut uvs = Vec::with_capacity(n + 1);
    let mut prev: Option<Vector2<f64>> = None;
    for k in 0..=n {
        if k.is_multiple_of(256) {
            cancel.check()?;
        }
        let t = TAU * k as f64 / n as f64;
        let p = center + (x * deterministic::cos(t) + y * deterministic::sin(t)) * radius;
        let (u, v) = eval.project(p, prev.map(|q| (q.x, q.y)))?;
        let uv = if let Some(q) = prev {
            let mut uu = u;
            let mut vv = v;
            if let Some(period) = u_period {
                let raw = uu - q.x;
                uu = q.x + raw - period * (raw / period).round();
            }
            if let Some(period) = v_period {
                let raw = vv - q.y;
                vv = q.y + raw - period * (raw / period).round();
            }
            Vector2::new(uu, vv)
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
    sphere: &ocad_geom::Sphere,
    view: &View,
    params: &SilhouetteParams,
    cancel: &CancelToken,
) -> Result<Option<Vec<UvCurve>>, TessError> {
    let radius = sphere.radius();
    let (center, circle_radius, x, y) = match view {
        View::Parallel(d) => {
            let x = perpendicular(*d);
            let y = d.cross(&x);
            (sphere.center(), radius, x, y)
        }
        View::Perspective(eye) => {
            let w = *eye - sphere.center();
            let dist = w.norm();
            if dist <= radius * (1.0 + 1e-12) {
                return Ok(Some(Vec::new()));
            }
            let wn = w / dist;
            let x = perpendicular(wn);
            let y = wn.cross(&x);
            let center = sphere.center() + wn * (radius * radius / dist);
            let circle_radius = radius * (dist * dist - radius * radius).sqrt() / dist;
            (center, circle_radius, x, y)
        }
    };
    let uv = sample_uv_circle(
        eval,
        center,
        x,
        y,
        circle_radius,
        region,
        params.tolerance,
        cancel,
    )?;
    let curves = clip_uv_chain(region, &uv, true, cancel)?;
    Ok(Some(curves))
}

fn shifted_in_range(value: f64, lo: f64, hi: f64, period: f64) -> Option<f64> {
    let k = ((lo - value) / period).ceil();
    let shifted = value + k * period;
    (shifted <= hi + 1e-9).then_some(shifted)
}

fn torus_axis_silhouette(
    _eval: &SurfaceEval<'_>,
    region: &FaceRegion,
    torus: &ocad_geom::Torus,
    view: &View,
    params: &SilhouetteParams,
    cancel: &CancelToken,
) -> Result<Option<Vec<UvCurve>>, TessError> {
    let View::Parallel(d) = view else {
        return Ok(None);
    };
    if d.dot(&torus.z_dir()).abs() < 1.0 - ANGULAR_EPS {
        return Ok(None);
    }
    let Some((lo, hi)) = region.bbox() else {
        return Ok(Some(Vec::new()));
    };
    let candidates = [
        (0.0, torus.major_radius() + torus.minor_radius()),
        (PI, (torus.major_radius() - torus.minor_radius()).abs()),
    ];
    let mut sampled = false;
    let mut out = Vec::new();
    for (base_v, radius) in candidates {
        let Some(v_param) = shifted_in_range(base_v, lo.y, hi.y, TAU) else {
            continue;
        };
        sampled = true;
        let span = hi.x - lo.x;
        let n = circle_sample_count(radius, span, params.tolerance);
        let uv: Vec<Vector2<f64>> = (0..=n)
            .map(|k| Vector2::new(lo.x + span * k as f64 / n as f64, v_param))
            .collect();
        out.extend(clip_uv_chain(region, &uv, false, cancel)?);
    }
    if sampled && !out.is_empty() {
        Ok(Some(out))
    } else {
        Ok(None)
    }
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
    let u_seam = u_period.filter(|&p| p > 0.0 && (span(lo.x, hi.x) - p).abs() <= 1e-6 * p);
    let v_seam = v_period.filter(|&p| p > 0.0 && (span(lo.y, hi.y) - p).abs() <= 1e-6 * p);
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
                let k = ((a.x - b.x) / p).round();
                if ((a.x - b.x) - k * p).abs() > eps_u {
                    return None;
                }
                crossed |= k != 0.0;
                shift.x = k * p;
            }
            None => {
                if (a.x - b.x).abs() > eps_u {
                    return None;
                }
            }
        }
        match v_seam {
            Some(p) => {
                let k = ((a.y - b.y) / p).round();
                if ((a.y - b.y) - k * p).abs() > eps_v {
                    return None;
                }
                crossed |= k != 0.0;
                shift.y = k * p;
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
    let inside: Vec<bool> = uv.iter().map(|p| region.contains(*p)).collect();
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
            if region.contains(mid) == inside_a {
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
