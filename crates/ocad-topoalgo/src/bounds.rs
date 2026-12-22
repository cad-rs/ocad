//! Conservative axis-aligned bounds of a B-rep body.
//!
//! The box is the union of all vertex positions, conservative bounds of every
//! non-degenerated edge curve over its parameter range, and a conservative
//! bound of every face's surface over the face domain. Curves use exact
//! extrema for lines, circles, ellipses, parabolas and hyperbolas, positive
//! weight control-point hulls for splines, recursive basis bounds expanded by
//! the offset distance for offset carriers, and basis recursion for trimmed
//! carriers. Surfaces use the face boundary edges for ruled/linear-in-v
//! carriers (planes and extrusions, cylinders and cones), analytic bounds for
//! spheres and tori, positive weight control-point hulls for splines,
//! boundary-box rotation for surfaces of revolution, and recursive basis
//! bounds expanded by the offset distance for offset surfaces.
//!
//! [`body_bounds`] is conservative and never relies on finite-only sampling.
//! [`body_bounds_tight`] computes tighter boxes: conic arcs use exact
//! extrema within their parameter windows, spline and free-form surfaces use
//! deterministic sampling with numerical coordinate refinement, and face
//! windows restrict conic surfaces analytically.

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_geom::BSplineCurve;
use ocad_math::deterministic;
use ocad_topo::{EdgeId, FaceId, VertexId};

/// A conservative axis-aligned bounding box in model units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BodyBounds {
    /// Lower corner.
    pub min: Point3<f64>,
    /// Upper corner.
    pub max: Point3<f64>,
}

impl BodyBounds {
    /// Whether all corner coordinates are finite and ordered.
    pub fn is_valid(&self) -> bool {
        self.min.x.is_finite()
            && self.min.y.is_finite()
            && self.min.z.is_finite()
            && self.max.x.is_finite()
            && self.max.y.is_finite()
            && self.max.z.is_finite()
            && self.min.x <= self.max.x
            && self.min.y <= self.max.y
            && self.min.z <= self.max.z
    }

    /// Box expanded by `margin` on every side.
    pub fn expanded(&self, margin: f64) -> Self {
        let margin = margin.abs();
        Self {
            min: self.min - Vector3::repeat(margin),
            max: self.max + Vector3::repeat(margin),
        }
    }

    /// Smallest box containing both boxes.
    pub fn union(&self, other: &Self) -> Self {
        Self {
            min: self.min.inf(&other.min),
            max: self.max.sup(&other.max),
        }
    }
}

/// Conservative axis-aligned bounds of `body`, or `None` when the body has no
/// bounded geometry or contains a carrier without a conservative bound.
pub fn body_bounds(body: &Body) -> Option<BodyBounds> {
    let topo = body.topo();
    let mut accumulator = Accumulator::default();
    for index in 0..topo.len_vertices() {
        let point = body.point(VertexId(index as u32)).ok()?;
        if !accumulator.include_point(point) {
            return None;
        }
    }
    let mut edge_bounds: Vec<Option<BodyBounds>> = vec![None; topo.len_edges()];
    for (index, slot) in edge_bounds.iter_mut().enumerate() {
        let edge = EdgeId(index as u32);
        let Ok(geometry) = body.edge(edge) else {
            continue;
        };
        if geometry.degenerated {
            continue;
        }
        let mut local = Accumulator::default();
        if !include_curve(&geometry.curve, geometry.range, 0, &mut local) {
            return None;
        }
        let Some(bounds) = local.bounds() else {
            continue;
        };
        *slot = Some(bounds);
        if !accumulator.include_bounds(bounds) {
            return None;
        }
    }
    for index in 0..topo.len_faces() {
        let face = FaceId(index as u32);
        let Ok(geometry) = body.face(face) else {
            continue;
        };
        let mut face_acc = Accumulator::default();
        if let Some(loops) = topo.face_loops(face) {
            for loop_ in loops {
                for use_ in &loop_.uses {
                    if let Some(Some(bounds)) = edge_bounds.get(use_.edge.0 as usize) {
                        if !face_acc.include_bounds(*bounds) {
                            return None;
                        }
                    }
                }
            }
        }
        let face_edges = face_acc.bounds();
        let surface_bounds = include_surface(&geometry.surface, face_edges, 0)?;
        if !accumulator.include_bounds(surface_bounds) {
            return None;
        }
    }
    accumulator.bounds()
}

/// Tighter axis-aligned bounds of `body`.
///
/// Conic edge arcs use exact extrema inside their parameter range, spline
/// curves use bracketed numerical extrema, sphere/cone/cylinder windows use
/// analytic boundary arcs and critical directions, and free-form surfaces use
/// deterministic sampling followed by numerical coordinate refinement. Faces
/// without a stored surface window still fall back to their carrier's full
/// conservative bound when no closed face-domain map exists.
pub fn body_bounds_tight(body: &Body) -> Option<BodyBounds> {
    let topo = body.topo();
    let mut accumulator = Accumulator::default();
    for index in 0..topo.len_vertices() {
        let point = body.point(VertexId(index as u32)).ok()?;
        if !accumulator.include_point(point) {
            return None;
        }
    }
    let mut edge_bounds: Vec<Option<BodyBounds>> = vec![None; topo.len_edges()];
    for (index, slot) in edge_bounds.iter_mut().enumerate() {
        let edge = EdgeId(index as u32);
        let Ok(geometry) = body.edge(edge) else {
            continue;
        };
        if geometry.degenerated {
            continue;
        }
        let mut local = Accumulator::default();
        if !include_curve_tight(&geometry.curve, geometry.range, 0, &mut local) {
            return None;
        }
        let Some(bounds) = local.bounds() else {
            continue;
        };
        *slot = Some(bounds);
        if !accumulator.include_bounds(bounds) {
            return None;
        }
    }
    for index in 0..topo.len_faces() {
        let face = FaceId(index as u32);
        let Ok(geometry) = body.face(face) else {
            continue;
        };
        let mut face_acc = Accumulator::default();
        if let Some(loops) = topo.face_loops(face) {
            for loop_ in loops {
                for use_ in &loop_.uses {
                    if let Some(Some(bounds)) = edge_bounds.get(use_.edge.0 as usize) {
                        if !face_acc.include_bounds(*bounds) {
                            return None;
                        }
                    }
                }
            }
        }
        let face_edges = face_acc.bounds();
        let surface_bounds = if let Some(window) = geometry.window {
            include_surface_window_tight(&geometry.surface, window, face_edges, 0)?
        } else {
            include_surface_tight(&geometry.surface, face_edges, 0)?
        };
        if !accumulator.include_bounds(surface_bounds) {
            return None;
        }
    }
    accumulator.bounds()
}

fn include_curve_tight(
    curve: &Curve3,
    range: (f64, f64),
    depth: usize,
    out: &mut Accumulator,
) -> bool {
    if depth > 16 || !range.0.is_finite() || !range.1.is_finite() {
        return false;
    }
    let (t0, t1) = if range.0 <= range.1 {
        (range.0, range.1)
    } else {
        (range.1, range.0)
    };
    match curve {
        Curve3::Line(line) => {
            out.include_point(line.point(t0)) && out.include_point(line.point(t1))
        }
        Curve3::Circle(circle) => include_param_circle(
            circle.center(),
            circle.x_dir() * circle.radius(),
            circle.y_dir() * circle.radius(),
            (t0, t1),
            out,
        ),
        Curve3::Ellipse(ellipse) => include_param_circle(
            ellipse.center(),
            ellipse.x_dir() * ellipse.major_radius(),
            ellipse.y_dir() * ellipse.minor_radius(),
            (t0, t1),
            out,
        ),
        Curve3::Parabola(parabola) => {
            let focal = parabola.focal();
            let x_dir = parabola.x_dir();
            let y_dir = parabola.y_dir();
            let mut candidates = vec![t0, t1];
            for axis in 0..3 {
                let x = x_dir[axis];
                let y = y_dir[axis];
                if x != 0.0 {
                    let u = -2.0 * focal * y / x;
                    if u.is_finite() && u >= t0 && u <= t1 {
                        candidates.push(u);
                    }
                }
            }
            for u in candidates {
                if !out.include_point(parabola.point(u)) {
                    return false;
                }
            }
            true
        }
        Curve3::Hyperbola(hyperbola) => {
            let a = hyperbola.major_radius();
            let b = hyperbola.minor_radius();
            let x_dir = hyperbola.x_dir();
            let y_dir = hyperbola.y_dir();
            let mut candidates = vec![t0, t1];
            for axis in 0..3 {
                let x = x_dir[axis];
                let y = y_dir[axis];
                if x != 0.0 && y != 0.0 {
                    let ratio = -(b * y) / (a * x);
                    if ratio.abs() < 1.0 {
                        let u = 0.5 * deterministic::log((1.0 + ratio) / (1.0 - ratio));
                        if u.is_finite() && u >= t0 && u <= t1 {
                            candidates.push(u);
                        }
                    }
                } else if x != 0.0 && y == 0.0 && t0 <= 0.0 && t1 >= 0.0 {
                    candidates.push(0.0);
                }
            }
            for u in candidates {
                if !out.include_point(hyperbola.point(u)) {
                    return false;
                }
            }
            true
        }
        Curve3::Spline(spline) => include_spline_tight(spline, t0, t1, out),
        Curve3::Trimmed(trimmed) => include_curve_tight(&trimmed.basis, (t0, t1), depth + 1, out),
        Curve3::Offset(offset) => {
            if !offset.distance.is_finite() {
                return false;
            }
            let mut inner = Accumulator::default();
            if !include_curve_tight(&offset.basis, (t0, t1), depth + 1, &mut inner) {
                return false;
            }
            let Some(bounds) = inner.bounds() else {
                return false;
            };
            out.include_bounds(bounds.expanded(offset.distance))
        }
    }
}

fn include_param_circle(
    center: Point3<f64>,
    x_axis: Vector3<f64>,
    y_axis: Vector3<f64>,
    range: (f64, f64),
    out: &mut Accumulator,
) -> bool {
    if !center.coords.iter().all(|value| value.is_finite())
        || !x_axis.iter().all(|value| value.is_finite())
        || !y_axis.iter().all(|value| value.is_finite())
    {
        return false;
    }
    let point_at =
        |t: f64| center + x_axis * deterministic::cos(t) + y_axis * deterministic::sin(t);
    if !out.include_point(point_at(range.0)) || !out.include_point(point_at(range.1)) {
        return false;
    }
    let (t0, t1) = range;
    let span = t1 - t0;
    for axis in 0..3 {
        let amplitude = x_axis[axis].hypot(y_axis[axis]);
        if amplitude <= 1e-15 {
            continue;
        }
        let phase = deterministic::atan2(y_axis[axis], x_axis[axis]);
        for angle in [phase, phase + std::f64::consts::PI] {
            let contains = span >= std::f64::consts::TAU
                || (angle - t0).rem_euclid(std::f64::consts::TAU) <= span + 1e-12;
            if contains {
                let nearest = if span >= std::f64::consts::TAU {
                    angle
                } else {
                    t0 + (angle - t0).rem_euclid(std::f64::consts::TAU)
                };
                if !out.include_point(point_at(nearest)) {
                    return false;
                }
            }
        }
    }
    true
}

fn include_spline_tight(spline: &BSplineCurve, t0: f64, t1: f64, out: &mut Accumulator) -> bool {
    let mut knots: Vec<f64> = spline
        .knots()
        .iter()
        .copied()
        .filter(|&knot| knot.is_finite() && knot > t0 && knot < t1)
        .collect();
    knots.sort_by(f64::total_cmp);
    knots.dedup_by(|a, b| (*a - *b).abs() <= f64::EPSILON * 16.0 * a.abs().max(1.0));
    let mut bounds = Vec::with_capacity(knots.len() + 2);
    bounds.push(t0);
    bounds.extend(knots);
    bounds.push(t1);
    let Ok(p0) = spline.point(t0) else {
        return false;
    };
    if !out.include_point(p0) {
        return false;
    }
    let per_span = (spline.degree().max(1) * 4).clamp(8, 32);
    for span in bounds.windows(2) {
        let (a, b) = (span[0], span[1]);
        if b <= a {
            continue;
        }
        let mut params = Vec::with_capacity(per_span + 1);
        for i in 0..=per_span {
            params.push(a + (b - a) * i as f64 / per_span as f64);
        }
        for &t in &params {
            let Ok(point) = spline.point(t) else {
                return false;
            };
            if !out.include_point(point) {
                return false;
            }
        }
        for axis in 0..3 {
            for pair in params.windows(2) {
                let (u, v) = (pair[0], pair[1]);
                let (Ok(du), Ok(dv)) = (spline.derivative(u), spline.derivative(v)) else {
                    return false;
                };
                let fa = du[axis];
                let fb = dv[axis];
                if !(fa.is_finite() && fb.is_finite()) {
                    return false;
                }
                if fa == 0.0 {
                    let Ok(point) = spline.point(u) else {
                        return false;
                    };
                    if !out.include_point(point) {
                        return false;
                    }
                }
                if (fa <= 0.0 && fb >= 0.0) || (fa >= 0.0 && fb <= 0.0) {
                    let (mut lo, mut hi, lo_negative) = (u, v, fa <= 0.0);
                    for _ in 0..64 {
                        let mid = 0.5 * (lo + hi);
                        if mid == lo || mid == hi {
                            break;
                        }
                        let Ok(dm) = spline.derivative(mid) else {
                            return false;
                        };
                        let fm = dm[axis];
                        if (fm <= 0.0) == lo_negative {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    let root = 0.5 * (lo + hi);
                    let Ok(point) = spline.point(root) else {
                        return false;
                    };
                    if !out.include_point(point) {
                        return false;
                    }
                }
            }
        }
    }
    true
}

fn include_surface_tight(
    surface: &Surface,
    face_edges: Option<BodyBounds>,
    depth: usize,
) -> Option<BodyBounds> {
    if depth > 16 {
        return None;
    }
    match surface {
        Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Extrusion(_) => {
            face_edges
        }
        Surface::Sphere(sphere) => {
            let center = sphere.center();
            let radius = sphere.radius();
            let mut out = Accumulator::default();
            if !(radius.is_finite()
                && radius >= 0.0
                && out.include_point(center - Vector3::repeat(radius))
                && out.include_point(center + Vector3::repeat(radius)))
            {
                return None;
            }
            out.bounds()
        }
        Surface::Torus(torus) => {
            let center = torus.center();
            let major = torus.major_radius();
            let minor = torus.minor_radius();
            let x_dir = torus.x_dir();
            let y_dir = torus.y_dir();
            let z_dir = torus.z_dir();
            if !(major.is_finite() && minor.is_finite() && major >= 0.0 && minor >= 0.0) {
                return None;
            }
            let mut out = Accumulator::default();
            for axis in 0..3 {
                let radial = (major + minor) * x_dir[axis].hypot(y_dir[axis]);
                let tube = minor * z_dir[axis].abs();
                let extent = radial + tube;
                if !out.include_coordinate(axis, center[axis] - extent)
                    || !out.include_coordinate(axis, center[axis] + extent)
                {
                    return None;
                }
            }
            out.bounds()
        }
        Surface::Spline(spline) => {
            let ((u0, u1), (v0, v1)) = spline.domain();
            include_surface_numerical(surface, u0, u1, v0, v1, &mut Accumulator::default())
        }
        Surface::Revolution(revolution) => {
            let mut out = Accumulator::default();
            if let Some(edges) = face_edges {
                let rotated = rotate_bounds_about_axis(&edges, revolution.origin, revolution.dir);
                if !out.include_bounds(rotated) {
                    return None;
                }
            }
            let (v0, v1) = revolution.basis.domain();
            if v0.is_finite() && v1.is_finite() {
                let mut local = Accumulator::default();
                if include_curve_tight(&revolution.basis, (v0, v1), depth + 1, &mut local)
                    && let Some(basis_bounds) = local.bounds()
                {
                    let rotated =
                        rotate_bounds_about_axis(&basis_bounds, revolution.origin, revolution.dir);
                    if !out.include_bounds(rotated) {
                        return None;
                    }
                }
            }
            out.bounds()
        }
        Surface::Offset(offset) => {
            if !offset.distance.is_finite() {
                return None;
            }
            let edges = face_edges?;
            let proxy = edges.expanded(offset.distance);
            let basis = include_surface_tight(&offset.basis, Some(proxy), depth + 1)?;
            Some(basis.expanded(offset.distance))
        }
    }
}

fn include_surface_window_tight(
    surface: &Surface,
    window: (f64, f64, f64, f64),
    face_edges: Option<BodyBounds>,
    depth: usize,
) -> Option<BodyBounds> {
    let (u0, u1, v0, v1) = window;
    if !u0.is_finite() || !u1.is_finite() || !v0.is_finite() || !v1.is_finite() {
        return include_surface_tight(surface, face_edges, depth);
    }
    let (u0, u1) = if u0 <= u1 { (u0, u1) } else { (u1, u0) };
    let (v0, v1) = if v0 <= v1 { (v0, v1) } else { (v1, v0) };
    let mut out = Accumulator::default();
    match surface {
        Surface::Plane(plane) => {
            for u in [u0, u1] {
                for v in [v0, v1] {
                    if !out.include_point(plane.point(u, v)) {
                        return None;
                    }
                }
            }
            Some(out.bounds()?)
        }
        Surface::Cylinder(cylinder) => {
            let origin = cylinder.origin();
            let radius = cylinder.radius();
            let x_dir = cylinder.x_dir();
            let y_dir = cylinder.y_dir();
            let axis = cylinder.axis();
            let mut ring = Accumulator::default();
            if !include_param_circle(origin, x_dir * radius, y_dir * radius, (u0, u1), &mut ring) {
                return None;
            }
            let ring = ring.bounds()?;
            for axis_index in 0..3 {
                let v_min = (v0 * axis[axis_index]).min(v1 * axis[axis_index]);
                let v_max = (v0 * axis[axis_index]).max(v1 * axis[axis_index]);
                if !out.include_coordinate(axis_index, ring.min[axis_index] + v_min)
                    || !out.include_coordinate(axis_index, ring.max[axis_index] + v_max)
                {
                    return None;
                }
            }
            out.bounds()
        }
        Surface::Cone(cone) => {
            let apex = cone.apex();
            let axis = cone.axis();
            let x_dir = cone.x_dir();
            let y_dir = cone.y_dir();
            let slope = deterministic::tan(cone.semi_angle());
            let corner = |u: f64, v: f64| {
                apex + v * axis
                    + v * slope * (deterministic::cos(u) * x_dir + deterministic::sin(u) * y_dir)
            };
            for u in [u0, u1] {
                for v in [v0, v1] {
                    if !out.include_point(corner(u, v)) {
                        return None;
                    }
                }
            }
            for v in [v0, v1] {
                let r = v * slope;
                if !include_param_circle(apex + v * axis, r * x_dir, r * y_dir, (u0, u1), &mut out)
                {
                    return None;
                }
            }
            out.bounds()
        }
        Surface::Sphere(sphere) => {
            let center = sphere.center();
            let radius = sphere.radius();
            let x_dir = sphere.x_dir();
            let y_dir = sphere.y_dir();
            let z_dir = sphere.z_dir();
            for v in [v0, v1] {
                let rv = radius * deterministic::cos(v);
                let shift = z_dir * (radius * deterministic::sin(v));
                if !include_param_circle(center + shift, x_dir * rv, y_dir * rv, (u0, u1), &mut out)
                {
                    return None;
                }
            }
            for u in [u0, u1] {
                let radial = deterministic::cos(u) * x_dir + deterministic::sin(u) * y_dir;
                if !include_param_circle(
                    center,
                    radial * radius,
                    z_dir * radius,
                    (v0, v1),
                    &mut out,
                ) {
                    return None;
                }
            }
            for axis in 0..3 {
                let mut target = Vector3::zeros();
                target[axis] = 1.0;
                for sign in [1.0, -1.0] {
                    let local = target * sign;
                    let dx = local.dot(&x_dir);
                    let dy = local.dot(&y_dir);
                    let dz = local.dot(&z_dir);
                    let v = deterministic::asin(dz.clamp(-1.0, 1.0));
                    let v_alt = std::f64::consts::PI - v;
                    let vertical = if v >= v0 - 1e-12 && v <= v1 + 1e-12 {
                        Some(v)
                    } else if v_alt >= v0 - 1e-12 && v_alt <= v1 + 1e-12 {
                        Some(v_alt)
                    } else {
                        None
                    };
                    if vertical.is_some() {
                        let radial = (dx * dx + dy * dy).sqrt();
                        let u_ok = radial <= 1e-12 || {
                            let u = deterministic::atan2(dy, dx);
                            (u - u0).rem_euclid(std::f64::consts::TAU) <= (u1 - u0) + 1e-12
                        };
                        if u_ok {
                            let point = center + local * radius;
                            if !out.include_point(point) {
                                return None;
                            }
                        }
                    }
                }
            }
            Some(out.bounds()?)
        }
        Surface::Extrusion(extrusion) => {
            let (basis_u0, basis_u1) = extrusion.u_domain();
            let (bu0, bu1) = (basis_u0.max(u0), basis_u1.min(u1));
            if bu0 > bu1 {
                return None;
            }
            let mut local = Accumulator::default();
            if !include_curve_tight(&extrusion.basis, (bu0, bu1), depth + 1, &mut local) {
                return None;
            }
            let bounds = local.bounds()?;
            let dir = extrusion.dir;
            for axis in 0..3 {
                let v_min = (v0 * dir[axis]).min(v1 * dir[axis]);
                let v_max = (v0 * dir[axis]).max(v1 * dir[axis]);
                if !out.include_coordinate(axis, bounds.min[axis] + v_min)
                    || !out.include_coordinate(axis, bounds.max[axis] + v_max)
                {
                    return None;
                }
            }
            out.bounds()
        }
        Surface::Spline(_) | Surface::Torus(_) | Surface::Revolution(_) | Surface::Offset(_) => {
            include_surface_numerical(surface, u0, u1, v0, v1, &mut out)
        }
    }
}

fn include_surface_numerical(
    surface: &Surface,
    u0: f64,
    u1: f64,
    v0: f64,
    v1: f64,
    out: &mut Accumulator,
) -> Option<BodyBounds> {
    if !u0.is_finite() || !u1.is_finite() || !v0.is_finite() || !v1.is_finite() {
        return None;
    }
    let (u0, u1) = if u0 <= u1 { (u0, u1) } else { (u1, u0) };
    let (v0, v1) = if v0 <= v1 { (v0, v1) } else { (v1, v0) };
    const SAMPLES: usize = 11;
    let mut min_values = [f64::INFINITY; 3];
    let mut max_values = [f64::NEG_INFINITY; 3];
    let mut min_at = [(0usize, 0usize); 3];
    let mut max_at = [(0usize, 0usize); 3];
    let mut grid = [[Point3::origin(); SAMPLES]; SAMPLES];
    for (i, row) in grid.iter_mut().enumerate() {
        let u = if SAMPLES == 1 {
            u0
        } else {
            u0 + (u1 - u0) * i as f64 / (SAMPLES - 1) as f64
        };
        for (j, slot) in row.iter_mut().enumerate() {
            let v = if SAMPLES == 1 {
                v0
            } else {
                v0 + (v1 - v0) * j as f64 / (SAMPLES - 1) as f64
            };
            let point = surface.point(u, v).ok()?;
            *slot = point;
            for axis in 0..3 {
                let value = point[axis];
                if value < min_values[axis] {
                    min_values[axis] = value;
                    min_at[axis] = (i, j);
                }
                if value > max_values[axis] {
                    max_values[axis] = value;
                    max_at[axis] = (i, j);
                }
            }
        }
    }
    let du = (u1 - u0) / (SAMPLES - 1) as f64;
    let dv = (v1 - v0) / (SAMPLES - 1) as f64;
    for axis in 0..3 {
        for (cell, maximize) in [(min_at[axis], false), (max_at[axis], true)] {
            let (i, j) = cell;
            let cell_u0 = u0 + (i.saturating_sub(1) as f64) * du;
            let cell_u1 = (u0 + (i + 1).min(SAMPLES - 1) as f64 * du).max(cell_u0);
            let cell_v0 = v0 + (j.saturating_sub(1) as f64) * dv;
            let cell_v1 = (v0 + (j + 1).min(SAMPLES - 1) as f64 * dv).max(cell_v0);
            let mut u = u0 + i as f64 * du;
            let mut v = v0 + j as f64 * dv;
            let mut best = grid[i][j][axis];
            let mut step_u = (cell_u1 - cell_u0).abs() * 0.5;
            let mut step_v = (cell_v1 - cell_v0).abs() * 0.5;
            if step_u <= 0.0 || !step_u.is_finite() {
                step_u = (u1 - u0).abs() * 0.5;
            }
            if step_v <= 0.0 || !step_v.is_finite() {
                step_v = (v1 - v0).abs() * 0.5;
            }
            for _ in 0..24 {
                let mut improved = false;
                for (candidate_u, candidate_v) in [
                    (u + step_u, v),
                    (u - step_u, v),
                    (u, v + step_v),
                    (u, v - step_v),
                ] {
                    let cu = candidate_u.clamp(cell_u0, cell_u1);
                    let cv = candidate_v.clamp(cell_v0, cell_v1);
                    let Ok(point) = surface.point(cu, cv) else {
                        continue;
                    };
                    let value = point[axis];
                    if (maximize && value > best) || (!maximize && value < best) {
                        best = value;
                        u = cu;
                        v = cv;
                        improved = true;
                    }
                }
                if !improved {
                    step_u *= 0.5;
                    step_v *= 0.5;
                    if step_u < 1e-12 * (u1 - u0).abs().max(1.0)
                        && step_v < 1e-12 * (v1 - v0).abs().max(1.0)
                    {
                        break;
                    }
                }
            }
            let point = grid[i][j];
            if !out.include_point(point) {
                return None;
            }
            if let Ok(refined) = surface.point(u, v) {
                if !out.include_point(refined) {
                    return None;
                }
            }
        }
    }
    out.bounds()
}

#[derive(Debug, Clone, Copy)]
struct Accumulator {
    min: Point3<f64>,
    max: Point3<f64>,
    any: bool,
}

impl Default for Accumulator {
    fn default() -> Self {
        Self {
            min: Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
            max: Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
            any: false,
        }
    }
}

impl Accumulator {
    fn include_point(&mut self, point: Point3<f64>) -> bool {
        if !point.x.is_finite() || !point.y.is_finite() || !point.z.is_finite() {
            return false;
        }
        self.min = self.min.inf(&point);
        self.max = self.max.sup(&point);
        self.any = true;
        true
    }

    fn include_coordinate(&mut self, axis: usize, value: f64) -> bool {
        if !value.is_finite() {
            return false;
        }
        match axis {
            0 => {
                self.min.x = self.min.x.min(value);
                self.max.x = self.max.x.max(value);
            }
            1 => {
                self.min.y = self.min.y.min(value);
                self.max.y = self.max.y.max(value);
            }
            _ => {
                self.min.z = self.min.z.min(value);
                self.max.z = self.max.z.max(value);
            }
        }
        self.any = true;
        true
    }

    fn include_bounds(&mut self, bounds: BodyBounds) -> bool {
        if !bounds.is_valid() {
            return false;
        }
        self.min = self.min.inf(&bounds.min);
        self.max = self.max.sup(&bounds.max);
        self.any = true;
        true
    }

    fn bounds(&self) -> Option<BodyBounds> {
        self.any.then_some(BodyBounds {
            min: self.min,
            max: self.max,
        })
    }
}

fn include_curve(curve: &Curve3, range: (f64, f64), depth: usize, out: &mut Accumulator) -> bool {
    if depth > 16 || !range.0.is_finite() || !range.1.is_finite() {
        return false;
    }
    let (t0, t1) = if range.0 <= range.1 {
        (range.0, range.1)
    } else {
        (range.1, range.0)
    };
    match curve {
        Curve3::Line(line) => {
            out.include_point(line.point(t0)) && out.include_point(line.point(t1))
        }
        Curve3::Circle(circle) => include_conic_frame(
            circle.center(),
            circle.x_dir(),
            circle.y_dir(),
            circle.radius(),
            circle.radius(),
            out,
        ),
        Curve3::Ellipse(ellipse) => include_conic_frame(
            ellipse.center(),
            ellipse.x_dir(),
            ellipse.y_dir(),
            ellipse.major_radius(),
            ellipse.minor_radius(),
            out,
        ),
        Curve3::Parabola(parabola) => {
            let focal = parabola.focal();
            let x_dir = parabola.x_dir();
            let y_dir = parabola.y_dir();
            let mut candidates = vec![t0, t1];
            for axis in 0..3 {
                let x = x_dir[axis];
                let y = y_dir[axis];
                if x != 0.0 {
                    let u = -2.0 * focal * y / x;
                    if u.is_finite() && u >= t0 && u <= t1 {
                        candidates.push(u);
                    }
                }
            }
            for u in candidates {
                if !out.include_point(parabola.point(u)) {
                    return false;
                }
            }
            true
        }
        Curve3::Hyperbola(hyperbola) => {
            let a = hyperbola.major_radius();
            let b = hyperbola.minor_radius();
            let x_dir = hyperbola.x_dir();
            let y_dir = hyperbola.y_dir();
            let mut candidates = vec![t0, t1];
            for axis in 0..3 {
                let x = x_dir[axis];
                let y = y_dir[axis];
                if x != 0.0 && y != 0.0 {
                    let ratio = -(b * y) / (a * x);
                    if ratio.abs() < 1.0 {
                        let u = 0.5 * deterministic::log((1.0 + ratio) / (1.0 - ratio));
                        if u.is_finite() && u >= t0 && u <= t1 {
                            candidates.push(u);
                        }
                    }
                } else if x != 0.0 && y == 0.0 && t0 <= 0.0 && t1 >= 0.0 {
                    candidates.push(0.0);
                }
            }
            for u in candidates {
                if !out.include_point(hyperbola.point(u)) {
                    return false;
                }
            }
            true
        }
        Curve3::Spline(spline) => {
            for control in spline.controls() {
                if !control.w.is_finite() || control.w <= 0.0 {
                    return false;
                }
                if !out.include_point(Point3::new(control.x, control.y, control.z)) {
                    return false;
                }
            }
            true
        }
        Curve3::Trimmed(trimmed) => include_curve(&trimmed.basis, range, depth + 1, out),
        Curve3::Offset(offset) => {
            if !offset.distance.is_finite() {
                return false;
            }
            let mut inner = Accumulator::default();
            if !include_curve(&offset.basis, range, depth + 1, &mut inner) {
                return false;
            }
            let Some(bounds) = inner.bounds() else {
                return false;
            };
            out.include_bounds(bounds.expanded(offset.distance))
        }
    }
}

fn include_conic_frame(
    center: Point3<f64>,
    x_dir: Vector3<f64>,
    y_dir: Vector3<f64>,
    a: f64,
    b: f64,
    out: &mut Accumulator,
) -> bool {
    if !center.coords.iter().all(|v| v.is_finite())
        || !x_dir.iter().all(|v| v.is_finite())
        || !y_dir.iter().all(|v| v.is_finite())
        || !a.is_finite()
        || !b.is_finite()
    {
        return false;
    }
    for axis in 0..3 {
        let extent = (a * x_dir[axis]).hypot(b * y_dir[axis]).abs();
        if !out.include_coordinate(axis, center[axis] - extent)
            || !out.include_coordinate(axis, center[axis] + extent)
        {
            return false;
        }
    }
    true
}

fn include_surface(
    surface: &Surface,
    face_edges: Option<BodyBounds>,
    depth: usize,
) -> Option<BodyBounds> {
    if depth > 16 {
        return None;
    }
    match surface {
        Surface::Plane(_) | Surface::Extrusion(_) | Surface::Cylinder(_) | Surface::Cone(_) => {
            face_edges
        }
        Surface::Sphere(sphere) => {
            let center = sphere.center();
            let radius = sphere.radius();
            let mut out = Accumulator::default();
            if !(radius.is_finite()
                && radius >= 0.0
                && out.include_point(center - Vector3::repeat(radius))
                && out.include_point(center + Vector3::repeat(radius)))
            {
                return None;
            }
            out.bounds()
        }
        Surface::Torus(torus) => {
            let center = torus.center();
            let major = torus.major_radius();
            let minor = torus.minor_radius();
            let x_dir = torus.x_dir();
            let y_dir = torus.y_dir();
            let z_dir = torus.z_dir();
            if !(major.is_finite() && minor.is_finite() && major >= 0.0 && minor >= 0.0) {
                return None;
            }
            let mut out = Accumulator::default();
            for axis in 0..3 {
                let radial = (major + minor) * x_dir[axis].hypot(y_dir[axis]);
                let tube = minor * z_dir[axis].abs();
                let extent = radial + tube;
                if !out.include_coordinate(axis, center[axis] - extent)
                    || !out.include_coordinate(axis, center[axis] + extent)
                {
                    return None;
                }
            }
            out.bounds()
        }
        Surface::Spline(spline) => {
            let mut out = Accumulator::default();
            for control in spline.controls() {
                if !control.w.is_finite() || control.w <= 0.0 {
                    return None;
                }
                if !out.include_point(Point3::new(control.x, control.y, control.z)) {
                    return None;
                }
            }
            out.bounds()
        }
        Surface::Revolution(revolution) => {
            let mut out = Accumulator::default();
            if let Some(edges) = face_edges {
                let rotated = rotate_bounds_about_axis(&edges, revolution.origin, revolution.dir);
                if !out.include_bounds(rotated) {
                    return None;
                }
            }
            let (v0, v1) = revolution.basis.domain();
            if v0.is_finite() && v1.is_finite() {
                let mut local = Accumulator::default();
                if include_curve(&revolution.basis, (v0, v1), depth + 1, &mut local)
                    && let Some(basis_bounds) = local.bounds()
                {
                    let rotated =
                        rotate_bounds_about_axis(&basis_bounds, revolution.origin, revolution.dir);
                    if !out.include_bounds(rotated) {
                        return None;
                    }
                }
            }
            out.bounds()
        }
        Surface::Offset(offset) => {
            if !offset.distance.is_finite() {
                return None;
            }
            let edges = face_edges?;
            let proxy = edges.expanded(offset.distance);
            let basis = include_surface(&offset.basis, Some(proxy), depth + 1)?;
            Some(basis.expanded(offset.distance))
        }
    }
}

fn rotate_bounds_about_axis(
    bounds: &BodyBounds,
    origin: Point3<f64>,
    dir: Vector3<f64>,
) -> BodyBounds {
    let mut axial_min = f64::INFINITY;
    let mut axial_max = f64::NEG_INFINITY;
    let mut radial_max = 0.0f64;
    for x in [bounds.min.x, bounds.max.x] {
        for y in [bounds.min.y, bounds.max.y] {
            for z in [bounds.min.z, bounds.max.z] {
                let rel = Point3::new(x, y, z) - origin;
                let axial = rel.dot(&dir);
                axial_min = axial_min.min(axial);
                axial_max = axial_max.max(axial);
                let radial = (rel - dir * axial).norm();
                radial_max = radial_max.max(radial);
            }
        }
    }
    let mut out = Accumulator::default();
    for axis in 0..3 {
        let dir_axis = dir[axis];
        let a = origin[axis] + axial_min * dir_axis;
        let b = origin[axis] + axial_max * dir_axis;
        let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
        let spread = radial_max * (1.0 - dir_axis * dir_axis).max(0.0).sqrt();
        let _ = out.include_coordinate(axis, lo - spread);
        let _ = out.include_coordinate(axis, hi + spread);
    }
    out.bounds().unwrap_or(BodyBounds {
        min: origin,
        max: origin,
    })
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::Matrix3;
    use ocad_build::prim::{box_solid, cone_solid, cylinder_solid, sphere_solid, torus_solid};
    use ocad_build::{nurbs_convert_body, transformed_body};
    use ocad_math::{Rigid3, Tolerances};

    fn assert_bounds(got: BodyBounds, min: [f64; 3], max: [f64; 3], tol: f64) {
        for axis in 0..3 {
            assert!(
                (got.min[axis] - min[axis]).abs() <= tol,
                "min[{axis}] {} vs {}",
                got.min[axis],
                min[axis]
            );
            assert!(
                (got.max[axis] - max[axis]).abs() <= tol,
                "max[{axis}] {} vs {}",
                got.max[axis],
                max[axis]
            );
        }
    }

    #[test]
    fn primitive_bounds_are_exact() {
        let block = box_solid([1.0, 2.0, 3.0], 2.0, 3.0, 4.0).unwrap();
        assert_bounds(
            body_bounds(&block).unwrap(),
            [1.0, 2.0, 3.0],
            [3.0, 5.0, 7.0],
            1e-12,
        );
        let cylinder = cylinder_solid(2.0, 5.0).unwrap();
        assert_bounds(
            body_bounds(&cylinder).unwrap(),
            [-2.0, -2.0, 0.0],
            [2.0, 2.0, 5.0],
            1e-12,
        );
        let cone = cone_solid(3.0, 1.0, 4.0).unwrap();
        assert_bounds(
            body_bounds(&cone).unwrap(),
            [-3.0, -3.0, 0.0],
            [3.0, 3.0, 4.0],
            1e-12,
        );
        let apex = cone_solid(2.0, 0.0, 3.0).unwrap();
        assert_bounds(
            body_bounds(&apex).unwrap(),
            [-2.0, -2.0, 0.0],
            [2.0, 2.0, 3.0],
            1e-12,
        );
        let sphere = sphere_solid(2.5).unwrap();
        assert_bounds(
            body_bounds(&sphere).unwrap(),
            [-2.5, -2.5, -2.5],
            [2.5, 2.5, 2.5],
            1e-12,
        );
        let torus = torus_solid(4.0, 1.0).unwrap();
        assert_bounds(
            body_bounds(&torus).unwrap(),
            [-5.0, -5.0, -1.0],
            [5.0, 5.0, 1.0],
            1e-12,
        );
    }

    #[test]
    fn rigid_transform_moves_the_bounds() {
        let block = box_solid([0.0, 0.0, 0.0], 2.0, 1.0, 0.5).unwrap();
        let quarter = Matrix3::new(0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0);
        let transform = Rigid3::new(quarter, Vector3::new(10.0, 2.0, 1.0));
        let moved = transformed_body(&block, &transform);
        assert_bounds(
            body_bounds(&moved).unwrap(),
            [9.0, 2.0, 1.0],
            [10.0, 4.0, 1.5],
            1e-12,
        );
    }

    #[test]
    fn spline_conversion_bounds_contain_the_original() {
        let block = box_solid([-1.0, 2.0, 0.5], 3.0, 2.0, 4.0).unwrap();
        let original = body_bounds(&block).unwrap();
        let converted = nurbs_convert_body(&block, &Tolerances::spike()).unwrap();
        let converted = body_bounds(&converted).unwrap();
        assert!(converted.is_valid());
        for axis in 0..3 {
            assert!(converted.min[axis] <= original.min[axis] + 1e-12);
            assert!(converted.max[axis] >= original.max[axis] - 1e-12);
        }
    }

    #[test]
    fn empty_body_has_no_bounds() {
        assert!(body_bounds(&Body::new()).is_none());
        assert!(body_bounds_tight(&Body::new()).is_none());
    }

    #[test]
    fn tight_primitive_bounds_remain_exact() {
        let block = box_solid([1.0, 2.0, 3.0], 2.0, 3.0, 4.0).unwrap();
        assert_bounds(
            body_bounds_tight(&block).unwrap(),
            [1.0, 2.0, 3.0],
            [3.0, 5.0, 7.0],
            1e-12,
        );
        let cylinder = cylinder_solid(2.0, 5.0).unwrap();
        assert_bounds(
            body_bounds_tight(&cylinder).unwrap(),
            [-2.0, -2.0, 0.0],
            [2.0, 2.0, 5.0],
            1e-12,
        );
        let cone = cone_solid(3.0, 1.0, 4.0).unwrap();
        assert_bounds(
            body_bounds_tight(&cone).unwrap(),
            [-3.0, -3.0, 0.0],
            [3.0, 3.0, 4.0],
            1e-12,
        );
        let sphere = sphere_solid(2.5).unwrap();
        assert_bounds(
            body_bounds_tight(&sphere).unwrap(),
            [-2.5, -2.5, -2.5],
            [2.5, 2.5, 2.5],
            1e-12,
        );
        let torus = torus_solid(4.0, 1.0).unwrap();
        assert_bounds(
            body_bounds_tight(&torus).unwrap(),
            [-5.0, -5.0, -1.0],
            [5.0, 5.0, 1.0],
            1e-12,
        );
    }

    #[test]
    fn tight_conic_arc_bounds_use_the_parameter_range() {
        let circle = Curve3::Circle(
            ocad_geom::Circle3::try_new(
                Point3::origin(),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                2.0,
            )
            .unwrap(),
        );
        let mut acc = Accumulator::default();
        assert!(include_curve_tight(
            &circle,
            (0.0, std::f64::consts::FRAC_PI_2),
            0,
            &mut acc,
        ));
        assert_bounds(
            acc.bounds().unwrap(),
            [0.0, 0.0, 0.0],
            [2.0, 2.0, 0.0],
            1e-12,
        );

        let mut acc = Accumulator::default();
        assert!(include_curve_tight(&circle, (-0.25, 0.25), 0, &mut acc));
        let bounds = acc.bounds().unwrap();
        assert!(bounds.min.x > 1.9 && bounds.max.x <= 2.0 + 1e-12);
        assert!(bounds.min.y < -0.4 && bounds.max.y > 0.4);
        assert!(bounds.min.x >= 1.9, "arc endpoint should cap x reach");
    }

    #[test]
    fn tight_sphere_and_cylinder_windows_use_boundary_arcs() {
        let sphere = Surface::Sphere(
            ocad_geom::Sphere::try_new(
                Point3::origin(),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                2.0,
            )
            .unwrap(),
        );
        let bounds = include_surface_window_tight(
            &sphere,
            (
                0.0,
                std::f64::consts::FRAC_PI_2,
                0.0,
                std::f64::consts::FRAC_PI_2,
            ),
            None,
            0,
        )
        .unwrap();
        assert_bounds(bounds, [0.0, 0.0, 0.0], [2.0, 2.0, 2.0], 1e-10);

        let cylinder = Surface::Cylinder(
            ocad_geom::Cylinder::try_new(
                Point3::origin(),
                Vector3::new(0.0, 0.0, 1.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                2.0,
            )
            .unwrap(),
        );
        let bounds = include_surface_window_tight(
            &cylinder,
            (0.0, std::f64::consts::FRAC_PI_2, 1.0, 3.0),
            None,
            0,
        )
        .unwrap();
        assert_bounds(bounds, [0.0, 0.0, 1.0], [2.0, 2.0, 3.0], 1e-10);
    }

    #[test]
    fn tight_spline_curve_solves_coordinate_extrema() {
        let spline = BSplineCurve::try_new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![
                nalgebra::Vector4::new(0.0, 0.0, 0.0, 1.0),
                nalgebra::Vector4::new(1.0, 2.0, 0.0, 1.0),
                nalgebra::Vector4::new(2.0, 0.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        let mut acc = Accumulator::default();
        assert!(include_curve_tight(
            &Curve3::Spline(spline),
            (0.0, 1.0),
            0,
            &mut acc
        ));
        let bounds = acc.bounds().unwrap();
        assert_bounds(bounds, [0.0, 0.0, 0.0], [2.0, 1.0, 0.0], 1e-7);
    }
}
