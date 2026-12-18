//! Lower-dimensional Boolean operations over edge and wire bodies.
//!
//! The reference BOP pipeline splits every source edge at its contacts with
//! the other operand and keeps the split pieces by their classification
//! against it. This module carries that shape for the 1D slice: curve
//! contacts (isolated crossings, tangencies and coincident intervals) split
//! the operands; point classification against solids and face-domain
//! membership against sheets decide which pieces a common or cut keeps.
//! The provenance and the recorded divergences live in docs/tech-selection.md.

use nalgebra::Point3;

use ocad_brep::{Body, Curve3, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::Circle3;
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, FaceId, SolidId, VertexId};
use ocad_topoalgo::{
    DomainSide, PointClass, classify_point, point_in_domain, surface_to_uv, swept_surface_distance,
};

use crate::boolean::{BoolError, BoolOp};

/// Contact tolerance for curve-curve and curve-surface contacts: the
/// reference's linear confusion scale.
const CONTACT: f64 = 1.0e-6;
/// Boundary-proximity tolerance for membership classification.
const ON_TOL: f64 = 1.0e-8;
/// Coincident-interval threshold: curves whose points stay this close over
/// an interval ride each other.
const OVERLAP: f64 = 1.0e-6;
/// Minimum real span for a sampled run to count as a shared interval rather
/// than a near-crossing sample.
const MIN_OVERLAP: f64 = 1.0e-4;
/// Output vertex weld tolerance.
const WELD: f64 = 1.0e-5;
/// Fragments shorter than this are degenerate split residue.
const MIN_PIECE: f64 = 1.0e-6;

#[derive(Clone)]
struct EdgeCurve {
    curve: Curve3,
    range: (f64, f64),
    tolerance: f64,
}

impl EdgeCurve {
    fn point(&self, t: f64) -> Option<Point3<f64>> {
        self.curve.point(t).ok()
    }
}

fn one_dim(body: &Body) -> bool {
    let topo = body.topo();
    topo.len_faces() == 0
        && topo.len_shells() == 0
        && topo.len_solids() == 0
        && topo.len_edges() > 0
}

fn body_edges(body: &Body) -> Vec<(usize, EdgeCurve)> {
    let topo = body.topo();
    let mut out = Vec::new();
    for k in 0..topo.len_edges() as u32 {
        let edge = EdgeId(k);
        let Ok(geometry) = body.edge(edge) else {
            continue;
        };
        if geometry.degenerated {
            continue;
        }
        let (mut lo, mut hi) = geometry.range;
        if hi < lo {
            std::mem::swap(&mut lo, &mut hi);
        }
        if matches!(
            geometry.curve,
            Curve3::Spline(_) | Curve3::Trimmed(_) | Curve3::Offset(_)
        ) {
            let (d0, d1) = geometry.curve.domain();
            if d0.is_finite() && d1.is_finite() {
                lo = lo.max(d0);
                hi = hi.min(d1);
            }
        }
        if hi <= lo {
            continue;
        }
        if curve_length(&geometry.curve, (lo, hi)) <= MIN_PIECE {
            continue;
        }
        out.push((
            k as usize,
            EdgeCurve {
                curve: geometry.curve.clone(),
                range: (lo, hi),
                tolerance: geometry.tolerance,
            },
        ));
    }
    out
}

fn curve_length(curve: &Curve3, range: (f64, f64)) -> f64 {
    match curve {
        Curve3::Line(_) => (range.1 - range.0).abs(),
        Curve3::Circle(c) => c.radius() * (range.1 - range.0).abs(),
        _ => {
            let n = 8usize;
            let mut total = 0.0;
            let mut prev = curve.point(range.0).ok();
            for i in 1..=n {
                let t = range.0 + (range.1 - range.0) * i as f64 / n as f64;
                let p = curve.point(t).ok();
                if let (Some(a), Some(b)) = (prev, p) {
                    total += (b - a).norm();
                }
                prev = p;
            }
            total
        }
    }
}

/// Exact or bounded closest point on one carrier.
fn closest_on_curve(curve: &Curve3, range: (f64, f64), p: Point3<f64>) -> Option<(f64, f64)> {
    let (lo, hi) = range;
    match curve {
        Curve3::Line(line) => {
            let d = line.derivative();
            let dd = d.norm_squared();
            if dd <= 1.0e-30 {
                return None;
            }
            let t = ((p - line.origin()).dot(&d) / dd).clamp(lo, hi);
            Some((t, (line.point(t) - p).norm()))
        }
        Curve3::Circle(circle) => closest_on_circle(circle, range, p),
        _ => ocad_geom::project::curve_closest_point(curve, range, p).ok(),
    }
}

fn closest_on_circle(circle: &Circle3, range: (f64, f64), p: Point3<f64>) -> Option<(f64, f64)> {
    let (lo, hi) = range;
    let w = p - circle.center();
    let base = w.dot(&circle.y_dir()).atan2(w.dot(&circle.x_dir()));
    let mut best: Option<(f64, f64)> = None;
    let mut consider = |t: f64| {
        let t = t.clamp(lo, hi);
        let d = (circle.point(t) - p).norm();
        if best.is_none_or(|(_, bd)| d < bd) {
            best = Some((t, d));
        }
    };
    for k in -4..=4 {
        consider(base + k as f64 * std::f64::consts::TAU);
    }
    consider(lo);
    consider(hi);
    best
}

fn circle_param_into_range(
    circle: &Circle3,
    angle: f64,
    range: (f64, f64),
    eps: f64,
) -> Option<f64> {
    let (lo, hi) = range;
    let tau = std::f64::consts::TAU;
    let _ = circle;
    for k in -4..=4 {
        let candidate = angle + k as f64 * tau;
        if candidate >= lo - eps && candidate <= hi + eps {
            return Some(candidate.clamp(lo, hi));
        }
    }
    None
}

fn analytic_carrier<'a>(curve: &'a Curve3) -> Option<ocad_geomalgo::LineOrCircle<'a>> {
    match curve {
        Curve3::Line(line) => Some(ocad_geomalgo::LineOrCircle::Line(line)),
        Curve3::Circle(circle) => Some(ocad_geomalgo::LineOrCircle::Circle(circle)),
        _ => None,
    }
}

fn map_hit_param(curve: &Curve3, raw: f64, range: (f64, f64), eps: f64) -> Option<f64> {
    match curve {
        Curve3::Line(_) => {
            if raw >= range.0 - eps && raw <= range.1 + eps {
                Some(raw.clamp(range.0, range.1))
            } else {
                None
            }
        }
        Curve3::Circle(circle) => circle_param_into_range(circle, raw, range, eps),
        _ => Some(raw.clamp(range.0, range.1)),
    }
}

#[derive(Default)]
struct PairSplits {
    a: Vec<f64>,
    b: Vec<f64>,
}

/// Contact parameters between two edge carriers: exact closed forms for the
/// analytic line/circle pairs first, the sampled projection tier for every
/// other carrier pair and for coincident intervals.
fn pair_splits(a: &EdgeCurve, b: &EdgeCurve, angular: f64) -> PairSplits {
    let mut out = PairSplits::default();
    if let (Some(ca), Some(cb)) = (analytic_carrier(&a.curve), analytic_carrier(&b.curve)) {
        let tolerance = Tolerances {
            linear: CONTACT,
            angular,
        };
        let hit = ocad_geomalgo::curve_curve(&ca, &cb, &tolerance);
        match hit {
            ocad_geomalgo::CurveCurveHit::Point(p) => {
                add_analytic_hit(&mut out, a, b, p.t_a, p.t_b);
                return out;
            }
            ocad_geomalgo::CurveCurveHit::Two(points) => {
                for p in points {
                    add_analytic_hit(&mut out, a, b, p.t_a, p.t_b);
                }
                return out;
            }
            ocad_geomalgo::CurveCurveHit::None => return out,
            ocad_geomalgo::CurveCurveHit::Overlap => {
                sampled_pair_splits(a, b, &mut out);
                return out;
            }
        }
    }
    mixed_pair_splits(a, b, &mut out);
    out
}

fn add_analytic_hit(out: &mut PairSplits, a: &EdgeCurve, b: &EdgeCurve, ta: f64, tb: f64) {
    let eps = 1.0e-9;
    if let Some(ta) = map_hit_param(&a.curve, ta, a.range, eps)
        && let Some(tb) = map_hit_param(&b.curve, tb, b.range, eps)
    {
        out.a.push(ta);
        out.b.push(tb);
    }
}

fn sample_count(curve: &Curve3) -> usize {
    match curve {
        Curve3::Line(_) | Curve3::Circle(_) => 96,
        Curve3::Spline(spline) => (spline.knots().len() * 16).clamp(128, 512),
        _ => 160,
    }
}

fn sampled_pair_splits(a: &EdgeCurve, b: &EdgeCurve, out: &mut PairSplits) {
    let n = sample_count(&a.curve);
    let (a0, a1) = a.range;
    let (b0, b1) = b.range;
    let mut ts = Vec::with_capacity(n + 1);
    let mut ds = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let t = a0 + (a1 - a0) * i as f64 / n as f64;
        ts.push(t);
        let d = a
            .point(t)
            .and_then(|p| closest_on_curve(&b.curve, b.range, p))
            .map(|(_, d)| d)
            .unwrap_or(f64::INFINITY);
        ds.push(d);
    }
    // Endpoint projections both ways.
    for &ta in &[a0, a1] {
        if let Some(pa) = a.point(ta)
            && let Some((tb, d)) = closest_on_curve(&b.curve, b.range, pa)
            && d <= OVERLAP
        {
            out.a.push(ta);
            out.b.push(tb);
        }
    }
    for &tb in &[b0, b1] {
        if let Some(pb) = b.point(tb)
            && let Some((ta, d)) = closest_on_curve(&a.curve, a.range, pb)
            && d <= OVERLAP
        {
            out.a.push(ta);
            out.b.push(tb);
        }
    }
    let dist_to_b = |t: f64| -> f64 {
        a.point(t)
            .and_then(|p| closest_on_curve(&b.curve, b.range, p))
            .map(|(_, d)| d)
            .unwrap_or(f64::INFINITY)
    };
    // Coincident / near-coincident runs on A.
    let mut in_overlap = vec![false; n + 1];
    let mut i = 0usize;
    while i <= n {
        if ds[i] > OVERLAP {
            i += 1;
            continue;
        }
        let mut j = i;
        while j < n && ds[j + 1] <= OVERLAP {
            j += 1;
        }
        let left = if i == 0 {
            a0
        } else {
            bisect_boundary(&dist_to_b, ts[i - 1], false, ts[i], true)
        };
        let right = if j == n {
            a1
        } else {
            bisect_boundary(&dist_to_b, ts[j], true, ts[j + 1], false)
        };
        let span = curve_length(&a.curve, (left, right));
        if span > MIN_OVERLAP {
            for flag in in_overlap.iter_mut().take(j + 1).skip(i) {
                *flag = true;
            }
            out.a.push(left);
            out.a.push(right);
            for t in [left, right] {
                if let Some(p) = a.point(t)
                    && let Some((tb, d)) = closest_on_curve(&b.curve, b.range, p)
                    && d <= OVERLAP
                {
                    out.a.push(t);
                    out.b.push(tb);
                }
            }
        }
        i = j + 1;
    }
    // Isolated contacts: local minima of the sampled distance, refined on
    // the exact distance function; boundary intervals run as endpoint seeds.
    let interval_check = |lo_idx: usize, out: &mut PairSplits| {
        let (ta, tb) = (ts[lo_idx], ts[lo_idx + 1]);
        if (tb - ta).abs() <= 1.0e-14 {
            return;
        }
        let (t, d) = golden_min(ta, tb, 56, &dist_to_b);
        if d <= CONTACT
            && let Some(p) = a.point(t)
            && let Some((ub, _)) = closest_on_curve(&b.curve, b.range, p)
        {
            out.a.push(t);
            out.b.push(ub);
        }
    };
    if n > 0 {
        if !(in_overlap[0] || in_overlap[1]) {
            interval_check(0, out);
        }
        if !(in_overlap[n] || in_overlap[n - 1]) {
            interval_check(n - 1, out);
        }
    }
    for i in 1..n {
        let is_min = ds[i] <= ds[i - 1] && ds[i] <= ds[i + 1];
        if !is_min || in_overlap[i] || in_overlap[i - 1] || in_overlap[i + 1] {
            continue;
        }
        let (t, d) = golden_min(ts[i - 1], ts[i + 1], 56, &dist_to_b);
        if d <= CONTACT
            && let Some(p) = a.point(t)
            && let Some((ub, _)) = closest_on_curve(&b.curve, b.range, p)
        {
            out.a.push(t);
            out.b.push(ub);
        }
    }
}

/// Mixed-carrier contacts (a spline or trimmed carrier against a line or
/// circle). The reference edge/int_tools intersection reports a coincident
/// interval only when one carrier's full range is contained in the other;
/// a partial overlap shows up as one contact point, and an endpoint lying on
/// the other curve splits the other curve. Coincident intervals never act as
/// coverage: the lower-dimensional common/cut classification decides by the
/// full containment relation instead.
fn mixed_pair_splits(a: &EdgeCurve, b: &EdgeCurve, out: &mut PairSplits) {
    let n = sample_count(&a.curve).max(96);
    let (a0, a1) = a.range;
    let (b0, b1) = b.range;
    let mut ts = Vec::with_capacity(n + 1);
    let mut ds = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let t = a0 + (a1 - a0) * i as f64 / n as f64;
        ts.push(t);
        let d = a
            .point(t)
            .and_then(|p| closest_on_curve(&b.curve, b.range, p))
            .map(|(_, d)| d)
            .unwrap_or(f64::INFINITY);
        ds.push(d);
    }
    // Endpoint contacts split the other carrier at the touching parameter.
    let mut b_endpoint_proj: Vec<(f64, f64)> = Vec::new();
    for &ta in &[a0, a1] {
        if let Some(pa) = a.point(ta)
            && let Some((tb, d)) = closest_on_curve(&b.curve, b.range, pa)
            && d <= OVERLAP
        {
            out.a.push(ta);
            out.b.push(tb);
        }
    }
    for &tb in &[b0, b1] {
        if let Some(pb) = b.point(tb)
            && let Some((ta, d)) = closest_on_curve(&a.curve, a.range, pb)
            && d <= OVERLAP
        {
            out.a.push(ta);
            out.b.push(tb);
            b_endpoint_proj.push((ta, tb));
        }
    }
    let dist_to_b = |t: f64| -> f64 {
        a.point(t)
            .and_then(|p| closest_on_curve(&b.curve, b.range, p))
            .map(|(_, d)| d)
            .unwrap_or(f64::INFINITY)
    };
    let mut in_overlap = vec![false; n + 1];
    let mut i = 0usize;
    while i <= n {
        if ds[i] > OVERLAP {
            i += 1;
            continue;
        }
        let mut j = i;
        while j < n && ds[j + 1] <= OVERLAP {
            j += 1;
        }
        let left = if i == 0 {
            a0
        } else {
            bisect_boundary(&dist_to_b, ts[i - 1], false, ts[i], true)
        };
        let right = if j == n {
            a1
        } else {
            bisect_boundary(&dist_to_b, ts[j], true, ts[j + 1], false)
        };
        let span = curve_length(&a.curve, (left, right));
        if span > MIN_OVERLAP {
            let eps = 1.0e-7 * (a1 - a0).abs().max(1.0);
            let touches_a_end = left <= a0 + eps || right >= a1 - eps;
            let b_endpoint_inside = b_endpoint_proj
                .iter()
                .any(|&(ta, _)| ta >= left - eps && ta <= right + eps);
            if !touches_a_end && !b_endpoint_inside {
                let mid = 0.5 * (left + right);
                out.a.push(mid);
                if let Some(p) = a.point(mid)
                    && let Some((tb, d)) = closest_on_curve(&b.curve, b.range, p)
                    && d <= OVERLAP
                {
                    out.b.push(tb);
                }
            }
            for flag in in_overlap.iter_mut().take(j + 1).skip(i) {
                *flag = true;
            }
        }
        i = j + 1;
    }
    // Isolated crossings / tangencies outside the coincident runs.
    let check_interval = |lo_idx: usize, out: &mut PairSplits| {
        let (ta, tb) = (ts[lo_idx], ts[lo_idx + 1]);
        if (tb - ta).abs() <= 1.0e-14 {
            return;
        }
        let (t, d) = golden_min(ta, tb, 56, &dist_to_b);
        if d <= CONTACT
            && let Some(p) = a.point(t)
            && let Some((ub, _)) = closest_on_curve(&b.curve, b.range, p)
        {
            out.a.push(t);
            out.b.push(ub);
        }
    };
    if n > 0 {
        if !(in_overlap[0] || in_overlap[1]) {
            check_interval(0, out);
        }
        if !(in_overlap[n] || in_overlap[n - 1]) {
            check_interval(n - 1, out);
        }
    }
    for k in 1..n {
        let is_min = ds[k] <= ds[k - 1] && ds[k] <= ds[k + 1];
        if !is_min || in_overlap[k] || in_overlap[k - 1] || in_overlap[k + 1] {
            continue;
        }
        let (t, d) = golden_min(ts[k - 1], ts[k + 1], 56, &dist_to_b);
        if d <= CONTACT
            && let Some(p) = a.point(t)
            && let Some((ub, _)) = closest_on_curve(&b.curve, b.range, p)
        {
            out.a.push(t);
            out.b.push(ub);
        }
    }
}

fn bisect_boundary(f: &dyn Fn(f64) -> f64, mut a: f64, a_on: bool, mut b: f64, b_on: bool) -> f64 {
    for _ in 0..56 {
        let m = 0.5 * (a + b);
        let on = f(m) <= OVERLAP;
        if on == a_on {
            a = m;
        } else {
            b = m;
        }
        if (b - a).abs() <= 1.0e-13 * (1.0 + a.abs() + b.abs()) {
            break;
        }
    }
    let _ = b_on;
    0.5 * (a + b)
}

fn golden_min(mut lo: f64, mut hi: f64, iterations: usize, f: &dyn Fn(f64) -> f64) -> (f64, f64) {
    let phi = 0.5 * (5.0f64.sqrt() - 1.0);
    let mut c = hi - phi * (hi - lo);
    let mut d = lo + phi * (hi - lo);
    let mut fc = f(c);
    let mut fd = f(d);
    for _ in 0..iterations {
        if fc <= fd {
            hi = d;
            d = c;
            fd = fc;
            c = hi - phi * (hi - lo);
            fc = f(c);
        } else {
            lo = c;
            c = d;
            fc = fd;
            d = lo + phi * (hi - lo);
            fd = f(d);
        }
        if (hi - lo).abs() <= 1.0e-13 * (1.0 + lo.abs() + hi.abs()) {
            break;
        }
    }
    let t = 0.5 * (lo + hi);
    (t, f(t))
}

// ---------------------------------------------------------------------------
// Curve / face contacts
// ---------------------------------------------------------------------------

fn surface_value(surface: &Surface, p: Point3<f64>) -> (f64, bool) {
    match surface {
        Surface::Plane(plane) => ((p - plane.origin()).dot(&plane.normal()), true),
        Surface::Cylinder(cyl) => {
            let d = p - cyl.origin();
            let axial = d.dot(&cyl.axis());
            let radial = d - axial * cyl.axis();
            (radial.norm() - cyl.radius(), true)
        }
        Surface::Cone(cone) => {
            let d = p - cone.apex();
            let axial = d.dot(&cone.axis());
            let radial = (d - axial * cone.axis()).norm();
            let angle = cone.semi_angle();
            (radial * angle.cos() - axial * angle.sin(), true)
        }
        Surface::Sphere(sphere) => ((p - sphere.center()).norm() - sphere.radius(), true),
        Surface::Torus(torus) => {
            let d = p - torus.center();
            let x = d.dot(&torus.x_dir());
            let y = d.dot(&torus.y_dir());
            let z = d.dot(&torus.z_dir());
            let rho = x.hypot(y);
            (
                ((rho - torus.major_radius()).powi(2) + z * z).sqrt() - torus.minor_radius(),
                true,
            )
        }
        Surface::Extrusion(_) | Surface::Revolution(_) => (
            swept_surface_distance(surface, p).unwrap_or(f64::INFINITY),
            false,
        ),
        _ => {
            let d = surface_to_uv(surface, p)
                .ok()
                .and_then(|(u, v)| surface.point(u, v).ok())
                .map(|q| (q - p).norm())
                .unwrap_or(f64::INFINITY);
            (d, false)
        }
    }
}

fn point_surface_distance(surface: &Surface, p: Point3<f64>) -> f64 {
    surface_value(surface, p).0.abs()
}

fn face_domain_contains(
    body: &Body,
    face: FaceId,
    surface: &Surface,
    p: Point3<f64>,
    t: &Tolerances,
) -> bool {
    let Ok((u, v)) = surface_to_uv(surface, p) else {
        return false;
    };
    let loops = body.topo().face_loops(face);
    if loops.is_none_or(|loops| loops.is_empty()) {
        if let Ok(geometry) = body.face(face)
            && let Some((u0, u1, v0, v1)) = geometry.window
        {
            return u >= u0 - CONTACT
                && u <= u1 + CONTACT
                && v >= v0 - CONTACT
                && v <= v1 + CONTACT;
        }
        return true;
    }
    matches!(
        point_in_domain(body, face, u, v, t),
        Ok(DomainSide::Inside) | Ok(DomainSide::OnBoundary)
    )
}

fn curve_face_params(edge: &EdgeCurve, body: &Body, face: FaceId, t: &Tolerances) -> Vec<f64> {
    let Ok(geometry) = body.face(face) else {
        return Vec::new();
    };
    let surface = &geometry.surface;
    let n = sample_count(&edge.curve).max(96);
    let (a0, a1) = edge.range;
    let mut ts = Vec::with_capacity(n + 1);
    let mut values = Vec::with_capacity(n + 1);
    let mut signed = false;
    for i in 0..=n {
        let param = a0 + (a1 - a0) * i as f64 / n as f64;
        let Some(point) = edge.point(param) else {
            continue;
        };
        let (v, is_signed) = surface_value(surface, point);
        signed = is_signed;
        ts.push(param);
        values.push(v);
    }
    if ts.len() < 2 {
        return Vec::new();
    }
    let mut out = Vec::new();
    let near = |v: f64| v.abs() <= CONTACT;
    if signed {
        for i in 0..ts.len() - 1 {
            let (fa, fb) = (values[i], values[i + 1]);
            if fa * fb < 0.0 && !near(fa) && !near(fb) {
                let param = bisect_scalar(
                    &|x| {
                        edge.point(x)
                            .map(|p| surface_value(surface, p).0)
                            .unwrap_or(0.0)
                    },
                    ts[i],
                    ts[i + 1],
                );
                if accept_face_root(edge, body, face, surface, param, t) {
                    out.push(param);
                }
            }
        }
    }
    // Local minima of |value| catch tangencies and, in the unsigned tier,
    // transversal crossings.
    let abs_values: Vec<f64> = values.iter().map(|v| v.abs()).collect();
    for i in 1..ts.len() - 1 {
        let is_min = abs_values[i] <= abs_values[i - 1] && abs_values[i] <= abs_values[i + 1];
        let touches_ride = near(values[i - 1]) || near(values[i]) || near(values[i + 1]);
        if !is_min || touches_ride {
            continue;
        }
        let f = |x: f64| -> f64 {
            edge.point(x)
                .map(|p| surface_value(surface, p).0.abs())
                .unwrap_or(f64::INFINITY)
        };
        let (param, value) = golden_min(ts[i - 1], ts[i + 1], 56, &f);
        if value <= CONTACT && accept_face_root(edge, body, face, surface, param, t) {
            out.push(param);
        }
    }
    out
}

fn accept_face_root(
    edge: &EdgeCurve,
    body: &Body,
    face: FaceId,
    surface: &Surface,
    param: f64,
    t: &Tolerances,
) -> bool {
    let Some(point) = edge.point(param) else {
        return false;
    };
    point_surface_distance(surface, point) <= CONTACT
        && face_domain_contains(body, face, surface, point, t)
}

fn bisect_scalar(f: &dyn Fn(f64) -> f64, mut a: f64, mut b: f64) -> f64 {
    let mut fa = f(a);
    let mut fb = f(b);
    if fa == 0.0 {
        return a;
    }
    if fb == 0.0 {
        return b;
    }
    for _ in 0..56 {
        let m = 0.5 * (a + b);
        let fm = f(m);
        if fm == 0.0 {
            return m;
        }
        if (fa > 0.0) == (fm > 0.0) {
            a = m;
            fa = fm;
        } else {
            b = m;
            fb = fm;
        }
        if (b - a).abs() <= 1.0e-13 * (1.0 + a.abs() + b.abs()) {
            break;
        }
    }
    let _ = fb;
    0.5 * (a + b)
}

// ---------------------------------------------------------------------------
// Classification against the other operand
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, PartialEq, Eq)]
enum Membership {
    Inside,
    On,
    Outside,
}

fn classify_against(body: &Body, p: Point3<f64>, t: &Tolerances) -> Membership {
    let topo = body.topo();
    if topo.len_solids() > 0 {
        let ct = Tolerances {
            linear: ON_TOL,
            angular: t.angular,
        };
        let mut any_inside = false;
        for i in 0..topo.len_solids() as u32 {
            match classify_point(body, SolidId(i), p, &ct) {
                Ok(PointClass::OnBoundary) => return Membership::On,
                Ok(PointClass::Inside) => any_inside = true,
                _ => {}
            }
        }
        if any_inside {
            return Membership::Inside;
        }
        // A point on an open solid's boundary face may not be reported as
        // boundary by the solid classifier; fall through to face membership.
    }
    for i in 0..topo.len_faces() as u32 {
        let face = FaceId(i);
        let Ok(geometry) = body.face(face) else {
            continue;
        };
        let dist = point_surface_distance(&geometry.surface, p);
        if dist <= ON_TOL && face_domain_contains(body, face, &geometry.surface, p, t) {
            return Membership::On;
        }
    }
    Membership::Outside
}

fn membership_inside(m: Membership) -> bool {
    matches!(m, Membership::Inside | Membership::On)
}

// ---------------------------------------------------------------------------
// Splitting and rebuilding
// ---------------------------------------------------------------------------

#[derive(Clone)]
struct Fragment {
    curve: Curve3,
    range: (f64, f64),
    tolerance: f64,
}

fn split_edge(edge: &EdgeCurve, mut cuts: Vec<f64>) -> Vec<Fragment> {
    cuts.push(edge.range.0);
    cuts.push(edge.range.1);
    cuts.retain(|t| t.is_finite() && *t >= edge.range.0 - 1.0e-9 && *t <= edge.range.1 + 1.0e-9);
    cuts.sort_by(f64::total_cmp);
    let param_tol = 1.0e-4 * (edge.range.1 - edge.range.0).abs().max(1.0);
    let mut kept: Vec<f64> = Vec::new();
    for t in cuts {
        let t = t.clamp(edge.range.0, edge.range.1);
        if let Some(&last) = kept.last() {
            let close_param = (t - last).abs() <= param_tol;
            let close_point = match (edge.point(last), edge.point(t)) {
                (Some(a), Some(b)) => (b - a).norm() <= WELD,
                _ => (t - last).abs() <= 1.0e-12,
            };
            if close_param && close_point {
                continue;
            }
        }
        kept.push(t);
    }
    let mut out = Vec::new();
    for pair in kept.windows(2) {
        let (lo, hi) = (pair[0], pair[1]);
        if hi <= lo {
            continue;
        }
        if curve_length(&edge.curve, (lo, hi)) <= MIN_PIECE {
            continue;
        }
        out.push(Fragment {
            curve: edge.curve.clone(),
            range: (lo, hi),
            tolerance: edge.tolerance,
        });
    }
    out
}

fn build_edge_body(fragments: &[Fragment], t: &Tolerances) -> Body {
    let mut builder = BodyBuilder::new();
    let mut vertices: Vec<(Point3<f64>, VertexId)> = Vec::new();
    let vertex_of = |builder: &mut BodyBuilder,
                     vertices: &mut Vec<(Point3<f64>, VertexId)>,
                     point: Point3<f64>|
     -> VertexId {
        for &(q, id) in vertices.iter() {
            if (q - point).norm() <= WELD {
                return id;
            }
        }
        let id = builder.add_vertex(point);
        vertices.push((point, id));
        id
    };
    for fragment in fragments {
        let (Ok(start), Ok(end)) = (
            fragment.curve.point(fragment.range.0),
            fragment.curve.point(fragment.range.1),
        ) else {
            continue;
        };
        let v0 = vertex_of(&mut builder, &mut vertices, start);
        let v1 = vertex_of(&mut builder, &mut vertices, end);
        let tolerance = fragment.tolerance.max(t.linear).max(1.0e-7);
        let _ =
            builder.add_edge_unchecked(fragment.curve.clone(), fragment.range, v0, v1, tolerance);
    }
    builder.build()
}

// ---------------------------------------------------------------------------
// Public dispatch
// ---------------------------------------------------------------------------

/// The lower-dimensional branch of the Boolean entry: answers `None` when
/// the operands are not in its scope (at least one 1D operand), otherwise
/// the rebuilt result body.
pub(crate) fn boolean(
    op: BoolOp,
    a: &Body,
    b: &Body,
    t: &Tolerances,
) -> Result<Option<Body>, BoolError> {
    let a1 = one_dim(a);
    let b1 = one_dim(b);
    if !a1 && !b1 {
        return Ok(None);
    }
    if a1 && b1 {
        return Ok(Some(boolean_1d_1d(op, a, b, t)));
    }
    let (lower, higher, swapped) = if a1 { (a, b, false) } else { (b, a, true) };
    let effective = match (op, swapped) {
        (BoolOp::Cut, true) => return Ok(None),
        (BoolOp::Fuse, _) => return Ok(None),
        (other, _) => other,
    };
    Ok(Some(clip_lower(effective, lower, higher, t)))
}

fn clip_lower(op: BoolOp, lower: &Body, higher: &Body, t: &Tolerances) -> Body {
    let lower_edges = body_edges(lower);
    let higher_edges = body_edges(higher);
    let faces: Vec<FaceId> = (0..higher.topo().len_faces() as u32).map(FaceId).collect();
    let mut fragments = Vec::new();
    for (_, edge) in &lower_edges {
        let mut cuts = Vec::new();
        for (_, other) in &higher_edges {
            if !aabb_overlap(edge, other) {
                continue;
            }
            cuts.extend(pair_splits(edge, other, t.angular).a);
        }
        let pair_cuts = cuts.clone();
        for &face in &faces {
            let Ok(geometry) = higher.face(face) else {
                continue;
            };
            for param in curve_face_params(edge, higher, face, t) {
                // A face root inside the contact band next to an existing
                // pair-contact split is a tangent duplicate of that split.
                let duplicate = pair_cuts.iter().any(|&q| {
                    if (q - param).abs() <= 1.0e-12 {
                        return true;
                    }
                    edge.point(0.5 * (param + q)).is_some_and(|mid| {
                        point_surface_distance(&geometry.surface, mid) <= CONTACT
                    })
                });
                if !duplicate {
                    cuts.push(param);
                }
            }
        }
        for fragment in split_edge(edge, cuts) {
            let mid = 0.5 * (fragment.range.0 + fragment.range.1);
            let Some(point) = fragment.curve.point(mid).ok() else {
                continue;
            };
            let cls = classify_against(higher, point, t);
            let inside = membership_inside(cls);
            let keep = match op {
                BoolOp::Common => inside,
                BoolOp::Cut => !inside,
                _ => false,
            };
            if keep {
                fragments.push(fragment);
            }
        }
    }
    build_edge_body(&fragments, t)
}

fn edge_fully_covered(edge: &EdgeCurve, others: &[(usize, EdgeCurve)]) -> bool {
    let n = 64usize;
    for k in 0..=n {
        let param = edge.range.0 + (edge.range.1 - edge.range.0) * k as f64 / n as f64;
        let Some(point) = edge.point(param) else {
            return false;
        };
        let covered = others.iter().any(|(_, other)| {
            closest_on_curve(&other.curve, other.range, point).is_some_and(|(_, d)| d <= OVERLAP)
        });
        if !covered {
            return false;
        }
    }
    true
}

fn is_analytic_edge(edge: &EdgeCurve) -> bool {
    matches!(edge.curve, Curve3::Line(_) | Curve3::Circle(_))
}

fn boolean_1d_1d(op: BoolOp, a: &Body, b: &Body, t: &Tolerances) -> Body {
    let a_edges = body_edges(a);
    let b_edges = body_edges(b);
    let mut a_cuts: Vec<Vec<f64>> = vec![Vec::new(); a_edges.len()];
    let mut b_cuts: Vec<Vec<f64>> = vec![Vec::new(); b_edges.len()];
    for (ai, (_, ea)) in a_edges.iter().enumerate() {
        for (bi, (_, eb)) in b_edges.iter().enumerate() {
            if !aabb_overlap(ea, eb) {
                continue;
            }
            let splits = pair_splits(ea, eb, t.angular);
            a_cuts[ai].extend(splits.a);
            b_cuts[bi].extend(splits.b);
        }
    }
    let a_covered_edge: Vec<bool> = a_edges
        .iter()
        .map(|(_, e)| edge_fully_covered(e, &b_edges))
        .collect();
    let b_covered_edge: Vec<bool> = b_edges
        .iter()
        .map(|(_, e)| edge_fully_covered(e, &a_edges))
        .collect();
    let a_frags: Vec<(Fragment, bool, bool)> = a_edges
        .iter()
        .enumerate()
        .flat_map(|(i, (_, e))| {
            let analytic = is_analytic_edge(e);
            let covered_edge = a_covered_edge[i];
            split_edge(e, std::mem::take(&mut a_cuts[i]))
                .into_iter()
                .map(move |f| (f, covered_edge, analytic))
        })
        .collect();
    let b_frags: Vec<(Fragment, bool, bool)> = b_edges
        .iter()
        .enumerate()
        .flat_map(|(i, (_, e))| {
            let analytic = is_analytic_edge(e);
            let covered_edge = b_covered_edge[i];
            split_edge(e, std::mem::take(&mut b_cuts[i]))
                .into_iter()
                .map(move |f| (f, covered_edge, analytic))
        })
        .collect();
    let covered_by = |frag: &Fragment,
                      full_covered: bool,
                      analytic: bool,
                      edges: &[(usize, EdgeCurve)],
                      other_contained: &[bool]|
     -> bool {
        if full_covered {
            return true;
        }
        let mid = 0.5 * (frag.range.0 + frag.range.1);
        let Some(point) = frag.curve.point(mid).ok() else {
            return false;
        };
        for (j, (_, edge)) in edges.iter().enumerate() {
            let close =
                closest_on_curve(&edge.curve, edge.range, point).is_some_and(|(_, d)| d <= OVERLAP);
            if !close {
                continue;
            }
            if other_contained[j] || (analytic && is_analytic_edge(edge)) {
                return true;
            }
        }
        false
    };
    let mut out = Vec::new();
    match op {
        BoolOp::Common => {
            for (f, full, analytic) in a_frags {
                if covered_by(&f, full, analytic, &b_edges, &b_covered_edge) {
                    out.push(f);
                }
            }
        }
        BoolOp::Cut => {
            for (f, full, analytic) in a_frags {
                if !covered_by(&f, full, analytic, &b_edges, &b_covered_edge) {
                    out.push(f);
                }
            }
        }
        BoolOp::Fuse => {
            for (f, _, _) in a_frags {
                out.push(f);
            }
            for (f, full, analytic) in b_frags {
                if !covered_by(&f, full, analytic, &a_edges, &a_covered_edge) {
                    out.push(f);
                }
            }
        }
    }
    build_edge_body(&out, t)
}

fn edge_bounds(edge: &EdgeCurve) -> (Point3<f64>, Point3<f64>) {
    let mut lo = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    let mut add = |p: Point3<f64>| {
        lo = lo.inf(&p);
        hi = hi.sup(&p);
    };
    match &edge.curve {
        Curve3::Circle(circle) => {
            let (lo_t, hi_t) = edge.range;
            add(circle.point(lo_t));
            add(circle.point(hi_t));
            for axis in [
                nalgebra::Vector3::new(1.0, 0.0, 0.0),
                nalgebra::Vector3::new(0.0, 1.0, 0.0),
                nalgebra::Vector3::new(0.0, 0.0, 1.0),
            ] {
                let a = circle.x_dir().dot(&axis);
                let b = circle.y_dir().dot(&axis);
                if a.hypot(b) <= 1.0e-14 {
                    continue;
                }
                let phi = b.atan2(a);
                for k in -4..=4 {
                    for offset in [0.0, std::f64::consts::PI] {
                        let t = phi + offset + k as f64 * std::f64::consts::TAU;
                        if t >= lo_t - 1.0e-9 && t <= hi_t + 1.0e-9 {
                            add(circle.point(t.clamp(lo_t, hi_t)));
                        }
                    }
                }
            }
        }
        Curve3::Spline(spline) => {
            for control in spline.controls() {
                add(Point3::new(control.x, control.y, control.z));
            }
            add(edge.point(edge.range.0).unwrap_or(Point3::origin()));
            add(edge.point(edge.range.1).unwrap_or(Point3::origin()));
        }
        _ => {
            let n = 64usize;
            let mut prev: Option<Point3<f64>> = None;
            let mut max_chord = 0.0f64;
            for i in 0..=n {
                let t = edge.range.0 + (edge.range.1 - edge.range.0) * i as f64 / n as f64;
                if let Some(p) = edge.point(t) {
                    if let Some(q) = prev {
                        max_chord = max_chord.max((p - q).norm());
                    }
                    add(p);
                    prev = Some(p);
                }
            }
            let margin = max_chord * 0.5;
            lo -= nalgebra::Vector3::repeat(margin);
            hi += nalgebra::Vector3::repeat(margin);
        }
    }
    (lo, hi)
}

fn boxes_overlap(
    a: (Point3<f64>, Point3<f64>),
    b: (Point3<f64>, Point3<f64>),
    margin: f64,
) -> bool {
    a.0.x <= b.1.x + margin
        && b.0.x <= a.1.x + margin
        && a.0.y <= b.1.y + margin
        && b.0.y <= a.1.y + margin
        && a.0.z <= b.1.z + margin
        && b.0.z <= a.1.z + margin
}

fn aabb_overlap(a: &EdgeCurve, b: &EdgeCurve) -> bool {
    boxes_overlap(edge_bounds(a), edge_bounds(b), CONTACT + 1.0e-4)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use nalgebra::Vector3;
    use ocad_build::BodyBuilder;
    use ocad_geom::Line3;

    fn line_body(a: Point3<f64>, b: Point3<f64>) -> Body {
        let dir = (b - a).normalize();
        let len = (b - a).norm();
        let mut builder = BodyBuilder::new();
        let v0 = builder.add_vertex(a);
        let v1 = builder.add_vertex(b);
        let _ = builder.add_edge(
            Curve3::Line(Line3::try_new(a, dir).unwrap()),
            (0.0, len),
            v0,
            v1,
            &Tolerances::spike(),
        );
        builder.build()
    }

    #[test]
    fn cut_splits_crossing_lines_and_keeps_all_pieces() {
        let a = line_body(Point3::new(-2.0, 0.0, 0.0), Point3::new(2.0, 0.0, 0.0));
        let b = line_body(Point3::new(0.0, -1.0, 0.0), Point3::new(0.0, 1.0, 0.0));
        let result = boolean_1d_1d(BoolOp::Cut, &a, &b, &Tolerances::spike());
        assert_eq!(result.topo().len_edges(), 2);
        assert_eq!(result.topo().len_vertices(), 3);
    }

    #[test]
    fn common_keeps_the_shared_segment() {
        let a = line_body(Point3::new(0.0, 0.0, 0.0), Point3::new(4.0, 0.0, 0.0));
        let b = line_body(Point3::new(1.0, 0.0, 0.0), Point3::new(3.0, 0.0, 0.0));
        let result = boolean_1d_1d(BoolOp::Common, &a, &b, &Tolerances::spike());
        assert_eq!(result.topo().len_edges(), 1);
        assert_eq!(result.topo().len_vertices(), 2);
        let edge = result.edge(EdgeId(0)).unwrap();
        assert!((edge.range.1 - edge.range.0 - 2.0).abs() < 1.0e-6);
    }

    #[test]
    fn fuse_unions_overlapping_segments_once() {
        let a = line_body(Point3::new(0.0, 0.0, 0.0), Point3::new(4.0, 0.0, 0.0));
        let b = line_body(Point3::new(2.0, 0.0, 0.0), Point3::new(6.0, 0.0, 0.0));
        let result = boolean_1d_1d(BoolOp::Fuse, &a, &b, &Tolerances::spike());
        assert_eq!(result.topo().len_edges(), 3);
        assert_eq!(result.topo().len_vertices(), 4);
    }

    #[test]
    fn curve_face_crossing_splits_a_line_by_a_planar_face() {
        use ocad_geom::Plane;
        use ocad_topo::{EdgeUse, Loop, Sense};
        let plane = Plane::try_new(
            Point3::new(1.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        let mut builder = BodyBuilder::new();
        let corners = [
            Point3::new(1.0, -2.0, -2.0),
            Point3::new(1.0, 2.0, -2.0),
            Point3::new(1.0, 2.0, 2.0),
            Point3::new(1.0, -2.0, 2.0),
        ];
        let vs: Vec<_> = corners.iter().map(|p| builder.add_vertex(*p)).collect();
        let mut edges = Vec::new();
        for i in 0..4 {
            let a = corners[i];
            let b = corners[(i + 1) % 4];
            let dir = (b - a).normalize();
            let len = (b - a).norm();
            let e = builder
                .add_edge(
                    Curve3::Line(Line3::try_new(a, dir).unwrap()),
                    (0.0, len),
                    vs[i],
                    vs[(i + 1) % 4],
                    &Tolerances::spike(),
                )
                .unwrap();
            edges.push(e);
        }
        let uses = edges
            .iter()
            .map(|&edge| EdgeUse {
                edge,
                sense: Sense::Forward,
            })
            .collect();
        builder
            .add_face(
                Surface::Plane(plane),
                true,
                vec![Loop { uses }],
                &Tolerances::spike(),
            )
            .unwrap();
        let face = builder.build();
        let line = line_body(Point3::new(0.0, 0.0, 0.0), Point3::new(2.0, 0.0, 0.0));
        let result = boolean(BoolOp::Common, &line, &face, &Tolerances::spike())
            .unwrap()
            .expect("lower-dimensional result");
        assert_eq!(result.topo().len_edges(), 1);
        assert_eq!(result.topo().len_vertices(), 2);
    }
}
