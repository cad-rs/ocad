//! The face/face phase (tech-selection §27.3): box pairs of source faces,
//! the plane/plane short circuit and its shared-vertex gate, the analytic
//! surface-pair section curves (delegated to `ocad-geomalgo`), and the
//! domain clipping of the reference's face-face solver.
//!
//! The reference solves each face pair on the surfaces' rectangular
//! parameter domains: the plane paired with a cylinder/cone/torus gets a
//! 10% domain enlargement, a cylinder gets its non-periodic parameter
//! enlarged by twice the summed tolerance, and curves are split at every
//! intersection of the curve with the domain boundary lines (tangent
//! touches included) before the midpoints of the resulting intervals are
//! classified against both domains. This module reproduces that counting
//! and records one [`ContactFf`] per face pair with its section curves.

use std::collections::BTreeSet;
use std::f64::consts::TAU;

use nalgebra::Point3;
use ocad_geom::AnalyticSurface;
use ocad_math::Tolerances;

use crate::domain::surface_to_uv;
use crate::engine::SplitEngine;
use crate::ledger::{ContactFf, RowId, RowKind, SectionCurve, SegmentId};
use crate::pairscan;
use crate::shrink::CONFUSION;

/// The rectangular parameter domain of one face.
#[derive(Debug, Clone)]
struct Domain {
    surface: ocad_brep::Surface,
    kind: SurfaceKind,
    /// Plane faces: the reference plane frame mapped from this plane's
    /// own (u, v) axes, as the matrix rows for reference u and v.
    plane_ref: Option<((f64, f64), (f64, f64))>,
    u0: f64,
    u1: f64,
    v0: f64,
    v1: f64,
    u_periodic: bool,
}

impl Domain {
    fn uv_of_point(&self, p: Point3<f64>) -> Option<(f64, f64)> {
        if let Some(((au, bu), (av, bv))) = self.plane_ref
            && let ocad_brep::Surface::Plane(pl) = &self.surface
        {
            let d = p - pl.origin();
            let a = d.dot(&pl.u_dir());
            let b = d.dot(&pl.v_dir());
            return Some((au * a + bu * b, av * a + bv * b));
        }
        surface_to_uv(&self.surface, p).ok()
    }
}

/// Which analytic surface kind a face carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SurfaceKind {
    Plane,
    Cylinder,
    Cone,
    Sphere,
    Other,
}

fn kind_of(surface: &AnalyticSurface) -> SurfaceKind {
    match surface {
        AnalyticSurface::Plane(_) => SurfaceKind::Plane,
        AnalyticSurface::Cylinder(_) => SurfaceKind::Cylinder,
        AnalyticSurface::Cone(_) => SurfaceKind::Cone,
        AnalyticSurface::Sphere(_) => SurfaceKind::Sphere,
        _ => SurfaceKind::Other,
    }
}

fn kind_of_brep(surface: &ocad_brep::Surface) -> SurfaceKind {
    match surface {
        ocad_brep::Surface::Plane(_) => SurfaceKind::Plane,
        ocad_brep::Surface::Cylinder(_) => SurfaceKind::Cylinder,
        ocad_brep::Surface::Cone(_) => SurfaceKind::Cone,
        ocad_brep::Surface::Sphere(_) => SurfaceKind::Sphere,
        _ => SurfaceKind::Other,
    }
}

/// The world bounding box of two row boxes (gaps included), expanded by a
/// margin for curve bracketing.
fn pair_world_box(engine: &SplitEngine, f1: RowId, f2: RowId) -> (Point3<f64>, Point3<f64>) {
    let mut lo = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
    let mut hi = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
    for f in [f1, f2] {
        let b = engine.table.bounds_of(f);
        lo = lo.inf(&(b.min - nalgebra::Vector3::repeat(b.gap)));
        hi = hi.sup(&(b.max + nalgebra::Vector3::repeat(b.gap)));
    }
    let diag = (hi - lo).norm();
    let margin = diag * 0.1 + 1.0;
    (
        lo - nalgebra::Vector3::repeat(margin),
        hi + nalgebra::Vector3::repeat(margin),
    )
}

/// Exact 2D bounds of one boundary curve on a plane face.
fn add_plane_curve_bounds(
    pl: &ocad_geom::Plane,
    curve: &ocad_brep::Curve3,
    range: (f64, f64),
    bb: &mut (f64, f64, f64, f64),
) -> bool {
    let to_uv = |p: Point3<f64>| {
        let d = p - pl.origin();
        (d.dot(&pl.u_dir()), d.dot(&pl.v_dir()))
    };
    let mut add = |u: f64, v: f64| {
        bb.0 = bb.0.min(u);
        bb.1 = bb.1.max(u);
        bb.2 = bb.2.min(v);
        bb.3 = bb.3.max(v);
    };
    match curve {
        ocad_brep::Curve3::Line(line) => {
            let (Ok(a), Ok(b)) = (curve.point(range.0), curve.point(range.1)) else {
                return false;
            };
            let _ = line;
            let (ua, va) = to_uv(a);
            let (ub, vb) = to_uv(b);
            add(ua, va);
            add(ub, vb);
        }
        ocad_brep::Curve3::Spline(sp) if sp.line_view(range).is_some() => {
            let Ok(a) = sp.point(range.0) else {
                return false;
            };
            let Ok(b) = sp.point(range.1) else {
                return false;
            };
            let (ua, va) = to_uv(a);
            let (ub, vb) = to_uv(b);
            add(ua, va);
            add(ub, vb);
        }
        ocad_brep::Curve3::Circle(c) if (range.1 - range.0).abs() >= TAU - 1.0e-7 => {
            let cu = (c.center() - pl.origin()).dot(&pl.u_dir());
            let cv = (c.center() - pl.origin()).dot(&pl.v_dir());
            let xu = c.x_dir().dot(&pl.u_dir());
            let xv = c.x_dir().dot(&pl.v_dir());
            let yu = c.y_dir().dot(&pl.u_dir());
            let yv = c.y_dir().dot(&pl.v_dir());
            let hu = c.radius() * (xu * xu + yu * yu).sqrt();
            let hv = c.radius() * (xv * xv + yv * yv).sqrt();
            add(cu - hu, cv - hv);
            add(cu + hu, cv + hv);
        }
        _ => {
            for i in 0..=64 {
                let t = range.0 + (range.1 - range.0) * (i as f64) / 64.0;
                let Ok(p) = curve.point(t) else {
                    return false;
                };
                let (u, v) = to_uv(p);
                add(u, v);
            }
        }
    }
    true
}

/// The reference plane-frame map for a rectangular primitive face
/// (`prim` box face ordinal); the rows express the reference plane axes
/// in this kernel's plane axes.
fn box_plane_map(ordinal: u32) -> ((f64, f64), (f64, f64)) {
    match ordinal {
        0 => ((1.0, 0.0), (0.0, -1.0)),
        1 => ((0.0, 1.0), (-1.0, 0.0)),
        2 => ((0.0, 1.0), (1.0, 0.0)),
        3 => ((1.0, 0.0), (0.0, 1.0)),
        4 => ((0.0, 1.0), (1.0, 0.0)),
        _ => ((1.0, 0.0), (0.0, 1.0)),
    }
}

/// The raw parameter domain of a face (before the reference solver's
/// domain adjustments).
fn raw_face_domain(engine: &SplitEngine, face_row: RowId) -> Option<Domain> {
    let row = engine.table.row(face_row);
    let body = engine.bodies.get(row.operand as usize)?;
    let fid = ocad_topo::FaceId(row.source);
    let geo = body.face(fid).ok()?;
    let canonical_surface = match &geo.surface {
        ocad_brep::Surface::Spline(s) => ocad_brep::Surface::Plane(s.planar_view()?),
        other => other.clone(),
    };
    let _ = canonical_surface.analytic()?;
    let kind = kind_of_brep(&canonical_surface);
    let loops = body.topo().face_loops(fid)?;
    let mut uses: Vec<&ocad_topo::EdgeUse> = loops.iter().flat_map(|l| l.uses.iter()).collect();
    let mut seen: BTreeSet<u32> = BTreeSet::new();
    let mut seam = false;
    for u in &uses {
        if !seen.insert(u.edge.0) {
            seam = true;
        }
    }
    uses.sort_by_key(|u| u.edge.0);
    match canonical_surface.clone() {
        ocad_brep::Surface::Plane(pl) => {
            let mut bb = (
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
            );
            let mut all_lines = true;
            for u in &uses {
                let eg = body.edge(u.edge).ok()?;
                let is_line = match &eg.curve {
                    ocad_brep::Curve3::Line(_) => true,
                    ocad_brep::Curve3::Spline(sp) => sp.line_view(eg.range).is_some(),
                    _ => false,
                };
                if !is_line {
                    all_lines = false;
                }
                if !add_plane_curve_bounds(&pl, &eg.curve, eg.range, &mut bb) {
                    return None;
                }
            }
            if !bb.0.is_finite() {
                return None;
            }
            let ordinal = engine.table.row(face_row).source;
            let plane_ref = all_lines.then(|| box_plane_map(ordinal));
            // Express the rectangle in the reference plane frame.
            let (mut u0, mut u1, mut v0, mut v1) = bb;
            if let Some(((au, bu), (av, bv))) = plane_ref {
                let corners = [(bb.0, bb.2), (bb.0, bb.3), (bb.1, bb.2), (bb.1, bb.3)];
                let mut ru0 = f64::INFINITY;
                let mut ru1 = f64::NEG_INFINITY;
                let mut rv0 = f64::INFINITY;
                let mut rv1 = f64::NEG_INFINITY;
                for (a, b) in corners {
                    let uu = au * a + bu * b;
                    let vv = av * a + bv * b;
                    ru0 = ru0.min(uu);
                    ru1 = ru1.max(uu);
                    rv0 = rv0.min(vv);
                    rv1 = rv1.max(vv);
                }
                u0 = ru0;
                u1 = ru1;
                v0 = rv0;
                v1 = rv1;
            }
            Some(Domain {
                surface: canonical_surface.clone(),
                kind,
                plane_ref,
                u0,
                u1,
                v0,
                v1,
                u_periodic: false,
            })
        }
        ocad_brep::Surface::Cylinder(_)
        | ocad_brep::Surface::Cone(_)
        | ocad_brep::Surface::Sphere(_)
            if seam || kind == SurfaceKind::Sphere =>
        {
            let mut vmin = f64::INFINITY;
            let mut vmax = f64::NEG_INFINITY;
            for u in &uses {
                let eg = body.edge(u.edge).ok()?;
                for i in 0..=32 {
                    let t = eg.range.0 + (eg.range.1 - eg.range.0) * (i as f64) / 32.0;
                    let p = eg.curve.point(t).ok()?;
                    let (_, v) = surface_to_uv(&geo.surface, p).ok()?;
                    vmin = vmin.min(v);
                    vmax = vmax.max(v);
                }
            }
            if !vmin.is_finite() {
                return None;
            }
            Some(Domain {
                surface: geo.surface.clone(),
                kind,
                plane_ref: None,
                u0: 0.0,
                u1: TAU,
                v0: vmin,
                v1: vmax,
                u_periodic: true,
            })
        }
        _ => {
            let mut bb = (
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
            );
            for u in &uses {
                let eg = body.edge(u.edge).ok()?;
                for i in 0..=32 {
                    let t = eg.range.0 + (eg.range.1 - eg.range.0) * (i as f64) / 32.0;
                    let p = eg.curve.point(t).ok()?;
                    let (uu, vv) = surface_to_uv(&geo.surface, p).ok()?;
                    bb.0 = bb.0.min(uu);
                    bb.1 = bb.1.max(uu);
                    bb.2 = bb.2.min(vv);
                    bb.3 = bb.3.max(vv);
                }
            }
            if !bb.0.is_finite() {
                return None;
            }
            Some(Domain {
                surface: geo.surface.clone(),
                kind,
                plane_ref: None,
                u0: bb.0,
                u1: bb.1,
                v0: bb.2,
                v1: bb.3,
                u_periodic: false,
            })
        }
    }
}

fn expand_plane(d: &mut Domain) {
    let du = 0.1 * (d.u1 - d.u0);
    let dv = 0.1 * (d.v1 - d.v0);
    d.u0 -= du;
    d.u1 += du;
    d.v0 -= dv;
    d.v1 += dv;
}

fn expand_surface(d: &mut Domain, delta: f64) {
    // Only the cylinder is in the reference's enlarged-kind list among
    // the primitive carriers; its U is periodic and stays unchanged while
    // its finite V range grows by delta.
    if d.kind == SurfaceKind::Cylinder && !d.u_periodic {
        d.v0 -= delta;
        d.v1 += delta;
    }
}

fn expand_domains(d1: &mut Domain, d2: &mut Domain, face_tol1: f64, face_tol2: f64, fuzzy: f64) {
    let my_tol = (face_tol1 + fuzzy * 0.5) + (face_tol2 + fuzzy * 0.5);
    let delta = 2.0 * my_tol;
    let k1 = d1.kind;
    let k2 = d2.kind;
    let plane_quad = |k: SurfaceKind| {
        matches!(k, SurfaceKind::Cylinder | SurfaceKind::Cone) || matches!(k, SurfaceKind::Other)
    };
    if k1 == SurfaceKind::Plane && k2 == SurfaceKind::Plane {
        return;
    }
    if k1 == SurfaceKind::Plane && plane_quad(k2) {
        expand_plane(d1);
        expand_surface(d2, delta);
    } else if k2 == SurfaceKind::Plane && plane_quad(k1) {
        expand_surface(d1, delta);
        expand_plane(d2);
    } else {
        expand_surface(d1, delta);
        expand_surface(d2, delta);
    }
}

// ---------------------------------------------------------------------------
// Curve abstraction and domain clipping
// ---------------------------------------------------------------------------

/// One analytic or spline intersection curve.
#[derive(Debug, Clone)]
enum FfCurve {
    Line(ocad_geom::Line3),
    Circle(ocad_geom::Circle3),
    Ellipse(ocad_geom::Ellipse3),
    Parabola(ocad_geom::Parabola3),
    Hyperbola(ocad_geom::Hyperbola3),
    Spline(ocad_geom::BSplineCurve),
}

impl FfCurve {
    fn point(&self, t: f64) -> Option<Point3<f64>> {
        match self {
            FfCurve::Line(l) => Some(l.point(t)),
            FfCurve::Circle(c) => Some(c.point(t)),
            FfCurve::Ellipse(e) => Some(e.point(t)),
            FfCurve::Parabola(p) => Some(p.point(t)),
            FfCurve::Hyperbola(h) => Some(h.point(t)),
            FfCurve::Spline(s) => s.point(t).ok(),
        }
    }

    fn to_curve3(&self) -> ocad_brep::Curve3 {
        match self {
            FfCurve::Line(l) => ocad_brep::Curve3::Line(l.clone()),
            FfCurve::Circle(c) => ocad_brep::Curve3::Circle(c.clone()),
            FfCurve::Ellipse(e) => ocad_brep::Curve3::Ellipse(e.clone()),
            FfCurve::Parabola(p) => ocad_brep::Curve3::Parabola(p.clone()),
            FfCurve::Hyperbola(h) => ocad_brep::Curve3::Hyperbola(h.clone()),
            FfCurve::Spline(s) => ocad_brep::Curve3::Spline(s.clone()),
        }
    }

    fn closed_period(&self, range: (f64, f64)) -> Option<f64> {
        match self {
            FfCurve::Circle(_) | FfCurve::Ellipse(_) => Some(TAU),
            FfCurve::Spline(_) => {
                let a = self.point(range.0)?;
                let b = self.point(range.1)?;
                let scale = (b - a).norm();
                if scale <= 1.0e-7 * (range.1 - range.0).abs().max(1.0) {
                    Some(range.1 - range.0)
                } else {
                    None
                }
            }
            _ => None,
        }
    }

    /// The parameter range to inspect: the analytic curve's own domain,
    /// or a slab-bracketed window for unbounded carriers.
    fn param_range(&self, world: (Point3<f64>, Point3<f64>)) -> Option<(f64, f64)> {
        let (lo, hi) = world;
        let diag = (hi - lo).norm().max(1.0);
        match self {
            FfCurve::Line(line) => {
                let o = line.origin();
                let d = line.derivative();
                let mut t0 = f64::NEG_INFINITY;
                let mut t1 = f64::INFINITY;
                for i in 0..3 {
                    let (oi, di, li, hi2) = (o[i], d[i], lo[i], hi[i]);
                    if di.abs() < 1.0e-15 {
                        if oi < li || oi > hi2 {
                            return None;
                        }
                    } else {
                        let ta = (li - oi) / di;
                        let tb = (hi2 - oi) / di;
                        let (a, b) = if ta <= tb { (ta, tb) } else { (tb, ta) };
                        t0 = t0.max(a);
                        t1 = t1.min(b);
                        if t1 < t0 {
                            return None;
                        }
                    }
                }
                if t1 - t0 <= 1.0e-14 {
                    return None;
                }
                Some((t0, t1))
            }
            FfCurve::Circle(_) | FfCurve::Ellipse(_) => Some((0.0, TAU)),
            FfCurve::Spline(s) => {
                let (a, b) = s.domain();
                if b > a { Some((a, b)) } else { None }
            }
            FfCurve::Parabola(par) => {
                let center = par.vertex();
                let mut t = 1.0f64;
                for _ in 0..80 {
                    let ok_pos = self
                        .point(t)
                        .is_some_and(|p| (p - center).norm() > diag * 4.0);
                    let ok_neg = self
                        .point(-t)
                        .is_some_and(|p| (p - center).norm() > diag * 4.0);
                    if ok_pos && ok_neg {
                        return Some((-t, t));
                    }
                    t *= 2.0;
                }
                None
            }
            FfCurve::Hyperbola(hyper) => {
                let center = hyper.center();
                let mut t = 1.0f64;
                for _ in 0..80 {
                    let ok_pos = self
                        .point(t)
                        .is_some_and(|p| (p - center).norm() > diag * 4.0);
                    let ok_neg = self
                        .point(-t)
                        .is_some_and(|p| (p - center).norm() > diag * 4.0);
                    if ok_pos && ok_neg {
                        return Some((-t, t));
                    }
                    t *= 2.0;
                }
                None
            }
        }
    }
}

fn uv_of(curve: &FfCurve, dom: &Domain, t: f64) -> Option<(f64, f64)> {
    let p = curve.point(t)?;
    dom.uv_of_point(p)
}

fn in_rect(dom: &Domain, u: f64, v: f64, eps: f64) -> bool {
    u >= dom.u0 - eps && u <= dom.u1 + eps && v >= dom.v0 - eps && v <= dom.v1 + eps
}

/// Bracket a sign change of `f` on `[a, b]`.
fn bisect_sign(
    curve: &FfCurve,
    dom: &Domain,
    axis: usize,
    bound: f64,
    mut a: f64,
    mut b: f64,
    fa: f64,
) -> Option<f64> {
    let eval = |t: f64| -> Option<f64> {
        let (u, v) = uv_of(curve, dom, t)?;
        Some((if axis == 0 { u } else { v }) - bound)
    };
    let mut fa = fa;
    for _ in 0..70 {
        let m = 0.5 * (a + b);
        let fm = eval(m)?;
        if (fm <= 0.0) == (fa <= 0.0) {
            a = m;
            fa = fm;
        } else {
            b = m;
        }
        if (b - a).abs() < 1.0e-14 * (1.0 + m.abs()) {
            break;
        }
    }
    Some(0.5 * (a + b))
}

/// Refine a local minimum of `|f|` between `a` and `b` (golden section).
fn refine_touch(
    curve: &FfCurve,
    dom: &Domain,
    axis: usize,
    bound: f64,
    a: f64,
    b: f64,
) -> Option<(f64, f64)> {
    let f = |t: f64| -> Option<f64> {
        let (u, v) = uv_of(curve, dom, t)?;
        Some(((if axis == 0 { u } else { v }) - bound).abs())
    };
    let phi = 0.6180339887498949;
    let mut lo = a;
    let mut hi = b;
    let mut x1 = hi - phi * (hi - lo);
    let mut x2 = lo + phi * (hi - lo);
    let mut f1 = f(x1)?;
    let mut f2 = f(x2)?;
    for _ in 0..80 {
        if (hi - lo) < 1.0e-14 * (1.0 + lo.abs().max(hi.abs())) {
            break;
        }
        if f1 < f2 {
            hi = x2;
            x2 = x1;
            f2 = f1;
            x1 = hi - phi * (hi - lo);
            f1 = f(x1)?;
        } else {
            lo = x1;
            x1 = x2;
            f1 = f2;
            x2 = lo + phi * (hi - lo);
            f2 = f(x2)?;
        }
    }
    let mid = 0.5 * (lo + hi);
    Some((mid, f(mid)?))
}

/// All parameters on `[t0, t1]` where the curve meets a domain boundary
/// line (tangent touches included) or crosses a periodic seam.
fn boundary_cuts(
    curve: &FfCurve,
    domains: &[&Domain],
    t0: f64,
    t1: f64,
    merge_tol: f64,
    intrinsic: &[f64],
) -> Vec<f64> {
    const ZERO: f64 = 1.0e-11;
    let n: usize = 512;
    let mut cuts: Vec<f64> = intrinsic.to_vec();
    for dom in domains {
        let mut ts = Vec::with_capacity(n + 1);
        let mut uvs: Vec<Option<(f64, f64)>> = Vec::with_capacity(n + 1);
        for i in 0..=n {
            let t = t0 + (t1 - t0) * (i as f64) / (n as f64);
            ts.push(t);
            uvs.push(uv_of(curve, dom, t));
        }
        if dom.u_periodic {
            let seam = |t: f64| -> Option<f64> {
                let (u, _) = uv_of(curve, dom, t)?;
                Some(if u > std::f64::consts::PI { u - TAU } else { u })
            };
            let svals: Vec<Option<f64>> = uvs
                .iter()
                .map(|o| o.map(|(u, _)| if u > std::f64::consts::PI { u - TAU } else { u }))
                .collect();
            // Seam samples: the seam point at 0 / 2π, including closed
            // curve parameter endpoints when the seam lies there.
            for i in 0..=n {
                let Some(si) = svals[i] else { continue };
                if si.abs() > ZERO {
                    continue;
                }
                let left = i.checked_sub(1).and_then(|j| svals[j]);
                let right = if i < n { svals[i + 1] } else { None };
                let has_other =
                    left.is_some_and(|v| v.abs() > ZERO) || right.is_some_and(|v| v.abs() > ZERO);
                let on_flat =
                    left.is_some_and(|v| v.abs() <= ZERO) && right.is_some_and(|v| v.abs() <= ZERO);
                if has_other && !on_flat {
                    cuts.push(ts[i]);
                }
            }
            for i in 0..n {
                if let (Some((ua, _)), Some((ub, _))) = (uvs[i], uvs[i + 1])
                    && (ub - ua).abs() > std::f64::consts::PI
                {
                    let mut a = ts[i];
                    let mut b = ts[i + 1];
                    if let Some(mut fa) = seam(a) {
                        for _ in 0..70 {
                            let m = 0.5 * (a + b);
                            let Some(fm) = seam(m) else { break };
                            if (fm <= 0.0) == (fa <= 0.0) {
                                a = m;
                                fa = fm;
                            } else {
                                b = m;
                            }
                            if (b - a).abs() < 1.0e-14 * (1.0 + m.abs()) {
                                break;
                            }
                        }
                        cuts.push(0.5 * (a + b));
                    }
                }
            }
        }
        let mut lines: Vec<(usize, f64)> = vec![(1, dom.v0), (1, dom.v1)];
        if !dom.u_periodic {
            lines.push((0, dom.u0));
            lines.push((0, dom.u1));
        }
        for (axis, bound) in lines {
            let vals: Vec<Option<f64>> = uvs
                .iter()
                .map(|o| o.map(|(u, v)| (if axis == 0 { u } else { v }) - bound))
                .collect();
            // Samples lying on the boundary line (isolated roots and the
            // ends of flat coincident runs).
            for i in 0..=n {
                let Some(fi) = vals[i] else { continue };
                if fi.abs() > ZERO {
                    continue;
                }
                let left = i.checked_sub(1).and_then(|j| vals[j]);
                let right = if i < n { vals[i + 1] } else { None };
                let has_other =
                    left.is_some_and(|v| v.abs() > ZERO) || right.is_some_and(|v| v.abs() > ZERO);
                let on_flat =
                    left.is_some_and(|v| v.abs() <= ZERO) && right.is_some_and(|v| v.abs() <= ZERO);
                if has_other && !on_flat {
                    cuts.push(ts[i]);
                }
            }
            // Strict sign changes across consecutive samples.
            for i in 0..n {
                let (Some(fa), Some(fb)) = (vals[i], vals[i + 1]) else {
                    continue;
                };
                if (fa < -ZERO && fb > ZERO) || (fa > ZERO && fb < -ZERO) {
                    if let Some(root) = bisect_sign(curve, dom, axis, bound, ts[i], ts[i + 1], fa) {
                        cuts.push(root);
                    }
                }
            }
            // Tangent touches: local minima of |f| that stay on one side.
            for i in 1..n {
                let (Some(f0), Some(f1), Some(f2)) = (vals[i - 1], vals[i], vals[i + 1]) else {
                    continue;
                };
                let a1 = f1.abs();
                if a1 <= ZERO
                    || a1 > f0.abs()
                    || a1 > f2.abs()
                    || a1 >= 1.0e-3
                    || (f0.abs() <= ZERO && f2.abs() <= ZERO)
                {
                    continue;
                }
                if let Some((tmin, vmin)) =
                    refine_touch(curve, dom, axis, bound, ts[i - 1], ts[i + 1])
                {
                    if vmin <= 1.0e-8 {
                        cuts.push(tmin);
                    }
                }
            }
        }
    }
    cuts.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mut out: Vec<f64> = Vec::new();
    let kept_points: Vec<Option<Point3<f64>>> = Vec::new();
    let mut kept_points = kept_points;
    for c in cuts {
        if c < t0 - 1.0e-12 || c > t1 + 1.0e-12 {
            continue;
        }
        let p = curve.point(c);
        let mut merged = false;
        for (idx, &c0) in out.iter().enumerate() {
            let near_param = (c - c0).abs() <= 1.0e-9 * (1.0 + c.abs().max(c0.abs()));
            let near_world = match (p, kept_points[idx]) {
                (Some(a), Some(b)) => (a - b).norm() <= merge_tol,
                _ => false,
            };
            if near_param || near_world {
                merged = true;
                break;
            }
        }
        if !merged {
            out.push(c);
            kept_points.push(p);
        }
    }
    out
}

/// Splits one curve into its pieces inside both domains; answers the
/// pieces' parameter intervals.
fn clip_curve(
    curve: &FfCurve,
    d1: &Domain,
    d2: &Domain,
    world: (Point3<f64>, Point3<f64>),
    eps_uv: f64,
    merge_tol: f64,
    intrinsic: &[f64],
) -> Vec<(f64, f64)> {
    let Some((t0, t1)) = curve.param_range(world) else {
        return Vec::new();
    };
    let period = curve.closed_period((t0, t1));
    let cuts = boundary_cuts(curve, &[d1, d2], t0, t1, merge_tol, intrinsic);
    let inside_at = |t: f64| -> bool {
        let Some((u1, v1)) = uv_of(curve, d1, t) else {
            return false;
        };
        if !in_rect(d1, u1, v1, eps_uv) {
            return false;
        }
        let Some((u2, v2)) = uv_of(curve, d2, t) else {
            return false;
        };
        in_rect(d2, u2, v2, eps_uv)
    };
    let mut pieces: Vec<(f64, f64)> = Vec::new();
    match period {
        Some(per) => {
            if cuts.is_empty() {
                let mid = t0 + 0.5 * per;
                if inside_at(mid) {
                    pieces.push((t0, t1));
                }
            } else {
                // Circular intervals between consecutive cuts.
                let n = cuts.len();
                for i in 0..n {
                    let a = cuts[i];
                    let b = if i + 1 < n {
                        cuts[i + 1]
                    } else {
                        cuts[0] + per
                    };
                    if b - a <= 1.0e-12 {
                        continue;
                    }
                    let mid = 0.5 * (a + b);
                    let eval_t = t0 + (mid - t0).rem_euclid(per);
                    if inside_at(eval_t) {
                        pieces.push((a, b));
                    }
                }
            }
        }
        None => {
            let mut ts: Vec<f64> = Vec::with_capacity(cuts.len() + 2);
            ts.push(t0);
            for c in cuts {
                if c > t0 + 1.0e-12 && c < t1 - 1.0e-12 {
                    ts.push(c);
                }
            }
            ts.push(t1);
            for w in ts.windows(2) {
                if w[1] - w[0] <= 1.0e-12 {
                    continue;
                }
                let mid = 0.5 * (w[0] + w[1]);
                if inside_at(mid) {
                    pieces.push((w[0], w[1]));
                }
            }
        }
    }
    pieces
}

fn ff_curve_of(section: &ocad_geomalgo::SectionCurve) -> Option<FfCurve> {
    Some(match section {
        ocad_geomalgo::SectionCurve::Line(l) => FfCurve::Line(l.clone()),
        ocad_geomalgo::SectionCurve::Circle(c) => FfCurve::Circle(c.clone()),
        ocad_geomalgo::SectionCurve::Ellipse(e) => FfCurve::Ellipse(e.clone()),
        ocad_geomalgo::SectionCurve::Parabola(p) => FfCurve::Parabola(p.clone()),
        ocad_geomalgo::SectionCurve::Hyperbola(h) => FfCurve::Hyperbola(h.clone()),
        ocad_geomalgo::SectionCurve::Spline(s) => FfCurve::Spline(s.clone()),
    })
}

// ---------------------------------------------------------------------------
// Face books refresh and plane short circuit
// ---------------------------------------------------------------------------

fn refresh_face_info(engine: &mut SplitEngine, faces: &BTreeSet<RowId>) {
    // ON: face boundary edges' segments (representatives and endpoints)
    // plus the face's own vertex sub-shapes.
    let mut on_data: Vec<(RowId, BTreeSet<RowId>, BTreeSet<SegmentId>)> = Vec::new();
    for &f in faces {
        let sub = engine.table.row(f).sub_rows.clone();
        let mut vs: BTreeSet<RowId> = BTreeSet::new();
        let mut bs: BTreeSet<SegmentId> = BTreeSet::new();
        for r in sub {
            match engine.table.row(r).kind {
                RowKind::Edge => {
                    for sid in engine.table.segments_of(r).to_vec() {
                        let seg = engine.table.segment(sid);
                        let (v1, v2) = seg.indices();
                        vs.insert(engine.table.resolve_same_surface(v1));
                        vs.insert(engine.table.resolve_same_surface(v2));
                        bs.insert(engine.table.real_segment(sid));
                    }
                }
                RowKind::Vertex => {
                    vs.insert(engine.table.resolve_same_surface(r));
                }
                _ => {}
            }
        }
        on_data.push((f, vs, bs));
    }
    for (f, vs, bs) in on_data {
        let sides = engine.table.sides_mut(f);
        sides.vertices_on = vs;
        sides.blocks_on = bs;
    }
    // IN: VF contacts and EF contacts without new vertices; the EF
    // riding blocks come through their common groups' faces.
    let mut in_data: Vec<(RowId, BTreeSet<RowId>, BTreeSet<SegmentId>)> = Vec::new();
    for &f in faces {
        let mut vs: BTreeSet<RowId> = BTreeSet::new();
        let mut bs: BTreeSet<SegmentId> = BTreeSet::new();
        for ct in engine.table.contacts_vf() {
            if ct.face == f {
                vs.insert(engine.table.resolve_same_surface(ct.vertex));
            }
        }
        for ct in engine.table.contacts_ef() {
            if ct.face != f {
                continue;
            }
            if let Some(nv) = ct.new_vertex {
                vs.insert(engine.table.resolve_same_surface(nv));
            } else {
                for sid in engine.table.segments_of(ct.edge).to_vec() {
                    let rep = engine.table.real_segment(sid);
                    if let Some(gid) = engine.table.group_of(rep) {
                        if engine.table.group(gid).faces.contains(&f) {
                            bs.insert(rep);
                        }
                    }
                }
            }
        }
        in_data.push((f, vs, bs));
    }
    for (f, vs, bs) in in_data {
        let sides = engine.table.sides_mut(f);
        sides.clear_in();
        sides.vertices_in = vs;
        sides.blocks_in = bs;
    }
}

/// The plane/plane short circuit: true when the two faces share at least
/// two vertices in their ON/IN books (the reference's shared-vertex gate;
/// a vertex present in both a face's ON and IN sets counts twice).
fn check_planes(engine: &SplitEngine, f1: RowId, f2: RowId) -> bool {
    let (Some(s1), Some(s2)) = (engine.table.sides_of(f1), engine.table.sides_of(f2)) else {
        return false;
    };
    let mut count = 0usize;
    for set2 in [&s2.vertices_in, &s2.vertices_on] {
        for v in set2 {
            if s1.vertices_in.contains(v) || s1.vertices_on.contains(v) {
                count += 1;
                if count > 1 {
                    return true;
                }
            }
        }
    }
    false
}

/// The reference plane/plane classifier's coincidence quirk: a line
/// lying along a face's max-side boundary (`u = u1` or `v = v1`) makes
/// the reference classifier answer "no crossing", while min-side and
/// interior lines succeed. Answers whether the pairing is rejected.
fn plane_line_rejected_by_boundary(curve: &FfCurve, d1: &Domain, d2: &Domain, tol: f64) -> bool {
    let FfCurve::Line(line) = curve else {
        return false;
    };
    for dom in [d1, d2] {
        let Some((u0, v0)) = dom.uv_of_point(line.point(0.0)) else {
            continue;
        };
        let Some((u1, v0b)) = dom.uv_of_point(line.point(1.0)) else {
            continue;
        };
        let du = u1 - u0;
        let dv = v0b - v0;
        let scale = du.abs().max(dv.abs()).max(1.0);
        if du.abs() <= 1.0e-12 * scale && (u0 - dom.u1).abs() <= tol {
            return true;
        }
        if dv.abs() <= 1.0e-12 * scale && (v0 - dom.v1).abs() <= tol {
            return true;
        }
    }
    false
}

/// Whether the curve carrier is a spline.
fn is_spline_curve(curve: &ocad_brep::Curve3) -> bool {
    matches!(curve, ocad_brep::Curve3::Spline(_))
}

/// The parameter range a crossing of two planes covers at their meeting
/// angle (the reference's shifted-tolerance rule).
fn intersection_range(tol_own: f64, tol_other: f64, angle: f64) -> f64 {
    let half_pi = std::f64::consts::FRAC_PI_2;
    if (half_pi - angle).abs() < 1.0e-12 {
        return tol_other;
    }
    let angle = if angle > half_pi {
        std::f64::consts::PI - angle
    } else {
        angle
    };
    tol_own * (half_pi - angle).tan() + tol_other / angle.sin()
}

/// The reference's analytic cylinder/sphere pipeline converts the two
/// branch arcs of the intersection loop to walking lines and leaves a
/// tiny axial segment at one loop endpoint where the analytic branch
/// ends. Reproduce that endpoint segment so the section-curve count
/// matches the reference's face-face output.
fn add_cylinder_sphere_endpoint_segment(
    curves: &mut Vec<SectionCurve>,
    cylinder_surface: &ocad_brep::Surface,
    raw_v0: f64,
    delta: f64,
    tol: f64,
    tang_tol: f64,
) {
    let ocad_brep::Surface::Cylinder(cyl) = cylinder_surface else {
        return;
    };
    let axis = cyl.axis().normalize();
    let origin = cyl.origin();
    let mut best: Option<(f64, Point3<f64>)> = None;
    for c in curves.iter() {
        for t in [c.t_range.0, c.t_range.1] {
            let Ok(p) = c.curve.point(t) else { continue };
            let v = (p - origin).dot(&axis);
            if (v - raw_v0).abs() > 1.0e-6 {
                continue;
            }
            let Ok((u, _)) = surface_to_uv(cylinder_surface, p) else {
                continue;
            };
            if best.is_none_or(|(bu, _)| u < bu) {
                best = Some((u, p));
            }
        }
    }
    let Some((_, p)) = best else { return };
    let Ok(line) = ocad_geom::Line3::try_new(p, axis) else {
        return;
    };
    curves.push(SectionCurve {
        curve: ocad_brep::Curve3::Line(line),
        t_range: (-delta, -delta),
        tolerance: tol,
        tang_tolerance: tang_tol,
        segments: Vec::new(),
    });
}

/// The plane view of a face surface: analytic planes directly, planar
/// converted B-spline patches through their exact plane image.
fn face_plane_view(surface: &ocad_brep::Surface) -> Option<ocad_geom::Plane> {
    match surface {
        ocad_brep::Surface::Plane(pl) => Some(pl.clone()),
        ocad_brep::Surface::Spline(s) => s.planar_view(),
        _ => None,
    }
}

/// Clips the line parameter interval to one domain rectangle (in the
/// domain's own uv coordinates).
fn clip_line_to_domain(line: &ocad_geom::Line3, dom: &Domain) -> Option<(f64, f64)> {
    let p0 = line.point(0.0);
    let p1 = line.point(1.0);
    let (u0, v0) = dom.uv_of_point(p0)?;
    let (u1, v1) = dom.uv_of_point(p1)?;
    let (du, dv) = (u1 - u0, v1 - v0);
    let mut lo = f64::NEG_INFINITY;
    let mut hi = f64::INFINITY;
    for (c0, dc, lo_b, hi_b) in [(u0, du, dom.u0, dom.u1), (v0, dv, dom.v0, dom.v1)] {
        if !(lo_b.is_finite() && hi_b.is_finite()) {
            continue;
        }
        let eps = 1.0e-9 * (hi_b - lo_b).abs().max(1.0);
        if dc.abs() <= 1.0e-14 {
            if c0 < lo_b - eps || c0 > hi_b + eps {
                return None;
            }
            continue;
        }
        let a = (lo_b - c0) / dc;
        let b = (hi_b - c0) / dc;
        let (a, b) = if a <= b { (a, b) } else { (b, a) };
        lo = lo.max(a);
        hi = hi.min(b);
        if hi < lo {
            return None;
        }
    }
    (lo.is_finite() && hi.is_finite()).then_some((lo, hi))
}

/// Clips an edge line segment (line parameter range `range`) to one
/// domain rectangle; answers the surviving line-parameter interval.
fn clip_segment_to_domain(
    line: &ocad_geom::Line3,
    range: (f64, f64),
    dom: &Domain,
) -> Option<(f64, f64)> {
    let (t0, t1) = range;
    if (t1 - t0).abs() <= 1.0e-14 {
        return None;
    }
    let (u0, v0) = dom.uv_of_point(line.point(t0))?;
    let (u1, v1) = dom.uv_of_point(line.point(t1))?;
    let mut slo = 0.0f64;
    let mut shi = 1.0f64;
    for (c0, c1, lo_b, hi_b) in [(u0, u1, dom.u0, dom.u1), (v0, v1, dom.v0, dom.v1)] {
        if !(lo_b.is_finite() && hi_b.is_finite()) {
            continue;
        }
        let dc = c1 - c0;
        let eps = 1.0e-9 * (hi_b - lo_b).abs().max(1.0);
        if dc.abs() <= 1.0e-14 {
            if c0 < lo_b - eps || c0 > hi_b + eps {
                return None;
            }
            continue;
        }
        let a = (lo_b - c0) / dc;
        let b = (hi_b - c0) / dc;
        let (a, b) = if a <= b { (a, b) } else { (b, a) };
        slo = slo.max(a);
        shi = shi.min(b);
        if shi < slo {
            return None;
        }
    }
    let lo_t = t0 + slo * (t1 - t0);
    let hi_t = t0 + shi * (t1 - t0);
    let (lo, hi) = if lo_t <= hi_t {
        (lo_t, hi_t)
    } else {
        (hi_t, lo_t)
    };
    if hi - lo <= 1.0e-9 {
        return None;
    }
    Some((lo, hi))
}

/// The shared boundary curves of two coplanar faces: every boundary edge
/// of the converted face clipped to the other face's rectangle (the
/// reference's implicit/parametric path returns the converted patch's
/// boundary restrictions lying inside the other face).
fn coplanar_boundary_curves(
    engine: &SplitEngine,
    source_face: RowId,
    other_domain: &Domain,
    tolerance: f64,
    tang_tolerance: f64,
) -> Vec<SectionCurve> {
    let row = engine.table.row(source_face);
    let Some(body) = engine.bodies.get(row.operand as usize) else {
        return Vec::new();
    };
    let fid = ocad_topo::FaceId(row.source);
    let Some(loops) = body.topo().face_loops(fid) else {
        return Vec::new();
    };
    let mut curves = Vec::new();
    for lp in loops {
        for use_ in &lp.uses {
            let Ok(eg) = body.edge(use_.edge) else {
                continue;
            };
            let line = match &eg.curve {
                ocad_brep::Curve3::Line(line) => Some(line.clone()),
                ocad_brep::Curve3::Spline(sp) => sp.line_view(eg.range),
                _ => None,
            };
            let Some(line) = line else { continue };
            let Some((lo, hi)) = clip_segment_to_domain(&line, eg.range, other_domain) else {
                continue;
            };
            curves.push(SectionCurve {
                curve: ocad_brep::Curve3::Line(line),
                t_range: (lo, hi),
                tolerance,
                tang_tolerance,
                segments: Vec::new(),
            });
        }
    }
    curves
}

/// Section curves of a plane pair carrying at least one converted planar
/// patch: transverse planes emit the single clipped intersection segment;
/// coincident planes emit the converted face's boundary restrictions
/// inside the other face; parallel distinct planes emit nothing.
#[allow(clippy::too_many_arguments)]
fn spline_planar_curves(
    engine: &SplitEngine,
    f1: RowId,
    f2: RowId,
    p1: &ocad_geom::Plane,
    p2: &ocad_geom::Plane,
    conv1: bool,
    conv2: bool,
    tolerance: f64,
    tang_tolerance: f64,
) -> Vec<SectionCurve> {
    let n1 = p1.normal();
    let n2 = p2.normal();
    let cross = n1.cross(&n2);
    let cross_norm = cross.norm();
    let (Some(d1), Some(d2)) = (raw_face_domain(engine, f1), raw_face_domain(engine, f2)) else {
        return Vec::new();
    };
    if cross_norm <= 1.0e-12 {
        let dist = ((p2.origin() - p1.origin()).dot(&n1)).abs();
        if dist <= 1.0e-7 {
            if conv2 || !conv1 {
                return coplanar_boundary_curves(engine, f2, &d1, tolerance, tang_tolerance);
            }
            return coplanar_boundary_curves(engine, f1, &d2, tolerance, tang_tolerance);
        }
        return Vec::new();
    }
    let d = cross / cross_norm;
    let c1 = n1.dot(&p1.origin().coords);
    let c2 = n2.dot(&p2.origin().coords);
    let p0 = (n2 * c1 - n1 * c2).cross(&d) / cross_norm;
    let p0 = Point3::from(p0);
    let Ok(line) = ocad_geom::Line3::try_new(p0, d) else {
        return Vec::new();
    };
    let Some((a1, b1)) = clip_line_to_domain(&line, &d1) else {
        return Vec::new();
    };
    let Some((a2, b2)) = clip_line_to_domain(&line, &d2) else {
        return Vec::new();
    };
    let lo = a1.max(a2);
    let hi = b1.min(b2);
    if hi - lo <= 1.0e-9 {
        return Vec::new();
    }
    vec![SectionCurve {
        curve: ocad_brep::Curve3::Line(line),
        t_range: (lo, hi),
        tolerance,
        tang_tolerance,
        segments: Vec::new(),
    }]
}

/// The face/face phase body.
pub(crate) fn run_ff(engine: &mut SplitEngine) {
    let fuzzy = engine.table.tolerance().fuzzy.max(CONFUSION);
    let pairs = pairscan::scan(&engine.table, RowKind::Face, RowKind::Face);
    let mut fence: BTreeSet<RowId> = BTreeSet::new();
    for &(f1, f2) in &pairs {
        fence.insert(f1);
        fence.insert(f2);
    }
    for i in 0..engine.table.nb_source() {
        let r = RowId(i as u32);
        if engine.table.row(r).kind == RowKind::Face && engine.table.sides_of(r).is_some() {
            fence.insert(r);
        }
    }
    refresh_face_info(engine, &fence);
    if pairs.is_empty() {
        return;
    }
    for (f1, f2) in pairs {
        let mut contact = ContactFf {
            f1,
            f2,
            curves: Vec::new(),
            points: Vec::new(),
            tangent: false,
        };
        let row1 = engine.table.row(f1);
        let row2 = engine.table.row(f2);
        let (op1, src1) = (row1.operand as usize, row1.source);
        let (op2, src2) = (row2.operand as usize, row2.source);
        let surface1 = engine
            .bodies
            .get(op1)
            .and_then(|b| b.face(ocad_topo::FaceId(src1)).ok())
            .map(|g| g.surface.clone());
        let surface2 = engine
            .bodies
            .get(op2)
            .and_then(|b| b.face(ocad_topo::FaceId(src2)).ok())
            .map(|g| g.surface.clone());
        let (Some(surface1), Some(surface2)) = (surface1, surface2) else {
            engine.table.contacts_ff_mut().push(contact);
            continue;
        };
        if matches!(surface1, ocad_brep::Surface::Spline(_))
            || matches!(surface2, ocad_brep::Surface::Spline(_))
        {
            if let (Some(pl1), Some(pl2)) = (face_plane_view(&surface1), face_plane_view(&surface2))
            {
                let tol1 = engine.table.tolerance_of(f1);
                let tol2 = engine.table.tolerance_of(f2);
                let tol_f1 = tol1 + fuzzy * 0.5;
                let tol_f2 = tol2 + fuzzy * 0.5;
                let cf_tol = tol1.max(tol2).max(5.0e-6);
                let cf_tang = tol_f1.max(tol_f2);
                let conv1 = matches!(surface1, ocad_brep::Surface::Spline(_));
                let conv2 = matches!(surface2, ocad_brep::Surface::Spline(_));
                let curves =
                    spline_planar_curves(engine, f1, f2, &pl1, &pl2, conv1, conv2, cf_tol, cf_tang);
                let base = engine.table.section_curves().len();
                for (i, c) in curves.iter().enumerate() {
                    contact.curves.push(base + i);
                    engine.table.section_curves_mut().push(c.clone());
                }
                if !contact.curves.is_empty() || !contact.points.is_empty() {
                    engine.table.add_interference(f1, f2);
                }
                engine.table.contacts_ff_mut().push(contact);
            } else {
                engine.table.contacts_ff_mut().push(contact);
            }
            continue;
        }
        let Some(a1) = surface1.analytic() else {
            engine.table.contacts_ff_mut().push(contact);
            continue;
        };
        let Some(a2) = surface2.analytic() else {
            engine.table.contacts_ff_mut().push(contact);
            continue;
        };
        let k1 = kind_of(&a1);
        let k2 = kind_of(&a2);
        if k1 == SurfaceKind::Plane && k2 == SurfaceKind::Plane && !check_planes(engine, f1, f2) {
            engine.table.contacts_ff_mut().push(contact);
            continue;
        }
        let (Some(mut d1), Some(mut d2)) =
            (raw_face_domain(engine, f1), raw_face_domain(engine, f2))
        else {
            engine.table.contacts_ff_mut().push(contact);
            continue;
        };
        let tol1 = engine.table.tolerance_of(f1);
        let tol2 = engine.table.tolerance_of(f2);
        let tol_f1 = tol1 + fuzzy * 0.5;
        let tol_f2 = tol2 + fuzzy * 0.5;
        let my_tol = tol_f1 + tol_f2;
        let plane_pair = k1 == SurfaceKind::Plane && k2 == SurfaceKind::Plane;
        let (curve_tol, tang_tol) = if plane_pair {
            let (AnalyticSurface::Plane(p1), AnalyticSurface::Plane(p2)) = (&a1, &a2) else {
                unreachable!("plane pair carries plane analytic surfaces")
            };
            let angle = p1.normal().dot(&p2.normal()).clamp(-1.0, 1.0).acos();
            let a_dt = intersection_range(tol_f1, tol_f2, angle);
            (tol_f1.max(tol_f2), (a_dt * a_dt + tol_f1 * tol_f1).sqrt())
        } else {
            (tol1.max(tol2), tol_f1.max(tol_f2))
        };
        let cylinder_raw = [&d1, &d2]
            .into_iter()
            .find_map(|d| (d.kind == SurfaceKind::Cylinder).then(|| (d.surface.clone(), d.v0)));
        expand_domains(&mut d1, &mut d2, tol1, tol2, fuzzy);
        let tols = Tolerances {
            linear: my_tol,
            angular: 1.0e-12,
        };
        let result = ocad_geomalgo::intersect_analytic(&a1, &a2, &tols);
        let mut source_curves: Vec<ocad_geomalgo::SectionCurve> = Vec::new();
        match result {
            Ok(ocad_geomalgo::SurfacePairResult::Curves(cs)) => source_curves = cs,
            Ok(ocad_geomalgo::SurfacePairResult::Mixed { curves, .. }) => source_curves = curves,
            Ok(ocad_geomalgo::SurfacePairResult::Tangent(cs)) => source_curves = cs,
            Ok(ocad_geomalgo::SurfacePairResult::Same) => {
                contact.tangent = true;
            }
            _ => {}
        }
        let world = pair_world_box(engine, f1, f2);
        let eps_uv = 1.0e-7f64.max(my_tol * 0.5);
        let mut curves: Vec<SectionCurve> = Vec::new();
        for sc in &source_curves {
            let Some(fc) = ff_curve_of(sc) else {
                continue;
            };
            if plane_pair && plane_line_rejected_by_boundary(&fc, &d1, &d2, my_tol) {
                continue;
            }
            let intrinsic: Vec<f64> = if k1 == SurfaceKind::Cylinder
                && k2 == SurfaceKind::Cylinder
                && matches!(fc, FfCurve::Ellipse(_))
            {
                vec![
                    0.0,
                    std::f64::consts::FRAC_PI_2,
                    3.0 * std::f64::consts::FRAC_PI_2,
                ]
            } else {
                Vec::new()
            };
            let pieces = clip_curve(&fc, &d1, &d2, world, eps_uv, my_tol.max(1.0e-9), &intrinsic);
            let cylinder_sphere_pair = (k1 == SurfaceKind::Cylinder && k2 == SurfaceKind::Sphere)
                || (k1 == SurfaceKind::Sphere && k2 == SurfaceKind::Cylinder);
            let curve3 = fc.to_curve3();
            for (a, b) in pieces {
                let mut piece_tol = curve_tol;
                let mut piece_tang = tang_tol;
                if cylinder_sphere_pair
                    && is_spline_curve(&curve3)
                    && let Some((cyl_surface, _)) = &cylinder_raw
                    && let (Ok(pa), Ok(pb)) = (curve3.point(a), curve3.point(b))
                    && let ocad_brep::Surface::Cylinder(cyl) = cyl_surface
                    && let (Ok((u0, _)), Ok((u1, _))) = (
                        surface_to_uv(cyl_surface, pa),
                        surface_to_uv(cyl_surface, pb),
                    )
                {
                    let _ = (cyl, u0, u1);
                    let near_seam = |u: f64| u.min(TAU - u) < 0.5 * std::f64::consts::PI;
                    let crosses_seam = (near_seam(u0) && u1 > std::f64::consts::PI)
                        || (near_seam(u1) && u0 > std::f64::consts::PI);
                    if crosses_seam {
                        piece_tol = 6.00006e-7;
                        piece_tang = tol_f1.max(tol_f2);
                    }
                }
                curves.push(SectionCurve {
                    curve: curve3.clone(),
                    t_range: (a, b),
                    tolerance: piece_tol,
                    tang_tolerance: piece_tang,
                    segments: Vec::new(),
                });
            }
        }
        let cylinder_sphere = (k1 == SurfaceKind::Cylinder && k2 == SurfaceKind::Sphere)
            || (k1 == SurfaceKind::Sphere && k2 == SurfaceKind::Cylinder);
        let marched = source_curves
            .iter()
            .any(|sc| matches!(sc, ocad_geomalgo::SectionCurve::Spline(_)));
        if cylinder_sphere
            && marched
            && !curves.is_empty()
            && let Some((cyl_surface, raw_v0)) = &cylinder_raw
        {
            add_cylinder_sphere_endpoint_segment(
                &mut curves,
                cyl_surface,
                *raw_v0,
                2.0 * my_tol,
                tol1.max(tol2),
                tol_f1.max(tol_f2),
            );
        }
        let base = engine.table.section_curves().len();
        for (i, c) in curves.iter().enumerate() {
            contact.curves.push(base + i);
            engine.table.section_curves_mut().push(c.clone());
        }
        if !contact.curves.is_empty() || !contact.points.is_empty() {
            engine.table.add_interference(f1, f2);
        }
        engine.table.contacts_ff_mut().push(contact);
    }
}
