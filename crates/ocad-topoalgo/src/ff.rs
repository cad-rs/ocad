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

use std::collections::{BTreeSet, HashMap};
use std::f64::consts::TAU;

use nalgebra::Point3;
use ocad_brep::Curve3;
use ocad_geom::AnalyticSurface;
use ocad_math::Tolerances;

use crate::domain::{geometric_plane, line_view, plane_view, surface_to_uv, surface_to_uv_seeded};
use crate::engine::SplitEngine;
use crate::ledger::{ContactFf, RowId, RowKind, SectionCurve, SegmentId};
use crate::pairscan;
use crate::resolution::surface_resolution;
use crate::shrink::CONFUSION;

/// The rectangular parameter domain of one face.
#[derive(Debug, Clone)]
struct Domain {
    surface: ocad_brep::Surface,
    kind: SurfaceKind,
    u0: f64,
    u1: f64,
    v0: f64,
    v1: f64,
    u_periodic: bool,
    v_periodic: bool,
    boundary_arcs: Vec<Vec<(f64, f64)>>,
}

impl Domain {
    /// The turn after which an extruded wall on a closed basis repeats.
    fn wall_period(&self) -> Option<f64> {
        matches!(self.surface, ocad_brep::Surface::Extrusion(_))
            .then(|| crate::projection::surface_periods(&self.surface).0)
            .filter(|turn| *turn > 0.0)
    }

    fn uv_of_point(&self, p: Point3<f64>) -> Option<(f64, f64)> {
        self.uv_of_point_seeded(p, None)
    }

    fn uv_of_point_seeded(&self, p: Point3<f64>, seed: Option<(f64, f64)>) -> Option<(f64, f64)> {
        let (mut u, mut v) = surface_to_uv_seeded(&self.surface, p, seed).ok()?;
        let wrap = |mut x: f64, lo: f64, hi: f64| -> f64 {
            if x < lo - 1.0e-9 || x > hi + 1.0e-9 {
                let mid = 0.5 * (lo + hi);
                let mut best: Option<f64> = None;
                for turns in -2..=2 {
                    let cand = x + f64::from(turns) * TAU;
                    if cand >= lo - 1.0e-9
                        && cand <= hi + 1.0e-9
                        && best.is_none_or(|b| (cand - mid).abs() < (b - mid).abs())
                    {
                        best = Some(cand);
                    }
                }
                if let Some(cand) = best {
                    x = cand;
                }
            }
            x
        };
        if !self.u_periodic
            && matches!(
                self.surface,
                ocad_brep::Surface::Cylinder(_)
                    | ocad_brep::Surface::Cone(_)
                    | ocad_brep::Surface::Sphere(_)
                    | ocad_brep::Surface::Torus(_)
                    | ocad_brep::Surface::Revolution(_)
            )
        {
            u = wrap(u, self.u0, self.u1);
        }
        if !self.v_periodic && matches!(self.surface, ocad_brep::Surface::Torus(_)) {
            v = wrap(v, self.v0, self.v1);
        }
        Some((u, v))
    }
}

/// Per-face evaluation cache shared across all pair marches against the
/// same carrier: the seed lattice and early walk samples repeat across
/// pairs, so point and derivative evaluation runs once per parameter.
type EvalKey = (u64, u64);
type EvalValue = (Point3<f64>, nalgebra::Vector3<f64>, nalgebra::Vector3<f64>);

#[derive(Default)]
struct SurfaceEvalCache {
    points: std::cell::RefCell<std::collections::BTreeMap<EvalKey, Point3<f64>>>,
    evals: std::cell::RefCell<std::collections::BTreeMap<EvalKey, EvalValue>>,
}

impl SurfaceEvalCache {
    fn point(&self, u: f64, v: f64) -> Option<Point3<f64>> {
        self.points
            .borrow()
            .get(&(u.to_bits(), v.to_bits()))
            .copied()
    }

    fn eval(&self, u: f64, v: f64) -> Option<EvalValue> {
        self.evals
            .borrow()
            .get(&(u.to_bits(), v.to_bits()))
            .copied()
    }

    fn insert_point(&self, u: f64, v: f64, p: Point3<f64>) {
        self.points
            .borrow_mut()
            .insert((u.to_bits(), v.to_bits()), p);
    }

    fn insert_eval(
        &self,
        u: f64,
        v: f64,
        p: Point3<f64>,
        du: nalgebra::Vector3<f64>,
        dv: nalgebra::Vector3<f64>,
    ) {
        let key = (u.to_bits(), v.to_bits());
        self.evals.borrow_mut().insert(key, (p, du, dv));
        self.points.borrow_mut().insert(key, p);
    }
}

/// Parametric view of a B-rep surface face for the marching tiers.
struct FfPort<'a> {
    surface: &'a ocad_brep::Surface,
    win: ((f64, f64), (f64, f64)),
    caller_window: bool,
    eval_cache: Option<&'a SurfaceEvalCache>,
    boundary_arcs: Vec<Vec<(f64, f64)>>,
}

impl<'a> FfPort<'a> {
    fn new(
        surface: &'a ocad_brep::Surface,
        dom: &Domain,
        eval_cache: Option<&'a SurfaceEvalCache>,
    ) -> Self {
        Self {
            surface,
            win: ((dom.u0, dom.u1), (dom.v0, dom.v1)),
            caller_window: true,
            eval_cache,
            boundary_arcs: dom.boundary_arcs.clone(),
        }
    }
}

impl ocad_geomalgo::ParamSurface for FfPort<'_> {
    fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, ocad_geom::GeomError> {
        if let Some(cache) = self.eval_cache
            && let Some(p) = cache.point(u, v)
        {
            return Ok(p);
        }
        let p = self
            .surface
            .point(u, v)
            .map_err(|_| ocad_geom::GeomError::OutOfDomain)?;
        if let Some(cache) = self.eval_cache {
            cache.insert_point(u, v, p);
        }
        Ok(p)
    }

    fn derivatives(
        &self,
        u: f64,
        v: f64,
    ) -> Result<(nalgebra::Vector3<f64>, nalgebra::Vector3<f64>), ocad_geom::GeomError> {
        if let Some(cache) = self.eval_cache
            && let Some((_, du, dv)) = cache.eval(u, v)
        {
            return Ok((du, dv));
        }
        let (du, dv) = self
            .surface
            .derivatives(u, v)
            .map_err(|_| ocad_geom::GeomError::OutOfDomain)?;
        Ok((du, dv))
    }

    fn point_and_derivatives(&self, u: f64, v: f64) -> Result<EvalValue, ocad_geom::GeomError> {
        if let Some(cache) = self.eval_cache
            && let Some(eval) = cache.eval(u, v)
        {
            return Ok(eval);
        }
        let (p, du, dv) = self
            .surface
            .point_and_derivatives(u, v)
            .map_err(|_| ocad_geom::GeomError::OutOfDomain)?;
        if let Some(cache) = self.eval_cache {
            cache.insert_eval(u, v, p, du, dv);
        }
        Ok((p, du, dv))
    }

    fn window(&self) -> ((f64, f64), (f64, f64)) {
        self.win
    }

    fn anchor(&self) -> Point3<f64> {
        let mid = |(lo, hi): (f64, f64)| {
            if lo.is_finite() && hi.is_finite() {
                0.5 * (lo + hi)
            } else {
                0.0
            }
        };
        let u = mid(self.win.0);
        let v = mid(self.win.1);
        self.point(u, v).unwrap_or(Point3::origin())
    }

    fn extent_hint(&self) -> f64 {
        let anchor = self.anchor();
        let ((u0, u1), (v0, v1)) = self.win;
        let at = |t: f64, lo: f64, hi: f64| {
            if lo.is_finite() && hi.is_finite() {
                lo + (hi - lo) * t
            } else {
                0.0
            }
        };
        let mut reach = 1.0f64;
        for i in 0..=4 {
            for j in 0..=4 {
                if let Ok(p) = self.point(at(i as f64 / 4.0, u0, u1), at(j as f64 / 4.0, v0, v1)) {
                    reach = reach.max((p - anchor).norm());
                }
            }
        }
        reach
    }

    fn is_spline(&self) -> bool {
        matches!(self.surface, ocad_brep::Surface::Spline(_))
    }

    fn has_caller_window(&self) -> bool {
        self.caller_window
    }

    fn is_face_window(&self) -> bool {
        true
    }

    fn mesh_counts(&self) -> Option<(usize, usize)> {
        Some((15, 15))
    }

    fn seed_sample_counts(&self, window: ((f64, f64), (f64, f64))) -> (usize, usize) {
        self.surface.domain_sample_counts(window)
    }

    fn patch_lines(&self) -> Option<[Vec<f64>; 2]> {
        let ocad_brep::Surface::Spline(spline) = self.surface else {
            return None;
        };
        Some([spline.knots_u(), spline.knots_v()].map(|knots| {
            let mut lines = knots.to_vec();
            lines.dedup();
            lines
        }))
    }

    fn boundary_arcs(&self) -> Vec<Vec<(f64, f64)>> {
        self.boundary_arcs.clone()
    }

    fn u_resolution(&self, r3d: f64) -> f64 {
        surface_resolution(self.surface, self.win, r3d).0
    }

    fn v_resolution(&self, r3d: f64) -> f64 {
        surface_resolution(self.surface, self.win, r3d).1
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
    if let Some(line) = line_view(curve) {
        let (ua, va) = to_uv(line.point(range.0));
        let (ub, vb) = to_uv(line.point(range.1));
        add(ua, va);
        add(ub, vb);
    } else if let ocad_brep::Curve3::Circle(c) = curve
        && (range.1 - range.0).abs() >= TAU - 1.0e-7
    {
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
    } else {
        let mut samples = Vec::with_capacity(65);
        for i in 0..=64 {
            let t = crate::projection::parameter_at(range, i, 64);
            let Ok(p) = curve.point(t) else {
                return false;
            };
            let (u, v) = to_uv(p);
            samples.push((t, (u, v)));
            add(u, v);
        }
        for (u, v) in crate::projection::boundary_turns(&samples, (0.0, 0.0), |t, _| {
            curve.point(t).ok().map(to_uv)
        }) {
            add(u, v);
        }
    }
    true
}

/// The whole run of a turned surface's meridian, where that closes on itself
/// and the face's outline passes the place it does: the samples on either side
/// stop short of it, or come back as its beginning.
fn meridian_passed(surface: &ocad_brep::Surface, arcs: &[Vec<(f64, f64)>]) -> Option<(f64, f64)> {
    let ocad_brep::Surface::Revolution(turned) = surface else {
        return None;
    };
    let (lo, hi) = turned.v_domain();
    let half = 0.5 * (hi - lo);
    let jumps = |w: &[(f64, f64)]| (w[1].1 - w[0].1).abs() > half;
    if !half.is_finite() || !arcs.iter().any(|arc| arc.windows(2).any(jumps)) {
        return None;
    }
    let ends = turned.basis.point(lo).ok().zip(turned.basis.point(hi).ok());
    ends.filter(|(a, b)| (a - b).norm() <= ocad_kernel::precision::LINEAR)?;
    Some((lo, hi))
}

/// The raw parameter domain of a face (before the reference solver's
/// domain adjustments).
fn raw_face_domain(engine: &SplitEngine, face_row: RowId) -> Option<Domain> {
    let row = engine.table.row(face_row);
    let body = engine.row_body(face_row)?;
    let fid = ocad_topo::FaceId(row.source);
    let geo = body.face(fid).ok()?;
    let canonical_surface = plane_view(&geo.surface)
        .map(ocad_brep::Surface::Plane)
        .unwrap_or_else(|| geo.surface.clone());
    if !matches!(
        canonical_surface,
        ocad_brep::Surface::Spline(_)
            | ocad_brep::Surface::Revolution(_)
            | ocad_brep::Surface::Extrusion(_)
            | ocad_brep::Surface::Offset(_)
    ) {
        let _ = canonical_surface.analytic_primitive()?;
    }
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
            for u in &uses {
                let eg = body.edge(u.edge).ok()?;
                if !add_plane_curve_bounds(&pl, &eg.curve, eg.range, &mut bb) {
                    return None;
                }
            }
            if !bb.0.is_finite() {
                return None;
            }
            Some(Domain {
                surface: canonical_surface.clone(),
                kind,
                u0: bb.0,
                u1: bb.1,
                v0: bb.2,
                v1: bb.3,
                u_periodic: false,
                v_periodic: false,
                boundary_arcs: Vec::new(),
            })
        }
        ocad_brep::Surface::Cylinder(_)
        | ocad_brep::Surface::Cone(_)
        | ocad_brep::Surface::Sphere(_)
        | ocad_brep::Surface::Revolution(_)
            if seam || kind == SurfaceKind::Sphere =>
        {
            let mut vmin = f64::INFINITY;
            let mut vmax = f64::NEG_INFINITY;
            let mut boundary_arcs = Vec::new();
            for u in &uses {
                let eg = body.edge(u.edge).ok()?;
                let mut seed = None;
                let mut arc = Vec::with_capacity(33);
                let mut samples = Vec::with_capacity(33);
                for i in 0..=32 {
                    let t = crate::projection::parameter_at(eg.range, i, 32);
                    let p = eg.curve.point(t).ok()?;
                    let uv = surface_to_uv_seeded(&geo.surface, p, seed).ok()?;
                    seed = Some(uv);
                    arc.push(uv);
                    samples.push((t, uv));
                    let (_, v) = uv;
                    vmin = vmin.min(v);
                    vmax = vmax.max(v);
                }
                for (_, v) in crate::projection::boundary_turns(
                    &samples,
                    crate::projection::surface_periods(&geo.surface),
                    |t, near| {
                        let p = eg.curve.point(t).ok()?;
                        surface_to_uv_seeded(&geo.surface, p, Some(near)).ok()
                    },
                ) {
                    vmin = vmin.min(v);
                    vmax = vmax.max(v);
                }
                if arc.len() >= 2 {
                    boundary_arcs.push(arc);
                }
            }
            if !vmin.is_finite() {
                return None;
            }
            if let Some(whole) = meridian_passed(&geo.surface, &boundary_arcs) {
                (vmin, vmax) = whole;
            }
            Some(Domain {
                surface: geo.surface.clone(),
                kind,
                u0: 0.0,
                u1: TAU,
                v0: vmin,
                v1: vmax,
                u_periodic: true,
                v_periodic: false,
                boundary_arcs,
            })
        }
        ocad_brep::Surface::Torus(_) => {
            let (u0, u1, v0, v1, u_periodic, v_periodic) =
                torus_face_window(body, loops, &geo.surface)?;
            Some(Domain {
                surface: geo.surface.clone(),
                kind,
                u0,
                u1,
                v0,
                v1,
                u_periodic,
                v_periodic,
                boundary_arcs: Vec::new(),
            })
        }
        _ => {
            let u_periodic_surface = matches!(
                geo.surface,
                ocad_brep::Surface::Cylinder(_)
                    | ocad_brep::Surface::Cone(_)
                    | ocad_brep::Surface::Sphere(_)
                    | ocad_brep::Surface::Revolution(_)
                    | ocad_brep::Surface::Torus(_)
            );
            let mut us: Vec<f64> = Vec::new();
            let mut vmin = f64::INFINITY;
            let mut vmax = f64::NEG_INFINITY;
            let mut bb = (
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
            );
            let mut boundary_arcs = Vec::new();
            for u in &uses {
                let eg = body.edge(u.edge).ok()?;
                let mut seed = None;
                let mut arc = Vec::with_capacity(33);
                let mut samples = Vec::with_capacity(33);
                for i in 0..=32 {
                    let t = crate::projection::parameter_at(eg.range, i, 32);
                    let p = eg.curve.point(t).ok()?;
                    let (uu, vv) = surface_to_uv_seeded(&geo.surface, p, seed).ok()?;
                    seed = Some((uu, vv));
                    arc.push((uu, vv));
                    samples.push((t, (uu, vv)));
                }
                let turns = crate::projection::boundary_turns(
                    &samples,
                    crate::projection::surface_periods(&geo.surface),
                    |t, near| {
                        let p = eg.curve.point(t).ok()?;
                        surface_to_uv_seeded(&geo.surface, p, Some(near)).ok()
                    },
                );
                for &(uu, vv) in arc.iter().chain(&turns) {
                    if u_periodic_surface {
                        us.push(uu);
                        vmin = vmin.min(vv);
                        vmax = vmax.max(vv);
                    } else {
                        bb.0 = bb.0.min(uu);
                        bb.1 = bb.1.max(uu);
                        bb.2 = bb.2.min(vv);
                        bb.3 = bb.3.max(vv);
                    }
                }
                if arc.len() >= 2 {
                    boundary_arcs.push(arc);
                }
            }
            let (u0, u1, v0, v1) = if u_periodic_surface {
                if us.is_empty() || !vmin.is_finite() {
                    return None;
                }
                if let Some(whole) = meridian_passed(&geo.surface, &boundary_arcs) {
                    (vmin, vmax) = whole;
                }
                us.sort_by(f64::total_cmp);
                us.dedup_by(|a, b| (*a - *b).abs() <= 1.0e-12);
                if let Some((from, to)) =
                    crate::domain::SweptFaceDomain::longitudes_past_a_pole(body, fid)
                {
                    (from, to, vmin, vmax)
                } else if us.len() == 1 {
                    (us[0], us[0], vmin, vmax)
                } else {
                    let mut best_gap = -1.0;
                    let mut best_i = 0usize;
                    for i in 0..us.len() {
                        let next = if i + 1 < us.len() {
                            us[i + 1]
                        } else {
                            us[0] + TAU
                        };
                        let gap = next - us[i];
                        if gap > best_gap {
                            best_gap = gap;
                            best_i = i;
                        }
                    }
                    if best_gap < TAU / 4.0 {
                        (0.0, TAU, vmin, vmax)
                    } else {
                        let start = us[(best_i + 1) % us.len()];
                        let mut end = us[best_i];
                        if end < start {
                            end += TAU;
                        }
                        (start, end, vmin, vmax)
                    }
                }
            } else {
                if !bb.0.is_finite() {
                    return None;
                }
                // Samples that pass the seam of a closed surface stop short of
                // it on both sides; the face does not.
                if matches!(geo.surface, ocad_brep::Surface::Spline(_)) {
                    let (pu, pv) = crate::projection::surface_periods(&geo.surface);
                    let (u0, u1, v0, v1) = geo.surface.uv_bounds();
                    let passes = |period: f64, of: fn(&(f64, f64)) -> f64| {
                        let jumps = |w: &[(f64, f64)]| (of(&w[1]) - of(&w[0])).abs() > 0.5 * period;
                        period > 0.0 && boundary_arcs.iter().any(|arc| arc.windows(2).any(jumps))
                    };
                    if passes(pu, |uv| uv.0) {
                        (bb.0, bb.1) = (u0, u1);
                    }
                    if passes(pv, |uv| uv.1) {
                        (bb.2, bb.3) = (v0, v1);
                    }
                    for (axis, period, sides) in [(0, pu, (u0, u1)), (1, pv, (v0, v1))] {
                        if period > 0.0 {
                            boundary_arcs = boundary_arcs
                                .iter()
                                .flat_map(|arc| parted_at_seam(arc, axis, sides))
                                .collect();
                        }
                    }
                }
                (bb.0, bb.1, bb.2, bb.3)
            };
            Some(Domain {
                surface: geo.surface.clone(),
                kind,
                u0,
                u1,
                v0,
                v1,
                u_periodic: false,
                v_periodic: false,
                boundary_arcs,
            })
        }
    }
}

/// An edge's samples on a surface that closes on itself between `sides` of a
/// parameter, in parts that do not pass the seam. A sample on the seam reads
/// as either side of it, and a line from there to the next sample would cross
/// the whole surface.
fn parted_at_seam(arc: &[(f64, f64)], axis: usize, (lo, hi): (f64, f64)) -> Vec<Vec<(f64, f64)>> {
    let period = hi - lo;
    let read = |at: (f64, f64)| [at.0, at.1];
    let mut parts = Vec::new();
    let mut part: Vec<(f64, f64)> = Vec::with_capacity(arc.len());
    for &sample in arc {
        if let Some(&last) = part.last() {
            let (a, b) = (read(last), read(sample));
            let step = b[axis] - a[axis];
            if step.abs() > 0.5 * period {
                let (leaves, enters) = if step < 0.0 { (hi, lo) } else { (lo, hi) };
                let whole = step - period * step.signum();
                let share = if whole == 0.0 {
                    0.0
                } else {
                    ((leaves - a[axis]) / whole).clamp(0.0, 1.0)
                };
                let on = |side: f64| {
                    let mut at = a;
                    at[axis] = side;
                    at[1 - axis] += share * (b[1 - axis] - a[1 - axis]);
                    (at[0], at[1])
                };
                part.push(on(leaves));
                parts.push(std::mem::replace(&mut part, vec![on(enters)]));
            }
        }
        part.push(sample);
    }
    parts.push(part);
    parts.retain(|part| part.windows(2).any(|pair| pair[0] != pair[1]));
    parts
}

/// The UV window of a torus face: both torus axes are periodic, so the
/// boundary samples of each loop are unwrapped continuously and the loop
/// boxes merged in one periodic copy. A repeated seam edge or a closed
/// sweep marks the full-turn axis periodic.
fn torus_face_window(
    body: &ocad_brep::Body,
    loops: &[ocad_topo::Loop],
    surface: &ocad_brep::Surface,
) -> Option<(f64, f64, f64, f64, bool, bool)> {
    let mut loop_boxes: Vec<((f64, f64), (f64, f64))> = Vec::new();
    for bound in loops {
        let mut u_lo = f64::INFINITY;
        let mut u_hi = f64::NEG_INFINITY;
        let mut v_lo = f64::INFINITY;
        let mut v_hi = f64::NEG_INFINITY;
        let mut prev: Option<(f64, f64)> = None;
        let mut any = false;
        let mut seen_edges = BTreeSet::new();
        let mut full_u = false;
        let mut full_v = false;
        for item in &bound.uses {
            let repeated = !seen_edges.insert(item.edge);
            let Ok(geom) = body.edge(item.edge) else {
                continue;
            };
            let mut samples: Vec<(f64, f64)> = Vec::new();
            let mut places: Vec<f64> = Vec::new();
            if geom.degenerated {
                if let Some(vertex) = body.topo().edge_start(item.edge) {
                    if let Ok(p) = body.point(vertex) {
                        if let Ok(uv) = surface_to_uv(surface, p) {
                            samples.push(uv);
                        }
                    }
                }
            } else {
                let (t0, t1) = geom.range;
                let reversed = !item.sense.is_forward();
                for k in 0..=32 {
                    let frac = k as f64 / 32.0;
                    let t = if reversed {
                        t1 + (t0 - t1) * frac
                    } else {
                        t0 + (t1 - t0) * frac
                    };
                    if let Ok(p) = geom.curve.point(t) {
                        if let Ok((mut u, mut v)) = surface_to_uv(surface, p) {
                            if TAU - u < 1.0e-9 {
                                u = 0.0;
                            }
                            if TAU - v < 1.0e-9 {
                                v = 0.0;
                            }
                            samples.push((u, v));
                            places.push(t);
                        }
                    }
                }
            }
            if samples.is_empty() {
                continue;
            }
            let span = |values: &[f64]| -> f64 {
                let lo = values.iter().copied().fold(f64::INFINITY, f64::min);
                let hi = values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                hi - lo
            };
            let raw_us: Vec<f64> = samples.iter().map(|s| s.0).collect();
            let raw_vs: Vec<f64> = samples.iter().map(|s| s.1).collect();
            if repeated {
                let eps = 1.0e-7;
                if span(&raw_us) <= eps {
                    full_u = true;
                }
                if span(&raw_vs) <= eps {
                    full_v = true;
                }
            }
            let unwrap = |vals: &mut [f64], anchor: Option<f64>| {
                if let Some(anchor) = anchor {
                    vals[0] += ((anchor - vals[0]) / TAU).round() * TAU;
                }
                for k in 1..vals.len() {
                    let prev = vals[k - 1];
                    vals[k] += ((prev - vals[k]) / TAU).round() * TAU;
                }
            };
            let (mut us, mut vs) = (raw_us, raw_vs);
            unwrap(&mut us, prev.map(|q| q.0));
            unwrap(&mut vs, prev.map(|q| q.1));
            if span(&us) >= TAU - 1.0e-7 {
                full_u = true;
            }
            if span(&vs) >= TAU - 1.0e-7 {
                full_v = true;
            }
            for &u in &us {
                u_lo = u_lo.min(u);
                u_hi = u_hi.max(u);
            }
            for &v in &vs {
                v_lo = v_lo.min(v);
                v_hi = v_hi.max(v);
            }
            // The edge bows past its samples where it turns back.
            let walked: Vec<(f64, (f64, f64))> = places
                .iter()
                .zip(us.iter().zip(&vs))
                .map(|(&t, (&u, &v))| (t, (u, v)))
                .collect();
            let turns = crate::projection::boundary_turns(&walked, (TAU, TAU), |t, near| {
                let (u, v) = surface_to_uv(surface, geom.curve.point(t).ok()?).ok()?;
                let beside = |x: f64, near: f64| x + ((near - x) / TAU).round() * TAU;
                Some((beside(u, near.0), beside(v, near.1)))
            });
            for (u, v) in turns {
                (u_lo, u_hi) = (u_lo.min(u), u_hi.max(u));
                (v_lo, v_hi) = (v_lo.min(v), v_hi.max(v));
            }
            prev = Some((*us.last().unwrap_or(&us[0]), *vs.last().unwrap_or(&vs[0])));
            any = true;
        }
        if any {
            if full_u {
                u_lo = 0.0;
                u_hi = TAU;
            }
            if full_v {
                v_lo = 0.0;
                v_hi = TAU;
            }
            loop_boxes.push(((u_lo, u_hi), (v_lo, v_hi)));
        }
    }
    if loop_boxes.is_empty() {
        return None;
    }
    let outer = loop_boxes[0];
    let align_loop = |range: (f64, f64), outer_range: (f64, f64)| -> (f64, f64) {
        if range.1 > range.0 {
            let local_center = 0.5 * (range.0 + range.1);
            let outer_center = 0.5 * (outer_range.0 + outer_range.1);
            let shift = ((outer_center - local_center) / TAU).round() * TAU;
            (range.0 + shift, range.1 + shift)
        } else {
            range
        }
    };
    let mut u_lo = f64::INFINITY;
    let mut u_hi = f64::NEG_INFINITY;
    let mut v_lo = f64::INFINITY;
    let mut v_hi = f64::NEG_INFINITY;
    for (k, &((lu0, lu1), (lv0, lv1))) in loop_boxes.iter().enumerate() {
        let ((lu0, lu1), (lv0, lv1)) = if k == 0 {
            ((lu0, lu1), (lv0, lv1))
        } else {
            (
                align_loop((lu0, lu1), outer.0),
                align_loop((lv0, lv1), outer.1),
            )
        };
        u_lo = u_lo.min(lu0);
        u_hi = u_hi.max(lu1);
        v_lo = v_lo.min(lv0);
        v_hi = v_hi.max(lv1);
    }
    let normalize = |lo: &mut f64, hi: &mut f64| -> bool {
        let eps = 1.0e-9 * TAU;
        if *hi - *lo >= TAU - eps {
            *lo = 0.0;
            *hi = TAU;
            return true;
        }
        let mid = 0.5 * (*lo + *hi);
        let shift = (mid / TAU).floor() * TAU;
        *lo -= shift;
        *hi -= shift;
        false
    };
    let u_periodic = normalize(&mut u_lo, &mut u_hi);
    let v_periodic = normalize(&mut v_lo, &mut v_hi);
    if !(u_lo < u_hi && v_lo < v_hi) {
        return None;
    }
    Some((u_lo, u_hi, v_lo, v_hi, u_periodic, v_periodic))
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
        // How far along a curve without ends the box may still be met: it can
        // lie far from the curve's own centre.
        let far = |center: Point3<f64>| 4.0 * diag + (center - nalgebra::center(&lo, &hi)).norm();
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
                let far = far(center);
                let mut t = 1.0f64;
                for _ in 0..80 {
                    let ok_pos = self.point(t).is_some_and(|p| (p - center).norm() > far);
                    let ok_neg = self.point(-t).is_some_and(|p| (p - center).norm() > far);
                    if ok_pos && ok_neg {
                        return Some((-t, t));
                    }
                    t *= 2.0;
                }
                None
            }
            FfCurve::Hyperbola(hyper) => {
                let center = hyper.center();
                let far = far(center);
                let mut t = 1.0f64;
                for _ in 0..80 {
                    let ok_pos = self.point(t).is_some_and(|p| (p - center).norm() > far);
                    let ok_neg = self.point(-t).is_some_and(|p| (p - center).norm() > far);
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

fn uv_of_seeded(
    curve: &FfCurve,
    dom: &Domain,
    t: f64,
    seed: Option<(f64, f64)>,
) -> Option<(f64, f64)> {
    let p = curve.point(t)?;
    dom.uv_of_point_seeded(p, seed)
}

fn in_rect(dom: &Domain, u: f64, v: f64, eps: f64) -> bool {
    let u = match dom.wall_period() {
        Some(turn) if u < dom.u0 - eps || u > dom.u1 + eps => {
            u + ((0.5 * (dom.u0 + dom.u1) - u) / turn).round() * turn
        }
        _ => u,
    };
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
    let mut fa = fa;
    let mut seed = None;
    for _ in 0..70 {
        let m = 0.5 * (a + b);
        let (u, v) = uv_of_seeded(curve, dom, m, seed)?;
        seed = Some((u, v));
        let fm = (if axis == 0 { u } else { v }) - bound;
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
    let mut seed = None;
    let mut f = |t: f64| -> Option<f64> {
        let (u, v) = uv_of_seeded(curve, dom, t, seed)?;
        seed = Some((u, v));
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
        let mut seed = None;
        for i in 0..=n {
            let t = t0 + (t1 - t0) * (i as f64) / (n as f64);
            ts.push(t);
            let uv = uv_of_seeded(curve, dom, t, seed);
            if uv.is_some() {
                seed = uv;
            }
            uvs.push(uv);
        }
        for (axis, periodic) in [(0usize, dom.u_periodic), (1usize, dom.v_periodic)] {
            if !periodic {
                continue;
            }
            let seam_value = |uv: (f64, f64)| -> f64 {
                let x = if axis == 0 { uv.0 } else { uv.1 };
                if x > std::f64::consts::PI { x - TAU } else { x }
            };
            let mut seam_seed = None;
            let mut seam = |t: f64| -> Option<f64> {
                let uv = uv_of_seeded(curve, dom, t, seam_seed);
                if uv.is_some() {
                    seam_seed = uv;
                }
                Some(seam_value(uv?))
            };
            let svals: Vec<Option<f64>> = uvs.iter().map(|o| o.map(seam_value)).collect();
            // A curve lying along the seam keeps its samples within
            // numerical noise; wrapping samples must not turn into cuts.
            const SEAM_FLAT: f64 = 1.0e-8;
            let flat_at = |i: usize| -> bool {
                let lo = i.saturating_sub(1);
                let hi = (i + 2).min(n);
                (lo..=hi).all(|j| svals[j].is_some_and(|v| v.abs() <= SEAM_FLAT))
            };
            // Seam samples: the seam point at 0 / 2pi, including closed
            // curve parameter endpoints when the seam lies there.
            for i in 0..=n {
                let Some(si) = svals[i] else { continue };
                if si.abs() > ZERO {
                    continue;
                }
                let left = i.checked_sub(1).and_then(|j| svals[j]);
                let right = if i < n { svals[i + 1] } else { None };
                let has_other = left.is_some_and(|v| v.abs() > SEAM_FLAT)
                    || right.is_some_and(|v| v.abs() > SEAM_FLAT);
                if has_other && !flat_at(i) {
                    cuts.push(ts[i]);
                }
            }
            for i in 0..n {
                if let (Some(a_uv), Some(b_uv)) = (uvs[i], uvs[i + 1]) {
                    let (va, vb) = if axis == 0 {
                        (a_uv.0, b_uv.0)
                    } else {
                        (a_uv.1, b_uv.1)
                    };
                    let flat_run = flat_at(i) && flat_at(i + 1);
                    if (vb - va).abs() > std::f64::consts::PI
                        && !flat_run
                        && let (Some(fa), Some(fb)) = (seam(ts[i]), seam(ts[i + 1]))
                        && fa * fb < 0.0
                    {
                        let mut a = ts[i];
                        let mut b = ts[i + 1];
                        let mut fa = fa;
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
        let mut lines: Vec<(usize, f64)> = Vec::new();
        if !dom.u_periodic {
            let turn = dom.wall_period().unwrap_or(0.0);
            for bound in [dom.u0, dom.u1] {
                lines.push((0, bound));
                if turn > 0.0 {
                    lines.push((0, bound - turn));
                    lines.push((0, bound + turn));
                }
            }
        }
        if !dom.v_periodic {
            lines.push((1, dom.v0));
            lines.push((1, dom.v1));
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
    // A ruling turns half round the cone at its apex: it breaks there, and
    // not at the face's widened border just past it.
    for at in domains
        .iter()
        .filter_map(|dom| apex_on(curve, dom, merge_tol))
    {
        cuts.retain(|cut| (cut - at).abs() > 100.0 * merge_tol);
        cuts.push(at);
        cuts.sort_by(f64::total_cmp);
    }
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

/// Where a line runs through the apex of a cone's wall.
fn apex_on(curve: &FfCurve, dom: &Domain, reach: f64) -> Option<f64> {
    let (FfCurve::Line(line), ocad_brep::Surface::Cone(cone)) = (curve, &dom.surface) else {
        return None;
    };
    let way = line.derivative();
    let at = (cone.apex() - line.origin()).dot(&way) / way.norm_squared();
    ((line.point(at) - cone.apex()).norm() <= reach).then_some(at)
}

/// Splits one curve into its pieces inside both domains; answers the
/// pieces' parameter intervals.
#[allow(clippy::too_many_arguments)]
fn clip_curve(
    curve: &FfCurve,
    d1: &Domain,
    d2: &Domain,
    world: (Point3<f64>, Point3<f64>),
    eps_uv: f64,
    merge_tol: f64,
    intrinsic: &[f64],
    use_d1: bool,
    use_d2: bool,
) -> Vec<(f64, f64)> {
    let Some((t0, t1)) = curve.param_range(world) else {
        return Vec::new();
    };
    let period = curve.closed_period((t0, t1));
    let mut domains: Vec<&Domain> = Vec::new();
    if use_d1 {
        domains.push(d1);
    }
    if use_d2 {
        domains.push(d2);
    }
    let cuts = boundary_cuts(curve, &domains, t0, t1, merge_tol, intrinsic);
    let mut seed1 = None;
    let mut seed2 = None;
    let mut inside_at = |t: f64| -> bool {
        if use_d1 {
            let Some((u1, v1)) = uv_of_seeded(curve, d1, t, seed1) else {
                return false;
            };
            seed1 = Some((u1, v1));
            if !in_rect(d1, u1, v1, eps_uv) {
                return false;
            }
        }
        if use_d2 {
            let Some((u2, v2)) = uv_of_seeded(curve, d2, t, seed2) else {
                return false;
            };
            seed2 = Some((u2, v2));
            if !in_rect(d2, u2, v2, eps_uv) {
                return false;
            }
        }
        true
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
    if matches!(curve, FfCurve::Spline(_)) {
        // A closed spline's domain ends at its seam; a piece crossing the
        // seam wraps to the domain start (the carrier accepts no parameter
        // outside its clamped domain).
        let mut split = Vec::with_capacity(pieces.len());
        for (a, b) in pieces {
            if b > t1 + 1.0e-12 {
                if t1 - a > 1.0e-12 {
                    split.push((a, t1));
                }
                let wrapped_end = t0 + (b - t1);
                if wrapped_end - t0 > 1.0e-12 {
                    split.push((t0, wrapped_end));
                }
            } else {
                split.push((a, b));
            }
        }
        // A cut found at the seam may miss the domain by a rounding step.
        for piece in &mut split {
            *piece = (piece.0.max(t0), piece.1.min(t1));
        }
        return split;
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

/// Rejects a line lying along a domain's max-side boundary (`u = u1` or
/// `v = v1`); interior and min-side lines pass.
fn plane_line_rejected_by_boundary(curve: &FfCurve, d1: &Domain, d2: &Domain, tol: f64) -> bool {
    let FfCurve::Line(line) = curve else {
        return false;
    };
    for dom in [d1, d2] {
        let Some((u0, v0)) = dom.uv_of_point(line.point(0.0)) else {
            continue;
        };
        let Some((u1, v1)) = dom.uv_of_point(line.point(1.0)) else {
            continue;
        };
        let du = u1 - u0;
        let dv = v1 - v0;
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

/// Clips a line-parameter interval to one domain rectangle.
fn clip_line_interval(
    line: &ocad_geom::Line3,
    dom: &Domain,
    range: (f64, f64),
) -> Option<(f64, f64)> {
    let (u0, v0) = dom.uv_of_point(line.point(0.0))?;
    let (u1, v1) = dom.uv_of_point(line.point(1.0))?;
    let (du, dv) = (u1 - u0, v1 - v0);
    let mut lo = range.0;
    let mut hi = range.1;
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

fn clip_line_to_domain(line: &ocad_geom::Line3, dom: &Domain) -> Option<(f64, f64)> {
    clip_line_interval(line, dom, (f64::NEG_INFINITY, f64::INFINITY))
}

fn clip_segment_to_domain(
    line: &ocad_geom::Line3,
    range: (f64, f64),
    dom: &Domain,
) -> Option<(f64, f64)> {
    let clipped = clip_line_interval(line, dom, range)?;
    (clipped.1 - clipped.0 > 1.0e-9).then_some(clipped)
}

/// Boundary edges of the converted face clipped to the other face's
/// rectangle.
fn coplanar_boundary_curves(
    engine: &SplitEngine,
    source_face: RowId,
    other_domain: &Domain,
    tolerance: f64,
    tang_tolerance: f64,
) -> Vec<SectionCurve> {
    let row = engine.table.row(source_face);
    let Some(body) = engine.row_body(source_face) else {
        return Vec::new();
    };
    let fid = ocad_topo::FaceId(row.source);
    let mut curves = Vec::new();
    for use_ in body.topo().iter_face_edge_uses(fid) {
        let Ok(edge) = body.edge(use_.edge) else {
            continue;
        };
        let Some(line) = line_view(&edge.curve) else {
            continue;
        };
        let Some((lo, hi)) = clip_segment_to_domain(&line, edge.range, other_domain) else {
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
    curves
}

/// General non-planar spline pair: intersection via the parametric
/// marching tier, clipped to the two face domains.
fn spline_section_curves(
    engine: &SplitEngine,
    f1: RowId,
    f2: RowId,
    surfaces: (&ocad_brep::Surface, &ocad_brep::Surface),
    fuzzy: f64,
    domains: &std::collections::BTreeMap<RowId, Option<Domain>>,
    caches: Option<(&SurfaceEvalCache, &SurfaceEvalCache)>,
) -> Vec<SectionCurve> {
    let (surface1, surface2) = surfaces;
    let tol1 = engine.table.tolerance_of(f1);
    let tol2 = engine.table.tolerance_of(f2);
    let tol_f1 = tol1 + fuzzy * 0.5;
    let tol_f2 = tol2 + fuzzy * 0.5;
    let my_tol = tol_f1 + tol_f2;
    let tang_tol = tol_f1.max(tol_f2);
    let (Some(d1), Some(d2)) = (
        domains.get(&f1).and_then(|d| d.as_ref()),
        domains.get(&f2).and_then(|d| d.as_ref()),
    ) else {
        return Vec::new();
    };
    let (cache1, cache2) = match caches {
        Some((c1, c2)) => (Some(c1), Some(c2)),
        None => (None, None),
    };
    let port1 = FfPort::new(surface1, d1, cache1);
    let port2 = FfPort::new(surface2, d2, cache2);
    let tols = Tolerances {
        linear: my_tol,
        angular: 1.0e-12,
    };
    let primitive = |surface: &ocad_brep::Surface| {
        // The reference's analytic-side marching arm covers the quadric
        // family only (plane, cylinder, cone, sphere); a torus against a
        // parametric partner walks in both parameter planes.
        if matches!(surface, ocad_brep::Surface::Torus(_)) {
            return None;
        }
        surface
            .analytic_primitive()
            .or_else(|| geometric_plane(surface).map(AnalyticSurface::Plane))
    };
    let a1 = primitive(surface1);
    let a2 = primitive(surface2);
    let swept = match (surface1, surface2) {
        (ocad_brep::Surface::Extrusion(wall), _) if a1.is_none() => {
            geometric_plane(surface2).map(|plane| (wall, plane))
        }
        (_, ocad_brep::Surface::Extrusion(wall)) if a2.is_none() => {
            geometric_plane(surface1).map(|plane| (wall, plane))
        }
        _ => None,
    };
    let turned = match (surface1, surface2) {
        (ocad_brep::Surface::Revolution(wall), _) if a1.is_none() => {
            geometric_plane(surface2).map(|plane| (wall, (d1.v0, d1.v1), plane))
        }
        (_, ocad_brep::Surface::Revolution(wall)) if a2.is_none() => {
            geometric_plane(surface1).map(|plane| (wall, (d2.v0, d2.v1), plane))
        }
        _ => None,
    };
    let exact = match swept {
        _ if turned.is_some() => turned.and_then(|(wall, window, plane)| {
            crate::turned::revolution_plane_curves(wall, window, &plane, &tols)
        }),
        Some((wall, plane)) => crate::ruled::extrusion_plane_curves(wall, &plane, &tols),
        None => crate::ruled::shared_rulings(
            (surface1, surface2),
            ((d1.u0, d1.u1), (d2.u0, d2.u1)),
            &tols,
        )
        .or_else(|| {
            let (wall, window, quadric) = match (surface1, &a1, surface2, &a2) {
                (ocad_brep::Surface::Extrusion(wall), None, _, Some(quadric)) => {
                    (wall, (d1.u0, d1.u1), quadric)
                }
                (_, Some(quadric), ocad_brep::Surface::Extrusion(wall), None) => {
                    (wall, (d2.u0, d2.u1), quadric)
                }
                _ => return None,
            };
            crate::ruled::extrusion_quadric_curves(wall, window, quadric, &tols)
        })
        .or_else(|| {
            let (wall, quadric) = match (surface1, &a1, surface2, &a2) {
                (ocad_brep::Surface::Spline(wall), None, _, Some(quadric))
                | (_, Some(quadric), ocad_brep::Surface::Spline(wall), None) => (wall, quadric),
                _ => return None,
            };
            crate::ruled::straight_spline_quadric_curves(wall, quadric, &tols)
        })
        .or_else(|| {
            let (wall, window, tube) = match (surface1, &a1, surface2, &a2) {
                (
                    ocad_brep::Surface::Revolution(wall),
                    None,
                    _,
                    Some(AnalyticSurface::Cylinder(tube)),
                ) => (wall, (d1.v0, d1.v1), tube),
                (
                    _,
                    Some(AnalyticSurface::Cylinder(tube)),
                    ocad_brep::Surface::Revolution(wall),
                    None,
                ) => (wall, (d2.v0, d2.v1), tube),
                _ => return None,
            };
            crate::turned::revolution_cylinder_curves(wall, window, tube, &tols)
        }),
    };
    // A marched section is only fitted to its surfaces; an exact one keeps
    // near walls apart that a fitted one could not tell from each other.
    let is_exact = exact.is_some();
    let fitted = if is_exact { 0.0 } else { 5.0e-6 };
    let curve_tol = tol1.max(tol2).max(fitted);
    let shared = crate::shared_edges::SharedEdges::of(engine, (f1, f2), surfaces, my_tol);
    let result = match (a1, a2) {
        _ if exact.is_some() => Ok(ocad_geomalgo::SurfacePairResult::Curves(
            exact.unwrap_or_default(),
        )),
        (Some(p1), Some(p2)) => {
            let height_of = |d: &Domain| -> f64 {
                if matches!(d.kind, SurfaceKind::Cylinder) && d.v0.is_finite() && d.v1.is_finite() {
                    (d.v1 - d.v0).abs()
                } else {
                    0.0
                }
            };
            ocad_geomalgo::intersect_analytic_in_with_heights(
                &p1,
                &p2,
                &tols,
                None,
                None,
                (height_of(d1), height_of(d2)),
            )
        }
        (Some(p1), None) => ocad_geomalgo::march_imp_param_beside(&p1, &port2, &tols, &shared),
        (None, Some(p2)) => ocad_geomalgo::march_imp_param_beside(&p2, &port1, &tols, &shared),
        (None, None) => ocad_geomalgo::march_param_pair_beside(&port1, &port2, &tols, &shared),
    };
    let source_curves: Vec<ocad_geomalgo::SectionCurve> = match result {
        Ok(ocad_geomalgo::SurfacePairResult::Curves(cs)) => cs,
        Ok(ocad_geomalgo::SurfacePairResult::Mixed { curves, .. }) => curves,
        // Faces that touch along a curve keep to their own sides of it.
        _ => Vec::new(),
    };
    let world = pair_world_box(engine, f1, f2);
    let eps_uv = 1.0e-7f64.max(my_tol * 0.5);
    let mut curves = Vec::new();
    for sc in &source_curves {
        let Some(mut fc) = ff_curve_of(sc) else {
            continue;
        };
        if let FfCurve::Spline(fit) = &mut fc {
            if let Some(better) = crate::seated::seated(fit, surface1, surface2) {
                *fit = better;
            }
        }
        if fc.param_range(world).is_none() {
            continue;
        }
        let pieces = clip_curve(
            &fc,
            d1,
            d2,
            world,
            eps_uv,
            my_tol.max(1.0e-9),
            &[],
            true,
            true,
        );
        let curve3 = fc.to_curve3();
        for (a, b) in pieces {
            if b - a <= my_tol.max(1.0e-9) {
                continue;
            }
            curves.push(SectionCurve {
                curve: curve3.clone(),
                t_range: (a, b),
                tolerance: curve_tol,
                tang_tolerance: tang_tol,
                segments: Vec::new(),
            });
        }
    }
    // Exact pieces are arcs of one simple line, or parallel rulings.
    if is_exact {
        return curves;
    }
    let span = (world.1 - world.0).norm();
    split_mutual_section_crossings(curves, span * 1.0e-7, curve_tol)
}

/// Whether a face bounded by one non-degenerate edge has the section curve
/// along that edge; clipping such a curve to the face's UV rectangle would
/// only add artificial tangency cuts.
fn curve_carries_single_edge_boundary(
    engine: &SplitEngine,
    face_row: RowId,
    curve: &FfCurve,
    range: (f64, f64),
    tol: f64,
) -> bool {
    let row = engine.table.row(face_row);
    let Some(body) = engine.row_body(face_row) else {
        return false;
    };
    let face = ocad_topo::FaceId(row.source);
    let Some(loops) = body.topo().face_loops(face) else {
        return false;
    };
    let mut edges = loops
        .iter()
        .flat_map(|lp| lp.uses.iter())
        .filter(|use_| body.edge(use_.edge).is_ok_and(|g| !g.degenerated));
    let Some(first) = edges.next() else {
        return false;
    };
    if edges.next().is_some() {
        return false;
    }
    let Ok(edge) = body.edge(first.edge) else {
        return false;
    };
    for k in 0..=16 {
        let t = crate::projection::parameter_at(range, k, 16);
        let Some(p) = curve.point(t) else {
            return false;
        };
        if !p.iter().all(|v| v.is_finite()) {
            return false;
        }
        let Ok((_, dist)) = ocad_geom::project::curve_closest_point(&edge.curve, edge.range, p)
        else {
            return false;
        };
        if dist > tol {
            return false;
        }
    }
    true
}

/// Splits section curves of one face pair at their mutual 3D crossings.
/// The marching intersections of two tangent carriers cross at isolated
/// points (the tangent-touch nodes); a planar arrangement needs the shared
/// vertex there, so every crossing splits both curves at the closest pair.
fn split_mutual_section_crossings(
    mut curves: Vec<SectionCurve>,
    accept: f64,
    curve_tol: f64,
) -> Vec<SectionCurve> {
    let n = curves.len();
    if n < 2 {
        return curves;
    }
    let mut cuts: Vec<Vec<f64>> = vec![Vec::new(); n];
    const SAMPLES: usize = 96;
    let samples: Vec<Vec<(f64, Point3<f64>)>> = curves
        .iter()
        .map(|sc| {
            let (lo, hi) = (
                sc.t_range.0.min(sc.t_range.1),
                sc.t_range.0.max(sc.t_range.1),
            );
            let mut pts = Vec::with_capacity(SAMPLES + 1);
            for k in 0..=SAMPLES {
                let t = lo + (hi - lo) * (k as f64) / (SAMPLES as f64);
                if let Ok(p) = sc.curve.point(t) {
                    pts.push((t, p));
                }
            }
            pts
        })
        .collect();
    let pitch = |pts: &[(f64, Point3<f64>)]| -> f64 {
        let mut total = 0.0;
        for pair in pts.windows(2) {
            total += (pair[1].1 - pair[0].1).norm();
        }
        total / (pts.len().saturating_sub(1).max(1)) as f64
    };
    let pitches: Vec<f64> = samples.iter().map(|p| pitch(p)).collect();
    let refine = |ca: &Curve3,
                  ra: (f64, f64),
                  cb: &Curve3,
                  rb: (f64, f64),
                  s0: f64,
                  t0: f64|
     -> Option<(f64, f64, f64, Point3<f64>)> {
        let (slo, shi) = (ra.0.min(ra.1), ra.0.max(ra.1));
        let (tlo, thi) = (rb.0.min(rb.1), rb.0.max(rb.1));
        let (mut s, mut t) = (s0.clamp(slo, shi), t0.clamp(tlo, thi));
        let mut best = (s, t, f64::INFINITY, Point3::origin());
        for _ in 0..32 {
            let (Ok(pa), Ok(pb)) = (ca.point(s), cb.point(t)) else {
                break;
            };
            let r = pa - pb;
            let norm = r.norm();
            if norm < best.2 {
                best = (s, t, norm, pa);
            }
            if norm <= 1.0e-12 {
                break;
            }
            let (Ok(da), Ok(db)) = (ca.derivative(s), cb.derivative(t)) else {
                break;
            };
            let j00 = da.x;
            let j01 = -db.x;
            let j10 = da.y;
            let j11 = -db.y;
            let j20 = da.z;
            let j21 = -db.z;
            let m00 = j00 * j00 + j10 * j10 + j20 * j20;
            let m01 = j00 * j01 + j10 * j11 + j20 * j21;
            let m11 = j01 * j01 + j11 * j11 + j21 * j21;
            let det = m00 * m11 - m01 * m01;
            if det.abs() <= 1.0e-30 {
                break;
            }
            let x0 = -(j00 * r.x + j10 * r.y + j20 * r.z);
            let x1 = -(j01 * r.x + j11 * r.y + j21 * r.z);
            let ds = (m11 * x0 - m01 * x1) / det;
            let dt = (m00 * x1 - m01 * x0) / det;
            let step = (ds * ds + dt * dt).sqrt();
            let cap = (0.5 * norm / step.max(1.0e-30)).min(1.0_f64);
            s = (s + ds * cap).clamp(slo, shi);
            t = (t + dt * cap).clamp(tlo, thi);
            if (s - best.0).abs() + (t - best.1).abs() <= 1.0e-14 {
                break;
            }
        }
        (best.2 <= accept).then_some(best)
    };
    let max_pitch = pitches.iter().copied().fold(0.0f64, f64::max);
    let cell = 1.5 * max_pitch;
    if cell.is_finite() && cell > 1.0e-12 {
        let cell_key = |p: &Point3<f64>| -> (i64, i64, i64) {
            (
                (p.x / cell).floor() as i64,
                (p.y / cell).floor() as i64,
                (p.z / cell).floor() as i64,
            )
        };
        let mut grid: HashMap<(i64, i64, i64), Vec<(usize, usize)>> = HashMap::new();
        for (ci, pts) in samples.iter().enumerate() {
            for (si, &(_, p)) in pts.iter().enumerate() {
                grid.entry(cell_key(&p)).or_default().push((ci, si));
            }
        }
        type PairFound = std::collections::BTreeMap<(usize, usize), Vec<(f64, f64, f64)>>;
        let mut pair_found: PairFound = std::collections::BTreeMap::new();
        for (ci, pts) in samples.iter().enumerate() {
            let (ra, rb_len) = (
                curves[ci].t_range,
                (curves[ci].t_range.1 - curves[ci].t_range.0).abs() * 1.0e-6,
            );
            for &(sa, pa) in pts {
                let (kx, ky, kz) = cell_key(&pa);
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        for dz in -1..=1 {
                            let Some(list) = grid.get(&(kx + dx, ky + dy, kz + dz)) else {
                                continue;
                            };
                            for &(cj, sj) in list {
                                if cj <= ci {
                                    continue;
                                }
                                let (tb, pb) = samples[cj][sj];
                                let radius = 1.5 * pitches[ci].max(pitches[cj]);
                                if (pa - pb).norm() > radius {
                                    continue;
                                }
                                let Some((s, t, d, _p)) = refine(
                                    &curves[ci].curve,
                                    ra,
                                    &curves[cj].curve,
                                    curves[cj].t_range,
                                    sa,
                                    tb,
                                ) else {
                                    continue;
                                };
                                let tol_t =
                                    (curves[cj].t_range.1 - curves[cj].t_range.0).abs() * 1.0e-6;
                                let found = pair_found.entry((ci, cj)).or_default();
                                if !found.iter().any(|&(s0, t0, _)| {
                                    (s - s0).abs() <= rb_len && (t - t0).abs() <= tol_t
                                }) {
                                    found.push((s, t, d));
                                }
                            }
                        }
                    }
                }
            }
        }
        for ((i, j), found) in pair_found {
            let (ra, rb) = (curves[i].t_range, curves[j].t_range);
            let (loa, hia) = (ra.0.min(ra.1), ra.0.max(ra.1));
            let (lob, hib) = (rb.0.min(rb.1), rb.0.max(rb.1));
            let margin_a = (hia - loa) * 1.0e-9;
            let margin_b = (hib - lob) * 1.0e-9;
            for (s, t, _d) in found {
                if s > loa + margin_a && s < hia - margin_a {
                    cuts[i].push(s);
                }
                if t > lob + margin_b && t < hib - margin_b {
                    cuts[j].push(t);
                }
            }
        }
    }
    let mut out = Vec::new();
    for (i, sc) in curves.drain(..).enumerate() {
        let (lo, hi) = (
            sc.t_range.0.min(sc.t_range.1),
            sc.t_range.0.max(sc.t_range.1),
        );
        let mut params = vec![lo];
        cuts[i].sort_by(f64::total_cmp);
        for t in cuts[i].drain(..) {
            if t > lo && t < hi && (t - params[params.len() - 1]).abs() > (hi - lo) * 1.0e-9 {
                params.push(t);
            }
        }
        params.push(hi);
        params.dedup_by(|a, b| (*a - *b).abs() <= curve_tol);
        if params.len() <= 2 {
            out.push(sc);
            continue;
        }
        for pair in params.windows(2) {
            if pair[1] - pair[0] <= 1.0e-12 {
                continue;
            }
            out.push(SectionCurve {
                curve: sc.curve.clone(),
                t_range: (pair[0], pair[1]),
                tolerance: sc.tolerance,
                tang_tolerance: sc.tang_tolerance,
                segments: Vec::new(),
            });
        }
    }
    out
}

/// Section curves of a plane pair with at least one planar spline patch:
/// transverse planes give the clipped intersection segment, coincident
/// planes give the converted face's boundary restrictions, and parallel
/// distinct planes give nothing.
fn planar_spline_section_curves(
    engine: &SplitEngine,
    f1: RowId,
    f2: RowId,
    surface1: &ocad_brep::Surface,
    surface2: &ocad_brep::Surface,
    fuzzy: f64,
    domains: &std::collections::BTreeMap<RowId, Option<Domain>>,
) -> Vec<SectionCurve> {
    let (Some(p1), Some(p2)) = (geometric_plane(surface1), geometric_plane(surface2)) else {
        return Vec::new();
    };
    let tol1 = engine.table.tolerance_of(f1);
    let tol2 = engine.table.tolerance_of(f2);
    // Converted spline patches carry the lifted pair tolerance.
    let curve_tol = tol1.max(tol2).max(5.0e-6);
    let tang_tol = (tol1 + fuzzy * 0.5).max(tol2 + fuzzy * 0.5);
    let (Some(d1), Some(d2)) = (
        domains.get(&f1).and_then(|d| d.as_ref()),
        domains.get(&f2).and_then(|d| d.as_ref()),
    ) else {
        return Vec::new();
    };
    let n1 = p1.normal();
    let n2 = p2.normal();
    let cross = n1.cross(&n2);
    let cross_norm = cross.norm();
    if cross_norm <= 1.0e-12 {
        if ((p2.origin() - p1.origin()).dot(&n1)).abs() > CONFUSION {
            return Vec::new();
        }
        let spline1 = matches!(surface1, ocad_brep::Surface::Spline(_));
        let spline2 = matches!(surface2, ocad_brep::Surface::Spline(_));
        return if spline2 || !spline1 {
            coplanar_boundary_curves(engine, f2, d1, curve_tol, tang_tol)
        } else {
            coplanar_boundary_curves(engine, f1, d2, curve_tol, tang_tol)
        };
    }
    let d = cross / cross_norm;
    let c1 = n1.dot(&p1.origin().coords);
    let c2 = n2.dot(&p2.origin().coords);
    let p0 = Point3::from((n2 * c1 - n1 * c2).cross(&d) / cross_norm);
    let Ok(line) = ocad_geom::Line3::try_new(p0, d) else {
        return Vec::new();
    };
    let (Some((a1, b1)), Some((a2, b2))) = (
        clip_line_to_domain(&line, d1),
        clip_line_to_domain(&line, d2),
    ) else {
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
        tolerance: curve_tol,
        tang_tolerance: tang_tol,
        segments: Vec::new(),
    }]
}

/// Appends one face pair's curves to the table and records interference.
fn record_ff_curves(
    engine: &mut SplitEngine,
    f1: RowId,
    f2: RowId,
    contact: &mut ContactFf,
    curves: Vec<SectionCurve>,
) {
    let base = engine.table.section_curves().len();
    for (i, curve) in curves.into_iter().enumerate() {
        contact.curves.push(base + i);
        engine.table.section_curves_mut().push(curve);
    }
    if !contact.curves.is_empty() || !contact.points.is_empty() {
        engine.table.add_interference(f1, f2);
    }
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
    let mut domains: std::collections::BTreeMap<RowId, Option<Domain>> =
        std::collections::BTreeMap::new();
    let mut eval_caches: std::collections::BTreeMap<RowId, std::rc::Rc<SurfaceEvalCache>> =
        std::collections::BTreeMap::new();
    for &(f1, f2) in &pairs {
        for f in [f1, f2] {
            domains
                .entry(f)
                .or_insert_with(|| raw_face_domain(engine, f));
        }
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
        let generic1 =
            geometric_plane(&surface1).is_none() && surface1.analytic_primitive().is_none();
        let generic2 =
            geometric_plane(&surface2).is_none() && surface2.analytic_primitive().is_none();
        if matches!(surface1, ocad_brep::Surface::Spline(_))
            || matches!(surface2, ocad_brep::Surface::Spline(_))
            || generic1
            || generic2
        {
            let curves = if geometric_plane(&surface1).is_some()
                && geometric_plane(&surface2).is_some()
            {
                planar_spline_section_curves(engine, f1, f2, &surface1, &surface2, fuzzy, &domains)
            } else {
                let cache1 = eval_caches.entry(f1).or_default().clone();
                let cache2 = eval_caches.entry(f2).or_default().clone();
                spline_section_curves(
                    engine,
                    f1,
                    f2,
                    (&surface1, &surface2),
                    fuzzy,
                    &domains,
                    Some((cache1.as_ref(), cache2.as_ref())),
                )
            };
            record_ff_curves(engine, f1, f2, &mut contact, curves);
            engine.table.contacts_ff_mut().push(contact);
            continue;
        }
        let Some(a1) = surface1.analytic_primitive() else {
            engine.table.contacts_ff_mut().push(contact);
            continue;
        };
        let Some(a2) = surface2.analytic_primitive() else {
            engine.table.contacts_ff_mut().push(contact);
            continue;
        };
        let k1 = kind_of(&a1);
        let k2 = kind_of(&a2);
        if k1 == SurfaceKind::Plane && k2 == SurfaceKind::Plane && !check_planes(engine, f1, f2) {
            engine.table.contacts_ff_mut().push(contact);
            continue;
        }
        let (Some(mut d1), Some(mut d2)) = (
            domains.get(&f1).and_then(|d| d.as_ref()).cloned(),
            domains.get(&f2).and_then(|d| d.as_ref()).cloned(),
        ) else {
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
            // Two planes meet in an exact line, however flat the angle: the
            // band where they are within tolerance of each other must not
            // swallow the vertices beside the line.
            let a_dt = intersection_range(tol_f1, tol_f2, angle).min(my_tol);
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
        let height_of = |d: &Domain| -> f64 {
            if matches!(d.kind, SurfaceKind::Cylinder) && d.v0.is_finite() && d.v1.is_finite() {
                (d.v1 - d.v0).abs()
            } else {
                0.0
            }
        };
        let win1 = Some((d1.u0, d1.u1, d1.v0, d1.v1));
        let win2 = Some((d2.u0, d2.u1, d2.v0, d2.v1));
        let result = ocad_geomalgo::intersect_analytic_in_with_heights(
            &a1,
            &a2,
            &tols,
            win1,
            win2,
            (height_of(&d1), height_of(&d2)),
        );
        let mut source_curves: Vec<ocad_geomalgo::SectionCurve> = Vec::new();
        // A pair known to touch without crossing has no section: solving it
        // again finds loops in the rounding.
        let only_touches = matches!(result, Ok(ocad_geomalgo::SurfacePairResult::Tangent(_)));
        match result {
            Ok(ocad_geomalgo::SurfacePairResult::Curves(cs)) => source_curves = cs,
            Ok(ocad_geomalgo::SurfacePairResult::Mixed { curves, .. }) => source_curves = curves,
            Ok(ocad_geomalgo::SurfacePairResult::Same) => {
                contact.tangent = true;
            }
            _ => {}
        }
        let world = pair_world_box(engine, f1, f2);
        let eps_uv = 1.0e-7f64.max(my_tol * 0.5);
        let mut marched = source_curves
            .iter()
            .any(|sc| matches!(sc, ocad_geomalgo::SectionCurve::Spline(_)));
        if !only_touches
            && (marched || source_curves.is_empty())
            && let Some(exact) = crate::ruled::round_sphere_curves(&a1, &a2, &tols)
                .or_else(|| crate::ruled::round_sphere_curves(&a2, &a1, &tols))
        {
            source_curves = exact;
            marched = false;
        }
        let mut curves: Vec<SectionCurve> = Vec::new();
        for sc in &source_curves {
            let Some(mut fc) = ff_curve_of(sc) else {
                continue;
            };
            if let FfCurve::Spline(fit) = &mut fc {
                if marched && let Some(better) = crate::seated::seated(fit, &surface1, &surface2) {
                    *fit = better;
                }
            }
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
            let boundary_tol = (curve_tol * 10.0).max(1.0e-6);
            let on_boundary1 = fc.param_range(world).is_some_and(|range| {
                curve_carries_single_edge_boundary(engine, f1, &fc, range, boundary_tol)
            });
            let on_boundary2 = fc.param_range(world).is_some_and(|range| {
                curve_carries_single_edge_boundary(engine, f2, &fc, range, boundary_tol)
            });
            let clip = |fc: &FfCurve| {
                clip_curve(
                    fc,
                    &d1,
                    &d2,
                    world,
                    eps_uv,
                    my_tol.max(1.0e-9),
                    &intrinsic,
                    !on_boundary1,
                    !on_boundary2,
                )
            };
            let mut pieces = clip(&fc);
            // A closed curve begins at a place that means nothing to either
            // face: begin it where it is cut anyway, not in a face's middle.
            if let Curve3::Spline(spline) = fc.to_curve3() {
                let (lo, hi) = spline.domain();
                let runs_over =
                    pieces.iter().any(|&(a, _)| a <= lo) && pieces.iter().any(|&(_, b)| b >= hi);
                if runs_over
                    && let Some(&(_, at)) = pieces.iter().find(|&&(_, b)| b < hi)
                    && let Some(turned) = crate::paired::begun_at(&spline, at)
                    && let Some(turned) = ff_curve_of(&ocad_geomalgo::SectionCurve::Spline(turned))
                {
                    fc = turned;
                    pieces = clip(&fc);
                }
            }
            let cylinder_sphere_pair = (k1 == SurfaceKind::Cylinder && k2 == SurfaceKind::Sphere)
                || (k1 == SurfaceKind::Sphere && k2 == SurfaceKind::Cylinder);
            let curve3 = fc.to_curve3();
            for (a, b) in pieces {
                let mut piece_tol = curve_tol;
                let mut piece_tang = tang_tol;
                if cylinder_sphere_pair
                    && marched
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
        record_ff_curves(engine, f1, f2, &mut contact, curves);
        engine.table.contacts_ff_mut().push(contact);
    }
}

#[cfg(test)]
#[allow(
    clippy::unwrap_used,
    clippy::excessive_precision,
    clippy::too_many_arguments
)]
mod tests {
    use super::*;
    use crate::resolution::curve_resolution_basis;
    use nalgebra::{point, vector};
    use ocad_brep::{Curve3, Surface};
    use ocad_geom::{Circle3, Ellipse3, Line3, Plane};

    const X: nalgebra::Vector3<f64> = vector![1.0, 0.0, 0.0];
    const Y: nalgebra::Vector3<f64> = vector![0.0, 1.0, 0.0];
    const Z: nalgebra::Vector3<f64> = vector![0.0, 0.0, 1.0];

    fn close(actual: f64, expected: f64) {
        assert!(
            (actual - expected).abs() <= expected.abs() * 1.0e-12,
            "resolution {actual:e} != reference {expected:e}"
        );
    }

    #[test]
    fn samples_part_where_they_pass_a_seam() {
        let sides = (0.0, 1.0);
        let from_the_seam = [(0.0, 0.0), (0.98, 0.1), (0.95, 0.2)];
        let parts = parted_at_seam(&from_the_seam, 0, sides);
        assert_eq!(parts, [vec![(1.0, 0.0), (0.98, 0.1), (0.95, 0.2)]]);
        let over_it = [(0.9, 0.0), (0.97, 0.1), (0.01, 0.2), (0.1, 0.3)];
        let parts = parted_at_seam(&over_it, 0, sides);
        let ends = parts.iter().map(|part| (part[0].0, part[part.len() - 1].0));
        assert_eq!(ends.collect::<Vec<_>>(), [(0.9, 1.0), (0.0, 0.1)]);
        assert!((parts[0][2].1 - 0.175).abs() < 1.0e-12);
        let along_it = [(1.0, 0.0), (1.0, 0.1), (1.0, 0.2)];
        assert_eq!(parted_at_seam(&along_it, 0, sides), [along_it.to_vec()]);
    }

    #[test]
    fn curve_basis_resolution_matches_reference_controls() {
        let r3d = 1.0e-7;
        let line = Curve3::Line(Line3::try_new(point![0.0, 0.0, 0.0], X).unwrap());
        close(
            curve_resolution_basis(&line, r3d),
            9.999_999_999_999_999_5e-8,
        );
        let circle = Curve3::Circle(Circle3::try_new(point![0.0, 0.0, 0.0], X, Y, 2.0).unwrap());
        close(
            curve_resolution_basis(&circle, r3d),
            5.000_000_000_000_000_4e-8,
        );
        let ellipse =
            Curve3::Ellipse(Ellipse3::try_new(point![0.0, 0.0, 0.0], X, Y, 3.0, 1.0).unwrap());
        close(
            curve_resolution_basis(&ellipse, r3d),
            3.333_333_333_333_333_4e-8,
        );
        let spline = ocad_geom::BSplineCurve::try_new(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0, 1.0],
            vec![
                nalgebra::Vector4::new(0.0, 0.0, 0.0, 1.0),
                nalgebra::Vector4::new(1.0, 2.0, 0.0, 1.0),
                nalgebra::Vector4::new(3.0, -1.0, 1.0, 1.0),
                nalgebra::Vector4::new(4.0, 2.0, 0.0, 1.0),
                nalgebra::Vector4::new(6.0, 0.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        close(
            curve_resolution_basis(&Curve3::Spline(spline), r3d),
            4.166_666_666_666_665_9e-9,
        );
    }

    #[test]
    fn surface_resolution_matches_reference_controls() {
        let r3d = 1.0e-7;
        let window = ((0.0, std::f64::consts::TAU), (0.0, 1.0));
        let plane = Surface::Plane(Plane::try_new(point![0.0, 0.0, 0.0], X, Y).unwrap());
        let (u, v) = surface_resolution(&plane, window, r3d);
        close(u, 9.999_999_999_999_999_5e-8);
        close(v, 9.999_999_999_999_999_5e-8);

        let cylinder = Surface::Cylinder(
            ocad_geom::Cylinder::try_new(point![0.0, 0.0, 0.0], Z, X, Y, 2.0).unwrap(),
        );
        let (u, v) = surface_resolution(&cylinder, window, r3d);
        close(u, 5.000_000_000_000_000_4e-8);
        close(v, 9.999_999_999_999_999_5e-8);

        let sphere = Surface::Sphere(
            ocad_geom::Sphere::try_new(point![0.0, 0.0, 0.0], X, Y, Z, 3.0).unwrap(),
        );
        let (u, v) = surface_resolution(&sphere, window, r3d);
        close(u, 3.333_333_333_333_333_4e-8);
        close(v, 3.333_333_333_333_333_4e-8);

        let torus = Surface::Torus(
            ocad_geom::Torus::try_new(point![0.0, 0.0, 0.0], X, Y, Z, 5.0, 1.5).unwrap(),
        );
        let (u, v) = surface_resolution(&torus, window, r3d);
        close(u, 1.538_461_538_461_538_5e-8);
        close(v, 6.666_666_666_666_668_1e-8);

        let semi = 0.5_f64;
        let v_zero = 2.0 / semi.tan();
        let v0 = v_zero + semi.cos() * 1.0;
        let v1 = v_zero + semi.cos() * 5.0;
        let cone =
            Surface::Cone(ocad_geom::Cone::try_new(point![0.0, 0.0, 0.0], Z, X, Y, semi).unwrap());
        let (u, v) = surface_resolution(&cone, ((0.0, std::f64::consts::TAU), (v0, v1)), r3d);
        close(u, 2.274_211_871_506_867_9e-8);
        close(v, 1.0e-7 * semi.cos().abs());

        let circle_basis =
            Curve3::Circle(Circle3::try_new(point![0.0, 0.0, 0.0], X, Y, 2.0).unwrap());
        let extrusion = Surface::Extrusion(
            ocad_brep::ExtrusionSurface::try_new(circle_basis.clone(), Z).unwrap(),
        );
        let (u, v) = surface_resolution(&extrusion, window, r3d);
        close(u, 5.000_000_000_000_000_4e-8);
        close(v, 9.999_999_999_999_999_5e-8);
        let revolution = Surface::Revolution(
            ocad_brep::RevolutionSurface::try_new(circle_basis, point![0.0, 0.0, 0.0], Z).unwrap(),
        );
        let (u, v) = surface_resolution(&revolution, window, r3d);
        close(u, 1.0e-9);
        close(v, 5.000_000_000_000_000_4e-8);
    }

    fn section_line(
        origin: nalgebra::Point3<f64>,
        dir: nalgebra::Vector3<f64>,
        range: (f64, f64),
    ) -> SectionCurve {
        SectionCurve {
            curve: Curve3::Line(Line3::try_new(origin, dir).unwrap()),
            t_range: range,
            tolerance: 1.0e-7,
            tang_tolerance: 1.0e-7,
            segments: Vec::new(),
        }
    }

    #[test]
    fn mutual_section_crossing_splits_both_curves() {
        let horizontal = section_line(point![0.0, 0.0, 0.0], X, (0.0, 1.0));
        let vertical = section_line(point![0.5, -1.0, 0.0], Y, (0.0, 2.0));
        let out = split_mutual_section_crossings(vec![horizontal, vertical], 1.0e-7, 1.0e-7);
        assert_eq!(out.len(), 4);
        let mut intervals: Vec<(f64, f64)> = out
            .iter()
            .map(|sc| {
                let lo = sc.t_range.0.min(sc.t_range.1);
                let hi = sc.t_range.0.max(sc.t_range.1);
                (lo, hi)
            })
            .collect();
        intervals.sort_by(|a, b| a.partial_cmp(b).unwrap());
        let expected = [(0.0, 0.5), (0.0, 1.0), (0.5, 1.0), (1.0, 2.0)];
        for (lo, hi) in expected {
            assert!(
                intervals
                    .iter()
                    .any(|&(a, b)| { (a - lo).abs() < 1.0e-7 && (b - hi).abs() < 1.0e-7 }),
                "missing interval ({lo}, {hi}) in {intervals:?}"
            );
        }
    }

    #[test]
    fn far_apart_section_curves_are_not_split() {
        let mut curves = Vec::new();
        for k in 0..24 {
            let origin = point![0.0, f64::from(k) * 10.0, 0.0];
            curves.push(section_line(origin, X, (0.0, 1.0)));
        }
        let out = split_mutual_section_crossings(curves, 1.0e-7, 1.0e-7);
        assert_eq!(out.len(), 24);
    }
}
