//! The `extrema` and `proj` DRAW commands over the extrema engine (the
//! reference's API command surface; docs/tech-selection.md §32 records the
//! output contract).
//!
//! `extrema a b [extended]` resolves both names as curves or surfaces and
//! dispatches to the engine's three pair kinds. The result text mirrors
//! the reference verbatim: `No solutions!`, the infinite verdict with the
//! distance, per-solution `Extrema j is point` lines for coincident feet,
//! and stored trimmed-line segments `ext_1..` otherwise. The extended form
//! additionally stores the feet points `ext_j_2` / `ext_j_3` and the
//! parameter numbers `prm_<slot>_<k>`.
//!
//! `proj name x y z` projects a point onto a curve or surface and stores
//! `ext_<i>` feet under the same conventions (the reference projection
//! command's report shape).

use nalgebra::Point3;
use ocad_brep::{Body, Curve3, Surface, TrimmedCurve3};
use ocad_geom::{Circle3, Line3, ParamCurve3, Plane, Sphere};
use ocad_geomalgo::extrema::{
    CurveCarrier, PairExtrema, SideParams, SurfaceCarrier, point_circle_windowed,
};
use ocad_kernel::precision::LINEAR;
use ocad_topo::{EdgeId, FaceId, VertexId};

use crate::props::occt_double_17;
use crate::session::{Carrier3, CarrierSurface, Session};

/// The borrowed engine inputs of one resolved query side.
enum Side {
    Curve(CurveSide),
    Surface(SurfaceSide),
}

enum CurveSide {
    Line(Line3, (f64, f64)),
    Circle(Circle3, (f64, f64)),
    /// Any other carrier, evaluated through its own window.
    Generic(GenericCurve),
}

/// The owned generic-curve adapter: the session carrier seen through the
/// parametric port (its bounds are the accessible window).
struct GenericCurve(Carrier3);

impl ParamCurve3 for GenericCurve {
    fn value(&self, t: f64) -> Result<Point3<f64>, ocad_geom::GeomError> {
        self.0.point(t).map_err(|_| ocad_geom::GeomError::NonFinite)
    }

    fn d1(&self, t: f64) -> Result<nalgebra::Vector3<f64>, ocad_geom::GeomError> {
        self.0
            .derivative(t)
            .map_err(|_| ocad_geom::GeomError::NonFinite)
    }

    fn d2(&self, t: f64) -> Result<nalgebra::Vector3<f64>, ocad_geom::GeomError> {
        self.0
            .second_derivative(t)
            .map_err(|_| ocad_geom::GeomError::NonFinite)
    }

    fn bounds(&self) -> (f64, f64) {
        self.0.domain
    }

    fn kind(&self) -> ocad_geom::CurveKind {
        ocad_geom::CurveKind::Spline
    }
}

enum SurfaceSide {
    Plane(Plane),
    Sphere(Sphere),
    Cylinder(ocad_geom::Cylinder),
    Cone(ocad_geom::Cone),
    Torus(ocad_geom::Torus),
    /// Any other carrier through the parametric-surface port.
    Generic(GenericSurface),
}

/// The owned generic-surface adapter: the session carrier seen through
/// the extrema port; the derivatives are central differences of the
/// carrier evaluation (the generic tier only needs positions).
struct GenericSurface(CarrierSurface);

impl ocad_geomalgo::ParamSurface for GenericSurface {
    fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, ocad_geom::GeomError> {
        self.0
            .point(u, v)
            .map_err(|_| ocad_geom::GeomError::NonFinite)
    }

    fn derivatives(
        &self,
        u: f64,
        v: f64,
    ) -> Result<(nalgebra::Vector3<f64>, nalgebra::Vector3<f64>), ocad_geom::GeomError> {
        let h = 1.0e-7;
        let Some(pu_p) = self.point(u + h, v).ok() else {
            return Err(ocad_geom::GeomError::NonFinite);
        };
        let Some(pu_m) = self.point(u - h, v).ok() else {
            return Err(ocad_geom::GeomError::NonFinite);
        };
        let Some(pv_p) = self.point(u, v + h).ok() else {
            return Err(ocad_geom::GeomError::NonFinite);
        };
        let Some(pv_m) = self.point(u, v - h).ok() else {
            return Err(ocad_geom::GeomError::NonFinite);
        };
        Ok(((pu_p - pu_m) / (2.0 * h), (pv_p - pv_m) / (2.0 * h)))
    }

    fn window(&self) -> ((f64, f64), (f64, f64)) {
        let (u1, u2, v1, v2) = self.0.bounds();
        ((u1, u2), (v1, v2))
    }

    fn anchor(&self) -> Point3<f64> {
        let ((u0, u1), (v0, v1)) = self.window();
        let um = if u0.is_finite() && u1.is_finite() {
            0.5 * (u0 + u1)
        } else {
            0.0
        };
        let vm = if v0.is_finite() && v1.is_finite() {
            0.5 * (v0 + v1)
        } else {
            0.0
        };
        self.point(um, vm).unwrap_or(Point3::origin())
    }

    fn extent_hint(&self) -> f64 {
        let anchor = self.anchor();
        let ((u0, u1), (v0, v1)) = self.window();
        let mut reach = 1.0f64;
        for i in 0..=4 {
            for j in 0..=4 {
                let u = if u0.is_finite() && u1.is_finite() {
                    u0 + (u1 - u0) * i as f64 / 4.0
                } else {
                    0.0
                };
                let v = if v0.is_finite() && v1.is_finite() {
                    v0 + (v1 - v0) * j as f64 / 4.0
                } else {
                    0.0
                };
                if let Ok(p) = self.point(u, v) {
                    reach = reach.max((p - anchor).norm());
                }
            }
        }
        reach
    }
}

/// Resolves one name into a query side (curve over surface, the
/// reference's lookup order).
fn resolve_side(session: &Session, name: &str) -> Option<Side> {
    if let Some(carrier) = session.carrier3(name) {
        return Some(Side::Curve(curve_side(&carrier)));
    }
    let carrier = session.surface(name)?;
    Some(Side::Surface(surface_side(&carrier)))
}

/// The curve side of a carrier: the analytic payloads unwrap their
/// trimmed wrappers (the window stays the basis window), everything else
/// goes generic.
fn curve_side(carrier: &Carrier3) -> CurveSide {
    match &carrier.curve {
        Curve3::Line(l) => CurveSide::Line(l.clone(), carrier.domain),
        Curve3::Circle(c) => CurveSide::Circle(c.clone(), carrier.domain),
        Curve3::Trimmed(t2) => match &t2.basis {
            Curve3::Line(l) => CurveSide::Line(l.clone(), carrier.domain),
            Curve3::Circle(c) => CurveSide::Circle(c.clone(), carrier.domain),
            _ => CurveSide::Generic(GenericCurve(carrier.clone())),
        },
        _ => CurveSide::Generic(GenericCurve(carrier.clone())),
    }
}

fn surface_side(carrier: &CarrierSurface) -> SurfaceSide {
    match &carrier.surface {
        Surface::Plane(p) => SurfaceSide::Plane(p.clone()),
        Surface::Sphere(s) => SurfaceSide::Sphere(s.clone()),
        Surface::Cylinder(c) => SurfaceSide::Cylinder(c.clone()),
        Surface::Cone(c) => SurfaceSide::Cone(c.clone()),
        Surface::Torus(c) => SurfaceSide::Torus(c.clone()),
        _ => SurfaceSide::Generic(GenericSurface(carrier.clone())),
    }
}

/// `extrema a b [extended]` — the pair dispatch and the result text.
pub fn extrema(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 2 {
        return Err("Syntax error".to_string());
    }
    let extended = args.len() >= 3;
    let first = resolve_side(session, &args[0]).ok_or("Syntax error")?;
    let second = resolve_side(session, &args[1]).ok_or("Syntax error")?;

    let outcome = match (&first, &second) {
        (Side::Curve(a), Side::Curve(b)) => {
            let (ca, cb) = (curve_carrier(a), curve_carrier(b));
            ocad_geomalgo::extrema::curve_curve(&ca, &cb)
        }
        (Side::Curve(a), Side::Surface(b)) => {
            let (ca, cb) = (curve_carrier(a), surface_carrier(b));
            ocad_geomalgo::extrema::curve_surface(&ca, &cb)
        }
        (Side::Surface(a), Side::Curve(b)) => {
            // The reference solves curve-surface and re-maps the sides.
            let (cb, ca) = (curve_carrier(b), surface_carrier(a));
            match ocad_geomalgo::extrema::curve_surface(&cb, &ca) {
                PairExtrema::Points(points) => {
                    PairExtrema::Points(points.into_iter().map(remap_curve_first).collect())
                }
                other => other,
            }
        }
        (Side::Surface(a), Side::Surface(b)) => {
            let (ca, cb) = (surface_carrier(a), surface_carrier(b));
            ocad_geomalgo::extrema::surface_surface(&ca, &cb)
        }
    };

    render(session, &outcome, (&first, &second), extended)
}

/// Re-maps a curve-surface solution so the surface side leads.
fn remap_curve_first(e: ocad_geomalgo::Extremum) -> ocad_geomalgo::Extremum {
    let (params_a, params_b) = match (e.params_b, e.params_a) {
        (SideParams::Curve(tb), SideParams::Surface(ua, va)) => {
            (SideParams::Surface(ua, va), SideParams::Curve(tb))
        }
        (b, a) => (b, a),
    };
    ocad_geomalgo::Extremum {
        point_a: e.point_b,
        point_b: e.point_a,
        sq_dist: e.sq_dist,
        params_a,
        params_b,
    }
}

fn curve_carrier(side: &CurveSide) -> CurveCarrier<'_> {
    match side {
        CurveSide::Line(l, w) => CurveCarrier::Line {
            line: l,
            window: *w,
        },
        CurveSide::Circle(c, w) => CurveCarrier::Circle {
            circle: c,
            window: *w,
        },
        CurveSide::Generic(g) => CurveCarrier::Generic(g),
    }
}

fn surface_carrier(side: &SurfaceSide) -> SurfaceCarrier<'_> {
    match side {
        SurfaceSide::Plane(p) => SurfaceCarrier::Plane(p),
        SurfaceSide::Sphere(s) => SurfaceCarrier::Sphere(s),
        SurfaceSide::Generic(g) => SurfaceCarrier::Param(g),
        // The tube quadrics ride the generic port here (the extrema
        // dispatch resolves them through the parametric tier).
        SurfaceSide::Cylinder(_) | SurfaceSide::Cone(_) | SurfaceSide::Torus(_) => {
            unreachable!("tube quadrics resolve through point_surface_foot")
        }
    }
}

/// The result text and the variable stores of one outcome (the reference
/// command's report shape).
fn render(
    session: &mut Session,
    outcome: &PairExtrema,
    sides: (&Side, &Side),
    extended: bool,
) -> Result<String, String> {
    let mut out = String::new();
    let points = match outcome {
        PairExtrema::Empty => {
            out.push_str("No solutions!\n");
            return Ok(out);
        }
        PairExtrema::Parallel { sq_dist } => {
            out.push_str(&format!(
                "Infinite number of extremas, distance = {}\n",
                occt_double_17(sq_dist.sqrt())
            ));
            return Ok(out);
        }
        PairExtrema::Points(points) => points,
    };

    // The feet slots are positional (the reference's fixed parameter
    // slots): the first carrier owns slot 1 (curve) or 1-2 (surface), the
    // second carrier always starts at slot 3.
    for (index, e) in points.iter().enumerate() {
        let j = index + 1;
        let dist = e.sq_dist.sqrt();
        if dist < 1.0e-16 {
            out.push_str(&format!(
                "Extrema {} is point : {} {} {}\n",
                j,
                occt_double_17(e.point_a.x),
                occt_double_17(e.point_a.y),
                occt_double_17(e.point_a.z)
            ));
            continue;
        }
        let dir = (e.point_b - e.point_a) / dist;
        let line = Line3::try_new(e.point_a, dir).map_err(|e| format!("{e:?}"))?;
        session.set_curve(
            &format!("ext_{j}"),
            Curve3::Trimmed(Box::new(TrimmedCurve3 {
                basis: Curve3::Line(line),
                u1: 0.0,
                u2: dist,
                sense: true,
            })),
        );
        out.push_str(&format!("ext_{j} "));
    }
    if extended {
        let first_surface = matches!(sides.0, Side::Surface(_));
        let second_surface = matches!(sides.1, Side::Surface(_));
        for (index, e) in points.iter().enumerate() {
            let j = index + 1;
            session.set_point3(&format!("ext_{j}_2"), e.point_a);
            session.set_point3(&format!("ext_{j}_3"), e.point_b);
            out.push_str(&format!("ext_{j}_2 ext_{j}_3 "));
        }
        let slots_of = |e: &ocad_geomalgo::Extremum| -> Vec<(usize, f64)> {
            let mut slots = Vec::new();
            match (e.params_a, first_surface) {
                (SideParams::Curve(t), _) => slots.push((1, t)),
                (SideParams::Surface(u, v), true) => slots.extend([(1, u), (2, v)]),
                (SideParams::Surface(u, _), false) => slots.push((1, u)),
            }
            match (e.params_b, second_surface) {
                (SideParams::Curve(t), _) => slots.push((3, t)),
                (SideParams::Surface(u, v), true) => slots.extend([(3, u), (4, v)]),
                (SideParams::Surface(u, _), false) => slots.push((3, u)),
            }
            slots
        };
        // The reference prints the parameters slot-major (all solutions
        // of one slot before the next slot).
        let per_solution: Vec<Vec<(usize, f64)>> = points.iter().map(slots_of).collect();
        for slot in 1..=4 {
            for (k, entries) in per_solution.iter().enumerate() {
                if let Some((_, value)) = entries.iter().find(|(s, _)| *s == slot) {
                    let name = format!("prm_{slot}_{}", k + 1);
                    session.set_num(&name, *value);
                    out.push_str(&name);
                    out.push(' ');
                }
            }
        }
    }
    Ok(out)
}

/// `proj name x y z` — the point projection report.
pub fn proj(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 4 {
        return Err("Use: proj curve/surf x y z".to_string());
    }
    let p = Point3::new(
        crate::session::real(session, &args[1])?,
        crate::session::real(session, &args[2])?,
        crate::session::real(session, &args[3])?,
    );
    let mut out = String::new();
    if let Some(carrier) = session.carrier3(&args[0]) {
        let side = curve_side(&carrier);
        let solutions = point_curve_feet(&side, p);
        for (index, (t, foot, dist)) in solutions.iter().enumerate() {
            let i = index + 1;
            out.push_str(&format!("ext_{i} "));
            if *dist > LINEAR {
                store_segment(session, &format!("ext_{i}"), p, *foot, *dist);
            } else {
                session.set_point3(&format!("ext_{i}"), *foot);
                out.push_str(" Point on curve ");
            }
            out.push_str(&format!(" parameter {i} = {}\n", occt_double_17(*t)));
        }
        return Ok(out);
    }
    let carrier = session.surface(&args[0]).ok_or("Syntax error")?;
    let side = surface_side(&carrier);
    let Some((foot, uv, dist)) = point_surface_foot(&side, p) else {
        return Ok(String::new());
    };
    out.push_str("ext_1 ");
    if dist > LINEAR {
        store_segment(session, "ext_1", p, foot, dist);
    } else {
        session.set_point3("ext_1", foot);
        out.push_str(" Point on surface ");
    }
    out.push_str(&format!(
        " Parameters: {} {}\n",
        occt_double_17(uv.0),
        occt_double_17(uv.1)
    ));
    Ok(out)
}

/// Stores the reference's projection segment: a trimmed line from the
/// query point toward the foot.
fn store_segment(session: &mut Session, name: &str, from: Point3<f64>, to: Point3<f64>, dist: f64) {
    let dir = (to - from) / dist;
    if let Ok(line) = Line3::try_new(from, dir) {
        session.set_curve(
            name,
            Curve3::Trimmed(Box::new(TrimmedCurve3 {
                basis: Curve3::Line(line),
                u1: 0.0,
                u2: dist,
                sense: true,
            })),
        );
    }
}

/// The point-to-curve feet over a resolved curve side, nearest first (the
/// full circle yields the near and far feet; a line its single foot; the
/// generic carrier its sweep-refined nearest).
fn point_curve_feet(side: &CurveSide, p: Point3<f64>) -> Vec<(f64, Point3<f64>, f64)> {
    match side {
        CurveSide::Circle(c, w) => point_circle_windowed(p, c, *w)
            .into_iter()
            .map(|(theta, q, sq)| (theta, q, sq.sqrt()))
            .collect(),
        CurveSide::Line(l, w) => {
            let t = ((p - l.origin()).dot(&l.derivative())).clamp(w.0, w.1);
            let foot = l.point(t);
            vec![(t, foot, (p - foot).norm())]
        }
        CurveSide::Generic(g) => ocad_geom::project::curve_closest_point(g, g.bounds(), p)
            .ok()
            .and_then(|(t, dist)| g.value(t).ok().map(|foot| (t, foot, dist)))
            .into_iter()
            .collect(),
    }
}

/// The point-to-surface foot over a resolved surface side: the exact
/// analytic inverses, `None` where the foot is undefined.
fn point_surface_foot(
    side: &SurfaceSide,
    p: Point3<f64>,
) -> Option<(Point3<f64>, (f64, f64), f64)> {
    match side {
        SurfaceSide::Plane(pl) => {
            let n = pl.normal();
            let foot = p - n * ((p - pl.origin()).dot(&n));
            let rel = foot - pl.origin();
            let uv = (rel.dot(&pl.u_dir()), rel.dot(&pl.v_dir()));
            Some((foot, uv, (p - foot).norm()))
        }
        SurfaceSide::Sphere(s) => {
            let rel = p - s.center();
            let len = rel.norm();
            if len < LINEAR {
                return None;
            }
            let foot = s.center() + rel * (s.radius() / len);
            let uv = SurfaceCarrier::Sphere(s).parameters_of(foot)?;
            Some((foot, uv, (p - foot).norm()))
        }
        SurfaceSide::Cylinder(cyl) => {
            let rel = p - cyl.origin();
            let v = rel.dot(&cyl.axis());
            let radial = rel - cyl.axis() * v;
            let rho = radial.norm();
            if rho < LINEAR {
                return None;
            }
            let u =
                ocad_math::deterministic::atan2(radial.dot(&cyl.y_dir()), radial.dot(&cyl.x_dir()));
            let foot = cyl.point(u, v);
            Some((foot, (u, v), (p - foot).norm()))
        }
        SurfaceSide::Cone(cone) => {
            let rel = p - cone.apex();
            let v = rel.dot(&cone.axis());
            let radial = rel - cone.axis() * v;
            if radial.norm() < LINEAR && v.abs() < LINEAR {
                return None;
            }
            let u = ocad_math::deterministic::atan2(
                radial.dot(&cone.y_dir()),
                radial.dot(&cone.x_dir()),
            );
            let foot = cone.point(u, v);
            Some((foot, (u, v), (p - foot).norm()))
        }
        SurfaceSide::Torus(tor) => {
            let rel = p - tor.center();
            let z = rel.dot(&tor.z_dir());
            let planar = rel - tor.z_dir() * z;
            let rho = planar.norm();
            if rho < LINEAR {
                return None;
            }
            let u =
                ocad_math::deterministic::atan2(planar.dot(&tor.y_dir()), planar.dot(&tor.x_dir()));
            let v = ocad_math::deterministic::atan2(z, rho - tor.major_radius());
            let foot = tor.point(u, v);
            Some((foot, (u, v), (p - foot).norm()))
        }
        SurfaceSide::Generic(g) => {
            let carrier = SurfaceCarrier::Param(g);
            carrier_point_surface(&carrier, p)
        }
    }
}

/// The generic-carrier point foot through the engine's public point
/// projection.
fn carrier_point_surface(
    carrier: &ocad_geomalgo::SurfaceCarrier<'_>,
    p: nalgebra::Point3<f64>,
) -> Option<(nalgebra::Point3<f64>, (f64, f64), f64)> {
    carrier.point_surface(p)
}

/// `xdistcs curve surface t1 t2 nbpoints [tol [warn_tol]]` (the reference
/// projection-check command): probe `nbpoints` curve points and report
/// each point's distance to the surface, ` T=<t>\tD=<d>\n` per sample
/// (prefixed `Error in <curve>:` or `Attention (critical value of
/// tolerance) :` past the respective thresholds), then the running
/// maximum's distance and parameter. A sample the curve cannot evaluate
/// contributes nothing (the reference's evaluation error).
pub fn xdistcs(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 5 {
        return Err("Use: xdistcs curve surface t1 t2 nbpoints [tol [warn_tol]]".to_string());
    }
    let Some(curve_carrier) = session.carrier3(&args[0]) else {
        return Err(format!("Error: {} is not a curve!", args[0]));
    };
    let surface_carrier = session
        .surface(&args[1])
        .ok_or(format!("Error: {} is not a surface!", args[1]))?;
    let t1 = crate::session::real(session, &args[2])?;
    let t2 = crate::session::real(session, &args[3])?;
    // The reference's permissive integers: a failed parse reads 0.
    let nbpoints = crate::session::try_real(session, &args[4])
        .map(|v| v as i32)
        .unwrap_or(0)
        .max(0) as usize;
    let error_tol = match args.get(5) {
        Some(text) => crate::session::real(session, text)?,
        None => f64::INFINITY,
    };
    let warn_tol = match args.get(6) {
        Some(text) => crate::session::real(session, text)?,
        None => f64::INFINITY,
    };
    let side = surface_side(&surface_carrier);
    let mut out = String::new();
    let mut max_dist = 0.0f64;
    let mut max_param = 0.0f64;
    if nbpoints > 0 {
        let step = (t2 - t1) / (nbpoints as f64 - 1.0);
        for i in 0..nbpoints {
            let t = if i + 1 == nbpoints {
                t2
            } else {
                t1 + i as f64 * step
            };
            let Ok(p) = curve_carrier.point(t) else {
                continue;
            };
            let Some((_, _, dist)) = point_surface_foot(&side, p) else {
                continue;
            };
            if dist > error_tol {
                out.push_str(&format!("Error in {}:", args[0]));
            } else if dist > warn_tol {
                out.push_str("Attention (critical value of tolerance) :");
            }
            out.push_str(&format!(
                " T={}	D={}
",
                t, dist
            ));
            if dist > max_dist {
                max_dist = dist;
                max_param = t;
            }
        }
    }
    out.push_str(&format!(
        "Max distance = {}
",
        max_dist
    ));
    out.push_str(&format!(
        "Param = {}
",
        max_param
    ));
    Ok(out)
}

// ---------------------------------------------------------------------------
// distmini — the reference extrema command: the minimum distance between two
// stored shapes, stored as the numeric variable `<name>_val` plus the
// solution vertex/segment body under `<name>` (the corpus `get_element`
// locator reads the value back through `dump <name>_val`).
// ---------------------------------------------------------------------------

/// Dense sample points of one stored shape: vertices and edge curves (the
/// face interiors enter through the projection arm of [`face_interior_foot`]).
fn distmini_samples(body: &Body) -> Vec<Point3<f64>> {
    let topo = body.topo();
    let mut out = Vec::new();
    for k in 0..topo.len_vertices() as u32 {
        if let Ok(point) = body.point(VertexId(k)) {
            out.push(point);
        }
    }
    let samples = 128usize;
    for k in 0..topo.len_edges() as u32 {
        let edge = EdgeId(k);
        let Ok(geometry) = body.edge(edge) else {
            continue;
        };
        if geometry.degenerated {
            continue;
        }
        for step in 0..=samples {
            let parameter = geometry.range.0
                + (geometry.range.1 - geometry.range.0) * step as f64 / samples as f64;
            if let Ok(point) = geometry.curve.point(parameter) {
                out.push(point);
            }
        }
    }
    out
}

/// The surface point of `face` closest to `query` when the query's own
/// surface parameters land inside the face's loop region (even-odd over the
/// dense loop image in `(u, v)`); `None` when the projection test cannot
/// decide or the query projects outside.
fn face_interior_foot(body: &Body, face: FaceId, query: Point3<f64>) -> Option<Point3<f64>> {
    let geometry = body.face(face).ok()?;
    let loops = body.topo().face_loops(face)?;
    let (qu, qv) = ocad_topoalgo::surface_to_uv(&geometry.surface, query).ok()?;
    let mut crossings = 0usize;
    let mut resolved = false;
    for loop_ in loops {
        let mut previous: Option<(f64, f64)> = None;
        for use_ in &loop_.uses {
            let edge_geometry = body.edge(use_.edge).ok()?;
            if edge_geometry.degenerated {
                continue;
            }
            let start_v = body.topo().edge_start(use_.edge)?;
            let end_v = body.topo().edge_end(use_.edge)?;
            let start_point = body.point(start_v).ok()?;
            let end_point = body.point(end_v).ok()?;
            let curve_start = edge_geometry.curve.point(edge_geometry.range.0).ok()?;
            let curve_end = edge_geometry.curve.point(edge_geometry.range.1).ok()?;
            let scale = 1.0
                + start_point
                    .coords
                    .abs()
                    .max()
                    .max(end_point.coords.abs().max())
                    .max(curve_start.coords.abs().max())
                    .max(curve_end.coords.abs().max());
            let tol = 1.0e-6 * scale;
            let range_from_start = if start_v == end_v {
                true
            } else {
                (curve_start - start_point).norm() <= tol && (curve_end - end_point).norm() <= tol
            };
            let reverse_sampling = range_from_start != use_.sense.is_forward();
            let steps = 48usize;
            for step in 0..=steps {
                let fraction = step as f64 / steps as f64;
                let parameter = if reverse_sampling {
                    edge_geometry.range.1
                        + (edge_geometry.range.0 - edge_geometry.range.1) * fraction
                } else {
                    edge_geometry.range.0
                        + (edge_geometry.range.1 - edge_geometry.range.0) * fraction
                };
                let point = edge_geometry.curve.point(parameter).ok()?;
                let (u, v) = ocad_topoalgo::surface_to_uv(&geometry.surface, point).ok()?;
                if let Some((pu, pv)) = previous {
                    if (pv > qv) != (v > qv) {
                        let t = (qv - pv) / (v - pv);
                        let crossing_u = pu + t * (u - pu);
                        if crossing_u > qu {
                            crossings += 1;
                        }
                    }
                }
                previous = Some((u, v));
                resolved = true;
            }
        }
    }
    if !resolved || crossings.is_multiple_of(2) {
        return None;
    }
    geometry.surface.point(qu, qv).ok()
}

/// The minimum distance between two stored shapes: boundary samples of each
/// side against the other, plus the interior surface feet of each face.
fn shape_distance(a: &Body, b: &Body) -> Option<f64> {
    let samples_a = distmini_samples(a);
    let samples_b = distmini_samples(b);
    let mut best: Option<f64> = None;
    let mut consider = |p: Point3<f64>, q: Point3<f64>| {
        let distance = (p - q).norm();
        if best.is_none_or(|current| distance < current) {
            best = Some(distance);
        }
    };
    for p in &samples_a {
        for q in &samples_b {
            consider(*p, *q);
        }
    }
    for k in 0..a.topo().len_faces() as u32 {
        let face = FaceId(k);
        for q in &samples_b {
            if let Some(point) = face_interior_foot(a, face, *q) {
                consider(point, *q);
            }
        }
    }
    for k in 0..b.topo().len_faces() as u32 {
        let face = FaceId(k);
        for p in &samples_a {
            if let Some(point) = face_interior_foot(b, face, *p) {
                consider(*p, point);
            }
        }
    }
    best
}

/// The sample point of `within` closest to any sample of `other` (the
/// distmini solution foot on `within`).
fn nearest_sample(within: &Body, other: &Body) -> Point3<f64> {
    let samples = distmini_samples(within);
    let targets = distmini_samples(other);
    let mut best = samples.first().copied().unwrap_or_else(Point3::origin);
    let mut best_distance = f64::INFINITY;
    for p in &samples {
        for q in &targets {
            let distance = (*p - *q).norm();
            if distance < best_distance {
                best_distance = distance;
                best = *p;
            }
        }
    }
    best
}

/// `distmini name shape1 shape2 [deflection] [-parallel]`.
///
/// A null operand (a missing name or a non-shape variable) never raises:
/// the reference's `BRepExtrema_DistShapeShape` run over a null shape just
/// reports no distance and returns success, which the corpus `get_element`
/// locator relies on while it walks every directory entry.
pub fn distmini(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 3 || args.len() > 5 {
        return Err(String::new());
    }
    let name = args[0].clone();
    let first = session.shape(&args[1]);
    let second = session.shape(&args[2]);
    let (Some(first), Some(second)) = (first, second) else {
        session.out.push_str(
            "problem: no distance is found
",
        );
        return Ok(String::new());
    };
    let Some(distance) = shape_distance(&first, &second) else {
        session.out.push_str(
            "problem: no distance is found
",
        );
        return Ok(String::new());
    };
    session.set_num(&format!("{name}_val"), distance);
    // The solution body: the two feet joined by an edge (a single vertex
    // body when the shapes touch).
    let foot_a = nearest_sample(&first, &second);
    let foot_b = nearest_sample(&second, &first);
    let mut body = Body::new();
    let v0 = body.add_vertex(foot_a);
    let gap = (foot_a - foot_b).norm();
    if gap > 1.0e-9 {
        let line = Line3::try_new(foot_a, (foot_b - foot_a) / gap).map_err(|_| String::new())?;
        let v1 = body.add_vertex(foot_b);
        let _ = body.add_edge(
            v0,
            v1,
            Curve3::Line(line),
            (0.0, gap),
            crate::bodies::t().linear,
        );
    }
    session.set_shape(&name, body);
    session.mark_wire_shape(&name);
    Ok(format!(
        "\"distmini\" command returns:\n{name}_val \nOutput is complete.\n"
    ))
}

#[cfg(test)]
mod tests;
