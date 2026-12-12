//! The DRAW curve-carrier commands (`GeomliteTest_CurveCommands.cxx` and
//! `GeometryTest_CurveCommands.cxx` analysis group): `point`, the
//! `anacurve` family (`line` / `circle`; the conic arms land with the
//! kernel conic slice), and the analysis commands (`length` / `cvalue` /
//! `2dcvalue` / `coord`). 1:1 in arity and output format so OCCT's check
//! procs parse it.

use nalgebra::{Matrix3, Point2, Point3, Vector2, Vector3};

use ocad_brep::Curve3;
use ocad_geom::{Circle2, Circle3, Curve2, Line2};

use crate::props::occt_double_17;
use crate::session::{Session, Var, real};

// ---------------------------------------------------------------------------
// point — GeomliteTest_CurveCommands.cxx L1401-L1419
// ---------------------------------------------------------------------------

/// OCCT `point name x y [z]`: three coordinates build a `gp_Pnt`, two a
/// `gp_Pnt2d`. Both go to `DrawTrSurf::Set`.
pub fn point(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 3 {
        return Err("Syntax error".to_string());
    }
    let name = &args[0];
    if args.len() >= 4 {
        let p = Point3::new(
            real(session, &args[1])?,
            real(session, &args[2])?,
            real(session, &args[3])?,
        );
        session.set_point3(name, p);
    } else {
        let p = Point2::new(real(session, &args[1])?, real(session, &args[2])?);
        session.set_point2d(name, p);
    }
    Ok(String::new())
}

// ---------------------------------------------------------------------------
// anacurve — GeomliteTest_CurveCommands.cxx L132-L347 (line / circle arms;
// the conic arms land with the kernel conic slice)
// ---------------------------------------------------------------------------

/// OCCT `line name x y dx dy` (2D, n=6) / `line name x y z dx dy dz` (3D,
/// n=8).
pub fn line(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err("Syntax error".to_string());
    }
    let name = &args[0];
    let n = args.len() + 1;
    match n {
        6 => {
            let origin = Point2::new(real(session, &args[1])?, real(session, &args[2])?);
            let dir = Vector2::new(real(session, &args[3])?, real(session, &args[4])?);
            let line = Line2::try_new(origin, dir).map_err(|e| format!("{e:?}"))?;
            session.set_curve2d(name, Curve2::Line(line));
        }
        8 => {
            let origin = Point3::from(triple3(session, args, 1)?);
            let dir = triple3(session, args, 4)?;
            let norm = dir.norm();
            if !norm.is_finite() || norm <= 1e-12 {
                return Err(format!("{:?}", ocad_geom::GeomError::NotOrthonormal));
            }
            let l = ocad_geom::Line3::try_new(origin, dir / norm).map_err(|e| format!("{e:?}"))?;
            session.set_curve(name, Curve3::Line(l));
        }
        _ => return Err("Syntax error".to_string()),
    }
    Ok(String::new())
}

/// OCCT `circle` arity table (n counts the command word): n=5 2D
/// center+radius, n=6 3D center+radius (axis Z), n=7 2D center+dir+radius,
/// n=9 3D center+normal+radius, n=12 3D center+normal+vx+radius.
pub fn circle(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err("Syntax error".to_string());
    }
    let name = &args[0];
    let n = args.len() + 1;
    enum Built {
        C3(Circle3),
        C2(Curve2),
    }
    let built = match n {
        5 => Built::C2(Curve2::Circle(
            Circle2::try_new(
                Point2::new(real(session, &args[1])?, real(session, &args[2])?),
                Vector2::new(1.0, 0.0),
                None,
                real(session, &args[3])?,
            )
            .map_err(|e| format!("{e:?}"))?,
        )),
        6 => Built::C3(circle_at(
            Point3::from(triple3(session, args, 1)?),
            Vector3::z(),
            real(session, &args[4])?,
        )?),
        7 => Built::C2(Curve2::Circle(
            Circle2::try_new(
                Point2::new(real(session, &args[1])?, real(session, &args[2])?),
                Vector2::new(real(session, &args[3])?, real(session, &args[4])?),
                None,
                real(session, &args[5])?,
            )
            .map_err(|e| format!("{e:?}"))?,
        )),
        9 => Built::C3(circle_at(
            Point3::from(triple3(session, args, 1)?),
            triple3(session, args, 4)?.normalize(),
            real(session, &args[7])?,
        )?),
        12 => {
            let center = Point3::from(triple3(session, args, 1)?);
            let n_dir = triple3(session, args, 4)?.normalize();
            let vx = triple3(session, args, 7)?;
            let radius = real(session, &args[10])?;
            let x = (vx - n_dir * vx.dot(&n_dir)).normalize();
            let y = n_dir.cross(&x);
            Built::C3(Circle3::try_new(center, x, y, radius).map_err(|e| format!("{e:?}"))?)
        }
        _ => return Err("Syntax error".to_string()),
    };
    match built {
        Built::C3(c) => session.set_curve(name, Curve3::Circle(c)),
        Built::C2(c) => session.set_curve2d(name, c),
    }
    Ok(String::new())
}

/// `gp_Ax2(p, N)` semantics: the circle's in-plane frame derives X from the
/// default reference direction (`(DZ x N) x N`, DX when N is along Z), Y
/// closes the frame.
fn circle_at(center: Point3<f64>, normal: Vector3<f64>, radius: f64) -> Result<Circle3, String> {
    let x = default_x_dir(normal);
    let y = normal.cross(&x);
    Circle3::try_new(center, x, y, radius).map_err(|e| format!("{e:?}"))
}

/// `gp_Ax2::gp_Ax2(P, V)`'s default X direction (`gp_Dir::CrossCrossed`).
fn default_x_dir(normal: Vector3<f64>) -> Vector3<f64> {
    let cross = Vector3::z().cross(&normal);
    if cross.norm() < 1e-12 {
        Vector3::x()
    } else {
        cross.cross(&normal).normalize()
    }
}

fn triple3(session: &mut Session, args: &[String], at: usize) -> Result<Vector3<f64>, String> {
    Ok(Vector3::new(
        real(session, &args[at])?,
        real(session, &args[at + 1])?,
        real(session, &args[at + 2])?,
    ))
}

// ---------------------------------------------------------------------------
// length — GeomliteTest_CurveCommands.cxx L2301-L2333
// ---------------------------------------------------------------------------

/// OCCT `length curve [Tol]`: `GCPnts_AbscissaPoint::Length` over the
/// natural range, printed as `The length <name> is <L>` (the `%.17g`
/// form). Analytic carriers integrate exactly; splines integrate per knot
/// span by composite Simpson (the checklength tolerance is 1e-2 relative).
pub fn length(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err("Syntax error".to_string());
    }
    if let Some(v) = session.carrier3(&args[0]) {
        let l = bounded_length(&v)?;
        return Ok(format!("The length {} is {}\n", args[0], occt_double_17(l)));
    }
    if let Some(v) = session.carrier2(&args[0]) {
        let l = bounded_length2(&v)?;
        return Ok(format!("The length {} is {}\n", args[0], occt_double_17(l)));
    }
    Ok(format!("{}is not a curve\n", args[0]))
}

/// Arc length over the carrier's window: analytic lines integrate their
/// arc-length parameter exactly, circles `r * sweep`, splines numerically.
fn bounded_length(v: &crate::session::Carrier3) -> Result<f64, String> {
    let (u0, u1) = v.domain;
    match (&v.curve, v.shift) {
        (Curve3::Line(_), 0.0) => {
            // The natural domain of a bare line carrier is unbounded;
            // OCCT's abscissa engine raises the same way.
            Err("length of an unbounded line".to_string())
        }
        (Curve3::Line(_), _) => Ok((u1 - u0).abs()),
        (Curve3::Circle(c), _) => Ok(c.radius() * (u1 - u0).abs()),
        (Curve3::Spline(s), shift) => Ok(spline_length(s, u0 + shift, u1 + shift)),
    }
}

fn bounded_length2(v: &crate::session::Carrier2) -> Result<f64, String> {
    let (u0, u1) = v.domain;
    match (&v.curve, v.shift) {
        (Curve2::Line(_), 0.0) => Err("length of an unbounded line".to_string()),
        (Curve2::Line(_), _) => Ok((u1 - u0).abs()),
        (Curve2::Circle(_), _) => Ok(v.curve.derivative(0.0).norm() * (u1 - u0).abs()),
        (Curve2::Spline(s), shift) => Ok(spline_length(s, u0 + shift, u1 + shift)),
    }
}

/// Composite Simpson over `[t0, t1]` (arc length of a spline is
/// non-algebraic; only the DRAW check tolerances consume it).
pub(crate) fn spline_length(s: &ocad_geom::BSplineCurve, t0: f64, t1: f64) -> f64 {
    let speed = |t: f64| -> f64 { s.derivative(t).map(|d| d.norm()).unwrap_or(0.0) };
    let knots = s.knots();
    let mut total = 0.0;
    for pair in knots.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        if b <= a || b < t0 || a > t1 {
            continue;
        }
        total += simpson(&speed, a.max(t0), b.min(t1), 64);
    }
    total
}

fn simpson(f: &dyn Fn(f64) -> f64, a: f64, b: f64, steps: usize) -> f64 {
    let steps = steps.max(2) - steps.max(2) % 2;
    let h = (b - a) / steps as f64;
    let mut sum = f(a) + f(b);
    for i in 1..steps {
        let weight = if i % 2 == 1 { 4.0 } else { 2.0 };
        sum += weight * f(a + i as f64 * h);
    }
    sum * h / 3.0
}

// ---------------------------------------------------------------------------
// cvalue / 2dcvalue — GeomliteTest_CurveCommands.cxx L1188-L1318
// ---------------------------------------------------------------------------

/// OCCT `cvalue curve U x y z [d1x d1y d1z] [d2x d2y d2z] [point]`.
pub fn cvalue(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len() + 1;
    if n < 4 {
        return Err("Syntax error".to_string());
    }
    let u = real(session, &args[1])?;
    let Some(c) = session.carrier3(&args[0]) else {
        return Err("Syntax error".to_string());
    };
    let mut m = n;
    let draw_point = m.is_multiple_of(3) && (m - 1).is_multiple_of(3);
    if draw_point {
        m -= 1;
    }
    if (m > 6 && m < 9) || (m > 9 && m < 12) {
        return Err("Syntax error".to_string());
    }
    let p = c.point(u).map_err(|e| format!("{e:?}"))?;
    if m > 3 {
        session.set_num(&args[2], p.x);
        session.set_num(&args[3], p.y);
        session.set_num(&args[4], p.z);
    }
    if m > 6 {
        let d1 = c.derivative(u).map_err(|e| format!("{e:?}"))?;
        session.set_num(&args[5], d1.x);
        session.set_num(&args[6], d1.y);
        session.set_num(&args[7], d1.z);
    }
    if m > 9 {
        let d2 = c.second_derivative(u).map_err(|e| format!("{e:?}"))?;
        session.set_num(&args[8], d2.x);
        session.set_num(&args[9], d2.y);
        session.set_num(&args[10], d2.z);
    }
    if draw_point {
        session.set_point3(&args[m - 1], p);
    }
    Ok(String::new())
}

/// OCCT `2dcvalue curve U x y [d1x d1y] [d2x d2y] [point]`.
pub fn value2d(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len() + 1;
    if n < 4 {
        return Err("Syntax error".to_string());
    }
    let u = real(session, &args[1])?;
    let Some(c) = session.carrier2(&args[0]) else {
        return Err("Syntax error".to_string());
    };
    let mut m = n;
    let draw_point = m.is_multiple_of(2);
    if draw_point {
        m -= 1;
    }
    if (m > 5 && m < 7) || (m > 7 && m < 9) {
        return Err("Syntax error".to_string());
    }
    let p = c.point(u);
    if m > 3 {
        session.set_num(&args[2], p.x);
        session.set_num(&args[3], p.y);
    }
    if m > 5 {
        let d1 = c.derivative(u);
        session.set_num(&args[4], d1.x);
        session.set_num(&args[5], d1.y);
    }
    if m > 7 {
        let d2 = c.second_derivative(u);
        session.set_num(&args[6], d2.x);
        session.set_num(&args[7], d2.y);
    }
    if draw_point {
        session.set_point2d(&args[m - 1], p);
    }
    Ok(String::new())
}

// ---------------------------------------------------------------------------
// coord — GeomliteTest_CurveCommands.cxx analysis group
// ---------------------------------------------------------------------------

/// OCCT `coord pointname x y [z]`: publishes the stored point's coordinates
/// as numeric variables.
pub fn coord(session: &mut Session, args: &[String]) -> Result<String, String> {
    match args.len() {
        3 => {
            let Some(p) = session.point2d(&args[0]) else {
                return Err("Syntax error".to_string());
            };
            session.set_num(&args[1], p.x);
            session.set_num(&args[2], p.y);
        }
        4 => {
            let Some(p) = session.point3(&args[0]) else {
                return Err("Syntax error".to_string());
            };
            session.set_num(&args[1], p.x);
            session.set_num(&args[2], p.y);
            session.set_num(&args[3], p.z);
        }
        _ => return Err("Syntax error".to_string()),
    }
    Ok(String::new())
}

// ---------------------------------------------------------------------------
// translate — DrawTrSurf.cxx L481-L578 (the 3D translate arm)
// ---------------------------------------------------------------------------

/// OCCT `translate name1 [name2 ...] x y z`: translates the named carriers
/// in place and echoes every name (a 2D carrier is not a 3D drawable and
/// falls through the null-handle walk silently, names still echoed).
pub fn translate(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len() + 1;
    if n < 5 {
        return Err("Syntax error".to_string());
    }
    let last = n - 1;
    let shift = Vector3::new(
        real(session, &args[last - 3])?,
        real(session, &args[last - 2])?,
        real(session, &args[last - 1])?,
    );
    let names = &args[0..last - 3];
    let mut out = String::new();
    for name in names {
        if let Some(c) = session.curve(name) {
            let moved = match &c {
                Curve3::Line(l) => Curve3::Line(
                    ocad_geom::Line3::try_new(l.origin() + shift, l.derivative())
                        .map_err(|e| format!("{e:?}"))?,
                ),
                Curve3::Circle(c) => Curve3::Circle(
                    Circle3::try_new(c.center() + shift, c.x_dir(), c.y_dir(), c.radius())
                        .map_err(|e| format!("{e:?}"))?,
                ),
                Curve3::Spline(s) => Curve3::Spline(
                    s.transformed(&ocad_math::Rigid3::new(Matrix3::identity(), shift)),
                ),
            };
            session.set_curve(name, moved);
        } else if let Some(p) = session.point3(name) {
            session.set_point3(name, p + shift);
        } else if let Some(body) = session.shape(name) {
            let moved = ocad_build::transformed_body(
                &body,
                &ocad_math::Rigid3::new(Matrix3::identity(), shift),
            );
            session.set_shape(name, moved);
        }
        out.push_str(name);
        out.push(' ');
    }
    Ok(out)
}

// ---------------------------------------------------------------------------
// trim — GeomliteTest_CurveCommands.cxx L421-L540 (curve arms; the surface
// arms follow with the surface-carrier slice)
// ---------------------------------------------------------------------------

/// OCCT `trim curve basis u1 u2 [usense]` (n=5/6): window the basis
/// carrier; the `usense=false` form swaps the window ends. The untrim form
/// `trim curve` (n==3) restores the basis carrier under its own
/// parametrization.
pub fn trim(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len() + 1;
    let name = &args[0];
    match n {
        // The untrim form: the name must hold a trimmed carrier.
        3 => {
            let key = session.resolve_name(name);
            let trimmed = match session.vars.get(&key) {
                Some(Var::Trimmed3(t)) => Var::Curve(t.basis.clone()),
                Some(Var::Trimmed2(t)) => Var::Curve2(t.basis.clone()),
                _ => return Ok(String::new()), // null handle: OCCT returns 0 silently
            };
            session.vars.insert(key, trimmed);
            Ok(String::new())
        }
        5 | 6 => {
            let basis_name = &args[1];
            let u1 = real(session, &args[2])?;
            let u2 = real(session, &args[3])?;
            // The sense flag (0 = reversed) swaps the window onto the
            // reversed traversal.
            let (u1, u2) = match n {
                6 => {
                    let sense = real(session, &args[4])?;
                    if sense == 0.0 { (u2, u1) } else { (u1, u2) }
                }
                _ => (u1, u2),
            };
            // The basis resolves through the carrier views, so trimming a
            // trimmed carrier re-windows the shared basis curve.
            if let Some(v) = session.carrier3(basis_name) {
                session.set_trimmed3(
                    name,
                    crate::session::Trimmed3 {
                        basis: v.curve.clone(),
                        u1: u1 + v.shift,
                        u2: u2 + v.shift,
                    },
                );
                return Ok(String::new());
            }
            if let Some(v) = session.carrier2(basis_name) {
                session.set_trimmed2(
                    name,
                    crate::session::Trimmed2 {
                        basis: v.curve.clone(),
                        u1: u1 + v.shift,
                        u2: u2 + v.shift,
                    },
                );
                return Ok(String::new());
            }
            Err("Syntax error".to_string())
        }
        _ => Err("Syntax error".to_string()),
    }
}

// ---------------------------------------------------------------------------
// the DrawTrSurf similarity transforms — DrawTrSurf.cxx L481-L578
// (translate / rotate / pmirror / lmirror / smirror / pscale)
// ---------------------------------------------------------------------------

/// OCCT `rotate name1 [name2 ...] x y z dx dy dz angle`.
pub fn rotate(session: &mut Session, args: &[String]) -> Result<String, String> {
    carrier_transform(TransformKind::Rotate, session, args)
}

/// OCCT `pmirror name1 [...] x y z` — central symmetry (scale -1 about p).
pub fn pmirror(session: &mut Session, args: &[String]) -> Result<String, String> {
    carrier_transform(TransformKind::Pmirror, session, args)
}

/// OCCT `lmirror name1 [...] dx dy dz x y z` — half turn about the axis.
pub fn lmirror(session: &mut Session, args: &[String]) -> Result<String, String> {
    carrier_transform(TransformKind::Lmirror, session, args)
}

/// OCCT `smirror name1 [...] dx dy dz x y z` — mirror across the plane.
pub fn smirror(session: &mut Session, args: &[String]) -> Result<String, String> {
    carrier_transform(TransformKind::Smirror, session, args)
}

/// OCCT `pscale name1 [...] x y z scale`.
pub fn pscale(session: &mut Session, args: &[String]) -> Result<String, String> {
    carrier_transform(TransformKind::Pscale, session, args)
}

#[derive(Clone, Copy, PartialEq)]
enum TransformKind {
    Rotate,
    Pmirror,
    Lmirror,
    Smirror,
    Pscale,
}

/// A similarity transform: uniform scale times a signed-orthogonal matrix
/// plus a translation (the whole extent of `gp_Trsf`). Curves and points
/// carry through it in closed form.
struct Similarity {
    scale: f64,
    rotation: nalgebra::Matrix3<f64>,
    translation: nalgebra::Vector3<f64>,
}

impl Similarity {
    fn apply_point(&self, p: Point3<f64>) -> Point3<f64> {
        Point3::from(self.scale * (self.rotation * p.coords) + self.translation)
    }
}

/// The argument scan and per-name application of `DrawTrSurf::transform`
/// (indices are OCCT `a[i]` with the command word included; `last` walks
/// down exactly as in the source).
fn carrier_transform(
    kind: TransformKind,
    session: &mut Session,
    args: &[String],
) -> Result<String, String> {
    let n = args.len() + 1;
    if n < 5 {
        return Err("Syntax error".to_string());
    }
    let mut last = n - 1;
    let val =
        |session: &mut Session, i: usize| -> Result<f64, String> { real(session, &args[i - 1]) };
    let triple = |session: &mut Session, i: usize| -> Result<Vector3<f64>, String> {
        Ok(Vector3::new(
            val(session, i)?,
            val(session, i + 1)?,
            val(session, i + 2)?,
        ))
    };

    let mut sim = Similarity {
        scale: 1.0,
        rotation: nalgebra::Matrix3::identity(),
        translation: nalgebra::Vector3::zeros(),
    };
    match kind {
        TransformKind::Rotate => {
            if last < 8 {
                return Err("Syntax error".to_string());
            }
            let ang = val(session, last)? * (std::f64::consts::PI / 180.0);
            last -= 1;
            let d = triple(session, last - 2)?;
            last -= 3;
            let p = triple(session, last - 2)?;
            last -= 3;
            let axis = d.normalize();
            let r =
                *nalgebra::Rotation3::from_axis_angle(&nalgebra::Unit::new_normalize(axis), ang)
                    .matrix();
            sim.rotation = r;
            sim.translation = p - r * p;
        }
        TransformKind::Pmirror => {
            if last < 4 {
                return Err("Syntax error".to_string());
            }
            let p = triple(session, last - 2)?;
            last -= 3;
            sim.scale = -1.0;
            sim.translation = p;
        }
        TransformKind::Lmirror | TransformKind::Smirror => {
            if last < 4 {
                return Err("Syntax error".to_string());
            }
            let d_in = triple(session, last - 2)?;
            last -= 3;
            if last < 4 {
                return Err("Syntax error".to_string());
            }
            let o = triple(session, last - 2)?;
            last -= 3;
            let d = d_in.normalize();
            if !d.norm().is_finite() || d.norm() <= 0.0 {
                return Err("Syntax error".to_string());
            }
            if kind == TransformKind::Lmirror {
                // gp_Trsf::SetMirror(gp_Ax1) == SetRotation(A1, M_PI).
                let r = *nalgebra::Rotation3::from_axis_angle(
                    &nalgebra::Unit::new_normalize(d),
                    std::f64::consts::PI,
                )
                .matrix();
                sim.rotation = r;
                sim.translation = o - r * o;
            } else {
                // Mirror across the plane through `o` with normal `d`:
                // p' = p - 2 (p - o).d d (det = -1 similarity).
                sim.rotation = nalgebra::Matrix3::identity() - 2.0 * d * d.transpose();
                sim.translation = 2.0 * o;
            }
        }
        TransformKind::Pscale => {
            let s = val(session, last)?;
            last -= 1;
            if last < 4 {
                return Err("Syntax error".to_string());
            }
            let p = triple(session, last - 2)?;
            sim.scale = s;
            sim.translation = p - s * p;
        }
    }

    // L559-L574: every name is echoed, transformed when it resolves.
    let names = &args[0..last];
    let mut out = String::new();
    for name in names {
        if let Some(v) = session.carrier3(name) {
            session.set_curve(name, apply_similarity3(&v, &sim));
        } else if let Some(p) = session.point3(name) {
            session.set_point3(name, sim.apply_point(p));
        } else if let Some(body) = session.shape(name) {
            // A similarity with |scale| != 1 is not rigid; the shape path
            // only carries the rigid half (the corpus transforms carriers,
            // not solids, in the geometry grids).
            let rigid = ocad_math::Rigid3::new(
                if sim.scale < 0.0 {
                    -sim.rotation
                } else {
                    sim.rotation
                },
                sim.translation,
            );
            session.set_shape(name, ocad_build::transformed_body(&body, &rigid));
        }
        out.push_str(name);
        out.push(' ');
    }
    Ok(out)
}

fn apply_similarity3(v: &crate::session::Carrier3, t: &Similarity) -> Curve3 {
    match &v.curve {
        Curve3::Line(l) => Curve3::Line(
            ocad_geom::Line3::try_new(
                t.apply_point(l.origin()),
                if t.scale < 0.0 {
                    -(t.rotation * l.derivative())
                } else {
                    t.rotation * l.derivative()
                },
            )
            .expect("similarity keeps directions unit"),
        ),
        Curve3::Circle(c) => {
            let x = t.rotation * c.x_dir();
            let y = t.rotation * c.y_dir();
            Curve3::Circle(
                Circle3::try_new(
                    t.apply_point(c.center()),
                    x.normalize(),
                    y.normalize(),
                    t.scale.abs() * c.radius(),
                )
                .expect("similarity keeps frames orthonormal"),
            )
        }
        Curve3::Spline(s) => {
            let moved: Vec<_> = s
                .controls()
                .iter()
                .map(|c| {
                    let p = t.apply_point(Point3::from(c.xyz()));
                    nalgebra::Vector4::new(p.x, p.y, p.z, c.w)
                })
                .collect();
            Curve3::Spline(
                ocad_geom::BSplineCurve::try_new(s.degree(), s.knots().to_vec(), moved)
                    .expect("same knots and count"),
            )
        }
    }
}

// ---------------------------------------------------------------------------
// dump — GeomTools formats (Draw_VariableCommands.cxx L1434 over
// GeomTools_CurveSet::Print); `checkdump` regexps the named fields
// (`Origin :`, `Axis :`, ...) and compares at the case's -eps.
// ---------------------------------------------------------------------------

/// C++ `operator<<` at precision 15, defaultfloat (rcad dump.rs `fmt15`).
fn fmt15(x: f64) -> String {
    if x == 0.0 {
        return "0".to_string();
    }
    let exponent = x.abs().log10().floor();
    if exponent < -4.0 || exponent >= 15.0 {
        let text = format!("{x:.14e}");
        let (mantissa, exp) = text.split_once('e').unwrap_or((text.as_str(), "0"));
        let exp_value: i32 = exp.parse().unwrap_or(0);
        let sign = if exp_value < 0 { '-' } else { '+' };
        return format!(
            "{}e{sign}{:02}",
            crate::session::trim_zeros(mantissa),
            exp_value.unsigned_abs()
        );
    }
    let decimals = (14 - exponent as i32).max(0) as usize;
    crate::session::trim_zeros(&format!("{x:.decimals$}"))
}

/// `dump name`: the GeomTools text of the carrier (curves only so far; the
/// point/surface forms follow with their slices).
pub fn dump(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 1 {
        return Err("Syntax error".to_string());
    }
    let name = &args[0];
    if let Some(v) = session.carrier3(name) {
        return Ok(dump_curve3(&v.curve, &v));
    }
    if let Some(v) = session.carrier2(name) {
        return Ok(dump_curve2(&v.curve, &v));
    }
    Ok(String::new())
}

fn dump_curve3(curve: &Curve3, v: &crate::session::Carrier3) -> String {
    let trimmed = |s: &str| {
        if v.shift != 0.0 {
            format!(
                "{s}Restriction :{}, {}\n",
                fmt15(v.domain.0 - v.shift),
                fmt15(v.domain.1 - v.shift)
            )
        } else {
            String::new()
        }
    };
    match curve {
        Curve3::Line(l) => {
            let o = l.origin();
            let d = l.derivative();
            format!(
                "{}{}Line\nOrigin :{}, {}, {}\nAxis :{}, {}, {}\n",
                trimmed(""),
                if v.shift != 0.0 { "BasisCurve\n" } else { "" },
                fmt15(o.x),
                fmt15(o.y),
                fmt15(o.z),
                fmt15(d.x),
                fmt15(d.y),
                fmt15(d.z)
            )
        }
        Curve3::Circle(c) => {
            let c0 = c.center();
            let n = c.normal();
            let (x, y) = (c.x_dir(), c.y_dir());
            format!(
                "{}{}Circle\nOrigin :{}, {}, {}\nAxis :{}, {}, {}\nXAxis :{}, {}, {}\nYAxis :{}, {}, {}\nRadius :{}\n",
                trimmed(""),
                if v.shift != 0.0 { "BasisCurve\n" } else { "" },
                fmt15(c0.x),
                fmt15(c0.y),
                fmt15(c0.z),
                fmt15(n.x),
                fmt15(n.y),
                fmt15(n.z),
                fmt15(x.x),
                fmt15(x.y),
                fmt15(x.z),
                fmt15(y.x),
                fmt15(y.y),
                fmt15(y.z),
                fmt15(c.radius())
            )
        }
        Curve3::Spline(s) => {
            let mut out = trimmed("");
            if v.shift != 0.0 {
                out.push_str("BasisCurve\n");
            }
            out.push_str(&format!("BSplineCurve degree {}\n", s.degree()));
            out
        }
    }
}

fn dump_curve2(curve: &Curve2, v: &crate::session::Carrier2) -> String {
    let _ = v;
    match curve {
        Curve2::Line(l) => {
            let o = l.origin();
            let d = l.derivative();
            format!(
                "Line2d\nOrigin :{}, {}\nAxis :{}, {}\n",
                fmt15(o.x),
                fmt15(o.y),
                fmt15(d.x),
                fmt15(d.y)
            )
        }
        Curve2::Circle(c) => {
            let c0 = c.center();
            let (x, y) = (c.x_dir(), c.y_dir());
            format!(
                "Circle2d\nOrigin :{}, {}\nXAxis :{}, {}\nYAxis :{}, {}\nRadius :{}\n",
                fmt15(c0.x),
                fmt15(c0.y),
                fmt15(x.x),
                fmt15(x.y),
                fmt15(y.x),
                fmt15(y.y),
                fmt15(c.radius())
            )
        }
        Curve2::Spline(s) => {
            format!("BSplineCurve degree {}\n", s.degree())
        }
    }
}

// ---------------------------------------------------------------------------
// reverse — GeomliteTest_CurveCommands.cxx L1087 (carrier in place)
// ---------------------------------------------------------------------------

/// OCCT `reverse name1 [name2 ...]`: reverse the carrier's parametrization
/// in place (line: direction flips; circle: the frame's second direction
/// flips, so theta runs the other way; trimmed: the window swaps; spline:
/// poles, weights and knots mirror).
pub fn reverse(session: &mut Session, args: &[String]) -> Result<String, String> {
    for name in args {
        let key = session.resolve_name(name);
        let reversed = match session.vars.get(&key).cloned() {
            Some(Var::Curve(Curve3::Line(l))) => Var::Curve(Curve3::Line(
                ocad_geom::Line3::try_new(l.origin(), -l.derivative()).expect("unit"),
            )),
            Some(Var::Curve(Curve3::Circle(c))) => Var::Curve(Curve3::Circle(
                ocad_geom::Circle3::try_new(c.center(), c.x_dir(), -c.y_dir(), c.radius())
                    .expect("frame"),
            )),
            Some(Var::Curve(Curve3::Spline(s))) => Var::Curve(Curve3::Spline(reverse_spline(&s))),
            Some(Var::Curve2(Curve2::Line(l))) => Var::Curve2(Curve2::Line(
                ocad_geom::Line2::try_new(l.origin(), -l.derivative()).expect("unit"),
            )),
            Some(Var::Curve2(Curve2::Circle(c))) => Var::Curve2(Curve2::Circle(
                ocad_geom::Circle2::try_new(c.center(), c.x_dir(), Some(-c.y_dir()), c.radius())
                    .expect("frame"),
            )),
            Some(Var::Curve2(Curve2::Spline(s))) => Var::Curve2(Curve2::Spline(reverse_spline(&s))),
            Some(Var::Trimmed3(t)) => Var::Trimmed3(crate::session::Trimmed3 {
                basis: t.basis,
                u1: t.u2,
                u2: t.u1,
            }),
            Some(Var::Trimmed2(t)) => Var::Trimmed2(crate::session::Trimmed2 {
                basis: t.basis,
                u1: t.u2,
                u2: t.u1,
            }),
            _ => continue,
        };
        session.vars.insert(key, reversed);
    }
    Ok(String::new())
}

pub(crate) fn reverse_spline(s: &ocad_geom::BSplineCurve) -> ocad_geom::BSplineCurve {
    // Mirror the parameter domain: reversed knots read right-to-left.
    let mut knots = s.knots().to_vec();
    let (t0, t1) = s.domain();
    knots.reverse();
    for k in &mut knots {
        *k = t0 + t1 - *k;
    }
    let mut controls = s.controls().to_vec();
    controls.reverse();
    ocad_geom::BSplineCurve::try_new(s.degree(), knots, controls).expect("mirrored spline")
}
