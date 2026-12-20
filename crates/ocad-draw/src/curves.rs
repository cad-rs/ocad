//! The DRAW curve-carrier commands (the reference's curve command library
//! and its analysis group): `point`, the
//! `anacurve` family (`line` / `circle`; the conic arms land with the
//! kernel conic slice), and the analysis commands (`length` / `cvalue` /
//! `2dcvalue` / `coord`). 1:1 in arity and output format so the reference's
//! check procs parse it.

use nalgebra::{Matrix3, Point2, Point3, Vector2, Vector3};

use ocad_brep::Curve3;
use ocad_geom::{Circle2, Circle3, Curve2, Line2};

use crate::props::occt_double_17;
use crate::session::{Session, Var, real};

// ---------------------------------------------------------------------------
// point — the reference's curve constructor
// ---------------------------------------------------------------------------

/// The reference `point name x y [z]`: three coordinates build a 3D point,
/// two a 2D point. Both go to the point setters.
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
// anacurve — the reference's analytic-curve command group (line / circle
// arms; the conic arms land with the kernel conic slice)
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

/// The reference's in-plane frame semantics: the circle's frame derives X
/// from the default reference direction (`(Z x N) x N`, X when N is along
/// Z), Y closes the frame.
fn circle_at(center: Point3<f64>, normal: Vector3<f64>, radius: f64) -> Result<Circle3, String> {
    let x = default_x_dir(normal);
    let y = normal.cross(&x);
    Circle3::try_new(center, x, y, radius).map_err(|e| format!("{e:?}"))
}

/// The default X direction of the reference's point+normal frame: the
/// direction perpendicular to `normal` with a zero coordinate in the
/// smallest component axis (the reference `gp_Ax2(P, V)` rule, also
/// ported as `Ax2::from_direction` in rocct).
fn default_x_dir(normal: Vector3<f64>) -> Vector3<f64> {
    let n = normal.normalize();
    let (a, b, c) = (n.x, n.y, n.z);
    let (aa, ba, ca) = (a.abs(), b.abs(), c.abs());
    let d = if ba <= aa && ba <= ca {
        if aa > ca {
            Vector3::new(-c, 0.0, a)
        } else {
            Vector3::new(c, 0.0, -a)
        }
    } else if aa <= ba && aa <= ca {
        if ba > ca {
            Vector3::new(0.0, -c, b)
        } else {
            Vector3::new(0.0, c, -b)
        }
    } else if aa > ba {
        Vector3::new(-b, a, 0.0)
    } else {
        Vector3::new(b, -a, 0.0)
    };
    if d.norm() <= 1.0e-14 {
        Vector3::x()
    } else {
        d.normalize()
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
// length — the reference's curve command library
// ---------------------------------------------------------------------------

/// The reference `length curve [Tol]`: arc length over the
/// natural range, printed as `The length <name> is <L>` (the `%.17g`
/// form). Analytic carriers integrate exactly; splines integrate per knot
/// span by composite Simpson (the checklength tolerance is 1e-2 relative).
pub fn length(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err("Syntax error".to_string());
    }
    let tol = if args.len() == 2 {
        real(session, &args[1])?
    } else {
        ocad_kernel::precision::LINEAR
    };
    if let Some(v) = session.carrier3(&args[0]) {
        let l = bounded_length(&v, tol)?;
        return Ok(format!("The length {} is {}\n", args[0], occt_double_17(l)));
    }
    if let Some(v) = session.carrier2(&args[0]) {
        let l = bounded_length2(&v, tol)?;
        return Ok(format!("The length {} is {}\n", args[0], occt_double_17(l)));
    }
    Ok(format!("{}is not a curve\n", args[0]))
}

/// The exact arc-length caliber of an analytic carrier basis, `Some` when
/// the arc length is elementary (lines parametrized by arc length, circles
/// by angle). Trimmed carriers keep basis parameters (no re-base), so the
/// carrier's own window span applies to the basis directly; a trimmed
/// non-analytic basis is `None` and falls to the numeric caliber.
fn analytic_length3(curve: &Curve3, span: f64) -> Option<f64> {
    match curve {
        Curve3::Line(_) => Some(span.abs()),
        Curve3::Circle(c) => Some(c.radius() * span.abs()),
        Curve3::Trimmed(t) => analytic_length3(&t.basis, span),
        _ => None,
    }
}

fn analytic_length2(curve: &Curve2, span: f64) -> Option<f64> {
    match curve {
        Curve2::Line(_) => Some(span.abs()),
        Curve2::Circle(c) => Some(c.radius() * span.abs()),
        Curve2::Trimmed(t) => analytic_length2(&t.basis, span),
        _ => None,
    }
}

/// Arc length over the carrier's window: analytic lines integrate their
/// arc-length parameter exactly, circles `r * sweep`, splines numerically.
fn bounded_length(v: &crate::session::Carrier3, tol: f64) -> Result<f64, String> {
    let (u0, u1) = v.domain;
    // An OPEN carrier over its natural (unbounded) domain has no finite
    // length; the trimmed window does.
    if v.shift == 0.0 && !u0.is_finite() {
        return Err("length of an unbounded carrier".to_string());
    }
    let (from, to) = (u0 + v.shift, u1 + v.shift);
    // The exact caliber runs through trimmed carriers too: `trim c 0 pi`
    // leaves a Trimmed(Circle) whose numeric arm would otherwise smear the
    // constant speed with sin/cos rounding noise and land one ulp off the
    // closed form (the corpus constants carry the exact digits).
    if let Some(length) = analytic_length3(&v.curve, u1 - u0) {
        return Ok(length);
    }
    // Everything else (conics, splines, offsets): adaptive Gauss-Legendre
    // over the speed, order from the curve kind (the reference's abscissa
    // quadrature shape: doubling subdivision until the estimate is stable
    // within `tol`).
    let order = length_gauss_order3(&v.curve);
    let mut speed = |u: f64| Some(v.curve.derivative(u).map(|d| d.norm()).unwrap_or(0.0));
    Ok(ocad_math::gauss_integration::integrate(&mut speed, from, to, order, tol).unwrap_or(0.0))
}

fn bounded_length2(v: &crate::session::Carrier2, tol: f64) -> Result<f64, String> {
    let (u0, u1) = v.domain;
    if v.shift == 0.0 && !u0.is_finite() {
        return Err("length of an unbounded carrier".to_string());
    }
    let (from, to) = (u0 + v.shift, u1 + v.shift);
    if let Some(length) = analytic_length2(&v.curve, u1 - u0) {
        return Ok(length);
    }
    let order = length_gauss_order2(&v.curve);
    let mut speed = |u: f64| Some(v.curve.derivative(u).norm());
    Ok(ocad_math::gauss_integration::integrate(&mut speed, from, to, order, tol).unwrap_or(0.0))
}

/// The reference's Gauss order ladder per curve kind: lines 2, parabolas 5,
/// splines `min(24, 2*nbPoles - 1)`, everything else 10.
fn length_gauss_order3(curve: &Curve3) -> usize {
    match curve {
        Curve3::Line(_) => 2,
        Curve3::Parabola(_) => 5,
        Curve3::Spline(s) => s
            .controls()
            .len()
            .saturating_mul(2)
            .saturating_sub(1)
            .clamp(1, 24),
        Curve3::Trimmed(t) => length_gauss_order3(&t.basis),
        _ => 10,
    }
}

fn length_gauss_order2(curve: &Curve2) -> usize {
    match curve {
        Curve2::Line(_) => 2,
        Curve2::Parabola(_) => 5,
        Curve2::Spline(s) => s
            .controls()
            .len()
            .saturating_mul(2)
            .saturating_sub(1)
            .clamp(1, 24),
        Curve2::Trimmed(t) => length_gauss_order2(&t.basis),
        _ => 10,
    }
}

// ---------------------------------------------------------------------------
// cvalue / 2dcvalue — the reference's curve command library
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
// coord — the reference's curve analysis group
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
// translate — the reference's carrier transforms (the 3D translate arm)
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
            // Every Curve3 variant carries its own rigid transform (K-06),
            // so the translation dispatches uniformly.
            let moved = c.transformed(&ocad_math::Rigid3::new(Matrix3::identity(), shift));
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
// trim — the reference's curve command library (curve arms; the surface
// arms follow with the surface-carrier slice)
// ---------------------------------------------------------------------------

/// OCCT `trim curve basis u1 u2 [usense]` (n=5/6): window the basis
/// carrier; the `usense=false` form swaps the window ends. The untrim form
/// `trim curve` (n==3) restores the basis carrier under its own
/// parametrization.
pub fn trim(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len() + 1;
    let name = &args[0];
    // The surface arm runs FIRST (the reference handler tests the surface
    // handle before the curve handles): `trim name surf u1 u2 v1 v2
    // [usense vsense]` builds the trimmed-window surface carrier.
    if (n == 7 || n == 8) && session.surface(&args[1]).is_some() {
        let u1 = real(session, &args[2])?;
        let u2 = real(session, &args[3])?;
        let v1 = real(session, &args[4])?;
        let v2 = real(session, &args[5])?;
        let (mut usense, mut vsense) = (true, true);
        if n == 8 {
            usense = real(session, &args[6])? != 0.0;
            vsense = real(session, &args[7])? != 0.0;
        }
        let (u1, u2) = if usense { (u1, u2) } else { (u2, u1) };
        let (v1, v2) = if vsense { (v1, v2) } else { (v2, v1) };
        let mut carrier = session.surface(&args[1]).expect("checked above");
        let (v1, v2) = match &carrier.surface {
            ocad_brep::Surface::Cone(c) => {
                // The cone carrier's axial `v` maps from the command-level
                // `V` as `v_zero + cos(semi_angle) * V`.
                let scale = ocad_math::deterministic::cos(c.semi_angle());
                (c.v_zero() + scale * v1, c.v_zero() + scale * v2)
            }
            _ => (v1, v2),
        };
        carrier.window = Some((u1, u2, v1, v2));
        session.set_surface(name, carrier);
        return Ok(String::new());
    }
    match n {
        // The untrim form: the name must hold a trimmed carrier.
        3 => {
            let key = session.resolve_name(name);
            let trimmed = match session.vars.get(&key) {
                Some(Var::Curve(Curve3::Trimmed(t2))) => Var::Curve(t2.basis.clone()),
                Some(Var::Curve2(Curve2::Trimmed(t2))) => Var::Curve2(t2.basis.clone()),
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
            // trimmed carrier re-windows the shared basis curve. The sense
            // flag (0 = reversed) swaps the window onto the reversed
            // traversal, exactly the reference's swap-ends-reverse contract.
            let (u1, u2, sense) = match n {
                6 => {
                    let sense = real(session, &args[4])?;
                    if sense == 0.0 {
                        (u2, u1, false)
                    } else {
                        (u1, u2, true)
                    }
                }
                _ => (u1, u2, true),
            };
            if let Some(v) = session.carrier3(basis_name) {
                let (mut a, mut b) = (u1 + v.shift, u2 + v.shift);
                // The reference trim: a PERIODIC basis crosses the seam
                // FORWARD — u1 wraps into the base period and u2 lifts above
                // it by whole periods (window [pi, pi/2] measures 3/4 of a
                // turn, not a quarter). The sense flag never swaps a
                // periodic window.
                if let Curve3::Circle(_) | Curve3::Ellipse(_) = &v.curve {
                    let tau = std::f64::consts::TAU;
                    a = a.rem_euclid(tau);
                    if b <= a {
                        b += tau * ((a - b) / tau).floor() + tau;
                    }
                    session.set_curve(
                        name,
                        Curve3::Trimmed(Box::new(ocad_brep::TrimmedCurve3 {
                            basis: v.curve.clone(),
                            u1: a,
                            u2: b,
                            sense: true,
                        })),
                    );
                    return Ok(String::new());
                }
                let (u1, u2, sense) = if a > b { (b, a, !sense) } else { (a, b, sense) };
                session.set_curve(
                    name,
                    Curve3::Trimmed(Box::new(ocad_brep::TrimmedCurve3 {
                        basis: v.curve.clone(),
                        u1,
                        u2,
                        sense,
                    })),
                );
                return Ok(String::new());
            }
            if let Some(v) = session.carrier2(basis_name) {
                let (mut a, mut b) = (u1 + v.shift, u2 + v.shift);
                // Same periodic seam crossing as the 3D arm (the reference
                // trim): the window runs FORWARD across the seam.
                if let Curve2::Circle(_) | Curve2::Ellipse(_) = &v.curve {
                    let tau = std::f64::consts::TAU;
                    a = a.rem_euclid(tau);
                    if b <= a {
                        b += tau * ((a - b) / tau).floor() + tau;
                    }
                    session.set_curve2d(
                        name,
                        Curve2::Trimmed(Box::new(ocad_geom::TrimmedCurve2 {
                            basis: v.curve.clone(),
                            u1: a,
                            u2: b,
                            sense: true,
                        })),
                    );
                    return Ok(String::new());
                }
                let (u1, u2, sense) = if a > b { (b, a, !sense) } else { (a, b, sense) };
                session.set_curve2d(
                    name,
                    Curve2::Trimmed(Box::new(ocad_geom::TrimmedCurve2 {
                        basis: v.curve.clone(),
                        u1,
                        u2,
                        sense,
                    })),
                );
                return Ok(String::new());
            }
            Err("Syntax error".to_string())
        }
        _ => Err("Syntax error".to_string()),
    }
}

// ---------------------------------------------------------------------------
// the reference's carrier similarity transforms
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
/// plus a translation (the full extent of the reference transform). Curves
/// and points carry through it in closed form.
struct Similarity {
    scale: f64,
    rotation: nalgebra::Matrix3<f64>,
    translation: nalgebra::Vector3<f64>,
}

impl Similarity {
    fn apply_point(&self, p: Point3<f64>) -> Point3<f64> {
        Point3::from(self.scale * (self.rotation * p.coords) + self.translation)
    }

    /// Direction transform `s * R` — see [`Similarity2::dir`].
    fn dir(&self, d: Vector3<f64>) -> Vector3<f64> {
        self.rotation * (self.scale.signum() * d)
    }
}

/// The argument scan and per-name application of the reference's transform
/// handler (indices are its `a[i]` with the command word included; `last`
/// walks down exactly as in the source).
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
                // The reference line-mirror IS a half turn about the axis.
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

    // Every name is echoed, transformed when it resolves (the reference's
    // tail loop).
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
            ocad_geom::Line3::try_new(t.apply_point(l.origin()), t.dir(l.derivative()))
                .expect("similarity keeps directions unit"),
        ),
        Curve3::Circle(c) => {
            let x = t.dir(c.x_dir());
            let y = t.dir(c.y_dir());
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
        Curve3::Ellipse(c) => Curve3::Ellipse(
            ocad_geom::Ellipse3::try_new(
                t.apply_point(c.center()),
                t.dir(c.x_dir()),
                t.dir(c.y_dir()),
                t.scale.abs() * c.major_radius(),
                t.scale.abs() * c.minor_radius(),
            )
            .expect("similarity keeps frames orthonormal"),
        ),
        Curve3::Hyperbola(c) => Curve3::Hyperbola(
            ocad_geom::Hyperbola3::try_new(
                t.apply_point(c.center()),
                t.dir(c.x_dir()),
                t.dir(c.y_dir()),
                t.scale.abs() * c.major_radius(),
                t.scale.abs() * c.minor_radius(),
            )
            .expect("similarity keeps frames orthonormal"),
        ),
        Curve3::Parabola(c) => Curve3::Parabola(
            ocad_geom::Parabola3::try_new_with_x(
                t.apply_point(c.vertex()),
                // The plane NORMAL is the frame's main direction: the
                // reference point-mirror reverses vx/vy but keeps the main
                // direction, so it transforms by the
                // rotation part alone.
                t.rotation * c.normal(),
                t.dir(c.x_dir()),
                t.scale.abs() * c.focal(),
            )
            .expect("similarity keeps the frame"),
        ),
        // Compound carriers transform recursively; the offset value scales
        // by |s| WITHOUT flipping sign (the reference offset behavior):
        // a reflection flips the basis handedness, which turns the same
        // offset value from outer to inner — the corpus's mirror chain
        // relies on exactly that.
        Curve3::Trimmed(t2) => Curve3::Trimmed(Box::new(ocad_brep::TrimmedCurve3 {
            basis: apply_similarity3(
                &crate::session::Carrier3 {
                    curve: t2.basis.clone(),
                    domain: (t2.u1, t2.u2),
                    shift: 0.0,
                },
                t,
            ),
            u1: t2.u1,
            u2: t2.u2,
            sense: t2.sense,
        })),
        Curve3::Offset(o) => Curve3::Offset(Box::new(ocad_brep::OffsetCurve3 {
            basis: apply_similarity3(
                &crate::session::Carrier3 {
                    curve: o.basis.clone(),
                    domain: o.basis.domain(),
                    shift: 0.0,
                },
                t,
            ),
            distance: o.distance * t.scale.abs(),
            ref_dir: t.dir(o.ref_dir),
        })),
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
// dump — the reference's geometry dump formats; `checkdump` regexps the
// named fields (`Origin :`, `Axis :`, ...) and compares at the case's -eps.
// ---------------------------------------------------------------------------

/// `dump name1 name2 ...`: one
/// `\n\n*********** Dump of <name> *************\n` block per DRAW variable
/// that carries a drawable — curves, 2d curves, surfaces and numbers
/// (numbers stream the raw value at the precision-15 stream);
/// absent names produce nothing, exactly as the null handle skips.
pub fn dump(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err("Syntax error".to_string());
    }
    let mut out = String::new();
    for name in args {
        if let Some(v) = session.num(name) {
            out.push_str(&dump_header(name));
            out.push_str(&crate::props::occt_double_prec(v, 15));
            out.push('\n');
            continue;
        }
        if let Some(surf) = session.surface(name) {
            out.push_str(&dump_header(name));
            out.push_str(&dump_surface(&surf));
            continue;
        }
        if let Some(v) = session.carrier3(name) {
            out.push_str(&dump_header(name));
            out.push_str(&dump_curve3(&v.curve, &v));
            continue;
        }
        if let Some(v) = session.carrier2(name) {
            out.push_str(&dump_header(name));
            out.push_str(&dump_curve2(&v.curve, &v));
        }
    }
    Ok(out)
}

/// The dump header (a precision-15 stream).
fn dump_header(name: &str) -> String {
    format!("\n\n*********** Dump of {name} *************\n")
}

/// The surface dump text for the carried kinds.
fn dump_surface(surf: &crate::session::CarrierSurface) -> String {
    match &surf.surface {
        ocad_brep::Surface::Plane(p) => {
            // The reference plane dump: the origin, the axis, and the
            // in-plane frame the corpus's regexes scan for.
            let (x, y) = (p.u_dir(), p.v_dir());
            format!(
                "Plane\n  Origin :{}, {}, {}\n  Axis   :{}, {}, {}\n  XAxis  :{}, {}, {}\n  YAxis  :{}, {}, {}\n",
                crate::props::occt_double_prec(p.origin().x, 15),
                crate::props::occt_double_prec(p.origin().y, 15),
                crate::props::occt_double_prec(p.origin().z, 15),
                crate::props::occt_double_prec(p.normal().x, 15),
                crate::props::occt_double_prec(p.normal().y, 15),
                crate::props::occt_double_prec(p.normal().z, 15),
                crate::props::occt_double_prec(x.x, 15),
                crate::props::occt_double_prec(x.y, 15),
                crate::props::occt_double_prec(x.z, 15),
                crate::props::occt_double_prec(y.x, 15),
                crate::props::occt_double_prec(y.y, 15),
                crate::props::occt_double_prec(y.z, 15)
            )
        }
        ocad_brep::Surface::Revolution(s) => {
            // The reference form: axis, then the basis curve body.
            format!(
                "SurfaceOfRevolution\n  Origin    :{}, {}, {} \n  Direction :{}, {}, {} \n  Basis curve : \n{}",
                crate::props::occt_double_prec(s.origin.x, 15),
                crate::props::occt_double_prec(s.origin.y, 15),
                crate::props::occt_double_prec(s.origin.z, 15),
                crate::props::occt_double_prec(s.dir.x, 15),
                crate::props::occt_double_prec(s.dir.y, 15),
                crate::props::occt_double_prec(s.dir.z, 15),
                dump_curve3(
                    &s.basis,
                    &crate::session::Carrier3 {
                        curve: s.basis.clone(),
                        domain: s.basis.domain(),
                        shift: 0.0,
                    }
                )
            )
        }
        _ => String::new(),
    }
}

fn dump_spline3(s: &ocad_geom::BSplineCurve) -> String {
    let controls = s.controls();
    let rational = controls.iter().any(|c| (c.w - 1.0).abs() > 1.0e-12);
    let mut knots: Vec<(f64, i32)> = Vec::new();
    for &k in s.knots() {
        match knots.last_mut() {
            Some((value, mult)) if *value == k => *mult += 1,
            _ => knots.push((k, 1)),
        }
    }
    let mut out = String::from("BSplineCurve");
    if rational {
        out.push_str(" rational");
    }
    out.push_str(&format!(
        "\n  Degree {}, {} Poles, {}  Knots\nPoles :\n",
        s.degree(),
        controls.len(),
        knots.len()
    ));
    for (i, c) in controls.iter().enumerate() {
        out.push_str(&format!(
            "\n  {:2} : {}, {}, {} ",
            i + 1,
            crate::props::occt_double_prec(c.x, 15),
            crate::props::occt_double_prec(c.y, 15),
            crate::props::occt_double_prec(c.z, 15)
        ));
        if rational {
            out.push_str(&format!("{} ", crate::props::occt_double_prec(c.w, 15)));
        }
    }
    out.push_str("\nKnots :\n");
    for (i, (k, mult)) in knots.iter().enumerate() {
        out.push_str(&format!(
            "\n  {:2} :  {} {}",
            i + 1,
            crate::props::occt_double_prec(*k, 15),
            mult
        ));
    }
    out.push_str("\n\n");
    out
}

fn dump_curve3(curve: &Curve3, v: &crate::session::Carrier3) -> String {
    let _ = v;
    let trimmed = |s: &str| s.to_string();
    match curve {
        Curve3::Line(l) => {
            let o = l.origin();
            let d = l.derivative();
            format!(
                "{}{}Line\n  Origin :{}, {}, {}\n  Axis   :{}, {}, {}\n",
                trimmed(""),
                "",
                crate::props::occt_double_prec(o.x, 15),
                crate::props::occt_double_prec(o.y, 15),
                crate::props::occt_double_prec(o.z, 15),
                crate::props::occt_double_prec(d.x, 15),
                crate::props::occt_double_prec(d.y, 15),
                crate::props::occt_double_prec(d.z, 15)
            )
        }
        Curve3::Circle(c) => {
            let c0 = c.center();
            let n = c.normal();
            let (x, y) = (c.x_dir(), c.y_dir());
            format!(
                "{}{}Circle\n  Center :{}, {}, {}\n  Axis   :{}, {}, {}\n  XAxis  :{}, {}, {}\n  YAxis  :{}, {}, {}\n  Radius :{}\n",
                trimmed(""),
                "",
                crate::props::occt_double_prec(c0.x, 15),
                crate::props::occt_double_prec(c0.y, 15),
                crate::props::occt_double_prec(c0.z, 15),
                crate::props::occt_double_prec(n.x, 15),
                crate::props::occt_double_prec(n.y, 15),
                crate::props::occt_double_prec(n.z, 15),
                crate::props::occt_double_prec(x.x, 15),
                crate::props::occt_double_prec(x.y, 15),
                crate::props::occt_double_prec(x.z, 15),
                crate::props::occt_double_prec(y.x, 15),
                crate::props::occt_double_prec(y.y, 15),
                crate::props::occt_double_prec(y.z, 15),
                crate::props::occt_double_prec(c.radius(), 15)
            )
        }
        Curve3::Ellipse(c) => {
            let c0 = c.center();
            let n = c.normal();
            let (x, y) = (c.x_dir(), c.y_dir());
            format!(
                "{}{}Ellipse\n  Center :{}, {}, {}\n  Axis   :{}, {}, {}\n  XAxis  :{}, {}, {}\n  YAxis  :{}, {}, {}\n  Radii  :{}, {}\n",
                trimmed(""),
                "",
                crate::props::occt_double_prec(c0.x, 15),
                crate::props::occt_double_prec(c0.y, 15),
                crate::props::occt_double_prec(c0.z, 15),
                crate::props::occt_double_prec(n.x, 15),
                crate::props::occt_double_prec(n.y, 15),
                crate::props::occt_double_prec(n.z, 15),
                crate::props::occt_double_prec(x.x, 15),
                crate::props::occt_double_prec(x.y, 15),
                crate::props::occt_double_prec(x.z, 15),
                crate::props::occt_double_prec(y.x, 15),
                crate::props::occt_double_prec(y.y, 15),
                crate::props::occt_double_prec(y.z, 15),
                crate::props::occt_double_prec(c.major_radius(), 15),
                crate::props::occt_double_prec(c.minor_radius(), 15)
            )
        }
        Curve3::Parabola(c) => {
            let v0 = c.vertex();
            let n = c.normal();
            let (x, y) = (c.x_dir(), c.y_dir());
            format!(
                "{}{}Parabola\n  Center :{}, {}, {}\n  Axis   :{}, {}, {}\n  XAxis  :{}, {}, {}\n  YAxis  :{}, {}, {}\n  Focal  :{}\n",
                trimmed(""),
                "",
                crate::props::occt_double_prec(v0.x, 15),
                crate::props::occt_double_prec(v0.y, 15),
                crate::props::occt_double_prec(v0.z, 15),
                crate::props::occt_double_prec(n.x, 15),
                crate::props::occt_double_prec(n.y, 15),
                crate::props::occt_double_prec(n.z, 15),
                crate::props::occt_double_prec(x.x, 15),
                crate::props::occt_double_prec(x.y, 15),
                crate::props::occt_double_prec(x.z, 15),
                crate::props::occt_double_prec(y.x, 15),
                crate::props::occt_double_prec(y.y, 15),
                crate::props::occt_double_prec(y.z, 15),
                crate::props::occt_double_prec(c.focal(), 15)
            )
        }
        Curve3::Hyperbola(c) => {
            let c0 = c.center();
            let n = c.x_dir().cross(&c.y_dir());
            let (x, y) = (c.x_dir(), c.y_dir());
            format!(
                "{}{}Hyperbola\n  Center :{}, {}, {}\n  Axis   :{}, {}, {}\n  XAxis  :{}, {}, {}\n  YAxis  :{}, {}, {}\n  Radii  :{}, {}\n",
                trimmed(""),
                "",
                crate::props::occt_double_prec(c0.x, 15),
                crate::props::occt_double_prec(c0.y, 15),
                crate::props::occt_double_prec(c0.z, 15),
                crate::props::occt_double_prec(n.x, 15),
                crate::props::occt_double_prec(n.y, 15),
                crate::props::occt_double_prec(n.z, 15),
                crate::props::occt_double_prec(x.x, 15),
                crate::props::occt_double_prec(x.y, 15),
                crate::props::occt_double_prec(x.z, 15),
                crate::props::occt_double_prec(y.x, 15),
                crate::props::occt_double_prec(y.y, 15),
                crate::props::occt_double_prec(y.z, 15),
                crate::props::occt_double_prec(c.major_radius(), 15),
                crate::props::occt_double_prec(c.minor_radius(), 15)
            )
        }
        Curve3::Spline(s) => dump_spline3(s),
        // The reference recursive dump format: the restriction parameters
        // ride the window, the basis curve dump follows.
        Curve3::Trimmed(t2) => format!(
            "Trimmed curve\nParameters : {} {}\nBasis curve :\n{}",
            crate::props::occt_double_prec(t2.u1, 15),
            crate::props::occt_double_prec(t2.u2, 15),
            dump_curve3(&t2.basis, v)
        ),
        Curve3::Offset(o) => format!(
            "OffsetCurve\n  Offset : {}\n  Direction : {}, {}, {}\nBasis curve :\n{}",
            crate::props::occt_double_prec(o.distance, 15),
            crate::props::occt_double_prec(o.ref_dir.x, 15),
            crate::props::occt_double_prec(o.ref_dir.y, 15),
            crate::props::occt_double_prec(o.ref_dir.z, 15),
            dump_curve3(&o.basis, v)
        ),
    }
}

fn dump_curve2(curve: &Curve2, v: &crate::session::Carrier2) -> String {
    let _ = v;
    match curve {
        Curve2::Ellipse(c) => {
            let c0 = c.center();
            let (x, y) = (c.x_dir(), c.y_dir());
            format!(
                "Ellipse\n  Center :{}, {}\n  XAxis  :{}, {}\n  YAxis  :{}, {}\n  Radii  :{}, {}\n",
                crate::props::occt_double_prec(c0.x, 15),
                crate::props::occt_double_prec(c0.y, 15),
                crate::props::occt_double_prec(x.x, 15),
                crate::props::occt_double_prec(x.y, 15),
                crate::props::occt_double_prec(y.x, 15),
                crate::props::occt_double_prec(y.y, 15),
                crate::props::occt_double_prec(c.major_radius(), 15),
                crate::props::occt_double_prec(c.minor_radius(), 15)
            )
        }
        Curve2::Parabola(c) => {
            let v0 = c.vertex();
            let (x, y) = (c.x_dir(), c.y_dir());
            format!(
                "Parabola\n  Center :{}, {}\n  XAxis  :{}, {}\n  YAxis  :{}, {}\n  Focal  :{}\n",
                crate::props::occt_double_prec(v0.x, 15),
                crate::props::occt_double_prec(v0.y, 15),
                crate::props::occt_double_prec(x.x, 15),
                crate::props::occt_double_prec(x.y, 15),
                crate::props::occt_double_prec(y.x, 15),
                crate::props::occt_double_prec(y.y, 15),
                crate::props::occt_double_prec(c.focal(), 15)
            )
        }
        Curve2::Hyperbola(c) => {
            let c0 = c.center();
            let (x, y) = (c.x_dir(), c.y_dir());
            format!(
                "Hyperbola\n  Center :{}, {}\n  XAxis  :{}, {}\n  YAxis  :{}, {}\n  Radii  :{}, {}\n",
                crate::props::occt_double_prec(c0.x, 15),
                crate::props::occt_double_prec(c0.y, 15),
                crate::props::occt_double_prec(x.x, 15),
                crate::props::occt_double_prec(x.y, 15),
                crate::props::occt_double_prec(y.x, 15),
                crate::props::occt_double_prec(y.y, 15),
                crate::props::occt_double_prec(c.major_radius(), 15),
                crate::props::occt_double_prec(c.minor_radius(), 15)
            )
        }
        Curve2::Line(l) => {
            let o = l.origin();
            let d = l.derivative();
            format!(
                "Line2d\n  Origin :{}, {}\n  Axis   :{}, {}\n",
                crate::props::occt_double_prec(o.x, 15),
                crate::props::occt_double_prec(o.y, 15),
                crate::props::occt_double_prec(d.x, 15),
                crate::props::occt_double_prec(d.y, 15)
            )
        }
        Curve2::Circle(c) => {
            let c0 = c.center();
            let (x, y) = (c.x_dir(), c.y_dir());
            format!(
                "Circle\n  Center :{}, {}\n  XAxis  :{}, {}\n  YAxis  :{}, {}\n  Radius :{}\n",
                crate::props::occt_double_prec(c0.x, 15),
                crate::props::occt_double_prec(c0.y, 15),
                crate::props::occt_double_prec(x.x, 15),
                crate::props::occt_double_prec(x.y, 15),
                crate::props::occt_double_prec(y.x, 15),
                crate::props::occt_double_prec(y.y, 15),
                crate::props::occt_double_prec(c.radius(), 15)
            )
        }
        Curve2::Spline(s) => {
            format!("BSplineCurve degree {}\n", s.degree())
        }
        Curve2::Trimmed(t2) => format!(
            "Trimmed curve\nParameters : {} {}\nBasis curve :\n{}",
            crate::props::occt_double_prec(t2.u1, 15),
            crate::props::occt_double_prec(t2.u2, 15),
            dump_curve2(&t2.basis, v)
        ),
        Curve2::Offset(o) => format!(
            "OffsetCurve2d\n  Offset : {}\nBasis curve :\n{}",
            crate::props::occt_double_prec(o.distance, 15),
            dump_curve2(&o.basis, v)
        ),
    }
}

// ---------------------------------------------------------------------------
// reverse — the reference's curve command library (carrier in place)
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
            Some(Var::Curve(Curve3::Ellipse(c))) => Var::Curve(Curve3::Ellipse(
                ocad_geom::Ellipse3::try_new(
                    c.center(),
                    c.x_dir(),
                    -c.y_dir(),
                    c.major_radius(),
                    c.minor_radius(),
                )
                .expect("frame"),
            )),
            Some(Var::Curve(Curve3::Parabola(c))) => {
                // Reversing the parameter mirrors across the focal axis:
                // negate the directrix direction, keep the opening.
                let mirrored = ocad_geom::Parabola3::try_new_with_x(
                    c.vertex(),
                    c.normal(),
                    c.x_dir(),
                    c.focal(),
                )
                .expect("frame");
                Var::Curve(Curve3::Parabola(mirrored))
            }
            Some(Var::Curve(Curve3::Hyperbola(c))) => Var::Curve(Curve3::Hyperbola(
                ocad_geom::Hyperbola3::try_new(
                    c.center(),
                    c.x_dir(),
                    -c.y_dir(),
                    c.major_radius(),
                    c.minor_radius(),
                )
                .expect("frame"),
            )),
            Some(Var::Curve(Curve3::Spline(s))) => Var::Curve(Curve3::Spline(reverse_spline(&s))),
            // Compound carriers reverse through the generic reverse-window
            // wrapper: points unchanged, traversal direction flipped.
            Some(Var::Curve(Curve3::Trimmed(t2))) => {
                Var::Curve(Curve3::Trimmed(Box::new(ocad_brep::TrimmedCurve3 {
                    basis: t2.basis.clone(),
                    u1: t2.u2,
                    u2: t2.u1,
                    sense: !t2.sense,
                })))
            }
            Some(Var::Curve(Curve3::Offset(o))) => {
                let (d0, d1) = o.basis.domain();
                Var::Curve(Curve3::Trimmed(Box::new(ocad_brep::TrimmedCurve3 {
                    basis: Curve3::Offset(o.clone()),
                    u1: d1,
                    u2: d0,
                    sense: false,
                })))
            }
            Some(Var::Curve2(Curve2::Line(l))) => Var::Curve2(Curve2::Line(
                ocad_geom::Line2::try_new(l.origin(), -l.derivative()).expect("unit"),
            )),
            Some(Var::Curve2(Curve2::Circle(c))) => Var::Curve2(Curve2::Circle(
                ocad_geom::Circle2::try_new(c.center(), c.x_dir(), Some(-c.y_dir()), c.radius())
                    .expect("frame"),
            )),
            Some(Var::Curve2(Curve2::Ellipse(c))) => Var::Curve2(Curve2::Ellipse(
                ocad_geom::Ellipse2::try_new(
                    c.center(),
                    c.x_dir(),
                    Some(-c.y_dir()),
                    c.major_radius(),
                    c.minor_radius(),
                )
                .expect("frame"),
            )),
            Some(Var::Curve2(Curve2::Parabola(c))) => Var::Curve2(Curve2::Parabola(
                // The reversal mirrors across the focal axis.
                ocad_geom::Parabola2::try_new(c.vertex(), c.x_dir(), c.focal()).expect("frame"),
            )),
            Some(Var::Curve2(Curve2::Hyperbola(c))) => Var::Curve2(Curve2::Hyperbola(
                ocad_geom::Hyperbola2::try_new(
                    c.center(),
                    c.x_dir(),
                    Some(-c.y_dir()),
                    c.major_radius(),
                    c.minor_radius(),
                )
                .expect("frame"),
            )),
            Some(Var::Curve2(Curve2::Spline(s))) => Var::Curve2(Curve2::Spline(reverse_spline(&s))),
            Some(Var::Curve2(Curve2::Trimmed(t2))) => {
                Var::Curve2(Curve2::Trimmed(Box::new(ocad_geom::TrimmedCurve2 {
                    basis: t2.basis.clone(),
                    u1: t2.u2,
                    u2: t2.u1,
                    sense: !t2.sense,
                })))
            }
            Some(Var::Curve2(Curve2::Offset(o))) => {
                Var::Curve2(Curve2::Trimmed(Box::new(ocad_geom::TrimmedCurve2 {
                    basis: Curve2::Offset(o.clone()),
                    u1: std::f64::consts::TAU,
                    u2: 0.0,
                    sense: false,
                })))
            }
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

// ---------------------------------------------------------------------------
// anacurve conic arms — the reference's curve command library (the arity
// table is each kind's own else-if chain; see the comment on `conic`):
//
// | kind              | 2d   | 3d-Z | 2d-dir | 3d-N | 3d-N-X |
// |-------------------|------|------|--------|------|--------|
// | ellipse/hyperbola | n=6  | n=7  | n=8    | n=10 | n=13   |
// | parabola          | n=5  | n=6  | n=7    | n=9  | n=12   |
// ---------------------------------------------------------------------------

/// OCCT `ellipse name ...` (the `anasurface` conic family).
pub fn ellipse(session: &mut Session, args: &[String]) -> Result<String, String> {
    anacurve_conic(ConicKind::Ellipse, session, args)
}

/// OCCT `parabola name ...`.
pub fn parabola(session: &mut Session, args: &[String]) -> Result<String, String> {
    anacurve_conic(ConicKind::Parabola, session, args)
}

/// OCCT `hyperbola name ...`.
pub fn hyperbola(session: &mut Session, args: &[String]) -> Result<String, String> {
    anacurve_conic(ConicKind::Hyperbola, session, args)
}

#[derive(Clone, Copy, PartialEq)]
enum ConicKind {
    Ellipse,
    Parabola,
    Hyperbola,
}

fn anacurve_conic(
    kind: ConicKind,
    session: &mut Session,
    args: &[String],
) -> Result<String, String> {
    if args.is_empty() {
        return Err("Syntax error".to_string());
    }
    let name = &args[0];
    let n = args.len() + 1;
    let point2_at = |session: &mut Session, at: usize| -> Result<Point2<f64>, String> {
        Ok(Point2::new(
            real(session, &args[at])?,
            real(session, &args[at + 1])?,
        ))
    };
    let vector2_at = |session: &mut Session, at: usize| -> Result<Vector2<f64>, String> {
        Ok(Vector2::new(
            real(session, &args[at])?,
            real(session, &args[at + 1])?,
        ))
    };

    use ocad_geom::{Parabola2, Parabola3};

    // (2d) radii/focal param index per arity, following OCCT's chains.
    enum Built {
        C3(Curve3),
        C2(Curve2),
    }
    let built: Built = match kind {
        ConicKind::Parabola => match n {
            5 => Built::C2(Curve2::Parabola(
                Parabola2::try_new(
                    point2_at(session, 1)?,
                    Vector2::new(1.0, 0.0),
                    real(session, &args[3])?,
                )
                .map_err(|e| format!("{e:?}"))?,
            )),
            6 => Built::C3(Curve3::Parabola(
                Parabola3::try_new(
                    Point3::from(triple3(session, args, 1)?),
                    Vector3::z(),
                    real(session, &args[4])?,
                )
                .map_err(|e| format!("{e:?}"))?,
            )),
            7 => Built::C2(Curve2::Parabola(
                Parabola2::try_new(
                    point2_at(session, 1)?,
                    vector2_at(session, 3)?,
                    real(session, &args[5])?,
                )
                .map_err(|e| format!("{e:?}"))?,
            )),
            9 => Built::C3(Curve3::Parabola(
                Parabola3::try_new(
                    Point3::from(triple3(session, args, 1)?),
                    triple3(session, args, 4)?,
                    real(session, &args[7])?,
                )
                .map_err(|e| format!("{e:?}"))?,
            )),
            12 => Built::C3(Curve3::Parabola(
                Parabola3::try_new_with_x(
                    Point3::from(triple3(session, args, 1)?),
                    triple3(session, args, 4)?,
                    triple3(session, args, 7)?,
                    real(session, &args[10])?,
                )
                .map_err(|e| format!("{e:?}"))?,
            )),
            _ => return Err("Syntax error".to_string()),
        },
        _ => {
            // ellipse/hyperbola: two radii; the 3D-Z branch (n=7) omits the
            // normal, the 2D branches carry 2-vectors.
            let radii_at = |session: &mut Session, at: usize| -> Result<(f64, f64), String> {
                let first = args.get(at).ok_or("Syntax error")?;
                let second = args.get(at + 1).ok_or("Syntax error")?;
                Ok((real(session, first)?, real(session, second)?))
            };
            match n {
                6 => {
                    let (major, minor) = radii_at(session, 3)?;
                    Built::C2(conic2(kind, point2_at(session, 1)?, None, major, minor)?)
                }
                7 => {
                    let (major, minor) = radii_at(session, 4)?;
                    Built::C3(conic3(
                        kind,
                        Point3::from(triple3(session, args, 1)?),
                        Vector3::z(),
                        None,
                        major,
                        minor,
                    )?)
                }
                8 => {
                    let (major, minor) = radii_at(session, 5)?;
                    Built::C2(conic2(
                        kind,
                        point2_at(session, 1)?,
                        Some(vector2_at(session, 3)?),
                        major,
                        minor,
                    )?)
                }
                10 => {
                    let (major, minor) = radii_at(session, 7)?;
                    Built::C3(conic3(
                        kind,
                        Point3::from(triple3(session, args, 1)?),
                        triple3(session, args, 4)?,
                        None,
                        major,
                        minor,
                    )?)
                }
                13 => {
                    let (major, minor) = radii_at(session, 10)?;
                    Built::C3(conic3(
                        kind,
                        Point3::from(triple3(session, args, 1)?),
                        triple3(session, args, 4)?,
                        Some(triple3(session, args, 7)?),
                        major,
                        minor,
                    )?)
                }
                _ => return Err("Syntax error".to_string()),
            }
        }
    };
    match built {
        Built::C3(c) => session.set_curve(name, c),
        Built::C2(c) => session.set_curve2d(name, c),
    }
    Ok(String::new())
}

fn conic2(
    kind: ConicKind,
    center: Point2<f64>,
    dir: Option<Vector2<f64>>,
    major: f64,
    minor: f64,
) -> Result<Curve2, String> {
    use ocad_geom::{Ellipse2, Hyperbola2};
    // The 2d-dir form's vector pair is the X DIRECTION; y closes at +90
    // degrees (the reference's point+direction frame semantics), so y_dir
    // stays None here.
    let built = match kind {
        ConicKind::Ellipse => Curve2::Ellipse(
            Ellipse2::try_new(
                center,
                dir.unwrap_or(Vector2::new(1.0, 0.0)),
                None,
                major,
                minor,
            )
            .map_err(|e| format!("{e:?}"))?,
        ),
        ConicKind::Hyperbola => Curve2::Hyperbola(
            Hyperbola2::try_new(
                center,
                dir.unwrap_or(Vector2::new(1.0, 0.0)),
                None,
                major,
                minor,
            )
            .map_err(|e| format!("{e:?}"))?,
        ),
        ConicKind::Parabola => unreachable!("parabola has its own arity chain"),
    };
    Ok(built)
}

#[allow(clippy::too_many_arguments)]
fn conic3(
    kind: ConicKind,
    center: Point3<f64>,
    normal: Vector3<f64>,
    vx: Option<Vector3<f64>>,
    major: f64,
    minor: f64,
) -> Result<Curve3, String> {
    use ocad_geom::{Ellipse3, Hyperbola3};
    let n = normal.normalize();
    let x = match vx {
        Some(v) => {
            let proj = v - n * v.dot(&n);
            proj.normalize()
        }
        None => ocad_geom::default_plane_x_dir(n),
    };
    let y = n.cross(&x);
    let built = match kind {
        ConicKind::Ellipse => Curve3::Ellipse(
            Ellipse3::try_new(center, x, y, major, minor).map_err(|e| format!("{e:?}"))?,
        ),
        ConicKind::Hyperbola => Curve3::Hyperbola(
            Hyperbola3::try_new(center, x, y, major, minor).map_err(|e| format!("{e:?}"))?,
        ),
        ConicKind::Parabola => unreachable!("parabola has its own arity chain"),
    };
    Ok(built)
}

// ---------------------------------------------------------------------------
// the reference's 2D carrier similarity transforms
// (2dtranslate / 2drotate / 2dpmirror / 2dlmirror / 2dpscale)
// ---------------------------------------------------------------------------

/// OCCT `2dtranslate name1 [...] x y`.
pub fn translate2d(session: &mut Session, args: &[String]) -> Result<String, String> {
    carrier_transform_2d(Transform2Kind::Translate, session, args)
}

/// OCCT `2drotate name1 [...] xc yc angle` (degrees about the point).
pub fn rotate2d(session: &mut Session, args: &[String]) -> Result<String, String> {
    carrier_transform_2d(Transform2Kind::Rotate, session, args)
}

/// OCCT `2dpmirror name1 [...] x y` — central symmetry.
pub fn pmirror2d(session: &mut Session, args: &[String]) -> Result<String, String> {
    carrier_transform_2d(Transform2Kind::Pmirror, session, args)
}

/// OCCT `2dlmirror name1 [...] a b c` — mirror across the line ax+by+c=0.
pub fn lmirror2d(session: &mut Session, args: &[String]) -> Result<String, String> {
    carrier_transform_2d(Transform2Kind::Lmirror, session, args)
}

/// OCCT `2dpscale name1 [...] x y scale`.
pub fn pscale2d(session: &mut Session, args: &[String]) -> Result<String, String> {
    carrier_transform_2d(Transform2Kind::Pscale, session, args)
}

#[derive(Clone, Copy, PartialEq)]
enum Transform2Kind {
    Translate,
    Rotate,
    Pmirror,
    Lmirror,
    Pscale,
}

/// A 2D similarity: uniform scale times a signed-orthogonal matrix plus a
/// translation.
struct Similarity2 {
    scale: f64,
    rotation: nalgebra::Matrix2<f64>,
    translation: nalgebra::Vector2<f64>,
}

impl Similarity2 {
    fn apply_point(&self, p: Point2<f64>) -> Point2<f64> {
        Point2::from(self.scale * (self.rotation * p.coords) + self.translation)
    }

    /// Direction transform: the signed orthogonal part `s * R`. A negative
    /// scale (the reference's mirror / negative scaling) negates every
    /// direction, which is what flips the parametrization handedness and
    /// thereby the offset side.
    fn dir(&self, d: Vector2<f64>) -> Vector2<f64> {
        self.rotation * (self.scale.signum() * d)
    }
}

fn carrier_transform_2d(
    kind: Transform2Kind,
    session: &mut Session,
    args: &[String],
) -> Result<String, String> {
    // Indices below are the reference's `a[i]` with the command word
    // INCLUDED, so `a[i]` == `args[i - 1]`; `last` walks down from
    // `argc - 1` exactly as the reference 2D handler does.
    let n = args.len() + 1;
    let mut last = n - 1;
    let val =
        |session: &mut Session, i: usize| -> Result<f64, String> { real(session, &args[i - 1]) };
    let pt = |session: &mut Session, i: usize| -> Result<Point2<f64>, String> {
        Ok(Point2::new(val(session, i)?, val(session, i + 1)?))
    };

    let mut sim = Similarity2 {
        scale: 1.0,
        rotation: nalgebra::Matrix2::identity(),
        translation: nalgebra::Vector2::zeros(),
    };
    match kind {
        Transform2Kind::Translate => {
            if last < 3 {
                return Err("Syntax error".to_string());
            }
            let v = pt(session, last - 1)?;
            last -= 2;
            sim.translation = v.coords;
        }
        Transform2Kind::Rotate => {
            if last < 4 {
                return Err("Syntax error".to_string());
            }
            let ang = val(session, last)?.to_radians();
            last -= 1;
            let p = pt(session, last - 1)?;
            last -= 2;
            let r = *nalgebra::Rotation2::new(ang).matrix();
            sim.rotation = r;
            sim.translation = p.coords - r * p.coords;
        }
        Transform2Kind::Pmirror => {
            // Central symmetry: scale -1 about the point.
            if last < 3 {
                return Err("Syntax error".to_string());
            }
            let p = pt(session, last - 1)?;
            last -= 2;
            sim.scale = -1.0;
            sim.translation = p.coords;
        }
        Transform2Kind::Lmirror => {
            // The reference reads P as the DIRECTION and O as the point
            // (`2dlmirror name ox oy dx dy` — mirror across the line
            // through O along D).
            if last < 3 {
                return Err("Syntax error".to_string());
            }
            let d = pt(session, last - 1)?;
            last -= 2;
            if last < 3 {
                return Err("Syntax error".to_string());
            }
            let o = pt(session, last - 1)?;
            last -= 2;
            let norm2 = d.coords.norm_squared();
            if norm2 <= 0.0 {
                return Err("Syntax error".to_string());
            }
            let du = d.coords / norm2.sqrt();
            let nvec = nalgebra::Vector2::new(-du.y, du.x);
            sim.rotation = nalgebra::Matrix2::identity() - 2.0 * nvec * nvec.transpose();
            sim.translation = o.coords - sim.rotation * o.coords;
        }
        Transform2Kind::Pscale => {
            if last < 4 {
                return Err("Syntax error".to_string());
            }
            let s = val(session, last)?;
            last -= 1;
            let p = pt(session, last - 1)?;
            last -= 2;
            sim.scale = s;
            sim.translation = p.coords - s * p.coords;
        }
    }

    // Every name is echoed, transformed when it resolves to a 2D carrier
    // or point (the null-handle walk of the OCCT handler).
    let names = &args[0..last];
    let mut out = String::new();
    for name in names {
        if let Some(v) = session.carrier2(name) {
            session.set_curve2d(name, apply_similarity2(&v, &sim));
        } else if let Some(p) = session.point2d(name) {
            session.set_point2d(name, sim.apply_point(p));
        }
        out.push_str(name);
        out.push(' ');
    }
    Ok(out)
}

fn apply_similarity2(v: &crate::session::Carrier2, t: &Similarity2) -> Curve2 {
    use ocad_geom::{Ellipse2, Hyperbola2, Parabola2};
    match &v.curve {
        Curve2::Line(l) => Curve2::Line(
            Line2::try_new(t.apply_point(l.origin()), t.dir(l.derivative()))
                .expect("similarity keeps directions unit"),
        ),
        // The mirrored frame carries BOTH directions explicitly: a
        // reflection flips the frame handedness, and the offset carrier's
        // normal follows the parametrization side — this is what turns a
        // same-valued offset from outer to inner under the corpus mirror
        // chains (the reference keeps offset*|scale|).
        Curve2::Circle(c) => Curve2::Circle(
            Circle2::try_new(
                t.apply_point(c.center()),
                t.dir(c.x_dir()),
                Some(t.dir(c.y_dir())),
                t.scale.abs() * c.radius(),
            )
            .expect("similarity keeps frames orthonormal"),
        ),
        Curve2::Ellipse(c) => Curve2::Ellipse(
            Ellipse2::try_new(
                t.apply_point(c.center()),
                t.dir(c.x_dir()),
                Some(t.dir(c.y_dir())),
                t.scale.abs() * c.major_radius(),
                t.scale.abs() * c.minor_radius(),
            )
            .expect("similarity keeps frames orthonormal"),
        ),
        Curve2::Hyperbola(c) => Curve2::Hyperbola(
            Hyperbola2::try_new(
                t.apply_point(c.center()),
                t.dir(c.x_dir()),
                Some(t.dir(c.y_dir())),
                t.scale.abs() * c.major_radius(),
                t.scale.abs() * c.minor_radius(),
            )
            .expect("similarity keeps frames orthonormal"),
        ),
        Curve2::Parabola(c) => Curve2::Parabola(
            // The Y direction travels with the frame (a mirror of the
            // whole Ax22d is the mirror of BOTH axes), not a fresh +90
            // turn of the mirrored X.
            Parabola2::try_new_with_y(
                t.apply_point(c.vertex()),
                t.dir(c.x_dir()),
                t.dir(c.y_dir()),
                t.scale.abs() * c.focal(),
            )
            .expect("similarity keeps the frame"),
        ),
        // Compound carriers transform recursively; the offset scales by
        // |s| WITHOUT a sign flip (the reference offset behavior): the
        // reflection flips the basis handedness, which turns the same
        // offset value from outer to inner — the corpus mirror chain
        // relies on exactly that.
        Curve2::Trimmed(t2) => Curve2::Trimmed(Box::new(ocad_geom::TrimmedCurve2 {
            basis: apply_similarity2(
                &crate::session::Carrier2 {
                    curve: t2.basis.clone(),
                    domain: (t2.u1, t2.u2),
                    shift: 0.0,
                },
                t,
            ),
            u1: t2.u1,
            u2: t2.u2,
            sense: t2.sense,
        })),
        Curve2::Offset(o) => Curve2::Offset(Box::new(ocad_geom::OffsetCurve2 {
            basis: apply_similarity2(
                &crate::session::Carrier2 {
                    curve: o.basis.clone(),
                    domain: (0.0, std::f64::consts::TAU),
                    shift: 0.0,
                },
                t,
            ),
            distance: o.distance * t.scale.abs(),
        })),
        Curve2::Spline(s) => {
            let moved: Vec<_> = s
                .controls()
                .iter()
                .map(|c| {
                    let p = t.apply_point(Point2::new(c.x, c.y));
                    nalgebra::Vector4::new(p.x, p.y, 0.0, c.w)
                })
                .collect();
            Curve2::Spline(
                ocad_geom::BSplineCurve::try_new(s.degree(), s.knots().to_vec(), moved)
                    .expect("same knots and count"),
            )
        }
    }
}

// ---------------------------------------------------------------------------
// offset — the reference's `offseting` group:
// 2D curve arm, then surface arm, then 3D curve arm with a reference
// direction. The 2D normal is the CLOCKWISE rotation of the tangent
// (T.y, -T.x) — outer for a CCW circle (reference anchor: r=20 offset +10
// measures 188.49555921538757).
// ---------------------------------------------------------------------------

/// OCCT `offset result basis dist` (2D), `offset result basis dist dx dy dz`
/// (3D curve), `offset result basis dist` (surface — with the surface
/// carrier slice).
pub fn offset(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len() + 1;
    if n < 4 {
        return Err("Syntax error".to_string());
    }
    let name = &args[0];
    let basis = &args[1];
    let dist = real(session, &args[2])?;

    // The 2D arm wins first, exactly like the OCCT lookup order.
    if let Some(v) = session.carrier2(basis) {
        let offset_basis = match &v.curve {
            Curve2::Trimmed(t2) => t2.basis.clone(),
            other => other.clone(),
        };
        session.set_curve2d(
            name,
            Curve2::Offset(Box::new(ocad_geom::OffsetCurve2 {
                basis: offset_basis,
                distance: dist,
            })),
        );
        return Ok(String::new());
    }
    // The surface arm sits behind the curve handles in the reference
    // lookup order (`offset name surface distance`).
    if let Some(mut surf) = session.surface(basis) {
        let basis_surface = match &surf.surface {
            // An offset of a windowed carrier offsets the same surface;
            // the window rides along (the offset surface's bounds are the
            // basis ones).
            ocad_brep::Surface::Spline(s) => ocad_brep::Surface::Spline(s.clone()),
            other => other.clone(),
        };
        surf.surface = ocad_brep::Surface::Offset(Box::new(ocad_brep::OffsetSurface {
            basis: basis_surface,
            distance: dist,
        }));
        session.set_surface(name, surf);
        return Ok(String::new());
    }
    if let Some(v) = session.carrier3(basis) {
        // The 3D arm needs the reference direction (OCCT n < 7 rejects).
        if n < 7 {
            return Err("Syntax error".to_string());
        }
        let dir = Vector3::new(
            real(session, &args[3])?,
            real(session, &args[4])?,
            real(session, &args[5])?,
        );
        let norm = dir.norm();
        if !norm.is_finite() || norm <= 1e-12 {
            return Err("Syntax error".to_string());
        }
        let offset_basis = match &v.curve {
            Curve3::Trimmed(t2) => t2.basis.clone(),
            other => other.clone(),
        };
        session.set_curve(
            name,
            Curve3::Offset(Box::new(ocad_brep::OffsetCurve3 {
                basis: offset_basis,
                distance: dist,
                ref_dir: dir / norm,
            })),
        );
        return Ok(String::new());
    }
    Err("Syntax error".to_string())
}

#[cfg(test)]
mod length_tests {
    use super::*;
    use crate::session::Carrier3;

    /// The corpus `trim c 0 pi` + `checklength` shape: the trimmed circle
    /// must ride the exact caliber — Simpson over the constant speed would
    /// smear sin/cos rounding noise into the last ulp and land one digit
    /// off the closed form the script constants carry.
    #[test]
    fn trimmed_circle_length_is_the_closed_form() {
        let circle = ocad_geom::Circle3::try_new(
            nalgebra::Point3::new(-30.0, 30.0, 0.0),
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 1.0, 0.0),
            20.0,
        )
        .unwrap();
        let carrier = Carrier3 {
            curve: Curve3::Trimmed(Box::new(ocad_brep::TrimmedCurve3 {
                basis: Curve3::Circle(circle),
                u1: 0.0,
                u2: std::f64::consts::PI,
                sense: true,
            })),
            domain: (0.0, std::f64::consts::PI),
            shift: 0.0,
        };
        let length = bounded_length(&carrier, ocad_kernel::precision::LINEAR).unwrap();
        assert_eq!(length.to_bits(), (20.0 * std::f64::consts::PI).to_bits());
    }

    /// A non-analytic carrier integrates its speed through the adaptive
    /// Gauss ladder; a straight cubic B-spline has its exact chord length.
    #[test]
    fn spline_length_uses_the_adaptive_gauss_caliber() {
        use nalgebra::Vector4;
        let controls: Vec<Vector4<f64>> = [0.0, 2.0, 7.0, 10.0]
            .iter()
            .map(|&x| Vector4::new(x, 0.0, 0.0, 1.0))
            .collect();
        let spline = ocad_geom::BSplineCurve::try_new(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        let carrier = Carrier3 {
            curve: Curve3::Spline(spline),
            domain: (0.0, 1.0),
            shift: 0.0,
        };
        let length = bounded_length(&carrier, ocad_kernel::precision::LINEAR).unwrap();
        assert!((length - 10.0).abs() < 1e-9, "spline length {length}");
    }

    /// The reversed trim runs the same closed form through |span|.
    #[test]
    fn reversed_trimmed_circle_length_is_exact() {
        let circle = ocad_geom::Circle3::try_new(
            nalgebra::Point3::new(0.0, 0.0, 0.0),
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let carrier = Carrier3 {
            curve: Curve3::Trimmed(Box::new(ocad_brep::TrimmedCurve3 {
                basis: Curve3::Circle(circle),
                u1: 0.0,
                u2: std::f64::consts::TAU,
                sense: false,
            })),
            domain: (0.0, std::f64::consts::TAU),
            shift: 0.0,
        };
        let length = bounded_length(&carrier, ocad_kernel::precision::LINEAR).unwrap();
        assert_eq!(length.to_bits(), std::f64::consts::TAU.to_bits());
    }

    #[test]
    fn ellipse_3d_uses_the_two_trailing_radii() {
        let mut session = Session::new();
        ellipse(
            &mut session,
            &[
                "w".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "15".into(),
                "10".into(),
            ],
        )
        .unwrap();
        let curve = session.curve("w").unwrap();
        let p0 = curve.point(0.0).unwrap();
        assert!((p0 - nalgebra::Point3::new(15.0, 0.0, 0.0)).norm() < 1e-9);
        let p1 = curve.point(std::f64::consts::FRAC_PI_2).unwrap();
        assert!((p1 - nalgebra::Point3::new(0.0, 10.0, 0.0)).norm() < 1e-9);
    }
}
