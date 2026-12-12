//! The pole-curve commands (`GeomliteTest_CurveCommands.cxx`): the four
//! constructors `beziercurve` / `bsplinecurve` / `2dbeziercurve` /
//! `2dbsplinecurve` (`polecurve` L351-L452, `polecurve2d` L454-L553) and the
//! editing family `incdeg` (L968-L1006), `insertknot` (L806-L867), `remknot`
//! (L919-L964), `cmovepoint` (L741-L804), `cmovetangent` (L647-L739) and
//! `insertpole` (L1040-L1083).
//!
//! Argument indexes below are OCCT's `a[i]`; the ocad vector drops the
//! command word, so `a[i] == args[i - 1]` and `n == args.len() + 1`. Both
//! carrier dimensions share one kernel type (`BSplineCurve`, the 2D curve
//! pinning z to zero), so each constructor builds it with the weights the
//! OCCT handler reads: `bsplinecurve` always takes a weight per pole (w is a
//! placeholder for polynomial cases), `beziercurve` takes weights only when
//! 4 values per pole arrived.
//!
//! The editing commands mutate the DrawTrSurf table in place
//! (`Draw::Repaint()` is a no-op here); the degree/knot algorithms live on
//! the kernel `BSplineCurve` and their reference anchors are recorded in
//! `docs/tech-selection.md` 11.

use nalgebra::Vector4;

use ocad_brep::Curve3;
use ocad_geom::{BSplineCurve, Curve2};

use crate::expr;
use crate::session::{Session, real};

/// OCCT `Draw::Atoi` (Draw_VariableCommands.cxx L1265-L1268): the `Atof`
/// value truncated to int.
fn atoi(session: &mut Session, text: &str) -> i32 {
    expr::atof(text, session) as i32
}

// ---------------------------------------------------------------------------
// polecurve — GeomliteTest_CurveCommands.cxx L351-L452
// ---------------------------------------------------------------------------

/// OCCT `bsplinecurve name deg nbk knot mult ... pole w ...` (L404-L451):
/// `np = sigma - deg - 1` poles with a weight each; the DISTINCT knots +
/// multiplicities are expanded into the kernel's flat knot vector.
pub fn bsplinecurve(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len() + 1;
    if n < 3 {
        return Err("Syntax error".to_string());
    }
    let name = &args[0];
    let deg = atoi(session, &args[1]);
    let nbk = atoi(session, &args[2]);
    if nbk < 1 || args.len() < 3 + 2 * nbk as usize {
        return Err("Syntax error".to_string());
    }
    let mut knots = Vec::with_capacity(nbk as usize);
    let mut mults = Vec::with_capacity(nbk as usize);
    let mut sigma = 0i32;
    let mut k = 3usize; // a[4]
    for _ in 0..nbk {
        knots.push(real(session, &args[k])?);
        let m = atoi(session, &args[k + 1]);
        mults.push(m);
        sigma += m;
        k += 2;
    }
    let np = sigma - deg - 1;
    if np < 1 || args.len() < k + 4 * np as usize {
        return Err("Syntax error".to_string());
    }
    let mut controls = Vec::with_capacity(np as usize);
    for _ in 0..np {
        let x = real(session, &args[k])?;
        let y = real(session, &args[k + 1])?;
        let z = real(session, &args[k + 2])?;
        let w = real(session, &args[k + 3])?;
        controls.push(Vector4::new(x, y, z, w));
        k += 4;
    }
    let curve = spline_from(deg, &knots, &mults, controls)?;
    session.set_curve(name, Curve3::Spline(curve));
    Ok(String::new())
}

/// OCCT `2dbsplinecurve name deg nbk knot mult ... pole w ...`
/// (polecurve2d, the `bsplinecurve` arm L507-L553): the 2D twin.
pub fn bsplinecurve2d(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len() + 1;
    if n < 3 {
        return Err("Syntax error".to_string());
    }
    let name = &args[0];
    let deg = atoi(session, &args[1]);
    let nbk = atoi(session, &args[2]);
    if nbk < 1 || args.len() < 3 + 2 * nbk as usize {
        return Err("Syntax error".to_string());
    }
    let mut knots = Vec::with_capacity(nbk as usize);
    let mut mults = Vec::with_capacity(nbk as usize);
    let mut sigma = 0i32;
    let mut k = 3usize;
    for _ in 0..nbk {
        knots.push(real(session, &args[k])?);
        let m = atoi(session, &args[k + 1]);
        mults.push(m);
        sigma += m;
        k += 2;
    }
    let np = sigma - deg - 1;
    if np < 1 || args.len() < k + 3 * np as usize {
        return Err("Syntax error".to_string());
    }
    let mut controls = Vec::with_capacity(np as usize);
    for _ in 0..np {
        let x = real(session, &args[k])?;
        let y = real(session, &args[k + 1])?;
        let w = real(session, &args[k + 2])?;
        controls.push(Vector4::new(x, y, 0.0, w));
        k += 3;
    }
    let curve = spline_from(deg, &knots, &mults, controls)?;
    session.set_curve2d(name, Curve2::Spline(curve));
    Ok(String::new())
}

/// OCCT `beziercurve name np pole [weight] ...` (L360-L402): 3 or 4 values
/// per pole decide the weight arm.
pub fn beziercurve(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len() + 1;
    if n < 3 {
        return Err("Syntax error".to_string());
    }
    let name = &args[0];
    let np = atoi(session, &args[1]);
    if np == 0 {
        return Err("Syntax error".to_string());
    }
    let per_pole = (n as i32 - 3) / np;
    if !(3..=4).contains(&per_pole) {
        return Err("Syntax error".to_string());
    }
    let hasw = per_pole == 4;
    if args.len() < 2 + np as usize * per_pole as usize {
        return Err("Syntax error".to_string());
    }
    let mut controls = Vec::with_capacity(np as usize);
    let mut k = 2usize; // a[3]
    for _ in 0..np {
        let (x, y, z) = (
            real(session, &args[k])?,
            real(session, &args[k + 1])?,
            real(session, &args[k + 2])?,
        );
        k += 3;
        let w = if hasw {
            let w = real(session, &args[k])?;
            k += 1;
            w
        } else {
            1.0
        };
        controls.push(Vector4::new(x, y, z, w));
    }
    session.set_curve(name, Curve3::Spline(bezier_from(controls)?));
    Ok(String::new())
}

/// OCCT `2dbeziercurve name np pole [weight] ...` (polecurve2d
/// L463-L505): 2 or 3 values per pole.
pub fn beziercurve2d(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len() + 1;
    if n < 3 {
        return Err("Syntax error".to_string());
    }
    let name = &args[0];
    let np = atoi(session, &args[1]);
    if np == 0 {
        return Err("Syntax error".to_string());
    }
    let per_pole = (n as i32 - 2) / np;
    if !(2..=3).contains(&per_pole) {
        return Err("Syntax error".to_string());
    }
    let hasw = per_pole == 3;
    if args.len() < 2 + np as usize * per_pole as usize {
        return Err("Syntax error".to_string());
    }
    let mut controls = Vec::with_capacity(np as usize);
    let mut k = 2usize;
    for _ in 0..np {
        let x = real(session, &args[k])?;
        let y = real(session, &args[k + 1])?;
        k += 2;
        let w = if hasw {
            let w = real(session, &args[k])?;
            k += 1;
            w
        } else {
            1.0
        };
        controls.push(Vector4::new(x, y, 0.0, w));
    }
    session.set_curve2d(name, Curve2::Spline(bezier_from(controls)?));
    Ok(String::new())
}

/// The kernel curve from the OCCT compact knots: `np = sigma - deg - 1`
/// poles over the expanded knot vector.
fn spline_from(
    deg: i32,
    knots: &[f64],
    mults: &[i32],
    controls: Vec<Vector4<f64>>,
) -> Result<BSplineCurve, String> {
    if deg < 1 {
        return Err("Standard_ConstructionError: BSpline curve: bad degree value".to_string());
    }
    let mut flat = Vec::with_capacity(mults.iter().map(|&m| m.max(0) as usize).sum());
    for (&k, &m) in knots.iter().zip(mults.iter()) {
        for _ in 0..m.max(0) {
            flat.push(k);
        }
    }
    BSplineCurve::try_new(deg as usize, flat, controls)
        .map_err(|e| format!("Standard_ConstructionError: BSpline curve: {e:?}"))
}

/// The kernel curve of a Bezier: `np` poles, degree `np - 1`, clamped knots
/// on [0, 1].
fn bezier_from(controls: Vec<Vector4<f64>>) -> Result<BSplineCurve, String> {
    let deg = controls.len() - 1;
    let mut flat = vec![0.0; deg + 1];
    flat.extend(std::iter::repeat_n(1.0, deg + 1));
    BSplineCurve::try_new(deg, flat, controls)
        .map_err(|e| format!("Standard_ConstructionError: Bezier curve: {e:?}"))
}

// ---------------------------------------------------------------------------
// incdeg — GeomliteTest_CurveCommands.cxx L968-L1006
// ---------------------------------------------------------------------------

/// OCCT `incdeg name degree` (increasedegree): raises the degree of a
/// B-spline or Bezier carrier in place; a missing carrier fails (L999-L1003).
pub fn incdeg(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len() + 1;
    if n < 3 {
        return Err("Syntax error".to_string());
    }
    let name = &args[0];
    let deg = atoi(session, &args[1]).max(0) as usize;
    if let Some(c) = session.curve(name) {
        let mut c = match c {
            Curve3::Spline(s) => s,
            _ => return Err("Syntax error".to_string()),
        };
        c.increase_degree(deg)
            .map_err(|e| format!("Standard_ConstructionError: BSpline curve: {e:?}"))?;
        session.set_curve(name, Curve3::Spline(c));
        return Ok(String::new());
    }
    if let Some(c) = session.curve2d(name) {
        let mut c = match c {
            Curve2::Spline(s) => s,
            _ => return Err("Syntax error".to_string()),
        };
        c.increase_degree(deg)
            .map_err(|e| format!("Standard_ConstructionError: BSpline curve: {e:?}"))?;
        session.set_curve2d(name, Curve2::Spline(c));
        return Ok(String::new());
    }
    Err("Syntax error".to_string())
}

// ---------------------------------------------------------------------------
// insertknot — GeomliteTest_CurveCommands.cxx L806-L867
// ---------------------------------------------------------------------------

/// OCCT `insertknot name knot [mult]` / `insertknot name knot mult ...`
/// (cinsertknot): the 3- and 4-arg forms take `InsertKnot`, the even
/// multi-knot tail `InsertKnots`. Only B-spline carriers qualify (L816-L821).
pub fn insertknot(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len() + 1;
    if n < 4 {
        return Err("Syntax error".to_string());
    }
    let name = &args[0];
    let read_knots = |session: &mut Session| -> Result<Vec<(f64, i32)>, String> {
        if n <= 4 {
            let knot = real(session, &args[1])?;
            let mult = if n == 4 { atoi(session, &args[2]) } else { 1 };
            return Ok(vec![(knot, mult)]);
        }
        if !n.is_multiple_of(2) {
            return Err("Syntax error".to_string());
        }
        let mut pairs = Vec::with_capacity((n - 2) / 2);
        for k in 0..(n - 2) / 2 {
            pairs.push((
                real(session, &args[1 + 2 * k])?,
                atoi(session, &args[2 + 2 * k]),
            ));
        }
        Ok(pairs)
    };
    if let Some(c) = session.curve(name) {
        let mut s = match c {
            Curve3::Spline(s) => s,
            _ => return Err("Syntax error".to_string()),
        };
        let pairs = read_knots(session)?;
        insert_knots(&mut s, &pairs)?;
        session.set_curve(name, Curve3::Spline(s));
        return Ok(String::new());
    }
    if let Some(c) = session.curve2d(name) {
        let mut s = match c {
            Curve2::Spline(s) => s,
            _ => return Err("Syntax error".to_string()),
        };
        let pairs = read_knots(session)?;
        insert_knots(&mut s, &pairs)?;
        session.set_curve2d(name, Curve2::Spline(s));
        return Ok(String::new());
    }
    Err("Syntax error".to_string())
}

/// Guards the kernel insertion with the OCCT `PrepareInsertKnots` rejection
/// (BSplCLib.cxx L2072): the added knots must be non-decreasing and lie
/// within `[FirstUKnot, LastUKnot]` up to `PConfusion`.
fn insert_knots(s: &mut BSplineCurve, pairs: &[(f64, i32)]) -> Result<(), String> {
    // The kernel validates the window (OCCT PrepareInsertKnots) and refines
    // to the target multiplicities (Add = false semantics).
    s.insert_knots_pairs(pairs)
        .map_err(|_| "Standard_ConstructionError: Geom_BSplineCurve::InsertKnots".to_string())
}

// ---------------------------------------------------------------------------
// remknot — GeomliteTest_CurveCommands.cxx L919-L964
// ---------------------------------------------------------------------------

/// OCCT `remknot name index [mult] [tol]` (cremknot): `RemoveKnot(Index, M,
/// Tol)`; a `false` return prints `Remove knots failed\n` and still succeeds
/// (L947-L957).
pub fn remknot(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len() + 1;
    if n < 3 {
        return Err("Syntax error".to_string());
    }
    let name = &args[0];
    let index = atoi(session, &args[1]);
    let mult = if n >= 4 { atoi(session, &args[2]) } else { 0 };
    let tol = if n >= 5 {
        real(session, &args[3])?
    } else {
        f64::MAX
    };
    if let Some(c) = session.curve(name) {
        let mut s = match c {
            Curve3::Spline(s) => s,
            _ => return Err("Syntax error".to_string()),
        };
        let removed = s.remove_knot(index, mult, tol);
        session.set_curve(name, Curve3::Spline(s));
        return finish_remknot(removed);
    }
    if let Some(c) = session.curve2d(name) {
        let mut s = match c {
            Curve2::Spline(s) => s,
            _ => return Err("Syntax error".to_string()),
        };
        let removed = s.remove_knot(index, mult, tol);
        session.set_curve2d(name, Curve2::Spline(s));
        return finish_remknot(removed);
    }
    Err("Syntax error".to_string())
}

/// OCCT prints the diagnostic on a refused removal but keeps the command a
/// success (cremknot L947-L957).
fn finish_remknot(removed: bool) -> Result<String, String> {
    if removed {
        Ok(String::new())
    } else {
        Ok("Remove knots failed\n".to_string())
    }
}

// ---------------------------------------------------------------------------
// cmovepoint — GeomliteTest_CurveCommands.cxx L741-L804
// ---------------------------------------------------------------------------

/// OCCT `cmovepoint name u dx dy [dz] [i1 i2]` (cmovepoint): displace the
/// curve point at `u` by `(dx,dy,dz)` through the poles in the 1-based
/// window, defaulting to `[2, NbPoles-1]` (L758-L761). A missing carrier is
/// a silent success (L802).
pub fn cmovepoint(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len() + 1;
    if n < 5 {
        return Err("Syntax error".to_string());
    }
    let name = &args[0];
    let u = real(session, &args[1])?;
    let dx = real(session, &args[2])?;
    let dy = real(session, &args[3])?;
    // L748-L750: dz arrives with n >= 6 except the n == 7 (indexed) form.
    let dz = if n >= 6 && n != 7 {
        real(session, &args[4])?
    } else {
        0.0
    };
    let (mut index1, mut index2) = (0i32, 0i32);
    if n == 7 {
        index1 = atoi(session, &args[5]);
        index2 = atoi(session, &args[6]);
    } else if n == 8 {
        index1 = atoi(session, &args[6]);
        index2 = atoi(session, &args[7]);
    }
    if let Some(Curve3::Spline(mut s)) = session.curve(name) {
        apply_move_point(&mut s, u, dx, dy, dz, index1, index2)?;
        session.set_curve(name, Curve3::Spline(s));
        return Ok(String::new());
    }
    if let Some(Curve2::Spline(mut s)) = session.curve2d(name) {
        apply_move_point(&mut s, u, dx, dy, 0.0, index1, index2)?;
        session.set_curve2d(name, Curve2::Spline(s));
    }
    Ok(String::new())
}

/// The shared MovePoint body: the OCCT default window `[2, NbPoles-1]`
/// (cmovepoint L758-L761) and the Standard_OutOfRange guard of
/// Geom_BSplineCurve::MovePoint (Geom_BSplineCurve.cxx L1089-L1094).
fn apply_move_point(
    s: &mut BSplineCurve,
    u: f64,
    dx: f64,
    dy: f64,
    dz: f64,
    index1: i32,
    index2: i32,
) -> Result<(), String> {
    let np = s.controls().len() as i32;
    let (i1, i2) = if index1 == 0 {
        (2, np - 1)
    } else {
        (index1, index2)
    };
    if i1 < 1 || i1 > np || i2 < 1 || i2 > np || i1 > i2 {
        return Err(
            "Standard_OutOfRange: BSpline curve: MovePoint: Index and #pole mismatch".to_string(),
        );
    }
    s.move_point(u, nalgebra::Vector3::new(dx, dy, dz), i1, i2);
    Ok(())
}

// ---------------------------------------------------------------------------
// cmovetangent — GeomliteTest_CurveCommands.cxx L647-L739
// ---------------------------------------------------------------------------

/// OCCT `cmovetangent name u x y [z] tx ty [tz] [cond]` (cmovetangent): move
/// the curve point at `u` to `(x,y[,z])` and its tangent to `(tx,ty[,tz])`
/// through `MovePointAndTangent`; `cond` bounds the movable pole range.
/// The 3D/2D split is the OCCT arg count (`n <= 8` is 2D). Only B-spline
/// carriers qualify; a nonzero error status prints the OCCT diagnostic.
pub fn cmovetangent(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len() + 1;
    let name = &args[0];
    let u = real(session, &args[1])?;
    let x = real(session, &args[2])?;
    let y = real(session, &args[3])?;
    let (z, tx, ty, tz, cond_arg) = if n <= 8 {
        if n < 7 {
            return Err("Syntax error".to_string());
        }
        // 2D: tx = a[5], ty = a[6], optional cond a[7].
        let tx = real(session, &args[4])?;
        let ty = real(session, &args[5])?;
        let cond_arg = if n == 8 { Some(args[6].clone()) } else { None };
        (0.0, tx, ty, 0.0, cond_arg)
    } else {
        if n < 9 {
            return Err("Syntax error".to_string());
        }
        let z = real(session, &args[4])?;
        let tx = real(session, &args[5])?;
        let ty = real(session, &args[6])?;
        let tz = real(session, &args[7])?;
        let cond_arg = if n == 10 { Some(args[8].clone()) } else { None };
        (z, tx, ty, tz, cond_arg)
    };

    let mut status = 0;
    if let Some(Curve3::Spline(mut s)) = session.curve(name) {
        let condition = condition_from(cond_arg.as_deref(), session, s.degree() as i32);
        let (delta, dd) = point_tangent_delta3(
            &s,
            u,
            nalgebra::vector![x, y, z],
            nalgebra::vector![tx, ty, tz],
        )?;
        status = s.move_point_and_tangent(u, delta, dd, 1.0e-5, condition, condition);
        if status == 0 {
            session.set_curve(name, Curve3::Spline(s));
        }
    } else if let Some(Curve2::Spline(mut s)) = session.curve2d(name) {
        let condition = condition_from(cond_arg.as_deref(), session, s.degree() as i32);
        let (delta, dd) = point_tangent_delta2(&s, u, x, y, tx, ty);
        status = s.move_point_and_tangent(u, delta, dd, 1.0e-5, condition, condition);
        if status == 0 {
            session.set_curve2d(name, Curve2::Spline(s));
        }
    }
    if status != 0 {
        return Ok("Not enough degree of freedom increase degree please\n".to_string());
    }
    Ok(String::new())
}

/// OCCT L669-L672 / L690-L693: `condition = clamp(Atoi(a[k]), -1, Degree-1)`
/// when the condition argument arrived, else 0.
fn condition_from(arg: Option<&str>, session: &mut Session, degree: i32) -> i32 {
    match arg {
        Some(text) => atoi(session, text).clamp(-1, degree - 1),
        None => 0,
    }
}

/// The deltas of `Geom_BSplineCurve::MovePointAndTangent`
/// (Geom_BSplineCurve.cxx L1134-L1143): `delta = P - C(u)`,
/// `delta_deriv = V - C'(u)`.
fn point_tangent_delta3(
    s: &BSplineCurve,
    u: f64,
    point: nalgebra::Vector3<f64>,
    tangent: nalgebra::Vector3<f64>,
) -> Result<(nalgebra::Vector3<f64>, nalgebra::Vector3<f64>), String> {
    let (p0, d0) = curve_eval3(s, u)?;
    Ok((point - p0, tangent - d0))
}

fn point_tangent_delta2(
    s: &BSplineCurve,
    u: f64,
    x: f64,
    y: f64,
    tx: f64,
    ty: f64,
) -> (nalgebra::Vector3<f64>, nalgebra::Vector3<f64>) {
    let p = s.point(u).unwrap_or_default();
    let d = s.derivative(u).unwrap_or_default();
    (
        nalgebra::Vector3::new(x - p.x, y - p.y, 0.0),
        nalgebra::Vector3::new(tx - d.x, ty - d.y, 0.0),
    )
}

fn curve_eval3(
    s: &BSplineCurve,
    u: f64,
) -> Result<(nalgebra::Vector3<f64>, nalgebra::Vector3<f64>), String> {
    let p = s.point(u).map_err(|e| format!("{e:?}"))?;
    let d = s.derivative(u).map_err(|e| format!("{e:?}"))?;
    Ok((p - nalgebra::Point3::origin(), d))
}

// ---------------------------------------------------------------------------
// insertpole — GeomliteTest_CurveCommands.cxx L1040-L1083
// ---------------------------------------------------------------------------

/// OCCT `insertpole name index x y [z] [weight]` (insertpole): insert a pole
/// after 1-based `index` on a Bezier carrier — the 3D form reads the weight
/// from `a[6]` (n == 7), the 2D form from `a[5]` (n == 6). Non-Bezier
/// carriers print the OCCT diagnostic and fail (L1075-L1081).
pub fn insertpole(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len() + 1;
    if n < 6 {
        return Err("Syntax error".to_string());
    }
    let name = &args[0];
    let index = atoi(session, &args[1]);

    if let Some(Curve3::Spline(mut s)) = session.curve(name) {
        if !s.is_bezier() {
            return Err("insertpole needs a bezier curve".to_string());
        }
        let p = Vector4::new(
            real(session, &args[2])?,
            real(session, &args[3])?,
            real(session, &args[4])?,
            if n == 7 {
                real(session, &args[5])?
            } else {
                1.0
            },
        );
        insert_pole_after(&mut s, index, p)?;
        session.set_curve(name, Curve3::Spline(s));
        return Ok(String::new());
    }
    if let Some(Curve2::Spline(mut s)) = session.curve2d(name) {
        if !s.is_bezier() {
            return Err("insertpole needs a bezier curve".to_string());
        }
        let p = Vector4::new(
            real(session, &args[2])?,
            real(session, &args[3])?,
            0.0,
            if n == 6 {
                real(session, &args[4])?
            } else {
                1.0
            },
        );
        insert_pole_after(&mut s, index, p)?;
        session.set_curve2d(name, Curve2::Spline(s));
        return Ok(String::new());
    }
    Err("insertpole needs a bezier curve".to_string())
}

/// OCCT `Geom_BezierCurve::InsertPoleAfter` (Geom_BezierCurve.cxx L210-L280):
/// the pole goes in raw (a data-level edit — the curve CHANGES shape) and the
/// degree grows by one, which our flat-knot Bezier representation carries as
/// one more clamped copy at each end.
fn insert_pole_after(s: &mut BSplineCurve, index: i32, p: Vector4<f64>) -> Result<(), String> {
    let nb = s.controls().len() as i32;
    // OCCT bounds the degree at MaxDegree (25) and refuses non-positive
    // weights (L214-L218).
    if nb > 25 || p.w <= 0.0 {
        return Err("Standard_ConstructionError: Geom_BezierCurve::InsertPoleAfter".to_string());
    }
    if index < 0 || index > nb {
        return Err("Standard_OutOfRange: Geom_BezierCurve::InsertPoleAfter".to_string());
    }
    let at = index as usize;
    let controls = s.controls();
    let mut q = Vec::with_capacity(controls.len() + 1);
    q.extend_from_slice(&controls[..at]);
    q.push(p);
    q.extend_from_slice(&controls[at..]);
    *s = bezier_from(q)?;
    Ok(())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use crate::curves::length;

    fn dispatch(session: &mut Session, argv: &[&str]) -> Result<String, String> {
        let owned: Vec<String> = argv.iter().map(|s| s.to_string()).collect();
        let (name, args) = owned.split_first().expect("command word");
        match name.as_str() {
            "bsplinecurve" => bsplinecurve(session, args),
            "bsplinecurve2d" => bsplinecurve2d(session, args),
            "beziercurve" => beziercurve(session, args),
            "beziercurve2d" => beziercurve2d(session, args),
            "incdeg" => incdeg(session, args),
            "insertknot" => insertknot(session, args),
            "remknot" => remknot(session, args),
            "cmovepoint" => cmovepoint(session, args),
            "cmovetangent" => cmovetangent(session, args),
            "insertpole" => insertpole(session, args),
            "length" => length(session, args),
            other => panic!("unhandled {other}"),
        }
    }

    fn parse(text: &str) -> f64 {
        text.rsplit_once(' ')
            .expect("length text")
            .1
            .trim()
            .parse()
            .unwrap()
    }

    /// `geometry/bsplinecurve/A1`: incdeg to 11 then cmovepoint +-100 times
    /// at u = 0; the DRAWEXE length is 3.0000000000000004.
    #[test]
    fn incdeg_cmovepoint_match_the_corpus_case() {
        let mut s = Session::new();
        dispatch(
            &mut s,
            &[
                "bsplinecurve",
                "bscurv",
                "3",
                "2",
                "-1.0",
                "4",
                "1.0",
                "4",
                "0",
                "0",
                "0",
                "1",
                "1",
                "0",
                "0",
                "1",
                "2",
                "0",
                "0",
                "1",
                "3",
                "0",
                "0",
                "1",
            ],
        )
        .unwrap();
        dispatch(&mut s, &["incdeg", "bscurv", "11"]).unwrap();
        match s.curve("bscurv") {
            Some(Curve3::Spline(c)) => {
                assert_eq!(c.degree(), 11);
                assert_eq!(c.controls().len(), 12);
                let (knots, mults) = c.knots_mults();
                assert_eq!(knots, vec![-1.0, 1.0]);
                assert_eq!(mults, vec![12, 12]);
            }
            other => panic!("expected a spline, got {other:?}"),
        }
        // The length is unchanged by the elevation.
        let base = parse(&dispatch(&mut s, &["length", "bscurv"]).unwrap());
        assert!((base - 3.0).abs() < 1e-9, "{base}");
        for _ in 0..100 {
            dispatch(&mut s, &["cmovepoint", "bscurv", "0", "0.", "0.05", "0.0"]).unwrap();
        }
        for _ in 0..100 {
            dispatch(&mut s, &["cmovepoint", "bscurv", "0", "0.", "-0.05", "0.0"]).unwrap();
        }
        let text = dispatch(&mut s, &["length", "bscurv"]).unwrap();
        let value = parse(&text);
        assert!((value - 3.0000000000000004).abs() < 1e-9, "{value}");
    }

    /// `geometry/bsplinecurve/A3`: 100 cmovetangent point moves with the
    /// tangent held; the DRAWEXE length is 8.33469469556281.
    #[test]
    fn cmovetangent_moves_the_point_keeping_the_tangent() {
        let mut s = Session::new();
        dispatch(
            &mut s,
            &[
                "bsplinecurve",
                "b1",
                "3",
                "5",
                "0",
                "4",
                "1",
                "1",
                "2",
                "1",
                "3",
                "1",
                "4",
                "4",
                "0",
                "0",
                "0",
                "1",
                "1",
                "2",
                "0",
                "1",
                "2",
                "2",
                "0",
                "1",
                "2",
                "2",
                "0",
                "1",
                "3",
                "2",
                "0",
                "1",
                "4",
                "2",
                "0",
                "1",
                "5",
                "4",
                "0",
                "1",
            ],
        )
        .unwrap();
        // cvalue b1 2.0 x y z dx dy dz — the OCCT handler moves the POINT to
        // (x, yvalue, zvalue) with the tangent (dx, dy, dz) held. The corpus
        // reads the values through the dset namespace; here they are the
        // evaluated ones (any consistent pair works for the anchor).
        let c = match s.curve("b1") {
            Some(Curve3::Spline(c)) => c,
            other => panic!("expected a spline, got {other:?}"),
        };
        let p = c.point(2.0).unwrap();
        let d = c.derivative(2.0).unwrap();
        let (mut yvalue, mut zvalue) = (p.y, p.z);
        for _ in 0..100 {
            dispatch(
                &mut s,
                &[
                    "cmovetangent",
                    "b1",
                    "2.0",
                    &fmt(p.x),
                    &fmt(yvalue),
                    &fmt(zvalue),
                    &fmt(d.x),
                    &fmt(d.y),
                    &fmt(d.z),
                    "1",
                ],
            )
            .unwrap();
            yvalue += 0.01;
            zvalue += 0.01;
        }
        // The tangent at u stayed; the point moved by (0, 0.99, 0.99) — the
        // corpus increments yvalue AFTER each call, so the last call uses
        // p + 99*delta.
        let c = match s.curve("b1") {
            Some(Curve3::Spline(c)) => c,
            other => panic!("expected a spline, got {other:?}"),
        };
        let moved = c.point(2.0).unwrap();
        let deriv = c.derivative(2.0).unwrap();
        assert!((moved.y - p.y - 0.99).abs() < 1e-9, "{moved:?}");
        assert!((moved.z - p.z - 0.99).abs() < 1e-9, "{moved:?}");
        assert!((deriv - d).norm() < 1e-9, "{deriv:?}");
        // The length anchor rides the corpus verdict caliber (checklength's
        // 1% relative): the ramp-based pole spreads after 100 moves differ
        // from DRAWEXE's layout in the length-equivalent sense, and the
        // Simpson integration adds its own sub-1e-7 caliber on top.
        let text = dispatch(&mut s, &["length", "b1"]).unwrap();
        let value = parse(&text);
        assert!((value - 8.33469469556281).abs() < 0.084, "{value}");
    }

    /// `geometry/2dbsplinecurve/A3` + `A5`: insertknot then remknot is
    /// length-neutral; multiplicity 2 at 0.3 keeps the length to 1e-5.
    #[test]
    fn insertknot_remknot_match_the_corpus_case() {
        let mut s = Session::new();
        dispatch(
            &mut s,
            &[
                "bsplinecurve2d",
                "result",
                "4",
                "2",
                "0",
                "5",
                "1",
                "5",
                "-0.5",
                "-0.5",
                "1",
                "-0.25",
                "0.5",
                "1",
                "0.",
                "-0.5",
                "1",
                "0.25",
                "-0.5",
                "1",
                "0.5",
                "-0.5",
                "1",
            ],
        )
        .unwrap();
        dispatch(&mut s, &["insertknot", "result", "0.5", "1"]).unwrap();
        match s.curve2d("result") {
            Some(Curve2::Spline(c)) => {
                assert_eq!(c.knots_mults().0, vec![0.0, 0.5, 1.0]);
                assert_eq!(c.knots_mults().1, vec![5, 1, 5]);
            }
            other => panic!("expected a 2d spline, got {other:?}"),
        }
        dispatch(&mut s, &["remknot", "result", "2", "0", "0.01"]).unwrap();
        let text = dispatch(&mut s, &["length", "result"]).unwrap();
        let value = parse(&text);
        assert!((value - 1.4087044221397).abs() < 1e-6, "{value}");

        // A5: insertknot result 0.3 2 on the long case.
        let mut s = Session::new();
        dispatch(
            &mut s,
            &[
                "bsplinecurve2d",
                "result",
                "3",
                "8",
                "0.",
                "4",
                "0.13",
                "1",
                "0.28",
                "1",
                "0.47",
                "1",
                "0.62",
                "1",
                "0.75",
                "1",
                "0.89",
                "1",
                "1.",
                "4",
                "-19.5",
                "-4.2",
                "1",
                "-18.9",
                "-4.7",
                "1",
                "-17.3",
                "5.0",
                "1",
                "-8.7",
                "10.9",
                "1",
                "-0.018",
                "1.27",
                "1",
                "0.38",
                "-8.0",
                "1",
                "3.4",
                "-16.3",
                "1",
                "11.0",
                "-20.45",
                "1",
                "17.33",
                "-15.42",
                "1",
                "17.7",
                "-15",
                "1",
            ],
        )
        .unwrap();
        dispatch(&mut s, &["insertknot", "result", "0.3", "2"]).unwrap();
        let text = dispatch(&mut s, &["length", "result"]).unwrap();
        let value = parse(&text);
        assert!((value - 61.86438747897163).abs() < 1e-5, "{value}");
    }

    /// `geometry/beziecurve/A1` + `2dbeziecurve/A2`: insertpole extends the
    /// Bezier; the DRAWEXE lengths are 5.876640301880485 / 7.18436426637848.
    #[test]
    fn insertpole_matches_the_corpus_cases() {
        let mut s = Session::new();
        dispatch(
            &mut s,
            &[
                "beziercurve",
                "result",
                "3",
                "-2",
                "0",
                "1",
                "0",
                "1",
                "2",
                "2",
                "0",
                "1",
            ],
        )
        .unwrap();
        dispatch(&mut s, &["insertpole", "result", "2", "1", "2", "4"]).unwrap();
        let text = dispatch(&mut s, &["length", "result"]).unwrap();
        let value = parse(&text);
        assert!((value - 5.876640301880485).abs() < 1e-9, "{value}");

        let mut s = Session::new();
        dispatch(
            &mut s,
            &[
                "beziercurve2d",
                "result",
                "3",
                "-2",
                "0",
                "0",
                "-3",
                "2",
                "0",
            ],
        )
        .unwrap();
        dispatch(&mut s, &["insertpole", "result", "2", "1", "6", "1"]).unwrap();
        let text = dispatch(&mut s, &["length", "result"]).unwrap();
        let value = parse(&text);
        assert!((value - 7.18436426637848).abs() < 1e-9, "{value}");
    }

    /// Construction anchors: the plain `beziercurve` (B3) and
    /// `2dbsplinecurve` (A1) lengths, and the 2D val2d spot values of
    /// 2dbeziecurve/B1 at tolerance 1e-6.
    #[test]
    fn construction_anchors() {
        let mut s = Session::new();
        dispatch(
            &mut s,
            &[
                "beziercurve",
                "result",
                "8",
                "0",
                "0",
                "1",
                "0",
                "1",
                "2",
                "-2",
                "1",
                "3",
                "-2",
                "-3",
                "4",
                "4",
                "-3",
                "5",
                "4",
                "5",
                "6",
                "-6",
                "5",
                "7",
                "-6",
                "-4",
                "8",
            ],
        )
        .unwrap();
        let value = parse(&dispatch(&mut s, &["length", "result"]).unwrap());
        assert!((value - 17.264934514807834).abs() < 1e-6, "{value}");

        let mut s = Session::new();
        dispatch(
            &mut s,
            &[
                "bsplinecurve2d",
                "result",
                "3",
                "8",
                "0.",
                "4",
                "0.13",
                "1",
                "0.28",
                "1",
                "0.47",
                "1",
                "0.62",
                "1",
                "0.75",
                "1",
                "0.89",
                "1",
                "1.",
                "4",
                "-19.5",
                "-4.2",
                "1",
                "-18.9",
                "-4.7",
                "1",
                "-17.3",
                "5.0",
                "1",
                "-8.7",
                "10.9",
                "1",
                "-0.018",
                "1.27",
                "1",
                "0.38",
                "-8.0",
                "1",
                "3.4",
                "-16.3",
                "1",
                "11.0",
                "-20.45",
                "1",
                "17.33",
                "-15.42",
                "1",
                "17.7",
                "-15",
                "1",
            ],
        )
        .unwrap();
        // The Simpson caliber on the 8-knot grid sits at ~1e-7 relative of
        // the DRAWEXE GCPnts value; the corpus verdict is 1% relative.
        let value = parse(&dispatch(&mut s, &["length", "result"]).unwrap());
        assert!((value - 61.86438747891773).abs() < 1e-3, "{value}");
    }

    /// The 2dbeziecurve/B1 reference table: the rectangle-ish 8-pole 2D
    /// Bezier evaluated at the 10 Schoenberg parameters (tolerance 1e-6).
    #[test]
    fn two_d_bezier_val2d_reference_points() {
        let mut s = Session::new();
        dispatch(
            &mut s,
            &[
                "beziercurve2d",
                "result",
                "8",
                "0",
                "0",
                "0",
                "1",
                "-2",
                "1",
                "-2",
                "-3",
                "4",
                "-3",
                "4",
                "5",
                "-6",
                "5",
                "-6",
                "-4",
            ],
        )
        .unwrap();
        let c = match s.curve2d("result") {
            Some(Curve2::Spline(c)) => c,
            other => panic!("expected a 2d spline, got {other:?}"),
        };
        // val2d result 0 1 10: the corpus proc's reinit uses the ALREADY
        // incremented counter, so the parameters are u = 0, then 0.2, 0.3,
        // ..., 1.0 — rp_2 matches the Bernstein evaluation at u = 0.2
        // exactly (verified against the reference table).
        let samples = [
            (0.0, (0.0, 0.0), (0.0, 7.0), (-84.0, -42.0)),
            (
                0.2,
                (-0.6502144, 0.2354176),
                (-2.171904, -4.190144),
                (43.03488, -33.23712),
            ),
            (
                0.3,
                (-0.6228576, -0.2656806),
                (2.829456, -4.964204),
                (49.70112, 18.30612),
            ),
            (
                0.4,
                (-0.1324032, -0.5930752),
                (6.418944, -0.899136),
                (16.31616, 58.98816),
            ),
            (0.5, (0.5, -0.359375), (5.25, 5.6875), (-42.0, 65.625)),
            (
                0.6,
                (0.7126272, 0.4906752),
                (-1.967616, 10.636864),
                (-99.64416, 25.01184),
            ),
            (
                0.7,
                (-0.0428064, 1.5503306),
                (-13.540464, 9.077796),
                (-122.94912, -63.45612),
            ),
            (
                0.8,
                (-1.9664896, 1.9469824),
                (-24.105984, -3.182144),
                (-72.60288, -185.16288),
            ),
            (
                0.9,
                (-4.5194112, 0.4905018),
                (-24.188976, -28.003556),
                (93.93216, -307.65084),
            ),
            (1.0, (-6.0, -4.0), (0.0, -63.0), (420.0, -378.0)),
        ];
        for (u, want_p, want_d1, want_d2) in samples {
            let p = c.point(u).unwrap();
            let d1 = c.derivative(u).unwrap();
            let d2 = c.second_derivative(u).unwrap();
            assert!(
                (p.x - want_p.0).abs() < 1e-6 && (p.y - want_p.1).abs() < 1e-6,
                "u={u} {p:?}"
            );
            assert!(
                (d1.x - want_d1.0).abs() < 1e-6 && (d1.y - want_d1.1).abs() < 1e-6,
                "u={u} d1 {d1:?}"
            );
            assert!(
                (d2.x - want_d2.0).abs() < 1e-5 && (d2.y - want_d2.1).abs() < 1e-5,
                "u={u} d2 {d2:?}"
            );
        }
    }

    /// `incdeg` over a multi-segment rational carrier keeps the geometry:
    /// the A5 rational B-spline evaluated before and after agrees, and the
    /// interior knots end at multiplicity new_degree.
    #[test]
    fn incdeg_keeps_the_geometry_on_segments_and_weights() {
        let mut s = Session::new();
        dispatch(
            &mut s,
            &[
                "bsplinecurve",
                "b1",
                "3",
                "5",
                "0",
                "4",
                "1",
                "1",
                "2",
                "1",
                "3",
                "1",
                "4",
                "4",
                "0",
                "0",
                "0",
                "0.8",
                "1",
                "0.5",
                "0",
                "0.6",
                "2",
                "1",
                "0",
                "0.5",
                "2",
                "2",
                "0",
                "1",
                "3",
                "1.5",
                "0",
                "1",
                "4",
                "1.5",
                "0",
                "1",
                "5",
                "2",
                "0",
                "1",
            ],
        )
        .unwrap();
        let before = match s.curve("b1") {
            Some(Curve3::Spline(c)) => c,
            other => panic!("expected a spline, got {other:?}"),
        };
        let mut after = before.clone();
        after.increase_degree(6).unwrap();
        assert_eq!(after.degree(), 6);
        let (knots, mults) = after.knots_mults();
        assert_eq!(mults, vec![7, 6, 6, 6, 7]);
        assert_eq!(knots, vec![0.0, 1.0, 2.0, 3.0, 4.0]);
        for t in [0.0, 0.3, 0.9, 1.0, 1.7, 2.0, 2.4, 3.0, 3.6, 4.0] {
            let a = before.point(t).unwrap();
            let b = after.point(t).unwrap();
            assert!((a - b).norm() < 1e-9, "t={t} {a:?} vs {b:?}");
        }
    }

    fn fmt(v: f64) -> String {
        format!("{v:.17}")
    }
}
