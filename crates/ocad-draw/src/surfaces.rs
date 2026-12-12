//! The surface-carrier DRAW commands of the revsurf slice:
//!
//!   * `revsurf` — GeomliteTest_SurfaceCommands.cxx `algosurface`
//!     L378-L414 (`revsurf name curve x y z dx dy dz` -> Geom_
//!     SurfaceOfRevolution over a gp_Ax1).
//!   * `svalue` — the same file's `value` L1169-L1239: surface evaluation
//!     with the Draw::Set output-variable layout (P at 4..6, DU at 7..9,
//!     DV at 10..12; from 22 arguments on, D2U/D2V/D2UV at 13..21).
//!   * `mkface` — BRepTest_SurfaceCommands.cxx L63-L121: the 3-argument
//!     form builds BRepBuilderAPI_MakeFace(surface, Confusion), the
//!     natural-restriction face; ocad answers a one-face body.

use nalgebra::Point3;

use crate::bodies::t;
use crate::session::Var;
use crate::session::{CarrierSurface, Session};
use ocad_brep::Curve3;
use ocad_brep::{Body, RevolutionSurface, Surface};
use ocad_build::BodyBuilder;
use ocad_topo::FaceUse;

/// `revsurf name curve x y z dx dy dz` (the `algosurface` revolution arm).
pub fn revsurf(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 8 {
        return Err("revsurf: need name, curve and axis point and direction".to_string());
    }
    let Some(curve) = session.carrier3(&args[1]) else {
        return Err(format!("{} is not a curve", args[1]));
    };
    let p = crate::session::triple_at(session, args, 2)?;
    let d = crate::session::triple_at(session, args, 5)?;
    let axis = RevolutionSurface::try_new(
        curve.curve,
        Point3::new(p[0], p[1], p[2]),
        nalgebra::Vector3::new(d[0], d[1], d[2]),
    )
    .map_err(|e| format!("revsurf: {e}"))?;
    session.set_surface(
        &args[0],
        CarrierSurface {
            surface: Surface::Revolution(axis),
            window: None,
        },
    );
    Ok(String::new())
}

/// `svalue name U V [x y z] [dux duy duz] [dvx dvy dvz] [d2u...]` — the
/// surface `value` command (L1169-L1239). The optional trailing point name
/// (argument count mod 3 == 2) stores the point drawable as well.
pub fn svalue(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 4 {
        return Err("svalue: need surface, u and v".to_string());
    }
    let Some(surf) = session.surface(&args[0]) else {
        return Err(format!("{} is not a surface", args[0]));
    };
    let u = crate::session::real(session, &args[1])?;
    let v = crate::session::real(session, &args[2])?;
    // OCCT n counts the command word: a[i] = args[i-1], n = len + 1. The
    // DrawPoint arm strips a[n] (the last argument) before the count arms.
    let mut n = args.len() + 1;
    let draw_point = n % 3 == 2;
    if draw_point {
        n -= 1;
    }
    let evaluation = surface_derivatives(&surf, u, v)?;
    let set = |session: &mut Session, at: usize, value: [f64; 3]| {
        for (k, _) in ["x", "y", "z"].iter().enumerate() {
            // OCCT a[at] is our args[at - 1] (the command word excluded).
            if let Some(name) = args.get(at.wrapping_sub(1) + k) {
                session.set_num(name, value[k]);
            }
        }
    };
    if n >= 22 {
        // D2U at a[13..15], D2V at a[16..18], D2UV at a[19..21] (the D2
        // overload answers DU/DV too, so both arms share the writes
        // below — the OCCT handler sets DU/DV OUTSIDE the D2 branch,
        // L1219-L1223).
        set(session, 13, evaluation.d2u);
        set(session, 16, evaluation.d2v);
        set(session, 19, evaluation.d2uv);
    }
    if n >= 13 {
        set(session, 7, evaluation.du);
        set(session, 10, evaluation.dv);
    }
    if n > 6 {
        set(session, 4, evaluation.p);
    }
    if draw_point {
        // a[n] (post-strip) is the point-name argument.
        if let Some(name) = args.get(n - 1) {
            session.set_point3(
                name,
                Point3::new(evaluation.p[0], evaluation.p[1], evaluation.p[2]),
            );
        }
    }
    Ok(String::new())
}

struct SurfaceDerivatives {
    p: [f64; 3],
    du: [f64; 3],
    dv: [f64; 3],
    d2u: [f64; 3],
    d2v: [f64; 3],
    d2uv: [f64; 3],
}

/// D2 evaluation over the carried kinds. The revolution surface computes
/// the rotation derivatives exactly (Rodrigues); the Geom_
/// SurfaceOfRevolution convention puts u in [0, 2 pi] and v in the basis
/// curve's own parametrization.
fn surface_derivatives(
    surf: &CarrierSurface,
    u: f64,
    v: f64,
) -> Result<SurfaceDerivatives, String> {
    let vec3 = |x: nalgebra::Vector3<f64>| [x.x, x.y, x.z];
    if let Surface::Revolution(s) = &surf.surface {
        // OCCT's revolution surface composes the u rotation with the
        // basis curve evaluation; D2U/D2UV derive from the same axis.
        let p = s
            .point(u, v)
            .map_err(|_| "svalue: evaluation out of domain".to_string())?;
        let du = s
            .u_derivative(u, v)
            .map_err(|_| "svalue: evaluation failed".to_string())?;
        let dv = s
            .v_derivative(u, v)
            .map_err(|_| "svalue: evaluation failed".to_string())?;
        let d2u = s
            .uu_derivative(u, v)
            .map_err(|_| "svalue: evaluation failed".to_string())?;
        let d2v = s
            .vv_derivative(u, v)
            .map_err(|_| "svalue: evaluation failed".to_string())?;
        let d2uv = s
            .uv_derivative(u, v)
            .map_err(|_| "svalue: evaluation failed".to_string())?;
        return Ok(SurfaceDerivatives {
            p: [p.x, p.y, p.z],
            du: vec3(du),
            dv: vec3(dv),
            d2u: vec3(d2u),
            d2v: vec3(d2v),
            d2uv: vec3(d2uv),
        });
    }
    // Analytic kinds evaluate position only for now (the corpus slice
    // does not svalue them); the error text is the DRAW lookup failure.
    let p = surf
        .point(u, v)
        .map_err(|_| "svalue: evaluation out of domain".to_string())?;
    Err(format!(
        "svalue: derivatives of this surface kind are not carried ({:?})",
        p
    ))
}

/// `mkface result surface` (the natural-restriction form; BRepTest_
/// SurfaceCommands.cxx L63-L121). The windowed and wire forms follow with
/// the iso slice.
pub fn mkface(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 2 {
        return Err("mkface: need result and surface names".to_string());
    }
    let Some(surf) = session.surface(&args[1]) else {
        return Err(format!("{} is not a surface", args[1]));
    };
    if args.len() != 2 {
        return Err("mkface: only the natural face form is carried".to_string());
    }
    session.set_shape(&args[0], build_face_body(surf));
    Ok(String::new())
}

/// Builds the one-natural-face body (split out so the natural-face path
/// stays readable next to the OCCT's BRepBuilderAPI_MakeFace arm).
fn build_face_body(surf: CarrierSurface) -> Body {
    let mut builder = BodyBuilder::new();
    let face = builder
        .add_face(surf.surface, true, vec![], &t())
        .expect("a natural face always builds");
    let shell = builder
        .add_shell(
            vec![FaceUse {
                face,
                forward: true,
            }],
            &t(),
        )
        .expect("one face shell");
    builder.add_solid(shell).expect("one shell solid");
    builder.build()
}

/// The analytic-surface constructors (`anasurface`, GeomliteTest_SurfaceCommands.cxx
/// L151-L230): `plane name [x y z [dx dy dz [ux uy uz]]]`. The bare form is
/// the default Ax3 (origin, +Z axis, +X reference).
pub fn plane(session: &mut Session, args: &[String]) -> Result<String, String> {
    // The argument-count ladder of the OCCT handler: fewer than five
    // arguments builds the default frame; each triple refines the last.
    let n = args.len();
    if n > 9 {
        return Err("plane: too many arguments".to_string());
    }
    let origin = if n >= 3 {
        let p = crate::session::triple_at(session, args, 0)?;
        Point3::new(p[0], p[1], p[2])
    } else {
        Point3::new(0.0, 0.0, 0.0)
    };
    let axis = if n >= 6 {
        let d = crate::session::triple_at(session, args, 3)?;
        nalgebra::Vector3::new(d[0], d[1], d[2])
    } else {
        nalgebra::Vector3::new(0.0, 0.0, 1.0)
    };
    let axis_norm = axis.norm();
    if !axis_norm.is_finite() || axis_norm <= 1e-12 {
        return Err("plane: zero direction".to_string());
    }
    let axis = axis.normalize();
    let x_raw = if n >= 9 {
        let d = crate::session::triple_at(session, args, 6)?;
        nalgebra::Vector3::new(d[0], d[1], d[2])
    } else {
        nalgebra::Vector3::new(1.0, 0.0, 0.0)
    };
    // gp_Ax3(P, D, UX): the x direction orthogonalizes against the axis;
    // a degenerate projection falls back to the automatic x direction.
    let x_part = x_raw - axis * x_raw.dot(&axis);
    let x_dir = if x_part.norm() <= 1e-12 {
        ocad_geom::gp_ax2_default_x_dir(axis)
    } else {
        x_part.normalize()
    };
    let y_dir = axis.cross(&x_dir);
    let built =
        ocad_geom::Plane::try_new(origin, x_dir, y_dir).map_err(|e| format!("plane: {e}"))?;
    session.set_surface(
        &args[0],
        CarrierSurface {
            surface: Surface::Plane(built),
            window: None,
        },
    );
    Ok(String::new())
}

/// `incudeg name degree` / `incvdeg name degree` (`incdegree`,
/// GeomliteTest_SurfaceCommands.cxx L1505-L1562): raise the U or V degree
/// of a stored BSpline surface in place.
pub fn incudeg(session: &mut Session, args: &[String]) -> Result<String, String> {
    incdegree(session, args, DegreeDir::U)
}

pub fn incvdeg(session: &mut Session, args: &[String]) -> Result<String, String> {
    incdegree(session, args, DegreeDir::V)
}

enum DegreeDir {
    U,
    V,
}

fn incdegree(session: &mut Session, args: &[String], dir: DegreeDir) -> Result<String, String> {
    if args.len() < 2 {
        return Err("incdegree: need name and degree".to_string());
    }
    let target = real_usize(session, &args[1])?;
    let key = session.resolve_name(&args[0]);
    let Some(Var::Surface(carrier)) = session.vars.get(&key) else {
        return Err(format!("{} is not a surface", args[0]));
    };
    let Surface::Spline(s) = &carrier.surface else {
        return Err(format!("{} is not a bspline surface", args[0]));
    };
    let (current, other) = match dir {
        DegreeDir::U => (s.degree_u(), s.degree_v()),
        DegreeDir::V => (s.degree_v(), s.degree_u()),
    };
    if current > target {
        // L1540-1545: the degree may only rise.
        return Err(format!("The Degree must be greater than {current}\n"));
    }
    let mut s = s.clone();
    let _ = other;
    match dir {
        DegreeDir::U => s.increase_degree_u(target).map_err(|e| format!("{e}"))?,
        DegreeDir::V => s.increase_degree_v(target).map_err(|e| format!("{e}"))?,
    }
    session.set_surface(
        &args[0],
        CarrierSurface {
            surface: Surface::Spline(s),
            window: carrier.window,
        },
    );
    Ok(String::new())
}

fn real_usize(session: &mut Session, text: &str) -> Result<usize, String> {
    let v = crate::session::real(session, text)?;
    if !(v.is_finite()) || v < 1.0 {
        return Err("degree must be a positive integer".to_string());
    }
    Ok(v as usize)
}

/// `movep name row col dx dy dz` (`movepole`, L1298-L1345): displace the
/// pole at the 1-based (row = U, col = V) grid slot by the delta.
pub fn movep(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 6 {
        return Err("movep: need name, row, col and the delta".to_string());
    }
    let row = real_usize(session, &args[1])?;
    let col = real_usize(session, &args[2])?;
    let mut dx = [0.0f64; 3];
    for (k, slot) in dx.iter_mut().enumerate() {
        *slot = crate::session::real(session, &args[3 + k])?;
    }
    let key = session.resolve_name(&args[0]);
    let Some(Var::Surface(carrier)) = session.vars.get(&key) else {
        return Err(format!("{} is not a surface", args[0]));
    };
    let Surface::Spline(s) = &carrier.surface else {
        return Err(format!("{} is not a bspline surface", args[0]));
    };
    // L1319-1324: the pole indices are validated against the grid first.
    if row > s.n_u() || col > s.n_v() {
        return Err("movep: pole index out of range".to_string());
    }
    let mut s = s.clone();
    s.move_pole(row, col, nalgebra::Vector3::new(dx[0], dx[1], dx[2]))
        .map_err(|e| format!("{e}"))?;
    session.set_surface(
        &args[0],
        CarrierSurface {
            surface: Surface::Spline(s),
            window: carrier.window,
        },
    );
    Ok(String::new())
}

/// `nbiso name [names...] nuiso nviso` (DrawTrSurf.cxx L227-L252): the
/// display iso counts of the surface drawables — pure viewer state, so
/// the ocad runtime accepts and forgets.
pub fn nbiso(_session: &mut Session, _args: &[String]) -> Result<String, String> {
    Ok(String::new())
}

/// `uiso name surface u` / `viso name surface v` (`iso`, L1137-L1167):
/// extract the iso curve at the parameter and store it under the name.
pub fn uiso(session: &mut Session, args: &[String]) -> Result<String, String> {
    iso(session, args, IsoDir::U)
}

pub fn viso(session: &mut Session, args: &[String]) -> Result<String, String> {
    iso(session, args, IsoDir::V)
}

enum IsoDir {
    U,
    V,
}

fn iso(session: &mut Session, args: &[String], dir: IsoDir) -> Result<String, String> {
    if args.len() < 3 {
        return Err("iso: need curve name, surface name and parameter".to_string());
    }
    let Some(surf) = session.surface(&args[1]) else {
        // L1153-1161: a null surface drawable answers 0 with no output.
        return Ok(String::new());
    };
    let par = crate::session::real(session, &args[2])?;
    let curve = match &surf.surface {
        Surface::Spline(s) => {
            // The exact pole collapse (Geom_BSplineSurface::UIso/VIso).
            let built = match dir {
                IsoDir::U => s.iso_curve_u(par),
                IsoDir::V => s.iso_curve_v(par),
            };
            Curve3::Spline(built.map_err(|e| format!("iso: {e}"))?)
        }
        Surface::Offset(o) => {
            // Geom_OffsetSurface::UIso/VIso approximates (AdvApprox over
            // the basis domain, L657-L690): the same divergence as the
            // project pcurve — exact sample positions plus the NURBS Book
            // A9.1 interpolation (docs/tech-selection.md 15).
            let domain = o.domain().map_err(|e| format!("iso: {e}"))?;
            let (t0, t1) = match dir {
                IsoDir::U => domain.0,
                IsoDir::V => domain.1,
            };
            if !(t0..=t1).contains(&par) {
                return Err("iso: parameter outside the surface domain".to_string());
            }
            const SAMPLES: usize = 513;
            let mut points = Vec::with_capacity(SAMPLES);
            for k in 0..SAMPLES {
                let t = t0 + (t1 - t0) * (k as f64 / (SAMPLES - 1) as f64);
                let p = match dir {
                    IsoDir::U => o.point(par, t),
                    IsoDir::V => o.point(t, par),
                }
                .map_err(|e| format!("iso: {e}"))?;
                points.push(nalgebra::Vector4::new(p.x, p.y, p.z, 1.0));
            }
            let spline = ocad_geom::interpolate::interpolate_curve(&points, (t0, t1))
                .map_err(|e| format!("iso: {e}"))?;
            Curve3::Spline(spline)
        }
        Surface::Plane(p) => {
            // Geom_Plane::UIso/VIso: the iso is the straight line through
            // the anchored offset along the varying direction.
            let origin = match dir {
                IsoDir::U => p.origin() + p.v_dir() * par,
                IsoDir::V => p.origin() + p.u_dir() * par,
            };
            let direction = match dir {
                IsoDir::U => p.u_dir(),
                IsoDir::V => p.v_dir(),
            };
            Curve3::Line(
                ocad_geom::Line3::try_new(origin, direction).map_err(|e| format!("iso: {e}"))?,
            )
        }
        _ => {
            return Err("iso: this surface kind is not carried yet".to_string());
        }
    };
    session.set_curve(&args[0], curve);
    Ok(String::new())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use ocad_brep::Curve3;
    use ocad_geom::BSplineCurve;

    /// A revolution over the corpus base_revol curve (revsurf/A1's own
    /// construction) evaluates its first svalue row exactly as the
    /// DRAWEXE dump: at (0, 1) the basis endpoint sits ON the axis, so DU
    /// degenerates to zero while DV carries the basis tangent.
    #[test]
    fn svalue_at_the_axis_point_matches_the_drawexe_dump() {
        let basis = Curve3::Spline(
            BSplineCurve::try_new(
                5,
                vec![-1., -1., -1., -1., -1., -1., 1., 1., 1., 1., 1., 1.],
                [
                    [-1.0, 0.0, 0.0],
                    [-0.6, 0.0, 0.56],
                    [-0.0894736842105263, 0.0, -0.5],
                    [0.473684210526316, 0.0, -0.305263157894737],
                    [0.752631578947368, 0.0, -0.173684210526316],
                    [1.0, 0.0, 0.0],
                ]
                .iter()
                .map(|p| nalgebra::Vector4::new(p[0], p[1], p[2], 1.0))
                .collect(),
            )
            .unwrap(),
        );
        let mut s = Session::new();
        s.set_curve("base_revol", basis);
        revsurf(
            &mut s,
            &[
                "revolution1".into(),
                "base_revol".into(),
                "1".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
            ],
        )
        .unwrap();
        svalue(
            &mut s,
            &[
                "revolution1".into(),
                "0.0".into(),
                "1.0".into(),
                "x".into(),
                "y".into(),
                "z".into(),
                "dux".into(),
                "duy".into(),
                "duz".into(),
                "dvx".into(),
                "dvy".into(),
                "dvz".into(),
            ],
        )
        .unwrap();
        let close = |a: f64, b: f64| (a - b).abs() < 1e-9 || (a - b).abs() < b.abs() * 1e-6;
        assert!(close(s.num("x").unwrap(), 1.0), "x {:?}", s.num("x"));
        assert!(close(s.num("y").unwrap(), 0.0), "y {:?}", s.num("y"));
        assert!(close(s.num("dux").unwrap(), 0.0), "dux {:?}", s.num("dux"));
        assert!(close(s.num("duy").unwrap(), 0.0), "duy {:?}", s.num("duy"));
        // DV = the basis tangent at v=1, rotated by u=0: (0.618, 0, 0.434).
        assert!(
            close(s.num("dvx").unwrap(), 0.61842105263158),
            "dvx {:?}",
            s.num("dvx")
        );
        assert!(
            close(s.num("dvz").unwrap(), 0.434210526315787),
            "dvz {:?}",
            s.num("dvz")
        );
    }

    /// The revsurf/A1 body: mkface then checkprops -s reproduces the
    /// DRAWEXE mass 13.8136 through the natural-bounds gauss area.
    #[test]
    fn mkface_area_matches_the_drawexe_mass() {
        let basis = Curve3::Spline(
            BSplineCurve::try_new(
                5,
                vec![-1., -1., -1., -1., -1., -1., 1., 1., 1., 1., 1., 1.],
                [
                    [-1.0, 0.0, 0.0],
                    [-0.6, 0.0, 0.56],
                    [-0.0894736842105263, 0.0, -0.5],
                    [0.473684210526316, 0.0, -0.305263157894737],
                    [0.752631578947368, 0.0, -0.173684210526316],
                    [1.0, 0.0, 0.0],
                ]
                .iter()
                .map(|p| nalgebra::Vector4::new(p[0], p[1], p[2], 1.0))
                .collect(),
            )
            .unwrap(),
        );
        let mut s = Session::new();
        s.set_curve("base_revol", basis);
        revsurf(
            &mut s,
            &[
                "revolution1".into(),
                "base_revol".into(),
                "1".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
            ],
        )
        .unwrap();
        mkface(&mut s, &["result".into(), "revolution1".into()]).unwrap();
        let mass = crate::props::sprops(&mut s, &["result".into()]).unwrap();
        let value = mass
            .split("Mass : ")
            .nth(1)
            .and_then(|rest| rest.split_whitespace().next())
            .and_then(|text| text.parse::<f64>().ok())
            .expect("the Mass line parses");
        assert!((value - 13.8136).abs() < 13.8136 * 0.01, "mass {value}");
    }
}
