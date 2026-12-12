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
use crate::session::{CarrierSurface, Session};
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
