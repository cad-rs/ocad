//! The surface-carrier DRAW commands of the revsurf slice:
//!
//!   * `revsurf` — the reference surface command `algosurface`
//!     (`revsurf name curve x y z dx dy dz` -> a surface of revolution
//!     over a placed axis).
//!   * `svalue` — the reference surface `value` command: surface evaluation
//!     with the Draw::Set output-variable layout (P at 4..6, DU at 7..9,
//!     DV at 10..12; from 22 arguments on, D2U/D2V/D2UV at 13..21).
//!   * `mkface` — the reference surface command: the 3-argument
//!     form builds the natural-restriction face at the confusion
//!     tolerance; ocad answers a one-face body.

use nalgebra::{Point3, Vector4};

use crate::bodies::t;
use crate::session::Var;
use crate::session::{CarrierSurface, Session};
use ocad_brep::Curve3;
use ocad_brep::{Body, RevolutionSurface, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::BSplineSurface;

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
            face_window: false,
        },
    );
    Ok(String::new())
}

/// `svalue name U V [x y z] [dux duy duz] [dvx dvy dvz] [d2u...]` — the
/// surface `value` command. The optional trailing point name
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
        // below — the OCCT handler sets DU/DV OUTSIDE the D2 branch).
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
/// the rotation derivatives exactly (Rodrigues); the reference's
/// surface-of-revolution convention puts u in [0, 2 pi] and v in the
/// basis curve's own parametrization.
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
    // The sphere and the torus carry closed-form derivatives (their
    // parametrizations are elementary).
    match &surf.surface {
        Surface::Sphere(s) => {
            let (x, y, z) = (s.x_dir(), s.y_dir(), s.z_dir());
            let ring = x * u.cos() + y * u.sin();
            let ring_t = -x * u.sin() + y * u.cos();
            let r = s.radius();
            let p = s.center() + ring * (r * v.cos()) + z * (r * v.sin());
            let du = ring_t * (r * v.cos());
            let dv = -ring * (r * v.sin()) + z * (r * v.cos());
            let d2u = -ring * (r * v.cos());
            let d2v = -ring * (r * v.cos()) - z * (r * v.sin());
            let d2uv = -ring_t * (r * v.sin());
            return Ok(SurfaceDerivatives {
                p: [p.x, p.y, p.z],
                du: vec3(du),
                dv: vec3(dv),
                d2u: vec3(d2u),
                d2v: vec3(d2v),
                d2uv: vec3(d2uv),
            });
        }
        Surface::Torus(s) => {
            let (x, y, z) = (s.x_dir(), s.y_dir(), s.z_dir());
            let ring = x * u.cos() + y * u.sin();
            let ring_t = -x * u.sin() + y * u.cos();
            let (big, small) = (s.major_radius(), s.minor_radius());
            let p = s.center() + ring * (big + small * v.cos()) + z * (small * v.sin());
            let du = ring_t * (big + small * v.cos());
            let dv = -ring * (small * v.sin()) + z * (small * v.cos());
            let d2u = -ring * (big + small * v.cos());
            let d2v = -ring * (small * v.cos()) - z * (small * v.sin());
            let d2uv = -ring_t * (small * v.sin());
            return Ok(SurfaceDerivatives {
                p: [p.x, p.y, p.z],
                du: vec3(du),
                dv: vec3(dv),
                d2u: vec3(d2u),
                d2v: vec3(d2v),
                d2uv: vec3(d2uv),
            });
        }
        _ => {}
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

/// `mkface result surface` (the natural-restriction form). The windowed and
/// wire forms follow with
/// the iso slice.
pub fn mkface(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 2 {
        return Err("mkface: need result and surface names".to_string());
    }
    let Some(surf) = session.surface(&args[1]) else {
        return Err(format!("{} is not a surface", args[1]));
    };
    let body = match args.len() {
        2 => build_face_body(surf),
        3 | 4 => {
            let Some(wire) = session.shape(&args[2]) else {
                return Err(format!("{} is not a shape", args[2]));
            };
            if wire.topo().len_faces() != 0 || wire.topo().len_edges() == 0 {
                return Err("mkface: wire form needs an edge-only wire".to_string());
            }
            let loop_ = crate::topology::sew_loop(&wire)?;
            let mut loop_ = loop_;
            if let Surface::Plane(plane) = &surf.surface {
                let area = crate::topology::loop_area_vector(&wire, &loop_);
                if area.dot(&plane.normal()) < 0.0 {
                    loop_.uses.reverse();
                    for use_ in &mut loop_.uses {
                        use_.sense = use_.sense.flipped();
                    }
                }
            }
            let mut builder = BodyBuilder::new();
            crate::topology::copy_vertices_and_edges(&mut builder, &wire)?;
            builder
                .add_face(surf.surface, true, vec![loop_], &t())
                .map_err(|e| format!("mkface: {e}"))?;
            builder.build()
        }
        6 => {
            let u1 = crate::session::real(session, &args[2])?;
            let u2 = crate::session::real(session, &args[3])?;
            let v1 = crate::session::real(session, &args[4])?;
            let v2 = crate::session::real(session, &args[5])?;
            let (u_lo, u_hi) = if u1 <= u2 { (u1, u2) } else { (u2, u1) };
            let (v_lo, v_hi) = if v1 <= v2 { (v1, v2) } else { (v2, v1) };
            if let Surface::Cylinder(cyl) = &surf.surface {
                let body = build_cylinder_window(cyl, u_lo, u_hi, v_lo, v_hi)?;
                session.set_shape(&args[0], body);
                return Ok(String::new());
            }
            let Surface::Plane(plane) = &surf.surface else {
                return Err(
                    "mkface: the windowed form is carried for planes and cylinders".to_string(),
                );
            };
            let corners = [
                plane.point(u_lo, v_lo),
                plane.point(u_hi, v_lo),
                plane.point(u_hi, v_hi),
                plane.point(u_lo, v_hi),
            ];
            let mut builder = BodyBuilder::new();
            let verts: Vec<_> = corners.iter().map(|&p| builder.add_vertex(p)).collect();
            let mut uses = Vec::with_capacity(4);
            for k in 0..4 {
                let p0 = corners[k];
                let p1 = corners[(k + 1) % 4];
                let dir = p1 - p0;
                let len = dir.norm();
                if len <= 1.0e-12 {
                    continue;
                }
                let line =
                    ocad_geom::Line3::try_new(p0, dir / len).map_err(|e| format!("mkface: {e}"))?;
                let edge = builder
                    .add_edge_unchecked(
                        Curve3::Line(line),
                        (0.0, len),
                        verts[k],
                        verts[(k + 1) % 4],
                        t().linear,
                    )
                    .map_err(|e| format!("mkface: {e}"))?;
                uses.push(ocad_topo::EdgeUse {
                    edge,
                    sense: ocad_topo::Sense::Forward,
                });
            }
            builder
                .add_face(surf.surface, true, vec![ocad_topo::Loop { uses }], &t())
                .map_err(|e| format!("mkface: {e}"))?;
            builder.build()
        }
        _ => return Err("mkface: wrong argument count".to_string()),
    };
    session.set_shape(&args[0], body);
    Ok(String::new())
}

/// Builds a rectangular parameter-window face on a cylinder (the
/// reference `BRepBuilderAPI_MakeFace(surface, u1, u2, v1, v2)` face): the
/// boundary edges follow the surface's own frame, and a full-turn u span
/// closes into the two rim circles plus the seam ruling shared by the two
/// seam uses of the loop.
fn build_cylinder_window(
    cyl: &ocad_geom::Cylinder,
    u_lo: f64,
    u_hi: f64,
    v_lo: f64,
    v_hi: f64,
) -> Result<Body, String> {
    let t = t();
    let axis = cyl.axis();
    let mut builder = BodyBuilder::new();
    let full_turn = (u_hi - u_lo - std::f64::consts::TAU).abs() <= 1.0e-7;
    if full_turn {
        let bottom_center = cyl.origin() + axis * v_lo;
        let top_center = cyl.origin() + axis * v_hi;
        let bottom_circle =
            ocad_geom::Circle3::try_new(bottom_center, cyl.x_dir(), cyl.y_dir(), cyl.radius())
                .map_err(|e| format!("mkface: {e}"))?;
        let top_circle =
            ocad_geom::Circle3::try_new(top_center, cyl.x_dir(), cyl.y_dir(), cyl.radius())
                .map_err(|e| format!("mkface: {e}"))?;
        let p_bottom = bottom_circle.point(u_lo);
        let p_top = top_circle.point(u_lo);
        let v0 = builder.add_vertex(p_bottom);
        let v1 = builder.add_vertex(p_top);
        let bottom_edge = builder
            .add_edge_unchecked(
                Curve3::Circle(bottom_circle),
                (u_lo, u_hi),
                v0,
                v0,
                t.linear,
            )
            .map_err(|e| format!("mkface: {e}"))?;
        let top_edge = builder
            .add_edge_unchecked(Curve3::Circle(top_circle), (u_lo, u_hi), v1, v1, t.linear)
            .map_err(|e| format!("mkface: {e}"))?;
        let seam_line =
            ocad_geom::Line3::try_new(p_bottom, axis).map_err(|e| format!("mkface: {e}"))?;
        let seam_edge = builder
            .add_edge_unchecked(
                Curve3::Line(seam_line),
                (0.0, v_hi - v_lo),
                v0,
                v1,
                t.linear,
            )
            .map_err(|e| format!("mkface: {e}"))?;
        let uses = vec![
            ocad_topo::EdgeUse {
                edge: bottom_edge,
                sense: ocad_topo::Sense::Forward,
            },
            ocad_topo::EdgeUse {
                edge: seam_edge,
                sense: ocad_topo::Sense::Forward,
            },
            ocad_topo::EdgeUse {
                edge: top_edge,
                sense: ocad_topo::Sense::Reversed,
            },
            ocad_topo::EdgeUse {
                edge: seam_edge,
                sense: ocad_topo::Sense::Reversed,
            },
        ];
        builder
            .add_face(
                surf_surface_cylinder(cyl),
                true,
                vec![ocad_topo::Loop { uses }],
                &t,
            )
            .map_err(|e| format!("mkface: {e}"))?;
        return Ok(builder.build());
    }
    let point = |u: f64, v: f64| {
        cyl.origin()
            + axis * v
            + cyl.radius()
                * (ocad_math::deterministic::cos(u) * cyl.x_dir()
                    + ocad_math::deterministic::sin(u) * cyl.y_dir())
    };
    let a = point(u_lo, v_lo);
    let b = point(u_hi, v_lo);
    let c = point(u_hi, v_hi);
    let d = point(u_lo, v_hi);
    let va = builder.add_vertex(a);
    let vb = builder.add_vertex(b);
    let vc = builder.add_vertex(c);
    let vd = builder.add_vertex(d);
    let bottom = ocad_geom::Circle3::try_new(
        cyl.origin() + axis * v_lo,
        cyl.x_dir(),
        cyl.y_dir(),
        cyl.radius(),
    )
    .map_err(|e| format!("mkface: {e}"))?;
    let top = ocad_geom::Circle3::try_new(
        cyl.origin() + axis * v_hi,
        cyl.x_dir(),
        cyl.y_dir(),
        cyl.radius(),
    )
    .map_err(|e| format!("mkface: {e}"))?;
    let bottom_edge = builder
        .add_edge_unchecked(Curve3::Circle(bottom), (u_lo, u_hi), va, vb, t.linear)
        .map_err(|e| format!("mkface: {e}"))?;
    let top_edge = builder
        .add_edge_unchecked(Curve3::Circle(top), (u_lo, u_hi), vd, vc, t.linear)
        .map_err(|e| format!("mkface: {e}"))?;
    let right_line = ocad_geom::Line3::try_new(b, axis).map_err(|e| format!("mkface: {e}"))?;
    let right_edge = builder
        .add_edge_unchecked(
            Curve3::Line(right_line),
            (0.0, v_hi - v_lo),
            vb,
            vc,
            t.linear,
        )
        .map_err(|e| format!("mkface: {e}"))?;
    let left_line = ocad_geom::Line3::try_new(d, -axis).map_err(|e| format!("mkface: {e}"))?;
    let left_edge = builder
        .add_edge_unchecked(
            Curve3::Line(left_line),
            (0.0, v_hi - v_lo),
            vd,
            va,
            t.linear,
        )
        .map_err(|e| format!("mkface: {e}"))?;
    let uses = vec![
        ocad_topo::EdgeUse {
            edge: bottom_edge,
            sense: ocad_topo::Sense::Forward,
        },
        ocad_topo::EdgeUse {
            edge: right_edge,
            sense: ocad_topo::Sense::Forward,
        },
        ocad_topo::EdgeUse {
            edge: top_edge,
            sense: ocad_topo::Sense::Reversed,
        },
        ocad_topo::EdgeUse {
            edge: left_edge,
            sense: ocad_topo::Sense::Forward,
        },
    ];
    builder
        .add_face(
            surf_surface_cylinder(cyl),
            true,
            vec![ocad_topo::Loop { uses }],
            &t,
        )
        .map_err(|e| format!("mkface: {e}"))?;
    Ok(builder.build())
}

fn surf_surface_cylinder(cyl: &ocad_geom::Cylinder) -> Surface {
    Surface::Cylinder(cyl.clone())
}

/// The one-natural-face body (the OCCT natural-face builder arm): a
/// face-only body carrying any trim window from the source carrier.
fn build_face_body(surf: CarrierSurface) -> Body {
    let window = surf.window;
    let mut builder = BodyBuilder::new();
    let face = builder
        .add_face(surf.surface, true, vec![], &t())
        .expect("a natural face always builds");
    let mut body = builder.build();
    let _ = body.set_face_window(face, window);
    body
}

/// The analytic-surface constructors (`anasurface`):
/// `plane name [x y z [dx dy dz [ux uy uz]]]`. The bare form is
/// the default Ax3 (origin, +Z axis, +X reference). `args[0]` is the
/// stored name (the `Arg` binding), so the reference's count ladder
/// (`<5/<8/<11/<14` over arguments including the command word) maps to
/// `<4/<7/<10/<13` here; each branch reads whole triples only.
pub fn plane(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len();
    let default_origin = [0.0, 0.0, 0.0];
    let default_axis = [0.0, 0.0, 1.0];
    let default_x = [1.0, 0.0, 0.0];
    let (origin, axis, x_raw, explicit_x) = if n < 4 {
        // The reference ignores partial coordinates on the bare form.
        (default_origin, default_axis, default_x, false)
    } else if n < 7 {
        (
            crate::session::triple_at(session, args, 1)?,
            default_axis,
            default_x,
            false,
        )
    } else if n < 10 {
        (
            crate::session::triple_at(session, args, 1)?,
            crate::session::triple_at(session, args, 4)?,
            default_x,
            false,
        )
    } else if n < 13 {
        (
            crate::session::triple_at(session, args, 1)?,
            crate::session::triple_at(session, args, 4)?,
            crate::session::triple_at(session, args, 7)?,
            true,
        )
    } else {
        return Err("Syntax error".to_string());
    };
    let origin = Point3::new(origin[0], origin[1], origin[2]);
    let axis = nalgebra::Vector3::new(axis[0], axis[1], axis[2]);
    let axis_norm = axis.norm();
    if !axis_norm.is_finite() || axis_norm <= 1e-12 {
        return Err("plane: zero direction".to_string());
    }
    let axis = axis.normalize();
    let x_raw = nalgebra::Vector3::new(x_raw[0], x_raw[1], x_raw[2]);
    // The placed frame (P, D, UX): an explicit x direction orthogonalizes
    // against the axis; without one the reference's automatic in-plane
    // reference direction applies.
    let x_part = x_raw - axis * x_raw.dot(&axis);
    let x_dir = if !explicit_x || x_part.norm() <= 1e-12 {
        ocad_geom::default_plane_x_dir(axis)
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
            face_window: false,
        },
    );
    Ok(String::new())
}

/// QA command `OCC20766 plane A B C D`: stores the plane `A x + B y + C z + D = 0`
/// (the reference QA command's plane-equation constructor).
pub fn occ20766_plane(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 5 {
        return Err("Usage : OCC20766 plane a b c d\n".to_string());
    }
    let a = crate::session::real(session, &args[1])?;
    let b = crate::session::real(session, &args[2])?;
    let c = crate::session::real(session, &args[3])?;
    let d = crate::session::real(session, &args[4])?;
    let normal = nalgebra::Vector3::new(a, b, c);
    let norm2 = normal.norm_squared();
    if !norm2.is_finite() || norm2 <= 1.0e-24 {
        return Err("OCC20766: degenerate plane coefficients".to_string());
    }
    let n = normal / norm2.sqrt();
    let origin = -normal * (d / norm2);
    let x_dir = ocad_geom::default_plane_x_dir(n);
    let y_dir = n.cross(&x_dir);
    let plane = ocad_geom::Plane::try_new(origin.into(), x_dir, y_dir)
        .map_err(|e| format!("OCC20766 plane: {e}"))?;
    session.set_surface(
        &args[0],
        CarrierSurface {
            surface: Surface::Plane(plane),
            window: None,
            face_window: false,
        },
    );
    Ok(String::new())
}

/// The analytic-surface constructor family (`cylinder`, `sphere`,
/// `cone`, `torus`): the reference registers the bare names on its one
/// `anasurface` handler — the `plane` frame ladder decides where the
/// parameters start, then the kind reads one radius (cylinder, sphere),
/// an angle in degrees plus a radius (cone), or two radii (torus).
/// The reference's primitive library owns only the `p`-prefixed solid
/// forms.
#[derive(Clone, Copy, PartialEq)]
enum AnaKind {
    Cylinder,
    Sphere,
    Cone,
    Torus,
}

pub fn cylinder(session: &mut Session, args: &[String]) -> Result<String, String> {
    anasurface(session, args, AnaKind::Cylinder)
}

pub fn sphere(session: &mut Session, args: &[String]) -> Result<String, String> {
    anasurface(session, args, AnaKind::Sphere)
}

pub fn cone(session: &mut Session, args: &[String]) -> Result<String, String> {
    anasurface(session, args, AnaKind::Cone)
}

pub fn torus(session: &mut Session, args: &[String]) -> Result<String, String> {
    anasurface(session, args, AnaKind::Torus)
}

fn anasurface(session: &mut Session, args: &[String], kind: AnaKind) -> Result<String, String> {
    let n = args.len();
    let default_axis = [0.0, 0.0, 1.0];
    let default_x = [1.0, 0.0, 0.0];
    let (origin, axis, x_raw, slot, explicit_x) = if n < 4 {
        ([0.0, 0.0, 0.0], default_axis, default_x, 1usize, false)
    } else if n < 7 {
        (
            crate::session::triple_at(session, args, 1)?,
            default_axis,
            default_x,
            4,
            false,
        )
    } else if n < 10 {
        (
            crate::session::triple_at(session, args, 1)?,
            crate::session::triple_at(session, args, 4)?,
            default_x,
            7,
            false,
        )
    } else if n < 13 {
        (
            crate::session::triple_at(session, args, 1)?,
            crate::session::triple_at(session, args, 4)?,
            crate::session::triple_at(session, args, 7)?,
            10,
            true,
        )
    } else {
        return Err("Syntax error".to_string());
    };
    let origin = Point3::new(origin[0], origin[1], origin[2]);
    let axis = nalgebra::Vector3::new(axis[0], axis[1], axis[2]);
    let axis_norm = axis.norm();
    if !axis_norm.is_finite() || axis_norm <= 1e-12 {
        return Err("anasurface: zero direction".to_string());
    }
    let axis = axis.normalize();
    let x_raw = nalgebra::Vector3::new(x_raw[0], x_raw[1], x_raw[2]);
    let x_part = x_raw - axis * x_raw.dot(&axis);
    let x_dir = if !explicit_x || x_part.norm() <= 1e-12 {
        ocad_geom::default_plane_x_dir(axis)
    } else {
        x_part.normalize()
    };
    let y_dir = axis.cross(&x_dir);
    let second = matches!(kind, AnaKind::Cone | AnaKind::Torus);
    if slot >= n || (second && slot + 1 >= n) {
        return Err("Syntax error".to_string());
    }
    let p1 = crate::session::real(session, &args[slot])?;
    let p2 = if second {
        Some(crate::session::real(session, &args[slot + 1])?)
    } else {
        None
    };
    let surface = match kind {
        AnaKind::Cylinder => {
            let c = ocad_geom::Cylinder::try_new(origin, axis, x_dir, y_dir, p1)
                .map_err(|e| format!("cylinder: {e}"))?;
            Surface::Cylinder(c)
        }
        AnaKind::Sphere => {
            let c = ocad_geom::Sphere::try_new(origin, x_dir, y_dir, axis, p1)
                .map_err(|e| format!("sphere: {e}"))?;
            Surface::Sphere(c)
        }
        AnaKind::Cone => {
            // The angle argument is degrees; the frame location sits on
            // the reference ring of radius `p2`, so the apex is one
            // `p2 / tan` step down the axis.
            let ang = p1 * std::f64::consts::PI / 180.0;
            let radius = p2.unwrap_or(0.0);
            let v_zero = radius / ang.tan();
            let apex = origin - axis * v_zero;
            let c = ocad_geom::Cone::try_new(apex, axis, x_dir, y_dir, ang)
                .map_err(|e| format!("cone: {e}"))?
                .with_v_zero(v_zero);
            Surface::Cone(c)
        }
        AnaKind::Torus => {
            let c = ocad_geom::Torus::try_new(origin, x_dir, y_dir, axis, p1, p2.unwrap_or(0.0))
                .map_err(|e| format!("torus: {e}"))?;
            Surface::Torus(c)
        }
    };
    session.set_surface(
        &args[0],
        CarrierSurface {
            surface,
            window: None,
            face_window: false,
        },
    );
    Ok(String::new())
}

/// `incudeg name degree` / `incvdeg name degree` (`incdegree`):
/// raise the U or V degree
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
        // The degree may only rise.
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
            face_window: carrier.face_window,
        },
    );
    Ok(String::new())
}

fn real_usize(session: &mut Session, text: &str) -> Result<usize, String> {
    let v = crate::session::int_arg(session, text)?;
    if v < 1 {
        return Err("degree must be a positive integer".to_string());
    }
    Ok(v as usize)
}

/// `movep name row col dx dy dz` (`movepole`): displace the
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
    // The pole indices are validated against the grid first.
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
            face_window: carrier.face_window,
        },
    );
    Ok(String::new())
}

/// `nbiso name [names...] nuiso nviso`: the
/// display iso counts of the surface drawables — pure viewer state, so
/// the ocad runtime accepts and forgets.
pub fn nbiso(_session: &mut Session, _args: &[String]) -> Result<String, String> {
    Ok(String::new())
}

/// `uiso name surface u` / `viso name surface v` (`iso`):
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
        // A null surface drawable answers 0 with no output.
        return Ok(String::new());
    };
    let par = crate::session::real(session, &args[2])?;
    let curve = match &surf.surface {
        Surface::Spline(s) => {
            // The exact pole collapse (the reference's u/v iso).
            let built = match dir {
                IsoDir::U => s.iso_curve_u(par),
                IsoDir::V => s.iso_curve_v(par),
            };
            Curve3::Spline(built.map_err(|e| format!("iso: {e}"))?)
        }
        Surface::Offset(o) => {
            // The reference's offset-surface iso approximates (its approximator over
            // the basis domain): the same divergence as the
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
            let spline = crate::project::interpolate_samples((t0, t1), |t| {
                let p = match dir {
                    IsoDir::U => o.point(par, t),
                    IsoDir::V => o.point(t, par),
                }
                .map_err(|e| format!("iso: {e}"))?;
                Ok(nalgebra::Vector4::new(p.x, p.y, p.z, 1.0))
            })?;
            Curve3::Spline(spline)
        }
        Surface::Plane(p) => {
            // A plane's iso is the straight line through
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
        Surface::Cylinder(c) => match dir {
            IsoDir::U => {
                let radial = ocad_math::deterministic::cos(par) * c.x_dir()
                    + ocad_math::deterministic::sin(par) * c.y_dir();
                let origin = c.origin() + radial * c.radius();
                Curve3::Line(
                    ocad_geom::Line3::try_new(origin, c.axis())
                        .map_err(|e| format!("iso: {e}"))?,
                )
            }
            IsoDir::V => {
                let center = c.origin() + c.axis() * par;
                let circle =
                    ocad_geom::Circle3::try_new(center, c.x_dir(), c.y_dir(), c.radius())
                        .map_err(|e| format!("iso: {e}"))?;
                Curve3::Circle(circle)
            }
        },
        _ => {
            return Err("iso: this surface kind is not carried yet".to_string());
        }
    };
    session.set_curve(&args[0], curve);
    Ok(String::new())
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum PoleSurfaceKind {
    Bezier,
    BSpline,
    UPeriodicBSpline,
    VPeriodicBSpline,
    UVPeriodicBSpline,
}

fn pole_surface(
    session: &mut Session,
    args: &[String],
    kind: PoleSurfaceKind,
) -> Result<String, String> {
    if args.len() < 3 {
        return Err("Syntax error".to_string());
    }
    let name = args[0].clone();
    if kind == PoleSurfaceKind::Bezier {
        let nup = crate::session::real(session, &args[1])? as i32;
        let nvp = crate::session::real(session, &args[2])? as i32;
        if nup <= 0 || nvp <= 0 {
            return Err("Syntax error".to_string());
        }
        let (nup, nvp) = (nup as usize, nvp as usize);
        let per_pole = (args.len().saturating_sub(3)) / (nup * nvp);
        if !(3..=4).contains(&per_pole) {
            return Err("Syntax error".to_string());
        }
        let has_weight = per_pole == 4;
        if args.len() < 3 + nup * nvp * per_pole {
            return Err("Syntax error".to_string());
        }
        let mut controls = Vec::with_capacity(nup * nvp);
        let mut k = 3usize;
        for _j in 0..nvp {
            for _i in 0..nup {
                let x = crate::session::real(session, &args[k])?;
                let y = crate::session::real(session, &args[k + 1])?;
                let z = crate::session::real(session, &args[k + 2])?;
                k += 3;
                let w = if has_weight {
                    let value = crate::session::real(session, &args[k])?;
                    k += 1;
                    value
                } else {
                    1.0
                };
                controls.push(Vector4::new(x, y, z, w));
            }
        }
        let degree_u = nup - 1;
        let degree_v = nvp - 1;
        let mut flat_u = vec![0.0; degree_u + 1];
        flat_u.extend(std::iter::repeat_n(1.0, degree_u + 1));
        let mut flat_v = vec![0.0; degree_v + 1];
        flat_v.extend(std::iter::repeat_n(1.0, degree_v + 1));
        let surface = BSplineSurface::try_new(degree_u, degree_v, flat_u, flat_v, controls)
            .map_err(|e| format!("Standard_ConstructionError: Bezier surface: {e:?}"))?;
        session.set_surface(
            &name,
            CarrierSurface {
                surface: Surface::Spline(surface),
                window: None,
                face_window: false,
            },
        );
        return Ok(String::new());
    }

    let u_periodic = matches!(
        kind,
        PoleSurfaceKind::UPeriodicBSpline | PoleSurfaceKind::UVPeriodicBSpline
    );
    let v_periodic = matches!(
        kind,
        PoleSurfaceKind::VPeriodicBSpline | PoleSurfaceKind::UVPeriodicBSpline
    );
    let udeg = crate::session::real(session, &args[1])? as i32;
    let nbuk = crate::session::real(session, &args[2])? as i32;
    if nbuk < 1 || args.len() < 3 + 2 * nbuk as usize {
        return Err("Syntax error".to_string());
    }
    let nbuk = nbuk as usize;
    let mut uk = Vec::with_capacity(nbuk);
    let mut umult = Vec::with_capacity(nbuk);
    let mut sigma_u = 0i32;
    let mut k = 3usize;
    for _ in 0..nbuk {
        uk.push(crate::session::real(session, &args[k])?);
        let m = crate::session::real(session, &args[k + 1])? as i32;
        umult.push(m);
        sigma_u += m;
        k += 2;
    }
    if k + 1 >= args.len() {
        return Err("Syntax error".to_string());
    }
    let vdeg = crate::session::real(session, &args[k])? as i32;
    let nbvk = crate::session::real(session, &args[k + 1])? as i32;
    if nbvk < 1 || args.len() < k + 2 + 2 * nbvk as usize {
        return Err("Syntax error".to_string());
    }
    let nbvk = nbvk as usize;
    let mut vk = Vec::with_capacity(nbvk);
    let mut vmult = Vec::with_capacity(nbvk);
    let mut sigma_v = 0i32;
    k += 2;
    for _ in 0..nbvk {
        vk.push(crate::session::real(session, &args[k])?);
        let m = crate::session::real(session, &args[k + 1])? as i32;
        vmult.push(m);
        sigma_v += m;
        k += 2;
    }
    let nup = if u_periodic {
        sigma_u - umult[nbuk - 1]
    } else {
        sigma_u - udeg - 1
    };
    let nvp = if v_periodic {
        sigma_v - vmult[nbvk - 1]
    } else {
        sigma_v - vdeg - 1
    };
    if nup < 1 || nvp < 1 || udeg < 0 || vdeg < 0 {
        return Err("Syntax error".to_string());
    }
    let (nup, nvp) = (nup as usize, nvp as usize);
    if args.len() < k + 4 * nup * nvp {
        return Err("Syntax error".to_string());
    }
    let mut controls = Vec::with_capacity(nup * nvp);
    for _j in 0..nvp {
        for _i in 0..nup {
            let x = crate::session::real(session, &args[k])?;
            let y = crate::session::real(session, &args[k + 1])?;
            let z = crate::session::real(session, &args[k + 2])?;
            let w = crate::session::real(session, &args[k + 3])?;
            k += 4;
            controls.push(Vector4::new(x, y, z, w));
        }
    }
    let expand_knots = |distinct: &[f64], multiplicities: &[i32]| -> Vec<f64> {
        let mut flat = Vec::new();
        for (&knot, &multiplicity) in distinct.iter().zip(multiplicities) {
            for _ in 0..multiplicity.max(0) {
                flat.push(knot);
            }
        }
        flat
    };
    let flat_u = expand_knots(&uk, &umult);
    let flat_v = expand_knots(&vk, &vmult);
    let surface = BSplineSurface::try_new(udeg as usize, vdeg as usize, flat_u, flat_v, controls)
        .map_err(|e| format!("Standard_ConstructionError: BSpline surface: {e:?}"))?;
    session.set_surface(
        &name,
        CarrierSurface {
            surface: Surface::Spline(surface),
            window: None,
            face_window: false,
        },
    );
    Ok(String::new())
}

/// `beziersurf name nbupoles nbvpoles pole [weight] ...`.
pub fn beziersurf(session: &mut Session, args: &[String]) -> Result<String, String> {
    pole_surface(session, args, PoleSurfaceKind::Bezier)
}

/// `bsplinesurf name udeg nbu (knot mult)... vdeg nbv (knot mult)... poles...`.
pub fn bsplinesurf(session: &mut Session, args: &[String]) -> Result<String, String> {
    pole_surface(session, args, PoleSurfaceKind::BSpline)
}

/// U-periodic B-spline surface constructor.
pub fn upbsplinesurf(session: &mut Session, args: &[String]) -> Result<String, String> {
    pole_surface(session, args, PoleSurfaceKind::UPeriodicBSpline)
}

/// V-periodic B-spline surface constructor.
pub fn vpbsplinesurf(session: &mut Session, args: &[String]) -> Result<String, String> {
    pole_surface(session, args, PoleSurfaceKind::VPeriodicBSpline)
}

/// Doubly periodic B-spline surface constructor.
pub fn uvpbsplinesurf(session: &mut Session, args: &[String]) -> Result<String, String> {
    pole_surface(session, args, PoleSurfaceKind::UVPeriodicBSpline)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use ocad_brep::Curve3;
    use ocad_geom::BSplineCurve;

    /// A revolution over the corpus base_revol curve (revsurf/A1's own
    /// construction) evaluates its first svalue row exactly as the
    /// reference dump: at (0, 1) the basis endpoint sits ON the axis, so DU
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
    /// reference mass 13.8136 through the natural-bounds gauss area.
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

    /// The default in-plane X direction of the placed analytic frames
    /// follows the reference's automatic algorithm when no explicit UX
    /// triple is given (the Y-axis sets X to +Z, not +X).
    #[test]
    fn analytic_default_x_direction_matches_the_reference() {
        let mut s = Session::new();
        cylinder(
            &mut s,
            &[
                "c".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "0".into(),
                "5".into(),
            ],
        )
        .unwrap();
        let carrier = s.surface("c").unwrap();
        let Surface::Cylinder(c) = carrier.surface else {
            panic!("expected a cylinder");
        };
        assert_eq!(c.axis(), nalgebra::Vector3::new(0.0, 1.0, 0.0));
        assert_eq!(c.x_dir(), nalgebra::Vector3::new(0.0, 0.0, 1.0));
        assert_eq!(c.y_dir(), nalgebra::Vector3::new(1.0, 0.0, 0.0));
    }
    /// The QA plane command stores the plane `x = 3522.43` from its
    /// equation coefficients `1 0 0 3522.43`.
    #[test]
    fn occ20766_builds_the_equation_plane() {
        let mut s = Session::new();
        let args: Vec<String> = ["plane", "1", "0", "0", "3522.43"]
            .iter()
            .map(|s| (*s).to_string())
            .collect();
        occ20766_plane(&mut s, &args).unwrap();
        let carrier = s.surface("plane").unwrap();
        let Surface::Plane(p) = carrier.surface else {
            panic!("expected a plane");
        };
        assert!((p.origin().x + 3522.43).abs() < 1.0e-9);
        assert!((p.normal().x - 1.0).abs() < 1.0e-12);
    }
    #[test]
    fn beziersurf_builds_a_clamped_bezier_surface_from_the_pole_grid() {
        let mut s = Session::new();
        beziersurf(
            &mut s,
            &[
                "c".into(),
                "3".into(),
                "2".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "5".into(),
                "5".into(),
                "2".into(),
                "14".into(),
                "3".into(),
                "10".into(),
                "-5".into(),
                "-3".into(),
                "13".into(),
                "3".into(),
                "0".into(),
                "12".into(),
                "10".into(),
                "5".into(),
            ],
        )
        .unwrap();
        let carrier = s.surface("c").unwrap();
        let Surface::Spline(surface) = carrier.surface else {
            panic!("expected a spline surface");
        };
        assert_eq!(surface.degree_u(), 2);
        assert_eq!(surface.degree_v(), 1);
        assert_eq!(surface.controls().len(), 6);
        let p00 = surface.point(0.0, 0.0).unwrap();
        let p10 = surface.point(1.0, 0.0).unwrap();
        let p01 = surface.point(0.0, 1.0).unwrap();
        let p11 = surface.point(1.0, 1.0).unwrap();
        assert!((p00 - Point3::new(0.0, 0.0, 0.0)).norm() < 1.0e-9);
        assert!((p10 - Point3::new(2.0, 14.0, 3.0)).norm() < 1.0e-9);
        assert!((p01 - Point3::new(10.0, -5.0, -3.0)).norm() < 1.0e-9);
        assert!((p11 - Point3::new(12.0, 10.0, 5.0)).norm() < 1.0e-9);
    }
}
