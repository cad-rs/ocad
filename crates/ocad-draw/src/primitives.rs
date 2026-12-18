//! Primitive-building DRAW commands (the reference primitive command
//! library):
//! the `pcylinder`/`cylinder` and `pcone`/`cone` pairs — OCCT registers the
//! two word forms on the same handler, so the corpus's `pcylinder name R H`
//! and a direct `cylinder name R H` are one dispatch.
//!
//! Covered argument forms (the corpus's usage envelope: 902 of 973
//! pcylinder and 288 of 325 pcone invocations):
//! - `pcylinder name R H` — origin, +Z axis;
//! - `pcone name R1 R2 H` — conical frustum on +Z, both radii positive;
//! - `pcone name plane R1 R2 H` — the same frustum placed on a plane
//!   surface's frame (the reference's `plane(Ax2)` argument).
//!
//! The partial-angle forms error cleanly for now; the wedge lateral is its
//! own slice.

use crate::bodies::{cone_body, cylinder_body, framed_cone_body};
use crate::session::{Session, try_real};

/// `pcylinder name [plane] R H` / `cylinder name ...` (the reference
/// primitive commands register both word forms on one handler).
pub fn pcylinder(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 3 || args.len() > 4 {
        return Err("Syntax error".to_string());
    }
    let plane_first = args.len() == 4 && try_real(session, &args[1]).is_none();
    if args.len() == 4 && !plane_first {
        return Err("pcylinder: partial angle forms are not supported".to_string());
    }
    let (frame, base) = if plane_first {
        let Some(carrier) = session.surface(&args[1]) else {
            return Err("Syntax error".to_string());
        };
        let ocad_brep::Surface::Plane(plane) = carrier.surface else {
            return Err("Syntax error".to_string());
        };
        (Some(plane), 2usize)
    } else {
        (None, 1usize)
    };
    let radius = try_real(session, &args[base]).ok_or("Syntax error")?;
    let height = try_real(session, &args[base + 1]).ok_or("Syntax error")?;
    let body = match frame {
        Some(plane) => {
            let local = cylinder_body(0.0, 0.0, radius, 0.0, height);
            let rotation =
                nalgebra::Matrix3::from_columns(&[plane.u_dir(), plane.v_dir(), plane.normal()]);
            let transform = ocad_math::Rigid3::new(rotation, plane.origin().coords);
            ocad_build::transformed_body(&local, &transform)
        }
        None => cylinder_body(0.0, 0.0, radius, 0.0, height),
    };
    session.set_shape(&args[0], body);
    Ok(String::new())
}

/// `pcone name [plane] R1 R2 H [angle]` / `cone name ...` (the reference
/// primitive command; the frustum forms carried, the partial-angle form
/// rejected).
pub fn pcone(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len();
    let plane_first = n >= 4 && try_real(session, &args[1]).is_none();
    let (frame, base) = if plane_first {
        let Some(carrier) = session.surface(&args[1]) else {
            return Err("Syntax error".to_string());
        };
        let ocad_brep::Surface::Plane(plane) = carrier.surface else {
            return Err("Syntax error".to_string());
        };
        (Some(plane), 2usize)
    } else {
        (None, 1usize)
    };
    let expected = if plane_first { 5 } else { 4 };
    if n != expected && n != expected + 1 {
        return Err("Syntax error".to_string());
    }
    if n == expected + 1 {
        return Err("pcone: partial cone angles are not supported".to_string());
    }
    let r1 = try_real(session, &args[base]).ok_or("Syntax error")?;
    let r2 = try_real(session, &args[base + 1]).ok_or("Syntax error")?;
    let height = try_real(session, &args[base + 2]).ok_or("Syntax error")?;
    let body = match frame {
        Some(plane) => {
            if r2 <= 0.0 {
                return Err("pcone: the plane form needs both radii positive".to_string());
            }
            framed_cone_body(
                plane.origin(),
                plane.normal(),
                plane.u_dir(),
                plane.v_dir(),
                r1,
                r2,
                height,
            )?
        }
        None => cone_body(0.0, 0.0, r1, r2, 0.0, height)?,
    };
    session.set_shape(&args[0], body);
    Ok(String::new())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bodies::t;

    /// The corpus form `pcylinder result 50 100`: a solid whose volume
    /// identity is exact through the divergence calibers.
    #[test]
    fn pcylinder_builds_the_origin_solid() {
        let mut s = Session::new();
        pcylinder(&mut s, &["b".into(), "50".into(), "100".into()]).unwrap();
        let body = s.shape("b").unwrap();
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t()).unwrap();
        let expected = std::f64::consts::PI * 2500.0 * 100.0;
        assert!(
            (volume - expected).abs() < 1e-6,
            "volume {volume} vs {expected}"
        );
    }

    /// The corpus form `pcone b2 1 0.5 5`.
    #[test]
    fn pcone_builds_the_frustum() {
        let mut s = Session::new();
        pcone(&mut s, &["b".into(), "1".into(), "0.5".into(), "5".into()]).unwrap();
        let body = s.shape("b").unwrap();
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t()).unwrap();
        // pi/3 * H * (R1^2 + R1 R2 + R2^2).
        let expected = std::f64::consts::PI / 3.0 * 5.0 * (1.0 + 0.5 + 0.25);
        assert!(
            (volume - expected).abs() < 1e-9,
            "volume {volume} vs {expected}"
        );
    }

    /// Wrong arity answers a syntax error, not a stored shape.
    #[test]
    fn pcylinder_rejects_wrong_arity() {
        let mut s = Session::new();
        assert!(pcylinder(&mut s, &["b".into(), "5".into()]).is_err());
        assert!(s.shape("b").is_none());
    }
}
