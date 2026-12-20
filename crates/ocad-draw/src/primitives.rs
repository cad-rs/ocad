//! Primitive-building DRAW commands (the reference primitive command
//! library):
//! the `pcylinder`/`cylinder` and `pcone`/`cone` pairs — OCCT registers the
//! two word forms on the same handler, so the corpus's `pcylinder name R H`
//! and a direct `cylinder name R H` are one dispatch.
//!
//! Covered argument forms:
//! - `pcylinder name [plane] R H [angle]` — cylinder or partial wedge;
//! - `pcone name [plane] R1 R2 H [angle]` — cone frustum, apex cone or
//!   partial wedge placed on +Z or a plane surface's frame.
//!
//! Partial-angle wheels are built analytically with exact cap and lateral
//! faces; the argument arities follow the reference DRAW primitive command.

use crate::bodies::{
    cone_body, cone_wedge_body, cylinder_body, cylinder_wedge_body, framed_cone_body, wedge_body,
};
use crate::session::{Session, real, triple_at, try_real};

fn partial_angle(degrees: f64, command: &str) -> Result<Option<f64>, String> {
    if !degrees.is_finite() || degrees <= 0.0 {
        return Err(format!("{command}: angle must be positive"));
    }
    if degrees >= 360.0 - 1.0e-9 {
        return Ok(None);
    }
    Ok(Some(degrees * std::f64::consts::PI / 180.0))
}

fn place_on_plane(body: ocad_brep::Body, plane: &ocad_geom::Plane) -> ocad_brep::Body {
    let rotation = nalgebra::Matrix3::from_columns(&[plane.u_dir(), plane.v_dir(), plane.normal()]);
    let transform = ocad_math::Rigid3::new(rotation, plane.origin().coords);
    ocad_build::transformed_body(&body, &transform)
}

/// `pcylinder name [plane] R H [angle]` / `cylinder name ...` (the reference
/// primitive commands register both word forms on one handler).
pub fn pcylinder(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len();
    if !(3..=5).contains(&n) {
        return Err("Syntax error".to_string());
    }
    let plane_first = n >= 4 && try_real(session, &args[1]).is_none();
    let (frame, base, angle_index) = if plane_first {
        if n != 4 && n != 5 {
            return Err("Syntax error".to_string());
        }
        let Some(carrier) = session.surface(&args[1]) else {
            return Err("Syntax error".to_string());
        };
        let ocad_brep::Surface::Plane(plane) = carrier.surface else {
            return Err("Syntax error".to_string());
        };
        (Some(plane), 2usize, (n == 5).then_some(4usize))
    } else {
        if n != 3 && n != 4 {
            return Err("Syntax error".to_string());
        }
        (None, 1usize, (n == 4).then_some(3usize))
    };
    let radius = try_real(session, &args[base]).ok_or("Syntax error")?;
    let height = try_real(session, &args[base + 1]).ok_or("Syntax error")?;
    let angle = match angle_index {
        Some(index) => partial_angle(
            try_real(session, &args[index]).ok_or("Syntax error")?,
            "pcylinder",
        )?,
        None => None,
    };
    let local = match angle {
        Some(angle) => cylinder_wedge_body(radius, height, angle)?,
        None => cylinder_body(0.0, 0.0, radius, 0.0, height),
    };
    let body = match frame {
        Some(plane) => place_on_plane(local, &plane),
        None => local,
    };
    session.set_shape(&args[0], body);
    Ok(String::new())
}

/// `pcone name [plane] R1 R2 H [angle]` / `cone name ...` (the reference
/// primitive command).
pub fn pcone(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len();
    if !(4..=6).contains(&n) {
        return Err("Syntax error".to_string());
    }
    let plane_first = try_real(session, &args[1]).is_none();
    let (frame, base, angle_index) = if plane_first {
        if n != 5 && n != 6 {
            return Err("Syntax error".to_string());
        }
        let Some(carrier) = session.surface(&args[1]) else {
            return Err("Syntax error".to_string());
        };
        let ocad_brep::Surface::Plane(plane) = carrier.surface else {
            return Err("Syntax error".to_string());
        };
        (Some(plane), 2usize, (n == 6).then_some(5usize))
    } else {
        if n != 4 && n != 5 {
            return Err("Syntax error".to_string());
        }
        (None, 1usize, (n == 5).then_some(4usize))
    };
    let r1 = try_real(session, &args[base]).ok_or("Syntax error")?;
    let r2 = try_real(session, &args[base + 1]).ok_or("Syntax error")?;
    let height = try_real(session, &args[base + 2]).ok_or("Syntax error")?;
    let angle = match angle_index {
        Some(index) => partial_angle(
            try_real(session, &args[index]).ok_or("Syntax error")?,
            "pcone",
        )?,
        None => None,
    };
    let body = match (frame, angle) {
        (Some(plane), Some(angle)) => {
            let local = cone_wedge_body(r1, r2, height, angle)?;
            place_on_plane(local, &plane)
        }
        (Some(plane), None) => {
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
        (None, Some(angle)) => cone_wedge_body(r1, r2, height, angle)?,
        (None, None) => cone_body(0.0, 0.0, r1, r2, 0.0, height)?,
    };
    session.set_shape(&args[0], body);
    Ok(String::new())
}

/// `wedge name dx dy dz [xmin zmin xmax zmax]` and the `[plane(ax2)]`
/// forms: the reference wedge primitive (the ltx form shrinks the YMax
/// face to `[0, ltx] x [0, dz]`; the seven-number form gives the YMax
/// rectangle `[xmin, xmax] x [zmin, zmax]`).
pub fn wedge(session: &mut Session, args: &[String]) -> Result<String, String> {
    let n = args.len() + 1;
    let body = match n {
        6 => {
            let dx = real(session, &args[1])?;
            let dy = real(session, &args[2])?;
            let dz = real(session, &args[3])?;
            let ltx = real(session, &args[4])?;
            wedge_body(0.0, 0.0, 0.0, 0.0, 0.0, dx, dy, dz, dz, ltx)?
        }
        9 => {
            let dx = real(session, &args[1])?;
            let dy = real(session, &args[2])?;
            let dz = real(session, &args[3])?;
            let xmin = real(session, &args[4])?;
            let zmin = real(session, &args[5])?;
            let xmax = real(session, &args[6])?;
            let zmax = real(session, &args[7])?;
            wedge_body(0.0, 0.0, 0.0, zmin, xmin, dx, dy, dz, zmax, xmax)?
        }
        15 | 18 => {
            let p = triple_at(session, args, 1)?;
            let normal = triple_at(session, args, 4)?;
            let x_hint = triple_at(session, args, 7)?;
            let z_axis = nalgebra::Vector3::new(normal[0], normal[1], normal[2])
                .try_normalize(1.0e-12)
                .ok_or("wedge: null axis")?;
            let hint = nalgebra::Vector3::new(x_hint[0], x_hint[1], x_hint[2]);
            let projected = hint - z_axis * hint.dot(&z_axis);
            let x_axis = projected
                .try_normalize(1.0e-12)
                .ok_or("wedge: degenerate x direction")?;
            let y_axis = z_axis.cross(&x_axis);
            let dx = real(session, &args[10])?;
            let dy = real(session, &args[11])?;
            let dz = real(session, &args[12])?;
            let local = if n == 15 {
                let ltx = real(session, &args[13])?;
                wedge_body(0.0, 0.0, 0.0, 0.0, 0.0, dx, dy, dz, dz, ltx)?
            } else {
                let xmin = real(session, &args[13])?;
                let zmin = real(session, &args[14])?;
                let xmax = real(session, &args[15])?;
                let zmax = real(session, &args[16])?;
                wedge_body(0.0, 0.0, 0.0, zmin, xmin, dx, dy, dz, zmax, xmax)?
            };
            let rotation = nalgebra::Matrix3::from_columns(&[x_axis, y_axis, z_axis]);
            let rigid = ocad_math::Rigid3::new(rotation, nalgebra::Vector3::new(p[0], p[1], p[2]));
            ocad_build::transformed_body(&local, &rigid)
        }
        _ => return Err("Syntax error".to_string()),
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

    /// Partial primitives are exact wedges: quarter cylinder and cone
    /// volumes, closed shells, and the reference edge ordering (the apex
    /// collapsed edge first).
    #[test]
    fn partial_primitives_build_exact_wedges_with_reference_edges() {
        let mut s = Session::new();
        pcylinder(&mut s, &["c".into(), "10".into(), "20".into(), "90".into()]).unwrap();
        let cyl = s.shape("c").unwrap();
        assert_eq!(cyl.topo().len_edges(), 9);
        assert_eq!(cyl.topo().len_faces(), 5);
        let vol = ocad_topoalgo::solid_volume(&cyl, ocad_topo::SolidId(0), &t()).unwrap();
        let expected = std::f64::consts::PI * 100.0 * 20.0 / 4.0;
        assert!(
            (vol - expected).abs() < 1e-6,
            "cylinder wedge {vol} vs {expected}"
        );

        pcone(
            &mut s,
            &[
                "a".into(),
                "50".into(),
                "0".into(),
                "120".into(),
                "90".into(),
            ],
        )
        .unwrap();
        let apex = s.shape("a").unwrap();
        assert_eq!(apex.topo().len_edges(), 7);
        assert_eq!(apex.topo().len_faces(), 4);
        assert!(apex.edge(ocad_topo::EdgeId(0)).unwrap().degenerated);
        assert!(!apex.edge(ocad_topo::EdgeId(6)).unwrap().degenerated);
        let vol = ocad_topoalgo::solid_volume(&apex, ocad_topo::SolidId(0), &t()).unwrap();
        let expected = std::f64::consts::PI * 2500.0 * 120.0 / 12.0;
        assert!(
            (vol - expected).abs() < 1e-6,
            "apex wedge {vol} vs {expected}"
        );

        pcone(
            &mut s,
            &[
                "f".into(),
                "15".into(),
                "18".into(),
                "20".into(),
                "90".into(),
            ],
        )
        .unwrap();
        let frustum = s.shape("f").unwrap();
        assert_eq!(frustum.topo().len_edges(), 9);
        assert_eq!(frustum.topo().len_faces(), 5);
        let vol = ocad_topoalgo::solid_volume(&frustum, ocad_topo::SolidId(0), &t()).unwrap();
        let expected = std::f64::consts::PI / 3.0 * 20.0 * (225.0 + 15.0 * 18.0 + 324.0) / 4.0;
        assert!(
            (vol - expected).abs() < 1e-6,
            "frustum wedge {vol} vs {expected}"
        );
    }

    /// Wedge argument forms: the seven-number hexahedron and the collapsed
    /// triangular prism match the reference topology, edge order, volume
    /// and area.
    #[test]
    fn wedge_forms_match_reference_metrics_and_edge_order() {
        let mut s = Session::new();
        wedge(
            &mut s,
            &[
                "all".into(),
                "40".into(),
                "100".into(),
                "100".into(),
                "20".into(),
                "20".into(),
                "70".into(),
                "70".into(),
            ],
        )
        .unwrap();
        let all = s.shape("all").unwrap();
        assert_eq!(
            (
                all.topo().len_vertices(),
                all.topo().len_edges(),
                all.topo().len_faces()
            ),
            (8, 12, 6)
        );
        let lengths: Vec<f64> = (0..12)
            .map(|i| {
                let edge = ocad_topo::EdgeId(i);
                let g = all.edge(edge).unwrap();
                (g.curve.point(g.range.1).unwrap() - g.curve.point(g.range.0).unwrap()).norm()
            })
            .collect();
        let expected_lengths = [
            100.0,
            106.30145812734649,
            50.0,
            103.92304845413264,
            100.0,
            108.62780491200216,
            50.0,
            106.30145812734649,
            40.0,
            40.0,
            50.0,
            50.0,
        ];
        for (got, want) in lengths.iter().zip(expected_lengths) {
            assert!((got - want).abs() < 1e-9, "{lengths:?}");
        }
        let vol = ocad_topoalgo::solid_volume(&all, ocad_topo::SolidId(0), &t()).unwrap();
        assert!((vol - 333333.3333333334).abs() < 1e-4, "volume {vol}");
        let area = ocad_topoalgo::solid_area(&all, ocad_topo::SolidId(0), &t()).unwrap();
        assert!((area - 31266.014643315342).abs() < 1e-6, "area {area}");

        wedge(
            &mut s,
            &[
                "prism".into(),
                "40".into(),
                "100".into(),
                "100".into(),
                "0".into(),
            ],
        )
        .unwrap();
        let prism = s.shape("prism").unwrap();
        assert_eq!(
            (
                prism.topo().len_vertices(),
                prism.topo().len_edges(),
                prism.topo().len_faces()
            ),
            (6, 9, 5)
        );
        let vol = ocad_topoalgo::solid_volume(&prism, ocad_topo::SolidId(0), &t()).unwrap();
        assert!((vol - 200000.0).abs() < 1e-6, "volume {vol}");
        let area = ocad_topoalgo::solid_area(&prism, ocad_topo::SolidId(0), &t()).unwrap();
        assert!((area - 28770.32961426901).abs() < 1e-6, "area {area}");

        // The collapsed all-fields form is the reference five-vertex pyramid.
        wedge(
            &mut s,
            &[
                "apex".into(),
                "10".into(),
                "7".into(),
                "10".into(),
                "5".into(),
                "5".into(),
                "5".into(),
                "5".into(),
            ],
        )
        .unwrap();
        let apex = s.shape("apex").unwrap();
        assert_eq!(
            (
                apex.topo().len_vertices(),
                apex.topo().len_edges(),
                apex.topo().len_faces()
            ),
            (5, 8, 5)
        );
    }
}
