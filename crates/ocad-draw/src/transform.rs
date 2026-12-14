//! The transform family (the reference basic commands): `ttranslate` /
//! `trotate` re-store the named body through a rigid transform
//! (`ocad_build::transformed_body`, K-06); `tmirror` re-stores it through
//! a plane reflection (`ocad_build::reflected_body`). The scale word
//! still needs a non-rigid mapping the kernel does not carry and stays
//! unregistered rather than silently degrading.

use nalgebra::{Matrix3, Point3, Rotation3, Vector3};

use ocad_build::Mirror;
use ocad_math::Rigid3;

use crate::session::{Session, real};

/// `ttranslate name x y z` — translate in place.
pub fn ttranslate(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 4 {
        return Err("Use: ttranslate name x y z".to_string());
    }
    let Some(body) = session.shape(&args[0]) else {
        return Ok(String::new()); // OCCT: a null shape is a no-op (return 0).
    };
    let mut shift = [0.0f64; 3];
    for k in 0..3 {
        shift[k] = real(session, &args[1 + k])?;
    }
    let translation = Vector3::new(shift[0], shift[1], shift[2]);
    let moved = ocad_build::transformed_body(&body, &Rigid3::new(Matrix3::identity(), translation));
    session.set_shape(&args[0], moved);
    Ok(String::new())
}

/// `trotate name x y z dx dy dz angle` — rotate in place about the axis
/// through (x, y, z) along (dx, dy, dz); the angle is DEGREES (OCCT
/// converts with `angle * M_PI / 180.`).
pub fn trotate(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 8 {
        return Err("Use: trotate name x y z dx dy dz angle".to_string());
    }
    let Some(body) = session.shape(&args[0]) else {
        return Ok(String::new());
    };
    let mut pivot = [0.0f64; 3];
    let mut dir = [0.0f64; 3];
    for k in 0..3 {
        pivot[k] = real(session, &args[1 + k])?;
        dir[k] = real(session, &args[4 + k])?;
    }
    let angle_deg = real(session, &args[7])?;
    let Some(axis) = Vector3::new(dir[0], dir[1], dir[2]).try_normalize(1e-12) else {
        return Err("null rotation axis".to_string());
    };
    let rotation =
        *Rotation3::from_axis_angle(&nalgebra::Unit::new_normalize(axis), angle_deg.to_radians())
            .matrix();
    let pivot_v = Vector3::new(pivot[0], pivot[1], pivot[2]);
    // p -> R (p - pivot) + pivot: the translation absorbs the pivot.
    let translation = pivot_v - rotation * pivot_v;
    let moved = ocad_build::transformed_body(&body, &Rigid3::new(rotation, translation));
    session.set_shape(&args[0], moved);
    Ok(String::new())
}

/// `tmirror name px py pz dx dy dz` — mirror in place across the plane
/// through (x, y, z) with the normal (dx, dy, dz). The reflection is an
/// improper transform: the traversal senses flip with the geometry (the
/// reference's own behaviour for a negative transform).
pub fn tmirror(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 7 {
        return Err("Use: tmirror name px py pz dx dy dz".to_string());
    }
    let Some(body) = session.shape(&args[0]) else {
        return Ok(String::new()); // OCCT: a null shape is a no-op (return 0).
    };
    let mut point = [0.0f64; 3];
    let mut normal = [0.0f64; 3];
    for k in 0..3 {
        point[k] = real(session, &args[1 + k])?;
        normal[k] = real(session, &args[4 + k])?;
    }
    let Some(mirror) = Mirror::across_plane(
        Point3::new(point[0], point[1], point[2]),
        Vector3::new(normal[0], normal[1], normal[2]),
    ) else {
        return Err("null mirror normal".to_string());
    };
    // A carrier without a closed reflection form refuses the command (the
    // kernel does not degrade silently).
    let moved = ocad_build::reflected_body(&body, &mirror).ok_or_else(|| {
        "tmirror: the body carries a carrier without a reflection form".to_string()
    })?;
    session.set_shape(&args[0], moved);
    Ok(String::new())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::commands::box_cmd;

    #[test]
    fn ttranslate_moves_the_body() {
        let mut s = Session::new();
        box_cmd(
            &mut s,
            &[
                "b".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "1".into(),
                "1".into(),
            ],
        )
        .unwrap();
        ttranslate(&mut s, &["b".into(), "10".into(), "0".into(), "0".into()]).unwrap();
        let moved = s.shape("b").unwrap();
        let volume =
            ocad_topoalgo::solid_volume(&moved, ocad_topo::SolidId(0), &crate::bodies::t())
                .unwrap();
        assert!((volume - 1.0).abs() < 1e-9);
        // The moved corner is at x = 11.
        let point = moved.point(ocad_topo::VertexId(1)).unwrap();
        assert_eq!(point, nalgebra::Point3::new(11.0, 0.0, 0.0));
    }

    /// The corpus A2/A3 rotation chain: two trotates about z then y compose
    /// rigidly; volume and counts are invariant.
    #[test]
    fn trotate_chain_is_rigid() {
        let mut s = Session::new();
        box_cmd(
            &mut s,
            &[
                "b".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "2".into(),
                "3".into(),
            ],
        )
        .unwrap();
        trotate(
            &mut s,
            &[
                "b".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "-90".into(),
            ],
        )
        .unwrap();
        trotate(
            &mut s,
            &[
                "b".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "0".into(),
                "-45".into(),
            ],
        )
        .unwrap();
        let moved = s.shape("b").unwrap();
        let t = crate::bodies::t();
        let volume = ocad_topoalgo::solid_volume(&moved, ocad_topo::SolidId(0), &t).unwrap();
        assert!((volume - 6.0).abs() < 1e-9, "{volume}");
        assert_eq!(moved.topo().len_faces(), 6);
        // Degenerate axis is refused; a null shape is a silent no-op.
        assert!(
            trotate(
                &mut s,
                &[
                    "b".into(),
                    "0".into(),
                    "0".into(),
                    "0".into(),
                    "0".into(),
                    "0".into(),
                    "0".into(),
                    "30".into()
                ]
            )
            .is_err()
        );
        assert!(
            trotate(
                &mut s,
                &[
                    "nosuch".into(),
                    "0".into(),
                    "0".into(),
                    "0".into(),
                    "0".into(),
                    "0".into(),
                    "1".into(),
                    "30".into()
                ]
            )
            .is_ok()
        );
    }

    /// The corpus form `tmirror f 0 -500 0 0 1 0`: the geometry mirrors
    /// across the plane, the traversal senses flip, and a null shape stays
    /// a silent no-op.
    #[test]
    fn tmirror_reflects_and_flips_senses() {
        let mut s = Session::new();
        // A box off the mirror plane y = -500.
        box_cmd(
            &mut s,
            &[
                "b".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "2".into(),
                "3".into(),
            ],
        )
        .unwrap();
        tmirror(
            &mut s,
            &[
                "b".into(),
                "0".into(),
                "-500".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "0".into(),
            ],
        )
        .unwrap();
        let mirrored = s.shape("b").unwrap();
        let t = crate::bodies::t();
        let volume = ocad_topoalgo::solid_volume(&mirrored, ocad_topo::SolidId(0), &t).unwrap();
        assert!((volume - 6.0).abs() < 1e-9, "{volume}");
        // The y=0 face now sits at y=-1000..-998 (mirrored through -500).
        let lowest = (0..mirrored.topo().len_vertices() as u32)
            .map(|k| mirrored.point(ocad_topo::VertexId(k)).unwrap().y)
            .fold(f64::INFINITY, f64::min);
        assert!((lowest - (-1002.0)).abs() < 1e-9, "lowest y = {lowest}");
        // The reflection flipped the whole-shape flag.
        assert_eq!(
            mirrored.orientation,
            ocad_topo::Orientation::Reversed,
            "an improper transform reverses the shape"
        );
        // The counts are orientation-blind.
        assert_eq!(mirrored.topo().len_faces(), 6);

        // Null shape: silent no-op. Wrong arity: refused.
        assert!(
            tmirror(
                &mut s,
                &[
                    "ghost".into(),
                    "0".into(),
                    "0".into(),
                    "0".into(),
                    "0".into(),
                    "1".into(),
                    "0".into(),
                ]
            )
            .is_ok()
        );
        assert!(tmirror(&mut s, &["b".into(), "0".into()]).is_err());
        // Degenerate normal refused.
        assert!(
            tmirror(
                &mut s,
                &[
                    "b".into(),
                    "0".into(),
                    "0".into(),
                    "0".into(),
                    "0".into(),
                    "0".into(),
                    "0".into(),
                ]
            )
            .is_err()
        );
    }
}
