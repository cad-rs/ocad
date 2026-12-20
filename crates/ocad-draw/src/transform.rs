//! The transform family (the reference basic commands): `ttranslate` /
//! `trotate` re-store the named body through a rigid transform
//! (`ocad_build::transformed_body`, K-06); `tmirror` re-stores it through
//! a plane reflection (`ocad_build::reflected_body`); `tscale` re-stores it
//! through a positive uniform scaling (`ocad_build::scaled_body`).

use nalgebra::{Matrix3, Point3, Rotation3, Vector3};

use ocad_build::Mirror;
use ocad_math::Rigid3;

use crate::session::{Session, real};

fn without_copy_flags(args: &[String]) -> usize {
    let mut last = args.len();
    while last > 0 && matches!(args[last - 1].as_str(), "-copy" | "-copymesh") {
        last -= 1;
    }
    last
}

/// `ttranslate name... dx dy dz` — translate each named shape in place.
pub fn ttranslate(session: &mut Session, args: &[String]) -> Result<String, String> {
    let last = without_copy_flags(args);
    if last < 4 {
        return Err("Use: ttranslate name x y z".to_string());
    }
    let mut shift = [0.0f64; 3];
    for k in 0..3 {
        shift[k] = real(session, &args[last - 3 + k])?;
    }
    let translation = Vector3::new(shift[0], shift[1], shift[2]);
    for target in &args[..last - 3] {
        let Some(body) = session.shape(target) else {
            continue; // A null shape is a no-op in the reference.
        };
        let moved =
            ocad_build::transformed_body(&body, &Rigid3::new(Matrix3::identity(), translation));
        session.set_shape(target, moved);
    }
    Ok(String::new())
}

/// `trotate name... x y z dx dy dz angle` — rotate each named shape in
/// place about the axis through (x, y, z) along (dx, dy, dz); the angle
/// is DEGREES.
pub fn trotate(session: &mut Session, args: &[String]) -> Result<String, String> {
    let last = without_copy_flags(args);
    if last < 8 {
        return Err("Use: trotate name x y z dx dy dz angle".to_string());
    }
    let mut pivot = [0.0f64; 3];
    let mut dir = [0.0f64; 3];
    for k in 0..3 {
        pivot[k] = real(session, &args[last - 7 + k])?;
        dir[k] = real(session, &args[last - 4 + k])?;
    }
    let angle_deg = real(session, &args[last - 1])?;
    let Some(axis) = Vector3::new(dir[0], dir[1], dir[2]).try_normalize(1e-12) else {
        return Err("null rotation axis".to_string());
    };
    let rotation =
        *Rotation3::from_axis_angle(&nalgebra::Unit::new_normalize(axis), angle_deg.to_radians())
            .matrix();
    let pivot_v = Vector3::new(pivot[0], pivot[1], pivot[2]);
    // p -> R (p - pivot) + pivot: the translation absorbs the pivot.
    let translation = pivot_v - rotation * pivot_v;
    for target in &args[..last - 7] {
        let Some(body) = session.shape(target) else {
            continue;
        };
        let moved = ocad_build::transformed_body(&body, &Rigid3::new(rotation, translation));
        session.set_shape(target, moved);
    }
    Ok(String::new())
}

/// `tscale name... px py pz factor` — scale each named shape uniformly
/// about the point (px, py, pz) by a positive factor, in place.
pub fn tscale(session: &mut Session, args: &[String]) -> Result<String, String> {
    let last = without_copy_flags(args);
    if last < 5 {
        return Err("Use: tscale name x y z factor".to_string());
    }
    let mut center = [0.0f64; 3];
    for k in 0..3 {
        center[k] = real(session, &args[last - 4 + k])?;
    }
    let factor = real(session, &args[last - 1])?;
    if !(factor.is_finite() && factor > 0.0) {
        return Err("tscale: scale factor must be finite and positive".to_string());
    }
    let center = Point3::new(center[0], center[1], center[2]);
    for target in &args[..last - 4] {
        let Some(body) = session.shape(target) else {
            continue; // A null shape is a no-op in the transform family.
        };
        let scaled = ocad_build::scaled_body(&body, center, factor)
            .map_err(|error| format!("tscale: {error}"))?;
        session.set_shape(target, scaled);
    }
    Ok(String::new())
}

/// `tmirror name... px py pz dx dy dz` — mirror each named shape in place
/// across the plane through (x, y, z) with the normal (dx, dy, dz). The
/// reflection is an improper transform: the traversal senses flip with
/// the geometry (the reference's own behaviour for a negative transform).
pub fn tmirror(session: &mut Session, args: &[String]) -> Result<String, String> {
    let last = without_copy_flags(args);
    if last < 7 {
        return Err("Use: tmirror name px py pz dx dy dz".to_string());
    }
    let mut point = [0.0f64; 3];
    let mut normal = [0.0f64; 3];
    for k in 0..3 {
        point[k] = real(session, &args[last - 6 + k])?;
        normal[k] = real(session, &args[last - 3 + k])?;
    }
    let Some(mirror) = Mirror::across_plane(
        Point3::new(point[0], point[1], point[2]),
        Vector3::new(normal[0], normal[1], normal[2]),
    ) else {
        return Err("null mirror normal".to_string());
    };
    for target in &args[..last - 6] {
        let Some(body) = session.shape(target) else {
            continue;
        };
        // A carrier without a closed reflection form refuses the command (the
        // kernel does not degrade silently).
        let moved = ocad_build::reflected_body(&body, &mirror).ok_or_else(|| {
            "tmirror: the body carries a carrier without a reflection form".to_string()
        })?;
        session.set_shape(target, moved);
    }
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

    #[test]
    fn ttranslate_moves_every_named_shape_and_strips_copy_flags() {
        let mut s = Session::new();
        for name in ["b1", "b2"] {
            box_cmd(
                &mut s,
                &[
                    name.into(),
                    "0".into(),
                    "0".into(),
                    "0".into(),
                    "1".into(),
                    "1".into(),
                    "1".into(),
                ],
            )
            .unwrap();
        }
        ttranslate(
            &mut s,
            &["b1".into(), "b2".into(), "1".into(), "2".into(), "3".into()],
        )
        .unwrap();
        ttranslate(
            &mut s,
            &[
                "b1".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "-copy".into(),
                "-copymesh".into(),
            ],
        )
        .unwrap();
        let t = crate::bodies::t();
        for (name, expected) in [
            ("b1", nalgebra::Vector3::new(1.0, 2.0, 4.0)),
            ("b2", nalgebra::Vector3::new(1.0, 2.0, 3.0)),
        ] {
            let body = s.shape(name).unwrap();
            let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t).unwrap();
            assert!((volume - 1.0).abs() < 1e-9);
            let mut lo = nalgebra::Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
            for k in 0..body.topo().len_vertices() as u32 {
                let point = body.point(ocad_topo::VertexId(k)).unwrap();
                lo.x = lo.x.min(point.x);
                lo.y = lo.y.min(point.y);
                lo.z = lo.z.min(point.z);
            }
            assert!((lo - nalgebra::Point3::from(expected)).norm() < 1e-9);
        }
    }

    #[test]
    fn tscale_scales_shapes_and_parses_multiple_targets() {
        let mut s = Session::new();
        for name in ["b1", "b2"] {
            box_cmd(
                &mut s,
                &[
                    name.into(),
                    "1".into(),
                    "2".into(),
                    "3".into(),
                    "1".into(),
                    "1".into(),
                    "1".into(),
                ],
            )
            .unwrap();
        }
        tscale(
            &mut s,
            &[
                "b1".into(),
                "b2".into(),
                "1".into(),
                "2".into(),
                "3".into(),
                "2".into(),
                "-copy".into(),
                "-copymesh".into(),
            ],
        )
        .unwrap();
        let t = crate::bodies::t();
        for name in ["b1", "b2"] {
            let body = s.shape(name).unwrap();
            let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t).unwrap();
            assert!((volume - 8.0).abs() < 1e-9, "{name} volume {volume}");
            let corner = body.point(ocad_topo::VertexId(0)).unwrap();
            assert!((corner - nalgebra::Point3::new(1.0, 2.0, 3.0)).norm() < 1e-9);
            let far = body.point(ocad_topo::VertexId(6)).unwrap();
            assert!((far - nalgebra::Point3::new(3.0, 4.0, 5.0)).norm() < 1e-9);
        }
        // A curved primitive scales exactly as well: volume x factor^3.
        crate::primitives::pcylinder(&mut s, &["c".into(), "10".into(), "20".into()]).unwrap();
        tscale(
            &mut s,
            &["c".into(), "0".into(), "0".into(), "0".into(), "0.5".into()],
        )
        .unwrap();
        let body = s.shape("c").unwrap();
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t).unwrap();
        let expected = 0.125 * std::f64::consts::PI * 100.0 * 20.0;
        assert!(
            (volume - expected).abs() < 1e-5,
            "volume {volume} vs {expected}"
        );
        // Invalid factors are refused; missing names stay a silent no-op.
        assert!(
            tscale(
                &mut s,
                &["c".into(), "0".into(), "0".into(), "0".into(), "0".into()]
            )
            .is_err()
        );
        assert!(
            tscale(
                &mut s,
                &["c".into(), "0".into(), "0".into(), "0".into(), "-2".into()]
            )
            .is_err()
        );
        assert!(
            tscale(
                &mut s,
                &[
                    "ghost".into(),
                    "0".into(),
                    "0".into(),
                    "0".into(),
                    "2".into()
                ]
            )
            .is_ok()
        );
    }
}
