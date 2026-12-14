//! The DRAW BOPTest command face for the intersection line: the cumulative
//! object/tool lists (`baddobjects`, `bclearobjects`, `bcleartools`), the
//! wire rebuild, and the bare face-face section probe (`bopcurves`), in the
//! reference output contract. The lists are session state consumed by the
//! boolean pipeline entry points; `bopcurves` runs the surface-surface
//! engine on the two faces' carriers and stores the section curves `c_1..`,
//! printing the `Tolerance Reached=` and count lines the corpus regexps
//! ride on.

use crate::bodies::t;
use crate::session::{CarrierSurface, Session};
use ocad_build::BodyBuilder;

/// `baddobjects s1 [s2 ...]`: append every name to the object list. A name
/// that resolves to nothing still enters the list (the reference appends a
/// null shape), so a downstream consumer sees the same arity.
pub fn baddobjects(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err(String::new());
    }
    session.bop_objects.extend(args.iter().cloned());
    Ok(String::new())
}

/// `bclearobjects`: drop every object.
pub fn bclearobjects(session: &mut Session, args: &[String]) -> Result<String, String> {
    if !args.is_empty() {
        return Err(String::new());
    }
    session.bop_objects.clear();
    Ok(String::new())
}

/// `bcleartools`: drop every tool.
pub fn bcleartools(session: &mut Session, args: &[String]) -> Result<String, String> {
    if !args.is_empty() {
        return Err(String::new());
    }
    session.bop_tools.clear();
    Ok(String::new())
}

/// `bopcurves F1 F2 [-2d/-2d1/-2d2] [-v]`: the face-face section probe. The
/// two arguments must be face shapes; the engine runs on their carried
/// surfaces. The stored names follow the reference (`c_<i>`), and the
/// report lines are the reference's verbatim (`Tolerance Reached=`,
/// `<n> curve(s) found.`, ` has no 3d curves`). Recorded divergence: the
/// 2d pcurve mirrors are accepted as flags but not yet generated, so the
/// per-curve `(...)` name groups stay empty.
pub fn bopcurves(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 2 {
        return Err(
            "Usage: bopcurves F1 F2 [-2d/-2d1/-2d2] [-p u1 v1 u2 v2 (to add start points] [-v (for extended output)]\n"
                .to_string(),
        );
    }
    let (f1, f2) = match (session.shape(&args[0]), session.shape(&args[1])) {
        (Some(a), Some(b)) => (a, b),
        _ => return Err(" Null shapes are not allowed \n".to_string()),
    };
    if f1.topo().len_faces() != 1 {
        return Err(" Type mismatch F1\n".to_string());
    }
    if f2.topo().len_faces() != 1 {
        return Err(" Type mismatch F2\n".to_string());
    }
    // The flag scan: 2d pcurve requests per side, extended output, and the
    // start-point pairs (the bare engine runs without them; the flag is
    // consumed for contract parity).
    let mut want_2d = [false, false];
    let mut extended = false;
    let mut k = 2usize;
    while k < args.len() {
        let key = args[k].as_str();
        if key.eq_ignore_ascii_case("-2d") {
            want_2d = [true, true];
        } else if key.eq_ignore_ascii_case("-2d1") {
            want_2d[0] = true;
        } else if key.eq_ignore_ascii_case("-2d2") {
            want_2d[1] = true;
        } else if key.eq_ignore_ascii_case("-p") {
            k += 4;
        } else if key.eq_ignore_ascii_case("-v") {
            extended = true;
        } else {
            return Err("Wrong key.\n\
                 To build 2d curves use one of the following keys: -2d/-2d1/-2d2\n\
                 To add start points use the following key: -p u1 v1 u2 v2\n\
                 For extended output use the following key: -v\n"
                .to_string());
        }
        k += 1;
    }
    let face_surface = |body: &ocad_brep::Body| -> CarrierSurface {
        let geometry = body
            .face(ocad_topo::FaceId(0))
            .expect("one face checked above");
        CarrierSurface {
            surface: geometry.surface.clone(),
            window: None,
        }
    };
    let carrier1 = face_surface(&f1);
    let carrier2 = face_surface(&f2);
    // The reference's approximation tolerance for the section curves.
    let app_tol = 1.0e-7;
    let result = crate::intersect::pair_result(&carrier1, &carrier2, app_tol)?;
    let curves = match result {
        ocad_geomalgo::SurfacePairResult::Curves(curves) if !curves.is_empty() => curves,
        _ => {
            // The reference prints the reached tolerance before the empty
            // report (`Tolerance Reached=0\n has no 3d curves`).
            return Ok("Tolerance Reached=0\n has no 3d curves\n has no 3d points\n".to_string());
        }
    };
    // The reached tolerance: the sampled deviation of the stored curves
    // from their carriers, first-order through the analytic forms.
    let reached = match (carrier1.surface.analytic(), carrier2.surface.analytic()) {
        (Some(a), Some(b)) => ocad_geomalgo::section_deviation(&curves, &a, &b),
        _ => app_tol,
    };
    let mut out = format!(
        "Tolerance Reached={}\n",
        crate::props::occt_double_17(reached)
    );
    out.push_str(&format!("{} curve(s) found.\n", curves.len()));
    for (k, curve) in curves.iter().enumerate() {
        let name = format!("c_{}", k + 1);
        session.set_curve(&name, crate::intersect::as_curve(curve.clone()));
        out.push_str(&name);
        out.push(' ');
        // The 2d name group prints per the flags; the pcurve generation is
        // a recorded divergence (the names stay absent for now).
        let (has_pc1, has_pc2) = (false, false);
        let _ = want_2d;
        if has_pc1 || has_pc2 {
            let _ = (has_pc1, has_pc2);
        }
        if extended {
            out.push_str(&format!(
                "\nTolerance: {}\n",
                crate::props::occt_double_17(reached)
            ));
            out.push_str("Tangential tolerance: 0\n\n");
        }
    }
    if !extended {
        out.push('\n');
    }
    Ok(out)
}

/// `wire result edge...`: rebuild the arguments' edges as one wire body
/// (the reference's wire builder; the corpus calls it with a single edge
/// to re-wrap a curve as a wire shape). Recorded divergence: the edges
/// keep their own vertex pairs — endpoint chaining into shared vertices
/// lands with the boolean line's topology phase.
pub fn wire(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err("Syntax error".to_string());
    }
    let mut sources = Vec::new();
    for name in &args[1..] {
        let Some(body) = session.shape(name) else {
            return Err(format!("{name} is not a shape"));
        };
        sources.push(body);
    }
    let tolerances = t();
    let mut b = BodyBuilder::new();
    for body in sources {
        let topo = body.topo().clone();
        for k in 0..topo.len_edges() as u32 {
            let edge = ocad_topo::EdgeId(k);
            let Ok(geometry) = body.edge(edge) else {
                continue;
            };
            let start = body
                .point(topo.edge_start(edge).expect("edge endpoints exist"))
                .expect("vertex position");
            let end = body
                .point(topo.edge_end(edge).expect("edge endpoints exist"))
                .expect("vertex position");
            let vs = b.add_vertex(start);
            let ve = b.add_vertex(end);
            if geometry.degenerated {
                let _ = b.add_degenerated_edge(vs, &tolerances);
            } else {
                let _ = b.add_edge_unchecked(
                    geometry.curve.clone(),
                    geometry.range,
                    vs,
                    ve,
                    geometry.tolerance,
                );
            }
        }
    }
    session.set_shape(&args[0], b.build());
    Ok(String::new())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use crate::primitives::pcylinder;

    #[test]
    fn bop_list_round_trips() {
        let mut s = Session::new();
        baddobjects(&mut s, &["a".into(), "ghost".into()]).unwrap();
        baddobjects(&mut s, &["b".into()]).unwrap();
        assert_eq!(s.bop_objects, vec!["a", "ghost", "b"]);
        bclearobjects(&mut s, &[]).unwrap();
        assert!(s.bop_objects.is_empty());
        bcleartools(&mut s, &[]).unwrap();
        // The wrong-arity guards error like the reference's PrintHelp+1.
        assert!(bclearobjects(&mut s, &["x".into()]).is_err());
        assert!(baddobjects(&mut s, &[]).is_err());
    }

    /// The face-face probe on two stacked cylinders' side faces: the
    /// parallel rulers yield no section (the reference's empty report).
    #[test]
    fn bopcurves_parallel_cylinders_report_empty() {
        let mut s = Session::new();
        pcylinder(&mut s, &["c1".into(), "5".into(), "10".into()]).unwrap();
        pcylinder(&mut s, &["c2".into(), "5".into(), "10".into()]).unwrap();
        // Explode each into faces so bopcurves sees face shapes.
        crate::shapes::explode(&mut s, &["c1".into(), "f".into()]).unwrap();
        crate::shapes::explode(&mut s, &["c2".into(), "f".into()]).unwrap();
        let out = bopcurves(&mut s, &["c1_2".into(), "c2_2".into()]).unwrap();
        assert!(out.contains("Tolerance Reached=0"), "{out}");
        assert!(out.contains(" has no 3d curves"), "{out}");
    }

    /// The count line and the stored names on a real section: two
    /// perpendicular cylinders' side faces intersect in curves stored as
    /// `c_1..`.
    #[test]
    fn bopcurves_perpendicular_cylinders_store_names() {
        let mut s = Session::new();
        pcylinder(&mut s, &["c1".into(), "5".into(), "10".into()]).unwrap();
        pcylinder(&mut s, &["c2".into(), "5".into(), "10".into()]).unwrap();
        crate::shapes::explode(&mut s, &["c1".into(), "f".into()]).unwrap();
        crate::shapes::explode(&mut s, &["c2".into(), "f".into()]).unwrap();
        crate::transform::trotate(
            &mut s,
            &[
                "c2_2".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "0".into(),
                "0".into(),
                "90".into(),
            ],
        )
        .unwrap();
        let out = bopcurves(&mut s, &["c1_2".into(), "c2_2".into()]).unwrap();
        assert!(out.contains("curve(s) found."), "{out}");
        let k = 1;
        assert!(s.curve(&format!("c_{k}")).is_some());
    }

    #[test]
    fn bopcurves_rejects_non_faces_and_bad_keys() {
        let mut s = Session::new();
        pcylinder(&mut s, &["c".into(), "5".into(), "10".into()]).unwrap();
        assert!(bopcurves(&mut s, &["c".into(), "c".into()]).is_err());
        crate::shapes::explode(&mut s, &["c".into(), "f".into()]).unwrap();
        assert!(bopcurves(&mut s, &["c_1".into(), "-zz".into()]).is_err());
    }

    #[test]
    fn wire_rewraps_an_edge_body() {
        let mut s = Session::new();
        let a = nalgebra::Point3::new(0.0, 0.0, 0.0);
        let b = nalgebra::Point3::new(4.0, 0.0, 0.0);
        let mut builder = BodyBuilder::new();
        let va = builder.add_vertex(a);
        let vb = builder.add_vertex(b);
        builder
            .add_edge(
                ocad_brep::Curve3::Line(
                    ocad_geom::Line3::try_new(a, nalgebra::Vector3::new(1.0, 0.0, 0.0)).unwrap(),
                ),
                (0.0, 4.0),
                va,
                vb,
                &crate::bodies::t(),
            )
            .unwrap();
        s.set_shape("e", builder.build());
        wire(&mut s, &["w".into(), "e".into()]).unwrap();
        let body = s.shape("w").unwrap();
        assert_eq!(body.topo().len_edges(), 1);
        assert_eq!(body.topo().len_vertices(), 2);
        // The reference's missing-shape error.
        assert!(wire(&mut s, &["w".into(), "nope".into()]).is_err());
    }
}
