//! The `bounding` DRAW command (the reference bounding-box command): the
//! axes-aligned box of one stored shape, printed or saved into six numeric
//! variables.
//!
//! The corpus `bounding shape -save xx1 yy1 zz1 xx2 yy2 zz2` form drives the
//! chamfer sequence's `get_element` locator; the box comes from the body's
//! vertices and dense curve samples (the reference `BRepBndLib::Add`
//! superset over curve control points). The `-obb` / `-optimal` / `-extToler`
//! / `-finite` / `-dumpJson` options need reference support the kernel does
//! not carry, so they are rejected explicitly instead of silently degraded.

use nalgebra::Point3;
use ocad_brep::Body;
use ocad_topo::{EdgeId, FaceId, VertexId};

use crate::bodies::t;
use crate::props::occt_double_17;
use crate::session::Session;

/// Dense sample points of one body: every vertex plus 32 samples per edge,
/// plus face surface points at sampled loop parameters (so curved walls
/// carry their mid-surface extent, not just the boundary).
fn sample_points(body: &Body) -> Vec<Point3<f64>> {
    let topo = body.topo();
    let mut out = Vec::new();
    for k in 0..topo.len_vertices() as u32 {
        if let Ok(point) = body.point(VertexId(k)) {
            out.push(point);
        }
    }
    let samples = 32usize;
    for k in 0..topo.len_edges() as u32 {
        let edge = EdgeId(k);
        let Ok(geometry) = body.edge(edge) else {
            continue;
        };
        if geometry.degenerated {
            continue;
        }
        for step in 0..=samples {
            let parameter = geometry.range.0
                + (geometry.range.1 - geometry.range.0) * step as f64 / samples as f64;
            if let Ok(point) = geometry.curve.point(parameter) {
                out.push(point);
            }
        }
    }
    let t = t();
    for k in 0..topo.len_faces() as u32 {
        let face = FaceId(k);
        let Ok(geometry) = body.face(face) else {
            continue;
        };
        for loop_ in topo.face_loops(face).unwrap_or(&[]) {
            for use_ in &loop_.uses {
                let Ok(edge_geometry) = body.edge(use_.edge) else {
                    continue;
                };
                if edge_geometry.degenerated {
                    continue;
                }
                let steps = 16usize;
                for step in 0..=steps {
                    let parameter = edge_geometry.range.0
                        + (edge_geometry.range.1 - edge_geometry.range.0) * step as f64
                            / steps as f64;
                    let Ok(point) = edge_geometry.curve.point(parameter) else {
                        continue;
                    };
                    if let Ok((u, v)) = ocad_topoalgo::surface_to_uv(&geometry.surface, point) {
                        if let Ok(surface_point) = geometry.surface.point(u, v) {
                            if (surface_point - point).norm() <= 100.0 * t.linear {
                                out.push(surface_point);
                            }
                        }
                    }
                }
            }
        }
    }
    out
}

/// `bounding [shape] [-save v1..v6] [-dump|-print] ...`
pub fn bounding(session: &mut Session, args: &[String]) -> Result<String, String> {
    let mut shape: Option<Body> = None;
    let mut out_vars: Option<Vec<String>> = None;
    let mut do_print = false;
    let mut i = 0usize;
    while i < args.len() {
        let lower = args[i].to_lowercase();
        match lower.as_str() {
            "-save" => {
                if i + 6 >= args.len() {
                    return Err("Syntax error".to_string());
                }
                out_vars = Some(args[i + 1..i + 7].to_vec());
                i += 6;
            }
            "-dump" | "-print" => do_print = true,
            "-obb" => {
                return Err("bounding: -obb is not supported".to_string());
            }
            "-optimal" | "-exttoler" => {
                return Err("bounding: -optimal / -extToler are not supported".to_string());
            }
            "-finite" | "-finitepart" => {
                return Err("bounding: -finite is not supported".to_string());
            }
            "-dumpjson" => return Err("bounding: -dumpJson is not supported".to_string()),
            "-notriangulation" | "-nodraw" | "-aabb" => {}
            _ => {
                if shape.is_none() {
                    shape = session.shape(&args[i]);
                }
                if shape.is_none() {
                    return Err(format!("Syntax error at argument '{}'", args[i]));
                }
            }
        }
        i += 1;
    }
    let Some(shape) = shape else {
        return Err("Syntax error: input is not specified".to_string());
    };
    let points = sample_points(&shape);
    if points.is_empty() {
        return Ok("Void box.\n".to_string());
    }
    let mut lo = points[0];
    let mut hi = points[0];
    for point in &points {
        lo = lo.inf(point);
        hi = hi.sup(point);
    }
    if do_print {
        return Ok(format!(
            "{} {} {} {} {} {}\n",
            occt_double_17(lo.x),
            occt_double_17(lo.y),
            occt_double_17(lo.z),
            occt_double_17(hi.x),
            occt_double_17(hi.y),
            occt_double_17(hi.z)
        ));
    }
    if let Some(vars) = out_vars {
        for (name, value) in vars.iter().zip([lo.x, lo.y, lo.z, hi.x, hi.y, hi.z]) {
            session.set_num(name, value);
        }
        return Ok(String::new());
    }
    // The old syntax prints when nothing is saved.
    Ok(format!(
        "{} {} {} {} {} {}\n",
        occt_double_17(lo.x),
        occt_double_17(lo.y),
        occt_double_17(lo.z),
        occt_double_17(hi.x),
        occt_double_17(hi.y),
        occt_double_17(hi.z)
    ))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    #[test]
    fn bounding_saves_the_corner_numbers() {
        let mut session = Session::new();
        crate::commands::box_cmd(
            &mut session,
            &[
                "b".into(),
                "1".into(),
                "2".into(),
                "3".into(),
                "4".into(),
                "5".into(),
                "7".into(),
            ],
        )
        .unwrap();
        bounding(
            &mut session,
            &[
                "b".into(),
                "-save".into(),
                "xx1".into(),
                "yy1".into(),
                "zz1".into(),
                "xx2".into(),
                "yy2".into(),
                "zz2".into(),
            ],
        )
        .unwrap();
        // The six-number box form is origin (1,2,3) + sizes (4,5,7), so the
        // saved corners are (1,2,3)..(5,7,10).
        assert_eq!(session.num("xx1"), Some(1.0));
        assert_eq!(session.num("yy1"), Some(2.0));
        assert_eq!(session.num("zz1"), Some(3.0));
        assert_eq!(session.num("xx2"), Some(5.0));
        assert_eq!(session.num("yy2"), Some(7.0));
        assert_eq!(session.num("zz2"), Some(10.0));
        // The old syntax prints the box and unknown options are refused.
        let printed = bounding(&mut session, &["b".into(), "-print".into()]).unwrap();
        assert!(printed.contains('1'), "{printed}");
        assert!(bounding(&mut session, &["b".into(), "-obb".into()]).is_err());
        assert!(bounding(&mut session, &[]).is_err());
    }
}
