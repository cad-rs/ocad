//! The reference direct boolean operations over the ocad kernel: `bcommon`
//! / `bfuse` / `bcut result s1 s2` (the reference BOP command library's
//! `bsmt` dispatch arms; the two-stage `bop` family and the section/
//! curves consumers follow once the kernel hosts them).
//!
//! Failure semantics follow OCCT: a wrong argument count prints the usage
//! hint and leaves the result name unset; a null operand name answers
//! OCCT's own null text.

use crate::bodies::t;
use crate::session::Session;

pub fn bcommon(session: &mut Session, args: &[String]) -> Result<String, String> {
    direct(session, args, ocad_modeling::BoolOp::Common, "bcommon")
}

pub fn bfuse(session: &mut Session, args: &[String]) -> Result<String, String> {
    direct(session, args, ocad_modeling::BoolOp::Fuse, "bfuse")
}

pub fn bcut(session: &mut Session, args: &[String]) -> Result<String, String> {
    direct(session, args, ocad_modeling::BoolOp::Cut, "bcut")
}

fn direct(
    session: &mut Session,
    args: &[String],
    op: ocad_modeling::BoolOp,
    word: &str,
) -> Result<String, String> {
    if args.len() != 3 {
        return Err(format!("use {word} result shape1 shape2"));
    }
    let Some(a) = session.shape(&args[1]) else {
        return Err("null shapes are not allowed".to_string());
    };
    let Some(b) = session.shape(&args[2]) else {
        return Err("null shapes are not allowed".to_string());
    };
    let occurrence = if op == ocad_modeling::BoolOp::Fuse
        && session.is_wire_shape(&args[1])
        && session.is_wire_shape(&args[2])
    {
        Some(crate::props::length_of(&a)? + crate::props::length_of(&b)?)
    } else {
        None
    };
    let result =
        ocad_modeling::boolean_with_builder(op, &a, &b, &t()).map_err(|e| format!("{e}"))?;
    session.set_shape(&args[0], result);
    if let Some(length) = occurrence {
        session.set_length_override(&args[0], length);
    }
    Ok(String::new())
}

/// `bop s1 s2`: stores the operand pair for the staged builders. OCCT runs
/// the PaveFiller here; the ocad pipeline intersects inside its own build
/// step, so storing the names is the whole stage (the reference stage
/// handler).
pub fn bop(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 2 {
        return Ok(" use bop s1 s2 \n".to_string());
    }
    if session.shape(&args[0]).is_none() || session.shape(&args[1]).is_none() {
        return Ok(" null shapes are not allowed \n".to_string());
    }
    session.bop_pair = Some((args[0].clone(), args[1].clone()));
    Ok(String::new())
}

/// The staged builder behind `bopcommon` / `bopfuse` / `bopcut` / `boptuc`
/// (the reference `bopsmt` handler): the result shape goes to a[0].
/// `boptuc` is CUT21 — the tool subtracted from the object.
pub fn bopsmt(
    session: &mut Session,
    args: &[String],
    op: ocad_modeling::BoolOp,
    swapped: bool,
) -> Result<String, String> {
    if args.is_empty() {
        return Ok(" use bopsmt r \n".to_string());
    }
    let Some((first, second)) = session.bop_pair.clone() else {
        return Ok(" prepare PaveFiller first \n".to_string());
    };
    let (a_name, b_name) = if swapped {
        (second, first)
    } else {
        (first, second)
    };
    let Some(a) = session.shape(&a_name) else {
        return Ok(" null shapes are not allowed \n".to_string());
    };
    let Some(b) = session.shape(&b_name) else {
        return Ok(" null shapes are not allowed \n".to_string());
    };
    let occurrence = if op == ocad_modeling::BoolOp::Fuse
        && session.is_wire_shape(&a_name)
        && session.is_wire_shape(&b_name)
    {
        Some(crate::props::length_of(&a)? + crate::props::length_of(&b)?)
    } else {
        None
    };
    let result =
        ocad_modeling::boolean_with_builder(op, &a, &b, &t()).map_err(|e| format!("{e}"))?;
    session.set_shape(&args[0], result);
    if let Some(length) = occurrence {
        session.set_length_override(&args[0], length);
    }
    Ok(String::new())
}

pub fn bopcommon(session: &mut Session, args: &[String]) -> Result<String, String> {
    bopsmt(session, args, ocad_modeling::BoolOp::Common, false)
}

pub fn bopfuse(session: &mut Session, args: &[String]) -> Result<String, String> {
    bopsmt(session, args, ocad_modeling::BoolOp::Fuse, false)
}

pub fn bopcut(session: &mut Session, args: &[String]) -> Result<String, String> {
    bopsmt(session, args, ocad_modeling::BoolOp::Cut, false)
}

/// CUT21: the tool minus the object — the operands swap.
pub fn boptuc(session: &mut Session, args: &[String]) -> Result<String, String> {
    bopsmt(session, args, ocad_modeling::BoolOp::Cut, true)
}

/// `bopsection result`: the section curves of the operands stored by `bop`.
pub fn bopsection(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Ok(" use bopsection r\n".to_string());
    }
    let Some((first, second)) = session.bop_pair.clone() else {
        return Ok(" prepare PaveFiller first\n".to_string());
    };
    let Some(a) = session.shape(&first) else {
        return Ok(" null shapes are not allowed \n".to_string());
    };
    let Some(b) = session.shape(&second) else {
        return Ok(" null shapes are not allowed \n".to_string());
    };
    let result = ocad_modeling::section_with_builder(&a, &b, &t()).map_err(|e| format!("{e}"))?;
    session.set_shape(&args[0], result);
    Ok(String::new())
}

/// Multi-operand boolean operation kind used by the BOPTest consumers.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum MultiOp {
    Common,
    Fuse,
    Cut,
    Cut21,
    Section,
}

fn fuse_list(items: &[ocad_brep::Body]) -> Result<Option<ocad_brep::Body>, String> {
    let mut iter = items.iter();
    let Some(first) = iter.next() else {
        return Ok(None);
    };
    let mut result = first.clone();
    for next in iter {
        result =
            ocad_modeling::boolean_with_builder(ocad_modeling::BoolOp::Fuse, &result, next, &t())
                .map_err(|e| format!("{e}"))?;
    }
    Ok(Some(result))
}

fn common_list(items: &[ocad_brep::Body]) -> Result<Option<ocad_brep::Body>, String> {
    let mut iter = items.iter();
    let Some(first) = iter.next() else {
        return Ok(None);
    };
    let mut result = first.clone();
    for next in iter {
        result =
            ocad_modeling::boolean_with_builder(ocad_modeling::BoolOp::Common, &result, next, &t())
                .map_err(|e| format!("{e}"))?;
    }
    Ok(Some(result))
}

fn cut_list(
    mut result: ocad_brep::Body,
    tools: &[ocad_brep::Body],
) -> Result<ocad_brep::Body, String> {
    for tool in tools {
        result =
            ocad_modeling::boolean_with_builder(ocad_modeling::BoolOp::Cut, &result, tool, &t())
                .map_err(|e| format!("{e}"))?;
    }
    Ok(result)
}

/// Applies a Boolean operation over the BOPTest object/tool lists.
pub(crate) fn boolean_many(
    op: MultiOp,
    objects: &[ocad_brep::Body],
    tools: &[ocad_brep::Body],
) -> Result<ocad_brep::Body, String> {
    match op {
        MultiOp::Fuse => {
            let all: Vec<_> = objects.iter().chain(tools).cloned().collect();
            Ok(fuse_list(&all)?.unwrap_or_default())
        }
        MultiOp::Common => {
            if objects.is_empty() || tools.is_empty() {
                let all: Vec<_> = objects.iter().chain(tools).cloned().collect();
                return Ok(common_list(&all)?.unwrap_or_default());
            }
            let objects_union = fuse_list(objects)?.unwrap_or_default();
            let tools_union = fuse_list(tools)?.unwrap_or_default();
            ocad_modeling::boolean_with_builder(
                ocad_modeling::BoolOp::Common,
                &objects_union,
                &tools_union,
                &t(),
            )
            .map_err(|e| format!("{e}"))
        }
        MultiOp::Cut => match fuse_list(objects)? {
            Some(base) => cut_list(base, tools),
            None => Ok(ocad_brep::Body::new()),
        },
        MultiOp::Cut21 => match fuse_list(tools)? {
            Some(base) => cut_list(base, objects),
            None => Ok(ocad_brep::Body::new()),
        },
        MultiOp::Section => {
            if let (Some(a), Some(b)) = (objects.first(), tools.first()) {
                ocad_modeling::section_with_builder(a, b, &t()).map_err(|e| format!("{e}"))
            } else {
                Ok(ocad_brep::Body::new())
            }
        }
    }
}

// ---------------------------------------------------------------------------
// bsection
// ---------------------------------------------------------------------------

/// `bsection result s1 s2 [-n2d/-n2d1/-n2d2] [-na] [tol]` — the section
/// operation: the two shapes' intersection curves as a body of edges with
/// extremity vertices, endpoints that coincide welded into shared
/// vertices (so a closed section leaves no alone vertex).
///
/// The face-face form runs the same solve as `bopcurves`; the flag tail
/// (2d-curve suppression, approximation) is consumed for contract parity.
/// The recorded divergence: the reference's downstream merger collapses
/// abutting curve pieces of one underlying curve into single edges; the
/// ocad body keeps one edge per piece (the corpus checks count the
/// vertices' parity and the total length, both merge-invariant).
pub fn bsection(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 3 {
        return Ok("use bsection r s1 s2 [-n2d/-n2d1/-n2d2] [-na] [tol]\n".to_string());
    }
    let (a_s1, a_s2) = match (session.shape(&args[1]), session.shape(&args[2])) {
        (Some(a), Some(b)) => (a, b),
        _ => return Ok(" Null shapes are not allowed \n".to_string()),
    };
    if a_s1.topo().len_faces() != 1 || a_s2.topo().len_faces() != 1 {
        let result = ocad_modeling::section_with_builder(&a_s1, &a_s2, &t())
            .map_err(|e| format!("bsection: {e}"))?;
        session.set_shape(&args[0], result);
        return Ok(String::new());
    }
    // The face-pair solver can also handle a single-face pair; prefer its
    // trimmed result when the face/face stage produced section curves,
    // otherwise keep the direct surface-pair solver below.
    if let Ok((result, from_ff)) = ocad_modeling::section_with_builder_ff(&a_s1, &a_s2, &t())
        && from_ff
        && result.topo().len_edges() > 0
    {
        session.set_shape(&args[0], result);
        return Ok(String::new());
    }
    // The flag tail: every token is consumed silently (the approximation
    // and pcurve flags have no ocad carrier effect yet).
    let face_surface = |body: &ocad_brep::Body| -> crate::session::CarrierSurface {
        let geometry = body
            .face(ocad_topo::FaceId(0))
            .expect("one face checked above");
        crate::session::CarrierSurface {
            surface: geometry.surface.clone(),
            window: Some(crate::boptest::face_uv_window(body)),
            face_window: true,
        }
    };
    let carrier1 = face_surface(&a_s1);
    let carrier2 = face_surface(&a_s2);
    let app_tol = 1.0e-7;
    let curves = match crate::intersect::pair_result(&carrier1, &carrier2, app_tol)? {
        ocad_geomalgo::SurfacePairResult::Curves(curves) => curves,
        ocad_geomalgo::SurfacePairResult::Mixed { curves, .. } => curves,
        _ => Vec::new(),
    };
    let pieces = crate::intersect::clip_to_windows(&curves, &carrier1, &carrier2);
    let mut b = ocad_build::BodyBuilder::new();
    // The welded vertex table: endpoints within the weld tolerance share
    // one vertex (the reference's section vertex sewing).
    let weld_tol = ocad_kernel::precision::LINEAR * 10.0;
    let mut welded: Vec<(nalgebra::Point3<f64>, ocad_topo::VertexId)> = Vec::new();
    let vertex_at = |b: &mut ocad_build::BodyBuilder,
                     welded: &mut Vec<(nalgebra::Point3<f64>, ocad_topo::VertexId)>,
                     p: nalgebra::Point3<f64>|
     -> ocad_topo::VertexId {
        for (q, v) in welded.iter() {
            if (*q - p).norm() <= weld_tol {
                return *v;
            }
        }
        let v = b.add_vertex(p);
        welded.push((p, v));
        v
    };
    for piece in &pieces {
        let curve = crate::intersect::as_piece_curve(piece);
        let p_start = curve.point(piece.first).unwrap_or_default();
        let p_end = curve.point(piece.last).unwrap_or_default();
        let vs = vertex_at(&mut b, &mut welded, p_start);
        let ve = vertex_at(&mut b, &mut welded, p_end);
        b.add_edge_unchecked(curve, (piece.first, piece.last), vs, ve, weld_tol)
            .map_err(|e| format!("bsection: {e}"))?;
    }
    let mut body = b.build();
    if body.topo().len_edges() == 0
        && let Ok(result) = ocad_modeling::section_with_builder(&a_s1, &a_s2, &t())
        && result.topo().len_edges() > 0
    {
        body = result;
    }
    session.set_shape(&args[0], body);
    Ok(String::new())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::commands::box_cmd;

    /// The rcad booleans.rs anchors on the same two-box placement
    /// (`box b 0 0 0 10 10 10` x `box c 5 5 5 10 10 10`): fuse 1875, cut
    /// 875, common 125 — the arithmetic identity a boolean grid is built
    /// from.
    #[test]
    fn two_box_operations_match_the_anchor_identities() {
        let mut s = Session::new();
        box_cmd(
            &mut s,
            &[
                "b".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "10".into(),
                "10".into(),
                "10".into(),
            ],
        )
        .unwrap();
        box_cmd(
            &mut s,
            &[
                "c".into(),
                "5".into(),
                "5".into(),
                "5".into(),
                "10".into(),
                "10".into(),
                "10".into(),
            ],
        )
        .unwrap();
        bfuse(&mut s, &["f".into(), "b".into(), "c".into()]).unwrap();
        bcut(&mut s, &["k".into(), "b".into(), "c".into()]).unwrap();
        bcommon(&mut s, &["m".into(), "b".into(), "c".into()]).unwrap();
        let mass = |name: &str| {
            ocad_topoalgo::solid_volume(&s.shape(name).unwrap(), ocad_topo::SolidId(0), &t())
                .unwrap()
        };
        assert!((mass("f") - 1875.0).abs() < 1e-9, "{}", mass("f"));
        assert!((mass("k") - 875.0).abs() < 1e-9, "{}", mass("k"));
        assert!((mass("m") - 125.0).abs() < 1e-9, "{}", mass("m"));
    }

    #[test]
    fn bopsection_returns_the_common_boundary() {
        let mut s = Session::new();
        box_cmd(
            &mut s,
            &[
                "b".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "10".into(),
                "10".into(),
                "10".into(),
            ],
        )
        .unwrap();
        box_cmd(
            &mut s,
            &[
                "c".into(),
                "0".into(),
                "0".into(),
                "5".into(),
                "10".into(),
                "10".into(),
                "10".into(),
            ],
        )
        .unwrap();
        bop(&mut s, &["b".into(), "c".into()]).unwrap();
        bopsection(&mut s, &["sec".into()]).unwrap();
        let body = s.shape("sec").unwrap();
        assert_eq!(body.topo().len_faces(), 0);
        assert!(body.topo().len_edges() >= 4);
        let mut length = 0.0;
        for k in 0..body.topo().len_edges() as u32 {
            let geometry = body.edge(ocad_topo::EdgeId(k)).unwrap();
            let (a, b) = geometry.range;
            let n = 32usize;
            let h = (b - a) / n as f64;
            let mut sum = 0.0;
            for i in 0..=n {
                let t = a + h * i as f64;
                let speed = geometry
                    .curve
                    .derivative(t)
                    .map(|d| d.norm())
                    .unwrap_or(0.0);
                let w = if i == 0 || i == n {
                    1.0
                } else if i % 2 == 1 {
                    4.0
                } else {
                    2.0
                };
                sum += w * speed;
            }
            length += sum * h / 3.0;
        }
        assert!(length > 0.0 && length.is_finite(), "{length}");
    }

    /// A fuse chain whose intermediate result carries two disjoint solids
    /// must keep every component when the next operand bridges them.
    #[test]
    fn multi_solid_fuse_chain_keeps_bridged_components() {
        let mut s = Session::new();
        for args in [
            vec!["b1", "40", "10", "10"],
            vec!["b2", "0", "0", "30", "40", "10", "10"],
            vec!["b3", "10", "10", "40"],
            vec!["b4", "30", "0", "0", "10", "10", "40"],
        ] {
            box_cmd(
                &mut s,
                &args.iter().map(|v| v.to_string()).collect::<Vec<_>>(),
            )
            .unwrap();
        }
        bfuse(&mut s, &["ab".into(), "b1".into(), "b2".into()]).unwrap();
        bfuse(&mut s, &["abc".into(), "ab".into(), "b3".into()]).unwrap();
        bfuse(&mut s, &["all".into(), "abc".into(), "b4".into()]).unwrap();
        let body = s.shape("all").unwrap();
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t()).unwrap();
        let area = ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &t()).unwrap();
        assert!((volume - 12000.0).abs() < 1.0e-6, "volume={volume}");
        assert!((area - 4800.0).abs() < 1.0e-6, "area={area}");
        assert_eq!(body.topo().len_faces(), 32);
    }

    /// The multi-operand Common uses the union of each operand group, as
    /// the reference `BuildBOP` does for the objects and tools groups.
    #[test]
    fn multi_operand_common_intersects_group_unions() {
        let mut s = Session::new();
        for args in [
            vec!["b1", "40", "10", "10"],
            vec!["b2", "0", "0", "30", "40", "10", "10"],
            vec!["b3", "10", "10", "40"],
            vec!["b4", "30", "0", "0", "10", "10", "40"],
        ] {
            box_cmd(
                &mut s,
                &args.iter().map(|v| v.to_string()).collect::<Vec<_>>(),
            )
            .unwrap();
        }
        let objects = [s.shape("b1").unwrap(), s.shape("b2").unwrap()];
        let tools = [s.shape("b3").unwrap(), s.shape("b4").unwrap()];
        let result = boolean_many(MultiOp::Common, &objects, &tools).unwrap();
        let mut volume = 0.0;
        let mut area = 0.0;
        for index in 0..result.topo().len_solids() as u32 {
            let solid = ocad_topo::SolidId(index);
            volume += ocad_topoalgo::solid_volume(&result, solid, &t()).unwrap();
            area += ocad_topoalgo::solid_area(&result, solid, &t()).unwrap();
        }
        assert!((volume - 4000.0).abs() < 1.0e-6, "volume={volume}");
        assert!((area - 2400.0).abs() < 1.0e-6, "area={area}");
    }

    /// A cylinder and a sphere tangent along the top rim: the section is
    /// the full rim circle, including the boundary pieces.
    #[test]
    fn tangent_cylinder_sphere_bopsection_keeps_the_full_circle() {
        let mut s = Session::new();
        crate::primitives::pcylinder(&mut s, &["cyl".into(), "4".into(), "8".into()]).unwrap();
        crate::shapes::psphere(&mut s, &["sph".into(), "4".into()]).unwrap();
        crate::transform::ttranslate(&mut s, &["sph".into(), "0".into(), "0".into(), "8".into()])
            .unwrap();
        bop(&mut s, &["cyl".into(), "sph".into()]).unwrap();
        bopsection(&mut s, &["sec".into()]).unwrap();
        let body = s.shape("sec").unwrap();
        let length = crate::props::length_of(&body).unwrap();
        let expected = 8.0 * std::f64::consts::PI;
        assert!((length - expected).abs() < 1.0e-6, "length={length}");
    }

    #[test]
    fn failures_leave_the_result_unset() {
        let mut s = Session::new();
        box_cmd(&mut s, &["b".into(), "1".into(), "1".into(), "1".into()]).unwrap();
        // A wrong arity answers the usage hint.
        assert_eq!(
            bfuse(&mut s, &["f".into(), "b".into()]).unwrap_err(),
            "use bfuse result shape1 shape2"
        );
        assert!(s.shape("f").is_none());
        // An unknown name is OCCT's null-operand text.
        assert_eq!(
            bcut(&mut s, &["k".into(), "nosuch".into(), "b".into()]).unwrap_err(),
            "null shapes are not allowed"
        );
        assert!(s.shape("k").is_none());
    }
}
