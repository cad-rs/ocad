//! DRAW `chamf`: per-edge chamfers with symmetric, two-distance or
//! distance-angle parameters and an optional reference face.

use std::collections::BTreeSet;

use nalgebra::Point3;

use ocad_brep::{Body, Curve3};
use ocad_kernel::precision::LINEAR;
use ocad_modeling::{ChamferRequest, ChamferSpec, chamfer_edges};
use ocad_topo::{FaceId, Loop, Sense};

use crate::bodies::t;
use crate::session::{Session, real};

fn is_edge_shape(body: &Body) -> bool {
    let topo = body.topo();
    topo.len_edges() == 1
        && topo.len_faces() == 0
        && topo.len_shells() == 0
        && topo.len_solids() == 0
}

fn is_face_shape(body: &Body) -> bool {
    let topo = body.topo();
    topo.len_faces() == 1 && topo.len_shells() == 0 && topo.len_solids() == 0
}

fn bare_curve(curve: &Curve3) -> &Curve3 {
    match curve {
        Curve3::Trimmed(trimmed) => bare_curve(&trimmed.basis),
        Curve3::Offset(offset) => bare_curve(&offset.basis),
        other => other,
    }
}

/// Carrier supports match when their kinds agree and their placement does:
/// lines by direction, circles by center/radius/normal, anything else by
/// kind alone (the endpoint check covers position).
fn carriers_match(a: &Curve3, b: &Curve3) -> bool {
    match (bare_curve(a), bare_curve(b)) {
        (Curve3::Line(la), Curve3::Line(lb)) => {
            let da = la.derivative().normalize();
            let db = lb.derivative().normalize();
            da.dot(&db).abs() > 1.0 - 1.0e-7
        }
        (Curve3::Circle(ca), Curve3::Circle(cb)) => {
            let scale = ca.radius().max(1.0);
            (ca.center() - cb.center()).norm() <= 1.0e-6 * scale
                && (ca.radius() - cb.radius()).abs() <= 1.0e-6 * scale
                && ca.normal().cross(&cb.normal()).norm() <= 1.0e-5
        }
        (Curve3::Ellipse(_), Curve3::Ellipse(_))
        | (Curve3::Parabola(_), Curve3::Parabola(_))
        | (Curve3::Hyperbola(_), Curve3::Hyperbola(_))
        | (Curve3::Spline(_), Curve3::Spline(_)) => true,
        _ => false,
    }
}

/// One loop use described without arena indices: the sense, the endpoints
/// and the carrier curve. Sub-shape extraction renumbers edges, so faces
/// must be matched by this signature instead of raw loop ids.
type UseSignature = (Sense, Point3<f64>, Point3<f64>, Curve3);

fn loop_signature(body: &Body, loop_: &Loop) -> Option<Vec<UseSignature>> {
    let topo = body.topo();
    let mut signature = Vec::with_capacity(loop_.uses.len());
    for use_ in &loop_.uses {
        let start = topo
            .edge_start(use_.edge)
            .and_then(|v| body.point(v).ok())?;
        let end = topo.edge_end(use_.edge).and_then(|v| body.point(v).ok())?;
        let curve = body.edge(use_.edge).ok()?.curve.clone();
        signature.push((use_.sense, start, end, curve));
    }
    Some(signature)
}

fn signatures_match(a: &[UseSignature], b: &[UseSignature]) -> bool {
    a.len() == b.len()
        && a.iter().zip(b).all(
            |((sense_a, start_a, end_a, curve_a), (sense_b, start_b, end_b, curve_b))| {
                sense_a == sense_b
                    && (*start_a - *start_b).norm() <= 1.0e-6
                    && (*end_a - *end_b).norm() <= 1.0e-6
                    && carriers_match(curve_a, curve_b)
            },
        )
}

fn find_target_face(body: &Body, face_shape: &Body) -> Option<FaceId> {
    let child = face_shape.face(FaceId(0)).ok()?;
    let child_loops = face_shape.topo().face_loops(FaceId(0))?;
    let child_signature: Vec<Vec<UseSignature>> = child_loops
        .iter()
        .map(|loop_| loop_signature(face_shape, loop_))
        .collect::<Option<_>>()?;
    let topo = body.topo();
    for i in 0..topo.len_faces() as u32 {
        let face = FaceId(i);
        let Ok(geometry) = body.face(face) else {
            continue;
        };
        if geometry.surface != child.surface || geometry.sense != child.sense {
            continue;
        }
        let Some(loops) = topo.face_loops(face) else {
            continue;
        };
        let signature: Vec<Vec<UseSignature>> = loops
            .iter()
            .map(|loop_| loop_signature(body, loop_))
            .collect::<Option<_>>()?;
        if signature.len() == child_signature.len()
            && signature
                .iter()
                .zip(&child_signature)
                .all(|(a, b)| signatures_match(a, b))
        {
            return Some(face);
        }
    }
    None
}

/// `chamf newname shape edge dist [edge face dist1 dist2 | edge face A dist angle] ...`
pub fn chamf(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Ok(" help for chamf : \n   Construction by equal distances from edge          :  chamf newname shape edge dist\n   Construction by two distances from edge            :  chamf newname shape edge face dist1 dist2\n   Construction by distance from edge and given angle :  chamf newname shape edge face A dist angle\n".to_string());
    }
    if args.len() < 4 {
        return Err(String::new());
    }
    let result_name = args[0].clone();
    let Some(target) = session.shape(&args[1]) else {
        return Err(String::new());
    };

    let mut requests: Vec<ChamferRequest> = Vec::new();
    let mut seen_edges = BTreeSet::new();
    let mut i = 2usize;
    while i + 1 < args.len() {
        let Some(edge_shape) = session.shape(&args[i]).filter(is_edge_shape) else {
            return Err(String::new());
        };
        let Some(edge) = crate::blend::find_target_edge(&target, &edge_shape) else {
            return Err(String::new());
        };
        let face_candidate = session.shape(&args[i + 1]).filter(is_face_shape);
        if let Some(face_shape) = face_candidate {
            if i + 3 < args.len() {
                let reference_face = find_target_face(&target, &face_shape);
                let (spec, stride) = if args[i + 2].eq_ignore_ascii_case("A") && i + 4 < args.len()
                {
                    let distance = real(session, &args[i + 3])?;
                    let angle_deg = real(session, &args[i + 4])?;
                    let angle = angle_deg * std::f64::consts::PI / 180.0;
                    let valid = distance.is_finite()
                        && distance > LINEAR
                        && angle.is_finite()
                        && angle > LINEAR
                        && std::f64::consts::FRAC_PI_2 - angle > LINEAR;
                    let spec = valid.then_some(ChamferSpec::DistanceAngle { distance, angle });
                    (spec, 5usize)
                } else {
                    let distance1 = real(session, &args[i + 2])?;
                    let distance2 = real(session, &args[i + 3])?;
                    let valid = distance1.is_finite()
                        && distance1 > LINEAR
                        && distance2.is_finite()
                        && distance2 > LINEAR;
                    let spec = valid.then_some(ChamferSpec::TwoDistances(distance1, distance2));
                    (spec, 4usize)
                };
                if let (Some(spec), Some(face)) = (spec, reference_face) {
                    if seen_edges.insert(edge) {
                        requests.push(ChamferRequest {
                            edge,
                            spec,
                            face: Some(face),
                        });
                    }
                }
                i += stride;
            } else {
                return Err(String::new());
            }
        } else {
            let distance = real(session, &args[i + 1])?;
            if distance.is_finite() && distance > LINEAR && seen_edges.insert(edge) {
                requests.push(ChamferRequest {
                    edge,
                    spec: ChamferSpec::Symmetric(distance),
                    face: None,
                });
            }
            i += 2;
        }
    }
    if requests.is_empty() {
        return Err("No suitable edges to chamfer".to_string());
    }
    let result = chamfer_edges(&target, &requests, &t())
        .map_err(|_| "compute of chamfer failed".to_string())?;
    session.set_shape(&result_name, result);
    Ok(String::new())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::{commands, shapes};
    use ocad_topo::SolidId;

    fn args(words: &[&str]) -> Vec<String> {
        words.iter().map(|word| (*word).to_string()).collect()
    }

    fn edge_named_for_segment(session: &Session, prefix: &str, a: [f64; 3], b: [f64; 3]) -> String {
        for index in 1..=32 {
            let name = format!("{prefix}_{index}");
            let Some(body) = session.shape(&name) else {
                continue;
            };
            let topo = body.topo();
            if topo.len_edges() != 1 {
                continue;
            }
            let edge = ocad_topo::EdgeId(0);
            let start = topo.edge_start(edge).unwrap();
            let end = topo.edge_end(edge).unwrap();
            let p0 = body.point(start).unwrap();
            let p1 = body.point(end).unwrap();
            let pa = nalgebra::Point3::new(a[0], a[1], a[2]);
            let pb = nalgebra::Point3::new(b[0], b[1], b[2]);
            if ((p0 - pa).norm() < 1.0e-8 && (p1 - pb).norm() < 1.0e-8)
                || ((p0 - pb).norm() < 1.0e-8 && (p1 - pa).norm() < 1.0e-8)
            {
                return name;
            }
        }
        panic!("edge {a:?}-{b:?} not found");
    }

    fn volume(session: &Session, name: &str) -> f64 {
        let body = session.shape(name).unwrap();
        ocad_topoalgo::solid_volume(&body, SolidId(0), &t()).unwrap()
    }

    #[test]
    fn chamf_runs_symmetric_and_reference_face_forms() {
        let mut session = Session::new();
        commands::box_cmd(&mut session, &args(&["b", "0", "0", "0", "10", "10", "10"])).unwrap();
        let target = session.shape("b").unwrap();
        session.set_shape("Ed", target);
        shapes::explode(&mut session, &args(&["b", "F"])).unwrap();
        shapes::explode(&mut session, &args(&["Ed", "E"])).unwrap();
        let edge = edge_named_for_segment(&session, "Ed", [0.0, 0.0, 0.0], [0.0, 0.0, 10.0]);
        chamf(&mut session, &args(&["result", "Ed", &edge, "1"])).unwrap();
        assert!((volume(&session, "result") - 995.0).abs() < 1.0e-6);
        // Face b_1 is the x=0 face adjacent to the selected edge.
        chamf(
            &mut session,
            &args(&["result2", "Ed", &edge, "b_1", "1", "2"]),
        )
        .unwrap();
        assert!((volume(&session, "result2") - 990.0).abs() < 1.0e-6);
        assert!(chamf(&mut session, &[]).unwrap().contains("Construction"));
        assert!(chamf(&mut session, &args(&["r"])).is_err());
    }

    #[test]
    fn reference_face_resolves_when_extraction_renumbers_edges() {
        let mut session = Session::new();
        commands::box_cmd(&mut session, &args(&["b", "0", "0", "0", "10", "10", "10"])).unwrap();
        let target = session.shape("b").unwrap();
        session.set_shape("Ed", target);
        shapes::explode(&mut session, &args(&["Ed", "E"])).unwrap();
        shapes::explode(&mut session, &args(&["b", "F"])).unwrap();
        // Extracted face sub-shapes renumber their edges to a compact range;
        // every face of the box must still resolve, including the ones whose
        // original loop ids fall outside that range.
        let target = session.shape("Ed").unwrap();
        for index in 1..=6u32 {
            let name = format!("b_{index}");
            let Some(face_shape) = session.shape(&name) else {
                continue;
            };
            assert_eq!(
                find_target_face(&target, &face_shape),
                Some(ocad_topo::FaceId(index - 1)),
                "reference face {name} did not resolve"
            );
        }
    }
}

#[cfg(test)]
mod probe_tests {
    use super::*;
    use crate::restore;
    use ocad_topo::{EdgeId, FaceId};

    fn args(words: &[&str]) -> Vec<String> {
        words.iter().map(|word| (*word).to_string()).collect()
    }

    // Diagnostic probe (not a regression test): correlates faces between
    // the raw dhdd body and the rim-rebuilt body BY GEOMETRY (plane frame +
    // loop edge endpoints), then diffs the orientation fields on the
    // verified pairs - answering whether the rebuild flips face sense.
    #[test]
    fn probe_reference_all9_result() {
        let Ok(data_dir) = std::env::var("OCCT_DATA_DIR") else {
            panic!("set OCCT_DATA_DIR");
        };
        let mut session = Session::new();
        restore::restore(
            &mut session,
            &args(&[&format!("{data_dir}/brep/CCH_001_dhdd.rle"), "b"]),
        )
        .unwrap();
        let raw = session.shape("b").unwrap();

        // Geometry signature: plane frame (rounded) or cylinder radius +
        // loop edge endpoints sorted.
        fn signature(body: &Body, face: FaceId) -> Option<String> {
            let geometry = body.face(face).ok()?;
            let mut parts = Vec::new();
            match &geometry.surface {
                ocad_brep::Surface::Plane(plane) => {
                    parts.push(format!(
                        "P({:.2},{:.2},{:.2})({:.2},{:.2},{:.2})",
                        plane.origin().x,
                        plane.origin().y,
                        plane.origin().z,
                        plane.normal().x,
                        plane.normal().y,
                        plane.normal().z
                    ));
                }
                ocad_brep::Surface::Cylinder(cylinder) => {
                    parts.push(format!(
                        "C(r{:.2})({:.2},{:.2},{:.2})",
                        cylinder.radius(),
                        cylinder.origin().x,
                        cylinder.origin().y,
                        cylinder.origin().z
                    ));
                }
                ocad_brep::Surface::Cone(_) => parts.push("CONE".to_string()),
                _ => parts.push("?".to_string()),
            }
            let mut endpoints = Vec::new();
            let loops = body.topo().face_loops(face)?;
            for loop_ in loops {
                for use_ in &loop_.uses {
                    let Ok(_) = body.edge(use_.edge) else {
                        continue;
                    };
                    let start = body
                        .point(body.topo().edge_start(use_.edge)?)
                        .ok()?;
                    let end = body.point(body.topo().edge_end(use_.edge)?).ok()?;
                    let (a, b) = if use_.sense.is_forward() {
                        (start, end)
                    } else {
                        (end, start)
                    };
                    endpoints.push(format!(
                        "({:.3},{:.3},{:.3})->({:.3},{:.3},{:.3})",
                        a.x, a.y, a.z, b.x, b.y, b.z
                    ));
                }
            }
            endpoints.sort();
            parts.push(endpoints.join("|"));
            Some(parts.join(" "))
        }

        // Stage 1: blend the circle picks, reproducing the corpus flow.
        let circles: Vec<EdgeId> = (0..raw.topo().len_edges() as u32)
            .map(EdgeId)
            .filter(|&edge| {
                raw.edge(edge)
                    .is_ok_and(|geometry| matches!(geometry.curve, ocad_brep::Curve3::Circle(_)))
            })
            .collect();
        let requests: Vec<ChamferRequest> = circles
            .iter()
            .map(|&edge| ChamferRequest {
                edge,
                spec: ChamferSpec::Symmetric(0.2),
                face: None,
            })
            .collect();
        let after = ocad_modeling::chamfer_edges(&raw, &requests, &t()).unwrap();
        println!(
            "stage1: raw faces {} -> rebuilt faces {}",
            raw.topo().len_faces(),
            after.topo().len_faces()
        );

        let mut raw_sigs = Vec::new();
        for i in 0..raw.topo().len_faces() as u32 {
            let face = FaceId(i);
            if let Some(signature) = signature(&raw, face) {
                raw_sigs.push((signature, face));
            }
        }
        for j in 0..after.topo().len_faces() as u32 {
            let face = FaceId(j);
            let Some(after_signature) = signature(&after, face) else {
                continue;
            };
            // Correlate by the carrier part alone (touched faces keep
            // their carrier but change loops; bands have new carriers).
            let after_carrier = after_signature
                .split_once(" ")
                .map(|(head, _)| head.to_string())
                .unwrap_or_default();
            let matches: Vec<&(String, FaceId)> = raw_sigs
                .iter()
                .filter(|(signature, _)| {
                    signature
                        .split_once(" ")
                        .map(|(head, _)| head == after_carrier)
                        .unwrap_or(false)
                })
                .collect();
            let kind = after_signature
                .split_once(" ")
                .map(|(head, _)| head.to_string())
                .unwrap_or_default();
            match matches.as_slice() {
                [(_raw_signature, raw_face)] => {
                    let raw_face_geometry = raw.face(*raw_face).unwrap();
                    let after_face_geometry = after.face(face).unwrap();
                    let raw_sense = raw_face_geometry.sense;
                    let after_sense = after_face_geometry.sense;
                    let raw_loops = raw.topo().face_loops(*raw_face).unwrap_or_default();
                    let after_loops = after.topo().face_loops(face).unwrap_or_default();
                    let raw_uses: Vec<String> = raw_loops
                        .iter()
                        .flat_map(|loop_| loop_.uses.iter())
                        .map(|use_| format!("{}{}", use_.edge.0, if use_.sense.is_forward() { "F" } else { "R" }))
                        .collect();
                    let after_uses: Vec<String> = after_loops
                        .iter()
                        .flat_map(|loop_| loop_.uses.iter())
                        .map(|use_| format!("{}{}", use_.edge.0, if use_.sense.is_forward() { "F" } else { "R" }))
                        .collect();
                    let flag = if raw_sense != after_sense { " SENSE-FLIP" } else { "" };
                    // Effective geometric normal: carrier normal times the
                    // signed loop area in the carrier's uv - representation
                    // independent.
                    let effective = |body: &Body, face: FaceId| -> Option<[f64; 3]> {
                        let geometry = body.face(face).ok()?;
                        let ocad_brep::Surface::Plane(plane) = &geometry.surface else {
                            return None;
                        };
                        let (u, v, n) = (plane.u_dir(), plane.v_dir(), plane.normal());
                        let mut area2 = 0.0;
                        for loop_ in body.topo().face_loops(face).unwrap_or_default() {
                            let mut ring: Vec<[f64; 2]> = Vec::new();
                            for use_ in &loop_.uses {
                                let Ok(eg) = body.edge(use_.edge) else {
                                    continue;
                                };
                                let (Some(s), Some(e)) =
                                    (body.topo().edge_start(use_.edge), body.topo().edge_end(use_.edge))
                                else {
                                    continue;
                                };
                                let (p0, p1) = (body.point(s).ok()?, body.point(e).ok()?);
                                let (a, b) = if use_.sense.is_forward() { (p0, p1) } else { (p1, p0) };
                                ring.push([(a - plane.origin()).dot(&u), (a - plane.origin()).dot(&v)]);
                                ring.push([(b - plane.origin()).dot(&u), (b - plane.origin()).dot(&v)]);
                            }
                            for w in ring.chunks(2) {
                                if w.len() == 2 {
                                    area2 += w[0][0] * w[1][1] - w[1][0] * w[0][1];
                                }
                            }
                        }
                        let sign = if geometry.sense { 1.0 } else { -1.0 };
                        let scaled = n * (sign * area2.signum());
                        Some([scaled.x, scaled.y, scaled.z])
                    };
                    let raw_effective = effective(&raw, *raw_face);
                    let after_effective = effective(&after, face);
                    let same_normal = match (raw_effective, after_effective) {
                        (Some(a), Some(b)) => {
                            let dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
                            if dot < 0.0 { " NORMAL-FLIP" } else { " normal-ok" }
                        }
                        _ => " ?",
                    };
                    println!(
                        "PAIR raw f{raw_face:?} -> after f{face:?} {kind} sense {raw_sense}->{after_sense}{flag}{same_normal} raw_n={raw_effective:?} after_n={after_effective:?} uses {:?}->{:?}",
                        raw_uses, after_uses
                    );
                }
                [] => println!("NO-PAIR after f{face:?} {kind} (new band face)"),
                _ => println!("AMBIGUOUS after f{face:?} {kind} ({} raw candidates)", matches.len()),
            }
        }
    }
}
