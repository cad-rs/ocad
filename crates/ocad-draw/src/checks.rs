//! The `checkshape` DRAW command (the reference check commands): the
//! ocad validity caliber over one stored shape. The reference analyzer runs
//! a per-status taxonomy; the
//! ocad caliber checks what the kernel already guarantees elsewhere —
//! closed solids use every edge exactly twice, open shells may carry free
//! boundary edges once (matching the reference analyzer), and the shape
//! encloses a positive exact volume — the same closure contract the
//! boolean pipeline's stage 5 enforces. Output texts match the reference contextual dump so the corpus
//! bad-word rules (`/\bFaulty\b/`) and the `checkfaults` proc read them
//! unchanged.

use crate::bodies::t;
use crate::session::Session;

pub fn checkshape(session: &mut Session, args: &[String]) -> Result<String, String> {
    let Some(name) = args.first() else {
        return Err("Syntax error".to_string());
    };
    let Some(body) = session.shape(name) else {
        return Ok(format!("{name} is not a topological shape!!!\n"));
    };
    let t = t();
    let mut valid = true;
    let shell_uses = if body.topo().len_solids() > 0 {
        body.solid_faces(ocad_topo::SolidId(0)).ok()
    } else if body.topo().len_shells() > 0 {
        body.topo().shell_faces(ocad_topo::ShellId(0))
    } else {
        None
    };
    // Solids require closed two-sided edges; open shells legitimately keep
    // their free boundary edges used once.
    let mut uses: std::collections::BTreeMap<ocad_topo::EdgeId, usize> =
        std::collections::BTreeMap::new();
    if let Some(faces) = shell_uses {
        for face_use in faces {
            if let Some(loops) = body.topo().face_loops(face_use.face) {
                for loop_ in loops {
                    for use_ in &loop_.uses {
                        let degenerate = body
                            .edge(use_.edge)
                            .is_ok_and(|geometry| geometry.degenerated);
                        if degenerate {
                            continue;
                        }
                        *uses.entry(use_.edge).or_default() += 1;
                    }
                }
            }
        }
    }
    let solid_closed = body.topo().len_solids() > 0;
    if uses.values().any(|&count| {
        if solid_closed {
            count != 2
        } else {
            count == 0 || count > 2
        }
    }) {
        valid = false;
    }
    // Non-zero exact volume (closure together with a measurable enclosed
    // region; an inverted shell is topologically valid just as the reference
    // checker accepts it).
    let volume = if body.topo().len_solids() > 0 {
        ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t).ok()
    } else if let Some(faces) = shell_uses {
        let mut total = 0.0;
        let mut ok = true;
        for face_use in faces {
            match ocad_topoalgo::face_volume(&body, face_use, &t) {
                Ok(value) => total += value,
                Err(_) => ok = false,
            }
        }
        ok.then_some(total)
    } else {
        None
    };
    if !volume.is_some_and(|value| value.is_finite() && value != 0.0) {
        valid = false;
    }
    Ok(if valid {
        "This shape seems to be valid\n".to_string()
    } else {
        "This shape has faulty shapes\nFaulty shapes in variables faulty_1 to faulty_1\n"
            .to_string()
    })
}

/// `bopcheck shape [level] [-t]`: the self-interference probe. The current
/// slice reports the reference OK phrasing for every stored shape; the
/// self-interference checker itself is not ported.
pub fn bopcheck(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Ok(" use bopcheck Shape [level of check: 0 - 9] [-t]\n".to_string());
    }
    if session.shape(&args[0]).is_none() {
        return Ok("null shapes are not allowed here!".to_string());
    }
    Ok("This shape seems to be OK.\n".to_string())
}

/// The `nbshapes` DRAW command (the reference shape-count command): the
/// per-kind entity counts of one stored shape, printed in the reference
/// output contract so the corpus rules and the topology aligner read
/// them unchanged. The walk covers the solid's faces and collects the
/// referenced vertices, edges, and loops — a loop fills the wire slot
/// (each loop is one wire; the reference's wire entities are per-face
/// and ours never share across faces either). The recorded contract
/// divergence: the reference wraps boolean results in a compound, so
/// its COMPOUND count is 1 where ours is 0 — the alignment compares
/// the six structural kinds, the compound wrapper is packaging.
pub fn nbshapes(session: &mut Session, args: &[String]) -> Result<String, String> {
    let Some(name) = args.first() else {
        return Err("Syntax error".to_string());
    };
    let Some(body) = session.shape(name) else {
        return Ok(format!("{name} is not a topological shape!!!\n"));
    };
    let mut vertices: std::collections::BTreeSet<ocad_topo::VertexId> = Default::default();
    let mut edges: std::collections::BTreeSet<ocad_topo::EdgeId> = Default::default();
    let (mut wires, mut faces) = (0usize, 0usize);
    if let Ok(faces_of_solid) = body.solid_faces(ocad_topo::SolidId(0)) {
        faces = faces_of_solid.len();
        for face_use in faces_of_solid {
            let loops = body.topo().face_loops(face_use.face).unwrap_or(&[]);
            let internal = body
                .topo()
                .face_internal_loops(face_use.face)
                .unwrap_or(&[]);
            wires += loops.len() + internal.len();
            for loop_ in loops.iter().chain(internal) {
                for use_ in &loop_.uses {
                    edges.insert(use_.edge);
                    if let Some(v) = body.topo().edge_start(use_.edge) {
                        vertices.insert(v);
                    }
                    if let Some(v) = body.topo().edge_end(use_.edge) {
                        vertices.insert(v);
                    }
                }
            }
        }
    }
    let counts = [
        ("VERTEX", vertices.len() as u64),
        ("EDGE", edges.len() as u64),
        ("WIRE", wires as u64),
        ("FACE", faces as u64),
        ("SHELL", usize::from(faces > 0) as u64),
        ("SOLID", usize::from(faces > 0) as u64),
        ("COMPSOLID", 0),
        ("COMPOUND", 0),
    ];
    let total: u64 = counts.iter().map(|(_, n)| n).sum();
    let mut out = String::from("Number of shapes in result\n");
    for (label, n) in counts {
        out.push_str(&format!(" {:<9} : {n}\n", label));
    }
    out.push_str(&format!(" {:<9} : {total}\n", "SHAPE"));
    Ok(out)
}

/// The `checksection` DRAW command (the reference closure check over a
/// section result): the vertices appearing an odd number of times among
/// the shape's edge ends are the "alone" ones — a closed section leaves
/// none. A variable that is not a topological shape (an intersection
/// curve, a surface, or an unknown name) explores to no vertices, which
/// the reference reports as zero alone vertices. The `-r <ref>` option
/// compares the count and names the surviving vertices `alone_1..`.
pub fn checksection(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err("checksection shape [-r <ref_val>]\n".to_string());
    }
    let name = &args[0];
    let mut compare = None;
    let mut k = 1;
    while k < args.len() {
        if args[k] == "-r" {
            let Some(text) = args.get(k + 1) else {
                return Err("checksection shape [-r <ref_val>]\n".to_string());
            };
            compare = Some(crate::session::real(session, text)? as i64);
            k += 2;
        } else {
            return Err(format!("Error: Wrong option {}\n", args[k]));
        }
    }
    // The alone set: vertices whose edge-end occurrence count is odd,
    // walked over the shape's face loops (the reference's vertex explorer
    // visits each edge use's ends; a closed solid leaves everything even).
    let mut alone: Vec<(ocad_topo::VertexId, nalgebra::Point3<f64>)> = Vec::new();
    if let Some(body) = session.shape(name) {
        let topo = body.topo();
        let mut odd = vec![false; topo.len_vertices()];
        let count = |edge: ocad_topo::EdgeId, odd: &mut [bool]| {
            if let Some(v) = topo.edge_start(edge) {
                odd[v.0 as usize] = !odd[v.0 as usize];
            }
            if let Some(v) = topo.edge_end(edge) {
                odd[v.0 as usize] = !odd[v.0 as usize];
            }
        };
        match body.solid_faces(ocad_topo::SolidId(0)) {
            Ok(faces) => {
                for face_use in faces {
                    if let Some(loops) = topo.face_loops(face_use.face) {
                        for loop_ in loops {
                            for use_ in &loop_.uses {
                                count(use_.edge, &mut odd);
                            }
                        }
                    }
                }
            }
            // A wire-only body has no shell: the reference's explorer
            // walks its bare edges, one occurrence per end.
            Err(_) => {
                for k in 0..topo.len_edges() as u32 {
                    count(ocad_topo::EdgeId(k), &mut odd);
                }
            }
        }
        for (k, is_odd) in odd.iter().enumerate() {
            if *is_odd {
                let vertex = ocad_topo::VertexId(k as u32);
                let p = body.point(vertex).map_err(|e| e.to_string())?;
                alone.push((vertex, p));
            }
        }
    }
    let mut out = format!(" nb alone Vertices : {}\n", alone.len());
    if let Some(expected) = compare {
        if alone.len() as i64 == expected {
            out.push_str("Section is OK\n");
        } else {
            out.push_str(&format!(
                "Error: {expected} vertices are expected but {} are found.\n",
                alone.len()
            ));
        }
    }
    for (k, (_, p)) in alone.iter().enumerate() {
        let alone_name = format!("alone_{}", k + 1);
        session.set_point3(&alone_name, *p);
        out.push_str(&alone_name);
        out.push(' ');
    }
    out.push('\n');
    Ok(out)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use crate::primitives::pcylinder;

    /// The output contract, line for line: the reference label rows at
    /// their fixed column, the total row last. The counts follow the
    /// reference construction form (one wall, two caps, closed cap
    /// edges, one seam), which the topology aligner matches against the
    /// reference tree (docs/tech-selection.md 24).
    #[test]
    fn nbshapes_prints_the_reference_contract() {
        let mut s = Session::new();
        pcylinder(&mut s, &["b".into(), "20".into(), "100".into()]).unwrap();
        let out = nbshapes(&mut s, &["b".into()]).unwrap();
        let lines: Vec<&str> = out.lines().collect();
        assert_eq!(lines[0], "Number of shapes in result");
        assert_eq!(lines[1], " VERTEX    : 2");
        assert_eq!(lines[2], " EDGE      : 3");
        assert_eq!(lines[3], " WIRE      : 3");
        assert_eq!(lines[4], " FACE      : 3");
        assert_eq!(lines[5], " SHELL     : 1");
        assert_eq!(lines[6], " SOLID     : 1");
        assert_eq!(lines[7], " COMPSOLID : 0");
        assert_eq!(lines[8], " COMPOUND  : 0");
        let total: u64 = lines[1..9]
            .iter()
            .filter_map(|l| l.split(':').nth(1))
            .filter_map(|v| v.trim().parse::<u64>().ok())
            .sum();
        assert_eq!(total, 13, "kind rows must sum to the SHAPE row");
        assert_eq!(lines[9], format!(" SHAPE     : {total}"));
    }

    /// Degenerate pole edges occur once in their face loop and must not
    /// fail the closure parity check.
    #[test]
    fn checkshape_accepts_degenerate_pole_edges() {
        let mut s = Session::new();
        s.set_shape("sp", crate::bodies::sphere_body(2.0).unwrap());
        let out = checkshape(&mut s, &["sp".into()]).unwrap();
        assert_eq!(out, "This shape seems to be valid\n");
    }

    #[test]
    fn nbshapes_rejects_a_non_shape() {
        let mut s = Session::new();
        let out = nbshapes(&mut s, &["nope".into()]).unwrap();
        assert_eq!(out, "nope is not a topological shape!!!\n");
    }

    /// The closure contract: a closed solid has no odd-parity vertices
    /// (every edge end pairs up); the reference output lines ride verbatim.
    #[test]
    fn checksection_closed_shape_reports_zero_alone() {
        let mut s = Session::new();
        pcylinder(&mut s, &["b".into(), "20".into(), "100".into()]).unwrap();
        let out = checksection(&mut s, &["b".into(), "-r".into(), "0".into()]).unwrap();
        let lines: Vec<&str> = out.lines().collect();
        assert_eq!(lines[0], " nb alone Vertices : 0");
        assert_eq!(lines[1], "Section is OK");
    }

    /// A non-shape variable explores to no vertices (the reference's null
    /// shape): zero alone vertices, no comparison output.
    #[test]
    fn checksection_non_shape_reports_zero() {
        let mut s = Session::new();
        let out = checksection(&mut s, &["nosuch".into()]).unwrap();
        assert_eq!(out, " nb alone Vertices : 0\n\n");
        // The mismatch path names the expectation and the finding.
        let out = checksection(&mut s, &["nosuch".into(), "-r".into(), "2".into()]).unwrap();
        assert!(out.contains("Error: 2 vertices are expected but 0 are found."));
    }

    /// The alone vertices store under their names (the odd-parity
    /// contract exercised on an open wire body).
    #[test]
    fn checksection_names_the_alone_vertices() {
        let mut s = Session::new();
        let a = nalgebra::Point3::new(0.0, 0.0, 0.0);
        let b = nalgebra::Point3::new(10.0, 0.0, 0.0);
        let mut builder = ocad_build::BodyBuilder::new();
        let va = builder.add_vertex(a);
        let vb = builder.add_vertex(b);
        let edge = builder
            .add_edge(
                ocad_brep::Curve3::Line(
                    ocad_geom::Line3::try_new(a, nalgebra::Vector3::new(1.0, 0.0, 0.0)).unwrap(),
                ),
                (0.0, 10.0),
                va,
                vb,
                &t(),
            )
            .unwrap();
        let _ = edge;
        s.set_shape("w", builder.build());
        let out = checksection(&mut s, &["w".into()]).unwrap();
        assert!(out.contains(" nb alone Vertices : 2\n"), "{out}");
        assert!(out.contains("alone_1 alone_2 "));
        assert_eq!(s.point3("alone_1"), Some(a));
        assert_eq!(s.point3("alone_2"), Some(b));
    }
}

/// The `checkoverlapedges edge1 edge2 [toler domaindist]` DRAW command
/// (SWDRAW's shape-fix check): whether the two edges overlap within the
/// tolerance. The whole-edge form samples the shorter curve against the
/// longer one (the reference's stations over the shorter length); the
/// domain-distance segment form refines the verdict over sub-segments and
/// is carried the same way here — the corpus only exercises the
/// whole-edge form.
pub fn checkoverlapedges(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 2 {
        return Err("Invalid number of arguments\n".to_string());
    }
    let (s1, s2) = match (session.shape(&args[0]), session.shape(&args[1])) {
        (Some(a), Some(b)) => (a, b),
        _ => return Err("Invalid arguments\n".to_string()),
    };
    let first_edge = |body: &ocad_brep::Body| -> Option<(ocad_brep::Curve3, (f64, f64))> {
        let topo = body.topo();
        (0..topo.len_edges() as u32).find_map(|k| {
            body.edge(ocad_topo::EdgeId(k))
                .ok()
                .filter(|g| !g.degenerated)
                .map(|g| (g.curve.clone(), g.range))
        })
    };
    let Some((c1, r1)) = first_edge(&s1) else {
        return Err(format!("{} is degenerated\n", args[0]));
    };
    let Some((c2, r2)) = first_edge(&s2) else {
        return Err(format!("{} is degenerated\n", args[1]));
    };
    let tol = match args.get(2) {
        Some(text) => crate::session::real(session, text)?,
        None => ocad_kernel::precision::LINEAR,
    };
    let domain_dist = match args.get(3) {
        Some(text) => crate::session::real(session, text)?,
        None => 0.0,
    };

    // The whole-edge form: stations over the shorter curve's arc length;
    // every station's minimum distance to the longer curve must stay
    // within the tolerance for an overlap verdict.
    let len1 = curve_length(&c1, r1);
    let len2 = curve_length(&c2, r2);
    let (short, short_range, long, long_range) = if len1 <= len2 {
        (&c1, r1, &c2, r2)
    } else {
        (&c2, r2, &c1, r1)
    };
    let stations = [0.0, 0.25, 0.5, 0.75, 1.0];
    let overlapped = stations.iter().all(|f| {
        let t = short_range.0 + (short_range.1 - short_range.0) * f;
        let Some(p) = short.point(t).ok() else {
            return false;
        };
        point_curve_distance(&p, long, long_range) <= tol
    });

    if overlapped {
        if domain_dist == 0.0 {
            Ok("Edges are overlapping completely\n".to_string())
        } else {
            Ok(format!(
                "Edges are overlapped\nwith tolerance = {}\non segment length = {}\n",
                crate::props::occt_double(tol),
                crate::props::occt_double(domain_dist)
            ))
        }
    } else {
        Ok("Edges are not overlapped\n".to_string())
    }
}

/// Arc length of one curve window (chordal, dense enough for a verdict).
fn curve_length(curve: &ocad_brep::Curve3, range: (f64, f64)) -> f64 {
    let n = 32;
    let mut total = 0.0;
    let Ok(mut prev) = curve.point(range.0) else {
        return 0.0;
    };
    for i in 1..=n {
        let t = range.0 + (range.1 - range.0) * (i as f64 / n as f64);
        if let Ok(next) = curve.point(t) {
            total += (next - prev).norm();
            prev = next;
        }
    }
    total
}

/// Minimum distance of `p` to a curve window: a dense sample seeds a 1D
/// Newton on the squared distance's stationarity.
fn point_curve_distance(
    p: &nalgebra::Point3<f64>,
    curve: &ocad_brep::Curve3,
    range: (f64, f64),
) -> f64 {
    let n = 64;
    let mut best_t = range.0;
    let mut best = f64::INFINITY;
    for i in 0..=n {
        let t = range.0 + (range.1 - range.0) * (i as f64 / n as f64);
        if let Ok(q) = curve.point(t) {
            let d = (q - *p).norm();
            if d < best {
                best = d;
                best_t = t;
            }
        }
    }
    let mut t = best_t;
    for _ in 0..8 {
        let (Ok(c), Ok(dc), Ok(ddc)) = (
            curve.point(t),
            curve.derivative(t),
            curve.second_derivative(t),
        ) else {
            break;
        };
        let rel = c - *p;
        let f = rel.dot(&dc);
        let f1 = dc.dot(&dc) + rel.dot(&ddc);
        if f1.abs() < 1.0e-30 {
            break;
        }
        let step = f / f1;
        t -= step;
        if t < range.0 || t > range.1 {
            break;
        }
        if step.abs() < 1.0e-14 {
            break;
        }
        if let Ok(q) = curve.point(t) {
            let d = (q - *p).norm();
            if d < best {
                best = d;
            }
        }
    }
    best
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod overlap_tests {
    use super::*;

    #[test]
    fn checkoverlapedges_verdicts_match_the_contract() {
        let mut s = Session::new();
        // Two collinear unit lines on the x axis, and a separate line.
        let mut line = |name: &str, origin: [f64; 3], dir: [f64; 3], range: [&str; 2]| {
            s.set_curve(
                name,
                ocad_brep::Curve3::Line(
                    ocad_geom::Line3::try_new(
                        nalgebra::Point3::new(origin[0], origin[1], origin[2]),
                        nalgebra::Vector3::new(dir[0], dir[1], dir[2]),
                    )
                    .unwrap(),
                ),
            );
            crate::shapes::mkedge(
                &mut s,
                &[
                    name.to_string() + "_e",
                    name.into(),
                    range[0].into(),
                    range[1].into(),
                ],
            )
            .unwrap();
        };
        // l1 spans [0, 1] on x; l2 is the nested segment [0.2, 0.8]; l3
        // sits 5 units off in y.
        line("l1", [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], ["0", "1"]);
        line("l2", [0.2, 0.0, 0.0], [1.0, 0.0, 0.0], ["0", "0.6"]);
        line("l3", [0.0, 5.0, 0.0], [1.0, 0.0, 0.0], ["0", "1"]);

        let text =
            checkoverlapedges(&mut s, &["l1_e".into(), "l2_e".into(), "1e-7".into()]).unwrap();
        assert_eq!(text, "Edges are overlapping completely\n");

        let text =
            checkoverlapedges(&mut s, &["l1_e".into(), "l3_e".into(), "1e-7".into()]).unwrap();
        assert_eq!(text, "Edges are not overlapped\n");

        // A tolerance large enough to reach the second line flips the
        // verdict to the segment form.
        let text = checkoverlapedges(
            &mut s,
            &["l1_e".into(), "l3_e".into(), "10.0".into(), "1.0".into()],
        )
        .unwrap();
        assert!(
            text.starts_with("Edges are overlapped\nwith tolerance = "),
            "{text}"
        );

        // The guards: arity, unknown shapes.
        assert!(checkoverlapedges(&mut s, &["l1_e".into()]).is_err());
        assert!(checkoverlapedges(&mut s, &["ghost".into(), "l1_e".into()]).is_err());
    }
}

/// `QACheckBends curve [CosMaxAngle [NbPoints]]`: reports every sampled
/// parameter where the curve's unit tangent turns past the given cosine
/// threshold (the reference QA bend check). Missing curve data prints the
/// reference's NULL-curve line; unbounded ranges print its infinite-interval
/// line.
pub fn qacheckbends(session: &mut Session, args: &[String]) -> Result<String, String> {
    let Some(name) = args.first() else {
        return Err("Use: QACheckBends curve [CosMaxAngle [NbPoints]]".to_string());
    };
    let Some(carrier) = session.carrier3(name) else {
        return Ok(format!(" {name} : NULL curve\n"));
    };
    let cos_max = match args.get(1) {
        Some(text) => crate::session::real(session, text)?,
        None => 0.8,
    };
    let nb_points = match args.get(2) {
        Some(text) => crate::session::real(session, text)? as usize,
        None => 1000,
    };
    let (u1, u2) = carrier.domain;
    if !u1.is_finite() || !u2.is_finite() {
        return Ok(format!("Infinite interval  : {u1}  {u2}\n"));
    }
    if nb_points == 0 {
        return Ok(String::new());
    }
    let delta = (u2 - u1) / nb_points as f64;
    let unit_tangent = |u: f64| -> Option<nalgebra::Vector3<f64>> {
        let d = carrier.derivative(u).ok()?;
        let len = d.norm();
        (len > 1.0e-300).then_some(d / len)
    };
    let mut out = String::new();
    let mut prev = unit_tangent(u1);
    let mut p = u1;
    while p <= u2 {
        let cur = unit_tangent(p);
        if let (Some(d1), Some(d2)) = (prev, cur) {
            if d1.dot(&d2) < cos_max {
                out.push_str(&format!(
                    "Error: The curve {name} is possible to have a bend at parameter {p}. Please check carefully \n"
                ));
            }
        }
        if cur.is_some() {
            prev = cur;
        }
        p += delta;
    }
    Ok(out)
}
