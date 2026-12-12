//! The `checkshape` DRAW command (the reference check commands): the
//! ocad validity caliber over one stored shape. The reference analyzer runs
//! a per-status taxonomy; the
//! ocad caliber checks what the kernel already guarantees elsewhere —
//! every edge of the shell used exactly twice, and a positive exact
//! volume — the same closure contract the boolean pipeline's stage 5
//! enforces. Output texts match the reference contextual dump so the corpus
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
    // Every edge of the shell used exactly twice (closure).
    let mut uses: std::collections::BTreeMap<ocad_topo::EdgeId, usize> =
        std::collections::BTreeMap::new();
    if let Ok(faces) = body.solid_faces(ocad_topo::SolidId(0)) {
        for face_use in faces {
            if let Some(loops) = body.topo().face_loops(face_use.face) {
                for loop_ in loops {
                    for use_ in &loop_.uses {
                        *uses.entry(use_.edge).or_default() += 1;
                    }
                }
            }
        }
    }
    if uses.values().any(|&count| count != 2) {
        valid = false;
    }
    // Positive exact volume (orientation + closure together).
    match ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t) {
        Ok(volume) if volume > 0.0 => {}
        _ => valid = false,
    }
    Ok(if valid {
        "This shape seems to be valid\n".to_string()
    } else {
        "This shape has faulty shapes\nFaulty shapes in variables faulty_1 to faulty_1\n"
            .to_string()
    })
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
            if let Some(loops) = body.topo().face_loops(face_use.face) {
                wires += loops.len();
                for loop_ in loops {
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

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use crate::primitives::pcylinder;

    /// The output contract, line for line: the reference label rows at
    /// their fixed column, the total row last. The counts themselves are
    /// the current loader-form construction (two half walls, two caps)
    /// — the topology alignment against the reference counts is the
    /// next slice's business (docs/tech-selection.md 24).
    #[test]
    fn nbshapes_prints_the_reference_contract() {
        let mut s = Session::new();
        pcylinder(&mut s, &["b".into(), "20".into(), "100".into()]).unwrap();
        let out = nbshapes(&mut s, &["b".into()]).unwrap();
        let lines: Vec<&str> = out.lines().collect();
        assert_eq!(lines[0], "Number of shapes in result");
        assert_eq!(lines[1], " VERTEX    : 4");
        assert_eq!(lines[2], " EDGE      : 6");
        assert_eq!(lines[3], " WIRE      : 4");
        assert_eq!(lines[4], " FACE      : 4");
        assert_eq!(lines[5], " SHELL     : 1");
        assert_eq!(lines[6], " SOLID     : 1");
        assert_eq!(lines[7], " COMPSOLID : 0");
        assert_eq!(lines[8], " COMPOUND  : 0");
        assert_eq!(lines[9], " SHAPE     : 20");
        let total: u64 = lines[1..9]
            .iter()
            .filter_map(|l| l.split(':').nth(1))
            .filter_map(|v| v.trim().parse::<u64>().ok())
            .sum();
        assert_eq!(total, 20, "kind rows must sum to the SHAPE row");
        assert_eq!(lines[9], format!(" SHAPE     : {total}"));
    }

    #[test]
    fn nbshapes_rejects_a_non_shape() {
        let mut s = Session::new();
        let out = nbshapes(&mut s, &["nope".into()]).unwrap();
        assert_eq!(out, "nope is not a topological shape!!!\n");
    }
}
