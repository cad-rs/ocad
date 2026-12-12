//! The `checkshape` DRAW command (BRepTest_CheckCommands.cxx L1048): the
//! ocad validity caliber over one stored shape. OCCT's analyzer runs a
//! per-status taxonomy (BRepCheck_Analyzer + BRepCheck_Status.hxx); the
//! ocad caliber checks what the kernel already guarantees elsewhere —
//! every edge of the shell used exactly twice, and a positive exact
//! volume — the same closure contract the boolean pipeline's stage 5
//! enforces. Output texts match the OCCT contextual dump so the corpus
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
