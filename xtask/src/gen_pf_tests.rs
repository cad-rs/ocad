//! Generates the staged PaveFiller expectation tables
//! (`crates/ocad-topoalgo/tests/pf_stage_expect.rs`) from the collected
//! phase reference JSON. The generated file carries, per case and stage,
//! the fine-grained DS expectations — counts, vertex table, per-face
//! info, per-edge pave-block counts, and the decoded per-pair
//! interference indices — as static data, in the reference test's
//! generated-tables form (rcad-pro `tools/gen_pavefiller_tests.py`
//! shape; provenance in tech-selection §27.9).

use serde_json::Value;
use std::fs;

/// One operand kind's BOPDS block layout: block size plus the
/// vertex/edge/face offsets with their source ordinals (the prim
/// construction contract, tech-selection §27).
struct Layout {
    size: usize,
    vertices: &'static [(usize, usize)],
    edges: &'static [(usize, usize)],
    faces: &'static [(usize, usize)],
}

const BOX: Layout = Layout {
    size: 34,
    vertices: &[
        (5, 0),
        (6, 1),
        (8, 2),
        (10, 3),
        (15, 4),
        (16, 5),
        (18, 6),
        (20, 7),
    ],
    edges: &[
        (4, 0),
        (7, 1),
        (9, 2),
        (11, 3),
        (14, 4),
        (17, 5),
        (19, 6),
        (21, 7),
        (24, 8),
        (25, 9),
        (28, 10),
        (29, 11),
    ],
    faces: &[(2, 0), (12, 1), (22, 2), (26, 3), (30, 4), (32, 5)],
};
const PRISM: Layout = Layout {
    size: 34,
    vertices: &[
        (5, 0),
        (6, 1),
        (8, 2),
        (9, 3),
        (15, 4),
        (16, 5),
        (22, 6),
        (23, 7),
    ],
    edges: &[
        (4, 0),
        (7, 1),
        (10, 2),
        (11, 3),
        (14, 4),
        (17, 5),
        (18, 6),
        (21, 7),
        (24, 8),
        (25, 9),
        (28, 10),
        (29, 11),
    ],
    faces: &[(2, 0), (12, 1), (19, 2), (26, 3), (30, 4), (32, 5)],
};
const REV: Layout = Layout {
    size: 13,
    vertices: &[(5, 0), (7, 1)],
    edges: &[(4, 0), (6, 1), (8, 2)],
    faces: &[(2, 0), (9, 1), (11, 2)],
};
const SPH: Layout = Layout {
    size: 9,
    vertices: &[(5, 0), (7, 1)],
    edges: &[(4, 0), (6, 1), (8, 2)],
    faces: &[(2, 0)],
};

fn layout(kind: &str) -> Result<&'static Layout, String> {
    match kind {
        "BOX" => Ok(&BOX),
        "PRISM" => Ok(&PRISM),
        "CYLINDER" | "CONE" => Ok(&REV),
        "SPHERE" => Ok(&SPH),
        other => Err(format!("unknown operand kind {other}")),
    }
}

/// Decodes one BOPDS shape index into `(operand, ordinal)`; `slot` 0/1/2
/// selects the vertex/edge/face table.
fn decode(l1: &Layout, l2: &Layout, index: usize, slot: u8) -> Option<(usize, usize)> {
    let (t, base) = if index < l1.size {
        (slot_table(l1, slot), 0usize)
    } else {
        (slot_table(l2, slot), l1.size)
    };
    let off = index.checked_sub(base)?;
    t.iter().find(|(o, _)| *o == off).map(|(_, ord)| {
        let op = if base == 0 { 0 } else { 1 };
        (op, *ord)
    })
}

fn slot_table(l: &Layout, slot: u8) -> &'static [(usize, usize)] {
    match slot {
        0 => l.vertices,
        1 => l.edges,
        _ => l.faces,
    }
}

fn pairs(
    doc_pairs: &Vec<Value>,
    l1: &Layout,
    l2: &Layout,
    s1: u8,
    s2: u8,
    normalize: bool,
) -> Vec<(usize, usize, usize, usize)> {
    let mut out = Vec::new();
    for pair in doc_pairs {
        let (n1, n2) = (
            pair[0].as_u64().unwrap_or(0) as usize,
            pair[1].as_u64().unwrap_or(0) as usize,
        );
        if let (Some(a), Some(b)) = (decode(l1, l2, n1, s1), decode(l1, l2, n2, s2)) {
            let mut key = (a.0, a.1, b.0, b.1);
            if normalize {
                let rev = (b.0, b.1, a.0, a.1);
                if rev < key {
                    key = rev;
                }
            }
            out.push(key);
        }
    }
    if normalize {
        out.sort();
    }
    out
}

pub fn run(args: &[String]) -> Result<(), String> {
    let input = args
        .first()
        .cloned()
        .unwrap_or_else(|| "crates/ocad-topoalgo/tests/pavefiller_ref/pf_ref.json".into());
    let output = args
        .get(1)
        .cloned()
        .unwrap_or_else(|| "crates/ocad-topoalgo/tests/pf_stage_expect.rs".into());
    let raw = fs::read_to_string(&input).map_err(|e| format!("{input}: {e}"))?;
    let doc: Value = serde_json::from_str(&raw).map_err(|e| format!("{e}"))?;
    let mut out = String::new();
    out.push_str("// Auto-generated from tests/pavefiller_ref/pf_ref.json by\n");
    out.push_str("// `cargo xtask gen-pf-tests` (rcad-pro gen_pavefiller_tests.py form).\n");
    out.push_str("// Do not edit manually.\n\n");
    out.push_str("// The reference's collected parameter values are data, not\n");
    out.push_str("// approximations.\n");
    out.push_str("#![allow(clippy::approx_constant)]\n\n");
    out.push_str("//! Auto-generated staged expectation tables (see the header).\n\n");
    out.push_str("/// One stage's fine-grained DS expectations.\n");
    out.push_str("#[derive(Debug)]\npub struct StageExpect {\n");
    out.push_str("    /// The reference stage label.\n    pub stage: &'static str,\n");
    out.push_str("    /// nV, nE, nF, nNewV, nNewE.\n    pub counts: [usize; 5],\n");
    out.push_str("    /// The section curve count.\n    pub n_ic: usize,\n    /// The pooled pave-block total.\n    pub n_pb: usize,\n");
    out.push_str("    /// VV, VE, VF, EE, EF, FF.\n    pub interf: [usize; 6],\n");
    out.push_str("    /// (x, y, z, tolerance); the reference caps at 20.\n");
    out.push_str("    pub vertices: &'static [(f64, f64, f64, f64)],\n");
    out.push_str("    /// (op, ord, pbIn, pbOn, pbSc, nAV, nVIn, nVOn).\n");
    out.push_str("    pub face_info: &'static [FaceBook],\n");
    out.push_str("    /// (op, ord, nPB).\n    pub edge_pb: &'static [EdgePb],\n");
    out.push_str("    /// Sorted multisets of (op, ord, op, ord).\n");
    out.push_str("    pub ef_pairs: &'static [Pair4],\n");
    out.push_str("    pub ee_pairs: &'static [Pair4],\n");
    out.push_str("}\n\n");
    out.push_str("/// (op, ord, pbIn, pbOn, pbSc, nAV, nVIn, nVOn).\n");
    out.push_str("pub type FaceBook = (usize, usize, usize, usize, usize, usize, usize, usize);\n");
    out.push_str("/// (op, ord, nPB).\npub type EdgePb = (usize, usize, usize);\n");
    out.push_str("/// (op, ord, op, ord).\npub type Pair4 = (usize, usize, usize, usize);\n\n");
    out.push_str("/// One case's stage table.\n#[derive(Debug)]\npub struct CaseExpect {\n");
    out.push_str("    pub id: &'static str,\n");
    out.push_str("    pub stages: &'static [StageExpect],\n}\n\n");
    out.push_str("pub static CASES: &[CaseExpect] = &[\n");

    for pat in doc["patterns"].as_array().ok_or("patterns array missing")? {
        let id = pat["id"].as_str().ok_or("pattern id missing")?.to_string();
        let s1 = pat["shape1"].as_str().ok_or("shape1 missing")?.to_string();
        let s2 = pat["shape2"].as_str().ok_or("shape2 missing")?.to_string();
        let l1 = layout(&s1)?;
        let l2 = layout(&s2)?;
        out.push_str(&format!("    CaseExpect {{ id: \"{id}\", stages: &[\n"));
        for entry in pat["stages"]["_files"].as_array().ok_or("stages missing")? {
            // The driver-injected compact init entry carries no vertex
            // table; the full per-stage dump that follows is the schema
            // the test compares against.
            if entry["file"]
                .as_str()
                .is_some_and(|f| f.starts_with("_init_direct"))
            {
                continue;
            }
            let data = &entry["data"];
            let Some(stage) = data["stage"].as_str() else {
                continue;
            };
            let Some(ds) = data.get("ds") else {
                continue;
            };
            let c = &ds["counts"];
            let counts = [
                c["nV"].as_u64().unwrap_or(0) as usize,
                c["nE"].as_u64().unwrap_or(0) as usize,
                c["nF"].as_u64().unwrap_or(0) as usize,
                c["nNewV"].as_u64().unwrap_or(0) as usize,
                c["nNewE"].as_u64().unwrap_or(0) as usize,
            ];
            let interf_v = &ds["interf"];
            let interf = [
                interf_v["VV"].as_u64().unwrap_or(0) as usize,
                interf_v["VE"].as_u64().unwrap_or(0) as usize,
                interf_v["VF"].as_u64().unwrap_or(0) as usize,
                interf_v["EE"].as_u64().unwrap_or(0) as usize,
                interf_v["EF"].as_u64().unwrap_or(0) as usize,
                interf_v["FF"].as_u64().unwrap_or(0) as usize,
            ];
            let vertices: Vec<String> = ds["vertices"]
                .as_array()
                .unwrap_or(&Vec::new())
                .iter()
                .map(|v| {
                    format!(
                        "({:?}, {:?}, {:?}, {:?}),",
                        v["x"].as_f64().unwrap_or(0.0),
                        v["y"].as_f64().unwrap_or(0.0),
                        v["z"].as_f64().unwrap_or(0.0),
                        v["tol"].as_f64().unwrap_or(0.0)
                    )
                })
                .collect();
            let mut face_rows = Vec::new();
            for f in ds["face_info"].as_array().unwrap_or(&Vec::new()) {
                let index = f["f"].as_u64().unwrap_or(0) as usize;
                if let Some((op, ord)) = decode(l1, l2, index, 2) {
                    face_rows.push(format!(
                        "({}, {}, {}, {}, {}, {}, {}, {}),",
                        op,
                        ord,
                        f["pbIn"].as_u64().unwrap_or(0),
                        f["pbOn"].as_u64().unwrap_or(0),
                        f["pbSc"].as_u64().unwrap_or(0),
                        f["nAV"].as_u64().unwrap_or(0),
                        f["nVIn"].as_u64().unwrap_or(0),
                        f["nVOn"].as_u64().unwrap_or(0)
                    ));
                }
            }
            let mut edge_rows = Vec::new();
            for e in ds["edge_pb"].as_array().unwrap_or(&Vec::new()) {
                let index = e["e"].as_u64().unwrap_or(0) as usize;
                if let Some((op, ord)) = decode(l1, l2, index, 1) {
                    edge_rows.push(format!(
                        "({}, {}, {}),",
                        op,
                        ord,
                        e["nPB"].as_u64().unwrap_or(0)
                    ));
                }
            }
            let empty = Vec::new();
            let ef = pairs(
                ds["interf_pairs"]["EF"].as_array().unwrap_or(&empty),
                l1,
                l2,
                1,
                2,
                false,
            );
            let ee = pairs(
                ds["interf_pairs"]["EE"].as_array().unwrap_or(&empty),
                l1,
                l2,
                1,
                1,
                true,
            );
            let fmt_pairs = |ps: &[(usize, usize, usize, usize)]| -> String {
                ps.iter()
                    .map(|p| format!("({}, {}, {}, {}),", p.0, p.1, p.2, p.3))
                    .collect()
            };
            out.push_str(&format!(
                "        StageExpect {{ stage: \"{stage}\", counts: [{}], n_ic: {}, n_pb: {}, interf: [{:^>0}], vertices: &[{}], face_info: &[{}], edge_pb: &[{}], ef_pairs: &[{}], ee_pairs: &[{}] }},\n",
                counts
                    .iter()
                    .map(|v| v.to_string())
                    .collect::<Vec<_>>()
                    .join(", "),
                ds["curves"]["nIC"].as_u64().unwrap_or(0),
                ds["split"]["nPB"].as_u64().unwrap_or(0),
                interf
                    .iter()
                    .map(|v| v.to_string())
                    .collect::<Vec<_>>()
                    .join(", "),
                vertices.join(""),
                face_rows.join(""),
                edge_rows.join(""),
                fmt_pairs(&ef),
                fmt_pairs(&ee),
            ));
        }
        out.push_str("    ] },\n");
    }
    out.push_str("];\n");
    fs::write(&output, out).map_err(|e| format!("{output}: {e}"))?;
    println!("generated {output}");
    Ok(())
}
