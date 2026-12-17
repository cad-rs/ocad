//! Generates the builder stage expectation table
//! (`crates/ocad-modeling/tests/builder_stage_expect.rs`) from the
//! collected builder reference JSON. The generated file carries, per
//! pattern and operation, the reference's frozen DS counts and result
//! topology counts for every builder stage, in the same generated-tables
//! form as the PaveFiller stages (provenance in the reference MANIFEST
//! and tech-selection §27.27).

use serde_json::Value;
use std::fs;

pub fn run(args: &[String]) -> Result<(), String> {
    let input = args
        .first()
        .cloned()
        .unwrap_or_else(|| "crates/ocad-modeling/tests/builder_ref/builder_stage_ref.json".into());
    let output = args
        .get(1)
        .cloned()
        .unwrap_or_else(|| "crates/ocad-modeling/tests/builder_stage_expect.rs".into());
    let raw = fs::read_to_string(&input).map_err(|e| format!("{input}: {e}"))?;
    let doc: Value = serde_json::from_str(&raw).map_err(|e| format!("{e}"))?;

    let mut out = String::new();
    out.push_str("// Auto-generated from tests/builder_ref/builder_stage_ref.json by\n");
    out.push_str("// `cargo xtask gen-builder-tests`.\n");
    out.push_str("// Do not edit manually.\n\n");
    out.push_str("//! Auto-generated builder stage expectation tables.\n\n");
    out.push_str("/// One builder stage's reference counts.\n");
    out.push_str("#[derive(Debug, Clone, Copy)]\npub struct StageExpect {\n");
    out.push_str("    /// Reference stage label.\n    pub stage: &'static str,\n");
    out.push_str("    /// DS vertices, edges, faces.\n    pub n_v: usize,\n    pub n_e: usize,\n    pub n_f: usize,\n");
    out.push_str("    /// Pooled pave-block (segment) total.\n    pub n_pb: usize,\n");
    out.push_str("    /// Section curve total.\n    pub n_ic: usize,\n");
    out.push_str("    /// Face/face contact total.\n    pub n_if: usize,\n");
    out.push_str("    /// Result topology counts.\n    pub brep_v: usize,\n    pub brep_e: usize,\n    pub brep_f: usize,\n    pub brep_shell: usize,\n    pub brep_solid: usize,\n}\n\n");
    out.push_str("/// One operation's stage list.\n#[derive(Debug)]\npub struct OpExpect {\n");
    out.push_str(
        "    /// Operation key (`FUSE`, `CUT`, or `COMMON`).\n    pub op: &'static str,\n",
    );
    out.push_str(
        "    /// Stages in reference order.\n    pub stages: &'static [StageExpect],\n}\n\n",
    );
    out.push_str(
        "/// One pattern's operation expectations.\n#[derive(Debug)]\npub struct CaseExpect {\n",
    );
    out.push_str("    /// Pattern id.\n    pub id: &'static str,\n");
    out.push_str("    /// Per-operation stage tables.\n    pub ops: &'static [OpExpect],\n}\n\n");
    out.push_str("/// All collected pattern expectations.\npub static CASES: &[CaseExpect] = &[\n");

    let patterns = doc["patterns"].as_array().ok_or("patterns array missing")?;
    for pat in patterns {
        let id = pat["id"].as_str().ok_or("pattern id missing")?;
        out.push_str(&format!("    CaseExpect {{ id: \"{id}\", ops: &[\n"));
        for op in ["FUSE", "CUT", "COMMON"] {
            let Some(stages) = pat["ops"][op]["stages"].as_array() else {
                continue;
            };
            let mut rows = Vec::new();
            for stage in stages {
                let data = &stage["data"];
                let Some(name) = data["stage"].as_str() else {
                    continue;
                };
                let ds = &data["ds"];
                let Some(brep) = stage["result"].get("brep") else {
                    continue;
                };
                let get = |v: &Value, key: &str| v[key].as_u64().unwrap_or(0) as usize;
                rows.push(format!(
                    "StageExpect {{ stage: \"{name}\", n_v: {}, n_e: {}, n_f: {}, n_pb: {}, n_ic: {}, n_if: {}, brep_v: {}, brep_e: {}, brep_f: {}, brep_shell: {}, brep_solid: {} }},",
                    get(&ds["counts"], "nV"),
                    get(&ds["counts"], "nE"),
                    get(&ds["counts"], "nF"),
                    get(&ds["split"], "nPB"),
                    get(&ds["curves"], "nIC"),
                    get(&ds["interf"], "FF"),
                    get(brep, "V"),
                    get(brep, "E"),
                    get(brep, "F"),
                    get(brep, "Shell"),
                    get(brep, "Solid"),
                ));
            }
            out.push_str(&format!(
                "        OpExpect {{ op: \"{op}\", stages: &[{}] }},\n",
                rows.join("")
            ));
        }
        out.push_str("    ] },\n");
    }
    out.push_str("];\n");
    fs::write(&output, out).map_err(|e| format!("{output}: {e}"))?;
    println!("generated {output}");
    Ok(())
}
