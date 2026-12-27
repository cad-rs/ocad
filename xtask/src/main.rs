//! Repository tooling driver, invoked as `cargo xtask <command>`.
//!
//! Commands:
//! - `layers`: verify the dependency-direction rules of docs/requirements.md (chapter 6).
//! - `ci`: the pre-push gate — rustfmt check, clippy with warnings denied, layer check, tests,
//!   the ocad-draw geometry grid. `ci --full` also runs the slow tests, those marked
//!   `#[ignore = "slow: ..."]`.
//! - `audit-step`: the OCCT DRAWEXE corpus audit driver.
//! - `align-props`: the corpus digit-alignment driver (measurement, not a gate).
//! - `ssi-corpus`: fetch and inspect the external SSI corpus (read-only data).
//! - `bool-corpus`: fetch, catalog and diff the external boolean corpus snapshots.
//! - `gen-step-write-ledger`: regenerate the writer entity-keyword ledger from the writer sources.
//! - `step-corpus`: fetch, catalog and diff the STEP import/tessellation corpus snapshots; mesh scores tessellated parts.
//! - `step-bench`: generate a synthetic large STEP file and measure parse/write throughput and peak RSS.
//! - `assembly-bench`: generate a synthetic large assembly and measure structure, traversal, BVH and query costs.
//! - `step-assembly-bench`: generate a synthetic large STEP assembly and measure streaming structure, selective geometry, BVH and RSS.
//! - `conformance`: fetch, catalog and diff the kernel-neutral conformance suite snapshots.
//! - `bench-corpus`: fetch, catalog and diff the shared B-rep benchmark case snapshots.
//! - `bool-bench`: fetch, catalog and diff the boolean benchmark datasets and baseline.
//! - `paths`: list the registered fast paths, and compare a policy against the general
//!   algorithm on a corpus, for answers and for time.
//! - `fixture-corpus`: fetch, catalog and diff the small BRep/STEP fixture snapshots.
//! - `dodgy-corpus`: fetch, catalog, diff and parse the negative STEP-defect corpus.
//! - `goldens-corpus`: fetch, catalog and diff selected SolidCore goldens fixture units.
//! - `solidcraft-corpus`: fetch, catalog and diff SolidCraft naming/gate corpus snapshots.
//! - `mfcad-corpus`: metadata catalog and subset extract for the MFCAD label corpus.
//! - `mesh-corpus`: fetch, catalog and diff the mesh fixture snapshots.
//! - `hlr-cases`: compare ocad-hlr screen curve lengths per visibility/kind with OCCT DRAWEXE.
//! - `hlr-draw`: run the available OCCT `tests/hlr/exact_hlr` DRAW cases against ocad-hlr.
//! - `draw-corpus`: list, batch-run, report and diff the reference DRAW test corpus.
//! - `perf`: cross-kernel CAD operation and STEP I/O performance comparison driver.
//!
//! The single-session DRAW runtime lives in its own private crate
//! (`cargo run -p ocad-draw -- ...`); the batched corpus tooling is
//! `draw-corpus` here because it reads the same corpus layout and writes
//! reports alongside the other corpus tools.

mod align_nbshapes;
mod align_props;
mod assembly_bench;
mod audit_step;
mod bench_corpus;
mod bench_support;
mod bool_bench;
mod bool_corpus;
mod conformance;
mod conformance_adapter;
mod conformance_results;
mod conformance_step;
mod corpus_common;
mod dodgy_corpus;
mod draw_corpus;
mod fixture_corpus;
mod gen_builder_tests;
mod gen_pf_tests;
mod goldens_corpus;
mod hlr_cases;
mod hlr_draw;
mod mesh_bin;
mod mesh_corpus;
mod mesh_metrics;
mod mfcad_corpus;
mod paths;
mod perf;
mod probe_ext;
mod probe_intss;
mod probe_nurbs;
mod ref_topology;
mod solidcraft_corpus;
mod ssi_corpus;
mod ssi_score;
mod step_assembly_bench;
mod step_bench;
mod step_bench_heavy;
mod step_check;
mod step_corpus;
mod step_coverage;
mod step_freeform;
mod step_heal;
mod step_inspect;
mod step_mesh;
mod step_parse;
mod step_ref_mesh;
mod step_write_ledger;

use std::collections::BTreeMap;
use std::process::{Command, ExitCode};

/// Kernel crates (docs/requirements.md, chapter 6): pure computation, no I/O, no threads.
const KERNEL: [&str; 14] = [
    "ocad-kernel",
    "ocad-math",
    "ocad-geom",
    "ocad-topo",
    "ocad-geomalgo",
    "ocad-brep",
    "ocad-build",
    "ocad-topoalgo",
    "ocad-modeling",
    "ocad-healing",
    "ocad-assembly",
    "ocad-tess",
    "ocad-hlr",
    "ocad-step",
];

/// Crates above the kernel.
const ABOVE: [&str; 3] = ["ocad", "ocad-agent", "ocad-render"];

/// Private crates: never published, never a dependency of a published crate.
const PRIVATE: [&str; 3] = ["ocad-draw", "ocad-host", "ocad-adapt"];

fn is_kernel(name: &str) -> bool {
    KERNEL.contains(&name)
}

fn is_private(name: &str) -> bool {
    PRIVATE.contains(&name) || name == "xtask"
}

/// Crate name -> its ocad-* normal dependencies (dev and build deps are ignored;
/// externals are ignored because the rules only constrain intra-workspace edges).
fn workspace_graph() -> Result<BTreeMap<String, Vec<String>>, String> {
    let output = Command::new("cargo")
        .args(["metadata", "--no-deps", "--format-version", "1"])
        .output()
        .map_err(|e| format!("failed to run cargo metadata: {e}"))?;
    if !output.status.success() {
        return Err(format!(
            "cargo metadata failed: {}",
            String::from_utf8_lossy(&output.stderr)
        ));
    }
    let value: serde_json::Value = serde_json::from_slice(&output.stdout)
        .map_err(|e| format!("failed to parse cargo metadata: {e}"))?;
    let packages = value["packages"]
        .as_array()
        .ok_or_else(|| "cargo metadata output has no packages array".to_string())?;

    let mut graph = BTreeMap::new();
    for package in packages {
        let name = package["name"]
            .as_str()
            .ok_or_else(|| "package without a name".to_string())?
            .to_string();
        let mut deps = Vec::new();
        if let Some(list) = package["dependencies"].as_array() {
            for dep in list {
                let kind = dep["kind"].as_str();
                if kind != Some("normal") && !kind.is_none() {
                    continue;
                }
                if let Some(dep_name) = dep["name"].as_str() {
                    if dep_name.starts_with("ocad") {
                        deps.push(dep_name.to_string());
                    }
                }
            }
        }
        graph.insert(name, deps);
    }
    Ok(graph)
}

fn check_layers(graph: &BTreeMap<String, Vec<String>>) -> Vec<String> {
    let mut violations = Vec::new();
    let mut report = |crate_name: &str, dep: &str, msg: &str| {
        violations.push(format!("{crate_name} -> {dep}: {msg}"));
    };

    for (crate_name, deps) in graph {
        for dep in deps {
            if is_kernel(crate_name) && (ABOVE.contains(&dep.as_str()) || is_private(dep)) {
                report(
                    crate_name,
                    dep,
                    "kernel crates must not depend on above-kernel or private crates (chapter 6, rule 1)",
                );
            }
            if crate_name == "ocad-math" && dep.starts_with("ocad") {
                report(crate_name, dep, "the math crate must stay a leaf");
            }
            if (crate_name == "ocad-geom" && dep == "ocad-topo")
                || (crate_name == "ocad-topo" && dep == "ocad-geom")
            {
                report(
                    crate_name,
                    dep,
                    "ocad-geom and ocad-topo must not depend on each other; they meet in ocad-brep (rule 1)",
                );
            }
            if crate_name == "ocad-render" && dep.starts_with("ocad") {
                report(
                    crate_name,
                    dep,
                    "the renderer must not depend on any ocad crate; it only consumes tessellation output (R-03, rule 5)",
                );
            }
            if crate_name == "ocad-agent" && dep != "ocad" {
                report(
                    crate_name,
                    dep,
                    "the agent layer depends only on the facade crate ocad (rule 3)",
                );
            }
            if crate_name == "ocad" && !is_kernel(dep) {
                report(
                    crate_name,
                    dep,
                    "the facade depends only on kernel crates; agent-layer code lives in ocad-agent (rule 3)",
                );
            }
            if !is_private(crate_name) && is_private(dep) {
                report(
                    crate_name,
                    dep,
                    "published crates must not depend on private crates (rule 10)",
                );
            }
        }
    }
    violations.sort();
    violations.dedup();
    violations
}

fn cmd_layers() -> Result<(), String> {
    let graph = workspace_graph()?;
    let violations = check_layers(&graph);
    if violations.is_empty() {
        println!("dependency layering OK ({} crates checked)", graph.len());
        Ok(())
    } else {
        for v in &violations {
            println!("VIOLATION {v}");
        }
        Err(format!("{} layering violations", violations.len()))
    }
}

/// Run one cargo step, streaming its output, and fail the gate on error.
fn run_step(label: &str, args: &[&str]) -> Result<(), String> {
    println!("==> {label}");
    let status = Command::new("cargo")
        .args(args)
        .status()
        .map_err(|e| format!("failed to run cargo {label}: {e}"))?;
    if status.success() {
        Ok(())
    } else {
        Err(format!("step failed: {label}"))
    }
}

/// The pre-push gate. `full` also runs the tests marked
/// `#[ignore = "slow: ..."]`, which stay out of the per-commit gate.
fn cmd_ci(full: bool) -> Result<(), String> {
    run_step("rustfmt", &["fmt", "--all", "--", "--check"])?;
    // missing_docs stays a warning until 1.0 (TS-06); only clippy lints deny here.
    run_step(
        "clippy",
        &[
            "clippy",
            "--workspace",
            "--all-targets",
            "--",
            "-D",
            "warnings",
            "-A",
            "missing_docs",
        ],
    )?;
    cmd_layers()?;
    if full {
        run_step(
            "test (full, slow tests included)",
            &["test", "--workspace", "--", "--include-ignored"],
        )?;
    } else {
        run_step("test", &["test", "--workspace"])?;
    }
    // The ocad-draw geometry grid (the boolean grid stays red until the
    // known pipeline defects land; it runs via `cargo run -p ocad-draw --
    // boolean` by hand).
    run_step(
        "ocad-draw geometry",
        &["run", "-q", "-p", "ocad-draw", "--", "geometry"],
    )?;
    println!("ci gate passed");
    Ok(())
}

fn main() -> ExitCode {
    let command = std::env::args().nth(1);
    let result = match command.as_deref() {
        Some("layers") => cmd_layers(),
        Some("ci") => match std::env::args().nth(2).as_deref() {
            None => cmd_ci(false),
            Some("--full") => cmd_ci(true),
            Some(other) => Err(format!(
                "usage: cargo xtask ci [--full]  (unknown argument {other})"
            )),
        },
        Some("audit-step") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            audit_step::run(&rest)
        }
        Some("probe-intss") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            probe_intss::run(&rest)
        }
        Some("probe-ext") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            probe_ext::run(&rest)
        }
        Some("probe-nurbs") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            probe_nurbs::run(&rest)
        }
        Some("gen-pf-tests") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            gen_pf_tests::run(&rest)
        }
        Some("gen-builder-tests") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            gen_builder_tests::run(&rest)
        }
        Some("align-props") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            align_props::cmd_align_props(&rest)
        }
        Some("gen-ref-topology") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            ref_topology::run(&rest)
        }
        Some("align-nbshapes") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            align_nbshapes::run(&rest)
        }
        Some("ssi-corpus") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            ssi_corpus::run(&rest)
        }
        Some("bool-corpus") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            bool_corpus::run(&rest)
        }
        Some("gen-step-write-ledger") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            step_write_ledger::run(&rest)
        }
        Some("step-corpus") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            step_corpus::run(&rest)
        }
        Some("step-bench") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            step_bench::run(&rest)
        }
        Some("assembly-bench") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            assembly_bench::run(&rest)
        }
        Some("step-assembly-bench") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            step_assembly_bench::run(&rest)
        }
        Some("step-heal") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            step_heal::run(&rest)
        }
        Some("step-inspect") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            step_inspect::run(&rest)
        }
        Some("conformance") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            conformance::run(&rest)
        }
        Some("bench-corpus") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            bench_corpus::run(&rest)
        }
        Some("paths") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            paths::run(&rest)
        }
        Some("bool-bench") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            bool_bench::run(&rest)
        }
        Some("fixture-corpus") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            fixture_corpus::run(&rest)
        }
        Some("dodgy-corpus") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            dodgy_corpus::run(&rest)
        }
        Some("goldens-corpus") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            goldens_corpus::run(&rest)
        }
        Some("solidcraft-corpus") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            solidcraft_corpus::run(&rest)
        }
        Some("mfcad-corpus") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            mfcad_corpus::run(&rest)
        }
        Some("mesh-corpus") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            mesh_corpus::run(&rest)
        }
        Some("hlr-cases") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            hlr_cases::run(&rest)
        }
        Some("hlr-draw") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            hlr_draw::run(&rest)
        }
        Some("draw-corpus") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            draw_corpus::run(&rest)
        }
        Some("perf") => {
            let rest: Vec<String> = std::env::args().skip(2).collect();
            perf::run(&rest)
        }
        _ => {
            eprintln!(
                "usage: cargo xtask <layers|ci|audit-step|align-props|gen-ref-topology|align-nbshapes|gen-pf-tests|gen-builder-tests|gen-step-write-ledger|ssi-corpus|bool-corpus|step-corpus|step-heal|step-inspect|step-bench|assembly-bench|step-assembly-bench|conformance|bench-corpus|bool-bench|fixture-corpus|dodgy-corpus|goldens-corpus|solidcraft-corpus|mfcad-corpus|mesh-corpus|hlr-cases|hlr-draw|draw-corpus|perf|paths>  (ocad-draw runs standalone: cargo run -p ocad-draw -- <geometry|boolean|run|list-commands>)"
            );
            return ExitCode::from(2);
        }
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(message) => {
            eprintln!("error: {message}");
            ExitCode::FAILURE
        }
    }
}
