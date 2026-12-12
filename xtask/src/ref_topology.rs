//! Reference topology counts for corpus grids, captured from the
//! reference interpreter: each case runs in batch mode and `nbshapes`
//! on the case's result variable is captured into a per-case JSON under
//! the tracked reference tree.
//!
//! Ported from the rcad-pro reference generator's proven shape
//! (provenance: docs/tech-selection.md 24): the case script is composed
//! as a pload preamble plus the filtered case body, the result variable
//! comes from a static scan over the known shape-producing commands
//! (last match wins), and the counts leave the interpreter through a
//! Tcl-written file because DRAW command output never reaches stdout in
//! batch mode. The tracked JSONs carry topology only — no timing or
//! machine-dependent fields.
//!
//! Divergence from the reference tool, recorded: the count table adds
//! WIRE and SHAPE (the reference tool's regex skips them) — the
//! topology-identity contract needs the full kind set, and the JSON
//! tree is `{group}/{grid}/{case}.json` instead of one flat directory,
//! matching how the corpus runner addresses cases.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

use serde_json::json;

use crate::audit_step::{apply_occt_env, find_drawexe};

/// The grids whose cases permanently depend on external data files.
pub(crate) const EXCLUDED_GRIDS: &[&str] = &[
    "bcommon_2d",
    "bcut_2d",
    "bfuse_2d",
    "bopcommon_2d",
    "bopcut_2d",
    "bopfuse_2d",
    "boptuc_2d",
    "bcommon_complex",
    "bcut_complex",
    "bfuse_complex",
    "bopcommon_complex",
    "bopcut_complex",
    "bopfuse_complex",
    "boptuc_complex",
    "bopsection",
    "bsection",
    "bcutblend",
    "gdml_private",
    "gdml_public",
];

/// Case-text markers of an external data dependency: such a case is
/// skipped unless a dataset root is provided (this port keeps the
/// historical skip — the corpus runner treats them the same way).
const EXTERNAL_DATA_MARKERS: &[&str] = &["locate_data_file", "brestore ", "datafile "];

/// Visualization-only commands stripped from the scripts.
const VIZ_COMMANDS: &[&str] = &[
    "smallview",
    "fit",
    "don",
    "donl",
    "donly",
    "clear",
    "vinit",
    "vdisplay",
    "vfit",
    "verase",
    "vclose",
    "vzoom",
    "view",
];

/// Commands whose 2nd token names the produced shape (result = parts[1]).
/// The boolean family, the session/API booleans, the builders, and the
/// heal/partition/cells families whose every command writes arg1.
const RESULT_OPS_ARG1: &[&str] = &[
    // boolean and section operations
    "bcommon",
    "bcut",
    "bfuse",
    "btuc",
    "bsection",
    "bopfuse",
    "bopcommon",
    "bopcut",
    "boptuc",
    "bopsection",
    "bbop",
    "bapibop",
    "bbuild",
    "buildbop",
    // blend/chamfer/draft families
    "blend",
    "bfuseblend",
    "buildevol",
    "mkevol",
    "chamf",
    "chamfer2d",
    "fillet2d",
    "depouille",
    "draft",
    // sweep families
    "offsetshape",
    "offsetperform",
    "pipe",
    "thrusections",
    "buildsweep",
    "evolved",
    // face construction
    "mkface",
    "mkplane",
    "edgestofaces",
    // partition and volume makers
    "bsplit",
    "bapisplit",
    "mkvolume",
    // heal family drivers
    "fixshape",
    "fixwgaps",
    "fixsmall",
    "fixsmalledges",
    "fixsmallfaces",
    "unifysamedom",
    "sewing",
    "sameparameter",
    "updatetolerance",
    "directfaces",
    "reshape",
    "dt_splitbynumber",
    "dt_splitangle",
    "dt_shapedivide",
    "dt_shapeconvert",
    "dt_shapeconvertrev",
    "dt_tobspl",
    "dt_closedsplit",
    "dt_splitbyarea",
    // cells builder and repetition families
    "bcbuild",
    "bcaddall",
    "bcadd",
    "bcremove",
    "bcremoveint",
    "bcmakecontainers",
    "repeatshape",
    "crepeatshape",
];

/// Commands whose 3rd token names the produced shape (feature builders
/// and sequence application; `copy` re-sets the destination variable).
const RESULT_OPS_ARG2: &[&str] = &["featperform", "featperformval", "dt_applyseq", "copy"];

/// Commands always writing the shape named `result`.
const RESULT_OPS_IMPLICIT: &[&str] = &["offsetshape"];

/// The count kinds carried in the reference JSON, in output order.
const KINDS: &[&str] = &[
    "VERTEX",
    "EDGE",
    "WIRE",
    "FACE",
    "SHELL",
    "SOLID",
    "COMPSOLID",
    "COMPOUND",
    "SHAPE",
];

/// The machine-local timings store (gitignored, next to the reference
/// tree): per-case wall seconds of the reference interpreter runs,
/// keyed `boolean/{grid}/{case}`, plus per-grid aggregates. Consumers
/// calibrate per-case and per-grid test budgets against the reference
/// truth instead of guessed constants.
const SECS_STORE_NAME: &str = "occt_draw_secs.json";

/// True for validation / visualization / image lines stripped from scripts.
fn is_skipped_line(s: &str) -> bool {
    if s.is_empty() || s.starts_with('#') {
        return true;
    }
    let first = s.split_whitespace().next().unwrap_or("");
    if first.starts_with("check") {
        return true;
    }
    if VIZ_COMMANDS.contains(&first) {
        return true;
    }
    s.contains("${imagedir}")
        || s.contains("${test_image}")
        || s.starts_with("set imagedir")
        || s.starts_with("set test_image")
}

/// The case's result variable: the last shape-producing command in the
/// script names it (arg1 ops name parts[1], arg2 ops parts[2], implicit
/// ops write `result`).
fn find_result_var(script: &str) -> Option<String> {
    let mut result = None;
    for line in script.lines() {
        let mut line = line.trim();
        if let Some(pos) = line.find('#') {
            line = line[..pos].trim();
        }
        let parts: Vec<&str> = line.split_whitespace().collect();
        for i in 0..parts.len() {
            let cmd = parts[i]
                .trim_matches(|c| "{}[]\"'".contains(c))
                .to_lowercase();
            if RESULT_OPS_IMPLICIT.contains(&cmd.as_str()) {
                result = Some("result".to_string());
            } else if RESULT_OPS_ARG2.contains(&cmd.as_str()) && parts.len() > i + 2 {
                result = Some(
                    parts[i + 2]
                        .trim_matches(|c| "{}[]\"'".contains(c))
                        .to_string(),
                );
            } else if RESULT_OPS_ARG1.contains(&cmd.as_str()) && parts.len() > i + 1 {
                result = Some(
                    parts[i + 1]
                        .trim_matches(|c| "{}[]\"'".contains(c))
                        .to_string(),
                );
            }
        }
    }
    result
}

/// Parses one `nbshapes` capture into per-kind counts. The capture is
/// the label lines (" VERTEX    : 4" style); any missing kind is an
/// error — a truncated capture must not look like a valid reference.
fn parse_nbshapes(text: &str) -> Result<BTreeMap<&'static str, u64>, String> {
    let mut counts: BTreeMap<&'static str, u64> = BTreeMap::new();
    for line in text.lines() {
        let trimmed = line.trim();
        for kind in KINDS {
            let Some(rest) = trimmed.strip_prefix(kind) else {
                continue;
            };
            let rest = rest.trim().trim_start_matches(':').trim();
            if let Ok(value) = rest.parse::<u64>() {
                counts.entry(kind).or_insert(value);
            }
        }
    }
    let missing: Vec<&str> = KINDS
        .iter()
        .copied()
        .filter(|k| !counts.contains_key(k))
        .collect();
    if !missing.is_empty() {
        return Err(format!("nbshapes capture missing {missing:?}"));
    }
    Ok(counts)
}

/// Runs one case body through the reference interpreter in batch mode
/// and returns the result shape's topology counts plus the run's wall
/// seconds (the machine-local timing record; failures return no timing).
fn run_case(
    drawexe: &Path,
    occt_root: &Path,
    body: &str,
    result_var: &str,
    out_file: &Path,
    work_dir: &Path,
    case_tag: &str,
) -> Result<(BTreeMap<&'static str, u64>, f64), String> {
    let _ = std::fs::remove_file(out_file);
    let body_path = work_dir.join(format!("ref_topo_{case_tag}.tcl"));
    std::fs::write(
        &body_path,
        format!(
            "pload ALL\npload XDE\n{body}\nset _ch [open {{{}}} w]\nputs $_ch [nbshapes {}]\nclose $_ch\n",
            out_file.display(),
            result_var
        ),
    )
    .map_err(|e| format!("write script: {e}"))?;

    let mut command = Command::new(drawexe);
    command.arg("-b");
    command.stdin(Stdio::piped());
    command.stdout(Stdio::null());
    command.stderr(Stdio::null());
    apply_occt_env(&mut command, occt_root, drawexe);

    let mut child = command.spawn().map_err(|e| format!("spawn: {e}"))?;
    if let Some(stdin) = child.stdin.as_mut() {
        use std::io::Write;
        let _ = writeln!(stdin, "source {{{}}}", body_path.display());
        let _ = writeln!(stdin, "exit");
    }
    let started = Instant::now();
    let deadline = started + Duration::from_secs(180);
    let status = loop {
        match child.try_wait() {
            Ok(Some(status)) => break status,
            Ok(None) if Instant::now() > deadline => {
                let _ = child.kill();
                let _ = child.wait();
                let _ = std::fs::remove_file(&body_path);
                return Err("timeout after 180s".into());
            }
            Ok(None) => std::thread::sleep(Duration::from_millis(20)),
            Err(e) => {
                let _ = std::fs::remove_file(&body_path);
                return Err(format!("wait: {e}"));
            }
        }
    };
    let secs = started.elapsed().as_secs_f64();
    let _ = std::fs::remove_file(&body_path);
    if !status.success() {
        return Err(format!("exit {status}"));
    }

    let capture = std::fs::read_to_string(out_file)
        .map_err(|_| "no nbshapes capture (result variable holds no shape?)".to_string())?;
    Ok((parse_nbshapes(&capture)?, secs))
}

pub fn run(args: &[String]) -> Result<(), String> {
    let mut grids: Vec<String> = Vec::new();
    let mut out: Option<PathBuf> = None;
    let mut root_env = std::env::var("OCCT_SRC_ROOT")
        .or_else(|_| std::env::var("OCAD_OCCT_ROOT"))
        .unwrap_or_default();
    let mut drawexe_env = std::env::var("OCAD_DRAWEXE").unwrap_or_default();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--grid" => {
                i += 1;
                grids.push(args.get(i).cloned().ok_or("--grid needs a value")?);
            }
            "--out" => {
                i += 1;
                out = Some(PathBuf::from(
                    args.get(i).cloned().ok_or("--out needs a value")?,
                ));
            }
            "--root" => {
                i += 1;
                root_env = args.get(i).cloned().ok_or("--root needs a value")?;
            }
            "--drawexe" => {
                i += 1;
                drawexe_env = args.get(i).cloned().ok_or("--drawexe needs a value")?;
            }
            other => return Err(format!("unknown argument {other:?}")),
        }
        i += 1;
    }
    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("xtask lives at the repo root")
        .to_path_buf();
    let out_dir = out.unwrap_or_else(|| repo_root.join("crates/ocad-draw/tests/nbshapes_ref"));
    // The corpus tests directory (the same resolution the corpus runner
    // uses); the interpreter root for env and binary discovery stays the
    // OCCT tree itself.
    let tests_dir = ocad_draw::corpus::tests_root()
        .ok_or("no corpus: set OCCT_SRC_ROOT (or pass --root <OCCT tree>)")?;
    if root_env.is_empty() {
        return Err("no interpreter root: pass --root <dir> or set OCCT_SRC_ROOT".into());
    }
    let root = PathBuf::from(root_env);
    let group_dir = tests_dir.join("boolean");
    if !group_dir.is_dir() {
        return Err(format!("no boolean group under {}", tests_dir.display()));
    }

    // The reference interpreter: explicit path, else the corpus root's
    // build/install trees (find_drawexe covers the build layouts; the
    // install prefix keeps its binary in <root>/bin).
    let drawexe = if drawexe_env.is_empty() {
        let found = find_drawexe(&root).or_else(|| {
            let bin = root.join("bin");
            std::fs::read_dir(&bin)
                .ok()?
                .filter_map(|e| e.ok())
                .map(|e| e.path())
                .find(|p| {
                    p.file_name()
                        .and_then(|n| n.to_str())
                        .map(|n| n.starts_with("DRAWEXE"))
                        .unwrap_or(false)
                        && p.is_file()
                })
        });
        found.ok_or(
            "DRAWEXE not found: pass --drawexe <path>, set OCAD_DRAWEXE, or point --root at a tree with build/ or bin/",
        )?
    } else {
        PathBuf::from(&drawexe_env)
    };

    let grid_names: Vec<String> = {
        let mut all: Vec<String> = std::fs::read_dir(&group_dir)
            .map_err(|e| format!("read {}: {e}", group_dir.display()))?
            .filter_map(|e| e.ok())
            .filter(|e| e.path().is_dir())
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .filter(|g| !EXCLUDED_GRIDS.contains(&g.as_str()))
            .collect();
        all.sort();
        if grids.is_empty() {
            all
        } else {
            let wanted: std::collections::BTreeSet<&String> = grids.iter().collect();
            for g in &grids {
                if EXCLUDED_GRIDS.contains(&g.as_str()) {
                    return Err(format!("grid {g} is permanently excluded (external data)"));
                }
            }
            all.into_iter().filter(|g| wanted.contains(&g)).collect()
        }
    };

    let work_dir = std::env::temp_dir();
    let mut timings: BTreeMap<String, f64> = load_secs_store(&out_dir);
    let mut totals = (0usize, 0usize, 0usize);
    for grid in &grid_names {
        let grid_dir = group_dir.join(grid);
        let mut cases: Vec<String> = std::fs::read_dir(&grid_dir)
            .map_err(|e| format!("read {}: {e}", grid_dir.display()))?
            .filter_map(|e| e.ok())
            .filter(|e| e.path().is_file())
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .filter(|c| c.chars().next().is_some_and(|c| c.is_uppercase()))
            .collect();
        cases.sort();
        let out_grid = out_dir.join("boolean").join(grid);
        std::fs::create_dir_all(&out_grid)
            .map_err(|e| format!("create {}: {e}", out_grid.display()))?;
        let (mut generated, mut errors, mut skipped) = (0usize, 0usize, 0usize);
        for case in &cases {
            let text = std::fs::read_to_string(grid_dir.join(case))
                .map_err(|e| format!("read {grid}/{case}: {e}"))?;
            if EXTERNAL_DATA_MARKERS.iter().any(|m| text.contains(m)) {
                skipped += 1;
                continue;
            }
            let case_tag = format!("{grid}_{case}").to_lowercase();
            let out_file = work_dir.join(format!("nbshapes_{case_tag}.txt"));
            let Some(result_var) = find_result_var(&text) else {
                skipped += 1;
                continue;
            };
            let body: String = text
                .lines()
                .map(str::trim)
                .filter(|l| !is_skipped_line(l))
                .collect::<Vec<_>>()
                .join("\n");
            let case_key = format!("boolean/{grid}/{case}");
            match run_case(
                &drawexe,
                &root,
                &body,
                &result_var,
                &out_file,
                &work_dir,
                &case_tag,
            ) {
                Ok((counts, secs)) => {
                    let mut record = BTreeMap::new();
                    record.insert("grid", json!(grid));
                    record.insert("case", json!(case));
                    for kind in KINDS {
                        record.insert(*kind, json!(counts[kind]));
                    }
                    let path = out_grid.join(format!("{case}.json"));
                    std::fs::write(
                        &path,
                        serde_json::to_string_pretty(&record).expect("json write") + "\n",
                    )
                    .map_err(|e| format!("write {}: {e}", path.display()))?;
                    timings.insert(case_key, (secs * 1000.0).round() / 1000.0);
                    generated += 1;
                }
                Err(reason) => {
                    let record = json!({
                        "grid": grid,
                        "case": case,
                        "status": "error",
                        "error": reason,
                    });
                    let path = out_grid.join(format!("{case}.json"));
                    let _ = std::fs::write(
                        &path,
                        serde_json::to_string_pretty(&record).expect("json write") + "\n",
                    );
                    timings.remove(&case_key);
                    errors += 1;
                }
            }
            let _ = std::fs::remove_file(&out_file);
        }
        println!("boolean/{grid}: generated {generated}, errors {errors}, skipped {skipped}");
        totals.0 += generated;
        totals.1 += errors;
        totals.2 += skipped;
    }
    write_secs_store(&out_dir, &timings)?;
    println!(
        "reference topology: {} generated, {} errors, {} skipped under {} ({} case timings)",
        totals.0,
        totals.1,
        totals.2,
        out_dir.display(),
        timings.len(),
    );
    Ok(())
}

/// Loads the machine-local timings store; a missing or corrupt file
/// yields an empty map (a fresh checkout has no timings until measured).
fn load_secs_store(out_dir: &Path) -> BTreeMap<String, f64> {
    let path = out_dir.join(SECS_STORE_NAME);
    let Ok(text) = std::fs::read_to_string(&path) else {
        return BTreeMap::new();
    };
    serde_json::from_str::<serde_json::Value>(&text)
        .ok()
        .and_then(|doc| doc.get("cases").cloned())
        .and_then(|cases| serde_json::from_value::<BTreeMap<String, f64>>(cases).ok())
        .unwrap_or_default()
        .into_iter()
        .filter(|(_, secs)| *secs >= 0.0)
        .collect()
}

/// Rebuilds the machine-local timings store: the flat per-case map plus
/// per-grid aggregates. The tracked reference JSONs carry topology only
/// — timings differ per system, so the store stays gitignored.
fn write_secs_store(out_dir: &Path, cases: &BTreeMap<String, f64>) -> Result<(), String> {
    // Per-grid aggregates from the tracked reference tree: a shape
    // reference without a timing in the map counts as no-secs.
    let mut grids: BTreeMap<String, (usize, usize)> = BTreeMap::new();
    let refs_dir = out_dir.join("boolean");
    if let Ok(entries) = std::fs::read_dir(&refs_dir) {
        for grid_entry in entries.filter_map(|e| e.ok()) {
            let grid = grid_entry.file_name().to_string_lossy().into_owned();
            let Ok(files) = std::fs::read_dir(grid_entry.path()) else {
                continue;
            };
            for file in files.filter_map(|e| e.ok()) {
                let Ok(text) = std::fs::read_to_string(file.path()) else {
                    continue;
                };
                let Ok(doc) = serde_json::from_str::<serde_json::Value>(&text) else {
                    continue;
                };
                if doc.get("VERTEX").is_none() {
                    continue;
                }
                let entry = grids.entry(format!("boolean/{grid}")).or_insert((0, 0));
                entry.0 += 1;
                let key = format!("boolean/{grid}/{}", doc["case"].as_str().unwrap_or(""));
                if cases.contains_key(&key) {
                    entry.1 += 1;
                }
            }
        }
    }
    let mut targets = BTreeMap::new();
    for (grid, (cases_n, with_secs)) in &grids {
        let prefix = format!("{grid}/");
        let grid_cases: Vec<f64> = cases
            .iter()
            .filter(|(k, _)| k.starts_with(&prefix))
            .map(|(_, v)| *v)
            .collect();
        targets.insert(
            grid,
            json!({
                "cases": cases_n,
                "with_secs": with_secs,
                "cases_no_secs": cases_n - with_secs,
                "total_secs": (grid_cases.iter().sum::<f64>() * 1000.0).round() / 1000.0,
                "max_case_secs": grid_cases.iter().cloned().fold(0.0, f64::max),
            }),
        );
    }
    let doc = json!({
        "generated_at": chrono_now(),
        "totals": {
            "shape_refs": grids.values().map(|(n, _)| n).sum::<usize>(),
            "cases_with_secs": cases.len(),
            "targets": grids.len(),
        },
        "targets": targets,
        "cases": cases,
    });
    std::fs::write(
        out_dir.join(SECS_STORE_NAME),
        serde_json::to_string_pretty(&doc).expect("json write") + "\n",
    )
    .map_err(|e| format!("write {SECS_STORE_NAME}: {e}"))
}

/// UTC timestamp of the store rebuild, wall-clock seconds precision.
fn chrono_now() -> String {
    let secs = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    // Civil-from-days algorithm (Howard Hinnant's), avoiding a chrono
    // dependency for one timestamp.
    let days = (secs / 86_400) as i64;
    let rem = (secs % 86_400) as u32;
    let (h, m, s) = (rem / 3600, (rem % 3600) / 60, rem % 60);
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe as i64 + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let mth = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let y = if mth <= 2 { y + 1 } else { y };
    format!("{y:04}-{mth:02}-{d:02}T{h:02}:{m:02}:{s:02}Z")
}
