//! STEP data-model audit (WP0.11, the 4.12 acceptance method): read a batch
//! of STEP files with the ocad-step pipeline and, when an OCCT build is
//! available, cross-check the topological counts against DRAWEXE
//! (`stepread` + `nbshapes`) as the independent comparison program.
//!
//! This subcommand encapsulates the OCCT DRAW invocation knowledge that cost
//! a day to rediscover otherwise:
//! - environment: `CASROOT`, `CSF_OCCTResourcePath` (<root>/resources),
//!   `CSF_DrawPluginDefaults` (<root>/resources/DrawResources), and the
//!   per-OS library path (DYLD_LIBRARY_PATH on macOS, LD_LIBRARY_PATH on
//!   Linux, PATH prepend on Windows) so `pload ALL` finds TKDESTEP;
//! - `stepread` argument semantics: `stepread <file>
//!   <prefix> *` transfers ALL roots, but only in this exact form — with
//!   fewer arguments the command falls into an interactive menu that spins
//!   forever on EOF, and any other fourth argument transfers roots by name;
//! - DRAW command messages do not reach stdout under `DRAWEXE -f`; only
//!   Tcl `puts` does, so the counts are captured via result substitution
//!   (`puts [nbshapes res]`) between markers.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

use ocad_step::{Driver, GeometryMapper};

/// Our own counts for one file, straight from the mapping layer.
#[derive(Debug, Default)]
struct OurCounts {
    parsed: bool,
    error: Option<String>,
    total: u64,
    vertex: u64,
    edge: u64,
    wire: u64,
    face: u64,
    shell: u64,
    solid: u64,
    skipped: u64,
}

#[derive(Debug, Default)]
struct OcctCounts {
    ran: bool,
    error: Option<String>,
    counts: BTreeMap<&'static str, u64>,
}

const METRICS: [(&str, &str); 6] = [
    ("vertex", "VERTEX"),
    ("edge", "EDGE"),
    ("wire", "WIRE"),
    ("face", "FACE"),
    ("shell", "SHELL"),
    ("solid", "SOLID"),
];

pub fn run(args: &[String]) -> Result<(), String> {
    let mut dataset = std::env::var("OCAD_STEP_DATASET").unwrap_or_default();
    let mut occt_root = std::env::var("OCAD_OCCT_ROOT").unwrap_or_default();
    let mut filter: Option<String> = None;
    let mut limit: Option<usize> = None;
    let mut out: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dataset" => {
                i += 1;
                dataset = args.get(i).cloned().ok_or("--dataset needs a value")?;
            }
            "--occt-root" => {
                i += 1;
                occt_root = args.get(i).cloned().ok_or("--occt-root needs a value")?;
            }
            "--filter" => {
                i += 1;
                filter = Some(args.get(i).cloned().ok_or("--filter needs a value")?);
            }
            "--limit" => {
                i += 1;
                limit = Some(
                    args.get(i)
                        .and_then(|v| v.parse().ok())
                        .ok_or("--limit needs a number")?,
                );
            }
            "--out" => {
                i += 1;
                out = Some(PathBuf::from(
                    args.get(i).cloned().ok_or("--out needs a value")?,
                ));
            }
            other => return Err(format!("unknown argument {other}")),
        }
        i += 1;
    }
    if dataset.is_empty() {
        return Err("no dataset: pass --dataset <dir> or set OCAD_STEP_DATASET".into());
    }
    if occt_root.is_empty() {
        return Err("no OCCT root: pass --occt-root <dir> or set OCAD_OCCT_ROOT".into());
    }

    let drawexe = find_drawexe(Path::new(&occt_root))
        .ok_or_else(|| format!("DRAWEXE not found under {occt_root}/build"))?;

    let mut files: Vec<PathBuf> = std::fs::read_dir(&dataset)
        .map_err(|e| format!("cannot read dataset dir {dataset}: {e}"))?
        .filter_map(|entry| entry.ok())
        .map(|entry| entry.path())
        .filter(|p| {
            matches!(
                p.extension().and_then(|e| e.to_str()),
                Some(ext) if ext.eq_ignore_ascii_case("stp") || ext.eq_ignore_ascii_case("step")
            )
        })
        .collect();
    files.sort();
    if let Some(f) = &filter {
        files.retain(|p| p.to_string_lossy().contains(f));
    }
    if let Some(l) = limit {
        files.truncate(l);
    }
    if files.is_empty() {
        return Err("no .stp/.step files matched".into());
    }
    println!(
        "dataset: {} files (DRAWEXE: {})",
        files.len(),
        drawexe.display()
    );

    let mut compared = 0u64;
    let mut matching = 0u64;
    let mut mismatched = 0u64;
    let mut ours_failed = 0u64;
    let mut occt_failed = 0u64;
    let mut report =
        String::from("| file | metric | ours | occt | verdict |\n|---|---|---|---|---|\n");

    for (n, path) in files.iter().enumerate() {
        let name = path
            .file_name()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default();
        let ours = our_counts(path);
        let occt = occt_counts(path, &drawexe, Path::new(&occt_root));

        if !ours.parsed {
            ours_failed += 1;
            println!(
                "[{}/{}] {name}: OURS FAILED ({})",
                n + 1,
                files.len(),
                ours.error.as_deref().unwrap_or("?")
            );
            report.push_str(&format!(
                "| {name} | - | error | - | ours-failed: {} |\n",
                ours.error.as_deref().unwrap_or("?")
            ));
            continue;
        }
        if occt.error.is_some() || !occt.ran {
            occt_failed += 1;
            println!(
                "[{}/{}] {name}: OCCT FAILED ({})",
                n + 1,
                files.len(),
                occt.error.as_deref().unwrap_or("no counts")
            );
            report.push_str(&format!(
                "| {name} | - | - | error | occt-failed: {} |\n",
                occt.error.as_deref().unwrap_or("no counts")
            ));
            continue;
        }

        compared += 1;
        let mut row_all_match = true;
        let mut row = String::new();
        for (ours_key, occt_key) in METRICS {
            let our_value = match ours_key {
                "vertex" => ours.vertex,
                "edge" => ours.edge,
                "wire" => ours.wire,
                "face" => ours.face,
                "shell" => ours.shell,
                "solid" => ours.solid,
                _ => unreachable!(),
            };
            let occt_value = occt.counts.get(ours_key).copied().unwrap_or(0);
            let verdict = if our_value == occt_value {
                "match"
            } else {
                row_all_match = false;
                "MISMATCH"
            };
            row.push_str(&format!(
                "| {name} | {occt_key} | {our_value} | {occt_value} | {verdict} |\n"
            ));
        }
        if row_all_match {
            matching += 1;
            println!("[{}/{}] {name}: all metrics match", n + 1, files.len());
        } else {
            mismatched += 1;
            println!(
                "[{}/{}] {name}: MISMATCH (total {} entities, {} skipped)",
                n + 1,
                files.len(),
                ours.total,
                ours.skipped
            );
        }
        report.push_str(&row);
    }

    println!();
    println!(
        "summary: {} files, compared {compared} (match {matching}, mismatch {mismatched}), ours-failed {ours_failed}, occt-failed {occt_failed}",
        files.len()
    );
    if let Some(out_path) = out {
        std::fs::write(&out_path, &report)
            .map_err(|e| format!("cannot write report to {}: {e}", out_path.display()))?;
        println!("report: {}", out_path.display());
    }
    Ok(())
}

fn our_counts(path: &Path) -> OurCounts {
    let mut counts = OurCounts::default();
    let bytes = match std::fs::read(path) {
        Ok(b) => b,
        Err(e) => {
            counts.error = Some(format!("read: {e}"));
            return counts;
        }
    };
    let mut driver = Driver::new();
    let mut mapper = GeometryMapper::new();
    let feed =
        |driver: &mut Driver, mapper: &mut GeometryMapper| -> Result<(), ocad_step::StepError> {
            for chunk in bytes.chunks(64 * 1024) {
                driver.feed(chunk, mapper)?;
            }
            driver.finish(mapper)?;
            Ok(())
        };
    if let Err(e) = feed(&mut driver, &mut mapper) {
        counts.error = Some(format!("parse: {e}"));
        return counts;
    }
    let file = match mapper.finalize() {
        Ok(f) => f,
        Err(e) => {
            counts.error = Some(format!("map: {e}"));
            return counts;
        }
    };
    counts.parsed = true;
    counts.total = file.total();
    counts.vertex = file.vertex_points.len() as u64;
    counts.edge = file.edge_curves.len() as u64;
    counts.wire = file.loops.len() as u64;
    counts.face = file.faces.len() as u64;
    counts.shell = file.shells.len() as u64;
    counts.solid = file.solids.len() as u64;
    counts.skipped = file.unsupported.values().sum::<u64>();
    counts
}

fn occt_counts(path: &Path, drawexe: &Path, occt_root: &Path) -> OcctCounts {
    let mut counts = OcctCounts::default();
    // Script and output live in the OS temp dir: DRAW stdout goes to a file
    // instead of a pipe, so a chatty child cannot deadlock on a full pipe
    // buffer and the timeout kill stays safe.
    let run_id = format!(
        "ocad-audit-{}-{}",
        std::process::id(),
        path.file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default()
    );
    let script_path = std::env::temp_dir().join(format!("{run_id}.tcl"));
    let output_path = std::env::temp_dir().join(format!("{run_id}.log"));
    let occt_path = path.to_string_lossy().replace('\\', "/");
    let script = format!(
        "pload ALL\nstepread {occt_path} st *\ntpcompound res\nputs \"BEGIN_COUNTS\"\nputs [nbshapes res]\nputs \"END_COUNTS\"\nexit\n"
    );
    if let Err(e) = std::fs::write(&script_path, &script) {
        counts.error = Some(format!("script: {e}"));
        return counts;
    }
    let output_file = match std::fs::File::create(&output_path) {
        Ok(f) => f,
        Err(e) => {
            counts.error = Some(format!("output file: {e}"));
            return counts;
        }
    };

    let mut command = Command::new(drawexe);
    command
        .arg("-f")
        .arg(&script_path)
        .stdin(Stdio::null())
        .stdout(Stdio::from(
            output_file.try_clone().expect("clone output file"),
        ))
        .stderr(Stdio::from(output_file));
    apply_occt_env(&mut command, occt_root, drawexe);

    let mut child = match command.spawn() {
        Ok(c) => c,
        Err(e) => {
            counts.error = Some(format!("spawn: {e}"));
            return counts;
        }
    };
    let deadline = Instant::now() + Duration::from_secs(120);
    loop {
        match child.try_wait() {
            Ok(Some(status)) => {
                if !status.success() {
                    counts.error = Some(format!("exit {status}"));
                }
                break;
            }
            Ok(None) => {
                if Instant::now() > deadline {
                    let _ = child.kill();
                    let _ = child.wait();
                    counts.error = Some("timeout (120s)".into());
                    return counts;
                }
                std::thread::sleep(Duration::from_millis(50));
            }
            Err(e) => {
                counts.error = Some(format!("wait: {e}"));
                return counts;
            }
        }
    }
    let text = std::fs::read_to_string(&output_path).unwrap_or_default();
    counts.ran = true;
    counts.counts = parse_counts(&text);
    if counts.counts.is_empty() {
        counts.error = Some(format!(
            "no counts in DRAW output ({} bytes): {}",
            text.len(),
            text.lines().last().unwrap_or("")
        ));
    }
    let _ = std::fs::remove_file(&script_path);
    let _ = std::fs::remove_file(&output_path);
    counts
}

fn parse_counts(output: &str) -> BTreeMap<&'static str, u64> {
    let mut counts = BTreeMap::new();
    let mut inside = false;
    for line in output.lines() {
        match line.trim() {
            "BEGIN_COUNTS" => {
                inside = true;
                continue;
            }
            "END_COUNTS" => break,
            _ => {}
        }
        if !inside {
            continue;
        }
        for (label, key) in [
            ("VERTEX", "vertex"),
            ("EDGE", "edge"),
            ("WIRE", "wire"),
            ("FACE", "face"),
            ("SHELL", "shell"),
            ("SOLID", "solid"),
        ] {
            let trimmed = line.trim();
            if trimmed.starts_with(label) && !counts.contains_key(key) {
                if let Some(value) = trimmed.strip_prefix(label).and_then(|rest| {
                    rest.trim()
                        .trim_start_matches(':')
                        .trim()
                        .parse::<u64>()
                        .ok()
                }) {
                    counts.insert(key, value);
                }
            }
        }
    }
    counts
}

pub(crate) fn apply_occt_env(command: &mut Command, occt_root: &Path, drawexe: &Path) {
    command.env("CASROOT", occt_root);
    // Source-tree layouts keep resources at <root>/resources; install
    // prefixes at <root>/share/opencascade/resources.
    let source_resources = occt_root.join("resources");
    let resources = if source_resources.join("DrawResources").is_dir() {
        source_resources
    } else {
        occt_root.join("share/opencascade/resources")
    };
    command.env("CSF_OCCTResourcePath", &resources);
    command.env("DRAWHOME", resources.join("DrawResources"));
    command.env("CSF_DrawPluginDefaults", resources.join("DrawResources"));
    let lib_dir = drawexe
        .parent()
        .and_then(Path::parent)
        .map(|bin| bin.join("lib"))
        .unwrap_or_else(|| PathBuf::from("lib"));
    if cfg!(target_os = "macos") {
        command.env("DYLD_LIBRARY_PATH", &lib_dir);
    } else if cfg!(target_os = "linux") {
        command.env("LD_LIBRARY_PATH", &lib_dir);
    } else if let Some(existing) = std::env::var_os("PATH") {
        let mut paths = lib_dir.clone().into_os_string();
        paths.push(";");
        paths.push(&existing);
        command.env("PATH", paths);
    }
}

/// Finds DRAWEXE under `<root>/build`: macOS/Linux builds land in
/// `build/<platform>/<compiler>/bin`, generic installs in `build/bin`.
pub(crate) fn find_drawexe(occt_root: &Path) -> Option<PathBuf> {
    let build = occt_root.join("build");
    let mut candidates: Vec<PathBuf> = Vec::new();
    // build/<bin>, build/<platform>/<compiler>/bin (e.g.
    // build/mac64/clang/bin) and plain install-prefix <root>/bin, plus
    // DRAWEXE versioned suffixes.
    let mut dirs: Vec<PathBuf> = Vec::new();
    dirs.push(occt_root.join("bin"));
    dirs.push(build.join("bin"));
    if let Ok(entries) = std::fs::read_dir(&build) {
        for entry in entries.filter_map(|e| e.ok()) {
            let p = entry.path();
            if !p.is_dir() {
                continue;
            }
            dirs.push(p.join("bin"));
            if let Ok(sub) = std::fs::read_dir(&p) {
                for sub_entry in sub.filter_map(|e| e.ok()) {
                    let sp = sub_entry.path();
                    if sp.is_dir() {
                        dirs.push(sp.join("bin"));
                    }
                }
            }
        }
    }
    for dir in &dirs {
        for name in ["DRAWEXE", "DRAWEXE.exe"] {
            candidates.push(dir.join(name));
        }
    }
    // Versioned suffixes (DRAWEXE-8.0.2) as fallback.
    for dir in &dirs {
        if let Ok(entries) = std::fs::read_dir(dir) {
            for entry in entries.filter_map(|e| e.ok()) {
                let name = entry.file_name().to_string_lossy().into_owned();
                if name.starts_with("DRAWEXE") && entry.path().is_file() {
                    candidates.push(entry.path());
                }
            }
        }
    }
    candidates
        .into_iter()
        .find(|p| p.is_file())
        .map(|p| p.canonicalize().unwrap_or(p))
}
