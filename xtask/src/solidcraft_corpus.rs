//! SolidCraft gate corpus driver: fetches a pinned read-only sparse snapshot of
//! the SolidCraft v0.60.2 naming designs, design corpus, kernel rig cases and
//! external-corpus manifest, catalogs them, and diffs two snapshots.
//!
//! Running the naming and accuracy gates needs a SolidCraft build and adapter;
//! this tool only tracks and catalogs the gate inputs.
//!
//! Invocation:
//!   cargo xtask solidcraft-corpus fetch [--dir DIR] [--rev REV]
//!   cargo xtask solidcraft-corpus report [--dir DIR] [--out DIR]
//!   cargo xtask solidcraft-corpus diff --old DIR --new DIR [--out FILE]

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

use serde::Serialize;

use crate::corpus_common::{
    RepoSnapshot, diff_maps, ensure_checkout, file_sha256, read_repo_snapshot, rel_path, repo_root,
    short, take_value, verify_head, walk_files, write_json, write_repo_snapshot,
};

const DEFAULT_DIR: &str = "temp/corpus/solidcraft";
const REPO_URL: &str = "https://github.com/tangency-labs/solidcraft.git";
const REPO_PIN: &str = "f4a4d76596666b3144334aeb2e45bb6025b3a83d";
const REPO_PATHS: &[&str] = &[
    "/LICENSE-APACHE",
    "/LICENSE-MIT",
    "/apps/solidcraft-cli/tests/corpus/",
    "/apps/solidcraft-cli/tests/naming_corpus.rs",
    "/apps/solidcraft-cli/tests/design_corpus.rs",
    "/examples/",
    "/tests/action_matrix/designs/",
    "/crates/engine/src/tests/fixtures/",
    "/tests/hole_matrix/old-0.9/",
    "/tests/taper/before-1014/",
    "/tests/projection/before-1508/",
    "/tests/oracle/",
    "/tests/kernel-cases/",
    "/tests/external-corpus.toml",
    "/docs/design/kernel-layer.md",
    "/docs/kernel-support.md",
    "/crates/engine/src/sample.rs",
    "/crates/kernel/examples/occt_matrix.rs",
];
const DESIGN_GROUPS: &[(&str, &str, &str)] = &[
    ("corpus", "apps/solidcraft-cli/tests/corpus", "solidcraft"),
    ("examples", "examples", "json"),
    ("examples/acceptance", "examples/acceptance", "json"),
    ("examples/regressions", "examples/regressions", "json"),
    ("examples/demo", "examples/demo", "json"),
    ("typical", "tests/action_matrix/designs", "json"),
    ("typical", "tests/action_matrix/designs", "sc"),
    ("fixtures", "crates/engine/src/tests/fixtures", "sc"),
    ("hole_matrix", "tests/hole_matrix/old-0.9", "json"),
    ("taper", "tests/taper/before-1014", "json"),
    ("projection", "tests/projection/before-1508", "json"),
];
const GATE_FILES: &[&str] = &[
    "apps/solidcraft-cli/tests/naming_corpus.rs",
    "apps/solidcraft-cli/tests/design_corpus.rs",
    "tests/external-corpus.toml",
    "docs/design/kernel-layer.md",
    "docs/kernel-support.md",
    "crates/engine/src/sample.rs",
    "crates/kernel/examples/occt_matrix.rs",
    "tests/kernel-cases/README.md",
];

pub fn run(args: &[String]) -> Result<(), String> {
    let Some(command) = args.first().map(String::as_str) else {
        return Err(usage());
    };
    match command {
        "fetch" => cmd_fetch(&args[1..]),
        "report" => cmd_report(&args[1..]),
        "diff" => cmd_diff(&args[1..]),
        other => Err(format!(
            "unknown solidcraft-corpus command {other}; {}",
            usage()
        )),
    }
}

fn usage() -> String {
    "usage: cargo xtask solidcraft-corpus <fetch|report|diff> [...]\
     \n  fetch  [--dir DIR] [--rev REV]\
     \n  report [--dir DIR] [--out DIR]\
     \n  diff   --old DIR --new DIR [--out FILE]"
        .into()
}

fn default_dir() -> PathBuf {
    repo_root().join(DEFAULT_DIR)
}

fn cmd_fetch(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut rev = REPO_PIN.to_string();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--rev" => rev = take_value(args, &mut i, "--rev")?,
            other => return Err(format!("unknown fetch argument {other}")),
        }
        i += 1;
    }
    let patterns: Vec<String> = REPO_PATHS.iter().map(|path| (*path).to_string()).collect();
    let commit = ensure_checkout(&dir.join("repo"), REPO_URL, &rev, &patterns)?;
    write_repo_snapshot(&dir, REPO_URL, &commit)?;
    println!(
        "solidcraft-corpus fetched: repo {} in {}",
        short(&commit),
        dir.display()
    );
    Ok(())
}

fn read_snapshot(dir: &Path) -> Result<RepoSnapshot, String> {
    let snapshot = read_repo_snapshot(
        dir,
        &format!(
            "run `cargo xtask solidcraft-corpus fetch --dir {}` first",
            dir.display()
        ),
    )?;
    verify_head(&dir.join("repo"), &snapshot.repo_rev)?;
    Ok(snapshot)
}

#[derive(Clone, Debug, Serialize, PartialEq, Eq)]
struct DesignFile {
    group: String,
    path: String,
    bytes: u64,
    sha256: String,
}

#[derive(Clone, Debug, Serialize, PartialEq, Eq)]
struct KernelCase {
    area: String,
    id: String,
    recipe: String,
    expected: bool,
    recipe_sha256: String,
    expected_sha256: String,
}

#[derive(Clone, Debug, Serialize, PartialEq, Eq)]
struct GateFile {
    path: String,
    bytes: u64,
    sha256: String,
}

#[derive(Serialize)]
struct Summary {
    repo_rev: String,
    naming_design_files: usize,
    naming_samples: usize,
    naming_designs_total: usize,
    naming_groups: BTreeMap<String, usize>,
    kernel_cases: usize,
    kernel_areas: BTreeMap<String, usize>,
    kernel_known_failing: usize,
    external_sources: usize,
    external_files: usize,
    gate_files: Vec<GateFile>,
}

struct Scanned {
    snapshot: RepoSnapshot,
    summary: Summary,
    designs: Vec<DesignFile>,
    cases: Vec<KernelCase>,
}

fn direct_files(dir: &Path, ext: &str) -> Result<Vec<PathBuf>, String> {
    if !dir.is_dir() {
        return Ok(Vec::new());
    }
    let entries = fs::read_dir(dir).map_err(|e| format!("cannot read {}: {e}", dir.display()))?;
    let mut files = Vec::new();
    for entry in entries {
        let entry = entry.map_err(|e| format!("cannot read {}: {e}", dir.display()))?;
        let path = entry.path();
        if path.is_file()
            && path
                .extension()
                .and_then(|value| value.to_str())
                .is_some_and(|value| value == ext)
        {
            files.push(path);
        }
    }
    files.sort();
    Ok(files)
}

fn count_external(text: &str) -> (usize, usize) {
    let mut sources = 0usize;
    let mut files = 0usize;
    for line in text.lines() {
        match line.trim() {
            "[[source]]" => sources += 1,
            "[[file]]" => files += 1,
            _ => {}
        }
    }
    (sources, files)
}

fn scan(dir: &Path) -> Result<Scanned, String> {
    let snapshot = read_snapshot(dir)?;
    let repo = dir.join("repo");
    let mut designs = Vec::new();
    let mut naming_groups = BTreeMap::new();
    for (group, subdir, ext) in DESIGN_GROUPS {
        let root = repo.join(subdir);
        for path in direct_files(&root, ext)? {
            let rel = rel_path(&repo, &path);
            let bytes = fs::metadata(&path)
                .map_err(|e| format!("cannot stat {}: {e}", path.display()))?
                .len();
            designs.push(DesignFile {
                group: (*group).to_string(),
                path: rel,
                bytes,
                sha256: file_sha256(&path)?,
            });
            *naming_groups.entry((*group).to_string()).or_default() += 1;
        }
    }
    let oracle_root = repo.join("tests/oracle");
    if oracle_root.is_dir() {
        let entries = fs::read_dir(&oracle_root)
            .map_err(|e| format!("cannot read {}: {e}", oracle_root.display()))?;
        let mut recipes = Vec::new();
        for entry in entries {
            let entry = entry.map_err(|e| format!("cannot read {}: {e}", oracle_root.display()))?;
            let recipe = entry.path().join("recipe.json");
            if recipe.is_file() {
                recipes.push(recipe);
            }
        }
        recipes.sort();
        for path in recipes {
            let rel = rel_path(&repo, &path);
            let bytes = fs::metadata(&path)
                .map_err(|e| format!("cannot stat {}: {e}", path.display()))?
                .len();
            designs.push(DesignFile {
                group: "oracle".to_string(),
                path: rel,
                bytes,
                sha256: file_sha256(&path)?,
            });
            *naming_groups.entry("oracle".to_string()).or_default() += 1;
        }
    }
    designs.sort_by(|a, b| a.path.cmp(&b.path));
    let sample_text =
        fs::read_to_string(repo.join("crates/engine/src/sample.rs")).unwrap_or_default();
    let naming_samples = sample_text
        .lines()
        .filter(|line| line.contains("Sample { name:"))
        .count();
    let naming_design_files = designs.len();
    let naming_designs_total = naming_design_files + naming_samples;

    let cases_root = repo.join("tests/kernel-cases");
    let mut recipe_paths = Vec::new();
    walk_files(&cases_root, &mut recipe_paths)?;
    recipe_paths.sort();
    let mut cases = Vec::new();
    let mut kernel_areas = BTreeMap::new();
    for path in recipe_paths {
        if path.file_name().and_then(|name| name.to_str()) != Some("recipe.json") {
            continue;
        }
        let Some(case_dir) = path.parent() else {
            continue;
        };
        let id = rel_path(&cases_root, case_dir);
        if id.is_empty() {
            continue;
        }
        let area = id.split('/').next().unwrap_or("").to_string();
        let expected_path = case_dir.join("expected.json");
        let expected = expected_path.is_file();
        let recipe_sha256 = file_sha256(&path)?;
        let expected_sha256 = if expected {
            file_sha256(&expected_path)?
        } else {
            String::new()
        };
        *kernel_areas.entry(area.clone()).or_default() += 1;
        cases.push(KernelCase {
            area,
            id: id.clone(),
            recipe: rel_path(&repo, &path),
            expected,
            recipe_sha256,
            expected_sha256,
        });
    }
    cases.sort_by(|a, b| a.id.cmp(&b.id));

    let mut known_failing = 0usize;
    let mut known_paths = Vec::new();
    walk_files(&cases_root, &mut known_paths)?;
    for path in known_paths {
        if path.file_name().and_then(|name| name.to_str()) != Some("KNOWN_FAILING") {
            continue;
        }
        let text = fs::read_to_string(&path)
            .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        known_failing += text
            .lines()
            .map(str::trim)
            .filter(|line| !line.is_empty() && !line.starts_with('#'))
            .count();
    }

    let external_text =
        fs::read_to_string(repo.join("tests/external-corpus.toml")).unwrap_or_default();
    let (external_sources, external_files) = count_external(&external_text);

    let mut gate_files = Vec::new();
    for rel in GATE_FILES {
        let path = repo.join(rel);
        if !path.is_file() {
            continue;
        }
        let bytes = fs::metadata(&path)
            .map_err(|e| format!("cannot stat {}: {e}", path.display()))?
            .len();
        gate_files.push(GateFile {
            path: (*rel).to_string(),
            bytes,
            sha256: file_sha256(&path)?,
        });
    }

    let summary = Summary {
        repo_rev: snapshot.repo_rev.clone(),
        naming_design_files,
        naming_samples,
        naming_designs_total,
        naming_groups,
        kernel_cases: cases.len(),
        kernel_areas,
        kernel_known_failing: known_failing,
        external_sources,
        external_files,
        gate_files,
    };
    Ok(Scanned {
        snapshot,
        summary,
        designs,
        cases,
    })
}

fn cmd_report(args: &[String]) -> Result<(), String> {
    let mut dir = default_dir();
    let mut out: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            other => return Err(format!("unknown report argument {other}")),
        }
        i += 1;
    }
    let out_dir = out.unwrap_or_else(|| dir.join("report"));
    fs::create_dir_all(&out_dir)
        .map_err(|e| format!("cannot create {}: {e}", out_dir.display()))?;
    let scanned = scan(&dir)?;
    let summary_path = out_dir.join("summary.json");
    write_json(&summary_path, &scanned.summary)?;

    let mut designs_tsv = String::from("group\tpath\tbytes\tsha256\n");
    for design in &scanned.designs {
        let _ = writeln!(
            designs_tsv,
            "{}\t{}\t{}\t{}",
            design.group, design.path, design.bytes, design.sha256
        );
    }
    let designs_path = out_dir.join("naming_designs.tsv");
    fs::write(&designs_path, designs_tsv)
        .map_err(|e| format!("cannot write {}: {e}", designs_path.display()))?;

    let mut cases_tsv =
        String::from("area\tid\trecipe\texpected\trecipe_sha256\texpected_sha256\n");
    for case in &scanned.cases {
        let _ = writeln!(
            cases_tsv,
            "{}\t{}\t{}\t{}\t{}\t{}",
            case.area,
            case.id,
            case.recipe,
            case.expected,
            case.recipe_sha256,
            case.expected_sha256
        );
    }
    let cases_path = out_dir.join("kernel_cases.tsv");
    fs::write(&cases_path, cases_tsv)
        .map_err(|e| format!("cannot write {}: {e}", cases_path.display()))?;

    let mut gate_tsv = String::from("path\tbytes\tsha256\n");
    for file in &scanned.summary.gate_files {
        let _ = writeln!(gate_tsv, "{}\t{}\t{}", file.path, file.bytes, file.sha256);
    }
    let gate_path = out_dir.join("gate_files.tsv");
    fs::write(&gate_path, gate_tsv)
        .map_err(|e| format!("cannot write {}: {e}", gate_path.display()))?;

    let s = &scanned.summary;
    println!(
        "solidcraft-corpus snapshot: repo {} naming_designs={} (files={} samples={}) kernel_cases={} areas={} known_failing={} external={} sources/{} files",
        short(&s.repo_rev),
        s.naming_designs_total,
        s.naming_design_files,
        s.naming_samples,
        s.kernel_cases,
        s.kernel_areas.len(),
        s.kernel_known_failing,
        s.external_sources,
        s.external_files
    );
    println!(
        "naming groups: {}",
        s.naming_groups
            .iter()
            .map(|(group, count)| format!("{group}={count}"))
            .collect::<Vec<_>>()
            .join(" ")
    );
    println!(
        "kernel areas: {}",
        s.kernel_areas
            .iter()
            .map(|(area, count)| format!("{area}={count}"))
            .collect::<Vec<_>>()
            .join(" ")
    );
    println!("wrote {}", summary_path.display());
    Ok(())
}

fn cmd_diff(args: &[String]) -> Result<(), String> {
    let mut old_dir: Option<PathBuf> = None;
    let mut new_dir: Option<PathBuf> = None;
    let mut out: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--old" => old_dir = Some(PathBuf::from(take_value(args, &mut i, "--old")?)),
            "--new" => new_dir = Some(PathBuf::from(take_value(args, &mut i, "--new")?)),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            other => return Err(format!("unknown diff argument {other}")),
        }
        i += 1;
    }
    let old_dir = old_dir.ok_or("diff needs --old DIR")?;
    let new_dir = new_dir.ok_or("diff needs --new DIR")?;
    let old = scan(&old_dir)?;
    let new = scan(&new_dir)?;
    let old_designs: BTreeMap<String, String> = old
        .designs
        .iter()
        .map(|design| (design.path.clone(), design.sha256.clone()))
        .collect();
    let new_designs: BTreeMap<String, String> = new
        .designs
        .iter()
        .map(|design| (design.path.clone(), design.sha256.clone()))
        .collect();
    let design_diff = diff_maps(&old_designs, &new_designs);
    let case_key = |case: &KernelCase| {
        format!(
            "{}|{}|{}|{}",
            case.area, case.recipe_sha256, case.expected_sha256, case.expected
        )
    };
    let old_cases: BTreeMap<String, String> = old
        .cases
        .iter()
        .map(|case| (case.id.clone(), case_key(case)))
        .collect();
    let new_cases: BTreeMap<String, String> = new
        .cases
        .iter()
        .map(|case| (case.id.clone(), case_key(case)))
        .collect();
    let case_diff = diff_maps(&old_cases, &new_cases);
    let old_gates: BTreeMap<String, String> = old
        .summary
        .gate_files
        .iter()
        .map(|file| (file.path.clone(), file.sha256.clone()))
        .collect();
    let new_gates: BTreeMap<String, String> = new
        .summary
        .gate_files
        .iter()
        .map(|file| (file.path.clone(), file.sha256.clone()))
        .collect();
    let gate_diff = diff_maps(&old_gates, &new_gates);
    println!(
        "solidcraft-corpus diff: repo {} -> {} designs {} -> {} cases {} -> {}",
        short(&old.snapshot.repo_rev),
        short(&new.snapshot.repo_rev),
        old.summary.naming_designs_total,
        new.summary.naming_designs_total,
        old.summary.kernel_cases,
        new.summary.kernel_cases
    );
    for (label, list) in [
        ("designs added", &design_diff.added),
        ("designs removed", &design_diff.removed),
        ("designs changed", &design_diff.changed),
        ("cases added", &case_diff.added),
        ("cases removed", &case_diff.removed),
        ("cases changed", &case_diff.changed),
        ("gate files added", &gate_diff.added),
        ("gate files removed", &gate_diff.removed),
        ("gate files changed", &gate_diff.changed),
    ] {
        if !list.is_empty() {
            println!("{label} ({}): {}", list.len(), list.join(", "));
        }
    }
    if let Some(out) = out {
        if let Some(parent) = out.parent() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
        }
        let json = serde_json::json!({
            "old_rev": old.snapshot.repo_rev,
            "new_rev": new.snapshot.repo_rev,
            "old_designs": old.summary.naming_designs_total,
            "new_designs": new.summary.naming_designs_total,
            "old_cases": old.summary.kernel_cases,
            "new_cases": new.summary.kernel_cases,
            "designs_added": design_diff.added,
            "designs_removed": design_diff.removed,
            "designs_changed": design_diff.changed,
            "cases_added": case_diff.added,
            "cases_removed": case_diff.removed,
            "cases_changed": case_diff.changed,
            "gate_files_added": gate_diff.added,
            "gate_files_removed": gate_diff.removed,
            "gate_files_changed": gate_diff.changed,
        });
        write_json(&out, &json)?;
        println!("wrote {}", out.display());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counts_external_corpus_blocks() {
        let text = "[[source]]\nname = \"a\"\n\n[[file]]\nname = \"b\"\n\n[[file]]\n";
        assert_eq!(count_external(text), (1, 2));
    }

    #[test]
    fn counts_no_blocks_in_empty_text() {
        assert_eq!(count_external(""), (0, 0));
    }
}
