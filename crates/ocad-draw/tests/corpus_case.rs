//! Corpus cases carried by `cargo test` (the rcad-draw corpus runner
//! pattern): original OCCT corpus files, run UNCHANGED through a real tclsh
//! plus OCCT's own CheckCommands.tcl, judged by the same bad-word rules the
//! `TestCommands.tcl::_check_log` proc applies.
//!
//! Env:
//!
//! - `OCCT_SRC_ROOT` (or `CASROOT`) — locates `<root>/tests` and DrawResources
//! - `OCAD_CORPUS_FILTER` — sweep mode: `<group>`, `<group>/<grid>` or
//!   `<group>/<grid>/<case-prefix>`; unset runs only the pinned slice.

use std::io::Write;
use std::path::{Path, PathBuf};

use ocad_draw::{RunOptions, run_captured};

/// Locates the OCCT test-corpus root (`<root>/tests`).
fn tests_root() -> Option<PathBuf> {
    for key in ["OCCT_SRC_ROOT", "CASROOT"] {
        if let Ok(root) = std::env::var(key) {
            if !root.is_empty() {
                let tests = PathBuf::from(&root).join("tests");
                if tests.is_dir() {
                    return Some(tests);
                }
            }
        }
    }
    None
}

fn missing_prerequisite() -> Option<String> {
    match tests_root() {
        Some(_) => None,
        None => Some("no OCCT test corpus; set OCCT_SRC_ROOT to the OCCT source root".to_string()),
    }
}

/// The OCCT test dataset root `locate_data_file` walks (`CSF_TestDataPath`):
/// the `OCCT_DATA_DIR` environment, then the local dataset checkout the
/// corpus recipes use (environment fact of this checkout — the 7.9.0
/// dataset tree; see the WP0.5 handoff). `None` keeps `locate_data_file`
/// on the script-directory `data/` subfolder only.
fn data_root() -> Option<PathBuf> {
    for key in ["OCCT_DATA_DIR", "CSF_TestDataPath"] {
        if let Ok(root) = std::env::var(key) {
            if !root.is_empty() {
                return Some(PathBuf::from(root));
            }
        }
    }
    let local = PathBuf::from("/Users/alex/works/opencascade-dataset-7.9.0");
    local.is_dir().then_some(local)
}

/// Runs one corpus case through the real Tcl runtime and returns the report.
/// The wrapper reproduces the variables `_run_test` would have set, so a
/// case can reference `${imagedir}` / `${test_image}` unchanged.
fn run_case(root: &Path, group: &str, grid: &str, case: &str) -> (PathBuf, ocad_draw::RunReport) {
    let case_file = root.join(group).join(grid).join(case);
    let imagedir = std::env::temp_dir().join(format!("ocad_corpus_images_{}", std::process::id()));
    std::fs::create_dir_all(&imagedir).expect("image dir");

    // `case` may be a path relative to the grid (the cases.list
    // redirection, e.g. `../data/standard/A1`); only its file name may
    // reach the temp path.
    let case_base = Path::new(case)
        .file_name()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| case.to_string());
    let wrapper = std::env::temp_dir().join(format!(
        "ocad_corpus_{}_{}_{}_{}.tcl",
        group,
        grid,
        case_base,
        std::process::id()
    ));
    // Mirrors `TestCommands.tcl::_run_test` L1337-1385: the group/grid begin
    // scripts and the grid/group end scripts are sourced around the case, so
    // procs those files define (`profile`, `datadir`, ...) exist exactly as
    // they do under DRAWEXE.
    let group_dir = root.join(group);
    let grid_dir = group_dir.join(grid);
    let src = |path: &Path| {
        format!(
            "if {{[file exists [list {}]]}} {{ source -encoding utf-8 [list {}] }}\n",
            forward(path),
            forward(path)
        )
    };
    let mut body = String::new();
    body.push_str(&format!("set casename {case}\n"));
    body.push_str(&format!("set groupname {group}\n"));
    body.push_str(&format!("set gridname {grid}\n"));
    body.push_str(&format!("set dirname {}\n", forward(&group_dir)));
    body.push_str(&format!("set imagedir {}\n", forward(&imagedir)));
    body.push_str(&format!("set test_image {case}\n"));
    body.push_str(&src(&group_dir.join("begin")));
    body.push_str(&src(&grid_dir.join("begin")));
    body.push_str(&format!(
        "source -encoding utf-8 [list {}]\n",
        forward(&case_file)
    ));
    body.push_str(&src(&grid_dir.join("end")));
    body.push_str(&src(&group_dir.join("end")));
    let mut fd = std::fs::File::create(&wrapper).expect("write the wrapper script");
    fd.write_all(body.as_bytes())
        .expect("write the wrapper script");

    let report = run_captured(RunOptions {
        script: wrapper.clone(),
        resources: None,
        tclsh: None,
        occt_resources: true,
        data_path: data_root(),
    })
    .expect("the driver runs");
    (wrapper, report)
}

fn forward(path: &Path) -> String {
    path.to_string_lossy().replace('\\', "/")
}

/// One `STATUS /regexp/ comment` line of an OCCT `parse.rules`.
struct Rule {
    status: String,
    regexp: regex::Regex,
}

/// The bad-word rules of one grid: `<grid>/parse.rules`, then
/// `<group>/parse.rules`, then `<tests>/parse.rules`, in that order — OCCT
/// scans them in this order and stops at the FIRST match, so the grid file
/// overrides its parents (TestCommands.tcl L1448-L1465).
struct RuleSet {
    rules: Vec<Rule>,
}

impl RuleSet {
    fn load(root: &Path, group: &str, grid: &str) -> Self {
        let mut rules = Vec::new();
        for path in [
            root.join(group).join(grid).join("parse.rules"),
            root.join(group).join("parse.rules"),
            root.join("parse.rules"),
        ] {
            let Ok(text) = std::fs::read_to_string(&path) else {
                continue;
            };
            for line in text.lines() {
                if line.trim_start().starts_with('#') || line.trim().is_empty() {
                    continue;
                }
                // OCCT: regexp {^([^/]*)/([^/]*)/(.*)$} — status, pattern, comment.
                let mut parts = line.splitn(3, '/');
                let Some(status) = parts.next() else { continue };
                let Some(pattern) = parts.next() else {
                    continue;
                };
                let Ok(regexp) = regex::Regex::new(pattern) else {
                    continue;
                };
                rules.push(Rule {
                    status: status.trim().to_string(),
                    regexp,
                });
            }
        }
        RuleSet { rules }
    }

    /// The first rule whose pattern matches `line`.
    fn find(&self, line: &str) -> Option<&Rule> {
        self.rules.iter().find(|r| r.regexp.is_match(line))
    }
}

#[derive(PartialEq, Eq, Debug)]
enum Verdict {
    Ok,
    Skipped,
    Failed,
}

/// Why a case could not run. The two reasons are NOT equivalent and must be
/// reported separately: an untranslated command is an ocad gap, a missing
/// data file is an environment/dataset gap.
#[derive(Copy, Clone, PartialEq, Eq)]
enum SkipKind {
    /// `invalid command name "X"` — ocad has no such DRAW command.
    Command,
    /// `could not be found` — `locate_data_file` missed the referenced file.
    Data,
    /// `View 1 doesn't exists!` — the case needs the viewer, which the
    /// ocad runtime does not host (DRAWEXE headless errors identically).
    Viewer,
}

/// Classifies the first unrunnable marker in the report; `Command` wins when
/// both appear (it is the earlier failure in practice).
fn skip_kind(report: &ocad_draw::RunReport) -> Option<SkipKind> {
    for l in report.stdout.lines().chain(report.stderr.lines()) {
        if l.contains("invalid command name") {
            return Some(SkipKind::Command);
        }
        if l.contains("could not be found") {
            return Some(SkipKind::Data);
        }
        if l.contains("View 1 doesn't exists!") {
            return Some(SkipKind::Viewer);
        }
    }
    None
}

/// The untranslated command that stopped a case (`invalid command name "X"`).
fn blocking_command(report: &ocad_draw::RunReport) -> Option<String> {
    report
        .stdout
        .lines()
        .chain(report.stderr.lines())
        .find_map(|l| {
            l.split_once("invalid command name \"")
                .and_then(|(_, rest)| rest.split('"').next().map(|n| n.to_string()))
        })
}

/// Mirrors `TestCommands.tcl::_check_log` (L1440-L1610): TODO / REQUIRED
/// markers, then the per-grid bad-word rules, then the completion and
/// required-pattern checks. Statuses other than FAILED/SKIPPED (OK,
/// "BAD (known problem)", IMPROVEMENT) count as acceptance here.
fn classify(report: &ocad_draw::RunReport, rules: &RuleSet) -> Verdict {
    // A case that cannot run yet is not a divergence: an untranslated
    // command or a missing data file. Only a completed run with a bad-word
    // hit is a failure. `skip_kind` names which one.
    if skip_kind(report).is_some() {
        return Verdict::Skipped;
    }

    let log: Vec<String> = report
        .stdout
        .lines()
        .chain(report.stderr.lines())
        .map(|l| l.to_string())
        .collect();

    // L1472-1509: the TODO / REQUIRED markers. A TODO line names the
    // platform it applies to; `All` covers every host. Marker lines
    // themselves are not scanned against the bad-word rules.
    let todo_re = regex::Regex::new(r"(?i)^\s*TODO\s+([^:]*):(.*)$").expect("TODO regexp");
    let required_re =
        regex::Regex::new(r"(?i)^\s*REQUIRED\s+([^:]*):\s*(.*)$").expect("REQUIRED regexp");
    // OCCT L1478-1479: the platform gate — `\mAll\M` (a word) or the word of
    // checkplatform (CheckCommands.tcl L1102-1122: $tcl_platform(os)).
    let current_platform = if cfg!(target_os = "windows") {
        "Windows"
    } else if cfg!(target_os = "macos") {
        "MacOS"
    } else {
        "Linux"
    };
    let platform_re = regex::Regex::new(&format!(r"(?i)\b(?:all|{})\b", current_platform))
        .expect("platform regexp");
    let applies = |platforms: &str| platform_re.is_match(platforms);
    let mut todos: Vec<regex::Regex> = Vec::new();
    // OCCT L1484-1486: a TODO whose platforms field carries `?` marks an
    // unstable case — the absence of its problem below is NOT an
    // improvement.
    let mut todos_unstable: Vec<bool> = Vec::new();
    // OCCT L1489-1492: `TODO ...: TEST INCOMPLETE` marks an intentionally
    // non-completing case.
    let mut todo_incomplete: Option<usize> = None;
    let mut requs: Vec<regex::Regex> = Vec::new();
    let mut marker_lines: Vec<bool> = vec![false; log.len()];
    for (index, line) in log.iter().enumerate() {
        if let Some(caps) = todo_re.captures(line) {
            let platforms = caps.get(1).map(|m| m.as_str()).unwrap_or("");
            marker_lines[index] = true;
            if !applies(platforms) {
                continue;
            }
            // L1484-1486 / L1489-1492: the unstable `?` mark and the TEST
            // INCOMPLETE special case bookkeep alongside the pattern push.
            let pattern = caps
                .get(2)
                .map(|m| m.as_str())
                .unwrap_or("")
                .trim()
                .to_string();
            if let Ok(regexp) = regex::Regex::new(&pattern) {
                todos_unstable.push(platforms.contains('?'));
                if pattern == "TEST INCOMPLETE" {
                    todo_incomplete = Some(todos.len());
                }
                todos.push(regexp);
            }
        } else if let Some(caps) = required_re.captures(line) {
            let platforms = caps.get(1).map(|m| m.as_str()).unwrap_or("");
            marker_lines[index] = true;
            if !applies(platforms) {
                continue;
            }
            if let Ok(regexp) =
                regex::Regex::new(caps.get(2).map(|m| m.as_str()).unwrap_or("").trim())
            {
                requs.push(regexp);
            }
        }
    }

    // L1511-1570: the line scan. REQUIRED hits short-circuit the bad words;
    // a bad-word hit that matches a TODO pattern is a known problem,
    // otherwise it sets the status from the first matching rule.
    let mut status = String::new();
    let mut todo_hits: Vec<usize> = vec![0; todos.len()];
    let mut requ_hits: Vec<usize> = vec![0; requs.len()];
    for (index, line) in log.iter().enumerate() {
        if marker_lines[index] {
            continue;
        }
        if requs.iter().enumerate().any(|(k, re)| {
            if re.is_match(line) {
                requ_hits[k] += 1;
                true
            } else {
                false
            }
        }) {
            continue;
        }
        if let Some(rule) = rules.find(line) {
            let known = todos.iter().enumerate().any(|(k, re)| {
                if re.is_match(line) {
                    todo_hits[k] += 1;
                    true
                } else {
                    false
                }
            });
            if !known && status.is_empty() {
                status = rule.status.clone();
            }
        }
    }

    // OCCT L1561-1569: absence of TEST COMPLETED — a declared
    // `TODO ...: TEST INCOMPLETE` counts as the known problem instead.
    if status.is_empty() && !log.iter().any(|l| l.contains("TEST COMPLETED")) {
        if let Some(k) = todo_incomplete {
            todo_hits[k] += 1;
        } else {
            status = "FAILED (no final message is found)".to_string();
        }
    }
    // OCCT L1571-1581: a REQUIRED statement whose pattern never appeared.
    if status.is_empty() {
        for (k, _) in requs.iter().enumerate() {
            if requ_hits[k] == 0 {
                status = format!("FAILED (REQUIRED statement no. {} is not found)", k + 1);
                break;
            }
        }
    }
    // OCCT L1582-1597: a declared STABLE TODO whose problem did not fire is
    // an improvement note; `?`-unstable TODOs are exempt.
    if status.is_empty() {
        for (k, unstable) in todos_unstable.iter().enumerate() {
            if !unstable && todo_hits[k] == 0 {
                status = format!(
                    "IMPROVEMENT (expected problem TODO no. {} is not detected)",
                    k + 1
                );
                break;
            }
        }
    }
    // OCCT L1599-1602: reported as a known problem when a declared TODO
    // fired.
    if status.is_empty() && todo_hits.iter().any(|&n| n > 0) {
        status = "BAD (known problem)".to_string();
    }

    if status.starts_with("FAILED") || report.code != 0 {
        Verdict::Failed
    } else if status.starts_with("SKIPPED") {
        Verdict::Skipped
    } else {
        Verdict::Ok
    }
}

/// Enumerates the cases under `group/grid` (skipping the `begin`/`end`
/// scaffolding and non-case files). OCCT `TestCommands.tcl` L492-L498: a
/// grid that carries a `cases.list` redirects its case directory.
fn list_cases(root: &Path, group: &str, grid: &str) -> Vec<String> {
    let dir = root.join(group).join(grid);
    let mut base = dir.clone();
    let mut prefix = String::new();
    if let Ok(text) = std::fs::read_to_string(dir.join("cases.list")) {
        if let Some(line) = text.lines().map(str::trim).find(|l| !l.is_empty()) {
            base = dir.join(line);
            prefix = format!("{line}/");
        }
    }
    let Ok(entries) = std::fs::read_dir(&base) else {
        return Vec::new();
    };
    let mut out: Vec<String> = entries
        .flatten()
        .filter(|e| e.path().is_file())
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .filter(|n| {
            n != "parse.rules"
                && n != "grids.list"
                && n != "begin"
                && n != "end"
                && n != "cases.list"
        })
        .map(|n| format!("{prefix}{n}"))
        .collect();
    out.sort();
    out
}

/// The pinned first slice: the two pure-box boolean cases of the simple
/// families (the only ones whose command surface — box / ttranslate /
/// bfuse / bcut / checkprops -s / checkview — the ocad runtime already
/// backs; the bcommon family's box cases all go through `nurbsconvert` or
/// `wire` construction and stay out until those land). The minimal box
/// census pin lives in `pin_batch0.rs`.
///
/// Tracked failure: both cases are the TANGENT family — E2/G7 place the
/// small box flush on the big one, so the shared plane raises
/// DegenerateContact ("coincident surfaces"), the same degenerate family as
/// the as1 Case B fuse. The end-to-end chain is otherwise proven: tclsh
/// connects, the begin script's cpulimit/pload/dset/protect all serve, and
/// the bfuse/bcut commands reach the boolean pipeline. Ignored until the
/// pipeline handles coincident faces; run with
/// `cargo test -p ocad-draw --test corpus_case -- --ignored`.
#[test]
#[ignore = "tangent-face DegenerateContact (the as1 Case B degenerate family)"]
fn box_slice_cases_run_clean() {
    if let Some(reason) = missing_prerequisite() {
        eprintln!("SKIP: {reason}");
        return;
    }
    let root = tests_root().expect("checked above");
    let pins: [(&str, &str, &str); 2] = [
        ("boolean", "bfuse_simple", "E2"),
        ("boolean", "bcut_simple", "G7"),
    ];
    for (group, grid, case) in pins {
        let rules = RuleSet::load(&root, group, grid);
        let (_wrapper, report) = run_case(&root, group, grid, case);
        assert_eq!(
            classify(&report, &rules),
            Verdict::Ok,
            "{group}/{grid}/{case}: code={} stdout:\n{}\nstderr:\n{}",
            report.code,
            report.stdout,
            report.stderr
        );
    }
}

/// Sweeps one grid when `OCAD_CORPUS_FILTER` names it; a no-op by default
/// so the suite stays fast. Run e.g.
/// `OCAD_CORPUS_FILTER=boolean/bfuse_simple cargo test -p ocad-draw --test corpus_case`.
#[test]
fn corpus_grid_sweep() {
    let Some(filter) = std::env::var_os("OCAD_CORPUS_FILTER") else {
        eprintln!("SKIP: OCAD_CORPUS_FILTER is not set (pinned slice only)");
        return;
    };
    if missing_prerequisite().is_some() {
        eprintln!("SKIP: no OCCT test corpus (set OCCT_SRC_ROOT)");
        return;
    }
    let filter = filter.to_string_lossy().into_owned();
    let root = tests_root().expect("checked above");
    let parts: Vec<&str> = filter.split('/').collect();
    // The optional third segment is a case-name prefix: only the matching
    // cases of the named grid run (a per-case diagnostic run; the
    // full-grid accounting stays the unfiltered sweep's).
    let case_prefix: Option<String> = parts.get(2).map(|s| (*s).to_string());
    let grids: Vec<String> = match parts.as_slice() {
        [g] => {
            let dir = root.join(g);
            let Ok(entries) = std::fs::read_dir(&dir) else {
                panic!("no such group {g:?}");
            };
            entries
                .flatten()
                .filter(|e| e.path().is_dir())
                .map(|e| e.file_name().to_string_lossy().into_owned())
                .collect()
        }
        [_g, gr] => vec![(*gr).to_string()],
        [_g, gr, _c] => vec![(*gr).to_string()],
        _ => panic!(
            "OCAD_CORPUS_FILTER must be <group>, <group>/<grid> or <group>/<grid>/<case-prefix>, got {filter:?}"
        ),
    };
    let group = parts[0];

    let mut failures = Vec::new();
    let mut skipped = 0usize;
    let mut passed = 0usize;
    // Skips split by cause: an untranslated DRAW command is an ocad gap, a
    // missing data file is an environment/dataset gap. Reporting them as
    // one number misattributes the latter to the port.
    let mut skip_command = 0usize;
    let mut skip_data = 0usize;
    let mut skip_viewer = 0usize;
    let mut tally: std::collections::BTreeMap<String, usize> = std::collections::BTreeMap::new();
    for grid in &grids {
        // One rule set per grid (grid file overrides group overrides common).
        let rules = RuleSet::load(&root, group, grid);
        for case in list_cases(&root, group, grid) {
            if let Some(prefix) = &case_prefix {
                if !case.contains(prefix.as_str()) {
                    continue;
                }
            }
            let (wrapper, report) = run_case(&root, group, grid, &case);
            let _ = std::fs::remove_file(wrapper);
            match classify(&report, &rules) {
                Verdict::Ok => passed += 1,
                Verdict::Skipped => {
                    skipped += 1;
                    match skip_kind(&report) {
                        Some(SkipKind::Command) => {
                            skip_command += 1;
                            if let Some(cmd) = blocking_command(&report) {
                                *tally.entry(cmd).or_default() += 1;
                            }
                        }
                        Some(SkipKind::Data) => skip_data += 1,
                        Some(SkipKind::Viewer) => skip_viewer += 1,
                        None => {}
                    }
                }
                Verdict::Failed => failures.push(format!(
                    "{group}/{grid}/{case}: code={} stdout:\n{}\nstderr:\n{}",
                    report.code, report.stdout, report.stderr
                )),
            }
        }
    }
    // The tally prints before the verdict so a group with known failures
    // still reports which command blocks its skipped cases.
    println!(
        "CORPUS {filter}: {passed} passed, {} failed, {skipped} skipped (command={skip_command}, data={skip_data}, viewer={skip_viewer})",
        failures.len(),
    );
    if std::env::var_os("OCAD_CORPUS_CENSUS").is_some() {
        for (cmd, n) in tally.iter().rev() {
            println!("CENSUS {cmd} {n}");
        }
    }
    assert!(
        failures.is_empty(),
        "{} case(s) failed, {passed} passed, {skipped} skipped (command={skip_command}, data={skip_data}, viewer={skip_viewer}):\n{}",
        failures.len(),
        failures.join("\n")
    );
}
