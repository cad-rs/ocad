//! OCCT test-corpus case runner shared by the corpus tests and the
//! digit-alignment tooling (`cargo xtask align-props`): locates the corpus
//! root, wraps one case in the group/grid `begin`/`end` scaffolding
//! the reference test driver would apply, and runs it unchanged through
//! the ocad runtime.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use crate::runner::{RunOptions, RunReport, run_captured};
use crate::server::RESET_SESSION_COMMAND;

const BATCH_CASES: usize = 32;
static BATCH_SERIAL: AtomicU64 = AtomicU64::new(0);

/// Locates the OCCT test-corpus root (`<root>/tests`).
pub fn tests_root() -> Option<PathBuf> {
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

pub fn missing_prerequisite() -> Option<String> {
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
pub(crate) fn data_root() -> Option<PathBuf> {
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
/// The wrapper reproduces the variables the reference test driver would
/// have set, so a
/// case can reference `${imagedir}` / `${test_image}` unchanged.
pub fn run_corpus_case(root: &Path, group: &str, grid: &str, case: &str) -> (PathBuf, RunReport) {
    run_corpus_case_impl(root, group, grid, case, "", false)
}

/// Runs one corpus case with the topology reference assertion injected
/// immediately before the case's first assertion command.
pub fn run_corpus_case_asserted(
    root: &Path,
    group: &str,
    grid: &str,
    case: &str,
) -> (PathBuf, RunReport) {
    run_corpus_case_impl(root, group, grid, case, "", true)
}

/// Same as [`run_corpus_case`], with `epilogue` tcl sourced right after the
/// case body (before the grid end scripts) — the hook the digit-alignment
/// driver uses to re-measure shapes the case produced. Each `puts` in it
/// should be wrapped in `catch` so an errored measurement cannot abort the
/// run.
pub fn run_corpus_case_epilogued(
    root: &Path,
    group: &str,
    grid: &str,
    case: &str,
    epilogue: &str,
) -> (PathBuf, RunReport) {
    run_corpus_case_impl(root, group, grid, case, epilogue, false)
}

fn run_corpus_case_impl(
    root: &Path,
    group: &str,
    grid: &str,
    case: &str,
    epilogue: &str,
    assert_topology: bool,
) -> (PathBuf, RunReport) {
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
    let mut case_source = case_file.clone();
    let mut injected_path: Option<PathBuf> = None;
    if assert_topology && let Ok(case_text) = std::fs::read_to_string(&case_file) {
        let ref_path = crate::topology_ref::reference_path(group, grid, case);
        if crate::topology_ref::load_reference(&ref_path)
            .ok()
            .flatten()
            .is_some()
            && let Some(result_var) = crate::topology_ref::find_result_var(&case_text)
        {
            let injected =
                crate::topology_ref::inject_assertion(&case_text, &result_var, &ref_path);
            let path = wrapper.with_extension("case.tcl");
            if std::fs::write(&path, injected).is_ok() {
                case_source = path.clone();
                injected_path = Some(path);
            }
        }
    }
    let body = case_body(group, grid, case, epilogue, &imagedir, root, &case_source);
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
    if let Some(path) = injected_path {
        let _ = std::fs::remove_file(path);
    }
    (wrapper, report)
}

/// Mirrors the reference test driver: the group/grid begin
/// scripts and the grid/group end scripts are sourced around the case, so
/// procs those files define (`profile`, `datadir`, ...) exist exactly as
/// they do under the reference interpreter.
fn case_body(
    group: &str,
    grid: &str,
    case: &str,
    epilogue: &str,
    imagedir: &Path,
    root: &Path,
    case_source: &Path,
) -> String {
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
    body.push_str(&format!("set imagedir {}\n", forward(imagedir)));
    body.push_str(&format!("set test_image {case}\n"));
    body.push_str(&src(&group_dir.join("begin")));
    body.push_str(&src(&grid_dir.join("begin")));
    body.push_str(&format!(
        "source -encoding utf-8 [list {}]\n",
        forward(case_source)
    ));
    body.push_str(epilogue);
    body.push_str(&src(&grid_dir.join("end")));
    body.push_str(&src(&group_dir.join("end")));
    body
}

/// Runs several cases of one grid in a single interpreter, resetting the
/// session between cases and separating their captured output. This keeps
/// grid sweeps from paying interpreter and resource startup per case.
pub fn run_corpus_cases_epilogued(
    root: &Path,
    group: &str,
    grid: &str,
    cases: &[String],
    epilogues: &[String],
) -> Vec<RunReport> {
    assert_eq!(
        cases.len(),
        epilogues.len(),
        "cases and epilogues must have the same length"
    );
    let mut reports = Vec::with_capacity(cases.len());
    for start in (0..cases.len()).step_by(BATCH_CASES) {
        let end = (start + BATCH_CASES).min(cases.len());
        let chunk = run_corpus_batch_chunk(
            root,
            group,
            grid,
            &cases[start..end],
            &epilogues[start..end],
        );
        for ((case, epilogue), report) in cases[start..end]
            .iter()
            .zip(&epilogues[start..end])
            .zip(chunk)
        {
            if let Some(report) = report {
                reports.push(report);
            } else {
                let (wrapper, report) =
                    run_corpus_case_impl(root, group, grid, case, epilogue, false);
                let _ = std::fs::remove_file(wrapper);
                reports.push(report);
            }
        }
    }
    reports
}

fn run_corpus_batch_chunk(
    root: &Path,
    group: &str,
    grid: &str,
    cases: &[String],
    epilogues: &[String],
) -> Vec<Option<RunReport>> {
    let imagedir = std::env::temp_dir().join(format!("ocad_corpus_images_{}", std::process::id()));
    std::fs::create_dir_all(&imagedir).expect("image dir");
    let serial = BATCH_SERIAL.fetch_add(1, Ordering::Relaxed);
    let batch_dir = std::env::temp_dir().join(format!(
        "ocad_corpus_batch_{}_{}",
        std::process::id(),
        serial
    ));
    let script_dir = batch_dir.join("scripts");
    let result_dir = batch_dir.join("results");
    std::fs::create_dir_all(&script_dir).expect("batch script dir");
    std::fs::create_dir_all(&result_dir).expect("batch result dir");
    let wrapper = batch_dir.join("batch.tcl");

    let mut script = String::new();
    script.push_str("rename puts __ocad_puts_builtin\n");
    script.push_str("set ::__ocad_batch_capture 0\n");
    script.push_str("set ::__ocad_batch_out {}\n");
    script.push_str("set ::__ocad_batch_err {}\n");
    script.push_str(
        "proc puts {args} {\n\
         \x20   if {!$::__ocad_batch_capture} {\n\
         \x20       __ocad_puts_builtin {*}$args\n\
         \x20       return\n\
         \x20   }\n\
         \x20   set original $args\n\
         \x20   set nonewline 0\n\
         \x20   set pos 0\n\
         \x20   if {[llength $args] > 0 && [lindex $args 0] eq \"-nonewline\"} {\n\
         \x20       set nonewline 1\n\
         \x20       incr pos\n\
         \x20   }\n\
         \x20   set rest [lrange $args $pos end]\n\
         \x20   if {[llength $rest] == 2} {\n\
         \x20       set channel [lindex $rest 0]\n\
         \x20       set text [lindex $rest 1]\n\
         \x20   } else {\n\
         \x20       set channel stdout\n\
         \x20       set text [lindex $rest 0]\n\
         \x20   }\n\
         \x20   if {$channel eq \"stdout\" || $channel eq \"stderr\"} {\n\
         \x20       set suffix [expr {$nonewline ? \"\" : \"\\n\"}]\n\
         \x20       if {$channel eq \"stderr\"} {\n\
         \x20           append ::__ocad_batch_err $text $suffix\n\
         \x20       } else {\n\
         \x20           append ::__ocad_batch_out $text $suffix\n\
         \x20       }\n\
         \x20   } else {\n\
         \x20       __ocad_puts_builtin {*}$original\n\
         \x20   }\n\
         }\n\n",
    );

    for (index, (case, epilogue)) in cases.iter().zip(epilogues).enumerate() {
        let case_source = root.join(group).join(grid).join(case);
        let body = case_body(group, grid, case, epilogue, &imagedir, root, &case_source);
        let case_script = script_dir.join(format!("case_{index}.tcl"));
        std::fs::write(&case_script, body).expect("write the case script");
        let source_script = format!("source -encoding utf-8 [list {}]", forward(&case_script));
        script.push_str(&format!("__ocad_rpc {RESET_SESSION_COMMAND}\n"));
        script.push_str("set ::__ocad_batch_out {}\n");
        script.push_str("set ::__ocad_batch_err {}\n");
        script.push_str("set ::__ocad_batch_capture 1\n");
        script.push_str("set __ocad_code 0\n");
        script.push_str(&format!(
            "if {{[catch {{{source_script}}} __ocad_message]}} {{\n\
             \x20   set __ocad_code 1\n\
             \x20   append ::__ocad_batch_err $__ocad_message \"\\n\"\n\
             }}\n"
        ));
        script.push_str("set ::__ocad_batch_capture 0\n");
        for (kind, value) in [
            ("out", "$::__ocad_batch_out"),
            ("err", "$::__ocad_batch_err"),
            ("code", "$__ocad_code"),
        ] {
            let path = result_dir.join(format!("case_{index}.{kind}"));
            script.push_str(&format!(
                "set __ocad_f [open [list {}] w]\n\
                 fconfigure $__ocad_f -encoding utf-8 -translation lf\n\
                 __ocad_puts_builtin -nonewline $__ocad_f {value}\n\
                 close $__ocad_f\n",
                forward(&path)
            ));
        }
        script.push_str(
            "catch {__ocad_unset_builtin -nocomplain casename groupname gridname dirname imagedir test_image}\n\n",
        );
    }
    let mut fd = std::fs::File::create(&wrapper).expect("write the batch script");
    fd.write_all(script.as_bytes())
        .expect("write the batch script");

    let _report = run_captured(RunOptions {
        script: wrapper,
        resources: None,
        tclsh: None,
        occt_resources: true,
        data_path: data_root(),
    })
    .expect("the driver runs");

    let mut reports = Vec::with_capacity(cases.len());
    for index in 0..cases.len() {
        let stdout = std::fs::read_to_string(result_dir.join(format!("case_{index}.out")));
        let stderr = std::fs::read_to_string(result_dir.join(format!("case_{index}.err")));
        let code = std::fs::read_to_string(result_dir.join(format!("case_{index}.code")));
        let report = match (stdout, stderr, code) {
            (Ok(stdout), Ok(stderr), Ok(code)) => {
                code.trim().parse::<i32>().ok().map(|code| RunReport {
                    code,
                    stdout,
                    stderr,
                })
            }
            _ => None,
        };
        reports.push(report);
    }
    let _ = std::fs::remove_dir_all(&batch_dir);
    reports
}

fn forward(path: &Path) -> String {
    path.to_string_lossy().replace('\\', "/")
}

/// Why a case could not run. The two reasons are NOT equivalent and must be
/// reported separately: an untranslated command is an ocad gap, a missing
/// data file is an environment/dataset gap.
#[derive(Copy, Clone, PartialEq, Eq)]
pub enum SkipKind {
    /// `invalid command name "X"` — ocad has no such DRAW command.
    Command,
    /// `could not be found` — `locate_data_file` missed the referenced file.
    Data,
    /// `View 1 doesn't exists!` — the case needs the viewer, which the
    /// ocad runtime does not host (the reference binary, run headless,
    /// errors identically).
    Viewer,
}

impl SkipKind {
    /// The label the census lines print.
    pub fn label(self) -> &'static str {
        match self {
            SkipKind::Command => "command",
            SkipKind::Data => "data",
            SkipKind::Viewer => "viewer",
        }
    }
}

/// Classifies the first unrunnable marker in the report; `Command` wins when
/// both appear (it is the earlier failure in practice).
pub fn skip_kind(report: &RunReport) -> Option<SkipKind> {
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
