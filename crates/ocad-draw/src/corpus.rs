//! OCCT test-corpus case runner shared by the corpus tests and the
//! digit-alignment tooling (`cargo xtask align-props`): locates the corpus
//! root, wraps one case in the group/grid `begin`/`end` scaffolding
//! the reference test driver would apply, and runs it unchanged through
//! the ocad runtime.

use std::io::Write;
use std::path::{Path, PathBuf};

use crate::runner::{RunOptions, RunReport, run_captured};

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
    // Mirrors the reference test driver: the group/grid begin
    // scripts and the grid/group end scripts are sourced around the case, so
    // procs those files define (`profile`, `datadir`, ...) exist exactly as
    // they do under the reference interpreter.
    let group_dir = root.join(group);
    let grid_dir = group_dir.join(grid);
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
        forward(&case_source)
    ));
    body.push_str(epilogue);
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
    if let Some(path) = injected_path {
        let _ = std::fs::remove_file(path);
    }
    (wrapper, report)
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
