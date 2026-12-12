//! Batch 0 acceptance (the rcad-draw pacing): real tclsh + OCCT's own
//! CheckCommands.tcl + the ocad kernel, closed on the shortest script —
//! `box` + `checknbshapes` + `puts TEST COMPLETED`.
//!
//! Both prerequisites are environment facts, not code: the test skips
//! (rather than fails) when no Tcl interpreter or no DrawResources tree is
//! configured.

use std::io::Write;
use std::path::PathBuf;
use std::process::{Command, Stdio};
use std::sync::OnceLock;

use ocad_draw::{RunOptions, find_resources, run_captured};

/// Returns Some(reason) when the end-to-end prerequisites are absent.
fn missing_prerequisite() -> Option<String> {
    static STATE: OnceLock<Option<String>> = OnceLock::new();
    STATE
        .get_or_init(|| {
            let tclsh = std::env::var("OCAD_TCLSH").unwrap_or_else(|_| "tclsh".to_string());
            let mut child = match Command::new(&tclsh)
                .stdin(Stdio::piped())
                .stdout(Stdio::piped())
                .spawn()
            {
                Ok(child) => child,
                Err(_) => return Some(format!("no usable tclsh ({tclsh}); set OCAD_TCLSH")),
            };
            child
                .stdin
                .take()
                .expect("piped stdin")
                .write_all(b"puts ok\n")
                .expect("write to tclsh");
            let output = child.wait_with_output().expect("reap tclsh");
            // tclsh on Windows terminates the line with CRLF, so compare the
            // trimmed text rather than the raw bytes.
            if !output.status.success() || String::from_utf8_lossy(&output.stdout).trim() != "ok" {
                return Some(format!("tclsh ({tclsh}) did not evaluate a trivial script"));
            }
            find_resources(None).err()
        })
        .clone()
}

fn temp_script(name: &str, body: &str) -> PathBuf {
    let path = std::env::temp_dir().join(format!("ocad_draw_b0_{name}_{}.tcl", std::process::id()));
    std::fs::write(&path, body).expect("write the batch 0 script");
    path
}

#[test]
fn minimal_box_script_passes_through_real_checkcommands() {
    if let Some(reason) = missing_prerequisite() {
        eprintln!("SKIP: {reason}");
        return;
    }
    let script = temp_script(
        "minimal",
        "box b 1 2 3\n\
         checknbshapes b -vertex 8 -edge 12 -wire 6 -face 6 -shell 1 -solid 1 \
         -compsolid 0 -compound 0 -shape 34\n\
         puts \"TEST COMPLETED\"\n",
    );
    let report = run_captured(RunOptions {
        script,
        resources: None,
        tclsh: None,
        occt_resources: true,
        // The pins use no data files.
        data_path: None,
    })
    .expect("the driver runs");
    assert_eq!(
        report.code, 0,
        "stdout:\n{}\nstderr:\n{}",
        report.stdout, report.stderr
    );
    assert!(
        report
            .stdout
            .contains("OK :  is GOOD because number of VERTEX entities"),
        "the real CheckCommands.tcl did not accept the box:\n{}",
        report.stdout
    );
    assert!(report.stdout.contains("TEST COMPLETED"));
}

#[test]
fn a_tcl_error_is_reported_as_a_nonzero_exit() {
    if let Some(reason) = missing_prerequisite() {
        eprintln!("SKIP: {reason}");
        return;
    }
    let script = temp_script("error", "box b 1 2 3\nerror \"boom\"\n");
    let report = run_captured(RunOptions {
        script,
        resources: None,
        tclsh: None,
        occt_resources: true,
        // The pins use no data files.
        data_path: None,
    })
    .expect("the driver runs");
    assert_eq!(report.code, 1, "stdout:\n{}", report.stdout);
    assert!(report.stderr.contains("boom"), "stderr:\n{}", report.stderr);
}
