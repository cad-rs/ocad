//! The tclsh driver (ported verbatim from rcad-draw): spawn the interpreter,
//! feed it one generated script, serve its command frames until EOF, and
//! surface the interpreter's exit status.

use std::io::Write;
use std::net::TcpListener;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

use crate::prelude;
use crate::registry::Registry;
use crate::server::Server;

pub struct RunOptions {
    /// The DRAW test script (an OCCT corpus case, or a hand-written pin).
    pub script: PathBuf,
    /// DrawResources directory; discovered when omitted (see
    /// `find_resources`).
    pub resources: Option<PathBuf>,
    /// tclsh executable; `$OCAD_TCLSH` then `$TCLSH` then `tclsh` on PATH.
    pub tclsh: Option<PathBuf>,
    /// The OCCT test dataset root, exported to the interpreter as
    /// `CSF_TestDataPath` (walked by `locate_data_file`). Falls back to
    /// `$OCCT_DATA_DIR` in the runner's own
    /// environment when unset.
    pub data_path: Option<PathBuf>,
    /// Source OCCT's own Tcl resources: the check-command procedures (the
    /// `check*` family) and the test-driver commands (`locate_data_file`,
    /// `test`, `testgrid`). Both source cleanly with the command surface so
    /// far; `test`/`testgrid` additionally need the harness commands
    /// (`dchrono`, `meminfo`, ...) before they can actually run a grid.
    pub occt_resources: bool,
}

/// Tcl cannot take a Windows path with backslashes as a bare word (the
/// backslash is an escape); forward slashes work everywhere Tcl does.
fn tcl_path(path: &Path) -> String {
    path.to_string_lossy().replace('\\', "/")
}

/// DrawResources discovery, in OCCT's own precedence order: an explicit
/// `$CSF_OCCTResourcePath`, then `$CASROOT`, then `$OCCT_SRC_ROOT`. OCCT 8
/// keeps the resources at `<root>/resources/DrawResources`; older layouts
/// used `<root>/src/DrawResources`, so both are probed.
pub fn find_resources(explicit: Option<&Path>) -> Result<PathBuf, String> {
    if let Some(dir) = explicit {
        if dir.join("CheckCommands.tcl").is_file() {
            return Ok(dir.to_path_buf());
        }
        return Err(format!(
            "no CheckCommands.tcl under {} (pass --resources <DrawResources dir>)",
            dir.display()
        ));
    }
    let mut candidates: Vec<PathBuf> = Vec::new();
    for (env_key, sub) in [
        ("CSF_OCCTResourcePath", "DrawResources"),
        ("CASROOT", "resources/DrawResources"),
        ("OCCT_SRC_ROOT", "resources/DrawResources"),
    ] {
        if let Ok(root) = std::env::var(env_key) {
            if !root.is_empty() {
                candidates.push(PathBuf::from(root).join(sub));
            }
        }
    }
    // Legacy layout, and CASROOT without the top-level resources move.
    for env_key in ["CASROOT", "OCCT_SRC_ROOT"] {
        if let Ok(root) = std::env::var(env_key) {
            if !root.is_empty() {
                candidates.push(PathBuf::from(root).join("src/DrawResources"));
            }
        }
    }
    for candidate in &candidates {
        if candidate.join("CheckCommands.tcl").is_file() {
            return Ok(candidate.clone());
        }
    }
    Err(format!(
        "could not locate DrawResources/CheckCommands.tcl; set CSF_OCCTResourcePath or OCCT_SRC_ROOT \
         (probed: {})",
        candidates
            .iter()
            .map(|c| c.display().to_string())
            .collect::<Vec<_>>()
            .join(", ")
    ))
}

fn tclsh_path(explicit: Option<&Path>) -> PathBuf {
    if let Some(p) = explicit {
        return p.to_path_buf();
    }
    for key in ["OCAD_TCLSH", "TCLSH"] {
        if let Ok(v) = std::env::var(key) {
            if !v.is_empty() {
                return PathBuf::from(v);
            }
        }
    }
    PathBuf::from("tclsh")
}

/// Builds the whole driver script: the socket prelude, the OCCT resources,
/// then the case itself. Kept in one string so the interpreter reads it from
/// stdin exactly once (`tclsh` with a closed stdin still runs to
/// completion).
pub fn driver_script(opts: &RunOptions, registry: &Registry, resources: &Path) -> String {
    let mut out = prelude::generate(registry);
    out.push_str(&prelude::resource_preamble());
    if opts.occt_resources {
        out.push_str(&format!(
            "source -encoding utf-8 [list {}/CheckCommands.tcl]\n",
            tcl_path(resources)
        ));
        out.push_str(&format!(
            "source -encoding utf-8 [list {}/TestCommands.tcl]\n",
            tcl_path(resources)
        ));
        // The standard view procs (top/front/axo/...): pure Tcl over the
        // viewer commands, which the runtime accepts as no-ops.
        if resources.join("StandardViews.tcl").is_file() {
            out.push_str(&format!(
                "source -encoding utf-8 [list {}/StandardViews.tcl]\n",
                tcl_path(resources)
            ));
        }
    }
    // The interpreter's own exit status is NOT a reliable pass/fail signal
    // when the driver is fed on stdin: an uncaught error inside a sourced
    // script is reported but tclsh still exits 0. Catch it explicitly
    // instead, so the runner's exit code means what CI needs it to mean.
    out.push_str(&format!(
        "if {{[catch {{source -encoding utf-8 [list {}]}} __ocad_err]}} {{\n\
         \x20   puts stderr $__ocad_err\n\
         \x20   exit 1\n\
         }}\n\
         exit 0\n",
        tcl_path(&opts.script)
    ));
    out
}

/// Everything the interpreter produced, for callers that need to assert on
/// it (the crate's own acceptance test does; the CLI keeps inheriting stdio
/// so a run streams like the reference interpreter).
pub struct RunReport {
    pub code: i32,
    pub stdout: String,
    pub stderr: String,
}

/// The kernel trace sink for this layer: `OCAD_TRACE` channels (comma
/// separated; `all` enables everything) formatted to stderr. Installed at
/// the run entry points because the kernel itself holds no environment
/// access and no I/O.
pub(crate) fn install_trace_sink() {
    static CHANNELS: std::sync::OnceLock<Option<std::collections::HashSet<String>>> =
        std::sync::OnceLock::new();
    let _ = ocad_modeling::trace::set_sink(ocad_modeling::trace::TraceSink {
        enabled: |channel| {
            let names = CHANNELS.get_or_init(|| {
                std::env::var("OCAD_TRACE").ok().map(|spec| {
                    spec.split(',')
                        .map(str::trim)
                        .filter(|name| !name.is_empty())
                        .map(String::from)
                        .collect()
                })
            });
            names
                .as_ref()
                .is_some_and(|names| names.contains("all") || names.contains(channel))
        },
        write: |_channel, line| eprintln!("{line}"),
    });
}

/// Runs one script to completion and returns the interpreter's exit code.
pub fn run(opts: RunOptions) -> Result<i32, String> {
    run_inner(opts, false).map(|report| report.code)
}

/// Capturing variant of `run`: the child's stdio is piped and returned.
pub fn run_captured(opts: RunOptions) -> Result<RunReport, String> {
    run_inner(opts, true)
}

fn run_inner(opts: RunOptions, capture: bool) -> Result<RunReport, String> {
    install_trace_sink();
    let resources = find_resources(opts.resources.as_deref())?;
    let tclsh = tclsh_path(opts.tclsh.as_deref());

    let listener = TcpListener::bind("127.0.0.1:0")
        .map_err(|e| format!("ocad-draw: cannot bind the loopback channel: {e}"))?;
    let port = listener
        .local_addr()
        .map_err(|e| format!("ocad-draw: cannot read the bound port: {e}"))?
        .port();

    let script = driver_script(&opts, &Registry::batch0(), &resources);
    eprintln!(
        "ocad-draw: tclsh={} port={port} resources={}",
        tclsh.display(),
        tcl_path(&resources)
    );
    // Debug aid for corpus work: the driver is generated, so dump it
    // verbatim instead of reconstructing it from the prelude template.
    if std::env::var_os("OCAD_DRAW_DUMP_DRIVER").is_some() {
        eprintln!("--- driver script ---\n{script}\n--- end driver script ---");
    }

    let step_defaults = std::env::var_os("CSF_STEPDefaults")
        .filter(|value| !value.is_empty())
        .map(PathBuf::from)
        .or_else(|| {
            resources
                .parent()
                .map(|root| root.join("XSTEPResource"))
                .filter(|dir| dir.join("STEP").is_file())
        });
    let mut command = Command::new(&tclsh);
    command
        .env("OCAD_DRAW_HOST", "127.0.0.1")
        .env("OCAD_DRAW_PORT", port.to_string())
        .env(
            "CASROOT",
            resources
                .parent()
                .unwrap_or(&resources)
                .to_string_lossy()
                .as_ref(),
        )
        // `locate_data_file` walks CSF_TestDataPath;
        // the dataset location is an environment fact (the caller's
        // `data_path`, else OCCT_DATA_DIR).
        .env(
            "CSF_TestDataPath",
            opts.data_path
                .as_ref()
                .map(|p| p.to_string_lossy().into_owned())
                .unwrap_or_else(|| std::env::var("OCCT_DATA_DIR").unwrap_or_default()),
        )
        .stdin(Stdio::piped());
    if let Some(dir) = &step_defaults {
        command.env("CSF_STEPDefaults", dir);
    }
    if capture {
        command.stdout(Stdio::piped()).stderr(Stdio::piped());
    }
    let mut child = command.spawn().map_err(|e| {
        format!(
            "ocad-draw: could not start tclsh ({}) - set OCAD_TCLSH to a Tcl interpreter; {e}",
            tclsh.display()
        )
    })?;

    // Optional wall-clock guard (test-harness sweeps; unset = unbounded).
    // On expiry the interpreter is killed, which closes the loopback socket
    // and ends the serve loop; the report is marked in its stderr.
    let run_timed_out = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let watchdog_stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let watchdog = std::env::var("OCAD_DRAW_TIMEOUT_SECS")
        .ok()
        .and_then(|s| s.parse::<u64>().ok())
        .filter(|&secs| secs > 0)
        .map(|secs| {
            let pid = child.id();
            let run_timed_out = run_timed_out.clone();
            let watchdog_stop = watchdog_stop.clone();
            std::thread::spawn(move || {
                let deadline = std::time::Instant::now() + std::time::Duration::from_secs(secs);
                while std::time::Instant::now() < deadline {
                    if watchdog_stop.load(std::sync::atomic::Ordering::Relaxed) {
                        return;
                    }
                    std::thread::sleep(std::time::Duration::from_millis(200));
                }
                if watchdog_stop.load(std::sync::atomic::Ordering::Relaxed) {
                    return;
                }
                run_timed_out.store(true, std::sync::atomic::Ordering::Relaxed);
                #[cfg(unix)]
                {
                    let _ = std::process::Command::new("kill")
                        .args(["-9", &pid.to_string()])
                        .status();
                }
                #[cfg(windows)]
                {
                    let _ = std::process::Command::new("taskkill")
                        .args(["/PID", &pid.to_string(), "/F"])
                        .status();
                }
            })
        });

    // Feed the driver, then close stdin: the interpreter runs the script and
    // exits, which closes the socket and ends the serve loop.
    {
        let mut stdin = child.stdin.take().expect("piped stdin");
        stdin
            .write_all(script.as_bytes())
            .map_err(|e| format!("ocad-draw: failed writing the driver script: {e}"))?;
        stdin.flush().ok();
    }

    // Drain the captured pipes WHILE the session serves: a case that prints
    // steadily (the check procs' per-step lines) fills the 64 KB pipe buffer
    // within seconds, and a write into a full pipe never returns — the
    // interpreter stalls mid-`puts` and stops issuing commands while the
    // server idles on the socket. The drains join after the serve loop; the
    // child has exited by then, so neither read can block past EOF.
    let stdout_pipe = child.stdout.take();
    let stderr_pipe = child.stderr.take();
    let stdout_drain = stdout_pipe.map(|mut pipe| {
        std::thread::spawn(move || {
            let mut buf = String::new();
            let _ = std::io::Read::read_to_string(&mut pipe, &mut buf);
            buf
        })
    });
    let stderr_drain = stderr_pipe.map(|mut pipe| {
        std::thread::spawn(move || {
            let mut buf = String::new();
            let _ = std::io::Read::read_to_string(&mut pipe, &mut buf);
            buf
        })
    });

    Server::new(Registry::batch0())
        .serve(listener)
        .map_err(|e| format!("ocad-draw: serving failed: {e}"))?;

    // The child has exited by now (its socket close ended the serve loop), so
    // the drains have hit EOF; joining only collects their buffers.
    let stdout = match stdout_drain {
        Some(handle) => handle
            .join()
            .map_err(|_| "ocad-draw: stdout drain failed".to_string())?,
        None => String::new(),
    };
    let stderr = match stderr_drain {
        Some(handle) => handle
            .join()
            .map_err(|_| "ocad-draw: stderr drain failed".to_string())?,
        None => String::new(),
    };

    let status = child
        .wait()
        .map_err(|e| format!("ocad-draw: waiting for tclsh failed: {e}"))?;
    watchdog_stop.store(true, std::sync::atomic::Ordering::Relaxed);
    if let Some(handle) = watchdog {
        let _ = handle.join();
    }
    let mut stderr = stderr;
    if run_timed_out.load(std::sync::atomic::Ordering::Relaxed) {
        stderr.push_str("\nocad-draw: case timed out (OCAD_DRAW_TIMEOUT_SECS)");
    }
    Ok(RunReport {
        code: status.code().unwrap_or(1),
        stdout,
        stderr,
    })
}
