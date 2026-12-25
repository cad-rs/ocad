//! `ocad-draw` command line (ported from rcad-draw's CLI shape, extended
//! with the Rust-native suites):
//!
//! - `list-commands` — the registered DRAW command words.
//! - `run <script>` — run one DRAW/Tcl script against the ocad kernel
//!   through a real tclsh + the reference check procedures (the corpus
//!   asset runs unchanged).
//! - `geometry` — the geometry-body grid: primitive construction, exact
//!   volume identities, topology counts, orientation, rigid transforms.
//! - `boolean` — the two-primitive boolean truth table (volume identities
//!   per case; red until the known pipeline defects are fixed).
//! - `offset` — the offset DRAW state machine and command grid with
//!   closed-form volumes and analytic-preservation checks.
//! - `fillet` / `chamfer` — the blend/chamfer DRAW command grid with
//!   closed-form volumes, surface lengths and analytic-preservation checks.

use std::path::PathBuf;
use std::process::ExitCode;

use ocad_draw::{
    RunOptions, run_captured, suite_blend, suite_boolean, suite_geometry, suite_offset,
};

fn usage() -> ! {
    eprintln!(
        "usage:\n  \
         ocad-draw list-commands\n  \
         ocad-draw run <script.tcl> [--resources <DrawResources dir>] [--tclsh <exe>]\n  \
         ocad-draw geometry [--filter NAME]\n  \
         ocad-draw boolean [--filter NAME]\n  \
         ocad-draw offset [--filter NAME]\n  \
         ocad-draw fillet [--filter NAME]\n  \
         ocad-draw chamfer [--filter NAME]"
    );
    std::process::exit(2)
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(first) = args.first() else {
        usage();
    };
    let rest: Vec<String> = args[1..].to_vec();
    match first.as_str() {
        "list-commands" => {
            for name in ocad_draw::Registry::batch0().names() {
                println!("{name}");
            }
            ExitCode::SUCCESS
        }
        "run" => run_script(&rest),
        "geometry" => match suite_filter(&rest) {
            Ok(filter) => suite_geometry::run(filter.as_deref()),
            Err(code) => code,
        },
        "boolean" => match suite_filter(&rest).map(|f| suite_boolean::run(f.as_deref())) {
            Ok(Ok(())) => ExitCode::SUCCESS,
            Ok(Err(message)) => {
                eprintln!("error: {message}");
                ExitCode::FAILURE
            }
            Err(code) => code,
        },
        "offset" => match suite_filter(&rest).map(|f| suite_offset::run(f.as_deref())) {
            Ok(Ok(())) => ExitCode::SUCCESS,
            Ok(Err(message)) => {
                eprintln!("error: {message}");
                ExitCode::FAILURE
            }
            Err(code) => code,
        },
        "fillet" => match suite_filter(&rest).map(|f| suite_blend::run_fillet(f.as_deref())) {
            Ok(Ok(())) => ExitCode::SUCCESS,
            Ok(Err(message)) => {
                eprintln!("error: {message}");
                ExitCode::FAILURE
            }
            Err(code) => code,
        },
        "chamfer" => match suite_filter(&rest).map(|f| suite_blend::run_chamfer(f.as_deref())) {
            Ok(Ok(())) => ExitCode::SUCCESS,
            Ok(Err(message)) => {
                eprintln!("error: {message}");
                ExitCode::FAILURE
            }
            Err(code) => code,
        },
        _ => usage(),
    }
}

/// Parses `run <script> [--resources dir] [--tclsh exe]` (the rcad-draw
/// option scan verbatim) and streams the report like the reference
/// interpreter.
fn run_script(args: &[String]) -> ExitCode {
    let mut script: Option<PathBuf> = None;
    let mut resources: Option<PathBuf> = None;
    let mut tclsh: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--resources" => {
                i += 1;
                resources = args.get(i).map(PathBuf::from);
            }
            "--tclsh" => {
                i += 1;
                tclsh = args.get(i).map(PathBuf::from);
            }
            flag if flag.starts_with('-') && flag != "-" => {
                eprintln!("ocad-draw: unknown option {flag}");
                usage();
            }
            path => {
                if script.is_some() {
                    eprintln!("ocad-draw: unexpected extra argument {path:?}");
                    usage();
                }
                script = Some(PathBuf::from(path));
            }
        }
        i += 1;
    }
    let Some(script) = script else {
        usage();
    };
    if !script.is_file() {
        eprintln!("ocad-draw: no such script: {}", script.display());
        return ExitCode::from(2);
    }
    let opts = RunOptions {
        script,
        resources,
        tclsh,
        occt_resources: true,
        // The binary inherits the dataset root from its own environment.
        data_path: std::env::var("OCCT_DATA_DIR").ok().map(PathBuf::from),
    };
    match run_captured(opts) {
        Ok(report) => {
            // Echo the interpreter's output verbatim (the reference
            // contract: the case's own prints reach the terminal).
            print!("{}", report.stdout);
            eprint!("{}", report.stderr);
            ExitCode::from(u8::try_from(report.code).unwrap_or(1))
        }
        Err(message) => {
            eprintln!("{message}");
            ExitCode::from(2)
        }
    }
}

/// `--filter NAME` for the suites; anything else is a usage error.
fn suite_filter(args: &[String]) -> Result<Option<String>, ExitCode> {
    let mut filter = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--filter" => {
                i += 1;
                filter = args.get(i).cloned();
            }
            other => {
                eprintln!("ocad-draw: unknown option {other}");
                return Err(ExitCode::from(2));
            }
        }
        i += 1;
    }
    Ok(filter)
}
