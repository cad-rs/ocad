//! Cross-kernel CAD operation and STEP I/O performance comparison driver.
//!
//! The driver reads adapter manifests from `perf/adapters/<id>/kernel.toml`, builds each adapter
//! as an isolated package (kernel crates live in its `[dev-dependencies]`), and talks JSON-lines
//! to the adapter worker processes.

mod cases;
mod manifest;
mod process;
mod report;
mod run;

use std::path::PathBuf;

use crate::corpus_common::{repo_root, take_value};

pub fn run(args: &[String]) -> Result<(), String> {
    let Some(command) = args.first().map(String::as_str) else {
        return Err(usage());
    };
    match command {
        "fetch" => cmd_fetch(&args[1..]),
        "list" => cmd_list(&args[1..]),
        "doctor" => cmd_doctor(&args[1..]),
        "build" => cmd_build(&args[1..]),
        "cases" => cmd_cases(&args[1..]),
        "run" => run::run(&args[1..]),
        "report" => report::run(&args[1..]),
        other => Err(format!("unknown perf command {other}; {}", usage())),
    }
}

fn usage() -> String {
    "usage: cargo xtask perf <fetch|list|doctor|build|cases|run|report> [...]\
     \n  fetch  [--id ID]...\
     \n  list\
     \n  doctor [--id ID]...\
     \n  build  [--id ID]...\
     \n  cases  [list|validate]\
     \n  run    [--kernel ID,ID] [--case ID] [--group GROUP] [--rounds N] [--baseline ID] [--out DIR] [--memory]\
     \n  report --run DIR [--format md|tsv|json]"
        .into()
}

fn parse_ids(args: &[String], flag: &str) -> Result<Option<Vec<String>>, String> {
    let mut ids = Vec::new();
    let mut seen = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            other if other == flag => {
                let value = take_value(args, &mut i, flag)?;
                seen = true;
                ids.extend(
                    value
                        .split(',')
                        .filter(|s| !s.is_empty())
                        .map(str::to_string),
                );
            }
            other => return Err(format!("unknown argument {other}")),
        }
        i += 1;
    }
    Ok(seen.then_some(ids))
}

fn selected_kernels(args: &[String]) -> Result<Vec<manifest::Kernel>, String> {
    let ids = parse_ids(args, "--id")?;
    let all = manifest::discover()?;
    match ids {
        Some(ids) => manifest::select(&all, &ids),
        None => Ok(all.into_iter().filter(|k| k.manifest.enabled).collect()),
    }
}

fn cmd_list(args: &[String]) -> Result<(), String> {
    if !args.is_empty() {
        return Err(format!("unknown list argument {}", args[0]));
    }
    for kernel in manifest::discover()? {
        println!(
            "{}\tname={}\tenabled={}\tpin={}\tlicense={}\tworkspace={}",
            kernel.manifest.id,
            kernel.manifest.name,
            kernel.manifest.enabled,
            manifest::short_pin(&kernel.manifest.pin),
            kernel.manifest.license,
            kernel.manifest.workspace
        );
    }
    Ok(())
}

fn cmd_fetch(args: &[String]) -> Result<(), String> {
    let kernels = selected_kernels(args)?;
    for kernel in kernels {
        if kernel.manifest.local {
            println!(
                "{}: local workspace source, nothing to fetch",
                kernel.manifest.id
            );
            continue;
        }
        let dest = manifest::vendor_dir(&kernel.manifest.id);
        let sparse = manifest::sparse_patterns(&kernel.manifest);
        let commit = manifest::ensure_checkout(&dest, &kernel.manifest, &sparse)?;
        println!(
            "fetched {} at {} into {}",
            kernel.manifest.id,
            manifest::short_pin(&commit),
            dest.display()
        );
    }
    Ok(())
}

fn cmd_doctor(args: &[String]) -> Result<(), String> {
    let kernels = selected_kernels(args)?;
    let mut errors = Vec::new();
    for kernel in &kernels {
        let id = &kernel.manifest.id;
        let vendor = manifest::vendor_dir(id);
        print!("{id}: ");
        if kernel.manifest.local {
            print!("local workspace source ");
        } else {
            if !vendor.exists() {
                println!("vendor missing ({})", vendor.display());
                errors.push(format!("{id}: run `cargo xtask perf fetch --id {id}`"));
                continue;
            }
            if vendor.join(".git").is_dir() {
                match manifest::git_head(&vendor) {
                    Ok(head) if manifest::pin_matches(&kernel.manifest.pin, &head) => {
                        print!("pin ok ");
                    }
                    Ok(head) => {
                        println!(
                            "pin mismatch: HEAD {head}, manifest {}",
                            kernel.manifest.pin
                        );
                        errors.push(format!("{id}: vendor pin mismatch"));
                        continue;
                    }
                    Err(err) => {
                        println!("git check failed: {err}");
                        errors.push(format!("{id}: {err}"));
                        continue;
                    }
                }
            } else {
                print!("local snapshot (pin unverified) ");
            }
        }
        let cargo_manifest = kernel.dir.join("Cargo.toml");
        if !kernel.manifest_path.is_file() || !cargo_manifest.is_file() {
            println!("adapter manifest missing");
            errors.push(format!("{id}: missing {}", cargo_manifest.display()));
            continue;
        }
        let binary = manifest::binary_path(kernel);
        if binary.is_file() {
            println!("built");
        } else {
            println!("not built");
        }
    }
    if errors.is_empty() {
        Ok(())
    } else {
        Err(errors.join("; "))
    }
}

fn cmd_build(args: &[String]) -> Result<(), String> {
    let kernels = selected_kernels(args)?;
    let mut failed = Vec::new();
    for kernel in kernels {
        match manifest::build(&kernel) {
            Ok(binary) => println!("built {} -> {}", kernel.manifest.id, binary.display()),
            Err(err) => {
                eprintln!("build failed for {}: {err}", kernel.manifest.id);
                failed.push(kernel.manifest.id);
            }
        }
    }
    if failed.is_empty() {
        Ok(())
    } else {
        Err(format!("adapter builds failed: {}", failed.join(", ")))
    }
}

fn cmd_cases(args: &[String]) -> Result<(), String> {
    let command = args.first().map(String::as_str).unwrap_or("list");
    match command {
        "list" => {
            for case in cases::load_cases()? {
                println!("{}\t{}\t{}", case.id, case.group, case.requires.join(","));
            }
            Ok(())
        }
        "validate" => {
            let loaded = cases::load_cases()?;
            println!("{} cases valid", loaded.len());
            Ok(())
        }
        other => Err(format!("unknown cases command {other}")),
    }
}

/// Default results directory under `temp/perf/results/`.
pub(crate) fn default_results_dir() -> PathBuf {
    let stamp = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    repo_root()
        .join("temp/perf/results")
        .join(format!("run-{stamp}"))
}
