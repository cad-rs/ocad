//! `cargo xtask perf run`: drive adapters over the case set and write reports.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use cadperf_protocol::{
    ErrorKind, Hello, PROTOCOL_VERSION, PrepareParams, PrepareReply, TimeParams, TimeReply,
    VerifyMetrics,
};
use serde_json::{Value, json};
use sha2::{Digest, Sha256};

use super::cases::{self, Case};
use super::manifest::{self, Kernel};
use super::process::{AdapterProcess, CallError};
use super::report::SampleRecord;
use crate::corpus_common::{file_sha256, repo_root, take_value};

struct WorkerSlot {
    kernel: Kernel,
    binary: PathBuf,
    process: Option<AdapterProcess>,
    hello: Option<Hello>,
    startup_ms: Option<f64>,
    startup_error: Option<String>,
}

struct Options {
    kernels: Option<Vec<String>>,
    case_id: Option<String>,
    group: Option<String>,
    rounds: u64,
    baseline: Option<String>,
    out: Option<PathBuf>,
    timeout_override: Option<f64>,
    memory: bool,
}

pub fn run(args: &[String]) -> Result<(), String> {
    let options = parse_options(args)?;
    let all_kernels = manifest::discover()?;
    let selected = match &options.kernels {
        Some(ids) => manifest::select(&all_kernels, ids)?,
        None => all_kernels
            .into_iter()
            .filter(|k| k.manifest.enabled)
            .collect(),
    };
    if selected.is_empty() {
        return Err("no kernels selected".to_string());
    }
    let all_cases = cases::load_cases()?;
    let selected_cases: Vec<Case> = all_cases
        .into_iter()
        .filter(|case| {
            options.case_id.as_deref().is_none_or(|id| case.id == id)
                && options
                    .group
                    .as_deref()
                    .is_none_or(|group| case.group == group)
        })
        .collect();
    if selected_cases.is_empty() {
        return Err("no cases selected".to_string());
    }
    let kernel_order: Vec<String> = selected.iter().map(|k| k.manifest.id.clone()).collect();
    let case_order: Vec<String> = selected_cases.iter().map(|c| c.id.clone()).collect();
    let root = repo_root();
    let mut slots: Vec<WorkerSlot> = Vec::new();
    for kernel in selected {
        let binary = manifest::binary_path(&kernel);
        let mut slot = WorkerSlot {
            kernel,
            binary: binary.clone(),
            process: None,
            hello: None,
            startup_ms: None,
            startup_error: None,
        };
        if !binary.is_file() {
            slot.startup_error = Some(format!(
                "adapter binary missing ({}); run `cargo xtask perf build --id {}`",
                binary.display(),
                slot.kernel.manifest.id
            ));
        } else {
            match spawn_worker(&binary, &root) {
                Ok((process, hello, startup_ms)) => {
                    slot.hello = Some(hello);
                    slot.startup_ms = Some(startup_ms);
                    slot.process = Some(process);
                }
                Err(err) => {
                    slot.startup_error = Some(err);
                }
            }
        }
        slots.push(slot);
    }

    let mut samples = Vec::new();
    if options.memory {
        for slot in &mut slots {
            if let Some(mut process) = slot.process.take() {
                process.stop();
            }
        }
        for round in 1..=options.rounds {
            for case in &selected_cases {
                for slot in &slots {
                    let sample = run_memory_case(
                        &slot.kernel,
                        &slot.binary,
                        slot.startup_error.as_deref(),
                        case,
                        round,
                        options.timeout_override,
                    );
                    samples.push(sample);
                }
            }
        }
    } else {
        for round in 1..=options.rounds {
            for case in &selected_cases {
                for slot in &mut slots {
                    let sample = run_case(slot, case, round, options.timeout_override);
                    samples.push(sample);
                }
            }
        }
        for slot in &mut slots {
            if let Some(mut process) = slot.process.take() {
                process.stop();
            }
        }
    }

    let out_dir = options
        .out
        .clone()
        .unwrap_or_else(super::default_results_dir);
    fs::create_dir_all(&out_dir)
        .map_err(|e| format!("cannot create {}: {e}", out_dir.display()))?;
    let manifest = build_manifest(
        &slots,
        &selected_cases,
        options.rounds,
        options.baseline.as_deref(),
        options.memory,
    )?;
    let doc = super::report::write_run(
        &out_dir,
        &manifest,
        &samples,
        &kernel_order,
        &case_order,
        options.baseline.as_deref(),
    )?;
    print!("{}", super::report::render_markdown(&doc));
    println!("\nresults: {}", out_dir.display());
    Ok(())
}

fn parse_options(args: &[String]) -> Result<Options, String> {
    let mut options = Options {
        kernels: None,
        case_id: None,
        group: None,
        rounds: 1,
        baseline: None,
        out: None,
        timeout_override: None,
        memory: false,
    };
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--kernel" => {
                let value = take_value(args, &mut i, "--kernel")?;
                let ids = value
                    .split(',')
                    .filter(|s| !s.is_empty())
                    .map(str::to_string)
                    .collect::<Vec<_>>();
                options.kernels = Some(ids);
            }
            "--case" => options.case_id = Some(take_value(args, &mut i, "--case")?),
            "--group" => options.group = Some(take_value(args, &mut i, "--group")?),
            "--rounds" => {
                options.rounds = take_value(args, &mut i, "--rounds")?
                    .parse()
                    .map_err(|_| "--rounds must be a positive integer".to_string())?;
                if options.rounds == 0 {
                    return Err("--rounds must be positive".to_string());
                }
            }
            "--baseline" => options.baseline = Some(take_value(args, &mut i, "--baseline")?),
            "--out" => options.out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            "--timeout" => {
                let seconds: f64 = take_value(args, &mut i, "--timeout")?
                    .parse()
                    .map_err(|_| "--timeout must be a number".to_string())?;
                if !seconds.is_finite() || seconds <= 0.0 {
                    return Err("--timeout must be positive and finite".to_string());
                }
                options.timeout_override = Some(seconds);
            }
            "--memory" => options.memory = true,
            "--threads" => {
                let value = take_value(args, &mut i, "--threads")?;
                if value != "1" {
                    return Err("P0 supports only --threads 1 (single-thread baseline)".to_string());
                }
            }
            other => return Err(format!("unknown run argument {other}")),
        }
        i += 1;
    }
    Ok(options)
}

fn spawn_worker(binary: &Path, cwd: &Path) -> Result<(AdapterProcess, Hello, f64), String> {
    let mut process = AdapterProcess::spawn(binary, cwd)?;
    let start = Instant::now();
    let value = process
        .call("hello", Value::Null, Duration::from_secs(10))
        .map_err(|err| format!("hello failed: {}", err.describe()))?;
    let startup_ms = start.elapsed().as_secs_f64() * 1000.0;
    let hello: Hello =
        serde_json::from_value(value).map_err(|e| format!("bad hello reply: {e}"))?;
    Ok((process, hello, startup_ms))
}

fn run_memory_case(
    kernel: &Kernel,
    binary: &Path,
    startup_error: Option<&str>,
    case: &Case,
    round: u64,
    timeout_override: Option<f64>,
) -> SampleRecord {
    let kernel_id = kernel.manifest.id.clone();
    let base = |status: &str, reason: Option<String>, peak_rss_bytes: Option<u64>| SampleRecord {
        round,
        kernel: kernel_id.clone(),
        case: case.id.clone(),
        group: case.group.clone(),
        status: status.to_string(),
        reason,
        durations_ns: Vec::new(),
        precopy_ns: Vec::new(),
        metrics: None,
        peak_rss_bytes,
    };
    if let Some(reason) = startup_error {
        return base("failed", Some(reason.to_string()), None);
    }
    let (mut process, hello) = match spawn_worker(binary, &repo_root()) {
        Ok((process, hello, _)) => (process, hello),
        Err(err) => return base("failed", Some(err), None),
    };
    let missing: Vec<&str> = case
        .requires
        .iter()
        .filter(|op| !hello.ops.contains(op))
        .map(String::as_str)
        .collect();
    if !missing.is_empty() {
        let rss = process.stop_and_peak_rss();
        return base(
            "unsupported",
            Some(format!("missing operations: {}", missing.join(", "))),
            rss,
        );
    }
    let timeout = Duration::from_secs_f64(timeout_override.unwrap_or(case.timeout_s as f64));
    let outcome = execute_case(&mut process, &hello, case, timeout);
    let peak_rss_bytes = process.stop_and_peak_rss();
    match outcome {
        Ok((durations_ns, precopy_ns, metrics)) => SampleRecord {
            round,
            kernel: kernel_id,
            case: case.id.clone(),
            group: case.group.clone(),
            status: "ok".to_string(),
            reason: None,
            durations_ns,
            precopy_ns,
            metrics: Some(metrics),
            peak_rss_bytes,
        },
        Err(failure) => SampleRecord {
            round,
            kernel: kernel_id,
            case: case.id.clone(),
            group: case.group.clone(),
            status: failure.status,
            reason: Some(failure.reason),
            durations_ns: Vec::new(),
            precopy_ns: Vec::new(),
            metrics: failure.metrics.map(|m| *m),
            peak_rss_bytes,
        },
    }
}

fn run_case(
    slot: &mut WorkerSlot,
    case: &Case,
    round: u64,
    timeout_override: Option<f64>,
) -> SampleRecord {
    let kernel = slot.kernel.manifest.id.clone();
    let base = |status: &str, reason: Option<String>| SampleRecord {
        round,
        kernel: kernel.clone(),
        case: case.id.clone(),
        group: case.group.clone(),
        status: status.to_string(),
        reason,
        durations_ns: Vec::new(),
        precopy_ns: Vec::new(),
        metrics: None,
        peak_rss_bytes: None,
    };
    if let Some(reason) = &slot.startup_error {
        return base("failed", Some(reason.clone()));
    }
    if slot.process.is_none() {
        match spawn_worker(&slot.binary, &repo_root()) {
            Ok((process, hello, startup_ms)) => {
                slot.hello = Some(hello);
                slot.startup_ms = Some(startup_ms);
                slot.process = Some(process);
            }
            Err(err) => return base("failed", Some(err)),
        }
    }
    let Some(hello) = &slot.hello else {
        return base("failed", Some("adapter has no hello".to_string()));
    };
    let missing: Vec<&str> = case
        .requires
        .iter()
        .filter(|op| !hello.ops.contains(op))
        .map(String::as_str)
        .collect();
    if !missing.is_empty() {
        return base(
            "unsupported",
            Some(format!("missing operations: {}", missing.join(", "))),
        );
    }
    let timeout = Duration::from_secs_f64(timeout_override.unwrap_or(case.timeout_s as f64));
    let outcome = match slot.process.as_mut() {
        Some(process) => execute_case(process, hello, case, timeout),
        None => Err(CallOutcome::local("failed", "adapter process unavailable")),
    };
    match outcome {
        Ok((durations_ns, precopy_ns, metrics)) => SampleRecord {
            round,
            kernel,
            case: case.id.clone(),
            group: case.group.clone(),
            status: "ok".to_string(),
            reason: None,
            durations_ns,
            precopy_ns,
            metrics: Some(metrics),
            peak_rss_bytes: None,
        },
        Err(failure) => {
            if failure.dead {
                slot.process = None;
            }
            SampleRecord {
                round,
                kernel,
                case: case.id.clone(),
                group: case.group.clone(),
                status: failure.status,
                reason: Some(failure.reason),
                durations_ns: Vec::new(),
                precopy_ns: Vec::new(),
                metrics: failure.metrics.map(|m| *m),
                peak_rss_bytes: None,
            }
        }
    }
}

struct CallOutcome {
    status: String,
    reason: String,
    dead: bool,
    metrics: Option<Box<VerifyMetrics>>,
}

impl CallOutcome {
    fn local(status: &str, reason: &str) -> Self {
        Self {
            status: status.to_string(),
            reason: reason.to_string(),
            dead: false,
            metrics: None,
        }
    }
}

fn execute_case(
    process: &mut AdapterProcess,
    _hello: &Hello,
    case: &Case,
    timeout: Duration,
) -> Result<(Vec<u64>, Vec<u64>, VerifyMetrics), CallOutcome> {
    let reset = process
        .call("reset", json!({}), timeout)
        .map_err(|err| map_call_error("setup-error", &err, None))?;
    let _ = reset;
    let prepare_params = serde_json::to_value(PrepareParams {
        script: case.prepare.clone(),
    })
    .map_err(|e| CallOutcome::local("failed", &format!("encode prepare: {e}")))?;
    let reply: PrepareReply = process
        .call("prepare", prepare_params, timeout)
        .map_err(|err| map_call_error("setup-error", &err, None))
        .and_then(|value| {
            serde_json::from_value(value)
                .map_err(|e| CallOutcome::local("setup-error", &format!("bad prepare reply: {e}")))
        })?;
    let args = cases::resolve_args(&case.timed.args, &reply.handles)
        .map_err(|e| CallOutcome::local("setup-error", &e))?;
    let time_params = serde_json::to_value(TimeParams {
        op: case.timed.op.clone(),
        args,
        min_time_ms: case.timed.min_time_ms,
        max_iters: case.timed.max_iters,
        warmup: case.timed.warmup,
    })
    .map_err(|e| CallOutcome::local("failed", &format!("encode time: {e}")))?;
    let time_reply: TimeReply = process
        .call("time", time_params, timeout)
        .map_err(|err| map_call_error("failed", &err, None))
        .and_then(deserialize_reply)?;
    let metrics: VerifyMetrics = process
        .call("verify", json!({"handle": time_reply.result}), timeout)
        .map_err(|err| map_call_error("failed", &err, None))
        .and_then(deserialize_reply)?;
    cases::check_expectations(&case.verify.expect, &metrics).map_err(|reason| {
        let mut outcome = CallOutcome::local("wrong", &reason);
        outcome.metrics = Some(Box::new(metrics.clone()));
        outcome
    })?;
    Ok((time_reply.durations_ns, time_reply.precopy_ns, metrics))
}

fn deserialize_reply<T: serde::de::DeserializeOwned>(value: Value) -> Result<T, CallOutcome> {
    serde_json::from_value(value)
        .map_err(|e| CallOutcome::local("failed", &format!("bad adapter reply: {e}")))
}

fn map_call_error(stage: &str, err: &CallError, _metrics: Option<VerifyMetrics>) -> CallOutcome {
    let (status, dead) = match err {
        CallError::Refused(error) => {
            let status = if stage == "setup-error" {
                "setup-error"
            } else {
                match error.kind {
                    ErrorKind::Unsupported => "unsupported",
                    ErrorKind::Invalid => "refused",
                    ErrorKind::Failed => "failed",
                }
            };
            (status, false)
        }
        CallError::Timeout => ("timeout", true),
        CallError::Crash(_) => ("crash", true),
        CallError::Protocol(_) => ("failed", false),
    };
    CallOutcome {
        status: status.to_string(),
        reason: err.describe(),
        dead,
        metrics: None,
    }
}

fn build_manifest(
    slots: &[WorkerSlot],
    cases: &[Case],
    rounds: u64,
    baseline: Option<&str>,
    memory: bool,
) -> Result<Value, String> {
    let mut kernels = Vec::new();
    for slot in slots {
        let sha = if slot.binary.is_file() {
            file_sha256(&slot.binary).ok()
        } else {
            None
        };
        kernels.push(json!({
            "id": slot.kernel.manifest.id,
            "name": slot.kernel.manifest.name,
            "upstream": slot.kernel.manifest.upstream,
            "pin": slot.kernel.manifest.pin,
            "license": slot.kernel.manifest.license,
            "local": slot.kernel.manifest.local,
            "profile": slot.kernel.manifest.profile,
            "toolchain": slot.kernel.manifest.toolchain,
            "features": slot.kernel.manifest.features,
            "rustflags": slot.kernel.manifest.rustflags,
            "adapter_sha256": sha,
            "adapter_binary": slot.binary.strip_prefix(repo_root()).ok().map(|p| p.display().to_string()),
            "startup_ms": slot.startup_ms,
            "startup_error": slot.startup_error,
            "hello": slot.hello.as_ref().and_then(|h| serde_json::to_value(h).ok()),
        }));
    }
    let case_bytes = serde_json::to_vec(cases).map_err(|e| e.to_string())?;
    let cases_hash = format!("{:x}", Sha256::digest(&case_bytes));
    let rustc = Command::new("rustc")
        .arg("--version")
        .output()
        .ok()
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
        .unwrap_or_default();
    let uname = Command::new("uname")
        .arg("-a")
        .output()
        .ok()
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
        .unwrap_or_default();
    let git_head = crate::corpus_common::git(&repo_root(), &["rev-parse", "HEAD"]).ok();
    let git_dirty = crate::corpus_common::git(
        &repo_root(),
        &["status", "--porcelain", "--untracked-files=no"],
    )
    .ok()
    .map(|status| !status.is_empty());
    let timestamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    Ok(json!({
        "tool": "cadperf",
        "version": env!("CARGO_PKG_VERSION"),
        "protocol": PROTOCOL_VERSION,
        "timestamp_unix": timestamp,
        "git_head": git_head,
        "git_dirty": git_dirty,
        "os": std::env::consts::OS,
        "arch": std::env::consts::ARCH,
        "uname": uname,
        "rustc": rustc,
        "cases_hash": cases_hash,
        "rounds": rounds,
        "baseline": baseline,
        "memory_mode": memory,
        "threads": 1,
        "single_thread_env": ["RAYON_NUM_THREADS=1", "OMP_NUM_THREADS=1", "OPENBLAS_NUM_THREADS=1"],
        "kernels": kernels,
    }))
}
