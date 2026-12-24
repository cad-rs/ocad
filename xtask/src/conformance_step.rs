//! STEP fixture runner for the conformance suite's hand-written STEP files.
//!
//! Invocation:
//!   cargo xtask conformance step [--dir DIR] [--out FILE] [--filter TEXT]
//!
//! `step` spawns the JSON-line adapter (`conformance serve`) as a child
//! process, drives it with the suite's protocol, and writes one report row
//! per fixture.

use std::fmt::Write as _;
use std::fs;
use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};

use serde_json::{Value, json};

use crate::corpus_common::{read_repo_snapshot, repo_root, take_value, verify_head};

const DEFAULT_DIR: &str = "temp/corpus/conformance";
const TIERS: [f64; 4] = [1e-7, 1e-6, 1e-5, 1e-3];
const TIER_LABELS: [&str; 4] = ["1e-7", "1e-6", "1e-5", "1e-3"];
const SEW_TOLERANCE: f64 = 2.0e-3;

#[derive(Clone, Copy)]
enum Mode {
    Solid,
    Flagged,
    HeldOrRefused,
    Sew,
    Unsewn,
}

struct Fixture {
    family: &'static str,
    file: &'static str,
    mode: Mode,
    volume: f64,
    area: f64,
}

fn fixtures() -> Vec<Fixture> {
    let pi = std::f64::consts::PI;
    let slab_volume = 2600.0;
    let slab_area = 400.0 + 400.0 * 1.0125f64.sqrt() + 520.0;
    let parabola_arc = 4.0 * 5f64.sqrt() + 2.0 * 2f64.asinh();
    let parabola_volume = 2.0 * (64.0 / 3.0);
    let parabola_area = parabola_volume + 2.0 * (8.0 + parabola_arc);
    let t = 1.5f64;
    let hyperbola_section = 2.0 * (t.sinh() * t.cosh() - t);
    let hyperbola_volume = 2.0 * hyperbola_section;
    let hyperbola_area = hyperbola_volume + 2.0 * (2.0 * t.sinh() + 7.066562900591665);
    let lens_arc = (3.0 * 10f64.sqrt() + 3f64.asinh()) / 3.0;
    vec![
        Fixture {
            family: "fixture-slab-read",
            file: "slab-with-spline-top.stp",
            mode: Mode::Solid,
            volume: slab_volume,
            area: slab_area,
        },
        Fixture {
            family: "fixture-slab-top-bezier",
            file: "slab-top-bezier.stp",
            mode: Mode::Solid,
            volume: slab_volume,
            area: slab_area,
        },
        Fixture {
            family: "fixture-slab-top-uniform",
            file: "slab-top-uniform.stp",
            mode: Mode::Solid,
            volume: slab_volume,
            area: slab_area,
        },
        Fixture {
            family: "fixture-slab-top-quasi-uniform",
            file: "slab-top-quasi-uniform.stp",
            mode: Mode::Solid,
            volume: slab_volume,
            area: slab_area,
        },
        Fixture {
            family: "fixture-slab-top-still-row",
            file: "slab-top-still-row.stp",
            mode: Mode::Solid,
            volume: slab_volume,
            area: slab_area,
        },
        Fixture {
            family: "fixture-assembly",
            file: "assembly-block-and-two-posts.stp",
            mode: Mode::Solid,
            volume: 6000.0 + 500.0 * pi,
            area: 2200.0 + 300.0 * pi,
        },
        Fixture {
            family: "fixture-assembly-missing-part",
            file: "assembly-naming-a-missing-part.stp",
            mode: Mode::HeldOrRefused,
            volume: 6000.0 + 250.0 * pi,
            area: 2200.0 + 150.0 * pi,
        },
        Fixture {
            family: "fixture-sew-ball",
            file: "ball-as-one-face.stp",
            mode: Mode::Sew,
            volume: 500.0 * pi / 3.0,
            area: 100.0 * pi,
        },
        Fixture {
            family: "fixture-sew-cone",
            file: "cone-as-one-face-and-its-base.stp",
            mode: Mode::Sew,
            volume: 250.0 * pi / 3.0,
            area: 25.0 * pi + 5.0 * pi * 125f64.sqrt(),
        },
        Fixture {
            family: "fixture-sew-lens",
            file: "lens-prism-faces.stp",
            mode: Mode::Sew,
            volume: 4.0,
            area: 8.0 + 2.0 * lens_arc,
        },
        Fixture {
            family: "fixture-sew-two-squares",
            file: "two-squares-apart.stp",
            mode: Mode::Unsewn,
            volume: 0.0,
            area: 0.0,
        },
        Fixture {
            family: "fixture-ball-bounded-at-poles",
            file: "ball-bounded-at-its-poles.stp",
            mode: Mode::Solid,
            volume: 500.0 * pi / 3.0,
            area: 100.0 * pi,
        },
        Fixture {
            family: "fixture-half-ball-rim-through-poles",
            file: "half-ball-rim-through-the-poles.stp",
            mode: Mode::Solid,
            volume: 250.0 * pi / 3.0,
            area: 75.0 * pi,
        },
        Fixture {
            family: "fixture-half-ball-bounds-flagged",
            file: "half-ball-bounds-flagged-false.stp",
            mode: Mode::Solid,
            volume: 250.0 * pi / 3.0,
            area: 75.0 * pi,
        },
        Fixture {
            family: "fixture-parabola-prism",
            file: "parabola-prism.stp",
            mode: Mode::Solid,
            volume: parabola_volume,
            area: parabola_area,
        },
        Fixture {
            family: "fixture-hyperbola-prism",
            file: "hyperbola-prism.stp",
            mode: Mode::Solid,
            volume: hyperbola_volume,
            area: hyperbola_area,
        },
        Fixture {
            family: "fixture-box-zero-length-edge",
            file: "box-zero-length-edge.stp",
            mode: Mode::Solid,
            volume: 6000.0,
            area: 2200.0,
        },
        Fixture {
            family: "fixture-void-outside",
            file: "void-outside-its-shell.stp",
            mode: Mode::Flagged,
            volume: 6000.0,
            area: 2200.0,
        },
    ]
}

pub fn cmd_step(args: &[String]) -> Result<(), String> {
    let mut dir = repo_root().join(DEFAULT_DIR);
    let mut out: Option<PathBuf> = None;
    let mut filter: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            "--filter" => filter = Some(take_value(args, &mut i, "--filter")?),
            other => return Err(format!("unknown conformance step argument {other}")),
        }
        i += 1;
    }
    let snapshot = read_repo_snapshot(
        &dir,
        &format!(
            "run `cargo xtask conformance fetch --dir {}` first",
            dir.display()
        ),
    )?;
    verify_head(&dir.join("repo"), &snapshot.repo_rev)?;
    let fixtures_dir = dir.join("repo").join("suite").join("fixtures").join("step");
    let out_path = out.unwrap_or_else(|| dir.join("report").join("step_fixtures.tsv"));
    let exe = std::env::current_exe().map_err(|e| format!("current executable: {e}"))?;
    let mut adapter = Adapter::spawn(&exe)?;
    let hello = reply_ok(&adapter.call(&json!({"cmd": "hello"}))?)?;
    let supported: Vec<String> = hello
        .get("supports")
        .and_then(Value::as_array)
        .map(|a| {
            a.iter()
                .filter_map(Value::as_str)
                .map(str::to_string)
                .collect()
        })
        .unwrap_or_default();

    let mut rows = Vec::new();
    let (mut total, mut passed, mut failed, mut unsupported) = (0usize, 0usize, 0usize, 0usize);
    for fixture in fixtures() {
        if let Some(filter) = &filter {
            if !fixture.family.contains(filter.as_str()) && !fixture.file.contains(filter.as_str())
            {
                continue;
            }
        }
        total += 1;
        let row = run_fixture(&mut adapter, &fixtures_dir, &fixture, &supported)?;
        match row.outcome.as_str() {
            "pass" | "refused" => passed += 1,
            "unsupported" => unsupported += 1,
            _ => failed += 1,
        }
        rows.push(row);
        let _ = adapter.call(&json!({"cmd": "reset"}));
    }
    drop(adapter);
    if let Some(parent) = out_path.parent() {
        fs::create_dir_all(parent)
            .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
    }
    let mut text = String::from(
        "family\tfile\tread_as\toutcome\ttier\tvolume\texpected_volume\tarea\texpected_area\tissues\tdetail\n",
    );
    for row in &rows {
        let _ = writeln!(
            text,
            "{}\t{}\t{}\t{}\t{}\t{:.12e}\t{:.12e}\t{:.12e}\t{:.12e}\t{}\t{}",
            row.family,
            row.file,
            row.read_as,
            row.outcome,
            row.tier.unwrap_or_default(),
            row.volume.unwrap_or(f64::NAN),
            row.expected_volume.unwrap_or(f64::NAN),
            row.area.unwrap_or(f64::NAN),
            row.expected_area.unwrap_or(f64::NAN),
            row.issues.join("; ").replace(['\t', '\n'], " "),
            row.detail.replace(['\t', '\n'], " ")
        );
    }
    fs::write(&out_path, text).map_err(|e| format!("cannot write {}: {e}", out_path.display()))?;
    println!(
        "conformance step fixtures: total={} passed={} failed={} unsupported={}",
        total, passed, failed, unsupported
    );
    for row in &rows {
        if row.outcome == "fail" {
            println!("  FAIL {}: {}", row.file, row.detail);
        }
    }
    println!("wrote {}", out_path.display());
    Ok(())
}

struct Row {
    family: String,
    file: String,
    read_as: String,
    outcome: String,
    tier: Option<&'static str>,
    volume: Option<f64>,
    expected_volume: Option<f64>,
    area: Option<f64>,
    expected_area: Option<f64>,
    issues: Vec<String>,
    detail: String,
}

fn run_fixture(
    adapter: &mut Adapter,
    dir: &Path,
    fixture: &Fixture,
    supported: &[String],
) -> Result<Row, String> {
    let mut row = Row {
        family: fixture.family.to_string(),
        file: fixture.file.to_string(),
        read_as: match fixture.mode {
            Mode::Solid => "solid",
            Mode::Flagged => "flagged",
            Mode::HeldOrRefused => "held_or_refused",
            Mode::Sew => "sewn",
            Mode::Unsewn => "unsewn",
        }
        .to_string(),
        outcome: "fail".to_string(),
        tier: None,
        volume: None,
        expected_volume: None,
        area: None,
        expected_area: None,
        issues: Vec::new(),
        detail: String::new(),
    };
    let path = dir.join(fixture.file);
    let text =
        fs::read_to_string(&path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    let seeks_sew = matches!(fixture.mode, Mode::Sew | Mode::Unsewn);
    if seeks_sew && !supported.iter().any(|s| s == "sew") {
        row.outcome = "unsupported".to_string();
        row.detail = "sew is not offered".to_string();
        return Ok(row);
    }
    let reply = if seeks_sew {
        adapter.call(&json!({
            "cmd": "sew",
            "text": text,
            "tolerance": SEW_TOLERANCE,
        }))?
    } else {
        adapter.call(&json!({"cmd": "read_step", "text": text}))?
    };
    if let Some((kind, reason)) = reply_error(&reply) {
        if matches!(fixture.mode, Mode::Unsewn) {
            if kind == "unsupported" {
                row.outcome = "unsupported".to_string();
            } else {
                row.outcome = "refused".to_string();
            }
            row.detail = format!("{kind}: {reason}");
            return Ok(row);
        }
        if kind == "unsupported" {
            row.outcome = "unsupported".to_string();
        } else if matches!(fixture.mode, Mode::Flagged | Mode::HeldOrRefused) {
            row.outcome = "pass".to_string();
            row.detail = format!("refused: {kind}: {reason}");
        } else if matches!(fixture.mode, Mode::Sew) {
            row.outcome = "fail".to_string();
            row.detail = format!("sew failed: {kind}: {reason}");
        } else {
            row.outcome = "fail".to_string();
            row.detail = format!("read failed: {kind}: {reason}");
        }
        return Ok(row);
    }
    let handle = reply_ok(&reply)?;
    let s = handle.as_u64().unwrap_or(0);
    if matches!(fixture.mode, Mode::Unsewn) {
        row.outcome = "fail".to_string();
        row.detail = "sew unexpectedly supported".to_string();
        return Ok(row);
    }
    if matches!(fixture.mode, Mode::Flagged) {
        let issues = check_issues(adapter, s)?;
        row.issues = issues;
        if !row.issues.is_empty() {
            row.outcome = "pass".to_string();
            row.detail = format!("read and found invalid: {}", row.issues.join("; "));
        } else {
            row.outcome = "fail".to_string();
            row.detail = "read and found valid".to_string();
        }
        return Ok(row);
    }
    let issues = if supported.iter().any(|f| f == "check") {
        check_issues(adapter, s)?
    } else {
        Vec::new()
    };
    row.issues = issues;
    if matches!(fixture.mode, Mode::HeldOrRefused) && !row.issues.is_empty() {
        row.outcome = "pass".to_string();
        row.detail = format!("read and found invalid: {}", row.issues.join("; "));
        return Ok(row);
    }
    let Some(volume) = query_measure(adapter, s, "volume", &mut row)? else {
        return Ok(row);
    };
    let Some(area) = query_measure(adapter, s, "area", &mut row)? else {
        return Ok(row);
    };
    row.volume = Some(volume);
    row.area = Some(area);
    row.expected_volume = Some(fixture.volume);
    row.expected_area = Some(fixture.area);
    let dv = (volume - fixture.volume).abs();
    let da = (area - fixture.area).abs();
    let area_bound = 1e-6 * fixture.area.abs() + 1e-9;
    let mut tier = None;
    for (&eps, label) in TIERS.iter().zip(TIER_LABELS) {
        let volume_bound = 10.0 * fixture.area * eps + 1e-9 * fixture.volume.abs();
        if row.issues.is_empty() && dv <= volume_bound && da <= area_bound {
            tier = Some(label);
            break;
        }
    }
    if let Some(tier) = tier {
        row.tier = Some(tier);
        row.outcome = "pass".to_string();
    } else if !row.issues.is_empty() {
        row.detail = format!("checker issues: {}", row.issues.join("; "));
    } else {
        row.detail = format!("volume off by {dv:.3e}, area off by {da:.3e}");
    }
    Ok(row)
}

fn query_measure(
    adapter: &mut Adapter,
    s: u64,
    command: &str,
    row: &mut Row,
) -> Result<Option<f64>, String> {
    match query_number(adapter, s, command) {
        Ok(value) => Ok(Some(value)),
        Err((kind, reason)) => {
            if kind == "unsupported" {
                row.outcome = "unsupported".to_string();
                row.detail = format!("{command}: {reason}");
            } else {
                row.detail = format!("{command} failed: {reason}");
            }
            Ok(None)
        }
    }
}

fn query_number(adapter: &mut Adapter, s: u64, command: &str) -> Result<f64, (String, String)> {
    let reply = adapter
        .call(&json!({"cmd": command, "s": s}))
        .map_err(|error| ("failed".to_string(), error))?;
    if let Some(value) = reply_ok(&reply).ok().and_then(|v| v.as_f64()) {
        return Ok(value);
    }
    Err(reply_error(&reply).unwrap_or_else(|| ("failed".to_string(), "no number".to_string())))
}

fn check_issues(adapter: &mut Adapter, s: u64) -> Result<Vec<String>, String> {
    let reply = adapter.call(&json!({"cmd": "check", "s": s}))?;
    if let Ok(value) = reply_ok(&reply) {
        return Ok(value
            .as_array()
            .map(|a| {
                a.iter()
                    .filter_map(Value::as_str)
                    .map(str::to_string)
                    .collect()
            })
            .unwrap_or_default());
    }
    match reply_error(&reply) {
        Some((kind, _)) if kind == "unsupported" => Ok(Vec::new()),
        Some((_, reason)) => Err(format!("check: {reason}")),
        None => Err(format!("unexpected check reply {reply}")),
    }
}

struct Adapter {
    child: Child,
    stdin: std::process::ChildStdin,
    stdout: BufReader<std::process::ChildStdout>,
}

impl Adapter {
    fn spawn(exe: &Path) -> Result<Self, String> {
        let mut child = Command::new(exe)
            .args(["conformance", "serve"])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::inherit())
            .spawn()
            .map_err(|e| format!("cannot spawn adapter: {e}"))?;
        let stdin = child.stdin.take().ok_or("adapter has no stdin")?;
        let stdout = child.stdout.take().ok_or("adapter has no stdout")?;
        Ok(Self {
            child,
            stdin,
            stdout: BufReader::new(stdout),
        })
    }

    fn call(&mut self, request: &Value) -> Result<Value, String> {
        let line = serde_json::to_string(request).map_err(|e| format!("encode request: {e}"))?;
        writeln!(self.stdin, "{line}").map_err(|e| format!("write adapter: {e}"))?;
        self.stdin
            .flush()
            .map_err(|e| format!("flush adapter: {e}"))?;
        let mut reply = String::new();
        let n = self
            .stdout
            .read_line(&mut reply)
            .map_err(|e| format!("read adapter: {e}"))?;
        if n == 0 {
            return Err("adapter closed stdout".to_string());
        }
        serde_json::from_str(&reply).map_err(|e| format!("bad adapter reply {reply:?}: {e}"))
    }
}

impl Drop for Adapter {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
    }
}

fn reply_error(reply: &Value) -> Option<(String, String)> {
    reply.get("err").and_then(Value::as_str).map(|reason| {
        let kind = reply
            .get("kind")
            .and_then(Value::as_str)
            .unwrap_or("failed")
            .to_string();
        (kind, reason.to_string())
    })
}

fn reply_ok(reply: &Value) -> Result<Value, String> {
    reply
        .get("ok")
        .cloned()
        .ok_or_else(|| format!("unexpected reply {reply}"))
}
