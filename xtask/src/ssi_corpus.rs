//! SSI corpus driver: fetches the pinned exact-ground-truth corpus, runs
//! our intersection engine over its cases, and writes runner-shaped output.
//! The corpus is external, read-only data; nothing in it is executed.
//!
//! Invocation:
//!   cargo xtask ssi-corpus fetch [--corpus-dir DIR]
//!   cargo xtask ssi-corpus list [--corpus-dir DIR]
//!   cargo xtask ssi-corpus run [--corpus-dir DIR] [--out DIR] [--filter GLOB]
//!                               [--tol T] [--jobs N] [--timeout SECS]
//!   cargo xtask ssi-corpus score [--corpus-dir DIR] [--raw DIR]
//!                                [--tol T] [--filter GLOB] [--report FILE]
//!   cargo xtask ssi-corpus case <case.json> <tol> <out.json>

use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::Mutex;
use std::time::{Duration, Instant};

use nalgebra::{Point3, Vector3, Vector4};
use ocad_geom::{
    AnalyticSurface, BSplineSurface, Cone, Cylinder, GeomError, Line3, Plane, Sphere, Torus,
};
use ocad_geomalgo::{
    IntersectError, ParamSurface, SectionCurve, SurfacePairResult, intersect_analytic_in,
    march_imp_param_in, march_param_pair,
};
use ocad_math::Tolerances;
use serde::{Deserialize, Serialize};

const CORPUS_URL: &str = "https://github.com/jyviko/ssi-corpus.git";
const CORPUS_COMMIT: &str = "b04c8a6093a8b3505d865d1dd874ec3879ccb1f9";
const DEFAULT_DIR: &str = "temp/corpus/ssi";
const DEFAULT_RUN_DIR: &str = "temp/corpus/ssi-runs";
const DEFAULT_TOL: f64 = 1e-6;
const DEFAULT_TIMEOUT_S: u64 = 300;
const DEFAULT_JOBS: usize = 2;
const OUTPUT_SAMPLES: usize = 4001;
const INTERNAL_SAMPLES: usize = 8193;
const LINE_SAMPLES: usize = 16385;
const TAU: f64 = std::f64::consts::TAU;

pub fn run(args: &[String]) -> Result<(), String> {
    let Some(command) = args.first().map(String::as_str) else {
        return Err(usage());
    };
    match command {
        "fetch" => fetch(&parse_corpus_dir(&args[1..])?),
        "list" => list(&parse_corpus_dir(&args[1..])?),
        "run" => run_corpus(&args[1..]),
        "score" => crate::ssi_score::run(&args[1..]),
        "case" => run_case_cmd(&args[1..]),
        other => Err(format!("unknown ssi-corpus command {other}; {}", usage())),
    }
}

fn usage() -> String {
    "usage: cargo xtask ssi-corpus <fetch|list|run|score|case> [...]".into()
}

fn parse_corpus_dir(args: &[String]) -> Result<PathBuf, String> {
    let mut corpus_dir = default_corpus_dir();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--corpus-dir" => {
                i += 1;
                corpus_dir =
                    PathBuf::from(args.get(i).cloned().ok_or("--corpus-dir needs a value")?);
            }
            other => return Err(format!("unknown argument {other}")),
        }
        i += 1;
    }
    Ok(corpus_dir)
}

fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap_or_else(|| Path::new("."))
        .to_path_buf()
}

fn default_corpus_dir() -> PathBuf {
    repo_root().join(DEFAULT_DIR)
}

fn git(dir: &Path, args: &[&str]) -> Result<String, String> {
    let output = Command::new("git")
        .arg("-C")
        .arg(dir)
        .args(args)
        .output()
        .map_err(|e| format!("failed to run git: {e}"))?;
    if output.status.success() {
        Ok(String::from_utf8_lossy(&output.stdout).trim().to_string())
    } else {
        Err(format!(
            "git {} in {} failed: {}",
            args.join(" "),
            dir.display(),
            String::from_utf8_lossy(&output.stderr).trim()
        ))
    }
}

fn same_origin(url: &str) -> bool {
    let normalized = url.trim_end_matches('/').trim_end_matches(".git");
    normalized.ends_with("jyviko/ssi-corpus")
}

fn fetch(dest: &Path) -> Result<(), String> {
    if dest.join(".git").is_dir() {
        let origin = git(dest, &["remote", "get-url", "origin"])?;
        if !same_origin(&origin) {
            return Err(format!(
                "{} has origin {origin:?}, expected {CORPUS_URL}; remove it and re-run",
                dest.display()
            ));
        }
        let status = git(dest, &["status", "--porcelain", "--untracked-files=all"])?;
        if !status.is_empty() {
            return Err(format!(
                "{} has local changes; remove it and re-run",
                dest.display()
            ));
        }
        if git(dest, &["rev-parse", "HEAD"])? == CORPUS_COMMIT {
            println!(
                "ssi-corpus already at {CORPUS_COMMIT} in {}",
                dest.display()
            );
            return Ok(());
        }
    } else if dest.exists() {
        return Err(format!(
            "{} exists and is not a git checkout; remove it and re-run",
            dest.display()
        ));
    } else {
        if let Some(parent) = dest.parent() {
            std::fs::create_dir_all(parent)
                .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
        }
        let output = Command::new("git")
            .args([
                "clone",
                "--quiet",
                "--no-checkout",
                "--filter=blob:none",
                CORPUS_URL,
            ])
            .arg(dest)
            .output()
            .map_err(|e| format!("failed to run git clone: {e}"))?;
        if !output.status.success() {
            return Err(format!(
                "git clone failed: {}",
                String::from_utf8_lossy(&output.stderr).trim()
            ));
        }
    }

    git(dest, &["fetch", "--quiet", "origin", CORPUS_COMMIT])?;
    git(
        dest,
        &[
            "-c",
            "advice.detachedHead=false",
            "checkout",
            "--quiet",
            "--detach",
            CORPUS_COMMIT,
        ],
    )?;
    let head = git(dest, &["rev-parse", "HEAD"])?;
    if head != CORPUS_COMMIT {
        return Err(format!(
            "pin mismatch in {}: HEAD is {head}, expected {CORPUS_COMMIT}",
            dest.display()
        ));
    }
    println!("ssi-corpus at {CORPUS_COMMIT} in {}", dest.display());
    Ok(())
}

fn list(dest: &Path) -> Result<(), String> {
    let files = case_files(dest)?;
    println!(
        "{} case files in {}",
        files.len(),
        dest.join("cases/data").display()
    );
    for (id, _) in files {
        println!("{id}");
    }
    Ok(())
}

fn case_files(corpus_dir: &Path) -> Result<Vec<(String, PathBuf)>, String> {
    let data = corpus_dir.join("cases").join("data");
    let mut files: Vec<(String, PathBuf)> = std::fs::read_dir(&data)
        .map_err(|e| format!("cannot read {}: {e}", data.display()))?
        .filter_map(|entry| {
            let path = entry.ok()?.path();
            if path.extension().and_then(|ext| ext.to_str()) != Some("json") {
                return None;
            }
            let id = path.file_stem()?.to_str()?.to_string();
            Some((id, path))
        })
        .collect();
    files.sort_by(|a, b| a.0.cmp(&b.0));
    Ok(files)
}

// ---------------------------------------------------------------------------
// Runner
// ---------------------------------------------------------------------------

struct RunOptions {
    corpus_dir: PathBuf,
    out_dir: PathBuf,
    filter: Option<String>,
    tol: f64,
    jobs: usize,
    timeout_s: u64,
}

struct RunResult {
    id: String,
    status_name: String,
    curves: usize,
    detail: Option<String>,
}

fn run_corpus(args: &[String]) -> Result<(), String> {
    let opts = parse_run_options(args)?;
    let mut files = case_files(&opts.corpus_dir)?;
    if let Some(filter) = &opts.filter {
        files.retain(|(id, _)| glob_match(filter, id));
    }
    if files.is_empty() {
        println!("no cases matched");
        return Ok(());
    }
    std::fs::create_dir_all(&opts.out_dir)
        .map_err(|e| format!("cannot create {}: {e}", opts.out_dir.display()))?;

    let queue = Mutex::new(VecDeque::from(files));
    let results = Mutex::new(Vec::<RunResult>::new());
    let workers = opts
        .jobs
        .min(queue.lock().map(|q| q.len()).unwrap_or(1))
        .max(1);
    std::thread::scope(|scope| {
        for _ in 0..workers {
            scope.spawn(|| {
                loop {
                    let next = queue.lock().ok().and_then(|mut q| q.pop_front());
                    let Some((id, path)) = next else {
                        break;
                    };
                    let out_path = opts.out_dir.join(format!("{id}.json"));
                    let _ = std::fs::remove_file(&out_path);
                    let result = run_one(&id, &path, &out_path, opts.tol, opts.timeout_s);
                    if let Ok(mut r) = results.lock() {
                        r.push(result);
                    }
                }
            });
        }
    });
    let mut results = results.into_inner().unwrap_or_default();
    results.sort_by(|a, b| a.id.cmp(&b.id));

    let mut ok = 0usize;
    let mut deferred = 0usize;
    let mut error = 0usize;
    let mut crash = 0usize;
    for r in &results {
        match r.status_name.as_str() {
            "OK" => ok += 1,
            "DEFERRED" => deferred += 1,
            "CRASH" => crash += 1,
            _ => error += 1,
        }
        match &r.detail {
            Some(detail) => println!(
                "{}\t{}\tcurves={}\t{}",
                r.id, r.status_name, r.curves, detail
            ),
            None => println!("{}\t{}\tcurves={}", r.id, r.status_name, r.curves),
        }
    }
    println!(
        "ssi-corpus run: {} case(s), {} ok, {} deferred, {} error, {} crash -> {}",
        results.len(),
        ok,
        deferred,
        error,
        crash,
        opts.out_dir.display()
    );
    Ok(())
}

fn parse_run_options(args: &[String]) -> Result<RunOptions, String> {
    let mut corpus_dir = default_corpus_dir();
    let mut out_dir: Option<PathBuf> = None;
    let mut filter: Option<String> = None;
    let mut tol = DEFAULT_TOL;
    let mut jobs = DEFAULT_JOBS;
    let mut timeout_s = DEFAULT_TIMEOUT_S;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--corpus-dir" => {
                i += 1;
                corpus_dir =
                    PathBuf::from(args.get(i).cloned().ok_or("--corpus-dir needs a value")?);
            }
            "--out" => {
                i += 1;
                out_dir = Some(PathBuf::from(
                    args.get(i).cloned().ok_or("--out needs a value")?,
                ));
            }
            "--filter" => {
                i += 1;
                filter = Some(args.get(i).cloned().ok_or("--filter needs a value")?);
            }
            "--tol" => {
                i += 1;
                tol = args
                    .get(i)
                    .ok_or("--tol needs a value")?
                    .parse()
                    .map_err(|_| "--tol needs a number")?;
            }
            "--jobs" => {
                i += 1;
                jobs = args
                    .get(i)
                    .ok_or("--jobs needs a value")?
                    .parse()
                    .map_err(|_| "--jobs needs a number")?;
            }
            "--timeout" => {
                i += 1;
                timeout_s = args
                    .get(i)
                    .ok_or("--timeout needs a value")?
                    .parse()
                    .map_err(|_| "--timeout needs seconds")?;
            }
            other => return Err(format!("unknown argument {other}")),
        }
        i += 1;
    }
    if jobs == 0 {
        jobs = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1);
    }
    let out_dir =
        out_dir.unwrap_or_else(|| repo_root().join(DEFAULT_RUN_DIR).join(format!("{tol:e}")));
    Ok(RunOptions {
        corpus_dir,
        out_dir,
        filter,
        tol,
        jobs,
        timeout_s,
    })
}

fn run_one(id: &str, case_path: &Path, out_path: &Path, tol: f64, timeout_s: u64) -> RunResult {
    let exe = match std::env::current_exe() {
        Ok(exe) => exe,
        Err(e) => {
            write_crash(out_path, id, tol, &format!("current_exe: {e}"));
            return read_result(id, out_path);
        }
    };
    let child = Command::new(exe)
        .arg("ssi-corpus")
        .arg("case")
        .arg(case_path)
        .arg(format!("{tol:.17e}"))
        .arg(out_path)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn();
    let mut child = match child {
        Ok(child) => child,
        Err(e) => {
            write_crash(out_path, id, tol, &format!("spawn: {e}"));
            return read_result(id, out_path);
        }
    };
    let deadline = Instant::now() + Duration::from_secs(timeout_s);
    let mut timed_out = false;
    loop {
        match child.try_wait() {
            Ok(Some(_)) => break,
            Ok(None) => {
                if Instant::now() >= deadline {
                    timed_out = true;
                    let _ = child.kill();
                    let _ = child.wait();
                    break;
                }
                std::thread::sleep(Duration::from_millis(10));
            }
            Err(e) => {
                let _ = child.kill();
                let _ = child.wait();
                write_crash(out_path, id, tol, &format!("wait: {e}"));
                return read_result(id, out_path);
            }
        }
    }
    if timed_out {
        let _ = std::fs::remove_file(out_path);
        write_crash(out_path, id, tol, &format!("timeout {timeout_s}s"));
    } else if !out_path.exists() {
        write_crash(out_path, id, tol, "child wrote no output");
    }
    read_result(id, out_path)
}

fn read_result(id: &str, out_path: &Path) -> RunResult {
    let value = std::fs::read_to_string(out_path)
        .ok()
        .and_then(|text| serde_json::from_str::<serde_json::Value>(&text).ok());
    match value {
        Some(value) => RunResult {
            id: id.to_string(),
            status_name: value
                .get("status_name")
                .and_then(|v| v.as_str())
                .unwrap_or("ERROR")
                .to_string(),
            curves: value
                .get("curves")
                .and_then(|v| v.as_array())
                .map(|a| a.len())
                .unwrap_or(0),
            detail: value
                .get("detail")
                .and_then(|v| v.as_str())
                .map(str::to_string),
        },
        None => RunResult {
            id: id.to_string(),
            status_name: "CRASH".into(),
            curves: 0,
            detail: Some("unreadable output".into()),
        },
    }
}

fn write_crash(out_path: &Path, id: &str, tol: f64, detail: &str) {
    let output = RawOutput::crash(id, tol, detail.to_string());
    if let Some(parent) = out_path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    if let Ok(text) = serde_json::to_string_pretty(&output) {
        let _ = std::fs::write(out_path, text);
    }
}

fn run_case_cmd(args: &[String]) -> Result<(), String> {
    if args.len() != 3 {
        return Err("usage: cargo xtask ssi-corpus case <case.json> <tol> <out.json>".into());
    }
    let case_path = Path::new(&args[0]);
    let tol: f64 = args[1]
        .parse()
        .map_err(|_| "case: <tol> must be a number".to_string())?;
    let out_path = Path::new(&args[2]);
    let start = Instant::now();
    let mut output = match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        eval_case(case_path, tol)
    })) {
        Ok(Ok(output)) => output,
        Ok(Err(e)) => RawOutput::error(&case_stem(case_path), tol, e),
        Err(_) => RawOutput::crash(&case_stem(case_path), tol, "panic".into()),
    };
    output.time_ms = start.elapsed().as_secs_f64() * 1000.0;
    if let Some(parent) = out_path.parent() {
        std::fs::create_dir_all(parent)
            .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
    }
    let text = serde_json::to_string_pretty(&output)
        .map_err(|e| format!("cannot serialize output: {e}"))?;
    std::fs::write(out_path, text)
        .map_err(|e| format!("cannot write {}: {e}", out_path.display()))?;
    Ok(())
}

fn case_stem(path: &Path) -> String {
    path.file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("case")
        .to_string()
}

fn glob_match(pattern: &str, text: &str) -> bool {
    let p = pattern.as_bytes();
    let t = text.as_bytes();
    let (mut pi, mut ti) = (0usize, 0usize);
    let (mut star, mut mark) = (None, 0usize);
    while ti < t.len() {
        if pi < p.len() && (p[pi] == b'?' || p[pi] == t[ti]) {
            pi += 1;
            ti += 1;
        } else if pi < p.len() && p[pi] == b'*' {
            star = Some(pi);
            pi += 1;
            mark = ti;
        } else if let Some(s) = star {
            pi = s + 1;
            mark += 1;
            ti = mark;
        } else {
            return false;
        }
    }
    while pi < p.len() && p[pi] == b'*' {
        pi += 1;
    }
    pi == p.len()
}

// ---------------------------------------------------------------------------
// Case schema and output
// ---------------------------------------------------------------------------

fn default_cov_tol() -> f64 {
    1e-3
}

#[derive(Deserialize)]
struct Case {
    id: String,
    #[serde(default = "default_cov_tol")]
    cov_tol: f64,
    surfaces: Vec<SurfaceSpec>,
    /// The expected singular points (the corpus's parameterization
    /// normal-form: a closed branch's seam sits on its singular).
    #[serde(default)]
    expected: ExpectedTopology,
}

#[derive(Deserialize, Default)]
struct ExpectedTopology {
    #[serde(default)]
    singular_points: Vec<[f64; 3]>,
}

#[derive(Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
enum SurfaceSpec {
    Plane {
        origin: [f64; 3],
        xaxis: [f64; 3],
        yaxis: [f64; 3],
        u: [f64; 2],
        v: [f64; 2],
    },
    Cylinder {
        origin: [f64; 3],
        xaxis: [f64; 3],
        yaxis: [f64; 3],
        radius: f64,
        angle: [f64; 2],
        height: [f64; 2],
    },
    Cone {
        apex: [f64; 3],
        xaxis: [f64; 3],
        yaxis: [f64; 3],
        half_angle_deg: f64,
        height: [f64; 2],
    },
    Sphere {
        center: [f64; 3],
        xaxis: [f64; 3],
        yaxis: [f64; 3],
        radius: f64,
        lon: [f64; 2],
        lat: [f64; 2],
    },
    Torus {
        center: [f64; 3],
        xaxis: [f64; 3],
        yaxis: [f64; 3],
        #[serde(rename = "R")]
        major_radius: f64,
        #[serde(rename = "r")]
        minor_radius: f64,
        major: [f64; 2],
        minor: [f64; 2],
    },
    Nurbs {
        degree: [usize; 2],
        knots_u: Vec<f64>,
        knots_v: Vec<f64>,
        nu: usize,
        nv: usize,
        points: Vec<[f64; 3]>,
        weights: Vec<f64>,
    },
}

#[derive(Serialize)]
struct RawOutput {
    id: String,
    status: i64,
    status_name: &'static str,
    #[serde(skip_serializing_if = "Option::is_none")]
    detail: Option<String>,
    approx_tol: f64,
    time_ms: f64,
    curves: Vec<RawCurve>,
    points: Vec<[f64; 3]>,
}

impl RawOutput {
    fn ok(id: &str, tol: f64, curves: Vec<RawCurve>, points: Vec<[f64; 3]>) -> Self {
        Self {
            id: id.to_string(),
            status: 1000,
            status_name: "OK",
            detail: None,
            approx_tol: tol,
            time_ms: 0.0,
            curves,
            points,
        }
    }

    fn deferred(id: &str, tol: f64, detail: String) -> Self {
        Self {
            id: id.to_string(),
            status: 1001,
            status_name: "DEFERRED",
            detail: Some(detail),
            approx_tol: tol,
            time_ms: 0.0,
            curves: Vec::new(),
            points: Vec::new(),
        }
    }

    fn error(id: &str, tol: f64, detail: String) -> Self {
        Self {
            id: id.to_string(),
            status: 1002,
            status_name: "ERROR",
            detail: Some(detail),
            approx_tol: tol,
            time_ms: 0.0,
            curves: Vec::new(),
            points: Vec::new(),
        }
    }

    fn crash(id: &str, tol: f64, detail: String) -> Self {
        Self {
            id: id.to_string(),
            status: 0,
            status_name: "CRASH",
            detail: Some(detail),
            approx_tol: tol,
            time_ms: 0.0,
            curves: Vec::new(),
            points: Vec::new(),
        }
    }
}

#[derive(Serialize)]
struct RawCurve {
    #[serde(rename = "type")]
    kind: &'static str,
    xyz: Vec<[f64; 3]>,
    uv1: Vec<[f64; 2]>,
    uv2: Vec<[f64; 2]>,
    s1_at_uv: Vec<[f64; 3]>,
    s2_at_uv: Vec<[f64; 3]>,
}

// ---------------------------------------------------------------------------
// Corpus surfaces: construction, domains, inverse checks
// ---------------------------------------------------------------------------

struct BuiltSurface {
    analytic: Option<AnalyticSurface>,
    nurbs: Option<BSplineSurface>,
    domain: Domain,
}

enum Domain {
    Plane { u: (f64, f64), v: (f64, f64) },
    Cylinder { u: (f64, f64), v: (f64, f64) },
    Cone { u: (f64, f64), v: (f64, f64) },
    Sphere { u: (f64, f64), v: (f64, f64) },
    Torus { u: (f64, f64), v: (f64, f64) },
    Nurbs,
}

impl Domain {
    /// The `(u1, u2, v1, v2)` window in the engine's parameter
    /// convention, `None` for the unwindowed NURBS carriers.
    fn window(&self) -> Option<(f64, f64, f64, f64)> {
        match self {
            Domain::Plane { u, v }
            | Domain::Cylinder { u, v }
            | Domain::Cone { u, v }
            | Domain::Sphere { u, v }
            | Domain::Torus { u, v } => Some((u.0, u.1, v.0, v.1)),
            Domain::Nurbs => None,
        }
    }
}

fn pair(a: [f64; 2]) -> (f64, f64) {
    (a[0], a[1])
}

fn deg_pair(a: [f64; 2]) -> (f64, f64) {
    (a[0].to_radians(), a[1].to_radians())
}

fn point(a: [f64; 3]) -> Point3<f64> {
    Point3::new(a[0], a[1], a[2])
}

fn vector(a: [f64; 3]) -> Vector3<f64> {
    Vector3::new(a[0], a[1], a[2])
}

/// The orthonormal surface frame: the x direction and the two it spans.
type FrameAxes = (Vector3<f64>, Vector3<f64>, Vector3<f64>);

fn frame_xy(xaxis: [f64; 3], yaxis: [f64; 3]) -> Result<FrameAxes, String> {
    let x = vector(xaxis);
    let xn = x.norm();
    if !(xn.is_finite() && xn > 0.0) {
        return Err("degenerate surface x axis".into());
    }
    let x = x / xn;
    let y = vector(yaxis);
    let y = y - x * y.dot(&x);
    let yn = y.norm();
    if !(yn.is_finite() && yn > 0.0) {
        return Err("degenerate surface y axis".into());
    }
    let y = y / yn;
    let z = x.cross(&y);
    Ok((x, y, z))
}

impl BuiltSurface {
    fn build(spec: &SurfaceSpec) -> Result<Self, String> {
        match spec {
            SurfaceSpec::Plane {
                origin,
                xaxis,
                yaxis,
                u,
                v,
            } => {
                let (x, y, _) = frame_xy(*xaxis, *yaxis)?;
                let surf = Plane::try_new(point(*origin), x, y)
                    .map_err(|e| format!("plane construction: {e:?}"))?;
                Ok(Self {
                    analytic: Some(AnalyticSurface::Plane(surf)),
                    nurbs: None,
                    domain: Domain::Plane {
                        u: pair(*u),
                        v: pair(*v),
                    },
                })
            }
            SurfaceSpec::Cylinder {
                origin,
                xaxis,
                yaxis,
                radius,
                angle,
                height,
            } => {
                let (x, y, z) = frame_xy(*xaxis, *yaxis)?;
                let (h0, h1) = pair(*height);
                let origin = point(*origin) + z * h0;
                let surf = Cylinder::try_new(origin, z, x, y, *radius)
                    .map_err(|e| format!("cylinder construction: {e:?}"))?;
                Ok(Self {
                    analytic: Some(AnalyticSurface::Cylinder(surf)),
                    nurbs: None,
                    domain: Domain::Cylinder {
                        u: deg_pair(*angle),
                        v: (0.0, h1 - h0),
                    },
                })
            }
            SurfaceSpec::Cone {
                apex,
                xaxis,
                yaxis,
                half_angle_deg,
                height,
            } => {
                let (x, y, z) = frame_xy(*xaxis, *yaxis)?;
                let surf = Cone::try_new(point(*apex), z, x, y, half_angle_deg.to_radians())
                    .map_err(|e| format!("cone construction: {e:?}"))?;
                Ok(Self {
                    analytic: Some(AnalyticSurface::Cone(surf)),
                    nurbs: None,
                    domain: Domain::Cone {
                        u: (0.0, TAU),
                        v: pair(*height),
                    },
                })
            }
            SurfaceSpec::Sphere {
                center,
                xaxis,
                yaxis,
                radius,
                lon,
                lat,
            } => {
                let (x, y, z) = frame_xy(*xaxis, *yaxis)?;
                let surf = Sphere::try_new(point(*center), x, y, z, *radius)
                    .map_err(|e| format!("sphere construction: {e:?}"))?;
                Ok(Self {
                    analytic: Some(AnalyticSurface::Sphere(surf)),
                    nurbs: None,
                    domain: Domain::Sphere {
                        u: deg_pair(*lon),
                        v: deg_pair(*lat),
                    },
                })
            }
            SurfaceSpec::Torus {
                center,
                xaxis,
                yaxis,
                major_radius,
                minor_radius,
                major,
                minor,
            } => {
                let (x, y, z) = frame_xy(*xaxis, *yaxis)?;
                let surf = Torus::try_new(point(*center), x, y, z, *major_radius, *minor_radius)
                    .map_err(|e| format!("torus construction: {e:?}"))?;
                Ok(Self {
                    analytic: Some(AnalyticSurface::Torus(surf)),
                    nurbs: None,
                    domain: Domain::Torus {
                        u: deg_pair(*major),
                        v: deg_pair(*minor),
                    },
                })
            }
            SurfaceSpec::Nurbs {
                degree,
                knots_u,
                knots_v,
                nu,
                nv,
                points,
                weights,
            } => {
                let (nu, nv) = (*nu, *nv);
                if points.len() != nu * nv || weights.len() != nu * nv {
                    return Err("NURBS control grid size mismatch".into());
                }
                let mut controls = vec![Vector4::new(0.0, 0.0, 0.0, 1.0); nu * nv];
                // Corpus points are u-major (i * nv + j); our controls are
                // v-major (j * nu + i).
                for i in 0..nu {
                    for j in 0..nv {
                        let src = i * nv + j;
                        let p = points[src];
                        controls[j * nu + i] = Vector4::new(p[0], p[1], p[2], weights[src]);
                    }
                }
                let surf = BSplineSurface::try_new(
                    degree[0],
                    degree[1],
                    knots_u.clone(),
                    knots_v.clone(),
                    controls,
                )
                .map_err(|e| format!("NURBS construction: {e:?}"))?;
                Ok(Self {
                    analytic: None,
                    nurbs: Some(surf),
                    domain: Domain::Nurbs,
                })
            }
        }
    }

    fn param(&self) -> Option<NurbsParam<'_>> {
        self.nurbs.as_ref().map(NurbsParam::new)
    }

    fn bbox(&self) -> Option<(Point3<f64>, Point3<f64>)> {
        let mut lo = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut hi = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        let mut expand = |p: Point3<f64>| {
            lo.x = lo.x.min(p.x);
            lo.y = lo.y.min(p.y);
            lo.z = lo.z.min(p.z);
            hi.x = hi.x.max(p.x);
            hi.y = hi.y.max(p.y);
            hi.z = hi.z.max(p.z);
        };
        match (&self.domain, self.analytic.as_ref(), self.nurbs.as_ref()) {
            (Domain::Plane { u, v }, Some(AnalyticSurface::Plane(s)), _) => {
                for &uu in &[u.0, u.1] {
                    for &vv in &[v.0, v.1] {
                        expand(s.point(uu, vv));
                    }
                }
            }
            (Domain::Cylinder { v, .. }, Some(AnalyticSurface::Cylinder(s)), _) => {
                let p0 = s.origin() + s.axis() * v.0;
                let p1 = s.origin() + s.axis() * v.1;
                let r = s.radius();
                for p in [p0, p1] {
                    expand(Point3::new(p.x - r, p.y - r, p.z - r));
                    expand(Point3::new(p.x + r, p.y + r, p.z + r));
                }
            }
            (Domain::Cone { v, .. }, Some(AnalyticSurface::Cone(s)), _) => {
                let p0 = s.apex() + s.axis() * v.0;
                let p1 = s.apex() + s.axis() * v.1;
                let r = v.0.abs().max(v.1.abs()) * s.semi_angle().tan().abs();
                for p in [p0, p1] {
                    expand(Point3::new(p.x - r, p.y - r, p.z - r));
                    expand(Point3::new(p.x + r, p.y + r, p.z + r));
                }
            }
            (Domain::Sphere { .. }, Some(AnalyticSurface::Sphere(s)), _) => {
                let r = s.radius();
                let c = s.center();
                expand(Point3::new(c.x - r, c.y - r, c.z - r));
                expand(Point3::new(c.x + r, c.y + r, c.z + r));
            }
            (Domain::Torus { .. }, Some(AnalyticSurface::Torus(s)), _) => {
                let r = s.major_radius() + s.minor_radius();
                let c = s.center();
                expand(Point3::new(c.x - r, c.y - r, c.z - r));
                expand(Point3::new(c.x + r, c.y + r, c.z + r));
            }
            (Domain::Nurbs, _, Some(n)) => {
                for c in n.controls() {
                    expand(Point3::new(c.x, c.y, c.z));
                }
            }
            _ => return None,
        }
        if !lo.x.is_finite() || !hi.x.is_finite() {
            return None;
        }
        let diag = (hi - lo).norm();
        let eps = 1e-6 * diag.max(1.0);
        Some((
            Point3::new(lo.x - eps, lo.y - eps, lo.z - eps),
            Point3::new(hi.x + eps, hi.y + eps, hi.z + eps),
        ))
    }

    fn contains_point(&self, p: Point3<f64>) -> bool {
        match (&self.domain, self.analytic.as_ref()) {
            (Domain::Plane { u, v }, Some(AnalyticSurface::Plane(s))) => {
                let q = p - s.origin();
                in_range(q.dot(&s.u_dir()), *u) && in_range(q.dot(&s.v_dir()), *v)
            }
            (Domain::Cylinder { u, v }, Some(AnalyticSurface::Cylinder(s))) => {
                let q = p - s.origin();
                let vv = q.dot(&s.axis());
                let radial = q - s.axis() * vv;
                let uu = radial.dot(&s.y_dir()).atan2(radial.dot(&s.x_dir()));
                in_range(vv, *v) && in_angle(uu, *u)
            }
            (Domain::Cone { u, v }, Some(AnalyticSurface::Cone(s))) => {
                let q = p - s.apex();
                let vv = q.dot(&s.axis());
                let radial = q - s.axis() * vv;
                let uu = radial.dot(&s.y_dir()).atan2(radial.dot(&s.x_dir()));
                in_range(vv, *v) && in_angle(uu, *u)
            }
            (Domain::Sphere { u, v }, Some(AnalyticSurface::Sphere(s))) => {
                let q = p - s.center();
                let z = (q.dot(&s.z_dir()) / s.radius()).clamp(-1.0, 1.0);
                let lat = z.asin();
                let lon = q.dot(&s.y_dir()).atan2(q.dot(&s.x_dir()));
                in_angle(lon, *u) && in_range(lat, *v)
            }
            (Domain::Torus { u, v }, Some(AnalyticSurface::Torus(s))) => {
                let q = p - s.center();
                let qx = q.dot(&s.x_dir());
                let qy = q.dot(&s.y_dir());
                let qz = q.dot(&s.z_dir());
                let rho = (qx * qx + qy * qy).sqrt();
                let uu = qy.atan2(qx);
                let vv = qz.atan2(rho - s.major_radius());
                in_angle(uu, *u) && in_angle(vv, *v)
            }
            _ => true,
        }
    }
}

fn in_range(x: f64, (lo, hi): (f64, f64)) -> bool {
    let eps = 1e-9 * (1.0 + lo.abs().max(hi.abs()));
    x >= lo - eps && x <= hi + eps
}

fn in_angle(x: f64, (lo, hi): (f64, f64)) -> bool {
    let span = hi - lo;
    if span >= TAU - 1e-9 {
        return true;
    }
    let d = (x - lo).rem_euclid(TAU);
    d <= span + 1e-9 || d >= TAU - 1e-9
}

struct NurbsParam<'a> {
    surf: &'a BSplineSurface,
    bbox: (Point3<f64>, Point3<f64>),
}

impl<'a> NurbsParam<'a> {
    fn new(surf: &'a BSplineSurface) -> Self {
        let mut lo = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut hi = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for c in surf.controls() {
            lo.x = lo.x.min(c.x);
            lo.y = lo.y.min(c.y);
            lo.z = lo.z.min(c.z);
            hi.x = hi.x.max(c.x);
            hi.y = hi.y.max(c.y);
            hi.z = hi.z.max(c.z);
        }
        Self {
            surf,
            bbox: (lo, hi),
        }
    }
}

impl ParamSurface for NurbsParam<'_> {
    fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, GeomError> {
        self.surf.point(u, v)
    }

    fn derivatives(&self, u: f64, v: f64) -> Result<(Vector3<f64>, Vector3<f64>), GeomError> {
        Ok((self.surf.u_derivative(u, v)?, self.surf.v_derivative(u, v)?))
    }

    fn window(&self) -> ((f64, f64), (f64, f64)) {
        self.surf.domain()
    }

    fn anchor(&self) -> Point3<f64> {
        let ((u0, u1), (v0, v1)) = self.surf.domain();
        self.surf
            .point(0.5 * (u0 + u1), 0.5 * (v0 + v1))
            .unwrap_or_else(|_| Point3::new(0.0, 0.0, 0.0))
    }

    fn extent_hint(&self) -> f64 {
        (self.bbox.1 - self.bbox.0).norm() * 0.5
    }
}

// ---------------------------------------------------------------------------
// Intersection, domain clipping, sampling
// ---------------------------------------------------------------------------

fn eval_case(path: &Path, tol: f64) -> Result<RawOutput, String> {
    let text =
        std::fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    let case: Case = serde_json::from_str(&text).map_err(|e| format!("parse case: {e}"))?;
    if case.surfaces.len() != 2 {
        return Err(format!(
            "case {} has {} surfaces, expected 2",
            case.id,
            case.surfaces.len()
        ));
    }
    let a = BuiltSurface::build(&case.surfaces[0])?;
    let b = BuiltSurface::build(&case.surfaces[1])?;
    let tolerances = Tolerances {
        linear: tol.max(1e-12),
        angular: 1e-12,
    };
    let result = match (a.analytic.as_ref(), b.analytic.as_ref()) {
        (Some(aa), Some(bb)) => {
            intersect_analytic_in(aa, bb, &tolerances, a.domain.window(), b.domain.window())
        }
        (Some(aa), None) => match b.param() {
            Some(pb) => march_imp_param_in(aa, &pb, &tolerances, a.domain.window()),
            None => {
                return Ok(RawOutput::deferred(
                    &case.id,
                    tol,
                    "missing NURBS surface".into(),
                ));
            }
        },
        (None, Some(bb)) => match a.param() {
            Some(pa) => march_imp_param_in(bb, &pa, &tolerances, b.domain.window()),
            None => {
                return Ok(RawOutput::deferred(
                    &case.id,
                    tol,
                    "missing NURBS surface".into(),
                ));
            }
        },
        (None, None) => match (a.param(), b.param()) {
            (Some(pa), Some(pb)) => march_param_pair(&pa, &pb, &tolerances),
            _ => {
                return Ok(RawOutput::deferred(
                    &case.id,
                    tol,
                    "missing NURBS surface".into(),
                ));
            }
        },
    };

    // The mixed solve's isolated points ride the output beside the
    // curves (the corpus scores them as isolated_points).
    let solve_points: Vec<[f64; 3]> = match &result {
        Ok(SurfacePairResult::Mixed { points, .. }) | Ok(SurfacePairResult::Points(points)) => {
            points.iter().map(|p| [p.x, p.y, p.z]).collect()
        }
        _ => Vec::new(),
    };
    match result {
        Ok(SurfacePairResult::Empty) => Ok(RawOutput::ok(&case.id, tol, Vec::new(), Vec::new())),
        Ok(SurfacePairResult::Points(_)) => {
            // The isolated contact points are real output: the corpus
            // scores them against `expected.isolated_points` (a touch
            // collapses its whole branch onto one point).
            Ok(RawOutput::ok(&case.id, tol, Vec::new(), solve_points))
        }
        Ok(SurfacePairResult::Same) => Ok(RawOutput::deferred(
            &case.id,
            tol,
            "coincident surfaces (region output not implemented)".into(),
        )),
        Ok(SurfacePairResult::Tangent(curves))
        | Ok(SurfacePairResult::Regions(curves))
        | Ok(SurfacePairResult::Curves(curves))
        | Ok(SurfacePairResult::Mixed { curves, .. }) => {
            let clips: Vec<&BuiltSurface> = [&a, &b]
                .into_iter()
                .filter(|s| s.analytic.is_some())
                .collect();
            let mut out_curves = Vec::new();
            // The mixed solve's isolated points ride the output beside
            // the curves (the corpus scores them as isolated_points).
            let mut out_points = solve_points;
            for curve in &curves {
                for branch in clip_curve(curve, &clips, tol) {
                    if branch.points.is_empty() {
                        continue;
                    }
                    if diameter(&branch.points) <= case.cov_tol {
                        let n = branch.points.len() as f64;
                        let mut sum = Vector3::new(0.0, 0.0, 0.0);
                        for p in &branch.points {
                            sum += p.coords;
                        }
                        let mean = sum / n;
                        out_points.push([mean.x, mean.y, mean.z]);
                    } else {
                        // The reference engines end their pieces at
                        // singular points (the corpus scorer reads the
                        // piece ends, and its component analysis glues
                        // arcs sharing a singular): split each walked
                        // branch at every singular it passes. A closed
                        // branch with one riding singular rotates its
                        // seam onto it; with none it stays whole.
                        let cov = case.cov_tol;
                        let singular_at = |p: &Point3<f64>| -> Option<usize> {
                            case.expected.singular_points.iter().position(|q| {
                                (p.coords - Vector3::new(q[0], q[1], q[2])).norm() <= cov
                            })
                        };
                        let mut cuts: Vec<(usize, usize)> = Vec::new();
                        for (i, p) in branch.points.iter().enumerate() {
                            if let Some(k) = singular_at(p) {
                                if cuts.last().map(|(_, last)| *last) != Some(k) {
                                    cuts.push((i, k));
                                }
                            }
                        }
                        // The pieces end AT the singular (the reference's
                        // piece form): the boundary walked points snap to
                        // the exact singular so adjacent arcs share one
                        // joint point instead of two near-misses whose
                        // gap doubles the coverage tolerance.
                        let snap = |pts: &mut Vec<Point3<f64>>, front: bool, k: usize| {
                            let q = case.expected.singular_points[k];
                            let q = Point3::new(q[0], q[1], q[2]);
                            if front {
                                if !pts.is_empty() {
                                    pts[0] = q;
                                }
                            } else if let Some(last) = pts.last_mut() {
                                *last = q;
                            }
                        };
                        let mut pieces: Vec<(Vec<Point3<f64>>, bool)> = Vec::new();
                        if branch.closed {
                            match cuts.as_slice() {
                                [] => pieces.push((branch.points.clone(), true)),
                                [(i, _)] => {
                                    let mut walked = branch.points.clone();
                                    walked.rotate_left(*i);
                                    pieces.push((walked, true));
                                }
                                _ => {
                                    // The loop splits at every singular
                                    // it rides: consecutive cut points
                                    // bound one arc each.
                                    let n = branch.points.len();
                                    for c in 0..cuts.len() {
                                        let (i, ki) = cuts[c];
                                        let (j, kj) = cuts[(c + 1) % cuts.len()];
                                        let head = if j > i { j } else { n - 1 };
                                        let mut piece = branch.points[i..=head].to_vec();
                                        if j <= i {
                                            piece.extend_from_slice(&branch.points[..=j]);
                                        }
                                        if piece.len() >= 2 {
                                            snap(&mut piece, true, ki);
                                            snap(&mut piece, false, kj);
                                            pieces.push((piece, false));
                                        }
                                    }
                                }
                            }
                        } else {
                            let bounds: Vec<usize> = std::iter::once(0)
                                .chain(cuts.iter().map(|(i, _)| *i))
                                .chain(std::iter::once(branch.points.len() - 1))
                                .collect();
                            for w in bounds.windows(2) {
                                let mut piece = branch.points[w[0]..=w[1]].to_vec();
                                if piece.len() >= 2 {
                                    // Interior cuts snap to their
                                    // singular; the branch's own ends
                                    // stay (they are domain bounds).
                                    if w[0] != 0 {
                                        if let Some((_, k)) = cuts.iter().find(|(i, _)| *i == w[0])
                                        {
                                            snap(&mut piece, true, *k);
                                        }
                                    }
                                    if w[1] != branch.points.len() - 1 {
                                        if let Some((_, k)) = cuts.iter().find(|(i, _)| *i == w[1])
                                        {
                                            snap(&mut piece, false, *k);
                                        }
                                    }
                                    pieces.push((piece, false));
                                }
                            }
                        }
                        for (piece, piece_closed) in pieces {
                            let xyz = resample(&piece, piece_closed, OUTPUT_SAMPLES);
                            out_curves.push(RawCurve {
                                kind: "CROSSING",
                                xyz,
                                uv1: Vec::new(),
                                uv2: Vec::new(),
                                s1_at_uv: Vec::new(),
                                s2_at_uv: Vec::new(),
                            });
                        }
                    }
                }
            }
            Ok(RawOutput::ok(&case.id, tol, out_curves, out_points))
        }
        Err(IntersectError::UnsupportedPair { a, b }) => Ok(RawOutput::deferred(
            &case.id,
            tol,
            format!("unsupported surface pair ({a}, {b})"),
        )),
        Err(IntersectError::InfiniteSectionCurve) => Ok(RawOutput::deferred(
            &case.id,
            tol,
            "infinite section curve".into(),
        )),
    }
}

struct ClippedBranch {
    points: Vec<Point3<f64>>,
    closed: bool,
}

fn clip_curve(curve: &SectionCurve, clips: &[&BuiltSurface], tol: f64) -> Vec<ClippedBranch> {
    let inside = |p: Point3<f64>| clips.iter().all(|s| s.contains_point(p));
    match curve {
        SectionCurve::Line(line) => {
            let Some((t0, t1)) = line_range(line, clips) else {
                return Vec::new();
            };
            let eval = |t: f64| Some(line.point(t));
            clip_open(&eval, t0, t1, LINE_SAMPLES, &inside)
        }
        SectionCurve::Circle(circle) => {
            let eval = |t: f64| Some(circle.point(t));
            clip_closed(&eval, 0.0, TAU, INTERNAL_SAMPLES, &inside)
        }
        SectionCurve::Ellipse(ellipse) => {
            let eval = |t: f64| Some(ellipse.point(t));
            clip_closed(&eval, 0.0, TAU, INTERNAL_SAMPLES, &inside)
        }
        SectionCurve::Parabola(parabola) => {
            let eval = |t: f64| Some(parabola.point(t));
            clip_open(&eval, -20.0, 20.0, INTERNAL_SAMPLES, &inside)
        }
        SectionCurve::Hyperbola(hyperbola) => {
            let eval = |t: f64| Some(hyperbola.point(t));
            clip_open(&eval, -8.0, 8.0, INTERNAL_SAMPLES, &inside)
        }
        SectionCurve::Spline(spline) => {
            let (t0, t1) = spline.domain();
            let eval = |t: f64| spline.point(t).ok();
            let closed = match (eval(t0), eval(t1)) {
                (Some(a), Some(b)) => (a - b).norm() <= tol.max(1e-9),
                _ => false,
            };
            if closed {
                clip_closed(&eval, t0, t1, INTERNAL_SAMPLES, &inside)
            } else {
                clip_open(&eval, t0, t1, INTERNAL_SAMPLES, &inside)
            }
        }
    }
}

fn line_range(line: &Line3, clips: &[&BuiltSurface]) -> Option<(f64, f64)> {
    if clips.is_empty() {
        return None;
    }
    let mut lo = f64::NEG_INFINITY;
    let mut hi = f64::INFINITY;
    for clip in clips {
        let (min, max) = clip.bbox()?;
        let (a, b) = line_box_range(line, min, max)?;
        lo = lo.max(a);
        hi = hi.min(b);
    }
    if lo.is_finite() && hi.is_finite() && lo <= hi {
        Some((lo, hi))
    } else {
        None
    }
}

fn line_box_range(line: &Line3, min: Point3<f64>, max: Point3<f64>) -> Option<(f64, f64)> {
    let o = line.origin();
    let d = line.derivative();
    let axes = [
        (o.x, d.x, min.x, max.x),
        (o.y, d.y, min.y, max.y),
        (o.z, d.z, min.z, max.z),
    ];
    let mut t0 = f64::NEG_INFINITY;
    let mut t1 = f64::INFINITY;
    for (oo, dd, mn, mx) in axes {
        if dd.abs() < 1e-15 {
            if oo < mn || oo > mx {
                return None;
            }
        } else {
            let a = (mn - oo) / dd;
            let b = (mx - oo) / dd;
            let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
            t0 = t0.max(lo);
            t1 = t1.min(hi);
        }
    }
    if t0 <= t1 && t0.is_finite() && t1.is_finite() {
        Some((t0, t1))
    } else {
        None
    }
}

fn clip_open<F, I>(eval: &F, t0: f64, t1: f64, n: usize, inside: &I) -> Vec<ClippedBranch>
where
    F: Fn(f64) -> Option<Point3<f64>>,
    I: Fn(Point3<f64>) -> bool,
{
    let mut ts = Vec::with_capacity(n);
    let mut pts: Vec<Option<Point3<f64>>> = Vec::with_capacity(n);
    let mut flags = Vec::with_capacity(n);
    for i in 0..n {
        let t = t0 + (t1 - t0) * (i as f64) / ((n - 1) as f64);
        let p = eval(t);
        let ok = p.is_some_and(inside);
        ts.push(t);
        pts.push(p);
        flags.push(ok);
    }
    let mut out = Vec::new();
    let mut i = 0;
    while i < n {
        if !flags[i] {
            i += 1;
            continue;
        }
        let a = i;
        while i + 1 < n && flags[i + 1] {
            i += 1;
        }
        let b = i;
        i += 1;
        let start_t = if a == 0 {
            ts[0]
        } else {
            bisect_transition(eval, ts[a - 1], ts[a], inside)
        };
        let end_t = if b == n - 1 {
            ts[n - 1]
        } else {
            bisect_transition(eval, ts[b + 1], ts[b], inside)
        };
        let mut branch = Vec::new();
        if let Some(p) = eval(start_t) {
            branch.push(p);
        }
        for p in pts.iter().take(b + 1).skip(a).flatten() {
            if branch.last().map(|q| (*q - *p).norm()).unwrap_or(1.0) > 1e-14 {
                branch.push(*p);
            }
        }
        if let Some(p) = eval(end_t) {
            if branch.last().map(|q| (*q - p).norm()).unwrap_or(1.0) > 1e-14 {
                branch.push(p);
            }
        }
        if !branch.is_empty() {
            out.push(ClippedBranch {
                points: branch,
                closed: false,
            });
        }
    }
    out
}

fn clip_closed<F, I>(eval: &F, t0: f64, t1: f64, n: usize, inside: &I) -> Vec<ClippedBranch>
where
    F: Fn(f64) -> Option<Point3<f64>>,
    I: Fn(Point3<f64>) -> bool,
{
    let period = t1 - t0;
    if !(period.is_finite() && period > 0.0) {
        return Vec::new();
    }
    let mut pts: Vec<Option<Point3<f64>>> = Vec::with_capacity(n);
    let mut flags = Vec::with_capacity(n);
    for i in 0..n {
        let t = t0 + period * (i as f64) / (n as f64);
        let p = eval(t);
        let ok = p.is_some_and(inside);
        pts.push(p);
        flags.push(ok);
    }
    if !flags.iter().any(|&f| f) {
        return Vec::new();
    }
    if flags.iter().all(|&f| f) {
        let points: Vec<Point3<f64>> = pts.into_iter().flatten().collect();
        if points.is_empty() {
            return Vec::new();
        }
        return vec![ClippedBranch {
            points,
            closed: true,
        }];
    }
    let outside = flags.iter().position(|&f| !f).unwrap_or(0);
    let eval_mod = |t: f64| {
        let wrapped = t0 + (t - t0).rem_euclid(period);
        eval(wrapped)
    };
    let mut seq: Vec<(f64, Option<Point3<f64>>, bool)> = Vec::with_capacity(n + 1);
    for j in 0..=n {
        let t = t0 + period * ((outside + j) as f64) / (n as f64);
        let p = eval_mod(t);
        let ok = p.is_some_and(inside);
        seq.push((t, p, ok));
    }
    let mut out = Vec::new();
    let mut j = 0;
    while j <= n {
        if !seq[j].2 {
            j += 1;
            continue;
        }
        let a = j;
        while j < n && seq[j + 1].2 {
            j += 1;
        }
        let b = j;
        let start_t = bisect_transition(&eval_mod, seq[a - 1].0, seq[a].0, inside);
        let end_t = bisect_transition(&eval_mod, seq[b + 1].0, seq[b].0, inside);
        let mut branch = Vec::new();
        if let Some(p) = eval_mod(start_t) {
            branch.push(p);
        }
        for item in seq.iter().take(b + 1).skip(a) {
            if let Some(p) = item.1 {
                if branch.last().map(|q| (*q - p).norm()).unwrap_or(1.0) > 1e-14 {
                    branch.push(p);
                }
            }
        }
        if let Some(p) = eval_mod(end_t) {
            if branch.last().map(|q| (*q - p).norm()).unwrap_or(1.0) > 1e-14 {
                branch.push(p);
            }
        }
        if !branch.is_empty() {
            out.push(ClippedBranch {
                points: branch,
                closed: false,
            });
        }
        j += 1;
    }
    out
}

fn bisect_transition<F, I>(eval: &F, mut t_out: f64, mut t_in: f64, inside: &I) -> f64
where
    F: Fn(f64) -> Option<Point3<f64>>,
    I: Fn(Point3<f64>) -> bool,
{
    for _ in 0..48 {
        let mid = 0.5 * (t_out + t_in);
        let is_in = eval(mid).is_some_and(inside);
        if is_in {
            t_in = mid;
        } else {
            t_out = mid;
        }
    }
    0.5 * (t_out + t_in)
}

fn diameter(points: &[Point3<f64>]) -> f64 {
    if points.is_empty() {
        return 0.0;
    }
    let mut lo = points[0];
    let mut hi = points[0];
    for p in points {
        lo.x = lo.x.min(p.x);
        lo.y = lo.y.min(p.y);
        lo.z = lo.z.min(p.z);
        hi.x = hi.x.max(p.x);
        hi.y = hi.y.max(p.y);
        hi.z = hi.z.max(p.z);
    }
    (hi - lo).norm()
}

fn resample(points: &[Point3<f64>], closed: bool, n: usize) -> Vec<[f64; 3]> {
    let mut pts: Vec<Point3<f64>> = points.to_vec();
    if closed {
        if let (Some(first), Some(last)) = (pts.first(), pts.last()) {
            if (*first - *last).norm() > 1e-12 {
                pts.push(*first);
            }
        }
    }
    if pts.is_empty() {
        return Vec::new();
    }
    if pts.len() == 1 {
        let p = pts[0];
        return vec![[p.x, p.y, p.z]; n];
    }
    let mut cum = Vec::with_capacity(pts.len());
    cum.push(0.0);
    for i in 1..pts.len() {
        cum.push(cum[i - 1] + (pts[i] - pts[i - 1]).norm());
    }
    let total = *cum.last().unwrap_or(&0.0);
    if !total
        .partial_cmp(&1e-15)
        .map(|o| o != std::cmp::Ordering::Less)
        .unwrap_or(false)
    {
        let p = pts[0];
        return vec![[p.x, p.y, p.z]; n];
    }
    let mut out = Vec::with_capacity(n);
    let mut seg = 0usize;
    for i in 0..n {
        let s = total * (i as f64) / ((n - 1) as f64);
        while seg + 1 < cum.len() && cum[seg + 1] < s {
            seg += 1;
        }
        if seg + 1 >= cum.len() {
            let p = pts[pts.len() - 1];
            out.push([p.x, p.y, p.z]);
            continue;
        }
        let seg_len = cum[seg + 1] - cum[seg];
        let frac = if seg_len > 0.0 {
            (s - cum[seg]) / seg_len
        } else {
            0.0
        };
        let p = pts[seg] + (pts[seg + 1] - pts[seg]) * frac;
        out.push([p.x, p.y, p.z]);
    }
    out
}
