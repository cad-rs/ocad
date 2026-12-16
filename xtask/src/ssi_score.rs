//! SSI corpus scorer: grades runner output against the corpus ground truth.
//! The scoring rules are rewritten in behavior from the corpus scorer; no
//! corpus code is executed. UV accuracy is not graded in v1 (the runner
//! writes no UV samples).
//!
//! Invocation:
//!   cargo xtask ssi-corpus score [--corpus-dir DIR] [--raw DIR]
//!                                [--tol T] [--filter GLOB] [--report FILE]

use std::cmp::Ordering;
use std::collections::{BTreeMap, HashMap};
use std::io::Write as _;
use std::path::{Path, PathBuf};

use nalgebra::{Point3, Vector3};
use serde::{Deserialize, Serialize};

const DEFAULT_DIR: &str = "temp/corpus/ssi";
const DEFAULT_RUN_DIR: &str = "temp/corpus/ssi-runs";
const DEFAULT_TOL: f64 = 1e-6;
const SM_SUCCESS: i64 = 1000;
const PARAM_SEED_GRID: usize = 41;
const PARAM_RANK: usize = 12;
const PARAM_STRIDE: usize = 64;

pub fn run(args: &[String]) -> Result<(), String> {
    let mut corpus_dir = repo_root().join(DEFAULT_DIR);
    let mut tol = DEFAULT_TOL;
    let mut raw_dir: Option<PathBuf> = None;
    let mut report: Option<PathBuf> = None;
    let mut filter: Option<String> = None;
    let mut progress = false;
    let mut jobs = 4usize;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--jobs" => {
                i += 1;
                jobs = args
                    .get(i)
                    .and_then(|v| v.parse().ok())
                    .filter(|v| *v > 0)
                    .ok_or("--jobs needs a positive number")?;
            }
            "--corpus-dir" => {
                i += 1;
                corpus_dir =
                    PathBuf::from(args.get(i).cloned().ok_or("--corpus-dir needs a value")?);
            }
            "--tol" => {
                i += 1;
                tol = args
                    .get(i)
                    .ok_or("--tol needs a value")?
                    .parse()
                    .map_err(|_| "--tol needs a number")?;
            }
            "--raw" => {
                i += 1;
                raw_dir = Some(PathBuf::from(
                    args.get(i).cloned().ok_or("--raw needs a value")?,
                ));
            }
            "--report" => {
                i += 1;
                report = Some(PathBuf::from(
                    args.get(i).cloned().ok_or("--report needs a value")?,
                ));
            }
            "--filter" => {
                i += 1;
                filter = Some(args.get(i).cloned().ok_or("--filter needs a value")?);
            }
            "--progress" => progress = true,
            other => return Err(format!("unknown argument {other}")),
        }
        i += 1;
    }
    let raw_dir =
        raw_dir.unwrap_or_else(|| repo_root().join(DEFAULT_RUN_DIR).join(format!("{tol:e}")));
    let report = report.unwrap_or_else(|| raw_dir.join("report.json"));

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
    if let Some(filter) = &filter {
        files.retain(|(id, _)| glob_match(filter, id));
    }

    // The worker pool: scoring one case is pure (case + raw -> Score),
    // so the files distribute over threads and the report order is
    // restored by the final sort (the reference scorer's
    // multiprocessing pool shape).
    let queue: std::sync::Mutex<std::collections::VecDeque<(String, PathBuf)>> =
        std::sync::Mutex::new(files.into_iter().collect());
    let collected: std::sync::Mutex<Vec<CaseScore>> = std::sync::Mutex::new(Vec::new());
    std::thread::scope(|scope| {
        for _ in 0..jobs {
            scope.spawn(|| {
                loop {
                    let next = queue.lock().ok().and_then(|mut q| q.pop_front());
                    let Some((id, path)) = next else {
                        break;
                    };
                    let raw_path = raw_dir.join(format!("{id}.json"));
                    let score = score_file(&path, &raw_path, tol);
                    if progress {
                        let mut line = std::io::stderr().lock();
                        let _ = writeln!(line, "scored {}", score.id);
                    }
                    if collected.lock().map(|mut all| all.push(score)).is_err() {
                        break;
                    }
                }
            });
        }
    });
    let mut scores = collected.into_inner().unwrap_or_default();
    scores.sort_by(|a, b| a.id.cmp(&b.id));
    for score in &scores {
        println!(
            "{}\t{}\t{}",
            score.id,
            score.verdict,
            score.flags.join("; ")
        );
    }
    let _ = std::io::stdout().flush();

    let mut summary: BTreeMap<String, usize> = BTreeMap::new();
    let mut by_pair: BTreeMap<String, BTreeMap<String, usize>> = BTreeMap::new();
    for score in &scores {
        *summary.entry(score.verdict.clone()).or_default() += 1;
        *by_pair
            .entry(score.pair.clone())
            .or_default()
            .entry(score.verdict.clone())
            .or_default() += 1;
    }
    println!(
        "SSI-CORPUS ocad: {}",
        summary
            .iter()
            .map(|(verdict, count)| format!("{verdict}={count}"))
            .collect::<Vec<_>>()
            .join(" ")
    );
    for (pair, counts) in &by_pair {
        println!(
            "  {pair}: {}",
            counts
                .iter()
                .map(|(verdict, count)| format!("{verdict}={count}"))
                .collect::<Vec<_>>()
                .join(" ")
        );
    }

    let report_struct = Report {
        summary,
        by_pair,
        cases: scores,
    };
    if let Some(parent) = report.parent() {
        std::fs::create_dir_all(parent)
            .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
    }
    let text = serde_json::to_string_pretty(&report_struct)
        .map_err(|e| format!("cannot serialize report: {e}"))?;
    std::fs::write(&report, text).map_err(|e| format!("cannot write {}: {e}", report.display()))?;
    Ok(())
}

fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap_or_else(|| Path::new("."))
        .to_path_buf()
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
// Case / runner output schema
// ---------------------------------------------------------------------------

fn default_cov_tol() -> f64 {
    1e-3
}

#[derive(Deserialize)]
struct ScoreCase {
    id: String,
    #[serde(default)]
    class: String,
    #[serde(default = "default_cov_tol")]
    cov_tol: f64,
    ill_cond: Option<f64>,
    #[serde(default)]
    surfaces: Vec<SurfaceMeta>,
    #[serde(default)]
    truth: Vec<TruthSpec>,
    #[serde(default)]
    expected: Expected,
}

#[derive(Deserialize)]
struct SurfaceMeta {
    #[serde(rename = "type")]
    kind: String,
}

#[derive(Deserialize, Default)]
struct Expected {
    #[serde(default)]
    branches: Vec<ExpectedBranch>,
    #[serde(default)]
    isolated_points: Vec<[f64; 3]>,
    #[serde(default)]
    singular_points: Vec<[f64; 3]>,
    #[serde(default)]
    coincident_regions: Vec<CoincidentRegion>,
}

#[derive(Deserialize)]
struct ExpectedBranch {
    #[allow(dead_code)]
    closed: bool,
    #[allow(dead_code)]
    kind: String,
    points: Vec<[f64; 3]>,
}

#[derive(Deserialize)]
struct CoincidentRegion {
    boundary: Vec<[f64; 3]>,
}

#[derive(Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
enum TruthSpec {
    Plane {
        point: [f64; 3],
        normal: [f64; 3],
    },
    Sphere {
        center: [f64; 3],
        radius: f64,
    },
    Cylinder {
        point: [f64; 3],
        axis: [f64; 3],
        radius: f64,
    },
    Cone {
        point: [f64; 3],
        axis: [f64; 3],
        half_angle_deg: f64,
    },
    Torus {
        point: [f64; 3],
        axis: [f64; 3],
        #[serde(rename = "R")]
        major_radius: f64,
        #[serde(rename = "r")]
        minor_radius: f64,
    },
    Heightfield {
        coeffs: Vec<Vec<f64>>,
        #[serde(default)]
        axes: Option<[usize; 3]>,
    },
    Param {
        hom: Vec<Vec<Vec<f64>>>,
        domain: [f64; 4],
    },
    Ellipsoid {
        center: [f64; 3],
        axes: Vec<[f64; 3]>,
        abc: Vec<f64>,
    },
    #[serde(other)]
    Unsupported,
}

#[derive(Deserialize)]
struct RawOut {
    status: i64,
    status_name: Option<String>,
    #[serde(default)]
    detail: Option<String>,
    #[serde(default)]
    curves: Vec<RawCurve>,
    #[serde(default)]
    points: Vec<[f64; 3]>,
}

#[derive(Deserialize)]
struct RawCurve {
    #[serde(rename = "type", default)]
    kind: String,
    #[serde(default)]
    xyz: Vec<Option<[f64; 3]>>,
}

#[derive(Serialize)]
struct Report {
    summary: BTreeMap<String, usize>,
    by_pair: BTreeMap<String, BTreeMap<String, usize>>,
    cases: Vec<CaseScore>,
}

#[derive(Serialize)]
struct CaseScore {
    id: String,
    class: String,
    pair: String,
    verdict: String,
    flags: Vec<String>,
    max_dist_3d: f64,
    max_dist_uv: f64,
    n_curves: usize,
    n_out_points: usize,
    expected_topology: Vec<String>,
    output_topology: Vec<String>,
    status_name: String,
}

// ---------------------------------------------------------------------------
// Truth surface evaluators
// ---------------------------------------------------------------------------

fn pt(a: [f64; 3]) -> Point3<f64> {
    Point3::new(a[0], a[1], a[2])
}

fn vec3(a: [f64; 3]) -> Vector3<f64> {
    Vector3::new(a[0], a[1], a[2])
}

fn unit(v: Vector3<f64>) -> Vector3<f64> {
    let n = v.norm();
    if n > 0.0 { v / n } else { v }
}

struct Mat2 {
    rows: usize,
    cols: usize,
    data: Vec<f64>,
}

impl Mat2 {
    fn from_rows(rows: &[Vec<f64>]) -> Option<Self> {
        let r = rows.len();
        let c = rows.first().map(|row| row.len()).unwrap_or(0);
        if r == 0 || c == 0 || rows.iter().any(|row| row.len() != c) {
            return None;
        }
        let mut data = Vec::with_capacity(r * c);
        for row in rows {
            data.extend_from_slice(row);
        }
        Some(Self {
            rows: r,
            cols: c,
            data,
        })
    }

    fn eval_derivs(&self, u: f64, v: f64) -> (f64, f64, f64) {
        let mut up = vec![1.0; self.rows];
        for i in 1..self.rows {
            up[i] = up[i - 1] * u;
        }
        let mut vp = vec![1.0; self.cols];
        for j in 1..self.cols {
            vp[j] = vp[j - 1] * v;
        }
        let (mut f, mut du, mut dv) = (0.0, 0.0, 0.0);
        for i in 0..self.rows {
            for j in 0..self.cols {
                let c = self.data[i * self.cols + j];
                if c == 0.0 {
                    continue;
                }
                f += c * up[i] * vp[j];
                if i > 0 {
                    du += c * (i as f64) * up[i - 1] * vp[j];
                }
                if j > 0 {
                    dv += c * (j as f64) * up[i] * vp[j - 1];
                }
            }
        }
        (f, du, dv)
    }
}

struct ParamTruth {
    h: [Mat2; 4],
    domain: [f64; 4],
    grid: Vec<Point3<f64>>,
    us: Vec<f64>,
    vs: Vec<f64>,
}

impl ParamTruth {
    fn new(rows: &[Vec<Vec<f64>>], domain: [f64; 4]) -> Option<Self> {
        if rows.len() != 4 {
            return None;
        }
        let h0 = Mat2::from_rows(&rows[0])?;
        let h1 = Mat2::from_rows(&rows[1])?;
        let h2 = Mat2::from_rows(&rows[2])?;
        let h3 = Mat2::from_rows(&rows[3])?;
        let mut us = Vec::with_capacity(PARAM_SEED_GRID);
        let mut vs = Vec::with_capacity(PARAM_SEED_GRID);
        for i in 0..PARAM_SEED_GRID {
            let t = i as f64 / (PARAM_SEED_GRID - 1) as f64;
            us.push(domain[0] + (domain[1] - domain[0]) * t);
            vs.push(domain[2] + (domain[3] - domain[2]) * t);
        }
        let mut truth = Self {
            h: [h0, h1, h2, h3],
            domain,
            grid: Vec::new(),
            us,
            vs,
        };
        let mut grid = Vec::with_capacity(PARAM_SEED_GRID * PARAM_SEED_GRID);
        for &u in &truth.us {
            for &v in &truth.vs {
                grid.push(truth.eval(u, v));
            }
        }
        truth.grid = grid;
        Some(truth)
    }

    fn eval(&self, u: f64, v: f64) -> Point3<f64> {
        let h: Vec<f64> = self.h.iter().map(|m| m.eval_derivs(u, v).0).collect();
        if h[3] == 0.0 || !h.iter().all(|x| x.is_finite()) {
            return Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        }
        Point3::new(h[0] / h[3], h[1] / h[3], h[2] / h[3])
    }

    fn derivs(&self, u: f64, v: f64) -> (Point3<f64>, Vector3<f64>, Vector3<f64>) {
        let d: Vec<(f64, f64, f64)> = self.h.iter().map(|m| m.eval_derivs(u, v)).collect();
        let hw = d[3].0;
        if hw == 0.0 {
            return (
                Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
                Vector3::new(0.0, 0.0, 0.0),
                Vector3::new(0.0, 0.0, 0.0),
            );
        }
        let s = Point3::new(d[0].0 / hw, d[1].0 / hw, d[2].0 / hw);
        let su = Vector3::new(
            (d[0].1 - s.x * d[3].1) / hw,
            (d[1].1 - s.y * d[3].1) / hw,
            (d[2].1 - s.z * d[3].1) / hw,
        );
        let sv = Vector3::new(
            (d[0].2 - s.x * d[3].2) / hw,
            (d[1].2 - s.y * d[3].2) / hw,
            (d[2].2 - s.z * d[3].2) / hw,
        );
        (s, su, sv)
    }

    fn distance(&self, q: Point3<f64>) -> f64 {
        let mut seeds: Vec<(f64, usize)> = self
            .grid
            .iter()
            .enumerate()
            .map(|(i, g)| ((*g - q).norm_squared(), i))
            .collect();
        seeds.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(Ordering::Equal));
        let mut out = f64::INFINITY;
        for &(_, idx) in seeds.iter().take(PARAM_RANK) {
            let iu = idx / PARAM_SEED_GRID;
            let iv = idx % PARAM_SEED_GRID;
            let mut u = self.us[iu];
            let mut v = self.vs[iv];
            for _ in 0..40 {
                let (s, su, sv) = self.derivs(u, v);
                let r = s - q;
                let a11 = su.dot(&su);
                let a12 = su.dot(&sv);
                let a22 = sv.dot(&sv);
                let b1 = -su.dot(&r);
                let b2 = -sv.dot(&r);
                let det = a11 * a22 - a12 * a12;
                if det.abs() < 1e-300 {
                    break;
                }
                let du = (a22 * b1 - a12 * b2) / det;
                let dv = (a11 * b2 - a12 * b1) / det;
                u = (u + du).clamp(self.domain[0], self.domain[1]);
                v = (v + dv).clamp(self.domain[2], self.domain[3]);
            }
            let d = (self.eval(u, v) - q).norm();
            let d = if d.is_finite() { d } else { f64::INFINITY };
            if d < out {
                out = d;
            }
            if out <= 1e-12 {
                break;
            }
        }
        out
    }
}

enum TruthEval {
    Plane {
        point: Point3<f64>,
        normal: Vector3<f64>,
    },
    Sphere {
        center: Point3<f64>,
        radius: f64,
    },
    Cylinder {
        point: Point3<f64>,
        axis: Vector3<f64>,
        radius: f64,
    },
    Cone {
        point: Point3<f64>,
        axis: Vector3<f64>,
        half_angle: f64,
    },
    Torus {
        point: Point3<f64>,
        axis: Vector3<f64>,
        major_radius: f64,
        minor_radius: f64,
    },
    Heightfield {
        coeffs: Vec<Vec<f64>>,
        axes: [usize; 3],
    },
    Ellipsoid {
        center: Point3<f64>,
        axes: [Vector3<f64>; 3],
        abc: [f64; 3],
    },
    Param(ParamTruth),
    Unsupported,
}

fn eval_truth_spec(spec: &TruthSpec) -> TruthEval {
    match spec {
        TruthSpec::Plane { point, normal } => TruthEval::Plane {
            point: pt(*point),
            normal: unit(vec3(*normal)),
        },
        TruthSpec::Sphere { center, radius } => TruthEval::Sphere {
            center: pt(*center),
            radius: *radius,
        },
        TruthSpec::Cylinder {
            point,
            axis,
            radius,
        } => TruthEval::Cylinder {
            point: pt(*point),
            axis: unit(vec3(*axis)),
            radius: *radius,
        },
        TruthSpec::Cone {
            point,
            axis,
            half_angle_deg,
        } => TruthEval::Cone {
            point: pt(*point),
            axis: unit(vec3(*axis)),
            half_angle: half_angle_deg.to_radians(),
        },
        TruthSpec::Torus {
            point,
            axis,
            major_radius,
            minor_radius,
        } => TruthEval::Torus {
            point: pt(*point),
            axis: unit(vec3(*axis)),
            major_radius: *major_radius,
            minor_radius: *minor_radius,
        },
        TruthSpec::Heightfield { coeffs, axes } => TruthEval::Heightfield {
            coeffs: coeffs.clone(),
            axes: axes.unwrap_or([0, 1, 2]),
        },
        TruthSpec::Param { hom, domain } => match ParamTruth::new(hom, *domain) {
            Some(truth) => TruthEval::Param(truth),
            None => TruthEval::Unsupported,
        },
        TruthSpec::Ellipsoid { center, axes, abc } => {
            if axes.len() != 3 || abc.len() != 3 {
                return TruthEval::Unsupported;
            }
            TruthEval::Ellipsoid {
                center: pt(*center),
                axes: [vec3(axes[0]), vec3(axes[1]), vec3(axes[2])],
                abc: [abc[0], abc[1], abc[2]],
            }
        }
        TruthSpec::Unsupported => TruthEval::Unsupported,
    }
}

fn truth_distance(truth: &TruthEval, p: Point3<f64>) -> f64 {
    match truth {
        TruthEval::Plane { point, normal } => ((p - *point).dot(normal)).abs(),
        TruthEval::Sphere { center, radius } => ((p - *center).norm() - *radius).abs(),
        TruthEval::Cylinder {
            point,
            axis,
            radius,
        } => {
            let q = p - *point;
            let h = q.dot(axis);
            let rho = (q - *axis * h).norm();
            (rho - *radius).abs()
        }
        TruthEval::Cone {
            point,
            axis,
            half_angle,
        } => {
            let q = p - *point;
            let h = q.dot(axis);
            let rho = (q - *axis * h).norm();
            (rho * half_angle.cos() - h * half_angle.sin()).abs()
        }
        TruthEval::Torus {
            point,
            axis,
            major_radius,
            minor_radius,
        } => {
            let q = p - *point;
            let h = q.dot(axis);
            let rho = (q - *axis * h).norm();
            ((rho - *major_radius).hypot(h) - *minor_radius).abs()
        }
        TruthEval::Heightfield { coeffs, axes } => {
            let x = p[axes[0]];
            let y = p[axes[1]];
            let z = p[axes[2]];
            let (mut h, mut hx, mut hy) = (0.0, 0.0, 0.0);
            for (i, row) in coeffs.iter().enumerate() {
                for (j, &c) in row.iter().enumerate() {
                    if c == 0.0 {
                        continue;
                    }
                    let xp = if i == 0 { 1.0 } else { x.powi(i as i32) };
                    let yp = if j == 0 { 1.0 } else { y.powi(j as i32) };
                    h += c * xp * yp;
                    if i > 0 {
                        hx += c * (i as f64) * x.powi((i - 1) as i32) * yp;
                    }
                    if j > 0 {
                        hy += c * (j as f64) * xp * y.powi((j - 1) as i32);
                    }
                }
            }
            let denom = (1.0 + hx * hx + hy * hy).sqrt();
            if denom > 0.0 {
                (z - h).abs() / denom
            } else {
                (z - h).abs()
            }
        }
        TruthEval::Ellipsoid { center, axes, abc } => {
            let q = p - *center;
            let mut l = [0.0; 3];
            for k in 0..3 {
                l[k] = q.dot(&axes[k]) / abc[k];
            }
            let e = l.iter().map(|x| x * x).sum::<f64>() - 1.0;
            let mut grad = Vector3::new(0.0, 0.0, 0.0);
            for k in 0..3 {
                grad += axes[k] * (2.0 * l[k] / abc[k]);
            }
            let gn = grad.norm();
            if gn > 0.0 {
                e.abs() / gn
            } else {
                f64::INFINITY
            }
        }
        TruthEval::Param(truth) => truth.distance(p),
        TruthEval::Unsupported => f64::INFINITY,
    }
}

// ---------------------------------------------------------------------------
// Polylines, distances, topology
// ---------------------------------------------------------------------------

fn diameter(points: &[Point3<f64>]) -> f64 {
    if points.is_empty() {
        return 0.0;
    }
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for p in points {
        let a = [p.x, p.y, p.z];
        for k in 0..3 {
            min[k] = min[k].min(a[k]);
            max[k] = max[k].max(a[k]);
        }
    }
    (0..3).map(|k| max[k] - min[k]).fold(0.0, f64::max)
}

fn max_segment(points: &[Point3<f64>]) -> f64 {
    if points.len() < 2 {
        return 0.0;
    }
    let mut max = 0.0f64;
    for i in 1..points.len() {
        max = max.max((points[i] - points[i - 1]).norm());
    }
    max
}

fn bbox(points: &[Point3<f64>]) -> Option<(Point3<f64>, Point3<f64>)> {
    if points.is_empty() {
        return None;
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
    Some((lo, hi))
}

fn bbox_distance(a: (Point3<f64>, Point3<f64>), b: (Point3<f64>, Point3<f64>)) -> f64 {
    let mut sum = 0.0;
    for k in 0..3 {
        let (alo, ahi, blo, bhi) = match k {
            0 => (a.0.x, a.1.x, b.0.x, b.1.x),
            1 => (a.0.y, a.1.y, b.0.y, b.1.y),
            _ => (a.0.z, a.1.z, b.0.z, b.1.z),
        };
        let gap = if ahi < blo {
            blo - ahi
        } else if bhi < alo {
            alo - bhi
        } else {
            0.0
        };
        sum += gap * gap;
    }
    sum.sqrt()
}

struct PolySet {
    empty: bool,
    a: Vec<Point3<f64>>,
    b: Vec<Point3<f64>>,
    cell: f64,
    table: HashMap<(i64, i64, i64), Vec<usize>>,
    coarse: Vec<Point3<f64>>,
}

impl PolySet {
    fn new(polylines: &[Vec<Point3<f64>>], points: &[Point3<f64>], cell: Option<f64>) -> Self {
        let mut a = Vec::new();
        let mut b = Vec::new();
        for line in polylines {
            if line.is_empty() {
                continue;
            }
            if line.len() == 1 {
                a.push(line[0]);
                b.push(line[0]);
            } else {
                for i in 0..line.len() - 1 {
                    a.push(line[i]);
                    b.push(line[i + 1]);
                }
            }
        }
        for p in points {
            a.push(*p);
            b.push(*p);
        }
        if a.is_empty() {
            return Self {
                empty: true,
                a,
                b,
                cell: 1.0,
                table: HashMap::new(),
                coarse: Vec::new(),
            };
        }
        let lens: Vec<f64> = (0..a.len()).map(|i| (b[i] - a[i]).norm()).collect();
        let mut sorted = lens.clone();
        sorted.sort_by(|x, y| x.partial_cmp(y).unwrap_or(Ordering::Equal));
        let p95_idx = ((sorted.len() as f64 * 0.95).floor() as usize).min(sorted.len() - 1);
        let p95 = sorted[p95_idx];
        let max_len = *sorted.last().unwrap_or(&0.0);
        let mut cell = cell.unwrap_or_else(|| (p95 * 2.0).max(1e-300));
        if max_len > 0.0 {
            cell = cell.max(max_len / 50.0);
        }
        cell = cell.max(1e-300);
        let mut table: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
        for i in 0..a.len() {
            let n = ((lens[i] / cell).ceil() as usize).max(1) * 2;
            for t in 0..=n {
                let f = t as f64 / n as f64;
                let p = a[i] + (b[i] - a[i]) * f;
                let key = (
                    (p.x / cell).floor() as i64,
                    (p.y / cell).floor() as i64,
                    (p.z / cell).floor() as i64,
                );
                table.entry(key).or_default().push(i);
            }
        }
        for values in table.values_mut() {
            values.sort_unstable();
            values.dedup();
        }
        let step = (a.len() / 4000).max(1);
        let mut coarse = Vec::new();
        for i in (0..a.len()).step_by(step) {
            coarse.push(a[i]);
        }
        Self {
            empty: false,
            a,
            b,
            cell,
            table,
            coarse,
        }
    }

    fn seg_dist(&self, q: Point3<f64>, idx: usize) -> f64 {
        let a = self.a[idx];
        let b = self.b[idx];
        let d = b - a;
        let dd = d.dot(&d);
        let t = if dd > 0.0 {
            ((q - a).dot(&d) / dd).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let c = a + d * t;
        (q - c).norm()
    }

    fn query(&self, q: Point3<f64>) -> f64 {
        if self.empty {
            return f64::INFINITY;
        }
        let key = (
            (q.x / self.cell).floor() as i64,
            (q.y / self.cell).floor() as i64,
            (q.z / self.cell).floor() as i64,
        );
        let mut cand = Vec::new();
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(list) = self.table.get(&(
                        key.0.saturating_add(dx),
                        key.1.saturating_add(dy),
                        key.2.saturating_add(dz),
                    )) {
                        cand.extend_from_slice(list);
                    }
                }
            }
        }
        let mut best = f64::INFINITY;
        if !cand.is_empty() {
            cand.sort_unstable();
            cand.dedup();
            for idx in cand {
                let d = self.seg_dist(q, idx);
                if d < best {
                    best = d;
                }
            }
        }
        if best > self.cell {
            let mut coarse_best = f64::INFINITY;
            for p in &self.coarse {
                let d = (q - *p).norm();
                if d < coarse_best {
                    coarse_best = d;
                }
            }
            if coarse_best < best {
                best = coarse_best;
            }
        }
        best
    }
}

fn seg_seg(p1: Point3<f64>, q1: Point3<f64>, p2: Point3<f64>, q2: Point3<f64>) -> f64 {
    let d1 = q1 - p1;
    let d2 = q2 - p2;
    let r = p1 - p2;
    let a = d1.dot(&d1);
    let e = d2.dot(&d2);
    let f = d2.dot(&r);
    let (s, t) = if a <= 1e-300 && e <= 1e-300 {
        return r.norm();
    } else if a <= 1e-300 {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = d1.dot(&r);
        if e <= 1e-300 {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = d1.dot(&d2);
            let den = a * e - b * b;
            let mut s = if den > 1e-300 {
                ((b * f - c * e) / den).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };
    ((p1 + d1 * s) - (p2 + d2 * t)).norm()
}

fn polylines_within(a: &[Point3<f64>], b: &[Point3<f64>], set_b: &PolySet, tol: f64) -> bool {
    if a.is_empty() || b.is_empty() {
        return false;
    }
    if let (Some(ba), Some(bb)) = (bbox(a), bbox(b)) {
        if bbox_distance(ba, bb) > tol {
            return false;
        }
    }
    let mut dv = Vec::with_capacity(a.len());
    for p in a {
        let d = set_b.query(*p);
        if d <= tol {
            return true;
        }
        dv.push(d);
    }
    let min_d = dv.iter().cloned().fold(f64::INFINITY, f64::min);
    let max_seg_a = max_segment(a);
    let max_seg_b = max_segment(b);
    if min_d > tol + max_seg_a.max(max_seg_b) {
        return false;
    }
    for (i, &d) in dv.iter().enumerate() {
        if d > tol + max_seg_a + max_seg_b {
            continue;
        }
        for ia in [i.saturating_sub(1), i] {
            if ia + 1 >= a.len() {
                continue;
            }
            let mut jb = 0usize;
            let mut best = f64::INFINITY;
            for (k, bp) in b.iter().enumerate() {
                let dd = (*bp - a[ia]).norm();
                if dd < best {
                    best = dd;
                    jb = k;
                }
            }
            let lo = jb.saturating_sub(3);
            let hi = (b.len() - 1).min(jb + 3);
            for j in lo..hi {
                if seg_seg(a[ia], a[ia + 1], b[j], b[j + 1]) <= tol {
                    return true;
                }
            }
        }
    }
    false
}

fn curve_sets(curves: &[Vec<Point3<f64>>]) -> Vec<PolySet> {
    curves
        .iter()
        .map(|c| PolySet::new(std::slice::from_ref(c), &[], None))
        .collect()
}

fn components(
    curves: &[Vec<Point3<f64>>],
    sets: &[PolySet],
    points: &[Point3<f64>],
    join_tol: f64,
) -> Vec<Vec<(bool, usize)>> {
    let n = curves.len() + points.len();
    let mut parent: Vec<usize> = (0..n).collect();
    fn find(parent: &mut [usize], mut x: usize) -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    }
    fn union(parent: &mut [usize], a: usize, b: usize) {
        let ra = find(parent, a);
        let rb = find(parent, b);
        if ra != rb {
            parent[ra] = rb;
        }
    }
    let bboxes: Vec<_> = curves.iter().map(|c| bbox(c)).collect();
    for i in 0..curves.len() {
        for j in i + 1..curves.len() {
            if let (Some(bi), Some(bj)) = (bboxes[i], bboxes[j]) {
                if bbox_distance(bi, bj) > join_tol {
                    continue;
                }
            }
            if polylines_within(&curves[i], &curves[j], &sets[j], join_tol) {
                union(&mut parent, i, j);
            }
        }
        for (k, p) in points.iter().enumerate() {
            if sets[i].query(*p) <= join_tol {
                union(&mut parent, i, curves.len() + k);
            }
        }
    }
    for i in 0..points.len() {
        for j in i + 1..points.len() {
            if (points[i] - points[j]).norm() <= join_tol {
                union(&mut parent, curves.len() + i, curves.len() + j);
            }
        }
    }
    let mut groups: HashMap<usize, Vec<(bool, usize)>> = HashMap::new();
    for i in 0..curves.len() {
        let r = find(&mut parent, i);
        groups.entry(r).or_default().push((true, i));
    }
    for k in 0..points.len() {
        let r = find(&mut parent, curves.len() + k);
        groups.entry(r).or_default().push((false, k));
    }
    groups.into_values().collect()
}

fn free_ends(curves: &[Vec<Point3<f64>>], sets: &[PolySet], join_tol: f64) -> Vec<usize> {
    let mut res = Vec::with_capacity(curves.len());
    for (i, curve) in curves.iter().enumerate() {
        if curve.is_empty() {
            res.push(0);
            continue;
        }
        if (curve[0] - curve[curve.len() - 1]).norm() <= join_tol
            && diameter(curve) > 2.0 * join_tol
        {
            res.push(0);
            continue;
        }
        let mut s = vec![0.0; curve.len()];
        for k in 1..curve.len() {
            s[k] = s[k - 1] + (curve[k] - curve[k - 1]).norm();
        }
        let mut n = 0usize;
        for (end, si) in [(curve[0], 0.0), (curve[curve.len() - 1], s[s.len() - 1])] {
            let mut glued = false;
            for (k, set) in sets.iter().enumerate() {
                if k != i && set.query(end) <= join_tol {
                    glued = true;
                    break;
                }
            }
            if !glued {
                let mut min_far = f64::INFINITY;
                for k in 0..curve.len() {
                    if (s[k] - si).abs() > 3.0 * join_tol {
                        let d = (curve[k] - end).norm();
                        if d < min_far {
                            min_far = d;
                        }
                    }
                }
                if min_far <= join_tol {
                    glued = true;
                }
            }
            if !glued {
                n += 1;
            }
        }
        res.push(n);
    }
    res
}

fn signature(
    curves: &[Vec<Point3<f64>>],
    sets: &[PolySet],
    points: &[Point3<f64>],
    join_tol: f64,
) -> Vec<String> {
    let comps = components(curves, sets, points, join_tol);
    let fe = free_ends(curves, sets, join_tol);
    let mut sig = Vec::new();
    for comp in comps {
        let cs: Vec<usize> = comp
            .iter()
            .filter(|(is_curve, _)| *is_curve)
            .map(|(_, i)| *i)
            .collect();
        if cs.is_empty() {
            sig.push("point".to_string());
        } else {
            let sum: usize = cs.iter().map(|&k| fe[k]).sum();
            sig.push(format!("curve(free_ends={sum})"));
        }
    }
    sig.sort();
    sig
}

fn mean_point(points: &[Point3<f64>]) -> Point3<f64> {
    let mut sum = Vector3::new(0.0, 0.0, 0.0);
    for p in points {
        sum += p.coords;
    }
    let mean = sum / points.len() as f64;
    Point3::new(mean.x, mean.y, mean.z)
}

fn max_dist_to_truth(
    truth: &TruthEval,
    curves: &[Vec<Point3<f64>>],
    points: &[Point3<f64>],
    stride: usize,
) -> f64 {
    let mut maxd = 0.0f64;
    let stride = stride.max(1);
    for curve in curves {
        let mut i = 0usize;
        while i < curve.len() {
            let d = truth_distance(truth, curve[i]);
            if d.is_nan() {
                return f64::INFINITY;
            }
            if d > maxd {
                maxd = d;
            }
            i += stride;
        }
        if let Some(last) = curve.last() {
            let d = truth_distance(truth, *last);
            if d.is_nan() {
                return f64::INFINITY;
            }
            if d > maxd {
                maxd = d;
            }
        }
    }
    for p in points {
        let d = truth_distance(truth, *p);
        if d.is_nan() {
            return f64::INFINITY;
        }
        if d > maxd {
            maxd = d;
        }
    }
    maxd
}

// ---------------------------------------------------------------------------
// Scoring one case
// ---------------------------------------------------------------------------

fn score_file(case_path: &Path, raw_path: &Path, tol: f64) -> CaseScore {
    let case: ScoreCase = match std::fs::read_to_string(case_path)
        .map_err(|e| format!("read case: {e}"))
        .and_then(|text| {
            serde_json::from_str::<ScoreCase>(&text).map_err(|e| format!("parse case: {e}"))
        }) {
        Ok(case) => case,
        Err(e) => {
            return CaseScore {
                id: case_path
                    .file_stem()
                    .and_then(|s| s.to_str())
                    .unwrap_or("?")
                    .to_string(),
                class: String::new(),
                pair: "?".into(),
                verdict: "ERROR".into(),
                flags: vec![e],
                max_dist_3d: 0.0,
                max_dist_uv: 0.0,
                n_curves: 0,
                n_out_points: 0,
                expected_topology: Vec::new(),
                output_topology: Vec::new(),
                status_name: "ERROR".into(),
            };
        }
    };
    let pair = case
        .surfaces
        .iter()
        .map(|s| s.kind.as_str())
        .collect::<Vec<_>>()
        .join(" x ");
    let raw = match std::fs::read_to_string(raw_path)
        .map_err(|e| format!("read raw: {e}"))
        .and_then(|text| {
            serde_json::from_str::<RawOut>(&text).map_err(|e| format!("parse raw: {e}"))
        }) {
        Ok(raw) => raw,
        Err(e) => {
            return CaseScore {
                id: case.id.clone(),
                class: case.class.clone(),
                pair,
                verdict: "CRASH".into(),
                flags: vec![e],
                max_dist_3d: 0.0,
                max_dist_uv: 0.0,
                n_curves: 0,
                n_out_points: 0,
                expected_topology: Vec::new(),
                output_topology: Vec::new(),
                status_name: "CRASH".into(),
            };
        }
    };
    let status_name = raw
        .status_name
        .clone()
        .unwrap_or_else(|| format!("status {}", raw.status));
    if status_name == "CRASH" {
        let mut flags = Vec::new();
        if let Some(detail) = &raw.detail {
            flags.push(detail.clone());
        }
        return CaseScore {
            id: case.id.clone(),
            class: case.class.clone(),
            pair,
            verdict: "CRASH".into(),
            flags,
            max_dist_3d: 0.0,
            max_dist_uv: 0.0,
            n_curves: raw.curves.len(),
            n_out_points: raw.points.len(),
            expected_topology: Vec::new(),
            output_topology: Vec::new(),
            status_name,
        };
    }
    if status_name == "DEFERRED" {
        let mut flags = Vec::new();
        if let Some(detail) = &raw.detail {
            flags.push(detail.clone());
        }
        return CaseScore {
            id: case.id.clone(),
            class: case.class.clone(),
            pair,
            verdict: "DEFERRED".into(),
            flags,
            max_dist_3d: 0.0,
            max_dist_uv: 0.0,
            n_curves: raw.curves.len(),
            n_out_points: raw.points.len(),
            expected_topology: Vec::new(),
            output_topology: Vec::new(),
            status_name,
        };
    }

    let cov_tol = case.cov_tol;
    let acc_tol = Some(10.0 * tol);
    let mut cov_eff = cov_tol;
    if let Some(ill) = case.ill_cond {
        if let Some(acc) = acc_tol {
            cov_eff = cov_tol.max((2.0 * acc * ill).min(0.5));
        }
    }
    let join_tol = cov_tol;

    let truths: Vec<TruthEval> = case.truth.iter().map(eval_truth_spec).collect();

    let mut out_curves: Vec<Vec<Point3<f64>>> = Vec::new();
    let mut out_points: Vec<Point3<f64>> = Vec::new();
    let mut nonfinite = 0usize;
    for curve in &raw.curves {
        let mut pts = Vec::new();
        for item in &curve.xyz {
            match item {
                Some(p) => {
                    let q = pt(*p);
                    if q.x.is_finite() && q.y.is_finite() && q.z.is_finite() {
                        pts.push(q);
                    } else {
                        nonfinite += 1;
                    }
                }
                None => nonfinite += 1,
            }
        }
        if pts.is_empty() {
            continue;
        }
        if curve.kind == "TOUCHING" || diameter(&pts) <= cov_tol {
            out_points.push(mean_point(&pts));
        } else {
            out_curves.push(pts);
        }
    }
    for p in &raw.points {
        out_points.push(pt(*p));
    }

    let truth_polys: Vec<Vec<Point3<f64>>> = case
        .expected
        .branches
        .iter()
        .map(|b| b.points.iter().map(|p| pt(*p)).collect())
        .chain(
            case.expected
                .coincident_regions
                .iter()
                .map(|r| r.boundary.iter().map(|p| pt(*p)).collect()),
        )
        .collect();
    let truth_pts: Vec<Point3<f64>> = case
        .expected
        .isolated_points
        .iter()
        .map(|p| pt(*p))
        .collect();
    let expected_any = !truth_polys.is_empty() || !truth_pts.is_empty();

    let ok_status = raw.status == SM_SUCCESS;
    let mut flags: Vec<String> = Vec::new();
    if !ok_status {
        if !expected_any && raw.curves.is_empty() && out_points.is_empty() {
            flags.push(format!(
                "status {status_name} with empty output (expected empty)"
            ));
        } else {
            flags.push(format!("ERROR status {status_name}"));
        }
    }
    if nonfinite > 0 {
        flags.push(format!("{nonfinite} non-finite output sample(s)"));
    }

    let out_set = PolySet::new(&out_curves, &out_points, None);
    let mut missed = Vec::new();
    for (k, poly) in truth_polys.iter().enumerate() {
        let stride = (poly.len() / 1000).max(1);
        let mut max_d = 0.0f64;
        let mut covered = 0usize;
        let mut total = 0usize;
        for p in poly.iter().step_by(stride) {
            let d = out_set.query(*p);
            if d.is_finite() && d > max_d {
                max_d = d;
            }
            if d <= cov_eff {
                covered += 1;
            }
            total += 1;
        }
        if max_d > cov_eff {
            let kind = if k >= case.expected.branches.len() {
                "region boundary".to_string()
            } else {
                format!("branch {k}")
            };
            missed.push(format!(
                "{kind} covered {:.0}% (max gap {:.2e})",
                100.0 * covered as f64 / total.max(1) as f64,
                max_d
            ));
        }
    }
    for (k, p) in truth_pts.iter().enumerate() {
        let d = out_set.query(*p);
        if d > cov_eff {
            missed.push(format!(
                "isolated point {k} not found (nearest output {:.2e})",
                d
            ));
        }
    }

    let truth_set = PolySet::new(&truth_polys, &truth_pts, None);
    let mut spurious = Vec::new();
    for (k, poly) in out_curves.iter().enumerate() {
        let stride = (poly.len() / 1000).max(1);
        let mut max_d = 0.0f64;
        for p in poly.iter().step_by(stride) {
            let d = truth_set.query(*p);
            if d.is_finite() && d > max_d {
                max_d = d;
            }
        }
        if max_d > cov_eff {
            spurious.push(format!(
                "output curve {k} off the true intersection by up to {:.2e}",
                max_d
            ));
        }
    }
    for (k, p) in out_points.iter().enumerate() {
        let d = truth_set.query(*p);
        if d > cov_eff {
            spurious.push(format!(
                "output point {k} off the true intersection by {:.2e}",
                d
            ));
        }
    }

    let out_sets = curve_sets(&out_curves);
    let truth_sets = curve_sets(&truth_polys);
    let sig_exp = signature(&truth_polys, &truth_sets, &truth_pts, join_tol);
    let sig_out = signature(&out_curves, &out_sets, &out_points, join_tol);
    let mut topo = Vec::new();
    for i in 0..out_curves.len() {
        for j in i + 1..out_curves.len() {
            if let (Some(bi), Some(bj)) = (bbox(&out_curves[i]), bbox(&out_curves[j])) {
                if bbox_distance(bi, bj) > join_tol {
                    continue;
                }
            }
            let ci = &out_curves[i];
            let cj = &out_curves[j];
            let si = (ci.len() / 500).max(1);
            let sj = (cj.len() / 500).max(1);
            let mut ci_cnt = 0usize;
            let mut ci_hit = 0usize;
            for p in ci.iter().step_by(si) {
                ci_cnt += 1;
                if out_sets[j].query(*p) <= join_tol {
                    ci_hit += 1;
                }
            }
            let mut cj_cnt = 0usize;
            let mut cj_hit = 0usize;
            for p in cj.iter().step_by(sj) {
                cj_cnt += 1;
                if out_sets[i].query(*p) <= join_tol {
                    cj_hit += 1;
                }
            }
            let fi = if ci_cnt > 0 {
                ci_hit as f64 / ci_cnt as f64
            } else {
                0.0
            };
            let fj = if cj_cnt > 0 {
                cj_hit as f64 / cj_cnt as f64
            } else {
                0.0
            };
            if fi.max(fj) > 0.2 {
                topo.push(format!(
                    "output curves {i} and {j} overlap ({:.0}% of one lies on the other)",
                    100.0 * fi.max(fj)
                ));
            }
        }
    }
    if sig_exp != sig_out {
        topo.push(format!("topology {:?}, expected {:?}", sig_out, sig_exp));
    }
    for (k, s) in case.expected.singular_points.iter().enumerate() {
        let sp = pt(*s);
        let mut best = f64::INFINITY;
        for curve in &out_curves {
            if let Some(first) = curve.first() {
                best = best.min((*first - sp).norm());
            }
            if let Some(last) = curve.last() {
                best = best.min((*last - sp).norm());
            }
        }
        for p in &out_points {
            best = best.min((*p - sp).norm());
        }
        if best > cov_eff {
            topo.push(format!(
                "singular point {k} not identified (no curve end/point within {:.1e}; nearest {:.2e})",
                cov_eff, best
            ));
        }
    }

    let mut acc3d = 0.0f64;
    for truth in &truths {
        let stride = if matches!(truth, TruthEval::Param(_)) {
            PARAM_STRIDE
        } else {
            1
        };
        let d = max_dist_to_truth(truth, &out_curves, &out_points, stride);
        if d > acc3d {
            acc3d = d;
        }
    }
    let mut inacc = Vec::new();
    if let Some(acc) = acc_tol {
        if acc3d > acc {
            inacc.push(format!(
                "3D output up to {:.2e} from a surface (acc_tol {:.0e})",
                acc3d, acc
            ));
        }
    }

    flags.extend(missed.iter().cloned());
    flags.extend(spurious.iter().cloned());
    flags.extend(topo.iter().cloned());
    flags.extend(inacc.iter().cloned());

    let verdict = if (!ok_status && expected_any)
        || (!ok_status && (!raw.curves.is_empty() || !out_points.is_empty()))
    {
        "ERROR"
    } else if !missed.is_empty() {
        "INCOMPLETE"
    } else if !spurious.is_empty() || !topo.is_empty() {
        "WRONG TOPOLOGY"
    } else if !inacc.is_empty() {
        "INACCURATE"
    } else {
        "PASS"
    };

    CaseScore {
        id: case.id,
        class: case.class,
        pair,
        verdict: verdict.to_string(),
        flags,
        max_dist_3d: acc3d,
        max_dist_uv: 0.0,
        n_curves: raw.curves.len(),
        n_out_points: out_points.len(),
        expected_topology: sig_exp,
        output_topology: sig_out,
        status_name,
    }
}
