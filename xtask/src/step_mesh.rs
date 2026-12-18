//! STEP corpus mesh scoring: tessellate imported bodies at the
//! step-conformance tolerances and score generated/freeform parts against
//! their exact truth and shop/NIST parts against reference meshes built at
//! 0.001 mm.
//!
//! Invocation:
//!   cargo xtask step-corpus mesh [--dir DIR] [--out FILE] [--filter TEXT]
//!                                [--tolerance MM] [--tolerances a,b,c]
//!                                [--write-meshes DIR] [--nist]
//!                                [--reference-tolerance MM] [--ref-dir DIR]
//!                                [--occt-root DIR] [--refresh-reference]
//!                                [--no-reference]

use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Instant;

use nalgebra::{Point3, Vector3};
use ocad_math::Tolerances;
use ocad_step::{Driver, GeometryMapper, MappedFile};
use ocad_tess::{BodyMesh, TessellationParams, tessellate_body};
use rayon::prelude::*;
use serde::Deserialize;

use crate::corpus_common::{repo_root, take_value};
use crate::mesh_bin::write_mesh_bin;
use crate::mesh_metrics::{point_segment_distance2, triangle_centroid};
use crate::step_corpus::{CorpusSource, corpus_parts};
use crate::step_freeform::Freeform;
use crate::step_ref_mesh::load_or_build;

const DEFAULT_TOLS: [f64; 4] = [0.0125, 0.05, 0.1, 0.5];

struct Options {
    dir: PathBuf,
    out: Option<PathBuf>,
    filter: Option<String>,
    tolerances: Vec<f64>,
    write_meshes: Option<PathBuf>,
    nist: bool,
    reference_tolerance: f64,
    ref_dir: Option<PathBuf>,
    occt_root: Option<PathBuf>,
    refresh_reference: bool,
    skip_reference: bool,
}

fn default_dir() -> PathBuf {
    repo_root().join("temp/corpus/step")
}

fn parse_positive(value: &str, what: &str) -> Result<f64, String> {
    let parsed = value
        .parse::<f64>()
        .map_err(|_| format!("bad {what} {value}"))?;
    if !parsed.is_finite() || parsed <= 0.0 {
        return Err(format!("bad {what} {value}"));
    }
    Ok(parsed)
}

fn parse_args(args: &[String]) -> Result<Options, String> {
    let mut opts = Options {
        dir: default_dir(),
        out: None,
        filter: None,
        tolerances: DEFAULT_TOLS.to_vec(),
        write_meshes: None,
        nist: false,
        reference_tolerance: 0.001,
        ref_dir: None,
        occt_root: None,
        refresh_reference: false,
        skip_reference: false,
    };
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => opts.dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--out" => opts.out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            "--filter" => opts.filter = Some(take_value(args, &mut i, "--filter")?),
            "--write-meshes" => {
                opts.write_meshes = Some(PathBuf::from(take_value(args, &mut i, "--write-meshes")?))
            }
            "--tolerance" => {
                let value = take_value(args, &mut i, "--tolerance")?;
                opts.tolerances = vec![parse_positive(&value, "tolerance")?];
            }
            "--tolerances" => {
                let value = take_value(args, &mut i, "--tolerances")?;
                let mut list = Vec::new();
                for item in value.split(',') {
                    list.push(parse_positive(item.trim(), "tolerance")?);
                }
                if list.is_empty() {
                    return Err("empty tolerance list".into());
                }
                opts.tolerances = list;
            }
            "--nist" => opts.nist = true,
            "--reference-tolerance" => {
                let value = take_value(args, &mut i, "--reference-tolerance")?;
                opts.reference_tolerance = parse_positive(&value, "reference tolerance")?;
            }
            "--ref-dir" => {
                opts.ref_dir = Some(PathBuf::from(take_value(args, &mut i, "--ref-dir")?))
            }
            "--occt-root" => {
                opts.occt_root = Some(PathBuf::from(take_value(args, &mut i, "--occt-root")?))
            }
            "--refresh-reference" => opts.refresh_reference = true,
            "--no-reference" => opts.skip_reference = true,
            other => return Err(format!("unknown mesh argument {other}")),
        }
        i += 1;
    }
    Ok(opts)
}

pub fn run(args: &[String]) -> Result<(), String> {
    let opts = parse_args(args)?;
    let out_path = opts.out.clone().unwrap_or_else(|| {
        opts.dir.join("report").join(if opts.nist {
            "mesh_nist.tsv"
        } else {
            "mesh.tsv"
        })
    });
    let ref_dir = opts
        .ref_dir
        .clone()
        .unwrap_or_else(|| opts.dir.join("report").join("ref_mesh"));
    let parts = corpus_parts(
        &opts.dir,
        &if opts.nist {
            CorpusSource::Nist
        } else {
            CorpusSource::Repo
        },
    )?;
    let mut rows: Vec<Row> = Vec::new();
    let mut scored = 0usize;
    let mut passed = 0usize;
    let mut failed = 0usize;
    let mut no_truth = 0usize;
    let mut reference_errors = 0usize;
    let mut no_brep = 0usize;
    for part in &parts {
        if let Some(filter) = &opts.filter {
            if !part.rel.contains(filter.as_str()) {
                continue;
            }
        }
        let read_start = Instant::now();
        let loaded = load_file(&part.path);
        let (file, bodies, read_time) = match loaded {
            Ok(file) => {
                let world = file.instantiated_bodies(&Tolerances::spike());
                let read_time = read_start.elapsed().as_secs_f64();
                match world {
                    Ok(bodies) => (Some(file), Ok(bodies), read_time),
                    Err(e) => (Some(file), Err(format!("build: {e}")), read_time),
                }
            }
            Err(e) => (
                None,
                Err(format!("read: {e}")),
                read_start.elapsed().as_secs_f64(),
            ),
        };
        let file_faces = file.as_ref().map_or(0, |f| f.faces.len());
        let facts = match std::fs::read_to_string(&part.path) {
            Ok(text) => crate::step_check::facts(&text),
            Err(e) => Err(format!("cannot read file text: {e}")),
        };
        let (facts, facts_error) = match facts {
            Ok(f) => (Some(f), None),
            Err(e) => (None, Some(e)),
        };
        let file_faces = facts.as_ref().map_or(file_faces, |f| f.faces as usize);
        let truth = match part.truth.as_ref() {
            Some(path) => {
                let truth = read_truth(path)?;
                if truth.solids.is_empty() && truth.prisms.is_empty() && truth.freeform.is_none() {
                    None
                } else {
                    Some(truth)
                }
            }
            None => None,
        };
        let has_geometry = match &bodies {
            Ok(world) => !world.is_empty(),
            Err(_) => false,
        };
        let want_reference = truth.is_none()
            && matches!(part.kind.as_str(), "shop" | "nist")
            && !opts.skip_reference
            && has_geometry;
        let mut ref_error: Option<String> = None;
        let ref_mesh = if want_reference {
            eprintln!("  reference mesh: {}", part.rel);
            match load_or_build(
                &part.path,
                &ref_dir,
                opts.occt_root.as_deref(),
                opts.reference_tolerance,
                opts.refresh_reference,
            ) {
                Ok(mesh) => Some(mesh),
                Err(e) => {
                    ref_error = Some(e);
                    None
                }
            }
        } else {
            None
        };
        let ref_bvh = ref_mesh
            .as_ref()
            .map(|m| Bvh::build(&m.vertices, &m.triangles));
        let ref_points = ref_mesh.as_ref().map(|m| m.points());
        let freeform = truth.as_ref().and_then(|t| t.freeform.as_ref());
        let freeform_bvh = freeform.map(|f| {
            let (vertices, triangles) = f.mesh();
            Bvh::build(vertices, triangles)
        });
        let freeform_samples = freeform.map(|f| {
            let mut samples = Vec::new();
            f.samples(&mut samples);
            samples
        });
        for &tol in &opts.tolerances {
            let mesh_start = Instant::now();
            let mut row = Row {
                part: part.rel.clone(),
                kind: part.kind.clone(),
                tolerance: tol,
                faces_file: file_faces,
                read_time,
                ..Row::default()
            };
            match &bodies {
                Err(e) => {
                    row.status = "build_error".into();
                    row.detail = e.clone();
                    row.time_s = mesh_start.elapsed().as_secs_f64();
                    no_truth += usize::from(truth.is_none());
                    rows.push(row);
                    continue;
                }
                Ok(world) => {
                    let params = TessellationParams::new(tol, 0.5);
                    let combined = tessellate_bodies(world, &params);
                    row.time_s = mesh_start.elapsed().as_secs_f64();
                    row.faces_mesh = combined.face_counts.len();
                    row.empty_faces = combined.face_counts.iter().filter(|&&c| c == 0).count();
                    row.triangles = combined.triangles.len();
                    row.vertices = combined.vertices.len();
                    row.face_errors = combined.errors.len();
                    if !combined.errors.is_empty() {
                        row.detail = combined.errors.join("; ");
                    }
                    let file_check = facts.as_ref().map(|facts| {
                        let kernel = crate::step_check::KernelMesh {
                            vertices: combined
                                .vertices
                                .iter()
                                .map(|v| Point3::new(v[0], v[1], v[2]))
                                .collect(),
                            indices: combined
                                .triangles
                                .iter()
                                .flat_map(|t| t.iter().map(|&i| i as usize))
                                .collect(),
                            face_triangles: combined
                                .face_counts
                                .iter()
                                .map(|&c| c as usize)
                                .collect(),
                        };
                        crate::step_check::check(facts, &kernel, tol)
                    });
                    row.file_check = match &file_check {
                        Some(Ok(crate::step_check::FileCheck::Passed)) => "pass".to_string(),
                        Some(Ok(crate::step_check::FileCheck::Skipped(why))) => {
                            format!("skip: {why}")
                        }
                        Some(Err(problem)) => format!("fail: {problem}"),
                        None => format!("n/a: {}", facts_error.as_deref().unwrap_or("no facts")),
                    };
                    if let Some(Err(problem)) = &file_check {
                        if !row.detail.is_empty() {
                            row.detail.push_str("; ");
                        }
                        row.detail.push_str(&format!("file check: {problem}"));
                    }
                    if let Some(err) = &facts_error {
                        if !row.detail.is_empty() {
                            row.detail.push_str("; ");
                        }
                        row.detail.push_str(&format!("facts: {err}"));
                    }
                    if row.faces_file == 0 && row.faces_mesh == 0 && combined.errors.is_empty() {
                        row.status = "no_brep".into();
                        no_brep += 1;
                        rows.push(row);
                        continue;
                    }
                    if let Some(root) = &opts.write_meshes {
                        write_step_bin(root, tol, &part.rel, &combined)?;
                    }
                    let checks = combined.errors.is_empty()
                        && row.empty_faces == 0
                        && row.faces_mesh >= row.faces_file
                        && matches!(
                            &file_check,
                            Some(Ok(crate::step_check::FileCheck::Passed
                                | crate::step_check::FileCheck::Skipped(_)))
                        );
                    let mut score = None;
                    let mut reference_faces = 0usize;
                    if let Some(truth) = &truth {
                        score = Some(score_truth(
                            truth,
                            &combined,
                            tol,
                            freeform_bvh.as_ref(),
                            freeform_samples.as_deref(),
                        ));
                    } else if let (Some(rbvh), Some(points), Some(reference)) =
                        (ref_bvh.as_ref(), ref_points.as_deref(), ref_mesh.as_ref())
                    {
                        reference_faces = reference.face_counts.len();
                        score = Some(score_reference(rbvh, points, &combined));
                    }
                    if let Some(score) = score {
                        let att = score.attribution;
                        let (m2s, s2m) = (score.mesh_to_surface, score.surface_to_mesh);
                        let ok = if truth.is_some() {
                            apply_score(&mut row, score, tol, checks)
                        } else {
                            let file_faces = row.faces_file;
                            apply_score_reference(
                                &mut row,
                                score,
                                tol,
                                checks,
                                reference_faces,
                                file_faces,
                            )
                        };
                        if !ok {
                            // Fail-row diagnostics: attribute the worst
                            // samples to faces. Triangle samples map
                            // directly; vertex samples (shared across faces
                            // by the pool) take any incident triangle's
                            // face. The label names the body and its own
                            // face id, because a file with free-root bodies
                            // prepends faces that shift the merged index.
                            if let Some(att) = att {
                                let mut tri_face = Vec::with_capacity(combined.triangles.len());
                                for (f, &c) in combined.face_counts.iter().enumerate() {
                                    tri_face.extend(std::iter::repeat_n(f as u32, c as usize));
                                }
                                let nv = combined.vertices.len();
                                let mut vtx_tri = vec![usize::MAX; nv];
                                for (ti, tri) in combined.triangles.iter().enumerate() {
                                    for &v in tri {
                                        if vtx_tri[v as usize] == usize::MAX {
                                            vtx_tri[v as usize] = ti;
                                        }
                                    }
                                }
                                let face_of = |ti: usize| -> String {
                                    if ti == usize::MAX || ti >= tri_face.len() {
                                        "unknown".to_string()
                                    } else {
                                        match combined.face_labels.get(tri_face[ti] as usize) {
                                            Some(&(body, face)) => {
                                                format!("body {body} face {face}")
                                            }
                                            None => tri_face[ti].to_string(),
                                        }
                                    }
                                };
                                let fwd_face = if att.fwd_sample < nv {
                                    face_of(vtx_tri[att.fwd_sample])
                                } else {
                                    face_of(att.fwd_sample - nv)
                                };
                                let rev_face = face_of(att.rev_tri);
                                if !row.detail.is_empty() {
                                    row.detail.push_str("; ");
                                }
                                row.detail.push_str(&format!(
                                    "worst m2s sample on {fwd_face} at ({:.2},{:.2},{:.2}) (d {m2s:.4}); worst s2m point at ({:.2},{:.2},{:.2}) nearest our {rev_face} (d {s2m:.4})",
                                    att.fwd_point[0],
                                    att.fwd_point[1],
                                    att.fwd_point[2],
                                    att.rev_point[0],
                                    att.rev_point[1],
                                    att.rev_point[2]
                                ));
                            }
                        }
                        scored += 1;
                        if ok {
                            passed += 1;
                        } else {
                            failed += 1;
                        }
                    } else if let Some(err) = &ref_error {
                        row.status = "reference_error".into();
                        row.detail = err.clone();
                        reference_errors += 1;
                    } else {
                        row.status = "no_truth".into();
                        no_truth += 1;
                    }
                }
            }
            rows.push(row);
        }
    }
    if let Some(parent) = out_path.parent() {
        fs::create_dir_all(parent)
            .map_err(|e| format!("cannot create {}: {e}", parent.display()))?;
    }
    write_report(&out_path, &rows)?;
    let tolerances = opts
        .tolerances
        .iter()
        .map(|t| t.to_string())
        .collect::<Vec<_>>()
        .join(",");
    let reference_note = if reference_errors > 0 {
        format!(" reference_errors={reference_errors}")
    } else {
        String::new()
    };
    println!(
        "step-corpus mesh: parts={} rows={} scored={} passed={} failed={} no_truth={} no_brep={no_brep}{reference_note} tolerances={tolerances}",
        parts.len(),
        rows.len(),
        scored,
        passed,
        failed,
        no_truth
    );
    for row in &rows {
        if row.status == "fail" {
            println!(
                "  {} @ {}: mesh->surface {:.4} surface->mesh {:.4} faces {}/{} empty={} errors={} detail={}",
                row.part,
                row.tolerance,
                row.max_mesh_surface,
                row.max_surface_mesh,
                row.faces_mesh,
                row.faces_file,
                row.empty_faces,
                row.face_errors,
                row.detail
            );
        } else if row.status == "build_error" || row.status == "reference_error" {
            println!("  {} @ {}: {}", row.part, row.tolerance, row.detail);
        } else if row.status == "no_brep" {
            println!(
                "  {} @ {}: no B-rep geometry to mesh",
                row.part, row.tolerance
            );
        }
    }
    println!("wrote {}", out_path.display());
    Ok(())
}

fn load_file(path: &Path) -> Result<MappedFile, String> {
    let bytes = fs::read(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    let mut driver = Driver::new();
    let mut mapper = GeometryMapper::new();
    for chunk in bytes.chunks(64 * 1024) {
        driver
            .feed(chunk, &mut mapper)
            .map_err(|e| format!("parse: {e}"))?;
    }
    driver
        .finish(&mut mapper)
        .map_err(|e| format!("parse: {e}"))?;
    mapper.finalize().map_err(|e| format!("map: {e}"))
}

#[derive(Default)]
struct Combined {
    vertices: Vec<[f64; 3]>,
    triangles: Vec<[u32; 3]>,
    face_counts: Vec<u64>,
    /// `(body index, face id)` of each entry in `face_counts`.
    face_labels: Vec<(usize, u32)>,
    errors: Vec<String>,
}

fn tessellate_bodies(bodies: &[ocad_brep::Body], params: &TessellationParams) -> Combined {
    let mut out = Combined::default();
    for (bi, body) in bodies.iter().enumerate() {
        match tessellate_body(body, params) {
            Ok(mesh) => merge_body_mesh(&mut out, &mesh, bi),
            Err(e) => out.errors.push(format!("body {bi}: {e}")),
        }
    }
    out
}

fn merge_body_mesh(out: &mut Combined, mesh: &BodyMesh, bi: usize) {
    let mut map: Vec<Option<u32>> = vec![None; mesh.vertices.len()];
    for face in &mesh.faces {
        let mut count = 0u64;
        if face.start + face.count > mesh.triangles.len() {
            out.errors
                .push(format!("body {bi}: face range out of bounds"));
            continue;
        }
        for tri in &mesh.triangles[face.start..face.start + face.count] {
            let mut remapped = [0u32; 3];
            for slot in 0..3 {
                let old = tri[slot];
                let Some(pos) = mesh.vertices.get(old as usize) else {
                    out.errors
                        .push(format!("body {bi}: triangle index out of bounds"));
                    continue;
                };
                let new_id = match map[old as usize] {
                    Some(id) => id,
                    None => {
                        let id = out.vertices.len() as u32;
                        out.vertices.push(*pos);
                        map[old as usize] = Some(id);
                        id
                    }
                };
                remapped[slot] = new_id;
            }
            out.triangles.push(remapped);
            count += 1;
        }
        out.face_counts.push(count);
        out.face_labels.push((bi, face.face.0));
    }
    for err in &mesh.errors {
        out.errors
            .push(format!("body {bi} face {}: {}", err.face.0, err.reason));
    }
}

#[derive(Default)]
struct Row {
    part: String,
    kind: String,
    tolerance: f64,
    faces_file: usize,
    faces_mesh: usize,
    empty_faces: usize,
    vertices: usize,
    triangles: usize,
    face_errors: usize,
    file_check: String,
    max_mesh_surface: f64,
    max_surface_mesh: f64,
    pass: Option<bool>,
    status: String,
    time_s: f64,
    read_time: f64,
    detail: String,
}

fn write_report(path: &Path, rows: &[Row]) -> Result<(), String> {
    let mut out = String::from(
        "part\tkind\ttolerance_mm\tfaces_file\tfaces_mesh\tempty_faces\tvertices\ttriangles\tface_errors\tfile_check\tmax_mesh_surface\tmax_surface_mesh\tpass\tstatus\ttime_s\tread_s\tdetail\n",
    );
    for r in rows {
        let pass = match r.pass {
            Some(true) => "true",
            Some(false) => "false",
            None => "",
        };
        let detail = r.detail.replace(['\t', '\n', '\r'], " ");
        let _ = writeln!(
            out,
            "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{:.6}\t{:.6}\t{}\t{}\t{:.6}\t{:.6}\t{}",
            r.part,
            r.kind,
            r.tolerance,
            r.faces_file,
            r.faces_mesh,
            r.empty_faces,
            r.vertices,
            r.triangles,
            r.face_errors,
            r.file_check,
            r.max_mesh_surface,
            r.max_surface_mesh,
            pass,
            r.status,
            r.time_s,
            r.read_time,
            detail
        );
    }
    fs::write(path, out).map_err(|e| format!("cannot write {}: {e}", path.display()))
}

fn write_step_bin(root: &Path, tol: f64, rel_part: &str, mesh: &Combined) -> Result<(), String> {
    let stem = Path::new(rel_part)
        .file_stem()
        .and_then(|s| s.to_str())
        .ok_or_else(|| format!("bad part stem {rel_part}"))?;
    let dir = root.join(format!("{tol}"));
    fs::create_dir_all(&dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
    write_mesh_bin(
        &dir.join(format!("{stem}.bin")),
        &mesh.vertices,
        &mesh.triangles,
        &mesh.face_counts,
    )
}

// ---------------------------------------------------------------- truth model

#[derive(Debug, Deserialize)]
#[serde(rename_all = "snake_case")]
enum TruthElement {
    Segment {
        from: [f64; 2],
        to: [f64; 2],
    },
    Arc {
        center: [f64; 2],
        radius: f64,
        start: f64,
        sweep: f64,
    },
}

impl TruthElement {
    fn at(&self, t: f64) -> [f64; 2] {
        match self {
            TruthElement::Segment { from, to } => [
                from[0] + (to[0] - from[0]) * t,
                from[1] + (to[1] - from[1]) * t,
            ],
            TruthElement::Arc {
                center,
                radius,
                start,
                sweep,
            } => {
                let a = start + sweep * t;
                [center[0] + radius * a.cos(), center[1] + radius * a.sin()]
            }
        }
    }

    fn length(&self) -> f64 {
        match self {
            TruthElement::Segment { from, to } => {
                ((to[0] - from[0]).powi(2) + (to[1] - from[1]).powi(2)).sqrt()
            }
            TruthElement::Arc { radius, sweep, .. } => radius * sweep.abs(),
        }
    }

    /// Whether the element lies on the revolution axis (no surface).
    fn on_axis(&self) -> bool {
        match self {
            TruthElement::Segment { from, to } => from[1].abs() < 1e-12 && to[1].abs() < 1e-12,
            TruthElement::Arc { radius, .. } => *radius <= 0.0,
        }
    }

    fn closest_distance(&self, p: [f64; 2]) -> f64 {
        match self {
            TruthElement::Segment { from, to } => point_segment_distance2(p, *from, *to),
            TruthElement::Arc {
                center,
                radius,
                start,
                sweep,
            } => {
                let dx = p[0] - center[0];
                let dy = p[1] - center[1];
                let rho = (dx * dx + dy * dy).sqrt();
                let tau = std::f64::consts::TAU;
                if sweep.abs() >= tau - 1e-9 {
                    return (rho - radius).abs();
                }
                let angle = dy.atan2(dx);
                let off = (angle - start).rem_euclid(tau);
                let inside = if *sweep >= 0.0 {
                    off <= *sweep + 1e-12
                } else {
                    (tau - off).rem_euclid(tau) <= (-sweep) + 1e-12
                };
                if inside {
                    (rho - radius).abs()
                } else {
                    let a0 = self.at(0.0);
                    let a1 = self.at(1.0);
                    let d0 = ((p[0] - a0[0]).powi(2) + (p[1] - a0[1]).powi(2)).sqrt();
                    let d1 = ((p[0] - a1[0]).powi(2) + (p[1] - a1[1]).powi(2)).sqrt();
                    d0.min(d1)
                }
            }
        }
    }
}

#[derive(Debug, Deserialize)]
struct TruthSolidRaw {
    origin: [f64; 3],
    axis: [f64; 3],
    profile: Vec<TruthElement>,
}

#[derive(Debug, Deserialize)]
struct TruthPrismRaw {
    origin: [f64; 3],
    axis: [f64; 3],
    x: [f64; 3],
    height: f64,
    loops: Vec<Vec<TruthElement>>,
}

#[derive(Debug, Default, Deserialize)]
struct TruthRaw {
    #[serde(default)]
    solids: Vec<TruthSolidRaw>,
    #[serde(default)]
    prisms: Vec<TruthPrismRaw>,
    #[serde(default)]
    freeform: Option<Freeform>,
}

fn element_bbox(el: &TruthElement) -> ([f64; 2], [f64; 2]) {
    match el {
        TruthElement::Segment { from, to } => (
            [from[0].min(to[0]), from[1].min(to[1])],
            [from[0].max(to[0]), from[1].max(to[1])],
        ),
        TruthElement::Arc {
            center,
            radius,
            start,
            sweep,
        } => {
            let tau = std::f64::consts::TAU;
            let mut min = [f64::INFINITY, f64::INFINITY];
            let mut max = [f64::NEG_INFINITY, f64::NEG_INFINITY];
            let mut include = |p: [f64; 2]| {
                min[0] = min[0].min(p[0]);
                min[1] = min[1].min(p[1]);
                max[0] = max[0].max(p[0]);
                max[1] = max[1].max(p[1]);
            };
            if sweep.abs() >= tau - 1e-9 {
                include([center[0] - radius, center[1] - radius]);
                include([center[0] + radius, center[1] + radius]);
                return (min, max);
            }
            include(el.at(0.0));
            include(el.at(1.0));
            for k in 0..4 {
                let a = k as f64 * std::f64::consts::FRAC_PI_2;
                let off = (a - start).rem_euclid(tau);
                let inside = if *sweep >= 0.0 {
                    off <= *sweep
                } else {
                    (tau - off).rem_euclid(tau) <= (-sweep)
                };
                if inside {
                    include([center[0] + radius * a.cos(), center[1] + radius * a.sin()]);
                }
            }
            (min, max)
        }
    }
}

struct TruthSolid {
    origin: Point3<f64>,
    axis: Vector3<f64>,
    profile: Vec<TruthElement>,
    profile_bboxes: Vec<([f64; 2], [f64; 2])>,
}

struct TruthPrism {
    origin: Point3<f64>,
    axis: Vector3<f64>,
    x_dir: Vector3<f64>,
    y_dir: Vector3<f64>,
    height: f64,
    loops: Vec<Vec<TruthElement>>,
    loop_bboxes: Vec<([f64; 2], [f64; 2])>,
    loop_polygons: Vec<Vec<[f64; 2]>>,
    bbox2: ([f64; 2], [f64; 2]),
}

struct Truth {
    solids: Vec<TruthSolid>,
    prisms: Vec<TruthPrism>,
    freeform: Option<Freeform>,
}

fn read_truth(path: &Path) -> Result<Truth, String> {
    let text = fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    let raw: TruthRaw =
        serde_json::from_str(&text).map_err(|e| format!("bad truth {}: {e}", path.display()))?;
    let mut solids = Vec::new();
    for s in raw.solids {
        let axis = Vector3::new(s.axis[0], s.axis[1], s.axis[2]);
        let axis = axis
            .try_normalize(1e-12)
            .ok_or_else(|| format!("bad truth axis in {}", path.display()))?;
        let profile_bboxes: Vec<([f64; 2], [f64; 2])> =
            s.profile.iter().map(element_bbox).collect();
        solids.push(TruthSolid {
            origin: Point3::new(s.origin[0], s.origin[1], s.origin[2]),
            axis,
            profile: s.profile,
            profile_bboxes,
        });
    }
    let mut prisms = Vec::new();
    for p in raw.prisms {
        let axis_raw = Vector3::new(p.axis[0], p.axis[1], p.axis[2]);
        let axis = axis_raw
            .try_normalize(1e-12)
            .ok_or_else(|| format!("bad prism axis in {}", path.display()))?;
        let x_raw = Vector3::new(p.x[0], p.x[1], p.x[2]);
        let x_orth = x_raw - axis * x_raw.dot(&axis);
        let x_dir = x_orth
            .try_normalize(1e-12)
            .ok_or_else(|| format!("bad prism x in {}", path.display()))?;
        let y_dir = axis.cross(&x_dir).normalize();
        let mut loop_bboxes = Vec::new();
        let mut loop_polygons = Vec::new();
        let mut bmin = [f64::INFINITY, f64::INFINITY];
        let mut bmax = [f64::NEG_INFINITY, f64::NEG_INFINITY];
        for loop_ in &p.loops {
            let (poly, bmin_l, bmax_l) = loop_polyline(loop_);
            loop_bboxes.push((bmin_l, bmax_l));
            loop_polygons.push(poly);
            bmin[0] = bmin[0].min(bmin_l[0]);
            bmin[1] = bmin[1].min(bmin_l[1]);
            bmax[0] = bmax[0].max(bmax_l[0]);
            bmax[1] = bmax[1].max(bmax_l[1]);
        }
        prisms.push(TruthPrism {
            origin: Point3::new(p.origin[0], p.origin[1], p.origin[2]),
            axis,
            x_dir,
            y_dir,
            height: p.height,
            loops: p.loops,
            loop_bboxes,
            loop_polygons,
            bbox2: (bmin, bmax),
        });
    }
    Ok(Truth {
        solids,
        prisms,
        freeform: raw.freeform,
    })
}

fn loop_polyline(elements: &[TruthElement]) -> (Vec<[f64; 2]>, [f64; 2], [f64; 2]) {
    let mut poly = Vec::new();
    let mut bmin = [f64::INFINITY, f64::INFINITY];
    let mut bmax = [f64::NEG_INFINITY, f64::NEG_INFINITY];
    for el in elements {
        let n = match el {
            TruthElement::Segment { .. } => 1usize,
            TruthElement::Arc { sweep, .. } => {
                let steps = (sweep.abs() / 0.05).ceil().max(8.0) as usize;
                steps.min(512)
            }
        };
        for i in 0..n {
            let p = el.at(i as f64 / n as f64);
            bmin[0] = bmin[0].min(p[0]);
            bmin[1] = bmin[1].min(p[1]);
            bmax[0] = bmax[0].max(p[0]);
            bmax[1] = bmax[1].max(p[1]);
            poly.push(p);
        }
    }
    (poly, bmin, bmax)
}

impl Truth {
    fn distance(&self, p: Point3<f64>, freeform_bvh: Option<&Bvh>) -> f64 {
        let mut best = f64::INFINITY;
        for solid in &self.solids {
            let rel = p - solid.origin;
            let z = rel.dot(&solid.axis);
            let radial = rel - solid.axis * z;
            let q = [z, radial.norm()];
            let best_sq = best * best;
            let mut local_best = best_sq;
            for (el, bbox) in solid.profile.iter().zip(&solid.profile_bboxes) {
                if el.on_axis() {
                    continue;
                }
                let bx = if q[0] < bbox.0[0] {
                    bbox.0[0] - q[0]
                } else if q[0] > bbox.1[0] {
                    q[0] - bbox.1[0]
                } else {
                    0.0
                };
                let by = if q[1] < bbox.0[1] {
                    bbox.0[1] - q[1]
                } else if q[1] > bbox.1[1] {
                    q[1] - bbox.1[1]
                } else {
                    0.0
                };
                if bx * bx + by * by >= local_best {
                    continue;
                }
                let d = el.closest_distance(q);
                let d2 = d * d;
                if d2 < local_best {
                    local_best = d2;
                }
            }
            if local_best < best_sq {
                best = local_best.sqrt();
            }
        }
        for prism in &self.prisms {
            let d = prism.distance(p);
            if d < best {
                best = d;
            }
        }
        if let Some(f) = &self.freeform {
            if let Some(bvh) = freeform_bvh {
                let d2 = bvh.distance_sq([p.x, p.y, p.z]);
                if d2.is_finite() {
                    let d = d2.sqrt();
                    if d < best {
                        best = d;
                    }
                }
            }
            let d = f.cap_distance([p.x, p.y, p.z]);
            if d < best {
                best = d;
            }
        }
        best
    }
}

impl TruthPrism {
    fn local2(&self, p: Point3<f64>) -> ([f64; 2], f64) {
        let rel = p - self.origin;
        let z = rel.dot(&self.axis);
        let lx = rel.dot(&self.x_dir);
        let ly = rel.dot(&self.y_dir);
        ([lx, ly], z)
    }

    fn inside(&self, q: [f64; 2]) -> bool {
        let mut inside = false;
        for (loop_idx, poly) in self.loop_polygons.iter().enumerate() {
            let (bmin, bmax) = self.loop_bboxes[loop_idx];
            if q[1] < bmin[1] || q[1] > bmax[1] || q[0] > bmax[0] {
                continue;
            }
            let n = poly.len();
            if n < 3 {
                continue;
            }
            let mut crossings = false;
            for i in 0..n {
                let a = poly[i];
                let b = poly[(i + 1) % n];
                if (a[1] > q[1]) != (b[1] > q[1]) {
                    let x = a[0] + (q[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
                    if q[0] < x {
                        crossings = !crossings;
                    }
                }
            }
            if crossings {
                inside = !inside;
            }
        }
        inside
    }

    fn boundary_distance2(&self, q: [f64; 2]) -> f64 {
        let mut best = f64::INFINITY;
        for (loop_idx, loop_elements) in self.loops.iter().enumerate() {
            let (bmin, bmax) = self.loop_bboxes[loop_idx];
            let bx = if q[0] < bmin[0] {
                bmin[0] - q[0]
            } else if q[0] > bmax[0] {
                q[0] - bmax[0]
            } else {
                0.0
            };
            let by = if q[1] < bmin[1] {
                bmin[1] - q[1]
            } else if q[1] > bmax[1] {
                q[1] - bmax[1]
            } else {
                0.0
            };
            if bx * bx + by * by >= best * best {
                continue;
            }
            for el in loop_elements {
                let d = el.closest_distance(q);
                if d < best {
                    best = d;
                }
            }
        }
        best
    }

    fn distance(&self, p: Point3<f64>) -> f64 {
        let (q, z) = self.local2(p);
        let d2 = self.boundary_distance2(q);
        let inside = self.inside(q);
        let d2_region = if inside { 0.0 } else { d2 };
        let z_clamped = z.clamp(0.0, self.height);
        let lateral = (d2 * d2 + (z - z_clamped).powi(2)).sqrt();
        let bottom = (d2_region * d2_region + z * z).sqrt();
        let top = (d2_region * d2_region + (z - self.height).powi(2)).sqrt();
        lateral.min(bottom).min(top)
    }

    fn sample_surface(&self, out: &mut Vec<Point3<f64>>, tol: f64) {
        let zs = [
            0.0,
            0.25 * self.height,
            0.5 * self.height,
            0.75 * self.height,
            self.height,
        ];
        for loop_ in &self.loops {
            for el in loop_ {
                let n = element_sample_count(el, tol);
                for i in 0..n {
                    let t = if i == 0 { 0.0 } else { i as f64 / n as f64 };
                    let q = el.at(t);
                    for &z in &zs {
                        out.push(
                            self.origin + self.axis * z + self.x_dir * q[0] + self.y_dir * q[1],
                        );
                    }
                }
            }
        }
        let (bmin, bmax) = self.bbox2;
        if bmin[0].is_finite() && bmin[1].is_finite() && bmax[0].is_finite() {
            let inset_x = (bmax[0] - bmin[0]) * 1e-3;
            let inset_y = (bmax[1] - bmin[1]) * 1e-3;
            let grid = 40usize;
            for i in 0..=grid {
                let x = bmin[0]
                    + inset_x
                    + (bmax[0] - bmin[0] - 2.0 * inset_x) * i as f64 / grid as f64;
                for j in 0..=grid {
                    let y = bmin[1]
                        + inset_y
                        + (bmax[1] - bmin[1] - 2.0 * inset_y) * j as f64 / grid as f64;
                    let q = [x, y];
                    if self.inside(q) {
                        out.push(self.origin + self.axis * 0.0 + self.x_dir * x + self.y_dir * y);
                        out.push(
                            self.origin + self.axis * self.height + self.x_dir * x + self.y_dir * y,
                        );
                    }
                }
            }
        }
    }
}

fn element_sample_count(el: &TruthElement, tol: f64) -> usize {
    let len = el.length();
    let target = (tol * 10.0).max(1e-4);
    ((len / target).ceil() as usize).clamp(4, 16)
}

impl TruthSolid {
    fn sample_surface(&self, out: &mut Vec<Point3<f64>>, tol: f64) {
        let helper = if self.axis.x.abs() < 0.9 {
            Vector3::x()
        } else {
            Vector3::y()
        };
        let u = self
            .axis
            .cross(&helper)
            .try_normalize(1e-12)
            .unwrap_or(Vector3::x());
        let v = self.axis.cross(&u).normalize();
        let angles = 32usize;
        for el in &self.profile {
            if el.on_axis() {
                continue;
            }
            let n = element_sample_count(el, tol);
            for i in 0..=n {
                let t = i as f64 / n as f64;
                let q = el.at(t);
                for k in 0..angles {
                    let a = std::f64::consts::TAU * k as f64 / angles as f64;
                    let dir = u * a.cos() + v * a.sin();
                    out.push(self.origin + self.axis * q[0] + dir * q[1]);
                }
            }
        }
    }
}

struct Score {
    mesh_to_surface: f64,
    surface_to_mesh: f64,
    /// Where the worst samples sit, for fail-row diagnostics: the
    /// mesh->surface argmax (mesh sample index) and the surface->mesh argmax
    /// (reference point with our nearest triangle). None for truth rows.
    attribution: Option<ScoreAttribution>,
}

#[derive(Clone, Copy)]
struct ScoreAttribution {
    fwd_sample: usize,
    fwd_point: [f64; 3],
    rev_point: [f64; 3],
    rev_tri: usize,
}

fn apply_score(row: &mut Row, score: Score, tol: f64, checks: bool) -> bool {
    row.max_mesh_surface = score.mesh_to_surface;
    row.max_surface_mesh = score.surface_to_mesh;
    let pass = checks && score.mesh_to_surface <= 4.0 * tol && score.surface_to_mesh <= 4.0 * tol;
    row.pass = Some(pass);
    row.status = if pass { "pass" } else { "fail" }.into();
    pass
}

/// Reference-scored pass/fail. The reference tool can transfer fewer shapes
/// than the file declares (root selection drops shape records that no
/// product structure reaches), so when its face count falls below the
/// file's, the mesh->surface direction would only measure the faces the
/// reference itself dropped; those rows are judged by surface->mesh plus
/// the structural checks instead, with the shortfall noted in the detail.
fn apply_score_reference(
    row: &mut Row,
    score: Score,
    tol: f64,
    checks: bool,
    reference_faces: usize,
    file_faces: usize,
) -> bool {
    row.max_mesh_surface = score.mesh_to_surface;
    row.max_surface_mesh = score.surface_to_mesh;
    let complete = reference_faces >= file_faces;
    let distances_ok =
        score.surface_to_mesh <= 4.0 * tol && (!complete || score.mesh_to_surface <= 4.0 * tol);
    let pass = checks && distances_ok;
    if !complete && row.detail.is_empty() {
        row.detail = format!(
            "reference incomplete: {reference_faces} faces < file {file_faces} faces; mesh->surface not judged"
        );
    }
    row.pass = Some(pass);
    row.status = if pass { "pass" } else { "fail" }.into();
    pass
}

fn mesh_sample_point(mesh: &Combined, i: usize) -> [f64; 3] {
    let nv = mesh.vertices.len();
    if i < nv {
        return mesh.vertices[i];
    }
    let tri = mesh.triangles[i - nv];
    triangle_centroid(
        vertex(&mesh.vertices, tri[0]),
        vertex(&mesh.vertices, tri[1]),
        vertex(&mesh.vertices, tri[2]),
    )
}

/// The max over `count` independent sample points of `distance`, swept in
/// rayon chunks — the reference repos' bulk-query shape (brepkit
/// `pairs.par_iter().map(refine)`, popkern `par_iter().map()`): the queries
/// are independent and `f64::max` is exact, so the chunked reduction is
/// bit-identical to the sequential fold.
fn max_distance(
    count: usize,
    sample: impl Fn(usize) -> [f64; 3] + Sync,
    distance: impl Fn([f64; 3]) -> f64 + Sync,
) -> f64 {
    max_distance_at(count, sample, distance).0
}

/// The argmax companion: the max distance and one sample index attaining it
/// (ties may pick any of the tied samples; the value is exact).
fn max_distance_at(
    count: usize,
    sample: impl Fn(usize) -> [f64; 3] + Sync,
    distance: impl Fn([f64; 3]) -> f64 + Sync,
) -> (f64, usize) {
    const CHUNK: usize = 8192;
    (0..count.div_ceil(CHUNK))
        .into_par_iter()
        .map(|c| {
            let lo = c * CHUNK;
            let hi = (lo + CHUNK).min(count);
            (lo..hi).fold((0.0_f64, usize::MAX), |(bd, bi), i| {
                let d = distance(sample(i));
                if d > bd { (d, i) } else { (bd, bi) }
            })
        })
        .reduce(
            || (0.0_f64, usize::MAX),
            |a, b| {
                if b.0 > a.0 { b } else { a }
            },
        )
}

fn score_truth(
    truth: &Truth,
    mesh: &Combined,
    tol: f64,
    freeform_bvh: Option<&Bvh>,
    freeform_samples: Option<&[Point3<f64>]>,
) -> Score {
    let max_fwd = max_distance(
        mesh.vertices.len() + mesh.triangles.len(),
        |i| mesh_sample_point(mesh, i),
        |p| truth.distance(Point3::new(p[0], p[1], p[2]), freeform_bvh),
    );
    let bvh = Bvh::build(&mesh.vertices, &mesh.triangles);
    let mut samples = Vec::new();
    for solid in &truth.solids {
        solid.sample_surface(&mut samples, tol);
    }
    for prism in &truth.prisms {
        prism.sample_surface(&mut samples, tol);
    }
    if let Some(fs) = freeform_samples {
        samples.extend_from_slice(fs);
    }
    let max_rev = max_distance(
        samples.len(),
        |i| {
            let p = samples[i];
            [p.x, p.y, p.z]
        },
        |p| {
            let d2 = bvh.distance_sq(p);
            if d2.is_finite() { d2.sqrt() } else { 0.0 }
        },
    );
    Score {
        mesh_to_surface: max_fwd,
        surface_to_mesh: max_rev,
        attribution: None,
    }
}

const FAR: f64 = 1000.0;

fn point_mesh_distance(bvh: &Bvh, p: [f64; 3]) -> f64 {
    let d2 = bvh.distance_sq(p);
    if d2.is_finite() {
        d2.sqrt().min(FAR)
    } else {
        FAR
    }
}

fn score_reference(reference: &Bvh, reference_points: &[[f64; 3]], mesh: &Combined) -> Score {
    let (max_fwd, fwd_sample) = max_distance_at(
        mesh.vertices.len() + mesh.triangles.len(),
        |i| mesh_sample_point(mesh, i),
        |p| point_mesh_distance(reference, p),
    );
    let bvh = Bvh::build(&mesh.vertices, &mesh.triangles);
    let (max_rev, rev_idx) = max_distance_at(
        reference_points.len(),
        |i| reference_points[i],
        |p| point_mesh_distance(&bvh, p),
    );
    let rev_tri = bvh
        .nearest_triangle(reference_points[rev_idx])
        .map(|(_, t)| t)
        .unwrap_or(usize::MAX);
    Score {
        mesh_to_surface: max_fwd,
        surface_to_mesh: max_rev,
        attribution: Some(ScoreAttribution {
            fwd_sample,
            fwd_point: mesh_sample_point(mesh, fwd_sample),
            rev_point: reference_points[rev_idx],
            rev_tri,
        }),
    }
}

// ---------------------------------------------------------------- BVH

enum BvhNode {
    Leaf {
        min: [f64; 3],
        max: [f64; 3],
        start: usize,
        count: usize,
    },
    Inner {
        min: [f64; 3],
        max: [f64; 3],
        left: usize,
        right: usize,
    },
}

struct Bvh<'a> {
    vertices: &'a [[f64; 3]],
    triangles: &'a [[u32; 3]],
    order: Vec<usize>,
    nodes: Vec<BvhNode>,
}

fn vertex(vertices: &[[f64; 3]], id: u32) -> [f64; 3] {
    vertices
        .get(id as usize)
        .copied()
        .unwrap_or([0.0, 0.0, 0.0])
}

fn aabb_point_dist_sq(min: [f64; 3], max: [f64; 3], p: [f64; 3]) -> f64 {
    let mut d = 0.0;
    for i in 0..3 {
        let v = if p[i] < min[i] {
            min[i] - p[i]
        } else if p[i] > max[i] {
            p[i] - max[i]
        } else {
            0.0
        };
        d += v * v;
    }
    d
}

fn node_dist_sq(node: &BvhNode, p: [f64; 3]) -> f64 {
    match node {
        BvhNode::Leaf { min, max, .. } | BvhNode::Inner { min, max, .. } => {
            aabb_point_dist_sq(*min, *max, p)
        }
    }
}

fn centroid_of(vertices: &[[f64; 3]], tri: [u32; 3]) -> [f64; 3] {
    triangle_centroid(
        vertex(vertices, tri[0]),
        vertex(vertices, tri[1]),
        vertex(vertices, tri[2]),
    )
}

/// Above this triangle count the two build halves run in `rayon::join` (the
/// cadrs boolean-recursion shape); below it the recursion stays in-thread.
const BVH_PAR_THRESHOLD: usize = 4096;

/// Builds one subtree over a contiguous slice of the global primitive order,
/// returning its nodes (root at index 0, leaf `start` relative to `order`).
/// Splicing into the parent shifts child indices and leaf starts, so the
/// final layout matches the sequential DFS build exactly.
fn build_bvh_subtree(
    order: &mut [usize],
    centroids: &[[f64; 3]],
    vertices: &[[f64; 3]],
    triangles: &[[u32; 3]],
) -> Vec<BvhNode> {
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for &idx in order.iter() {
        for &corner in &triangles[idx] {
            let p = vertex(vertices, corner);
            for k in 0..3 {
                min[k] = min[k].min(p[k]);
                max[k] = max[k].max(p[k]);
            }
        }
    }
    if order.len() <= 8 {
        return vec![BvhNode::Leaf {
            min,
            max,
            start: 0,
            count: order.len(),
        }];
    }
    let ext = [max[0] - min[0], max[1] - min[1], max[2] - min[2]];
    let axis = if ext[0] >= ext[1] && ext[0] >= ext[2] {
        0
    } else if ext[1] >= ext[2] {
        1
    } else {
        2
    };
    let mid = order.len() / 2;
    order.select_nth_unstable_by(mid, |&a, &b| {
        centroids[a][axis]
            .total_cmp(&centroids[b][axis])
            .then(a.cmp(&b))
    });
    let (mut lnodes, mut rnodes) = if order.len() > BVH_PAR_THRESHOLD {
        let (l_order, r_order) = order.split_at_mut(mid);
        let (l, r) = rayon::join(
            || build_bvh_subtree(l_order, centroids, vertices, triangles),
            || build_bvh_subtree(r_order, centroids, vertices, triangles),
        );
        (l, r)
    } else {
        (
            build_bvh_subtree(&mut order[..mid], centroids, vertices, triangles),
            build_bvh_subtree(&mut order[mid..], centroids, vertices, triangles),
        )
    };
    // The left slice shares the parent's base; the right slice starts at
    // `mid`. Child indices shift into this subtree's own layout.
    for node in &mut lnodes {
        if let BvhNode::Inner { left, right, .. } = node {
            *left += 1;
            *right += 1;
        }
    }
    let rbase = 1 + lnodes.len();
    for node in &mut rnodes {
        match node {
            BvhNode::Inner { left, right, .. } => {
                *left += rbase;
                *right += rbase;
            }
            BvhNode::Leaf { start, .. } => {
                *start += mid;
            }
        }
    }
    let mut out = Vec::with_capacity(1 + lnodes.len() + rnodes.len());
    out.push(BvhNode::Inner {
        min,
        max,
        left: 1,
        right: rbase,
    });
    out.extend(lnodes);
    out.extend(rnodes);
    out
}

impl<'a> Bvh<'a> {
    fn build(vertices: &'a [[f64; 3]], triangles: &'a [[u32; 3]]) -> Self {
        let mut bvh = Self {
            vertices,
            triangles,
            order: (0..triangles.len()).collect(),
            nodes: Vec::new(),
        };
        if !triangles.is_empty() {
            let centroids: Vec<[f64; 3]> = triangles
                .iter()
                .map(|&tri| centroid_of(vertices, tri))
                .collect();
            bvh.nodes = build_bvh_subtree(&mut bvh.order, &centroids, vertices, triangles);
        }
        bvh
    }

    /// Nearest stored triangle to `p`: squared distance and the triangle's
    /// index in the caller's triangle slice.
    fn nearest_triangle(&self, p: [f64; 3]) -> Option<(f64, usize)> {
        if self.nodes.is_empty() {
            return None;
        }
        let mut best = f64::INFINITY;
        let mut best_tri = usize::MAX;
        let mut stack = vec![0usize];
        while let Some(idx) = stack.pop() {
            let Some(node) = self.nodes.get(idx) else {
                continue;
            };
            match node {
                BvhNode::Leaf {
                    min,
                    max,
                    start,
                    count,
                } => {
                    if aabb_point_dist_sq(*min, *max, p) >= best {
                        continue;
                    }
                    for k in *start..*start + *count {
                        let tri_idx = self.order[k];
                        let tri = self.triangles[tri_idx];
                        let a = vertex(self.vertices, tri[0]);
                        let b = vertex(self.vertices, tri[1]);
                        let c = vertex(self.vertices, tri[2]);
                        let d = point_triangle_dist_sq(p, a, b, c);
                        if d < best {
                            best = d;
                            best_tri = tri_idx;
                        }
                    }
                }
                BvhNode::Inner {
                    min,
                    max,
                    left,
                    right,
                } => {
                    if aabb_point_dist_sq(*min, *max, p) >= best {
                        continue;
                    }
                    stack.push(*left);
                    stack.push(*right);
                }
            }
        }
        best.is_finite().then_some((best, best_tri))
    }

    fn distance_sq(&self, p: [f64; 3]) -> f64 {
        if self.nodes.is_empty() {
            return f64::INFINITY;
        }
        let mut best = f64::INFINITY;
        let mut stack = vec![0usize];
        while let Some(idx) = stack.pop() {
            let Some(node) = self.nodes.get(idx) else {
                continue;
            };
            match node {
                BvhNode::Leaf {
                    min,
                    max,
                    start,
                    count,
                } => {
                    if aabb_point_dist_sq(*min, *max, p) >= best {
                        continue;
                    }
                    for k in *start..*start + *count {
                        let tri_idx = self.order[k];
                        let tri = self.triangles[tri_idx];
                        let a = vertex(self.vertices, tri[0]);
                        let b = vertex(self.vertices, tri[1]);
                        let c = vertex(self.vertices, tri[2]);
                        let d = point_triangle_dist_sq(p, a, b, c);
                        if d < best {
                            best = d;
                        }
                    }
                }
                BvhNode::Inner {
                    min,
                    max,
                    left,
                    right,
                } => {
                    if aabb_point_dist_sq(*min, *max, p) >= best {
                        continue;
                    }
                    let dl = self
                        .nodes
                        .get(*left)
                        .map_or(f64::INFINITY, |n| node_dist_sq(n, p));
                    let dr = self
                        .nodes
                        .get(*right)
                        .map_or(f64::INFINITY, |n| node_dist_sq(n, p));
                    if dl <= dr {
                        if dr < best {
                            stack.push(*right);
                        }
                        if dl < best {
                            stack.push(*left);
                        }
                    } else {
                        if dl < best {
                            stack.push(*left);
                        }
                        if dr < best {
                            stack.push(*right);
                        }
                    }
                }
            }
        }
        best
    }
}

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn point_triangle_dist_sq(p: [f64; 3], a: [f64; 3], b: [f64; 3], c: [f64; 3]) -> f64 {
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);
    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return dot(ap, ap);
    }
    let bp = sub(p, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return dot(bp, bp);
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        let q = [a[0] + ab[0] * v, a[1] + ab[1] * v, a[2] + ab[2] * v];
        let d = sub(p, q);
        return dot(d, d);
    }
    let cp = sub(p, c);
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return dot(cp, cp);
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        let q = [a[0] + ac[0] * w, a[1] + ac[1] * w, a[2] + ac[2] * w];
        let d = sub(p, q);
        return dot(d, d);
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        let bc = sub(c, b);
        let q = [b[0] + bc[0] * w, b[1] + bc[1] * w, b[2] + bc[2] * w];
        let d = sub(p, q);
        return dot(d, d);
    }
    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    let q = [
        a[0] + ab[0] * v + ac[0] * w,
        a[1] + ab[1] * v + ac[1] * w,
        a[2] + ab[2] * v + ac[2] * w,
    ];
    let d = sub(p, q);
    dot(d, d)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bvh_distance_matches_brute_force() {
        let mut vertices = Vec::new();
        let mut triangles = Vec::new();
        for i in 0..4 {
            for j in 0..4 {
                let x = i as f64;
                let y = j as f64;
                let z = 0.1 * ((i * 7 + j * 3) as f64).sin();
                let b = vertices.len() as u32;
                vertices.push([x, y, z]);
                vertices.push([x + 1.0, y, z]);
                vertices.push([x + 1.0, y + 1.0, 0.2]);
                vertices.push([x, y + 1.0, -0.1]);
                triangles.push([b, b + 1, b + 2]);
                triangles.push([b, b + 2, b + 3]);
            }
        }
        let bvh = Bvh::build(&vertices, &triangles);
        let queries = [
            [0.5, 0.5, 0.5],
            [2.2, 1.3, -0.4],
            [4.0, 4.0, 0.0],
            [-1.0, 2.0, 0.3],
            [1.5, 1.5, 2.0],
            [10.0, 0.0, 0.0],
        ];
        for q in queries {
            let brute = triangles
                .iter()
                .map(|t| {
                    point_triangle_dist_sq(
                        q,
                        vertices[t[0] as usize],
                        vertices[t[1] as usize],
                        vertices[t[2] as usize],
                    )
                })
                .fold(f64::INFINITY, f64::min);
            let got = bvh.distance_sq(q);
            assert!(
                (got - brute).abs() <= 1e-12 * brute.max(1.0),
                "{q:?}: {got} vs {brute}"
            );
        }
    }

    #[test]
    fn point_triangle_distance_matches_regions() {
        let a = [0.0, 0.0, 0.0];
        let b = [1.0, 0.0, 0.0];
        let c = [0.0, 1.0, 0.0];
        let d = point_triangle_dist_sq([0.2, 0.2, 0.5], a, b, c).sqrt();
        assert!((d - 0.5).abs() < 1e-12);
        let d = point_triangle_dist_sq([2.0, 0.0, 0.0], a, b, c).sqrt();
        assert!((d - 1.0).abs() < 1e-12);
        let d = point_triangle_dist_sq([2.0, 2.0, 0.0], a, b, c).sqrt();
        assert!((d - 4.5f64.sqrt()).abs() < 1e-12);
    }
}
