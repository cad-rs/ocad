//! Reference meshes for parts without an exact truth document: build the
//! reference tool's mesh at a fine tolerance, cache it in the step-conformance
//! binary mesh format, and parse its ASCII shape dump.
//!
//! The invocation knowledge reuses the DRAW environment helper from
//! `audit_step`; provenance and the tolerance convention live in
//! `docs/tech-selection.md`, TS-24.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

use crate::audit_step::{apply_occt_env, find_drawexe};

const TOOL_TIMEOUT: Duration = Duration::from_secs(600);

#[derive(Debug, Default)]
pub(crate) struct RefMesh {
    pub(crate) vertices: Vec<[f64; 3]>,
    pub(crate) triangles: Vec<[u32; 3]>,
    pub(crate) face_counts: Vec<u64>,
}

impl RefMesh {
    pub(crate) fn points(&self) -> Vec<[f64; 3]> {
        let mut points = self.vertices.clone();
        points.reserve(self.triangles.len());
        for tri in &self.triangles {
            let a = self
                .vertices
                .get(tri[0] as usize)
                .copied()
                .unwrap_or_default();
            let b = self
                .vertices
                .get(tri[1] as usize)
                .copied()
                .unwrap_or_default();
            let c = self
                .vertices
                .get(tri[2] as usize)
                .copied()
                .unwrap_or_default();
            points.push([
                (a[0] + b[0] + c[0]) / 3.0,
                (a[1] + b[1] + c[1]) / 3.0,
                (a[2] + b[2] + c[2]) / 3.0,
            ]);
        }
        points
    }
}

pub(crate) fn load_or_build(
    part: &Path,
    cache_dir: &Path,
    occt_root: Option<&Path>,
    tolerance: f64,
    refresh: bool,
) -> Result<RefMesh, String> {
    fs::create_dir_all(cache_dir)
        .map_err(|e| format!("cannot create {}: {e}", cache_dir.display()))?;
    let stem = part
        .file_stem()
        .and_then(|s| s.to_str())
        .ok_or_else(|| format!("bad part stem {}", part.display()))?;
    let cache = cache_dir.join(format!("{stem}-{tolerance}.bin"));
    if !refresh && cache.is_file() {
        if let Ok(mesh) = read_bin(&cache) {
            return Ok(mesh);
        }
    }
    let mesh = build_reference(part, occt_root, tolerance)?;
    write_bin(&cache, &mesh)?;
    Ok(mesh)
}

fn build_reference(
    part: &Path,
    occt_root: Option<&Path>,
    tolerance: f64,
) -> Result<RefMesh, String> {
    let root = resolve_occt_root(occt_root).ok_or_else(|| {
        "no reference tool root: set OCAD_OCCT_ROOT or pass --occt-root".to_string()
    })?;
    let drawexe = find_drawexe(&root).ok_or_else(|| {
        format!(
            "reference tool executable not found under {}",
            root.display()
        )
    })?;
    let run_dir = std::env::temp_dir().join(format!(
        "ocad-ref-{}-{}",
        std::process::id(),
        part.file_stem().and_then(|s| s.to_str()).unwrap_or("part")
    ));
    fs::create_dir_all(&run_dir)
        .map_err(|e| format!("cannot create {}: {e}", run_dir.display()))?;
    let script_path = run_dir.join("run.tcl");
    let brep_path = run_dir.join("shape.brep");
    let log_path = run_dir.join("log.txt");
    let tcl_path = |p: &Path| -> Result<String, String> {
        let text = p.to_string_lossy().replace('\\', "/");
        if text.contains('}') || text.contains('\n') || text.contains('\r') {
            return Err(format!(
                "path cannot be quoted in the run script: {}",
                p.display()
            ));
        }
        Ok(format!("{{{text}}}"))
    };
    let script = format!(
        "pload ALL\nstepread {} st *\ntpcompound res\nincmesh res {}\nwritebrep res {} -triangles 1\nputs REF_DONE\nexit\n",
        tcl_path(part)?,
        tolerance,
        tcl_path(&brep_path)?
    );
    fs::write(&script_path, script)
        .map_err(|e| format!("cannot write {}: {e}", script_path.display()))?;
    let log_file = fs::File::create(&log_path)
        .map_err(|e| format!("cannot create {}: {e}", log_path.display()))?;
    let mut command = Command::new(&drawexe);
    command
        .arg("-f")
        .arg(&script_path)
        .stdin(Stdio::null())
        .stdout(Stdio::from(
            log_file
                .try_clone()
                .map_err(|e| format!("clone log file: {e}"))?,
        ))
        .stderr(Stdio::from(log_file));
    apply_occt_env(&mut command, &root, &drawexe);
    let mut child = command
        .spawn()
        .map_err(|e| format!("spawn reference tool: {e}"))?;
    let deadline = Instant::now() + TOOL_TIMEOUT;
    loop {
        match child.try_wait() {
            Ok(Some(status)) => {
                if !status.success() {
                    let text = fs::read_to_string(&log_path).unwrap_or_default();
                    let tail = text
                        .lines()
                        .rev()
                        .find(|l| !l.trim().is_empty())
                        .unwrap_or("");
                    let _ = fs::remove_dir_all(&run_dir);
                    return Err(format!("reference tool failed ({status}): {tail}"));
                }
                break;
            }
            Ok(None) => {
                if Instant::now() > deadline {
                    let _ = child.kill();
                    let _ = child.wait();
                    let _ = fs::remove_dir_all(&run_dir);
                    return Err("reference tool timed out".into());
                }
                std::thread::sleep(Duration::from_millis(50));
            }
            Err(e) => {
                let _ = fs::remove_dir_all(&run_dir);
                return Err(format!("wait for reference tool: {e}"));
            }
        }
    }
    let text = fs::read_to_string(&log_path).unwrap_or_default();
    if !text.lines().any(|l| l.trim() == "REF_DONE") {
        let _ = fs::remove_dir_all(&run_dir);
        return Err("reference tool did not complete its mesh export".into());
    }
    let result = parse_brep(&brep_path);
    let _ = fs::remove_dir_all(&run_dir);
    result
}

fn resolve_occt_root(explicit: Option<&Path>) -> Option<PathBuf> {
    if let Some(p) = explicit {
        return Some(p.to_path_buf());
    }
    for key in ["OCAD_OCCT_ROOT", "OCCT_SRC_ROOT"] {
        if let Ok(v) = std::env::var(key) {
            if !v.is_empty() {
                return Some(PathBuf::from(v));
            }
        }
    }
    let home = std::env::var_os("HOME")?;
    let candidate = PathBuf::from(home).join("works/OCCT-install");
    candidate.is_dir().then_some(candidate)
}

fn parse_brep(path: &Path) -> Result<RefMesh, String> {
    let text = fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    let mut lines = text.lines();
    let mut count = None;
    for line in lines.by_ref() {
        let trimmed = line.trim();
        if let Some(rest) = trimmed.strip_prefix("Triangulations ") {
            count = Some(
                rest.trim()
                    .parse::<usize>()
                    .map_err(|_| format!("bad triangulation count in {}", path.display()))?,
            );
            break;
        }
    }
    let count = count.ok_or_else(|| format!("no triangulations in {}", path.display()))?;
    let mut mesh = RefMesh::default();
    let mut base = 0u32;
    for index in 0..count {
        let header = lines
            .next()
            .ok_or_else(|| format!("triangulation {index}: missing header"))?;
        let h: Vec<&str> = header.split_whitespace().collect();
        if h.len() < 4 {
            return Err(format!("triangulation {index}: bad header '{header}'"));
        }
        let nodes: usize = h[0]
            .parse()
            .map_err(|_| format!("triangulation {index}: bad node count"))?;
        let tris: usize = h[1]
            .parse()
            .map_err(|_| format!("triangulation {index}: bad triangle count"))?;
        let has_uv = h[2] == "1";
        let has_normals = h.get(3).copied() == Some("1");
        let data = lines
            .next()
            .ok_or_else(|| format!("triangulation {index}: missing data"))?;
        let tokens: Vec<&str> = data.split_whitespace().collect();
        let expected = 3 * nodes
            + if has_uv { 2 * nodes } else { 0 }
            + 3 * tris
            + if has_normals { 3 * nodes } else { 0 };
        if tokens.len() < expected {
            return Err(format!(
                "triangulation {index}: {} values, expected {expected}",
                tokens.len()
            ));
        }
        let parse_f = |tokens: &[&str], start: usize, count: usize| -> Result<Vec<f64>, String> {
            (0..count)
                .map(|k| {
                    tokens[start + k]
                        .parse::<f64>()
                        .map_err(|_| format!("triangulation {index}: bad float"))
                })
                .collect()
        };
        let coords = parse_f(&tokens, 0, 3 * nodes)?;
        for k in 0..nodes {
            mesh.vertices
                .push([coords[3 * k], coords[3 * k + 1], coords[3 * k + 2]]);
        }
        let tri_start = 3 * nodes + if has_uv { 2 * nodes } else { 0 };
        for k in 0..tris {
            let mut tri = [0u32; 3];
            for (slot, item) in tri.iter_mut().enumerate() {
                let raw = tokens[tri_start + 3 * k + slot]
                    .parse::<i64>()
                    .map_err(|_| format!("triangulation {index}: bad corner index"))?;
                if raw <= 0 || raw as usize > nodes {
                    return Err(format!(
                        "triangulation {index}: corner index {raw} out of range 1..={nodes}"
                    ));
                }
                *item = base + (raw as u32 - 1);
            }
            mesh.triangles.push(tri);
        }
        mesh.face_counts.push(tris as u64);
        base = base
            .checked_add(nodes as u32)
            .ok_or_else(|| "reference mesh vertex count overflow".to_string())?;
    }
    Ok(mesh)
}

fn read_bin(path: &Path) -> Result<RefMesh, String> {
    let bytes = fs::read(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    let mut at = 0usize;
    let u32_at = |bytes: &[u8], at: usize| -> Option<u32> {
        bytes
            .get(at..at + 4)
            .and_then(|s| s.try_into().ok())
            .map(u32::from_le_bytes)
    };
    let u64_at = |bytes: &[u8], at: usize| -> Option<u64> {
        bytes
            .get(at..at + 8)
            .and_then(|s| s.try_into().ok())
            .map(u64::from_le_bytes)
    };
    let f64_at = |bytes: &[u8], at: usize| -> Option<f64> {
        bytes
            .get(at..at + 8)
            .and_then(|s| s.try_into().ok())
            .map(f64::from_le_bytes)
    };
    let mut mesh = RefMesh::default();
    let nv = u64_at(&bytes, at).ok_or("truncated vertex count")? as usize;
    at += 8;
    let need = at
        .checked_add(nv.checked_mul(24).ok_or("vertex count overflow")?)
        .ok_or("vertex buffer overflow")?;
    if need > bytes.len() {
        return Err("truncated vertices".into());
    }
    for _ in 0..nv {
        let x = f64_at(&bytes, at).ok_or("truncated vertex")?;
        let y = f64_at(&bytes, at + 8).ok_or("truncated vertex")?;
        let z = f64_at(&bytes, at + 16).ok_or("truncated vertex")?;
        at += 24;
        mesh.vertices.push([x, y, z]);
    }
    let nt = u64_at(&bytes, at).ok_or("truncated triangle count")? as usize;
    at += 8;
    let need = at
        .checked_add(nt.checked_mul(12).ok_or("triangle count overflow")?)
        .ok_or("triangle buffer overflow")?;
    if need > bytes.len() {
        return Err("truncated triangles".into());
    }
    for _ in 0..nt {
        let a = u32_at(&bytes, at).ok_or("truncated triangle")?;
        let b = u32_at(&bytes, at + 4).ok_or("truncated triangle")?;
        let c = u32_at(&bytes, at + 8).ok_or("truncated triangle")?;
        at += 12;
        if a as usize >= nv || b as usize >= nv || c as usize >= nv {
            return Err("triangle index out of range".into());
        }
        mesh.triangles.push([a, b, c]);
    }
    let nf = u64_at(&bytes, at).ok_or("truncated face count")? as usize;
    at += 8;
    let need = at
        .checked_add(nf.checked_mul(8).ok_or("face count overflow")?)
        .ok_or("face buffer overflow")?;
    if need > bytes.len() {
        return Err("truncated faces".into());
    }
    for _ in 0..nf {
        mesh.face_counts
            .push(u64_at(&bytes, at).ok_or("truncated face count")?);
        at += 8;
    }
    Ok(mesh)
}

fn write_bin(path: &Path, mesh: &RefMesh) -> Result<(), String> {
    let mut bytes = Vec::with_capacity(
        8 + mesh.vertices.len() * 24
            + 8
            + mesh.triangles.len() * 12
            + 8
            + mesh.face_counts.len() * 8,
    );
    bytes.extend((mesh.vertices.len() as u64).to_le_bytes());
    for v in &mesh.vertices {
        for c in v {
            bytes.extend(c.to_le_bytes());
        }
    }
    bytes.extend((mesh.triangles.len() as u64).to_le_bytes());
    for t in &mesh.triangles {
        for i in t {
            bytes.extend(i.to_le_bytes());
        }
    }
    bytes.extend((mesh.face_counts.len() as u64).to_le_bytes());
    for c in &mesh.face_counts {
        bytes.extend(c.to_le_bytes());
    }
    fs::write(path, bytes).map_err(|e| format!("write {}: {e}", path.display()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_triangulations_with_uv_and_triangles() {
        let dir = std::env::temp_dir().join(format!("ocad-ref-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let path = dir.join("shape.brep");
        fs::write(
            &path,
            "Shape dump\nTriangulations 2\n\
             3 1 1 0 1e-15\n\
             0 0 0 1 0 0 0 1 0 0.1 0.2 0.3 0.4 0.5 0.6 1 2 3 \n\
             4 2 0 0 2e-15\n\
             0 0 0 1 0 0 1 1 0 0 1 0 1 2 3 1 3 4 \n",
        )
        .unwrap();
        let mesh = parse_brep(&path).unwrap();
        assert_eq!(mesh.vertices.len(), 7);
        assert_eq!(mesh.triangles.len(), 3);
        assert_eq!(mesh.face_counts, vec![1, 2]);
        assert_eq!(mesh.triangles[0], [0, 1, 2]);
        assert_eq!(mesh.triangles[1], [3, 4, 5]);
        assert_eq!(mesh.triangles[2], [3, 5, 6]);
        let cache = dir.join("mesh.bin");
        write_bin(&cache, &mesh).unwrap();
        let back = read_bin(&cache).unwrap();
        assert_eq!(back.vertices, mesh.vertices);
        assert_eq!(back.triangles, mesh.triangles);
        assert_eq!(back.face_counts, mesh.face_counts);
        let points = mesh.points();
        assert_eq!(points.len(), 7 + 3);
        let _ = fs::remove_dir_all(&dir);
    }
}
