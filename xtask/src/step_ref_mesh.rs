//! Reference meshes for parts without an exact truth document: build the
//! reference tool's mesh at a fine tolerance, cache it in the
//! step-conformance binary mesh format, and parse its ASCII shape dump.
//!
//! The reference tool's mesher coarsens a face's interior to twice its
//! tolerance by default, and only controls surface deflection on swept and
//! spline faces; a face whose tolerance reaches ~0.1 model units is then
//! meshed an order of magnitude coarser than the requested deflection. The
//! invocation therefore forces the face deflection to the requested value
//! and enables surface deflection control on every surface type, so the
//! reference mesh honors the tolerance it is named for. The cache name
//! carries a suffix so a cache built under the old invocation is never
//! mistaken for one built under this rule.
//!
//! The invocation knowledge reuses the DRAW environment helper from
//! `audit_step`; provenance and the tolerance convention live in
//! `docs/tech-selection.md`, TS-24.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

use crate::audit_step::{apply_occt_env, find_drawexe};
use crate::mesh_bin::{MeshBin, read_mesh_bin, write_mesh_bin};

const TOOL_TIMEOUT: Duration = Duration::from_secs(600);

pub(crate) fn load_or_build(
    part: &Path,
    cache_dir: &Path,
    occt_root: Option<&Path>,
    tolerance: f64,
    refresh: bool,
) -> Result<MeshBin, String> {
    fs::create_dir_all(cache_dir)
        .map_err(|e| format!("cannot create {}: {e}", cache_dir.display()))?;
    let stem = part
        .file_stem()
        .and_then(|s| s.to_str())
        .ok_or_else(|| format!("bad part stem {}", part.display()))?;
    let cache = cache_dir.join(format!("{stem}-{tolerance}-strict.bin"));
    if !refresh && cache.is_file() {
        if let Ok(mesh) = read_mesh_bin(&cache) {
            return Ok(mesh);
        }
    }
    let mesh = build_reference(part, occt_root, tolerance)?;
    write_mesh_bin(&cache, &mesh.vertices, &mesh.triangles, &mesh.face_counts)?;
    Ok(mesh)
}

struct RunDir(PathBuf);

impl RunDir {
    fn new(part: &Path) -> Result<Self, String> {
        let dir = std::env::temp_dir().join(format!(
            "ocad-ref-{}-{}",
            std::process::id(),
            part.file_stem().and_then(|s| s.to_str()).unwrap_or("part")
        ));
        fs::create_dir_all(&dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
        Ok(Self(dir))
    }

    fn path(&self) -> &Path {
        &self.0
    }
}

impl Drop for RunDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn tcl_path(p: &Path) -> Result<String, String> {
    let text = p.to_string_lossy().replace('\\', "/");
    if text.contains('}') || text.contains('\n') || text.contains('\r') {
        return Err(format!(
            "path cannot be quoted in the run script: {}",
            p.display()
        ));
    }
    Ok(format!("{{{text}}}"))
}

fn reference_script(part: &Path, tolerance: f64, brep: &Path) -> Result<String, String> {
    Ok(format!(
        "pload ALL\nstepread {} st *\ntpcompound res\nincmesh res {} -force_face_def 1 -surf_def_all 1\nwritebrep res {} -triangles 1\nputs REF_DONE\nexit\n",
        tcl_path(part)?,
        tolerance,
        tcl_path(brep)?
    ))
}

fn build_reference(
    part: &Path,
    occt_root: Option<&Path>,
    tolerance: f64,
) -> Result<MeshBin, String> {
    let root = resolve_occt_root(occt_root).ok_or_else(|| {
        "no reference tool root: set OCAD_OCCT_ROOT or pass --occt-root".to_string()
    })?;
    let drawexe = find_drawexe(&root).ok_or_else(|| {
        format!(
            "reference tool executable not found under {}",
            root.display()
        )
    })?;
    let run = RunDir::new(part)?;
    let run_dir = run.path();
    let script_path = run_dir.join("run.tcl");
    let brep_path = run_dir.join("shape.brep");
    let log_path = run_dir.join("log.txt");
    let script = reference_script(part, tolerance, &brep_path)?;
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
                    return Err(format!("reference tool failed ({status}): {tail}"));
                }
                break;
            }
            Ok(None) => {
                if Instant::now() > deadline {
                    let _ = child.kill();
                    let _ = child.wait();
                    return Err("reference tool timed out".into());
                }
                std::thread::sleep(Duration::from_millis(50));
            }
            Err(e) => return Err(format!("wait for reference tool: {e}")),
        }
    }
    let text = fs::read_to_string(&log_path).unwrap_or_default();
    if !text.lines().any(|l| l.trim() == "REF_DONE") {
        return Err("reference tool did not complete its mesh export".into());
    }
    parse_brep(&brep_path)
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

fn next_token<'a>(
    tokens: &mut std::str::SplitWhitespace<'a>,
    index: usize,
    what: &str,
) -> Result<&'a str, String> {
    tokens
        .next()
        .ok_or_else(|| format!("triangulation {index}: missing {what}"))
}

fn next_f64(
    tokens: &mut std::str::SplitWhitespace<'_>,
    index: usize,
    what: &str,
) -> Result<f64, String> {
    next_token(tokens, index, what)?
        .parse()
        .map_err(|_| format!("triangulation {index}: bad {what}"))
}

fn skip_tokens(
    tokens: &mut std::str::SplitWhitespace<'_>,
    index: usize,
    count: usize,
    what: &str,
) -> Result<(), String> {
    for _ in 0..count {
        next_token(tokens, index, what)?;
    }
    Ok(())
}

fn parse_brep(path: &Path) -> Result<MeshBin, String> {
    let text = fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    let mut lines = text.lines();
    let mut count = None;
    for line in lines.by_ref() {
        if let Some(rest) = line.trim().strip_prefix("Triangulations ") {
            count = Some(
                rest.trim()
                    .parse::<usize>()
                    .map_err(|_| format!("bad triangulation count in {}", path.display()))?,
            );
            break;
        }
    }
    let count = count.ok_or_else(|| format!("no triangulations in {}", path.display()))?;
    let mut mesh = MeshBin::default();
    let mut base = 0u32;
    for index in 0..count {
        let header = lines
            .next()
            .ok_or_else(|| format!("triangulation {index}: missing header"))?;
        let fields: Vec<&str> = header.split_whitespace().collect();
        if fields.len() < 4 {
            return Err(format!("triangulation {index}: bad header '{header}'"));
        }
        let nodes: usize = fields[0]
            .parse()
            .map_err(|_| format!("triangulation {index}: bad node count"))?;
        let tris: usize = fields[1]
            .parse()
            .map_err(|_| format!("triangulation {index}: bad triangle count"))?;
        let has_uv = fields[2] == "1";
        let has_normals = fields[3] == "1";
        let data = lines
            .next()
            .ok_or_else(|| format!("triangulation {index}: missing data"))?;
        let mut tokens = data.split_whitespace();
        for _ in 0..nodes {
            let x = next_f64(&mut tokens, index, "node coordinate")?;
            let y = next_f64(&mut tokens, index, "node coordinate")?;
            let z = next_f64(&mut tokens, index, "node coordinate")?;
            mesh.vertices.push([x, y, z]);
        }
        if has_uv {
            skip_tokens(&mut tokens, index, 2 * nodes, "uv coordinate")?;
        }
        for _ in 0..tris {
            let mut tri = [0u32; 3];
            for item in &mut tri {
                let raw = next_token(&mut tokens, index, "corner index")?
                    .parse::<i64>()
                    .map_err(|_| format!("triangulation {index}: bad corner index"))?;
                if raw <= 0 || raw as usize > nodes {
                    return Err(format!(
                        "triangulation {index}: corner index {raw} out of range 1..={nodes}"
                    ));
                }
                *item = base
                    .checked_add(raw as u32 - 1)
                    .ok_or_else(|| "reference mesh vertex count overflow".to_string())?;
            }
            mesh.triangles.push(tri);
        }
        if has_normals {
            skip_tokens(&mut tokens, index, 3 * nodes, "normal coordinate")?;
        }
        mesh.face_counts.push(tris as u64);
        base = base
            .checked_add(nodes as u32)
            .ok_or_else(|| "reference mesh vertex count overflow".to_string())?;
    }
    Ok(mesh)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reference_script_forces_the_requested_deflection_on_every_face() {
        let script =
            reference_script(Path::new("/tmp/a.stp"), 0.001, Path::new("/tmp/b.brep")).unwrap();
        assert!(script.contains("stepread {/tmp/a.stp} st *"));
        assert!(script.contains("incmesh res 0.001 -force_face_def 1 -surf_def_all 1"));
        assert!(script.contains("writebrep res {/tmp/b.brep} -triangles 1"));
        assert!(
            reference_script(Path::new("/tmp/a}.stp"), 0.001, Path::new("/tmp/b.brep")).is_err()
        );
    }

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
        write_mesh_bin(&cache, &mesh.vertices, &mesh.triangles, &mesh.face_counts).unwrap();
        let back = read_mesh_bin(&cache).unwrap();
        assert_eq!(back.vertices, mesh.vertices);
        assert_eq!(back.triangles, mesh.triangles);
        assert_eq!(back.face_counts, mesh.face_counts);
        assert_eq!(mesh.points().len(), 7 + 3);
        let _ = fs::remove_dir_all(&dir);
    }
}
