//! The step-conformance binary mesh format: vertex coordinates, triangles,
//! and per-face triangle counts, all little-endian.

use std::fs;
use std::path::Path;

use crate::mesh_metrics::triangle_centroid;

#[derive(Debug, Default)]
pub(crate) struct MeshBin {
    pub(crate) vertices: Vec<[f64; 3]>,
    pub(crate) triangles: Vec<[u32; 3]>,
    pub(crate) face_counts: Vec<u64>,
}

impl MeshBin {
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
            points.push(triangle_centroid(a, b, c));
        }
        points
    }
}

pub(crate) fn write_mesh_bin(
    path: &Path,
    vertices: &[[f64; 3]],
    triangles: &[[u32; 3]],
    face_counts: &[u64],
) -> Result<(), String> {
    let capacity = 8
        + vertices.len().saturating_mul(24)
        + 8
        + triangles.len().saturating_mul(12)
        + 8
        + face_counts.len().saturating_mul(8);
    let mut bytes = Vec::with_capacity(capacity);
    bytes.extend((vertices.len() as u64).to_le_bytes());
    for v in vertices {
        for c in v {
            bytes.extend(c.to_le_bytes());
        }
    }
    bytes.extend((triangles.len() as u64).to_le_bytes());
    for t in triangles {
        for i in t {
            bytes.extend(i.to_le_bytes());
        }
    }
    bytes.extend((face_counts.len() as u64).to_le_bytes());
    for c in face_counts {
        bytes.extend(c.to_le_bytes());
    }
    fs::write(path, bytes).map_err(|e| format!("write {}: {e}", path.display()))
}

struct Cursor<'a> {
    bytes: &'a [u8],
    at: usize,
}

impl<'a> Cursor<'a> {
    fn take(&mut self, count: usize) -> Result<&'a [u8], String> {
        let end = self.at.checked_add(count).ok_or("mesh cache overflow")?;
        let slice = self.bytes.get(self.at..end).ok_or("truncated mesh cache")?;
        self.at = end;
        Ok(slice)
    }

    fn u64(&mut self) -> Result<u64, String> {
        let bytes: [u8; 8] = self
            .take(8)?
            .try_into()
            .map_err(|_| "truncated mesh cache")?;
        Ok(u64::from_le_bytes(bytes))
    }

    fn u32(&mut self) -> Result<u32, String> {
        let bytes: [u8; 4] = self
            .take(4)?
            .try_into()
            .map_err(|_| "truncated mesh cache")?;
        Ok(u32::from_le_bytes(bytes))
    }

    fn f64(&mut self) -> Result<f64, String> {
        let bytes: [u8; 8] = self
            .take(8)?
            .try_into()
            .map_err(|_| "truncated mesh cache")?;
        Ok(f64::from_le_bytes(bytes))
    }
}

pub(crate) fn read_mesh_bin(path: &Path) -> Result<MeshBin, String> {
    let bytes = fs::read(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    let mut cursor = Cursor {
        bytes: &bytes,
        at: 0,
    };
    let mut mesh = MeshBin::default();
    let nv = usize::try_from(cursor.u64()?).map_err(|_| "vertex count overflow")?;
    if nv > cursor.bytes.len().saturating_sub(cursor.at) / 24 {
        return Err("truncated vertices".into());
    }
    mesh.vertices.reserve(nv);
    for _ in 0..nv {
        let x = cursor.f64()?;
        let y = cursor.f64()?;
        let z = cursor.f64()?;
        mesh.vertices.push([x, y, z]);
    }
    let nt = usize::try_from(cursor.u64()?).map_err(|_| "triangle count overflow")?;
    if nt > cursor.bytes.len().saturating_sub(cursor.at) / 12 {
        return Err("truncated triangles".into());
    }
    mesh.triangles.reserve(nt);
    for _ in 0..nt {
        let a = cursor.u32()?;
        let b = cursor.u32()?;
        let c = cursor.u32()?;
        if a as usize >= nv || b as usize >= nv || c as usize >= nv {
            return Err("triangle index out of range".into());
        }
        mesh.triangles.push([a, b, c]);
    }
    let nf = usize::try_from(cursor.u64()?).map_err(|_| "face count overflow")?;
    if nf > cursor.bytes.len().saturating_sub(cursor.at) / 8 {
        return Err("truncated faces".into());
    }
    mesh.face_counts.reserve(nf);
    for _ in 0..nf {
        mesh.face_counts.push(cursor.u64()?);
    }
    Ok(mesh)
}
