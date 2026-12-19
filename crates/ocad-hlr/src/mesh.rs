//! Tessellation-based hidden-line path (E-08 fast version).
//!
//! The fast path uses the body's tessellation only: edge polylines and the
//! triangle mesh's corner normals produce the strokes, and the mesh's
//! triangles hide them by ray tests against a projected-triangle grid. The
//! mechanism follows the fast-polygon references recorded in
//! docs/competitor-survey.md §7 (triangle-normal silhouette segments, screen
//! grid candidates, ray-triangle occlusion with own-face skins).

use std::collections::BTreeMap;

use nalgebra::{Point3, Vector3};
use ocad_brep::Body;
use ocad_math::Rigid3;
use ocad_tess::{
    BodyMesh, CancelToken, EdgeClass, TessError, TessellationParams, tessellate_body_cancellable,
};
use ocad_topo::FaceId;

use crate::body::{HlrLinesError, exact_edge_curve, exact_mesh_silhouette_curve, silhouette_view};
use crate::hidden::{
    HlrCurve, HlrError, HlrLineKind, HlrParams, HlrPlacedBody, HlrSource, HlrStats, HlrStroke,
    HlrView, HlrVisibility, VisibilityOracle, hidden_lines_with_oracle, placement_local_point,
    validate_params, validate_placement,
};

/// Extracts visible and hidden drawing curves of `body` from its
/// tessellation for `view`.
///
/// Edges come from the tessellation's edge polylines. Silhouettes are the
/// mesh segments where triangle corner normals turn from facing the viewer
/// to facing away, chained per face. Visibility is decided by ray tests
/// against the mesh triangles through a projected-triangle grid; own-face
/// triangles within a tessellation-deflection skin are ignored. This path
/// carries mesh deflection as its accuracy bound rather than the exact
/// B-rep ray precision of [`crate::hlr_lines`].
///
/// # Errors
/// [`HlrLinesError`] for invalid parameters, cancelled runs, or missing
/// geometry.
pub fn hlr_mesh_lines(
    body: &Body,
    view: &HlrView,
    tessellation: &TessellationParams,
    params: &HlrParams,
    cancel: &CancelToken,
) -> Result<Vec<HlrCurve>, HlrLinesError> {
    hlr_mesh_scene_lines(
        &[HlrPlacedBody {
            body,
            placement: Rigid3::identity(),
        }],
        view,
        tessellation,
        params,
        cancel,
    )
}

/// Extracts visible and hidden drawing curves of a placed scene from its
/// tessellation.
///
/// Each body is tessellated and placed into world coordinates, then edge
/// polylines, mesh silhouettes and mesh triangles from all placed bodies
/// enter the shared hidden-line classifier. Output curve points are in world
/// coordinates and `body` indexes the input slice.
///
/// # Errors
/// [`HlrLinesError`] for invalid parameters, placements, cancelled runs, or
/// missing geometry.
pub fn hlr_mesh_scene_lines(
    bodies: &[HlrPlacedBody<'_>],
    view: &HlrView,
    tessellation: &TessellationParams,
    params: &HlrParams,
    cancel: &CancelToken,
) -> Result<Vec<HlrCurve>, HlrLinesError> {
    hlr_mesh_scene_lines_with_stats(bodies, view, tessellation, params, cancel)
        .map(|(curves, _)| curves)
}

/// Extracts a placed scene's mesh hidden lines and returns run counters.
///
/// # Errors
/// [`HlrLinesError`] for invalid parameters, placements, cancelled runs,
/// missing geometry or an exceeded budget.
pub fn hlr_mesh_scene_lines_with_stats(
    bodies: &[HlrPlacedBody<'_>],
    view: &HlrView,
    tessellation: &TessellationParams,
    params: &HlrParams,
    cancel: &CancelToken,
) -> Result<(Vec<HlrCurve>, HlrStats), HlrLinesError> {
    validate_params(params).map_err(HlrLinesError::Hlr)?;
    for placed in bodies {
        validate_placement(&placed.placement, params).map_err(HlrLinesError::Hlr)?;
    }
    let mut meshes = Vec::with_capacity(bodies.len());
    let mut strokes = Vec::new();
    for (index, placed) in bodies.iter().enumerate() {
        let mesh = tessellate_body_cancellable(placed.body, tessellation, cancel)?;
        let placed_mesh = place_mesh(&mesh, &placed.placement);
        strokes.extend(mesh_strokes(
            placed.body,
            &placed.placement,
            &placed_mesh,
            index,
            view,
            tessellation,
            params,
            cancel,
        )?);
        meshes.push(placed_mesh);
    }
    let oracle = MeshOracle::new(&meshes, view, tessellation, params, cancel)?;
    let body_refs: Vec<&Body> = bodies.iter().map(|placed| placed.body).collect();
    let mut stats = HlrStats::default();
    let curves = hidden_lines_with_oracle(&body_refs, &oracle, view, &strokes, params, &mut stats)?;
    Ok((curves, stats))
}

fn place_mesh(mesh: &BodyMesh, placement: &Rigid3) -> BodyMesh {
    let mut out = mesh.clone();
    for vertex in &mut out.vertices {
        let point = placement.apply_point(Point3::new(vertex[0], vertex[1], vertex[2]));
        *vertex = [point.x, point.y, point.z];
    }
    for normals in &mut out.normals {
        for normal in normals {
            let vector = placement.apply_vector(Vector3::new(normal[0], normal[1], normal[2]));
            *normal = [vector.x, vector.y, vector.z];
        }
    }
    for line in &mut out.edges {
        for point in &mut line.points {
            let placed = placement.apply_point(Point3::new(point[0], point[1], point[2]));
            *point = [placed.x, placed.y, placed.z];
        }
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn mesh_strokes(
    body_ref: &Body,
    placement: &Rigid3,
    mesh: &BodyMesh,
    body: usize,
    view: &HlrView,
    tessellation: &TessellationParams,
    params: &HlrParams,
    cancel: &CancelToken,
) -> Result<Vec<HlrStroke>, HlrLinesError> {
    let mut strokes = Vec::new();
    for line in &mesh.edges {
        if cancel.is_canceled() {
            return Err(HlrLinesError::Tess(TessError::Canceled));
        }
        let kind = match line.class {
            EdgeClass::Seam => continue,
            EdgeClass::Smooth => HlrLineKind::Smooth,
            EdgeClass::Boundary | EdgeClass::Sharp => HlrLineKind::Sharp,
        };
        if line.points.len() < 2 {
            continue;
        }
        let points: Vec<Point3<f64>> = line
            .points
            .iter()
            .map(|p| Point3::new(p[0], p[1], p[2]))
            .collect();
        let closed = (points[0] - points[points.len() - 1]).norm() <= params.tolerance;
        let exact = body_ref.edge(line.edge).ok().and_then(|geometry| {
            exact_edge_curve(&geometry.curve.transformed(placement), geometry.range)
        });
        strokes.push(HlrStroke {
            body,
            source: HlrSource::Edge(line.edge),
            kind,
            points,
            closed,
            exact,
        });
    }
    let local_view = silhouette_view(view, placement);
    let contour_tolerance =
        4.0 * tessellation.linear_deflection + params.tolerance.max(params.tolerances.linear);
    for face_range in &mesh.faces {
        if cancel.is_canceled() {
            return Err(HlrLinesError::Tess(TessError::Canceled));
        }
        let segments = face_contours(mesh, face_range.start, face_range.count, view, params)?;
        let merge = params
            .tolerance
            .max(tessellation.linear_deflection)
            .max(1.0e-12);
        for chain in chain_segments(segments, merge) {
            if chain.len() < 2 {
                continue;
            }
            let closed = (chain[0] - chain[chain.len() - 1]).norm() <= merge;
            let exact = local_view.as_ref().and_then(|local_view| {
                let surface = &body_ref.face(face_range.face).ok()?.surface;
                let local_points: Vec<Point3<f64>> = chain
                    .iter()
                    .map(|point| placement_local_point(placement, *point))
                    .collect();
                exact_mesh_silhouette_curve(
                    surface,
                    local_view,
                    &local_points,
                    closed,
                    placement,
                    contour_tolerance,
                )
            });
            strokes.push(HlrStroke {
                body,
                source: HlrSource::Face(face_range.face),
                kind: HlrLineKind::Outline,
                points: chain,
                closed,
                exact,
            });
        }
    }
    Ok(strokes)
}

/// The silhouette segments of one face's triangles: where the corner
/// normals' view sign changes across a triangle.
fn face_contours(
    mesh: &BodyMesh,
    start: usize,
    count: usize,
    view: &HlrView,
    params: &HlrParams,
) -> Result<Vec<[Point3<f64>; 2]>, HlrLinesError> {
    let mut out = Vec::new();
    let grazed = params.tolerances.angular.max(1.0e-12);
    let merge = params.tolerance.max(1.0e-12);
    let end = start.saturating_add(count).min(mesh.triangles.len());
    for index in start..end {
        let Some(normals) = mesh.normals.get(index) else {
            continue;
        };
        let Some(tri) = mesh.triangles.get(index) else {
            continue;
        };
        let mut points = [Point3::origin(); 3];
        let mut ok = true;
        for (k, &vertex) in tri.iter().enumerate() {
            let Some(position) = mesh.vertices.get(vertex as usize) else {
                ok = false;
                break;
            };
            points[k] = Point3::new(position[0], position[1], position[2]);
        }
        if !ok {
            continue;
        }
        let mut signs = [0i32; 3];
        let mut dots = [0.0f64; 3];
        for k in 0..3 {
            let Some(direction) = view.toward_eye(points[k]) else {
                ok = false;
                break;
            };
            let normal = Vector3::new(normals[k][0], normals[k][1], normals[k][2]);
            dots[k] = normal.dot(&direction);
            signs[k] = if dots[k] > grazed {
                1
            } else if dots[k] < -grazed {
                -1
            } else {
                0
            };
        }
        if !ok || signs == [0, 0, 0] {
            continue;
        }
        let mut ends: Vec<Point3<f64>> = Vec::new();
        for (i, j) in [(0usize, 1usize), (1, 2), (2, 0)] {
            if signs[i] * signs[j] < 0 {
                let denominator = dots[i] - dots[j];
                if denominator.abs() > 1.0e-300 {
                    let f = (dots[i] / denominator).clamp(0.0, 1.0);
                    ends.push(points[i] + (points[j] - points[i]) * f);
                }
            }
        }
        for k in 0..3 {
            if signs[k] == 0 {
                ends.push(points[k]);
            }
        }
        let mut unique: Vec<Point3<f64>> = Vec::new();
        for p in ends {
            if !unique.iter().any(|q| (p - q).norm() <= merge) {
                unique.push(p);
            }
        }
        if unique.len() < 2 {
            continue;
        }
        let mut best = (unique[0], unique[1]);
        let mut best_len = (best.0 - best.1).norm();
        for i in 0..unique.len() {
            for j in i + 1..unique.len() {
                let len = (unique[i] - unique[j]).norm();
                if len > best_len {
                    best_len = len;
                    best = (unique[i], unique[j]);
                }
            }
        }
        if best_len > merge {
            out.push([best.0, best.1]);
        }
    }
    Ok(out)
}

type Key = (i64, i64, i64);

fn chain_segments(segments: Vec<[Point3<f64>; 2]>, tolerance: f64) -> Vec<Vec<Point3<f64>>> {
    if segments.is_empty() {
        return Vec::new();
    }
    let cell = tolerance.max(1.0e-12);
    let key = |p: Point3<f64>| -> Key {
        (
            (p.x / cell).round() as i64,
            (p.y / cell).round() as i64,
            (p.z / cell).round() as i64,
        )
    };
    let mut buckets: BTreeMap<Key, Vec<(usize, usize)>> = BTreeMap::new();
    for (index, seg) in segments.iter().enumerate() {
        for (end, point) in [(0usize, seg[0]), (1usize, seg[1])] {
            buckets.entry(key(point)).or_default().push((index, end));
        }
    }
    let find = |point: Point3<f64>, used: &[bool]| -> Option<(usize, usize)> {
        let (kx, ky, kz) = key(point);
        let mut best: Option<(usize, usize, f64)> = None;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let Some(entries) = buckets.get(&(kx + dx, ky + dy, kz + dz)) else {
                        continue;
                    };
                    for &(index, end) in entries {
                        if used[index] {
                            continue;
                        }
                        let q = segments[index][end];
                        let distance = (q - point).norm();
                        if distance <= tolerance {
                            let better = match best {
                                None => true,
                                Some((bi, be, bd)) => (index, end) < (bi, be) || (distance < bd),
                            };
                            if better {
                                best = Some((index, end, distance));
                            }
                        }
                    }
                }
            }
        }
        best.map(|(index, end, _)| (index, end))
    };
    let mut used = vec![false; segments.len()];
    let mut chains = Vec::new();
    for start in 0..segments.len() {
        if used[start] {
            continue;
        }
        used[start] = true;
        let mut chain = vec![segments[start][0], segments[start][1]];
        while let Some(&tail) = chain.last() {
            let Some((index, end)) = find(tail, &used) else {
                break;
            };
            used[index] = true;
            let next = segments[index][1 - end];
            chain.push(next);
        }
        while let Some(&head) = chain.first() {
            let Some((index, end)) = find(head, &used) else {
                break;
            };
            used[index] = true;
            let prev = segments[index][1 - end];
            chain.insert(0, prev);
        }
        chains.push(chain);
    }
    chains
}

struct MeshTriangle {
    points: [Point3<f64>; 3],
    face: FaceId,
    body: usize,
}

struct Grid {
    lo: [f64; 2],
    hi: [f64; 2],
    cell: [f64; 2],
    nx: usize,
    ny: usize,
    cells: Vec<Vec<u32>>,
}

impl Grid {
    fn empty() -> Self {
        Self {
            lo: [0.0, 0.0],
            hi: [0.0, 0.0],
            cell: [1.0, 1.0],
            nx: 0,
            ny: 0,
            cells: Vec::new(),
        }
    }

    fn build(view: &HlrView, triangles: &[MeshTriangle]) -> Option<Self> {
        let mut lo = [f64::INFINITY; 2];
        let mut hi = [f64::NEG_INFINITY; 2];
        let mut projected = Vec::with_capacity(triangles.len());
        for (index, tri) in triangles.iter().enumerate() {
            let mut box_lo = [f64::INFINITY; 2];
            let mut box_hi = [f64::NEG_INFINITY; 2];
            let mut ok = true;
            for p in tri.points {
                let Some(q) = view.project(p) else {
                    ok = false;
                    break;
                };
                for k in 0..2 {
                    box_lo[k] = box_lo[k].min(q[k]);
                    box_hi[k] = box_hi[k].max(q[k]);
                }
            }
            if !ok {
                continue;
            }
            for k in 0..2 {
                lo[k] = lo[k].min(box_lo[k]);
                hi[k] = hi[k].max(box_hi[k]);
            }
            projected.push((index, box_lo, box_hi));
        }
        if projected.is_empty() {
            return None;
        }
        for k in 0..2 {
            if hi[k] <= lo[k] {
                hi[k] = lo[k] + 1.0;
            }
        }
        let count = triangles.len().max(1) as f64;
        let wanted = (count / 8.0).clamp(96.0 * 96.0, 1024.0 * 1024.0);
        let area = (hi[0] - lo[0]) * (hi[1] - lo[1]);
        let side = (area / wanted).sqrt().max(1.0e-12);
        let nx = (((hi[0] - lo[0]) / side).ceil() as usize).clamp(1, 512);
        let ny = (((hi[1] - lo[1]) / side).ceil() as usize).clamp(1, 512);
        let cell = [
            ((hi[0] - lo[0]) / nx as f64).max(1.0e-12),
            ((hi[1] - lo[1]) / ny as f64).max(1.0e-12),
        ];
        let at = |p: [f64; 2]| -> (usize, usize) {
            (
                (((p[0] - lo[0]) / cell[0]).floor() as i64).clamp(0, nx as i64 - 1) as usize,
                (((p[1] - lo[1]) / cell[1]).floor() as i64).clamp(0, ny as i64 - 1) as usize,
            )
        };
        let mut cells = vec![Vec::new(); nx * ny];
        for &(index, box_lo, box_hi) in &projected {
            let (i0, j0) = at(box_lo);
            let (i1, j1) = at(box_hi);
            for j in j0..=j1 {
                for i in i0..=i1 {
                    cells[j * nx + i].push(index as u32);
                }
            }
        }
        Some(Self {
            lo,
            hi,
            cell,
            nx,
            ny,
            cells,
        })
    }

    fn candidates(&self, q: [f64; 2]) -> &[u32] {
        if self.nx == 0 || self.ny == 0 {
            return &[];
        }
        if q[0] < self.lo[0] || q[0] > self.hi[0] || q[1] < self.lo[1] || q[1] > self.hi[1] {
            return &[];
        }
        let i = (((q[0] - self.lo[0]) / self.cell[0]).floor() as i64).clamp(0, self.nx as i64 - 1)
            as usize;
        let j = (((q[1] - self.lo[1]) / self.cell[1]).floor() as i64).clamp(0, self.ny as i64 - 1)
            as usize;
        &self.cells[j * self.nx + i]
    }
}

struct MeshOracle {
    triangles: Vec<MeshTriangle>,
    grid: Grid,
    skin_own: f64,
    skin_tri: f64,
}

impl MeshOracle {
    fn new(
        meshes: &[BodyMesh],
        view: &HlrView,
        tessellation: &TessellationParams,
        params: &HlrParams,
        cancel: &CancelToken,
    ) -> Result<Self, HlrLinesError> {
        let total: usize = meshes.iter().map(|mesh| mesh.triangles.len()).sum();
        let mut triangles = Vec::with_capacity(total);
        for (body, mesh) in meshes.iter().enumerate() {
            let mut face_of = vec![FaceId(0); mesh.triangles.len()];
            for range in &mesh.faces {
                let end = range.start.saturating_add(range.count).min(face_of.len());
                if let Some(slice) = face_of.get_mut(range.start..end) {
                    slice.fill(range.face);
                }
            }
            for (index, tri) in mesh.triangles.iter().enumerate() {
                if cancel.is_canceled() {
                    return Err(HlrLinesError::Tess(TessError::Canceled));
                }
                let mut points = [Point3::origin(); 3];
                let mut ok = true;
                for (k, &vertex) in tri.iter().enumerate() {
                    let Some(position) = mesh.vertices.get(vertex as usize) else {
                        ok = false;
                        break;
                    };
                    points[k] = Point3::new(position[0], position[1], position[2]);
                }
                if ok {
                    triangles.push(MeshTriangle {
                        points,
                        face: face_of[index],
                        body,
                    });
                }
            }
        }
        let grid = Grid::build(view, &triangles).unwrap_or_else(Grid::empty);
        let tol = params.tolerance.max(params.tolerances.linear);
        let deflection = tessellation.linear_deflection.max(0.0);
        Ok(Self {
            triangles,
            grid,
            skin_own: 20.0 * deflection + tol,
            skin_tri: 2.0 * deflection + tol,
        })
    }
}

impl VisibilityOracle for MeshOracle {
    fn visibility(
        &self,
        body: usize,
        own_faces: &[FaceId],
        _kind: HlrLineKind,
        p: Point3<f64>,
        view: &HlrView,
        params: &HlrParams,
        stats: &mut HlrStats,
    ) -> Result<HlrVisibility, HlrError> {
        stats.rays += 1;
        if stats.rays > params.max_rays {
            return Err(HlrError::Budget("visibility rays"));
        }
        let Some(direction) = view.toward_eye(p) else {
            return Ok(HlrVisibility::Uncertain);
        };
        let Some(q) = view.project(p) else {
            return Ok(HlrVisibility::Uncertain);
        };
        for &index in self.grid.candidates(q) {
            let Some(tri) = self.triangles.get(index as usize) else {
                continue;
            };
            stats.surface_tests += 1;
            let own = tri.body == body && own_faces.contains(&tri.face);
            let skin = if own { self.skin_own } else { self.skin_tri };
            if ray_triangle(p, direction, &tri.points, skin) {
                return Ok(HlrVisibility::Hidden);
            }
        }
        Ok(HlrVisibility::Visible)
    }
}

fn ray_triangle(
    origin: Point3<f64>,
    direction: Vector3<f64>,
    points: &[Point3<f64>; 3],
    near: f64,
) -> bool {
    let [a, b, c] = *points;
    let e1 = b - a;
    let e2 = c - a;
    let pvec = direction.cross(&e2);
    let det = e1.dot(&pvec);
    let scale = e1.norm() * e2.norm();
    if det.abs() <= 1.0e-12 * scale {
        return false;
    }
    let inv = 1.0 / det;
    let s = origin - a;
    let u = s.dot(&pvec) * inv;
    if !(-1.0e-12..=1.0 + 1.0e-12).contains(&u) {
        return false;
    }
    let qvec = s.cross(&e1);
    let v = direction.dot(&qvec) * inv;
    if v < -1.0e-12 || u + v > 1.0 + 1.0e-12 {
        return false;
    }
    let t = e2.dot(&qvec) * inv;
    t > near
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::body::hlr_lines;
    use ocad_build::prim;

    fn oblique_view() -> HlrView {
        HlrView::parallel(Vector3::new(-1.0, -1.0, -1.0), Vector3::z()).unwrap()
    }

    #[test]
    fn mesh_box_oblique_matches_exact_visibility_counts() {
        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = oblique_view();
        let tess = TessellationParams::new(0.01, 0.5);
        let params = HlrParams::new(1.0e-4);
        let mesh_curves =
            hlr_mesh_lines(&body, &view, &tess, &params, &CancelToken::new()).unwrap();
        let exact_curves = hlr_lines(&body, &view, &params, &CancelToken::new()).unwrap();
        let count = |curves: &[HlrCurve], visibility| {
            curves.iter().filter(|c| c.visibility == visibility).count()
        };
        assert_eq!(
            count(&mesh_curves, HlrVisibility::Visible),
            count(&exact_curves, HlrVisibility::Visible),
            "mesh and exact visible counts differ"
        );
        assert_eq!(
            count(&mesh_curves, HlrVisibility::Hidden),
            count(&exact_curves, HlrVisibility::Hidden),
            "mesh and exact hidden counts differ"
        );
    }

    #[test]
    fn mesh_cylinder_side_view_has_silhouette_outlines() {
        let body = prim::cylinder_solid(1.0, 2.0).unwrap();
        let view = HlrView::parallel(Vector3::new(0.0, -1.0, 0.0), Vector3::z()).unwrap();
        let tess = TessellationParams::new(0.02, 0.3);
        let curves = hlr_mesh_lines(
            &body,
            &view,
            &tess,
            &HlrParams::new(1.0e-3),
            &CancelToken::new(),
        )
        .unwrap();
        let outlines: Vec<_> = curves
            .iter()
            .filter(|c| c.kind == HlrLineKind::Outline)
            .collect();
        assert!(!outlines.is_empty(), "mesh cylinder outline missing");
        for curve in &outlines {
            for &[x, _, z] in &curve.points {
                assert!((x.abs() - 1.0).abs() < 0.05, "mesh outline off radius: {x}");
                assert!((-0.05..=2.05).contains(&z), "mesh outline off height: {z}");
            }
        }
        assert!(
            outlines
                .iter()
                .any(|c| c.visibility == HlrVisibility::Visible)
        );
    }

    #[test]
    fn mesh_perspective_box_keeps_visible_and_hidden_sides() {
        let body = prim::box_solid([-0.5, -0.5, -0.5], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::perspective(Point3::new(3.0, 2.0, 4.0), Point3::origin(), Vector3::z())
            .unwrap();
        let tess = TessellationParams::new(0.01, 0.5);
        let curves = hlr_mesh_lines(
            &body,
            &view,
            &tess,
            &HlrParams::new(1.0e-4),
            &CancelToken::new(),
        )
        .unwrap();
        let hidden = curves
            .iter()
            .filter(|c| c.visibility == HlrVisibility::Hidden)
            .count();
        let visible = curves
            .iter()
            .filter(|c| c.visibility == HlrVisibility::Visible)
            .count();
        assert_eq!(hidden, 3);
        assert_eq!(visible, 9);
    }

    #[test]
    fn mesh_scene_hides_the_rear_body() {
        let front = prim::box_solid([-1.0, -1.0, 2.0], 4.0, 4.0, 1.0).unwrap();
        let rear = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::parallel(Vector3::new(0.0, 0.0, -1.0), Vector3::y()).unwrap();
        let tess = TessellationParams::new(0.05, 0.5);
        let curves = hlr_mesh_scene_lines(
            &[
                HlrPlacedBody {
                    body: &front,
                    placement: Rigid3::identity(),
                },
                HlrPlacedBody {
                    body: &rear,
                    placement: Rigid3::identity(),
                },
            ],
            &view,
            &tess,
            &HlrParams::new(1.0e-4),
            &CancelToken::new(),
        )
        .unwrap();
        let rear_curves: Vec<_> = curves.iter().filter(|c| c.body == 1).collect();
        assert!(!rear_curves.is_empty(), "mesh rear body curves missing");
        assert!(
            rear_curves
                .iter()
                .all(|c| c.visibility == HlrVisibility::Hidden),
            "mesh rear body must be hidden by the front body"
        );
        assert!(curves.iter().any(|c| c.body == 0));
    }

    #[test]
    fn mesh_scene_places_a_rotated_box() {
        let body = prim::box_solid([-0.5, -0.5, -0.5], 1.0, 1.0, 1.0).unwrap();
        let angle = std::f64::consts::FRAC_PI_2;
        let (s, c) = (angle.sin(), angle.cos());
        let rotation = nalgebra::Matrix3::new(c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0);
        let placement = Rigid3::new(rotation, Vector3::new(10.0, 0.0, 0.0));
        let view = HlrView::parallel(Vector3::new(-1.0, -1.0, -1.0), Vector3::z()).unwrap();
        let curves = hlr_mesh_scene_lines(
            &[HlrPlacedBody {
                body: &body,
                placement,
            }],
            &view,
            &TessellationParams::new(0.02, 0.5),
            &HlrParams::new(1.0e-4),
            &CancelToken::new(),
        )
        .unwrap();
        assert!(curves.iter().all(|c| c.points.iter().all(|p| {
            (9.5..=10.5).contains(&p[0])
                && (-0.5 - 1.0e-6..=0.5 + 1.0e-6).contains(&p[1])
                && (-0.5 - 1.0e-6..=0.5 + 1.0e-6).contains(&p[2])
        })));
        assert_eq!(
            curves
                .iter()
                .filter(|c| c.visibility == HlrVisibility::Visible)
                .count(),
            9
        );
        assert_eq!(
            curves
                .iter()
                .filter(|c| c.visibility == HlrVisibility::Hidden)
                .count(),
            3
        );
    }

    #[test]
    fn mesh_edges_and_cylinder_outlines_carry_exact_shapes() {
        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = oblique_view();
        let tess = TessellationParams::new(0.01, 0.5);
        let params = HlrParams::new(1.0e-4);
        let curves = hlr_mesh_lines(&body, &view, &tess, &params, &CancelToken::new()).unwrap();
        assert!(!curves.is_empty());
        for curve in &curves {
            assert!(
                matches!(curve.shape, crate::HlrCurveShape::Line { .. }),
                "mesh box edge must report an exact line: {:?}",
                curve.shape
            );
        }

        let body = prim::cylinder_solid(1.0, 2.0).unwrap();
        let view = HlrView::parallel(Vector3::new(0.0, -1.0, 0.0), Vector3::z()).unwrap();
        let tess = TessellationParams::new(0.02, 0.3);
        let curves = hlr_mesh_lines(
            &body,
            &view,
            &tess,
            &HlrParams::new(1.0e-3),
            &CancelToken::new(),
        )
        .unwrap();
        let outlines: Vec<_> = curves
            .iter()
            .filter(|c| c.kind == HlrLineKind::Outline)
            .collect();
        assert!(!outlines.is_empty(), "mesh cylinder outline missing");
        for curve in &outlines {
            let crate::HlrCurveShape::Line { start, end } = curve.shape else {
                panic!(
                    "mesh cylinder generator must report an exact line: {:?}",
                    curve.shape
                );
            };
            assert!((start[0].abs() - 1.0).abs() < 1.0e-6);
            assert!(((end[1] - start[1]).abs() - 2.0).abs() < 1.0e-6);
            for point in &curve.points {
                assert!((point[0].abs() - 1.0).abs() < 1.0e-6);
            }
        }
    }

    #[test]
    fn mesh_perspective_cylinder_caps_report_projective_conics() {
        let body = prim::cylinder_solid(1.0, 2.0).unwrap();
        let view = HlrView::perspective(
            Point3::new(3.0, 2.0, 4.0),
            Point3::new(0.0, 0.0, 1.0),
            Vector3::z(),
        )
        .unwrap();
        let tess = TessellationParams::new(0.02, 0.3);
        let curves = hlr_mesh_lines(
            &body,
            &view,
            &tess,
            &HlrParams::new(1.0e-3),
            &CancelToken::new(),
        )
        .unwrap();
        assert!(
            curves
                .iter()
                .any(|curve| matches!(curve.shape, crate::HlrCurveShape::ProjectiveConic { .. })),
            "mesh perspective cylinder cap must report a projective conic: {:?}",
            curves
                .iter()
                .map(|c| (c.kind, c.visibility, c.shape))
                .collect::<Vec<_>>()
        );
    }

    #[test]
    fn mesh_sphere_patch_outline_reports_an_exact_arc_shape() {
        let mut b = ocad_build::BodyBuilder::new();
        let v = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let circle =
            ocad_geom::Circle3::try_new(Point3::origin(), Vector3::x(), Vector3::y(), 1.0).unwrap();
        let edge = b
            .add_edge(
                ocad_brep::Curve3::Circle(circle),
                (0.0, std::f64::consts::TAU),
                v,
                v,
                &ocad_math::Tolerances::spike(),
            )
            .unwrap();
        let sphere = ocad_geom::Sphere::try_new(
            Point3::origin(),
            Vector3::x(),
            Vector3::y(),
            Vector3::z(),
            1.0,
        )
        .unwrap();
        b.add_face(
            ocad_brep::Surface::Sphere(sphere),
            true,
            vec![ocad_topo::Loop {
                uses: vec![ocad_topo::EdgeUse {
                    edge,
                    sense: ocad_topo::Sense::Forward,
                }],
            }],
            &ocad_math::Tolerances::spike(),
        )
        .unwrap();
        let body = b.build();
        let view = HlrView::parallel(Vector3::new(-1.0, -2.0, -3.0), Vector3::z()).unwrap();
        let curves = hlr_mesh_lines(
            &body,
            &view,
            &TessellationParams::new(0.02, 0.5),
            &HlrParams::new(1.0e-3),
            &CancelToken::new(),
        )
        .unwrap();
        assert!(
            curves.iter().any(|curve| {
                curve.kind == HlrLineKind::Outline
                    && matches!(
                        curve.shape,
                        crate::HlrCurveShape::Arc { radius, .. } if (radius - 1.0).abs() < 1.0e-6
                    )
            }),
            "mesh sphere outline must report an exact arc: {:?}",
            curves
                .iter()
                .map(|c| (c.kind, c.visibility, c.shape))
                .collect::<Vec<_>>()
        );
    }
}
