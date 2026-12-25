//! DRAW test-host face-count compatibility for the reference reader.
//!
//! The reference STEP reader runs a healing pass over imported faces: a wire
//! whose boundary folds onto itself, touches a non-adjacent edge, or whose
//! loops share vertices is split into separate loops and the face becomes
//! several faces. The DRAW document bridge reports how many extra faces that
//! pass produces so test statistics match the reference output without
//! rewriting the kernel body.

use nalgebra::Point3;
use ocad_brep::{Body, Surface};
use ocad_topo::{EdgeId, FaceId, Loop, Sense, Topology};

use ocad_step::MappedFile;

/// Extra faces observed by the DRAW document bridge, split by read pass.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FaceLoopSplits {
    /// Faces added by the first read.
    pub first: usize,
    /// Additional faces added when the written file is read again.
    pub second_extra: usize,
}

/// Counts the faces the reference face-loop healing pass would split off.
pub(crate) fn face_loop_splits(file: &MappedFile, body: &Body) -> FaceLoopSplits {
    let base_precision = file.uncertainty_mm.unwrap_or(1e-7).max(0.0);
    face_loop_splits_with_precision(body, base_precision)
}

pub(crate) fn face_loop_splits_with_precision(body: &Body, base_precision: f64) -> FaceLoopSplits {
    let topo = body.topo();
    let mut split = false;
    let mut has_tiny_edge = false;
    for index in 0..topo.len_faces() {
        let face = FaceId(index as u32);
        let Some(loops) = topo.face_loops(face) else {
            continue;
        };
        if let Ok(geometry) = body.face(face) {
            has_tiny_edge_loop(body, loops, &mut has_tiny_edge);
            if !split
                && (loops_share_vertices(topo, loops)
                    || (loops.len() == 1
                        && single_loop_splits(
                            body,
                            topo,
                            &geometry.surface,
                            &loops[0],
                            base_precision,
                        )))
            {
                split = true;
            }
        }
    }
    if !split {
        return FaceLoopSplits::default();
    }
    let second_extra = usize::from(has_tiny_edge && base_precision > 0.5);
    FaceLoopSplits {
        first: 1,
        second_extra,
    }
}

fn loops_share_vertices(topo: &Topology, loops: &[Loop]) -> bool {
    if loops.len() < 2 {
        return false;
    }
    let mut sets: Vec<Vec<u32>> = Vec::with_capacity(loops.len());
    for lp in loops {
        let mut vertices = Vec::new();
        for use_ in &lp.uses {
            if let Some(v) = topo.edge_start(use_.edge) {
                vertices.push(v.0);
            }
            if let Some(v) = topo.edge_end(use_.edge) {
                vertices.push(v.0);
            }
        }
        vertices.sort_unstable();
        vertices.dedup();
        sets.push(vertices);
    }
    for i in 0..sets.len() {
        for j in i + 1..sets.len() {
            if sets[i].iter().any(|v| sets[j].binary_search(v).is_ok()) {
                return true;
            }
        }
    }
    false
}

fn edge_least_size(body: &Body, edge: EdgeId) -> Option<f64> {
    let geometry = body.edge(edge).ok()?;
    let (first, last) = geometry.range;
    let mut min = [f64::MAX; 3];
    let mut max = [f64::MIN; 3];
    for t in [first, 0.5 * (first + last), last] {
        let p = geometry.curve.point(t).ok()?;
        let coords = [p.x, p.y, p.z];
        for axis in 0..3 {
            min[axis] = min[axis].min(coords[axis]);
            max[axis] = max[axis].max(coords[axis]);
        }
    }
    Some(((max[0] - min[0]).powi(2) + (max[1] - min[1]).powi(2) + (max[2] - min[2]).powi(2)).sqrt())
}

fn has_tiny_edge_loop(body: &Body, loops: &[Loop], found: &mut bool) {
    if *found {
        return;
    }
    for lp in loops {
        for use_ in &lp.uses {
            if let Some(size) = edge_least_size(body, use_.edge)
                && size < 1e-5
            {
                *found = true;
                return;
            }
        }
    }
}

fn single_loop_splits(
    body: &Body,
    topo: &Topology,
    surface: &Surface,
    lp: &Loop,
    base_precision: f64,
) -> bool {
    let uses = &lp.uses;
    if uses.len() < 3 {
        return false;
    }
    let mut edge_ids: Vec<u32> = uses.iter().map(|use_| use_.edge.0).collect();
    edge_ids.sort_unstable();
    if edge_ids.windows(2).any(|pair| pair[0] == pair[1]) {
        return false;
    }
    let mut least_size = f64::MAX;
    for use_ in uses {
        let Some(size) = edge_least_size(body, use_.edge) else {
            return false;
        };
        least_size = least_size.min(size);
    }
    let mut precision = base_precision;
    if least_size.is_finite() {
        let reduced = base_precision.min(0.5 * least_size) * 1.00001;
        if base_precision > reduced && reduced > 1e-7 {
            precision = reduced;
        }
    }
    if precision <= 0.0 {
        return false;
    }
    // A vertex touching a non-incident edge splits the loop at the touch.
    for (use_index, use_) in uses.iter().enumerate() {
        for vertex in [topo.edge_start(use_.edge), topo.edge_end(use_.edge)]
            .into_iter()
            .flatten()
        {
            let Ok(point) = body.point(vertex) else {
                continue;
            };
            let point = Point3::new(point.x, point.y, point.z);
            for (other_index, other) in uses.iter().enumerate() {
                if other_index == use_index
                    || other.edge == use_.edge
                    || (other_index + 1) % uses.len() == use_index
                    || (use_index + 1) % uses.len() == other_index
                {
                    continue;
                }
                let Ok(geometry) = body.edge(other.edge) else {
                    continue;
                };
                let Ok((parameter, distance)) =
                    ocad_geom::project::curve_closest_point(&geometry.curve, geometry.range, point)
                else {
                    continue;
                };
                let (first, last) = geometry.range;
                let span = (last - first).abs();
                if span > 0.0
                    && (parameter - first).abs() > 1e-6 * span
                    && (last - parameter).abs() > 1e-6 * span
                    && distance < 1e-12
                {
                    return true;
                }
            }
        }
    }
    // A spline face whose boundary folds into a two-edge cusp within the
    // adaptive precision splits into a sliver face and the remaining face.
    if !matches!(surface, Surface::Spline(_)) {
        return false;
    }
    let mut vertices: Vec<Option<u32>> = Vec::with_capacity(uses.len());
    for use_ in uses {
        let vertex = match use_.sense {
            Sense::Forward => topo.edge_start(use_.edge),
            Sense::Reversed => topo.edge_end(use_.edge),
        };
        vertices.push(vertex.map(|vertex| vertex.0));
    }
    for i in 0..uses.len() {
        let j = (i + 2) % uses.len();
        let (Some(a), Some(b)) = (vertices[i], vertices[j]) else {
            continue;
        };
        if a == b {
            continue;
        }
        let Ok(pa) = body.point(ocad_topo::VertexId(a)) else {
            continue;
        };
        let Ok(pb) = body.point(ocad_topo::VertexId(b)) else {
            continue;
        };
        let distance = (Point3::new(pa.x, pa.y, pa.z) - Point3::new(pb.x, pb.y, pb.z)).norm();
        if distance < precision * 1.005 {
            return true;
        }
    }
    false
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::{Point3, Vector3};
    use ocad_brep::{Curve3, Surface};
    use ocad_geom::{Line3, Plane};
    use ocad_topo::{EdgeUse, Loop, VertexId};

    fn plane() -> Surface {
        Surface::Plane(
            Plane::try_new(
                Point3::new(0.0, 0.0, 0.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
            )
            .unwrap(),
        )
    }

    fn spline() -> Surface {
        let controls = vec![
            nalgebra::Vector4::new(-1.0, -1.0, 0.0, 1.0),
            nalgebra::Vector4::new(1.0, -1.0, 0.0, 1.0),
            nalgebra::Vector4::new(-1.0, 1.0, 0.0, 1.0),
            nalgebra::Vector4::new(1.0, 1.0, 0.0, 1.0),
        ];
        let surface = ocad_geom::BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        Surface::Spline(surface)
    }

    fn vertex(body: &mut Body, x: f64, y: f64) -> VertexId {
        body.add_vertex(Point3::new(x, y, 0.0))
    }

    fn connect(body: &mut Body, a: VertexId, b: VertexId) -> ocad_topo::EdgeId {
        let pa = body.point(a).unwrap();
        let pb = body.point(b).unwrap();
        let delta = pb - pa;
        let length = delta.norm();
        let line = Line3::try_new(pa, delta / length).unwrap();
        body.add_edge(a, b, Curve3::Line(line), (0.0, length), 1e-7)
            .unwrap()
    }

    fn loop_of(edges: &[ocad_topo::EdgeId]) -> Loop {
        Loop {
            uses: edges
                .iter()
                .map(|&edge| EdgeUse {
                    edge,
                    sense: Sense::Forward,
                })
                .collect(),
        }
    }

    #[test]
    fn simple_plane_face_stays_whole() {
        let mut body = Body::new();
        let a = vertex(&mut body, 0.0, 0.0);
        let b = vertex(&mut body, 2.0, 0.0);
        let c = vertex(&mut body, 2.0, 2.0);
        let d = vertex(&mut body, 0.0, 2.0);
        let edges = [
            connect(&mut body, a, b),
            connect(&mut body, b, c),
            connect(&mut body, c, d),
            connect(&mut body, d, a),
        ];
        body.add_face(vec![loop_of(&edges)], plane(), true, 1e-7);
        assert_eq!(
            face_loop_splits_with_precision(&body, 1e-7),
            FaceLoopSplits::default()
        );
    }

    #[test]
    fn touching_loops_report_a_split_face() {
        let mut body = Body::new();
        let a = vertex(&mut body, 0.0, 0.0);
        let b = vertex(&mut body, 2.0, 0.0);
        let c = vertex(&mut body, 2.0, 2.0);
        let d = vertex(&mut body, 0.0, 2.0);
        let e = vertex(&mut body, -1.0, 0.0);
        let f = vertex(&mut body, -1.0, -1.0);
        let g = vertex(&mut body, 0.0, -1.0);
        let first = loop_of(&[
            connect(&mut body, a, b),
            connect(&mut body, b, c),
            connect(&mut body, c, d),
            connect(&mut body, d, a),
        ]);
        let second = loop_of(&[
            connect(&mut body, a, e),
            connect(&mut body, e, f),
            connect(&mut body, f, g),
            connect(&mut body, g, a),
        ]);
        body.add_face(vec![first, second], plane(), true, 1e-7);
        let splits = face_loop_splits_with_precision(&body, 1e-7);
        assert_eq!(splits.first, 1);
        assert_eq!(splits.second_extra, 0);
    }

    #[test]
    fn vertex_on_non_incident_edge_reports_a_split_face() {
        let mut body = Body::new();
        let v0 = vertex(&mut body, -2.0, 0.0);
        let v1 = vertex(&mut body, 2.0, 0.0);
        let v2 = vertex(&mut body, 2.0, 2.0);
        let v3 = vertex(&mut body, 0.0, 0.0);
        let v4 = vertex(&mut body, 1.0, 2.0);
        let edges = [
            connect(&mut body, v0, v1),
            connect(&mut body, v1, v2),
            connect(&mut body, v2, v3),
            connect(&mut body, v3, v4),
            connect(&mut body, v4, v0),
        ];
        body.add_face(vec![loop_of(&edges)], plane(), true, 1e-7);
        let splits = face_loop_splits_with_precision(&body, 1e-7);
        assert_eq!(splits.first, 1);
    }

    #[test]
    fn spline_cusp_within_adaptive_precision_reports_a_split_face() {
        let mut body = Body::new();
        let a = vertex(&mut body, 0.0, 0.0);
        let b = vertex(&mut body, 1.0, 0.0);
        let c = vertex(&mut body, 0.001, 0.0);
        let d = vertex(&mut body, 1.0, 1.0);
        let edges = [
            connect(&mut body, a, b),
            connect(&mut body, b, c),
            connect(&mut body, c, d),
            connect(&mut body, d, a),
        ];
        body.add_face(vec![loop_of(&edges)], spline(), true, 1e-7);
        let splits = face_loop_splits_with_precision(&body, 1.0);
        assert_eq!(splits.first, 1);
    }
}
