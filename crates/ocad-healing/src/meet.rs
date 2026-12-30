//! Sewn faces brought together where they meet.
//!
//! Faces made to some accuracy leave gaps where they join. Once sewn they
//! close, but their shared corners and edges lie on none of them exactly.
//! Here every corner moves to where the planes around it meet, and every edge
//! follows its corners.

use std::collections::BTreeMap;

use nalgebra::{DMatrix, DVector, Point3, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_geom::Line3;
use ocad_topo::{EdgeId, FaceId, VertexId};

/// A plane by a point of it and its normal.
type Flat = (Point3<f64>, Vector3<f64>);

/// The corners of `body` with each moved to where the planes around it meet,
/// and the longest move. `None` when a face is not a plane or an edge not
/// straight, when nothing is apart by more than `linear`, or when planes meet
/// nowhere within `reach` of their corner.
fn met_corners(body: &Body, linear: f64, reach: f64) -> Option<(Vec<Point3<f64>>, f64)> {
    let topo = body.topo();
    let mut around: BTreeMap<VertexId, Vec<Flat>> = BTreeMap::new();
    for face in (0..topo.len_faces() as u32).map(FaceId) {
        let Surface::Plane(plane) = &body.face(face).ok()?.surface else {
            return None;
        };
        let mut corners = std::collections::BTreeSet::new();
        for use_ in topo.face_loops(face)?.iter().flat_map(|loop_| &loop_.uses) {
            if !matches!(body.edge(use_.edge).ok()?.curve, Curve3::Line(_)) {
                return None;
            }
            corners.insert(topo.edge_start(use_.edge)?);
            corners.insert(topo.edge_end(use_.edge)?);
        }
        for corner in corners {
            let planes = around.entry(corner).or_default();
            planes.push((plane.origin(), plane.normal()));
        }
    }
    let mut points = Vec::new();
    let mut farthest = 0.0_f64;
    let mut apart = (0..topo.len_edges() as u32)
        .map(EdgeId)
        .any(|edge| misses_its_corners(body, edge, linear));
    for vertex in (0..topo.len_vertices() as u32).map(VertexId) {
        let from = body.point(vertex).ok()?;
        let Some(planes) = around.get(&vertex) else {
            points.push(from);
            continue;
        };
        let off =
            |p: Point3<f64>| -> Vec<f64> { planes.iter().map(|(o, n)| (o - p).dot(n)).collect() };
        let worst = |off: &[f64]| off.iter().fold(0.0_f64, |most, d| most.max(d.abs()));
        let before = off(from);
        apart |= worst(&before) > linear;
        // The shortest move onto all the planes; near-parallel planes leave
        // the way along them free.
        let normals = DMatrix::from_fn(planes.len(), 3, |i, j| planes[i].1[j]);
        let step = normals
            .svd(true, true)
            .solve(&DVector::from_vec(before), 1.0e-6)
            .ok()?;
        let to = from + Vector3::new(step[0], step[1], step[2]);
        let moved = (to - from).norm();
        if moved > reach || worst(&off(to)) > linear {
            return None;
        }
        farthest = farthest.max(moved);
        points.push(to);
    }
    apart.then_some((points, farthest))
}

/// Whether `edge` ends farther than `linear` from a corner it runs between.
fn misses_its_corners(body: &Body, edge: EdgeId, linear: f64) -> bool {
    let topo = body.topo();
    let Ok(geometry) = body.edge(edge) else {
        return false;
    };
    [
        (geometry.range.0, topo.edge_start(edge)),
        (geometry.range.1, topo.edge_end(edge)),
    ]
    .into_iter()
    .any(|(at, corner)| {
        let ends = geometry.curve.point(at).ok();
        let corner = corner.and_then(|corner| body.point(corner).ok());
        ends.zip(corner)
            .is_some_and(|(end, corner)| (end - corner).norm() > linear)
    })
}

/// `body`, a solid of planes and straight edges, with its corners and edges
/// where its faces meet, and how far a corner moved. `None` when that is not
/// what it is, or nothing needs moving.
pub(crate) fn met(body: &Body, linear: f64, reach: f64) -> Option<(Body, f64)> {
    let (points, farthest) = met_corners(body, linear, reach)?;
    let topo = body.topo();
    let mut out = Body::new();
    for &point in &points {
        out.add_vertex(point);
    }
    for edge in (0..topo.len_edges() as u32).map(EdgeId) {
        let (start, end) = (topo.edge_start(edge)?, topo.edge_end(edge)?);
        let (a, b) = (points[start.0 as usize], points[end.0 as usize]);
        let length = (b - a).norm();
        if length <= linear {
            return None;
        }
        let line = Line3::try_new(a, (b - a) / length).ok()?;
        out.add_edge(start, end, Curve3::Line(line), (0.0, length), linear)?;
    }
    for face in (0..topo.len_faces() as u32).map(FaceId) {
        let geometry = body.face(face).ok()?;
        let loops = topo.face_loops(face)?.to_vec();
        let made = out.add_face(loops, geometry.surface.clone(), geometry.sense, linear);
        out.set_face_outer(made, geometry.outer.clone()).ok()?;
    }
    for shell in (0..topo.len_shells() as u32).map(ocad_topo::ShellId) {
        out.add_shell(topo.shell_faces(shell)?.to_vec(), linear);
    }
    for solid in (0..topo.len_solids() as u32).map(ocad_topo::SolidId) {
        let data = body.solid(solid).ok()?;
        out.add_solid_with_voids(data.shell, data.voids)?;
    }
    out.orientation = body.orientation;
    Some((out, farthest))
}
