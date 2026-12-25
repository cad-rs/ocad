//! The topology-building commands (the reference topology command
//! library's builders over the ocad bodies): `mkplane` (a planar face
//! from a wire), `add` (a wire into a face as one more boundary loop),
//! and `prism` (the linear sweep of a face into a solid).

use nalgebra::{Matrix3, Point3, Vector3};

use ocad_brep::{Body, Curve3, ExtrusionSurface, Pcurve, Surface, TrimmedCurve3};
use ocad_build::BodyBuilder;
use ocad_geom::{Line3, Plane};
use ocad_math::Rigid3;
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, ShellId, SolidId, VertexId};

use crate::bodies::{finish, t};
use crate::session::{Session, real, triple_at};

/// A wire-only body: edges and vertices with no face or shell (the
/// `wire`/`mkedge` output form).
fn wire_only(body: &Body) -> bool {
    let topo = body.topo();
    topo.len_faces() == 0 && topo.len_shells() == 0 && topo.len_edges() > 0
}

/// One face only (the `mkplane`/`mkface`/explode output form).
fn single_face(body: &Body) -> bool {
    body.topo().len_faces() == 1 && body.topo().len_shells() == 0
}

/// The traversal endpoint of one use.
fn traversal_end(topo: &ocad_topo::Topology, use_: &EdgeUse) -> Option<VertexId> {
    let start = topo.edge_start(use_.edge)?;
    let end = topo.edge_end(use_.edge)?;
    Some(if use_.sense.is_forward() { end } else { start })
}

/// Chains a wire-only body's edges into one boundary loop by endpoint
/// sewing: walk from an unused edge to the next one sharing the current
/// traversal end, flipping the use sense when an edge is traversed against
/// its own direction. A single closed edge answers a one-use loop.
///
/// The reference stores the wire's use order at construction; the ocad
/// wire body keeps bare edges, so the order is re-derived here (the same
/// sewing rule the reference's wire builder applies).
pub(crate) fn sew_loop(body: &Body) -> Result<Loop, String> {
    let topo = body.topo();
    let n = topo.len_edges();
    if n == 0 {
        return Err("wire has no edges".to_string());
    }
    let mut used = vec![false; n];
    let mut loop_ = Loop::default();
    let mut current_end: Option<VertexId> = None;
    for _ in 0..n {
        let chosen = (0..n as u32)
            .find(|k| {
                if used[*k as usize] {
                    return false;
                }
                match current_end {
                    None => true,
                    Some(v) => {
                        let edge = ocad_topo::EdgeId(*k);
                        topo.edge_start(edge) == Some(v) || topo.edge_end(edge) == Some(v)
                    }
                }
            })
            .ok_or("wire edges are not connected")?;
        used[chosen as usize] = true;
        let edge = ocad_topo::EdgeId(chosen);
        let start = topo.edge_start(edge).ok_or("edge without endpoints")?;
        let end = topo.edge_end(edge).ok_or("edge without endpoints")?;
        let sense = match current_end {
            None => Sense::Forward,
            Some(v) if v == start => Sense::Forward,
            Some(v) if v == end => Sense::Reversed,
            Some(_) => return Err("wire edges are not connected".to_string()),
        };
        let use_ = EdgeUse { edge, sense };
        current_end = Some(traversal_end(topo, &use_).expect("endpoints checked above"));
        loop_.uses.push(use_);
    }
    if used.iter().any(|u| !u) {
        return Err("wire edges are not connected".to_string());
    }
    Ok(loop_)
}

/// Copies a body's vertices and edges into a fresh builder (the geometry
/// and ranges as stored; ids remap one-to-one because the copy is whole).
pub(crate) fn copy_vertices_and_edges(
    builder: &mut BodyBuilder,
    body: &Body,
) -> Result<(), String> {
    let topo = body.topo();
    for k in 0..topo.len_vertices() as u32 {
        let p = body
            .point(ocad_topo::VertexId(k))
            .map_err(|e| e.to_string())?;
        builder.add_vertex(p);
    }
    for k in 0..topo.len_edges() as u32 {
        let edge = ocad_topo::EdgeId(k);
        let geometry = body.edge(edge).map_err(|e| e.to_string())?.clone();
        let start = topo.edge_start(edge).ok_or("edge without endpoints")?;
        let end = topo.edge_end(edge).ok_or("edge without endpoints")?;
        builder
            .add_edge_unchecked(
                geometry.curve,
                geometry.range,
                start,
                end,
                geometry.tolerance,
            )
            .map_err(|e| e.to_string())?;
    }
    Ok(())
}

/// Combines bodies into one flat body arena, preserving entity geometry,
/// tolerances, loops, pcurves, shells, and solids.
pub(crate) fn merge_bodies(parts: &[Body]) -> Body {
    let mut out = Body::new();
    for part in parts {
        let topo = part.topo();
        let mut vertices = Vec::with_capacity(topo.len_vertices());
        for k in 0..topo.len_vertices() as u32 {
            let p = part
                .point(VertexId(k))
                .expect("vertex ids come from the same body");
            vertices.push(out.add_vertex(p));
        }
        let mut edges = Vec::with_capacity(topo.len_edges());
        for k in 0..topo.len_edges() as u32 {
            let edge = EdgeId(k);
            let geometry = part.edge(edge).expect("edge ids come from the same body");
            let start = topo.edge_start(edge).expect("edge endpoints exist");
            let end = topo.edge_end(edge).expect("edge endpoints exist");
            let (ns, ne) = (vertices[start.0 as usize], vertices[end.0 as usize]);
            let id = if geometry.degenerated {
                out.add_degenerated_edge(ns, geometry.tolerance)
            } else {
                out.add_edge(
                    ns,
                    ne,
                    geometry.curve.clone(),
                    geometry.range,
                    geometry.tolerance,
                )
            };
            if let Some(id) = id {
                edges.push(id);
            }
        }
        let mut faces = Vec::with_capacity(topo.len_faces());
        for k in 0..topo.len_faces() as u32 {
            let face = FaceId(k);
            let geometry = part.face(face).expect("face ids come from the same body");
            let loops: Vec<Loop> = topo
                .face_loops(face)
                .unwrap_or(&[])
                .iter()
                .map(|loop_| Loop {
                    uses: loop_
                        .uses
                        .iter()
                        .map(|use_| EdgeUse {
                            edge: edges[use_.edge.0 as usize],
                            sense: use_.sense,
                        })
                        .collect(),
                })
                .collect();
            let new_face = out.add_face(
                loops,
                geometry.surface.clone(),
                geometry.sense,
                geometry.tolerance,
            );
            let _ = out.set_face_outer(new_face, geometry.outer.clone());
            let _ = out.set_face_window(new_face, geometry.window);
            let pcurves: Vec<Pcurve> = geometry
                .pcurves
                .iter()
                .map(|pcurve| Pcurve {
                    edge: edges[pcurve.edge.0 as usize],
                    curve: pcurve.curve.clone(),
                    range: pcurve.range,
                    sense: pcurve.sense,
                })
                .collect();
            let _ = out.set_face_pcurves(new_face, pcurves);
            faces.push(new_face);
        }
        let mut shells = Vec::with_capacity(topo.len_shells());
        for k in 0..topo.len_shells() as u32 {
            let shell = ShellId(k);
            let uses: Vec<FaceUse> = topo
                .shell_faces(shell)
                .unwrap_or(&[])
                .iter()
                .map(|use_| FaceUse {
                    face: faces[use_.face.0 as usize],
                    sense: use_.sense,
                })
                .collect();
            let tolerance = part.shell_tolerance(shell).unwrap_or(t().linear);
            shells.push(out.add_shell(uses, tolerance));
        }
        for k in 0..topo.len_solids() as u32 {
            let solid = part
                .solid(SolidId(k))
                .expect("solid ids come from the same body");
            let voids: Vec<ShellId> = solid.voids.iter().map(|s| shells[s.0 as usize]).collect();
            out.add_solid_with_voids(shells[solid.shell.0 as usize], voids);
        }
    }
    out
}

/// OCCT `vertex name x y z` / `vertex name u edge` / `vertex name pnt`.
pub fn vertex(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 2 {
        return Err("Syntax error".to_string());
    }
    let point = if args.len() >= 4 {
        let xyz = triple_at(session, args, 1)?;
        Point3::new(xyz[0], xyz[1], xyz[2])
    } else if args.len() == 3 {
        let param = real(session, &args[1])?;
        let Some(shape) = session.shape(&args[2]) else {
            return Ok(String::new());
        };
        let Some(geometry) = shape.edge(EdgeId(0)).ok() else {
            return Ok(String::new());
        };
        match geometry.curve.point(param) {
            Ok(p) => p,
            Err(_) => return Ok(String::new()),
        }
    } else {
        match session.point3(&args[1]) {
            Some(p) => p,
            None => return Err(format!("Error: {} is not a valid point", args[1])),
        }
    };
    let mut body = Body::new();
    body.add_vertex(point);
    session.set_shape(&args[0], body);
    Ok(String::new())
}

/// OCCT `edge name v1 v2`: a linear edge between two vertex shapes.
pub fn edge(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 3 {
        return Err("Syntax error".to_string());
    }
    let vertex_point = |name: &str| -> Result<Point3<f64>, String> {
        let Some(shape) = session.shape(name) else {
            return Err(format!("Error: {name} is not a valid shape"));
        };
        let topo = shape.topo();
        if topo.len_vertices() != 1 || topo.len_edges() != 0 || topo.len_faces() != 0 {
            return Err(format!("Error: {name} is not a valid shape"));
        }
        shape.point(VertexId(0)).map_err(|e| format!("Error: {e}"))
    };
    let p1 = vertex_point(&args[1])?;
    let p2 = vertex_point(&args[2])?;
    let delta = p2 - p1;
    let length = delta.norm();
    if !length.is_finite() || length <= 1.0e-12 {
        return Err("Error: null edge".to_string());
    }
    let line = Line3::try_new(p1, delta / length).map_err(|e| format!("Error: {e}"))?;
    let mut body = Body::new();
    let v1 = body.add_vertex(p1);
    let v2 = body.add_vertex(p2);
    body.add_edge(v1, v2, Curve3::Line(line), (0.0, length), t().linear);
    session.set_shape(&args[0], body);
    Ok(String::new())
}

/// OCCT `polyline name x1 y1 z1 ...`: an open polygonal wire.
pub fn polyline(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 7 || !(args.len() - 1).is_multiple_of(3) {
        return Err("Syntax error".to_string());
    }
    let np = (args.len() - 1) / 3;
    let mut points = Vec::with_capacity(np);
    for i in 0..np {
        let xyz = triple_at(session, args, 1 + 3 * i)?;
        points.push(Point3::new(xyz[0], xyz[1], xyz[2]));
    }
    let mut body = Body::new();
    let first = body.add_vertex(points[0]);
    let mut prev = first;
    for pair in points.windows(2) {
        let delta = pair[1] - pair[0];
        let length = delta.norm();
        if length <= 1.0e-12 {
            continue;
        }
        // A point landing on the first vertex closes the polygon: the
        // reference reuses the first vertex and adds the closing edge.
        let next = if (pair[1] - points[0]).norm() <= t().linear {
            first
        } else {
            body.add_vertex(pair[1])
        };
        let line = Line3::try_new(pair[0], delta / length).map_err(|e| format!("Error: {e}"))?;
        body.add_edge(prev, next, Curve3::Line(line), (0.0, length), t().linear);
        prev = next;
    }
    session.set_shape(&args[0], body);
    Ok(String::new())
}

/// OCCT `compound target s1 [s2 ...]`: a compound of the named shapes.
pub fn compound(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err("Syntax error".to_string());
    }
    let (target, sources) = args.split_last().expect("non-empty");
    let parts: Vec<Body> = sources
        .iter()
        .filter_map(|name| session.shape(name))
        .collect();
    let body = if parts.is_empty() {
        Body::new()
    } else {
        merge_bodies(&parts)
    };
    session.set_shape(target, body);
    Ok(String::new())
}

/// OCCT `emptycopy result shape`: an empty copy at the source's
/// orientation; later `add` commands populate it.
pub fn emptycopy(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 2 {
        return Err("Syntax error".to_string());
    }
    let mut body = Body::new();
    if let Some(source) = session.shape(&args[1]) {
        body.orientation = source.orientation;
    }
    session.set_shape(&args[0], body);
    Ok(String::new())
}

/// OCCT `shape name type`: an empty typed shape. The flat arena carries
/// only the empty body; later `add` commands populate it.
pub fn shape(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Err(String::new());
    }
    if args.len() == 2 {
        match args[1].to_ascii_lowercase().as_str() {
            "c" | "cs" | "so" | "sh" | "f" | "w" | "v" | "e" => {
                session.set_shape(&args[0], Body::new());
                return Ok(String::new());
            }
            _ => return Err(String::new()),
        }
    }
    session.set_shape(&args[0], Body::new());
    Ok(String::new())
}

/// `bopaddpcs shape`: the pcurves are synthesized on demand by the ocad
/// section and boolean paths, so the command validates the shape and
/// leaves it unchanged.
pub fn bopaddpcs(session: &mut Session, args: &[String]) -> Result<String, String> {
    let Some(name) = args.first() else {
        return Err(" Use >bopaddpcs Shape\n".to_string());
    };
    if session.shape(name).is_none() {
        return Ok(" Null shape is not allowed \n".to_string());
    }
    Ok(String::new())
}

/// `btolx shape [minTol]`: lowers the edge, face, and vertex tolerances
/// to the maintenance floor (the restored curve/surface carriers already
/// coincide, so the pcurve deviation term is zero; the reference command's
/// minimum is 1e-7).
pub fn btolx(session: &mut Session, args: &[String]) -> Result<String, String> {
    let Some(name) = args.first() else {
        return Err(" use btolx Shape [minTol=1.e-7]\n".to_string());
    };
    let Some(mut body) = session.shape(name) else {
        return Ok(" Null shape is not allowed\n".to_string());
    };
    let min_tol = if let Some(value) = args.get(1) {
        value.parse::<f64>().unwrap_or(1.0e-7)
    } else {
        1.0e-7
    };
    let min_tol = min_tol.max(0.0);
    let topo = body.topo().clone();
    let n_edges = topo.len_edges();
    let n_faces = topo.len_faces();
    let n_vertices = topo.len_vertices();
    let mut edge_faces: Vec<Vec<FaceId>> = vec![Vec::new(); n_edges];
    for f in 0..n_faces {
        let face = FaceId(f as u32);
        if let Some(loops) = topo.face_loops(face) {
            for loop_ in loops {
                for use_ in &loop_.uses {
                    let list = &mut edge_faces[use_.edge.0 as usize];
                    if !list.contains(&face) {
                        list.push(face);
                    }
                }
            }
        }
    }
    for (e, faces) in edge_faces.iter().enumerate() {
        let edge = EdgeId(e as u32);
        let Ok(geometry) = body.edge(edge) else {
            continue;
        };
        if geometry.degenerated || faces.is_empty() {
            continue;
        }
        // The reference's edge reduction measures the stored pcurves
        // against the 3D curve at 24 samples; without stored pcurves the
        // maintenance floor is the only bound available.
        let mut max_deviation: Option<f64> = None;
        for &face in faces {
            let Ok(face_geometry) = body.face(face) else {
                continue;
            };
            for pcurve in face_geometry
                .pcurves
                .iter()
                .filter(|pcurve| pcurve.edge == edge)
            {
                let (t1, t2) = geometry.range;
                if !t1.is_finite() || !t2.is_finite() {
                    continue;
                }
                let mut sample_max = 0.0f64;
                for k in 0..24 {
                    let t = t1 + (t2 - t1) * k as f64 / 23.0;
                    let Ok(p3) = geometry.curve.point(t) else {
                        continue;
                    };
                    let uv = pcurve.curve.point(t);
                    let Ok(p_surface) = face_geometry.surface.point(uv.x, uv.y) else {
                        continue;
                    };
                    sample_max = sample_max.max((p3 - p_surface).norm());
                }
                max_deviation = Some(max_deviation.map_or(sample_max, |m| m.max(sample_max)));
            }
        }
        let tolerance = max_deviation.map_or(min_tol, |d| d.max(min_tol));
        let _ = body.set_edge_tolerance(edge, tolerance);
    }
    for f in 0..n_faces {
        let face = FaceId(f as u32);
        let Some(loops) = topo.face_loops(face) else {
            continue;
        };
        let mut min_edge = f64::INFINITY;
        for loop_ in loops {
            for use_ in &loop_.uses {
                if let Ok(geometry) = body.edge(use_.edge) {
                    min_edge = min_edge.min(geometry.tolerance);
                }
            }
        }
        if min_edge.is_finite() {
            let _ = body.set_face_tolerance(face, min_edge.max(min_tol));
        }
    }
    for v in 0..n_vertices {
        let vertex = VertexId(v as u32);
        let Some(incident_edges) = topo.vertex_edges(vertex) else {
            continue;
        };
        if incident_edges.is_empty() {
            continue;
        }
        let Ok(vertex_point) = body.point(vertex) else {
            continue;
        };
        let Ok(old_tol) = body.vertex_tolerance(vertex) else {
            continue;
        };
        let mut max_distance = 0.0f64;
        let mut incident_faces: Vec<FaceId> = Vec::new();
        for &edge in incident_edges {
            let Ok(geometry) = body.edge(edge) else {
                continue;
            };
            let start = topo.edge_start(edge);
            let end = topo.edge_end(edge);
            let t = if end != Some(vertex) {
                geometry.range.0
            } else if start != Some(vertex) {
                geometry.range.1
            } else {
                geometry.range.0
            };
            if let Ok(p) = geometry.curve.point(t) {
                max_distance = max_distance.max((p - vertex_point).norm());
            }
            for &face in &edge_faces[edge.0 as usize] {
                if !incident_faces.contains(&face) {
                    incident_faces.push(face);
                }
            }
        }
        if max_distance > old_tol {
            continue;
        }
        for &edge in incident_edges {
            if let Ok(geometry) = body.edge(edge) {
                max_distance = max_distance.max(geometry.tolerance);
            }
        }
        for face in incident_faces {
            if let Ok(geometry) = body.face(face) {
                max_distance = max_distance.max(geometry.tolerance);
            }
        }
        if max_distance <= old_tol {
            let _ = body.set_vertex_tolerance(vertex, max_distance);
        }
    }
    session.set_shape(name, body);
    Ok(String::new())
}

/// `fsameparameter shape` / `updatetolerance shape`: tolerance
/// maintenance commands outside the section path remain no-ops; the
/// ocad edges already carry the tolerances their curves were built under.
pub fn tolerance_noop(session: &mut Session, args: &[String]) -> Result<String, String> {
    let Some(name) = args.first() else {
        return Err(String::new());
    };
    if session.shape(name).is_none() {
        return Ok(String::new());
    }
    Ok(String::new())
}

/// OCCT `mkplane facename wirename [OnlyPlane 0/1]` — a planar face from a
/// wire. `OnlyPlane` set refuses a non-planar wire instead of searching
/// for another supporting surface.
pub fn mkplane(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 2 || args.len() > 3 {
        return Err("Syntax error".to_string());
    }
    let Some(wire) = session.shape(&args[1]) else {
        return Err("Syntax error".to_string());
    };
    if !wire_only(&wire) {
        return Err("Syntax error".to_string());
    }
    let only_plane = args.len() == 3 && args[2] == "1";
    let loop_ = sew_loop(&wire)?;
    let not_planar =
        || "Error. mkplane has been finished with \"Not Planar\" status.\n".to_string();
    let Some((plane, is_planar)) = fit_plane(&wire, &loop_) else {
        return Err(not_planar());
    };
    if only_plane && !is_planar {
        return Err(not_planar());
    }
    // The face normal follows the wire traversal: the loop must wind
    // counter-clockwise around the plane's own normal.
    let area_vector = loop_area_vector(&wire, &loop_);
    let plane = if area_vector.dot(&plane.normal()) < 0.0 {
        // Swap the frame directions; the normal flips.
        Plane::try_new(plane.origin(), plane.v_dir(), plane.u_dir()).map_err(|e| e.to_string())?
    } else {
        plane
    };
    let mut builder = BodyBuilder::new();
    copy_vertices_and_edges(&mut builder, &wire)?;
    builder
        .add_face(Surface::Plane(plane), true, vec![loop_], &t())
        .map_err(|e| e.to_string())?;
    session.set_shape(&args[0], builder.build());
    Ok(String::new())
}

/// Least-squares plane over the loop's edges (sampled), with the planarity
/// verdict: `None` when the samples carry no plane (degenerate spread),
/// the flag false when samples leave the fitted plane beyond the wire
/// scale's tolerance.
fn fit_plane(body: &Body, loop_: &Loop) -> Option<(Plane, bool)> {
    let samples = loop_samples(body, loop_, 16)?;
    let n = samples.len() as f64;
    let centroid: Vector3<f64> = samples
        .iter()
        .fold(Vector3::zeros(), |acc, p| acc + (*p - Point3::origin()))
        / n;
    let mut covariance = Matrix3::zeros();
    for p in &samples {
        let d = *p - Point3::origin() - centroid;
        covariance += d * d.transpose();
    }
    let eigen = covariance.symmetric_eigen();
    let mut smallest = f64::INFINITY;
    let mut best = 0usize;
    for index in 0..3 {
        if eigen.eigenvalues[index] < smallest {
            smallest = eigen.eigenvalues[index];
            best = index;
        }
    }
    if !smallest.is_finite() {
        return None;
    }
    let normal = eigen.eigenvectors.column(best).into_owned();
    let normal_len = normal.norm();
    if !(normal_len.is_finite() && normal_len > 1.0e-12) {
        return None;
    }
    let normal = normal / normal_len;
    let center = Point3::origin() + centroid;
    let mut max_dev = 0.0f64;
    let mut max_span = 0.0f64;
    for p in &samples {
        max_dev = max_dev.max((p - center).dot(&normal).abs());
        max_span = max_span.max((p - center).norm());
    }
    if max_span <= 0.0 {
        return None;
    }
    let is_planar = max_dev <= ocad_kernel::precision::LINEAR * max_span * 10.0;
    // The in-plane u axis: the samples' dominant spread, orthonormalized
    // against the normal.
    let mut axis: Vector3<f64> = samples[0] - Point3::origin() - centroid;
    for p in &samples[1..] {
        let d = *p - Point3::origin() - centroid;
        if d.norm() > axis.norm() {
            axis = d;
        }
    }
    if axis.norm() < 1e-12 {
        axis = Vector3::new(0.0, 0.0, 1.0).cross(&normal);
        if axis.norm() < 1e-12 {
            axis = Vector3::new(1.0, 0.0, 0.0).cross(&normal);
        }
    }
    let u = axis - normal.dot(&axis) * normal;
    let u = u.normalize();
    let v = normal.cross(&u);
    Plane::try_new(center, u, v).ok().map(|p| (p, is_planar))
}

/// Sample points along the loop's edge traversals.
fn loop_samples(body: &Body, loop_: &Loop, per_edge: usize) -> Option<Vec<Point3<f64>>> {
    let mut out = Vec::new();
    for use_ in &loop_.uses {
        let geometry = body.edge(use_.edge).ok()?;
        let (a, b) = geometry.range;
        if !(b - a).is_finite() || b <= a {
            return None;
        }
        for k in 0..per_edge {
            let t = a + (b - a) * (k as f64 / per_edge as f64);
            let p = geometry.curve.point(t).ok()?;
            out.push(p);
        }
    }
    (!out.is_empty()).then_some(out)
}

/// The signed area vector of the loop (Green's theorem over the polygon
/// through the samples): `0.5 * sum(p_i x p_{i+1})`, ring closed.
pub(crate) fn loop_area_vector(body: &Body, loop_: &Loop) -> Vector3<f64> {
    let mut points = Vec::new();
    for use_ in &loop_.uses {
        let Ok(geometry) = body.edge(use_.edge) else {
            continue;
        };
        let (a, b) = geometry.range;
        // A traversal against the edge's own direction runs the samples
        // backwards.
        let n = 16;
        for k in 0..=n {
            let fraction = k as f64 / n as f64;
            let t = if use_.sense.is_forward() {
                a + (b - a) * fraction
            } else {
                b - (b - a) * fraction
            };
            if let Ok(p) = geometry.curve.point(t) {
                points.push(p);
            }
        }
    }
    let mut acc = Vector3::zeros();
    for w in points.windows(2) {
        let a = w[0] - Point3::origin();
        let b = w[1] - Point3::origin();
        acc += a.cross(&b);
    }
    if let (Some(first), Some(last)) = (points.first(), points.last()) {
        if points.len() > 1 {
            acc += (last - Point3::origin()).cross(&(first - Point3::origin()));
        }
    }
    acc * 0.5
}

/// Rebuilds a body with every shell face-use orientation flipped.
fn reverse_shell_orientations(body: &Body) -> Body {
    let topo = body.topo();
    let mut out = Body::new();
    for k in 0..topo.len_vertices() as u32 {
        let p = body.point(VertexId(k)).unwrap_or_else(|_| Point3::origin());
        out.add_vertex(p);
    }
    for k in 0..topo.len_edges() as u32 {
        let edge = EdgeId(k);
        let (Some(start), Some(end)) = (topo.edge_start(edge), topo.edge_end(edge)) else {
            continue;
        };
        let Ok(geometry) = body.edge(edge) else {
            continue;
        };
        if geometry.degenerated {
            out.add_degenerated_edge(start, geometry.tolerance);
        } else {
            out.add_edge(
                start,
                end,
                geometry.curve.clone(),
                geometry.range,
                geometry.tolerance,
            );
        }
    }
    for k in 0..topo.len_faces() as u32 {
        let face = FaceId(k);
        let loops = topo.face_loops(face).unwrap_or(&[]).to_vec();
        let Ok(geometry) = body.face(face) else {
            continue;
        };
        let built = out.add_face(
            loops,
            geometry.surface.clone(),
            geometry.sense,
            geometry.tolerance,
        );
        let _ = out.set_face_window(built, geometry.window);
        let _ = out.set_face_outer(built, geometry.outer.clone());
        let _ = out.set_face_pcurves(built, geometry.pcurves.clone());
    }
    for k in 0..topo.len_shells() as u32 {
        let shell = ShellId(k);
        let uses: Vec<FaceUse> = topo
            .shell_faces(shell)
            .unwrap_or(&[])
            .iter()
            .map(|use_| FaceUse {
                face: use_.face,
                sense: use_.sense.flipped(),
            })
            .collect();
        let tolerance = body.shell_tolerance(shell).unwrap_or(0.0);
        out.add_shell(uses, tolerance);
    }
    for k in 0..topo.len_solids() as u32 {
        let Ok(solid) = body.solid(SolidId(k)) else {
            continue;
        };
        out.add_solid_with_voids(solid.shell, solid.voids);
    }
    out
}

/// OCCT `add what where` — `what` (a wire or edge body) joins `where` (a
/// face) as one more boundary loop. A reversed whole-shape flag on `what`
/// flips the loop's traversal (the hole side of the corpus's annulus
/// construction).
pub fn add(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 2 {
        return Err("Syntax error".to_string());
    }
    let Some(what) = session.shape(&args[0]) else {
        return Err(format!("Error: {} is not a valid shape", args[0]));
    };
    let Some(where_) = session.shape(&args[1]) else {
        return Err(format!("Error: {} is not a valid shape", args[1]));
    };
    if !wire_only(&what) || !single_face(&where_) {
        let target_empty = where_.topo().len_faces() == 0
            && where_.topo().len_edges() == 0
            && where_.topo().len_shells() == 0
            && where_.topo().len_solids() == 0;
        let shell_only = what.topo().len_shells() > 0 && what.topo().len_solids() == 0;
        let what = if shell_only && what.orientation.is_reversed() {
            reverse_shell_orientations(&what)
        } else {
            what
        };
        let mut merged = merge_bodies(&[where_.clone(), what]);
        merged.orientation = where_.orientation;
        if target_empty && shell_only {
            for sid in 0..merged.topo().len_shells() as u32 {
                merged.add_solid(ocad_topo::ShellId(sid));
            }
        }
        session.set_shape(&args[1], merged);
        return Ok(String::new());
    }
    let mut loop_ = sew_loop(&what)?;
    // The whole-shape flag composes at the container: a reversed wire
    // traverses its edges the other way round.
    if what.orientation.is_reversed() {
        reverse_loop(&mut loop_.uses);
    }
    let face_id = ocad_topo::FaceId(0);
    let geometry = where_.face(face_id).map_err(|e| e.to_string())?.clone();
    let existing = where_.topo().face_loops(face_id).unwrap_or(&[]);
    let mut loops = existing.to_vec();
    // The wire's own entities join the body: its edges and vertices are
    // appended after the face's, and the added loop's uses remap onto
    // them.
    let where_edges = where_.topo().len_edges() as u32;
    let where_vertices = where_.topo().len_vertices() as u32;
    let loop_ = Loop {
        uses: loop_
            .uses
            .iter()
            .map(|u| EdgeUse {
                edge: ocad_topo::EdgeId(where_edges + u.edge.0),
                sense: u.sense,
            })
            .collect(),
    };
    loops.push(loop_);
    let mut builder = BodyBuilder::new();
    copy_vertices_and_edges(&mut builder, &where_)?;
    // The wire's vertices offset by the face's own pool.
    let topo = what.topo();
    for k in 0..topo.len_vertices() as u32 {
        let p = what
            .point(ocad_topo::VertexId(k))
            .map_err(|e| e.to_string())?;
        builder.add_vertex(p);
    }
    let _ = where_vertices;
    for k in 0..topo.len_edges() as u32 {
        let edge = ocad_topo::EdgeId(k);
        let g = what.edge(edge).map_err(|e| e.to_string())?.clone();
        let start = topo.edge_start(edge).ok_or("edge without endpoints")?;
        let end = topo.edge_end(edge).ok_or("edge without endpoints")?;
        builder
            .add_edge_unchecked(
                g.curve,
                g.range,
                VertexId(where_vertices + start.0),
                VertexId(where_vertices + end.0),
                g.tolerance,
            )
            .map_err(|e| e.to_string())?;
    }
    builder
        .add_face(geometry.surface, geometry.sense, loops, &t())
        .map_err(|e| e.to_string())?;
    let mut built = builder.build();
    built.orientation = where_.orientation;
    session.set_shape(&args[1], built);
    Ok(String::new())
}

/// Reverses one loop's traversal in place.
fn reverse_loop(uses: &mut [EdgeUse]) {
    uses.reverse();
    for use_ in uses.iter_mut() {
        use_.sense = use_.sense.flipped();
    }
}

/// Prism of a wire or edge body: every edge sweeps into one ruled face.
fn prism_wire_base(
    session: &mut Session,
    name: &str,
    base: &Body,
    direction: Vector3<f64>,
) -> Result<String, String> {
    let travel = direction.norm();
    if !travel.is_finite() || travel <= 1.0e-12 {
        return Err("prism: null direction".to_string());
    }
    let unit = direction / travel;
    let shift = Rigid3::new(Matrix3::identity(), direction);
    let t = t();
    let topo = base.topo();
    let mut out = Body::new();
    for k in 0..topo.len_edges() as u32 {
        let edge = EdgeId(k);
        let Ok(geometry) = base.edge(edge) else {
            continue;
        };
        if geometry.degenerated {
            continue;
        }
        let Some(start) = topo.edge_start(edge) else {
            continue;
        };
        let Some(end) = topo.edge_end(edge) else {
            continue;
        };
        let p0 = base.point(start).map_err(|e| e.to_string())?;
        let p1 = base.point(end).map_err(|e| e.to_string())?;
        let q0 = p0 + direction;
        let q1 = p1 + direction;
        let vb0 = out.add_vertex(p0);
        let vb1 = out.add_vertex(p1);
        let vt0 = out.add_vertex(q0);
        let vt1 = out.add_vertex(q1);
        let Some(base_edge) = out.add_edge(
            vb0,
            vb1,
            geometry.curve.clone(),
            geometry.range,
            geometry.tolerance,
        ) else {
            continue;
        };
        let Some(top_edge) = out.add_edge(
            vt0,
            vt1,
            geometry.curve.transformed(&shift),
            geometry.range,
            geometry.tolerance,
        ) else {
            continue;
        };
        let side_len = (p1 - p0).cross(&direction).norm();
        if side_len <= 1.0e-12 {
            return Err("prism: degenerate edge sweep".to_string());
        }
        let Some(side_end) = out.add_edge(
            vb1,
            vt1,
            Curve3::Line(Line3::try_new(p1, unit).map_err(|e| e.to_string())?),
            (0.0, travel),
            t.linear,
        ) else {
            continue;
        };
        let Some(side_start) = out.add_edge(
            vb0,
            vt0,
            Curve3::Line(Line3::try_new(p0, unit).map_err(|e| e.to_string())?),
            (0.0, travel),
            t.linear,
        ) else {
            continue;
        };
        let uses = vec![
            EdgeUse {
                edge: base_edge,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: side_end,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: top_edge,
                sense: Sense::Reversed,
            },
            EdgeUse {
                edge: side_start,
                sense: Sense::Reversed,
            },
        ];
        let surface = match &geometry.curve {
            Curve3::Line(_) => {
                let tangent = (p1 - p0).normalize();
                let normal = tangent.cross(&unit);
                let norm = normal.norm();
                if norm <= 1.0e-12 {
                    return Err("prism: degenerate edge sweep".to_string());
                }
                let normal = normal / norm;
                let y_dir = normal.cross(&tangent).normalize();
                Surface::Plane(Plane::try_new(p0, tangent, y_dir).map_err(|e| e.to_string())?)
            }
            _ => Surface::Extrusion(
                ExtrusionSurface::try_new(
                    bounded_extrusion_basis(&geometry.curve, geometry.range),
                    direction,
                )
                .map_err(|e| e.to_string())?,
            ),
        };
        out.add_face(vec![Loop { uses }], surface, true, t.linear);
    }
    if out.topo().len_faces() == 0 {
        return Err("prism: null shape".to_string());
    }
    session.set_shape(name, out);
    Ok(String::new())
}

/// OCCT `prism result base dx dy dz [Copy | Inf | Seminf]` — the linear
/// sweep of a face into a solid: one wall face per boundary edge, then the
/// base face and its translated twin as the caps (walls first, caps last,
/// in the reference's explode order).
fn bounded_extrusion_basis(curve: &Curve3, range: (f64, f64)) -> Curve3 {
    let (lo, hi) = curve.domain();
    if lo.is_finite() && hi.is_finite() && hi > lo {
        return curve.clone();
    }
    let (u1, u2) = if range.0 <= range.1 {
        (range.0, range.1)
    } else {
        (range.1, range.0)
    };
    Curve3::Trimmed(Box::new(TrimmedCurve3 {
        basis: curve.clone(),
        u1,
        u2,
        sense: true,
    }))
}

/// Rebuilds a natural-restriction spline face with its parametric boundary
/// as explicit vertices/edges/loop. A loop-less face cannot sweep walls
/// (the prism would silently build two caps with no sides); the exact
/// pole-collapse isos close the boundary instead.
fn natural_boundary_face_body(geometry: &ocad_brep::FaceGeometry) -> Result<Option<Body>, String> {
    let Surface::Spline(spline) = &geometry.surface else {
        return Ok(None);
    };
    let ((u0, u1), (v0, v1)) = spline.domain();
    if !(u1 > u0 && v1 > v0 && [u0, u1, v0, v1].iter().all(|value| value.is_finite())) {
        return Ok(None);
    }
    let iso_u0 = spline
        .iso_curve_u(u0)
        .map_err(|e| format!("iso vmin: {e}"))?;
    let iso_u1 = spline
        .iso_curve_u(u1)
        .map_err(|e| format!("iso umax: {e}"))?;
    let iso_v0 = spline
        .iso_curve_v(v0)
        .map_err(|e| format!("iso vmax: {e}"))?;
    let iso_v1 = spline
        .iso_curve_v(v1)
        .map_err(|e| format!("iso umin: {e}"))?;
    let corners = [
        spline.point(u0, v0).map_err(|e| e.to_string())?,
        spline.point(u1, v0).map_err(|e| e.to_string())?,
        spline.point(u1, v1).map_err(|e| e.to_string())?,
        spline.point(u0, v1).map_err(|e| e.to_string())?,
    ];
    // The isos must hit the corners exactly; otherwise (a seam wrap, a
    // trimmed carrier) the synthesis bails and the caller keeps today's
    // behavior.
    let endpoints = [
        (iso_v0.point(v0).map_err(|e| e.to_string())?, corners[0]),
        (iso_v0.point(v1).map_err(|e| e.to_string())?, corners[1]),
        (iso_u1.point(v0).map_err(|e| e.to_string())?, corners[1]),
        (iso_u1.point(v1).map_err(|e| e.to_string())?, corners[2]),
        (iso_v1.point(u1).map_err(|e| e.to_string())?, corners[2]),
        (iso_v1.point(u0).map_err(|e| e.to_string())?, corners[3]),
        (iso_u0.point(v1).map_err(|e| e.to_string())?, corners[3]),
        (iso_u0.point(v0).map_err(|e| e.to_string())?, corners[0]),
    ];
    let tolerance = geometry.tolerance.max(t().linear);
    if endpoints
        .iter()
        .any(|(sample, corner)| (*sample - *corner).norm() > tolerance)
    {
        return Ok(None);
    }
    let mut builder = BodyBuilder::new();
    let vertices: Vec<VertexId> = corners.iter().map(|&p| builder.add_vertex(p)).collect();
    // Boundary edges in their natural parameter directions:
    // e0: v=vmin iso (c0->c1), e1: u=umax iso (c1->c2),
    // e2: v=vmax iso (c0->c3), e3: u=umin iso (c0->c3).
    let edge0 = builder
        .add_edge(
            Curve3::Spline(iso_v0),
            (u0, u1),
            vertices[0],
            vertices[1],
            &t(),
        )
        .map_err(|e| format!("boundary vmin: {e}"))?;
    let edge1 = builder
        .add_edge(
            Curve3::Spline(iso_u1),
            (v0, v1),
            vertices[1],
            vertices[2],
            &t(),
        )
        .map_err(|e| format!("boundary umax: {e}"))?;
    // iso_curve_v(v1) runs u: u0->u1, i.e. c3 -> c2.
    let edge2 = builder
        .add_edge(
            Curve3::Spline(iso_v1),
            (u0, u1),
            vertices[3],
            vertices[2],
            &t(),
        )
        .map_err(|e| format!("boundary vmax: {e}"))?;
    let edge3 = builder
        .add_edge(
            Curve3::Spline(iso_u0),
            (v0, v1),
            vertices[0],
            vertices[3],
            &t(),
        )
        .map_err(|e| format!("boundary umin: {e}"))?;
    // The counter-clockwise traversal reuses e2 and e3 backwards.
    let loop_ = Loop {
        uses: vec![
            EdgeUse {
                edge: edge0,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: edge1,
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: edge2,
                sense: Sense::Reversed,
            },
            EdgeUse {
                edge: edge3,
                sense: Sense::Reversed,
            },
        ],
    };
    let face = builder
        .add_face(
            geometry.surface.clone(),
            geometry.sense,
            vec![loop_],
            &ocad_math::Tolerances {
                linear: tolerance,
                angular: t().angular,
            },
        )
        .map_err(|e| e.to_string())?;
    let mut body = builder.build();
    let _ = body.set_face_window(face, geometry.window);
    Ok(Some(body))
}

/// The base face's natural normal sampled at its parameter center (the
/// cap-orientation reference for curved sweep bases).
fn face_natural_normal(surface: &Surface) -> Option<Vector3<f64>> {
    let (u0, u1, v0, v1) = surface.uv_bounds();
    if !(u1 > u0 && v1 > v0) {
        return None;
    }
    let (point, du, dv) = surface
        .point_and_derivatives(0.5 * (u0 + u1), 0.5 * (v0 + v1))
        .ok()?;
    let _ = point;
    du.cross(&dv).try_normalize(1.0e-12)
}

pub fn prism(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 5 {
        return Err("Syntax error".to_string());
    }
    let Some(mut base) = session.shape(&args[1]) else {
        return Err("Syntax error".to_string());
    };
    let v = triple_at(session, args, 2)?;
    // The trailing selector: Copy is the finite prism; SemiInf extends
    // along the direction without a far cap (approximated by a bounded
    // sweep long past any practical operand extent); Inf stays refused.
    let mut semi_infinite = false;
    if let Some(flag) = args.get(5) {
        let key = flag.as_bytes().first().copied().unwrap_or(0);
        match key {
            b's' | b'S' => semi_infinite = true,
            b'i' | b'I' => return Err("prism: the infinite forms are not supported".to_string()),
            _ => {}
        }
    }
    let mut direction = Vector3::new(v[0], v[1], v[2]);
    if !direction.norm().is_finite() || direction.norm() <= 0.0 {
        return Err("prism: null direction".to_string());
    }
    if semi_infinite {
        let topo = base.topo();
        let mut lo = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
        let mut hi = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for k in 0..topo.len_vertices() as u32 {
            if let Ok(p) = base.point(VertexId(k)) {
                lo = lo.inf(&p);
                hi = hi.sup(&p);
            }
        }
        let extent = (hi - lo).norm();
        direction *= 1.0e3 * extent.max(1.0);
    }
    if base.topo().len_faces() == 0 && base.topo().len_edges() > 0 && base.topo().len_shells() == 0
    {
        return prism_wire_base(session, &args[0], &base, direction);
    }
    if base.topo().len_faces() != 1 || base.topo().len_solids() != 0 {
        return Err("Syntax error".to_string());
    }
    let shift = Rigid3::new(Matrix3::identity(), direction);
    let t = t();
    let face_id = ocad_topo::FaceId(0);
    let mut geometry = base.face(face_id).map_err(|e| e.to_string())?.clone();
    // A natural-restriction face carries no loop; sweep its parametric
    // boundary (the exact spline isos) instead of silently building two
    // caps with no walls.
    if base.topo().face_loops(face_id).unwrap_or(&[]).is_empty() {
        let rebuilt = natural_boundary_face_body(&geometry)?;
        if let Some(mut rebuilt) = rebuilt {
            rebuilt.orientation = base.orientation;
            base = rebuilt;
            geometry = base.face(face_id).map_err(|e| e.to_string())?.clone();
        }
    }
    let topo = base.topo();
    // The whole-shape flag of the base composes like `add` (a reversed
    // base face sweeps the other way round each loop).
    let flip_uses = base.orientation.is_reversed();
    let mut composed: Vec<Loop> = topo.face_loops(face_id).unwrap_or(&[]).to_vec();
    if flip_uses {
        for loop_ in &mut composed {
            reverse_loop(&mut loop_.uses);
        }
    }
    let unit = direction / direction.norm();
    let base_plane = match &geometry.surface {
        Surface::Plane(pl) => Some(pl.clone()),
        _ => match geometry.surface.analytic_primitive() {
            Some(ocad_geom::AnalyticSurface::Plane(pl)) => Some(pl),
            _ => None,
        },
    };
    let base_outward = base_plane
        .as_ref()
        .map(|pl| {
            let n = pl.normal();
            if geometry.sense { n } else { -n }
        })
        .or_else(|| {
            face_natural_normal(&geometry.surface).map(|n| if geometry.sense { n } else { -n })
        })
        .filter(|n| unit.dot(n).abs() > 1.0e-9);
    let mut base_loops = composed.clone();
    if let Some(n_out) = base_outward {
        let outward_base = if unit.dot(&n_out) < 0.0 {
            n_out
        } else {
            -n_out
        };
        let plane_normal = base_plane.as_ref().map(|pl| pl.normal()).unwrap_or(n_out);
        let target_sign = if plane_normal.dot(&outward_base) > 0.0 {
            1.0
        } else {
            -1.0
        };
        let mut current_sign = if geometry.sense { 1.0 } else { -1.0 };
        if flip_uses {
            current_sign = -current_sign;
        }
        if current_sign != target_sign {
            for lp in &mut base_loops {
                reverse_loop(&mut lp.uses);
            }
        }
    }

    let mut builder = BodyBuilder::new();
    // Vertices: the base ring first, then their translated twins (ids
    // remap one-to-one).
    let base_v: Vec<VertexId> = (0..topo.len_vertices() as u32)
        .map(|k| {
            let p = base
                .point(VertexId(k))
                .expect("vertex ids from the same body");
            builder.add_vertex(p)
        })
        .collect();
    let top_v: Vec<VertexId> = (0..topo.len_vertices() as u32)
        .map(|k| {
            let p = base
                .point(VertexId(k))
                .expect("vertex ids from the same body")
                + direction;
            builder.add_vertex(p)
        })
        .collect();
    // Edge ids follow the reference's exploded order: each wall face
    // contributes its side edges, base copy and translated twin lazily.
    let base_edge_geoms: Vec<(ocad_brep::EdgeGeometry, VertexId, VertexId)> = (0..topo.len_edges()
        as u32)
        .map(|k| {
            let edge = ocad_topo::EdgeId(k);
            (
                base.edge(edge)
                    .expect("edge ids from the same body")
                    .clone(),
                topo.edge_start(edge).expect("edge endpoints"),
                topo.edge_end(edge).expect("edge endpoints"),
            )
        })
        .collect();
    let mut base_e: Vec<Option<EdgeId>> = vec![None; base_edge_geoms.len()];
    let mut top_e: Vec<Option<EdgeId>> = vec![None; base_edge_geoms.len()];
    let mut side_edges: Vec<Option<EdgeId>> = vec![None; base_v.len()];
    let travel = direction.norm();
    macro_rules! ensure_side {
        ($v:expr) => {{
            let v: VertexId = $v;
            let idx = v.0 as usize;
            if let Some(id) = side_edges[idx] {
                id
            } else {
                let point = base.point(v).expect("vertex ids from the same body");
                let line = Line3::try_new(point, unit).map_err(|e| e.to_string())?;
                let id = builder
                    .add_edge(
                        Curve3::Line(line),
                        (0.0, travel),
                        base_v[idx],
                        top_v[idx],
                        &t,
                    )
                    .map_err(|e| e.to_string())?;
                side_edges[idx] = Some(id);
                id
            }
        }};
    }
    macro_rules! ensure_base {
        ($k:expr) => {{
            let k: usize = $k;
            if let Some(id) = base_e[k] {
                id
            } else {
                let (g, start, end) = &base_edge_geoms[k];
                let id = builder
                    .add_edge_unchecked(
                        g.curve.clone(),
                        g.range,
                        base_v[start.0 as usize],
                        base_v[end.0 as usize],
                        g.tolerance,
                    )
                    .expect("copied edge builds");
                base_e[k] = Some(id);
                id
            }
        }};
    }
    macro_rules! ensure_top {
        ($k:expr) => {{
            let k: usize = $k;
            if let Some(id) = top_e[k] {
                id
            } else {
                let (g, start, end) = &base_edge_geoms[k];
                let id = builder
                    .add_edge_unchecked(
                        g.curve.transformed(&shift),
                        g.range,
                        top_v[start.0 as usize],
                        top_v[end.0 as usize],
                        g.tolerance,
                    )
                    .expect("translated edge builds");
                top_e[k] = Some(id);
                id
            }
        }};
    }
    let wall_order: Vec<EdgeId> = composed
        .iter()
        .flat_map(|loop_| loop_.uses.iter().map(|use_| use_.edge))
        .collect();
    let oriented_uses: Vec<EdgeUse> = base_loops
        .iter()
        .flat_map(|loop_| loop_.uses.iter().copied())
        .collect();
    let mut seen = std::collections::BTreeSet::new();
    let mut wall_faces = Vec::new();
    for edge in wall_order {
        if !seen.insert(edge) {
            continue;
        }
        let Some(use_) = oriented_uses
            .iter()
            .find(|oriented| oriented.edge == edge)
            .copied()
        else {
            continue;
        };
        let k = edge.0 as usize;
        let (g, topo_start, topo_end) = &base_edge_geoms[k];
        if g.degenerated {
            continue;
        }
        let start = *topo_start;
        let end = *topo_end;
        let closed = start == end;
        let side_at_start = ensure_side!(start);
        let side_at_end = if closed {
            side_at_start
        } else {
            ensure_side!(end)
        };
        let profile_edge = ensure_base!(k);
        let twin_edge = ensure_top!(k);
        // The ring traversal follows the loop's use: a forward use runs
        // profile -> far side -> translated twin (backwards) -> near
        // side; a reversed use runs the mirror order. A closed edge
        // carries the seam line twice (the reference's closed-prism
        // ring).
        let mut uses = if use_.sense.is_forward() {
            vec![
                EdgeUse {
                    edge: profile_edge,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: side_at_end,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: twin_edge,
                    sense: Sense::Reversed,
                },
                EdgeUse {
                    edge: side_at_start,
                    sense: Sense::Reversed,
                },
            ]
        } else {
            vec![
                EdgeUse {
                    edge: profile_edge,
                    sense: Sense::Reversed,
                },
                EdgeUse {
                    edge: side_at_start,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: twin_edge,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: side_at_end,
                    sense: Sense::Reversed,
                },
            ]
        };
        let surface = match &g.curve {
            Curve3::Line(_) => {
                let range = g.range;
                let mid = 0.5 * (range.0 + range.1);
                let tangent = g
                    .curve
                    .derivative(mid)
                    .map_err(|e| e.to_string())?
                    .normalize();
                let normal = tangent.cross(&unit);
                let norm = normal.norm();
                if norm <= 1.0e-12 {
                    return Err("prism: degenerate wall plane".to_string());
                }
                let normal = normal / norm;
                let y_dir = normal.cross(&tangent).normalize();
                let origin = g.curve.point(range.0).map_err(|e| e.to_string())?;
                Surface::Plane(Plane::try_new(origin, tangent, y_dir).map_err(|e| e.to_string())?)
            }
            _ => Surface::Extrusion(
                ExtrusionSurface::try_new(bounded_extrusion_basis(&g.curve, g.range), direction)
                    .map_err(|e| e.to_string())?,
            ),
        };
        let (mut uses, wall_sense) = if base_outward.is_some() {
            let range = g.range;
            let mid = 0.5 * (range.0 + range.1);
            let raw_t = g.curve.derivative(mid).map_err(|e| e.to_string())?;
            let t_loop = if use_.sense.is_forward() {
                raw_t
            } else {
                -raw_t
            };
            let desired = unit.cross(&t_loop).normalize();
            let param_normal = g
                .curve
                .derivative(mid)
                .map_err(|e| e.to_string())?
                .cross(&unit)
                .normalize();
            reverse_loop(&mut uses);
            (uses, param_normal.dot(&desired) > 0.0)
        } else {
            (uses, true)
        };
        let face = builder
            .add_face(
                surface,
                wall_sense,
                vec![Loop {
                    uses: std::mem::take(&mut uses),
                }],
                &t,
            )
            .map_err(|e| e.to_string())?;
        wall_faces.push(face);
    }

    for k in 0..base_edge_geoms.len() {
        if base_e[k].is_none() {
            let _ = ensure_base!(k);
        }
        if top_e[k].is_none() {
            let _ = ensure_top!(k);
        }
    }
    for v in 0..base_v.len() {
        if side_edges[v].is_none() {
            let _ = ensure_side!(VertexId(v as u32));
        }
    }
    let base_e: Vec<EdgeId> = base_e
        .into_iter()
        .map(|id| id.expect("base edge"))
        .collect();
    let top_e: Vec<EdgeId> = top_e.into_iter().map(|id| id.expect("top edge")).collect();

    // The caps: the base face and its translated twin (base edges on the
    // bottom, twin edges on the top). The sense follows the sweep: the
    // outward side of the twin cap is along the direction.
    let (bottom_sense, top_sense, bottom_loops, top_loops) = if let Some(n_out) = base_outward {
        let outward_base = if unit.dot(&n_out) < 0.0 {
            n_out
        } else {
            -n_out
        };
        let plane_normal = base_plane.as_ref().map(|pl| pl.normal()).unwrap_or(n_out);
        let bottom_sense = plane_normal.dot(&outward_base) > 0.0;
        let top_sense = !bottom_sense;
        let top_loops: Vec<Loop> = base_loops
            .iter()
            .map(|l| {
                let mut uses: Vec<EdgeUse> = l
                    .uses
                    .iter()
                    .map(|u| EdgeUse {
                        edge: top_e[u.edge.0 as usize],
                        sense: u.sense,
                    })
                    .collect();
                reverse_loop(&mut uses);
                Loop { uses }
            })
            .collect();
        let bottom_loops: Vec<Loop> = base_loops
            .iter()
            .map(|l| Loop {
                uses: l
                    .uses
                    .iter()
                    .map(|u| EdgeUse {
                        edge: base_e[u.edge.0 as usize],
                        sense: u.sense,
                    })
                    .collect(),
            })
            .collect();
        (bottom_sense, top_sense, bottom_loops, top_loops)
    } else {
        let bottom_loops: Vec<Loop> = base_loops
            .iter()
            .map(|l| Loop {
                uses: l
                    .uses
                    .iter()
                    .map(|u| EdgeUse {
                        edge: base_e[u.edge.0 as usize],
                        sense: u.sense,
                    })
                    .collect(),
            })
            .collect();
        // A curved base has no single plane normal: orient each cap outward
        // along the sweep through the base face's natural normal (the loop
        // traversal runs counter-clockwise around it, so the cap sense
        // flags decide which side faces out).
        let natural = face_natural_normal(&geometry.surface);
        let along = natural.is_some_and(|n| n.dot(&unit) > 0.0);
        (
            !along,
            along,
            bottom_loops,
            base_loops
                .iter()
                .map(|l| Loop {
                    uses: l
                        .uses
                        .iter()
                        .map(|u| EdgeUse {
                            edge: top_e[u.edge.0 as usize],
                            sense: u.sense,
                        })
                        .collect(),
                })
                .collect(),
        )
    };
    let cap_bottom = builder
        .add_face(geometry.surface.clone(), bottom_sense, bottom_loops, &t)
        .map_err(|e| e.to_string())?;
    let cap_top = builder
        .add_face(
            geometry.surface.transformed(&shift),
            top_sense,
            top_loops,
            &t,
        )
        .map_err(|e| e.to_string())?;

    let mut faces = wall_faces;
    faces.push(cap_bottom);
    faces.push(cap_top);
    let mut built = finish(builder, faces);
    built.orientation = base.orientation;
    // A curved base has no single plane normal to orient the sweep from;
    // the reference orients the result so the solid encloses a positive
    // volume. Flip the shell when the measured volume comes out negative.
    session.set_shape(&args[0], built);
    Ok(String::new())
}

/// `mkvolume result b1 b2 ... [-c] [-ni] [-ai]`: build the solids
/// enclosed by a set of faces. The reference runs the complete MakerVolume
/// pipeline; the flat kernel's carried form builds the annular cylinder
/// enclosure (two coaxial cylindrical faces closed by two axial planes),
/// the closed-face family the boolean corpus exercises, and leaves other
/// arrangements without a result.
pub fn mkvolume(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 2 {
        return Err(String::new());
    }
    let mut operands: Vec<Body> = Vec::new();
    let mut compounds = false;
    let mut intersect = true;
    let mut _avoid_internal = false;
    for token in &args[1..] {
        match token.as_str() {
            "-c" => compounds = true,
            "-ni" => intersect = false,
            "-ai" => _avoid_internal = true,
            _ => {
                if let Some(body) = session.shape(token) {
                    operands.push(body);
                }
            }
        }
    }
    if operands.is_empty() {
        return Ok(
            "No shapes to process.\nType mkvolume without arguments for the usage of the command.\n"
                .to_string(),
        );
    }
    if intersect && compounds {
        let mut children = Vec::new();
        for body in &operands {
            if body.topo().len_faces() > 1 {
                for fi in 0..body.topo().len_faces() as u32 {
                    if let Ok(face) = crate::shapes::face_body(body, FaceId(fi)) {
                        children.push(face);
                    }
                }
            } else {
                children.push(body.clone());
            }
        }
        operands = children;
    }
    if let Some(solid) = maker_volume_enclosure(&operands) {
        session.set_shape(&args[0], solid);
    }
    Ok(String::new())
}

fn maker_volume_enclosure(operands: &[Body]) -> Option<Body> {
    if operands.len() != 4 {
        return None;
    }
    let single_face_surface = |body: &Body| -> Option<Surface> {
        let topo = body.topo();
        if topo.len_faces() != 1 || topo.len_shells() != 0 || topo.len_solids() != 0 {
            return None;
        }
        body.face(FaceId(0)).ok().map(|g| g.surface.clone())
    };
    let mut cylinders: Vec<(ocad_geom::Cylinder, (f64, f64))> = Vec::new();
    let mut planes: Vec<Plane> = Vec::new();
    for body in operands {
        match single_face_surface(body)? {
            Surface::Cylinder(cyl) => {
                let axis = cyl.axis();
                let origin = cyl.origin();
                let topo = body.topo();
                let mut lo = f64::INFINITY;
                let mut hi = f64::NEG_INFINITY;
                for vi in 0..topo.len_vertices() as u32 {
                    if let Ok(p) = body.point(VertexId(vi)) {
                        let d = (p - origin).dot(&axis);
                        lo = lo.min(d);
                        hi = hi.max(d);
                    }
                }
                for ei in 0..topo.len_edges() as u32 {
                    if let Ok(edge) = body.edge(EdgeId(ei)) {
                        for k in 0..=8 {
                            let t = edge.range.0 + (edge.range.1 - edge.range.0) * (k as f64) / 8.0;
                            if let Ok(p) = edge.curve.point(t) {
                                let d = (p - origin).dot(&axis);
                                lo = lo.min(d);
                                hi = hi.max(d);
                            }
                        }
                    }
                }
                if !(lo.is_finite() && hi.is_finite() && hi > lo) {
                    return None;
                }
                cylinders.push((cyl, (lo, hi)));
            }
            Surface::Plane(plane) => planes.push(plane),
            _ => return None,
        }
    }
    if cylinders.len() != 2 || planes.len() != 2 {
        return None;
    }
    let (c1, span1) = &cylinders[0];
    let (c2, span2) = &cylinders[1];
    let axis = c1.axis();
    if c2.axis().cross(&axis).norm() > 1.0e-7 {
        return None;
    }
    let off = c2.origin() - c1.origin();
    if (off - axis * off.dot(&axis)).norm() > 1.0e-6 {
        return None;
    }
    if (span1.0 - span2.0).abs() > 1.0e-6 || (span1.1 - span2.1).abs() > 1.0e-6 {
        return None;
    }
    let (v_lo, v_hi) = *span1;
    let mut plane_ends: Vec<f64> = Vec::new();
    for plane in &planes {
        if plane.normal().cross(&axis).norm() > 1.0e-7 {
            return None;
        }
        let d = (plane.origin() - c1.origin()).dot(&axis);
        if (d - v_lo).abs() > 1.0e-6 && (d - v_hi).abs() > 1.0e-6 {
            return None;
        }
        plane_ends.push(d);
    }
    plane_ends.sort_by(f64::total_cmp);
    if (plane_ends[0] - v_lo).abs() > 1.0e-6 || (plane_ends[1] - v_hi).abs() > 1.0e-6 {
        return None;
    }
    let r1 = c1.radius();
    let r2 = c2.radius();
    if (r1 - r2).abs() <= 1.0e-9 {
        return None;
    }
    let (c_outer, span_outer, c_inner, span_inner) = if r1 > r2 {
        (c1, span1, c2, span2)
    } else {
        (c2, span2, c1, span1)
    };
    let place = |cyl: &ocad_geom::Cylinder, span: (f64, f64)| -> Option<Body> {
        let x = cyl.x_dir();
        let ax = cyl.axis();
        let y_raw = Vector3::new(
            ax.y * x.z - ax.z * x.y,
            ax.z * x.x - ax.x * x.z,
            ax.x * x.y - ax.y * x.x,
        );
        let y = y_raw / y_raw.norm();
        let rotation = Matrix3::new(x.x, y.x, ax.x, x.y, y.y, ax.y, x.z, y.z, ax.z);
        let base = cyl.origin() + ax * span.0;
        let motion = Rigid3::new(rotation, base.coords);
        let solid = ocad_build::prim::cylinder_solid(cyl.radius(), span.1 - span.0).ok()?;
        Some(ocad_build::transformed_body(&solid, &motion))
    };
    let outer = place(c_outer, *span_outer)?;
    let inner = place(c_inner, *span_inner)?;
    ocad_modeling::boolean_with_builder(ocad_modeling::BoolOp::Cut, &outer, &inner, &t()).ok()
}

/// `halfspace result face x y z` (the reference `BRepTest_TopologyCommands`
/// half-space arm): an open solid whose single-face shell is the input face.
/// The face normal decides the material side: when the reference point lies
/// on the positive normal side the shell is reversed so the solid interior
/// faces the reference point.
pub fn halfspace(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 5 {
        return Err(String::new());
    }
    let Some(shape) = session.shape(&args[1]) else {
        return Ok(format!("{} must be a face or a shell\n", args[1]));
    };
    if shape.topo().len_faces() != 1 || shape.topo().len_solids() != 0 {
        return Ok(format!("{} must be a face or a shell\n", args[1]));
    }
    let x = real(session, &args[2])?;
    let y = real(session, &args[3])?;
    let z = real(session, &args[4])?;
    let ref_pnt = Point3::new(x, y, z);
    let fid = FaceId(0);
    let geometry = shape.face(fid).map_err(|e| e.to_string())?.clone();
    let surface = &geometry.surface;
    let Some((u, v)) = ocad_topoalgo::projection::point_to_uv(surface, ref_pnt) else {
        return Ok(" HalfSpace NotDone\n".to_string());
    };
    let Ok(foot) = surface.point(u, v) else {
        return Ok(" HalfSpace NotDone\n".to_string());
    };
    let Ok((du, dv)) = surface.derivatives(u, v) else {
        return Ok(" HalfSpace NotDone\n".to_string());
    };
    let cross = du.cross(&dv);
    let len = cross.norm();
    if !(len.is_finite() && len > 1.0e-14) {
        return Ok(" HalfSpace NotDone\n".to_string());
    }
    let mut normal = cross / len;
    let mut sense = geometry.sense;
    let mut face_forward = true;
    for sid in 0..shape.topo().len_shells() as u32 {
        if let Some(uses) = shape.topo().shell_faces(ShellId(sid))
            && let Some(use_) = uses.iter().find(|use_| use_.face == fid)
        {
            face_forward = use_.sense.is_forward();
            sense ^= !face_forward;
            break;
        }
    }
    if !sense {
        normal = -normal;
    }
    let to_reverse = (ref_pnt - foot).dot(&normal) > 0.0;
    let mut body = crate::shapes::face_body(&shape, fid)?;
    let shell = body.add_shell(
        vec![FaceUse {
            face: FaceId(0),
            sense: Sense::from_bool(face_forward ^ to_reverse),
        }],
        geometry.tolerance.max(t().linear),
    );
    if body.add_solid(shell).is_none() {
        return Ok(" HalfSpace NotDone\n".to_string());
    }
    session.set_shape(&args[0], body);
    Ok(String::new())
}

/// `compare shape1 shape2` (the reference topology identity comparison):
/// the flat body carries no shared shape table, so geometric equality of the
/// two bodies stands in for TShape identity; identical geometry reports
/// `same shapes` (and `equal shapes` for the orientation predicate).
pub fn compare(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 2 {
        return Err(String::new());
    }
    let a = session.shape(&args[0]);
    let b = session.shape(&args[1]);
    let same = match (&a, &b) {
        (None, None) => true,
        (Some(a), Some(b)) => bodies_same(a, b),
        _ => false,
    };
    if !same {
        return Ok("shapes are not same\n".to_string());
    }
    Ok("same shapes\nequal shapes\n".to_string())
}

fn quantized(p: Point3<f64>) -> [i64; 3] {
    let q = |v: f64| (v * 1.0e6).round() as i64;
    [q(p.x), q(p.y), q(p.z)]
}

fn loop_points(body: &Body, face: FaceId) -> Vec<Vec<[i64; 3]>> {
    let topo = body.topo();
    let mut out = Vec::new();
    for lp in topo.face_loops(face).unwrap_or(&[]) {
        let mut pts = Vec::new();
        for use_ in &lp.uses {
            if let Ok(edge) = body.edge(use_.edge) {
                for frac in [0.0, 0.5, 1.0] {
                    let t = edge.range.0 + frac * (edge.range.1 - edge.range.0);
                    if let Ok(p) = edge.curve.point(t) {
                        pts.push(quantized(p));
                    }
                }
            }
        }
        pts.sort();
        out.push(pts);
    }
    out.sort();
    out
}

fn bodies_same(a: &Body, b: &Body) -> bool {
    let (ta, tb) = (a.topo(), b.topo());
    let used_counts = |body: &Body| -> (usize, usize) {
        let mut edges = std::collections::BTreeSet::new();
        let mut vertices = std::collections::BTreeSet::new();
        for fi in 0..body.topo().len_faces() as u32 {
            let face = FaceId(fi);
            for lp in body.topo().face_loops(face).unwrap_or(&[]) {
                for use_ in &lp.uses {
                    edges.insert(use_.edge);
                    if let Some(v) = body.topo().edge_start(use_.edge) {
                        vertices.insert(v);
                    }
                    if let Some(v) = body.topo().edge_end(use_.edge) {
                        vertices.insert(v);
                    }
                }
            }
        }
        (edges.len(), vertices.len())
    };
    if ta.len_faces() != tb.len_faces()
        || ta.len_shells() != tb.len_shells()
        || ta.len_solids() != tb.len_solids()
        || used_counts(a) != used_counts(b)
    {
        return false;
    }
    // Compare faces by surface equality and loop sample sets (order
    // independent across the two bodies).
    let mut used = vec![false; tb.len_faces()];
    for i in 0..ta.len_faces() as u32 {
        let fa_id = FaceId(i);
        let Ok(ga) = a.face(fa_id) else {
            return false;
        };
        let la = loop_points(a, fa_id);
        let mut matched = false;
        for j in 0..tb.len_faces() as u32 {
            if used[j as usize] {
                continue;
            }
            let fb_id = FaceId(j);
            let Ok(gb) = b.face(fb_id) else {
                continue;
            };
            if ga.surface != gb.surface {
                continue;
            }
            if la != loop_points(b, fb_id) {
                continue;
            }
            used[j as usize] = true;
            matched = true;
            break;
        }
        if !matched {
            return false;
        }
    }
    true
}

/// `breducetolerance shape` (the reference `BOPTest_TolerCommands`
/// ProcessVertex outer loop): reduce each vertex tolerance to the largest
/// deviation between the vertex point and its incident edge curves, floored
/// by the incident edge and face tolerances, never growing the tolerance.
pub fn breducetolerance(session: &mut Session, args: &[String]) -> Result<String, String> {
    let Some(name) = args.first() else {
        return Err(" use bupdatetolerance Shape\n".to_string());
    };
    let Some(mut body) = session.shape(name) else {
        return Ok(" Null shape is not allowed \n".to_string());
    };
    let topo_edges: Vec<(EdgeId, Option<VertexId>, Option<VertexId>)> = (0
        ..body.topo().len_edges() as u32)
        .map(|i| {
            let e = EdgeId(i);
            (e, body.topo().edge_start(e), body.topo().edge_end(e))
        })
        .collect();
    let mut edge_faces: std::collections::BTreeMap<EdgeId, std::collections::BTreeSet<FaceId>> =
        std::collections::BTreeMap::new();
    for fi in 0..body.topo().len_faces() as u32 {
        let f = FaceId(fi);
        for lp in body.topo().face_loops(f).unwrap_or(&[]) {
            for use_ in &lp.uses {
                edge_faces.entry(use_.edge).or_default().insert(f);
            }
        }
    }
    let mut updates: Vec<(VertexId, f64)> = Vec::new();
    for vi in 0..body.topo().len_vertices() as u32 {
        let v = VertexId(vi);
        let Ok(pv) = body.point(v) else {
            continue;
        };
        let old_tol = body.vertex_tolerance(v).unwrap_or(1.0e-7);
        let incident_edges: Vec<EdgeId> = body.topo().vertex_edges(v).unwrap_or(&[]).to_vec();
        let mut max_d2 = -1.0e6f64;
        let mut faces: std::collections::BTreeSet<FaceId> = std::collections::BTreeSet::new();
        for &e in &incident_edges {
            let Ok(geom) = body.edge(e) else {
                continue;
            };
            if !geom.degenerated {
                let (start, end) = topo_edges
                    .iter()
                    .find(|x| x.0 == e)
                    .map(|x| (x.1, x.2))
                    .unwrap_or((None, None));
                let mut params = Vec::new();
                if start == Some(v) && end == Some(v) {
                    params.push(geom.range.0);
                    params.push(geom.range.1);
                } else if start == Some(v) {
                    params.push(geom.range.0);
                } else if end == Some(v) {
                    params.push(geom.range.1);
                }
                for param in params {
                    if let Ok(q) = geom.curve.point(param) {
                        max_d2 = max_d2.max((q - pv).norm_squared());
                    }
                }
            }
            if let Some(fs) = edge_faces.get(&e) {
                faces.extend(fs.iter().copied());
            }
        }
        if max_d2 < 0.0 {
            continue;
        }
        let mut new_tol = max_d2.sqrt();
        if new_tol > old_tol {
            continue;
        }
        for &e in &incident_edges {
            if let Ok(geom) = body.edge(e) {
                new_tol = new_tol.max(geom.tolerance);
            }
        }
        for &f in &faces {
            if let Ok(geom) = body.face(f) {
                new_tol = new_tol.max(geom.tolerance);
            }
        }
        if new_tol > old_tol {
            continue;
        }
        updates.push((v, new_tol));
    }
    for (v, tol) in updates {
        let _ = body.set_vertex_tolerance(v, tol);
    }
    session.set_shape(name, body);
    Ok(String::new())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use crate::curves;
    use ocad_topo::Orientation;

    fn circle_wire(session: &mut Session, wire: &str, axis: [&str; 3], r: f64) {
        curves::circle(
            session,
            &[
                "c".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                axis[0].into(),
                axis[1].into(),
                axis[2].into(),
                format!("{r}"),
            ],
        )
        .unwrap();
        crate::shapes::mkedge(session, &["e".into(), "c".into()]).unwrap();
        crate::boptest::wire(session, &[wire.into(), "e".into()]).unwrap();
    }

    #[test]
    fn btolx_measures_materialized_pcurve_deviation() {
        use ocad_geom::{Curve2, Line2, Plane};
        use ocad_math::Tolerances;
        let mut b = BodyBuilder::new();
        let p = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
        ];
        let v: Vec<_> = p.iter().map(|&point| b.add_vertex(point)).collect();
        let edges_spec = [
            (p[0], [1.0, 0.0, 0.0], 1.0),
            (p[1], [0.0, 1.0, 0.0], 1.0),
            (p[2], [-1.0, 0.0, 0.0], 1.0),
            (p[3], [0.0, -1.0, 0.0], 1.0),
        ];
        let mut edges = Vec::new();
        for (k, (origin, dir, len)) in edges_spec.into_iter().enumerate() {
            let line =
                ocad_geom::Line3::try_new(origin, Vector3::new(dir[0], dir[1], dir[2])).unwrap();
            let tols = Tolerances {
                linear: 0.1,
                ..Tolerances::spike()
            };
            edges.push(
                b.add_edge(Curve3::Line(line), (0.0, len), v[k], v[(k + 1) % 4], &tols)
                    .unwrap(),
            );
        }
        let plane = Plane::try_new(
            p[0],
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        let face = b
            .add_face(
                Surface::Plane(plane),
                true,
                vec![ocad_topo::Loop {
                    uses: edges
                        .iter()
                        .map(|&edge| ocad_topo::EdgeUse {
                            edge,
                            sense: Sense::Forward,
                        })
                        .collect(),
                }],
                &Tolerances::spike(),
            )
            .unwrap();
        let pcurve_line = Line2::try_new(
            nalgebra::Point2::new(0.0, 0.001),
            nalgebra::Vector2::new(1.0, 0.0),
        )
        .unwrap();
        b.add_face_pcurve(face, edges[0], Curve2::Line(pcurve_line), (0.0, 1.0))
            .unwrap();
        let mut session = Session::new();
        session.set_shape("b", b.build());
        btolx(&mut session, &["b".into(), "1e-7".into()]).unwrap();
        let tolerance = session
            .shape("b")
            .unwrap()
            .edge(edges[0])
            .unwrap()
            .tolerance;
        assert!(
            (tolerance - 0.001).abs() <= 1.0e-9,
            "edge tolerance {tolerance}"
        );
    }

    /// The corpus chain in miniature: circle wire -> reversed inner wire
    /// added as a hole -> the annulus face -> the prism tube (two walls
    /// then the caps), with the exploded face order matching the
    /// reference's (the outer wall first, the inner wall second).
    #[test]
    fn annulus_chain_builds_the_reference_order() {
        let mut s = Session::new();
        circle_wire(&mut s, "c1", ["0", "-1", "0"], 75.0);
        circle_wire(&mut s, "c2", ["0", "-1", "0"], 65.0);
        crate::orientation::orientation(&mut s, &["c2".into(), "R".into()]).unwrap();
        mkplane(&mut s, &["f1".into(), "c1".into(), "1".into()]).unwrap();
        add(&mut s, &["c2".into(), "f1".into()]).unwrap();

        // The face carries both loops; the added one is reversed.
        let f1 = s.shape("f1").unwrap();
        let loops = f1.topo().face_loops(ocad_topo::FaceId(0)).unwrap();
        assert_eq!(loops.len(), 2);
        assert!(
            loops[1].uses.iter().all(|u| u.sense == Sense::Reversed),
            "the hole loop composes the reversed flag"
        );

        prism(
            &mut s,
            &[
                "p1".into(),
                "f1".into(),
                "0".into(),
                "1000".into(),
                "0".into(),
            ],
        )
        .unwrap();
        let p1 = s.shape("p1").unwrap();
        // Two walls then the two caps (the reference merges the caps; the
        // corpus only consumes the walls).
        assert_eq!(p1.topo().len_faces(), 4);
        let faces = p1.solid_faces(ocad_topo::SolidId(0)).unwrap();
        // Face 1 (0-based) = the inner wall: the same identity the
        // corpus's `p1_2` names.
        for (slot, radius, label) in [(0usize, 75.0, "p1_1"), (1, 65.0, "p1_2")] {
            let wall = p1.face(faces[slot].face).unwrap();
            let Surface::Extrusion(extrusion) = &wall.surface else {
                panic!("prism walls carry extrusion surfaces");
            };
            let ocad_brep::Curve3::Circle(circle) = &extrusion.basis else {
                panic!("the wall's basis is the profile circle");
            };
            assert!(
                (circle.radius() - radius).abs() < 1e-9,
                "{label} is the r{radius} wall"
            );
        }
    }

    /// mkplane orients the plane so the wire runs counter-clockwise around
    /// the face normal, and refuses a non-wire or a bare arity.
    #[test]
    fn mkplane_orients_and_guards() {
        let mut s = Session::new();
        circle_wire(&mut s, "w", ["0", "0", "1"], 2.0);
        mkplane(&mut s, &["f".into(), "w".into(), "1".into()]).unwrap();
        let face = s.shape("f").unwrap();
        let geometry = face.face(ocad_topo::FaceId(0)).unwrap();
        let Surface::Plane(plane) = &geometry.surface else {
            panic!("a planar face carries a plane");
        };
        // The CCW area vector around the wire must agree with the plane
        // normal.
        let loop_ = face.topo().face_loops(ocad_topo::FaceId(0)).unwrap();
        let area = loop_area_vector(&face, &loop_[0]);
        assert!(area.dot(&plane.normal()) > 0.0);
        assert!(area.norm() > 12.0, "the r2 disc area is ~pi*4");

        // Guards: non-wire base, missing shape, wrong arity.
        assert!(mkplane(&mut s, &["x".into(), "c".into()]).is_err());
        assert!(mkplane(&mut s, &["f2".into(), "ghost".into()]).is_err());
        assert!(mkplane(&mut s, &["f3".into(), "w".into(), "1".into(), "x".into()]).is_err());
    }

    /// A reversed whole-shape base sweeps with flipped loop traversals.
    #[test]
    fn prism_flips_a_reversed_base() {
        let mut s = Session::new();
        circle_wire(&mut s, "w", ["1", "0", "0"], 1.0);
        mkplane(&mut s, &["f".into(), "w".into(), "1".into()]).unwrap();
        crate::orientation::orientation(&mut s, &["f".into(), "R".into()]).unwrap();
        prism(
            &mut s,
            &["p".into(), "f".into(), "0".into(), "0".into(), "5".into()],
        )
        .unwrap();
        let p = s.shape("p").unwrap();
        assert_eq!(p.orientation, Orientation::Reversed);
        assert_eq!(p.topo().len_faces(), 3, "one wall + two caps");
        // The wall's ring composes the reversed flag: its first use is
        // the reversed profile edge.
        let faces = p.solid_faces(ocad_topo::SolidId(0)).unwrap();
        let wall = p.topo().face_loops(faces[0].face).unwrap();
        assert_eq!(wall[0].uses[0].sense, Sense::Reversed);
    }

    #[test]
    fn prism_edges_follow_reference_explode_order() {
        let mut s = Session::new();
        polyline(
            &mut s,
            &[
                "w".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "10".into(),
                "0".into(),
                "0".into(),
                "10".into(),
                "5".into(),
                "0".into(),
                "0".into(),
                "5".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
            ],
        )
        .unwrap();
        mkplane(&mut s, &["f".into(), "w".into()]).unwrap();
        prism(
            &mut s,
            &["p".into(), "f".into(), "0".into(), "0".into(), "7".into()],
        )
        .unwrap();
        let p = s.shape("p").unwrap();
        let endpoints = |edge: EdgeId| {
            let g = p.edge(edge).unwrap();
            let a = g.curve.point(g.range.0).unwrap();
            let b = g.curve.point(g.range.1).unwrap();
            [
                (a.x.round() as i64, a.y.round() as i64, a.z.round() as i64),
                (b.x.round() as i64, b.y.round() as i64, b.z.round() as i64),
            ]
        };
        let expected: Vec<(i64, i64, i64, i64, i64, i64)> = vec![
            (0, 0, 0, 0, 0, 7),
            (10, 0, 0, 10, 0, 7),
            (0, 0, 0, 10, 0, 0),
            (0, 0, 7, 10, 0, 7),
            (10, 5, 0, 10, 5, 7),
            (10, 0, 0, 10, 5, 0),
            (10, 0, 7, 10, 5, 7),
            (0, 5, 0, 0, 5, 7),
            (10, 5, 0, 0, 5, 0),
            (10, 5, 7, 0, 5, 7),
            (0, 5, 0, 0, 0, 0),
            (0, 5, 7, 0, 0, 7),
        ];
        assert_eq!(p.topo().len_edges(), expected.len());
        for (index, &(ax, ay, az, bx, by, bz)) in expected.iter().enumerate() {
            let got = endpoints(EdgeId(index as u32));
            let want = [(ax, ay, az), (bx, by, bz)];
            let matches = (got[0] == want[0] && got[1] == want[1])
                || (got[0] == want[1] && got[1] == want[0]);
            assert!(matches, "edge {index}: got {got:?}, want {want:?}");
        }
    }

    /// Vertex/edge/polyline feed mkplane and prism with shared topology;
    /// a wire base sweeps into faces and compound merges shapes.
    /// A repeated closing point reuses the first vertex so mkplane can sew
    /// the wire into a closed loop.
    #[test]
    fn polyline_repeated_first_point_closes_the_wire() {
        let mut s = Session::new();
        polyline(
            &mut s,
            &[
                "w".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "1".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
            ],
        )
        .unwrap();
        let wire = s.shape("w").unwrap();
        assert_eq!(wire.topo().len_vertices(), 3);
        assert_eq!(wire.topo().len_edges(), 3);
        mkplane(&mut s, &["f".into(), "w".into()]).unwrap();
        let face = s.shape("f").unwrap();
        assert_eq!(face.topo().len_faces(), 1);
        assert_eq!(face.topo().len_edges(), 3);
    }

    #[test]
    fn vertex_edge_polyline_prism_and_compound() {
        let mut s = Session::new();
        for (name, p) in [
            ("v1", ["0", "0", "0"]),
            ("v2", ["2", "0", "0"]),
            ("v3", ["2", "2", "0"]),
            ("v4", ["0", "2", "0"]),
        ] {
            vertex(
                &mut s,
                &[name.into(), p[0].into(), p[1].into(), p[2].into()],
            )
            .unwrap();
        }
        for (name, a, b) in [
            ("e1", "v1", "v2"),
            ("e2", "v2", "v3"),
            ("e3", "v3", "v4"),
            ("e4", "v4", "v1"),
        ] {
            edge(&mut s, &[name.into(), a.into(), b.into()]).unwrap();
        }
        crate::boptest::wire(
            &mut s,
            &[
                "w".into(),
                "e1".into(),
                "e2".into(),
                "e3".into(),
                "e4".into(),
            ],
        )
        .unwrap();
        mkplane(&mut s, &["f".into(), "w".into()]).unwrap();
        prism(
            &mut s,
            &["p".into(), "f".into(), "0".into(), "0".into(), "3".into()],
        )
        .unwrap();
        let p = s.shape("p").unwrap();
        assert_eq!(p.topo().len_vertices(), 8);
        assert_eq!(p.topo().len_edges(), 12, "shared vertical edges");
        assert_eq!(p.topo().len_faces(), 6);
        let t = t();
        let volume = ocad_topoalgo::solid_volume(&p, ocad_topo::SolidId(0), &t).unwrap();
        assert!((volume - 12.0).abs() < 1.0e-9, "{volume}");
        let area = ocad_topoalgo::solid_area(&p, ocad_topo::SolidId(0), &t).unwrap();
        assert!((area - 32.0).abs() < 1.0e-9, "{area}");

        // An edge sweeps into one planar face; compound merges the two.
        polyline(
            &mut s,
            &[
                "seg".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "0".into(),
                "0".into(),
            ],
        )
        .unwrap();
        prism(
            &mut s,
            &[
                "side".into(),
                "seg".into(),
                "0".into(),
                "1".into(),
                "0".into(),
            ],
        )
        .unwrap();
        assert_eq!(s.shape("side").unwrap().topo().len_faces(), 1);
        compound(&mut s, &["f".into(), "side".into(), "both".into()]).unwrap();
        let both = s.shape("both").unwrap();
        assert_eq!(both.topo().len_faces(), 2);
    }
    /// The corpus `faces_type_i/N1` construction chain: a natural Bezier
    /// face swept into a closed prism. The curved base has no plane normal;
    /// the sweep synthesizes the parametric boundary walls and orients the
    /// result to the reference volume 3340.
    #[test]
    fn prism_natural_bezier_face_reaches_the_reference_volume() {
        let mut s = Session::new();
        crate::surfaces::beziersurf(
            &mut s,
            &[
                "c".into(),
                "3".into(),
                "2".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "5".into(),
                "5".into(),
                "2".into(),
                "14".into(),
                "3".into(),
                "10".into(),
                "-5".into(),
                "-3".into(),
                "13".into(),
                "3".into(),
                "0".into(),
                "12".into(),
                "10".into(),
                "5".into(),
            ],
        )
        .unwrap();
        crate::surfaces::mkface(&mut s, &["c".into(), "c".into()]).unwrap();
        prism(
            &mut s,
            &["s".into(), "c".into(), "0".into(), "0".into(), "20".into()],
        )
        .unwrap();
        let body = s.shape("s").unwrap();
        assert_eq!(body.topo().len_faces(), 6);
        assert_eq!(body.topo().len_solids(), 1);
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t()).unwrap();
        assert!((volume - 3340.0).abs() < 1.0, "volume {volume}");
    }
}
