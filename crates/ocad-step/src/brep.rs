//! STEP topology records to B-rep bodies (the WP1.6 bridge, minimal
//! subset): one [`solid_body`] builds an oriented [`Body`] from a
//! [`MANIFOLD_SOLID_BREP`] record, binding the mapped analytic surfaces
//! and curves, orienting each face's loops by its bounds' roles (outer
//! counter-clockwise around the outward normal, holes clockwise) so
//! downstream measurement and classification can sum signed areas
//! directly.
//!
//! Edge parameter ranges are projections of the end vertices onto the
//! carried curve (not the curve's natural domain), and `EDGE_CURVE`
//! orientation is resolved into the stored edge direction plus the loop
//! use sense. A vertex off its curve by more than the strict linear
//! tolerance is accepted up to a bounded gap and recorded on the edge,
//! mirroring the reference reader's tolerance raising.
//!
//! The caller applies placement transforms with
//! [`ocad_build::transformed_body`]; this module reads file coordinates
//! only.

use std::collections::BTreeMap;

use nalgebra::Point3;
use ocad_brep::{Body, Curve3, EdgeGeometry, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::BSplineCurve;
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, VertexId};

use crate::geom::{
    EdgeCurveRecord, MappedCurve, MappedFile, MappedPoint, MappedSurface, VertexLoopRecord,
};

/// Largest vertex-to-curve gap accepted at import (internal millimetres
/// after unit conversion). The reference reader raises vertex tolerances to
/// the projected gap; this cap keeps a misassociated curve from being
/// silently accepted.
const MAX_VERTEX_GAP: f64 = 1e-2;

/// Loader failures, all typed.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum BrepError {
    /// A referenced record is missing.
    #[error("record {0} is missing")]
    Missing(&'static str),
    /// A referenced record exists but its geometry did not map.
    #[error("geometry for {0} did not map")]
    Unmapped(&'static str),
    /// The low-level builder rejected the assembled piece.
    #[error("builder rejected {entity}: {reason}")]
    Rejected {
        /// The entity kind.
        entity: &'static str,
        /// The builder's reason.
        reason: String,
    },
}

/// The world position of one STEP vertex (through its `VERTEX_POINT`).
fn vertex_position(file: &MappedFile, vertex: u64) -> Result<Point3<f64>, BrepError> {
    let vp = file
        .vertex_points
        .iter()
        .find(|v| v.id == vertex)
        .ok_or(BrepError::Missing("vertex"))?;
    match file.model.point(vp.point) {
        Some(MappedPoint::P3(p)) => Ok(*p),
        _ => Err(BrepError::Unmapped("vertex point")),
    }
}

/// Parameter of the closest point of a B-spline curve to `p`: a coarse
/// deterministic sample bracket followed by golden-section refinement. The
/// projection is what ties an edge's endpoint vertices to its parameter
/// range (the range is not the spline's full knot domain in general).
fn project_onto_spline(curve: &BSplineCurve, p: Point3<f64>) -> f64 {
    let (t0, t1) = curve.domain();
    let span = t1 - t0;
    if !span.is_finite() || span <= 0.0 {
        return t0;
    }
    const SAMPLES: usize = 64;
    let mut best_index = 0usize;
    let mut best_distance = f64::INFINITY;
    for i in 0..=SAMPLES {
        let t = t0 + span * (i as f64 / SAMPLES as f64);
        if let Ok(q) = curve.point(t) {
            let d = (q - p).norm_squared();
            if d < best_distance {
                best_distance = d;
                best_index = i;
            }
        }
    }
    let mut lo = if best_index == 0 {
        t0
    } else {
        t0 + span * ((best_index - 1) as f64 / SAMPLES as f64)
    };
    let mut hi = if best_index == SAMPLES {
        t1
    } else {
        t0 + span * ((best_index + 1) as f64 / SAMPLES as f64)
    };
    let distance = |t: f64| {
        curve
            .point(t)
            .map(|q| (q - p).norm_squared())
            .unwrap_or(f64::INFINITY)
    };
    let phi = (5.0_f64.sqrt() - 1.0) / 2.0;
    let mut c = hi - phi * (hi - lo);
    let mut d = lo + phi * (hi - lo);
    let mut fc = distance(c);
    let mut fd = distance(d);
    for _ in 0..80 {
        if hi - lo <= 1e-15 * span.abs().max(1.0) {
            break;
        }
        if fc < fd {
            hi = d;
            d = c;
            fd = fc;
            c = hi - phi * (hi - lo);
            fc = distance(c);
        } else {
            lo = c;
            c = d;
            fc = fd;
            d = lo + phi * (hi - lo);
            fd = distance(d);
        }
    }
    let mut best_t = (lo + hi) / 2.0;
    let mut best = distance(best_t);
    for candidate in [t0, t1, lo, hi] {
        let d = distance(candidate);
        if d < best {
            best = d;
            best_t = candidate;
        }
    }
    best_t.clamp(t0, t1)
}

/// One assembled edge: the curve with its vertex-projected range, the two
/// stored edge endpoints (curve-forward order), and the largest endpoint
/// gap left after projection.
struct EdgeAssembly {
    curve: Curve3,
    range: (f64, f64),
    start_vertex: u64,
    end_vertex: u64,
    gap: f64,
}

/// Computes an edge's curve, ascending parameter range, and stored endpoint
/// vertices. `same_sense` says whether the curve's own direction agrees with
/// the edge's topological start-to-end direction, so the curve-forward
/// endpoints swap when it is false.
fn assemble_edge(
    file: &MappedFile,
    ec: &EdgeCurveRecord,
    t: &Tolerances,
) -> Result<EdgeAssembly, BrepError> {
    let (forward_start, forward_end) = if ec.same_sense {
        (ec.start, ec.end)
    } else {
        (ec.end, ec.start)
    };
    let p0 = vertex_position(file, forward_start)?;
    let p1 = vertex_position(file, forward_end)?;
    let (curve, range, start_vertex, end_vertex) = match file.model.curve(ec.curve) {
        Some(MappedCurve::Line(line, magnitude)) => {
            let d = line.derivative();
            let mut t0 = (p0 - line.origin()).dot(&d);
            let mut t1 = (p1 - line.origin()).dot(&d);
            let mut sv = forward_start;
            let mut ev = forward_end;
            if t0 > t1 {
                std::mem::swap(&mut t0, &mut t1);
                std::mem::swap(&mut sv, &mut ev);
            }
            let range = if (t1 - t0).abs() > 1e-12 {
                (t0, t1)
            } else {
                (t0, t0 + *magnitude)
            };
            (Curve3::Line(line.clone()), range, sv, ev)
        }
        Some(MappedCurve::Circle(circle)) => {
            let angle = |p: &Point3<f64>| {
                let v = p - circle.center();
                ocad_math::deterministic::atan2(v.dot(&circle.y_dir()), v.dot(&circle.x_dir()))
                    .rem_euclid(std::f64::consts::TAU)
            };
            let a0 = angle(&p0);
            let a1 = angle(&p1);
            let same_point = (p1 - p0).norm() <= t.linear.max(1e-12);
            let mut delta = (a1 - a0).rem_euclid(std::f64::consts::TAU);
            if same_point || delta <= 1e-12 {
                delta = std::f64::consts::TAU;
            }
            (
                Curve3::Circle(circle.clone()),
                (a0, a0 + delta),
                forward_start,
                forward_end,
            )
        }
        Some(MappedCurve::Ellipse(ellipse)) => {
            let angle = |p: &Point3<f64>| {
                let v = p - ellipse.center();
                let cos_component = v.dot(&ellipse.x_dir()) / ellipse.major_radius();
                let sin_component = v.dot(&ellipse.y_dir()) / ellipse.minor_radius();
                ocad_math::deterministic::atan2(sin_component, cos_component)
                    .rem_euclid(std::f64::consts::TAU)
            };
            let a0 = angle(&p0);
            let a1 = angle(&p1);
            let same_point = (p1 - p0).norm() <= t.linear.max(1e-12);
            let mut delta = (a1 - a0).rem_euclid(std::f64::consts::TAU);
            if same_point || delta <= 1e-12 {
                delta = std::f64::consts::TAU;
            }
            (
                Curve3::Ellipse(ellipse.clone()),
                (a0, a0 + delta),
                forward_start,
                forward_end,
            )
        }
        Some(MappedCurve::Spline(s)) => {
            let (d0, d1) = s.domain();
            let closed = match (s.point(d0), s.point(d1)) {
                (Ok(a), Ok(b)) => (a - b).norm() <= t.linear.max(1e-9),
                _ => false,
            };
            let same_point = (p1 - p0).norm() <= t.linear.max(1e-9);
            if (ec.start == ec.end || same_point) && closed {
                (
                    Curve3::Spline(s.clone()),
                    (d0, d1),
                    forward_start,
                    forward_end,
                )
            } else {
                let mut t0 = project_onto_spline(s, p0).clamp(d0, d1);
                let mut t1 = project_onto_spline(s, p1).clamp(d0, d1);
                let mut sv = forward_start;
                let mut ev = forward_end;
                if t0 > t1 {
                    std::mem::swap(&mut t0, &mut t1);
                    std::mem::swap(&mut sv, &mut ev);
                }
                if (t1 - t0).abs() <= 1e-12 {
                    t0 = d0;
                    t1 = d1;
                }
                (Curve3::Spline(s.clone()), (t0, t1), sv, ev)
            }
        }
        None => return Err(BrepError::Unmapped("edge curve")),
    };
    let start_point = vertex_position(file, start_vertex)?;
    let end_point = vertex_position(file, end_vertex)?;
    let q0 = curve
        .point(range.0)
        .map_err(|_| BrepError::Unmapped("edge curve"))?;
    let q1 = curve
        .point(range.1)
        .map_err(|_| BrepError::Unmapped("edge curve"))?;
    let gap = (q0 - start_point).norm().max((q1 - end_point).norm());
    Ok(EdgeAssembly {
        curve,
        range,
        start_vertex,
        end_vertex,
        gap,
    })
}

/// Adds a non-degenerate edge, using strict validation for exact endpoints
/// and the unchecked append (with the measured tolerance) for a bounded
/// endpoint gap. `precision` is the tolerance floor derived from the
/// caller's strict tolerance and the file's stated uncertainty.
fn add_edge_with_gap(
    builder: &mut BodyBuilder,
    edge: EdgeAssembly,
    start: VertexId,
    end: VertexId,
    t: &Tolerances,
    precision: f64,
) -> Result<EdgeId, BrepError> {
    let result = if edge.gap <= t.linear && precision <= t.linear {
        builder.add_edge(edge.curve, edge.range, start, end, t)
    } else if edge.gap <= precision && precision > t.linear {
        builder.add_edge_unchecked(edge.curve, edge.range, start, end, precision)
    } else if edge.gap.is_finite() && edge.gap <= MAX_VERTEX_GAP {
        let tolerance = (edge.gap * 1.000001).max(precision);
        builder.add_edge_unchecked(edge.curve, edge.range, start, end, tolerance)
    } else {
        return Err(BrepError::Rejected {
            entity: "edge",
            reason: format!("endpoint gap {:.6e} exceeds the import limit", edge.gap),
        });
    };
    result.map_err(|e| BrepError::Rejected {
        entity: "edge",
        reason: e.to_string(),
    })
}

/// Builds one oriented solid body from a `MANIFOLD_SOLID_BREP` record.
pub fn solid_body(file: &MappedFile, solid_id: u64, t: &Tolerances) -> Result<Body, BrepError> {
    let solid = file
        .solids
        .iter()
        .find(|s| s.id == solid_id)
        .ok_or(BrepError::Missing("solid"))?;
    let shell = file
        .shells
        .iter()
        .find(|s| s.id == solid.shell)
        .ok_or(BrepError::Missing("shell"))?;
    // The solid's own entity set, walked down the shell membership.
    let mut face_ids: Vec<u64> = Vec::new();
    for face in &shell.faces {
        face_ids.push(*face);
    }
    let faces: Vec<&crate::geom::FaceRecord> = face_ids
        .iter()
        .filter_map(|id| file.faces.iter().find(|f| f.id == *id))
        .collect();
    let bound_of = |id: u64| file.bounds.iter().find(|b| b.id == id);
    let loop_of = |id: u64| file.loops.iter().find(|l| l.id == id);
    let vertex_loop_of = |id: u64| file.vertex_loops.iter().find(|l| l.id == id);
    let mut edge_ids: Vec<u64> = Vec::new();
    let mut vertex_ids: Vec<u64> = Vec::new();
    let mut vertex_loop_ids: Vec<u64> = Vec::new();
    for face in &faces {
        for bound_id in &face.bounds {
            let Some(bound) = bound_of(*bound_id) else {
                return Err(BrepError::Missing("bound"));
            };
            if let Some(loop_record) = loop_of(bound.bound) {
                for oe in &loop_record.edges {
                    let Some(oriented) = file.oriented_edges.iter().find(|x| x.id == *oe) else {
                        return Err(BrepError::Missing("oriented edge"));
                    };
                    if !edge_ids.contains(&oriented.element) {
                        edge_ids.push(oriented.element);
                    }
                }
            } else if let Some(vertex_loop) = vertex_loop_of(bound.bound) {
                if !vertex_loop_ids.contains(&vertex_loop.id) {
                    vertex_loop_ids.push(vertex_loop.id);
                }
                if !vertex_ids.contains(&vertex_loop.vertex) {
                    vertex_ids.push(vertex_loop.vertex);
                }
            } else {
                return Err(BrepError::Missing("loop"));
            }
        }
    }
    for ec in &file.edge_curves {
        if edge_ids.contains(&ec.id) {
            for v in [ec.start, ec.end] {
                if !vertex_ids.contains(&v) {
                    vertex_ids.push(v);
                }
            }
        }
    }
    let mut builder = BodyBuilder::new();
    // Vertices.
    let mut vertex_map: BTreeMap<u64, VertexId> = BTreeMap::new();
    for vid in &vertex_ids {
        let vp = file
            .vertex_points
            .iter()
            .find(|v| v.id == *vid)
            .ok_or(BrepError::Missing("vertex"))?;
        let Some(MappedPoint::P3(p)) = file.model.point(vp.point) else {
            return Err(BrepError::Unmapped("vertex point"));
        };
        vertex_map.insert(vp.id, builder.add_vertex(*p));
    }
    // Edges: parameter ranges come from the projected end vertices.
    let precision = t.linear.max(file.uncertainty_mm.unwrap_or(0.0));
    let mut edge_map: BTreeMap<u64, EdgeId> = BTreeMap::new();
    let mut edge_topo_agrees: BTreeMap<u64, bool> = BTreeMap::new();
    let edge_curves: Vec<&EdgeCurveRecord> = edge_ids
        .iter()
        .filter_map(|id| file.edge_curves.iter().find(|e| e.id == *id))
        .collect();
    for ec in &edge_curves {
        let assembled = assemble_edge(file, ec, t)?;
        let start = vertex_map
            .get(&assembled.start_vertex)
            .copied()
            .ok_or(BrepError::Missing("vertex"))?;
        let end = vertex_map
            .get(&assembled.end_vertex)
            .copied()
            .ok_or(BrepError::Missing("vertex"))?;
        let topo_agrees = if ec.start == ec.end {
            ec.same_sense
        } else {
            assembled.start_vertex == ec.start
        };
        let id = add_edge_with_gap(&mut builder, assembled, start, end, t, precision)?;
        edge_map.insert(ec.id, id);
        edge_topo_agrees.insert(ec.id, topo_agrees);
    }
    // Vertex loops become a single degenerated edge at the loop vertex.
    let mut degenerate_edges: BTreeMap<u64, EdgeId> = BTreeMap::new();
    for loop_id in &vertex_loop_ids {
        let vertex_loop: &VertexLoopRecord =
            vertex_loop_of(*loop_id).ok_or(BrepError::Missing("vertex loop"))?;
        let vertex = vertex_map
            .get(&vertex_loop.vertex)
            .copied()
            .ok_or(BrepError::Missing("vertex"))?;
        let edge = builder
            .add_degenerated_edge(vertex, t)
            .map_err(|e| BrepError::Rejected {
                entity: "degenerated edge",
                reason: e.to_string(),
            })?;
        degenerate_edges.insert(*loop_id, edge);
    }
    // Faces: bounds (with role and orientation) over oriented edge loops.
    let mut face_map: BTreeMap<u64, FaceId> = BTreeMap::new();
    for face in &faces {
        let surface = match file.model.surface(face.surface) {
            Some(MappedSurface::Plane(p)) => Surface::Plane(p.clone()),
            Some(MappedSurface::Cylinder(c)) => Surface::Cylinder(c.clone()),
            Some(MappedSurface::Cone(c)) => Surface::Cone(c.clone()),
            Some(MappedSurface::Sphere(s)) => Surface::Sphere(s.clone()),
            Some(MappedSurface::Torus(s)) => Surface::Torus(s.clone()),
            Some(MappedSurface::Spline(s)) => Surface::Spline(s.clone()),
            None => return Err(BrepError::Unmapped("face surface")),
        };
        let mut loops = Vec::new();
        for bound_id in &face.bounds {
            let bound = file
                .bounds
                .iter()
                .find(|b| b.id == *bound_id)
                .ok_or(BrepError::Missing("bound"))?;
            let mut uses = Vec::new();
            if let Some(&edge) = degenerate_edges.get(&bound.bound) {
                uses.push(EdgeUse {
                    edge,
                    sense: Sense::Forward,
                });
            } else {
                let loop_record = file
                    .loops
                    .iter()
                    .find(|l| l.id == bound.bound)
                    .ok_or(BrepError::Missing("loop"))?;
                for oe in &loop_record.edges {
                    let oriented = file
                        .oriented_edges
                        .iter()
                        .find(|x| x.id == *oe)
                        .ok_or(BrepError::Missing("oriented edge"))?;
                    let edge = edge_map
                        .get(&oriented.element)
                        .copied()
                        .ok_or(BrepError::Missing("edge"))?;
                    let topo_agrees = *edge_topo_agrees
                        .get(&oriented.element)
                        .ok_or(BrepError::Missing("edge"))?;
                    let forward = if topo_agrees {
                        oriented.orientation
                    } else {
                        !oriented.orientation
                    };
                    uses.push(EdgeUse {
                        edge,
                        sense: Sense::from_bool(forward),
                    });
                }
            }
            if !bound.orientation {
                uses = uses
                    .into_iter()
                    .rev()
                    .map(|u| EdgeUse {
                        edge: u.edge,
                        sense: u.sense.flipped(),
                    })
                    .collect();
            }
            loops.push(Loop { uses });
        }
        let id = builder
            .add_face(surface, face.same_sense, loops, t)
            .map_err(|e| BrepError::Rejected {
                entity: "face",
                reason: e.to_string(),
            })?;
        face_map.insert(face.id, id);
    }
    // Rebuild with the role-oriented loops (outer CCW, holes CW).
    let mut oriented = BodyBuilder::new();
    let built = builder.build();
    let topo = built.topo();
    for i in 0..topo.len_vertices() {
        let p = built
            .point(VertexId(i as u32))
            .map_err(|_| BrepError::Missing("vertex"))?;
        oriented.add_vertex(p);
    }
    for i in 0..topo.len_edges() {
        let edge = EdgeId(i as u32);
        let geometry = built
            .edge(edge)
            .map_err(|_| BrepError::Missing("edge"))?
            .clone();
        let (s, e) = (
            topo.edge_start(edge)
                .ok_or(BrepError::Missing("edge start"))?,
            topo.edge_end(edge).ok_or(BrepError::Missing("edge end"))?,
        );
        if geometry.degenerated {
            let edge_tolerance = Tolerances {
                linear: geometry.tolerance,
                angular: t.angular,
            };
            oriented
                .add_degenerated_edge(s, &edge_tolerance)
                .map_err(|e| BrepError::Rejected {
                    entity: "degenerated edge",
                    reason: e.to_string(),
                })?;
        } else {
            oriented
                .add_edge_unchecked(geometry.curve, geometry.range, s, e, geometry.tolerance)
                .map_err(|e| BrepError::Rejected {
                    entity: "edge",
                    reason: e.to_string(),
                })?;
        }
    }
    // The built body's faces sit in `faces` order (the shell order).
    for (face_index, face) in faces.iter().enumerate() {
        let built_face = FaceId(face_index as u32);
        let Some(built_geometry) = built.face(built_face).ok().cloned() else {
            continue;
        };
        let mut outer_flags = Vec::new();
        for bound_id in &face.bounds {
            let bound = file.bounds.iter().find(|b| b.id == *bound_id);
            outer_flags.push(bound.is_some_and(|b| b.outer));
        }
        let loops =
            ocad_topoalgo::orient_face_loops(&built, built_face, &outer_flags).map_err(|e| {
                BrepError::Rejected {
                    entity: "face orientation",
                    reason: format!("face {}: {e}", face.id),
                }
            })?;
        oriented
            .add_face(built_geometry.surface, built_geometry.sense, loops, t)
            .map_err(|e| BrepError::Rejected {
                entity: "face",
                reason: e.to_string(),
            })?;
    }
    let mut face_uses = Vec::new();
    for face in &shell.faces {
        let id = face_map
            .get(face)
            .copied()
            .ok_or(BrepError::Missing("face"))?;
        face_uses.push(FaceUse {
            face: id,
            sense: Sense::Forward,
        });
    }
    let shell = oriented
        .add_shell(face_uses, t)
        .map_err(|e| BrepError::Rejected {
            entity: "shell",
            reason: e.to_string(),
        })?;
    oriented.add_solid(shell).map_err(|e| BrepError::Rejected {
        entity: "solid",
        reason: e.to_string(),
    })?;
    Ok(oriented.build())
}

/// Unused alias kept for callers reaching for the edge payload type.
pub type LoadedEdgeGeometry = EdgeGeometry;

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::geom::GeometryMapper;
    use crate::parser::Driver;

    fn parse_text(text: &str) -> MappedFile {
        let mut driver = Driver::new();
        let mut mapper = GeometryMapper::new();
        driver.feed(text.as_bytes(), &mut mapper).unwrap();
        driver.finish(&mut mapper).unwrap();
        mapper.finalize().unwrap()
    }

    #[test]
    fn vertex_loop_builds_a_degenerated_edge() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CIRCLE('',#4,10.);\n\
#6=CARTESIAN_POINT('',(10.,0.,0.));\n\
#7=VERTEX_POINT('',#6);\n\
#8=EDGE_CURVE('',#7,#7,#5,.T.);\n\
#9=ORIENTED_EDGE('',*,*,#8,.T.);\n\
#10=EDGE_LOOP('',(#9));\n\
#11=FACE_OUTER_BOUND('',#10,.T.);\n\
#12=CARTESIAN_POINT('',(0.,0.,0.));\n\
#13=DIRECTION('',(0.,0.,-1.));\n\
#14=DIRECTION('',(1.,0.,0.));\n\
#15=AXIS2_PLACEMENT_3D('',#12,#13,#14);\n\
#16=CONICAL_SURFACE('',#15,10.,0.3217505543966422);\n\
#17=CARTESIAN_POINT('',(0.,0.,30.));\n\
#18=VERTEX_POINT('',#17);\n\
#19=VERTEX_LOOP('',#18);\n\
#20=FACE_BOUND('',#19,.T.);\n\
#21=ADVANCED_FACE('',(#11,#20),#16,.T.);\n\
#22=CLOSED_SHELL('',(#21));\n\
#23=MANIFOLD_SOLID_BREP('',#22);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        assert_eq!(file.vertex_loops.len(), 1);
        let body = solid_body(&file, 23, &Tolerances::spike()).unwrap();
        assert_eq!(body.topo().len_vertices(), 2);
        assert_eq!(body.topo().len_edges(), 2);
        let face = FaceId(0);
        let loops = body.topo().face_loops(face).unwrap();
        assert_eq!(loops.len(), 2);
        let degenerate = (0..2u32)
            .map(EdgeId)
            .filter(|e| body.edge(*e).unwrap().degenerated)
            .count();
        assert_eq!(degenerate, 1);
    }

    #[test]
    fn false_same_sense_line_edge_uses_curve_forward_range() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(1.,0.,0.));\n\
#3=VECTOR('',#2,1.);\n\
#4=LINE('',#1,#3);\n\
#5=CARTESIAN_POINT('',(1.,0.,0.));\n\
#6=VERTEX_POINT('',#5);\n\
#7=CARTESIAN_POINT('',(0.,0.,0.));\n\
#8=VERTEX_POINT('',#7);\n\
#9=EDGE_CURVE('',#6,#8,#4,.F.);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let ec = file.edge_curves.iter().find(|e| e.id == 9).unwrap();
        let assembled = assemble_edge(&file, ec, &Tolerances::spike()).unwrap();
        assert_eq!(assembled.start_vertex, 8);
        assert_eq!(assembled.end_vertex, 6);
        assert!((assembled.range.0 - 0.0).abs() < 1e-12);
        assert!((assembled.range.1 - 1.0).abs() < 1e-12);
        assert!(assembled.gap < 1e-12);
    }

    #[test]
    fn edge_geometry_dereferences_surface_curve_to_its_basis_curve() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CIRCLE('',#4,10.);\n\
#6=CARTESIAN_POINT('',(10.,0.,0.));\n\
#7=VERTEX_POINT('',#6);\n\
#8=CARTESIAN_POINT('',(0.,10.,0.));\n\
#9=VERTEX_POINT('',#8);\n\
#10=SURFACE_CURVE('',#5,(),.CURVE_3D.);\n\
#11=EDGE_CURVE('',#7,#9,#10,.T.);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let ec = file.edge_curves.iter().find(|e| e.id == 11).unwrap();
        let assembled = assemble_edge(&file, ec, &Tolerances::spike()).unwrap();
        assert!(matches!(assembled.curve, Curve3::Circle(_)));
        assert!((assembled.range.0 - 0.0).abs() < 1e-12);
        assert!((assembled.range.1 - std::f64::consts::FRAC_PI_2).abs() < 1e-12);
        assert!(assembled.gap < 1e-12);
    }

    #[test]
    fn spline_edge_range_is_projected_from_its_vertices() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(1.,0.,0.));\n\
#3=CARTESIAN_POINT('',(2.,0.,0.));\n\
#4=CARTESIAN_POINT('',(3.,0.,0.));\n\
#5=CARTESIAN_POINT('',(0.5,0.,0.));\n\
#6=VERTEX_POINT('',#5);\n\
#7=CARTESIAN_POINT('',(2.5,0.,0.));\n\
#8=VERTEX_POINT('',#7);\n\
#9=B_SPLINE_CURVE_WITH_KNOTS('',3,(#1,#2,#3,#4),.UNSPECIFIED.,.F.,.F.,(4,4),(0.,1.),.UNSPECIFIED.);\n\
#10=EDGE_CURVE('',#6,#8,#9,.T.);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let ec = file.edge_curves.iter().find(|e| e.id == 10).unwrap();
        let assembled = assemble_edge(&file, ec, &Tolerances::spike()).unwrap();
        assert!((assembled.range.0 - 1.0 / 6.0).abs() < 1e-5);
        assert!((assembled.range.1 - 5.0 / 6.0).abs() < 1e-5);
        assert!(assembled.gap < 1e-9);
    }
}
