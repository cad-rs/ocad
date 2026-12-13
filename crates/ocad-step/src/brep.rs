//! STEP topology records to B-rep bodies (the WP1.6 bridge, minimal
//! subset): one [`solid_body`] builds an oriented [`Body`] from a
//! [`MANIFOLD_SOLID_BREP`] record, binding the mapped analytic surfaces
//! and curves, orienting each face's loops by its bounds' roles (outer
//! counter-clockwise around the outward normal, holes clockwise) so
//! downstream measurement and classification can sum signed areas
//! directly.
//!
//! The caller applies placement transforms with
//! [`ocad_build::transformed_body`]; this module reads file coordinates
//! only.

use std::collections::BTreeMap;

use nalgebra::Point3;
use ocad_brep::{Body, Curve3, EdgeGeometry, Surface};
use ocad_build::BodyBuilder;
use ocad_math::Tolerances;
use ocad_topo::{EdgeUse, FaceUse, Loop, Sense};

use crate::geom::{MappedCurve, MappedFile, MappedPoint, MappedSurface};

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
    let mut edge_ids: Vec<u64> = Vec::new();
    let mut vertex_ids: Vec<u64> = Vec::new();
    for face in &faces {
        for bound_id in &face.bounds {
            let Some(bound) = bound_of(*bound_id) else {
                return Err(BrepError::Missing("bound"));
            };
            let Some(loop_record) = loop_of(bound.bound) else {
                return Err(BrepError::Missing("loop"));
            };
            for oe in &loop_record.edges {
                let Some(oriented) = file.oriented_edges.iter().find(|x| x.id == *oe) else {
                    return Err(BrepError::Missing("oriented edge"));
                };
                if !edge_ids.contains(&oriented.element) {
                    edge_ids.push(oriented.element);
                }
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
    let mut vertex_map: BTreeMap<u64, ocad_topo::VertexId> = BTreeMap::new();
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
    // Edges: the parameter range comes from the projected end vertices.
    let mut edge_map: BTreeMap<u64, ocad_topo::EdgeId> = BTreeMap::new();
    let edge_curves: Vec<&crate::geom::EdgeCurveRecord> = edge_ids
        .iter()
        .filter_map(|id| file.edge_curves.iter().find(|e| e.id == *id))
        .collect();
    for ec in &edge_curves {
        let start = vertex_map
            .get(&ec.start)
            .copied()
            .ok_or(BrepError::Missing("vertex"))?;
        let end = vertex_map
            .get(&ec.end)
            .copied()
            .ok_or(BrepError::Missing("vertex"))?;
        let (curve, range) = match file.model.curve(ec.curve) {
            Some(MappedCurve::Line(line, magnitude)) => {
                let start_p = vertex_position(file, ec.start)?;
                let end_p = vertex_position(file, ec.end)?;
                let d = line.derivative();
                let t0 = (start_p - line.origin()).dot(&d);
                let t1 = (end_p - line.origin()).dot(&d);
                let range = if (t1 - t0).abs() > 1e-12 {
                    (t0.min(t1), t0.max(t1))
                } else {
                    (0.0, *magnitude)
                };
                (Curve3::Line(line.clone()), range)
            }
            Some(MappedCurve::Circle(circle)) => {
                let start_p = vertex_position(file, ec.start)?;
                let end_p = vertex_position(file, ec.end)?;
                let angle = |p: &Point3<f64>| {
                    let v = p - circle.center();
                    ocad_math::deterministic::atan2(v.dot(&circle.y_dir()), v.dot(&circle.x_dir()))
                        .rem_euclid(std::f64::consts::TAU)
                };
                let a0 = angle(&start_p);
                let a1 = angle(&end_p);
                let range = if (a1 - a0).abs() < 1e-12 {
                    (a0, a0 + std::f64::consts::TAU)
                } else if a1 > a0 {
                    (a0, a1)
                } else {
                    (a0, a1 + std::f64::consts::TAU)
                };
                (Curve3::Circle(circle.clone()), range)
            }
            Some(MappedCurve::Spline(s)) => (Curve3::Spline(s.clone()), s.domain()),
            None => return Err(BrepError::Unmapped("edge curve")),
        };
        let id =
            builder
                .add_edge(curve, range, start, end, t)
                .map_err(|e| BrepError::Rejected {
                    entity: "edge",
                    reason: e.to_string(),
                })?;
        edge_map.insert(ec.id, id);
    }
    // Faces: bounds (with role and orientation) over oriented edge loops.
    let mut face_map: BTreeMap<u64, ocad_topo::FaceId> = BTreeMap::new();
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
        let mut outer_flags = Vec::new();
        for bound_id in &face.bounds {
            let bound = file
                .bounds
                .iter()
                .find(|b| b.id == *bound_id)
                .ok_or(BrepError::Missing("bound"))?;
            let loop_record = file
                .loops
                .iter()
                .find(|l| l.id == bound.bound)
                .ok_or(BrepError::Missing("loop"))?;
            let mut uses = Vec::new();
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
                uses.push(EdgeUse {
                    edge,
                    sense: ocad_topo::Sense::from_bool(oriented.orientation),
                });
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
            outer_flags.push(bound.outer);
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
            .point(ocad_topo::VertexId(i as u32))
            .map_err(|_| BrepError::Missing("vertex"))?;
        oriented.add_vertex(p);
    }
    for i in 0..topo.len_edges() {
        let edge = ocad_topo::EdgeId(i as u32);
        let geometry = built
            .edge(edge)
            .map_err(|_| BrepError::Missing("edge"))?
            .clone();
        let (s, e) = (
            topo.edge_start(edge)
                .ok_or(BrepError::Missing("edge start"))?,
            topo.edge_end(edge).ok_or(BrepError::Missing("edge end"))?,
        );
        oriented
            .add_edge(geometry.curve, geometry.range, s, e, t)
            .map_err(|e| BrepError::Rejected {
                entity: "edge",
                reason: e.to_string(),
            })?;
    }
    // The built body's faces sit in `faces` order (the shell order).
    for (face_index, face) in faces.iter().enumerate() {
        let built_face = ocad_topo::FaceId(face_index as u32);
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
                    reason: e.to_string(),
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
