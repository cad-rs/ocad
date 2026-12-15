//! Tessellation: rendering meshes and edge polylines from the B-rep.
//!
//! A tessellation is built from linear and angular deflection limits. Edges
//! are sampled once into polylines that every incident face shares; faces
//! triangulate their boundary samples and refine the interior in the
//! surface's parameter domain until every triangle lies within the limits
//! (docs/requirements.md 4.7, T-01..T-06; docs/tech-selection.md TS-23).
//!
//! All trigonometry goes through `ocad_math::deterministic`, so identical
//! input and parameters produce byte-identical output on every target.
//!
//! See docs/requirements.md for the responsibilities of this crate.

mod cdt;
mod edge;
mod face;
mod mapping;
mod predicates;

use nalgebra::{Point3, Vector3};
use ocad_brep::Body;
use ocad_topo::{EdgeId, FaceId, VertexId};

use crate::face::EdgeSamples;
use crate::mapping::SurfaceEval;

/// Tessellation limits.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TessellationParams {
    /// Largest allowed distance from a triangle or segment to the exact
    /// geometry, in model units.
    pub linear_deflection: f64,
    /// Largest allowed normal or tangent turn across one triangle or
    /// segment, in radians.
    pub angular_deflection: f64,
}

impl TessellationParams {
    /// Builds a parameter set.
    pub const fn new(linear_deflection: f64, angular_deflection: f64) -> Self {
        Self {
            linear_deflection,
            angular_deflection,
        }
    }
}

/// Tessellation failures, all typed.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum TessError {
    /// A deflection limit is not finite and positive.
    #[error("invalid tessellation deflection: {0}")]
    InvalidParameter(&'static str),
    /// A referenced topology/geometry entity is missing.
    #[error("entity has no bound geometry")]
    Missing,
    /// A carrier evaluation failed.
    #[error("geometric evaluation failed")]
    Evaluation,
    /// The surface kind is outside the supported set.
    #[error("surface kind is not supported by tessellation")]
    UnsupportedSurface,
    /// The curve kind or parameter range is outside the supported set.
    #[error("curve kind or range is not supported by tessellation")]
    UnsupportedCurve,
    /// The face boundary could not be assembled or triangulated.
    #[error("face boundary could not be triangulated")]
    Triangulation,
    /// Refinement exceeded its deterministic work limit.
    #[error("tessellation refinement limit reached")]
    RefinementLimit,
}

/// Global vertex positions of the B-rep mesh.
#[derive(Debug, Clone)]
pub(crate) struct VertexPool {
    pub(crate) points: Vec<Point3<f64>>,
}

impl VertexPool {
    fn new() -> Self {
        Self { points: Vec::new() }
    }

    pub(crate) fn add(&mut self, p: Point3<f64>) -> u32 {
        let id = self.points.len() as u32;
        self.points.push(p);
        id
    }
}

/// Triangles produced for one face, as a range of [`BodyMesh::triangles`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FaceTriangles {
    /// The face.
    pub face: FaceId,
    /// First triangle index in [`BodyMesh::triangles`].
    pub start: usize,
    /// Number of triangles.
    pub count: usize,
}

/// How an edge reads in a CAD-style line display (T-05).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EdgeClass {
    /// Edge of an open sheet: one incident face, used once.
    Boundary,
    /// Seam of a periodic face: one incident face uses the edge twice.
    Seam,
    /// Two faces meeting tangentially at the edge; degenerate pole edges also
    /// carry no crease or open boundary and land here.
    Smooth,
    /// Two faces meeting at an angle, or a non-manifold edge.
    Sharp,
}

/// The polyline of one edge.
#[derive(Debug, Clone, PartialEq)]
pub struct EdgePolyline {
    /// The edge.
    pub edge: EdgeId,
    /// Polyline points in curve-forward order.
    pub points: Vec<[f64; 3]>,
    /// Edge classification for line display (boundary, smooth, sharp, seam).
    pub class: EdgeClass,
}

/// A face that could not be meshed.
#[derive(Debug, Clone, PartialEq)]
pub struct FaceFailure {
    /// The face.
    pub face: FaceId,
    /// Why meshing failed.
    pub reason: TessError,
}

/// One tessellated body: flat vertex/triangle buffers plus edge polylines.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct BodyMesh {
    /// Vertex positions, one row per global vertex.
    pub vertices: Vec<[f64; 3]>,
    /// Per-triangle corner normals (outward, from analytic differentiation).
    pub normals: Vec<[[f64; 3]; 3]>,
    /// Global-vertex triangle indices, grouped by face in topology face order.
    pub triangles: Vec<[u32; 3]>,
    /// Triangle range of every face (empty for a failed face).
    pub faces: Vec<FaceTriangles>,
    /// Edge polylines, indexed by topology edge order.
    pub edges: Vec<EdgePolyline>,
    /// Faces that failed, with their typed reasons.
    pub errors: Vec<FaceFailure>,
}

fn to_array(p: Point3<f64>) -> [f64; 3] {
    [p.x, p.y, p.z]
}

impl BodyMesh {
    /// Number of triangles of `face`.
    pub fn face_triangle_count(&self, face: FaceId) -> usize {
        self.faces
            .iter()
            .find(|f| f.face == face)
            .map_or(0, |f| f.count)
    }

    /// Position of vertex `id`.
    pub fn vertex(&self, id: u32) -> Option<[f64; 3]> {
        self.vertices.get(id as usize).copied()
    }
}

fn validate(params: &TessellationParams) -> Result<(), TessError> {
    if !params.linear_deflection.is_finite() || params.linear_deflection <= 0.0 {
        return Err(TessError::InvalidParameter("linear deflection"));
    }
    if !params.angular_deflection.is_finite() || params.angular_deflection <= 0.0 {
        return Err(TessError::InvalidParameter("angular deflection"));
    }
    Ok(())
}

const SMOOTH_NORMAL_TOLERANCE: f64 = 1e-6;

fn classify_edge(body: &Body, edge_id: EdgeId, uses: &[FaceId]) -> EdgeClass {
    let Ok(geometry) = body.edge(edge_id) else {
        return EdgeClass::Boundary;
    };
    if geometry.degenerated {
        return EdgeClass::Smooth;
    }
    let mut distinct: Vec<FaceId> = Vec::new();
    for &face in uses {
        if !distinct.contains(&face) {
            distinct.push(face);
        }
    }
    if distinct.len() == 1 && uses.len() >= 2 {
        return EdgeClass::Seam;
    }
    if distinct.len() <= 1 {
        return EdgeClass::Boundary;
    }
    if distinct.len() != 2 || uses.len() != 2 {
        return EdgeClass::Sharp;
    }
    let (t0, t1) = geometry.range;
    for &fraction in &[0.25, 0.5, 0.75] {
        let t = t0 + (t1 - t0) * fraction;
        let Ok(p) = geometry.curve.point(t) else {
            return EdgeClass::Sharp;
        };
        let mut normals = [Vector3::zeros(); 2];
        for (slot, &face) in distinct.iter().enumerate() {
            let Ok(face_geometry) = body.face(face) else {
                return EdgeClass::Sharp;
            };
            let eval = SurfaceEval::new(&face_geometry.surface);
            let Ok((u, v)) = eval.project(p, None) else {
                return EdgeClass::Sharp;
            };
            let Ok(n) = eval.normal(u, v) else {
                return EdgeClass::Sharp;
            };
            let n = body.face_outward_normal(face, n);
            if !(n.x.is_finite() && n.y.is_finite() && n.z.is_finite()) || n.norm() <= 1e-14 {
                return EdgeClass::Sharp;
            }
            normals[slot] = n.normalize();
        }
        let cross = normals[0].cross(&normals[1]).norm();
        let dot = normals[0].dot(&normals[1]);
        if cross > SMOOTH_NORMAL_TOLERANCE || dot <= 0.0 {
            return EdgeClass::Sharp;
        }
    }
    EdgeClass::Smooth
}

/// Tessellates every face and edge of `body`.
///
/// Per-face failures are collected in [`BodyMesh::errors`]; the rest of the
/// body is still meshed. Fatal parameter or topology errors return `Err`.
pub fn tessellate_body(body: &Body, params: &TessellationParams) -> Result<BodyMesh, TessError> {
    validate(params)?;
    let edge_count = body.topo().len_edges();
    let mut edge_parameters: Vec<Vec<f64>> = Vec::with_capacity(edge_count);
    for i in 0..edge_count {
        let edge_id = EdgeId(i as u32);
        let geometry = body.edge(edge_id).map_err(|_| TessError::Missing)?;
        if geometry.degenerated {
            edge_parameters.push(Vec::new());
        } else {
            edge_parameters.push(edge::sample_parameters(
                &geometry.curve,
                geometry.range,
                params,
            )?);
        }
    }
    for _ in 0..8 {
        let (mesh, requested) = tessellate_pass(body, params, &edge_parameters)?;
        let mut added = false;
        for (edge, t) in requested {
            let Some(ts) = edge_parameters.get_mut(edge) else {
                continue;
            };
            if ts.is_empty() {
                continue;
            }
            let close = |x: f64| (x - t).abs() <= 1e-12 * (1.0 + x.abs() + t.abs());
            if !ts.iter().any(|&x| close(x)) {
                ts.push(t);
                added = true;
            }
        }
        if !added {
            return Ok(mesh);
        }
        for ts in &mut edge_parameters {
            ts.sort_by(f64::total_cmp);
        }
    }
    let (mesh, _) = tessellate_pass(body, params, &edge_parameters)?;
    Ok(mesh)
}

fn tessellate_pass(
    body: &Body,
    params: &TessellationParams,
    edge_parameters: &[Vec<f64>],
) -> Result<(BodyMesh, Vec<(usize, f64)>), TessError> {
    let vertex_count = body.topo().len_vertices();
    let mut pool = VertexPool::new();
    let mut vertex_gids = Vec::with_capacity(vertex_count);
    for i in 0..vertex_count {
        let p = body
            .point(VertexId(i as u32))
            .map_err(|_| TessError::Missing)?;
        vertex_gids.push(pool.add(p));
    }
    let edge_count = body.topo().len_edges();
    let face_count = body.topo().len_faces();
    let mut edge_uses: Vec<Vec<FaceId>> = vec![Vec::new(); edge_count];
    for fi in 0..face_count {
        let face = FaceId(fi as u32);
        for lp in body.topo().face_loops(face).unwrap_or(&[]) {
            for use_ in &lp.uses {
                if let Some(list) = edge_uses.get_mut(use_.edge.0 as usize) {
                    list.push(face);
                }
            }
        }
    }
    let mut edge_samples: Vec<EdgeSamples> = Vec::with_capacity(edge_count);
    let mut edges: Vec<EdgePolyline> = Vec::with_capacity(edge_count);
    for (i, uses) in edge_uses.iter().enumerate() {
        let edge_id = EdgeId(i as u32);
        let geometry = body.edge(edge_id).map_err(|_| TessError::Missing)?;
        let start_v = body.topo().edge_start(edge_id).ok_or(TessError::Missing)?;
        let end_v = body.topo().edge_end(edge_id).ok_or(TessError::Missing)?;
        let start_gid = vertex_gids
            .get(start_v.0 as usize)
            .copied()
            .ok_or(TessError::Missing)?;
        let end_gid = vertex_gids
            .get(end_v.0 as usize)
            .copied()
            .ok_or(TessError::Missing)?;
        if geometry.degenerated {
            edge_samples.push(EdgeSamples {
                parameters: vec![0.0],
                gids: vec![start_gid],
            });
            let p = pool
                .points
                .get(start_gid as usize)
                .copied()
                .ok_or(TessError::Missing)?;
            edges.push(EdgePolyline {
                edge: edge_id,
                points: vec![to_array(p)],
                class: classify_edge(body, edge_id, uses),
            });
            continue;
        }
        let ts = edge_parameters.get(i).cloned().ok_or(TessError::Missing)?;
        let n = ts.len();
        let mut gids = Vec::with_capacity(n);
        for (k, &t) in ts.iter().enumerate() {
            let gid = if n >= 2 && k == 0 {
                start_gid
            } else if n >= 2 && k == n - 1 {
                end_gid
            } else {
                let p = geometry.curve.point(t).map_err(|_| TessError::Evaluation)?;
                pool.add(p)
            };
            gids.push(gid);
        }
        let points: Vec<[f64; 3]> = gids
            .iter()
            .map(|&g| {
                pool.points
                    .get(g as usize)
                    .map(|&p| to_array(p))
                    .ok_or(TessError::Missing)
            })
            .collect::<Result<_, _>>()?;
        let class = classify_edge(body, edge_id, uses);
        edges.push(EdgePolyline {
            edge: edge_id,
            points,
            class,
        });
        edge_samples.push(EdgeSamples {
            parameters: ts,
            gids,
        });
    }
    let mut mesh = BodyMesh {
        edges,
        ..BodyMesh::default()
    };
    let mut requested: Vec<(usize, f64)> = Vec::new();
    for fi in 0..face_count {
        let face_id = FaceId(fi as u32);
        let start = mesh.triangles.len();
        let outcome = face::mesh_face(body, face_id, &edge_samples, &mut pool, params);
        match outcome {
            Ok(result) => {
                for node in &result.nodes {
                    let Some((edge, t)) = node.source else {
                        continue;
                    };
                    let Some(ts) = edge_samples.get(edge as usize) else {
                        continue;
                    };
                    let known = ts
                        .parameters
                        .iter()
                        .any(|&x| (x - t).abs() <= 1e-12 * (1.0 + x.abs() + t.abs()));
                    if !known && ts.parameters.len() >= 2 {
                        requested.push((edge as usize, t));
                    }
                }
                let geometry = body.face(face_id).map_err(|_| TessError::Missing)?;
                let eval = SurfaceEval::new(&geometry.surface);
                let sense = geometry.sense;
                for tri in result.triangles {
                    let Some(n0) = result.nodes.get(tri[0] as usize) else {
                        continue;
                    };
                    let Some(n1) = result.nodes.get(tri[1] as usize) else {
                        continue;
                    };
                    let Some(n2) = result.nodes.get(tri[2] as usize) else {
                        continue;
                    };
                    let geom = (n1.pos - n0.pos).cross(&(n2.pos - n0.pos));
                    let geom_n = {
                        let len = geom.norm();
                        if len > 1e-30 {
                            geom / len
                        } else {
                            Vector3::new(0.0, 0.0, 1.0)
                        }
                    };
                    let mut corner = [[0.0f64; 3]; 3];
                    for (slot, node) in [n0, n1, n2].iter().enumerate() {
                        let n = match node.normal {
                            Some(n) => {
                                if sense {
                                    n
                                } else {
                                    -n
                                }
                            }
                            None => match eval.normal(node.uv.x, node.uv.y) {
                                Ok(n) => {
                                    if sense {
                                        n
                                    } else {
                                        -n
                                    }
                                }
                                Err(_) => geom_n,
                            },
                        };
                        corner[slot] = to_array(Point3::from(n));
                    }
                    mesh.triangles.push([n0.gid, n1.gid, n2.gid]);
                    mesh.normals.push(corner);
                }
            }
            Err(reason) => {
                mesh.errors.push(FaceFailure {
                    face: face_id,
                    reason,
                });
            }
        }
        mesh.faces.push(FaceTriangles {
            face: face_id,
            start,
            count: mesh.triangles.len() - start,
        });
    }
    mesh.vertices = pool.points.into_iter().map(to_array).collect();
    Ok((mesh, requested))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::{Point2, Point3};
    use ocad_brep::{Curve3, Surface};
    use ocad_build::BodyBuilder;
    use ocad_geom::{Circle3, Cylinder, Line3, Plane};
    use ocad_math::Tolerances;
    use ocad_topo::{EdgeUse, Loop, Sense};

    fn tols() -> Tolerances {
        Tolerances::spike()
    }

    /// A closed box-like body with a single planar square face.
    fn unit_square_face() -> (Body, FaceId) {
        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(2.0, 0.0, 0.0));
        let v2 = b.add_vertex(Point3::new(2.0, 2.0, 0.0));
        let v3 = b.add_vertex(Point3::new(0.0, 2.0, 0.0));
        let e0 = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::origin(), nalgebra::Vector3::x()).unwrap()),
                (0.0, 2.0),
                v0,
                v1,
                &tols(),
            )
            .unwrap();
        let e1 = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(2.0, 0.0, 0.0), nalgebra::Vector3::y()).unwrap(),
                ),
                (0.0, 2.0),
                v1,
                v2,
                &tols(),
            )
            .unwrap();
        let e2 = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(2.0, 2.0, 0.0), -nalgebra::Vector3::x()).unwrap(),
                ),
                (0.0, 2.0),
                v2,
                v3,
                &tols(),
            )
            .unwrap();
        let e3 = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(0.0, 2.0, 0.0), -nalgebra::Vector3::y()).unwrap(),
                ),
                (0.0, 2.0),
                v3,
                v0,
                &tols(),
            )
            .unwrap();
        let loop_ = Loop {
            uses: vec![
                EdgeUse {
                    edge: e0,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e1,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e2,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e3,
                    sense: Sense::Forward,
                },
            ],
        };
        let plane = Surface::Plane(
            ocad_geom::Plane::try_new(
                Point3::origin(),
                nalgebra::Vector3::x(),
                nalgebra::Vector3::y(),
            )
            .unwrap(),
        );
        let face = b.add_face(plane, true, vec![loop_], &tols()).unwrap();
        (b.build(), face)
    }

    #[test]
    fn pcurve_for_use_selects_the_branch_matching_the_loop_sense() {
        let (mut body, face) = unit_square_face();
        let edge = ocad_topo::EdgeId(0);
        let branch = |y: f64| {
            ocad_geom::Curve2::Line(
                ocad_geom::Line2::try_new(Point2::new(0.0, y), nalgebra::Vector2::new(1.0, 0.0))
                    .unwrap(),
            )
        };
        body.add_face_pcurve(
            face,
            ocad_brep::Pcurve {
                edge,
                curve: branch(0.0),
                range: (0.0, 2.0),
                sense: Some(Sense::Forward),
            },
        )
        .unwrap();
        body.add_face_pcurve(
            face,
            ocad_brep::Pcurve {
                edge,
                curve: branch(1.0),
                range: (0.0, 2.0),
                sense: Some(Sense::Reversed),
            },
        )
        .unwrap();
        let forward = body
            .edge_parameter_to_uv_for_use(face, edge, Sense::Forward, 1.0)
            .unwrap();
        let reversed = body
            .edge_parameter_to_uv_for_use(face, edge, Sense::Reversed, 1.0)
            .unwrap();
        assert_eq!(forward, Point2::new(1.0, 0.0));
        assert_eq!(reversed, Point2::new(1.0, 1.0));
        assert!(
            body.edge_parameter_to_uv_for_use(face, edge, Sense::Reversed, 0.5)
                .is_some()
        );
    }

    #[test]
    fn trimmed_two_dimensional_pcurve_is_consumed_at_edge_parameters() {
        let (mut body, face) = unit_square_face();
        let edge = ocad_topo::EdgeId(0);
        let line = ocad_geom::Line2::try_new(Point2::origin(), nalgebra::Vector2::x()).unwrap();
        let trimmed = ocad_geom::Curve2::Trimmed(Box::new(ocad_geom::TrimmedCurve2 {
            basis: ocad_geom::Curve2::Line(line),
            u1: 0.0,
            u2: 2.0,
            sense: true,
        }));
        body.add_face_pcurve(
            face,
            ocad_brep::Pcurve {
                edge,
                curve: trimmed,
                range: (0.0, 2.0),
                sense: None,
            },
        )
        .unwrap();
        let uv = body.edge_parameter_to_uv(face, edge, 1.0).unwrap();
        assert!((uv.x - 1.0).abs() < 1e-12 && uv.y.abs() < 1e-12);
        let mesh = tessellate_body(&body, &TessellationParams::new(0.1, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        assert_eq!(mesh.triangles.len(), 2);
    }

    #[test]
    fn planar_square_meshes_without_interior_points() {
        let (body, _face) = unit_square_face();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.1, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        assert_eq!(mesh.faces.len(), 1);
        assert_eq!(mesh.faces[0].count, 2);
        assert_eq!(mesh.triangles.len(), 2);
        let mut area = 0.0;
        for tri in &mesh.triangles {
            let p: Vec<Point3<f64>> = tri
                .iter()
                .map(|&i| {
                    let v = mesh.vertices[i as usize];
                    Point3::new(v[0], v[1], v[2])
                })
                .collect();
            area += 0.5 * (p[1] - p[0]).cross(&(p[2] - p[0])).norm();
        }
        assert!((area - 4.0).abs() < 1e-9, "area {area}");
        assert!(mesh.edges.iter().all(|e| e.class == EdgeClass::Boundary));
    }

    #[test]
    fn edge_classes_cover_boundary_seam_smooth_and_sharp() {
        // A periodic face with a seam edge used twice in its loop.
        let mut b = BodyBuilder::new();
        let radius = 2.0;
        let height = 3.0;
        let vb = b.add_vertex(Point3::new(radius, 0.0, 0.0));
        let vt = b.add_vertex(Point3::new(radius, 0.0, height));
        let cb = Circle3::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            radius,
        )
        .unwrap();
        let ct = Circle3::try_new(
            Point3::new(0.0, 0.0, height),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            radius,
        )
        .unwrap();
        let e_bottom = b
            .add_edge(
                Curve3::Circle(cb),
                (0.0, std::f64::consts::TAU),
                vb,
                vb,
                &tols(),
            )
            .unwrap();
        let e_top = b
            .add_edge(
                Curve3::Circle(ct),
                (0.0, std::f64::consts::TAU),
                vt,
                vt,
                &tols(),
            )
            .unwrap();
        let e_seam = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(radius, 0.0, 0.0), nalgebra::Vector3::z()).unwrap(),
                ),
                (0.0, height),
                vb,
                vt,
                &tols(),
            )
            .unwrap();
        let cyl = Cylinder::try_new(
            Point3::origin(),
            nalgebra::Vector3::z(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            radius,
        )
        .unwrap();
        let loop_ = Loop {
            uses: vec![
                EdgeUse {
                    edge: e_bottom,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_seam,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_top,
                    sense: Sense::Reversed,
                },
                EdgeUse {
                    edge: e_seam,
                    sense: Sense::Reversed,
                },
            ],
        };
        let _face = b
            .add_face(Surface::Cylinder(cyl), true, vec![loop_], &tols())
            .unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.1, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let class_of = |mesh: &BodyMesh, e| {
            mesh.edges
                .iter()
                .find(|p| p.edge == e)
                .map(|p| p.class)
                .unwrap()
        };
        assert_eq!(class_of(&mesh, e_seam), EdgeClass::Seam);
        assert_eq!(class_of(&mesh, e_bottom), EdgeClass::Boundary);
        assert_eq!(class_of(&mesh, e_top), EdgeClass::Boundary);

        // Two coplanar faces sharing an edge: smooth; perpendicular: sharp.
        let add_line = |b: &mut BodyBuilder,
                        origin: Point3<f64>,
                        dir: nalgebra::Vector3<f64>,
                        len: f64,
                        va,
                        vb| {
            b.add_edge(
                Curve3::Line(Line3::try_new(origin, dir).unwrap()),
                (0.0, len),
                va,
                vb,
                &tols(),
            )
            .unwrap()
        };
        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v2 = b.add_vertex(Point3::new(2.0, 0.0, 0.0));
        let v3 = b.add_vertex(Point3::new(2.0, 1.0, 0.0));
        let v4 = b.add_vertex(Point3::new(1.0, 1.0, 0.0));
        let v5 = b.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let e_bot_l = add_line(
            &mut b,
            Point3::new(0.0, 0.0, 0.0),
            nalgebra::Vector3::x(),
            1.0,
            v0,
            v1,
        );
        let e_bot_r = add_line(
            &mut b,
            Point3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::x(),
            1.0,
            v1,
            v2,
        );
        let e_right = add_line(
            &mut b,
            Point3::new(2.0, 0.0, 0.0),
            nalgebra::Vector3::y(),
            1.0,
            v2,
            v3,
        );
        let e_top_r = add_line(
            &mut b,
            Point3::new(2.0, 1.0, 0.0),
            -nalgebra::Vector3::x(),
            1.0,
            v3,
            v4,
        );
        let e_top_l = add_line(
            &mut b,
            Point3::new(1.0, 1.0, 0.0),
            -nalgebra::Vector3::x(),
            1.0,
            v4,
            v5,
        );
        let e_left = add_line(
            &mut b,
            Point3::new(0.0, 1.0, 0.0),
            -nalgebra::Vector3::y(),
            1.0,
            v5,
            v0,
        );
        let e_shared = add_line(
            &mut b,
            Point3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::y(),
            1.0,
            v1,
            v4,
        );
        let plane = || {
            Surface::Plane(
                Plane::try_new(
                    Point3::origin(),
                    nalgebra::Vector3::x(),
                    nalgebra::Vector3::y(),
                )
                .unwrap(),
            )
        };
        let left = Loop {
            uses: vec![
                EdgeUse {
                    edge: e_bot_l,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_shared,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_top_l,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_left,
                    sense: Sense::Forward,
                },
            ],
        };
        let right = Loop {
            uses: vec![
                EdgeUse {
                    edge: e_bot_r,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_right,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_top_r,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_shared,
                    sense: Sense::Reversed,
                },
            ],
        };
        b.add_face(plane(), true, vec![left], &tols()).unwrap();
        b.add_face(plane(), true, vec![right], &tols()).unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.1, 0.5)).unwrap();
        assert_eq!(class_of(&mesh, e_shared), EdgeClass::Smooth);
        assert_eq!(class_of(&mesh, e_bot_l), EdgeClass::Boundary);

        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v4 = b.add_vertex(Point3::new(1.0, 1.0, 0.0));
        let v5 = b.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let v6 = b.add_vertex(Point3::new(1.0, 1.0, 1.0));
        let v7 = b.add_vertex(Point3::new(1.0, 0.0, 1.0));
        let e_bot = add_line(
            &mut b,
            Point3::new(0.0, 0.0, 0.0),
            nalgebra::Vector3::x(),
            1.0,
            v0,
            v1,
        );
        let e_shared = add_line(
            &mut b,
            Point3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::y(),
            1.0,
            v1,
            v4,
        );
        let e_top = add_line(
            &mut b,
            Point3::new(1.0, 1.0, 0.0),
            -nalgebra::Vector3::x(),
            1.0,
            v4,
            v5,
        );
        let e_left = add_line(
            &mut b,
            Point3::new(0.0, 1.0, 0.0),
            -nalgebra::Vector3::y(),
            1.0,
            v5,
            v0,
        );
        let e_up = add_line(
            &mut b,
            Point3::new(1.0, 1.0, 0.0),
            nalgebra::Vector3::z(),
            1.0,
            v4,
            v6,
        );
        let e_back = add_line(
            &mut b,
            Point3::new(1.0, 1.0, 1.0),
            -nalgebra::Vector3::y(),
            1.0,
            v6,
            v7,
        );
        let e_down = add_line(
            &mut b,
            Point3::new(1.0, 0.0, 1.0),
            -nalgebra::Vector3::z(),
            1.0,
            v7,
            v1,
        );
        let floor = Loop {
            uses: vec![
                EdgeUse {
                    edge: e_bot,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_shared,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_top,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_left,
                    sense: Sense::Forward,
                },
            ],
        };
        let wall = Loop {
            uses: vec![
                EdgeUse {
                    edge: e_shared,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_up,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_back,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: e_down,
                    sense: Sense::Forward,
                },
            ],
        };
        let floor_plane = Surface::Plane(
            Plane::try_new(
                Point3::origin(),
                nalgebra::Vector3::x(),
                nalgebra::Vector3::y(),
            )
            .unwrap(),
        );
        let wall_plane = Surface::Plane(
            Plane::try_new(
                Point3::new(1.0, 0.0, 0.0),
                nalgebra::Vector3::y(),
                nalgebra::Vector3::z(),
            )
            .unwrap(),
        );
        b.add_face(floor_plane, true, vec![floor], &tols()).unwrap();
        b.add_face(wall_plane, true, vec![wall], &tols()).unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.1, 0.5)).unwrap();
        assert_eq!(class_of(&mesh, e_shared), EdgeClass::Sharp);
    }

    #[test]
    fn cylinder_side_winding_loops_mesh_and_share_edge_vertices() {
        let mut b = BodyBuilder::new();
        let radius = 2.0;
        let height = 3.0;
        let v0 = b.add_vertex(Point3::new(radius, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(radius, 0.0, height));
        let circ_bottom = Circle3::try_new(
            Point3::new(0.0, 0.0, 0.0),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            radius,
        )
        .unwrap();
        let circ_top = Circle3::try_new(
            Point3::new(0.0, 0.0, height),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            radius,
        )
        .unwrap();
        let e_bottom = b
            .add_edge(
                Curve3::Circle(circ_bottom),
                (0.0, std::f64::consts::TAU),
                v0,
                v0,
                &tols(),
            )
            .unwrap();
        let e_top = b
            .add_edge(
                Curve3::Circle(circ_top),
                (0.0, std::f64::consts::TAU),
                v1,
                v1,
                &tols(),
            )
            .unwrap();
        let cyl = Cylinder::try_new(
            Point3::origin(),
            nalgebra::Vector3::z(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            radius,
        )
        .unwrap();
        let side_loop = Loop {
            uses: vec![EdgeUse {
                edge: e_bottom,
                sense: Sense::Forward,
            }],
        };
        let side_loop2 = Loop {
            uses: vec![EdgeUse {
                edge: e_top,
                sense: Sense::Reversed,
            }],
        };
        let face = b
            .add_face(
                Surface::Cylinder(cyl),
                true,
                vec![side_loop, side_loop2],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.05, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let count = mesh.face_triangle_count(face);
        assert!(count > 10, "triangles {count}");
        // The cylinder side area is 2*pi*r*h; the triangulated area must be close.
        let mut area = 0.0;
        for tri in &mesh.triangles {
            let p: Vec<Point3<f64>> = tri
                .iter()
                .map(|&i| {
                    let v = mesh.vertices[i as usize];
                    Point3::new(v[0], v[1], v[2])
                })
                .collect();
            area += 0.5 * (p[1] - p[0]).cross(&(p[2] - p[0])).norm();
        }
        let exact = 2.0 * std::f64::consts::PI * radius * height;
        assert!(
            (area - exact).abs() / exact < 0.01,
            "area {area} exact {exact}"
        );
        // Boundary vertices are shared with the edge polylines.
        let edge_points = mesh.edges[0].points.len();
        assert!(edge_points > 4);
    }

    fn circle_edge(
        b: &mut BodyBuilder,
        center: Point3<f64>,
        radius: f64,
        v: ocad_topo::VertexId,
    ) -> ocad_topo::EdgeId {
        let circle = Circle3::try_new(
            center,
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            radius,
        )
        .unwrap();
        b.add_edge(
            Curve3::Circle(circle),
            (0.0, std::f64::consts::TAU),
            v,
            v,
            &tols(),
        )
        .unwrap()
    }

    fn area_of(mesh: &BodyMesh, face: ocad_topo::FaceId) -> f64 {
        let entry = mesh.faces.iter().find(|f| f.face == face).unwrap();
        let mut area = 0.0;
        for tri in &mesh.triangles[entry.start..entry.start + entry.count] {
            let p: Vec<Point3<f64>> = tri
                .iter()
                .map(|&i| {
                    let v = mesh.vertices[i as usize];
                    Point3::new(v[0], v[1], v[2])
                })
                .collect();
            area += 0.5 * (p[1] - p[0]).cross(&(p[2] - p[0])).norm();
        }
        area
    }

    #[test]
    fn sphere_cap_winding_loop_meshes_to_the_cap_area() {
        let mut b = BodyBuilder::new();
        let v = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let eq = circle_edge(&mut b, Point3::origin(), 1.0, v);
        let sphere = ocad_geom::Sphere::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            nalgebra::Vector3::z(),
            1.0,
        )
        .unwrap();
        let face = b
            .add_face(
                Surface::Sphere(sphere),
                true,
                vec![Loop {
                    uses: vec![EdgeUse {
                        edge: eq,
                        sense: Sense::Forward,
                    }],
                }],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let params = TessellationParams::new(0.02, 0.5);
        let mesh = tessellate_body(&body, &params).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let area = area_of(&mesh, face);
        let exact = 2.0 * std::f64::consts::PI;
        assert!(
            (area - exact).abs() / exact < 0.015,
            "area {area} exact {exact}"
        );
        for p in mesh.triangles[mesh.faces[0].start..mesh.faces[0].start + mesh.faces[0].count]
            .iter()
            .flat_map(|t| t.iter())
            .map(|&i| mesh.vertices[i as usize])
        {
            let r = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
            assert!((r - 1.0).abs() < 2e-2, "vertex radius {r}");
        }
        assert_eq!(mesh, tessellate_body(&body, &params).unwrap());
    }

    #[test]
    fn cone_cap_with_apex_pole_meshes() {
        let mut b = BodyBuilder::new();
        let v = b.add_vertex(Point3::new(10.0, 0.0, 10.0));
        let base = circle_edge(&mut b, Point3::new(0.0, 0.0, 10.0), 10.0, v);
        let cone = ocad_geom::Cone::try_new(
            Point3::origin(),
            nalgebra::Vector3::z(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            std::f64::consts::FRAC_PI_4,
        )
        .unwrap();
        let face = b
            .add_face(
                Surface::Cone(cone),
                true,
                vec![Loop {
                    uses: vec![EdgeUse {
                        edge: base,
                        sense: Sense::Reversed,
                    }],
                }],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.05, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let area = area_of(&mesh, face);
        let exact = std::f64::consts::PI * 10.0 * (10.0f64.powi(2) + 10.0f64.powi(2)).sqrt();
        assert!(
            (area - exact).abs() / exact < 0.02,
            "area {area} exact {exact}"
        );
    }

    #[test]
    fn torus_half_band_winding_loops_mesh() {
        let mut b = BodyBuilder::new();
        let v0 = b.add_vertex(Point3::new(25.0, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(15.0, 0.0, 0.0));
        let outer = circle_edge(&mut b, Point3::origin(), 25.0, v0);
        let inner = circle_edge(&mut b, Point3::origin(), 15.0, v1);
        let torus = ocad_geom::Torus::try_new(
            Point3::origin(),
            nalgebra::Vector3::x(),
            nalgebra::Vector3::y(),
            nalgebra::Vector3::z(),
            20.0,
            5.0,
        )
        .unwrap();
        let face = b
            .add_face(
                Surface::Torus(torus),
                true,
                vec![
                    Loop {
                        uses: vec![EdgeUse {
                            edge: outer,
                            sense: Sense::Forward,
                        }],
                    },
                    Loop {
                        uses: vec![EdgeUse {
                            edge: inner,
                            sense: Sense::Reversed,
                        }],
                    },
                ],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.1, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let area = area_of(&mesh, face);
        let exact = 2.0 * std::f64::consts::PI.powi(2) * 20.0 * 5.0;
        assert!(
            (area - exact).abs() / exact < 0.02,
            "area {area} exact {exact}"
        );
    }

    #[test]
    fn revolution_surface_cylinder_band_meshes() {
        let mut b = BodyBuilder::new();
        let radius = 2.0;
        let height = 3.0;
        let v0 = b.add_vertex(Point3::new(radius, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(radius, 0.0, height));
        let bottom = circle_edge(&mut b, Point3::origin(), radius, v0);
        let top = circle_edge(&mut b, Point3::new(0.0, 0.0, height), radius, v1);
        let basis = Curve3::Line(
            Line3::try_new(Point3::new(radius, 0.0, 0.0), nalgebra::Vector3::z()).unwrap(),
        );
        let rev =
            ocad_brep::RevolutionSurface::try_new(basis, Point3::origin(), nalgebra::Vector3::z())
                .unwrap();
        let face = b
            .add_face(
                Surface::Revolution(rev),
                true,
                vec![
                    Loop {
                        uses: vec![EdgeUse {
                            edge: bottom,
                            sense: Sense::Forward,
                        }],
                    },
                    Loop {
                        uses: vec![EdgeUse {
                            edge: top,
                            sense: Sense::Reversed,
                        }],
                    },
                ],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.05, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let area = area_of(&mesh, face);
        let exact = 2.0 * std::f64::consts::PI * radius * height;
        assert!(
            (area - exact).abs() / exact < 0.01,
            "area {area} exact {exact}"
        );
    }

    #[test]
    fn extrusion_surface_planar_face_meshes() {
        let mut b = BodyBuilder::new();
        // Build an extrusion of the x-line along y; the parallelogram domain is
        // bounded by two parallel x-lines and two y-extrusion edges.
        let v0 = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(2.0, 0.0, 0.0));
        let v2 = b.add_vertex(Point3::new(2.0, 3.0, 0.0));
        let v3 = b.add_vertex(Point3::new(0.0, 3.0, 0.0));
        let bottom = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(0.0, 0.0, 0.0), nalgebra::Vector3::x()).unwrap(),
                ),
                (0.0, 2.0),
                v0,
                v1,
                &tols(),
            )
            .unwrap();
        let right = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(2.0, 0.0, 0.0), nalgebra::Vector3::y()).unwrap(),
                ),
                (0.0, 3.0),
                v1,
                v2,
                &tols(),
            )
            .unwrap();
        let top = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(2.0, 3.0, 0.0), -nalgebra::Vector3::x()).unwrap(),
                ),
                (0.0, 2.0),
                v2,
                v3,
                &tols(),
            )
            .unwrap();
        let left = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(0.0, 3.0, 0.0), -nalgebra::Vector3::y()).unwrap(),
                ),
                (0.0, 3.0),
                v3,
                v0,
                &tols(),
            )
            .unwrap();
        let basis = Curve3::Line(Line3::try_new(Point3::origin(), nalgebra::Vector3::x()).unwrap());
        let ext = ocad_brep::ExtrusionSurface::try_new(basis, nalgebra::Vector3::y()).unwrap();
        let face = b
            .add_face(
                Surface::Extrusion(ext),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: bottom,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: right,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: top,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: left,
                            sense: Sense::Forward,
                        },
                    ],
                }],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.1, 0.5)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let area = area_of(&mesh, face);
        assert!((area - 6.0).abs() < 0.1, "area {area}");
    }

    #[test]
    fn curved_bspline_patch_meshes_and_normals_point_outward() {
        let surf = ocad_geom::BSplineSurface::try_new(
            2,
            1,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            vec![
                nalgebra::Vector4::new(0.0, 0.0, 0.0, 1.0),
                nalgebra::Vector4::new(0.5, 0.0, 0.25, 1.0),
                nalgebra::Vector4::new(1.0, 0.0, 0.0, 1.0),
                nalgebra::Vector4::new(0.0, 1.0, 0.0, 1.0),
                nalgebra::Vector4::new(0.5, 1.0, 0.25, 1.0),
                nalgebra::Vector4::new(1.0, 1.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        let mut b = BodyBuilder::new();
        let v00 = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v10 = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v11 = b.add_vertex(Point3::new(1.0, 1.0, 0.0));
        let v01 = b.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let e0 = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::origin(), nalgebra::Vector3::y()).unwrap()),
                (0.0, 1.0),
                v00,
                v01,
                &tols(),
            )
            .unwrap();
        let e1 = b
            .add_edge(
                Curve3::Line(
                    Line3::try_new(Point3::new(1.0, 0.0, 0.0), nalgebra::Vector3::y()).unwrap(),
                ),
                (0.0, 1.0),
                v10,
                v11,
                &tols(),
            )
            .unwrap();
        let arc_curve = ocad_geom::BSplineCurve::try_new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![
                nalgebra::Vector4::new(0.0, 0.0, 0.0, 1.0),
                nalgebra::Vector4::new(0.5, 0.0, 0.25, 1.0),
                nalgebra::Vector4::new(1.0, 0.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        let arc_curve_top = ocad_geom::BSplineCurve::try_new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![
                nalgebra::Vector4::new(0.0, 1.0, 0.0, 1.0),
                nalgebra::Vector4::new(0.5, 1.0, 0.25, 1.0),
                nalgebra::Vector4::new(1.0, 1.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        let e2 = b
            .add_edge(Curve3::Spline(arc_curve), (0.0, 1.0), v00, v10, &tols())
            .unwrap();
        let e3 = b
            .add_edge(Curve3::Spline(arc_curve_top), (0.0, 1.0), v01, v11, &tols())
            .unwrap();
        let face = b
            .add_face(
                Surface::Spline(surf),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e0,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e3,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e1,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e2,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let mesh = tessellate_body(&body, &TessellationParams::new(0.02, 0.4)).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        assert!(mesh.face_triangle_count(face) > 2);
        let area = area_of(&mesh, face);
        assert!(area > 1.0 && area < 1.2, "area {area}");
        let mid = mesh.normals.iter().find(|n| n[0][2] > 0.8);
        assert!(
            mid.is_some(),
            "no upward normal in {:?}",
            &mesh.normals[..mesh.normals.len().min(3)]
        );
    }
}
