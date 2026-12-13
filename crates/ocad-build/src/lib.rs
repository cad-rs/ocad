//! Low-level modeling (K-12): assembling bodies without intersection or
//! solving.
//!
//! [`BodyBuilder`] appends vertices, edges, loops, faces, shells, and
//! solids to a [`Body`]; geometry is given by the caller and validated only
//! against its own parameter domain (no legality guarantee, chapter 6 rule
//! 7 — results can be checked with the validity tools in `ocad-topoalgo`).
//! [`transformed_body`] maps a whole body through a rigid transform (K-06).
//!
//! Kernel crate: pure computation (chapter 6, rule 4). Repeated construction
//! from the same inputs is bit-identical (K-12): every append is a plain
//! value push in fixed order.

use nalgebra::Point3;
use ocad_brep::{Body, Curve3, EdgeGeometry, FaceGeometry, Surface};
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, ShellId, SolidId, VertexId};

pub mod edge_curve;

pub use edge_curve::{EdgeCurve, Ranged};

/// Assembly errors: builder-level, geometry-independent.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum BuildError {
    /// A curve's parameter range lies outside its own domain.
    #[error("edge range [{t0}, {t1}] is outside the curve domain")]
    RangeOutsideDomain {
        /// Requested range start.
        t0: f64,
        /// Requested range end.
        t1: f64,
    },
    /// A loop's edge uses do not form a connected closed chain.
    #[error("loop {loop_index} is not connected at position {position}")]
    LoopNotConnected {
        /// Index of the offending loop.
        loop_index: usize,
        /// Zero-based position of the offending use.
        position: usize,
    },
    /// A referenced entity was not added yet (faces before edges, solids
    /// before shells, ...).
    #[error("missing prerequisite entity")]
    MissingPrerequisite,
}

/// Assembles one [`Body`].
#[derive(Debug, Default)]
pub struct BodyBuilder {
    body: Body,
}

impl BodyBuilder {
    /// An empty builder.
    pub fn new() -> Self {
        Self { body: Body::new() }
    }

    /// Adds a vertex carrying `point`.
    pub fn add_vertex(&mut self, point: Point3<f64>) -> VertexId {
        let parts = self.body.parts_mut();
        let id = parts.topo.add_vertex();
        parts.points.push(point);
        id
    }

    /// Adds an edge over `curve` restricted to `range`, between two already
    /// added vertices; a closed edge passes the same vertex twice. The range
    /// must lie inside the curve's natural domain and its endpoints must
    /// evaluate onto the vertex points within the given tolerance.
    pub fn add_edge(
        &mut self,
        curve: Curve3,
        range: (f64, f64),
        start: VertexId,
        end: VertexId,
        tolerances: &Tolerances,
    ) -> Result<EdgeId, BuildError> {
        let (domain_lo, domain_hi, period) =
            curve_domain_and_period(&curve).ok_or(BuildError::RangeOutsideDomain {
                t0: range.0,
                t1: range.1,
            })?;
        // The reference's edge check: a PERIODIC
        // curve accepts parameters outside its base period (each evaluates
        // modulo the period), requiring only a positive sweep within one
        // period; an open curve requires the range inside its domain.
        let sweep_ok = match period {
            Some(p) => {
                let span = range.1 - range.0;
                span > 0.0 && span <= p + tolerances.linear
            }
            None => {
                range.0 >= domain_lo - tolerances.linear && range.1 <= domain_hi + tolerances.linear
            }
        };
        if !sweep_ok {
            return Err(BuildError::RangeOutsideDomain {
                t0: range.0,
                t1: range.1,
            });
        }
        let endpoint_on_vertex = |t: f64, vertex: VertexId| -> Result<bool, BuildError> {
            let curve_point = curve.point(t).map_err(|_| BuildError::RangeOutsideDomain {
                t0: range.0,
                t1: range.1,
            })?;
            let vertex_point = self
                .body
                .point(vertex)
                .map_err(|_| BuildError::MissingPrerequisite)?;
            Ok((curve_point - vertex_point).norm() <= tolerances.linear)
        };
        if !endpoint_on_vertex(range.0, start)? || !endpoint_on_vertex(range.1, end)? {
            return Err(BuildError::RangeOutsideDomain {
                t0: range.0,
                t1: range.1,
            });
        }
        let parts = self.body.parts_mut();
        let id = parts
            .topo
            .add_edge(start, end)
            .ok_or(BuildError::MissingPrerequisite)?;
        parts.edges.push(EdgeGeometry {
            curve,
            range,
            tolerance: tolerances.linear,
        });
        Ok(id)
    }

    /// Adds a face over `loops` carrying `surface` (with the `sense` fact
    /// from the source geometry: whether the loops' natural traversal runs
    /// counter-clockwise around the surface normal). Validates that every
    /// loop is a connected closed chain of oriented edge uses.
    pub fn add_face(
        &mut self,
        surface: Surface,
        sense: bool,
        loops: Vec<Loop>,
        tolerances: &Tolerances,
    ) -> Result<FaceId, BuildError> {
        for (loop_index, uses) in loops.iter().enumerate() {
            if let Some(position) = first_loop_break(&self.body, &uses.uses)? {
                return Err(BuildError::LoopNotConnected {
                    loop_index,
                    position,
                });
            }
        }
        let parts = self.body.parts_mut();
        let id = parts.topo.add_face(loops);
        parts.faces.push(FaceGeometry {
            surface,
            sense,
            tolerance: tolerances.linear,
        });
        Ok(id)
    }

    /// Adds a shell over already-added faces.
    pub fn add_shell(
        &mut self,
        faces: Vec<FaceUse>,
        tolerances: &Tolerances,
    ) -> Result<ShellId, BuildError> {
        {
            let parts = self.body.parts();
            for use_ in &faces {
                if (use_.face.0 as usize) >= parts.faces.len() {
                    return Err(BuildError::MissingPrerequisite);
                }
            }
        }
        let parts = self.body.parts_mut();
        let id = parts.topo.add_shell(faces);
        parts.shells.push(tolerances.linear);
        Ok(id)
    }

    /// Adds a solid over an already-added shell.
    pub fn add_solid(&mut self, shell: ShellId) -> Result<SolidId, BuildError> {
        let parts = self.body.parts_mut();
        let topo_id = parts
            .topo
            .add_solid(shell)
            .ok_or(BuildError::MissingPrerequisite)?;
        // The brep solid table must stay index-aligned with the topo one.
        debug_assert_eq!(topo_id.0 as usize, parts.solids.len());
        parts.solids.push(ocad_topo::SolidData { shell });
        Ok(topo_id)
    }

    /// Read-only look at the body under construction (diagnostics).
    pub fn peek(&self) -> &Body {
        &self.body
    }

    /// Finishes the body.
    pub fn build(self) -> Body {
        self.body
    }
}

/// Position of the first connectivity break in `uses`, or `None` when the
/// chain closes: consecutive uses must meet at the same vertex (accounting
/// for orientations), and the last use must close back onto the first.
fn first_loop_break(body: &Body, uses: &[EdgeUse]) -> Result<Option<usize>, BuildError> {
    if uses.is_empty() {
        return Ok(None);
    }
    let parts = body.parts();
    // The traversal endpoint of one use: a forward use ends at the edge's
    // own end (and starts at its start); a reversed use is the mirror image.
    let traversal_vertex = |use_: &EdgeUse, at_end: bool| -> Result<VertexId, BuildError> {
        let vertex = if use_.sense.is_forward() == at_end {
            parts.topo.edge_end(use_.edge)
        } else {
            parts.topo.edge_start(use_.edge)
        };
        vertex.ok_or(BuildError::MissingPrerequisite)
    };
    for (position, pair) in uses.windows(2).enumerate() {
        let end = traversal_vertex(&pair[0], true)?;
        let start = traversal_vertex(&pair[1], false)?;
        if end != start {
            return Ok(Some(position));
        }
    }
    let Some(last_use) = uses.last() else {
        return Ok(None);
    };
    let last_end = traversal_vertex(last_use, true)?;
    let first_start = traversal_vertex(&uses[0], false)?;
    if last_end != first_start {
        return Ok(Some(uses.len() - 1));
    }
    Ok(None)
}

/// The natural parameter domain of a curve, with the period for closed
/// curves: unbounded for lines, one full turn for circles and ellipses,
/// unbounded for the open conics, the knot span for splines.
fn curve_domain_and_period(curve: &Curve3) -> Option<(f64, f64, Option<f64>)> {
    match curve {
        Curve3::Line(_) | Curve3::Parabola(_) | Curve3::Hyperbola(_) => {
            Some((f64::NEG_INFINITY, f64::INFINITY, None))
        }
        Curve3::Circle(_) | Curve3::Ellipse(_) => {
            Some((0.0, std::f64::consts::TAU, Some(std::f64::consts::TAU)))
        }
        Curve3::Spline(s) => Some(s.domain()).map(|d| (d.0, d.1, None)),
        // Compound carriers: the trimmed window is its own domain (no
        // period); the offset follows its basis. These only arrive through
        // the DRAW carrier runtime, never as B-rep edge curves.
        Curve3::Trimmed(t2) => Some((t2.u1, t2.u2, None)),
        Curve3::Offset(o) => curve_domain_and_period(&o.basis),
    }
}

/// A new body mapped through a rigid transform: same topology, every
/// geometric payload transformed (K-06). With the identity transform the
/// result is bit-identical to the input.
pub fn transformed_body(body: &Body, t: &ocad_math::Rigid3) -> Body {
    let mut out = Body::new();
    let parts = out.parts_mut();
    let topo = body.topo();
    for i in 0..topo.len_vertices() {
        let vertex = VertexId(i as u32);
        let p = body.point(vertex).unwrap_or(Point3::origin());
        parts.topo.add_vertex();
        parts.points.push(t.apply_point(p));
    }
    for i in 0..topo.len_edges() {
        let edge = EdgeId(i as u32);
        let (Some(start), Some(end)) = (topo.edge_start(edge), topo.edge_end(edge)) else {
            continue;
        };
        let Ok(geometry) = body.edge(edge) else {
            continue;
        };
        let _ = parts.topo.add_edge(start, end);
        parts.edges.push(EdgeGeometry {
            curve: geometry.curve.transformed(t),
            range: geometry.range,
            tolerance: geometry.tolerance,
        });
    }
    for i in 0..topo.len_faces() {
        let face = FaceId(i as u32);
        let loops = topo.face_loops(face).unwrap_or(&[]).to_vec();
        let Ok(geometry) = body.face(face) else {
            continue;
        };
        let _ = parts.topo.add_face(loops);
        parts.faces.push(FaceGeometry {
            surface: geometry.surface.transformed(t),
            sense: geometry.sense,
            tolerance: geometry.tolerance,
        });
    }
    for i in 0..topo.len_shells() {
        let shell = ShellId(i as u32);
        let faces = topo.shell_faces(shell).unwrap_or(&[]).to_vec();
        let tolerance = body.shell_tolerance(shell).unwrap_or(0.0);
        let _ = parts.topo.add_shell(faces);
        parts.shells.push(tolerance);
    }
    for i in 0..topo.len_solids() {
        let solid = SolidId(i as u32);
        if let Some(shell) = topo.solid_shell(solid) {
            parts.topo.add_solid(shell);
            parts.solids.push(ocad_topo::SolidData { shell });
        }
    }
    out
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::{Matrix3, Vector3, vector};
    use ocad_geom::{Circle3, Line3, Plane};
    use ocad_topo::Sense;

    const X: Vector3<f64> = vector![1.0, 0.0, 0.0];
    const Y: Vector3<f64> = vector![0.0, 1.0, 0.0];
    const ORIGIN: Point3<f64> = Point3::new(0.0, 0.0, 0.0);
    fn tols() -> Tolerances {
        Tolerances::spike()
    }

    #[test]
    fn closed_triangle_loop_is_accepted() {
        let mut b = BodyBuilder::new();
        let va = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let vb = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let vc = b.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let edge = |from: Point3<f64>,
                    dir: Vector3<f64>,
                    a: VertexId,
                    c: VertexId,
                    b: &mut BodyBuilder| {
            b.add_edge(
                Curve3::Line(Line3::try_new(from, dir).unwrap()),
                (0.0, 1.0),
                a,
                c,
                &tols(),
            )
            .unwrap()
        };
        let e_ab = edge(ORIGIN, X, va, vb, &mut b);
        // vb -> vc is the hypotenuse: direction (-1, 1, 0)/sqrt(2), length sqrt(2).
        let hyp_dir = vector![-1.0, 1.0, 0.0].normalize();
        let e_bc = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::new(1.0, 0.0, 0.0), hyp_dir).unwrap()),
                (0.0, std::f64::consts::SQRT_2),
                vb,
                vc,
                &tols(),
            )
            .unwrap();
        let e_ca = edge(Point3::new(0.0, 1.0, 0.0), -Y, vc, va, &mut b);
        let face = b
            .add_face(
                Surface::Plane(Plane::try_new(ORIGIN, X, Y).unwrap()),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e_ab,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_bc,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_ca,
                            sense: Sense::Forward,
                        },
                    ],
                }],
                &tols(),
            )
            .unwrap();
        let body = b.build();
        assert_eq!(body.topo().face_loops(face).unwrap()[0].uses.len(), 3);
    }

    #[test]
    fn reversed_use_meets_at_shared_vertex() {
        // Two uses of one edge with opposite orientations close on themselves
        // only for a degenerate two-vertex cycle; here a mis-oriented chain
        // must be reported.
        let mut b = BodyBuilder::new();
        let va = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let vb = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let vc = b.add_vertex(Point3::new(2.0, 0.0, 0.0));
        let e_ab = b
            .add_edge(
                Curve3::Line(Line3::try_new(ORIGIN, X).unwrap()),
                (0.0, 1.0),
                va,
                vb,
                &tols(),
            )
            .unwrap();
        let e_bc = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::new(1.0, 0.0, 0.0), X).unwrap()),
                (0.0, 1.0),
                vb,
                vc,
                &tols(),
            )
            .unwrap();
        // Reversing the second use breaks the chain: traversal of e_bc
        // backwards starts at vc, not at vb.
        let err = b
            .add_face(
                Surface::Plane(Plane::try_new(ORIGIN, X, Y).unwrap()),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e_ab,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: e_bc,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &tols(),
            )
            .unwrap_err();
        assert!(matches!(err, BuildError::LoopNotConnected { .. }));
    }

    #[test]
    fn builder_rejects_disconnected_loop() {
        let mut b = BodyBuilder::new();
        let va = b.add_vertex(ORIGIN);
        let vb = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let e_ab = b
            .add_edge(
                Curve3::Line(Line3::try_new(ORIGIN, X).unwrap()),
                (0.0, 1.0),
                va,
                vb,
                &tols(),
            )
            .unwrap();
        let err = b
            .add_face(
                Surface::Plane(Plane::try_new(ORIGIN, X, Y).unwrap()),
                true,
                vec![Loop {
                    uses: vec![EdgeUse {
                        edge: e_ab,
                        sense: Sense::Forward,
                    }],
                }],
                &tols(),
            )
            .unwrap_err();
        assert!(matches!(err, BuildError::LoopNotConnected { .. }));
    }

    #[test]
    fn builder_rejects_range_outside_curve_domain() {
        let mut b = BodyBuilder::new();
        let va = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let vb = b.add_vertex(Point3::new(-1.0, 0.0, 0.0));
        let circle = Curve3::Circle(Circle3::try_new(ORIGIN, X, Y, 1.0).unwrap());
        let err = b.add_edge(circle, (0.0, 7.0), va, vb, &tols()).unwrap_err();
        assert!(matches!(err, BuildError::RangeOutsideDomain { .. }));
    }

    #[test]
    fn transformed_body_maps_geometry_and_keeps_topology() {
        let mut b = BodyBuilder::new();
        let va = b.add_vertex(ORIGIN);
        let vb = b.add_vertex(Point3::new(2.0, 0.0, 0.0));
        let _edge = b
            .add_edge(
                Curve3::Line(Line3::try_new(ORIGIN, X).unwrap()),
                (0.0, 2.0),
                va,
                vb,
                &tols(),
            )
            .unwrap();
        let body = b.build();
        let shift = ocad_math::Rigid3::new(Matrix3::identity(), vector![1.0, 0.0, 0.0]);
        let moved = transformed_body(&body, &shift);
        assert_eq!(moved.topo().len_edges(), 1);
        assert_eq!(moved.point(VertexId(1)), Ok(Point3::new(3.0, 0.0, 0.0)));
        assert_eq!(
            moved.edge_point(EdgeId(0), 1.0),
            Ok(Point3::new(2.0, 0.0, 0.0))
        );
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod closed_edge_tests {
    use super::*;
    use nalgebra::Vector3;
    use ocad_geom::{Circle3, Line3, Plane};
    use ocad_topo::{EdgeUse, Loop, Sense};

    /// A closed edge (start vertex == end vertex) builds, and a face
    /// bounded by that single use passes the loop-connectivity check:
    /// the chain closes because the edge's traversal endpoint is the
    /// vertex itself. This is the reference primitive's cap-ring form.
    #[test]
    fn closed_edge_and_single_use_ring_build() {
        let t = Tolerances::spike();
        let mut b = BodyBuilder::new();
        let v = b.add_vertex(Point3::new(10.0, 0.0, 2.0));
        let circle = Curve3::Circle(
            Circle3::try_new(
                Point3::new(0.0, 0.0, 2.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                10.0,
            )
            .unwrap(),
        );
        let edge = b
            .add_edge(circle.clone(), (0.0, std::f64::consts::TAU), v, v, &t)
            .expect("closed edge");
        let face = b
            .add_face(
                Surface::Plane(
                    Plane::try_new(
                        Point3::new(0.0, 0.0, 2.0),
                        Vector3::new(1.0, 0.0, 0.0),
                        Vector3::new(0.0, 1.0, 0.0),
                    )
                    .unwrap(),
                ),
                true,
                vec![Loop {
                    uses: vec![EdgeUse {
                        edge,
                        sense: Sense::Forward,
                    }],
                }],
                &t,
            )
            .expect("single-use closed ring");
        let _ = face;
        // A "closed" straight edge is a contradiction: the range end
        // evaluates off the shared vertex, so the builder rejects it.
        // Closed edges are the periodic curves' privilege (the reference's
        // same rule - degenerate edges do not exist).
        let line = Curve3::Line(
            Line3::try_new(Point3::new(10.0, 0.0, 2.0), Vector3::new(0.0, 0.0, 1.0)).unwrap(),
        );
        assert!(b.add_edge(line, (0.0, 4.0), v, v, &t).is_err());
    }
}
