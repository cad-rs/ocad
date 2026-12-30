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
use ocad_brep::{Body, Curve3, Surface};
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, ShellId, SolidId, VertexId};

pub mod affine;
pub mod edge_curve;
pub mod nurbs;
pub mod prim;
mod scale;
mod seam;

pub use affine::{TransformError, affine_body, similarity_body};
pub use edge_curve::{EdgeCurve, Ranged};
pub use nurbs::nurbs_convert_body;
pub use scale::{ScaleError, scaled_body};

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
    /// A primitive argument violates its geometric preconditions
    /// (non-positive size, coincident radii, ...).
    #[error("invalid primitive argument: {reason}")]
    InvalidPrimitive {
        /// The violated precondition.
        reason: &'static str,
    },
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
        self.body.add_vertex(point)
    }

    /// Adds a vertex carrying `point` within `tolerance`.
    pub fn add_vertex_with_tolerance(&mut self, point: Point3<f64>, tolerance: f64) -> VertexId {
        self.body.add_vertex_with_tolerance(point, tolerance)
    }

    /// Replaces the tolerance of an already added vertex.
    pub fn set_vertex_tolerance(&mut self, vertex: VertexId, tolerance: f64) {
        let _ = self.body.set_vertex_tolerance(vertex, tolerance);
    }

    /// Replaces the tolerance of an already added edge.
    pub fn set_edge_tolerance(&mut self, edge: EdgeId, tolerance: f64) {
        let _ = self.body.set_edge_tolerance(edge, tolerance);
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
        // The endpoint check evaluates through the reference's adaptor
        // semantics: a range end may sit a rounding step outside an open
        // curve's own domain, and the evaluation saturates to the nearest
        // end instead of failing; periodic curves wrap and are evaluated
        // as stored.
        let (_, _, period) =
            curve_domain_and_period(&curve).ok_or(BuildError::RangeOutsideDomain {
                t0: range.0,
                t1: range.1,
            })?;
        let saturate = |t: f64| match period {
            Some(_) => t,
            None => {
                let (lo, hi) = curve.domain();
                t.clamp(lo, hi)
            }
        };
        let endpoint_on_vertex = |t: f64, vertex: VertexId| -> Result<bool, BuildError> {
            let curve_point =
                curve
                    .point(saturate(t))
                    .map_err(|_| BuildError::RangeOutsideDomain {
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
        self.body
            .add_edge(start, end, curve, range, tolerances.linear)
            .ok_or(BuildError::MissingPrerequisite)
    }

    /// Adds one edge from external data without the construction-time
    /// validation: container files may store ranges that disagree with
    /// their curves (the reference's reader accepts them as stored, and
    /// validity is the check tools' business). The arena append still
    /// requires both vertices to exist.
    pub fn add_edge_unchecked(
        &mut self,
        curve: Curve3,
        range: (f64, f64),
        start: VertexId,
        end: VertexId,
        tolerance: f64,
    ) -> Result<EdgeId, BuildError> {
        let len = self.body.topo().len_vertices();
        if start.0 as usize >= len || end.0 as usize >= len {
            return Err(BuildError::MissingPrerequisite);
        }
        self.body
            .add_edge(start, end, curve, range, tolerance)
            .ok_or(BuildError::MissingPrerequisite)
    }

    /// Adds one degenerated edge at `vertex`: no own geometry, the vertex
    /// carries both ends (the reference's pole edge). No curve-endpoint
    /// validation applies — the edge carries none.
    pub fn add_degenerated_edge(
        &mut self,
        vertex: VertexId,
        tolerances: &Tolerances,
    ) -> Result<EdgeId, BuildError> {
        if vertex.0 as usize >= self.body.topo().len_vertices() {
            return Err(BuildError::MissingPrerequisite);
        }
        self.body
            .add_degenerated_edge(vertex, tolerances.linear)
            .ok_or(BuildError::MissingPrerequisite)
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
        Ok(self.body.add_face(loops, surface, sense, tolerances.linear))
    }

    /// Adds a face without the loop-connectivity check: a STEP edge loop may
    /// list edges whose traversal ends do not chain (the reference adds each
    /// edge to the wire without a connectivity check and keeps the face).
    pub fn add_face_unchecked(
        &mut self,
        surface: Surface,
        sense: bool,
        loops: Vec<Loop>,
        tolerances: &Tolerances,
    ) -> FaceId {
        self.body.add_face(loops, surface, sense, tolerances.linear)
    }

    /// Attaches one interior loop to an already-added face.
    pub fn add_internal_loop(&mut self, face: FaceId, loop_: Loop) -> Result<(), BuildError> {
        self.body
            .add_internal_loop(face, loop_)
            .map_err(|_| BuildError::MissingPrerequisite)
    }

    /// Attaches a parameter-space curve to one edge of a face.
    pub fn add_face_pcurve(
        &mut self,
        face: FaceId,
        edge: EdgeId,
        curve: ocad_geom::Curve2,
        range: (f64, f64),
    ) -> Result<(), BuildError> {
        self.add_face_pcurve_with_sense(face, edge, curve, range, None)
    }

    /// Sets the natural parameter window of an already-added face, or clears
    /// it with `None`.
    pub fn set_face_window(
        &mut self,
        face: FaceId,
        window: Option<(f64, f64, f64, f64)>,
    ) -> Result<(), BuildError> {
        if (face.0 as usize) >= self.body.topo().len_faces() {
            return Err(BuildError::MissingPrerequisite);
        }
        self.body
            .set_face_window(face, window)
            .map_err(|_| BuildError::MissingPrerequisite)
    }

    /// Sets which loops of an already-added face are outer bounds.
    pub fn set_face_outer(&mut self, face: FaceId, outer: Vec<bool>) -> Result<(), BuildError> {
        self.body
            .set_face_outer(face, outer)
            .map_err(|_| BuildError::MissingPrerequisite)
    }

    /// Attaches a parameter-space curve to one edge of a face for one loop
    /// use direction (`sense = None` applies to either direction).
    pub fn add_face_pcurve_with_sense(
        &mut self,
        face: FaceId,
        edge: EdgeId,
        curve: ocad_geom::Curve2,
        range: (f64, f64),
        sense: Option<ocad_topo::Sense>,
    ) -> Result<(), BuildError> {
        if (face.0 as usize) >= self.body.topo().len_faces()
            || (edge.0 as usize) >= self.body.topo().len_edges()
        {
            return Err(BuildError::MissingPrerequisite);
        }
        self.body
            .add_face_pcurve(
                face,
                ocad_brep::Pcurve {
                    edge,
                    curve,
                    range,
                    sense,
                },
            )
            .map_err(|_| BuildError::MissingPrerequisite)
    }

    /// Adds a shell over already-added faces.
    pub fn add_shell(
        &mut self,
        faces: Vec<FaceUse>,
        tolerances: &Tolerances,
    ) -> Result<ShellId, BuildError> {
        for use_ in &faces {
            if (use_.face.0 as usize) >= self.body.topo().len_faces() {
                return Err(BuildError::MissingPrerequisite);
            }
        }
        Ok(self.body.add_shell(faces, tolerances.linear))
    }

    /// Adds a solid over an already-added shell.
    pub fn add_solid(&mut self, shell: ShellId) -> Result<SolidId, BuildError> {
        self.body
            .add_solid(shell)
            .ok_or(BuildError::MissingPrerequisite)
    }

    /// Adds a solid over an already-added outer shell and void shells.
    pub fn add_solid_with_voids(
        &mut self,
        shell: ShellId,
        voids: Vec<ShellId>,
    ) -> Result<SolidId, BuildError> {
        self.body
            .add_solid_with_voids(shell, voids)
            .ok_or(BuildError::MissingPrerequisite)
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
    let topo = body.topo();
    // The traversal endpoint of one use: a forward use ends at the edge's
    // own end (and starts at its start); a reversed use is the mirror image.
    let traversal_vertex = |use_: &EdgeUse, at_end: bool| -> Result<VertexId, BuildError> {
        let vertex = if use_.sense.is_forward() == at_end {
            topo.edge_end(use_.edge)
        } else {
            topo.edge_start(use_.edge)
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

/// The plane reflection across one plane (point + unit normal): the
/// improper half of the transform family the rigid maps do not carry.
#[derive(Debug, Clone, PartialEq)]
pub struct Mirror {
    /// The reflection's linear part (`I - 2 n n^T`).
    linear: nalgebra::Matrix3<f64>,
    /// The translation that anchors the plane
    /// (`2 (point . n) n`).
    offset: nalgebra::Vector3<f64>,
}

impl Mirror {
    /// The reflection across the plane through `point` with the given
    /// normal (normalized here).
    pub fn across_plane(
        point: nalgebra::Point3<f64>,
        normal: nalgebra::Vector3<f64>,
    ) -> Option<Self> {
        let n = normal.try_normalize(1e-12)?;
        let linear = nalgebra::Matrix3::identity() - 2.0 * n * n.transpose();
        Some(Self {
            linear,
            offset: 2.0 * n.dot(&point.coords) * n,
        })
    }

    fn apply_point(&self, p: nalgebra::Point3<f64>) -> nalgebra::Point3<f64> {
        nalgebra::Point3::from(self.linear * p.coords + self.offset)
    }

    fn apply_vector(&self, v: nalgebra::Vector3<f64>) -> nalgebra::Vector3<f64> {
        self.linear * v
    }

    /// The mirror image of one curve. Only the carriers with a closed
    /// reflection form are carried; the rest answer `None` (the command
    /// refuses rather than guessing).
    fn curve(&self, curve: &Curve3) -> Option<Curve3> {
        match curve {
            Curve3::Line(l) => {
                let origin = self.apply_point(l.origin());
                let direction = self.apply_vector(l.derivative());
                ocad_geom::Line3::try_new(origin, direction)
                    .ok()
                    .map(Curve3::Line)
            }
            Curve3::Circle(c) => {
                let center = self.apply_point(c.center());
                let x = self.apply_vector(c.x_dir());
                let y = self.apply_vector(c.y_dir());
                ocad_geom::Circle3::try_new(center, x, y, c.radius())
                    .ok()
                    .map(Curve3::Circle)
            }
            Curve3::Ellipse(e) => {
                let center = self.apply_point(e.center());
                let x = self.apply_vector(e.x_dir());
                let y = self.apply_vector(e.y_dir());
                ocad_geom::Ellipse3::try_new(center, x, y, e.major_radius(), e.minor_radius())
                    .ok()
                    .map(Curve3::Ellipse)
            }
            // These carriers map point for point under any linear map: the
            // conics carry their frame vectors, the spline its control
            // positions, so the rigid-transform path with the reflection's
            // matrix is the exact image.
            Curve3::Parabola(_) | Curve3::Hyperbola(_) | Curve3::Spline(_) => {
                Some(curve.transformed(&self.as_affine()))
            }
            _ => None,
        }
    }

    /// The reflection as the affine map `p -> linear p + offset`.
    fn as_affine(&self) -> ocad_math::Rigid3 {
        ocad_math::Rigid3::new(self.linear, self.offset)
    }

    /// The mirror image of one surface (the same closed-form rule as the
    /// curve arm).
    fn surface(&self, surface: &Surface) -> Option<Surface> {
        match surface {
            Surface::Plane(p) => {
                let origin = self.apply_point(p.origin());
                let u = self.apply_vector(p.u_dir());
                let v = self.apply_vector(p.v_dir());
                ocad_geom::Plane::try_new(origin, u, v)
                    .ok()
                    .map(Surface::Plane)
            }
            Surface::Cylinder(c) => {
                let origin = self.apply_point(c.origin());
                let axis = self.apply_vector(c.axis());
                let x = self.apply_vector(c.x_dir());
                let y = self.apply_vector(c.y_dir());
                ocad_geom::Cylinder::try_new(origin, axis, x, y, c.radius())
                    .ok()
                    .map(Surface::Cylinder)
            }
            Surface::Extrusion(e) => {
                let basis = self.curve(&e.basis)?;
                let dir = self.apply_vector(e.dir);
                ocad_brep::ExtrusionSurface::try_new(basis, dir)
                    .ok()
                    .map(Surface::Extrusion)
            }
            // The mirrored frames are left-handed, which the analytic
            // carriers accept: their points are then exactly the images.
            Surface::Sphere(s) => ocad_geom::Sphere::try_new(
                self.apply_point(s.center()),
                self.apply_vector(s.x_dir()),
                self.apply_vector(s.y_dir()),
                self.apply_vector(s.z_dir()),
                s.radius(),
            )
            .ok()
            .map(Surface::Sphere),
            Surface::Cone(c) => ocad_geom::Cone::try_new(
                self.apply_point(c.apex()),
                self.apply_vector(c.axis()),
                self.apply_vector(c.x_dir()),
                self.apply_vector(c.y_dir()),
                c.semi_angle(),
            )
            .ok()
            .map(Surface::Cone),
            Surface::Torus(t) => ocad_geom::Torus::try_new(
                self.apply_point(t.center()),
                self.apply_vector(t.x_dir()),
                self.apply_vector(t.y_dir()),
                self.apply_vector(t.z_dir()),
                t.major_radius(),
                t.minor_radius(),
            )
            .ok()
            .map(Surface::Torus),
            Surface::Spline(_) => Some(surface.transformed(&self.as_affine())),
            _ => None,
        }
    }
}

/// A new body mapped through a plane reflection: same topology, every
/// geometric payload mirrored, and every orientation flag flipped (the
/// improper transform reverses the shape's traversal senses).
///
/// The carriers without a closed reflection form refuse the whole
/// transform (`None`) instead of silently dropping precision.
pub fn reflected_body(body: &Body, mirror: &Mirror) -> Option<Body> {
    let mut out = Body::new();
    let topo = body.topo();
    for i in 0..topo.len_vertices() {
        let vertex = VertexId(i as u32);
        let p = body.point(vertex).unwrap_or(nalgebra::Point3::origin());
        out.add_vertex(mirror.apply_point(p));
    }
    for i in 0..topo.len_edges() {
        let edge = EdgeId(i as u32);
        let (Some(start), Some(end)) = (topo.edge_start(edge), topo.edge_end(edge)) else {
            continue;
        };
        let Ok(geometry) = body.edge(edge) else {
            continue;
        };
        if geometry.degenerated {
            out.add_degenerated_edge(start, geometry.tolerance);
            continue;
        }
        let curve = mirror.curve(&geometry.curve)?;
        out.add_edge(start, end, curve, geometry.range, geometry.tolerance);
    }
    for i in 0..topo.len_faces() {
        let face = FaceId(i as u32);
        let loops = topo.face_loops(face).unwrap_or(&[]);
        // The reflection reverses every traversal sense, so the mirrored
        // loops still wind counter-clockwise around the (flipped) surface
        // normal.
        let loops = loops
            .iter()
            .map(|loop_| Loop {
                uses: loop_
                    .uses
                    .iter()
                    .map(|use_| EdgeUse {
                        edge: use_.edge,
                        sense: use_.sense.flipped(),
                    })
                    .collect(),
            })
            .collect();
        let Ok(geometry) = body.face(face) else {
            continue;
        };
        out.add_face(
            loops,
            mirror.surface(&geometry.surface)?,
            !geometry.sense,
            geometry.tolerance,
        );
    }
    for i in 0..topo.len_shells() {
        let shell = ShellId(i as u32);
        let faces = topo.shell_faces(shell).unwrap_or(&[]);
        let faces = faces
            .iter()
            .map(|use_| ocad_topo::FaceUse {
                face: use_.face,
                sense: use_.sense.flipped(),
            })
            .collect();
        let tolerance = body.shell_tolerance(shell).unwrap_or(0.0);
        out.add_shell(faces, tolerance);
    }
    for i in 0..topo.len_solids() {
        let solid = SolidId(i as u32);
        if let Some(shell) = topo.solid_shell(solid) {
            let voids = topo.solid_voids(solid).unwrap_or(&[]).to_vec();
            out.add_solid_with_voids(shell, voids);
        }
    }
    let mut built = out;
    built.orientation = body.orientation.flipped();
    Some(built)
}

/// A new body mapped through a rigid transform: same topology, every
/// geometric payload transformed (K-06). With the identity transform the
/// result is bit-identical to the input.
pub fn transformed_body(body: &Body, t: &ocad_math::Rigid3) -> Body {
    let mut out = Body::new();
    let topo = body.topo();
    for i in 0..topo.len_vertices() {
        let vertex = VertexId(i as u32);
        let p = body.point(vertex).unwrap_or(Point3::origin());
        out.add_vertex(t.apply_point(p));
    }
    for i in 0..topo.len_edges() {
        let edge = EdgeId(i as u32);
        let (Some(start), Some(end)) = (topo.edge_start(edge), topo.edge_end(edge)) else {
            continue;
        };
        let Ok(geometry) = body.edge(edge) else {
            continue;
        };
        if geometry.degenerated {
            // The pole edge carries no own geometry; the flag must
            // survive the transform or the twin stops being the twin
            // (K-06 identity).
            out.add_degenerated_edge(start, geometry.tolerance);
            continue;
        }
        out.add_edge(
            start,
            end,
            geometry.curve.transformed(t),
            geometry.range,
            geometry.tolerance,
        );
    }
    for i in 0..topo.len_faces() {
        let face = FaceId(i as u32);
        let loops = topo.face_loops(face).unwrap_or(&[]).to_vec();
        let Ok(geometry) = body.face(face) else {
            continue;
        };
        let face_id = out.add_face(
            loops,
            geometry.surface.transformed(t),
            geometry.sense,
            geometry.tolerance,
        );
        let _ = out.set_face_window(face_id, geometry.window);
        let _ = out.set_face_outer(face_id, geometry.outer.clone());
        for pcurve in &geometry.pcurves {
            let _ = out.add_face_pcurve(face_id, pcurve.clone());
        }
    }
    for i in 0..topo.len_shells() {
        let shell = ShellId(i as u32);
        let faces = topo.shell_faces(shell).unwrap_or(&[]).to_vec();
        let tolerance = body.shell_tolerance(shell).unwrap_or(0.0);
        out.add_shell(faces, tolerance);
    }
    for i in 0..topo.len_solids() {
        let solid = SolidId(i as u32);
        if let Some(shell) = topo.solid_shell(solid) {
            let voids = topo.solid_voids(solid).unwrap_or(&[]).to_vec();
            out.add_solid_with_voids(shell, voids);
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
    fn degenerated_edge_carries_no_geometry_and_one_vertex() {
        use ocad_geom::{Circle3, Plane};
        use ocad_topo::{EdgeUse, Loop, Sense};
        let mut b = BodyBuilder::new();
        let south = b.add_vertex(nalgebra::Point3::new(0.0, 0.0, -1.0));
        let north = b.add_vertex(nalgebra::Point3::new(0.0, 0.0, 1.0));
        let seam = b
            .add_edge(
                Curve3::Circle(
                    Circle3::try_new(
                        nalgebra::Point3::new(0.0, 0.0, 0.0),
                        nalgebra::Vector3::new(1.0, 0.0, 0.0),
                        nalgebra::Vector3::new(0.0, 0.0, 1.0),
                        1.0,
                    )
                    .unwrap(),
                ),
                (1.5 * std::f64::consts::PI, 2.5 * std::f64::consts::PI),
                south,
                north,
                &Tolerances::spike(),
            )
            .unwrap();
        let deg_north = b.add_degenerated_edge(north, &Tolerances::spike()).unwrap();
        let deg_south = b.add_degenerated_edge(south, &Tolerances::spike()).unwrap();
        let face = b
            .add_face(
                Surface::Plane(
                    Plane::try_new(
                        nalgebra::Point3::new(0.0, 0.0, 0.0),
                        nalgebra::Vector3::new(1.0, 0.0, 0.0),
                        nalgebra::Vector3::new(0.0, 1.0, 0.0),
                    )
                    .unwrap(),
                ),
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: deg_south,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: seam,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: deg_north,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: seam,
                            sense: Sense::Reversed,
                        },
                    ],
                }],
                &Tolerances::spike(),
            )
            .unwrap();
        let body = b.peek();
        let deg = body.edge(deg_north).unwrap();
        assert!(deg.degenerated);
        assert_eq!(deg.range, (0.0, 0.0));
        // Every evaluation lands on the pole.
        let p = body.edge_point(deg_north, 0.5).unwrap();
        assert!((p - nalgebra::Point3::new(0.0, 0.0, 1.0)).norm() < 1e-12);
        // The face validates: one wire, four uses, seam twice.
        assert_eq!(body.topo().face_loops(face).unwrap().len(), 1);
        let _ = (deg_south,);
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

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod transform_tests {
    use super::*;
    use crate::prim;
    use nalgebra::{Matrix3, vector};

    /// K-06 identity: a transformed degenerated body keeps the pole
    /// edges degenerated (the flag rides the transform, not the build).
    #[test]
    fn transformed_body_preserves_degenerated_edges() {
        let sphere = prim::sphere_solid(1.5).unwrap();
        let t = ocad_math::Rigid3::new(Matrix3::identity(), vector![0.5, 0.0, 0.5]);
        let moved = transformed_body(&sphere, &t);
        let want: Vec<bool> = (0..sphere.topo().len_edges())
            .map(|i| sphere.edge(EdgeId(i as u32)).unwrap().degenerated)
            .collect();
        let got: Vec<bool> = (0..moved.topo().len_edges())
            .map(|i| moved.edge(EdgeId(i as u32)).unwrap().degenerated)
            .collect();
        assert_eq!(
            got, want,
            "the degeneration flags must survive the transform"
        );
        assert_eq!(
            got.iter().filter(|&&d| d).count(),
            2,
            "a sphere carries two pole edges"
        );
        // Vertex positions move; the payload count does not change.
        assert_eq!(moved.topo().len_vertices(), sphere.topo().len_vertices());
        assert_eq!(moved.topo().len_faces(), sphere.topo().len_faces());
    }
}
