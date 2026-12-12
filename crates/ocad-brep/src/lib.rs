//! B-rep model: the topology arena bound to geometry (K-01, K-08; TS-16/17).
//!
//! A [`Body`] owns one [`ocad_topo::Topology`] plus parallel geometry tables:
//! vertex points, edge curves with parameter ranges and per-entity
//! tolerances, and face surfaces. Surfaces and curves are plain values
//! shared by cloning between bodies — boolean rebuilds re-use the *same
//! surface value* on every split face, which is what keeps analytic types
//! analytic through exact operations (G-01; the reference behavior of the
//! OCCT pipeline recorded in docs/tech-selection.md TS-20).
//!
//! Kernel crate: pure computation (chapter 6, rule 4). Bodies are immutable
//! values (rule 13): operations build and return new ones.

use nalgebra::Point3;
use ocad_geom::{BSplineCurve, BSplineSurface, Circle3, Line3};
use ocad_topo::{EdgeId, FaceId, ShellId, SolidId, Topology, VertexId};

/// The curve carried by one edge, in its own parametrization: [`Line3`] by
/// arc length, [`Circle3`] by angle, splines by knot parameter.
#[derive(Debug, Clone, PartialEq)]
pub enum Curve3 {
    /// Straight segment.
    Line(Line3),
    /// Circular arc or full circle.
    Circle(Circle3),
    /// (Rational) B-spline, clamped.
    Spline(BSplineCurve),
}

impl Curve3 {
    /// Point at parameter `t`.
    pub fn point(&self, t: f64) -> Result<Point3<f64>, GeomError> {
        match self {
            Curve3::Line(c) => Ok(c.point(t)),
            Curve3::Circle(c) => Ok(c.point(t)),
            Curve3::Spline(c) => c.point(t).map_err(|_| GeomError::Evaluation),
        }
    }

    /// First derivative at `t`.
    pub fn derivative(&self, t: f64) -> Result<nalgebra::Vector3<f64>, GeomError> {
        match self {
            Curve3::Line(c) => Ok(c.derivative()),
            Curve3::Circle(c) => Ok(c.derivative(t)),
            Curve3::Spline(c) => c.derivative(t).map_err(|_| GeomError::Evaluation),
        }
    }

    /// Second derivative at `t`.
    pub fn second_derivative(&self, t: f64) -> Result<nalgebra::Vector3<f64>, GeomError> {
        match self {
            Curve3::Line(c) => Ok(c.second_derivative()),
            Curve3::Circle(c) => Ok(c.second_derivative(t)),
            Curve3::Spline(c) => c.second_derivative(t).map_err(|_| GeomError::Evaluation),
        }
    }

    /// The natural parameter domain: unbounded for lines, one turn for
    /// circles, the knot span for splines.
    pub fn domain(&self) -> (f64, f64) {
        match self {
            Curve3::Line(_) => (f64::NEG_INFINITY, f64::INFINITY),
            Curve3::Circle(_) => (0.0, std::f64::consts::TAU),
            Curve3::Spline(c) => c.domain(),
        }
    }

    /// The curve under a rigid transform (same variant, K-06).
    pub fn transformed(&self, t: &ocad_math::Rigid3) -> Self {
        match self {
            Curve3::Line(c) => Curve3::Line(c.transformed(t)),
            Curve3::Circle(c) => Curve3::Circle(c.transformed(t)),
            Curve3::Spline(c) => Curve3::Spline(c.transformed(t)),
        }
    }
}

/// The surface carried by one face. The five analytic variants are kept
/// distinct from the spline variant so exact operations can never blur them
/// (G-01, TS-18).
#[derive(Debug, Clone, PartialEq)]
pub enum Surface {
    /// Plane.
    Plane(ocad_geom::Plane),
    /// Cylinder of revolution.
    Cylinder(ocad_geom::Cylinder),
    /// Cone of revolution.
    Cone(ocad_geom::Cone),
    /// Sphere.
    Sphere(ocad_geom::Sphere),
    /// Torus.
    Torus(ocad_geom::Torus),
    /// (Rational) B-spline surface, clamped.
    Spline(BSplineSurface),
}

impl Surface {
    /// The analytic half of this surface, if it is analytic.
    pub fn analytic(&self) -> Option<ocad_geom::AnalyticSurface> {
        match self {
            Surface::Plane(s) => Some(ocad_geom::AnalyticSurface::Plane(s.clone())),
            Surface::Cylinder(s) => Some(ocad_geom::AnalyticSurface::Cylinder(s.clone())),
            Surface::Cone(s) => Some(ocad_geom::AnalyticSurface::Cone(s.clone())),
            Surface::Sphere(s) => Some(ocad_geom::AnalyticSurface::Sphere(s.clone())),
            Surface::Torus(s) => Some(ocad_geom::AnalyticSurface::Torus(s.clone())),
            Surface::Spline(_) => None,
        }
    }

    /// The surface under a rigid transform (same variant, K-06).
    pub fn transformed(&self, t: &ocad_math::Rigid3) -> Self {
        match self {
            Surface::Plane(s) => Surface::Plane(s.transformed(t)),
            Surface::Cylinder(s) => Surface::Cylinder(s.transformed(t)),
            Surface::Cone(s) => Surface::Cone(s.transformed(t)),
            Surface::Sphere(s) => Surface::Sphere(s.transformed(t)),
            Surface::Torus(s) => Surface::Torus(s.transformed(t)),
            Surface::Spline(s) => Surface::Spline(s.transformed(t)),
        }
    }

    /// Position plus the parametrization normal, for the analytic variants.
    pub fn evaluate(&self, u: f64, v: f64) -> Result<ocad_geom::SurfacePoint, GeomError> {
        self.analytic()
            .map(|a| a.evaluate(u, v))
            .ok_or(GeomError::Evaluation)
    }

    /// The `du x dv` direction of the uv parametrization (constant for
    /// planes and quadrics of revolution, pole-dependent otherwise).
    pub fn parametrization_normal(&self) -> Result<nalgebra::Vector3<f64>, GeomError> {
        match self {
            Surface::Plane(s) => Ok(s.normal()),
            Surface::Cylinder(s) => Ok(s.x_dir().cross(&s.y_dir())),
            Surface::Sphere(_) | Surface::Torus(_) | Surface::Spline(_) | Surface::Cone(_) => {
                Err(GeomError::Unsupported)
            }
        }
    }

    /// Position, for any variant.
    pub fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, GeomError> {
        match self {
            Surface::Plane(s) => Ok(s.point(u, v)),
            Surface::Cylinder(s) => Ok(s.point(u, v)),
            Surface::Cone(s) => Ok(s.point(u, v)),
            Surface::Sphere(s) => Ok(s.point(u, v)),
            Surface::Torus(s) => Ok(s.point(u, v)),
            Surface::Spline(s) => s.point(u, v).map_err(|_| GeomError::Evaluation),
        }
    }
}

/// Geometry bound to one edge.
#[derive(Debug, Clone, PartialEq)]
pub struct EdgeGeometry {
    /// The carried curve.
    pub curve: Curve3,
    /// Valid parameter range `[t0, t1]`; a closed edge has `t0 == t1`.
    pub range: (f64, f64),
    /// Edge tolerance in model units.
    pub tolerance: f64,
}

/// Geometry bound to one face.
#[derive(Debug, Clone, PartialEq)]
pub struct FaceGeometry {
    /// The carried surface.
    pub surface: Surface,
    /// Whether the loops' natural traversal (as stored, composed with each
    /// bound's edge orientations) runs counter-clockwise around the
    /// surface's own normal — the STEP `same_sense` fact.
    pub sense: bool,
    /// Face tolerance in model units.
    pub tolerance: f64,
}

/// One solid body: topology plus geometry.
#[derive(Debug, Clone, Default)]
pub struct Body {
    topo: Topology,
    points: Vec<Point3<f64>>,
    edges: Vec<EdgeGeometry>,
    faces: Vec<FaceGeometry>,
    shells: Vec<f64>,
    solids: Vec<ocad_topo::SolidData>,
}

/// Errors raised while binding geometry to topology.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum GeomError {
    /// A lookup hit an index that has no bound geometry.
    #[error("entity has no bound geometry")]
    Missing,
    /// An evaluation went out of the parameter domain.
    #[error("evaluation outside the parameter domain")]
    OutOfDomain,
    /// The stored geometry failed to evaluate (only possible on splines
    /// whose stored range disagrees with their knots).
    #[error("geometric evaluation failed")]
    Evaluation,
    /// The query needs a capability this slice does not cover.
    #[error("not supported by the current slice")]
    Unsupported,
}

impl Body {
    /// An empty body.
    pub fn new() -> Self {
        Self::default()
    }

    /// The topology arena.
    pub fn topo(&self) -> &Topology {
        &self.topo
    }

    /// Point of `vertex`.
    pub fn point(&self, vertex: VertexId) -> Result<Point3<f64>, GeomError> {
        self.points
            .get(vertex.0 as usize)
            .copied()
            .ok_or(GeomError::Missing)
    }

    /// Geometry of `edge`.
    pub fn edge(&self, edge: EdgeId) -> Result<&EdgeGeometry, GeomError> {
        self.edges.get(edge.0 as usize).ok_or(GeomError::Missing)
    }

    /// Geometry of `face`.
    pub fn face(&self, face: FaceId) -> Result<&FaceGeometry, GeomError> {
        self.faces.get(face.0 as usize).ok_or(GeomError::Missing)
    }

    /// Tolerance of `shell`.
    pub fn shell_tolerance(&self, shell: ShellId) -> Result<f64, GeomError> {
        self.shells
            .get(shell.0 as usize)
            .copied()
            .ok_or(GeomError::Missing)
    }

    /// The solid (topology payload) of `solid`.
    pub fn solid(&self, solid: SolidId) -> Result<ocad_topo::SolidData, GeomError> {
        self.solids
            .get(solid.0 as usize)
            .copied()
            .ok_or(GeomError::Missing)
    }

    /// Faces of the (single-shell) solid, with shell-level orientation.
    pub fn solid_faces(&self, solid: SolidId) -> Result<&[ocad_topo::FaceUse], GeomError> {
        let shell = self.solid(solid)?.shell;
        self.topo.shell_faces(shell).ok_or(GeomError::Missing)
    }

    /// Point on an edge at parameter `t`.
    pub fn edge_point(&self, edge: EdgeId, t: f64) -> Result<Point3<f64>, GeomError> {
        let g = self.edge(edge)?;
        g.curve.point(t)
    }

    /// Effective outward normal direction of a face at a surface point,
    /// composed of the surface normal and the face's `sense` fact.
    pub fn face_outward_normal(
        &self,
        face: FaceId,
        surface_normal: nalgebra::Vector3<f64>,
    ) -> nalgebra::Vector3<f64> {
        if self.faces.get(face.0 as usize).is_some_and(|f| f.sense) {
            surface_normal
        } else {
            -surface_normal
        }
    }

    /// Low-level construction views for `ocad-build` (K-12): the builder
    /// crate assembles bodies through these; algorithms only read.
    pub fn parts_mut(&mut self) -> PartsMut<'_> {
        PartsMut {
            topo: &mut self.topo,
            points: &mut self.points,
            edges: &mut self.edges,
            faces: &mut self.faces,
            shells: &mut self.shells,
            solids: &mut self.solids,
        }
    }

    /// Reads for builders that need to consult already-added data.
    pub fn parts(&self) -> Parts<'_> {
        Parts {
            topo: &self.topo,
            points: &self.points,
            edges: &self.edges,
            faces: &self.faces,
        }
    }
}

/// Mutable construction views handed to `ocad-build`.
pub struct PartsMut<'a> {
    /// Topology arena.
    pub topo: &'a mut Topology,
    /// Vertex points.
    pub points: &'a mut Vec<Point3<f64>>,
    /// Edge geometry.
    pub edges: &'a mut Vec<EdgeGeometry>,
    /// Face geometry.
    pub faces: &'a mut Vec<FaceGeometry>,
    /// Shell tolerances.
    pub shells: &'a mut Vec<f64>,
    /// Solid payloads.
    pub solids: &'a mut Vec<ocad_topo::SolidData>,
}

/// Read views for builders.
pub struct Parts<'a> {
    /// Topology arena.
    pub topo: &'a Topology,
    /// Vertex points.
    pub points: &'a [Point3<f64>],
    /// Edge geometry.
    pub edges: &'a [EdgeGeometry],
    /// Face geometry.
    pub faces: &'a [FaceGeometry],
}
