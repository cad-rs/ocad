//! View-dependent hidden-line classification for B-rep strokes (E-08).
//!
//! The caller supplies projected strokes (edges, silhouettes) as model-space
//! polylines; this module splits them where their projections cross and
//! classifies every piece by a ray toward the eye against the trimmed faces
//! of the scene bodies. A piece is [`HlrVisibility::Visible`] when the ray
//! reaches the viewer without meeting a face, [`HlrVisibility::Hidden`] when
//! it meets one, and [`HlrVisibility::Uncertain`] when a face or ray cannot
//! be decided cleanly. The rules follow the reference's exact hidden-line
//! pipeline (docs/competitor-survey.md §7), without boolean operations.
//!
//! Kernel crate: pure computation (chapter 6, rule 4), deterministic and
//! without threads.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Point3, Vector3};
use ocad_brep::Body;
use ocad_math::{Rigid3, Tolerances};
use ocad_topo::{EdgeId, FaceId};

use ocad_topoalgo::SplineRayPatches;
use ocad_topoalgo::classify::{ClassifyError, ray_face_hits_prepared};
use ocad_topoalgo::domain::{DomainSide, SweptFaceDomain};

/// A hidden-line failure.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum HlrError {
    /// A view, stroke or parameter is invalid.
    #[error("invalid hidden-line parameter: {0}")]
    InvalidParameter(&'static str),
    /// A stroke refers to a body index outside the scene.
    #[error("stroke body index is out of range")]
    InvalidBody,
    /// A referenced topology entity has no bound geometry.
    #[error("entity has no bound geometry")]
    Missing,
    /// A face carrier is outside the exact ray-classification set.
    #[error("hidden-line classification does not support this geometry")]
    Unsupported,
    /// A deterministic work budget was exceeded.
    #[error("hidden-line budget exceeded: {0}")]
    Budget(&'static str),
}

impl From<ClassifyError> for HlrError {
    fn from(error: ClassifyError) -> Self {
        match error {
            ClassifyError::Missing => Self::Missing,
            ClassifyError::Unsupported | ClassifyError::Undecidable => Self::Unsupported,
        }
    }
}

/// The view plane and projection used by hidden-line classification.
///
/// A parallel view looks along `direction` (from the eye into the scene)
/// with `up` the approximate screen-up direction. A perspective view looks
/// from `eye` toward `target` with `up` the approximate screen-up direction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HlrView {
    right: Vector3<f64>,
    up: Vector3<f64>,
    forward: Vector3<f64>,
    eye: Option<Point3<f64>>,
    scale: f64,
}

impl HlrView {
    /// A parallel view along `direction` (from the eye into the scene).
    ///
    /// # Errors
    /// [`HlrError::InvalidParameter`] when `direction` or `up` is zero or
    /// parallel to it.
    pub fn parallel(direction: Vector3<f64>, up: Vector3<f64>) -> Result<Self, HlrError> {
        let forward = unit(direction, "view direction")?;
        let right = perpendicular_frame(forward, up)?;
        let up = right.cross(&forward);
        Ok(Self {
            right,
            up,
            forward,
            eye: None,
            scale: 1.0,
        })
    }

    /// A perspective view from `eye` toward `target`.
    ///
    /// # Errors
    /// [`HlrError::InvalidParameter`] when `eye` and `target` coincide, or
    /// when `up` is zero or parallel to the sight line.
    pub fn perspective(
        eye: Point3<f64>,
        target: Point3<f64>,
        up: Vector3<f64>,
    ) -> Result<Self, HlrError> {
        if !eye.coords.iter().all(|x| x.is_finite()) || !target.coords.iter().all(|x| x.is_finite())
        {
            return Err(HlrError::InvalidParameter("perspective eye or target"));
        }
        let sight = target - eye;
        let distance = sight.norm();
        if distance <= f64::EPSILON {
            return Err(HlrError::InvalidParameter("perspective eye and target"));
        }
        let forward = sight / distance;
        let right = perpendicular_frame(forward, up)?;
        let up = right.cross(&forward);
        Ok(Self {
            right,
            up,
            forward,
            eye: Some(eye),
            scale: distance,
        })
    }

    /// Projects `p` to view-plane coordinates, or `None` when a perspective
    /// point lies at or behind the eye plane.
    pub fn project(&self, p: Point3<f64>) -> Option<[f64; 2]> {
        if let Some(eye) = self.eye {
            let w = p - eye;
            let depth = w.dot(&self.forward);
            if depth <= 0.0 {
                return None;
            }
            Some([
                w.dot(&self.right) / depth * self.scale,
                w.dot(&self.up) / depth * self.scale,
            ])
        } else {
            Some([p.coords.dot(&self.right), p.coords.dot(&self.up)])
        }
    }

    /// Projects a direction into the view's parallel affine part.
    pub fn project_vector(&self, v: Vector3<f64>) -> [f64; 2] {
        [v.dot(&self.right), v.dot(&self.up)]
    }

    pub(crate) fn project_derivative(
        &self,
        p: Point3<f64>,
        dp: Vector3<f64>,
    ) -> Option<([f64; 2], [f64; 2])> {
        if let Some(eye) = self.eye {
            let w = p - eye;
            let depth = w.dot(&self.forward);
            if depth <= 0.0 {
                return None;
            }
            let wr = w.dot(&self.right);
            let wu = w.dot(&self.up);
            let dr = dp.dot(&self.right);
            let du = dp.dot(&self.up);
            let df = dp.dot(&self.forward);
            let inv = 1.0 / depth;
            let scale = self.scale * inv;
            Some((
                [wr * inv * self.scale, wu * inv * self.scale],
                [(dr - wr * inv * df) * scale, (du - wu * inv * df) * scale],
            ))
        } else {
            Some((
                [p.coords.dot(&self.right), p.coords.dot(&self.up)],
                [dp.dot(&self.right), dp.dot(&self.up)],
            ))
        }
    }

    /// Unit direction from `p` toward the eye, or `None` when `p` is the
    /// perspective eye.
    pub fn toward_eye(&self, p: Point3<f64>) -> Option<Vector3<f64>> {
        match self.eye {
            Some(eye) => {
                let v = eye - p;
                let len = v.norm();
                if len <= f64::EPSILON {
                    None
                } else {
                    Some(v / len)
                }
            }
            None => Some(-self.forward),
        }
    }

    /// View depth of `p`: smaller values are nearer the eye.
    pub fn depth(&self, p: Point3<f64>) -> f64 {
        match self.eye {
            Some(eye) => (p - eye).dot(&self.forward),
            None => p.coords.dot(&self.forward),
        }
    }

    /// Whether this is a parallel view.
    pub fn is_parallel(&self) -> bool {
        self.eye.is_none()
    }

    /// The parallel direction (from the eye into the scene), if parallel.
    pub fn parallel_direction(&self) -> Option<Vector3<f64>> {
        self.eye.is_none().then_some(self.forward)
    }

    /// The perspective eye point, if perspective.
    pub fn eye(&self) -> Option<Point3<f64>> {
        self.eye
    }
}

fn unit(v: Vector3<f64>, what: &'static str) -> Result<Vector3<f64>, HlrError> {
    if !v.iter().all(|x| x.is_finite()) {
        return Err(HlrError::InvalidParameter(what));
    }
    let len = v.norm();
    if len <= f64::EPSILON {
        return Err(HlrError::InvalidParameter(what));
    }
    Ok(v / len)
}

fn perpendicular_frame(forward: Vector3<f64>, up: Vector3<f64>) -> Result<Vector3<f64>, HlrError> {
    let up = unit(up, "view up direction")?;
    let right = forward.cross(&up);
    let len = right.norm();
    if len <= f64::EPSILON {
        return Err(HlrError::InvalidParameter("view up direction"));
    }
    Ok(right / len)
}

/// What a stroke comes from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HlrSource {
    /// An edge of its body.
    Edge(EdgeId),
    /// The silhouette of a face of its body.
    Face(FaceId),
}

/// How a stroke reads in a drawing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HlrLineKind {
    /// A boundary or crease edge of the model.
    Sharp,
    /// An edge between tangent faces.
    Smooth,
    /// A face silhouette where the surface turns away from the viewer.
    Outline,
}

/// Whether a piece is seen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HlrVisibility {
    /// Seen by the viewer.
    Visible,
    /// Hidden behind a face.
    Hidden,
    /// Not decided: a face or ray was grazing or unsupported.
    Uncertain,
}

/// Exact model-space carrier of a stroke, where one exists.
#[derive(Debug, Clone, PartialEq)]
pub enum HlrExactCurve {
    /// Straight segment between two points.
    Line {
        /// Segment start.
        start: Point3<f64>,
        /// Segment end.
        end: Point3<f64>,
    },
    /// Circular arc in its own 3D frame.
    Circle {
        /// Circle center.
        center: Point3<f64>,
        /// Unit x axis of the circle plane.
        x_axis: Vector3<f64>,
        /// Unit y axis of the circle plane.
        y_axis: Vector3<f64>,
        /// Circle radius.
        radius: f64,
        /// Arc start angle, in radians.
        start_angle: f64,
        /// Arc signed sweep angle, in radians.
        sweep_angle: f64,
    },
    /// Elliptic arc in its own 3D frame, parameterized as
    /// `center + x_radius cos(u) x_axis + y_radius sin(u) y_axis`.
    Ellipse {
        /// Ellipse center.
        center: Point3<f64>,
        /// Unit x axis of the ellipse plane.
        x_axis: Vector3<f64>,
        /// Unit y axis of the ellipse plane.
        y_axis: Vector3<f64>,
        /// Radius along `x_axis`.
        x_radius: f64,
        /// Radius along `y_axis`.
        y_radius: f64,
        /// Arc start eccentric angle, in radians.
        start_angle: f64,
        /// Arc signed sweep angle, in radians.
        sweep_angle: f64,
    },
}

/// Exact 2D shape of one projected curve piece.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum HlrCurveShape {
    /// Sampled polyline only.
    Polyline,
    /// Straight segment in view coordinates.
    Line {
        /// Segment start in view coordinates.
        start: [f64; 2],
        /// Segment end in view coordinates.
        end: [f64; 2],
    },
    /// Circular arc in view coordinates.
    Arc {
        /// Center in view coordinates.
        center: [f64; 2],
        /// Arc radius in view coordinates.
        radius: f64,
        /// Start angle in radians.
        start_angle: f64,
        /// Signed sweep in radians.
        sweep_angle: f64,
        /// Whether the arc covers a whole circle.
        full: bool,
    },
    /// Elliptic arc in view coordinates, parameterized as
    /// `center + x_axis cos(t) + y_axis sin(t)`; the axis vectors are
    /// conjugate radius vectors of the projected circle or ellipse.
    Ellipse {
        /// Center in view coordinates.
        center: [f64; 2],
        /// Conjugate radius vector along parameter zero.
        x_axis: [f64; 2],
        /// Conjugate radius vector along parameter quarter turn.
        y_axis: [f64; 2],
        /// Start parameter in radians.
        start_angle: f64,
        /// Signed sweep in radians.
        sweep_angle: f64,
        /// Whether the arc covers a whole ellipse.
        full: bool,
    },
    /// Perspective projection of a 3D circle or ellipse, in homogeneous
    /// view coordinates: `(center + x_axis cos(t) + y_axis sin(t))`
    /// dehomogenized by its third coordinate.
    ProjectiveConic {
        /// Homogeneous center.
        center: [f64; 3],
        /// Homogeneous conjugate radius vector at parameter zero.
        x_axis: [f64; 3],
        /// Homogeneous conjugate radius vector at parameter quarter turn.
        y_axis: [f64; 3],
        /// Start parameter in radians.
        start_angle: f64,
        /// Signed sweep in radians.
        sweep_angle: f64,
        /// Whether the arc covers a whole projected conic.
        full: bool,
    },
}

/// One stroke entering hidden-line classification.
#[derive(Debug, Clone, PartialEq)]
pub struct HlrStroke {
    /// Index into the scene's body slice.
    pub body: usize,
    /// The edge or face the stroke comes from.
    pub source: HlrSource,
    /// The stroke's drawing role.
    pub kind: HlrLineKind,
    /// Model-space polyline points.
    pub points: Vec<Point3<f64>>,
    /// Whether the last point connects back to the first.
    pub closed: bool,
    /// Exact carrier when the stroke is a line, circle or ellipse.
    pub exact: Option<HlrExactCurve>,
}

/// Hidden-line controls.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HlrParams {
    /// Chord/point tolerance used for near-coincidence and ray skin.
    pub tolerance: f64,
    /// Scalar tolerance policy for domain and ray decisions.
    pub tolerances: Tolerances,
    /// Most visibility ray queries allowed in one call.
    pub max_rays: usize,
    /// Most emitted curve pieces allowed in one call.
    pub max_pieces: usize,
    /// Whether the post-processing pass removes covered coincident curves.
    pub coverage: bool,
}

/// Default visibility-query budget.
pub const DEFAULT_MAX_RAYS: usize = 20_000_000;
/// Default emitted-piece budget.
pub const DEFAULT_MAX_PIECES: usize = 100_000;

impl Default for HlrParams {
    fn default() -> Self {
        Self {
            tolerance: 0.01,
            tolerances: Tolerances::spike(),
            max_rays: DEFAULT_MAX_RAYS,
            max_pieces: DEFAULT_MAX_PIECES,
            coverage: true,
        }
    }
}

impl HlrParams {
    /// Builds parameters with the given linear tolerance and strict scalar
    /// tolerance policy.
    pub const fn new(tolerance: f64) -> Self {
        Self {
            tolerance,
            tolerances: Tolerances::spike(),
            max_rays: DEFAULT_MAX_RAYS,
            max_pieces: DEFAULT_MAX_PIECES,
            coverage: true,
        }
    }
}

/// What one hidden-line run took.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct HlrStats {
    /// Prepared strokes that entered classification.
    pub strokes: usize,
    /// Projected curve crossings found and cut.
    pub crossings: usize,
    /// Emitted pieces before merging and coverage removal.
    pub pieces: usize,
    /// Final visible curves.
    pub visible_pieces: usize,
    /// Final hidden curves.
    pub hidden_pieces: usize,
    /// Final uncertain curves.
    pub uncertain_pieces: usize,
    /// Curves removed by the coverage pass.
    pub covered_removed: usize,
    /// Visibility queries cast.
    pub rays: usize,
    /// Face or triangle ray tests inside visibility queries.
    pub surface_tests: usize,
}

/// One visible, hidden or uncertain stretch of a stroke.
#[derive(Debug, Clone, PartialEq)]
pub struct HlrCurve {
    /// Index into the scene's body slice.
    pub body: usize,
    /// The edge or face the stroke comes from.
    pub source: HlrSource,
    /// The stroke's drawing role.
    pub kind: HlrLineKind,
    /// Whether this stretch is seen.
    pub visibility: HlrVisibility,
    /// Model-space points along the stretch.
    pub points: Vec<[f64; 3]>,
    /// View-plane coordinates paired with `points`.
    pub screen: Vec<[f64; 2]>,
    /// Exact 2D shape when the carrier projects analytically.
    pub shape: HlrCurveShape,
}

/// One placed body in a hidden-line scene: `world = rotation * local + translation`.
#[derive(Debug, Clone, Copy)]
pub struct HlrPlacedBody<'a> {
    /// The body in its own model coordinates.
    pub body: &'a Body,
    /// Rigid placement from the body's coordinates into the scene.
    pub placement: Rigid3,
}

/// Classifies the projected strokes of a placed scene into visible, hidden
/// and uncertain stretches.
///
/// Stroke and curve points are in world coordinates; each body's faces are
/// tested in its local coordinates through the inverse placement. Strokes are
/// split where their 2D projections cross or touch, and then each piece is
/// classified by a ray toward the eye against every face of every scene body.
/// Pieces whose visibility changes inside them are refined by deterministic
/// sampling and subdivision. Output order follows the input stroke order and
/// then parameter order within each stroke.
///
/// # Errors
/// [`HlrError`] for invalid view/parameters/placements, out-of-range body
/// indices or a missing bound entity.
pub fn hidden_lines_scene(
    bodies: &[HlrPlacedBody<'_>],
    view: &HlrView,
    strokes: &[HlrStroke],
    params: &HlrParams,
) -> Result<Vec<HlrCurve>, HlrError> {
    hidden_lines_scene_with_stats(bodies, view, strokes, params).map(|(curves, _)| curves)
}

/// Classifies a placed scene and returns the run's counters.
///
/// # Errors
/// [`HlrError`] for invalid view/parameters/placements, out-of-range body
/// indices, a missing bound entity or an exceeded budget.
pub fn hidden_lines_scene_with_stats(
    bodies: &[HlrPlacedBody<'_>],
    view: &HlrView,
    strokes: &[HlrStroke],
    params: &HlrParams,
) -> Result<(Vec<HlrCurve>, HlrStats), HlrError> {
    validate_params(params)?;
    for placed in bodies {
        validate_placement(&placed.placement, params)?;
    }
    let body_refs: Vec<&Body> = bodies.iter().map(|placed| placed.body).collect();
    let spline_patches: Vec<Vec<Option<SplineRayPatches>>> = bodies
        .iter()
        .map(|placed| {
            (0..placed.body.topo().len_faces())
                .map(|index| {
                    let face = FaceId(index as u32);
                    let geometry = placed.body.face(face).ok()?;
                    match &geometry.surface {
                        ocad_brep::Surface::Spline(spline) => SplineRayPatches::new(spline),
                        _ => None,
                    }
                })
                .collect()
        })
        .collect();
    let swept_domains: Vec<Vec<Option<SweptFaceDomain>>> = bodies
        .iter()
        .map(|placed| {
            (0..placed.body.topo().len_faces())
                .map(|index| {
                    let face = FaceId(index as u32);
                    SweptFaceDomain::prepare_for_face(placed.body, face)
                        .ok()
                        .flatten()
                })
                .collect()
        })
        .collect();
    let oracle = ExactOracle {
        bodies,
        spline_patches,
        swept_domains,
    };
    let mut stats = HlrStats::default();
    let curves = hidden_lines_with_oracle(&body_refs, &oracle, view, strokes, params, &mut stats)?;
    Ok((curves, stats))
}

/// Classifies the projected strokes of an unplaced body scene into visible,
/// hidden and uncertain stretches.
///
/// This is [`hidden_lines_scene`] with an identity placement for every body.
///
/// # Errors
/// [`HlrError`] for invalid view/parameters, out-of-range body indices or a
/// missing bound entity.
pub fn hidden_lines(
    bodies: &[&Body],
    view: &HlrView,
    strokes: &[HlrStroke],
    params: &HlrParams,
) -> Result<Vec<HlrCurve>, HlrError> {
    let placed: Vec<HlrPlacedBody<'_>> = bodies
        .iter()
        .map(|&body| HlrPlacedBody {
            body,
            placement: Rigid3::identity(),
        })
        .collect();
    hidden_lines_scene(&placed, view, strokes, params)
}

const PLACEMENT_EPS: f64 = 1.0e-9;

pub(crate) fn validate_placement(placement: &Rigid3, params: &HlrParams) -> Result<(), HlrError> {
    let rotation = &placement.rotation;
    let translation = &placement.translation;
    if !rotation.iter().all(|v| v.is_finite()) || !translation.iter().all(|v| v.is_finite()) {
        return Err(HlrError::InvalidParameter("body placement"));
    }
    let eps = PLACEMENT_EPS.max(params.tolerances.angular);
    let product = rotation.transpose() * rotation;
    for i in 0..3 {
        for j in 0..3 {
            let target = if i == j { 1.0 } else { 0.0 };
            if (product[(i, j)] - target).abs() > eps {
                return Err(HlrError::InvalidParameter("body placement"));
            }
        }
    }
    if (rotation.determinant() - 1.0).abs() > PLACEMENT_EPS {
        return Err(HlrError::InvalidParameter("body placement"));
    }
    Ok(())
}

pub(crate) fn placement_local_point(placement: &Rigid3, p: Point3<f64>) -> Point3<f64> {
    let r = placement.rotation.transpose();
    Point3::from(r * (p.coords - placement.translation))
}

pub(crate) fn placement_local_dir(placement: &Rigid3, v: Vector3<f64>) -> Vector3<f64> {
    placement.rotation.transpose() * v
}

/// The visibility source behind [`hidden_lines_scene`]: exact rays against the
/// placed scene's trimmed B-rep faces.
struct ExactOracle<'a, 'b> {
    bodies: &'a [HlrPlacedBody<'b>],
    spline_patches: Vec<Vec<Option<SplineRayPatches>>>,
    swept_domains: Vec<Vec<Option<SweptFaceDomain>>>,
}

impl VisibilityOracle for ExactOracle<'_, '_> {
    fn visibility(
        &self,
        body: usize,
        own_faces: &[FaceId],
        kind: HlrLineKind,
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
        let skin = params.tolerance.max(params.tolerances.linear);
        let mut origin = p + direction * skin;
        if kind == HlrLineKind::Outline
            && let Some(placed) = self.bodies.get(body)
            && let Some(&face) = own_faces.first()
            && let Ok(geometry) = placed.body.face(face)
            && let Ok((u, v)) = ocad_topoalgo::domain::surface_to_uv(&geometry.surface, p)
            && let Ok((du, dv)) = geometry.surface.derivatives(u, v)
        {
            let n = du.cross(&dv) * ocad_topoalgo::frame_sign(&geometry.surface);
            let norm = n.norm();
            if norm > 1.0e-30 {
                let outward = placed.body.face_outward_normal(face, n / norm);
                origin += outward * skin;
            }
        }
        let mut uncertain = false;
        for (bi, placed) in self.bodies.iter().enumerate() {
            let local_origin = placement_local_point(&placed.placement, origin);
            let local_direction = placement_local_dir(&placed.placement, direction);
            for fi in 0..placed.body.topo().len_faces() {
                let face = FaceId(fi as u32);
                stats.surface_tests += 1;
                let grid = self
                    .spline_patches
                    .get(bi)
                    .and_then(|grids| grids.get(fi))
                    .and_then(Option::as_ref);
                let swept = self
                    .swept_domains
                    .get(bi)
                    .and_then(|domains| domains.get(fi))
                    .and_then(Option::as_ref);
                let hits = match ray_face_hits_prepared(
                    placed.body,
                    face,
                    local_origin,
                    local_direction,
                    &params.tolerances,
                    swept,
                    grid,
                ) {
                    Ok(hits) => hits,
                    Err(ClassifyError::Unsupported | ClassifyError::Undecidable) => {
                        uncertain = true;
                        continue;
                    }
                    Err(ClassifyError::Missing) => return Err(HlrError::Missing),
                };
                let own = bi == body && own_faces.contains(&face);
                // Boundary hits count as occluding: a ray grazing a trimmed
                // face edge lies on the solid boundary (reference hiding
                // treats ON boundary as hidden in its fallback class).
                for hit in &hits.hits {
                    if hit.side == DomainSide::Outside || hit.distance <= 0.0 {
                        continue;
                    }
                    if own && hit.distance <= skin {
                        continue;
                    }
                    return Ok(HlrVisibility::Hidden);
                }
                if hits.grazing
                    && !hits.hits.is_empty()
                    && !(own && hits.hits.iter().all(|h| h.distance <= skin))
                {
                    uncertain = true;
                }
            }
        }
        Ok(if uncertain {
            HlrVisibility::Uncertain
        } else {
            HlrVisibility::Visible
        })
    }
}

/// A visibility source shared by the exact and tessellation-based paths.
pub(crate) trait VisibilityOracle {
    #[allow(clippy::too_many_arguments)]
    fn visibility(
        &self,
        body: usize,
        own_faces: &[FaceId],
        kind: HlrLineKind,
        p: Point3<f64>,
        view: &HlrView,
        params: &HlrParams,
        stats: &mut HlrStats,
    ) -> Result<HlrVisibility, HlrError>;
}

pub(crate) fn hidden_lines_with_oracle(
    bodies: &[&Body],
    oracle: &dyn VisibilityOracle,
    view: &HlrView,
    strokes: &[HlrStroke],
    params: &HlrParams,
    stats: &mut HlrStats,
) -> Result<Vec<HlrCurve>, HlrError> {
    validate_params(params)?;
    let edge_faces = bodies
        .iter()
        .map(|body| body_edge_faces(body))
        .collect::<Vec<_>>();
    let mut data = Vec::with_capacity(strokes.len());
    for stroke in strokes {
        bodies.get(stroke.body).ok_or(HlrError::InvalidBody)?;
        let own_faces = match stroke.source {
            HlrSource::Edge(edge) => edge_faces[stroke.body]
                .get(edge.0 as usize)
                .cloned()
                .unwrap_or_default(),
            HlrSource::Face(face) => vec![face],
        };
        if let Some(prepared) = prepare_stroke(stroke, own_faces, view, params) {
            data.push(prepared);
        }
    }
    stats.strokes = data.len();
    let cuts = crossings(&data, params, stats);
    let mut out = Vec::new();
    let mut emitted = 0usize;
    for (stroke, cuts) in data.iter().zip(cuts) {
        let mut pieces = Vec::new();
        let mut sorted = cuts;
        sorted.sort_by(f64::total_cmp);
        sorted.dedup_by(|a, b| (*a - *b).abs() <= cut_epsilon(stroke, params));
        for pair in sorted.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            if b - a <= cut_epsilon(stroke, params) {
                continue;
            }
            refine_visibility(
                stroke,
                a,
                b,
                0,
                oracle,
                view,
                params,
                stats,
                &mut emitted,
                &mut pieces,
            )?;
        }
        let mut runs: Vec<(f64, f64, HlrVisibility)> = Vec::new();
        for (a, b, visibility) in pieces {
            match runs.last_mut() {
                Some(last) if last.1 == a && last.2 == visibility => last.1 = b,
                _ => runs.push((a, b, visibility)),
            }
        }
        if stroke.closed && runs.len() >= 2 && runs[0].2 == runs[runs.len() - 1].2 {
            let first = runs.remove(0);
            let last = runs.pop().unwrap_or(first);
            let (mut points, mut screen) = stroke_points(stroke, last.0, last.1);
            let (first_points, first_screen) = stroke_points(stroke, first.0, first.1);
            let eps = cut_epsilon(stroke, params);
            let mut skip = 0;
            if let (Some(a), Some(b)) = (points.last(), first_points.first()) {
                let dx = a[0] - b[0];
                let dy = a[1] - b[1];
                let dz = a[2] - b[2];
                if (dx * dx + dy * dy + dz * dz).sqrt() <= eps {
                    skip = 1;
                }
            }
            points.extend_from_slice(&first_points[skip..]);
            screen.extend_from_slice(&first_screen[skip..]);
            out.push(HlrCurve {
                body: stroke.body,
                source: stroke.source,
                kind: stroke.kind,
                visibility: last.2,
                shape: projected_shape(stroke.projection, &screen),
                points,
                screen,
            });
        }
        for (a, b, visibility) in runs {
            let (points, screen) = stroke_points(stroke, a, b);
            out.push(HlrCurve {
                body: stroke.body,
                source: stroke.source,
                kind: stroke.kind,
                visibility,
                shape: projected_shape(stroke.projection, &screen),
                points,
                screen,
            });
        }
    }
    stats.pieces = emitted;
    stats.covered_removed = if params.coverage {
        cover_curves(&mut out, view, params)
    } else {
        0
    };
    stats.visible_pieces = out
        .iter()
        .filter(|curve| curve.visibility == HlrVisibility::Visible)
        .count();
    stats.hidden_pieces = out
        .iter()
        .filter(|curve| curve.visibility == HlrVisibility::Hidden)
        .count();
    stats.uncertain_pieces = out
        .iter()
        .filter(|curve| curve.visibility == HlrVisibility::Uncertain)
        .count();
    Ok(out)
}

struct CoverSegment {
    curve: usize,
    a: [f64; 2],
    b: [f64; 2],
    da: f64,
    db: f64,
}

fn kind_rank(kind: HlrLineKind) -> u8 {
    match kind {
        HlrLineKind::Outline => 0,
        HlrLineKind::Smooth | HlrLineKind::Sharp => 1,
    }
}

/// Removes curves hidden or covered by their visibility/depth/kind peers
/// (reference coverage pass):
/// - visible lines cover hidden/uncertain lines unless the covered line is a
///   hidden silhouette (kept under visible lines, as the reference post-pass
///   does);
/// - coincident lines of the same visibility keep the nearer one; equal depth
///   prefers outlines over edges, then the earlier curve.
fn cover_curves(curves: &mut Vec<HlrCurve>, view: &HlrView, params: &HlrParams) -> usize {
    if curves.len() < 2 {
        return 0;
    }
    let coverage = 2.0 * params.tolerance.max(1.0e-12) + params.tolerances.linear;
    let depth_epsilon = params.tolerances.linear.max(1.0e-12);
    let depths: Vec<Vec<f64>> = curves
        .iter()
        .map(|curve| {
            curve
                .points
                .iter()
                .map(|p| view.depth(Point3::new(p[0], p[1], p[2])))
                .collect()
        })
        .collect();
    let mut segments = Vec::new();
    for (index, curve) in curves.iter().enumerate() {
        if curve.visibility == HlrVisibility::Uncertain {
            continue;
        }
        if depths[index].len() != curve.screen.len() {
            continue;
        }
        for (k, pair) in curve.screen.windows(2).enumerate() {
            segments.push(CoverSegment {
                curve: index,
                a: pair[0],
                b: pair[1],
                da: depths[index][k],
                db: depths[index][k + 1],
            });
        }
    }
    if segments.is_empty() {
        return 0;
    }
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    for seg in &segments {
        for p in [seg.a, seg.b] {
            lo[0] = lo[0].min(p[0]);
            lo[1] = lo[1].min(p[1]);
            hi[0] = hi[0].max(p[0]);
            hi[1] = hi[1].max(p[1]);
        }
    }
    for k in 0..2 {
        if hi[k] <= lo[k] {
            hi[k] = lo[k] + 1.0e-12;
        }
    }
    let n = ((segments.len() as f64).sqrt().ceil() as usize).clamp(1, 256);
    let width = hi[0] - lo[0];
    let height = hi[1] - lo[1];
    let cell = (width.max(height) / n as f64).max(coverage.max(1.0e-12));
    let nx = ((width / cell).ceil() as usize).max(1);
    let ny = ((height / cell).ceil() as usize).max(1);
    let cell_of = |p: [f64; 2]| -> (usize, usize) {
        (
            (((p[0] - lo[0]) / cell).floor() as i64).clamp(0, nx as i64 - 1) as usize,
            (((p[1] - lo[1]) / cell).floor() as i64).clamp(0, ny as i64 - 1) as usize,
        )
    };
    let mut grid = vec![Vec::new(); nx * ny];
    for (index, seg) in segments.iter().enumerate() {
        let a = [seg.a[0].min(seg.b[0]), seg.a[1].min(seg.b[1])];
        let b = [seg.a[0].max(seg.b[0]), seg.a[1].max(seg.b[1])];
        let a = [a[0] - coverage, a[1] - coverage];
        let b = [b[0] + coverage, b[1] + coverage];
        let (i0, j0) = cell_of(a);
        let (i1, j1) = cell_of(b);
        for j in j0..=j1 {
            for i in i0..=i1 {
                grid[j * nx + i].push(index as u32);
            }
        }
    }
    let query = |p: [f64; 2],
                 own: usize,
                 own_visibility: HlrVisibility,
                 own_kind: HlrLineKind,
                 own_depth: f64|
     -> bool {
        if p[0] < lo[0] - coverage
            || p[0] > hi[0] + coverage
            || p[1] < lo[1] - coverage
            || p[1] > hi[1] + coverage
        {
            return false;
        }
        let (i, j) = cell_of(p);
        grid[j * nx + i].iter().any(|&index| {
            let seg = &segments[index as usize];
            if seg.curve == own {
                return false;
            }
            let other = &curves[seg.curve];
            let hides = match (own_visibility, other.visibility) {
                (HlrVisibility::Hidden | HlrVisibility::Uncertain, HlrVisibility::Visible) => {
                    own_kind != HlrLineKind::Outline
                }
                (HlrVisibility::Visible, HlrVisibility::Visible)
                | (HlrVisibility::Hidden, HlrVisibility::Hidden) => {
                    let (_distance, fraction) = point_segment(p, seg.a, seg.b);
                    let other_depth = seg.da + (seg.db - seg.da) * fraction;
                    if (other_depth - own_depth).abs() > depth_epsilon {
                        other_depth < own_depth
                    } else {
                        (kind_rank(other.kind), seg.curve) < (kind_rank(own_kind), own)
                    }
                }
                _ => false,
            };
            hides && point_segment_distance(p, seg.a, seg.b) <= coverage
        })
    };
    let mut covered = vec![false; curves.len()];
    for (index, curve) in curves.iter().enumerate() {
        if curve.screen.len() < 2 || depths[index].len() != curve.screen.len() {
            continue;
        }
        let mut all = true;
        for (segment_index, pair) in curve.screen.windows(2).enumerate() {
            let len = (pair[1][0] - pair[0][0]).hypot(pair[1][1] - pair[0][1]);
            let step = (coverage * 0.5).max(1.0e-12);
            let count = ((len / step).ceil() as usize).clamp(1, 4096);
            let d0 = depths[index][segment_index];
            let d1 = depths[index][segment_index + 1];
            for k in 0..=count {
                let f = k as f64 / count as f64;
                let q = [
                    pair[0][0] + (pair[1][0] - pair[0][0]) * f,
                    pair[0][1] + (pair[1][1] - pair[0][1]) * f,
                ];
                let depth = d0 + (d1 - d0) * f;
                if !query(q, index, curve.visibility, curve.kind, depth) {
                    all = false;
                    break;
                }
            }
            if !all {
                break;
            }
        }
        covered[index] = all;
    }
    let removed = covered.iter().filter(|&&is_covered| is_covered).count();
    let mut kept = Vec::with_capacity(curves.len());
    for (curve, is_covered) in curves.drain(..).zip(covered) {
        if !is_covered {
            kept.push(curve);
        }
    }
    *curves = kept;
    removed
}

fn point_segment(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> (f64, f64) {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 0.0 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let qx = a[0] + dx * t;
    let qy = a[1] + dy * t;
    ((p[0] - qx).hypot(p[1] - qy), t)
}

fn point_segment_distance(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    point_segment(p, a, b).0
}

pub(crate) fn validate_params(params: &HlrParams) -> Result<(), HlrError> {
    if !params.tolerance.is_finite() || params.tolerance <= 0.0 {
        return Err(HlrError::InvalidParameter("hidden-line tolerance"));
    }
    if !params.tolerances.linear.is_finite() || params.tolerances.linear < 0.0 {
        return Err(HlrError::InvalidParameter("hidden-line linear tolerance"));
    }
    if !params.tolerances.angular.is_finite() || params.tolerances.angular < 0.0 {
        return Err(HlrError::InvalidParameter("hidden-line angular tolerance"));
    }
    Ok(())
}

/// The faces incident to each edge of `body`, in topology face order.
fn body_edge_faces(body: &Body) -> Vec<Vec<FaceId>> {
    let edge_count = body.topo().len_edges();
    let face_count = body.topo().len_faces();
    let mut out = vec![Vec::new(); edge_count];
    for fi in 0..face_count {
        let face = FaceId(fi as u32);
        let loops = body
            .topo()
            .face_loops(face)
            .into_iter()
            .flatten()
            .chain(body.topo().face_internal_loops(face).into_iter().flatten());
        for lp in loops {
            for use_ in &lp.uses {
                if let Some(faces) = out.get_mut(use_.edge.0 as usize)
                    && !faces.contains(&face)
                {
                    faces.push(face);
                }
            }
        }
    }
    out
}

#[derive(Debug, Clone, Copy)]
enum ExactProjection {
    None,
    Line,
    Circle {
        center: [f64; 2],
        radius: f64,
    },
    Ellipse {
        center: [f64; 2],
        x_axis: [f64; 2],
        y_axis: [f64; 2],
    },
    ProjectiveConic {
        center: [f64; 3],
        x_axis: [f64; 3],
        y_axis: [f64; 3],
    },
}

#[derive(Debug, Clone, Copy)]
struct ExactConic {
    center: Point3<f64>,
    x_axis: Vector3<f64>,
    y_axis: Vector3<f64>,
    x_radius: f64,
    y_radius: f64,
    start_angle: f64,
    sweep_angle: f64,
}

impl ExactConic {
    fn point(&self, angle: f64) -> Point3<f64> {
        let (sin, cos) = (
            ocad_math::deterministic::sin(angle),
            ocad_math::deterministic::cos(angle),
        );
        self.center + (self.x_axis * (self.x_radius * cos) + self.y_axis * (self.y_radius * sin))
    }

    fn derivative(&self, angle: f64) -> Vector3<f64> {
        let (sin, cos) = (
            ocad_math::deterministic::sin(angle),
            ocad_math::deterministic::cos(angle),
        );
        self.x_axis * (-self.x_radius * sin) + self.y_axis * (self.y_radius * cos)
    }

    fn angle_of(&self, point: Point3<f64>) -> f64 {
        let d = point - self.center;
        let cx = d.dot(&self.x_axis) / self.x_radius;
        let sy = d.dot(&self.y_axis) / self.y_radius;
        ocad_math::deterministic::atan2(sy, cx)
    }
}

#[derive(Debug, Clone, Copy)]
enum ExactParam {
    Line {
        start: Point3<f64>,
        end: Point3<f64>,
    },
    Conic(ExactConic),
}

struct PreparedStroke {
    body: usize,
    source: HlrSource,
    kind: HlrLineKind,
    points: Vec<Point3<f64>>,
    screen: Vec<[f64; 2]>,
    cum: Vec<f64>,
    own_faces: Vec<FaceId>,
    closed: bool,
    projection: ExactProjection,
    exact: Option<ExactParam>,
    view: HlrView,
}

impl PreparedStroke {
    fn total(&self) -> f64 {
        self.cum.last().copied().unwrap_or(0.0)
    }

    fn at(&self, s: f64) -> (Point3<f64>, [f64; 2]) {
        let total = self.total();
        if let Some(exact) = self.exact
            && total > 0.0
        {
            let q = (s / total).clamp(0.0, 1.0);
            let world = match exact {
                ExactParam::Line { start, end, .. } => start + (end - start) * q,
                ExactParam::Conic(conic) => {
                    let theta = conic.start_angle + conic.sweep_angle * q;
                    conic.point(theta)
                }
            };
            if let Some(screen) = self.view.project(world) {
                return (world, screen);
            }
        }
        if total <= 0.0 || self.points.is_empty() {
            let p = self.points.first().copied().unwrap_or_else(Point3::origin);
            return (p, self.screen.first().copied().unwrap_or([0.0, 0.0]));
        }
        let s = s.clamp(0.0, total);
        let last = self.points.len() - 2;
        let k = match self.cum.binary_search_by(|probe| probe.total_cmp(&s)) {
            Ok(index) if index < self.points.len() - 1 => index,
            Ok(_) => last,
            Err(index) => index.saturating_sub(1).min(last),
        };
        let span = self.cum[k + 1] - self.cum[k];
        let f = if span > 0.0 {
            ((s - self.cum[k]) / span).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let p = self.points[k] + (self.points[k + 1] - self.points[k]) * f;
        let a = self.screen[k];
        let b = self.screen[k + 1];
        (p, [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f])
    }

    fn exact_point_deriv(&self, s: f64) -> Option<([f64; 2], [f64; 2])> {
        let exact = self.exact?;
        let total = self.total();
        if total <= 0.0 {
            return None;
        }
        let q = (s / total).clamp(0.0, 1.0);
        match exact {
            ExactParam::Line { start, end, .. } => {
                let delta = end - start;
                let world = start + delta * q;
                self.view.project_derivative(world, delta / total)
            }
            ExactParam::Conic(conic) => {
                let theta = conic.start_angle + conic.sweep_angle * q;
                let world = conic.point(theta);
                let d_theta = conic.sweep_angle / total;
                let tangent_world = conic.derivative(theta) * d_theta;
                self.view.project_derivative(world, tangent_world)
            }
        }
    }

    fn exact_screen_residual(&self, p: [f64; 2]) -> Option<f64> {
        let exact = self.exact?;
        match exact {
            ExactParam::Line { start, end } => {
                let s0 = self.view.project(start)?;
                let s1 = self.view.project(end)?;
                let r = [s1[0] - s0[0], s1[1] - s0[1]];
                let length = r[0].hypot(r[1]);
                if length <= 1.0e-15 {
                    return None;
                }
                let w = [p[0] - s0[0], p[1] - s0[1]];
                Some(cross2(w, r).abs() / length)
            }
            ExactParam::Conic(conic) => {
                if matches!(self.projection, ExactProjection::Line)
                    && let Some(line) = edge_on_projection_line(&conic, &self.view)
                {
                    let w = [p[0] - line.center[0], p[1] - line.center[1]];
                    return Some(cross2(w, line.dir).abs());
                }
                let (center, x_axis, y_axis) = conic_homogeneous(&conic, &self.view)?;
                let (norm, scale) = solve_conic_angle(center, x_axis, y_axis, p)?;
                Some((norm - 1.0).abs() * scale)
            }
        }
    }

    fn exact_parameters_at_screen(&self, p: [f64; 2]) -> Vec<f64> {
        let Some(exact) = self.exact else {
            return Vec::new();
        };
        let total = self.total();
        if total <= 0.0 {
            return Vec::new();
        }
        let q = match exact {
            ExactParam::Line { start, end } => {
                let Some(h0) = homogeneous_point(&self.view, start) else {
                    return Vec::new();
                };
                let Some(h1) = homogeneous_point(&self.view, end) else {
                    return Vec::new();
                };
                let d = [h1[0] - h0[0], h1[1] - h0[1], h1[2] - h0[2]];
                let denom_x = d[0] - p[0] * d[2];
                let denom_y = d[1] - p[1] * d[2];
                let (denom, num) = if denom_x.abs() >= denom_y.abs() {
                    (denom_x, p[0] * h0[2] - h0[0])
                } else {
                    (denom_y, p[1] * h0[2] - h0[1])
                };
                if denom.abs() <= 1.0e-18 {
                    return Vec::new();
                }
                num / denom
            }
            ExactParam::Conic(conic) => {
                let mut thetas = Vec::new();
                if matches!(self.projection, ExactProjection::Line)
                    && let Some(line) = edge_on_projection_line(&conic, &self.view)
                {
                    let target = (p[0] - line.center[0]) * line.dir[0]
                        + (p[1] - line.center[1]) * line.dir[1];
                    let amplitude = line.a.hypot(line.b);
                    if amplitude <= 1.0e-12 {
                        return Vec::new();
                    }
                    let ratio = target / amplitude;
                    if ratio.abs() > 1.0 + 1.0e-9 {
                        return Vec::new();
                    }
                    let phi = ocad_math::deterministic::atan2(line.b, line.a);
                    let alpha = ocad_math::deterministic::acos(ratio.clamp(-1.0, 1.0));
                    thetas.push(phi + alpha);
                    if alpha > 1.0e-12 && std::f64::consts::PI - alpha > 1.0e-12 {
                        thetas.push(phi - alpha);
                    }
                } else {
                    let Some((center, x_axis, y_axis)) = conic_homogeneous(&conic, &self.view)
                    else {
                        return Vec::new();
                    };
                    let Some((norm, scale)) = solve_conic_angle(center, x_axis, y_axis, p) else {
                        return Vec::new();
                    };
                    let _ = scale;
                    if (norm - 1.0).abs() > 1.0e-6 {
                        return Vec::new();
                    }
                    let Some((cos, sin)) = solve_conic_unit(center, x_axis, y_axis, p) else {
                        return Vec::new();
                    };
                    thetas.push(ocad_math::deterministic::atan2(sin, cos));
                }
                return conic_parameter_values(&conic, &thetas, total);
            }
        };
        if (-1.0e-6..=1.0 + 1.0e-6).contains(&q) {
            vec![q.clamp(0.0, 1.0) * total]
        } else {
            Vec::new()
        }
    }
}

struct EdgeOnLine {
    center: [f64; 2],
    dir: [f64; 2],
    a: f64,
    b: f64,
}

fn edge_on_projection_line(conic: &ExactConic, view: &HlrView) -> Option<EdgeOnLine> {
    if !view.is_parallel() {
        return None;
    }
    let center = view.project(conic.center)?;
    let u = view.project_vector(conic.x_axis * conic.x_radius);
    let v = view.project_vector(conic.y_axis * conic.y_radius);
    let lu = u[0].hypot(u[1]);
    let lv = v[0].hypot(v[1]);
    let dir = if lu >= lv {
        if lu <= 1.0e-15 {
            return None;
        }
        [u[0] / lu, u[1] / lu]
    } else {
        if lv <= 1.0e-15 {
            return None;
        }
        [v[0] / lv, v[1] / lv]
    };
    Some(EdgeOnLine {
        center,
        dir,
        a: u[0] * dir[0] + u[1] * dir[1],
        b: v[0] * dir[0] + v[1] * dir[1],
    })
}

fn conic_parameter_values(conic: &ExactConic, thetas: &[f64], total: f64) -> Vec<f64> {
    let sweep = conic.sweep_angle;
    if sweep.abs() <= 1.0e-12 {
        return Vec::new();
    }
    let period = std::f64::consts::TAU / sweep.abs();
    let mut out = Vec::new();
    for &theta in thetas {
        let base = (theta - conic.start_angle) / sweep;
        for k in -2..=2 {
            let candidate = base + k as f64 * period * sweep.signum();
            if (-1.0e-6..=1.0 + 1.0e-6).contains(&candidate) {
                let s = candidate.clamp(0.0, 1.0) * total;
                if out
                    .iter()
                    .all(|&existing: &f64| (existing - s).abs() > 1.0e-12 * total.max(1.0))
                {
                    out.push(s);
                }
            }
        }
    }
    out
}

fn homogeneous_point(view: &HlrView, p: Point3<f64>) -> Option<[f64; 3]> {
    if let Some(eye) = view.eye {
        let w = p - eye;
        let depth = w.dot(&view.forward);
        if depth <= 0.0 {
            return None;
        }
        Some([
            w.dot(&view.right) * view.scale,
            w.dot(&view.up) * view.scale,
            depth,
        ])
    } else {
        let q = view.project(p)?;
        Some([q[0], q[1], 1.0])
    }
}

fn homogeneous_vector(view: &HlrView, v: Vector3<f64>) -> [f64; 3] {
    if view.eye.is_some() {
        [
            v.dot(&view.right) * view.scale,
            v.dot(&view.up) * view.scale,
            v.dot(&view.forward),
        ]
    } else {
        let q = view.project_vector(v);
        [q[0], q[1], 0.0]
    }
}

fn conic_homogeneous(conic: &ExactConic, view: &HlrView) -> Option<([f64; 3], [f64; 3], [f64; 3])> {
    let center = homogeneous_point(view, conic.center)?;
    let x_axis = homogeneous_vector(view, conic.x_axis * conic.x_radius);
    let y_axis = homogeneous_vector(view, conic.y_axis * conic.y_radius);
    Some((center, x_axis, y_axis))
}

fn solve_conic_unit(
    center: [f64; 3],
    x_axis: [f64; 3],
    y_axis: [f64; 3],
    p: [f64; 2],
) -> Option<(f64, f64)> {
    let a1 = x_axis[0] - p[0] * x_axis[2];
    let b1 = y_axis[0] - p[0] * y_axis[2];
    let r1 = p[0] * center[2] - center[0];
    let a2 = x_axis[1] - p[1] * x_axis[2];
    let b2 = y_axis[1] - p[1] * y_axis[2];
    let r2 = p[1] * center[2] - center[1];
    let det = a1 * b2 - a2 * b1;
    let scale = a1.abs().max(b1.abs()).max(a2.abs()).max(b2.abs());
    if det.abs() <= 1.0e-12 * scale * scale {
        return None;
    }
    Some(((r1 * b2 - r2 * b1) / det, (a1 * r2 - a2 * r1) / det))
}

fn solve_conic_angle(
    center: [f64; 3],
    x_axis: [f64; 3],
    y_axis: [f64; 3],
    p: [f64; 2],
) -> Option<(f64, f64)> {
    let (cos, sin) = solve_conic_unit(center, x_axis, y_axis, p)?;
    let radius = (x_axis[0].hypot(x_axis[1]) + y_axis[0].hypot(y_axis[1])).max(1.0e-12);
    Some((cos.hypot(sin), radius))
}

fn prepare_stroke(
    stroke: &HlrStroke,
    own_faces: Vec<FaceId>,
    view: &HlrView,
    params: &HlrParams,
) -> Option<PreparedStroke> {
    if stroke.points.is_empty() {
        return None;
    }
    let near = params.tolerance.max(params.tolerances.linear);
    let mut points = stroke.points.clone();
    if stroke.closed && points.len() >= 2 {
        let first = points[0];
        let last = *points.last()?;
        if (first - last).norm() > near {
            points.push(first);
        }
    }
    if points.len() < 2 {
        return None;
    }
    let screen = points
        .iter()
        .map(|p| view.project(*p))
        .collect::<Option<Vec<_>>>()?;
    let mut cum = Vec::with_capacity(screen.len());
    cum.push(0.0);
    let mut total = 0.0;
    for w in screen.windows(2) {
        total += (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
        cum.push(total);
    }
    if total <= params.tolerances.linear {
        return None;
    }
    let projection = project_exact(stroke.exact.as_ref(), view, params);
    let exact = build_exact_param(
        stroke.exact.as_ref(),
        &points,
        view,
        params,
        &mut cum,
        &mut total,
    );
    Some(PreparedStroke {
        body: stroke.body,
        source: stroke.source,
        kind: stroke.kind,
        points,
        screen,
        cum,
        own_faces,
        closed: stroke.closed,
        projection,
        exact,
        view: *view,
    })
}

fn build_exact_param(
    exact: Option<&HlrExactCurve>,
    points: &[Point3<f64>],
    view: &HlrView,
    params: &HlrParams,
    cum: &mut Vec<f64>,
    total: &mut f64,
) -> Option<ExactParam> {
    match exact {
        Some(HlrExactCurve::Line { start, end }) => {
            let start = *start;
            let end = *end;
            let delta = end - start;
            let len2 = delta.norm_squared();
            if len2 <= params.tolerances.linear * params.tolerances.linear {
                return None;
            }
            let screen_start = view.project(start)?;
            let screen_end = view.project(end)?;
            let screen_total =
                (screen_end[0] - screen_start[0]).hypot(screen_end[1] - screen_start[1]);
            if screen_total <= params.tolerances.linear {
                return None;
            }
            let mut values = Vec::with_capacity(points.len());
            let mut previous = f64::NEG_INFINITY;
            for point in points {
                let q = ((point - start).dot(&delta) / len2).clamp(0.0, 1.0);
                if q + 1.0e-9 < previous {
                    return None;
                }
                previous = q;
                values.push(q * screen_total);
            }
            if values
                .first()
                .is_none_or(|v| v.abs() > 1.0e-6 * screen_total)
                || values
                    .last()
                    .is_none_or(|v| (v - screen_total).abs() > 1.0e-6 * screen_total)
            {
                return None;
            }
            *cum = values;
            *total = screen_total;
            Some(ExactParam::Line { start, end })
        }
        Some(HlrExactCurve::Circle {
            center,
            x_axis,
            y_axis,
            radius,
            start_angle,
            sweep_angle,
        }) => build_conic_param(
            ExactConic {
                center: *center,
                x_axis: *x_axis,
                y_axis: *y_axis,
                x_radius: *radius,
                y_radius: *radius,
                start_angle: *start_angle,
                sweep_angle: *sweep_angle,
            },
            points,
            params,
            cum,
            total,
        ),
        Some(HlrExactCurve::Ellipse {
            center,
            x_axis,
            y_axis,
            x_radius,
            y_radius,
            start_angle,
            sweep_angle,
        }) => build_conic_param(
            ExactConic {
                center: *center,
                x_axis: *x_axis,
                y_axis: *y_axis,
                x_radius: *x_radius,
                y_radius: *y_radius,
                start_angle: *start_angle,
                sweep_angle: *sweep_angle,
            },
            points,
            params,
            cum,
            total,
        ),
        None => None,
    }
}

fn build_conic_param(
    conic: ExactConic,
    points: &[Point3<f64>],
    params: &HlrParams,
    cum: &mut Vec<f64>,
    total: &mut f64,
) -> Option<ExactParam> {
    let sweep = conic.sweep_angle;
    if !conic.x_radius.is_finite()
        || !conic.y_radius.is_finite()
        || conic.x_radius <= 0.0
        || conic.y_radius <= 0.0
        || sweep.abs() <= params.tolerances.angular
        || conic.x_axis.cross(&conic.y_axis).norm() <= f64::EPSILON
    {
        return None;
    }
    let taut = std::f64::consts::TAU;
    let first_angle = conic.angle_of(points[0]);
    let mut start_delta = (first_angle - conic.start_angle).rem_euclid(taut);
    if taut - start_delta < start_delta {
        start_delta = taut - start_delta;
    }
    if start_delta > 1.0e-6 {
        return None;
    }
    let sign = sweep.signum();
    let (a, b) = (conic.x_radius, conic.y_radius);
    let perimeter = std::f64::consts::PI * (3.0 * (a + b) - ((3.0 * a + b) * (a + 3.0 * b)).sqrt());
    let arc_total = perimeter * sweep.abs() / taut;
    if arc_total <= params.tolerances.linear {
        return None;
    }
    let mut values = Vec::with_capacity(points.len());
    values.push(0.0);
    let mut previous_point = points[0];
    let mut previous_angle = first_angle;
    let mut accumulated = 0.0;
    let mut previous_q = 0.0;
    for point in &points[1..] {
        let step = (*point - previous_point).norm();
        if step <= 1.0e-15 {
            values.push(previous_q * arc_total);
            continue;
        }
        let angle = conic.angle_of(*point);
        let mut delta = angle - previous_angle;
        if sign > 0.0 {
            while delta <= 0.0 {
                delta += taut;
            }
        } else {
            while delta >= 0.0 {
                delta -= taut;
            }
        }
        accumulated += delta;
        let q = (accumulated / sweep.abs()).clamp(0.0, 1.0);
        if q + 1.0e-9 < previous_q {
            return None;
        }
        previous_q = q;
        values.push(q * arc_total);
        previous_point = *point;
        previous_angle = angle;
    }
    if (accumulated - sweep.abs()).abs() > 1.0e-6 * sweep.abs().max(1.0) {
        return None;
    }
    *cum = values;
    *total = arc_total;
    Some(ExactParam::Conic(conic))
}

fn project_exact(
    exact: Option<&HlrExactCurve>,
    view: &HlrView,
    params: &HlrParams,
) -> ExactProjection {
    match exact {
        Some(HlrExactCurve::Line { .. }) => ExactProjection::Line,
        Some(HlrExactCurve::Circle {
            center,
            x_axis,
            y_axis,
            radius,
            ..
        }) => project_conic(*center, *x_axis, *y_axis, *radius, *radius, view, params),
        Some(HlrExactCurve::Ellipse {
            center,
            x_axis,
            y_axis,
            x_radius,
            y_radius,
            ..
        }) => project_conic(
            *center, *x_axis, *y_axis, *x_radius, *y_radius, view, params,
        ),
        None => ExactProjection::None,
    }
}

#[allow(clippy::too_many_arguments)]
fn project_conic(
    center: Point3<f64>,
    x_axis: Vector3<f64>,
    y_axis: Vector3<f64>,
    x_radius: f64,
    y_radius: f64,
    view: &HlrView,
    params: &HlrParams,
) -> ExactProjection {
    if !x_radius.is_finite()
        || !y_radius.is_finite()
        || x_radius <= 0.0
        || y_radius <= 0.0
        || x_axis.cross(&y_axis).norm() <= f64::EPSILON
    {
        return ExactProjection::None;
    }
    if !view.is_parallel() {
        return project_conic_perspective(center, x_axis, y_axis, x_radius, y_radius, view, params);
    }
    let Some(center) = view.project(center) else {
        return ExactProjection::None;
    };
    let u = view.project_vector(x_axis * x_radius);
    let v = view.project_vector(y_axis * y_radius);
    let lu = u[0].hypot(u[1]);
    let lv = v[0].hypot(v[1]);
    let linear = params.tolerances.linear.max(1.0e-12);
    if lu <= linear && lv <= linear {
        return ExactProjection::None;
    }
    if lu <= linear || lv <= linear {
        return ExactProjection::Line;
    }
    let scale = lu * lv;
    let cross = (u[0] * v[1] - u[1] * v[0]).abs();
    let dot = (u[0] * v[0] + u[1] * v[1]).abs();
    let epsilon = params.tolerances.angular.max(1.0e-9);
    if cross <= epsilon * scale {
        ExactProjection::Line
    } else if dot <= epsilon * scale && (lu - lv).abs() <= epsilon * lu.max(lv) {
        ExactProjection::Circle {
            center,
            radius: 0.5 * (lu + lv),
        }
    } else {
        ExactProjection::Ellipse {
            center,
            x_axis: u,
            y_axis: v,
        }
    }
}

fn project_conic_perspective(
    center: Point3<f64>,
    x_axis: Vector3<f64>,
    y_axis: Vector3<f64>,
    x_radius: f64,
    y_radius: f64,
    view: &HlrView,
    params: &HlrParams,
) -> ExactProjection {
    let Some(eye) = view.eye() else {
        return ExactProjection::None;
    };
    let normal = x_axis.cross(&y_axis);
    let normal_len = normal.norm();
    if normal_len <= f64::EPSILON {
        return ExactProjection::None;
    }
    let offset = (eye - center).dot(&normal) / normal_len;
    let scale = x_radius.max(y_radius).max((eye - center).norm());
    if offset.abs() <= params.tolerances.angular.max(1.0e-9) * scale {
        return ExactProjection::Line;
    }
    let homogeneous_point = |p: Point3<f64>| -> [f64; 3] {
        let w = p - eye;
        [
            w.dot(&view.right) * view.scale,
            w.dot(&view.up) * view.scale,
            w.dot(&view.forward),
        ]
    };
    let homogeneous_vector = |v: Vector3<f64>| -> [f64; 3] {
        [
            v.dot(&view.right) * view.scale,
            v.dot(&view.up) * view.scale,
            v.dot(&view.forward),
        ]
    };
    ExactProjection::ProjectiveConic {
        center: homogeneous_point(center),
        x_axis: homogeneous_vector(x_axis * x_radius),
        y_axis: homogeneous_vector(y_axis * y_radius),
    }
}

fn line_extent(screen: &[[f64; 2]]) -> ([f64; 2], [f64; 2]) {
    let first = screen[0];
    let last = screen[screen.len() - 1];
    let mut dir = [last[0] - first[0], last[1] - first[1]];
    let mut len = dir[0].hypot(dir[1]);
    if len <= 1.0e-15 {
        let mut best_len = 0.0;
        for &point in screen {
            let d = [point[0] - first[0], point[1] - first[1]];
            let distance = d[0].hypot(d[1]);
            if distance > best_len {
                best_len = distance;
                dir = d;
            }
        }
        len = best_len;
    }
    if len <= 1.0e-15 {
        return (first, last);
    }
    let unit = [dir[0] / len, dir[1] / len];
    let along = |p: [f64; 2]| (p[0] - first[0]) * unit[0] + (p[1] - first[1]) * unit[1];
    let mut min_point = first;
    let mut max_point = first;
    let mut min = f64::INFINITY;
    let mut max = f64::NEG_INFINITY;
    for &point in screen {
        let s = along(point);
        if s < min {
            min = s;
            min_point = point;
        }
        if s > max {
            max = s;
            max_point = point;
        }
    }
    if along(last) < along(first) {
        (max_point, min_point)
    } else {
        (min_point, max_point)
    }
}

fn unwrap_sweep(angles: &[f64]) -> (f64, f64) {
    let start_angle = angles[0];
    let mut previous = start_angle;
    let mut sweep_angle = 0.0;
    for &angle in &angles[1..] {
        let mut delta = angle - previous;
        while delta > std::f64::consts::PI {
            delta -= std::f64::consts::TAU;
        }
        while delta < -std::f64::consts::PI {
            delta += std::f64::consts::TAU;
        }
        sweep_angle += delta;
        previous = angle;
    }
    (start_angle, sweep_angle)
}

fn projected_shape(projection: ExactProjection, screen: &[[f64; 2]]) -> HlrCurveShape {
    if screen.len() < 2 {
        return HlrCurveShape::Polyline;
    }
    match projection {
        ExactProjection::None => HlrCurveShape::Polyline,
        ExactProjection::Line => {
            let (start, end) = line_extent(screen);
            HlrCurveShape::Line { start, end }
        }
        ExactProjection::Circle { center, radius } => {
            let angles: Vec<f64> = screen
                .iter()
                .map(|point| {
                    ocad_math::deterministic::atan2(point[1] - center[1], point[0] - center[0])
                })
                .collect();
            let (start_angle, sweep_angle) = unwrap_sweep(&angles);
            let full = (sweep_angle.abs() - std::f64::consts::TAU).abs() <= 1.0e-3;
            HlrCurveShape::Arc {
                center,
                radius,
                start_angle,
                sweep_angle,
                full,
            }
        }
        ExactProjection::Ellipse {
            center,
            x_axis,
            y_axis,
        } => {
            let det = x_axis[0] * y_axis[1] - x_axis[1] * y_axis[0];
            let scale = x_axis[0].hypot(x_axis[1]) * y_axis[0].hypot(y_axis[1]);
            if det.abs() <= 1.0e-12 * scale {
                return HlrCurveShape::Polyline;
            }
            let angles: Vec<f64> = screen
                .iter()
                .map(|point| {
                    let d = [point[0] - center[0], point[1] - center[1]];
                    let a = (d[0] * y_axis[1] - d[1] * y_axis[0]) / det;
                    let b = (x_axis[0] * d[1] - x_axis[1] * d[0]) / det;
                    ocad_math::deterministic::atan2(b, a)
                })
                .collect();
            let (start_angle, sweep_angle) = unwrap_sweep(&angles);
            let full = (sweep_angle.abs() - std::f64::consts::TAU).abs() <= 1.0e-3;
            HlrCurveShape::Ellipse {
                center,
                x_axis,
                y_axis,
                start_angle,
                sweep_angle,
                full,
            }
        }
        ExactProjection::ProjectiveConic {
            center,
            x_axis,
            y_axis,
        } => {
            let mut angles = Vec::with_capacity(screen.len());
            for point in screen {
                let a1 = x_axis[0] - point[0] * x_axis[2];
                let b1 = y_axis[0] - point[0] * y_axis[2];
                let r1 = point[0] * center[2] - center[0];
                let a2 = x_axis[1] - point[1] * x_axis[2];
                let b2 = y_axis[1] - point[1] * y_axis[2];
                let r2 = point[1] * center[2] - center[1];
                let det = a1 * b2 - a2 * b1;
                let scale = a1.abs().max(b1.abs()).max(a2.abs()).max(b2.abs());
                if det.abs() <= 1.0e-12 * scale * scale {
                    return HlrCurveShape::Polyline;
                }
                let cos = (r1 * b2 - r2 * b1) / det;
                let sin = (a1 * r2 - a2 * r1) / det;
                angles.push(ocad_math::deterministic::atan2(sin, cos));
            }
            let (start_angle, sweep_angle) = unwrap_sweep(&angles);
            let full = (sweep_angle.abs() - std::f64::consts::TAU).abs() <= 1.0e-3;
            HlrCurveShape::ProjectiveConic {
                center,
                x_axis,
                y_axis,
                start_angle,
                sweep_angle,
                full,
            }
        }
    }
}

fn cut_epsilon(stroke: &PreparedStroke, params: &HlrParams) -> f64 {
    1.0e-12 * stroke.total().max(1.0) + params.tolerances.linear
}

struct Segment {
    stroke: usize,
    index: usize,
    a: [f64; 2],
    b: [f64; 2],
}

fn crossings(
    strokes: &[PreparedStroke],
    params: &HlrParams,
    stats: &mut HlrStats,
) -> Vec<Vec<f64>> {
    let mut cuts: Vec<Vec<f64>> = strokes
        .iter()
        .map(|stroke| vec![0.0, stroke.total()])
        .collect();
    let mut segments = Vec::new();
    for (si, stroke) in strokes.iter().enumerate() {
        for k in 0..stroke.points.len().saturating_sub(1) {
            let a = stroke.screen[k];
            let b = stroke.screen[k + 1];
            let len = (b[0] - a[0]).hypot(b[1] - a[1]);
            if len > params.tolerances.linear {
                segments.push(Segment {
                    stroke: si,
                    index: k,
                    a,
                    b,
                });
            }
        }
    }
    if segments.len() < 2 {
        return cuts;
    }
    let coverage = 2.0 * params.tolerance.max(1.0e-12) + params.tolerances.linear;
    let bounds: Vec<([f64; 2], [f64; 2])> = strokes
        .iter()
        .map(|stroke| {
            let mut lo = [f64::INFINITY; 2];
            let mut hi = [f64::NEG_INFINITY; 2];
            for p in &stroke.screen {
                lo[0] = lo[0].min(p[0]);
                lo[1] = lo[1].min(p[1]);
                hi[0] = hi[0].max(p[0]);
                hi[1] = hi[1].max(p[1]);
            }
            (lo, hi)
        })
        .collect();
    let mut order: Vec<usize> = (0..strokes.len())
        .filter(|&index| strokes[index].exact.is_some())
        .collect();
    order.sort_by(|&a, &b| {
        bounds[a].0[0]
            .total_cmp(&bounds[b].0[0])
            .then_with(|| a.cmp(&b))
    });
    let mut coincident: BTreeSet<(usize, usize)> = BTreeSet::new();
    for i in 0..order.len() {
        let a = order[i];
        let max_x = bounds[a].1[0] + coverage;
        for &b in &order[i + 1..] {
            if bounds[b].0[0] > max_x {
                break;
            }
            if bounds[b].0[1] > bounds[a].1[1] + coverage
                || bounds[b].1[1] < bounds[a].0[1] - coverage
            {
                continue;
            }
            if !strokes_coincide(&strokes[a], &strokes[b], coverage) {
                continue;
            }
            let pair = (a.min(b), a.max(b));
            coincident.insert(pair);
            add_coincident_cuts(strokes, a, b, &mut cuts, coverage, params);
        }
    }
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    for seg in &segments {
        for p in [seg.a, seg.b] {
            lo[0] = lo[0].min(p[0]);
            lo[1] = lo[1].min(p[1]);
            hi[0] = hi[0].max(p[0]);
            hi[1] = hi[1].max(p[1]);
        }
    }
    let n = ((segments.len() as f64).sqrt().ceil() as usize).clamp(1, 256);
    let width = (hi[0] - lo[0]).max(params.tolerances.linear.max(1.0e-12));
    let height = (hi[1] - lo[1]).max(params.tolerances.linear.max(1.0e-12));
    let cell = (width.max(height) / n as f64).max(1.0e-12);
    let nx = ((width / cell).ceil() as usize).max(1);
    let ny = ((height / cell).ceil() as usize).max(1);
    let cell_of = |p: [f64; 2]| -> (i64, i64) {
        (
            (((p[0] - lo[0]) / cell).floor() as i64).clamp(0, nx as i64 - 1),
            (((p[1] - lo[1]) / cell).floor() as i64).clamp(0, ny as i64 - 1),
        )
    };
    let mut grid: BTreeMap<(i64, i64), Vec<usize>> = BTreeMap::new();
    for (index, seg) in segments.iter().enumerate() {
        let (i0, j0) = cell_of([seg.a[0].min(seg.b[0]), seg.a[1].min(seg.b[1])]);
        let (i1, j1) = cell_of([seg.a[0].max(seg.b[0]), seg.a[1].max(seg.b[1])]);
        for i in i0..=i1 {
            for j in j0..=j1 {
                grid.entry((i, j)).or_default().push(index);
            }
        }
    }
    let mut seen = BTreeSet::new();
    for cell_segments in grid.values() {
        for x in 0..cell_segments.len() {
            for y in x + 1..cell_segments.len() {
                let a = cell_segments[x];
                let b = cell_segments[y];
                let key = if a < b { (a, b) } else { (b, a) };
                if !seen.insert(key) {
                    continue;
                }
                let (sa, sb) = (&segments[a], &segments[b]);
                if sa.stroke == sb.stroke {
                    continue;
                }
                let pair = if sa.stroke < sb.stroke {
                    (sa.stroke, sb.stroke)
                } else {
                    (sb.stroke, sa.stroke)
                };
                if coincident.contains(&pair) {
                    continue;
                }
                let (fa, fb) = intersect_segments(sa.a, sa.b, sb.a, sb.b, params);
                if !fa.is_empty() || !fb.is_empty() {
                    stats.crossings += 1;
                }
                if fa.len() == 1 && fb.len() == 1 {
                    let stroke_a = &strokes[sa.stroke];
                    let stroke_b = &strokes[sb.stroke];
                    let range_a = (stroke_a.cum[sa.index], stroke_a.cum[sa.index + 1]);
                    let range_b = (stroke_b.cum[sb.index], stroke_b.cum[sb.index + 1]);
                    let ta = range_a.0 + fa[0] * (range_a.1 - range_a.0);
                    let tb = range_b.0 + fb[0] * (range_b.1 - range_b.0);
                    if let Some((ta, tb)) = refine_crossing(
                        strokes, sa.stroke, ta, range_a, sb.stroke, tb, range_b, params,
                    ) {
                        cuts[sa.stroke].push(ta);
                        cuts[sb.stroke].push(tb);
                        continue;
                    }
                }
                for f in fa {
                    let span =
                        strokes[sa.stroke].cum[sa.index + 1] - strokes[sa.stroke].cum[sa.index];
                    let s = strokes[sa.stroke].cum[sa.index] + f * span;
                    cuts[sa.stroke].push(s);
                }
                for f in fb {
                    let span =
                        strokes[sb.stroke].cum[sb.index + 1] - strokes[sb.stroke].cum[sb.index];
                    let s = strokes[sb.stroke].cum[sb.index] + f * span;
                    cuts[sb.stroke].push(s);
                }
            }
        }
    }
    cuts
}

#[allow(clippy::too_many_arguments)]
fn refine_crossing(
    strokes: &[PreparedStroke],
    stroke_a: usize,
    mut ta: f64,
    range_a: (f64, f64),
    stroke_b: usize,
    mut tb: f64,
    range_b: (f64, f64),
    params: &HlrParams,
) -> Option<(f64, f64)> {
    let tolerance = params.tolerances.linear.max(1.0e-12);
    for _ in 0..10 {
        let (pa, da) = strokes[stroke_a].exact_point_deriv(ta)?;
        let (pb, db) = strokes[stroke_b].exact_point_deriv(tb)?;
        let fx = pa[0] - pb[0];
        let fy = pa[1] - pb[1];
        if fx.hypot(fy) <= tolerance {
            return Some((ta, tb));
        }
        let a0 = da[0];
        let a1 = da[1];
        let b0 = -db[0];
        let b1 = -db[1];
        let det = a0 * b1 - b0 * a1;
        let scale = a0.abs().max(a1.abs()).max(b0.abs()).max(b1.abs());
        if scale <= 1.0e-18 || det.abs() <= 1.0e-12 * scale * scale {
            return None;
        }
        let dta = (-fx * b1 + b0 * fy) / det;
        let dtb = (-a0 * fy + fx * a1) / det;
        ta += dta;
        tb += dtb;
        if !(range_a.0..=range_a.1).contains(&ta) || !(range_b.0..=range_b.1).contains(&tb) {
            return None;
        }
    }
    let (pa, _) = strokes[stroke_a].exact_point_deriv(ta)?;
    let (pb, _) = strokes[stroke_b].exact_point_deriv(tb)?;
    ((pa[0] - pb[0]).hypot(pa[1] - pb[1]) <= tolerance).then_some((ta, tb))
}

fn strokes_coincide(a: &PreparedStroke, b: &PreparedStroke, tolerance: f64) -> bool {
    if a.exact.is_none() || b.exact.is_none() {
        return false;
    }
    let total_a = a.total();
    let total_b = b.total();
    if total_a <= 0.0 || total_b <= 0.0 {
        return false;
    }
    for fraction in [0.0, 0.25, 0.5, 0.75, 1.0] {
        let (_, pa) = a.at(total_a * fraction);
        let (_, pb) = b.at(total_b * fraction);
        if b.exact_screen_residual(pa)
            .is_none_or(|residual| residual > tolerance)
            || a.exact_screen_residual(pb)
                .is_none_or(|residual| residual > tolerance)
        {
            return false;
        }
    }
    true
}

fn add_coincident_cuts(
    strokes: &[PreparedStroke],
    a: usize,
    b: usize,
    cuts: &mut [Vec<f64>],
    coverage: f64,
    params: &HlrParams,
) {
    let endpoints_b = [0.0, strokes[b].total()];
    let endpoints_a = [0.0, strokes[a].total()];
    let eps_a = cut_epsilon(&strokes[a], params);
    let eps_b = cut_epsilon(&strokes[b], params);
    for s in endpoints_b {
        let (_, point) = strokes[b].at(s);
        if strokes[a]
            .exact_screen_residual(point)
            .is_some_and(|residual| residual <= coverage)
        {
            for cut in strokes[a].exact_parameters_at_screen(point) {
                if cut > eps_a && cut < strokes[a].total() - eps_a {
                    cuts[a].push(cut);
                }
            }
        }
    }
    for s in endpoints_a {
        let (_, point) = strokes[a].at(s);
        if strokes[b]
            .exact_screen_residual(point)
            .is_some_and(|residual| residual <= coverage)
        {
            for cut in strokes[b].exact_parameters_at_screen(point) {
                if cut > eps_b && cut < strokes[b].total() - eps_b {
                    cuts[b].push(cut);
                }
            }
        }
    }
}

fn intersect_segments(
    a0: [f64; 2],
    a1: [f64; 2],
    b0: [f64; 2],
    b1: [f64; 2],
    params: &HlrParams,
) -> (Vec<f64>, Vec<f64>) {
    let r = [a1[0] - a0[0], a1[1] - a0[1]];
    let s = [b1[0] - b0[0], b1[1] - b0[1]];
    let rl = r[0].hypot(r[1]);
    let sl = s[0].hypot(s[1]);
    if rl <= params.tolerances.linear || sl <= params.tolerances.linear {
        return (Vec::new(), Vec::new());
    }
    let den = cross2(r, s);
    let w = [b0[0] - a0[0], b0[1] - a0[1]];
    let endpoint = params.tolerances.linear.max(1.0e-12);
    let eps_fa = endpoint / rl;
    let eps_fb = endpoint / sl;
    if den.abs() > 1.0e-12 * rl * sl {
        let fa = cross2(w, s) / den;
        let fb = cross2(w, r) / den;
        if (-eps_fa..=1.0 + eps_fa).contains(&fa) && (-eps_fb..=1.0 + eps_fb).contains(&fb) {
            let mut ca = Vec::new();
            let mut cb = Vec::new();
            if fa > eps_fa && fa < 1.0 - eps_fa {
                ca.push(fa);
            }
            if fb > eps_fb && fb < 1.0 - eps_fb {
                cb.push(fb);
            }
            return (ca, cb);
        }
        return (Vec::new(), Vec::new());
    }
    let tol = params.tolerance.max(params.tolerances.linear);
    if cross2(r, w).abs() / rl > tol {
        return (Vec::new(), Vec::new());
    }
    let mut ca = Vec::new();
    let mut cb = Vec::new();
    for p in [b0, b1] {
        let f = ((p[0] - a0[0]) * r[0] + (p[1] - a0[1]) * r[1]) / (rl * rl);
        if f > eps_fa && f < 1.0 - eps_fa {
            ca.push(f);
        }
    }
    for p in [a0, a1] {
        let f = ((p[0] - b0[0]) * s[0] + (p[1] - b0[1]) * s[1]) / (sl * sl);
        if f > eps_fb && f < 1.0 - eps_fb {
            cb.push(f);
        }
    }
    (ca, cb)
}

fn cross2(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

fn visibility_at(
    stroke: &PreparedStroke,
    s: f64,
    oracle: &dyn VisibilityOracle,
    view: &HlrView,
    params: &HlrParams,
    stats: &mut HlrStats,
) -> Result<HlrVisibility, HlrError> {
    let (p, _) = stroke.at(s);
    oracle.visibility(
        stroke.body,
        &stroke.own_faces,
        stroke.kind,
        p,
        view,
        params,
        stats,
    )
}

#[allow(clippy::too_many_arguments)]
fn refine_visibility(
    stroke: &PreparedStroke,
    a: f64,
    b: f64,
    depth: usize,
    oracle: &dyn VisibilityOracle,
    view: &HlrView,
    params: &HlrParams,
    stats: &mut HlrStats,
    emitted: &mut usize,
    out: &mut Vec<(f64, f64, HlrVisibility)>,
) -> Result<(), HlrError> {
    let epsilon = cut_epsilon(stroke, params);
    if b - a <= epsilon {
        return Ok(());
    }
    let span = b - a;
    let samples = [0.125, 0.25, 0.375, 0.5, 0.625, 0.75, 0.875];
    let mut first = None;
    let mut uniform = true;
    for f in samples {
        let visibility = visibility_at(stroke, a + span * f, oracle, view, params, stats)?;
        match first {
            Some(v) if v != visibility => uniform = false,
            None => first = Some(visibility),
            _ => {}
        }
    }
    if uniform || depth >= 10 || span <= epsilon * 8.0 {
        *emitted += 1;
        if *emitted > params.max_pieces {
            return Err(HlrError::Budget("pieces"));
        }
        out.push((a, b, first.unwrap_or(HlrVisibility::Uncertain)));
        return Ok(());
    }
    let mid = 0.5 * (a + b);
    refine_visibility(
        stroke,
        a,
        mid,
        depth + 1,
        oracle,
        view,
        params,
        stats,
        emitted,
        out,
    )?;
    refine_visibility(
        stroke,
        mid,
        b,
        depth + 1,
        oracle,
        view,
        params,
        stats,
        emitted,
        out,
    )
}

fn stroke_points(stroke: &PreparedStroke, a: f64, b: f64) -> (Vec<[f64; 3]>, Vec<[f64; 2]>) {
    let mut params = vec![a];
    for &s in &stroke.cum {
        if s > a && s < b {
            params.push(s);
        }
    }
    params.push(b);
    params.sort_by(f64::total_cmp);
    params.dedup_by(|x, y| (*x - *y).abs() <= 1.0e-12 * b.max(1.0));
    let mut points = Vec::with_capacity(params.len());
    let mut screen = Vec::with_capacity(params.len());
    for s in params {
        let (p, q) = stroke.at(s);
        points.push([p.x, p.y, p.z]);
        screen.push(q);
    }
    (points, screen)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use ocad_build::prim;
    use ocad_topo::EdgeId;

    fn box_edges(body: &Body) -> Vec<HlrStroke> {
        let mut out = Vec::new();
        for i in 0..body.topo().len_edges() {
            let edge = EdgeId(i as u32);
            let geometry = body.edge(edge).unwrap();
            let (t0, t1) = geometry.range;
            let p0 = geometry.curve.point(t0).unwrap();
            let p1 = geometry.curve.point(t1).unwrap();
            out.push(HlrStroke {
                body: 0,
                source: HlrSource::Edge(edge),
                kind: HlrLineKind::Sharp,
                points: vec![p0, p1],
                closed: false,
                exact: None,
            });
        }
        out
    }

    fn line_at(z: f64, kind: HlrLineKind) -> HlrStroke {
        HlrStroke {
            body: 0,
            source: match kind {
                HlrLineKind::Outline => HlrSource::Face(FaceId(0)),
                HlrLineKind::Sharp | HlrLineKind::Smooth => HlrSource::Edge(EdgeId(0)),
            },
            kind,
            points: vec![Point3::new(0.2, 0.5, z), Point3::new(0.8, 0.5, z)],
            closed: false,
            exact: None,
        }
    }

    #[test]
    fn view_rejects_degenerate_parameters() {
        assert!(HlrView::parallel(Vector3::zeros(), Vector3::y()).is_err());
        assert!(HlrView::parallel(Vector3::z(), Vector3::z()).is_err());
        assert!(HlrView::perspective(Point3::origin(), Point3::origin(), Vector3::y()).is_err());
        let view = HlrView::parallel(Vector3::new(0.0, 0.0, -1.0), Vector3::y()).unwrap();
        assert_eq!(
            view.project(Point3::new(1.0, 2.0, 3.0)).unwrap(),
            [1.0, 2.0]
        );
        assert_eq!(view.toward_eye(Point3::origin()).unwrap(), Vector3::z());
    }

    #[test]
    fn box_oblique_view_has_visible_edges_and_three_hidden_edges() {
        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::parallel(Vector3::new(-1.0, -1.0, -1.0), Vector3::z()).unwrap();
        let strokes = box_edges(&body);
        let curves = hidden_lines(&[&body], &view, &strokes, &HlrParams::new(1.0e-4)).unwrap();
        let mut visible = 0;
        let mut hidden = 0;
        for curve in &curves {
            assert_ne!(curve.visibility, HlrVisibility::Uncertain);
            match curve.visibility {
                HlrVisibility::Visible => visible += 1,
                HlrVisibility::Hidden => hidden += 1,
                HlrVisibility::Uncertain => {}
            }
        }
        assert_eq!(visible, 9, "nine edges are visible");
        assert_eq!(hidden, 3, "the three far-corner edges are hidden");
    }

    #[test]
    fn a_front_box_hides_edges_of_a_box_behind_it() {
        let front = prim::box_solid([-1.0, -1.0, 2.0], 4.0, 4.0, 1.0).unwrap();
        let rear = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::parallel(Vector3::new(0.0, 0.0, -1.0), Vector3::y()).unwrap();
        let mut strokes = box_edges(&rear);
        for stroke in &mut strokes {
            stroke.body = 1;
        }
        // One horizontal rear edge runs completely behind the front box.
        let target = strokes
            .iter()
            .enumerate()
            .find(|(_, s)| {
                let p0 = s.points[0];
                let p1 = s.points[1];
                (p0.z - p1.z).abs() < 1.0e-9
            })
            .map(|(i, _)| i)
            .unwrap();
        let curves =
            hidden_lines(&[&front, &rear], &view, &strokes, &HlrParams::new(1.0e-4)).unwrap();
        let target_curves: Vec<_> = curves.iter().filter(|c| c.body == 1).collect();
        assert!(
            target_curves
                .iter()
                .filter(|c| c.source == strokes[target].source)
                .all(|c| c.visibility == HlrVisibility::Hidden),
            "rear edge should be hidden by the front box"
        );
    }

    #[test]
    fn perspective_box_keeps_front_visible_and_back_hidden() {
        let body = prim::box_solid([-0.5, -0.5, -0.5], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::perspective(Point3::new(3.0, 2.0, 4.0), Point3::origin(), Vector3::z())
            .unwrap();
        let strokes = box_edges(&body);
        let curves = hidden_lines(&[&body], &view, &strokes, &HlrParams::new(1.0e-4)).unwrap();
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
    fn crossing_projected_strokes_split_at_the_crossing() {
        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::parallel(Vector3::new(0.0, 0.0, -1.0), Vector3::y()).unwrap();
        let params = HlrParams::new(1.0e-4);
        let strokes = vec![
            HlrStroke {
                body: 0,
                source: HlrSource::Edge(EdgeId(0)),
                kind: HlrLineKind::Sharp,
                points: vec![Point3::new(-1.0, 0.5, 2.0), Point3::new(2.0, 0.5, 2.0)],
                closed: false,
                exact: None,
            },
            HlrStroke {
                body: 0,
                source: HlrSource::Edge(EdgeId(1)),
                kind: HlrLineKind::Sharp,
                points: vec![Point3::new(0.5, -1.0, 2.0), Point3::new(0.5, 2.0, 2.0)],
                closed: false,
                exact: None,
            },
        ];
        let prepared: Vec<_> = strokes
            .iter()
            .map(|stroke| prepare_stroke(stroke, Vec::new(), &view, &params).unwrap())
            .collect();
        let mut stats = HlrStats::default();
        let cuts = crossings(&prepared, &params, &mut stats);
        for cut_list in &cuts {
            let mut sorted = cut_list.clone();
            sorted.sort_by(f64::total_cmp);
            assert_eq!(sorted.len(), 3, "crossing cuts each stroke once");
            let mid = prepared[0].at(sorted[1]).1;
            assert!((mid[0] - 0.5).abs() < 1.0e-9 && (mid[1] - 0.5).abs() < 1.0e-9);
        }
        let curves = hidden_lines(&[&body], &view, &strokes, &params).unwrap();
        assert_eq!(curves.len(), 2, "equal-visibility pieces merge back");
        for curve in &curves {
            assert_eq!(curve.visibility, HlrVisibility::Visible);
        }
    }

    #[test]
    fn visible_curve_covers_coincident_hidden_and_duplicate_visible_curves() {
        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::parallel(Vector3::new(0.0, 0.0, -1.0), Vector3::y()).unwrap();
        let params = HlrParams::new(1.0e-4);
        let line = |z: f64| HlrStroke {
            body: 0,
            source: HlrSource::Edge(EdgeId(0)),
            kind: HlrLineKind::Sharp,
            points: vec![Point3::new(0.2, 0.5, z), Point3::new(0.8, 0.5, z)],
            closed: false,
            exact: None,
        };
        let strokes = vec![line(2.0), line(-1.0), line(2.0)];
        let curves = hidden_lines(&[&body], &view, &strokes, &params).unwrap();
        assert_eq!(
            curves.len(),
            1,
            "hidden covered and duplicate visible curves are dropped: {curves:?}"
        );
        assert_eq!(curves[0].visibility, HlrVisibility::Visible);
    }

    #[test]
    fn closed_stroke_merges_visible_runs_across_the_start() {
        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::parallel(Vector3::new(0.0, 0.0, -1.0), Vector3::y()).unwrap();
        let params = HlrParams::new(1.0e-4);
        let square = vec![
            Point3::new(-0.5, 0.5, -1.0),
            Point3::new(1.5, 0.5, -1.0),
            Point3::new(1.5, 1.5, -1.0),
            Point3::new(-0.5, 1.5, -1.0),
        ];
        let stroke = HlrStroke {
            body: 0,
            source: HlrSource::Edge(EdgeId(0)),
            kind: HlrLineKind::Sharp,
            points: square,
            closed: true,
            exact: None,
        };
        let curves = hidden_lines(&[&body], &view, &[stroke], &params).unwrap();
        assert!(curves.iter().any(|c| c.visibility == HlrVisibility::Hidden));
        let near_start = |c: &HlrCurve| {
            c.screen
                .iter()
                .any(|p| (p[0] + 0.5).abs() < 1.0e-6 && (p[1] - 0.5).abs() < 1.0e-6)
        };
        let touching: Vec<_> = curves
            .iter()
            .filter(|c| c.visibility == HlrVisibility::Visible && near_start(c))
            .collect();
        assert_eq!(
            touching.len(),
            1,
            "visible runs across the closed start merge into one curve"
        );
    }

    #[test]
    fn coverage_keeps_hidden_outline_under_visible_edge() {
        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::parallel(Vector3::new(0.0, 0.0, -1.0), Vector3::y()).unwrap();
        let params = HlrParams::new(1.0e-4);
        let strokes = vec![
            line_at(2.0, HlrLineKind::Sharp),
            line_at(-1.0, HlrLineKind::Outline),
        ];
        let curves = hidden_lines(&[&body], &view, &strokes, &params).unwrap();
        assert_eq!(
            curves.len(),
            2,
            "hidden silhouette stays under a coincident visible edge: {curves:?}"
        );
        assert!(
            curves
                .iter()
                .any(|c| c.kind == HlrLineKind::Outline && c.visibility == HlrVisibility::Hidden)
        );
    }

    #[test]
    fn coverage_keeps_the_nearer_visible_curve() {
        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::parallel(Vector3::new(0.0, 0.0, -1.0), Vector3::y()).unwrap();
        let params = HlrParams::new(1.0e-4);
        let strokes = vec![
            line_at(2.0, HlrLineKind::Sharp),
            line_at(3.0, HlrLineKind::Sharp),
        ];
        let curves = hidden_lines(&[&body], &view, &strokes, &params).unwrap();
        assert_eq!(curves.len(), 1, "nearer visible curve stays");
        assert_eq!(curves[0].visibility, HlrVisibility::Visible);
        assert!(
            curves[0].points.iter().all(|p| (p[2] - 3.0).abs() < 1.0e-9),
            "the nearer (z=3) curve must be kept"
        );
    }

    #[test]
    fn coverage_keeps_the_nearer_hidden_duplicate() {
        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::parallel(Vector3::new(0.0, 0.0, -1.0), Vector3::y()).unwrap();
        let params = HlrParams::new(1.0e-4);
        let strokes = vec![
            line_at(-2.0, HlrLineKind::Sharp),
            line_at(-1.0, HlrLineKind::Sharp),
        ];
        let curves = hidden_lines(&[&body], &view, &strokes, &params).unwrap();
        assert_eq!(curves.len(), 1, "nearer hidden duplicate stays");
        assert_eq!(curves[0].visibility, HlrVisibility::Hidden);
        assert!(
            curves[0].points.iter().all(|p| (p[2] + 1.0).abs() < 1.0e-9),
            "the nearer (z=-1) hidden curve must be kept"
        );
    }

    #[test]
    fn coverage_prefers_an_outline_on_equal_depth() {
        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::parallel(Vector3::new(0.0, 0.0, -1.0), Vector3::y()).unwrap();
        let params = HlrParams::new(1.0e-4);
        let strokes = vec![
            line_at(2.0, HlrLineKind::Sharp),
            line_at(2.0, HlrLineKind::Outline),
        ];
        let curves = hidden_lines(&[&body], &view, &strokes, &params).unwrap();
        assert_eq!(curves.len(), 1);
        assert_eq!(curves[0].kind, HlrLineKind::Outline);
    }

    #[test]
    fn stats_count_strokes_pieces_and_ray_tests() {
        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::parallel(Vector3::new(-1.0, -1.0, -1.0), Vector3::z()).unwrap();
        let params = HlrParams::new(1.0e-4);
        let strokes = box_edges(&body);
        let (curves, stats) = hidden_lines_scene_with_stats(
            &[HlrPlacedBody {
                body: &body,
                placement: Rigid3::identity(),
            }],
            &view,
            &strokes,
            &params,
        )
        .unwrap();
        assert_eq!(stats.strokes, 12);
        assert_eq!(stats.crossings, 0);
        assert_eq!(stats.pieces, 12);
        assert_eq!(stats.visible_pieces, 9);
        assert_eq!(stats.hidden_pieces, 3);
        assert_eq!(stats.uncertain_pieces, 0);
        assert_eq!(stats.covered_removed, 0);
        assert!(stats.rays > 0);
        assert!(stats.surface_tests >= stats.rays);
        assert_eq!(stats.pieces, curves.len());
    }

    #[test]
    fn budgets_stop_runs_with_typed_errors() {
        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::parallel(Vector3::new(0.0, 0.0, -1.0), Vector3::y()).unwrap();
        let strokes = box_edges(&body);
        let placed = [HlrPlacedBody {
            body: &body,
            placement: Rigid3::identity(),
        }];
        let mut ray_params = HlrParams::new(1.0e-4);
        ray_params.max_rays = 1;
        let rays = hidden_lines_scene_with_stats(&placed, &view, &strokes, &ray_params);
        assert!(matches!(rays, Err(HlrError::Budget("visibility rays"))));

        let mut piece_params = HlrParams::new(1.0e-4);
        piece_params.max_pieces = 1;
        let pieces = hidden_lines_scene_with_stats(&placed, &view, &strokes, &piece_params);
        assert!(matches!(pieces, Err(HlrError::Budget("pieces"))));
    }

    #[test]
    fn exact_curves_refine_crossings_by_newton() {
        let view = HlrView::parallel(Vector3::new(0.0, 0.0, -1.0), Vector3::y()).unwrap();
        let params = HlrParams::new(1.0e-4);
        let tau = std::f64::consts::TAU;
        let circle_points: Vec<Point3<f64>> = (0..8)
            .map(|k| {
                let angle = tau * k as f64 / 8.0;
                Point3::new(angle.cos(), angle.sin(), 2.0)
            })
            .collect();
        let circle = HlrStroke {
            body: 0,
            source: HlrSource::Edge(EdgeId(0)),
            kind: HlrLineKind::Sharp,
            points: circle_points,
            closed: true,
            exact: Some(HlrExactCurve::Circle {
                center: Point3::new(0.0, 0.0, 2.0),
                x_axis: Vector3::x(),
                y_axis: Vector3::y(),
                radius: 1.0,
                start_angle: 0.0,
                sweep_angle: tau,
            }),
        };
        let line = HlrStroke {
            body: 0,
            source: HlrSource::Edge(EdgeId(1)),
            kind: HlrLineKind::Sharp,
            points: vec![Point3::new(0.5, -2.0, 2.0), Point3::new(0.5, 2.0, 2.0)],
            closed: false,
            exact: Some(HlrExactCurve::Line {
                start: Point3::new(0.5, -2.0, 2.0),
                end: Point3::new(0.5, 2.0, 2.0),
            }),
        };
        let strokes = [circle, line];
        let prepared: Vec<_> = strokes
            .iter()
            .map(|stroke| prepare_stroke(stroke, Vec::new(), &view, &params).unwrap())
            .collect();
        let mut stats = HlrStats::default();
        let cuts = crossings(&prepared, &params, &mut stats);
        let expected_y = 0.75_f64.sqrt();
        let has_cut = |stroke: usize, x: f64, y: f64| {
            cuts[stroke].iter().any(|&s| {
                let (_, screen) = prepared[stroke].at(s);
                (screen[0] - x).abs() < 1.0e-5 && (screen[1] - y).abs() < 1.0e-5
            })
        };
        assert!(has_cut(0, 0.5, expected_y));
        assert!(has_cut(0, 0.5, -expected_y));
        assert!(has_cut(1, 0.5, expected_y));
        assert!(has_cut(1, 0.5, -expected_y));
    }

    #[test]
    fn exact_ellipse_refines_crossings_and_projects_shape() {
        let view = HlrView::parallel(Vector3::new(0.0, 0.0, -1.0), Vector3::y()).unwrap();
        let params = HlrParams::new(1.0e-4);
        let tau = std::f64::consts::TAU;
        let ellipse_points: Vec<Point3<f64>> = (0..16)
            .map(|k| {
                let angle = tau * k as f64 / 16.0;
                Point3::new(2.0 * angle.cos(), angle.sin(), 2.0)
            })
            .collect();
        let ellipse = HlrStroke {
            body: 0,
            source: HlrSource::Edge(EdgeId(0)),
            kind: HlrLineKind::Sharp,
            points: ellipse_points,
            closed: true,
            exact: Some(HlrExactCurve::Ellipse {
                center: Point3::new(0.0, 0.0, 2.0),
                x_axis: Vector3::x(),
                y_axis: Vector3::y(),
                x_radius: 2.0,
                y_radius: 1.0,
                start_angle: 0.0,
                sweep_angle: tau,
            }),
        };
        let line = HlrStroke {
            body: 0,
            source: HlrSource::Edge(EdgeId(1)),
            kind: HlrLineKind::Sharp,
            points: vec![Point3::new(0.5, -2.0, 2.0), Point3::new(0.5, 2.0, 2.0)],
            closed: false,
            exact: Some(HlrExactCurve::Line {
                start: Point3::new(0.5, -2.0, 2.0),
                end: Point3::new(0.5, 2.0, 2.0),
            }),
        };
        let strokes = [ellipse, line];
        let prepared: Vec<_> = strokes
            .iter()
            .map(|stroke| prepare_stroke(stroke, Vec::new(), &view, &params).unwrap())
            .collect();
        let mut stats = HlrStats::default();
        let cuts = crossings(&prepared, &params, &mut stats);
        let expected_y = (15.0_f64).sqrt() / 4.0;
        let has_cut = |stroke: usize, x: f64, y: f64| {
            cuts[stroke].iter().any(|&s| {
                let (_, screen) = prepared[stroke].at(s);
                (screen[0] - x).abs() < 1.0e-5 && (screen[1] - y).abs() < 1.0e-5
            })
        };
        assert!(has_cut(0, 0.5, expected_y));
        assert!(has_cut(0, 0.5, -expected_y));
        assert!(has_cut(1, 0.5, expected_y));
        assert!(has_cut(1, 0.5, -expected_y));

        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let curves = hidden_lines(&[&body], &view, &[strokes[0].clone()], &params).unwrap();
        let ellipse_curves: Vec<_> = curves
            .iter()
            .filter(|c| matches!(c.shape, HlrCurveShape::Ellipse { .. }))
            .collect();
        assert_eq!(ellipse_curves.len(), 1, "ellipse stays one output curve");
        let curve = ellipse_curves[0];
        assert_eq!(curve.visibility, HlrVisibility::Visible);
        let HlrCurveShape::Ellipse {
            center,
            x_axis,
            y_axis,
            sweep_angle,
            full,
            ..
        } = curve.shape
        else {
            unreachable!();
        };
        assert_eq!(center, [0.0, 0.0]);
        assert!((x_axis[0] - 2.0).abs() < 1.0e-6 && x_axis[1].abs() < 1.0e-6);
        assert!(y_axis[0].abs() < 1.0e-6 && (y_axis[1] - 1.0).abs() < 1.0e-6);
        assert!(full);
        assert!((sweep_angle.abs() - tau).abs() < 1.0e-3);
        for p in &curve.screen {
            let value = p[0] * p[0] / 4.0 + p[1] * p[1];
            assert!((value - 1.0).abs() < 1.0e-9, "point off ellipse: {value}");
        }
    }

    #[test]
    fn perspective_exact_curves_refine_crossings_and_project_conic() {
        let view = HlrView::perspective(Point3::new(0.0, 0.0, 4.0), Point3::origin(), Vector3::y())
            .unwrap();
        let params = HlrParams::new(1.0e-4);
        let tau = std::f64::consts::TAU;
        let circle_points: Vec<Point3<f64>> = (0..12)
            .map(|k| {
                let angle = tau * k as f64 / 12.0;
                Point3::new(angle.cos(), angle.sin(), 2.0)
            })
            .collect();
        let circle = HlrStroke {
            body: 0,
            source: HlrSource::Edge(EdgeId(0)),
            kind: HlrLineKind::Sharp,
            points: circle_points,
            closed: true,
            exact: Some(HlrExactCurve::Circle {
                center: Point3::new(0.0, 0.0, 2.0),
                x_axis: Vector3::x(),
                y_axis: Vector3::y(),
                radius: 1.0,
                start_angle: 0.0,
                sweep_angle: tau,
            }),
        };
        let line = HlrStroke {
            body: 0,
            source: HlrSource::Edge(EdgeId(1)),
            kind: HlrLineKind::Sharp,
            points: vec![Point3::new(0.3, -2.0, 2.0), Point3::new(0.3, 2.0, 2.0)],
            closed: false,
            exact: Some(HlrExactCurve::Line {
                start: Point3::new(0.3, -2.0, 2.0),
                end: Point3::new(0.3, 2.0, 2.0),
            }),
        };
        let strokes = [circle, line];
        let prepared: Vec<_> = strokes
            .iter()
            .map(|stroke| prepare_stroke(stroke, Vec::new(), &view, &params).unwrap())
            .collect();
        let mut stats = HlrStats::default();
        let cuts = crossings(&prepared, &params, &mut stats);
        let expected_y = 0.91_f64.sqrt();
        let expected = [
            view.project(Point3::new(0.3, expected_y, 2.0)).unwrap(),
            view.project(Point3::new(0.3, -expected_y, 2.0)).unwrap(),
        ];
        let distance_to = |stroke: usize, target: [f64; 2]| {
            cuts[stroke]
                .iter()
                .map(|&s| {
                    let (_, screen) = prepared[stroke].at(s);
                    (screen[0] - target[0]).hypot(screen[1] - target[1])
                })
                .fold(f64::INFINITY, f64::min)
        };
        for stroke in 0..2 {
            for target in expected {
                let distance = distance_to(stroke, target);
                assert!(
                    distance < 1.0e-5,
                    "perspective crossing miss for stroke {stroke}: {distance}"
                );
            }
        }

        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let curves = hidden_lines(&[&body], &view, &[strokes[0].clone()], &params).unwrap();
        assert_eq!(curves.len(), 1);
        let curve = &curves[0];
        let HlrCurveShape::ProjectiveConic {
            center,
            x_axis,
            y_axis,
            full,
            ..
        } = curve.shape
        else {
            panic!(
                "perspective circle must report a projective conic: {:?}",
                curve.shape
            );
        };
        let homogeneous = |p: Point3<f64>| -> [f64; 3] {
            let screen = view.project(p).unwrap();
            let depth = view.depth(p);
            [screen[0] * depth, screen[1] * depth, depth]
        };
        let c = homogeneous(Point3::new(0.0, 0.0, 2.0));
        let u = homogeneous(Point3::new(1.0, 0.0, 2.0));
        let v = homogeneous(Point3::new(0.0, 1.0, 2.0));
        for k in 0..3 {
            assert!((center[k] - c[k]).abs() < 1.0e-9, "center {k}");
            let ue = u[k] - c[k];
            let ve = v[k] - c[k];
            assert!((x_axis[k] - ue).abs() < 1.0e-9, "x_axis {k}");
            assert!((y_axis[k] - ve).abs() < 1.0e-9, "y_axis {k}");
        }
        assert!(full);
        for point in &curve.screen {
            let value = {
                let p = *point;
                let a1 = x_axis[0] - p[0] * x_axis[2];
                let b1 = y_axis[0] - p[0] * y_axis[2];
                let r1 = p[0] * center[2] - center[0];
                let a2 = x_axis[1] - p[1] * x_axis[2];
                let b2 = y_axis[1] - p[1] * y_axis[2];
                let r2 = p[1] * center[2] - center[1];
                let det = a1 * b2 - a2 * b1;
                let cos = (r1 * b2 - r2 * b1) / det;
                let sin = (a1 * r2 - a2 * r1) / det;
                (cos * cos + sin * sin).sqrt()
            };
            assert!(
                (value - 1.0).abs() < 1.0e-9,
                "screen point off conic: {value}"
            );
        }
    }

    #[test]
    fn edge_on_circle_reports_its_full_line_extent() {
        let view = HlrView::parallel(Vector3::new(0.0, -1.0, 0.0), Vector3::z()).unwrap();
        let params = HlrParams::new(1.0e-4);
        let circle = HlrExactCurve::Circle {
            center: Point3::new(0.0, 0.0, 2.0),
            x_axis: Vector3::x(),
            y_axis: Vector3::y(),
            radius: 1.0,
            start_angle: 0.0,
            sweep_angle: std::f64::consts::TAU,
        };
        let screen: Vec<[f64; 2]> = (0..=32)
            .map(|k| {
                let angle = std::f64::consts::TAU * k as f64 / 32.0;
                let point = Point3::new(angle.cos(), angle.sin(), 2.0);
                view.project(point).unwrap()
            })
            .collect();
        let projection = project_exact(Some(&circle), &view, &params);
        assert!(matches!(projection, ExactProjection::Line));
        let HlrCurveShape::Line { start, end } = projected_shape(projection, &screen) else {
            panic!("edge-on circle must project as a line");
        };
        assert!((start[0] + 1.0).abs() < 1.0e-9 && (end[0] - 1.0).abs() < 1.0e-9);
        assert!((start[1] - 2.0).abs() < 1.0e-9 && (end[1] - 2.0).abs() < 1.0e-9);
    }

    #[test]
    fn coincident_exact_lines_split_at_exact_overlap_endpoints() {
        let view = HlrView::parallel(Vector3::new(0.0, 0.0, -1.0), Vector3::y()).unwrap();
        let params = HlrParams::new(1.0e-4);
        let line = |start: Point3<f64>, end: Point3<f64>| HlrStroke {
            body: 0,
            source: HlrSource::Edge(EdgeId(0)),
            kind: HlrLineKind::Sharp,
            points: vec![start, end],
            closed: false,
            exact: Some(HlrExactCurve::Line { start, end }),
        };
        let strokes = [
            line(Point3::new(0.0, 0.0, 2.0), Point3::new(2.0, 0.0, 2.0)),
            line(Point3::new(1.0, 0.0, 2.0), Point3::new(3.0, 0.0, 2.0)),
        ];
        let prepared: Vec<_> = strokes
            .iter()
            .map(|stroke| prepare_stroke(stroke, Vec::new(), &view, &params).unwrap())
            .collect();
        let mut stats = HlrStats::default();
        let cuts = crossings(&prepared, &params, &mut stats);
        assert_eq!(stats.crossings, 0, "coincident lines are not crossings");
        assert_eq!(cuts[0].len(), 3, "line A split at B's start: {:?}", cuts[0]);
        assert_eq!(cuts[1].len(), 3, "line B split at A's end: {:?}", cuts[1]);
        let (_, p) = prepared[0].at(1.0);
        assert!((p[0] - 1.0).abs() < 1.0e-9 && p[1].abs() < 1.0e-9);
        let (_, q) = prepared[1].at(1.0);
        assert!((q[0] - 2.0).abs() < 1.0e-9 && q[1].abs() < 1.0e-9);
    }

    #[test]
    fn coincident_exact_circle_arcs_split_at_exact_angles() {
        let view = HlrView::parallel(Vector3::new(0.0, 0.0, -1.0), Vector3::y()).unwrap();
        let params = HlrParams::new(1.0e-4);
        let center = Point3::new(0.0, 0.0, 2.0);
        let tau = std::f64::consts::TAU;
        let full_points: Vec<Point3<f64>> = (0..8)
            .map(|k| {
                let angle = tau * k as f64 / 8.0;
                Point3::new(angle.cos(), angle.sin(), 2.0)
            })
            .collect();
        let start = 0.3 * std::f64::consts::PI;
        let sweep = 0.4 * std::f64::consts::PI;
        let arc_points: Vec<Point3<f64>> = (0..=4)
            .map(|k| {
                let angle = start + sweep * k as f64 / 4.0;
                Point3::new(angle.cos(), angle.sin(), 2.0)
            })
            .collect();
        let strokes = [
            HlrStroke {
                body: 0,
                source: HlrSource::Edge(EdgeId(0)),
                kind: HlrLineKind::Sharp,
                points: full_points,
                closed: true,
                exact: Some(HlrExactCurve::Circle {
                    center,
                    x_axis: Vector3::x(),
                    y_axis: Vector3::y(),
                    radius: 1.0,
                    start_angle: 0.0,
                    sweep_angle: tau,
                }),
            },
            HlrStroke {
                body: 0,
                source: HlrSource::Edge(EdgeId(1)),
                kind: HlrLineKind::Sharp,
                points: arc_points,
                closed: false,
                exact: Some(HlrExactCurve::Circle {
                    center,
                    x_axis: Vector3::x(),
                    y_axis: Vector3::y(),
                    radius: 1.0,
                    start_angle: start,
                    sweep_angle: sweep,
                }),
            },
        ];
        let prepared: Vec<_> = strokes
            .iter()
            .map(|stroke| prepare_stroke(stroke, Vec::new(), &view, &params).unwrap())
            .collect();
        let mut stats = HlrStats::default();
        let cuts = crossings(&prepared, &params, &mut stats);
        assert_eq!(stats.crossings, 0, "coincident arcs are not crossings");
        assert_eq!(
            cuts[0].len(),
            4,
            "only the two arc endpoints cut the full circle: {:?}",
            cuts[0]
        );
        let has_angle = |target: f64| {
            cuts[0].iter().any(|&s| {
                let (_, p) = prepared[0].at(s);
                let angle = p[1].atan2(p[0]);
                (angle - target).abs() < 1.0e-5
            })
        };
        assert!(has_angle(start));
        assert!(has_angle(start + sweep));
        assert_eq!(
            cuts[1].len(),
            2,
            "arc endpoints lie outside the full circle"
        );
    }

    #[test]
    fn coincident_exact_ellipse_arcs_split_at_exact_angles() {
        let view = HlrView::parallel(Vector3::new(0.0, 0.0, -1.0), Vector3::y()).unwrap();
        let params = HlrParams::new(1.0e-4);
        let center = Point3::new(0.0, 0.0, 2.0);
        let tau = std::f64::consts::TAU;
        let point_at = |angle: f64| Point3::new(2.0 * angle.cos(), angle.sin(), 2.0);
        let full_points: Vec<Point3<f64>> =
            (0..16).map(|k| point_at(tau * k as f64 / 16.0)).collect();
        let start = 0.3 * std::f64::consts::PI;
        let sweep = 0.5 * std::f64::consts::PI;
        let arc_points: Vec<Point3<f64>> = (0..=4)
            .map(|k| point_at(start + sweep * k as f64 / 4.0))
            .collect();
        let exact = HlrExactCurve::Ellipse {
            center,
            x_axis: Vector3::x(),
            y_axis: Vector3::y(),
            x_radius: 2.0,
            y_radius: 1.0,
            start_angle: 0.0,
            sweep_angle: tau,
        };
        let strokes = [
            HlrStroke {
                body: 0,
                source: HlrSource::Edge(EdgeId(0)),
                kind: HlrLineKind::Sharp,
                points: full_points,
                closed: true,
                exact: Some(exact),
            },
            HlrStroke {
                body: 0,
                source: HlrSource::Edge(EdgeId(1)),
                kind: HlrLineKind::Sharp,
                points: arc_points,
                closed: false,
                exact: Some(HlrExactCurve::Ellipse {
                    center,
                    x_axis: Vector3::x(),
                    y_axis: Vector3::y(),
                    x_radius: 2.0,
                    y_radius: 1.0,
                    start_angle: start,
                    sweep_angle: sweep,
                }),
            },
        ];
        let prepared: Vec<_> = strokes
            .iter()
            .map(|stroke| prepare_stroke(stroke, Vec::new(), &view, &params).unwrap())
            .collect();
        let mut stats = HlrStats::default();
        let cuts = crossings(&prepared, &params, &mut stats);
        assert_eq!(stats.crossings, 0);
        assert_eq!(
            cuts[0].len(),
            4,
            "ellipse cut only at arc ends: {:?}",
            cuts[0]
        );
        let has_angle = |target: f64| {
            cuts[0].iter().any(|&s| {
                let (_, p) = prepared[0].at(s);
                let angle = ocad_math::deterministic::atan2(p[1], p[0] * 0.5);
                (angle - target).abs() < 1.0e-5
            })
        };
        assert!(has_angle(start));
        assert!(has_angle(start + sweep));
    }

    #[test]
    fn coverage_disabled_keeps_covered_curves() {
        let body = prim::box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let view = HlrView::parallel(Vector3::new(0.0, 0.0, -1.0), Vector3::y()).unwrap();
        let mut params = HlrParams::new(1.0e-4);
        params.coverage = false;
        let strokes = vec![
            line_at(2.0, HlrLineKind::Sharp),
            line_at(-1.0, HlrLineKind::Sharp),
            line_at(2.0, HlrLineKind::Sharp),
        ];
        let (curves, stats) = hidden_lines_scene_with_stats(
            &[HlrPlacedBody {
                body: &body,
                placement: Rigid3::identity(),
            }],
            &view,
            &strokes,
            &params,
        )
        .unwrap();
        assert_eq!(stats.covered_removed, 0);
        assert_eq!(curves.len(), 3, "covered curves stay when coverage is off");
    }

    #[test]
    fn edge_on_circle_meets_a_collinear_line_at_both_branches() {
        let view = HlrView::parallel(Vector3::new(0.0, -1.0, 0.0), Vector3::z()).unwrap();
        let params = HlrParams::new(1.0e-4);
        let tau = std::f64::consts::TAU;
        let circle_points: Vec<Point3<f64>> = (0..=32)
            .map(|k| {
                let angle = tau * k as f64 / 32.0;
                Point3::new(angle.cos(), angle.sin(), 2.0)
            })
            .collect();
        let circle = HlrStroke {
            body: 0,
            source: HlrSource::Edge(EdgeId(0)),
            kind: HlrLineKind::Sharp,
            points: circle_points,
            closed: true,
            exact: Some(HlrExactCurve::Circle {
                center: Point3::new(0.0, 0.0, 2.0),
                x_axis: Vector3::x(),
                y_axis: Vector3::y(),
                radius: 1.0,
                start_angle: 0.0,
                sweep_angle: tau,
            }),
        };
        let line = HlrStroke {
            body: 0,
            source: HlrSource::Edge(EdgeId(1)),
            kind: HlrLineKind::Sharp,
            points: vec![Point3::new(-0.5, 0.0, 2.0), Point3::new(0.5, 0.0, 2.0)],
            closed: false,
            exact: Some(HlrExactCurve::Line {
                start: Point3::new(-0.5, 0.0, 2.0),
                end: Point3::new(0.5, 0.0, 2.0),
            }),
        };
        let strokes = [circle, line];
        let prepared: Vec<_> = strokes
            .iter()
            .map(|stroke| prepare_stroke(stroke, Vec::new(), &view, &params).unwrap())
            .collect();
        let mut stats = HlrStats::default();
        let cuts = crossings(&prepared, &params, &mut stats);
        assert_eq!(stats.crossings, 0);
        assert_eq!(
            cuts[0].len(),
            6,
            "both branches cut at each line end: {:?}",
            cuts[0]
        );
        assert_eq!(cuts[1].len(), 2, "line ends lie outside the folded circle");
        let total = prepared[0].total();
        let mut x_values: Vec<f64> = cuts[0]
            .iter()
            .filter(|&&s| s > 1.0e-6 && s < total - 1.0e-6)
            .map(|&s| prepared[0].at(s).1[0])
            .collect();
        x_values.sort_by(f64::total_cmp);
        assert_eq!(x_values.len(), 4);
        for value in x_values {
            assert!(
                (value.abs() - 0.5).abs() < 1.0e-6,
                "cut x {value} must be at a line end"
            );
        }
    }
}
