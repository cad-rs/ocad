//! Blends (O-401/O-402): constant-radius fillets and chamfers on straight
//! edges between planar faces, on circular rims of a plane-capped coaxial
//! cylinder or cone frustum, on circular plane-revolved rims of general
//! planar-shell solids, coaxial cylinder/cone, sphere-revolved and
//! torus-revolved wall-pair rims, plane-sphere, plane-torus, sphere-sphere
//! and torus-sphere rim arcs, the planar vertex chamfer, and partial-revolution
//! rim blends on cylinder, cone, apex-cone, sphere and torus wedges with
//! planar meridian end caps, plus straight-edge fillets between a plane and
//! a parallel cylinder or between two parallel cylinders, solved from the
//! rolling-ball offsets in the plane square to the edge and patched locally
//! into bodies with planar perpendicular end faces.
//!
//! The built exact analytic classes: a constant-radius fillet along a
//! straight edge between two planes is a circular cylinder tangent to both
//! faces, a chamfer is a plane through the two contact lines, a circular
//! rim fillet is a torus band tangent to the cap and wall, and a circular
//! rim chamfer is a cone, cylinder or plane band through both contact
//! circles. Rails, corners and ends are solved from the section geometry
//! (the rolling ball centre on the two face offsets; the chamfer contacts at
//! its requested face distances), the touching faces are trimmed locally,
//! and the blend and corner faces close the shell without a boolean tool.
//! Free ends cap on the third face; two blends meeting at a vertex mitre on
//! their exact intersection; three convex fillets close with a spherical
//! patch; three convex chamfers meet at their common plane point. Circular
//! plane-revolved rims patch the existing body locally, keeping all untouched
//! faces and loops, for inner and outer planar loops, convex or concave edges,
//! and cylindrical or conical walls, including rims shared by two coaxial
//! cylinder/cone faces, coaxial sphere-cylinder/cone faces, coaxial
//! torus-cylinder/cone faces, plus circular plane-sphere, plane-torus,
//! sphere-sphere and torus-sphere rims. Planar solids may carry straight-edged
//! inner loops (holes). The current coverage is one closed solid of planar
//! faces with
//! straight edges, a plane-capped right cylinder, cone frustum or apex cone,
//! a planar-shell solid with such circular rims, or a partial-revolution
//! cylinder, cone, apex-cone, sphere or torus wedge whose selected rims are
//! unblended; the meridian side edges of partial wedges, arbitrary curved
//! faces, tangent-chain propagation, variable radius, setbacks and overflow
//! are later slices.
//!
//! The geometry is pure and deterministic: inputs are immutable, every
//! output is a new [`Body`], and failures are typed.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{Circle3, Cone, Cylinder, Ellipse3, Line3, Plane, Sphere, Torus};
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, ShellId, SolidId, VertexId};

/// Blend operation failures.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum BlendError {
    /// An argument is invalid (radius, distance, selection).
    #[error("invalid blend input: {0}")]
    InvalidInput(String),
    /// The input geometry is outside this slice.
    #[error("blend slice does not support this geometry: {0}")]
    Unsupported(String),
    /// The requested blend cannot be built from the local geometry.
    #[error("degenerate blend: {0}")]
    Degenerate(String),
    /// The assembled result failed its internal checks.
    #[error("blend result failed validation: {0}")]
    InvalidResult(String),
    /// A referenced entity has no bound geometry.
    #[error("entity has no bound geometry")]
    Missing,
}

/// A chamfer's face distances on a straight edge.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ChamferSpec {
    /// The same distance along both faces.
    Symmetric(f64),
    /// A distance along each face; the first applies to the lower face id.
    TwoDistances(f64, f64),
    /// A distance along the lower face id and the chamfer plane's angle in
    /// radians from that face's trace into the material.
    DistanceAngle {
        /// The distance along the lower face id.
        distance: f64,
        /// The angle in radians, strictly between zero and a half turn.
        angle: f64,
    },
}

fn unwrap_trimmed_curve(curve: &Curve3) -> Option<Curve3> {
    let Curve3::Trimmed(trimmed) = curve else {
        return None;
    };
    if !trimmed.sense {
        return None;
    }
    match unwrap_trimmed_curve(&trimmed.basis) {
        Some(inner) => Some(inner),
        None => match &trimmed.basis {
            Curve3::Line(_)
            | Curve3::Circle(_)
            | Curve3::Ellipse(_)
            | Curve3::Parabola(_)
            | Curve3::Hyperbola(_)
            | Curve3::Spline(_) => Some(trimmed.basis.clone()),
            Curve3::Trimmed(_) | Curve3::Offset(_) => None,
        },
    }
}

fn normalized_trimmed_body(body: &Body) -> Option<Body> {
    let mut convertible = false;
    for i in 0..body.topo().len_edges() {
        let edge = EdgeId(i as u32);
        if let Ok(geometry) = body.edge(edge) {
            if unwrap_trimmed_curve(&geometry.curve).is_some() {
                convertible = true;
                break;
            }
        }
    }
    if !convertible {
        return None;
    }
    let base = Tolerances::spike();
    let mut builder = BodyBuilder::new();
    for i in 0..body.topo().len_vertices() {
        let vertex = VertexId(i as u32);
        let point = body.point(vertex).ok()?;
        let tolerance = body.vertex_tolerance(vertex).unwrap_or(base.linear);
        builder.add_vertex_with_tolerance(point, tolerance);
    }
    for i in 0..body.topo().len_edges() {
        let edge = EdgeId(i as u32);
        let geometry = body.edge(edge).ok()?;
        let start = body.topo().edge_start(edge)?;
        let end = body.topo().edge_end(edge)?;
        if geometry.degenerated {
            builder
                .add_degenerated_edge(start, &Tolerances::spike())
                .ok()?;
            continue;
        }
        let curve = unwrap_trimmed_curve(&geometry.curve).unwrap_or_else(|| geometry.curve.clone());
        builder
            .add_edge_unchecked(curve, geometry.range, start, end, geometry.tolerance)
            .ok()?;
    }
    for i in 0..body.topo().len_faces() {
        let face = FaceId(i as u32);
        let geometry = body.face(face).ok()?;
        let loops = body.topo().face_loops(face)?.to_vec();
        let tolerances = Tolerances {
            linear: geometry.tolerance,
            angular: base.angular,
        };
        let new_face = builder.add_face_unchecked(
            geometry.surface.clone(),
            geometry.sense,
            loops,
            &tolerances,
        );
        builder.set_face_window(new_face, geometry.window).ok()?;
        if !geometry.outer.is_empty() {
            builder
                .set_face_outer(new_face, geometry.outer.clone())
                .ok()?;
        }
        for pcurve in &geometry.pcurves {
            builder
                .add_face_pcurve_with_sense(
                    new_face,
                    pcurve.edge,
                    pcurve.curve.clone(),
                    pcurve.range,
                    pcurve.sense,
                )
                .ok()?;
        }
    }
    let mut shell_map = Vec::new();
    for i in 0..body.topo().len_shells() {
        let shell = ShellId(i as u32);
        let faces = body.topo().shell_faces(shell)?.to_vec();
        let tolerance = body.shell_tolerance(shell).unwrap_or(base.linear);
        let tolerances = Tolerances {
            linear: tolerance,
            angular: base.angular,
        };
        let mapped = builder.add_shell(faces, &tolerances).ok()?;
        shell_map.push(mapped);
    }
    for i in 0..body.topo().len_solids() {
        let solid = SolidId(i as u32);
        let shell = body.topo().solid_shell(solid)?;
        let main = *shell_map.get(shell.0 as usize)?;
        let voids = body
            .topo()
            .solid_voids(solid)?
            .iter()
            .map(|void| shell_map.get(void.0 as usize).copied())
            .collect::<Option<Vec<_>>>()?;
        builder.add_solid_with_voids(main, voids).ok()?;
    }
    Some(builder.build())
}

/// Builds a constant-radius fillet along `edges` (O-401, first slice).
pub fn fillet(
    body: &Body,
    edges: &[EdgeId],
    radius: f64,
    tolerances: &Tolerances,
) -> Result<Body, BlendError> {
    if !radius.is_finite() || radius <= 0.0 {
        return Err(BlendError::InvalidInput(
            "the fillet radius must be finite and positive".to_string(),
        ));
    }
    let normalized = normalized_trimmed_body(body);
    let target = normalized.as_ref().unwrap_or(body);
    blend_dispatch(target, edges, BlendSpec::Fillet { radius }, tolerances)
}

/// Builds a chamfer along `edges` (O-402, first slice).
pub fn chamfer(
    body: &Body,
    edges: &[EdgeId],
    spec: ChamferSpec,
    tolerances: &Tolerances,
) -> Result<Body, BlendError> {
    let (d0, d1) = match spec {
        ChamferSpec::Symmetric(d) => (d, d),
        ChamferSpec::TwoDistances(a, b) => (a, b),
        ChamferSpec::DistanceAngle { distance, angle } => {
            if !angle.is_finite() || angle <= 0.0 || angle >= std::f64::consts::PI {
                return Err(BlendError::InvalidInput(
                    "the chamfer angle must lie strictly between zero and a half turn".to_string(),
                ));
            }
            (distance, distance)
        }
    };
    if !d0.is_finite() || !d1.is_finite() || d0 <= 0.0 || d1 <= 0.0 {
        return Err(BlendError::InvalidInput(
            "chamfer distances must be finite and positive".to_string(),
        ));
    }
    let normalized = normalized_trimmed_body(body);
    let target = normalized.as_ref().unwrap_or(body);
    blend_dispatch(target, edges, BlendSpec::Chamfer(spec), tolerances)
}

#[derive(Debug, Clone, Copy)]
enum BlendSpec {
    Fillet { radius: f64 },
    Chamfer(ChamferSpec),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum VertexKey {
    Original(VertexId),
    Trim(EdgeId, VertexId),
    FaceCorner(FaceId, VertexId),
    ChamferCorner(VertexId),
}

#[derive(Debug, Clone)]
struct FaceRec {
    surface: Surface,
    normal: Vector3<f64>,
    sense: bool,
    window: Option<(f64, f64, f64, f64)>,
    loops: Vec<Loop>,
    polygons: Vec<Vec<Point3<f64>>>,
    outer: Vec<bool>,
}

#[derive(Debug, Clone)]
struct EdgeRec {
    id: EdgeId,
    start: VertexId,
    end: VertexId,
    p0: Point3<f64>,
    dir: Vector3<f64>,
    length: f64,
    faces: Vec<FaceId>,
}

#[derive(Debug, Clone)]
struct EdgeBlend {
    edge: EdgeId,
    start: VertexId,
    end: VertexId,
    p0: Point3<f64>,
    dir: Vector3<f64>,
    faces: [FaceId; 2],
    shifts: [Vector3<f64>; 2],
    convex: bool,
    geom: BlendGeom,
}

#[derive(Debug, Clone)]
enum BlendGeom {
    Cylinder {
        axis_point: Point3<f64>,
        axis: Vector3<f64>,
        radius: f64,
        x_dir: Vector3<f64>,
        y_dir: Vector3<f64>,
        convex: bool,
    },
    Plane {
        origin: Point3<f64>,
        u_dir: Vector3<f64>,
        v_dir: Vector3<f64>,
        normal: Vector3<f64>,
    },
}

impl EdgeBlend {
    fn face_index(&self, face: FaceId) -> Option<usize> {
        self.faces.iter().position(|&f| f == face)
    }

    fn rail_line(&self, face: FaceId) -> Option<(Point3<f64>, Vector3<f64>)> {
        let i = self.face_index(face)?;
        Some((self.p0 + self.shifts[i], self.dir))
    }

    fn surface(&self) -> Result<Surface, BlendError> {
        match &self.geom {
            BlendGeom::Cylinder {
                axis_point,
                axis,
                radius,
                x_dir,
                y_dir,
                ..
            } => Cylinder::try_new(*axis_point, *axis, *x_dir, *y_dir, *radius)
                .map(Surface::Cylinder)
                .map_err(|_| BlendError::Degenerate("invalid fillet cylinder frame".to_string())),
            BlendGeom::Plane {
                origin,
                u_dir,
                v_dir,
                ..
            } => Plane::try_new(*origin, *u_dir, *v_dir)
                .map(Surface::Plane)
                .map_err(|_| BlendError::Degenerate("invalid chamfer plane frame".to_string())),
        }
    }
}

#[derive(Debug, Clone)]
struct BuiltEdge {
    id: EdgeId,
    start_k: VertexKey,
    end_k: VertexKey,
    curve: Curve3,
    range: (f64, f64),
}

impl BuiltEdge {
    fn point_at(&self, t: f64) -> Result<Point3<f64>, BlendError> {
        self.curve.point(t).map_err(|_| BlendError::Missing)
    }
}

#[derive(Debug, Clone, Copy)]
struct DirectedSeg {
    edge: EdgeId,
    from: VertexKey,
    to: VertexKey,
}

fn match_tol(t: &Tolerances, scale: f64) -> f64 {
    (t.linear * 10.0).max(scale * 1.0e-9).max(1.0e-12)
}

fn scale_of(body: &Body) -> f64 {
    let mut lo = Vector3::repeat(f64::INFINITY);
    let mut hi = Vector3::repeat(f64::NEG_INFINITY);
    for i in 0..body.topo().len_vertices() {
        if let Ok(p) = body.point(VertexId(i as u32)) {
            lo = lo.inf(&p.coords);
            hi = hi.sup(&p.coords);
        }
    }
    if lo.iter().any(|v| !v.is_finite()) || hi.iter().any(|v| !v.is_finite()) {
        1.0
    } else {
        (hi - lo).norm().max(1.0)
    }
}

fn directed_vertices(start: VertexId, end: VertexId, sense: Sense) -> (VertexId, VertexId) {
    if sense.is_forward() {
        (start, end)
    } else {
        (end, start)
    }
}

#[derive(Debug, Clone, Copy)]
enum RimBlend {
    Fillet { radius: f64 },
    Chamfer { wall: f64, cap: f64 },
}

#[derive(Debug, Clone, Copy)]
struct RevolvedWall {
    radius_bottom: f64,
    radius_top: f64,
    height: f64,
}

impl RevolvedWall {
    fn tan_alpha(self) -> f64 {
        (self.radius_top - self.radius_bottom) / self.height
    }

    fn sin_cos_alpha(self) -> (f64, f64) {
        let rise = self.radius_top - self.radius_bottom;
        let slant = (rise * rise + self.height * self.height).sqrt();
        (rise / slant, self.height / slant)
    }

    fn radius_at(self, z: f64) -> f64 {
        self.radius_bottom + self.tan_alpha() * z
    }

    fn scale(self) -> f64 {
        self.radius_bottom
            .max(self.radius_top)
            .max(self.height)
            .max(1.0)
    }
}

enum RevolvedSupport {
    Cylinder(Cylinder),
    Cone(Cone),
}

impl RevolvedSupport {
    fn axis(&self) -> Vector3<f64> {
        match self {
            Self::Cylinder(cylinder) => cylinder.axis(),
            Self::Cone(cone) => cone.axis(),
        }
    }

    fn axis_origin(&self) -> Point3<f64> {
        match self {
            Self::Cylinder(cylinder) => cylinder.origin(),
            Self::Cone(cone) => cone.apex(),
        }
    }

    fn x_dir(&self) -> Vector3<f64> {
        match self {
            Self::Cylinder(cylinder) => cylinder.x_dir(),
            Self::Cone(cone) => cone.x_dir(),
        }
    }

    fn expected_radius(&self, axial: f64, tol: f64) -> Option<f64> {
        match self {
            Self::Cylinder(cylinder) => Some(cylinder.radius()),
            Self::Cone(cone) => {
                if cone.semi_angle() <= 0.0 {
                    return None;
                }
                let expected = axial * ocad_math::deterministic::tan(cone.semi_angle());
                (expected.is_finite() && expected > tol).then_some(expected)
            }
        }
    }
}

struct RimSection {
    origin: Point3<f64>,
    wall_dir: Vector3<f64>,
    cap_dir: Vector3<f64>,
    wall_normal: Vector3<f64>,
    cap_normal: Vector3<f64>,
    convex: bool,
}

fn rim_section(wall: RevolvedWall, top: bool) -> RimSection {
    let (sin_a, cos_a) = wall.sin_cos_alpha();
    let x = Vector3::new(1.0, 0.0, 0.0);
    let z = Vector3::new(0.0, 0.0, 1.0);
    let wall_normal = cos_a * x - sin_a * z;
    if top {
        RimSection {
            origin: Point3::new(wall.radius_top, 0.0, wall.height),
            wall_dir: -sin_a * x - cos_a * z,
            cap_dir: -x,
            wall_normal,
            cap_normal: z,
            convex: true,
        }
    } else {
        RimSection {
            origin: Point3::new(wall.radius_bottom, 0.0, 0.0),
            wall_dir: sin_a * x + cos_a * z,
            cap_dir: -x,
            wall_normal,
            cap_normal: -z,
            convex: true,
        }
    }
}

fn blend_dispatch(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Body, BlendError> {
    if let Some(result) = try_blend_revolved_rims(body, edges, spec, t)? {
        return Ok(result);
    }
    if let Some(result) = try_blend_revolved_sector_rims(body, edges, spec, t)? {
        return Ok(result);
    }
    if let Some(result) = try_blend_revolved_sector_apex_rim(body, edges, spec, t)? {
        return Ok(result);
    }
    if let Some(result) = try_blend_revolved_sector_profile_rims(body, edges, spec, t)? {
        return Ok(result);
    }
    if let Some(result) = try_blend_developable_line(body, edges, spec, t, false)? {
        return Ok(result);
    }
    if let Some(result) = try_blend_apex_cone_rim(body, edges, spec, t)? {
        return Ok(result);
    }
    if let Some(result) = try_blend_plane_revolved_rims(body, edges, spec, t)? {
        return Ok(result);
    }
    if let Some(result) = try_blend_plane_sphere_rim(body, edges, spec, t)? {
        return Ok(result);
    }
    if let Some(result) = try_blend_plane_torus_rims(body, edges, spec, t)? {
        return Ok(result);
    }
    if let Some(result) = try_blend_torus_revolved_rim(body, edges, spec, t)? {
        return Ok(result);
    }
    if let Some(result) = try_blend_torus_sphere_rim(body, edges, spec, t)? {
        return Ok(result);
    }
    if let Some(result) = try_blend_revolved_pair_rims(body, edges, spec, t)? {
        return Ok(result);
    }
    if let Some(result) = try_blend_sphere_revolved_rim(body, edges, spec, t)? {
        return Ok(result);
    }
    if let Some(result) = try_blend_sphere_sphere_rim(body, edges, spec, t)? {
        return Ok(result);
    }
    if let Some(result) = try_blend_trihedral_corner(body, edges, spec, t)? {
        return Ok(result);
    }
    if let Some(result) = try_blend_open_circle_torus(body, edges, spec, t)? {
        return Ok(result);
    }
    if let Some(result) = try_blend_open_curved_edge(body, edges, spec, t)? {
        return Ok(result);
    }
    if let Some(result) = try_blend_closed_curved_rim(body, edges, spec, t)? {
        return Ok(result);
    }
    let all_planar = body.topo().len_solids() == 1
        && body.solid_faces(SolidId(0)).is_ok_and(|faces| {
            faces.iter().all(|use_| {
                body.face(use_.face)
                    .is_ok_and(|geometry| matches!(geometry.surface, Surface::Plane(_)))
            })
        });
    if all_planar {
        if let Ok(Some(result)) = try_blend_developable_line(body, edges, spec, t, true) {
            return Ok(result);
        }
        return blend_planar(body, edges, spec, t);
    }
    blend_planar(body, edges, spec, t)
}

#[derive(Debug, Clone)]
struct RevolvedCap {
    face: FaceId,
    edge: EdgeId,
    axial: f64,
    radius: f64,
}

#[derive(Debug, Clone, Copy)]
struct RevolvedBoundary {
    edge: EdgeId,
    z: f64,
    radius: f64,
}

struct ParsedRevolved {
    wall: RevolvedWall,
    low_axial: f64,
    low_cap_face: FaceId,
    top_cap_face: FaceId,
    low_plain_edge: Option<EdgeId>,
    top_plain_edge: Option<EdgeId>,
    existing_bottom: Option<RimBlend>,
    existing_top: Option<RimBlend>,
}

struct RevolvedParseCtx<'a> {
    body: &'a Body,
    wall: RevolvedWall,
    low_axial: f64,
    axis: Vector3<f64>,
    axis_origin: Point3<f64>,
    wall_face: FaceId,
    cap_faces: &'a [FaceId],
    wall_circles: &'a [RevolvedBoundary],
    edge_faces: &'a BTreeMap<EdgeId, BTreeSet<FaceId>>,
    tol: f64,
}

impl RevolvedParseCtx<'_> {
    fn parse_side(
        &self,
        cap: &RevolvedCap,
        top: bool,
    ) -> Option<(RevolvedBoundary, Option<EdgeId>, Option<RimBlend>)> {
        let rim_z = if top { self.wall.height } else { 0.0 };
        let original_radius = self.wall.radius_at(rim_z);
        if cap.radius <= self.tol || cap.radius > original_radius + self.tol {
            return None;
        }
        if let Some(&boundary) = self
            .wall_circles
            .iter()
            .find(|boundary| boundary.edge == cap.edge)
        {
            if (boundary.z - rim_z).abs() > self.tol
                || (boundary.radius - cap.radius).abs() > self.tol
                || (cap.radius - original_radius).abs() > self.tol
            {
                return None;
            }
            return Some((boundary, Some(cap.edge), None));
        }
        if cap.radius >= original_radius - self.tol {
            return None;
        }
        let adjacent = self.edge_faces.get(&cap.edge)?;
        if adjacent.len() != 2 || !adjacent.contains(&cap.face) {
            return None;
        }
        let band_face = *adjacent.iter().find(|&&face| face != cap.face)?;
        if band_face == self.wall_face || self.cap_faces.contains(&band_face) {
            return None;
        }
        let band_loops = self.body.topo().face_loops(band_face)?;
        if band_loops.len() != 1 {
            return None;
        }
        let band_uses = &band_loops[0].uses;
        if band_uses.len() != 4 {
            return None;
        }
        let mut counts: BTreeMap<EdgeId, usize> = BTreeMap::new();
        for edge_use in band_uses {
            *counts.entry(edge_use.edge).or_default() += 1;
        }
        if counts.len() != 3 {
            return None;
        }
        let mut band_circles = Vec::new();
        let mut seam_seen = false;
        for (&edge, &count) in &counts {
            let geometry = self.body.edge(edge).ok()?;
            match &geometry.curve {
                Curve3::Circle(_) if count == 1 => band_circles.push(edge),
                Curve3::Line(_) | Curve3::Circle(_) if count == 2 => {
                    if seam_seen {
                        return None;
                    }
                    seam_seen = true;
                }
                _ => return None,
            }
        }
        if band_circles.len() != 2 || !seam_seen || !band_circles.contains(&cap.edge) {
            return None;
        }
        let wall_edge = *band_circles.iter().find(|&&edge| edge != cap.edge)?;
        let boundary = *self
            .wall_circles
            .iter()
            .find(|boundary| boundary.edge == wall_edge)?;
        if boundary.z <= self.tol || boundary.z >= self.wall.height - self.tol {
            return None;
        }
        let (sin_a, cos_a) = self.wall.sin_cos_alpha();
        let band_geometry = self.body.face(band_face).ok()?;
        let existing = match &band_geometry.surface {
            Surface::Torus(torus) => {
                let radius = torus.minor_radius();
                if !radius.is_finite() || radius <= self.tol {
                    return None;
                }
                let expected_cap_radius = if top {
                    self.wall.radius_top - radius * (1.0 + sin_a) / cos_a
                } else {
                    self.wall.radius_bottom - radius * (1.0 - sin_a) / cos_a
                };
                if expected_cap_radius <= self.tol
                    || (cap.radius - expected_cap_radius).abs() > self.tol
                {
                    return None;
                }
                let expected_center_z = if top {
                    self.wall.height - radius
                } else {
                    radius
                };
                let expected_center =
                    self.axis_origin + self.axis * (self.low_axial + expected_center_z);
                let expected_wall = if top {
                    (
                        self.wall.height - radius * (1.0 + sin_a),
                        expected_cap_radius + radius * cos_a,
                    )
                } else {
                    (radius * (1.0 - sin_a), expected_cap_radius + radius * cos_a)
                };
                let center_tol = 10.0 * self.tol.max(1.0e-9);
                if (torus.center() - expected_center).norm() > center_tol
                    || (torus.major_radius() - expected_cap_radius).abs() > center_tol
                    || torus.z_dir().dot(&self.axis).abs() < 1.0 - 1.0e-7
                    || (boundary.z - expected_wall.0).abs() > self.tol
                    || (boundary.radius - expected_wall.1).abs() > self.tol
                {
                    return None;
                }
                RimBlend::Fillet { radius }
            }
            Surface::Cone(_) | Surface::Cylinder(_) => {
                let cap_distance = original_radius - cap.radius;
                if cap_distance <= self.tol {
                    return None;
                }
                let dz_wall = boundary.z - rim_z;
                let dr_wall = boundary.radius - original_radius;
                let wall_distance = (dz_wall * dz_wall + dr_wall * dr_wall).sqrt();
                if !wall_distance.is_finite() || wall_distance <= self.tol {
                    return None;
                }
                let (expected_dz, expected_dr) = if top {
                    (-cos_a, -sin_a)
                } else {
                    (cos_a, sin_a)
                };
                if (dz_wall / wall_distance - expected_dz).abs() > 1.0e-6
                    || (dr_wall / wall_distance - expected_dr).abs() > 1.0e-6
                {
                    return None;
                }
                let (z_low, r_low, z_high, r_high) = if top {
                    (boundary.z, boundary.radius, rim_z, cap.radius)
                } else {
                    (rim_z, cap.radius, boundary.z, boundary.radius)
                };
                let dz = z_high - z_low;
                let dr = r_high - r_low;
                if !dz.is_finite() || dz <= self.tol {
                    return None;
                }
                match &band_geometry.surface {
                    Surface::Cylinder(cylinder) => {
                        if dr.abs() > self.tol {
                            return None;
                        }
                        let radius = 0.5 * (r_low + r_high);
                        if (cylinder.radius() - radius).abs() > self.tol
                            || cylinder.axis().dot(&self.axis).abs() < 1.0 - 1.0e-7
                        {
                            return None;
                        }
                        let relative = cylinder.origin() - self.axis_origin;
                        let radial = relative - self.axis * relative.dot(&self.axis);
                        if radial.norm() > self.tol {
                            return None;
                        }
                    }
                    Surface::Cone(cone) => {
                        if dr.abs() <= self.tol {
                            return None;
                        }
                        let (apex_z, axis_sign, semi_angle) = if dr > 0.0 {
                            (
                                z_low - r_low * dz / dr,
                                1.0,
                                ocad_math::deterministic::atan2(dr, dz),
                            )
                        } else {
                            (
                                z_low + r_low * dz / (-dr),
                                -1.0,
                                ocad_math::deterministic::atan2(-dr, dz),
                            )
                        };
                        let expected_apex =
                            self.axis_origin + self.axis * (self.low_axial + apex_z);
                        let expected_axis = if axis_sign > 0.0 {
                            self.axis
                        } else {
                            -self.axis
                        };
                        let center_tol = 10.0 * self.tol.max(1.0e-9);
                        if (cone.apex() - expected_apex).norm() > center_tol
                            || cone.axis().dot(&expected_axis) < 1.0 - 1.0e-7
                            || (cone.semi_angle() - semi_angle).abs() > 1.0e-6
                        {
                            return None;
                        }
                    }
                    _ => return None,
                }
                RimBlend::Chamfer {
                    wall: wall_distance,
                    cap: cap_distance,
                }
            }
            _ => return None,
        };
        Some((boundary, None, Some(existing)))
    }
}

fn parse_revolved_body(
    body: &Body,
    wall_face: FaceId,
    support: &RevolvedSupport,
    cap_faces: &[FaceId],
    edge_faces: &BTreeMap<EdgeId, BTreeSet<FaceId>>,
    tol: f64,
) -> Option<ParsedRevolved> {
    let axis = support.axis();
    let axis_origin = support.axis_origin();
    let mut caps = Vec::with_capacity(2);
    for &cap_face in cap_faces {
        let geometry = body.face(cap_face).ok()?;
        let Surface::Plane(plane) = &geometry.surface else {
            return None;
        };
        if plane.normal().dot(&axis).abs() < 1.0 - 1.0e-7 {
            return None;
        }
        let loops = body.topo().face_loops(cap_face)?;
        if loops.len() != 1 || loops[0].uses.len() != 1 {
            return None;
        }
        let edge = loops[0].uses[0].edge;
        let edge_geometry = body.edge(edge).ok()?;
        let Curve3::Circle(circle) = &edge_geometry.curve else {
            return None;
        };
        let start = body.topo().edge_start(edge)?;
        let end = body.topo().edge_end(edge)?;
        if start != end
            || ((edge_geometry.range.1 - edge_geometry.range.0) - std::f64::consts::TAU).abs()
                > 1.0e-6
        {
            return None;
        }
        let relative = circle.center() - axis_origin;
        let axial = relative.dot(&axis);
        let radial = relative - axis * axial;
        if radial.norm() > tol
            || circle.normal().dot(&axis).abs() < 1.0 - 1.0e-7
            || (circle.center() - plane.origin())
                .dot(&plane.normal())
                .abs()
                > tol
        {
            return None;
        }
        caps.push(RevolvedCap {
            face: cap_face,
            edge,
            axial,
            radius: circle.radius(),
        });
    }
    if caps.len() != 2 {
        return None;
    }
    caps.sort_by(|a, b| a.axial.total_cmp(&b.axial));
    let height = caps[1].axial - caps[0].axial;
    if !height.is_finite() || height <= tol {
        return None;
    }
    let radius_bottom = support.expected_radius(caps[0].axial, tol)?;
    let radius_top = support.expected_radius(caps[1].axial, tol)?;
    if radius_bottom <= tol || radius_top <= tol || radius_top + tol < radius_bottom {
        return None;
    }
    let (radius_bottom, radius_top) = if (radius_top - radius_bottom).abs() <= tol {
        let radius = 0.5 * (radius_bottom + radius_top);
        (radius, radius)
    } else {
        (radius_bottom, radius_top)
    };
    let wall = RevolvedWall {
        radius_bottom,
        radius_top,
        height,
    };
    let wall_loops = body.topo().face_loops(wall_face)?;
    if wall_loops.len() != 1 {
        return None;
    }
    let uses = &wall_loops[0].uses;
    if uses.len() != 4 {
        return None;
    }
    let mut counts: BTreeMap<EdgeId, usize> = BTreeMap::new();
    for edge_use in uses {
        *counts.entry(edge_use.edge).or_default() += 1;
    }
    if counts.len() != 3 {
        return None;
    }
    let low_axial = caps[0].axial;
    let mut wall_circles = Vec::new();
    let mut seam_seen = false;
    for (&edge, &count) in &counts {
        let geometry = body.edge(edge).ok()?;
        match &geometry.curve {
            Curve3::Circle(circle) => {
                if count != 1 {
                    return None;
                }
                let start = body.topo().edge_start(edge)?;
                let end = body.topo().edge_end(edge)?;
                if start != end
                    || ((geometry.range.1 - geometry.range.0) - std::f64::consts::TAU).abs()
                        > 1.0e-6
                {
                    return None;
                }
                let relative = circle.center() - axis_origin;
                let axial = relative.dot(&axis);
                let radial = relative - axis * axial;
                if radial.norm() > tol || circle.normal().dot(&axis).abs() < 1.0 - 1.0e-7 {
                    return None;
                }
                let z = axial - low_axial;
                if (circle.radius() - wall.radius_at(z)).abs() > tol {
                    return None;
                }
                wall_circles.push(RevolvedBoundary {
                    edge,
                    z,
                    radius: circle.radius(),
                });
            }
            Curve3::Line(_) => {
                if count != 2 || seam_seen {
                    return None;
                }
                seam_seen = true;
            }
            _ => return None,
        }
    }
    if wall_circles.len() != 2 || !seam_seen {
        return None;
    }
    wall_circles.sort_by(|a, b| a.z.total_cmp(&b.z));
    if wall_circles[0].z < -tol
        || wall_circles[1].z > height + tol
        || wall_circles[1].z - wall_circles[0].z <= tol
    {
        return None;
    }
    let ctx = RevolvedParseCtx {
        body,
        wall,
        low_axial,
        axis,
        axis_origin,
        wall_face,
        cap_faces,
        wall_circles: &wall_circles,
        edge_faces,
        tol,
    };
    let (low_boundary, low_plain, existing_bottom) = ctx.parse_side(&caps[0], false)?;
    let (top_boundary, top_plain, existing_top) = ctx.parse_side(&caps[1], true)?;
    if low_boundary.edge != wall_circles[0].edge
        || top_boundary.edge != wall_circles[1].edge
        || low_boundary.z >= top_boundary.z
    {
        return None;
    }
    let band_count = usize::from(existing_bottom.is_some()) + usize::from(existing_top.is_some());
    if body.topo().len_faces() != 3 + band_count {
        return None;
    }
    Some(ParsedRevolved {
        wall,
        low_axial,
        low_cap_face: caps[0].face,
        top_cap_face: caps[1].face,
        low_plain_edge: low_plain,
        top_plain_edge: top_plain,
        existing_bottom,
        existing_top,
    })
}

fn try_blend_revolved_rims(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.is_empty()
        || body.topo().len_solids() != 1
        || body.topo().len_shells() != 1
        || !(3..=5).contains(&body.topo().len_faces())
    {
        return Ok(None);
    }
    let solid = body.solid(SolidId(0)).map_err(|_| BlendError::Missing)?;
    if !solid.voids.is_empty() {
        return Ok(None);
    }
    let shell_faces = body
        .solid_faces(SolidId(0))
        .map_err(|_| BlendError::Missing)?;
    let mut cap_faces = Vec::new();
    let mut candidates = Vec::new();
    for use_ in shell_faces {
        let geometry = body.face(use_.face).map_err(|_| BlendError::Missing)?;
        match &geometry.surface {
            Surface::Plane(_) => cap_faces.push(use_.face),
            Surface::Cylinder(cylinder) => {
                candidates.push((use_.face, RevolvedSupport::Cylinder(cylinder.clone())))
            }
            Surface::Cone(cone) => {
                candidates.push((use_.face, RevolvedSupport::Cone(cone.clone())))
            }
            Surface::Torus(_) => {}
            _ => return Ok(None),
        }
    }
    if cap_faces.len() != 2 || candidates.is_empty() {
        return Ok(None);
    }
    let mut edge_faces: BTreeMap<EdgeId, BTreeSet<FaceId>> = BTreeMap::new();
    for use_ in shell_faces {
        let loops = body
            .topo()
            .face_loops(use_.face)
            .ok_or(BlendError::Missing)?;
        for loop_ in loops {
            for edge_use in &loop_.uses {
                edge_faces
                    .entry(edge_use.edge)
                    .or_default()
                    .insert(use_.face);
            }
        }
    }
    if edge_faces.len() != body.topo().len_edges() {
        return Ok(None);
    }
    for &edge in &selected {
        if !edge_faces.contains_key(&edge) {
            return Err(BlendError::Missing);
        }
    }
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let mut selection_error = None;
    for (wall_face, support) in candidates {
        let Some(parsed) =
            parse_revolved_body(body, wall_face, &support, &cap_faces, &edge_faces, tol)
        else {
            continue;
        };
        let mut bottom_selected = false;
        let mut top_selected = false;
        let mut valid_selection = true;
        for &edge in &selected {
            if parsed.low_plain_edge == Some(edge) {
                bottom_selected = true;
            } else if parsed.top_plain_edge == Some(edge) {
                top_selected = true;
            } else {
                valid_selection = false;
                selection_error = Some(BlendError::Unsupported(
                    "only unblended revolved rim edges are blended in this class".to_string(),
                ));
                break;
            }
        }
        if !valid_selection || (!bottom_selected && !top_selected) {
            continue;
        }
        let bottom_section = rim_section(parsed.wall, false);
        let top_section = rim_section(parsed.wall, true);
        let mut bottom_blend = parsed.existing_bottom;
        if bottom_selected {
            let (wall_distance, cap_distance) =
                rim_distances(spec, wall_face, parsed.low_cap_face, &bottom_section, tol)?;
            bottom_blend = Some(if matches!(spec, BlendSpec::Fillet { .. }) {
                RimBlend::Fillet {
                    radius: wall_distance,
                }
            } else {
                RimBlend::Chamfer {
                    wall: wall_distance,
                    cap: cap_distance,
                }
            });
        }
        let mut top_blend = parsed.existing_top;
        if top_selected {
            let (wall_distance, cap_distance) =
                rim_distances(spec, wall_face, parsed.top_cap_face, &top_section, tol)?;
            top_blend = Some(if matches!(spec, BlendSpec::Fillet { .. }) {
                RimBlend::Fillet {
                    radius: wall_distance,
                }
            } else {
                RimBlend::Chamfer {
                    wall: wall_distance,
                    cap: cap_distance,
                }
            });
        }
        let canonical = build_revolved_rim_blend(parsed.wall, bottom_blend, top_blend, t)?;
        let axis = support.axis();
        let x_dir = support
            .x_dir()
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate revolved wall frame".to_string()))?;
        let y_dir = axis
            .cross(&x_dir)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate revolved wall frame".to_string()))?;
        let rotation = nalgebra::Matrix3::from_columns(&[x_dir, y_dir, axis]);
        let bottom_center = support.axis_origin() + axis * parsed.low_axial;
        let transform = ocad_math::Rigid3::new(rotation, bottom_center.coords);
        let result = ocad_build::transformed_body(&canonical, &transform);
        validate_result_like(&result, body, t)?;
        return Ok(Some(result));
    }
    if let Some(error) = selection_error {
        return Err(error);
    }
    Ok(None)
}

fn try_blend_apex_cone_rim(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.is_empty()
        || body.topo().len_solids() != 1
        || body.topo().len_shells() != 1
        || body.topo().len_faces() != 2
        || body.topo().len_edges() != 3
    {
        return Ok(None);
    }
    let solid = body.solid(SolidId(0)).map_err(|_| BlendError::Missing)?;
    if !solid.voids.is_empty() {
        return Ok(None);
    }
    let shell_faces = body
        .solid_faces(SolidId(0))
        .map_err(|_| BlendError::Missing)?;
    let mut wall_face = None;
    let mut wall_cone = None;
    let mut cap_face = None;
    for use_ in shell_faces {
        let geometry = body.face(use_.face).map_err(|_| BlendError::Missing)?;
        match &geometry.surface {
            Surface::Cone(cone) => {
                if wall_face.is_some() {
                    return Ok(None);
                }
                wall_face = Some(use_.face);
                wall_cone = Some(cone.clone());
            }
            Surface::Plane(_) => {
                if cap_face.is_some() {
                    return Ok(None);
                }
                cap_face = Some(use_.face);
            }
            _ => return Ok(None),
        }
    }
    let (Some(wall_face), Some(cone), Some(cap_face)) = (wall_face, wall_cone, cap_face) else {
        return Ok(None);
    };
    if cone.semi_angle() <= 0.0 {
        return Ok(None);
    }
    let axis = cone.axis();
    let apex = cone.apex();
    let tangent = ocad_math::deterministic::tan(cone.semi_angle());
    if !tangent.is_finite() || tangent <= 0.0 {
        return Ok(None);
    }
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let mut edge_faces: BTreeMap<EdgeId, BTreeSet<FaceId>> = BTreeMap::new();
    for use_ in shell_faces {
        let loops = body
            .topo()
            .face_loops(use_.face)
            .ok_or(BlendError::Missing)?;
        for loop_ in loops {
            for edge_use in &loop_.uses {
                edge_faces
                    .entry(edge_use.edge)
                    .or_default()
                    .insert(use_.face);
            }
        }
    }
    if edge_faces.len() != body.topo().len_edges() {
        return Ok(None);
    }
    for &edge in &selected {
        if !edge_faces.contains_key(&edge) {
            return Err(BlendError::Missing);
        }
    }
    let wall_loops = body
        .topo()
        .face_loops(wall_face)
        .ok_or(BlendError::Missing)?;
    if wall_loops.len() != 1 || wall_loops[0].uses.len() != 4 {
        return Ok(None);
    }
    let mut counts: BTreeMap<EdgeId, usize> = BTreeMap::new();
    for edge_use in &wall_loops[0].uses {
        *counts.entry(edge_use.edge).or_default() += 1;
    }
    if counts.len() != 3 {
        return Ok(None);
    }
    let mut rim_edge = None;
    let mut rim_center = None;
    let mut rim_radius = 0.0;
    let mut rim_axial = 0.0;
    let mut apex_vertex = None;
    let mut seam_edge = None;
    for (&edge, &count) in &counts {
        let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
        if geometry.degenerated {
            if count != 1 || apex_vertex.is_some() {
                return Ok(None);
            }
            let vertex = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
            let end = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
            if vertex != end
                || (body.point(vertex).map_err(|_| BlendError::Missing)? - apex).norm() > tol
            {
                return Ok(None);
            }
            apex_vertex = Some(vertex);
            continue;
        }
        match &geometry.curve {
            Curve3::Circle(circle) => {
                if count != 1 || rim_edge.is_some() {
                    return Ok(None);
                }
                let start = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
                let end = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
                if start != end
                    || ((geometry.range.1 - geometry.range.0) - std::f64::consts::TAU).abs()
                        > 1.0e-6
                {
                    return Ok(None);
                }
                let relative = circle.center() - apex;
                let axial = relative.dot(&axis);
                let radial = relative - axis * axial;
                let expected_radius = axial * tangent;
                if axial <= tol
                    || radial.norm() > tol
                    || expected_radius <= tol
                    || (circle.radius() - expected_radius).abs() > tol
                    || circle.normal().dot(&axis).abs() < 1.0 - 1.0e-7
                {
                    return Ok(None);
                }
                rim_edge = Some(edge);
                rim_center = Some(circle.center());
                rim_radius = expected_radius;
                rim_axial = axial;
            }
            Curve3::Line(_) => {
                if count != 2 || seam_edge.is_some() {
                    return Ok(None);
                }
                seam_edge = Some(edge);
            }
            _ => return Ok(None),
        }
    }
    let (Some(rim_edge), Some(center), Some(apex_vertex), Some(seam_edge)) =
        (rim_edge, rim_center, apex_vertex, seam_edge)
    else {
        return Ok(None);
    };
    let rim_vertex = body
        .topo()
        .edge_start(rim_edge)
        .ok_or(BlendError::Missing)?;
    let seam_start = body
        .topo()
        .edge_start(seam_edge)
        .ok_or(BlendError::Missing)?;
    let seam_end = body.topo().edge_end(seam_edge).ok_or(BlendError::Missing)?;
    if !((seam_start == rim_vertex && seam_end == apex_vertex)
        || (seam_start == apex_vertex && seam_end == rim_vertex))
    {
        return Ok(None);
    }
    let adjacent = edge_faces.get(&rim_edge).ok_or(BlendError::Missing)?;
    if adjacent.len() != 2 || !adjacent.contains(&wall_face) || !adjacent.contains(&cap_face) {
        return Ok(None);
    }
    let cap_geometry = body.face(cap_face).map_err(|_| BlendError::Missing)?;
    let Surface::Plane(plane) = &cap_geometry.surface else {
        return Ok(None);
    };
    if plane.normal().dot(&axis).abs() < 1.0 - 1.0e-7
        || (center - plane.origin()).dot(&plane.normal()).abs() > tol
    {
        return Ok(None);
    }
    let cap_loops = body
        .topo()
        .face_loops(cap_face)
        .ok_or(BlendError::Missing)?;
    if cap_loops.len() != 1 || cap_loops[0].uses.len() != 1 || cap_loops[0].uses[0].edge != rim_edge
    {
        return Ok(None);
    }
    for &edge in &selected {
        if edge != rim_edge {
            return Err(BlendError::Unsupported(
                "only the base rim edge of an apex cone is blended in this class".to_string(),
            ));
        }
    }
    let wall = RevolvedWall {
        radius_bottom: 0.0,
        radius_top: rim_radius,
        height: rim_axial,
    };
    let section = rim_section(wall, true);
    let (wall_distance, cap_distance) = rim_distances(spec, wall_face, cap_face, &section, tol)?;
    let blend = if matches!(spec, BlendSpec::Fillet { .. }) {
        RimBlend::Fillet {
            radius: wall_distance,
        }
    } else {
        RimBlend::Chamfer {
            wall: wall_distance,
            cap: cap_distance,
        }
    };
    let canonical = build_apex_cone_rim_blend(wall, blend, t)?;
    let x_dir = cone
        .x_dir()
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate apex cone frame".to_string()))?;
    let y_dir = axis
        .cross(&x_dir)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate apex cone frame".to_string()))?;
    let rotation = nalgebra::Matrix3::from_columns(&[x_dir, y_dir, axis]);
    let transform = ocad_math::Rigid3::new(rotation, apex.coords);
    let result = ocad_build::transformed_body(&canonical, &transform);
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

fn build_apex_cone_rim_blend(
    wall: RevolvedWall,
    blend: RimBlend,
    t: &Tolerances,
) -> Result<Body, BlendError> {
    let height = wall.height;
    let radius_top = wall.radius_top;
    let tol = match_tol(t, wall.scale());
    let (sin_a, cos_a) = wall.sin_cos_alpha();
    let alpha = ocad_math::deterministic::atan2(radius_top, height);
    let (r_cap_top, z_wall_top, r_wall_top) = match blend {
        RimBlend::Fillet { radius: r } => {
            let r_cap = radius_top - r * (1.0 + sin_a) / cos_a;
            let z_wall = height - r * (1.0 + sin_a);
            (r_cap, z_wall, r_cap + r * cos_a)
        }
        RimBlend::Chamfer { wall: wall_d, cap } => (
            radius_top - cap,
            height - wall_d * cos_a,
            radius_top - wall_d * sin_a,
        ),
    };
    if !(r_cap_top > tol && r_wall_top > tol) {
        return Err(BlendError::InvalidInput(
            "the blend size does not fit the apex cone end radius".to_string(),
        ));
    }
    if z_wall_top <= tol || height - z_wall_top <= tol {
        return Err(BlendError::InvalidInput(
            "the blend size leaves no apex cone wall".to_string(),
        ));
    }
    if (r_wall_top - wall.radius_at(z_wall_top)).abs() > tol {
        return Err(BlendError::Degenerate(
            "a blend contact left the apex cone wall".to_string(),
        ));
    }
    let x = Vector3::new(1.0, 0.0, 0.0);
    let y = Vector3::new(0.0, 1.0, 0.0);
    let z = Vector3::new(0.0, 0.0, 1.0);
    let mut b = BodyBuilder::new();
    let v_apex = b.add_vertex(Point3::origin());
    let v_wt = b.add_vertex(Point3::new(r_wall_top, 0.0, z_wall_top));
    let v_tcap = b.add_vertex(Point3::new(r_cap_top, 0.0, height));
    let add_circle = |b: &mut BodyBuilder,
                      center_z: f64,
                      r: f64,
                      vertex: VertexId|
     -> Result<EdgeId, BlendError> {
        let circle = Circle3::try_new(Point3::new(0.0, 0.0, center_z), x, y, r)
            .map_err(|_| BlendError::Degenerate("degenerate apex blend circle".to_string()))?;
        b.add_edge(
            Curve3::Circle(circle),
            (0.0, std::f64::consts::TAU),
            vertex,
            vertex,
            t,
        )
        .map_err(map_build_error)
    };
    let e_wt = add_circle(&mut b, z_wall_top, r_wall_top, v_wt)?;
    let e_tcap = add_circle(&mut b, height, r_cap_top, v_tcap)?;
    let e_apex = b.add_degenerated_edge(v_apex, t).map_err(map_build_error)?;
    let p_apex = Point3::origin();
    let p_wt = Point3::new(r_wall_top, 0.0, z_wall_top);
    let wall_delta = p_wt - p_apex;
    let wall_length = wall_delta.norm();
    if wall_length <= tol || !wall_length.is_finite() {
        return Err(BlendError::Degenerate(
            "apex cone seam has no length".to_string(),
        ));
    }
    let wall_line = Line3::try_new(p_apex, wall_delta / wall_length)
        .map_err(|_| BlendError::Degenerate("degenerate apex cone seam".to_string()))?;
    let e_wall_seam = b
        .add_edge(Curve3::Line(wall_line), (0.0, wall_length), v_apex, v_wt, t)
        .map_err(map_build_error)?;
    let (surface, seam) = match blend {
        RimBlend::Fillet { radius: r } => {
            let center_z = height - r;
            let torus = Torus::try_new(Point3::new(0.0, 0.0, center_z), x, y, z, r_cap_top, r)
                .map_err(|_| BlendError::Degenerate("degenerate rim fillet torus".to_string()))?;
            let seam_circle = Circle3::try_new(Point3::new(r_cap_top, 0.0, center_z), x, z, r)
                .map_err(|_| BlendError::Degenerate("degenerate rim fillet seam".to_string()))?;
            let seam = b
                .add_edge(
                    Curve3::Circle(seam_circle),
                    (
                        2.0 * std::f64::consts::PI - alpha,
                        2.5 * std::f64::consts::PI,
                    ),
                    v_wt,
                    v_tcap,
                    t,
                )
                .map_err(map_build_error)?;
            (Surface::Torus(torus), seam)
        }
        RimBlend::Chamfer { .. } => {
            let surface = revolved_linear_surface(z_wall_top, r_wall_top, height, r_cap_top, tol)?;
            let p_tcap = Point3::new(r_cap_top, 0.0, height);
            let delta = p_tcap - p_wt;
            let length = delta.norm();
            if length <= tol || !length.is_finite() {
                return Err(BlendError::Degenerate(
                    "a rim blend seam has no length".to_string(),
                ));
            }
            let line = Line3::try_new(p_wt, delta / length)
                .map_err(|_| BlendError::Degenerate("degenerate rim seam".to_string()))?;
            let seam = b
                .add_edge(Curve3::Line(line), (0.0, length), v_wt, v_tcap, t)
                .map_err(map_build_error)?;
            (surface, seam)
        }
    };
    let wall_surface = Cone::try_new(Point3::origin(), z, x, y, alpha)
        .map_err(|_| BlendError::Degenerate("degenerate apex cone wall".to_string()))?;
    let f_wall = b
        .add_face(
            Surface::Cone(wall_surface),
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: e_wt,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: e_wall_seam,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: e_apex,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: e_wall_seam,
                        sense: Sense::Forward,
                    },
                ],
            }],
            t,
        )
        .map_err(map_build_error)?;
    let f_band = b
        .add_face(
            surface,
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: e_tcap,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: seam,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: e_wt,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: seam,
                        sense: Sense::Forward,
                    },
                ],
            }],
            t,
        )
        .map_err(map_build_error)?;
    let top_plane = Plane::try_new(Point3::new(0.0, 0.0, height), x, y)
        .map_err(|_| BlendError::Degenerate("degenerate top cap plane".to_string()))?;
    let f_top = b
        .add_face(
            Surface::Plane(top_plane),
            true,
            vec![Loop {
                uses: vec![EdgeUse {
                    edge: e_tcap,
                    sense: Sense::Forward,
                }],
            }],
            t,
        )
        .map_err(map_build_error)?;
    let shell = b
        .add_shell(
            vec![f_wall, f_band, f_top]
                .into_iter()
                .map(|face| FaceUse {
                    face,
                    sense: Sense::Forward,
                })
                .collect(),
            t,
        )
        .map_err(map_build_error)?;
    b.add_solid(shell).map_err(map_build_error)?;

    Ok(b.build())
}

fn try_blend_plane_revolved_rims(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.is_empty() {
        return Ok(None);
    }
    if selected.len() == 1 {
        let Some(&edge) = selected.iter().next() else {
            return Ok(None);
        };
        return try_blend_plane_revolved_rim(body, &[edge], spec, t);
    }
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let mut sources = Vec::with_capacity(selected.len());
    for &edge in &selected {
        let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
        if geometry.degenerated {
            return Ok(None);
        }
        let Curve3::Circle(circle) = &geometry.curve else {
            return Ok(None);
        };
        let start = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
        let end = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
        if start != end
            || ((geometry.range.1 - geometry.range.0) - std::f64::consts::TAU).abs() > 1.0e-6
        {
            return Ok(None);
        }
        sources.push((
            circle.center(),
            circle.normal(),
            circle.radius(),
            body.point(start).map_err(|_| BlendError::Missing)?,
        ));
    }
    let first = *selected.iter().next().ok_or(BlendError::Missing)?;
    let Some(mut result) = try_blend_plane_revolved_rim(body, &[first], spec, t)? else {
        return Ok(None);
    };
    for &(center, normal, radius, start_point) in sources.iter().skip(1) {
        let Some(mapped) = find_rim_edge(&result, center, normal, radius, start_point, tol) else {
            return Err(BlendError::InvalidResult(
                "a selected rim was lost during the local rebuild".to_string(),
            ));
        };
        let Some(next) = try_blend_plane_revolved_rim(&result, &[mapped], spec, t)? else {
            return Err(BlendError::Unsupported(
                "not all selected edges are plane-revolved rims".to_string(),
            ));
        };
        result = next;
    }
    Ok(Some(result))
}

fn find_rim_edge(
    body: &Body,
    center: Point3<f64>,
    normal: Vector3<f64>,
    radius: f64,
    start_point: Point3<f64>,
    tol: f64,
) -> Option<EdgeId> {
    for i in 0..body.topo().len_edges() {
        let edge = EdgeId(i as u32);
        let Ok(geometry) = body.edge(edge) else {
            continue;
        };
        if geometry.degenerated {
            continue;
        }
        let Curve3::Circle(circle) = &geometry.curve else {
            continue;
        };
        if (circle.center() - center).norm() > tol
            || (circle.radius() - radius).abs() > tol
            || circle.normal().dot(&normal).abs() < 1.0 - 1.0e-7
        {
            continue;
        }
        let start = body.topo().edge_start(edge);
        let end = body.topo().edge_end(edge);
        let (Some(start), Some(end)) = (start, end) else {
            continue;
        };
        let (Ok(a), Ok(b)) = (body.point(start), body.point(end)) else {
            continue;
        };
        if (a - start_point).norm() <= tol || (b - start_point).norm() <= tol {
            return Some(edge);
        }
    }
    None
}
fn try_blend_plane_revolved_rim(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.len() != 1 || body.topo().len_solids() != 1 || body.topo().len_shells() != 1 {
        return Ok(None);
    }
    let Some(&edge) = selected.iter().next() else {
        return Ok(None);
    };
    let solid = body.solid(SolidId(0)).map_err(|_| BlendError::Missing)?;
    if !solid.voids.is_empty() {
        return Ok(None);
    }
    let shell = solid.shell;
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
    if geometry.degenerated {
        return Ok(None);
    }
    let Curve3::Circle(circle) = &geometry.curve else {
        return Ok(None);
    };
    let start = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
    let end = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
    if start != end
        || ((geometry.range.1 - geometry.range.0) - std::f64::consts::TAU).abs() > 1.0e-6
    {
        return Ok(None);
    }
    let rim_vertex = start;
    let incident = body
        .topo()
        .vertex_edges(rim_vertex)
        .ok_or(BlendError::Missing)?;
    if incident.len() != 2 || !incident.contains(&edge) {
        return Ok(None);
    }
    let mut edge_faces = Vec::new();
    for i in 0..body.topo().len_faces() {
        let face = FaceId(i as u32);
        let loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        let mut count = 0usize;
        for loop_ in loops {
            for edge_use in &loop_.uses {
                if edge_use.edge == edge {
                    count += 1;
                }
            }
        }
        if count > 0 {
            if count != 1 {
                return Ok(None);
            }
            edge_faces.push(face);
        }
    }
    if edge_faces.len() != 2 {
        return Ok(None);
    }
    let (plane_face, wall_face) = if matches!(
        &body
            .face(edge_faces[0])
            .map_err(|_| BlendError::Missing)?
            .surface,
        Surface::Plane(_)
    ) {
        (edge_faces[0], edge_faces[1])
    } else {
        (edge_faces[1], edge_faces[0])
    };
    let plane_geometry = body.face(plane_face).map_err(|_| BlendError::Missing)?;
    let Surface::Plane(plane) = &plane_geometry.surface else {
        return Ok(None);
    };
    let wall_geometry = body.face(wall_face).map_err(|_| BlendError::Missing)?;
    let support = match &wall_geometry.surface {
        Surface::Cylinder(cylinder) => RevolvedSupport::Cylinder(cylinder.clone()),
        Surface::Cone(cone) => {
            let semi = cone.semi_angle();
            if semi.abs() <= 1.0e-12 || semi.abs() >= std::f64::consts::FRAC_PI_2 - 1.0e-9 {
                return Ok(None);
            }
            let axis = if semi < 0.0 {
                -cone.axis()
            } else {
                cone.axis()
            };
            let Ok(normalized) =
                Cone::try_new(cone.apex(), axis, cone.x_dir(), cone.y_dir(), semi.abs())
            else {
                return Ok(None);
            };
            RevolvedSupport::Cone(normalized)
        }
        _ => return Ok(None),
    };
    let axis = support.axis();
    let center = circle.center();
    if circle.normal().dot(&axis).abs() < 1.0 - 1.0e-7
        || plane.normal().dot(&axis).abs() < 1.0 - 1.0e-7
    {
        return Ok(None);
    }
    let relative = center - support.axis_origin();
    let axial_center = relative.dot(&axis);
    let radial_offset = relative - axis * axial_center;
    let Some(expected_radius) = support.expected_radius(axial_center, tol) else {
        return Ok(None);
    };
    if radial_offset.norm() > tol
        || (circle.radius() - expected_radius).abs() > tol
        || (center - plane.origin()).dot(&plane.normal()).abs() > tol
    {
        return Ok(None);
    }
    let radius = circle.radius();
    let plane_loops = body
        .topo()
        .face_loops(plane_face)
        .ok_or(BlendError::Missing)?;
    let mut rim_loop_index = None;
    for (index, loop_) in plane_loops.iter().enumerate() {
        let uses = loop_
            .uses
            .iter()
            .filter(|edge_use| edge_use.edge == edge)
            .count();
        if uses > 0 {
            if uses != 1 || loop_.uses.len() != 1 || rim_loop_index.is_some() {
                return Ok(None);
            }
            rim_loop_index = Some(index);
        }
    }
    let Some(rim_loop_index) = rim_loop_index else {
        return Ok(None);
    };
    let loop_outer = plane_geometry
        .outer
        .get(rim_loop_index)
        .copied()
        .unwrap_or(rim_loop_index == 0);
    let top_sense = plane_loops[rim_loop_index].uses[0].sense;
    let wall_loops = body
        .topo()
        .face_loops(wall_face)
        .ok_or(BlendError::Missing)?;
    let mut rim_wall_loop = None;
    for loop_ in wall_loops {
        let uses = loop_
            .uses
            .iter()
            .filter(|edge_use| edge_use.edge == edge)
            .count();
        if uses == 0 {
            continue;
        }
        if uses != 1 || rim_wall_loop.is_some() {
            return Ok(None);
        }
        rim_wall_loop = Some(loop_);
    }
    let Some(wall_loop) = rim_wall_loop else {
        return Ok(None);
    };
    let mut counts: BTreeMap<EdgeId, usize> = BTreeMap::new();
    for edge_use in &wall_loop.uses {
        *counts.entry(edge_use.edge).or_default() += 1;
    }
    if counts.get(&edge).copied() != Some(1) {
        return Ok(None);
    }
    let mut seam_edge = None;
    for (&wall_edge, &count) in &counts {
        if wall_edge == edge {
            continue;
        }
        let wall_geometry = body.edge(wall_edge).map_err(|_| BlendError::Missing)?;
        match &wall_geometry.curve {
            Curve3::Line(_) if count == 2 => {
                if seam_edge.is_some() {
                    return Ok(None);
                }
                seam_edge = Some(wall_edge);
            }
            Curve3::Line(_) | Curve3::Circle(_) => {}
            _ => return Ok(None),
        }
    }
    let Some(seam_edge) = seam_edge else {
        return Ok(None);
    };
    let wall_sense = wall_loop
        .uses
        .iter()
        .find(|edge_use| edge_use.edge == edge)
        .ok_or(BlendError::Missing)?
        .sense;
    let seam_start = body
        .topo()
        .edge_start(seam_edge)
        .ok_or(BlendError::Missing)?;
    let seam_end = body.topo().edge_end(seam_edge).ok_or(BlendError::Missing)?;
    let (foot_vertex, seam_from_rim) = if seam_start == rim_vertex && seam_end != rim_vertex {
        (seam_end, true)
    } else if seam_end == rim_vertex && seam_start != rim_vertex {
        (seam_start, false)
    } else {
        return Ok(None);
    };
    let rim_point = body.point(rim_vertex).map_err(|_| BlendError::Missing)?;
    let foot_point = body.point(foot_vertex).map_err(|_| BlendError::Missing)?;
    let delta = foot_point - rim_point;
    let depth = delta.norm();
    if !depth.is_finite() || depth <= tol {
        return Ok(None);
    }
    let wall_dir = delta / depth;
    let radial_raw = rim_point - center;
    if (radial_raw.norm() - radius).abs() > tol {
        return Ok(None);
    }
    let radial = radial_raw
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim radial".to_string()))?;
    if radial.dot(&axis).abs() > 1.0e-6 {
        return Ok(None);
    }
    match &support {
        RevolvedSupport::Cylinder(_) => {
            if wall_dir.dot(&axis).abs() < 1.0 - 1.0e-7 {
                return Ok(None);
            }
        }
        RevolvedSupport::Cone(cone) => {
            let slope = ocad_math::deterministic::tan(cone.semi_angle());
            let Some(generator) = (axis + radial * slope).try_normalize(1.0e-9) else {
                return Ok(None);
            };
            if wall_dir.cross(&generator).norm() > 1.0e-5 {
                return Ok(None);
            }
        }
    }
    let t_forward = circle
        .normal()
        .cross(&radial)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim tangent".to_string()))?;
    let sign_cap = if loop_outer { -1.0 } else { 1.0 };
    let cap_dir = radial * sign_cap;
    let wall_tangent = if wall_sense.is_forward() {
        t_forward
    } else {
        -t_forward
    };
    let wall_normal = wall_tangent
        .cross(&wall_dir)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim wall normal".to_string()))?;
    let top_tangent = if top_sense.is_forward() {
        t_forward
    } else {
        -t_forward
    };
    let cap_normal = top_tangent
        .cross(&cap_dir)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim cap normal".to_string()))?;
    if cap_normal.dot(&axis).abs() < 1.0 - 1.0e-7
        || cap_normal.dot(&radial).abs() > 1.0e-6
        || cap_normal.cross(&plane.normal()).norm() > 1.0e-6
    {
        return Ok(None);
    }
    let signed_side = wall_dir.dot(&cap_normal);
    if signed_side.abs() <= 1.0e-6 {
        return Ok(None);
    }
    let side = if signed_side > 0.0 { 1.0 } else { -1.0 };
    let cap_wall_side = cap_dir.dot(&wall_normal);
    if cap_wall_side.abs() <= 1.0e-6 || (cap_wall_side > 0.0) != (side > 0.0) {
        return Ok(None);
    }
    let section = RimSection {
        origin: rim_point,
        wall_dir,
        cap_dir,
        wall_normal,
        cap_normal,
        convex: side < 0.0,
    };
    let (wall_distance, cap_distance) = rim_distances(spec, wall_face, plane_face, &section, tol)?;
    let blend = if matches!(spec, BlendSpec::Fillet { .. }) {
        RimBlend::Fillet {
            radius: wall_distance,
        }
    } else {
        RimBlend::Chamfer {
            wall: wall_distance,
            cap: cap_distance,
        }
    };
    let (fillet_radius, wall_distance, cap_distance) = match blend {
        RimBlend::Fillet { radius: r } => (Some(r), r, r),
        RimBlend::Chamfer { wall, cap } => (None, wall, cap),
    };
    if wall_distance <= tol || cap_distance <= tol {
        return Err(BlendError::InvalidInput(
            "the rim blend size must be positive".to_string(),
        ));
    }
    let y_axis = cap_normal
        .cross(&radial)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim frame".to_string()))?;
    let (top_point, wall_point, wall_circle_center, wall_radius, plane_radius) =
        if let Some(radius_fillet) = fillet_radius {
            let cos_phi = cap_dir.dot(&wall_dir);
            if cos_phi.abs() > 1.0 - 1.0e-9 {
                return Err(BlendError::InvalidInput(
                    "the rim faces are tangent".to_string(),
                ));
            }
            let phi = ocad_math::deterministic::acos(cos_phi.clamp(-1.0, 1.0));
            let sin_phi = ocad_math::deterministic::sin(phi);
            if !sin_phi.is_finite() || sin_phi <= tol {
                return Err(BlendError::Degenerate(
                    "degenerate rim wedge angle".to_string(),
                ));
            }
            let tangent = radius_fillet * (1.0 + cos_phi) / sin_phi;
            if !tangent.is_finite() || tangent <= tol {
                return Err(BlendError::InvalidInput(
                    "the rim blend size must be positive".to_string(),
                ));
            }
            if depth - tangent <= tol {
                return Err(BlendError::InvalidInput(
                    "the rim blend runs past the wall".to_string(),
                ));
            }
            let top_point = rim_point + cap_dir * tangent;
            let wall_point = rim_point + wall_dir * tangent;
            let plane_radius = radius + (top_point - rim_point).dot(&radial);
            let wall_delta = wall_point - rim_point;
            let wall_radius = radius + wall_delta.dot(&radial);
            let wall_axial = wall_delta.dot(&cap_normal);
            let wall_circle_center = center + cap_normal * wall_axial;
            (
                top_point,
                wall_point,
                wall_circle_center,
                wall_radius,
                plane_radius,
            )
        } else {
            if depth - wall_distance <= tol {
                return Err(BlendError::InvalidInput(
                    "the rim blend runs past the wall".to_string(),
                ));
            }
            let top_point = rim_point + cap_dir * cap_distance;
            let wall_point = rim_point + wall_dir * wall_distance;
            let plane_radius = radius + (top_point - rim_point).dot(&radial);
            let wall_delta = wall_point - rim_point;
            let wall_radius = radius + wall_delta.dot(&radial);
            let wall_axial = wall_delta.dot(&cap_normal);
            let wall_circle_center = center + cap_normal * wall_axial;
            (
                top_point,
                wall_point,
                wall_circle_center,
                wall_radius,
                plane_radius,
            )
        };
    if !plane_radius.is_finite() || plane_radius <= tol {
        return Err(BlendError::InvalidInput(
            "the rim blend runs past the plane face".to_string(),
        ));
    }
    if !wall_radius.is_finite() || wall_radius <= tol {
        return Err(BlendError::InvalidInput(
            "the rim blend runs past the wall".to_string(),
        ));
    }
    if (top_point - (center + radial * plane_radius)).norm() > 10.0 * tol {
        return Err(BlendError::Degenerate(
            "rim plane contact is off its meridian".to_string(),
        ));
    }
    if (wall_point - (wall_circle_center + radial * wall_radius)).norm() > 10.0 * tol {
        return Err(BlendError::Degenerate(
            "rim wall contact is off its meridian".to_string(),
        ));
    }
    let plane_use = if loop_outer {
        Sense::Forward
    } else {
        Sense::Reversed
    };
    let wall_use = if (wall_normal.cross(&y_axis) - wall_dir).norm() <= 1.0e-5 {
        Sense::Forward
    } else if (wall_normal.cross(&(-y_axis)) - wall_dir).norm() <= 1.0e-5 {
        Sense::Reversed
    } else {
        return Ok(None);
    };
    let band_top_use = plane_use.flipped();
    let band_wall_use = wall_use.flipped();
    let mut builder = BodyBuilder::new();
    let mut vertex_map: Vec<Option<VertexId>> = vec![None; body.topo().len_vertices()];
    for (i, slot) in vertex_map.iter_mut().enumerate() {
        let vertex = VertexId(i as u32);
        if vertex == rim_vertex {
            continue;
        }
        let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
        let vertex_tol = body.vertex_tolerance(vertex).unwrap_or(t.linear);
        *slot = Some(builder.add_vertex_with_tolerance(point, vertex_tol));
    }
    let v_top = builder.add_vertex_with_tolerance(top_point, t.linear);
    let v_wall = builder.add_vertex_with_tolerance(wall_point, t.linear);
    let mut edge_map: Vec<Option<EdgeId>> = vec![None; body.topo().len_edges()];
    for (i, slot) in edge_map.iter_mut().enumerate() {
        let old_edge = EdgeId(i as u32);
        if old_edge == edge || old_edge == seam_edge {
            continue;
        }
        let geometry = body.edge(old_edge).map_err(|_| BlendError::Missing)?;
        let old_start = body
            .topo()
            .edge_start(old_edge)
            .ok_or(BlendError::Missing)?;
        let old_end = body.topo().edge_end(old_edge).ok_or(BlendError::Missing)?;
        let new_start = vertex_map[old_start.0 as usize].ok_or(BlendError::Missing)?;
        let new_end = vertex_map[old_end.0 as usize].ok_or(BlendError::Missing)?;
        let new_edge = if geometry.degenerated {
            builder
                .add_degenerated_edge(new_start, t)
                .map_err(map_build_error)?
        } else {
            builder
                .add_edge_unchecked(
                    geometry.curve.clone(),
                    geometry.range,
                    new_start,
                    new_end,
                    geometry.tolerance,
                )
                .map_err(map_build_error)?
        };
        *slot = Some(new_edge);
    }
    let top_circle = Circle3::try_new(center, radial, y_axis, plane_radius)
        .map_err(|_| BlendError::Degenerate("degenerate top contact circle".to_string()))?;
    let top_edge = builder
        .add_edge(
            Curve3::Circle(top_circle),
            (0.0, std::f64::consts::TAU),
            v_top,
            v_top,
            t,
        )
        .map_err(map_build_error)?;
    let wall_circle = Circle3::try_new(wall_circle_center, radial, y_axis, wall_radius)
        .map_err(|_| BlendError::Degenerate("degenerate wall contact circle".to_string()))?;
    let wall_edge = builder
        .add_edge(
            Curve3::Circle(wall_circle),
            (0.0, std::f64::consts::TAU),
            v_wall,
            v_wall,
            t,
        )
        .map_err(map_build_error)?;
    let (new_start_vertex, new_end_vertex, start_point, end_point) = if seam_from_rim {
        (
            v_wall,
            vertex_map[foot_vertex.0 as usize].ok_or(BlendError::Missing)?,
            wall_point,
            foot_point,
        )
    } else {
        (
            vertex_map[foot_vertex.0 as usize].ok_or(BlendError::Missing)?,
            v_wall,
            foot_point,
            wall_point,
        )
    };
    let seam_delta = end_point - start_point;
    let seam_length = seam_delta.norm();
    if seam_length <= tol || !seam_length.is_finite() {
        return Err(BlendError::Degenerate(
            "a rim seam has no length".to_string(),
        ));
    }
    let seam_line = Line3::try_new(start_point, seam_delta / seam_length)
        .map_err(|_| BlendError::Degenerate("degenerate rim seam".to_string()))?;
    let new_wall_seam = builder
        .add_edge(
            Curve3::Line(seam_line),
            (0.0, seam_length),
            new_start_vertex,
            new_end_vertex,
            t,
        )
        .map_err(map_build_error)?;
    let (band_surface, band_seam, band_sense) = if let Some(radius_fillet) = fillet_radius {
        let torus_center = center + cap_normal * (side * radius_fillet);
        let torus = Torus::try_new(
            torus_center,
            radial,
            y_axis,
            cap_normal,
            plane_radius,
            radius_fillet,
        )
        .map_err(|_| BlendError::Degenerate("degenerate rim fillet torus".to_string()))?;
        let seam_center = torus_center + radial * plane_radius;
        let u_top = cap_normal * (-side);
        let to_wall = wall_point - seam_center;
        if (to_wall.norm() - radius_fillet).abs() > 10.0 * tol {
            return Err(BlendError::Degenerate(
                "rim fillet contact is off the ball".to_string(),
            ));
        }
        let u_wall = to_wall
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet contact".to_string()))?;
        let dot = u_top.dot(&u_wall);
        if dot.abs() > 1.0 - 1.0e-9 {
            return Err(BlendError::Degenerate(
                "degenerate rim fillet section".to_string(),
            ));
        }
        let e2 = (u_wall - u_top * dot)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet section".to_string()))?;
        let sweep = ocad_math::deterministic::atan2(u_wall.dot(&e2), dot);
        if !sweep.is_finite() || sweep <= tol {
            return Err(BlendError::Degenerate(
                "degenerate rim fillet sweep".to_string(),
            ));
        }
        let seam_circle = Circle3::try_new(seam_center, u_top, e2, radius_fillet)
            .map_err(|_| BlendError::Degenerate("degenerate rim fillet seam".to_string()))?;
        let seam = builder
            .add_edge(Curve3::Circle(seam_circle), (0.0, sweep), v_top, v_wall, t)
            .map_err(map_build_error)?;
        let t_use = if band_top_use.is_forward() {
            y_axis
        } else {
            -y_axis
        };
        let loop_normal = t_use
            .cross(&e2)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet normal".to_string()))?;
        let dot = loop_normal.dot(&u_top);
        if dot.abs() < 0.5 {
            return Ok(None);
        }
        (Surface::Torus(torus), seam, dot > 0.0)
    } else {
        let z_wall = (wall_circle_center - center).dot(&cap_normal);
        let (z_low, r_low, z_high, r_high) = if z_wall > 0.0 {
            (0.0, plane_radius, z_wall, wall_radius)
        } else {
            (z_wall, wall_radius, 0.0, plane_radius)
        };
        let canonical = revolved_linear_surface(z_low, r_low, z_high, r_high, tol)?;
        let rotation = nalgebra::Matrix3::from_columns(&[radial, y_axis, cap_normal]);
        let rigid = ocad_math::Rigid3::new(rotation, center.coords);
        let local_top = Point3::new(plane_radius, 0.0, 0.0);
        let v_param_top = match &canonical {
            Surface::Cylinder(cyl) => (local_top - cyl.origin()).dot(&cyl.axis()),
            Surface::Cone(cone) => (local_top - cone.apex()).dot(&cone.axis()),
            _ => {
                return Err(BlendError::Degenerate(
                    "unexpected rim chamfer carrier".to_string(),
                ));
            }
        };
        let surface = canonical.transformed(&rigid);
        let natural = surface
            .evaluate(0.0, v_param_top)
            .map_err(|_| BlendError::Degenerate("degenerate rim chamfer carrier".to_string()))?
            .normal;
        let face_delta = wall_point - top_point;
        let face_length = face_delta.norm();
        if face_length <= tol || !face_length.is_finite() {
            return Err(BlendError::Degenerate(
                "a rim chamfer seam has no length".to_string(),
            ));
        }
        let direction = face_delta / face_length;
        let t_use = if band_top_use.is_forward() {
            y_axis
        } else {
            -y_axis
        };
        let loop_normal = t_use
            .cross(&direction)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim chamfer normal".to_string()))?;
        let dot = loop_normal.dot(&natural);
        if dot.abs() < 0.5 {
            return Ok(None);
        }
        let line = Line3::try_new(top_point, direction)
            .map_err(|_| BlendError::Degenerate("degenerate rim chamfer seam".to_string()))?;
        let seam = builder
            .add_edge(Curve3::Line(line), (0.0, face_length), v_top, v_wall, t)
            .map_err(map_build_error)?;
        (surface, seam, dot > 0.0)
    };
    let remap_loop = |loop_: &Loop| -> Result<Loop, BlendError> {
        let mut uses = Vec::with_capacity(loop_.uses.len());
        for edge_use in &loop_.uses {
            let mapped = edge_map
                .get(edge_use.edge.0 as usize)
                .and_then(|entry| *entry)
                .ok_or(BlendError::Missing)?;
            uses.push(EdgeUse {
                edge: mapped,
                sense: edge_use.sense,
            });
        }
        Ok(Loop { uses })
    };
    let mut face_map: Vec<Option<FaceId>> = vec![None; body.topo().len_faces()];
    for (i, slot) in face_map.iter_mut().enumerate() {
        let face = FaceId(i as u32);
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let old_loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        let mut new_loops = Vec::with_capacity(old_loops.len());
        if face == plane_face {
            for loop_ in old_loops {
                let mut uses = Vec::with_capacity(loop_.uses.len());
                for edge_use in &loop_.uses {
                    if edge_use.edge == edge {
                        uses.push(EdgeUse {
                            edge: top_edge,
                            sense: plane_use,
                        });
                    } else {
                        let mapped = edge_map
                            .get(edge_use.edge.0 as usize)
                            .and_then(|entry| *entry)
                            .ok_or(BlendError::Missing)?;
                        uses.push(EdgeUse {
                            edge: mapped,
                            sense: edge_use.sense,
                        });
                    }
                }
                new_loops.push(Loop { uses });
            }
        } else if face == wall_face {
            for loop_ in old_loops {
                let mut uses = Vec::with_capacity(loop_.uses.len());
                for edge_use in &loop_.uses {
                    if edge_use.edge == edge {
                        uses.push(EdgeUse {
                            edge: wall_edge,
                            sense: wall_use,
                        });
                    } else if edge_use.edge == seam_edge {
                        uses.push(EdgeUse {
                            edge: new_wall_seam,
                            sense: edge_use.sense,
                        });
                    } else {
                        let mapped = edge_map
                            .get(edge_use.edge.0 as usize)
                            .and_then(|entry| *entry)
                            .ok_or(BlendError::Missing)?;
                        uses.push(EdgeUse {
                            edge: mapped,
                            sense: edge_use.sense,
                        });
                    }
                }
                new_loops.push(Loop { uses });
            }
        } else {
            for loop_ in old_loops {
                new_loops.push(remap_loop(loop_)?);
            }
        }
        let new_face = builder
            .add_face(geometry.surface.clone(), geometry.sense, new_loops, t)
            .map_err(map_build_error)?;
        if let Some(window) = geometry.window {
            builder
                .set_face_window(new_face, Some(window))
                .map_err(map_build_error)?;
        }
        if geometry.outer.len() == old_loops.len()
            && builder
                .set_face_outer(new_face, geometry.outer.clone())
                .is_err()
        {
            return Err(BlendError::Degenerate(
                "could not preserve a face outer-loop mask".to_string(),
            ));
        }
        for pcurve in &geometry.pcurves {
            let Some(mapped) = edge_map.get(pcurve.edge.0 as usize).copied().flatten() else {
                continue;
            };
            builder
                .add_face_pcurve_with_sense(
                    new_face,
                    mapped,
                    pcurve.curve.clone(),
                    pcurve.range,
                    pcurve.sense,
                )
                .map_err(map_build_error)?;
        }
        *slot = Some(new_face);
    }
    let band_face = builder
        .add_face(
            band_surface,
            band_sense,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: top_edge,
                        sense: band_top_use,
                    },
                    EdgeUse {
                        edge: band_seam,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: wall_edge,
                        sense: band_wall_use,
                    },
                    EdgeUse {
                        edge: band_seam,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            t,
        )
        .map_err(map_build_error)?;
    let shell_uses = body.topo().shell_faces(shell).ok_or(BlendError::Missing)?;
    let mut mapped_shell_uses = Vec::with_capacity(shell_uses.len() + 1);
    for use_ in shell_uses {
        let mapped = face_map[use_.face.0 as usize].ok_or(BlendError::Missing)?;
        mapped_shell_uses.push(FaceUse {
            face: mapped,
            sense: use_.sense,
        });
    }
    mapped_shell_uses.push(FaceUse {
        face: band_face,
        sense: Sense::Forward,
    });
    let new_shell = builder
        .add_shell(mapped_shell_uses, t)
        .map_err(map_build_error)?;
    builder.add_solid(new_shell).map_err(map_build_error)?;
    let result = builder.build();
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

fn try_blend_revolved_pair_rims(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.is_empty() {
        return Ok(None);
    }
    if selected.len() == 1 {
        let Some(&edge) = selected.iter().next() else {
            return Ok(None);
        };
        return try_blend_revolved_pair_rim(body, &[edge], spec, t);
    }
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let mut sources = Vec::with_capacity(selected.len());
    for &edge in &selected {
        let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
        if geometry.degenerated {
            return Ok(None);
        }
        let Curve3::Circle(circle) = &geometry.curve else {
            return Ok(None);
        };
        let start = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
        let end = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
        if start != end
            || ((geometry.range.1 - geometry.range.0) - std::f64::consts::TAU).abs() > 1.0e-6
        {
            return Ok(None);
        }
        sources.push((
            circle.center(),
            circle.normal(),
            circle.radius(),
            body.point(start).map_err(|_| BlendError::Missing)?,
        ));
    }
    let first = *selected.iter().next().ok_or(BlendError::Missing)?;
    let Some(mut result) = try_blend_revolved_pair_rim(body, &[first], spec, t)? else {
        return Ok(None);
    };
    for &(center, normal, radius, start_point) in sources.iter().skip(1) {
        let Some(mapped) = find_rim_edge(&result, center, normal, radius, start_point, tol) else {
            return Err(BlendError::InvalidResult(
                "a selected rim was lost during the local rebuild".to_string(),
            ));
        };
        let Some(next) = try_blend_revolved_pair_rim(&result, &[mapped], spec, t)? else {
            return Err(BlendError::Unsupported(
                "not all selected edges are coaxial revolved wall rims".to_string(),
            ));
        };
        result = next;
    }
    Ok(Some(result))
}

fn meridian_seam_angle(circle: &Circle3, point: Point3<f64>, tol: f64) -> Option<f64> {
    let d = point - circle.center();
    let x = d.dot(&circle.x_dir());
    let y = d.dot(&circle.y_dir());
    let off = d - circle.x_dir() * x - circle.y_dir() * y;
    if off.norm() > 10.0 * tol || ((x * x + y * y).sqrt() - circle.radius()).abs() > 10.0 * tol {
        return None;
    }
    Some(ocad_math::deterministic::atan2(y, x))
}

fn meridian_seam_parameter(
    circle: &Circle3,
    t_rim: f64,
    t_foot: f64,
    point: Point3<f64>,
    tol: f64,
) -> Option<f64> {
    let angle = meridian_seam_angle(circle, point, tol)?;
    let delta = t_foot - t_rim;
    if delta.abs() <= tol || delta.abs() > std::f64::consts::TAU + tol {
        return None;
    }
    let sign = if delta > 0.0 { 1.0 } else { -1.0 };
    let dist = ((angle - t_rim) * sign).rem_euclid(std::f64::consts::TAU);
    if dist <= tol || dist >= delta.abs() - tol {
        return None;
    }
    let t = t_rim + sign * dist;
    if (circle.point(t) - point).norm() > 10.0 * tol {
        return None;
    }
    Some(t)
}

fn try_blend_plane_sphere_rim(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.len() != 1 || body.topo().len_solids() != 1 || body.topo().len_shells() != 1 {
        return Ok(None);
    }
    let Some(&edge) = selected.iter().next() else {
        return Ok(None);
    };
    let solid = body.solid(SolidId(0)).map_err(|_| BlendError::Missing)?;
    if !solid.voids.is_empty() {
        return Ok(None);
    }
    let shell = solid.shell;
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
    if geometry.degenerated {
        return Ok(None);
    }
    let Curve3::Circle(circle) = &geometry.curve else {
        return Ok(None);
    };
    let start = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
    let end = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
    if start != end
        || ((geometry.range.1 - geometry.range.0) - std::f64::consts::TAU).abs() > 1.0e-6
    {
        return Ok(None);
    }
    let rim_vertex = start;
    let incident = body
        .topo()
        .vertex_edges(rim_vertex)
        .ok_or(BlendError::Missing)?;
    if incident.len() != 2 || !incident.contains(&edge) {
        return Ok(None);
    }
    let mut edge_faces = Vec::new();
    for i in 0..body.topo().len_faces() {
        let face = FaceId(i as u32);
        let loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        let mut count = 0usize;
        for loop_ in loops {
            for edge_use in &loop_.uses {
                if edge_use.edge == edge {
                    count += 1;
                }
            }
        }
        if count > 0 {
            if count != 1 {
                return Ok(None);
            }
            edge_faces.push(face);
        }
    }
    if edge_faces.len() != 2 {
        return Ok(None);
    }
    let (plane_face, sphere_face) = if matches!(
        &body
            .face(edge_faces[0])
            .map_err(|_| BlendError::Missing)?
            .surface,
        Surface::Plane(_)
    ) {
        (edge_faces[0], edge_faces[1])
    } else {
        (edge_faces[1], edge_faces[0])
    };
    let plane_geometry = body.face(plane_face).map_err(|_| BlendError::Missing)?;
    let Surface::Plane(plane) = &plane_geometry.surface else {
        return Ok(None);
    };
    let sphere_geometry = body.face(sphere_face).map_err(|_| BlendError::Missing)?;
    let Surface::Sphere(sphere) = &sphere_geometry.surface else {
        return Ok(None);
    };
    let center = circle.center();
    let rim_point = body.point(rim_vertex).map_err(|_| BlendError::Missing)?;
    let radius = circle.radius();
    let sphere_center = sphere.center();
    let sphere_radius = sphere.radius();
    if circle.normal().dot(&plane.normal()).abs() < 1.0 - 1.0e-7
        || (center - plane.origin()).dot(&plane.normal()).abs() > tol
        || ((rim_point - sphere_center).norm() - sphere_radius).abs() > tol
    {
        return Ok(None);
    }
    let radial_raw = rim_point - center;
    if (radial_raw.norm() - radius).abs() > tol {
        return Ok(None);
    }
    let radial = radial_raw
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim radial".to_string()))?;
    if radial.dot(&plane.normal()).abs() > 1.0e-6 {
        return Ok(None);
    }
    let to_sphere = sphere_center - center;
    if to_sphere.cross(&plane.normal()).norm() > 10.0 * tol {
        return Ok(None);
    }
    let plane_loops = body
        .topo()
        .face_loops(plane_face)
        .ok_or(BlendError::Missing)?;
    let mut rim_loop_index = None;
    for (index, loop_) in plane_loops.iter().enumerate() {
        let uses = loop_
            .uses
            .iter()
            .filter(|edge_use| edge_use.edge == edge)
            .count();
        if uses > 0 {
            if uses != 1 || loop_.uses.len() != 1 || rim_loop_index.is_some() {
                return Ok(None);
            }
            rim_loop_index = Some(index);
        }
    }
    let Some(rim_loop_index) = rim_loop_index else {
        return Ok(None);
    };
    let loop_outer = plane_geometry
        .outer
        .get(rim_loop_index)
        .copied()
        .unwrap_or(rim_loop_index == 0);
    let plane_sense = plane_loops[rim_loop_index].uses[0].sense;
    let sphere_loops = body
        .topo()
        .face_loops(sphere_face)
        .ok_or(BlendError::Missing)?;
    if sphere_loops.len() != 1 {
        return Ok(None);
    }
    let sphere_loop = &sphere_loops[0];
    let mut counts: BTreeMap<EdgeId, usize> = BTreeMap::new();
    for edge_use in &sphere_loop.uses {
        *counts.entry(edge_use.edge).or_default() += 1;
    }
    if counts.get(&edge).copied() != Some(1) {
        return Ok(None);
    }
    let mut seam_edge = None;
    let mut seam_circle_ref = None;
    for (&sphere_edge, &count) in &counts {
        if sphere_edge == edge {
            continue;
        }
        let edge_geometry = body.edge(sphere_edge).map_err(|_| BlendError::Missing)?;
        match &edge_geometry.curve {
            Curve3::Circle(seam_circle) if count == 2 => {
                if seam_edge.is_some()
                    || (seam_circle.center() - sphere_center).norm() > tol
                    || (seam_circle.radius() - sphere_radius).abs() > tol
                    || seam_circle.normal().dot(&radial).abs() > 1.0e-5
                    || seam_circle.normal().dot(&plane.normal()).abs() > 1.0e-5
                {
                    return Ok(None);
                }
                seam_edge = Some(sphere_edge);
                seam_circle_ref = Some(seam_circle.clone());
            }
            Curve3::Line(_) if count == 2 => return Ok(None),
            Curve3::Line(_) | Curve3::Circle(_) => {}
            _ => return Ok(None),
        }
    }
    let Some(seam_edge) = seam_edge else {
        return Ok(None);
    };
    let Some(seam_circle) = seam_circle_ref else {
        return Ok(None);
    };
    let sphere_rim_use = sphere_loop
        .uses
        .iter()
        .find(|edge_use| edge_use.edge == edge)
        .ok_or(BlendError::Missing)?
        .sense;
    let seam_start = body
        .topo()
        .edge_start(seam_edge)
        .ok_or(BlendError::Missing)?;
    let seam_end = body.topo().edge_end(seam_edge).ok_or(BlendError::Missing)?;
    let (foot_vertex, seam_from_rim) = if seam_start == rim_vertex && seam_end != rim_vertex {
        (seam_end, true)
    } else if seam_end == rim_vertex && seam_start != rim_vertex {
        (seam_start, false)
    } else {
        return Ok(None);
    };
    let seam_geometry = body.edge(seam_edge).map_err(|_| BlendError::Missing)?;
    let t_rim = if seam_from_rim {
        seam_geometry.range.0
    } else {
        seam_geometry.range.1
    };
    let t_foot = if seam_from_rim {
        seam_geometry.range.1
    } else {
        seam_geometry.range.0
    };
    let dir_wall = if seam_from_rim {
        seam_circle.derivative(t_rim)
    } else {
        -seam_circle.derivative(t_rim)
    };
    let dir_wall = dir_wall
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate sphere seam tangent".to_string()))?;
    let sphere_radial = (rim_point - sphere_center)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate sphere rim normal".to_string()))?;
    if dir_wall.dot(&sphere_radial).abs() > 1.0e-5 {
        return Ok(None);
    }
    let t_forward = circle
        .normal()
        .cross(&radial)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim tangent".to_string()))?;
    if dir_wall.dot(&t_forward).abs() > 1.0e-5 {
        return Ok(None);
    }
    let t_loop = if sphere_rim_use.is_forward() {
        t_forward
    } else {
        -t_forward
    };
    let wall_normal = t_loop
        .cross(&dir_wall)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim wall normal".to_string()))?;
    if wall_normal.cross(&sphere_radial).norm() > 1.0e-5 {
        return Ok(None);
    }
    let sigma = if wall_normal.dot(&sphere_radial) > 0.0 {
        1.0
    } else {
        -1.0
    };
    let sign_cap = if loop_outer { -1.0 } else { 1.0 };
    let cap_dir = radial * sign_cap;
    let plane_tangent = if plane_sense.is_forward() {
        t_forward
    } else {
        -t_forward
    };
    let cap_normal = plane_tangent
        .cross(&cap_dir)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim cap normal".to_string()))?;
    if cap_normal.dot(&plane.normal()).abs() < 1.0 - 1.0e-7
        || cap_normal.dot(&radial).abs() > 1.0e-6
        || to_sphere.cross(&cap_normal).norm() > 10.0 * tol
    {
        return Ok(None);
    }
    let c1 = cap_dir.dot(&wall_normal);
    let c2 = dir_wall.dot(&cap_normal);
    let convex = if c1 < -t.angular && c2 < -t.angular {
        true
    } else if c1 > t.angular && c2 > t.angular {
        false
    } else {
        return Err(BlendError::Unsupported(
            "tangent or near-tangent face pair is not blended yet".to_string(),
        ));
    };
    let (face_a, face_b) = if plane_face < sphere_face {
        (plane_face, sphere_face)
    } else {
        (sphere_face, plane_face)
    };
    let wall_is_sphere = sphere_face == face_a;
    let (dir_a, normal_a, dir_b, normal_b) = if wall_is_sphere {
        (dir_wall, wall_normal, cap_dir, cap_normal)
    } else {
        (cap_dir, cap_normal, dir_wall, wall_normal)
    };
    let section = RimSection {
        origin: rim_point,
        wall_dir: dir_a,
        cap_dir: dir_b,
        wall_normal: normal_a,
        cap_normal: normal_b,
        convex,
    };
    let fillet_radius = match spec {
        BlendSpec::Fillet { radius } => Some(radius),
        BlendSpec::Chamfer(_) => None,
    };
    let h = to_sphere.dot(&cap_normal);
    let side = if convex { -1.0 } else { 1.0 };
    let contact_circle = |point: Point3<f64>| -> Result<(Point3<f64>, f64), BlendError> {
        let delta = point - center;
        let axial = delta.dot(&cap_normal);
        let radial_coord = delta.dot(&radial);
        let off = delta - cap_normal * axial - radial * radial_coord;
        if off.norm() > 10.0 * tol {
            return Err(BlendError::Degenerate(
                "rim contact is off its meridian".to_string(),
            ));
        }
        if !radial_coord.is_finite() || radial_coord <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the face".to_string(),
            ));
        }
        Ok((center + cap_normal * axial, radial_coord))
    };
    let (p_plane, p_wall) = if let Some(radius_fillet) = fillet_radius {
        if !radius_fillet.is_finite() || radius_fillet <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend size must be positive".to_string(),
            ));
        }
        let offset_radius = sphere_radius + side * sigma * radius_fillet;
        if !offset_radius.is_finite() || offset_radius <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the sphere".to_string(),
            ));
        }
        let y_center = side * radius_fillet;
        let radial_term = offset_radius * offset_radius - (y_center - h) * (y_center - h);
        if !radial_term.is_finite() || radial_term <= tol * tol {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the sphere".to_string(),
            ));
        }
        let x_center = radial_term.sqrt();
        let p_plane = center + radial * x_center;
        let center_point = center + radial * x_center + cap_normal * y_center;
        let to_center = center_point - sphere_center;
        let distance = to_center.norm();
        if (distance - offset_radius).abs() > 10.0 * tol || distance <= tol {
            return Err(BlendError::Degenerate(
                "rim fillet centre is off the sphere offset".to_string(),
            ));
        }
        let p_wall = sphere_center + to_center * (sphere_radius / distance);
        if (p_wall - rim_point).dot(&dir_wall) <= tol || (p_plane - rim_point).dot(&cap_dir) <= tol
        {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the face".to_string(),
            ));
        }
        (p_plane, p_wall)
    } else {
        let (distance_a, distance_b) = rim_distances(spec, face_a, face_b, &section, tol)?;
        let (plane_distance, sphere_distance) = if wall_is_sphere {
            (distance_b, distance_a)
        } else {
            (distance_a, distance_b)
        };
        let p_plane = rim_point + cap_dir * plane_distance;
        let meridian_dir = Vector3::new(dir_wall.dot(&radial), dir_wall.dot(&cap_normal), 0.0);
        let dir2 = (meridian_dir.x, meridian_dir.y);
        let rim2 = (radius, 0.0_f64);
        let sphere2 = (0.0_f64, h);
        let dvec = (rim2.0 - sphere2.0, rim2.1 - sphere2.1);
        let center_dist = (dvec.0 * dvec.0 + dvec.1 * dvec.1).sqrt();
        if (center_dist - sphere_radius).abs() > 10.0 * tol || center_dist <= tol {
            return Err(BlendError::Degenerate(
                "sphere rim meridian is inconsistent".to_string(),
            ));
        }
        let a = (center_dist * center_dist + sphere_radius * sphere_radius
            - sphere_distance * sphere_distance)
            / (2.0 * center_dist);
        let chord_sq = sphere_radius * sphere_radius - a * a;
        if !chord_sq.is_finite() || chord_sq < 0.0 {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the sphere".to_string(),
            ));
        }
        let chord = (chord_sq.max(0.0)).sqrt();
        let base = (
            sphere2.0 + dvec.0 * (a / center_dist),
            sphere2.1 + dvec.1 * (a / center_dist),
        );
        let perp = (-dvec.1 / center_dist, dvec.0 / center_dist);
        let mut best = None;
        for sign in [1.0, -1.0] {
            let candidate = (
                base.0 + perp.0 * chord * sign,
                base.1 + perp.1 * chord * sign,
            );
            let trace = (candidate.0 - rim2.0) * dir2.0 + (candidate.1 - rim2.1) * dir2.1;
            if best.is_none_or(|(_, best_trace)| trace > best_trace) {
                best = Some((candidate, trace));
            }
        }
        let Some((candidate, trace)) = best else {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the sphere".to_string(),
            ));
        };
        if trace <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the face".to_string(),
            ));
        }
        let p_wall = center + radial * candidate.0 + cap_normal * candidate.1;
        if (p_plane - rim_point).dot(&cap_dir) <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the face".to_string(),
            ));
        }
        (p_plane, p_wall)
    };
    let t_contact =
        meridian_seam_parameter(&seam_circle, t_rim, t_foot, p_wall, tol).ok_or_else(|| {
            BlendError::InvalidInput("the rim blend runs past the sphere seam".to_string())
        })?;
    let (center_plane, radius_plane) = contact_circle(p_plane)?;
    let (center_wall, radius_wall) = contact_circle(p_wall)?;
    let y_axis = cap_normal
        .cross(&radial)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim frame".to_string()))?;
    let circle_use = |normal: &Vector3<f64>, dir: &Vector3<f64>| -> Result<Sense, BlendError> {
        if (normal.cross(&y_axis) - dir).norm() <= 1.0e-5 {
            Ok(Sense::Forward)
        } else if (normal.cross(&(-y_axis)) - dir).norm() <= 1.0e-5 {
            Ok(Sense::Reversed)
        } else {
            Err(BlendError::Degenerate(
                "rim contact circle is misoriented".to_string(),
            ))
        }
    };
    let plane_use = circle_use(&cap_normal, &cap_dir)?;
    let wall_use = circle_use(&wall_normal, &dir_wall)?;
    let band_use_plane = plane_use.flipped();
    let band_use_wall = wall_use.flipped();
    let mut builder = BodyBuilder::new();
    let mut vertex_map: Vec<Option<VertexId>> = vec![None; body.topo().len_vertices()];
    for (i, slot) in vertex_map.iter_mut().enumerate() {
        let vertex = VertexId(i as u32);
        if vertex == rim_vertex {
            continue;
        }
        let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
        let vertex_tol = body.vertex_tolerance(vertex).unwrap_or(t.linear);
        *slot = Some(builder.add_vertex_with_tolerance(point, vertex_tol));
    }
    let v_plane = builder.add_vertex_with_tolerance(p_plane, t.linear);
    let v_wall = builder.add_vertex_with_tolerance(p_wall, t.linear);
    let mut edge_map: Vec<Option<EdgeId>> = vec![None; body.topo().len_edges()];
    for (i, slot) in edge_map.iter_mut().enumerate() {
        let old_edge = EdgeId(i as u32);
        if old_edge == edge || old_edge == seam_edge {
            continue;
        }
        let geometry = body.edge(old_edge).map_err(|_| BlendError::Missing)?;
        let old_start = body
            .topo()
            .edge_start(old_edge)
            .ok_or(BlendError::Missing)?;
        let old_end = body.topo().edge_end(old_edge).ok_or(BlendError::Missing)?;
        let new_start = vertex_map[old_start.0 as usize].ok_or(BlendError::Missing)?;
        let new_end = vertex_map[old_end.0 as usize].ok_or(BlendError::Missing)?;
        let new_edge = if geometry.degenerated {
            builder
                .add_degenerated_edge(new_start, t)
                .map_err(map_build_error)?
        } else {
            builder
                .add_edge_unchecked(
                    geometry.curve.clone(),
                    geometry.range,
                    new_start,
                    new_end,
                    geometry.tolerance,
                )
                .map_err(map_build_error)?
        };
        *slot = Some(new_edge);
    }
    let plane_edge = builder
        .add_edge(
            Curve3::Circle(
                Circle3::try_new(center_plane, radial, y_axis, radius_plane)
                    .map_err(|_| BlendError::Degenerate("degenerate contact circle".to_string()))?,
            ),
            (0.0, std::f64::consts::TAU),
            v_plane,
            v_plane,
            t,
        )
        .map_err(map_build_error)?;
    let wall_edge = builder
        .add_edge(
            Curve3::Circle(
                Circle3::try_new(center_wall, radial, y_axis, radius_wall)
                    .map_err(|_| BlendError::Degenerate("degenerate contact circle".to_string()))?,
            ),
            (0.0, std::f64::consts::TAU),
            v_wall,
            v_wall,
            t,
        )
        .map_err(map_build_error)?;
    let foot_mapped = vertex_map[foot_vertex.0 as usize].ok_or(BlendError::Missing)?;
    let (new_start, new_end, seam_range) = if seam_from_rim {
        (v_wall, foot_mapped, (t_contact, t_foot))
    } else {
        (foot_mapped, v_wall, (t_foot, t_contact))
    };
    if seam_range.1 <= seam_range.0 {
        return Err(BlendError::Degenerate(
            "degenerate trimmed sphere seam range".to_string(),
        ));
    }
    let new_wall_seam = builder
        .add_edge(
            Curve3::Circle(seam_circle.clone()),
            seam_range,
            new_start,
            new_end,
            t,
        )
        .map_err(map_build_error)?;
    let (band_surface, band_seam, band_sense) = if let Some(radius_fillet) = fillet_radius {
        let y_center = side * radius_fillet;
        let center_point = center + radial * radius_plane + cap_normal * y_center;
        let torus = Torus::try_new(
            center + cap_normal * y_center,
            radial,
            y_axis,
            cap_normal,
            radius_plane,
            radius_fillet,
        )
        .map_err(|_| BlendError::Degenerate("degenerate rim fillet torus".to_string()))?;
        let u_plane = (p_plane - center_point)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet contact".to_string()))?;
        let to_wall = p_wall - center_point;
        if (to_wall.norm() - radius_fillet).abs() > 10.0 * tol {
            return Err(BlendError::Degenerate(
                "rim fillet contact is off the ball".to_string(),
            ));
        }
        let u_wall = to_wall
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet contact".to_string()))?;
        let dot = u_plane.dot(&u_wall);
        if dot.abs() > 1.0 - 1.0e-9 {
            return Err(BlendError::Degenerate(
                "degenerate rim fillet section".to_string(),
            ));
        }
        let e2 = (u_wall - u_plane * dot)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet section".to_string()))?;
        let sweep = ocad_math::deterministic::atan2(u_wall.dot(&e2), dot);
        if !sweep.is_finite() || sweep <= tol {
            return Err(BlendError::Degenerate(
                "degenerate rim fillet sweep".to_string(),
            ));
        }
        let seam_circle = Circle3::try_new(center_point, u_plane, e2, radius_fillet)
            .map_err(|_| BlendError::Degenerate("degenerate rim fillet seam".to_string()))?;
        let seam = builder
            .add_edge(
                Curve3::Circle(seam_circle),
                (0.0, sweep),
                v_plane,
                v_wall,
                t,
            )
            .map_err(map_build_error)?;
        let t_use = if band_use_plane.is_forward() {
            y_axis
        } else {
            -y_axis
        };
        let loop_normal = t_use
            .cross(&e2)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet normal".to_string()))?;
        let dot = loop_normal.dot(&u_plane);
        if dot.abs() < 0.5 {
            return Ok(None);
        }
        (Surface::Torus(torus), seam, dot > 0.0)
    } else {
        let axial_plane = (p_plane - center).dot(&cap_normal);
        let axial_wall = (p_wall - center).dot(&cap_normal);
        let (z_low, r_low, z_high, r_high) = if axial_plane < axial_wall {
            (axial_plane, radius_plane, axial_wall, radius_wall)
        } else {
            (axial_wall, radius_wall, axial_plane, radius_plane)
        };
        let canonical = revolved_linear_surface(z_low, r_low, z_high, r_high, tol)?;
        let rotation = nalgebra::Matrix3::from_columns(&[radial, y_axis, cap_normal]);
        let rigid = ocad_math::Rigid3::new(rotation, center.coords);
        let local_plane = Point3::new(radius_plane, 0.0, axial_plane);
        let v_param = match &canonical {
            Surface::Cylinder(cyl) => (local_plane - cyl.origin()).dot(&cyl.axis()),
            Surface::Cone(cone) => (local_plane - cone.apex()).dot(&cone.axis()),
            _ => {
                return Err(BlendError::Degenerate(
                    "unexpected rim chamfer carrier".to_string(),
                ));
            }
        };
        let surface = canonical.transformed(&rigid);
        let natural = surface
            .evaluate(0.0, v_param)
            .map_err(|_| BlendError::Degenerate("degenerate rim chamfer carrier".to_string()))?
            .normal;
        let face_delta = p_wall - p_plane;
        let face_length = face_delta.norm();
        if face_length <= tol || !face_length.is_finite() {
            return Err(BlendError::Degenerate(
                "a rim chamfer seam has no length".to_string(),
            ));
        }
        let direction = face_delta / face_length;
        let t_use = if band_use_plane.is_forward() {
            y_axis
        } else {
            -y_axis
        };
        let loop_normal = t_use
            .cross(&direction)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim chamfer normal".to_string()))?;
        let dot = loop_normal.dot(&natural);
        if dot.abs() < 0.5 {
            return Ok(None);
        }
        let line = Line3::try_new(p_plane, direction)
            .map_err(|_| BlendError::Degenerate("degenerate rim chamfer seam".to_string()))?;
        let seam = builder
            .add_edge(Curve3::Line(line), (0.0, face_length), v_plane, v_wall, t)
            .map_err(map_build_error)?;
        (surface, seam, dot > 0.0)
    };
    let remap_loop = |loop_: &Loop| -> Result<Loop, BlendError> {
        let mut uses = Vec::with_capacity(loop_.uses.len());
        for edge_use in &loop_.uses {
            let mapped = edge_map
                .get(edge_use.edge.0 as usize)
                .and_then(|entry| *entry)
                .ok_or(BlendError::Missing)?;
            uses.push(EdgeUse {
                edge: mapped,
                sense: edge_use.sense,
            });
        }
        Ok(Loop { uses })
    };
    let mut face_map: Vec<Option<FaceId>> = vec![None; body.topo().len_faces()];
    for (i, slot) in face_map.iter_mut().enumerate() {
        let face = FaceId(i as u32);
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let old_loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        let mut new_loops = Vec::with_capacity(old_loops.len());
        if face == plane_face {
            for loop_ in old_loops {
                let mut uses = Vec::with_capacity(loop_.uses.len());
                for edge_use in &loop_.uses {
                    if edge_use.edge == edge {
                        uses.push(EdgeUse {
                            edge: plane_edge,
                            sense: plane_use,
                        });
                    } else {
                        let mapped = edge_map
                            .get(edge_use.edge.0 as usize)
                            .and_then(|entry| *entry)
                            .ok_or(BlendError::Missing)?;
                        uses.push(EdgeUse {
                            edge: mapped,
                            sense: edge_use.sense,
                        });
                    }
                }
                new_loops.push(Loop { uses });
            }
        } else if face == sphere_face {
            for loop_ in old_loops {
                let mut uses = Vec::with_capacity(loop_.uses.len());
                for edge_use in &loop_.uses {
                    if edge_use.edge == edge {
                        uses.push(EdgeUse {
                            edge: wall_edge,
                            sense: wall_use,
                        });
                    } else if edge_use.edge == seam_edge {
                        uses.push(EdgeUse {
                            edge: new_wall_seam,
                            sense: edge_use.sense,
                        });
                    } else {
                        let mapped = edge_map
                            .get(edge_use.edge.0 as usize)
                            .and_then(|entry| *entry)
                            .ok_or(BlendError::Missing)?;
                        uses.push(EdgeUse {
                            edge: mapped,
                            sense: edge_use.sense,
                        });
                    }
                }
                new_loops.push(Loop { uses });
            }
        } else {
            for loop_ in old_loops {
                new_loops.push(remap_loop(loop_)?);
            }
        }
        let new_face = builder
            .add_face(geometry.surface.clone(), geometry.sense, new_loops, t)
            .map_err(map_build_error)?;
        if let Some(window) = geometry.window {
            builder
                .set_face_window(new_face, Some(window))
                .map_err(map_build_error)?;
        }
        if geometry.outer.len() == old_loops.len()
            && builder
                .set_face_outer(new_face, geometry.outer.clone())
                .is_err()
        {
            return Err(BlendError::Degenerate(
                "could not preserve a face outer-loop mask".to_string(),
            ));
        }
        for pcurve in &geometry.pcurves {
            let Some(mapped) = edge_map.get(pcurve.edge.0 as usize).copied().flatten() else {
                continue;
            };
            builder
                .add_face_pcurve_with_sense(
                    new_face,
                    mapped,
                    pcurve.curve.clone(),
                    pcurve.range,
                    pcurve.sense,
                )
                .map_err(map_build_error)?;
        }
        *slot = Some(new_face);
    }
    let band_face = builder
        .add_face(
            band_surface,
            band_sense,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: plane_edge,
                        sense: band_use_plane,
                    },
                    EdgeUse {
                        edge: band_seam,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: wall_edge,
                        sense: band_use_wall,
                    },
                    EdgeUse {
                        edge: band_seam,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            t,
        )
        .map_err(map_build_error)?;
    let shell_uses = body.topo().shell_faces(shell).ok_or(BlendError::Missing)?;
    let mut mapped_shell_uses = Vec::with_capacity(shell_uses.len() + 1);
    for use_ in shell_uses {
        let mapped = face_map[use_.face.0 as usize].ok_or(BlendError::Missing)?;
        mapped_shell_uses.push(FaceUse {
            face: mapped,
            sense: use_.sense,
        });
    }
    mapped_shell_uses.push(FaceUse {
        face: band_face,
        sense: Sense::Forward,
    });
    let new_shell = builder
        .add_shell(mapped_shell_uses, t)
        .map_err(map_build_error)?;
    builder.add_solid(new_shell).map_err(map_build_error)?;
    let result = builder.build();
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

fn try_blend_plane_torus_rims(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.is_empty() {
        return Ok(None);
    }
    if selected.len() == 1 {
        let Some(&edge) = selected.iter().next() else {
            return Ok(None);
        };
        return try_blend_plane_torus_rim(body, &[edge], spec, t);
    }
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let mut sources = Vec::with_capacity(selected.len());
    for &edge in &selected {
        let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
        if geometry.degenerated {
            return Ok(None);
        }
        let Curve3::Circle(circle) = &geometry.curve else {
            return Ok(None);
        };
        let start = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
        let end = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
        if start != end
            || ((geometry.range.1 - geometry.range.0) - std::f64::consts::TAU).abs() > 1.0e-6
        {
            return Ok(None);
        }
        sources.push((
            circle.center(),
            circle.normal(),
            circle.radius(),
            body.point(start).map_err(|_| BlendError::Missing)?,
        ));
    }
    let first = *selected.iter().next().ok_or(BlendError::Missing)?;
    let Some(mut result) = try_blend_plane_torus_rim(body, &[first], spec, t)? else {
        return Ok(None);
    };
    for &(center, normal, radius, start_point) in sources.iter().skip(1) {
        let Some(mapped) = find_rim_edge(&result, center, normal, radius, start_point, tol) else {
            return Err(BlendError::InvalidResult(
                "a selected rim was lost during the local rebuild".to_string(),
            ));
        };
        let Some(next) = try_blend_plane_torus_rim(&result, &[mapped], spec, t)? else {
            return Err(BlendError::Unsupported(
                "not all selected edges are plane-torus rims".to_string(),
            ));
        };
        result = next;
    }
    Ok(Some(result))
}

fn try_blend_plane_torus_rim(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.len() != 1 || body.topo().len_solids() != 1 || body.topo().len_shells() != 1 {
        return Ok(None);
    }
    let Some(&edge) = selected.iter().next() else {
        return Ok(None);
    };
    let solid = body.solid(SolidId(0)).map_err(|_| BlendError::Missing)?;
    if !solid.voids.is_empty() {
        return Ok(None);
    }
    let shell = solid.shell;
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
    if geometry.degenerated {
        return Ok(None);
    }
    let Curve3::Circle(circle) = &geometry.curve else {
        return Ok(None);
    };
    let start = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
    let end = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
    if start != end
        || ((geometry.range.1 - geometry.range.0) - std::f64::consts::TAU).abs() > 1.0e-6
    {
        return Ok(None);
    }
    let rim_vertex = start;
    let incident = body
        .topo()
        .vertex_edges(rim_vertex)
        .ok_or(BlendError::Missing)?;
    if incident.len() != 2 || !incident.contains(&edge) {
        return Ok(None);
    }
    let mut edge_faces = Vec::new();
    for i in 0..body.topo().len_faces() {
        let face = FaceId(i as u32);
        let loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        let mut count = 0usize;
        for loop_ in loops {
            for edge_use in &loop_.uses {
                if edge_use.edge == edge {
                    count += 1;
                }
            }
        }
        if count > 0 {
            if count != 1 {
                return Ok(None);
            }
            edge_faces.push(face);
        }
    }
    if edge_faces.len() != 2 {
        return Ok(None);
    }
    let (plane_face, torus_face) = if matches!(
        &body
            .face(edge_faces[0])
            .map_err(|_| BlendError::Missing)?
            .surface,
        Surface::Plane(_)
    ) {
        (edge_faces[0], edge_faces[1])
    } else {
        (edge_faces[1], edge_faces[0])
    };
    let plane_geometry = body.face(plane_face).map_err(|_| BlendError::Missing)?;
    let Surface::Plane(plane) = &plane_geometry.surface else {
        return Ok(None);
    };
    let torus_geometry = body.face(torus_face).map_err(|_| BlendError::Missing)?;
    let Surface::Torus(torus) = &torus_geometry.surface else {
        return Ok(None);
    };
    let center = circle.center();
    let rim_point = body.point(rim_vertex).map_err(|_| BlendError::Missing)?;
    let radius = circle.radius();
    let torus_center = torus.center();
    let torus_major = torus.major_radius();
    let torus_minor = torus.minor_radius();
    if circle.normal().dot(&plane.normal()).abs() < 1.0 - 1.0e-7
        || (center - plane.origin()).dot(&plane.normal()).abs() > tol
        || torus.z_dir().dot(&plane.normal()).abs() < 1.0 - 1.0e-7
        || (torus_center - center).cross(&plane.normal()).norm() > 10.0 * tol
        || torus_major <= tol
        || torus_minor <= tol
    {
        return Ok(None);
    }
    let radial_raw = rim_point - center;
    if (radial_raw.norm() - radius).abs() > tol {
        return Ok(None);
    }
    let radial = radial_raw
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim radial".to_string()))?;
    if radial.dot(&plane.normal()).abs() > 1.0e-6 {
        return Ok(None);
    }
    let to_torus = torus_center - center;
    if to_torus.cross(&plane.normal()).norm() > 10.0 * tol {
        return Ok(None);
    }
    let tube_center = torus_center + radial * torus_major;
    let tube_delta = rim_point - tube_center;
    if (tube_delta.norm() - torus_minor).abs() > 10.0 * tol {
        return Ok(None);
    }
    let torus_normal = tube_delta
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate torus rim normal".to_string()))?;
    let plane_loops = body
        .topo()
        .face_loops(plane_face)
        .ok_or(BlendError::Missing)?;
    let mut rim_loop_index = None;
    for (index, loop_) in plane_loops.iter().enumerate() {
        let uses = loop_
            .uses
            .iter()
            .filter(|edge_use| edge_use.edge == edge)
            .count();
        if uses > 0 {
            if uses != 1 || loop_.uses.len() != 1 || rim_loop_index.is_some() {
                return Ok(None);
            }
            rim_loop_index = Some(index);
        }
    }
    let Some(rim_loop_index) = rim_loop_index else {
        return Ok(None);
    };
    let loop_outer = plane_geometry
        .outer
        .get(rim_loop_index)
        .copied()
        .unwrap_or(rim_loop_index == 0);
    let plane_sense = plane_loops[rim_loop_index].uses[0].sense;
    let torus_loops = body
        .topo()
        .face_loops(torus_face)
        .ok_or(BlendError::Missing)?;
    if torus_loops.len() != 1 {
        return Ok(None);
    }
    let torus_loop = &torus_loops[0];
    let mut counts: BTreeMap<EdgeId, usize> = BTreeMap::new();
    for edge_use in &torus_loop.uses {
        *counts.entry(edge_use.edge).or_default() += 1;
    }
    if counts.get(&edge).copied() != Some(1) {
        return Ok(None);
    }
    let mut seam_edge = None;
    let mut seam_circle_ref = None;
    for (&torus_edge, &count) in &counts {
        if torus_edge == edge {
            continue;
        }
        let edge_geometry = body.edge(torus_edge).map_err(|_| BlendError::Missing)?;
        match &edge_geometry.curve {
            Curve3::Circle(seam_circle) if count == 2 => {
                if seam_edge.is_some()
                    || (seam_circle.center() - (torus_center + radial * torus_major)).norm()
                        > 10.0 * tol
                    || (seam_circle.radius() - torus_minor).abs() > 10.0 * tol
                    || seam_circle.normal().dot(&radial).abs() > 1.0e-5
                    || seam_circle.normal().dot(&plane.normal()).abs() > 1.0e-5
                {
                    return Ok(None);
                }
                seam_edge = Some(torus_edge);
                seam_circle_ref = Some(seam_circle.clone());
            }
            Curve3::Line(_) if count == 2 => return Ok(None),
            Curve3::Line(_) | Curve3::Circle(_) => {}
            _ => return Ok(None),
        }
    }
    let Some(seam_edge) = seam_edge else {
        return Ok(None);
    };
    let Some(seam_circle) = seam_circle_ref else {
        return Ok(None);
    };
    let torus_rim_use = torus_loop
        .uses
        .iter()
        .find(|edge_use| edge_use.edge == edge)
        .ok_or(BlendError::Missing)?
        .sense;
    let seam_start = body
        .topo()
        .edge_start(seam_edge)
        .ok_or(BlendError::Missing)?;
    let seam_end = body.topo().edge_end(seam_edge).ok_or(BlendError::Missing)?;
    let (foot_vertex, seam_from_rim) = if seam_start == rim_vertex && seam_end != rim_vertex {
        (seam_end, true)
    } else if seam_end == rim_vertex && seam_start != rim_vertex {
        (seam_start, false)
    } else {
        return Ok(None);
    };
    let seam_geometry = body.edge(seam_edge).map_err(|_| BlendError::Missing)?;
    let t_rim = if seam_from_rim {
        seam_geometry.range.0
    } else {
        seam_geometry.range.1
    };
    let t_foot = if seam_from_rim {
        seam_geometry.range.1
    } else {
        seam_geometry.range.0
    };
    let dir_wall = if seam_from_rim {
        seam_circle.derivative(t_rim)
    } else {
        -seam_circle.derivative(t_rim)
    };
    let dir_wall = dir_wall
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate torus seam tangent".to_string()))?;
    if dir_wall.dot(&torus_normal).abs() > 1.0e-5 {
        return Ok(None);
    }
    let t_forward = circle
        .normal()
        .cross(&radial)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim tangent".to_string()))?;
    if dir_wall.dot(&t_forward).abs() > 1.0e-5 {
        return Ok(None);
    }
    let t_loop = if torus_rim_use.is_forward() {
        t_forward
    } else {
        -t_forward
    };
    let wall_normal = t_loop
        .cross(&dir_wall)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim wall normal".to_string()))?;
    if wall_normal.cross(&torus_normal).norm() > 1.0e-5 {
        return Ok(None);
    }
    let sigma = if wall_normal.dot(&torus_normal) > 0.0 {
        1.0
    } else {
        -1.0
    };
    let sign_cap = if loop_outer { -1.0 } else { 1.0 };
    let cap_dir = radial * sign_cap;
    let plane_tangent = if plane_sense.is_forward() {
        t_forward
    } else {
        -t_forward
    };
    let cap_normal = plane_tangent
        .cross(&cap_dir)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim cap normal".to_string()))?;
    if cap_normal.dot(&plane.normal()).abs() < 1.0 - 1.0e-7
        || cap_normal.dot(&radial).abs() > 1.0e-6
        || to_torus.cross(&cap_normal).norm() > 10.0 * tol
    {
        return Ok(None);
    }
    let c1 = cap_dir.dot(&wall_normal);
    let c2 = dir_wall.dot(&cap_normal);
    let convex = if c1 < -t.angular && c2 < -t.angular {
        true
    } else if c1 > t.angular && c2 > t.angular {
        false
    } else {
        return Err(BlendError::Unsupported(
            "tangent or near-tangent face pair is not blended yet".to_string(),
        ));
    };
    let (face_a, face_b) = if plane_face < torus_face {
        (plane_face, torus_face)
    } else {
        (torus_face, plane_face)
    };
    let wall_is_torus = torus_face == face_a;
    let (dir_a, normal_a, dir_b, normal_b) = if wall_is_torus {
        (dir_wall, wall_normal, cap_dir, cap_normal)
    } else {
        (cap_dir, cap_normal, dir_wall, wall_normal)
    };
    let section = RimSection {
        origin: rim_point,
        wall_dir: dir_a,
        cap_dir: dir_b,
        wall_normal: normal_a,
        cap_normal: normal_b,
        convex,
    };
    let fillet_radius = match spec {
        BlendSpec::Fillet { radius } => Some(radius),
        BlendSpec::Chamfer(_) => None,
    };
    let h = to_torus.dot(&cap_normal);
    let side = if convex { -1.0 } else { 1.0 };
    let contact_circle = |point: Point3<f64>| -> Result<(Point3<f64>, f64), BlendError> {
        let delta = point - center;
        let axial = delta.dot(&cap_normal);
        let radial_coord = delta.dot(&radial);
        let off = delta - cap_normal * axial - radial * radial_coord;
        if off.norm() > 10.0 * tol {
            return Err(BlendError::Degenerate(
                "rim contact is off its meridian".to_string(),
            ));
        }
        if !radial_coord.is_finite() || radial_coord <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the face".to_string(),
            ));
        }
        Ok((center + cap_normal * axial, radial_coord))
    };
    let (p_plane, p_wall) = if let Some(radius_fillet) = fillet_radius {
        if !radius_fillet.is_finite() || radius_fillet <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend size must be positive".to_string(),
            ));
        }
        let offset_radius = torus_minor + side * sigma * radius_fillet;
        if !offset_radius.is_finite() || offset_radius <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the torus".to_string(),
            ));
        }
        let y_center = side * radius_fillet;
        let delta_y = y_center - h;
        let radial_term = offset_radius * offset_radius - delta_y * delta_y;
        if !radial_term.is_finite() || radial_term <= tol * tol {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the torus".to_string(),
            ));
        }
        let offset_x = radial_term.sqrt();
        let mut best: Option<(f64, Point3<f64>, Point3<f64>)> = None;
        for sign in [-1.0, 1.0] {
            let x_center = torus_major + sign * offset_x;
            if x_center <= tol {
                continue;
            }
            let p_plane = center + radial * x_center;
            let center_point = center + radial * x_center + cap_normal * y_center;
            let to_center = center_point - tube_center;
            let distance = to_center.norm();
            if (distance - offset_radius).abs() > 10.0 * tol || distance <= tol {
                continue;
            }
            let p_wall = tube_center + to_center * (torus_minor / distance);
            if (p_wall - rim_point).dot(&dir_wall) <= tol
                || (p_plane - rim_point).dot(&cap_dir) <= tol
            {
                continue;
            }
            let rim_distance = (center_point - rim_point).norm();
            if best.is_none_or(|(best_rim, _, _)| rim_distance < best_rim) {
                best = Some((rim_distance, p_plane, p_wall));
            }
        }
        let Some((_, p_plane, p_wall)) = best else {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the torus or runs past the face".to_string(),
            ));
        };
        (p_plane, p_wall)
    } else {
        let (distance_a, distance_b) = rim_distances(spec, face_a, face_b, &section, tol)?;
        let (plane_distance, torus_distance) = if wall_is_torus {
            (distance_b, distance_a)
        } else {
            (distance_a, distance_b)
        };
        let p_plane = rim_point + cap_dir * plane_distance;
        let meridian_dir = Vector3::new(dir_wall.dot(&radial), dir_wall.dot(&cap_normal), 0.0);
        let dir2 = (meridian_dir.x, meridian_dir.y);
        let rim2 = (radius, 0.0_f64);
        let torus2 = (torus_major, h);
        let dvec = (rim2.0 - torus2.0, rim2.1 - torus2.1);
        let center_dist = (dvec.0 * dvec.0 + dvec.1 * dvec.1).sqrt();
        if (center_dist - torus_minor).abs() > 10.0 * tol || center_dist <= tol {
            return Err(BlendError::Degenerate(
                "torus rim meridian is inconsistent".to_string(),
            ));
        }
        let a = (center_dist * center_dist + torus_minor * torus_minor
            - torus_distance * torus_distance)
            / (2.0 * center_dist);
        let chord_sq = torus_minor * torus_minor - a * a;
        if !chord_sq.is_finite() || chord_sq < 0.0 {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the torus".to_string(),
            ));
        }
        let chord = (chord_sq.max(0.0)).sqrt();
        let base = (
            torus2.0 + dvec.0 * (a / center_dist),
            torus2.1 + dvec.1 * (a / center_dist),
        );
        let perp = (-dvec.1 / center_dist, dvec.0 / center_dist);
        let mut best = None;
        for sign in [1.0, -1.0] {
            let candidate = (
                base.0 + perp.0 * chord * sign,
                base.1 + perp.1 * chord * sign,
            );
            let trace = (candidate.0 - rim2.0) * dir2.0 + (candidate.1 - rim2.1) * dir2.1;
            if best.is_none_or(|(_, best_trace)| trace > best_trace) {
                best = Some((candidate, trace));
            }
        }
        let Some((candidate, trace)) = best else {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the torus".to_string(),
            ));
        };
        if trace <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the face".to_string(),
            ));
        }
        let p_wall = center + radial * candidate.0 + cap_normal * candidate.1;
        if (p_plane - rim_point).dot(&cap_dir) <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the face".to_string(),
            ));
        }
        (p_plane, p_wall)
    };
    let t_contact =
        meridian_seam_parameter(&seam_circle, t_rim, t_foot, p_wall, tol).ok_or_else(|| {
            BlendError::InvalidInput("the rim blend runs past the torus seam".to_string())
        })?;
    let (center_plane, radius_plane) = contact_circle(p_plane)?;
    let (center_wall, radius_wall) = contact_circle(p_wall)?;
    let y_axis = cap_normal
        .cross(&radial)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim frame".to_string()))?;
    let circle_use = |normal: &Vector3<f64>, dir: &Vector3<f64>| -> Result<Sense, BlendError> {
        if (normal.cross(&y_axis) - dir).norm() <= 1.0e-5 {
            Ok(Sense::Forward)
        } else if (normal.cross(&(-y_axis)) - dir).norm() <= 1.0e-5 {
            Ok(Sense::Reversed)
        } else {
            Err(BlendError::Degenerate(
                "rim contact circle is misoriented".to_string(),
            ))
        }
    };
    let plane_use = circle_use(&cap_normal, &cap_dir)?;
    let wall_use = circle_use(&wall_normal, &dir_wall)?;
    let band_use_plane = plane_use.flipped();
    let band_use_wall = wall_use.flipped();
    let mut builder = BodyBuilder::new();
    let mut vertex_map: Vec<Option<VertexId>> = vec![None; body.topo().len_vertices()];
    for (i, slot) in vertex_map.iter_mut().enumerate() {
        let vertex = VertexId(i as u32);
        if vertex == rim_vertex {
            continue;
        }
        let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
        let vertex_tol = body.vertex_tolerance(vertex).unwrap_or(t.linear);
        *slot = Some(builder.add_vertex_with_tolerance(point, vertex_tol));
    }
    let v_plane = builder.add_vertex_with_tolerance(p_plane, t.linear);
    let v_wall = builder.add_vertex_with_tolerance(p_wall, t.linear);
    let mut edge_map: Vec<Option<EdgeId>> = vec![None; body.topo().len_edges()];
    for (i, slot) in edge_map.iter_mut().enumerate() {
        let old_edge = EdgeId(i as u32);
        if old_edge == edge || old_edge == seam_edge {
            continue;
        }
        let geometry = body.edge(old_edge).map_err(|_| BlendError::Missing)?;
        let old_start = body
            .topo()
            .edge_start(old_edge)
            .ok_or(BlendError::Missing)?;
        let old_end = body.topo().edge_end(old_edge).ok_or(BlendError::Missing)?;
        let new_start = vertex_map[old_start.0 as usize].ok_or(BlendError::Missing)?;
        let new_end = vertex_map[old_end.0 as usize].ok_or(BlendError::Missing)?;
        let new_edge = if geometry.degenerated {
            builder
                .add_degenerated_edge(new_start, t)
                .map_err(map_build_error)?
        } else {
            builder
                .add_edge_unchecked(
                    geometry.curve.clone(),
                    geometry.range,
                    new_start,
                    new_end,
                    geometry.tolerance,
                )
                .map_err(map_build_error)?
        };
        *slot = Some(new_edge);
    }
    let plane_edge = builder
        .add_edge(
            Curve3::Circle(
                Circle3::try_new(center_plane, radial, y_axis, radius_plane)
                    .map_err(|_| BlendError::Degenerate("degenerate contact circle".to_string()))?,
            ),
            (0.0, std::f64::consts::TAU),
            v_plane,
            v_plane,
            t,
        )
        .map_err(map_build_error)?;
    let wall_edge = builder
        .add_edge(
            Curve3::Circle(
                Circle3::try_new(center_wall, radial, y_axis, radius_wall)
                    .map_err(|_| BlendError::Degenerate("degenerate contact circle".to_string()))?,
            ),
            (0.0, std::f64::consts::TAU),
            v_wall,
            v_wall,
            t,
        )
        .map_err(map_build_error)?;
    let foot_mapped = vertex_map[foot_vertex.0 as usize].ok_or(BlendError::Missing)?;
    let (new_start, new_end, seam_range) = if seam_from_rim {
        (v_wall, foot_mapped, (t_contact, t_foot))
    } else {
        (foot_mapped, v_wall, (t_foot, t_contact))
    };
    if seam_range.1 <= seam_range.0 {
        return Err(BlendError::Degenerate(
            "degenerate trimmed torus seam range".to_string(),
        ));
    }
    let new_wall_seam = builder
        .add_edge(
            Curve3::Circle(seam_circle.clone()),
            seam_range,
            new_start,
            new_end,
            t,
        )
        .map_err(map_build_error)?;
    let (band_surface, band_seam, band_sense) = if let Some(radius_fillet) = fillet_radius {
        let y_center = side * radius_fillet;
        let center_point = center + radial * radius_plane + cap_normal * y_center;
        let torus = Torus::try_new(
            center + cap_normal * y_center,
            radial,
            y_axis,
            cap_normal,
            radius_plane,
            radius_fillet,
        )
        .map_err(|_| BlendError::Degenerate("degenerate rim fillet torus".to_string()))?;
        let u_plane = (p_plane - center_point)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet contact".to_string()))?;
        let to_wall = p_wall - center_point;
        if (to_wall.norm() - radius_fillet).abs() > 10.0 * tol {
            return Err(BlendError::Degenerate(
                "rim fillet contact is off the ball".to_string(),
            ));
        }
        let u_wall = to_wall
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet contact".to_string()))?;
        let dot = u_plane.dot(&u_wall);
        if dot.abs() > 1.0 - 1.0e-9 {
            return Err(BlendError::Degenerate(
                "degenerate rim fillet section".to_string(),
            ));
        }
        let e2 = (u_wall - u_plane * dot)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet section".to_string()))?;
        let sweep = ocad_math::deterministic::atan2(u_wall.dot(&e2), dot);
        if !sweep.is_finite() || sweep <= tol {
            return Err(BlendError::Degenerate(
                "degenerate rim fillet sweep".to_string(),
            ));
        }
        let seam_circle = Circle3::try_new(center_point, u_plane, e2, radius_fillet)
            .map_err(|_| BlendError::Degenerate("degenerate rim fillet seam".to_string()))?;
        let seam = builder
            .add_edge(
                Curve3::Circle(seam_circle),
                (0.0, sweep),
                v_plane,
                v_wall,
                t,
            )
            .map_err(map_build_error)?;
        let t_use = if band_use_plane.is_forward() {
            y_axis
        } else {
            -y_axis
        };
        let loop_normal = t_use
            .cross(&e2)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet normal".to_string()))?;
        let dot = loop_normal.dot(&u_plane);
        if dot.abs() < 0.5 {
            return Ok(None);
        }
        (Surface::Torus(torus), seam, dot > 0.0)
    } else {
        let axial_plane = (p_plane - center).dot(&cap_normal);
        let axial_wall = (p_wall - center).dot(&cap_normal);
        let (z_low, r_low, z_high, r_high) = if axial_plane < axial_wall {
            (axial_plane, radius_plane, axial_wall, radius_wall)
        } else {
            (axial_wall, radius_wall, axial_plane, radius_plane)
        };
        let canonical = revolved_linear_surface(z_low, r_low, z_high, r_high, tol)?;
        let rotation = nalgebra::Matrix3::from_columns(&[radial, y_axis, cap_normal]);
        let rigid = ocad_math::Rigid3::new(rotation, center.coords);
        let local_plane = Point3::new(radius_plane, 0.0, axial_plane);
        let v_param = match &canonical {
            Surface::Cylinder(cyl) => (local_plane - cyl.origin()).dot(&cyl.axis()),
            Surface::Cone(cone) => (local_plane - cone.apex()).dot(&cone.axis()),
            _ => {
                return Err(BlendError::Degenerate(
                    "unexpected rim chamfer carrier".to_string(),
                ));
            }
        };
        let surface = canonical.transformed(&rigid);
        let natural = surface
            .evaluate(0.0, v_param)
            .map_err(|_| BlendError::Degenerate("degenerate rim chamfer carrier".to_string()))?
            .normal;
        let face_delta = p_wall - p_plane;
        let face_length = face_delta.norm();
        if face_length <= tol || !face_length.is_finite() {
            return Err(BlendError::Degenerate(
                "a rim chamfer seam has no length".to_string(),
            ));
        }
        let direction = face_delta / face_length;
        let t_use = if band_use_plane.is_forward() {
            y_axis
        } else {
            -y_axis
        };
        let loop_normal = t_use
            .cross(&direction)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim chamfer normal".to_string()))?;
        let dot = loop_normal.dot(&natural);
        if dot.abs() < 0.5 {
            return Ok(None);
        }
        let line = Line3::try_new(p_plane, direction)
            .map_err(|_| BlendError::Degenerate("degenerate rim chamfer seam".to_string()))?;
        let seam = builder
            .add_edge(Curve3::Line(line), (0.0, face_length), v_plane, v_wall, t)
            .map_err(map_build_error)?;
        (surface, seam, dot > 0.0)
    };
    let remap_loop = |loop_: &Loop| -> Result<Loop, BlendError> {
        let mut uses = Vec::with_capacity(loop_.uses.len());
        for edge_use in &loop_.uses {
            let mapped = edge_map
                .get(edge_use.edge.0 as usize)
                .and_then(|entry| *entry)
                .ok_or(BlendError::Missing)?;
            uses.push(EdgeUse {
                edge: mapped,
                sense: edge_use.sense,
            });
        }
        Ok(Loop { uses })
    };
    let mut face_map: Vec<Option<FaceId>> = vec![None; body.topo().len_faces()];
    for (i, slot) in face_map.iter_mut().enumerate() {
        let face = FaceId(i as u32);
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let old_loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        let mut new_loops = Vec::with_capacity(old_loops.len());
        if face == plane_face {
            for loop_ in old_loops {
                let mut uses = Vec::with_capacity(loop_.uses.len());
                for edge_use in &loop_.uses {
                    if edge_use.edge == edge {
                        uses.push(EdgeUse {
                            edge: plane_edge,
                            sense: plane_use,
                        });
                    } else {
                        let mapped = edge_map
                            .get(edge_use.edge.0 as usize)
                            .and_then(|entry| *entry)
                            .ok_or(BlendError::Missing)?;
                        uses.push(EdgeUse {
                            edge: mapped,
                            sense: edge_use.sense,
                        });
                    }
                }
                new_loops.push(Loop { uses });
            }
        } else if face == torus_face {
            for loop_ in old_loops {
                let mut uses = Vec::with_capacity(loop_.uses.len());
                for edge_use in &loop_.uses {
                    if edge_use.edge == edge {
                        uses.push(EdgeUse {
                            edge: wall_edge,
                            sense: wall_use,
                        });
                    } else if edge_use.edge == seam_edge {
                        uses.push(EdgeUse {
                            edge: new_wall_seam,
                            sense: edge_use.sense,
                        });
                    } else {
                        let mapped = edge_map
                            .get(edge_use.edge.0 as usize)
                            .and_then(|entry| *entry)
                            .ok_or(BlendError::Missing)?;
                        uses.push(EdgeUse {
                            edge: mapped,
                            sense: edge_use.sense,
                        });
                    }
                }
                new_loops.push(Loop { uses });
            }
        } else {
            for loop_ in old_loops {
                new_loops.push(remap_loop(loop_)?);
            }
        }
        let new_face = builder
            .add_face(geometry.surface.clone(), geometry.sense, new_loops, t)
            .map_err(map_build_error)?;
        if let Some(window) = geometry.window {
            builder
                .set_face_window(new_face, Some(window))
                .map_err(map_build_error)?;
        }
        if geometry.outer.len() == old_loops.len()
            && builder
                .set_face_outer(new_face, geometry.outer.clone())
                .is_err()
        {
            return Err(BlendError::Degenerate(
                "could not preserve a face outer-loop mask".to_string(),
            ));
        }
        for pcurve in &geometry.pcurves {
            let Some(mapped) = edge_map.get(pcurve.edge.0 as usize).copied().flatten() else {
                continue;
            };
            builder
                .add_face_pcurve_with_sense(
                    new_face,
                    mapped,
                    pcurve.curve.clone(),
                    pcurve.range,
                    pcurve.sense,
                )
                .map_err(map_build_error)?;
        }
        *slot = Some(new_face);
    }
    let band_face = builder
        .add_face(
            band_surface,
            band_sense,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: plane_edge,
                        sense: band_use_plane,
                    },
                    EdgeUse {
                        edge: band_seam,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: wall_edge,
                        sense: band_use_wall,
                    },
                    EdgeUse {
                        edge: band_seam,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            t,
        )
        .map_err(map_build_error)?;
    let shell_uses = body.topo().shell_faces(shell).ok_or(BlendError::Missing)?;
    let mut mapped_shell_uses = Vec::with_capacity(shell_uses.len() + 1);
    for use_ in shell_uses {
        let mapped = face_map[use_.face.0 as usize].ok_or(BlendError::Missing)?;
        mapped_shell_uses.push(FaceUse {
            face: mapped,
            sense: use_.sense,
        });
    }
    mapped_shell_uses.push(FaceUse {
        face: band_face,
        sense: Sense::Forward,
    });
    let new_shell = builder
        .add_shell(mapped_shell_uses, t)
        .map_err(map_build_error)?;
    builder.add_solid(new_shell).map_err(map_build_error)?;
    let result = builder.build();
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

struct RevolvedPairFace {
    face: FaceId,
    seam_edge: EdgeId,
    seam_from_rim: bool,
    foot_vertex: VertexId,
    foot_point: Point3<f64>,
    depth: f64,
    dir: Vector3<f64>,
    normal: Vector3<f64>,
}

fn try_blend_revolved_pair_rim(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.len() != 1 || body.topo().len_solids() != 1 || body.topo().len_shells() != 1 {
        return Ok(None);
    }
    let Some(&edge) = selected.iter().next() else {
        return Ok(None);
    };
    let solid = body.solid(SolidId(0)).map_err(|_| BlendError::Missing)?;
    if !solid.voids.is_empty() {
        return Ok(None);
    }
    let shell = solid.shell;
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
    if geometry.degenerated {
        return Ok(None);
    }
    let Curve3::Circle(circle) = &geometry.curve else {
        return Ok(None);
    };
    let start = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
    let end = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
    if start != end
        || ((geometry.range.1 - geometry.range.0) - std::f64::consts::TAU).abs() > 1.0e-6
    {
        return Ok(None);
    }
    let rim_vertex = start;
    let incident = body
        .topo()
        .vertex_edges(rim_vertex)
        .ok_or(BlendError::Missing)?;
    if incident.len() != 3 || !incident.contains(&edge) {
        return Ok(None);
    }
    let mut edge_faces = Vec::new();
    for i in 0..body.topo().len_faces() {
        let face = FaceId(i as u32);
        let loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        let mut count = 0usize;
        for loop_ in loops {
            for edge_use in &loop_.uses {
                if edge_use.edge == edge {
                    count += 1;
                }
            }
        }
        if count > 0 {
            if count != 1 {
                return Ok(None);
            }
            edge_faces.push(face);
        }
    }
    if edge_faces.len() != 2 {
        return Ok(None);
    }
    let center = circle.center();
    let mut supports = Vec::with_capacity(2);
    for &face in &edge_faces {
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let support = match &geometry.surface {
            Surface::Cylinder(cylinder) => RevolvedSupport::Cylinder(cylinder.clone()),
            Surface::Cone(cone) => {
                if cone.semi_angle() <= 0.0 {
                    return Ok(None);
                }
                RevolvedSupport::Cone(cone.clone())
            }
            _ => return Ok(None),
        };
        let axis = support.axis();
        if circle.normal().dot(&axis).abs() < 1.0 - 1.0e-7 {
            return Ok(None);
        }
        let relative = center - support.axis_origin();
        let axial = relative.dot(&axis);
        let radial_offset = relative - axis * axial;
        let Some(expected) = support.expected_radius(axial, tol) else {
            return Ok(None);
        };
        if radial_offset.norm() > tol || (circle.radius() - expected).abs() > tol {
            return Ok(None);
        }
        supports.push(support);
    }
    let axis_hat = supports[0].axis();
    if supports[1].axis().cross(&axis_hat).norm() > 1.0e-6 {
        return Ok(None);
    }
    let rim_point = body.point(rim_vertex).map_err(|_| BlendError::Missing)?;
    let radial_raw = rim_point - center;
    if (radial_raw.norm() - circle.radius()).abs() > tol {
        return Ok(None);
    }
    let radial = radial_raw
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim radial".to_string()))?;
    if radial.dot(&axis_hat).abs() > 1.0e-6 {
        return Ok(None);
    }
    let t_forward = circle
        .normal()
        .cross(&radial)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim tangent".to_string()))?;
    let mut face_data = Vec::with_capacity(2);
    for (&face, support) in edge_faces.iter().zip(&supports) {
        let loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        if loops.len() != 1 {
            return Ok(None);
        }
        let loop_ = &loops[0];
        let mut counts: BTreeMap<EdgeId, usize> = BTreeMap::new();
        for edge_use in &loop_.uses {
            *counts.entry(edge_use.edge).or_default() += 1;
        }
        if counts.get(&edge).copied() != Some(1) {
            return Ok(None);
        }
        let mut seam_edge = None;
        for (&wall_edge, &count) in &counts {
            if wall_edge == edge {
                continue;
            }
            let wall_geometry = body.edge(wall_edge).map_err(|_| BlendError::Missing)?;
            match &wall_geometry.curve {
                Curve3::Line(_) if count == 2 => {
                    if seam_edge.is_some() {
                        return Ok(None);
                    }
                    seam_edge = Some(wall_edge);
                }
                Curve3::Line(_) | Curve3::Circle(_) => {}
                _ => return Ok(None),
            }
        }
        let Some(seam_edge) = seam_edge else {
            return Ok(None);
        };
        let rim_use = loop_
            .uses
            .iter()
            .find(|edge_use| edge_use.edge == edge)
            .ok_or(BlendError::Missing)?
            .sense;
        let seam_start = body
            .topo()
            .edge_start(seam_edge)
            .ok_or(BlendError::Missing)?;
        let seam_end = body.topo().edge_end(seam_edge).ok_or(BlendError::Missing)?;
        let (foot_vertex, seam_from_rim) = if seam_start == rim_vertex && seam_end != rim_vertex {
            (seam_end, true)
        } else if seam_end == rim_vertex && seam_start != rim_vertex {
            (seam_start, false)
        } else {
            return Ok(None);
        };
        let foot_point = body.point(foot_vertex).map_err(|_| BlendError::Missing)?;
        let delta = foot_point - rim_point;
        let depth = delta.norm();
        if !depth.is_finite() || depth <= tol {
            return Ok(None);
        }
        let dir = delta / depth;
        let axis = support.axis();
        match support {
            RevolvedSupport::Cylinder(_) => {
                if dir.dot(&axis).abs() < 1.0 - 1.0e-7 {
                    return Ok(None);
                }
            }
            RevolvedSupport::Cone(cone) => {
                let slope = ocad_math::deterministic::tan(cone.semi_angle());
                let Some(generator) = (axis + radial * slope).try_normalize(1.0e-9) else {
                    return Ok(None);
                };
                if dir.cross(&generator).norm() > 1.0e-5 {
                    return Ok(None);
                }
            }
        }
        if dir.dot(&t_forward).abs() > 1.0e-5 {
            return Ok(None);
        }
        let t_loop = if rim_use.is_forward() {
            t_forward
        } else {
            -t_forward
        };
        let normal = t_loop
            .cross(&dir)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim face normal".to_string()))?;
        let natural = match support {
            RevolvedSupport::Cylinder(_) => radial,
            RevolvedSupport::Cone(cone) => {
                radial * ocad_math::deterministic::cos(cone.semi_angle())
                    - axis * ocad_math::deterministic::sin(cone.semi_angle())
            }
        };
        if normal.cross(&natural).norm() > 1.0e-5 {
            return Ok(None);
        }
        face_data.push(RevolvedPairFace {
            face,
            seam_edge,
            seam_from_rim,
            foot_vertex,
            foot_point,
            depth,
            dir,
            normal,
        });
    }
    if face_data[0].seam_edge == face_data[1].seam_edge
        || !incident.contains(&face_data[0].seam_edge)
        || !incident.contains(&face_data[1].seam_edge)
    {
        return Ok(None);
    }
    let c1 = face_data[0].dir.dot(&face_data[1].normal);
    let c2 = face_data[1].dir.dot(&face_data[0].normal);
    let convex = if c1 < -t.angular && c2 < -t.angular {
        true
    } else if c1 > t.angular && c2 > t.angular {
        false
    } else {
        return Err(BlendError::Unsupported(
            "tangent or near-tangent face pair is not blended yet".to_string(),
        ));
    };
    let (ia, ib) = if face_data[0].face < face_data[1].face {
        (0, 1)
    } else {
        (1, 0)
    };
    let fa = &face_data[ia];
    let fb = &face_data[ib];
    let fillet_radius = match spec {
        BlendSpec::Fillet { radius } => Some(radius),
        BlendSpec::Chamfer(_) => None,
    };
    let (pa, pb) = if let Some(radius_fillet) = fillet_radius {
        if !radius_fillet.is_finite() || radius_fillet <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend size must be positive".to_string(),
            ));
        }
        let cos_phi = fa.dir.dot(&fb.dir);
        if cos_phi.abs() > 1.0 - 1.0e-9 {
            return Err(BlendError::InvalidInput(
                "the rim faces are tangent".to_string(),
            ));
        }
        let phi = ocad_math::deterministic::acos(cos_phi.clamp(-1.0, 1.0));
        let sin_phi = ocad_math::deterministic::sin(phi);
        if !sin_phi.is_finite() || sin_phi <= tol {
            return Err(BlendError::Degenerate(
                "degenerate rim wedge angle".to_string(),
            ));
        }
        let tangent = radius_fillet * (1.0 + cos_phi) / sin_phi;
        if !tangent.is_finite() || tangent <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend size must be positive".to_string(),
            ));
        }
        if fa.depth - tangent <= tol || fb.depth - tangent <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the wall".to_string(),
            ));
        }
        (rim_point + fa.dir * tangent, rim_point + fb.dir * tangent)
    } else {
        let section = RimSection {
            origin: rim_point,
            wall_dir: fa.dir,
            cap_dir: fb.dir,
            wall_normal: fa.normal,
            cap_normal: fb.normal,
            convex,
        };
        let (distance_a, distance_b) = rim_distances(spec, fa.face, fb.face, &section, tol)?;
        if fa.depth - distance_a <= tol || fb.depth - distance_b <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the wall".to_string(),
            ));
        }
        (
            rim_point + fa.dir * distance_a,
            rim_point + fb.dir * distance_b,
        )
    };
    let trace_a = (pa - rim_point).dot(&fa.dir);
    let trace_b = (pb - rim_point).dot(&fb.dir);
    if trace_a <= tol || trace_b <= tol {
        return Err(BlendError::InvalidInput(
            "the rim blend size must be positive".to_string(),
        ));
    }
    let contact_circle = |point: Point3<f64>| -> Result<(Point3<f64>, f64), BlendError> {
        let delta = point - center;
        let axial = delta.dot(&axis_hat);
        let radial_coord = delta.dot(&radial);
        let off = delta - axis_hat * axial - radial * radial_coord;
        if off.norm() > 10.0 * tol {
            return Err(BlendError::Degenerate(
                "rim contact is off its meridian".to_string(),
            ));
        }
        if !radial_coord.is_finite() || radial_coord <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the face".to_string(),
            ));
        }
        Ok((center + axis_hat * axial, radial_coord))
    };
    let (center_a, radius_a) = contact_circle(pa)?;
    let (center_b, radius_b) = contact_circle(pb)?;
    let y_axis = axis_hat
        .cross(&radial)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim frame".to_string()))?;
    let circle_use = |normal: &Vector3<f64>, dir: &Vector3<f64>| -> Result<Sense, BlendError> {
        if (normal.cross(&y_axis) - dir).norm() <= 1.0e-5 {
            Ok(Sense::Forward)
        } else if (normal.cross(&(-y_axis)) - dir).norm() <= 1.0e-5 {
            Ok(Sense::Reversed)
        } else {
            Err(BlendError::Degenerate(
                "rim contact circle is misoriented".to_string(),
            ))
        }
    };
    let face_use_a = circle_use(&fa.normal, &fa.dir)?;
    let face_use_b = circle_use(&fb.normal, &fb.dir)?;
    let band_use_a = face_use_a.flipped();
    let band_use_b = face_use_b.flipped();
    let mut builder = BodyBuilder::new();
    let mut vertex_map: Vec<Option<VertexId>> = vec![None; body.topo().len_vertices()];
    for (i, slot) in vertex_map.iter_mut().enumerate() {
        let vertex = VertexId(i as u32);
        if vertex == rim_vertex {
            continue;
        }
        let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
        let vertex_tol = body.vertex_tolerance(vertex).unwrap_or(t.linear);
        *slot = Some(builder.add_vertex_with_tolerance(point, vertex_tol));
    }
    let v_a = builder.add_vertex_with_tolerance(pa, t.linear);
    let v_b = builder.add_vertex_with_tolerance(pb, t.linear);
    let mut edge_map: Vec<Option<EdgeId>> = vec![None; body.topo().len_edges()];
    for (i, slot) in edge_map.iter_mut().enumerate() {
        let old_edge = EdgeId(i as u32);
        if old_edge == edge || old_edge == fa.seam_edge || old_edge == fb.seam_edge {
            continue;
        }
        let geometry = body.edge(old_edge).map_err(|_| BlendError::Missing)?;
        let old_start = body
            .topo()
            .edge_start(old_edge)
            .ok_or(BlendError::Missing)?;
        let old_end = body.topo().edge_end(old_edge).ok_or(BlendError::Missing)?;
        let new_start = vertex_map[old_start.0 as usize].ok_or(BlendError::Missing)?;
        let new_end = vertex_map[old_end.0 as usize].ok_or(BlendError::Missing)?;
        let new_edge = if geometry.degenerated {
            builder
                .add_degenerated_edge(new_start, t)
                .map_err(map_build_error)?
        } else {
            builder
                .add_edge_unchecked(
                    geometry.curve.clone(),
                    geometry.range,
                    new_start,
                    new_end,
                    geometry.tolerance,
                )
                .map_err(map_build_error)?
        };
        *slot = Some(new_edge);
    }
    let edge_a = builder
        .add_edge(
            Curve3::Circle(
                Circle3::try_new(center_a, radial, y_axis, radius_a)
                    .map_err(|_| BlendError::Degenerate("degenerate contact circle".to_string()))?,
            ),
            (0.0, std::f64::consts::TAU),
            v_a,
            v_a,
            t,
        )
        .map_err(map_build_error)?;
    let edge_b = builder
        .add_edge(
            Curve3::Circle(
                Circle3::try_new(center_b, radial, y_axis, radius_b)
                    .map_err(|_| BlendError::Degenerate("degenerate contact circle".to_string()))?,
            ),
            (0.0, std::f64::consts::TAU),
            v_b,
            v_b,
            t,
        )
        .map_err(map_build_error)?;
    let make_seam = |builder: &mut BodyBuilder,
                     face: &RevolvedPairFace,
                     point: Point3<f64>,
                     new_vertex: VertexId|
     -> Result<EdgeId, BlendError> {
        let foot_vertex = vertex_map[face.foot_vertex.0 as usize].ok_or(BlendError::Missing)?;
        let (start_vertex, end_vertex, start_point, end_point) = if face.seam_from_rim {
            (new_vertex, foot_vertex, point, face.foot_point)
        } else {
            (foot_vertex, new_vertex, face.foot_point, point)
        };
        let delta = end_point - start_point;
        let length = delta.norm();
        if length <= tol || !length.is_finite() {
            return Err(BlendError::Degenerate(
                "a rim seam has no length".to_string(),
            ));
        }
        let line = Line3::try_new(start_point, delta / length)
            .map_err(|_| BlendError::Degenerate("degenerate rim seam".to_string()))?;
        builder
            .add_edge(
                Curve3::Line(line),
                (0.0, length),
                start_vertex,
                end_vertex,
                t,
            )
            .map_err(map_build_error)
    };
    let new_seam_a = make_seam(&mut builder, fa, pa, v_a)?;
    let new_seam_b = make_seam(&mut builder, fb, pb, v_b)?;
    let (band_surface, band_seam, band_sense) = if let Some(radius_fillet) = fillet_radius {
        let cos_phi = fa.dir.dot(&fb.dir);
        let sin_phi =
            ocad_math::deterministic::sin(ocad_math::deterministic::acos(cos_phi.clamp(-1.0, 1.0)));
        if sin_phi <= tol {
            return Err(BlendError::Degenerate(
                "degenerate rim wedge angle".to_string(),
            ));
        }
        let center_point = rim_point + (fa.dir + fb.dir) * (radius_fillet / sin_phi);
        let major = (center_point - center).dot(&radial);
        if !major.is_finite() || major <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend collapses on the axis".to_string(),
            ));
        }
        let axial = (center_point - center).dot(&axis_hat);
        let torus = Torus::try_new(
            center + axis_hat * axial,
            radial,
            y_axis,
            axis_hat,
            major,
            radius_fillet,
        )
        .map_err(|_| BlendError::Degenerate("degenerate rim fillet torus".to_string()))?;
        let u_a = (pa - center_point)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet contact".to_string()))?;
        let to_b = pb - center_point;
        if (to_b.norm() - radius_fillet).abs() > 10.0 * tol {
            return Err(BlendError::Degenerate(
                "rim fillet contact is off the ball".to_string(),
            ));
        }
        let u_b = to_b
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet contact".to_string()))?;
        let dot = u_a.dot(&u_b);
        if dot.abs() > 1.0 - 1.0e-9 {
            return Err(BlendError::Degenerate(
                "degenerate rim fillet section".to_string(),
            ));
        }
        let e2 = (u_b - u_a * dot)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet section".to_string()))?;
        let sweep = ocad_math::deterministic::atan2(u_b.dot(&e2), dot);
        if !sweep.is_finite() || sweep <= tol {
            return Err(BlendError::Degenerate(
                "degenerate rim fillet sweep".to_string(),
            ));
        }
        let seam_circle = Circle3::try_new(center_point, u_a, e2, radius_fillet)
            .map_err(|_| BlendError::Degenerate("degenerate rim fillet seam".to_string()))?;
        let seam = builder
            .add_edge(Curve3::Circle(seam_circle), (0.0, sweep), v_a, v_b, t)
            .map_err(map_build_error)?;
        let t_use = if band_use_a.is_forward() {
            y_axis
        } else {
            -y_axis
        };
        let loop_normal = t_use
            .cross(&e2)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet normal".to_string()))?;
        let dot = loop_normal.dot(&u_a);
        if dot.abs() < 0.5 {
            return Ok(None);
        }
        (Surface::Torus(torus), seam, dot > 0.0)
    } else {
        let axial_a = (pa - center).dot(&axis_hat);
        let axial_b = (pb - center).dot(&axis_hat);
        let (z_low, r_low, z_high, r_high) = if axial_a < axial_b {
            (axial_a, radius_a, axial_b, radius_b)
        } else {
            (axial_b, radius_b, axial_a, radius_a)
        };
        let canonical = revolved_linear_surface(z_low, r_low, z_high, r_high, tol)?;
        let rotation = nalgebra::Matrix3::from_columns(&[radial, y_axis, axis_hat]);
        let rigid = ocad_math::Rigid3::new(rotation, center.coords);
        let local_a = Point3::new(radius_a, 0.0, axial_a);
        let v_param = match &canonical {
            Surface::Cylinder(cyl) => (local_a - cyl.origin()).dot(&cyl.axis()),
            Surface::Cone(cone) => (local_a - cone.apex()).dot(&cone.axis()),
            _ => {
                return Err(BlendError::Degenerate(
                    "unexpected rim chamfer carrier".to_string(),
                ));
            }
        };
        let surface = canonical.transformed(&rigid);
        let natural = surface
            .evaluate(0.0, v_param)
            .map_err(|_| BlendError::Degenerate("degenerate rim chamfer carrier".to_string()))?
            .normal;
        let face_delta = pb - pa;
        let face_length = face_delta.norm();
        if face_length <= tol || !face_length.is_finite() {
            return Err(BlendError::Degenerate(
                "a rim chamfer seam has no length".to_string(),
            ));
        }
        let direction = face_delta / face_length;
        let t_use = if band_use_a.is_forward() {
            y_axis
        } else {
            -y_axis
        };
        let loop_normal = t_use
            .cross(&direction)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim chamfer normal".to_string()))?;
        let dot = loop_normal.dot(&natural);
        if dot.abs() < 0.5 {
            return Ok(None);
        }
        let line = Line3::try_new(pa, direction)
            .map_err(|_| BlendError::Degenerate("degenerate rim chamfer seam".to_string()))?;
        let seam = builder
            .add_edge(Curve3::Line(line), (0.0, face_length), v_a, v_b, t)
            .map_err(map_build_error)?;
        (surface, seam, dot > 0.0)
    };
    let remap_loop = |loop_: &Loop| -> Result<Loop, BlendError> {
        let mut uses = Vec::with_capacity(loop_.uses.len());
        for edge_use in &loop_.uses {
            let mapped = edge_map
                .get(edge_use.edge.0 as usize)
                .and_then(|entry| *entry)
                .ok_or(BlendError::Missing)?;
            uses.push(EdgeUse {
                edge: mapped,
                sense: edge_use.sense,
            });
        }
        Ok(Loop { uses })
    };
    let mut face_map: Vec<Option<FaceId>> = vec![None; body.topo().len_faces()];
    for (i, slot) in face_map.iter_mut().enumerate() {
        let face = FaceId(i as u32);
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let old_loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        let mut new_loops = Vec::with_capacity(old_loops.len());
        if face == fa.face || face == fb.face {
            let (new_edge, edge_sense, new_seam, old_seam) = if face == fa.face {
                (edge_a, face_use_a, new_seam_a, fa.seam_edge)
            } else {
                (edge_b, face_use_b, new_seam_b, fb.seam_edge)
            };
            for loop_ in old_loops {
                let mut uses = Vec::with_capacity(loop_.uses.len());
                for edge_use in &loop_.uses {
                    if edge_use.edge == edge {
                        uses.push(EdgeUse {
                            edge: new_edge,
                            sense: edge_sense,
                        });
                    } else if edge_use.edge == old_seam {
                        uses.push(EdgeUse {
                            edge: new_seam,
                            sense: edge_use.sense,
                        });
                    } else {
                        let mapped = edge_map
                            .get(edge_use.edge.0 as usize)
                            .and_then(|entry| *entry)
                            .ok_or(BlendError::Missing)?;
                        uses.push(EdgeUse {
                            edge: mapped,
                            sense: edge_use.sense,
                        });
                    }
                }
                new_loops.push(Loop { uses });
            }
        } else {
            for loop_ in old_loops {
                new_loops.push(remap_loop(loop_)?);
            }
        }
        let new_face = builder
            .add_face(geometry.surface.clone(), geometry.sense, new_loops, t)
            .map_err(map_build_error)?;
        if let Some(window) = geometry.window {
            builder
                .set_face_window(new_face, Some(window))
                .map_err(map_build_error)?;
        }
        if geometry.outer.len() == old_loops.len()
            && builder
                .set_face_outer(new_face, geometry.outer.clone())
                .is_err()
        {
            return Err(BlendError::Degenerate(
                "could not preserve a face outer-loop mask".to_string(),
            ));
        }
        for pcurve in &geometry.pcurves {
            let Some(mapped) = edge_map.get(pcurve.edge.0 as usize).copied().flatten() else {
                continue;
            };
            builder
                .add_face_pcurve_with_sense(
                    new_face,
                    mapped,
                    pcurve.curve.clone(),
                    pcurve.range,
                    pcurve.sense,
                )
                .map_err(map_build_error)?;
        }
        *slot = Some(new_face);
    }
    let band_face = builder
        .add_face(
            band_surface,
            band_sense,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: edge_a,
                        sense: band_use_a,
                    },
                    EdgeUse {
                        edge: band_seam,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: edge_b,
                        sense: band_use_b,
                    },
                    EdgeUse {
                        edge: band_seam,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            t,
        )
        .map_err(map_build_error)?;
    let shell_uses = body.topo().shell_faces(shell).ok_or(BlendError::Missing)?;
    let mut mapped_shell_uses = Vec::with_capacity(shell_uses.len() + 1);
    for use_ in shell_uses {
        let mapped = face_map[use_.face.0 as usize].ok_or(BlendError::Missing)?;
        mapped_shell_uses.push(FaceUse {
            face: mapped,
            sense: use_.sense,
        });
    }
    mapped_shell_uses.push(FaceUse {
        face: band_face,
        sense: Sense::Forward,
    });
    let new_shell = builder
        .add_shell(mapped_shell_uses, t)
        .map_err(map_build_error)?;
    builder.add_solid(new_shell).map_err(map_build_error)?;
    let result = builder.build();
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

fn try_blend_sphere_revolved_rim(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.len() != 1 || body.topo().len_solids() != 1 || body.topo().len_shells() != 1 {
        return Ok(None);
    }
    let Some(&edge) = selected.iter().next() else {
        return Ok(None);
    };
    let solid = body.solid(SolidId(0)).map_err(|_| BlendError::Missing)?;
    if !solid.voids.is_empty() {
        return Ok(None);
    }
    let shell = solid.shell;
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
    if geometry.degenerated {
        return Ok(None);
    }
    let Curve3::Circle(circle) = &geometry.curve else {
        return Ok(None);
    };
    let start = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
    let end = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
    if start != end
        || ((geometry.range.1 - geometry.range.0) - std::f64::consts::TAU).abs() > 1.0e-6
    {
        return Ok(None);
    }
    let rim_vertex = start;
    let incident = body
        .topo()
        .vertex_edges(rim_vertex)
        .ok_or(BlendError::Missing)?;
    if incident.len() != 3 || !incident.contains(&edge) {
        return Ok(None);
    }
    let mut edge_faces = Vec::new();
    for i in 0..body.topo().len_faces() {
        let face = FaceId(i as u32);
        let loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        let mut count = 0usize;
        for loop_ in loops {
            for edge_use in &loop_.uses {
                if edge_use.edge == edge {
                    count += 1;
                }
            }
        }
        if count > 0 {
            if count != 1 {
                return Ok(None);
            }
            edge_faces.push(face);
        }
    }
    if edge_faces.len() != 2 {
        return Ok(None);
    }
    let (sphere_face, rev_face) = if matches!(
        &body
            .face(edge_faces[0])
            .map_err(|_| BlendError::Missing)?
            .surface,
        Surface::Sphere(_)
    ) {
        (edge_faces[0], edge_faces[1])
    } else {
        (edge_faces[1], edge_faces[0])
    };
    let sphere_geometry = body.face(sphere_face).map_err(|_| BlendError::Missing)?;
    let Surface::Sphere(sphere) = &sphere_geometry.surface else {
        return Ok(None);
    };
    let rev_geometry = body.face(rev_face).map_err(|_| BlendError::Missing)?;
    let support = match &rev_geometry.surface {
        Surface::Cylinder(cylinder) => RevolvedSupport::Cylinder(cylinder.clone()),
        Surface::Cone(cone) => {
            if cone.semi_angle() <= 0.0 {
                return Ok(None);
            }
            RevolvedSupport::Cone(cone.clone())
        }
        _ => return Ok(None),
    };
    let axis_hat = support.axis();
    let center = circle.center();
    let relative = center - support.axis_origin();
    let axial_center = relative.dot(&axis_hat);
    let radial_offset = relative - axis_hat * axial_center;
    let Some(expected) = support.expected_radius(axial_center, tol) else {
        return Ok(None);
    };
    let sphere_center = sphere.center();
    let sphere_radius = sphere.radius();
    let sphere_relative = sphere_center - center;
    if radial_offset.norm() > tol
        || (circle.radius() - expected).abs() > tol
        || circle.normal().dot(&axis_hat).abs() < 1.0 - 1.0e-7
        || sphere_relative.cross(&axis_hat).norm() > 10.0 * tol
    {
        return Ok(None);
    }
    let rim_point = body.point(rim_vertex).map_err(|_| BlendError::Missing)?;
    if ((rim_point - sphere_center).norm() - sphere_radius).abs() > tol {
        return Ok(None);
    }
    let radial_raw = rim_point - center;
    if (radial_raw.norm() - circle.radius()).abs() > tol {
        return Ok(None);
    }
    let radial = radial_raw
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim radial".to_string()))?;
    if radial.dot(&axis_hat).abs() > 1.0e-6 {
        return Ok(None);
    }
    let t_forward = circle
        .normal()
        .cross(&radial)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim tangent".to_string()))?;
    let rev_loops = body
        .topo()
        .face_loops(rev_face)
        .ok_or(BlendError::Missing)?;
    if rev_loops.len() != 1 {
        return Ok(None);
    }
    let rev_loop = &rev_loops[0];
    let mut rev_counts: BTreeMap<EdgeId, usize> = BTreeMap::new();
    for edge_use in &rev_loop.uses {
        *rev_counts.entry(edge_use.edge).or_default() += 1;
    }
    if rev_counts.get(&edge).copied() != Some(1) {
        return Ok(None);
    }
    let mut rev_seam_edge = None;
    for (&other, &count) in &rev_counts {
        if other == edge {
            continue;
        }
        let g = body.edge(other).map_err(|_| BlendError::Missing)?;
        match &g.curve {
            Curve3::Line(_) if count == 2 => {
                if rev_seam_edge.is_some() {
                    return Ok(None);
                }
                rev_seam_edge = Some(other);
            }
            Curve3::Line(_) | Curve3::Circle(_) => {}
            _ => return Ok(None),
        }
    }
    let Some(rev_seam_edge) = rev_seam_edge else {
        return Ok(None);
    };
    let rev_rim_use = rev_loop
        .uses
        .iter()
        .find(|use_| use_.edge == edge)
        .ok_or(BlendError::Missing)?
        .sense;
    let rev_seam_start = body
        .topo()
        .edge_start(rev_seam_edge)
        .ok_or(BlendError::Missing)?;
    let rev_seam_end = body
        .topo()
        .edge_end(rev_seam_edge)
        .ok_or(BlendError::Missing)?;
    let (rev_foot_vertex, rev_seam_from_rim) =
        if rev_seam_start == rim_vertex && rev_seam_end != rim_vertex {
            (rev_seam_end, true)
        } else if rev_seam_end == rim_vertex && rev_seam_start != rim_vertex {
            (rev_seam_start, false)
        } else {
            return Ok(None);
        };
    let rev_foot_point = body
        .point(rev_foot_vertex)
        .map_err(|_| BlendError::Missing)?;
    let rev_delta = rev_foot_point - rim_point;
    let rev_depth = rev_delta.norm();
    if !rev_depth.is_finite() || rev_depth <= tol {
        return Ok(None);
    }
    let rev_dir = rev_delta / rev_depth;
    match &support {
        RevolvedSupport::Cylinder(_) => {
            if rev_dir.dot(&axis_hat).abs() < 1.0 - 1.0e-7 {
                return Ok(None);
            }
        }
        RevolvedSupport::Cone(cone) => {
            let slope = ocad_math::deterministic::tan(cone.semi_angle());
            let Some(generator) = (axis_hat + radial * slope).try_normalize(1.0e-9) else {
                return Ok(None);
            };
            if rev_dir.cross(&generator).norm() > 1.0e-5 {
                return Ok(None);
            }
        }
    }
    if rev_dir.dot(&t_forward).abs() > 1.0e-5 {
        return Ok(None);
    }
    let rev_t_loop = if rev_rim_use.is_forward() {
        t_forward
    } else {
        -t_forward
    };
    let rev_normal = rev_t_loop
        .cross(&rev_dir)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim wall normal".to_string()))?;
    let rev_natural = match &support {
        RevolvedSupport::Cylinder(_) => radial,
        RevolvedSupport::Cone(cone) => {
            radial * ocad_math::deterministic::cos(cone.semi_angle())
                - axis_hat * ocad_math::deterministic::sin(cone.semi_angle())
        }
    };
    if rev_normal.cross(&rev_natural).norm() > 1.0e-5 {
        return Ok(None);
    }
    let sphere_loops = body
        .topo()
        .face_loops(sphere_face)
        .ok_or(BlendError::Missing)?;
    if sphere_loops.len() != 1 {
        return Ok(None);
    }
    let sphere_loop = &sphere_loops[0];
    let mut sphere_counts: BTreeMap<EdgeId, usize> = BTreeMap::new();
    for edge_use in &sphere_loop.uses {
        *sphere_counts.entry(edge_use.edge).or_default() += 1;
    }
    if sphere_counts.get(&edge).copied() != Some(1) {
        return Ok(None);
    }
    let mut sphere_seam_edge = None;
    let mut sphere_seam_circle = None;
    for (&other, &count) in &sphere_counts {
        if other == edge {
            continue;
        }
        let g = body.edge(other).map_err(|_| BlendError::Missing)?;
        match &g.curve {
            Curve3::Circle(sc) if count == 2 => {
                if sphere_seam_edge.is_some()
                    || (sc.center() - sphere_center).norm() > tol
                    || (sc.radius() - sphere_radius).abs() > tol
                    || sc.normal().dot(&radial).abs() > 1.0e-5
                    || sc.normal().dot(&axis_hat).abs() > 1.0e-5
                {
                    return Ok(None);
                }
                sphere_seam_edge = Some(other);
                sphere_seam_circle = Some(sc.clone());
            }
            Curve3::Line(_) if count == 2 => return Ok(None),
            Curve3::Line(_) | Curve3::Circle(_) => {}
            _ => return Ok(None),
        }
    }
    let Some(sphere_seam_edge) = sphere_seam_edge else {
        return Ok(None);
    };
    let Some(sphere_seam_circle) = sphere_seam_circle else {
        return Ok(None);
    };
    let sphere_rim_use = sphere_loop
        .uses
        .iter()
        .find(|use_| use_.edge == edge)
        .ok_or(BlendError::Missing)?
        .sense;
    let sphere_seam_start = body
        .topo()
        .edge_start(sphere_seam_edge)
        .ok_or(BlendError::Missing)?;
    let sphere_seam_end = body
        .topo()
        .edge_end(sphere_seam_edge)
        .ok_or(BlendError::Missing)?;
    let (sphere_foot_vertex, sphere_seam_from_rim) =
        if sphere_seam_start == rim_vertex && sphere_seam_end != rim_vertex {
            (sphere_seam_end, true)
        } else if sphere_seam_end == rim_vertex && sphere_seam_start != rim_vertex {
            (sphere_seam_start, false)
        } else {
            return Ok(None);
        };
    let sphere_seam_geometry = body
        .edge(sphere_seam_edge)
        .map_err(|_| BlendError::Missing)?;
    let sphere_t_rim = if sphere_seam_from_rim {
        sphere_seam_geometry.range.0
    } else {
        sphere_seam_geometry.range.1
    };
    let sphere_t_foot = if sphere_seam_from_rim {
        sphere_seam_geometry.range.1
    } else {
        sphere_seam_geometry.range.0
    };
    let sphere_dir = if sphere_seam_from_rim {
        sphere_seam_circle.derivative(sphere_t_rim)
    } else {
        -sphere_seam_circle.derivative(sphere_t_rim)
    };
    let sphere_dir = sphere_dir
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate sphere seam tangent".to_string()))?;
    let sphere_radial = (rim_point - sphere_center)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate sphere rim normal".to_string()))?;
    if sphere_dir.dot(&sphere_radial).abs() > 1.0e-5 || sphere_dir.dot(&t_forward).abs() > 1.0e-5 {
        return Ok(None);
    }
    let sphere_t_loop = if sphere_rim_use.is_forward() {
        t_forward
    } else {
        -t_forward
    };
    let sphere_normal = sphere_t_loop
        .cross(&sphere_dir)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate sphere rim normal".to_string()))?;
    if sphere_normal.cross(&sphere_radial).norm() > 1.0e-5 {
        return Ok(None);
    }
    let sigma_sphere = if sphere_normal.dot(&sphere_radial) > 0.0 {
        1.0
    } else {
        -1.0
    };
    if rev_seam_edge == sphere_seam_edge
        || !incident.contains(&rev_seam_edge)
        || !incident.contains(&sphere_seam_edge)
    {
        return Ok(None);
    }
    let c1 = rev_dir.dot(&sphere_normal);
    let c2 = sphere_dir.dot(&rev_normal);
    let convex = if c1 < -t.angular && c2 < -t.angular {
        true
    } else if c1 > t.angular && c2 > t.angular {
        false
    } else {
        return Err(BlendError::Unsupported(
            "tangent or near-tangent face pair is not blended yet".to_string(),
        ));
    };
    let (face_a, face_b) = if rev_face < sphere_face {
        (rev_face, sphere_face)
    } else {
        (sphere_face, rev_face)
    };
    let rev_is_a = rev_face == face_a;
    let (dir_a, normal_a, dir_b, normal_b) = if rev_is_a {
        (rev_dir, rev_normal, sphere_dir, sphere_normal)
    } else {
        (sphere_dir, sphere_normal, rev_dir, rev_normal)
    };
    let section = RimSection {
        origin: rim_point,
        wall_dir: dir_a,
        cap_dir: dir_b,
        wall_normal: normal_a,
        cap_normal: normal_b,
        convex,
    };
    let fillet_radius = match spec {
        BlendSpec::Fillet { radius } => Some(radius),
        BlendSpec::Chamfer(_) => None,
    };
    let side = if convex { -1.0 } else { 1.0 };
    let h_s = (sphere_center - center).dot(&axis_hat);
    let rim2 = (circle.radius(), 0.0_f64);
    let sphere2 = (0.0_f64, h_s);
    let rev_dir2 = (rev_dir.dot(&radial), rev_dir.dot(&axis_hat));
    let rev_normal2 = (rev_normal.dot(&radial), rev_normal.dot(&axis_hat));
    let sphere_dir2 = (sphere_dir.dot(&radial), sphere_dir.dot(&axis_hat));
    let (p_rev, p_sphere, t_sphere_contact) = if let Some(radius_fillet) = fillet_radius {
        if !radius_fillet.is_finite() || radius_fillet <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend size must be positive".to_string(),
            ));
        }
        let offset_sphere = sphere_radius + side * sigma_sphere * radius_fillet;
        if !offset_sphere.is_finite() || offset_sphere <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the sphere".to_string(),
            ));
        }
        let p0 = (
            rim2.0 + side * radius_fillet * rev_normal2.0 - sphere2.0,
            rim2.1 + side * radius_fillet * rev_normal2.1 - sphere2.1,
        );
        let b = p0.0 * rev_dir2.0 + p0.1 * rev_dir2.1;
        let c = p0.0 * p0.0 + p0.1 * p0.1 - offset_sphere * offset_sphere;
        let disc = b * b - c;
        if !disc.is_finite() || disc < 0.0 {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the revolved wall".to_string(),
            ));
        }
        let root = disc.sqrt();
        let mut best: Option<(f64, Point3<f64>, Point3<f64>, f64)> = None;
        for t_candidate in [-b - root, -b + root] {
            if t_candidate <= tol || rev_depth - t_candidate <= tol {
                continue;
            }
            let center2 = (
                rim2.0 + side * radius_fillet * rev_normal2.0 + t_candidate * rev_dir2.0,
                rim2.1 + side * radius_fillet * rev_normal2.1 + t_candidate * rev_dir2.1,
            );
            let center3 = center + radial * center2.0 + axis_hat * center2.1;
            let to_center = center3 - sphere_center;
            let dist = to_center.norm();
            if dist <= tol || (dist - offset_sphere).abs() > 10.0 * tol {
                continue;
            }
            let p_sphere = sphere_center + to_center * (sphere_radius / dist);
            let p_rev = rim_point + rev_dir * t_candidate;
            if (p_sphere - rim_point).dot(&sphere_dir) <= tol {
                continue;
            }
            let Some(t_contact) = meridian_seam_parameter(
                &sphere_seam_circle,
                sphere_t_rim,
                sphere_t_foot,
                p_sphere,
                tol,
            ) else {
                continue;
            };
            if best.is_none_or(|(best_t, _, _, _)| t_candidate < best_t) {
                best = Some((t_candidate, p_rev, p_sphere, t_contact));
            }
        }
        let Some((_, p_rev, p_sphere, t_contact)) = best else {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the wall or sphere seam".to_string(),
            ));
        };
        (p_rev, p_sphere, t_contact)
    } else {
        let (distance_a, distance_b) = rim_distances(spec, face_a, face_b, &section, tol)?;
        let (rev_distance, sphere_distance) = if rev_is_a {
            (distance_a, distance_b)
        } else {
            (distance_b, distance_a)
        };
        if rev_depth - rev_distance <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the wall".to_string(),
            ));
        }
        let p_rev = rim_point + rev_dir * rev_distance;
        let dvec = (rim2.0 - sphere2.0, rim2.1 - sphere2.1);
        let center_dist = (dvec.0 * dvec.0 + dvec.1 * dvec.1).sqrt();
        if (center_dist - sphere_radius).abs() > 10.0 * tol || center_dist <= tol {
            return Err(BlendError::Degenerate(
                "sphere rim meridian is inconsistent".to_string(),
            ));
        }
        let a = (center_dist * center_dist + sphere_radius * sphere_radius
            - sphere_distance * sphere_distance)
            / (2.0 * center_dist);
        let chord_sq = sphere_radius * sphere_radius - a * a;
        if !chord_sq.is_finite() || chord_sq < 0.0 {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the sphere".to_string(),
            ));
        }
        let chord = chord_sq.max(0.0).sqrt();
        let base = (
            sphere2.0 + dvec.0 * (a / center_dist),
            sphere2.1 + dvec.1 * (a / center_dist),
        );
        let perp = (-dvec.1 / center_dist, dvec.0 / center_dist);
        let mut best: Option<(f64, Point3<f64>, f64)> = None;
        for sign in [1.0, -1.0] {
            let candidate = (
                base.0 + perp.0 * chord * sign,
                base.1 + perp.1 * chord * sign,
            );
            let trace =
                (candidate.0 - rim2.0) * sphere_dir2.0 + (candidate.1 - rim2.1) * sphere_dir2.1;
            if trace <= tol {
                continue;
            }
            let p_sphere = center + radial * candidate.0 + axis_hat * candidate.1;
            let Some(t_contact) = meridian_seam_parameter(
                &sphere_seam_circle,
                sphere_t_rim,
                sphere_t_foot,
                p_sphere,
                tol,
            ) else {
                continue;
            };
            if best.is_none_or(|(best_trace, _, _)| trace > best_trace) {
                best = Some((trace, p_sphere, t_contact));
            }
        }
        let Some((_, p_sphere, t_contact)) = best else {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the sphere seam".to_string(),
            ));
        };
        (p_rev, p_sphere, t_contact)
    };
    let contact_circle = |point: Point3<f64>| -> Result<(Point3<f64>, f64), BlendError> {
        let delta = point - center;
        let axial = delta.dot(&axis_hat);
        let radial_coord = delta.dot(&radial);
        let off = delta - axis_hat * axial - radial * radial_coord;
        if off.norm() > 10.0 * tol {
            return Err(BlendError::Degenerate(
                "rim contact is off its meridian".to_string(),
            ));
        }
        if !radial_coord.is_finite() || radial_coord <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the face".to_string(),
            ));
        }
        Ok((center + axis_hat * axial, radial_coord))
    };
    let (center_rev, radius_rev) = contact_circle(p_rev)?;
    let (center_sphere, radius_sphere) = contact_circle(p_sphere)?;
    let y_axis = axis_hat
        .cross(&radial)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim frame".to_string()))?;
    let circle_use = |normal: &Vector3<f64>, dir: &Vector3<f64>| -> Result<Sense, BlendError> {
        if (normal.cross(&y_axis) - dir).norm() <= 1.0e-5 {
            Ok(Sense::Forward)
        } else if (normal.cross(&(-y_axis)) - dir).norm() <= 1.0e-5 {
            Ok(Sense::Reversed)
        } else {
            Err(BlendError::Degenerate(
                "rim contact circle is misoriented".to_string(),
            ))
        }
    };
    let rev_use = circle_use(&rev_normal, &rev_dir)?;
    let sphere_use = circle_use(&sphere_normal, &sphere_dir)?;
    let band_use_rev = rev_use.flipped();
    let band_use_sphere = sphere_use.flipped();
    let mut builder = BodyBuilder::new();
    let mut vertex_map: Vec<Option<VertexId>> = vec![None; body.topo().len_vertices()];
    for (i, slot) in vertex_map.iter_mut().enumerate() {
        let vertex = VertexId(i as u32);
        if vertex == rim_vertex {
            continue;
        }
        let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
        let vertex_tol = body.vertex_tolerance(vertex).unwrap_or(t.linear);
        *slot = Some(builder.add_vertex_with_tolerance(point, vertex_tol));
    }
    let v_rev = builder.add_vertex_with_tolerance(p_rev, t.linear);
    let v_sphere = builder.add_vertex_with_tolerance(p_sphere, t.linear);
    let mut edge_map: Vec<Option<EdgeId>> = vec![None; body.topo().len_edges()];
    for (i, slot) in edge_map.iter_mut().enumerate() {
        let old_edge = EdgeId(i as u32);
        if old_edge == edge || old_edge == rev_seam_edge || old_edge == sphere_seam_edge {
            continue;
        }
        let geometry = body.edge(old_edge).map_err(|_| BlendError::Missing)?;
        let old_start = body
            .topo()
            .edge_start(old_edge)
            .ok_or(BlendError::Missing)?;
        let old_end = body.topo().edge_end(old_edge).ok_or(BlendError::Missing)?;
        let new_start = vertex_map[old_start.0 as usize].ok_or(BlendError::Missing)?;
        let new_end = vertex_map[old_end.0 as usize].ok_or(BlendError::Missing)?;
        let new_edge = if geometry.degenerated {
            builder
                .add_degenerated_edge(new_start, t)
                .map_err(map_build_error)?
        } else {
            builder
                .add_edge_unchecked(
                    geometry.curve.clone(),
                    geometry.range,
                    new_start,
                    new_end,
                    geometry.tolerance,
                )
                .map_err(map_build_error)?
        };
        *slot = Some(new_edge);
    }
    let rev_edge = builder
        .add_edge(
            Curve3::Circle(
                Circle3::try_new(center_rev, radial, y_axis, radius_rev)
                    .map_err(|_| BlendError::Degenerate("degenerate contact circle".to_string()))?,
            ),
            (0.0, std::f64::consts::TAU),
            v_rev,
            v_rev,
            t,
        )
        .map_err(map_build_error)?;
    let sphere_edge = builder
        .add_edge(
            Curve3::Circle(
                Circle3::try_new(center_sphere, radial, y_axis, radius_sphere)
                    .map_err(|_| BlendError::Degenerate("degenerate contact circle".to_string()))?,
            ),
            (0.0, std::f64::consts::TAU),
            v_sphere,
            v_sphere,
            t,
        )
        .map_err(map_build_error)?;
    let rev_foot_mapped = vertex_map[rev_foot_vertex.0 as usize].ok_or(BlendError::Missing)?;
    let (new_rev_start, new_rev_end, rev_start_point, rev_end_point) = if rev_seam_from_rim {
        (v_rev, rev_foot_mapped, p_rev, rev_foot_point)
    } else {
        (rev_foot_mapped, v_rev, rev_foot_point, p_rev)
    };
    let rev_seam_delta = rev_end_point - rev_start_point;
    let rev_seam_length = rev_seam_delta.norm();
    if rev_seam_length <= tol || !rev_seam_length.is_finite() {
        return Err(BlendError::Degenerate(
            "a rim seam has no length".to_string(),
        ));
    }
    let rev_seam_line = Line3::try_new(rev_start_point, rev_seam_delta / rev_seam_length)
        .map_err(|_| BlendError::Degenerate("degenerate rim seam".to_string()))?;
    let new_rev_seam = builder
        .add_edge(
            Curve3::Line(rev_seam_line),
            (0.0, rev_seam_length),
            new_rev_start,
            new_rev_end,
            t,
        )
        .map_err(map_build_error)?;
    let sphere_foot_mapped =
        vertex_map[sphere_foot_vertex.0 as usize].ok_or(BlendError::Missing)?;
    let (new_sphere_start, new_sphere_end, sphere_range) = if sphere_seam_from_rim {
        (
            v_sphere,
            sphere_foot_mapped,
            (t_sphere_contact, sphere_t_foot),
        )
    } else {
        (
            sphere_foot_mapped,
            v_sphere,
            (sphere_t_foot, t_sphere_contact),
        )
    };
    if sphere_range.1 <= sphere_range.0 {
        return Err(BlendError::Degenerate(
            "degenerate trimmed sphere seam range".to_string(),
        ));
    }
    let new_sphere_seam = builder
        .add_edge(
            Curve3::Circle(sphere_seam_circle.clone()),
            sphere_range,
            new_sphere_start,
            new_sphere_end,
            t,
        )
        .map_err(map_build_error)?;
    let (band_surface, band_seam, band_sense) = if let Some(radius_fillet) = fillet_radius {
        let center_point = p_rev + rev_normal * (side * radius_fillet);
        let center2 = (
            (center_point - center).dot(&radial),
            (center_point - center).dot(&axis_hat),
        );
        let torus = Torus::try_new(
            center + axis_hat * center2.1,
            radial,
            y_axis,
            axis_hat,
            center2.0,
            radius_fillet,
        )
        .map_err(|_| BlendError::Degenerate("degenerate rim fillet torus".to_string()))?;
        let u_rev = (p_rev - center_point)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet contact".to_string()))?;
        let to_sphere = p_sphere - center_point;
        if (to_sphere.norm() - radius_fillet).abs() > 10.0 * tol {
            return Err(BlendError::Degenerate(
                "rim fillet contact is off the ball".to_string(),
            ));
        }
        let u_sphere = to_sphere
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet contact".to_string()))?;
        let dot = u_rev.dot(&u_sphere);
        if dot.abs() > 1.0 - 1.0e-9 {
            return Err(BlendError::Degenerate(
                "degenerate rim fillet section".to_string(),
            ));
        }
        let e2 = (u_sphere - u_rev * dot)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet section".to_string()))?;
        let sweep = ocad_math::deterministic::atan2(u_sphere.dot(&e2), dot);
        if !sweep.is_finite() || sweep <= tol {
            return Err(BlendError::Degenerate(
                "degenerate rim fillet sweep".to_string(),
            ));
        }
        let seam_circle = Circle3::try_new(center_point, u_rev, e2, radius_fillet)
            .map_err(|_| BlendError::Degenerate("degenerate rim fillet seam".to_string()))?;
        let seam = builder
            .add_edge(
                Curve3::Circle(seam_circle),
                (0.0, sweep),
                v_rev,
                v_sphere,
                t,
            )
            .map_err(map_build_error)?;
        let t_use = if band_use_rev.is_forward() {
            y_axis
        } else {
            -y_axis
        };
        let loop_normal = t_use
            .cross(&e2)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet normal".to_string()))?;
        let dot = loop_normal.dot(&u_rev);
        if dot.abs() < 0.5 {
            return Ok(None);
        }
        (Surface::Torus(torus), seam, dot > 0.0)
    } else {
        let axial_rev = (p_rev - center).dot(&axis_hat);
        let axial_sphere = (p_sphere - center).dot(&axis_hat);
        let (z_low, r_low, z_high, r_high) = if axial_rev < axial_sphere {
            (axial_rev, radius_rev, axial_sphere, radius_sphere)
        } else {
            (axial_sphere, radius_sphere, axial_rev, radius_rev)
        };
        let canonical = revolved_linear_surface(z_low, r_low, z_high, r_high, tol)?;
        let rotation = nalgebra::Matrix3::from_columns(&[radial, y_axis, axis_hat]);
        let rigid = ocad_math::Rigid3::new(rotation, center.coords);
        let local_rev = Point3::new(radius_rev, 0.0, axial_rev);
        let v_param = match &canonical {
            Surface::Cylinder(cyl) => (local_rev - cyl.origin()).dot(&cyl.axis()),
            Surface::Cone(cone) => (local_rev - cone.apex()).dot(&cone.axis()),
            _ => {
                return Err(BlendError::Degenerate(
                    "unexpected rim chamfer carrier".to_string(),
                ));
            }
        };
        let surface = canonical.transformed(&rigid);
        let natural = surface
            .evaluate(0.0, v_param)
            .map_err(|_| BlendError::Degenerate("degenerate rim chamfer carrier".to_string()))?
            .normal;
        let face_delta = p_sphere - p_rev;
        let face_length = face_delta.norm();
        if face_length <= tol || !face_length.is_finite() {
            return Err(BlendError::Degenerate(
                "a rim chamfer seam has no length".to_string(),
            ));
        }
        let direction = face_delta / face_length;
        let t_use = if band_use_rev.is_forward() {
            y_axis
        } else {
            -y_axis
        };
        let loop_normal = t_use
            .cross(&direction)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim chamfer normal".to_string()))?;
        let dot = loop_normal.dot(&natural);
        if dot.abs() < 0.5 {
            return Ok(None);
        }
        let line = Line3::try_new(p_rev, direction)
            .map_err(|_| BlendError::Degenerate("degenerate rim chamfer seam".to_string()))?;
        let seam = builder
            .add_edge(Curve3::Line(line), (0.0, face_length), v_rev, v_sphere, t)
            .map_err(map_build_error)?;
        (surface, seam, dot > 0.0)
    };
    let remap_loop = |loop_: &Loop| -> Result<Loop, BlendError> {
        let mut uses = Vec::with_capacity(loop_.uses.len());
        for edge_use in &loop_.uses {
            let mapped = edge_map
                .get(edge_use.edge.0 as usize)
                .and_then(|entry| *entry)
                .ok_or(BlendError::Missing)?;
            uses.push(EdgeUse {
                edge: mapped,
                sense: edge_use.sense,
            });
        }
        Ok(Loop { uses })
    };
    let mut face_map: Vec<Option<FaceId>> = vec![None; body.topo().len_faces()];
    for (i, slot) in face_map.iter_mut().enumerate() {
        let face = FaceId(i as u32);
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let old_loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        let mut new_loops = Vec::with_capacity(old_loops.len());
        if face == rev_face || face == sphere_face {
            let (new_edge, edge_sense, new_seam, old_seam) = if face == rev_face {
                (rev_edge, rev_use, new_rev_seam, rev_seam_edge)
            } else {
                (sphere_edge, sphere_use, new_sphere_seam, sphere_seam_edge)
            };
            for loop_ in old_loops {
                let mut uses = Vec::with_capacity(loop_.uses.len());
                for edge_use in &loop_.uses {
                    if edge_use.edge == edge {
                        uses.push(EdgeUse {
                            edge: new_edge,
                            sense: edge_sense,
                        });
                    } else if edge_use.edge == old_seam {
                        uses.push(EdgeUse {
                            edge: new_seam,
                            sense: edge_use.sense,
                        });
                    } else {
                        let mapped = edge_map
                            .get(edge_use.edge.0 as usize)
                            .and_then(|entry| *entry)
                            .ok_or(BlendError::Missing)?;
                        uses.push(EdgeUse {
                            edge: mapped,
                            sense: edge_use.sense,
                        });
                    }
                }
                new_loops.push(Loop { uses });
            }
        } else {
            for loop_ in old_loops {
                new_loops.push(remap_loop(loop_)?);
            }
        }
        let new_face = builder
            .add_face(geometry.surface.clone(), geometry.sense, new_loops, t)
            .map_err(map_build_error)?;
        if let Some(window) = geometry.window {
            builder
                .set_face_window(new_face, Some(window))
                .map_err(map_build_error)?;
        }
        if geometry.outer.len() == old_loops.len()
            && builder
                .set_face_outer(new_face, geometry.outer.clone())
                .is_err()
        {
            return Err(BlendError::Degenerate(
                "could not preserve a face outer-loop mask".to_string(),
            ));
        }
        for pcurve in &geometry.pcurves {
            let Some(mapped) = edge_map.get(pcurve.edge.0 as usize).copied().flatten() else {
                continue;
            };
            builder
                .add_face_pcurve_with_sense(
                    new_face,
                    mapped,
                    pcurve.curve.clone(),
                    pcurve.range,
                    pcurve.sense,
                )
                .map_err(map_build_error)?;
        }
        *slot = Some(new_face);
    }
    let band_face = builder
        .add_face(
            band_surface,
            band_sense,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: rev_edge,
                        sense: band_use_rev,
                    },
                    EdgeUse {
                        edge: band_seam,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: sphere_edge,
                        sense: band_use_sphere,
                    },
                    EdgeUse {
                        edge: band_seam,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            t,
        )
        .map_err(map_build_error)?;
    let shell_uses = body.topo().shell_faces(shell).ok_or(BlendError::Missing)?;
    let mut mapped_shell_uses = Vec::with_capacity(shell_uses.len() + 1);
    for use_ in shell_uses {
        let mapped = face_map[use_.face.0 as usize].ok_or(BlendError::Missing)?;
        mapped_shell_uses.push(FaceUse {
            face: mapped,
            sense: use_.sense,
        });
    }
    mapped_shell_uses.push(FaceUse {
        face: band_face,
        sense: Sense::Forward,
    });
    let new_shell = builder
        .add_shell(mapped_shell_uses, t)
        .map_err(map_build_error)?;
    builder.add_solid(new_shell).map_err(map_build_error)?;
    let result = builder.build();
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

fn try_blend_torus_revolved_rim(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.len() != 1 || body.topo().len_solids() != 1 || body.topo().len_shells() != 1 {
        return Ok(None);
    }
    let Some(&edge) = selected.iter().next() else {
        return Ok(None);
    };
    let solid = body.solid(SolidId(0)).map_err(|_| BlendError::Missing)?;
    if !solid.voids.is_empty() {
        return Ok(None);
    }
    let shell = solid.shell;
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
    if geometry.degenerated {
        return Ok(None);
    }
    let Curve3::Circle(circle) = &geometry.curve else {
        return Ok(None);
    };
    let start = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
    let end = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
    if start != end
        || ((geometry.range.1 - geometry.range.0) - std::f64::consts::TAU).abs() > 1.0e-6
    {
        return Ok(None);
    }
    let rim_vertex = start;
    let incident = body
        .topo()
        .vertex_edges(rim_vertex)
        .ok_or(BlendError::Missing)?;
    if incident.len() != 3 || !incident.contains(&edge) {
        return Ok(None);
    }
    let mut edge_faces = Vec::new();
    for i in 0..body.topo().len_faces() {
        let face = FaceId(i as u32);
        let loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        let mut count = 0usize;
        for loop_ in loops {
            for edge_use in &loop_.uses {
                if edge_use.edge == edge {
                    count += 1;
                }
            }
        }
        if count > 0 {
            if count != 1 {
                return Ok(None);
            }
            edge_faces.push(face);
        }
    }
    if edge_faces.len() != 2 {
        return Ok(None);
    }
    let (torus_face, rev_face) = if matches!(
        &body
            .face(edge_faces[0])
            .map_err(|_| BlendError::Missing)?
            .surface,
        Surface::Torus(_)
    ) {
        (edge_faces[0], edge_faces[1])
    } else {
        (edge_faces[1], edge_faces[0])
    };
    let torus_geometry = body.face(torus_face).map_err(|_| BlendError::Missing)?;
    let Surface::Torus(torus) = &torus_geometry.surface else {
        return Ok(None);
    };
    let rev_geometry = body.face(rev_face).map_err(|_| BlendError::Missing)?;
    let support = match &rev_geometry.surface {
        Surface::Cylinder(cylinder) => RevolvedSupport::Cylinder(cylinder.clone()),
        Surface::Cone(cone) => {
            if cone.semi_angle() <= 0.0 {
                return Ok(None);
            }
            RevolvedSupport::Cone(cone.clone())
        }
        _ => return Ok(None),
    };
    let axis_hat = support.axis();
    let center = circle.center();
    let relative = center - support.axis_origin();
    let axial_center = relative.dot(&axis_hat);
    let radial_offset = relative - axis_hat * axial_center;
    let Some(expected) = support.expected_radius(axial_center, tol) else {
        return Ok(None);
    };
    let torus_center = torus.center();
    let torus_major = torus.major_radius();
    let torus_minor = torus.minor_radius();
    if radial_offset.norm() > 10.0 * tol
        || (circle.radius() - expected).abs() > tol
        || circle.normal().dot(&axis_hat).abs() < 1.0 - 1.0e-7
        || (torus_center - support.axis_origin())
            .cross(&axis_hat)
            .norm()
            > 10.0 * tol
        || torus.z_dir().dot(&axis_hat).abs() < 1.0 - 1.0e-7
        || torus_major <= tol
        || torus_minor <= tol
    {
        return Ok(None);
    }
    let rim_point = body.point(rim_vertex).map_err(|_| BlendError::Missing)?;
    let radial_raw = rim_point - center;
    if (radial_raw.norm() - circle.radius()).abs() > tol {
        return Ok(None);
    }
    let radial = radial_raw
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim radial".to_string()))?;
    if radial.dot(&axis_hat).abs() > 1.0e-6 {
        return Ok(None);
    }
    let tube_center = torus_center + radial * torus_major;
    let tube_delta = rim_point - tube_center;
    if (tube_delta.norm() - torus_minor).abs() > 10.0 * tol {
        return Ok(None);
    }
    let torus_natural = tube_delta
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate torus rim normal".to_string()))?;
    let t_forward = circle
        .normal()
        .cross(&radial)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim tangent".to_string()))?;
    let rev_loops = body
        .topo()
        .face_loops(rev_face)
        .ok_or(BlendError::Missing)?;
    if rev_loops.len() != 1 {
        return Ok(None);
    }
    let rev_loop = &rev_loops[0];
    let mut rev_counts: BTreeMap<EdgeId, usize> = BTreeMap::new();
    for edge_use in &rev_loop.uses {
        *rev_counts.entry(edge_use.edge).or_default() += 1;
    }
    if rev_counts.get(&edge).copied() != Some(1) {
        return Ok(None);
    }
    let mut rev_seam_edge = None;
    for (&other, &count) in &rev_counts {
        if other == edge {
            continue;
        }
        let g = body.edge(other).map_err(|_| BlendError::Missing)?;
        match &g.curve {
            Curve3::Line(_) if count == 2 => {
                if rev_seam_edge.is_some() {
                    return Ok(None);
                }
                rev_seam_edge = Some(other);
            }
            Curve3::Line(_) | Curve3::Circle(_) => {}
            _ => return Ok(None),
        }
    }
    let Some(rev_seam_edge) = rev_seam_edge else {
        return Ok(None);
    };
    let rev_rim_use = rev_loop
        .uses
        .iter()
        .find(|use_| use_.edge == edge)
        .ok_or(BlendError::Missing)?
        .sense;
    let rev_seam_start = body
        .topo()
        .edge_start(rev_seam_edge)
        .ok_or(BlendError::Missing)?;
    let rev_seam_end = body
        .topo()
        .edge_end(rev_seam_edge)
        .ok_or(BlendError::Missing)?;
    let (rev_foot_vertex, rev_seam_from_rim) =
        if rev_seam_start == rim_vertex && rev_seam_end != rim_vertex {
            (rev_seam_end, true)
        } else if rev_seam_end == rim_vertex && rev_seam_start != rim_vertex {
            (rev_seam_start, false)
        } else {
            return Ok(None);
        };
    let rev_foot_point = body
        .point(rev_foot_vertex)
        .map_err(|_| BlendError::Missing)?;
    let rev_delta = rev_foot_point - rim_point;
    let rev_depth = rev_delta.norm();
    if !rev_depth.is_finite() || rev_depth <= tol {
        return Ok(None);
    }
    let rev_dir = rev_delta / rev_depth;
    match &support {
        RevolvedSupport::Cylinder(_) => {
            if rev_dir.dot(&axis_hat).abs() < 1.0 - 1.0e-7 {
                return Ok(None);
            }
        }
        RevolvedSupport::Cone(cone) => {
            let slope = ocad_math::deterministic::tan(cone.semi_angle());
            let Some(generator) = (axis_hat + radial * slope).try_normalize(1.0e-9) else {
                return Ok(None);
            };
            if rev_dir.cross(&generator).norm() > 1.0e-5 {
                return Ok(None);
            }
        }
    }
    if rev_dir.dot(&t_forward).abs() > 1.0e-5 {
        return Ok(None);
    }
    let rev_t_loop = if rev_rim_use.is_forward() {
        t_forward
    } else {
        -t_forward
    };
    let rev_normal = rev_t_loop
        .cross(&rev_dir)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim wall normal".to_string()))?;
    let rev_natural = match &support {
        RevolvedSupport::Cylinder(_) => radial,
        RevolvedSupport::Cone(cone) => {
            radial * ocad_math::deterministic::cos(cone.semi_angle())
                - axis_hat * ocad_math::deterministic::sin(cone.semi_angle())
        }
    };
    if rev_normal.cross(&rev_natural).norm() > 1.0e-5 {
        return Ok(None);
    }
    let torus_loops = body
        .topo()
        .face_loops(torus_face)
        .ok_or(BlendError::Missing)?;
    if torus_loops.len() != 1 {
        return Ok(None);
    }
    let torus_loop = &torus_loops[0];
    let mut torus_counts: BTreeMap<EdgeId, usize> = BTreeMap::new();
    for edge_use in &torus_loop.uses {
        *torus_counts.entry(edge_use.edge).or_default() += 1;
    }
    if torus_counts.get(&edge).copied() != Some(1) {
        return Ok(None);
    }
    let mut torus_seam_edge = None;
    let mut torus_seam_circle = None;
    let seam_tube_center = torus_center + radial * torus_major;
    for (&other, &count) in &torus_counts {
        if other == edge {
            continue;
        }
        let other_geometry = body.edge(other).map_err(|_| BlendError::Missing)?;
        match &other_geometry.curve {
            Curve3::Circle(sc) if count == 2 => {
                if torus_seam_edge.is_some()
                    || (sc.center() - seam_tube_center).norm() > 10.0 * tol
                    || (sc.radius() - torus_minor).abs() > 10.0 * tol
                    || sc.normal().dot(&radial).abs() > 1.0e-5
                    || sc.normal().dot(&axis_hat).abs() > 1.0e-5
                {
                    return Ok(None);
                }
                torus_seam_edge = Some(other);
                torus_seam_circle = Some(sc.clone());
            }
            Curve3::Line(_) if count == 2 => return Ok(None),
            Curve3::Line(_) | Curve3::Circle(_) => {}
            _ => return Ok(None),
        }
    }
    let Some(torus_seam_edge) = torus_seam_edge else {
        return Ok(None);
    };
    let Some(torus_seam_circle) = torus_seam_circle else {
        return Ok(None);
    };
    let torus_rim_use = torus_loop
        .uses
        .iter()
        .find(|use_| use_.edge == edge)
        .ok_or(BlendError::Missing)?
        .sense;
    let torus_seam_start = body
        .topo()
        .edge_start(torus_seam_edge)
        .ok_or(BlendError::Missing)?;
    let torus_seam_end = body
        .topo()
        .edge_end(torus_seam_edge)
        .ok_or(BlendError::Missing)?;
    let (torus_foot_vertex, torus_seam_from_rim) =
        if torus_seam_start == rim_vertex && torus_seam_end != rim_vertex {
            (torus_seam_end, true)
        } else if torus_seam_end == rim_vertex && torus_seam_start != rim_vertex {
            (torus_seam_start, false)
        } else {
            return Ok(None);
        };
    let torus_seam_geometry = body
        .edge(torus_seam_edge)
        .map_err(|_| BlendError::Missing)?;
    let torus_t_rim = if torus_seam_from_rim {
        torus_seam_geometry.range.0
    } else {
        torus_seam_geometry.range.1
    };
    let torus_t_foot = if torus_seam_from_rim {
        torus_seam_geometry.range.1
    } else {
        torus_seam_geometry.range.0
    };
    let torus_dir = if torus_seam_from_rim {
        torus_seam_circle.derivative(torus_t_rim)
    } else {
        -torus_seam_circle.derivative(torus_t_rim)
    };
    let torus_dir = torus_dir
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate torus seam tangent".to_string()))?;
    if torus_dir.dot(&torus_natural).abs() > 1.0e-5 || torus_dir.dot(&t_forward).abs() > 1.0e-5 {
        return Ok(None);
    }
    let torus_t_loop = if torus_rim_use.is_forward() {
        t_forward
    } else {
        -t_forward
    };
    let torus_normal = torus_t_loop
        .cross(&torus_dir)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate torus rim normal".to_string()))?;
    if torus_normal.cross(&torus_natural).norm() > 1.0e-5 {
        return Ok(None);
    }
    let sigma_torus = if torus_normal.dot(&torus_natural) > 0.0 {
        1.0
    } else {
        -1.0
    };
    if rev_seam_edge == torus_seam_edge
        || !incident.contains(&rev_seam_edge)
        || !incident.contains(&torus_seam_edge)
    {
        return Ok(None);
    }
    let c1 = rev_dir.dot(&torus_normal);
    let c2 = torus_dir.dot(&rev_normal);
    let convex = if c1 < -t.angular && c2 < -t.angular {
        true
    } else if c1 > t.angular && c2 > t.angular {
        false
    } else {
        return Err(BlendError::Unsupported(
            "tangent or near-tangent face pair is not blended yet".to_string(),
        ));
    };
    let (face_a, face_b) = if rev_face < torus_face {
        (rev_face, torus_face)
    } else {
        (torus_face, rev_face)
    };
    let rev_is_a = rev_face == face_a;
    let (dir_a, normal_a, dir_b, normal_b) = if rev_is_a {
        (rev_dir, rev_normal, torus_dir, torus_normal)
    } else {
        (torus_dir, torus_normal, rev_dir, rev_normal)
    };
    let section = RimSection {
        origin: rim_point,
        wall_dir: dir_a,
        cap_dir: dir_b,
        wall_normal: normal_a,
        cap_normal: normal_b,
        convex,
    };
    let fillet_radius = match spec {
        BlendSpec::Fillet { radius } => Some(radius),
        BlendSpec::Chamfer(_) => None,
    };
    let side = if convex { -1.0 } else { 1.0 };
    let h_t = (torus_center - center).dot(&axis_hat);
    let rim2 = (circle.radius(), 0.0_f64);
    let torus2 = (torus_major, h_t);
    let rev_dir2 = (rev_dir.dot(&radial), rev_dir.dot(&axis_hat));
    let rev_normal2 = (rev_normal.dot(&radial), rev_normal.dot(&axis_hat));
    let torus_dir2 = (torus_dir.dot(&radial), torus_dir.dot(&axis_hat));
    let contact_circle = |point: Point3<f64>| -> Result<(Point3<f64>, f64), BlendError> {
        let delta = point - center;
        let axial = delta.dot(&axis_hat);
        let radial_coord = delta.dot(&radial);
        let off = delta - axis_hat * axial - radial * radial_coord;
        if off.norm() > 10.0 * tol {
            return Err(BlendError::Degenerate(
                "rim contact is off its meridian".to_string(),
            ));
        }
        if !radial_coord.is_finite() || radial_coord <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the face".to_string(),
            ));
        }
        Ok((center + axis_hat * axial, radial_coord))
    };
    let (center_point, p_rev, p_torus, t_torus_contact) = if let Some(radius_fillet) = fillet_radius
    {
        if !radius_fillet.is_finite() || radius_fillet <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend size must be positive".to_string(),
            ));
        }
        let offset_torus = torus_minor + side * sigma_torus * radius_fillet;
        if !offset_torus.is_finite() || offset_torus <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the torus".to_string(),
            ));
        }
        let p0 = (
            rim2.0 + side * radius_fillet * rev_normal2.0 - torus2.0,
            rim2.1 + side * radius_fillet * rev_normal2.1 - torus2.1,
        );
        let b = p0.0 * rev_dir2.0 + p0.1 * rev_dir2.1;
        let c = p0.0 * p0.0 + p0.1 * p0.1 - offset_torus * offset_torus;
        let disc = b * b - c;
        if !disc.is_finite() || disc < 0.0 {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the torus".to_string(),
            ));
        }
        let root = disc.sqrt();
        struct Candidate {
            t: f64,
            center_point: Point3<f64>,
            p_rev: Point3<f64>,
            p_torus: Point3<f64>,
            t_contact: f64,
        }
        let mut best: Option<Candidate> = None;
        for t_candidate in [-b - root, -b + root] {
            if t_candidate <= tol || rev_depth - t_candidate <= tol {
                continue;
            }
            let center2 = (
                rim2.0 + side * radius_fillet * rev_normal2.0 + t_candidate * rev_dir2.0,
                rim2.1 + side * radius_fillet * rev_normal2.1 + t_candidate * rev_dir2.1,
            );
            let center3 = center + radial * center2.0 + axis_hat * center2.1;
            let to_center = center3 - tube_center;
            let dist = to_center.norm();
            if dist <= tol || (dist - offset_torus).abs() > 10.0 * tol {
                continue;
            }
            let p_torus = tube_center + to_center * (torus_minor / dist);
            let p_rev = rim_point + rev_dir * t_candidate;
            if (p_torus - rim_point).dot(&torus_dir) <= tol {
                continue;
            }
            let Some(t_contact) = meridian_seam_parameter(
                &torus_seam_circle,
                torus_t_rim,
                torus_t_foot,
                p_torus,
                tol,
            ) else {
                continue;
            };
            if best.as_ref().is_none_or(|best| t_candidate < best.t) {
                best = Some(Candidate {
                    t: t_candidate,
                    center_point: center3,
                    p_rev,
                    p_torus,
                    t_contact,
                });
            }
        }
        let Some(Candidate {
            center_point,
            p_rev,
            p_torus,
            t_contact,
            ..
        }) = best
        else {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the wall or torus seam".to_string(),
            ));
        };
        (center_point, p_rev, p_torus, t_contact)
    } else {
        let (distance_a, distance_b) = rim_distances(spec, face_a, face_b, &section, tol)?;
        let (rev_distance, torus_distance) = if rev_is_a {
            (distance_a, distance_b)
        } else {
            (distance_b, distance_a)
        };
        if rev_depth - rev_distance <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the wall".to_string(),
            ));
        }
        let p_rev = rim_point + rev_dir * rev_distance;
        let dvec = (rim2.0 - torus2.0, rim2.1 - torus2.1);
        let center_dist = (dvec.0 * dvec.0 + dvec.1 * dvec.1).sqrt();
        if (center_dist - torus_minor).abs() > 10.0 * tol || center_dist <= tol {
            return Err(BlendError::Degenerate(
                "torus rim meridian is inconsistent".to_string(),
            ));
        }
        let a = (center_dist * center_dist + torus_minor * torus_minor
            - torus_distance * torus_distance)
            / (2.0 * center_dist);
        let chord_sq = torus_minor * torus_minor - a * a;
        if !chord_sq.is_finite() || chord_sq < 0.0 {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the torus".to_string(),
            ));
        }
        let chord = chord_sq.max(0.0).sqrt();
        let base = (
            torus2.0 + dvec.0 * (a / center_dist),
            torus2.1 + dvec.1 * (a / center_dist),
        );
        let perp = (-dvec.1 / center_dist, dvec.0 / center_dist);
        let mut best: Option<(f64, Point3<f64>, f64)> = None;
        for sign in [1.0, -1.0] {
            let candidate = (
                base.0 + perp.0 * chord * sign,
                base.1 + perp.1 * chord * sign,
            );
            let trace =
                (candidate.0 - rim2.0) * torus_dir2.0 + (candidate.1 - rim2.1) * torus_dir2.1;
            if trace <= tol {
                continue;
            }
            let p_torus = center + radial * candidate.0 + axis_hat * candidate.1;
            let Some(t_contact) = meridian_seam_parameter(
                &torus_seam_circle,
                torus_t_rim,
                torus_t_foot,
                p_torus,
                tol,
            ) else {
                continue;
            };
            if best.is_none_or(|(best_trace, _, _)| trace > best_trace) {
                best = Some((trace, p_torus, t_contact));
            }
        }
        let Some((_, p_torus, t_contact)) = best else {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the torus seam".to_string(),
            ));
        };
        (center, p_rev, p_torus, t_contact)
    };
    let (center_rev, radius_rev) = contact_circle(p_rev)?;
    let (center_torus, radius_torus) = contact_circle(p_torus)?;
    let y_axis = axis_hat
        .cross(&radial)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim frame".to_string()))?;
    let circle_use = |normal: &Vector3<f64>, dir: &Vector3<f64>| -> Result<Sense, BlendError> {
        if (normal.cross(&y_axis) - dir).norm() <= 1.0e-5 {
            Ok(Sense::Forward)
        } else if (normal.cross(&(-y_axis)) - dir).norm() <= 1.0e-5 {
            Ok(Sense::Reversed)
        } else {
            Err(BlendError::Degenerate(
                "rim contact circle is misoriented".to_string(),
            ))
        }
    };
    let rev_use = circle_use(&rev_normal, &rev_dir)?;
    let torus_use = circle_use(&torus_normal, &torus_dir)?;
    let band_use_rev = rev_use.flipped();
    let band_use_torus = torus_use.flipped();
    let mut builder = BodyBuilder::new();
    let mut vertex_map: Vec<Option<VertexId>> = vec![None; body.topo().len_vertices()];
    for (i, slot) in vertex_map.iter_mut().enumerate() {
        let vertex = VertexId(i as u32);
        if vertex == rim_vertex {
            continue;
        }
        let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
        let vertex_tol = body.vertex_tolerance(vertex).unwrap_or(t.linear);
        *slot = Some(builder.add_vertex_with_tolerance(point, vertex_tol));
    }
    let v_rev = builder.add_vertex_with_tolerance(p_rev, t.linear);
    let v_torus = builder.add_vertex_with_tolerance(p_torus, t.linear);
    let mut edge_map: Vec<Option<EdgeId>> = vec![None; body.topo().len_edges()];
    for (i, slot) in edge_map.iter_mut().enumerate() {
        let old_edge = EdgeId(i as u32);
        if old_edge == edge || old_edge == rev_seam_edge || old_edge == torus_seam_edge {
            continue;
        }
        let geometry = body.edge(old_edge).map_err(|_| BlendError::Missing)?;
        let old_start = body
            .topo()
            .edge_start(old_edge)
            .ok_or(BlendError::Missing)?;
        let old_end = body.topo().edge_end(old_edge).ok_or(BlendError::Missing)?;
        let new_start = vertex_map[old_start.0 as usize].ok_or(BlendError::Missing)?;
        let new_end = vertex_map[old_end.0 as usize].ok_or(BlendError::Missing)?;
        let new_edge = if geometry.degenerated {
            builder
                .add_degenerated_edge(new_start, t)
                .map_err(map_build_error)?
        } else {
            builder
                .add_edge_unchecked(
                    geometry.curve.clone(),
                    geometry.range,
                    new_start,
                    new_end,
                    geometry.tolerance,
                )
                .map_err(map_build_error)?
        };
        *slot = Some(new_edge);
    }
    let rev_edge = builder
        .add_edge(
            Curve3::Circle(
                Circle3::try_new(center_rev, radial, y_axis, radius_rev)
                    .map_err(|_| BlendError::Degenerate("degenerate contact circle".to_string()))?,
            ),
            (0.0, std::f64::consts::TAU),
            v_rev,
            v_rev,
            t,
        )
        .map_err(map_build_error)?;
    let torus_edge = builder
        .add_edge(
            Curve3::Circle(
                Circle3::try_new(center_torus, radial, y_axis, radius_torus)
                    .map_err(|_| BlendError::Degenerate("degenerate contact circle".to_string()))?,
            ),
            (0.0, std::f64::consts::TAU),
            v_torus,
            v_torus,
            t,
        )
        .map_err(map_build_error)?;
    let rev_foot_mapped = vertex_map[rev_foot_vertex.0 as usize].ok_or(BlendError::Missing)?;
    let (new_rev_start, new_rev_end, rev_start_point, rev_end_point) = if rev_seam_from_rim {
        (v_rev, rev_foot_mapped, p_rev, rev_foot_point)
    } else {
        (rev_foot_mapped, v_rev, rev_foot_point, p_rev)
    };
    let rev_seam_delta = rev_end_point - rev_start_point;
    let rev_seam_length = rev_seam_delta.norm();
    if rev_seam_length <= tol || !rev_seam_length.is_finite() {
        return Err(BlendError::Degenerate(
            "a rim seam has no length".to_string(),
        ));
    }
    let rev_seam_line = Line3::try_new(rev_start_point, rev_seam_delta / rev_seam_length)
        .map_err(|_| BlendError::Degenerate("degenerate rim seam".to_string()))?;
    let new_rev_seam = builder
        .add_edge(
            Curve3::Line(rev_seam_line),
            (0.0, rev_seam_length),
            new_rev_start,
            new_rev_end,
            t,
        )
        .map_err(map_build_error)?;
    let torus_foot_mapped = vertex_map[torus_foot_vertex.0 as usize].ok_or(BlendError::Missing)?;
    let (new_torus_start, new_torus_end, torus_range) = if torus_seam_from_rim {
        (v_torus, torus_foot_mapped, (t_torus_contact, torus_t_foot))
    } else {
        (torus_foot_mapped, v_torus, (torus_t_foot, t_torus_contact))
    };
    if torus_range.1 <= torus_range.0 {
        return Err(BlendError::Degenerate(
            "degenerate trimmed torus seam range".to_string(),
        ));
    }
    let new_torus_seam = builder
        .add_edge(
            Curve3::Circle(torus_seam_circle.clone()),
            torus_range,
            new_torus_start,
            new_torus_end,
            t,
        )
        .map_err(map_build_error)?;
    let (band_surface, band_seam, band_sense) = if let Some(radius_fillet) = fillet_radius {
        let center2 = (
            (center_point - center).dot(&radial),
            (center_point - center).dot(&axis_hat),
        );
        let torus = Torus::try_new(
            center + axis_hat * center2.1,
            radial,
            y_axis,
            axis_hat,
            center2.0,
            radius_fillet,
        )
        .map_err(|_| BlendError::Degenerate("degenerate rim fillet torus".to_string()))?;
        let u_rev = (p_rev - center_point)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet contact".to_string()))?;
        let to_torus = p_torus - center_point;
        if (to_torus.norm() - radius_fillet).abs() > 10.0 * tol {
            return Err(BlendError::Degenerate(
                "rim fillet contact is off the ball".to_string(),
            ));
        }
        let u_torus = to_torus
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet contact".to_string()))?;
        let dot = u_rev.dot(&u_torus);
        if dot.abs() > 1.0 - 1.0e-9 {
            return Err(BlendError::Degenerate(
                "degenerate rim fillet section".to_string(),
            ));
        }
        let e2 = (u_torus - u_rev * dot)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet section".to_string()))?;
        let sweep = ocad_math::deterministic::atan2(u_torus.dot(&e2), dot);
        if !sweep.is_finite() || sweep <= tol {
            return Err(BlendError::Degenerate(
                "degenerate rim fillet sweep".to_string(),
            ));
        }
        let seam_circle = Circle3::try_new(center_point, u_rev, e2, radius_fillet)
            .map_err(|_| BlendError::Degenerate("degenerate rim fillet seam".to_string()))?;
        let seam = builder
            .add_edge(Curve3::Circle(seam_circle), (0.0, sweep), v_rev, v_torus, t)
            .map_err(map_build_error)?;
        let t_use = if band_use_rev.is_forward() {
            y_axis
        } else {
            -y_axis
        };
        let loop_normal = t_use
            .cross(&e2)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet normal".to_string()))?;
        let dot = loop_normal.dot(&u_rev);
        if dot.abs() < 0.5 {
            return Ok(None);
        }
        (Surface::Torus(torus), seam, dot > 0.0)
    } else {
        let axial_rev = (p_rev - center).dot(&axis_hat);
        let axial_torus = (p_torus - center).dot(&axis_hat);
        let (z_low, r_low, z_high, r_high) = if axial_rev < axial_torus {
            (axial_rev, radius_rev, axial_torus, radius_torus)
        } else {
            (axial_torus, radius_torus, axial_rev, radius_rev)
        };
        let canonical = revolved_linear_surface(z_low, r_low, z_high, r_high, tol)?;
        let rotation = nalgebra::Matrix3::from_columns(&[radial, y_axis, axis_hat]);
        let rigid = ocad_math::Rigid3::new(rotation, center.coords);
        let local_rev = Point3::new(radius_rev, 0.0, axial_rev);
        let v_param = match &canonical {
            Surface::Cylinder(cyl) => (local_rev - cyl.origin()).dot(&cyl.axis()),
            Surface::Cone(cone) => (local_rev - cone.apex()).dot(&cone.axis()),
            _ => {
                return Err(BlendError::Degenerate(
                    "unexpected rim chamfer carrier".to_string(),
                ));
            }
        };
        let surface = canonical.transformed(&rigid);
        let natural = surface
            .evaluate(0.0, v_param)
            .map_err(|_| BlendError::Degenerate("degenerate rim chamfer carrier".to_string()))?
            .normal;
        let face_delta = p_torus - p_rev;
        let face_length = face_delta.norm();
        if face_length <= tol || !face_length.is_finite() {
            return Err(BlendError::Degenerate(
                "a rim chamfer seam has no length".to_string(),
            ));
        }
        let direction = face_delta / face_length;
        let t_use = if band_use_rev.is_forward() {
            y_axis
        } else {
            -y_axis
        };
        let loop_normal = t_use
            .cross(&direction)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim chamfer normal".to_string()))?;
        let dot = loop_normal.dot(&natural);
        if dot.abs() < 0.5 {
            return Ok(None);
        }
        let line = Line3::try_new(p_rev, direction)
            .map_err(|_| BlendError::Degenerate("degenerate rim chamfer seam".to_string()))?;
        let seam = builder
            .add_edge(Curve3::Line(line), (0.0, face_length), v_rev, v_torus, t)
            .map_err(map_build_error)?;
        (surface, seam, dot > 0.0)
    };
    let remap_loop = |loop_: &Loop| -> Result<Loop, BlendError> {
        let mut uses = Vec::with_capacity(loop_.uses.len());
        for edge_use in &loop_.uses {
            let mapped = edge_map
                .get(edge_use.edge.0 as usize)
                .and_then(|entry| *entry)
                .ok_or(BlendError::Missing)?;
            uses.push(EdgeUse {
                edge: mapped,
                sense: edge_use.sense,
            });
        }
        Ok(Loop { uses })
    };
    let mut face_map: Vec<Option<FaceId>> = vec![None; body.topo().len_faces()];
    for (i, slot) in face_map.iter_mut().enumerate() {
        let face = FaceId(i as u32);
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let old_loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        let mut new_loops = Vec::with_capacity(old_loops.len());
        if face == rev_face || face == torus_face {
            let (new_edge, edge_sense, new_seam, old_seam) = if face == rev_face {
                (rev_edge, rev_use, new_rev_seam, rev_seam_edge)
            } else {
                (torus_edge, torus_use, new_torus_seam, torus_seam_edge)
            };
            for loop_ in old_loops {
                let mut uses = Vec::with_capacity(loop_.uses.len());
                for edge_use in &loop_.uses {
                    if edge_use.edge == edge {
                        uses.push(EdgeUse {
                            edge: new_edge,
                            sense: edge_sense,
                        });
                    } else if edge_use.edge == old_seam {
                        uses.push(EdgeUse {
                            edge: new_seam,
                            sense: edge_use.sense,
                        });
                    } else {
                        let mapped = edge_map
                            .get(edge_use.edge.0 as usize)
                            .and_then(|entry| *entry)
                            .ok_or(BlendError::Missing)?;
                        uses.push(EdgeUse {
                            edge: mapped,
                            sense: edge_use.sense,
                        });
                    }
                }
                new_loops.push(Loop { uses });
            }
        } else {
            for loop_ in old_loops {
                new_loops.push(remap_loop(loop_)?);
            }
        }
        let new_face = builder
            .add_face(geometry.surface.clone(), geometry.sense, new_loops, t)
            .map_err(map_build_error)?;
        if let Some(window) = geometry.window {
            builder
                .set_face_window(new_face, Some(window))
                .map_err(map_build_error)?;
        }
        if geometry.outer.len() == old_loops.len()
            && builder
                .set_face_outer(new_face, geometry.outer.clone())
                .is_err()
        {
            return Err(BlendError::Degenerate(
                "could not preserve a face outer-loop mask".to_string(),
            ));
        }
        for pcurve in &geometry.pcurves {
            let Some(mapped) = edge_map.get(pcurve.edge.0 as usize).copied().flatten() else {
                continue;
            };
            builder
                .add_face_pcurve_with_sense(
                    new_face,
                    mapped,
                    pcurve.curve.clone(),
                    pcurve.range,
                    pcurve.sense,
                )
                .map_err(map_build_error)?;
        }
        *slot = Some(new_face);
    }
    let band_face = builder
        .add_face(
            band_surface,
            band_sense,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: rev_edge,
                        sense: band_use_rev,
                    },
                    EdgeUse {
                        edge: band_seam,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: torus_edge,
                        sense: band_use_torus,
                    },
                    EdgeUse {
                        edge: band_seam,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            t,
        )
        .map_err(map_build_error)?;
    let shell_uses = body.topo().shell_faces(shell).ok_or(BlendError::Missing)?;
    let mut mapped_shell_uses = Vec::with_capacity(shell_uses.len() + 1);
    for use_ in shell_uses {
        let mapped = face_map[use_.face.0 as usize].ok_or(BlendError::Missing)?;
        mapped_shell_uses.push(FaceUse {
            face: mapped,
            sense: use_.sense,
        });
    }
    mapped_shell_uses.push(FaceUse {
        face: band_face,
        sense: Sense::Forward,
    });
    let new_shell = builder
        .add_shell(mapped_shell_uses, t)
        .map_err(map_build_error)?;
    builder.add_solid(new_shell).map_err(map_build_error)?;
    let result = builder.build();
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

struct RevolvedCircleSide {
    face: FaceId,
    circle_center: Point3<f64>,
    circle_center2: (f64, f64),
    circle_radius: f64,
    seam_edge: EdgeId,
    seam_circle: Circle3,
    foot_vertex: VertexId,
    seam_from_rim: bool,
    t_rim: f64,
    t_foot: f64,
    dir: Vector3<f64>,
    normal: Vector3<f64>,
    sigma: f64,
}

fn try_blend_torus_sphere_rim(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.len() != 1 || body.topo().len_solids() != 1 || body.topo().len_shells() != 1 {
        return Ok(None);
    }
    let Some(&edge) = selected.iter().next() else {
        return Ok(None);
    };
    let solid = body.solid(SolidId(0)).map_err(|_| BlendError::Missing)?;
    if !solid.voids.is_empty() {
        return Ok(None);
    }
    let shell = solid.shell;
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
    if geometry.degenerated {
        return Ok(None);
    }
    let Curve3::Circle(circle) = &geometry.curve else {
        return Ok(None);
    };
    let start = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
    let end = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
    if start != end
        || ((geometry.range.1 - geometry.range.0) - std::f64::consts::TAU).abs() > 1.0e-6
    {
        return Ok(None);
    }
    let rim_vertex = start;
    let incident = body
        .topo()
        .vertex_edges(rim_vertex)
        .ok_or(BlendError::Missing)?;
    if incident.len() != 3 || !incident.contains(&edge) {
        return Ok(None);
    }
    let mut edge_faces = Vec::new();
    for i in 0..body.topo().len_faces() {
        let face = FaceId(i as u32);
        let loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        let mut count = 0usize;
        for loop_ in loops {
            for edge_use in &loop_.uses {
                if edge_use.edge == edge {
                    count += 1;
                }
            }
        }
        if count > 0 {
            if count != 1 {
                return Ok(None);
            }
            edge_faces.push(face);
        }
    }
    if edge_faces.len() != 2 {
        return Ok(None);
    }
    let mut has_sphere = false;
    let mut has_torus = false;
    for &face in &edge_faces {
        let face_geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        match face_geometry.surface {
            Surface::Sphere(_) => has_sphere = true,
            Surface::Torus(_) => has_torus = true,
            _ => return Ok(None),
        }
    }
    if !has_sphere || !has_torus {
        return Ok(None);
    }
    let center = circle.center();
    let axis_hat = circle
        .normal()
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim axis".to_string()))?;
    let rim_point = body.point(rim_vertex).map_err(|_| BlendError::Missing)?;
    let radial_raw = rim_point - center;
    if (radial_raw.norm() - circle.radius()).abs() > 10.0 * tol || circle.radius() <= tol {
        return Ok(None);
    }
    let radial = radial_raw
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim radial".to_string()))?;
    if radial.dot(&axis_hat).abs() > 1.0e-6 {
        return Ok(None);
    }
    let t_forward = axis_hat
        .cross(&radial)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim tangent".to_string()))?;
    let mut sides = Vec::with_capacity(2);
    for &face in &edge_faces {
        let face_geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let (circle_center, circle_center2, circle_radius, natural) = match &face_geometry.surface {
            Surface::Sphere(sphere) => {
                let sphere_center = sphere.center();
                let sphere_radius = sphere.radius();
                if sphere_radius <= tol
                    || (sphere_center - center).cross(&axis_hat).norm() > 10.0 * tol
                {
                    return Ok(None);
                }
                let radial_point = rim_point - sphere_center;
                if (radial_point.norm() - sphere_radius).abs() > 10.0 * tol {
                    return Ok(None);
                }
                let natural = radial_point.try_normalize(1.0e-9).ok_or_else(|| {
                    BlendError::Degenerate("degenerate sphere rim normal".to_string())
                })?;
                let h = (sphere_center - center).dot(&axis_hat);
                (sphere_center, (0.0_f64, h), sphere_radius, natural)
            }
            Surface::Torus(torus) => {
                let torus_center = torus.center();
                let major = torus.major_radius();
                let minor = torus.minor_radius();
                if major <= tol
                    || minor <= tol
                    || torus.z_dir().dot(&axis_hat).abs() < 1.0 - 1.0e-7
                    || (torus_center - center).cross(&axis_hat).norm() > 10.0 * tol
                {
                    return Ok(None);
                }
                let tube_center = torus_center + radial * major;
                let tube_delta = rim_point - tube_center;
                if (tube_delta.norm() - minor).abs() > 10.0 * tol {
                    return Ok(None);
                }
                let natural = tube_delta.try_normalize(1.0e-9).ok_or_else(|| {
                    BlendError::Degenerate("degenerate torus rim normal".to_string())
                })?;
                let h = (torus_center - center).dot(&axis_hat);
                (tube_center, (major, h), minor, natural)
            }
            _ => return Ok(None),
        };
        let loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        if loops.len() != 1 {
            return Ok(None);
        }
        let loop_ = &loops[0];
        let mut counts: BTreeMap<EdgeId, usize> = BTreeMap::new();
        for edge_use in &loop_.uses {
            *counts.entry(edge_use.edge).or_default() += 1;
        }
        if counts.get(&edge).copied() != Some(1) {
            return Ok(None);
        }
        let mut seam_edge = None;
        let mut seam_circle = None;
        for (&other, &count) in &counts {
            if other == edge {
                continue;
            }
            let other_geometry = body.edge(other).map_err(|_| BlendError::Missing)?;
            match &other_geometry.curve {
                Curve3::Circle(sc) if count == 2 => {
                    if seam_edge.is_some()
                        || (sc.center() - circle_center).norm() > 10.0 * tol
                        || (sc.radius() - circle_radius).abs() > 10.0 * tol
                        || sc.normal().dot(&radial).abs() > 1.0e-5
                        || sc.normal().dot(&axis_hat).abs() > 1.0e-5
                    {
                        return Ok(None);
                    }
                    seam_edge = Some(other);
                    seam_circle = Some(sc.clone());
                }
                Curve3::Line(_) if count == 2 => return Ok(None),
                Curve3::Line(_) | Curve3::Circle(_) => {}
                _ => return Ok(None),
            }
        }
        let Some(seam_edge) = seam_edge else {
            return Ok(None);
        };
        let Some(seam_circle) = seam_circle else {
            return Ok(None);
        };
        let rim_use = loop_
            .uses
            .iter()
            .find(|edge_use| edge_use.edge == edge)
            .ok_or(BlendError::Missing)?
            .sense;
        let seam_start = body
            .topo()
            .edge_start(seam_edge)
            .ok_or(BlendError::Missing)?;
        let seam_end = body.topo().edge_end(seam_edge).ok_or(BlendError::Missing)?;
        let (foot_vertex, seam_from_rim) = if seam_start == rim_vertex && seam_end != rim_vertex {
            (seam_end, true)
        } else if seam_end == rim_vertex && seam_start != rim_vertex {
            (seam_start, false)
        } else {
            return Ok(None);
        };
        let seam_geometry = body.edge(seam_edge).map_err(|_| BlendError::Missing)?;
        let t_rim = if seam_from_rim {
            seam_geometry.range.0
        } else {
            seam_geometry.range.1
        };
        let t_foot = if seam_from_rim {
            seam_geometry.range.1
        } else {
            seam_geometry.range.0
        };
        let dir = if seam_from_rim {
            seam_circle.derivative(t_rim)
        } else {
            -seam_circle.derivative(t_rim)
        };
        let dir = dir
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim seam tangent".to_string()))?;
        if dir.dot(&natural).abs() > 1.0e-5 || dir.dot(&t_forward).abs() > 1.0e-5 {
            return Ok(None);
        }
        let t_loop = if rim_use.is_forward() {
            t_forward
        } else {
            -t_forward
        };
        let normal = t_loop
            .cross(&dir)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim normal".to_string()))?;
        if normal.cross(&natural).norm() > 1.0e-5 {
            return Ok(None);
        }
        let sigma = if normal.dot(&natural) > 0.0 {
            1.0
        } else {
            -1.0
        };
        sides.push(RevolvedCircleSide {
            face,
            circle_center,
            circle_center2,
            circle_radius,
            seam_edge,
            seam_circle,
            foot_vertex,
            seam_from_rim,
            t_rim,
            t_foot,
            dir,
            normal,
            sigma,
        });
    }
    if sides.len() != 2
        || sides[0].seam_edge == sides[1].seam_edge
        || !incident.contains(&sides[0].seam_edge)
        || !incident.contains(&sides[1].seam_edge)
    {
        return Ok(None);
    }
    sides.sort_by_key(|side| side.face.0);
    let side_a = &sides[0];
    let side_b = &sides[1];
    let c1 = side_a.dir.dot(&side_b.normal);
    let c2 = side_b.dir.dot(&side_a.normal);
    let convex = if c1 < -t.angular && c2 < -t.angular {
        true
    } else if c1 > t.angular && c2 > t.angular {
        false
    } else {
        return Err(BlendError::Unsupported(
            "tangent or near-tangent face pair is not blended yet".to_string(),
        ));
    };
    let section = RimSection {
        origin: rim_point,
        wall_dir: side_a.dir,
        cap_dir: side_b.dir,
        wall_normal: side_a.normal,
        cap_normal: side_b.normal,
        convex,
    };
    let fillet_radius = match spec {
        BlendSpec::Fillet { radius } => Some(radius),
        BlendSpec::Chamfer(_) => None,
    };
    let side_sign = if convex { -1.0 } else { 1.0 };
    let rim2 = (circle.radius(), 0.0_f64);
    let dir_a2 = (side_a.dir.dot(&radial), side_a.dir.dot(&axis_hat));
    let dir_b2 = (side_b.dir.dot(&radial), side_b.dir.dot(&axis_hat));
    let contact_circle = |point: Point3<f64>| -> Result<(Point3<f64>, f64), BlendError> {
        let delta = point - center;
        let axial = delta.dot(&axis_hat);
        let radial_coord = delta.dot(&radial);
        let off = delta - axis_hat * axial - radial * radial_coord;
        if off.norm() > 10.0 * tol {
            return Err(BlendError::Degenerate(
                "rim contact is off its meridian".to_string(),
            ));
        }
        if !radial_coord.is_finite() || radial_coord <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the face".to_string(),
            ));
        }
        Ok((center + axis_hat * axial, radial_coord))
    };
    let (center_ball, p_a, p_b, t_a_contact, t_b_contact) = if let Some(radius_fillet) =
        fillet_radius
    {
        if !radius_fillet.is_finite() || radius_fillet <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend size must be positive".to_string(),
            ));
        }
        let offset_a = side_a.circle_radius + side_sign * side_a.sigma * radius_fillet;
        let offset_b = side_b.circle_radius + side_sign * side_b.sigma * radius_fillet;
        if !offset_a.is_finite() || !offset_b.is_finite() || offset_a <= tol || offset_b <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the surfaces".to_string(),
            ));
        }
        let c_a = side_a.circle_center2;
        let c_b = side_b.circle_center2;
        let dvec = (c_b.0 - c_a.0, c_b.1 - c_a.1);
        let separation = (dvec.0 * dvec.0 + dvec.1 * dvec.1).sqrt();
        if separation <= tol
            || separation > offset_a + offset_b + 10.0 * tol
            || separation < (offset_a - offset_b).abs() - 10.0 * tol
        {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the surfaces".to_string(),
            ));
        }
        let along = (separation * separation + offset_a * offset_a - offset_b * offset_b)
            / (2.0 * separation);
        let chord_sq = offset_a * offset_a - along * along;
        if !chord_sq.is_finite() || chord_sq < -tol * tol {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the surfaces".to_string(),
            ));
        }
        let chord = chord_sq.max(0.0).sqrt();
        let base = (
            c_a.0 + dvec.0 * (along / separation),
            c_a.1 + dvec.1 * (along / separation),
        );
        let perp = (-dvec.1 / separation, dvec.0 / separation);
        struct Candidate {
            rim_distance: f64,
            center: Point3<f64>,
            p_a: Point3<f64>,
            p_b: Point3<f64>,
            t_a: f64,
            t_b: f64,
        }
        let mut best: Option<Candidate> = None;
        for sign in [1.0, -1.0] {
            let candidate = (
                base.0 + perp.0 * chord * sign,
                base.1 + perp.1 * chord * sign,
            );
            if candidate.0 <= tol {
                continue;
            }
            let center_ball = center + radial * candidate.0 + axis_hat * candidate.1;
            let contact = |side: &RevolvedCircleSide, offset: f64| -> Option<(Point3<f64>, f64)> {
                let to_center = center_ball - side.circle_center;
                let distance = to_center.norm();
                if distance <= tol || (distance - offset).abs() > 10.0 * tol {
                    return None;
                }
                let p = side.circle_center + to_center * (side.circle_radius / distance);
                if (p - rim_point).dot(&side.dir) <= tol {
                    return None;
                }
                let t_contact =
                    meridian_seam_parameter(&side.seam_circle, side.t_rim, side.t_foot, p, tol)?;
                Some((p, t_contact))
            };
            let Some((p_a, t_a)) = contact(side_a, offset_a) else {
                continue;
            };
            let Some((p_b, t_b)) = contact(side_b, offset_b) else {
                continue;
            };
            let rim_distance = (center_ball - rim_point).norm();
            if best
                .as_ref()
                .is_none_or(|best| rim_distance < best.rim_distance)
            {
                best = Some(Candidate {
                    rim_distance,
                    center: center_ball,
                    p_a,
                    p_b,
                    t_a,
                    t_b,
                });
            }
        }
        let Some(Candidate {
            center: center_ball,
            p_a,
            p_b,
            t_a,
            t_b,
            ..
        }) = best
        else {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the surfaces or runs past a seam".to_string(),
            ));
        };
        (center_ball, p_a, p_b, t_a, t_b)
    } else {
        let (distance_a, distance_b) =
            rim_distances(spec, side_a.face, side_b.face, &section, tol)?;
        let circle_contact = |side: &RevolvedCircleSide,
                              distance: f64,
                              dir2: (f64, f64)|
         -> Result<(Point3<f64>, f64), BlendError> {
            let center2 = side.circle_center2;
            let dvec = (rim2.0 - center2.0, rim2.1 - center2.1);
            let center_dist = (dvec.0 * dvec.0 + dvec.1 * dvec.1).sqrt();
            if (center_dist - side.circle_radius).abs() > 10.0 * tol || center_dist <= tol {
                return Err(BlendError::Degenerate(
                    "revolved circle rim meridian is inconsistent".to_string(),
                ));
            }
            let a = (center_dist * center_dist + side.circle_radius * side.circle_radius
                - distance * distance)
                / (2.0 * center_dist);
            let chord_sq = side.circle_radius * side.circle_radius - a * a;
            if !chord_sq.is_finite() || chord_sq < 0.0 {
                return Err(BlendError::InvalidInput(
                    "the rim blend does not fit the surfaces".to_string(),
                ));
            }
            let chord = chord_sq.max(0.0).sqrt();
            let base = (
                center2.0 + dvec.0 * (a / center_dist),
                center2.1 + dvec.1 * (a / center_dist),
            );
            let perp = (-dvec.1 / center_dist, dvec.0 / center_dist);
            let mut best: Option<(f64, Point3<f64>, f64)> = None;
            for sign in [1.0, -1.0] {
                let candidate = (
                    base.0 + perp.0 * chord * sign,
                    base.1 + perp.1 * chord * sign,
                );
                let trace = (candidate.0 - rim2.0) * dir2.0 + (candidate.1 - rim2.1) * dir2.1;
                if trace <= tol {
                    continue;
                }
                let p = center + radial * candidate.0 + axis_hat * candidate.1;
                let Some(t_contact) =
                    meridian_seam_parameter(&side.seam_circle, side.t_rim, side.t_foot, p, tol)
                else {
                    continue;
                };
                if best.is_none_or(|(best_trace, _, _)| trace > best_trace) {
                    best = Some((trace, p, t_contact));
                }
            }
            let Some((_, p, t_contact)) = best else {
                return Err(BlendError::InvalidInput(
                    "the rim blend runs past the seam".to_string(),
                ));
            };
            Ok((p, t_contact))
        };
        let (p_a, t_a_contact) = circle_contact(side_a, distance_a, dir_a2)?;
        let (p_b, t_b_contact) = circle_contact(side_b, distance_b, dir_b2)?;
        (center, p_a, p_b, t_a_contact, t_b_contact)
    };
    let (center_a, radius_a) = contact_circle(p_a)?;
    let (center_b, radius_b) = contact_circle(p_b)?;
    let y_axis = axis_hat
        .cross(&radial)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim frame".to_string()))?;
    let circle_use = |normal: &Vector3<f64>, dir: &Vector3<f64>| -> Result<Sense, BlendError> {
        if (normal.cross(&y_axis) - dir).norm() <= 1.0e-5 {
            Ok(Sense::Forward)
        } else if (normal.cross(&(-y_axis)) - dir).norm() <= 1.0e-5 {
            Ok(Sense::Reversed)
        } else {
            Err(BlendError::Degenerate(
                "rim contact circle is misoriented".to_string(),
            ))
        }
    };
    let side_a_use = circle_use(&side_a.normal, &side_a.dir)?;
    let side_b_use = circle_use(&side_b.normal, &side_b.dir)?;
    let band_use_a = side_a_use.flipped();
    let band_use_b = side_b_use.flipped();
    let mut builder = BodyBuilder::new();
    let mut vertex_map: Vec<Option<VertexId>> = vec![None; body.topo().len_vertices()];
    for (i, slot) in vertex_map.iter_mut().enumerate() {
        let vertex = VertexId(i as u32);
        if vertex == rim_vertex {
            continue;
        }
        let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
        let vertex_tol = body.vertex_tolerance(vertex).unwrap_or(t.linear);
        *slot = Some(builder.add_vertex_with_tolerance(point, vertex_tol));
    }
    let v_a = builder.add_vertex_with_tolerance(p_a, t.linear);
    let v_b = builder.add_vertex_with_tolerance(p_b, t.linear);
    let mut edge_map: Vec<Option<EdgeId>> = vec![None; body.topo().len_edges()];
    for (i, slot) in edge_map.iter_mut().enumerate() {
        let old_edge = EdgeId(i as u32);
        if old_edge == edge || old_edge == side_a.seam_edge || old_edge == side_b.seam_edge {
            continue;
        }
        let geometry = body.edge(old_edge).map_err(|_| BlendError::Missing)?;
        let old_start = body
            .topo()
            .edge_start(old_edge)
            .ok_or(BlendError::Missing)?;
        let old_end = body.topo().edge_end(old_edge).ok_or(BlendError::Missing)?;
        let new_start = vertex_map[old_start.0 as usize].ok_or(BlendError::Missing)?;
        let new_end = vertex_map[old_end.0 as usize].ok_or(BlendError::Missing)?;
        let new_edge = if geometry.degenerated {
            builder
                .add_degenerated_edge(new_start, t)
                .map_err(map_build_error)?
        } else {
            builder
                .add_edge_unchecked(
                    geometry.curve.clone(),
                    geometry.range,
                    new_start,
                    new_end,
                    geometry.tolerance,
                )
                .map_err(map_build_error)?
        };
        *slot = Some(new_edge);
    }
    let edge_a = builder
        .add_edge(
            Curve3::Circle(
                Circle3::try_new(center_a, radial, y_axis, radius_a)
                    .map_err(|_| BlendError::Degenerate("degenerate contact circle".to_string()))?,
            ),
            (0.0, std::f64::consts::TAU),
            v_a,
            v_a,
            t,
        )
        .map_err(map_build_error)?;
    let edge_b = builder
        .add_edge(
            Curve3::Circle(
                Circle3::try_new(center_b, radial, y_axis, radius_b)
                    .map_err(|_| BlendError::Degenerate("degenerate contact circle".to_string()))?,
            ),
            (0.0, std::f64::consts::TAU),
            v_b,
            v_b,
            t,
        )
        .map_err(map_build_error)?;
    let make_trimmed_seam = |builder: &mut BodyBuilder,
                             side: &RevolvedCircleSide,
                             contact_vertex: VertexId,
                             t_contact: f64|
     -> Result<EdgeId, BlendError> {
        let foot_mapped = vertex_map[side.foot_vertex.0 as usize].ok_or(BlendError::Missing)?;
        let (new_start, new_end, range) = if side.seam_from_rim {
            (contact_vertex, foot_mapped, (t_contact, side.t_foot))
        } else {
            (foot_mapped, contact_vertex, (side.t_foot, t_contact))
        };
        if range.1 <= range.0 {
            return Err(BlendError::Degenerate(
                "degenerate trimmed seam range".to_string(),
            ));
        }
        builder
            .add_edge(
                Curve3::Circle(side.seam_circle.clone()),
                range,
                new_start,
                new_end,
                t,
            )
            .map_err(map_build_error)
    };
    let new_seam_a = make_trimmed_seam(&mut builder, side_a, v_a, t_a_contact)?;
    let new_seam_b = make_trimmed_seam(&mut builder, side_b, v_b, t_b_contact)?;
    let (band_surface, band_seam, band_sense) = if let Some(radius_fillet) = fillet_radius {
        let center2 = (
            (center_ball - center).dot(&radial),
            (center_ball - center).dot(&axis_hat),
        );
        let torus = Torus::try_new(
            center + axis_hat * center2.1,
            radial,
            y_axis,
            axis_hat,
            center2.0,
            radius_fillet,
        )
        .map_err(|_| BlendError::Degenerate("degenerate rim fillet torus".to_string()))?;
        let u_a = (p_a - center_ball)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet contact".to_string()))?;
        let to_b = p_b - center_ball;
        if (to_b.norm() - radius_fillet).abs() > 10.0 * tol {
            return Err(BlendError::Degenerate(
                "rim fillet contact is off the ball".to_string(),
            ));
        }
        let u_b = to_b
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet contact".to_string()))?;
        let dot = u_a.dot(&u_b);
        if dot.abs() > 1.0 - 1.0e-9 {
            return Err(BlendError::Degenerate(
                "degenerate rim fillet section".to_string(),
            ));
        }
        let e2 = (u_b - u_a * dot)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet section".to_string()))?;
        let sweep = ocad_math::deterministic::atan2(u_b.dot(&e2), dot);
        if !sweep.is_finite() || sweep <= tol {
            return Err(BlendError::Degenerate(
                "degenerate rim fillet sweep".to_string(),
            ));
        }
        let seam_circle = Circle3::try_new(center_ball, u_a, e2, radius_fillet)
            .map_err(|_| BlendError::Degenerate("degenerate rim fillet seam".to_string()))?;
        let seam = builder
            .add_edge(Curve3::Circle(seam_circle), (0.0, sweep), v_a, v_b, t)
            .map_err(map_build_error)?;
        let t_use = if band_use_a.is_forward() {
            y_axis
        } else {
            -y_axis
        };
        let loop_normal = t_use
            .cross(&e2)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet normal".to_string()))?;
        let dot = loop_normal.dot(&u_a);
        if dot.abs() < 0.5 {
            return Ok(None);
        }
        (Surface::Torus(torus), seam, dot > 0.0)
    } else {
        let axial_a = (p_a - center).dot(&axis_hat);
        let axial_b = (p_b - center).dot(&axis_hat);
        let (z_low, r_low, z_high, r_high) = if axial_a < axial_b {
            (axial_a, radius_a, axial_b, radius_b)
        } else {
            (axial_b, radius_b, axial_a, radius_a)
        };
        let canonical = revolved_linear_surface(z_low, r_low, z_high, r_high, tol)?;
        let rotation = nalgebra::Matrix3::from_columns(&[radial, y_axis, axis_hat]);
        let rigid = ocad_math::Rigid3::new(rotation, center.coords);
        let local_a = Point3::new(radius_a, 0.0, axial_a);
        let v_param = match &canonical {
            Surface::Cylinder(cyl) => (local_a - cyl.origin()).dot(&cyl.axis()),
            Surface::Cone(cone) => (local_a - cone.apex()).dot(&cone.axis()),
            _ => {
                return Err(BlendError::Degenerate(
                    "unexpected rim chamfer carrier".to_string(),
                ));
            }
        };
        let surface = canonical.transformed(&rigid);
        let natural = surface
            .evaluate(0.0, v_param)
            .map_err(|_| BlendError::Degenerate("degenerate rim chamfer carrier".to_string()))?
            .normal;
        let face_delta = p_b - p_a;
        let face_length = face_delta.norm();
        if face_length <= tol || !face_length.is_finite() {
            return Err(BlendError::Degenerate(
                "a rim chamfer seam has no length".to_string(),
            ));
        }
        let direction = face_delta / face_length;
        let t_use = if band_use_a.is_forward() {
            y_axis
        } else {
            -y_axis
        };
        let loop_normal = t_use
            .cross(&direction)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim chamfer normal".to_string()))?;
        let dot = loop_normal.dot(&natural);
        if dot.abs() < 0.5 {
            return Ok(None);
        }
        let line = Line3::try_new(p_a, direction)
            .map_err(|_| BlendError::Degenerate("degenerate rim chamfer seam".to_string()))?;
        let seam = builder
            .add_edge(Curve3::Line(line), (0.0, face_length), v_a, v_b, t)
            .map_err(map_build_error)?;
        (surface, seam, dot > 0.0)
    };
    let remap_loop = |loop_: &Loop| -> Result<Loop, BlendError> {
        let mut uses = Vec::with_capacity(loop_.uses.len());
        for edge_use in &loop_.uses {
            let mapped = edge_map
                .get(edge_use.edge.0 as usize)
                .and_then(|entry| *entry)
                .ok_or(BlendError::Missing)?;
            uses.push(EdgeUse {
                edge: mapped,
                sense: edge_use.sense,
            });
        }
        Ok(Loop { uses })
    };
    let mut face_map: Vec<Option<FaceId>> = vec![None; body.topo().len_faces()];
    for (i, slot) in face_map.iter_mut().enumerate() {
        let face = FaceId(i as u32);
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let old_loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        let mut new_loops = Vec::with_capacity(old_loops.len());
        if face == side_a.face || face == side_b.face {
            let (new_edge, edge_sense, new_seam, old_seam) = if face == side_a.face {
                (edge_a, side_a_use, new_seam_a, side_a.seam_edge)
            } else {
                (edge_b, side_b_use, new_seam_b, side_b.seam_edge)
            };
            for loop_ in old_loops {
                let mut uses = Vec::with_capacity(loop_.uses.len());
                for edge_use in &loop_.uses {
                    if edge_use.edge == edge {
                        uses.push(EdgeUse {
                            edge: new_edge,
                            sense: edge_sense,
                        });
                    } else if edge_use.edge == old_seam {
                        uses.push(EdgeUse {
                            edge: new_seam,
                            sense: edge_use.sense,
                        });
                    } else {
                        let mapped = edge_map
                            .get(edge_use.edge.0 as usize)
                            .and_then(|entry| *entry)
                            .ok_or(BlendError::Missing)?;
                        uses.push(EdgeUse {
                            edge: mapped,
                            sense: edge_use.sense,
                        });
                    }
                }
                new_loops.push(Loop { uses });
            }
        } else {
            for loop_ in old_loops {
                new_loops.push(remap_loop(loop_)?);
            }
        }
        let new_face = builder
            .add_face(geometry.surface.clone(), geometry.sense, new_loops, t)
            .map_err(map_build_error)?;
        if let Some(window) = geometry.window {
            builder
                .set_face_window(new_face, Some(window))
                .map_err(map_build_error)?;
        }
        if geometry.outer.len() == old_loops.len()
            && builder
                .set_face_outer(new_face, geometry.outer.clone())
                .is_err()
        {
            return Err(BlendError::Degenerate(
                "could not preserve a face outer-loop mask".to_string(),
            ));
        }
        for pcurve in &geometry.pcurves {
            let Some(mapped) = edge_map.get(pcurve.edge.0 as usize).copied().flatten() else {
                continue;
            };
            builder
                .add_face_pcurve_with_sense(
                    new_face,
                    mapped,
                    pcurve.curve.clone(),
                    pcurve.range,
                    pcurve.sense,
                )
                .map_err(map_build_error)?;
        }
        *slot = Some(new_face);
    }
    let band_face = builder
        .add_face(
            band_surface,
            band_sense,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: edge_a,
                        sense: band_use_a,
                    },
                    EdgeUse {
                        edge: band_seam,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: edge_b,
                        sense: band_use_b,
                    },
                    EdgeUse {
                        edge: band_seam,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            t,
        )
        .map_err(map_build_error)?;
    let shell_uses = body.topo().shell_faces(shell).ok_or(BlendError::Missing)?;
    let mut mapped_shell_uses = Vec::with_capacity(shell_uses.len() + 1);
    for use_ in shell_uses {
        let mapped = face_map[use_.face.0 as usize].ok_or(BlendError::Missing)?;
        mapped_shell_uses.push(FaceUse {
            face: mapped,
            sense: use_.sense,
        });
    }
    mapped_shell_uses.push(FaceUse {
        face: band_face,
        sense: Sense::Forward,
    });
    let new_shell = builder
        .add_shell(mapped_shell_uses, t)
        .map_err(map_build_error)?;
    builder.add_solid(new_shell).map_err(map_build_error)?;
    let result = builder.build();
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

struct SphereRimSide {
    face: FaceId,
    center: Point3<f64>,
    radius: f64,
    seam_edge: EdgeId,
    seam_circle: Circle3,
    foot_vertex: VertexId,
    seam_from_rim: bool,
    t_rim: f64,
    t_foot: f64,
    dir: Vector3<f64>,
    normal: Vector3<f64>,
    sigma: f64,
}

fn try_blend_sphere_sphere_rim(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.len() != 1 || body.topo().len_solids() != 1 || body.topo().len_shells() != 1 {
        return Ok(None);
    }
    let Some(&edge) = selected.iter().next() else {
        return Ok(None);
    };
    let solid = body.solid(SolidId(0)).map_err(|_| BlendError::Missing)?;
    if !solid.voids.is_empty() {
        return Ok(None);
    }
    let shell = solid.shell;
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
    if geometry.degenerated {
        return Ok(None);
    }
    let Curve3::Circle(circle) = &geometry.curve else {
        return Ok(None);
    };
    let start = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
    let end = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
    if start != end
        || ((geometry.range.1 - geometry.range.0) - std::f64::consts::TAU).abs() > 1.0e-6
    {
        return Ok(None);
    }
    let rim_vertex = start;
    let incident = body
        .topo()
        .vertex_edges(rim_vertex)
        .ok_or(BlendError::Missing)?;
    if incident.len() != 3 || !incident.contains(&edge) {
        return Ok(None);
    }
    let mut edge_faces = Vec::new();
    for i in 0..body.topo().len_faces() {
        let face = FaceId(i as u32);
        let loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        let mut count = 0usize;
        for loop_ in loops {
            for edge_use in &loop_.uses {
                if edge_use.edge == edge {
                    count += 1;
                }
            }
        }
        if count > 0 {
            if count != 1 {
                return Ok(None);
            }
            edge_faces.push(face);
        }
    }
    if edge_faces.len() != 2 {
        return Ok(None);
    }
    for &face in &edge_faces {
        let face_geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        if !matches!(face_geometry.surface, Surface::Sphere(_)) {
            return Ok(None);
        }
    }
    let center = circle.center();
    let axis_hat = circle
        .normal()
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim axis".to_string()))?;
    let rim_point = body.point(rim_vertex).map_err(|_| BlendError::Missing)?;
    let radial_raw = rim_point - center;
    if (radial_raw.norm() - circle.radius()).abs() > 10.0 * tol || circle.radius() <= tol {
        return Ok(None);
    }
    let radial = radial_raw
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim radial".to_string()))?;
    if radial.dot(&axis_hat).abs() > 1.0e-6 {
        return Ok(None);
    }
    let t_forward = axis_hat
        .cross(&radial)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim tangent".to_string()))?;
    let mut sides = Vec::with_capacity(2);
    for &face in &edge_faces {
        let face_geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let Surface::Sphere(sphere) = &face_geometry.surface else {
            return Ok(None);
        };
        let sphere_center = sphere.center();
        let sphere_radius = sphere.radius();
        if sphere_radius <= tol
            || (sphere_center - center).cross(&axis_hat).norm() > 10.0 * tol
            || ((rim_point - sphere_center).norm() - sphere_radius).abs() > 10.0 * tol
        {
            return Ok(None);
        }
        let loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        if loops.len() != 1 {
            return Ok(None);
        }
        let loop_ = &loops[0];
        let mut counts: BTreeMap<EdgeId, usize> = BTreeMap::new();
        for edge_use in &loop_.uses {
            *counts.entry(edge_use.edge).or_default() += 1;
        }
        if counts.get(&edge).copied() != Some(1) {
            return Ok(None);
        }
        let mut seam_edge = None;
        let mut seam_circle = None;
        for (&other, &count) in &counts {
            if other == edge {
                continue;
            }
            let other_geometry = body.edge(other).map_err(|_| BlendError::Missing)?;
            match &other_geometry.curve {
                Curve3::Circle(sc) if count == 2 => {
                    if seam_edge.is_some()
                        || (sc.center() - sphere_center).norm() > 10.0 * tol
                        || (sc.radius() - sphere_radius).abs() > 10.0 * tol
                        || sc.normal().dot(&radial).abs() > 1.0e-5
                        || sc.normal().dot(&axis_hat).abs() > 1.0e-5
                    {
                        return Ok(None);
                    }
                    seam_edge = Some(other);
                    seam_circle = Some(sc.clone());
                }
                Curve3::Line(_) if count == 2 => return Ok(None),
                Curve3::Line(_) | Curve3::Circle(_) => {}
                _ => return Ok(None),
            }
        }
        let Some(seam_edge) = seam_edge else {
            return Ok(None);
        };
        let Some(seam_circle) = seam_circle else {
            return Ok(None);
        };
        let rim_use = loop_
            .uses
            .iter()
            .find(|edge_use| edge_use.edge == edge)
            .ok_or(BlendError::Missing)?
            .sense;
        let seam_start = body
            .topo()
            .edge_start(seam_edge)
            .ok_or(BlendError::Missing)?;
        let seam_end = body.topo().edge_end(seam_edge).ok_or(BlendError::Missing)?;
        let (foot_vertex, seam_from_rim) = if seam_start == rim_vertex && seam_end != rim_vertex {
            (seam_end, true)
        } else if seam_end == rim_vertex && seam_start != rim_vertex {
            (seam_start, false)
        } else {
            return Ok(None);
        };
        let seam_geometry = body.edge(seam_edge).map_err(|_| BlendError::Missing)?;
        let t_rim = if seam_from_rim {
            seam_geometry.range.0
        } else {
            seam_geometry.range.1
        };
        let t_foot = if seam_from_rim {
            seam_geometry.range.1
        } else {
            seam_geometry.range.0
        };
        let dir = if seam_from_rim {
            seam_circle.derivative(t_rim)
        } else {
            -seam_circle.derivative(t_rim)
        };
        let dir = dir
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate sphere seam tangent".to_string()))?;
        let sphere_radial = (rim_point - sphere_center)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate sphere rim normal".to_string()))?;
        if dir.dot(&sphere_radial).abs() > 1.0e-5 || dir.dot(&t_forward).abs() > 1.0e-5 {
            return Ok(None);
        }
        let t_loop = if rim_use.is_forward() {
            t_forward
        } else {
            -t_forward
        };
        let normal = t_loop
            .cross(&dir)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate sphere rim normal".to_string()))?;
        if normal.cross(&sphere_radial).norm() > 1.0e-5 {
            return Ok(None);
        }
        let sigma = if normal.dot(&sphere_radial) > 0.0 {
            1.0
        } else {
            -1.0
        };
        sides.push(SphereRimSide {
            face,
            center: sphere_center,
            radius: sphere_radius,
            seam_edge,
            seam_circle,
            foot_vertex,
            seam_from_rim,
            t_rim,
            t_foot,
            dir,
            normal,
            sigma,
        });
    }
    if sides.len() != 2
        || sides[0].seam_edge == sides[1].seam_edge
        || !incident.contains(&sides[0].seam_edge)
        || !incident.contains(&sides[1].seam_edge)
    {
        return Ok(None);
    }
    sides.sort_by_key(|side| side.face.0);
    let side_a = &sides[0];
    let side_b = &sides[1];
    let c1 = side_a.dir.dot(&side_b.normal);
    let c2 = side_b.dir.dot(&side_a.normal);
    let convex = if c1 < -t.angular && c2 < -t.angular {
        true
    } else if c1 > t.angular && c2 > t.angular {
        false
    } else {
        return Err(BlendError::Unsupported(
            "tangent or near-tangent face pair is not blended yet".to_string(),
        ));
    };
    let section = RimSection {
        origin: rim_point,
        wall_dir: side_a.dir,
        cap_dir: side_b.dir,
        wall_normal: side_a.normal,
        cap_normal: side_b.normal,
        convex,
    };
    let fillet_radius = match spec {
        BlendSpec::Fillet { radius } => Some(radius),
        BlendSpec::Chamfer(_) => None,
    };
    let side = if convex { -1.0 } else { 1.0 };
    let h_a = (side_a.center - center).dot(&axis_hat);
    let h_b = (side_b.center - center).dot(&axis_hat);
    let radial_a = (side_a.center - center).dot(&radial);
    let radial_b = (side_b.center - center).dot(&radial);
    if radial_a.abs() > 10.0 * tol || radial_b.abs() > 10.0 * tol {
        return Ok(None);
    }
    let sphere_a2 = (0.0_f64, h_a);
    let sphere_b2 = (0.0_f64, h_b);
    let rim2 = (circle.radius(), 0.0_f64);
    let dir_a2 = (side_a.dir.dot(&radial), side_a.dir.dot(&axis_hat));
    let dir_b2 = (side_b.dir.dot(&radial), side_b.dir.dot(&axis_hat));
    let contact_circle = |point: Point3<f64>| -> Result<(Point3<f64>, f64), BlendError> {
        let delta = point - center;
        let axial = delta.dot(&axis_hat);
        let radial_coord = delta.dot(&radial);
        let off = delta - axis_hat * axial - radial * radial_coord;
        if off.norm() > 10.0 * tol {
            return Err(BlendError::Degenerate(
                "rim contact is off its meridian".to_string(),
            ));
        }
        if !radial_coord.is_finite() || radial_coord <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend runs past the face".to_string(),
            ));
        }
        Ok((center + axis_hat * axial, radial_coord))
    };
    let (center_ball, p_a, p_b, t_a_contact, t_b_contact) = if let Some(radius_fillet) =
        fillet_radius
    {
        if !radius_fillet.is_finite() || radius_fillet <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend size must be positive".to_string(),
            ));
        }
        let offset_a = side_a.radius + side * side_a.sigma * radius_fillet;
        let offset_b = side_b.radius + side * side_b.sigma * radius_fillet;
        if !offset_a.is_finite() || !offset_b.is_finite() || offset_a <= tol || offset_b <= tol {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the spheres".to_string(),
            ));
        }
        let separation = (h_b - h_a).abs();
        if separation <= tol
            || separation > offset_a + offset_b + 10.0 * tol
            || separation < (offset_a - offset_b).abs() - 10.0 * tol
        {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the spheres".to_string(),
            ));
        }
        let along = (separation * separation + offset_a * offset_a - offset_b * offset_b)
            / (2.0 * separation);
        let chord_sq = offset_a * offset_a - along * along;
        if !chord_sq.is_finite() || chord_sq < -tol * tol {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the spheres".to_string(),
            ));
        }
        let chord = chord_sq.max(0.0).sqrt();
        let sign_sep = if h_b > h_a { 1.0 } else { -1.0 };
        let y_center = h_a + sign_sep * along;
        struct Candidate {
            rim_distance: f64,
            center: Point3<f64>,
            p_a: Point3<f64>,
            p_b: Point3<f64>,
            t_a: f64,
            t_b: f64,
        }
        let mut best: Option<Candidate> = None;
        for x_center in [chord, -chord] {
            if x_center <= tol {
                continue;
            }
            let center_ball = center + radial * x_center + axis_hat * y_center;
            let contact = |side: &SphereRimSide, offset: f64| -> Option<(Point3<f64>, f64)> {
                let to_center = center_ball - side.center;
                let distance = to_center.norm();
                if distance <= tol || (distance - offset).abs() > 10.0 * tol {
                    return None;
                }
                let p = side.center + to_center * (side.radius / distance);
                if (p - rim_point).dot(&side.dir) <= tol {
                    return None;
                }
                let t_contact =
                    meridian_seam_parameter(&side.seam_circle, side.t_rim, side.t_foot, p, tol)?;
                Some((p, t_contact))
            };
            let Some((p_a, t_a)) = contact(side_a, offset_a) else {
                continue;
            };
            let Some((p_b, t_b)) = contact(side_b, offset_b) else {
                continue;
            };
            let rim_distance = (center_ball - rim_point).norm();
            if best
                .as_ref()
                .is_none_or(|best| rim_distance < best.rim_distance)
            {
                best = Some(Candidate {
                    rim_distance,
                    center: center_ball,
                    p_a,
                    p_b,
                    t_a,
                    t_b,
                });
            }
        }
        let Some(Candidate {
            center: center_ball,
            p_a,
            p_b,
            t_a,
            t_b,
            ..
        }) = best
        else {
            return Err(BlendError::InvalidInput(
                "the rim blend does not fit the spheres or runs past a seam".to_string(),
            ));
        };
        (center_ball, p_a, p_b, t_a, t_b)
    } else {
        let (distance_a, distance_b) =
            rim_distances(spec, side_a.face, side_b.face, &section, tol)?;
        let sphere_contact = |side: &SphereRimSide,
                              sphere2: (f64, f64),
                              distance: f64,
                              dir2: (f64, f64)|
         -> Result<(Point3<f64>, f64), BlendError> {
            let dvec = (rim2.0 - sphere2.0, rim2.1 - sphere2.1);
            let center_dist = (dvec.0 * dvec.0 + dvec.1 * dvec.1).sqrt();
            if (center_dist - side.radius).abs() > 10.0 * tol || center_dist <= tol {
                return Err(BlendError::Degenerate(
                    "sphere rim meridian is inconsistent".to_string(),
                ));
            }
            let a = (center_dist * center_dist + side.radius * side.radius - distance * distance)
                / (2.0 * center_dist);
            let chord_sq = side.radius * side.radius - a * a;
            if !chord_sq.is_finite() || chord_sq < 0.0 {
                return Err(BlendError::InvalidInput(
                    "the rim blend does not fit the sphere".to_string(),
                ));
            }
            let chord = chord_sq.max(0.0).sqrt();
            let base = (
                sphere2.0 + dvec.0 * (a / center_dist),
                sphere2.1 + dvec.1 * (a / center_dist),
            );
            let perp = (-dvec.1 / center_dist, dvec.0 / center_dist);
            let mut best: Option<(f64, Point3<f64>, f64)> = None;
            for sign in [1.0, -1.0] {
                let candidate = (
                    base.0 + perp.0 * chord * sign,
                    base.1 + perp.1 * chord * sign,
                );
                let trace = (candidate.0 - rim2.0) * dir2.0 + (candidate.1 - rim2.1) * dir2.1;
                if trace <= tol {
                    continue;
                }
                let p = center + radial * candidate.0 + axis_hat * candidate.1;
                let Some(t_contact) =
                    meridian_seam_parameter(&side.seam_circle, side.t_rim, side.t_foot, p, tol)
                else {
                    continue;
                };
                if best.is_none_or(|(best_trace, _, _)| trace > best_trace) {
                    best = Some((trace, p, t_contact));
                }
            }
            let Some((_, p, t_contact)) = best else {
                return Err(BlendError::InvalidInput(
                    "the rim blend runs past the sphere seam".to_string(),
                ));
            };
            Ok((p, t_contact))
        };
        let (p_a, t_a_contact) = sphere_contact(side_a, sphere_a2, distance_a, dir_a2)?;
        let (p_b, t_b_contact) = sphere_contact(side_b, sphere_b2, distance_b, dir_b2)?;
        (center, p_a, p_b, t_a_contact, t_b_contact)
    };
    let (center_a, radius_a) = contact_circle(p_a)?;
    let (center_b, radius_b) = contact_circle(p_b)?;
    let y_axis = axis_hat
        .cross(&radial)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim frame".to_string()))?;
    let circle_use = |normal: &Vector3<f64>, dir: &Vector3<f64>| -> Result<Sense, BlendError> {
        if (normal.cross(&y_axis) - dir).norm() <= 1.0e-5 {
            Ok(Sense::Forward)
        } else if (normal.cross(&(-y_axis)) - dir).norm() <= 1.0e-5 {
            Ok(Sense::Reversed)
        } else {
            Err(BlendError::Degenerate(
                "rim contact circle is misoriented".to_string(),
            ))
        }
    };
    let side_a_use = circle_use(&side_a.normal, &side_a.dir)?;
    let side_b_use = circle_use(&side_b.normal, &side_b.dir)?;
    let band_use_a = side_a_use.flipped();
    let band_use_b = side_b_use.flipped();
    let mut builder = BodyBuilder::new();
    let mut vertex_map: Vec<Option<VertexId>> = vec![None; body.topo().len_vertices()];
    for (i, slot) in vertex_map.iter_mut().enumerate() {
        let vertex = VertexId(i as u32);
        if vertex == rim_vertex {
            continue;
        }
        let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
        let vertex_tol = body.vertex_tolerance(vertex).unwrap_or(t.linear);
        *slot = Some(builder.add_vertex_with_tolerance(point, vertex_tol));
    }
    let v_a = builder.add_vertex_with_tolerance(p_a, t.linear);
    let v_b = builder.add_vertex_with_tolerance(p_b, t.linear);
    let mut edge_map: Vec<Option<EdgeId>> = vec![None; body.topo().len_edges()];
    for (i, slot) in edge_map.iter_mut().enumerate() {
        let old_edge = EdgeId(i as u32);
        if old_edge == edge || old_edge == side_a.seam_edge || old_edge == side_b.seam_edge {
            continue;
        }
        let geometry = body.edge(old_edge).map_err(|_| BlendError::Missing)?;
        let old_start = body
            .topo()
            .edge_start(old_edge)
            .ok_or(BlendError::Missing)?;
        let old_end = body.topo().edge_end(old_edge).ok_or(BlendError::Missing)?;
        let new_start = vertex_map[old_start.0 as usize].ok_or(BlendError::Missing)?;
        let new_end = vertex_map[old_end.0 as usize].ok_or(BlendError::Missing)?;
        let new_edge = if geometry.degenerated {
            builder
                .add_degenerated_edge(new_start, t)
                .map_err(map_build_error)?
        } else {
            builder
                .add_edge_unchecked(
                    geometry.curve.clone(),
                    geometry.range,
                    new_start,
                    new_end,
                    geometry.tolerance,
                )
                .map_err(map_build_error)?
        };
        *slot = Some(new_edge);
    }
    let edge_a = builder
        .add_edge(
            Curve3::Circle(
                Circle3::try_new(center_a, radial, y_axis, radius_a)
                    .map_err(|_| BlendError::Degenerate("degenerate contact circle".to_string()))?,
            ),
            (0.0, std::f64::consts::TAU),
            v_a,
            v_a,
            t,
        )
        .map_err(map_build_error)?;
    let edge_b = builder
        .add_edge(
            Curve3::Circle(
                Circle3::try_new(center_b, radial, y_axis, radius_b)
                    .map_err(|_| BlendError::Degenerate("degenerate contact circle".to_string()))?,
            ),
            (0.0, std::f64::consts::TAU),
            v_b,
            v_b,
            t,
        )
        .map_err(map_build_error)?;
    let make_trimmed_seam = |builder: &mut BodyBuilder,
                             side: &SphereRimSide,
                             contact_vertex: VertexId,
                             t_contact: f64|
     -> Result<EdgeId, BlendError> {
        let foot_mapped = vertex_map[side.foot_vertex.0 as usize].ok_or(BlendError::Missing)?;
        let (new_start, new_end, range) = if side.seam_from_rim {
            (contact_vertex, foot_mapped, (t_contact, side.t_foot))
        } else {
            (foot_mapped, contact_vertex, (side.t_foot, t_contact))
        };
        if range.1 <= range.0 {
            return Err(BlendError::Degenerate(
                "degenerate trimmed sphere seam range".to_string(),
            ));
        }
        builder
            .add_edge(
                Curve3::Circle(side.seam_circle.clone()),
                range,
                new_start,
                new_end,
                t,
            )
            .map_err(map_build_error)
    };
    let new_seam_a = make_trimmed_seam(&mut builder, side_a, v_a, t_a_contact)?;
    let new_seam_b = make_trimmed_seam(&mut builder, side_b, v_b, t_b_contact)?;
    let (band_surface, band_seam, band_sense) = if let Some(radius_fillet) = fillet_radius {
        let center2 = (
            (center_ball - center).dot(&radial),
            (center_ball - center).dot(&axis_hat),
        );
        let torus = Torus::try_new(
            center + axis_hat * center2.1,
            radial,
            y_axis,
            axis_hat,
            center2.0,
            radius_fillet,
        )
        .map_err(|_| BlendError::Degenerate("degenerate rim fillet torus".to_string()))?;
        let u_a = (p_a - center_ball)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet contact".to_string()))?;
        let to_b = p_b - center_ball;
        if (to_b.norm() - radius_fillet).abs() > 10.0 * tol {
            return Err(BlendError::Degenerate(
                "rim fillet contact is off the ball".to_string(),
            ));
        }
        let u_b = to_b
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet contact".to_string()))?;
        let dot = u_a.dot(&u_b);
        if dot.abs() > 1.0 - 1.0e-9 {
            return Err(BlendError::Degenerate(
                "degenerate rim fillet section".to_string(),
            ));
        }
        let e2 = (u_b - u_a * dot)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet section".to_string()))?;
        let sweep = ocad_math::deterministic::atan2(u_b.dot(&e2), dot);
        if !sweep.is_finite() || sweep <= tol {
            return Err(BlendError::Degenerate(
                "degenerate rim fillet sweep".to_string(),
            ));
        }
        let seam_circle = Circle3::try_new(center_ball, u_a, e2, radius_fillet)
            .map_err(|_| BlendError::Degenerate("degenerate rim fillet seam".to_string()))?;
        let seam = builder
            .add_edge(Curve3::Circle(seam_circle), (0.0, sweep), v_a, v_b, t)
            .map_err(map_build_error)?;
        let t_use = if band_use_a.is_forward() {
            y_axis
        } else {
            -y_axis
        };
        let loop_normal = t_use
            .cross(&e2)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim fillet normal".to_string()))?;
        let dot = loop_normal.dot(&u_a);
        if dot.abs() < 0.5 {
            return Ok(None);
        }
        (Surface::Torus(torus), seam, dot > 0.0)
    } else {
        let axial_a = (p_a - center).dot(&axis_hat);
        let axial_b = (p_b - center).dot(&axis_hat);
        let (z_low, r_low, z_high, r_high) = if axial_a < axial_b {
            (axial_a, radius_a, axial_b, radius_b)
        } else {
            (axial_b, radius_b, axial_a, radius_a)
        };
        let canonical = revolved_linear_surface(z_low, r_low, z_high, r_high, tol)?;
        let rotation = nalgebra::Matrix3::from_columns(&[radial, y_axis, axis_hat]);
        let rigid = ocad_math::Rigid3::new(rotation, center.coords);
        let local_a = Point3::new(radius_a, 0.0, axial_a);
        let v_param = match &canonical {
            Surface::Cylinder(cyl) => (local_a - cyl.origin()).dot(&cyl.axis()),
            Surface::Cone(cone) => (local_a - cone.apex()).dot(&cone.axis()),
            _ => {
                return Err(BlendError::Degenerate(
                    "unexpected rim chamfer carrier".to_string(),
                ));
            }
        };
        let surface = canonical.transformed(&rigid);
        let natural = surface
            .evaluate(0.0, v_param)
            .map_err(|_| BlendError::Degenerate("degenerate rim chamfer carrier".to_string()))?
            .normal;
        let face_delta = p_b - p_a;
        let face_length = face_delta.norm();
        if face_length <= tol || !face_length.is_finite() {
            return Err(BlendError::Degenerate(
                "a rim chamfer seam has no length".to_string(),
            ));
        }
        let direction = face_delta / face_length;
        let t_use = if band_use_a.is_forward() {
            y_axis
        } else {
            -y_axis
        };
        let loop_normal = t_use
            .cross(&direction)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim chamfer normal".to_string()))?;
        let dot = loop_normal.dot(&natural);
        if dot.abs() < 0.5 {
            return Ok(None);
        }
        let line = Line3::try_new(p_a, direction)
            .map_err(|_| BlendError::Degenerate("degenerate rim chamfer seam".to_string()))?;
        let seam = builder
            .add_edge(Curve3::Line(line), (0.0, face_length), v_a, v_b, t)
            .map_err(map_build_error)?;
        (surface, seam, dot > 0.0)
    };
    let remap_loop = |loop_: &Loop| -> Result<Loop, BlendError> {
        let mut uses = Vec::with_capacity(loop_.uses.len());
        for edge_use in &loop_.uses {
            let mapped = edge_map
                .get(edge_use.edge.0 as usize)
                .and_then(|entry| *entry)
                .ok_or(BlendError::Missing)?;
            uses.push(EdgeUse {
                edge: mapped,
                sense: edge_use.sense,
            });
        }
        Ok(Loop { uses })
    };
    let mut face_map: Vec<Option<FaceId>> = vec![None; body.topo().len_faces()];
    for (i, slot) in face_map.iter_mut().enumerate() {
        let face = FaceId(i as u32);
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let old_loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        let mut new_loops = Vec::with_capacity(old_loops.len());
        if face == side_a.face || face == side_b.face {
            let (new_edge, edge_sense, new_seam, old_seam) = if face == side_a.face {
                (edge_a, side_a_use, new_seam_a, side_a.seam_edge)
            } else {
                (edge_b, side_b_use, new_seam_b, side_b.seam_edge)
            };
            for loop_ in old_loops {
                let mut uses = Vec::with_capacity(loop_.uses.len());
                for edge_use in &loop_.uses {
                    if edge_use.edge == edge {
                        uses.push(EdgeUse {
                            edge: new_edge,
                            sense: edge_sense,
                        });
                    } else if edge_use.edge == old_seam {
                        uses.push(EdgeUse {
                            edge: new_seam,
                            sense: edge_use.sense,
                        });
                    } else {
                        let mapped = edge_map
                            .get(edge_use.edge.0 as usize)
                            .and_then(|entry| *entry)
                            .ok_or(BlendError::Missing)?;
                        uses.push(EdgeUse {
                            edge: mapped,
                            sense: edge_use.sense,
                        });
                    }
                }
                new_loops.push(Loop { uses });
            }
        } else {
            for loop_ in old_loops {
                new_loops.push(remap_loop(loop_)?);
            }
        }
        let new_face = builder
            .add_face(geometry.surface.clone(), geometry.sense, new_loops, t)
            .map_err(map_build_error)?;
        if let Some(window) = geometry.window {
            builder
                .set_face_window(new_face, Some(window))
                .map_err(map_build_error)?;
        }
        if geometry.outer.len() == old_loops.len()
            && builder
                .set_face_outer(new_face, geometry.outer.clone())
                .is_err()
        {
            return Err(BlendError::Degenerate(
                "could not preserve a face outer-loop mask".to_string(),
            ));
        }
        for pcurve in &geometry.pcurves {
            let Some(mapped) = edge_map.get(pcurve.edge.0 as usize).copied().flatten() else {
                continue;
            };
            builder
                .add_face_pcurve_with_sense(
                    new_face,
                    mapped,
                    pcurve.curve.clone(),
                    pcurve.range,
                    pcurve.sense,
                )
                .map_err(map_build_error)?;
        }
        *slot = Some(new_face);
    }
    let band_face = builder
        .add_face(
            band_surface,
            band_sense,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: edge_a,
                        sense: band_use_a,
                    },
                    EdgeUse {
                        edge: band_seam,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: edge_b,
                        sense: band_use_b,
                    },
                    EdgeUse {
                        edge: band_seam,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            t,
        )
        .map_err(map_build_error)?;
    let shell_uses = body.topo().shell_faces(shell).ok_or(BlendError::Missing)?;
    let mut mapped_shell_uses = Vec::with_capacity(shell_uses.len() + 1);
    for use_ in shell_uses {
        let mapped = face_map[use_.face.0 as usize].ok_or(BlendError::Missing)?;
        mapped_shell_uses.push(FaceUse {
            face: mapped,
            sense: use_.sense,
        });
    }
    mapped_shell_uses.push(FaceUse {
        face: band_face,
        sense: Sense::Forward,
    });
    let new_shell = builder
        .add_shell(mapped_shell_uses, t)
        .map_err(map_build_error)?;
    builder.add_solid(new_shell).map_err(map_build_error)?;
    let result = builder.build();
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

fn rim_distances(
    spec: BlendSpec,
    wall_face: FaceId,
    cap_face: FaceId,
    section: &RimSection,
    tol: f64,
) -> Result<(f64, f64), BlendError> {
    let lower_is_wall = wall_face < cap_face;
    let (dir0, dir1, normal0) = if lower_is_wall {
        (section.wall_dir, section.cap_dir, section.wall_normal)
    } else {
        (section.cap_dir, section.wall_dir, section.cap_normal)
    };
    let (wall, cap) = match spec {
        BlendSpec::Fillet { radius } => (radius, radius),
        BlendSpec::Chamfer(ChamferSpec::Symmetric(d)) => (d, d),
        BlendSpec::Chamfer(ChamferSpec::TwoDistances(a, b)) => {
            if lower_is_wall {
                (a, b)
            } else {
                (b, a)
            }
        }
        BlendSpec::Chamfer(ChamferSpec::DistanceAngle { distance, angle }) => {
            let second = distance_angle_second(
                section.origin,
                dir0,
                dir1,
                normal0,
                section.convex,
                distance,
                angle,
                tol,
            )?;
            if lower_is_wall {
                (distance, second)
            } else {
                (second, distance)
            }
        }
    };
    if !wall.is_finite() || !cap.is_finite() || wall <= 0.0 || cap <= 0.0 {
        return Err(BlendError::InvalidInput(
            "the rim blend size must be finite and positive".to_string(),
        ));
    }
    Ok((wall, cap))
}

fn map_build_error(error: ocad_build::BuildError) -> BlendError {
    BlendError::Degenerate(format!("revolved rim blend construction failed: {error}"))
}

fn revolved_linear_surface(
    z_low: f64,
    r_low: f64,
    z_high: f64,
    r_high: f64,
    tol: f64,
) -> Result<Surface, BlendError> {
    let x = Vector3::new(1.0, 0.0, 0.0);
    let y = Vector3::new(0.0, 1.0, 0.0);
    let z = Vector3::new(0.0, 0.0, 1.0);
    let dz = z_high - z_low;
    if !dz.is_finite() || dz <= tol {
        return Err(BlendError::Degenerate(
            "a rim blend band has no axial span".to_string(),
        ));
    }
    let dr = r_high - r_low;
    if dr.abs() <= tol {
        let radius = 0.5 * (r_low + r_high);
        return Cylinder::try_new(Point3::new(0.0, 0.0, z_low), z, x, y, radius)
            .map(Surface::Cylinder)
            .map_err(|_| BlendError::Degenerate("degenerate rim chamfer cylinder".to_string()));
    }
    if dr > 0.0 {
        let apex_z = z_low - r_low * dz / dr;
        let semi_angle = ocad_math::deterministic::atan2(dr, dz);
        Cone::try_new(Point3::new(0.0, 0.0, apex_z), z, x, y, semi_angle)
            .map(Surface::Cone)
            .map_err(|_| BlendError::Degenerate("degenerate rim chamfer cone".to_string()))
    } else {
        let apex_z = z_low + r_low * dz / (-dr);
        let semi_angle = ocad_math::deterministic::atan2(-dr, dz);
        Cone::try_new(Point3::new(0.0, 0.0, apex_z), -z, x, -y, semi_angle)
            .map(Surface::Cone)
            .map_err(|_| BlendError::Degenerate("degenerate rim chamfer cone".to_string()))
    }
}

fn build_revolved_rim_blend(
    wall: RevolvedWall,
    bottom: Option<RimBlend>,
    top: Option<RimBlend>,
    t: &Tolerances,
) -> Result<Body, BlendError> {
    let height = wall.height;
    let radius_bottom = wall.radius_bottom;
    let radius_top = wall.radius_top;
    let tol = match_tol(t, wall.scale());
    let (sin_a, cos_a) = wall.sin_cos_alpha();
    let alpha = ocad_math::deterministic::atan2(radius_top - radius_bottom, height);

    let mut z_wall_bottom = 0.0;
    let mut r_wall_bottom = radius_bottom;
    let mut r_cap_bottom = radius_bottom;
    match bottom {
        None => {}
        Some(RimBlend::Fillet { radius: r }) => {
            r_cap_bottom = radius_bottom - r * (1.0 - sin_a) / cos_a;
            z_wall_bottom = r * (1.0 - sin_a);
            r_wall_bottom = r_cap_bottom + r * cos_a;
        }
        Some(RimBlend::Chamfer { wall: wall_d, cap }) => {
            r_cap_bottom = radius_bottom - cap;
            z_wall_bottom = wall_d * cos_a;
            r_wall_bottom = radius_bottom + wall_d * sin_a;
        }
    }
    let mut z_wall_top = height;
    let mut r_wall_top = radius_top;
    let mut r_cap_top = radius_top;
    match top {
        None => {}
        Some(RimBlend::Fillet { radius: r }) => {
            r_cap_top = radius_top - r * (1.0 + sin_a) / cos_a;
            z_wall_top = height - r * (1.0 + sin_a);
            r_wall_top = r_cap_top + r * cos_a;
        }
        Some(RimBlend::Chamfer { wall: wall_d, cap }) => {
            r_cap_top = radius_top - cap;
            z_wall_top = height - wall_d * cos_a;
            r_wall_top = radius_top - wall_d * sin_a;
        }
    }
    if !(r_cap_bottom > tol && r_cap_top > tol) {
        return Err(BlendError::InvalidInput(
            "the blend size does not fit the revolved end radius".to_string(),
        ));
    }
    if !(r_wall_bottom > tol && r_wall_top > tol) {
        return Err(BlendError::InvalidInput(
            "the blend size does not fit the revolved wall".to_string(),
        ));
    }
    if z_wall_top - z_wall_bottom <= tol {
        return Err(BlendError::InvalidInput(
            "the blend size leaves no revolved wall".to_string(),
        ));
    }
    if !z_wall_bottom.is_finite()
        || !z_wall_top.is_finite()
        || (r_wall_bottom - wall.radius_at(z_wall_bottom)).abs() > tol
        || (r_wall_top - wall.radius_at(z_wall_top)).abs() > tol
    {
        return Err(BlendError::Degenerate(
            "a blend contact left the revolved wall".to_string(),
        ));
    }

    let x = Vector3::new(1.0, 0.0, 0.0);
    let y = Vector3::new(0.0, 1.0, 0.0);
    let z = Vector3::new(0.0, 0.0, 1.0);
    let mut b = BodyBuilder::new();
    let v_bcap = b.add_vertex(Point3::new(r_cap_bottom, 0.0, 0.0));
    let v_wb = if bottom.is_some() {
        b.add_vertex(Point3::new(r_wall_bottom, 0.0, z_wall_bottom))
    } else {
        v_bcap
    };
    let v_tcap = b.add_vertex(Point3::new(r_cap_top, 0.0, height));
    let v_wt = if top.is_some() {
        b.add_vertex(Point3::new(r_wall_top, 0.0, z_wall_top))
    } else {
        v_tcap
    };
    let add_circle = |b: &mut BodyBuilder,
                      center_z: f64,
                      r: f64,
                      vertex: VertexId|
     -> Result<EdgeId, BlendError> {
        let circle = Circle3::try_new(Point3::new(0.0, 0.0, center_z), x, y, r)
            .map_err(|_| BlendError::Degenerate("degenerate revolved blend circle".to_string()))?;
        b.add_edge(
            Curve3::Circle(circle),
            (0.0, std::f64::consts::TAU),
            vertex,
            vertex,
            t,
        )
        .map_err(map_build_error)
    };
    let e_bcap = add_circle(&mut b, 0.0, r_cap_bottom, v_bcap)?;
    let e_wb = if bottom.is_some() {
        add_circle(&mut b, z_wall_bottom, r_wall_bottom, v_wb)?
    } else {
        e_bcap
    };
    let e_tcap = add_circle(&mut b, height, r_cap_top, v_tcap)?;
    let e_wt = if top.is_some() {
        add_circle(&mut b, z_wall_top, r_wall_top, v_wt)?
    } else {
        e_tcap
    };
    let p_wb = Point3::new(r_wall_bottom, 0.0, z_wall_bottom);
    let p_wt = Point3::new(r_wall_top, 0.0, z_wall_top);
    let wall_delta = p_wt - p_wb;
    let wall_length = wall_delta.norm();
    if wall_length <= tol || !wall_length.is_finite() {
        return Err(BlendError::Degenerate(
            "revolved wall seam has no length".to_string(),
        ));
    }
    let wall_dir = wall_delta / wall_length;
    let line = Line3::try_new(p_wb, wall_dir)
        .map_err(|_| BlendError::Degenerate("degenerate revolved wall seam".to_string()))?;
    let e_wall_seam = b
        .add_edge(Curve3::Line(line), (0.0, wall_length), v_wb, v_wt, t)
        .map_err(map_build_error)?;

    let make_line_seam = |b: &mut BodyBuilder,
                          from: VertexId,
                          to: VertexId,
                          p0: Point3<f64>,
                          p1: Point3<f64>|
     -> Result<EdgeId, BlendError> {
        let delta = p1 - p0;
        let length = delta.norm();
        if length <= tol || !length.is_finite() {
            return Err(BlendError::Degenerate(
                "a rim blend seam has no length".to_string(),
            ));
        }
        let line = Line3::try_new(p0, delta / length)
            .map_err(|_| BlendError::Degenerate("degenerate rim seam".to_string()))?;
        b.add_edge(Curve3::Line(line), (0.0, length), from, to, t)
            .map_err(map_build_error)
    };

    let mut faces = Vec::new();
    let bottom_plane = Plane::try_new(Point3::origin(), x, y)
        .map_err(|_| BlendError::Degenerate("degenerate bottom cap plane".to_string()))?;
    let f_bottom = b
        .add_face(
            Surface::Plane(bottom_plane),
            false,
            vec![Loop {
                uses: vec![EdgeUse {
                    edge: e_bcap,
                    sense: Sense::Reversed,
                }],
            }],
            t,
        )
        .map_err(map_build_error)?;
    faces.push(f_bottom);

    if let Some(blend) = bottom {
        let (surface, seam) = match blend {
            RimBlend::Fillet { radius: r } => {
                let torus = Torus::try_new(Point3::new(0.0, 0.0, r), x, y, z, r_cap_bottom, r)
                    .map_err(|_| {
                        BlendError::Degenerate("degenerate rim fillet torus".to_string())
                    })?;
                let seam_circle = Circle3::try_new(Point3::new(r_cap_bottom, 0.0, r), x, z, r)
                    .map_err(|_| {
                        BlendError::Degenerate("degenerate rim fillet seam".to_string())
                    })?;
                let seam = b
                    .add_edge(
                        Curve3::Circle(seam_circle),
                        (
                            1.5 * std::f64::consts::PI,
                            2.0 * std::f64::consts::PI - alpha,
                        ),
                        v_bcap,
                        v_wb,
                        t,
                    )
                    .map_err(map_build_error)?;
                (Surface::Torus(torus), seam)
            }
            RimBlend::Chamfer { .. } => {
                let surface =
                    revolved_linear_surface(0.0, r_cap_bottom, z_wall_bottom, r_wall_bottom, tol)?;
                let seam = make_line_seam(
                    &mut b,
                    v_bcap,
                    v_wb,
                    Point3::new(r_cap_bottom, 0.0, 0.0),
                    p_wb,
                )?;
                (surface, seam)
            }
        };
        let face = b
            .add_face(
                surface,
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e_wb,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: seam,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e_bcap,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: seam,
                            sense: Sense::Forward,
                        },
                    ],
                }],
                t,
            )
            .map_err(map_build_error)?;
        faces.push(face);
    }

    let wall_surface = if (radius_top - radius_bottom).abs() <= tol {
        let radius = 0.5 * (radius_bottom + radius_top);
        Surface::Cylinder(
            Cylinder::try_new(Point3::origin(), z, x, y, radius)
                .map_err(|_| BlendError::Degenerate("degenerate revolved wall".to_string()))?,
        )
    } else {
        let apex_z = -radius_bottom * height / (radius_top - radius_bottom);
        Surface::Cone(
            Cone::try_new(Point3::new(0.0, 0.0, apex_z), z, x, y, alpha)
                .map_err(|_| BlendError::Degenerate("degenerate revolved wall".to_string()))?,
        )
    };
    let f_wall = b
        .add_face(
            wall_surface,
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: e_wt,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: e_wall_seam,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: e_wb,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: e_wall_seam,
                        sense: Sense::Forward,
                    },
                ],
            }],
            t,
        )
        .map_err(map_build_error)?;
    faces.push(f_wall);

    if let Some(blend) = top {
        let (surface, seam) = match blend {
            RimBlend::Fillet { radius: r } => {
                let center_z = height - r;
                let torus = Torus::try_new(Point3::new(0.0, 0.0, center_z), x, y, z, r_cap_top, r)
                    .map_err(|_| {
                        BlendError::Degenerate("degenerate rim fillet torus".to_string())
                    })?;
                let seam_circle = Circle3::try_new(Point3::new(r_cap_top, 0.0, center_z), x, z, r)
                    .map_err(|_| {
                        BlendError::Degenerate("degenerate rim fillet seam".to_string())
                    })?;
                let seam = b
                    .add_edge(
                        Curve3::Circle(seam_circle),
                        (
                            2.0 * std::f64::consts::PI - alpha,
                            2.5 * std::f64::consts::PI,
                        ),
                        v_wt,
                        v_tcap,
                        t,
                    )
                    .map_err(map_build_error)?;
                (Surface::Torus(torus), seam)
            }
            RimBlend::Chamfer { .. } => {
                let surface =
                    revolved_linear_surface(z_wall_top, r_wall_top, height, r_cap_top, tol)?;
                let seam = make_line_seam(
                    &mut b,
                    v_wt,
                    v_tcap,
                    p_wt,
                    Point3::new(r_cap_top, 0.0, height),
                )?;
                (surface, seam)
            }
        };
        let face = b
            .add_face(
                surface,
                true,
                vec![Loop {
                    uses: vec![
                        EdgeUse {
                            edge: e_tcap,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: seam,
                            sense: Sense::Reversed,
                        },
                        EdgeUse {
                            edge: e_wt,
                            sense: Sense::Forward,
                        },
                        EdgeUse {
                            edge: seam,
                            sense: Sense::Forward,
                        },
                    ],
                }],
                t,
            )
            .map_err(map_build_error)?;
        faces.push(face);
    }

    let top_plane = Plane::try_new(Point3::new(0.0, 0.0, height), x, y)
        .map_err(|_| BlendError::Degenerate("degenerate top cap plane".to_string()))?;
    let f_top = b
        .add_face(
            Surface::Plane(top_plane),
            true,
            vec![Loop {
                uses: vec![EdgeUse {
                    edge: e_tcap,
                    sense: Sense::Forward,
                }],
            }],
            t,
        )
        .map_err(map_build_error)?;
    faces.push(f_top);

    let shell = b
        .add_shell(
            faces
                .into_iter()
                .map(|face| FaceUse {
                    face,
                    sense: Sense::Forward,
                })
                .collect(),
            t,
        )
        .map_err(map_build_error)?;
    b.add_solid(shell).map_err(map_build_error)?;
    Ok(b.build())
}

fn try_blend_revolved_sector_rims(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.is_empty()
        || body.topo().len_solids() != 1
        || body.topo().len_shells() != 1
        || body.topo().len_faces() != 5
    {
        return Ok(None);
    }
    let solid = body.solid(SolidId(0)).map_err(|_| BlendError::Missing)?;
    if !solid.voids.is_empty() {
        return Ok(None);
    }
    let shell_faces = body
        .solid_faces(SolidId(0))
        .map_err(|_| BlendError::Missing)?;
    let mut wall_face = None;
    let mut support = None;
    let mut planes = Vec::new();
    for use_ in shell_faces {
        let geometry = body.face(use_.face).map_err(|_| BlendError::Missing)?;
        match &geometry.surface {
            Surface::Plane(_) => planes.push(use_.face),
            Surface::Cylinder(cylinder) if wall_face.is_none() => {
                wall_face = Some(use_.face);
                support = Some(RevolvedSupport::Cylinder(cylinder.clone()));
            }
            Surface::Cone(cone) if wall_face.is_none() && cone.semi_angle() > 0.0 => {
                wall_face = Some(use_.face);
                support = Some(RevolvedSupport::Cone(cone.clone()));
            }
            _ => return Ok(None),
        }
    }
    let (Some(wall_face), Some(support)) = (wall_face, support) else {
        return Ok(None);
    };
    if planes.len() != 4 {
        return Ok(None);
    }
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let axis = support
        .axis()
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate sector axis".to_string()))?;
    let axis_origin = support.axis_origin();
    let plane_face_set: BTreeSet<FaceId> = planes.iter().copied().collect();
    for &face in &planes {
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let Surface::Plane(plane) = &geometry.surface else {
            return Ok(None);
        };
        let alignment = plane.normal().dot(&axis).abs();
        let is_cap = alignment > 1.0 - 1.0e-7;
        let is_meridian = alignment < 1.0e-6;
        if !is_cap && !is_meridian {
            return Ok(None);
        }
    }
    let wall_loops = body
        .topo()
        .face_loops(wall_face)
        .ok_or(BlendError::Missing)?;
    if wall_loops.len() != 1 || wall_loops[0].uses.len() != 4 {
        return Ok(None);
    }
    let mut arc_edges = Vec::new();
    let mut line_edges = Vec::new();
    let mut used = BTreeSet::new();
    for edge_use in &wall_loops[0].uses {
        if !used.insert(edge_use.edge) {
            return Ok(None);
        }
        let geometry = body.edge(edge_use.edge).map_err(|_| BlendError::Missing)?;
        match &geometry.curve {
            Curve3::Circle(circle) => {
                if geometry.degenerated
                    || geometry.range.1 <= geometry.range.0
                    || (geometry.range.1 - geometry.range.0) >= std::f64::consts::TAU - tol
                {
                    return Ok(None);
                }
                arc_edges.push((edge_use.edge, circle.clone(), geometry.range));
            }
            Curve3::Line(_) => line_edges.push(edge_use.edge),
            _ => return Ok(None),
        }
    }
    if arc_edges.len() != 2 || line_edges.len() != 2 {
        return Ok(None);
    }
    let span = arc_edges[0].2.1 - arc_edges[0].2.0;
    if (span - (arc_edges[1].2.1 - arc_edges[1].2.0)).abs() > 1.0e-6
        || span <= tol
        || span >= std::f64::consts::TAU - tol
    {
        return Ok(None);
    }
    if (arc_edges[0].1.normal() - arc_edges[1].1.normal()).norm() > 1.0e-6
        && (arc_edges[0].1.normal() + arc_edges[1].1.normal()).norm() > 1.0e-6
    {
        return Ok(None);
    }
    let mut arcs = Vec::with_capacity(2);
    for (edge, circle, range) in &arc_edges {
        let relative = circle.center() - axis_origin;
        let axial = relative.dot(&axis);
        let radial = relative - axis * axial;
        if radial.norm() > tol
            || circle.normal().dot(&axis).abs() < 1.0 - 1.0e-7
            || circle.radius() <= tol
        {
            return Ok(None);
        }
        let Some(expected) = support.expected_radius(axial, tol) else {
            return Ok(None);
        };
        if (circle.radius() - expected).abs() > tol {
            return Ok(None);
        }
        arcs.push((*edge, circle.clone(), *range, axial));
    }
    arcs.sort_by(|a, b| a.3.total_cmp(&b.3));
    let bottom_edge = arcs[0].0;
    let top_edge = arcs[1].0;
    if bottom_edge == top_edge
        || (arcs[1].3 - arcs[0].3) <= tol
        || (arcs[0].1.center() - arcs[1].1.center()).norm() <= tol
    {
        return Ok(None);
    }
    let low_center = arcs[0].1.center();
    let high_center = arcs[1].1.center();
    let height_vec = high_center - low_center;
    let height = height_vec.norm();
    if !height.is_finite() || height <= tol {
        return Ok(None);
    }
    let direction = height_vec / height;
    if direction.dot(&axis) < 1.0 - 1.0e-7 {
        return Ok(None);
    }
    let bottom_span = arcs[0].2.1 - arcs[0].2.0;
    let bottom_point = |parameter: f64| {
        Curve3::Circle(arcs[0].1.clone())
            .point(parameter)
            .map_err(|_| BlendError::Missing)
    };
    let top_point = |parameter: f64| {
        Curve3::Circle(arcs[1].1.clone())
            .point(parameter)
            .map_err(|_| BlendError::Missing)
    };
    let b_start = bottom_point(arcs[0].2.0)?;
    let b_end = bottom_point(arcs[0].2.1)?;
    let t_start = top_point(arcs[1].2.0)?;
    let t_end = top_point(arcs[1].2.1)?;
    let radial_dir =
        |point: Point3<f64>, center: Point3<f64>| -> Result<Vector3<f64>, BlendError> {
            (point - center)
                .try_normalize(1.0e-9)
                .ok_or_else(|| BlendError::Degenerate("degenerate sector arc radial".to_string()))
        };
    let bs_r = radial_dir(b_start, low_center)?;
    let be_r = radial_dir(b_end, low_center)?;
    let ts_r = radial_dir(t_start, high_center)?;
    let te_r = radial_dir(t_end, high_center)?;
    if (bs_r - ts_r).norm() > 1.0e-6 || (be_r - te_r).norm() > 1.0e-6 {
        return Ok(None);
    }
    let bottom_start_vertex = body
        .topo()
        .edge_start(bottom_edge)
        .ok_or(BlendError::Missing)?;
    let bottom_end_vertex = body
        .topo()
        .edge_end(bottom_edge)
        .ok_or(BlendError::Missing)?;
    let top_start_vertex = body
        .topo()
        .edge_start(top_edge)
        .ok_or(BlendError::Missing)?;
    let top_end_vertex = body.topo().edge_end(top_edge).ok_or(BlendError::Missing)?;
    let mut start_seam_seen = false;
    let mut end_seam_seen = false;
    for &line in &line_edges {
        let Some((a, b)) = body.topo().edge_start(line).zip(body.topo().edge_end(line)) else {
            return Ok(None);
        };
        let pair = (a.min(b), a.max(b));
        let start_pair = (
            bottom_start_vertex.min(top_start_vertex),
            bottom_start_vertex.max(top_start_vertex),
        );
        let end_pair = (
            bottom_end_vertex.min(top_end_vertex),
            bottom_end_vertex.max(top_end_vertex),
        );
        if pair == start_pair {
            start_seam_seen = true;
        } else if pair == end_pair {
            end_seam_seen = true;
        } else {
            return Ok(None);
        }
    }
    if !start_seam_seen || !end_seam_seen {
        return Ok(None);
    }
    let mut edge_faces: BTreeMap<EdgeId, BTreeSet<FaceId>> = BTreeMap::new();
    for use_ in shell_faces {
        let loops = body
            .topo()
            .face_loops(use_.face)
            .ok_or(BlendError::Missing)?;
        for loop_ in loops {
            for edge_use in &loop_.uses {
                edge_faces
                    .entry(edge_use.edge)
                    .or_default()
                    .insert(use_.face);
            }
        }
    }
    let cap_face_for = |arc_edge: EdgeId| -> Option<FaceId> {
        let faces = edge_faces.get(&arc_edge)?;
        if faces.len() != 2 || !faces.contains(&wall_face) {
            return None;
        }
        let face = *faces.iter().find(|&&face| face != wall_face)?;
        if !plane_face_set.contains(&face) {
            return None;
        }
        let geometry = body.face(face).ok()?;
        let Surface::Plane(plane) = &geometry.surface else {
            return None;
        };
        (plane.normal().dot(&axis).abs() > 1.0 - 1.0e-7).then_some(face)
    };
    let Some(bottom_cap_face) = cap_face_for(bottom_edge) else {
        return Ok(None);
    };
    let Some(top_cap_face) = cap_face_for(top_edge) else {
        return Ok(None);
    };
    if bottom_cap_face == top_cap_face {
        return Ok(None);
    }
    for &edge in &selected {
        if edge != bottom_edge && edge != top_edge {
            return Ok(None);
        }
    }
    let bottom_selected = selected.contains(&bottom_edge);
    let top_selected = selected.contains(&top_edge);
    if !bottom_selected && !top_selected {
        return Ok(None);
    }
    let wall = RevolvedWall {
        radius_bottom: arcs[0].1.radius(),
        radius_top: arcs[1].1.radius(),
        height,
    };
    let bottom_blend = if bottom_selected {
        let section = rim_section(wall, false);
        let (wall_distance, cap_distance) =
            rim_distances(spec, wall_face, bottom_cap_face, &section, tol)?;
        Some(if matches!(spec, BlendSpec::Fillet { .. }) {
            RimBlend::Fillet {
                radius: wall_distance,
            }
        } else {
            RimBlend::Chamfer {
                wall: wall_distance,
                cap: cap_distance,
            }
        })
    } else {
        None
    };
    let top_blend = if top_selected {
        let section = rim_section(wall, true);
        let (wall_distance, cap_distance) =
            rim_distances(spec, wall_face, top_cap_face, &section, tol)?;
        Some(if matches!(spec, BlendSpec::Fillet { .. }) {
            RimBlend::Fillet {
                radius: wall_distance,
            }
        } else {
            RimBlend::Chamfer {
                wall: wall_distance,
                cap: cap_distance,
            }
        })
    } else {
        None
    };
    let normal = arcs[0].1.normal();
    let x_canonical = if normal.dot(&direction) > 0.0 {
        bs_r
    } else {
        be_r
    };
    let y_canonical = direction
        .cross(&x_canonical)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate sector frame".to_string()))?;
    if (x_canonical.cross(&y_canonical) - direction).norm() > 1.0e-6 {
        return Ok(None);
    }
    let rotation = nalgebra::Matrix3::from_columns(&[x_canonical, y_canonical, direction]);
    let transform = ocad_math::Rigid3::new(rotation, low_center.coords);
    let canonical = build_revolved_sector_rim_blend(wall, bottom_span, bottom_blend, top_blend, t)?;
    let result = ocad_build::transformed_body(&canonical, &transform);
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

fn try_blend_revolved_sector_apex_rim(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.len() != 1
        || body.topo().len_solids() != 1
        || body.topo().len_shells() != 1
        || body.topo().len_faces() != 4
    {
        return Ok(None);
    }
    let solid = body.solid(SolidId(0)).map_err(|_| BlendError::Missing)?;
    if !solid.voids.is_empty() {
        return Ok(None);
    }
    let shell_faces = body
        .solid_faces(SolidId(0))
        .map_err(|_| BlendError::Missing)?;
    let mut wall_face = None;
    let mut cone_support = None;
    let mut planes = Vec::new();
    for use_ in shell_faces {
        let geometry = body.face(use_.face).map_err(|_| BlendError::Missing)?;
        match &geometry.surface {
            Surface::Plane(_) => planes.push(use_.face),
            Surface::Cone(cone) if wall_face.is_none() && cone.semi_angle() > 0.0 => {
                wall_face = Some(use_.face);
                cone_support = Some(cone.clone());
            }
            _ => return Ok(None),
        }
    }
    let (Some(wall_face), Some(cone)) = (wall_face, cone_support) else {
        return Ok(None);
    };
    if planes.len() != 3 {
        return Ok(None);
    }
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let support = RevolvedSupport::Cone(cone);
    let axis = support
        .axis()
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate apex sector axis".to_string()))?;
    let apex = support.axis_origin();
    let plane_set: BTreeSet<FaceId> = planes.iter().copied().collect();
    for &face in &planes {
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let Surface::Plane(plane) = &geometry.surface else {
            return Ok(None);
        };
        let alignment = plane.normal().dot(&axis).abs();
        if alignment > 1.0 - 1.0e-7 || alignment < 1.0e-6 {
            continue;
        }
        return Ok(None);
    }
    let wall_loops = body
        .topo()
        .face_loops(wall_face)
        .ok_or(BlendError::Missing)?;
    if wall_loops.len() != 1 || wall_loops[0].uses.len() != 4 {
        return Ok(None);
    }
    let mut arc = None;
    let mut lines = Vec::new();
    let mut degenerate_count = 0usize;
    let mut used = BTreeSet::new();
    for edge_use in &wall_loops[0].uses {
        if !used.insert(edge_use.edge) {
            return Ok(None);
        }
        let geometry = body.edge(edge_use.edge).map_err(|_| BlendError::Missing)?;
        if geometry.degenerated {
            degenerate_count += 1;
            continue;
        }
        match &geometry.curve {
            Curve3::Circle(circle) => {
                if arc.is_some()
                    || geometry.range.1 <= geometry.range.0
                    || (geometry.range.1 - geometry.range.0) >= std::f64::consts::TAU - tol
                {
                    return Ok(None);
                }
                arc = Some((edge_use.edge, circle.clone(), geometry.range));
            }
            Curve3::Line(_) => lines.push(edge_use.edge),
            _ => return Ok(None),
        }
    }
    let Some((bottom_edge, circle, range)) = arc else {
        return Ok(None);
    };
    if lines.len() != 2 || degenerate_count != 1 {
        return Ok(None);
    }
    let span = range.1 - range.0;
    if span <= tol || span >= std::f64::consts::TAU - tol {
        return Ok(None);
    }
    let relative = circle.center() - apex;
    let axial = relative.dot(&axis);
    let radial = relative - axis * axial;
    if radial.norm() > tol
        || circle.normal().dot(&axis).abs() < 1.0 - 1.0e-7
        || circle.radius() <= tol
    {
        return Ok(None);
    }
    let Some(expected) = support.expected_radius(axial, tol) else {
        return Ok(None);
    };
    if (circle.radius() - expected).abs() > tol {
        return Ok(None);
    }
    let Some(&selected_edge) = selected.iter().next() else {
        return Ok(None);
    };
    if selected_edge != bottom_edge {
        return Ok(None);
    }
    let mut edge_faces: BTreeMap<EdgeId, BTreeSet<FaceId>> = BTreeMap::new();
    for use_ in body
        .solid_faces(SolidId(0))
        .map_err(|_| BlendError::Missing)?
    {
        let loops = body
            .topo()
            .face_loops(use_.face)
            .ok_or(BlendError::Missing)?;
        for loop_ in loops {
            for edge_use in &loop_.uses {
                edge_faces
                    .entry(edge_use.edge)
                    .or_default()
                    .insert(use_.face);
            }
        }
    }
    let Some(faces) = edge_faces.get(&bottom_edge) else {
        return Ok(None);
    };
    if faces.len() != 2 || !faces.contains(&wall_face) {
        return Ok(None);
    }
    let Some(cap_face) = faces.iter().copied().find(|&face| face != wall_face) else {
        return Ok(None);
    };
    if !plane_set.contains(&cap_face) {
        return Ok(None);
    }
    let cap_geometry = body.face(cap_face).map_err(|_| BlendError::Missing)?;
    let Surface::Plane(cap_plane) = &cap_geometry.surface else {
        return Ok(None);
    };
    if cap_plane.normal().dot(&axis).abs() < 1.0 - 1.0e-7 {
        return Ok(None);
    }
    let low_center = circle.center();
    let height_vec = apex - low_center;
    let height = height_vec.norm();
    if !height.is_finite() || height <= tol {
        return Ok(None);
    }
    let direction = height_vec / height;
    let low_point = Curve3::Circle(circle.clone())
        .point(range.0)
        .map_err(|_| BlendError::Missing)?;
    let high_point = Curve3::Circle(circle.clone())
        .point(range.1)
        .map_err(|_| BlendError::Missing)?;
    let radial_of = |point: Point3<f64>| -> Result<Vector3<f64>, BlendError> {
        (point - low_center)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate apex rim radial".to_string()))
    };
    let start_radial = radial_of(low_point)?;
    let end_radial = radial_of(high_point)?;
    let normal = circle.normal();
    let x_canonical = if normal.dot(&direction) > 0.0 {
        start_radial
    } else {
        end_radial
    };
    let y_canonical = direction
        .cross(&x_canonical)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate apex sector frame".to_string()))?;
    if (x_canonical.cross(&y_canonical) - direction).norm() > 1.0e-6 {
        return Ok(None);
    }
    let wall = RevolvedWall {
        radius_bottom: circle.radius(),
        radius_top: 0.0,
        height,
    };
    let section = rim_section(wall, false);
    let (wall_distance, cap_distance) = rim_distances(spec, wall_face, cap_face, &section, tol)?;
    let blend = if matches!(spec, BlendSpec::Fillet { .. }) {
        RimBlend::Fillet {
            radius: wall_distance,
        }
    } else {
        RimBlend::Chamfer {
            wall: wall_distance,
            cap: cap_distance,
        }
    };
    let rotation = nalgebra::Matrix3::from_columns(&[x_canonical, y_canonical, direction]);
    let transform = ocad_math::Rigid3::new(rotation, low_center.coords);
    let canonical = build_revolved_sector_apex_rim_blend(wall, span, blend, t)?;
    let result = ocad_build::transformed_body(&canonical, &transform);
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

fn build_revolved_sector_apex_rim_blend(
    wall: RevolvedWall,
    angle: f64,
    blend: RimBlend,
    t: &Tolerances,
) -> Result<Body, BlendError> {
    let height = wall.height;
    let radius_bottom = wall.radius_bottom;
    let tol = match_tol(t, wall.scale());
    if !angle.is_finite() || angle <= tol || angle >= std::f64::consts::TAU - 1.0e-9 {
        return Err(BlendError::Degenerate(
            "degenerate apex sector blend angle".to_string(),
        ));
    }
    let (sin_a, cos_a) = wall.sin_cos_alpha();
    let alpha = ocad_math::deterministic::atan2(-radius_bottom, height);
    let (r_cap_bottom, z_wall_bottom, r_wall_bottom) = match blend {
        RimBlend::Fillet { radius: r } => {
            let cap_radius = radius_bottom - r * (1.0 - sin_a) / cos_a;
            let wall_z = r * (1.0 - sin_a);
            (cap_radius, wall_z, cap_radius + r * cos_a)
        }
        RimBlend::Chamfer { wall: wall_d, cap } => (
            radius_bottom - cap,
            wall_d * cos_a,
            radius_bottom + wall_d * sin_a,
        ),
    };
    if !(r_cap_bottom > tol && r_wall_bottom > tol) {
        return Err(BlendError::InvalidInput(
            "the blend size does not fit the apex cone".to_string(),
        ));
    }
    if z_wall_bottom <= tol || z_wall_bottom >= height - tol {
        return Err(BlendError::InvalidInput(
            "the blend leaves no apex cone wall".to_string(),
        ));
    }
    if (r_wall_bottom - wall.radius_at(z_wall_bottom)).abs() > tol {
        return Err(BlendError::Degenerate(
            "an apex blend contact left the cone wall".to_string(),
        ));
    }
    let x = Vector3::new(1.0, 0.0, 0.0);
    let y = Vector3::new(0.0, 1.0, 0.0);
    let z = Vector3::new(0.0, 0.0, 1.0);
    let radial =
        |u: f64| x * ocad_math::deterministic::cos(u) + y * ocad_math::deterministic::sin(u);
    let at = |r: f64, zz: f64, u: f64| Point3::from(radial(u) * r + z * zz);
    let mut b = BodyBuilder::new();
    let v_cb0 = b.add_vertex(at(r_cap_bottom, 0.0, 0.0));
    let v_cb1 = b.add_vertex(at(r_cap_bottom, 0.0, angle));
    let v_ab = b.add_vertex(Point3::origin());
    let v_apex = b.add_vertex(Point3::new(0.0, 0.0, height));
    let (v_wb0, v_wb1) = (
        b.add_vertex(at(r_wall_bottom, z_wall_bottom, 0.0)),
        b.add_vertex(at(r_wall_bottom, z_wall_bottom, angle)),
    );
    let add_arc = |b: &mut BodyBuilder,
                   zz: f64,
                   r: f64,
                   start: VertexId,
                   end: VertexId|
     -> Result<EdgeId, BlendError> {
        let circle = Circle3::try_new(Point3::new(0.0, 0.0, zz), x, y, r)
            .map_err(|_| BlendError::Degenerate("degenerate apex sector arc".to_string()))?;
        b.add_edge(Curve3::Circle(circle), (0.0, angle), start, end, t)
            .map_err(map_build_error)
    };
    let add_line = |b: &mut BodyBuilder,
                    start: VertexId,
                    end: VertexId,
                    p0: Point3<f64>,
                    p1: Point3<f64>|
     -> Result<EdgeId, BlendError> {
        let delta = p1 - p0;
        let length = delta.norm();
        if length <= tol || !length.is_finite() {
            return Err(BlendError::Degenerate(
                "an apex sector edge has no length".to_string(),
            ));
        }
        let line = Line3::try_new(p0, delta / length)
            .map_err(|_| BlendError::Degenerate("degenerate apex sector line".to_string()))?;
        b.add_edge(Curve3::Line(line), (0.0, length), start, end, t)
            .map_err(map_build_error)
    };
    let e_bcap = add_arc(&mut b, 0.0, r_cap_bottom, v_cb0, v_cb1)?;
    let e_wb = add_arc(&mut b, z_wall_bottom, r_wall_bottom, v_wb0, v_wb1)?;
    let apex_edge = b.add_degenerated_edge(v_apex, t).map_err(map_build_error)?;
    let e_wall_start = add_line(
        &mut b,
        v_wb0,
        v_apex,
        at(r_wall_bottom, z_wall_bottom, 0.0),
        Point3::new(0.0, 0.0, height),
    )?;
    let e_wall_end = add_line(
        &mut b,
        v_wb1,
        v_apex,
        at(r_wall_bottom, z_wall_bottom, angle),
        Point3::new(0.0, 0.0, height),
    )?;
    let e_brad_start = add_line(
        &mut b,
        v_ab,
        v_cb0,
        Point3::origin(),
        at(r_cap_bottom, 0.0, 0.0),
    )?;
    let e_brad_end = add_line(
        &mut b,
        v_ab,
        v_cb1,
        Point3::origin(),
        at(r_cap_bottom, 0.0, angle),
    )?;
    let e_axis = add_line(
        &mut b,
        v_ab,
        v_apex,
        Point3::origin(),
        Point3::new(0.0, 0.0, height),
    )?;
    let add_blend_seam = |b: &mut BodyBuilder,
                          u: f64,
                          cap_vertex: VertexId,
                          wall_vertex: VertexId|
     -> Result<EdgeId, BlendError> {
        let dir = radial(u);
        match blend {
            RimBlend::Fillet { radius: r } => {
                let center = at(r_cap_bottom, r, u);
                let circle = Circle3::try_new(center, dir, z, r).map_err(|_| {
                    BlendError::Degenerate("degenerate apex sector seam".to_string())
                })?;
                b.add_edge(
                    Curve3::Circle(circle),
                    (1.5 * std::f64::consts::PI, std::f64::consts::TAU - alpha),
                    cap_vertex,
                    wall_vertex,
                    t,
                )
                .map_err(map_build_error)
            }
            RimBlend::Chamfer { .. } => add_line(
                b,
                cap_vertex,
                wall_vertex,
                at(r_cap_bottom, 0.0, u),
                at(r_wall_bottom, z_wall_bottom, u),
            ),
        }
    };
    let e_bseam_start = add_blend_seam(&mut b, 0.0, v_cb0, v_wb0)?;
    let e_bseam_end = add_blend_seam(&mut b, angle, v_cb1, v_wb1)?;
    let use_ = |edge: EdgeId, forward: bool| EdgeUse {
        edge,
        sense: if forward {
            Sense::Forward
        } else {
            Sense::Reversed
        },
    };
    let mut faces = Vec::new();
    let bottom_plane = Plane::try_new(Point3::origin(), x, y)
        .map_err(|_| BlendError::Degenerate("degenerate apex sector bottom".to_string()))?;
    faces.push(
        b.add_face(
            Surface::Plane(bottom_plane),
            false,
            vec![Loop {
                uses: vec![
                    use_(e_brad_end, true),
                    use_(e_bcap, false),
                    use_(e_brad_start, false),
                ],
            }],
            t,
        )
        .map_err(map_build_error)?,
    );
    let band_surface = match blend {
        RimBlend::Fillet { radius: r } => Surface::Torus(
            Torus::try_new(Point3::new(0.0, 0.0, r), x, y, z, r_cap_bottom, r)
                .map_err(|_| BlendError::Degenerate("degenerate apex sector torus".to_string()))?,
        ),
        RimBlend::Chamfer { .. } => {
            revolved_linear_surface(0.0, r_cap_bottom, z_wall_bottom, r_wall_bottom, tol)?
        }
    };
    faces.push(
        b.add_face(
            band_surface,
            true,
            vec![Loop {
                uses: vec![
                    use_(e_wb, false),
                    use_(e_bseam_start, false),
                    use_(e_bcap, true),
                    use_(e_bseam_end, true),
                ],
            }],
            t,
        )
        .map_err(map_build_error)?,
    );
    let wall_surface = revolved_linear_surface(z_wall_bottom, r_wall_bottom, height, 0.0, tol)?;
    faces.push(
        b.add_face(
            wall_surface,
            true,
            vec![Loop {
                uses: vec![
                    use_(e_wb, true),
                    use_(e_wall_end, true),
                    use_(apex_edge, true),
                    use_(e_wall_start, false),
                ],
            }],
            t,
        )
        .map_err(map_build_error)?,
    );
    let start_plane = Plane::try_new(Point3::origin(), x, z)
        .map_err(|_| BlendError::Degenerate("degenerate apex sector start".to_string()))?;
    faces.push(
        b.add_face(
            Surface::Plane(start_plane),
            true,
            vec![Loop {
                uses: vec![
                    use_(e_brad_start, true),
                    use_(e_bseam_start, true),
                    use_(e_wall_start, true),
                    use_(e_axis, false),
                ],
            }],
            t,
        )
        .map_err(map_build_error)?,
    );
    let end_radial = radial(angle);
    let end_plane = Plane::try_new(Point3::origin(), end_radial, z)
        .map_err(|_| BlendError::Degenerate("degenerate apex sector end".to_string()))?;
    faces.push(
        b.add_face(
            Surface::Plane(end_plane),
            false,
            vec![Loop {
                uses: vec![
                    use_(e_axis, true),
                    use_(e_wall_end, false),
                    use_(e_bseam_end, false),
                    use_(e_brad_end, false),
                ],
            }],
            t,
        )
        .map_err(map_build_error)?,
    );
    let shell = b
        .add_shell(
            faces
                .into_iter()
                .map(|face| FaceUse {
                    face,
                    sense: Sense::Forward,
                })
                .collect(),
            t,
        )
        .map_err(map_build_error)?;
    b.add_solid(shell).map_err(map_build_error)?;
    Ok(b.build())
}

#[derive(Debug, Clone, Copy)]
enum RevolvedProfile {
    Sphere { radius: f64 },
    Torus { major: f64, minor: f64 },
}

impl RevolvedProfile {
    fn x(self, v: f64) -> f64 {
        match self {
            Self::Sphere { radius } => radius * ocad_math::deterministic::cos(v),
            Self::Torus { major, minor } => major + minor * ocad_math::deterministic::cos(v),
        }
    }

    fn z(self, v: f64) -> f64 {
        match self {
            Self::Sphere { radius } => radius * ocad_math::deterministic::sin(v),
            Self::Torus { minor, .. } => minor * ocad_math::deterministic::sin(v),
        }
    }

    fn offset_x(self, v: f64, radius: f64) -> f64 {
        self.x(v) - radius * ocad_math::deterministic::cos(v)
    }

    fn offset_tube(self, radius: f64) -> Option<f64> {
        match self {
            Self::Sphere { radius: r } => Some(r - radius),
            Self::Torus { minor, .. } => Some(minor - radius),
        }
    }

    fn center_radius(self) -> f64 {
        match self {
            Self::Sphere { .. } => 0.0,
            Self::Torus { major, .. } => major,
        }
    }

    fn curve_radius(self) -> f64 {
        match self {
            Self::Sphere { radius } => radius,
            Self::Torus { minor, .. } => minor,
        }
    }

    fn surface(
        self,
        x: Vector3<f64>,
        y: Vector3<f64>,
        z: Vector3<f64>,
    ) -> Result<Surface, BlendError> {
        match self {
            Self::Sphere { radius } => Sphere::try_new(Point3::origin(), x, y, z, radius)
                .map(Surface::Sphere)
                .map_err(|_| BlendError::Degenerate("degenerate profile sphere".to_string())),
            Self::Torus { major, minor } => Torus::try_new(Point3::origin(), x, y, z, major, minor)
                .map(Surface::Torus)
                .map_err(|_| BlendError::Degenerate("degenerate profile torus".to_string())),
        }
    }
}

fn try_blend_revolved_sector_profile_rims(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.is_empty()
        || !matches!(spec, BlendSpec::Fillet { .. })
        || body.topo().len_solids() != 1
        || body.topo().len_shells() != 1
        || body.topo().len_faces() != 5
    {
        return Ok(None);
    }
    let solid = body.solid(SolidId(0)).map_err(|_| BlendError::Missing)?;
    if !solid.voids.is_empty() {
        return Ok(None);
    }
    let shell_faces = body
        .solid_faces(SolidId(0))
        .map_err(|_| BlendError::Missing)?;
    let mut lateral_face = None;
    let mut profile_kind = None;
    let mut center = None;
    let mut axis = None;
    let mut planes = Vec::new();
    for use_ in shell_faces {
        let geometry = body.face(use_.face).map_err(|_| BlendError::Missing)?;
        match &geometry.surface {
            Surface::Plane(_) => planes.push(use_.face),
            Surface::Sphere(sphere) if lateral_face.is_none() => {
                lateral_face = Some(use_.face);
                profile_kind = Some(RevolvedProfile::Sphere {
                    radius: sphere.radius(),
                });
                center = Some(sphere.center());
                axis = Some(sphere.z_dir());
            }
            Surface::Torus(torus) if lateral_face.is_none() => {
                lateral_face = Some(use_.face);
                profile_kind = Some(RevolvedProfile::Torus {
                    major: torus.major_radius(),
                    minor: torus.minor_radius(),
                });
                center = Some(torus.center());
                axis = Some(torus.z_dir());
            }
            _ => return Ok(None),
        }
    }
    let (Some(lateral_face), Some(profile), Some(center), Some(axis)) =
        (lateral_face, profile_kind, center, axis)
    else {
        return Ok(None);
    };
    if planes.len() != 4 {
        return Ok(None);
    }
    let axis = axis
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate profile axis".to_string()))?;
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let plane_set: BTreeSet<FaceId> = planes.iter().copied().collect();
    for &face in &planes {
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let Surface::Plane(plane) = &geometry.surface else {
            return Ok(None);
        };
        let alignment = plane.normal().dot(&axis).abs();
        if alignment > 1.0 - 1.0e-7 {
            continue;
        }
        if alignment >= 1.0e-6 || (center - plane.origin()).dot(&plane.normal()).abs() > tol {
            return Ok(None);
        }
    }
    let lateral_loops = body
        .topo()
        .face_loops(lateral_face)
        .ok_or(BlendError::Missing)?;
    if lateral_loops.len() != 1 || lateral_loops[0].uses.len() != 4 {
        return Ok(None);
    }
    let mut rim_arcs = Vec::new();
    let mut meridian_arcs = Vec::new();
    let mut used = BTreeSet::new();
    for edge_use in &lateral_loops[0].uses {
        if !used.insert(edge_use.edge) {
            return Ok(None);
        }
        let geometry = body.edge(edge_use.edge).map_err(|_| BlendError::Missing)?;
        let Curve3::Circle(circle) = &geometry.curve else {
            return Ok(None);
        };
        if geometry.degenerated || geometry.range.1 <= geometry.range.0 {
            return Ok(None);
        }
        let alignment = circle.normal().dot(&axis).abs();
        if alignment > 1.0 - 1.0e-7 {
            if (geometry.range.1 - geometry.range.0) >= std::f64::consts::TAU - tol {
                return Ok(None);
            }
            rim_arcs.push((edge_use.edge, circle.clone(), geometry.range));
        } else if alignment < 1.0e-6 {
            meridian_arcs.push((edge_use.edge, circle.clone(), geometry.range));
        } else {
            return Ok(None);
        }
    }
    if rim_arcs.len() != 2 || meridian_arcs.len() != 2 {
        return Ok(None);
    }
    let span = rim_arcs[0].2.1 - rim_arcs[0].2.0;
    if span <= tol
        || span >= std::f64::consts::TAU - tol
        || (span - (rim_arcs[1].2.1 - rim_arcs[1].2.0)).abs() > 1.0e-6
    {
        return Ok(None);
    }
    let vmin = meridian_arcs[0].2.0;
    let vmax = meridian_arcs[0].2.1;
    if !vmin.is_finite()
        || !vmax.is_finite()
        || vmax <= vmin
        || (vmax - meridian_arcs[1].2.1).abs() > 1.0e-6
        || (vmin - meridian_arcs[1].2.0).abs() > 1.0e-6
    {
        return Ok(None);
    }
    let z_min = profile.z(vmin);
    let z_max = profile.z(vmax);
    if !z_max.is_finite()
        || !z_min.is_finite()
        || z_max <= z_min + tol
        || z_max.abs() > 1.0e12
        || z_min.abs() > 1.0e12
    {
        return Ok(None);
    }
    let mut rims = Vec::with_capacity(2);
    for (edge, circle, range) in &rim_arcs {
        let relative = circle.center() - center;
        let axial = relative.dot(&axis);
        let radial = relative - axis * axial;
        if radial.norm() > tol
            || circle.normal().dot(&axis).abs() < 1.0 - 1.0e-7
            || circle.radius() <= tol
        {
            return Ok(None);
        }
        let profile_z = if (axial - z_min).abs() <= tol {
            z_min
        } else if (axial - z_max).abs() <= tol {
            z_max
        } else {
            return Ok(None);
        };
        let profile_v = if (profile_z - z_min).abs() <= tol {
            vmin
        } else {
            vmax
        };
        if (circle.radius() - profile.x(profile_v)).abs() > tol {
            return Ok(None);
        }
        rims.push((*edge, circle.clone(), *range, profile_v, profile_z));
    }
    rims.sort_by(|a, b| a.4.total_cmp(&b.4));
    let bottom = &rims[0];
    let top = &rims[1];
    if bottom.0 == top.0 || (top.4 - bottom.4) <= tol {
        return Ok(None);
    }
    if (bottom.3 - vmin).abs() > 1.0e-6 || (top.3 - vmax).abs() > 1.0e-6 {
        return Ok(None);
    }
    let bottom_edge = bottom.0;
    let top_edge = top.0;
    let bottom_point = |parameter: f64| {
        Curve3::Circle(bottom.1.clone())
            .point(parameter)
            .map_err(|_| BlendError::Missing)
    };
    let top_point = |parameter: f64| {
        Curve3::Circle(top.1.clone())
            .point(parameter)
            .map_err(|_| BlendError::Missing)
    };
    let b_start = bottom_point(bottom.2.0)?;
    let b_end = bottom_point(bottom.2.1)?;
    let t_start = top_point(top.2.0)?;
    let t_end = top_point(top.2.1)?;
    let radial_dir =
        |point: Point3<f64>, circle_center: Point3<f64>| -> Result<Vector3<f64>, BlendError> {
            (point - circle_center)
                .try_normalize(1.0e-9)
                .ok_or_else(|| BlendError::Degenerate("degenerate profile rim radial".to_string()))
        };
    let bs_r = radial_dir(b_start, bottom.1.center())?;
    let be_r = radial_dir(b_end, bottom.1.center())?;
    let ts_r = radial_dir(t_start, top.1.center())?;
    let te_r = radial_dir(t_end, top.1.center())?;
    if (bs_r - ts_r).norm() > 1.0e-6 || (be_r - te_r).norm() > 1.0e-6 {
        return Ok(None);
    }
    for &edge in &selected {
        if edge != bottom_edge && edge != top_edge {
            return Ok(None);
        }
    }
    let bottom_selected = selected.contains(&bottom_edge);
    let top_selected = selected.contains(&top_edge);
    if !bottom_selected && !top_selected {
        return Ok(None);
    }
    let mut edge_faces: BTreeMap<EdgeId, BTreeSet<FaceId>> = BTreeMap::new();
    for use_ in body
        .solid_faces(SolidId(0))
        .map_err(|_| BlendError::Missing)?
    {
        let loops = body
            .topo()
            .face_loops(use_.face)
            .ok_or(BlendError::Missing)?;
        for loop_ in loops {
            for edge_use in &loop_.uses {
                edge_faces
                    .entry(edge_use.edge)
                    .or_default()
                    .insert(use_.face);
            }
        }
    }
    for edge in [bottom_edge, top_edge] {
        let Some(faces) = edge_faces.get(&edge) else {
            return Ok(None);
        };
        if faces.len() != 2 || !faces.contains(&lateral_face) {
            return Ok(None);
        }
        let Some(cap_face) = faces.iter().copied().find(|&face| face != lateral_face) else {
            return Ok(None);
        };
        if !plane_set.contains(&cap_face) {
            return Ok(None);
        }
        let cap_geometry = body.face(cap_face).map_err(|_| BlendError::Missing)?;
        let Surface::Plane(plane) = &cap_geometry.surface else {
            return Ok(None);
        };
        if plane.normal().dot(&axis).abs() < 1.0 - 1.0e-7 {
            return Ok(None);
        }
    }
    let bottom_blend = if bottom_selected {
        let radius = match spec {
            BlendSpec::Fillet { radius } => radius,
            BlendSpec::Chamfer(_) => return Ok(None),
        };
        Some(radius)
    } else {
        None
    };
    let top_blend = if top_selected {
        let radius = match spec {
            BlendSpec::Fillet { radius } => radius,
            BlendSpec::Chamfer(_) => return Ok(None),
        };
        Some(radius)
    } else {
        None
    };
    let normal = bottom.1.normal();
    let x_canonical = if normal.dot(&axis) > 0.0 { bs_r } else { be_r };
    let y_canonical = axis
        .cross(&x_canonical)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate profile frame".to_string()))?;
    if (x_canonical.cross(&y_canonical) - axis).norm() > 1.0e-6 {
        return Ok(None);
    }
    let rotation = nalgebra::Matrix3::from_columns(&[x_canonical, y_canonical, axis]);
    let transform = ocad_math::Rigid3::new(rotation, center.coords);
    let canonical =
        build_revolved_sector_profile_blend(profile, vmin, vmax, span, bottom_blend, top_blend, t)?;
    let result = ocad_build::transformed_body(&canonical, &transform);
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

fn build_revolved_sector_profile_blend(
    profile: RevolvedProfile,
    vmin: f64,
    vmax: f64,
    angle: f64,
    bottom_blend: Option<f64>,
    top_blend: Option<f64>,
    t: &Tolerances,
) -> Result<Body, BlendError> {
    let z_plane_bottom = profile.z(vmin);
    let z_plane_top = profile.z(vmax);
    let scale = z_plane_top
        .abs()
        .max(z_plane_bottom.abs())
        .max(profile.x(vmin).abs())
        .max(profile.x(vmax).abs())
        .max(1.0);
    let tol = match_tol(t, scale);
    if !angle.is_finite() || angle <= tol || angle >= std::f64::consts::TAU - 1.0e-9 {
        return Err(BlendError::Degenerate(
            "degenerate profile sector blend angle".to_string(),
        ));
    }
    let vb = if let Some(radius) = bottom_blend {
        let Some(tube) = profile.offset_tube(radius) else {
            return Err(BlendError::InvalidInput(
                "the profile blend radius does not fit the section".to_string(),
            ));
        };
        if tube <= tol {
            return Err(BlendError::InvalidInput(
                "the profile blend radius exceeds the tube radius".to_string(),
            ));
        }
        let value = (z_plane_bottom + radius) / tube;
        if !value.is_finite() || value <= -1.0 || value >= 1.0 {
            return Err(BlendError::InvalidInput(
                "the bottom blend does not meet the profile".to_string(),
            ));
        }
        let v = ocad_math::deterministic::asin(value);
        if v <= vmin || v >= vmax {
            return Err(BlendError::InvalidInput(
                "the bottom blend contact leaves the profile".to_string(),
            ));
        }
        v
    } else {
        vmin
    };
    let vt = if let Some(radius) = top_blend {
        let Some(tube) = profile.offset_tube(radius) else {
            return Err(BlendError::InvalidInput(
                "the profile blend radius does not fit the section".to_string(),
            ));
        };
        if tube <= tol {
            return Err(BlendError::InvalidInput(
                "the profile blend radius exceeds the tube radius".to_string(),
            ));
        }
        let value = (z_plane_top - radius) / tube;
        if !value.is_finite() || value <= -1.0 || value >= 1.0 {
            return Err(BlendError::InvalidInput(
                "the top blend does not meet the profile".to_string(),
            ));
        }
        let v = ocad_math::deterministic::asin(value);
        if v <= vmin || v >= vmax {
            return Err(BlendError::InvalidInput(
                "the top blend contact leaves the profile".to_string(),
            ));
        }
        v
    } else {
        vmax
    };
    if vt - vb <= tol {
        return Err(BlendError::InvalidInput(
            "the profile blends leave no lateral band".to_string(),
        ));
    }
    let z_wb = profile.z(vb);
    let z_wt = profile.z(vt);
    if z_wt - z_wb <= tol {
        return Err(BlendError::InvalidInput(
            "the profile blends leave no lateral height".to_string(),
        ));
    }
    let r_wb = profile.x(vb);
    let r_wt = profile.x(vt);
    let (r_cb, r_ct) = (
        bottom_blend.map_or(r_wb, |radius| profile.offset_x(vb, radius)),
        top_blend.map_or(r_wt, |radius| profile.offset_x(vt, radius)),
    );
    if !(r_cb > tol
        && r_ct > tol
        && r_wb > tol
        && r_wt > tol
        && r_cb.is_finite()
        && r_ct.is_finite()
        && r_wb.is_finite()
        && r_wt.is_finite())
    {
        return Err(BlendError::InvalidInput(
            "the profile blend leaves no radial band".to_string(),
        ));
    }
    let x = Vector3::new(1.0, 0.0, 0.0);
    let y = Vector3::new(0.0, 1.0, 0.0);
    let z = Vector3::new(0.0, 0.0, 1.0);
    let radial =
        |u: f64| x * ocad_math::deterministic::cos(u) + y * ocad_math::deterministic::sin(u);
    let at = |r: f64, zz: f64, u: f64| Point3::from(radial(u) * r + z * zz);
    let mut b = BodyBuilder::new();
    let v_cb0 = b.add_vertex(at(r_cb, z_plane_bottom, 0.0));
    let v_cb1 = b.add_vertex(at(r_cb, z_plane_bottom, angle));
    let v_ct0 = b.add_vertex(at(r_ct, z_plane_top, 0.0));
    let v_ct1 = b.add_vertex(at(r_ct, z_plane_top, angle));
    let v_ab = b.add_vertex(Point3::new(0.0, 0.0, z_plane_bottom));
    let v_at = b.add_vertex(Point3::new(0.0, 0.0, z_plane_top));
    let (v_wb0, v_wb1) = if bottom_blend.is_some() {
        (
            b.add_vertex(at(r_wb, z_wb, 0.0)),
            b.add_vertex(at(r_wb, z_wb, angle)),
        )
    } else {
        (v_cb0, v_cb1)
    };
    let (v_wt0, v_wt1) = if top_blend.is_some() {
        (
            b.add_vertex(at(r_wt, z_wt, 0.0)),
            b.add_vertex(at(r_wt, z_wt, angle)),
        )
    } else {
        (v_ct0, v_ct1)
    };
    let add_arc = |b: &mut BodyBuilder,
                   zz: f64,
                   r: f64,
                   start: VertexId,
                   end: VertexId|
     -> Result<EdgeId, BlendError> {
        let circle = Circle3::try_new(Point3::new(0.0, 0.0, zz), x, y, r)
            .map_err(|_| BlendError::Degenerate("degenerate profile sector arc".to_string()))?;
        b.add_edge(Curve3::Circle(circle), (0.0, angle), start, end, t)
            .map_err(map_build_error)
    };
    let add_line = |b: &mut BodyBuilder,
                    start: VertexId,
                    end: VertexId,
                    p0: Point3<f64>,
                    p1: Point3<f64>|
     -> Result<EdgeId, BlendError> {
        let delta = p1 - p0;
        let length = delta.norm();
        if length <= tol || !length.is_finite() {
            return Err(BlendError::Degenerate(
                "a profile sector edge has no length".to_string(),
            ));
        }
        let line = Line3::try_new(p0, delta / length)
            .map_err(|_| BlendError::Degenerate("degenerate profile sector line".to_string()))?;
        b.add_edge(Curve3::Line(line), (0.0, length), start, end, t)
            .map_err(map_build_error)
    };
    let add_meridian = |b: &mut BodyBuilder,
                        u: f64,
                        start: VertexId,
                        end: VertexId|
     -> Result<EdgeId, BlendError> {
        let dir = radial(u);
        let circle = Circle3::try_new(
            Point3::from(dir * profile.center_radius()),
            dir,
            z,
            profile.curve_radius(),
        )
        .map_err(|_| BlendError::Degenerate("degenerate profile meridian".to_string()))?;
        b.add_edge(Curve3::Circle(circle), (vb, vt), start, end, t)
            .map_err(map_build_error)
    };
    let e_bcap = add_arc(&mut b, z_plane_bottom, r_cb, v_cb0, v_cb1)?;
    let e_wb = if bottom_blend.is_some() {
        add_arc(&mut b, z_wb, r_wb, v_wb0, v_wb1)?
    } else {
        e_bcap
    };
    let e_tcap = add_arc(&mut b, z_plane_top, r_ct, v_ct0, v_ct1)?;
    let e_wt = if top_blend.is_some() {
        add_arc(&mut b, z_wt, r_wt, v_wt0, v_wt1)?
    } else {
        e_tcap
    };
    let e_wall_start = add_meridian(&mut b, 0.0, v_wb0, v_wt0)?;
    let e_wall_end = add_meridian(&mut b, angle, v_wb1, v_wt1)?;
    let e_brad_start = add_line(
        &mut b,
        v_ab,
        v_cb0,
        Point3::new(0.0, 0.0, z_plane_bottom),
        at(r_cb, z_plane_bottom, 0.0),
    )?;
    let e_brad_end = add_line(
        &mut b,
        v_ab,
        v_cb1,
        Point3::new(0.0, 0.0, z_plane_bottom),
        at(r_cb, z_plane_bottom, angle),
    )?;
    let e_trad_start = add_line(
        &mut b,
        v_at,
        v_ct0,
        Point3::new(0.0, 0.0, z_plane_top),
        at(r_ct, z_plane_top, 0.0),
    )?;
    let e_trad_end = add_line(
        &mut b,
        v_at,
        v_ct1,
        Point3::new(0.0, 0.0, z_plane_top),
        at(r_ct, z_plane_top, angle),
    )?;
    let e_axis = add_line(
        &mut b,
        v_ab,
        v_at,
        Point3::new(0.0, 0.0, z_plane_bottom),
        Point3::new(0.0, 0.0, z_plane_top),
    )?;
    let add_blend_seam = |b: &mut BodyBuilder,
                          u: f64,
                          cap_vertex: VertexId,
                          wall_vertex: VertexId,
                          radius: f64,
                          is_top: bool,
                          v_contact: f64|
     -> Result<EdgeId, BlendError> {
        let dir = radial(u);
        let center_z = if is_top {
            z_plane_top - radius
        } else {
            z_plane_bottom + radius
        };
        let center_r = if is_top { r_ct } else { r_cb };
        let center = at(center_r, center_z, u);
        let circle = Circle3::try_new(center, dir, z, radius)
            .map_err(|_| BlendError::Degenerate("degenerate profile blend seam".to_string()))?;
        let range = if is_top {
            (v_contact, 0.5 * std::f64::consts::PI)
        } else {
            (-0.5 * std::f64::consts::PI, v_contact)
        };
        let (start, end) = if is_top {
            (wall_vertex, cap_vertex)
        } else {
            (cap_vertex, wall_vertex)
        };
        b.add_edge(Curve3::Circle(circle), range, start, end, t)
            .map_err(map_build_error)
    };
    let (e_bseam_start, e_bseam_end) = if let Some(radius) = bottom_blend {
        (
            Some(add_blend_seam(
                &mut b, 0.0, v_cb0, v_wb0, radius, false, vb,
            )?),
            Some(add_blend_seam(
                &mut b, angle, v_cb1, v_wb1, radius, false, vb,
            )?),
        )
    } else {
        (None, None)
    };
    let (e_tseam_start, e_tseam_end) = if let Some(radius) = top_blend {
        (
            Some(add_blend_seam(&mut b, 0.0, v_ct0, v_wt0, radius, true, vt)?),
            Some(add_blend_seam(
                &mut b, angle, v_ct1, v_wt1, radius, true, vt,
            )?),
        )
    } else {
        (None, None)
    };
    let use_ = |edge: EdgeId, forward: bool| EdgeUse {
        edge,
        sense: if forward {
            Sense::Forward
        } else {
            Sense::Reversed
        },
    };
    let mut faces = Vec::new();
    let bottom_plane = Plane::try_new(Point3::new(0.0, 0.0, z_plane_bottom), x, y)
        .map_err(|_| BlendError::Degenerate("degenerate profile bottom".to_string()))?;
    faces.push(
        b.add_face(
            Surface::Plane(bottom_plane),
            false,
            vec![Loop {
                uses: vec![
                    use_(e_brad_end, true),
                    use_(e_bcap, false),
                    use_(e_brad_start, false),
                ],
            }],
            t,
        )
        .map_err(map_build_error)?,
    );
    if let Some(radius) = bottom_blend {
        let (Some(bseam_start), Some(bseam_end)) = (e_bseam_start, e_bseam_end) else {
            return Err(BlendError::Degenerate(
                "missing profile bottom blend seam".to_string(),
            ));
        };
        let surface = Torus::try_new(
            Point3::new(0.0, 0.0, z_plane_bottom + radius),
            x,
            y,
            z,
            r_cb,
            radius,
        )
        .map_err(|_| BlendError::Degenerate("degenerate profile bottom torus".to_string()))?;
        faces.push(
            b.add_face(
                Surface::Torus(surface),
                true,
                vec![Loop {
                    uses: vec![
                        use_(e_wb, false),
                        use_(bseam_start, false),
                        use_(e_bcap, true),
                        use_(bseam_end, true),
                    ],
                }],
                t,
            )
            .map_err(map_build_error)?,
        );
    }
    faces.push(
        b.add_face(
            profile.surface(x, y, z)?,
            true,
            vec![Loop {
                uses: vec![
                    use_(e_wb, true),
                    use_(e_wall_end, true),
                    use_(e_wt, false),
                    use_(e_wall_start, false),
                ],
            }],
            t,
        )
        .map_err(map_build_error)?,
    );
    if let Some(radius) = top_blend {
        let (Some(tseam_start), Some(tseam_end)) = (e_tseam_start, e_tseam_end) else {
            return Err(BlendError::Degenerate(
                "missing profile top blend seam".to_string(),
            ));
        };
        let surface = Torus::try_new(
            Point3::new(0.0, 0.0, z_plane_top - radius),
            x,
            y,
            z,
            r_ct,
            radius,
        )
        .map_err(|_| BlendError::Degenerate("degenerate profile top torus".to_string()))?;
        faces.push(
            b.add_face(
                Surface::Torus(surface),
                true,
                vec![Loop {
                    uses: vec![
                        use_(e_tcap, false),
                        use_(tseam_start, false),
                        use_(e_wt, true),
                        use_(tseam_end, true),
                    ],
                }],
                t,
            )
            .map_err(map_build_error)?,
        );
    }
    let top_plane = Plane::try_new(Point3::new(0.0, 0.0, z_plane_top), x, y)
        .map_err(|_| BlendError::Degenerate("degenerate profile top".to_string()))?;
    faces.push(
        b.add_face(
            Surface::Plane(top_plane),
            true,
            vec![Loop {
                uses: vec![
                    use_(e_trad_start, true),
                    use_(e_tcap, true),
                    use_(e_trad_end, false),
                ],
            }],
            t,
        )
        .map_err(map_build_error)?,
    );
    let start_plane = Plane::try_new(Point3::origin(), x, z)
        .map_err(|_| BlendError::Degenerate("degenerate profile start plane".to_string()))?;
    let mut start_uses = vec![use_(e_brad_start, true)];
    if let Some(seam) = e_bseam_start {
        start_uses.push(use_(seam, true));
    }
    start_uses.push(use_(e_wall_start, true));
    if let Some(seam) = e_tseam_start {
        start_uses.push(use_(seam, true));
    }
    start_uses.push(use_(e_trad_start, false));
    start_uses.push(use_(e_axis, false));
    faces.push(
        b.add_face(
            Surface::Plane(start_plane),
            true,
            vec![Loop { uses: start_uses }],
            t,
        )
        .map_err(map_build_error)?,
    );
    let end_radial = radial(angle);
    let end_plane = Plane::try_new(Point3::origin(), end_radial, z)
        .map_err(|_| BlendError::Degenerate("degenerate profile end plane".to_string()))?;
    let mut end_uses = vec![use_(e_axis, true), use_(e_trad_end, true)];
    if let Some(seam) = e_tseam_end {
        end_uses.push(use_(seam, false));
    }
    end_uses.push(use_(e_wall_end, false));
    if let Some(seam) = e_bseam_end {
        end_uses.push(use_(seam, false));
    }
    end_uses.push(use_(e_brad_end, false));
    faces.push(
        b.add_face(
            Surface::Plane(end_plane),
            false,
            vec![Loop { uses: end_uses }],
            t,
        )
        .map_err(map_build_error)?,
    );
    let shell = b
        .add_shell(
            faces
                .into_iter()
                .map(|face| FaceUse {
                    face,
                    sense: Sense::Forward,
                })
                .collect(),
            t,
        )
        .map_err(map_build_error)?;
    b.add_solid(shell).map_err(map_build_error)?;
    Ok(b.build())
}

fn build_revolved_sector_rim_blend(
    wall: RevolvedWall,
    angle: f64,
    bottom: Option<RimBlend>,
    top: Option<RimBlend>,
    t: &Tolerances,
) -> Result<Body, BlendError> {
    let height = wall.height;
    let radius_bottom = wall.radius_bottom;
    let radius_top = wall.radius_top;
    let tol = match_tol(t, wall.scale());
    if !angle.is_finite() || angle <= tol || angle >= std::f64::consts::TAU - 1.0e-9 {
        return Err(BlendError::Degenerate(
            "degenerate sector blend angle".to_string(),
        ));
    }
    let (sin_a, cos_a) = wall.sin_cos_alpha();
    let alpha = ocad_math::deterministic::atan2(radius_top - radius_bottom, height);
    let mut z_wall_bottom = 0.0;
    let mut r_wall_bottom = radius_bottom;
    let mut r_cap_bottom = radius_bottom;
    match bottom {
        None => {}
        Some(RimBlend::Fillet { radius: r }) => {
            r_cap_bottom = radius_bottom - r * (1.0 - sin_a) / cos_a;
            z_wall_bottom = r * (1.0 - sin_a);
            r_wall_bottom = r_cap_bottom + r * cos_a;
        }
        Some(RimBlend::Chamfer { wall: wall_d, cap }) => {
            r_cap_bottom = radius_bottom - cap;
            z_wall_bottom = wall_d * cos_a;
            r_wall_bottom = radius_bottom + wall_d * sin_a;
        }
    }
    let mut z_wall_top = height;
    let mut r_wall_top = radius_top;
    let mut r_cap_top = radius_top;
    match top {
        None => {}
        Some(RimBlend::Fillet { radius: r }) => {
            r_cap_top = radius_top - r * (1.0 + sin_a) / cos_a;
            z_wall_top = height - r * (1.0 + sin_a);
            r_wall_top = r_cap_top + r * cos_a;
        }
        Some(RimBlend::Chamfer { wall: wall_d, cap }) => {
            r_cap_top = radius_top - cap;
            z_wall_top = height - wall_d * cos_a;
            r_wall_top = radius_top - wall_d * sin_a;
        }
    }
    if !(r_cap_bottom > tol && r_cap_top > tol) {
        return Err(BlendError::InvalidInput(
            "the blend size does not fit the revolved end radius".to_string(),
        ));
    }
    if !(r_wall_bottom > tol && r_wall_top > tol) {
        return Err(BlendError::InvalidInput(
            "the blend size does not fit the revolved wall".to_string(),
        ));
    }
    if z_wall_top - z_wall_bottom <= tol {
        return Err(BlendError::InvalidInput(
            "the blend size leaves no revolved wall".to_string(),
        ));
    }
    if !z_wall_bottom.is_finite()
        || !z_wall_top.is_finite()
        || (r_wall_bottom - wall.radius_at(z_wall_bottom)).abs() > tol
        || (r_wall_top - wall.radius_at(z_wall_top)).abs() > tol
    {
        return Err(BlendError::Degenerate(
            "a blend contact left the revolved wall".to_string(),
        ));
    }
    let x = Vector3::new(1.0, 0.0, 0.0);
    let y = Vector3::new(0.0, 1.0, 0.0);
    let z = Vector3::new(0.0, 0.0, 1.0);
    let radial =
        |u: f64| x * ocad_math::deterministic::cos(u) + y * ocad_math::deterministic::sin(u);
    let at = |r: f64, zz: f64, u: f64| Point3::from(radial(u) * r + z * zz);
    let mut b = BodyBuilder::new();
    let v_cb0 = b.add_vertex(at(r_cap_bottom, 0.0, 0.0));
    let v_cb1 = b.add_vertex(at(r_cap_bottom, 0.0, angle));
    let v_ct0 = b.add_vertex(at(r_cap_top, height, 0.0));
    let v_ct1 = b.add_vertex(at(r_cap_top, height, angle));
    let v_ab = b.add_vertex(Point3::origin());
    let v_at = b.add_vertex(Point3::new(0.0, 0.0, height));
    let (v_wb0, v_wb1) = if bottom.is_some() {
        (
            b.add_vertex(at(r_wall_bottom, z_wall_bottom, 0.0)),
            b.add_vertex(at(r_wall_bottom, z_wall_bottom, angle)),
        )
    } else {
        (v_cb0, v_cb1)
    };
    let (v_wt0, v_wt1) = if top.is_some() {
        (
            b.add_vertex(at(r_wall_top, z_wall_top, 0.0)),
            b.add_vertex(at(r_wall_top, z_wall_top, angle)),
        )
    } else {
        (v_ct0, v_ct1)
    };
    let add_arc = |b: &mut BodyBuilder,
                   zz: f64,
                   r: f64,
                   start: VertexId,
                   end: VertexId|
     -> Result<EdgeId, BlendError> {
        let circle = Circle3::try_new(Point3::new(0.0, 0.0, zz), x, y, r)
            .map_err(|_| BlendError::Degenerate("degenerate sector arc".to_string()))?;
        b.add_edge(Curve3::Circle(circle), (0.0, angle), start, end, t)
            .map_err(map_build_error)
    };
    let add_line = |b: &mut BodyBuilder,
                    start: VertexId,
                    end: VertexId,
                    p0: Point3<f64>,
                    p1: Point3<f64>|
     -> Result<EdgeId, BlendError> {
        let delta = p1 - p0;
        let length = delta.norm();
        if length <= tol || !length.is_finite() {
            return Err(BlendError::Degenerate(
                "a sector blend edge has no length".to_string(),
            ));
        }
        let line = Line3::try_new(p0, delta / length)
            .map_err(|_| BlendError::Degenerate("degenerate sector line".to_string()))?;
        b.add_edge(Curve3::Line(line), (0.0, length), start, end, t)
            .map_err(map_build_error)
    };
    let e_bcap = add_arc(&mut b, 0.0, r_cap_bottom, v_cb0, v_cb1)?;
    let e_wb = if bottom.is_some() {
        add_arc(&mut b, z_wall_bottom, r_wall_bottom, v_wb0, v_wb1)?
    } else {
        e_bcap
    };
    let e_tcap = add_arc(&mut b, height, r_cap_top, v_ct0, v_ct1)?;
    let e_wt = if top.is_some() {
        add_arc(&mut b, z_wall_top, r_wall_top, v_wt0, v_wt1)?
    } else {
        e_tcap
    };
    let e_wall_start = add_line(
        &mut b,
        v_wb0,
        v_wt0,
        at(r_wall_bottom, z_wall_bottom, 0.0),
        at(r_wall_top, z_wall_top, 0.0),
    )?;
    let e_wall_end = add_line(
        &mut b,
        v_wb1,
        v_wt1,
        at(r_wall_bottom, z_wall_bottom, angle),
        at(r_wall_top, z_wall_top, angle),
    )?;
    let e_brad_start = add_line(
        &mut b,
        v_ab,
        v_cb0,
        Point3::origin(),
        at(r_cap_bottom, 0.0, 0.0),
    )?;
    let e_brad_end = add_line(
        &mut b,
        v_ab,
        v_cb1,
        Point3::origin(),
        at(r_cap_bottom, 0.0, angle),
    )?;
    let e_trad_start = add_line(
        &mut b,
        v_at,
        v_ct0,
        Point3::new(0.0, 0.0, height),
        at(r_cap_top, height, 0.0),
    )?;
    let e_trad_end = add_line(
        &mut b,
        v_at,
        v_ct1,
        Point3::new(0.0, 0.0, height),
        at(r_cap_top, height, angle),
    )?;
    let e_axis = add_line(
        &mut b,
        v_ab,
        v_at,
        Point3::origin(),
        Point3::new(0.0, 0.0, height),
    )?;
    let add_blend_seam = |b: &mut BodyBuilder,
                          u: f64,
                          cap_contact: (VertexId, f64),
                          wall_contact: (VertexId, f64),
                          blend: RimBlend,
                          is_top: bool|
     -> Result<EdgeId, BlendError> {
        let cap_vertex = cap_contact.0;
        let wall_vertex = wall_contact.0;
        let dir = radial(u);
        match blend {
            RimBlend::Fillet { radius: r } => {
                let center_z = if is_top { height - r } else { r };
                let center_r = if is_top { r_cap_top } else { r_cap_bottom };
                let center = at(center_r, center_z, u);
                let circle = Circle3::try_new(center, dir, z, r).map_err(|_| {
                    BlendError::Degenerate("degenerate sector fillet seam".to_string())
                })?;
                let range = if is_top {
                    (std::f64::consts::TAU - alpha, 2.5 * std::f64::consts::PI)
                } else {
                    (1.5 * std::f64::consts::PI, std::f64::consts::TAU - alpha)
                };
                let (start, end) = if is_top {
                    (wall_vertex, cap_vertex)
                } else {
                    (cap_vertex, wall_vertex)
                };
                b.add_edge(Curve3::Circle(circle), range, start, end, t)
                    .map_err(map_build_error)
            }
            RimBlend::Chamfer { .. } => {
                let p_cap = at(cap_contact.1, if is_top { height } else { 0.0 }, u);
                let p_wall = at(
                    wall_contact.1,
                    if is_top { z_wall_top } else { z_wall_bottom },
                    u,
                );
                if is_top {
                    add_line(b, wall_vertex, cap_vertex, p_wall, p_cap)
                } else {
                    add_line(b, cap_vertex, wall_vertex, p_cap, p_wall)
                }
            }
        }
    };
    let (e_bseam_start, e_bseam_end) = if let Some(blend) = bottom {
        (
            Some(add_blend_seam(
                &mut b,
                0.0,
                (v_cb0, r_cap_bottom),
                (v_wb0, r_wall_bottom),
                blend,
                false,
            )?),
            Some(add_blend_seam(
                &mut b,
                angle,
                (v_cb1, r_cap_bottom),
                (v_wb1, r_wall_bottom),
                blend,
                false,
            )?),
        )
    } else {
        (None, None)
    };
    let (e_tseam_start, e_tseam_end) = if let Some(blend) = top {
        (
            Some(add_blend_seam(
                &mut b,
                0.0,
                (v_ct0, r_cap_top),
                (v_wt0, r_wall_top),
                blend,
                true,
            )?),
            Some(add_blend_seam(
                &mut b,
                angle,
                (v_ct1, r_cap_top),
                (v_wt1, r_wall_top),
                blend,
                true,
            )?),
        )
    } else {
        (None, None)
    };
    let use_ = |edge: EdgeId, forward: bool| EdgeUse {
        edge,
        sense: if forward {
            Sense::Forward
        } else {
            Sense::Reversed
        },
    };
    let mut faces = Vec::new();
    let bottom_plane = Plane::try_new(Point3::origin(), x, y)
        .map_err(|_| BlendError::Degenerate("degenerate sector bottom cap".to_string()))?;
    faces.push(
        b.add_face(
            Surface::Plane(bottom_plane),
            false,
            vec![Loop {
                uses: vec![
                    use_(e_brad_end, true),
                    use_(e_bcap, false),
                    use_(e_brad_start, false),
                ],
            }],
            t,
        )
        .map_err(map_build_error)?,
    );
    if let Some(blend) = bottom {
        let (Some(bseam_start), Some(bseam_end)) = (e_bseam_start, e_bseam_end) else {
            return Err(BlendError::Degenerate(
                "missing bottom sector blend seam".to_string(),
            ));
        };
        let surface = match blend {
            RimBlend::Fillet { radius: r } => Surface::Torus(
                Torus::try_new(Point3::new(0.0, 0.0, r), x, y, z, r_cap_bottom, r)
                    .map_err(|_| BlendError::Degenerate("degenerate sector torus".to_string()))?,
            ),
            RimBlend::Chamfer { .. } => {
                revolved_linear_surface(0.0, r_cap_bottom, z_wall_bottom, r_wall_bottom, tol)?
            }
        };
        faces.push(
            b.add_face(
                surface,
                true,
                vec![Loop {
                    uses: vec![
                        use_(e_wb, false),
                        use_(bseam_start, false),
                        use_(e_bcap, true),
                        use_(bseam_end, true),
                    ],
                }],
                t,
            )
            .map_err(map_build_error)?,
        );
    }
    let wall_surface =
        revolved_linear_surface(z_wall_bottom, r_wall_bottom, z_wall_top, r_wall_top, tol)?;
    faces.push(
        b.add_face(
            wall_surface,
            true,
            vec![Loop {
                uses: vec![
                    use_(e_wb, true),
                    use_(e_wall_end, true),
                    use_(e_wt, false),
                    use_(e_wall_start, false),
                ],
            }],
            t,
        )
        .map_err(map_build_error)?,
    );
    if let Some(blend) = top {
        let (Some(tseam_start), Some(tseam_end)) = (e_tseam_start, e_tseam_end) else {
            return Err(BlendError::Degenerate(
                "missing top sector blend seam".to_string(),
            ));
        };
        let surface = match blend {
            RimBlend::Fillet { radius: r } => Surface::Torus(
                Torus::try_new(Point3::new(0.0, 0.0, height - r), x, y, z, r_cap_top, r)
                    .map_err(|_| BlendError::Degenerate("degenerate sector torus".to_string()))?,
            ),
            RimBlend::Chamfer { .. } => {
                revolved_linear_surface(z_wall_top, r_wall_top, height, r_cap_top, tol)?
            }
        };
        faces.push(
            b.add_face(
                surface,
                true,
                vec![Loop {
                    uses: vec![
                        use_(e_tcap, false),
                        use_(tseam_start, false),
                        use_(e_wt, true),
                        use_(tseam_end, true),
                    ],
                }],
                t,
            )
            .map_err(map_build_error)?,
        );
    }
    let top_plane = Plane::try_new(Point3::new(0.0, 0.0, height), x, y)
        .map_err(|_| BlendError::Degenerate("degenerate sector top cap".to_string()))?;
    faces.push(
        b.add_face(
            Surface::Plane(top_plane),
            true,
            vec![Loop {
                uses: vec![
                    use_(e_trad_start, true),
                    use_(e_tcap, true),
                    use_(e_trad_end, false),
                ],
            }],
            t,
        )
        .map_err(map_build_error)?,
    );
    let start_plane = Plane::try_new(Point3::origin(), x, z)
        .map_err(|_| BlendError::Degenerate("degenerate sector start plane".to_string()))?;
    let mut start_uses = vec![use_(e_brad_start, true)];
    if let Some(seam) = e_bseam_start {
        start_uses.push(use_(seam, true));
    }
    start_uses.push(use_(e_wall_start, true));
    if let Some(seam) = e_tseam_start {
        start_uses.push(use_(seam, true));
    }
    start_uses.push(use_(e_trad_start, false));
    start_uses.push(use_(e_axis, false));
    faces.push(
        b.add_face(
            Surface::Plane(start_plane),
            true,
            vec![Loop { uses: start_uses }],
            t,
        )
        .map_err(map_build_error)?,
    );
    let end_radial = radial(angle);
    let end_plane = Plane::try_new(Point3::origin(), end_radial, z)
        .map_err(|_| BlendError::Degenerate("degenerate sector end plane".to_string()))?;
    let mut end_uses = vec![use_(e_axis, true), use_(e_trad_end, true)];
    if let Some(seam) = e_tseam_end {
        end_uses.push(use_(seam, false));
    }
    end_uses.push(use_(e_wall_end, false));
    if let Some(seam) = e_bseam_end {
        end_uses.push(use_(seam, false));
    }
    end_uses.push(use_(e_brad_end, false));
    faces.push(
        b.add_face(
            Surface::Plane(end_plane),
            false,
            vec![Loop { uses: end_uses }],
            t,
        )
        .map_err(map_build_error)?,
    );
    let shell = b
        .add_shell(
            faces
                .into_iter()
                .map(|face| FaceUse {
                    face,
                    sense: Sense::Forward,
                })
                .collect(),
            t,
        )
        .map_err(map_build_error)?;
    b.add_solid(shell).map_err(map_build_error)?;
    Ok(b.build())
}

#[derive(Debug, Clone)]
enum DevelopableLineFace {
    Plane {
        normal: Vector3<f64>,
    },
    Cylinder {
        origin: Point3<f64>,
        axis: Vector3<f64>,
        radius: f64,
        sigma: f64,
    },
    /// A straight generator of a ruled extrusion face: the profile curve
    /// parametrizes the cross-section and the edge is the extrusion
    /// direction, so the rolling-ball contact is found by intersecting
    /// the profile's offset with the other face's offset line.
    Extrusion {
        profile: Curve3,
        direction: Vector3<f64>,
        normal_sign: f64,
        t_vertex: f64,
        t_other: f64,
    },
}

struct DevelopableLineInfo {
    kind: DevelopableLineFace,
    outward: Vector3<f64>,
    interior: Vector3<f64>,
}

fn face_outer_loop_points(body: &Body, face: FaceId, tol: f64) -> Option<Vec<Point3<f64>>> {
    let geometry = body.face(face).ok()?;
    let loops = body.topo().face_loops(face)?;
    let outer_index = geometry.outer.iter().position(|&flag| flag).unwrap_or(0);
    let loop_ = loops.get(outer_index)?;
    if loop_.uses.is_empty() {
        return None;
    }
    let mut points = Vec::new();
    for edge_use in &loop_.uses {
        let edge = edge_use.edge;
        let geometry = body.edge(edge).ok()?;
        if geometry.degenerated {
            continue;
        }
        let range = geometry.range;
        let topology_start = body.point(body.topo().edge_start(edge)?).ok()?;
        let topology_end = body.point(body.topo().edge_end(edge)?).ok()?;
        let curve_start = geometry.curve.point(range.0).ok()?;
        let curve_end = geometry.curve.point(range.1).ok()?;
        let start_matches_range0 = (topology_start - curve_start).norm() <= 10.0 * tol
            && (topology_end - curve_end).norm() <= 10.0 * tol;
        let start_matches_range1 = (topology_start - curve_end).norm() <= 10.0 * tol
            && (topology_end - curve_start).norm() <= 10.0 * tol;
        let closed = curve_start == curve_end;
        let topo_is_curve_forward = if closed || start_matches_range0 {
            edge_use.sense.is_forward()
        } else if start_matches_range1 {
            !edge_use.sense.is_forward()
        } else {
            return None;
        };
        let (t0, t1) = if topo_is_curve_forward {
            (range.0, range.1)
        } else {
            (range.1, range.0)
        };
        let samples = 8usize;
        for k in 0..samples {
            let t = t0 + (t1 - t0) * (k as f64) / (samples as f64);
            if let Ok(point) = geometry.curve.point(t) {
                points.push(point);
            }
        }
    }
    (points.len() >= 3).then_some(points)
}

fn surface_plane(surface: &Surface) -> Option<ocad_geom::Plane> {
    match surface {
        Surface::Plane(plane) => Some(plane.clone()),
        Surface::Extrusion(extrusion) => extrusion
            .as_plane()
            .or_else(|| extrusion.as_plane_geometric()),
        _ => None,
    }
}

fn surface_cylinder(surface: &Surface) -> Option<ocad_geom::Cylinder> {
    match surface {
        Surface::Cylinder(cylinder) => Some(cylinder.clone()),
        Surface::Extrusion(extrusion) => extrusion.as_cylinder(),
        _ => None,
    }
}

fn planar_face_outward_normal(body: &Body, face: FaceId, tol: f64) -> Option<Vector3<f64>> {
    let geometry = body.face(face).ok()?;
    let plane_normal = surface_plane(&geometry.surface)?.normal();
    let points = face_outer_loop_points(body, face, tol)?;
    let base = points[0];
    let mut area = Vector3::zeros();
    for i in 0..points.len() {
        let a = points[i] - base;
        let b = points[(i + 1) % points.len()] - base;
        area += a.cross(&b);
    }
    let normal = area.try_normalize(1.0e-9)?;
    if normal.dot(&plane_normal).abs() < 1.0 - 1.0e-6 {
        return None;
    }
    Some(normal)
}

fn developable_face_info(
    body: &Body,
    face: FaceId,
    edge: EdgeId,
    edge_t: Vector3<f64>,
    mid: Point3<f64>,
    tol: f64,
) -> Result<Option<DevelopableLineInfo>, BlendError> {
    let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
    let canonical_surface;
    let surface = if let Some(plane) = surface_plane(&geometry.surface) {
        canonical_surface = Surface::Plane(plane);
        Some(&canonical_surface)
    } else if let Some(cylinder) = surface_cylinder(&geometry.surface) {
        canonical_surface = Surface::Cylinder(cylinder);
        Some(&canonical_surface)
    } else {
        None
    };
    let loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
    let mut directed_tangent = None;
    for loop_ in loops {
        for edge_use in &loop_.uses {
            if edge_use.edge == edge {
                directed_tangent = Some(if edge_use.sense.is_forward() {
                    edge_t
                } else {
                    -edge_t
                });
            }
        }
    }
    let Some(directed_tangent) = directed_tangent else {
        return Ok(None);
    };
    if surface.is_none() {
        let Surface::Extrusion(extrusion) = &geometry.surface else {
            return Ok(None);
        };
        let dir = extrusion.dir;
        if dir.cross(&edge_t).norm() > 1.0e-6 {
            return Ok(None);
        }
        let start_v = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
        let end_v = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
        let mut profile = None;
        for &chosen in &[start_v, end_v] {
            for loop_ in loops {
                for edge_use in &loop_.uses {
                    let candidate = edge_use.edge;
                    if candidate == edge {
                        continue;
                    }
                    let edge_start = body
                        .topo()
                        .edge_start(candidate)
                        .ok_or(BlendError::Missing)?;
                    let edge_end = body.topo().edge_end(candidate).ok_or(BlendError::Missing)?;
                    if edge_start != chosen && edge_end != chosen {
                        continue;
                    }
                    let edge_geometry = body.edge(candidate).map_err(|_| BlendError::Missing)?;
                    if edge_geometry.degenerated {
                        continue;
                    }
                    let curve_start = edge_geometry
                        .curve
                        .point(edge_geometry.range.0)
                        .map_err(|_| BlendError::Missing)?;
                    let curve_end = edge_geometry
                        .curve
                        .point(edge_geometry.range.1)
                        .map_err(|_| BlendError::Missing)?;
                    let edge_start_point =
                        body.point(edge_start).map_err(|_| BlendError::Missing)?;
                    let edge_end_point = body.point(edge_end).map_err(|_| BlendError::Missing)?;
                    let forward = if (edge_start_point - curve_start).norm() <= 10.0 * tol
                        && (edge_end_point - curve_end).norm() <= 10.0 * tol
                    {
                        true
                    } else if (edge_start_point - curve_end).norm() <= 10.0 * tol
                        && (edge_end_point - curve_start).norm() <= 10.0 * tol
                    {
                        false
                    } else {
                        return Ok(None);
                    };
                    let (t_vertex, t_other, other_vertex) = if chosen == edge_start {
                        (
                            if forward {
                                edge_geometry.range.0
                            } else {
                                edge_geometry.range.1
                            },
                            if forward {
                                edge_geometry.range.1
                            } else {
                                edge_geometry.range.0
                            },
                            edge_end,
                        )
                    } else {
                        (
                            if forward {
                                edge_geometry.range.1
                            } else {
                                edge_geometry.range.0
                            },
                            if forward {
                                edge_geometry.range.0
                            } else {
                                edge_geometry.range.1
                            },
                            edge_start,
                        )
                    };
                    let _ = other_vertex;
                    let vertex_derivative = edge_geometry
                        .curve
                        .derivative(t_vertex)
                        .map_err(|_| BlendError::Missing)?;
                    let Some(raw_normal) = vertex_derivative.cross(&dir).try_normalize(1.0e-9)
                    else {
                        return Ok(None);
                    };
                    let Some(oriented) = body
                        .face_outward_normal(face, raw_normal)
                        .try_normalize(1.0e-9)
                    else {
                        return Ok(None);
                    };
                    let normal_sign = if oriented.dot(&raw_normal) >= 0.0 {
                        1.0
                    } else {
                        -1.0
                    };
                    let outward = raw_normal * normal_sign;
                    let toward_other = if t_other >= t_vertex { 1.0 } else { -1.0 };
                    let profile_into = vertex_derivative * toward_other;
                    let profile_into = profile_into - edge_t * profile_into.dot(&edge_t);
                    let interior = profile_into.try_normalize(1.0e-9).ok_or_else(|| {
                        BlendError::Degenerate("degenerate face interior direction".to_string())
                    })?;
                    profile = Some((
                        DevelopableLineFace::Extrusion {
                            profile: edge_geometry.curve.clone(),
                            direction: dir,
                            normal_sign,
                            t_vertex,
                            t_other,
                        },
                        outward,
                        interior,
                    ));
                    break;
                }
                if profile.is_some() {
                    break;
                }
            }
            if profile.is_some() {
                break;
            }
        }
        let Some((kind, outward, interior)) = profile else {
            return Ok(None);
        };
        return Ok(Some(DevelopableLineInfo {
            kind,
            outward,
            interior,
        }));
    }
    let Some(surface) = surface else {
        return Ok(None);
    };
    let (kind, outward) = match surface {
        Surface::Plane(_plane) => {
            let outward = body
                .face_outward_normal(face, _plane.normal())
                .try_normalize(1.0e-9)
                .ok_or_else(|| BlendError::Degenerate("degenerate plane normal".to_string()))?;
            let outward = planar_face_outward_normal(body, face, tol).unwrap_or(outward);
            if outward.dot(&edge_t).abs() > 1.0e-6 {
                return Ok(None);
            }
            (DevelopableLineFace::Plane { normal: outward }, outward)
        }
        Surface::Cylinder(cylinder) => {
            let axis = cylinder
                .axis()
                .try_normalize(1.0e-9)
                .ok_or_else(|| BlendError::Degenerate("degenerate cylinder axis".to_string()))?;
            if axis.cross(&edge_t).norm() > 1.0e-6 {
                return Ok(None);
            }
            let relative = mid - cylinder.origin();
            let axial = relative.dot(&axis);
            let radial = relative - axis * axial;
            let rlen = radial.norm();
            if (rlen - cylinder.radius()).abs() > 10.0 * tol || rlen <= tol {
                return Ok(None);
            }
            let radial_unit = radial / rlen;
            let u = ocad_math::deterministic::atan2(
                radial_unit.dot(&cylinder.y_dir()),
                radial_unit.dot(&cylinder.x_dir()),
            );
            let surface_normal = cylinder.normal(u);
            let outward = body
                .face_outward_normal(face, surface_normal)
                .try_normalize(1.0e-9)
                .ok_or_else(|| BlendError::Degenerate("degenerate cylinder normal".to_string()))?;
            let sigma = outward.dot(&radial_unit);
            if (sigma.abs() - 1.0).abs() > 1.0e-6 {
                return Ok(None);
            }
            (
                DevelopableLineFace::Cylinder {
                    origin: cylinder.origin(),
                    axis,
                    radius: cylinder.radius(),
                    sigma,
                },
                outward,
            )
        }
        _ => return Ok(None),
    };
    let interior = outward
        .cross(&directed_tangent)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate face interior direction".to_string()))?;
    Ok(Some(DevelopableLineInfo {
        kind,
        outward,
        interior,
    }))
}

#[allow(clippy::too_many_arguments)]
fn solve_extrusion_contact(
    profile: &Curve3,
    direction: Vector3<f64>,
    normal_sign: f64,
    t_vertex: f64,
    t_other: f64,
    n_plane: Vector3<f64>,
    k: f64,
    p0: Point3<f64>,
    edge_t: Vector3<f64>,
    interior: Vector3<f64>,
    tol: f64,
) -> Result<(Vector3<f64>, Vector3<f64>), BlendError> {
    let eval = |parameter: f64| -> Result<(Vector3<f64>, Vector3<f64>), BlendError> {
        let point = profile.point(parameter).map_err(|_| BlendError::Missing)?;
        let tangent = profile
            .derivative(parameter)
            .map_err(|_| BlendError::Missing)?;
        let normal = tangent
            .cross(&direction)
            .try_normalize(1.0e-9)
            .ok_or_else(|| {
                BlendError::Degenerate("degenerate extrusion profile tangent".to_string())
            })?
            * normal_sign;
        let raw = point - p0;
        let projected = raw - edge_t * raw.dot(&edge_t);
        Ok((projected, normal))
    };
    let residual = |parameter: f64| -> Result<f64, BlendError> {
        let (contact, normal) = eval(parameter)?;
        Ok(contact.dot(&n_plane) + k * (normal.dot(&n_plane) - 1.0))
    };
    const SAMPLES: usize = 96;
    let mut previous_t = t_vertex;
    let mut previous_f = residual(previous_t)?;
    let mut root = None;
    for index in 1..=SAMPLES {
        let fraction = index as f64 / SAMPLES as f64;
        let current_t = t_vertex + (t_other - t_vertex) * fraction;
        let current_f = residual(current_t)?;
        if previous_f * current_f <= 0.0 {
            let mut lo = previous_t;
            let mut hi = current_t;
            let mut flo = previous_f;
            for _ in 0..80 {
                let mid = 0.5 * (lo + hi);
                let fmid = residual(mid)?;
                if flo * fmid <= 0.0 {
                    hi = mid;
                } else {
                    lo = mid;
                    flo = fmid;
                }
            }
            let candidate = 0.5 * (lo + hi);
            let (contact, normal) = eval(candidate)?;
            if contact.dot(&interior) >= -10.0 * tol {
                root = Some((contact, normal));
                break;
            }
        }
        previous_t = current_t;
        previous_f = current_f;
    }
    let Some((contact, normal)) = root else {
        return Err(BlendError::InvalidInput(
            "the blend contact does not fit the extrusion profile".to_string(),
        ));
    };
    Ok((contact, normal))
}

fn solve_developable_center(
    t: Vector3<f64>,
    faces: &[DevelopableLineInfo; 2],
    k: f64,
    p0: Point3<f64>,
    tol: f64,
) -> Result<(Vector3<f64>, [Vector3<f64>; 2]), BlendError> {
    let plane_payload = |n: Vector3<f64>| (n, k);
    let cylinder_payload = |origin: Point3<f64>,
                            axis: Vector3<f64>,
                            radius: f64,
                            sigma: f64|
     -> Result<(Vector3<f64>, f64), BlendError> {
        let mut q = origin - p0;
        q -= t * q.dot(&t);
        let axis_proj = axis.dot(&t);
        if (axis_proj.abs() - 1.0).abs() > 1.0e-6 || (q.norm() - radius).abs() > 1.0e-4 {
            return Err(BlendError::Missing);
        }
        let target = radius + sigma * k;
        if !target.is_finite() || target <= tol {
            return Err(BlendError::InvalidInput(
                "the blend radius does not fit the cylinder".to_string(),
            ));
        }
        Ok((q, target))
    };
    let v;
    let rails: [Vector3<f64>; 2];
    match (&faces[0].kind, &faces[1].kind) {
        (
            DevelopableLineFace::Plane { normal: n0 },
            DevelopableLineFace::Cylinder {
                origin: o1,
                axis: a1,
                radius: r1,
                sigma: s1,
            },
        )
        | (
            DevelopableLineFace::Cylinder {
                origin: o1,
                axis: a1,
                radius: r1,
                sigma: s1,
            },
            DevelopableLineFace::Plane { normal: n0 },
        ) => {
            let (n_plane, _) = plane_payload(*n0);
            let cylinder_first = matches!(faces[0].kind, DevelopableLineFace::Cylinder { .. });
            let (q, rc) = cylinder_payload(*o1, *a1, *r1, *s1)?;
            let signed = n_plane.dot(&q) - k;
            if signed.abs() > rc + 10.0 * tol {
                return Err(BlendError::InvalidInput(
                    "the blend radius does not reach the cylinder".to_string(),
                ));
            }
            let foot = q - n_plane * signed;
            let tang = t
                .cross(&n_plane)
                .try_normalize(1.0e-9)
                .ok_or_else(|| BlendError::Degenerate("degenerate offset line".to_string()))?;
            let h = (rc * rc - signed * signed).max(0.0).sqrt();
            let c0 = foot + tang * h;
            let c1 = foot - tang * h;
            v = if c0.norm_squared() <= c1.norm_squared() {
                c0
            } else {
                c1
            };
            let plane_rail = v - k * n_plane;
            let cyl_rail = q + (v - q) * (*r1 / rc);
            if cylinder_first {
                rails = [cyl_rail, plane_rail];
            } else {
                rails = [plane_rail, cyl_rail];
            }
        }
        (
            DevelopableLineFace::Cylinder {
                origin: o0,
                axis: a0,
                radius: r0,
                sigma: s0,
            },
            DevelopableLineFace::Cylinder {
                origin: o1,
                axis: a1,
                radius: r1,
                sigma: s1,
            },
        ) => {
            let (q0, rc0) = cylinder_payload(*o0, *a0, *r0, *s0)?;
            let (q1, rc1) = cylinder_payload(*o1, *a1, *r1, *s1)?;
            let diff = q1 - q0;
            let distance = diff.norm();
            if distance <= tol || distance > rc0 + rc1 + 10.0 * tol {
                return Err(BlendError::InvalidInput(
                    "the blend radius does not fit between the cylinders".to_string(),
                ));
            }
            let along = (rc0 * rc0 - rc1 * rc1 + distance * distance) / (2.0 * distance);
            let h2 = rc0 * rc0 - along * along;
            if h2 < -10.0 * tol {
                return Err(BlendError::InvalidInput(
                    "the blend radius misses a cylinder".to_string(),
                ));
            }
            let h = h2.max(0.0).sqrt();
            let unit = diff / distance;
            let base = q0 + unit * along;
            let perp = t
                .cross(&unit)
                .try_normalize(1.0e-9)
                .ok_or_else(|| BlendError::Degenerate("degenerate cylinder offset".to_string()))?;
            let c0 = base + perp * h;
            let c1 = base - perp * h;
            v = if c0.norm_squared() <= c1.norm_squared() {
                c0
            } else {
                c1
            };
            let rail0 = q0 + (v - q0) * (*r0 / rc0);
            let rail1 = q1 + (v - q1) * (*r1 / rc1);
            rails = [rail0, rail1];
        }
        (DevelopableLineFace::Plane { normal: n0 }, DevelopableLineFace::Plane { normal: n1 }) => {
            let dot = n0.dot(n1).clamp(-1.0, 1.0);
            let denominator = 1.0 + dot;
            if denominator.abs() <= 1.0e-9 {
                return Err(BlendError::Unsupported(
                    "parallel straight blend faces are not supported".to_string(),
                ));
            }
            v = (n0 + n1) * (k / denominator);
            rails = [v - k * n0, v - k * n1];
        }
        (
            DevelopableLineFace::Plane { normal: n0 },
            DevelopableLineFace::Extrusion {
                profile,
                direction,
                normal_sign,
                t_vertex,
                t_other,
            },
        )
        | (
            DevelopableLineFace::Extrusion {
                profile,
                direction,
                normal_sign,
                t_vertex,
                t_other,
            },
            DevelopableLineFace::Plane { normal: n0 },
        ) => {
            let extrusion_first = matches!(faces[0].kind, DevelopableLineFace::Extrusion { .. });
            let extrusion_index = if extrusion_first { 0 } else { 1 };
            let n_plane = *n0;
            let (contact, normal) = solve_extrusion_contact(
                profile,
                *direction,
                *normal_sign,
                *t_vertex,
                *t_other,
                n_plane,
                k,
                p0,
                t,
                faces[extrusion_index].interior,
                tol,
            )?;
            let center = contact + normal * k;
            let plane_rail = center - n_plane * k;
            v = center;
            rails = if extrusion_first {
                [contact, plane_rail]
            } else {
                [plane_rail, contact]
            };
        }
        (_, _) => {
            return Err(BlendError::Unsupported(
                "the two developable faces have no supported line blend".to_string(),
            ));
        }
    }
    Ok((v, rails))
}

fn edge_contact_extends_curve(
    curve: &Curve3,
    vertex_t: f64,
    other_t: f64,
    point: Point3<f64>,
    tol: f64,
) -> bool {
    let span = other_t - vertex_t;
    if span.abs() <= tol {
        return false;
    }
    match curve {
        Curve3::Line(line) => {
            let direction = line.derivative();
            let parameter = (point - line.origin()).dot(&direction);
            let on_line = (line.point(parameter) - point).norm() <= 10.0 * tol;
            let offset = parameter - vertex_t;
            on_line && offset.abs() > tol && offset * span < 0.0
        }
        Curve3::Circle(circle) => {
            let rel = point - circle.center();
            if (rel.norm() - circle.radius()).abs() > 10.0 * tol {
                return false;
            }
            let angle =
                ocad_math::deterministic::atan2(rel.dot(&circle.y_dir()), rel.dot(&circle.x_dir()));
            let mut delta = angle - vertex_t;
            while delta > std::f64::consts::PI {
                delta -= std::f64::consts::TAU;
            }
            while delta < -std::f64::consts::PI {
                delta += std::f64::consts::TAU;
            }
            delta.abs() > tol && delta * span < 0.0
        }
        _ => false,
    }
}

fn extension_edge_curve(
    curve: &Curve3,
    start: Point3<f64>,
    end: Point3<f64>,
    start_t: f64,
    other_t: f64,
    tol: f64,
) -> Option<(Curve3, (f64, f64))> {
    match curve {
        Curve3::Line(_) => {
            let delta = end - start;
            let length = delta.norm();
            if !length.is_finite() || length <= tol {
                return None;
            }
            let line = Line3::try_new(start, delta / length).ok()?;
            Some((Curve3::Line(line), (0.0, length)))
        }
        Curve3::Circle(circle) => {
            let rel_start = start - circle.center();
            let rel_end = end - circle.center();
            if (rel_start.norm() - circle.radius()).abs() > 10.0 * tol
                || (rel_end.norm() - circle.radius()).abs() > 10.0 * tol
            {
                return None;
            }
            let start_angle = ocad_math::deterministic::atan2(
                rel_start.dot(&circle.y_dir()),
                rel_start.dot(&circle.x_dir()),
            );
            let end_angle = ocad_math::deterministic::atan2(
                rel_end.dot(&circle.y_dir()),
                rel_end.dot(&circle.x_dir()),
            );
            let mut delta = end_angle - start_angle;
            while delta > std::f64::consts::PI {
                delta -= std::f64::consts::TAU;
            }
            while delta < -std::f64::consts::PI {
                delta += std::f64::consts::TAU;
            }
            if delta.abs() <= tol {
                return None;
            }
            if delta * (other_t - start_t) > 0.0 {
                delta = if delta > 0.0 {
                    delta - std::f64::consts::TAU
                } else {
                    delta + std::f64::consts::TAU
                };
            }
            let reached = Curve3::Circle(circle.clone())
                .point(start_angle + delta)
                .ok()?;
            if (reached - end).norm() > 10.0 * tol {
                return None;
            }
            if delta > 0.0 {
                Some((
                    Curve3::Circle(circle.clone()),
                    (start_angle, start_angle + delta),
                ))
            } else {
                let flipped = Circle3::try_new(
                    circle.center(),
                    circle.x_dir(),
                    -circle.y_dir(),
                    circle.radius(),
                )
                .ok()?;
                Some((
                    Curve3::Circle(flipped),
                    (-start_angle, -start_angle - delta),
                ))
            }
        }
        _ => None,
    }
}

fn trimmed_edge_parameter(
    curve: &Curve3,
    old_t: f64,
    other_t: f64,
    point: Point3<f64>,
    tol: f64,
) -> Option<f64> {
    let new_t = match curve {
        Curve3::Line(line) => {
            let dir = line.derivative();
            let t = (point - line.origin()).dot(&dir);
            if (line.point(t) - point).norm() > 10.0 * tol {
                return None;
            }
            t
        }
        Curve3::Circle(circle) => {
            let rel = point - circle.center();
            let angle =
                ocad_math::deterministic::atan2(rel.dot(&circle.y_dir()), rel.dot(&circle.x_dir()));
            let mut delta = angle - old_t;
            while delta > std::f64::consts::PI {
                delta -= std::f64::consts::TAU;
            }
            while delta < -std::f64::consts::PI {
                delta += std::f64::consts::TAU;
            }
            let t = old_t + delta;
            let reached = Curve3::Circle(circle.clone())
                .point(t)
                .map_err(|_| BlendError::Missing)
                .ok()?;
            if (reached - point).norm() > 10.0 * tol {
                return None;
            }
            t
        }
        _ => {
            let domain = (old_t.min(other_t), old_t.max(other_t));
            let (t, distance) =
                ocad_geom::project::curve_closest_point(curve, domain, point).ok()?;
            if distance > 10.0 * tol {
                return None;
            }
            t
        }
    };
    let old_span = old_t - other_t;
    let new_span = new_t - other_t;
    if old_span.abs() <= tol || new_span.abs() <= tol {
        return None;
    }
    if (new_span.abs() - old_span.abs()) >= -tol || old_span.signum() != new_span.signum() {
        return None;
    }
    Some(new_t)
}

struct TrimmedLineEdge {
    face_index: usize,
    /// The contact parameter on this edge at each endpoint of the selected
    /// edge (index 0 = start vertex, 1 = end vertex); an edge can be
    /// trimmed at both ends when it connects the two vertices.
    params: [Option<f64>; 2],
}

/// Finds the point where the rolling-ball contact line through `rail_origin`
/// along `rail_dir` meets an adjacent edge, searching from `vertex_t` toward
/// `other_t` and taking the first local minimum of the perpendicular distance.
fn rail_edge_contact(
    curve: &Curve3,
    vertex_t: f64,
    other_t: f64,
    rail_origin: Point3<f64>,
    rail_dir: Vector3<f64>,
    tol: f64,
) -> Option<(f64, Point3<f64>)> {
    let distance_sq = |t: f64| -> Option<f64> {
        let point = curve.point(t).ok()?;
        let delta = point - rail_origin;
        let perpendicular = delta - rail_dir * delta.dot(&rail_dir);
        Some(perpendicular.norm_squared())
    };
    const STEPS: usize = 64;
    let mut samples = Vec::with_capacity(STEPS + 1);
    for index in 0..=STEPS {
        let fraction = index as f64 / STEPS as f64;
        let t = vertex_t + (other_t - vertex_t) * fraction;
        samples.push((t, distance_sq(t)?));
    }
    let tolerance = 10.0 * tol;
    for index in 1..STEPS {
        let left = samples[index - 1];
        let middle = samples[index];
        let right = samples[index + 1];
        if middle.1 > left.1 || middle.1 > right.1 {
            continue;
        }
        let mut low = left.0;
        let mut high = right.0;
        let ratio = 0.5 * (5.0_f64.sqrt() - 1.0);
        let mut c = high - ratio * (high - low);
        let mut d = low + ratio * (high - low);
        let mut fc = distance_sq(c)?;
        let mut fd = distance_sq(d)?;
        for _ in 0..80 {
            if fc < fd {
                high = d;
                d = c;
                fd = fc;
                c = high - ratio * (high - low);
                fc = distance_sq(c)?;
            } else {
                low = c;
                c = d;
                fc = fd;
                d = low + ratio * (high - low);
                fd = distance_sq(d)?;
            }
        }
        let t = 0.5 * (low + high);
        let value = distance_sq(t)?;
        if value.sqrt() <= tolerance {
            return Some((t, curve.point(t).ok()?));
        }
    }
    None
}

#[allow(clippy::too_many_arguments)]
fn cylinder_surface_arc(
    axis_point: Point3<f64>,
    axis: Vector3<f64>,
    radius: f64,
    radial0: Vector3<f64>,
    radial_y: Vector3<f64>,
    angle: f64,
    p_start: Point3<f64>,
    p_end: Point3<f64>,
    surface: &Surface,
    tol: f64,
) -> Result<(Curve3, (f64, f64)), BlendError> {
    let base_at = |phi: f64| -> Point3<f64> {
        let radial = radial0 * ocad_math::deterministic::cos(phi)
            + radial_y * ocad_math::deterministic::sin(phi);
        Point3::from(axis_point.coords + radial * radius)
    };
    let base0 = base_at(0.0);
    let (u0, v0) =
        ocad_topoalgo::surface_to_uv(surface, p_start).map_err(|_| BlendError::Missing)?;
    let s0 = (p_start - base0).dot(&axis);
    let scale = (1.0 + radius + axis_point.coords.norm()).max(1.0);
    let solve = |base: Point3<f64>,
                 seed: (f64, f64, f64)|
     -> Result<(f64, f64, f64, Point3<f64>), BlendError> {
        let mut u = seed.0;
        let mut v = seed.1;
        let mut s = seed.2;
        for _ in 0..40 {
            let point = surface.point(u, v).map_err(|_| BlendError::Missing)?;
            let (du, dv) = surface.derivatives(u, v).map_err(|_| BlendError::Missing)?;
            let line = Point3::from(base.coords + axis * s);
            let residual = point - line;
            if residual.norm() <= 1.0e-11 * scale {
                return Ok((u, v, s, line));
            }
            let matrix = nalgebra::Matrix3::from_columns(&[du, dv, -axis]);
            let inverse = matrix.try_inverse().ok_or_else(|| {
                BlendError::Degenerate("degenerate cylinder-surface section".to_string())
            })?;
            let delta = inverse * (-residual);
            u += delta[0];
            v += delta[1];
            s += delta[2];
        }
        Err(BlendError::Degenerate(
            "the blend end misses the third face".to_string(),
        ))
    };
    const SAMPLES: usize = 24;
    let base_end = base_at(angle);
    let (u1, v1) = ocad_topoalgo::surface_to_uv(surface, p_end).map_err(|_| BlendError::Missing)?;
    let s1 = (p_end - base_end).dot(&axis);
    let march_forward = || -> Result<Vec<Point3<f64>>, BlendError> {
        let mut points = Vec::with_capacity(SAMPLES + 1);
        points.push(p_start);
        let mut seed = (u0, v0, s0);
        for index in 1..SAMPLES {
            let phi = angle * index as f64 / SAMPLES as f64;
            let next = solve(base_at(phi), seed)?;
            seed = (next.0, next.1, next.2);
            points.push(next.3);
        }
        let end = solve(base_end, seed)?;
        if (end.3 - p_end).norm() > 1.0e-4 * scale {
            return Err(BlendError::Degenerate(
                "the blend end arc misses its end contact".to_string(),
            ));
        }
        points.push(p_end);
        Ok(points)
    };
    let march_backward = || -> Result<Vec<Point3<f64>>, BlendError> {
        let mut reversed = Vec::with_capacity(SAMPLES);
        reversed.push(p_end);
        let mut seed = (u1, v1, s1);
        for index in (1..SAMPLES).rev() {
            let phi = angle * index as f64 / SAMPLES as f64;
            let next = solve(base_at(phi), seed)?;
            seed = (next.0, next.1, next.2);
            reversed.push(next.3);
        }
        let start = solve(base0, seed)?;
        if (start.3 - p_start).norm() > 1.0e-4 * scale {
            return Err(BlendError::Degenerate(
                "the blend end arc misses its start contact".to_string(),
            ));
        }
        let mut points = Vec::with_capacity(SAMPLES + 1);
        points.push(p_start);
        for point in reversed.into_iter().skip(1).rev() {
            points.push(point);
        }
        points.push(p_end);
        Ok(points)
    };
    let points = match march_forward() {
        Ok(points) => points,
        Err(_) => march_backward()?,
    };
    let homogeneous: Vec<nalgebra::Vector4<f64>> = points
        .iter()
        .map(|point| nalgebra::Vector4::new(point.x, point.y, point.z, 1.0))
        .collect();
    let spline = ocad_geom::interpolate::interpolate_curve_chord(&homogeneous, (0.0, 1.0))
        .map_err(|_| BlendError::Degenerate("degenerate blend end spline".to_string()))?;
    let spline_curve = Curve3::Spline(spline);
    let start_error = (spline_curve.point(0.0).map_err(|_| BlendError::Missing)? - p_start).norm();
    let end_error = (spline_curve.point(1.0).map_err(|_| BlendError::Missing)? - p_end).norm();
    if start_error > 10.0 * tol || end_error > 10.0 * tol {
        return Err(BlendError::Degenerate(
            "the blend end spline misses its contacts".to_string(),
        ));
    }
    Ok((spline_curve, (0.0, 1.0)))
}

#[allow(clippy::too_many_arguments)]
fn extrusion_cylinder_arc(
    axis_point: Point3<f64>,
    axis: Vector3<f64>,
    radius: f64,
    radial0: Vector3<f64>,
    radial_y: Vector3<f64>,
    angle: f64,
    p_start: Point3<f64>,
    p_end: Point3<f64>,
    surface: &Surface,
    tol: f64,
) -> Result<(Curve3, (f64, f64)), BlendError> {
    let Surface::Extrusion(extrusion) = surface else {
        return Err(BlendError::Unsupported(
            "a curved blend end needs an extrusion face".to_string(),
        ));
    };
    let direction = extrusion.dir;
    let (u_lo, u_hi) = extrusion.u_domain();
    if !(u_lo.is_finite() && u_hi.is_finite() && u_hi > u_lo) {
        return Err(BlendError::Unsupported(
            "an unbounded extrusion face cannot bound a blend end".to_string(),
        ));
    }
    let axis_projected = axis - direction * axis.dot(&direction);
    let axis_projected_sq = axis_projected.norm_squared();
    if axis_projected_sq <= 1.0e-20 {
        return Err(BlendError::Degenerate(
            "the blend axis is parallel to the extrusion direction".to_string(),
        ));
    }
    let e1 = axis_projected / axis_projected_sq.sqrt();
    let e2 = direction
        .cross(&e1)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate extrusion end frame".to_string()))?;
    let project = |value: Vector3<f64>| value - direction * value.dot(&direction);
    let (u_start_seed, _) =
        ocad_topoalgo::surface_to_uv(surface, p_start).map_err(|_| BlendError::Missing)?;
    let (u_end_seed, _) =
        ocad_topoalgo::surface_to_uv(surface, p_end).map_err(|_| BlendError::Missing)?;
    let solve_root = |base: Point3<f64>, seed: f64| -> Result<(f64, Point3<f64>), BlendError> {
        let evaluate = |u: f64| -> Result<(f64, f64), BlendError> {
            let point = extrusion.basis.point(u).map_err(|_| BlendError::Missing)?;
            let derivative = extrusion
                .basis
                .derivative(u)
                .map_err(|_| BlendError::Missing)?;
            let delta = project(point - base);
            Ok((delta.dot(&e2), project(derivative).dot(&e2)))
        };
        let mut contract = (0.0, 0.0);
        let mut u = seed.clamp(u_lo, u_hi);
        let mut converged = false;
        for _ in 0..32 {
            let (value, derivative) = evaluate(u)?;
            contract = (value, derivative);
            if value.abs() <= 1.0e-11 * (1.0 + base.coords.norm()) {
                converged = true;
                break;
            }
            if derivative.abs() <= 1.0e-14 {
                break;
            }
            let step = (value / derivative).clamp(-0.5 * (u_hi - u_lo), 0.5 * (u_hi - u_lo));
            let next = (u - step).clamp(u_lo, u_hi);
            if (next - u).abs() <= 1.0e-14 * (1.0 + u.abs()) {
                u = next;
                converged = true;
                break;
            }
            u = next;
        }
        if !converged {
            let scan = |candidate: f64| -> Result<f64, BlendError> {
                let (value, _) = evaluate(candidate)?;
                Ok(value)
            };
            const SCAN_STEPS: usize = 128;
            let mut best_u = u;
            let mut best_value = contract.0.abs();
            for index in 0..=SCAN_STEPS {
                let candidate = u_lo + (u_hi - u_lo) * index as f64 / SCAN_STEPS as f64;
                let value = scan(candidate)?.abs();
                if value < best_value {
                    best_value = value;
                    best_u = candidate;
                }
            }
            u = best_u;
            if evaluate(u)?.0.abs() > 1.0e-7 * (1.0 + radius) {
                return Err(BlendError::Degenerate(
                    "the blend end misses the extrusion face".to_string(),
                ));
            }
        }
        let profile_point = extrusion.basis.point(u).map_err(|_| BlendError::Missing)?;
        let delta = project(profile_point - base);
        let s = delta.dot(&axis_projected) / axis_projected_sq;
        let contact = Point3::from(base.coords + axis * s);
        Ok((u, contact))
    };
    const SAMPLES: usize = 24;
    let mut points = Vec::with_capacity(SAMPLES + 1);
    points.push(p_start);
    let mut u_seed = u_start_seed.clamp(u_lo, u_hi);
    for index in 1..SAMPLES {
        let phi = angle * index as f64 / SAMPLES as f64;
        let radial = radial0 * ocad_math::deterministic::cos(phi)
            + radial_y * ocad_math::deterministic::sin(phi);
        let base = Point3::from(axis_point.coords + radial * radius);
        let (u, contact) = solve_root(base, u_seed)?;
        u_seed = u;
        points.push(contact);
    }
    let end_u_gap = (u_seed - u_end_seed).abs();
    if end_u_gap > 0.25 * (u_hi - u_lo) {
        return Err(BlendError::Degenerate(
            "the blend end arc lost the extrusion face branch".to_string(),
        ));
    }
    points.push(p_end);
    let homogeneous: Vec<nalgebra::Vector4<f64>> = points
        .iter()
        .map(|point| nalgebra::Vector4::new(point.x, point.y, point.z, 1.0))
        .collect();
    let spline = ocad_geom::interpolate::interpolate_curve_chord(&homogeneous, (0.0, 1.0))
        .map_err(|_| BlendError::Degenerate("degenerate blend end spline".to_string()))?;
    let start_error = (Curve3::Spline(spline.clone())
        .point(0.0)
        .map_err(|_| BlendError::Missing)?
        - p_start)
        .norm();
    let end_error = (Curve3::Spline(spline.clone())
        .point(1.0)
        .map_err(|_| BlendError::Missing)?
        - p_end)
        .norm();
    if start_error > 10.0 * tol || end_error > 10.0 * tol {
        return Err(BlendError::Degenerate(
            "the blend end spline misses its contacts".to_string(),
        ));
    }
    Ok((Curve3::Spline(spline), (0.0, 1.0)))
}

fn circle_surface_coaxial(surface: &Surface, circle: &Circle3, tol: f64) -> bool {
    let Some(axis) = circle.normal().try_normalize(1.0e-9) else {
        return false;
    };
    let center = circle.center();
    let aligned = |dir: Vector3<f64>| {
        dir.try_normalize(1.0e-9)
            .is_some_and(|unit| unit.cross(&axis).norm() <= 1.0e-6)
    };
    let through = |origin: Point3<f64>| (origin - center).cross(&axis).norm() <= 10.0 * tol;
    if let Some(plane) = surface_plane(surface) {
        let normal = plane.normal();
        return aligned(normal) && (center - plane.origin()).dot(&normal).abs() <= 10.0 * tol;
    }
    if let Some(cylinder) = surface_cylinder(surface) {
        return aligned(cylinder.axis()) && through(cylinder.origin());
    }
    match surface {
        Surface::Cone(cone) => aligned(cone.axis()) && through(cone.apex()),
        Surface::Sphere(sphere) => through(sphere.center()),
        Surface::Torus(torus) => aligned(torus.z_dir()) && through(torus.center()),
        Surface::Revolution(revolution) => aligned(revolution.dir) && through(revolution.origin),
        _ => false,
    }
}

fn surface_partials_extended(
    surface: &Surface,
    u: f64,
    v: f64,
) -> Result<ocad_brep::SurfacePartials, BlendError> {
    if let Ok(partials) = surface.point_and_derivatives(u, v) {
        return Ok(partials);
    }
    let (u0, u1, v0, v1) = surface.uv_bounds();
    let extend = |x: f64, lo: f64, hi: f64| -> (f64, f64) {
        if !(lo.is_finite() && hi.is_finite() && hi > lo) {
            return (x, x);
        }
        let margin = 0.25 * (hi - lo);
        let target = x.clamp(lo - margin, hi + margin);
        let eval = target.clamp(lo, hi);
        (target, eval)
    };
    let (target_u, eval_u) = extend(u, u0, u1);
    let (target_v, eval_v) = extend(v, v0, v1);
    let (base, du, dv) = surface
        .point_and_derivatives(eval_u, eval_v)
        .map_err(|_| BlendError::Missing)?;
    let point = Point3::from(base.coords + du * (target_u - eval_u) + dv * (target_v - eval_v));
    Ok((point, du, dv))
}

fn circle_face_normal(surface: &Surface, orient_sign: f64, uv: (f64, f64)) -> Option<Vector3<f64>> {
    let (_, du, dv) = surface_partials_extended(surface, uv.0, uv.1).ok()?;
    let normal = du.cross(&dv).try_normalize(1.0e-9)?;
    Some(if orient_sign >= 0.0 { normal } else { -normal })
}

type CircleOffsetSample = (Point3<f64>, Point3<f64>, Vector3<f64>, Vector3<f64>);

fn circle_offset_eval(
    surface: &Surface,
    orient_sign: f64,
    k: f64,
    uv: (f64, f64),
) -> Result<CircleOffsetSample, BlendError> {
    let (point, point_du, point_dv) = surface_partials_extended(surface, uv.0, uv.1)?;
    let normal = circle_face_normal(surface, orient_sign, uv)
        .ok_or_else(|| BlendError::Degenerate("degenerate blend contact normal".to_string()))?;
    let offset = Point3::from(point.coords + normal * k);
    let normal_derivative = |along_u: bool| -> Vector3<f64> {
        let step = 1.0e-5 * (1.0 + uv.0.abs().max(uv.1.abs()));
        let plus = if along_u {
            (uv.0 + step, uv.1)
        } else {
            (uv.0, uv.1 + step)
        };
        let minus = if along_u {
            (uv.0 - step, uv.1)
        } else {
            (uv.0, uv.1 - step)
        };
        match (
            circle_face_normal(surface, orient_sign, plus),
            circle_face_normal(surface, orient_sign, minus),
        ) {
            (Some(np), Some(nm)) => (np - nm) / (2.0 * step),
            (Some(np), None) => (np - normal) / step,
            (None, Some(nm)) => (normal - nm) / step,
            (None, None) => Vector3::zeros(),
        }
    };
    let du = point_du + normal_derivative(true) * k;
    let dv = point_dv + normal_derivative(false) * k;
    Ok((offset, point, du, dv))
}

#[allow(clippy::too_many_arguments)]
fn solve_circle_blend_ball(
    surfaces: &[Surface; 2],
    orient_sign: [f64; 2],
    k: f64,
    guess: [(f64, f64); 2],
    plane_point: Point3<f64>,
    plane_normal: Vector3<f64>,
    radius: f64,
    tol: f64,
) -> Result<(Point3<f64>, [Point3<f64>; 2]), BlendError> {
    let mut uv = guess;
    let scale = 1.0 + plane_point.coords.norm() + radius;
    let mut converged = false;
    for iteration in 0..60 {
        let a = circle_offset_eval(&surfaces[0], orient_sign[0], k, uv[0])?;
        let b = circle_offset_eval(&surfaces[1], orient_sign[1], k, uv[1])?;
        let residual = nalgebra::Vector4::new(
            a.0.x - b.0.x,
            a.0.y - b.0.y,
            a.0.z - b.0.z,
            (a.0 - plane_point).dot(&plane_normal),
        );
        if residual.norm() <= 1.0e-10 * scale {
            converged = true;
            break;
        }
        let matrix = nalgebra::Matrix4::new(
            a.2.x,
            a.3.x,
            -b.2.x,
            -b.3.x,
            a.2.y,
            a.3.y,
            -b.2.y,
            -b.3.y,
            a.2.z,
            a.3.z,
            -b.2.z,
            -b.3.z,
            plane_normal.dot(&a.2),
            plane_normal.dot(&a.3),
            0.0,
            0.0,
        );
        let Some(step) = matrix.lu().solve(&(-residual)) else {
            return Err(BlendError::Degenerate(
                "singular blend ball section".to_string(),
            ));
        };
        let len_a = (a.2 * step[0] + a.3 * step[1]).norm();
        let len_b = (b.2 * step[2] + b.3 * step[3]).norm();
        let len = len_a.max(len_b);
        let limit = 2.0 * radius.max(tol);
        let factor = if len > limit { limit / len } else { 1.0 };
        uv[0].0 += step[0] * factor;
        uv[0].1 += step[1] * factor;
        uv[1].0 += step[2] * factor;
        uv[1].1 += step[3] * factor;
        if iteration == 59 {
            return Err(BlendError::Degenerate(
                "the blend ball section did not converge".to_string(),
            ));
        }
    }
    if !converged {
        return Err(BlendError::Degenerate(
            "the blend ball section did not converge".to_string(),
        ));
    }
    let a = circle_offset_eval(&surfaces[0], orient_sign[0], k, uv[0])?;
    let b = circle_offset_eval(&surfaces[1], orient_sign[1], k, uv[1])?;
    let center = Point3::from((a.0.coords + b.0.coords) * 0.5);
    if (a.0 - b.0).norm() > 10.0 * tol || (a.0 - plane_point).dot(&plane_normal).abs() > 10.0 * tol
    {
        return Err(BlendError::Degenerate(
            "the blend ball section missed its section plane".to_string(),
        ));
    }
    for contact in [a.1, b.1] {
        if ((contact - center).norm() - radius).abs() > 10.0 * tol {
            return Err(BlendError::Degenerate(
                "the blend ball contact is off the ball".to_string(),
            ));
        }
    }
    Ok((center, [a.1, b.1]))
}

#[derive(Debug, Clone)]
struct CurvedSectionBall {
    center: Point3<f64>,
    uvs: [(f64, f64); 2],
    contacts: [Point3<f64>; 2],
}

#[allow(clippy::too_many_arguments)]
fn solve_section_ball(
    surfaces: &[Surface; 2],
    orient_sign: [f64; 2],
    k: f64,
    guess: [(f64, f64); 2],
    plane_point: Point3<f64>,
    plane_normal: Vector3<f64>,
    radius: f64,
    tol: f64,
) -> Result<CurvedSectionBall, BlendError> {
    let plane_normal = plane_normal
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate curl section plane".to_string()))?;
    let mut uv = guess;
    let scale = 1.0 + plane_point.coords.norm() + radius;
    let mut converged = false;
    for iteration in 0..80 {
        let a = circle_offset_eval(&surfaces[0], orient_sign[0], k, uv[0])?;
        let b = circle_offset_eval(&surfaces[1], orient_sign[1], k, uv[1])?;
        let residual = nalgebra::Vector4::new(
            a.0.x - b.0.x,
            a.0.y - b.0.y,
            a.0.z - b.0.z,
            (a.0 - plane_point).dot(&plane_normal),
        );
        if residual.norm() <= 1.0e-10 * scale {
            converged = true;
            break;
        }
        let matrix = nalgebra::Matrix4::new(
            a.2.x,
            a.3.x,
            -b.2.x,
            -b.3.x,
            a.2.y,
            a.3.y,
            -b.2.y,
            -b.3.y,
            a.2.z,
            a.3.z,
            -b.2.z,
            -b.3.z,
            plane_normal.dot(&a.2),
            plane_normal.dot(&a.3),
            0.0,
            0.0,
        );
        let Some(step) = matrix.lu().solve(&(-residual)) else {
            return Err(BlendError::Degenerate(
                "singular curved blend section".to_string(),
            ));
        };
        let len_a = (a.2 * step[0] + a.3 * step[1]).norm();
        let len_b = (b.2 * step[2] + b.3 * step[3]).norm();
        let len = len_a.max(len_b);
        let limit = 2.0 * radius.max(tol);
        let factor = if len > limit { limit / len } else { 1.0 };
        uv[0].0 += step[0] * factor;
        uv[0].1 += step[1] * factor;
        uv[1].0 += step[2] * factor;
        uv[1].1 += step[3] * factor;
        if !uv
            .iter()
            .all(|pair| pair.0.is_finite() && pair.1.is_finite())
        {
            return Err(BlendError::Degenerate(
                "curved blend section left finite parameters".to_string(),
            ));
        }
        if iteration == 79 {
            return Err(BlendError::Degenerate(
                "the curved blend section did not converge".to_string(),
            ));
        }
    }
    if !converged {
        return Err(BlendError::Degenerate(
            "the curved blend section did not converge".to_string(),
        ));
    }
    let a = circle_offset_eval(&surfaces[0], orient_sign[0], k, uv[0])?;
    let b = circle_offset_eval(&surfaces[1], orient_sign[1], k, uv[1])?;
    let center = Point3::from((a.0.coords + b.0.coords) * 0.5);
    if (a.0 - b.0).norm() > 10.0 * tol || (a.0 - plane_point).dot(&plane_normal).abs() > 10.0 * tol
    {
        return Err(BlendError::Degenerate(
            "the curved blend section missed its plane".to_string(),
        ));
    }
    for contact in [a.1, b.1] {
        if ((contact - center).norm() - radius).abs() > 10.0 * tol {
            return Err(BlendError::Degenerate(
                "the curved blend contact is off the ball".to_string(),
            ));
        }
    }
    Ok(CurvedSectionBall {
        center,
        uvs: uv,
        contacts: [a.1, b.1],
    })
}

fn curved_strip_surface(
    sections: &[CurvedSectionBall],
    params: &[f64],
    radius: f64,
    tol: f64,
) -> Result<(Surface, [Curve3; 2]), BlendError> {
    if sections.len() < 2 || sections.len() != params.len() {
        return Err(BlendError::Missing);
    }
    let mut rows: [Vec<nalgebra::Vector4<f64>>; 3] = [Vec::new(), Vec::new(), Vec::new()];
    for section in sections {
        let a = section.contacts[0] - section.center;
        let b = section.contacts[1] - section.center;
        let ra = a.norm();
        let rb = b.norm();
        if (ra - radius).abs() > 10.0 * tol || (rb - radius).abs() > 10.0 * tol {
            return Err(BlendError::Degenerate(
                "the curved strip contact is off its ball".to_string(),
            ));
        }
        let u0 = a
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate section contact".to_string()))?;
        let u1 = b
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate section contact".to_string()))?;
        let dot = u0.dot(&u1).clamp(-1.0, 1.0);
        let half = 0.5 * dot.acos();
        if !half.is_finite() || half <= 1.0e-9 || half > 85.0_f64.to_radians() {
            return Err(BlendError::Unsupported(
                "the curved strip section is too wide".to_string(),
            ));
        }
        let weight = ocad_math::deterministic::cos(half);
        let bisector = (u0 + u1)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate section bisector".to_string()))?;
        let control = Point3::from(section.center.coords + bisector * (radius / weight));
        rows[0].push(nalgebra::Vector4::new(
            section.contacts[0].x,
            section.contacts[0].y,
            section.contacts[0].z,
            1.0,
        ));
        rows[1].push(nalgebra::Vector4::new(
            control.x * weight,
            control.y * weight,
            control.z * weight,
            weight,
        ));
        rows[2].push(nalgebra::Vector4::new(
            section.contacts[1].x,
            section.contacts[1].y,
            section.contacts[1].z,
            1.0,
        ));
    }
    let mut knots = Vec::new();
    let mut degree = 0usize;
    let mut control_rows: Vec<Vec<nalgebra::Vector4<f64>>> = Vec::with_capacity(3);
    for (row_index, weighted) in rows.iter().enumerate() {
        let curve = ocad_geom::interpolate::interpolate_curve_with_params(weighted, params)
            .map_err(|_| BlendError::Degenerate("curved strip interpolation failed".to_string()))?;
        if row_index == 0 {
            knots = curve.knots().to_vec();
            degree = curve.degree();
        } else if curve.knots() != knots.as_slice() || curve.degree() != degree {
            return Err(BlendError::Degenerate(
                "curved strip rows have different knots".to_string(),
            ));
        }
        control_rows.push(
            curve
                .controls()
                .iter()
                .map(|point| {
                    if point.w <= 0.0 {
                        return Err(BlendError::Degenerate(
                            "curved strip interpolation produced a non-positive weight".to_string(),
                        ));
                    }
                    Ok(nalgebra::Vector4::new(
                        point.x / point.w,
                        point.y / point.w,
                        point.z / point.w,
                        point.w,
                    ))
                })
                .collect::<Result<Vec<_>, BlendError>>()?,
        );
    }
    let n_u = control_rows[0].len();
    if control_rows.iter().any(|row| row.len() != n_u) {
        return Err(BlendError::Degenerate(
            "curved strip rows have different control counts".to_string(),
        ));
    }
    let mut controls = Vec::with_capacity(3 * n_u);
    for row in &control_rows {
        controls.extend(row.iter().copied());
    }
    let surface = ocad_geom::BSplineSurface::try_new(
        degree,
        2,
        knots.clone(),
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        controls,
    )
    .map_err(|_| BlendError::Degenerate("curved strip surface is invalid".to_string()))?;
    let rail = |row: &Vec<nalgebra::Vector4<f64>>| -> Result<Curve3, BlendError> {
        ocad_geom::BSplineCurve::try_new(degree, knots.clone(), row.clone())
            .map(Curve3::Spline)
            .map_err(|_| BlendError::Degenerate("curved strip rail is invalid".to_string()))
    };
    Ok((
        Surface::Spline(surface),
        [rail(&control_rows[0])?, rail(&control_rows[2])?],
    ))
}

fn rail_circle_contact(
    curve: &Curve3,
    vertex_t: f64,
    other_t: f64,
    circle_center: Point3<f64>,
    circle_axis: Vector3<f64>,
    circle_radius: f64,
    tol: f64,
) -> Option<(f64, Point3<f64>)> {
    let distance_sq = |t: f64| -> Option<f64> {
        let point = curve.point(t).ok()?;
        let rel = point - circle_center;
        let axial = rel.dot(&circle_axis);
        let radial = rel - circle_axis * axial;
        let radial_gap = radial.norm() - circle_radius;
        Some(radial_gap * radial_gap + axial * axial)
    };
    const STEPS: usize = 64;
    let mut samples = Vec::with_capacity(STEPS + 1);
    for index in 0..=STEPS {
        let fraction = index as f64 / STEPS as f64;
        let t = vertex_t + (other_t - vertex_t) * fraction;
        samples.push((t, distance_sq(t)?));
    }
    let tolerance = 10.0 * tol;
    for index in 1..STEPS {
        let left = samples[index - 1];
        let middle = samples[index];
        let right = samples[index + 1];
        if middle.1 > left.1 || middle.1 > right.1 {
            continue;
        }
        let mut low = left.0;
        let mut high = right.0;
        let ratio = 0.5 * (5.0_f64.sqrt() - 1.0);
        let mut c = high - ratio * (high - low);
        let mut d = low + ratio * (high - low);
        let mut fc = distance_sq(c)?;
        let mut fd = distance_sq(d)?;
        for _ in 0..80 {
            if fc < fd {
                high = d;
                d = c;
                fd = fc;
                c = high - ratio * (high - low);
                fc = distance_sq(c)?;
            } else {
                low = c;
                c = d;
                fc = fd;
                d = low + ratio * (high - low);
                fd = distance_sq(d)?;
            }
        }
        let t = 0.5 * (low + high);
        let value = distance_sq(t)?;
        if value.sqrt() <= tolerance {
            return Some((t, curve.point(t).ok()?));
        }
    }
    None
}

fn torus_plane_end_arc(
    torus: &Torus,
    plane: &Plane,
    start: Point3<f64>,
    end: Point3<f64>,
    tol: f64,
) -> Result<(Curve3, (f64, f64)), BlendError> {
    let origin = plane.origin();
    let u_dir = plane.u_dir();
    let v_dir = plane.v_dir();
    let to_plane = |point: Point3<f64>| -> (f64, f64) {
        let delta = point - origin;
        (delta.dot(&u_dir), delta.dot(&v_dir))
    };
    let from_plane = |point: (f64, f64)| -> Point3<f64> {
        Point3::from(origin.coords + u_dir * point.0 + v_dir * point.1)
    };
    let implicit = |point: Point3<f64>| -> (f64, Vector3<f64>) {
        let rel = point - torus.center();
        let axial = rel.dot(&torus.z_dir());
        let radial = rel - torus.z_dir() * axial;
        let rho = radial.norm();
        let drho = rho - torus.major_radius();
        let value = drho * drho + axial * axial - torus.minor_radius() * torus.minor_radius();
        let gradient = if rho > 1.0e-12 {
            radial * (2.0 * drho / rho) + torus.z_dir() * (2.0 * axial)
        } else {
            torus.z_dir() * (2.0 * axial)
        };
        (value, gradient)
    };
    let mut current = to_plane(start);
    let target = to_plane(end);
    let chord = (target.0 - current.0).hypot(target.1 - current.1);
    if !chord.is_finite() || chord <= tol {
        return Err(BlendError::Degenerate(
            "degenerate blend end arc".to_string(),
        ));
    }
    let gradient_at = |point: (f64, f64)| -> Option<(f64, f64, f64)> {
        let (value, gradient) = implicit(from_plane(point));
        Some((value, gradient.dot(&u_dir), gradient.dot(&v_dir)))
    };
    let initial = gradient_at(current)
        .ok_or_else(|| BlendError::Degenerate("degenerate blend end arc".to_string()))?;
    let initial_len = initial.1.hypot(initial.2);
    if initial_len <= 1.0e-14 {
        return Err(BlendError::Degenerate(
            "degenerate blend end arc".to_string(),
        ));
    }
    let mut tangent = (-initial.2 / initial_len, initial.1 / initial_len);
    if tangent.0 * (target.0 - current.0) + tangent.1 * (target.1 - current.1) < 0.0 {
        tangent = (-tangent.0, -tangent.1);
    }
    let step = chord / 64.0;
    let mut points = vec![start];
    let mut reached = false;
    for _ in 0..512 {
        let remaining = (target.0 - current.0).hypot(target.1 - current.1);
        if remaining <= step * 0.5 {
            reached = true;
            break;
        }
        let mut next = (current.0 + tangent.0 * step, current.1 + tangent.1 * step);
        for _ in 0..16 {
            let (value, gx, gy) = gradient_at(next)
                .ok_or_else(|| BlendError::Degenerate("degenerate blend end arc".to_string()))?;
            let len2 = gx * gx + gy * gy;
            if len2 <= 1.0e-24 {
                return Err(BlendError::Degenerate(
                    "degenerate blend end arc".to_string(),
                ));
            }
            let scale = 1.0 + torus.major_radius() + torus.minor_radius();
            if value.abs() <= 1.0e-11 * scale {
                break;
            }
            next.0 -= value * gx / len2;
            next.1 -= value * gy / len2;
        }
        let (value, gx, gy) = gradient_at(next)
            .ok_or_else(|| BlendError::Degenerate("degenerate blend end arc".to_string()))?;
        let scale = 1.0 + torus.major_radius() + torus.minor_radius();
        if value.abs() > 1.0e-6 * scale {
            return Err(BlendError::Degenerate(
                "the blend end arc left the third face".to_string(),
            ));
        }
        let glen = gx.hypot(gy);
        if glen <= 1.0e-14 {
            return Err(BlendError::Degenerate(
                "degenerate blend end arc".to_string(),
            ));
        }
        let next_tangent = (-gy / glen, gx / glen);
        let dot = next_tangent.0 * tangent.0 + next_tangent.1 * tangent.1;
        tangent = if dot < 0.0 {
            (-next_tangent.0, -next_tangent.1)
        } else {
            next_tangent
        };
        current = next;
        points.push(from_plane(current));
        let remaining = (target.0 - current.0).hypot(target.1 - current.1);
        if remaining <= step * 0.5 {
            reached = true;
            break;
        }
        if (current.0 - target.0).hypot(current.1 - target.1) > chord * 4.0 {
            break;
        }
    }
    if !reached {
        let remaining = (target.0 - current.0).hypot(target.1 - current.1);
        if remaining > step * 2.0 {
            return Err(BlendError::Degenerate(
                "the blend end arc missed its contact".to_string(),
            ));
        }
    }
    points.push(end);
    let homogeneous: Vec<nalgebra::Vector4<f64>> = points
        .iter()
        .map(|point| nalgebra::Vector4::new(point.x, point.y, point.z, 1.0))
        .collect();
    let spline = ocad_geom::interpolate::interpolate_curve_chord(&homogeneous, (0.0, 1.0))
        .map_err(|_| BlendError::Degenerate("degenerate blend end spline".to_string()))?;
    let start_error = (Curve3::Spline(spline.clone())
        .point(0.0)
        .map_err(|_| BlendError::Missing)?
        - start)
        .norm();
    let end_error = (Curve3::Spline(spline.clone())
        .point(1.0)
        .map_err(|_| BlendError::Missing)?
        - end)
        .norm();
    if start_error > 10.0 * tol || end_error > 10.0 * tol {
        return Err(BlendError::Degenerate(
            "the blend end spline misses its contacts".to_string(),
        ));
    }
    Ok((Curve3::Spline(spline), (0.0, 1.0)))
}

fn trace_torus_surface_arc(
    torus: &Torus,
    surface: &Surface,
    start: Point3<f64>,
    end: Point3<f64>,
    tol: f64,
) -> Result<Vec<Point3<f64>>, BlendError> {
    let scale = (1.0 + torus.major_radius() + torus.minor_radius()).max(1.0);
    let implicit = |point: Point3<f64>| -> (f64, Vector3<f64>) {
        let rel = point - torus.center();
        let axial = rel.dot(&torus.z_dir());
        let radial = rel - torus.z_dir() * axial;
        let rho = radial.norm();
        let drho = rho - torus.major_radius();
        let value = drho * drho + axial * axial - torus.minor_radius() * torus.minor_radius();
        let gradient = if rho > 1.0e-12 {
            radial * (2.0 * drho / rho) + torus.z_dir() * (2.0 * axial)
        } else {
            torus.z_dir() * (2.0 * axial)
        };
        (value, gradient)
    };
    let eval = |uv: (f64, f64)| {
        let (point, du, dv) = surface
            .point_and_derivatives(uv.0, uv.1)
            .map_err(|_| BlendError::Missing)?;
        let (value, gradient) = implicit(point);
        Ok::<_, BlendError>((value, gradient.dot(&du), gradient.dot(&dv), point, du, dv))
    };
    let chord = (end - start).norm();
    if !chord.is_finite() || chord <= tol {
        return Err(BlendError::Degenerate(
            "degenerate blend end arc".to_string(),
        ));
    }
    let step_3d = chord / 64.0;
    let mut current =
        ocad_topoalgo::surface_to_uv(surface, start).map_err(|_| BlendError::Missing)?;
    let (_, gx, gy, mut point, mut du, mut dv) = eval(current)?;
    let glen = gx.hypot(gy);
    if glen <= 1.0e-14 {
        return Err(BlendError::Degenerate(
            "degenerate blend end arc".to_string(),
        ));
    }
    let mut tangent = (-gy / glen, gx / glen);
    let tangent3 = du * tangent.0 + dv * tangent.1;
    if tangent3.dot(&(end - start)) < 0.0 {
        tangent = (-tangent.0, -tangent.1);
    }
    let mut points = vec![start];
    let mut reached = false;
    for _ in 0..512 {
        let remaining = (point - end).norm();
        if remaining <= step_3d * 0.5 {
            reached = true;
            break;
        }
        let speed = (du * tangent.0 + dv * tangent.1).norm();
        if speed <= 1.0e-14 {
            return Err(BlendError::Degenerate(
                "degenerate blend end arc".to_string(),
            ));
        }
        let step_uv = step_3d / speed;
        let mut next = (
            current.0 + tangent.0 * step_uv,
            current.1 + tangent.1 * step_uv,
        );
        for _ in 0..16 {
            let (residual, rx, ry, _, _, _) = eval(next)?;
            let len2 = rx * rx + ry * ry;
            if len2 <= 1.0e-24 {
                return Err(BlendError::Degenerate(
                    "degenerate blend end arc".to_string(),
                ));
            }
            if residual.abs() <= 1.0e-11 * scale {
                break;
            }
            next.0 -= residual * rx / len2;
            next.1 -= residual * ry / len2;
        }
        let (residual, rx, ry, next_point, ndu, ndv) = eval(next)?;
        if residual.abs() > 1.0e-6 * scale {
            return Err(BlendError::Degenerate(
                "the blend end arc left the third face".to_string(),
            ));
        }
        let next_len = rx.hypot(ry);
        if next_len <= 1.0e-14 {
            return Err(BlendError::Degenerate(
                "degenerate blend end arc".to_string(),
            ));
        }
        let next_tangent = (-ry / next_len, rx / next_len);
        let dot = next_tangent.0 * tangent.0 + next_tangent.1 * tangent.1;
        tangent = if dot < 0.0 {
            (-next_tangent.0, -next_tangent.1)
        } else {
            next_tangent
        };
        current = next;
        point = next_point;
        du = ndu;
        dv = ndv;
        points.push(point);
        if (point - end).norm() <= step_3d * 0.5 {
            reached = true;
            break;
        }
        if (point - start).norm() > chord * 4.0 {
            break;
        }
    }
    if !reached {
        let remaining = (point - end).norm();
        if remaining > step_3d * 2.0 {
            return Err(BlendError::Degenerate(
                "the blend end arc missed its contact".to_string(),
            ));
        }
    }
    points.push(end);
    Ok(points)
}

fn torus_surface_end_arc(
    torus: &Torus,
    surface: &Surface,
    start: Point3<f64>,
    end: Point3<f64>,
    tol: f64,
) -> Result<(Curve3, (f64, f64)), BlendError> {
    let points = match trace_torus_surface_arc(torus, surface, start, end, tol) {
        Ok(points) => points,
        Err(first_error) => match trace_torus_surface_arc(torus, surface, end, start, tol) {
            Ok(mut points) => {
                points.reverse();
                points
            }
            Err(_) => return Err(first_error),
        },
    };
    let homogeneous: Vec<nalgebra::Vector4<f64>> = points
        .iter()
        .map(|point| nalgebra::Vector4::new(point.x, point.y, point.z, 1.0))
        .collect();
    let spline = ocad_geom::interpolate::interpolate_curve_chord(&homogeneous, (0.0, 1.0))
        .map_err(|_| BlendError::Degenerate("degenerate blend end spline".to_string()))?;
    let start_error = (Curve3::Spline(spline.clone())
        .point(0.0)
        .map_err(|_| BlendError::Missing)?
        - start)
        .norm();
    let end_error = (Curve3::Spline(spline.clone())
        .point(1.0)
        .map_err(|_| BlendError::Missing)?
        - end)
        .norm();
    if start_error > 10.0 * tol || end_error > 10.0 * tol {
        return Err(BlendError::Degenerate(
            "the blend end spline misses its contacts".to_string(),
        ));
    }
    Ok((Curve3::Spline(spline), (0.0, 1.0)))
}

struct CircleTorusCandidate {
    torus: Torus,
    torus_face_sense: bool,
    rail_center: [Point3<f64>; 2],
    rail_radius: [f64; 2],
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum CircleTorusContactKind {
    Trimmed,
    Extended,
}

struct CircleTorusEndpoints {
    trim_map: BTreeMap<EdgeId, TrimmedLineEdge>,
    contact_points: [[Option<Point3<f64>>; 2]; 2],
    contact_kinds: [[CircleTorusContactKind; 2]; 2],
    side_edges: [[Option<EdgeId>; 2]; 2],
    end_curves: [Option<(Curve3, (f64, f64))>; 2],
    third_faces: [Option<FaceId>; 2],
}

fn rail_circle_extension_contact(
    curve: &Curve3,
    vertex_t: f64,
    other_t: f64,
    circle_center: Point3<f64>,
    circle_axis: Vector3<f64>,
    circle_radius: f64,
    tol: f64,
) -> Option<Point3<f64>> {
    if !matches!(curve, Curve3::Line(_)) {
        return None;
    }
    let vertex_point = curve.point(vertex_t).ok()?;
    let other_point = curve.point(other_t).ok()?;
    let direction = (other_point - vertex_point).try_normalize(1.0e-9)?;
    let axial_vertex = (vertex_point - circle_center).dot(&circle_axis);
    let axial_direction = direction.dot(&circle_axis);
    if axial_direction.abs() <= 1.0e-9 {
        return None;
    }
    let parameter = -axial_vertex / axial_direction;
    if parameter >= -tol {
        return None;
    }
    let contact = vertex_point + direction * parameter;
    let rel = contact - circle_center;
    let axial = rel.dot(&circle_axis);
    if axial.abs() > 10.0 * tol {
        return None;
    }
    let radial = rel - circle_axis * axial;
    if (radial.norm() - circle_radius).abs() > 10.0 * tol {
        return None;
    }
    Some(contact)
}

fn build_circle_torus_candidate(
    circle: &Circle3,
    axis: Vector3<f64>,
    ball_center: Point3<f64>,
    contacts: [Point3<f64>; 2],
    outward0: Vector3<f64>,
    radius: f64,
    tol: f64,
) -> Option<CircleTorusCandidate> {
    let circle_center = circle.center();
    let h_ball = (ball_center - circle_center).dot(&axis);
    let radial_ball = ball_center - circle_center - axis * h_ball;
    let major = radial_ball.norm();
    if major <= 10.0 * tol {
        return None;
    }
    let torus_center = Point3::from(circle_center.coords + axis * h_ball);
    let torus = Torus::try_new(
        torus_center,
        circle.x_dir(),
        circle.y_dir(),
        axis,
        major,
        radius,
    )
    .ok()?;
    let mut rail_center = [Point3::origin(); 2];
    let mut rail_radius = [0.0; 2];
    for side in 0..2 {
        let rel = contacts[side] - circle_center;
        let axial = rel.dot(&axis);
        let radial = rel - axis * axial;
        let rho = radial.norm();
        if rho <= 10.0 * tol {
            return None;
        }
        let angle = ocad_math::deterministic::atan2(
            radial.dot(&circle.y_dir()),
            radial.dot(&circle.x_dir()),
        );
        let radial_unit = circle.x_dir() * ocad_math::deterministic::cos(angle)
            + circle.y_dir() * ocad_math::deterministic::sin(angle);
        let tube_center = Point3::from(torus_center.coords + radial_unit * major);
        if ((contacts[side] - tube_center).norm() - radius).abs() > 100.0 * tol {
            return None;
        }
        rail_center[side] = Point3::from(circle_center.coords + axis * axial);
        rail_radius[side] = rho;
    }
    let rel = contacts[0] - torus_center;
    let axial = rel.dot(&axis);
    let radial = rel - axis * axial;
    let rho = radial.norm();
    let angle =
        ocad_math::deterministic::atan2(radial.dot(&circle.y_dir()), radial.dot(&circle.x_dir()));
    let v = ocad_math::deterministic::atan2(axial, rho - major);
    let torus_normal = torus.normal(angle, v);
    let torus_face_sense = torus_normal.dot(&outward0) >= 0.0;
    Some(CircleTorusCandidate {
        torus,
        torus_face_sense,
        rail_center,
        rail_radius,
    })
}

#[allow(clippy::too_many_arguments)]
fn find_circle_torus_endpoints(
    body: &Body,
    edge: EdgeId,
    start_v: VertexId,
    end_v: VertexId,
    adjacent: &[FaceId],
    edge_faces: &BTreeMap<EdgeId, Vec<FaceId>>,
    axis: Vector3<f64>,
    rail_center: [Point3<f64>; 2],
    rail_radius: [f64; 2],
    torus: &Torus,
    tol: f64,
) -> Option<CircleTorusEndpoints> {
    let p_start = body.point(start_v).ok()?;
    let p_end = body.point(end_v).ok()?;
    let endpoints = [(start_v, p_start, 0usize), (end_v, p_end, 1usize)];
    let mut trim_map: BTreeMap<EdgeId, TrimmedLineEdge> = BTreeMap::new();
    let mut contact_points: [[Option<Point3<f64>>; 2]; 2] = [[None; 2]; 2];
    let mut contact_kinds = [[CircleTorusContactKind::Trimmed; 2]; 2];
    let mut side_edges: [[Option<EdgeId>; 2]; 2] = [[None; 2]; 2];
    let mut end_curves: [Option<(Curve3, (f64, f64))>; 2] = [None, None];
    let mut third_faces: [Option<FaceId>; 2] = [None, None];
    for &(vertex, _point, end_index) in &endpoints {
        let incident_all = body.topo().vertex_edges(vertex)?;
        let incident_edges: Vec<EdgeId> = incident_all
            .iter()
            .copied()
            .filter(|&e| {
                let closed = body.topo().edge_start(e) == body.topo().edge_end(e);
                !closed
                    && body
                        .edge(e)
                        .map(|geometry| !geometry.degenerated)
                        .unwrap_or(false)
            })
            .collect();
        if !incident_edges.contains(&edge) || incident_edges.len() != 3 {
            return None;
        }
        let mut incident_faces = BTreeSet::new();
        for &e in &incident_edges {
            if let Some(fs) = edge_faces.get(&e) {
                for &f in fs {
                    incident_faces.insert(f);
                }
            }
        }
        if incident_faces.len() != 3
            || !incident_faces.contains(&adjacent[0])
            || !incident_faces.contains(&adjacent[1])
        {
            return None;
        }
        let third = incident_faces
            .iter()
            .copied()
            .find(|&f| f != adjacent[0] && f != adjacent[1])?;
        let third_geometry = body.face(third).ok()?;
        third_faces[end_index] = Some(third);
        let vertex_point = body.point(vertex).ok()?;
        for &e in &incident_edges {
            if e == edge {
                continue;
            }
            let fs = edge_faces.get(&e)?;
            if !fs.contains(&third) {
                return None;
            }
            let face_index = if fs.contains(&adjacent[0]) {
                0usize
            } else if fs.contains(&adjacent[1]) {
                1usize
            } else {
                return None;
            };
            if fs.iter().any(|&f| f != third && f != adjacent[face_index]) {
                return None;
            }
            let edge_geometry = body.edge(e).ok()?;
            if edge_geometry.degenerated {
                return None;
            }
            let curve_start_pt = edge_geometry.curve.point(edge_geometry.range.0).ok()?;
            let curve_end_pt = edge_geometry.curve.point(edge_geometry.range.1).ok()?;
            let (old_t, other_t) = if (vertex_point - curve_start_pt).norm() <= 10.0 * tol {
                (edge_geometry.range.0, edge_geometry.range.1)
            } else if (vertex_point - curve_end_pt).norm() <= 10.0 * tol {
                (edge_geometry.range.1, edge_geometry.range.0)
            } else {
                return None;
            };
            if side_edges[end_index][face_index].is_some() {
                return None;
            }
            side_edges[end_index][face_index] = Some(e);
            if let Some((_, contact_point)) = rail_circle_contact(
                &edge_geometry.curve,
                old_t,
                other_t,
                rail_center[face_index],
                axis,
                rail_radius[face_index],
                tol,
            ) {
                let new_t = trimmed_edge_parameter(
                    &edge_geometry.curve,
                    old_t,
                    other_t,
                    contact_point,
                    tol,
                )?;
                contact_points[end_index][face_index] = Some(contact_point);
                let entry = trim_map.entry(e).or_insert(TrimmedLineEdge {
                    face_index,
                    params: [None; 2],
                });
                if entry.face_index != face_index || entry.params[end_index].is_some() {
                    return None;
                }
                entry.params[end_index] = Some(new_t);
            } else {
                let contact_point = rail_circle_extension_contact(
                    &edge_geometry.curve,
                    old_t,
                    other_t,
                    rail_center[face_index],
                    axis,
                    rail_radius[face_index],
                    tol,
                )?;
                contact_points[end_index][face_index] = Some(contact_point);
                contact_kinds[end_index][face_index] = CircleTorusContactKind::Extended;
            }
        }
        let q0 = contact_points[end_index][0]?;
        let q1 = contact_points[end_index][1]?;
        let end_result = if let Some(plane) = surface_plane(&third_geometry.surface) {
            torus_plane_end_arc(torus, &plane, q0, q1, tol)
        } else {
            torus_surface_end_arc(torus, &third_geometry.surface, q0, q1, tol)
        };
        let (curve, range) = end_result.ok()?;
        end_curves[end_index] = Some((curve, range));
    }
    Some(CircleTorusEndpoints {
        trim_map,
        contact_points,
        contact_kinds,
        side_edges,
        end_curves,
        third_faces,
    })
}

#[derive(Clone, Copy)]
enum CornerFaceSurface {
    Plane {
        normal: Vector3<f64>,
    },
    Sphere {
        center: Point3<f64>,
        radius: f64,
        sigma: f64,
    },
    Cylinder {
        origin: Point3<f64>,
        axis: Vector3<f64>,
        radius: f64,
        sigma: f64,
    },
    Cone {
        apex: Point3<f64>,
        axis: Vector3<f64>,
        semi_angle: f64,
        sigma: f64,
    },
}

impl CornerFaceSurface {
    fn from_surface(
        surface: &Surface,
        sample: Point3<f64>,
        outward: Vector3<f64>,
        tol: f64,
    ) -> Option<Self> {
        let outward = outward.try_normalize(1.0e-9)?;
        if let Some(plane) = surface_plane(surface) {
            let raw = plane.normal().try_normalize(1.0e-9)?;
            if outward.dot(&raw).abs() < 1.0 - 1.0e-6 {
                return None;
            }
            return Some(Self::Plane { normal: outward });
        }
        match surface {
            Surface::Sphere(sphere) => {
                let rel = sample - sphere.center();
                if (rel.norm() - sphere.radius()).abs() > 10.0 * tol {
                    return None;
                }
                let radial = rel.try_normalize(1.0e-9)?;
                if (outward.dot(&radial).abs() - 1.0).abs() > 1.0e-6 {
                    return None;
                }
                Some(Self::Sphere {
                    center: sphere.center(),
                    radius: sphere.radius(),
                    sigma: if outward.dot(&radial) >= 0.0 {
                        1.0
                    } else {
                        -1.0
                    },
                })
            }
            Surface::Cylinder(cylinder) => {
                let axis = cylinder.axis().try_normalize(1.0e-9)?;
                let rel = sample - cylinder.origin();
                let axial = rel.dot(&axis);
                let radial = (rel - axis * axial).try_normalize(1.0e-9)?;
                if ((rel - axis * axial).norm() - cylinder.radius()).abs() > 10.0 * tol
                    || (outward.dot(&radial).abs() - 1.0).abs() > 1.0e-6
                {
                    return None;
                }
                Some(Self::Cylinder {
                    origin: cylinder.origin(),
                    axis,
                    radius: cylinder.radius(),
                    sigma: if outward.dot(&radial) >= 0.0 {
                        1.0
                    } else {
                        -1.0
                    },
                })
            }
            Surface::Cone(cone) => {
                let axis = cone.axis().try_normalize(1.0e-9)?;
                let semi_angle = cone.semi_angle().abs();
                let rel = sample - cone.apex();
                let axial = rel.dot(&axis);
                if axial <= tol {
                    return None;
                }
                let radial_vec = rel - axis * axial;
                let radial_len = radial_vec.norm();
                let expected = axial * ocad_math::deterministic::tan(semi_angle);
                if (radial_len - expected).abs() > 10.0 * tol || radial_len <= tol {
                    return None;
                }
                let radial = radial_vec / radial_len;
                let base = radial * ocad_math::deterministic::cos(semi_angle)
                    - axis * ocad_math::deterministic::sin(semi_angle);
                if (outward.dot(&base).abs() - 1.0).abs() > 1.0e-6 {
                    return None;
                }
                Some(Self::Cone {
                    apex: cone.apex(),
                    axis,
                    semi_angle,
                    sigma: if outward.dot(&base) >= 0.0 { 1.0 } else { -1.0 },
                })
            }
            _ => None,
        }
    }

    fn outward_at(&self, point: Point3<f64>) -> Option<Vector3<f64>> {
        match *self {
            Self::Plane { normal } => Some(normal),
            Self::Sphere { center, sigma, .. } => {
                let radial = (point - center).try_normalize(1.0e-9)?;
                Some(radial * sigma)
            }
            Self::Cylinder {
                origin,
                axis,
                sigma,
                ..
            } => {
                let rel = point - origin;
                let axial = rel.dot(&axis);
                let radial = (rel - axis * axial).try_normalize(1.0e-9)?;
                Some(radial * sigma)
            }
            Self::Cone {
                apex,
                axis,
                semi_angle,
                sigma,
            } => {
                let rel = point - apex;
                let axial = rel.dot(&axis);
                let radial = (rel - axis * axial).try_normalize(1.0e-9)?;
                let base = radial * ocad_math::deterministic::cos(semi_angle)
                    - axis * ocad_math::deterministic::sin(semi_angle);
                Some(base * sigma)
            }
        }
    }

    fn contains(&self, point: Point3<f64>, corner: Point3<f64>, tol: f64) -> bool {
        match *self {
            Self::Plane { normal } => (point - corner).dot(&normal).abs() <= 10.0 * tol,
            Self::Sphere { center, radius, .. } => {
                ((point - center).norm() - radius).abs() <= 10.0 * tol
            }
            Self::Cylinder {
                origin,
                axis,
                radius,
                ..
            } => {
                let rel = point - origin;
                let axial = rel.dot(&axis);
                ((rel - axis * axial).norm() - radius).abs() <= 10.0 * tol
            }
            Self::Cone {
                apex,
                axis,
                semi_angle,
                ..
            } => {
                let rel = point - apex;
                let axial = rel.dot(&axis);
                if axial <= tol {
                    return false;
                }
                let radial = (rel - axis * axial).norm();
                let expected = axial * ocad_math::deterministic::tan(semi_angle);
                (radial - expected).abs() <= 10.0 * tol
            }
        }
    }
}

fn select_quadratic_root(
    a: f64,
    b: f64,
    c: f64,
    base: Point3<f64>,
    direction: Vector3<f64>,
    corner: Point3<f64>,
) -> Option<Point3<f64>> {
    if !a.is_finite() || !b.is_finite() || !c.is_finite() {
        return None;
    }
    let roots: Vec<f64> = if a.abs() <= 1.0e-14 {
        if b.abs() <= 1.0e-14 {
            return None;
        }
        vec![-c / b]
    } else {
        let scale = (b * b).max((4.0 * a * c).abs()).max(1.0);
        let discriminant = b * b - 4.0 * a * c;
        if discriminant < -1.0e-9 * scale {
            return None;
        }
        let root = discriminant.max(0.0).sqrt();
        if root <= 1.0e-14 * scale.sqrt() {
            vec![-b / (2.0 * a)]
        } else {
            vec![(-b - root) / (2.0 * a), (-b + root) / (2.0 * a)]
        }
    };
    roots
        .into_iter()
        .map(|parameter| Point3::from(base.coords + direction * parameter))
        .filter(|point| point.coords.iter().all(|value| value.is_finite()))
        .min_by(|left, right| {
            let left_distance = (left - corner).norm_squared();
            let right_distance = (right - corner).norm_squared();
            left_distance.total_cmp(&right_distance)
        })
}

enum CornerStrip {
    Cylinder {
        c0_line: Point3<f64>,
        d1: Vector3<f64>,
        y_cyl: Vector3<f64>,
        y_arc: Vector3<f64>,
        angle: f64,
        arc_in_surface: f64,
        face_sense: bool,
    },
    Torus {
        torus: Torus,
        face_sense: bool,
        circle: Circle3,
        axis: Vector3<f64>,
        rail_center: [Point3<f64>; 2],
        rail_radius: [f64; 2],
        expected_span: f64,
    },
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum TrihedralCornerContactKind {
    Trimmed,
    Extended,
}

struct TrihedralCornerEdge {
    edge: EdgeId,
    corner_end: usize,
    free_end: usize,
    free_vertex: VertexId,
    adjacency: [FaceId; 2],
    selected_sense: [Sense; 2],
    contacts: [[Point3<f64>; 2]; 2],
    free_kinds: [TrihedralCornerContactKind; 2],
    free_trims: Vec<(EdgeId, f64, usize)>,
    side_edges: [Option<EdgeId>; 2],
    third_face: FaceId,
    third_surface: Surface,
    third_plane: Option<(Vector3<f64>, Point3<f64>)>,
    edge_t: Vector3<f64>,
    strip: CornerStrip,
}

fn try_blend_trihedral_corner(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.len() != 3 || body.topo().len_solids() != 1 || body.topo().len_shells() != 1 {
        return Ok(None);
    }
    let BlendSpec::Fillet { radius } = spec else {
        return Ok(None);
    };
    if !radius.is_finite() || radius <= 0.0 {
        return Ok(None);
    }
    let solid = body.solid(SolidId(0)).map_err(|_| BlendError::Missing)?;
    if !solid.voids.is_empty() {
        return Ok(None);
    }
    let shell = solid.shell;
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let shell_faces = body
        .solid_faces(SolidId(0))
        .map_err(|_| BlendError::Missing)?;
    let mut edge_faces: BTreeMap<EdgeId, Vec<FaceId>> = BTreeMap::new();
    let mut face_loops: BTreeMap<FaceId, Vec<Loop>> = BTreeMap::new();
    for use_ in shell_faces {
        let loops = body
            .topo()
            .face_loops(use_.face)
            .ok_or(BlendError::Missing)?
            .to_vec();
        for loop_ in &loops {
            for edge_use in &loop_.uses {
                edge_faces.entry(edge_use.edge).or_default().push(use_.face);
            }
        }
        face_loops.insert(use_.face, loops);
    }
    for faces in edge_faces.values_mut() {
        faces.sort();
        faces.dedup();
    }

    enum PrelimKind {
        Line {
            p0: Point3<f64>,
            edge_t: Vector3<f64>,
            rails: [Vector3<f64>; 2],
            cap0: Vector3<f64>,
            convex: bool,
        },
        Circle {
            circle: Circle3,
            axis: Vector3<f64>,
            p_mid: Point3<f64>,
            edge_dir: Vector3<f64>,
            surfaces: Box<[Surface; 2]>,
            orient_sign: [f64; 2],
            guess: [(f64, f64); 2],
            tangents: [Vector3<f64>; 2],
            expected_span: f64,
        },
    }

    struct Preliminary {
        edge: EdgeId,
        start_v: VertexId,
        end_v: VertexId,
        adjacency: [FaceId; 2],
        outward: [Vector3<f64>; 2],
        sample: Point3<f64>,
        kind: PrelimKind,
    }

    let mut endpoint_counts: BTreeMap<VertexId, Vec<(EdgeId, usize)>> = BTreeMap::new();
    let mut prelim = Vec::with_capacity(3);
    for &edge in &selected {
        let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
        if geometry.degenerated {
            return Ok(None);
        }
        let start_v = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
        let end_v = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
        if start_v == end_v {
            return Ok(None);
        }
        let p_start = body.point(start_v).map_err(|_| BlendError::Missing)?;
        let p_end = body.point(end_v).map_err(|_| BlendError::Missing)?;
        let Some(adjacent) = edge_faces.get(&edge) else {
            return Ok(None);
        };
        if adjacent.len() != 2 || adjacent[0] == adjacent[1] {
            return Ok(None);
        }
        let adjacency = [adjacent[0], adjacent[1]];
        match &geometry.curve {
            Curve3::Line(_) => {
                let delta = p_end - p_start;
                let length = delta.norm();
                if !length.is_finite() || length <= tol {
                    return Ok(None);
                }
                let edge_t = delta / length;
                let mid = Point3::from(0.5 * (p_start.coords + p_end.coords));
                let info0 = developable_face_info(body, adjacency[0], edge, edge_t, mid, tol)?;
                let info1 = developable_face_info(body, adjacency[1], edge, edge_t, mid, tol)?;
                let (Some(info0), Some(info1)) = (info0, info1) else {
                    return Ok(None);
                };
                if !matches!(
                    info0.kind,
                    DevelopableLineFace::Plane { .. } | DevelopableLineFace::Cylinder { .. }
                ) || !matches!(
                    info1.kind,
                    DevelopableLineFace::Plane { .. } | DevelopableLineFace::Cylinder { .. }
                ) {
                    return Ok(None);
                }
                let c1 = info1.outward.dot(&info0.interior);
                let c2 = info0.outward.dot(&info1.interior);
                let convex = if c1 < -1.0e-6 && c2 < -1.0e-6 {
                    true
                } else if c1 > 1.0e-6 && c2 > 1.0e-6 {
                    false
                } else {
                    return Ok(None);
                };
                let outward = [info0.outward, info1.outward];
                let k = if convex { -radius } else { radius };
                let faces = [info0, info1];
                let (cap0, rails) = solve_developable_center(edge_t, &faces, k, p_start, tol)?;
                let r1_len = (rails[0] - cap0).norm();
                let r2_len = (rails[1] - cap0).norm();
                if (r1_len - radius).abs() > 10.0 * tol || (r2_len - radius).abs() > 10.0 * tol {
                    return Ok(None);
                }
                endpoint_counts.entry(start_v).or_default().push((edge, 0));
                endpoint_counts.entry(end_v).or_default().push((edge, 1));
                prelim.push(Preliminary {
                    edge,
                    start_v,
                    end_v,
                    adjacency,
                    outward,
                    sample: mid,
                    kind: PrelimKind::Line {
                        p0: p_start,
                        edge_t,
                        rails,
                        cap0,
                        convex,
                    },
                });
            }
            Curve3::Circle(circle) => {
                let range = geometry.range;
                let c_start = circle.point(range.0);
                let c_end = circle.point(range.1);
                let (t_start, t_end) = if (p_start - c_start).norm() <= 10.0 * tol
                    && (p_end - c_end).norm() <= 10.0 * tol
                {
                    (range.0, range.1)
                } else if (p_start - c_end).norm() <= 10.0 * tol
                    && (p_end - c_start).norm() <= 10.0 * tol
                {
                    (range.1, range.0)
                } else {
                    return Ok(None);
                };
                if (t_end - t_start).abs() <= tol {
                    return Ok(None);
                }
                let t_mid = 0.5 * (t_start + t_end);
                let p_mid = circle.point(t_mid);
                let tangent_mid =
                    circle
                        .derivative(t_mid)
                        .try_normalize(1.0e-9)
                        .ok_or_else(|| {
                            BlendError::Degenerate("degenerate circle tangent".to_string())
                        })?;
                let edge_dir = if t_end >= t_start {
                    tangent_mid
                } else {
                    -tangent_mid
                };
                let surfaces: [Surface; 2] = [
                    body.face(adjacency[0])
                        .map_err(|_| BlendError::Missing)?
                        .surface
                        .clone(),
                    body.face(adjacency[1])
                        .map_err(|_| BlendError::Missing)?
                        .surface
                        .clone(),
                ];
                let mut orient_sign = [1.0; 2];
                let mut outward = [Vector3::zeros(); 2];
                let mut interior = [Vector3::zeros(); 2];
                let mut guess = [(0.0, 0.0); 2];
                for side in 0..2 {
                    if !circle_surface_coaxial(&surfaces[side], circle, tol) {
                        return Ok(None);
                    }
                    let face = adjacency[side];
                    let uv = ocad_topoalgo::surface_to_uv(&surfaces[side], p_mid)
                        .map_err(|_| BlendError::Missing)?;
                    guess[side] = uv;
                    let (_, du, dv) = surfaces[side]
                        .point_and_derivatives(uv.0, uv.1)
                        .map_err(|_| BlendError::Missing)?;
                    let raw = du.cross(&dv).try_normalize(1.0e-9).ok_or_else(|| {
                        BlendError::Degenerate("degenerate adjacent face normal".to_string())
                    })?;
                    let out = body
                        .face_outward_normal(face, raw)
                        .try_normalize(1.0e-9)
                        .ok_or_else(|| {
                            BlendError::Degenerate("degenerate adjacent face normal".to_string())
                        })?;
                    orient_sign[side] = if out.dot(&raw) >= 0.0 { 1.0 } else { -1.0 };
                    outward[side] = out;
                    let loops = face_loops.get(&face).ok_or(BlendError::Missing)?;
                    let mut directed = None;
                    for loop_ in loops {
                        for edge_use in &loop_.uses {
                            if edge_use.edge == edge {
                                if directed.is_some() {
                                    return Ok(None);
                                }
                                directed = Some(if edge_use.sense.is_forward() {
                                    edge_dir
                                } else {
                                    -edge_dir
                                });
                            }
                        }
                    }
                    let Some(directed) = directed else {
                        return Ok(None);
                    };
                    interior[side] =
                        out.cross(&directed).try_normalize(1.0e-9).ok_or_else(|| {
                            BlendError::Degenerate("degenerate face interior".to_string())
                        })?;
                }
                let c1 = outward[1].dot(&interior[0]);
                let c2 = outward[0].dot(&interior[1]);
                if !(c1 < -1.0e-6 && c2 < -1.0e-6) {
                    return Ok(None);
                }
                let axis = circle
                    .normal()
                    .try_normalize(1.0e-9)
                    .ok_or_else(|| BlendError::Degenerate("degenerate circle axis".to_string()))?;
                let tangents = [
                    circle
                        .derivative(t_start)
                        .try_normalize(1.0e-9)
                        .ok_or_else(|| {
                            BlendError::Degenerate("degenerate circle tangent".to_string())
                        })?,
                    circle
                        .derivative(t_end)
                        .try_normalize(1.0e-9)
                        .ok_or_else(|| {
                            BlendError::Degenerate("degenerate circle tangent".to_string())
                        })?,
                ];
                endpoint_counts.entry(start_v).or_default().push((edge, 0));
                endpoint_counts.entry(end_v).or_default().push((edge, 1));
                prelim.push(Preliminary {
                    edge,
                    start_v,
                    end_v,
                    adjacency,
                    outward,
                    sample: p_mid,
                    kind: PrelimKind::Circle {
                        circle: circle.clone(),
                        axis,
                        p_mid,
                        edge_dir,
                        surfaces: Box::new(surfaces),
                        orient_sign,
                        guess,
                        tangents,
                        expected_span: t_end - t_start,
                    },
                });
            }
            _ => return Ok(None),
        }
    }
    let common: Vec<VertexId> = endpoint_counts
        .iter()
        .filter(|(_, entries)| entries.len() == 3)
        .map(|(&vertex, _)| vertex)
        .collect();
    if common.len() != 1 {
        return Ok(None);
    }
    let corner_vertex = common[0];
    if prelim
        .iter()
        .any(|p| p.start_v != corner_vertex && p.end_v != corner_vertex)
    {
        return Ok(None);
    }
    let incident_at_corner: BTreeSet<EdgeId> = body
        .topo()
        .vertex_edges(corner_vertex)
        .ok_or(BlendError::Missing)?
        .iter()
        .copied()
        .filter(|&e| {
            let closed = body.topo().edge_start(e) == body.topo().edge_end(e);
            !closed
                && body
                    .edge(e)
                    .map(|geometry| !geometry.degenerated)
                    .unwrap_or(false)
        })
        .collect();
    if incident_at_corner != selected {
        return Ok(None);
    }
    let mut corner_faces: Vec<FaceId> = prelim
        .iter()
        .flat_map(|p| p.adjacency.iter().copied())
        .collect();
    corner_faces.sort();
    corner_faces.dedup();
    if corner_faces.len() != 3 {
        return Ok(None);
    }
    let mut face_samples: BTreeMap<FaceId, (Point3<f64>, Vector3<f64>)> = BTreeMap::new();
    for p in &prelim {
        for side in 0..2 {
            face_samples
                .entry(p.adjacency[side])
                .or_insert((p.sample, p.outward[side]));
        }
    }
    let mut corner_surfaces = Vec::with_capacity(3);
    for &face in &corner_faces {
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let Some(&(sample, outward)) = face_samples.get(&face) else {
            return Ok(None);
        };
        let Some(surface) =
            CornerFaceSurface::from_surface(&geometry.surface, sample, outward, tol)
        else {
            return Ok(None);
        };
        corner_surfaces.push(surface);
    }
    let plane_indices: Vec<usize> = corner_surfaces
        .iter()
        .enumerate()
        .filter_map(|(index, surface)| {
            matches!(surface, CornerFaceSurface::Plane { .. }).then_some(index)
        })
        .collect();
    let corner_point = body.point(corner_vertex).map_err(|_| BlendError::Missing)?;

    struct MixedToricCorner {
        opposite_face: FaceId,
        torus: Torus,
        torus_axis: Vector3<f64>,
        top_center: Point3<f64>,
        top_contacts: [Point3<f64>; 2],
        convex_indices: [usize; 2],
        arc_centers: Vec<Point3<f64>>,
        contacts: Vec<[Point3<f64>; 2]>,
    }

    struct MixedTopArc {
        edge: EdgeId,
        start: VertexId,
        end: VertexId,
        curve: Curve3,
        range: (f64, f64),
    }

    let mixed_toric = {
        let mut has_concave = false;
        let mut all_lines = true;
        for p in &prelim {
            match &p.kind {
                PrelimKind::Line { convex, .. } => {
                    if !*convex {
                        has_concave = true;
                    }
                }
                _ => all_lines = false,
            }
        }
        if !has_concave {
            None
        } else {
            if !all_lines {
                return Ok(None);
            }
            let concave_indices: Vec<usize> = prelim
                .iter()
                .enumerate()
                .filter_map(|(index, p)| {
                    matches!(&p.kind, PrelimKind::Line { convex: false, .. }).then_some(index)
                })
                .collect();
            if concave_indices.len() != 1
                || corner_surfaces
                    .iter()
                    .any(|surface| !matches!(surface, CornerFaceSurface::Plane { .. }))
            {
                return Ok(None);
            }
            let pivot_index = concave_indices[0];
            let mut face_normals: BTreeMap<FaceId, Vector3<f64>> = BTreeMap::new();
            for (index, &face) in corner_faces.iter().enumerate() {
                let CornerFaceSurface::Plane { normal } = corner_surfaces[index] else {
                    return Ok(None);
                };
                face_normals.insert(face, normal);
            }
            let pivot_adj = prelim[pivot_index].adjacency;
            let Some(opposite_face) = corner_faces
                .iter()
                .copied()
                .find(|face| !pivot_adj.contains(face))
            else {
                return Ok(None);
            };
            let torus_axis = *face_normals
                .get(&opposite_face)
                .ok_or(BlendError::Missing)?;
            let PrelimKind::Line {
                p0,
                edge_t,
                cap0,
                convex: false,
                ..
            } = &prelim[pivot_index].kind
            else {
                return Ok(None);
            };
            let edge_t = *edge_t;
            let axis_point = Point3::from(p0.coords + cap0);
            let denom = edge_t.dot(&torus_axis);
            if denom.abs() < 1.0 - 1.0e-6 {
                return Ok(None);
            }
            let shift = (-radius - (axis_point - corner_point).dot(&torus_axis)) / denom;
            let torus_center = Point3::from(axis_point.coords + edge_t * shift);
            let major = 2.0 * radius;
            let convex_indices: Vec<usize> = (0..prelim.len())
                .filter(|&index| index != pivot_index)
                .collect();
            if convex_indices.len() != 2 {
                return Ok(None);
            }
            let mut arc_centers = vec![Point3::origin(); prelim.len()];
            let mut contacts = vec![[Point3::origin(); 2]; prelim.len()];
            let mut top_contacts = [Point3::origin(); 2];
            let mut x_dir = None;
            for (convex_position, &index) in convex_indices.iter().enumerate() {
                let p = &prelim[index];
                if !p.adjacency.contains(&opposite_face) {
                    return Ok(None);
                }
                let PrelimKind::Line {
                    p0,
                    edge_t,
                    cap0,
                    convex: true,
                    ..
                } = &p.kind
                else {
                    return Ok(None);
                };
                let strip_point = Point3::from(p0.coords + cap0);
                let along = (torus_center - strip_point).dot(edge_t);
                let foot = Point3::from(strip_point.coords + edge_t * along);
                let radial = foot - torus_center;
                if (radial.norm() - major).abs() > 100.0 * tol
                    || radial.dot(&torus_axis).abs() > 100.0 * tol
                {
                    return Ok(None);
                }
                if x_dir.is_none() {
                    x_dir = radial.try_normalize(1.0e-9);
                }
                arc_centers[index] = foot;
                let mut edge_contacts = [Point3::origin(); 2];
                for (side, &face) in p.adjacency.iter().enumerate() {
                    let normal = *face_normals.get(&face).ok_or(BlendError::Missing)?;
                    let contact = Point3::from(foot.coords + normal * radius);
                    if (contact - corner_point).dot(&normal).abs() > 100.0 * tol {
                        return Ok(None);
                    }
                    edge_contacts[side] = contact;
                    if face == opposite_face {
                        top_contacts[convex_position] = contact;
                    }
                }
                contacts[index] = edge_contacts;
            }
            let mut pivot_contacts = [Point3::origin(); 2];
            for (side, &pivot_face) in pivot_adj.iter().enumerate() {
                let normal = *face_normals.get(&pivot_face).ok_or(BlendError::Missing)?;
                let contact = Point3::from(torus_center.coords - normal * radius);
                if (contact - corner_point).dot(&normal).abs() > 100.0 * tol {
                    return Ok(None);
                }
                let shared =
                    contacts.iter().enumerate().any(|(index, pair)| {
                        index != pivot_index
                            && prelim[index].adjacency.iter().enumerate().any(
                                |(other_side, &face)| {
                                    face == pivot_face
                                        && (pair[other_side] - contact).norm() <= 100.0 * tol
                                },
                            )
                    });
                if !shared {
                    return Ok(None);
                }
                pivot_contacts[side] = contact;
            }
            contacts[pivot_index] = pivot_contacts;
            arc_centers[pivot_index] = torus_center;
            let x_dir = x_dir.ok_or(BlendError::Missing)?;
            let y_dir = torus_axis
                .cross(&x_dir)
                .try_normalize(1.0e-9)
                .ok_or_else(|| {
                    BlendError::Degenerate("degenerate corner torus frame".to_string())
                })?;
            let torus = Torus::try_new(torus_center, x_dir, y_dir, torus_axis, major, radius)
                .map_err(|_| BlendError::Degenerate("degenerate corner torus".to_string()))?;
            Some(MixedToricCorner {
                opposite_face,
                torus,
                torus_axis,
                top_center: Point3::from(torus_center.coords + torus_axis * radius),
                top_contacts,
                convex_indices: [convex_indices[0], convex_indices[1]],
                arc_centers,
                contacts,
            })
        }
    };

    let center = if let Some(mixed) = &mixed_toric {
        mixed.torus.center()
    } else if plane_indices.len() == 3 {
        let mut system = nalgebra::Matrix3::zeros();
        let mut rhs = nalgebra::Vector3::zeros();
        for (row, &index) in plane_indices.iter().enumerate() {
            let CornerFaceSurface::Plane { normal } = corner_surfaces[index] else {
                return Ok(None);
            };
            system[(row, 0)] = normal.x;
            system[(row, 1)] = normal.y;
            system[(row, 2)] = normal.z;
            rhs[row] = -radius;
        }
        let offset = system
            .try_inverse()
            .ok_or_else(|| BlendError::Degenerate("degenerate corner frame".to_string()))?
            * rhs;
        Point3::from(corner_point.coords + offset)
    } else if plane_indices.len() == 2 {
        let curved_index = (0..3)
            .find(|index| !plane_indices.contains(index))
            .ok_or(BlendError::Missing)?;
        let CornerFaceSurface::Plane { normal: normal0 } = corner_surfaces[plane_indices[0]] else {
            return Ok(None);
        };
        let CornerFaceSurface::Plane { normal: normal1 } = corner_surfaces[plane_indices[1]] else {
            return Ok(None);
        };
        let denominator = 1.0 + normal0.dot(&normal1);
        if denominator.abs() <= 1.0e-9 {
            return Ok(None);
        }
        let offset = (normal0 + normal1) * (-radius / denominator);
        let base = Point3::from(corner_point.coords + offset);
        let Some(direction) = normal0.cross(&normal1).try_normalize(1.0e-9) else {
            return Ok(None);
        };
        let candidate = match corner_surfaces[curved_index] {
            CornerFaceSurface::Plane { .. } => return Ok(None),
            CornerFaceSurface::Sphere {
                center: sphere_center,
                radius: sphere_radius,
                sigma,
            } => {
                let target = sphere_radius - sigma * radius;
                if target <= tol {
                    return Ok(None);
                }
                let rel = base - sphere_center;
                let a = direction.norm_squared();
                let b = 2.0 * rel.dot(&direction);
                let c = rel.norm_squared() - target * target;
                select_quadratic_root(a, b, c, base, direction, corner_point)
            }
            CornerFaceSurface::Cylinder {
                origin,
                axis,
                radius: cylinder_radius,
                sigma,
            } => {
                let target = cylinder_radius - sigma * radius;
                if target <= tol {
                    return Ok(None);
                }
                let rel = base - origin;
                let rel_axial = rel.dot(&axis);
                let planar = rel - axis * rel_axial;
                let direction_axial = direction.dot(&axis);
                let direction_planar = direction - axis * direction_axial;
                let a = direction_planar.norm_squared();
                let b = 2.0 * planar.dot(&direction_planar);
                let c = planar.norm_squared() - target * target;
                select_quadratic_root(a, b, c, base, direction, corner_point)
            }
            CornerFaceSurface::Cone {
                apex,
                axis,
                semi_angle,
                sigma,
            } => {
                let sin_alpha = ocad_math::deterministic::sin(semi_angle);
                if sin_alpha.abs() <= 1.0e-9 {
                    return Ok(None);
                }
                let tan_alpha = ocad_math::deterministic::tan(semi_angle);
                let offset_apex = Point3::from(apex.coords + axis * (radius * sigma / sin_alpha));
                let rel = base - offset_apex;
                let rel_axial = rel.dot(&axis);
                let planar = rel - axis * rel_axial;
                let direction_axial = direction.dot(&axis);
                let direction_planar = direction - axis * direction_axial;
                let tan_sq = tan_alpha * tan_alpha;
                let a =
                    direction_planar.norm_squared() - direction_axial * direction_axial * tan_sq;
                let b =
                    2.0 * (planar.dot(&direction_planar) - rel_axial * direction_axial * tan_sq);
                let c = planar.norm_squared() - rel_axial * rel_axial * tan_sq;
                select_quadratic_root(a, b, c, base, direction, corner_point)
                    .filter(|point| (point - offset_apex).dot(&axis) > tol)
            }
        };
        let Some(center) = candidate else {
            return Ok(None);
        };
        center
    } else {
        return Ok(None);
    };
    let mut corner_contacts: BTreeMap<FaceId, Point3<f64>> = BTreeMap::new();
    if mixed_toric.is_none() {
        for (index, &face) in corner_faces.iter().enumerate() {
            let Some(normal) = corner_surfaces[index].outward_at(center) else {
                return Ok(None);
            };
            let contact = Point3::from(center.coords + normal * radius);
            if !corner_surfaces[index].contains(contact, corner_point, tol) {
                return Ok(None);
            }
            corner_contacts.insert(face, contact);
        }
    }

    let mut collapsed_edges: BTreeSet<EdgeId> = BTreeSet::new();
    let mut edge_data: Vec<TrihedralCornerEdge> = Vec::with_capacity(3);
    for (prelim_index, p) in prelim.into_iter().enumerate() {
        let Preliminary {
            edge,
            start_v,
            end_v,
            adjacency,
            outward,
            kind,
            ..
        } = p;
        let corner_end = if start_v == corner_vertex { 0 } else { 1 };
        let free_end = 1 - corner_end;
        let free_vertex = if corner_end == 0 { end_v } else { start_v };
        let mut selected_sense = [Sense::Forward; 2];
        for side in 0..2 {
            let loops = face_loops
                .get(&adjacency[side])
                .ok_or(BlendError::Missing)?;
            let mut found = None;
            for loop_ in loops {
                for edge_use in &loop_.uses {
                    if edge_use.edge == edge {
                        if found.is_some() {
                            return Ok(None);
                        }
                        found = Some(edge_use.sense);
                    }
                }
            }
            let Some(sense) = found else {
                return Ok(None);
            };
            selected_sense[side] = sense;
        }
        let mut contacts = [[Point3::origin(); 2]; 2];
        if let Some(mixed) = &mixed_toric {
            contacts[corner_end] = mixed.contacts[prelim_index];
        } else {
            for side in 0..2 {
                contacts[corner_end][side] = *corner_contacts
                    .get(&adjacency[side])
                    .ok_or(BlendError::Missing)?;
            }
        }
        let mut line_rails: Option<(Point3<f64>, [Vector3<f64>; 2])> = None;
        let (edge_t, strip) = match kind {
            PrelimKind::Line {
                p0,
                edge_t,
                rails,
                cap0,
                convex,
            } => {
                let c0_line = Point3::from(p0.coords + cap0);
                let d1 = (rails[0] - cap0)
                    .try_normalize(1.0e-9)
                    .ok_or_else(|| BlendError::Degenerate("degenerate corner rail".to_string()))?;
                let d2 = (rails[1] - cap0)
                    .try_normalize(1.0e-9)
                    .ok_or_else(|| BlendError::Degenerate("degenerate corner rail".to_string()))?;
                let y_cyl = edge_t
                    .cross(&d1)
                    .try_normalize(1.0e-9)
                    .ok_or_else(|| BlendError::Degenerate("degenerate corner frame".to_string()))?;
                let mut y_arc = y_cyl;
                let mut sin = d2.dot(&y_arc);
                let cos = d2.dot(&d1);
                let mut angle = ocad_math::deterministic::atan2(sin, cos);
                if angle < -tol {
                    y_arc = -y_arc;
                    sin = -sin;
                    angle = ocad_math::deterministic::atan2(sin, cos);
                }
                if !angle.is_finite() || angle <= tol || angle >= std::f64::consts::PI - tol {
                    return Ok(None);
                }
                let arc_in_surface = if y_arc.dot(&y_cyl) > 0.0 { 1.0 } else { -1.0 };
                if mixed_toric.is_none() && (center - c0_line).cross(&edge_t).norm() > 100.0 * tol {
                    return Ok(None);
                }
                line_rails = Some((p0, rails));
                (
                    edge_t,
                    CornerStrip::Cylinder {
                        c0_line,
                        d1,
                        y_cyl,
                        y_arc,
                        angle,
                        arc_in_surface,
                        face_sense: convex,
                    },
                )
            }
            PrelimKind::Circle {
                circle,
                axis,
                p_mid,
                edge_dir,
                surfaces,
                orient_sign,
                guess,
                tangents,
                expected_span,
            } => {
                let Ok((ball_center, ball_contacts)) = solve_circle_blend_ball(
                    surfaces.as_ref(),
                    orient_sign,
                    -radius,
                    guess,
                    p_mid,
                    edge_dir,
                    radius,
                    tol,
                ) else {
                    return Ok(None);
                };
                let Some(candidate) = build_circle_torus_candidate(
                    &circle,
                    axis,
                    ball_center,
                    ball_contacts,
                    outward[0],
                    radius,
                    tol,
                ) else {
                    return Ok(None);
                };
                let CircleTorusCandidate {
                    torus,
                    torus_face_sense,
                    rail_center,
                    rail_radius,
                } = candidate;
                let torus_center = torus.center();
                let rel = center - torus_center;
                let axial = rel.dot(&axis);
                let radial = (rel - axis * axial).norm();
                if axial.abs() > 100.0 * tol || (radial - torus.major_radius()).abs() > 100.0 * tol
                {
                    return Ok(None);
                }
                for &contact in &contacts[corner_end] {
                    let rel = contact - torus_center;
                    let axial_q = rel.dot(&axis);
                    let radial_q = (rel - axis * axial_q).norm();
                    let drho = radial_q - torus.major_radius();
                    if (drho * drho + axial_q * axial_q - radius * radius).abs()
                        > 100.0 * tol * radius.max(1.0)
                    {
                        return Ok(None);
                    }
                }
                (
                    tangents[corner_end],
                    CornerStrip::Torus {
                        torus,
                        face_sense: torus_face_sense,
                        circle,
                        axis,
                        rail_center,
                        rail_radius,
                        expected_span,
                    },
                )
            }
        };
        let free_point = body.point(free_vertex).map_err(|_| BlendError::Missing)?;
        let incident_edges: Vec<EdgeId> = body
            .topo()
            .vertex_edges(free_vertex)
            .ok_or(BlendError::Missing)?
            .iter()
            .copied()
            .filter(|&e| {
                let closed = body.topo().edge_start(e) == body.topo().edge_end(e);
                !closed
                    && body
                        .edge(e)
                        .map(|geometry| !geometry.degenerated)
                        .unwrap_or(false)
            })
            .collect();
        if incident_edges.len() != 3 || !incident_edges.contains(&edge) {
            return Ok(None);
        }
        let mut incident_faces = BTreeSet::new();
        for &e in &incident_edges {
            if let Some(faces) = edge_faces.get(&e) {
                for &face in faces {
                    incident_faces.insert(face);
                }
            }
        }
        if incident_faces.len() != 3
            || !incident_faces.contains(&adjacency[0])
            || !incident_faces.contains(&adjacency[1])
        {
            return Ok(None);
        }
        let Some(&third) = incident_faces
            .iter()
            .find(|&&face| face != adjacency[0] && face != adjacency[1])
        else {
            return Ok(None);
        };
        let third_geometry = body.face(third).map_err(|_| BlendError::Missing)?;
        let third_surface = third_geometry.surface.clone();
        let third_plane_geom = surface_plane(&third_surface);
        let (third_normal, third_denom, third_plane) = if let Some(plane) = &third_plane_geom {
            let normal = plane
                .normal()
                .try_normalize(1.0e-9)
                .ok_or_else(|| BlendError::Degenerate("degenerate cap normal".to_string()))?;
            let denom = normal.dot(&edge_t);
            if matches!(strip, CornerStrip::Cylinder { .. }) && denom.abs() <= 1.0e-9 {
                return Ok(None);
            }
            (Some(normal), denom, Some((normal, free_point)))
        } else {
            (None, 0.0, None)
        };
        let mut side_edges = [None; 2];
        let mut free_trims = Vec::new();
        let mut free_kinds = [TrihedralCornerContactKind::Trimmed; 2];
        for &incident in &incident_edges {
            if incident == edge {
                continue;
            }
            let Some(faces) = edge_faces.get(&incident) else {
                return Ok(None);
            };
            if !faces.contains(&third) {
                return Ok(None);
            }
            let face_index = if faces.contains(&adjacency[0]) {
                0usize
            } else if faces.contains(&adjacency[1]) {
                1usize
            } else {
                return Ok(None);
            };
            if faces
                .iter()
                .any(|&face| face != third && face != adjacency[face_index])
            {
                return Ok(None);
            }
            if side_edges[face_index].is_some() {
                return Ok(None);
            }
            side_edges[face_index] = Some(incident);
            let edge_geometry = body.edge(incident).map_err(|_| BlendError::Missing)?;
            if edge_geometry.degenerated {
                return Ok(None);
            }
            let curve_start_pt = edge_geometry
                .curve
                .point(edge_geometry.range.0)
                .map_err(|_| BlendError::Missing)?;
            let curve_end_pt = edge_geometry
                .curve
                .point(edge_geometry.range.1)
                .map_err(|_| BlendError::Missing)?;
            let (old_t, other_t) = if (free_point - curve_start_pt).norm() <= 10.0 * tol {
                (edge_geometry.range.0, edge_geometry.range.1)
            } else if (free_point - curve_end_pt).norm() <= 10.0 * tol {
                (edge_geometry.range.1, edge_geometry.range.0)
            } else {
                return Ok(None);
            };
            let contact_point = match &strip {
                CornerStrip::Cylinder { .. } => {
                    let (p0, rails) = line_rails.ok_or(BlendError::Missing)?;
                    if let Some(normal) = third_normal {
                        let lambda = -rails[face_index].dot(&normal) / third_denom;
                        Point3::from(free_point.coords + rails[face_index] + edge_t * lambda)
                    } else {
                        let rail_origin = Point3::from(p0.coords + rails[face_index]);
                        let Some((_, point)) = rail_edge_contact(
                            &edge_geometry.curve,
                            old_t,
                            other_t,
                            rail_origin,
                            edge_t,
                            tol,
                        ) else {
                            return Ok(None);
                        };
                        point
                    }
                }
                CornerStrip::Torus {
                    axis,
                    rail_center,
                    rail_radius,
                    ..
                } => {
                    let Some((_, point)) = rail_circle_contact(
                        &edge_geometry.curve,
                        old_t,
                        other_t,
                        rail_center[face_index],
                        *axis,
                        rail_radius[face_index],
                        tol,
                    ) else {
                        return Ok(None);
                    };
                    point
                }
            };
            contacts[free_end][face_index] = contact_point;
            let far_endpoint = if body.topo().edge_start(incident) == Some(free_vertex) {
                body.topo().edge_end(incident)
            } else if body.topo().edge_end(incident) == Some(free_vertex) {
                body.topo().edge_start(incident)
            } else {
                None
            };
            let collapsed = far_endpoint.is_some_and(|far| {
                let far_param_point = edge_geometry.curve.point(other_t).unwrap_or(curve_end_pt);
                let far_point = body.point(far).unwrap_or(far_param_point);
                (contact_point - far_param_point).norm() <= 10.0 * tol
                    && (contact_point - far_point).norm() <= 10.0 * tol
            });
            if collapsed {
                collapsed_edges.insert(incident);
                continue;
            }
            if let Some(new_t) =
                trimmed_edge_parameter(&edge_geometry.curve, old_t, other_t, contact_point, tol)
            {
                free_trims.push((incident, new_t, face_index));
            } else if edge_contact_extends_curve(
                &edge_geometry.curve,
                old_t,
                other_t,
                contact_point,
                tol,
            ) {
                free_kinds[face_index] = TrihedralCornerContactKind::Extended;
            } else {
                return Ok(None);
            }
        }
        edge_data.push(TrihedralCornerEdge {
            edge,
            corner_end,
            free_end,
            free_vertex,
            adjacency,
            selected_sense,
            contacts,
            free_kinds,
            free_trims,
            side_edges,
            third_face: third,
            third_surface,
            third_plane,
            edge_t,
            strip,
        });
    }

    let mut builder = BodyBuilder::new();
    let mut skipped_vertices: BTreeSet<VertexId> = BTreeSet::new();
    skipped_vertices.insert(corner_vertex);
    for data in &edge_data {
        if data
            .free_kinds
            .iter()
            .all(|kind| *kind == TrihedralCornerContactKind::Trimmed)
        {
            skipped_vertices.insert(data.free_vertex);
        }
    }
    let mut vertex_map: Vec<Option<VertexId>> = vec![None; body.topo().len_vertices()];
    for (i, slot) in vertex_map.iter_mut().enumerate() {
        let vertex = VertexId(i as u32);
        if skipped_vertices.contains(&vertex) {
            continue;
        }
        let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
        let tolerance = body.vertex_tolerance(vertex).unwrap_or(t.linear);
        *slot = Some(builder.add_vertex_with_tolerance(point, tolerance));
    }
    let mut corner_vertices = Vec::new();
    if mixed_toric.is_none() {
        corner_vertices.reserve(3);
        for &face in &corner_faces {
            let point = *corner_contacts.get(&face).ok_or(BlendError::Missing)?;
            corner_vertices.push(builder.add_vertex_with_tolerance(point, t.linear));
        }
    }
    let mut mixed_contact_vertices: Vec<(Point3<f64>, VertexId)> = Vec::new();
    let mut contact_vertices = vec![[[VertexId(0); 2]; 2]; edge_data.len()];
    for (edge_index, data) in edge_data.iter().enumerate() {
        for (end_index, end_slots) in contact_vertices[edge_index].iter_mut().enumerate() {
            for (face_index, slot) in end_slots.iter_mut().enumerate() {
                if end_index == data.corner_end {
                    if mixed_toric.is_some() {
                        let point = data.contacts[end_index][face_index];
                        let mut reused = None;
                        for &(candidate, vertex) in &mixed_contact_vertices {
                            if (candidate - point).norm() <= 10.0 * tol {
                                reused = Some(vertex);
                                break;
                            }
                        }
                        *slot = match reused {
                            Some(vertex) => vertex,
                            None => {
                                let vertex = builder.add_vertex_with_tolerance(point, t.linear);
                                mixed_contact_vertices.push((point, vertex));
                                vertex
                            }
                        };
                        continue;
                    }
                    let corner_index = corner_faces
                        .iter()
                        .position(|&face| face == data.adjacency[face_index])
                        .ok_or(BlendError::Missing)?;
                    *slot = corner_vertices[corner_index];
                    continue;
                }
                let point = data.contacts[end_index][face_index];
                let mut reused = None;
                for i in 0..body.topo().len_vertices() {
                    let vertex = VertexId(i as u32);
                    if skipped_vertices.contains(&vertex) {
                        continue;
                    }
                    let Ok(candidate) = body.point(vertex) else {
                        continue;
                    };
                    if (candidate - point).norm() <= 10.0 * tol
                        && let Some(Some(mapped)) = vertex_map.get(i)
                    {
                        reused = Some(*mapped);
                        break;
                    }
                }
                *slot =
                    reused.unwrap_or_else(|| builder.add_vertex_with_tolerance(point, t.linear));
            }
        }
    }
    let mut extension_edges: Vec<[Option<EdgeId>; 2]> = vec![[None; 2]; edge_data.len()];
    for (edge_index, data) in edge_data.iter().enumerate() {
        if !data
            .free_kinds
            .contains(&TrihedralCornerContactKind::Extended)
        {
            continue;
        }
        let old_point = body
            .point(data.free_vertex)
            .map_err(|_| BlendError::Missing)?;
        let old_vertex = vertex_map[data.free_vertex.0 as usize].ok_or(BlendError::Missing)?;
        for side in 0..2 {
            if data.free_kinds[side] != TrihedralCornerContactKind::Extended {
                continue;
            }
            let contact_point = data.contacts[data.free_end][side];
            let incident = data.side_edges[side].ok_or(BlendError::Missing)?;
            let incident_geometry = body.edge(incident).map_err(|_| BlendError::Missing)?;
            let curve_start_pt = incident_geometry
                .curve
                .point(incident_geometry.range.0)
                .map_err(|_| BlendError::Missing)?;
            let curve_end_pt = incident_geometry
                .curve
                .point(incident_geometry.range.1)
                .map_err(|_| BlendError::Missing)?;
            let (start_t, other_t) = if (old_point - curve_start_pt).norm() <= 10.0 * tol {
                (incident_geometry.range.0, incident_geometry.range.1)
            } else if (old_point - curve_end_pt).norm() <= 10.0 * tol {
                (incident_geometry.range.1, incident_geometry.range.0)
            } else {
                return Ok(None);
            };
            let Some((curve, range)) = extension_edge_curve(
                &incident_geometry.curve,
                old_point,
                contact_point,
                start_t,
                other_t,
                tol,
            ) else {
                return Ok(None);
            };
            extension_edges[edge_index][side] = Some(
                builder
                    .add_edge(
                        curve,
                        range,
                        old_vertex,
                        contact_vertices[edge_index][data.free_end][side],
                        t,
                    )
                    .map_err(map_build_error)?,
            );
        }
    }
    let mut trim_entries: BTreeMap<(EdgeId, VertexId), (f64, VertexId)> = BTreeMap::new();
    for (edge_index, data) in edge_data.iter().enumerate() {
        for &(incident, parameter, face_index) in &data.free_trims {
            let vertex = contact_vertices[edge_index][data.free_end][face_index];
            if trim_entries
                .insert((incident, data.free_vertex), (parameter, vertex))
                .is_some()
            {
                return Ok(None);
            }
        }
    }
    let trimmed_edges: BTreeSet<EdgeId> = trim_entries.keys().map(|(edge, _)| *edge).collect();
    let mut edge_map: Vec<Option<EdgeId>> = vec![None; body.topo().len_edges()];
    for (i, slot) in edge_map.iter_mut().enumerate() {
        let old_edge = EdgeId(i as u32);
        if selected.contains(&old_edge) || collapsed_edges.contains(&old_edge) {
            continue;
        }
        let geometry = body.edge(old_edge).map_err(|_| BlendError::Missing)?;
        let old_start = body
            .topo()
            .edge_start(old_edge)
            .ok_or(BlendError::Missing)?;
        let old_end = body.topo().edge_end(old_edge).ok_or(BlendError::Missing)?;
        if (geometry.degenerated || old_start == old_end)
            && (skipped_vertices.contains(&old_start) || skipped_vertices.contains(&old_end))
        {
            collapsed_edges.insert(old_edge);
            continue;
        }
        if geometry.degenerated {
            let new_start = vertex_map[old_start.0 as usize].ok_or(BlendError::Missing)?;
            let _ = old_end;
            *slot = Some(
                builder
                    .add_degenerated_edge(new_start, t)
                    .map_err(map_build_error)?,
            );
            continue;
        }
        let old_start_point = body.point(old_start).map_err(|_| BlendError::Missing)?;
        let old_end_point = body.point(old_end).map_err(|_| BlendError::Missing)?;
        let curve_start_pt = geometry
            .curve
            .point(geometry.range.0)
            .map_err(|_| BlendError::Missing)?;
        let curve_end_pt = geometry
            .curve
            .point(geometry.range.1)
            .map_err(|_| BlendError::Missing)?;
        let (original_start_t, original_end_t) = if (old_start_point - curve_start_pt).norm()
            <= 10.0 * tol
            && (old_end_point - curve_end_pt).norm() <= 10.0 * tol
        {
            (geometry.range.0, geometry.range.1)
        } else if (old_start_point - curve_end_pt).norm() <= 10.0 * tol
            && (old_end_point - curve_start_pt).norm() <= 10.0 * tol
        {
            (geometry.range.1, geometry.range.0)
        } else {
            return Ok(None);
        };
        let start_trim = trim_entries.get(&(old_edge, old_start)).copied();
        let end_trim = trim_entries.get(&(old_edge, old_end)).copied();
        let new_start_t = start_trim
            .map(|(value, _)| value)
            .unwrap_or(original_start_t);
        let new_end_t = end_trim.map(|(value, _)| value).unwrap_or(original_end_t);
        let new_start = match start_trim {
            Some((_, vertex)) => vertex,
            None => vertex_map[old_start.0 as usize].ok_or(BlendError::Missing)?,
        };
        let new_end = match end_trim {
            Some((_, vertex)) => vertex,
            None => vertex_map[old_end.0 as usize].ok_or(BlendError::Missing)?,
        };
        *slot = Some(
            builder
                .add_edge_unchecked(
                    geometry.curve.clone(),
                    (new_start_t, new_end_t),
                    new_start,
                    new_end,
                    geometry.tolerance,
                )
                .map_err(map_build_error)?,
        );
    }
    let mut rail_edges = vec![[EdgeId(0); 2]; edge_data.len()];
    for (edge_index, data) in edge_data.iter().enumerate() {
        match &data.strip {
            CornerStrip::Cylinder { .. } => {
                for side in 0..2 {
                    let from = data.contacts[0][side];
                    let to = data.contacts[1][side];
                    let delta = to - from;
                    let length = delta.norm();
                    if !length.is_finite() || length <= tol {
                        return Ok(None);
                    }
                    let line = Line3::try_new(from, delta / length).map_err(|_| {
                        BlendError::Degenerate("degenerate corner rail".to_string())
                    })?;
                    rail_edges[edge_index][side] = builder
                        .add_edge(
                            Curve3::Line(line),
                            (0.0, length),
                            contact_vertices[edge_index][0][side],
                            contact_vertices[edge_index][1][side],
                            t,
                        )
                        .map_err(map_build_error)?;
                }
            }
            CornerStrip::Torus {
                circle,
                axis,
                rail_center,
                rail_radius,
                expected_span,
                ..
            } => {
                for side in 0..2 {
                    let angle_of = |point: Point3<f64>| -> Result<f64, BlendError> {
                        let rel = point - rail_center[side];
                        if rel.dot(axis).abs() > 10.0 * tol {
                            return Err(BlendError::Degenerate(
                                "the blend rail is off its plane".to_string(),
                            ));
                        }
                        let x = rel.dot(&circle.x_dir());
                        let y = rel.dot(&circle.y_dir());
                        let angle = ocad_math::deterministic::atan2(y, x);
                        let predicted = rail_center[side]
                            + (circle.x_dir() * ocad_math::deterministic::cos(angle)
                                + circle.y_dir() * ocad_math::deterministic::sin(angle))
                                * rail_radius[side];
                        if (predicted - point).norm() > 10.0 * tol {
                            return Err(BlendError::Degenerate(
                                "the blend rail is off its circle".to_string(),
                            ));
                        }
                        Ok(angle)
                    };
                    let start_angle = angle_of(data.contacts[0][side])?;
                    let end_angle = angle_of(data.contacts[1][side])?;
                    let delta = end_angle - start_angle
                        + ((*expected_span - (end_angle - start_angle)) / std::f64::consts::TAU)
                            .round()
                            * std::f64::consts::TAU;
                    if !delta.is_finite() || delta.abs() <= tol {
                        return Ok(None);
                    }
                    let rail_circle = Circle3::try_new(
                        rail_center[side],
                        circle.x_dir(),
                        circle.y_dir(),
                        rail_radius[side],
                    )
                    .map_err(|_| {
                        BlendError::Degenerate("degenerate blend rail circle".to_string())
                    })?;
                    rail_edges[edge_index][side] = builder
                        .add_edge(
                            Curve3::Circle(rail_circle),
                            (start_angle, start_angle + delta),
                            contact_vertices[edge_index][0][side],
                            contact_vertices[edge_index][1][side],
                            t,
                        )
                        .map_err(map_build_error)?;
                }
            }
        }
    }
    let mut arc_edges = vec![[EdgeId(0); 2]; edge_data.len()];
    let mut corner_curves: Vec<Option<(Curve3, (f64, f64))>> = vec![None; edge_data.len()];
    for (edge_index, data) in edge_data.iter().enumerate() {
        for end_index in 0..2 {
            let p_start = data.contacts[end_index][0];
            let p_end = data.contacts[end_index][1];
            let (curve, range) = if end_index == data.corner_end {
                let arc_center = match &mixed_toric {
                    Some(mixed) => mixed.arc_centers[edge_index],
                    None => center,
                };
                let normal = match &data.strip {
                    CornerStrip::Cylinder { .. } => data.edge_t,
                    CornerStrip::Torus { .. } => {
                        let Some(normal) = (p_start - arc_center)
                            .cross(&(p_end - arc_center))
                            .try_normalize(1.0e-9)
                        else {
                            return Ok(None);
                        };
                        normal
                    }
                };
                let (curve, range) = circle_arc_between(
                    arc_center,
                    radius,
                    normal,
                    p_start,
                    p_end,
                    corner_point,
                    tol,
                )?;
                corner_curves[edge_index] = Some((curve.clone(), range));
                (curve, range)
            } else {
                match &data.strip {
                    CornerStrip::Cylinder {
                        c0_line,
                        d1,
                        y_arc,
                        angle,
                        ..
                    } => {
                        if let Some((normal, origin)) = data.third_plane {
                            cylinder_plane_arc(
                                *c0_line,
                                data.edge_t,
                                radius,
                                normal,
                                origin,
                                p_start,
                                p_end,
                                origin,
                                tol,
                            )?
                        } else if matches!(&data.third_surface, Surface::Extrusion(_)) {
                            extrusion_cylinder_arc(
                                *c0_line,
                                data.edge_t,
                                radius,
                                *d1,
                                *y_arc,
                                *angle,
                                p_start,
                                p_end,
                                &data.third_surface,
                                tol,
                            )?
                        } else {
                            cylinder_surface_arc(
                                *c0_line,
                                data.edge_t,
                                radius,
                                *d1,
                                *y_arc,
                                *angle,
                                p_start,
                                p_end,
                                &data.third_surface,
                                tol,
                            )?
                        }
                    }
                    CornerStrip::Torus { torus, .. } => {
                        if let Some(plane) = surface_plane(&data.third_surface) {
                            torus_plane_end_arc(torus, &plane, p_start, p_end, tol)?
                        } else {
                            torus_surface_end_arc(torus, &data.third_surface, p_start, p_end, tol)?
                        }
                    }
                }
            };
            arc_edges[edge_index][end_index] = builder
                .add_edge(
                    curve,
                    range,
                    contact_vertices[edge_index][end_index][0],
                    contact_vertices[edge_index][end_index][1],
                    t,
                )
                .map_err(map_build_error)?;
        }
    }
    let mut mixed_top_arc: Option<MixedTopArc> = None;
    if let Some(mixed) = &mixed_toric {
        let mut endpoints = Vec::with_capacity(2);
        for (position, &edge_index) in mixed.convex_indices.iter().enumerate() {
            let data = &edge_data[edge_index];
            let side = data
                .adjacency
                .iter()
                .position(|&face| face == mixed.opposite_face)
                .ok_or(BlendError::Missing)?;
            let vertex = contact_vertices[edge_index][data.corner_end][side];
            endpoints.push((mixed.top_contacts[position], vertex));
        }
        let (curve, range) = circle_arc_between(
            mixed.top_center,
            mixed.torus.major_radius(),
            mixed.torus_axis,
            endpoints[0].0,
            endpoints[1].0,
            corner_point,
            tol,
        )?;
        let edge = builder
            .add_edge(curve.clone(), range, endpoints[0].1, endpoints[1].1, t)
            .map_err(map_build_error)?;
        mixed_top_arc = Some(MixedTopArc {
            edge,
            start: endpoints[0].1,
            end: endpoints[1].1,
            curve,
            range,
        });
    }
    let mut free_arc_sense: Vec<Option<Sense>> = vec![None; edge_data.len()];
    let mut face_map: Vec<Option<FaceId>> = vec![None; body.topo().len_faces()];
    for (i, slot) in face_map.iter_mut().enumerate() {
        let face = FaceId(i as u32);
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let old_loops = face_loops.get(&face).ok_or(BlendError::Missing)?;
        let mut new_loops = Vec::with_capacity(old_loops.len());
        for old_loop in old_loops {
            let n_uses = old_loop.uses.len();
            let mut mapped_slots: Vec<Option<EdgeUse>> = vec![None; n_uses];
            for (index, edge_use) in old_loop.uses.iter().enumerate() {
                if collapsed_edges.contains(&edge_use.edge) {
                    continue;
                }
                let mapped_edge = if let Some(edge_index) =
                    edge_data.iter().position(|data| data.edge == edge_use.edge)
                {
                    let data = &edge_data[edge_index];
                    let side = if face == data.adjacency[0] {
                        0usize
                    } else if face == data.adjacency[1] {
                        1usize
                    } else {
                        return Ok(None);
                    };
                    rail_edges[edge_index][side]
                } else {
                    edge_map
                        .get(edge_use.edge.0 as usize)
                        .and_then(|entry| *entry)
                        .ok_or(BlendError::Missing)?
                };
                mapped_slots[index] = Some(EdgeUse {
                    edge: mapped_edge,
                    sense: edge_use.sense,
                });
            }
            let mut insertions: Vec<(usize, EdgeId, Sense)> = Vec::new();
            for (edge_index, data) in edge_data.iter().enumerate() {
                let side = if face == data.adjacency[0] {
                    0usize
                } else if face == data.adjacency[1] {
                    1usize
                } else {
                    continue;
                };
                if data.free_kinds[side] != TrihedralCornerContactKind::Extended {
                    continue;
                }
                let extension = extension_edges[edge_index][side].ok_or(BlendError::Missing)?;
                for index in 0..n_uses {
                    let edge_use = &old_loop.uses[index];
                    if edge_use.edge != data.edge {
                        continue;
                    }
                    let edge_start = body.topo().edge_start(data.edge);
                    let edge_end = body.topo().edge_end(data.edge);
                    let (directed_start, directed_end) = if edge_use.sense.is_forward() {
                        (edge_start, edge_end)
                    } else {
                        (edge_end, edge_start)
                    };
                    if directed_end == Some(data.free_vertex) {
                        insertions.push((index, extension, Sense::Reversed));
                    } else if directed_start == Some(data.free_vertex) {
                        let at = (index + n_uses - 1) % n_uses;
                        insertions.push((at, extension, Sense::Forward));
                    } else {
                        return Ok(None);
                    }
                }
            }
            if let (Some(mixed), Some(top_arc)) = (&mixed_toric, &mixed_top_arc) {
                if face == mixed.opposite_face {
                    let mut inserted = false;
                    for index in 0..n_uses {
                        let edge_use = &old_loop.uses[index];
                        if collapsed_edges.contains(&edge_use.edge) {
                            continue;
                        }
                        let Some(edge_index) =
                            edge_data.iter().position(|data| data.edge == edge_use.edge)
                        else {
                            continue;
                        };
                        let data = &edge_data[edge_index];
                        let edge_start = body.topo().edge_start(edge_use.edge);
                        let edge_end = body.topo().edge_end(edge_use.edge);
                        let directed_end = if edge_use.sense.is_forward() {
                            edge_end
                        } else {
                            edge_start
                        };
                        if directed_end != Some(corner_vertex) {
                            continue;
                        }
                        let side = if data.adjacency[0] == face {
                            0usize
                        } else if data.adjacency[1] == face {
                            1usize
                        } else {
                            continue;
                        };
                        let from_vertex = contact_vertices[edge_index][data.corner_end][side];
                        let sense = if top_arc.start == from_vertex && top_arc.end != from_vertex {
                            Sense::Forward
                        } else if top_arc.end == from_vertex && top_arc.start != from_vertex {
                            Sense::Reversed
                        } else {
                            return Ok(None);
                        };
                        if inserted {
                            return Ok(None);
                        }
                        inserted = true;
                        insertions.push((index, top_arc.edge, sense));
                    }
                    if !inserted {
                        return Ok(None);
                    }
                }
            }
            for (edge_index, data) in edge_data.iter().enumerate() {
                if data.third_face != face {
                    continue;
                }
                let v = data.free_vertex;
                for index in 0..n_uses {
                    let edge_use = &old_loop.uses[index];
                    if collapsed_edges.contains(&edge_use.edge) {
                        continue;
                    }
                    let edge_end = body.topo().edge_end(edge_use.edge);
                    let edge_start = body.topo().edge_start(edge_use.edge);
                    let directed_end = if edge_use.sense.is_forward() {
                        edge_end
                    } else {
                        edge_start
                    };
                    if directed_end != Some(v) {
                        continue;
                    }
                    let mut next_use = None;
                    for step in 1..=n_uses {
                        let candidate = &old_loop.uses[(index + step) % n_uses];
                        if collapsed_edges.contains(&candidate.edge) {
                            continue;
                        }
                        let candidate_start = body.topo().edge_start(candidate.edge);
                        let candidate_end = body.topo().edge_end(candidate.edge);
                        let directed_start = if candidate.sense.is_forward() {
                            candidate_start
                        } else {
                            candidate_end
                        };
                        if directed_start == Some(v) {
                            next_use = Some(candidate);
                            break;
                        }
                    }
                    let Some(next_use) = next_use else {
                        continue;
                    };
                    let side_prev = if data.side_edges[0] == Some(edge_use.edge) {
                        0usize
                    } else if data.side_edges[1] == Some(edge_use.edge) {
                        1usize
                    } else {
                        continue;
                    };
                    let side_next = if data.side_edges[0] == Some(next_use.edge) {
                        0usize
                    } else if data.side_edges[1] == Some(next_use.edge) {
                        1usize
                    } else {
                        continue;
                    };
                    if side_prev == side_next {
                        return Ok(None);
                    }
                    let sense = if side_prev == 0 {
                        Sense::Forward
                    } else {
                        Sense::Reversed
                    };
                    if data.free_kinds[side_prev] == TrihedralCornerContactKind::Extended {
                        let extension =
                            extension_edges[edge_index][side_prev].ok_or(BlendError::Missing)?;
                        insertions.push((index, extension, Sense::Forward));
                    }
                    free_arc_sense[edge_index] = Some(sense);
                    insertions.push((index, arc_edges[edge_index][data.free_end], sense));
                    if data.free_kinds[side_next] == TrihedralCornerContactKind::Extended {
                        let extension =
                            extension_edges[edge_index][side_next].ok_or(BlendError::Missing)?;
                        insertions.push((index, extension, Sense::Reversed));
                    }
                }
            }
            let mut uses = Vec::with_capacity(n_uses + insertions.len());
            for (index, slot) in mapped_slots.iter_mut().enumerate() {
                if let Some(edge_use) = slot.take() {
                    uses.push(edge_use);
                }
                for &(at, arc_edge, sense) in &insertions {
                    if at == index {
                        uses.push(EdgeUse {
                            edge: arc_edge,
                            sense,
                        });
                    }
                }
            }
            new_loops.push(Loop { uses });
        }
        let new_face = builder
            .add_face(geometry.surface.clone(), geometry.sense, new_loops, t)
            .map_err(map_build_error)?;
        if let Some(window) = geometry.window {
            builder
                .set_face_window(new_face, Some(window))
                .map_err(map_build_error)?;
        }
        if !geometry.outer.is_empty() && geometry.outer.len() == old_loops.len() {
            let _ = builder.set_face_outer(new_face, geometry.outer.clone());
        }
        for pcurve in &geometry.pcurves {
            let old_edge = pcurve.edge;
            if selected.contains(&old_edge)
                || collapsed_edges.contains(&old_edge)
                || trimmed_edges.contains(&old_edge)
            {
                continue;
            }
            let Some(mapped) = edge_map.get(old_edge.0 as usize).copied().flatten() else {
                continue;
            };
            builder
                .add_face_pcurve_with_sense(
                    new_face,
                    mapped,
                    pcurve.curve.clone(),
                    pcurve.range,
                    pcurve.sense,
                )
                .map_err(map_build_error)?;
        }
        *slot = Some(new_face);
    }
    let mut corner_arc_sense: Vec<Option<Sense>> = vec![None; edge_data.len()];
    let corner_face = if let Some(mixed) = &mixed_toric {
        let top_arc = mixed_top_arc.as_ref().ok_or(BlendError::Missing)?;
        let mut remaining: Vec<(EdgeId, VertexId, VertexId)> = edge_data
            .iter()
            .enumerate()
            .map(|(edge_index, data)| {
                (
                    arc_edges[edge_index][data.corner_end],
                    contact_vertices[edge_index][data.corner_end][0],
                    contact_vertices[edge_index][data.corner_end][1],
                )
            })
            .collect();
        remaining.push((top_arc.edge, top_arc.start, top_arc.end));
        let first = remaining.remove(0);
        let mut cycle = vec![(first.0, first.1, first.2, Sense::Forward)];
        let first_start = first.1;
        let mut current_end = first.2;
        while !remaining.is_empty() {
            let Some(position) = remaining
                .iter()
                .position(|item| item.1 == current_end || item.2 == current_end)
            else {
                return Ok(None);
            };
            let mut item = remaining.remove(position);
            let sense = if item.1 == current_end {
                Sense::Forward
            } else {
                std::mem::swap(&mut item.1, &mut item.2);
                Sense::Reversed
            };
            current_end = item.2;
            cycle.push((item.0, item.1, item.2, sense));
        }
        if current_end != first_start {
            return Ok(None);
        }
        let mut loop_uses: Vec<EdgeUse> = cycle
            .iter()
            .map(|&(edge, _, _, sense)| EdgeUse { edge, sense })
            .collect();
        let mut sample_points = Vec::new();
        for edge_use in &loop_uses {
            let (curve, range) = if edge_use.edge == top_arc.edge {
                (&top_arc.curve, &top_arc.range)
            } else {
                let edge_index = edge_data
                    .iter()
                    .enumerate()
                    .find_map(|(index, data)| {
                        (arc_edges[index][data.corner_end] == edge_use.edge).then_some(index)
                    })
                    .ok_or(BlendError::Missing)?;
                let (curve, range) = corner_curves[edge_index]
                    .as_ref()
                    .ok_or(BlendError::Missing)?;
                (curve, range)
            };
            let (t0, t1) = if edge_use.sense.is_forward() {
                *range
            } else {
                (range.1, range.0)
            };
            const SAMPLES: usize = 8;
            for k in 0..=SAMPLES {
                let parameter = t0 + (t1 - t0) * k as f64 / SAMPLES as f64;
                sample_points.push(curve.point(parameter).map_err(|_| BlendError::Missing)?);
            }
        }
        if sample_points.len() < 3 {
            return Ok(None);
        }
        let base = sample_points[0];
        let mut area = Vector3::zeros();
        let mut centroid = Vector3::zeros();
        for i in 0..sample_points.len() {
            let a = sample_points[i] - base;
            let b = sample_points[(i + 1) % sample_points.len()] - base;
            area += a.cross(&b);
            centroid += sample_points[i].coords;
        }
        centroid /= sample_points.len() as f64;
        let centroid_point = Point3::from(centroid);
        let rel = centroid_point - mixed.torus.center();
        let axial = rel.dot(&mixed.torus_axis);
        let radial = rel - mixed.torus_axis * axial;
        let rho = radial.norm();
        if rho <= tol {
            return Ok(None);
        }
        let tube_center =
            Point3::from(mixed.torus.center().coords + radial * (mixed.torus.major_radius() / rho));
        let desired = (centroid_point - tube_center)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate corner torus loop".to_string()))?;
        if area.dot(&desired) < 0.0 {
            loop_uses.reverse();
            for edge_use in &mut loop_uses {
                edge_use.sense = edge_use.sense.flipped();
            }
        }
        for edge_use in &loop_uses {
            if let Some(edge_index) = edge_data.iter().enumerate().find_map(|(index, data)| {
                (arc_edges[index][data.corner_end] == edge_use.edge).then_some(index)
            }) {
                corner_arc_sense[edge_index] = Some(edge_use.sense);
            }
        }
        builder
            .add_face(
                Surface::Torus(mixed.torus.clone()),
                true,
                vec![Loop { uses: loop_uses }],
                t,
            )
            .map_err(map_build_error)?
    } else {
        let corner_q: Vec<Point3<f64>> = corner_faces
            .iter()
            .map(|face| {
                corner_contacts
                    .get(face)
                    .copied()
                    .ok_or(BlendError::Missing)
            })
            .collect::<Result<_, _>>()?;
        let x = (corner_q[0] - center)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate corner sphere frame".to_string()))?;
        let v = corner_q[1] - center;
        let y_raw = v - x * v.dot(&x);
        let y = y_raw
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate corner sphere frame".to_string()))?;
        let z = x.cross(&y);
        let sphere = Sphere::try_new(center, x, y, z, radius)
            .map_err(|_| BlendError::Degenerate("degenerate corner sphere".to_string()))?;
        let mut remaining: Vec<(EdgeId, usize, usize, Sense)> = Vec::new();
        for (edge_index, data) in edge_data.iter().enumerate() {
            let fa = corner_faces
                .iter()
                .position(|&face| face == data.adjacency[0])
                .ok_or(BlendError::Missing)?;
            let fb = corner_faces
                .iter()
                .position(|&face| face == data.adjacency[1])
                .ok_or(BlendError::Missing)?;
            remaining.push((
                arc_edges[edge_index][data.corner_end],
                fa,
                fb,
                Sense::Forward,
            ));
        }
        let first = remaining.remove(0);
        let mut cycle = vec![first];
        let first_start = first.1;
        let mut current_end = first.2;
        while !remaining.is_empty() {
            let Some(position) = remaining
                .iter()
                .position(|item| item.1 == current_end || item.2 == current_end)
            else {
                return Ok(None);
            };
            let mut item = remaining.remove(position);
            if item.2 == current_end {
                std::mem::swap(&mut item.1, &mut item.2);
                item.3 = item.3.flipped();
            }
            current_end = item.2;
            cycle.push(item);
        }
        if current_end != first_start {
            return Ok(None);
        }
        let mut loop_uses: Vec<EdgeUse> = cycle
            .iter()
            .map(|&(edge, _, _, sense)| EdgeUse { edge, sense })
            .collect();
        let mut sample_points = Vec::new();
        for edge_use in &loop_uses {
            let edge_index = edge_data
                .iter()
                .enumerate()
                .find_map(|(index, data)| {
                    (arc_edges[index][data.corner_end] == edge_use.edge).then_some(index)
                })
                .ok_or(BlendError::Missing)?;
            let (curve, range) = corner_curves[edge_index]
                .as_ref()
                .ok_or(BlendError::Missing)?;
            let (t0, t1) = if edge_use.sense.is_forward() {
                *range
            } else {
                (range.1, range.0)
            };
            const SAMPLES: usize = 8;
            for k in 0..=SAMPLES {
                let parameter = t0 + (t1 - t0) * k as f64 / SAMPLES as f64;
                sample_points.push(curve.point(parameter).map_err(|_| BlendError::Missing)?);
            }
        }
        if sample_points.len() < 3 {
            return Ok(None);
        }
        let base = sample_points[0];
        let mut area = Vector3::zeros();
        let mut centroid = Vector3::zeros();
        for i in 0..sample_points.len() {
            let a = sample_points[i] - base;
            let b = sample_points[(i + 1) % sample_points.len()] - base;
            area += a.cross(&b);
            centroid += sample_points[i].coords;
        }
        centroid /= sample_points.len() as f64;
        let desired = (centroid - center.coords)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate corner sphere loop".to_string()))?;
        if area.dot(&desired) < 0.0 {
            loop_uses.reverse();
            for edge_use in &mut loop_uses {
                edge_use.sense = edge_use.sense.flipped();
            }
        }
        for edge_use in &loop_uses {
            let Some(edge_index) = edge_data.iter().enumerate().find_map(|(index, data)| {
                (arc_edges[index][data.corner_end] == edge_use.edge).then_some(index)
            }) else {
                return Ok(None);
            };
            corner_arc_sense[edge_index] = Some(edge_use.sense);
        }
        if corner_arc_sense.iter().any(Option::is_none) {
            return Ok(None);
        }
        builder
            .add_face(
                Surface::Sphere(sphere),
                true,
                vec![Loop { uses: loop_uses }],
                t,
            )
            .map_err(map_build_error)?
    };
    let make_use = |edge: EdgeId, forward: bool| EdgeUse {
        edge,
        sense: if forward {
            Sense::Forward
        } else {
            Sense::Reversed
        },
    };
    let mut blend_faces = Vec::new();
    for (edge_index, data) in edge_data.iter().enumerate() {
        match &data.strip {
            CornerStrip::Cylinder {
                c0_line,
                d1,
                y_cyl,
                arc_in_surface,
                face_sense,
                ..
            } => {
                let cylinder = Cylinder::try_new(*c0_line, data.edge_t, *d1, *y_cyl, radius)
                    .map_err(|_| {
                        BlendError::Degenerate("degenerate corner cylinder".to_string())
                    })?;
                let mut uses = vec![
                    make_use(rail_edges[edge_index][0], true),
                    make_use(arc_edges[edge_index][1], true),
                    make_use(rail_edges[edge_index][1], false),
                    make_use(arc_edges[edge_index][0], false),
                ];
                let desired_positive = *face_sense;
                let current_positive = *arc_in_surface < 0.0;
                if desired_positive != current_positive {
                    uses.reverse();
                    for edge_use in &mut uses {
                        edge_use.sense = edge_use.sense.flipped();
                    }
                }
                let blend_face = builder
                    .add_face(
                        Surface::Cylinder(cylinder),
                        *face_sense,
                        vec![Loop { uses }],
                        t,
                    )
                    .map_err(map_build_error)?;
                blend_faces.push(blend_face);
            }
            CornerStrip::Torus {
                torus, face_sense, ..
            } => {
                let free_sense = free_arc_sense[edge_index].ok_or(BlendError::Missing)?;
                let corner_sense = corner_arc_sense[edge_index].ok_or(BlendError::Missing)?;
                let edges_info: [(EdgeId, VertexId, VertexId, Sense); 4] = [
                    (
                        rail_edges[edge_index][0],
                        contact_vertices[edge_index][0][0],
                        contact_vertices[edge_index][1][0],
                        data.selected_sense[0].flipped(),
                    ),
                    (
                        rail_edges[edge_index][1],
                        contact_vertices[edge_index][0][1],
                        contact_vertices[edge_index][1][1],
                        data.selected_sense[1].flipped(),
                    ),
                    (
                        arc_edges[edge_index][data.corner_end],
                        contact_vertices[edge_index][data.corner_end][0],
                        contact_vertices[edge_index][data.corner_end][1],
                        corner_sense.flipped(),
                    ),
                    (
                        arc_edges[edge_index][data.free_end],
                        contact_vertices[edge_index][data.free_end][0],
                        contact_vertices[edge_index][data.free_end][1],
                        free_sense.flipped(),
                    ),
                ];
                let directed = |edge: EdgeId,
                                a: VertexId,
                                b: VertexId,
                                sense: Sense|
                 -> (EdgeId, VertexId, VertexId, Sense) {
                    if sense.is_forward() {
                        (edge, a, b, sense)
                    } else {
                        (edge, b, a, sense)
                    }
                };
                let mut remaining_edges: Vec<(EdgeId, VertexId, VertexId, Sense)> = edges_info
                    .iter()
                    .map(|&(edge, a, b, sense)| directed(edge, a, b, sense))
                    .collect();
                let first = remaining_edges.remove(0);
                let mut cycle = vec![first];
                let first_start = first.1;
                let mut current_end = first.2;
                while !remaining_edges.is_empty() {
                    let Some(position) = remaining_edges
                        .iter()
                        .position(|item| item.1 == current_end)
                    else {
                        return Ok(None);
                    };
                    let item = remaining_edges.remove(position);
                    current_end = item.2;
                    cycle.push(item);
                }
                if current_end != first_start {
                    return Ok(None);
                }
                let uses = cycle
                    .into_iter()
                    .map(|(edge, _, _, sense)| EdgeUse { edge, sense })
                    .collect();
                let blend_face = builder
                    .add_face(
                        Surface::Torus(torus.clone()),
                        *face_sense,
                        vec![Loop { uses }],
                        t,
                    )
                    .map_err(map_build_error)?;
                blend_faces.push(blend_face);
            }
        }
    }
    let shell_uses = body.topo().shell_faces(shell).ok_or(BlendError::Missing)?;
    let mut mapped_shell = Vec::with_capacity(shell_uses.len() + blend_faces.len() + 1);
    for face_use in shell_uses {
        let mapped = face_map[face_use.face.0 as usize].ok_or(BlendError::Missing)?;
        mapped_shell.push(FaceUse {
            face: mapped,
            sense: face_use.sense,
        });
    }
    for face in blend_faces {
        mapped_shell.push(FaceUse {
            face,
            sense: Sense::Forward,
        });
    }
    mapped_shell.push(FaceUse {
        face: corner_face,
        sense: Sense::Forward,
    });
    let new_shell = builder
        .add_shell(mapped_shell, t)
        .map_err(map_build_error)?;
    builder.add_solid(new_shell).map_err(map_build_error)?;
    let result = builder.build();
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

fn try_blend_open_circle_torus(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.len() != 1 || body.topo().len_solids() != 1 || body.topo().len_shells() != 1 {
        return Ok(None);
    }
    let BlendSpec::Fillet { radius } = spec else {
        return Ok(None);
    };
    if !radius.is_finite() || radius <= 0.0 {
        return Ok(None);
    }
    let Some(&edge) = selected.iter().next() else {
        return Ok(None);
    };
    let solid = body.solid(SolidId(0)).map_err(|_| BlendError::Missing)?;
    if !solid.voids.is_empty() {
        return Ok(None);
    }
    let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
    if geometry.degenerated {
        return Ok(None);
    }
    let Curve3::Circle(circle) = &geometry.curve else {
        return Ok(None);
    };
    let start_v = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
    let end_v = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
    if start_v == end_v {
        return Ok(None);
    }
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let p_start = body.point(start_v).map_err(|_| BlendError::Missing)?;
    let p_end = body.point(end_v).map_err(|_| BlendError::Missing)?;
    let range = geometry.range;
    let c_start = circle.point(range.0);
    let c_end = circle.point(range.1);
    let (t_start, t_end) =
        if (p_start - c_start).norm() <= 10.0 * tol && (p_end - c_end).norm() <= 10.0 * tol {
            (range.0, range.1)
        } else if (p_start - c_end).norm() <= 10.0 * tol && (p_end - c_start).norm() <= 10.0 * tol {
            (range.1, range.0)
        } else {
            return Ok(None);
        };
    if (t_end - t_start).abs() <= tol {
        return Ok(None);
    }
    let t_mid = 0.5 * (t_start + t_end);
    let p_mid = circle.point(t_mid);
    let tangent_mid = circle
        .derivative(t_mid)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate circle tangent".to_string()))?;
    let edge_dir = if t_end >= t_start {
        tangent_mid
    } else {
        -tangent_mid
    };
    let shell_faces = body
        .solid_faces(SolidId(0))
        .map_err(|_| BlendError::Missing)?;
    let mut edge_faces: BTreeMap<EdgeId, Vec<FaceId>> = BTreeMap::new();
    let mut face_loops: BTreeMap<FaceId, Vec<Loop>> = BTreeMap::new();
    for use_ in shell_faces {
        let loops = body
            .topo()
            .face_loops(use_.face)
            .ok_or(BlendError::Missing)?
            .to_vec();
        for loop_ in &loops {
            for edge_use in &loop_.uses {
                edge_faces.entry(edge_use.edge).or_default().push(use_.face);
            }
        }
        face_loops.insert(use_.face, loops);
    }
    let adjacent = edge_faces.get(&edge).cloned().unwrap_or_default();
    if adjacent.len() != 2 || adjacent[0] == adjacent[1] {
        return Ok(None);
    }
    let surfaces: [Surface; 2] = [
        body.face(adjacent[0])
            .map_err(|_| BlendError::Missing)?
            .surface
            .clone(),
        body.face(adjacent[1])
            .map_err(|_| BlendError::Missing)?
            .surface
            .clone(),
    ];
    let mut orient_sign = [1.0; 2];
    let mut outward = [Vector3::zeros(); 2];
    let mut interior = [Vector3::zeros(); 2];
    let mut guess = [(0.0, 0.0); 2];
    let mut adjacent_selected_sense = [Sense::Forward; 2];
    for side in 0..2 {
        if !circle_surface_coaxial(&surfaces[side], circle, tol) {
            return Ok(None);
        }
        let face = adjacent[side];
        let uv = ocad_topoalgo::surface_to_uv(&surfaces[side], p_mid)
            .map_err(|_| BlendError::Missing)?;
        guess[side] = uv;
        let (_, du, dv) = surfaces[side]
            .point_and_derivatives(uv.0, uv.1)
            .map_err(|_| BlendError::Missing)?;
        let raw = du
            .cross(&dv)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate adjacent face normal".to_string()))?;
        let out = body
            .face_outward_normal(face, raw)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate adjacent face normal".to_string()))?;
        orient_sign[side] = if out.dot(&raw) >= 0.0 { 1.0 } else { -1.0 };
        outward[side] = out;
        let loops = face_loops.get(&face).ok_or(BlendError::Missing)?;
        let mut directed = None;
        for loop_ in loops {
            for edge_use in &loop_.uses {
                if edge_use.edge == edge {
                    if directed.is_some() {
                        return Ok(None);
                    }
                    directed = Some(if edge_use.sense.is_forward() {
                        edge_dir
                    } else {
                        -edge_dir
                    });
                    adjacent_selected_sense[side] = edge_use.sense;
                }
            }
        }
        let Some(directed) = directed else {
            return Ok(None);
        };
        interior[side] = out
            .cross(&directed)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate face interior".to_string()))?;
    }
    let c1 = outward[1].dot(&interior[0]);
    let c2 = outward[0].dot(&interior[1]);
    let preferred_convex = if c1 < -1.0e-6 && c2 < -1.0e-6 {
        Some(true)
    } else if c1 > 1.0e-6 && c2 > 1.0e-6 {
        Some(false)
    } else {
        None
    };
    let preferred_k = if preferred_convex == Some(false) {
        radius
    } else {
        -radius
    };
    let axis = circle
        .normal()
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate circle axis".to_string()))?;
    let mut chosen = None;
    for k in [preferred_k, -preferred_k] {
        let Ok((ball_center, contacts)) = solve_circle_blend_ball(
            &surfaces,
            orient_sign,
            k,
            guess,
            p_mid,
            edge_dir,
            radius,
            tol,
        ) else {
            continue;
        };
        let Some(candidate) = build_circle_torus_candidate(
            circle,
            axis,
            ball_center,
            contacts,
            outward[0],
            radius,
            tol,
        ) else {
            continue;
        };
        let Some(endpoints) = find_circle_torus_endpoints(
            body,
            edge,
            start_v,
            end_v,
            &adjacent,
            &edge_faces,
            axis,
            candidate.rail_center,
            candidate.rail_radius,
            &candidate.torus,
            tol,
        ) else {
            continue;
        };
        chosen = Some((candidate, endpoints));
        break;
    }
    let Some((candidate, endpoints)) = chosen else {
        return Ok(None);
    };
    let CircleTorusCandidate {
        torus,
        torus_face_sense,
        rail_center,
        rail_radius,
    } = candidate;
    let CircleTorusEndpoints {
        trim_map,
        contact_points,
        contact_kinds,
        side_edges,
        end_curves,
        third_faces,
    } = endpoints;
    let mut collapsed_edges: BTreeSet<EdgeId> = BTreeSet::new();
    let mut builder = BodyBuilder::new();
    let mut vertex_map: Vec<Option<VertexId>> = vec![None; body.topo().len_vertices()];
    for (i, slot) in vertex_map.iter_mut().enumerate() {
        let vertex = VertexId(i as u32);
        let keeps_endpoint = if vertex == start_v {
            contact_kinds[0][0] == CircleTorusContactKind::Extended
                || contact_kinds[0][1] == CircleTorusContactKind::Extended
        } else if vertex == end_v {
            contact_kinds[1][0] == CircleTorusContactKind::Extended
                || contact_kinds[1][1] == CircleTorusContactKind::Extended
        } else {
            true
        };
        if !keeps_endpoint {
            continue;
        }
        let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
        let vtol = body.vertex_tolerance(vertex).unwrap_or(t.linear);
        *slot = Some(builder.add_vertex_with_tolerance(point, vtol));
    }
    let mut contact_vertices = [[VertexId(0); 2]; 2];
    for end_index in 0..2 {
        for side in 0..2 {
            let point = contact_points[end_index][side].ok_or(BlendError::Missing)?;
            contact_vertices[end_index][side] = builder.add_vertex_with_tolerance(point, t.linear);
        }
    }
    let mut extension_edges: [[Option<EdgeId>; 2]; 2] = [[None; 2]; 2];
    for end_index in 0..2 {
        for side in 0..2 {
            if contact_kinds[end_index][side] != CircleTorusContactKind::Extended {
                continue;
            }
            let old_vertex = if end_index == 0 { start_v } else { end_v };
            let old_point = body.point(old_vertex).map_err(|_| BlendError::Missing)?;
            let mapped_old = vertex_map[old_vertex.0 as usize].ok_or(BlendError::Missing)?;
            let contact_point = contact_points[end_index][side].ok_or(BlendError::Missing)?;
            let delta = contact_point - old_point;
            let length = delta.norm();
            if length <= tol || !length.is_finite() {
                return Ok(None);
            }
            let line = Line3::try_new(old_point, delta / length).map_err(|_| {
                BlendError::Degenerate("degenerate blend extension line".to_string())
            })?;
            extension_edges[end_index][side] = Some(
                builder
                    .add_edge(
                        Curve3::Line(line),
                        (0.0, length),
                        mapped_old,
                        contact_vertices[end_index][side],
                        t,
                    )
                    .map_err(map_build_error)?,
            );
        }
    }
    let mut edge_map: Vec<Option<EdgeId>> = vec![None; body.topo().len_edges()];
    for (i, slot) in edge_map.iter_mut().enumerate() {
        let old_edge = EdgeId(i as u32);
        if old_edge == edge {
            continue;
        }
        let geometry = body.edge(old_edge).map_err(|_| BlendError::Missing)?;
        if let Some(trimmed) = trim_map.get(&old_edge) {
            let old_start = body
                .topo()
                .edge_start(old_edge)
                .ok_or(BlendError::Missing)?;
            let old_end = body.topo().edge_end(old_edge).ok_or(BlendError::Missing)?;
            let old_start_point = body.point(old_start).map_err(|_| BlendError::Missing)?;
            let old_end_point = body.point(old_end).map_err(|_| BlendError::Missing)?;
            let curve_start_pt = geometry
                .curve
                .point(geometry.range.0)
                .map_err(|_| BlendError::Missing)?;
            let curve_end_pt = geometry
                .curve
                .point(geometry.range.1)
                .map_err(|_| BlendError::Missing)?;
            let (original_start_t, original_end_t) = if (old_start_point - curve_start_pt).norm()
                <= 10.0 * tol
                && (old_end_point - curve_end_pt).norm() <= 10.0 * tol
            {
                (geometry.range.0, geometry.range.1)
            } else if (old_start_point - curve_end_pt).norm() <= 10.0 * tol
                && (old_end_point - curve_start_pt).norm() <= 10.0 * tol
            {
                (geometry.range.1, geometry.range.0)
            } else {
                return Ok(None);
            };
            let start_end_index = if old_start == start_v {
                Some(0usize)
            } else if old_start == end_v {
                Some(1usize)
            } else {
                None
            };
            let end_end_index = if old_end == start_v {
                Some(0usize)
            } else if old_end == end_v {
                Some(1usize)
            } else {
                None
            };
            let new_start_t = if let Some(index) = start_end_index {
                trimmed.params[index].ok_or(BlendError::Missing)?
            } else {
                original_start_t
            };
            let new_end_t = if let Some(index) = end_end_index {
                trimmed.params[index].ok_or(BlendError::Missing)?
            } else {
                original_end_t
            };
            let new_start = if let Some(index) = start_end_index {
                contact_vertices[index][trimmed.face_index]
            } else {
                vertex_map[old_start.0 as usize].ok_or(BlendError::Missing)?
            };
            let new_end = if let Some(index) = end_end_index {
                contact_vertices[index][trimmed.face_index]
            } else {
                vertex_map[old_end.0 as usize].ok_or(BlendError::Missing)?
            };
            let new_edge = builder
                .add_edge_unchecked(
                    geometry.curve.clone(),
                    (new_start_t, new_end_t),
                    new_start,
                    new_end,
                    geometry.tolerance,
                )
                .map_err(map_build_error)?;
            *slot = Some(new_edge);
            continue;
        }
        let old_start = body
            .topo()
            .edge_start(old_edge)
            .ok_or(BlendError::Missing)?;
        let old_end = body.topo().edge_end(old_edge).ok_or(BlendError::Missing)?;
        if (geometry.degenerated || old_start == old_end)
            && (old_start == start_v || old_start == end_v)
        {
            collapsed_edges.insert(old_edge);
            continue;
        }
        let new_start = vertex_map[old_start.0 as usize].ok_or(BlendError::Missing)?;
        let new_end = vertex_map[old_end.0 as usize].ok_or(BlendError::Missing)?;
        let new_edge = if geometry.degenerated {
            builder
                .add_degenerated_edge(new_start, t)
                .map_err(map_build_error)?
        } else {
            builder
                .add_edge_unchecked(
                    geometry.curve.clone(),
                    geometry.range,
                    new_start,
                    new_end,
                    geometry.tolerance,
                )
                .map_err(map_build_error)?
        };
        *slot = Some(new_edge);
    }
    let mut rail_edges = [EdgeId(0); 2];
    for side in 0..2 {
        let angle_of = |point: Point3<f64>| -> Result<f64, BlendError> {
            let rel = point - rail_center[side];
            let x = rel.dot(&circle.x_dir());
            let y = rel.dot(&circle.y_dir());
            let angle = ocad_math::deterministic::atan2(y, x);
            let predicted = rail_center[side]
                + (circle.x_dir() * ocad_math::deterministic::cos(angle)
                    + circle.y_dir() * ocad_math::deterministic::sin(angle))
                    * rail_radius[side];
            if (predicted - point).norm() > 10.0 * tol {
                return Err(BlendError::Degenerate(
                    "the blend rail is off its circle".to_string(),
                ));
            }
            Ok(angle)
        };
        let start_angle = angle_of(contact_points[0][side].ok_or(BlendError::Missing)?)?;
        let end_angle = angle_of(contact_points[1][side].ok_or(BlendError::Missing)?)?;
        let expected = t_end - t_start;
        let delta = end_angle - start_angle
            + ((expected - (end_angle - start_angle)) / std::f64::consts::TAU).round()
                * std::f64::consts::TAU;
        let rail_circle = Circle3::try_new(
            rail_center[side],
            circle.x_dir(),
            circle.y_dir(),
            rail_radius[side],
        )
        .map_err(|_| BlendError::Degenerate("degenerate blend rail circle".to_string()))?;
        rail_edges[side] = builder
            .add_edge(
                Curve3::Circle(rail_circle),
                (start_angle, start_angle + delta),
                contact_vertices[0][side],
                contact_vertices[1][side],
                t,
            )
            .map_err(map_build_error)?;
    }
    let mut arc_edges = [EdgeId(0); 2];
    for end_index in 0..2 {
        let (curve, range) = end_curves[end_index].clone().ok_or(BlendError::Missing)?;
        arc_edges[end_index] = builder
            .add_edge(
                curve,
                range,
                contact_vertices[end_index][0],
                contact_vertices[end_index][1],
                t,
            )
            .map_err(map_build_error)?;
    }
    let mut face_map: Vec<Option<FaceId>> = vec![None; body.topo().len_faces()];
    let mut arc_other_sense: [Option<Sense>; 2] = [None, None];
    for (i, slot) in face_map.iter_mut().enumerate() {
        let face = FaceId(i as u32);
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let old_loops = face_loops.get(&face).ok_or(BlendError::Missing)?;
        let mut new_loops = Vec::with_capacity(old_loops.len());
        for old_loop in old_loops {
            let n_uses = old_loop.uses.len();
            let mut mapped_slots: Vec<Option<EdgeUse>> = vec![None; n_uses];
            for (index, edge_use) in old_loop.uses.iter().enumerate() {
                if collapsed_edges.contains(&edge_use.edge) {
                    continue;
                }
                let mapped_edge = if edge_use.edge == edge {
                    if face == adjacent[0] {
                        rail_edges[0]
                    } else if face == adjacent[1] {
                        rail_edges[1]
                    } else {
                        return Ok(None);
                    }
                } else {
                    edge_map
                        .get(edge_use.edge.0 as usize)
                        .and_then(|entry| *entry)
                        .ok_or(BlendError::Missing)?
                };
                mapped_slots[index] = Some(EdgeUse {
                    edge: mapped_edge,
                    sense: edge_use.sense,
                });
            }
            let mut insertions: Vec<(usize, EdgeId, Sense)> = Vec::new();
            if let Some(side) = if face == adjacent[0] {
                Some(0usize)
            } else if face == adjacent[1] {
                Some(1usize)
            } else {
                None
            } {
                for index in 0..n_uses {
                    let edge_use = &old_loop.uses[index];
                    if edge_use.edge != edge {
                        continue;
                    }
                    let edge_start = body.topo().edge_start(edge);
                    let edge_end = body.topo().edge_end(edge);
                    let (directed_start, directed_end) = if edge_use.sense.is_forward() {
                        (edge_start, edge_end)
                    } else {
                        (edge_end, edge_start)
                    };
                    for end_index in 0..2 {
                        if contact_kinds[end_index][side] != CircleTorusContactKind::Extended {
                            continue;
                        }
                        let v = if end_index == 0 { start_v } else { end_v };
                        let extension =
                            extension_edges[end_index][side].ok_or(BlendError::Missing)?;
                        if directed_start == Some(v) {
                            let at = (index + n_uses - 1) % n_uses;
                            insertions.push((at, extension, Sense::Forward));
                        } else if directed_end == Some(v) {
                            insertions.push((index, extension, Sense::Reversed));
                        } else {
                            return Ok(None);
                        }
                    }
                }
            }
            for (end_index, third) in third_faces.iter().enumerate() {
                let Some(third) = third else {
                    continue;
                };
                if *third != face {
                    continue;
                }
                let v = if end_index == 0 { start_v } else { end_v };
                for index in 0..n_uses {
                    let edge_use = &old_loop.uses[index];
                    if collapsed_edges.contains(&edge_use.edge) {
                        continue;
                    }
                    let next_use = &old_loop.uses[(index + 1) % n_uses];
                    let edge_end = body.topo().edge_end(edge_use.edge);
                    let edge_start = body.topo().edge_start(edge_use.edge);
                    let directed_end = if edge_use.sense.is_forward() {
                        edge_end
                    } else {
                        edge_start
                    };
                    let next_start = body.topo().edge_start(next_use.edge);
                    let next_end = body.topo().edge_end(next_use.edge);
                    let next_directed_start = if next_use.sense.is_forward() {
                        next_start
                    } else {
                        next_end
                    };
                    if directed_end != Some(v) || next_directed_start != Some(v) {
                        continue;
                    }
                    let side_prev = if side_edges[end_index][0] == Some(edge_use.edge) {
                        0usize
                    } else if side_edges[end_index][1] == Some(edge_use.edge) {
                        1usize
                    } else {
                        return Ok(None);
                    };
                    let side_next = if side_edges[end_index][0] == Some(next_use.edge) {
                        0usize
                    } else if side_edges[end_index][1] == Some(next_use.edge) {
                        1usize
                    } else {
                        return Ok(None);
                    };
                    if side_prev == side_next {
                        return Ok(None);
                    }
                    for side in [side_prev, side_next] {
                        match contact_kinds[end_index][side] {
                            CircleTorusContactKind::Trimmed => {
                                let Some(side_edge) = side_edges[end_index][side] else {
                                    return Ok(None);
                                };
                                let Some(trimmed) = trim_map.get(&side_edge) else {
                                    return Ok(None);
                                };
                                if trimmed.params[end_index].is_none() {
                                    return Ok(None);
                                }
                            }
                            CircleTorusContactKind::Extended => {
                                if extension_edges[end_index][side].is_none() {
                                    return Ok(None);
                                }
                            }
                        }
                    }
                    if contact_kinds[end_index][side_prev] == CircleTorusContactKind::Extended {
                        let extension =
                            extension_edges[end_index][side_prev].ok_or(BlendError::Missing)?;
                        insertions.push((index, extension, Sense::Forward));
                    }
                    let arc_sense = if side_prev == 0 {
                        Sense::Forward
                    } else {
                        Sense::Reversed
                    };
                    if arc_other_sense[end_index].is_some() {
                        return Ok(None);
                    }
                    arc_other_sense[end_index] = Some(arc_sense);
                    insertions.push((index, arc_edges[end_index], arc_sense));
                    if contact_kinds[end_index][side_next] == CircleTorusContactKind::Extended {
                        let extension =
                            extension_edges[end_index][side_next].ok_or(BlendError::Missing)?;
                        insertions.push((index, extension, Sense::Reversed));
                    }
                }
            }
            let mut uses = Vec::with_capacity(n_uses + insertions.len());
            for (index, slot) in mapped_slots.iter_mut().enumerate() {
                if let Some(edge_use) = slot.take() {
                    uses.push(edge_use);
                }
                for &(at, inserted_edge, sense) in &insertions {
                    if at == index {
                        uses.push(EdgeUse {
                            edge: inserted_edge,
                            sense,
                        });
                    }
                }
            }
            new_loops.push(Loop { uses });
        }
        let new_face = builder
            .add_face(geometry.surface.clone(), geometry.sense, new_loops, t)
            .map_err(map_build_error)?;
        if let Some(window) = geometry.window {
            builder
                .set_face_window(new_face, Some(window))
                .map_err(map_build_error)?;
        }
        if !geometry.outer.is_empty() && geometry.outer.len() == old_loops.len() {
            let _ = builder.set_face_outer(new_face, geometry.outer.clone());
        }
        for pcurve in &geometry.pcurves {
            let old_edge = pcurve.edge;
            if old_edge == edge || trim_map.contains_key(&old_edge) {
                continue;
            }
            let Some(mapped) = edge_map.get(old_edge.0 as usize).copied().flatten() else {
                continue;
            };
            builder
                .add_face_pcurve_with_sense(
                    new_face,
                    mapped,
                    pcurve.curve.clone(),
                    pcurve.range,
                    pcurve.sense,
                )
                .map_err(map_build_error)?;
        }
        *slot = Some(new_face);
    }
    let (arc_start_sense, arc_end_sense) = match (arc_other_sense[0], arc_other_sense[1]) {
        (Some(a), Some(b)) => (a, b),
        _ => {
            return Ok(None);
        }
    };
    let edges_info: [(EdgeId, VertexId, VertexId, Sense); 4] = [
        (
            rail_edges[0],
            contact_vertices[0][0],
            contact_vertices[1][0],
            adjacent_selected_sense[0].flipped(),
        ),
        (
            rail_edges[1],
            contact_vertices[0][1],
            contact_vertices[1][1],
            adjacent_selected_sense[1].flipped(),
        ),
        (
            arc_edges[0],
            contact_vertices[0][0],
            contact_vertices[0][1],
            arc_start_sense.flipped(),
        ),
        (
            arc_edges[1],
            contact_vertices[1][0],
            contact_vertices[1][1],
            arc_end_sense.flipped(),
        ),
    ];
    let directed = |edge: EdgeId,
                    a: VertexId,
                    b: VertexId,
                    sense: Sense|
     -> (EdgeId, VertexId, VertexId, Sense) {
        if sense.is_forward() {
            (edge, a, b, sense)
        } else {
            (edge, b, a, sense)
        }
    };
    let mut remaining: Vec<(EdgeId, VertexId, VertexId, Sense)> = edges_info
        .iter()
        .map(|&(edge, a, b, sense)| directed(edge, a, b, sense))
        .collect();
    let first = remaining.remove(0);
    let mut cycle = vec![first];
    let first_start = first.1;
    let mut current_end = first.2;
    while !remaining.is_empty() {
        let Some(position) = remaining.iter().position(|item| item.1 == current_end) else {
            return Err(BlendError::Degenerate(
                "the blend patch loop does not close".to_string(),
            ));
        };
        let item = remaining.remove(position);
        current_end = item.2;
        cycle.push(item);
    }
    if current_end != first_start {
        return Err(BlendError::Degenerate(
            "the blend patch loop does not close".to_string(),
        ));
    }
    let blend_loop = Loop {
        uses: cycle
            .into_iter()
            .map(|(edge, _, _, sense)| EdgeUse { edge, sense })
            .collect(),
    };
    let blend_face = builder
        .add_face(Surface::Torus(torus), torus_face_sense, vec![blend_loop], t)
        .map_err(map_build_error)?;
    let shell_uses = body
        .topo()
        .shell_faces(solid.shell)
        .ok_or(BlendError::Missing)?;
    let mut mapped_shell = Vec::with_capacity(shell_uses.len() + 1);
    for use_ in shell_uses {
        let mapped = face_map[use_.face.0 as usize].ok_or(BlendError::Missing)?;
        mapped_shell.push(FaceUse {
            face: mapped,
            sense: use_.sense,
        });
    }
    mapped_shell.push(FaceUse {
        face: blend_face,
        sense: Sense::Forward,
    });
    let new_shell = builder
        .add_shell(mapped_shell, t)
        .map_err(map_build_error)?;
    builder.add_solid(new_shell).map_err(map_build_error)?;
    let result = builder.build();
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

fn curve_eval_extended(
    curve: &Curve3,
    range: (f64, f64),
    t: f64,
) -> Result<(Point3<f64>, Vector3<f64>), BlendError> {
    let natural = matches!(curve, Curve3::Line(_) | Curve3::Circle(_));
    if natural {
        let point = curve.point(t).map_err(|_| BlendError::Missing)?;
        let tangent = curve.derivative(t).map_err(|_| BlendError::Missing)?;
        return Ok((point, tangent));
    }
    let (lo, hi) = (range.0.min(range.1), range.0.max(range.1));
    if t >= lo && t <= hi {
        return curve
            .point_and_derivative(t)
            .map_err(|_| BlendError::Missing);
    }
    let end = if t < lo { lo } else { hi };
    let (point, tangent) = curve
        .point_and_derivative(end)
        .map_err(|_| BlendError::Missing)?;
    Ok((point + tangent * (t - end), tangent))
}

#[allow(clippy::too_many_arguments)]
fn solve_curved_end_root(
    boundary: &Curve3,
    boundary_range: (f64, f64),
    side_edge: &Curve3,
    side_range: (f64, f64),
    plane_normal: Vector3<f64>,
    plane_origin: Point3<f64>,
    near_s: f64,
    reach: f64,
    tol: f64,
) -> Option<(f64, f64, Point3<f64>)> {
    let distance_at = |parameter: f64| -> Option<f64> {
        let point = boundary.point(parameter).ok()?;
        Some((point - plane_origin).dot(&plane_normal))
    };
    let near_value = distance_at(near_s)?;
    let root_s = if near_value.abs() <= 10.0 * tol {
        near_s
    } else {
        const SAMPLES: usize = 96;
        let mut best: Option<(f64, f64, f64)> = None;
        let mut previous_s = boundary_range.0;
        let mut previous_value = distance_at(previous_s)?;
        for index in 1..=SAMPLES {
            let s = boundary_range.0
                + (boundary_range.1 - boundary_range.0) * index as f64 / SAMPLES as f64;
            let value = distance_at(s)?;
            if previous_value == 0.0 || value == 0.0 || previous_value.signum() != value.signum() {
                let proximity = (previous_s - near_s).abs().min((s - near_s).abs());
                if best.is_none_or(|(best_proximity, _, _)| proximity < best_proximity) {
                    best = Some((proximity, previous_s, s));
                }
            }
            previous_s = s;
            previous_value = value;
        }
        let (_, mut low, mut high) = best?;
        let mut low_value = distance_at(low)?;
        for _ in 0..70 {
            let mid = 0.5 * (low + high);
            let mid_value = distance_at(mid)?;
            if mid_value.abs() <= 1.0e-12 * tol.max(1.0) {
                low = mid;
                high = mid;
                break;
            }
            if low_value.signum() == mid_value.signum() {
                low = mid;
                low_value = mid_value;
            } else {
                high = mid;
            }
        }
        0.5 * (low + high)
    };
    let point = boundary.point(root_s).ok()?;
    let scale = 1.0 + point.coords.norm();
    let tolerance = 1.0e-3 * scale;
    let (mut side_t, mut side_distance) =
        ocad_geom::project::curve_closest_point(side_edge, side_range, point).ok()?;
    let endpoint_tolerance = 100.0 * tol + 1.0e-7 * scale;
    let matches = |t: f64| -> bool {
        side_edge
            .point(t)
            .is_ok_and(|q| (q - plane_origin).norm() <= endpoint_tolerance)
    };
    let vertex_t = if matches(side_range.0) {
        Some(side_range.0)
    } else if matches(side_range.1) {
        Some(side_range.1)
    } else {
        None
    };
    if let Some(vertex_t) = vertex_t {
        let other_t = if (vertex_t - side_range.0).abs() <= (vertex_t - side_range.1).abs() {
            side_range.1
        } else {
            side_range.0
        };
        let direction = (vertex_t - other_t).signum();
        let speed = side_edge
            .derivative(vertex_t)
            .ok()
            .map(|d| d.norm())
            .unwrap_or(0.0)
            .max(1.0e-12);
        let max_dt = reach.max(tol) / speed;
        if direction != 0.0 && max_dt.is_finite() && max_dt > 0.0 {
            let distance_sq = |t: f64| -> Option<f64> {
                let (q, _) = curve_eval_extended(side_edge, side_range, t).ok()?;
                Some((q - point).norm_squared())
            };
            const STEPS: usize = 96;
            let mut best_index = 0usize;
            let mut best_value = distance_sq(vertex_t)?;
            for index in 1..=STEPS {
                let t = vertex_t + direction * max_dt * index as f64 / STEPS as f64;
                let value = distance_sq(t)?;
                if value < best_value {
                    best_value = value;
                    best_index = index;
                }
            }
            let step = max_dt / STEPS as f64;
            let bound = |index: isize| -> f64 {
                let clamped = index.clamp(0, STEPS as isize) as f64;
                vertex_t + direction * step * clamped
            };
            let mut low = bound(best_index as isize - 1);
            let mut high = bound(best_index as isize + 1);
            if low > high {
                std::mem::swap(&mut low, &mut high);
            }
            let ratio = 0.5 * (5.0_f64.sqrt() - 1.0);
            let mut c = high - ratio * (high - low);
            let mut d = low + ratio * (high - low);
            let mut fc = distance_sq(c)?;
            let mut fd = distance_sq(d)?;
            for _ in 0..70 {
                if fc < fd {
                    high = d;
                    d = c;
                    fd = fc;
                    c = high - ratio * (high - low);
                    fc = distance_sq(c)?;
                } else {
                    low = c;
                    c = d;
                    fc = fd;
                    d = low + ratio * (high - low);
                    fd = distance_sq(d)?;
                }
            }
            let candidate_t = 0.5 * (low + high);
            let (candidate_point, _) =
                curve_eval_extended(side_edge, side_range, candidate_t).ok()?;
            let candidate_distance = (candidate_point - point).norm();
            if candidate_distance < side_distance {
                side_t = candidate_t;
                side_distance = candidate_distance;
            }
        }
    }
    if side_distance > tolerance {
        return None;
    }
    Some((root_s, side_t, point))
}

#[allow(clippy::too_many_arguments)]
fn curved_plane_end_arc(
    surface: &Surface,
    plane_normal: Vector3<f64>,
    plane_origin: Point3<f64>,
    start_u: f64,
    end_u: f64,
    start_point: Point3<f64>,
    end_point: Point3<f64>,
    tol: f64,
) -> Result<Curve3, BlendError> {
    const SAMPLES: usize = 16;
    let scale = 1.0 + start_point.coords.norm().max(end_point.coords.norm());
    let mut points = Vec::with_capacity(SAMPLES + 1);
    points.push(start_point);
    for index in 1..SAMPLES {
        let fraction = index as f64 / SAMPLES as f64;
        let v = fraction;
        let mut u = start_u + (end_u - start_u) * fraction;
        let mut converged = false;
        for _ in 0..32 {
            let (point, du, _) = surface
                .point_and_derivatives(u, v)
                .map_err(|_| BlendError::Missing)?;
            let value = (point - plane_origin).dot(&plane_normal);
            if value.abs() <= 1.0e-10 * scale.max(tol) {
                converged = true;
                break;
            }
            let derivative = du.dot(&plane_normal);
            if derivative.abs() <= 1.0e-14 {
                break;
            }
            let step = (value / derivative).clamp(-0.25, 0.25);
            let (u_lo, u_hi, _, _) = surface.uv_bounds();
            let next = (u - step).clamp(u_lo.min(u_hi), u_lo.max(u_hi));
            if (next - u).abs() <= 1.0e-14 && value.abs() <= 1.0e-7 * scale {
                u = next;
                converged = true;
                break;
            }
            u = next;
        }
        if !converged {
            return Err(BlendError::Degenerate(
                "the curved blend end misses its third face".to_string(),
            ));
        }
        points.push(surface.point(u, v).map_err(|_| BlendError::Missing)?);
    }
    points.push(end_point);
    let weighted: Vec<nalgebra::Vector4<f64>> = points
        .iter()
        .map(|point| nalgebra::Vector4::new(point.x, point.y, point.z, 1.0))
        .collect();
    let params: Vec<f64> = (0..=SAMPLES)
        .map(|index| index as f64 / SAMPLES as f64)
        .collect();
    let curve = ocad_geom::interpolate::interpolate_curve_with_params(&weighted, &params)
        .map_err(|_| BlendError::Degenerate("curved end arc interpolation failed".to_string()))?;
    let spline = Curve3::Spline(curve);
    let start_error = (spline.point(0.0).map_err(|_| BlendError::Missing)? - start_point).norm();
    let end_error = (spline.point(1.0).map_err(|_| BlendError::Missing)? - end_point).norm();
    if start_error > 100.0 * tol || end_error > 100.0 * tol {
        return Err(BlendError::Degenerate(
            "curved end arc misses its contacts".to_string(),
        ));
    }
    Ok(spline)
}

fn try_blend_open_curved_edge(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.len() != 1 || body.topo().len_solids() > 1 || body.topo().len_shells() != 1 {
        return Ok(None);
    }
    let BlendSpec::Fillet { radius } = spec else {
        return Ok(None);
    };
    if !radius.is_finite() || radius <= 0.0 {
        return Ok(None);
    }
    let edge = *selected.iter().next().ok_or(BlendError::Missing)?;
    let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
    if geometry.degenerated || matches!(geometry.curve, Curve3::Line(_)) {
        return Ok(None);
    }
    let start_v = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
    let end_v = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
    if start_v == end_v {
        return Ok(None);
    }
    let start_point = body.point(start_v).map_err(|_| BlendError::Missing)?;
    let end_point = body.point(end_v).map_err(|_| BlendError::Missing)?;
    let curve_start = geometry
        .curve
        .point(geometry.range.0)
        .map_err(|_| BlendError::Missing)?;
    let curve_end = geometry
        .curve
        .point(geometry.range.1)
        .map_err(|_| BlendError::Missing)?;
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let (t_start, t_end) = if (curve_start - start_point).norm() <= 10.0 * tol
        && (curve_end - end_point).norm() <= 10.0 * tol
    {
        (geometry.range.0, geometry.range.1)
    } else if (curve_start - end_point).norm() <= 10.0 * tol
        && (curve_end - start_point).norm() <= 10.0 * tol
    {
        (geometry.range.1, geometry.range.0)
    } else {
        return Ok(None);
    };
    let has_solid = body.topo().len_solids() == 1;
    let shell = if let Ok(solid) = body.solid(SolidId(0)) {
        if !solid.voids.is_empty() {
            return Ok(None);
        }
        solid.shell
    } else {
        ShellId(0)
    };
    let shell_faces = body.topo().shell_faces(shell).ok_or(BlendError::Missing)?;
    let mut edge_faces: BTreeMap<EdgeId, Vec<FaceId>> = BTreeMap::new();
    let mut face_loops: BTreeMap<FaceId, Vec<Loop>> = BTreeMap::new();
    for use_ in shell_faces {
        let loops = body
            .topo()
            .face_loops(use_.face)
            .ok_or(BlendError::Missing)?
            .to_vec();
        for loop_ in &loops {
            for edge_use in &loop_.uses {
                edge_faces.entry(edge_use.edge).or_default().push(use_.face);
            }
        }
        face_loops.insert(use_.face, loops);
    }
    let adjacent = edge_faces.get(&edge).cloned().unwrap_or_default();
    if adjacent.len() != 2 || adjacent[0] == adjacent[1] {
        return Ok(None);
    }
    let surfaces = [
        body.face(adjacent[0])
            .map_err(|_| BlendError::Missing)?
            .surface
            .clone(),
        body.face(adjacent[1])
            .map_err(|_| BlendError::Missing)?
            .surface
            .clone(),
    ];
    let mid_point = geometry
        .curve
        .point(0.5 * (t_start + t_end))
        .map_err(|_| BlendError::Missing)?;
    let mid_tangent = geometry
        .curve
        .derivative(0.5 * (t_start + t_end))
        .map_err(|_| BlendError::Missing)?
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate curved edge tangent".to_string()))?;
    let topology_tangent = if t_end >= t_start {
        mid_tangent
    } else {
        -mid_tangent
    };
    let mut orient_sign = [1.0; 2];
    let mut outward = [Vector3::zeros(); 2];
    let mut interior = [Vector3::zeros(); 2];
    let mut selected_sense = [Sense::Forward; 2];
    for side in 0..2 {
        let face = adjacent[side];
        let surface = &surfaces[side];
        let uv =
            ocad_topoalgo::surface_to_uv(surface, mid_point).map_err(|_| BlendError::Missing)?;
        let (_, du, dv) = surface
            .point_and_derivatives(uv.0, uv.1)
            .map_err(|_| BlendError::Missing)?;
        let raw = du
            .cross(&dv)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate curved edge face".to_string()))?;
        let out = body
            .face_outward_normal(face, raw)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate curved edge normal".to_string()))?;
        orient_sign[side] = if out.dot(&raw) >= 0.0 { 1.0 } else { -1.0 };
        outward[side] = out;
        let loops = face_loops.get(&face).ok_or(BlendError::Missing)?;
        let mut found = None;
        for loop_ in loops {
            for edge_use in &loop_.uses {
                if edge_use.edge == edge {
                    if found.is_some() {
                        return Ok(None);
                    }
                    found = Some(edge_use.sense);
                    selected_sense[side] = edge_use.sense;
                }
            }
        }
        if found.is_none() {
            return Ok(None);
        }
        let along = if selected_sense[side].is_forward() {
            topology_tangent
        } else {
            -topology_tangent
        };
        interior[side] = out
            .cross(&along)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate curved edge interior".to_string()))?;
    }
    let classify = |ints: &[Vector3<f64>; 2]| -> Option<bool> {
        let c1 = outward[1].dot(&ints[0]);
        let c2 = outward[0].dot(&ints[1]);
        if c1 < -1.0e-6 && c2 < -1.0e-6 {
            Some(true)
        } else if c1 > 1.0e-6 && c2 > 1.0e-6 {
            Some(false)
        } else {
            None
        }
    };
    let convex = match classify(&interior) {
        Some(convex) => convex,
        None => {
            let mut fallback = [Vector3::zeros(); 2];
            let mut fallback_ok = true;
            for side in 0..2 {
                let Some(points) = face_outer_loop_points(body, adjacent[side], tol) else {
                    fallback_ok = false;
                    break;
                };
                let mut centroid = Vector3::zeros();
                for point in &points {
                    centroid += point.coords;
                }
                centroid /= points.len() as f64;
                let mut into = centroid - mid_point.coords;
                into -= outward[side] * into.dot(&outward[side]);
                into -= mid_tangent * into.dot(&mid_tangent);
                let Some(direction) = into.try_normalize(1.0e-9) else {
                    fallback_ok = false;
                    break;
                };
                fallback[side] = direction;
            }
            if !fallback_ok {
                return Ok(None);
            }
            let Some(convex) = classify(&fallback) else {
                return Ok(None);
            };
            convex
        }
    };
    let k = if convex { -radius } else { radius };

    struct CurvedEnd {
        vertex: VertexId,
        third_face: FaceId,
        plane_normal: Vector3<f64>,
        plane_origin: Point3<f64>,
        side_edges: [EdgeId; 2],
    }
    let mut end_infos: Vec<CurvedEnd> = Vec::with_capacity(2);
    for &(vertex, vertex_point) in &[(start_v, start_point), (end_v, end_point)] {
        let incident_all = body
            .topo()
            .vertex_edges(vertex)
            .ok_or(BlendError::Missing)?;
        let incident: Vec<EdgeId> = incident_all
            .iter()
            .copied()
            .filter(|&e| {
                body.edge(e)
                    .map(|geometry| !geometry.degenerated)
                    .unwrap_or(false)
            })
            .collect();
        if incident.len() != 3 || !incident.contains(&edge) {
            return Ok(None);
        }
        let mut incident_faces = BTreeSet::new();
        for &e in &incident {
            if let Some(faces) = edge_faces.get(&e) {
                for &face in faces {
                    incident_faces.insert(face);
                }
            }
        }
        if incident_faces.len() != 3
            || !incident_faces.contains(&adjacent[0])
            || !incident_faces.contains(&adjacent[1])
        {
            return Ok(None);
        }
        let Some(&third_face) = incident_faces
            .iter()
            .find(|&&face| face != adjacent[0] && face != adjacent[1])
        else {
            return Ok(None);
        };
        let third_geometry = body.face(third_face).map_err(|_| BlendError::Missing)?;
        let Some(plane) = surface_plane(&third_geometry.surface) else {
            return Ok(None);
        };
        let plane_normal = plane
            .normal()
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate end plane".to_string()))?;
        let mut side_edges = [None; 2];
        for &incident_edge in &incident {
            if incident_edge == edge {
                continue;
            }
            let Some(faces) = edge_faces.get(&incident_edge) else {
                return Ok(None);
            };
            if !faces.contains(&third_face) {
                return Ok(None);
            }
            let side = if faces.contains(&adjacent[0]) {
                Some(0usize)
            } else if faces.contains(&adjacent[1]) {
                Some(1usize)
            } else {
                None
            };
            let Some(side) = side else {
                return Ok(None);
            };
            if faces
                .iter()
                .any(|&face| face != third_face && face != adjacent[side])
            {
                return Ok(None);
            }
            if side_edges[side].is_some() {
                return Ok(None);
            }
            side_edges[side] = Some(incident_edge);
        }
        let [Some(e0), Some(e1)] = side_edges else {
            return Ok(None);
        };
        end_infos.push(CurvedEnd {
            vertex,
            third_face,
            plane_normal,
            plane_origin: vertex_point,
            side_edges: [e0, e1],
        });
    }

    const STATIONS: usize = 40;
    let edge_length = {
        let dt = (t_end - t_start).abs();
        let speed = geometry
            .curve
            .derivative(0.5 * (t_start + t_end))
            .map_err(|_| BlendError::Missing)?
            .norm();
        (dt * speed).max(tol)
    };
    let max_extension = (4.0 * radius / edge_length).clamp(0.0, 2.0);
    let solve_spine = |u: f64,
                       guess: Option<[(f64, f64); 2]>|
     -> Result<CurvedSectionBall, BlendError> {
        let curve_t = t_start + (t_end - t_start) * u;
        let (point, tangent_raw) = curve_eval_extended(&geometry.curve, (t_start, t_end), curve_t)?;
        let tangent = tangent_raw
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate curved edge tangent".to_string()))?;
        let seed = match guess {
            Some(seed) => seed,
            None => [
                ocad_topoalgo::surface_to_uv(&surfaces[0], point)
                    .map_err(|_| BlendError::Missing)?,
                ocad_topoalgo::surface_to_uv(&surfaces[1], point)
                    .map_err(|_| BlendError::Missing)?,
            ],
        };
        solve_section_ball(&surfaces, orient_sign, k, seed, point, tangent, radius, tol)
    };
    struct OpenCurvedAttempt {
        sections: Vec<CurvedSectionBall>,
        params: Vec<f64>,
        surface: Surface,
        rails: [Curve3; 2],
        roots: [[f64; 2]; 2],
        side_params: [[f64; 2]; 2],
        contacts: [[Point3<f64>; 2]; 2],
    }
    let attempt = |margin: f64| -> Result<Option<OpenCurvedAttempt>, BlendError> {
        let u_lo = -margin;
        let u_hi = 1.0 + margin;
        let mut params: Vec<f64> = Vec::new();
        if margin > 0.0 {
            let steps = ((margin * STATIONS as f64).ceil() as usize).clamp(2, 48);
            for index in 0..steps {
                let fraction = index as f64 / steps as f64;
                params.push(u_lo * (1.0 - fraction));
            }
        }
        for index in 0..=STATIONS {
            params.push(index as f64 / STATIONS as f64);
        }
        if margin > 0.0 {
            let steps = ((margin * STATIONS as f64).ceil() as usize).clamp(2, 48);
            for index in 1..=steps {
                let fraction = index as f64 / steps as f64;
                params.push(1.0 + (u_hi - 1.0) * fraction);
            }
        }
        let middle = params
            .iter()
            .enumerate()
            .min_by(|a, b| (a.1 - 0.5).abs().total_cmp(&(b.1 - 0.5).abs()))
            .map(|(index, _)| index)
            .ok_or(BlendError::Missing)?;
        let middle_section = solve_spine(params[middle], None)?;
        let mut slots: Vec<Option<CurvedSectionBall>> = vec![None; params.len()];
        slots[middle] = Some(middle_section.clone());
        let mut continuation = middle_section.uvs;
        for (index, slot) in slots.iter_mut().enumerate().take(middle).rev() {
            let solution = match solve_spine(params[index], Some(continuation)) {
                Ok(solution) => solution,
                Err(_) => solve_spine(params[index], None)?,
            };
            continuation = solution.uvs;
            *slot = Some(solution);
        }
        continuation = middle_section.uvs;
        for (index, slot) in slots.iter_mut().enumerate().skip(middle + 1) {
            let solution = match solve_spine(params[index], Some(continuation)) {
                Ok(solution) => solution,
                Err(_) => solve_spine(params[index], None)?,
            };
            continuation = solution.uvs;
            *slot = Some(solution);
        }
        let sections: Vec<CurvedSectionBall> = slots
            .into_iter()
            .collect::<Option<Vec<_>>>()
            .ok_or(BlendError::Missing)?;
        let (surface, rails) = curved_strip_surface(&sections, &params, radius, tol)?;
        let domain = (params[0], params[params.len() - 1]);
        let mut roots = [[0.0f64; 2]; 2];
        let mut side_params = [[0.0f64; 2]; 2];
        let mut contacts = [[Point3::origin(); 2]; 2];
        for end_index in 0..2 {
            let end = &end_infos[end_index];
            let near_s = if end_index == 0 { 0.0 } else { 1.0 };
            for side in 0..2 {
                let side_geometry = body
                    .edge(end.side_edges[side])
                    .map_err(|_| BlendError::Missing)?;
                let Some((root_s, side_t, contact)) = solve_curved_end_root(
                    &rails[side],
                    domain,
                    &side_geometry.curve,
                    side_geometry.range,
                    end.plane_normal,
                    end.plane_origin,
                    near_s,
                    4.0 * radius,
                    tol,
                ) else {
                    return Ok(None);
                };
                roots[end_index][side] = root_s;
                side_params[end_index][side] = side_t;
                contacts[end_index][side] = contact;
            }
        }
        if !(roots[0][0] < roots[1][0] && roots[0][1] < roots[1][1]) {
            return Ok(None);
        }
        Ok(Some(OpenCurvedAttempt {
            sections,
            params,
            surface,
            rails,
            roots,
            side_params,
            contacts,
        }))
    };
    let mut margins = vec![0.0];
    if max_extension > 1.0e-9 {
        let mut margin = max_extension.clamp(1.0e-4, 0.01);
        while margin < max_extension * 0.999 {
            margins.push(margin);
            margin = (margin * 2.0).min(max_extension);
        }
        margins.push(max_extension);
    }
    let mut chosen = None;
    for (index, margin) in margins.into_iter().enumerate() {
        match attempt(margin) {
            Ok(Some(attempt_result)) => {
                chosen = Some(attempt_result);
                break;
            }
            Ok(None) => continue,
            Err(error) if index == 0 => return Err(error),
            Err(_) => continue,
        }
    }
    let Some(OpenCurvedAttempt {
        sections,
        params,
        surface: strip_surface,
        rails,
        roots,
        side_params,
        contacts,
    }) = chosen
    else {
        return Ok(None);
    };

    let mut end_arc_curves = Vec::with_capacity(2);
    for end_index in 0..2 {
        end_arc_curves.push(curved_plane_end_arc(
            &strip_surface,
            end_infos[end_index].plane_normal,
            end_infos[end_index].plane_origin,
            roots[end_index][0],
            roots[end_index][1],
            contacts[end_index][0],
            contacts[end_index][1],
            tol,
        )?);
    }
    let end_arc_curves: [Curve3; 2] = end_arc_curves.try_into().map_err(|_| BlendError::Missing)?;

    let mut builder = BodyBuilder::new();
    let removed_vertices: BTreeSet<VertexId> = [start_v, end_v].into_iter().collect();
    let mut vertex_map: Vec<Option<VertexId>> = vec![None; body.topo().len_vertices()];
    for (index, slot) in vertex_map.iter_mut().enumerate() {
        let vertex = VertexId(index as u32);
        if removed_vertices.contains(&vertex) {
            continue;
        }
        let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
        let tolerance = body.vertex_tolerance(vertex).unwrap_or(t.linear);
        *slot = Some(builder.add_vertex_with_tolerance(point, tolerance));
    }
    let mut contact_vertices = [[VertexId(0); 2]; 2];
    for end_index in 0..2 {
        for side in 0..2 {
            contact_vertices[end_index][side] =
                builder.add_vertex_with_tolerance(contacts[end_index][side], t.linear);
        }
    }
    let rail_edges = [
        builder
            .add_edge(
                rails[0].clone(),
                (roots[0][0], roots[1][0]),
                contact_vertices[0][0],
                contact_vertices[1][0],
                t,
            )
            .map_err(map_build_error)?,
        builder
            .add_edge(
                rails[1].clone(),
                (roots[0][1], roots[1][1]),
                contact_vertices[0][1],
                contact_vertices[1][1],
                t,
            )
            .map_err(map_build_error)?,
    ];
    let end_arc_edges = [
        builder
            .add_edge(
                end_arc_curves[0].clone(),
                (0.0, 1.0),
                contact_vertices[0][0],
                contact_vertices[0][1],
                t,
            )
            .map_err(map_build_error)?,
        builder
            .add_edge(
                end_arc_curves[1].clone(),
                (0.0, 1.0),
                contact_vertices[1][0],
                contact_vertices[1][1],
                t,
            )
            .map_err(map_build_error)?,
    ];

    let mut trim_entries: BTreeMap<(EdgeId, VertexId), (f64, VertexId)> = BTreeMap::new();
    for end_index in 0..2 {
        for side in 0..2 {
            let end = &end_infos[end_index];
            if trim_entries
                .insert(
                    (end.side_edges[side], end.vertex),
                    (
                        side_params[end_index][side],
                        contact_vertices[end_index][side],
                    ),
                )
                .is_some()
            {
                return Ok(None);
            }
        }
    }
    let trimmed_edges: BTreeSet<EdgeId> = trim_entries.keys().map(|(edge, _)| *edge).collect();
    let mut edge_map: Vec<Option<EdgeId>> = vec![None; body.topo().len_edges()];
    for (index, slot) in edge_map.iter_mut().enumerate() {
        let old_edge = EdgeId(index as u32);
        if old_edge == edge {
            continue;
        }
        let geometry = body.edge(old_edge).map_err(|_| BlendError::Missing)?;
        if geometry.degenerated {
            continue;
        }
        let old_start = body
            .topo()
            .edge_start(old_edge)
            .ok_or(BlendError::Missing)?;
        let old_end = body.topo().edge_end(old_edge).ok_or(BlendError::Missing)?;
        let old_start_point = body.point(old_start).map_err(|_| BlendError::Missing)?;
        let old_end_point = body.point(old_end).map_err(|_| BlendError::Missing)?;
        let curve_start_point = geometry
            .curve
            .point(geometry.range.0)
            .map_err(|_| BlendError::Missing)?;
        let curve_end_point = geometry
            .curve
            .point(geometry.range.1)
            .map_err(|_| BlendError::Missing)?;
        let (original_start_t, original_end_t) = if (old_start_point - curve_start_point).norm()
            <= 10.0 * tol
            && (old_end_point - curve_end_point).norm() <= 10.0 * tol
        {
            (geometry.range.0, geometry.range.1)
        } else if (old_start_point - curve_end_point).norm() <= 10.0 * tol
            && (old_end_point - curve_start_point).norm() <= 10.0 * tol
        {
            (geometry.range.1, geometry.range.0)
        } else {
            return Ok(None);
        };
        let start_trim = trim_entries.get(&(old_edge, old_start)).copied();
        let end_trim = trim_entries.get(&(old_edge, old_end)).copied();
        let new_start_t = start_trim
            .map(|(param, _)| param)
            .unwrap_or(original_start_t);
        let new_end_t = end_trim.map(|(param, _)| param).unwrap_or(original_end_t);
        let new_start = match start_trim {
            Some((_, vertex)) => vertex,
            None => vertex_map[old_start.0 as usize].ok_or(BlendError::Missing)?,
        };
        let new_end = match end_trim {
            Some((_, vertex)) => vertex,
            None => vertex_map[old_end.0 as usize].ok_or(BlendError::Missing)?,
        };
        *slot = Some(
            builder
                .add_edge_unchecked(
                    geometry.curve.clone(),
                    (new_start_t, new_end_t),
                    new_start,
                    new_end,
                    geometry.tolerance,
                )
                .map_err(map_build_error)?,
        );
    }

    let mut third_arc_sense: Vec<Option<Sense>> = vec![None; 2];
    let mut face_map: Vec<Option<FaceId>> = vec![None; body.topo().len_faces()];
    for (index, slot) in face_map.iter_mut().enumerate() {
        let face = FaceId(index as u32);
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let old_loops = face_loops.get(&face).ok_or(BlendError::Missing)?;
        let mut new_loops = Vec::with_capacity(old_loops.len());
        for old_loop in old_loops {
            let n_uses = old_loop.uses.len();
            let mut mapped_slots: Vec<Option<EdgeUse>> = vec![None; n_uses];
            for (use_index, edge_use) in old_loop.uses.iter().enumerate() {
                let mapped = if edge_use.edge == edge {
                    if face == adjacent[0] {
                        rail_edges[0]
                    } else if face == adjacent[1] {
                        rail_edges[1]
                    } else {
                        return Ok(None);
                    }
                } else {
                    edge_map
                        .get(edge_use.edge.0 as usize)
                        .and_then(|slot| *slot)
                        .ok_or(BlendError::Missing)?
                };
                mapped_slots[use_index] = Some(EdgeUse {
                    edge: mapped,
                    sense: edge_use.sense,
                });
            }
            let mut insertions: Vec<(usize, EdgeId, Sense)> = Vec::new();
            for end_index in 0..2 {
                let end = &end_infos[end_index];
                if end.third_face != face {
                    continue;
                }
                let mut inserted = false;
                for use_index in 0..n_uses {
                    let edge_use = &old_loop.uses[use_index];
                    let old_start = body.topo().edge_start(edge_use.edge);
                    let old_end = body.topo().edge_end(edge_use.edge);
                    let directed_end = if edge_use.sense.is_forward() {
                        old_end
                    } else {
                        old_start
                    };
                    if directed_end != Some(end.vertex) {
                        continue;
                    }
                    let mut next_use = None;
                    for step in 1..=n_uses {
                        let candidate = &old_loop.uses[(use_index + step) % n_uses];
                        let candidate_start = body.topo().edge_start(candidate.edge);
                        let candidate_end = body.topo().edge_end(candidate.edge);
                        let directed_start = if candidate.sense.is_forward() {
                            candidate_start
                        } else {
                            candidate_end
                        };
                        if directed_start == Some(end.vertex) {
                            next_use = Some(candidate);
                            break;
                        }
                    }
                    let Some(next_use) = next_use else {
                        continue;
                    };
                    let side_prev = if end.side_edges[0] == edge_use.edge {
                        Some(0usize)
                    } else if end.side_edges[1] == edge_use.edge {
                        Some(1usize)
                    } else {
                        None
                    };
                    let side_next = if end.side_edges[0] == next_use.edge {
                        Some(0usize)
                    } else if end.side_edges[1] == next_use.edge {
                        Some(1usize)
                    } else {
                        None
                    };
                    let (Some(side_prev), Some(side_next)) = (side_prev, side_next) else {
                        continue;
                    };
                    if side_prev == side_next {
                        return Ok(None);
                    }
                    let sense = if side_prev == 0 {
                        Sense::Forward
                    } else {
                        Sense::Reversed
                    };
                    third_arc_sense[end_index] = Some(sense);
                    insertions.push((use_index, end_arc_edges[end_index], sense));
                    inserted = true;
                    break;
                }
                if !inserted {
                    return Ok(None);
                }
            }
            let mut uses = Vec::with_capacity(n_uses + insertions.len());
            for (use_index, slot) in mapped_slots.iter_mut().enumerate() {
                if let Some(edge_use) = slot.take() {
                    uses.push(edge_use);
                }
                for &(at, inserted_edge, sense) in &insertions {
                    if at == use_index {
                        uses.push(EdgeUse {
                            edge: inserted_edge,
                            sense,
                        });
                    }
                }
            }
            new_loops.push(Loop { uses });
        }
        let new_face = builder
            .add_face(geometry.surface.clone(), geometry.sense, new_loops, t)
            .map_err(map_build_error)?;
        if let Some(window) = geometry.window {
            builder
                .set_face_window(new_face, Some(window))
                .map_err(map_build_error)?;
        }
        if !geometry.outer.is_empty() && geometry.outer.len() == old_loops.len() {
            let _ = builder.set_face_outer(new_face, geometry.outer.clone());
        }
        for pcurve in &geometry.pcurves {
            if pcurve.edge == edge || trimmed_edges.contains(&pcurve.edge) {
                continue;
            }
            let Some(mapped) = edge_map.get(pcurve.edge.0 as usize).copied().flatten() else {
                continue;
            };
            builder
                .add_face_pcurve_with_sense(
                    new_face,
                    mapped,
                    pcurve.curve.clone(),
                    pcurve.range,
                    pcurve.sense,
                )
                .map_err(map_build_error)?;
        }
        *slot = Some(new_face);
    }

    let [Some(arc_start_sense), Some(arc_end_sense)] = third_arc_sense.as_slice() else {
        return Ok(None);
    };
    let arcs_and_rails: [(EdgeId, VertexId, VertexId, Sense); 4] = [
        (
            rail_edges[0],
            contact_vertices[0][0],
            contact_vertices[1][0],
            selected_sense[0].flipped(),
        ),
        (
            rail_edges[1],
            contact_vertices[0][1],
            contact_vertices[1][1],
            selected_sense[1].flipped(),
        ),
        (
            end_arc_edges[0],
            contact_vertices[0][0],
            contact_vertices[0][1],
            arc_start_sense.flipped(),
        ),
        (
            end_arc_edges[1],
            contact_vertices[1][0],
            contact_vertices[1][1],
            arc_end_sense.flipped(),
        ),
    ];
    let directed = |edge: EdgeId,
                    a: VertexId,
                    b: VertexId,
                    sense: Sense|
     -> (EdgeId, VertexId, VertexId, Sense) {
        if sense.is_forward() {
            (edge, a, b, sense)
        } else {
            (edge, b, a, sense)
        }
    };
    let mut remaining: Vec<(EdgeId, VertexId, VertexId, Sense)> = arcs_and_rails
        .iter()
        .map(|&(edge, a, b, sense)| directed(edge, a, b, sense))
        .collect();
    let first = remaining.remove(0);
    let first_start = first.1;
    let mut current_end = first.2;
    let mut cycle = vec![first];
    while !remaining.is_empty() {
        let Some(position) = remaining.iter().position(|item| item.1 == current_end) else {
            return Ok(None);
        };
        let item = remaining.remove(position);
        current_end = item.2;
        cycle.push(item);
    }
    if current_end != first_start {
        return Ok(None);
    }
    let band_uses: Vec<EdgeUse> = cycle
        .into_iter()
        .map(|(edge, _, _, sense)| EdgeUse { edge, sense })
        .collect();
    let (strip_u0, strip_u1, _, _) = strip_surface.uv_bounds();
    let (_, du, dv) = strip_surface
        .point_and_derivatives(0.5 * (strip_u0 + strip_u1), 0.5)
        .map_err(|_| BlendError::Missing)?;
    let positive = du
        .cross(&dv)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate curved strip normal".to_string()))?;
    let mid_index = params
        .iter()
        .enumerate()
        .min_by(|a, b| (a.1 - 0.5).abs().total_cmp(&(b.1 - 0.5).abs()))
        .map(|(index, _)| index)
        .unwrap_or(sections.len() / 2);
    let mid_section = &sections[mid_index];
    let contact0 = (mid_section.contacts[0] - mid_section.center)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate curved strip contact".to_string()))?;
    let contact1 = (mid_section.contacts[1] - mid_section.center)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate curved strip contact".to_string()))?;
    let radial = (contact0 + contact1)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("opposite curved strip contacts".to_string()))?;
    let desired_outward = if convex { radial } else { -radial };
    let face_sense = positive.dot(&desired_outward) >= 0.0;
    let band_face = builder
        .add_face(strip_surface, face_sense, vec![Loop { uses: band_uses }], t)
        .map_err(map_build_error)?;
    let mut mapped_shell = Vec::with_capacity(shell_faces.len() + 1);
    for face_use in shell_faces {
        let mapped = face_map[face_use.face.0 as usize].ok_or(BlendError::Missing)?;
        mapped_shell.push(FaceUse {
            face: mapped,
            sense: face_use.sense,
        });
    }
    mapped_shell.push(FaceUse {
        face: band_face,
        sense: Sense::Forward,
    });
    let new_shell = builder
        .add_shell(mapped_shell, t)
        .map_err(map_build_error)?;
    if has_solid {
        builder.add_solid(new_shell).map_err(map_build_error)?;
    }
    let result = builder.build();
    if has_solid {
        validate_result_like(&result, body, t)?;
    }
    Ok(Some(result))
}

fn try_blend_closed_curved_rim(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.len() != 1 || body.topo().len_solids() > 1 || body.topo().len_shells() != 1 {
        return Ok(None);
    }
    let BlendSpec::Fillet { radius } = spec else {
        return Ok(None);
    };
    if !radius.is_finite() || radius <= 0.0 {
        return Ok(None);
    }
    let has_solid = body.topo().len_solids() == 1;
    let shell = if let Ok(solid) = body.solid(SolidId(0)) {
        if !solid.voids.is_empty() {
            return Ok(None);
        }
        solid.shell
    } else {
        ShellId(0)
    };
    let edge = *selected.iter().next().ok_or(BlendError::Missing)?;
    let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
    if geometry.degenerated {
        return Ok(None);
    }
    let start_v = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
    let end_v = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
    if start_v != end_v {
        return Ok(None);
    }
    let range = geometry.range;
    if !(range.0.is_finite() && range.1.is_finite() && range.1 > range.0) {
        return Ok(None);
    }
    let span = range.1 - range.0;
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let seam_vertex_point = body.point(start_v).map_err(|_| BlendError::Missing)?;
    let curve_start = geometry
        .curve
        .point(range.0)
        .map_err(|_| BlendError::Missing)?;
    let curve_end = geometry
        .curve
        .point(range.1)
        .map_err(|_| BlendError::Missing)?;
    if (curve_start - seam_vertex_point).norm() > 10.0 * tol
        || (curve_end - seam_vertex_point).norm() > 10.0 * tol
        || (curve_start - curve_end).norm() > 10.0 * tol
    {
        return Ok(None);
    }
    let shell_faces = body.topo().shell_faces(shell).ok_or(BlendError::Missing)?;
    let mut edge_faces: BTreeMap<EdgeId, Vec<FaceId>> = BTreeMap::new();
    let mut face_loops: BTreeMap<FaceId, Vec<Loop>> = BTreeMap::new();
    for use_ in shell_faces {
        let loops = body
            .topo()
            .face_loops(use_.face)
            .ok_or(BlendError::Missing)?
            .to_vec();
        for loop_ in &loops {
            for edge_use in &loop_.uses {
                edge_faces.entry(edge_use.edge).or_default().push(use_.face);
            }
        }
        face_loops.insert(use_.face, loops);
    }
    let adjacent = edge_faces.get(&edge).cloned().unwrap_or_default();
    if adjacent.len() != 2 || adjacent[0] == adjacent[1] {
        return Ok(None);
    }
    let surfaces = [
        body.face(adjacent[0])
            .map_err(|_| BlendError::Missing)?
            .surface
            .clone(),
        body.face(adjacent[1])
            .map_err(|_| BlendError::Missing)?
            .surface
            .clone(),
    ];
    let seam_candidates_for_side = |side: usize| -> Option<Vec<EdgeId>> {
        let face = adjacent[side];
        let loops = face_loops.get(&face)?;
        let mut candidates = Vec::new();
        for loop_ in loops {
            let n_uses = loop_.uses.len();
            for index in 0..n_uses {
                if loop_.uses[index].edge != edge {
                    continue;
                }
                for candidate in [
                    loop_.uses[(index + n_uses - 1) % n_uses].edge,
                    loop_.uses[(index + 1) % n_uses].edge,
                ] {
                    if candidate == edge {
                        continue;
                    }
                    if body
                        .edge(candidate)
                        .map(|geometry| geometry.degenerated)
                        .unwrap_or(true)
                    {
                        continue;
                    }
                    if !candidates.contains(&candidate) {
                        candidates.push(candidate);
                    }
                }
            }
        }
        Some(candidates)
    };
    let side_candidates = [
        seam_candidates_for_side(0).ok_or(BlendError::Missing)?,
        seam_candidates_for_side(1).ok_or(BlendError::Missing)?,
    ];
    let has_candidates = [
        !side_candidates[0].is_empty(),
        !side_candidates[1].is_empty(),
    ];
    let wall_side = match has_candidates {
        [true, false] => 0usize,
        [false, true] => 1usize,
        [true, true] => {
            let planar = [
                surface_plane(&surfaces[0]).is_some(),
                surface_plane(&surfaces[1]).is_some(),
            ];
            if planar[0] != planar[1] {
                if planar[0] { 1 } else { 0 }
            } else {
                return Ok(None);
            }
        }
        [false, false] => return Ok(None),
    };
    let plane_side = 1 - wall_side;
    let plane_face = adjacent[plane_side];
    let wall_face = adjacent[wall_side];

    let mid_t = range.0 + 0.5 * span;
    let mid_point = geometry
        .curve
        .point(mid_t)
        .map_err(|_| BlendError::Missing)?;
    let mid_tangent = geometry
        .curve
        .derivative(mid_t)
        .map_err(|_| BlendError::Missing)?
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim tangent".to_string()))?;
    let mut orient_sign = [1.0; 2];
    let mut outward = [Vector3::zeros(); 2];
    let mut interior = [Vector3::zeros(); 2];
    let mut selected_sense = [Sense::Forward; 2];
    for side in 0..2 {
        let face = adjacent[side];
        let surface = &surfaces[side];
        let uv =
            ocad_topoalgo::surface_to_uv(surface, mid_point).map_err(|_| BlendError::Missing)?;
        let (_, du, dv) = surface
            .point_and_derivatives(uv.0, uv.1)
            .map_err(|_| BlendError::Missing)?;
        let raw = du
            .cross(&dv)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim face normal".to_string()))?;
        let out = body
            .face_outward_normal(face, raw)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim face normal".to_string()))?;
        orient_sign[side] = if out.dot(&raw) >= 0.0 { 1.0 } else { -1.0 };
        outward[side] = out;
        let loops = face_loops.get(&face).ok_or(BlendError::Missing)?;
        let mut found = None;
        for loop_ in loops {
            for edge_use in &loop_.uses {
                if edge_use.edge == edge {
                    if found.is_some() {
                        return Ok(None);
                    }
                    found = Some(edge_use.sense);
                    selected_sense[side] = edge_use.sense;
                }
            }
        }
        if found.is_none() {
            return Ok(None);
        }
        let along = if selected_sense[side].is_forward() {
            mid_tangent
        } else {
            -mid_tangent
        };
        interior[side] = out
            .cross(&along)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate rim face interior".to_string()))?;
    }
    let classify = |ints: &[Vector3<f64>; 2]| -> Option<bool> {
        let c1 = outward[1].dot(&ints[0]);
        let c2 = outward[0].dot(&ints[1]);
        if c1 < -1.0e-6 && c2 < -1.0e-6 {
            Some(true)
        } else if c1 > 1.0e-6 && c2 > 1.0e-6 {
            Some(false)
        } else {
            None
        }
    };
    let convex = match classify(&interior) {
        Some(convex) => convex,
        None => {
            let mut fallback = [Vector3::zeros(); 2];
            let mut fallback_ok = true;
            for side in 0..2 {
                let Some(points) = face_outer_loop_points(body, adjacent[side], tol) else {
                    fallback_ok = false;
                    break;
                };
                let mut centroid = Vector3::zeros();
                for point in &points {
                    centroid += point.coords;
                }
                centroid /= points.len() as f64;
                let mut into = centroid - mid_point.coords;
                into -= outward[side] * into.dot(&outward[side]);
                into -= mid_tangent * into.dot(&mid_tangent);
                let Some(direction) = into.try_normalize(1.0e-9) else {
                    fallback_ok = false;
                    break;
                };
                fallback[side] = direction;
            }
            if !fallback_ok {
                return Ok(None);
            }
            let Some(convex) = classify(&fallback) else {
                return Ok(None);
            };
            convex
        }
    };
    let k = if convex { -radius } else { radius };

    let wall_loops = face_loops.get(&wall_face).ok_or(BlendError::Missing)?;
    let mut seam_candidates: Vec<EdgeId> = Vec::new();
    let mut selected_in_wall = 0usize;
    for loop_ in wall_loops {
        let n_uses = loop_.uses.len();
        for index in 0..n_uses {
            if loop_.uses[index].edge != edge {
                continue;
            }
            selected_in_wall += 1;
            for candidate in [
                loop_.uses[(index + n_uses - 1) % n_uses].edge,
                loop_.uses[(index + 1) % n_uses].edge,
            ] {
                if candidate == edge {
                    continue;
                }
                if body
                    .edge(candidate)
                    .map(|geometry| geometry.degenerated)
                    .unwrap_or(true)
                {
                    continue;
                }
                if !seam_candidates.contains(&candidate) {
                    seam_candidates.push(candidate);
                }
            }
        }
    }
    if selected_in_wall != 1 || seam_candidates.is_empty() {
        return Ok(None);
    }
    let touches_seam_vertex = |candidate: EdgeId| {
        body.topo().edge_start(candidate) == Some(start_v)
            || body.topo().edge_end(candidate) == Some(start_v)
    };
    let wall_use_count = |candidate: EdgeId| {
        wall_loops
            .iter()
            .flat_map(|loop_| loop_.uses.iter())
            .filter(|use_| use_.edge == candidate)
            .count()
    };
    let seam_edge = seam_candidates
        .iter()
        .copied()
        .find(|&candidate| touches_seam_vertex(candidate) && wall_use_count(candidate) >= 2)
        .or_else(|| {
            seam_candidates
                .iter()
                .copied()
                .find(|&candidate| touches_seam_vertex(candidate))
        })
        .ok_or(BlendError::Missing)?;
    let seam_geometry = body.edge(seam_edge).map_err(|_| BlendError::Missing)?;
    let seam_curve_domain = (
        seam_geometry.range.0.min(seam_geometry.range.1),
        seam_geometry.range.0.max(seam_geometry.range.1),
    );

    let solve_at =
        |curve_t: f64, guess: Option<[(f64, f64); 2]>| -> Result<CurvedSectionBall, BlendError> {
            let point = geometry
                .curve
                .point(curve_t)
                .map_err(|_| BlendError::Missing)?;
            let tangent = geometry
                .curve
                .derivative(curve_t)
                .map_err(|_| BlendError::Missing)?
                .try_normalize(1.0e-9)
                .ok_or_else(|| BlendError::Degenerate("degenerate rim tangent".to_string()))?;
            let seed = match guess {
                Some(guess) => guess,
                None => [
                    ocad_topoalgo::surface_to_uv(&surfaces[0], point)
                        .map_err(|_| BlendError::Missing)?,
                    ocad_topoalgo::surface_to_uv(&surfaces[1], point)
                        .map_err(|_| BlendError::Missing)?,
                ],
            };
            solve_section_ball(&surfaces, orient_sign, k, seed, point, tangent, radius, tol)
        };
    let wrap_t = |parameter: f64| -> f64 {
        let wrapped = (parameter - range.0).rem_euclid(span);
        range.0 + wrapped.min(span * (1.0 - 1.0e-13))
    };
    const SCAN: usize = 64;
    let scan_start = range.0 + span * 0.173;
    let mut coarse: Vec<(f64, CurvedSectionBall)> = Vec::with_capacity(SCAN);
    let mut continuation = None;
    for index in 0..SCAN {
        let scan_parameter = scan_start + span * index as f64 / SCAN as f64;
        let curve_t = wrap_t(scan_parameter);
        let solution = match solve_at(curve_t, continuation) {
            Ok(solution) => solution,
            Err(_) => solve_at(curve_t, None)?,
        };
        continuation = Some(solution.uvs);
        coarse.push((scan_parameter, solution));
    }
    let seam_distance = |point: Point3<f64>| -> Result<f64, BlendError> {
        let (_, distance) =
            ocad_geom::project::curve_closest_point(&seam_geometry.curve, seam_curve_domain, point)
                .map_err(|_| BlendError::Missing)?;
        Ok(distance)
    };
    let mut best_index = 0usize;
    let mut best_distance = f64::INFINITY;
    for (index, (_, solution)) in coarse.iter().enumerate() {
        let distance = seam_distance(solution.contacts[wall_side])?;
        if distance < best_distance {
            best_distance = distance;
            best_index = index;
        }
    }
    let step = span / SCAN as f64;
    let center_scan = coarse[best_index].0;
    let seed = coarse[best_index].1.clone();
    let evaluate = |scan_parameter: f64,
                    seed: &CurvedSectionBall|
     -> Result<(f64, CurvedSectionBall), BlendError> {
        let curve_t = wrap_t(scan_parameter);
        let solution = match solve_at(curve_t, Some(seed.uvs)) {
            Ok(solution) => solution,
            Err(_) => solve_at(curve_t, None)?,
        };
        let distance = seam_distance(solution.contacts[wall_side])?;
        Ok((distance, solution))
    };
    let ratio = 0.5 * (5.0_f64.sqrt() - 1.0);
    let mut low = center_scan - step;
    let mut high = center_scan + step;
    let mut left = high - ratio * (high - low);
    let mut right = low + ratio * (high - low);
    let (mut f_left, mut sol_left) = evaluate(left, &seed)?;
    let (mut f_right, mut sol_right) = evaluate(right, &seed)?;
    for _ in 0..60 {
        if f_left < f_right {
            high = right;
            right = left;
            f_right = f_left;
            sol_right = sol_left.clone();
            left = high - ratio * (high - low);
            let (value, solution) = evaluate(left, &sol_right)?;
            f_left = value;
            sol_left = solution;
        } else {
            low = left;
            left = right;
            f_left = f_right;
            sol_left = sol_right.clone();
            right = low + ratio * (high - low);
            let (value, solution) = evaluate(right, &sol_left)?;
            f_right = value;
            sol_right = solution;
        }
    }
    let cross_scan = 0.5 * (low + high);
    let (cross_distance, cross_solution) = evaluate(cross_scan, &sol_left)?;
    if cross_distance > (1.0e-5 * scale).max(100.0 * tol) {
        return Ok(None);
    }

    const STATIONS: usize = 48;
    let mut sections: Vec<CurvedSectionBall> = Vec::with_capacity(STATIONS + 1);
    let mut params: Vec<f64> = Vec::with_capacity(STATIONS + 1);
    sections.push(cross_solution.clone());
    params.push(0.0);
    let mut continuation = cross_solution.uvs;
    for index in 1..STATIONS {
        let fraction = index as f64 / STATIONS as f64;
        let curve_t = wrap_t(cross_scan + span * fraction);
        let solution = match solve_at(curve_t, Some(continuation)) {
            Ok(solution) => solution,
            Err(_) => solve_at(curve_t, None)?,
        };
        continuation = solution.uvs;
        sections.push(solution);
        params.push(fraction);
    }
    sections.push(cross_solution.clone());
    params.push(1.0);
    let (strip_surface, rails) = curved_strip_surface(&sections, &params, radius, tol)?;
    let seam_section = &sections[0];
    let q_plane = seam_section.contacts[plane_side];
    let q_wall = seam_section.contacts[wall_side];
    let contact_plane = (q_plane - seam_section.center)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim contact".to_string()))?;
    let contact_wall = (q_wall - seam_section.center)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim contact".to_string()))?;
    let bisector = (contact_plane + contact_wall)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("opposite rim contacts".to_string()))?;
    let arc_mid = Point3::from(seam_section.center.coords + bisector * radius);
    let arc_normal = contact_plane
        .cross(&contact_wall)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim section plane".to_string()))?;
    let (seam_arc_curve, seam_arc_range) = circle_arc_between(
        seam_section.center,
        radius,
        arc_normal,
        q_plane,
        q_wall,
        arc_mid,
        tol,
    )?;

    let mut builder = BodyBuilder::new();
    let mut vertex_map: Vec<Option<VertexId>> = vec![None; body.topo().len_vertices()];
    for (index, slot) in vertex_map.iter_mut().enumerate() {
        let vertex = VertexId(index as u32);
        if vertex == start_v {
            continue;
        }
        let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
        let tolerance = body.vertex_tolerance(vertex).unwrap_or(t.linear);
        *slot = Some(builder.add_vertex_with_tolerance(point, tolerance));
    }
    let plane_vertex = builder.add_vertex_with_tolerance(q_plane, t.linear);
    let wall_vertex = builder.add_vertex_with_tolerance(q_wall, t.linear);
    let rail_plane_edge = builder
        .add_edge(
            rails[plane_side].clone(),
            (0.0, 1.0),
            plane_vertex,
            plane_vertex,
            t,
        )
        .map_err(map_build_error)?;
    let rail_wall_edge = builder
        .add_edge(
            rails[wall_side].clone(),
            (0.0, 1.0),
            wall_vertex,
            wall_vertex,
            t,
        )
        .map_err(map_build_error)?;
    let seam_arc_edge = builder
        .add_edge(seam_arc_curve, seam_arc_range, plane_vertex, wall_vertex, t)
        .map_err(map_build_error)?;

    let mut edge_map: Vec<Option<EdgeId>> = vec![None; body.topo().len_edges()];
    for (index, slot) in edge_map.iter_mut().enumerate() {
        let old_edge = EdgeId(index as u32);
        if old_edge == edge {
            continue;
        }
        let geometry = body.edge(old_edge).map_err(|_| BlendError::Missing)?;
        let old_start = body
            .topo()
            .edge_start(old_edge)
            .ok_or(BlendError::Missing)?;
        let old_end = body.topo().edge_end(old_edge).ok_or(BlendError::Missing)?;
        let old_start_point = body.point(old_start).map_err(|_| BlendError::Missing)?;
        let old_end_point = body.point(old_end).map_err(|_| BlendError::Missing)?;
        let curve_start_point = geometry
            .curve
            .point(geometry.range.0)
            .map_err(|_| BlendError::Missing)?;
        let curve_end_point = geometry
            .curve
            .point(geometry.range.1)
            .map_err(|_| BlendError::Missing)?;
        let (original_start_t, original_end_t) = if (old_start_point - curve_start_point).norm()
            <= 10.0 * tol
            && (old_end_point - curve_end_point).norm() <= 10.0 * tol
        {
            (geometry.range.0, geometry.range.1)
        } else if (old_start_point - curve_end_point).norm() <= 10.0 * tol
            && (old_end_point - curve_start_point).norm() <= 10.0 * tol
        {
            (geometry.range.1, geometry.range.0)
        } else {
            return Ok(None);
        };
        if old_edge == seam_edge {
            if old_start != start_v && old_end != start_v {
                return Ok(None);
            }
            let (seam_t, distance) =
                ocad_geom::project::curve_closest_point(&geometry.curve, seam_curve_domain, q_wall)
                    .map_err(|_| BlendError::Missing)?;
            if distance > (1.0e-5 * scale).max(100.0 * tol) {
                return Ok(None);
            }
            let new_start_t = if old_start == start_v {
                seam_t
            } else {
                original_start_t
            };
            let new_end_t = if old_end == start_v {
                seam_t
            } else {
                original_end_t
            };
            let new_start = if old_start == start_v {
                wall_vertex
            } else {
                vertex_map[old_start.0 as usize].ok_or(BlendError::Missing)?
            };
            let new_end = if old_end == start_v {
                wall_vertex
            } else {
                vertex_map[old_end.0 as usize].ok_or(BlendError::Missing)?
            };
            *slot = Some(
                builder
                    .add_edge_unchecked(
                        geometry.curve.clone(),
                        (new_start_t, new_end_t),
                        new_start,
                        new_end,
                        geometry.tolerance,
                    )
                    .map_err(map_build_error)?,
            );
            continue;
        }
        if geometry.degenerated {
            let new_start = vertex_map[old_start.0 as usize].ok_or(BlendError::Missing)?;
            *slot = Some(
                builder
                    .add_degenerated_edge(new_start, t)
                    .map_err(map_build_error)?,
            );
            continue;
        }
        let new_start = vertex_map[old_start.0 as usize].ok_or(BlendError::Missing)?;
        let new_end = vertex_map[old_end.0 as usize].ok_or(BlendError::Missing)?;
        *slot = Some(
            builder
                .add_edge_unchecked(
                    geometry.curve.clone(),
                    (original_start_t, original_end_t),
                    new_start,
                    new_end,
                    geometry.tolerance,
                )
                .map_err(map_build_error)?,
        );
    }

    let mut face_map: Vec<Option<FaceId>> = vec![None; body.topo().len_faces()];
    for (index, slot) in face_map.iter_mut().enumerate() {
        let face = FaceId(index as u32);
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let old_loops = face_loops.get(&face).ok_or(BlendError::Missing)?;
        let mut new_loops = Vec::with_capacity(old_loops.len());
        for old_loop in old_loops {
            let mut uses = Vec::with_capacity(old_loop.uses.len());
            for edge_use in &old_loop.uses {
                let mapped = if edge_use.edge == edge {
                    if face == plane_face {
                        rail_plane_edge
                    } else if face == wall_face {
                        rail_wall_edge
                    } else {
                        return Ok(None);
                    }
                } else {
                    edge_map
                        .get(edge_use.edge.0 as usize)
                        .and_then(|slot| *slot)
                        .ok_or(BlendError::Missing)?
                };
                uses.push(EdgeUse {
                    edge: mapped,
                    sense: edge_use.sense,
                });
            }
            new_loops.push(Loop { uses });
        }
        let new_face = builder
            .add_face(geometry.surface.clone(), geometry.sense, new_loops, t)
            .map_err(map_build_error)?;
        if let Some(window) = geometry.window {
            builder
                .set_face_window(new_face, Some(window))
                .map_err(map_build_error)?;
        }
        if !geometry.outer.is_empty() && geometry.outer.len() == old_loops.len() {
            let _ = builder.set_face_outer(new_face, geometry.outer.clone());
        }
        for pcurve in &geometry.pcurves {
            if pcurve.edge == edge || pcurve.edge == seam_edge {
                continue;
            }
            let Some(mapped) = edge_map.get(pcurve.edge.0 as usize).copied().flatten() else {
                continue;
            };
            builder
                .add_face_pcurve_with_sense(
                    new_face,
                    mapped,
                    pcurve.curve.clone(),
                    pcurve.range,
                    pcurve.sense,
                )
                .map_err(map_build_error)?;
        }
        *slot = Some(new_face);
    }

    let band_uses = vec![
        EdgeUse {
            edge: rail_plane_edge,
            sense: selected_sense[plane_side].flipped(),
        },
        EdgeUse {
            edge: seam_arc_edge,
            sense: Sense::Forward,
        },
        EdgeUse {
            edge: rail_wall_edge,
            sense: selected_sense[wall_side].flipped(),
        },
        EdgeUse {
            edge: seam_arc_edge,
            sense: Sense::Reversed,
        },
    ];
    let (_, du, dv) = strip_surface
        .point_and_derivatives(0.5, 0.5)
        .map_err(|_| BlendError::Missing)?;
    let positive = du
        .cross(&dv)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate strip normal".to_string()))?;
    let mid_section = &sections[STATIONS / 2];
    let contact_plane_mid = (mid_section.contacts[plane_side] - mid_section.center)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim contact".to_string()))?;
    let contact_wall_mid = (mid_section.contacts[wall_side] - mid_section.center)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate rim contact".to_string()))?;
    let radial_mid = (contact_plane_mid + contact_wall_mid)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("opposite rim contacts".to_string()))?;
    let desired_outward = if convex { radial_mid } else { -radial_mid };
    let face_sense = positive.dot(&desired_outward) >= 0.0;
    let band_face = builder
        .add_face(strip_surface, face_sense, vec![Loop { uses: band_uses }], t)
        .map_err(map_build_error)?;
    let shell_uses = body.topo().shell_faces(shell).ok_or(BlendError::Missing)?;
    let mut mapped_shell = Vec::with_capacity(shell_uses.len() + 1);
    for face_use in shell_uses {
        let mapped = face_map[face_use.face.0 as usize].ok_or(BlendError::Missing)?;
        mapped_shell.push(FaceUse {
            face: mapped,
            sense: face_use.sense,
        });
    }
    mapped_shell.push(FaceUse {
        face: band_face,
        sense: Sense::Forward,
    });
    let new_shell = builder
        .add_shell(mapped_shell, t)
        .map_err(map_build_error)?;
    if has_solid {
        builder.add_solid(new_shell).map_err(map_build_error)?;
    }
    let result = builder.build();
    if has_solid {
        validate_result_like(&result, body, t)?;
    }
    Ok(Some(result))
}

fn try_blend_developable_line(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
    allow_planar_planes: bool,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.len() != 1 || body.topo().len_solids() != 1 || body.topo().len_shells() != 1 {
        return Ok(None);
    }
    let BlendSpec::Fillet { radius } = spec else {
        return Ok(None);
    };
    let Some(&edge) = selected.iter().next() else {
        return Ok(None);
    };
    let solid = body.solid(SolidId(0)).map_err(|_| BlendError::Missing)?;
    if !solid.voids.is_empty() {
        return Ok(None);
    }
    let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
    if geometry.degenerated {
        return Ok(None);
    }
    let Curve3::Line(line) = &geometry.curve else {
        return Ok(None);
    };
    if !radius.is_finite() || radius <= 0.0 {
        return Ok(None);
    }
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let start_v = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
    let end_v = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
    if start_v == end_v {
        return Ok(None);
    }
    let p0 = body.point(start_v).map_err(|_| BlendError::Missing)?;
    let p1 = body.point(end_v).map_err(|_| BlendError::Missing)?;
    let length = (p1 - p0).norm();
    if !length.is_finite() || length <= tol {
        return Ok(None);
    }
    let edge_t = (p1 - p0) / length;
    let mid = Point3::from(0.5 * (p0.coords + p1.coords));
    if (line.point(geometry.range.0) - p0).norm() > 10.0 * tol
        && (line.point(geometry.range.0) - p1).norm() > 10.0 * tol
    {
        return Ok(None);
    }
    let shell_faces = body
        .solid_faces(SolidId(0))
        .map_err(|_| BlendError::Missing)?;
    let mut edge_faces: BTreeMap<EdgeId, Vec<FaceId>> = BTreeMap::new();
    let mut face_loops: BTreeMap<FaceId, Vec<Loop>> = BTreeMap::new();
    for use_ in shell_faces {
        let loops = body
            .topo()
            .face_loops(use_.face)
            .ok_or(BlendError::Missing)?
            .to_vec();
        for loop_ in &loops {
            for edge_use in &loop_.uses {
                edge_faces.entry(edge_use.edge).or_default().push(use_.face);
            }
        }
        face_loops.insert(use_.face, loops);
    }
    let adjacent = edge_faces.get(&edge).cloned().unwrap_or_default();
    if adjacent.len() != 2 || adjacent[0] == adjacent[1] {
        return Ok(None);
    }
    let info0 = developable_face_info(body, adjacent[0], edge, edge_t, mid, tol)?;
    let info1 = developable_face_info(body, adjacent[1], edge, edge_t, mid, tol)?;
    let (Some(info0), Some(info1)) = (info0, info1) else {
        return Ok(None);
    };
    if !allow_planar_planes
        && matches!(info0.kind, DevelopableLineFace::Plane { .. })
        && matches!(info1.kind, DevelopableLineFace::Plane { .. })
    {
        let all_planar = shell_faces.iter().all(|use_| {
            body.face(use_.face)
                .is_ok_and(|geometry| matches!(geometry.surface, Surface::Plane(_)))
        });
        if all_planar {
            return Ok(None);
        }
    }

    let c1 = info1.outward.dot(&info0.interior);
    let c2 = info0.outward.dot(&info1.interior);
    let convex = if c1 < -1.0e-6 && c2 < -1.0e-6 {
        true
    } else if c1 > 1.0e-6 && c2 > 1.0e-6 {
        false
    } else {
        return Ok(None);
    };
    let k = if convex { -radius } else { radius };
    let faces = [info0, info1];
    let (center_offset, rails) = solve_developable_center(edge_t, &faces, k, p0, tol)?;
    for (index, info) in faces.iter().enumerate() {
        if rails[index].dot(&info.interior) < -10.0 * tol {
            return Err(BlendError::InvalidInput(
                "the blend contact falls outside a face".to_string(),
            ));
        }
    }
    let endpoints = [(start_v, p0, 0usize), (end_v, p1, 1usize)];
    let mut trim_map: BTreeMap<EdgeId, TrimmedLineEdge> = BTreeMap::new();
    let mut collapsed_edges: BTreeSet<EdgeId> = BTreeSet::new();
    let mut third_faces = [None; 2];
    let mut third_planes: [Option<(Vector3<f64>, Point3<f64>)>; 2] = [None; 2];
    let mut contact_points: [[Option<Point3<f64>>; 2]; 2] = [[None; 2]; 2];
    let mut contact_kinds: [[TrihedralCornerContactKind; 2]; 2] =
        [[TrihedralCornerContactKind::Trimmed; 2]; 2];
    let mut side_edges: [[Option<EdgeId>; 2]; 2] = [[None; 2]; 2];
    let mut new_contact_vertices: [[Option<VertexId>; 2]; 2] = [[None; 2]; 2];
    for &(vertex, _point, end_index) in &endpoints {
        let incident_edges_all = body
            .topo()
            .vertex_edges(vertex)
            .ok_or(BlendError::Missing)?;
        let incident_edges: Vec<EdgeId> = incident_edges_all
            .iter()
            .copied()
            .filter(|&e| {
                let closed = body.topo().edge_start(e) == body.topo().edge_end(e);
                !closed
                    && body
                        .edge(e)
                        .map(|geometry| !geometry.degenerated)
                        .unwrap_or(false)
            })
            .collect();
        if !incident_edges.contains(&edge) || incident_edges.len() != 3 {
            return Ok(None);
        }
        let mut incident_faces = BTreeSet::new();
        for &e in &incident_edges {
            if let Some(fs) = edge_faces.get(&e) {
                for &f in fs {
                    incident_faces.insert(f);
                }
            }
        }
        if incident_faces.len() != 3
            || !incident_faces.contains(&adjacent[0])
            || !incident_faces.contains(&adjacent[1])
        {
            return Ok(None);
        }
        let Some(&third) = incident_faces
            .iter()
            .find(|&&f| f != adjacent[0] && f != adjacent[1])
        else {
            return Ok(None);
        };
        let third_geometry = body.face(third).map_err(|_| BlendError::Missing)?;
        let plane = surface_plane(&third_geometry.surface);
        let (third_normal, third_denom) = if let Some(plane) = &plane {
            let normal = plane
                .normal()
                .try_normalize(1.0e-9)
                .ok_or_else(|| BlendError::Degenerate("degenerate cap normal".to_string()))?;
            let denom = normal.dot(&edge_t);
            if denom.abs() <= 1.0e-9 {
                return Ok(None);
            }
            (Some(normal), denom)
        } else {
            (None, 0.0)
        };
        third_faces[end_index] = Some(third);
        let vertex_point = body.point(vertex).map_err(|_| BlendError::Missing)?;
        third_planes[end_index] = third_normal.map(|normal| (normal, vertex_point));
        for &e in &incident_edges {
            if e == edge {
                continue;
            }
            let Some(fs) = edge_faces.get(&e) else {
                return Ok(None);
            };
            if !fs.contains(&third) {
                return Ok(None);
            }
            let face_index = if fs.contains(&adjacent[0]) {
                Some(0usize)
            } else if fs.contains(&adjacent[1]) {
                Some(1usize)
            } else {
                None
            };
            let Some(face_index) = face_index else {
                return Ok(None);
            };
            if fs.iter().any(|&f| f != third && f != adjacent[face_index]) {
                return Ok(None);
            }
            let edge_geometry = body.edge(e).map_err(|_| BlendError::Missing)?;
            if edge_geometry.degenerated {
                return Ok(None);
            }
            let curve_start_pt = edge_geometry
                .curve
                .point(edge_geometry.range.0)
                .map_err(|_| BlendError::Missing)?;
            let curve_end_pt = edge_geometry
                .curve
                .point(edge_geometry.range.1)
                .map_err(|_| BlendError::Missing)?;
            let (old_t, other_t) = if (vertex_point - curve_start_pt).norm() <= 10.0 * tol {
                (edge_geometry.range.0, edge_geometry.range.1)
            } else if (vertex_point - curve_end_pt).norm() <= 10.0 * tol {
                (edge_geometry.range.1, edge_geometry.range.0)
            } else {
                return Ok(None);
            };
            let contact_point = if let Some(normal) = third_normal {
                let lambda = -rails[face_index].dot(&normal) / third_denom;
                Point3::from(vertex_point.coords + rails[face_index] + edge_t * lambda)
            } else {
                let rail_origin = Point3::from(p0.coords + rails[face_index]);
                let Some((_, point)) = rail_edge_contact(
                    &edge_geometry.curve,
                    old_t,
                    other_t,
                    rail_origin,
                    edge_t,
                    tol,
                ) else {
                    return Ok(None);
                };
                point
            };
            contact_points[end_index][face_index] = Some(contact_point);
            side_edges[end_index][face_index] = Some(e);
            let far_endpoint = if body.topo().edge_start(e) == Some(vertex) {
                body.topo().edge_end(e)
            } else if body.topo().edge_end(e) == Some(vertex) {
                body.topo().edge_start(e)
            } else {
                None
            };
            let collapsed = far_endpoint.is_some_and(|far| {
                let far_param_point = edge_geometry.curve.point(other_t).unwrap_or(curve_end_pt);
                let far_vertex_point = body.point(far).unwrap_or(far_param_point);
                (contact_point - far_param_point).norm() <= 10.0 * tol
                    && (contact_point - far_vertex_point).norm() <= 10.0 * tol
            });
            if collapsed {
                collapsed_edges.insert(e);
                continue;
            }
            let trimmed =
                trimmed_edge_parameter(&edge_geometry.curve, old_t, other_t, contact_point, tol);
            let Some(new_t) = trimmed else {
                if edge_contact_extends_curve(
                    &edge_geometry.curve,
                    old_t,
                    other_t,
                    contact_point,
                    tol,
                ) {
                    contact_kinds[end_index][face_index] = TrihedralCornerContactKind::Extended;
                    continue;
                }
                return Err(BlendError::InvalidInput(
                    "the blend contact leaves the adjacent edge".to_string(),
                ));
            };
            let entry = trim_map.entry(e).or_insert(TrimmedLineEdge {
                face_index,
                params: [None; 2],
            });
            if entry.face_index != face_index || entry.params[end_index].is_some() {
                return Ok(None);
            }
            entry.params[end_index] = Some(new_t);
        }
    }
    let ([Some(contact_00), Some(contact_01)], [Some(contact_10), Some(contact_11)]) =
        (contact_points[0], contact_points[1])
    else {
        return Ok(None);
    };
    let cap0 = center_offset;
    let c0_line = Point3::from(p0.coords + cap0);
    let d1 = (rails[0] - cap0)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate first rail".to_string()))?;
    let d2 = (rails[1] - cap0)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate second rail".to_string()))?;
    let r1_len = (rails[0] - cap0).norm();
    let r2_len = (rails[1] - cap0).norm();
    if (r1_len - radius).abs() > 10.0 * tol || (r2_len - radius).abs() > 10.0 * tol {
        return Err(BlendError::Degenerate(
            "blend rail is off the rolling ball".to_string(),
        ));
    }
    let y_cyl = edge_t
        .cross(&d1)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate fillet frame".to_string()))?;
    let mut y_arc = y_cyl;
    let mut sin = d2.dot(&y_arc);
    let cos = d2.dot(&d1);
    let mut angle = ocad_math::deterministic::atan2(sin, cos);
    if angle < -tol {
        y_arc = -y_arc;
        sin = -sin;
        angle = ocad_math::deterministic::atan2(sin, cos);
    }
    if !angle.is_finite() || angle <= tol || angle >= std::f64::consts::PI - tol {
        return Err(BlendError::Degenerate(
            "degenerate fillet section angle".to_string(),
        ));
    }
    let arc_in_surface = if y_arc.dot(&y_cyl) > 0.0 { 1.0 } else { -1.0 };
    let mut builder = BodyBuilder::new();
    let keeps_start = contact_kinds[0].contains(&TrihedralCornerContactKind::Extended);
    let keeps_end = contact_kinds[1].contains(&TrihedralCornerContactKind::Extended);
    let mut vertex_map: Vec<Option<VertexId>> = vec![None; body.topo().len_vertices()];
    for (i, slot) in vertex_map.iter_mut().enumerate() {
        let vertex = VertexId(i as u32);
        if (vertex == start_v && !keeps_start) || (vertex == end_v && !keeps_end) {
            continue;
        }
        let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
        let vtol = body.vertex_tolerance(vertex).unwrap_or(t.linear);
        *slot = Some(builder.add_vertex_with_tolerance(point, vtol));
    }
    let contacts = [[contact_00, contact_01], [contact_10, contact_11]];
    for (end_index, pair) in contacts.iter().enumerate() {
        for (face_index, &contact) in pair.iter().enumerate() {
            let mut reused = None;
            for vertex_index in 0..body.topo().len_vertices() {
                let vertex = VertexId(vertex_index as u32);
                if (vertex == start_v && !keeps_start) || (vertex == end_v && !keeps_end) {
                    continue;
                }
                let Ok(point) = body.point(vertex) else {
                    continue;
                };
                if (point - contact).norm() <= 10.0 * tol
                    && let Some(&Some(mapped)) = vertex_map.get(vertex_index)
                {
                    reused = Some(mapped);
                    break;
                }
            }
            let mapped =
                reused.unwrap_or_else(|| builder.add_vertex_with_tolerance(contact, t.linear));
            new_contact_vertices[end_index][face_index] = Some(mapped);
        }
    }
    let p10 = new_contact_vertices[0][0].ok_or(BlendError::Missing)?;
    let p20 = new_contact_vertices[0][1].ok_or(BlendError::Missing)?;
    let p11 = new_contact_vertices[1][0].ok_or(BlendError::Missing)?;
    let p21 = new_contact_vertices[1][1].ok_or(BlendError::Missing)?;
    let mut extension_edges: [[Option<EdgeId>; 2]; 2] = [[None; 2]; 2];
    for end_index in 0..2 {
        if !contact_kinds[end_index].contains(&TrihedralCornerContactKind::Extended) {
            continue;
        }
        let old_vertex = if end_index == 0 { start_v } else { end_v };
        let old_point = body.point(old_vertex).map_err(|_| BlendError::Missing)?;
        let mapped_old = vertex_map[old_vertex.0 as usize].ok_or(BlendError::Missing)?;
        for face_index in 0..2 {
            if contact_kinds[end_index][face_index] != TrihedralCornerContactKind::Extended {
                continue;
            }
            let contact_point = contact_points[end_index][face_index].ok_or(BlendError::Missing)?;
            let incident = side_edges[end_index][face_index].ok_or(BlendError::Missing)?;
            let incident_geometry = body.edge(incident).map_err(|_| BlendError::Missing)?;
            let curve_start_pt = incident_geometry
                .curve
                .point(incident_geometry.range.0)
                .map_err(|_| BlendError::Missing)?;
            let curve_end_pt = incident_geometry
                .curve
                .point(incident_geometry.range.1)
                .map_err(|_| BlendError::Missing)?;
            let (start_t, other_t) = if (old_point - curve_start_pt).norm() <= 10.0 * tol {
                (incident_geometry.range.0, incident_geometry.range.1)
            } else if (old_point - curve_end_pt).norm() <= 10.0 * tol {
                (incident_geometry.range.1, incident_geometry.range.0)
            } else {
                return Ok(None);
            };
            let Some((curve, range)) = extension_edge_curve(
                &incident_geometry.curve,
                old_point,
                contact_point,
                start_t,
                other_t,
                tol,
            ) else {
                return Ok(None);
            };
            extension_edges[end_index][face_index] = Some(
                builder
                    .add_edge(
                        curve,
                        range,
                        mapped_old,
                        new_contact_vertices[end_index][face_index].ok_or(BlendError::Missing)?,
                        t,
                    )
                    .map_err(map_build_error)?,
            );
        }
    }
    let mut edge_map: Vec<Option<EdgeId>> = vec![None; body.topo().len_edges()];
    for (i, slot) in edge_map.iter_mut().enumerate() {
        let old_edge = EdgeId(i as u32);
        if old_edge == edge {
            continue;
        }
        if collapsed_edges.contains(&old_edge) {
            continue;
        }
        let geometry = body.edge(old_edge).map_err(|_| BlendError::Missing)?;
        if let Some(trimmed) = trim_map.get(&old_edge) {
            let old_start = body
                .topo()
                .edge_start(old_edge)
                .ok_or(BlendError::Missing)?;
            let old_end = body.topo().edge_end(old_edge).ok_or(BlendError::Missing)?;
            let old_start_point = body.point(old_start).map_err(|_| BlendError::Missing)?;
            let old_end_point = body.point(old_end).map_err(|_| BlendError::Missing)?;
            let curve_start_pt = geometry
                .curve
                .point(geometry.range.0)
                .map_err(|_| BlendError::Missing)?;
            let curve_end_pt = geometry
                .curve
                .point(geometry.range.1)
                .map_err(|_| BlendError::Missing)?;
            let (original_start_t, original_end_t) = if (old_start_point - curve_start_pt).norm()
                <= 10.0 * tol
                && (old_end_point - curve_end_pt).norm() <= 10.0 * tol
            {
                (geometry.range.0, geometry.range.1)
            } else if (old_start_point - curve_end_pt).norm() <= 10.0 * tol
                && (old_end_point - curve_start_pt).norm() <= 10.0 * tol
            {
                (geometry.range.1, geometry.range.0)
            } else {
                return Ok(None);
            };
            let start_end_index = if old_start == start_v {
                Some(0usize)
            } else if old_start == end_v {
                Some(1usize)
            } else {
                None
            };
            let end_end_index = if old_end == start_v {
                Some(0usize)
            } else if old_end == end_v {
                Some(1usize)
            } else {
                None
            };
            let start_trim = start_end_index
                .and_then(|index| trimmed.params[index].map(|parameter| (parameter, index)));
            let end_trim = end_end_index
                .and_then(|index| trimmed.params[index].map(|parameter| (parameter, index)));
            let new_start_t = start_trim
                .map(|(parameter, _)| parameter)
                .unwrap_or(original_start_t);
            let new_end_t = end_trim
                .map(|(parameter, _)| parameter)
                .unwrap_or(original_end_t);
            let new_start = if let Some((_, index)) = start_trim {
                new_contact_vertices[index][trimmed.face_index].ok_or(BlendError::Missing)?
            } else {
                vertex_map[old_start.0 as usize].ok_or(BlendError::Missing)?
            };
            let new_end = if let Some((_, index)) = end_trim {
                new_contact_vertices[index][trimmed.face_index].ok_or(BlendError::Missing)?
            } else {
                vertex_map[old_end.0 as usize].ok_or(BlendError::Missing)?
            };
            let new_edge = builder
                .add_edge_unchecked(
                    geometry.curve.clone(),
                    (new_start_t, new_end_t),
                    new_start,
                    new_end,
                    geometry.tolerance,
                )
                .map_err(map_build_error)?;
            *slot = Some(new_edge);
            continue;
        }
        let old_start = body
            .topo()
            .edge_start(old_edge)
            .ok_or(BlendError::Missing)?;
        let old_end = body.topo().edge_end(old_edge).ok_or(BlendError::Missing)?;
        if (geometry.degenerated || old_start == old_end)
            && (old_start == start_v || old_start == end_v)
        {
            collapsed_edges.insert(old_edge);
            continue;
        }
        let new_start = vertex_map[old_start.0 as usize].ok_or(BlendError::Missing)?;
        let new_end = vertex_map[old_end.0 as usize].ok_or(BlendError::Missing)?;
        let new_edge = if geometry.degenerated {
            builder
                .add_degenerated_edge(new_start, t)
                .map_err(map_build_error)?
        } else {
            builder
                .add_edge_unchecked(
                    geometry.curve.clone(),
                    geometry.range,
                    new_start,
                    new_end,
                    geometry.tolerance,
                )
                .map_err(map_build_error)?
        };
        *slot = Some(new_edge);
    }
    let rail_line = |from: Point3<f64>, to: Point3<f64>| -> Result<(Line3, f64), BlendError> {
        let delta = to - from;
        let len = delta.norm();
        if !len.is_finite() || len <= tol {
            return Err(BlendError::Degenerate(
                "degenerate blend rail line".to_string(),
            ));
        }
        let line = Line3::try_new(from, delta / len)
            .map_err(|_| BlendError::Degenerate("degenerate blend rail line".to_string()))?;
        Ok((line, len))
    };
    let (line1, len1) = rail_line(contact_00, contact_10)?;
    let rail1_edge = builder
        .add_edge(Curve3::Line(line1), (0.0, len1), p10, p11, t)
        .map_err(map_build_error)?;
    let (line2, len2) = rail_line(contact_01, contact_11)?;
    let rail2_edge = builder
        .add_edge(Curve3::Line(line2), (0.0, len2), p20, p21, t)
        .map_err(map_build_error)?;
    let mut end_arc = |end_index: usize,
                       contact_a: Point3<f64>,
                       contact_b: Point3<f64>,
                       start_vertex: VertexId,
                       end_vertex: VertexId|
     -> Result<EdgeId, BlendError> {
        let (curve, range) = if let Some((normal, origin)) = third_planes[end_index] {
            cylinder_plane_arc(
                c0_line, edge_t, radius, normal, origin, contact_a, contact_b, origin, tol,
            )?
        } else {
            let face = third_faces[end_index].ok_or(BlendError::Missing)?;
            let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
            if matches!(&geometry.surface, Surface::Extrusion(_)) {
                extrusion_cylinder_arc(
                    c0_line,
                    edge_t,
                    radius,
                    d1,
                    y_arc,
                    angle,
                    contact_a,
                    contact_b,
                    &geometry.surface,
                    tol,
                )?
            } else {
                cylinder_surface_arc(
                    c0_line,
                    edge_t,
                    radius,
                    d1,
                    y_arc,
                    angle,
                    contact_a,
                    contact_b,
                    &geometry.surface,
                    tol,
                )?
            }
        };
        builder
            .add_edge(curve, range, start_vertex, end_vertex, t)
            .map_err(map_build_error)
    };
    let arc0_edge = end_arc(0, contact_00, contact_01, p10, p20)?;
    let arc1_edge = end_arc(1, contact_10, contact_11, p11, p21)?;
    let use_ = |edge: EdgeId, forward: bool| EdgeUse {
        edge,
        sense: if forward {
            Sense::Forward
        } else {
            Sense::Reversed
        },
    };
    let mut face_map: Vec<Option<FaceId>> = vec![None; body.topo().len_faces()];
    for (i, slot) in face_map.iter_mut().enumerate() {
        let face = FaceId(i as u32);
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let old_loops = face_loops.get(&face).ok_or(BlendError::Missing)?;
        let mut new_loops = Vec::with_capacity(old_loops.len());
        for old_loop in old_loops {
            let n_uses = old_loop.uses.len();
            let mut mapped_uses: Vec<Option<EdgeUse>> = Vec::with_capacity(n_uses);
            for edge_use in &old_loop.uses {
                if collapsed_edges.contains(&edge_use.edge) {
                    mapped_uses.push(None);
                    continue;
                }
                let mapped_edge = if edge_use.edge == edge {
                    if face == adjacent[0] {
                        rail1_edge
                    } else if face == adjacent[1] {
                        rail2_edge
                    } else {
                        return Ok(None);
                    }
                } else {
                    edge_map
                        .get(edge_use.edge.0 as usize)
                        .and_then(|entry| *entry)
                        .ok_or(BlendError::Missing)?
                };
                mapped_uses.push(Some(EdgeUse {
                    edge: mapped_edge,
                    sense: edge_use.sense,
                }));
            }
            let mut insertions: Vec<(usize, EdgeId, Sense)> = Vec::new();
            let face_side = if face == adjacent[0] {
                Some(0usize)
            } else if face == adjacent[1] {
                Some(1usize)
            } else {
                None
            };
            if let Some(side) = face_side {
                for end_index in 0..2 {
                    if contact_kinds[end_index][side] != TrihedralCornerContactKind::Extended {
                        continue;
                    }
                    let old_vertex = if end_index == 0 { start_v } else { end_v };
                    let extension = extension_edges[end_index][side].ok_or(BlendError::Missing)?;
                    for index in 0..n_uses {
                        let edge_use = &old_loop.uses[index];
                        if edge_use.edge != edge {
                            continue;
                        }
                        let edge_start = body.topo().edge_start(edge);
                        let edge_end = body.topo().edge_end(edge);
                        let (directed_start, directed_end) = if edge_use.sense.is_forward() {
                            (edge_start, edge_end)
                        } else {
                            (edge_end, edge_start)
                        };
                        if directed_end == Some(old_vertex) {
                            insertions.push((index, extension, Sense::Reversed));
                        } else if directed_start == Some(old_vertex) {
                            let at = (index + n_uses - 1) % n_uses;
                            insertions.push((at, extension, Sense::Forward));
                        } else {
                            return Ok(None);
                        }
                    }
                }
            }
            for (end_index, third) in third_faces.iter().enumerate() {
                let Some(third) = third else {
                    continue;
                };
                if *third != face {
                    continue;
                }
                let v = if end_index == 0 { start_v } else { end_v };
                for index in 0..n_uses {
                    let edge_use = &old_loop.uses[index];
                    if collapsed_edges.contains(&edge_use.edge) {
                        continue;
                    }
                    let next_use = &old_loop.uses[(index + 1) % n_uses];
                    let edge_end = body.topo().edge_end(edge_use.edge);
                    let edge_start = body.topo().edge_start(edge_use.edge);
                    let directed_end = if edge_use.sense.is_forward() {
                        edge_end
                    } else {
                        edge_start
                    };
                    let next_start = body.topo().edge_start(next_use.edge);
                    let next_end = body.topo().edge_end(next_use.edge);
                    let next_directed_start = if next_use.sense.is_forward() {
                        next_start
                    } else {
                        next_end
                    };
                    if directed_end != Some(v) || next_directed_start != Some(v) {
                        continue;
                    }
                    let side_of = |candidate: EdgeId| -> Option<usize> {
                        let faces = edge_faces.get(&candidate)?;
                        if !faces.contains(third) {
                            return None;
                        }
                        if faces.contains(&adjacent[0]) && !faces.contains(&adjacent[1]) {
                            Some(0)
                        } else if faces.contains(&adjacent[1]) && !faces.contains(&adjacent[0]) {
                            Some(1)
                        } else {
                            None
                        }
                    };
                    let side_prev = side_of(edge_use.edge).or_else(|| {
                        trim_map
                            .get(&edge_use.edge)
                            .map(|trimmed| trimmed.face_index)
                    });
                    let Some(side_prev) = side_prev else {
                        return Ok(None);
                    };
                    let side_next = side_of(next_use.edge);
                    if side_next == Some(side_prev) {
                        return Ok(None);
                    }
                    if contact_kinds[end_index][side_prev] == TrihedralCornerContactKind::Trimmed {
                        let Some(trimmed) = trim_map.get(&edge_use.edge) else {
                            return Ok(None);
                        };
                        if trimmed.params[end_index].is_none() {
                            return Ok(None);
                        }
                    }
                    if let Some(side_next) = side_next {
                        if !collapsed_edges.contains(&next_use.edge)
                            && contact_kinds[end_index][side_next]
                                == TrihedralCornerContactKind::Trimmed
                        {
                            let Some(trimmed) = trim_map.get(&next_use.edge) else {
                                return Ok(None);
                            };
                            if trimmed.params[end_index].is_none() {
                                return Ok(None);
                            }
                        }
                    }
                    let arc_edge = if end_index == 0 { arc0_edge } else { arc1_edge };
                    if contact_kinds[end_index][side_prev] == TrihedralCornerContactKind::Extended {
                        let extension =
                            extension_edges[end_index][side_prev].ok_or(BlendError::Missing)?;
                        insertions.push((index, extension, Sense::Forward));
                    }
                    let sense = if side_prev == 0 {
                        Sense::Forward
                    } else {
                        Sense::Reversed
                    };
                    insertions.push((index, arc_edge, sense));
                    if let Some(side_next) = side_next {
                        if contact_kinds[end_index][side_next]
                            == TrihedralCornerContactKind::Extended
                        {
                            let extension =
                                extension_edges[end_index][side_next].ok_or(BlendError::Missing)?;
                            insertions.push((index, extension, Sense::Reversed));
                        }
                    }
                }
            }
            let mut uses = Vec::with_capacity(n_uses + insertions.len());
            for (index, edge_use) in mapped_uses.into_iter().enumerate() {
                if let Some(edge_use) = edge_use {
                    uses.push(edge_use);
                }
                for &(at, inserted_edge, sense) in &insertions {
                    if at == index {
                        uses.push(EdgeUse {
                            edge: inserted_edge,
                            sense,
                        });
                    }
                }
            }
            new_loops.push(Loop { uses });
        }
        let new_face = builder
            .add_face(geometry.surface.clone(), geometry.sense, new_loops, t)
            .map_err(map_build_error)?;
        if let Some(window) = geometry.window {
            builder
                .set_face_window(new_face, Some(window))
                .map_err(map_build_error)?;
        }
        if !geometry.outer.is_empty() && geometry.outer.len() == old_loops.len() {
            let _ = builder.set_face_outer(new_face, geometry.outer.clone());
        }
        for pcurve in &geometry.pcurves {
            let old_edge = pcurve.edge;
            if old_edge == edge
                || collapsed_edges.contains(&old_edge)
                || trim_map.contains_key(&old_edge)
            {
                continue;
            }
            let Some(mapped) = edge_map.get(old_edge.0 as usize).copied().flatten() else {
                continue;
            };
            builder
                .add_face_pcurve_with_sense(
                    new_face,
                    mapped,
                    pcurve.curve.clone(),
                    pcurve.range,
                    pcurve.sense,
                )
                .map_err(map_build_error)?;
        }
        *slot = Some(new_face);
    }
    let cylinder = Cylinder::try_new(c0_line, edge_t, d1, y_cyl, radius)
        .map_err(|_| BlendError::Degenerate("degenerate blend cylinder".to_string()))?;
    let mut loop_uses = vec![
        use_(rail1_edge, true),
        use_(arc1_edge, true),
        use_(rail2_edge, false),
        use_(arc0_edge, false),
    ];
    let desired_positive = convex;
    let current_positive = arc_in_surface < 0.0;
    if desired_positive != current_positive {
        loop_uses.reverse();
        for edge_use in &mut loop_uses {
            edge_use.sense = edge_use.sense.flipped();
        }
    }
    let blend_face = builder
        .add_face(
            Surface::Cylinder(cylinder),
            convex,
            vec![Loop { uses: loop_uses }],
            t,
        )
        .map_err(map_build_error)?;
    let shell_uses = body
        .topo()
        .shell_faces(solid.shell)
        .ok_or(BlendError::Missing)?;
    let mut mapped_shell = Vec::with_capacity(shell_uses.len() + 1);
    for use_ in shell_uses {
        let mapped = face_map[use_.face.0 as usize].ok_or(BlendError::Missing)?;
        mapped_shell.push(FaceUse {
            face: mapped,
            sense: use_.sense,
        });
    }
    mapped_shell.push(FaceUse {
        face: blend_face,
        sense: Sense::Forward,
    });
    let new_shell = builder
        .add_shell(mapped_shell, t)
        .map_err(map_build_error)?;
    builder.add_solid(new_shell).map_err(map_build_error)?;
    let result = builder.build();
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

fn blend_planar(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    t: &Tolerances,
) -> Result<Body, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.is_empty() {
        return Err(BlendError::InvalidInput(
            "no edges selected for the blend".to_string(),
        ));
    }
    if body.topo().len_solids() != 1 {
        return Err(BlendError::Unsupported(
            "the first slice blends one solid".to_string(),
        ));
    }
    let solid = body.solid(SolidId(0)).map_err(|_| BlendError::Missing)?;
    if !solid.voids.is_empty() {
        return Err(BlendError::Unsupported(
            "solids with voids are not blended yet".to_string(),
        ));
    }
    let shell_faces = body
        .solid_faces(SolidId(0))
        .map_err(|_| BlendError::Missing)?;
    let scale = scale_of(body);
    let tol = match_tol(t, scale);

    // Collect planar faces and every straight-edged loop on each.
    let mut faces = BTreeMap::new();
    let mut face_order = Vec::new();
    let mut edge_faces: BTreeMap<EdgeId, Vec<FaceId>> = BTreeMap::new();
    let mut face_vertex_edges: BTreeMap<(FaceId, VertexId), (EdgeId, EdgeId)> = BTreeMap::new();
    for use_ in shell_faces {
        let geometry = body.face(use_.face).map_err(|_| BlendError::Missing)?;
        let surface = geometry.surface.clone();
        let Surface::Plane(_plane) = &surface else {
            return Err(BlendError::Unsupported(
                "the first slice blends planar faces only".to_string(),
            ));
        };
        let loops = body
            .topo()
            .face_loops(use_.face)
            .ok_or(BlendError::Missing)?;
        if loops.is_empty() {
            return Err(BlendError::Unsupported(
                "a face with no loop cannot be blended".to_string(),
            ));
        }
        let outer: Vec<bool> = if geometry.outer.len() == loops.len() {
            geometry.outer.clone()
        } else {
            (0..loops.len()).map(|index| index == 0).collect()
        };
        let outer_index = outer.iter().position(|&flag| flag).unwrap_or(0);
        let mut polygons = Vec::with_capacity(loops.len());
        let mut seen_vertices = BTreeSet::new();
        for loop_ in loops {
            if loop_.uses.is_empty() {
                return Err(BlendError::Unsupported(
                    "a face with an empty loop cannot be blended".to_string(),
                ));
            }
            let mut polygon = Vec::with_capacity(loop_.uses.len());
            let n_uses = loop_.uses.len();
            for (index, edge_use) in loop_.uses.iter().enumerate() {
                let edge = edge_use.edge;
                let start = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
                let end = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
                let (vs, ve) = directed_vertices(start, end, edge_use.sense);
                let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
                if !matches!(geometry.curve, Curve3::Line(_)) {
                    return Err(BlendError::Unsupported(
                        "the first slice blends straight edges only".to_string(),
                    ));
                }
                polygon.push(body.point(vs).map_err(|_| BlendError::Missing)?);
                edge_faces.entry(edge).or_default().push(use_.face);
                if !seen_vertices.insert(vs) {
                    return Err(BlendError::Unsupported(
                        "faces whose loop visits a vertex twice are not blended yet".to_string(),
                    ));
                }
                let next_use = &loop_.uses[(index + 1) % n_uses];
                let next_start = body
                    .topo()
                    .edge_start(next_use.edge)
                    .ok_or(BlendError::Missing)?;
                let next_end = body
                    .topo()
                    .edge_end(next_use.edge)
                    .ok_or(BlendError::Missing)?;
                let (nvs, _) = directed_vertices(next_start, next_end, next_use.sense);
                if nvs != ve {
                    return Err(BlendError::InvalidInput(
                        "a face loop is not a connected chain".to_string(),
                    ));
                }
                if face_vertex_edges
                    .insert((use_.face, ve), (edge, next_use.edge))
                    .is_some()
                {
                    return Err(BlendError::Unsupported(
                        "a face with a repeated corner is not blended yet".to_string(),
                    ));
                }
            }
            polygons.push(polygon);
        }
        // The stored loop direction is the boundary orientation around the
        // face's outward side; its Newell normal is the outward normal.
        let polygon = &polygons[outer_index];
        let mut area_vec = Vector3::zeros();
        if let Some(&p0) = polygon.first() {
            for i in 0..polygon.len() {
                let a = polygon[i] - p0;
                let b = polygon[(i + 1) % polygon.len()] - p0;
                area_vec += a.cross(&b);
            }
        }
        let normal = area_vec
            .try_normalize(1.0e-12)
            .ok_or_else(|| BlendError::Degenerate("a planar face loop has no area".to_string()))?;
        faces.insert(
            use_.face,
            FaceRec {
                surface,
                normal,
                sense: geometry.sense,
                window: geometry.window,
                loops: loops.to_vec(),
                polygons,
                outer,
            },
        );
        face_order.push(use_.face);
    }
    face_order.sort();
    if faces.len() < 4 {
        return Err(BlendError::Unsupported(
            "the first slice needs a closed planar solid".to_string(),
        ));
    }
    for (edge, list) in &edge_faces {
        if list.len() != 2 || list[0] == list[1] {
            return Err(BlendError::Unsupported(
                "every edge must join exactly two faces".to_string(),
            ));
        }
        let _ = edge;
    }
    // Check every edge of the body is used and straight (closed shell).
    for i in 0..body.topo().len_edges() {
        let edge = EdgeId(i as u32);
        if !edge_faces.contains_key(&edge) {
            return Err(BlendError::Unsupported(
                "loose edges are not blended yet".to_string(),
            ));
        }
    }

    let mut edge_recs = BTreeMap::new();
    for i in 0..body.topo().len_edges() {
        let edge = EdgeId(i as u32);
        let start = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
        let end = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
        let p0 = body.point(start).map_err(|_| BlendError::Missing)?;
        let p1 = body.point(end).map_err(|_| BlendError::Missing)?;
        let delta = p1 - p0;
        let length = delta.norm();
        if length <= t.linear || !length.is_finite() {
            return Err(BlendError::Degenerate(
                "an edge of the body has zero length".to_string(),
            ));
        }
        let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
        if !matches!(geometry.curve, Curve3::Line(_)) {
            return Err(BlendError::Unsupported(
                "the first slice blends straight edges only".to_string(),
            ));
        }
        let mut list = edge_faces.get(&edge).cloned().ok_or(BlendError::Missing)?;
        list.sort();
        edge_recs.insert(
            edge,
            EdgeRec {
                id: edge,
                start,
                end,
                p0,
                dir: delta / length,
                length,
                faces: list,
            },
        );
    }

    for &edge in &selected {
        if !edge_recs.contains_key(&edge) {
            return Err(BlendError::Missing);
        }
    }

    // Solve every selected edge's section geometry.
    let mut blends: BTreeMap<EdgeId, EdgeBlend> = BTreeMap::new();
    for &edge in &selected {
        let rec = edge_recs.get(&edge).ok_or(BlendError::Missing)?;
        let faces_pair: [FaceId; 2] = [rec.faces[0], rec.faces[1]];
        let mut normals = [Vector3::zeros(); 2];
        let mut dirs = [Vector3::zeros(); 2];
        for (side, &face) in faces_pair.iter().enumerate() {
            let frec = faces.get(&face).ok_or(BlendError::Missing)?;
            normals[side] = frec.normal;
            dirs[side] = face_interior_dir(frec, rec, t, tol)?;
        }
        let c0 = dirs[0].dot(&normals[1]);
        let c1 = dirs[1].dot(&normals[0]);
        let convex = if c0 < -t.angular && c1 < -t.angular {
            true
        } else if c0 > t.angular && c1 > t.angular {
            false
        } else {
            return Err(BlendError::Unsupported(
                "tangent or near-tangent face pair is not blended yet".to_string(),
            ));
        };
        let dot = dirs[0].dot(&dirs[1]).clamp(-1.0, 1.0);
        let phi = ocad_math::deterministic::acos(dot);
        if !(phi > 1.0e-7 && phi < std::f64::consts::PI - 1.0e-7) {
            return Err(BlendError::Degenerate(
                "the face traces are parallel or opposite".to_string(),
            ));
        }
        let (geom, mut shifts) = match spec {
            BlendSpec::Fillet { radius } => {
                let sin_half = ocad_math::deterministic::sin(0.5 * phi);
                if sin_half <= 1.0e-12 {
                    return Err(BlendError::Degenerate(
                        "the section angle is too small".to_string(),
                    ));
                }
                let bisector = (dirs[0] + dirs[1]).normalize();
                let center0 = rec.p0 + bisector * (radius / sin_half);
                let sign = if convex { 1.0 } else { -1.0 };
                let foot0 = center0 + normals[0] * (sign * radius);
                let foot1 = center0 + normals[1] * (sign * radius);
                let shift0 = foot0 - rec.p0;
                let shift1 = foot1 - rec.p0;
                let x = (foot0 - center0)
                    .try_normalize(1.0e-9)
                    .ok_or_else(|| BlendError::Degenerate("degenerate fillet section".into()))?;
                let y = rec.dir.cross(&x);
                let y = y
                    .try_normalize(1.0e-9)
                    .ok_or_else(|| BlendError::Degenerate("degenerate fillet frame".into()))?;
                (
                    BlendGeom::Cylinder {
                        axis_point: center0,
                        axis: rec.dir,
                        radius,
                        x_dir: x,
                        y_dir: y,
                        convex,
                    },
                    [shift0, shift1],
                )
            }
            BlendSpec::Chamfer(spec) => {
                let (d0, d1) = match spec {
                    ChamferSpec::Symmetric(d) => (d, d),
                    ChamferSpec::TwoDistances(a, b) => (a, b),
                    ChamferSpec::DistanceAngle { distance, angle } => {
                        let second = distance_angle_second(
                            rec.p0, dirs[0], dirs[1], normals[0], convex, distance, angle, tol,
                        )?;
                        (distance, second)
                    }
                };
                let shift0 = dirs[0] * d0;
                let shift1 = dirs[1] * d1;
                let r0 = rec.p0 + shift0;
                let r1 = rec.p0 + shift1;
                let chord = r1 - r0;
                let chord_dir = chord
                    .try_normalize(1.0e-9)
                    .ok_or_else(|| BlendError::Degenerate("degenerate chamfer section".into()))?;
                let desired =
                    rec.dir.cross(&chord).try_normalize(1.0e-9).ok_or_else(|| {
                        BlendError::Degenerate("degenerate chamfer normal".into())
                    })?;
                let nsum = normals[0] + normals[1];
                let desired = if desired.dot(&nsum) < 0.0 {
                    -desired
                } else {
                    desired
                };
                let v_dir = if chord_dir.cross(&rec.dir).dot(&desired) > 0.0 {
                    rec.dir
                } else {
                    -rec.dir
                };
                let normal = chord_dir.cross(&v_dir);
                (
                    BlendGeom::Plane {
                        origin: r0,
                        u_dir: chord_dir,
                        v_dir,
                        normal,
                    },
                    [shift0, shift1],
                )
            }
        };
        for (side, shift) in shifts.iter_mut().enumerate() {
            if shift.dot(&dirs[side]) <= 0.0 {
                return Err(BlendError::Degenerate(
                    "the blend contact lies outside its face".to_string(),
                ));
            }
            if shift.dot(&normals[side]).abs() > tol.max(t.linear) {
                return Err(BlendError::Degenerate(
                    "the blend contact left its face plane".to_string(),
                ));
            }
            let mid = rec.p0 + *shift + rec.dir * (0.5 * rec.length);
            let frec = faces.get(&faces_pair[side]).ok_or(BlendError::Missing)?;
            if !point_in_face_2d(frec, mid, tol) {
                return Err(BlendError::InvalidInput(
                    "the blend size does not fit the adjacent face".to_string(),
                ));
            }
        }
        blends.insert(
            edge,
            EdgeBlend {
                edge,
                start: rec.start,
                end: rec.end,
                p0: rec.p0,
                dir: rec.dir,
                faces: faces_pair,
                shifts,
                convex,
                geom,
            },
        );
    }

    // Per-vertex selected incidence.
    let mut vertex_edges_all: BTreeMap<VertexId, Vec<EdgeId>> = BTreeMap::new();
    for (edge, rec) in &edge_recs {
        vertex_edges_all.entry(rec.start).or_default().push(*edge);
        vertex_edges_all.entry(rec.end).or_default().push(*edge);
    }
    let mut touched_vertices: BTreeMap<VertexId, Vec<EdgeId>> = BTreeMap::new();
    for (vertex, incident) in &vertex_edges_all {
        let sel: Vec<EdgeId> = incident
            .iter()
            .copied()
            .filter(|e| selected.contains(e))
            .collect();
        if !sel.is_empty() {
            if incident.len() != 3 {
                return Err(BlendError::Unsupported(
                    "blends at vertices of more than three edges are not built yet".to_string(),
                ));
            }
            let incident_faces: BTreeSet<FaceId> = incident
                .iter()
                .filter_map(|e| edge_recs.get(e))
                .flat_map(|r| r.faces.iter().copied())
                .collect();
            if incident_faces.len() != 3 {
                return Err(BlendError::Unsupported(
                    "a blended vertex must join three faces".to_string(),
                ));
            }
            touched_vertices.insert(*vertex, sel);
        }
    }
    let vertex_faces: BTreeMap<VertexId, Vec<FaceId>> = touched_vertices
        .keys()
        .map(|&v| {
            let mut fs: Vec<FaceId> = vertex_edges_all
                .get(&v)
                .into_iter()
                .flatten()
                .filter_map(|e| edge_recs.get(e))
                .flat_map(|r| r.faces.iter().copied())
                .collect();
            fs.sort();
            fs.dedup();
            (v, fs)
        })
        .collect();

    // Solve trim points on unselected edges and face corners from rail/edge
    // line intersections.
    let mut positions: BTreeMap<VertexKey, Point3<f64>> = BTreeMap::new();
    for vertex in vertex_edges_all.keys() {
        positions.insert(
            VertexKey::Original(*vertex),
            body.point(*vertex).map_err(|_| BlendError::Missing)?,
        );
    }
    let mut trim_candidates: BTreeMap<(EdgeId, VertexId), Vec<Point3<f64>>> = BTreeMap::new();
    for &vertex in touched_vertices.keys() {
        let positions_here = body.point(vertex).map_err(|_| BlendError::Missing)?;
        let incident_faces = vertex_faces.get(&vertex).ok_or(BlendError::Missing)?;
        for &face in incident_faces {
            let Some(&(ea, eb)) = face_vertex_edges.get(&(face, vertex)) else {
                return Err(BlendError::Missing);
            };
            let sel_a = selected.contains(&ea);
            let sel_b = selected.contains(&eb);
            if sel_a && sel_b {
                let ba = blends.get(&ea).ok_or(BlendError::Missing)?;
                let bb = blends.get(&eb).ok_or(BlendError::Missing)?;
                let (pa, da) = ba.rail_line(face).ok_or(BlendError::Missing)?;
                let (pb, db) = bb.rail_line(face).ok_or(BlendError::Missing)?;
                let point = line_intersection(&pa, &da, &pb, &db, tol).ok_or_else(|| {
                    BlendError::Unsupported(
                        "two rails on a face do not meet at the corner".to_string(),
                    )
                })?;
                let frec = faces.get(&face).ok_or(BlendError::Missing)?;
                if !point_in_face_2d(frec, point, tol) {
                    return Err(BlendError::InvalidInput(
                        "the blend size does not fit the adjacent face".to_string(),
                    ));
                }
                positions.insert(VertexKey::FaceCorner(face, vertex), point);
            } else if sel_a != sel_b {
                let (sel_e, other_e) = if sel_a { (ea, eb) } else { (eb, ea) };
                let b = blends.get(&sel_e).ok_or(BlendError::Missing)?;
                let (p_rail, d_rail) = b.rail_line(face).ok_or(BlendError::Missing)?;
                let other = edge_recs.get(&other_e).ok_or(BlendError::Missing)?;
                let point = line_intersection(&p_rail, &d_rail, &other.p0, &other.dir, tol)
                    .ok_or_else(|| {
                        BlendError::Unsupported(
                            "a rail does not meet the neighbouring edge".to_string(),
                        )
                    })?;
                let parameter = (point - other.p0).dot(&other.dir);
                if parameter < -tol || parameter > other.length + tol {
                    return Err(BlendError::InvalidInput(
                        "the blend size runs past an adjacent edge".to_string(),
                    ));
                }
                let other_v = if other.start == vertex {
                    other.start
                } else {
                    other.end
                };
                trim_candidates
                    .entry((other_e, other_v))
                    .or_default()
                    .push(point);
                let _ = positions_here;
            }
        }
    }
    for ((edge, vertex), candidates) in &trim_candidates {
        let first = *candidates.first().ok_or(BlendError::Missing)?;
        for &p in candidates {
            if (p - first).norm() > tol {
                return Err(BlendError::Unsupported(
                    "rail trims on an edge disagree at a corner".to_string(),
                ));
            }
        }
        positions.insert(VertexKey::Trim(*edge, *vertex), first);
    }
    // Any touched vertex with one selected edge needs both unselected edges
    // trimmed by the rails on the two support faces.
    for (&vertex, sel) in &touched_vertices {
        if sel.len() == 1 {
            let incident = vertex_edges_all.get(&vertex).ok_or(BlendError::Missing)?;
            for &e in incident {
                if !selected.contains(&e) && !trim_candidates.contains_key(&(e, vertex)) {
                    return Err(BlendError::Unsupported(
                        "a rail leaves its face before the end face".to_string(),
                    ));
                }
            }
        }
    }

    // The three-edge chamfer corner point is the common point of the three
    // chamfer planes.
    for (&vertex, sel) in &touched_vertices {
        if sel.len() != 3 {
            continue;
        }
        let b0 = blends.get(&sel[0]).ok_or(BlendError::Missing)?;
        if !b0.convex || !matches!(b0.geom, BlendGeom::Plane { .. }) {
            continue;
        }
        let mut rows = [[0.0f64; 3]; 3];
        let mut rhs = [0.0f64; 3];
        for (i, &e) in sel.iter().enumerate() {
            let be = blends.get(&e).ok_or(BlendError::Missing)?;
            let (origin, normal) = match &be.geom {
                BlendGeom::Plane { origin, normal, .. } => (*origin, *normal),
                _ => return Err(BlendError::Missing),
            };
            rows[i] = [normal.x, normal.y, normal.z];
            rhs[i] = normal.dot(&origin.coords);
        }
        let m = nalgebra::Matrix3::new(
            rows[0][0], rows[0][1], rows[0][2], rows[1][0], rows[1][1], rows[1][2], rows[2][0],
            rows[2][1], rows[2][2],
        );
        let inv = m.try_inverse().ok_or_else(|| {
            BlendError::Unsupported("three chamfer planes have no common corner point".to_string())
        })?;
        let cvec = inv * nalgebra::Vector3::new(rhs[0], rhs[1], rhs[2]);
        positions.insert(VertexKey::ChamferCorner(vertex), Point3::from(cvec));
    }

    // The new edges: original unselected edges, rails, and end curves.
    let mut builder = BodyBuilder::new();
    let mut vertex_ids: BTreeMap<VertexKey, VertexId> = BTreeMap::new();
    let mut built_edges: BTreeMap<EdgeId, BuiltEdge> = BTreeMap::new();

    // Resolve the actual stored coordinates for each key before edges use
    // them. Curves are built from these coordinates directly so endpoints
    // agree exactly with the vertices.
    let key_point = |key: VertexKey,
                     positions: &BTreeMap<VertexKey, Point3<f64>>,
                     body: &Body|
     -> Result<Point3<f64>, BlendError> {
        match key {
            VertexKey::Original(v) => body.point(v).map_err(|_| BlendError::Missing),
            other => positions.get(&other).copied().ok_or(BlendError::Missing),
        }
    };
    let add_built_edge = |builder: &mut BodyBuilder,
                          vertex_ids: &mut BTreeMap<VertexKey, VertexId>,
                          start_k: VertexKey,
                          end_k: VertexKey,
                          curve: Curve3,
                          range: (f64, f64),
                          t: &Tolerances|
     -> Result<BuiltEdge, BlendError> {
        let ps = key_point(start_k, &positions, body)?;
        let pe = key_point(end_k, &positions, body)?;
        let cs = curve.point(range.0).map_err(|_| BlendError::Missing)?;
        let ce = curve.point(range.1).map_err(|_| BlendError::Missing)?;
        if (ps - cs).norm() > 1.0e-7 || (pe - ce).norm() > 1.0e-7 {
            return Err(BlendError::Degenerate(
                "a new blend edge misses its vertex".to_string(),
            ));
        }
        let sv = if let Some(&id) = vertex_ids.get(&start_k) {
            id
        } else {
            let id = builder.add_vertex(ps);
            vertex_ids.insert(start_k, id);
            id
        };
        let ev = if let Some(&id) = vertex_ids.get(&end_k) {
            id
        } else {
            let id = builder.add_vertex(pe);
            vertex_ids.insert(end_k, id);
            id
        };
        let id = builder
            .add_edge(curve.clone(), range, sv, ev, t)
            .map_err(|_| {
                BlendError::Degenerate("a blend edge has mismatched endpoints".to_string())
            })?;
        Ok(BuiltEdge {
            id,
            start_k,
            end_k,
            curve,
            range,
        })
    };

    // 1. Unselected original edges (trimmed at touched vertices).
    let mut original_edge_map: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    for (&edge, rec) in &edge_recs {
        if selected.contains(&edge) {
            continue;
        }
        let key_at = |vertex: VertexId| -> VertexKey {
            if trim_candidates.contains_key(&(edge, vertex)) {
                VertexKey::Trim(edge, vertex)
            } else {
                VertexKey::Original(vertex)
            }
        };
        let start_k = key_at(rec.start);
        let end_k = key_at(rec.end);
        let pa = key_point(start_k, &positions, body)?;
        let pb = key_point(end_k, &positions, body)?;
        let (curve, len) = line_curve(pa, pb, tol)?;
        let built = add_built_edge(
            &mut builder,
            &mut vertex_ids,
            start_k,
            end_k,
            curve,
            (0.0, len),
            t,
        )?;
        let id = built.id;
        built_edges.insert(id, built);
        original_edge_map.insert(edge, id);
    }

    // 2. Rails, one per selected edge and adjacent face.
    let mut rail_map: BTreeMap<(EdgeId, FaceId), EdgeId> = BTreeMap::new();
    let rail_key = |blend: &EdgeBlend,
                    face: FaceId,
                    vertex: VertexId,
                    selected: &BTreeSet<EdgeId>,
                    face_vertex_edges: &BTreeMap<(FaceId, VertexId), (EdgeId, EdgeId)>|
     -> Result<VertexKey, BlendError> {
        let &(ea, eb) = face_vertex_edges
            .get(&(face, vertex))
            .ok_or(BlendError::Missing)?;
        let other = if ea == blend.edge { eb } else { ea };
        if other == blend.edge {
            return Err(BlendError::Missing);
        }
        if selected.contains(&other) {
            Ok(VertexKey::FaceCorner(face, vertex))
        } else {
            Ok(VertexKey::Trim(other, vertex))
        }
    };
    for (&edge, blend) in &blends {
        for &face in &blend.faces {
            let start_k = rail_key(blend, face, blend.start, &selected, &face_vertex_edges)?;
            let end_k = rail_key(blend, face, blend.end, &selected, &face_vertex_edges)?;
            let pa = key_point(start_k, &positions, body)?;
            let pb = key_point(end_k, &positions, body)?;
            let (curve, len) = line_curve(pa, pb, tol)?;
            let built = add_built_edge(
                &mut builder,
                &mut vertex_ids,
                start_k,
                end_k,
                curve,
                (0.0, len),
                t,
            )?;
            let id = built.id;
            built_edges.insert(id, built);
            rail_map.insert((edge, face), id);
        }
    }
    // 3. End curves at every selected edge's two ends. Each entry is the
    // directed path from the first adjacent face's rail end to the second's.
    let mut end_paths: BTreeMap<(EdgeId, VertexId), Vec<DirectedSeg>> = BTreeMap::new();
    for (&vertex, sel) in &touched_vertices {
        let vertex_point = body.point(vertex).map_err(|_| BlendError::Missing)?;
        match sel.len() {
            1 => {
                let edge = sel[0];
                let blend = blends.get(&edge).ok_or(BlendError::Missing)?;
                let k0 = rail_key(blend, blend.faces[0], vertex, &selected, &face_vertex_edges)?;
                let k1 = rail_key(blend, blend.faces[1], vertex, &selected, &face_vertex_edges)?;
                let p0 = key_point(k0, &positions, body)?;
                let p1 = key_point(k1, &positions, body)?;
                let end_face = vertex_faces
                    .get(&vertex)
                    .ok_or(BlendError::Missing)?
                    .iter()
                    .copied()
                    .find(|f| !blend.faces.contains(f))
                    .ok_or_else(|| {
                        BlendError::Unsupported("the end face of a blend was not found".into())
                    })?;
                let (curve, range) = match &blend.geom {
                    BlendGeom::Cylinder {
                        axis_point,
                        axis,
                        radius,
                        ..
                    } => {
                        let frec = faces.get(&end_face).ok_or(BlendError::Missing)?;
                        let Surface::Plane(plane) = &frec.surface else {
                            return Err(BlendError::Missing);
                        };
                        cylinder_plane_arc(
                            *axis_point,
                            *axis,
                            *radius,
                            frec.normal,
                            plane.origin(),
                            p0,
                            p1,
                            vertex_point,
                            tol,
                        )?
                    }
                    BlendGeom::Plane { .. } => {
                        let (curve, len) = line_curve(p0, p1, tol)?;
                        (curve, (0.0, len))
                    }
                };
                let built = add_built_edge(
                    &mut builder,
                    &mut vertex_ids,
                    k0,
                    k1,
                    curve.clone(),
                    range,
                    t,
                )?;
                let id = built.id;
                built_edges.insert(id, built);
                end_paths.insert(
                    (edge, vertex),
                    vec![DirectedSeg {
                        edge: id,
                        from: k0,
                        to: k1,
                    }],
                );
            }
            2 => {
                let e0 = sel[0];
                let e1 = sel[1];
                let b0 = blends.get(&e0).ok_or(BlendError::Missing)?;
                let b1 = blends.get(&e1).ok_or(BlendError::Missing)?;
                if b0.convex != b1.convex {
                    return Err(BlendError::Unsupported(
                        "a corner of mixed convexity is not built yet".to_string(),
                    ));
                }
                let k00 = rail_key(b0, b0.faces[0], vertex, &selected, &face_vertex_edges)?;
                let k01 = rail_key(b0, b0.faces[1], vertex, &selected, &face_vertex_edges)?;
                let k10 = rail_key(b1, b1.faces[0], vertex, &selected, &face_vertex_edges)?;
                let k11 = rail_key(b1, b1.faces[1], vertex, &selected, &face_vertex_edges)?;
                if !(k00 == k10 || k00 == k11) || !(k01 == k10 || k01 == k11) {
                    return Err(BlendError::Unsupported(
                        "two blends at a corner do not share both ends".to_string(),
                    ));
                }
                let p0 = key_point(k00, &positions, body)?;
                let p1 = key_point(k01, &positions, body)?;
                let (curve, range) = match (&b0.geom, &b1.geom) {
                    (
                        BlendGeom::Cylinder {
                            axis_point: a0,
                            axis: t0,
                            radius: r0,
                            ..
                        },
                        BlendGeom::Cylinder {
                            axis_point: a1,
                            axis: t1,
                            radius: r1,
                            ..
                        },
                    ) => {
                        if (r0 - r1).abs() > tol {
                            return Err(BlendError::Unsupported(
                                "a mitre of unequal radii is not built yet".to_string(),
                            ));
                        }
                        cylinder_cylinder_arc(
                            *a0,
                            *t0,
                            *r0,
                            *a1,
                            *t1,
                            *r1,
                            p0,
                            p1,
                            vertex_point,
                            tol,
                        )?
                    }
                    (BlendGeom::Plane { .. }, BlendGeom::Plane { .. }) => {
                        let (curve, len) = line_curve(p0, p1, tol)?;
                        (curve, (0.0, len))
                    }
                    _ => {
                        return Err(BlendError::Unsupported(
                            "a fillet/chamfer corner is not built yet".to_string(),
                        ));
                    }
                };
                let built =
                    add_built_edge(&mut builder, &mut vertex_ids, k00, k01, curve, range, t)?;
                let id = built.id;
                built_edges.insert(id, built);
                end_paths.insert(
                    (e0, vertex),
                    vec![DirectedSeg {
                        edge: id,
                        from: k00,
                        to: k01,
                    }],
                );
                let (from1, to1) = if (k10 == k00 && k11 == k01) || (k10 == k01 && k11 == k00) {
                    (k10, k11)
                } else {
                    return Err(BlendError::Unsupported(
                        "two blends at a corner do not share both ends".to_string(),
                    ));
                };
                end_paths.insert(
                    (e1, vertex),
                    vec![DirectedSeg {
                        edge: id,
                        from: from1,
                        to: to1,
                    }],
                );
            }
            3 => {
                let b0 = blends.get(&sel[0]).ok_or(BlendError::Missing)?;
                let b1 = blends.get(&sel[1]).ok_or(BlendError::Missing)?;
                let b2 = blends.get(&sel[2]).ok_or(BlendError::Missing)?;
                let convex = b0.convex;
                if b1.convex != convex || b2.convex != convex {
                    return Err(BlendError::Unsupported(
                        "a mixed-convexity three-edge corner is not built yet".to_string(),
                    ));
                }
                match &b0.geom {
                    BlendGeom::Cylinder { radius: r0, .. } => {
                        if !convex {
                            return Err(BlendError::Unsupported(
                                "a concave three-edge corner is not built yet".to_string(),
                            ));
                        }
                        let fset = vertex_faces.get(&vertex).ok_or(BlendError::Missing)?;
                        if fset.len() != 3 {
                            return Err(BlendError::Missing);
                        }
                        let mut center: Option<Point3<f64>> = None;
                        for &face in fset {
                            let corner = positions
                                .get(&VertexKey::FaceCorner(face, vertex))
                                .copied()
                                .ok_or(BlendError::Missing)?;
                            let frec = faces.get(&face).ok_or(BlendError::Missing)?;
                            let candidate = corner - frec.normal * *r0;
                            if let Some(prev) = center {
                                if (candidate - prev).norm() > tol {
                                    return Err(BlendError::Unsupported(
                                        "the corner ball does not touch all three faces"
                                            .to_string(),
                                    ));
                                }
                            } else {
                                center = Some(candidate);
                            }
                        }
                        let center = center.ok_or(BlendError::Missing)?;
                        for &e in sel {
                            let be = blends.get(&e).ok_or(BlendError::Missing)?;
                            let k0 =
                                rail_key(be, be.faces[0], vertex, &selected, &face_vertex_edges)?;
                            let k1 =
                                rail_key(be, be.faces[1], vertex, &selected, &face_vertex_edges)?;
                            let p0 = key_point(k0, &positions, body)?;
                            let p1 = key_point(k1, &positions, body)?;
                            let (curve, range) =
                                circle_arc_between(center, *r0, be.dir, p0, p1, vertex_point, tol)?;
                            let built = add_built_edge(
                                &mut builder,
                                &mut vertex_ids,
                                k0,
                                k1,
                                curve,
                                range,
                                t,
                            )?;
                            let id = built.id;
                            built_edges.insert(id, built);
                            end_paths.insert(
                                (e, vertex),
                                vec![DirectedSeg {
                                    edge: id,
                                    from: k0,
                                    to: k1,
                                }],
                            );
                        }
                    }
                    BlendGeom::Plane { .. } => {
                        if !convex {
                            return Err(BlendError::Unsupported(
                                "a concave three-edge chamfer corner is not built yet".to_string(),
                            ));
                        }
                        let fset = vertex_faces.get(&vertex).ok_or(BlendError::Missing)?;
                        if fset.len() != 3 {
                            return Err(BlendError::Missing);
                        }
                        let corner_key = VertexKey::ChamferCorner(vertex);
                        let corner = *positions.get(&corner_key).ok_or(BlendError::Missing)?;
                        let mut spokes: BTreeMap<FaceId, EdgeId> = BTreeMap::new();
                        for &face in fset {
                            let qk = VertexKey::FaceCorner(face, vertex);
                            let q = key_point(qk, &positions, body)?;
                            let (curve, len) = line_curve(q, corner, tol)?;
                            let built = add_built_edge(
                                &mut builder,
                                &mut vertex_ids,
                                qk,
                                corner_key,
                                curve,
                                (0.0, len),
                                t,
                            )?;
                            let id = built.id;
                            built_edges.insert(id, built);
                            spokes.insert(face, id);
                        }
                        for &e in sel {
                            let be = blends.get(&e).ok_or(BlendError::Missing)?;
                            let k0 =
                                rail_key(be, be.faces[0], vertex, &selected, &face_vertex_edges)?;
                            let k1 =
                                rail_key(be, be.faces[1], vertex, &selected, &face_vertex_edges)?;
                            let s0 = spokes
                                .get(&be.faces[0])
                                .copied()
                                .ok_or(BlendError::Missing)?;
                            let s1 = spokes
                                .get(&be.faces[1])
                                .copied()
                                .ok_or(BlendError::Missing)?;
                            end_paths.insert(
                                (e, vertex),
                                vec![
                                    DirectedSeg {
                                        edge: s0,
                                        from: k0,
                                        to: corner_key,
                                    },
                                    DirectedSeg {
                                        edge: s1,
                                        from: corner_key,
                                        to: k1,
                                    },
                                ],
                            );
                        }
                    }
                }
            }
            _ => {
                return Err(BlendError::Unsupported(
                    "more than three selected edges at a vertex are not built yet".to_string(),
                ));
            }
        }
    }

    let mut face_uses: Vec<FaceUse> = Vec::new();
    for &fid in &face_order {
        let frec = faces.get(&fid).ok_or(BlendError::Missing)?;
        let mut new_loops = Vec::with_capacity(frec.loops.len());
        for old_loop in &frec.loops {
            let n_uses = old_loop.uses.len();
            let mut segs: Vec<DirectedSeg> = Vec::new();
            for index in 0..n_uses {
                let edge_use = &old_loop.uses[index];
                let edge = edge_use.edge;
                let rec = edge_recs.get(&edge).ok_or(BlendError::Missing)?;
                let (vs, ve) = directed_vertices(rec.start, rec.end, edge_use.sense);
                if selected.contains(&edge) {
                    let rail_id = rail_map
                        .get(&(edge, fid))
                        .copied()
                        .ok_or(BlendError::Missing)?;
                    let blend = blends.get(&edge).ok_or(BlendError::Missing)?;
                    let from = rail_key(blend, fid, vs, &selected, &face_vertex_edges)?;
                    let to = rail_key(blend, fid, ve, &selected, &face_vertex_edges)?;
                    segs.push(DirectedSeg {
                        edge: rail_id,
                        from,
                        to,
                    });
                } else {
                    let from = if trim_candidates.contains_key(&(edge, vs)) {
                        VertexKey::Trim(edge, vs)
                    } else {
                        VertexKey::Original(vs)
                    };
                    let to = if trim_candidates.contains_key(&(edge, ve)) {
                        VertexKey::Trim(edge, ve)
                    } else {
                        VertexKey::Original(ve)
                    };
                    let eid = original_edge_map
                        .get(&edge)
                        .copied()
                        .ok_or(BlendError::Missing)?;
                    segs.push(DirectedSeg {
                        edge: eid,
                        from,
                        to,
                    });
                }
                let next_use = &old_loop.uses[(index + 1) % n_uses];
                let next_edge = next_use.edge;
                if !selected.contains(&edge) && !selected.contains(&next_edge) {
                    if let Some(sel) = touched_vertices.get(&ve) {
                        if sel.len() == 1 {
                            let sel_edge = sel[0];
                            if sel_edge != edge && sel_edge != next_edge {
                                let path =
                                    end_paths.get(&(sel_edge, ve)).ok_or(BlendError::Missing)?;
                                let rec_next =
                                    edge_recs.get(&next_edge).ok_or(BlendError::Missing)?;
                                let (nvs, _) =
                                    directed_vertices(rec_next.start, rec_next.end, next_use.sense);
                                if nvs != ve {
                                    return Err(BlendError::InvalidInput(
                                        "a face loop is not connected at a corner".to_string(),
                                    ));
                                }
                                let from = VertexKey::Trim(edge, ve);
                                let to = VertexKey::Trim(next_edge, ve);
                                if !positions.contains_key(&from) || !positions.contains_key(&to) {
                                    return Err(BlendError::Missing);
                                }
                                let oriented = path_between(path, from, to)?;
                                segs.extend(oriented);
                            }
                        }
                    }
                }
            }
            let loop_ = make_loop(&segs, &built_edges)?;
            new_loops.push(loop_);
        }
        let face_sense = match &frec.surface {
            Surface::Plane(plane) => plane.normal().dot(&frec.normal) > 0.0,
            _ => frec.sense,
        };
        let face = builder
            .add_face(frec.surface.clone(), face_sense, new_loops, t)
            .map_err(|_| {
                BlendError::InvalidResult("a trimmed face loop did not close".to_string())
            })?;
        if let Some(window) = frec.window {
            let _ = builder.set_face_window(face, Some(window));
        }
        builder
            .set_face_outer(face, frec.outer.clone())
            .map_err(|_| {
                BlendError::InvalidResult("a face outer-loop mask did not apply".to_string())
            })?;
        face_uses.push(FaceUse {
            face,
            sense: Sense::Forward,
        });
    }
    // Blend faces.
    for (&edge, blend) in &blends {
        let rail0 = rail_map
            .get(&(edge, blend.faces[0]))
            .copied()
            .ok_or(BlendError::Missing)?;
        let rail1 = rail_map
            .get(&(edge, blend.faces[1]))
            .copied()
            .ok_or(BlendError::Missing)?;
        let path0 = end_paths
            .get(&(edge, blend.start))
            .ok_or(BlendError::Missing)?;
        let path1 = end_paths
            .get(&(edge, blend.end))
            .ok_or(BlendError::Missing)?;
        let r0 = built_edges.get(&rail0).ok_or(BlendError::Missing)?;
        let r1 = built_edges.get(&rail1).ok_or(BlendError::Missing)?;
        let mut segs = vec![DirectedSeg {
            edge: rail0,
            from: r0.start_k,
            to: r0.end_k,
        }];
        segs.extend(path1.iter().copied());
        segs.push(DirectedSeg {
            edge: rail1,
            from: r1.end_k,
            to: r1.start_k,
        });
        let mut rev0 = path0.clone();
        reverse_segs(&mut rev0);
        segs.extend(rev0);
        verify_chain(&segs)?;
        let surface = blend.surface()?;
        let (desired, sense) = match &blend.geom {
            BlendGeom::Cylinder { .. } => {
                let (sample_point, desired) = blend_outward_normal(blend, &segs, &built_edges)?;
                let _ = sample_point;
                (desired, blend.convex)
            }
            BlendGeom::Plane { normal, .. } => (*normal, true),
        };
        if loop_signed_area(&segs, &built_edges, desired) < 0.0 {
            reverse_segs(&mut segs);
        }
        let loop_ = make_loop(&segs, &built_edges)?;
        let face = builder
            .add_face(surface, sense, vec![loop_], t)
            .map_err(|_| {
                BlendError::InvalidResult("a blend face loop did not close".to_string())
            })?;
        face_uses.push(FaceUse {
            face,
            sense: Sense::Forward,
        });
    }

    // Corner faces (three selected edges meeting at a vertex).
    for (&vertex, sel) in &touched_vertices {
        if sel.len() != 3 {
            continue;
        }
        let b0 = blends.get(&sel[0]).ok_or(BlendError::Missing)?;
        if !b0.convex {
            continue;
        }
        let BlendGeom::Cylinder { radius, .. } = &b0.geom else {
            continue;
        };
        let fset = vertex_faces.get(&vertex).ok_or(BlendError::Missing)?;
        if fset.len() != 3 {
            return Err(BlendError::Missing);
        }
        let mut corner_keys = Vec::new();
        for &face in fset {
            corner_keys.push(VertexKey::FaceCorner(face, vertex));
        }
        // Build the three corner arcs joining the face corners.
        let mut segs = Vec::new();
        for i in 0..3 {
            let a = corner_keys[i];
            let b = corner_keys[(i + 1) % 3];
            let edge = sel
                .iter()
                .find_map(|&e| {
                    let path = end_paths.get(&(e, vertex))?;
                    if path.len() != 1 {
                        return None;
                    }
                    let id = path[0].edge;
                    let built = built_edges.get(&id)?;
                    let connects = (built.start_k == a && built.end_k == b)
                        || (built.start_k == b && built.end_k == a);
                    connects.then_some(id)
                })
                .ok_or_else(|| {
                    BlendError::Unsupported(
                        "the corner's arcs do not form a closed loop".to_string(),
                    )
                })?;
            segs.push(DirectedSeg {
                edge,
                from: a,
                to: b,
            });
        }
        let mut center: Option<Point3<f64>> = None;
        for &face in fset {
            let corner = positions
                .get(&VertexKey::FaceCorner(face, vertex))
                .copied()
                .ok_or(BlendError::Missing)?;
            let frec = faces.get(&face).ok_or(BlendError::Missing)?;
            let candidate = corner - frec.normal * *radius;
            if let Some(prev) = center {
                if (candidate - prev).norm() > tol {
                    return Err(BlendError::Unsupported(
                        "the corner ball does not touch all three faces".to_string(),
                    ));
                }
            } else {
                center = Some(candidate);
            }
        }
        let center = center.ok_or(BlendError::Missing)?;
        let q0 = positions
            .get(&corner_keys[0])
            .copied()
            .ok_or(BlendError::Missing)?;
        let q1 = positions
            .get(&corner_keys[1])
            .copied()
            .ok_or(BlendError::Missing)?;
        let x = (q0 - center)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate corner sphere frame".into()))?;
        let v = q1 - center;
        let y_raw = v - x * v.dot(&x);
        let y = y_raw
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate corner sphere frame".into()))?;
        let z = x.cross(&y);
        let sphere = Sphere::try_new(center, x, y, z, *radius)
            .map_err(|_| BlendError::Degenerate("invalid corner sphere".to_string()))?;
        let centroid = loop_centroid(&segs, &built_edges)?;
        let desired = (centroid - center)
            .try_normalize(1.0e-9)
            .ok_or_else(|| BlendError::Degenerate("degenerate corner patch".into()))?;
        if loop_signed_area(&segs, &built_edges, desired) < 0.0 {
            reverse_segs(&mut segs);
        }
        let loop_ = make_loop(&segs, &built_edges)?;
        let face = builder
            .add_face(Surface::Sphere(sphere), true, vec![loop_], t)
            .map_err(|_| {
                BlendError::InvalidResult("a corner face loop did not close".to_string())
            })?;
        face_uses.push(FaceUse {
            face,
            sense: Sense::Forward,
        });
    }

    let shell = builder
        .add_shell(face_uses, t)
        .map_err(|_| BlendError::InvalidResult("could not create the result shell".to_string()))?;
    builder
        .add_solid(shell)
        .map_err(|_| BlendError::InvalidResult("could not create the result solid".to_string()))?;
    let result = builder.build();
    validate_result_like(&result, body, t)?;
    Ok(result)
}

fn face_interior_dir(
    face: &FaceRec,
    edge: &EdgeRec,
    t: &Tolerances,
    tol: f64,
) -> Result<Vector3<f64>, BlendError> {
    let use_ = face
        .loops
        .iter()
        .flat_map(|loop_| loop_.uses.iter())
        .find(|use_| use_.edge == edge.id)
        .ok_or(BlendError::Missing)?;
    let tangent = if use_.sense.is_forward() {
        edge.dir
    } else {
        -edge.dir
    };
    let dir = face
        .normal
        .cross(&tangent)
        .try_normalize(1.0e-9)
        .ok_or_else(|| {
            BlendError::Degenerate("cannot determine the face interior direction".to_string())
        })?;
    if dir.dot(&edge.dir).abs() > t.angular.max(tol) {
        return Err(BlendError::Degenerate(
            "the face interior direction is not square to the edge".to_string(),
        ));
    }
    Ok(dir)
}
fn line_intersection(
    p0: &Point3<f64>,
    d0: &Vector3<f64>,
    p1: &Point3<f64>,
    d1: &Vector3<f64>,
    tol: f64,
) -> Option<Point3<f64>> {
    let cross = d0.cross(d1);
    let denom = cross.norm_squared();
    if denom <= 1.0e-20 {
        return None;
    }
    let r = p1 - p0;
    let s = r.cross(d1).dot(&cross) / denom;
    let a = p0 + d0 * s;
    let t = r.cross(d0).dot(&cross) / denom;
    let b = p1 + d1 * t;
    ((a - b).norm() <= tol.max(1.0e-8))
        .then_some(0.5 * (a.coords + b.coords))
        .map(Point3::from)
}

fn point_in_face_2d(face: &FaceRec, point: Point3<f64>, tol: f64) -> bool {
    let Surface::Plane(plane) = &face.surface else {
        return false;
    };
    let d = point - plane.origin();
    let p = (d.dot(&plane.u_dir()), d.dot(&plane.v_dir()));
    let mut inside = false;
    for polygon in &face.polygons {
        let pts: Vec<(f64, f64)> = polygon
            .iter()
            .map(|p| {
                let d = p - plane.origin();
                (d.dot(&plane.u_dir()), d.dot(&plane.v_dir()))
            })
            .collect();
        if pts.len() < 3 {
            return false;
        }
        let n = pts.len();
        let mut parity = false;
        for i in 0..n {
            let a = pts[i];
            let b = pts[(i + 1) % n];
            let edge = (b.0 - a.0, b.1 - a.1);
            let rel = (p.0 - a.0, p.1 - a.1);
            let cross = edge.0 * rel.1 - edge.1 * rel.0;
            let len = edge.0.hypot(edge.1);
            if len > 0.0 && cross.abs() / len <= tol {
                let dot = rel.0 * edge.0 + rel.1 * edge.1;
                let len2 = edge.0 * edge.0 + edge.1 * edge.1;
                if dot >= -tol && dot <= len2 + tol {
                    return true;
                }
            }
            let cond = (a.1 > p.1) != (b.1 > p.1);
            if cond {
                let x = a.0 + (p.1 - a.1) * (b.0 - a.0) / (b.1 - a.1);
                if p.0 < x {
                    parity = !parity;
                }
            }
        }
        if parity {
            inside = !inside;
        }
    }
    inside
}
fn line_curve(a: Point3<f64>, b: Point3<f64>, tol: f64) -> Result<(Curve3, f64), BlendError> {
    let delta = b - a;
    let len = delta.norm();
    if !len.is_finite() || len <= tol {
        return Err(BlendError::Degenerate(
            "a blend edge collapsed to zero length".to_string(),
        ));
    }
    let dir = delta / len;
    let line = Line3::try_new(a, dir)
        .map_err(|_| BlendError::Degenerate("invalid line frame".to_string()))?;
    Ok((Curve3::Line(line), len))
}

#[allow(clippy::too_many_arguments)]
fn distance_angle_second(
    origin: Point3<f64>,
    dir0: Vector3<f64>,
    dir1: Vector3<f64>,
    normal0: Vector3<f64>,
    convex: bool,
    distance: f64,
    angle: f64,
    tol: f64,
) -> Result<f64, BlendError> {
    let back = -dir0;
    let into = if convex { -normal0 } else { normal0 };
    let sin = ocad_math::deterministic::sin(angle);
    let cos = ocad_math::deterministic::cos(angle);
    let chord = back * cos + into * sin;
    let chord = chord
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate chamfer angle".to_string()))?;
    let contact = origin + dir0 * distance;
    let det = chord.cross(&dir1);
    let denom = det.norm_squared();
    if denom <= 1.0e-20 {
        return Err(BlendError::InvalidInput(
            "the chamfer angle is parallel to the second face".to_string(),
        ));
    }
    let r = origin - contact;
    let s = r.cross(&dir1).dot(&det) / denom;
    let t = r.cross(&chord).dot(&det) / denom;
    let hit = contact + chord * s;
    let hit2 = origin + dir1 * t;
    if (hit - hit2).norm() > tol {
        return Err(BlendError::Degenerate(
            "the chamfer angle misses the second face".to_string(),
        ));
    }
    if t <= tol || s <= tol {
        return Err(BlendError::InvalidInput(
            "the chamfer angle leaves the face wedge".to_string(),
        ));
    }
    Ok(t)
}

#[allow(clippy::too_many_arguments)]
fn cylinder_plane_arc(
    axis_point: Point3<f64>,
    axis: Vector3<f64>,
    radius: f64,
    plane_normal: Vector3<f64>,
    plane_origin: Point3<f64>,
    p_start: Point3<f64>,
    p_end: Point3<f64>,
    toward: Point3<f64>,
    tol: f64,
) -> Result<(Curve3, (f64, f64)), BlendError> {
    let n = plane_normal;
    let denom = axis.dot(&n);
    if denom.abs() <= 1.0e-9 {
        return Err(BlendError::Unsupported(
            "an end face parallel to the blend axis is not built yet".to_string(),
        ));
    }
    let s = (plane_origin - axis_point).dot(&n) / denom;
    let center = axis_point + axis * s;
    if (p_start - center).norm() <= tol || (p_end - center).norm() <= tol {
        return Err(BlendError::Degenerate(
            "a blend end arc has coincident endpoints".to_string(),
        ));
    }
    if (denom.abs() - 1.0).abs() <= 1.0e-7 {
        return circle_arc_between(center, radius, n, p_start, p_end, toward, tol);
    }
    let m = (axis - n * denom)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate cylinder-plane section".to_string()))?;
    let u2 = n.cross(&m);
    let major = radius / denom.abs();
    let ellipse = Ellipse3::try_new(center, m, u2, major, radius)
        .map_err(|_| BlendError::Degenerate("invalid ellipse frame".to_string()))?;
    ellipse_arc_between(&ellipse, p_start, p_end, toward, tol)
}

fn ellipse_arc_between(
    ellipse: &Ellipse3,
    p_start: Point3<f64>,
    p_end: Point3<f64>,
    toward: Point3<f64>,
    tol: f64,
) -> Result<(Curve3, (f64, f64)), BlendError> {
    let angle_of = |p: Point3<f64>| -> Result<f64, BlendError> {
        let d = p - ellipse.center();
        let cx = d.dot(&ellipse.x_dir()) / ellipse.major_radius();
        let sx = d.dot(&ellipse.y_dir()) / ellipse.minor_radius();
        Ok(ocad_math::deterministic::atan2(sx, cx))
    };
    let a0 = angle_of(p_start)?;
    let a1 = angle_of(p_end)?;
    let tau = std::f64::consts::TAU;
    let rel = (a1 - a0).rem_euclid(tau);
    if rel <= 1.0e-12 || rel >= tau - 1.0e-12 {
        return Err(BlendError::Degenerate(
            "an end arc has coincident endpoints".to_string(),
        ));
    }
    let mid_pos = ellipse.point(a0 + 0.5 * rel);
    let mid_neg = ellipse.point(a0 + 0.5 * (rel - tau));
    let choose_pos = (mid_pos - toward).norm() <= (mid_neg - toward).norm();
    if choose_pos {
        let span = rel;
        if !points_match(ellipse.point(a0 + span), p_end, tol) {
            return Err(BlendError::Degenerate(
                "ellipse arc endpoints disagree".into(),
            ));
        }
        Ok((Curve3::Ellipse(ellipse.clone()), (a0, a0 + span)))
    } else {
        let span = tau - rel;
        let flipped = Ellipse3::try_new(
            ellipse.center(),
            ellipse.x_dir(),
            -ellipse.y_dir(),
            ellipse.major_radius(),
            ellipse.minor_radius(),
        )
        .map_err(|_| BlendError::Degenerate("invalid ellipse frame".to_string()))?;
        let start = -a0;
        if !points_match(flipped.point(start + span), p_end, tol) {
            return Err(BlendError::Degenerate(
                "ellipse arc endpoints disagree".into(),
            ));
        }
        Ok((Curve3::Ellipse(flipped), (start, start + span)))
    }
}

fn circle_arc_between(
    center: Point3<f64>,
    radius: f64,
    plane_normal: Vector3<f64>,
    p_start: Point3<f64>,
    p_end: Point3<f64>,
    toward: Point3<f64>,
    tol: f64,
) -> Result<(Curve3, (f64, f64)), BlendError> {
    let x = (p_start - center)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("a circle arc starts at its centre".to_string()))?;
    let n = plane_normal
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("a circle arc has no plane".to_string()))?;
    let y = n
        .cross(&x)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("a circle arc plane is degenerate".to_string()))?;
    let pos = |angle: f64| -> Point3<f64> {
        center
            + radius
                * (ocad_math::deterministic::cos(angle) * x
                    + ocad_math::deterministic::sin(angle) * y)
    };
    let angle_end = |x_dir: &Vector3<f64>, y_dir: &Vector3<f64>| -> f64 {
        let d = p_end - center;
        ocad_math::deterministic::atan2(d.dot(y_dir) / radius, d.dot(x_dir) / radius)
            .rem_euclid(std::f64::consts::TAU)
    };
    let tau = std::f64::consts::TAU;
    let rel = angle_end(&x, &y);
    if rel <= 1.0e-12 || rel >= tau - 1.0e-12 {
        return Err(BlendError::Degenerate(
            "a circle arc has coincident endpoints".to_string(),
        ));
    }
    // Evaluate the two candidate midpoint directions.
    let mid_pos = {
        let a = 0.5 * rel;
        center
            + radius * (ocad_math::deterministic::cos(a) * x + ocad_math::deterministic::sin(a) * y)
    };
    let mid_neg = {
        let a = 0.5 * (rel - tau);
        center
            + radius * (ocad_math::deterministic::cos(a) * x + ocad_math::deterministic::sin(a) * y)
    };
    let choose_pos = (mid_pos - toward).norm() <= (mid_neg - toward).norm();
    if choose_pos {
        if !points_match(pos(rel), p_end, tol) {
            return Err(BlendError::Degenerate(
                "circle arc endpoints disagree".into(),
            ));
        }
        let circle = Circle3::try_new(center, x, y, radius)
            .map_err(|_| BlendError::Degenerate("invalid circle arc".to_string()))?;
        Ok((Curve3::Circle(circle), (0.0, rel)))
    } else {
        let y2 = -y;
        let span = tau - rel;
        let circle = Circle3::try_new(center, x, y2, radius)
            .map_err(|_| BlendError::Degenerate("invalid circle arc".to_string()))?;
        let end_point = circle.point(span);
        if !points_match(end_point, p_end, tol) {
            return Err(BlendError::Degenerate(
                "circle arc endpoints disagree".into(),
            ));
        }
        Ok((Curve3::Circle(circle), (0.0, span)))
    }
}

#[allow(clippy::too_many_arguments)]
fn cylinder_cylinder_arc(
    a0: Point3<f64>,
    t0: Vector3<f64>,
    r0: f64,
    a1: Point3<f64>,
    t1: Vector3<f64>,
    r1: f64,
    p_start: Point3<f64>,
    p_end: Point3<f64>,
    toward: Point3<f64>,
    tol: f64,
) -> Result<(Curve3, (f64, f64)), BlendError> {
    if (r0 - r1).abs() > tol {
        return Err(BlendError::Unsupported(
            "a mitre of unequal radii is not built yet".to_string(),
        ));
    }
    let cross = t0.cross(&t1);
    let denom = cross.norm_squared();
    if denom <= 1.0e-20 {
        return Err(BlendError::Unsupported(
            "parallel blend axes are not mitred".to_string(),
        ));
    }
    let r = a1 - a0;
    let s = r.cross(&t1).dot(&cross) / denom;
    let u = r.cross(&t0).dot(&cross) / denom;
    let pa = a0 + t0 * s;
    let pb = a1 + t1 * u;
    if (pa - pb).norm() > tol.max(1.0e-8) {
        return Err(BlendError::Unsupported(
            "the two blend axes do not meet".to_string(),
        ));
    }
    let center = 0.5 * (pa.coords + pb.coords);
    let center = Point3::from(center);
    let mut normals = Vec::new();
    if let Some(m) = (t0 - t1).try_normalize(1.0e-9) {
        normals.push(m);
    }
    if let Some(m) = (t0 + t1).try_normalize(1.0e-9) {
        normals.push(m);
    }
    let m = normals
        .into_iter()
        .min_by(|a, b| {
            let da = (p_start - center).dot(a).abs() + (p_end - center).dot(a).abs();
            let db = (p_start - center).dot(b).abs() + (p_end - center).dot(b).abs();
            da.total_cmp(&db)
        })
        .ok_or_else(|| BlendError::Degenerate("no bisector plane at a mitre".to_string()))?;
    let _ = (r1, tol);
    cylinder_plane_arc(
        center,
        t0,
        r0,
        m,
        center,
        p_start,
        p_end,
        toward,
        tol.max(1.0e-9),
    )
}

fn points_match(a: Point3<f64>, b: Point3<f64>, tol: f64) -> bool {
    (a - b).norm() <= tol.max(1.0e-8)
}

fn blend_outward_normal(
    blend: &EdgeBlend,
    segs: &[DirectedSeg],
    edges: &BTreeMap<EdgeId, BuiltEdge>,
) -> Result<(Point3<f64>, Vector3<f64>), BlendError> {
    let centroid = loop_centroid(segs, edges)?;
    match &blend.geom {
        BlendGeom::Cylinder {
            axis_point,
            axis,
            convex,
            ..
        } => {
            let rel = centroid - *axis_point;
            let radial = rel - *axis * rel.dot(axis);
            let radial = radial
                .try_normalize(1.0e-9)
                .ok_or_else(|| BlendError::Degenerate("blend face on the axis".to_string()))?;
            let normal = if *convex { radial } else { -radial };
            Ok((centroid, normal))
        }
        BlendGeom::Plane { normal, .. } => Ok((centroid, *normal)),
    }
}

fn loop_points(
    segs: &[DirectedSeg],
    edges: &BTreeMap<EdgeId, BuiltEdge>,
) -> Result<Vec<Point3<f64>>, BlendError> {
    let mut pts = Vec::new();
    for seg in segs {
        let built = edges.get(&seg.edge).ok_or(BlendError::Missing)?;
        let forward = built.start_k == seg.from && built.end_k == seg.to;
        let backward = built.start_k == seg.to && built.end_k == seg.from;
        if !forward && !backward {
            return Err(BlendError::InvalidResult(
                "a loop segment does not meet its edge".to_string(),
            ));
        }
        let (t0, t1) = if forward {
            built.range
        } else {
            (built.range.1, built.range.0)
        };
        const SAMPLES: usize = 8;
        for k in 0..=SAMPLES {
            let f = k as f64 / SAMPLES as f64;
            let t = t0 + (t1 - t0) * f;
            pts.push(built.point_at(t)?);
        }
    }
    Ok(pts)
}

fn loop_centroid(
    segs: &[DirectedSeg],
    edges: &BTreeMap<EdgeId, BuiltEdge>,
) -> Result<Point3<f64>, BlendError> {
    let pts = loop_points(segs, edges)?;
    let mut sum = Vector3::zeros();
    for p in &pts {
        sum += p.coords;
    }
    let n = pts.len().max(1) as f64;
    Ok(Point3::from(sum / n))
}

fn loop_signed_area(
    segs: &[DirectedSeg],
    edges: &BTreeMap<EdgeId, BuiltEdge>,
    normal: Vector3<f64>,
) -> f64 {
    let Ok(pts) = loop_points(segs, edges) else {
        return 0.0;
    };
    if pts.len() < 3 {
        return 0.0;
    }
    let mut center = Vector3::zeros();
    for p in &pts {
        center += p.coords;
    }
    center /= pts.len() as f64;
    let mut area = Vector3::zeros();
    for i in 0..pts.len() {
        let a = pts[i].coords - center;
        let b = pts[(i + 1) % pts.len()].coords - center;
        area += a.cross(&b);
    }
    0.5 * area.dot(&normal)
}

fn reverse_segs(segs: &mut Vec<DirectedSeg>) {
    *segs = segs
        .iter()
        .rev()
        .map(|s| DirectedSeg {
            edge: s.edge,
            from: s.to,
            to: s.from,
        })
        .collect();
}

fn path_between(
    path: &[DirectedSeg],
    from: VertexKey,
    to: VertexKey,
) -> Result<Vec<DirectedSeg>, BlendError> {
    let forward =
        path.first().is_some_and(|s| s.from == from) && path.last().is_some_and(|s| s.to == to);
    if forward {
        return Ok(path.to_vec());
    }
    let backward =
        path.first().is_some_and(|s| s.from == to) && path.last().is_some_and(|s| s.to == from);
    if backward {
        let mut rev = path.to_vec();
        reverse_segs(&mut rev);
        return Ok(rev);
    }
    Err(BlendError::InvalidResult(
        "an end curve does not meet its rails".to_string(),
    ))
}

fn verify_chain(segs: &[DirectedSeg]) -> Result<(), BlendError> {
    if segs.is_empty() {
        return Err(BlendError::Missing);
    }
    for i in 0..segs.len() {
        let a = segs[i];
        let b = segs[(i + 1) % segs.len()];
        if a.to != b.from {
            return Err(BlendError::InvalidResult(
                "a face loop is not a closed chain".to_string(),
            ));
        }
    }
    Ok(())
}

fn make_loop(
    segs: &[DirectedSeg],
    edges: &BTreeMap<EdgeId, BuiltEdge>,
) -> Result<Loop, BlendError> {
    verify_chain(segs)?;
    let mut uses = Vec::with_capacity(segs.len());
    for seg in segs {
        let built = edges.get(&seg.edge).ok_or(BlendError::Missing)?;
        let sense = if built.start_k == seg.from && built.end_k == seg.to {
            Sense::Forward
        } else if built.start_k == seg.to && built.end_k == seg.from {
            Sense::Reversed
        } else {
            return Err(BlendError::InvalidResult(
                "a loop segment does not meet its edge".to_string(),
            ));
        };
        uses.push(EdgeUse {
            edge: built.id,
            sense,
        });
    }
    Ok(Loop { uses })
}

#[cfg(test)]
fn validate_result(body: &Body, t: &Tolerances) -> Result<(), BlendError> {
    validate_result_oriented(body, true, t)
}

fn validate_result_like(body: &Body, input: &Body, t: &Tolerances) -> Result<(), BlendError> {
    let expected_positive = ocad_topoalgo::solid_volume(input, SolidId(0), t)
        .map(|volume| volume >= 0.0)
        .unwrap_or(true);
    validate_result_oriented(body, expected_positive, t)
}

fn validate_result_oriented(
    body: &Body,
    expected_positive: bool,
    t: &Tolerances,
) -> Result<(), BlendError> {
    let mut usage: BTreeMap<EdgeId, Vec<(FaceId, bool)>> = BTreeMap::new();
    for i in 0..body.topo().len_faces() {
        let face = FaceId(i as u32);
        let loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        for loop_ in loops {
            for use_ in &loop_.uses {
                usage
                    .entry(use_.edge)
                    .or_default()
                    .push((face, use_.sense.is_forward()));
            }
        }
    }
    for i in 0..body.topo().len_edges() {
        let edge = EdgeId(i as u32);
        let entries = usage.get(&edge).map(Vec::as_slice).unwrap_or(&[]);
        if body
            .edge(edge)
            .map(|geometry| geometry.degenerated)
            .unwrap_or(false)
        {
            if entries.len() != 1 {
                return Err(BlendError::InvalidResult(format!(
                    "degenerated edge {edge:?} is used {} times",
                    entries.len()
                )));
            }
            continue;
        }
        let fwd = entries.iter().filter(|(_, f)| *f).count();
        let rev = entries.len() - fwd;
        if entries.len() != 2 || fwd != 1 || rev != 1 {
            let detail: Vec<String> = entries
                .iter()
                .map(|(f, forward)| {
                    let g = body.face(*f).ok();
                    let sk = g.map(|g| match &g.surface {
                        Surface::Plane(p) => format!("plane sense={} n={:?}", g.sense, p.normal()),
                        Surface::Cylinder(c) => format!("cyl sense={} r={}", g.sense, c.radius()),
                        _ => format!("other sense={}", g.sense),
                    });
                    format!("{f:?} loop_fwd={forward} {sk:?}")
                })
                .collect();
            return Err(BlendError::InvalidResult(format!(
                "edge {edge:?} is used {fwd}+{rev} times: {detail:?}"
            )));
        }
    }
    let volume = ocad_topoalgo::solid_volume(body, SolidId(0), t)
        .map_err(|_| BlendError::InvalidResult("result volume could not be measured".into()))?;
    if !volume.is_finite()
        || volume == 0.0
        || (expected_positive && volume < 0.0)
        || (!expected_positive && volume > 0.0)
    {
        return Err(BlendError::InvalidResult(
            "result volume has the wrong orientation".to_string(),
        ));
    }
    Ok(())
}

/// Cuts a convex trihedral vertex with the plane through one point on each
/// incident edge at the given distance from the vertex (O-402 vertex
/// chamfer). `distances` names the three incident edges and their distances.
pub fn vertex_chamfer(
    body: &Body,
    vertex: VertexId,
    distances: &[(EdgeId, f64)],
    t: &Tolerances,
) -> Result<Body, BlendError> {
    if body.topo().len_solids() != 1 {
        return Err(BlendError::Unsupported(
            "the first slice cuts one solid".to_string(),
        ));
    }
    let solid = body.solid(SolidId(0)).map_err(|_| BlendError::Missing)?;
    if !solid.voids.is_empty() {
        return Err(BlendError::Unsupported(
            "solids with voids are not cut yet".to_string(),
        ));
    }
    let incident_edges = body
        .topo()
        .vertex_edges(vertex)
        .ok_or(BlendError::Missing)?
        .to_vec();
    if incident_edges.len() != 3 {
        return Err(BlendError::Unsupported(
            "a vertex chamfer needs a corner of three edges".to_string(),
        ));
    }
    let mut v_edges = incident_edges;
    v_edges.sort();
    if distances.len() != 3 {
        return Err(BlendError::InvalidInput(
            "a vertex chamfer needs one distance per incident edge".to_string(),
        ));
    }
    let mut dist_map: BTreeMap<EdgeId, f64> = BTreeMap::new();
    for &(edge, distance) in distances {
        if !v_edges.contains(&edge) {
            return Err(BlendError::InvalidInput(
                "a vertex chamfer distance names an edge not at the vertex".to_string(),
            ));
        }
        if !distance.is_finite() || distance <= 0.0 {
            return Err(BlendError::InvalidInput(
                "vertex chamfer distances must be finite and positive".to_string(),
            ));
        }
        if dist_map.insert(edge, distance).is_some() {
            return Err(BlendError::InvalidInput(
                "a vertex chamfer edge is named twice".to_string(),
            ));
        }
    }
    if dist_map.len() != 3 {
        return Err(BlendError::InvalidInput(
            "a vertex chamfer needs one distance per incident edge".to_string(),
        ));
    }
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    let vpoint = body.point(vertex).map_err(|_| BlendError::Missing)?;

    let mut edge_other: BTreeMap<EdgeId, VertexId> = BTreeMap::new();
    let mut p_points: BTreeMap<EdgeId, Point3<f64>> = BTreeMap::new();
    for &edge in &v_edges {
        let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
        if !matches!(geometry.curve, Curve3::Line(_)) {
            return Err(BlendError::Unsupported(
                "the first slice cuts straight edges only".to_string(),
            ));
        }
        let start = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
        let end = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
        let other = if start == vertex {
            end
        } else if end == vertex {
            start
        } else {
            return Err(BlendError::InvalidInput(
                "an incident edge does not touch the vertex".to_string(),
            ));
        };
        let other_point = body.point(other).map_err(|_| BlendError::Missing)?;
        let delta = other_point - vpoint;
        let length = delta.norm();
        if !length.is_finite() || length <= tol {
            return Err(BlendError::Degenerate(
                "an incident edge has zero length".to_string(),
            ));
        }
        let distance = *dist_map.get(&edge).ok_or(BlendError::Missing)?;
        if distance >= length {
            return Err(BlendError::InvalidInput(
                "a vertex chamfer distance reaches past its edge".to_string(),
            ));
        }
        p_points.insert(edge, vpoint + delta * (distance / length));
        edge_other.insert(edge, other);
    }

    // Collect the planar single-loop faces and their outward normals.
    let shell_faces = body
        .solid_faces(SolidId(0))
        .map_err(|_| BlendError::Missing)?;
    let mut faces: BTreeMap<FaceId, FaceRec> = BTreeMap::new();
    let mut face_order = Vec::new();
    for use_ in shell_faces {
        let geometry = body.face(use_.face).map_err(|_| BlendError::Missing)?;
        let surface = geometry.surface.clone();
        if !matches!(surface, Surface::Plane(_)) {
            return Err(BlendError::Unsupported(
                "the first slice cuts planar faces only".to_string(),
            ));
        }
        let loops = body
            .topo()
            .face_loops(use_.face)
            .ok_or(BlendError::Missing)?;
        if loops.is_empty() {
            return Err(BlendError::Unsupported(
                "a face with no loop cannot be cut".to_string(),
            ));
        }
        let outer: Vec<bool> = if geometry.outer.len() == loops.len() {
            geometry.outer.clone()
        } else {
            (0..loops.len()).map(|index| index == 0).collect()
        };
        let outer_index = outer.iter().position(|&flag| flag).unwrap_or(0);
        let mut polygons = Vec::with_capacity(loops.len());
        for loop_ in loops {
            let mut polygon = Vec::with_capacity(loop_.uses.len());
            for use_edge in &loop_.uses {
                let start = body
                    .topo()
                    .edge_start(use_edge.edge)
                    .ok_or(BlendError::Missing)?;
                let end = body
                    .topo()
                    .edge_end(use_edge.edge)
                    .ok_or(BlendError::Missing)?;
                let (vs, _) = directed_vertices(start, end, use_edge.sense);
                polygon.push(body.point(vs).map_err(|_| BlendError::Missing)?);
            }
            polygons.push(polygon);
        }
        let normal = polygon_normal(&polygons[outer_index])
            .ok_or_else(|| BlendError::Degenerate("a planar face has no area".to_string()))?;
        faces.insert(
            use_.face,
            FaceRec {
                surface,
                normal,
                sense: geometry.sense,
                window: geometry.window,
                loops: loops.to_vec(),
                polygons,
                outer,
            },
        );
        face_order.push(use_.face);
    }
    face_order.sort();
    for i in 0..body.topo().len_edges() {
        let edge = EdgeId(i as u32);
        let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
        if !matches!(geometry.curve, Curve3::Line(_)) {
            return Err(BlendError::Unsupported(
                "the first slice cuts straight edges only".to_string(),
            ));
        }
    }

    // Faces at the vertex and the pair of incident edges each bounds.
    let mut incident_faces: BTreeMap<FaceId, (EdgeId, EdgeId)> = BTreeMap::new();
    for &fid in &face_order {
        let frec = faces.get(&fid).ok_or(BlendError::Missing)?;
        let mut transition: Option<(usize, EdgeId, EdgeId)> = None;
        for loop_ in &frec.loops {
            let uses = &loop_.uses;
            let n = uses.len();
            for index in 0..n {
                let use_ = &uses[index];
                let start = body
                    .topo()
                    .edge_start(use_.edge)
                    .ok_or(BlendError::Missing)?;
                let end = body.topo().edge_end(use_.edge).ok_or(BlendError::Missing)?;
                let (_, ve) = directed_vertices(start, end, use_.sense);
                let next = &uses[(index + 1) % n];
                let ns = body
                    .topo()
                    .edge_start(next.edge)
                    .ok_or(BlendError::Missing)?;
                let ne = body.topo().edge_end(next.edge).ok_or(BlendError::Missing)?;
                let (nvs, _) = directed_vertices(ns, ne, next.sense);
                if ve == vertex && nvs == vertex {
                    if transition.is_some() {
                        return Err(BlendError::Unsupported(
                            "a face meets the vertex more than once".to_string(),
                        ));
                    }
                    if !v_edges.contains(&use_.edge) || !v_edges.contains(&next.edge) {
                        return Err(BlendError::Unsupported(
                            "an edge at the vertex is not a loop edge of its face".to_string(),
                        ));
                    }
                    transition = Some((index, use_.edge, next.edge));
                }
            }
        }
        if let Some((_, a, b)) = transition {
            if a == b {
                return Err(BlendError::Degenerate(
                    "a face meets the vertex twice on one edge".to_string(),
                ));
            }
            incident_faces.insert(fid, (a, b));
        }
    }
    if incident_faces.len() != 3 {
        return Err(BlendError::Unsupported(
            "a vertex chamfer needs three faces at the vertex".to_string(),
        ));
    }

    // Copy the body with the vertex cut back to the three points.
    let mut builder = BodyBuilder::new();
    let mut old_vertex_map: BTreeMap<VertexId, VertexId> = BTreeMap::new();
    for i in 0..body.topo().len_vertices() {
        let v = VertexId(i as u32);
        if v == vertex {
            continue;
        }
        let id = builder.add_vertex(body.point(v).map_err(|_| BlendError::Missing)?);
        old_vertex_map.insert(v, id);
    }
    let mut p_vertex: BTreeMap<EdgeId, VertexId> = BTreeMap::new();
    for &edge in &v_edges {
        let id = builder.add_vertex(*p_points.get(&edge).ok_or(BlendError::Missing)?);
        p_vertex.insert(edge, id);
    }
    let mut edge_map: BTreeMap<EdgeId, EdgeId> = BTreeMap::new();
    let mut edge_ends: BTreeMap<EdgeId, (VertexId, VertexId)> = BTreeMap::new();
    let add_line_edge = |builder: &mut BodyBuilder,
                         map: &mut BTreeMap<EdgeId, EdgeId>,
                         ends: &mut BTreeMap<EdgeId, (VertexId, VertexId)>,
                         old: EdgeId,
                         from: VertexId,
                         to: VertexId,
                         from_point: Point3<f64>,
                         to_point: Point3<f64>|
     -> Result<EdgeId, BlendError> {
        let (curve, len) = line_curve(from_point, to_point, tol)?;
        let id = builder
            .add_edge(curve, (0.0, len), from, to, t)
            .map_err(|_| {
                BlendError::Degenerate("a vertex chamfer edge missed its vertex".to_string())
            })?;
        map.insert(old, id);
        ends.insert(id, (from, to));
        Ok(id)
    };
    for i in 0..body.topo().len_edges() {
        let edge = EdgeId(i as u32);
        let start = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
        let end = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
        let ps = body.point(start).map_err(|_| BlendError::Missing)?;
        let pe = body.point(end).map_err(|_| BlendError::Missing)?;
        if v_edges.contains(&edge) {
            let pv = *p_vertex.get(&edge).ok_or(BlendError::Missing)?;
            let other = *edge_other.get(&edge).ok_or(BlendError::Missing)?;
            let other_new = *old_vertex_map.get(&other).ok_or(BlendError::Missing)?;
            let pp = *p_points.get(&edge).ok_or(BlendError::Missing)?;
            let po = body.point(other).map_err(|_| BlendError::Missing)?;
            add_line_edge(
                &mut builder,
                &mut edge_map,
                &mut edge_ends,
                edge,
                pv,
                other_new,
                pp,
                po,
            )?;
        } else {
            let ns = *old_vertex_map.get(&start).ok_or(BlendError::Missing)?;
            let ne = *old_vertex_map.get(&end).ok_or(BlendError::Missing)?;
            add_line_edge(
                &mut builder,
                &mut edge_map,
                &mut edge_ends,
                edge,
                ns,
                ne,
                ps,
                pe,
            )?;
        }
    }

    // One base edge per incident face, joining the two trimmed edge points.
    let mut base_edges: BTreeMap<(EdgeId, EdgeId), EdgeId> = BTreeMap::new();
    for (&_fid, &(a, b)) in &incident_faces {
        let key = if a < b { (a, b) } else { (b, a) };
        if base_edges.contains_key(&key) {
            continue;
        }
        let va = *p_vertex.get(&a).ok_or(BlendError::Missing)?;
        let vb = *p_vertex.get(&b).ok_or(BlendError::Missing)?;
        let pa = *p_points.get(&a).ok_or(BlendError::Missing)?;
        let pb = *p_points.get(&b).ok_or(BlendError::Missing)?;
        let (curve, len) = line_curve(pa, pb, tol)?;
        let id = builder
            .add_edge(curve, (0.0, len), va, vb, t)
            .map_err(|_| {
                BlendError::Degenerate("a vertex chamfer base edge missed its vertex".to_string())
            })?;
        base_edges.insert(key, id);
        edge_ends.insert(id, (va, vb));
    }
    if base_edges.len() != 3 {
        return Err(BlendError::Unsupported(
            "the three incident faces do not pair the three edges".to_string(),
        ));
    }

    let use_sense = |edge: EdgeId,
                     ends: &BTreeMap<EdgeId, (VertexId, VertexId)>,
                     from: VertexId,
                     to: VertexId|
     -> Result<Sense, BlendError> {
        let &(s, e) = ends.get(&edge).ok_or(BlendError::Missing)?;
        if s == from && e == to {
            Ok(Sense::Forward)
        } else if s == to && e == from {
            Ok(Sense::Reversed)
        } else {
            Err(BlendError::InvalidResult(
                "a vertex chamfer loop is not connected".to_string(),
            ))
        }
    };

    let mut face_uses = Vec::new();
    for &fid in &face_order {
        let frec = faces.get(&fid).ok_or(BlendError::Missing)?;
        let mut new_loops = Vec::with_capacity(frec.loops.len());
        for old_loop in &frec.loops {
            let uses = &old_loop.uses;
            let n = uses.len();
            let mut new_uses = Vec::new();
            for (index, use_) in uses.iter().enumerate() {
                let edge = use_.edge;
                let start = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
                let end = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
                let (vs, ve) = directed_vertices(start, end, use_.sense);
                let map_v = |v: VertexId| -> Result<VertexId, BlendError> {
                    if v == vertex {
                        p_vertex.get(&edge).copied().ok_or(BlendError::Missing)
                    } else {
                        old_vertex_map.get(&v).copied().ok_or(BlendError::Missing)
                    }
                };
                let mvs = map_v(vs)?;
                let mve = map_v(ve)?;
                let new_edge = *edge_map.get(&edge).ok_or(BlendError::Missing)?;
                let sense = use_sense(new_edge, &edge_ends, mvs, mve)?;
                new_uses.push(EdgeUse {
                    edge: new_edge,
                    sense,
                });
                if ve == vertex {
                    let next = &uses[(index + 1) % n];
                    let key = if edge < next.edge {
                        (edge, next.edge)
                    } else {
                        (next.edge, edge)
                    };
                    let base = *base_edges.get(&key).ok_or(BlendError::Missing)?;
                    let from = *p_vertex.get(&edge).ok_or(BlendError::Missing)?;
                    let to = *p_vertex.get(&next.edge).ok_or(BlendError::Missing)?;
                    let base_sense = use_sense(base, &edge_ends, from, to)?;
                    new_uses.push(EdgeUse {
                        edge: base,
                        sense: base_sense,
                    });
                }
            }
            new_loops.push(Loop { uses: new_uses });
        }
        let face_sense = match &frec.surface {
            Surface::Plane(plane) => plane.normal().dot(&frec.normal) > 0.0,
            _ => frec.sense,
        };
        let face = builder
            .add_face(frec.surface.clone(), face_sense, new_loops, t)
            .map_err(|_| {
                BlendError::InvalidResult("a vertex chamfer face did not close".to_string())
            })?;
        if let Some(window) = frec.window {
            let _ = builder.set_face_window(face, Some(window));
        }
        if frec.outer.len() == frec.loops.len() {
            builder
                .set_face_outer(face, frec.outer.clone())
                .map_err(|_| {
                    BlendError::InvalidResult("a vertex chamfer face outer mask failed".to_string())
                })?;
        }
        face_uses.push(FaceUse {
            face,
            sense: Sense::Forward,
        });
    }

    // The triangular cut face.
    let e0 = v_edges[0];
    let e1 = v_edges[1];
    let e2 = v_edges[2];
    let p0 = *p_points.get(&e0).ok_or(BlendError::Missing)?;
    let p1 = *p_points.get(&e1).ok_or(BlendError::Missing)?;
    let p2 = *p_points.get(&e2).ok_or(BlendError::Missing)?;
    let u = (p1 - p0)
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate vertex cut".to_string()))?;
    let mut normal = (p1 - p0)
        .cross(&(p2 - p0))
        .try_normalize(1.0e-9)
        .ok_or_else(|| BlendError::Degenerate("degenerate vertex cut".to_string()))?;
    if normal.dot(&(vpoint - p0)) < 0.0 {
        normal = -normal;
    }
    let v_dir = normal.cross(&u);
    let plane = Plane::try_new(p0, u, v_dir)
        .map_err(|_| BlendError::Degenerate("invalid vertex cut plane".to_string()))?;
    let orientation = (p1 - p0).cross(&(p2 - p0)).dot(&normal);
    let order = if orientation >= 0.0 {
        [e0, e1, e2]
    } else {
        [e0, e2, e1]
    };
    let mut cut_uses = Vec::new();
    for k in 0..3 {
        let a = order[k];
        let b = order[(k + 1) % 3];
        let key = if a < b { (a, b) } else { (b, a) };
        let base = *base_edges.get(&key).ok_or(BlendError::Missing)?;
        let from = *p_vertex.get(&a).ok_or(BlendError::Missing)?;
        let to = *p_vertex.get(&b).ok_or(BlendError::Missing)?;
        let sense = use_sense(base, &edge_ends, from, to)?;
        cut_uses.push(EdgeUse { edge: base, sense });
    }
    let cut_face = builder
        .add_face(
            Surface::Plane(plane),
            true,
            vec![Loop { uses: cut_uses }],
            t,
        )
        .map_err(|_| BlendError::InvalidResult("the vertex cut face did not close".to_string()))?;
    face_uses.push(FaceUse {
        face: cut_face,
        sense: Sense::Forward,
    });

    let before =
        ocad_topoalgo::solid_volume(body, SolidId(0), t).map_err(|_| BlendError::Missing)?;
    let shell = builder
        .add_shell(face_uses, t)
        .map_err(|_| BlendError::InvalidResult("could not create the cut shell".to_string()))?;
    builder
        .add_solid(shell)
        .map_err(|_| BlendError::InvalidResult("could not create the cut solid".to_string()))?;
    let result = builder.build();
    validate_result_like(&result, body, t)?;
    let after = ocad_topoalgo::solid_volume(&result, SolidId(0), t)
        .map_err(|_| BlendError::InvalidResult("cut volume could not be measured".into()))?;
    if after >= before {
        return Err(BlendError::InvalidInput(
            "a vertex chamfer needs a convex corner".to_string(),
        ));
    }
    Ok(result)
}

fn polygon_normal(points: &[Point3<f64>]) -> Option<Vector3<f64>> {
    let p0 = points.first()?;
    let mut area = Vector3::zeros();
    for i in 0..points.len() {
        let a = points[i] - p0;
        let b = points[(i + 1) % points.len()] - p0;
        area += a.cross(&b);
    }
    area.try_normalize(1.0e-12)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use ocad_topo::SolidId;

    fn edge_between(body: &Body, a: [f64; 3], b: [f64; 3]) -> EdgeId {
        let pa = Point3::new(a[0], a[1], a[2]);
        let pb = Point3::new(b[0], b[1], b[2]);
        for i in 0..body.topo().len_edges() {
            let e = EdgeId(i as u32);
            let start = body.topo().edge_start(e).unwrap();
            let end = body.topo().edge_end(e).unwrap();
            let p0 = body.point(start).unwrap();
            let p1 = body.point(end).unwrap();
            if ((p0 - pa).norm() < 1e-9 && (p1 - pb).norm() < 1e-9)
                || ((p0 - pb).norm() < 1e-9 && (p1 - pa).norm() < 1e-9)
            {
                return e;
            }
        }
        panic!("edge not found");
    }

    #[test]
    fn trimmed_curve_unwrapping_keeps_forward_geometry_only() {
        let circle = Circle3::try_new(Point3::origin(), Vector3::x(), Vector3::y(), 2.0).unwrap();
        let trimmed = Curve3::Trimmed(Box::new(ocad_brep::TrimmedCurve3 {
            basis: Curve3::Circle(circle.clone()),
            u1: 0.25,
            u2: 1.5,
            sense: true,
        }));
        match unwrap_trimmed_curve(&trimmed) {
            Some(Curve3::Circle(converted)) => {
                assert!((converted.radius() - 2.0).abs() < 1.0e-12);
                assert!((converted.center() - circle.center()).norm() < 1.0e-12);
            }
            other => panic!("expected converted circle, got {other:?}"),
        }
        let reversed = Curve3::Trimmed(Box::new(ocad_brep::TrimmedCurve3 {
            basis: Curve3::Circle(circle),
            u1: 0.25,
            u2: 1.5,
            sense: false,
        }));
        assert!(unwrap_trimmed_curve(&reversed).is_none());
    }

    #[test]
    fn fillet_single_box_edge_volume_and_topology() {
        let body = ocad_build::prim::box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 10.0).unwrap();
        let edge = edge_between(&body, [0.0, 0.0, 0.0], [0.0, 0.0, 10.0]);
        let t = Tolerances::spike();
        let out = fillet(&body, &[edge], 2.0, &t).unwrap();
        let vol = ocad_topoalgo::solid_volume(&out, SolidId(0), &t).unwrap();
        let expected = 1000.0 - 10.0 * 4.0 * (1.0 - std::f64::consts::PI / 4.0);
        assert!(
            (vol - expected).abs() < 1e-7,
            "vol={vol} expected={expected}"
        );
        assert_eq!(out.topo().len_vertices(), 10);
        assert_eq!(out.topo().len_edges(), 15);
        assert_eq!(out.topo().len_faces(), 7);
    }

    #[test]
    fn chamfer_single_box_edge_volume() {
        let body = ocad_build::prim::box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 10.0).unwrap();
        let edge = edge_between(&body, [0.0, 0.0, 0.0], [0.0, 0.0, 10.0]);
        let t = Tolerances::spike();
        let out = chamfer(&body, &[edge], ChamferSpec::Symmetric(2.0), &t).unwrap();
        let vol = ocad_topoalgo::solid_volume(&out, SolidId(0), &t).unwrap();
        let expected = 1000.0 - 10.0 * 0.5 * 4.0;
        assert!(
            (vol - expected).abs() < 1e-7,
            "vol={vol} expected={expected}"
        );
        assert_eq!(out.topo().len_vertices(), 10);
        assert_eq!(out.topo().len_edges(), 15);
        assert_eq!(out.topo().len_faces(), 7);
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod more_tests {
    use super::*;
    use ocad_topo::SolidId;

    fn all_edges(body: &Body) -> Vec<EdgeId> {
        (0..body.topo().len_edges())
            .map(|i| EdgeId(i as u32))
            .collect()
    }

    #[test]
    fn fillet_box_all_edges_exact_volume() {
        let l = 10.0;
        let r = 1.0;
        let body = ocad_build::prim::box_solid([0.0, 0.0, 0.0], l, l, l).unwrap();
        let edges = all_edges(&body);
        let t = Tolerances::spike();
        let out = fillet(&body, &edges, r, &t).unwrap();
        let vol = ocad_topoalgo::solid_volume(&out, SolidId(0), &t).unwrap();
        let inner = (l - 2.0 * r).powi(3);
        let slabs = 6.0 * r * (l - 2.0 * r).powi(2);
        let edge_pieces = 12.0 * (l - 2.0 * r) * r * r * std::f64::consts::PI / 4.0;
        let corners = 8.0 * std::f64::consts::PI * r * r * r / 6.0;
        let expected = inner + slabs + edge_pieces + corners;
        assert!(
            (vol - expected).abs() < 1e-6,
            "vol={vol} expected={expected} diff={}",
            vol - expected
        );
        assert_eq!(out.topo().len_vertices(), 24);
        assert_eq!(out.topo().len_edges(), 48);
        assert_eq!(out.topo().len_faces(), 26);
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod mitre_tests {
    use super::*;
    use ocad_topo::SolidId;

    #[test]
    fn fillet_box_top_loop_mitre_volume() {
        let l = 10.0;
        let h = 10.0;
        let r = 1.0;
        let body = ocad_build::prim::box_solid([0.0, 0.0, 0.0], l, l, h).unwrap();
        let mut top = Vec::new();
        for i in 0..body.topo().len_edges() {
            let e = EdgeId(i as u32);
            let s = body.topo().edge_start(e).unwrap();
            let t = body.topo().edge_end(e).unwrap();
            let p0 = body.point(s).unwrap();
            let p1 = body.point(t).unwrap();
            if (p0.z - h).abs() < 1e-9 && (p1.z - h).abs() < 1e-9 {
                top.push(e);
            }
        }
        assert_eq!(top.len(), 4);
        let t = Tolerances::spike();
        let out = fillet(&body, &top, r, &t).unwrap();
        let vol = ocad_topoalgo::solid_volume(&out, SolidId(0), &t).unwrap();
        let expected = l * l * (h - r)
            + r * (l - 2.0 * r).powi(2)
            + (l - 2.0 * r) * std::f64::consts::PI * r * r
            + 8.0 * r.powi(3) / 3.0;
        assert!(
            (vol - expected).abs() < 1e-6,
            "vol={vol} expected={expected} diff={}",
            vol - expected
        );
        assert_eq!(out.topo().len_vertices(), 12);
        assert_eq!(out.topo().len_edges(), 20);
        assert_eq!(out.topo().len_faces(), 10);
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod corner_tests {
    use super::*;
    use crate::{BoolOp, boolean};
    use ocad_topo::SolidId;

    fn top_edges(body: &Body, z: f64) -> Vec<EdgeId> {
        let mut out = Vec::new();
        for i in 0..body.topo().len_edges() {
            let e = EdgeId(i as u32);
            let s = body.topo().edge_start(e).unwrap();
            let t = body.topo().edge_end(e).unwrap();
            let p0 = body.point(s).unwrap();
            let p1 = body.point(t).unwrap();
            if (p0.z - z).abs() < 1e-9 && (p1.z - z).abs() < 1e-9 {
                out.push(e);
            }
        }
        out
    }

    fn edge_between(body: &Body, a: [f64; 3], b: [f64; 3]) -> EdgeId {
        let pa = Point3::new(a[0], a[1], a[2]);
        let pb = Point3::new(b[0], b[1], b[2]);
        for i in 0..body.topo().len_edges() {
            let e = EdgeId(i as u32);
            let s = body.topo().edge_start(e).unwrap();
            let t = body.topo().edge_end(e).unwrap();
            let p0 = body.point(s).unwrap();
            let p1 = body.point(t).unwrap();
            if ((p0 - pa).norm() < 1e-8 && (p1 - pb).norm() < 1e-8)
                || ((p0 - pb).norm() < 1e-8 && (p1 - pa).norm() < 1e-8)
            {
                return e;
            }
        }
        panic!("edge not found");
    }

    #[test]
    fn chamfer_box_top_loop_mitre_volume() {
        let l = 10.0;
        let h = 10.0;
        let d = 1.0;
        let body = ocad_build::prim::box_solid([0.0, 0.0, 0.0], l, l, h).unwrap();
        let top = top_edges(&body, h);
        let t = Tolerances::spike();
        let out = chamfer(&body, &top, ChamferSpec::Symmetric(d), &t).unwrap();
        let vol = ocad_topoalgo::solid_volume(&out, SolidId(0), &t).unwrap();
        let expected = l * l * h - 2.0 * l * d * d + 4.0 * d * d * d / 3.0;
        assert!(
            (vol - expected).abs() < 1e-6,
            "vol={vol} expected={expected} diff={}",
            vol - expected
        );
        assert_eq!(out.topo().len_vertices(), 12);
        assert_eq!(out.topo().len_edges(), 20);
        assert_eq!(out.topo().len_faces(), 10);
    }

    #[test]
    fn concave_fillet_adds_material() {
        let t = Tolerances::spike();
        let outer = ocad_build::prim::box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 10.0).unwrap();
        let notch = ocad_build::prim::box_solid([5.0, 5.0, -1.0], 6.0, 6.0, 12.0).unwrap();
        let lshape = boolean(BoolOp::Cut, &outer, &notch, &t).unwrap();
        let edge = edge_between(&lshape, [5.0, 5.0, 0.0], [5.0, 5.0, 10.0]);
        let r = 1.0;
        let out = fillet(&lshape, &[edge], r, &t).unwrap();
        let before = ocad_topoalgo::solid_volume(&lshape, SolidId(0), &t).unwrap();
        let after = ocad_topoalgo::solid_volume(&out, SolidId(0), &t).unwrap();
        let added = 10.0 * r * r * (1.0 - std::f64::consts::PI / 4.0);
        assert!(
            (after - (before + added)).abs() < 1e-6,
            "before={before} after={after} added={added}"
        );
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod chamfer_all_tests {
    use super::*;
    use ocad_topo::SolidId;

    #[test]
    fn chamfer_box_all_edges_exact_volume() {
        let l = 10.0;
        let d = 1.0;
        let body = ocad_build::prim::box_solid([0.0, 0.0, 0.0], l, l, l).unwrap();
        let edges: Vec<EdgeId> = (0..body.topo().len_edges())
            .map(|i| EdgeId(i as u32))
            .collect();
        let t = Tolerances::spike();
        let out = chamfer(&body, &edges, ChamferSpec::Symmetric(d), &t).unwrap();
        let vol = ocad_topoalgo::solid_volume(&out, SolidId(0), &t).unwrap();
        let expected = l * l * l - 6.0 * l * d * d + 6.0 * d * d * d;
        assert!(
            (vol - expected).abs() < 1e-6,
            "vol={vol} expected={expected} diff={}",
            vol - expected
        );
        assert_eq!(out.topo().len_vertices(), 32);
        assert_eq!(out.topo().len_edges(), 48);
        assert_eq!(out.topo().len_faces(), 18);
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod oblique_tests {
    use super::*;
    use ocad_topo::SolidId;

    fn edge_between(body: &Body, a: [f64; 3], b: [f64; 3]) -> EdgeId {
        let pa = Point3::new(a[0], a[1], a[2]);
        let pb = Point3::new(b[0], b[1], b[2]);
        for i in 0..body.topo().len_edges() {
            let e = EdgeId(i as u32);
            let s = body.topo().edge_start(e).unwrap();
            let t = body.topo().edge_end(e).unwrap();
            let p0 = body.point(s).unwrap();
            let p1 = body.point(t).unwrap();
            if ((p0 - pa).norm() < 1e-8 && (p1 - pb).norm() < 1e-8)
                || ((p0 - pb).norm() < 1e-8 && (p1 - pa).norm() < 1e-8)
            {
                return e;
            }
        }
        panic!("edge not found");
    }

    #[test]
    fn fillet_oblique_edge_exact_volume() {
        let (x, y, z, ltx) = (10.0, 4.0, 6.0, 3.0);
        let body = ocad_build::prim::wedge_solid(x, y, z, ltx).unwrap();
        let edge = edge_between(&body, [0.0, 0.0, 0.0], [0.0, 0.0, z]);
        let r = 1.0;
        let t = Tolerances::spike();
        let before = ocad_topoalgo::solid_volume(&body, SolidId(0), &t).unwrap();
        let out = fillet(&body, &[edge], r, &t).unwrap();
        let after = ocad_topoalgo::solid_volume(&out, SolidId(0), &t).unwrap();
        let theta = y.atan2(ltx);
        let tangent = r / (0.5 * theta).tan();
        let triangle = 0.5 * tangent * tangent * theta.sin();
        let segment = 0.5 * r * r * ((std::f64::consts::PI - theta) - theta.sin());
        let removed = z * (triangle - segment);
        assert!(
            ((before - after) - removed).abs() < 1e-6,
            "removed={} expected={removed}",
            before - after
        );
    }

    #[test]
    fn chamfer_oblique_edge_exact_volume() {
        let (x, y, z, ltx) = (10.0, 4.0, 6.0, 3.0);
        let body = ocad_build::prim::wedge_solid(x, y, z, ltx).unwrap();
        let edge = edge_between(&body, [0.0, 0.0, 0.0], [0.0, 0.0, z]);
        let d = 1.0;
        let t = Tolerances::spike();
        let before = ocad_topoalgo::solid_volume(&body, SolidId(0), &t).unwrap();
        let out = chamfer(&body, &[edge], ChamferSpec::Symmetric(d), &t).unwrap();
        let after = ocad_topoalgo::solid_volume(&out, SolidId(0), &t).unwrap();
        let theta = y.atan2(ltx);
        let removed = z * 0.5 * d * d * theta.sin();
        assert!(
            ((before - after) - removed).abs() < 1e-6,
            "removed={} expected={removed}",
            before - after
        );
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod spec_tests {
    use super::*;
    use ocad_topo::SolidId;

    fn edge_between(body: &Body, a: [f64; 3], b: [f64; 3]) -> EdgeId {
        let pa = Point3::new(a[0], a[1], a[2]);
        let pb = Point3::new(b[0], b[1], b[2]);
        for i in 0..body.topo().len_edges() {
            let e = EdgeId(i as u32);
            let s = body.topo().edge_start(e).unwrap();
            let t = body.topo().edge_end(e).unwrap();
            let p0 = body.point(s).unwrap();
            let p1 = body.point(t).unwrap();
            if ((p0 - pa).norm() < 1e-8 && (p1 - pb).norm() < 1e-8)
                || ((p0 - pb).norm() < 1e-8 && (p1 - pa).norm() < 1e-8)
            {
                return e;
            }
        }
        panic!("edge not found");
    }

    #[test]
    fn chamfer_two_distances_volume() {
        let body = ocad_build::prim::box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 10.0).unwrap();
        let edge = edge_between(&body, [0.0, 0.0, 0.0], [0.0, 0.0, 10.0]);
        let t = Tolerances::spike();
        let out = chamfer(&body, &[edge], ChamferSpec::TwoDistances(1.0, 2.0), &t).unwrap();
        let vol = ocad_topoalgo::solid_volume(&out, SolidId(0), &t).unwrap();
        let expected = 1000.0 - 10.0 * 0.5 * 1.0 * 2.0;
        assert!(
            (vol - expected).abs() < 1e-6,
            "vol={vol} expected={expected}"
        );
    }

    #[test]
    fn chamfer_distance_angle_volume() {
        let body = ocad_build::prim::box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 10.0).unwrap();
        let edge = edge_between(&body, [0.0, 0.0, 0.0], [0.0, 0.0, 10.0]);
        let t = Tolerances::spike();
        let d = 1.0;
        let angle = std::f64::consts::FRAC_PI_6;
        let out = chamfer(
            &body,
            &[edge],
            ChamferSpec::DistanceAngle { distance: d, angle },
            &t,
        )
        .unwrap();
        let vol = ocad_topoalgo::solid_volume(&out, SolidId(0), &t).unwrap();
        let other = d * angle.tan();
        let expected = 1000.0 - 10.0 * 0.5 * d * other;
        assert!(
            (vol - expected).abs() < 1e-6,
            "vol={vol} expected={expected} other={other}"
        );
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod vertex_chamfer_tests {
    use super::*;
    use ocad_topo::SolidId;

    #[test]
    fn vertex_chamfer_box_corner_exact_volume() {
        let body = ocad_build::prim::box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 10.0).unwrap();
        let vertex = VertexId(0);
        // prim::box_solid vertex 0 is (0,0,h); pick the corner by point.
        for i in 0..body.topo().len_vertices() {
            let v = VertexId(i as u32);
            if (body.point(v).unwrap() - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-9 {
                let edges = body.topo().vertex_edges(v).unwrap();
                let d = 2.0;
                let spec: Vec<(EdgeId, f64)> = edges.iter().map(|&e| (e, d)).collect();
                let t = Tolerances::spike();
                let out = vertex_chamfer(&body, v, &spec, &t).unwrap();
                let vol = ocad_topoalgo::solid_volume(&out, SolidId(0), &t).unwrap();
                let expected = 1000.0 - d * d * d / 6.0;
                assert!(
                    (vol - expected).abs() < 1e-6,
                    "vol={vol} expected={expected}"
                );
                assert_eq!(out.topo().len_vertices(), 10);
                assert_eq!(out.topo().len_edges(), 15);
                assert_eq!(out.topo().len_faces(), 7);
                let _ = vertex;
                return;
            }
        }
        panic!("vertex not found");
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod quality_tests {
    use super::*;
    use ocad_topo::{FaceId, SolidId};

    fn edge_between(body: &Body, a: [f64; 3], b: [f64; 3]) -> EdgeId {
        let pa = Point3::new(a[0], a[1], a[2]);
        let pb = Point3::new(b[0], b[1], b[2]);
        for i in 0..body.topo().len_edges() {
            let e = EdgeId(i as u32);
            let s = body.topo().edge_start(e).unwrap();
            let t = body.topo().edge_end(e).unwrap();
            let p0 = body.point(s).unwrap();
            let p1 = body.point(t).unwrap();
            if ((p0 - pa).norm() < 1e-8 && (p1 - pb).norm() < 1e-8)
                || ((p0 - pb).norm() < 1e-8 && (p1 - pa).norm() < 1e-8)
            {
                return e;
            }
        }
        panic!("edge not found");
    }

    #[test]
    fn fillet_single_edge_area_and_analytic_carrier() {
        let body = ocad_build::prim::box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 10.0).unwrap();
        let edge = edge_between(&body, [0.0, 0.0, 0.0], [0.0, 0.0, 10.0]);
        let r: f64 = 2.0;
        let t = Tolerances::spike();
        let out = fillet(&body, &[edge], r, &t).unwrap();
        let area = ocad_topoalgo::solid_area(&out, SolidId(0), &t).unwrap();
        let expected = 600.0 - 2.0 * r * 10.0 + std::f64::consts::FRAC_PI_2 * r * 10.0
            - 2.0 * r * r * (1.0 - std::f64::consts::PI / 4.0);
        assert!(
            (area - expected).abs() < 1e-6,
            "area={area} expected={expected}"
        );
        let mut cylinders = 0;
        for i in 0..out.topo().len_faces() {
            let g = out.face(FaceId(i as u32)).unwrap();
            match &g.surface {
                Surface::Cylinder(c) => {
                    assert!((c.radius() - r).abs() < 1e-12);
                    cylinders += 1;
                }
                Surface::Plane(_) => {}
                _ => panic!("a fillet must stay analytic"),
            }
        }
        assert_eq!(cylinders, 1);
    }

    #[test]
    fn chamfer_single_edge_area() {
        let body = ocad_build::prim::box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 10.0).unwrap();
        let edge = edge_between(&body, [0.0, 0.0, 0.0], [0.0, 0.0, 10.0]);
        let d = 2.0;
        let t = Tolerances::spike();
        let out = chamfer(&body, &[edge], ChamferSpec::Symmetric(d), &t).unwrap();
        let area = ocad_topoalgo::solid_area(&out, SolidId(0), &t).unwrap();
        let expected = 600.0 - 2.0 * d * 10.0 + std::f64::consts::SQRT_2 * d * 10.0 - d * d;
        assert!(
            (area - expected).abs() < 1e-6,
            "area={area} expected={expected}"
        );
    }

    #[test]
    fn oversized_fillet_is_refused() {
        let body = ocad_build::prim::box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 10.0).unwrap();
        let edge = edge_between(&body, [0.0, 0.0, 0.0], [0.0, 0.0, 10.0]);
        let t = Tolerances::spike();
        assert!(fillet(&body, &[edge], 20.0, &t).is_err());
        assert!(chamfer(&body, &[edge], ChamferSpec::Symmetric(20.0), &t).is_err());
    }

    #[test]
    fn non_rim_cylinder_edge_is_refused_cleanly() {
        let body = ocad_build::prim::cylinder_solid(5.0, 10.0).unwrap();
        let seam = EdgeId(1);
        let t = Tolerances::spike();
        assert!(fillet(&body, &[seam], 1.0, &t).is_err());
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod cylinder_rim_tests {
    use super::*;
    use nalgebra::Matrix3;
    use ocad_topo::SolidId;

    fn volume(body: &Body, t: &Tolerances) -> f64 {
        ocad_topoalgo::solid_volume(body, SolidId(0), t).unwrap()
    }

    fn rim_fillet_removed(radius: f64, r: f64) -> f64 {
        2.0 * std::f64::consts::PI
            * r
            * r
            * (radius * (1.0 - std::f64::consts::PI / 4.0)
                + r * (std::f64::consts::PI / 4.0 - 5.0 / 6.0))
    }

    fn rim_chamfer_removed(radius: f64, wall: f64, cap: f64) -> f64 {
        std::f64::consts::PI * wall * cap * (radius - cap / 3.0)
    }

    #[test]
    fn top_rim_fillet_exact_volume_and_analytic_carrier() {
        let body = ocad_build::prim::cylinder_solid(3.0, 5.0).unwrap();
        let t = Tolerances::spike();
        let r = 1.0;
        let out = fillet(&body, &[EdgeId(0)], r, &t).unwrap();
        let expected = std::f64::consts::PI * 3.0 * 3.0 * 5.0 - rim_fillet_removed(3.0, r);
        let got = volume(&out, &t);
        assert!(
            (got - expected).abs() < 1e-6,
            "vol={got} expected={expected}"
        );
        assert_eq!(out.topo().len_vertices(), 3);
        assert_eq!(out.topo().len_edges(), 5);
        assert_eq!(out.topo().len_faces(), 4);
        let mut torus = 0;
        let mut cylinders = 0;
        for i in 0..out.topo().len_faces() {
            match &out.face(FaceId(i as u32)).unwrap().surface {
                Surface::Cylinder(cylinder) => {
                    assert!((cylinder.radius() - 3.0).abs() < 1e-12);
                    cylinders += 1;
                }
                Surface::Torus(surface) => {
                    assert!((surface.major_radius() - 2.0).abs() < 1e-12);
                    assert!((surface.minor_radius() - r).abs() < 1e-12);
                    torus += 1;
                }
                Surface::Plane(_) => {}
                _ => panic!("a rim fillet must stay analytic"),
            }
        }
        assert_eq!(torus, 1);
        assert_eq!(cylinders, 1);
    }

    #[test]
    fn bottom_rim_fillet_and_both_rims_exact_volume() {
        let body = ocad_build::prim::cylinder_solid(3.0, 5.0).unwrap();
        let t = Tolerances::spike();
        let r = 1.0;
        let single = fillet(&body, &[EdgeId(2)], r, &t).unwrap();
        let one = volume(&single, &t);
        assert!((one - (std::f64::consts::PI * 45.0 - rim_fillet_removed(3.0, r))).abs() < 1e-6);
        assert_eq!(single.topo().len_faces(), 4);
        let both = fillet(&body, &[EdgeId(0), EdgeId(2)], r, &t).unwrap();
        let two = volume(&both, &t);
        let expected = std::f64::consts::PI * 45.0 - 2.0 * rim_fillet_removed(3.0, r);
        assert!(
            (two - expected).abs() < 1e-6,
            "vol={two} expected={expected}"
        );
        assert_eq!(both.topo().len_vertices(), 4);
        assert_eq!(both.topo().len_edges(), 7);
        assert_eq!(both.topo().len_faces(), 5);
    }

    #[test]
    fn partial_revolution_rim_blends_match_the_sector_fraction() {
        let t = Tolerances::spike();
        let wall = RevolvedWall {
            radius_bottom: 3.0,
            radius_top: 3.0,
            height: 5.0,
        };
        let r = 1.0;
        let angle = 0.5 * std::f64::consts::PI;
        let full = build_revolved_rim_blend(
            wall,
            Some(RimBlend::Fillet { radius: r }),
            Some(RimBlend::Fillet { radius: r }),
            &t,
        )
        .unwrap();
        let sector = build_revolved_sector_rim_blend(
            wall,
            angle,
            Some(RimBlend::Fillet { radius: r }),
            Some(RimBlend::Fillet { radius: r }),
            &t,
        )
        .unwrap();
        validate_result(&sector, &t).unwrap();
        let expected = volume(&full, &t) * angle / std::f64::consts::TAU;
        let got = volume(&sector, &t);
        assert!(
            (got - expected).abs() < 1e-6,
            "sector volume={got} expected={expected}"
        );
        assert_eq!(sector.topo().len_vertices(), 10);
        assert_eq!(sector.topo().len_edges(), 15);
        assert_eq!(sector.topo().len_faces(), 7);
        let full_top =
            build_revolved_rim_blend(wall, None, Some(RimBlend::Fillet { radius: r }), &t).unwrap();
        let sector_top = build_revolved_sector_rim_blend(
            wall,
            angle,
            None,
            Some(RimBlend::Fillet { radius: r }),
            &t,
        )
        .unwrap();
        validate_result(&sector_top, &t).unwrap();
        let expected_top = volume(&full_top, &t) * angle / std::f64::consts::TAU;
        let got_top = volume(&sector_top, &t);
        assert!(
            (got_top - expected_top).abs() < 1e-6,
            "sector top volume={got_top} expected={expected_top}"
        );
    }

    #[test]
    fn profile_sector_rim_blends_scale_with_the_revolution_angle() {
        let t = Tolerances::spike();
        let half_turn = std::f64::consts::PI;
        let cases = [
            (
                RevolvedProfile::Sphere { radius: 15.0 },
                -std::f64::consts::FRAC_PI_3,
                std::f64::consts::FRAC_PI_3,
            ),
            (
                RevolvedProfile::Torus {
                    major: 10.0,
                    minor: 5.0,
                },
                0.0,
                std::f64::consts::FRAC_PI_4,
            ),
        ];
        for (profile, vmin, vmax) in cases {
            let quarter = build_revolved_sector_profile_blend(
                profile,
                vmin,
                vmax,
                0.5 * std::f64::consts::PI,
                None,
                Some(1.0),
                &t,
            )
            .unwrap();
            let half = build_revolved_sector_profile_blend(
                profile,
                vmin,
                vmax,
                half_turn,
                None,
                Some(1.0),
                &t,
            )
            .unwrap();
            validate_result(&quarter, &t).unwrap();
            validate_result(&half, &t).unwrap();
            let vq = volume(&quarter, &t);
            let vh = volume(&half, &t);
            assert!(
                (vh - 2.0 * vq).abs() < 1.0e-6 * vq.abs(),
                "half volume={vh} quarter={vq}"
            );
            assert_eq!(quarter.topo().len_faces(), 6);
        }
    }

    #[test]
    fn cylinder_rim_chamfer_specs_exact_volume() {
        let body = ocad_build::prim::cylinder_solid(3.0, 5.0).unwrap();
        let t = Tolerances::spike();
        let original = std::f64::consts::PI * 45.0;
        let sym = chamfer(&body, &[EdgeId(0)], ChamferSpec::Symmetric(1.0), &t).unwrap();
        let got = volume(&sym, &t);
        let expected = original - rim_chamfer_removed(3.0, 1.0, 1.0);
        assert!(
            (got - expected).abs() < 1e-6,
            "vol={got} expected={expected}"
        );
        assert_eq!(sym.topo().len_faces(), 4);
        let mut cones = 0;
        for i in 0..sym.topo().len_faces() {
            match &sym.face(FaceId(i as u32)).unwrap().surface {
                Surface::Cone(_) => cones += 1,
                Surface::Plane(_) | Surface::Cylinder(_) => {}
                _ => panic!("a rim chamfer must stay analytic"),
            }
        }
        assert_eq!(cones, 1);
        let bottom = chamfer(&body, &[EdgeId(2)], ChamferSpec::Symmetric(1.0), &t).unwrap();
        let got_bottom = volume(&bottom, &t);
        assert!(
            (got_bottom - expected).abs() < 1e-6,
            "vol={got_bottom} expected={expected}"
        );
        let two = chamfer(&body, &[EdgeId(0)], ChamferSpec::TwoDistances(1.0, 2.0), &t).unwrap();
        let got_two = volume(&two, &t);
        let expected_two = original - rim_chamfer_removed(3.0, 1.0, 2.0);
        assert!(
            (got_two - expected_two).abs() < 1e-6,
            "vol={got_two} expected={expected_two}"
        );
        let angled = chamfer(
            &body,
            &[EdgeId(0)],
            ChamferSpec::DistanceAngle {
                distance: 1.0,
                angle: std::f64::consts::FRAC_PI_4,
            },
            &t,
        )
        .unwrap();
        let got_angled = volume(&angled, &t);
        assert!((got_angled - expected).abs() < 1e-6);
    }

    #[test]
    fn transformed_cylinder_rim_fillet_preserves_exact_volume() {
        let base = ocad_build::prim::cylinder_solid(3.0, 5.0).unwrap();
        let rotation = Matrix3::new(1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0);
        let rigid = ocad_math::Rigid3::new(rotation, Vector3::new(10.0, -2.0, 7.0));
        let body = ocad_build::transformed_body(&base, &rigid);
        let t = Tolerances::spike();
        let r = 1.0;
        let out = fillet(&body, &[EdgeId(0)], r, &t).unwrap();
        let expected = std::f64::consts::PI * 45.0 - rim_fillet_removed(3.0, r);
        let got = volume(&out, &t);
        assert!(
            (got - expected).abs() < 1e-6,
            "vol={got} expected={expected}"
        );
        assert_eq!(out.topo().len_faces(), 4);
    }

    #[test]
    fn sequential_mixed_rim_blends_preserve_existing_and_new() {
        let base = ocad_build::prim::cylinder_solid(3.0, 5.0).unwrap();
        let t = Tolerances::spike();
        let original = std::f64::consts::PI * 45.0;
        let first = fillet(&base, &[EdgeId(0)], 1.0, &t).unwrap();
        assert!(fillet(&first, &[EdgeId(1)], 0.5, &t).is_err());
        let second = fillet(&first, &[EdgeId(0)], 1.5, &t).unwrap();
        let expected = original - rim_fillet_removed(3.0, 1.0) - rim_fillet_removed(3.0, 1.5);
        let got = volume(&second, &t);
        assert!(
            (got - expected).abs() < 1e-6,
            "vol={got} expected={expected}"
        );
        assert_eq!(second.topo().len_vertices(), 4);
        assert_eq!(second.topo().len_edges(), 7);
        assert_eq!(second.topo().len_faces(), 5);

        let chamfered = chamfer(&base, &[EdgeId(0)], ChamferSpec::Symmetric(1.0), &t).unwrap();
        let mixed = fillet(&chamfered, &[EdgeId(0)], 1.5, &t).unwrap();
        let expected_mixed =
            original - rim_chamfer_removed(3.0, 1.0, 1.0) - rim_fillet_removed(3.0, 1.5);
        let got_mixed = volume(&mixed, &t);
        assert!(
            (got_mixed - expected_mixed).abs() < 1e-6,
            "mixed vol={got_mixed} expected={expected_mixed}"
        );
        assert_eq!(mixed.topo().len_faces(), 5);

        let twice = chamfer(&chamfered, &[EdgeId(0)], ChamferSpec::Symmetric(0.5), &t).unwrap();
        let expected_twice =
            original - rim_chamfer_removed(3.0, 1.0, 1.0) - rim_chamfer_removed(3.0, 0.5, 0.5);
        let got_twice = volume(&twice, &t);
        assert!(
            (got_twice - expected_twice).abs() < 1e-6,
            "twice vol={got_twice} expected={expected_twice}"
        );

        let rotation = Matrix3::new(1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0);
        let rigid = ocad_math::Rigid3::new(rotation, Vector3::new(4.0, -3.0, 2.0));
        let transformed = ocad_build::transformed_body(&base, &rigid);
        let top = fillet(&transformed, &[EdgeId(0)], 1.0, &t).unwrap();
        let both = fillet(&top, &[EdgeId(0)], 1.5, &t).unwrap();
        let expected_both = original - rim_fillet_removed(3.0, 1.0) - rim_fillet_removed(3.0, 1.5);
        let got_both = volume(&both, &t);
        assert!(
            (got_both - expected_both).abs() < 1e-6,
            "transformed vol={got_both} expected={expected_both}"
        );
    }

    #[test]
    fn oversized_and_degenerate_cylinder_rim_blends_are_refused() {
        let body = ocad_build::prim::cylinder_solid(3.0, 5.0).unwrap();
        let t = Tolerances::spike();
        assert!(fillet(&body, &[EdgeId(0)], 3.0, &t).is_err());
        assert!(chamfer(&body, &[EdgeId(0)], ChamferSpec::Symmetric(3.0), &t).is_err());
        assert!(chamfer(&body, &[EdgeId(0)], ChamferSpec::TwoDistances(1.0, 4.0), &t).is_err());
        assert!(fillet(&body, &[EdgeId(1)], 1.0, &t).is_err());
        let short = ocad_build::prim::cylinder_solid(3.0, 1.5).unwrap();
        assert!(fillet(&short, &[EdgeId(0), EdgeId(2)], 1.0, &t).is_err());
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod cone_rim_tests {
    use super::*;
    use nalgebra::Matrix3;
    use ocad_topo::SolidId;

    fn volume(body: &Body, t: &Tolerances) -> f64 {
        ocad_topoalgo::solid_volume(body, SolidId(0), t).unwrap()
    }

    fn frustum_volume(r0: f64, r1: f64, h: f64) -> f64 {
        std::f64::consts::PI * h * (r0 * r0 + r0 * r1 + r1 * r1) / 3.0
    }

    fn cone_fillet_removed(r0: f64, r1: f64, h: f64, top: bool, r: f64) -> f64 {
        let alpha = (r1 - r0).atan2(h);
        let sin_a = alpha.sin();
        let phi = if top {
            std::f64::consts::FRAC_PI_2 - alpha
        } else {
            std::f64::consts::FRAC_PI_2 + alpha
        };
        let rho_v = if top { r1 } else { r0 };
        let z_v = if top { h } else { 0.0 };
        let t = r / (0.5 * phi).tan();
        let rho_cap = rho_v - t;
        let (rho_wall, z_c) = if top {
            (rho_v - t * sin_a, z_v - r)
        } else {
            (rho_v + t * sin_a, z_v + r)
        };
        let sigma = std::f64::consts::PI - phi;
        let area_tri = 0.5 * t * t * phi.sin();
        let area_seg = 0.5 * r * r * (sigma - sigma.sin());
        let centroid_tri = (rho_v + rho_cap + rho_wall) / 3.0;
        let d = ((rho_v - rho_cap).powi(2) + (z_v - z_c).powi(2)).sqrt();
        let e_radial = (rho_v - rho_cap) / d;
        let d_seg = 4.0 * r * (0.5 * sigma).sin().powi(3) / (3.0 * (sigma - sigma.sin()));
        let centroid_seg = rho_cap + d_seg * e_radial;
        let moment = area_tri * centroid_tri - area_seg * centroid_seg;
        2.0 * std::f64::consts::PI * moment
    }

    fn cone_chamfer_removed(r0: f64, r1: f64, h: f64, top: bool, d_wall: f64, d_cap: f64) -> f64 {
        let alpha = (r1 - r0).atan2(h);
        let sin_a = alpha.sin();
        let phi = if top {
            std::f64::consts::FRAC_PI_2 - alpha
        } else {
            std::f64::consts::FRAC_PI_2 + alpha
        };
        let rho_v = if top { r1 } else { r0 };
        let rho_cap = rho_v - d_cap;
        let rho_wall = if top {
            rho_v - d_wall * sin_a
        } else {
            rho_v + d_wall * sin_a
        };
        let area = 0.5 * d_cap * d_wall * phi.sin();
        let centroid = (rho_v + rho_cap + rho_wall) / 3.0;
        2.0 * std::f64::consts::PI * area * centroid
    }

    fn count_surface(body: &Body, predicate: impl Fn(&Surface) -> bool) -> usize {
        (0..body.topo().len_faces())
            .filter(|&i| predicate(&body.face(FaceId(i as u32)).unwrap().surface))
            .count()
    }

    #[test]
    fn cone_rim_fillet_exact_volume_carriers_and_both_orientations() {
        let t = Tolerances::spike();
        let r = 0.5;
        let base = frustum_volume(1.0, 3.0, 4.0);
        let widening = ocad_build::prim::cone_solid(1.0, 3.0, 4.0).unwrap();
        let top = fillet(&widening, &[EdgeId(0)], r, &t).unwrap();
        let expected_top = base - cone_fillet_removed(1.0, 3.0, 4.0, true, r);
        let got_top = volume(&top, &t);
        assert!(
            (got_top - expected_top).abs() < 1e-6,
            "top vol={got_top} expected={expected_top}"
        );
        assert_eq!(top.topo().len_vertices(), 3);
        assert_eq!(top.topo().len_edges(), 5);
        assert_eq!(top.topo().len_faces(), 4);
        assert_eq!(count_surface(&top, |s| matches!(s, Surface::Torus(_))), 1);
        assert_eq!(count_surface(&top, |s| matches!(s, Surface::Cone(_))), 1);
        assert_eq!(count_surface(&top, |s| matches!(s, Surface::Plane(_))), 2);
        let torus = (0..top.topo().len_faces())
            .find_map(|i| match &top.face(FaceId(i as u32)).unwrap().surface {
                Surface::Torus(surface) => Some(surface),
                _ => None,
            })
            .unwrap();
        assert!((torus.minor_radius() - r).abs() < 1e-9);

        let bottom = fillet(&widening, &[EdgeId(2)], r, &t).unwrap();
        let expected_bottom = base - cone_fillet_removed(1.0, 3.0, 4.0, false, r);
        let got_bottom = volume(&bottom, &t);
        assert!(
            (got_bottom - expected_bottom).abs() < 1e-6,
            "bottom vol={got_bottom} expected={expected_bottom}"
        );
        assert_eq!(bottom.topo().len_faces(), 4);

        let both = fillet(&widening, &[EdgeId(0), EdgeId(2)], r, &t).unwrap();
        let expected_both = base
            - cone_fillet_removed(1.0, 3.0, 4.0, true, r)
            - cone_fillet_removed(1.0, 3.0, 4.0, false, r);
        let got_both = volume(&both, &t);
        assert!(
            (got_both - expected_both).abs() < 1e-6,
            "both vol={got_both} expected={expected_both}"
        );
        assert_eq!(both.topo().len_vertices(), 4);
        assert_eq!(both.topo().len_edges(), 7);
        assert_eq!(both.topo().len_faces(), 5);

        let narrowing = ocad_build::prim::cone_solid(3.0, 1.0, 4.0).unwrap();
        let small_top = fillet(&narrowing, &[EdgeId(0)], r, &t).unwrap();
        let expected_small = base - cone_fillet_removed(1.0, 3.0, 4.0, false, r);
        let got_small = volume(&small_top, &t);
        assert!(
            (got_small - expected_small).abs() < 1e-6,
            "narrow top vol={got_small} expected={expected_small}"
        );
        let large_bottom = fillet(&narrowing, &[EdgeId(2)], r, &t).unwrap();
        let expected_large = base - cone_fillet_removed(1.0, 3.0, 4.0, true, r);
        let got_large = volume(&large_bottom, &t);
        assert!(
            (got_large - expected_large).abs() < 1e-6,
            "narrow bottom vol={got_large} expected={expected_large}"
        );
    }

    #[test]
    fn transformed_cone_rim_fillet_preserves_exact_volume() {
        let base = ocad_build::prim::cone_solid(1.0, 3.0, 4.0).unwrap();
        let rotation = Matrix3::new(1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0);
        let rigid = ocad_math::Rigid3::new(rotation, Vector3::new(-3.0, 5.0, 2.0));
        let body = ocad_build::transformed_body(&base, &rigid);
        let t = Tolerances::spike();
        let r = 0.5;
        let out = fillet(&body, &[EdgeId(0)], r, &t).unwrap();
        let expected = frustum_volume(1.0, 3.0, 4.0) - cone_fillet_removed(1.0, 3.0, 4.0, true, r);
        let got = volume(&out, &t);
        assert!(
            (got - expected).abs() < 1e-6,
            "vol={got} expected={expected}"
        );
        assert_eq!(out.topo().len_faces(), 4);
    }

    #[test]
    fn cone_rim_chamfer_specs_exact_volume_and_surfaces() {
        let t = Tolerances::spike();
        let body = ocad_build::prim::cone_solid(1.0, 3.0, 4.0).unwrap();
        let base = frustum_volume(1.0, 3.0, 4.0);
        let d = 0.5;
        let top = chamfer(&body, &[EdgeId(0)], ChamferSpec::Symmetric(d), &t).unwrap();
        let expected_top = base - cone_chamfer_removed(1.0, 3.0, 4.0, true, d, d);
        let got_top = volume(&top, &t);
        assert!(
            (got_top - expected_top).abs() < 1e-6,
            "top vol={got_top} expected={expected_top}"
        );
        assert_eq!(top.topo().len_faces(), 4);
        assert_eq!(count_surface(&top, |s| matches!(s, Surface::Cone(_))), 2);

        let bottom = chamfer(&body, &[EdgeId(2)], ChamferSpec::Symmetric(d), &t).unwrap();
        let expected_bottom = base - cone_chamfer_removed(1.0, 3.0, 4.0, false, d, d);
        let got_bottom = volume(&bottom, &t);
        assert!(
            (got_bottom - expected_bottom).abs() < 1e-6,
            "bottom vol={got_bottom} expected={expected_bottom}"
        );
        let both = chamfer(
            &body,
            &[EdgeId(0), EdgeId(2)],
            ChamferSpec::Symmetric(d),
            &t,
        )
        .unwrap();
        let expected_both = base
            - cone_chamfer_removed(1.0, 3.0, 4.0, true, d, d)
            - cone_chamfer_removed(1.0, 3.0, 4.0, false, d, d);
        let got_both = volume(&both, &t);
        assert!(
            (got_both - expected_both).abs() < 1e-6,
            "both vol={got_both} expected={expected_both}"
        );
        assert_eq!(both.topo().len_faces(), 5);
        assert_eq!(both.topo().len_vertices(), 4);
        assert_eq!(both.topo().len_edges(), 7);

        let two = chamfer(&body, &[EdgeId(0)], ChamferSpec::TwoDistances(0.4, 0.7), &t).unwrap();
        let expected_two = base - cone_chamfer_removed(1.0, 3.0, 4.0, true, 0.4, 0.7);
        let got_two = volume(&two, &t);
        assert!(
            (got_two - expected_two).abs() < 1e-6,
            "two vol={got_two} expected={expected_two}"
        );
        let swapped =
            chamfer(&body, &[EdgeId(0)], ChamferSpec::TwoDistances(0.7, 0.4), &t).unwrap();
        let expected_swapped = base - cone_chamfer_removed(1.0, 3.0, 4.0, true, 0.7, 0.4);
        let got_swapped = volume(&swapped, &t);
        assert!(
            (got_swapped - expected_swapped).abs() < 1e-6,
            "swapped vol={got_swapped} expected={expected_swapped}"
        );

        let alpha = (3.0_f64 - 1.0_f64).atan2(4.0);
        let phi_top = std::f64::consts::FRAC_PI_2 - alpha;
        let angle_top = 0.5 * (std::f64::consts::PI - phi_top);
        let angled_top = chamfer(
            &body,
            &[EdgeId(0)],
            ChamferSpec::DistanceAngle {
                distance: d,
                angle: angle_top,
            },
            &t,
        )
        .unwrap();
        let got_angled_top = volume(&angled_top, &t);
        assert!(
            (got_angled_top - expected_top).abs() < 1e-6,
            "angled top vol={got_angled_top} expected={expected_top}"
        );
        let phi_bottom = std::f64::consts::FRAC_PI_2 + alpha;
        let angle_bottom = 0.5 * (std::f64::consts::PI - phi_bottom);
        let angled_bottom = chamfer(
            &body,
            &[EdgeId(2)],
            ChamferSpec::DistanceAngle {
                distance: d,
                angle: angle_bottom,
            },
            &t,
        )
        .unwrap();
        let got_angled_bottom = volume(&angled_bottom, &t);
        assert!(
            (got_angled_bottom - expected_bottom).abs() < 1e-6,
            "angled bottom vol={got_angled_bottom} expected={expected_bottom}"
        );

        let sin_a = 2.0 / 20.0_f64.sqrt();
        let wall_d = 1.0;
        let cap_d = wall_d * sin_a;
        let cylinder_band = chamfer(
            &body,
            &[EdgeId(0)],
            ChamferSpec::TwoDistances(wall_d, cap_d),
            &t,
        )
        .unwrap();
        let expected_cylinder = base - cone_chamfer_removed(1.0, 3.0, 4.0, true, wall_d, cap_d);
        let got_cylinder = volume(&cylinder_band, &t);
        assert!(
            (got_cylinder - expected_cylinder).abs() < 1e-6,
            "cyl band vol={got_cylinder} expected={expected_cylinder}"
        );
        assert_eq!(
            count_surface(&cylinder_band, |s| matches!(s, Surface::Cylinder(_))),
            1
        );
        assert_eq!(
            count_surface(&cylinder_band, |s| matches!(s, Surface::Cone(_))),
            1
        );
    }

    #[test]
    fn sequential_cone_rim_blends_preserve_existing_and_new() {
        let base = ocad_build::prim::cone_solid(1.0, 3.0, 4.0).unwrap();
        let t = Tolerances::spike();
        let original = frustum_volume(1.0, 3.0, 4.0);
        let first = fillet(&base, &[EdgeId(0)], 0.5, &t).unwrap();
        let second = fillet(&first, &[EdgeId(0)], 0.6, &t).unwrap();
        let expected = original
            - cone_fillet_removed(1.0, 3.0, 4.0, true, 0.5)
            - cone_fillet_removed(1.0, 3.0, 4.0, false, 0.6);
        let got = volume(&second, &t);
        assert!(
            (got - expected).abs() < 1e-6,
            "cone sequential vol={got} expected={expected}"
        );
        assert_eq!(second.topo().len_vertices(), 4);
        assert_eq!(second.topo().len_edges(), 7);
        assert_eq!(second.topo().len_faces(), 5);

        let chamfered = chamfer(&base, &[EdgeId(0)], ChamferSpec::Symmetric(0.5), &t).unwrap();
        let mixed = fillet(&chamfered, &[EdgeId(0)], 0.6, &t).unwrap();
        let expected_mixed = original
            - cone_chamfer_removed(1.0, 3.0, 4.0, true, 0.5, 0.5)
            - cone_fillet_removed(1.0, 3.0, 4.0, false, 0.6);
        let got_mixed = volume(&mixed, &t);
        assert!(
            (got_mixed - expected_mixed).abs() < 1e-6,
            "cone mixed vol={got_mixed} expected={expected_mixed}"
        );
        assert_eq!(mixed.topo().len_faces(), 5);
    }

    #[test]
    fn oversized_and_seam_cone_rim_blends_are_refused() {
        let body = ocad_build::prim::cone_solid(1.0, 3.0, 4.0).unwrap();
        let t = Tolerances::spike();
        assert!(fillet(&body, &[EdgeId(0)], 3.0, &t).is_err());
        assert!(chamfer(&body, &[EdgeId(0)], ChamferSpec::Symmetric(3.0), &t).is_err());
        assert!(chamfer(&body, &[EdgeId(0)], ChamferSpec::TwoDistances(1.0, 4.0), &t).is_err());
        assert!(fillet(&body, &[EdgeId(1)], 0.2, &t).is_err());
        let short = ocad_build::prim::cone_solid(1.0, 3.0, 0.8).unwrap();
        assert!(fillet(&short, &[EdgeId(0), EdgeId(2)], 0.5, &t).is_err());
    }

    #[test]
    fn apex_cone_rim_fillet_and_chamfer_exact_volume() {
        let t = Tolerances::spike();
        let body = ocad_build::prim::cone_solid(3.0, 0.0, 4.0).unwrap();
        let original = std::f64::consts::PI * 3.0 * 3.0 * 4.0 / 3.0;
        let r = 0.5;
        let rounded = fillet(&body, &[EdgeId(0)], r, &t).unwrap();
        let expected_rounded = original - cone_fillet_removed(0.0, 3.0, 4.0, true, r);
        let got_rounded = volume(&rounded, &t);
        assert!(
            (got_rounded - expected_rounded).abs() < 1e-6,
            "apex fillet vol={got_rounded} expected={expected_rounded}"
        );
        assert_eq!(rounded.topo().len_vertices(), 3);
        assert_eq!(rounded.topo().len_edges(), 5);
        assert_eq!(rounded.topo().len_faces(), 3);
        assert_eq!(
            count_surface(&rounded, |s| matches!(s, Surface::Torus(_))),
            1
        );
        assert_eq!(
            count_surface(&rounded, |s| matches!(s, Surface::Cone(_))),
            1
        );
        assert_eq!(
            count_surface(&rounded, |s| matches!(s, Surface::Plane(_))),
            1
        );

        let d = 0.5;
        let chamfered = chamfer(&body, &[EdgeId(0)], ChamferSpec::Symmetric(d), &t).unwrap();
        let expected_chamfered = original - cone_chamfer_removed(0.0, 3.0, 4.0, true, d, d);
        let got_chamfered = volume(&chamfered, &t);
        assert!(
            (got_chamfered - expected_chamfered).abs() < 1e-6,
            "apex chamfer vol={got_chamfered} expected={expected_chamfered}"
        );
        assert_eq!(chamfered.topo().len_faces(), 3);
        assert_eq!(
            count_surface(&chamfered, |s| matches!(s, Surface::Cone(_))),
            2
        );

        let two = chamfer(&body, &[EdgeId(0)], ChamferSpec::TwoDistances(0.4, 0.7), &t).unwrap();
        let expected_two = original - cone_chamfer_removed(0.0, 3.0, 4.0, true, 0.4, 0.7);
        let got_two = volume(&two, &t);
        assert!(
            (got_two - expected_two).abs() < 1e-6,
            "apex two-distance vol={got_two} expected={expected_two}"
        );

        let rotation = Matrix3::new(1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0);
        let rigid = ocad_math::Rigid3::new(rotation, Vector3::new(2.0, -4.0, 1.0));
        let transformed = ocad_build::transformed_body(&body, &rigid);
        let transformed_out = fillet(&transformed, &[EdgeId(0)], r, &t).unwrap();
        let got_transformed = volume(&transformed_out, &t);
        assert!(
            (got_transformed - expected_rounded).abs() < 1e-6,
            "transformed apex vol={got_transformed} expected={expected_rounded}"
        );
        assert_eq!(transformed_out.topo().len_faces(), 3);

        assert!(fillet(&body, &[EdgeId(0)], 2.0, &t).is_err());
        assert!(chamfer(&body, &[EdgeId(0)], ChamferSpec::Symmetric(3.0), &t).is_err());
        assert!(fillet(&body, &[EdgeId(1)], r, &t).is_err());
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod hole_rim_tests {
    use super::*;
    use crate::boolean::{BoolOp, boolean as run_boolean};
    use nalgebra::Matrix3;
    use ocad_topo::SolidId;

    fn volume(body: &Body, t: &Tolerances) -> f64 {
        ocad_topoalgo::solid_volume(body, SolidId(0), t).unwrap()
    }

    fn box_with_hole() -> Body {
        let t = Tolerances::spike();
        let box_body = ocad_build::prim::box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 4.0).unwrap();
        let cylinder_base = ocad_build::prim::cylinder_solid(2.0, 6.0).unwrap();
        let shift = ocad_math::Rigid3::new(Matrix3::identity(), Vector3::new(5.0, 5.0, -1.0));
        let cylinder = ocad_build::transformed_body(&cylinder_base, &shift);
        run_boolean(BoolOp::Cut, &box_body, &cylinder, &t).unwrap()
    }

    fn top_hole_rim(body: &Body) -> EdgeId {
        for i in 0..body.topo().len_edges() {
            let edge = EdgeId(i as u32);
            let Ok(geometry) = body.edge(edge) else {
                continue;
            };
            let Curve3::Circle(circle) = &geometry.curve else {
                continue;
            };
            let center = circle.center();
            if (center.x - 5.0).abs() < 1.0e-6
                && (center.y - 5.0).abs() < 1.0e-6
                && (center.z - 4.0).abs() < 1.0e-6
                && (circle.radius() - 2.0).abs() < 1.0e-6
            {
                return edge;
            }
        }
        panic!("top hole rim edge not found");
    }

    fn hole_fillet_removed(radius: f64, r: f64) -> f64 {
        let area_tri = 0.5 * r * r;
        let area_seg = 0.5 * r * r * (std::f64::consts::FRAC_PI_2 - 1.0);
        let centroid_tri = (radius + (radius + r) + radius) / 3.0;
        let d_seg = 4.0 * r * (std::f64::consts::FRAC_PI_4).sin().powi(3)
            / (3.0 * (std::f64::consts::FRAC_PI_2 - 1.0));
        let centroid_seg = radius + r - d_seg / std::f64::consts::SQRT_2;
        2.0 * std::f64::consts::PI * (area_tri * centroid_tri - area_seg * centroid_seg)
    }

    #[test]
    fn hole_rim_fillet_and_chamfer_on_a_plate_exact_volume() {
        let t = Tolerances::spike();
        let body = box_with_hole();
        let rim = top_hole_rim(&body);
        let original = 400.0 - std::f64::consts::PI * 16.0;
        let r = 0.5;
        let rounded = fillet(&body, &[rim], r, &t).unwrap();
        let expected = original - hole_fillet_removed(2.0, r);
        let got = volume(&rounded, &t);
        assert!(
            (got - expected).abs() < 1e-6,
            "hole fillet vol={got} expected={expected}"
        );
        let torus_count = (0..rounded.topo().len_faces())
            .filter(|&i| {
                matches!(
                    rounded.face(FaceId(i as u32)).unwrap().surface,
                    Surface::Torus(_)
                )
            })
            .count();
        assert_eq!(torus_count, 1);

        let d = 0.5;
        let chamfered = chamfer(&body, &[rim], ChamferSpec::Symmetric(d), &t).unwrap();
        let removed = 2.0 * std::f64::consts::PI * (0.5 * d * d) * (2.0 + d / 3.0);
        let expected_chamfer = original - removed;
        let got_chamfer = volume(&chamfered, &t);
        assert!(
            (got_chamfer - expected_chamfer).abs() < 1e-6,
            "hole chamfer vol={got_chamfer} expected={expected_chamfer}"
        );
        assert!((0..chamfered.topo().len_faces()).any(|i| matches!(
            chamfered.face(FaceId(i as u32)).unwrap().surface,
            Surface::Cone(_) | Surface::Cylinder(_)
        )));
        assert!(fillet(&body, &[rim], 5.0, &t).is_err());
    }
    fn bottom_hole_rim(body: &Body) -> EdgeId {
        for i in 0..body.topo().len_edges() {
            let edge = EdgeId(i as u32);
            let Ok(geometry) = body.edge(edge) else {
                continue;
            };
            let Curve3::Circle(circle) = &geometry.curve else {
                continue;
            };
            let center = circle.center();
            if (center.x - 5.0).abs() < 1.0e-6
                && (center.y - 5.0).abs() < 1.0e-6
                && center.z.abs() < 1.0e-6
                && (circle.radius() - 2.0).abs() < 1.0e-6
            {
                return edge;
            }
        }
        panic!("bottom hole rim edge not found");
    }

    #[test]
    fn both_hole_rims_selected_in_one_call_exact_volume() {
        let t = Tolerances::spike();
        let body = box_with_hole();
        let top = top_hole_rim(&body);
        let bottom = bottom_hole_rim(&body);
        let original = 400.0 - std::f64::consts::PI * 16.0;
        let r = 0.5;
        let both = fillet(&body, &[top, bottom], r, &t).unwrap();
        let expected = original - 2.0 * hole_fillet_removed(2.0, r);
        let got = volume(&both, &t);
        assert!(
            (got - expected).abs() < 1e-6,
            "both hole rims vol={got} expected={expected}"
        );
        assert_eq!(both.topo().len_vertices(), body.topo().len_vertices() + 2);
        assert_eq!(both.topo().len_edges(), body.topo().len_edges() + 4);
        assert_eq!(both.topo().len_faces(), body.topo().len_faces() + 2);
    }

    fn box_with_boss() -> Body {
        let t = Tolerances::spike();
        let box_body = ocad_build::prim::box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 4.0).unwrap();
        let cylinder_base = ocad_build::prim::cylinder_solid(2.0, 6.0).unwrap();
        let shift = ocad_math::Rigid3::new(Matrix3::identity(), Vector3::new(5.0, 5.0, 1.0));
        let cylinder = ocad_build::transformed_body(&cylinder_base, &shift);
        run_boolean(BoolOp::Fuse, &box_body, &cylinder, &t).unwrap()
    }

    fn boss_rim(body: &Body, z: f64) -> EdgeId {
        for i in 0..body.topo().len_edges() {
            let edge = EdgeId(i as u32);
            let Ok(geometry) = body.edge(edge) else {
                continue;
            };
            let Curve3::Circle(circle) = &geometry.curve else {
                continue;
            };
            let center = circle.center();
            if (center.x - 5.0).abs() < 1.0e-6
                && (center.y - 5.0).abs() < 1.0e-6
                && (center.z - z).abs() < 1.0e-6
                && (circle.radius() - 2.0).abs() < 1.0e-6
            {
                return edge;
            }
        }
        panic!("boss rim at z={z} not found");
    }

    fn rim_faces(body: &Body, edge: EdgeId) -> (FaceId, FaceId) {
        let mut faces = Vec::new();
        for i in 0..body.topo().len_faces() {
            let face = FaceId(i as u32);
            let loops = body.topo().face_loops(face).unwrap();
            if loops
                .iter()
                .any(|lp| lp.uses.iter().any(|use_| use_.edge == edge))
            {
                faces.push(face);
            }
        }
        assert_eq!(faces.len(), 2);
        if matches!(body.face(faces[0]).unwrap().surface, Surface::Plane(_)) {
            (faces[0], faces[1])
        } else {
            (faces[1], faces[0])
        }
    }

    fn boss_fillet_section(radius: f64, r: f64) -> f64 {
        let area = r * r * (1.0 - std::f64::consts::PI / 4.0);
        radius * area + r * r * r * (5.0 / 6.0 - std::f64::consts::PI / 4.0)
    }

    fn boss_top_fillet_section(radius: f64, r: f64) -> f64 {
        let area = r * r * (1.0 - std::f64::consts::PI / 4.0);
        radius * area - r * r * r * (5.0 / 6.0 - std::f64::consts::PI / 4.0)
    }

    #[test]
    fn boss_rims_fillet_and_chamfer_exact_volume() {
        let t = Tolerances::spike();
        let body = box_with_boss();
        let base = boss_rim(&body, 4.0);
        let top = boss_rim(&body, 7.0);
        let original = 400.0 + 12.0 * std::f64::consts::PI;
        let r = 0.5;
        assert!((volume(&body, &t) - original).abs() < 1e-6);
        let rounded_base = fillet(&body, &[base], r, &t).unwrap();
        let added = 2.0 * std::f64::consts::PI * boss_fillet_section(2.0, r);
        let got_base = volume(&rounded_base, &t);
        assert!(
            (got_base - (original + added)).abs() < 1e-6,
            "boss base fillet vol={got_base} expected={}",
            original + added
        );
        assert!((0..rounded_base.topo().len_faces()).any(|i| matches!(
            rounded_base.face(FaceId(i as u32)).unwrap().surface,
            Surface::Torus(_)
        )));

        let rounded_top = fillet(&body, &[top], r, &t).unwrap();
        let removed = 2.0 * std::f64::consts::PI * boss_top_fillet_section(2.0, r);
        let got_top = volume(&rounded_top, &t);
        assert!(
            (got_top - (original - removed)).abs() < 1e-6,
            "boss top fillet vol={got_top} expected={}",
            original - removed
        );

        let d = 0.5;
        let base_chamfer = chamfer(&body, &[base], ChamferSpec::Symmetric(d), &t).unwrap();
        let added_chamfer = std::f64::consts::PI * d * d * (2.0 + d / 3.0);
        let got_base_chamfer = volume(&base_chamfer, &t);
        assert!(
            (got_base_chamfer - (original + added_chamfer)).abs() < 1e-6,
            "boss base chamfer vol={got_base_chamfer} expected={}",
            original + added_chamfer
        );
        let top_chamfer = chamfer(&body, &[top], ChamferSpec::Symmetric(d), &t).unwrap();
        let removed_chamfer = std::f64::consts::PI * d * d * (2.0 - d / 3.0);
        let got_top_chamfer = volume(&top_chamfer, &t);
        assert!(
            (got_top_chamfer - (original - removed_chamfer)).abs() < 1e-6,
            "boss top chamfer vol={got_top_chamfer} expected={}",
            original - removed_chamfer
        );

        let (plane_face, cylinder_face) = rim_faces(&body, base);
        let (dw, dc) = if cylinder_face < plane_face {
            (0.6, 0.4)
        } else {
            (0.4, 0.6)
        };
        let base_two = chamfer(&body, &[base], ChamferSpec::TwoDistances(0.6, 0.4), &t).unwrap();
        let added_two = std::f64::consts::PI * dw * dc * (2.0 + dc / 3.0);
        let got_two = volume(&base_two, &t);
        assert!(
            (got_two - (original + added_two)).abs() < 1e-6,
            "boss base two-distance chamfer vol={got_two} expected={}",
            original + added_two
        );

        let base_angle = chamfer(
            &body,
            &[base],
            ChamferSpec::DistanceAngle {
                distance: d,
                angle: std::f64::consts::FRAC_PI_4,
            },
            &t,
        )
        .unwrap();
        let got_angle = volume(&base_angle, &t);
        assert!(
            (got_angle - (original + added_chamfer)).abs() < 1e-6,
            "boss base angle chamfer vol={got_angle} expected={}",
            original + added_chamfer
        );
    }

    #[test]
    fn transformed_boss_base_rim_fillet_exact_volume() {
        let t = Tolerances::spike();
        let body = box_with_boss();
        let rotation = Matrix3::from_columns(&[
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(-1.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
        ]);
        let rigid = ocad_math::Rigid3::new(rotation, Vector3::new(3.0, -2.0, 7.0));
        let moved = ocad_build::transformed_body(&body, &rigid);
        let center = rigid.apply_point(Point3::new(5.0, 5.0, 4.0));
        let base = (0..moved.topo().len_edges())
            .map(|i| EdgeId(i as u32))
            .find(|&edge| {
                let Ok(geometry) = moved.edge(edge) else {
                    return false;
                };
                let Curve3::Circle(circle) = &geometry.curve else {
                    return false;
                };
                (circle.center() - center).norm() < 1.0e-6 && (circle.radius() - 2.0).abs() < 1.0e-6
            })
            .expect("transformed boss base rim not found");
        let original = 400.0 + 12.0 * std::f64::consts::PI;
        let r = 0.5;
        let rounded = fillet(&moved, &[base], r, &t).unwrap();
        let added = 2.0 * std::f64::consts::PI * boss_fillet_section(2.0, r);
        let got = volume(&rounded, &t);
        assert!(
            (got - (original + added)).abs() < 1e-6,
            "transformed boss base fillet vol={got} expected={}",
            original + added
        );
    }

    #[test]
    fn both_boss_rims_selected_in_one_call_exact_volume() {
        let t = Tolerances::spike();
        let body = box_with_boss();
        let base = boss_rim(&body, 4.0);
        let top = boss_rim(&body, 7.0);
        let original = 400.0 + 12.0 * std::f64::consts::PI;
        let r = 0.5;
        let both = fillet(&body, &[base, top], r, &t).unwrap();
        let added = 2.0 * std::f64::consts::PI * boss_fillet_section(2.0, r);
        let removed = 2.0 * std::f64::consts::PI * boss_top_fillet_section(2.0, r);
        let got = volume(&both, &t);
        assert!(
            (got - (original + added - removed)).abs() < 1e-6,
            "both boss rims vol={got} expected={}",
            original + added - removed
        );
        assert_eq!(both.topo().len_vertices(), body.topo().len_vertices() + 2);
        assert_eq!(both.topo().len_edges(), body.topo().len_edges() + 4);
        assert_eq!(both.topo().len_faces(), body.topo().len_faces() + 2);
    }

    fn cone_boss_plate() -> Body {
        let t = Tolerances::spike();
        let mut b = BodyBuilder::new();
        let v_out_b = b.add_vertex_with_tolerance(Point3::new(5.0, 0.0, 0.0), t.linear);
        let v_out_t = b.add_vertex_with_tolerance(Point3::new(5.0, 0.0, 4.0), t.linear);
        let v_cone_b = b.add_vertex_with_tolerance(Point3::new(2.5, 0.0, 4.0), t.linear);
        let v_cone_t = b.add_vertex_with_tolerance(Point3::new(3.0, 0.0, 5.0), t.linear);
        let x = Vector3::new(1.0, 0.0, 0.0);
        let y = Vector3::new(0.0, 1.0, 0.0);
        let z = Vector3::new(0.0, 0.0, 1.0);
        let circle = |center: Point3<f64>, radius: f64| {
            Curve3::Circle(Circle3::try_new(center, x, y, radius).unwrap())
        };
        let e_out_b = b
            .add_edge(
                circle(Point3::new(0.0, 0.0, 0.0), 5.0),
                (0.0, std::f64::consts::TAU),
                v_out_b,
                v_out_b,
                &t,
            )
            .unwrap();
        let e_out_t = b
            .add_edge(
                circle(Point3::new(0.0, 0.0, 4.0), 5.0),
                (0.0, std::f64::consts::TAU),
                v_out_t,
                v_out_t,
                &t,
            )
            .unwrap();
        let e_cone_b = b
            .add_edge(
                circle(Point3::new(0.0, 0.0, 4.0), 2.5),
                (0.0, std::f64::consts::TAU),
                v_cone_b,
                v_cone_b,
                &t,
            )
            .unwrap();
        let e_cone_t = b
            .add_edge(
                circle(Point3::new(0.0, 0.0, 5.0), 3.0),
                (0.0, std::f64::consts::TAU),
                v_cone_t,
                v_cone_t,
                &t,
            )
            .unwrap();
        let e_out_seam = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::new(5.0, 0.0, 0.0), z).unwrap()),
                (0.0, 4.0),
                v_out_b,
                v_out_t,
                &t,
            )
            .unwrap();
        let cone_dir = Vector3::new(0.5, 0.0, 1.0).normalize();
        let e_cone_seam = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::new(2.5, 0.0, 4.0), cone_dir).unwrap()),
                (0.0, 1.25_f64.sqrt()),
                v_cone_b,
                v_cone_t,
                &t,
            )
            .unwrap();
        let use_edge = |edge: EdgeId, forward: bool| EdgeUse {
            edge,
            sense: if forward {
                Sense::Forward
            } else {
                Sense::Reversed
            },
        };
        let plane = |origin: Point3<f64>| Surface::Plane(Plane::try_new(origin, x, y).unwrap());
        let f_bottom = b
            .add_face(
                plane(Point3::new(0.0, 0.0, 0.0)),
                false,
                vec![Loop {
                    uses: vec![use_edge(e_out_b, false)],
                }],
                &t,
            )
            .unwrap();
        let f_outer_wall = b
            .add_face(
                Surface::Cylinder(Cylinder::try_new(Point3::origin(), z, x, y, 5.0).unwrap()),
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(e_out_t, false),
                        use_edge(e_out_seam, false),
                        use_edge(e_out_b, true),
                        use_edge(e_out_seam, true),
                    ],
                }],
                &t,
            )
            .unwrap();
        let f_annulus = b
            .add_face(
                plane(Point3::new(0.0, 0.0, 4.0)),
                true,
                vec![
                    Loop {
                        uses: vec![use_edge(e_out_t, true)],
                    },
                    Loop {
                        uses: vec![use_edge(e_cone_b, false)],
                    },
                ],
                &t,
            )
            .unwrap();
        b.set_face_outer(f_annulus, vec![true, false]).unwrap();
        let semi_angle = 0.5_f64.atan();
        let f_cone_wall = b
            .add_face(
                Surface::Cone(
                    Cone::try_new(Point3::new(0.0, 0.0, -1.0), z, x, y, semi_angle).unwrap(),
                ),
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(e_cone_t, false),
                        use_edge(e_cone_seam, false),
                        use_edge(e_cone_b, true),
                        use_edge(e_cone_seam, true),
                    ],
                }],
                &t,
            )
            .unwrap();
        let f_top = b
            .add_face(
                plane(Point3::new(0.0, 0.0, 5.0)),
                true,
                vec![Loop {
                    uses: vec![use_edge(e_cone_t, true)],
                }],
                &t,
            )
            .unwrap();
        let shell = b
            .add_shell(
                [f_bottom, f_outer_wall, f_annulus, f_cone_wall, f_top]
                    .into_iter()
                    .map(|face| FaceUse {
                        face,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &t,
            )
            .unwrap();
        b.add_solid(shell).unwrap();
        b.build()
    }

    fn cone_boss_rim(body: &Body, z: f64, radius: f64) -> EdgeId {
        for i in 0..body.topo().len_edges() {
            let edge = EdgeId(i as u32);
            let Ok(geometry) = body.edge(edge) else {
                continue;
            };
            let Curve3::Circle(circle) = &geometry.curve else {
                continue;
            };
            let center = circle.center();
            if center.x.abs() < 1.0e-6
                && center.y.abs() < 1.0e-6
                && (center.z - z).abs() < 1.0e-6
                && (circle.radius() - radius).abs() < 1.0e-6
            {
                return edge;
            }
        }
        panic!("cone boss rim at z={z} not found");
    }

    fn wedge_fillet_volume(axis_radius: f64, fillet: f64, sign_cap: f64, wall_radial: f64) -> f64 {
        let cap = (sign_cap, 0.0_f64);
        let wall_y = (1.0 - wall_radial * wall_radial).max(0.0).sqrt();
        let wall = (wall_radial, wall_y);
        let cos_phi = cap.0 * wall.0;
        let phi = cos_phi.clamp(-1.0, 1.0).acos();
        let sin_phi = phi.sin();
        let tangent = fillet * (1.0 + cos_phi) / sin_phi;
        let center = (
            (cap.0 + wall.0) * fillet / sin_phi,
            (cap.1 + wall.1) * fillet / sin_phi,
        );
        let p1 = (cap.0 * tangent, cap.1 * tangent);
        let p2 = (wall.0 * tangent, wall.1 * tangent);
        let tri_area = 0.5 * tangent * tangent * sin_phi;
        let tri_moment = tri_area * (axis_radius + (p1.0 + p2.0) / 3.0);
        let u1 = ((p1.0 - center.0) / fillet, (p1.1 - center.1) / fillet);
        let u2 = ((p2.0 - center.0) / fillet, (p2.1 - center.1) / fillet);
        let theta = std::f64::consts::PI - phi;
        let bx = u1.0 + u2.0;
        let by = u1.1 + u2.1;
        let bn = (bx * bx + by * by).sqrt();
        let bx = bx / bn;
        let sector_area = 0.5 * fillet * fillet * theta;
        let sector_centroid = 4.0 * fillet * (theta / 2.0).sin() / (3.0 * theta);
        let sector_moment = sector_area * (axis_radius + center.0 + sector_centroid * bx);
        let center_tri_area = 0.5 * fillet * fillet * theta.sin();
        let center_tri_moment = center_tri_area * (axis_radius + (center.0 + p1.0 + p2.0) / 3.0);
        let segment_moment = sector_moment - center_tri_moment;
        let moment = tri_moment - segment_moment;
        std::f64::consts::TAU * moment
    }

    fn wedge_chamfer_volume(
        axis_radius: f64,
        distance: f64,
        sign_cap: f64,
        wall_radial: f64,
    ) -> f64 {
        let sin_phi = (1.0 - wall_radial * wall_radial).max(0.0).sqrt();
        let centroid_radius = axis_radius + distance * (sign_cap + wall_radial) / 3.0;
        std::f64::consts::PI * distance * distance * sin_phi * centroid_radius
    }

    fn wedge_chamfer_volume_asym(
        axis_radius: f64,
        cap_distance: f64,
        wall_distance: f64,
        sign_cap: f64,
        wall_radial: f64,
    ) -> f64 {
        let sin_phi = (1.0 - wall_radial * wall_radial).max(0.0).sqrt();
        let centroid_radius =
            axis_radius + (sign_cap * cap_distance + wall_radial * wall_distance) / 3.0;
        std::f64::consts::PI * cap_distance * wall_distance * sin_phi * centroid_radius
    }

    #[test]
    fn cone_boss_rims_fillet_and_chamfer_exact_volume() {
        let t = Tolerances::spike();
        let body = cone_boss_plate();
        let base = cone_boss_rim(&body, 4.0, 2.5);
        let top = cone_boss_rim(&body, 5.0, 3.0);
        let original = 100.0 * std::f64::consts::PI + 22.75 * std::f64::consts::PI / 3.0;
        assert!((volume(&body, &t) - original).abs() < 1e-6);
        let wall_radial = 0.5 / 1.25_f64.sqrt();
        let r = 0.2;
        let rounded_base = fillet(&body, &[base], r, &t).unwrap();
        let added = wedge_fillet_volume(2.5, r, 1.0, wall_radial);
        let got_base = volume(&rounded_base, &t);
        assert!(
            (got_base - (original + added)).abs() < 1e-6,
            "cone boss base fillet vol={got_base} expected={}",
            original + added
        );
        let rounded_top = fillet(&body, &[top], r, &t).unwrap();
        let removed = wedge_fillet_volume(3.0, r, -1.0, -wall_radial);
        let got_top = volume(&rounded_top, &t);
        assert!(
            (got_top - (original - removed)).abs() < 1e-6,
            "cone boss top fillet vol={got_top} expected={}",
            original - removed
        );
        let d = 0.2;
        let chamfer_base = chamfer(&body, &[base], ChamferSpec::Symmetric(d), &t).unwrap();
        let added_chamfer = wedge_chamfer_volume(2.5, d, 1.0, wall_radial);
        let got_base_chamfer = volume(&chamfer_base, &t);
        assert!(
            (got_base_chamfer - (original + added_chamfer)).abs() < 1e-6,
            "cone boss base chamfer vol={got_base_chamfer} expected={}",
            original + added_chamfer
        );
        let chamfer_top = chamfer(&body, &[top], ChamferSpec::Symmetric(d), &t).unwrap();
        let removed_chamfer = wedge_chamfer_volume(3.0, d, -1.0, -wall_radial);
        let got_top_chamfer = volume(&chamfer_top, &t);
        assert!(
            (got_top_chamfer - (original - removed_chamfer)).abs() < 1e-6,
            "cone boss top chamfer vol={got_top_chamfer} expected={}",
            original - removed_chamfer
        );
        let base_two = chamfer(&body, &[base], ChamferSpec::TwoDistances(0.3, 0.4), &t).unwrap();
        let two_cap = 0.3;
        let two_wall = 0.4;
        let added_two = wedge_chamfer_volume_asym(2.5, two_cap, two_wall, 1.0, wall_radial);
        let got_two = volume(&base_two, &t);
        assert!(
            (got_two - (original + added_two)).abs() < 1e-6,
            "cone boss base two-distance chamfer vol={got_two} expected={}",
            original + added_two
        );
        let cap_angle = std::f64::consts::FRAC_PI_4;
        let base_angle = chamfer(
            &body,
            &[base],
            ChamferSpec::DistanceAngle {
                distance: two_cap,
                angle: cap_angle,
            },
            &t,
        )
        .unwrap();
        let wa = (1.0 - wall_radial * wall_radial).max(0.0).sqrt();
        let wall_angle = two_cap / (wall_radial + wa / cap_angle.tan());
        let added_angle = wedge_chamfer_volume_asym(2.5, two_cap, wall_angle, 1.0, wall_radial);
        let got_angle = volume(&base_angle, &t);
        assert!(
            (got_angle - (original + added_angle)).abs() < 1e-6,
            "cone boss base angle chamfer vol={got_angle} expected={}",
            original + added_angle
        );
    }

    #[test]
    fn both_cone_boss_rims_selected_in_one_call_exact_volume() {
        let t = Tolerances::spike();
        let body = cone_boss_plate();
        let base = cone_boss_rim(&body, 4.0, 2.5);
        let top = cone_boss_rim(&body, 5.0, 3.0);
        let original = 100.0 * std::f64::consts::PI + 22.75 * std::f64::consts::PI / 3.0;
        let wall_radial = 0.5 / 1.25_f64.sqrt();
        let r = 0.2;
        let both = fillet(&body, &[base, top], r, &t).unwrap();
        let added = wedge_fillet_volume(2.5, r, 1.0, wall_radial);
        let removed = wedge_fillet_volume(3.0, r, -1.0, -wall_radial);
        let got = volume(&both, &t);
        assert!(
            (got - (original + added - removed)).abs() < 1e-6,
            "both cone boss rims vol={got} expected={}",
            original + added - removed
        );
        assert_eq!(both.topo().len_vertices(), body.topo().len_vertices() + 2);
        assert_eq!(both.topo().len_edges(), body.topo().len_edges() + 4);
        assert_eq!(both.topo().len_faces(), body.topo().len_faces() + 2);
    }

    #[test]
    fn transformed_cone_boss_base_rim_fillet_exact_volume() {
        let t = Tolerances::spike();
        let body = cone_boss_plate();
        let rotation = Matrix3::from_columns(&[
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(-1.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
        ]);
        let rigid = ocad_math::Rigid3::new(rotation, Vector3::new(2.0, 4.0, -1.0));
        let moved = ocad_build::transformed_body(&body, &rigid);
        let center = rigid.apply_point(Point3::new(0.0, 0.0, 4.0));
        let base = (0..moved.topo().len_edges())
            .map(|i| EdgeId(i as u32))
            .find(|&edge| {
                let Ok(geometry) = moved.edge(edge) else {
                    return false;
                };
                let Curve3::Circle(circle) = &geometry.curve else {
                    return false;
                };
                (circle.center() - center).norm() < 1.0e-6 && (circle.radius() - 2.5).abs() < 1.0e-6
            })
            .expect("transformed cone boss base rim not found");
        let original = 100.0 * std::f64::consts::PI + 22.75 * std::f64::consts::PI / 3.0;
        let wall_radial = 0.5 / 1.25_f64.sqrt();
        let r = 0.2;
        let rounded = fillet(&moved, &[base], r, &t).unwrap();
        let added = wedge_fillet_volume(2.5, r, 1.0, wall_radial);
        let got = volume(&rounded, &t);
        assert!(
            (got - (original + added)).abs() < 1e-6,
            "transformed cone boss base fillet vol={got} expected={}",
            original + added
        );
    }

    fn plate_with_rectangular_hole() -> Body {
        let t = Tolerances::spike();
        let plate = ocad_build::prim::box_solid([0.0, 0.0, 0.0], 10.0, 10.0, 4.0).unwrap();
        let cutter_base = ocad_build::prim::box_solid([0.0, 0.0, 0.0], 4.0, 2.0, 6.0).unwrap();
        let shift = ocad_math::Rigid3::new(Matrix3::identity(), Vector3::new(3.0, 4.0, -1.0));
        let cutter = ocad_build::transformed_body(&cutter_base, &shift);
        run_boolean(BoolOp::Cut, &plate, &cutter, &t).unwrap()
    }

    fn top_inner_loop_edges(body: &Body) -> Vec<EdgeId> {
        for i in 0..body.topo().len_faces() {
            let face = FaceId(i as u32);
            let geometry = body.face(face).unwrap();
            let Surface::Plane(plane) = &geometry.surface else {
                continue;
            };
            if (plane.origin().z - 4.0).abs() > 1.0e-6 || plane.normal().z.abs() < 1.0 - 1.0e-7 {
                continue;
            }
            let loops = body.topo().face_loops(face).unwrap();
            if loops.len() != 2 {
                continue;
            }
            let index = geometry.outer.iter().position(|&outer| !outer).unwrap_or(1);
            return loops[index].uses.iter().map(|use_| use_.edge).collect();
        }
        panic!("top inner loop not found");
    }

    #[test]
    fn rectangular_hole_top_rim_blends_exact_volume() {
        let t = Tolerances::spike();
        let body = plate_with_rectangular_hole();
        let original = volume(&body, &t);
        assert!((original - (400.0 - 32.0)).abs() < 1e-6);
        let edges = top_inner_loop_edges(&body);
        assert_eq!(edges.len(), 4);
        let (width, height) = (4.0, 2.0);
        let d = 0.5;
        let chamfered = chamfer(&body, &edges, ChamferSpec::Symmetric(d), &t).unwrap();
        let removed = d * d * (width + height) + 4.0 * d * d * d / 3.0;
        let expected = original - removed;
        let got = volume(&chamfered, &t);
        assert!(
            (got - expected).abs() < 1e-6,
            "rectangular hole chamfer vol={got} expected={expected}"
        );
        let r = 0.5;
        let rounded = fillet(&body, &edges, r, &t).unwrap();
        let integral_w = r * r * (1.0 - std::f64::consts::PI / 4.0);
        let integral_w2 = r * r * r * (5.0 / 3.0 - std::f64::consts::PI / 2.0);
        let removed_fillet = 2.0 * (width + height) * integral_w + 4.0 * integral_w2;
        let got_fillet = volume(&rounded, &t);
        assert!(
            (got_fillet - (original - removed_fillet)).abs() < 1e-6,
            "rectangular hole fillet vol={got_fillet} expected={}",
            original - removed_fillet
        );
    }

    fn cylinder_cone_shaft() -> Body {
        let t = Tolerances::spike();
        let mut b = BodyBuilder::new();
        let v_bottom = b.add_vertex_with_tolerance(Point3::new(2.0, 0.0, 0.0), t.linear);
        let v_mid = b.add_vertex_with_tolerance(Point3::new(2.0, 0.0, 2.0), t.linear);
        let v_top = b.add_vertex_with_tolerance(Point3::new(4.0, 0.0, 4.0), t.linear);
        let x = Vector3::new(1.0, 0.0, 0.0);
        let y = Vector3::new(0.0, 1.0, 0.0);
        let z = Vector3::new(0.0, 0.0, 1.0);
        let circle = |center: Point3<f64>, radius: f64| {
            Curve3::Circle(Circle3::try_new(center, x, y, radius).unwrap())
        };
        let e_bottom = b
            .add_edge(
                circle(Point3::new(0.0, 0.0, 0.0), 2.0),
                (0.0, std::f64::consts::TAU),
                v_bottom,
                v_bottom,
                &t,
            )
            .unwrap();
        let e_mid = b
            .add_edge(
                circle(Point3::new(0.0, 0.0, 2.0), 2.0),
                (0.0, std::f64::consts::TAU),
                v_mid,
                v_mid,
                &t,
            )
            .unwrap();
        let e_top = b
            .add_edge(
                circle(Point3::new(0.0, 0.0, 4.0), 4.0),
                (0.0, std::f64::consts::TAU),
                v_top,
                v_top,
                &t,
            )
            .unwrap();
        let e_seam_cyl = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::new(2.0, 0.0, 0.0), z).unwrap()),
                (0.0, 2.0),
                v_bottom,
                v_mid,
                &t,
            )
            .unwrap();
        let cone_dir = Vector3::new(2.0, 0.0, 2.0).normalize();
        let e_seam_cone = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::new(2.0, 0.0, 2.0), cone_dir).unwrap()),
                (0.0, 8.0_f64.sqrt()),
                v_mid,
                v_top,
                &t,
            )
            .unwrap();
        let use_edge = |edge: EdgeId, forward: bool| EdgeUse {
            edge,
            sense: if forward {
                Sense::Forward
            } else {
                Sense::Reversed
            },
        };
        let plane = |origin: Point3<f64>| Surface::Plane(Plane::try_new(origin, x, y).unwrap());
        let f_bottom = b
            .add_face(
                plane(Point3::origin()),
                false,
                vec![Loop {
                    uses: vec![use_edge(e_bottom, false)],
                }],
                &t,
            )
            .unwrap();
        let f_cyl = b
            .add_face(
                Surface::Cylinder(Cylinder::try_new(Point3::origin(), z, x, y, 2.0).unwrap()),
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(e_mid, false),
                        use_edge(e_seam_cyl, false),
                        use_edge(e_bottom, true),
                        use_edge(e_seam_cyl, true),
                    ],
                }],
                &t,
            )
            .unwrap();
        let semi = 1.0_f64.atan();
        let f_cone = b
            .add_face(
                Surface::Cone(Cone::try_new(Point3::origin(), z, x, y, semi).unwrap()),
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(e_top, false),
                        use_edge(e_seam_cone, false),
                        use_edge(e_mid, true),
                        use_edge(e_seam_cone, true),
                    ],
                }],
                &t,
            )
            .unwrap();
        let f_top = b
            .add_face(
                plane(Point3::new(0.0, 0.0, 4.0)),
                true,
                vec![Loop {
                    uses: vec![use_edge(e_top, true)],
                }],
                &t,
            )
            .unwrap();
        let shell = b
            .add_shell(
                [f_bottom, f_cyl, f_cone, f_top]
                    .into_iter()
                    .map(|face| FaceUse {
                        face,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &t,
            )
            .unwrap();
        b.add_solid(shell).unwrap();
        b.build()
    }

    fn shaft_junction_edge(body: &Body) -> EdgeId {
        for i in 0..body.topo().len_edges() {
            let edge = EdgeId(i as u32);
            let Ok(geometry) = body.edge(edge) else {
                continue;
            };
            let Curve3::Circle(circle) = &geometry.curve else {
                continue;
            };
            let center = circle.center();
            if center.x.abs() < 1.0e-6
                && center.y.abs() < 1.0e-6
                && (center.z - 2.0).abs() < 1.0e-6
                && (circle.radius() - 2.0).abs() < 1.0e-6
            {
                return edge;
            }
        }
        panic!("shaft junction edge not found");
    }

    fn wedge_fillet_volume_dirs(
        axis_radius: f64,
        fillet: f64,
        d1: (f64, f64),
        d2: (f64, f64),
    ) -> f64 {
        let cos_phi = d1.0 * d2.0 + d1.1 * d2.1;
        let phi = cos_phi.clamp(-1.0, 1.0).acos();
        let sin_phi = phi.sin();
        let tangent = fillet * (1.0 + cos_phi) / sin_phi;
        let center = (
            (d1.0 + d2.0) * fillet / sin_phi,
            (d1.1 + d2.1) * fillet / sin_phi,
        );
        let p1 = (d1.0 * tangent, d1.1 * tangent);
        let p2 = (d2.0 * tangent, d2.1 * tangent);
        let tri_area = 0.5 * tangent * tangent * sin_phi;
        let tri_moment = tri_area * (axis_radius + (p1.0 + p2.0) / 3.0);
        let u1 = ((p1.0 - center.0) / fillet, (p1.1 - center.1) / fillet);
        let u2 = ((p2.0 - center.0) / fillet, (p2.1 - center.1) / fillet);
        let theta = std::f64::consts::PI - phi;
        let bx = u1.0 + u2.0;
        let by = u1.1 + u2.1;
        let bn = (bx * bx + by * by).sqrt();
        let bx = bx / bn;
        let sector_area = 0.5 * fillet * fillet * theta;
        let sector_centroid = 4.0 * fillet * (theta / 2.0).sin() / (3.0 * theta);
        let sector_moment = sector_area * (axis_radius + center.0 + sector_centroid * bx);
        let center_tri_area = 0.5 * fillet * fillet * theta.sin();
        let center_tri_moment = center_tri_area * (axis_radius + (center.0 + p1.0 + p2.0) / 3.0);
        let segment_moment = sector_moment - center_tri_moment;
        std::f64::consts::TAU * (tri_moment - segment_moment)
    }

    fn wedge_chamfer_volume_dirs(
        axis_radius: f64,
        distance: f64,
        d1: (f64, f64),
        d2: (f64, f64),
    ) -> f64 {
        let cos_phi = d1.0 * d2.0 + d1.1 * d2.1;
        let phi = cos_phi.clamp(-1.0, 1.0).acos();
        let sin_phi = phi.sin();
        let centroid_radius = axis_radius + distance * (d1.0 + d2.0) / 3.0;
        std::f64::consts::PI * distance * distance * sin_phi * centroid_radius
    }

    #[test]
    fn cylinder_cone_junction_rim_blends_exact_volume() {
        let t = Tolerances::spike();
        let body = cylinder_cone_shaft();
        let edge = shaft_junction_edge(&body);
        let original = 80.0 * std::f64::consts::PI / 3.0;
        assert!((volume(&body, &t) - original).abs() < 1e-6);
        let sqrt2 = std::f64::consts::SQRT_2;
        let d1 = (0.0, -1.0);
        let d2 = (1.0 / sqrt2, 1.0 / sqrt2);
        let r = 0.2;
        let rounded = fillet(&body, &[edge], r, &t).unwrap();
        let added = wedge_fillet_volume_dirs(2.0, r, d1, d2);
        let got = volume(&rounded, &t);
        assert!(
            (got - (original + added)).abs() < 1e-6,
            "cylinder-cone fillet vol={got} expected={}",
            original + added
        );
        let d = 0.2;
        let chamfered = chamfer(&body, &[edge], ChamferSpec::Symmetric(d), &t).unwrap();
        let added_chamfer = wedge_chamfer_volume_dirs(2.0, d, d1, d2);
        let got_chamfer = volume(&chamfered, &t);
        assert!(
            (got_chamfer - (original + added_chamfer)).abs() < 1e-6,
            "cylinder-cone chamfer vol={got_chamfer} expected={}",
            original + added_chamfer
        );
    }

    fn cylinder_cone_cylinder_shaft() -> Body {
        let t = Tolerances::spike();
        let mut b = BodyBuilder::new();
        let v_bottom = b.add_vertex_with_tolerance(Point3::new(2.0, 0.0, 0.0), t.linear);
        let v_low = b.add_vertex_with_tolerance(Point3::new(2.0, 0.0, 2.0), t.linear);
        let v_high = b.add_vertex_with_tolerance(Point3::new(4.0, 0.0, 4.0), t.linear);
        let v_top = b.add_vertex_with_tolerance(Point3::new(4.0, 0.0, 6.0), t.linear);
        let x = Vector3::new(1.0, 0.0, 0.0);
        let y = Vector3::new(0.0, 1.0, 0.0);
        let z = Vector3::new(0.0, 0.0, 1.0);
        let circle = |center: Point3<f64>, radius: f64| {
            Curve3::Circle(Circle3::try_new(center, x, y, radius).unwrap())
        };
        let e_bottom = b
            .add_edge(
                circle(Point3::origin(), 2.0),
                (0.0, std::f64::consts::TAU),
                v_bottom,
                v_bottom,
                &t,
            )
            .unwrap();
        let e_low = b
            .add_edge(
                circle(Point3::new(0.0, 0.0, 2.0), 2.0),
                (0.0, std::f64::consts::TAU),
                v_low,
                v_low,
                &t,
            )
            .unwrap();
        let e_high = b
            .add_edge(
                circle(Point3::new(0.0, 0.0, 4.0), 4.0),
                (0.0, std::f64::consts::TAU),
                v_high,
                v_high,
                &t,
            )
            .unwrap();
        let e_top = b
            .add_edge(
                circle(Point3::new(0.0, 0.0, 6.0), 4.0),
                (0.0, std::f64::consts::TAU),
                v_top,
                v_top,
                &t,
            )
            .unwrap();
        let seam_lower = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::new(2.0, 0.0, 0.0), z).unwrap()),
                (0.0, 2.0),
                v_bottom,
                v_low,
                &t,
            )
            .unwrap();
        let cone_dir = Vector3::new(1.0, 0.0, 1.0).normalize();
        let seam_cone = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::new(2.0, 0.0, 2.0), cone_dir).unwrap()),
                (0.0, 8.0_f64.sqrt()),
                v_low,
                v_high,
                &t,
            )
            .unwrap();
        let seam_upper = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::new(4.0, 0.0, 4.0), z).unwrap()),
                (0.0, 2.0),
                v_high,
                v_top,
                &t,
            )
            .unwrap();
        let use_edge = |edge: EdgeId, forward: bool| EdgeUse {
            edge,
            sense: if forward {
                Sense::Forward
            } else {
                Sense::Reversed
            },
        };
        let plane = |origin: Point3<f64>| Surface::Plane(Plane::try_new(origin, x, y).unwrap());
        let f_bottom = b
            .add_face(
                plane(Point3::origin()),
                false,
                vec![Loop {
                    uses: vec![use_edge(e_bottom, false)],
                }],
                &t,
            )
            .unwrap();
        let f_lower = b
            .add_face(
                Surface::Cylinder(Cylinder::try_new(Point3::origin(), z, x, y, 2.0).unwrap()),
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(e_low, false),
                        use_edge(seam_lower, false),
                        use_edge(e_bottom, true),
                        use_edge(seam_lower, true),
                    ],
                }],
                &t,
            )
            .unwrap();
        let semi = 1.0_f64.atan();
        let f_cone = b
            .add_face(
                Surface::Cone(Cone::try_new(Point3::origin(), z, x, y, semi).unwrap()),
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(e_high, false),
                        use_edge(seam_cone, false),
                        use_edge(e_low, true),
                        use_edge(seam_cone, true),
                    ],
                }],
                &t,
            )
            .unwrap();
        let f_upper = b
            .add_face(
                Surface::Cylinder(Cylinder::try_new(Point3::origin(), z, x, y, 4.0).unwrap()),
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(e_top, false),
                        use_edge(seam_upper, false),
                        use_edge(e_high, true),
                        use_edge(seam_upper, true),
                    ],
                }],
                &t,
            )
            .unwrap();
        let f_top = b
            .add_face(
                plane(Point3::new(0.0, 0.0, 6.0)),
                true,
                vec![Loop {
                    uses: vec![use_edge(e_top, true)],
                }],
                &t,
            )
            .unwrap();
        let shell = b
            .add_shell(
                [f_bottom, f_lower, f_cone, f_upper, f_top]
                    .into_iter()
                    .map(|face| FaceUse {
                        face,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &t,
            )
            .unwrap();
        b.add_solid(shell).unwrap();
        b.build()
    }

    fn junction_edges(body: &Body) -> (EdgeId, EdgeId) {
        let mut low = None;
        let mut high = None;
        for i in 0..body.topo().len_edges() {
            let edge = EdgeId(i as u32);
            let Ok(geometry) = body.edge(edge) else {
                continue;
            };
            let Curve3::Circle(circle) = &geometry.curve else {
                continue;
            };
            let center = circle.center();
            if center.x.abs() < 1.0e-6 && center.y.abs() < 1.0e-6 {
                if (center.z - 2.0).abs() < 1.0e-6 && (circle.radius() - 2.0).abs() < 1.0e-6 {
                    low = Some(edge);
                }
                if (center.z - 4.0).abs() < 1.0e-6 && (circle.radius() - 4.0).abs() < 1.0e-6 {
                    high = Some(edge);
                }
            }
        }
        (low.expect("low junction"), high.expect("high junction"))
    }

    #[test]
    fn coaxial_pair_selections_on_stepped_shaft_exact_volume() {
        let t = Tolerances::spike();
        let body = cylinder_cone_cylinder_shaft();
        let original = 176.0 * std::f64::consts::PI / 3.0;
        assert!((volume(&body, &t) - original).abs() < 1e-6);
        let (low, high) = junction_edges(&body);
        let sqrt2 = std::f64::consts::SQRT_2;
        let low_d1 = (0.0, -1.0);
        let low_d2 = (1.0 / sqrt2, 1.0 / sqrt2);
        let high_d1 = (-1.0 / sqrt2, -1.0 / sqrt2);
        let high_d2 = (0.0, 1.0);
        let r = 0.2;
        let rounded = fillet(&body, &[low, high], r, &t).unwrap();
        let added = wedge_fillet_volume_dirs(2.0, r, low_d1, low_d2);
        let removed = wedge_fillet_volume_dirs(4.0, r, high_d1, high_d2);
        let got = volume(&rounded, &t);
        assert!(
            (got - (original + added - removed)).abs() < 1e-6,
            "stepped shaft fillet vol={got} expected={}",
            original + added - removed
        );
        let d = 0.2;
        let chamfered = chamfer(&body, &[low, high], ChamferSpec::Symmetric(d), &t).unwrap();
        let added_chamfer = wedge_chamfer_volume_dirs(2.0, d, low_d1, low_d2);
        let removed_chamfer = wedge_chamfer_volume_dirs(4.0, d, high_d1, high_d2);
        let got_chamfer = volume(&chamfered, &t);
        assert!(
            (got_chamfer - (original + added_chamfer - removed_chamfer)).abs() < 1e-6,
            "stepped shaft chamfer vol={got_chamfer} expected={}",
            original + added_chamfer - removed_chamfer
        );
    }

    fn hemisphere_plate() -> Body {
        let t = Tolerances::spike();
        let mut b = BodyBuilder::new();
        let v_out_b = b.add_vertex_with_tolerance(Point3::new(5.0, 0.0, 0.0), t.linear);
        let v_out_t = b.add_vertex_with_tolerance(Point3::new(5.0, 0.0, 4.0), t.linear);
        let v_rim = b.add_vertex_with_tolerance(Point3::new(2.0, 0.0, 4.0), t.linear);
        let v_pole = b.add_vertex_with_tolerance(Point3::new(0.0, 0.0, 6.0), t.linear);
        let x = Vector3::new(1.0, 0.0, 0.0);
        let y = Vector3::new(0.0, 1.0, 0.0);
        let z = Vector3::new(0.0, 0.0, 1.0);
        let circle = |center: Point3<f64>, radius: f64| {
            Curve3::Circle(Circle3::try_new(center, x, y, radius).unwrap())
        };
        let e_out_b = b
            .add_edge(
                circle(Point3::origin(), 5.0),
                (0.0, std::f64::consts::TAU),
                v_out_b,
                v_out_b,
                &t,
            )
            .unwrap();
        let e_out_t = b
            .add_edge(
                circle(Point3::new(0.0, 0.0, 4.0), 5.0),
                (0.0, std::f64::consts::TAU),
                v_out_t,
                v_out_t,
                &t,
            )
            .unwrap();
        let e_rim = b
            .add_edge(
                circle(Point3::new(0.0, 0.0, 4.0), 2.0),
                (0.0, std::f64::consts::TAU),
                v_rim,
                v_rim,
                &t,
            )
            .unwrap();
        let seam_circle = Curve3::Circle(
            Circle3::try_new(
                Point3::new(0.0, 0.0, 4.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                2.0,
            )
            .unwrap(),
        );
        let e_seam = b
            .add_edge(
                seam_circle,
                (2.0 * std::f64::consts::PI, 2.5 * std::f64::consts::PI),
                v_rim,
                v_pole,
                &t,
            )
            .unwrap();
        let e_pole = b.add_degenerated_edge(v_pole, &t).unwrap();
        let seam_out = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::new(5.0, 0.0, 0.0), z).unwrap()),
                (0.0, 4.0),
                v_out_b,
                v_out_t,
                &t,
            )
            .unwrap();
        let use_edge = |edge: EdgeId, forward: bool| EdgeUse {
            edge,
            sense: if forward {
                Sense::Forward
            } else {
                Sense::Reversed
            },
        };
        let plane = |origin: Point3<f64>| Surface::Plane(Plane::try_new(origin, x, y).unwrap());
        let f_bottom = b
            .add_face(
                plane(Point3::origin()),
                false,
                vec![Loop {
                    uses: vec![use_edge(e_out_b, false)],
                }],
                &t,
            )
            .unwrap();
        let f_outer = b
            .add_face(
                Surface::Cylinder(Cylinder::try_new(Point3::origin(), z, x, y, 5.0).unwrap()),
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(e_out_t, false),
                        use_edge(seam_out, false),
                        use_edge(e_out_b, true),
                        use_edge(seam_out, true),
                    ],
                }],
                &t,
            )
            .unwrap();
        let f_annulus = b
            .add_face(
                plane(Point3::new(0.0, 0.0, 4.0)),
                true,
                vec![
                    Loop {
                        uses: vec![use_edge(e_out_t, true)],
                    },
                    Loop {
                        uses: vec![use_edge(e_rim, false)],
                    },
                ],
                &t,
            )
            .unwrap();
        b.set_face_outer(f_annulus, vec![true, false]).unwrap();
        let f_sphere = b
            .add_face(
                Surface::Sphere(
                    ocad_geom::Sphere::try_new(Point3::new(0.0, 0.0, 4.0), x, y, z, 2.0).unwrap(),
                ),
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(e_rim, true),
                        use_edge(e_seam, true),
                        use_edge(e_pole, true),
                        use_edge(e_seam, false),
                    ],
                }],
                &t,
            )
            .unwrap();
        let shell = b
            .add_shell(
                [f_bottom, f_outer, f_annulus, f_sphere]
                    .into_iter()
                    .map(|face| FaceUse {
                        face,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &t,
            )
            .unwrap();
        b.add_solid(shell).unwrap();
        b.build()
    }

    fn hemisphere_rim_edge(body: &Body) -> EdgeId {
        for i in 0..body.topo().len_edges() {
            let edge = EdgeId(i as u32);
            let Ok(geometry) = body.edge(edge) else {
                continue;
            };
            let Curve3::Circle(circle) = &geometry.curve else {
                continue;
            };
            let center = circle.center();
            if center.x.abs() < 1.0e-6
                && center.y.abs() < 1.0e-6
                && (center.z - 4.0).abs() < 1.0e-6
                && (circle.radius() - 2.0).abs() < 1.0e-6
            {
                return edge;
            }
        }
        panic!("hemisphere rim edge not found");
    }

    fn sphere_rim_fillet_added(radius: f64, fillet: f64) -> f64 {
        let x_c = ((radius + fillet) * (radius + fillet) - fillet * fillet).sqrt();
        let scale = radius / (radius + fillet);
        let x_w = x_c * scale;
        let z_w = fillet * scale;
        let theta0 = -std::f64::consts::FRAC_PI_2;
        let theta1 = (z_w - fillet).atan2(x_w - x_c);
        let antiderivative = |theta: f64| {
            (fillet / 2.0)
                * (x_c * x_c * theta.sin()
                    + 2.0 * x_c * fillet * (theta / 2.0 + (2.0 * theta).sin() / 4.0)
                    + fillet * fillet * (theta.sin() - theta.sin().powi(3) / 3.0))
        };
        let m_fillet = antiderivative(theta1) - antiderivative(theta0);
        let phi = z_w.atan2(x_w);
        let m_sphere = -(radius.powi(3) / 2.0) * (phi.sin() - phi.sin().powi(3) / 3.0);
        std::f64::consts::TAU * (m_fillet + m_sphere)
    }

    fn sphere_rim_chamfer_added(radius: f64, distance: f64) -> f64 {
        let phi = 2.0 * (distance / (2.0 * radius)).asin();
        let x_w = radius * phi.cos();
        let z_w = radius * phi.sin();
        let plane_radius = radius + distance;
        let m_line = z_w / 6.0 * (plane_radius * plane_radius + plane_radius * x_w + x_w * x_w);
        let m_sphere = -(radius.powi(3) / 2.0) * (phi.sin() - phi.sin().powi(3) / 3.0);
        std::f64::consts::TAU * (m_line + m_sphere)
    }

    #[test]
    fn hemisphere_plate_rim_blends_exact_volume() {
        let t = Tolerances::spike();
        let body = hemisphere_plate();
        let rim = hemisphere_rim_edge(&body);
        let original = 316.0 * std::f64::consts::PI / 3.0;
        assert!((volume(&body, &t) - original).abs() < 1e-6);
        let r = 0.2;
        let rounded = fillet(&body, &[rim], r, &t).unwrap();
        let added = sphere_rim_fillet_added(2.0, r);
        let got = volume(&rounded, &t);
        assert!(
            (got - (original + added)).abs() < 1e-6,
            "hemisphere fillet vol={got} expected={}",
            original + added
        );
        let d = 0.2;
        let chamfered = chamfer(&body, &[rim], ChamferSpec::Symmetric(d), &t).unwrap();
        let added_chamfer = sphere_rim_chamfer_added(2.0, d);
        let got_chamfer = volume(&chamfered, &t);
        assert!(
            (got_chamfer - (original + added_chamfer)).abs() < 1e-6,
            "hemisphere chamfer vol={got_chamfer} expected={}",
            original + added_chamfer
        );
    }

    #[test]
    fn plate_with_rectangular_hole_outer_vertex_chamfer_exact_volume() {
        let t = Tolerances::spike();
        let body = plate_with_rectangular_hole();
        let corner = Point3::new(10.0, 10.0, 4.0);
        let vertex = (0..body.topo().len_vertices())
            .map(|i| VertexId(i as u32))
            .find(|&v| (body.point(v).unwrap() - corner).norm() < 1.0e-6)
            .expect("plate corner vertex");
        let edges = body.topo().vertex_edges(vertex).unwrap().to_vec();
        assert_eq!(edges.len(), 3);
        let d = 0.5;
        let spec: Vec<(EdgeId, f64)> = edges.iter().map(|&e| (e, d)).collect();
        let cut = vertex_chamfer(&body, vertex, &spec, &t).unwrap();
        let expected = 368.0 - d * d * d / 6.0;
        let got = volume(&cut, &t);
        assert!(
            (got - expected).abs() < 1e-6,
            "plate vertex chamfer vol={got} expected={expected}"
        );
    }

    fn cylinder_sphere_cap() -> Body {
        let t = Tolerances::spike();
        let rs = 8.0_f64.sqrt();
        let mut b = BodyBuilder::new();
        let v_bottom = b.add_vertex_with_tolerance(Point3::new(2.0, 0.0, 0.0), t.linear);
        let v_rim = b.add_vertex_with_tolerance(Point3::new(2.0, 0.0, 4.0), t.linear);
        let v_pole = b.add_vertex_with_tolerance(Point3::new(0.0, 0.0, 2.0 + rs), t.linear);
        let x = Vector3::new(1.0, 0.0, 0.0);
        let y = Vector3::new(0.0, 1.0, 0.0);
        let z = Vector3::new(0.0, 0.0, 1.0);
        let circle = |center: Point3<f64>, radius: f64| {
            Curve3::Circle(Circle3::try_new(center, x, y, radius).unwrap())
        };
        let e_bottom = b
            .add_edge(
                circle(Point3::origin(), 2.0),
                (0.0, std::f64::consts::TAU),
                v_bottom,
                v_bottom,
                &t,
            )
            .unwrap();
        let e_rim = b
            .add_edge(
                circle(Point3::new(0.0, 0.0, 4.0), 2.0),
                (0.0, std::f64::consts::TAU),
                v_rim,
                v_rim,
                &t,
            )
            .unwrap();
        let seam_cyl = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::new(2.0, 0.0, 0.0), z).unwrap()),
                (0.0, 4.0),
                v_bottom,
                v_rim,
                &t,
            )
            .unwrap();
        let sphere_seam = Curve3::Circle(
            Circle3::try_new(
                Point3::new(0.0, 0.0, 2.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                rs,
            )
            .unwrap(),
        );
        let seam_sphere = b
            .add_edge(
                sphere_seam,
                (std::f64::consts::FRAC_PI_4, std::f64::consts::FRAC_PI_2),
                v_rim,
                v_pole,
                &t,
            )
            .unwrap();
        let e_pole = b.add_degenerated_edge(v_pole, &t).unwrap();
        let use_edge = |edge: EdgeId, forward: bool| EdgeUse {
            edge,
            sense: if forward {
                Sense::Forward
            } else {
                Sense::Reversed
            },
        };
        let plane = |origin: Point3<f64>| Surface::Plane(Plane::try_new(origin, x, y).unwrap());
        let f_bottom = b
            .add_face(
                plane(Point3::origin()),
                false,
                vec![Loop {
                    uses: vec![use_edge(e_bottom, false)],
                }],
                &t,
            )
            .unwrap();
        let f_cyl = b
            .add_face(
                Surface::Cylinder(Cylinder::try_new(Point3::origin(), z, x, y, 2.0).unwrap()),
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(e_rim, false),
                        use_edge(seam_cyl, false),
                        use_edge(e_bottom, true),
                        use_edge(seam_cyl, true),
                    ],
                }],
                &t,
            )
            .unwrap();
        let f_sphere = b
            .add_face(
                Surface::Sphere(
                    ocad_geom::Sphere::try_new(Point3::new(0.0, 0.0, 2.0), x, y, z, rs).unwrap(),
                ),
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(e_rim, true),
                        use_edge(seam_sphere, true),
                        use_edge(e_pole, true),
                        use_edge(seam_sphere, false),
                    ],
                }],
                &t,
            )
            .unwrap();
        let shell = b
            .add_shell(
                [f_bottom, f_cyl, f_sphere]
                    .into_iter()
                    .map(|face| FaceUse {
                        face,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &t,
            )
            .unwrap();
        b.add_solid(shell).unwrap();
        b.build()
    }

    fn cylinder_sphere_rim_edge(body: &Body) -> EdgeId {
        for i in 0..body.topo().len_edges() {
            let edge = EdgeId(i as u32);
            let Ok(geometry) = body.edge(edge) else {
                continue;
            };
            let Curve3::Circle(circle) = &geometry.curve else {
                continue;
            };
            let center = circle.center();
            if center.x.abs() < 1.0e-6
                && center.y.abs() < 1.0e-6
                && (center.z - 4.0).abs() < 1.0e-6
                && (circle.radius() - 2.0).abs() < 1.0e-6
            {
                return edge;
            }
        }
        panic!("cylinder-sphere rim edge not found");
    }

    fn cylinder_sphere_fillet_removed(radius: f64, sphere_radius: f64, h_s: f64, r: f64) -> f64 {
        let rho_c = radius - r;
        let offset = sphere_radius - r;
        let y_c = h_s + (offset * offset - rho_c * rho_c).sqrt();
        let p_rev = (radius, y_c);
        let to_center = (rho_c, y_c - h_s);
        let dist = (to_center.0 * to_center.0 + to_center.1 * to_center.1).sqrt();
        let p_sph = (
            to_center.0 * (sphere_radius / dist),
            h_s + to_center.1 * (sphere_radius / dist),
        );
        let theta0 = (p_rev.1 - y_c).atan2(p_rev.0 - rho_c);
        let theta1 = (p_sph.1 - y_c).atan2(p_sph.0 - rho_c);
        let phi_rim = (-h_s).atan2(radius);
        let phi_sph = (p_sph.1 - h_s).atan2(p_sph.0);
        let cos3 = |phi: f64| phi.sin() - phi.sin().powi(3) / 3.0;
        let m_line = radius * radius / 2.0 * (-y_c);
        let m_sph = sphere_radius.powi(3) / 2.0 * (cos3(phi_sph) - cos3(phi_rim));
        let torus_antiderivative = |theta: f64| {
            (r / 2.0)
                * (rho_c * rho_c * theta.sin()
                    + 2.0 * rho_c * r * (theta / 2.0 + (2.0 * theta).sin() / 4.0)
                    + r * r * (theta.sin() - theta.sin().powi(3) / 3.0))
        };
        let m_torus = torus_antiderivative(theta0) - torus_antiderivative(theta1);
        std::f64::consts::TAU * (m_line + m_sph + m_torus)
    }

    fn cylinder_sphere_chamfer_removed(
        radius: f64,
        sphere_radius: f64,
        h_s: f64,
        distance: f64,
    ) -> f64 {
        let p_rev = (radius, -distance);
        let dvec = (radius, -h_s);
        let center_dist = (dvec.0 * dvec.0 + dvec.1 * dvec.1).sqrt();
        let a = (center_dist * center_dist + sphere_radius * sphere_radius - distance * distance)
            / (2.0 * center_dist);
        let chord = (sphere_radius * sphere_radius - a * a).sqrt();
        let base = (dvec.0 * a / center_dist, h_s + dvec.1 * a / center_dist);
        let perp = (-dvec.1 / center_dist, dvec.0 / center_dist);
        let dir_s = (-1.0 / 2.0_f64.sqrt(), 1.0 / 2.0_f64.sqrt());
        let mut best = None;
        for sign in [1.0, -1.0] {
            let candidate = (
                base.0 + perp.0 * chord * sign,
                base.1 + perp.1 * chord * sign,
            );
            let trace = (candidate.0 - radius) * dir_s.0 + candidate.1 * dir_s.1;
            if best.is_none_or(|(best_trace, _)| trace > best_trace) {
                best = Some((trace, candidate));
            }
        }
        let Some((_, p_sph)) = best else {
            panic!("chamfer sphere point");
        };
        let phi_rim = (-h_s).atan2(radius);
        let phi_sph = (p_sph.1 - h_s).atan2(p_sph.0);
        let cos3 = |phi: f64| phi.sin() - phi.sin().powi(3) / 3.0;
        let m_line = radius * radius / 2.0 * distance;
        let m_sph = sphere_radius.powi(3) / 2.0 * (cos3(phi_sph) - cos3(phi_rim));
        let m_ch =
            (p_rev.1 - p_sph.1) / 6.0 * (p_sph.0 * p_sph.0 + p_sph.0 * p_rev.0 + p_rev.0 * p_rev.0);
        std::f64::consts::TAU * (m_line + m_sph + m_ch)
    }

    #[test]
    fn cylinder_sphere_cap_rim_blends_exact_volume() {
        let t = Tolerances::spike();
        let body = cylinder_sphere_cap();
        let edge = cylinder_sphere_rim_edge(&body);
        let rs = 8.0_f64.sqrt();
        let cap_height = 2.0 + rs - 4.0;
        let cap_volume = std::f64::consts::PI * cap_height * cap_height * (rs - cap_height / 3.0);
        let original = 16.0 * std::f64::consts::PI + cap_volume;
        assert!((volume(&body, &t) - original).abs() < 1e-6);
        let h_s = -2.0;
        let r = 0.2;
        let rounded = fillet(&body, &[edge], r, &t).unwrap();
        let removed = cylinder_sphere_fillet_removed(2.0, rs, h_s, r);
        let got = volume(&rounded, &t);
        assert!(
            (got - (original - removed)).abs() < 1e-6,
            "cylinder-sphere fillet vol={got} expected={}",
            original - removed
        );
        let d = 0.2;
        let chamfered = chamfer(&body, &[edge], ChamferSpec::Symmetric(d), &t).unwrap();
        let removed_chamfer = cylinder_sphere_chamfer_removed(2.0, rs, h_s, d);
        let got_chamfer = volume(&chamfered, &t);
        assert!(
            (got_chamfer - (original - removed_chamfer)).abs() < 1e-6,
            "cylinder-sphere chamfer vol={got_chamfer} expected={}",
            original - removed_chamfer
        );
    }

    fn half_torus() -> Body {
        let t = Tolerances::spike();
        let major = 3.0;
        let minor = 1.0;
        let mut b = BodyBuilder::new();
        let v_out = b.add_vertex_with_tolerance(Point3::new(major + minor, 0.0, 0.0), t.linear);
        let v_in = b.add_vertex_with_tolerance(Point3::new(major - minor, 0.0, 0.0), t.linear);
        let x = Vector3::new(1.0, 0.0, 0.0);
        let y = Vector3::new(0.0, 1.0, 0.0);
        let z = Vector3::new(0.0, 0.0, 1.0);
        let circle = |center: Point3<f64>, radius: f64| {
            Curve3::Circle(Circle3::try_new(center, x, y, radius).unwrap())
        };
        let e_out = b
            .add_edge(
                circle(Point3::origin(), major + minor),
                (0.0, std::f64::consts::TAU),
                v_out,
                v_out,
                &t,
            )
            .unwrap();
        let e_in = b
            .add_edge(
                circle(Point3::origin(), major - minor),
                (0.0, std::f64::consts::TAU),
                v_in,
                v_in,
                &t,
            )
            .unwrap();
        let seam_circle =
            Curve3::Circle(Circle3::try_new(Point3::new(major, 0.0, 0.0), x, z, minor).unwrap());
        let e_seam = b
            .add_edge(seam_circle, (0.0, std::f64::consts::PI), v_out, v_in, &t)
            .unwrap();
        let use_edge = |edge: EdgeId, forward: bool| EdgeUse {
            edge,
            sense: if forward {
                Sense::Forward
            } else {
                Sense::Reversed
            },
        };
        let plane = Surface::Plane(Plane::try_new(Point3::origin(), x, y).unwrap());
        let f_plane = b
            .add_face(
                plane,
                false,
                vec![
                    Loop {
                        uses: vec![use_edge(e_out, false)],
                    },
                    Loop {
                        uses: vec![use_edge(e_in, true)],
                    },
                ],
                &t,
            )
            .unwrap();
        b.set_face_outer(f_plane, vec![true, false]).unwrap();
        let f_torus = b
            .add_face(
                Surface::Torus(Torus::try_new(Point3::origin(), x, y, z, major, minor).unwrap()),
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(e_out, true),
                        use_edge(e_seam, true),
                        use_edge(e_in, false),
                        use_edge(e_seam, false),
                    ],
                }],
                &t,
            )
            .unwrap();
        let shell = b
            .add_shell(
                [f_plane, f_torus]
                    .into_iter()
                    .map(|face| FaceUse {
                        face,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &t,
            )
            .unwrap();
        b.add_solid(shell).unwrap();
        b.build()
    }

    fn rim_edge_at(body: &Body, center: Point3<f64>, radius: f64) -> EdgeId {
        for i in 0..body.topo().len_edges() {
            let edge = EdgeId(i as u32);
            let Ok(geometry) = body.edge(edge) else {
                continue;
            };
            let Curve3::Circle(circle) = &geometry.curve else {
                continue;
            };
            if (circle.center() - center).norm() < 1.0e-6
                && (circle.radius() - radius).abs() < 1.0e-6
            {
                return edge;
            }
        }
        panic!("rim edge not found");
    }

    fn half_torus_rim_edge(body: &Body, radius: f64) -> EdgeId {
        rim_edge_at(body, Point3::origin(), radius)
    }

    fn meridian_arc_moment(a: f64, b: f64, c: f64, theta: f64) -> f64 {
        let s = theta.sin();
        let cos2 = theta / 2.0 + (2.0 * theta).sin() / 4.0;
        let cos3 = s - s.powi(3) / 3.0;
        0.5 * c * (a * a * s + 2.0 * a * b * cos2 + b * b * cos3)
    }

    fn half_torus_fillet_removed(major: f64, minor: f64, r: f64, inner: bool) -> f64 {
        let offset = minor - r;
        let h = (offset * offset - r * r).sqrt();
        let phi = r.atan2(h);
        let x_c = if inner { major - h } else { major + h };
        let fillet_arc = if inner {
            meridian_arc_moment(x_c, r, r, -std::f64::consts::PI - phi)
                - meridian_arc_moment(x_c, r, r, -std::f64::consts::FRAC_PI_2)
        } else {
            meridian_arc_moment(x_c, r, r, -std::f64::consts::FRAC_PI_2)
                - meridian_arc_moment(x_c, r, r, phi)
        };
        let torus_arc = if inner {
            meridian_arc_moment(major, minor, minor, std::f64::consts::PI)
                - meridian_arc_moment(major, minor, minor, std::f64::consts::PI - phi)
        } else {
            meridian_arc_moment(major, minor, minor, phi)
                - meridian_arc_moment(major, minor, minor, 0.0)
        };
        std::f64::consts::TAU * (fillet_arc + torus_arc)
    }

    fn half_torus_chamfer_removed(
        major: f64,
        minor: f64,
        d_plane: f64,
        d_torus: f64,
        inner: bool,
    ) -> f64 {
        let phi = 2.0 * (d_torus / (2.0 * minor)).asin();
        let rho_w = if inner {
            major - minor * phi.cos()
        } else {
            major + minor * phi.cos()
        };
        let z_w = minor * phi.sin();
        let (line, arc) = if inner {
            let rho_p = major - minor + d_plane;
            let line = z_w / 6.0 * (rho_p * rho_p + rho_p * rho_w + rho_w * rho_w);
            let arc = meridian_arc_moment(major, minor, minor, std::f64::consts::PI)
                - meridian_arc_moment(major, minor, minor, std::f64::consts::PI - phi);
            (line, arc)
        } else {
            let rho_p = major + minor - d_plane;
            let line = -z_w / 6.0 * (rho_w * rho_w + rho_w * rho_p + rho_p * rho_p);
            let arc = meridian_arc_moment(major, minor, minor, phi)
                - meridian_arc_moment(major, minor, minor, 0.0);
            (line, arc)
        };
        std::f64::consts::TAU * (line + arc)
    }

    #[test]
    fn half_torus_plane_rim_blends_exact_volume() {
        let t = Tolerances::spike();
        let body = half_torus();
        let major = 3.0;
        let minor = 1.0;
        let original = std::f64::consts::PI * std::f64::consts::PI * major * minor * minor;
        assert!((volume(&body, &t) - original).abs() < 1e-6);
        let outer = half_torus_rim_edge(&body, major + minor);
        let inner = half_torus_rim_edge(&body, major - minor);
        let r = 0.2;
        let rounded_outer = fillet(&body, &[outer], r, &t).unwrap();
        let removed_outer = half_torus_fillet_removed(major, minor, r, false);
        let got = volume(&rounded_outer, &t);
        assert!(
            (got - (original - removed_outer)).abs() < 1e-6,
            "half-torus outer fillet vol={got} expected={}",
            original - removed_outer
        );
        let inner_rounded = half_torus_rim_edge(&rounded_outer, major - minor);
        let rounded_both = fillet(&rounded_outer, &[inner_rounded], r, &t).unwrap();
        let removed_inner = half_torus_fillet_removed(major, minor, r, true);
        let got_both = volume(&rounded_both, &t);
        assert!(
            (got_both - (original - removed_outer - removed_inner)).abs() < 1e-6,
            "half-torus both fillets vol={got_both} expected={}",
            original - removed_outer - removed_inner
        );
        let rounded_together = fillet(&body, &[outer, inner], r, &t).unwrap();
        let got_together = volume(&rounded_together, &t);
        assert!(
            (got_together - (original - removed_outer - removed_inner)).abs() < 1e-6,
            "half-torus selected fillets vol={got_together} expected={}",
            original - removed_outer - removed_inner
        );
        let d = 0.2;
        let chamfered_outer = chamfer(&body, &[outer], ChamferSpec::Symmetric(d), &t).unwrap();
        let removed_outer_ch = half_torus_chamfer_removed(major, minor, d, d, false);
        let got_ch = volume(&chamfered_outer, &t);
        assert!(
            (got_ch - (original - removed_outer_ch)).abs() < 1e-6,
            "half-torus outer chamfer vol={got_ch} expected={}",
            original - removed_outer_ch
        );
        let inner_chamfer = half_torus_rim_edge(&chamfered_outer, major - minor);
        let chamfered_both = chamfer(
            &chamfered_outer,
            &[inner_chamfer],
            ChamferSpec::Symmetric(d),
            &t,
        )
        .unwrap();
        let removed_inner_ch = half_torus_chamfer_removed(major, minor, d, d, true);
        let got_both_ch = volume(&chamfered_both, &t);
        assert!(
            (got_both_ch - (original - removed_outer_ch - removed_inner_ch)).abs() < 1e-6,
            "half-torus both chamfers vol={got_both_ch} expected={}",
            original - removed_outer_ch - removed_inner_ch
        );
        let chamfered_together =
            chamfer(&body, &[outer, inner], ChamferSpec::Symmetric(d), &t).unwrap();
        let got_together_ch = volume(&chamfered_together, &t);
        assert!(
            (got_together_ch - (original - removed_outer_ch - removed_inner_ch)).abs() < 1e-6,
            "half-torus selected chamfers vol={got_together_ch} expected={}",
            original - removed_outer_ch - removed_inner_ch
        );
        let d_plane = 0.25;
        let d_torus = 0.15;
        let asym = chamfer(
            &body,
            &[outer],
            ChamferSpec::TwoDistances(d_plane, d_torus),
            &t,
        )
        .unwrap();
        let removed_asym = half_torus_chamfer_removed(major, minor, d_plane, d_torus, false);
        let got_asym = volume(&asym, &t);
        assert!(
            (got_asym - (original - removed_asym)).abs() < 1e-6,
            "half-torus asymmetric chamfer vol={got_asym} expected={}",
            original - removed_asym
        );
        let inner_asym = half_torus_rim_edge(&asym, major - minor);
        let asym_both = chamfer(
            &asym,
            &[inner_asym],
            ChamferSpec::TwoDistances(d_plane, d_torus),
            &t,
        )
        .unwrap();
        let removed_inner_asym = half_torus_chamfer_removed(major, minor, d_plane, d_torus, true);
        let got_asym_both = volume(&asym_both, &t);
        assert!(
            (got_asym_both - (original - removed_asym - removed_inner_asym)).abs() < 1e-6,
            "half-torus both asymmetric chamfers vol={got_asym_both} expected={}",
            original - removed_asym - removed_inner_asym
        );
    }

    #[test]
    fn transformed_half_torus_plane_rim_fillet_exact_volume() {
        let t = Tolerances::spike();
        let body = half_torus();
        let rotation = Matrix3::from_columns(&[
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(-1.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
        ]);
        let rigid = ocad_math::Rigid3::new(rotation, Vector3::new(3.0, -2.0, 7.0));
        let moved = ocad_build::transformed_body(&body, &rigid);
        let center = rigid.apply_point(Point3::origin());
        let outer = rim_edge_at(&moved, center, 4.0);
        let original = 3.0 * std::f64::consts::PI * std::f64::consts::PI;
        let r = 0.2;
        let rounded = fillet(&moved, &[outer], r, &t).unwrap();
        let removed = half_torus_fillet_removed(3.0, 1.0, r, false);
        let got = volume(&rounded, &t);
        assert!(
            (got - (original - removed)).abs() < 1e-6,
            "transformed half-torus fillet vol={got} expected={}",
            original - removed
        );
    }

    fn sphere_lens() -> Body {
        let t = Tolerances::spike();
        let rim_radius = 2.0_f64;
        let offset = 1.0_f64;
        let radius = (rim_radius * rim_radius + offset * offset).sqrt();
        let alpha = offset.atan2(rim_radius);
        let mut b = BodyBuilder::new();
        let x = Vector3::new(1.0, 0.0, 0.0);
        let y = Vector3::new(0.0, 1.0, 0.0);
        let z = Vector3::new(0.0, 0.0, 1.0);
        let v_rim = b.add_vertex_with_tolerance(Point3::new(rim_radius, 0.0, 0.0), t.linear);
        let v_top = b.add_vertex_with_tolerance(Point3::new(0.0, 0.0, radius - offset), t.linear);
        let v_bottom =
            b.add_vertex_with_tolerance(Point3::new(0.0, 0.0, offset - radius), t.linear);
        let e_rim = b
            .add_edge(
                Curve3::Circle(Circle3::try_new(Point3::origin(), x, y, rim_radius).unwrap()),
                (0.0, std::f64::consts::TAU),
                v_rim,
                v_rim,
                &t,
            )
            .unwrap();
        let top_seam =
            Curve3::Circle(Circle3::try_new(Point3::new(0.0, 0.0, -offset), x, z, radius).unwrap());
        let e_seam_top = b
            .add_edge(
                top_seam,
                (alpha, std::f64::consts::FRAC_PI_2),
                v_rim,
                v_top,
                &t,
            )
            .unwrap();
        let e_pole_top = b.add_degenerated_edge(v_top, &t).unwrap();
        let bottom_seam =
            Curve3::Circle(Circle3::try_new(Point3::new(0.0, 0.0, offset), x, z, radius).unwrap());
        let e_seam_bottom = b
            .add_edge(
                bottom_seam,
                (1.5 * std::f64::consts::PI, std::f64::consts::TAU - alpha),
                v_bottom,
                v_rim,
                &t,
            )
            .unwrap();
        let e_pole_bottom = b.add_degenerated_edge(v_bottom, &t).unwrap();
        let use_edge = |edge: EdgeId, forward: bool| EdgeUse {
            edge,
            sense: if forward {
                Sense::Forward
            } else {
                Sense::Reversed
            },
        };
        let f_top = b
            .add_face(
                Surface::Sphere(
                    ocad_geom::Sphere::try_new(Point3::new(0.0, 0.0, -offset), x, y, z, radius)
                        .unwrap(),
                ),
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(e_rim, true),
                        use_edge(e_seam_top, true),
                        use_edge(e_pole_top, true),
                        use_edge(e_seam_top, false),
                    ],
                }],
                &t,
            )
            .unwrap();
        let f_bottom = b
            .add_face(
                Surface::Sphere(
                    ocad_geom::Sphere::try_new(Point3::new(0.0, 0.0, offset), x, y, z, radius)
                        .unwrap(),
                ),
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(e_rim, false),
                        use_edge(e_seam_bottom, false),
                        use_edge(e_pole_bottom, true),
                        use_edge(e_seam_bottom, true),
                    ],
                }],
                &t,
            )
            .unwrap();
        let shell = b
            .add_shell(
                [f_top, f_bottom]
                    .into_iter()
                    .map(|face| FaceUse {
                        face,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &t,
            )
            .unwrap();
        b.add_solid(shell).unwrap();
        b.build()
    }

    fn sphere_lens_rim_edge(body: &Body) -> EdgeId {
        rim_edge_at(body, Point3::origin(), 2.0)
    }

    fn sphere_lens_fillet_removed(radius: f64, offset: f64, fillet: f64) -> f64 {
        let rim_radius = (radius * radius - offset * offset).sqrt();
        let alpha = offset.atan2(rim_radius);
        let x_c = ((radius - fillet) * (radius - fillet) - offset * offset).sqrt();
        let beta = offset.atan2(x_c);
        let sphere_arc = meridian_arc_moment(0.0, radius, radius, beta)
            - meridian_arc_moment(0.0, radius, radius, alpha);
        let fillet_arc = meridian_arc_moment(x_c, fillet, fillet, -beta)
            - meridian_arc_moment(x_c, fillet, fillet, beta);
        std::f64::consts::TAU * (2.0 * sphere_arc + fillet_arc)
    }

    fn sphere_lens_chamfer_removed(radius: f64, offset: f64, d_top: f64, d_bottom: f64) -> f64 {
        let rim_radius = (radius * radius - offset * offset).sqrt();
        let alpha = offset.atan2(rim_radius);
        let phi_top = 2.0 * (d_top / (2.0 * radius)).asin();
        let phi_bottom = 2.0 * (d_bottom / (2.0 * radius)).asin();
        let beta_top = alpha + phi_top;
        let beta_bottom = alpha + phi_bottom;
        let x_top = radius * beta_top.cos();
        let z_top = -offset + radius * beta_top.sin();
        let x_bottom = radius * beta_bottom.cos();
        let z_bottom = offset - radius * beta_bottom.sin();
        let top_arc = meridian_arc_moment(0.0, radius, radius, beta_top)
            - meridian_arc_moment(0.0, radius, radius, alpha);
        let bottom_arc = meridian_arc_moment(0.0, radius, radius, -alpha)
            - meridian_arc_moment(0.0, radius, radius, -beta_bottom);
        let dz = z_bottom - z_top;
        let line = dz / 6.0 * (x_top * x_top + x_top * x_bottom + x_bottom * x_bottom);
        std::f64::consts::TAU * (top_arc + bottom_arc + line)
    }

    #[test]
    fn sphere_lens_rim_blends_exact_volume() {
        let t = Tolerances::spike();
        let body = sphere_lens();
        let edge = sphere_lens_rim_edge(&body);
        let offset = 1.0;
        let radius = 5.0_f64.sqrt();
        let cap_height = radius - offset;
        let original =
            2.0 * std::f64::consts::PI * cap_height * cap_height * (radius - cap_height / 3.0);
        let got_original = volume(&body, &t);
        assert!(
            (got_original - original).abs() < 1e-6,
            "sphere lens volume={got_original} expected={original}"
        );
        let r = 0.2;
        let rounded = fillet(&body, &[edge], r, &t).unwrap();
        let removed = sphere_lens_fillet_removed(radius, offset, r);
        let got_fillet = volume(&rounded, &t);
        assert!(
            (got_fillet - (original - removed)).abs() < 1e-6,
            "sphere lens fillet vol={got_fillet} expected={}",
            original - removed
        );
        let d = 0.2;
        let chamfered = chamfer(&body, &[edge], ChamferSpec::Symmetric(d), &t).unwrap();
        let removed_chamfer = sphere_lens_chamfer_removed(radius, offset, d, d);
        let got_chamfer = volume(&chamfered, &t);
        assert!(
            (got_chamfer - (original - removed_chamfer)).abs() < 1e-6,
            "sphere lens chamfer vol={got_chamfer} expected={}",
            original - removed_chamfer
        );
        let d_top = 0.15;
        let d_bottom = 0.25;
        let asymmetric = chamfer(
            &body,
            &[edge],
            ChamferSpec::TwoDistances(d_top, d_bottom),
            &t,
        )
        .unwrap();
        let removed_asymmetric = sphere_lens_chamfer_removed(radius, offset, d_top, d_bottom);
        let got_asymmetric = volume(&asymmetric, &t);
        assert!(
            (got_asymmetric - (original - removed_asymmetric)).abs() < 1e-6,
            "sphere lens asymmetric chamfer vol={got_asymmetric} expected={}",
            original - removed_asymmetric
        );
    }

    #[test]
    fn transformed_sphere_lens_rim_fillet_exact_volume() {
        let t = Tolerances::spike();
        let body = sphere_lens();
        let rotation = Matrix3::from_columns(&[
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(-1.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
        ]);
        let rigid = ocad_math::Rigid3::new(rotation, Vector3::new(4.0, -3.0, 2.0));
        let moved = ocad_build::transformed_body(&body, &rigid);
        let center = rigid.apply_point(Point3::origin());
        let edge = rim_edge_at(&moved, center, 2.0);
        let radius = 5.0_f64.sqrt();
        let offset = 1.0;
        let cap_height = radius - offset;
        let original =
            2.0 * std::f64::consts::PI * cap_height * cap_height * (radius - cap_height / 3.0);
        let r = 0.2;
        let rounded = fillet(&moved, &[edge], r, &t).unwrap();
        let removed = sphere_lens_fillet_removed(radius, offset, r);
        let got = volume(&rounded, &t);
        assert!(
            (got - (original - removed)).abs() < 1e-6,
            "transformed sphere lens fillet vol={got} expected={}",
            original - removed
        );
    }

    fn torus_bulge(slope: f64) -> (Body, f64) {
        let t = Tolerances::spike();
        let z_j = 2.0 + 3.0_f64.sqrt() / 2.0;
        let r_bottom = 3.0 - z_j * slope;
        let x = Vector3::new(1.0, 0.0, 0.0);
        let y = Vector3::new(0.0, 1.0, 0.0);
        let z = Vector3::new(0.0, 0.0, 1.0);
        let mut b = BodyBuilder::new();
        let v_bottom = b.add_vertex_with_tolerance(Point3::new(r_bottom, 0.0, 0.0), t.linear);
        let v_mid = b.add_vertex_with_tolerance(Point3::new(3.0, 0.0, z_j), t.linear);
        let v_top = b.add_vertex_with_tolerance(Point3::new(2.0, 0.0, z_j), t.linear);
        let e_bottom = b
            .add_edge(
                Curve3::Circle(Circle3::try_new(Point3::origin(), x, y, r_bottom).unwrap()),
                (0.0, std::f64::consts::TAU),
                v_bottom,
                v_bottom,
                &t,
            )
            .unwrap();
        let e_mid = b
            .add_edge(
                Curve3::Circle(Circle3::try_new(Point3::new(0.0, 0.0, z_j), x, y, 3.0).unwrap()),
                (0.0, std::f64::consts::TAU),
                v_mid,
                v_mid,
                &t,
            )
            .unwrap();
        let e_top = b
            .add_edge(
                Curve3::Circle(Circle3::try_new(Point3::new(0.0, 0.0, z_j), x, y, 2.0).unwrap()),
                (0.0, std::f64::consts::TAU),
                v_top,
                v_top,
                &t,
            )
            .unwrap();
        let seam_start = Point3::new(r_bottom, 0.0, 0.0);
        let seam_end = Point3::new(3.0, 0.0, z_j);
        let seam_delta = seam_end - seam_start;
        let seam_length = seam_delta.norm();
        let seam_cyl = b
            .add_edge(
                Curve3::Line(Line3::try_new(seam_start, seam_delta / seam_length).unwrap()),
                (0.0, seam_length),
                v_bottom,
                v_mid,
                &t,
            )
            .unwrap();
        let seam_torus = b
            .add_edge(
                Curve3::Circle(Circle3::try_new(Point3::new(2.5, 0.0, 2.0), x, z, 1.0).unwrap()),
                (
                    std::f64::consts::FRAC_PI_3,
                    2.0 * std::f64::consts::FRAC_PI_3,
                ),
                v_mid,
                v_top,
                &t,
            )
            .unwrap();
        let use_edge = |edge: EdgeId, forward: bool| EdgeUse {
            edge,
            sense: if forward {
                Sense::Forward
            } else {
                Sense::Reversed
            },
        };
        let f_bottom = b
            .add_face(
                Surface::Plane(Plane::try_new(Point3::origin(), x, y).unwrap()),
                false,
                vec![Loop {
                    uses: vec![use_edge(e_bottom, false)],
                }],
                &t,
            )
            .unwrap();
        let side_surface = if slope.abs() <= 1.0e-12 {
            Surface::Cylinder(Cylinder::try_new(Point3::origin(), z, x, y, 3.0).unwrap())
        } else {
            let apex_z = z_j - 3.0 / slope;
            let semi_angle = ocad_math::deterministic::atan2(3.0 - r_bottom, z_j);
            Surface::Cone(
                Cone::try_new(Point3::new(0.0, 0.0, apex_z), z, x, y, semi_angle).unwrap(),
            )
        };
        let f_cyl = b
            .add_face(
                side_surface,
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(e_mid, false),
                        use_edge(seam_cyl, false),
                        use_edge(e_bottom, true),
                        use_edge(seam_cyl, true),
                    ],
                }],
                &t,
            )
            .unwrap();
        let f_torus = b
            .add_face(
                Surface::Torus(
                    Torus::try_new(Point3::new(0.0, 0.0, 2.0), x, y, z, 2.5, 1.0).unwrap(),
                ),
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(e_mid, true),
                        use_edge(seam_torus, true),
                        use_edge(e_top, false),
                        use_edge(seam_torus, false),
                    ],
                }],
                &t,
            )
            .unwrap();
        let f_top = b
            .add_face(
                Surface::Plane(Plane::try_new(Point3::new(0.0, 0.0, z_j), x, y).unwrap()),
                true,
                vec![Loop {
                    uses: vec![use_edge(e_top, true)],
                }],
                &t,
            )
            .unwrap();
        let shell = b
            .add_shell(
                [f_bottom, f_cyl, f_torus, f_top]
                    .into_iter()
                    .map(|face| FaceUse {
                        face,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &t,
            )
            .unwrap();
        b.add_solid(shell).unwrap();
        (b.build(), z_j)
    }

    fn cylinder_torus_fillet_removed(r: f64) -> f64 {
        let z_j = 2.0 + 3.0_f64.sqrt() / 2.0;
        let x_c = 3.0 - r;
        let dx = x_c - 2.5;
        let y_c = 2.0 + ((1.0 - r) * (1.0 - r) - dx * dx).sqrt();
        let t = z_j - y_c;
        let dir = (dx, y_c - 2.0);
        let offset = 1.0 - r;
        let p_torus = (2.5 + dir.0 / offset, 2.0 + dir.1 / offset);
        let v_c = (p_torus.1 - 2.0).atan2(p_torus.0 - 2.5);
        let theta_t = (p_torus.1 - y_c).atan2(p_torus.0 - x_c);
        let m_cyl = 4.5 * t;
        let m_torus = meridian_arc_moment(2.5, 1.0, 1.0, v_c)
            - meridian_arc_moment(2.5, 1.0, 1.0, std::f64::consts::FRAC_PI_3);
        let m_fillet =
            meridian_arc_moment(x_c, r, r, 0.0) - meridian_arc_moment(x_c, r, r, theta_t);
        std::f64::consts::TAU * (m_cyl + m_torus + m_fillet)
    }

    fn cylinder_torus_chamfer_removed(d_cylinder: f64, d_torus: f64) -> f64 {
        let z_j = 2.0 + 3.0_f64.sqrt() / 2.0;
        let phi = 2.0 * (d_torus / 2.0).asin();
        let v_c = std::f64::consts::FRAC_PI_3 + phi;
        let rho_t = 2.5 + v_c.cos();
        let z_t = 2.0 + v_c.sin();
        let z_rev = z_j - d_cylinder;
        let m_cyl = 4.5 * d_cylinder;
        let m_torus = meridian_arc_moment(2.5, 1.0, 1.0, v_c)
            - meridian_arc_moment(2.5, 1.0, 1.0, std::f64::consts::FRAC_PI_3);
        let dz = z_rev - z_t;
        let line = dz / 6.0 * (rho_t * rho_t + rho_t * 3.0 + 9.0);
        std::f64::consts::TAU * (m_cyl + m_torus + line)
    }

    #[test]
    fn cylinder_torus_bulge_rim_blends_exact_volume() {
        let t = Tolerances::spike();
        let (body, z_j) = torus_bulge(0.0);
        let edge = rim_edge_at(&body, Point3::new(0.0, 0.0, z_j), 3.0);
        let m_arc = meridian_arc_moment(2.5, 1.0, 1.0, 2.0 * std::f64::consts::FRAC_PI_3)
            - meridian_arc_moment(2.5, 1.0, 1.0, std::f64::consts::FRAC_PI_3);
        let original = std::f64::consts::TAU * (4.5 * z_j + m_arc);
        let got_original = volume(&body, &t);
        assert!(
            (got_original - original).abs() < 1e-6,
            "cylinder-torus volume={got_original} expected={original}"
        );
        let r = 0.2;
        let rounded = fillet(&body, &[edge], r, &t).unwrap();
        let removed = cylinder_torus_fillet_removed(r);
        let got_fillet = volume(&rounded, &t);
        assert!(
            (got_fillet - (original - removed)).abs() < 1e-6,
            "cylinder-torus fillet vol={got_fillet} expected={}",
            original - removed
        );
        let d = 0.2;
        let chamfered = chamfer(&body, &[edge], ChamferSpec::Symmetric(d), &t).unwrap();
        let removed_chamfer = cylinder_torus_chamfer_removed(d, d);
        let got_chamfer = volume(&chamfered, &t);
        assert!(
            (got_chamfer - (original - removed_chamfer)).abs() < 1e-6,
            "cylinder-torus chamfer vol={got_chamfer} expected={}",
            original - removed_chamfer
        );
        let d_cylinder = 0.15;
        let d_torus = 0.25;
        let asymmetric = chamfer(
            &body,
            &[edge],
            ChamferSpec::TwoDistances(d_cylinder, d_torus),
            &t,
        )
        .unwrap();
        let removed_asymmetric = cylinder_torus_chamfer_removed(d_cylinder, d_torus);
        let got_asymmetric = volume(&asymmetric, &t);
        assert!(
            (got_asymmetric - (original - removed_asymmetric)).abs() < 1e-6,
            "cylinder-torus asymmetric chamfer vol={got_asymmetric} expected={}",
            original - removed_asymmetric
        );
    }

    fn cone_torus_fillet_removed(slope: f64, r: f64) -> f64 {
        let z_j = 2.0 + 3.0_f64.sqrt() / 2.0;
        let alpha = slope.atan();
        let sin = alpha.sin();
        let cos = alpha.cos();
        let torus2 = (2.5, 2.0 - z_j);
        let p0 = (3.0 - r * cos, r * sin);
        let dir = (-sin, -cos);
        let q = (p0.0 - torus2.0, p0.1 - torus2.1);
        let offset = 1.0 - r;
        let b = q.0 * dir.0 + q.1 * dir.1;
        let c = q.0 * q.0 + q.1 * q.1 - offset * offset;
        let root = (b * b - c).sqrt();
        let mut best: Option<f64> = None;
        for t in [-b - root, -b + root] {
            if t <= 1.0e-9 {
                continue;
            }
            if best.is_none_or(|best| t < best) {
                best = Some(t);
            }
        }
        let t = best.expect("cone torus fillet root");
        let p_rev = (3.0 + t * dir.0, t * dir.1);
        let ball = (p_rev.0 - r * cos, p_rev.1 + r * sin);
        let p_torus = (
            torus2.0 + (ball.0 - torus2.0) / offset,
            torus2.1 + (ball.1 - torus2.1) / offset,
        );
        let v_c = (p_torus.1 - torus2.1).atan2(p_torus.0 - torus2.0);
        let theta_t = (p_torus.1 - ball.1).atan2(p_torus.0 - ball.0);
        let theta_rev = (-sin).atan2(cos);
        let line_cone = (-p_rev.1) / 6.0 * (p_rev.0 * p_rev.0 + p_rev.0 * 3.0 + 9.0);
        let m_torus = meridian_arc_moment(2.5, 1.0, 1.0, v_c)
            - meridian_arc_moment(2.5, 1.0, 1.0, std::f64::consts::FRAC_PI_3);
        let m_fillet = meridian_arc_moment(ball.0, r, r, theta_rev)
            - meridian_arc_moment(ball.0, r, r, theta_t);
        std::f64::consts::TAU * (line_cone + m_torus + m_fillet)
    }

    fn cone_torus_chamfer_removed(slope: f64, d_cone: f64, d_torus: f64) -> f64 {
        let z_j = 2.0 + 3.0_f64.sqrt() / 2.0;
        let alpha = slope.atan();
        let sin = alpha.sin();
        let cos = alpha.cos();
        let torus2 = (2.5, 2.0 - z_j);
        let p_rev = (3.0 - d_cone * sin, -d_cone * cos);
        let phi = 2.0 * (d_torus / 2.0).asin();
        let v_c = std::f64::consts::FRAC_PI_3 + phi;
        let p_torus = (torus2.0 + v_c.cos(), torus2.1 + v_c.sin());
        let line_cone = (-p_rev.1) / 6.0 * (p_rev.0 * p_rev.0 + p_rev.0 * 3.0 + 9.0);
        let m_torus = meridian_arc_moment(2.5, 1.0, 1.0, v_c)
            - meridian_arc_moment(2.5, 1.0, 1.0, std::f64::consts::FRAC_PI_3);
        let dz = p_rev.1 - p_torus.1;
        let line_ch = dz / 6.0 * (p_torus.0 * p_torus.0 + p_torus.0 * p_rev.0 + p_rev.0 * p_rev.0);
        std::f64::consts::TAU * (line_cone + m_torus + line_ch)
    }

    #[test]
    fn cone_torus_bulge_rim_blends_exact_volume() {
        let t = Tolerances::spike();
        let slope = 0.25_f64;
        let (body, z_j) = torus_bulge(slope);
        let edge = rim_edge_at(&body, Point3::new(0.0, 0.0, z_j), 3.0);
        let r_bottom = 3.0 - z_j * slope;
        let m_cone = z_j / 6.0 * (r_bottom * r_bottom + r_bottom * 3.0 + 9.0);
        let m_arc = meridian_arc_moment(2.5, 1.0, 1.0, 2.0 * std::f64::consts::FRAC_PI_3)
            - meridian_arc_moment(2.5, 1.0, 1.0, std::f64::consts::FRAC_PI_3);
        let original = std::f64::consts::TAU * (m_cone + m_arc);
        let got_original = volume(&body, &t);
        assert!(
            (got_original - original).abs() < 1e-6,
            "cone-torus volume={got_original} expected={original}"
        );
        let r = 0.2;
        let rounded = fillet(&body, &[edge], r, &t).unwrap();
        let removed = cone_torus_fillet_removed(slope, r);
        let got_fillet = volume(&rounded, &t);
        assert!(
            (got_fillet - (original - removed)).abs() < 1e-6,
            "cone-torus fillet vol={got_fillet} expected={}",
            original - removed
        );
        let d = 0.2;
        let chamfered = chamfer(&body, &[edge], ChamferSpec::Symmetric(d), &t).unwrap();
        let removed_chamfer = cone_torus_chamfer_removed(slope, d, d);
        let got_chamfer = volume(&chamfered, &t);
        assert!(
            (got_chamfer - (original - removed_chamfer)).abs() < 1e-6,
            "cone-torus chamfer vol={got_chamfer} expected={}",
            original - removed_chamfer
        );
        let d_cone = 0.15;
        let d_torus = 0.25;
        let asymmetric = chamfer(
            &body,
            &[edge],
            ChamferSpec::TwoDistances(d_cone, d_torus),
            &t,
        )
        .unwrap();
        let removed_asymmetric = cone_torus_chamfer_removed(slope, d_cone, d_torus);
        let got_asymmetric = volume(&asymmetric, &t);
        assert!(
            (got_asymmetric - (original - removed_asymmetric)).abs() < 1e-6,
            "cone-torus asymmetric chamfer vol={got_asymmetric} expected={}",
            original - removed_asymmetric
        );
    }

    #[test]
    fn transformed_cone_torus_bulge_rim_fillet_exact_volume() {
        let t = Tolerances::spike();
        let slope = 0.25_f64;
        let (body, z_j) = torus_bulge(slope);
        let rotation = Matrix3::from_columns(&[
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(-1.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
        ]);
        let rigid = ocad_math::Rigid3::new(rotation, Vector3::new(2.0, -3.0, 5.0));
        let moved = ocad_build::transformed_body(&body, &rigid);
        let center = rigid.apply_point(Point3::new(0.0, 0.0, z_j));
        let edge = rim_edge_at(&moved, center, 3.0);
        let r_bottom = 3.0 - z_j * slope;
        let m_cone = z_j / 6.0 * (r_bottom * r_bottom + r_bottom * 3.0 + 9.0);
        let m_arc = meridian_arc_moment(2.5, 1.0, 1.0, 2.0 * std::f64::consts::FRAC_PI_3)
            - meridian_arc_moment(2.5, 1.0, 1.0, std::f64::consts::FRAC_PI_3);
        let original = std::f64::consts::TAU * (m_cone + m_arc);
        let r = 0.2;
        let rounded = fillet(&moved, &[edge], r, &t).unwrap();
        let removed = cone_torus_fillet_removed(slope, r);
        let got = volume(&rounded, &t);
        assert!(
            (got - (original - removed)).abs() < 1e-6,
            "transformed cone-torus fillet vol={got} expected={}",
            original - removed
        );
    }

    fn sphere_torus_bulge() -> (Body, f64) {
        let t = Tolerances::spike();
        let z_j = 2.0 + 3.0_f64.sqrt() / 2.0;
        let radius = (9.0 + z_j * z_j).sqrt();
        let alpha = z_j.atan2(3.0);
        let x = Vector3::new(1.0, 0.0, 0.0);
        let y = Vector3::new(0.0, 1.0, 0.0);
        let z = Vector3::new(0.0, 0.0, 1.0);
        let mut b = BodyBuilder::new();
        let v_bottom = b.add_vertex_with_tolerance(Point3::new(radius, 0.0, 0.0), t.linear);
        let v_mid = b.add_vertex_with_tolerance(Point3::new(3.0, 0.0, z_j), t.linear);
        let v_top = b.add_vertex_with_tolerance(Point3::new(2.0, 0.0, z_j), t.linear);
        let e_bottom = b
            .add_edge(
                Curve3::Circle(Circle3::try_new(Point3::origin(), x, y, radius).unwrap()),
                (0.0, std::f64::consts::TAU),
                v_bottom,
                v_bottom,
                &t,
            )
            .unwrap();
        let e_mid = b
            .add_edge(
                Curve3::Circle(Circle3::try_new(Point3::new(0.0, 0.0, z_j), x, y, 3.0).unwrap()),
                (0.0, std::f64::consts::TAU),
                v_mid,
                v_mid,
                &t,
            )
            .unwrap();
        let e_top = b
            .add_edge(
                Curve3::Circle(Circle3::try_new(Point3::new(0.0, 0.0, z_j), x, y, 2.0).unwrap()),
                (0.0, std::f64::consts::TAU),
                v_top,
                v_top,
                &t,
            )
            .unwrap();
        let seam_sphere = b
            .add_edge(
                Curve3::Circle(Circle3::try_new(Point3::origin(), x, z, radius).unwrap()),
                (0.0, alpha),
                v_bottom,
                v_mid,
                &t,
            )
            .unwrap();
        let seam_torus = b
            .add_edge(
                Curve3::Circle(Circle3::try_new(Point3::new(2.5, 0.0, 2.0), x, z, 1.0).unwrap()),
                (
                    std::f64::consts::FRAC_PI_3,
                    2.0 * std::f64::consts::FRAC_PI_3,
                ),
                v_mid,
                v_top,
                &t,
            )
            .unwrap();
        let use_edge = |edge: EdgeId, forward: bool| EdgeUse {
            edge,
            sense: if forward {
                Sense::Forward
            } else {
                Sense::Reversed
            },
        };
        let f_bottom = b
            .add_face(
                Surface::Plane(Plane::try_new(Point3::origin(), x, y).unwrap()),
                false,
                vec![Loop {
                    uses: vec![use_edge(e_bottom, false)],
                }],
                &t,
            )
            .unwrap();
        let f_sphere = b
            .add_face(
                Surface::Sphere(
                    ocad_geom::Sphere::try_new(Point3::origin(), x, y, z, radius).unwrap(),
                ),
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(e_bottom, true),
                        use_edge(seam_sphere, true),
                        use_edge(e_mid, false),
                        use_edge(seam_sphere, false),
                    ],
                }],
                &t,
            )
            .unwrap();
        let f_torus = b
            .add_face(
                Surface::Torus(
                    Torus::try_new(Point3::new(0.0, 0.0, 2.0), x, y, z, 2.5, 1.0).unwrap(),
                ),
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(e_mid, true),
                        use_edge(seam_torus, true),
                        use_edge(e_top, false),
                        use_edge(seam_torus, false),
                    ],
                }],
                &t,
            )
            .unwrap();
        let f_top = b
            .add_face(
                Surface::Plane(Plane::try_new(Point3::new(0.0, 0.0, z_j), x, y).unwrap()),
                true,
                vec![Loop {
                    uses: vec![use_edge(e_top, true)],
                }],
                &t,
            )
            .unwrap();
        let shell = b
            .add_shell(
                [f_bottom, f_sphere, f_torus, f_top]
                    .into_iter()
                    .map(|face| FaceUse {
                        face,
                        sense: Sense::Forward,
                    })
                    .collect(),
                &t,
            )
            .unwrap();
        b.add_solid(shell).unwrap();
        (b.build(), z_j)
    }

    fn sphere_torus_fillet_removed(r: f64) -> f64 {
        let z_j = 2.0 + 3.0_f64.sqrt() / 2.0;
        let radius = (9.0 + z_j * z_j).sqrt();
        let alpha = z_j.atan2(3.0);
        let sphere2 = (0.0, -z_j);
        let torus2 = (2.5, 2.0 - z_j);
        let offset_sphere = radius - r;
        let offset_torus = 1.0 - r;
        let dvec = (torus2.0 - sphere2.0, torus2.1 - sphere2.1);
        let separation = (dvec.0 * dvec.0 + dvec.1 * dvec.1).sqrt();
        let along = (separation * separation + offset_sphere * offset_sphere
            - offset_torus * offset_torus)
            / (2.0 * separation);
        let chord = (offset_sphere * offset_sphere - along * along).sqrt();
        let base = (
            sphere2.0 + dvec.0 * (along / separation),
            sphere2.1 + dvec.1 * (along / separation),
        );
        let perp = (-dvec.1 / separation, dvec.0 / separation);
        let mut best: Option<(f64, (f64, f64))> = None;
        for sign in [1.0, -1.0] {
            let candidate = (
                base.0 + perp.0 * chord * sign,
                base.1 + perp.1 * chord * sign,
            );
            if candidate.0 <= 0.0 {
                continue;
            }
            let dist = ((candidate.0 - 3.0).powi(2) + candidate.1 * candidate.1).sqrt();
            if best.is_none_or(|(best_dist, _)| dist < best_dist) {
                best = Some((dist, candidate));
            }
        }
        let (_, ball) = best.expect("sphere-torus fillet center");
        let p_sphere = (
            (ball.0 - sphere2.0) * (radius / offset_sphere),
            sphere2.1 + (ball.1 - sphere2.1) * (radius / offset_sphere),
        );
        let p_torus = (
            torus2.0 + (ball.0 - torus2.0) / offset_torus,
            torus2.1 + (ball.1 - torus2.1) / offset_torus,
        );
        let theta_s = (p_sphere.1 - sphere2.1).atan2(p_sphere.0 - sphere2.0);
        let v_c = (p_torus.1 - torus2.1).atan2(p_torus.0 - torus2.0);
        let theta_pt = (p_torus.1 - ball.1).atan2(p_torus.0 - ball.0);
        let theta_ps = (p_sphere.1 - ball.1).atan2(p_sphere.0 - ball.0);
        let mut delta = theta_ps - theta_pt;
        while delta > std::f64::consts::PI {
            delta -= std::f64::consts::TAU;
        }
        while delta < -std::f64::consts::PI {
            delta += std::f64::consts::TAU;
        }
        let m_sphere = meridian_arc_moment(0.0, radius, radius, alpha)
            - meridian_arc_moment(0.0, radius, radius, theta_s);
        let m_torus = meridian_arc_moment(2.5, 1.0, 1.0, v_c)
            - meridian_arc_moment(2.5, 1.0, 1.0, std::f64::consts::FRAC_PI_3);
        let m_fillet = meridian_arc_moment(ball.0, r, r, theta_pt + delta)
            - meridian_arc_moment(ball.0, r, r, theta_pt);
        std::f64::consts::TAU * (m_sphere + m_torus + m_fillet)
    }

    fn sphere_torus_chamfer_removed(d_sphere: f64, d_torus: f64) -> f64 {
        let z_j = 2.0 + 3.0_f64.sqrt() / 2.0;
        let radius = (9.0 + z_j * z_j).sqrt();
        let alpha = z_j.atan2(3.0);
        let phi_s = 2.0 * (d_sphere / (2.0 * radius)).asin();
        let phi_t = 2.0 * (d_torus / 2.0).asin();
        let theta_s = alpha - phi_s;
        let v_c = std::f64::consts::FRAC_PI_3 + phi_t;
        let rho_s = radius * theta_s.cos();
        let z_s = -z_j + radius * theta_s.sin();
        let rho_t = 2.5 + v_c.cos();
        let z_t = 2.0 + v_c.sin() - z_j;
        let m_sphere = meridian_arc_moment(0.0, radius, radius, alpha)
            - meridian_arc_moment(0.0, radius, radius, theta_s);
        let m_torus = meridian_arc_moment(2.5, 1.0, 1.0, v_c)
            - meridian_arc_moment(2.5, 1.0, 1.0, std::f64::consts::FRAC_PI_3);
        let dz = z_s - z_t;
        let line = dz / 6.0 * (rho_t * rho_t + rho_t * rho_s + rho_s * rho_s);
        std::f64::consts::TAU * (m_sphere + m_torus + line)
    }

    #[test]
    fn sphere_torus_bulge_rim_blends_exact_volume() {
        let t = Tolerances::spike();
        let (body, z_j) = sphere_torus_bulge();
        let edge = rim_edge_at(&body, Point3::new(0.0, 0.0, z_j), 3.0);
        let radius = (9.0 + z_j * z_j).sqrt();
        let alpha = z_j.atan2(3.0);
        let m_sphere = meridian_arc_moment(0.0, radius, radius, alpha)
            - meridian_arc_moment(0.0, radius, radius, 0.0);
        let m_arc = meridian_arc_moment(2.5, 1.0, 1.0, 2.0 * std::f64::consts::FRAC_PI_3)
            - meridian_arc_moment(2.5, 1.0, 1.0, std::f64::consts::FRAC_PI_3);
        let original = std::f64::consts::TAU * (m_sphere + m_arc);
        let got_original = volume(&body, &t);
        assert!(
            (got_original - original).abs() < 1e-6,
            "sphere-torus volume={got_original} expected={original}"
        );
        let r = 0.2;
        let rounded = fillet(&body, &[edge], r, &t).unwrap();
        let removed = sphere_torus_fillet_removed(r);
        let got_fillet = volume(&rounded, &t);
        assert!(
            (got_fillet - (original - removed)).abs() < 1e-6,
            "sphere-torus fillet vol={got_fillet} expected={}",
            original - removed
        );
        let d = 0.2;
        let chamfered = chamfer(&body, &[edge], ChamferSpec::Symmetric(d), &t).unwrap();
        let removed_chamfer = sphere_torus_chamfer_removed(d, d);
        let got_chamfer = volume(&chamfered, &t);
        assert!(
            (got_chamfer - (original - removed_chamfer)).abs() < 1e-6,
            "sphere-torus chamfer vol={got_chamfer} expected={}",
            original - removed_chamfer
        );
        let d_sphere = 0.15;
        let d_torus = 0.25;
        let asymmetric = chamfer(
            &body,
            &[edge],
            ChamferSpec::TwoDistances(d_sphere, d_torus),
            &t,
        )
        .unwrap();
        let removed_asymmetric = sphere_torus_chamfer_removed(d_sphere, d_torus);
        let got_asymmetric = volume(&asymmetric, &t);
        assert!(
            (got_asymmetric - (original - removed_asymmetric)).abs() < 1e-6,
            "sphere-torus asymmetric chamfer vol={got_asymmetric} expected={}",
            original - removed_asymmetric
        );
    }
}
