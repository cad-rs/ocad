//! Analytic recognition of B-spline faces and edges (H-11): planar,
//! cylindrical, spherical and conical spline surfaces and straight or
//! circular spline edges are replaced by their analytic carriers, with
//! pcurves rebuilt on the new parameterizations.
//!
//! A surface candidate is fitted from a centered sample grid and verified
//! at every sample within the face's working tolerance; edge candidates are
//! verified over the edge range. A conversion whose pcurve rebuild fails on
//! any face is reverted, so the pass never leaves an edge or face with a
//! pcurve in the wrong parameterization.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_brep::{Body, Curve3, EdgeGeometry, Pcurve, Surface};
use ocad_geom::{BSplineCurve, BSplineSurface, Circle3, Cone, Cylinder, Line3, Plane, Sphere};
use ocad_topo::{EdgeId, FaceId, ShellId, SolidId, VertexId};

use crate::same_domain::build_face_pcurve;
use crate::{HealError, HealingOptions, project_point_to_surface, unwrap_u};

/// Result of the analytic recognition pass.
pub(crate) struct RecognitionResult {
    pub(crate) body: Body,
    pub(crate) surfaces: usize,
    pub(crate) curves: usize,
    pub(crate) max_deviation: f64,
}

struct SurfaceCandidate {
    surface: Surface,
    sense: bool,
    deviation: f64,
}

struct CurveCandidate {
    curve: Curve3,
    range: (f64, f64),
    tolerance: f64,
    deviation: f64,
}

struct Sample {
    point: Point3<f64>,
    normal: Option<Vector3<f64>>,
}

enum Attempt {
    Done { body: Box<Body>, max_deviation: f64 },
    RevertSurface(FaceId),
    RevertCurve(EdgeId),
}

/// Recognizes spline faces and edges as analytic carriers (H-11).
pub(crate) fn recognize_analytic(
    body: &Body,
    options: &HealingOptions,
) -> Result<RecognitionResult, HealError> {
    let topo = body.topo();
    let t = options.tolerances;
    let angular = t.angular.max(1.0e-9);
    let mut surface_candidates: BTreeMap<FaceId, SurfaceCandidate> = BTreeMap::new();
    for face_index in 0..topo.len_faces() {
        let face = FaceId(face_index as u32);
        let geometry = body
            .face(face)
            .map_err(|_| HealError::Missing("face geometry"))?;
        let Surface::Spline(spline) = &geometry.surface else {
            continue;
        };
        if geometry.window.is_some() {
            continue;
        }
        let mut seen_edges = BTreeSet::new();
        let pcurves_ok = geometry
            .pcurves
            .iter()
            .all(|pcurve| pcurve.sense.is_none() && seen_edges.insert(pcurve.edge));
        if !pcurves_ok {
            continue;
        }
        let tolerance = t.linear.max(geometry.tolerance);
        let Some((surface, deviation)) = recognize_spline_surface(spline, tolerance, angular)
        else {
            continue;
        };
        let Some(sense) = face_sense_for_spline(spline, geometry.sense, &surface) else {
            continue;
        };
        surface_candidates.insert(
            face,
            SurfaceCandidate {
                surface,
                sense,
                deviation,
            },
        );
    }

    let mut curve_candidates: BTreeMap<EdgeId, CurveCandidate> = BTreeMap::new();
    for edge_index in 0..topo.len_edges() {
        let edge = EdgeId(edge_index as u32);
        let geometry = body
            .edge(edge)
            .map_err(|_| HealError::Missing("edge geometry"))?;
        let Curve3::Spline(spline) = &geometry.curve else {
            continue;
        };
        if geometry.degenerated {
            continue;
        }
        let mut pcurves_ok = true;
        for face_index in 0..topo.len_faces() {
            let face_geometry = body
                .face(FaceId(face_index as u32))
                .map_err(|_| HealError::Missing("face geometry"))?;
            let mut matching = face_geometry
                .pcurves
                .iter()
                .filter(|pcurve| pcurve.edge == edge);
            if let Some(pcurve) = matching.next() {
                if pcurve.sense.is_some() || matching.next().is_some() {
                    pcurves_ok = false;
                    break;
                }
            }
        }
        if !pcurves_ok {
            continue;
        }
        let tolerance = t.linear.max(geometry.tolerance);
        let Some((curve, range, deviation)) =
            recognize_spline_curve(spline, geometry.range, tolerance, angular)
        else {
            continue;
        };
        curve_candidates.insert(
            edge,
            CurveCandidate {
                curve,
                range,
                tolerance: geometry.tolerance.max(deviation),
                deviation,
            },
        );
    }

    loop {
        match build_once(body, &surface_candidates, &curve_candidates, options)? {
            Attempt::Done {
                body,
                max_deviation,
            } => {
                return Ok(RecognitionResult {
                    body: *body,
                    surfaces: surface_candidates.len(),
                    curves: curve_candidates.len(),
                    max_deviation,
                });
            }
            Attempt::RevertSurface(face) => {
                if surface_candidates.remove(&face).is_none() {
                    return Err(HealError::Rebuild("recognition surface revert"));
                }
            }
            Attempt::RevertCurve(edge) => {
                if curve_candidates.remove(&edge).is_none() {
                    return Err(HealError::Rebuild("recognition curve revert"));
                }
            }
        }
    }
}

fn build_once(
    body: &Body,
    surfaces: &BTreeMap<FaceId, SurfaceCandidate>,
    curves: &BTreeMap<EdgeId, CurveCandidate>,
    options: &HealingOptions,
) -> Result<Attempt, HealError> {
    let topo = body.topo();
    let t = options.tolerances;
    let mut out = Body::new();
    for index in 0..topo.len_vertices() {
        let vertex = VertexId(index as u32);
        let point = body
            .point(vertex)
            .map_err(|_| HealError::Missing("vertex point"))?;
        out.add_vertex(point);
    }
    for index in 0..topo.len_edges() {
        let edge = EdgeId(index as u32);
        let geometry = body
            .edge(edge)
            .map_err(|_| HealError::Missing("edge geometry"))?;
        let start = topo
            .edge_start(edge)
            .ok_or(HealError::Missing("edge start"))?;
        let end = topo.edge_end(edge).ok_or(HealError::Missing("edge end"))?;
        if let Some(candidate) = curves.get(&edge) {
            let tolerance = geometry
                .tolerance
                .max(candidate.tolerance)
                .max(candidate.deviation);
            out.add_edge(
                start,
                end,
                candidate.curve.clone(),
                candidate.range,
                tolerance,
            )
            .ok_or(HealError::Rebuild("recognized edge"))?;
        } else if geometry.degenerated {
            out.add_degenerated_edge(start, geometry.tolerance)
                .ok_or(HealError::Rebuild("degenerated edge"))?;
        } else {
            out.add_edge(
                start,
                end,
                geometry.curve.clone(),
                geometry.range,
                geometry.tolerance,
            )
            .ok_or(HealError::Rebuild("edge"))?;
        }
    }
    let mut max_deviation = 0.0f64;
    for index in 0..topo.len_faces() {
        let face = FaceId(index as u32);
        let geometry = body
            .face(face)
            .map_err(|_| HealError::Missing("face geometry"))?;
        let loops = topo
            .face_loops(face)
            .ok_or(HealError::Missing("face loops"))?
            .to_vec();
        let (surface, sense, face_tolerance) = if let Some(candidate) = surfaces.get(&face) {
            (
                candidate.surface.clone(),
                candidate.sense,
                geometry.tolerance.max(candidate.deviation),
            )
        } else {
            (geometry.surface.clone(), geometry.sense, geometry.tolerance)
        };
        let surface_changed = surfaces.contains_key(&face);
        let mut pcurves = Vec::with_capacity(geometry.pcurves.len());
        for pcurve in &geometry.pcurves {
            let edge_changed = curves.contains_key(&pcurve.edge);
            if !surface_changed && !edge_changed {
                pcurves.push(pcurve.clone());
                continue;
            }
            let edge_geometry = final_edge_geometry(body, pcurve.edge, curves)?;
            let Some((curve, deviation)) =
                build_face_pcurve(&surface, face_tolerance, &edge_geometry, options)
            else {
                if surface_changed {
                    return Ok(Attempt::RevertSurface(face));
                }
                if edge_changed {
                    return Ok(Attempt::RevertCurve(pcurve.edge));
                }
                return Err(HealError::Rebuild("recognized pcurve"));
            };
            max_deviation = max_deviation.max(deviation);
            pcurves.push(Pcurve {
                edge: pcurve.edge,
                curve,
                range: edge_geometry.range,
                sense: None,
            });
        }
        let new_face = out.add_face(loops, surface, sense, face_tolerance);
        out.set_face_window(new_face, geometry.window)
            .map_err(|_| HealError::Rebuild("face window"))?;
        out.set_face_outer(new_face, geometry.outer.clone())
            .map_err(|_| HealError::Rebuild("face outer bounds"))?;
        for pcurve in pcurves {
            out.add_face_pcurve(new_face, pcurve)
                .map_err(|_| HealError::Rebuild("face pcurve"))?;
        }
    }
    for shell_index in 0..topo.len_shells() {
        let shell = ShellId(shell_index as u32);
        let faces = topo
            .shell_faces(shell)
            .ok_or(HealError::Missing("shell faces"))?;
        let tolerance = body.shell_tolerance(shell).unwrap_or(t.linear);
        out.add_shell(faces.to_vec(), tolerance);
    }
    for solid_index in 0..topo.len_solids() {
        let solid = SolidId(solid_index as u32);
        let data = body.solid(solid).map_err(|_| HealError::Missing("solid"))?;
        out.add_solid_with_voids(data.shell, data.voids)
            .ok_or(HealError::Rebuild("solid"))?;
    }
    out.orientation = body.orientation;
    let recognition_deviation = surfaces
        .values()
        .map(|candidate| candidate.deviation)
        .chain(curves.values().map(|candidate| candidate.deviation))
        .fold(0.0f64, f64::max);
    Ok(Attempt::Done {
        body: Box::new(out),
        max_deviation: max_deviation.max(recognition_deviation),
    })
}

fn final_edge_geometry(
    body: &Body,
    edge: EdgeId,
    curves: &BTreeMap<EdgeId, CurveCandidate>,
) -> Result<EdgeGeometry, HealError> {
    let geometry = body
        .edge(edge)
        .map_err(|_| HealError::Missing("edge geometry"))?;
    if let Some(candidate) = curves.get(&edge) {
        Ok(EdgeGeometry {
            curve: candidate.curve.clone(),
            range: candidate.range,
            tolerance: geometry
                .tolerance
                .max(candidate.tolerance)
                .max(candidate.deviation),
            degenerated: false,
        })
    } else {
        Ok(geometry.clone())
    }
}

fn orthonormal_basis(axis: &Vector3<f64>) -> (Vector3<f64>, Vector3<f64>) {
    let trial = if axis.x.abs() < 0.9 {
        Vector3::new(1.0, 0.0, 0.0)
    } else {
        Vector3::new(0.0, 1.0, 0.0)
    };
    let projected = trial - axis * axis.dot(&trial);
    let first = projected / projected.norm();
    (first, axis.cross(&first))
}

fn sample_spline_surface(spline: &BSplineSurface, count: usize) -> Option<Vec<Sample>> {
    let ((u0, u1), (v0, v1)) = spline.domain();
    if !(u0.is_finite()
        && u1.is_finite()
        && v0.is_finite()
        && v1.is_finite()
        && u1 > u0
        && v1 > v0
        && count >= 2)
    {
        return None;
    }
    let mut samples = Vec::with_capacity(count * count);
    for iu in 0..count {
        let fu = (iu as f64 + 0.5) / count as f64;
        let u = u0 + (u1 - u0) * fu;
        for iv in 0..count {
            let fv = (iv as f64 + 0.5) / count as f64;
            let v = v0 + (v1 - v0) * fv;
            let point = spline.point(u, v).ok()?;
            if ![point.x, point.y, point.z]
                .iter()
                .all(|value| value.is_finite())
            {
                return None;
            }
            let normal = match (spline.u_derivative(u, v), spline.v_derivative(u, v)) {
                (Ok(du), Ok(dv)) => {
                    let cross = du.cross(&dv);
                    let length = cross.norm();
                    if length.is_finite() && length > 1.0e-12 {
                        Some(cross / length)
                    } else {
                        None
                    }
                }
                _ => None,
            };
            samples.push(Sample { point, normal });
        }
    }
    Some(samples)
}

fn recognize_spline_surface(
    spline: &BSplineSurface,
    tolerance: f64,
    angular: f64,
) -> Option<(Surface, f64)> {
    let samples = sample_spline_surface(spline, 11)?;
    let points: Vec<Point3<f64>> = samples.iter().map(|sample| sample.point).collect();
    if let Some((origin, normal, deviation)) = fit_plane(&points, tolerance) {
        let (x_dir, y_dir) = orthonormal_basis(&normal);
        if let Ok(plane) = Plane::try_new(origin, x_dir, y_dir) {
            return Some((Surface::Plane(plane), deviation));
        }
    }
    if let Some((cylinder, deviation)) = fit_cylinder(&samples, tolerance) {
        return Some((Surface::Cylinder(cylinder), deviation));
    }
    if let Some((sphere, deviation)) = fit_sphere(&points, tolerance) {
        return Some((Surface::Sphere(sphere), deviation));
    }
    if let Some((cone, deviation)) = fit_cone(&samples, tolerance, angular) {
        return Some((Surface::Cone(cone), deviation));
    }
    None
}

fn fit_plane(points: &[Point3<f64>], tolerance: f64) -> Option<(Point3<f64>, Vector3<f64>, f64)> {
    if points.len() < 3 {
        return None;
    }
    let p0 = points[0];
    let mut farthest = (0.0f64, 0usize);
    for (index, point) in points.iter().enumerate() {
        let distance = (point - p0).norm_squared();
        if distance > farthest.0 {
            farthest = (distance, index);
        }
    }
    let p1 = points[farthest.1];
    let base = (p1 - p0).norm();
    if !(base.is_finite() && base > tolerance) {
        return None;
    }
    let along = (p1 - p0) / base;
    let mut height = (0.0f64, 0usize);
    for (index, point) in points.iter().enumerate() {
        let vector = point - p0;
        let offset = vector - along * along.dot(&vector);
        let distance = offset.norm();
        if distance > height.0 {
            height = (distance, index);
        }
    }
    if !(height.0.is_finite() && height.0 > tolerance) {
        return None;
    }
    let p2 = points[height.1];
    let cross = (p1 - p0).cross(&(p2 - p0));
    let length = cross.norm();
    if !(length.is_finite() && length > 1.0e-30) {
        return None;
    }
    let normal = cross / length;
    let mut max_deviation = 0.0f64;
    for point in points {
        let distance = normal.dot(&(point - p0)).abs();
        if !distance.is_finite() || distance > tolerance {
            return None;
        }
        max_deviation = max_deviation.max(distance);
    }
    Some((p0, normal, max_deviation))
}

fn axis_from_normals(samples: &[&Sample]) -> Option<Vector3<f64>> {
    let normals: Vec<Vector3<f64>> = samples.iter().filter_map(|sample| sample.normal).collect();
    if normals.len() < 3 {
        return None;
    }
    let mean = normals
        .iter()
        .fold(Vector3::zeros(), |sum, normal| sum + normal)
        / normals.len() as f64;
    let spread = normals
        .iter()
        .map(|normal| (normal - mean).norm())
        .fold(0.0f64, f64::max);
    if !(spread.is_finite() && spread > 1.0e-7) {
        return None;
    }
    let mut covariance = Matrix3::zeros();
    for normal in &normals {
        let delta = normal - mean;
        covariance += delta * delta.transpose();
    }
    let eigen = covariance.symmetric_eigen();
    let mut best = 0usize;
    let mut smallest = f64::INFINITY;
    for index in 0..3 {
        let value = eigen.eigenvalues[index];
        if value < smallest {
            smallest = value;
            best = index;
        }
    }
    if !smallest.is_finite() {
        return None;
    }
    let axis = eigen.eigenvectors.column(best).into_owned();
    let length = axis.norm();
    if !(length.is_finite() && length > 1.0e-12) {
        return None;
    }
    Some(axis / length)
}

fn fit_cylinder(samples: &[Sample], tolerance: f64) -> Option<(Cylinder, f64)> {
    let normal_samples: Vec<&Sample> = samples
        .iter()
        .filter(|sample| sample.normal.is_some())
        .collect();
    if normal_samples.len() < 4 || normal_samples.len() * 2 < samples.len() {
        return None;
    }
    let axis = axis_from_normals(&normal_samples)?;
    let (e1, e2) = orthonormal_basis(&axis);
    let reference = samples[0].point;
    let mut scale = 0.0f64;
    for sample in samples {
        let vector = sample.point - reference;
        scale = scale.max(vector.dot(&e1).abs()).max(vector.dot(&e2).abs());
    }
    if !(scale.is_finite() && scale > tolerance) {
        return None;
    }
    let mut matrix = Matrix3::zeros();
    let mut rhs = Vector3::zeros();
    for sample in samples {
        let vector = sample.point - reference;
        let x = vector.dot(&e1) / scale;
        let y = vector.dot(&e2) / scale;
        let value = x * x + y * y;
        let row = Vector3::new(2.0 * x, 2.0 * y, 1.0);
        matrix += row * row.transpose();
        rhs += row * value;
    }
    let determinant = matrix.determinant();
    if !determinant.is_finite() || determinant.abs() < 1.0e-18 {
        return None;
    }
    let solution = matrix.lu().solve(&rhs)?;
    if !solution.iter().all(|value| value.is_finite()) {
        return None;
    }
    let origin = reference + e1 * (solution.x * scale) + e2 * (solution.y * scale);
    let mut sum_radius = 0.0f64;
    let mut radii = Vec::with_capacity(samples.len());
    for sample in samples {
        let vector = sample.point - origin;
        let along = vector.dot(&axis);
        let radial = vector - axis * along;
        let radius = radial.norm();
        if !radius.is_finite() {
            return None;
        }
        radii.push(radius);
        sum_radius += radius;
    }
    let radius = sum_radius / radii.len() as f64;
    if !(radius.is_finite() && radius > tolerance) {
        return None;
    }
    let mut max_deviation = 0.0f64;
    for value in &radii {
        let deviation = (value - radius).abs();
        if !deviation.is_finite() || deviation > tolerance {
            return None;
        }
        max_deviation = max_deviation.max(deviation);
    }
    let x_dir = e1;
    let y_dir = axis.cross(&x_dir);
    let cylinder = Cylinder::try_new(origin, axis, x_dir, y_dir, radius).ok()?;
    Some((cylinder, max_deviation))
}

fn fit_sphere(points: &[Point3<f64>], tolerance: f64) -> Option<(Sphere, f64)> {
    if points.len() < 4 {
        return None;
    }
    let p0 = points[0];
    let scale = points
        .iter()
        .map(|point| (point - p0).norm())
        .fold(0.0f64, f64::max);
    if !(scale.is_finite() && scale > tolerance) {
        return None;
    }
    let mut matrix = Matrix3::zeros();
    let mut rhs = Vector3::zeros();
    for point in points.iter().skip(1) {
        let q = (point - p0) / scale;
        let value = q.norm_squared();
        let row = q * 2.0;
        matrix += row * row.transpose();
        rhs += row * value;
    }
    let determinant = matrix.determinant();
    if !determinant.is_finite() || determinant.abs() < 1.0e-18 {
        return None;
    }
    let solution = matrix.lu().solve(&rhs)?;
    if !solution.iter().all(|value| value.is_finite()) {
        return None;
    }
    let center = p0 + solution * scale;
    let mut sum_radius = 0.0f64;
    let mut radii = Vec::with_capacity(points.len());
    for point in points {
        let radius = (point - center).norm();
        if !radius.is_finite() {
            return None;
        }
        radii.push(radius);
        sum_radius += radius;
    }
    let radius = sum_radius / radii.len() as f64;
    if !(radius.is_finite() && radius > tolerance) {
        return None;
    }
    let mut max_deviation = 0.0f64;
    for value in &radii {
        let deviation = (value - radius).abs();
        if !deviation.is_finite() || deviation > tolerance {
            return None;
        }
        max_deviation = max_deviation.max(deviation);
    }
    let sphere = Sphere::try_new(
        center,
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
        radius,
    )
    .ok()?;
    Some((sphere, max_deviation))
}

fn fit_cone(samples: &[Sample], tolerance: f64, angular: f64) -> Option<(Cone, f64)> {
    let normal_samples: Vec<&Sample> = samples
        .iter()
        .filter(|sample| sample.normal.is_some())
        .collect();
    if normal_samples.len() < 4 || normal_samples.len() * 2 < samples.len() {
        return None;
    }
    let axis_candidate = axis_from_normals(&normal_samples)?;
    let mut matrix = Matrix3::zeros();
    let mut rhs = Vector3::zeros();
    for sample in &normal_samples {
        let normal = sample.normal?;
        let row = normal;
        matrix += row * row.transpose();
        rhs += row * normal.dot(&sample.point.coords);
    }
    let determinant = matrix.determinant();
    if !determinant.is_finite() || determinant.abs() < 1.0e-18 {
        return None;
    }
    let solution = matrix.lu().solve(&rhs)?;
    if !solution.iter().all(|value| value.is_finite()) {
        return None;
    }
    let apex = Point3::from(solution);
    let mut axis = axis_candidate;
    let mean_axial: f64 = samples
        .iter()
        .map(|sample| (sample.point - apex).dot(&axis))
        .sum();
    if mean_axial < 0.0 {
        axis = -axis;
    }
    let mut sum_along_radius = 0.0f64;
    let mut sum_along_sq = 0.0f64;
    let mut values = Vec::with_capacity(samples.len());
    for sample in samples {
        let vector = sample.point - apex;
        let along = vector.dot(&axis);
        let radial = vector - axis * along;
        let radius = radial.norm();
        if !(along.is_finite() && radius.is_finite()) || along < -tolerance {
            return None;
        }
        values.push((along, radius));
        sum_along_radius += along * radius;
        sum_along_sq += along * along;
    }
    if sum_along_sq <= 1.0e-30 {
        return None;
    }
    let slope = sum_along_radius / sum_along_sq;
    if !(slope.is_finite() && slope > 0.0) {
        return None;
    }
    let semi_angle = ocad_math::deterministic::atan(slope);
    if !(semi_angle > 1.0e-9
        && semi_angle < std::f64::consts::FRAC_PI_2 - 1.0e-9
        && angular.is_finite())
    {
        return None;
    }
    let mut max_deviation = 0.0f64;
    for (along, radius) in values {
        let deviation = (radius - slope * along).abs();
        if !deviation.is_finite() || deviation > tolerance {
            return None;
        }
        max_deviation = max_deviation.max(deviation);
    }
    let (x_dir, y_dir) = orthonormal_basis(&axis);
    let cone = Cone::try_new(apex, axis, x_dir, y_dir, semi_angle).ok()?;
    Some((cone, max_deviation))
}

fn face_sense_for_spline(
    spline: &BSplineSurface,
    old_sense: bool,
    new_surface: &Surface,
) -> Option<bool> {
    let ((u0, u1), (v0, v1)) = spline.domain();
    if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite()) {
        return None;
    }
    for iu in 1..=3 {
        let u = u0 + (u1 - u0) * iu as f64 / 4.0;
        for iv in 1..=3 {
            let v = v0 + (v1 - v0) * iv as f64 / 4.0;
            let (Ok(du), Ok(dv)) = (spline.u_derivative(u, v), spline.v_derivative(u, v)) else {
                continue;
            };
            let normal = du.cross(&dv);
            let length = normal.norm();
            if !(length.is_finite() && length > 1.0e-12) {
                continue;
            }
            let old_normal = normal / length;
            let Ok(point) = spline.point(u, v) else {
                continue;
            };
            let Some((new_u, new_v)) = project_point_to_surface(new_surface, point) else {
                continue;
            };
            let Ok((new_du, new_dv)) = new_surface.derivatives(new_u, new_v) else {
                continue;
            };
            let new_normal = new_du.cross(&new_dv);
            let new_length = new_normal.norm();
            if !(new_length.is_finite() && new_length > 1.0e-12) {
                continue;
            }
            let dot = old_normal.dot(&(new_normal / new_length));
            if dot.abs() > 0.5 {
                return Some(if old_sense { dot > 0.0 } else { dot < 0.0 });
            }
        }
    }
    None
}

fn recognize_spline_curve(
    spline: &BSplineCurve,
    range: (f64, f64),
    tolerance: f64,
    angular: f64,
) -> Option<(Curve3, (f64, f64), f64)> {
    let (t0, t1) = range;
    if !(t0.is_finite() && t1.is_finite() && t1 > t0) {
        return None;
    }
    const SAMPLES: usize = 33;
    let mut points = Vec::with_capacity(SAMPLES);
    for step in 0..SAMPLES {
        let fraction = step as f64 / (SAMPLES - 1) as f64;
        let t = t0 + (t1 - t0) * fraction;
        let point = spline.point(t).ok()?;
        if ![point.x, point.y, point.z]
            .iter()
            .all(|value| value.is_finite())
        {
            return None;
        }
        points.push(point);
    }
    if let Some(result) = recognize_line(&points, tolerance) {
        return Some(result);
    }
    recognize_circle(&points, tolerance, angular)
}

fn recognize_line(points: &[Point3<f64>], tolerance: f64) -> Option<(Curve3, (f64, f64), f64)> {
    let p_start = *points.first()?;
    let p_end = *points.last()?;
    let delta = p_end - p_start;
    let length = delta.norm();
    if !(length.is_finite() && length > tolerance) {
        return None;
    }
    let direction = delta / length;
    let mut max_deviation = 0.0f64;
    let mut previous_along = 0.0f64;
    for (index, point) in points.iter().enumerate() {
        let vector = point - p_start;
        let along = vector.dot(&direction);
        let deviation = (vector - direction * along).norm();
        if !deviation.is_finite() || deviation > tolerance {
            return None;
        }
        if along < -tolerance || along > length + tolerance {
            return None;
        }
        if index > 0 && along < previous_along - tolerance {
            return None;
        }
        previous_along = along;
        max_deviation = max_deviation.max(deviation);
    }
    let line = Line3::try_new(p_start, direction).ok()?;
    Some((Curve3::Line(line), (0.0, length), max_deviation))
}

fn recognize_circle(
    points: &[Point3<f64>],
    tolerance: f64,
    angular: f64,
) -> Option<(Curve3, (f64, f64), f64)> {
    if points.len() < 5 {
        return None;
    }
    let p0 = points[0];
    let mut farthest = (0.0f64, 0usize);
    for (index, point) in points.iter().enumerate() {
        let distance = (point - p0).norm_squared();
        if distance > farthest.0 {
            farthest = (distance, index);
        }
    }
    let p1 = points[farthest.1];
    let base = (p1 - p0).norm();
    if !(base.is_finite() && base > tolerance) {
        return None;
    }
    let e1 = (p1 - p0) / base;
    let mut off_line = (0.0f64, 0usize);
    for (index, point) in points.iter().enumerate() {
        let vector = point - p0;
        let offset = vector - e1 * e1.dot(&vector);
        let distance = offset.norm();
        if distance > off_line.0 {
            off_line = (distance, index);
        }
    }
    if !(off_line.0.is_finite() && off_line.0 > tolerance) {
        return None;
    }
    let p2 = points[off_line.1];
    let cross = (p1 - p0).cross(&(p2 - p0));
    let length = cross.norm();
    if !(length.is_finite() && length > 1.0e-30) {
        return None;
    }
    let normal = cross / length;
    let e2 = normal.cross(&e1);
    let mut max_plane_deviation = 0.0f64;
    let mut scale = 0.0f64;
    for point in points {
        let vector = point - p0;
        let off_plane = normal.dot(&vector).abs();
        if !off_plane.is_finite() || off_plane > tolerance {
            return None;
        }
        max_plane_deviation = max_plane_deviation.max(off_plane);
        let x = vector.dot(&e1);
        let y = vector.dot(&e2);
        scale = scale.max(x.abs()).max(y.abs());
    }
    if !(scale.is_finite() && scale > tolerance) {
        return None;
    }
    let mut matrix = Matrix3::zeros();
    let mut rhs = Vector3::zeros();
    for point in points {
        let vector = point - p0;
        let x = vector.dot(&e1) / scale;
        let y = vector.dot(&e2) / scale;
        let value = x * x + y * y;
        let row = Vector3::new(2.0 * x, 2.0 * y, 1.0);
        matrix += row * row.transpose();
        rhs += row * value;
    }
    let determinant = matrix.determinant();
    if !determinant.is_finite() || determinant.abs() < 1.0e-18 {
        return None;
    }
    let solution = matrix.lu().solve(&rhs)?;
    if !solution.iter().all(|value| value.is_finite()) {
        return None;
    }
    let center = p0 + e1 * (solution.x * scale) + e2 * (solution.y * scale);
    let mut sum_radius = 0.0f64;
    let mut radii = Vec::with_capacity(points.len());
    for point in points {
        let radius = (point - center).norm();
        if !radius.is_finite() {
            return None;
        }
        radii.push(radius);
        sum_radius += radius;
    }
    let radius = sum_radius / radii.len() as f64;
    if !(radius.is_finite() && radius > tolerance) {
        return None;
    }
    let mut max_radial_deviation = 0.0f64;
    for value in &radii {
        let deviation = (value - radius).abs();
        if !deviation.is_finite() || deviation > tolerance {
            return None;
        }
        max_radial_deviation = max_radial_deviation.max(deviation);
    }
    let radial_start = points[0] - center;
    let start_length = radial_start.norm();
    if !(start_length.is_finite() && start_length > 1.0e-12) {
        return None;
    }
    let x_dir = radial_start / start_length;
    let y_provisional = normal.cross(&x_dir);
    let mut raw_angles = Vec::with_capacity(points.len());
    for point in points {
        let vector = point - center;
        raw_angles.push(ocad_math::deterministic::atan2(
            vector.dot(&y_provisional),
            vector.dot(&x_dir),
        ));
    }
    let mut unwrapped = Vec::with_capacity(raw_angles.len());
    let mut previous = raw_angles[0];
    unwrapped.push(previous);
    for &angle in raw_angles.iter().skip(1) {
        previous = unwrap_u(previous, angle, std::f64::consts::TAU);
        unwrapped.push(previous);
    }
    let sweep = unwrapped.last().copied()? - unwrapped[0];
    if !sweep.is_finite() || sweep.abs() <= 1.0e-12 {
        return None;
    }
    let tau = std::f64::consts::TAU;
    if sweep.abs() > tau + angular {
        return None;
    }
    let direction = sweep.signum();
    for pair in unwrapped.windows(2) {
        let delta = pair[1] - pair[0];
        if delta * direction < -angular {
            return None;
        }
    }
    let (y_dir, sweep_positive) = if sweep > 0.0 {
        (y_provisional, sweep)
    } else {
        (-y_provisional, -sweep)
    };
    if sweep_positive > tau + angular {
        return None;
    }
    let circle = Circle3::try_new(center, x_dir, y_dir, radius).ok()?;
    let start_gap = (circle.point(0.0) - points[0]).norm();
    let end_gap = (circle.point(sweep_positive) - *points.last()?).norm();
    if !start_gap.is_finite()
        || !end_gap.is_finite()
        || start_gap > tolerance
        || end_gap > tolerance
    {
        return None;
    }
    let max_deviation = max_plane_deviation
        .max(max_radial_deviation)
        .max(start_gap)
        .max(end_gap);
    Some((Curve3::Circle(circle), (0.0, sweep_positive), max_deviation))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::{Point2, Vector2, Vector4};
    use ocad_geom::convert_curve::{circle_arc_to_bspline, circle_to_bspline, line_to_bspline};
    use ocad_geom::convert_surface::{
        cone_to_bspline, cylinder_to_bspline, plane_to_bspline, sphere_to_bspline,
    };
    use ocad_geom::{Circle2, Curve2, Line2};
    use ocad_math::Tolerances;
    use ocad_topo::{EdgeUse, FaceUse, Loop, Sense};

    fn plane_z0() -> Plane {
        Plane::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap()
    }

    #[test]
    fn recognizes_converted_analytic_bspline_surfaces() {
        let plane = plane_z0();
        let surface = plane_to_bspline(&plane, 0.0, 2.0, 0.0, 2.0).unwrap();
        let (recognized, deviation) =
            recognize_spline_surface(&surface, Tolerances::spike().linear, 1.0e-9).unwrap();
        let Surface::Plane(found) = recognized else {
            panic!("expected plane, got {recognized:?}");
        };
        assert!((found.normal().dot(&Vector3::new(0.0, 0.0, 1.0)).abs() - 1.0).abs() < 1.0e-9);
        assert!(deviation < 1.0e-9);

        let cylinder = Cylinder::try_new(
            Point3::origin(),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
        )
        .unwrap();
        let surface = cylinder_to_bspline(&cylinder, 0.0, 5.0).unwrap();
        let (recognized, deviation) = recognize_spline_surface(&surface, 1.0e-9, 1.0e-9).unwrap();
        let Surface::Cylinder(found) = recognized else {
            panic!("expected cylinder, got {recognized:?}");
        };
        assert!((found.radius() - 2.0).abs() < 1.0e-9);
        assert!(found.axis().dot(&Vector3::new(0.0, 0.0, 1.0)).abs() > 1.0 - 1.0e-9);
        assert!(found.origin().coords.cross(&found.axis()).norm() < 1.0e-9);
        assert!(deviation <= 1.0e-9);

        let sphere = Sphere::try_new(
            Point3::new(1.0, 2.0, 3.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            4.0,
        )
        .unwrap();
        let surface = sphere_to_bspline(&sphere).unwrap();
        let (recognized, deviation) = recognize_spline_surface(&surface, 1.0e-9, 1.0e-9).unwrap();
        let Surface::Sphere(found) = recognized else {
            panic!("expected sphere, got {recognized:?}");
        };
        assert!((found.center() - sphere.center()).norm() < 1.0e-9);
        assert!((found.radius() - 4.0).abs() < 1.0e-9);
        assert!(deviation <= 1.0e-9);

        let cone = Cone::try_new(
            Point3::origin(),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            std::f64::consts::FRAC_PI_6,
        )
        .unwrap();
        let surface = cone_to_bspline(&cone, 1.0, 3.0).unwrap();
        let (recognized, deviation) = recognize_spline_surface(&surface, 1.0e-9, 1.0e-9).unwrap();
        let Surface::Cone(found) = recognized else {
            panic!("expected cone, got {recognized:?}");
        };
        assert!((found.apex() - cone.apex()).norm() < 1.0e-9);
        assert!(found.axis().dot(&cone.axis()).abs() > 1.0 - 1.0e-8);
        assert!((found.semi_angle().abs() - cone.semi_angle()).abs() < 1.0e-9);
        assert!(deviation <= 1.0e-9);
    }

    #[test]
    fn unrecognizable_bspline_surfaces_and_curves_stay_spline() {
        let controls = vec![
            Vector4::new(0.0, 0.0, 0.0, 1.0),
            Vector4::new(1.0, 0.0, 0.5, 1.0),
            Vector4::new(0.0, 1.0, 0.7, 1.0),
            Vector4::new(1.0, 1.0, 0.0, 1.0),
        ];
        let saddle = BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        assert!(recognize_spline_surface(&saddle, 1.0e-9, 1.0e-9).is_none());

        let wavy = BSplineCurve::try_new(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            vec![
                Vector4::new(0.0, 0.0, 0.0, 1.0),
                Vector4::new(0.2, 0.5, 0.0, 1.0),
                Vector4::new(0.5, -0.4, 0.0, 1.0),
                Vector4::new(1.0, 0.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        assert!(recognize_spline_curve(&wavy, (0.0, 1.0), 1.0e-9, 1.0e-9).is_none());
    }

    #[test]
    fn recognizes_line_and_circle_bspline_curves() {
        let line = Line3::try_new(Point3::origin(), Vector3::new(1.0, 0.0, 0.0)).unwrap();
        let spline = line_to_bspline(&line, 0.0, 5.0).unwrap();
        let (curve, range, deviation) =
            recognize_spline_curve(&spline, (0.0, 5.0), Tolerances::spike().linear, 1.0e-9)
                .unwrap();
        let Curve3::Line(found) = curve else {
            panic!("expected line, got {curve:?}");
        };
        assert!((found.origin() - Point3::origin()).norm() < 1.0e-9);
        assert!(found.derivative().dot(&Vector3::new(1.0, 0.0, 0.0)) > 1.0 - 1.0e-9);
        assert!((range.0 - 0.0).abs() < 1.0e-12 && (range.1 - 5.0).abs() < 1.0e-9);
        assert!(deviation < 1.0e-9);

        let circle = Circle3::try_new(
            Point3::new(1.0, 2.0, 3.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
        )
        .unwrap();
        let arc = circle_arc_to_bspline(&circle, 0.5, 2.0).unwrap();
        let domain = arc.domain();
        let (curve, range, deviation) =
            recognize_spline_curve(&arc, domain, 1.0e-9, 1.0e-9).unwrap();
        let Curve3::Circle(found) = curve else {
            panic!("expected circle, got {curve:?}");
        };
        assert!((found.center() - circle.center()).norm() < 1.0e-9);
        assert!((found.radius() - 2.0).abs() < 1.0e-9);
        assert!((range.1 - range.0 - 1.5).abs() < 1.0e-9, "range {range:?}");
        assert!(deviation <= 1.0e-9);

        let full = circle_to_bspline(&circle).unwrap();
        let domain = full.domain();
        let (curve, range, _) = recognize_spline_curve(&full, domain, 1.0e-9, 1.0e-9).unwrap();
        let Curve3::Circle(found) = curve else {
            panic!("expected circle, got {curve:?}");
        };
        assert!((found.radius() - 2.0).abs() < 1.0e-9);
        assert!((range.1 - range.0 - std::f64::consts::TAU).abs() < 1.0e-9);
    }

    fn spline_square_sheet() -> Body {
        let t = Tolerances::spike();
        let plane = plane_z0();
        let surface = plane_to_bspline(&plane, 0.0, 2.0, 0.0, 2.0).unwrap();
        let mut body = Body::new();
        let corners = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(2.0, 2.0, 0.0),
            Point3::new(0.0, 2.0, 0.0),
        ];
        let vertices: Vec<VertexId> = corners
            .iter()
            .map(|&point| body.add_vertex(point))
            .collect();
        let mut edges = Vec::new();
        for index in 0..4 {
            let next = (index + 1) % 4;
            let delta = corners[next] - corners[index];
            let length = delta.norm();
            let line = Line3::try_new(corners[index], delta / length).unwrap();
            let curve = line_to_bspline(&line, 0.0, length).unwrap();
            let edge = body
                .add_edge(
                    vertices[index],
                    vertices[next],
                    Curve3::Spline(curve),
                    (0.0, length),
                    t.linear,
                )
                .unwrap();
            edges.push(edge);
        }
        let face = body.add_face(
            vec![Loop {
                uses: edges
                    .iter()
                    .map(|&edge| EdgeUse {
                        edge,
                        sense: Sense::Forward,
                    })
                    .collect(),
            }],
            Surface::Spline(surface),
            true,
            t.linear,
        );
        let pcurves = [
            (
                edges[0],
                Curve2::Line(Line2::try_new(Point2::origin(), Vector2::new(1.0, 0.0)).unwrap()),
                (0.0, 2.0),
            ),
            (
                edges[1],
                Curve2::Line(
                    Line2::try_new(Point2::new(2.0, 0.0), Vector2::new(0.0, 1.0)).unwrap(),
                ),
                (0.0, 2.0),
            ),
            (
                edges[2],
                Curve2::Line(
                    Line2::try_new(Point2::new(2.0, 2.0), Vector2::new(-1.0, 0.0)).unwrap(),
                ),
                (0.0, 2.0),
            ),
            (
                edges[3],
                Curve2::Line(
                    Line2::try_new(Point2::new(0.0, 2.0), Vector2::new(0.0, -1.0)).unwrap(),
                ),
                (0.0, 2.0),
            ),
        ];
        for (edge, curve, range) in pcurves {
            body.add_face_pcurve(
                face,
                Pcurve {
                    edge,
                    curve,
                    range,
                    sense: None,
                },
            )
            .unwrap();
        }
        body.add_shell(
            vec![FaceUse {
                face,
                sense: Sense::Forward,
            }],
            t.linear,
        );
        body
    }

    #[test]
    fn unify_converts_spline_square_sheet_to_plane_and_lines() {
        let body = spline_square_sheet();
        let options = HealingOptions::new(Tolerances::spike());
        let repair = crate::unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert_eq!(repair.body.topo().len_edges(), 4);
        let face = FaceId(0);
        let geometry = repair.body.face(face).unwrap();
        assert!(matches!(geometry.surface, Surface::Plane(_)));
        assert_eq!(geometry.pcurves.len(), 4);
        for edge_index in 0..4 {
            let edge = EdgeId(edge_index);
            let edge_geometry = repair.body.edge(edge).unwrap();
            assert!(matches!(edge_geometry.curve, Curve3::Line(_)));
            assert!((edge_geometry.range.1 - 2.0).abs() < 1.0e-9);
        }
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            crate::HealAction::AnalyticRecognized {
                surfaces: 1,
                curves: 4,
            }
        )));
        let area = ocad_topoalgo::face_area(
            &repair.body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        assert!((area - 4.0).abs() < 1.0e-9, "area {area}");
    }

    #[test]
    fn unify_converts_spline_disk_to_plane_and_circle() {
        let t = Tolerances::spike();
        let plane = plane_z0();
        let surface = plane_to_bspline(&plane, -1.5, 1.5, -1.5, 1.5).unwrap();
        let circle = Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let spline = circle_to_bspline(&circle).unwrap();
        let mut body = Body::new();
        let vertex = body.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let edge = body
            .add_edge(
                vertex,
                vertex,
                Curve3::Spline(spline),
                (0.0, std::f64::consts::TAU),
                t.linear,
            )
            .unwrap();
        let face = body.add_face(
            vec![Loop {
                uses: vec![EdgeUse {
                    edge,
                    sense: Sense::Forward,
                }],
            }],
            Surface::Spline(surface),
            true,
            t.linear,
        );
        body.add_face_pcurve(
            face,
            Pcurve {
                edge,
                curve: Curve2::Circle(
                    Circle2::try_new(
                        Point2::origin(),
                        Vector2::new(1.0, 0.0),
                        Some(Vector2::new(0.0, 1.0)),
                        1.0,
                    )
                    .unwrap(),
                ),
                range: (0.0, std::f64::consts::TAU),
                sense: None,
            },
        )
        .unwrap();
        body.add_shell(
            vec![FaceUse {
                face,
                sense: Sense::Forward,
            }],
            t.linear,
        );
        let options = HealingOptions::new(t);
        let repair = crate::unify_same_domain(&body, &options).unwrap();
        assert_eq!(repair.body.topo().len_faces(), 1);
        assert_eq!(repair.body.topo().len_edges(), 1);
        let geometry = repair.body.face(face).unwrap();
        assert!(matches!(geometry.surface, Surface::Plane(_)));
        assert_eq!(geometry.pcurves.len(), 1);
        assert!(matches!(geometry.pcurves[0].curve, Curve2::Circle(_)));
        let edge_geometry = repair.body.edge(EdgeId(0)).unwrap();
        assert!(matches!(edge_geometry.curve, Curve3::Circle(_)));
        let span = edge_geometry.range.1 - edge_geometry.range.0;
        assert!((span - std::f64::consts::TAU).abs() < 1.0e-9);
        assert!(repair.report.actions.iter().any(|action| matches!(
            action,
            crate::HealAction::AnalyticRecognized {
                surfaces: 1,
                curves: 1,
            }
        )));
        let area = ocad_topoalgo::face_area(
            &repair.body,
            &FaceUse {
                face,
                sense: Sense::Forward,
            },
            &Tolerances::spike(),
        )
        .unwrap();
        assert!((area - std::f64::consts::PI).abs() < 1.0e-9, "area {area}");
    }
}
