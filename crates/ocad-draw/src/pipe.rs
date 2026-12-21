//! The `pipe result spine profile [mode [approx]]` command: sweeps a planar
//! profile face along a single-edge planar spine with the rotation-minimizing
//! corrected Frenet frame.
//!
//! For a planar spine the corrected frame reduces to the constant binormal of
//! the spine plane; on a straight edge it falls back to the reference's
//! default perpendicular axes. The profile keeps its world placement at the
//! spine start and every section is `Q(t) p + C(t)`, where `Q(t)` is the
//! relative frame rotation from the start frame to `t` and `C(t)` is the
//! spine point.

use nalgebra::{Matrix3, Point3, Vector3, Vector4};

use ocad_brep::{Body, Curve3, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{BSplineSurface, Circle3, Cone, Cylinder, Plane};
use ocad_math::Rigid3;
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, VertexId};

use crate::bodies::t;
use crate::session::Session;

fn default_axes_x(direction: Vector3<f64>) -> Option<Vector3<f64>> {
    let a = direction.x;
    let b = direction.y;
    let c = direction.z;
    let (aa, ba, ca) = (a.abs(), b.abs(), c.abs());
    let candidate = if ba <= aa && ba <= ca {
        if aa > ca {
            Vector3::new(-c, 0.0, a)
        } else {
            Vector3::new(c, 0.0, -a)
        }
    } else if aa <= ba && aa <= ca {
        if ba > ca {
            Vector3::new(0.0, -c, b)
        } else {
            Vector3::new(0.0, c, -b)
        }
    } else if aa > ba {
        Vector3::new(-b, a, 0.0)
    } else {
        Vector3::new(b, -a, 0.0)
    };
    candidate.try_normalize(1.0e-12)
}

struct Frame {
    rigid: Rigid3,
}

struct SpineFrames {
    stations: Vec<Frame>,
    params: Vec<f64>,
    binormal: Vector3<f64>,
}

struct SpineEdge {
    curve: Curve3,
    t_start: f64,
    t_end: f64,
}

fn find_spine(shape: &Body) -> Result<SpineEdge, String> {
    let topo = shape.topo();
    let mut edges = Vec::new();
    for index in 0..topo.len_edges() as u32 {
        let edge = EdgeId(index);
        if shape.edge(edge).is_ok_and(|geometry| !geometry.degenerated) {
            edges.push(edge);
        }
    }
    if edges.len() != 1 {
        return Err("pipe: the spine must be a single-edge wire".to_string());
    }
    let edge = edges[0];
    let geometry = shape.edge(edge).map_err(|error| error.to_string())?;
    let start = topo
        .edge_start(edge)
        .ok_or_else(|| "pipe: spine edge has no start".to_string())?;
    let end = topo
        .edge_end(edge)
        .ok_or_else(|| "pipe: spine edge has no end".to_string())?;
    let start_point = shape.point(start).map_err(|error| error.to_string())?;
    let end_point = shape.point(end).map_err(|error| error.to_string())?;
    let (range0, range1) = geometry.range;
    let p0 = geometry
        .curve
        .point(range0)
        .map_err(|error| error.to_string())?;
    let p1 = geometry
        .curve
        .point(range1)
        .map_err(|error| error.to_string())?;
    let _ = (end_point, p1);
    let d0 = (p0 - start_point).norm();
    let d1 = (p1 - start_point).norm();
    let (t_start, t_end) = if d0 <= d1 {
        (range0, range1)
    } else {
        (range1, range0)
    };
    if start == end {
        return Err("pipe: the spine must be open".to_string());
    }
    Ok(SpineEdge {
        curve: geometry.curve.clone(),
        t_start,
        t_end,
    })
}

fn build_frames(spine: &SpineEdge) -> Result<SpineFrames, String> {
    let curve = &spine.curve;
    let t0 = spine.t_start;
    let tangent0 = curve
        .derivative(t0)
        .map_err(|error| error.to_string())?
        .try_normalize(1.0e-12)
        .ok_or_else(|| "pipe: degenerate spine tangent".to_string())?;
    let second = curve
        .second_derivative(t0)
        .map_err(|error| error.to_string())?;
    let curvature_cross = tangent0.cross(&second);
    let binormal = if curvature_cross.norm() > 1.0e-9 * second.norm().max(1.0) {
        curvature_cross
            .try_normalize(1.0e-12)
            .ok_or_else(|| "pipe: degenerate spine normal".to_string())?
    } else {
        let x_dir =
            default_axes_x(tangent0).ok_or_else(|| "pipe: degenerate line axes".to_string())?;
        tangent0
            .cross(&x_dir)
            .try_normalize(1.0e-12)
            .ok_or_else(|| "pipe: degenerate line frame".to_string())?
    };
    let normal0 = binormal
        .cross(&tangent0)
        .try_normalize(1.0e-12)
        .ok_or_else(|| "pipe: degenerate spine normal".to_string())?;
    let m0 = Matrix3::from_columns(&[normal0, binormal, tangent0]);
    let station_count = match curve {
        Curve3::Line(_) => 2usize,
        _ => 49usize,
    };
    let mut frames = Vec::with_capacity(station_count);
    let mut params = Vec::with_capacity(station_count);
    for index in 0..station_count {
        let v = index as f64 / (station_count - 1) as f64;
        let parameter = spine.t_start + (spine.t_end - spine.t_start) * v;
        let point = curve.point(parameter).map_err(|error| error.to_string())?;
        let tangent = curve
            .derivative(parameter)
            .map_err(|error| error.to_string())?
            .try_normalize(1.0e-12)
            .ok_or_else(|| "pipe: degenerate spine tangent".to_string())?;
        if tangent.dot(&binormal).abs() > 1.0e-4 {
            return Err("pipe: only planar spines are supported".to_string());
        }
        let normal = binormal
            .cross(&tangent)
            .try_normalize(1.0e-12)
            .ok_or_else(|| "pipe: degenerate spine normal".to_string())?;
        let mt = Matrix3::from_columns(&[normal, binormal, tangent]);
        let rotation = mt * m0.transpose();
        frames.push(Frame {
            rigid: Rigid3::new(rotation, point.coords),
        });
        params.push(v);
    }
    Ok(SpineFrames {
        stations: frames,
        params,
        binormal,
    })
}

fn interpolate_grid_surface(
    grid: &[Vec<Vector4<f64>>],
    params_v: &[f64],
    params_u: &[f64],
) -> Result<Surface, String> {
    // Rows are profile samples (V parameter); each row interpolates along
    // the spine (U parameter). The resulting controls are transposed into
    // the surface's V-major layout.
    let mut curvature_rows: Vec<Vec<Vector4<f64>>> = Vec::with_capacity(grid.len());
    let mut knots_v: Option<Vec<f64>> = None;
    let mut degree_v = 0usize;
    let mut control_count_v = 0usize;
    for row in grid {
        let curve = ocad_geom::interpolate::interpolate_curve_with_params(row, params_v)
            .map_err(|_| "pipe: profile interpolation failed".to_string())?;
        if let Some(existing) = &knots_v {
            if existing.as_slice() != curve.knots() || degree_v != curve.degree() {
                return Err("pipe: profile interpolation knots disagree".to_string());
            }
        } else {
            knots_v = Some(curve.knots().to_vec());
            degree_v = curve.degree();
            control_count_v = curve.controls().len();
        }
        let controls: Vec<Vector4<f64>> = curve.controls().to_vec();
        curvature_rows.push(controls);
    }
    let n_rows = curvature_rows.len();
    if n_rows < 2 {
        return Err("pipe: profile has too few samples".to_string());
    }
    let mut net: Vec<Vec<Vector4<f64>>> = vec![Vec::new(); n_rows];
    let mut knots_u: Option<Vec<f64>> = None;
    let mut degree_u = 0usize;
    let mut control_count_u = 0usize;
    for k in 0..control_count_v {
        let column: Vec<Vector4<f64>> = curvature_rows.iter().map(|row| row[k]).collect();
        let curve = ocad_geom::interpolate::interpolate_curve_with_params(&column, params_u)
            .map_err(|_| "pipe: profile-direction interpolation failed".to_string())?;
        if let Some(existing) = &knots_u {
            if existing.as_slice() != curve.knots() || degree_u != curve.degree() {
                return Err("pipe: profile-direction interpolation knots disagree".to_string());
            }
        } else {
            knots_u = Some(curve.knots().to_vec());
            degree_u = curve.degree();
            control_count_u = curve.controls().len();
        }
        for (i, control) in curve.controls().iter().enumerate() {
            if i >= n_rows {
                return Err("pipe: profile control count overflow".to_string());
            }
            net[i].push(*control);
        }
    }
    if net.iter().any(|row| row.len() != control_count_v) {
        return Err("pipe: surface control net is ragged".to_string());
    }
    let _ = control_count_u;
    let mut controls = Vec::with_capacity(n_rows * control_count_v);
    for row in &net {
        controls.extend(row.iter().copied());
    }
    let surface = BSplineSurface::try_new(
        degree_v,
        degree_u,
        knots_v.ok_or_else(|| "pipe: missing surface V knots".to_string())?,
        knots_u.ok_or_else(|| "pipe: missing surface U knots".to_string())?,
        controls,
    )
    .map_err(|_| "pipe: invalid swept surface".to_string())?;
    Ok(Surface::Spline(surface))
}

fn sample_profile_edge(
    edge: &ProfileEdge,
    u: f64,
    stations: &SpineFrames,
    grid_row: &mut Vec<Vector4<f64>>,
) -> Result<(), String> {
    let parameter = edge.loop_t_start + (edge.loop_t_end - edge.loop_t_start) * u;
    let point = edge
        .curve
        .point(parameter)
        .map_err(|error| error.to_string())?;
    for frame in &stations.stations {
        let swept = frame.rigid.apply_point(point);
        grid_row.push(Vector4::new(swept.x, swept.y, swept.z, 1.0));
    }
    Ok(())
}

struct AnalyticPipe {
    surfaces: Vec<Surface>,
    seams: std::collections::BTreeMap<VertexId, (Curve3, (f64, f64))>,
}

fn analytic_circular_pipe(
    spine: &SpineEdge,
    profile: &ProfileData,
    frames: &SpineFrames,
) -> Option<AnalyticPipe> {
    let Curve3::Circle(circle) = &spine.curve else {
        return None;
    };
    if !matches!(profile.surface, Surface::Plane(_)) {
        return None;
    }
    if profile
        .edges
        .iter()
        .any(|edge| !matches!(edge.curve, Curve3::Line(_)))
    {
        return None;
    }
    let axis = frames.binormal;
    let center = circle.center();
    let radius = circle.radius();
    let start_point = spine.curve.point(spine.t_start).ok()?;
    let offset = start_point.coords - center.coords;
    let scale = 1.0
        + radius
        + profile
            .vertex_points
            .values()
            .map(|point| point.coords.norm())
            .fold(0.0_f64, f64::max);
    let tol = 1.0e-8 * scale;
    if offset.dot(&axis).abs() > tol {
        return None;
    }
    let mut u_dir = Vector3::zeros();
    for point in profile.vertex_points.values() {
        let q = point.coords + offset;
        let radial = q - axis * q.dot(&axis);
        if radial.norm() <= tol {
            continue;
        }
        u_dir = radial.try_normalize(1.0e-12)?;
        break;
    }
    if u_dir.norm() <= 0.5 {
        return None;
    }
    let v_dir = axis.cross(&u_dir).try_normalize(1.0e-12)?;
    for point in profile.vertex_points.values() {
        let q = point.coords + offset;
        let vertical = q.dot(&axis);
        let radial = q - axis * vertical;
        let off_axis = radial - u_dir * radial.dot(&u_dir);
        if off_axis.norm() > tol {
            return None;
        }
    }
    let mut surfaces = Vec::with_capacity(profile.edges.len());
    for edge in &profile.edges {
        let Curve3::Line(line) = &edge.curve else {
            return None;
        };
        let p0 = line.point(edge.range.0);
        let p1 = line.point(edge.range.1);
        let q0 = p0.coords + offset;
        let q1 = p1.coords + offset;
        let z0 = q0.dot(&axis);
        let z1 = q1.dot(&axis);
        let r0 = q0 - axis * z0;
        let r1 = q1 - axis * z1;
        if (r0 - u_dir * r0.dot(&u_dir)).norm() > tol || (r1 - u_dir * r1.dot(&u_dir)).norm() > tol
        {
            return None;
        }
        let rho0 = r0.dot(&u_dir);
        let rho1 = r1.dot(&u_dir);
        surfaces.push(classify_sweep_surface(
            center, axis, u_dir, v_dir, rho0, z0, rho1, z1, tol,
        )?);
    }
    let reference = profile.vertex_points.values().find_map(|point| {
        let q = point.coords + offset;
        let radial = q - axis * q.dot(&axis);
        (radial.norm() > tol).then_some(*point)
    })?;
    let q_ref = reference.coords + offset;
    let z_ref = q_ref.dot(&axis);
    let center_ref = center + axis * z_ref;
    let relative0 = frames.stations.first()?.rigid.apply_point(reference) - center_ref;
    let mut previous_angle =
        ocad_math::deterministic::atan2(relative0.dot(&v_dir), relative0.dot(&u_dir));
    let mut total_angle = 0.0;
    for frame in frames.stations.iter().skip(1) {
        let station_point = frame.rigid.apply_point(reference);
        let relative = station_point - center_ref;
        let angle = ocad_math::deterministic::atan2(relative.dot(&v_dir), relative.dot(&u_dir));
        let mut delta = angle - previous_angle;
        let tau = std::f64::consts::TAU;
        while delta > std::f64::consts::PI {
            delta -= tau;
        }
        while delta < -std::f64::consts::PI {
            delta += tau;
        }
        total_angle += delta;
        previous_angle = angle;
    }
    if total_angle.abs() <= 1.0e-9 {
        return None;
    }
    let seam_v = if total_angle >= 0.0 { v_dir } else { -v_dir };
    let span = total_angle.abs();
    let mut seams = std::collections::BTreeMap::new();
    for (&vertex, point) in &profile.vertex_points {
        let q = point.coords + offset;
        let vertical = q.dot(&axis);
        let radial = q - axis * vertical;
        let rho = radial.dot(&u_dir);
        let radius_i = rho.abs();
        if radius_i <= tol {
            return None;
        }
        let seam_center = center + axis * vertical;
        let relative = frames.stations.first()?.rigid.apply_point(*point) - seam_center;
        let start_angle =
            ocad_math::deterministic::atan2(relative.dot(&seam_v), relative.dot(&u_dir));
        let circle = Circle3::try_new(seam_center, u_dir, seam_v, radius_i).ok()?;
        let curve = Curve3::Circle(circle);
        let end_point = frames.stations.last()?.rigid.apply_point(*point);
        let expected = curve.point(start_angle + span).ok()?;
        if (expected - end_point).norm() > 100.0 * tol {
            return None;
        }
        seams.insert(vertex, (curve, (start_angle, start_angle + span)));
    }
    Some(AnalyticPipe { surfaces, seams })
}

#[allow(clippy::too_many_arguments)]
fn classify_sweep_surface(
    center: Point3<f64>,
    axis: Vector3<f64>,
    u_dir: Vector3<f64>,
    v_dir: Vector3<f64>,
    rho0: f64,
    z0: f64,
    rho1: f64,
    z1: f64,
    tol: f64,
) -> Option<Surface> {
    let d_rho = rho1 - rho0;
    let d_z = z1 - z0;
    if d_rho.abs() <= tol && d_z.abs() <= tol {
        return None;
    }
    if d_z.abs() <= tol {
        let plane = Plane::try_new(center + axis * z0, u_dir, v_dir).ok()?;
        return Some(Surface::Plane(plane));
    }
    if d_rho.abs() <= tol {
        let radius = rho0.abs();
        if radius <= tol {
            return None;
        }
        let cylinder = Cylinder::try_new(center, axis, u_dir, v_dir, radius).ok()?;
        return Some(Surface::Cylinder(cylinder));
    }
    let slope = d_rho / d_z;
    let apex_z = z0 - rho0 / slope;
    let apex = center + axis * apex_z;
    let axis_dir = if slope > 0.0 { axis } else { -axis };
    let cone_y = axis_dir.cross(&u_dir);
    let semi_angle = ocad_math::deterministic::atan(slope.abs());
    let cone = Cone::try_new(apex, axis_dir, u_dir, cone_y, semi_angle).ok()?;
    Some(Surface::Cone(cone))
}

fn seam_curve(point: Point3<f64>, stations: &SpineFrames) -> Result<(Curve3, (f64, f64)), String> {
    let points: Vec<Vector4<f64>> = stations
        .stations
        .iter()
        .map(|frame| {
            let p = frame.rigid.apply_point(point);
            Vector4::new(p.x, p.y, p.z, 1.0)
        })
        .collect();
    let curve = ocad_geom::interpolate::interpolate_curve_with_params(&points, &stations.params)
        .map_err(|_| "pipe: seam interpolation failed".to_string())?;
    let domain = curve.domain();
    Ok((Curve3::Spline(curve), domain))
}

struct ProfileEdge {
    curve: Curve3,
    range: (f64, f64),
    topo_start: VertexId,
    topo_end: VertexId,
    use_sense: Sense,
    loop_start: VertexId,
    loop_end: VertexId,
    loop_t_start: f64,
    loop_t_end: f64,
}

struct ProfileData {
    face: FaceId,
    surface: Surface,
    sense: bool,
    outward_normal: Vector3<f64>,
    loop_uses: Vec<(EdgeId, Sense)>,
    edges: Vec<ProfileEdge>,
    edge_index: std::collections::BTreeMap<EdgeId, usize>,
    vertex_points: std::collections::BTreeMap<VertexId, Point3<f64>>,
}

fn read_profile(profile: &Body) -> Result<ProfileData, String> {
    let topo = profile.topo();
    if topo.len_faces() != 1 {
        return Err("pipe: the profile must carry one face".to_string());
    }
    let face = FaceId(0);
    let geometry = profile.face(face).map_err(|error| error.to_string())?;
    let Surface::Plane(plane) = &geometry.surface else {
        return Err("pipe: the profile face must be planar".to_string());
    };
    let raw_normal = plane
        .normal()
        .try_normalize(1.0e-12)
        .ok_or_else(|| "pipe: degenerate profile plane".to_string())?;
    let outward_normal = profile
        .face_outward_normal(face, raw_normal)
        .try_normalize(1.0e-12)
        .ok_or_else(|| "pipe: degenerate profile normal".to_string())?;
    let loops = topo
        .face_loops(face)
        .ok_or_else(|| "pipe: profile face has no loop".to_string())?;
    if loops.len() != 1 {
        return Err("pipe: profiles with inner loops are not supported".to_string());
    }
    let outer = &loops[0];
    let mut loop_uses = Vec::new();
    let mut edges = Vec::new();
    let mut edge_index = std::collections::BTreeMap::new();
    let mut vertex_points = std::collections::BTreeMap::new();
    for edge_use in &outer.uses {
        let edge = edge_use.edge;
        let edge_geometry = profile.edge(edge).map_err(|error| error.to_string())?;
        if edge_geometry.degenerated {
            continue;
        }
        let topo_start = topo
            .edge_start(edge)
            .ok_or_else(|| "pipe: profile edge has no start".to_string())?;
        let topo_end = topo
            .edge_end(edge)
            .ok_or_else(|| "pipe: profile edge has no end".to_string())?;
        let start_point = profile
            .point(topo_start)
            .map_err(|error| error.to_string())?;
        let end_point = profile.point(topo_end).map_err(|error| error.to_string())?;
        vertex_points.insert(topo_start, start_point);
        vertex_points.insert(topo_end, end_point);
        let loop_start = if edge_use.sense.is_forward() {
            topo_start
        } else {
            topo_end
        };
        let loop_end = if edge_use.sense.is_forward() {
            topo_end
        } else {
            topo_start
        };
        let loop_start_point = profile
            .point(loop_start)
            .map_err(|error| error.to_string())?;
        let range0 = edge_geometry.range.0;
        let range1 = edge_geometry.range.1;
        let p0 = edge_geometry
            .curve
            .point(range0)
            .map_err(|error| error.to_string())?;
        let p1 = edge_geometry
            .curve
            .point(range1)
            .map_err(|error| error.to_string())?;
        let (loop_t_start, loop_t_end) = if loop_start == loop_end {
            if edge_use.sense.is_forward() {
                (range0, range1)
            } else {
                (range1, range0)
            }
        } else if (p0 - loop_start_point).norm() <= (p1 - loop_start_point).norm() {
            (range0, range1)
        } else {
            (range1, range0)
        };
        let index = edges.len();
        edge_index.insert(edge, index);
        loop_uses.push((edge, edge_use.sense));
        edges.push(ProfileEdge {
            curve: edge_geometry.curve.clone(),
            range: edge_geometry.range,
            topo_start,
            topo_end,
            use_sense: edge_use.sense,
            loop_start,
            loop_end,
            loop_t_start,
            loop_t_end,
        });
    }
    if edges.is_empty() {
        return Err("pipe: profile loop has no edges".to_string());
    }
    let surface = geometry.surface.clone();
    let sense = geometry.sense;
    Ok(ProfileData {
        face,
        surface,
        sense,
        outward_normal,
        loop_uses,
        edges,
        edge_index,
        vertex_points,
    })
}

fn lateral_face_sense(
    surface: &Surface,
    edge: &ProfileEdge,
    profile: &ProfileData,
    spine: &SpineEdge,
    frames: &SpineFrames,
) -> Option<bool> {
    let mid = frames.stations.len() / 2;
    let parameter = 0.5 * (edge.loop_t_start + edge.loop_t_end);
    let local_point = edge.curve.point(parameter).ok()?;
    let world_point = frames.stations[mid].rigid.apply_point(local_point);
    let uv = ocad_topoalgo::surface_to_uv(surface, world_point).ok()?;
    let (_, du, dv) = surface.point_and_derivatives(uv.0, uv.1).ok()?;
    let natural = du.cross(&dv).try_normalize(1.0e-12)?;
    let raw_dir = edge.curve.derivative(parameter).ok()?;
    let local_dir = if edge.loop_t_end >= edge.loop_t_start {
        raw_dir
    } else {
        -raw_dir
    };
    let edge_dir = frames.stations[mid]
        .rigid
        .apply_vector(local_dir)
        .try_normalize(1.0e-12)?;
    let spine_param = spine.t_start + (spine.t_end - spine.t_start) * frames.params[mid];
    let sweep = spine
        .curve
        .derivative(spine_param)
        .ok()?
        .try_normalize(1.0e-12)?;
    let normal = frames.stations[mid]
        .rigid
        .apply_vector(profile.outward_normal);
    let sign = if sweep.dot(&normal) >= 0.0 { 1.0 } else { -1.0 };
    let outward = edge_dir.cross(&sweep) * sign;
    Some(natural.dot(&outward) >= 0.0)
}

pub fn pipe(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 3 {
        return Err("Syntax error".to_string());
    }
    let spine_body = session
        .shape(&args[1])
        .ok_or_else(|| "pipe: unknown spine".to_string())?;
    let profile_body = session
        .shape(&args[2])
        .ok_or_else(|| "pipe: unknown profile".to_string())?;
    let result = build_pipe(&spine_body, &profile_body)?;
    session.set_shape(&args[0], result);
    Ok(String::new())
}

fn build_pipe(spine_body: &Body, profile_body: &Body) -> Result<Body, String> {
    let spine = find_spine(spine_body)?;
    let frames = build_frames(&spine)?;
    let profile = read_profile(profile_body)?;
    let analytic = analytic_circular_pipe(&spine, &profile, &frames);
    let spine_dir0 = spine
        .curve
        .derivative(spine.t_start)
        .map_err(|error| error.to_string())?
        .try_normalize(1.0e-12)
        .ok_or_else(|| "pipe: degenerate spine tangent".to_string())?;
    let reversed_walk = profile.outward_normal.dot(&spine_dir0) > 0.0;
    let n = profile.edges.len();
    let walk: Vec<usize> = if reversed_walk {
        std::iter::once(0).chain((1..n).rev()).collect()
    } else {
        (0..n).collect()
    };
    let tolerances = t();
    let mut builder = BodyBuilder::new();
    let mut start_vertex_map = std::collections::BTreeMap::new();
    let mut end_vertex_map = std::collections::BTreeMap::new();
    let end_rigid = frames
        .stations
        .last()
        .ok_or_else(|| "pipe: empty spine frame".to_string())?
        .rigid;
    for (&vertex, point) in &profile.vertex_points {
        let start_id = builder.add_vertex(*point);
        let end_id = builder.add_vertex(end_rigid.apply_point(*point));
        start_vertex_map.insert(vertex, start_id);
        end_vertex_map.insert(vertex, end_id);
    }
    let mut start_edges: Vec<Option<EdgeId>> = vec![None; n];
    let mut end_edges: Vec<Option<EdgeId>> = vec![None; n];
    let mut seam_edges: std::collections::BTreeMap<VertexId, EdgeId> =
        std::collections::BTreeMap::new();
    // Start-cap edges in the reference walk order.
    for &k in &walk {
        let edge = &profile.edges[k];
        let mapped = builder
            .add_edge_unchecked(
                edge.curve.clone(),
                edge.range,
                start_vertex_map[&edge.topo_start],
                start_vertex_map[&edge.topo_end],
                tolerances.linear,
            )
            .map_err(|error| error.to_string())?;
        start_edges[k] = Some(mapped);
    }
    let ensure_seam = |builder: &mut BodyBuilder,
                       seam_edges: &mut std::collections::BTreeMap<VertexId, EdgeId>,
                       vertex: VertexId|
     -> Result<EdgeId, String> {
        if let Some(&edge) = seam_edges.get(&vertex) {
            return Ok(edge);
        }
        let point = *profile
            .vertex_points
            .get(&vertex)
            .ok_or_else(|| "pipe: missing profile vertex".to_string())?;
        let (curve, range) = if let Some(analytic) = &analytic {
            analytic
                .seams
                .get(&vertex)
                .cloned()
                .ok_or_else(|| "pipe: missing analytic seam".to_string())?
        } else {
            seam_curve(point, &frames)?
        };
        let edge = builder
            .add_edge(
                curve,
                range,
                start_vertex_map[&vertex],
                end_vertex_map[&vertex],
                &tolerances,
            )
            .map_err(|error| error.to_string())?;
        seam_edges.insert(vertex, edge);
        Ok(edge)
    };
    // Lateral seam and end-edge creation in the reference walk order.
    for &k in &walk {
        let edge = &profile.edges[k];
        let a = ensure_seam(&mut builder, &mut seam_edges, edge.loop_start)?;
        if edge.loop_end != edge.loop_start {
            ensure_seam(&mut builder, &mut seam_edges, edge.loop_end)?;
        } else {
            let _ = a;
        }
        let transformed_curve = edge.curve.transformed(&end_rigid);
        let mapped_end = builder
            .add_edge_unchecked(
                transformed_curve,
                edge.range,
                end_vertex_map[&edge.topo_start],
                end_vertex_map[&edge.topo_end],
                tolerances.linear,
            )
            .map_err(|error| error.to_string())?;
        end_edges[k] = Some(mapped_end);
    }
    // Profile edge each gets its lateral face; the start cap comes first and
    // the end cap last (the reference face order).
    let start_cap_uses: Vec<EdgeUse> = profile
        .loop_uses
        .iter()
        .map(|&(edge, sense)| {
            let index = profile.edge_index[&edge];
            Ok(EdgeUse {
                edge: start_edges[index].ok_or_else(|| "pipe: missing start edge".to_string())?,
                sense,
            })
        })
        .collect::<Result<Vec<_>, String>>()?;
    let start_face = builder
        .add_face(
            profile.surface.clone(),
            profile.sense,
            vec![Loop {
                uses: start_cap_uses,
            }],
            &tolerances,
        )
        .map_err(|error| error.to_string())?;
    let _ = profile.face;
    let mut lateral_faces = Vec::with_capacity(n);
    for &k in &walk {
        let _ = k;
    }
    for k in 0..n {
        let edge = &profile.edges[k];
        let surface = if let Some(analytic) = &analytic {
            analytic
                .surfaces
                .get(k)
                .cloned()
                .ok_or_else(|| "pipe: missing analytic lateral surface".to_string())?
        } else {
            let u_samples = match edge.curve {
                Curve3::Line(_) => 2usize,
                Curve3::Circle(_) | Curve3::Ellipse(_) => 33usize,
                _ => 25usize,
            };
            let params_u: Vec<f64> = (0..u_samples)
                .map(|index| index as f64 / (u_samples - 1) as f64)
                .collect();
            let mut grid = Vec::with_capacity(u_samples);
            for &u in &params_u {
                let mut row = Vec::with_capacity(frames.stations.len());
                sample_profile_edge(edge, u, &frames, &mut row)?;
                grid.push(row);
            }
            interpolate_grid_surface(&grid, &frames.params, &params_u)?
        };
        let start_edge = start_edges[k].ok_or_else(|| "pipe: missing start edge".to_string())?;
        let end_edge = end_edges[k].ok_or_else(|| "pipe: missing end edge".to_string())?;
        let seam_start = seam_edges[&edge.loop_start];
        let seam_end = seam_edges[&edge.loop_end];
        let start_sense = if edge.use_sense.is_forward() {
            Sense::Reversed
        } else {
            Sense::Forward
        };
        let end_sense = edge.use_sense;
        let uses = if edge.use_sense.is_forward() {
            vec![
                EdgeUse {
                    edge: start_edge,
                    sense: start_sense,
                },
                EdgeUse {
                    edge: seam_start,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: end_edge,
                    sense: end_sense,
                },
                EdgeUse {
                    edge: seam_end,
                    sense: Sense::Reversed,
                },
            ]
        } else {
            vec![
                EdgeUse {
                    edge: start_edge,
                    sense: start_sense,
                },
                EdgeUse {
                    edge: seam_end,
                    sense: Sense::Forward,
                },
                EdgeUse {
                    edge: end_edge,
                    sense: end_sense,
                },
                EdgeUse {
                    edge: seam_start,
                    sense: Sense::Reversed,
                },
            ]
        };
        let face_sense = if analytic.is_some() {
            lateral_face_sense(&surface, edge, &profile, &spine, &frames).unwrap_or(true)
        } else {
            true
        };
        let face = builder
            .add_face(surface, face_sense, vec![Loop { uses }], &tolerances)
            .map_err(|error| error.to_string())?;
        lateral_faces.push((k, face));
    }
    let end_surface = profile.surface.transformed(&end_rigid);
    let end_loop: Vec<EdgeUse> = profile
        .loop_uses
        .iter()
        .rev()
        .map(|&(edge, sense)| {
            let index = profile.edge_index[&edge];
            Ok(EdgeUse {
                edge: end_edges[index].ok_or_else(|| "pipe: missing end edge".to_string())?,
                sense: sense.flipped(),
            })
        })
        .collect::<Result<Vec<_>, String>>()?;
    let end_face = builder
        .add_face(
            end_surface,
            !profile.sense,
            vec![Loop { uses: end_loop }],
            &tolerances,
        )
        .map_err(|error| error.to_string())?;
    let mut shell_faces = Vec::with_capacity(n + 2);
    shell_faces.push(FaceUse {
        face: start_face,
        sense: Sense::Forward,
    });
    for &k in &walk {
        let face = lateral_faces
            .iter()
            .find(|&&(index, _)| index == k)
            .map(|&(_, face)| face)
            .ok_or_else(|| "pipe: missing lateral face".to_string())?;
        shell_faces.push(FaceUse {
            face,
            sense: Sense::Forward,
        });
    }
    shell_faces.push(FaceUse {
        face: end_face,
        sense: Sense::Forward,
    });
    let shell = builder
        .add_shell(shell_faces, &tolerances)
        .map_err(|error| error.to_string())?;
    builder
        .add_solid(shell)
        .map_err(|error| error.to_string())?;
    let body = builder.build();
    let options = ocad_healing::HealingOptions::new(tolerances);
    if let Ok(repaired) = ocad_healing::repair_orientation(&body, &options)
        && repaired.body.topo().len_faces() == body.topo().len_faces()
    {
        return Ok(repaired.body);
    }
    Ok(body)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use ocad_topo::SolidId;

    fn pipe_area(session: &Session, name: &str) -> f64 {
        let body = session.shape(name).unwrap();
        ocad_topoalgo::solid_area(&body, SolidId(0), &t()).unwrap()
    }

    #[test]
    fn pipe_arc_profile_matches_reference_area() {
        let mut s = Session::new();
        crate::curves::circle(
            &mut s,
            &[
                "w".into(),
                "-20".into(),
                "0".into(),
                "0".into(),
                "20".into(),
            ],
        )
        .unwrap();
        crate::shapes::mkedge(&mut s, &["w".into(), "w".into(), "0".into(), "pi/2".into()])
            .unwrap();
        crate::boptest::wire(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::topology::polyline(
            &mut s,
            &[
                "profile".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "10".into(),
                "0".into(),
                "0".into(),
                "5".into(),
                "0".into(),
                "5".into(),
                "0".into(),
                "0".into(),
                "0".into(),
            ],
        )
        .unwrap();
        crate::topology::mkplane(&mut s, &["profile".into(), "profile".into()]).unwrap();
        pipe(&mut s, &["s".into(), "w".into(), "profile".into()]).unwrap();
        let area = pipe_area(&s, "s");
        assert!(
            (area - 998.059).abs() < 998.059 * 1.0e-3,
            "arc pipe area={area} expected 998.059"
        );
        let check = crate::checks::checkshape(&mut s, &["s".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    #[test]
    fn pipe_planar_bezier_circle_profile_matches_reference_area() {
        let mut s = Session::new();
        crate::polecurves::beziercurve(
            &mut s,
            &[
                "w".into(),
                "4".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "10".into(),
                "0".into(),
                "0".into(),
                "10".into(),
                "10".into(),
                "0".into(),
                "20".into(),
                "10".into(),
                "0".into(),
            ],
        )
        .unwrap();
        crate::shapes::mkedge(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::boptest::wire(&mut s, &["w".into(), "w".into()]).unwrap();
        crate::curves::circle(
            &mut s,
            &[
                "profile".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "0".into(),
                "0".into(),
                "5".into(),
            ],
        )
        .unwrap();
        crate::shapes::mkedge(&mut s, &["profile".into(), "profile".into()]).unwrap();
        crate::boptest::wire(&mut s, &["pwire".into(), "profile".into()]).unwrap();
        crate::topology::mkplane(&mut s, &["pface".into(), "pwire".into()]).unwrap();
        pipe(&mut s, &["s".into(), "w".into(), "pface".into()]).unwrap();
        let area = pipe_area(&s, "s");
        assert!(
            (area - 883.111).abs() < 883.111 * 1.0e-3,
            "bezier pipe area={area} expected 883.111"
        );
        let check = crate::checks::checkshape(&mut s, &["s".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }

    #[test]
    fn pipe_line_spine_circle_profile_matches_reference_area() {
        let mut s = Session::new();
        crate::topology::polyline(
            &mut s,
            &[
                "w".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "10".into(),
                "10".into(),
                "0".into(),
            ],
        )
        .unwrap();
        crate::curves::circle(
            &mut s,
            &[
                "profile".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "1".into(),
                "0".into(),
                "0".into(),
                "5".into(),
            ],
        )
        .unwrap();
        crate::shapes::mkedge(&mut s, &["profile".into(), "profile".into()]).unwrap();
        crate::boptest::wire(&mut s, &["pwire".into(), "profile".into()]).unwrap();
        crate::topology::mkplane(&mut s, &["pface".into(), "pwire".into()]).unwrap();
        pipe(&mut s, &["s".into(), "w".into(), "pface".into()]).unwrap();
        let area = pipe_area(&s, "s");
        assert!(
            (area - 539.1).abs() < 539.1 * 1.0e-3,
            "line pipe area={area} expected 539.1"
        );
        let check = crate::checks::checkshape(&mut s, &["s".into()]).unwrap();
        assert!(check.contains("valid"), "checkshape={check}");
    }
}
