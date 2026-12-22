//! DRAW `thrusections` command: ruled B-spline loft through planar wires.
//!
//! Each side face is a B-spline surface whose U direction interpolates the
//! corresponding profile edge and whose V direction runs through the section
//! positions. Corresponding edges across sections are aligned by their loop
//! traversal order and direction. Solid results close the first and last
//! profiles with planar caps when the profiles are planar and closed.

use nalgebra::{Point3, Vector3, Vector4};
use ocad_brep::{Body, Curve3, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{BSplineSurface, Plane};
use ocad_topo::{EdgeId, EdgeUse, FaceUse, Loop, Sense, VertexId};

use crate::bodies::t;
use crate::session::{Session, real};

const U_SAMPLES: usize = 65;
const FIT_TOLERANCE: f64 = 1.0e-5;

#[derive(Clone)]
struct AlignedUse {
    source_edge: EdgeId,
    sense: Sense,
    start: VertexId,
    end: VertexId,
    start_point: Point3<f64>,
    end_point: Point3<f64>,
    mid_point: Point3<f64>,
}

#[derive(Clone)]
struct Section {
    body: Body,
    uses: Vec<AlignedUse>,
}

fn unsigned_vertex_use(body: &Body, edge: EdgeId, use_sense: Sense) -> Result<AlignedUse, String> {
    let topo = body.topo();
    let start = if use_sense.is_forward() {
        topo.edge_start(edge)
    } else {
        topo.edge_end(edge)
    }
    .ok_or_else(|| "thrusections: profile edge has no start".to_string())?;
    let end = if use_sense.is_forward() {
        topo.edge_end(edge)
    } else {
        topo.edge_start(edge)
    }
    .ok_or_else(|| "thrusections: profile edge has no end".to_string())?;
    let geometry = body.edge(edge).map_err(|e| format!("thrusections: {e}"))?;
    if geometry.degenerated {
        return Err("thrusections: degenerated profile edge".to_string());
    }
    let (t0, t1) = geometry.range;
    let mid_t = 0.5 * (t0 + t1);
    let mid_point = geometry
        .curve
        .point(mid_t)
        .map_err(|e| format!("thrusections: {e}"))?;
    let start_point = body
        .point(start)
        .map_err(|e| format!("thrusections: {e}"))?;
    let end_point = body.point(end).map_err(|e| format!("thrusections: {e}"))?;
    Ok(AlignedUse {
        source_edge: edge,
        sense: use_sense,
        start,
        end,
        start_point,
        end_point,
        mid_point,
    })
}

fn read_section(body: &Body) -> Result<Section, String> {
    if body.topo().len_faces() != 0 || body.topo().len_edges() == 0 {
        return Err("thrusections: every profile must be a wire".to_string());
    }
    let loop_ = crate::topology::sew_loop(body)?;
    let mut uses = Vec::with_capacity(loop_.uses.len());
    for edge_use in &loop_.uses {
        uses.push(unsigned_vertex_use(body, edge_use.edge, edge_use.sense)?);
    }
    Ok(Section {
        body: body.clone(),
        uses,
    })
}

fn transform_uses(
    body: &Body,
    uses: &[AlignedUse],
    shift: usize,
    reverse: bool,
) -> Result<Vec<AlignedUse>, String> {
    let n = uses.len();
    if n == 0 {
        return Ok(Vec::new());
    }
    let mut out = Vec::with_capacity(n);
    for index in 0..n {
        let source_index = if reverse {
            (shift + n - 1 - index) % n
        } else {
            (shift + index) % n
        };
        let source = &uses[source_index];
        let sense = if reverse {
            source.sense.flipped()
        } else {
            source.sense
        };
        out.push(unsigned_vertex_use(body, source.source_edge, sense)?);
    }
    Ok(out)
}

fn score_alignment(base: &[AlignedUse], candidate: &[AlignedUse]) -> f64 {
    base.iter()
        .zip(candidate)
        .map(|(a, b)| {
            (a.start_point - b.start_point).norm_squared()
                + (a.end_point - b.end_point).norm_squared()
                + 0.25 * (a.mid_point - b.mid_point).norm_squared()
        })
        .sum()
}

fn align_section(base: &[AlignedUse], section: &mut Section, closed: bool) -> Result<(), String> {
    let n = section.uses.len();
    if n != base.len() {
        return Err("Profiles inconsistent".to_string());
    }
    let mut best: Option<(f64, Vec<AlignedUse>)> = None;
    let shifts = if closed { 0..n } else { 0..1 };
    for shift in shifts {
        for reverse in [false, true] {
            let candidate = transform_uses(&section.body, &section.uses, shift, reverse)?;
            let score = score_alignment(base, &candidate);
            if best.as_ref().is_none_or(|(current, _)| score < *current) {
                best = Some((score, candidate));
            }
        }
    }
    if let Some((_, uses)) = best {
        section.uses = uses;
    }
    Ok(())
}

fn section_closed(section: &Section) -> bool {
    match (section.uses.first(), section.uses.last()) {
        (Some(first), Some(last)) => first.start == last.end,
        _ => false,
    }
}

fn section_center(section: &Section) -> Point3<f64> {
    if section.uses.is_empty() {
        return Point3::origin();
    }
    let sum = section
        .uses
        .iter()
        .fold(Vector3::zeros(), |acc, use_| acc + use_.start_point.coords);
    Point3::from(sum / section.uses.len() as f64)
}

fn sample_loop_points(section: &Section, per_edge: usize) -> Result<Vec<Point3<f64>>, String> {
    let mut points = Vec::with_capacity(section.uses.len() * per_edge);
    for use_ in &section.uses {
        let geometry = section
            .body
            .edge(use_.source_edge)
            .map_err(|e| format!("thrusections: {e}"))?;
        let (start, end) = geometry.range;
        for index in 0..per_edge {
            let fraction = index as f64 / per_edge as f64;
            let parameter = if use_.sense.is_forward() {
                start + (end - start) * fraction
            } else {
                end + (start - end) * fraction
            };
            points.push(
                geometry
                    .curve
                    .point(parameter)
                    .map_err(|e| format!("thrusections: {e}"))?,
            );
        }
    }
    Ok(points)
}

fn area_vector(points: &[Point3<f64>]) -> Vector3<f64> {
    let mut sum = Vector3::zeros();
    if points.len() < 2 {
        return sum;
    }
    for index in 0..points.len() {
        let a = points[index];
        let b = points[(index + 1) % points.len()];
        sum += a.coords.cross(&b.coords);
    }
    0.5 * sum
}

fn edge_sample_points(
    body: &Body,
    edge: EdgeId,
    sense: Sense,
    fractions: &[f64],
) -> Result<Vec<Vector4<f64>>, String> {
    let geometry = body.edge(edge).map_err(|e| format!("thrusections: {e}"))?;
    let (start, end) = geometry.range;
    let mut points = Vec::with_capacity(fractions.len());
    for &fraction in fractions {
        let parameter = if sense.is_forward() {
            start + (end - start) * fraction
        } else {
            end + (start - end) * fraction
        };
        let p = geometry
            .curve
            .point(parameter)
            .map_err(|e| format!("thrusections: {e}"))?;
        points.push(Vector4::new(p.x, p.y, p.z, 1.0));
    }
    Ok(points)
}

fn build_side_surface(
    sections: &[Section],
    edge_index: usize,
    u_params: &[f64],
    v_params: &[f64],
) -> Result<Surface, String> {
    let mut boundary_curves = Vec::with_capacity(sections.len());
    for section in sections {
        let use_ = &section.uses[edge_index];
        let points = edge_sample_points(&section.body, use_.source_edge, use_.sense, u_params)?;
        let curve = ocad_geom::interpolate::interpolate_curve_with_params(&points, u_params)
            .map_err(|e| format!("thrusections: {e:?}"))?;
        boundary_curves.push(curve);
    }
    if boundary_curves.is_empty() {
        return Err("thrusections: no sections".to_string());
    }
    let controls_u = boundary_curves[0].controls().len();
    let degree_u = boundary_curves[0].degree();
    let knots_u = boundary_curves[0].knots().to_vec();
    for curve in &boundary_curves {
        if curve.controls().len() != controls_u
            || curve.degree() != degree_u
            || curve.knots() != knots_u.as_slice()
        {
            return Err("thrusections: inconsistent profile parametrization".to_string());
        }
    }
    let mut column_curves = Vec::with_capacity(controls_u);
    for control_index in 0..controls_u {
        let column: Vec<Vector4<f64>> = boundary_curves
            .iter()
            .map(|curve| curve.controls()[control_index])
            .collect();
        let curve = ocad_geom::interpolate::interpolate_curve_with_params(&column, v_params)
            .map_err(|e| format!("thrusections: {e:?}"))?;
        column_curves.push(curve);
    }
    let degree_v = column_curves[0].degree();
    let knots_v = column_curves[0].knots().to_vec();
    let controls_v = column_curves[0].controls().len();
    for curve in &column_curves {
        if curve.degree() != degree_v
            || curve.knots() != knots_v.as_slice()
            || curve.controls().len() != controls_v
        {
            return Err("thrusections: inconsistent loft parametrization".to_string());
        }
    }
    let mut controls = Vec::with_capacity(controls_v * controls_u);
    for j in 0..controls_v {
        for curve in &column_curves {
            controls.push(curve.controls()[j]);
        }
    }
    let surface = BSplineSurface::try_new(degree_u, degree_v, knots_u, knots_v, controls)
        .map_err(|e| format!("thrusections: {e:?}"))?;
    Ok(Surface::Spline(surface))
}

fn build_side_edge(section_points: &[Point3<f64>], v_params: &[f64]) -> Result<Curve3, String> {
    let points: Vec<Vector4<f64>> = section_points
        .iter()
        .map(|p| Vector4::new(p.x, p.y, p.z, 1.0))
        .collect();
    let curve = ocad_geom::interpolate::interpolate_curve_with_params(&points, v_params)
        .map_err(|e| format!("thrusections: {e:?}"))?;
    Ok(Curve3::Spline(curve))
}

fn fit_loop_plane(points: &[Point3<f64>]) -> Option<(Point3<f64>, Vector3<f64>)> {
    if points.len() < 3 {
        return None;
    }
    let p0 = points[0];
    let mut p1 = p0;
    let mut best = 0.0;
    for &p in points.iter().skip(1) {
        let dist = (p - p0).norm_squared();
        if dist > best {
            best = dist;
            p1 = p;
        }
    }
    if best <= 1.0e-20 {
        return None;
    }
    let mut p2 = p0;
    let mut best_cross = 0.0;
    let axis = p1 - p0;
    for &p in points.iter().skip(1) {
        let cross = axis.cross(&(p - p0)).norm_squared();
        if cross > best_cross {
            best_cross = cross;
            p2 = p;
        }
    }
    if best_cross <= 1.0e-20 {
        return None;
    }
    let normal = axis.cross(&(p2 - p0)).try_normalize(1.0e-12)?;
    let scale = (p1 - p0).norm().max((p2 - p0).norm()).max(1.0);
    let tolerance = FIT_TOLERANCE * scale;
    if points
        .iter()
        .any(|p| ((*p - p0).dot(&normal)).abs() > tolerance)
    {
        return None;
    }
    Some((p0, normal))
}

fn build_cap_plane(points: &[Point3<f64>], outward_normal: Vector3<f64>) -> Result<Plane, String> {
    let (origin, _) = fit_loop_plane(points).ok_or_else(|| "Profiles inconsistent".to_string())?;
    let normal = outward_normal
        .try_normalize(1.0e-12)
        .ok_or_else(|| "thrusections: degenerate cap normal".to_string())?;
    let mut u_dir = None;
    for window in points.windows(2) {
        let candidate = (window[1] - window[0]).try_normalize(1.0e-12);
        if let Some(direction) = candidate
            && direction.cross(&normal).norm() > 1.0e-6
        {
            u_dir = Some(direction);
            break;
        }
    }
    let u_dir = match u_dir {
        Some(direction) => direction,
        None => {
            let seed = if normal.x.abs() < 0.9 {
                Vector3::new(1.0, 0.0, 0.0)
            } else {
                Vector3::new(0.0, 1.0, 0.0)
            };
            normal
                .cross(&seed)
                .try_normalize(1.0e-12)
                .ok_or_else(|| "thrusections: degenerate cap frame".to_string())?
        }
    };
    let v_dir = normal.cross(&u_dir);
    Plane::try_new(origin, u_dir, v_dir).map_err(|e| format!("thrusections: {e}"))
}

fn cap_loop(section_uses: &[AlignedUse], edge_map: &[EdgeId], reverse: bool) -> Loop {
    let mut uses: Vec<EdgeUse> = Vec::with_capacity(section_uses.len());
    if reverse {
        for index in (0..section_uses.len()).rev() {
            uses.push(EdgeUse {
                edge: edge_map[index],
                sense: section_uses[index].sense.flipped(),
            });
        }
    } else {
        for index in 0..section_uses.len() {
            uses.push(EdgeUse {
                edge: edge_map[index],
                sense: section_uses[index].sense,
            });
        }
    }
    Loop { uses }
}

/// `thrusections [-N] result issolid isruled shape1 shape2 [..shape..]`.
pub fn thrusections(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 5 {
        return Err(String::new());
    }
    let mut index = 2usize;
    if args[0] == "-N" {
        if args.len() < 6 {
            return Err(String::new());
        }
        index += 1;
    }
    let result_name = args[index - 2].clone();
    let is_solid = real(session, &args[index - 1])? as i32 == 1;
    let is_ruled = real(session, &args[index])? as i32 == 1;
    let _ = is_ruled;

    let mut wires = Vec::new();
    for name in &args[index + 1..] {
        if name == "-safe" {
            continue;
        }
        let Some(body) = session.shape(name) else {
            return Err(String::new());
        };
        if body.topo().len_edges() == 0 && body.topo().len_vertices() > 0 {
            return Err("thrusections: vertex sections are not supported".to_string());
        }
        wires.push(read_section(&body)?);
    }
    if wires.len() < 2 {
        return Err("thrusections: at least two profiles are required".to_string());
    }
    let edge_count = wires[0].uses.len();
    for wire in &wires[1..] {
        if wire.uses.len() != edge_count {
            return Err("Profiles inconsistent".to_string());
        }
    }
    let closed = section_closed(&wires[0]);
    for wire in &wires[1..] {
        if section_closed(wire) != closed {
            return Err("The input profiles should be all closed or all opened".to_string());
        }
    }
    let base_uses = wires[0].uses.clone();
    for wire in &mut wires[1..] {
        align_section(&base_uses, wire, closed)?;
    }
    if closed {
        let first_center = section_center(&wires[0]);
        let last_center = section_center(&wires[wires.len() - 1]);
        let direction = last_center - first_center;
        let area0 = area_vector(&sample_loop_points(&wires[0], 8)?);
        if area0.dot(&direction) < 0.0 {
            for wire in &mut wires {
                wire.uses = transform_uses(&wire.body, &wire.uses, 0, true)?;
            }
        }
    }

    let n_sections = wires.len();
    let u_params: Vec<f64> = (0..U_SAMPLES)
        .map(|index| index as f64 / (U_SAMPLES - 1) as f64)
        .collect();
    let v_params: Vec<f64> = (0..n_sections).map(|index| index as f64).collect();

    let mut builder = BodyBuilder::new();
    let mut vertex_maps: Vec<Vec<Option<VertexId>>> = Vec::with_capacity(n_sections);
    for wire in &wires {
        let count = wire.body.topo().len_vertices();
        let mut map: Vec<Option<VertexId>> = vec![None; count];
        for use_ in &wire.uses {
            for vertex in [use_.start, use_.end] {
                let slot = &mut map[vertex.0 as usize];
                if slot.is_none() {
                    *slot = Some(
                        builder.add_vertex(
                            wire.body
                                .point(vertex)
                                .map_err(|e| format!("thrusections: {e}"))?,
                        ),
                    );
                }
            }
        }
        vertex_maps.push(map);
    }
    let mut section_edges: Vec<Vec<EdgeId>> = Vec::with_capacity(n_sections);
    for (section_index, wire) in wires.iter().enumerate() {
        let mut edges = Vec::with_capacity(edge_count);
        for use_ in &wire.uses {
            let geometry = wire
                .body
                .edge(use_.source_edge)
                .map_err(|e| format!("thrusections: {e}"))?;
            let start_vertex = vertex_maps[section_index][use_.start.0 as usize]
                .ok_or_else(|| "thrusections: missing section start vertex".to_string())?;
            let end_vertex = vertex_maps[section_index][use_.end.0 as usize]
                .ok_or_else(|| "thrusections: missing section end vertex".to_string())?;
            let edge = builder
                .add_edge_unchecked(
                    geometry.curve.clone(),
                    geometry.range,
                    start_vertex,
                    end_vertex,
                    geometry.tolerance,
                )
                .map_err(|e| format!("thrusections: {e}"))?;
            edges.push(edge);
        }
        section_edges.push(edges);
    }
    let mut side_edges: Vec<EdgeId> = Vec::with_capacity(edge_count);
    for edge_index in 0..edge_count {
        let mut points = Vec::with_capacity(n_sections);
        let mut first_vertex = None;
        let mut last_vertex = None;
        for (section_index, wire) in wires.iter().enumerate() {
            let use_ = &wire.uses[edge_index];
            points.push(
                wire.body
                    .point(use_.start)
                    .map_err(|e| format!("thrusections: {e}"))?,
            );
            let mapped = vertex_maps[section_index][use_.start.0 as usize]
                .ok_or_else(|| "thrusections: missing side vertex".to_string())?;
            if section_index == 0 {
                first_vertex = Some(mapped);
            }
            if section_index + 1 == n_sections {
                last_vertex = Some(mapped);
            }
        }
        let curve = build_side_edge(&points, &v_params)?;
        let edge = builder
            .add_edge_unchecked(
                curve,
                (v_params[0], v_params[n_sections - 1]),
                first_vertex
                    .ok_or_else(|| "thrusections: missing first side vertex".to_string())?,
                last_vertex.ok_or_else(|| "thrusections: missing last side vertex".to_string())?,
                t().linear,
            )
            .map_err(|e| format!("thrusections: {e}"))?;
        side_edges.push(edge);
    }

    let mut faces = Vec::with_capacity(edge_count + 2);
    for edge_index in 0..edge_count {
        let surface = build_side_surface(&wires, edge_index, &u_params, &v_params)?;
        let next_index = (edge_index + 1) % edge_count;
        let uses = vec![
            EdgeUse {
                edge: section_edges[0][edge_index],
                sense: wires[0].uses[edge_index].sense,
            },
            EdgeUse {
                edge: side_edges[next_index],
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: section_edges[n_sections - 1][edge_index],
                sense: wires[n_sections - 1].uses[edge_index].sense.flipped(),
            },
            EdgeUse {
                edge: side_edges[edge_index],
                sense: Sense::Reversed,
            },
        ];
        faces.push(builder.add_face_unchecked(surface, true, vec![Loop { uses }], &t()));
    }

    if is_solid {
        if !closed {
            return Err("The input profiles should be all closed or all opened".to_string());
        }
        let points_first = sample_loop_points(&wires[0], 16)?;
        let points_last = sample_loop_points(&wires[n_sections - 1], 16)?;
        let area_first = area_vector(&points_first);
        let area_last = area_vector(&points_last);
        let normal_last = area_last
            .try_normalize(1.0e-12)
            .ok_or_else(|| "thrusections: degenerate final profile".to_string())?;
        let normal_first = area_first
            .try_normalize(1.0e-12)
            .ok_or_else(|| "thrusections: degenerate first profile".to_string())?;
        let top_plane = build_cap_plane(&points_last, normal_last)?;
        let bottom_plane = build_cap_plane(&points_first, -normal_first)?;
        faces.push(builder.add_face_unchecked(
            Surface::Plane(top_plane),
            true,
            vec![cap_loop(
                &wires[n_sections - 1].uses,
                &section_edges[n_sections - 1],
                false,
            )],
            &t(),
        ));
        faces.push(builder.add_face_unchecked(
            Surface::Plane(bottom_plane),
            true,
            vec![cap_loop(&wires[0].uses, &section_edges[0], true)],
            &t(),
        ));
    }

    let mut body = builder.build();
    let shell_faces: Vec<FaceUse> = faces
        .iter()
        .map(|&face| FaceUse {
            face,
            sense: Sense::Forward,
        })
        .collect();
    let shell = body.add_shell(shell_faces, t().linear);
    if is_solid {
        body.add_solid(shell);
    }
    session.set_shape(&result_name, body);
    Ok(String::new())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use ocad_geom::Line3;
    use ocad_topo::SolidId;

    fn rect_wire(z: f64) -> Body {
        let mut builder = BodyBuilder::new();
        let corners = [
            Point3::new(0.0, 0.0, z),
            Point3::new(20.0, 0.0, z),
            Point3::new(20.0, 10.0, z),
            Point3::new(0.0, 10.0, z),
        ];
        let vertices: Vec<VertexId> = corners.iter().map(|&p| builder.add_vertex(p)).collect();
        for index in 0..4 {
            let start = corners[index];
            let end = corners[(index + 1) % 4];
            let delta = end - start;
            let length = delta.norm();
            let line = Line3::try_new(start, delta / length).unwrap();
            builder
                .add_edge_unchecked(
                    Curve3::Line(line),
                    (0.0, length),
                    vertices[index],
                    vertices[(index + 1) % 4],
                    t().linear,
                )
                .unwrap();
        }
        builder.build()
    }

    #[test]
    fn thrusections_lofts_two_rectangles_into_a_solid_prism() {
        let mut session = Session::new();
        session.set_shape("w1", rect_wire(0.0));
        session.set_shape("w2", rect_wire(30.0));
        thrusections(
            &mut session,
            &[
                "result".into(),
                "1".into(),
                "1".into(),
                "w1".into(),
                "w2".into(),
            ],
        )
        .unwrap();
        let body = session.shape("result").unwrap();
        assert_eq!(body.topo().len_faces(), 6);
        assert_eq!(body.topo().len_solids(), 1);
        let volume = ocad_topoalgo::solid_volume(&body, SolidId(0), &t()).unwrap();
        assert!((volume - 6000.0).abs() < 1.0, "{volume}");
    }

    #[test]
    fn thrusections_shell_form_keeps_both_profiles_open() {
        let mut session = Session::new();
        session.set_shape("w1", rect_wire(0.0));
        session.set_shape("w2", rect_wire(30.0));
        thrusections(
            &mut session,
            &[
                "shell".into(),
                "0".into(),
                "1".into(),
                "w1".into(),
                "w2".into(),
            ],
        )
        .unwrap();
        let body = session.shape("shell").unwrap();
        assert_eq!(body.topo().len_faces(), 4);
        assert_eq!(body.topo().len_solids(), 0);
    }
}
