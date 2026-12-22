//! DRAW `fillet2d` and `chamfer2d`: planar profile fillets and chamfers on
//! a pair of edges or a two-edge wire.

use nalgebra::{Point2, Point3, Vector2, Vector3};
use ocad_brep::{Body, Curve3};
use ocad_build::BodyBuilder;
use ocad_geom::{Circle3, Line3};
use ocad_geomalgo::{
    Fillet2d, ProfileBlendError, ProfileEdge2, ProfileKind2, chamfer_profile_2d, fillet_profile_2d,
};
use ocad_kernel::precision::{ANGULAR, LINEAR};
use ocad_math::deterministic::atan2;
use ocad_topo::{EdgeId, VertexId};

use crate::bodies::t;
use crate::session::{Session, real};

#[derive(Clone)]
struct EdgeSource {
    curve: Curve3,
    range: (f64, f64),
    start3: Point3<f64>,
    end3: Point3<f64>,
}

#[derive(Clone)]
struct OrientedEdge {
    source: EdgeSource,
    start_param: f64,
    end_param: f64,
}

struct PlaneFrame {
    origin: Point3<f64>,
    u: Vector3<f64>,
    v: Vector3<f64>,
    normal: Vector3<f64>,
}

impl PlaneFrame {
    fn project_point(&self, p: Point3<f64>) -> Point2<f64> {
        let d = p - self.origin;
        Point2::new(d.dot(&self.u), d.dot(&self.v))
    }

    fn project_vector(&self, v: Vector3<f64>) -> Vector2<f64> {
        Vector2::new(v.dot(&self.u), v.dot(&self.v))
    }

    fn unproject_point(&self, p: Point2<f64>) -> Point3<f64> {
        self.origin + self.u * p.x + self.v * p.y
    }
}

fn edge_source(body: &Body, edge: EdgeId) -> Result<EdgeSource, String> {
    let geometry = body.edge(edge).map_err(|e| format!("Error: {e}"))?;
    if geometry.degenerated {
        return Err("A segment or an arc of circle is expected.".to_string());
    }
    if !matches!(geometry.curve, Curve3::Line(_) | Curve3::Circle(_)) {
        return Err("A segment or an arc of circle is expected.".to_string());
    }
    let start = geometry
        .curve
        .point(geometry.range.0)
        .map_err(|e| format!("Error: {e}"))?;
    let end = geometry
        .curve
        .point(geometry.range.1)
        .map_err(|e| format!("Error: {e}"))?;
    Ok(EdgeSource {
        curve: geometry.curve.clone(),
        range: geometry.range,
        start3: start,
        end3: end,
    })
}

fn edge_arg(session: &Session, name: &str) -> Result<EdgeSource, String> {
    let Some(body) = session.shape(name) else {
        return Err(format!("Error: {name} not an edge"));
    };
    let topo = body.topo();
    if topo.len_edges() != 1
        || topo.len_faces() != 0
        || topo.len_shells() != 0
        || topo.len_solids() != 0
    {
        return Err(format!("Error: {name} not an edge"));
    }
    edge_source(&body, EdgeId(0))
}

fn wire_edges(session: &Session, name: &str) -> Result<Vec<EdgeSource>, String> {
    let Some(body) = session.shape(name) else {
        return Err(format!("Error: {name} not a wire"));
    };
    let topo = body.topo();
    let is_wire = session.is_wire_shape(name) || topo.len_edges() >= 2;
    if !is_wire || topo.len_faces() != 0 || topo.len_shells() != 0 || topo.len_solids() != 0 {
        return Err(format!("Error: {name} not a wire"));
    }
    if topo.len_edges() < 2 {
        return Err(
            "The algorithm expects a wire consisting of two linear or circular edges.".to_string(),
        );
    }
    Ok(vec![
        edge_source(&body, EdgeId(0))?,
        edge_source(&body, EdgeId(1))?,
    ])
}

fn orient_pair(
    a: &EdgeSource,
    b: &EdgeSource,
) -> Result<(OrientedEdge, OrientedEdge, Point3<f64>), String> {
    let tolerance = 10.0 * LINEAR;
    let candidates = [
        (a.end3, b.start3, false, false),
        (a.start3, b.end3, true, true),
        (a.end3, b.end3, false, true),
        (a.start3, b.start3, true, false),
    ];
    let mut best: Option<(f64, Point3<f64>, bool, bool)> = None;
    for (pa, pb, reverse_a, reverse_b) in candidates {
        let distance = (pa - pb).norm();
        if distance <= tolerance && best.is_none_or(|(best, ..)| distance < best) {
            best = Some((distance, pa, reverse_a, reverse_b));
        }
    }
    let Some((_, common, reverse_a, reverse_b)) = best else {
        return Err("Error: the edges have no common point.".to_string());
    };
    let oriented = |source: &EdgeSource, reverse: bool| -> OrientedEdge {
        let (start_param, end_param) = if reverse {
            (source.range.1, source.range.0)
        } else {
            (source.range.0, source.range.1)
        };
        OrientedEdge {
            source: source.clone(),
            start_param,
            end_param,
        }
    };
    Ok((oriented(a, reverse_a), oriented(b, reverse_b), common))
}

fn plane_frame(a: &EdgeSource, b: &EdgeSource, common: Point3<f64>) -> Result<PlaneFrame, String> {
    let non_planar = || "Error: the edges are located not in a plane.".to_string();
    let mut normal: Option<Vector3<f64>> = None;
    for source in [a, b] {
        if let Curve3::Circle(circle) = &source.curve {
            let n = circle.normal();
            let len = n.norm();
            if len <= ANGULAR || !len.is_finite() {
                return Err(non_planar());
            }
            let n = n / len;
            if let Some(previous) = normal {
                if previous.dot(&n).abs() < 1.0 - 1.0e-9 {
                    return Err(non_planar());
                }
            } else {
                normal = Some(n);
            }
        }
    }
    let normal = match normal {
        Some(n) => n,
        None => {
            let d1 = match &a.curve {
                Curve3::Line(line) => line.derivative(),
                _ => return Err("A segment or an arc of circle is expected.".to_string()),
            };
            let d2 = match &b.curve {
                Curve3::Line(line) => line.derivative(),
                _ => return Err("A segment or an arc of circle is expected.".to_string()),
            };
            let mut n = d1.cross(&d2);
            if n.norm() <= ANGULAR {
                n = d1.cross(&(b.start3 - a.start3));
                if n.norm() <= ANGULAR {
                    return Err(non_planar());
                }
            }
            n / n.norm()
        }
    };
    let tolerance = 10.0 * LINEAR;
    let on_plane = |p: Point3<f64>| -> Result<(), String> {
        if (p - common).dot(&normal).abs() > tolerance {
            Err(non_planar())
        } else {
            Ok(())
        }
    };
    for source in [a, b] {
        on_plane(source.start3)?;
        on_plane(source.end3)?;
        match &source.curve {
            Curve3::Circle(circle) => {
                on_plane(circle.center())?;
                let n = circle.normal();
                let len = n.norm();
                if len <= ANGULAR || (n / len).dot(&normal).abs() < 1.0 - 1.0e-9 {
                    return Err(non_planar());
                }
            }
            Curve3::Line(_) => {}
            _ => return Err("A segment or an arc of circle is expected.".to_string()),
        }
    }
    let mut u: Option<Vector3<f64>> = None;
    for source in [a, b] {
        let candidate = match &source.curve {
            Curve3::Line(line) => line.derivative(),
            Curve3::Circle(circle) => circle.x_dir(),
            _ => continue,
        };
        let in_plane = candidate - normal * candidate.dot(&normal);
        let len = in_plane.norm();
        if len > 1.0e-6 {
            u = Some(in_plane / len);
            break;
        }
    }
    let u = u.ok_or_else(non_planar)?;
    let v = normal.cross(&u);
    Ok(PlaneFrame {
        origin: common,
        u,
        v,
        normal,
    })
}

fn to_profile_edge(edge: &OrientedEdge, frame: &PlaneFrame) -> Result<ProfileEdge2, String> {
    let curve = &edge.source.curve;
    let start3 = curve
        .point(edge.start_param)
        .map_err(|e| format!("Error: {e}"))?;
    let end3 = curve
        .point(edge.end_param)
        .map_err(|e| format!("Error: {e}"))?;
    let start = frame.project_point(start3);
    let end = frame.project_point(end3);
    match curve {
        Curve3::Line(_) => Ok(ProfileEdge2 {
            kind: ProfileKind2::Line,
            start,
            end,
        }),
        Curve3::Circle(circle) => {
            let center = frame.project_point(circle.center());
            let derivative = curve
                .derivative(edge.start_param)
                .map_err(|e| format!("Error: {e}"))?;
            let sign = if edge.end_param >= edge.start_param {
                1.0
            } else {
                -1.0
            };
            let tangent = frame.project_vector(derivative * sign);
            let radial = start - center;
            let cross = radial.x * tangent.y - radial.y * tangent.x;
            if cross.abs() <= ANGULAR {
                return Err("Error: the algorithm failed.".to_string());
            }
            Ok(ProfileEdge2 {
                kind: ProfileKind2::Arc {
                    center,
                    radius: circle.radius(),
                    clockwise: cross < 0.0,
                },
                start,
                end,
            })
        }
        _ => Err("A segment or an arc of circle is expected.".to_string()),
    }
}

fn curve_parameter_on_range(
    curve: &Curve3,
    range: (f64, f64),
    point: Point3<f64>,
) -> Result<f64, String> {
    let lo = range.0.min(range.1);
    let hi = range.0.max(range.1);
    let tolerance = 1.0e-6;
    match curve {
        Curve3::Line(line) => {
            let t = (point - line.origin()).dot(&line.derivative());
            if t < lo - tolerance || t > hi + tolerance {
                return Err("Error: the algorithm produced no result.".to_string());
            }
            Ok(t.clamp(lo, hi))
        }
        Curve3::Circle(circle) => {
            let radial = point - circle.center();
            let angle = atan2(radial.dot(&circle.y_dir()), radial.dot(&circle.x_dir()));
            let tau = std::f64::consts::TAU;
            let k0 = ((lo - angle) / tau).floor() as i64;
            for k in k0..=k0 + 2 {
                let candidate = angle + (k as f64) * tau;
                if candidate >= lo - tolerance && candidate <= hi + tolerance {
                    return Ok(candidate.clamp(lo, hi));
                }
            }
            Err("Error: the algorithm produced no result.".to_string())
        }
        _ => Err("A segment or an arc of circle is expected.".to_string()),
    }
}

fn single_edge_body(
    curve: Curve3,
    range: (f64, f64),
    start: Point3<f64>,
    end: Point3<f64>,
) -> Result<Body, String> {
    let tolerances = t();
    let mut builder = BodyBuilder::new();
    let v0 = builder.add_vertex(start);
    let v1 = if (end - start).norm() <= tolerances.linear {
        v0
    } else {
        builder.add_vertex(end)
    };
    builder
        .add_edge_unchecked(curve, range, v0, v1, tolerances.linear)
        .map_err(|e| format!("Error: {e}"))?;
    Ok(builder.build())
}

fn trimmed_edge_body(
    edge: &OrientedEdge,
    far_param: f64,
    tangent: Point3<f64>,
) -> Result<Body, String> {
    let curve = &edge.source.curve;
    let tangent_param = curve_parameter_on_range(curve, edge.source.range, tangent)?;
    let lo = far_param.min(tangent_param);
    let hi = far_param.max(tangent_param);
    if hi - lo <= 1.0e-9 {
        return Err("Error: the algorithm produced no result.".to_string());
    }
    let p_lo = curve.point(lo).map_err(|e| format!("Error: {e}"))?;
    let p_hi = curve.point(hi).map_err(|e| format!("Error: {e}"))?;
    single_edge_body(curve.clone(), (lo, hi), p_lo, p_hi)
}

fn directed_sweep_2d(
    center: Point2<f64>,
    from: Point2<f64>,
    to: Point2<f64>,
    clockwise: bool,
) -> Result<f64, String> {
    let a = from - center;
    let b = to - center;
    if a.norm() <= LINEAR || b.norm() <= LINEAR {
        return Err("Error: the algorithm produced no result.".to_string());
    }
    let mut sweep = atan2(a.x * b.y - a.y * b.x, a.dot(&b));
    if clockwise {
        sweep = -sweep;
    }
    if sweep < -ANGULAR {
        sweep += std::f64::consts::TAU;
    } else if sweep < 0.0 {
        sweep = 0.0;
    }
    Ok(sweep)
}

fn fillet_edge_body(result: &Fillet2d, frame: &PlaneFrame) -> Result<Body, String> {
    let center = frame.unproject_point(result.center);
    let start = frame.unproject_point(result.start);
    let radial = start - center;
    let radial_length = radial.norm();
    if radial_length <= LINEAR {
        return Err("Error: the algorithm produced no result.".to_string());
    }
    let x_dir = radial / radial_length;
    let y_dir = if result.clockwise {
        x_dir.cross(&frame.normal)
    } else {
        frame.normal.cross(&x_dir)
    };
    let circle = Circle3::try_new(center, x_dir, y_dir, result.radius)
        .map_err(|_| "Error: the algorithm produced no result.".to_string())?;
    let sweep = directed_sweep_2d(result.center, result.start, result.end, result.clockwise)?;
    if sweep <= ANGULAR {
        return Err("Error: the algorithm produced no result.".to_string());
    }
    let arc_start = circle.point(0.0);
    let arc_end = circle.point(sweep);
    single_edge_body(Curve3::Circle(circle), (0.0, sweep), arc_start, arc_end)
}

fn line_edge_body(start: Point3<f64>, end: Point3<f64>) -> Result<Body, String> {
    let delta = end - start;
    let length = delta.norm();
    if length <= LINEAR {
        return Err("Error: the algorithm produced no result.".to_string());
    }
    let line = Line3::try_new(start, delta / length)
        .map_err(|_| "Error: the algorithm produced no result.".to_string())?;
    single_edge_body(Curve3::Line(line), (0.0, length), start, end)
}

fn combine_wire(parts: &[Body]) -> Result<Body, String> {
    let tolerances = t();
    let tolerance = 10.0 * tolerances.linear;
    let mut builder = BodyBuilder::new();
    let mut sewn: Vec<(Point3<f64>, VertexId)> = Vec::new();
    let mut sew = |builder: &mut BodyBuilder, point: Point3<f64>| -> VertexId {
        for (existing, vertex) in &sewn {
            if (*existing - point).norm() <= tolerance {
                return *vertex;
            }
        }
        let vertex = builder.add_vertex(point);
        sewn.push((point, vertex));
        vertex
    };
    for body in parts {
        let topo = body.topo();
        for k in 0..topo.len_edges() as u32 {
            let edge = EdgeId(k);
            let geometry = body.edge(edge).map_err(|e| format!("Error: {e}"))?;
            let start_vertex = topo
                .edge_start(edge)
                .ok_or_else(|| "Error: edge without endpoints".to_string())?;
            let end_vertex = topo
                .edge_end(edge)
                .ok_or_else(|| "Error: edge without endpoints".to_string())?;
            let start = body
                .point(start_vertex)
                .map_err(|e| format!("Error: {e}"))?;
            let end = body.point(end_vertex).map_err(|e| format!("Error: {e}"))?;
            let vs = sew(&mut builder, start);
            let ve = sew(&mut builder, end);
            builder
                .add_edge_unchecked(
                    geometry.curve.clone(),
                    geometry.range,
                    vs,
                    ve,
                    geometry.tolerance,
                )
                .map_err(|e| format!("Error: {e}"))?;
        }
    }
    Ok(builder.build())
}

fn map_fillet_error(error: ProfileBlendError) -> String {
    match error {
        ProfileBlendError::NoSolution => "Error: no solutions.".to_string(),
        ProfileBlendError::NoCommonPoint => "Error: the edges have no common point.".to_string(),
        ProfileBlendError::EdgeTooShort | ProfileBlendError::InvalidSize => {
            "Error: the algorithm failed.".to_string()
        }
        ProfileBlendError::Degenerate(_) | ProfileBlendError::NotLinear => {
            "Error: the algorithm failed.".to_string()
        }
    }
}

fn map_chamfer_error(error: ProfileBlendError) -> String {
    match error {
        ProfileBlendError::NotLinear => "A segment or an arc of circle is expected.".to_string(),
        other => map_fillet_error(other),
    }
}

/// `fillet2d result wire (or edge1 edge2) radius`.
pub fn fillet2d(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 3 && args.len() != 4 {
        return Err("Usage : fillet2d result wire (or edge1 edge2) radius".to_string());
    }
    let result_name = args[0].clone();
    enum Output {
        Edges(String, String),
        Wire,
    }
    let (edge_a, edge_b, radius, output) = if args.len() == 4 {
        let a = edge_arg(session, &args[1])?;
        let b = edge_arg(session, &args[2])?;
        let radius = real(session, &args[3])?;
        (
            a,
            b,
            radius,
            Output::Edges(args[1].clone(), args[2].clone()),
        )
    } else {
        let edges = wire_edges(session, &args[1])?;
        let radius = real(session, &args[2])?;
        (edges[0].clone(), edges[1].clone(), radius, Output::Wire)
    };

    let (first, second, common) = orient_pair(&edge_a, &edge_b)?;
    let frame = plane_frame(&first.source, &second.source, common)?;
    let first_2d = to_profile_edge(&first, &frame)?;
    let second_2d = to_profile_edge(&second, &frame)?;
    let result = fillet_profile_2d(&first_2d, &second_2d, radius).map_err(map_fillet_error)?;

    let start_3d = frame.unproject_point(result.start);
    let end_3d = frame.unproject_point(result.end);
    let trim1 = trimmed_edge_body(&first, first.start_param, start_3d)?;
    let trim2 = trimmed_edge_body(&second, second.end_param, end_3d)?;
    let fillet = fillet_edge_body(&result, &frame)?;

    match output {
        Output::Edges(name1, name2) => {
            session.set_shape(&name1, trim1);
            session.set_shape(&name2, trim2);
            session.set_shape(&result_name, fillet);
        }
        Output::Wire => {
            let wire = combine_wire(&[trim1, fillet, trim2])?;
            session.set_shape(&result_name, wire);
            session.mark_wire_shape(&result_name);
        }
    }
    Ok(String::new())
}

/// `chamfer2d result wire (or edge1 edge2) length1 length2`.
pub fn chamfer2d(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() != 4 && args.len() != 5 {
        return Err("Usage : chamfer2d result wire (or edge1 edge2) length1 length2".to_string());
    }
    let result_name = args[0].clone();
    enum Output {
        Edges(String, String),
        Wire,
    }
    let (edge_a, edge_b, distance1, distance2, output) = if args.len() == 5 {
        let a = edge_arg(session, &args[1])?;
        let b = edge_arg(session, &args[2])?;
        (
            a,
            b,
            real(session, &args[3])?,
            real(session, &args[4])?,
            Output::Edges(args[1].clone(), args[2].clone()),
        )
    } else {
        let edges = wire_edges(session, &args[1])?;
        (
            edges[0].clone(),
            edges[1].clone(),
            real(session, &args[2])?,
            real(session, &args[3])?,
            Output::Wire,
        )
    };

    let (first, second, common) = orient_pair(&edge_a, &edge_b)?;
    let frame = plane_frame(&first.source, &second.source, common)?;
    let first_2d = to_profile_edge(&first, &frame)?;
    let second_2d = to_profile_edge(&second, &frame)?;
    let result = chamfer_profile_2d(&first_2d, &second_2d, distance1, distance2)
        .map_err(map_chamfer_error)?;

    let contact1_3d = frame.unproject_point(result.contact1);
    let contact2_3d = frame.unproject_point(result.contact2);
    let trim1 = trimmed_edge_body(&first, first.start_param, contact1_3d)?;
    let trim2 = trimmed_edge_body(&second, second.end_param, contact2_3d)?;
    let chamfer = line_edge_body(contact1_3d, contact2_3d)?;

    match output {
        Output::Edges(name1, name2) => {
            session.set_shape(&name1, trim1);
            session.set_shape(&name2, trim2);
            session.set_shape(&result_name, chamfer);
        }
        Output::Wire => {
            let wire = combine_wire(&[trim1, chamfer, trim2])?;
            session.set_shape(&result_name, wire);
            session.mark_wire_shape(&result_name);
        }
    }
    Ok(String::new())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::{boptest, curves, shapes};

    fn args(words: &[&str]) -> Vec<String> {
        words.iter().map(|word| (*word).to_string()).collect()
    }

    fn add_line(session: &mut Session, curve: &str, edge: &str, values: &[&str]) {
        let mut line_args = vec![curve];
        line_args.extend_from_slice(values);
        curves::line(session, &args(&line_args)).unwrap();
        shapes::mkedge(session, &args(&[edge, curve, "0", "100"])).unwrap();
    }

    fn add_circle(session: &mut Session, curve: &str, edge: &str, values: &[&str]) {
        let mut circle_args = vec![curve];
        circle_args.extend_from_slice(values);
        curves::circle(session, &args(&circle_args)).unwrap();
        shapes::mkedge(
            session,
            &args(&[edge, curve, "0", "3.14159265358979323846"]),
        )
        .unwrap();
    }

    fn length(session: &Session, name: &str) -> f64 {
        let body = session.shape(name).unwrap();
        crate::props::length_of(&body).unwrap()
    }

    fn approx(actual: f64, expected: f64, tolerance: f64) {
        assert!(
            (actual - expected).abs() <= tolerance,
            "length {actual} expected {expected}"
        );
    }

    fn quarter_circle() -> f64 {
        10.0 * std::f64::consts::FRAC_PI_2
    }

    #[test]
    fn edge_pair_fillet_trims_both_neighbours() {
        let mut session = Session::new();
        add_line(&mut session, "l1", "e1", &["0", "0", "0", "1", "0", "0"]);
        add_line(&mut session, "l2", "e2", &["0", "0", "0", "0", "1", "0"]);
        fillet2d(&mut session, &args(&["r", "e1", "e2", "10"])).unwrap();
        approx(length(&session, "r"), quarter_circle(), 1.0e-9);
        approx(length(&session, "e1"), 90.0, 1.0e-9);
        approx(length(&session, "e2"), 90.0, 1.0e-9);
    }

    #[test]
    fn wire_fillet_matches_the_reference_cases() {
        // A2: two perpendicular lines.
        let mut session = Session::new();
        add_line(&mut session, "l1", "e1", &["100", "0", "0", "-1", "0", "0"]);
        add_line(&mut session, "l2", "e2", &["0", "0", "0", "0", "1", "0"]);
        boptest::wire(&mut session, &args(&["w", "e1", "e2"])).unwrap();
        fillet2d(&mut session, &args(&["r", "w", "10"])).unwrap();
        approx(length(&session, "r"), 195.70796326794897, 1.0e-7);

        // A3: a line and a semicircle.
        let mut session = Session::new();
        add_line(&mut session, "l1", "e1", &["200", "0", "0", "-1", "0", "0"]);
        add_circle(
            &mut session,
            "c2",
            "e2",
            &["50", "0", "0", "0", "0", "1", "50"],
        );
        boptest::wire(&mut session, &args(&["w", "e1", "e2"])).unwrap();
        fillet2d(&mut session, &args(&["r", "w", "10"])).unwrap();
        approx(length(&session, "r"), 253.580, 2.0e-3);

        // A4: the semicircle then the line.
        let mut session = Session::new();
        add_circle(
            &mut session,
            "c1",
            "e1",
            &["50", "0", "0", "0", "0", "1", "50"],
        );
        add_line(&mut session, "l2", "e2", &["0", "0", "0", "-1", "0", "0"]);
        boptest::wire(&mut session, &args(&["w", "e1", "e2"])).unwrap();
        fillet2d(&mut session, &args(&["r", "w", "10"])).unwrap();
        approx(length(&session, "r"), 253.580, 2.0e-3);

        // A5: two externally tangent semicircles.
        let mut session = Session::new();
        add_circle(
            &mut session,
            "c1",
            "e1",
            &["150", "0", "0", "0", "0", "1", "50"],
        );
        add_circle(
            &mut session,
            "c2",
            "e2",
            &["50", "0", "0", "0", "0", "1", "50"],
        );
        boptest::wire(&mut session, &args(&["w", "e1", "e2"])).unwrap();
        fillet2d(&mut session, &args(&["r", "w", "10"])).unwrap();
        approx(length(&session, "r"), 275.293, 2.0e-3);
    }

    #[test]
    fn edge_pair_fillet_accepts_any_endpoint_orientation() {
        // A6..A9 all describe the same corner with different edge directions.
        for (values1, values2) in [
            (
                ["0", "0", "0", "1", "0", "0"],
                ["0", "0", "0", "0", "1", "0"],
            ),
            (
                ["100", "0", "0", "-1", "0", "0"],
                ["0", "0", "0", "0", "1", "0"],
            ),
            (
                ["100", "0", "0", "-1", "0", "0"],
                ["0", "100", "0", "0", "-1", "0"],
            ),
            (
                ["0", "0", "0", "1", "0", "0"],
                ["0", "100", "0", "0", "-1", "0"],
            ),
        ] {
            let mut session = Session::new();
            add_line(&mut session, "l1", "e1", &values1);
            add_line(&mut session, "l2", "e2", &values2);
            fillet2d(&mut session, &args(&["r", "e1", "e2", "10"])).unwrap();
            approx(length(&session, "r"), quarter_circle(), 1.0e-9);
        }
    }

    #[test]
    fn fillet_works_off_the_origin_plane() {
        let mut session = Session::new();
        add_line(&mut session, "l1", "e1", &["0", "0", "5", "1", "0", "0"]);
        add_line(&mut session, "l2", "e2", &["0", "0", "5", "0", "1", "0"]);
        boptest::wire(&mut session, &args(&["w", "e1", "e2"])).unwrap();
        fillet2d(&mut session, &args(&["r", "w", "10"])).unwrap();
        approx(length(&session, "r"), 195.70796326794897, 1.0e-7);
    }

    #[test]
    fn chamfer_edge_pair_and_wire_match_the_reference_cases() {
        let mut session = Session::new();
        add_line(&mut session, "l1", "e1", &["0", "0", "0", "1", "0", "0"]);
        add_line(&mut session, "l2", "e2", &["0", "0", "0", "0", "1", "0"]);
        chamfer2d(&mut session, &args(&["r", "e1", "e2", "10", "20"])).unwrap();
        let expected = 500.0_f64.sqrt();
        approx(length(&session, "r"), expected, 1.0e-9);
        approx(length(&session, "e1"), 90.0, 1.0e-9);
        approx(length(&session, "e2"), 80.0, 1.0e-9);

        let mut session = Session::new();
        add_line(&mut session, "l1", "e1", &["100", "0", "0", "-1", "0", "0"]);
        add_line(&mut session, "l2", "e2", &["0", "0", "0", "0", "1", "0"]);
        boptest::wire(&mut session, &args(&["w", "e1", "e2"])).unwrap();
        chamfer2d(&mut session, &args(&["r", "w", "10", "20"])).unwrap();
        approx(length(&session, "r"), 90.0 + expected + 80.0, 1.0e-9);
    }

    #[test]
    fn non_coplanar_edges_and_bad_arity_are_rejected() {
        let mut session = Session::new();
        add_circle(
            &mut session,
            "c1",
            "e1",
            &["50", "0", "0", "0", "0", "1", "50"],
        );
        add_line(&mut session, "l1", "e2", &["100", "0", "0", "0", "0", "1"]);
        assert_eq!(
            fillet2d(&mut session, &args(&["r", "e1", "e2", "10"])).unwrap_err(),
            "Error: the edges are located not in a plane."
        );
        assert!(fillet2d(&mut session, &args(&["r", "e1", "10"])).is_err());
        assert!(fillet2d(&mut session, &args(&["r"])).is_err());
        assert!(chamfer2d(&mut session, &args(&["r", "e1"])).is_err());
    }
}
