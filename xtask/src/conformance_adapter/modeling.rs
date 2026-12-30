//! The adapter's modeling commands: the extrusion constructor, edge blends
//! (fillet and the chamfers), and the solid offset and shell.
//!
//! The protocol names edges and faces by points on them; [`named_edges`]
//! and [`named_faces`] turn the points into the kernel's ids through the
//! `ocad_topoalgo` naming lookups, refusing a point that lies on nothing as
//! an invalid request (the suite's "rejects point on no edge" cases).

use super::*;

use nalgebra::{Point2, Vector4};
use ocad_brep::Curve3;
use ocad_geom::{BSplineCurve, Circle2, Curve2, Line2, Plane, TrimmedCurve2};
use ocad_modeling::{
    BlendError, ChamferRequest, ChamferSpec, ExtrudeOptions, OffsetError, OffsetJoin,
    OffsetOptions, OperationError, Profile, ShellOptions, ThickenSide,
};

/// How far a point may lie from the edge or face it names, mm. The suite
/// places its points on the entity; a point it means to name nothing lies
/// at least a millimetre from every edge.
const NAMING_REACH: f64 = 1.0e-4;

/// The edges the points lie on, each once, in the order first named.
fn named_edges(body: &Body, points: &[[f64; 3]]) -> Result<Vec<EdgeId>, Refusal> {
    let mut edges = Vec::with_capacity(points.len());
    for point in points {
        let at = Point3::from(*point);
        let edge = ocad_topoalgo::edge_at(body, at, NAMING_REACH)
            .map_err(query_refusal)?
            .ok_or_else(|| Refusal::invalid(format!("no edge passes through {point:?}")))?;
        if !edges.contains(&edge) {
            edges.push(edge);
        }
    }
    Ok(edges)
}

/// The faces the points lie on, each once, in the order first named.
fn named_faces(body: &Body, points: &[[f64; 3]], t: &Tolerances) -> Result<Vec<FaceId>, Refusal> {
    let mut faces = Vec::with_capacity(points.len());
    for point in points {
        let face = named_face(body, *point, t)?;
        if !faces.contains(&face) {
            faces.push(face);
        }
    }
    Ok(faces)
}

fn named_face(body: &Body, point: [f64; 3], t: &Tolerances) -> Result<FaceId, Refusal> {
    ocad_topoalgo::face_at(body, Point3::from(point), NAMING_REACH, t)
        .map_err(query_refusal)?
        .ok_or_else(|| Refusal::invalid(format!("no face holds {point:?}")))
}

fn blend_refusal(error: BlendError) -> Refusal {
    match error {
        BlendError::InvalidInput(reason) => Refusal::invalid(reason),
        BlendError::Unsupported(reason) => Refusal::unsupported(reason),
        other => Refusal::failed(other.to_string()),
    }
}

fn offset_refusal(error: OffsetError) -> Refusal {
    match error {
        OffsetError::InvalidInput { .. }
        | OffsetError::NoCavity { .. }
        | OffsetError::NoMaterial { .. } => Refusal::invalid(error.to_string()),
        OffsetError::UnsupportedGeometry { .. } => Refusal::unsupported(error.to_string()),
        other => Refusal::failed(other.to_string()),
    }
}

fn operation_refusal(error: OperationError) -> Refusal {
    match error {
        OperationError::InvalidInput { reason } => Refusal::invalid(reason),
        OperationError::UnsupportedGeometry { reason } => Refusal::unsupported(reason),
        OperationError::NotImplemented { operation } => {
            Refusal::unsupported(format!("{operation} is not implemented"))
        }
    }
}

fn point2(value: &Value, what: &str) -> Result<Point2<f64>, Refusal> {
    let pair = value
        .as_array()
        .filter(|pair| pair.len() == 2)
        .ok_or_else(|| Refusal::invalid(format!("{what} is not a point of two numbers")))?;
    let x = pair[0].as_f64();
    let y = pair[1].as_f64();
    match (x, y) {
        (Some(x), Some(y)) if x.is_finite() && y.is_finite() => Ok(Point2::new(x, y)),
        _ => Err(Refusal::invalid(format!(
            "{what} is not a point of two finite numbers"
        ))),
    }
}

fn arc_number(arc: &Value, key: &str) -> Result<f64, Refusal> {
    arc.get(key)
        .and_then(Value::as_f64)
        .filter(|value| value.is_finite())
        .ok_or_else(|| Refusal::invalid(format!("arc `{key}` is not a finite number")))
}

/// The two ends of a segment and the corner between them.
fn legs(segment: &Value) -> Result<[Point2<f64>; 3], Refusal> {
    let at = |key: &str| point2(segment.get(key).unwrap_or(&Value::Null), key);
    Ok([at("a")?, at("apex")?, at("b")?])
}

/// A rational Bézier curve over points and their weights.
fn bezier(controls: &[(Point2<f64>, f64)]) -> Result<Curve2, Refusal> {
    let degree = controls.len() - 1;
    let mut knots = vec![0.0; degree + 1];
    knots.extend(vec![1.0; degree + 1]);
    let controls = controls
        .iter()
        .map(|(p, w)| Vector4::new(p.x, p.y, 0.0, *w));
    BSplineCurve::try_new(degree, knots, controls.collect())
        .map(Curve2::Spline)
        .map_err(|_| Refusal::invalid("a segment's weights make no curve"))
}

/// The product of two polynomials in Bernstein form.
fn bernstein_product(a: &[f64], b: &[f64]) -> Vec<f64> {
    let choose = |n: usize, k: usize| (0..k).fold(1.0, |c, i| c * (n - i) as f64 / (i + 1) as f64);
    let (m, n) = (a.len() - 1, b.len() - 1);
    let mut product = vec![0.0; m + n + 1];
    for (i, x) in a.iter().enumerate() {
        for (j, y) in b.iter().enumerate() {
            product[i + j] += x * y * choose(m, i) * choose(n, j) / choose(m + n, i + j);
        }
    }
    product
}

/// A blend section, over the common denominator of its two legs' shares.
fn blend_section(section: &Value) -> Result<Curve2, Refusal> {
    let [a, apex, b] = legs(section)?;
    let w = arc_number(section, "w")?;
    let order = section
        .get("order")
        .and_then(Value::as_u64)
        .and_then(|n| usize::try_from(n).ok())
        .filter(|n| (1..=8).contains(n))
        .ok_or_else(|| Refusal::unsupported("a blend section of this order"))?;
    let rest = 1.0 - w;
    let mut first = vec![0.0; order + 2];
    first[0] = 1.0;
    let last: Vec<f64> = first.iter().rev().copied().collect();
    let both: Vec<f64> = first.iter().zip(&last).map(|(a, b)| a + b).collect();
    let (d1, d2) = ([rest, 1.0], [1.0, rest]);
    let weights = bernstein_product(&bernstein_product(&both, &d1), &d2);
    let toward_a = bernstein_product(&bernstein_product(&first, &[rest, 0.0]), &d2);
    let toward_b = bernstein_product(&bernstein_product(&last, &[0.0, rest]), &d1);
    let controls: Vec<_> = (0..weights.len())
        .map(|k| {
            let arm = (a - apex) * toward_a[k] + (b - apex) * toward_b[k];
            (apex + arm / weights[k], weights[k])
        })
        .collect();
    bezier(&controls)
}

/// One period of a periodic spline as a clamped one.
fn periodic_spline(spline: &Value) -> Result<Curve2, Refusal> {
    let malformed = |what: &str| Refusal::invalid(format!("a spline's {what}"));
    let list = |key: &str| {
        spline
            .get(key)
            .and_then(Value::as_array)
            .ok_or_else(|| malformed(&format!("`{key}` is not a list")))
    };
    let degree = spline
        .get("degree")
        .and_then(Value::as_u64)
        .and_then(|n| usize::try_from(n).ok())
        .filter(|&n| n >= 1)
        .ok_or_else(|| malformed("degree is not a positive integer"))?;
    let mut knots = list("knots")?
        .iter()
        .map(|k| k.as_f64().ok_or_else(|| malformed("knot is not a number")))
        .collect::<Result<Vec<_>, _>>()?;
    let mut controls = list("ctrl")?
        .iter()
        .map(|p| point2(p, "a spline's control point"))
        .collect::<Result<Vec<_>, _>>()?;
    if controls.len() < 2 * degree
        || knots.len() != controls.len() + degree + 1
        || knots.windows(2).any(|k| k[0] > k[1])
    {
        return Err(malformed("knots do not fit its control points"));
    }
    let (from, to) = (knots[degree], knots[controls.len()]);
    for end in [from, to] {
        let held = knots.iter().filter(|&&k| k == end).count();
        for _ in held..degree {
            insert_knot(degree, &mut knots, &mut controls, end);
        }
    }
    let first = knots.partition_point(|&k| k <= from);
    let last = knots.partition_point(|&k| k < to);
    // The control a full end knot sits on, and the inner knots between.
    let mut period = vec![from; degree + 1];
    period.extend(&knots[first..last]);
    period.extend(vec![to; degree + 1]);
    let start = first - degree - 1;
    let count = period.len() - degree - 1;
    let controls = controls[start..start + count]
        .iter()
        .map(|p| Vector4::new(p.x, p.y, 0.0, 1.0))
        .collect();
    BSplineCurve::try_new(degree, period, controls)
        .map(Curve2::Spline)
        .map_err(|_| malformed("knots make no curve"))
}

/// Adds `knot` once more without moving the curve (Boehm).
fn insert_knot(degree: usize, knots: &mut Vec<f64>, controls: &mut Vec<Point2<f64>>, knot: f64) {
    let span = knots.partition_point(|&k| k <= knot) - 1;
    let mut next = Vec::with_capacity(controls.len() + 1);
    for i in 0..=controls.len() {
        next.push(if i + degree <= span {
            controls[i]
        } else if i > span || i == controls.len() {
            controls[i - 1]
        } else {
            let f = (knot - knots[i]) / (knots[i + degree] - knots[i]);
            controls[i - 1] + (controls[i] - controls[i - 1]) * f
        });
    }
    knots.insert(span + 1, knot);
    *controls = next;
}

/// One wire profile segment as a trimmed 2D carrier.
fn profile_segment(segment: &Value) -> Result<Curve2, Refusal> {
    if let Some(ends) = segment.get("line") {
        let ends = ends
            .as_array()
            .filter(|ends| ends.len() == 2)
            .ok_or_else(|| Refusal::invalid("a line segment is not two points"))?;
        let a = point2(&ends[0], "a line's start")?;
        let b = point2(&ends[1], "a line's end")?;
        let length = (b - a).norm();
        let line = Line2::try_new(a, b - a)
            .map_err(|_| Refusal::invalid("a line segment has no length"))?;
        return Ok(Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Line(line),
            u1: 0.0,
            u2: length,
            sense: true,
        })));
    }
    if let Some(arc) = segment.get("arc") {
        let center = point2(arc.get("center").unwrap_or(&Value::Null), "an arc's centre")?;
        let radius = arc_number(arc, "radius")?;
        let start = arc_number(arc, "start")?;
        let sweep = arc_number(arc, "sweep")?;
        let circle = Circle2::try_new(center, nalgebra::Vector2::x(), None, radius)
            .map_err(|_| Refusal::invalid("an arc's radius is not positive"))?;
        let (u1, u2, sense) = if sweep > 0.0 {
            (start, start + sweep, true)
        } else {
            (start + sweep, start, false)
        };
        return Ok(Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Circle(circle),
            u1,
            u2,
            sense,
        })));
    }
    if let Some(spline) = segment.get("spline") {
        return periodic_spline(spline);
    }
    if let Some(conic) = segment.get("conic") {
        let [a, apex, b] = legs(conic)?;
        let w = arc_number(conic, "w")?;
        return bezier(&[(a, 1.0), (apex, w), (b, 1.0)]);
    }
    if let Some(section) = segment.get("gn") {
        return blend_section(section);
    }
    Err(Refusal::invalid(format!(
        "{segment} is not a profile segment"
    )))
}

/// The wire `profile` on the frame's xy plane.
fn profile_field(request: &Value, frame: &Frame) -> Result<Profile, Refusal> {
    profile_on(request, frame, frame.y)
}

/// The request's `profile` drawn on the plane of the frame's x and `up`.
fn profile_on(request: &Value, frame: &Frame, up: Vector3<f64>) -> Result<Profile, Refusal> {
    let loops = request
        .get("profile")
        .and_then(Value::as_array)
        .ok_or_else(|| Refusal::invalid("`profile` is not a list of loops"))?;
    let loops = loops
        .iter()
        .map(|segments| {
            segments
                .as_array()
                .ok_or_else(|| Refusal::invalid("a profile loop is not a list of segments"))?
                .iter()
                .map(profile_segment)
                .collect::<Result<Vec<_>, _>>()
        })
        .collect::<Result<Vec<_>, _>>()?;
    let plane = Plane::try_new(Point3::from(frame.origin), frame.x, up)
        .map_err(|_| Refusal::invalid("the frame's axes span no plane"))?;
    Ok(Profile::new(plane, loops))
}

pub(super) fn cmd_revolve(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let frame = parse_frame(request)?;
        let angle = number_field(request, "angle")?;
        if angle.is_nan() || angle <= 0.0 || angle > std::f64::consts::TAU * (1.0 + 1.0e-12) {
            return Err(Refusal::invalid("revolve requires 0 < angle ≤ 2π"));
        }
        // The profile's first coordinate runs out along x, its second along
        // z; the turn is right-handed about z, from x toward y, which on a
        // mirrored frame is the right-handed turn about x × y.
        let profile = profile_on(request, &frame, frame.z)?;
        ocad_modeling::revolve(
            &profile,
            Point3::from(frame.origin),
            frame.x.cross(&frame.y),
            angle.min(std::f64::consts::TAU),
            &adapter.tolerances,
        )
        .map_err(operation_refusal)
    })
}

pub(super) fn cmd_screw(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let frame = parse_frame(request)?;
        let rise = number_field(request, "rise")?;
        let angle = number_field(request, "angle")?;
        let profile = profile_on(request, &frame, frame.z)?;
        // A mirrored frame turns the other way about its z, and so rises the
        // other way along the right-handed axis.
        let axis = frame.x.cross(&frame.y);
        let rise = rise * axis.dot(&frame.z).signum();
        let hub = Point3::from(frame.origin);
        ocad_modeling::screw(&profile, hub, axis, rise, angle, &adapter.tolerances)
            .map_err(operation_refusal)
    })
}

pub(super) fn cmd_extrude(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let frame = parse_frame(request)?;
        let height = number_field(request, "height")?;
        if height.is_nan() || height <= 0.0 {
            return Err(Refusal::invalid("extrude requires a positive height"));
        }
        let profile = profile_field(request, &frame)?;
        ocad_modeling::extrude(
            &profile,
            frame.z,
            height,
            &ExtrudeOptions::default(),
            &adapter.tolerances,
        )
        .map_err(operation_refusal)
    })
}

/// Runs a command that makes a solid from the request and stores it.
fn making(
    adapter: &mut Adapter,
    request: &Value,
    make: impl FnOnce(&Adapter, &Value) -> Result<Body, Refusal>,
) -> Reply {
    match make(adapter, request) {
        Ok(body) => Reply::ok(adapter.store(body)),
        Err(refusal) => Reply::err(refusal),
    }
}

pub(super) fn cmd_fillet(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let body = adapter.solid(request, "s")?;
        let radius = number_field(request, "radius")?;
        let edges = named_edges(&body, &vec3_list(request, "edges")?)?;
        ocad_modeling::fillet(&body, &edges, radius, &adapter.tolerances).map_err(blend_refusal)
    })
}

pub(super) fn cmd_fillet_radii(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let body = adapter.solid(request, "s")?;
        let points = vec3_list(request, "edges")?;
        let radii = request
            .get("radii")
            .and_then(Value::as_array)
            .and_then(|list| list.iter().map(Value::as_f64).collect::<Option<Vec<_>>>())
            .ok_or_else(|| Refusal::invalid("`radii` is not a list of numbers"))?;
        if radii.len() != points.len() {
            return Err(Refusal::invalid("each edge needs one radius"));
        }
        let mut edges = Vec::with_capacity(points.len());
        for point in points {
            edges.extend(named_edges(&body, &[point])?);
        }
        ocad_modeling::fillet_radii(&body, &edges, &radii, &adapter.tolerances)
            .map_err(blend_refusal)
    })
}

pub(super) fn cmd_fillet_faces(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let body = adapter.solid(request, "s")?;
        let a = named_face(&body, vec3_field(request, "face_a")?, &adapter.tolerances)?;
        let b = named_face(&body, vec3_field(request, "face_b")?, &adapter.tolerances)?;
        let radius = number_field(request, "radius")?;
        ocad_modeling::fillet_faces(&body, a, b, radius, &adapter.tolerances).map_err(blend_refusal)
    })
}

pub(super) fn cmd_full_round(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let body = adapter.solid(request, "s")?;
        let side_a = named_face(&body, vec3_field(request, "side_a")?, &adapter.tolerances)?;
        let middle = named_face(&body, vec3_field(request, "middle")?, &adapter.tolerances)?;
        let side_b = named_face(&body, vec3_field(request, "side_b")?, &adapter.tolerances)?;
        ocad_modeling::full_round(&body, side_a, middle, side_b, &adapter.tolerances)
            .map_err(blend_refusal)
    })
}

pub(super) fn cmd_fillet_conic(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let body = adapter.solid(request, "s")?;
        let setback = number_field(request, "setback")?;
        let rho = number_field(request, "rho")?;
        let edges = named_edges(&body, &vec3_list(request, "edges")?)?;
        ocad_modeling::fillet_conic(&body, &edges, setback, rho, &adapter.tolerances)
            .map_err(blend_refusal)
    })
}

pub(super) fn cmd_fillet_g2(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let body = adapter.solid(request, "s")?;
        let offset = number_field(request, "offset")?;
        let center = number_field(request, "center")?;
        let edges = named_edges(&body, &vec3_list(request, "edges")?)?;
        ocad_modeling::fillet_g2(&body, &edges, offset, center, &adapter.tolerances)
            .map_err(blend_refusal)
    })
}

pub(super) fn cmd_fillet_setback(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let body = adapter.solid(request, "s")?;
        let radius = number_field(request, "radius")?;
        let setback = number_field(request, "setback")?;
        let edges = named_edges(&body, &vec3_list(request, "edges")?)?;
        ocad_modeling::fillet_setback(&body, &edges, radius, setback, &adapter.tolerances)
            .map_err(blend_refusal)
    })
}

pub(super) fn cmd_fillet_setback_g2(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let body = adapter.solid(request, "s")?;
        let radius = number_field(request, "radius")?;
        let setback = number_field(request, "setback")?;
        let edges = named_edges(&body, &vec3_list(request, "edges")?)?;
        ocad_modeling::fillet_setback_g2(&body, &edges, radius, setback, &adapter.tolerances)
            .map_err(blend_refusal)
    })
}

pub(super) fn cmd_fillet_variable(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        if let Some(law) = request.get("law").filter(|law| !law.is_null())
            && law.as_str() != Some("linear")
        {
            return Err(Refusal::unsupported(format!("the radius law {law}")));
        }
        let body = adapter.solid(request, "s")?;
        let edges = named_edges(&body, &[vec3_field(request, "edge")?])?;
        let from = Point3::from(vec3_field(request, "from")?);
        let radii = (
            number_field(request, "r_from")?,
            number_field(request, "r_to")?,
        );
        ocad_modeling::fillet_variable(&body, edges[0], from, radii.0, radii.1, &adapter.tolerances)
            .map_err(blend_refusal)
    })
}

pub(super) fn cmd_chamfer(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let body = adapter.solid(request, "s")?;
        let distance = number_field(request, "distance")?;
        let edges = named_edges(&body, &vec3_list(request, "edges")?)?;
        ocad_modeling::chamfer(
            &body,
            &edges,
            ChamferSpec::Symmetric(distance),
            &adapter.tolerances,
        )
        .map_err(blend_refusal)
    })
}

pub(super) fn cmd_chamfer_distances(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let body = adapter.solid(request, "s")?;
        let points = vec3_list(request, "edges")?;
        let distances = request
            .get("distances")
            .and_then(Value::as_array)
            .ok_or_else(|| Refusal::invalid("`distances` is not a list"))?
            .iter()
            .map(|d| {
                d.as_f64()
                    .ok_or_else(|| Refusal::invalid("a distance is not a number"))
            })
            .collect::<Result<Vec<_>, _>>()?;
        if distances.len() != points.len() {
            return Err(Refusal::invalid(format!(
                "{} edges but {} distances",
                points.len(),
                distances.len()
            )));
        }
        let mut requests: Vec<ChamferRequest> = Vec::with_capacity(points.len());
        for (point, distance) in points.iter().zip(distances) {
            let edge = named_edges(&body, std::slice::from_ref(point))?[0];
            match requests.iter().find(|r| r.edge == edge) {
                Some(r) if r.spec != ChamferSpec::Symmetric(distance) => {
                    return Err(Refusal::invalid(
                        "one edge is named with two different distances",
                    ));
                }
                Some(_) => {}
                None => requests.push(ChamferRequest {
                    edge,
                    spec: ChamferSpec::Symmetric(distance),
                    face: None,
                }),
            }
        }
        ocad_modeling::chamfer_edges(&body, &requests, &adapter.tolerances).map_err(blend_refusal)
    })
}

pub(super) fn cmd_chamfer_two(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let body = adapter.solid(request, "s")?;
        let edge = named_edges(&body, &[vec3_field(request, "edge")?])?[0];
        let face = named_face(&body, vec3_field(request, "face")?, &adapter.tolerances)?;
        let d1 = number_field(request, "d1")?;
        let d2 = number_field(request, "d2")?;
        let joins = body
            .topo()
            .iter_face_edge_uses(face)
            .any(|use_| use_.edge == edge);
        if !joins {
            return Err(Refusal::invalid(
                "the face point is not on a face along the edge",
            ));
        }
        let requests = [ChamferRequest {
            edge,
            spec: ChamferSpec::TwoDistances(d1, d2),
            face: Some(face),
        }];
        ocad_modeling::chamfer_edges(&body, &requests, &adapter.tolerances).map_err(blend_refusal)
    })
}

/// The rolling-ball join: the protocol's offset is every point within the
/// distance of the solid, rounded round its convex edges and corners.
const ROUND: OffsetOptions = OffsetOptions {
    join: OffsetJoin::Round,
    certify: false,
};

pub(super) fn cmd_offset(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let body = adapter.solid(request, "s")?;
        let distance = number_field(request, "distance")?;
        if distance == 0.0 {
            // The points within no distance of the solid are the solid.
            return Ok(body);
        }
        ocad_modeling::offset_solid(&body, distance, &ROUND, &adapter.tolerances)
            .map_err(offset_refusal)
    })
}

/// The moved faces run on, or stop short, to meet the faces round them.
const EXTENDED: OffsetOptions = OffsetOptions {
    join: OffsetJoin::Sharp,
    certify: false,
};

/// The faces a request names, of which there must be one, and how far they
/// move, which must not be zero.
fn moved_faces(
    adapter: &Adapter,
    request: &Value,
    body: &Body,
    length: &str,
) -> Result<(Vec<FaceId>, f64), Refusal> {
    let distance = number_field(request, length)?;
    let faces = named_faces(body, &vec3_list(request, "faces")?, &adapter.tolerances)?;
    if distance == 0.0 {
        return Err(Refusal::invalid(format!("{length} is zero")));
    }
    if faces.is_empty() {
        return Err(Refusal::invalid("no face is named"));
    }
    Ok((faces, distance))
}

pub(super) fn cmd_offset_faces(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let body = adapter.solid(request, "s")?;
        let (faces, distance) = moved_faces(adapter, request, &body, "distance")?;
        let moves = faces.into_iter().map(|face| (face, distance)).collect();
        ocad_modeling::offset_per_face(&body, &moves, &EXTENDED, &adapter.tolerances)
            .map_err(offset_refusal)
    })
}

pub(super) fn cmd_delete_faces(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let body = adapter.solid(request, "s")?;
        let faces = named_faces(&body, &vec3_list(request, "faces")?, &adapter.tolerances)?;
        ocad_modeling::delete_faces(&body, &faces, &adapter.tolerances).map_err(operation_refusal)
    })
}

pub(super) fn cmd_move_faces(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let body = adapter.solid(request, "s")?;
        let faces = named_faces(&body, &vec3_list(request, "faces")?, &adapter.tolerances)?;
        let (rotation, translation) = placement_field(request, "matrix")?;
        let stretch = (rotation.transpose() * rotation - Matrix3::identity()).norm();
        if stretch > SIMILARITY_TOLERANCE || rotation.determinant() < 0.0 {
            return Err(Refusal::invalid("`matrix` does not turn and shift only"));
        }
        let by = Rigid3::new(rotation, translation);
        ocad_modeling::move_faces(&body, &faces, &by, &adapter.tolerances)
            .map_err(operation_refusal)
    })
}

pub(super) fn cmd_draft(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let body = adapter.solid(request, "s")?;
        let faces = named_faces(&body, &vec3_list(request, "faces")?, &adapter.tolerances)?;
        ocad_modeling::draft(
            &body,
            &faces,
            Point3::from(vec3_field(request, "origin")?),
            Vector3::from(vec3_field(request, "pull")?),
            number_field(request, "angle")?,
            &adapter.tolerances,
        )
        .map_err(operation_refusal)
    })
}

pub(super) fn cmd_thicken(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let body = adapter.solid(request, "s")?;
        let (faces, thickness) = moved_faces(adapter, request, &body, "thickness")?;
        let side = if thickness > 0.0 {
            ThickenSide::Along
        } else {
            ThickenSide::Against
        };
        ocad_modeling::thicken(
            &body,
            &faces,
            thickness.abs(),
            side,
            &EXTENDED,
            &adapter.tolerances,
        )
        .map_err(offset_refusal)
    })
}

pub(super) fn cmd_shell(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let body = adapter.solid(request, "s")?;
        let thickness = number_field(request, "thickness")?;
        let open = named_faces(&body, &vec3_list(request, "open")?, &adapter.tolerances)?;
        // The moved faces run on to meet each other, so the cavity keeps a
        // sharp corner inside each concave edge.
        let options = ShellOptions::default();
        ocad_modeling::shell(&body, &open, thickness, &options, &adapter.tolerances)
            .map_err(offset_refusal)
    })
}

/// The wire profile under `key`, drawn on the frame's xy plane at `lift`.
fn section_at(value: Option<&Value>, frame: &Frame, lift: f64) -> Result<Profile, Refusal> {
    let mut raised = frame.clone();
    raised.origin += frame.z * lift;
    profile_field(&json!({ "profile": value }), &raised)
}

pub(super) fn cmd_loft(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let frame = parse_frame(request)?;
        let positive = |key: &str| {
            number_field(request, key).and_then(|n| match n > 0.0 && n.is_finite() {
                true => Ok(n),
                false => Err(Refusal::invalid(format!("loft requires a positive {key}"))),
            })
        };
        positive("scale")?;
        let height = positive("height")?;
        let sections = [
            section_at(request.get("profile"), &frame, 0.0)?,
            section_at(request.get("top"), &frame, height)?,
        ];
        if sections[0].loops.len() != 1 {
            return Err(Refusal::invalid("loft takes a profile of one loop"));
        }
        let options = ocad_modeling::LoftOptions { ruled: true };
        ocad_modeling::loft(&sections, &options, &adapter.tolerances).map_err(operation_refusal)
    })
}

pub(super) fn cmd_loft_through(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let frame = parse_frame(request)?;
        let heights = numbers(request.get("heights"), "heights")?;
        let profiles = request
            .get("profiles")
            .and_then(Value::as_array)
            .filter(|profiles| profiles.len() == heights.len())
            .ok_or_else(|| Refusal::invalid("loft_through takes a profile for each height"))?;
        if !heights.windows(2).all(|h| h[0] < h[1]) {
            return Err(Refusal::invalid("loft_through takes rising heights"));
        }
        let sections = (profiles.iter().zip(&heights))
            .map(|(profile, &height)| section_at(Some(profile), &frame, height))
            .collect::<Result<Vec<_>, _>>()?;
        let options = ocad_modeling::LoftOptions { ruled: false };
        ocad_modeling::loft(&sections, &options, &adapter.tolerances).map_err(operation_refusal)
    })
}

/// The path's lines and arcs, each arc bending toward the frame's x at it.
fn path_curves(request: &Value, frame: &Frame) -> Result<Vec<Curve3>, Refusal> {
    let segments = request
        .get("path")
        .and_then(Value::as_array)
        .ok_or_else(|| Refusal::invalid("`path` is not a list of segments"))?;
    let (mut at, mut x, mut z) = (Point3::from(frame.origin), frame.x, frame.z);
    let mut curves = Vec::with_capacity(segments.len());
    let bad = || Refusal::invalid("a path segment's sizes must be positive");
    for segment in segments {
        let (basis, reach) = if let Some(length) = segment.get("line") {
            let length = length.as_f64().filter(|l| *l > 0.0).ok_or_else(bad)?;
            let line = ocad_geom::Line3::try_new(at, z).map_err(|_| bad())?;
            at += z * length;
            (Curve3::Line(line), length)
        } else {
            let arc = segment
                .get("arc")
                .ok_or_else(|| Refusal::invalid("a path segment is a `line` or an `arc`"))?;
            let size = |key: &str| {
                let n = arc.get(key).and_then(Value::as_f64);
                n.filter(|n| *n > 0.0).ok_or_else(bad)
            };
            let (radius, angle) = (size("radius")?, size("angle")?);
            let hub = at + x * radius;
            let circle = ocad_geom::Circle3::try_new(hub, -x, z, radius).map_err(|_| bad())?;
            let (sin, cos) = angle.sin_cos();
            at = hub + (z * sin - x * cos) * radius;
            (x, z) = (x * cos - z * sin, z * cos + x * sin);
            (Curve3::Circle(circle), angle)
        };
        curves.push(Curve3::Trimmed(Box::new(ocad_brep::TrimmedCurve3 {
            basis,
            u1: 0.0,
            u2: reach,
            sense: true,
        })));
    }
    Ok(curves)
}

pub(super) fn cmd_sweep(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let frame = parse_frame(request)?;
        let profile = profile_field(request, &frame)?;
        let path = path_curves(request, &frame)?;
        let options = ocad_modeling::SweepOptions::default();
        ocad_modeling::sweep(&profile, &path, &options, &adapter.tolerances)
            .map_err(operation_refusal)
    })
}

pub(super) fn cmd_sweep_path(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let frame = parse_frame(request)?;
        let profile = profile_field(request, &frame)?;
        let path = request
            .get("path")
            .ok_or_else(|| Refusal::invalid("sweep_path takes a `path`"))?;
        let degree = number_field(path, "degree")? as usize;
        let knots = numbers(path.get("knots"), "knots")?;
        let poles = path
            .get("ctrl")
            .and_then(Value::as_array)
            .ok_or_else(|| Refusal::invalid("the path has no control points"))?
            .iter()
            .map(|point| match numbers(Some(point), "ctrl")?[..] {
                [x, y, z] => {
                    let p = Point3::from(frame.origin) + frame.x * x + frame.y * y + frame.z * z;
                    Ok(p.coords.push(1.0))
                }
                _ => Err(Refusal::invalid("a control point is not three numbers")),
            })
            .collect::<Result<Vec<_>, _>>()?;
        let curve = ocad_geom::BSplineCurve::try_new(degree, knots, poles)
            .map_err(|_| Refusal::invalid("the path makes no spline"))?;
        // From x toward y is left-handed about a mirrored frame's z.
        let twist = number_field(request, "twist")?;
        let options = ocad_modeling::SweepOptions {
            twist: twist * frame.x.cross(&frame.y).dot(&frame.z).signum(),
        };
        let path = [Curve3::Spline(curve)];
        ocad_modeling::sweep(&profile, &path, &options, &adapter.tolerances)
            .map_err(operation_refusal)
    })
}

/// A list of numbers under `key`.
fn numbers(value: Option<&Value>, key: &str) -> Result<Vec<f64>, Refusal> {
    let list = value.and_then(Value::as_array);
    list.and_then(|list| list.iter().map(Value::as_f64).collect())
        .ok_or_else(|| Refusal::invalid(format!("`{key}` is not a list of numbers")))
}

pub(super) fn cmd_slab(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let frame = parse_frame(request)?;
        let size = numbers(request.get("size"), "size")?;
        let [a, b] = size[..] else {
            return Err(Refusal::invalid("`size` is not two lengths"));
        };
        let knots_u = numbers(request.get("knots_u"), "knots_u")?;
        let knots_v = numbers(request.get("knots_v"), "knots_v")?;
        let heights = request
            .get("heights")
            .and_then(Value::as_array)
            .ok_or_else(|| Refusal::invalid("`heights` is not a grid"))?
            .iter()
            .map(|row| numbers(Some(row), "heights"))
            .collect::<Result<Vec<_>, _>>()?;
        let base = Plane::try_new(Point3::from(frame.origin), frame.x, frame.y)
            .map_err(|_| Refusal::invalid("the frame's axes span no plane"))?;
        ocad_modeling::height_field_block(
            &base,
            [a, b],
            [&knots_u, &knots_v],
            &heights,
            &adapter.tolerances,
        )
        .map_err(operation_refusal)
    })
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn frame() -> Value {
        json!({"origin": [1.0, 2.0, 3.0], "x": [0.0, 1.0, 0.0], "y": [-1.0, 0.0, 0.0],
               "z": [0.0, 0.0, 1.0]})
    }

    fn ok(adapter: &mut Adapter, request: Value) -> Value {
        match adapter.dispatch(&request) {
            Reply::Ok(value) => value,
            other => panic!("{request}: expected ok, got {other:?}"),
        }
    }

    fn refused(adapter: &mut Adapter, request: Value) -> RefusalKind {
        match adapter.dispatch(&request) {
            Reply::Err(refusal) => refusal.kind,
            other => panic!("{request}: expected a refusal, got {other:?}"),
        }
    }

    fn volume(adapter: &mut Adapter, s: &Value) -> f64 {
        ok(adapter, json!({"cmd": "volume", "s": s}))
            .as_f64()
            .unwrap()
    }

    fn valid(adapter: &mut Adapter, s: &Value) {
        assert_eq!(
            ok(adapter, json!({"cmd": "check", "s": s})),
            json!([]),
            "solid {s}"
        );
    }

    fn close(got: f64, want: f64) {
        assert!(
            (got - want).abs() < 1e-7 * want.max(1.0),
            "got {got}, want {want}"
        );
    }

    #[test]
    fn extruded_profiles_with_arcs_and_holes_are_valid_prisms() {
        let mut adapter = Adapter::new();
        // An L with a concave quarter-round at its inside corner and a
        // round hole, drawn in a frame turned a quarter about z.
        let profile = json!([
            [{"line": [[0.0, 0.0], [4.0, 0.0]]}, {"line": [[4.0, 0.0], [4.0, 1.0]]},
             {"line": [[4.0, 1.0], [2.0, 1.0]]},
             {"arc": {"center": [2.0, 2.0], "radius": 1.0, "start": -PI / 2.0, "sweep": -PI / 2.0}},
             {"line": [[1.0, 2.0], [1.0, 3.0]]}, {"line": [[1.0, 3.0], [0.0, 3.0]]},
             {"line": [[0.0, 3.0], [0.0, 0.0]]}],
            [{"arc": {"center": [0.5, 0.5], "radius": 0.25, "start": 0.0, "sweep": -2.0 * PI}}]
        ]);
        let s = ok(
            &mut adapter,
            json!({"cmd": "extrude", "frame": frame(), "profile": profile, "height": 2.0}),
        );
        valid(&mut adapter, &s);
        let area = 4.0 + 2.0 + (1.0 - PI / 4.0) - PI / 16.0;
        close(volume(&mut adapter, &s), area * 2.0);
        let bounds = ok(&mut adapter, json!({"cmd": "bounding_box", "s": s}));
        assert_eq!(bounds, json!([[-2.0, 2.0, 3.0], [1.0, 6.0, 5.0]]));
        for request in [
            json!({"cmd": "extrude", "frame": frame(), "profile": [[{"line": [[0.0, 0.0], [1.0, 0.0]]},
                {"line": [[1.0, 0.0], [1.0, 1.0]]}, {"line": [[1.0, 1.0], [0.0, 0.0]]}]], "height": 0.0}),
            json!({"cmd": "extrude", "frame": frame(), "profile": [[{"line": [[0.0, 0.0], [1.0, 0.0]]},
                {"line": [[1.0, 0.0], [1.0, 1.0]]}]], "height": 1.0}),
        ] {
            assert_eq!(refused(&mut adapter, request), RefusalKind::Invalid);
        }
        // A spline with no controls is no curve.
        let spline = json!({"cmd": "extrude", "frame": frame(), "height": 1.0,
            "profile": [[{"spline": {"degree": 3, "knots": [], "ctrl": []}}]]});
        assert_eq!(refused(&mut adapter, spline), RefusalKind::Invalid);
    }

    /// The protocol's lathe: the example ring, a ball from a half disc and
    /// its axis, the same ring about the world x axis and turned half way,
    /// each a valid solid of the Pappus volume; a profile across the axis is
    /// invalid.
    #[test]
    fn revolved_profiles_are_valid_solids_of_revolution() {
        let mut adapter = Adapter::new();
        let ring = json!([[{"line": [[5.0, 0.0], [8.0, 0.0]]}, {"line": [[8.0, 0.0], [8.0, 4.0]]},
            {"line": [[8.0, 4.0], [5.0, 4.0]]}, {"line": [[5.0, 4.0], [5.0, 0.0]]}]]);
        let s = ok(
            &mut adapter,
            json!({"cmd": "revolve", "frame": frame(), "profile": ring, "angle": 2.0 * PI}),
        );
        valid(&mut adapter, &s);
        close(volume(&mut adapter, &s), PI * (64.0 - 25.0) * 4.0);
        let ball = json!([[{"arc": {"center": [0.0, 0.0], "radius": 2.0, "start": -PI / 2.0,
            "sweep": PI}}, {"line": [[0.0, 2.0], [0.0, -2.0]]}]]);
        let s = ok(
            &mut adapter,
            json!({"cmd": "revolve", "frame": frame(), "profile": ball, "angle": 2.0 * PI}),
        );
        valid(&mut adapter, &s);
        close(volume(&mut adapter, &s), 32.0 * PI / 3.0);
        let about_x = json!({"origin": [1.0, 2.0, 3.0], "x": [0.0, 1.0, 0.0],
            "y": [0.0, 0.0, 1.0], "z": [1.0, 0.0, 0.0]});
        let s = ok(
            &mut adapter,
            json!({"cmd": "revolve", "frame": about_x, "profile": ring, "angle": 2.0 * PI}),
        );
        valid(&mut adapter, &s);
        close(volume(&mut adapter, &s), PI * (64.0 - 25.0) * 4.0);
        let bounds = ok(&mut adapter, json!({"cmd": "bounding_box", "s": s}));
        assert_eq!(bounds, json!([[1.0, -6.0, -5.0], [5.0, 10.0, 11.0]]));
        let half = ok(
            &mut adapter,
            json!({"cmd": "revolve", "frame": frame(), "profile": ring, "angle": PI}),
        );
        valid(&mut adapter, &half);
        close(volume(&mut adapter, &half), PI * (64.0 - 25.0) * 2.0);
        let across = json!([[{"line": [[-1.0, 0.0], [2.0, 0.0]]}, {"line": [[2.0, 0.0], [2.0, 1.0]]},
            {"line": [[2.0, 1.0], [-1.0, 1.0]]}, {"line": [[-1.0, 1.0], [-1.0, 0.0]]}]]);
        let request =
            json!({"cmd": "revolve", "frame": frame(), "profile": across, "angle": 2.0 * PI});
        assert_eq!(refused(&mut adapter, request), RefusalKind::Invalid);
    }

    #[test]
    fn blends_name_their_edges_by_points() {
        let mut adapter = Adapter::new();
        let s = ok(
            &mut adapter,
            json!({"cmd": "box", "frame": frame(), "size": [4.0, 3.0, 2.0]}),
        );
        // The box's edge along z at local (4, 3), world (-2, 6).
        let edge = json!([-2.0, 6.0, 4.0]);
        let filleted = ok(
            &mut adapter,
            json!({"cmd": "fillet", "s": s, "edges": [edge, edge], "radius": 0.5}),
        );
        valid(&mut adapter, &filleted);
        close(
            volume(&mut adapter, &filleted),
            24.0 - (1.0 - PI / 4.0) * 0.25 * 2.0,
        );
        let chamfered = ok(
            &mut adapter,
            json!({"cmd": "chamfer", "s": s, "edges": [edge], "distance": 0.5}),
        );
        close(volume(&mut adapter, &chamfered), 24.0 - 0.125 * 2.0);
        // 0.5 back along the face x = 4 (world y = 6), 1 along y = 3.
        let two = ok(
            &mut adapter,
            json!({"cmd": "chamfer_two", "s": s, "edge": edge, "face": [-1.0, 6.0, 4.0],
                   "d1": 0.5, "d2": 1.0}),
        );
        valid(&mut adapter, &two);
        close(volume(&mut adapter, &two), 24.0 - 0.25 * 2.0);
        let distances = ok(
            &mut adapter,
            json!({"cmd": "chamfer_distances", "s": s, "edges": [edge, [-1.0, 2.0, 5.0]],
                   "distances": [0.5, 0.25]}),
        );
        close(
            volume(&mut adapter, &distances),
            24.0 - 0.125 * 2.0 - 0.03125 * 3.0,
        );
        for request in [
            json!({"cmd": "fillet", "s": s, "edges": [[-0.5, 4.0, 5.0]], "radius": 0.5}),
            json!({"cmd": "fillet", "s": s, "edges": [edge], "radius": -0.5}),
            json!({"cmd": "chamfer", "s": s, "edges": [edge], "distance": 0.0}),
            json!({"cmd": "chamfer_two", "s": s, "edge": edge, "face": [-0.5, 4.0, 5.0],
                   "d1": 0.5, "d2": 1.0}),
        ] {
            assert_eq!(refused(&mut adapter, request), RefusalKind::Invalid);
        }
    }

    #[test]
    fn offsets_and_shells_hollow_and_grow_a_box() {
        let mut adapter = Adapter::new();
        let s = ok(
            &mut adapter,
            json!({"cmd": "box", "frame": frame(), "size": [4.0, 3.0, 2.0]}),
        );
        let grown = ok(
            &mut adapter,
            json!({"cmd": "offset", "s": s, "distance": 0.5}),
        );
        valid(&mut adapter, &grown);
        // Steiner: V + S d + (π/4)(Σ edges) d² + (4/3)π d³.
        let steiner = 24.0 + 52.0 * 0.5 + PI / 4.0 * 36.0 * 0.25 + 4.0 / 3.0 * PI * 0.125;
        close(volume(&mut adapter, &grown), steiner);
        let shrunk = ok(
            &mut adapter,
            json!({"cmd": "offset", "s": s, "distance": -0.5}),
        );
        close(volume(&mut adapter, &shrunk), 3.0 * 2.0 * 1.0);
        let same = ok(
            &mut adapter,
            json!({"cmd": "offset", "s": s, "distance": 0.0}),
        );
        close(volume(&mut adapter, &same), 24.0);
        let top = json!([-0.5, 4.0, 5.0]);
        let shelled = ok(
            &mut adapter,
            json!({"cmd": "shell", "s": s, "open": [top], "thickness": 0.25}),
        );
        valid(&mut adapter, &shelled);
        close(volume(&mut adapter, &shelled), 24.0 - 3.5 * 2.5 * 1.75);
        for thickness in [1.5, 5.0] {
            let request = json!({"cmd": "shell", "s": s, "open": [top], "thickness": thickness});
            assert_eq!(refused(&mut adapter, request), RefusalKind::Invalid);
        }
        let off = json!({"cmd": "shell", "s": s, "open": [[-0.5, 4.0, 6.0]], "thickness": 0.25});
        assert_eq!(refused(&mut adapter, off), RefusalKind::Invalid);
    }

    #[test]
    fn a_turned_coaxial_pair_intersects_alike_under_every_policy() {
        // A turned frame leaves the rim circles' normals a rounding off the
        // walls' axes: the analytic domain arms then took a zero angular
        // tolerance as an exact test, read every ray as a graze, and the
        // overlap of the two cylinders vanished.
        use ocad_kernel::fast_path::{PathId, Policy, with_policy};
        let axes = json!({
            "x": [-0.952308443297804, 0.26077658158983785, 0.15844306017630422],
            "y": [0.24379625567178176, 0.9625155034652996, -0.11885828246008026],
            "z": [-0.18349935842975734, -0.07456192113444796, -0.9801879949135308],
        });
        let frame = |origin: [f64; 3]| {
            let mut frame = axes.clone();
            frame["origin"] = json!(origin);
            frame
        };
        // The rim-circle walls reach the analytic arms when their rings
        // skip the chain tables and no v-window answers first.
        let analytic_walls = Policy::ALL.without(PathId::WallVWindow);
        for policy in [Policy::GENERAL, analytic_walls, Policy::ALL] {
            with_policy(policy, || {
                let mut adapter = Adapter::new();
                let a = ok(
                    &mut adapter,
                    json!({"cmd": "cylinder", "radius": 8.5, "height": 10.0,
                           "frame": frame([28.285999352053988, 36.722790693352444, -13.890285145543217])}),
                );
                let b = ok(
                    &mut adapter,
                    json!({"cmd": "cylinder", "radius": 9.0, "height": 8.0,
                           "frame": frame([28.83649742734326, 36.94647645675579, -10.949721160802625])}),
                );
                let common = ok(&mut adapter, json!({"cmd": "intersection", "a": a, "b": b}));
                // B starts 3 below A along the shared axis: they overlap
                // over A's first 5, at A's radius.
                let got = volume(&mut adapter, &common);
                assert!(
                    (got - PI * 8.5 * 8.5 * 5.0).abs() < 1e-6,
                    "{policy:?}: {got}"
                );
            });
        }
    }

    #[test]
    fn a_ball_a_hair_wider_than_its_bore_cuts_a_napkin_ring() {
        // The ball pokes out of the wall in a thin band between two section
        // circles that meet the wall at a few degrees. Its cap pieces span
        // longitudes past a whole turn; a projection clamped to that window
        // without unwrapping the period jumped to the far side of the ball
        // and took a cap for the band, leaving an edge on three faces.
        let mut adapter = Adapter::new();
        let axes = json!({
            "x": [-0.9342078557716986, -0.3147924060188019, -0.1678136565579194],
            "y": [0.015584562457322204, -0.5059891857661745, 0.8623990174511438],
            "z": [-0.35638855709388223, 0.803044634500834, 0.4776049741909758],
        });
        let frame = |origin: [f64; 3]| {
            let mut frame = axes.clone();
            frame["origin"] = json!(origin);
            frame
        };
        let (r, big, h): (f64, f64, f64) =
            (2.779896855911121, 2.7848557502002858, 7.886442538449717);
        let bore = ok(
            &mut adapter,
            json!({"cmd": "cylinder", "radius": r, "height": h,
                   "frame": frame([-3.095780021618527, -0.32613236006961177, 4.126949658266087])}),
        );
        let ball = ok(
            &mut adapter,
            json!({"cmd": "sphere", "radius": big,
                   "frame": frame([-4.5010989600594815, 2.8404503228309794, 6.0102517507835325])}),
        );
        let cut = ok(
            &mut adapter,
            json!({"cmd": "difference", "a": bore, "b": ball}),
        );
        valid(&mut adapter, &cut);
        // What the ball takes is itself less the ring outside the bore,
        // (4/3) pi a^3 with a^2 = R^2 - r^2.
        let a = (big * big - r * r).sqrt();
        let want = PI * r * r * h - 4.0 / 3.0 * PI * (big.powi(3) - a.powi(3));
        let got = volume(&mut adapter, &cut);
        assert!((got - want).abs() < 1e-6 * want, "got {got}, want {want}");
    }

    #[test]
    fn a_closed_round_shell_checks_clean() {
        // A cylinder's vertices sit on its seam: its cavity lies inside it
        // though not inside the box its vertices span.
        let mut adapter = Adapter::new();
        let s = ok(
            &mut adapter,
            json!({"cmd": "cylinder", "frame": frame(), "radius": 5.4, "height": 4.8}),
        );
        let shelled = ok(
            &mut adapter,
            json!({"cmd": "shell", "s": s, "open": [], "thickness": 0.6}),
        );
        valid(&mut adapter, &shelled);
        close(
            volume(&mut adapter, &shelled),
            PI * (5.4 * 5.4 * 4.8 - 4.8 * 4.8 * 3.6),
        );
    }
}
