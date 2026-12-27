//! The adapter's modeling commands: the extrusion constructor, edge blends
//! (fillet and the chamfers), and the solid offset and shell.
//!
//! The protocol names edges and faces by points on them; [`named_edges`]
//! and [`named_faces`] turn the points into the kernel's ids through the
//! `ocad_topoalgo` naming lookups, refusing a point that lies on nothing as
//! an invalid request (the suite's "rejects point on no edge" cases).

use super::*;

use ocad_geom::{Circle2, Curve2, Line2, Plane, TrimmedCurve2};
use ocad_modeling::{
    BlendError, ChamferRequest, ChamferSpec, ExtrudeOptions, OffsetError, OffsetJoin,
    OffsetOptions, OperationError, Profile, ShellOptions,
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

fn point2(value: &Value, what: &str) -> Result<nalgebra::Point2<f64>, Refusal> {
    let pair = value
        .as_array()
        .filter(|pair| pair.len() == 2)
        .ok_or_else(|| Refusal::invalid(format!("{what} is not a point of two numbers")))?;
    let x = pair[0].as_f64();
    let y = pair[1].as_f64();
    match (x, y) {
        (Some(x), Some(y)) if x.is_finite() && y.is_finite() => Ok(nalgebra::Point2::new(x, y)),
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
    for kind in ["spline", "conic", "gn"] {
        if segment.get(kind).is_some() {
            return Err(Refusal::unsupported(format!(
                "extrude takes line and arc profile segments, not {kind}"
            )));
        }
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

pub(super) fn cmd_shell(adapter: &mut Adapter, request: &Value) -> Reply {
    making(adapter, request, |adapter, request| {
        let body = adapter.solid(request, "s")?;
        let thickness = number_field(request, "thickness")?;
        let open = named_faces(&body, &vec3_list(request, "open")?, &adapter.tolerances)?;
        // The wall is every point within the thickness of the boundary
        // inside the solid, so its inner side rounds the concave edges.
        let options = ShellOptions {
            join: OffsetJoin::Round,
            ..ShellOptions::default()
        };
        ocad_modeling::shell(&body, &open, thickness, &options, &adapter.tolerances)
            .map_err(offset_refusal)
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
        let spline = json!({"cmd": "extrude", "frame": frame(), "height": 1.0,
            "profile": [[{"spline": {"degree": 3, "knots": [], "ctrl": []}}]]});
        assert_eq!(refused(&mut adapter, spline), RefusalKind::Unsupported);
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
