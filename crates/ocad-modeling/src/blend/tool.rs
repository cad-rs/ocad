//! Blends of straight edges whose two faces run along the edge — planes
//! holding it, cylinders about axes parallel to it — on a solid of any
//! other shape, made by one Boolean with an extruded tool.
//!
//! In every plane square to such an edge the section is the same: two
//! traces, lines or circles, meeting at the edge's point. A fillet's
//! section is the circle of `radius` tangent to both traces (protocol
//! `fillet`: "the section across the edge is the circle of `radius`
//! tangent to both faces' traces"); a chamfer's is the chord between the
//! two trace points at the straight distance from the edge (protocol
//! `chamfer`: "the straight distance from the edge, in the plane square to
//! the edge"). The region between that arc or chord and the edge is the
//! material a convex blend removes, or the space a concave one fills.
//!
//! The tool is that region grown away from the arc across both traces, so
//! that its sides cross the faces instead of lying on them, extruded along
//! the edge. At an end where one named edge meets the vertex, the blend
//! "runs on and is cut by the face at its end" (the protocol's corner
//! table): the tool runs past an end whose far side is clear — space
//! beyond a convex blend, material beyond a concave one — and stops on the
//! end face otherwise. This slice takes end faces that are planes square
//! to the edge, and named edges that share no vertex.
//!
//! Every result is checked against the section: the volume removed or
//! added must be the region's area times the edge's length. A tool that
//! meets anything but the region (a hole in a face within the ball's
//! reach, a face that ends before the contact, another feature nearby)
//! changes the volume by something else, and the blend is left to the
//! other paths.

use super::*;
use nalgebra::{Point2, Vector2};
use ocad_geom::{Circle2, Curve2, Line2, TrimmedCurve2};

/// A face's trace in the plane square to the edge, in that plane's
/// coordinates with the edge's point at the origin.
#[derive(Debug, Clone, Copy)]
pub(super) enum Trace {
    /// A plane's trace: the line `normal · x = offset`, `normal` the face's
    /// outward normal.
    Line { normal: Vector2<f64>, offset: f64 },
    /// A cylinder's trace: the circle about `center`, with the material
    /// inside it when `inside` (a boss) and outside it otherwise (a bore).
    Circle {
        center: Point2<f64>,
        radius: f64,
        inside: bool,
    },
}

impl Trace {
    /// The outward normal at (or nearest to) `x`.
    pub(super) fn outward(&self, x: Point2<f64>) -> Option<Vector2<f64>> {
        match *self {
            Trace::Line { normal, .. } => Some(normal),
            Trace::Circle { center, inside, .. } => {
                let radial = (x - center).try_normalize(1.0e-12)?;
                Some(if inside { radial } else { -radial })
            }
        }
    }

    /// The trace moved `by` along its outward normal.
    pub(super) fn offset(&self, by: f64) -> Option<Trace> {
        match *self {
            Trace::Line { normal, offset } => Some(Trace::Line {
                normal,
                offset: offset + by,
            }),
            Trace::Circle {
                center,
                radius,
                inside,
            } => {
                let moved = if inside { radius + by } else { radius - by };
                (moved > 0.0).then_some(Trace::Circle {
                    center,
                    radius: moved,
                    inside,
                })
            }
        }
    }

    /// The nearest point of the trace to `x`.
    pub(super) fn foot(&self, x: Point2<f64>) -> Option<Point2<f64>> {
        match *self {
            Trace::Line { normal, offset } => Some(x - normal * (normal.dot(&x.coords) - offset)),
            Trace::Circle { center, radius, .. } => {
                let radial = (x - center).try_normalize(1.0e-12)?;
                Some(center + radial * radius)
            }
        }
    }

    /// Where the trace crosses `other`.
    pub(super) fn crossings(&self, other: &Trace) -> Vec<Point2<f64>> {
        match (*self, *other) {
            (
                Trace::Line {
                    normal: a,
                    offset: p,
                },
                Trace::Line {
                    normal: b,
                    offset: q,
                },
            ) => {
                let det = a.x * b.y - a.y * b.x;
                if det.abs() <= 1.0e-12 {
                    return Vec::new();
                }
                vec![Point2::new(
                    (p * b.y - q * a.y) / det,
                    (a.x * q - b.x * p) / det,
                )]
            }
            (Trace::Line { normal, offset }, Trace::Circle { center, radius, .. })
            | (Trace::Circle { center, radius, .. }, Trace::Line { normal, offset }) => {
                let distance = normal.dot(&center.coords) - offset;
                let foot = center - normal * distance;
                let half = radius * radius - distance * distance;
                if half < 0.0 {
                    return Vec::new();
                }
                let along = Vector2::new(-normal.y, normal.x) * half.sqrt();
                vec![foot + along, foot - along]
            }
            (
                Trace::Circle {
                    center: c0,
                    radius: r0,
                    ..
                },
                Trace::Circle {
                    center: c1,
                    radius: r1,
                    ..
                },
            ) => {
                let delta = c1 - c0;
                let distance = delta.norm();
                if distance <= 1.0e-12 || distance > r0 + r1 || distance < (r0 - r1).abs() {
                    return Vec::new();
                }
                let a = (r0 * r0 - r1 * r1 + distance * distance) / (2.0 * distance);
                let h = (r0 * r0 - a * a).max(0.0).sqrt();
                let unit = delta / distance;
                let base = c0 + unit * a;
                let across = Vector2::new(-unit.y, unit.x) * h;
                vec![base + across, base - across]
            }
        }
    }

    /// The point of the trace at straight distance `distance` from the
    /// origin, on the side `toward` points to.
    fn at_distance(&self, distance: f64, toward: Vector2<f64>) -> Option<Point2<f64>> {
        match *self {
            Trace::Line { .. } => Some(Point2::origin() + toward * distance),
            Trace::Circle { center, radius, .. } => Trace::Circle {
                center,
                radius,
                inside: true,
            }
            .crossings(&Trace::Circle {
                center: Point2::origin(),
                radius: distance,
                inside: true,
            })
            .into_iter()
            .filter(|point| point.coords.dot(&toward) > 0.0)
            .max_by(|a, b| a.coords.dot(&toward).total_cmp(&b.coords.dot(&toward))),
        }
    }

    /// The trace's piece from `from` to `to`, the short way round a circle,
    /// as a profile segment and its contribution to the enclosed area.
    pub(super) fn piece(&self, from: Point2<f64>, to: Point2<f64>) -> Option<(Curve2, f64)> {
        match *self {
            Trace::Line { .. } => segment(from, to),
            Trace::Circle { center, radius, .. } => {
                let start = angle_of(from - center);
                let mut sweep = angle_of(to - center) - start;
                while sweep > std::f64::consts::PI {
                    sweep -= std::f64::consts::TAU;
                }
                while sweep < -std::f64::consts::PI {
                    sweep += std::f64::consts::TAU;
                }
                arc(center, radius, start, sweep)
            }
        }
    }
}

pub(super) fn angle_of(v: Vector2<f64>) -> f64 {
    v.y.atan2(v.x)
}

/// A straight profile segment and its area term (Green's theorem).
pub(super) fn segment(a: Point2<f64>, b: Point2<f64>) -> Option<(Curve2, f64)> {
    let line = Line2::try_new(a, b - a).ok()?;
    let curve = Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis: Curve2::Line(line),
        u1: 0.0,
        u2: (b - a).norm(),
        sense: true,
    }));
    Some((curve, 0.5 * (a.x * b.y - b.x * a.y)))
}

/// The arc about `center` from angle `start`, turning `sweep`, and its
/// area term.
pub(super) fn arc(
    center: Point2<f64>,
    radius: f64,
    start: f64,
    sweep: f64,
) -> Option<(Curve2, f64)> {
    if sweep.abs() <= 1.0e-12 {
        return None;
    }
    let circle = Circle2::try_new(center, Vector2::new(1.0, 0.0), None, radius).ok()?;
    let (u1, u2, sense) = if sweep > 0.0 {
        (start, start + sweep, true)
    } else {
        (start + sweep, start, false)
    };
    let end = start + sweep;
    let term = 0.5
        * (center.x * radius * (end.sin() - start.sin())
            - center.y * radius * (end.cos() - start.cos())
            + radius * radius * sweep);
    Some((
        Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Circle(circle),
            u1,
            u2,
            sense,
        })),
        term,
    ))
}

/// One named edge's tool and what it must change.
struct EdgeTool {
    tool: Body,
    convex: bool,
    /// The section region's area times the edge's length.
    volume: f64,
}

/// The blend of `edges` by tools, or `None` where an edge is outside this
/// slice or a result does not check out.
pub(super) fn try_blend_by_tool(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    plan: Option<&ChamferPlan>,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let selected: BTreeSet<EdgeId> = edges.iter().copied().collect();
    if selected.is_empty() || body.topo().len_solids() != 1 {
        return Ok(None);
    }
    let edge_faces = blend_edge_face_map(body);
    let mut ends = BTreeSet::new();
    for &edge in &selected {
        for vertex in [body.topo().edge_start(edge), body.topo().edge_end(edge)]
            .into_iter()
            .flatten()
        {
            let shared = !ends.insert(vertex);
            if shared && !turns_over(body, edge, vertex, match_tol(t, scale_of(body))) {
                crate::trace!("blend-tool", "named edges share a vertex");
                return Ok(None);
            }
        }
    }
    let mut tools = Vec::with_capacity(selected.len());
    for &edge in &selected {
        let edge_spec = match plan.and_then(|plan| plan.entries.get(&edge)) {
            Some(entry) => (BlendSpec::Chamfer(entry.spec), entry.face),
            None => (spec, None),
        };
        match edge_tool(body, &edge_faces, edge, edge_spec, t) {
            Ok(tool) => tools.push(tool),
            Err(reason) => {
                crate::trace!("blend-tool", "edge {edge:?}: {reason}");
                return Ok(None);
            }
        }
    }
    let Ok(before) = ocad_topoalgo::solid_volume(body, SolidId(0), t) else {
        return Ok(None);
    };
    let mut expected = before;
    let mut result = body.clone();
    for tool in &tools {
        let op = if tool.convex {
            expected -= tool.volume;
            crate::boolean::BoolOp::Cut
        } else {
            expected += tool.volume;
            crate::boolean::BoolOp::Fuse
        };
        let Ok(next) = crate::builder::boolean_with_builder(op, &result, &tool.tool, t) else {
            crate::trace!("blend-tool", "the Boolean with a tool failed");
            return Ok(None);
        };
        if next.topo().len_solids() != 1 {
            crate::trace!(
                "blend-tool",
                "{} solids after a tool",
                next.topo().len_solids()
            );
            return Ok(None);
        }
        result = next;
    }
    let Ok(after) = ocad_topoalgo::solid_volume(&result, SolidId(0), t) else {
        return Ok(None);
    };
    // The Booleans here are exact (planes and cylinders cut along lines):
    // a result off by more than rounding met something but the section.
    let scale = scale_of(body);
    let slack = 1.0e-8 * before.abs().max(scale * scale * scale);
    if (after - expected).abs() > slack {
        crate::trace!(
            "blend-tool",
            "volume {after} against the section's {expected}"
        );
        return Ok(None);
    }
    if !settle_tolerances(&mut result, t) {
        return Ok(None);
    }
    if validate_result_like(&result, body, t).is_err() {
        crate::trace!("blend-tool", "the result does not validate");
        return Ok(None);
    }
    Ok(Some(result))
}

/// Grows each edge's tolerance, and its vertices', to the gap between the
/// edge's curve ends and its vertices, as a kernel updates tolerances
/// after building; `false` where a gap exceeds `100·linear`. A tool's
/// round meets a face tangentially along its contact line, and the vertex
/// where that line crosses a cap is a tangential crossing, placed to
/// within the square root of rounding.
pub(super) fn settle_tolerances(body: &mut Body, t: &Tolerances) -> bool {
    let ceiling = 100.0 * t.linear.max(1.0e-12);
    for edge in (0..body.topo().len_edges() as u32).map(EdgeId) {
        let Ok(geometry) = body.edge(edge) else {
            return false;
        };
        if geometry.degenerated {
            continue;
        }
        let (Some(start), Some(end)) = (body.topo().edge_start(edge), body.topo().edge_end(edge))
        else {
            return false;
        };
        let (Ok(a), Ok(b)) = (body.point(start), body.point(end)) else {
            return false;
        };
        let (Ok(p0), Ok(p1)) = (
            geometry.curve.point(geometry.range.0),
            geometry.curve.point(geometry.range.1),
        ) else {
            return false;
        };
        let forward = (p0 - a).norm().max((p1 - b).norm());
        let reversed = (p0 - b).norm().max((p1 - a).norm());
        let gap = forward.min(reversed);
        if gap <= t.linear.max(geometry.tolerance) {
            continue;
        }
        if gap > ceiling {
            crate::trace!(
                "blend-tool",
                "edge {edge:?} ({:?} over {:?}) is {gap:e} off its vertices {a:?} {b:?}",
                geometry.curve,
                geometry.range
            );
            return false;
        }
        if body.set_edge_tolerance(edge, gap).is_err() {
            return false;
        }
        for vertex in [start, end] {
            let held = body.vertex_tolerance(vertex).unwrap_or(0.0);
            if held < gap && body.set_vertex_tolerance(vertex, gap).is_err() {
                return false;
            }
        }
    }
    true
}

/// The tool for one named edge.
fn edge_tool(
    body: &Body,
    edge_faces: &BTreeMap<EdgeId, Vec<FaceId>>,
    edge: EdgeId,
    (spec, reference): (BlendSpec, Option<FaceId>),
    t: &Tolerances,
) -> Result<EdgeTool, &'static str> {
    let geometry = body.edge(edge).map_err(|_| "no edge geometry")?;
    if geometry.degenerated || !matches!(geometry.curve, Curve3::Line(_)) {
        return Err("not a straight edge");
    }
    let start = body.topo().edge_start(edge).ok_or("no start vertex")?;
    let end = body.topo().edge_end(edge).ok_or("no end vertex")?;
    if start == end {
        return Err("a closed edge");
    }
    let p0 = body.point(start).map_err(|_| "no start point")?;
    let p1 = body.point(end).map_err(|_| "no end point")?;
    let length = (p1 - p0).norm();
    let scale = scale_of(body);
    let tol = match_tol(t, scale);
    if !(length.is_finite() && length > 10.0 * tol) {
        return Err("a zero-length edge");
    }
    let dir = (p1 - p0) / length;
    let mut faces = edge_faces.get(&edge).ok_or("an edge on no face")?.clone();
    faces.sort();
    faces.dedup();
    if faces.len() != 2 {
        return Err("not an edge between two faces");
    }
    let convex = edge_convexity(body, edge, tol).ok_or("no convexity (a smooth edge)")?;
    // The section plane's frame: x and y square to the edge, x × y = dir.
    let ex = any_perpendicular(dir).ok_or("no section frame")?;
    let ey = dir.cross(&ex);
    let to_2d = |q: Point3<f64>| Point2::new((q - p0).dot(&ex), (q - p0).dot(&ey));
    let mut traces = [None; 2];
    let mut inward = [Vector2::zeros(); 2];
    for (side, &face) in faces.iter().enumerate() {
        let (trace, outward3) = face_trace(body, face, p0, dir, &to_2d, tol, t)
            .ok_or("a face that does not run along the edge")?;
        // The face runs from the edge on the left of its loop's use of the
        // edge about its outward normal.
        let along = edge_use_sense(body, face, edge).ok_or("a face using the edge twice")?;
        let tangent = if along { dir } else { -dir };
        let into = outward3.cross(&tangent);
        inward[side] = Vector2::new(into.dot(&ex), into.dot(&ey))
            .try_normalize(1.0e-9)
            .ok_or("no direction into a face")?;
        traces[side] = Some(trace);
    }
    let traces = [traces[0].ok_or("no trace")?, traces[1].ok_or("no trace")?];
    // Toward the ball: into the material at a convex edge, out of it at a
    // concave one.
    let side_sign = if convex { -1.0 } else { 1.0 };
    let origin = Point2::origin();
    let (contacts, closing, size, area_term) = match spec {
        BlendSpec::Fillet { radius } => {
            if !(radius.is_finite() && radius > 0.0) {
                return Err("a radius that is not positive");
            }
            let offsets = [
                traces[0]
                    .offset(side_sign * radius)
                    .ok_or("the ball does not fit a bore")?,
                traces[1]
                    .offset(side_sign * radius)
                    .ok_or("the ball does not fit a bore")?,
            ];
            let mut best: Option<(f64, Point2<f64>, [Point2<f64>; 2])> = None;
            for center in offsets[0].crossings(&offsets[1]) {
                let (Some(foot0), Some(foot1)) = (traces[0].foot(center), traces[1].foot(center))
                else {
                    continue;
                };
                let feet = [foot0, foot1];
                if (0..2).any(|side| {
                    feet[side].coords.dot(&inward[side]) <= tol
                        || ((feet[side] - center).norm() - radius).abs() > 1.0e3 * tol
                }) {
                    continue;
                }
                let reach = center.coords.norm();
                if best.is_none_or(|(near, _, _)| reach < near) {
                    best = Some((reach, center, feet));
                }
            }
            let (_, center, feet) = best.ok_or("no ball touches both faces")?;
            // The arc from the second contact back to the first, the way
            // round that passes the edge's side of the centre.
            let start = angle_of(feet[1] - center);
            let mut sweep = angle_of(feet[0] - center) - start;
            while sweep > std::f64::consts::PI {
                sweep -= std::f64::consts::TAU;
            }
            while sweep < -std::f64::consts::PI {
                sweep += std::f64::consts::TAU;
            }
            let toward_edge = angle_of(origin - center);
            let mut mid = start + 0.5 * sweep - toward_edge;
            while mid > std::f64::consts::PI {
                mid -= std::f64::consts::TAU;
            }
            while mid < -std::f64::consts::PI {
                mid += std::f64::consts::TAU;
            }
            if mid.abs() > 0.5 * sweep.abs() + 1.0e-9 {
                sweep -= std::f64::consts::TAU * sweep.signum();
            }
            let (curve, term) = arc(center, radius, start, sweep).ok_or("no fillet arc")?;
            (feet, curve, radius, term)
        }
        BlendSpec::Chamfer(chamfer) => {
            let reference_side = match reference {
                Some(face) if face == faces[1] => 1,
                Some(face) if face == faces[0] => 0,
                Some(_) => return Err("the reference face is not on the edge"),
                None => 0,
            };
            let (d0, d1) = match chamfer {
                ChamferSpec::Symmetric(d) => (d, d),
                ChamferSpec::TwoDistances(a, b) if reference_side == 0 => (a, b),
                ChamferSpec::TwoDistances(a, b) => (b, a),
                ChamferSpec::DistanceAngle { .. } => return Err("a distance and an angle"),
            };
            if !(d0.is_finite() && d0 > 0.0 && d1.is_finite() && d1 > 0.0) {
                return Err("a distance that is not positive");
            }
            let feet = [
                traces[0]
                    .at_distance(d0, inward[0])
                    .ok_or("a chamfer line off its face")?,
                traces[1]
                    .at_distance(d1, inward[1])
                    .ok_or("a chamfer line off its face")?,
            ];
            let (curve, term) = segment(feet[1], feet[0]).ok_or("no chamfer chord")?;
            (feet, curve, d0.min(d1), term)
        }
    };
    // The region's area: edge to the first contact along its trace, the
    // arc or chord on to the second (the closing piece runs back), the
    // second trace to the edge.
    let (_, first_term) = traces[0]
        .piece(origin, contacts[0])
        .ok_or("no trace piece")?;
    let (_, second_term) = traces[1]
        .piece(contacts[1], origin)
        .ok_or("no trace piece")?;
    let area = (first_term - area_term + second_term).abs();
    if area <= tol * tol {
        return Err("a section of no area");
    }
    // The tool: the region grown by `margin` away from the arc across
    // both traces.
    let margin = 0.5 * size;
    let away = |side: usize, point: Point2<f64>| -> Option<Vector2<f64>> {
        Some(traces[side].outward(point)? * -side_sign)
    };
    let tool_section = || -> Option<Vec<Curve2>> {
        let grown = [
            traces[0].offset(-side_sign * margin)?,
            traces[1].offset(-side_sign * margin)?,
        ];
        let out0 = contacts[0] + away(0, contacts[0])? * margin;
        let out1 = contacts[1] + away(1, contacts[1])? * margin;
        let near0 = origin + away(0, origin)? * margin;
        let near1 = origin + away(1, origin)? * margin;
        Some(vec![
            segment(contacts[0], out0)?.0,
            grown[0].piece(out0, near0)?.0,
            segment(near0, near1)?.0,
            grown[1].piece(near1, out1)?.0,
            segment(out1, contacts[1])?.0,
            closing.clone(),
        ])
    };
    let loop_ = tool_section().ok_or("no tool section")?;
    // The ends: past a clear end, on the end face otherwise.
    let clear = |vertex, out| {
        if turns_over(body, edge, vertex, tol) {
            return Ok(false);
        }
        end_is_clear(body, edge_faces, vertex, &faces, out, convex, tol, t)
            .ok_or("an end face that is not a plane square to the edge")
    };
    let start_clear = clear(start, -dir)?;
    let end_clear = clear(end, dir)?;
    let before = if start_clear { margin } else { 0.0 };
    let after = if end_clear { margin } else { 0.0 };
    let plane = Plane::try_new(p0 - dir * before, ex, ey).map_err(|_| "no section plane")?;
    let profile = crate::operations::Profile::new(plane, vec![loop_]);
    let tool = crate::extrude::extrude_profile(
        &profile,
        dir,
        length + before + after,
        &crate::operations::ExtrudeOptions::default(),
        t,
    )
    .map_err(|_| "the tool does not extrude")?;
    Ok(EdgeTool {
        tool,
        convex,
        volume: area * length,
    })
}

/// A unit vector square to `dir`.
pub(super) fn any_perpendicular(dir: Vector3<f64>) -> Option<Vector3<f64>> {
    let seed = if dir.x.abs() <= dir.y.abs() && dir.x.abs() <= dir.z.abs() {
        Vector3::x()
    } else if dir.y.abs() <= dir.z.abs() {
        Vector3::y()
    } else {
        Vector3::z()
    };
    dir.cross(&seed).try_normalize(1.0e-12)
}

/// Whether `face` uses `edge` forward (it must use it once).
fn edge_use_sense(body: &Body, face: FaceId, edge: EdgeId) -> Option<bool> {
    let mut sense = None;
    for loop_ in body.topo().face_loops(face)? {
        for use_ in &loop_.uses {
            if use_.edge == edge {
                if sense.is_some() {
                    return None;
                }
                sense = Some(use_.sense.is_forward());
            }
        }
    }
    sense
}

/// The face's trace through the edge's point `p0`, and its outward normal
/// there; `None` unless the face is a plane holding the edge or a cylinder
/// about an axis parallel to it.
fn face_trace(
    body: &Body,
    face: FaceId,
    p0: Point3<f64>,
    dir: Vector3<f64>,
    to_2d: &dyn Fn(Point3<f64>) -> Point2<f64>,
    tol: f64,
    t: &Tolerances,
) -> Option<(Trace, Vector3<f64>)> {
    let geometry = body.face(face).ok()?;
    let parallel = 1.0 - t.angular.max(1.0e-12);
    match &geometry.surface {
        Surface::Plane(plane) => {
            let raw = plane.normal().try_normalize(1.0e-12)?;
            if raw.dot(&dir).abs() > 1.0e-9 || (p0 - plane.origin()).dot(&raw).abs() > 10.0 * tol {
                return None;
            }
            let outward = body.face_outward_normal(face, raw).try_normalize(1.0e-12)?;
            let normal = to_2d(p0 + outward) - Point2::origin();
            Some((
                Trace::Line {
                    normal: normal.try_normalize(1.0e-12)?,
                    offset: 0.0,
                },
                outward,
            ))
        }
        Surface::Cylinder(cylinder) => {
            let axis = cylinder.axis().try_normalize(1.0e-12)?;
            if axis.dot(&dir).abs() < parallel {
                return None;
            }
            let radius = cylinder.radius();
            let center = to_2d(cylinder.origin());
            let radial = to_2d(p0) - center;
            if (radial.norm() - radius).abs() > 10.0 * tol {
                return None;
            }
            let raw3 = (p0 - cylinder.origin()) - axis * (p0 - cylinder.origin()).dot(&axis);
            let raw3 = raw3.try_normalize(1.0e-12)?;
            let outward = body
                .face_outward_normal(face, raw3)
                .try_normalize(1.0e-12)?;
            let inside = outward.dot(&raw3) > 0.0;
            Some((
                Trace::Circle {
                    center,
                    radius,
                    inside,
                },
                outward,
            ))
        }
        _ => None,
    }
}

/// Whether the line of a straight edge runs on past `vertex` as an edge of the
/// other convexity. A round stops square there: beyond, its ball would have to
/// be on the other side of the faces.
fn turns_over(body: &Body, edge: EdgeId, vertex: VertexId, tol: f64) -> bool {
    let topo = body.topo();
    let out = |edge: EdgeId| -> Option<Vector3<f64>> {
        let (start, end) = (topo.edge_start(edge)?, topo.edge_end(edge)?);
        let far = if start == vertex {
            end
        } else if end == vertex {
            start
        } else {
            return None;
        };
        let straight = matches!(body.edge(edge).ok()?.curve, Curve3::Line(_));
        let along = body.point(far).ok()? - body.point(vertex).ok()?;
        along.try_normalize(tol).filter(|_| straight)
    };
    let (Some(along), Some(convex)) = (out(edge), edge_convexity(body, edge, tol)) else {
        return false;
    };
    (0..topo.len_edges() as u32).map(EdgeId).any(|other| {
        other != edge
            && out(other).is_some_and(|other| (other + along).norm() <= 1.0e-6)
            && edge_convexity(body, other, tol).is_some_and(|other| other != convex)
    })
}

/// Whether the tool may run past `vertex`, the end of the edge that `out`
/// leaves through: every other face there must be a plane square to the
/// edge through the vertex, and what lies beyond decides — clear space
/// beyond a convex blend, material beyond a concave one. `None` where the
/// end is outside this slice.
#[allow(clippy::too_many_arguments)]
pub(super) fn end_is_clear(
    body: &Body,
    edge_faces: &BTreeMap<EdgeId, Vec<FaceId>>,
    vertex: VertexId,
    sides: &[FaceId],
    out: Vector3<f64>,
    convex: bool,
    tol: f64,
    t: &Tolerances,
) -> Option<bool> {
    let point = body.point(vertex).ok()?;
    let parallel = 1.0 - t.angular.max(1.0e-12);
    let mut at_vertex = BTreeSet::new();
    for (&other, faces) in edge_faces {
        if body.topo().edge_start(other) == Some(vertex)
            || body.topo().edge_end(other) == Some(vertex)
        {
            at_vertex.extend(faces.iter().copied());
        }
    }
    let mut open = None;
    for face in at_vertex.into_iter().filter(|face| !sides.contains(face)) {
        let geometry = body.face(face).ok()?;
        let Surface::Plane(plane) = &geometry.surface else {
            return None;
        };
        let raw = plane.normal().try_normalize(1.0e-12)?;
        if raw.dot(&out).abs() < parallel || (point - plane.origin()).dot(&raw).abs() > 10.0 * tol {
            return None;
        }
        let outward = body.face_outward_normal(face, raw);
        let this = outward.dot(&out) > 0.0;
        if open.is_some_and(|open| open != this) {
            return None;
        }
        open = Some(this);
    }
    Some(open? == convex)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::boolean::BoolOp;
    use crate::builder::boolean_with_builder;
    use std::f64::consts::PI;

    fn t() -> Tolerances {
        Tolerances::spike()
    }

    fn volume(body: &Body) -> f64 {
        assert_eq!(body.topo().len_solids(), 1);
        ocad_topoalgo::solid_volume(body, SolidId(0), &t()).unwrap()
    }

    /// The straight edge of `body` through `point`.
    fn edge_at(body: &Body, point: [f64; 3]) -> EdgeId {
        let point = Point3::from(point);
        (0..body.topo().len_edges() as u32)
            .map(EdgeId)
            .find(|&edge| {
                let (Some(a), Some(b)) = (body.topo().edge_start(edge), body.topo().edge_end(edge))
                else {
                    return false;
                };
                let (a, b) = (body.point(a).unwrap(), body.point(b).unwrap());
                let along = (point - a).dot(&(b - a)) / (b - a).norm_squared();
                matches!(body.edge(edge).unwrap().curve, Curve3::Line(_))
                    && (0.0..=1.0).contains(&along)
                    && (a + (b - a) * along - point).norm() < 1.0e-9
            })
            .expect("an edge through the point")
    }

    fn placed(body: &Body, rotation: nalgebra::Matrix3<f64>, at: [f64; 3]) -> Body {
        ocad_build::transformed_body(body, &ocad_math::Rigid3::new(rotation, Vector3::from(at)))
    }

    /// A boss overhanging a block: each line where they meet turns from
    /// concave to convex, and the rounds stop square there on either side.
    #[test]
    fn rounds_stop_where_their_edge_turns_from_convex_to_concave() {
        let block = ocad_build::prim::box_solid([-10.0, -10.0, 0.0], 20.0, 20.0, 10.0).unwrap();
        let boss = ocad_build::prim::box_solid([5.0, -5.0, 10.0], 10.0, 10.0, 5.0).unwrap();
        let base = boolean_with_builder(BoolOp::Fuse, &block, &boss, &t()).unwrap();
        let spandrel = 1.0 - PI / 4.0;
        for (points, sign) in [
            (
                vec![
                    [12.0, 5.0, 10.0],
                    [12.0, -5.0, 10.0],
                    [10.0, 7.0, 10.0],
                    [10.0, -7.0, 10.0],
                ],
                -1.0,
            ),
            (
                vec![[7.0, 5.0, 10.0], [7.0, -5.0, 10.0], [10.0, 1.0, 10.0]],
                1.0,
            ),
        ] {
            let edges: Vec<_> = points.into_iter().map(|p| edge_at(&base, p)).collect();
            let round = crate::fillet(&base, &edges, 1.0, &t()).unwrap();
            let want = 4500.0 + sign * 20.0 * spandrel;
            assert!((volume(&round) - want).abs() < 1.0e-6, "{}", volume(&round));
        }
    }

    /// Two upright edges of a box whose third upright edge is already
    /// round, rounded in one call: the earlier round makes the solid
    /// curved, the two new rounds each take `(1 − π/4) r²` of the section
    /// along the box's height.
    #[test]
    fn edges_of_a_part_rounded_before_take_their_own_rounds() {
        let plain = ocad_build::prim::box_solid([0.0; 3], 10.0, 8.0, 5.0).unwrap();
        let once = crate::fillet(&plain, &[edge_at(&plain, [0.0, 0.0, 2.5])], 1.0, &t()).unwrap();
        let edges = [
            edge_at(&once, [10.0, 8.0, 2.5]),
            edge_at(&once, [10.0, 0.0, 2.5]),
        ];
        let twice = crate::fillet(&once, &edges, 1.5, &t()).unwrap();
        let expected = 400.0 - (1.0 - PI / 4.0) * (1.0 + 2.0 * 1.5 * 1.5) * 5.0;
        assert!(
            (volume(&twice) - expected).abs() < 1.0e-6,
            "{} against {expected}",
            volume(&twice)
        );
        assert_eq!(twice.topo().len_faces(), 9);
    }

    /// The foot of a wall standing on a plate, the wall bored through:
    /// the concave round fills `(1 − π/4) r²` of the section along the
    /// wall's length and ends flush with the plate's sides.
    #[test]
    fn a_wall_foot_is_filled_on_a_bored_part() {
        let plate = ocad_build::prim::box_solid([0.0, 0.0, -4.0], 24.0, 12.0, 4.0).unwrap();
        let wall = ocad_build::prim::box_solid([12.0, 0.0, 0.0], 3.0, 12.0, 9.0).unwrap();
        let rod = ocad_build::prim::cylinder_solid(2.0, 8.0).unwrap();
        let along_x = nalgebra::Matrix3::new(0.0, 0.0, 1.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0);
        let rod = placed(&rod, along_x, [9.0, 6.0, 5.0]);
        let stand = boolean_with_builder(BoolOp::Fuse, &plate, &wall, &t()).unwrap();
        let part = boolean_with_builder(BoolOp::Cut, &stand, &rod, &t()).unwrap();
        let before = volume(&part);
        let round = crate::fillet(&part, &[edge_at(&part, [12.0, 7.0, 0.0])], 1.5, &t()).unwrap();
        let expected = before + (1.0 - PI / 4.0) * 1.5 * 1.5 * 12.0;
        assert!(
            (volume(&round) - expected).abs() < 1.0e-6,
            "{} against {expected}",
            volume(&round)
        );
    }

    /// A half-round bar: the straight edges where its flat meets its round
    /// side, chamfered and filleted. The chamfer's section is the triangle
    /// to the two points at the straight distance plus the circle's
    /// segment over the chord on the round; the fillet's is measured on a
    /// fine polygon of its boundary.
    #[test]
    fn edges_between_a_flat_and_a_round_take_chamfers_and_fillets() {
        let (radius, length) = (5.0, 6.0);
        let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
        let diameter = segment(Point2::new(-radius, 0.0), Point2::new(radius, 0.0))
            .unwrap()
            .0;
        let round = arc(Point2::origin(), radius, 0.0, PI).unwrap().0;
        let profile = crate::operations::Profile::new(plane, vec![vec![diameter, round]]);
        let bar = crate::operations::extrude(
            &profile,
            Vector3::z(),
            length,
            &crate::operations::ExtrudeOptions::default(),
            &t(),
        )
        .unwrap();
        let before = volume(&bar);
        let edges = [
            edge_at(&bar, [radius, 0.0, 1.0]),
            edge_at(&bar, [-radius, 0.0, 1.0]),
        ];

        let d = 1.0;
        let cut = crate::chamfer(&bar, &edges, crate::ChamferSpec::Symmetric(d), &t()).unwrap();
        let x = radius - d * d / (2.0 * radius);
        let y = (radius * radius - x * x).sqrt();
        let theta = 2.0 * (d / (2.0 * radius)).asin();
        let section = 0.5 * d * y + 0.5 * radius * radius * (theta - theta.sin());
        let expected = before - 2.0 * section * length;
        assert!(
            (volume(&cut) - expected).abs() < 1.0e-6,
            "{} against {expected}",
            volume(&cut)
        );

        // The flat-to-round edge's fillet through this path alone (the
        // dispatcher has a dedicated path for it).
        let r = 1.0;
        let rounded = try_blend_by_tool(
            &bar,
            &edges[..1],
            BlendSpec::Fillet { radius: r },
            None,
            &t(),
        )
        .unwrap()
        .expect("the round of the flat-to-round edge");
        let cx = ((radius - r) * (radius - r) - r * r).sqrt();
        let on_round = Point2::new(cx, r) * (radius / (radius - r));
        let mut boundary = vec![Point2::new(radius, 0.0), Point2::new(cx, 0.0)];
        let n = 20_000;
        let a0 = -PI / 2.0;
        let a1 = (on_round.y - r).atan2(on_round.x - cx);
        for k in 1..n {
            let a = a0 + (a1 - a0) * k as f64 / n as f64;
            boundary.push(Point2::new(cx + r * a.cos(), r + r * a.sin()));
        }
        let b0 = on_round.y.atan2(on_round.x);
        for k in 0..n {
            let a = b0 * (1.0 - k as f64 / n as f64);
            boundary.push(Point2::new(radius * a.cos(), radius * a.sin()));
        }
        let mut twice_area = 0.0;
        for (i, p) in boundary.iter().enumerate() {
            let q = boundary[(i + 1) % boundary.len()];
            twice_area += p.x * q.y - q.x * p.y;
        }
        let expected = before - 0.5 * twice_area.abs() * length;
        assert!(
            (volume(&rounded) - expected).abs() < 1.0e-6,
            "{} against {expected}",
            volume(&rounded)
        );
    }
}
