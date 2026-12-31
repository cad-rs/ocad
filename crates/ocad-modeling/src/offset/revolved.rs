//! Outward round offset of a solid of revolution, built in closed form.
//!
//! A point's nearest point on a solid of revolution `S` lies in the point's
//! own meridian half-plane: turning any point of `S` about the axis into
//! that half-plane brings it no farther. So `S` grown by `d` is its
//! meridian section `M` grown by `d` within the half-plane, turned about
//! the axis. In the half-plane, with `M`'s boundary run counter-clockwise:
//! each segment moves out by `d`; a convex arc grows to radius `ρ + d` and
//! a concave one shrinks to `ρ − d` about the same centre or, where `d`
//! passes `ρ`, closes to the sharp corner where the moved segments beside
//! it meet; a convex corner takes an arc of radius `d` about it, a concave
//! one stays sharp where the moved pieces meet; and where the boundary
//! meets the axis at a point, the moved piece either turns round that
//! point by an arc of radius `d` up to the axis (the ball about a cone's
//! apex) or, where it leans the other way, meets the axis itself. A section
//! clear of the axis that grows across it is cut off there: its hole fills.
//!
//! That is local. The construction is certified globally: points along
//! every piece of the grown section are tested to lie `d` from `M` and no
//! nearer, so a section whose growth folds onto itself is refused. The
//! section read off the solid is checked against its volume (Pappus), the
//! grown one is turned by the revolve operation, and the result is checked
//! closed and against the grown section's volume. Any solid this does not
//! hold for is left to the general offset.

use std::collections::BTreeMap;
use std::f64::consts::TAU;

use nalgebra::{Point2, Point3, Vector2, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_geom::{Circle2, Curve2, Line2, Plane, TrimmedCurve2};
use ocad_math::Tolerances;
use ocad_math::deterministic::{atan2, cos, sin};
use ocad_topo::{EdgeId, FaceId, SolidId, VertexId};

use super::drilled::{Read, vertex_point};
use super::prism_shell::Piece;
use super::{OffsetSheetRecord, SheetClass, SheetRole};

/// How nearly parallel two directions must be to count as one.
const PARALLEL: f64 = 1.0e-9;

/// How nearly two pieces must share their direction where they meet to
/// count as tangent there.
const TANGENT: f64 = 1.0e-7;

/// Samples taken along each grown piece to certify it.
const SAMPLES: usize = 16;

/// How far apart what must not meet, or coincide, must stay.
fn room(t: &Tolerances) -> f64 {
    10.0 * t.linear
}

/// The meridian section read off a solid of revolution, in `(ρ, z)`: out
/// from the axis and along it. `pieces` run counter-clockwise, each with
/// the face it turns into; an open section runs from the axis back to it.
#[derive(Debug, Clone)]
struct Meridian {
    origin: Point3<f64>,
    axis: Vector3<f64>,
    x: Vector3<f64>,
    pieces: Vec<(Piece, FaceId)>,
    closed: bool,
}

/// What a piece of the grown section comes from: a piece of the section,
/// the corner at the start of a piece, or an end on the axis (the first
/// or the last).
#[derive(Debug, Clone, Copy, PartialEq)]
enum Origin {
    Piece(usize),
    Corner(usize),
    End(usize),
}

/// `body` grown by `distance` with round joins where it is a solid of
/// revolution whose section grows without folding onto itself; a negative
/// `distance` shrinks it, to the points that far inside. `None` for any
/// other solid and where a check fails: the caller's error stands.
pub(super) fn grown_revolved(
    body: &Body,
    distance: f64,
    t: &Tolerances,
) -> Option<(Body, Vec<OffsetSheetRecord>)> {
    if !(distance.is_finite() && distance.abs() > room(t)) {
        return None;
    }
    let meridian = match read_meridian(body, t) {
        Ok(meridian) => meridian,
        Err(reason) => {
            crate::trace!("offset-revolved", "not a solid of revolution: {reason}");
            return None;
        }
    };
    let grown = match grow(&meridian, distance, t) {
        Ok(grown) => grown,
        Err(reason) => {
            crate::trace!("offset-revolved", "refused: {reason}");
            return None;
        }
    };
    match build(body, &meridian, &grown, distance, t) {
        Ok(result) => Some(result),
        Err(reason) => {
            crate::trace!("offset-revolved", "construction failed: {reason}");
            None
        }
    }
}

/// `(ρ, z)` of a point about the axis.
fn meridian_point(origin: Point3<f64>, axis: Vector3<f64>, p: Point3<f64>) -> Point2<f64> {
    let d = p - origin;
    let z = d.dot(&axis);
    Point2::new((d - axis * z).norm(), z)
}

/// Whether a point lies on the axis line.
fn on_axis(origin: Point3<f64>, axis: Vector3<f64>, p: Point3<f64>, t: &Tolerances) -> bool {
    meridian_point(origin, axis, p).x <= room(t)
}

/// The axis of the first face that has one: a cylinder's, a cone's or a
/// torus's; or, for a solid of spheres and planes, a plane's normal
/// through a sphere's centre.
fn find_axis(body: &Body) -> Read<(Point3<f64>, Vector3<f64>)> {
    let mut sphere = None;
    let mut normal = None;
    for index in 0..body.topo().len_faces() as u32 {
        let geometry = body
            .face(FaceId(index))
            .map_err(|_| "a face has no geometry")?;
        match &geometry.surface {
            Surface::Cylinder(c) => return Ok((c.origin(), c.axis())),
            Surface::Cone(c) => return Ok((c.apex(), c.axis())),
            Surface::Torus(c) => return Ok((c.center(), c.z_dir())),
            Surface::Sphere(s) => sphere = sphere.or(Some(s.center())),
            Surface::Plane(p) => normal = normal.or(Some(p.normal())),
            _ => return Err("a face that is not turned about an axis"),
        }
    }
    match (sphere, normal) {
        (Some(centre), Some(normal)) => Ok((centre, normal)),
        _ => Err("no face that names an axis"),
    }
}

/// The face's seam along its meridian: the edge its loops use twice, on a
/// whole torus the one of the two that is no circle about the axis.
fn seam(body: &Body, face: FaceId, axis: Vector3<f64>) -> Read<EdgeId> {
    let loops = body.topo().face_loops(face).ok_or("a face has no loops")?;
    let mut counts: std::collections::BTreeMap<EdgeId, usize> = Default::default();
    for loop_ in loops {
        for use_ in &loop_.uses {
            *counts.entry(use_.edge).or_default() += 1;
        }
    }
    let latitude = |edge: EdgeId| {
        body.edge(edge).is_ok_and(
            |g| matches!(&g.curve, Curve3::Circle(c) if c.normal().cross(&axis).norm() <= PARALLEL),
        )
    };
    let mut seams = counts
        .iter()
        .filter(|&(&e, &n)| n == 2 && !latitude(e))
        .map(|(&e, _)| e);
    let first = seams.next().ok_or("a turned face with no seam")?;
    if seams.next().is_some() {
        return Err("a turned face with two seams");
    }
    Ok(first)
}

/// Checks that every edge of `face` other than its seam is a whole circle
/// about the axis, or a point on it.
fn latitudes_only(
    body: &Body,
    face: FaceId,
    seam: Option<EdgeId>,
    origin: Point3<f64>,
    axis: Vector3<f64>,
    t: &Tolerances,
) -> Read<Vec<(f64, f64)>> {
    let loops = body.topo().face_loops(face).ok_or("a face has no loops")?;
    let mut circles = Vec::new();
    for loop_ in loops {
        for use_ in &loop_.uses {
            if Some(use_.edge) == seam {
                continue;
            }
            let geometry = body
                .edge(use_.edge)
                .map_err(|_| "an edge has no geometry")?;
            if geometry.degenerated {
                let vertex = body
                    .topo()
                    .edge_start(use_.edge)
                    .ok_or("an edge has no start")?;
                if !on_axis(origin, axis, vertex_point(body, vertex)?, t) {
                    return Err("a degenerate edge off the axis");
                }
                continue;
            }
            let Curve3::Circle(circle) = &geometry.curve else {
                return Err("a turned face bounded by other than circles");
            };
            if circle.normal().cross(&axis).norm() > PARALLEL
                || !on_axis(origin, axis, circle.center(), t)
                || ((geometry.range.1 - geometry.range.0).abs() - TAU).abs() > 1.0e-9
            {
                return Err("a circle that is not a whole turn about the axis");
            }
            circles.push((circle.radius(), (circle.center() - origin).dot(&axis)));
        }
    }
    Ok(circles)
}

/// Reads the meridian section off `body`, or says why it is not a solid of
/// revolution.
fn read_meridian(body: &Body, t: &Tolerances) -> Read<Meridian> {
    if body.topo().len_solids() != 1 {
        return Err("not one solid");
    }
    let solid = body.solid(SolidId(0)).map_err(|_| "no solid")?;
    if !solid.voids.is_empty() {
        return Err("a solid with voids");
    }
    let (origin, axis) = find_axis(body)?;
    let axis = axis.normalize();
    let mut pieces: Vec<(Piece, FaceId)> = Vec::new();
    for index in 0..body.topo().len_faces() as u32 {
        let face = FaceId(index);
        if body
            .topo()
            .face_internal_loops(face)
            .is_some_and(|loops| !loops.is_empty())
        {
            return Err("a face with internal loops");
        }
        let geometry = body.face(face).map_err(|_| "a face has no geometry")?;
        let coaxial = |dir: Vector3<f64>, at: Point3<f64>| {
            dir.cross(&axis).norm() <= PARALLEL && on_axis(origin, axis, at, t)
        };
        match &geometry.surface {
            Surface::Plane(plane) => {
                if plane.normal().cross(&axis).norm() > PARALLEL {
                    return Err("a plane not square to the axis");
                }
                let circles = latitudes_only(body, face, None, origin, axis, t)?;
                let z = (plane.origin() - origin).dot(&axis);
                let (inner, outer) = match circles[..] {
                    [(r, _)] => (0.0, r),
                    [(a, _), (b, _)] => (a.min(b), a.max(b)),
                    _ => return Err("a plane face that is not a disc or a ring"),
                };
                if circles.iter().any(|&(_, cz)| (cz - z).abs() > room(t)) {
                    return Err("a plane face's circles off its plane");
                }
                pieces.push((
                    Piece::Segment {
                        from: Point2::new(inner, z),
                        to: Point2::new(outer, z),
                    },
                    face,
                ));
                continue;
            }
            Surface::Cylinder(c) if coaxial(c.axis(), c.origin()) => {}
            Surface::Cone(c) if coaxial(c.axis(), c.apex()) => {}
            Surface::Torus(c) if coaxial(c.z_dir(), c.center()) => {}
            Surface::Sphere(s) if on_axis(origin, axis, s.center(), t) => {}
            _ => return Err("a face not turned about the axis"),
        }
        let seam = seam(body, face, axis)?;
        latitudes_only(body, face, Some(seam), origin, axis, t)?;
        let edge = body.edge(seam).map_err(|_| "an edge has no geometry")?;
        let (start, end) = (
            body.topo().edge_start(seam).ok_or("an edge has no start")?,
            body.topo().edge_end(seam).ok_or("an edge has no end")?,
        );
        let (from, to) = (
            meridian_point(origin, axis, vertex_point(body, start)?),
            meridian_point(origin, axis, vertex_point(body, end)?),
        );
        let piece = match &edge.curve {
            Curve3::Line(line) => {
                // A ruling: in the half-plane of its points.
                let mid = line.point(0.5 * (edge.range.0 + edge.range.1));
                let radial = (mid - origin) - axis * (mid - origin).dot(&axis);
                if radial.norm() > room(t)
                    && line.derivative().dot(&axis.cross(&radial)).abs() > PARALLEL
                {
                    return Err("a seam line out of its meridian half-plane");
                }
                Piece::Segment { from, to }
            }
            Curve3::Circle(circle) => {
                let n = circle.normal();
                let mid = circle.point(0.5 * (edge.range.0 + edge.range.1));
                let radial = (mid - origin) - axis * (mid - origin).dot(&axis);
                if radial.norm() <= room(t) {
                    return Err("a seam arc whose middle is on the axis");
                }
                let e = radial.normalize();
                if n.dot(&axis).abs() > PARALLEL || n.cross(&axis.cross(&e)).norm() > PARALLEL {
                    return Err("a seam arc out of its meridian plane");
                }
                let c = circle.center() - origin;
                let centre = Point2::new(c.dot(&e), c.dot(&axis));
                let turn = if n.dot(&e.cross(&axis)) > 0.0 {
                    1.0
                } else {
                    -1.0
                };
                Piece::Arc {
                    centre,
                    radius: circle.radius(),
                    from,
                    to,
                    span: (edge.range.1 - edge.range.0) * turn,
                }
            }
            _ => return Err("a seam that is neither a line nor an arc"),
        };
        pieces.push((piece, face));
    }
    let (pieces, closed) = chain(pieces, t)?;
    let reference = (0..3)
        .map(|k| Vector3::ith(k, 1.0))
        .find(|v: &Vector3<f64>| v.cross(&axis).norm() > 0.5)
        .ok_or("no direction square to the axis")?;
    let x = (reference - axis * reference.dot(&axis)).normalize();
    let meridian = Meridian {
        origin,
        axis,
        x,
        pieces,
        closed,
    };
    // The section turned is the solid.
    let volume = ocad_topoalgo::solid_volume(body, SolidId(0), t)
        .map_err(|_| "the solid's volume cannot be measured")?;
    let want = turned_volume(meridian.pieces.iter().map(|(p, _)| p));
    if (volume - want).abs() > 1.0e-9 * want.abs().max(1.0) {
        return Err("the solid is not its section turned");
    }
    Ok(meridian)
}

/// Chains the pieces end to end, counter-clockwise: from the axis back to
/// it where the section touches the axis, or round a closed loop.
fn chain(mut free: Vec<(Piece, FaceId)>, t: &Tolerances) -> Read<(Vec<(Piece, FaceId)>, bool)> {
    let near = |a: Point2<f64>, b: Point2<f64>| (a - b).norm() <= room(t);
    let axial = |p: Point2<f64>| p.x <= room(t);
    // Start at a piece with an end on the axis, from that end.
    let start = free
        .iter()
        .position(|(p, _)| axial(p.start()) || axial(p.end()));
    let mut path = Vec::with_capacity(free.len());
    let closed = start.is_none();
    let first = free.remove(start.unwrap_or(0));
    let first = if !closed && !axial(first.0.start()) {
        (first.0.reversed(), first.1)
    } else {
        first
    };
    path.push(first);
    while !free.is_empty() {
        let at = path.last().map(|(p, _)| p.end()).ok_or("an empty path")?;
        if !closed && axial(at) {
            return Err("a section that touches the axis more than twice");
        }
        let next = free
            .iter()
            .position(|(p, _)| near(p.start(), at) || near(p.end(), at))
            .ok_or("a section whose pieces do not chain")?;
        let (piece, face) = free.remove(next);
        path.push(if near(piece.start(), at) {
            (piece, face)
        } else {
            (piece.reversed(), face)
        });
    }
    let (head, tail) = (path[0].0.start(), path[path.len() - 1].0.end());
    if closed && !near(head, tail) {
        return Err("a closed section that does not close");
    }
    if !closed && !axial(tail) {
        return Err("an open section that does not end on the axis");
    }
    // Counter-clockwise: the closing run down the axis adds no area.
    let twice: f64 = path.iter().map(|(p, _)| p.twice_area()).sum::<f64>()
        + if closed {
            0.0
        } else {
            tail.x * head.y - tail.y * head.x
        };
    if twice < 0.0 {
        path = path
            .iter()
            .rev()
            .map(|&(p, face)| (p.reversed(), face))
            .collect();
    }
    Ok((path, closed))
}

/// `2π ∮ ρ²/2 dz`: the volume a counter-clockwise section turns out
/// (Pappus), the run down the axis adding none.
fn turned_volume<'a>(pieces: impl Iterator<Item = &'a Piece>) -> f64 {
    let mut sum = 0.0;
    for piece in pieces {
        sum += match *piece {
            Piece::Segment { from, to } => {
                let (dr, dz) = (to.x - from.x, to.y - from.y);
                0.5 * dz * (from.x * from.x + from.x * dr + dr * dr / 3.0)
            }
            Piece::Arc {
                centre,
                radius,
                from,
                span,
                ..
            } => {
                let a0 = atan2(from.y - centre.y, from.x - centre.x);
                let a1 = a0 + span;
                let c = centre.x;
                let s1 = |a: f64| sin(a);
                let s2 = |a: f64| a / 2.0 + sin(2.0 * a) / 4.0;
                let s3 = |a: f64| sin(a) - sin(a).powi(3) / 3.0;
                0.5 * radius
                    * (c * c * (s1(a1) - s1(a0))
                        + 2.0 * c * radius * (s2(a1) - s2(a0))
                        + radius * radius * (s3(a1) - s3(a0)))
            }
        };
    }
    TAU * sum
}

/// The outward normal of a counter-clockwise boundary running along `u`.
fn outward(u: Vector2<f64>) -> Vector2<f64> {
    Vector2::new(u.y, -u.x)
}

fn cross(a: Vector2<f64>, b: Vector2<f64>) -> f64 {
    a.x * b.y - a.y * b.x
}

/// Where two lines, each through a point along a direction, meet.
fn meet(p: Point2<f64>, u: Vector2<f64>, q: Point2<f64>, v: Vector2<f64>) -> Read<Point2<f64>> {
    let det = cross(u, v);
    if det.abs() <= TANGENT {
        return Err("parallel lines do not meet");
    }
    Ok(p + u * (cross(q - p, v) / det))
}

/// The arc of radius `r` about `centre` from direction `a` to direction
/// `b`, turning counter-clockwise where `ccw`, else clockwise.
fn corner_arc(centre: Point2<f64>, r: f64, a: Vector2<f64>, b: Vector2<f64>, ccw: bool) -> Piece {
    let span = atan2(cross(a, b), a.dot(&b));
    let span = match (ccw, span < 0.0) {
        (true, true) => span + TAU,
        (false, false) => span - TAU,
        _ => span,
    };
    Piece::Arc {
        centre,
        radius: r,
        from: centre + a * r,
        to: centre + b * r,
        span,
    }
}

/// A piece's start and end moved out by `d`, and the line it moves along
/// where it is straight.
fn moved_line(piece: &Piece, d: f64) -> Option<(Point2<f64>, Vector2<f64>)> {
    match *piece {
        Piece::Segment { from, to } => {
            let u = (to - from).normalize();
            Some((from + outward(u) * d, u))
        }
        Piece::Arc { .. } => None,
    }
}

/// The point at `s` in `[0, 1]` along a piece.
fn along(piece: &Piece, s: f64) -> Point2<f64> {
    match *piece {
        Piece::Segment { from, to } => from + (to - from) * s,
        Piece::Arc {
            centre,
            radius,
            from,
            span,
            ..
        } => {
            let a = atan2(from.y - centre.y, from.x - centre.x) + span * s;
            centre + Vector2::new(cos(a), sin(a)) * radius
        }
    }
}

/// The distance from `p` to a piece.
fn distance_to(piece: &Piece, p: Point2<f64>) -> f64 {
    match *piece {
        Piece::Segment { from, to } => {
            let u = to - from;
            let s = ((p - from).dot(&u) / u.norm_squared()).clamp(0.0, 1.0);
            (p - (from + u * s)).norm()
        }
        Piece::Arc {
            centre,
            radius,
            from,
            to,
            span,
        } => {
            let a0 = atan2(from.y - centre.y, from.x - centre.x);
            let a = atan2(p.y - centre.y, p.x - centre.x);
            let mut rel = (a - a0) * span.signum();
            rel = rel.rem_euclid(TAU);
            if rel <= span.abs() {
                ((p - centre).norm() - radius).abs()
            } else {
                (p - from).norm().min((p - to).norm())
            }
        }
    }
}

/// The meridian grown by `d` (shrunk where `d` is negative), each piece
/// with what it comes from. Shrinking mirrors growing: convex and concave
/// trade places, and the arcs at corners turn clockwise.
fn grow(meridian: &Meridian, d: f64, t: &Tolerances) -> Read<Vec<(Piece, Origin)>> {
    let (e, sign, ccw) = (d.abs(), d.signum(), d > 0.0);
    let pieces: Vec<Piece> = meridian.pieces.iter().map(|&(p, _)| p).collect();
    let n = pieces.len();
    let closed = meridian.closed;
    let index = |k: isize| k.rem_euclid(n as isize) as usize;
    // Arcs that close up: concave ones grown, convex ones shrunk, past
    // their radius.
    let closes: Vec<bool> = pieces
        .iter()
        .map(|p| matches!(*p, Piece::Arc { radius, span, .. } if radius + d * span.signum() < 0.0))
        .collect();
    for (k, piece) in pieces.iter().enumerate() {
        if let Piece::Arc { radius, span, .. } = *piece {
            if (radius + d * span.signum()).abs() <= room(t) {
                return Err("an arc whose radius is the distance");
            }
        }
        if closes[k] {
            let ends = !closed && (k == 0 || k == n - 1);
            let (before, after) = (pieces[index(k as isize - 1)], pieces[index(k as isize + 1)]);
            let tangent = |a: &Piece, b: &Piece, p: Point2<f64>| {
                let (u, v) = (a.tangent(p), b.tangent(p));
                cross(u, v).abs() <= TANGENT && u.dot(&v) > 0.0
            };
            if ends
                || !matches!(before, Piece::Segment { .. })
                || !matches!(after, Piece::Segment { .. })
                || !tangent(&before, piece, piece.start())
                || !tangent(piece, &after, piece.end())
            {
                return Err("an arc that closes up between other than tangent segments");
            }
        }
    }
    // The grown start of each kept piece, and the corner arc before it.
    let mut starts: Vec<Option<Point2<f64>>> = vec![None; n];
    let mut ends: Vec<Option<Point2<f64>>> = vec![None; n];
    let mut corners: Vec<Option<Piece>> = vec![None; n];
    let moved_point = |piece: &Piece, p: Point2<f64>| -> Point2<f64> {
        match *piece {
            Piece::Arc {
                centre,
                radius,
                span,
                ..
            } => {
                let grown = radius + d * span.signum();
                centre + (p - centre) * (grown / radius)
            }
            Piece::Segment { .. } => p + outward(piece.tangent(p)) * d,
        }
    };
    for k in 0..n {
        if closes[k] || (!closed && k == 0) {
            continue;
        }
        let piece = pieces[k];
        let at = piece.start();
        let (before_index, before_closes) = (index(k as isize - 1), closes[index(k as isize - 1)]);
        if before_closes {
            let before = pieces[index(k as isize - 2)];
            let (p, u) = moved_line(&before, d).ok_or("a closing arc after an arc")?;
            let (q, v) = moved_line(&piece, d).ok_or("a closing arc before an arc")?;
            let corner = meet(p, u, q, v)?;
            starts[k] = Some(corner);
            ends[index(k as isize - 2)] = Some(corner);
            continue;
        }
        let before = pieces[before_index];
        let (u, v) = (before.tangent(at), piece.tangent(at));
        let turn = cross(u, v);
        if turn.abs() <= TANGENT && u.dot(&v) > 0.0 {
            let point = match piece {
                Piece::Arc { .. } => moved_point(&piece, at),
                Piece::Segment { .. } => moved_point(&before, at),
            };
            starts[k] = Some(point);
            ends[before_index] = Some(point);
        } else if turn * sign > 0.0 {
            // Convex grown, or concave shrunk: an arc about the corner.
            let arc = corner_arc(at, e, outward(u) * sign, outward(v) * sign, ccw);
            ends[before_index] = Some(arc.start());
            starts[k] = Some(arc.end());
            corners[k] = Some(arc);
        } else {
            let (p, u) = moved_line(&before, d).ok_or("a concave corner at an arc")?;
            let (q, v) = moved_line(&piece, d).ok_or("a concave corner at an arc")?;
            let corner = meet(p, u, q, v)?;
            starts[k] = Some(corner);
            ends[before_index] = Some(corner);
        }
    }
    // The ends on the axis: turn round them to the axis, or meet it.
    let mut head = None;
    let mut tail = None;
    if !closed {
        let first = pieces[0];
        let at = first.start();
        let normal = outward(first.tangent(at));
        let down = Vector2::new(0.0, -1.0);
        if normal.x * sign > TANGENT {
            let arc = corner_arc(at, e, down * sign, normal * sign, ccw);
            starts[0] = Some(arc.end());
            head = Some(arc);
        } else if normal.x * sign >= -TANGENT {
            starts[0] = Some(Point2::new(0.0, at.y + normal.y * d));
        } else {
            let (p, u) = moved_line(&first, d).ok_or("an arc that leans across the axis")?;
            starts[0] = Some(meet(p, u, Point2::new(0.0, 0.0), Vector2::new(0.0, 1.0))?);
        }
        let last = pieces[n - 1];
        let at = last.end();
        let normal = outward(last.tangent(at));
        let up = Vector2::new(0.0, 1.0);
        if normal.x * sign > TANGENT {
            let arc = corner_arc(at, e, normal * sign, up * sign, ccw);
            ends[n - 1] = Some(arc.start());
            tail = Some(arc);
        } else if normal.x * sign >= -TANGENT {
            ends[n - 1] = Some(Point2::new(0.0, at.y + normal.y * d));
        } else {
            let (p, u) = moved_line(&last, d).ok_or("an arc that leans across the axis")?;
            ends[n - 1] = Some(meet(p, u, Point2::new(0.0, 0.0), Vector2::new(0.0, 1.0))?);
        }
    }
    let mut grown = Vec::with_capacity(2 * n + 2);
    if let Some(arc) = head {
        grown.push((arc, Origin::End(0)));
    }
    for k in 0..n {
        if let Some(arc) = corners[k] {
            grown.push((arc, Origin::Corner(k)));
        }
        if closes[k] {
            continue;
        }
        let (from, to) = (
            starts[k].ok_or("a piece with no start")?,
            ends[k].ok_or("a piece with no end")?,
        );
        let piece = match pieces[k] {
            Piece::Segment { from: a, to: b } => {
                let u = (b - a).normalize();
                let along = (to - from).dot(&u);
                if along <= room(t) || ((to - from).norm() - along).abs() > room(t) {
                    return Err("a segment the growth loses");
                }
                Piece::Segment { from, to }
            }
            Piece::Arc {
                centre,
                radius,
                span,
                ..
            } => Piece::Arc {
                centre,
                radius: radius + d * span.signum(),
                from,
                to,
                span,
            },
        };
        grown.push((piece, Origin::Piece(k)));
    }
    if let Some(arc) = tail {
        grown.push((arc, Origin::End(1)));
    }
    if closed {
        grown = clip_to_axis(grown, t)?;
    }
    // Certify: every grown piece lies `|d|` from the section's boundary,
    // no nearer, and off the far side of the axis. The run along the axis
    // bounds the section, not the solid: it counts only for growing.
    let mut original = pieces.clone();
    if !closed && d > 0.0 {
        let (top, bottom) = (pieces[n - 1].end(), pieces[0].start());
        if (top - bottom).norm() > room(t) {
            original.push(Piece::Segment {
                from: top,
                to: bottom,
            });
        }
    }
    let scale = e.max(1.0);
    for (piece, _) in &grown {
        for k in 0..=SAMPLES {
            let p = along(piece, k as f64 / SAMPLES as f64);
            if p.x < -room(t) {
                return Err("a grown piece across the axis");
            }
            let nearest = original
                .iter()
                .map(|q| distance_to(q, p))
                .fold(f64::INFINITY, f64::min);
            if (nearest - e).abs() > 1.0e-8 * scale {
                crate::trace!(
                    "offset-revolved",
                    "a grown point {nearest} from the section, not {e}"
                );
                return Err("the grown section folds onto itself");
            }
        }
    }
    Ok(grown)
}

/// A closed section grown across the axis, cut open there: its hole is
/// filled, and the run between the cuts down the axis bounds no solid.
fn clip_to_axis(grown: Vec<(Piece, Origin)>, t: &Tolerances) -> Read<Vec<(Piece, Origin)>> {
    let mut runs: Vec<Vec<(Piece, Origin)>> = vec![Vec::new()];
    let mut clipped = false;
    for (piece, origin) in grown {
        // The parameters where the piece crosses the axis, in order.
        let mut cuts = vec![0.0];
        match piece {
            Piece::Segment { from, to } => {
                if (from.x < 0.0) != (to.x < 0.0) {
                    cuts.push(from.x / (from.x - to.x));
                }
            }
            Piece::Arc {
                centre,
                radius,
                from,
                span,
                ..
            } => {
                if centre.x.abs() < radius {
                    let rise = (radius * radius - centre.x * centre.x).sqrt();
                    let start = atan2(from.y - centre.y, from.x - centre.x);
                    for y in [-rise, rise] {
                        let turn = (atan2(y, -centre.x) - start) * span.signum();
                        cuts.push(turn.rem_euclid(TAU) / span.abs());
                    }
                }
            }
        }
        cuts.retain(|&s| s < 1.0);
        cuts.push(1.0);
        cuts.sort_by(f64::total_cmp);
        cuts.dedup_by(|a, b| *a - *b <= 1.0e-12);
        for pair in cuts.windows(2) {
            if along(&piece, 0.5 * (pair[0] + pair[1])).x < 0.0 {
                clipped = true;
                if runs.last().is_some_and(|run| !run.is_empty()) {
                    runs.push(Vec::new());
                }
                continue;
            }
            let end = |s: f64, whole: Point2<f64>| {
                if s == 0.0 || s == 1.0 {
                    whole
                } else {
                    Point2::new(0.0, along(&piece, s).y)
                }
            };
            let (from, to) = (end(pair[0], piece.start()), end(pair[1], piece.end()));
            let part = match piece {
                Piece::Segment { .. } => Piece::Segment { from, to },
                Piece::Arc {
                    centre,
                    radius,
                    span,
                    ..
                } => Piece::Arc {
                    centre,
                    radius,
                    from,
                    to,
                    span: span * (pair[1] - pair[0]),
                },
            };
            if let Some(run) = runs.last_mut() {
                run.push((part, origin));
            }
        }
    }
    runs.retain(|run| !run.is_empty());
    if !clipped {
        return runs.pop().ok_or("a section with no pieces");
    }
    // The section starts anywhere: its first run may go on from its last.
    let near = |a: Point2<f64>, b: Point2<f64>| (a - b).norm() <= room(t);
    if let [first, .., last] = &mut runs[..]
        && near(last[last.len() - 1].0.end(), first[0].0.start())
    {
        last.append(first);
        runs.remove(0);
    }
    let [run] = &mut runs[..] else {
        return Err("a section that crosses the axis more than twice");
    };
    // A whole circle cut at its start is one arc again.
    let mut joined: Vec<(Piece, Origin)> = Vec::new();
    for (piece, origin) in run.drain(..) {
        if let (
            Some((Piece::Arc { to, span, .. }, before)),
            Piece::Arc {
                to: next_to,
                span: next_span,
                ..
            },
        ) = (joined.last_mut(), piece)
            && *before == origin
        {
            *to = next_to;
            *span += next_span;
            continue;
        }
        joined.push((piece, origin));
    }
    Ok(joined)
}

/// The grown section as a profile on the half-plane `(x, axis)`.
fn profile(
    meridian: &Meridian,
    grown: &[(Piece, Origin)],
    t: &Tolerances,
) -> Read<crate::operations::Profile> {
    let plane = Plane::try_new(meridian.origin, meridian.x, meridian.axis)
        .map_err(|_| "the section's plane cannot be built")?;
    let mut curves = Vec::with_capacity(grown.len() + 1);
    let segment = |a: Point2<f64>, b: Point2<f64>| -> Read<Curve2> {
        let length = (b - a).norm();
        let line = Line2::try_new(a, b - a).map_err(|_| "a profile segment has no length")?;
        Ok(Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Line(line),
            u1: 0.0,
            u2: length,
            sense: true,
        })))
    };
    for (piece, _) in grown {
        curves.push(match *piece {
            Piece::Segment { from, to } => segment(from, to)?,
            Piece::Arc {
                centre,
                radius,
                from,
                span,
                ..
            } => {
                let circle = Circle2::try_new(centre, Vector2::x(), None, radius)
                    .map_err(|_| "a profile arc has no radius")?;
                let start = atan2(from.y - centre.y, from.x - centre.x);
                let (u1, u2, sense) = if span > 0.0 {
                    (start, start + span, true)
                } else {
                    (start + span, start, false)
                };
                Curve2::Trimmed(Box::new(TrimmedCurve2 {
                    basis: Curve2::Circle(circle),
                    u1,
                    u2,
                    sense,
                }))
            }
        });
    }
    let (top, bottom) = (grown[grown.len() - 1].0.end(), grown[0].0.start());
    if (top - bottom).norm() > room(t) {
        curves.push(segment(
            Point2::new(0.0, top.y),
            Point2::new(0.0, bottom.y),
        )?);
    }
    Ok(crate::operations::Profile::new(plane, vec![curves]))
}

/// `body` with its faces moved out by `moves` and run on to meet at sharp
/// corners, where it is a solid of revolution whose section keeps all its
/// pieces so; `None` for any other.
pub(super) fn sharp_revolved(
    body: &Body,
    moves: &BTreeMap<FaceId, f64>,
    t: &Tolerances,
) -> Option<Body> {
    let meridian = read_meridian(body, t).ok()?;
    let moved = match run_on(&meridian, moves, t) {
        Ok(moved) => moved,
        Err(reason) => {
            crate::trace!("offset-revolved", "refused: {reason}");
            return None;
        }
    };
    turned(&meridian, &moved, t).ok()
}

/// What a piece lies on, moved out by `d`.
#[derive(Debug, Clone, Copy)]
enum Carrier {
    Line(Point2<f64>, Vector2<f64>),
    Circle(Point2<f64>, f64),
}

impl Carrier {
    fn moved(piece: &Piece, d: f64, t: &Tolerances) -> Read<Self> {
        Ok(match *piece {
            Piece::Segment { from, to } => {
                let u = (to - from).normalize();
                Self::Line(from + outward(u) * d, u)
            }
            Piece::Arc {
                centre,
                radius,
                span,
                ..
            } => {
                let radius = radius + d * span.signum();
                if radius <= room(t) {
                    return Err("an arc that closes up");
                }
                Self::Circle(centre, radius)
            }
        })
    }

    /// The common point of two carriers nearest `near`.
    fn meets(self, other: Self, near: Point2<f64>) -> Read<Point2<f64>> {
        let apart = "moved pieces that no longer meet";
        let both = |foot: Point2<f64>, along: Vector2<f64>, squared: f64| {
            if squared < 0.0 {
                return Err(apart);
            }
            let reach = along * squared.sqrt();
            let (a, b) = (foot + reach, foot - reach);
            Ok(if (a - near).norm() <= (b - near).norm() {
                a
            } else {
                b
            })
        };
        match (self, other) {
            (Self::Line(p, u), Self::Line(q, v)) => meet(p, u, q, v),
            (Self::Line(p, u), Self::Circle(c, r)) | (Self::Circle(c, r), Self::Line(p, u)) => {
                let foot = p + u * (c - p).dot(&u);
                both(foot, u, r * r - (foot - c).norm_squared())
            }
            (Self::Circle(a, r), Self::Circle(b, s)) => {
                let between = b - a;
                let gap = between.norm();
                if gap <= f64::EPSILON * (r + s) {
                    return Err(apart);
                }
                let to = 0.5 * (gap + (r * r - s * s) / gap);
                let way = between / gap;
                both(a + way * to, outward(way), r * r - to * to)
            }
        }
    }
}

/// The section with each piece moved out by its face's distance and run on, or
/// cut back, to where it meets the next.
fn run_on(
    meridian: &Meridian,
    moves: &BTreeMap<FaceId, f64>,
    t: &Tolerances,
) -> Read<Vec<(Piece, Origin)>> {
    let mut left: Vec<usize> = (0..meridian.pieces.len()).collect();
    loop {
        match run_on_all(meridian, &left, moves, t)? {
            Kept::All(moved) => return Ok(moved),
            Kept::Not(k) if left.len() > 2 => {
                left.remove(k);
            }
            Kept::Not(_) => return Err("no two pieces are left"),
        }
    }
}

/// The pieces moved, or the first that closes on the way.
enum Kept {
    All(Vec<(Piece, Origin)>),
    Not(usize),
}

fn run_on_all(
    meridian: &Meridian,
    left: &[usize],
    moves: &BTreeMap<FaceId, f64>,
    t: &Tolerances,
) -> Read<Kept> {
    let pieces: Vec<(Piece, FaceId)> = left.iter().map(|&k| meridian.pieces[k]).collect();
    let by = |k: usize| moves.get(&pieces[k].1).copied().unwrap_or(0.0);
    let closes = |piece: &Piece, d: f64| matches!(*piece, Piece::Arc { radius, span, .. } if radius + d * span.signum() <= room(t));
    if let Some(k) = (0..pieces.len()).find(|&k| closes(&pieces[k].0, by(k))) {
        return Ok(Kept::Not(k));
    }
    let carriers: Vec<Carrier> = (0..pieces.len())
        .map(|k| Carrier::moved(&pieces[k].0, by(k), t))
        .collect::<Read<_>>()?;
    let axis = Carrier::Line(Point2::origin(), Vector2::new(0.0, 1.0));
    // Where piece `k` ends and the next begins.
    let after = |k: usize| -> Read<Point2<f64>> {
        let next = (k + 1) % pieces.len();
        let at = pieces[k].0.end();
        // Where a piece between them went, they do not touch yet.
        if (pieces[next].0.start() - at).norm() > room(t) {
            let middle = nalgebra::center(&at, &pieces[next].0.start());
            return carriers[k].meets(carriers[next], middle);
        }
        let (u, v) = (pieces[k].0.tangent(at), pieces[next].0.tangent(at));
        if cross(u, v).abs() <= TANGENT && u.dot(&v) > 0.0 {
            return if by(k) == by(next) {
                Ok(at + outward(u) * by(k))
            } else {
                Err("tangent pieces moved apart")
            };
        }
        carriers[k].meets(carriers[next], at)
    };
    let last = pieces.len() - 1;
    let mut out = Vec::new();
    for (k, (piece, _)) in pieces.iter().enumerate() {
        let from = match k {
            0 if !meridian.closed => carriers[0].meets(axis, piece.start())?,
            _ => after((k + last) % pieces.len())?,
        };
        let to = if k == last && !meridian.closed {
            carriers[last].meets(axis, piece.end())?
        } else {
            after(k)?
        };
        let moved = match (*piece, carriers[k]) {
            (Piece::Arc { span, .. }, Carrier::Circle(centre, radius)) => {
                let (a, b) = (from - centre, to - centre);
                let turn = atan2(cross(a, b), a.dot(&b));
                let turn = turn + TAU * ((span - turn) / TAU).round();
                if turn * span <= 0.0 || (to - from).norm() <= room(t) {
                    return Ok(Kept::Not(k));
                }
                Piece::Arc {
                    centre,
                    radius,
                    from,
                    to,
                    span: turn,
                }
            }
            (Piece::Segment { .. }, Carrier::Line(_, u)) => {
                if (to - from).dot(&u) <= room(t) {
                    return Ok(Kept::Not(k));
                }
                Piece::Segment { from, to }
            }
            _ => return Err("a piece off its carrier"),
        };
        out.push((moved, Origin::Piece(left[k])));
    }
    if out
        .iter()
        .any(|(p, _)| p.start().x < -room(t) || p.end().x < -room(t))
    {
        return Err("a piece across the axis");
    }
    Ok(Kept::All(out))
}

/// The section turned into a solid, checked closed and by its volume.
fn turned(meridian: &Meridian, grown: &[(Piece, Origin)], t: &Tolerances) -> Read<Body> {
    let profile = profile(meridian, grown, t)?;
    let result = crate::revolve::revolve_profile_with(
        &profile,
        meridian.origin,
        meridian.axis,
        TAU,
        true,
        t,
    )
    .map_err(|error| {
        crate::trace!("offset-revolved", "revolve: {error}");
        "the grown section does not turn"
    })?;
    super::validate_closed_result(&result, t).map_err(|_| "the result is not closed")?;
    let got = ocad_topoalgo::solid_volume(&result, SolidId(0), t)
        .map_err(|_| "the result's volume cannot be measured")?;
    let want = turned_volume(grown.iter().map(|(p, _)| p));
    if (got - want).abs() > 1.0e-8 * want.abs().max(1.0) {
        crate::trace!("offset-revolved", "volume {got} against {want}");
        return Err("the result's volume is not the grown section's");
    }
    Ok(result)
}

fn build(
    body: &Body,
    meridian: &Meridian,
    grown: &[(Piece, Origin)],
    d: f64,
    t: &Tolerances,
) -> Read<(Body, Vec<OffsetSheetRecord>)> {
    let result = turned(meridian, grown, t)?;
    // Each face from the piece of the grown section whose middle it holds.
    let middles: Vec<Point3<f64>> = grown
        .iter()
        .map(|(piece, _)| {
            let p = along(piece, 0.5);
            meridian.origin + meridian.x * p.x + meridian.axis * p.y
        })
        .collect();
    let mut records = Vec::with_capacity(result.topo().len_faces());
    for index in 0..result.topo().len_faces() as u32 {
        let face = FaceId(index);
        let geometry = result
            .face(face)
            .map_err(|_| "a result face has no geometry")?;
        let mut best = (f64::INFINITY, usize::MAX);
        for (k, &m) in middles.iter().enumerate() {
            let Ok((u, v)) = ocad_topoalgo::surface_to_uv(&geometry.surface, m) else {
                continue;
            };
            let Ok(on) = geometry.surface.point(u, v) else {
                continue;
            };
            let gap = (on - m).norm();
            if gap < best.0 {
                best = (gap, k);
            }
        }
        if best.0 > 1.0e-7 * d.max(1.0) {
            return Err("a result face from no piece of the grown section");
        }
        let (source_face, role) = origin_record(body, meridian, grown[best.1].1, d, t)?;
        records.push(OffsetSheetRecord {
            output_face: face,
            source_face,
            role,
            accuracy: ocad_geomalgo::OffsetAccuracy::Exact,
            bound: 0.0,
            tolerance: t.linear,
        });
    }
    Ok((result, records))
}

/// The source face and role of a grown piece's face.
fn origin_record(
    body: &Body,
    meridian: &Meridian,
    origin: Origin,
    d: f64,
    t: &Tolerances,
) -> Read<(FaceId, SheetRole)> {
    let n = meridian.pieces.len();
    let at = |p: Point2<f64>| meridian.origin + meridian.x * p.x + meridian.axis * p.y;
    match origin {
        Origin::Piece(k) => {
            let source = meridian.pieces[k].1;
            Ok((
                source,
                SheetRole::OffsetFace {
                    source,
                    displacement: d,
                    class: SheetClass::Regular,
                },
            ))
        }
        Origin::Corner(k) => {
            let (before, after) = (meridian.pieces[(k + n - 1) % n], meridian.pieces[k]);
            let p = after.0.start();
            let edge = latitude_between(body, meridian, before.1, after.1, p, t)?;
            Ok((after.1, SheetRole::RoundEdge { edge }))
        }
        Origin::End(k) => {
            let (piece, p) = if k == 0 {
                (meridian.pieces[0], meridian.pieces[0].0.start())
            } else {
                (meridian.pieces[n - 1], meridian.pieces[n - 1].0.end())
            };
            let point = at(p);
            let vertex = (0..body.topo().len_vertices() as u32)
                .map(VertexId)
                .find(|&v| body.point(v).is_ok_and(|q| (q - point).norm() <= room(t)));
            Ok((
                piece.1,
                match vertex {
                    Some(vertex) => SheetRole::ApexCap { vertex },
                    None => SheetRole::RoundVertex {
                        vertex: VertexId(0),
                    },
                },
            ))
        }
    }
}

/// The circle edge the faces `a` and `b` share at `(ρ, z)`.
fn latitude_between(
    body: &Body,
    meridian: &Meridian,
    a: FaceId,
    b: FaceId,
    p: Point2<f64>,
    t: &Tolerances,
) -> Read<EdgeId> {
    let edges_of = |face: FaceId| -> Vec<EdgeId> {
        body.topo()
            .face_loops(face)
            .map(|loops| {
                loops
                    .iter()
                    .flat_map(|l| l.uses.iter().map(|u| u.edge))
                    .collect()
            })
            .unwrap_or_default()
    };
    let theirs = edges_of(b);
    edges_of(a)
        .into_iter()
        .filter(|e| theirs.contains(e))
        .find(|&e| {
            body.edge(e).is_ok_and(|g| match &g.curve {
                Curve3::Circle(c) => {
                    let q = meridian_point(meridian.origin, meridian.axis, c.center());
                    (c.radius() - p.x).abs() <= room(t) && (q.y - p.y).abs() <= room(t)
                }
                _ => false,
            })
        })
        .ok_or("a corner with no circle between its faces")
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn tols() -> Tolerances {
        Tolerances {
            linear: 1.0e-9,
            angular: 1.0e-9,
        }
    }

    fn segment(a: [f64; 2], b: [f64; 2]) -> Curve2 {
        let (a, b) = (Point2::from(a), Point2::from(b));
        Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Line(Line2::try_new(a, b - a).unwrap()),
            u1: 0.0,
            u2: (b - a).norm(),
            sense: true,
        }))
    }

    /// An arc about `centre` from angle `start` through `sweep`.
    fn arc(centre: [f64; 2], radius: f64, start: f64, sweep: f64) -> Curve2 {
        let (u1, u2, sense) = if sweep > 0.0 {
            (start, start + sweep, true)
        } else {
            (start + sweep, start, false)
        };
        Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Circle(
                Circle2::try_new(Point2::from(centre), Vector2::x(), None, radius).unwrap(),
            ),
            u1,
            u2,
            sense,
        }))
    }

    fn turned(curves: Vec<Curve2>) -> Body {
        let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::z()).unwrap();
        crate::revolve::revolve_profile_with(
            &crate::operations::Profile::new(plane, vec![curves]),
            Point3::origin(),
            Vector3::z(),
            TAU,
            true,
            &tols(),
        )
        .unwrap()
    }

    /// The boss: a disc `rad` wide and `h` high, a post (or frustum) from
    /// `foot` to `head` wide and `tall` high on it, its root rounded by
    /// `round`.
    #[derive(Clone, Copy)]
    struct Boss {
        rad: f64,
        h: f64,
        foot: f64,
        head: f64,
        tall: f64,
        round: f64,
    }

    impl Boss {
        /// The boss side's direction up from the root, and the round's
        /// centre and its ends.
        fn root(&self) -> (Vector2<f64>, Point2<f64>, Point2<f64>, Point2<f64>) {
            let up = Vector2::new(self.head - self.foot, self.tall).normalize();
            let corner = Point2::new(self.foot, self.h);
            // The round touches the top (going in, -x) and the side (going up).
            let back = Vector2::new(1.0, 0.0);
            let bisector = (back + up).normalize();
            let half = 0.5 * back.angle(&up);
            let centre = corner + bisector * (self.round / half.sin());
            let reach = self.round / half.tan();
            (up, centre, corner + back * reach, corner + up * reach)
        }

        fn body(&self) -> Body {
            let Boss {
                rad,
                h,
                head,
                tall,
                round,
                ..
            } = *self;
            let (_, centre, on_top, on_side) = self.root();
            let a0 = atan2(on_top.y - centre.y, on_top.x - centre.x);
            let a1 = atan2(on_side.y - centre.y, on_side.x - centre.x);
            turned(vec![
                segment([0.0, 0.0], [rad, 0.0]),
                segment([rad, 0.0], [rad, h]),
                segment([rad, h], [on_top.x, on_top.y]),
                arc([centre.x, centre.y], round, a0, -(a0 - a1).rem_euclid(TAU)),
                segment([on_side.x, on_side.y], [head, h + tall]),
                segment([head, h + tall], [0.0, h + tall]),
                segment([0.0, h + tall], [0.0, 0.0]),
            ])
        }

        /// The protocol's grown meridian, piece by piece.
        fn grown(&self, d: f64) -> Body {
            let Boss {
                rad,
                h,
                foot,
                head,
                tall,
                round,
            } = *self;
            let (up, centre, on_top, on_side) = self.root();
            let side_out = Vector2::new(up.y, -up.x);
            let top_of_boss = Point2::new(head, h + tall);
            let mut curves = vec![
                segment([0.0, -d], [rad, -d]),
                arc([rad, 0.0], d, -FRAC_PI_2, FRAC_PI_2),
                segment([rad + d, 0.0], [rad + d, h]),
                arc([rad, h], d, 0.0, FRAC_PI_2),
            ];
            let side_end = top_of_boss + side_out * d;
            if d < round {
                let shrunk = round - d;
                let a = centre + (on_top - centre) * (shrunk / round);
                let b = centre + (on_side - centre) * (shrunk / round);
                let a0 = atan2(a.y - centre.y, a.x - centre.x);
                let a1 = atan2(b.y - centre.y, b.x - centre.x);
                curves.push(segment([rad, h + d], [a.x, a.y]));
                curves.push(arc(
                    [centre.x, centre.y],
                    shrunk,
                    a0,
                    -(a0 - a1).rem_euclid(TAU),
                ));
                curves.push(segment([b.x, b.y], [side_end.x, side_end.y]));
            } else {
                // Sharp: where the moved top meets the moved side.
                let p = Point2::new(foot, h) + side_out * d;
                let s = (h + d - p.y) / up.y;
                let corner = p + up * s;
                curves.push(segment([rad, h + d], [corner.x, corner.y]));
                curves.push(segment([corner.x, corner.y], [side_end.x, side_end.y]));
            }
            let turn = atan2(side_out.y, side_out.x);
            curves.push(arc([head, h + tall], d, turn, FRAC_PI_2 - turn));
            curves.push(segment([head, h + tall + d], [0.0, h + tall + d]));
            curves.push(segment([0.0, h + tall + d], [0.0, -d]));
            turned(curves)
        }
    }

    fn measures(body: &Body) -> (f64, f64) {
        let t = tols();
        (
            ocad_topoalgo::solid_volume(body, SolidId(0), &t).unwrap(),
            ocad_topoalgo::solid_area(body, SolidId(0), &t).unwrap(),
        )
    }

    fn close(got: f64, want: f64, what: &str) {
        assert!(
            (got - want).abs() <= 1.0e-8 * want.abs().max(1.0),
            "{what}: got {got}, want {want}"
        );
    }

    const POST: Boss = Boss {
        rad: 6.0,
        h: 2.0,
        foot: 2.5,
        head: 2.5,
        tall: 3.0,
        round: 0.8,
    };

    const FRUSTUM: Boss = Boss {
        rad: 5.5,
        h: 1.8,
        foot: 2.2,
        head: 1.5,
        tall: 2.6,
        round: 0.7,
    };

    /// A post so thin that its top's round, grown past the post's radius,
    /// lies on a spindle torus's outer sheet.
    const THIN: Boss = Boss {
        rad: 6.0,
        h: 2.0,
        foot: 1.0,
        head: 1.0,
        tall: 3.0,
        round: 0.8,
    };

    #[test]
    fn a_boss_grows_round_its_root_as_the_protocol_says() {
        for boss in [POST, FRUSTUM, THIN] {
            let body = boss.body();
            for d in [
                0.3 * boss.round,
                0.7 * boss.round,
                1.3 * boss.round,
                1.9 * boss.round,
            ] {
                let (result, records) = grown_revolved(&body, d, &tols()).expect("the closed form");
                let (volume, area) = measures(&result);
                let (want_volume, want_area) = measures(&boss.grown(d));
                close(volume, want_volume, "volume");
                close(area, want_area, "area");
                assert_eq!(records.len(), result.topo().len_faces());
                let rounds = records
                    .iter()
                    .filter(|r| matches!(r.role, SheetRole::RoundEdge { .. }))
                    .count();
                assert_eq!(rounds, 3, "the disc's two rims and the boss's top");
            }
        }
    }

    #[test]
    fn the_general_offset_falls_back_to_the_closed_form() {
        let body = POST.body();
        let options = super::super::OffsetOptions {
            join: super::super::OffsetJoin::Round,
            certify: false,
        };
        let d = 0.5;
        let result = super::super::offset_solid(&body, d, &options, &tols()).unwrap();
        close(measures(&result).0, measures(&POST.grown(d)).0, "volume");
    }

    /// The protocol's puck: a cylinder `rad` wide and `h` high from `lo`,
    /// both rims rounded by `round` (sharp at zero).
    fn puck(lo: f64, rad: f64, h: f64, round: f64) -> Body {
        let mut curves = vec![segment([0.0, lo], [rad - round, lo])];
        if round > 0.0 {
            curves.push(arc([rad - round, lo + round], round, -FRAC_PI_2, FRAC_PI_2));
        }
        curves.push(segment([rad, lo + round], [rad, lo + h - round]));
        if round > 0.0 {
            curves.push(arc([rad - round, lo + h - round], round, 0.0, FRAC_PI_2));
        }
        curves.push(segment([rad - round, lo + h], [0.0, lo + h]));
        curves.push(segment([0.0, lo + h], [0.0, lo]));
        turned(curves)
    }

    #[test]
    fn a_rounded_puck_shrinks_and_shells_as_the_protocol_says() {
        let (rad, h, round) = (5.0, 4.0, 0.9);
        let base = puck(0.0, rad, h, round);
        let mut options = super::super::ShellOptions {
            join: super::super::OffsetJoin::Round,
            ..Default::default()
        };
        options.outward = false;
        for t in [0.4, 1.4] {
            let void = puck(t, rad - t, h - 2.0 * t, (round - t).max(0.0));
            let (inner, _) = grown_revolved(&base, -t, &tols()).expect("the closed form");
            close(measures(&inner).0, measures(&void).0, "void volume");
            close(measures(&inner).1, measures(&void).1, "void area");
            let shelled = super::super::shell(&base, &[], t, &options, &tols()).unwrap();
            let (volume, area) = measures(&shelled);
            close(volume, measures(&base).0 - measures(&void).0, "volume");
            close(area, measures(&base).1 + measures(&void).1, "area");
        }
    }

    #[test]
    fn a_cone_grows_a_ball_round_its_apex() {
        // A cone 3 wide and 4 high: its side leans in to the apex.
        let body = turned(vec![
            segment([0.0, 0.0], [3.0, 0.0]),
            segment([3.0, 0.0], [0.0, 4.0]),
            segment([0.0, 4.0], [0.0, 0.0]),
        ]);
        let d = 0.6;
        let (result, _) = grown_revolved(&body, d, &tols()).expect("the closed form");
        // The side's outward normal (4, 3)/5.
        let n = Vector2::new(0.8, 0.6);
        let turn = atan2(n.y, n.x);
        let want = turned(vec![
            segment([0.0, -d], [3.0, -d]),
            arc([3.0, 0.0], d, -FRAC_PI_2, FRAC_PI_2 + turn),
            segment([3.0 + d * n.x, d * n.y], [d * n.x, 4.0 + d * n.y]),
            arc([0.0, 4.0], d, turn, FRAC_PI_2 - turn),
            segment([0.0, 4.0 + d], [0.0, -d]),
        ]);
        close(measures(&result).0, measures(&want).0, "volume");
    }

    #[test]
    fn a_torus_grown_past_its_hole_fills_it() {
        let body = ocad_build::prim::torus_solid(3.0, 1.0).unwrap();
        for d in [2.6f64, 4.0] {
            let (result, _) = grown_revolved(&body, d, &tols()).expect("the closed form");
            // The disc of radius r about (3, 0), cut at the axis, turned.
            let r = 1.0 + d;
            let reach = (r * r - 9.0).sqrt();
            let half = atan2(reach, -3.0);
            let want = TAU
                * (0.5
                    * r
                    * (9.0 * 2.0 * half.sin()
                        + 6.0 * r * (half + 0.5 * (2.0 * half).sin())
                        + r * r * 2.0 * (half.sin() - half.sin().powi(3) / 3.0)));
            close(measures(&result).0, want, "volume");
        }
    }

    #[test]
    fn a_grown_boss_passes_through_step() {
        let (result, _) = grown_revolved(&POST.body(), 0.5, &tols()).unwrap();
        passes_through_step(&result);
        // Its hole filled, the torus is a spindle's outer sheet.
        let torus = ocad_build::prim::torus_solid(3.0, 1.0).unwrap();
        passes_through_step(&grown_revolved(&torus, 2.6, &tols()).unwrap().0);
    }

    fn passes_through_step(result: &Body) {
        let text =
            ocad_step::write_step(&[result], &ocad_step::StepWriteOptions::default()).unwrap();
        let mut driver = ocad_step::Driver::new();
        let mut mapper = ocad_step::GeometryMapper::new();
        driver.feed(text.as_bytes(), &mut mapper).unwrap();
        driver.finish(&mut mapper).unwrap();
        let file = mapper.finalize().unwrap();
        let back = file.instantiated_bodies(&tols()).unwrap().remove(0);
        close(measures(&back).0, measures(result).0, "volume");
        close(measures(&back).1, measures(result).1, "area");
    }

    #[test]
    fn solids_not_turned_about_an_axis_are_left_alone() {
        let t = tols();
        let block = ocad_build::prim::box_solid([0.0; 3], 3.0, 2.0, 1.0).unwrap();
        assert!(grown_revolved(&block, 0.5, &t).is_none());
        // Shrunk past the post's half width: the post is gone.
        assert!(grown_revolved(&POST.body(), -3.0, &t).is_none());
        // A cylinder drilled off its axis.
        let cylinder = ocad_build::prim::cylinder_solid(3.0, 2.0).unwrap();
        let rod = ocad_build::transformed_body(
            &ocad_build::prim::cylinder_solid(0.5, 4.0).unwrap(),
            &ocad_math::Rigid3::new(nalgebra::Matrix3::identity(), Vector3::new(1.5, 0.0, -1.0)),
        );
        let drilled = crate::boolean::boolean(crate::BoolOp::Cut, &cylinder, &rod, &t).unwrap();
        assert!(grown_revolved(&drilled, 0.5, &t).is_none());
    }
}
