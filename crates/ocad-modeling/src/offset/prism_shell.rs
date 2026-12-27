//! Inward shell of a right prism on a convex profile, opened through one
//! of its caps, built in closed form.
//!
//! The solid `S` is a convex profile `P` of straight segments and arcs
//! swept square to its plane through a height `h`. Hollowed to walls `t`
//! thick and opened through its top cap, `S` keeps the points within `t`
//! of its sides or of its bottom cap: the cavity is `P` offset inward by
//! `t`, from `t` above the bottom cap up through the top one.
//!
//! The profile offset inward by `t` is the set of points `t` or more inside
//! `P`. For a point inside the convex `P`, the nearest point of the
//! boundary has a supporting line of `P` through it square to the way
//! there, so the point's distance to the boundary is the least of its
//! distances to the supporting lines: it is `t` inside `P` when it is `t`
//! inside every supporting line. So each segment moves in by `t`, each arc
//! of radius `ρ > t` keeps its centre at radius `ρ − t`, and where two
//! segments meet at a corner, or an arc of radius `ρ < t` between two
//! segments tangent to it closes up, the moved segments meet at a sharp
//! corner. That holds while every moved segment keeps its direction and a
//! positive length (tested); a profile whose offset loses a segment is
//! left to the general shell.
//!
//! The construction copies `S`, opens the top cap along the offset
//! profile, and adds the cavity's floor and walls. The result is checked
//! closed and its volume against the closed form `|P| h − |P_t| (h − t)`
//! before it is returned; any solid this module does not hold for is left
//! to the general shell.

use std::collections::BTreeMap;
use std::f64::consts::TAU;

use nalgebra::{Point2, Point3, Vector2, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{Circle3, Cylinder, Line3, Plane};
use ocad_math::Tolerances;
use ocad_math::deterministic::atan2;
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, SolidId, VertexId};

use super::drilled::{Read, copy_faces, copy_vertices_and_edges, loop_area, vertex_point};

/// How nearly parallel two directions must be to count as one.
const PARALLEL: f64 = 1.0e-9;

/// How nearly two pieces of the profile must share their direction where
/// they meet to count as tangent there.
const TANGENT: f64 = 1.0e-7;

/// How far apart what must not meet, or coincide, must stay.
fn room(t: &Tolerances) -> f64 {
    10.0 * t.linear
}

/// One piece of a planar profile: a straight segment or a circular arc.
#[derive(Debug, Clone, Copy)]
pub(super) enum Piece {
    Segment {
        from: Point2<f64>,
        to: Point2<f64>,
    },
    /// An arc about `centre`, `span` radians from `from` to `to`:
    /// counter-clockwise where `span` is positive, clockwise where it is
    /// negative.
    Arc {
        centre: Point2<f64>,
        radius: f64,
        from: Point2<f64>,
        to: Point2<f64>,
        span: f64,
    },
}

impl Piece {
    pub(super) fn start(&self) -> Point2<f64> {
        match *self {
            Piece::Segment { from, .. } | Piece::Arc { from, .. } => from,
        }
    }

    pub(super) fn end(&self) -> Point2<f64> {
        match *self {
            Piece::Segment { to, .. } | Piece::Arc { to, .. } => to,
        }
    }

    /// The unit direction of travel at `p`, a point of the piece.
    pub(super) fn tangent(&self, p: Point2<f64>) -> Vector2<f64> {
        match *self {
            Piece::Segment { from, to } => (to - from).normalize(),
            Piece::Arc { centre, span, .. } => {
                let r = (p - centre).normalize();
                Vector2::new(-r.y, r.x) * span.signum()
            }
        }
    }

    /// Twice the area the piece sweeps about the origin, with the segment
    /// an arc cuts off.
    pub(super) fn twice_area(&self) -> f64 {
        let (a, b) = (self.start(), self.end());
        let chord = a.x * b.y - a.y * b.x;
        match *self {
            Piece::Segment { .. } => chord,
            Piece::Arc { radius, span, .. } => {
                chord + radius * radius * (span - ocad_math::deterministic::sin(span))
            }
        }
    }

    pub(super) fn reversed(&self) -> Piece {
        match *self {
            Piece::Segment { from, to } => Piece::Segment { from: to, to: from },
            Piece::Arc {
                centre,
                radius,
                from,
                to,
                span,
            } => Piece::Arc {
                centre,
                radius,
                from: to,
                to: from,
                span: -span,
            },
        }
    }
}

/// The prism read off a solid: its open cap, its other cap, the axis out
/// through the open cap, the bottom cap's frame, its height and its
/// profile.
#[derive(Debug, Clone)]
struct Prism {
    top: FaceId,
    up: Vector3<f64>,
    origin: Point3<f64>,
    x: Vector3<f64>,
    y: Vector3<f64>,
    height: f64,
    profile: Vec<Piece>,
}

impl Prism {
    fn at(&self, p: Point2<f64>, z: f64) -> Point3<f64> {
        self.origin + self.x * p.x + self.y * p.y + self.up * z
    }

    fn vector(&self, v: Vector2<f64>) -> Vector3<f64> {
        self.x * v.x + self.y * v.y
    }
}

/// `body` hollowed inward to walls `thickness` thick and opened through
/// `open`, where `body` is a right prism on a convex profile of segments
/// and arcs and `open` is one of its caps. `None` for any other solid,
/// where the offset profile loses a piece or the cavity no height, and
/// where the construction fails its checks: the general shell then runs.
pub(super) fn open_prism_shell(
    body: &Body,
    open: FaceId,
    thickness: f64,
    t: &Tolerances,
) -> Option<Body> {
    if !(thickness.is_finite() && thickness > room(t)) {
        return None;
    }
    let prism = match read_prism(body, open, t) {
        Ok(prism) => prism,
        Err(reason) => {
            crate::trace!("shell-prism", "not a convex prism: {reason}");
            return None;
        }
    };
    let pocket = match inset(&prism.profile, thickness, t) {
        Ok(pocket) => pocket,
        Err(reason) => {
            crate::trace!("shell-prism", "refused: {reason}");
            return None;
        }
    };
    if prism.height - thickness <= room(t) {
        crate::trace!("shell-prism", "refused: the cavity has no height");
        return None;
    }
    match build(body, &prism, &pocket, thickness, t) {
        Ok(result) => Some(result),
        Err(reason) => {
            crate::trace!("shell-prism", "construction failed: {reason}");
            None
        }
    }
}

/// Reads the prism off `body`, opened through `open`, or says why it is
/// not one.
fn read_prism(body: &Body, open: FaceId, t: &Tolerances) -> Read<Prism> {
    if body.topo().len_solids() != 1 {
        return Err("not one solid");
    }
    let shell = body
        .solid(SolidId(0))
        .ok()
        .and_then(|solid| body.topo().shell_faces(solid.shell))
        .ok_or("the solid has no shell")?;
    if shell.iter().any(|use_| !use_.sense.is_forward()) {
        return Err("a shell that uses a face reversed");
    }
    let plane_of = |face: FaceId| -> Read<(Plane, Vector3<f64>)> {
        let geometry = body.face(face).map_err(|_| "a face has no geometry")?;
        let Surface::Plane(plane) = &geometry.surface else {
            return Err("a cap that is not a plane");
        };
        let normal = body.face_outward_normal(face, plane.normal()).normalize();
        Ok((plane.clone(), normal))
    };
    let (top_plane, up) = plane_of(open)?;
    let mut bottom = None;
    let mut sides = 0usize;
    for use_ in shell {
        let face = use_.face;
        if face == open {
            continue;
        }
        if body
            .topo()
            .face_internal_loops(face)
            .is_some_and(|loops| !loops.is_empty())
        {
            return Err("a face with internal loops");
        }
        let geometry = body.face(face).map_err(|_| "a face has no geometry")?;
        match &geometry.surface {
            Surface::Plane(plane) => {
                let normal = body.face_outward_normal(face, plane.normal()).normalize();
                if normal.dot(&up) <= -1.0 + PARALLEL {
                    if bottom.replace(face).is_some() {
                        return Err("two faces opposite the open cap");
                    }
                } else if normal.dot(&up).abs() <= PARALLEL {
                    sides += 1;
                } else {
                    return Err("a plane face neither a cap nor a side");
                }
            }
            Surface::Cylinder(cylinder) => {
                if cylinder.axis().cross(&up).norm() > PARALLEL {
                    return Err("a cylinder off the axis");
                }
                sides += 1;
            }
            _ => return Err("a face that is neither a plane nor a cylinder"),
        }
    }
    let bottom = bottom.ok_or("no cap opposite the open one")?;
    let (bottom_plane, _) = plane_of(bottom)?;
    let origin = bottom_plane.origin();
    let height = (top_plane.origin() - origin).dot(&up);
    if height <= room(t) {
        return Err("caps with no height between them");
    }
    let u = bottom_plane.u_dir();
    let x = (u - up * u.dot(&up)).normalize();
    let y = up.cross(&x);
    let frame = |p: Point3<f64>| -> Read<Point2<f64>> {
        let d = p - origin;
        if d.dot(&up).abs() > room(t) {
            return Err("a bottom edge off the bottom cap");
        }
        Ok(Point2::new(d.dot(&x), d.dot(&y)))
    };
    // The bottom cap's loop as pieces, in the loop's order.
    let loops = body.topo().face_loops(bottom).ok_or("a cap has no loops")?;
    let [bottom_loop] = loops else {
        return Err("a bottom cap with holes");
    };
    let mut profile = Vec::with_capacity(bottom_loop.uses.len());
    for use_ in &bottom_loop.uses {
        let geometry = body
            .edge(use_.edge)
            .map_err(|_| "an edge has no geometry")?;
        if geometry.degenerated {
            return Err("a degenerate edge on the bottom cap");
        }
        let (start, end) = (
            body.topo()
                .edge_start(use_.edge)
                .ok_or("an edge has no start")?,
            body.topo()
                .edge_end(use_.edge)
                .ok_or("an edge has no end")?,
        );
        let (start, end) = if use_.sense.is_forward() {
            (start, end)
        } else {
            (end, start)
        };
        let (from, to) = (
            frame(vertex_point(body, start)?)?,
            frame(vertex_point(body, end)?)?,
        );
        let piece = match &geometry.curve {
            Curve3::Line(_) => Piece::Segment { from, to },
            Curve3::Circle(circle) => {
                let along = circle.normal().dot(&up);
                if along.abs() < 1.0 - PARALLEL {
                    return Err("an arc off the cap's plane");
                }
                let centre = frame(circle.center())?;
                let radius = circle.radius();
                let (r0, r1) = (from - centre, to - centre);
                if (r0.norm() - radius).abs() > room(t) || (r1.norm() - radius).abs() > room(t) {
                    return Err("an arc whose ends are off its circle");
                }
                // Counter-clockwise about `up` where the circle's own turn
                // and the use agree.
                let ccw = (along > 0.0) == use_.sense.is_forward();
                let turn = atan2(r0.x * r1.y - r0.y * r1.x, r0.dot(&r1));
                let mut span = if ccw { turn } else { -turn };
                if span <= 0.0 {
                    span += TAU;
                }
                let range = (geometry.range.1 - geometry.range.0).abs();
                if (span - range).abs() > 1.0e-6 || span >= TAU - 1.0e-6 {
                    return Err("an arc whose span does not read alike");
                }
                Piece::Arc {
                    centre,
                    radius,
                    from,
                    to,
                    span: if ccw { span } else { -span },
                }
            }
            _ => return Err("a bottom edge that is neither a line nor an arc"),
        };
        profile.push(piece);
    }
    if profile.len() < 2 || profile.len() != sides {
        return Err("sides that do not match the bottom cap's edges");
    }
    for (index, piece) in profile.iter().enumerate() {
        let next = profile[(index + 1) % profile.len()];
        if (piece.end() - next.start()).norm() > room(t) {
            return Err("a bottom loop whose pieces do not chain");
        }
    }
    let twice: f64 = profile.iter().map(Piece::twice_area).sum();
    if twice < 0.0 {
        profile = profile.iter().rev().map(Piece::reversed).collect();
    }
    // Convex: every arc turns left, every corner turns left, and the turns
    // add up to one full turn.
    let mut turning = 0.0;
    for (index, piece) in profile.iter().enumerate() {
        if let Piece::Arc { span, .. } = *piece {
            if span <= 0.0 {
                return Err("an arc that turns the profile in");
            }
            turning += span;
        }
        let next = profile[(index + 1) % profile.len()];
        let at = next.start();
        let (incoming, outgoing) = (piece.tangent(at), next.tangent(at));
        let cross = incoming.x * outgoing.y - incoming.y * outgoing.x;
        let angle = atan2(cross, incoming.dot(&outgoing));
        if angle < -TANGENT {
            return Err("a corner that turns the profile in");
        }
        turning += angle.max(0.0);
    }
    if (turning - TAU).abs() > 1.0e-6 {
        return Err("a profile that does not turn once");
    }
    // The top cap is the bottom one moved up through the height: its loop
    // runs counter-clockwise about `up`, its corners over the bottom's.
    let top_loops = body.topo().face_loops(open).ok_or("a cap has no loops")?;
    let [top_loop] = top_loops else {
        return Err("a top cap with holes");
    };
    if top_loop.uses.len() != profile.len() {
        return Err("caps with different edges");
    }
    if loop_area(body, open)?.dot(&up) <= 0.0 {
        return Err("a top cap that runs its outline the other way");
    }
    for use_ in &top_loop.uses {
        let start = body
            .topo()
            .edge_start(use_.edge)
            .ok_or("an edge has no start")?;
        let p = vertex_point(body, start)? - up * height;
        let q = frame(p)?;
        if !profile
            .iter()
            .any(|piece| (piece.start() - q).norm() <= room(t))
        {
            return Err("a top corner over no bottom corner");
        }
    }
    let prism = Prism {
        top: open,
        up,
        origin,
        x,
        y,
        height,
        profile,
    };
    // The solid is the swept profile.
    let volume = ocad_topoalgo::solid_volume(body, SolidId(0), t)
        .map_err(|_| "the solid's volume cannot be measured")?;
    let want = area(&prism.profile) * height;
    if (volume - want).abs() > 1.0e-9 * want.abs().max(1.0) {
        return Err("the solid is not its profile swept");
    }
    Ok(prism)
}

/// The area a counter-clockwise profile closes.
fn area(profile: &[Piece]) -> f64 {
    0.5 * profile.iter().map(Piece::twice_area).sum::<f64>()
}

/// Where two straight lines, each through a point along a direction, meet.
fn meet(p: Point2<f64>, u: Vector2<f64>, q: Point2<f64>, v: Vector2<f64>) -> Read<Point2<f64>> {
    let det = u.x * v.y - u.y * v.x;
    if det.abs() <= TANGENT {
        return Err("parallel lines do not meet");
    }
    let w = q - p;
    let s = (w.x * v.y - w.y * v.x) / det;
    Ok(p + u * s)
}

/// The left normal of a direction: into a counter-clockwise profile.
fn inward(v: Vector2<f64>) -> Vector2<f64> {
    Vector2::new(-v.y, v.x)
}

/// The counter-clockwise convex `profile` offset inward by `d`.
fn inset(profile: &[Piece], d: f64, t: &Tolerances) -> Read<Vec<Piece>> {
    let n = profile.len();
    // Arcs that close up, and the corners between the pieces that stay.
    let closes: Vec<bool> = profile
        .iter()
        .map(|piece| match *piece {
            Piece::Arc { radius, .. } => radius < d,
            Piece::Segment { .. } => false,
        })
        .collect();
    for (index, piece) in profile.iter().enumerate() {
        if let Piece::Arc { radius, .. } = *piece {
            if (radius - d).abs() <= room(t) {
                return Err("an arc whose radius is the thickness");
            }
        }
        if closes[index] {
            // A closing arc stands between segments tangent to it.
            let (before, after) = (profile[(index + n - 1) % n], profile[(index + 1) % n]);
            let tangent_at = |a: &Piece, b: &Piece, p: Point2<f64>| {
                let (u, v) = (a.tangent(p), b.tangent(p));
                (u.x * v.y - u.y * v.x).abs() <= TANGENT && u.dot(&v) > 0.0
            };
            if !matches!(before, Piece::Segment { .. })
                || !matches!(after, Piece::Segment { .. })
                || !tangent_at(&before, piece, piece.start())
                || !tangent_at(piece, &after, piece.end())
            {
                return Err("an arc that closes up between other than tangent segments");
            }
        }
    }
    // The moved start of each piece that stays.
    let moved_line = |piece: &Piece| -> Option<(Point2<f64>, Vector2<f64>)> {
        match *piece {
            Piece::Segment { from, to } => {
                let u = (to - from).normalize();
                Some((from + inward(u) * d, u))
            }
            Piece::Arc { .. } => None,
        }
    };
    let mut starts: Vec<Option<Point2<f64>>> = vec![None; n];
    for index in 0..n {
        if closes[index] {
            continue;
        }
        let piece = profile[index];
        let before_index = (index + n - 1) % n;
        let at = piece.start();
        let start = if closes[before_index] {
            // The segment before the closing arc, moved, meets this one.
            let before = profile[(index + n - 2) % n];
            let (p, u) = moved_line(&before).ok_or("a closing arc after an arc")?;
            let (q, v) = moved_line(&piece).ok_or("a closing arc before an arc")?;
            meet(p, u, q, v)?
        } else {
            let before = profile[before_index];
            let (u, v) = (before.tangent(at), piece.tangent(at));
            let cross = u.x * v.y - u.y * v.x;
            if cross.abs() <= TANGENT && u.dot(&v) > 0.0 {
                // Tangent: the corner moves in along the shared normal; an
                // arc's own normal places it on the arc's moved circle.
                match piece {
                    Piece::Arc { centre, radius, .. } => {
                        centre + (at - centre) * ((radius - d) / radius)
                    }
                    Piece::Segment { .. } => match before {
                        Piece::Arc { centre, radius, .. } => {
                            centre + (at - centre) * ((radius - d) / radius)
                        }
                        Piece::Segment { .. } => at + inward(v) * d,
                    },
                }
            } else {
                let (p, u) = moved_line(&before).ok_or("a sharp corner at an arc")?;
                let (q, v) = moved_line(&piece).ok_or("a sharp corner at an arc")?;
                meet(p, u, q, v)?
            }
        };
        starts[index] = Some(start);
    }
    let kept: Vec<usize> = (0..n).filter(|&index| !closes[index]).collect();
    if kept.len() < 2 {
        return Err("a profile that closes up");
    }
    let mut pocket = Vec::with_capacity(kept.len());
    for (k, &index) in kept.iter().enumerate() {
        let from = starts[index].ok_or("a piece with no start")?;
        let to = starts[kept[(k + 1) % kept.len()]].ok_or("a piece with no end")?;
        let piece = match profile[index] {
            Piece::Segment { from: a, to: b } => {
                let along = (to - from).dot(&(b - a).normalize());
                if along <= room(t) || ((to - from).norm() - along).abs() > room(t) {
                    return Err("a segment the offset loses");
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
                radius: radius - d,
                from,
                to,
                span,
            },
        };
        pocket.push(piece);
    }
    Ok(pocket)
}

/// One piece of the cavity's outline at height `z`, from `start` to `end`.
fn add_piece_edge(
    out: &mut BodyBuilder,
    prism: &Prism,
    piece: &Piece,
    z: f64,
    (start, end): (VertexId, VertexId),
    t: &Tolerances,
) -> Read<EdgeId> {
    let (curve, range) = match *piece {
        Piece::Segment { from, to } => {
            let length = (to - from).norm();
            let line = Line3::try_new(prism.at(from, z), prism.vector((to - from) / length))
                .map_err(|_| "a cavity segment cannot be built")?;
            (Curve3::Line(line), (0.0, length))
        }
        Piece::Arc {
            centre,
            radius,
            from,
            span,
            ..
        } => {
            let x = prism.vector((from - centre) / radius);
            let circle = Circle3::try_new(prism.at(centre, z), x, prism.up.cross(&x), radius)
                .map_err(|_| "a cavity arc cannot be built")?;
            (Curve3::Circle(circle), (0.0, span))
        }
    };
    out.add_edge(curve, range, start, end, t)
        .map_err(|_| "a cavity edge cannot be added")
}

fn build(
    body: &Body,
    prism: &Prism,
    pocket: &[Piece],
    thickness: f64,
    t: &Tolerances,
) -> Read<Body> {
    let mut out = BodyBuilder::new();
    let (_, edges) = copy_vertices_and_edges(&mut out, body, t)?;
    let n = pocket.len();
    let (floor_z, top_z) = (thickness, prism.height);
    let corner = |out: &mut BodyBuilder, z: f64| -> Vec<VertexId> {
        pocket
            .iter()
            .map(|piece| out.add_vertex_with_tolerance(prism.at(piece.start(), z), t.linear))
            .collect()
    };
    let (low, high) = (corner(&mut out, floor_z), corner(&mut out, top_z));
    let mut floor = Vec::with_capacity(n);
    let mut mouth = Vec::with_capacity(n);
    for (index, piece) in pocket.iter().enumerate() {
        let next = (index + 1) % n;
        floor.push(add_piece_edge(
            &mut out,
            prism,
            piece,
            floor_z,
            (low[index], low[next]),
            t,
        )?);
        mouth.push(add_piece_edge(
            &mut out,
            prism,
            piece,
            top_z,
            (high[index], high[next]),
            t,
        )?);
    }
    let depth = top_z - floor_z;
    let mut rises = Vec::with_capacity(n);
    for (index, piece) in pocket.iter().enumerate() {
        let line = Line3::try_new(prism.at(piece.start(), floor_z), prism.up)
            .map_err(|_| "a cavity corner cannot be built")?;
        rises.push(
            out.add_edge(Curve3::Line(line), (0.0, depth), low[index], high[index], t)
                .map_err(|_| "a cavity corner cannot be added")?,
        );
    }
    // The open cap takes the mouth as a hole, run clockwise about `up`.
    let mut openings: BTreeMap<FaceId, Vec<Loop>> = BTreeMap::new();
    openings.insert(
        prism.top,
        vec![Loop {
            uses: mouth
                .iter()
                .rev()
                .map(|&edge| EdgeUse {
                    edge,
                    sense: Sense::Reversed,
                })
                .collect(),
        }],
    );
    let mut faces = copy_faces(&mut out, body, &edges, &openings, t)?;
    // The floor faces up into the cavity: its outline counter-clockwise.
    let floor_plane = Plane::try_new(prism.at(Point2::origin(), floor_z), prism.x, prism.y)
        .map_err(|_| "the cavity's floor cannot be built")?;
    let floor_loop = Loop {
        uses: floor
            .iter()
            .map(|&edge| EdgeUse {
                edge,
                sense: Sense::Forward,
            })
            .collect(),
    };
    let mut added = vec![
        out.add_face(Surface::Plane(floor_plane), true, vec![floor_loop], t)
            .map_err(|_| "the cavity's floor cannot be added")?,
    ];
    // Each wall faces in, toward the cavity: counter-clockwise about that
    // normal it runs back along the floor, up, along the mouth and down.
    for (index, piece) in pocket.iter().enumerate() {
        let next = (index + 1) % n;
        let (surface, sense) = match *piece {
            Piece::Segment { from, to } => {
                let along = prism.vector((to - from).normalize());
                let plane = Plane::try_new(prism.at(from, 0.0), prism.up, along)
                    .map_err(|_| "a cavity wall cannot be built")?;
                (Surface::Plane(plane), true)
            }
            Piece::Arc {
                centre,
                radius,
                from,
                ..
            } => {
                let x = prism.vector((from - centre) / radius);
                let cylinder = Cylinder::try_new(
                    prism.at(centre, 0.0),
                    prism.up,
                    x,
                    prism.up.cross(&x),
                    radius,
                )
                .map_err(|_| "a cavity wall cannot be built")?;
                (Surface::Cylinder(cylinder), false)
            }
        };
        let uses = vec![
            EdgeUse {
                edge: floor[index],
                sense: Sense::Reversed,
            },
            EdgeUse {
                edge: rises[index],
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: mouth[index],
                sense: Sense::Forward,
            },
            EdgeUse {
                edge: rises[next],
                sense: Sense::Reversed,
            },
        ];
        added.push(
            out.add_face(surface, sense, vec![Loop { uses }], t)
                .map_err(|_| "a cavity wall cannot be added")?,
        );
    }
    faces.extend(added.into_iter().map(|face| FaceUse {
        face,
        sense: Sense::Forward,
    }));
    let shell = out
        .add_shell(faces, t)
        .map_err(|_| "the shell cannot be built")?;
    out.add_solid(shell)
        .map_err(|_| "the solid cannot be built")?;
    let result = out.build();
    super::validate_closed_result(&result, t).map_err(|_| "the result is not closed")?;
    let got = ocad_topoalgo::solid_volume(&result, SolidId(0), t)
        .map_err(|_| "the result's volume cannot be measured")?;
    let full = area(&prism.profile) * prism.height;
    let want = full - area(pocket) * depth;
    if want <= 0.0 || (got - want).abs() > 1.0e-8 * full.max(1.0) {
        crate::trace!("shell-prism", "volume {got} against {want}");
        return Err("the result's volume is not the closed form's");
    }
    Ok(result)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::extrude::extrude_profile;
    use crate::operations::{ExtrudeOptions, Profile};
    use ocad_geom::{Circle2, Curve2, Line2, TrimmedCurve2};
    use std::f64::consts::{FRAC_PI_2, PI};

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

    fn arc(centre: [f64; 2], radius: f64, from: f64) -> Curve2 {
        Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Circle(
                Circle2::try_new(Point2::from(centre), Vector2::new(1.0, 0.0), None, radius)
                    .unwrap(),
            ),
            u1: from,
            u2: from + FRAC_PI_2,
            sense: true,
        }))
    }

    /// A `w × d` rectangle with corners rounded to `rho` (sharp at zero),
    /// counter-clockwise from the origin.
    fn rounded(w: f64, d: f64, rho: f64) -> Vec<Curve2> {
        if rho == 0.0 {
            return vec![
                segment([0.0, 0.0], [w, 0.0]),
                segment([w, 0.0], [w, d]),
                segment([w, d], [0.0, d]),
                segment([0.0, d], [0.0, 0.0]),
            ];
        }
        vec![
            segment([rho, 0.0], [w - rho, 0.0]),
            arc([w - rho, rho], rho, -FRAC_PI_2),
            segment([w, rho], [w, d - rho]),
            arc([w - rho, d - rho], rho, 0.0),
            segment([w - rho, d], [rho, d]),
            arc([rho, d - rho], rho, FRAC_PI_2),
            segment([0.0, d - rho], [0.0, rho]),
            arc([rho, rho], rho, PI),
        ]
    }

    fn prism(loop_: Vec<Curve2>, h: f64) -> Body {
        let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
        extrude_profile(
            &Profile::new(plane, vec![loop_]),
            Vector3::z(),
            h,
            &ExtrudeOptions::default(),
            &tols(),
        )
        .unwrap()
    }

    /// The plane face whose outward normal is `n`.
    fn cap(body: &Body, n: Vector3<f64>) -> FaceId {
        (0..body.topo().len_faces() as u32)
            .map(FaceId)
            .find(|&face| {
                let geometry = body.face(face).unwrap();
                matches!(&geometry.surface, Surface::Plane(p)
                    if (body.face_outward_normal(face, p.normal()) - n).norm() < 1.0e-9)
            })
            .unwrap()
    }

    fn measures(body: &Body) -> (f64, f64) {
        let t = tols();
        (
            ocad_topoalgo::solid_volume(body, SolidId(0), &t).unwrap(),
            ocad_topoalgo::solid_area(body, SolidId(0), &t).unwrap(),
        )
    }

    /// The protocol's closed form for the rounded box hollowed open at its
    /// top: walls `t` thick, the pocket's corners `ρ − t` or sharp.
    fn shelled_round(w: f64, d: f64, h: f64, rho: f64, t: f64) -> (f64, f64) {
        let measure = |w: f64, d: f64, c: f64| {
            let c = c.max(0.0);
            (w * d - (4.0 - PI) * c * c, 2.0 * (w + d) - (8.0 - TAU) * c)
        };
        let (ao, lo) = measure(w, d, rho);
        let (ai, li) = measure(w - 2.0 * t, d - 2.0 * t, rho - t);
        (
            ao * h - ai * (h - t),
            ao + lo * h + (ao - ai) + li * (h - t) + ai,
        )
    }

    fn close(got: f64, want: f64, what: &str) {
        assert!(
            (got - want).abs() <= 1.0e-8 * want.abs().max(1.0),
            "{what}: got {got}, want {want}"
        );
    }

    /// Every plane face's outline runs counter-clockwise about its outward
    /// normal and every hole the other way: the face's sense agrees with
    /// its loops.
    fn loops_agree_with_senses(body: &Body) {
        for index in 0..body.topo().len_faces() as u32 {
            let face = FaceId(index);
            let geometry = body.face(face).unwrap();
            let Surface::Plane(plane) = &geometry.surface else {
                continue;
            };
            let n = body.face_outward_normal(face, plane.normal());
            for (k, &outer) in geometry.outer.iter().enumerate() {
                let area = ocad_topoalgo::domain::planar_loop_area_along(body, face, k, n).unwrap();
                assert_eq!(area > 0.0, outer, "face {index} loop {k}: area {area}");
            }
        }
    }

    fn shelled(body: &Body, t: f64) -> Body {
        let top = cap(body, Vector3::z());
        open_prism_shell(body, top, t, &tols()).expect("the closed form")
    }

    #[test]
    fn a_rounded_box_shells_as_its_closed_form_says() {
        let (w, d, h) = (10.0, 8.0, 6.0);
        for (rho, t) in [(1.2, 0.5), (1.2, 1.5), (0.4, 1.1), (2.5, 0.7)] {
            let body = prism(rounded(w, d, rho), h);
            let result = shelled(&body, t);
            let (volume, area) = shelled_round(w, d, h, rho, t);
            let (got_volume, got_area) = measures(&result);
            close(got_volume, volume, "volume");
            close(got_area, area, "area");
            loops_agree_with_senses(&result);
            let faces = if rho > t { 8 } else { 4 };
            assert_eq!(result.topo().len_faces(), 10 + 1 + faces);
        }
    }

    #[test]
    fn a_sharp_box_shells_alike() {
        let body = prism(rounded(7.0, 5.0, 0.0), 4.0);
        let result = shelled(&body, 1.0);
        close(
            measures(&result).0,
            7.0 * 5.0 * 4.0 - 5.0 * 3.0 * 3.0,
            "volume",
        );
        loops_agree_with_senses(&result);
    }

    #[test]
    fn the_general_shell_takes_the_closed_form() {
        let body = prism(rounded(10.0, 9.0, 1.4), 5.0);
        let top = cap(&body, Vector3::z());
        let options = super::super::ShellOptions {
            join: super::super::OffsetJoin::Round,
            ..Default::default()
        };
        let result = super::super::shell(&body, &[top], 0.8, &options, &tols()).unwrap();
        close(
            measures(&result).0,
            shelled_round(10.0, 9.0, 5.0, 1.4, 0.8).0,
            "volume",
        );
    }

    #[test]
    fn a_box_opened_at_its_bottom_shells_alike() {
        let (w, d, h, rho, t) = (9.0, 8.0, 5.0, 1.0, 0.6);
        let body = prism(rounded(w, d, rho), h);
        let bottom = cap(&body, -Vector3::z());
        let result = open_prism_shell(&body, bottom, t, &tols()).expect("the closed form");
        close(
            measures(&result).0,
            shelled_round(w, d, h, rho, t).0,
            "volume",
        );
        loops_agree_with_senses(&result);
    }

    #[test]
    fn a_filleted_box_shells_alike() {
        let (w, d, h, rho, t) = (11.0, 9.0, 7.0, 1.3, 0.9);
        let block = ocad_build::prim::box_solid([0.0; 3], w, d, h).unwrap();
        let upright: Vec<EdgeId> = (0..block.topo().len_edges() as u32)
            .map(EdgeId)
            .filter(|&edge| {
                matches!(&block.edge(edge).unwrap().curve,
                    Curve3::Line(line) if line.derivative().cross(&Vector3::z()).norm() < 1.0e-9)
            })
            .collect();
        assert_eq!(upright.len(), 4);
        let rounded = crate::blend::fillet(&block, &upright, rho, &tols()).unwrap();
        let result = shelled(&rounded, t);
        close(
            measures(&result).0,
            shelled_round(w, d, h, rho, t).0,
            "volume",
        );
        loops_agree_with_senses(&result);
    }

    #[test]
    fn a_turned_box_shells_alike() {
        let (w, d, h, rho, t) = (10.0, 8.0, 6.0, 1.2, 0.5);
        let body = prism(rounded(w, d, rho), h);
        let turn = nalgebra::Rotation3::from_euler_angles(0.3, -0.7, 1.1);
        let placed = ocad_build::transformed_body(
            &body,
            &ocad_math::Rigid3::new(turn.into_inner(), Vector3::new(4.0, -2.0, 7.5)),
        );
        let top = cap(&placed, turn * Vector3::z());
        let result = open_prism_shell(&placed, top, t, &tols()).expect("the closed form");
        close(
            measures(&result).0,
            shelled_round(w, d, h, rho, t).0,
            "volume",
        );
        loops_agree_with_senses(&result);
    }

    #[test]
    fn solids_the_closed_form_does_not_hold_for_are_left_alone() {
        let t = tols();
        // An L: one corner turns in.
        let l = prism(
            vec![
                segment([0.0, 0.0], [6.0, 0.0]),
                segment([6.0, 0.0], [6.0, 2.0]),
                segment([6.0, 2.0], [2.0, 2.0]),
                segment([2.0, 2.0], [2.0, 5.0]),
                segment([2.0, 5.0], [0.0, 5.0]),
                segment([0.0, 5.0], [0.0, 0.0]),
            ],
            3.0,
        );
        assert!(open_prism_shell(&l, cap(&l, Vector3::z()), 0.5, &t).is_none());
        // A box opened at a side, not a cap.
        let body = prism(rounded(6.0, 5.0, 1.0), 4.0);
        assert!(open_prism_shell(&body, cap(&body, Vector3::x()), 0.5, &t).is_none());
        // Walls thicker than the part is tall, and an arc as thick as the
        // walls.
        assert!(open_prism_shell(&body, cap(&body, Vector3::z()), 4.5, &t).is_none());
        assert!(open_prism_shell(&body, cap(&body, Vector3::z()), 1.0, &t).is_none());
        // A drilled plate: a cap with a hole.
        let mut loops = vec![rounded(6.0, 5.0, 0.0)];
        loops.push(vec![Curve2::Circle(
            Circle2::try_new(Point2::new(3.0, 2.5), Vector2::new(1.0, 0.0), None, 1.0).unwrap(),
        )]);
        let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
        let plate = extrude_profile(
            &Profile::new(plane, loops),
            Vector3::z(),
            2.0,
            &ExtrudeOptions::default(),
            &t,
        )
        .unwrap();
        assert!(open_prism_shell(&plate, cap(&plate, Vector3::z()), 0.4, &t).is_none());
    }

    #[test]
    fn points_in_the_cavity_lie_outside() {
        let (w, d, h, rho, t) = (10.0, 8.0, 6.0, 1.5, 0.6);
        let result = shelled(&prism(rounded(w, d, rho), h), t);
        let tol = tols();
        let class = |p: [f64; 3]| {
            matches!(
                ocad_topoalgo::classify_point(&result, SolidId(0), Point3::from(p), &tol).unwrap(),
                ocad_topoalgo::PointClass::Inside
            )
        };
        // In the cavity, near its rounded corner and over its floor.
        assert!(!class([5.0, 4.0, 3.0]));
        assert!(!class([t + 0.2, t + 0.9, 5.9]));
        assert!(!class([5.0, 4.0, t + 0.05]));
        // In the walls and the floor.
        assert!(class([t / 2.0, 4.0, 3.0]));
        assert!(class([5.0, d - t / 2.0, 1.0]));
        assert!(class([5.0, 4.0, t / 2.0]));
        // In a rounded corner's wall, between the two arcs.
        let at = 0.5 * (rho + (rho - t)) / 2.0_f64.sqrt();
        assert!(class([rho - at, rho - at, 3.0]));
    }

    #[test]
    fn a_shelled_box_passes_through_step() {
        let t = tols();
        for (rho, thickness) in [(1.2, 0.5), (0.4, 1.1)] {
            let result = shelled(&prism(rounded(10.0, 8.0, rho), 6.0), thickness);
            let text =
                ocad_step::write_step(&[&result], &ocad_step::StepWriteOptions::default()).unwrap();
            let mut driver = ocad_step::Driver::new();
            let mut mapper = ocad_step::GeometryMapper::new();
            driver.feed(text.as_bytes(), &mut mapper).unwrap();
            driver.finish(&mut mapper).unwrap();
            let file = mapper.finalize().unwrap();
            let back = file.instantiated_bodies(&t).unwrap().remove(0);
            close(measures(&back).0, measures(&result).0, "volume");
            close(measures(&back).1, measures(&result).1, "area");
            loops_agree_with_senses(&back);
        }
    }
}
