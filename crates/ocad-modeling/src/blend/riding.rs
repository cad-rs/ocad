//! Rounds whose ball reaches past a face beside the edge: it comes to rest on
//! a face further on that curves the other way, or on the rim itself.
//!
//! Along a straight edge, or round a circle, the faces that run with the edge
//! have one section. The faces either side are followed across it, a line or
//! an arc each, to where the section turns back toward the ball. The ball
//! rests on two of these, one a side, clear of all the others: on a line or
//! an arc square to it, or on a corner between two of them where the way to
//! its centre lies between their normals. What it leaves is swept along the
//! edge and cut from the solid, or joined to it.
//!
//! A tangent chain is made edge by edge, each piece ending square where the
//! next begins.

use super::tool::{Trace, angle_of, any_perpendicular, arc, end_is_clear, segment};
use super::*;
use crate::BoolOp;
use nalgebra::{Point2, Vector2};
use ocad_geom::Curve2;
use std::f64::consts::{PI, TAU};

/// The most faces followed on one side.
const FACES: usize = 6;
/// Normals closer than this run on into each other.
const SMOOTH: f64 = 1.0e-6;

/// How an edge runs.
enum Run {
    Line { way: Vector3<f64>, length: f64 },
    Turn { axis: Vector3<f64>, angle: f64 },
}

/// The plane square to an edge halfway along it. Round a circle its origin is
/// the centre, and `x` runs outward.
struct Section {
    run: Run,
    origin: Point3<f64>,
    x: Vector3<f64>,
    y: Vector3<f64>,
}

impl Section {
    fn of(body: &Body, edge: EdgeId, tol: f64) -> Option<Self> {
        let geometry = body.edge(edge).ok()?;
        if geometry.degenerated {
            return None;
        }
        let (from, to) = geometry.range;
        let at = |part: f64| geometry.curve.point(from + (to - from) * part).ok();
        let (start, middle, end) = (at(0.0)?, at(0.5)?, at(1.0)?);
        match untrimmed(&geometry.curve) {
            Curve3::Line(_) => {
                let length = (end - start).norm();
                let way = (end - start).try_normalize(10.0 * tol)?;
                let x = any_perpendicular(way)?;
                let y = way.cross(&x);
                Some(Self {
                    run: Run::Line { way, length },
                    origin: middle,
                    x,
                    y,
                })
            }
            Curve3::Circle(circle) => {
                let quarter = at(0.25)? - circle.center();
                let x = (middle - circle.center()).try_normalize(tol)?;
                // The edge runs right-handed about this.
                let axis = quarter.cross(&x).try_normalize(tol)?;
                let half = 2.0 * quarter.angle(&x);
                Some(Self {
                    run: Run::Turn {
                        axis,
                        angle: 2.0 * half,
                    },
                    origin: circle.center(),
                    x,
                    y: axis,
                })
            }
            _ => None,
        }
    }

    fn across(&self) -> Vector3<f64> {
        self.x.cross(&self.y)
    }

    fn flat(&self, point: Point3<f64>) -> Point2<f64> {
        Point2::from(self.flat_way(point - self.origin))
    }

    fn flat_way(&self, way: Vector3<f64>) -> Vector2<f64> {
        Vector2::new(way.dot(&self.x), way.dot(&self.y))
    }

    /// The line or arc a face has in the section, through `point`.
    fn trace(&self, body: &Body, face: FaceId, point: Point3<f64>, tol: f64) -> Option<Trace> {
        let normal = ocad_topoalgo::face_normal_at(body, face, point)?.try_normalize(1.0e-12)?;
        if normal.dot(&self.across()).abs() > 1.0e-7 {
            return None;
        }
        let normal = self.flat_way(normal).try_normalize(1.0e-9)?;
        let here = self.flat(point);
        let line = || Trace::Line {
            normal,
            offset: normal.dot(&here.coords),
        };
        let circle = |center: Point2<f64>, radius: f64| Trace::Circle {
            center,
            radius,
            inside: normal.dot(&(here - center)) > 0.0,
        };
        let along = |axis: Vector3<f64>, way: Vector3<f64>| {
            axis.cross(&way).norm() <= 1.0e-9 * axis.norm().max(1.0)
        };
        let surface = &body.face(face).ok()?.surface;
        match self.run {
            Run::Line { way, .. } => match surface {
                Surface::Plane(_) => Some(line()),
                Surface::Cylinder(wall) if along(wall.axis(), way) => {
                    Some(circle(self.flat(wall.origin()), wall.radius()))
                }
                _ => None,
            },
            Run::Turn { axis, .. } => {
                let on_axis = |p: Point3<f64>| (p - self.origin).cross(&axis).norm() <= 10.0 * tol;
                match surface {
                    Surface::Plane(plane) if along(plane.normal(), axis) => Some(line()),
                    Surface::Cylinder(wall) if along(wall.axis(), axis) => {
                        on_axis(wall.origin()).then(line)
                    }
                    Surface::Cone(cone) if along(cone.axis(), axis) => {
                        on_axis(cone.apex()).then(line)
                    }
                    Surface::Sphere(ball) if on_axis(ball.center()) => {
                        Some(circle(self.flat(ball.center()), ball.radius()))
                    }
                    Surface::Torus(ring) if along(ring.z_dir(), axis) => on_axis(ring.center())
                        .then(|| {
                            let hub = self.flat(ring.center()).y;
                            circle(Point2::new(ring.major_radius(), hub), ring.minor_radius())
                        }),
                    _ => None,
                }
            }
        }
    }
}

/// A face's piece of the section, followed away from the edge.
#[derive(Debug, Clone, Copy)]
struct Piece {
    trace: Trace,
    start: Point2<f64>,
    end: Point2<f64>,
    /// Which way it sets out.
    way: Vector2<f64>,
    /// The ball may rest on it.
    open: bool,
    /// It turns toward the ball where it ends, and the ball may ride there.
    rim: bool,
}

impl Piece {
    fn turning(&self) -> Option<(Point2<f64>, f64, f64)> {
        match self.trace {
            Trace::Line { .. } => None,
            Trace::Circle { center, radius, .. } => {
                let side = (self.start - center).perp(&self.way);
                Some((center, radius, side.signum()))
            }
        }
    }

    /// How far along it from its start `point` lies, as a length.
    fn place(&self, point: Point2<f64>) -> f64 {
        match self.turning() {
            None => (point - self.start).dot(&self.way),
            Some((center, radius, side)) => {
                let turned = angle_of(point - center) - angle_of(self.start - center);
                let turned = (side * turned).rem_euclid(TAU);
                radius * if turned > TAU - 1.0e-7 { 0.0 } else { turned }
            }
        }
    }

    fn holds(&self, point: Point2<f64>, tol: f64) -> bool {
        let place = self.place(point);
        place >= -tol && place <= self.place(self.end) + tol
    }

    fn distance(&self, point: Point2<f64>, tol: f64) -> f64 {
        let ends = (point - self.start).norm().min((point - self.end).norm());
        let foot = self.trace.foot(point).filter(|&foot| self.holds(foot, tol));
        foot.map_or(ends, |foot| ends.min((point - foot).norm()))
    }

    /// The point a straight `distance` from its start.
    fn at_distance(&self, distance: f64) -> Option<Point2<f64>> {
        if self.turning().is_none() {
            return Some(self.start + self.way * distance);
        }
        let about = Trace::Circle {
            center: self.start,
            radius: distance,
            inside: true,
        };
        let points = self.trace.crossings(&about).into_iter();
        points.min_by(|a, b| self.place(*a).total_cmp(&self.place(*b)))
    }

    /// The way it runs at `point`.
    fn heading(&self, point: Point2<f64>) -> Option<Vector2<f64>> {
        let Some((center, _, side)) = self.turning() else {
            return Some(self.way);
        };
        let arm = (point - center).try_normalize(1.0e-12)?;
        Some(Vector2::new(-arm.y, arm.x) * side)
    }
}

/// Where the ball rests on one side.
#[derive(Debug, Clone, Copy)]
struct Rest {
    piece: usize,
    point: Point2<f64>,
    on_rim: bool,
}

/// One edge to round, and the ball in its section.
struct Roll {
    section: Section,
    convex: bool,
    sides: [Vec<Piece>; 2],
    rests: [Rest; 2],
    corner: Point2<f64>,
    /// The ball's centre and radius, or none where a chamfer runs straight
    /// from side to side.
    ball: Option<(Point2<f64>, f64)>,
    faces: [FaceId; 2],
}

impl Roll {
    /// Whether the ball rests past a face beside the edge, or just where one
    /// ends in a rim, which leaves nothing of it.
    fn is_past_a_face(&self, tol: f64) -> bool {
        self.rests.iter().zip(&self.sides).any(|(rest, pieces)| {
            let piece = &pieces[rest.piece];
            let at_rim = piece.rim && (rest.point - piece.end).norm() <= tol;
            rest.piece > 0 || rest.on_rim || at_rim
        })
    }
}

/// An edge where it passes through the section: the point, and its parameter.
type Crossing = (EdgeId, Point3<f64>, f64);
/// A ball by its rank, least first, with its centre and where it rests.
type Found = ((bool, f64), Point2<f64>, [Rest; 2]);

/// Follows the solid's section away from `edge`, first over `face`.
fn follow(
    body: &Body,
    beside: &BTreeMap<EdgeId, BTreeSet<FaceId>>,
    section: &Section,
    (edge, mut face): (EdgeId, FaceId),
    convex: bool,
    (reach, tol): (f64, f64),
) -> Option<Vec<Piece>> {
    let mut pieces: Vec<Piece> = Vec::new();
    let geometry = body.edge(edge).ok()?;
    let middle = 0.5 * (geometry.range.0 + geometry.range.1);
    let mut from = (edge, geometry.curve.point(middle).ok()?, middle);
    let mut open = true;
    for _ in 0..FACES {
        let Some(trace) = section.trace(body, face, from.1, tol) else {
            break;
        };
        let into = faces::into_face(body, face, from.0, from.2)?;
        let way = section.flat_way(into).try_normalize(1.0e-6)?;
        let start = section.flat(from.1);
        let mut piece = Piece {
            trace,
            start,
            end: start + way * 1.0e3 * reach,
            way,
            open,
            rim: false,
        };
        // A face that bends as the round does is cut by it, not ridden.
        if let Trace::Circle { inside, .. } = trace {
            piece.open &= pieces.is_empty() || inside != convex;
        }
        open = piece.open;
        let mut next: Option<(f64, Crossing)> = None;
        for (&other, pair) in beside {
            if other == from.0 || !pair.contains(&face) || pair.len() != 2 {
                continue;
            }
            for (point, t) in crossings(body, other, section)? {
                let flat = section.flat(point);
                let off = trace
                    .foot(flat)
                    .is_none_or(|p| (p - flat).norm() > 100.0 * tol);
                let place = piece.place(flat);
                if !off && place > 10.0 * tol && next.is_none_or(|(least, _)| place < least) {
                    next = Some((place, (other, point, t)));
                }
            }
        }
        let Some((place, at)) = next else {
            // An arc that meets no edge has no end to measure.
            if piece.turning().is_none() {
                pieces.push(piece);
            }
            break;
        };
        piece.end = section.flat(at.1);
        let beyond = beside.get(&at.0)?.iter().copied().find(|&f| f != face)?;
        let here = ocad_topoalgo::face_normal_at(body, face, at.1)?.try_normalize(1.0e-12)?;
        let there = ocad_topoalgo::face_normal_at(body, beyond, at.1)?.try_normalize(1.0e-12)?;
        let onward = faces::into_face(body, beyond, at.0, at.2)?;
        if here.angle(&there) > SMOOTH {
            let turns_out = onward.dot(&here) < 0.0;
            piece.rim = open && turns_out != convex;
            open = false;
        }
        let far = place > 4.0 * reach;
        pieces.push(piece);
        if far {
            break;
        }
        face = beyond;
        from = at;
    }
    (!pieces.is_empty()).then_some(pieces)
}

/// Where an edge passes through the section, each with its parameter.
fn crossings(body: &Body, edge: EdgeId, section: &Section) -> Option<Vec<(Point3<f64>, f64)>> {
    const STEPS: usize = 32;
    let geometry = body.edge(edge).ok()?;
    if geometry.degenerated {
        return Some(Vec::new());
    }
    let across = section.across();
    let (from, to) = geometry.range;
    let at = |k: usize| from + (to - from) * k as f64 / STEPS as f64;
    let side = |t: f64| {
        let point = geometry.curve.point(t).ok()?;
        Some((point - section.origin).dot(&across))
    };
    let mut found = Vec::new();
    for k in 0..STEPS {
        let (mut low, mut high) = (at(k), at(k + 1));
        let (first, last) = (side(low)?, side(high)?);
        if first == 0.0 && last == 0.0 || (first > 0.0) == (last > 0.0) {
            continue;
        }
        for _ in 0..60 {
            let middle = 0.5 * (low + high);
            if (side(middle)? > 0.0) == (first > 0.0) {
                low = middle;
            } else {
                high = middle;
            }
        }
        let t = 0.5 * (low + high);
        let point = geometry.curve.point(t).ok()?;
        let turned = matches!(section.run, Run::Turn { .. });
        if !turned || section.flat(point).x > 0.0 {
            found.push((point, t));
        }
    }
    Some(found)
}

/// The curve under any trims.
fn untrimmed(curve: &Curve3) -> &Curve3 {
    match curve {
        Curve3::Trimmed(trimmed) => untrimmed(&trimmed.basis),
        other => other,
    }
}

/// Puts the ball of `radius` against both sides of an edge.
fn roll(
    body: &Body,
    beside: &BTreeMap<EdgeId, BTreeSet<FaceId>>,
    edge: EdgeId,
    radius: f64,
    tol: f64,
) -> Option<Roll> {
    let section = Section::of(body, edge, tol)?;
    let convex = faces::turns_out(body, edge, beside)?;
    let faces: Vec<FaceId> = beside.get(&edge)?.iter().copied().collect();
    let faces: [FaceId; 2] = faces.try_into().ok()?;
    let side = |k: usize| {
        let from = (edge, faces[k]);
        follow(body, beside, &section, from, convex, (radius, tol))
    };
    let sides = [side(0)?, side(1)?];
    let corner = sides[0][0].start;
    // Toward the ball along an outward normal.
    let toward = if convex { -1.0 } else { 1.0 };
    let clear = |center: Point2<f64>| {
        let all = sides.iter().flatten();
        all.fold(f64::INFINITY, |least, piece| {
            least.min(piece.distance(center, tol))
        }) >= radius - tol
    };
    // The curves the centre lies on, resting on each piece or rim.
    let places = |pieces: &[Piece]| {
        let mut places = Vec::new();
        for (k, piece) in pieces.iter().enumerate() {
            if piece.open {
                places.extend(piece.trace.offset(toward * radius).map(|on| (k, false, on)));
            }
            if piece.rim {
                let about = Trace::Circle {
                    center: piece.end,
                    radius,
                    inside: true,
                };
                places.push((k, true, about));
            }
        }
        places
    };
    let rest = |pieces: &[Piece], (k, on_rim, _): (usize, bool, Trace), center: Point2<f64>| {
        let piece = &pieces[k];
        if on_rim {
            let arm = center - piece.end;
            let past = piece.heading(piece.end)?.dot(&arm) >= -tol;
            let above = toward * piece.trace.outward(piece.end)?.dot(&arm) >= -tol;
            return (past && above).then_some(Rest {
                piece: k,
                point: piece.end,
                on_rim,
            });
        }
        let point = piece.trace.foot(center)?;
        let touches = ((center - point).norm() - radius).abs() <= tol
            && toward * piece.trace.outward(point)?.dot(&(center - point)) > 0.0;
        (touches && piece.holds(point, tol)).then_some(Rest {
            piece: k,
            point,
            on_rim,
        })
    };
    let mut best: Option<Found> = None;
    for a in places(&sides[0]) {
        for b in places(&sides[1]) {
            for center in a.2.crossings(&b.2) {
                let rests = (rest(&sides[0], a, center), rest(&sides[1], b, center));
                let (Some(first), Some(second)) = rests else {
                    continue;
                };
                if !clear(center) {
                    continue;
                }
                let past = first.piece + second.piece > 0 || first.on_rim || second.on_rim;
                let rank = (past, (center - corner).norm());
                if best.is_none_or(|(least, _, _)| rank < least) {
                    best = Some((rank, center, [first, second]));
                }
            }
        }
    }
    let (_, center, rests) = best?;
    Some(Roll {
        section,
        convex,
        sides,
        rests,
        corner,
        ball: Some((center, radius)),
        faces,
    })
}

/// Rounds a tangent chain whose ball somewhere rests past a face beside its
/// edges; `None` where it nowhere does.
pub(super) fn try_riding(
    body: &Body,
    edges: &[EdgeId],
    radius: f64,
    t: &Tolerances,
) -> Option<Body> {
    if body.topo().len_solids() != 1 {
        return None;
    }
    let tol = match_tol(t, scale_of(body));
    let beside = faces::sides(body);
    let chain = grown(body, &beside, edges)?;
    let rolls = chain
        .iter()
        .map(|&edge| Some((edge, roll(body, &beside, edge, radius, tol)?)))
        .collect::<Option<Vec<_>>>()?;
    let convex = rolls.first()?.1.convex;
    if !rolls.iter().any(|(_, roll)| roll.is_past_a_face(tol))
        || rolls.iter().any(|(_, roll)| roll.convex != convex)
    {
        return None;
    }
    made(body, &chain, &rolls, tol, t)
}

/// The solid with what each roll leaves cut from it, or joined to it.
fn made(
    body: &Body,
    chain: &BTreeSet<EdgeId>,
    rolls: &[(EdgeId, Roll)],
    tol: f64,
    t: &Tolerances,
) -> Option<Body> {
    let convex = rolls.first()?.1.convex;
    let before = crate::delete::volume_of(body, t).ok()?;
    let (mut result, mut most) = (body.clone(), 0.0);
    let op = if convex { BoolOp::Cut } else { BoolOp::Fuse };
    for (edge, roll) in rolls {
        let (tool, volume) = swept(body, chain, *edge, roll, tol, t)?;
        most += volume;
        result = crate::builder::boolean_with_builder(op, &result, &tool, t).ok()?;
    }
    // Past the end of the face the ball rests on there is less to change.
    let changed = crate::delete::volume_of(&result, t).ok()? - before;
    let changed = if convex { -changed } else { changed };
    let slack = 1.0e-8 * before.max(scale_of(body).powi(3));
    if result.topo().len_solids() != 1 || changed <= 0.0 || changed > most + slack {
        return None;
    }
    if !tool::settle_tolerances(&mut result, t) {
        return None;
    }
    validate_result_like(&result, body, t).ok()?;
    Some(result)
}

/// The widest turn a chamfer's chain runs on through.
const CHAIN_ANGLE: f64 = PI / 36.0;

/// The requests, and one more for every edge the chamfer runs on along: at
/// each end the next edge nearest in direction that turns the same way, its
/// distances measured on the faces that carry on from the first edge's.
pub(super) fn chained(body: &Body, requests: &[ChamferRequest]) -> Vec<ChamferRequest> {
    let beside = faces::sides(body);
    let mut all = requests.to_vec();
    let mut k = 0;
    while let Some(&request) = all.get(k) {
        k += 1;
        let sided = !matches!(request.spec, ChamferSpec::Symmetric(_));
        if sided && request.face.is_none() {
            continue;
        }
        for vertex in ends(body, request.edge).into_iter().flatten() {
            let Some((edge, face)) = onward(body, &beside, &request, vertex) else {
                continue;
            };
            if all.iter().all(|other| other.edge != edge) {
                let face = if sided { face } else { None };
                let spec = request.spec;
                all.push(ChamferRequest { edge, spec, face });
            }
        }
    }
    all
}

/// The edge a chamfer runs on along past `vertex`, and its reference face.
fn onward(
    body: &Body,
    beside: &BTreeMap<EdgeId, BTreeSet<FaceId>>,
    request: &ChamferRequest,
    vertex: VertexId,
) -> Option<(EdgeId, Option<FaceId>)> {
    let convex = faces::turns_out(body, request.edge, beside)?;
    let way = -leaving(body, request.edge, vertex)?;
    let mut best: Option<(f64, EdgeId)> = None;
    for &other in beside.keys() {
        if other == request.edge
            || !ends(body, other).is_some_and(|ends| ends.contains(&vertex))
            || faces::turns_out(body, other, beside) != Some(convex)
        {
            continue;
        }
        let turn = leaving(body, other, vertex)?.angle(&way);
        if turn < CHAIN_ANGLE && best.is_none_or(|(least, _)| turn < least) {
            best = Some((turn, other));
        }
    }
    let edge = best?.1;
    let point = body.point(vertex).ok()?;
    let normal = |face| ocad_topoalgo::face_normal_at(body, face, point);
    let face = request.face.and_then(|face| {
        let from = normal(face)?;
        let near = |&face: &FaceId| normal(face).map_or(PI, |n| n.angle(&from));
        let pair = beside.get(&edge)?.iter().copied();
        pair.min_by(|a, b| near(a).total_cmp(&near(b)))
    });
    Some((edge, face))
}

/// Chamfers a tangent chain of straight and round edges piece by piece;
/// `None` where an edge or its faces are of another kind.
pub(super) fn try_chamfer(
    body: &Body,
    requests: &[ChamferRequest],
    t: &Tolerances,
) -> Option<Body> {
    if body.topo().len_solids() != 1 {
        return None;
    }
    let tol = match_tol(t, scale_of(body));
    let beside = faces::sides(body);
    let named: Vec<EdgeId> = requests.iter().map(|request| request.edge).collect();
    let chain = grown(body, &beside, &named)?;
    if chain.len() != named.len() {
        return None;
    }
    let rolls = requests
        .iter()
        .map(|request| Some((request.edge, bevel(body, &beside, request, tol)?)))
        .collect::<Option<Vec<_>>>()?;
    let convex = rolls.first()?.1.convex;
    if rolls.iter().any(|(_, roll)| roll.convex != convex) {
        return None;
    }
    made(body, &chain, &rolls, tol, t)
}

/// A chamfer's section, each contact its straight distance from the edge.
fn bevel(
    body: &Body,
    beside: &BTreeMap<EdgeId, BTreeSet<FaceId>>,
    request: &ChamferRequest,
    tol: f64,
) -> Option<Roll> {
    let edge = request.edge;
    let section = Section::of(body, edge, tol)?;
    let faces: Vec<FaceId> = beside.get(&edge)?.iter().copied().collect();
    let faces: [FaceId; 2] = faces.try_into().ok()?;
    let distances = match request.spec {
        ChamferSpec::Symmetric(d) => [d, d],
        ChamferSpec::TwoDistances(a, b) if request.face == Some(faces[0]) => [a, b],
        ChamferSpec::TwoDistances(a, b) if request.face == Some(faces[1]) => [b, a],
        _ => return None,
    };
    let convex = faces::turns_out(body, edge, beside)?;
    let side = |k: usize| {
        let from = (edge, faces[k]);
        let pieces = follow(body, beside, &section, from, convex, (distances[k], tol))?;
        let first = pieces.first()?;
        let mut point = first.at_distance(distances[k])?;
        if matches!(section.run, Run::Turn { .. }) && point.x < 0.0 {
            // As far as the axis, and no further.
            if point.x < -tol {
                return None;
            }
            point.x = 0.0;
        }
        let rest = Rest {
            piece: 0,
            point,
            on_rim: false,
        };
        first.holds(point, tol).then_some((pieces, rest))
    };
    let ((first, a), (second, b)) = (side(0)?, side(1)?);
    Some(Roll {
        corner: first[0].start,
        section,
        convex,
        sides: [first, second],
        rests: [a, b],
        ball: None,
        faces,
    })
}

/// The named edges and those that run on from them without a corner.
fn grown(
    body: &Body,
    beside: &BTreeMap<EdgeId, BTreeSet<FaceId>>,
    edges: &[EdgeId],
) -> Option<BTreeSet<EdgeId>> {
    let mut chain = BTreeSet::new();
    let mut waiting = edges.to_vec();
    while let Some(edge) = waiting.pop() {
        if !chain.insert(edge) {
            continue;
        }
        for vertex in ends(body, edge)? {
            let way = leaving(body, edge, vertex)?;
            for &other in beside.keys() {
                if other == edge || !ends(body, other).is_some_and(|ends| ends.contains(&vertex)) {
                    continue;
                }
                if faces::turns_out(body, other, beside).is_none() {
                    continue;
                }
                if leaving(body, other, vertex)?.angle(&-way) < SMOOTH {
                    waiting.push(other);
                } else if chain.contains(&other) || edges.contains(&other) {
                    // Two rounds would meet at a corner.
                    return None;
                }
            }
        }
    }
    Some(chain)
}

fn ends(body: &Body, edge: EdgeId) -> Option<[VertexId; 2]> {
    Some([body.topo().edge_start(edge)?, body.topo().edge_end(edge)?])
}

/// The way an edge sets out from its end `vertex`.
fn leaving(body: &Body, edge: EdgeId, vertex: VertexId) -> Option<Vector3<f64>> {
    let geometry = body.edge(edge).ok()?;
    if geometry.degenerated {
        return None;
    }
    let at_start = body.topo().edge_start(edge)? == vertex;
    let (from, to) = geometry.range;
    let way = geometry
        .curve
        .derivative(if at_start { from } else { to })
        .ok()?;
    (if at_start { way } else { -way }).try_normalize(1.0e-12)
}

/// The solid between the ball and the faces, swept along the edge and grown
/// a little past the faces, and the volume without that growth.
fn swept(
    body: &Body,
    chain: &BTreeSet<EdgeId>,
    edge: EdgeId,
    roll: &Roll,
    tol: f64,
    t: &Tolerances,
) -> Option<(Body, f64)> {
    let mut margin = f64::INFINITY;
    for (pieces, rest) in roll.sides.iter().zip(&roll.rests) {
        for (k, piece) in pieces[..=rest.piece].iter().enumerate() {
            let end = if k == rest.piece {
                rest.point
            } else {
                piece.end
            };
            margin = margin.min(0.25 * piece.place(end).max(4.0 * tol));
            if let Some((_, bend, _)) = piece.turning() {
                margin = margin.min(0.25 * bend);
            }
        }
    }
    let grown = [grown_side(roll, 0, margin)?, grown_side(roll, 1, margin)?];
    let front = front(roll)?;

    let mut loop_ = Vec::new();
    loop_.extend(grown[0].iter().cloned());
    let corners = [corner_of(roll, 0, margin)?, corner_of(roll, 1, margin)?];
    loop_.push(segment(corners[0], corners[1])?.0);
    loop_.extend(
        grown[1]
            .iter()
            .rev()
            .map(reversed)
            .collect::<Option<Vec<_>>>()?,
    );
    loop_.push(front.clone());

    // The section's own outline, for what the sweep should change.
    let mut outline = Vec::new();
    for (pieces, rest) in roll.sides.iter().zip(&roll.rests) {
        let mut side = Vec::new();
        for (k, piece) in pieces[..=rest.piece].iter().enumerate() {
            let end = if k == rest.piece {
                rest.point
            } else {
                piece.end
            };
            side.push(piece.trace.piece(piece.start, end)?.0);
        }
        outline.push(side);
    }
    let mut boundary: Vec<Curve2> = outline[1]
        .iter()
        .rev()
        .map(reversed)
        .collect::<Option<_>>()?;
    boundary.extend(outline[0].iter().cloned());
    boundary.push(reversed(&front)?);
    let (area, moment) = measure(&boundary)?;

    let [from, to] = ends(body, edge)?;
    let joined = |vertex: VertexId| {
        chain
            .iter()
            .any(|&other| other != edge && ends(body, other).is_some_and(|e| e.contains(&vertex)))
    };
    let section = &roll.section;
    match section.run {
        Run::Line { way, length } => {
            let edge_faces = blend_edge_face_map(body);
            let past = |vertex: VertexId, out: Vector3<f64>| {
                if joined(vertex) {
                    return Some(0.0);
                }
                let (sides, convex) = (&roll.faces, roll.convex);
                let clear = end_is_clear(body, &edge_faces, vertex, sides, out, convex, tol, t)?;
                Some(if clear { margin } else { 0.0 })
            };
            let (before, after) = (past(from, -way)?, past(to, way)?);
            let origin = section.origin - way * (0.5 * length + before);
            let plane = Plane::try_new(origin, section.x, section.y).ok()?;
            let profile = crate::operations::Profile::new(plane, vec![loop_]);
            let options = crate::operations::ExtrudeOptions::default();
            let run = length + before + after;
            let tool = crate::extrude::extrude_profile(&profile, way, run, &options, t).ok()?;
            Some((tool, area.abs() * length))
        }
        Run::Turn { axis, angle } => {
            let whole = from == to;
            if !whole && !(joined(from) && joined(to)) {
                return None;
            }
            let back = nalgebra::Rotation3::from_axis_angle(
                &nalgebra::Unit::new_normalize(axis),
                -0.5 * angle,
            );
            let plane = Plane::try_new(section.origin, back * section.x, axis).ok()?;
            let profile = crate::operations::Profile::new(plane, vec![loop_]);
            let angle = if whole { TAU } else { angle };
            let tool =
                crate::revolve::revolve_profile(&profile, section.origin, axis, angle, t).ok()?;
            Some((tool, moment.abs() * angle))
        }
    }
}

/// The section of the new face, from the second side to the first.
fn front(roll: &Roll) -> Option<Curve2> {
    let [first, second] = roll.rests.map(|rest| rest.point);
    let Some((center, radius)) = roll.ball else {
        return Some(segment(second, first)?.0);
    };
    let start = angle_of(second - center);
    let mut sweep = wrapped(angle_of(first - center) - start);
    // The way round that passes the edge.
    let middle = start + 0.5 * sweep - angle_of(roll.corner - center);
    if wrapped(middle).abs() > 0.5 * sweep.abs() + 1.0e-9 {
        sweep -= TAU * sweep.signum();
    }
    Some(arc(center, radius, start, sweep)?.0)
}

fn wrapped(angle: f64) -> f64 {
    angle - TAU * ((angle + PI) / TAU).floor()
}

/// The edge's point moved off side `k`'s first face, away from the ball.
fn corner_of(roll: &Roll, k: usize, margin: f64) -> Option<Point2<f64>> {
    let away = if roll.convex { margin } else { -margin };
    Some(roll.corner + roll.sides[k][0].trace.outward(roll.corner)? * away)
}

/// One side's faces moved away from the ball, from where the ball rests back
/// to the edge.
fn grown_side(roll: &Roll, k: usize, margin: f64) -> Option<Vec<Curve2>> {
    let sign = if roll.convex { 1.0 } else { -1.0 };
    let (pieces, rest) = (&roll.sides[k], roll.rests[k]);
    let away = |piece: &Piece, p: Point2<f64>| Some(piece.trace.outward(p)? * sign);
    let last = &pieces[rest.piece];
    let mut from = rest.point + away(last, rest.point)? * margin;
    if matches!(roll.section.run, Run::Turn { .. }) && rest.point.x <= 0.0 {
        // Leaves the axis at once: a part turn has no side along it.
        from -= last.way * margin;
    }
    if rest.on_rim {
        // Halfway between the two faces at the rim.
        let next = pieces.get(rest.piece + 1).map(|next| next.way)?;
        let half = (next - last.way).try_normalize(1.0e-9)?;
        let off = half.dot(&away(last, rest.point)?);
        if last.turning().is_some() || off < 0.2 {
            return None;
        }
        from = rest.point + half * (margin / off);
        if last.place(from) <= 0.0 {
            return None;
        }
    }
    let mut curves = vec![segment(rest.point, from)?.0];
    for piece in pieces[..=rest.piece].iter().rev() {
        let to = piece.start + away(piece, piece.start)? * margin;
        curves.push(piece.trace.offset(sign * margin)?.piece(from, to)?.0);
        from = to;
    }
    Some(curves)
}

fn reversed(curve: &Curve2) -> Option<Curve2> {
    let Curve2::Trimmed(trimmed) = curve else {
        return None;
    };
    let mut turned = trimmed.clone();
    turned.sense = !turned.sense;
    Some(Curve2::Trimmed(turned))
}

/// The area inside a closed run of lines and arcs, and its first moment
/// about `x = 0`.
fn measure(boundary: &[Curve2]) -> Option<(f64, f64)> {
    // Three-point Gauss over short steps.
    const STEPS: usize = 64;
    let node = 0.6_f64.sqrt();
    let (mut area, mut moment) = (0.0, 0.0);
    for curve in boundary {
        let Curve2::Trimmed(trimmed) = curve else {
            return None;
        };
        let sign = if trimmed.sense { 1.0 } else { -1.0 };
        let step = (trimmed.u2 - trimmed.u1) / STEPS as f64;
        for k in 0..STEPS {
            let middle = trimmed.u1 + (k as f64 + 0.5) * step;
            for (at, weight) in [(-node, 5.0), (0.0, 8.0), (node, 5.0)] {
                let u = middle + 0.5 * step * at;
                let (p, d) = (trimmed.basis.point(u), trimmed.basis.derivative(u));
                let part = sign * weight / 18.0 * step * d.y;
                area += p.x * part;
                moment += 0.5 * p.x * p.x * part;
            }
        }
    }
    Some((area, moment))
}
