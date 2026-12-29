//! A smooth chain round a plane face, from wall to wall, where a wall turns
//! more tightly than the ball.
//!
//! Every wall leans alike on the plane, the floor, so the ball's centre runs
//! level with it, a fixed way in from the chain: a straight run leaves a
//! cylinder, an arc a torus. Where an arc is smaller than that way in, the
//! path of centres turns sharply instead. The runs on either side are then
//! laid as if the arc were not there, and the crease between them is rounded
//! by the ball that touches the arc's own wall, shrinking to nothing on the
//! floor where the runs' centres meet: what the same rounds leave when the
//! narrow one is made last.

use super::assemble::{close, head, tail};
use super::sections::{Arc, Size, arcs_strip};
use super::*;
use ocad_geom::{Curve2, Line2};
use std::f64::consts::FRAC_PI_2;

/// An edge of the chain, in the direction of the floor's loop.
struct Piece {
    edge: EdgeId,
    wall: FaceId,
    path: Path,
    ends: [VertexId; 2],
}

/// The way an edge runs along the floor.
enum Path {
    Straight {
        from: Point3<f64>,
        to: Point3<f64>,
        /// Level, away from the ball.
        out: Vector3<f64>,
    },
    Round {
        center: Point3<f64>,
        radius: f64,
        /// The axis it turns about, and the way to its start.
        about: Vector3<f64>,
        start: Vector3<f64>,
        sweep: f64,
        /// One where the ball is inside the arc, minus one outside.
        side: f64,
    },
}

impl Path {
    /// The point at the start or the end, and the level way out there.
    fn end(&self, last: bool) -> (Point3<f64>, Vector3<f64>) {
        match self {
            Path::Straight { from, to, out } => (if last { *to } else { *from }, *out),
            Path::Round {
                center,
                radius,
                about,
                start,
                sweep,
                side,
            } => {
                let arm = if last {
                    turned(*start, *about, *sweep)
                } else {
                    *start
                };
                (center + arm * *radius, arm * *side)
            }
        }
    }
}

fn turned(arm: Vector3<f64>, about: Vector3<f64>, angle: f64) -> Vector3<f64> {
    let (sin, cos) = angle.sin_cos();
    arm * cos + about.cross(&arm) * sin
}

/// The chain and the ball on it.
struct Chain {
    floor: FaceId,
    /// From the ball to the floor, square to it.
    up: Vector3<f64>,
    /// How far the walls' contacts stand above the ball's centre, as an angle.
    lean: f64,
    radius: f64,
    convex: bool,
    pieces: Vec<Piece>,
    closed: bool,
}

/// A curve over a range.
type Bit = (Curve3, (f64, f64));

/// What a piece of the chain becomes.
struct Laid {
    surface: Surface,
    sense: bool,
    /// Along the floor; none where the ball passes over the piece.
    floor: Option<Bit>,
    wall: Bit,
}

/// Where the strips of two pieces meet, or one ends: the contacts on the
/// floor and the wall, and the section from the first to the second.
struct Joint {
    contacts: [Point3<f64>; 2],
    section: Bit,
}

impl Chain {
    /// How far the ball's centre stands in from the chain.
    fn inset(&self) -> f64 {
        self.radius * (1.0 - self.lean.sin()) / self.lean.cos()
    }

    /// From the ball's centre to its contact with a wall.
    fn toward_wall(&self, out: Vector3<f64>) -> Vector3<f64> {
        out * self.lean.cos() + self.up * self.lean.sin()
    }

    fn center(&self, at: (Point3<f64>, Vector3<f64>)) -> Point3<f64> {
        at.0 - at.1 * self.inset() - self.up * self.radius
    }

    /// The radius the ball's centre turns with along an arc.
    fn run_radius(&self, path: &Path) -> Option<f64> {
        match path {
            Path::Straight { .. } => None,
            Path::Round { radius, side, .. } => Some(radius - side * self.inset()),
        }
    }

    fn swallowed(&self, k: usize) -> bool {
        self.run_radius(&self.pieces[k].path)
            .is_some_and(|radius| radius < 0.0)
    }

    fn joints(&self) -> usize {
        self.pieces.len() + usize::from(!self.closed)
    }

    /// The joint at the start or the end of a piece.
    fn joint_of(&self, k: usize, last: bool) -> usize {
        (k + usize::from(last)) % self.joints()
    }

    /// The section where two strips meet square to the run.
    fn plain(&self, at: (Point3<f64>, Vector3<f64>)) -> Option<Joint> {
        let center = self.center(at);
        let arm = self.toward_wall(at.1);
        let circle = Circle3::try_new(center, self.up, at.1, self.radius).ok()?;
        Some(Joint {
            contacts: [center + self.up * self.radius, center + arm * self.radius],
            section: (Curve3::Circle(circle), (0.0, FRAC_PI_2 - self.lean)),
        })
    }

    /// The strips and the joints, or `None` where a run between two turns is
    /// used up or a turn does not lie between two straight runs.
    fn lay(&self, t: &Tolerances) -> Option<(Vec<Laid>, Vec<Joint>)> {
        let n = self.pieces.len();
        let mut joints: Vec<Option<Joint>> = (0..self.joints()).map(|_| None).collect();
        let mut patches: BTreeMap<usize, Laid> = BTreeMap::new();
        for k in (0..n).filter(|&k| self.swallowed(k)) {
            if !self.closed && (k == 0 || k + 1 == n) {
                return None;
            }
            let (before, after) = ((k + n - 1) % n, (k + 1) % n);
            if before == after {
                return None;
            }
            let (patch, creases) = self.turn(before, k, after, t)?;
            for (last, crease) in [false, true].into_iter().zip(creases) {
                let joint = &mut joints[self.joint_of(k, last)];
                if joint.is_some() {
                    return None;
                }
                *joint = Some(crease);
            }
            patches.insert(k, patch);
        }
        for k in 0..n {
            for last in [false, true] {
                let joint = &mut joints[self.joint_of(k, last)];
                if joint.is_none() {
                    *joint = Some(self.plain(self.pieces[k].path.end(last))?);
                }
            }
        }
        let joints: Vec<Joint> = joints.into_iter().collect::<Option<_>>()?;
        let mut laid = Vec::with_capacity(n);
        for k in 0..n {
            if let Some(patch) = patches.remove(&k) {
                laid.push(patch);
                continue;
            }
            let [from, to] = [false, true].map(|last| joints[self.joint_of(k, last)].contacts);
            laid.push(self.strip(&self.pieces[k].path, from, to, t)?);
        }
        Some((laid, joints))
    }

    /// The strip along a piece the ball can follow.
    fn strip(
        &self,
        path: &Path,
        from: [Point3<f64>; 2],
        to: [Point3<f64>; 2],
        t: &Tolerances,
    ) -> Option<Laid> {
        // The middle of the sections, for the surface's seam to lie across.
        let middle = |out: Vector3<f64>| (self.up + self.toward_wall(out)).normalize();
        match path {
            Path::Straight { out, .. } => {
                let along = self.along(path)?;
                let line = |side: usize| {
                    let length = (to[side] - from[side]).dot(&along);
                    let line = ocad_geom::Line3::try_new(from[side], along).ok()?;
                    (length > 10.0 * t.linear).then_some((Curve3::Line(line), (0.0, length)))
                };
                let x = -middle(*out);
                let origin = from[0] - self.up * self.radius;
                let tube =
                    Cylinder::try_new(origin, along, x, along.cross(&x), self.radius).ok()?;
                Some(Laid {
                    surface: Surface::Cylinder(tube),
                    sense: self.convex,
                    floor: Some(line(0)?),
                    wall: line(1)?,
                })
            }
            Path::Round {
                center,
                about,
                start,
                sweep,
                side,
                ..
            } => {
                let run = self.run_radius(path)?;
                let hub = center - self.up * self.radius;
                let ring = |lift: f64, radius: f64| {
                    let y = about.cross(start);
                    let circle = Circle3::try_new(hub + self.up * lift, *start, y, radius).ok()?;
                    Some((Curve3::Circle(circle), (0.0, *sweep)))
                };
                let x = -turned(*start, *about, 0.5 * sweep);
                let tube =
                    ocad_geom::Torus::try_new(hub, x, about.cross(&x), *about, run, self.radius)
                        .ok()?;
                let r = self.radius;
                Some(Laid {
                    surface: Surface::Torus(tube),
                    sense: self.convex,
                    floor: Some(ring(r, run)?),
                    wall: ring(r * self.lean.sin(), run + side * r * self.lean.cos())?,
                })
            }
        }
    }

    fn along(&self, path: &Path) -> Option<Vector3<f64>> {
        match path {
            Path::Straight { from, to, .. } => (to - from).try_normalize(1.0e-12),
            Path::Round { .. } => None,
        }
    }

    /// The rounded crease over piece `k`, between the straight runs before
    /// and after it, and its two sides.
    fn turn(
        &self,
        before: usize,
        k: usize,
        after: usize,
        t: &Tolerances,
    ) -> Option<(Laid, [Joint; 2])> {
        let runs = [before, after].map(|k| &self.pieces[k].path);
        let ways = [self.along(runs[0])?, self.along(runs[1])?];
        let outs = [runs[0].end(true).1, runs[1].end(false).1];
        let starts = [
            self.center(runs[0].end(true)),
            self.center(runs[1].end(false)),
        ];
        // Where the runs' centres meet.
        let square = ways[0].cross(&ways[1]);
        let part = (starts[1] - starts[0]).cross(&ways[1]).dot(&square) / square.norm_squared();
        let hub = starts[0] + ways[0] * part;
        let out = (outs[0] + outs[1]).try_normalize(1.0e-6)?;
        let half = out.dot(&outs[0]);
        let Path::Round { center, .. } = &self.pieces[k].path else {
            return None;
        };
        let r = self.radius;
        // How far short of the runs' radius the ball in the crease is: where
        // it touches the arc's own wall, and from there on to the floor. It
        // starts to change as that wall narrows, so the two meet smoothly.
        let (sin, cos) = self.lean.sin_cos();
        let first = (center - hub).dot(&out) * half / cos;
        if first <= 0.0 || first >= r {
            return None;
        }
        let rate = first * sin / cos;
        let short = |angle: f64| {
            let gone = angle - self.lean;
            // Neither the ball nor what it falls short by runs out.
            if rate > 0.0 {
                let small = r - first;
                let small_now = small * small / (small + rate * gone);
                (r - small_now, rate * (small_now / small).powi(2))
            } else {
                let now = first * first / (first - rate * gone);
                (now, rate * (now / first).powi(2))
            }
        };
        let arc = |x: f64| {
            let angle = FRAC_PI_2 + (self.lean - FRAC_PI_2) * x;
            let (q, dq) = short(angle);
            let (sin, cos) = if x == 0.0 {
                (1.0, 0.0)
            } else {
                angle.sin_cos()
            };
            let level = out * (q * cos / half);
            let ball = hub + level + self.up * (q * sin);
            let speed = out * ((dq * cos - q * sin) / half) + self.up * (dq * sin + q * cos);
            // The ball touches the next one in a circle square to its way.
            let center = ball + speed * ((r - q) * dq / speed.norm_squared());
            let contacts = [0, 1].map(|side| {
                let foot = hub + ways[side] * level.dot(&ways[side]);
                foot + (outs[side] * cos + self.up * sin) * r
            });
            Some(Arc { center, contacts })
        };
        let strip = arcs_strip(r, arc, t)?;
        let last = strip.last(Size::Tapered([r; 2]))?;
        let top = hub + self.up * r;
        let foot = arc(1.0)?.contacts;
        let joint = |side: usize| Joint {
            contacts: [top, foot[side]],
            section: (strip.rails[side].clone(), (0.0, 1.0)),
        };
        let joints = [joint(0), joint(1)];
        let (p, du, dv) = strip.surface.point_and_derivatives(0.75, 0.5).ok()?;
        let away = (p - arc(0.75)?.center).dot(&du.cross(&dv)) > 0.0;
        let patch = Laid {
            surface: strip.surface,
            sense: away == self.convex,
            floor: None,
            wall: (last, (0.0, 1.0)),
        };
        Some((patch, joints))
    }

    /// Whether `q` lies between the chain and the ball's way along it.
    fn takes(&self, q: Point3<f64>, slack: f64) -> bool {
        self.pieces.iter().any(|piece| {
            let (out, center) = match &piece.path {
                Path::Straight { from, to, out } => {
                    let along = (to - from).normalize();
                    let part = (q - from).dot(&along);
                    if part < 0.0 || part > (to - from).norm() {
                        return false;
                    }
                    (*out, self.center((from + along * part, *out)))
                }
                Path::Round {
                    center,
                    radius,
                    about,
                    start,
                    sweep,
                    side,
                } => {
                    let arm = q - center;
                    let level = arm - about * arm.dot(about);
                    let Some(level) = level.try_normalize(1.0e-12) else {
                        return false;
                    };
                    let angle = about.cross(start).dot(&level).atan2(start.dot(&level));
                    if angle.rem_euclid(std::f64::consts::TAU) > *sweep {
                        return false;
                    }
                    let out = level * *side;
                    (out, self.center((center + level * *radius, out)))
                }
            };
            let arm = q - center;
            let angle = arm.dot(&self.up).atan2(arm.dot(&out));
            let wall = arm.dot(&self.toward_wall(out));
            angle > self.lean
                && angle < FRAC_PI_2
                && arm.norm() > self.radius + slack
                && wall < self.radius - slack
                && arm.dot(&self.up) < self.radius - slack
        })
    }
}

/// What the solid's faces and edges hold, for reading a chain off it.
struct Reader<'a> {
    body: &'a Body,
    faces: BTreeMap<EdgeId, Vec<FaceId>>,
    around: BTreeMap<VertexId, BTreeSet<EdgeId>>,
}

impl<'a> Reader<'a> {
    fn new(body: &'a Body) -> Option<Self> {
        let faces = blend_edge_face_map(body);
        let mut around: BTreeMap<VertexId, BTreeSet<EdgeId>> = BTreeMap::new();
        for edge in (0..body.topo().len_edges() as u32).map(EdgeId) {
            for vertex in [body.topo().edge_start(edge)?, body.topo().edge_end(edge)?] {
                around.entry(vertex).or_default().insert(edge);
            }
        }
        Some(Self {
            body,
            faces,
            around,
        })
    }

    fn fellow(&self, edge: EdgeId, face: FaceId) -> Option<FaceId> {
        match self.faces.get(&edge)?[..] {
            [a, b] if a == face && b != face => Some(b),
            [a, b] if b == face && a != face => Some(a),
            _ => None,
        }
    }

    /// The third edge at a vertex of the chain.
    fn third(&self, vertex: VertexId, two: [EdgeId; 2]) -> Option<EdgeId> {
        let mut others = self
            .around
            .get(&vertex)?
            .iter()
            .filter(|edge| !two.contains(edge));
        let third = others.next()?;
        others.next().is_none().then_some(*third)
    }

    /// The chain through `edge` round `floor`, and what each vertex of it
    /// cuts short: the walls' common edges, and the edges of an end face.
    fn chain(&self, floor: FaceId, edge: EdgeId, radius: f64, tol: f64) -> Option<Chain> {
        const SMOOTH: f64 = 1.0e-6;
        let geometry = self.body.face(floor).ok()?;
        if !matches!(geometry.surface, Surface::Plane(_)) {
            return None;
        }
        let uses = self
            .body
            .topo()
            .face_loops(floor)?
            .iter()
            .map(|loop_| &loop_.uses)
            .find(|uses| uses.iter().any(|use_| use_.edge == edge))?;
        let n = uses.len();
        let at = uses.iter().position(|use_| use_.edge == edge)?;
        let smooth = |a: usize, b: usize| -> Option<bool> {
            let (_, along) = self.end_of(&uses[a], true)?;
            let (_, next) = self.end_of(&uses[b], false)?;
            Some(along.angle(&next) < SMOOTH)
        };
        let mut run = vec![at];
        let mut closed = false;
        while smooth(run[run.len() - 1], (run[run.len() - 1] + 1) % n)? {
            let next = (run[run.len() - 1] + 1) % n;
            if next == at {
                closed = true;
                break;
            }
            run.push(next);
        }
        while !closed && smooth((run[0] + n - 1) % n, run[0])? {
            run.insert(0, (run[0] + n - 1) % n);
        }
        let normal = self.outward(floor, self.end_of(&uses[at], false)?.0)?;
        let mut sign: Option<bool> = None;
        let mut lean: Option<f64> = None;
        let mut pieces = Vec::with_capacity(run.len());
        for k in run {
            let use_ = &uses[k];
            let wall = self.fellow(use_.edge, floor)?;
            let (start, along) = self.end_of(use_, false)?;
            let (end, _) = self.end_of(use_, true)?;
            let side = self.outward(wall, start)?;
            let convex = normal.cross(&along).dot(&side) < 0.0;
            if sign.is_some_and(|sign| sign != convex) {
                return None;
            }
            sign = Some(convex);
            let (up, side) = if convex {
                (normal, side)
            } else {
                (-normal, -side)
            };
            let tilt = side.dot(&up).asin();
            if lean.is_some_and(|lean| (lean - tilt).abs() > SMOOTH) || tilt.abs() > 1.2 {
                return None;
            }
            let lean = *lean.get_or_insert(tilt);
            let out = (side - up * side.dot(&up)).normalize();
            let edge = self.body.edge(use_.edge).ok()?;
            let path = match (&edge.curve, &self.body.face(wall).ok()?.surface) {
                (Curve3::Line(_), Surface::Plane(_)) => Path::Straight {
                    from: start,
                    to: end,
                    out,
                },
                (Curve3::Circle(circle), surface)
                    if matches!(surface, Surface::Cylinder(_) | Surface::Cone(_))
                        && circle_surface_coaxial(surface, circle, tol) =>
                {
                    let arm = (start - circle.center()).normalize();
                    let about = arm.cross(&along).normalize();
                    if about.cross(&up).norm() > SMOOTH || lean.abs() > FRAC_PI_2 {
                        return None;
                    }
                    Path::Round {
                        center: circle.center(),
                        radius: circle.radius(),
                        about,
                        start: arm,
                        sweep: (edge.range.1 - edge.range.0).abs(),
                        side: arm.dot(&out).signum(),
                    }
                }
                _ => return None,
            };
            pieces.push(Piece {
                edge: use_.edge,
                wall,
                path,
                ends: [tail(self.body, use_)?, head(self.body, use_)?],
            });
        }
        let convex = sign?;
        let chain = Chain {
            floor,
            up: if convex { normal } else { -normal },
            lean: lean?,
            radius,
            convex,
            pieces,
            closed,
        };
        // A ball exactly as wide as an arc has no way along it, nor a turn.
        let level = |piece: &Piece| {
            let run = chain.run_radius(&piece.path);
            run.is_some_and(|run| run.abs() < tol)
        };
        (!chain.pieces.iter().any(level)).then_some(chain)
    }

    /// The point where a use ends or starts, and the way it runs there.
    fn end_of(&self, use_: &EdgeUse, last: bool) -> Option<(Point3<f64>, Vector3<f64>)> {
        let edge = self.body.edge(use_.edge).ok()?;
        if edge.degenerated {
            return None;
        }
        let forward = use_.sense.is_forward();
        let s = if last == forward {
            edge.range.1
        } else {
            edge.range.0
        };
        let along = edge.curve.derivative(s).ok()?.try_normalize(1.0e-12)?;
        let along = if forward { along } else { -along };
        Some((edge.curve.point(s).ok()?, along))
    }

    fn outward(&self, face: FaceId, p: Point3<f64>) -> Option<Vector3<f64>> {
        ocad_topoalgo::face_normal_at(self.body, face, p)?.try_normalize(1.0e-12)
    }

    /// What ends at each joint of the chain and is cut short there: an edge,
    /// and the contact it ends at now. `None` where the chain ends on
    /// anything but a plane across it.
    fn cut_short(&self, chain: &Chain) -> Option<Vec<(EdgeId, VertexId, usize, usize)>> {
        let n = chain.pieces.len();
        let mut cut = Vec::new();
        for (k, piece) in chain.pieces.iter().enumerate() {
            let next = &chain.pieces[(k + 1) % n];
            if k + 1 == n && !chain.closed {
                break;
            }
            let vertex = piece.ends[1];
            let upright = self.third(vertex, [piece.edge, next.edge])?;
            if self.fellow(upright, piece.wall) != Some(next.wall) {
                return None;
            }
            cut.push((upright, vertex, chain.joint_of(k, true), 1));
        }
        if chain.closed {
            return Some(cut);
        }
        for (k, last) in [(0, false), (n - 1, true)] {
            let piece = &chain.pieces[k];
            let vertex = piece.ends[usize::from(last)];
            let others: Vec<EdgeId> = self
                .around
                .get(&vertex)?
                .iter()
                .copied()
                .filter(|&edge| edge != piece.edge)
                .collect();
            let &[a, b] = &others[..] else {
                return None;
            };
            let on_floor = if self.fellow(a, chain.floor).is_some() {
                [a, b]
            } else {
                [b, a]
            };
            let across = self.fellow(on_floor[0], chain.floor)?;
            if self.fellow(on_floor[1], piece.wall) != Some(across) {
                return None;
            }
            let Surface::Plane(plane) = &self.body.face(across).ok()?.surface else {
                return None;
            };
            let (_, out) = piece.path.end(last);
            if plane.normal().cross(&chain.up.cross(&out)).norm() > 1.0e-9 {
                return None;
            }
            for (side, edge) in on_floor.into_iter().enumerate() {
                cut.push((edge, vertex, chain.joint_of(k, last), side));
            }
        }
        Some(cut)
    }
}

/// Rounds `edges` where they run in chains round plane faces and at least one
/// turns more tightly than the ball. `None` for any other request.
pub(super) fn try_turning(
    body: &Body,
    edges: &[EdgeId],
    radius: f64,
    t: &Tolerances,
) -> Result<Option<Body>, BlendError> {
    let Some(reader) = Reader::new(body) else {
        return Ok(None);
    };
    let tol = match_tol(t, 1.0);
    let turns = |chain: &Chain| (0..chain.pieces.len()).any(|k| chain.swallowed(k));
    let mut left: BTreeSet<EdgeId> = edges.iter().copied().collect();
    let mut chains: Vec<Chain> = Vec::new();
    while let Some(edge) = left.first().copied() {
        let faces = reader.faces.get(&edge).cloned().unwrap_or_default();
        let mut read: Vec<Chain> = faces
            .into_iter()
            .filter_map(|floor| reader.chain(floor, edge, radius, tol))
            .collect();
        read.sort_by_key(|chain| !turns(chain));
        if read.is_empty() {
            return Ok(None);
        }
        let chain = read.swap_remove(0);
        left.retain(|&named| chain.pieces.iter().all(|piece| piece.edge != named));
        chains.push(chain);
    }
    if !chains.iter().any(turns) {
        return Ok(None);
    }
    let mut corners = BTreeSet::new();
    let mut works = Vec::with_capacity(chains.len());
    for chain in chains {
        let ends: BTreeSet<VertexId> = chain.pieces.iter().flat_map(|p| p.ends).collect();
        if ends.iter().any(|&vertex| !corners.insert(vertex)) {
            return Ok(None);
        }
        let Some((laid, joints)) = chain.lay(t) else {
            return Ok(None);
        };
        let Some(cut) = reader.cut_short(&chain) else {
            return Ok(None);
        };
        let own: BTreeSet<EdgeId> = chain
            .pieces
            .iter()
            .map(|piece| piece.edge)
            .chain(cut.iter().map(|cut| cut.0))
            .collect();
        for edge in (0..body.topo().len_edges() as u32).map(EdgeId) {
            if !own.contains(&edge)
                && setbacks::edge_points(body, edge)?
                    .iter()
                    .any(|&q| chain.takes(q, tol))
            {
                return Ok(None);
            }
        }
        works.push(Work {
            chain,
            laid,
            joints,
            cut,
        });
    }
    let Some(result) = rebuilt(body, &works, t)? else {
        return Ok(None);
    };
    validate_result_like(&result, body, t)?;
    Ok(Some(result))
}

struct Work {
    chain: Chain,
    laid: Vec<Laid>,
    joints: Vec<Joint>,
    /// Edges cut short: the edge, its old end, and the joint's contact.
    cut: Vec<(EdgeId, VertexId, usize, usize)>,
}

/// A chain's new edges.
struct Added {
    /// Each joint's vertices, on the floor and on the wall.
    vertices: Vec<[VertexId; 2]>,
    sections: Vec<EdgeId>,
    /// Along the floor, where there is a stretch of it, and along the wall.
    rails: Vec<(Option<EdgeId>, EdgeId)>,
}

fn rebuilt(body: &Body, works: &[Work], t: &Tolerances) -> Result<Option<Body>, BlendError> {
    let mut builder = BodyBuilder::new();
    let gone: BTreeSet<VertexId> = works
        .iter()
        .flat_map(|work| &work.chain.pieces)
        .flat_map(|piece| piece.ends)
        .collect();
    let mut vertices = BTreeMap::new();
    for vertex in (0..body.topo().len_vertices() as u32).map(VertexId) {
        if !gone.contains(&vertex) {
            let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
            let tolerance = body.vertex_tolerance(vertex).unwrap_or(t.linear);
            vertices.insert(vertex, builder.add_vertex_with_tolerance(point, tolerance));
        }
    }
    let added = works
        .iter()
        .map(|work| add_edges(&mut builder, work, t))
        .collect::<Result<Vec<_>, _>>()?;

    let chained: BTreeMap<EdgeId, (usize, usize)> = works
        .iter()
        .enumerate()
        .flat_map(|(w, work)| {
            let pieces = work.chain.pieces.iter().enumerate();
            pieces.map(move |(k, piece)| (piece.edge, (w, k)))
        })
        .collect();
    let mut edges = BTreeMap::new();
    let mut shortened = BTreeSet::new();
    for edge in (0..body.topo().len_edges() as u32).map(EdgeId) {
        if chained.contains_key(&edge) {
            continue;
        }
        let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
        let mut range = [geometry.range.0, geometry.range.1];
        let ends = [body.topo().edge_start(edge), body.topo().edge_end(edge)];
        let mut mapped = Vec::with_capacity(2);
        for (which, end) in ends.into_iter().enumerate() {
            let end = end.ok_or(BlendError::Missing)?;
            if let Some(&vertex) = vertices.get(&end) {
                mapped.push(vertex);
                continue;
            }
            let found = works.iter().zip(&added).find_map(|(work, added)| {
                let of = |cut: &&(EdgeId, VertexId, usize, usize)| cut.0 == edge && cut.1 == end;
                let &(_, _, joint, side) = work.cut.iter().find(of)?;
                Some((
                    work.joints[joint].contacts[side],
                    added.vertices[joint][side],
                ))
            });
            let Some((target, vertex)) = found else {
                return Ok(None);
            };
            let (at, off) = ocad_geom::project::curve_closest_point(
                &geometry.curve,
                (
                    geometry.range.0.min(geometry.range.1),
                    geometry.range.0.max(geometry.range.1),
                ),
                target,
            )
            .map_err(|_| BlendError::Missing)?;
            if off > t.linear {
                return Ok(None);
            }
            range[which] = at;
            mapped.push(vertex);
            shortened.insert(edge);
        }
        let new = if geometry.degenerated {
            builder.add_degenerated_edge(mapped[0], t)
        } else {
            if (range[1] - range[0]) * (geometry.range.1 - geometry.range.0) <= 0.0 {
                return Ok(None);
            }
            builder.add_edge_unchecked(
                geometry.curve.clone(),
                (range[0], range[1]),
                mapped[0],
                mapped[1],
                geometry.tolerance,
            )
        };
        edges.insert(edge, new.map_err(map_build_error)?);
    }

    let mut faces = Vec::with_capacity(body.topo().len_faces());
    let mut tolerances = Vec::new();
    for face in (0..body.topo().len_faces() as u32).map(FaceId) {
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let mut loops = Vec::new();
        for loop_ in body.topo().face_loops(face).ok_or(BlendError::Missing)? {
            let mut uses = Vec::with_capacity(loop_.uses.len());
            for use_ in &loop_.uses {
                if let Some(&(w, k)) = chained.get(&use_.edge) {
                    let (floor, wall) = added[w].rails[k];
                    if works[w].chain.floor == face {
                        uses.extend(floor.map(|edge| EdgeUse {
                            edge,
                            sense: Sense::Forward,
                        }));
                    } else {
                        uses.push(EdgeUse {
                            edge: wall,
                            sense: Sense::Reversed,
                        });
                    }
                    continue;
                }
                uses.push(EdgeUse {
                    edge: edges[&use_.edge],
                    sense: use_.sense,
                });
                // Round an end face, the section comes between the two edges
                // the chain's end cuts short.
                let corner = head(body, use_).ok_or(BlendError::Missing)?;
                for (work, added) in works.iter().zip(&added) {
                    let cut = |side: usize| {
                        work.cut
                            .iter()
                            .find(|cut| cut.0 == use_.edge && cut.1 == corner && cut.3 == side)
                    };
                    let on_end = !work.chain.closed
                        && face != work.chain.floor
                        && work.chain.pieces.iter().all(|piece| piece.wall != face);
                    if !on_end {
                        continue;
                    }
                    for (side, sense) in [(0, Sense::Forward), (1, Sense::Reversed)] {
                        if let Some(&(_, _, joint, _)) = cut(side) {
                            uses.push(EdgeUse {
                                edge: added.sections[joint],
                                sense,
                            });
                        }
                    }
                }
            }
            loops.push(Loop { uses });
        }
        let new = builder
            .add_face(geometry.surface.clone(), geometry.sense, loops, t)
            .map_err(map_build_error)?;
        if geometry.window.is_some() {
            builder
                .set_face_window(new, geometry.window)
                .map_err(map_build_error)?;
        }
        if !geometry.outer.is_empty() {
            builder
                .set_face_outer(new, geometry.outer.clone())
                .map_err(map_build_error)?;
        }
        for pcurve in &geometry.pcurves {
            if let (false, Some(&edge)) =
                (shortened.contains(&pcurve.edge), edges.get(&pcurve.edge))
            {
                builder
                    .add_face_pcurve_with_sense(
                        new,
                        edge,
                        pcurve.curve.clone(),
                        pcurve.range,
                        pcurve.sense,
                    )
                    .map_err(map_build_error)?;
            }
        }
        tolerances.push((new, geometry.tolerance));
        faces.push(new);
    }
    let mut bands = Vec::with_capacity(works.len());
    for (work, added) in works.iter().zip(&added) {
        bands.push(add_faces(&mut builder, work, added, t)?);
    }
    let beside: Vec<(FaceId, &[FaceId])> = works
        .iter()
        .zip(&bands)
        .map(|(work, bands)| (work.chain.floor, bands.as_slice()))
        .collect();
    close(&mut builder, body, &faces, &beside, t)?;
    let mut result = builder.build();
    for (face, tolerance) in tolerances {
        let _ = result.set_face_tolerance(face, tolerance);
    }
    Ok(Some(result))
}

fn add_edges(builder: &mut BodyBuilder, work: &Work, t: &Tolerances) -> Result<Added, BlendError> {
    let chain = &work.chain;
    let mut vertices: Vec<[VertexId; 2]> = Vec::with_capacity(work.joints.len());
    for (index, joint) in work.joints.iter().enumerate() {
        // Both creases of a turn start in one point of the floor.
        let turn = |k: &usize| chain.swallowed(*k);
        let twin = (0..chain.pieces.len())
            .filter(turn)
            .map(|k| [false, true].map(|last| chain.joint_of(k, last)))
            .find(|pair| pair.contains(&index))
            .and_then(|[a, b]| vertices.get(a.min(b)).map(|known| known[0]));
        let mut add =
            |side: usize| builder.add_vertex_with_tolerance(joint.contacts[side], t.linear);
        let floor = twin.unwrap_or_else(|| add(0));
        vertices.push([floor, add(1)]);
    }
    let mut edge = |bit: &Bit, from: VertexId, to: VertexId| {
        builder
            .add_edge_unchecked(bit.0.clone(), bit.1, from, to, t.linear)
            .map_err(map_build_error)
    };
    let mut sections = Vec::with_capacity(work.joints.len());
    for (joint, ends) in work.joints.iter().zip(&vertices) {
        sections.push(edge(&joint.section, ends[0], ends[1])?);
    }
    let mut rails = Vec::with_capacity(work.laid.len());
    for (k, laid) in work.laid.iter().enumerate() {
        let [from, to] = [false, true].map(|last| vertices[chain.joint_of(k, last)]);
        let floor = match &laid.floor {
            Some(bit) => Some(edge(bit, from[0], to[0])?),
            None => None,
        };
        rails.push((floor, edge(&laid.wall, from[1], to[1])?));
    }
    Ok(Added {
        vertices,
        sections,
        rails,
    })
}

fn add_faces(
    builder: &mut BodyBuilder,
    work: &Work,
    added: &Added,
    t: &Tolerances,
) -> Result<Vec<FaceId>, BlendError> {
    let chain = &work.chain;
    let mut faces = Vec::with_capacity(work.laid.len());
    for (k, laid) in work.laid.iter().enumerate() {
        let [start, end] = [false, true].map(|last| chain.joint_of(k, last));
        let (floor, wall) = added.rails[k];
        let back = match floor {
            Some(edge) => edge,
            None => builder
                .add_degenerated_edge(added.vertices[start][0], t)
                .map_err(map_build_error)?,
        };
        let use_ = |edge, sense| EdgeUse { edge, sense };
        let uses = vec![
            use_(added.sections[start], Sense::Forward),
            use_(wall, Sense::Forward),
            use_(added.sections[end], Sense::Reversed),
            use_(back, Sense::Reversed),
        ];
        let face = builder
            .add_face(laid.surface.clone(), laid.sense, vec![Loop { uses }], t)
            .map_err(map_build_error)?;
        faces.push(face);
        if floor.is_some() {
            continue;
        }
        for (edge, from, along) in [
            (added.sections[start], [0.0, 0.0], [1.0, 0.0]),
            (added.sections[end], [0.0, 1.0], [1.0, 0.0]),
            (wall, [1.0, 0.0], [0.0, 1.0]),
            (back, [0.0, 0.0], [0.0, 1.0]),
        ] {
            let line = Line2::try_new(from.into(), along.into())
                .map(Curve2::Line)
                .map_err(|_| BlendError::Missing)?;
            builder
                .add_face_pcurve_with_sense(face, edge, line, (0.0, 1.0), None)
                .map_err(map_build_error)?;
        }
    }
    Ok(faces)
}
