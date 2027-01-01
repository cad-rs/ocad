//! Stage 1: the named edges read from the solid.

use super::*;

/// A chain of edges between two faces, smooth along its run: closed, so a
/// strip along it has no ends, or run from one end face to another.
#[derive(Clone)]
pub(super) struct Rim {
    pub pieces: Vec<Piece>,
    /// What stops it at its start and at its end; nothing where it closes.
    pub ends: Option<[End; 2]>,
    /// The stretch a strip is laid over, in lengths of the rim: past both
    /// ends of an open one, for the end faces to cut it.
    pub reach: (f64, f64),
    /// Its two faces, the lower id first.
    pub sides: [Side; 2],
    pub spokes: Vec<Spoke>,
    pub convex: bool,
    /// Whether it is the way of a ball's centre rather than an edge.
    pub of_centres: bool,
    length: f64,
}

/// Where an open rim stops.
#[derive(Clone)]
pub(super) struct End {
    pub vertex: VertexId,
    /// What cuts a strip off there; nothing where the rim's own faces come to
    /// touch, and the ball between them closes on the vertex.
    pub wall: Option<Wall>,
    /// The rim, and its end, whose strip cuts this one off instead.
    pub meets: Option<(usize, usize)>,
}

/// One face across a rim's end, meeting each of the rim's two faces in one
/// edge.
#[derive(Clone)]
pub(super) struct Wall {
    pub face: FaceId,
    surface: Surface,
    /// The sign of `du × dv` toward where the rim would run on: out of the
    /// solid or, in a pocket's corner, into it.
    past: f64,
    /// The end face's edges with the rim's faces, in the order of its sides.
    pub edges: [EdgeId; 2],
    pub graze: Option<Graze>,
    /// The edge the rim turns slightly into there: the surface is then not the
    /// face's but the plane halving the turn.
    pub halves: Option<EdgeId>,
}

/// An end face that touches one of the rim's faces where the rim ends, as the
/// round along an edge that met this one does.
#[derive(Clone, Copy)]
pub(super) struct Graze {
    /// The side whose face it touches.
    pub side: usize,
    /// Whether the strip ends before the rim does, but on the touched face,
    /// rather than past it.
    pub short: bool,
}

impl Wall {
    /// Puts the plane halving the turn in the face's place where the rim, on
    /// its `edge`, turns into one of the face's edges by less than `slight`.
    fn halve(&mut self, body: &Body, edge: EdgeId, vertex: VertexId, slight: f64) -> Option<()> {
        let from = |edge| blend_edge_tangent_at_vertex(body, edge, vertex);
        let mine = from(edge)?;
        let (next, way) = self.edges.into_iter().find_map(|next| {
            let way = from(next)?;
            let turn = way.cross(&mine).norm();
            let slight = way.dot(&mine) < 0.0 && (SMOOTH..slight).contains(&turn);
            slight.then(|| (next, (way - mine).normalize()))
        })?;
        let x = way.cross(&crate::reshape::least_axis(way)).normalize();
        let plane = Plane::try_new(body.point(vertex).ok()?, x, way.cross(&x)).ok()?;
        (self.surface, self.halves) = (Surface::Plane(plane), Some(next));
        Some(())
    }

    /// The face across an end at `point`, past which the rim would go on along
    /// `way`.
    pub fn across(
        body: &Body,
        face: FaceId,
        edges: [EdgeId; 2],
        point: Point3<f64>,
        way: Vector3<f64>,
    ) -> Option<Wall> {
        let surface = body.face(face).ok()?.surface.clone();
        let mut wall = Wall {
            face,
            surface,
            past: 1.0,
            edges,
            graze: None,
            halves: None,
        };
        let step = 1.0e-4 * way.norm();
        let rise = (wall.beyond(point + way * 1.0e-4)? - wall.beyond(point)?) / step;
        wall.past = rise.signum();
        (rise.abs() > 1.0e-3).then_some(wall)
    }

    /// Reads how the face touches one of the rim's `sides` at `point`, where
    /// the rim comes to it along the unit `way`. `None` where it does not.
    fn grazing(
        &mut self,
        body: &Body,
        sides: &[Side; 2],
        point: Point3<f64>,
        way: Vector3<f64>,
        length: f64,
    ) -> Option<()> {
        let normal = |surface: &Surface| {
            let (u, v) = ocad_topoalgo::surface_to_uv(surface, point).ok()?;
            let (_, du, dv) = surface_partials_extended(surface, u, v).ok()?;
            du.cross(&dv).try_normalize(1.0e-12)
        };
        let mine = normal(&self.surface)?;
        let touched = |side: &usize| {
            normal(&sides[*side].surface).is_some_and(|n| n.cross(&mine).norm() < 1.0e-6)
        };
        let side = (0..2).find(touched)?;
        // Which way the end face leaves along the other of the rim's faces.
        let edge = body.edge(self.edges[1 - side]).ok()?;
        let [first, last] = [edge.range.0, edge.range.1].map(|s| edge.curve.point(s).ok());
        let from_start = (first? - point).norm() <= (last? - point).norm();
        let (at, sign) = if from_start {
            (edge.range.0, 1.0)
        } else {
            (edge.range.1, -1.0)
        };
        let leaves = edge.curve.derivative(at).ok()?.try_normalize(1.0e-12)? * sign;
        let along = leaves.dot(&way);
        if along.abs() < 0.9 {
            return None;
        }
        self.past = 1.0;
        let clear = self.beyond(point + way * (0.01 * length))?;
        if clear.abs() <= 1.0e-9 * length {
            return None;
        }
        let short = along < 0.0;
        self.past = if short {
            -clear.signum()
        } else {
            clear.signum()
        };
        self.graze = Some(Graze { side, short });
        Some(())
    }

    pub fn surface(&self) -> &Surface {
        &self.surface
    }

    /// How far a point stands past the end face.
    pub fn beyond(&self, p: Point3<f64>) -> Option<f64> {
        beyond(&self.surface, self.past, p)
    }
}

/// How far a point stands out from a surface, on the side its normal times
/// `outward` points to.
pub(super) fn beyond(surface: &Surface, outward: f64, p: Point3<f64>) -> Option<f64> {
    let (u, v) = ocad_topoalgo::surface_to_uv(surface, p).ok()?;
    let (foot, du, dv) = surface_partials_extended(surface, u, v).ok()?;
    let normal = du.cross(&dv).try_normalize(1.0e-12)? * outward;
    Some((p - foot).dot(&normal))
}

/// One edge of a rim, its arc length measured panel by panel.
#[derive(Clone)]
pub(super) struct Piece {
    pub edge: EdgeId,
    curve: Curve3,
    range: (f64, f64),
    /// Whether the rim runs along the edge's own direction.
    forward: bool,
    /// Arc length of the rim up to each panel's start, and to the end.
    lengths: Vec<f64>,
}

/// A seam of one side's face that ends on the rim. The rail crosses it, and
/// the result keeps it up to there.
#[derive(Clone)]
pub(super) struct Spoke {
    pub side: usize,
    pub edge: EdgeId,
    pub vertex: VertexId,
    /// Where on the rim it ends, in turns.
    pub place: f64,
}

/// One of a rim's two faces.
#[derive(Clone)]
pub(super) struct Side {
    pub face: FaceId,
    pub surface: Surface,
    /// Sign of the face's outward normal against its surface's `du × dv`.
    pub outward: f64,
    /// The rim's direction in the face's loop.
    pub sense: Sense,
}

impl Side {
    /// The point of the surface nearest `point`.
    pub(super) fn at_foot(&self, point: Point3<f64>) -> Option<Point3<f64>> {
        let (u, v) = ocad_topoalgo::surface_to_uv(&self.surface, point).ok()?;
        self.surface.point(u, v).ok()
    }

    pub fn normal(&self, uv: (f64, f64)) -> Option<Vector3<f64>> {
        let (_, du, dv) = self.partials(uv)?;
        Some(du.cross(&dv).try_normalize(1.0e-12)? * self.outward)
    }

    /// The surface's point and partials, its periods unrolled.
    pub fn partials(&self, uv: (f64, f64)) -> Option<ocad_brep::SurfacePartials> {
        let (u, v) = self.home(uv);
        surface_partials_extended(&self.surface, u, v).ok()
    }

    /// The parameters brought into the surface's own period.
    pub fn home(&self, uv: (f64, f64)) -> (f64, f64) {
        let (pu, pv) = ocad_topoalgo::projection::surface_periods(&self.surface);
        let (u0, _, v0, _) = self.surface.uv_bounds();
        let wrap = |x: f64, period: f64, low: f64| {
            let low = if low.is_finite() { low } else { 0.0 };
            if period > 0.0 {
                low + (x - low).rem_euclid(period)
            } else {
                x
            }
        };
        (wrap(uv.0, pu, u0), wrap(uv.1, pv, v0))
    }
}

/// Panels an edge's arc length is measured over.
const PANELS: usize = 64;

impl Piece {
    pub fn is_free(&self) -> bool {
        matches!(self.curve, Curve3::Spline(_))
    }

    fn new(
        edge: EdgeId,
        curve: Curve3,
        range: (f64, f64),
        forward: bool,
        from: f64,
    ) -> Option<Self> {
        let mut piece = Piece {
            edge,
            curve,
            range,
            forward,
            lengths: vec![from],
        };
        for k in 0..PANELS {
            let (a, b) = (piece.panel(k), piece.panel(k + 1));
            let length = piece.lengths[k] + piece.arc(a, b)?;
            piece.lengths.push(length);
        }
        Some(piece)
    }

    /// The edge's curve and range.
    pub fn run(&self) -> (Curve3, (f64, f64)) {
        (self.curve.clone(), self.range)
    }

    /// Whether the rim runs along the edge's own direction.
    pub fn ahead(&self) -> bool {
        self.forward
    }

    /// The edge's parameter at the start of panel `k` in the rim's direction.
    fn panel(&self, k: usize) -> f64 {
        let f = k as f64 / PANELS as f64;
        let f = if self.forward { f } else { 1.0 - f };
        self.range.0 + (self.range.1 - self.range.0) * f
    }

    /// Arc length between two parameters.
    fn arc(&self, a: f64, b: f64) -> Option<f64> {
        const NODES: [(f64, f64); 5] = [
            (0.0, 0.568_888_888_888_888_9),
            (0.538_469_310_105_683, 0.478_628_670_499_366_5),
            (-0.538_469_310_105_683, 0.478_628_670_499_366_5),
            (0.906_179_845_938_664, 0.236_926_885_056_189_1),
            (-0.906_179_845_938_664, 0.236_926_885_056_189_1),
        ];
        let (middle, half) = (0.5 * (a + b), 0.5 * (b - a));
        let mut sum = 0.0;
        for (x, w) in NODES {
            sum += w * self.curve.derivative(middle + half * x).ok()?.norm();
        }
        Some((sum * half).abs())
    }

    fn end(&self) -> f64 {
        self.lengths[PANELS]
    }

    /// The point and the unit tangent along the rim at arc length `at`.
    fn at(&self, at: f64) -> Option<(Point3<f64>, Vector3<f64>)> {
        let k = self.lengths.partition_point(|&l| l <= at).clamp(1, PANELS) - 1;
        let (a, b) = (self.panel(k), self.panel(k + 1));
        let want = at - self.lengths[k];
        let mut s = a + (b - a) * want / (self.lengths[k + 1] - self.lengths[k]);
        for _ in 0..8 {
            let step = (want - self.arc(a, s)?) / self.curve.derivative(s).ok()?.norm();
            s += if self.forward { step } else { -step };
            s = s.clamp(a.min(b), a.max(b));
            if step.abs() <= 1.0e-15 * (1.0 + s.abs()) {
                break;
            }
        }
        self.place(s)
    }

    fn place(&self, s: f64) -> Option<(Point3<f64>, Vector3<f64>)> {
        let tangent = self.curve.derivative(s).ok()?.try_normalize(1.0e-12)?;
        Some((
            self.curve.point(s).ok()?,
            if self.forward { tangent } else { -tangent },
        ))
    }

    /// The same past the piece's own ends, on a curve that runs on there.
    fn beyond(&self, at: f64) -> Option<(Point3<f64>, Vector3<f64>)> {
        if !matches!(
            self.curve,
            Curve3::Line(_) | Curve3::Circle(_) | Curve3::Ellipse(_) | Curve3::Spline(_)
        ) {
            return None;
        }
        let (k, want) = if at < self.lengths[0] {
            (0, self.lengths[0] - at)
        } else {
            (PANELS, at - self.end())
        };
        let from = self.panel(k);
        let ahead = if self.forward == (k == PANELS) {
            1.0
        } else {
            -1.0
        };
        let mut s = from;
        for _ in 0..12 {
            let step = (want - self.arc(from, s)?) / self.curve.derivative(s).ok()?.norm();
            s += ahead * step;
            if step.abs() <= 1.0e-15 * (1.0 + s.abs()) {
                break;
            }
        }
        self.place(s)
    }
}

impl Rim {
    pub fn length(&self) -> f64 {
        self.length
    }

    /// An edge alone between two faces. `ends` are its vertices in the direction
    /// it is run in, and whether the faces come to touch there.
    pub fn stretch(
        (edge, forward): (EdgeId, bool),
        (curve, range): (Curve3, (f64, f64)),
        sides: [Side; 2],
        ends: [(VertexId, bool); 2],
        t: &Tolerances,
    ) -> Option<Rim> {
        let piece = Piece::new(edge, curve, range, forward, 0.0)?;
        let length = piece.end();
        // Where they do not touch, other strips take over.
        let ends = ends.map(|(vertex, touch)| End {
            vertex,
            wall: None,
            meets: (!touch).then_some((0, 0)),
        });
        let mut rim = Rim {
            pieces: vec![piece],
            ends: Some(ends),
            reach: (0.0, 1.0),
            sides,
            spokes: Vec::new(),
            convex: true,
            of_centres: false,
            length,
        };
        rim.convex = convexity(&rim, t)?;
        Some(rim)
    }

    /// The edges of `runs`, single stretches that run smoothly one into the
    /// next, as one edge between the faces of the `home` one of them.
    pub fn joined(runs: &[&Rim], home: usize) -> Option<Rim> {
        let mut rim = (*runs.get(home)?).clone();
        rim.pieces.clear();
        let mut length = 0.0;
        for run in runs {
            let piece = run.pieces.first()?;
            let (curve, range) = (piece.curve.clone(), piece.range);
            let piece = Piece::new(piece.edge, curve, range, piece.forward, length)?;
            length = piece.end();
            rim.pieces.push(piece);
        }
        rim.length = length;
        Some(rim)
    }

    /// The rim with the way of the ball's centre, over `[0, 1]`, for its edge.
    pub fn led_by(mut self, centres: Curve3) -> Option<Rim> {
        let edge = self.pieces.first()?.edge;
        let piece = Piece::new(edge, centres, (0.0, 1.0), true, 0.0)?;
        self.length = piece.end();
        self.pieces = vec![piece];
        self.of_centres = true;
        Some(self)
    }

    /// The share of the rim's length that lies before `x`: less than none or
    /// more than all of it past an open rim's ends.
    pub fn along(&self, x: f64) -> f64 {
        if self.ends.is_some() {
            self.reach.0 + (self.reach.1 - self.reach.0) * x
        } else {
            x.rem_euclid(1.0)
        }
    }

    pub fn has(&self, edge: EdgeId) -> bool {
        self.pieces.iter().any(|piece| piece.edge == edge)
    }

    /// Whether an end face runs on along the rim instead of across it: the
    /// rim goes on round it there, on another pair of faces.
    pub fn runs_on(&self) -> bool {
        // Sine of the least angle an end face is crossed at.
        const ACROSS: f64 = 0.02;
        let Some(ends) = &self.ends else {
            return false;
        };
        let places = [(&ends[0], 0.0), (&ends[1], self.length)];
        places.into_iter().any(|(end, at)| {
            let piece = if at > 0.0 {
                self.pieces.last()
            } else {
                self.pieces.first()
            };
            let Some(wall) = end.wall.as_ref().filter(|wall| wall.graze.is_none()) else {
                return false;
            };
            let across = piece.and_then(|piece| piece.at(at)).and_then(|(p, along)| {
                let (u, v) = ocad_topoalgo::surface_to_uv(&wall.surface, p).ok()?;
                let (_, du, dv) = surface_partials_extended(&wall.surface, u, v).ok()?;
                Some(du.cross(&dv).try_normalize(1.0e-12)?.dot(&along).abs())
            });
            across.is_none_or(|across| across < ACROSS)
        })
    }

    /// Whether this rim's end `k` and the other's end `l`, both at `vertex`,
    /// are the two like edges of a corner whose third is of their kind too.
    fn corners_with(&self, k: usize, other: &Rim, l: usize, vertex: VertexId) -> bool {
        let halved = [(self, k), (other, l)].iter().all(|&(rim, k)| {
            let wall = rim.ends.as_ref().and_then(|ends| ends[k].wall.as_ref());
            wall.is_some_and(|wall| wall.halves.is_some())
        });
        self.third_with(k, other, l, vertex).is_some() && (halved || self.turns_in(k, other))
    }

    /// The third edge of a corner where this rim's end `k` and the other's end
    /// `l`, of the same convexity, meet at `vertex`.
    fn third_with(&self, k: usize, other: &Rim, l: usize, vertex: VertexId) -> Option<EdgeId> {
        let walls = [(self, k), (other, l)].map(|(rim, k)| {
            let end = &rim.ends.as_ref()?[k];
            end.wall.as_ref().filter(|_| end.vertex == vertex)
        });
        let [Some(mine), Some(theirs)] = walls else {
            return None;
        };
        let third = |wall: &Wall, met: &Rim| {
            let [a, b] = wall.edges;
            match (met.has(a), met.has(b)) {
                (true, false) => Some(b),
                (false, true) => Some(a),
                _ => None,
            }
        };
        let (a, b) = (third(mine, other), third(theirs, self));
        a.filter(|_| self.convex == other.convex && a == b)
    }

    /// Whether this rim comes to its end `k` from the side of the other's face
    /// there on which the third edge is of their kind.
    fn turns_in(&self, k: usize, other: &Rim) -> bool {
        let Some(mine) = self.ends.as_ref().and_then(|ends| ends[k].wall.as_ref()) else {
            return false;
        };
        // Along this rim from the corner, off the other's face at the third.
        let side = other.sides.iter().find(|side| side.face == mine.face);
        let off = || {
            let (point, tangent) = self.at([0.0, 1.0][k])?;
            let into = if k == 0 { tangent } else { -tangent };
            let uv = ocad_topoalgo::surface_to_uv(&side?.surface, point).ok()?;
            Some(side?.normal(uv)?.dot(&into))
        };
        off().is_some_and(|off| off.abs() > 1.0e-3 && (off < 0.0) == self.convex)
    }

    /// Whether the edge is one of the rim's, or ends on it.
    pub fn touches(&self, edge: EdgeId) -> bool {
        self.has(edge) || self.spokes.iter().any(|spoke| spoke.edge == edge) || self.ends_on(edge)
    }

    /// Whether the edge is one an end face meets the rim's faces in, where the
    /// strip may end past the rim.
    pub fn may_grow(&self, edge: EdgeId) -> bool {
        let past = |wall: &Wall| wall.graze.is_some_and(|graze| !graze.short);
        let mut walls = self.walls().filter(|wall| !past(wall));
        walls.any(|wall| wall.edges.contains(&edge))
    }

    /// Whether the edge is one an end face meets the rim's faces in.
    pub fn ends_on(&self, edge: EdgeId) -> bool {
        self.walls().flat_map(|wall| wall.edges).any(|e| e == edge)
    }

    /// The faces across an open rim's ends.
    pub fn walls(&self) -> impl Iterator<Item = &Wall> {
        self.ends
            .iter()
            .flatten()
            .filter_map(|end| end.wall.as_ref())
    }

    /// Whether another rim's strip cuts this one's off at an end.
    pub fn meets(&self) -> bool {
        self.ends.iter().flatten().any(|end| end.meets.is_some())
    }

    /// Whether the rim's faces come to touch at its start and at its end.
    pub fn dies(&self) -> [bool; 2] {
        let dies = |end: &End| end.wall.is_none() && end.meets.is_none();
        self.ends
            .as_ref()
            .map_or([false; 2], |[a, b]| [dies(a), dies(b)])
    }

    /// The rim's point and unit tangent at `x`, by length: in turns from its
    /// start, or on an open rim in parts of its reach.
    pub fn at(&self, x: f64) -> Option<(Point3<f64>, Vector3<f64>)> {
        let open = self.ends.is_some();
        let at = if open {
            (self.reach.0 + (self.reach.1 - self.reach.0) * x) * self.length
        } else {
            x.rem_euclid(1.0) * self.length
        };
        let piece = self
            .pieces
            .iter()
            .find(|piece| at <= piece.end())
            .or(self.pieces.last())?;
        let (point, tangent) = if open && !(0.0..=self.length).contains(&at) {
            piece.beyond(at)?
        } else {
            piece.at(at)?
        };
        if self.of_centres {
            return Some((point, tangent));
        }
        // An edge fitted through a section's points carries the fit's ripple
        // in its derivative, and a strip built square to that takes on the
        // ripple. The faces' normals tell the direction without it.
        let along = self.normals_at(point).map(|[a, b]| a.cross(&b));
        let exact = along
            .filter(|along| along.norm() > 1.0e-3)
            .map(|along| along.normalize() * along.dot(&tangent).signum())
            .filter(|exact| exact.dot(&tangent) > 1.0 - 1.0e-9);
        Some((point, exact.unwrap_or(tangent)))
    }

    /// The faces' outward normals where they meet at `point`.
    pub fn normals_at(&self, point: Point3<f64>) -> Option<[Vector3<f64>; 2]> {
        let normal =
            |side: &Side| side.normal(ocad_topoalgo::surface_to_uv(&side.surface, point).ok()?);
        Some([normal(&self.sides[0])?, normal(&self.sides[1])?])
    }

    /// How many times its own length the whole circle is that an open rim of
    /// one arc is part of.
    pub fn round(&self) -> Option<f64> {
        let ([piece], Some(_)) = (&self.pieces[..], &self.ends) else {
            return None;
        };
        let Curve3::Circle(circle) = &piece.curve else {
            return None;
        };
        Some(std::f64::consts::TAU * circle.radius() / self.length)
    }

    /// Whether the rim is a circle and both faces are turned about its axis.
    /// Its strip is then a torus, a cone, a cylinder or a plane, exactly.
    pub fn is_turned(&self, tol: f64) -> bool {
        let mut first: Option<&Circle3> = None;
        self.pieces.iter().all(|piece| {
            let Curve3::Circle(circle) = &piece.curve else {
                return false;
            };
            let same = first.is_none_or(|first| (first.center() - circle.center()).norm() <= tol);
            first = first.or(Some(circle));
            same && self
                .sides
                .iter()
                .all(|side| circle_surface_coaxial(&side.surface, circle, tol))
        })
    }

    /// The direction from the rim into a side's face, square to the rim.
    pub fn toward_face(
        &self,
        side: usize,
        point: Point3<f64>,
        tangent: Vector3<f64>,
    ) -> Option<Vector3<f64>> {
        let side = &self.sides[side];
        let uv = ocad_topoalgo::surface_to_uv(&side.surface, point).ok()?;
        let along = if side.sense.is_forward() {
            tangent
        } else {
            -tangent
        };
        side.normal(uv)?.cross(&along).try_normalize(1.0e-12)
    }
}

/// Finds the ends at which two of the rims meet, so that their strips cut
/// each other short there instead of running to a face. Says no where they
/// share a corner in any other way.
pub(super) fn meet(rims: &mut [Rim]) -> bool {
    let mut at: BTreeMap<VertexId, Vec<(usize, usize)>> = BTreeMap::new();
    for (r, rim) in rims.iter().enumerate() {
        for (k, end) in rim.ends.iter().flatten().enumerate() {
            at.entry(end.vertex).or_default().push((r, k));
        }
    }
    for (vertex, ends) in at {
        let (a, b) = match ends[..] {
            [_] => continue,
            [a, b] if a.0 != b.0 => (a, b),
            _ => return false,
        };
        if !rims[a.0].corners_with(a.1, &rims[b.0], b.1, vertex) {
            return false;
        }
        for ((r, k), other) in [(a, b), (b, a)] {
            if let Some(ends) = &mut rims[r].ends {
                ends[k].meets = Some(other);
            }
        }
    }
    true
}

/// Turns less than this are taken for smooth ones: over any blend's width they
/// open no gap of the linear tolerance.
const SMOOTH: f64 = 3.0e-8;

/// Where an edge is used: a face, a loop of it, a place in the loop.
type Use = (FaceId, usize, usize);

/// The uses of every edge.
type Uses = BTreeMap<EdgeId, Vec<Use>>;

/// The edges at every vertex.
type Around = BTreeMap<VertexId, BTreeSet<EdgeId>>;

/// The named edges as rims, each named edge run on through the edges that
/// carry it smoothly between the same two faces. `None` when a chain ends
/// other than on one face across it, or meets an edge on the way that is not
/// a seam of one of its faces.
pub(super) fn rims(
    body: &Body,
    edges: &[EdgeId],
    t: &Tolerances,
) -> Result<Option<Vec<Rim>>, BlendError> {
    rims_over(body, edges, 0.0, t)
}

/// [`rims`], with those that turn by less than `slight` into the next ending
/// on the plane that halves the turn.
pub(super) fn rims_over(
    body: &Body,
    edges: &[EdgeId],
    slight: f64,
    t: &Tolerances,
) -> Result<Option<Vec<Rim>>, BlendError> {
    let mut uses: BTreeMap<EdgeId, Vec<Use>> = BTreeMap::new();
    let mut around: BTreeMap<VertexId, BTreeSet<EdgeId>> = BTreeMap::new();
    for index in 0..body.topo().len_faces() {
        let face = FaceId(index as u32);
        let loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        for (l, loop_) in loops.iter().enumerate() {
            for (k, use_) in loop_.uses.iter().enumerate() {
                uses.entry(use_.edge).or_default().push((face, l, k));
                for vertex in [
                    body.topo().edge_start(use_.edge),
                    body.topo().edge_end(use_.edge),
                ] {
                    around
                        .entry(vertex.ok_or(BlendError::Missing)?)
                        .or_default()
                        .insert(use_.edge);
                }
            }
        }
    }
    let mut left: BTreeSet<EdgeId> = edges.iter().copied().collect();
    let mut rims = Vec::new();
    while let Some(edge) = left.first().copied() {
        let rim = match rim_from(body, edge, true, slight, (&uses, &around), t)? {
            // A chain that stops is walked again, from there to its other end.
            Walk::Stopped(last, forward) => {
                match rim_from(body, last, !forward, slight, (&uses, &around), t)? {
                    Walk::Whole(rim) => *rim,
                    _ => return Ok(None),
                }
            }
            Walk::Whole(rim) => *rim,
            Walk::Unread => return Ok(None),
        };
        left.retain(|&named| !rim.has(named));
        rims.push(rim);
    }
    Ok((!rims.is_empty()).then_some(rims))
}

/// What walking a chain from one edge on comes to.
enum Walk {
    Whole(Box<Rim>),
    /// An end, on this edge run in this direction, with the chain's start
    /// unknown.
    Stopped(EdgeId, bool),
    Unread,
}

/// What stops a chain that leaves `edge` at `vertex`.
fn end_at(
    body: &Body,
    vertex: VertexId,
    edge: EdgeId,
    pair: [FaceId; 2],
    uses: &BTreeMap<EdgeId, Vec<Use>>,
    around: &BTreeMap<VertexId, BTreeSet<EdgeId>>,
) -> Result<Option<End>, BlendError> {
    let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
    let [a, b] =
        pair.map(|face| ocad_topoalgo::face_normal_at(body, face, point)?.try_normalize(1.0e-12));
    if a.zip(b).is_some_and(|(a, b)| a.angle(&b) < 1.0e-6) {
        return Ok(Some(End {
            vertex,
            wall: None,
            meets: None,
        }));
    }
    let others: Vec<EdgeId> = around
        .get(&vertex)
        .ok_or(BlendError::Missing)?
        .iter()
        .copied()
        .filter(|&other| other != edge)
        .collect();
    if others.len() != 2 {
        return Ok(None);
    }
    // The edge each side has there, and the face on its far side.
    let across = |side: usize| {
        others.iter().find_map(|&other| {
            let &[a, b] = uses.get(&other)?.as_slice() else {
                return None;
            };
            if a.0 == pair[side] && !pair.contains(&b.0) {
                Some((other, b.0))
            } else if b.0 == pair[side] && !pair.contains(&a.0) {
                Some((other, a.0))
            } else {
                None
            }
        })
    };
    let (Some((a, face)), Some((b, far))) = (across(0), across(1)) else {
        return Ok(None);
    };
    if face != far {
        return Ok(None);
    }
    let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
    let wall = Some(Wall {
        face,
        surface: geometry.surface.clone(),
        past: 1.0,
        edges: [a, b],
        graze: None,
        halves: None,
    });
    Ok(Some(End {
        vertex,
        wall,
        meets: None,
    }))
}

fn rim_from(
    body: &Body,
    first: EdgeId,
    ahead: bool,
    slight: f64,
    (uses, around): (&Uses, &Around),
    t: &Tolerances,
) -> Result<Walk, BlendError> {
    let faces_of = |edge: EdgeId| -> Option<[Use; 2]> {
        let &[a, b] = uses.get(&edge)?.as_slice() else {
            return None;
        };
        Some(if a.0 <= b.0 { [a, b] } else { [b, a] })
    };
    let Some(home) = faces_of(first).filter(|[a, b]| a.0 != b.0) else {
        return Ok(Walk::Unread);
    };
    let pair = home.map(|(face, ..)| face);
    let mut sides = Vec::with_capacity(2);
    for (face, l, k) in home {
        let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
        let loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
        let raw = Vector3::x();
        sides.push(Side {
            face,
            surface: geometry.surface.clone(),
            outward: body.face_outward_normal(face, raw).dot(&raw).signum()
                * ocad_topoalgo::frame_sign(&geometry.surface),
            sense: if ahead {
                loops[l].uses[k].sense
            } else {
                loops[l].uses[k].sense.flipped()
            },
        });
    }
    let Ok(mut sides) = <[Side; 2]>::try_from(sides) else {
        return Ok(Walk::Unread);
    };

    let start = if ahead {
        body.topo().edge_start(first)
    } else {
        body.topo().edge_end(first)
    }
    .ok_or(BlendError::Missing)?;
    let head = end_at(body, start, first, pair, uses, around)?;
    let mut tail;
    let mut pieces: Vec<Piece> = Vec::new();
    let mut spokes = Vec::new();
    let (mut edge, mut forward, mut length) = (first, ahead, 0.0);
    loop {
        let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
        if geometry.degenerated {
            return Ok(Walk::Unread);
        }
        let piece = Piece::new(
            edge,
            geometry.curve.clone(),
            geometry.range,
            forward,
            length,
        )
        .ok_or(BlendError::Missing)?;
        length = piece.end();
        pieces.push(piece);
        let vertex = if forward {
            body.topo().edge_end(edge)
        } else {
            body.topo().edge_start(edge)
        }
        .ok_or(BlendError::Missing)?;
        tail = end_at(body, vertex, edge, pair, uses, around)?;
        if tail.is_some() {
            if head.is_none() {
                return Ok(Walk::Stopped(edge, forward));
            }
            break;
        }
        let mut next = None;
        for &other in around.get(&vertex).ok_or(BlendError::Missing)? {
            if other != edge && faces_of(other).is_some_and(|f| f.map(|(face, ..)| face) == pair) {
                if next.replace(other).is_some() {
                    return Ok(Walk::Unread);
                }
                continue;
            }
            if other == edge {
                continue;
            }
            let Some([a, b]) = faces_of(other) else {
                return Ok(Walk::Unread);
            };
            let Some(side) = (0..2).find(|&side| a.0 == pair[side] && b.0 == pair[side]) else {
                return Ok(Walk::Unread);
            };
            if spokes
                .iter()
                .any(|spoke: &Spoke| spoke.side == side && spoke.vertex == vertex)
            {
                return Ok(Walk::Unread);
            }
            spokes.push(Spoke {
                side,
                edge: other,
                vertex,
                place: length,
            });
        }
        if vertex == start {
            break;
        }
        let Some(other) = next else {
            return Ok(Walk::Unread);
        };
        forward = body.topo().edge_start(other) == Some(vertex);
        edge = other;
    }
    for spoke in &mut spokes {
        spoke.place = (spoke.place / length).rem_euclid(1.0);
    }
    for (k, piece) in pieces.iter().enumerate() {
        if tail.is_some() && k + 1 == pieces.len() {
            break;
        }
        let next = &pieces[(k + 1) % pieces.len()];
        let turn = piece
            .at(piece.end())
            .zip(next.at(next.lengths[0]))
            .map(|(a, b)| a.1.angle(&b.1));
        if turn.is_none_or(|turn| turn > t.angular.max(1.0e-6)) {
            return Ok(Walk::Unread);
        }
    }
    if head.is_some() != tail.is_some() {
        return Ok(Walk::Unread);
    }
    let ends = head.zip(tail).map(|(head, tail)| [head, tail]);
    // A seam crossed on the way is only read off a closed rim yet.
    if ends.is_some() && !spokes.is_empty() {
        return Ok(Walk::Unread);
    }
    if ends.is_some() {
        let last = pieces.len() - 1;
        for k in [0, last] {
            pieces[k].curve = run_on(&pieces[k].curve);
        }
        for side in &mut sides {
            if let Surface::Extrusion(wall) = &mut side.surface {
                wall.basis = run_on(&wall.basis);
            }
        }
    }
    let mut rim = Rim {
        pieces,
        ends,
        reach: (0.0, 1.0),
        sides,
        spokes,
        convex: true,
        of_centres: false,
        length,
    };
    let Some(convex) = convexity(&rim, t) else {
        return Ok(Walk::Unread);
    };
    rim.convex = convex;
    let last = [0, rim.pieces.len() - 1].map(|k| rim.pieces[k].edge);
    for (end, edge) in rim.ends.iter_mut().flatten().zip(last) {
        if let Some(wall) = &mut end.wall {
            let _ = wall.halve(body, edge, end.vertex, slight);
        }
    }
    let ways = [(0.0, -1.0), (1.0, 1.0)].map(|(x, ahead)| {
        rim.at(x)
            .map(|(point, tangent)| (point, tangent * (ahead * 1.0e-4 * length)))
    });
    for (end, way) in rim.ends.iter_mut().flatten().zip(ways) {
        let Some(end) = &mut end.wall else {
            continue;
        };
        let rise = way.and_then(|(point, step)| {
            let rise = end.beyond(point + step)? - end.beyond(point)?;
            Some(rise / step.norm()).filter(|rise| rise.abs() > 1.0e-3)
        });
        if let Some(rise) = rise {
            end.past = rise.signum();
            continue;
        }
        let read = way.and_then(|(point, step)| {
            end.grazing(body, &rim.sides, point, step.normalize(), length)
        });
        if read.is_none() {
            return Ok(Walk::Unread);
        }
    }
    Ok(Walk::Whole(Box::new(rim)))
}

/// A curve with room past its ends for a strip to run out there. Its
/// parameters keep their places.
fn run_on(curve: &Curve3) -> Curve3 {
    match curve {
        Curve3::Spline(spline) if curve.period().is_none() => {
            let (lo, hi) = spline.domain();
            [0.5, 0.25, 0.1]
                .into_iter()
                .find_map(|part| spline.run_on(lo - part * (hi - lo), hi + part * (hi - lo)))
                .map_or_else(|| curve.clone(), Curve3::Spline)
        }
        _ => curve.clone(),
    }
}

/// Whether the rim is convex, or `None` where its faces run smoothly into
/// each other or it turns from convex to concave.
fn convexity(rim: &Rim, t: &Tolerances) -> Option<bool> {
    const SAMPLES: usize = 24;
    let mut convex = None;
    for k in usize::from(rim.dies()[0])..SAMPLES {
        let (point, tangent) = rim.at(k as f64 / SAMPLES as f64)?;
        let into = rim.toward_face(0, point, tangent)?;
        let uv = ocad_topoalgo::surface_to_uv(&rim.sides[1].surface, point).ok()?;
        let normal = rim.sides[1].normal(uv)?;
        let mut rise = into.dot(&normal);
        if rise.abs() <= t.angular.max(1.0e-6) {
            // Folded back on each other, one face leaves the other at once
            // though they are tangent: the side it takes tells.
            let back = rim.toward_face(1, point, tangent)?;
            if into.dot(&back) <= 0.0 {
                return None;
            }
            let step = 1.0e-2 * rim.length;
            let out = rim.sides[0].at_foot(point + into * step)?;
            rise = beyond(&rim.sides[1].surface, rim.sides[1].outward, out)?;
            if rise.abs() <= t.linear {
                return None;
            }
        }
        if convex.is_some_and(|c| c != (rise < 0.0)) {
            return None;
        }
        convex = Some(rise < 0.0);
    }
    convex
}
