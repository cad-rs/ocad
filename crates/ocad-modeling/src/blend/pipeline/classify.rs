//! Stage 1: the named edges read from the solid.

use super::*;

/// A closed chain of edges between two faces, smooth all round: a strip
/// along it has no ends.
pub(super) struct Rim {
    pub pieces: Vec<Piece>,
    /// Its two faces, the lower id first.
    pub sides: [Side; 2],
    pub spokes: Vec<Spoke>,
    pub convex: bool,
    length: f64,
}

/// One edge of a rim, its arc length measured panel by panel.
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
pub(super) struct Spoke {
    pub side: usize,
    pub edge: EdgeId,
    pub vertex: VertexId,
    /// Where on the rim it ends, in turns.
    pub place: f64,
}

/// One of a rim's two faces.
pub(super) struct Side {
    pub face: FaceId,
    pub surface: Surface,
    /// Sign of the face's outward normal against its surface's `du × dv`.
    pub outward: f64,
    /// The rim's direction in the face's loop.
    pub sense: Sense,
}

impl Side {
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
        let tangent = self.curve.derivative(s).ok()?.try_normalize(1.0e-12)?;
        Some((
            self.curve.point(s).ok()?,
            if self.forward { tangent } else { -tangent },
        ))
    }
}

impl Rim {
    pub fn has(&self, edge: EdgeId) -> bool {
        self.pieces.iter().any(|piece| piece.edge == edge)
    }

    /// The rim's point and unit tangent `x` turns from its start, by length.
    pub fn at(&self, x: f64) -> Option<(Point3<f64>, Vector3<f64>)> {
        let at = x.rem_euclid(1.0) * self.length;
        let piece = self
            .pieces
            .iter()
            .find(|piece| at <= piece.end())
            .or(self.pieces.last())?;
        let (point, tangent) = piece.at(at)?;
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
    fn normals_at(&self, point: Point3<f64>) -> Option<[Vector3<f64>; 2]> {
        let normal =
            |side: &Side| side.normal(ocad_topoalgo::surface_to_uv(&side.surface, point).ok()?);
        Some([normal(&self.sides[0])?, normal(&self.sides[1])?])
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

/// Where an edge is used: a face, a loop of it, a place in the loop.
type Use = (FaceId, usize, usize);

/// The named edges as closed rims, each named edge run on through the edges
/// that carry it smoothly between the same two faces. `None` when a chain
/// ends, or meets an edge that is not a seam of one of its faces.
pub(super) fn closed_rims(
    body: &Body,
    edges: &[EdgeId],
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
        let Some(rim) = rim_from(body, edge, &uses, &around, t)? else {
            return Ok(None);
        };
        left.retain(|&named| !rim.has(named));
        rims.push(rim);
    }
    Ok((!rims.is_empty()).then_some(rims))
}

fn rim_from(
    body: &Body,
    first: EdgeId,
    uses: &BTreeMap<EdgeId, Vec<Use>>,
    around: &BTreeMap<VertexId, BTreeSet<EdgeId>>,
    t: &Tolerances,
) -> Result<Option<Rim>, BlendError> {
    let faces_of = |edge: EdgeId| -> Option<[Use; 2]> {
        let &[a, b] = uses.get(&edge)?.as_slice() else {
            return None;
        };
        Some(if a.0 <= b.0 { [a, b] } else { [b, a] })
    };
    let Some(home) = faces_of(first).filter(|[a, b]| a.0 != b.0) else {
        return Ok(None);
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
            outward: body.face_outward_normal(face, raw).dot(&raw).signum(),
            sense: loops[l].uses[k].sense,
        });
    }
    let Ok(sides) = <[Side; 2]>::try_from(sides) else {
        return Ok(None);
    };

    let start = body.topo().edge_start(first).ok_or(BlendError::Missing)?;
    let mut pieces: Vec<Piece> = Vec::new();
    let mut spokes = Vec::new();
    let (mut edge, mut forward, mut length) = (first, true, 0.0);
    loop {
        let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
        if geometry.degenerated {
            return Ok(None);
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
        let mut next = None;
        for &other in around.get(&vertex).ok_or(BlendError::Missing)? {
            if other != edge && faces_of(other).is_some_and(|f| f.map(|(face, ..)| face) == pair) {
                if next.replace(other).is_some() {
                    return Ok(None);
                }
                continue;
            }
            if other == edge {
                continue;
            }
            let Some([a, b]) = faces_of(other) else {
                return Ok(None);
            };
            let Some(side) = (0..2).find(|&side| a.0 == pair[side] && b.0 == pair[side]) else {
                return Ok(None);
            };
            if spokes
                .iter()
                .any(|spoke: &Spoke| spoke.side == side && spoke.vertex == vertex)
            {
                return Ok(None);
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
            return Ok(None);
        };
        forward = body.topo().edge_start(other) == Some(vertex);
        edge = other;
    }
    for spoke in &mut spokes {
        spoke.place = (spoke.place / length).rem_euclid(1.0);
    }
    for (k, piece) in pieces.iter().enumerate() {
        let next = &pieces[(k + 1) % pieces.len()];
        let turn = piece
            .at(piece.end())
            .zip(next.at(next.lengths[0]))
            .map(|(a, b)| a.1.angle(&b.1));
        if turn.is_none_or(|turn| turn > t.angular.max(1.0e-6)) {
            return Ok(None);
        }
    }
    let mut rim = Rim {
        pieces,
        sides,
        spokes,
        convex: true,
        length,
    };
    let Some(convex) = convexity(&rim, t) else {
        return Ok(None);
    };
    rim.convex = convex;
    Ok(Some(rim))
}

/// Whether the rim is convex, or `None` where its faces meet smoothly or it
/// turns from convex to concave.
fn convexity(rim: &Rim, t: &Tolerances) -> Option<bool> {
    const SAMPLES: usize = 24;
    let mut convex = None;
    for k in 0..SAMPLES {
        let (point, tangent) = rim.at(k as f64 / SAMPLES as f64)?;
        let into = rim.toward_face(0, point, tangent)?;
        let uv = ocad_topoalgo::surface_to_uv(&rim.sides[1].surface, point).ok()?;
        let rise = into.dot(&rim.sides[1].normal(uv)?);
        if rise.abs() <= t.angular.max(1.0e-6) || convex.is_some_and(|c| c != (rise < 0.0)) {
            return None;
        }
        convex = Some(rise < 0.0);
    }
    convex
}
