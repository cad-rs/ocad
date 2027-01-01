//! A smooth chain between curved faces that passes from face to face.
//!
//! Where the edge crosses a line two faces touch along, or a seam, the ball's
//! contact crosses it too, but elsewhere: where the ball that touches the line
//! reaches the other side's face. Between two such places the ball rolls on
//! one pair of faces and leaves one strip; at each of them the strips on
//! either side end in the same arc of the same ball.

use super::super::assemble::{head, tail};
use super::super::classify::{End, Rim, Side, Wall};
use super::super::sections::{Size, Strip, strip};
use super::super::vertices::cut as cut_at;
use super::slid::ball_beside;
use super::*;

/// Angle within which faces touch, and edges run on.
const SMOOTH: f64 = 1.0e-6;

/// An edge of the chain, and the faces on its two sides.
#[derive(Clone, Copy)]
pub(super) struct Step {
    pub(super) use_: EdgeUse,
    pub(super) sides: [FaceId; 2],
}

/// An edge cut short, the side of the chain it is on, and its end there.
pub(super) type Cut = (EdgeId, usize, VertexId);

/// What is at a joint of the chain.
pub(super) enum Place {
    /// Edges cut short where the contacts cross them.
    Cuts(Vec<Cut>),
    /// A face across the end, and the edges it meets the two sides in.
    End(FaceId, [EdgeId; 2]),
    /// The chain's faces come to touch, and its strip closes on the point.
    Tip,
}

/// The chain, with the places its steps start at and, if open, its last end.
pub(super) struct Course {
    pub(super) steps: Vec<Step>,
    pub(super) places: Vec<Place>,
    pub(super) closed: bool,
    /// The face the edges lie on, where the first sides are faces past it.
    pub(super) covers: Option<FaceId>,
}

impl Course {
    pub(super) fn vertex(&self, body: &Body, joint: usize) -> Option<VertexId> {
        match self.steps.get(joint) {
            Some(step) => tail(body, &step.use_),
            None => head(body, &self.steps.last()?.use_),
        }
    }
}

/// Where a strip starts or ends.
pub(super) enum Stop {
    /// At this ball, where another strip goes on.
    Ball(Resting),
    /// On a point the faces touch in, with the ball that touches it.
    Tip(Resting),
    /// Cut off by a face.
    End(End),
}

impl Stop {
    fn ball(&self) -> Option<&Resting> {
        match self {
            Stop::Ball(ball) | Stop::Tip(ball) => Some(ball),
            Stop::End(_) => None,
        }
    }
}

/// The ball where its contact on one side passes from face to face.
#[derive(Clone, Copy)]
pub(super) struct Resting {
    pub(super) center: Point3<f64>,
    pub(super) contacts: [Point3<f64>; 2],
}

impl Reader<'_> {
    /// The chain through `edge` where it passes between faces, rounded by a
    /// ball of `radius`. `None` where it does not pass, or
    /// ends on more than one face.
    pub(super) fn rolled(&self, edge: EdgeId, radius: f64, t: &Tolerances) -> Option<Work> {
        // Where the ball only turns, its one contact is on the first side.
        [false, true]
            .into_iter()
            .find_map(|swapped| self.rolled_along(self.course(edge, swapped)?, radius, t))
    }

    pub(super) fn rolled_along(&self, course: Course, radius: f64, t: &Tolerances) -> Option<Work> {
        let (steps, places) = (&course.steps, &course.places);
        let n = steps.len();
        let joints = places.len();
        let tip = |joint: usize| matches!(places[joint], Place::Tip);
        if steps.iter().all(|step| step.sides == steps[0].sides) {
            return None;
        }
        let rims = steps
            .iter()
            .enumerate()
            .map(|(k, step)| {
                let touch = [tip(k), tip((k + 1) % joints)];
                let Some(face) = course.covers else {
                    return self.stretch(step, touch, t);
                };
                let sides = [face, step.sides[1]];
                let mut rim = self.stretch(&Step { sides, ..*step }, touch, t)?;
                rim.sides[0] = self.side(step.sides[0], Sense::Forward)?;
                Some(rim)
            })
            .collect::<Option<Vec<Rim>>>()?;
        let convex = rims[0].convex;
        if rims.iter().any(|rim| rim.convex != convex) {
            return None;
        }
        let reach = if convex { -radius } else { radius };
        let resting = (0..joints)
            .map(|k| {
                let vertex = course.vertex(self.body, k)?;
                let step = &steps[k.min(n - 1)];
                let point = self.body.point(vertex).ok()?;
                match &places[k] {
                    Place::Cuts(cuts) => {
                        // Either step's faces serve; on one the ball may only
                        // graze the place.
                        let before = if course.closed {
                            (k + n - 1) % n
                        } else {
                            k.max(1) - 1
                        };
                        [&steps[before], step]
                            .into_iter()
                            .find_map(|step| self.resting(step, cuts, reach, t))
                            .map(Stop::Ball)
                    }
                    Place::Tip => {
                        let out = self.outward(step.sides[0], point)?;
                        Some(Stop::Tip(Resting {
                            center: point + out * reach,
                            contacts: [point; 2],
                        }))
                    }
                    &Place::End(face, edges) => {
                        let (_, along) = self.end_of(&step.use_, k > 0)?;
                        let way = if k > 0 { along } else { -along };
                        let wall = Wall::across(self.body, face, edges, point, way * radius)?;
                        Some(Stop::End(End {
                            vertex,
                            wall: Some(wall),
                            meets: None,
                        }))
                    }
                }
            })
            .collect::<Option<Vec<Stop>>>()?;
        let mut laid = Vec::with_capacity(n);
        let mut met: Vec<Option<Joint>> = (0..joints).map(|_| None).collect();
        for (k, rim) in rims.into_iter().enumerate() {
            let ends = [k, (k + 1) % joints];
            let (strip, cut) = self.roll(
                rim,
                ends.map(|joint| &resting[joint]),
                steps[k],
                (steps, None),
                radius,
                t,
            )?;
            laid.push(strip);
            for (joint, cut) in ends.into_iter().zip(cut) {
                if cut.is_some() {
                    met[joint] = cut;
                }
            }
        }
        self.gathered(&course, &resting, (laid, met), convex, radius, t, |ball| {
            arc_of(ball, radius)
        })
    }

    /// The chain with its strips `laid`, and the joints `met` where a face
    /// cuts it off; `section` is what two strips meet in.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn gathered(
        &self,
        course: &Course,
        stops: &[Stop],
        (laid, mut met): (Vec<Laid>, Vec<Option<Joint>>),
        convex: bool,
        size: f64,
        t: &Tolerances,
        section: impl Fn(&Resting) -> Option<Joint>,
    ) -> Option<Work> {
        let (steps, places) = (&course.steps, &course.places);
        let mut cut = Vec::new();
        for (k, (place, stop)) in places.iter().zip(stops).enumerate() {
            let vertex = course.vertex(self.body, k)?;
            match (place, stop) {
                (Place::Cuts(cuts), Stop::Ball(ball)) => {
                    met[k] = Some(section(ball)?);
                    cut.extend(cuts.iter().map(|&(edge, side, end)| (edge, end, k, side)));
                }
                (Place::End(_, edges), _) => {
                    cut.extend((0..2).map(|side| (edges[side], vertex, k, side)));
                }
                (_, Stop::Tip(ball)) => {
                    let point = ocad_geom::Line3::try_new(ball.center, Vector3::x()).ok()?;
                    met[k] = Some(Joint {
                        contacts: ball.contacts,
                        section: (Curve3::Line(point), (0.0, 0.0)),
                        tip: Some(vertex),
                    });
                }
                _ => return None,
            }
        }
        let met = met.into_iter().collect::<Option<Vec<Joint>>>()?;
        let pieces = steps
            .iter()
            .map(|step| {
                Some(Piece {
                    edge: step.use_.edge,
                    floor: step.sides[0],
                    wall: step.sides[1],
                    path: Path::Rolled,
                    lean: 0.0,
                    ends: [tail(self.body, &step.use_)?, head(self.body, &step.use_)?],
                    radii: [size; 2],
                })
            })
            .collect::<Option<Vec<_>>>()?;
        Some(Work {
            chain: Chain {
                floor: steps[0].sides[0],
                up: Vector3::zeros(),
                convex,
                pieces,
                closed: course.closed,
                still: t.linear,
            },
            laid,
            joints: met,
            cut,
            rides: Rides::default(),
            covered: None,
        })
    }

    /// The chain through `edge`, both ways to its ends or once round,
    /// with the edge's faces in either order.
    pub(super) fn course(&self, edge: EdgeId, swapped: bool) -> Option<Course> {
        let [a, b] = match self.faces.get(&edge)?[..] {
            [a, b] if swapped => [b, a],
            [a, b] => [a, b],
            _ => return None,
        };
        let mut uses = self.body.topo().face_loops(a)?.iter().flat_map(|l| &l.uses);
        let first = Step {
            use_: *uses.find(|use_| use_.edge == edge)?,
            sides: [a, b],
        };
        let (mut steps, mut places) = (vec![first], Vec::new());
        let last = loop {
            let (next, place) = self.ahead(steps.last()?)?;
            let Some(next) = next else {
                break place;
            };
            if next.use_.edge == edge {
                places.insert(0, place);
                return (next.sides == first.sides).then_some(Course {
                    steps,
                    places,
                    closed: true,
                    covers: None,
                });
            }
            if steps.iter().any(|step| step.use_.edge == next.use_.edge) {
                return None;
            }
            steps.push(next);
            places.push(place);
        };
        places.push(last);
        let turned = |step: &Step| Step {
            use_: EdgeUse {
                sense: step.use_.sense.flipped(),
                ..step.use_
            },
            ..*step
        };
        loop {
            let (before, place) = self.ahead(&turned(&steps[0]))?;
            places.insert(0, place);
            let Some(before) = before else {
                return Some(Course {
                    steps,
                    places,
                    closed: false,
                    covers: None,
                });
            };
            if steps.iter().any(|step| step.use_.edge == before.use_.edge) {
                return None;
            }
            steps.insert(0, turned(&before));
        }
    }

    /// The end of an open chain: a point its faces touch in, or a face that
    /// both of them meet.
    pub(super) fn end(&self, step: &Step, vertex: VertexId, others: &[EdgeId]) -> Option<Place> {
        let point = self.body.point(vertex).ok()?;
        let [a, b] = step.sides.map(|face| self.outward(face, point));
        if a?.angle(&b?) < SMOOTH {
            return Some(Place::Tip);
        }
        let &[a, b] = others else {
            return None;
        };
        let [a, b] = if self.fellow(a, step.sides[0]).is_some() {
            [a, b]
        } else {
            [b, a]
        };
        let across = self.fellow(a, step.sides[0])?;
        (self.fellow(b, step.sides[1]) == Some(across)).then_some(Place::End(across, [a, b]))
    }

    /// [`Self::end_of`], the way square to the normals of the edge's faces: an
    /// edge fitted to where they cross runs there less surely.
    fn way_of(&self, use_: &EdgeUse, last: bool) -> Option<(Point3<f64>, Vector3<f64>)> {
        let (point, along) = self.end_of(use_, last)?;
        let way = || {
            let &[a, b] = &self.faces.get(&use_.edge)?[..] else {
                return None;
            };
            let across = self.outward(a, point)?.cross(&self.outward(b, point)?);
            let way = across.try_normalize(1.0e-3)?;
            let way = way * way.dot(&along).signum();
            (way.angle(&along) < 1.0e-3).then_some(way)
        };
        Some((point, way().unwrap_or(along)))
    }

    /// The step after one, or none where the chain ends, and what is between.
    fn ahead(&self, step: &Step) -> Option<(Option<Step>, Place)> {
        let vertex = head(self.body, &step.use_)?;
        let (point, along) = self.way_of(&step.use_, true)?;
        let mut next: Option<Step> = None;
        let mut others = Vec::new();
        for &edge in self.around.get(&vertex)? {
            if edge == step.use_.edge {
                continue;
            }
            let forward = self.body.topo().edge_start(edge) == Some(vertex);
            let use_ = EdgeUse {
                edge,
                sense: Sense::from_bool(forward),
            };
            let runs_on = self
                .way_of(&use_, false)
                .is_some_and(|(_, way)| way.angle(&along) < SMOOTH);
            if !runs_on {
                others.push(edge);
            } else if next.replace(Step { use_, ..*step }).is_some() {
                return None;
            }
        }
        let Some(mut next) = next else {
            return Some((None, self.end(step, vertex, &others)?));
        };
        let theirs = self.faces.get(&next.use_.edge).filter(|f| f.len() == 2)?;
        let mut cuts = Vec::with_capacity(others.len());
        for side in 0..2 {
            let face = step.sides[side];
            if theirs.contains(&face) {
                continue;
            }
            let crossed = others.iter().find_map(|edge| {
                let beyond = self.fellow(*edge, face)?;
                theirs.contains(&beyond).then_some((*edge, beyond))
            });
            let (edge, beyond) = crossed?;
            let turn = self
                .outward(face, point)?
                .angle(&self.outward(beyond, point)?);
            if turn > SMOOTH {
                return None;
            }
            next.sides[side] = beyond;
            cuts.push((edge, side, vertex));
        }
        for edge in others {
            if cuts.iter().any(|cut| cut.0 == edge) {
                continue;
            }
            // Otherwise only a seam ends on the chain.
            let &[face] = &self.faces.get(&edge)?[..] else {
                return None;
            };
            let side = step.sides.iter().position(|&f| f == face)?;
            if cuts.iter().any(|cut| cut.1 == side) {
                return None;
            }
            cuts.push((edge, side, vertex));
        }
        (next.sides[0] != next.sides[1]).then_some((Some(next), Place::Cuts(cuts)))
    }

    pub(super) fn side(&self, face: FaceId, sense: Sense) -> Option<Side> {
        let geometry = self.body.face(face).ok()?;
        let raw = Vector3::x();
        Some(Side {
            face,
            surface: geometry.surface.clone(),
            outward: self.body.face_outward_normal(face, raw).dot(&raw).signum()
                * ocad_topoalgo::frame_sign(&geometry.surface),
            sense,
        })
    }

    /// One step as a rim of its own that a strip runs along.
    pub(super) fn stretch(&self, step: &Step, touch: [bool; 2], t: &Tolerances) -> Option<Rim> {
        let edge = self.body.edge(step.use_.edge).ok()?;
        let sides = [
            self.side(step.sides[0], Sense::Forward)?,
            self.side(step.sides[1], Sense::Reversed)?,
        ];
        let ends = [
            (tail(self.body, &step.use_)?, touch[0]),
            (head(self.body, &step.use_)?, touch[1]),
        ];
        let forward = step.use_.sense.is_forward();
        let curve = (edge.curve.clone(), edge.range);
        Rim::stretch((step.use_.edge, forward), curve, sides, ends, t)
    }

    /// The ball where the chain passes a vertex, touching what it cuts short
    /// there.
    fn resting(&self, step: &Step, cuts: &[Cut], reach: f64, t: &Tolerances) -> Option<Resting> {
        let mut found: Option<Resting> = None;
        for &(edge, side, end) in cuts {
            let ball = self.touching(edge, end, side, step, reach)?;
            let Some(known) = &mut found else {
                found = Some(ball);
                continue;
            };
            // One ball has to touch both lines.
            if (known.center - ball.center).norm() > slack(t) {
                return None;
            }
            known.contacts[side] = ball.contacts[side];
        }
        found
    }

    /// The ball that touches one side in a point of it, and how far it is from
    /// touching the other.
    pub(super) fn ball_on(
        &self,
        point: Point3<f64>,
        sides: &[Side; 2],
        side: usize,
        reach: f64,
    ) -> Option<(f64, Resting)> {
        let (own, other) = (&sides[side], &sides[1 - side]);
        let uv = ocad_topoalgo::surface_to_uv(&own.surface, point).ok()?;
        let center = point + own.normal(uv)? * reach;
        let uv = ocad_topoalgo::surface_to_uv(&other.surface, center).ok()?;
        let (foot, _, _) = other.partials(uv)?;
        let gap = (center - foot).dot(&other.normal(uv)?) - reach;
        let mut contacts = [point; 2];
        contacts[1 - side] = foot;
        Some((gap, Resting { center, contacts }))
    }

    /// The ball that touches `edge`, on one side of the chain, and the face on
    /// the other side.
    pub(super) fn touching(
        &self,
        edge: EdgeId,
        vertex: VertexId,
        side: usize,
        step: &Step,
        reach: f64,
    ) -> Option<Resting> {
        const PARTS: u32 = 64;
        let own = self.side(step.sides[side], Sense::Forward)?;
        let other = self.side(step.sides[1 - side], Sense::Forward)?;
        let geometry = self.body.edge(edge).ok()?;
        let (from, to) = if self.body.topo().edge_start(edge) == Some(vertex) {
            geometry.range
        } else {
            (geometry.range.1, geometry.range.0)
        };
        let sides = if side == 0 {
            [own, other]
        } else {
            [other, own]
        };
        let at = |x: f64| {
            let point = geometry.curve.point(from + (to - from) * x).ok()?;
            self.ball_on(point, &sides, side, reach)
        };
        let (mut low, mut below) = (0.0, at(0.0)?.0);
        if below.abs() <= 1.0e-12 * (1.0 + reach.abs()) {
            return Some(at(0.0)?.1);
        }
        let (mut nearest, sign) = ((0.0, below.abs()), below.signum());
        let passed = (1..=PARTS).find_map(|k| {
            let x = f64::from(k) / f64::from(PARTS);
            let gap = at(x)?.0;
            if gap * below <= 0.0 {
                return Some(x);
            }
            if gap.abs() < nearest.1 {
                nearest = (x, gap.abs());
            }
            (low, below) = (x, gap);
            None
        });
        // A ball that all but fills the other face fits on a short stretch.
        let mut high = match passed {
            Some(x) => x,
            None => {
                let part = 1.0 / f64::from(PARTS);
                low = (nearest.0 - part).max(0.0);
                let (mut from, mut to) = (low, (nearest.0 + part).min(1.0));
                for _ in 0..80 {
                    let third = (to - from) / 3.0;
                    if at(from + third)?.0 * sign < at(to - third)?.0 * sign {
                        to -= third;
                    } else {
                        from += third;
                    }
                }
                let x = 0.5 * (from + to);
                if at(x)?.0 * sign > 0.0 {
                    return None;
                }
                x
            }
        };
        for _ in 0..80 {
            let middle = 0.5 * (low + high);
            if at(middle)?.0 * below > 0.0 {
                low = middle;
            } else {
                high = middle;
            }
        }
        Some(at(0.5 * (low + high))?.1)
    }

    /// The part of a ball that touches a step's faces all along without going
    /// anywhere, or turns on one spot of the first.
    fn turning(
        &self,
        [from, to]: [Resting; 2],
        convex: bool,
        radius: f64,
        still: f64,
    ) -> Option<Laid> {
        let center = nalgebra::center(&from.center, &to.center);
        let way = |p: Point3<f64>| (p - center).normalize();
        let rail = |side: usize| {
            let (a, b) = (way(from.contacts[side]), way(to.contacts[side]));
            let across = (b - a * b.dot(&a)).try_normalize(1.0e-6)?;
            let circle = Circle3::try_new(center, a, across, radius).ok()?;
            Some((Curve3::Circle(circle), (0.0, a.angle(&b))))
        };
        // Seam and poles keep clear of the patch.
        let all = from.contacts.into_iter().chain(to.contacts).map(way);
        let x = -all.sum::<Vector3<f64>>().try_normalize(1.0e-6)?;
        let z = way(from.contacts[0])
            .cross(&way(from.contacts[1]))
            .cross(&x)
            .try_normalize(1.0e-6)?;
        let ball = ocad_geom::Sphere::try_new(center, x, z.cross(&x), z, radius).ok()?;
        Some(Laid {
            surface: Surface::Sphere(ball),
            sense: convex,
            floor: if (to.contacts[0] - from.contacts[0]).norm() > still {
                Some(rail(0)?)
            } else {
                None
            },
            wall: rail(1)?,
        })
    }

    /// The way of the centre of a ball `reach` off a step's faces, from one
    /// stop to another, over `[0, 1]`; past an end face, until all of the
    /// section is.
    fn centres(&self, rim: &Rim, ends: [&Stop; 2], reach: f64) -> Option<Curve3> {
        // It starts from a ball between faces that cross.
        if let Stop::Ball(ball) = ends[0] {
            return through(&self.traced(rim, ball.center, ends[1], reach, true)?);
        }
        let between = || {
            let (point, along) = rim.at(0.5)?;
            ball_beside(&rim.sides, point, along, reach)
        };
        let (from, ahead) = match ends[1] {
            Stop::Ball(ball) => (ball.center, None),
            _ => {
                let from = between()?;
                (from, Some(self.traced(rim, from, ends[1], reach, true)?))
            }
        };
        let mut way = self.traced(rim, from, ends[0], reach, false)?;
        way.reverse();
        way.extend(ahead.into_iter().flatten().skip(1));
        through(&way)
    }

    fn traced(
        &self,
        rim: &Rim,
        from: Point3<f64>,
        end: &Stop,
        reach: f64,
        ahead: bool,
    ) -> Option<Vec<Point3<f64>>> {
        const LIMIT: usize = 4096;
        let off = |q: Point3<f64>, side: usize| {
            let side = &rim.sides[side];
            let uv = ocad_topoalgo::surface_to_uv(&side.surface, q).ok()?;
            let (foot, _, _) = side.partials(uv)?;
            let normal = side.normal(uv)?;
            Some(((q - foot).dot(&normal) - reach, normal))
        };
        let (_, along) = rim.at(if ahead { 0.0 } else { 1.0 })?;
        let mut way = if ahead { along } else { -along };
        let mut step = rim.length() / 64.0;
        let to = end.ball().map(|ball| ball.center);
        step = step.min(to.map_or(0.25 * reach.abs(), |to| (to - from).norm() / 16.0));
        let (mut q, mut passed) = (from, vec![from]);
        loop {
            let (a, b) = (off(q, 0)?.1, off(q, 1)?.1);
            let there = match end {
                Stop::End(end) => {
                    let wall = end.wall.as_ref()?;
                    let middle = (a + b).try_normalize(1.0e-9)?;
                    [a, b, middle].into_iter().all(|out| {
                        let past = wall.beyond(q - out * reach);
                        past.is_some_and(|past| past > 0.05 * reach.abs())
                    })
                }
                _ => (to? - q).norm() <= 1.5 * step,
            };
            if there {
                break;
            }
            if passed.len() > LIMIT {
                return None;
            }
            if let Some(new) = a.cross(&b).try_normalize(1.0e-9) {
                way = new * new.dot(&way).signum();
            }
            let ahead = q + way * step;
            q = ahead;
            for _ in 0..12 {
                let ((f, a), (g, b)) = (off(q, 0)?, off(q, 1)?);
                let rows =
                    nalgebra::Matrix3::from_rows(&[a.transpose(), b.transpose(), way.transpose()]);
                let rest = Vector3::new(-f, -g, way.dot(&(ahead - q)));
                let moved = rows.lu().solve(&rest)?;
                q += moved;
                if moved.norm() < 1.0e-14 * (1.0 + q.coords.norm()) {
                    break;
                }
            }
            if (q - ahead).norm() > step {
                return None;
            }
            passed.push(q);
        }
        passed.extend(to);
        Some(passed)
    }

    /// The strip along one step, from one stop to the next, and what an end
    /// face cuts it off in.
    pub(super) fn roll(
        &self,
        rim: Rim,
        ends: [&Stop; 2],
        step: Step,
        (steps, slid): (&[Step], Option<EdgeId>),
        radius: f64,
        t: &Tolerances,
    ) -> Option<(Laid, [Option<Joint>; 2])> {
        if let [Some(from), Some(to)] = ends.map(Stop::ball)
            && (to.center - from.center).norm() <= slack(t)
        {
            let laid = self.turning([*from, *to], rim.convex, radius, slack(t))?;
            return Some((laid, [None, None]));
        }
        let reach = if rim.convex { -radius } else { radius };
        let centres = self.centres(&rim, ends, reach)?;
        let rim = rim.led_by(centres)?;
        let mut strip = strip(&rim, Size::Ball(radius), t).ok()??;
        strip.on_tangents();
        self.settled(strip, &rim, ends, step, (steps, slid), t)
    }

    /// The strip of one step between its stops, and what an end face cuts it
    /// off in. `None` where it leaves the step's faces or runs into an edge
    /// other than the one its ball has `slid` over.
    pub(super) fn settled(
        &self,
        strip: Strip,
        rim: &Rim,
        ends: [&Stop; 2],
        step: Step,
        (steps, slid): (&[Step], Option<EdgeId>),
        t: &Tolerances,
    ) -> Option<(Laid, [Option<Joint>; 2])> {
        // Of the ends, to the strip's own first and last contacts.
        let near = 10.0 * slack(t);
        let last = strip.stations.len() - 1;
        let mut cuts = [None, None];
        let mut rails = [[0.0, 1.0]; 2];
        for (which, stop) in ends.into_iter().enumerate() {
            let Some(ball) = stop.ball() else {
                let Stop::End(end) = stop else {
                    return None;
                };
                let made = cut_at(&strip, end, which == 1, t).ok()??;
                let on = |side: usize| strip.rails[side].point(made.rails[side]).ok();
                rails[0][which] = made.rails[0];
                rails[1][which] = made.rails[1];
                cuts[which] = Some(Joint {
                    contacts: [on(0)?, on(1)?],
                    section: (made.curve?, (0.0, 1.0)),
                    tip: None,
                });
                continue;
            };
            let found = &strip.stations[which * last].contacts;
            if (0..2).any(|side| (found[side] - ball.contacts[side]).norm() > near) {
                return None;
            }
        }
        for station in &strip.stations[1..last] {
            for (side, &[from, to]) in rails.iter().enumerate() {
                if !(from..=to).contains(&station.x) {
                    continue;
                }
                let (u, v) = rim.sides[side].home(station.uv[side]);
                let place = ocad_topoalgo::point_in_domain(self.body, step.sides[side], u, v, t);
                if place.ok()? == ocad_topoalgo::DomainSide::Outside {
                    return None;
                }
            }
        }
        for edge in (0..self.body.topo().len_edges() as u32).map(EdgeId) {
            // What ends on the chain is cut short by it.
            let ends = [
                self.body.topo().edge_start(edge)?,
                self.body.topo().edge_end(edge)?,
            ];
            let on_chain = steps.iter().any(|step| {
                [tail(self.body, &step.use_), head(self.body, &step.use_)]
                    .iter()
                    .flatten()
                    .any(|vertex| ends.contains(vertex))
            });
            if !on_chain
                && slid != Some(edge)
                && setbacks::edge_points(self.body, edge)
                    .ok()?
                    .iter()
                    .any(|&q| strip.swallows_within(q))
            {
                return None;
            }
        }
        let (_, out) = strip.outward(rim.convex)?;
        let (_, du, dv) = strip
            .surface
            .point_and_derivatives(strip.stations[strip.stations.len() / 2].x, 0.5)
            .ok()?;
        let [floor, wall] = strip.rails;
        let laid = Laid {
            surface: strip.surface,
            sense: du.cross(&dv).dot(&out) > 0.0,
            floor: Some((floor, rails[0].into())),
            wall: (wall, rails[1].into()),
        };
        rails.iter().all(|[a, b]| a < b).then_some((laid, cuts))
    }
}

/// Earlier rounds a chain runs on over whose radius its ball does not fit in.
pub(in crate::blend) struct Narrower {
    pub(in crate::blend) faces: BTreeSet<FaceId>,
    pub(in crate::blend) radius: f64,
    /// A point on each edge the ball does fit along.
    pub(in crate::blend) wide: Vec<Point3<f64>>,
    pub(in crate::blend) convex: bool,
}

/// The narrower rounds, all of one radius, between the steps of the chains
/// through `edges`. `None` where there are none.
pub(in crate::blend) fn narrower(
    body: &Body,
    edges: &[EdgeId],
    radius: f64,
    t: &Tolerances,
) -> Option<Narrower> {
    let reader = Reader::new(body)?;
    let mut found: Option<(f64, bool)> = None;
    let (mut faces, mut wide, mut seen) = (BTreeSet::new(), Vec::new(), BTreeSet::new());
    for &edge in edges {
        if seen.contains(&edge) {
            continue;
        }
        let course = reader.course(edge, false)?;
        for (k, step) in course.steps.iter().enumerate() {
            seen.insert(step.use_.edge);
            let geometry = body.edge(step.use_.edge).ok()?;
            let middle = 0.5 * (geometry.range.0 + geometry.range.1);
            let point = geometry.curve.point(middle).ok()?;
            // A chain that dies out on a point ends on its last round.
            let dies = |place: Option<&Place>| matches!(place, Some(Place::Tip));
            let inner = course.closed
                || ((k > 0 || dies(course.places.first()))
                    && (k + 1 < course.steps.len() || dies(course.places.last())));
            let along = geometry.curve.derivative(middle).ok()?;
            let along = if step.use_.sense.is_forward() {
                along
            } else {
                -along
            };
            let [a, b] = step.sides.map(|face| reader.outward(face, point));
            let outs = [a?, b?];
            let convex = outs[0].cross(&along).dot(&outs[1]) < 0.0;
            let inward = if convex { -1.0 } else { 1.0 };
            let tight = (0..2).filter(|_| inner).filter_map(|side| {
                let face = step.sides[side];
                let own = round_at(body, face, point, outs[side] * inward, t)?;
                (own + slack(t) < radius).then_some((face, own))
            });
            let tight: Vec<(FaceId, f64)> = tight.collect();
            if tight.is_empty() {
                wide.push(point);
                continue;
            }
            let same = |&(known, way): &(f64, bool), own: f64| {
                way == convex && (known - own).abs() <= slack(t)
            };
            for (face, own) in tight {
                if !same(found.get_or_insert((own, convex)), own) {
                    return None;
                }
                faces.insert(face);
            }
        }
    }
    let (radius, convex) = found?;
    Some(Narrower {
        faces,
        radius,
        wide,
        convex,
    })
}

/// The radius of the round a face is, where the ball that made it lies
/// `inward` of `point`.
fn round_at(
    body: &Body,
    face: FaceId,
    point: Point3<f64>,
    inward: Vector3<f64>,
    t: &Tolerances,
) -> Option<f64> {
    let (radius, off) = match &body.face(face).ok()?.surface {
        Surface::Cylinder(wall) => {
            let arm = point + inward * wall.radius() - wall.origin();
            (wall.radius(), arm.cross(&wall.axis()).norm())
        }
        Surface::Torus(ring) => {
            let arm = point + inward * ring.minor_radius() - ring.center();
            let high = arm.dot(&ring.z_dir());
            let level = (arm - ring.z_dir() * high).norm();
            (ring.minor_radius(), high.hypot(level - ring.major_radius()))
        }
        _ => return None,
    };
    (off <= slack(t)).then_some(radius)
}

/// A smooth curve through the points, over `[0, 1]`.
fn through(points: &[Point3<f64>]) -> Option<Curve3> {
    const MOST: usize = 48;
    let last = points.len() - 1;
    let every = last.div_ceil(MOST);
    let mut kept: Vec<Point3<f64>> = points[..last].iter().step_by(every).copied().collect();
    // No short stretch at the end.
    if !last.is_multiple_of(every) && 2 * (last % every) < every && kept.len() > 1 {
        kept.pop();
    }
    kept.push(points[last]);
    let mut places = vec![0.0];
    for pair in kept.windows(2) {
        places.push(places[places.len() - 1] + (pair[1] - pair[0]).norm());
    }
    let whole = places[places.len() - 1];
    places.iter_mut().for_each(|place| *place /= whole);
    let kept: Vec<_> = kept.iter().map(|p| p.to_homogeneous()).collect();
    ocad_geom::interpolate::interpolate_curve_of_degree(&kept, &places, 5)
        .ok()
        .map(Curve3::Spline)
}

/// The ball's arc from its first contact to its second.
pub(super) fn arc_of(ball: &Resting, radius: f64) -> Option<Joint> {
    let [a, b] = ball
        .contacts
        .map(|contact| (contact - ball.center).normalize());
    let across = (b - a * b.dot(&a)).try_normalize(1.0e-9)?;
    let circle = Circle3::try_new(ball.center, a, across, radius).ok()?;
    Some(Joint {
        contacts: ball.contacts,
        section: (Curve3::Circle(circle), (0.0, a.angle(&b))),
        tip: None,
    })
}
