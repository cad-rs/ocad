//! Rounds of edges round one face that meet where the walls turn away.
//!
//! Between two of the edges stands an upright edge that turns the other way
//! than they do. There the ball leaves the first wall where its contact comes
//! to that edge, rolls round the edge touching it and the common face, the
//! floor, and goes on along the second wall. How high it touches the upright
//! changes on the way, and mostly falls first and rises again: the strip is
//! parted at the lowest place, and the upright is an edge of both parts from
//! there up to where a wall begins. Over a flat floor square to the upright it
//! touches one point all the way, and the strip comes down to that point: a
//! part of a horn torus.
//!
//! Edges may ask for balls of their own. The ball then changes its size on
//! its way round the upright, evenly at both ends of it.

use super::super::classify::{End, Wall};
use super::super::sections::{Arc, arcs_strip};
use super::rolled::{Place, Resting, Step, Stop, arc_of};
use super::*;

/// A bit of an upright edge, from the wall contact of one joint to that of
/// another.
pub(super) struct Segment {
    pub joints: [usize; 2],
    pub bit: Bit,
}

/// What rounds that ride upright edges add to a chain's.
#[derive(Default)]
pub(super) struct Rides {
    pub segments: Vec<Segment>,
    /// The segments along the upright that a piece round it is bounded by:
    /// none where it comes down to one point.
    pub rails: BTreeMap<usize, Vec<(usize, Sense)>>,
    /// The segments between a wall's rail and what is left of the upright, by
    /// the piece, and whether at its end.
    pub beside: BTreeMap<(usize, bool), usize>,
    /// Joints that touch the upright in one point with an earlier one.
    pub twins: BTreeMap<usize, usize>,
}

/// The ball on its way round an upright edge.
struct Corner<'a> {
    reader: &'a Reader<'a>,
    floor: FaceId,
    /// Where the upright meets the floor, and the way up it.
    foot: Point3<f64>,
    up: Vector3<f64>,
    /// From the upright to the ball's centre at the start, and how far round
    /// it turns.
    start: Vector3<f64>,
    turn: f64,
    radii: [f64; 2],
    convex: bool,
    /// How high the ball touches the upright at either end.
    ends: [f64; 2],
}

/// The ball a part of the way round.
struct Ridden {
    high: f64,
    center: Point3<f64>,
    contacts: [Point3<f64>; 2],
}

impl Corner<'_> {
    /// The ball's radius, and how fast it changes: level at both ends, and
    /// mostly near the wider one, where the slope of the floor would otherwise
    /// lift the ball first.
    fn radius(&self, x: f64) -> (f64, f64) {
        let [from, to] = self.radii;
        let early = |x: f64| x * x * (6.0 - x * (8.0 - 3.0 * x));
        let rate = |x: f64| 12.0 * x * (1.0 - x) * (1.0 - x);
        let (grown, rate) = if to < from {
            (early(x), rate(x))
        } else {
            (1.0 - early(1.0 - x), rate(1.0 - x))
        };
        (from + (to - from) * grown, (to - from) * rate)
    }

    fn at(&self, x: f64) -> Option<Ridden> {
        let (radius, _) = self.radius(x);
        let reach = if self.convex { -radius } else { radius };
        let away = turned(self.start, self.up, self.turn * x) * radius;
        let side = self.reader.side(self.floor, Sense::Forward)?;
        let mut high = self.ends[0] + (self.ends[1] - self.ends[0]) * x;
        for _ in 0..40 {
            let center = self.foot + self.up * high + away;
            let uv = ocad_topoalgo::surface_to_uv(&side.surface, center).ok()?;
            let (foot, _, _) = side.partials(uv)?;
            let normal = side.normal(uv)?;
            let step = ((center - foot).dot(&normal) - reach) / normal.dot(&self.up);
            if !step.is_finite() {
                return None;
            }
            if step.abs() <= 1.0e-14 * (1.0 + center.coords.norm()) {
                return Some(Ridden {
                    high,
                    center,
                    contacts: [foot, self.foot + self.up * high],
                });
            }
            high -= step;
        }
        None
    }

    /// Where the ball touches the next one on its way.
    fn arc(&self, x: f64) -> Option<Arc> {
        const STEP: f64 = 1.0e-3;
        let Ridden {
            center, contacts, ..
        } = self.at(x)?;
        let (radius, rate) = self.radius(x);
        if rate == 0.0 {
            return Some(Arc { center, contacts });
        }
        let apart = |step: f64| Some(self.at(x + step)?.center - self.at(x - step)?.center);
        let speed = (apart(STEP)? * 8.0 - apart(2.0 * STEP)?) / (12.0 * STEP);
        // In a circle square to its way.
        Some(Arc {
            center: center - speed * (radius * rate / speed.norm_squared()),
            contacts,
        })
    }

    /// Where it touches the upright lowest, if that is not at an end of its
    /// way and it does not stay at one height. The outer `None` where it
    /// touches one place more than twice.
    fn lowest(&self, slack: f64) -> Option<Option<(f64, f64)>> {
        const PARTS: u32 = 64;
        /// What rounding leaves of a height that does not change.
        const STILL: f64 = 1.0e-10;
        let place = |k: u32| f64::from(k) / f64::from(PARTS);
        let high = |x: f64| self.at(x).map(|ball| ball.high);
        let highs = (0..=PARTS)
            .map(|k| high(place(k)))
            .collect::<Option<Vec<f64>>>()?;
        if highs.iter().all(|high| (high - highs[0]).abs() <= STILL) {
            return Some(None);
        }
        let least = (0..highs.len()).min_by(|&a, &b| highs[a].total_cmp(&highs[b]))?;
        let falls = highs[..=least].windows(2).all(|pair| pair[0] > pair[1]);
        let rises = highs[least..].windows(2).all(|pair| pair[0] < pair[1]);
        let most = self.ends[0].max(self.ends[1]);
        if !falls || !rises || highs[least] <= slack || most - highs[least] <= slack {
            return None;
        }
        let part = 1.0 / f64::from(PARTS);
        let middle = place(least as u32);
        let (mut from, mut to) = ((middle - part).max(0.0), (middle + part).min(1.0));
        for _ in 0..60 {
            let third = (to - from) / 3.0;
            if high(from + third)? < high(to - third)? {
                to -= third;
            } else {
                from += third;
            }
        }
        let x = 0.5 * (from + to);
        let low = high(x)?;
        let clear = self.ends[0].min(self.ends[1]) - low > slack;
        Some(clear.then_some((x, low)))
    }

    fn strip(&self, [from, to]: [f64; 2], t: &Tolerances) -> Option<Laid> {
        let arc = |x: f64| self.arc(from + (to - from) * x);
        let strip = arcs_strip(self.radii[0], arc, t)?;
        let (p, du, dv) = strip.surface.point_and_derivatives(0.5, 0.5).ok()?;
        let out = (p - arc(0.5)?.center).dot(&du.cross(&dv)) > 0.0;
        let [floor, wall] = strip.rails;
        Some(Laid {
            surface: strip.surface,
            sense: out == self.convex,
            floor: Some((floor, (0.0, 1.0))),
            wall: (wall, (0.0, 1.0)),
        })
    }
}

/// Edges one after another in a loop of a face, each with its ball.
struct Row {
    floor: FaceId,
    edges: Vec<(EdgeUse, f64)>,
    closed: bool,
}

/// Every edge in rows round faces, where at least two meet at an upright.
pub(super) fn ridden_all(
    reader: &Reader,
    radii: &BTreeMap<EdgeId, f64>,
    t: &Tolerances,
) -> Option<Vec<Work>> {
    let mut left: BTreeSet<EdgeId> = radii.keys().copied().collect();
    let mut works: Vec<Work> = Vec::new();
    let mut corners = BTreeSet::new();
    while let Some(&edge) = left.first() {
        let floors = reader.faces.get(&edge)?.iter();
        let rows = floors.filter_map(|&floor| reader.row(floor, edge, radii));
        let row = rows.max_by_key(|row| row.edges.len())?;
        for (use_, _) in &row.edges {
            if !left.remove(&use_.edge) {
                return None;
            }
        }
        let work = reader.ridden(&row, t)?;
        let ends: BTreeSet<VertexId> = work.chain.pieces.iter().flat_map(|p| p.ends).collect();
        if ends.iter().any(|&vertex| !corners.insert(vertex)) {
            return None;
        }
        works.push(work);
    }
    Some(works)
}

impl Reader<'_> {
    fn row(&self, floor: FaceId, edge: EdgeId, radii: &BTreeMap<EdgeId, f64>) -> Option<Row> {
        let loops = self.body.topo().face_loops(floor)?;
        let uses = loops
            .iter()
            .map(|loop_| &loop_.uses)
            .find(|uses| uses.iter().any(|use_| use_.edge == edge))?;
        let n = uses.len();
        let at = uses.iter().position(|use_| use_.edge == edge)?;
        let asked = |k: usize| {
            let use_ = uses[k % n];
            Some((use_, *radii.get(&use_.edge)?))
        };
        let back = (1..n).take_while(|j| asked(at + n - j).is_some()).count();
        let first = at + n - back;
        let edges: Vec<_> = (0..n).map_while(|j| asked(first + j)).collect();
        (edges.len() > 1).then_some(Row {
            floor,
            closed: edges.len() == n,
            edges,
        })
    }

    fn ridden(&self, row: &Row, t: &Tolerances) -> Option<Work> {
        let n = row.edges.len();
        let steps = row
            .edges
            .iter()
            .map(|(use_, _)| {
                let wall = self.fellow(use_.edge, row.floor)?;
                Some(Step {
                    use_: *use_,
                    sides: [row.floor, wall],
                })
            })
            .collect::<Option<Vec<Step>>>()?;
        let rims = steps
            .iter()
            .map(|step| self.stretch(step, [false; 2], t))
            .collect::<Option<Vec<_>>>()?;
        let convex = rims[0].convex;
        if rims.iter().any(|rim| rim.convex != convex) {
            return None;
        }
        let corners = (0..n - usize::from(!row.closed))
            .map(|k| {
                let next = (k + 1) % n;
                let radii = [row.edges[k].1, row.edges[next].1];
                self.corner([steps[k], steps[next]], radii, convex, t)
            })
            .collect::<Option<Vec<_>>>()?;
        let stop = |k: usize, last: bool| {
            let corner = match (last, k) {
                (true, _) => corners.get(k),
                (false, 0) if !row.closed => None,
                (false, _) => corners.get((k + n - 1) % n),
            };
            let Some(corner) = corner else {
                return self
                    .stop(&steps[k], last, row.edges[k].1)
                    .map(|(stop, _)| stop);
            };
            let ball = corner.corner.at(f64::from(u8::from(!last)))?;
            Some(Stop::Ball(Resting {
                center: ball.center,
                contacts: ball.contacts,
            }))
        };

        let mut work = Work {
            chain: Chain {
                floor: row.floor,
                up: Vector3::zeros(),
                convex,
                pieces: Vec::new(),
                closed: row.closed,
                still: t.linear,
            },
            laid: Vec::new(),
            joints: Vec::new(),
            cut: Vec::new(),
            rides: Rides::default(),
            covered: None,
        };
        // The corners' joints, by the corner: where it starts, and ends.
        let mut places = Vec::with_capacity(corners.len());
        for (k, rim) in rims.into_iter().enumerate() {
            let (step, radius) = (steps[k], row.edges[k].1);
            let ends = [stop(k, false)?, stop(k, true)?];
            let (laid, met) =
                self.roll(rim, [&ends[0], &ends[1]], step, (&steps, None), radius, t)?;
            let joint = |which: usize, met: Option<Joint>| match &ends[which] {
                Stop::Ball(ball) => arc_of(ball, radius),
                _ => met,
            };
            let [tail_met, head_met] = met;
            work.joints.push(joint(0, tail_met)?);
            work.push(step.use_.edge, [&step, &step], self.body, laid)?;
            if let Some(Round {
                corner, upright, ..
            }) = corners.get(k)
            {
                let starts = work.joints.len();
                work.joints.push(joint(1, head_met)?);
                let next = &steps[(k + 1) % n];
                let low = corner.lowest(slack(t))?;
                let parts = match low {
                    Some((x, _)) => vec![[0.0, x], [x, 1.0]],
                    None => vec![[0.0, 1.0]],
                };
                for part in parts {
                    if part[0] > 0.0 {
                        let Arc { center, contacts } = corner.arc(part[0])?;
                        let radius = (contacts[0] - center).norm();
                        work.joints
                            .push(arc_of(&Resting { center, contacts }, radius)?);
                    }
                    work.push(*upright, [&step, next], self.body, corner.strip(part, t)?)?;
                }
                places.push((starts, low));
            } else {
                work.joints.push(joint(1, head_met)?);
            }
        }
        let count = work.joints.len();
        for (
            Round {
                corner,
                upright,
                vertex,
            },
            (starts, low),
        ) in corners.iter().zip(places)
        {
            let middle = low.map(|(_, high)| (starts + 1, high));
            let ends = (starts + 1 + usize::from(low.is_some())) % count;
            work.ride(corner, [starts, ends], middle, slack(t))?;
            let top = if corner.ends[0] >= corner.ends[1] {
                starts
            } else {
                ends
            };
            work.cut.push((*upright, *vertex, top, 1));
        }
        if !row.closed {
            for (k, last, joint) in [(0, false, 0), (n - 1, true, count - 1)] {
                let (stop, edges) = self.stop(&steps[k], last, row.edges[k].1)?;
                let Stop::End(end) = stop else {
                    return None;
                };
                work.cut
                    .extend((0..2).map(|side| (edges[side], end.vertex, joint, side)));
            }
        }
        Some(work)
    }

    /// The face across a row's end, and the edges it meets the two sides in.
    fn stop(&self, step: &Step, last: bool, radius: f64) -> Option<(Stop, [EdgeId; 2])> {
        let (point, along) = self.end_of(&step.use_, last)?;
        let vertex = if last {
            head(self.body, &step.use_)?
        } else {
            tail(self.body, &step.use_)?
        };
        let others = self.around.get(&vertex)?.iter().copied();
        let others: Vec<EdgeId> = others.filter(|&edge| edge != step.use_.edge).collect();
        let Place::End(face, edges) = self.end(step, vertex, &others)? else {
            return None;
        };
        let way = if last { along } else { -along };
        let wall = Wall::across(self.body, face, edges, point, way * radius)?;
        let end = End {
            vertex,
            wall: Some(wall),
            meets: None,
        };
        Some((Stop::End(end), edges))
    }

    /// The way round the upright between two steps.
    fn corner(
        &self,
        [step, next]: [Step; 2],
        radii: [f64; 2],
        convex: bool,
        t: &Tolerances,
    ) -> Option<Round<'_>> {
        let vertex = head(self.body, &step.use_)?;
        let upright = self.third(vertex, [step.use_.edge, next.use_.edge])?;
        if self.fellow(upright, step.sides[1]) != Some(next.sides[1]) {
            return None;
        }
        let geometry = self.body.edge(upright).ok()?;
        if !matches!(geometry.curve, Curve3::Line(_)) {
            return None;
        }
        let (foot, along) = self.end_of(&step.use_, true)?;
        let sign = if convex { -1.0 } else { 1.0 };
        // The next wall faces the way the first one ends.
        if self.outward(next.sides[1], foot)?.dot(&along) * sign <= 1.0e-3 {
            return None;
        }
        let rest =
            |step: &Step, radius: f64| self.touching(upright, vertex, 1, step, sign * radius);
        let [from, to] = [rest(&step, radii[0])?, rest(&next, radii[1])?];
        let up = (from.contacts[1] - foot).try_normalize(t.linear)?;
        let away = |ball: &Resting| (ball.center - ball.contacts[1]).normalize();
        let (start, end) = (away(&from), away(&to));
        let turn = up.cross(&start).dot(&end).atan2(start.dot(&end));
        let high = |ball: &Resting| (ball.contacts[1] - foot).dot(&up);
        let corner = Corner {
            reader: self,
            floor: step.sides[0],
            foot,
            up,
            start,
            turn,
            radii,
            convex,
            ends: [high(&from), high(&to)],
        };
        Some(Round {
            corner,
            upright,
            vertex,
        })
    }
}

/// A corner, and the upright edge it is at.
struct Round<'a> {
    corner: Corner<'a>,
    upright: EdgeId,
    vertex: VertexId,
}

impl Work {
    fn push(
        &mut self,
        edge: EdgeId,
        [from, to]: [&Step; 2],
        body: &Body,
        laid: Laid,
    ) -> Option<()> {
        // Round an upright it starts and ends where that does.
        let ends = if std::ptr::eq(from, to) {
            [tail(body, &from.use_)?, head(body, &from.use_)?]
        } else {
            [head(body, &from.use_)?; 2]
        };
        self.chain.pieces.push(Piece {
            edge,
            floor: self.chain.floor,
            wall: to.sides[1],
            path: Path::Rolled,
            lean: 0.0,
            ends,
            radii: [0.0; 2],
        });
        self.laid.push(laid);
        Some(())
    }

    /// The upright's bits beside the strips round it, which start at the joint
    /// `a`, end at `b`, and may be parted at a lowest one.
    fn ride(
        &mut self,
        corner: &Corner,
        [a, b]: [usize; 2],
        middle: Option<(usize, f64)>,
        slack: f64,
    ) -> Option<()> {
        let mut segment = |from: (usize, f64), to: (usize, f64)| {
            let way = corner.up * (to.1 - from.1).signum();
            let start = corner.foot + corner.up * from.1;
            let line = ocad_geom::Line3::try_new(start, way).ok()?;
            self.rides.segments.push(Segment {
                joints: [from.0, to.0],
                bit: (Curve3::Line(line), (0.0, (to.1 - from.1).abs())),
            });
            Some(self.rides.segments.len() - 1)
        };
        let (from, to) = ((a, corner.ends[0]), (b, corner.ends[1]));
        let level = (from.1 - to.1).abs() <= slack;
        let between = if level {
            None
        } else {
            Some(segment(from, to)?)
        };
        let first = between.map(|k| (k, Sense::Forward));
        // A piece has the number of the joint it starts at.
        if let Some((low, high)) = middle {
            let starts_lower = from.1 < to.1;
            let down = segment(if starts_lower { from } else { to }, (low, high))?;
            let (mut one, mut two) = (vec![(down, Sense::Forward)], vec![(down, Sense::Reversed)]);
            match first {
                Some(first) if starts_lower => two.push(first),
                Some(first) => one.insert(0, first),
                None => {}
            }
            self.rides.rails.insert(a, one);
            self.rides.rails.insert(low, two);
        } else {
            self.rides.rails.insert(a, first.into_iter().collect());
        }
        match between {
            Some(between) if from.1 < to.1 => {
                self.rides.beside.insert((a - 1, true), between);
            }
            Some(between) => {
                self.rides.beside.insert((b, false), between);
            }
            None => {
                self.rides.twins.insert(a.max(b), a.min(b));
            }
        }
        Some(())
    }
}
