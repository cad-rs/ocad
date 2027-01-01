//! A chamfer along a smooth chain that passes from face to face.
//!
//! Its section lies in the plane square to the edge, so a contact crosses the
//! line two faces touch along where that plane holds a point of the line at
//! the chamfer's distance: beside the vertex, unless the edge is square to the
//! line. There one strip ends and the next starts, which may be on the
//! neighbour's stretch of the edge.

use super::super::classify::{End, Rim, Wall};
use super::super::sections::{Size, contacts_at, run_past_ends, strip};
use super::rolled::{Course, Cut, Place, Resting, Stop};
use super::*;

/// Chamfers `edges` where they run in chains that pass between faces. `None`
/// for any other request.
pub(in crate::blend) fn try_bevelled(
    body: &Body,
    edges: &[EdgeId],
    spec: BlendSpec,
    plan: Option<&ChamferPlan>,
    t: &Tolerances,
) -> Option<Body> {
    let reader = Reader::new(body)?;
    let mut left: BTreeSet<EdgeId> = edges.iter().copied().collect();
    let mut works: Vec<Work> = Vec::new();
    while let Some(edge) = left.first().copied() {
        let course = reader.course(edge, false)?;
        let work = reader.bevelled(course, edges, (spec, plan), t)?;
        left.retain(|&named| work.chain.pieces.iter().all(|piece| piece.edge != named));
        let ends = |work: &Work| -> BTreeSet<VertexId> {
            work.chain.pieces.iter().flat_map(|p| p.ends).collect()
        };
        if works.iter().any(|by| !ends(by).is_disjoint(&ends(&work))) {
            return None;
        }
        works.push(work);
    }
    finished(body, &works, t).ok()?
}

impl Reader<'_> {
    fn bevelled(
        &self,
        course: Course,
        named: &[EdgeId],
        (spec, plan): (BlendSpec, Option<&ChamferPlan>),
        t: &Tolerances,
    ) -> Option<Work> {
        let (steps, places) = (&course.steps, &course.places);
        let (n, joints) = (steps.len(), places.len());
        if steps.iter().all(|step| step.sides == steps[0].sides) {
            return None;
        }
        let runs = steps
            .iter()
            .map(|step| self.stretch(step, [false; 2], t))
            .collect::<Option<Vec<Rim>>>()?;
        let convex = runs[0].convex;
        if runs.iter().any(|run| run.convex != convex) {
            return None;
        }
        let mut asked = (runs.iter().zip(steps))
            .filter(|(_, step)| named.contains(&step.use_.edge))
            .map(|(run, _)| match Size::of(run, spec, plan) {
                Some(Size::Setbacks(distances)) => Some(distances),
                _ => None,
            });
        let distances = asked.next()??;
        if asked.any(|other| other != Some(distances)) {
            return None;
        }
        let size = Size::Setbacks(distances);
        let chain = Chained {
            runs: &runs,
            closed: course.closed,
        };
        // Past each vertex, where the strips beside it meet.
        let passes = (0..joints)
            .map(|joint| match &places[joint] {
                // Between stretches of one pair of faces any place serves.
                Place::Cuts(cuts) if cuts.is_empty() => Some(0.0),
                Place::Cuts(cuts) => {
                    let vertex = course.vertex(self.body, joint)?;
                    self.passed(&chain, joint, vertex, cuts, distances, t)
                }
                Place::End(..) => Some(0.0),
                Place::Tip => None,
            })
            .collect::<Option<Vec<f64>>>()?;
        let mut stops: Vec<Option<Stop>> = (0..joints).map(|_| None).collect();
        let mut rims = Vec::with_capacity(n);
        for k in 0..n {
            let ends = [k, (k + 1) % joints];
            let mut alone = runs[k].clone();
            for (which, joint) in ends.into_iter().enumerate() {
                let &Place::End(face, edges) = &places[joint] else {
                    continue;
                };
                let vertex = course.vertex(self.body, joint)?;
                let point = self.body.point(vertex).ok()?;
                let (_, along) = self.end_of(&steps[k].use_, which == 1)?;
                let way = if which == 1 { along } else { -along };
                let wall = Wall::across(self.body, face, edges, point, way * size.reach())?;
                let end = End {
                    vertex,
                    wall: Some(wall),
                    meets: None,
                };
                alone.ends.as_mut()?[which] = end.clone();
                stops[joint] = Some(Stop::End(end));
            }
            run_past_ends(&mut alone, size)?;
            let own = alone.length();
            let (before, after) = (chain.beside(k, false), chain.beside(k, true));
            let all: Vec<&Rim> = before.into_iter().chain([&alone]).chain(after).collect();
            let mut rim = Rim::joined(&all, usize::from(before.is_some()))?;
            let start = before.map_or(0.0, Rim::length);
            let from = start + alone.reach.0 * own + passes[ends[0]];
            let to = start + alone.reach.1 * own + passes[ends[1]];
            if from >= to {
                return None;
            }
            rim.reach = (from / rim.length(), to / rim.length());
            if stops[ends[0]].is_none() {
                let contacts = contacts_at(&rim, size, 0.0)?;
                stops[ends[0]] = Some(Stop::Ball(Resting {
                    center: nalgebra::center(&contacts[0], &contacts[1]),
                    contacts,
                }));
            }
            rims.push(rim);
        }
        let stops = stops.into_iter().collect::<Option<Vec<Stop>>>()?;
        let mut laid = Vec::with_capacity(n);
        let mut met: Vec<Option<Joint>> = (0..joints).map(|_| None).collect();
        for (k, rim) in rims.iter().enumerate() {
            let ends = [k, (k + 1) % joints];
            let strip = strip(rim, size, t).ok()??;
            let between = ends.map(|joint| &stops[joint]);
            let (made, cut) = self.settled(strip, rim, between, steps[k], steps, t)?;
            laid.push(made);
            for (joint, cut) in ends.into_iter().zip(cut) {
                if cut.is_some() {
                    met[joint] = cut;
                }
            }
        }
        self.gathered(
            &course,
            &stops,
            (laid, met),
            convex,
            size.reach(),
            t,
            |ends| {
                let [a, b] = ends.contacts;
                let line = ocad_geom::Line3::try_new(a, (b - a).normalize()).ok()?;
                Some(Joint {
                    contacts: ends.contacts,
                    section: (Curve3::Line(line), (0.0, (b - a).norm())),
                    tip: None,
                })
            },
        )
    }

    /// How far along the chain past a joint's vertex the section stands whose
    /// contacts lie on the edges cut short there.
    fn passed(
        &self,
        chain: &Chained,
        joint: usize,
        vertex: VertexId,
        cuts: &[Cut],
        distances: [f64; 2],
        t: &Tolerances,
    ) -> Option<f64> {
        const PARTS: u32 = 256;
        let mut found: Option<f64> = None;
        for &(edge, side) in cuts {
            let geometry = self.body.edge(edge).ok()?;
            let (from, to) = if self.body.topo().edge_start(edge) == Some(vertex) {
                geometry.range
            } else {
                (geometry.range.1, geometry.range.0)
            };
            // The section that holds a point of the edge, and how much farther
            // than asked the point is from the chain.
            let at = |x: f64| {
                let point = geometry.curve.point(from + (to - from) * x).ok()?;
                let mut along = 0.0;
                for _ in 0..40 {
                    let (on, way) = chain.at(joint, along)?;
                    let step = (point - on).dot(&way);
                    along += step;
                    if step.abs() <= 1.0e-15 * (1.0 + point.coords.norm()) {
                        break;
                    }
                }
                let (on, _) = chain.at(joint, along)?;
                Some(((point - on).norm() - distances[side], along))
            };
            let mut low = 0.0;
            let mut high = (1..=PARTS)
                .map(|k| f64::from(k) / f64::from(PARTS))
                .find(|&x| {
                    let past = at(x).is_some_and(|(off, _)| off >= 0.0);
                    if !past {
                        low = x;
                    }
                    past
                })?;
            for _ in 0..80 {
                let middle = 0.5 * (low + high);
                if at(middle)?.0 < 0.0 {
                    low = middle;
                } else {
                    high = middle;
                }
            }
            let (_, along) = at(0.5 * (low + high))?;
            // One section has to hold both.
            if found.is_some_and(|known| (known - along).abs() > slack(t)) {
                return None;
            }
            found = Some(along);
        }
        found
    }
}

/// The chain's steps, each a rim of its own.
struct Chained<'a> {
    runs: &'a [Rim],
    closed: bool,
}

impl<'a> Chained<'a> {
    fn beside(&self, k: usize, after: bool) -> Option<&'a Rim> {
        let n = self.runs.len();
        let inner = if after { k + 1 < n } else { k > 0 };
        let other = if after { k + 1 } else { k + n - 1 } % n;
        (self.closed || inner).then(|| &self.runs[other])
    }

    /// The point and the way `along` past the start of step `joint`, no
    /// farther than over the steps beside it.
    fn at(&self, joint: usize, along: f64) -> Option<(Point3<f64>, Vector3<f64>)> {
        let n = self.runs.len();
        if along < 0.0 {
            let run = self.beside(joint % n, false)?;
            let part = 1.0 + along / run.length();
            return (part >= 0.0).then(|| run.at(part))?;
        }
        let run = &self.runs[joint % n];
        let part = along / run.length();
        (part <= 1.0).then(|| run.at(part))?
    }
}
