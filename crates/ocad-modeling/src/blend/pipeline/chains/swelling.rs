//! A ball that grows along an edge, from a narrower round at a corner to the
//! edge's own.

use super::super::classify::Side;
use super::super::sections::{Arc, arcs_strip};
use super::rolled::{Resting, Step, arc_of};
use super::*;

/// How far along the edge the ball grows, for its radius at the end: far
/// enough that no section of its strip runs back over the last.
const TRAVEL: f64 = 2.0;

/// The ball between two faces while it grows.
pub(super) struct Swell {
    sides: [Side; 2],
    /// The centre at the corner, and the way along the edge from it.
    from: Point3<f64>,
    way: Vector3<f64>,
    travel: f64,
    radii: [f64; 2],
    convex: bool,
}

impl Swell {
    /// The radius a part of the way along, and how fast it changes: level at
    /// both ends, where the strip goes on as another.
    fn radius(&self, x: f64) -> (f64, f64) {
        let [from, to] = self.radii;
        let grown = x * x * (3.0 - 2.0 * x);
        (
            from + (to - from) * grown,
            (to - from) * 6.0 * x * (1.0 - x),
        )
    }

    /// The ball in the plane square to the way a part of it along.
    pub fn ball(&self, x: f64) -> Option<Resting> {
        let (radius, _) = self.radius(x);
        let reach = if self.convex { -radius } else { radius };
        let place = self.from + self.way * (self.travel * x);
        let mut center = place;
        for _ in 0..40 {
            let mut feet = [center; 2];
            let mut rows = [self.way; 3];
            let mut rest = Vector3::new(0.0, 0.0, self.way.dot(&(place - center)));
            for (which, side) in self.sides.iter().enumerate() {
                let uv = ocad_topoalgo::surface_to_uv(&side.surface, center).ok()?;
                feet[which] = side.partials(uv)?.0;
                rows[which] = side.normal(uv)?;
                rest[which] = reach - (center - feet[which]).dot(&rows[which]);
            }
            let rows = rows.map(|row| row.transpose());
            let moved = nalgebra::Matrix3::from_rows(&rows).lu().solve(&rest)?;
            if !moved.iter().all(|by| by.is_finite()) {
                return None;
            }
            if moved.norm() <= 1.0e-14 * (1.0 + center.coords.norm()) {
                return Some(Resting {
                    center,
                    contacts: feet,
                });
            }
            center += moved;
        }
        None
    }

    /// Where the ball touches the next one on its way.
    fn arc(&self, x: f64) -> Option<Arc> {
        const STEP: f64 = 1.0e-3;
        let Resting { center, contacts } = self.ball(x)?;
        let (radius, rate) = self.radius(x);
        if rate == 0.0 {
            return Some(Arc { center, contacts });
        }
        let apart = |step: f64| Some(self.ball(x + step)?.center - self.ball(x - step)?.center);
        let speed = (apart(STEP)? * 8.0 - apart(2.0 * STEP)?) / (12.0 * STEP);
        // In a circle square to its way.
        Some(Arc {
            center: center - speed * (radius * rate / speed.norm_squared()),
            contacts,
        })
    }

    /// The ball's section where its size does not change: at either end.
    pub fn joint(&self, x: f64) -> Option<Joint> {
        arc_of(&self.ball(x)?, self.radius(x).0)
    }

    /// Whether every section lies past the one before.
    fn goes_on(&self) -> bool {
        const PARTS: u32 = 32;
        let middle = |k: u32| {
            let arc = self.arc(f64::from(k) / f64::from(PARTS))?;
            let [a, b] = arc.contacts.map(|contact| contact - arc.center);
            let out = (a + b).try_normalize(1.0e-9)?;
            Some((arc.center + out * a.norm()).coords.dot(&self.way))
        };
        let places: Option<Vec<f64>> = (0..=PARTS).map(middle).collect();
        places.is_some_and(|places| places.windows(2).all(|pair| pair[0] < pair[1]))
    }
}

impl Reader<'_> {
    /// How the balls at a step's ends grow to its own, where they are smaller.
    pub(super) fn swells(
        &self,
        step: &Step,
        radius: f64,
        ends: [Option<(Resting, f64)>; 2],
        convex: bool,
    ) -> Option<[Option<Swell>; 2]> {
        let narrower = |end: &Option<(Resting, f64)>| end.is_some_and(|(_, ball)| ball < radius);
        let count = ends.iter().filter(|end| narrower(end)).count();
        let places = [
            self.end_of(&step.use_, false)?,
            self.end_of(&step.use_, true)?,
        ];
        let room = (places[1].0 - places[0].0).norm() / count.max(1) as f64;
        let travel = TRAVEL * radius;
        let mut swells = [None, None];
        for (which, end) in ends.iter().enumerate() {
            let &Some((ball, from)) = end else {
                continue;
            };
            if from >= radius {
                continue;
            }
            if travel > 0.9 * room {
                return None;
            }
            let along = places[which].1;
            let swell = Swell {
                sides: [
                    self.side(step.sides[0], Sense::Forward)?,
                    self.side(step.sides[1], Sense::Forward)?,
                ],
                from: ball.center,
                way: if which == 0 { along } else { -along },
                travel,
                radii: [from, radius],
                convex,
            };
            if !swell.goes_on() {
                return None;
            }
            swells[which] = Some(swell);
        }
        Some(swells)
    }

    /// The strip a growing ball leaves, or one that shrinks down to the
    /// corner `back` at the step's end. `None` where it leaves the faces.
    pub(super) fn swollen(
        &self,
        swell: &Swell,
        step: &Step,
        back: bool,
        t: &Tolerances,
    ) -> Option<Laid> {
        let arc = |x: f64| swell.arc(if back { 1.0 - x } else { x });
        let strip = arcs_strip(swell.radii[1], arc, t)?;
        for station in &strip.stations[1..strip.stations.len() - 1] {
            for (which, contact) in station.contacts.iter().enumerate() {
                let surface = &swell.sides[which].surface;
                let (u, v) = ocad_topoalgo::surface_to_uv(surface, *contact).ok()?;
                let place = ocad_topoalgo::point_in_domain(self.body, step.sides[which], u, v, t);
                if place.ok()? == ocad_topoalgo::DomainSide::Outside {
                    return None;
                }
            }
        }
        let (p, du, dv) = strip.surface.point_and_derivatives(0.5, 0.5).ok()?;
        let out = (p - arc(0.5)?.center).dot(&du.cross(&dv)) > 0.0;
        let [floor, wall] = strip.rails;
        Some(Laid {
            surface: strip.surface,
            sense: out == swell.convex,
            floor: Some((floor, (0.0, 1.0))),
            wall: (wall, (0.0, 1.0)),
        })
    }
}
