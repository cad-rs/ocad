//! Rounds run on into the walls that close round their ends.
//!
//! Where every other edge at the end of a rounded edge turns the way it does,
//! the ball rolls on behind the walls there, and what it leaves along the edge
//! is a solid of its own: the strip, its pieces of the two faces, and a flat
//! end at either side. Joined to the body, or cut from it round convex edges,
//! each trims the others and is trimmed by the walls.

use super::super::super::faces::{sides, turns_out};
use super::super::classify::{Rim, Side};
use super::super::sections::{Size, Strip, contacts_at, strip};
use super::rolled::Step;
use super::slid::common;
use super::*;
use crate::BoolOp;
use ocad_topoalgo::{PointClass, classify_point};

/// Rounds `edges`, each by a solid of its own. `None` where one of them ends
/// otherwise than in such walls or square on a plane.
pub(in crate::blend) fn try_sunk(
    body: &Body,
    edges: &[EdgeId],
    radius: f64,
    t: &Tolerances,
) -> Option<Body> {
    if body.topo().len_solids() != 1 {
        return None;
    }
    let reader = Reader::new(body)?;
    let beside = sides(body);
    let convex = turns_out(body, *edges.first()?, &beside)?;
    let tools = edges
        .iter()
        .map(|&edge| {
            (turns_out(body, edge, &beside)? == convex).then_some(())?;
            reader.alone(edge, convex, radius, &beside, t)
        })
        .collect::<Option<Vec<Body>>>()?;
    let op = if convex { BoolOp::Cut } else { BoolOp::Fuse };
    let mut made = body.clone();
    for tool in &tools {
        made = crate::delete::run(op, &made, tool, t).ok()?;
    }
    Some(made)
}

impl Reader<'_> {
    /// What the ball leaves along one edge, run on past its ends.
    fn alone(
        &self,
        edge: EdgeId,
        convex: bool,
        radius: f64,
        beside: &BTreeMap<EdgeId, BTreeSet<FaceId>>,
        t: &Tolerances,
    ) -> Option<Body> {
        let &[a, b] = &self.faces.get(&edge)?[..] else {
            return None;
        };
        let mut uses = self.body.topo().face_loops(a)?.iter().flat_map(|l| &l.uses);
        let step = Step {
            use_: *uses.find(|use_| use_.edge == edge)?,
            sides: [a, b],
        };
        let mut rim = self.stretch(&step, [false; 2], t)?;
        let size = Size::Ball(radius);
        let ends = [tail(self.body, &step.use_)?, head(self.body, &step.use_)?];
        let mut reach = [0.0, 1.0];
        let mut sunk = [None; 2];
        for (which, vertex) in ends.into_iter().enumerate() {
            let closes = |other: &EdgeId| {
                *other == edge || turns_out(self.body, *other, beside) == Some(convex)
            };
            if self.around.get(&vertex)?.iter().all(closes) {
                reach[which] = self.sunk(&rim, size, convex, which == 1, t)?;
                sunk[which] = Some(self.body.point(vertex).ok()?);
            } else {
                let (_, along) = self.end_of(&step.use_, which == 1)?;
                self.squarely(vertex, step.sides, along)?;
            }
        }
        rim.reach = (reach[0], reach[1]);
        let strip = strip(&rim, size, t).ok()??;
        if !self.keeps_on(&strip, radius, convex, sunk, t)? {
            return None;
        }
        enclosed(&rim, &strip, size, convex, t)
    }

    /// Whether the ball touches the body all along the edge, but for where the
    /// walls about a `sunk` end take its contacts in, and past the edge is
    /// stopped by them.
    fn keeps_on(
        &self,
        strip: &Strip,
        radius: f64,
        convex: bool,
        sunk: [Option<Point3<f64>>; 2],
        t: &Tolerances,
    ) -> Option<bool> {
        const WIDE: f64 = 4.0;
        let (behind, before) = if convex {
            (PointClass::Outside, PointClass::Inside)
        } else {
            (PointClass::Inside, PointClass::Outside)
        };
        let class = |p| classify_point(self.body, SolidId(0), p, t).ok();
        let near = |p: Point3<f64>| {
            let mut ends = sunk.iter().flatten();
            ends.any(|end| (end - p).norm() <= WIDE * radius)
        };
        for station in &strip.stations {
            if (0.0..=1.0).contains(&station.x) {
                for contact in station.contacts {
                    let found = class(contact)?;
                    let midway = (station.x - 0.5).abs() < 0.2;
                    let taken_in = found == behind && !midway && near(station.edge_point);
                    if found != PointClass::OnBoundary && !taken_in {
                        return Some(false);
                    }
                }
                continue;
            }
            let mut stopped = false;
            for k in 0..27 {
                let way = Vector3::new(k % 3, k / 3 % 3, k / 9).map(|x| f64::from(x) - 1.0);
                let Some(way) = way.try_normalize(0.5) else {
                    continue;
                };
                if class(station.center + way * (0.999 * radius))? != before {
                    stopped = true;
                    break;
                }
            }
            if !stopped {
                return Some(false);
            }
        }
        Some(true)
    }

    /// Whether a plane square to the edge ends it.
    fn squarely(&self, vertex: VertexId, sides: [FaceId; 2], along: Vector3<f64>) -> Option<()> {
        let around = self.around.get(&vertex)?.iter();
        let mut across = around
            .flat_map(|edge| self.faces.get(edge).into_iter().flatten())
            .filter(|face| !sides.contains(face));
        let &face = across.next()?;
        if across.any(|&other| other != face) {
            return None;
        }
        let Surface::Plane(plane) = &self.body.face(face).ok()?.surface else {
            return None;
        };
        (plane.normal().cross(&along).norm() < 1.0e-9).then_some(())
    }

    /// How far along the edge the section first lies all behind the walls.
    fn sunk(&self, rim: &Rim, size: Size, convex: bool, last: bool, t: &Tolerances) -> Option<f64> {
        const MOST: u32 = 64;
        let stride = 0.25 * size.reach() / rim.length();
        let (from, way) = if last { (1.0, stride) } else { (0.0, -stride) };
        let wanted = if convex {
            PointClass::Outside
        } else {
            PointClass::Inside
        };
        let behind = |x: f64| {
            let [a, b] = contacts_at(rim, size, x)?;
            let corner = rim.at(x)?.0;
            let middle = Point3::from((a.coords + b.coords + corner.coords) / 3.0);
            let class = |q| classify_point(self.body, SolidId(0), q, t).ok();
            Some(
                [a, b, corner, middle]
                    .into_iter()
                    .all(|q| class(q) == Some(wanted)),
            )
        };
        let mut before = false;
        for k in 1..=MOST {
            let x = from + way * f64::from(k);
            let now = behind(x)?;
            if now && before {
                return Some(x);
            }
            before = now;
        }
        None
    }
}

/// The solid between a strip and its edge, closed at either end by the plane
/// of the ball's arc there.
fn enclosed(rim: &Rim, strip: &Strip, size: Size, convex: bool, t: &Tolerances) -> Option<Body> {
    let mut builder = BodyBuilder::new();
    let mut corner = |p: Point3<f64>| builder.add_vertex_with_tolerance(p, t.linear);
    let stations = [strip.stations.first()?, strip.stations.last()?];
    let geometry = rim.pieces.first()?;
    let (curve, range) = geometry.run();
    let mut ends = Vec::with_capacity(2);
    for (which, station) in stations.into_iter().enumerate() {
        let [a, b] = station.contacts.map(|contact| contact - station.center);
        let normal = a.cross(&b).try_normalize(1.0e-12)?;
        // Where the edge passes through the arc's plane.
        let off = |x: f64| Some((rim.at(x)?.0 - station.center).dot(&normal));
        let (mut x, h) = (if which == 1 { 1.0 } else { 0.0 }, 1.0e-4);
        for _ in 0..30 {
            let slope = (off(x + h)? - off(x - h)?) / (2.0 * h);
            let moved = off(x)? / slope;
            x -= moved;
            if moved.abs() < 1.0e-14 {
                break;
            }
        }
        let point = rim.at(x)?.0;
        let along = rim.at(x)?.1;
        let out = if (normal.dot(&along) > 0.0) == (which == 1) {
            normal
        } else {
            -normal
        };
        let on = run_on(&curve, range, usize::from((which == 1) == geometry.ahead()));
        let on = (on.0.min(on.1), on.0.max(on.1));
        let (place, gap) = ocad_geom::project::curve_closest_point(&curve, on, point).ok()?;
        if gap > t.linear {
            return None;
        }
        let x_dir = a.normalize();
        let plane = Plane::try_new(station.center, x_dir, out.cross(&x_dir)).ok()?;
        ends.push((point, place, Surface::Plane(plane)));
    }

    let edge_ends = [corner(ends[0].0), corner(ends[1].0)];
    let contacts = stations.map(|station| station.contacts.map(&mut corner));
    let mut lay = |curve: Curve3, range: (f64, f64), from: VertexId, to: VertexId| {
        builder
            .add_edge_unchecked(curve, range, from, to, t.linear)
            .ok()
    };
    let (from, to) = (ends[0].1, ends[1].1);
    let (spine, ahead) = if from < to {
        (lay(curve, (from, to), edge_ends[0], edge_ends[1])?, true)
    } else {
        (lay(curve, (to, from), edge_ends[1], edge_ends[0])?, false)
    };
    let sections = [
        lay(
            strip.seam.clone(),
            (0.0, 1.0),
            contacts[0][0],
            contacts[0][1],
        )?,
        lay(
            strip.last(size)?,
            (0.0, 1.0),
            contacts[1][0],
            contacts[1][1],
        )?,
    ];
    let mut rails = Vec::with_capacity(2);
    for (side, rail) in strip.rails.iter().enumerate() {
        rails.push(lay(
            rail.clone(),
            (0.0, 1.0),
            contacts[0][side],
            contacts[1][side],
        )?);
    }
    // From the edge to each contact, on the faces.
    let mut legs = Vec::with_capacity(2);
    for (which, (point, _, plane)) in ends.iter().enumerate() {
        let mut pair = Vec::with_capacity(2);
        for (side, &to) in stations[which].contacts.iter().enumerate() {
            let (curve, range) = common(&rim.sides[side], plane, *point, to, t)?;
            pair.push(lay(curve, range, edge_ends[which], contacts[which][side])?);
        }
        legs.push(pair);
    }

    let use_ = |edge, forward| EdgeUse {
        edge,
        sense: Sense::from_bool(forward),
    };
    // Each way round is told from outside where the edge has the first face
    // on its left.
    let (point, along) = rim.at(0.5)?;
    let middle = &strip.stations[strip.stations.len() / 2];
    let inward = middle.contacts[0] - middle.edge_point;
    let out = rim.normals_at(point)?[0] * if convex { 1.0 } else { -1.0 };
    let straight = along.cross(&inward).dot(&out) > 0.0;
    let mut faces = Vec::with_capacity(5);
    let mut close = |surface: Surface, sense: bool, uses: Vec<EdgeUse>| {
        let uses = if straight {
            uses
        } else {
            let turned = uses.into_iter().rev().map(|use_| EdgeUse {
                sense: use_.sense.flipped(),
                ..use_
            });
            turned.collect()
        };
        let face = builder
            .add_face(surface, sense, vec![Loop { uses }], t)
            .ok()?;
        faces.push(FaceUse {
            face,
            sense: Sense::Forward,
        });
        Some(())
    };
    let sense_of = |side: &Side| (side.outward * if convex { 1.0 } else { -1.0 }) > 0.0;
    let patch = |side: usize| {
        let round = [
            use_(spine, ahead),
            use_(legs[1][side], true),
            use_(rails[side], false),
            use_(legs[0][side], false),
        ];
        if side == 0 {
            round.to_vec()
        } else {
            let turned = round.into_iter().rev().map(|use_| EdgeUse {
                sense: use_.sense.flipped(),
                ..use_
            });
            turned.collect()
        }
    };
    for side in 0..2 {
        let surface = rim.sides[side].surface.clone();
        close(surface, sense_of(&rim.sides[side]), patch(side))?;
    }
    let (_, du, dv) = strip.surface.point_and_derivatives(middle.x, 0.5).ok()?;
    let toward = middle.center - strip.surface.point(middle.x, 0.5).ok()?;
    close(
        strip.surface.clone(),
        du.cross(&dv).dot(&toward) > 0.0,
        vec![
            use_(rails[0], true),
            use_(sections[1], true),
            use_(rails[1], false),
            use_(sections[0], false),
        ],
    )?;
    for which in 0..2 {
        let first = which == 0;
        let round = vec![
            use_(legs[which][0], true),
            use_(sections[which], true),
            use_(legs[which][1], false),
        ];
        let round = if first {
            round
        } else {
            let turned = round.into_iter().rev().map(|use_| EdgeUse {
                sense: use_.sense.flipped(),
                ..use_
            });
            turned.collect()
        };
        close(ends[which].2.clone(), true, round)?;
    }
    let shell = builder.add_shell(faces, t).ok()?;
    builder.add_solid_with_voids(shell, Vec::new()).ok()?;
    let made = builder.build();
    (ocad_topoalgo::solid_volume(&made, SolidId(0), t).ok()? > 0.0).then_some(made)
}
