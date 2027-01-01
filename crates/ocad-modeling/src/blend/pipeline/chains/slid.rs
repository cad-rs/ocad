//! A round along one edge whose ball slides off the face beside it.
//!
//! Where that face is narrower than the round and runs on smoothly into the
//! next one, as the underside of a slab into the round along its rim, the
//! ball's contact slides over the line they touch along. There one strip ends
//! and the next starts, in the same arc of the same ball. At an end of the
//! edge the face across is carried on past that line too, and closes the
//! round on the face beyond.

use super::super::assemble::{head, tail};
use super::super::classify::{End, Side, Wall};
use super::super::vertices::through;
use super::rolled::{Course, Place, Resting, Step, Stop, arc_of};
use super::*;

/// Angle within which two faces touch.
const SMOOTH: f64 = 1.0e-6;

/// An edge of a side's face, away from the chain, that the face touches its
/// neighbour along.
#[derive(Clone, Copy)]
struct Slide {
    edge: EdgeId,
    side: usize,
    onto: FaceId,
}

/// Where the face across an end is carried on over the slide's edge.
struct Cap {
    /// Where the edge meets that face, and the edge's parameter there.
    at: Point3<f64>,
    place: f64,
    /// From there to the ball's contact, over `[0, 1]`.
    curve: Curve3,
}

/// The round's strips between its stops, and what it leaves of the slide's
/// edge.
struct Slid {
    step: Step,
    slide: Slide,
    laid: Vec<Laid>,
    /// Whether each strip lies on the face beyond the slide's edge.
    beyond: Vec<bool>,
    joints: Vec<Joint>,
    ends: [[EdgeId; 2]; 2],
    across: [FaceId; 2],
    caps: [Option<Cap>; 2],
    /// Where the strips take the slide's edge away: the parameters, and the
    /// joint or the cap that is there.
    gap: [(f64, Parted); 2],
}

#[derive(Clone, Copy)]
enum Parted {
    Joint(usize),
    Cap(usize),
}

/// Rounds `edge` by a ball of `radius` that slides off one of its faces.
/// `None` where it does not, or where more than one edge is in its way.
pub(in crate::blend) fn try_slid(
    body: &Body,
    edge: EdgeId,
    radius: f64,
    t: &Tolerances,
) -> Option<Body> {
    let reader = Reader::new(body)?;
    let course = reader.course(edge, false)?;
    let (&[step], [Place::End(first, a), Place::End(last, b)]) =
        (&course.steps[..], &course.places[..])
    else {
        return None;
    };
    let ends = [(*first, *a), (*last, *b)];
    reader.slides(&step, radius)?.into_iter().find_map(|slide| {
        let slid = reader.slid(step, ends, slide, radius, t)?;
        let made = slid.sewn(body, t)?;
        validate_result_like(&made, body, t).ok()?;
        Some(made)
    })
}

/// Rounds a closed chain, `edges` of it named, whose ball lies all the way
/// round on the faces past the one beside it, which the strips cover. `None`
/// where something of that face is left.
pub(in crate::blend) fn try_covering(
    body: &Body,
    edges: &[EdgeId],
    radius: f64,
    t: &Tolerances,
) -> Option<Body> {
    let &named = edges.first()?;
    let between = |face: FaceId| {
        let loops = body.topo().face_loops(face)?;
        let on = |loop_: &Loop| loop_.uses.iter().any(|use_| use_.edge == named);
        Some(loops.len() == 2 && loops.iter().any(on))
    };
    let count = body.topo().len_faces() as u32;
    if !(0..count).any(|face| between(FaceId(face)) == Some(true)) {
        return None;
    }
    let reader = Reader::new(body)?;
    let work = [false, true].into_iter().find_map(|swapped| {
        let course = reader.course(named, swapped)?;
        let on = |edge: &EdgeId| course.steps.iter().any(|step| step.use_.edge == *edge);
        if !edges.iter().all(on) {
            return None;
        }
        let (course, covered) = reader.covering(course, radius, t)?;
        let mut work = reader.rolled_along(course, radius, t)?;
        work.covered = Some(covered);
        Some(work)
    })?;
    finished(body, &[work], t).ok()?
}

impl Reader<'_> {
    /// The chain with the faces past its first side in the place of that one,
    /// if a ball that touches where they begin runs into the other side.
    fn covering(&self, course: Course, radius: f64, t: &Tolerances) -> Option<(Course, Covered)> {
        let (mut steps, mut places) = (course.steps, course.places);
        let (n, face) = (steps.len(), steps[0].sides[0]);
        let loops = self.body.topo().face_loops(face)?;
        let [a, b] = loops else {
            return None;
        };
        let has = |loop_: &Loop| (loop_.uses.iter()).any(|use_| use_.edge == steps[0].use_.edge);
        let uses = if has(a) { &b.uses } else { &a.uses };
        if !course.closed || uses.len() != n || steps.iter().any(|step| step.sides[0] != face) {
            return None;
        }
        let middle = |edge: EdgeId| {
            let geometry = self.body.edge(edge).ok()?;
            let (from, to) = geometry.range;
            geometry.curve.point(0.5 * (from + to)).ok()
        };
        let here = middle(steps[0].use_.edge)?;
        let far = (uses.iter())
            .map(|use_| Some((middle(use_.edge)? - here).norm()))
            .collect::<Option<Vec<f64>>>()?;
        let first = (0..n).min_by(|&a, &b| far[a].total_cmp(&far[b]))?;
        // The face's two loops run opposite ways.
        let past: Vec<EdgeUse> = (0..n).map(|k| uses[(first + n - k) % n]).collect();

        let (start, _) = self.end_of(&steps[0].use_, false)?;
        let convex = {
            let (_, along) = self.end_of(&steps[0].use_, false)?;
            let [a, b] = steps[0].sides.map(|face| self.outward(face, start));
            a?.cross(&along).dot(&b?) < 0.0
        };
        let reach = if convex { -radius } else { radius };
        let mut covered = Covered {
            face,
            edges: BTreeMap::new(),
            vertices: BTreeSet::new(),
        };
        for (k, use_) in past.iter().enumerate() {
            let onto = self.fellow(use_.edge, face)?;
            let vertex = head(self.body, use_)?;
            let (corner, middle) = (self.body.point(vertex).ok()?, middle(use_.edge)?);
            let sides = [
                self.side(face, Sense::Forward)?,
                self.side(steps[k].sides[1], Sense::Forward)?,
            ];
            for point in [corner, middle] {
                let turn = self
                    .outward(face, point)?
                    .angle(&self.outward(onto, point)?);
                let (gap, _) = self.ball_on(point, &sides, 0, reach)?;
                if turn > SMOOTH || gap * reach.signum() > t.linear {
                    return None;
                }
            }
            covered.edges.insert(use_.edge, k);
            covered.vertices.insert(vertex);
            let Place::Cuts(cuts) = &mut places[k] else {
                return None;
            };
            if cuts.iter().any(|cut| cut.1 == 0) {
                return None;
            }
            let others = (self.around.get(&vertex)?.iter())
                .filter(|edge| past.iter().all(|use_| use_.edge != **edge));
            for &edge in others {
                let before = self.fellow(past[(k + n - 1) % n].edge, face)?;
                (self.fellow(edge, onto) == Some(before)).then_some(())?;
                cuts.push((edge, 0, vertex));
            }
        }
        for (step, use_) in steps.iter_mut().zip(&past) {
            step.sides[0] = self.fellow(use_.edge, face)?;
        }
        let course = Course {
            steps,
            places,
            closed: true,
            covers: Some(face),
        };
        Some((course, covered))
    }

    /// The edges the ball may slide over: within its reach, clear of the
    /// rounded edge's ends.
    fn slides(&self, step: &Step, radius: f64) -> Option<Vec<Slide>> {
        const PARTS: u32 = 16;
        let points = |edge: EdgeId| {
            let geometry = self.body.edge(edge).ok()?;
            let (from, to) = geometry.range;
            (0..=PARTS)
                .map(|k| from + (to - from) * f64::from(k) / f64::from(PARTS))
                .map(|s| geometry.curve.point(s).ok())
                .collect::<Option<Vec<_>>>()
        };
        let along = points(step.use_.edge)?;
        let own = [tail(self.body, &step.use_)?, head(self.body, &step.use_)?];
        let mut found = Vec::new();
        for side in 0..2 {
            let face = step.sides[side];
            let loops = self.body.topo().face_loops(face)?;
            for use_ in loops.iter().flat_map(|loop_| &loop_.uses) {
                let Some(onto) = self.fellow(use_.edge, face) else {
                    continue;
                };
                let ends = [tail(self.body, use_)?, head(self.body, use_)?];
                if step.sides.contains(&onto) || ends.iter().any(|end| own.contains(end)) {
                    continue;
                }
                let there = points(use_.edge)?;
                let smooth = [0, there.len() / 2, there.len() - 1].iter().all(|&k| {
                    let [a, b] = [face, onto].map(|face| self.outward(face, there[k]));
                    a.zip(b).is_some_and(|(a, b)| a.angle(&b) < SMOOTH)
                });
                let geometry = self.body.edge(use_.edge).ok()?;
                let near = along.iter().any(|&p| {
                    ocad_geom::project::curve_closest_point(&geometry.curve, geometry.range, p)
                        .is_ok_and(|(_, off)| off <= 4.0 * radius)
                });
                if smooth && near {
                    found.push(Slide {
                        edge: use_.edge,
                        side,
                        onto,
                    });
                }
            }
        }
        Some(found)
    }

    fn slid(
        &self,
        step: Step,
        ends: [(FaceId, [EdgeId; 2]); 2],
        slide: Slide,
        radius: f64,
        t: &Tolerances,
    ) -> Option<Slid> {
        let rim = self.stretch(&step, [false; 2], t)?;
        // Round a convex edge the strips cut the end faces back instead.
        if rim.convex {
            return None;
        }
        let side = slide.side;
        let beyond = self.side(slide.onto, rim.sides[side].sense)?;
        let mut walls = Vec::with_capacity(2);
        for (which, (face, edges)) in ends.into_iter().enumerate() {
            let (point, along) = self.end_of(&step.use_, which == 1)?;
            let way = if which == 1 { along } else { -along };
            walls.push(End {
                vertex: if which == 1 {
                    head(self.body, &step.use_)?
                } else {
                    tail(self.body, &step.use_)?
                },
                wall: Some(Wall::across(self.body, face, edges, point, way * radius)?),
                meets: None,
            });
        }
        let crossings = self.crossings(&rim, slide, &walls, radius, t)?;
        if crossings.len() > 2 {
            return None;
        }
        // Between two stops, the ball square to the middle of the edge there
        // shows which face it is on.
        let mut places = vec![0.0];
        places.extend(crossings.iter().map(|crossing| crossing.0.clamp(0.0, 1.0)));
        places.push(1.0);
        let on = places
            .windows(2)
            .map(|pair| {
                let (point, along) = rim.at(0.5 * (pair[0] + pair[1]))?;
                let center = ball_beside(&rim.sides, point, along, radius)?;
                let (u, v) = ocad_topoalgo::surface_to_uv(&rim.sides[side].surface, center).ok()?;
                let (u, v) = rim.sides[side].home((u, v));
                let place = ocad_topoalgo::point_in_domain(self.body, step.sides[side], u, v, t);
                Some(place.ok()? == ocad_topoalgo::DomainSide::Outside)
            })
            .collect::<Option<Vec<bool>>>()?;
        if on.windows(2).any(|pair| pair[0] == pair[1]) || !on.contains(&true) {
            return None;
        }

        let mut stops = Vec::with_capacity(crossings.len() + 2);
        let [first, last] = <[End; 2]>::try_from(walls.clone()).ok()?;
        stops.push(Stop::End(first));
        stops.extend(crossings.iter().map(|crossing| Stop::Ball(crossing.2)));
        stops.push(Stop::End(last));
        let mut joints: Vec<Option<Joint>> = stops
            .iter()
            .map(|stop| match stop {
                Stop::Ball(ball) => arc_of(ball, radius),
                _ => None,
            })
            .collect();
        let mut laid = Vec::with_capacity(on.len());
        for (k, &past) in on.iter().enumerate() {
            let (mut rim, mut step) = (rim.clone(), step);
            if past {
                rim.sides[side] = beyond.clone();
                step.sides[side] = slide.onto;
            }
            let (strip, cut) = self.roll(
                rim,
                [&stops[k], &stops[k + 1]],
                step,
                (&[step], Some(slide.edge)),
                radius,
                t,
            )?;
            laid.push(strip);
            for (joint, cut) in [k, k + 1].into_iter().zip(cut) {
                if cut.is_some() {
                    joints[joint] = cut;
                }
            }
        }
        let joints = joints.into_iter().collect::<Option<Vec<Joint>>>()?;
        let mut caps = [None, None];
        for (which, cap) in caps.iter_mut().enumerate() {
            let (joint, strip) = if which == 1 {
                (joints.len() - 1, on.len() - 1)
            } else {
                (0, 0)
            };
            if on[strip] {
                let contact = joints[joint].contacts[side];
                let wall = walls[which].wall.as_ref()?;
                *cap = Some(self.cap(wall, slide, &beyond, contact, t)?);
            }
        }
        let crossed = (crossings.iter().enumerate()).map(|(k, c)| (c.1, Parted::Joint(k + 1)));
        let capped = (caps.iter().enumerate())
            .filter_map(|(which, cap)| Some((cap.as_ref()?.place, Parted::Cap(which))));
        let mut gap: Vec<(f64, Parted)> = crossed.chain(capped).collect();
        gap.sort_by(|a, b| a.0.total_cmp(&b.0));
        Some(Slid {
            step,
            slide,
            laid,
            beyond: on,
            joints,
            ends: ends.map(|end| end.1),
            across: ends.map(|end| end.0),
            caps,
            gap: gap.try_into().ok()?,
        })
    }

    /// The balls that touch the slide's edge and the other side's face, in
    /// the order the rounded edge passes them: where along it, where on the
    /// slide's edge, and the ball.
    fn crossings(
        &self,
        rim: &super::super::classify::Rim,
        slide: Slide,
        walls: &[End],
        radius: f64,
        t: &Tolerances,
    ) -> Option<Vec<(f64, f64, Resting)>> {
        const PARTS: u32 = 256;
        let side = slide.side;
        let geometry = self.body.edge(slide.edge).ok()?;
        let (from, to) = geometry.range;
        let at = |s: f64| {
            let point = geometry.curve.point(s).ok()?;
            self.ball_on(point, &rim.sides, side, radius)
        };
        let [start, end] = [rim.at(0.0)?.0, rim.at(1.0)?.0];
        let places = (0..=PARTS).map(|k| from + (to - from) * f64::from(k) / f64::from(PARTS));
        let gaps: Vec<(f64, Option<f64>)> =
            places.map(|s| (s, at(s).map(|found| found.0))).collect();
        let mut found = Vec::new();
        for pair in gaps.windows(2) {
            let ((mut low, Some(before)), (mut high, Some(after))) = (pair[0], pair[1]) else {
                continue;
            };
            if (before < 0.0) == (after < 0.0) {
                continue;
            }
            for _ in 0..80 {
                let middle = 0.5 * (low + high);
                if (at(middle)?.0 < 0.0) == (before < 0.0) {
                    low = middle;
                } else {
                    high = middle;
                }
            }
            let place = 0.5 * (low + high);
            let (_, ball) = at(place)?;
            let way = end - start;
            let along = (ball.center - start).dot(&way) / way.norm_squared();
            let (foot, _) = rim.at(along.clamp(0.0, 1.0))?;
            let kept = walls.iter().all(|end| {
                let wall = end.wall.as_ref();
                wall.and_then(|wall| wall.beyond(ball.contacts[side]))
                    .is_some_and(|past| past < -slack(t))
            });
            if kept && (ball.center - foot).norm() <= 4.0 * radius {
                found.push((along, place, ball));
            }
        }
        found.sort_by(|a, b| a.0.total_cmp(&b.0));
        Some(found)
    }

    /// How the face across an end is carried on over the slide's edge to the
    /// ball's `contact`.
    fn cap(
        &self,
        wall: &Wall,
        slide: Slide,
        onto: &Side,
        contact: Point3<f64>,
        t: &Tolerances,
    ) -> Option<Cap> {
        const PARTS: u32 = 256;
        let geometry = self.body.edge(slide.edge).ok()?;
        let (from, to) = geometry.range;
        let past = |s: f64| wall.beyond(geometry.curve.point(s).ok()?);
        let mut found: Option<(f64, Point3<f64>)> = None;
        for k in 0..PARTS {
            let [mut low, mut high] =
                [k, k + 1].map(|k| from + (to - from) * f64::from(k) / f64::from(PARTS));
            let below = past(low)? < 0.0;
            if below == (past(high)? < 0.0) {
                continue;
            }
            for _ in 0..80 {
                let middle = 0.5 * (low + high);
                if (past(middle)? < 0.0) == below {
                    low = middle;
                } else {
                    high = middle;
                }
            }
            let place = 0.5 * (low + high);
            let point = geometry.curve.point(place).ok()?;
            let nearer =
                |known: &(f64, Point3<f64>)| (point - contact).norm() < (known.1 - contact).norm();
            if found.as_ref().is_none_or(nearer) {
                found = Some((place, point));
            }
        }
        let (place, at) = found?;
        let (curve, _) = common(onto, wall.surface(), at, contact, t)?;
        Some(Cap { at, place, curve })
    }
}

/// What a face has in common with another surface, from one point of both to
/// another.
pub(super) fn common(
    onto: &Side,
    other: &Surface,
    from: Point3<f64>,
    to: Point3<f64>,
    t: &Tolerances,
) -> Option<Bit> {
    let chord = to - from;
    let way = chord.try_normalize(t.linear)?;
    if let (Surface::Plane(_), Surface::Plane(_)) = (&onto.surface, other) {
        let line = ocad_geom::Line3::try_new(from, way).ok()?;
        return Some((Curve3::Line(line), (0.0, chord.norm())));
    }
    // In planes square to the chord.
    let find = |s: f64| {
        let level = from + chord * s;
        let mut q = level;
        for _ in 0..30 {
            let uv = ocad_topoalgo::surface_to_uv(&onto.surface, q).ok()?;
            let (foot, _, _) = onto.partials(uv)?;
            let normal = onto.normal(uv)?;
            let (u, v) = ocad_topoalgo::surface_to_uv(other, q).ok()?;
            let (on, du, dv) = surface_partials_extended(other, u, v).ok()?;
            let across = du.cross(&dv).try_normalize(1.0e-12)?;
            let rows = nalgebra::Matrix3::from_rows(&[
                normal.transpose(),
                across.transpose(),
                way.transpose(),
            ]);
            let rest = Vector3::new(
                (foot - q).dot(&normal),
                (on - q).dot(&across),
                (level - q).dot(&way),
            );
            let moved = rows.lu().solve(&rest)?;
            q += moved;
            if moved.norm() < 1.0e-14 * (1.0 + q.coords.norm()) {
                break;
            }
        }
        Some((s, q))
    };
    let (curve, _) = through(find, t).ok()??;
    Some((curve, (0.0, 1.0)))
}

/// The centre of the ball that touches both sides in the plane through
/// `point` square to `along`.
pub(super) fn ball_beside(
    sides: &[Side; 2],
    point: Point3<f64>,
    along: Vector3<f64>,
    reach: f64,
) -> Option<Point3<f64>> {
    let normal = |side: &Side, q: Point3<f64>| {
        let uv = ocad_topoalgo::surface_to_uv(&side.surface, q).ok()?;
        Some((side.partials(uv)?.0, side.normal(uv)?))
    };
    let (a, b) = (normal(&sides[0], point)?.1, normal(&sides[1], point)?.1);
    let mut q = point + (a + b) * (reach / (1.0 + a.dot(&b)));
    for _ in 0..50 {
        let ((p, a), (r, b)) = (normal(&sides[0], q)?, normal(&sides[1], q)?);
        let rows = nalgebra::Matrix3::from_rows(&[a.transpose(), b.transpose(), along.transpose()]);
        let rest = Vector3::new(
            reach - (q - p).dot(&a),
            reach - (q - r).dot(&b),
            (point - q).dot(&along),
        );
        let moved = rows.lu().solve(&rest)?;
        q += moved;
        if moved.norm() < 1.0e-13 * (1.0 + q.coords.norm()) {
            return Some(q);
        }
    }
    None
}

/// An edge, and the vertices it runs between.
type Run = (EdgeId, [VertexId; 2]);

impl Slid {
    /// The solid with the strips in the place of the rounded edge.
    fn sewn(&self, body: &Body, t: &Tolerances) -> Option<Body> {
        let (side, last) = (self.slide.side, self.joints.len() - 1);
        let gone = [tail(body, &self.step.use_)?, head(body, &self.step.use_)?];
        let mut builder = BodyBuilder::new();
        let mut vertices = BTreeMap::new();
        for vertex in (0..body.topo().len_vertices() as u32).map(VertexId) {
            if !gone.contains(&vertex) {
                let tolerance = body.vertex_tolerance(vertex).unwrap_or(t.linear);
                let point = body.point(vertex).ok()?;
                vertices.insert(vertex, builder.add_vertex_with_tolerance(point, tolerance));
            }
        }
        let contacts: Vec<[VertexId; 2]> = (self.joints.iter())
            .map(|joint| {
                let add = |p| builder.add_vertex_with_tolerance(p, t.linear);
                joint.contacts.map(add)
            })
            .collect();
        let corners = (self.caps.each_ref())
            .map(|cap| Some(builder.add_vertex_with_tolerance(cap.as_ref()?.at, t.linear)));

        // What is left of each old edge, in its own direction.
        let mut kept: BTreeMap<EdgeId, Vec<Run>> = BTreeMap::new();
        let mut whole = BTreeSet::new();
        for edge in (0..body.topo().len_edges() as u32).map(EdgeId) {
            if edge == self.step.use_.edge {
                continue;
            }
            let geometry = body.edge(edge).ok()?;
            let ends = [body.topo().edge_start(edge)?, body.topo().edge_end(edge)?];
            let mut add = |range: [f64; 2], from: VertexId, to: VertexId| {
                let curve = geometry.curve.clone();
                let range = (range[0], range[1]);
                let new = builder.add_edge_unchecked(curve, range, from, to, geometry.tolerance);
                Some((new.ok()?, [from, to]))
            };
            if edge == self.slide.edge {
                let at = |parted: Parted| match parted {
                    Parted::Joint(joint) => Some(contacts[joint][side]),
                    Parted::Cap(which) => corners[which],
                };
                let (from, to) = geometry.range;
                let [(low, a), (high, b)] = self.gap;
                if low - from <= t.linear || to - high <= t.linear {
                    return None;
                }
                let parts = vec![
                    add([from, low], *vertices.get(&ends[0])?, at(a)?)?,
                    add([high, to], at(b)?, *vertices.get(&ends[1])?)?,
                ];
                kept.insert(edge, parts);
                continue;
            }
            let mut range = [geometry.range.0, geometry.range.1];
            let mut mapped = [VertexId(0); 2];
            for (which, end) in ends.into_iter().enumerate() {
                if let Some(&vertex) = vertices.get(&end) {
                    mapped[which] = vertex;
                    continue;
                }
                let of = gone.iter().position(|&vertex| vertex == end)?;
                let beside = self.ends[of].iter().position(|&other| other == edge)?;
                let joint = if of == 1 { last } else { 0 };
                let (target, vertex) = match &self.caps[of] {
                    Some(cap) if beside == side => (cap.at, corners[of]?),
                    _ => (self.joints[joint].contacts[beside], contacts[joint][beside]),
                };
                let on = run_on(&geometry.curve, geometry.range, which);
                let on = (on.0.min(on.1), on.0.max(on.1));
                let (at, off) =
                    ocad_geom::project::curve_closest_point(&geometry.curve, on, target).ok()?;
                if off > match_tol(t, 1.0) {
                    return None;
                }
                (range[which], mapped[which]) = (at, vertex);
            }
            if range[0] >= range[1] && !geometry.degenerated {
                return None;
            }
            let new = if geometry.degenerated {
                (builder.add_degenerated_edge(mapped[0], t).ok()?, mapped)
            } else {
                add(range, mapped[0], mapped[1])?
            };
            if ends.iter().all(|end| !gone.contains(end)) {
                whole.insert(edge);
            }
            kept.insert(edge, vec![new]);
        }

        let mut lay = |curve: &Curve3, range: (f64, f64), from: VertexId, to: VertexId| {
            let new = builder.add_edge_unchecked(curve.clone(), range, from, to, t.linear);
            Some((new.ok()?, [from, to]))
        };
        let sections = (self.joints.iter().zip(&contacts))
            .map(|(joint, ends)| lay(&joint.section.0, joint.section.1, ends[0], ends[1]))
            .collect::<Option<Vec<Run>>>()?;
        let mut rails: Vec<[Run; 2]> = Vec::with_capacity(self.laid.len());
        for (k, laid) in self.laid.iter().enumerate() {
            let floor = laid.floor.as_ref()?;
            let [from, to] = [contacts[k], contacts[k + 1]];
            rails.push([
                lay(&floor.0, floor.1, from[0], to[0])?,
                lay(&laid.wall.0, laid.wall.1, from[1], to[1])?,
            ]);
        }
        let mut carried: [Option<Run>; 2] = [None; 2];
        for (which, cap) in self.caps.iter().enumerate() {
            if let Some(cap) = cap {
                let contact = contacts[if which == 1 { last } else { 0 }][side];
                carried[which] = Some(lay(&cap.curve, (0.0, 1.0), corners[which]?, contact)?);
            }
        }

        // The new edges each face gets, and its way along them.
        let mut gained: BTreeMap<FaceId, Vec<(Run, bool)>> = BTreeMap::new();
        for (k, pair) in rails.iter().enumerate() {
            for (of, &rail) in pair.iter().enumerate() {
                let slid = of == side && self.beyond[k];
                let face = if slid {
                    self.slide.onto
                } else {
                    self.step.sides[of]
                };
                gained.entry(face).or_default().push((rail, of == 0));
            }
        }
        for which in 0..2 {
            let joint = if which == 1 { last } else { 0 };
            let face = self.across[which];
            let loops = body.topo().face_loops(face)?;
            let mut uses = loops.iter().flat_map(|loop_| &loop_.uses);
            // Whether the face comes to the end along the first side.
            let first = uses.find(|use_| use_.edge == self.ends[which][0])?;
            let forward = head(body, first) == Some(gone[which]);
            let runs = gained.entry(face).or_default();
            runs.push((sections[joint], forward));
            if let Some(cap) = carried[which] {
                let forward = (side == 0) == forward;
                runs.push((cap, forward));
                gained
                    .entry(self.slide.onto)
                    .or_default()
                    .push((cap, !forward));
            }
        }

        let mut faces = Vec::with_capacity(body.topo().len_faces());
        let mut tolerances = Vec::new();
        for face in (0..body.topo().len_faces() as u32).map(FaceId) {
            let geometry = body.face(face).ok()?;
            let mut loops = Vec::new();
            let mut open: Vec<(EdgeUse, [VertexId; 2])> = Vec::new();
            for loop_ in body.topo().face_loops(face)? {
                let still = loop_.uses.iter().all(|use_| whole.contains(&use_.edge));
                let mut uses = Vec::with_capacity(loop_.uses.len());
                for use_ in &loop_.uses {
                    let Some(parts) = kept.get(&use_.edge) else {
                        continue;
                    };
                    for &(edge, ends) in parts {
                        let sense = use_.sense;
                        uses.push((EdgeUse { edge, sense }, directed(ends, sense)));
                    }
                }
                if still {
                    let uses = uses.into_iter().map(|(use_, _)| use_).collect();
                    loops.push(Loop { uses });
                } else {
                    open.extend(uses);
                }
            }
            let altered = !open.is_empty() || gained.contains_key(&face);
            for &((edge, ends), forward) in gained.get(&face).into_iter().flatten() {
                let sense = Sense::from_bool(forward);
                open.push((EdgeUse { edge, sense }, directed(ends, sense)));
            }
            loops.extend(joined_up(open)?);
            let new = builder
                .add_face(geometry.surface.clone(), geometry.sense, loops, t)
                .ok()?;
            if geometry.window.is_some() {
                builder.set_face_window(new, geometry.window).ok()?;
            }
            if !geometry.outer.is_empty() && !altered {
                builder.set_face_outer(new, geometry.outer.clone()).ok()?;
            }
            for pcurve in &geometry.pcurves {
                if let (true, Some(edges)) = (whole.contains(&pcurve.edge), kept.get(&pcurve.edge))
                {
                    let (curve, range, sense) = (pcurve.curve.clone(), pcurve.range, pcurve.sense);
                    builder
                        .add_face_pcurve_with_sense(new, edges[0].0, curve, range, sense)
                        .ok()?;
                }
            }
            tolerances.push((new, geometry.tolerance));
            faces.push(Some(new));
        }
        let mut bands = Vec::with_capacity(self.laid.len());
        for (k, laid) in self.laid.iter().enumerate() {
            let use_ = |run: Run, sense| EdgeUse { edge: run.0, sense };
            let uses = vec![
                use_(sections[k], Sense::Forward),
                use_(rails[k][1], Sense::Forward),
                use_(sections[k + 1], Sense::Reversed),
                use_(rails[k][0], Sense::Reversed),
            ];
            let band = builder.add_face(laid.surface.clone(), laid.sense, vec![Loop { uses }], t);
            bands.push(band.ok()?);
        }
        close(
            &mut builder,
            body,
            &faces,
            &[(self.step.sides[0], &bands)],
            t,
        )
        .ok()?;
        let mut result = builder.build();
        for (face, tolerance) in tolerances {
            let _ = result.set_face_tolerance(face, tolerance);
        }
        Some(result)
    }
}

fn directed([from, to]: [VertexId; 2], sense: Sense) -> [VertexId; 2] {
    if sense.is_forward() {
        [from, to]
    } else {
        [to, from]
    }
}

/// Loops of edges that each start where another ends. `None` where more than
/// one starts at a vertex, or none does.
fn joined_up(mut open: Vec<(EdgeUse, [VertexId; 2])>) -> Option<Vec<Loop>> {
    let starts: BTreeSet<VertexId> = open.iter().map(|(_, ends)| ends[0]).collect();
    if starts.len() != open.len() {
        return None;
    }
    let mut loops = Vec::new();
    while !open.is_empty() {
        let (first, [start, mut at]) = open.remove(0);
        let mut uses = vec![first];
        while at != start {
            let next = open.iter().position(|(_, ends)| ends[0] == at)?;
            let (use_, ends) = open.remove(next);
            uses.push(use_);
            at = ends[1];
        }
        loops.push(Loop { uses });
    }
    Some(loops)
}
