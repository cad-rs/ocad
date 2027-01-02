//! Before the stages: a ball whose seam or pole stands where a blend may
//! run gets its poles and seam turned away from its loops.

use super::assemble::{close, head, tail};
use super::seams::{Moved, rings};
use super::*;
use ocad_math::deterministic;

/// The sine of the least angle a ball's loops stand off its seam and its poles.
const CLEAR: f64 = 0.26;
/// The same where no frame does better, as round a hole as wide as the ball.
const LEAST: f64 = 0.05;

/// A ball or a torus with loops, and the frame that keeps its seam and its poles clear of
/// them.
pub(super) struct Ball {
    pub(super) face: FaceId,
    pub(super) surface: Surface,
    /// Where on a torus's tube the seam round its axis runs.
    pub(super) across: f64,
    /// Whether the loops run round the holes as the surface's normal has it.
    pub(super) forward: bool,
    pub(super) rings: Vec<Vec<EdgeUse>>,
    /// The seam and the poles' edges.
    pub(super) old: BTreeSet<EdgeId>,
    pub(super) joints: Vec<Joint>,
}

/// Two pieces of one circle that only the old seam kept apart.
pub(super) struct Joint {
    kept: EdgeId,
    gone: EdgeId,
    range: (f64, f64),
    ends: [VertexId; 2],
}

impl Ball {
    pub(super) fn of(body: &Body, face: FaceId, t: &Tolerances) -> Option<Ball> {
        let topo = body.topo();
        let Surface::Sphere(sphere) = &body.face(face).ok()?.surface else {
            return None;
        };
        let uses = || {
            topo.face_loops(face)
                .into_iter()
                .flatten()
                .flat_map(|l| &l.uses)
        };
        let mut old = BTreeSet::new();
        let mut seen = BTreeSet::new();
        for use_ in uses() {
            if !seen.insert(use_.edge) || body.edge(use_.edge).ok()?.degenerated {
                old.insert(use_.edge);
            }
        }
        let left = uses().filter(|use_| !old.contains(&use_.edge)).copied();
        let rings = rings(body, left.collect())?;
        // A whole circle has constructions of its own, made for its axis.
        if !rings.iter().any(|ring| ring.len() > 1) {
            return None;
        }

        let center = sphere.center();
        let mut paths = Vec::with_capacity(rings.len());
        for ring in &rings {
            let mut path = Vec::new();
            for use_ in ring {
                let mut points = setbacks::edge_points(body, use_.edge).ok()?;
                let from = body.point(tail(body, use_)?).ok()?;
                let (first, last) = (points.first()?, points.last()?);
                if (first - from).norm() > (last - from).norm() {
                    points.reverse();
                }
                path.extend(points.into_iter().map(|p| (p - center) / sphere.radius()));
            }
            paths.push(path);
        }
        let clearance = |frame: [Vector3<f64>; 2]| {
            let off = paths.iter().flatten().map(|p| off_seam(p, frame));
            off.fold(f64::INFINITY, f64::min)
        };
        let now = clearance([sphere.x_dir(), sphere.z_dir()]);
        if now > CLEAR {
            return None;
        }
        let circulation = |path: &Vec<Vector3<f64>>| -> Option<f64> {
            let middle = path.iter().sum::<Vector3<f64>>().try_normalize(1.0e-6)?;
            let next = path.iter().cycle().skip(1);
            Some(
                path.iter()
                    .zip(next)
                    .map(|(p, q)| p.cross(q).dot(&middle))
                    .sum(),
            )
        };
        let forward = circulation(&paths[0])? < 0.0;
        for path in &paths {
            if (circulation(path)? < 0.0) != forward {
                return None;
            }
        }
        let [seam, up] = behind(&paths)
            .filter(|&frame| clearance(frame) > CLEAR)
            .or_else(|| {
                let best = frames().max_by(|&a, &b| clearance(a).total_cmp(&clearance(b)));
                best.filter(|&frame| clearance(frame) > LEAST.max(1.5 * now))
            })?;
        let sphere =
            ocad_geom::Sphere::try_new(center, seam, up.cross(&seam), up, sphere.radius()).ok()?;
        let joints = joints(body, &rings, &old, t)?;
        Some(Ball {
            face,
            surface: Surface::Sphere(sphere),
            across: 0.0,
            forward,
            rings,
            old,
            joints,
        })
    }

    pub(super) fn made(&self, body: &Body, t: &Tolerances) -> Result<Moved, BlendError> {
        let topo = body.topo();
        let gone: BTreeMap<EdgeId, EdgeId> = self.joints.iter().map(|j| (j.gone, j.kept)).collect();
        let mut builder = BodyBuilder::new();
        let mut held = BTreeSet::new();
        for edge in (0..topo.len_edges() as u32).map(EdgeId) {
            if self.old.contains(&edge) || gone.contains_key(&edge) {
                continue;
            }
            match self.joints.iter().find(|j| j.kept == edge) {
                Some(joint) => held.extend(joint.ends),
                None => held.extend(topo.edge_start(edge).into_iter().chain(topo.edge_end(edge))),
            }
        }
        let mut vertices = BTreeMap::new();
        for vertex in held {
            let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
            let tolerance = body.vertex_tolerance(vertex).unwrap_or(t.linear);
            vertices.insert(vertex, builder.add_vertex_with_tolerance(point, tolerance));
        }
        let mut map = BTreeMap::new();
        for edge in (0..topo.len_edges() as u32).map(EdgeId) {
            if self.old.contains(&edge) || gone.contains_key(&edge) {
                continue;
            }
            let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
            let (range, ends) = match self.joints.iter().find(|j| j.kept == edge) {
                Some(joint) => (joint.range, joint.ends),
                None => {
                    let start = topo.edge_start(edge).ok_or(BlendError::Missing)?;
                    let end = topo.edge_end(edge).ok_or(BlendError::Missing)?;
                    (geometry.range, [start, end])
                }
            };
            let [start, end] = ends.map(|vertex| vertices[&vertex]);
            let added = if geometry.degenerated {
                builder.add_degenerated_edge(start, t)
            } else {
                let curve = geometry.curve.clone();
                builder.add_edge_unchecked(curve, range, start, end, geometry.tolerance)
            };
            map.insert(edge, added.map_err(map_build_error)?);
        }
        let mut uses = match &self.surface {
            Surface::Sphere(sphere) => skin(sphere, &mut builder, t),
            Surface::Torus(torus) => super::tori::skin(torus, self.across, &mut builder, t),
            _ => Err(BlendError::Missing),
        }?;
        if !self.forward {
            uses.reverse();
            for use_ in &mut uses {
                use_.sense = use_.sense.flipped();
            }
        }
        let skin = Loop { uses };

        let renamed = |uses: &[EdgeUse]| -> Result<Loop, BlendError> {
            let uses = uses.iter().filter(|use_| !gone.contains_key(&use_.edge));
            let uses = uses.map(|use_| {
                let edge = *map.get(&use_.edge).ok_or(BlendError::Missing)?;
                Ok(EdgeUse { edge, ..*use_ })
            });
            Ok(Loop {
                uses: uses.collect::<Result<_, BlendError>>()?,
            })
        };
        let mut faces = Vec::with_capacity(topo.len_faces());
        for face in (0..topo.len_faces() as u32).map(FaceId) {
            let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
            if face == self.face {
                let holes = self.rings.iter().map(|ring| renamed(ring));
                let loops = std::iter::once(Ok(skin.clone())).chain(holes);
                let loops = loops.collect::<Result<Vec<_>, _>>()?;
                let added = builder.add_face(self.surface.clone(), geometry.sense, loops, t);
                faces.push(added.map_err(map_build_error)?);
                continue;
            }
            let loops = topo.face_loops(face).ok_or(BlendError::Missing)?;
            let loops = loops.iter().map(|loop_| renamed(&loop_.uses));
            let loops = loops.collect::<Result<Vec<_>, _>>()?;
            let added = builder
                .add_face(geometry.surface.clone(), geometry.sense, loops, t)
                .map_err(map_build_error)?;
            builder
                .set_face_window(added, geometry.window)
                .map_err(map_build_error)?;
            builder
                .set_face_outer(added, geometry.outer.clone())
                .map_err(map_build_error)?;
            let whole = |edge: EdgeId| self.joints.iter().all(|j| j.kept != edge && j.gone != edge);
            for pcurve in geometry.pcurves.iter().filter(|p| whole(p.edge)) {
                let edge = *map.get(&pcurve.edge).ok_or(BlendError::Missing)?;
                let (curve, range) = (pcurve.curve.clone(), pcurve.range);
                builder
                    .add_face_pcurve_with_sense(added, edge, curve, range, pcurve.sense)
                    .map_err(map_build_error)?;
            }
            faces.push(added);
        }
        close(&mut builder, body, &faces, &[], t)?;
        let mut result = builder.build();
        for (index, &face) in faces.iter().enumerate() {
            let old = body
                .face(FaceId(index as u32))
                .map_err(|_| BlendError::Missing)?;
            let _ = result.set_face_tolerance(face, old.tolerance);
        }
        for (&from, to) in &gone {
            map.insert(from, map[to]);
        }
        Ok((result, map))
    }
}

/// The loop round the whole ball, out along the seam and back.
fn skin(
    sphere: &ocad_geom::Sphere,
    builder: &mut BodyBuilder,
    t: &Tolerances,
) -> Result<Vec<EdgeUse>, BlendError> {
    use std::f64::consts::PI;
    let (center, radius) = (sphere.center(), sphere.radius());
    let up = sphere.z_dir();
    let north = builder.add_vertex(center + up * radius);
    let south = builder.add_vertex(center - up * radius);
    let meridian = Circle3::try_new(center, sphere.x_dir(), up, radius)
        .map_err(|_| BlendError::Degenerate("a ball without a seam".to_string()))?;
    let top = builder
        .add_degenerated_edge(north, t)
        .map_err(map_build_error)?;
    let seam = builder
        .add_edge(
            Curve3::Circle(meridian),
            (1.5 * PI, 2.5 * PI),
            south,
            north,
            t,
        )
        .map_err(map_build_error)?;
    let bottom = builder
        .add_degenerated_edge(south, t)
        .map_err(map_build_error)?;
    let way = |edge, sense| EdgeUse { edge, sense };
    Ok(vec![
        way(top, Sense::Reversed),
        way(seam, Sense::Reversed),
        way(bottom, Sense::Forward),
        way(seam, Sense::Forward),
    ])
}

/// The sine of the angle from a direction to the seam that runs from one pole
/// to the other through `seam`.
fn off_seam(p: &Vector3<f64>, [seam, up]: [Vector3<f64>; 2]) -> f64 {
    if p.dot(&seam) >= 0.0 {
        p.dot(&seam.cross(&up)).abs()
    } else {
        (1.0 - p.dot(&up).powi(2)).max(0.0).sqrt()
    }
}

/// The seam opposite the middle of all the loops.
fn behind(paths: &[Vec<Vector3<f64>>]) -> Option<[Vector3<f64>; 2]> {
    let middle = paths
        .iter()
        .flatten()
        .sum::<Vector3<f64>>()
        .try_normalize(1.0e-6)?;
    let up = [Vector3::x(), Vector3::y(), Vector3::z()]
        .into_iter()
        .min_by(|a, b| a.dot(&middle).abs().total_cmp(&b.dot(&middle).abs()))?;
    let up = (up - middle * up.dot(&middle)).try_normalize(1.0e-6)?;
    Some([-middle, up])
}

/// Frames all round: the axes' own directions first, then a spiral of poles
/// with a turn of seams about each.
fn frames() -> impl Iterator<Item = [Vector3<f64>; 2]> {
    /// The turn between neighbours of a golden spiral, radians.
    const GOLDEN: f64 = 2.399_963_229_728_653;
    const POLES: usize = 64;
    const SEAMS: usize = 16;
    let axes = [Vector3::z(), Vector3::y(), Vector3::x()];
    let spiral = (0..POLES).map(|k| {
        let height = (k as f64 + 0.5) / POLES as f64;
        let around = (1.0 - height * height).sqrt();
        let turn = GOLDEN * k as f64;
        Vector3::new(
            around * deterministic::cos(turn),
            around * deterministic::sin(turn),
            height,
        )
    });
    axes.into_iter().chain(spiral).flat_map(|up| {
        let across = if up.x.abs() < 0.9 {
            Vector3::x()
        } else {
            Vector3::y()
        };
        let x = (across - up * up.dot(&across)).normalize();
        let y = up.cross(&x);
        (0..SEAMS).map(move |k| {
            let turn = std::f64::consts::TAU * k as f64 / SEAMS as f64;
            [
                x * deterministic::cos(turn) + y * deterministic::sin(turn),
                up,
            ]
        })
    })
}

/// The places where the old seam alone parts a circle in two. `None` where
/// its end cannot be taken away.
pub(super) fn joints(
    body: &Body,
    rings: &[Vec<EdgeUse>],
    old: &BTreeSet<EdgeId>,
    t: &Tolerances,
) -> Option<Vec<Joint>> {
    let topo = body.topo();
    let mut joints: Vec<Joint> = Vec::new();
    for ring in rings {
        for (k, use_) in ring.iter().enumerate() {
            let next = ring[(k + 1) % ring.len()];
            let at = head(body, use_)?;
            let around = topo.vertex_edges(at)?;
            let others = around.iter().filter(|edge| !old.contains(edge)).count();
            if others != 2 || others == around.len() || ring.len() < 3 {
                continue;
            }
            let (a, b) = (body.edge(use_.edge).ok()?, body.edge(next.edge).ok()?);
            let (Curve3::Circle(one), Curve3::Circle(two)) = (&a.curve, &b.curve) else {
                continue;
            };
            let near = 10.0 * match_tol(t, scale_of(body));
            if (one.center() - two.center()).norm() > near
                || (one.radius() - two.radius()).abs() > near
                || one.normal().cross(&two.normal()).norm() > 1.0e-7
            {
                continue;
            }
            let taken = |edge| joints.iter().any(|j| j.kept == edge || j.gone == edge);
            if taken(use_.edge) || taken(next.edge) {
                return None;
            }
            let more = (b.range.1 - b.range.0).abs();
            let far = head(body, &next)?;
            let (range, ends) = if use_.sense.is_forward() {
                (
                    (a.range.0, a.range.1 + more),
                    [topo.edge_start(use_.edge)?, far],
                )
            } else {
                (
                    (a.range.0 - more, a.range.1),
                    [far, topo.edge_end(use_.edge)?],
                )
            };
            joints.push(Joint {
                kept: use_.edge,
                gone: next.edge,
                range,
                ends,
            });
        }
    }
    Some(joints)
}
