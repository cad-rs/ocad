//! Before the stages: a turned wall whose seam runs into one of its own holes
//! gets it moved to where nothing is in its way.

use super::assemble::{close, head, tail};
use super::*;

/// A solid with seams moved, and where the edges of the first one went.
pub(super) type Moved = (Body, BTreeMap<EdgeId, EdgeId>);

/// The solid with the broken seams beside `edges` made whole somewhere else,
/// and where its edges went. `None` where there is none, or it cannot move.
pub(in crate::blend) fn reseamed(
    body: &Body,
    edges: &[EdgeId],
    t: &Tolerances,
) -> Result<Option<Moved>, BlendError> {
    let mut moved: Option<Moved> = None;
    for face in (0..body.topo().len_faces() as u32).map(FaceId) {
        let now = moved.as_ref().map_or(body, |(body, _)| body);
        let to = |edge: &EdgeId| match &moved {
            Some((_, map)) => map.get(edge).copied(),
            None => Some(*edge),
        };
        let loops = now.topo().face_loops(face).ok_or(BlendError::Missing)?;
        let beside = edges.iter().filter_map(to).any(|edge| {
            let mut uses = loops.iter().flat_map(|loop_| &loop_.uses);
            uses.any(|use_| use_.edge == edge)
        });
        if !beside {
            continue;
        }
        let (next, map) = if let Some(turn) = Turn::of(now, face, t) {
            turn.made(now, t)?
        } else if let Some(ball) = balls::Ball::of(now, face, t) {
            ball.made(now, t)?
        } else {
            continue;
        };
        let map = match &moved {
            Some((_, first)) => first
                .iter()
                .filter_map(|(&from, middle)| Some((from, *map.get(middle)?)))
                .collect(),
            None => map,
        };
        moved = Some((next, map));
    }
    Ok(moved)
}

/// The closed rings the uses make up. `None` where they branch or stay open.
pub(super) fn rings(body: &Body, mut left: Vec<EdgeUse>) -> Option<Vec<Vec<EdgeUse>>> {
    let mut rings = Vec::new();
    while let Some(first) = left.pop() {
        let (start, mut at) = (tail(body, &first)?, head(body, &first)?);
        let mut uses = vec![first];
        while at != start {
            let mut next = (0..left.len()).filter(|&k| tail(body, &left[k]) == Some(at));
            let (Some(k), None) = (next.next(), next.next()) else {
                return None;
            };
            let use_ = left.remove(k);
            at = head(body, &use_)?;
            uses.push(use_);
        }
        rings.push(uses);
    }
    Some(rings)
}

/// A wall between two whole circles about its axis, and the turn that takes
/// its seam clear of its other loops.
struct Turn {
    face: FaceId,
    motion: ocad_math::Rigid3,
    seams: BTreeSet<EdgeId>,
    ends: [EdgeUse; 2],
    corners: [VertexId; 2],
    holes: Vec<Loop>,
}

impl Turn {
    fn of(body: &Body, face: FaceId, t: &Tolerances) -> Option<Turn> {
        let topo = body.topo();
        let (origin, axis) = match &body.face(face).ok()?.surface {
            Surface::Cylinder(wall) => (wall.origin(), wall.axis()),
            Surface::Cone(wall) => (wall.apex(), wall.axis()),
            Surface::Revolution(wall) => (wall.origin, wall.dir),
            _ => return None,
        };
        let axis = axis.try_normalize(1.0e-12)?;
        let loops = topo.face_loops(face)?;
        let mut count: BTreeMap<EdgeId, usize> = BTreeMap::new();
        for use_ in loops.iter().flat_map(|loop_| &loop_.uses) {
            *count.entry(use_.edge).or_default() += 1;
        }
        let seams: BTreeSet<EdgeId> = count
            .into_iter()
            .filter(|&(_, uses)| uses == 2)
            .map(|(edge, _)| edge)
            .collect();
        if seams.len() < 2 {
            return None;
        }

        // The loops the seam does not join up.
        let left = loops
            .iter()
            .flat_map(|loop_| loop_.uses.iter().copied())
            .filter(|use_| !seams.contains(&use_.edge))
            .collect();
        let rings = rings(body, left)?;

        let whole = |uses: &[EdgeUse]| {
            let &[EdgeUse { edge, .. }] = uses else {
                return false;
            };
            let Ok(geometry) = body.edge(edge) else {
                return false;
            };
            matches!(&geometry.curve, Curve3::Circle(circle)
                if circle.normal().cross(&axis).norm() <= t.angular.max(1.0e-9)
                    && axis.cross(&(circle.center() - origin)).norm() <= match_tol(t, 1.0))
        };
        let (ends, holes): (Vec<_>, Vec<_>) = rings.into_iter().partition(|uses| whole(uses));
        let ends = <[Vec<EdgeUse>; 2]>::try_from(ends)
            .ok()?
            .map(|uses| uses[0]);
        // Nothing else may hold an end circle's vertex where it is.
        let mut corners = [VertexId(0); 2];
        for (corner, end) in corners.iter_mut().zip(&ends) {
            *corner = topo.edge_start(end.edge)?;
            let held = |edge: &EdgeId| *edge != end.edge && !seams.contains(edge);
            if topo.vertex_edges(*corner)?.iter().any(held) {
                return None;
            }
        }

        let azimuth = {
            let foot = |p: Point3<f64>| (p - origin) - axis * (p - origin).dot(&axis);
            let zero = foot(body.point(corners[0]).ok()?).try_normalize(1.0e-12)?;
            let side = axis.cross(&zero);
            move |p: Point3<f64>| foot(p).dot(&side).atan2(foot(p).dot(&zero))
        };
        let mut taken = Vec::new();
        for use_ in holes.iter().flatten() {
            let points = setbacks::edge_points(body, use_.edge).ok()?;
            taken.extend(points.into_iter().map(&azimuth));
        }
        taken.sort_by(f64::total_cmp);
        let gaps = (0..taken.len()).map(|k| {
            let next = match taken.get(k + 1) {
                Some(&next) => next,
                None => taken[0] + std::f64::consts::TAU,
            };
            (next - taken[k], 0.5 * (next + taken[k]))
        });
        let (room, angle) = gaps.max_by(|a, b| a.0.total_cmp(&b.0))?;
        // The points stand for the curves between them.
        if room < 0.2 {
            return None;
        }
        let turn =
            nalgebra::Rotation3::from_axis_angle(&nalgebra::Unit::new_normalize(axis), angle);
        let shift = origin.coords - turn * origin.coords;
        Some(Turn {
            face,
            motion: ocad_math::Rigid3::new(turn.into_inner(), shift),
            seams,
            ends,
            corners,
            holes: holes.into_iter().map(|uses| Loop { uses }).collect(),
        })
    }

    fn made(&self, body: &Body, t: &Tolerances) -> Result<Moved, BlendError> {
        let mut builder = BodyBuilder::new();
        for vertex in (0..body.topo().len_vertices() as u32).map(VertexId) {
            let point = body.point(vertex).map_err(|_| BlendError::Missing)?;
            let point = if self.corners.contains(&vertex) {
                self.motion.apply_point(point)
            } else {
                point
            };
            let tolerance = body.vertex_tolerance(vertex).unwrap_or(t.linear);
            builder.add_vertex_with_tolerance(point, tolerance);
        }
        let turns = |edge: EdgeId| self.ends.iter().any(|end| end.edge == edge);
        let mut map = BTreeMap::new();
        for edge in (0..body.topo().len_edges() as u32).map(EdgeId) {
            if self.seams.contains(&edge) {
                continue;
            }
            let geometry = body.edge(edge).map_err(|_| BlendError::Missing)?;
            let start = body.topo().edge_start(edge).ok_or(BlendError::Missing)?;
            let end = body.topo().edge_end(edge).ok_or(BlendError::Missing)?;
            let added = if geometry.degenerated {
                builder.add_degenerated_edge(start, t)
            } else {
                let curve = if turns(edge) {
                    geometry.curve.transformed(&self.motion)
                } else {
                    geometry.curve.clone()
                };
                builder.add_edge_unchecked(curve, geometry.range, start, end, geometry.tolerance)
            };
            map.insert(edge, added.map_err(map_build_error)?);
        }
        let (seam, up) = self.seam(&mut builder, body, t)?;

        let mut faces = Vec::with_capacity(body.topo().len_faces());
        for face in (0..body.topo().len_faces() as u32).map(FaceId) {
            let geometry = body.face(face).map_err(|_| BlendError::Missing)?;
            let renamed = |loop_: &Loop| {
                let uses = loop_.uses.iter().map(|use_| {
                    let edge = *map.get(&use_.edge)?;
                    Some(EdgeUse { edge, ..*use_ })
                });
                Some(Loop {
                    uses: uses.collect::<Option<_>>()?,
                })
            };
            let own = face == self.face;
            let loops: Option<Vec<Loop>> = if own {
                let [a, b] = self.ends.map(|end| {
                    Some(EdgeUse {
                        edge: *map.get(&end.edge)?,
                        ..end
                    })
                });
                a.zip(b).and_then(|(a, b)| {
                    let way = |sense| EdgeUse { edge: seam, sense };
                    let round = Loop {
                        uses: vec![a, way(up), b, way(up.flipped())],
                    };
                    let holes = self.holes.iter().map(renamed);
                    std::iter::once(Some(round)).chain(holes).collect()
                })
            } else {
                let loops = body.topo().face_loops(face).ok_or(BlendError::Missing)?;
                loops.iter().map(renamed).collect()
            };
            let loops = loops.ok_or(BlendError::Missing)?;
            let surface = if own {
                geometry.surface.transformed(&self.motion)
            } else {
                geometry.surface.clone()
            };
            let added = builder
                .add_face(surface, geometry.sense, loops, t)
                .map_err(map_build_error)?;
            if !own {
                builder
                    .set_face_window(added, geometry.window)
                    .map_err(map_build_error)?;
                builder
                    .set_face_outer(added, geometry.outer.clone())
                    .map_err(map_build_error)?;
                for pcurve in geometry.pcurves.iter().filter(|p| !turns(p.edge)) {
                    builder
                        .add_face_pcurve_with_sense(
                            added,
                            map[&pcurve.edge],
                            pcurve.curve.clone(),
                            pcurve.range,
                            pcurve.sense,
                        )
                        .map_err(map_build_error)?;
                }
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
        Ok((result, map))
    }

    /// The one seam between the ends' vertices, and its sense from the first
    /// to the second.
    fn seam(
        &self,
        builder: &mut BodyBuilder,
        body: &Body,
        t: &Tolerances,
    ) -> Result<(EdgeId, Sense), BlendError> {
        let failed = || BlendError::Degenerate("a seam that cannot be moved".to_string());
        let old = self.seams.first().ok_or_else(failed)?;
        let old = body.edge(*old).map_err(|_| BlendError::Missing)?;
        let mut at = [0.0; 2];
        for (at, &corner) in at.iter_mut().zip(&self.corners) {
            let point = body.point(corner).map_err(|_| BlendError::Missing)?;
            let far = 2.0 * scale_of(body);
            let within = match &old.curve {
                Curve3::Line(_) => (old.range.0 - far, old.range.1 + far),
                Curve3::Spline(spline) => spline.domain(),
                _ => return Err(failed()),
            };
            let (place, off) = ocad_geom::project::curve_closest_point(&old.curve, within, point)
                .map_err(|_| failed())?;
            if off > 10.0 * match_tol(t, 1.0) {
                return Err(failed());
            }
            *at = place;
        }
        let curve = old.curve.transformed(&self.motion);
        let (sense, [a, b]) = if at[0] < at[1] {
            (Sense::Forward, [0, 1])
        } else {
            (Sense::Reversed, [1, 0])
        };
        let (range, ends) = ((at[a], at[b]), [self.corners[a], self.corners[b]]);
        let seam = builder
            .add_edge_unchecked(curve, range, ends[0], ends[1], old.tolerance)
            .map_err(map_build_error)?;
        Ok((seam, sense))
    }
}
