//! Where nothing else answers: a torus whose seams run into its own holes gets
//! them moved to where they meet none.

use super::balls::{Ball, joints};
use super::seams::{Moved, rings};
use super::*;
use std::f64::consts::TAU;

/// The least gap between the holes, in radians, that a seam is put in. Points
/// stand for the edges between them.
const ROOM: f64 = 0.2;

/// The solid with every torus beside `edges` whose seams run into its
/// holes, or close by them, seamed elsewhere, and where its edges went. `None` where there is none.
pub(in crate::blend) fn seams_aside(
    body: &Body,
    edges: &[EdgeId],
    t: &Tolerances,
) -> Option<Moved> {
    let beside = |face: &FaceId| {
        let loops = body.topo().face_loops(*face).unwrap_or(&[]);
        let mut uses = loops.iter().flat_map(|loop_| &loop_.uses);
        uses.any(|use_| edges.contains(&use_.edge))
    };
    let faces = (0..body.topo().len_faces() as u32).map(FaceId);
    let turned = faces.filter(beside).find_map(|face| of(body, face, t))?;
    turned.made(body, t).ok()
}

fn of(body: &Body, face: FaceId, t: &Tolerances) -> Option<Ball> {
    let Surface::Torus(torus) = &body.face(face).ok()?.surface else {
        return None;
    };
    if torus.minor_radius() >= torus.major_radius() {
        return None;
    }
    let loops = body.topo().face_loops(face)?;
    let uses = || loops.iter().flat_map(|loop_| &loop_.uses);
    let mut seen = BTreeSet::new();
    let old: BTreeSet<EdgeId> = uses()
        .filter(|use_| !seen.insert(use_.edge))
        .map(|use_| use_.edge)
        .collect();
    let left = uses().filter(|use_| !old.contains(&use_.edge)).copied();
    let rings = rings(body, left.collect())?;

    let mut taken = [Vec::new(), Vec::new()];
    let mut forward = None;
    for ring in &rings {
        let path = path(body, &Surface::Torus(torus.clone()), ring)?;
        let (first, last) = (path.first()?, path.last()?);
        // One that runs round the torus leaves no place for both seams.
        if (0..2).any(|k| (first[k] - last[k]).abs() > 0.5) {
            return None;
        }
        let area: f64 = path
            .windows(2)
            .map(|w| w[0][0] * w[1][1] - w[1][0] * w[0][1])
            .sum();
        if *forward.get_or_insert(area < 0.0) != (area < 0.0) {
            return None;
        }
        for (taken, k) in taken.iter_mut().zip(0..) {
            taken.extend(path.iter().map(|at: &[f64; 2]| at[k].rem_euclid(TAU)));
        }
    }
    let [Some((around, room)), Some((across, depth))] = [0, 1].map(|k| widest(&taken[k])) else {
        return None;
    };
    // How far a seam along either parameter stands off the holes now.
    let surface = Surface::Torus(torus.clone());
    let mut stands = [f64::INFINITY; 2];
    for &edge in &old {
        let way = [EdgeUse {
            edge,
            sense: Sense::Forward,
        }];
        let seam = path(body, &surface, &way)?;
        let spread = |k: usize| (seam[0][k] - seam[seam.len() / 2][k]).abs();
        let k = usize::from(spread(0) > spread(1));
        let off = taken[k].iter().map(|at| {
            let gap = (at - seam[0][k]).rem_euclid(TAU);
            gap.min(TAU - gap)
        });
        stands[k] = off.fold(stands[k], f64::min);
    }
    if stands[0] >= 0.45 * room && stands[1] >= 0.45 * depth {
        return None;
    }
    let turn =
        nalgebra::Rotation3::from_axis_angle(&nalgebra::Unit::new_normalize(torus.z_dir()), around);
    let torus = ocad_geom::Torus::try_new(
        torus.center(),
        turn * torus.x_dir(),
        turn * torus.y_dir(),
        torus.z_dir(),
        torus.major_radius(),
        torus.minor_radius(),
    )
    .ok()?;
    let joints = joints(body, &rings, &old, t)?;
    Some(Ball {
        face,
        surface: Surface::Torus(torus),
        across,
        forward: forward?,
        rings,
        old,
        joints,
    })
}

/// The ring's points in the torus's parameters, each on the branch nearest
/// the last, and the first again.
fn path(body: &Body, surface: &Surface, ring: &[EdgeUse]) -> Option<Vec<[f64; 2]>> {
    let mut path: Vec<[f64; 2]> = Vec::new();
    for use_ in ring {
        let mut points = setbacks::edge_points(body, use_.edge).ok()?;
        if !use_.sense.is_forward() {
            points.reverse();
        }
        for p in points {
            let (u, v) = ocad_topoalgo::surface_to_uv(surface, p).ok()?;
            let near = |at: f64, last: f64| at + ((last - at) / TAU).round() * TAU;
            path.push(match path.last() {
                Some(last) => [near(u, last[0]), near(v, last[1])],
                None => [u, v],
            });
        }
    }
    Some(path)
}

/// The middle of the widest gap between angles in [0, TAU), and its width.
fn widest(taken: &[f64]) -> Option<(f64, f64)> {
    let mut taken = taken.to_vec();
    taken.sort_by(f64::total_cmp);
    let first = *taken.first()?;
    let next = taken.iter().skip(1).copied().chain([first + TAU]);
    let gaps = taken.iter().zip(next).map(|(&a, b)| (b - a, 0.5 * (a + b)));
    let (room, middle) = gaps.max_by(|a, b| a.0.total_cmp(&b.0))?;
    (room >= ROOM).then_some((middle, room))
}

/// The loop round the whole torus, along both seams and back.
pub(super) fn skin(
    torus: &ocad_geom::Torus,
    across: f64,
    builder: &mut BodyBuilder,
    t: &Tolerances,
) -> Result<Vec<EdgeUse>, BlendError> {
    use ocad_math::deterministic::{cos, sin};
    let (center, out, up) = (torus.center(), torus.x_dir(), torus.z_dir());
    let (major, minor) = (torus.major_radius(), torus.minor_radius());
    let corner = builder.add_vertex(torus.point(0.0, across));
    let round = Circle3::try_new(
        center + up * (minor * sin(across)),
        out,
        torus.y_dir(),
        major + minor * cos(across),
    );
    let tube = Circle3::try_new(center + out * major, out, up, minor);
    let mut lay = |circle: Result<Circle3, _>, from: f64| {
        let circle =
            circle.map_err(|_| BlendError::Degenerate("a torus without a seam".to_string()))?;
        builder
            .add_edge(
                Curve3::Circle(circle),
                (from, from + TAU),
                corner,
                corner,
                t,
            )
            .map_err(map_build_error)
    };
    let (round, tube) = (lay(round, 0.0)?, lay(tube, across)?);
    let way = |edge, sense| EdgeUse { edge, sense };
    Ok(vec![
        way(round, Sense::Forward),
        way(tube, Sense::Forward),
        way(round, Sense::Reversed),
        way(tube, Sense::Reversed),
    ])
}
