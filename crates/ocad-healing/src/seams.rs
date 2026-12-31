//! Walls over a closed profile that the profile's own start cuts in two.
//!
//! A face over a closed spline cannot run past the spline's ends, so a wall
//! that goes over them without going all the way round comes as two faces.
//! Begun elsewhere, the spline carries both as one, and so does a cylinder
//! whose angles are.

use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;

use ocad_brep::{Body, Curve3, ExtrusionSurface, Surface};
use ocad_geom::Cylinder;
use ocad_topo::{EdgeId, FaceId};

/// Samples along an edge to find the part of the profile its face covers, and
/// the least part neither face may cover: more than lies between two samples.
const SAMPLES: usize = 64;
const CLEAR: f64 = 1.0 / 16.0;

/// The body with such pairs' profiles begun clear of both faces, and those
/// faces. `None` where there are none.
pub(crate) fn begun_elsewhere(body: &Body) -> Option<(Body, BTreeSet<FaceId>)> {
    let topo = body.topo();
    let mut users: BTreeMap<EdgeId, Vec<FaceId>> = BTreeMap::new();
    for face in (0..topo.len_faces() as u32).map(FaceId) {
        let surface = &body.face(face).ok()?.surface;
        if !matches!(surface, Surface::Extrusion(_) | Surface::Cylinder(_)) {
            continue;
        }
        for use_ in topo.iter_face_edge_uses(face) {
            users.entry(use_.edge).or_default().push(face);
        }
    }
    let mut result: Option<(Body, BTreeSet<FaceId>)> = None;
    for faces in users.values() {
        let &[a, b] = faces.as_slice() else {
            continue;
        };
        let done = |face| {
            result
                .as_ref()
                .is_some_and(|(_, faces): &(Body, BTreeSet<FaceId>)| faces.contains(face))
        };
        if a == b || done(&a) || done(&b) {
            continue;
        }
        let Some(surface) = joined(body, [a, b]) else {
            continue;
        };
        let (made, moved) = result.get_or_insert_with(|| (body.clone(), BTreeSet::new()));
        for face in [a, b] {
            made.set_face_surface(face, surface.clone()).ok()?;
            made.set_face_pcurves(face, Vec::new()).ok()?;
            moved.insert(face);
        }
    }
    result
}

/// The two faces' one surface with its profile begun where neither of them
/// is.
fn joined(body: &Body, faces: [FaceId; 2]) -> Option<Surface> {
    let [a, b] = faces.map(|face| body.face(face).ok());
    let (a, b) = (a?, b?);
    if a.surface != b.surface || a.sense != b.sense || a.window.is_some() || b.window.is_some() {
        return None;
    }
    let (lo, hi) = match &a.surface {
        Surface::Extrusion(wall) => match &wall.basis {
            Curve3::Spline(profile) => profile.domain(),
            _ => return None,
        },
        Surface::Cylinder(_) => (0.0, TAU),
        _ => return None,
    };
    let mut covered = vec![lo, hi];
    for face in faces {
        for use_ in body.topo().iter_face_edge_uses(face) {
            let edge = body.edge(use_.edge).ok()?;
            for k in 0..=SAMPLES {
                let part = k as f64 / SAMPLES as f64;
                let t = edge.range.0 + (edge.range.1 - edge.range.0) * part;
                let point = edge.curve.point(t).ok()?;
                covered.push(ocad_topoalgo::surface_to_uv(&a.surface, point).ok()?.0);
            }
        }
    }
    covered.sort_by(f64::total_cmp);
    let (from, to) = covered
        .windows(2)
        .map(|pair| (pair[0], pair[1]))
        .max_by(|x, y| (x.1 - x.0).total_cmp(&(y.1 - y.0)))?;
    if to - from <= CLEAR * (hi - lo) {
        return None;
    }
    let start = 0.5 * (from + to);
    match &a.surface {
        Surface::Extrusion(wall) => {
            let Curve3::Spline(profile) = &wall.basis else {
                return None;
            };
            Some(Surface::Extrusion(ExtrusionSurface {
                basis: Curve3::Spline(profile.restarted(start)?),
                dir: wall.dir,
            }))
        }
        Surface::Cylinder(wall) => {
            let x = wall.x_dir() * start.cos() + wall.y_dir() * start.sin();
            let y = wall.y_dir() * start.cos() - wall.x_dir() * start.sin();
            Cylinder::try_new(wall.origin(), wall.axis(), x, y, wall.radius())
                .ok()
                .map(Surface::Cylinder)
        }
        _ => None,
    }
}
