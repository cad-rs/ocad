//! Planar faces of two operands that lie on each other but for a hair, put on
//! one plane before the operands are combined.

use std::collections::BTreeMap;

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Surface};
use ocad_geom::Plane;
use ocad_math::Tolerances;
use ocad_topo::FaceId;

/// Faces this near everywhere are one: their two planes cross, if at all, in
/// lines no edge between them can be told from.
const HAIR: f64 = 1.0e-6;

/// Planes this near are one already.
const SAME: f64 = 1.0e-13;

/// `b` with each planar face that lies within a hair of a face of `a` put on
/// that face's plane, and the faces round it run on to it. `None` where there
/// is no such face, or `b` would not keep its faces and edges.
pub(crate) fn settled_on(b: &Body, a: &Body, t: &Tolerances) -> Option<Body> {
    let targets: Vec<(&Plane, Vec<Point3<f64>>)> = planes(a)
        .map(|(face, plane)| (plane, corners(a, face)))
        .collect();
    let mut anew = BTreeMap::new();
    for (face, plane) in planes(b) {
        let own = corners(b, face);
        let Some((target, away)) = targets
            .iter()
            .filter(|(other, theirs)| {
                plane.normal().cross(&other.normal()).norm() <= 1.0e-2 && near(&own, theirs)
            })
            .map(|(other, _)| (*other, farthest(other, &own)))
            .min_by(|x, y| x.1.total_cmp(&y.1))
        else {
            continue;
        };
        if away > SAME && away <= HAIR {
            anew.insert(face, Surface::Plane(laid_on(plane, target)?));
        }
    }
    if anew.is_empty() {
        return None;
    }
    crate::reshape::put_on(b, &anew, t).ok()
}

fn planes(body: &Body) -> impl Iterator<Item = (FaceId, &Plane)> {
    (0..body.topo().len_faces() as u32)
        .map(FaceId)
        .filter_map(|face| match &body.face(face).ok()?.surface {
            Surface::Plane(plane) => Some((face, plane)),
            _ => None,
        })
}

/// Points along the edges of a face: a plane's distance from a planar face is
/// greatest on its boundary.
fn corners(body: &Body, face: FaceId) -> Vec<Point3<f64>> {
    let loops = body.topo().face_loops(face).into_iter().flatten();
    loops
        .flat_map(|l| l.uses.iter())
        .filter_map(|use_| body.edge(use_.edge).ok())
        .flat_map(|edge| {
            let (from, to) = edge.range;
            (0..=4).filter_map(move |k| {
                let s = f64::from(k) / 4.0;
                edge.curve.point(from + (to - from) * s).ok()
            })
        })
        .collect()
}

fn farthest(plane: &Plane, points: &[Point3<f64>]) -> f64 {
    points.iter().fold(0.0, |most: f64, p| {
        most.max((p - plane.origin()).dot(&plane.normal()).abs())
    })
}

/// Whether the boxes about two sets of points come within a hair.
fn near(a: &[Point3<f64>], b: &[Point3<f64>]) -> bool {
    let span = |points: &[Point3<f64>], k: usize| {
        points
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                (lo.min(p[k]), hi.max(p[k]))
            })
    };
    (0..3).all(|k| {
        let ((a0, a1), (b0, b1)) = (span(a, k), span(b, k));
        a0 <= b1 + HAIR && b0 <= a1 + HAIR
    })
}

/// The plane `target` with the frame of `plane`, as near as it goes.
fn laid_on(plane: &Plane, target: &Plane) -> Option<Plane> {
    let n: Vector3<f64> = target.normal();
    let origin = plane.origin() - n * (plane.origin() - target.origin()).dot(&n);
    let u = (plane.u_dir() - n * plane.u_dir().dot(&n)).try_normalize(0.5)?;
    let v = n.cross(&u);
    let v = if v.dot(&plane.v_dir()) < 0.0 { -v } else { v };
    Plane::try_new(origin, u, v).ok()
}
