//! A flat face pushed until the faces round it merge or vanish.

use nalgebra::{Point2, Vector2};
use ocad_brep::{Body, Curve3, Surface};
use ocad_geom::{Curve2, Line2, Plane, TrimmedCurve2};
use ocad_healing::{HealingOptions, unify_planar_faces};
use ocad_math::Tolerances;
use ocad_topo::{FaceId, FaceUse, Sense};

use crate::boolean::BoolOp;
use crate::delete::{run, volume_of};
use crate::operations::{ExtrudeOptions, Profile, extrude};

/// `body` with the slab `face` sweeps over `distance` along its outward
/// normal added, or taken away where it moves in, and faces left in one plane
/// made one.
///
/// That is the pushed solid where the flat faces round `face` stand square to
/// it, so that the slab's sides lie on them, and the slab holds no material
/// when added and nothing else when taken away. `None` otherwise.
pub(crate) fn pushed(body: &Body, face: FaceId, distance: f64, t: &Tolerances) -> Option<Body> {
    let topo = body.topo();
    if topo.len_solids() != 1 || distance.abs() <= t.linear {
        return None;
    }
    let geometry = body.face(face).ok()?;
    let Surface::Plane(plane) = &geometry.surface else {
        return None;
    };
    let normal = plane.normal() * if geometry.sense { 1.0 } else { -1.0 };
    let loops = topo.face_loops(face)?;
    for index in 0..topo.len_faces() as u32 {
        let other = FaceId(index);
        let beside = topo.face_loops(other)?.iter().any(|of| {
            let own = |edge| loops.iter().flat_map(|l| &l.uses).any(|u| u.edge == edge);
            of.uses.iter().any(|use_| own(use_.edge))
        });
        if other == face || !beside {
            continue;
        }
        let Surface::Plane(side) = &body.face(other).ok()?.surface else {
            return None;
        };
        if side.normal().dot(&normal).abs() > t.angular.max(1.0e-9) {
            return None;
        }
    }
    let slab = extrude(
        &outline(body, face, plane)?,
        normal * distance.signum(),
        distance.abs(),
        &ExtrudeOptions::default(),
        t,
    )
    .ok()?;
    let op = if distance > 0.0 {
        BoolOp::Fuse
    } else {
        BoolOp::Cut
    };
    let made = run(op, body, &slab, t).ok()?;
    if made.topo().len_solids() != 1 {
        return None;
    }
    let made = unify_planar_faces(&made, &HealingOptions::new(*t))
        .ok()?
        .body;
    let use_ = FaceUse {
        face,
        sense: Sense::Forward,
    };
    let area = ocad_topoalgo::face_area(body, &use_, t).ok()?;
    let before = volume_of(body, t).ok()?;
    let want = before + area * distance;
    let size = before.max(want);
    let after = volume_of(&made, t).ok()?;
    ((after - want).abs() <= 1.0e-9 * size).then_some(made)
}

/// The straight-edged outline of `face` drawn on its plane.
fn outline(body: &Body, face: FaceId, plane: &Plane) -> Option<Profile> {
    let topo = body.topo();
    let flat = |vertex| -> Option<Point2<f64>> {
        let d = body.point(vertex).ok()? - plane.origin();
        Some(Point2::new(d.dot(&plane.u_dir()), d.dot(&plane.v_dir())))
    };
    let mut loops = Vec::new();
    for loop_ in topo.face_loops(face)? {
        let mut segments = Vec::new();
        for use_ in &loop_.uses {
            if !matches!(body.edge(use_.edge).ok()?.curve, Curve3::Line(_)) {
                return None;
            }
            let (mut a, mut b) = (
                flat(topo.edge_start(use_.edge)?)?,
                flat(topo.edge_end(use_.edge)?)?,
            );
            if !use_.sense.is_forward() {
                std::mem::swap(&mut a, &mut b);
            }
            let along: Vector2<f64> = b - a;
            segments.push(Curve2::Trimmed(Box::new(TrimmedCurve2 {
                basis: Curve2::Line(Line2::try_new(a, along.normalize()).ok()?),
                u1: 0.0,
                u2: along.norm(),
                sense: true,
            })));
        }
        loops.push(segments);
    }
    Some(Profile::new(plane.clone(), loops))
}
