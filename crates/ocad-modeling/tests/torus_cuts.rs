//! A torus and a box in general position: the volumes are held against a sum
//! of exact chords along the torus axis.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use nalgebra::{Point3, Rotation3, Unit, Vector3};
use ocad_brep::Body;
use ocad_build::prim;
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, Keep, SliceTool, boolean_with_builder, slice};
use ocad_topo::{FaceId, FaceUse, Sense};

const MAJOR: f64 = 3.0;
const MINOR: f64 = 1.1;
const POSES: u32 = 24;

const T: Tolerances = Tolerances {
    linear: 1.0e-9,
    angular: 1.0e-9,
};

struct Case {
    sides: Vector3<f64>,
    turn: Rotation3<f64>,
    centre: Vector3<f64>,
}

impl Case {
    fn new(k: u32) -> Self {
        let k = f64::from(k);
        let wave = |rate: f64, phase: f64| (rate * k + phase).sin();
        let axis = Vector3::new(wave(1.3, 0.2), wave(2.1, 1.0), wave(0.7, 2.0));
        Self {
            sides: Vector3::new(
                3.6 + 1.4 * wave(1.9, 0.0),
                3.9 + 1.3 * wave(2.7, 0.5),
                4.2 + 1.6 * wave(1.1, 1.5),
            ),
            turn: Rotation3::from_axis_angle(&Unit::new_normalize(axis), 0.8 * k + 0.3),
            centre: Vector3::new(
                1.6 * wave(2.3, 0.1),
                1.5 * wave(1.7, 0.9),
                0.7 * wave(3.1, 0.4),
            ),
        }
    }

    fn block(&self) -> Body {
        let shift = self.centre - self.turn * (0.5 * self.sides);
        ocad_build::transformed_body(
            &prim::box_solid([0.0; 3], self.sides.x, self.sides.y, self.sides.z).unwrap(),
            &Rigid3::new(*self.turn.matrix(), shift),
        )
    }

    /// The volumes of the ring and of what it shares with the box, in front
    /// of a plane where one is given.
    fn volumes(&self, plane: Option<(Point3<f64>, Vector3<f64>)>) -> (f64, f64) {
        const N: i32 = 700;
        let step = 2.0 * (MAJOR + MINOR) / f64::from(N);
        let dir = self.turn.inverse() * Vector3::z();
        let (mut ring, mut shared) = (0.0, 0.0);
        for i in 0..N {
            for j in 0..N {
                let (x, y) = (f64::from(2 * i - N + 1), f64::from(2 * j - N + 1));
                let (x, y) = (0.5 * step * x, 0.5 * step * y);
                let half = MINOR * MINOR - (x.hypot(y) - MAJOR).powi(2);
                if half <= 0.0 {
                    continue;
                }
                let (mut lo, mut hi) = (-half.sqrt(), half.sqrt());
                if let Some((origin, normal)) = plane {
                    let height = (Point3::new(x, y, 0.0) - origin).dot(&normal);
                    let meets = -height / normal.z;
                    if normal.z > 0.0 {
                        lo = lo.max(meets);
                    } else {
                        hi = hi.min(meets);
                    }
                }
                ring += (hi - lo).max(0.0);
                let from = self.turn.inverse() * (Vector3::new(x, y, 0.0) - self.centre);
                for a in 0..3 {
                    let ends = (
                        (-0.5 * self.sides[a] - from[a]) / dir[a],
                        (0.5 * self.sides[a] - from[a]) / dir[a],
                    );
                    lo = lo.max(ends.0.min(ends.1));
                    hi = hi.min(ends.0.max(ends.1));
                }
                shared += (hi - lo).max(0.0);
            }
        }
        (ring * step * step, shared * step * step)
    }
}

fn volume(body: &Body) -> f64 {
    (0..body.topo().len_faces() as u32)
        .map(|face| {
            let use_ = FaceUse {
                face: FaceId(face),
                sense: Sense::Forward,
            };
            ocad_topoalgo::face_volume(body, &use_, &T).unwrap()
        })
        .sum()
}

/// The poses of a range whose volume comes out wrong.
fn wrong_volumes(op: BoolOp, poses: std::ops::Range<u32>) -> Vec<String> {
    let ring = prim::torus_solid(MAJOR, MINOR).unwrap();
    let mut wrong = Vec::new();
    for k in poses {
        let case = Case::new(k);
        let (whole, shared) = case.volumes(None);
        let expected = if op == BoolOp::Common {
            shared
        } else {
            whole - shared
        };
        match boolean_with_builder(op, &ring, &case.block(), &T) {
            Ok(body) if (volume(&body) - expected).abs() < 1.0e-3 => {}
            Ok(body) => wrong.push(format!("{k}: {} for {expected}", volume(&body))),
            Err(error) => wrong.push(format!("{k}: {error}, volume {expected}")),
        }
    }
    wrong
}

#[test]
fn a_box_shares_the_right_part_of_a_torus() {
    assert_eq!(
        wrong_volumes(BoolOp::Common, 0..POSES),
        Vec::<String>::new()
    );
}

#[test]
fn a_box_leaves_the_right_part_of_a_torus() {
    assert_eq!(wrong_volumes(BoolOp::Cut, 0..POSES), Vec::<String>::new());
}

/// What a box leaves of a torus often keeps the whole tube somewhere, so its
/// torus face has a hole and both seams.
#[test]
fn planes_divide_a_torus_with_a_box_cut_out() {
    let ring = prim::torus_solid(MAJOR, MINOR).unwrap();
    let mut wrong = Vec::new();
    let mut divided = 0;
    let poses = [0, 2, 3, 6, 8, 9, 13, 16, 20, 22];
    for k in poses {
        let case = Case::new(k);
        let left = boolean_with_builder(BoolOp::Cut, &ring, &case.block(), &T).unwrap();
        if left.topo().len_solids() != 1 {
            continue;
        }
        let turn = f64::from(k) * 0.9;
        let origin = Point3::new(0.2, -0.1, 0.05);
        let normal = Vector3::new(turn.cos(), turn.sin(), (1.7 * turn).sin() + 0.1).normalize();
        let (ring_front, shared_front) = case.volumes(Some((origin, normal)));
        let front = ring_front - shared_front;
        let behind = volume(&left) - front;
        match slice(&left, SliceTool::Plane { origin, normal }, Keep::Both, &T) {
            Ok(halves) => {
                divided += 1;
                let got = [halves.front.unwrap(), halves.behind.unwrap()].map(|b| volume(&b));
                if (got[0] - front).abs() > 2.0e-3 || (got[1] - behind).abs() > 2.0e-3 {
                    wrong.push(format!("{k}: {got:?} for {front}, {behind}"));
                }
            }
            // The plane passes through the hole or the gap alone.
            Err(_) if front.min(behind).abs() < 2.0e-3 => {}
            Err(error) => wrong.push(format!("{k}: {error}, volumes {front}, {behind}")),
        }
    }
    assert_eq!(wrong, Vec::<String>::new());
    assert!(2 * divided > poses.len(), "{divided} divided");
}
