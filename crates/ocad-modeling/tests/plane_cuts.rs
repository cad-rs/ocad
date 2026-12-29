//! Plane cuts through what a box leaves of a cylinder or a cone: the cap's
//! area is held against a count over the plane.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use nalgebra::{Point3, Rotation3, Unit, Vector3};
use ocad_brep::{Body, Surface};
use ocad_build::prim;
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, Keep, SliceTool, boolean_with_builder, slice};
use ocad_topo::{FaceId, FaceUse, Sense};

const BOX: [f64; 3] = [3.6, 4.2, 5.8];
const HEIGHT: f64 = 5.8;

struct Pose(Rotation3<f64>, Vector3<f64>);

impl Pose {
    /// Turned about `axis`, with the shape's own point `centre` at the origin.
    fn new(axis: [f64; 3], angle: f64, centre: [f64; 3]) -> Self {
        let axis = Unit::new_normalize(Vector3::from(axis));
        let turn = Rotation3::from_axis_angle(&axis, angle);
        Self(turn, -(turn * Vector3::from(centre)))
    }

    fn place(&self, body: &Body) -> Body {
        ocad_build::transformed_body(body, &Rigid3::new(*self.0.matrix(), self.1))
    }

    fn back(&self, p: &Vector3<f64>) -> Vector3<f64> {
        self.0.inverse() * (p - self.1)
    }
}

fn cap_area(body: &Body, origin: Point3<f64>, normal: Vector3<f64>, t: &Tolerances) -> f64 {
    (0..body.topo().len_faces() as u32)
        .map(FaceId)
        .filter(|&face| {
            let Surface::Plane(plane) = &body.face(face).unwrap().surface else {
                return false;
            };
            plane.normal().cross(&normal).norm() < 1.0e-9
                && (plane.origin() - origin).dot(&normal).abs() < 1.0e-7
        })
        .map(|face| {
            let sense = Sense::Forward;
            ocad_topoalgo::face_area(body, &FaceUse { face, sense }, t).unwrap()
        })
        .sum()
}

/// Cuts the part a box and a round wall share by twelve planes and answers
/// which caps were wrong. The wall narrows from `radii.0` to `radii.1`, and
/// the box is centred `along` its axis.
fn wrong_caps(radii: (f64, f64), along: f64) -> Vec<String> {
    let t = Tolerances {
        linear: 1.0e-9,
        angular: 1.0e-9,
    };
    let round = if radii.0 == radii.1 {
        prim::cylinder_solid(radii.0, HEIGHT).unwrap()
    } else {
        prim::cone_solid(radii.0, radii.1, HEIGHT).unwrap()
    };
    let wall_at = Pose::new([0.3, 1.0, 0.2], 1.1, [0.7, 0.3, along]);
    let box_at = Pose::new([1.0, -0.4, 0.5], 0.7, BOX.map(|side| 0.5 * side));
    let block = prim::box_solid([0.0; 3], BOX[0], BOX[1], BOX[2]).unwrap();
    let shared = boolean_with_builder(
        BoolOp::Common,
        &wall_at.place(&round),
        &box_at.place(&block),
        &t,
    )
    .unwrap();
    let holds = |p: &Vector3<f64>| {
        let q = wall_at.back(p);
        let b = box_at.back(p);
        (0.0..HEIGHT).contains(&q.z)
            && q.x.hypot(q.y) < radii.0 + (radii.1 - radii.0) * q.z / HEIGHT
            && (0..3).all(|k| (0.0..BOX[k]).contains(&b[k]))
    };
    let middle = Point3::from({
        let mut sum = Vector3::zeros();
        let count = shared.topo().len_vertices() as u32;
        for k in 0..count {
            sum += shared.point(ocad_topo::VertexId(k)).unwrap().coords;
        }
        sum / f64::from(count)
    });
    let mut wrong = Vec::new();
    for k in 0..12 {
        let turn = f64::from(k) * 0.9;
        let normal = Vector3::new(turn.cos(), turn.sin(), (1.7 * turn).sin()).normalize();
        let u = normal.cross(&Vector3::new(0.1, 0.3, 1.0)).normalize();
        let v = normal.cross(&u);
        const N: i32 = 500;
        let step = 12.0 / f64::from(N);
        let mut count = 0;
        for i in 0..N {
            for j in 0..N {
                let (a, b) = (f64::from(2 * i - N + 1), f64::from(2 * j - N + 1));
                count += i32::from(holds(&(middle.coords + (u * a + v * b) * (0.5 * step))));
            }
        }
        let expected = f64::from(count) * step * step;
        let tool = SliceTool::Plane {
            origin: middle,
            normal,
        };
        let halves = match slice(&shared, tool, Keep::Both, &t) {
            Ok(halves) => halves,
            Err(error) => {
                wrong.push(format!("plane {k}: {error}, area {expected}"));
                continue;
            }
        };
        for half in [halves.front.unwrap(), halves.behind.unwrap()] {
            let got = cap_area(&half, middle, normal, &t);
            if (got - expected).abs() > 0.02 * (1.0 + expected) {
                wrong.push(format!("plane {k}: {got} for {expected}"));
            }
        }
    }
    wrong
}

#[test]
fn planes_cut_a_boxed_cylinder() {
    assert_eq!(wrong_caps((1.9, 1.9), 2.9), Vec::<String>::new());
}

#[test]
fn planes_cut_a_boxed_cone_frustum() {
    assert_eq!(wrong_caps((3.4, 0.6), 2.9), Vec::<String>::new());
}

#[test]
fn planes_cut_a_boxed_cone_with_its_apex() {
    assert_eq!(wrong_caps((3.4, 0.0), 4.6), Vec::<String>::new());
}
