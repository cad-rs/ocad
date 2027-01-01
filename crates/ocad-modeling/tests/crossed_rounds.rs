//! Tori and other round solids at odd poses, where a stretch of the section
//! is short, or begins and ends at seams.
#![allow(clippy::unwrap_used)]

use nalgebra::{Point3, Rotation3, Vector3};
use ocad_brep::Body;
use ocad_build::prim;
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, boolean_with_builder};
use ocad_topo::SolidId;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

#[derive(Clone, Copy)]
enum Shape {
    Torus(f64, f64),
    Ball(f64),
    Cylinder(f64, f64),
    Cone(f64, f64, f64),
}
use Shape::{Ball, Cone, Cylinder, Torus};

struct Placed {
    shape: Shape,
    place: Rigid3,
}

fn placed(shape: Shape, turn: [f64; 3], at: [f64; 3]) -> Placed {
    let turn = Rotation3::new(Vector3::from(turn));
    let place = Rigid3::new(*turn.matrix(), Vector3::from(at));
    Placed { shape, place }
}

impl Placed {
    fn body(&self) -> Body {
        let body = match self.shape {
            Torus(major, minor) => prim::torus_solid(major, minor),
            Ball(radius) => prim::sphere_solid(radius),
            Cylinder(radius, height) => prim::cylinder_solid(radius, height),
            Cone(bottom, top, height) => prim::cone_solid(bottom, top, height),
        };
        ocad_build::transformed_body(&body.unwrap(), &self.place)
    }

    fn reach(&self) -> f64 {
        match self.shape {
            Torus(major, minor) => major + minor,
            Ball(radius) => radius,
            Cylinder(radius, height) => radius.hypot(height),
            Cone(bottom, top, height) => bottom.max(top).hypot(height),
        }
    }

    fn holds(&self, p: Point3<f64>) -> bool {
        let q = self.place.inverse().apply_point(p);
        let out = q.x.hypot(q.y);
        match self.shape {
            Torus(major, minor) => (out - major).hypot(q.z) < minor,
            Ball(radius) => q.coords.norm() < radius,
            Cylinder(radius, height) => (0.0..height).contains(&q.z) && out < radius,
            Cone(bottom, top, height) => {
                (0.0..height).contains(&q.z) && out < bottom + (top - bottom) * q.z / height
            }
        }
    }
}

fn volume(body: &Body) -> f64 {
    (0..body.topo().len_solids())
        .map(|k| ocad_topoalgo::solid_volume(body, SolidId(u32::try_from(k).unwrap()), &T).unwrap())
        .sum()
}

/// The common volume counted cell by cell, to about a hundredth.
fn counted(a: &Placed, b: &Placed) -> f64 {
    const CELLS: u32 = 120;
    let cell = 2.0 * b.reach() / f64::from(CELLS);
    let along = |k: u32| (f64::from(k) + 0.5) * cell - b.reach();
    let middle = Point3::from(b.place.translation);
    let mut held = 0_u32;
    for x in 0..CELLS {
        for y in 0..CELLS {
            for z in 0..CELLS {
                let p = middle + Vector3::new(along(x), along(y), along(z));
                held += u32::from(a.holds(p) && b.holds(p));
            }
        }
    }
    f64::from(held) * cell.powi(3)
}

fn check(a: &Placed, b: &Placed) {
    let [one, other] = [a.body(), b.body()];
    let [all, common, rest] = [BoolOp::Fuse, BoolOp::Common, BoolOp::Cut]
        .map(|op| volume(&boolean_with_builder(op, &one, &other, &T).unwrap()));
    let near = counted(a, b);
    assert!((common / near - 1.0).abs() < 0.03, "{common}, not {near}");
    let whole = volume(&one);
    let joined = all + common - whole - volume(&other);
    assert!(joined.abs() < 1.0e-6, "joined off by {joined}");
    let cut = rest + common - whole;
    assert!(cut.abs() < 1.0e-6, "cut off by {cut}");
}

#[test]
fn a_ring_and_a_ball() {
    check(
        &placed(
            Torus(3.232, 1.246),
            [2.207, 0.764, 1.707],
            [1.507, 0.923, 0.754],
        ),
        &placed(Ball(2.713), [0.3, -1.319, 0.147], [0.19, 1.73, 0.58]),
    );
    check(
        &placed(
            Torus(2.853, 1.393),
            [-1.88, -0.989, 0.285],
            [0.551, 0.28, 1.955],
        ),
        &placed(Ball(2.587), [0.826, 0.885, -1.749], [1.831, -0.344, -0.087]),
    );
}

#[test]
fn a_ring_and_a_cylinder() {
    check(
        &placed(
            Torus(2.131, 1.379),
            [0.404, 0.069, -0.685],
            [-1.149, 0.028, 1.125],
        ),
        &placed(
            Cylinder(2.603, 2.252),
            [-0.819, 0.815, -0.678],
            [0.968, -1.197, -1.53],
        ),
    );
}

#[test]
fn a_ring_and_a_cone() {
    check(
        &placed(
            Torus(3.361, 0.916),
            [-0.826, 2.638, -0.951],
            [0.681, -0.07, 1.426],
        ),
        &placed(
            Cone(1.702, 0.0, 5.042),
            [-0.366, -0.335, 0.627],
            [-0.719, 1.486, -0.441],
        ),
    );
}

#[test]
fn a_cylinder_and_a_slight_cone() {
    check(
        &placed(
            Cylinder(2.189, 2.836),
            [-1.513, -1.464, -1.881],
            [-0.262, -0.847, 2.38],
        ),
        &placed(
            Cone(1.024, 1.084, 3.411),
            [-0.052, -0.466, -1.309],
            [-1.032, -0.129, 2.093],
        ),
    );
}

#[test]
fn a_ring_and_a_thinner_ring() {
    check(
        &placed(
            Torus(2.387, 1.528),
            [-0.235, -2.779, 1.27],
            [-2.461, -0.272, 1.835],
        ),
        &placed(
            Torus(2.029, 0.641),
            [1.592, -1.186, 0.874],
            [-2.434, 1.296, -0.567],
        ),
    );
}

#[test]
fn two_rings_alike() {
    check(
        &placed(
            Torus(2.999, 1.019),
            [-1.685, -0.499, 0.891],
            [-2.162, 0.212, -2.362],
        ),
        &placed(
            Torus(2.947, 0.938),
            [-0.241, -0.496, -1.033],
            [0.277, 1.414, 1.73],
        ),
    );
}
