//! Solids whose faces or outlines all but coincide: boxes a hair apart, a
//! hollow that touches the wall round it, an outline that touches the axis it
//! is turned about.
#![allow(clippy::unwrap_used)]

use std::f64::consts::PI;

use nalgebra::{Point3, Vector3, Vector4};
use ocad_brep::Body;
use ocad_build::prim::{box_solid, sphere_solid};
use ocad_build::transformed_body;
use ocad_geom::{Curve2, Plane};
use ocad_healing::{HealingOptions, analyze};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, Profile, boolean_with_builder, revolve};
use ocad_topo::SolidId;
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn volume(body: &Body) -> f64 {
    (0..body.topo().len_solids() as u32)
        .map(|solid| solid_volume(body, SolidId(solid), &T).unwrap())
        .sum()
}

#[test]
fn boxes_a_hair_apart_are_joined() {
    let first = box_solid([0.0; 3], 4.0, 4.0, 4.0).unwrap();
    for off in [-5.0e-7, 5.0e-7] {
        let second = box_solid([4.0 + off, 1.0, 1.0], 3.0, 2.0, 2.0).unwrap();
        let both = boolean_with_builder(BoolOp::Fuse, &first, &second, &T).unwrap();
        assert_eq!(both.topo().len_solids(), 1, "{off}");
        assert!((volume(&both) - 76.0).abs() < 1.0e-5, "{off}");
    }
}

#[test]
fn a_hollow_may_touch_a_ball_from_inside() {
    let outer = sphere_solid(5.0).unwrap();
    let shift = Rigid3::new(Rigid3::identity().rotation, Vector3::new(3.0, 0.0, 0.0));
    let inner = transformed_body(&sphere_solid(2.0).unwrap(), &shift);
    let shell = boolean_with_builder(BoolOp::Cut, &outer, &inner, &T).unwrap();
    assert!((volume(&shell) - 4.0 / 3.0 * PI * 117.0).abs() < 1.0e-6);
    let report = analyze(&shell, &HealingOptions::new(T));
    assert!(report.defects.is_empty(), "{:?}", report.defects);
}

/// A closed curve of four cubic arches through (0, 0), (2, -2), (4, 0) and
/// (2, 2), upright where it touches x = 0, that starts at one of them.
fn outline(from: usize) -> Profile {
    let h = 1.1;
    let points: [[f64; 2]; 12] = [
        [0.0, 0.0],
        [0.0, -h],
        [2.0 - h, -2.0],
        [2.0, -2.0],
        [2.0 + h, -2.0],
        [4.0, -h],
        [4.0, 0.0],
        [4.0, h],
        [2.0 + h, 2.0],
        [2.0, 2.0],
        [2.0 - h, 2.0],
        [0.0, h],
    ];
    let controls = (0..=12).map(|k| {
        let [x, y] = points[(k + 3 * from) % 12];
        Vector4::new(x, y, 0.0, 1.0)
    });
    let mut knots = vec![0.0; 4];
    knots.extend([1.0, 1.0, 1.0, 2.0, 2.0, 2.0, 3.0, 3.0, 3.0]);
    knots.extend([4.0; 4]);
    let spline = ocad_geom::BSplineCurve::try_new(3, knots, controls.collect()).unwrap();
    Profile {
        plane: Plane::try_new(Point3::origin(), Vector3::x(), Vector3::z()).unwrap(),
        loops: vec![vec![Curve2::Spline(spline)]],
    }
}

#[test]
fn an_outline_that_touches_the_axis_is_turned_about_it() {
    // Symmetric about x = 2; each quarter arch spans half of the width.
    let h = 1.1 / 2.0;
    let quarter = {
        const N: usize = 2000;
        let arch = |t: f64| {
            let u = 1.0 - t;
            let ease = 3.0 * u * u * t * h + 3.0 * u * t * t + t * t * t;
            2.0 * ease
        };
        // The arch from (2, 0) to (0, 2) about the middle.
        let x = |t: f64| arch(1.0 - t);
        let sum: f64 = (0..N)
            .map(|k| {
                let (a, b) = (k as f64 / N as f64, (k + 1) as f64 / N as f64);
                0.5 * (x(a) * arch(b) - x(b) * arch(a))
            })
            .sum();
        sum
    };
    for from in [0, 1] {
        for angle in [0.5 * PI, 2.0 * PI] {
            let made = revolve(&outline(from), Point3::origin(), Vector3::z(), angle, &T).unwrap();
            let want = 4.0 * quarter * 2.0 * angle;
            let got = volume(&made);
            assert!(
                (got / want - 1.0).abs() < 1.0e-5,
                "{from} {angle}: {got} {want}"
            );
        }
    }
}
