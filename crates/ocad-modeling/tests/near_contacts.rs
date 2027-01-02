//! Two solids whose faces lie on each other, or touch, or all but: walls of one
//! section raised apart, equal tubes whose axes pass a few microns apart, a hole
//! that stops a hair short of a face, and a plane a hair from touching a ring.
//! Each boolean keeps to the volume of the exact case and leaves no gaps.
#![allow(clippy::unwrap_used)]

use std::f64::consts::{PI, TAU};

use nalgebra::{Matrix3, Point3, Rotation3, Unit, Vector3, Vector4};
use ocad_brep::Body;
use ocad_build::{prim, transformed_body};
use ocad_geom::{BSplineCurve, Curve2, Plane};
use ocad_healing::{HealingOptions, analyze};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, ExtrudeOptions, Profile, boolean_with_builder, extrude};
use ocad_topo::SolidId;
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn volume(body: &Body) -> f64 {
    let defects = analyze(body, &HealingOptions::new(T)).defects;
    assert!(defects.is_empty(), "{defects:?}");
    (0..body.topo().len_solids() as u32)
        .map(|k| solid_volume(body, SolidId(k), &T).unwrap())
        .sum()
}

fn turned(axis: Vector3<f64>, angle: f64, shift: Vector3<f64>) -> Rigid3 {
    let turn = Rotation3::from_axis_angle(&Unit::new_normalize(axis), angle);
    Rigid3::new(*turn.matrix(), shift)
}

/// Checks all four booleans, as the bodies stand and turned together.
fn share(a: &Body, b: &Body, common: f64, within: f64) {
    for angle in [0.0, 0.7] {
        let by = turned(
            Vector3::new(1.0, 2.0, 3.0),
            angle,
            Vector3::new(1.5, -2.0, 0.7),
        );
        let (a, b) = (transformed_body(a, &by), transformed_body(b, &by));
        let (one, two) = (volume(&a), volume(&b));
        for (op, left, right, want) in [
            (BoolOp::Common, &a, &b, common),
            (BoolOp::Fuse, &a, &b, one + two - common),
            (BoolOp::Cut, &a, &b, one - common),
            (BoolOp::Cut, &b, &a, two - common),
        ] {
            let found = volume(&boolean_with_builder(op, left, right, &T).unwrap());
            assert!(
                (found - want).abs() <= within,
                "{op:?} turned by {angle}: {found} for {want}"
            );
        }
    }
}

/// An upright prism on a closed curved outline, and its height.
fn pebble() -> (Body, f64) {
    let radii = [4.0, 3.1, 3.6, 2.7, 3.3, 3.9, 2.9];
    let corners: Vec<_> = (0..radii.len())
        .map(|k| {
            let at = TAU * k as f64 / radii.len() as f64;
            Vector3::new(radii[k] * at.cos(), radii[k] * at.sin(), 0.0)
        })
        .collect();
    // It begins and ends, smoothly, in the middle of one side.
    let begin = (corners[0] + corners[radii.len() - 1]) * 0.5;
    let poles = std::iter::once(begin)
        .chain(corners)
        .chain([begin])
        .map(|p| Vector4::new(p.x, p.y, 0.0, 1.0))
        .collect();
    let mut knots = vec![0.0; 2];
    knots.extend((0..=radii.len()).map(|k| k as f64));
    knots.extend([radii.len() as f64; 2]);
    let outline = BSplineCurve::try_new(2, knots, poles).unwrap();
    let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let profile = Profile::new(plane, vec![vec![Curve2::Spline(outline)]]);
    let height = 8.0;
    let options = ExtrudeOptions::default();
    let body = extrude(&profile, Vector3::z(), height, &options, &T).unwrap();
    (body, height)
}

#[test]
fn walls_of_one_section_raised_apart() {
    let (body, height) = pebble();
    for raised in [0.3, 1.95] {
        let up = transformed_body(
            &body,
            &Rigid3::new(Matrix3::identity(), Vector3::z() * raised),
        );
        share(&body, &up, volume(&body) * (1.0 - raised / height), 1.0e-6);
    }
}

#[test]
fn a_wall_turned_a_hair() {
    let (body, height) = pebble();
    let up = transformed_body(&body, &turned(Vector3::z(), 2.0e-7, Vector3::z() * 2.0));
    share(&body, &up, volume(&body) * (1.0 - 2.0 / height), 1.0e-4);
}

#[test]
fn a_box_turned_a_hair() {
    let body = prim::box_solid([0.0; 3], 6.0, 3.0, 7.0).unwrap();
    for angle in [1.0e-7, 6.0e-7] {
        let other = transformed_body(
            &body,
            &turned(Vector3::new(1.0, -2.0, 0.5), angle, Vector3::zeros()),
        );
        share(&body, &other, volume(&body), 1.0e-3);
    }
}

#[test]
fn equal_tubes_all_but_crossing() {
    let (radius, length) = (2.5_f64, 10.0);
    let tube = prim::cylinder_solid(radius, length).unwrap();
    let lying = Matrix3::from_columns(&[Vector3::y(), Vector3::z(), Vector3::x()]);
    for apart in [0.0, 5.0e-7, 5.0e-6] {
        let shift = Vector3::new(-0.5 * length, apart, 0.5 * length);
        let other = transformed_body(&tube, &Rigid3::new(lying, shift));
        share(&tube, &other, 16.0 / 3.0 * radius.powi(3), 1.0e-3);
    }
}

#[test]
fn a_rod_that_all_but_touches_a_face() {
    let block = prim::box_solid([0.0; 3], 20.0, 20.0, 10.0).unwrap();
    let along = Matrix3::from_columns(&[Vector3::y(), Vector3::z(), Vector3::x()]);
    let rod = prim::cylinder_solid(2.0, 30.0).unwrap();
    for gap in [-3.0e-7, 1.5e-7, 3.0e-7] {
        let low = Vector3::new(-5.0, 10.0, 2.0 + gap);
        let rod = transformed_body(&rod, &Rigid3::new(along, low));
        share(&block, &rod, PI * 4.0 * 20.0, 1.0e-4);
    }
}

#[test]
fn a_plane_that_all_but_touches_the_throat_of_a_ring() {
    let (major, minor) = (6.0_f64, 2.0_f64);
    let ring = prim::torus_solid(major, minor).unwrap();
    let inner = major - minor;
    // Each level holds two bars of the slab out to the plane.
    let steps = 200_000;
    let beyond: f64 = (0..steps)
        .map(|k| {
            let s = (k as f64 + 0.5) / f64::from(steps) * PI;
            let wide = minor * s.sin();
            let segment = |r: f64| {
                let half = (inner / r).min(1.0).acos();
                r * r * half - inner * r * half.sin()
            };
            (segment(major + wide) - segment(major - wide)) * minor * s.sin()
        })
        .sum::<f64>()
        * PI
        / f64::from(steps);
    for gap in [0.0, 1.0e-9, -4.0e-8] {
        let block = prim::box_solid([inner + gap, -10.0, -5.0], 10.0, 20.0, 10.0).unwrap();
        share(&ring, &block, beyond, 1.0e-4);
    }
}

/// The nearest sampled points of the two lie on the block's edge, where the
/// line of contact leaves it.
#[test]
fn a_rod_lying_on_a_face_is_no_way_off() {
    let block = prim::box_solid([0.0; 3], 9.7, 11.0, 3.2).unwrap();
    let along = Matrix3::from_columns(&[Vector3::y(), Vector3::z(), Vector3::x()]);
    let radius = 1.25;
    let rod = prim::cylinder_solid(radius, 9.0).unwrap();
    for (across, gap) in [(3.6, 0.0), (5.3, 0.0), (3.6, 2.0e-3)] {
        let at = Vector3::new(0.86, across, 3.2 + radius + gap);
        let rod = transformed_body(&rod, &Rigid3::new(along, at));
        for (a, b) in [(&block, &rod), (&rod, &block)] {
            let found = ocad_topoalgo::distance(a, b, &T).unwrap();
            assert!((found - gap).abs() < 1.0e-9, "{found} for {gap}");
        }
    }
}

/// A tube's bore and a shaft of its radius, a few microns aside: the shaft
/// goes past the bore by a crescent, whose edges lie beside both seams when
/// the shaft is moved square to them.
#[test]
fn a_shaft_a_few_microns_off_its_bore() {
    let (radius, height) = (2.0_f64, 10.0);
    let ring = boolean_with_builder(
        BoolOp::Cut,
        &prim::cylinder_solid(5.0, height).unwrap(),
        &prim::cylinder_solid(radius, height).unwrap(),
        &T,
    )
    .unwrap();
    let shaft = prim::cylinder_solid(radius, height + 2.0).unwrap();
    for apart in [5.0e-6, 1.0e-5] {
        for way in [0.0_f64, 0.5, 0.25] {
            let (y, x) = (way * PI).sin_cos();
            let low = Vector3::new(apart * x, apart * y, -1.0);
            let shaft = transformed_body(&shaft, &Rigid3::new(Matrix3::identity(), low));
            share(&ring, &shaft, 2.0 * radius * apart * height, 1.0e-7);
        }
    }
}
