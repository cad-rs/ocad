//! Sections brought onto both their faces: a ring cut where the plane touches
//! its throat, so that the section crosses itself, and a coil cut by a rod.
#![allow(clippy::unwrap_used)]

use std::f64::consts::{FRAC_PI_2, TAU};

use nalgebra::{Matrix3, Point2, Point3, Rotation3, Vector2, Vector3};
use ocad_brep::Body;
use ocad_build::prim::{box_solid, cylinder_solid, torus_solid};
use ocad_geom::{Circle2, Curve2, Plane};
use ocad_healing::{HealingOptions, analyze};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, Profile, boolean_with_builder, screw};
use ocad_topo::SolidId;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn volume(body: &Body) -> f64 {
    (0..body.topo().len_solids())
        .map(|k| ocad_topoalgo::solid_volume(body, SolidId(k as u32), &T).unwrap())
        .sum()
}

fn is_sound(body: &Body) {
    let found = analyze(body, &HealingOptions::new(T));
    assert!(found.is_valid(), "{:?}", found.defects);
}

fn through_step(body: &Body) -> Body {
    let options = ocad_step::StepWriteOptions::default();
    let text = ocad_step::write_step(&[body], &options).unwrap();
    let mut driver = ocad_step::Driver::new();
    let mut mapper = ocad_step::GeometryMapper::new();
    driver.feed(text.as_bytes(), &mut mapper).unwrap();
    driver.finish(&mut mapper).unwrap();
    let file = mapper.finalize().unwrap();
    file.instantiated_bodies(&T).unwrap().remove(0)
}

/// What a ring of radii `major` and `minor` has beyond the plane that stands
/// `major - minor` off its axis.
fn beyond_the_throat(major: f64, minor: f64) -> f64 {
    const STEPS: u32 = 20_000;
    let off = major - minor;
    let part = |radius: f64| match radius > off {
        true => {
            radius * radius * (off / radius).acos() - off * (radius * radius - off * off).sqrt()
        }
        false => 0.0,
    };
    let step = 2.0 * FRAC_PI_2 / f64::from(STEPS);
    (0..STEPS)
        .map(|k| {
            let half = minor * ((f64::from(k) + 0.5) * step - FRAC_PI_2).cos();
            (part(major + half) - part(major - half)) * half
        })
        .sum::<f64>()
        * step
}

#[test]
fn a_ring_is_cut_where_the_plane_touches_its_throat() {
    let (major, minor) = (5.0, 1.5);
    let turn = Rotation3::from_euler_angles(0.7, -0.4, 1.9);
    let place = Rigid3::new(*turn.matrix(), Vector3::new(1.3, -2.2, 0.6));
    let ring = ocad_build::transformed_body(&torus_solid(major, minor).unwrap(), &place);
    let block = box_solid([major - minor, -9.0, -4.0], 9.0, 18.0, 8.0).unwrap();
    let block = ocad_build::transformed_body(&block, &place);
    let (whole, shared) = (
        2.0 * (0.5 * TAU).powi(2) * major * minor * minor,
        beyond_the_throat(major, minor),
    );
    for (op, want) in [
        (BoolOp::Common, shared),
        (BoolOp::Cut, whole - shared),
        (BoolOp::Fuse, whole + 9.0 * 18.0 * 8.0 - shared),
    ] {
        let made = boolean_with_builder(op, &ring, &block, &T).unwrap();
        is_sound(&made);
        let got = volume(&made);
        assert!((got - want).abs() < 1.0e-5, "{op:?}: {got}, not {want}");
        let read = volume(&through_step(&made));
        assert!((read - got).abs() < 1.0e-6, "{op:?}: {read}, not {got}");
    }
}

#[test]
fn a_rod_across_a_coil_keeps_its_edges_on_both() {
    let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::z()).unwrap();
    let wire = Circle2::try_new(Point2::new(5.0, 0.7), Vector2::x(), None, 0.5).unwrap();
    let profile = Profile::new(plane, vec![vec![Curve2::Circle(wire)]]);
    let coil = screw(
        &profile,
        Point3::origin(),
        Vector3::z(),
        2.4 / TAU,
        1.6 * TAU,
        &T,
    )
    .unwrap();
    let turn = Rotation3::from_euler_angles(1.1, 0.3, 0.0);
    let rod = cylinder_solid(1.7, 16.0).unwrap();
    let down = Rigid3::new(Matrix3::identity(), Vector3::new(0.0, 0.0, -8.0));
    let aside = Rigid3::new(*turn.matrix(), Vector3::new(4.1, 0.9, 1.5));
    let rod = ocad_build::transformed_body(&ocad_build::transformed_body(&rod, &down), &aside);
    let made = [BoolOp::Fuse, BoolOp::Common, BoolOp::Cut].map(|op| {
        let made = boolean_with_builder(op, &coil, &rod, &T).unwrap();
        is_sound(&made);
        volume(&made)
    });
    let (coil, rod) = (volume(&coil), volume(&rod));
    assert!(made[1] > 0.01, "{made:?}");
    assert!((made[0] + made[1] - coil - rod).abs() < 1.0e-5, "{made:?}");
    assert!((made[2] + made[1] - coil).abs() < 1.0e-5, "{made:?}");
}
