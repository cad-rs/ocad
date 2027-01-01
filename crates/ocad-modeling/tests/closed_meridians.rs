//! Rings turned from one spline that closes on itself: the place it does is no
//! edge of the ring, and nothing is lost there.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use std::f64::consts::{PI, TAU};

use nalgebra::{Point3, Vector3, Vector4};
use ocad_geom::{BSplineCurve, Curve2, Plane};
use ocad_math::Tolerances;
use ocad_modeling::{Profile, plane_section, revolve};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

/// An oval of uniform cubics that wrap round once, as the cubics of its spans.
fn oval() -> BSplineCurve {
    const ROUND: u32 = 8;
    let pole = |k: u32| {
        let (sin, cos) = (TAU * f64::from(k) / f64::from(ROUND)).sin_cos();
        Vector4::new(5.0 + 2.5 * cos, 2.0 * sin, 0.0, 1.0)
    };
    let mut poles = Vec::new();
    let mut knots = vec![0.0];
    for k in 0..ROUND {
        let (before, here, next) = (pole(k + ROUND - 1), pole(k), pole(k + 1));
        poles.push((before + here * 4.0 + next) / 6.0);
        poles.push((here * 2.0 + next) / 3.0);
        poles.push((here + next * 2.0) / 3.0);
        knots.extend([f64::from(k); 3]);
    }
    poles.push(poles[0]);
    knots.extend([f64::from(ROUND); 4]);
    BSplineCurve::try_new(3, knots, poles).unwrap()
}

fn area_within(outline: &BSplineCurve) -> f64 {
    const STEPS: u32 = 4096;
    let (from, to) = outline.domain();
    let step = (to - from) / f64::from(STEPS);
    let parts = (0..STEPS).map(|k| {
        let at = from + step * f64::from(k);
        let (p, d) = (outline.point(at).unwrap(), outline.derivative(at).unwrap());
        0.5 * step * (p.x * d.y - p.y * d.x)
    });
    parts.sum()
}

#[test]
fn a_part_ring_is_cut_through_its_axis_in_its_whole_profile() {
    let outline = oval();
    let want = area_within(&outline);
    let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::z()).unwrap();
    let profile = Profile::new(plane, vec![vec![Curve2::Spline(outline)]]);
    for (sweep, turn) in [(PI, 1.0_f64), (0.5 * PI, 0.4), (TAU, 2.0)] {
        let ring = revolve(&profile, Point3::origin(), Vector3::z(), sweep, &T).unwrap();
        let normal = Vector3::new(-turn.sin(), turn.cos(), 0.0);
        let cut = plane_section(&ring, Point3::origin(), normal, &T).unwrap();
        let found = cut.expect("a cut").area;
        let times = if sweep == TAU { 2.0 } else { 1.0 };
        assert!(
            (found - times * want).abs() < 1.0e-7,
            "{sweep}: {found}, not {times} of {want}"
        );
    }
}
