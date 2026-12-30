//! Where projections onto a surface of many patches start from.
#![allow(clippy::unwrap_used)]

use nalgebra::{Point3, Vector4};
use ocad_geom::BSplineSurface;

/// A square tube wound five turns about the z axis, linear between stations.
fn coil(stations: usize) -> BSplineSurface {
    let mut net = Vec::new();
    for k in 0..stations {
        let angle = 10.0 * std::f64::consts::PI * k as f64 / (stations - 1) as f64;
        for (out, up) in [(4.0, 0.0), (5.0, 0.0), (5.0, 0.4), (4.0, 0.4), (4.0, 0.0)] {
            let z = up + 0.1 * angle;
            net.push(Vector4::new(out * angle.cos(), out * angle.sin(), z, 1.0));
        }
    }
    let knots = |count: usize| {
        let mut knots = vec![0.0];
        knots.extend((0..count).map(|k| k as f64 / (count - 1) as f64));
        knots.push(1.0);
        knots
    };
    BSplineSurface::try_new(1, 1, knots(5), knots(stations), net).unwrap()
}

#[test]
fn the_nearest_sample_is_the_nearest_of_every_patch() {
    let stations = 81;
    let coil = coil(stations);
    for n in 0..200 {
        let n = f64::from(n);
        let p = Point3::new(6.0 * (1.7 * n).sin(), 6.0 * (2.3 * n).cos(), 0.018 * n);
        let mut least = f64::INFINITY;
        for i in 0..=8 {
            for j in 0..=2 * (stations - 1) {
                let v = j as f64 / (2 * (stations - 1)) as f64;
                let q = coil.point(f64::from(i) / 8.0, v).unwrap();
                least = least.min((q - p).norm_squared());
            }
        }
        let nearest = coil.samples_near(&p).unwrap()[0].2;
        assert!(
            (nearest - least).abs() <= 1.0e-12,
            "{p}: {nearest}, {least}"
        );
    }
}

#[test]
fn a_point_on_the_seam_starts_from_its_lower_side() {
    let coil = coil(81);
    for k in 0..=20 {
        let v = f64::from(k) / 20.0;
        let p = coil.point(1.0, v).unwrap();
        let (u, _, distance) = coil.samples_near(&p).unwrap()[0];
        assert!(u == 0.0 && distance <= 1.0e-24, "at {v}: {u}, {distance}");
    }
}

#[test]
fn few_patches_are_left_to_an_even_grid() {
    assert!(coil(9).samples_near(&Point3::origin()).is_none());
}
