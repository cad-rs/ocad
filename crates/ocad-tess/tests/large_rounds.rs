//! Balls and cones so large for the deflection that their triangles run into
//! the tens of thousands: about as many as the deflection asks for everywhere,
//! not more where the parameters run together.
#![allow(clippy::unwrap_used)]

use std::collections::HashMap;
use std::f64::consts::PI;

use nalgebra::{Point3, Vector3};
use ocad_brep::Body;
use ocad_build::prim;
use ocad_tess::{BodyMesh, TessellationParams, tessellate_body};

fn meshed(body: &Body, deflection: f64) -> BodyMesh {
    let mesh = tessellate_body(body, &TessellationParams::new(deflection, 0.5)).unwrap();
    assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
    let mut sides: HashMap<(u32, u32), u32> = HashMap::new();
    for [a, b, c] in &mesh.triangles {
        for (p, q) in [(a, b), (b, c), (c, a)] {
            *sides.entry((*p.min(q), *p.max(q))).or_default() += 1;
        }
    }
    assert!(sides.values().all(|&uses| uses == 2), "an open mesh");
    mesh
}

/// The middles of every triangle and of its sides.
fn middles(mesh: &BodyMesh) -> impl Iterator<Item = Point3<f64>> + '_ {
    mesh.triangles.iter().flat_map(|corners| {
        let [a, b, c] = corners.map(|v| Vector3::from(mesh.vertices[v as usize]));
        [
            (a + b) / 2.0,
            (b + c) / 2.0,
            (c + a) / 2.0,
            (a + b + c) / 3.0,
        ]
        .map(Point3::from)
    })
}

#[test]
fn a_ball_takes_as_many_triangles_near_its_poles_as_elsewhere() {
    let (radius, deflection) = (200.0, 0.01);
    let mesh = meshed(&prim::sphere_solid(radius).unwrap(), deflection);
    let worst = middles(&mesh)
        .map(|p| radius - p.coords.norm())
        .fold(0.0, f64::max);
    assert!(worst <= deflection * 1.0001, "{worst}");
    // An even triangle strays most at its middle, by a sixth of its side
    // squared over the radius.
    let even = 3.0_f64.sqrt() / 4.0 * 6.0 * radius * deflection;
    let whole = 4.0 * PI * radius * radius / even;
    let count = mesh.triangles.len() as f64;
    assert!(count < 1.8 * whole, "{count} triangles for {whole}");
    let high = |corners: &&[u32; 3]| {
        let [a, b, c] = corners.map(|v| mesh.vertices[v as usize][2]);
        (a + b + c).abs() / 3.0 > 0.9 * radius
    };
    // A tenth of a ball is as high.
    let high = mesh.triangles.iter().filter(high).count() as f64;
    assert!(high < 0.2 * whole, "{high} triangles of {count}");
}

#[test]
fn a_wide_cone_has_long_triangles_along_its_rulings() {
    let (wide, narrow, tall, deflection) = (7000.0, 2000.0, 6000.0, 0.01);
    let mesh = meshed(&prim::cone_solid(wide, narrow, tall).unwrap(), deflection);
    let slope = (wide - narrow) / tall;
    let worst = middles(&mesh)
        .filter(|p| p.z > 1.0e-6 && p.z < tall - 1.0e-6)
        .map(|p| (wide - slope * p.z - p.x.hypot(p.y)) / slope.hypot(1.0))
        .fold(0.0, f64::max);
    assert!(worst <= deflection * 1.0001, "{worst}");
    // Triangles of one shape would take a million.
    let count = mesh.triangles.len();
    assert!(count < 500_000, "{count}");
}
