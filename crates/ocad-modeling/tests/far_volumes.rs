//! Solids far from the origin keep the volume they have beside it.
#![allow(clippy::unwrap_used)]

use std::f64::consts::PI;

use nalgebra::{Rotation3, Vector3};
use ocad_brep::Body;
use ocad_math::{Rigid3, Tolerances};
use ocad_topo::SolidId;
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn away(body: &Body) -> Body {
    let turn = Rotation3::from_euler_angles(0.4, -0.9, 2.1).into_inner();
    let out = Vector3::new(464_532.7, -258_107.7, 515_048.9);
    ocad_build::transformed_body(body, &Rigid3::new(turn, out))
}

#[test]
fn solids_half_a_kilometre_out_keep_their_volume() {
    use ocad_build::prim;
    let solids = [
        (prim::box_solid([0.0; 3], 3.0, 7.5, 8.0), 180.0),
        (prim::cylinder_solid(2.0, 5.0), 20.0 * PI),
        (prim::cone_solid(2.0, 1.0, 3.0), 7.0 * PI),
        (prim::sphere_solid(3.0), 36.0 * PI),
        (prim::torus_solid(3.0, 1.0), 6.0 * PI * PI),
    ];
    for (solid, want) in solids {
        let got = solid_volume(&away(&solid.unwrap()), SolidId(0), &T).unwrap();
        assert!((got - want).abs() < 1.0e-6 * want, "{got} {want}");
    }
}
