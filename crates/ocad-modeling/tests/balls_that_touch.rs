//! Balls that touch at one point, one within the other or beside it, their
//! seams through that point too.
#![allow(clippy::unwrap_used)]

use std::f64::consts::PI;

use nalgebra::{Matrix3, Vector3};
use ocad_build::prim;
use ocad_healing::{HealingOptions, analyze};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, boolean_with_builder};
use ocad_topo::SolidId;
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

#[test]
fn balls_that_touch_inside_keep_their_seams_whole() {
    let ball = |radius: f64| 4.0 / 3.0 * PI * radius.powi(3);
    for (outer, inner) in [
        (7.378_302_832_393_317_5, 6.467_569_810_377_453),
        (9.404_228_208_994_128, 5.500_813_617_437_609),
        (7.1, 6.3),
        (3.3, 3.2),
        (5.7, 5.6),
    ] {
        let a = prim::sphere_solid(outer).unwrap();
        let aside = Rigid3::new(Matrix3::identity(), Vector3::x() * (outer - inner));
        let b = ocad_build::transformed_body(&prim::sphere_solid(inner).unwrap(), &aside);
        let wants = [
            (BoolOp::Fuse, ball(outer)),
            (BoolOp::Common, ball(inner)),
            (BoolOp::Cut, ball(outer) - ball(inner)),
        ];
        for (op, want) in wants {
            let made = boolean_with_builder(op, &a, &b, &T).unwrap();
            let found = analyze(&made, &HealingOptions::new(T));
            assert!(
                found.is_valid(),
                "{outer} {inner} {op:?}: {:?}",
                found.defects
            );
            let found = solid_volume(&made, SolidId(0), &T).unwrap();
            assert!((found - want).abs() < 1.0e-6, "{outer} {op:?}: {found}");
        }
    }
}
