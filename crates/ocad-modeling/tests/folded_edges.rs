//! An edge whose two faces fold back on each other, tangent where they meet:
//! a flat wall beside a groove cut down to it. Rounded and cut off, against
//! the section's closed forms.
#![allow(clippy::unwrap_used)]

use std::f64::consts::PI;

use nalgebra::{Point3, Vector3};
use ocad_brep::Body;
use ocad_build::prim::{box_solid, cylinder_solid};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, ChamferSpec, boolean_with_builder, chamfer, fillet};
use ocad_topo::{EdgeId, SolidId};
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};
/// The groove's radius.
const WIDE: f64 = 7.0;
const TALL: f64 = 11.0;
const DEEP: f64 = 6.0;

/// A block with half a cylinder taken out of its top, from wall to wall.
fn grooved() -> Body {
    let block = box_solid([0.0; 3], 2.0 * WIDE, TALL, DEEP).unwrap();
    let place = Rigid3::new(
        nalgebra::Matrix3::identity(),
        Vector3::new(WIDE, TALL, -1.0),
    );
    let rod = cylinder_solid(WIDE, DEEP + 2.0).unwrap();
    let rod = ocad_build::transformed_body(&rod, &place);
    boolean_with_builder(BoolOp::Cut, &block, &rod, &T).unwrap()
}

fn tip(body: &Body) -> EdgeId {
    let point = Point3::new(0.0, TALL, 0.4 * DEEP);
    ocad_topoalgo::edge_at(body, point, 1.0e-6)
        .unwrap()
        .unwrap()
}

/// The section `made` lost from the grooved block.
fn lost(made: &Body) -> f64 {
    let volume = solid_volume(made, SolidId(0), &T).unwrap();
    2.0 * WIDE * TALL - 0.5 * PI * WIDE * WIDE - volume / DEEP
}

#[test]
fn a_ball_rounds_the_tip_between_wall_and_groove() {
    let body = grooved();
    for radius in [0.3, 0.8] {
        // The ball's centre is as far down as the tangent both touch is long.
        let down = 2.0 * (WIDE * radius).sqrt();
        let lean = (down / (WIDE - radius)).atan();
        let trapezoid = 0.5 * (WIDE + radius) * down;
        let sectors = 0.5 * (WIDE * WIDE * lean + radius * radius * (PI - lean));
        let made = fillet(&body, &[tip(&body)], radius, &T).unwrap();
        let (got, want) = (lost(&made), trapezoid - sectors);
        assert!((got - want).abs() < 1.0e-7, "{radius}: {got} {want}");
    }
}

#[test]
fn a_chamfer_cuts_the_tip_off() {
    let body = grooved();
    for back in [0.5, 1.4] {
        // The groove bows into the triangle on the two ends and the tip.
        let turn = 2.0 * (0.5 * back / WIDE).asin();
        let triangle = 0.5 * back * WIDE * (1.0 - turn.cos());
        let bow = 0.5 * WIDE * WIDE * (turn - turn.sin());
        let made = chamfer(&body, &[tip(&body)], ChamferSpec::Symmetric(back), &T).unwrap();
        let (got, want) = (lost(&made), triangle - bow);
        assert!((got - want).abs() < 1.0e-7, "{back}: {got} {want}");
    }
}
