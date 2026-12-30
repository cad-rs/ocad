//! Faces pushed until they merge with others, against closed forms.
#![allow(clippy::unwrap_used)]

use std::collections::BTreeMap;

use nalgebra::Point3;
use ocad_brep::Body;
use ocad_build::prim::box_solid;
use ocad_math::Tolerances;
use ocad_modeling::{BoolOp, OffsetJoin, OffsetOptions, boolean_with_builder, offset_per_face};
use ocad_topo::SolidId;

const T: Tolerances = Tolerances {
    linear: 1.0e-9,
    angular: 1.0e-9,
};

fn assert_pushed(body: &Body, point: [f64; 3], by: f64, faces: usize, volume: f64, area: f64) {
    let face = ocad_topoalgo::face_at(body, Point3::from(point), 1.0e-6, &T);
    let moves = BTreeMap::from([(face.unwrap().unwrap(), by)]);
    let options = OffsetOptions {
        join: OffsetJoin::Sharp,
        certify: false,
    };
    let made = offset_per_face(body, &moves, &options, &T).unwrap();
    assert_eq!(made.topo().len_faces(), faces, "pushed by {by}");
    let v = ocad_topoalgo::solid_volume(&made, SolidId(0), &T).unwrap();
    let a = ocad_topoalgo::solid_area(&made, SolidId(0), &T).unwrap();
    assert!((v - volume).abs() < 1.0e-9, "volume {v}, not {volume}");
    assert!((a - area).abs() < 1.0e-9, "area {a}, not {area}");
}

fn less(a: &Body, origin: [f64; 3], w: f64, d: f64, h: f64) -> Body {
    let tool = box_solid(origin, w, d, h).unwrap();
    boolean_with_builder(BoolOp::Cut, a, &tool, &T).unwrap()
}

#[test]
fn a_step_pushed_level_and_a_slot_pushed_shut_leave_a_box() {
    let block = box_solid([0.0; 3], 8.0, 3.0, 6.0).unwrap();
    let step = less(&block, [5.0, -1.0, 2.0], 9.0, 9.0, 9.0);
    assert_pushed(&step, [6.0, 1.0, 2.0], 4.0, 6, 144.0, 180.0);
    assert_pushed(&step, [2.0, 1.0, 6.0], -4.0, 6, 48.0, 92.0);
    let slot = less(&block, [3.0, -1.0, 2.0], 2.0, 9.0, 9.0);
    assert_pushed(&slot, [3.0, 1.0, 4.0], 2.0, 6, 144.0, 180.0);
}
