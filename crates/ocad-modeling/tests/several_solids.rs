//! Plane slices of a body of several solids.
#![allow(clippy::unwrap_used)]

use nalgebra::{Point3, Vector3};
use ocad_brep::Body;
use ocad_build::prim::box_solid;
use ocad_math::Tolerances;
use ocad_modeling::{BoolOp, Keep, SliceError, SliceTool, boolean_with_builder, slice, solids_of};
use ocad_topo::SolidId;

const T: Tolerances = Tolerances {
    linear: 1.0e-9,
    angular: 1.0e-9,
};

fn volume(body: &Body) -> f64 {
    (0..body.topo().len_solids() as u32)
        .map(|s| ocad_topoalgo::solid_volume(body, SolidId(s), &T).unwrap())
        .sum()
}

#[test]
fn each_solid_is_sliced_or_goes_whole_to_its_side() {
    let long = box_solid([0.0; 3], 9.0, 1.0, 1.0).unwrap();
    let gap = |x| box_solid([x, -1.0, -1.0], 1.0, 3.0, 3.0).unwrap();
    let cut = |a: &Body, b: &Body| boolean_with_builder(BoolOp::Cut, a, b, &T).unwrap();
    let three = cut(&cut(&long, &gap(2.0)), &gap(6.0));
    let volumes: Vec<f64> = solids_of(&three, &T).unwrap().iter().map(volume).collect();
    assert_eq!(volumes.len(), 3);
    assert!((volumes.iter().sum::<f64>() - 7.0).abs() < 1.0e-12);

    let at = |x: f64, keep| {
        let tool = SliceTool::Plane {
            origin: Point3::new(x, 0.0, 0.0),
            normal: Vector3::x(),
        };
        slice(&three, tool, keep, &T)
    };
    let through = at(4.0, Keep::Both).unwrap();
    let (front, behind) = (through.front.unwrap(), through.behind.unwrap());
    assert!((volume(&front) - 4.0).abs() < 1.0e-12);
    assert!((volume(&behind) - 3.0).abs() < 1.0e-12);
    assert_eq!(front.topo().len_solids(), 2);

    let between = at(2.5, Keep::Front).unwrap();
    assert!(between.behind.is_none());
    assert!((volume(&between.front.unwrap()) - 5.0).abs() < 1.0e-12);
    assert_eq!(
        at(20.0, Keep::Both).unwrap_err(),
        SliceError::ToolDoesNotDivide
    );
}
