//! Parts of a ball whose faces reach its poles, cut again.
#![allow(clippy::unwrap_used, clippy::expect_used, missing_docs)]

use std::f64::consts::PI;

use nalgebra::{Point3, Vector3};
use ocad_brep::Body;
use ocad_build::prim::{box_solid, sphere_solid};
use ocad_math::Tolerances;
use ocad_modeling::{BoolOp, Keep, SliceTool, boolean_with_builder, slice};
use ocad_topo::SolidId;
use ocad_topoalgo::solid_volume;

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn volume(body: &Body) -> f64 {
    solid_volume(body, SolidId(0), &T).unwrap()
}

/// Half a ball, split along the ball's seam and with both poles on its rim.
#[test]
fn half_a_ball_through_its_poles_cuts_anywhere() {
    let ball = sphere_solid(5.0).unwrap();
    let block = box_solid([0.0, -15.0, -15.0], 15.0, 30.0, 30.0).unwrap();
    let half = boolean_with_builder(BoolOp::Common, &ball, &block, &T).unwrap();
    let whole = 250.0 * PI / 3.0;
    assert!((volume(&half) - whole).abs() < 1.0e-6);
    for (normal, front) in [
        ([0.0, 0.0, 1.0], Some(0.5 * whole)),
        ([1.0, 0.0, 0.0], Some(PI * 2.5 * 2.5 * (15.0 - 2.5) / 3.0)),
        ([0.3, 0.5, 0.8], None),
        ([-0.2, 0.9, -0.4], None),
    ] {
        let tool = SliceTool::Plane {
            origin: Point3::new(2.5, 0.0, 0.0),
            normal: Vector3::from(normal).normalize(),
        };
        let cut = slice(&half, tool, Keep::Both, &T).unwrap();
        let halves = [cut.front.unwrap(), cut.behind.unwrap()].map(|part| volume(&part));
        assert!((halves[0] + halves[1] - whole).abs() < 1.0e-6, "{normal:?}");
        if let Some(front) = front {
            assert!((halves[0] - front).abs() < 1.0e-6, "{normal:?}");
        }
    }
}
