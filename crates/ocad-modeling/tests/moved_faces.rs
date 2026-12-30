//! Faces moved rigidly and walls drafted, against closed-form volumes and
//! areas.
#![allow(clippy::unwrap_used)]

use nalgebra::{Matrix3, Point3, Rotation3, Unit, Vector3};
use ocad_brep::Body;
use ocad_build::prim::{box_solid, cylinder_solid};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, OperationError, boolean_with_builder, draft, move_faces};
use ocad_topo::{FaceId, SolidId};
use std::f64::consts::{FRAC_PI_2, PI};

const T: Tolerances = Tolerances {
    linear: 1.0e-9,
    angular: 1.0e-9,
};

fn measures(body: &Body) -> (f64, f64) {
    assert_eq!(body.topo().len_solids(), 1);
    (
        ocad_topoalgo::solid_volume(body, SolidId(0), &T).unwrap(),
        ocad_topoalgo::solid_area(body, SolidId(0), &T).unwrap(),
    )
}

fn assert_measures(body: &Body, volume: f64, area: f64) {
    let (v, a) = measures(body);
    assert!((v - volume).abs() < 1.0e-8, "volume {v}, not {volume}");
    assert!((a - area).abs() < 1.0e-8, "area {a}, not {area}");
}

fn at(body: &Body, points: &[[f64; 3]]) -> Vec<FaceId> {
    let find = |&p: &[f64; 3]| ocad_topoalgo::face_at(body, Point3::from(p), 1.0e-6, &T);
    points.iter().map(|p| find(p).unwrap().unwrap()).collect()
}

fn shift(x: f64, y: f64, z: f64) -> Rigid3 {
    Rigid3::new(Matrix3::identity(), Vector3::new(x, y, z))
}

fn moved(body: &Body, points: &[[f64; 3]], by: &Rigid3) -> Result<Body, OperationError> {
    move_faces(body, &at(body, points), by, &T)
}

fn drafted(body: &Body, points: &[[f64; 3]], angle: f64) -> Result<Body, OperationError> {
    let faces = at(body, points);
    draft(body, &faces, Point3::origin(), Vector3::z(), angle, &T)
}

fn cut(a: &Body, b: &Body) -> Body {
    boolean_with_builder(BoolOp::Cut, a, b, &T).unwrap()
}

fn post(x: f64, y: f64, radius: f64) -> Body {
    let post = cylinder_solid(radius, 4.0).unwrap();
    ocad_build::transformed_body(&post, &shift(x, y, -1.0))
}

fn plate() -> Body {
    box_solid([0.0; 3], 8.0, 6.0, 2.0).unwrap()
}

const SIDES: [[f64; 3]; 4] = [
    [0.0, 3.0, 1.0],
    [8.0, 3.0, 1.0],
    [4.0, 0.0, 1.0],
    [4.0, 6.0, 1.0],
];

#[test]
fn a_hole_slides_across_its_plate() {
    let drilled = cut(&plate(), &post(3.0, 3.0, 1.0));
    let slid = moved(&drilled, &[[4.0, 3.0, 1.0]], &shift(2.5, -1.0, 0.0)).unwrap();
    assert_measures(&slid, 96.0 - 2.0 * PI, 152.0 + 2.0 * PI);
    assert_eq!(at(&slid, &[[6.5, 2.0, 1.0]]).len(), 1);
}

#[test]
fn a_notch_slides_along_its_side() {
    let notched = cut(
        &plate(),
        &box_solid([3.0, 4.0, -1.0], 2.0, 3.0, 4.0).unwrap(),
    );
    let walls = [[3.0, 5.0, 1.0], [5.0, 5.0, 1.0], [4.0, 4.0, 1.0]];
    let slid = moved(&notched, &walls, &shift(2.0, 0.0, 0.0)).unwrap();
    assert_measures(&slid, 88.0, 152.0);
    assert_eq!(at(&slid, &[[7.0, 5.0, 1.0]]).len(), 1);
}

#[test]
fn a_top_with_a_hole_rises_and_sinks() {
    let drilled = cut(&plate(), &post(3.0, 3.0, 1.0));
    for rise in [-1.5, 0.75] {
        // The slide along the top's own plane changes nothing.
        let made = moved(&drilled, &[[6.0, 3.0, 2.0]], &shift(0.4, -0.3, rise)).unwrap();
        let h = 2.0 + rise;
        let sides = (28.0 + 2.0 * PI) * h;
        assert_measures(&made, (48.0 - PI) * h, 2.0 * (48.0 - PI) + sides);
    }
}

#[test]
fn a_side_leans_wherever_the_part_lies() {
    let lean = 0.25_f64;
    let hinge = Rotation3::from_axis_angle(&Vector3::y_axis(), lean);
    let foot = Vector3::new(8.0, 0.0, 0.0);
    let by = Rigid3::new(*hinge.matrix(), foot - hinge * foot);
    let run = 2.0 * lean.tan();
    let volume = 6.0 * (8.0 * 2.0 + run);
    let area = 6.0 * (8.0 + 8.0 + run + 2.0 + 2.0 / lean.cos()) + 2.0 * (16.0 + run);
    let axis = Unit::new_normalize(Vector3::new(0.3, -0.7, 0.5));
    for (turn, far) in [(0.0, 0.0), (1.1, 17.0), (2.4, -23.0)] {
        let turn = *Rotation3::from_axis_angle(&axis, turn).matrix();
        let pose = Rigid3::new(turn, Vector3::new(far, 0.7 * far, -far));
        let rotation = turn * by.rotation * turn.transpose();
        let to = turn * by.translation + pose.translation - rotation * pose.translation;
        let body = ocad_build::transformed_body(&plate(), &pose);
        let p = pose.apply_point(Point3::from(SIDES[1]));
        let made = moved(&body, &[[p.x, p.y, p.z]], &Rigid3::new(rotation, to)).unwrap();
        assert_measures(&made, volume, area);
    }
}

#[test]
fn a_face_moved_through_the_part_is_invalid() {
    for sink in [-2.01, -5.0] {
        let refused = moved(&plate(), &[[4.0, 3.0, 2.0]], &shift(0.0, 0.0, sink));
        assert!(matches!(refused, Err(OperationError::InvalidInput { .. })));
    }
}

#[test]
fn moves_that_need_another_topology_are_refused() {
    let unsupported = |made| matches!(made, Err(OperationError::UnsupportedGeometry { .. }));
    let holed = cut(&cut(&plate(), &post(2.0, 3.0, 1.0)), &post(6.0, 3.0, 1.0));
    let hole = [[3.0, 3.0, 1.0]];
    // Into the other hole, over the plate's edge, and off the plate.
    for x in [2.5, -1.5, 20.0] {
        assert!(unsupported(moved(&holed, &hole, &shift(x, 0.0, 0.0))));
    }
    // The plate's end past a hole: part of the solid would be left.
    let end = moved(&holed, &[SIDES[1]], &shift(-2.0, 0.0, 0.0));
    assert!(unsupported(end));
}

#[test]
fn walls_narrow_along_the_pull() {
    let angle = 0.2_f64;
    let (tan, h) = (angle.tan(), 2.0);
    let made = drafted(&plate(), &SIDES, angle).unwrap();
    let volume = 48.0 * h - 14.0 * tan * h * h + 4.0 * tan * tan * h.powi(3) / 3.0;
    let top = (8.0 - 2.0 * tan * h) * (6.0 - 2.0 * tan * h);
    let walls = 2.0 * (14.0 * h - 2.0 * tan * h * h) / angle.cos();
    assert_measures(&made, volume, 48.0 + top + walls);
}

#[test]
fn walls_that_meet_close_the_part() {
    // All four sides at 45 degrees make a hipped roof on the 6 by 6 by 6
    // block's floor, its apex at half the side.
    let block = box_solid([0.0; 3], 6.0, 6.0, 6.0).unwrap();
    let sides = [
        [0.0, 3.0, 3.0],
        [6.0, 3.0, 3.0],
        [3.0, 0.0, 3.0],
        [3.0, 6.0, 3.0],
    ];
    let roof = drafted(&block, &sides, 0.5 * FRAC_PI_2).unwrap();
    assert_measures(&roof, 36.0, 36.0 * (1.0 + 2.0_f64.sqrt()));
    let ridge = drafted(&block, &sides[..2], 0.5 * FRAC_PI_2).unwrap();
    let slopes = 2.0 * 18.0 * 2.0_f64.sqrt();
    assert_measures(&ridge, 54.0, 36.0 + slopes + 2.0 * 9.0);
}

#[test]
fn drafts_out_of_range_are_invalid() {
    let invalid = |made| matches!(made, Err(OperationError::InvalidInput { .. }));
    for angle in [0.0, -0.1, FRAC_PI_2, 1.7, f64::NAN] {
        assert!(invalid(drafted(&plate(), &SIDES[..1], angle)));
    }
    assert!(invalid(drafted(&plate(), &[[4.0, 3.0, 2.0]], 0.1)));
    assert!(invalid(drafted(&plate(), &[], 0.1)));
}
