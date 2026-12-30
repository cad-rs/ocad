//! Solids already halved through their axis, cut again by planes through a
//! pole, an apex or a seam, and measured again after a STEP file.
#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use nalgebra::{Point2, Point3, Rotation3, Vector2, Vector3};
use ocad_brep::Body;
use ocad_build::prim;
use ocad_geom::{Circle2, Curve2, Line2, Plane, TrimmedCurve2};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{
    BoolOp, Keep, Profile, SliceTool, boolean_with_builder as boolean, revolve, slice,
};
use ocad_topo::SolidId;

const TOL: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn volume(body: &Body) -> f64 {
    (0..body.topo().len_solids())
        .map(|solid| ocad_topoalgo::solid_volume(body, SolidId(solid as u32), &TOL).unwrap())
        .sum()
}

fn close(got: f64, want: f64) {
    assert!((got - want).abs() < 1.0e-6 * want, "{got} against {want}");
}

fn line(a: [f64; 2], b: [f64; 2]) -> Curve2 {
    let (a, b) = (Point2::from(a), Point2::from(b));
    Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis: Curve2::Line(Line2::try_new(a, b - a).unwrap()),
        u1: 0.0,
        u2: (b - a).norm(),
        sense: true,
    }))
}

fn turned(outline: Vec<Curve2>) -> Body {
    let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::z()).unwrap();
    let profile = Profile::new(plane, vec![outline]);
    revolve(
        &profile,
        Point3::origin(),
        Vector3::z(),
        std::f64::consts::TAU,
        &TOL,
    )
    .unwrap()
}

/// An arc of radius 5 about `(-3, 0)`, turned about its chord.
fn lemon() -> Body {
    let half = 0.6_f64.acos();
    let circle = Circle2::try_new([-3.0, 0.0].into(), Vector2::x(), None, 5.0).unwrap();
    let arc = Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis: Curve2::Circle(circle),
        u1: -half,
        u2: half,
        sense: true,
    }));
    turned(vec![arc, line([0.0, 4.0], [0.0, -4.0])])
}

fn double_cone() -> Body {
    turned(vec![
        line([0.0, -4.0], [2.0, 0.0]),
        line([2.0, 0.0], [0.0, 4.0]),
        line([0.0, 4.0], [0.0, -4.0]),
    ])
}

/// The half space `x > 0` as far as these solids reach.
fn half_space() -> Body {
    prim::box_solid([0.0, -30.0, -30.0], 30.0, 60.0, 60.0).unwrap()
}

#[test]
fn a_half_cut_through_its_axis_again_leaves_a_wedge() {
    let whole = 4.0 / 3.0 * std::f64::consts::PI;
    let ball = (prim::sphere_solid(4.0).unwrap(), whole * 64.0);
    let cones = (double_cone(), whole * 8.0);
    let lemon = lemon();
    let lemon_volume = volume(&lemon);
    for (solid, all) in [ball, cones, (lemon, lemon_volume)] {
        let half = boolean(BoolOp::Common, &solid, &half_space(), &TOL).unwrap();
        close(volume(&half), all / 2.0);
        for degrees in [30.0_f64, 53.13, 90.0, 120.0] {
            let turn = Rotation3::from_axis_angle(&Vector3::z_axis(), degrees.to_radians());
            let tool = ocad_build::transformed_body(
                &half_space(),
                &Rigid3::new(turn.into_inner(), Vector3::zeros()),
            );
            let wedge = boolean(BoolOp::Common, &half, &tool, &TOL).unwrap();
            close(volume(&wedge), all * (180.0 - degrees) / 360.0);
        }
    }
}

/// The half's quarter faces lie at any turn of the longitude, one of them past
/// the whole turn.
#[test]
fn a_half_lemon_at_any_turn_is_cut_by_slanting_planes() {
    let lemon = lemon();
    let all = volume(&lemon);
    for degrees in [0.0_f64, 35.0, 90.0, 180.0, 270.0] {
        let turn = Rotation3::from_axis_angle(&Vector3::z_axis(), degrees.to_radians());
        let tool = ocad_build::transformed_body(
            &half_space(),
            &Rigid3::new(turn.into_inner(), Vector3::zeros()),
        );
        let half = boolean(BoolOp::Common, &lemon, &tool, &TOL).unwrap();
        for normal in [[-0.406, 0.0179, -0.9136], [1.0, 0.3, 1.0]] {
            let tool = SliceTool::Plane {
                origin: Point3::origin(),
                normal: turn * Vector3::from(normal),
            };
            let cut = slice(&half, tool, Keep::Both, &TOL).unwrap();
            let sum = volume(cut.front.as_ref().unwrap()) + volume(cut.behind.as_ref().unwrap());
            close(sum, all / 2.0);
        }
    }
}

#[test]
fn half_a_torus_is_cut_by_slanting_planes() {
    for (major, minor, normal) in [
        (
            5.16450430835194,
            2.213151546644508,
            [-0.3289, 0.928, 0.1749],
        ),
        (
            6.658254705238093,
            3.4136627645153204,
            [0.1987, -0.9111, 0.3612],
        ),
    ] {
        let torus = prim::torus_solid(major, minor).unwrap();
        let half = boolean(BoolOp::Common, &torus, &half_space(), &TOL).unwrap();
        let tool = SliceTool::Plane {
            origin: Point3::new(0.5 * (major + minor), 0.0, 0.0),
            normal: Vector3::from(normal),
        };
        let cut = slice(&half, tool, Keep::Both, &TOL).unwrap();
        let sum = volume(cut.front.as_ref().unwrap()) + volume(cut.behind.as_ref().unwrap());
        close(sum, (std::f64::consts::PI * minor).powi(2) * major);
    }
}

/// STEP writes a pole as a loop of its own: read back, it belongs in the loop
/// that passes it.
#[test]
fn a_half_lemon_keeps_its_volume_through_a_step_file() {
    let half = boolean(BoolOp::Common, &lemon(), &half_space(), &TOL).unwrap();
    let options = ocad_step::StepWriteOptions::default();
    let text = ocad_step::write_step(&[&half], &options).unwrap();
    let mut driver = ocad_step::Driver::new();
    let mut mapper = ocad_step::GeometryMapper::new();
    driver.feed(text.as_bytes(), &mut mapper).unwrap();
    driver.finish(&mut mapper).unwrap();
    let bodies = mapper
        .finalize()
        .unwrap()
        .instantiated_bodies(&TOL)
        .unwrap();
    assert_eq!(bodies.len(), 1);
    close(volume(&bodies[0]), volume(&half));
}

/// The tip of a cone standing on its base, inside a coaxial rod: its face runs
/// down the seam to the apex and back.
#[test]
fn a_cone_tip_cut_by_a_rod_has_a_closed_mesh() {
    let (bottom, height, radius) = (2.0, 6.0, 0.9);
    for radius in [radius, 1.5 * radius] {
        let cone = prim::cone_solid(bottom, 0.0, height).unwrap();
        let rod = prim::cylinder_solid(radius, height).unwrap();
        let common = boolean(BoolOp::Common, &cone, &rod, &TOL).unwrap();
        let tip = height * radius / bottom;
        let want = std::f64::consts::PI * radius * radius * (height - tip + tip / 3.0);
        close(volume(&common), want);
        let params = ocad_tess::TessellationParams::new(0.002, 0.1);
        let mesh = ocad_tess::tessellate_body(&common, &params).unwrap();
        assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
        let mut sides = std::collections::BTreeMap::new();
        let mut six_volumes = 0.0;
        let flips = ocad_tess::outward_face_flips(&mesh);
        let wound = mesh.faces.iter().zip(flips).flat_map(|(face, flip)| {
            mesh.triangles[face.start..face.start + face.count]
                .iter()
                .map(move |&[a, b, c]| if flip { [a, c, b] } else { [a, b, c] })
        });
        for triangle in wound {
            let [a, b, c] = triangle.map(|v| Vector3::from(mesh.vertices[v as usize]));
            six_volumes += a.dot(&b.cross(&c));
            for (from, to) in [(0, 1), (1, 2), (2, 0)] {
                *sides.entry((triangle[from], triangle[to])).or_insert(0_i32) += 1;
            }
        }
        let closed = sides
            .iter()
            .all(|(&(a, b), &n)| sides.get(&(b, a)) == Some(&n));
        assert!(closed);
        let off = (six_volumes / 6.0 - want).abs();
        assert!(off <= 0.01 * want, "{} {want}", six_volumes / 6.0);
    }
}
