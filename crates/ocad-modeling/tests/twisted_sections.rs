//! A disc wound many times round an axis: one side face of very many patches,
//! whose turns pass close by one another.
#![allow(clippy::unwrap_used, clippy::expect_used)]

use std::f64::consts::{FRAC_PI_4, TAU};

use nalgebra::{Point2, Point3, Vector2, Vector3, Vector4};
use ocad_brep::{Body, Curve3};
use ocad_geom::{BSplineCurve, Circle2, Curve2, Plane};
use ocad_math::Tolerances;
use ocad_modeling::{BoolOp, Profile, SweepOptions, boolean_with_builder, plane_section, sweep};
use ocad_topo::SolidId;
use ocad_topoalgo::query::distance_to_boundary;
use ocad_topoalgo::{face_area, solid_volume};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};
const ARM: f64 = 1.5;
const RADIUS: f64 = 0.5;
const TALL: f64 = 10.0;
const TURNS: f64 = 12.0;

/// A disc of radius [`RADIUS`] standing [`ARM`] off the axis, turned
/// [`TURNS`] times while it rises by [`TALL`].
fn wound() -> Body {
    let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let circle = Circle2::try_new(Point2::new(ARM, 0.0), Vector2::x(), None, RADIUS).unwrap();
    let profile = Profile::new(plane, vec![vec![Curve2::Circle(circle)]]);
    let poles = [0.0, 1.0, 2.0, 3.0].map(|k| Vector4::new(0.0, 0.0, TALL * k / 3.0, 1.0));
    let knots = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
    let path = BSplineCurve::try_new(3, knots.to_vec(), poles.to_vec()).unwrap();
    let options = SweepOptions { twist: TURNS * TAU };
    sweep(&profile, &[Curve3::Spline(path)], &options, &T).unwrap()
}

/// How far a point stands out from the disc at its own height.
fn out_of_disc(x: f64, y: f64, z: f64) -> f64 {
    let (sin, cos) = (TURNS * TAU * z / TALL).sin_cos();
    (x * cos + y * sin - ARM).hypot(y * cos - x * sin) - RADIUS
}

#[test]
fn slanted_cuts_hold_what_a_grid_of_points_does() {
    const GRID: u32 = 700;
    let body = wound();
    let middle = Point3::new(0.0, 0.0, 0.5 * TALL);
    for way in [[0.3, 0.2, 0.9], [0.6, 0.3, 0.74], [0.1, 0.05, 0.99]] {
        let normal = Vector3::from(way).normalize();
        let cut = plane_section(&body, middle, normal, &T).unwrap();
        let reach = ARM + RADIUS;
        let step = 2.0 * reach / f64::from(GRID);
        let places = (0..GRID).map(|k| (f64::from(k) + 0.5) * step - reach);
        let inside = places
            .clone()
            .flat_map(|x| places.clone().map(move |y| (x, y)))
            .filter(|&(x, y)| {
                let z = middle.z - (normal.x * x + normal.y * y) / normal.z;
                out_of_disc(x, y, z) < 0.0
            });
        let want = inside.count() as f64 * step * step / normal.z;
        let found = cut.expect("a cut").area;
        assert!((found - want).abs() < 0.01, "{way:?}: {found}, not {want}");
    }
}

#[test]
fn points_on_the_side_are_found_on_it() {
    let body = wound();
    for k in 0..60 {
        let (z, around) = (0.3 + 0.157 * f64::from(k), 0.7 * f64::from(k));
        let turned =
            nalgebra::Rotation3::from_axis_angle(&Vector3::z_axis(), TURNS * TAU * z / TALL);
        let (sin, cos) = around.sin_cos();
        let p = turned * Point3::new(ARM + RADIUS * cos, RADIUS * sin, z);
        let off = distance_to_boundary(&body, p, &T).unwrap();
        assert!(off < 1.0e-6, "{p:?} is {off:e} off");
    }
}

#[test]
fn its_measures_are_those_of_the_stacked_discs() {
    let body = wound();
    let volume = solid_volume(&body, SolidId(0), &T).unwrap();
    assert!((volume - FRAC_PI_4 * TALL).abs() < 1.0e-9, "{volume}");

    // A strip of the side at `a` round the disc leans by the speed of the
    // turning across the rim, `ARM sin a`.
    const STEPS: u32 = 4096;
    let speed = TURNS * TAU / TALL * ARM;
    let want = (0..STEPS).fold(0.0, |sum, k| {
        let a = TAU * f64::from(k) / f64::from(STEPS);
        sum + 1.0_f64.hypot(speed * a.sin())
    }) * TAU
        / f64::from(STEPS)
        * RADIUS
        * TALL;
    let shell = body.topo().solid_shell(SolidId(0)).unwrap();
    let faces = body.topo().shell_faces(shell).unwrap();
    let all: f64 = faces
        .iter()
        .map(|use_| face_area(&body, use_, &T).unwrap())
        .sum();
    let found = all - 2.0 * FRAC_PI_4;
    assert!((found - want).abs() < 1.0e-6, "{found}, not {want}");
}

fn placed(body: &Body) -> Body {
    let turn = nalgebra::Rotation3::from_euler_angles(0.4, 0.3, 0.2);
    let place = ocad_math::Rigid3::new(*turn.matrix(), Vector3::new(3.0, -1.0, 2.0));
    ocad_build::transformed_body(body, &place)
}

/// The volume of a body's shells, cavities counted against it.
fn volume(body: &Body) -> f64 {
    (0..body.topo().len_solids())
        .map(|k| solid_volume(body, SolidId(k as u32), &T).unwrap())
        .sum()
}

#[test]
fn a_tilted_block_round_it_takes_it_whole_or_keeps_its_hollow() {
    let origin = [-3.0, -3.0, -1.0];
    let block = ocad_build::prim::box_solid(origin, 6.0, 6.0, TALL + 2.0).unwrap();
    let (block, rod) = (placed(&block), placed(&wound()));
    let (whole, held) = (36.0 * (TALL + 2.0), FRAC_PI_4 * TALL);
    for (op, first, second, want) in [
        (BoolOp::Fuse, &block, &rod, whole),
        (BoolOp::Common, &rod, &block, held),
        (BoolOp::Cut, &rod, &block, 0.0),
        (BoolOp::Cut, &block, &rod, whole - held),
    ] {
        let made = boolean_with_builder(op, first, second, &T).unwrap();
        let found = volume(&made);
        assert!((found - want).abs() < 1.0e-6, "{op:?}: {found}, not {want}");
    }
}
