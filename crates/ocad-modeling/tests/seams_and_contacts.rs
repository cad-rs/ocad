//! What a boolean leaves at seams and contacts, as the queries after it read
//! it: walls parted by the start of their angles, voids that touch the skin,
//! and faces a mesh has to close round a pole or in a thin lune.
#![allow(clippy::unwrap_used)]

use std::f64::consts::{FRAC_PI_2, PI};

use nalgebra::{Matrix3, Point2, Point3, Vector2, Vector3};
use ocad_brep::{Body, Surface};
use ocad_build::prim::{box_solid, cylinder_solid, sphere_solid, torus_solid};
use ocad_build::transformed_body;
use ocad_geom::{Circle2, Curve2, Line2, Plane, TrimmedCurve2};
use ocad_healing::{HealingOptions, analyze, unify_planar_faces};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, ExtrudeOptions, Profile, boolean_with_builder, extrude};
use ocad_tess::{TessellationParams, tessellate_body};
use ocad_topo::{FaceId, SolidId};
use ocad_topoalgo::{betti, solid_volume};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

fn volume(body: &Body) -> f64 {
    solid_volume(body, SolidId(0), &T).unwrap()
}

fn moved(body: &Body, by: [f64; 3]) -> Body {
    transformed_body(body, &Rigid3::new(Matrix3::identity(), Vector3::from(by)))
}

fn cut(body: &Body, tool: &Body) -> Body {
    boolean_with_builder(BoolOp::Cut, body, tool, &T).unwrap()
}

fn cylinders(body: &Body) -> usize {
    (0..body.topo().len_faces() as u32)
        .filter(|&f| matches!(body.face(FaceId(f)).unwrap().surface, Surface::Cylinder(_)))
        .count()
}

fn mesh_volume(body: &Body) -> f64 {
    let mesh = tessellate_body(body, &TessellationParams::new(0.01, 0.3)).unwrap();
    assert!(mesh.errors.is_empty(), "{:?}", mesh.errors);
    let at = |i: u32| Point3::from(mesh.vertices[i as usize]).coords;
    mesh.triangles
        .iter()
        .map(|&[a, b, c]| at(a).dot(&at(b).cross(&at(c))) / 6.0)
        .sum()
}

/// The void fills the tube's section, so it touches the skin along a whole
/// circle; the ring is one piece round it all the same.
#[test]
fn a_ball_as_wide_as_the_ring_it_is_cut_from_leaves_a_void() {
    let ring = torus_solid(6.0, 2.0).unwrap();
    assert_eq!(betti(&ring, &T).unwrap(), [1, 1, 0]);
    for radius in [2.0, 1.5] {
        let ball = moved(&sphere_solid(radius).unwrap(), [6.0, 0.0, 0.0]);
        let left = cut(&ring, &ball);
        assert_eq!(betti(&left, &T).unwrap(), [1, 1, 1], "radius {radius}");
    }
}

/// A rod with one side planed off and its top cut aslant: what is left of its
/// wall runs over the start of its angles.
#[test]
fn a_wall_parted_at_the_start_of_its_angles_is_made_one() {
    let rod = cylinder_solid(2.0, 10.0).unwrap();
    let planed = cut(
        &rod,
        &box_solid([-5.0, -5.0, -1.0], 4.0, 10.0, 12.0).unwrap(),
    );
    let (sin, cos) = 0.3f64.sin_cos();
    let turn = Matrix3::new(cos, 0.0, sin, 0.0, 1.0, 0.0, -sin, 0.0, cos);
    let lid = transformed_body(
        &box_solid([-10.0, -10.0, 0.0], 20.0, 20.0, 20.0).unwrap(),
        &Rigid3::new(turn, Vector3::new(0.0, 0.0, 6.0)),
    );
    let post = cut(&planed, &lid);
    assert_eq!(cylinders(&post), 2);
    let options = HealingOptions::new(T);
    let whole = unify_planar_faces(&post, &options).unwrap().body;
    assert_eq!(cylinders(&whole), 1);
    // Two sides, and an arc and a chord at either end.
    assert_eq!(whole.topo().len_edges(), 6);
    assert!(analyze(&whole, &options).is_valid());
    assert!((volume(&whole) - volume(&post)).abs() < 1.0e-6);
}

/// A slice off a rod so thin that each end's arc and chord are one segment
/// at the mesh's tolerance.
#[test]
fn a_slice_thinner_than_the_deflection_is_meshed() {
    let rod = cylinder_solid(1.0, 3.0).unwrap();
    let side = box_solid([-2.0, -2.0, -1.0], 1.0 + 4.0e-4, 4.0, 5.0).unwrap();
    let slice = boolean_with_builder(BoolOp::Common, &rod, &side, &T).unwrap();
    let got = mesh_volume(&slice);
    assert!(got > 0.5 * volume(&slice), "{got} {}", volume(&slice));
}

/// The ball's face runs over its pole beside a notch and has a hole besides.
#[test]
fn a_ball_with_a_notch_by_its_pole_and_a_flat_is_meshed() {
    let ball = sphere_solid(1.69).unwrap();
    let mut left = cut(
        &ball,
        &box_solid([-5.0, -5.0, -6.2], 10.0, 10.0, 5.0).unwrap(),
    );
    left = cut(&left, &box_solid([0.2, -1.43, 0.8], 5.0, 9.0, 5.0).unwrap());
    left = cut(
        &left,
        &box_solid([-5.0, -6.0, -5.0], 10.0, 4.432, 10.0).unwrap(),
    );
    let (got, want) = (mesh_volume(&left), volume(&left));
    assert!((got - want).abs() < 0.02 * want, "{got} {want}");
}

/// A slot-shaped bar through a tilted block: where the block's face leaves a
/// round end of the bar, its ellipse must run to the very vertex the end's
/// circle is cut at.
#[test]
fn a_section_ends_on_the_vertices_it_runs_to() {
    let (half, r) = (2.0512277543953736, 1.8468100590898269);
    let line = |from: [f64; 2], along: f64| {
        let line = Line2::try_new(Point2::from(from), Vector2::new(along, 0.0)).unwrap();
        arc_of(Curve2::Line(line), 0.0, 2.0 * half)
    };
    let end = |x: f64, from: f64| {
        let circle = Circle2::try_new(Point2::new(x, 0.0), Vector2::x(), None, r).unwrap();
        arc_of(Curve2::Circle(circle), from, from + PI)
    };
    let outline = vec![
        line([-half, -r], 1.0),
        end(half, -FRAC_PI_2),
        line([half, r], -1.0),
        end(-half, FRAC_PI_2),
    ];
    let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let bar = extrude(
        &Profile::new(plane, vec![outline]),
        Vector3::z(),
        10.275823442010816,
        &ExtrudeOptions::default(),
        &T,
    )
    .unwrap();
    let turn = Matrix3::from_columns(&[
        Vector3::new(0.6710588370994757, 0.6519602720068189, 0.3530266857838004),
        Vector3::new(0.0, -0.47615960922954675, 0.8793588724396686),
        Vector3::new(0.7414040984177923, -0.59010154233247, -0.3195311136433203),
    ]);
    let block = transformed_body(
        &box_solid([0.0; 3], 12.0, 12.0, 12.0).unwrap(),
        &Rigid3::new(
            turn,
            Vector3::new(-4.424234289335063, -0.738120605653853, -2.0849223439208866),
        ),
    );
    let both = boolean_with_builder(BoolOp::Fuse, &bar, &block, &T).unwrap();
    let defects = analyze(&both, &HealingOptions::new(T)).defects;
    assert!(defects.is_empty(), "{defects:?}");
}

fn arc_of(basis: Curve2, u1: f64, u2: f64) -> Curve2 {
    Curve2::Trimmed(Box::new(TrimmedCurve2 {
        basis,
        u1,
        u2,
        sense: true,
    }))
}
