use super::*;
use crate::boolean::BoolOp;
use crate::builder::boolean_with_builder;
use nalgebra::Matrix3;
use ocad_build::prim::cylinder_solid;
use std::f64::consts::{FRAC_PI_4, PI, TAU};

fn t() -> Tolerances {
    Tolerances::spike()
}

fn volume(body: &Body) -> f64 {
    ocad_topoalgo::solid_volume(body, SolidId(0), &t()).unwrap()
}

/// The edges of `body` whose points all pass `on`.
fn rims(body: &Body, on: impl Fn(Point3<f64>) -> bool) -> Vec<EdgeId> {
    (0..body.topo().len_edges() as u32)
        .map(EdgeId)
        .filter(|&edge| {
            let geometry = body.edge(edge).unwrap();
            (0..8).all(|k| {
                let s =
                    geometry.range.0 + (geometry.range.1 - geometry.range.0) * f64::from(k) / 8.0;
                on(geometry.curve.point(s).unwrap())
            })
        })
        .collect()
}

/// Every edge runs on the surfaces it bounds.
fn lies_together(result: &Body) {
    for face in (0..result.topo().len_faces() as u32).map(FaceId) {
        let surface = &result.face(face).unwrap().surface;
        for use_ in result
            .topo()
            .face_loops(face)
            .unwrap()
            .iter()
            .flat_map(|l| &l.uses)
        {
            let geometry = result.edge(use_.edge).unwrap();
            let (a, b) = geometry.range;
            for k in 0..=40 {
                let s = if k == 40 {
                    b
                } else {
                    a + (b - a) * f64::from(k) / 40.0
                };
                let p = geometry.curve.point(s).unwrap();
                let (u, v) = ocad_topoalgo::surface_to_uv(surface, p).unwrap();
                let gap = (surface.point(u, v).unwrap() - p).norm();
                assert!(gap < 2.0e-9, "{face:?} {:?} off by {gap}", use_.edge);
            }
        }
    }
}

fn run(body: &Body, edges: &[EdgeId], spec: BlendSpec) -> Body {
    let rims = classify::rims(body, edges, &t()).unwrap().unwrap();
    let result = {
        let sizes = asked(&rims, spec, None).unwrap();
        build(body, rims, &sizes, &t()).unwrap().unwrap()
    };
    lies_together(&result);
    result
}

/// Both ends of a cylinder in one call, its wall's seam cut at both: the
/// round and the bevel against Pappus.
#[test]
fn a_cylinders_two_rims_lose_the_turned_corner() {
    let (big, small, height) = (5.0, 1.25, 8.0);
    let body = cylinder_solid(big, height).unwrap();
    let edges = rims(&body, |p| {
        (p.x.hypot(p.y) - big).abs() < 1.0e-9 && p.z * (height - p.z) == 0.0
    });
    assert_eq!(edges.len(), 2);
    let plain = PI * big * big * height;

    let corner = small * small * (1.0 - FRAC_PI_4);
    let out = big - small + small / (6.0 * (1.0 - FRAC_PI_4));
    let round = run(&body, &edges, BlendSpec::Fillet { radius: small });
    let expected = plain - 2.0 * TAU * out * corner;
    assert!(
        (volume(&round) - expected).abs() < 1.0e-7,
        "{} {expected}",
        volume(&round)
    );

    let spec = BlendSpec::Chamfer(ChamferSpec::Symmetric(small));
    let bevel = run(&body, &edges, spec);
    let expected = plain - 2.0 * TAU * (big - small / 3.0) * 0.5 * small * small;
    assert!(
        (volume(&bevel) - expected).abs() < 1.0e-7,
        "{} {expected}",
        volume(&bevel)
    );
}

/// A pipe's branch: neither face is a plane, and the edge is a spline.
#[test]
fn a_branch_foot_is_filled_between_two_cylinders() {
    let turned = Matrix3::new(0.0, 0.0, 1.0, 0.0, -1.0, 0.0, 1.0, 0.0, 0.0);
    let run_ = ocad_build::transformed_body(
        &cylinder_solid(6.0, 30.0).unwrap(),
        &ocad_math::Rigid3::new(turned, Vector3::new(-15.0, 0.0, 0.0)),
    );
    let branch = cylinder_solid(3.0, 14.0).unwrap();
    let tee = boolean_with_builder(BoolOp::Fuse, &run_, &branch, &t()).unwrap();
    let foot = rims(&tee, |p| {
        (p.x.hypot(p.y) - 3.0).abs() < 1.0e-6 && (p.y.hypot(p.z) - 6.0).abs() < 1.0e-6
    });
    assert_eq!(foot.len(), 2);
    // The volume the conformance suite integrates for this tee on its own.
    let filled = run(&tee, &foot[..1], BlendSpec::Fillet { radius: 1.0 });
    assert!((volume(&filled) - 3_626.958_523_203).abs() < 1.0e-7);
}

/// One straight edge of a box, run out through both end faces.
#[test]
fn a_boxs_edge_is_cut_off_by_its_end_faces() {
    let body = ocad_build::prim::box_solid([0.0; 3], 4.0, 3.0, 6.0).unwrap();
    let edges = rims(&body, |p| p.x == 0.0 && p.y == 0.0);
    assert_eq!(edges.len(), 1);
    let r = 0.8;
    let round = run(&body, &edges, BlendSpec::Fillet { radius: r });
    let expected = 72.0 - r * r * (1.0 - FRAC_PI_4) * 6.0;
    assert!((volume(&round) - expected).abs() < 1.0e-8);
    let spec = BlendSpec::Chamfer(ChamferSpec::Symmetric(r));
    let bevel = run(&body, &edges, spec);
    assert!((volume(&bevel) - (72.0 - 0.5 * r * r * 6.0)).abs() < 1.0e-8);
}

/// A hole that lies wholly in the corner a round takes off is left to a
/// construction that can take it out.
#[test]
fn a_hole_in_the_wedge_is_not_passed_over() {
    let drill = ocad_build::transformed_body(
        &cylinder_solid(0.1, 8.0).unwrap(),
        &ocad_math::Rigid3::new(Matrix3::identity(), Vector3::new(0.3, 0.3, -1.0)),
    );
    let block = ocad_build::prim::box_solid([0.0; 3], 4.0, 3.0, 6.0).unwrap();
    let body = boolean_with_builder(BoolOp::Cut, &block, &drill, &t()).unwrap();
    let edges = rims(&body, |p| p.x == 0.0 && p.y == 0.0);
    let rims = classify::rims(&body, &edges, &t()).unwrap().unwrap();
    let spec = BlendSpec::Fillet { radius: 2.0 };
    let sizes = asked(&rims, spec, None).unwrap();
    assert!(build(&body, rims, &sizes, &t()).unwrap().is_none());
}

/// Half a cylinder's rim: an arc between the flat it was cut by and itself,
/// the round there against Pappus with the ends square to it.
#[test]
fn half_a_cylinders_rim_ends_on_the_flat() {
    let (big, r, height) = (5.0, 1.0, 4.0);
    let cutter = ocad_build::prim::box_solid([-9.0, -9.0, -1.0], 18.0, 9.0, 9.0).unwrap();
    let body = boolean_with_builder(
        BoolOp::Cut,
        &cylinder_solid(big, height).unwrap(),
        &cutter,
        &t(),
    )
    .unwrap();
    let edges = rims(&body, |p| {
        (p.x.hypot(p.y) - big).abs() < 1.0e-9 && (p.z - height).abs() < 1.0e-9
    });
    let round = run(&body, &edges, BlendSpec::Fillet { radius: r });
    let corner = r * r * (1.0 - FRAC_PI_4);
    let out = big - r + r / (6.0 * (1.0 - FRAC_PI_4));
    let expected = 0.5 * PI * big * big * height - PI * out * corner;
    assert!(
        (volume(&round) - expected).abs() < 1.0e-7,
        "{} {expected}",
        volume(&round)
    );
}

/// One foot edge of a square post on a ball: the bevel stands beside the
/// wall and ends on the planes of the walls round the corner, carried on past
/// them.
#[test]
fn a_foot_bevel_ends_on_the_next_walls_run_on() {
    let ball = ocad_build::transformed_body(
        &ocad_build::prim::sphere_solid(9.0).unwrap(),
        &ocad_math::Rigid3::identity(),
    );
    let post = ocad_build::transformed_body(
        &ocad_build::prim::box_solid([0.0; 3], 3.2, 3.2, 9.0).unwrap(),
        &ocad_math::Rigid3::new(Matrix3::identity(), Vector3::new(-1.6, -1.8, 2.7)),
    );
    let body = boolean_with_builder(BoolOp::Fuse, &ball, &post, &t()).unwrap();
    let edges = rims(&body, |p| {
        (p.x + 1.6).abs() < 1.0e-9 && (p.coords.norm() - 9.0).abs() < 1.0e-9
    });
    assert_eq!(edges.len(), 1);
    let spec = BlendSpec::Chamfer(ChamferSpec::Symmetric(0.6));
    let bevel = run(&body, &edges, spec);
    let gained = volume(&bevel) - volume(&body);
    assert!((gained - 0.5 * 0.36 * 3.2).abs() < 0.05, "{gained}");
}

/// A box's edge rounded by a ball that grows along it: `(1 - pi/4) r^2` off
/// each unit of length, whichever end it is named from.
#[test]
fn a_growing_round_takes_its_own_square_at_each_place() {
    let body = ocad_build::prim::box_solid([0.0; 3], 6.0, 5.0, 8.0).unwrap();
    let edge = rims(&body, |p| p.x == 0.0 && p.y == 0.0)[0];
    let (a, b) = (0.5, 1.5);
    let taken = (1.0 - FRAC_PI_4) * 8.0 * (a * a + a * b + b * b) / 3.0;
    for (from, radii) in [(0.0, [a, b]), (8.0, [b, a])] {
        let from = Point3::new(0.0, 0.0, from);
        let round = tapered(&body, edge, from, radii, &t()).unwrap().unwrap();
        let off = volume(&round) - (240.0 - taken);
        assert!(off.abs() < 1.0e-8, "{off}");
    }
    let middle = Point3::new(0.0, 0.0, 4.0);
    assert!(tapered(&body, edge, middle, [a, b], &t()).is_err());
}

/// Two edges of a box, by parabolas: each cuts a third of its corner's
/// triangle of legs `d`, `d^2 / 6`.
#[test]
fn parabolas_leave_a_third_of_the_corner() {
    let body = ocad_build::prim::box_solid([0.0; 3], 6.0, 5.0, 8.0).unwrap();
    let edges = rims(&body, |p| p.x == 0.0 && (p.y == 0.0 || p.y == 5.0));
    let d = 1.2;
    let upright: Vec<EdgeId> = edges
        .into_iter()
        .filter(|&edge| {
            let end = |v: Option<VertexId>| body.point(v.unwrap()).unwrap();
            let (a, b) = (body.topo().edge_start(edge), body.topo().edge_end(edge));
            (end(a).z - end(b).z).abs() > 1.0
        })
        .collect();
    assert_eq!(upright.len(), 2);
    let round = conic(&body, &upright, d, 0.5, &t()).unwrap().unwrap();
    let off = volume(&round) - (240.0 - 2.0 * 8.0 * d * d / 6.0);
    assert!(off.abs() < 1.0e-8, "{off}");
}

/// A box's edge by a smooth section: the area it takes off, by quadrature of
/// the section's own formula, at the weight its middle radius gives.
#[test]
fn a_smooth_round_follows_its_section() {
    let body = ocad_build::prim::box_solid([0.0; 3], 6.0, 5.0, 8.0).unwrap();
    let edge = rims(&body, |p| p.x == 0.0 && p.y == 0.0)[0];
    let r = 1.3;
    // At a square corner of legs `r` the weight one half gives this radius.
    let (speed, turn) = (0.5 * (2.0 + 0.5 / 0.5625), 3.0 / 0.5625 + 0.25 / 0.421875);
    let center = r * speed * speed * 2.0_f64.sqrt() / turn;
    let round = smooth(&body, &[edge], r, center, &t()).unwrap().unwrap();
    let w = 0.5;
    let at = |s: f64| {
        let (a, b) = ((1.0 - s).powi(3), s.powi(3));
        let f = a / (a + b);
        let (p, q) = (s / (1.0 - w + w * s), s * (1.0 - w) / (1.0 - w * s));
        (r * f * (1.0 - p), r * (1.0 - f) * q)
    };
    const N: usize = 20_000;
    let area: f64 = (0..N)
        .map(|k| {
            let (a, b) = (at(k as f64 / N as f64), at((k + 1) as f64 / N as f64));
            0.5 * (a.0 * b.1 - a.1 * b.0)
        })
        .sum();
    let off = volume(&round) - (240.0 - 8.0 * area);
    assert!(off.abs() < 1.0e-6, "{off}");
    // The section that takes off what the ball does, as wide at its middle as
    // the contract tells.
    let even = smooth(&body, &[edge], r, 1.389 * r, &t()).unwrap().unwrap();
    let taken = 240.0 - volume(&even);
    let ball = (1.0 - FRAC_PI_4) * r * r * 8.0;
    assert!((taken / ball - 1.0).abs() < 1.0e-3, "{taken} {ball}");
}

/// A rod of radius `r` along x from `from`.
fn rod(from: Vector3<f64>, r: f64, length: f64) -> Body {
    let turn = Matrix3::from_columns(&[Vector3::y(), Vector3::z(), Vector3::x()]);
    ocad_build::transformed_body(
        &cylinder_solid(r, length).unwrap(),
        &ocad_math::Rigid3::new(turn, from),
    )
}

fn line(a: [f64; 2], b: [f64; 2]) -> ocad_geom::Curve2 {
    let (a, b) = (nalgebra::Point2::from(a), nalgebra::Point2::from(b));
    ocad_geom::Curve2::Trimmed(Box::new(ocad_geom::TrimmedCurve2 {
        basis: ocad_geom::Curve2::Line(ocad_geom::Line2::try_new(a, b - a).unwrap()),
        u1: 0.0,
        u2: (b - a).norm(),
        sense: true,
    }))
}

fn prism(
    base: ocad_geom::Plane,
    outline: Vec<ocad_geom::Curve2>,
    along: Vector3<f64>,
    height: f64,
) -> Body {
    let profile = crate::Profile::new(base, vec![outline]);
    let options = crate::ExtrudeOptions::default();
    crate::extrude(&profile, along, height, &options, &t()).unwrap()
}

/// A round whose rail would run through a hole's rim or a rod's root rides it
/// instead. The volumes are the ones the conformance suite integrates.
#[test]
fn a_ball_rides_the_rim_that_stands_in_its_way() {
    let foot = |p: Point3<f64>| (p.x - 12.0).abs() < 1.0e-9 && p.z.abs() < 1.0e-9;
    let rod = rod(Vector3::new(9.0, 6.0, 3.25), 2.5, 8.0);
    let spec = BlendSpec::Fillet { radius: 1.5 };

    let block = ocad_build::prim::box_solid([0.0; 3], 12.0, 12.0, 9.0).unwrap();
    let body = boolean_with_builder(BoolOp::Fuse, &block, &rod, &t()).unwrap();
    let round = run(&body, &rims(&body, foot), spec);
    assert!((volume(&round) - 1_388.789_471_805).abs() < 1.0e-6);

    // The plate and the wall in one outline, for whole faces at the ends.
    let base = ocad_geom::Plane::try_new(Point3::origin(), Vector3::x(), Vector3::z()).unwrap();
    let corners = [
        [0.0, -4.0],
        [24.0, -4.0],
        [24.0, 0.0],
        [15.0, 0.0],
        [15.0, 9.0],
        [12.0, 9.0],
        [12.0, 0.0],
        [0.0, 0.0],
    ];
    let outline = (0..8)
        .map(|k| line(corners[k], corners[(k + 1) % 8]))
        .collect();
    let plate = prism(base, outline, Vector3::y(), 12.0);
    let body = boolean_with_builder(BoolOp::Cut, &plate, &rod, &t()).unwrap();
    let round = run(&body, &rims(&body, foot), spec);
    assert!((volume(&round) - 1_422.480_436_365).abs() < 1.0e-6);
}

/// The same on a wall bowed in plan.
#[test]
fn a_ball_rides_a_rods_root_on_a_bowed_wall() {
    let at = |x: f64, y: f64| nalgebra::Vector4::new(x, y, 0.0, 1.0);
    let bow = ocad_geom::BSplineCurve::try_new(
        2,
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        vec![at(10.0, 0.0), at(10.9, 5.0), at(10.0, 10.0)],
    )
    .unwrap();
    let base = ocad_geom::Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let outline = vec![
        line([0.0, 1.8], [10.0, 0.0]),
        ocad_geom::Curve2::Spline(bow),
        line([10.0, 10.0], [0.0, 8.2]),
        line([0.0, 8.2], [0.0, 1.8]),
    ];
    let room = prism(base, outline, Vector3::z(), 8.0);
    let rod = rod(Vector3::new(7.45, 5.0, 2.5), 2.0, 10.0);
    let body = boolean_with_builder(BoolOp::Fuse, &room, &rod, &t()).unwrap();
    let edges = rims(&body, |p| {
        p.z.abs() < 1.0e-9 && p.x > 10.0 - 1.0e-9 && p.x < 10.6
    });
    assert_eq!(edges.len(), 1);
    run(&body, &edges, BlendSpec::Fillet { radius: 1.0 });
    // An older construction would take it for a wall with nothing on it.
    let round = crate::fillet(&body, &edges, 1.0, &t()).unwrap();
    let volume = volume(&round);
    assert!((volume - 766.183_295_928).abs() < 1.0e-5, "{volume}");

    // The other way round: the ball outside, on the rim of a bore. The pocket's
    // end faces look back along the rim.
    let tub = ocad_build::transformed_body(
        &ocad_build::prim::box_solid([0.0; 3], 16.0, 14.0, 11.0).unwrap(),
        &ocad_math::Rigid3::new(Matrix3::identity(), Vector3::new(-2.0, -2.0, -3.0)),
    );
    let body = boolean_with_builder(BoolOp::Cut, &tub, &body, &t()).unwrap();
    let edges = rims(&body, |p| {
        p.z.abs() < 1.0e-9 && p.x > 10.0 - 1.0e-9 && p.x < 10.6
    });
    let round = crate::fillet(&body, &edges, 1.0, &t()).unwrap();
    let filled = self::volume(&round) - self::volume(&body);
    assert!((filled - 2.007_493_041).abs() < 1.0e-5, "{filled}");
}

/// A post of radius 6 and height 9, its seam turned away from the x axis.
fn post() -> Body {
    let turn = nalgebra::Rotation3::from_axis_angle(&Vector3::z_axis(), 2.0);
    ocad_build::transformed_body(
        &cylinder_solid(6.0, 9.0).unwrap(),
        &ocad_math::Rigid3::new(turn.into_inner(), Vector3::zeros()),
    )
}

/// A bore through a turned wall reaches into the round of its end: the round
/// is what boring the rounded post leaves, above and below the middle of the
/// section.
#[test]
fn a_bore_in_a_turned_wall_goes_on_through_the_round() {
    let end = |body: &Body| rims(body, |p| (p.z - 9.0).abs() < 1.0e-9);
    let round = crate::fillet(&post(), &end(&post()), 1.0, &t()).unwrap();
    for (r, z) in [(1.0, 7.3), (2.0, 6.9)] {
        let bore = rod(Vector3::new(2.0, 0.0, z), r, 9.0);
        let body = boolean_with_builder(BoolOp::Cut, &post(), &bore, &t()).unwrap();
        let after = crate::fillet(&body, &end(&body), 1.0, &t()).unwrap();
        lies_together(&after);
        let before = boolean_with_builder(BoolOp::Cut, &round, &bore, &t()).unwrap();
        let (found, expected) = (volume(&after), volume(&before));
        assert!((found - expected).abs() < 1.0e-7, "{r}: {found} {expected}");
    }
}

/// Where a rod's root or a bore's mouth takes the turned wall away from under
/// the ball, the ball falls out onto it. The volumes are integrals of the
/// reach of balls kept clear of what is left of the wall.
#[test]
fn a_ball_rides_a_root_or_a_mouth_on_a_turned_wall() {
    let post = post();
    let stub = rod(Vector3::new(2.0, 0.0, 6.9), 2.0, 9.0);
    let body = boolean_with_builder(BoolOp::Fuse, &post, &stub, &t()).unwrap();
    let edges = rims(&body, |p| (p.z - 9.0).abs() < 1.0e-9);
    let round = crate::fillet(&body, &edges, 1.0, &t()).unwrap();
    lies_together(&round);
    let taken = volume(&body) - volume(&round);
    assert!((taken - 7.384_983).abs() < 1.0e-5, "{taken}");

    let plate = ocad_build::transformed_body(
        &ocad_build::prim::box_solid([0.0; 3], 30.0, 30.0, 3.0).unwrap(),
        &ocad_math::Rigid3::new(Matrix3::identity(), Vector3::new(-15.0, -15.0, -3.0)),
    );
    let bore = rod(Vector3::new(2.0, 0.0, 2.1), 2.0, 9.0);
    let body = boolean_with_builder(BoolOp::Fuse, &post, &plate, &t()).unwrap();
    let body = boolean_with_builder(BoolOp::Cut, &body, &bore, &t()).unwrap();
    let edges = rims(&body, |p| {
        p.z.abs() < 1.0e-9 && (p.x.hypot(p.y) - 6.0).abs() < 1.0e-7
    });
    let round = crate::fillet(&body, &edges, 1.0, &t()).unwrap();
    lies_together(&round);
    let filled = volume(&round) - volume(&body);
    assert!((filled - 7.952_241).abs() < 1.0e-5, "{filled}");
}

/// It does not matter where the wall's seam runs, not even through the bore or
/// the rod in the round's way.
#[test]
fn a_seam_through_the_feature_moves_out_of_the_way() {
    let end = |body: &Body| rims(body, |p| (p.z - 9.0).abs() < 1.0e-9);
    let feature = rod(Vector3::new(2.0, 0.0, 6.9), 2.0, 9.0);
    for op in [BoolOp::Cut, BoolOp::Fuse] {
        let [clear, through] = [post(), cylinder_solid(6.0, 9.0).unwrap()].map(|post| {
            let body = boolean_with_builder(op, &post, &feature, &t()).unwrap();
            let round = crate::fillet(&body, &end(&body), 1.0, &t()).unwrap();
            lies_together(&round);
            volume(&round)
        });
        assert!((clear - through).abs() < 1.0e-8, "{clear} {through}");
    }
}

/// Boring a rounded barrel takes the same away wherever its seam runs: the
/// round's fitted face closes on itself there.
#[test]
fn a_bore_through_the_seam_of_a_fitted_round_is_cut() {
    let at = |x: f64, y: f64| nalgebra::Vector4::new(x, y, 0.0, 1.0);
    let bow = ocad_geom::BSplineCurve::try_new(
        2,
        vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        vec![at(5.5, 0.0), at(6.5, 4.5), at(5.5, 9.0)],
    )
    .unwrap();
    let base = ocad_geom::Plane::try_new(Point3::origin(), Vector3::x(), Vector3::z()).unwrap();
    let outline = vec![
        line([0.0, 0.0], [5.5, 0.0]),
        ocad_geom::Curve2::Spline(bow),
        line([5.5, 9.0], [0.0, 9.0]),
        line([0.0, 9.0], [0.0, 0.0]),
    ];
    let profile = crate::operations::Profile::new(base, vec![outline]);
    let barrel =
        crate::operations::revolve(&profile, Point3::origin(), Vector3::z(), TAU, &t()).unwrap();
    let end = rims(&barrel, |p| {
        (p.z - 9.0).abs() < 1.0e-9 && p.x.hypot(p.y) > 5.0
    });
    let round = crate::fillet(&barrel, &end, 1.0, &t()).unwrap();
    let whole = volume(&round);
    for (height, turns, want) in [
        (7.3, [-0.1, 1.1], 11.870_75),
        (7.5, [0.1, 1.1], 11.776_38),
        (7.9, [0.0, 0.02], 11.501_26),
    ] {
        let bore = rod(Vector3::new(2.0, 0.0, height), 1.0, 9.0);
        for turn in turns {
            let spin = nalgebra::Rotation3::from_axis_angle(&Vector3::z_axis(), turn);
            let motion = ocad_math::Rigid3::new(spin.into_inner(), Vector3::zeros());
            let bore = ocad_build::transformed_body(&bore, &motion);
            let bored = boolean_with_builder(BoolOp::Cut, &round, &bore, &t()).unwrap();
            let taken = whole - volume(&bored);
            assert!((taken - want).abs() < 1.0e-5, "{height} {turn}: {taken}");
        }
    }
}

/// A strip that closes on a seam with no curves of its own to tell the seam's
/// two sides apart.
#[test]
fn a_turned_spline_ring_knows_its_inside_once_rounded() {
    let controls = [
        (11.030056647916, 6.597754053302),
        (10.569401310833, 6.529342965611),
        (9.236067977500, 6.018104902425),
        (6.763932022500, 6.018104902425),
        (4.763932022500, 6.784961997204),
        (4.000000000000, 6.428571428571),
        (4.763932022500, 4.097943701010),
        (6.763932022500, 1.670417970790),
        (9.236067977500, 1.670417970790),
        (11.236067977500, 4.097943701010),
        (12.000000000000, 6.428571428571),
        (11.490711985000, 6.666165140993),
        (11.030056647916, 6.597754053302),
    ]
    .map(|(x, y)| nalgebra::Vector4::new(x, y, 0.0, 1.0));
    let knots = (0..17).map(|k| f64::from((k - 3).clamp(0, 10))).collect();
    let loop_ = ocad_geom::BSplineCurve::try_new(3, knots, controls.to_vec()).unwrap();
    let base = ocad_geom::Plane::try_new(Point3::origin(), Vector3::x(), Vector3::z()).unwrap();
    let profile =
        crate::operations::Profile::new(base, vec![vec![ocad_geom::Curve2::Spline(loop_)]]);
    let ring =
        crate::operations::revolve(&profile, Point3::origin(), Vector3::z(), TAU, &t()).unwrap();
    let level = 4.193_641_194_608_181;
    let block = ocad_build::transformed_body(
        &ocad_build::prim::box_solid([0.0; 3], 40.0, 40.0, 20.0).unwrap(),
        &ocad_math::Rigid3::new(
            Matrix3::identity(),
            Vector3::new(-20.0, -20.0, level - 20.0),
        ),
    );
    let body = boolean_with_builder(BoolOp::Common, &ring, &block, &t()).unwrap();
    let edges = rims(&body, |p| (p.z - level).abs() < 1.0e-7);
    assert_eq!(edges.len(), 2);
    for &edge in &edges {
        let round = crate::fillet(&body, &[edge], 0.5, &t()).unwrap();
        for (point, want) in [
            ([2.0, 0.5, 3.6], "Outside"),
            ([9.0, 0.5, 3.6], "Inside"),
            ([0.0, 9.7, 3.7], "Inside"),
            ([1.0, -2.8, 3.9], "Outside"),
        ] {
            let p = Point3::from(point);
            let class = ocad_topoalgo::classify_point(&round, SolidId(0), p, &t()).unwrap();
            assert_eq!(format!("{class:?}"), want, "{point:?}");
        }
    }
}

/// A box of half-width `half` with its corners rounded by `corner`.
fn rounded_box(half: f64, height: f64, corner: f64) -> Body {
    let flat = half - corner;
    let base = ocad_geom::Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
    let outline = (0..4)
        .flat_map(|k| {
            let (sin, cos) = [(0.0, 1.0), (1.0, 0.0), (0.0, -1.0), (-1.0, 0.0)][k];
            let at = |x: f64, y: f64| [x * cos - y * sin, x * sin + y * cos];
            let circle = ocad_geom::Circle2::try_new(
                nalgebra::Point2::from(at(flat, flat)),
                nalgebra::Vector2::new(cos, sin),
                None,
                corner,
            );
            let arc = ocad_geom::Curve2::Trimmed(Box::new(ocad_geom::TrimmedCurve2 {
                basis: ocad_geom::Curve2::Circle(circle.unwrap()),
                u1: 0.0,
                u2: 0.5 * PI,
                sense: true,
            }));
            [line(at(half, -flat), at(half, flat)), arc]
        })
        .collect();
    prism(base, outline, Vector3::z(), height)
}

/// What a ball of radius `r` leaves over one quarter of a square corner
/// rounded by `s < r`, above its centre: the two runs up to the contacts of
/// the ball of radius `s` that rolls along their crease, that ball between.
fn turned_corner(r: f64, s: f64) -> f64 {
    let contact = 1.0 - s / r;
    // The top of the rolling ball over a point: its section there is square
    // to the path of centres.
    let top = |a: f64, b: f64| {
        let side = |turn: f64| {
            let (sin, cos) = turn.sin_cos();
            let level = (r - s) * cos;
            let off = (s * s - (a - level).powi(2) - (b - level).powi(2)).max(0.0);
            (a + b - 2.0 * level) * sin - off.sqrt() * cos
        };
        // No centre further out than this has the point in its ball.
        let diff = 0.5 * (a - b);
        let reach = 0.5 * (a + b) - (0.5 * s * s - diff * diff).max(0.0).sqrt();
        let (mut lo, mut hi) = (0.0, (reach / (r - s)).clamp(0.0, 1.0).acos());
        for _ in 0..60 {
            let middle = 0.5 * (lo + hi);
            if side(middle) < 0.0 {
                lo = middle;
            } else {
                hi = middle;
            }
        }
        let (sin, cos) = lo.sin_cos();
        let level = (r - s) * cos;
        let off = s * s - (a - level).powi(2) - (b - level).powi(2);
        (r - s) * sin + off.max(0.0).sqrt()
    };
    const N: usize = 200;
    let simpson = |f: &dyn Fn(f64) -> f64, from: f64, to: f64| {
        let step = (to - from) / N as f64;
        let sum: f64 = (0..=N)
            .map(|k| {
                let weight = [2.0, 4.0][k % 2] - f64::from(u8::from(k % N == 0));
                weight * f(from + step * k as f64)
            })
            .sum();
        sum * step / 3.0
    };
    let wedge = |ratio: f64| {
        // Where the ray leaves the corner's own arc.
        let (square, half) = (1.0 + ratio * ratio, (r - s) * (1.0 + ratio));
        let rest = 2.0 * (r - s).powi(2) - s * s;
        let far = (half + (half * half - square * rest).sqrt()) / square;
        let along = |turn: f64| {
            let a = far * turn.sin();
            top(a, ratio * a) * a * far * turn.cos()
        };
        simpson(&along, 0.0, 0.5 * PI)
    };
    2.0 * (contact * r.powi(3) / 3.0 + simpson(&wedge, contact, 1.0))
}

/// A ball wider than the corners of the loop it runs round.
#[test]
fn a_ball_turns_a_corner_tighter_than_itself() {
    let (half, height, corner, r) = (5.0, 6.0, 0.6, 1.5);
    let body = rounded_box(half, height, corner);
    let top = rims(&body, |p| (p.z - height).abs() < 1.0e-9);
    assert_eq!(top.len(), 8);
    let round = chains::try_chains(&body, &top, r, &t()).unwrap().unwrap();
    lies_together(&round);
    let core = half - r;
    let below = (4.0 * half * half - (4.0 - PI) * corner * corner) * (height - r);
    let runs = 4.0 * core * core * r + 8.0 * core * PI * r * r / 4.0;
    let expected = below + runs + 4.0 * turned_corner(r, corner);
    let found = volume(&round);
    assert!((found - expected).abs() < 1.0e-5, "{found} {expected}");
}

/// A ball as wide as the corners only turns in them, and leaves itself there.
#[test]
fn a_ball_as_wide_as_a_corner_leaves_a_ball_in_it() {
    let (half, height, r) = (5.0, 6.0, 0.8);
    let body = rounded_box(half, height, r);
    let top = rims(&body, |p| (p.z - height).abs() < 1.0e-9);
    let round = chains::try_chains(&body, &top, r, &t()).unwrap().unwrap();
    lies_together(&round);
    let balls = (0..round.topo().len_faces() as u32)
        .filter(|&f| matches!(round.face(FaceId(f)).unwrap().surface, Surface::Sphere(_)))
        .count();
    assert_eq!(balls, 4);
    let flat = half - r;
    let slab = (4.0 * flat * flat + 8.0 * flat * r + PI * r * r) * (height - r);
    let rounded =
        4.0 * flat * flat * r + 8.0 * flat * PI * r * r / 4.0 + 2.0 * PI * r.powi(3) / 3.0;
    let found = volume(&round);
    assert!(
        (found - slab - rounded).abs() < 1.0e-9,
        "{found} {}",
        slab + rounded
    );
}

/// A block whose four walls lean in by `lean`, `half` wide at its top.
fn leaning_block(half: f64, height: f64, lean: f64) -> Body {
    let wide = half + height * lean.tan().max(0.0) + 1.0;
    let mut body = ocad_build::transformed_body(
        &ocad_build::prim::box_solid([0.0; 3], 2.0 * wide, 2.0 * wide, height).unwrap(),
        &ocad_math::Rigid3::new(Matrix3::identity(), Vector3::new(-wide, -wide, 0.0)),
    );
    for k in 0..4 {
        let turn =
            nalgebra::Rotation3::from_axis_angle(&Vector3::z_axis(), 0.5 * PI * f64::from(k));
        // A slab leaning on the wall's plane from outside.
        let tilt = nalgebra::Rotation3::from_axis_angle(&Vector3::y_axis(), -lean);
        let slab = ocad_build::prim::box_solid([0.0, -20.0, -20.0], 40.0, 40.0, 40.0).unwrap();
        let slab = ocad_build::transformed_body(
            &slab,
            &ocad_math::Rigid3::new(
                (turn * tilt).into_inner(),
                turn * Vector3::new(half, 0.0, height),
            ),
        );
        body = boolean_with_builder(BoolOp::Cut, &body, &slab, &t()).unwrap();
    }
    body
}

/// Rounding the uprights of a leaning block and then its top by one radius
/// comes to rounding them all at once; a wider upright leaves a pipe about an
/// ellipse, which stays the radius from the wall and the top.
#[test]
fn leaning_walls_hand_the_ball_on_along_the_line_they_touch_in() {
    let (half, height, r) = (4.0, 5.0, 0.8);
    for lean in [-0.17, 0.17, 0.5] {
        let block = leaning_block(half, height, lean);
        let wall = |p: Point3<f64>| half + (height - p.z) * f64::tan(lean);
        let uprights = rims(&block, |p| {
            (p.x.abs() - wall(p)).abs() < 1.0e-7 && (p.y.abs() - wall(p)).abs() < 1.0e-7
        });
        assert_eq!(uprights.len(), 4);
        let top = |body: &Body| rims(body, |p| (p.z - height).abs() < 1.0e-7);
        let every: Vec<EdgeId> = uprights.iter().copied().chain(top(&block)).collect();
        let at_once = crate::fillet(&block, &every, r, &t()).unwrap();
        let sides = crate::fillet(&block, &uprights, r, &t()).unwrap();
        let after = crate::fillet(&sides, &top(&sides), r, &t()).unwrap();
        lies_together(&after);
        let (found, expected) = (volume(&after), volume(&at_once));
        assert!(
            (found - expected).abs() < 1.0e-8,
            "{lean}: {found} {expected}"
        );

        let (wide, axis) = (1.5, {
            let corner = Vector3::new(-lean.tan(), -lean.tan(), 1.0);
            corner.normalize()
        });
        let sides = crate::fillet(&block, &uprights, wide, &t()).unwrap();
        let round = crate::fillet(&sides, &top(&sides), r, &t()).unwrap();
        lies_together(&round);
        // The upright's axis: `wide` in from both walls.
        let (sin, cos) = lean.sin_cos();
        let level = half + height * lean.tan() - wide / cos;
        let foot = Point3::new(level, level, 0.0);
        let mut pipes = 0;
        for face in (0..round.topo().len_faces() as u32).map(FaceId) {
            let surface = &round.face(face).unwrap().surface;
            let Surface::Spline(_) = surface else {
                continue;
            };
            let (p, du, dv) = surface.point_and_derivatives(0.4, 0.3).unwrap();
            if p.x < 0.0 || p.y < 0.0 {
                continue;
            }
            pipes += 1;
            let normal = du.cross(&dv).normalize();
            let center = [normal, -normal]
                .map(|n| p + n * r)
                .into_iter()
                .min_by(|a, b| a.z.total_cmp(&b.z))
                .unwrap();
            assert!((center.z - (height - r)).abs() < 1.0e-7, "{center:?} {sin}");
            let arm = center - foot;
            let off = (arm - axis * arm.dot(&axis)).norm();
            assert!((off - (wide - r)).abs() < 1.0e-7, "{lean}: {off}");
        }
        assert_eq!(pipes, 1);
    }
}

/// Turning a ball about its own axis moves its seam over the walls it cuts
/// and nothing else.
#[test]
fn a_balls_seam_may_cross_a_wall_near_its_edge() {
    let body = rounded_box(5.0, 6.0, 0.6);
    let taken = |angle: f64| {
        let turn = nalgebra::Rotation3::from_axis_angle(&Vector3::z_axis(), angle).into_inner();
        let ball = ocad_build::transformed_body(
            &ocad_build::prim::sphere_solid(3.0).unwrap(),
            &ocad_math::Rigid3::new(turn, Vector3::new(3.0, 3.0, 5.0)),
        );
        let cut = boolean_with_builder(BoolOp::Cut, &body, &ball, &t()).unwrap();
        volume(&body) - volume(&cut)
    };
    // The wall ends and the rounded corner starts at this angle.
    let crease = f64::atan2(1.4, 2.0);
    let whole = taken(PI);
    for off in [-1.0e-2, 2.0e-3, 1.0e-2] {
        let found = taken(crease + off);
        assert!((found - whole).abs() < 1.0e-6, "{off}: {found} {whole}");
    }
}

/// A cone's wall within a ball off its axis, against the lenses its level
/// sections make with the ball's.
#[test]
fn a_cone_in_a_ball_measures_its_curved_rim() {
    let cone = ocad_build::prim::cone_solid(
        0.546_449_095_228_884_2,
        2.025_771_496_974_259_7,
        9.602_529_044_553_99,
    )
    .unwrap();
    let ball = ocad_build::transformed_body(
        &ocad_build::prim::sphere_solid(4.242_701_117_460_159).unwrap(),
        &ocad_math::Rigid3::new(
            Matrix3::identity(),
            Vector3::new(0.960_932_3, 0.960_932_3, 1.757_384_343_947_483_7),
        ),
    );
    let shared = boolean_with_builder(BoolOp::Common, &cone, &ball, &t()).unwrap();
    let found = volume(&shared);
    assert!((found - 18.262_899_224_8).abs() < 1.0e-8, "{found}");
}
