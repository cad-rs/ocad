//! Threads of several turns cut by solids about their axis, against the
//! profile's moment about it, and read by point and by mesh.
#![allow(clippy::unwrap_used)]

use std::f64::consts::TAU;

use nalgebra::{Point2, Point3, Rotation3, Vector2, Vector3};
use ocad_brep::Body;
use ocad_build::prim;
use ocad_geom::{Curve2, Line2, Plane, TrimmedCurve2};
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, Profile, boolean_with_builder, screw};
use ocad_tess::{TessellationParams, tessellate_body};
use ocad_topo::SolidId;
use ocad_topoalgo::classify::ClassifyCache;
use ocad_topoalgo::{PointClass, classify_point_cached};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};
/// The thread's profile as radius and height.
const OUTLINE: [[f64; 2]; 4] = [[3.0, 0.0], [4.0, 0.35], [4.0, 0.55], [3.0, 0.9]];
const PITCH: f64 = 1.25;
const TURNS: f64 = 6.0;

fn thread() -> Body {
    let side = |k: usize| {
        let (a, b) = (Point2::from(OUTLINE[k]), Point2::from(OUTLINE[(k + 1) % 4]));
        let along: Vector2<f64> = b - a;
        Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: Curve2::Line(Line2::try_new(a, along).unwrap()),
            u1: 0.0,
            u2: along.norm(),
            sense: true,
        }))
    };
    let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::z()).unwrap();
    let profile = Profile::new(plane, vec![(0..4).map(side).collect()]);
    let (rise, angle) = (PITCH / TAU, TURNS * TAU);
    screw(&profile, Point3::origin(), Vector3::z(), rise, angle, &T).unwrap()
}

fn lifted(body: &Body, by: f64) -> Body {
    let place = Rigid3::new(*Rotation3::identity().matrix(), Vector3::z() * by);
    ocad_build::transformed_body(body, &place)
}

fn volume(body: &Body) -> f64 {
    (0..body.topo().len_solids())
        .map(|k| {
            let solid = SolidId(u32::try_from(k).unwrap());
            ocad_topoalgo::solid_volume(body, solid, &T).unwrap()
        })
        .sum()
}

/// The profile's moment about the axis, of what lies where `held` is not
/// negative; `held` is linear.
fn moment(held: impl Fn([f64; 2]) -> f64) -> f64 {
    let mut kept = Vec::new();
    for k in 0..4 {
        let (a, b) = (OUTLINE[k], OUTLINE[(k + 1) % 4]);
        let (p, q) = (held(a), held(b));
        if p >= 0.0 {
            kept.push(a);
        }
        if (p < 0.0) != (q < 0.0) {
            let s = p / (p - q);
            kept.push([a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1])]);
        }
    }
    (0..kept.len())
        .map(|k| {
            let ([r, z], [s, y]) = (kept[k], kept[(k + 1) % kept.len()]);
            (r * y - s * z) * (r + s) / 6.0
        })
        .sum()
}

/// What a solid about the axis and the thread share, and the thread joined to
/// it and less it, all from the shared volume.
fn check(tool: &Body, shared: f64) -> Body {
    let thread = thread();
    let (whole, other) = (volume(&thread), volume(tool));
    assert!((whole - TURNS * TAU * moment(|_| 1.0)).abs() < 1.0e-6);
    let made = |op| boolean_with_builder(op, &thread, tool, &T).unwrap();
    let common = made(BoolOp::Common);
    for (body, want) in [
        (&common, shared),
        (&made(BoolOp::Fuse), whole + other - shared),
        (&made(BoolOp::Cut), whole - shared),
    ] {
        let got = volume(body);
        assert!((got - want).abs() < 2.0e-6 * want, "{got} against {want}");
    }
    common
}

#[test]
fn a_cylinder_takes_the_same_share_of_every_turn() {
    let core = lifted(&prim::cylinder_solid(3.5, 14.0).unwrap(), -2.0);
    check(&core, TURNS * TAU * moment(|[r, _]| 3.5 - r));
}

/// The radius of the cone at a height.
fn reach(z: f64) -> f64 {
    4.3 - 0.15 * z
}

fn tapered() -> Body {
    lifted(
        &prim::cone_solid(reach(-2.0), reach(10.0), 12.0).unwrap(),
        -2.0,
    )
}

#[test]
fn a_cone_runs_a_thread_out() {
    const STEPS: usize = 20_000;
    let step = TURNS / STEPS as f64;
    let shared: f64 = (0..STEPS)
        .map(|k| {
            let up = (k as f64 + 0.5) * step * PITCH;
            step * TAU * moment(|[r, z]| reach(z + up) - r)
        })
        .sum();
    let common = check(&tapered(), shared);

    let mesh = tessellate_body(&common, &TessellationParams::new(0.01, 0.5)).unwrap();
    assert!(mesh.errors.is_empty());
    assert!(mesh.triangles.len() < 20_000, "{}", mesh.triangles.len());

    let solids = u32::try_from(common.topo().len_solids()).unwrap();
    let mut caches: Vec<_> = (0..solids).map(|_| ClassifyCache::new()).collect();
    let mut within = 0;
    for k in 0..600_u32 {
        let k = f64::from(k) + 0.5;
        let (r, turn) = (2.9 + 1.2 * (k * 0.618_034).fract(), (k * 0.754_878).fract());
        let z = -0.2 + 8.7 * (k * 0.569_840).fract();
        let p = Point3::new(r * (turn * TAU).cos(), r * (turn * TAU).sin(), z);
        // How deep it lies in the profile of one of the turns, and the cone.
        let deep = (0..6)
            .map(|lap| {
                let up = z - (f64::from(lap) + turn) * PITCH;
                (r - 3.0)
                    .min(4.0 - r)
                    .min(up - 0.35 * (r - 3.0))
                    .min(0.9 - 0.35 * (r - 3.0) - up)
            })
            .fold(f64::NEG_INFINITY, f64::max)
            .min(reach(z) - r);
        if deep.abs() < 1.0e-3 {
            continue;
        }
        let inside = (0..solids).any(|s| {
            let cache = &mut caches[s as usize];
            classify_point_cached(&common, SolidId(s), p, &T, cache).unwrap() == PointClass::Inside
        });
        assert_eq!(inside, deep > 0.0, "{p} lies {deep} deep");
        within += usize::from(inside);
    }
    assert!(within > 100, "{within}");
}
