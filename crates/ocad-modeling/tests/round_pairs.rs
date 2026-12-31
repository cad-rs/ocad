//! Blends along the crossing of two round solids that share no axis. The
//! volumes come from integrating the sections along the crossing, apart from
//! the kernel.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_brep::Body;
use ocad_build::prim;
use ocad_math::{Rigid3, Tolerances};
use ocad_modeling::{BoolOp, ChamferSpec, boolean_with_builder};
use ocad_topo::{EdgeId, SolidId};

const TOL: Tolerances = Tolerances {
    linear: 1.0e-9,
    angular: 1.0e-9,
};

fn moved(body: &Body, turn: Matrix3<f64>, by: [f64; 3]) -> Body {
    ocad_build::transformed_body(body, &Rigid3::new(turn, Vector3::from(by)))
}

fn close(body: &Body, want: f64) {
    let got = ocad_topoalgo::solid_volume(body, SolidId(0), &TOL).unwrap();
    assert!((got - want).abs() <= 1.0e-8 * want, "{got} {want}");
}

fn edge_at(body: &Body, p: Point3<f64>) -> EdgeId {
    let away = |edge: &EdgeId| {
        let geometry = body.edge(*edge).unwrap();
        if geometry.degenerated {
            return f64::INFINITY;
        }
        ocad_geom::project::curve_closest_point(&geometry.curve, geometry.range, p)
            .map_or(f64::INFINITY, |(_, d)| d)
    };
    (0..body.topo().len_edges() as u32)
        .map(EdgeId)
        .min_by(|a, b| away(a).total_cmp(&away(b)))
        .unwrap()
}

/// A cone that narrows upward has its axis pointing down on a left-handed
/// frame, so its surface's own normal points inward.
#[test]
fn a_cone_on_a_bar_is_blended_at_its_foot() {
    let lying = Matrix3::new(0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0);
    let bar = prim::cylinder_solid(8.0, 30.0).unwrap();
    let bar = moved(&bar, lying, [-15.0, 0.0, 0.0]);
    let cone = prim::cone_solid(4.0, 2.0, 6.0).unwrap();
    let cone = moved(&cone, Matrix3::identity(), [0.0, 0.0, 6.0]);
    let base = boolean_with_builder(BoolOp::Fuse, &bar, &cone, &TOL).unwrap();
    let foot = edge_at(&base, Point3::new(10.0 / 3.0, 0.0, 8.0));
    let round = ocad_modeling::fillet(&base, &[foot], 1.0, &TOL).unwrap();
    close(&round, 6131.270913650);
    let cut = ocad_modeling::chamfer(&base, &[foot], ChamferSpec::Symmetric(1.0), &TOL).unwrap();
    close(&cut, 6139.648908208);
}

/// The rod leaves the ball by two loops that no single side of it holds, and
/// the ball's seam has to pass between them.
#[test]
fn a_ball_is_blended_round_a_rod_off_its_centre() {
    let ball = prim::sphere_solid(10.0).unwrap();
    let rod = prim::cylinder_solid(3.0, 28.0).unwrap();
    let rod = moved(&rod, Matrix3::identity(), [4.0, 0.0, -14.0]);
    let (sin, cos) = 2.0_f64.sin_cos();
    let (x, y) = (4.0 + 3.0 * cos, 3.0 * sin);
    let on = Point3::new(x, y, (100.0 - x * x - y * y).sqrt());
    for (op, want) in [
        (BoolOp::Fuse, 4480.027567157),
        (BoolOp::Cut, 3668.803369897),
    ] {
        let base = boolean_with_builder(op, &ball, &rod, &TOL).unwrap();
        let round = ocad_modeling::fillet(&base, &[edge_at(&base, on)], 1.0, &TOL).unwrap();
        close(&round, want);
    }
}
