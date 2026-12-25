//! Real-file boolean probe (WP0.5): set `OCAD_BOOL_PROBE` to a STEP file
//! (the as1 fixture `trj2_as1-pe-203.stp`) and run with
//! `cargo test -p ocad-modeling --test real_file_boolean -- --ignored --nocapture`.
//!
//! Case A (cut): the as1 plate as placed, minus the as1 rod rotated
//! vertical and pushed through it. Case B (fuse): the plate fused with the
//! as1 L-bracket sunk through the plate's thickness. Both must keep
//! analytic types (G-01), satisfy exact volume identities, and agree with
//! the point classifier everywhere off the operands' boundaries.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_brep::Body;
use ocad_math::{Rigid3, Tolerances};
use ocad_step::{Driver, GeometryMapper, MappedFile, solid_body};
use ocad_topo::SolidId;
use ocad_topoalgo::PointClass;

fn tols() -> Tolerances {
    Tolerances::spike()
}

/// Loads the fixture file.
fn load(path: &str) -> MappedFile {
    let bytes = std::fs::read(path).expect("read probe file");
    let mut driver = Driver::new();
    let mut mapper = GeometryMapper::new();
    for chunk in bytes.chunks(64 * 1024) {
        driver.feed(chunk, &mut mapper).expect("feed");
    }
    driver.finish(&mut mapper).expect("finish");
    mapper.finalize().expect("finalize")
}

/// Deterministic pseudo-random samples for the cross-check.
struct Lcg(u64);

impl Lcg {
    fn next(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((self.0 >> 11) as f64) / ((1u64 << 53) as f64)
    }
}

/// The as1 plate as placed (identity rotation, its occurrence
/// translation), asserted exact: the box minus six cylindrical holes of
/// r = 5.
fn placed_plate(file: &MappedFile, t: &Tolerances) -> Body {
    let plate_local = solid_body(file, 749, t).expect("plate");
    let plate = ocad_build::transformed_body(
        &plate_local,
        &Rigid3::new(Matrix3::identity(), Vector3::new(-50.0, -20.0, 0.0)),
    );
    let v = ocad_topoalgo::solid_volume(&plate, SolidId(0), t).unwrap();
    let expected = 180.0 * 20.0 * 150.0 - 6.0 * std::f64::consts::PI * 25.0 * 20.0;
    assert!(
        (v - expected).abs() < 1e-6 * expected,
        "plate volume {v} vs exact {expected}"
    );
    plate
}

/// Surface kinds histogram of a body, for the probe report.
fn kinds(body: &Body) -> String {
    let (mut planes, mut cylinders, mut other) = (0usize, 0usize, 0usize);
    for i in 0..body.topo().len_faces() {
        match body
            .face(ocad_topo::FaceId(i as u32))
            .expect("face")
            .surface
        {
            ocad_brep::Surface::Plane(_) => planes += 1,
            ocad_brep::Surface::Cylinder(_) => cylinders += 1,
            _ => other += 1,
        }
    }
    format!("planes {planes}, cylinders {cylinders}, other {other}")
}

/// G-01: every result face keeps an analytic surface.
fn assert_analytic_faces(result: &Body) {
    for i in 0..result.topo().len_faces() {
        let geometry = result.face(ocad_topo::FaceId(i as u32)).expect("face");
        assert!(
            matches!(
                geometry.surface,
                ocad_brep::Surface::Plane(_) | ocad_brep::Surface::Cylinder(_)
            ),
            "G-01 violated: non-analytic result surface"
        );
    }
}

/// Cross-checks the result classification against `expected(inside_a,
/// inside_b)` on deterministic samples, wherever all three classifications
/// answer strictly off the boundaries.
fn cross_check(
    result: &Body,
    a: &Body,
    b: &Body,
    t: &Tolerances,
    mut window: impl FnMut(&mut Lcg) -> Point3<f64>,
    expected: impl Fn(PointClass, PointClass) -> PointClass,
) -> u32 {
    let mut rng = Lcg(0x853c_49e6_748f_ea9b);
    let mut checked = 0u32;
    while checked < 3000 {
        let p = window(&mut rng);
        let in_a = ocad_topoalgo::classify_point(a, SolidId(0), p, t).unwrap();
        let in_b = ocad_topoalgo::classify_point(b, SolidId(0), p, t).unwrap();
        let in_result = ocad_topoalgo::classify_point(result, SolidId(0), p, t).unwrap();
        if in_a == PointClass::OnBoundary
            || in_b == PointClass::OnBoundary
            || in_result == PointClass::OnBoundary
        {
            continue; // boundary-adjacent sample, skip
        }
        let want = expected(in_a, in_b);
        assert_eq!(
            in_result, want,
            "classification disagreement at {p:?}: result {in_result:?} vs {want:?}"
        );
        checked += 1;
    }
    checked
}

#[test]
#[ignore = "external-file probe; set OCAD_BOOL_PROBE"]
#[allow(clippy::print_stdout, clippy::unwrap_used, clippy::panic)]
fn as1_cut_plate_by_rod() {
    // Without the external file there is nothing to probe; `ci --full`
    // runs every ignored test, so the probe returns instead of failing.
    let Ok(path) = std::env::var("OCAD_BOOL_PROBE") else {
        return;
    };
    let file = load(&path);
    let t = tols();

    let plate = placed_plate(&file, &t);
    let v_plate = ocad_topoalgo::solid_volume(&plate, SolidId(0), &t).unwrap();

    // The rod rotated vertical and pushed through the plate; exact operand
    // volume (pi r^2 h).
    let rod_local = solid_body(&file, 1984, &t).expect("rod");
    let quarter = Matrix3::new(0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    let rod = ocad_build::transformed_body(
        &rod_local,
        &Rigid3::new(quarter, Vector3::new(-100.0, -50.0, 40.0)),
    );
    let v_rod = ocad_topoalgo::solid_volume(&rod, SolidId(0), &t).unwrap();
    println!("V(plate) = {v_plate:.6}, V(rod) = {v_rod:.6}");
    let expected_rod = std::f64::consts::PI * 25.0 * 200.0;
    assert!((v_rod - expected_rod).abs() < 1e-6 * expected_rod);

    let result =
        ocad_modeling::boolean(ocad_modeling::BoolOp::Cut, &plate, &rod, &t).expect("boolean cut");
    let v_result = ocad_topoalgo::solid_volume(&result, SolidId(0), &t).unwrap();
    println!("V(result) = {v_result:.6}");

    // Exact identity: the rod crosses the plate fully, so the common is a
    // r = 5 cylinder of height 20.
    let expected_result = v_plate - std::f64::consts::PI * 25.0 * 20.0;
    assert!(
        (v_result - expected_result).abs() < 1e-6 * v_plate,
        "result volume {v_result} vs exact {expected_result}"
    );

    // G-01: analytic surfaces, and the face count is the plate's 18 plus
    // the rod wall's two kept bands.
    println!(
        "result faces: {} ({})",
        result.topo().len_faces(),
        kinds(&result)
    );
    assert_eq!(result.topo().len_faces(), 20, "plate 18 + rod wall 2");
    assert_analytic_faces(&result);

    let checked = cross_check(
        &result,
        &plate,
        &rod,
        &t,
        |rng| {
            Point3::new(
                -200.0 + rng.next() * 200.0,
                -45.0 + rng.next() * 90.0,
                -80.0 + rng.next() * 160.0,
            )
        },
        |in_plate, in_rod| {
            if in_plate == PointClass::Inside && in_rod == PointClass::Outside {
                PointClass::Inside
            } else {
                PointClass::Outside
            }
        },
    );
    println!("classification cross-check: {checked} samples, 0 disagreements");
}

#[test]
#[ignore = "external-file probe; set OCAD_BOOL_PROBE"]
#[allow(clippy::print_stdout, clippy::unwrap_used, clippy::panic)]
fn as1_fuse_plate_with_sunk_bracket() {
    // Without the external file there is nothing to probe; `ci --full`
    // runs every ignored test, so the probe returns instead of failing.
    let Ok(path) = std::env::var("OCAD_BOOL_PROBE") else {
        return;
    };
    let file = load(&path);
    let t = tols();

    let plate = placed_plate(&file, &t);
    let v_plate = ocad_topoalgo::solid_volume(&plate, SolidId(0), &t).unwrap();

    // The L-BRACKET rotated -90 degrees about x: the wall (100 x 10
    // section) crosses the plate's 20 thick y direction, flange hanging
    // outside. Translation (-100, -57, 40) puts both slab faces through
    // the wall's plain section with the wall-hole axis off the slab face
    // (3 mm), so every pair intersects transversally — the axis-in-face
    // placement would be the degenerate family the spike rejects. The
    // fillets and flange stay outside the slab; the wall band sits between
    // the bolt-hole rows. The common is the 100 x 20 x 10 wall column
    // minus the hole void's partial cylinder inside the slab.
    let bracket_local = solid_body(&file, 1457, &t).expect("bracket");
    let quarter = Matrix3::new(1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, -1.0, 0.0);
    let bracket = ocad_build::transformed_body(
        &bracket_local,
        &Rigid3::new(quarter, Vector3::new(-100.0, -57.0, 40.0)),
    );
    let v_bracket = ocad_topoalgo::solid_volume(&bracket, SolidId(0), &t).unwrap();
    println!("V(plate) = {v_plate:.6}, V(bracket) = {v_bracket:.6}");

    let result =
        ocad_modeling::boolean(ocad_modeling::BoolOp::Fuse, &plate, &bracket, &t).expect("fuse");
    let v_result = ocad_topoalgo::solid_volume(&result, SolidId(0), &t).unwrap();
    println!("V(result) = {v_result:.6}");

    // Inclusion-exclusion with the exact common: the wall column
    // 100 x 20 x 10 minus the hole void's part inside the slab — a
    // circular segment cut 3 mm off-center (r = 5): the segment area
    // beyond the slab face is r^2 acos(3/5) - 3 sqrt(r^2 - 3^2).
    let cap = 25.0 * (3.0f64 / 5.0).acos() - 3.0 * 16.0f64.sqrt();
    let common = 100.0 * 20.0 * 10.0 - 10.0 * (25.0 * std::f64::consts::PI - cap);
    let expected_result = v_plate + v_bracket - common;
    assert!(
        (v_result - expected_result).abs() < 1e-6 * v_plate,
        "result volume {v_result} vs exact {expected_result}"
    );

    println!(
        "result faces: {} ({})",
        result.topo().len_faces(),
        kinds(&result)
    );
    assert_analytic_faces(&result);

    let checked = cross_check(
        &result,
        &plate,
        &bracket,
        &t,
        |rng| {
            Point3::new(
                -200.0 + rng.next() * 200.0,
                -80.0 + rng.next() * 80.0,
                -90.0 + rng.next() * 180.0,
            )
        },
        |in_plate, in_bracket| {
            if in_plate == PointClass::Inside || in_bracket == PointClass::Inside {
                PointClass::Inside
            } else {
                PointClass::Outside
            }
        },
    );
    println!("classification cross-check: {checked} samples, 0 disagreements");
}
