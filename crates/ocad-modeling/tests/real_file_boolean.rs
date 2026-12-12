//! Real-file boolean probe (WP0.5): set `OCAD_BOOL_PROBE` to a STEP file
//! (the as1 fixture `trj2_as1-pe-203.stp`) and run with
//! `cargo test -p ocad-modeling --test real_file_boolean -- --ignored --nocapture`.
//!
//! Case A (cut): the as1 plate as placed, minus the as1 rod rotated
//! vertical and pushed through it. The result must keep analytic types
//! (G-01), satisfy the exact volume identity
//! `V(plate - rod) = V(plate) - pi r^2 h`, and agree with the point
//! classifier everywhere off the operands' boundaries.

#![allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_math::{Rigid3, Tolerances};
use ocad_step::{Driver, GeometryMapper, MappedFile, solid_body};
use ocad_topo::SolidId;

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

#[test]
#[ignore = "external-file probe; set OCAD_BOOL_PROBE"]
#[allow(clippy::print_stdout, clippy::unwrap_used, clippy::panic)]
fn as1_cut_plate_by_rod() {
    let path = std::env::var("OCAD_BOOL_PROBE").expect("set OCAD_BOOL_PROBE");
    let file = load(&path);
    let t = tols();

    // Plate as placed (identity rotation, its occurrence translation); rod
    // rotated vertical and pushed through the plate.
    let plate_local = solid_body(&file, 749, &t).expect("plate");
    let plate = ocad_build::transformed_body(
        &plate_local,
        &Rigid3::new(Matrix3::identity(), Vector3::new(-50.0, -20.0, 0.0)),
    );
    let rod_local = solid_body(&file, 1984, &t).expect("rod");
    let quarter = Matrix3::new(0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0);
    let rod = ocad_build::transformed_body(
        &rod_local,
        &Rigid3::new(quarter, Vector3::new(-100.0, -50.0, 40.0)),
    );

    // Operand sanity: exact volumes (plate = box minus six cylindrical
    // holes of r = 5; rod = pi r^2 h).
    let v_plate = ocad_topoalgo::solid_volume(&plate, SolidId(0), &t).unwrap();
    let v_rod = ocad_topoalgo::solid_volume(&rod, SolidId(0), &t).unwrap();
    println!("V(plate) = {v_plate:.6}, V(rod) = {v_rod:.6}");
    let expected_plate = 180.0 * 20.0 * 150.0 - 6.0 * std::f64::consts::PI * 25.0 * 20.0;
    assert!(
        (v_plate - expected_plate).abs() < 1e-6 * expected_plate,
        "plate volume {v_plate} vs exact {expected_plate}"
    );
    let expected_rod = std::f64::consts::PI * 25.0 * 200.0;
    assert!((v_rod - expected_rod).abs() < 1e-6 * expected_rod);

    println!(
        "plate faces {} rod faces {}",
        plate.topo().len_faces(),
        rod.topo().len_faces()
    );
    for i in 0..rod.topo().len_faces() {
        let g = rod.face(ocad_topo::FaceId(i as u32)).unwrap();
        println!(
            "  rod face {i}: {}",
            match g.surface {
                ocad_brep::Surface::Plane(_) => "plane",
                ocad_brep::Surface::Cylinder(_) => "cylinder",
                _ => "other",
            }
        );
    }
    let g2 = plate.face(ocad_topo::FaceId(2)).unwrap();
    println!(
        "  plate face 2: {}",
        match g2.surface {
            ocad_brep::Surface::Plane(_) => "plane",
            ocad_brep::Surface::Cylinder(_) => "cylinder",
            _ => "other",
        }
    );

    // The boolean.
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

    // G-01: every result face keeps an analytic surface, and the face
    // count is the plate's 18 plus the rod wall's two kept bands.
    println!(
        "result faces: {} ({})",
        result.topo().len_faces(),
        kinds(&result)
    );
    assert_eq!(result.topo().len_faces(), 20, "plate 18 + rod wall 2");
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

    // Cross-check: result classification must agree with
    // (inside plate AND outside rod) wherever all three classify strictly.
    let mut rng = Lcg(0x853c49e6748fea9b);
    let mut checked = 0u32;
    while checked < 3000 {
        let p = Point3::new(
            -200.0 + rng.next() * 200.0,
            -45.0 + rng.next() * 90.0,
            -80.0 + rng.next() * 160.0,
        );
        use ocad_topoalgo::PointClass::*;
        let in_plate = ocad_topoalgo::classify_point(&plate, SolidId(0), p, &t).unwrap();
        let in_rod = ocad_topoalgo::classify_point(&rod, SolidId(0), p, &t).unwrap();
        let in_result = ocad_topoalgo::classify_point(&result, SolidId(0), p, &t).unwrap();
        if in_plate == OnBoundary || in_rod == OnBoundary || in_result == OnBoundary {
            continue; // boundary-adjacent sample, skip
        }
        let expected = if in_plate == Inside && in_rod == Outside {
            Inside
        } else {
            Outside
        };
        assert_eq!(
            in_result, expected,
            "classification disagreement at {p:?}: result {in_result:?} vs {expected:?}"
        );
        checked += 1;
    }
    println!("classification cross-check: {checked} samples, 0 disagreements");
}

/// Surface kinds histogram of a body, for the probe report.
fn kinds(body: &ocad_brep::Body) -> String {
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
