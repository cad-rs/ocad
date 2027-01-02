//! Rings whose tube just reaches the axis they turn about: every turn of the
//! tube passes through one point there, which has no angle of its own.
#![allow(clippy::unwrap_used)]

use std::collections::HashMap;
use std::f64::consts::{PI, TAU};

use nalgebra::{Point2, Point3, Vector2, Vector3};
use ocad_geom::{Circle2, Curve2, Plane, TrimmedCurve2};
use ocad_math::Tolerances;
use ocad_modeling::{Profile, revolve};
use ocad_tess::{TessellationParams, tessellate_body};

const T: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-9,
};

#[test]
fn a_part_ring_meshes_whole_at_any_turn() {
    for radius in [1.0, 1.15] {
        for turn in [0.5, 0.9, 1.0, 1.1, 1.5, 1.9].map(|half_turns| half_turns * PI) {
            let circle = Circle2::try_new(Point2::new(radius, 0.0), Vector2::x(), None, radius);
            let whole = Curve2::Trimmed(Box::new(TrimmedCurve2 {
                basis: Curve2::Circle(circle.unwrap()),
                u1: 0.0,
                u2: TAU,
                sense: true,
            }));
            let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::z()).unwrap();
            let profile = Profile::new(plane, vec![vec![whole]]);
            let ring = revolve(&profile, Point3::origin(), Vector3::z(), turn, &T).unwrap();

            let mesh = tessellate_body(&ring, &TessellationParams::new(0.001, 0.1)).unwrap();
            assert!(mesh.errors.is_empty(), "{turn}: {:?}", mesh.errors);
            let mut sides: HashMap<(u32, u32), i32> = HashMap::new();
            let mut volume = 0.0;
            for &[a, b, c] in &mesh.triangles {
                for (p, q) in [(a, b), (b, c), (c, a)] {
                    *sides.entry((p.min(q), p.max(q))).or_default() += if p < q { 1 } else { -1 };
                }
                let [a, b, c] = [a, b, c].map(|v| Vector3::from(mesh.vertices[v as usize]));
                volume += a.dot(&b.cross(&c)) / 6.0;
            }
            assert!(sides.values().all(|&way| way == 0), "{turn}: an open mesh");
            // Pappus: the circle's area times the way its middle goes.
            let want = PI * radius.powi(3) * turn;
            assert!((volume / want - 1.0).abs() < 0.005, "{turn}: {volume}");
        }
    }
}
