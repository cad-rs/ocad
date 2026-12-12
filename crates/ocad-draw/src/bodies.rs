//! Primitive `Body` construction over `ocad-build` (moved here from the old
//! xtask draw driver): the two shapes the boolean grid and the geometry grid
//! are built from.
//!
//! Construction notes carried from the bring-up (do not regress):
//! the box's six outward labels must agree with the corner loops (the
//! dynamic `sense` below), and the cylinder keeps the STEP form — two
//! seam-split half walls plus two full-circle caps whose rings REUSE the
//! walls' half arcs. Equal-coordinate coplanar bases trigger
//! DegenerateContact, so placements avoid them.

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{Circle3, Line3, Plane};
use ocad_math::Tolerances;
use ocad_topo::{EdgeUse, FaceUse, Loop};

pub fn t() -> Tolerances {
    Tolerances::spike()
}

/// Axis-aligned box `lo..hi`, loops CCW around each outward normal
/// (sense true everywhere).
pub fn box_body(lo: [f64; 3], hi: [f64; 3]) -> Body {
    let t = t();
    let corners = [
        [lo[0], lo[1], lo[2]],
        [hi[0], lo[1], lo[2]],
        [hi[0], hi[1], lo[2]],
        [lo[0], hi[1], lo[2]],
        [lo[0], lo[1], hi[2]],
        [hi[0], lo[1], hi[2]],
        [hi[0], hi[1], hi[2]],
        [lo[0], hi[1], hi[2]],
    ];
    let mut b = BodyBuilder::new();
    let v: Vec<_> = corners
        .iter()
        .map(|c| b.add_vertex(Point3::new(c[0], c[1], c[2])))
        .collect();
    // The 12 edges as (corner pair, edge id) in edge-storage direction.
    let pairs = [
        (0usize, 1usize),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ];
    let mut edges = Vec::new();
    for (a, c) in pairs {
        let (pa, pc) = (corners[a], corners[c]);
        let dir = Vector3::new(pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]);
        let len = dir.norm();
        let e = b
            .add_edge(
                Curve3::Line(Line3::try_new(Point3::new(pa[0], pa[1], pa[2]), dir / len).unwrap()),
                (0.0, len),
                v[a],
                v[c],
                &t,
            )
            .unwrap();
        edges.push((a, c, e));
    }
    // (corners in CCW loop order seen from outside, outward normal)
    let faces: [([usize; 4], [f64; 3]); 6] = [
        ([3, 2, 1, 0], [0.0, 0.0, -1.0]),
        ([4, 5, 6, 7], [0.0, 0.0, 1.0]),
        ([0, 1, 5, 4], [0.0, -1.0, 0.0]),
        ([2, 3, 7, 6], [0.0, 1.0, 0.0]),
        ([0, 4, 7, 3], [-1.0, 0.0, 0.0]),
        ([1, 2, 6, 5], [1.0, 0.0, 0.0]),
    ];
    let mut out_faces = Vec::new();
    for (order, outward) in faces {
        let mut uses = Vec::new();
        for w in order.windows(2) {
            let (e, fwd) = edge_of(&edges, w[0], w[1]);
            uses.push(EdgeUse {
                edge: e,
                forward: fwd,
            });
        }
        let (e, fwd) = edge_of(&edges, order[3], order[0]);
        uses.push(EdgeUse {
            edge: e,
            forward: fwd,
        });
        // The parametrization follows the stored loop (STEP-style); the
        // sense flag records whether that parametrization normal agrees
        // with the outward direction.
        let p0 = Point3::new(
            corners[order[0]][0],
            corners[order[0]][1],
            corners[order[0]][2],
        );
        let p1 = Point3::new(
            corners[order[1]][0],
            corners[order[1]][1],
            corners[order[1]][2],
        );
        let p3 = Point3::new(
            corners[order[3]][0],
            corners[order[3]][1],
            corners[order[3]][2],
        );
        let u = (p1 - p0).normalize();
        let w = (p3 - p0).normalize();
        let n_out = Vector3::new(outward[0], outward[1], outward[2]);
        let sense = u.cross(&w).dot(&n_out) > 0.0;
        let face = b
            .add_face(
                Surface::Plane(plane_from(order, &corners)),
                sense,
                vec![Loop { uses }],
                &t,
            )
            .unwrap();
        out_faces.push(face);
    }
    finish(b, out_faces)
}

fn edge_of(
    edges: &[(usize, usize, ocad_topo::EdgeId)],
    a: usize,
    c: usize,
) -> (ocad_topo::EdgeId, bool) {
    for &(x, y, e) in edges {
        if (x == a && y == c) || (x == c && y == a) {
            return (e, x == a && y == c);
        }
    }
    unreachable!("box edge {a}-{c}");
}

/// The face plane from its first three loop corners; the parametrization
/// follows the loop so the sense flag records outward agreement.
fn plane_from(order: [usize; 4], corners: &[[f64; 3]]) -> Plane {
    let p0 = Point3::new(
        corners[order[0]][0],
        corners[order[0]][1],
        corners[order[0]][2],
    );
    let p1 = Point3::new(
        corners[order[1]][0],
        corners[order[1]][1],
        corners[order[1]][2],
    );
    let p3 = Point3::new(
        corners[order[3]][0],
        corners[order[3]][1],
        corners[order[3]][2],
    );
    let u = (p1 - p0).normalize();
    let w = (p3 - p0).normalize();
    // The loops wind CCW around the outward normal, so u x w = outward and
    // sense true agrees.
    Plane::try_new(p0, u, w).unwrap()
}

/// A vertical cylinder `r` at `(cx, cy)` spanning `z0..z1`, built the way
/// STEP loads one: two seam-split half walls plus two full-circle caps.
pub fn cylinder_body(cx: f64, cy: f64, r: f64, z0: f64, z1: f64) -> Body {
    let t = t();
    let mut b = BodyBuilder::new();
    let a0 = b.add_vertex(Point3::new(cx + r, cy, z0));
    let a1 = b.add_vertex(Point3::new(cx + r, cy, z1));
    let b0 = b.add_vertex(Point3::new(cx - r, cy, z0));
    let b1 = b.add_vertex(Point3::new(cx - r, cy, z1));
    let circle = |z: f64| {
        Circle3::try_new(
            Point3::new(cx, cy, z),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            r,
        )
        .unwrap()
    };
    let (cb0, ct0) = (circle(z0), circle(z1));
    let axis = Vector3::new(0.0, 0.0, 1.0);
    let ab1 = b
        .add_edge(
            Curve3::Circle(cb0.clone()),
            (0.0, std::f64::consts::PI),
            a0,
            b0,
            &t,
        )
        .unwrap();
    let ab2 = b
        .add_edge(
            Curve3::Circle(cb0),
            (std::f64::consts::PI, std::f64::consts::TAU),
            b0,
            a0,
            &t,
        )
        .unwrap();
    let at1 = b
        .add_edge(
            Curve3::Circle(ct0.clone()),
            (0.0, std::f64::consts::PI),
            a1,
            b1,
            &t,
        )
        .unwrap();
    let at2 = b
        .add_edge(
            Curve3::Circle(ct0),
            (std::f64::consts::PI, std::f64::consts::TAU),
            b1,
            a1,
            &t,
        )
        .unwrap();
    let ra = b
        .add_edge(
            Curve3::Line(Line3::try_new(Point3::new(cx + r, cy, z0), axis).unwrap()),
            (0.0, z1 - z0),
            a0,
            a1,
            &t,
        )
        .unwrap();
    let rb = b
        .add_edge(
            Curve3::Line(Line3::try_new(Point3::new(cx - r, cy, z0), axis).unwrap()),
            (0.0, z1 - z0),
            b0,
            b1,
            &t,
        )
        .unwrap();

    let surf = Surface::Cylinder(
        ocad_geom::Cylinder::try_new(
            Point3::new(cx, cy, z0),
            axis,
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            r,
        )
        .unwrap(),
    );
    let half1 = vec![
        EdgeUse {
            edge: ab1,
            forward: true,
        },
        EdgeUse {
            edge: rb,
            forward: true,
        },
        EdgeUse {
            edge: at1,
            forward: false,
        },
        EdgeUse {
            edge: ra,
            forward: false,
        },
    ];
    let half2 = vec![
        EdgeUse {
            edge: ab2,
            forward: true,
        },
        EdgeUse {
            edge: ra,
            forward: true,
        },
        EdgeUse {
            edge: at2,
            forward: false,
        },
        EdgeUse {
            edge: rb,
            forward: false,
        },
    ];
    let mut out_faces = Vec::new();
    for loop_ in [half1, half2] {
        out_faces.push(
            b.add_face(surf.clone(), true, vec![Loop { uses: loop_ }], &t)
                .unwrap(),
        );
    }
    // The cap loops share the walls' half arcs (the loaded form), so
    // wall and cap use each arc once per direction. The bottom cap faces
    // -z: its loop runs clockwise around the (X, Y) frame direction so the
    // winding agrees with the outward normal (the `sense=false` fact) —
    // measurement's divergence sums assume loops wound around the outward
    // normal, and an offset cap plane otherwise flips its volume share.
    let cap0 = vec![
        EdgeUse {
            edge: ab2,
            forward: false,
        },
        EdgeUse {
            edge: ab1,
            forward: false,
        },
    ];
    let cap1 = vec![
        EdgeUse {
            edge: at1,
            forward: true,
        },
        EdgeUse {
            edge: at2,
            forward: true,
        },
    ];
    out_faces.push(
        b.add_face(
            Surface::Plane(
                Plane::try_new(
                    Point3::new(cx, cy, z0),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                )
                .unwrap(),
            ),
            false,
            vec![Loop { uses: cap0 }],
            &t,
        )
        .unwrap(),
    );
    out_faces.push(
        b.add_face(
            Surface::Plane(
                Plane::try_new(
                    Point3::new(cx, cy, z1),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                )
                .unwrap(),
            ),
            true,
            vec![Loop { uses: cap1 }],
            &t,
        )
        .unwrap(),
    );
    finish(b, out_faces)
}

pub(crate) fn finish(mut b: BodyBuilder, faces: Vec<ocad_topo::FaceId>) -> Body {
    let shell = b
        .add_shell(
            faces
                .iter()
                .map(|f| FaceUse {
                    face: *f,
                    forward: true,
                })
                .collect(),
            &t(),
        )
        .unwrap();
    b.add_solid(shell).unwrap();
    b.build()
}

/// Conical frustum `r1` at `z0`, `r2` at `z1` (both > 0, r1 != r2), the
/// same seam-split construction as [`cylinder_body`]: two half walls on the
/// cone surface plus two caps whose rings reuse the walls' half arcs.
pub fn cone_body(cx: f64, cy: f64, r1: f64, r2: f64, z0: f64, z1: f64) -> Result<Body, String> {
    if r1 <= 0.0 || r2 <= 0.0 {
        return Err("cone_body needs positive radii (apex forms pending)".to_string());
    }
    if r1 == r2 || z1 == z0 {
        return Err("cone_body needs distinct radii and heights".to_string());
    }
    let t = t();
    let height = z1 - z0;
    // Apex where the radius collapses to zero: at z0 the wall radius is r1,
    // so the apex sits below (r1 > r2) or above (r1 < r2) the frustum.
    let delta_r = r2 - r1;
    let apex_z = z0 - r1 * height / delta_r;
    let semi_angle = (delta_r.abs() / height).atan();
    let mut b = BodyBuilder::new();
    let a0 = b.add_vertex(Point3::new(cx + r1, cy, z0));
    let b0 = b.add_vertex(Point3::new(cx - r1, cy, z0));
    let a1 = b.add_vertex(Point3::new(cx + r2, cy, z1));
    let b1v = b.add_vertex(Point3::new(cx - r2, cy, z1));
    let circle = |z: f64, r: f64| {
        Circle3::try_new(
            Point3::new(cx, cy, z),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            r,
        )
        .unwrap()
    };
    let (cb0, ct0) = (circle(z0, r1), circle(z1, r2));
    let ab1 = b
        .add_edge(
            Curve3::Circle(cb0.clone()),
            (0.0, std::f64::consts::PI),
            a0,
            b0,
            &t,
        )
        .unwrap();
    let ab2 = b
        .add_edge(
            Curve3::Circle(cb0),
            (std::f64::consts::PI, std::f64::consts::TAU),
            b0,
            a0,
            &t,
        )
        .unwrap();
    let at1 = b
        .add_edge(
            Curve3::Circle(ct0.clone()),
            (0.0, std::f64::consts::PI),
            a1,
            b1v,
            &t,
        )
        .unwrap();
    let at2 = b
        .add_edge(
            Curve3::Circle(ct0),
            (std::f64::consts::PI, std::f64::consts::TAU),
            b1v,
            a1,
            &t,
        )
        .unwrap();
    let ruling = |from: Point3<f64>, to: Point3<f64>| {
        let dir = Vector3::new(to.x - from.x, to.y - from.y, to.z - from.z);
        let len = dir.norm();
        (
            Curve3::Line(Line3::try_new(from, dir / len).unwrap()),
            (0.0, len),
        )
    };
    let (ra_curve, ra_range) = ruling(Point3::new(cx + r1, cy, z0), Point3::new(cx + r2, cy, z1));
    let (rb_curve, rb_range) = ruling(Point3::new(cx - r1, cy, z0), Point3::new(cx - r2, cy, z1));
    let ra = b.add_edge(ra_curve, ra_range, a0, a1, &t).unwrap();
    let rb = b.add_edge(rb_curve, rb_range, b0, b1v, &t).unwrap();

    let surf = Surface::Cone(
        ocad_geom::Cone::try_new(
            Point3::new(cx, cy, apex_z),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            semi_angle,
        )
        .map_err(|e| format!("cone surface: {e}"))?,
    );
    let half1 = vec![
        EdgeUse {
            edge: ab1,
            forward: true,
        },
        EdgeUse {
            edge: rb,
            forward: true,
        },
        EdgeUse {
            edge: at1,
            forward: false,
        },
        EdgeUse {
            edge: ra,
            forward: false,
        },
    ];
    let half2 = vec![
        EdgeUse {
            edge: ab2,
            forward: true,
        },
        EdgeUse {
            edge: ra,
            forward: true,
        },
        EdgeUse {
            edge: at2,
            forward: false,
        },
        EdgeUse {
            edge: rb,
            forward: false,
        },
    ];
    let mut out_faces = Vec::new();
    for loop_ in [half1, half2] {
        out_faces.push(
            b.add_face(surf.clone(), true, vec![Loop { uses: loop_ }], &t)
                .unwrap(),
        );
    }
    // The caps reuse the walls' half arcs (the loaded form); the bottom cap
    // faces -z and its ring runs clockwise (sense=false), the top faces +z
    // with sense=true — same winding contract as [`cylinder_body`].
    let cap0 = vec![
        EdgeUse {
            edge: ab2,
            forward: false,
        },
        EdgeUse {
            edge: ab1,
            forward: false,
        },
    ];
    let cap1 = vec![
        EdgeUse {
            edge: at1,
            forward: true,
        },
        EdgeUse {
            edge: at2,
            forward: true,
        },
    ];
    out_faces.push(
        b.add_face(
            Surface::Plane(
                Plane::try_new(
                    Point3::new(cx, cy, z0),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                )
                .unwrap(),
            ),
            false,
            vec![Loop { uses: cap0 }],
            &t,
        )
        .unwrap(),
    );
    out_faces.push(
        b.add_face(
            Surface::Plane(
                Plane::try_new(
                    Point3::new(cx, cy, z1),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                )
                .unwrap(),
            ),
            true,
            vec![Loop { uses: cap1 }],
            &t,
        )
        .unwrap(),
    );
    Ok(finish(b, out_faces))
}

#[cfg(test)]
mod cone_tests {
    use super::*;

    /// The frustum identity: r1=1 at z0=0, r2=2 at z1=1 has volume
    /// integral of pi (1+z)^2 dz over [0,1] = 7 pi / 3, exact through the
    /// cone arm of the measurement crate.
    #[test]
    fn frustum_volume_identity() {
        let body = cone_body(0.0, 0.0, 1.0, 2.0, 0.0, 1.0).unwrap();
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t()).unwrap();
        let expected = 7.0 * std::f64::consts::PI / 3.0;
        assert!(
            (volume - expected).abs() < 1e-9,
            "volume {volume} vs {expected}"
        );
        let area = ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &t()).unwrap();
        // pi (r1 + r2) slant + pi r1^2 + pi r2^2, slant = sqrt(2).
        let expected_area = 3.0 * std::f64::consts::PI * std::f64::consts::SQRT_2
            + std::f64::consts::PI
            + 4.0 * std::f64::consts::PI;
        assert!(
            (area - expected_area).abs() < 1e-9,
            "area {area} vs {expected_area}"
        );
    }

    /// The upward-widening mirror (apex above): r1=2 at z0=0, r2=1 at
    /// z1=1 integrates pi (2 - z)^2 dz over [0, 1] = 7 pi / 3 as well.
    #[test]
    fn widening_frustum_volume_identity() {
        let body = cone_body(0.0, 0.0, 2.0, 1.0, 0.0, 1.0).unwrap();
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t()).unwrap();
        let expected = 7.0 * std::f64::consts::PI / 3.0;
        assert!(
            (volume - expected).abs() < 1e-9,
            "volume {volume} vs {expected}"
        );
    }

    /// An off-origin apex (center (3, -2)): the per-face radial terms
    /// cancel across the seam-split halves and the volume stays exact.
    #[test]
    fn off_origin_frustum_volume_identity() {
        let body = cone_body(3.0, -2.0, 1.0, 2.0, 0.0, 1.0).unwrap();
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t()).unwrap();
        let expected = 7.0 * std::f64::consts::PI / 3.0;
        assert!(
            (volume - expected).abs() < 1e-9,
            "volume {volume} vs {expected}"
        );
    }
}
