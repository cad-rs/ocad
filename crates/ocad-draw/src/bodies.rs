//! Primitive `Body` construction over `ocad-build` (moved here from the old
//! xtask draw driver): the two shapes the boolean grid and the geometry grid
//! are built from.
//!
//! Construction notes carried from the bring-up (do not regress):
//! the box's six outward labels must agree with the corner loops (the
//! dynamic `sense` below), and the cylinder keeps the reference form — ONE
//! wall face whose ring is the seam edge used twice plus the two closed
//! full-circle cap edges (2V/3E/3F), while the cone still carries the
//! seam-split form pending its apex handling. Equal-coordinate coplanar
//! bases trigger DegenerateContact, so placements avoid them.

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_build::BodyBuilder;
use ocad_geom::{Circle3, Cylinder, Line3, Plane};
use ocad_math::Tolerances;
use ocad_topo::{EdgeUse, FaceUse, Loop, Sense, VertexId};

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
    // The 12 edges in the reference box order: z, y, z, y per x edge,
    // then the four x edges.
    let pairs = [
        (0usize, 4usize),
        (4, 7),
        (3, 7),
        (0, 3),
        (1, 5),
        (5, 6),
        (2, 6),
        (1, 2),
        (0, 1),
        (4, 5),
        (3, 2),
        (7, 6),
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
        ([0, 4, 7, 3], [-1.0, 0.0, 0.0]),
        ([5, 1, 2, 6], [1.0, 0.0, 0.0]),
        ([0, 1, 5, 4], [0.0, -1.0, 0.0]),
        ([2, 3, 7, 6], [0.0, 1.0, 0.0]),
        ([0, 3, 2, 1], [0.0, 0.0, -1.0]),
        ([7, 4, 5, 6], [0.0, 0.0, 1.0]),
    ];
    let mut out_faces = Vec::new();
    for (face_index, (order, _outward)) in faces.into_iter().enumerate() {
        let mut uses = Vec::new();
        for w in order.windows(2) {
            let (e, fwd) = edge_of(&edges, w[0], w[1]);
            uses.push(EdgeUse {
                edge: e,
                sense: ocad_topo::Sense::from_bool(fwd),
            });
        }
        let (e, fwd) = edge_of(&edges, order[3], order[0]);
        uses.push(EdgeUse {
            edge: e,
            sense: ocad_topo::Sense::from_bool(fwd),
        });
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
        let (plane, plane_normal) = reference_box_plane(face_index, lo, hi);
        let sense = u.cross(&w).dot(&plane_normal) > 0.0;
        let face = b
            .add_face(Surface::Plane(plane), sense, vec![Loop { uses }], &t)
            .unwrap();
        out_faces.push(face);
    }
    finish(b, out_faces)
}

/// The reference box face plane frames: both faces of each axis pair keep
/// the positive axis normal and the same in-plane axes.
fn reference_box_plane(face_index: usize, lo: [f64; 3], hi: [f64; 3]) -> (Plane, Vector3<f64>) {
    let x = Vector3::new(1.0, 0.0, 0.0);
    let y = Vector3::new(0.0, 1.0, 0.0);
    let z = Vector3::new(0.0, 0.0, 1.0);
    let (origin, u, v, normal) = match face_index {
        0 => (Point3::new(lo[0], lo[1], lo[2]), z, -y, x),
        1 => (Point3::new(hi[0], lo[1], lo[2]), z, -y, x),
        2 => (Point3::new(lo[0], lo[1], lo[2]), z, x, y),
        3 => (Point3::new(lo[0], hi[1], lo[2]), z, x, y),
        4 => (Point3::new(lo[0], lo[1], lo[2]), x, y, z),
        _ => (Point3::new(lo[0], lo[1], hi[2]), x, y, z),
    };
    (Plane::try_new(origin, u, v).unwrap(), normal)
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

/// A vertical cylinder `r` at `(cx, cy)` spanning `z0..z1`, built the way
/// the reference primitive builds one: ONE wall face whose ring is the
/// seam edge used twice plus the two full-circle cap edges (closed edges
/// through the seam vertex), and two caps each bounded by the shared
/// full-circle edge. Two vertices, three edges, three faces.
///
/// The boolean pipeline cannot walk closed-edge arrangements yet (the
/// wire-splitting layer is being rebuilt bottom-up; see
/// docs/tech-selection.md 24), so the twelve-case boolean suite runs
/// against this form only after that layer lands.
pub fn cylinder_body(cx: f64, cy: f64, r: f64, z0: f64, z1: f64) -> Body {
    let t = t();
    let tau = std::f64::consts::TAU;
    let mut b = BodyBuilder::new();
    let v0 = b.add_vertex(Point3::new(cx + r, cy, z0));
    let v1 = b.add_vertex(Point3::new(cx + r, cy, z1));
    let circle = |z: f64| {
        Circle3::try_new(
            Point3::new(cx, cy, z),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            r,
        )
        .unwrap()
    };
    let axis = Vector3::new(0.0, 0.0, 1.0);
    let top = b
        .add_edge(Curve3::Circle(circle(z1)), (0.0, tau), v1, v1, &t)
        .unwrap();
    let seam = b
        .add_edge(
            Curve3::Line(Line3::try_new(Point3::new(cx + r, cy, z0), axis).unwrap()),
            (0.0, z1 - z0),
            v0,
            v1,
            &t,
        )
        .unwrap();
    let bottom = b
        .add_edge(Curve3::Circle(circle(z0)), (0.0, tau), v0, v0, &t)
        .unwrap();
    let surf = Surface::Cylinder(
        Cylinder::try_new(
            Point3::new(cx, cy, z0),
            axis,
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            r,
        )
        .unwrap(),
    );
    let wall = b
        .add_face(
            surf,
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: bottom,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: seam,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: top,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: seam,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            &t,
        )
        .unwrap();
    let cap0 = b
        .add_face(
            Surface::Plane(
                Plane::try_new(
                    Point3::new(cx, cy, z0),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                )
                .unwrap(),
            ),
            false,
            vec![Loop {
                uses: vec![EdgeUse {
                    edge: bottom,
                    sense: Sense::Reversed,
                }],
            }],
            &t,
        )
        .unwrap();
    let cap1 = b
        .add_face(
            Surface::Plane(
                Plane::try_new(
                    Point3::new(cx, cy, z1),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                )
                .unwrap(),
            ),
            true,
            vec![Loop {
                uses: vec![EdgeUse {
                    edge: top,
                    sense: Sense::Forward,
                }],
            }],
            &t,
        )
        .unwrap();
    finish(b, vec![wall, cap0, cap1])
}

pub(crate) fn finish(mut b: BodyBuilder, faces: Vec<ocad_topo::FaceId>) -> Body {
    let shell = b
        .add_shell(
            faces
                .iter()
                .map(|f| FaceUse {
                    face: *f,
                    sense: Sense::Forward,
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
/// The apex form (`pcone name R 0 H`): the lateral wall runs from the
/// base ring to one apex vertex, the top rim is a degenerated edge at
/// the apex (the reference's cone primitive carries a degenerated top
/// circle), and the body owns only the bottom cap.
fn apex_cone_body(cx: f64, cy: f64, r1: f64, z0: f64, z1: f64) -> Result<Body, String> {
    let t = t();
    let height = z1 - z0;
    let semi_angle = (r1 / height).atan();
    let mut b = BodyBuilder::new();
    let base = b.add_vertex(Point3::new(cx + r1, cy, z0));
    let apex = b.add_vertex(Point3::new(cx, cy, z1));
    let circle = Circle3::try_new(
        Point3::new(cx, cy, z0),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        r1,
    )
    .map_err(|e| format!("cone circle: {e}"))?;
    let bottom = b
        .add_edge(
            Curve3::Circle(circle),
            (0.0, std::f64::consts::TAU),
            base,
            base,
            &t,
        )
        .map_err(|e| format!("cone rim: {e}"))?;
    let seam_dir = Vector3::new(-r1, 0.0, height);
    let seam_len = seam_dir.norm();
    let seam = b
        .add_edge(
            Curve3::Line(
                Line3::try_new(Point3::new(cx + r1, cy, z0), seam_dir / seam_len).unwrap(),
            ),
            (0.0, seam_len),
            base,
            apex,
            &t,
        )
        .map_err(|e| format!("cone ruling: {e}"))?;
    let apex_edge = b
        .add_degenerated_edge(apex, &t)
        .map_err(|e| format!("cone apex rim: {e}"))?;
    let surf = Surface::Cone(
        ocad_geom::Cone::try_new(
            Point3::new(cx, cy, z1),
            Vector3::new(0.0, 0.0, -1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            semi_angle,
        )
        .map_err(|e| format!("cone surface: {e}"))?,
    );
    let wall = b
        .add_face(
            surf,
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: bottom,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: seam,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: apex_edge,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: seam,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            &t,
        )
        .map_err(|e| format!("cone wall: {e}"))?;
    let cap = b
        .add_face(
            Surface::Plane(
                Plane::try_new(
                    Point3::new(cx, cy, z0),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                )
                .map_err(|e| format!("cone cap: {e}"))?,
            ),
            false,
            vec![Loop {
                uses: vec![EdgeUse {
                    edge: bottom,
                    sense: Sense::Reversed,
                }],
            }],
            &t,
        )
        .map_err(|e| format!("cone cap: {e}"))?;
    Ok(finish(b, vec![wall, cap]))
}

/// The torus u-wedge (the `ptorus name R1 R2 angle` form): the lateral
/// face cut to `u in [0, w]` between the two diaphragm disks. Angles in
/// radians.
pub fn torus_wedge_body(major: f64, minor: f64, w: f64) -> Result<Body, String> {
    let t = t();
    if !(w > 1e-12 && w < std::f64::consts::TAU - 1e-12) {
        return Err("torus wedge: angle outside (0, 2 pi)".to_string());
    }
    let mut b = BodyBuilder::new();
    let (sin_w, cos_w) = (
        ocad_math::deterministic::sin(w),
        ocad_math::deterministic::cos(w),
    );
    let p0 = Point3::new(major + minor, 0.0, 0.0);
    let p1 = Point3::new((major + minor) * cos_w, (major + minor) * sin_w, 0.0);
    let v0 = b.add_vertex(p0);
    let v1 = b.add_vertex(p1);
    // The diaphragm v circles: full rings centered on the big circle.
    let ring_at = |center: nalgebra::Point3<f64>, radial: nalgebra::Vector3<f64>| {
        Circle3::try_new(center, radial, nalgebra::Vector3::new(0.0, 0.0, 1.0), minor)
            .map_err(|e| format!("torus wedge ring: {e}"))
    };
    let ring0 = ring_at(
        Point3::new(major, 0.0, 0.0),
        nalgebra::Vector3::new(1.0, 0.0, 0.0),
    )?;
    let ring1 = ring_at(
        Point3::new(major * cos_w, major * sin_w, 0.0),
        nalgebra::Vector3::new(cos_w, sin_w, 0.0),
    )?;
    let arc = Circle3::try_new(
        Point3::new(0.0, 0.0, 0.0),
        nalgebra::Vector3::new(1.0, 0.0, 0.0),
        nalgebra::Vector3::new(0.0, 1.0, 0.0),
        major + minor,
    )
    .map_err(|e| format!("torus wedge arc: {e}"))?;
    let c0 = b
        .add_edge(
            Curve3::Circle(ring0),
            (0.0, std::f64::consts::TAU),
            v0,
            v0,
            &t,
        )
        .map_err(|e| format!("torus wedge ring edge: {e}"))?;
    let c1 = b
        .add_edge(
            Curve3::Circle(ring1),
            (0.0, std::f64::consts::TAU),
            v1,
            v1,
            &t,
        )
        .map_err(|e| format!("torus wedge ring edge: {e}"))?;
    let arc_edge = b
        .add_edge(Curve3::Circle(arc), (0.0, w), v0, v1, &t)
        .map_err(|e| format!("torus wedge arc edge: {e}"))?;
    let torus = Surface::Torus(
        ocad_geom::Torus::try_new(
            Point3::new(0.0, 0.0, 0.0),
            nalgebra::Vector3::new(1.0, 0.0, 0.0),
            nalgebra::Vector3::new(0.0, 1.0, 0.0),
            nalgebra::Vector3::new(0.0, 0.0, 1.0),
            major,
            minor,
        )
        .map_err(|e| format!("torus wedge surface: {e}"))?,
    );
    // The lateral face: ring at u=0, arc forward, ring at u=w, arc back.
    let lateral_loop = vec![
        EdgeUse {
            edge: c0,
            sense: Sense::Forward,
        },
        EdgeUse {
            edge: arc_edge,
            sense: Sense::Forward,
        },
        EdgeUse {
            edge: c1,
            sense: Sense::Forward,
        },
        EdgeUse {
            edge: arc_edge,
            sense: Sense::Reversed,
        },
    ];
    let lateral = b
        .add_face(torus, true, vec![Loop { uses: lateral_loop }], &t)
        .map_err(|e| format!("torus wedge lateral: {e}"))?;
    // The diaphragm disks: plane faces bounded by their rings. The plane
    // at u = 0 is the xz half-plane through (major, 0, 0); at u = w the
    // rotated one.
    let diaphragm0 = b
        .add_face(
            Surface::Plane(
                ocad_geom::Plane::try_new(
                    Point3::new(major, 0.0, 0.0),
                    nalgebra::Vector3::new(1.0, 0.0, 0.0),
                    nalgebra::Vector3::new(0.0, 0.0, 1.0),
                )
                .map_err(|e| format!("torus wedge diaphragm: {e}"))?,
            ),
            false,
            vec![Loop {
                uses: vec![EdgeUse {
                    edge: c0,
                    sense: Sense::Forward,
                }],
            }],
            &t,
        )
        .map_err(|e| format!("torus wedge diaphragm: {e}"))?;
    let diaphragm1 = b
        .add_face(
            Surface::Plane(
                ocad_geom::Plane::try_new(
                    Point3::new(major * cos_w, major * sin_w, 0.0),
                    nalgebra::Vector3::new(cos_w, sin_w, 0.0),
                    nalgebra::Vector3::new(0.0, 0.0, 1.0),
                )
                .map_err(|e| format!("torus wedge diaphragm: {e}"))?,
            ),
            false,
            vec![Loop {
                uses: vec![EdgeUse {
                    edge: c1,
                    sense: Sense::Forward,
                }],
            }],
            &t,
        )
        .map_err(|e| format!("torus wedge diaphragm: {e}"))?;
    Ok(finish(b, vec![lateral, diaphragm0, diaphragm1]))
}

/// The full sphere solid (the reference's sphere primitive): one
/// lateral face bounded by the seam meridian (used twice), the two pole
/// degenerated edges, and no caps. Centered at the origin, axis +z.
pub fn sphere_body(r: f64) -> Result<Body, String> {
    let t = t();
    let mut b = BodyBuilder::new();
    let north = b.add_vertex(Point3::new(0.0, 0.0, r));
    let south = b.add_vertex(Point3::new(0.0, 0.0, -r));
    // The seam meridian: the great circle through the poles in the xz
    // half-plane, parametrized from south (-pi/2) to north (+pi/2).
    let meridian = Circle3::try_new(
        Point3::new(0.0, 0.0, 0.0),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
        r,
    )
    .map_err(|e| format!("sphere meridian: {e}"))?;
    let up = b
        .add_edge(
            Curve3::Circle(meridian.clone()),
            (-std::f64::consts::FRAC_PI_2, std::f64::consts::FRAC_PI_2),
            south,
            north,
            &t,
        )
        .map_err(|e| format!("sphere meridian edge: {e}"))?;
    let top = b
        .add_degenerated_edge(north, &t)
        .map_err(|e| format!("sphere pole edge: {e}"))?;
    let bottom = b
        .add_degenerated_edge(south, &t)
        .map_err(|e| format!("sphere pole edge: {e}"))?;
    let sphere = Surface::Sphere(
        ocad_geom::Sphere::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            r,
        )
        .map_err(|e| format!("sphere surface: {e}"))?,
    );
    let loop_ = vec![
        EdgeUse {
            edge: up,
            sense: Sense::Forward,
        },
        EdgeUse {
            edge: top,
            sense: Sense::Forward,
        },
        EdgeUse {
            edge: up,
            sense: Sense::Reversed,
        },
        EdgeUse {
            edge: bottom,
            sense: Sense::Forward,
        },
    ];
    let face = b
        .add_face(sphere, true, vec![Loop { uses: loop_ }], &t)
        .map_err(|e| format!("sphere face: {e}"))?;
    Ok(finish(b, vec![face]))
}

/// The full torus solid (the reference's torus primitive): one lateral
/// face whose wire runs the u seam and the v seam twice, one seam
/// crossing vertex. Centered at the origin, axis +z.
pub fn torus_body(major: f64, minor: f64) -> Result<Body, String> {
    let t = t();
    let mut b = BodyBuilder::new();
    let crossing = b.add_vertex(Point3::new(major + minor, 0.0, 0.0));
    // The v seam: the meridian circle at u = 0, closed at the crossing.
    let v_seam = Circle3::try_new(
        Point3::new(major, 0.0, 0.0),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
        minor,
    )
    .map_err(|e| format!("torus v seam: {e}"))?;
    // The u seam: the big circle at v = 0, closed at the crossing.
    let u_seam = Circle3::try_new(
        Point3::new(0.0, 0.0, 0.0),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        major + minor,
    )
    .map_err(|e| format!("torus u seam: {e}"))?;
    let vseam = b
        .add_edge(
            Curve3::Circle(v_seam),
            (0.0, std::f64::consts::TAU),
            crossing,
            crossing,
            &t,
        )
        .map_err(|e| format!("torus v seam edge: {e}"))?;
    let useam = b
        .add_edge(
            Curve3::Circle(u_seam),
            (0.0, std::f64::consts::TAU),
            crossing,
            crossing,
            &t,
        )
        .map_err(|e| format!("torus u seam edge: {e}"))?;
    let torus = Surface::Torus(
        ocad_geom::Torus::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            major,
            minor,
        )
        .map_err(|e| format!("torus surface: {e}"))?,
    );
    let loop_ = vec![
        EdgeUse {
            edge: useam,
            sense: Sense::Forward,
        },
        EdgeUse {
            edge: vseam,
            sense: Sense::Forward,
        },
        EdgeUse {
            edge: useam,
            sense: Sense::Reversed,
        },
        EdgeUse {
            edge: vseam,
            sense: Sense::Reversed,
        },
    ];
    let face = b
        .add_face(torus, true, vec![Loop { uses: loop_ }], &t)
        .map_err(|e| format!("torus face: {e}"))?;
    Ok(finish(b, vec![face]))
}

/// A six-faced wedge (trapezoidal hexahedron or collapsed triangular
/// prism): YMin is the rectangle `[xmin,xmax] x [zmin,zmax]`, YMax the
/// rectangle `[x2min,x2max] x [z2min,z2max]`. The edges register in the
/// reference `explode E` order and coincident YMax corners merge, so the
/// `ltx = 0` form collapses to the reference triangular prism.
#[allow(clippy::too_many_arguments)]
pub fn wedge_body(
    xmin: f64,
    ymin: f64,
    zmin: f64,
    z2min: f64,
    x2min: f64,
    xmax: f64,
    ymax: f64,
    zmax: f64,
    z2max: f64,
    x2max: f64,
) -> Result<Body, String> {
    let values = [
        xmin, ymin, zmin, z2min, x2min, xmax, ymax, zmax, z2max, x2max,
    ];
    if !values.iter().all(|v| v.is_finite()) {
        return Err("wedge: non-finite parameters".to_string());
    }
    let corners = [
        Point3::new(xmin, ymin, zmin),
        Point3::new(xmin, ymin, zmax),
        Point3::new(x2min, ymax, z2min),
        Point3::new(x2min, ymax, z2max),
        Point3::new(xmax, ymin, zmin),
        Point3::new(xmax, ymin, zmax),
        Point3::new(x2max, ymax, z2min),
        Point3::new(x2max, ymax, z2max),
    ];
    let mut builder = BodyBuilder::new();
    let mut logical = [VertexId(0); 8];
    let mut point_to_id: Vec<(Point3<f64>, VertexId)> = Vec::new();
    for (index, corner) in corners.iter().enumerate() {
        if let Some((_, id)) = point_to_id
            .iter()
            .find(|(point, _)| (*point - *corner).norm() <= 1.0e-9)
        {
            logical[index] = *id;
        } else {
            let id = builder.add_vertex(*corner);
            point_to_id.push((*corner, id));
            logical[index] = id;
        }
    }
    let mut edge_map: std::collections::BTreeMap<
        (u32, u32),
        (ocad_topo::EdgeId, VertexId, VertexId),
    > = std::collections::BTreeMap::new();
    let t = t();
    let order = [
        (0usize, 1usize),
        (1, 3),
        (2, 3),
        (0, 2),
        (4, 5),
        (5, 7),
        (6, 7),
        (4, 6),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ];
    for (a, b_corner) in order {
        let va = logical[a];
        let vb = logical[b_corner];
        if va == vb {
            continue;
        }
        let key = if va.0 < vb.0 {
            (va.0, vb.0)
        } else {
            (vb.0, va.0)
        };
        if edge_map.contains_key(&key) {
            continue;
        }
        let p0 = builder.peek().point(va).map_err(|e| e.to_string())?;
        let p1 = builder.peek().point(vb).map_err(|e| e.to_string())?;
        let delta = p1 - p0;
        let length = delta.norm();
        if length <= 1.0e-12 {
            continue;
        }
        let line =
            Line3::try_new(p0, delta / length).map_err(|e| format!("wedge edge line: {e}"))?;
        let edge = builder
            .add_edge(Curve3::Line(line), (0.0, length), va, vb, &t)
            .map_err(|e| format!("wedge edge: {e}"))?;
        edge_map.insert(key, (edge, va, vb));
    }
    let solid_centroid: Vector3<f64> = point_to_id
        .iter()
        .map(|(point, _)| point.coords)
        .sum::<Vector3<f64>>()
        / point_to_id.len() as f64;
    let face_cycles: [&[usize]; 6] = [
        &[0, 1, 3, 2],
        &[4, 5, 7, 6],
        &[0, 1, 5, 4],
        &[2, 3, 7, 6],
        &[0, 4, 6, 2],
        &[1, 5, 7, 3],
    ];
    let mut faces = Vec::new();
    for raw in face_cycles {
        let mut cycle: Vec<VertexId> = Vec::new();
        for &corner in raw {
            let id = logical[corner];
            if cycle.last() != Some(&id) {
                cycle.push(id);
            }
        }
        if cycle.len() >= 2 && cycle.first() == cycle.last() {
            cycle.pop();
        }
        if cycle.len() < 3 {
            continue;
        }
        let points: Vec<Point3<f64>> = cycle
            .iter()
            .map(|id| builder.peek().point(*id).map_err(|e| e.to_string()))
            .collect::<Result<_, _>>()?;
        let mut normal = Vector3::zeros();
        let face_centroid: Vector3<f64> =
            points.iter().map(|p| p.coords).sum::<Vector3<f64>>() / points.len() as f64;
        for i in 0..points.len() {
            let a = points[i].coords - face_centroid;
            let b = points[(i + 1) % points.len()].coords - face_centroid;
            normal += a.cross(&b);
        }
        let norm = normal.norm();
        if !norm.is_finite() || norm <= 1.0e-12 {
            continue;
        }
        normal /= norm;
        if normal.dot(&(face_centroid - solid_centroid)) < 0.0 {
            cycle.reverse();
            normal = -normal;
        }
        let p0 = builder.peek().point(cycle[0]).map_err(|e| e.to_string())?;
        let p1 = builder.peek().point(cycle[1]).map_err(|e| e.to_string())?;
        let u_raw = p1 - p0;
        let u_dir = (u_raw - normal * u_raw.dot(&normal))
            .try_normalize(1.0e-12)
            .ok_or("wedge face frame is degenerate")?;
        let v_dir = normal.cross(&u_dir);
        let plane = Plane::try_new(p0, u_dir, v_dir).map_err(|e| format!("wedge face: {e}"))?;
        let mut uses = Vec::with_capacity(cycle.len());
        for i in 0..cycle.len() {
            let a = cycle[i];
            let b_vertex = cycle[(i + 1) % cycle.len()];
            let key = if a.0 < b_vertex.0 {
                (a.0, b_vertex.0)
            } else {
                (b_vertex.0, a.0)
            };
            let (edge, start, end) = *edge_map.get(&key).ok_or("wedge face edge missing")?;
            let sense = if start == a && end == b_vertex {
                Sense::Forward
            } else {
                Sense::Reversed
            };
            uses.push(EdgeUse { edge, sense });
        }
        let face = builder
            .add_face(Surface::Plane(plane), true, vec![Loop { uses }], &t)
            .map_err(|e| format!("wedge face: {e}"))?;
        faces.push(face);
    }
    if faces.is_empty() {
        return Err("wedge: degenerate shape".to_string());
    }
    Ok(finish(builder, faces))
}

pub fn cone_body(cx: f64, cy: f64, r1: f64, r2: f64, z0: f64, z1: f64) -> Result<Body, String> {
    if r1 <= 0.0 || r2 < 0.0 {
        return Err(
            "cone_body needs a positive base radius and a non-negative top radius".to_string(),
        );
    }
    if z1 == z0 || (r2 > 0.0 && r1 == r2) {
        return Err("cone_body needs distinct radii and heights".to_string());
    }
    if r2 == 0.0 {
        return apex_cone_body(cx, cy, r1, z0, z1);
    }
    let t = t();
    let height = z1 - z0;
    let delta_r = r2 - r1;
    let apex_z = z0 - r1 * height / delta_r;
    let semi_angle = (delta_r / height).abs().atan();
    let axis_dir = if delta_r > 0.0 { 1.0 } else { -1.0 };
    let mut b = BodyBuilder::new();
    let base = b.add_vertex(Point3::new(cx + r1, cy, z0));
    let top = b.add_vertex(Point3::new(cx + r2, cy, z1));
    let circle = |z: f64, r: f64| {
        Circle3::try_new(
            Point3::new(cx, cy, z),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            r,
        )
        .unwrap()
    };
    let top_edge = b
        .add_edge(
            Curve3::Circle(circle(z1, r2)),
            (0.0, std::f64::consts::TAU),
            top,
            top,
            &t,
        )
        .unwrap();
    let seam_dir = Vector3::new(r2 - r1, 0.0, height);
    let seam_len = seam_dir.norm();
    let seam = b
        .add_edge(
            Curve3::Line(
                Line3::try_new(Point3::new(cx + r1, cy, z0), seam_dir / seam_len).unwrap(),
            ),
            (0.0, seam_len),
            base,
            top,
            &t,
        )
        .unwrap();
    let bottom = b
        .add_edge(
            Curve3::Circle(circle(z0, r1)),
            (0.0, std::f64::consts::TAU),
            base,
            base,
            &t,
        )
        .unwrap();
    let surf = Surface::Cone(
        ocad_geom::Cone::try_new(
            Point3::new(cx, cy, apex_z),
            Vector3::new(0.0, 0.0, axis_dir),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            semi_angle,
        )
        .map_err(|e| format!("cone surface: {e}"))?,
    );
    let wall = b
        .add_face(
            surf,
            true,
            vec![Loop {
                uses: vec![
                    EdgeUse {
                        edge: bottom,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: seam,
                        sense: Sense::Forward,
                    },
                    EdgeUse {
                        edge: top_edge,
                        sense: Sense::Reversed,
                    },
                    EdgeUse {
                        edge: seam,
                        sense: Sense::Reversed,
                    },
                ],
            }],
            &t,
        )
        .map_err(|e| format!("cone wall: {e}"))?;
    let top_cap = b
        .add_face(
            Surface::Plane(
                Plane::try_new(
                    Point3::new(cx, cy, z1),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                )
                .unwrap(),
            ),
            true,
            vec![Loop {
                uses: vec![EdgeUse {
                    edge: top_edge,
                    sense: Sense::Forward,
                }],
            }],
            &t,
        )
        .map_err(|e| format!("cone top cap: {e}"))?;
    let bottom_cap = b
        .add_face(
            Surface::Plane(
                Plane::try_new(
                    Point3::new(cx, cy, z0),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                )
                .unwrap(),
            ),
            false,
            vec![Loop {
                uses: vec![EdgeUse {
                    edge: bottom,
                    sense: Sense::Reversed,
                }],
            }],
            &t,
        )
        .map_err(|e| format!("cone bottom cap: {e}"))?;
    Ok(finish(b, vec![wall, top_cap, bottom_cap]))
}

/// A cylindrical wedge (`pcylinder name R H angle`): the base sector at
/// `z = 0`, the top sector at `z = height`, the partial lateral wall and
/// the two meridian caps at azimuth 0 and `angle`. Edges are added in the
/// reference primitive order so `explode` names select the same geometry.
pub fn cylinder_wedge_body(radius: f64, height: f64, angle: f64) -> Result<Body, String> {
    let t = t();
    if !(radius.is_finite() && radius > 0.0)
        || !(height.is_finite() && height > 0.0)
        || !(angle.is_finite() && angle > 1.0e-12 && angle < std::f64::consts::TAU - 1.0e-12)
    {
        return Err("cylinder wedge: invalid radius, height or angle".to_string());
    }
    let x = Vector3::new(1.0, 0.0, 0.0);
    let y = Vector3::new(0.0, 1.0, 0.0);
    let z = Vector3::new(0.0, 0.0, 1.0);
    let (sin_a, cos_a) = (
        ocad_math::deterministic::sin(angle),
        ocad_math::deterministic::cos(angle),
    );
    let r_end = Vector3::new(cos_a, sin_a, 0.0);
    let p_axis_top = Point3::new(0.0, 0.0, height);
    let p_b0 = Point3::new(radius, 0.0, 0.0);
    let p_b1 = Point3::new(radius * cos_a, radius * sin_a, 0.0);
    let p_t0 = Point3::new(radius, 0.0, height);
    let p_t1 = Point3::new(radius * cos_a, radius * sin_a, height);
    let mut b = BodyBuilder::new();
    let v_axis_b = b.add_vertex(Point3::origin());
    let v_axis_t = b.add_vertex(p_axis_top);
    let v_b0 = b.add_vertex(p_b0);
    let v_b1 = b.add_vertex(p_b1);
    let v_t0 = b.add_vertex(p_t0);
    let v_t1 = b.add_vertex(p_t1);
    let arc = |b: &mut BodyBuilder,
               center: Point3<f64>,
               start: VertexId,
               end: VertexId|
     -> Result<ocad_topo::EdgeId, String> {
        let circle = Circle3::try_new(center, x, y, radius)
            .map_err(|e| format!("cylinder wedge arc: {e}"))?;
        b.add_edge(Curve3::Circle(circle), (0.0, angle), start, end, &t)
            .map_err(|e| format!("cylinder wedge arc edge: {e}"))
    };
    let line = |b: &mut BodyBuilder,
                start: VertexId,
                end: VertexId,
                from: Point3<f64>,
                to: Point3<f64>|
     -> Result<ocad_topo::EdgeId, String> {
        let delta = to - from;
        let length = delta.norm();
        if length <= 1.0e-12 {
            return Err("cylinder wedge: degenerate edge".to_string());
        }
        let line = Line3::try_new(from, delta / length)
            .map_err(|e| format!("cylinder wedge line: {e}"))?;
        b.add_edge(Curve3::Line(line), (0.0, length), start, end, &t)
            .map_err(|e| format!("cylinder wedge line edge: {e}"))
    };
    let top_arc = arc(&mut b, p_axis_top, v_t0, v_t1)?;
    let vertical_end = line(&mut b, v_b1, v_t1, p_b1, p_t1)?;
    let bottom_arc = arc(&mut b, Point3::origin(), v_b0, v_b1)?;
    let vertical_zero = line(&mut b, v_b0, v_t0, p_b0, p_t0)?;
    let top_zero = line(&mut b, v_axis_t, v_t0, p_axis_top, p_t0)?;
    let top_end = line(&mut b, v_axis_t, v_t1, p_axis_top, p_t1)?;
    let bottom_end = line(&mut b, v_axis_b, v_b1, Point3::origin(), p_b1)?;
    let bottom_zero = line(&mut b, v_axis_b, v_b0, Point3::origin(), p_b0)?;
    let axis = line(&mut b, v_axis_b, v_axis_t, Point3::origin(), p_axis_top)?;
    let use_edge = |edge: ocad_topo::EdgeId, forward: bool| EdgeUse {
        edge,
        sense: if forward {
            Sense::Forward
        } else {
            Sense::Reversed
        },
    };
    let lateral = b
        .add_face(
            Surface::Cylinder(
                Cylinder::try_new(Point3::origin(), z, x, y, radius)
                    .map_err(|e| format!("cylinder wedge wall: {e}"))?,
            ),
            true,
            vec![Loop {
                uses: vec![
                    use_edge(bottom_arc, true),
                    use_edge(vertical_end, true),
                    use_edge(top_arc, false),
                    use_edge(vertical_zero, false),
                ],
            }],
            &t,
        )
        .map_err(|e| format!("cylinder wedge lateral: {e}"))?;
    let bottom = b
        .add_face(
            Surface::Plane(
                Plane::try_new(Point3::origin(), x, y)
                    .map_err(|e| format!("cylinder wedge bottom plane: {e}"))?,
            ),
            false,
            vec![Loop {
                uses: vec![
                    use_edge(bottom_end, true),
                    use_edge(bottom_arc, false),
                    use_edge(bottom_zero, false),
                ],
            }],
            &t,
        )
        .map_err(|e| format!("cylinder wedge bottom: {e}"))?;
    let top = b
        .add_face(
            Surface::Plane(
                Plane::try_new(p_axis_top, x, y)
                    .map_err(|e| format!("cylinder wedge top plane: {e}"))?,
            ),
            true,
            vec![Loop {
                uses: vec![
                    use_edge(top_zero, true),
                    use_edge(top_arc, true),
                    use_edge(top_end, false),
                ],
            }],
            &t,
        )
        .map_err(|e| format!("cylinder wedge top: {e}"))?;
    let cap_zero = b
        .add_face(
            Surface::Plane(
                Plane::try_new(Point3::origin(), x, z)
                    .map_err(|e| format!("cylinder wedge start plane: {e}"))?,
            ),
            true,
            vec![Loop {
                uses: vec![
                    use_edge(bottom_zero, true),
                    use_edge(vertical_zero, true),
                    use_edge(top_zero, false),
                    use_edge(axis, false),
                ],
            }],
            &t,
        )
        .map_err(|e| format!("cylinder wedge start cap: {e}"))?;
    let cap_end = b
        .add_face(
            Surface::Plane(
                Plane::try_new(Point3::origin(), r_end, z)
                    .map_err(|e| format!("cylinder wedge end plane: {e}"))?,
            ),
            false,
            vec![Loop {
                uses: vec![
                    use_edge(axis, true),
                    use_edge(top_end, true),
                    use_edge(vertical_end, false),
                    use_edge(bottom_end, false),
                ],
            }],
            &t,
        )
        .map_err(|e| format!("cylinder wedge end cap: {e}"))?;
    Ok(finish(b, vec![lateral, bottom, top, cap_zero, cap_end]))
}

/// A conical wedge (`pcone name R1 R2 H angle`): the frustum (`R2 > 0`) or
/// apex cone (`R2 == 0`) cut to azimuth `[0, angle]`. The face loops follow
/// the reference partial-revolution cap and lateral layout; the apex form
/// keeps the collapsed apex edge in the lateral loop, matching the
/// reference topology and edge ordering.
pub fn cone_wedge_body(r1: f64, r2: f64, height: f64, angle: f64) -> Result<Body, String> {
    if !(r1.is_finite() && r1 > 0.0)
        || !(r2.is_finite() && r2 >= 0.0)
        || !(height.is_finite() && height > 0.0)
        || !(angle.is_finite() && angle > 1.0e-12 && angle < std::f64::consts::TAU - 1.0e-12)
    {
        return Err("cone wedge: invalid radii, height or angle".to_string());
    }
    if r2 > 0.0 && (r1 - r2).abs() <= 1.0e-12 {
        return cylinder_wedge_body(r1, height, angle);
    }
    let t = t();
    let x = Vector3::new(1.0, 0.0, 0.0);
    let y = Vector3::new(0.0, 1.0, 0.0);
    let z = Vector3::new(0.0, 0.0, 1.0);
    let (sin_a, cos_a) = (
        ocad_math::deterministic::sin(angle),
        ocad_math::deterministic::cos(angle),
    );
    let r_end = Vector3::new(cos_a, sin_a, 0.0);
    let apex_mode = r2 <= 0.0;
    let p_axis_top = Point3::new(0.0, 0.0, height);
    let p_b0 = Point3::new(r1, 0.0, 0.0);
    let p_b1 = Point3::new(r1 * cos_a, r1 * sin_a, 0.0);
    let p_t0 = if apex_mode {
        p_axis_top
    } else {
        Point3::new(r2, 0.0, height)
    };
    let p_t1 = if apex_mode {
        p_axis_top
    } else {
        Point3::new(r2 * cos_a, r2 * sin_a, height)
    };
    let mut b = BodyBuilder::new();
    let v_axis_b = b.add_vertex(Point3::origin());
    let v_axis_t = b.add_vertex(p_axis_top);
    let v_b0 = b.add_vertex(p_b0);
    let v_b1 = b.add_vertex(p_b1);
    let (v_t0, v_t1) = if apex_mode {
        (v_axis_t, v_axis_t)
    } else {
        (b.add_vertex(p_t0), b.add_vertex(p_t1))
    };
    let arc = |b: &mut BodyBuilder,
               center: Point3<f64>,
               radius: f64,
               start: VertexId,
               end: VertexId|
     -> Result<ocad_topo::EdgeId, String> {
        let circle =
            Circle3::try_new(center, x, y, radius).map_err(|e| format!("cone wedge arc: {e}"))?;
        b.add_edge(Curve3::Circle(circle), (0.0, angle), start, end, &t)
            .map_err(|e| format!("cone wedge arc edge: {e}"))
    };
    let line = |b: &mut BodyBuilder,
                start: VertexId,
                end: VertexId,
                from: Point3<f64>,
                to: Point3<f64>|
     -> Result<ocad_topo::EdgeId, String> {
        let delta = to - from;
        let length = delta.norm();
        if length <= 1.0e-12 {
            return Err("cone wedge: degenerate edge".to_string());
        }
        let line =
            Line3::try_new(from, delta / length).map_err(|e| format!("cone wedge line: {e}"))?;
        b.add_edge(Curve3::Line(line), (0.0, length), start, end, &t)
            .map_err(|e| format!("cone wedge line edge: {e}"))
    };
    // Reference edge order: top arc (or collapsed apex), end slant, bottom
    // arc, start slant, top radials, bottom radials, axis.
    let top_arc = if apex_mode {
        Some(
            b.add_degenerated_edge(v_axis_t, &t)
                .map_err(|e| format!("cone wedge apex edge: {e}"))?,
        )
    } else {
        Some(arc(&mut b, p_axis_top, r2, v_t0, v_t1)?)
    };
    let slant_end = line(&mut b, v_b1, v_t1, p_b1, p_t1)?;
    let bottom_arc = arc(&mut b, Point3::origin(), r1, v_b0, v_b1)?;
    let slant_zero = line(&mut b, v_b0, v_t0, p_b0, p_t0)?;
    let (top_zero, top_end) = if apex_mode {
        (None, None)
    } else {
        (
            Some(line(&mut b, v_axis_t, v_t0, p_axis_top, p_t0)?),
            Some(line(&mut b, v_axis_t, v_t1, p_axis_top, p_t1)?),
        )
    };
    let bottom_end = line(&mut b, v_axis_b, v_b1, Point3::origin(), p_b1)?;
    let bottom_zero = line(&mut b, v_axis_b, v_b0, Point3::origin(), p_b0)?;
    let axis = line(&mut b, v_axis_b, v_axis_t, Point3::origin(), p_axis_top)?;
    let use_edge = |edge: ocad_topo::EdgeId, forward: bool| EdgeUse {
        edge,
        sense: if forward {
            Sense::Forward
        } else {
            Sense::Reversed
        },
    };
    let cone_surface = if apex_mode {
        let semi_angle = (r1 / height).atan();
        ocad_geom::Cone::try_new(p_axis_top, -z, x, y, semi_angle)
            .map_err(|e| format!("cone wedge surface: {e}"))?
    } else {
        let delta_r = r2 - r1;
        let apex_z = -r1 * height / delta_r;
        let semi_angle = (delta_r / height).abs().atan();
        let (axis_dir, y_dir) = if delta_r > 0.0 { (z, y) } else { (-z, -y) };
        ocad_geom::Cone::try_new(
            Point3::new(0.0, 0.0, apex_z),
            axis_dir,
            x,
            y_dir,
            semi_angle,
        )
        .map_err(|e| format!("cone wedge surface: {e}"))?
    };
    let top_edge = top_arc.ok_or_else(|| "cone wedge: missing top edge".to_string())?;
    let lateral_uses = if apex_mode {
        vec![
            use_edge(bottom_arc, true),
            use_edge(slant_end, true),
            use_edge(top_edge, true),
            use_edge(slant_zero, false),
        ]
    } else {
        vec![
            use_edge(bottom_arc, true),
            use_edge(slant_end, true),
            use_edge(top_edge, false),
            use_edge(slant_zero, false),
        ]
    };
    let lateral = b
        .add_face(
            Surface::Cone(cone_surface),
            true,
            vec![Loop { uses: lateral_uses }],
            &t,
        )
        .map_err(|e| format!("cone wedge lateral: {e}"))?;
    let bottom = b
        .add_face(
            Surface::Plane(
                Plane::try_new(Point3::origin(), x, y)
                    .map_err(|e| format!("cone wedge bottom plane: {e}"))?,
            ),
            false,
            vec![Loop {
                uses: vec![
                    use_edge(bottom_end, true),
                    use_edge(bottom_arc, false),
                    use_edge(bottom_zero, false),
                ],
            }],
            &t,
        )
        .map_err(|e| format!("cone wedge bottom: {e}"))?;
    let top = if let (Some(top_zero), Some(top_end)) = (top_zero, top_end) {
        Some(
            b.add_face(
                Surface::Plane(
                    Plane::try_new(p_axis_top, x, y)
                        .map_err(|e| format!("cone wedge top plane: {e}"))?,
                ),
                true,
                vec![Loop {
                    uses: vec![
                        use_edge(top_zero, true),
                        use_edge(top_edge, true),
                        use_edge(top_end, false),
                    ],
                }],
                &t,
            )
            .map_err(|e| format!("cone wedge top: {e}"))?,
        )
    } else {
        None
    };
    let start_uses = if let Some(top_zero) = top_zero {
        vec![
            use_edge(bottom_zero, true),
            use_edge(slant_zero, true),
            use_edge(top_zero, false),
            use_edge(axis, false),
        ]
    } else {
        vec![
            use_edge(bottom_zero, true),
            use_edge(slant_zero, true),
            use_edge(axis, false),
        ]
    };
    let cap_zero = b
        .add_face(
            Surface::Plane(
                Plane::try_new(Point3::origin(), x, z)
                    .map_err(|e| format!("cone wedge start plane: {e}"))?,
            ),
            true,
            vec![Loop { uses: start_uses }],
            &t,
        )
        .map_err(|e| format!("cone wedge start cap: {e}"))?;
    let end_uses = if let Some(top_end) = top_end {
        vec![
            use_edge(axis, true),
            use_edge(top_end, true),
            use_edge(slant_end, false),
            use_edge(bottom_end, false),
        ]
    } else {
        vec![
            use_edge(axis, true),
            use_edge(slant_end, false),
            use_edge(bottom_end, false),
        ]
    };
    let cap_end = b
        .add_face(
            Surface::Plane(
                Plane::try_new(Point3::origin(), r_end, z)
                    .map_err(|e| format!("cone wedge end plane: {e}"))?,
            ),
            false,
            vec![Loop { uses: end_uses }],
            &t,
        )
        .map_err(|e| format!("cone wedge end cap: {e}"))?;
    let mut faces = vec![lateral, bottom, cap_zero, cap_end];
    if let Some(top) = top {
        faces.push(top);
    }
    Ok(finish(b, faces))
}

/// Conical frustum on an arbitrary right-handed frame: the base ring sits
/// at `origin` with radius `r1`, the top ring at `origin + axis * height`
/// with radius `r2`. The half-angle is signed and the axial parameter zero
/// is the base ring's frame, matching the reference construction.
pub fn framed_cone_body(
    origin: Point3<f64>,
    axis: Vector3<f64>,
    x_dir: Vector3<f64>,
    y_dir: Vector3<f64>,
    r1: f64,
    r2: f64,
    height: f64,
) -> Result<Body, String> {
    if r1 < 0.0 || r2 < 0.0 || (r1 == 0.0 && r2 == 0.0) {
        return Err("framed cone needs non-negative, not both zero radii".to_string());
    }
    if height <= 0.0 || (r1 - r2).abs() <= 1.0e-12 {
        return Err("framed cone needs a positive height and distinct radii".to_string());
    }
    if r1 == 0.0 {
        let local = cone_body(0.0, 0.0, r2, 0.0, 0.0, height)?;
        let rotation = nalgebra::Matrix3::from_columns(&[x_dir, -y_dir, -axis]);
        let transform = ocad_math::Rigid3::new(rotation, (origin + axis * height).coords);
        return Ok(ocad_build::transformed_body(&local, &transform));
    }
    if r2 == 0.0 {
        let local = cone_body(0.0, 0.0, r1, 0.0, 0.0, height)?;
        let rotation = nalgebra::Matrix3::from_columns(&[x_dir, y_dir, axis]);
        let transform = ocad_math::Rigid3::new(rotation, origin.coords);
        return Ok(ocad_build::transformed_body(&local, &transform));
    }
    let t = t();
    let delta_r = r2 - r1;
    let semi_angle = (delta_r / height).atan();
    let v_zero = r1 / semi_angle.tan();
    let apex = origin - axis * v_zero;
    let top_center = origin + axis * height;
    let mut b = BodyBuilder::new();
    let a0 = b.add_vertex(origin + x_dir * r1);
    let b0 = b.add_vertex(origin - x_dir * r1);
    let a1 = b.add_vertex(top_center + x_dir * r2);
    let b1v = b.add_vertex(top_center - x_dir * r2);
    let circle = |center: Point3<f64>, r: f64| Circle3::try_new(center, x_dir, y_dir, r).unwrap();
    let (cb0, ct0) = (circle(origin, r1), circle(top_center, r2));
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
        let dir = to - from;
        let len = dir.norm();
        (
            Curve3::Line(Line3::try_new(from, dir / len).unwrap()),
            (0.0, len),
        )
    };
    let (ra_curve, ra_range) = ruling(origin + x_dir * r1, top_center + x_dir * r2);
    let (rb_curve, rb_range) = ruling(origin - x_dir * r1, top_center - x_dir * r2);
    let ra = b.add_edge(ra_curve, ra_range, a0, a1, &t).unwrap();
    let rb = b.add_edge(rb_curve, rb_range, b0, b1v, &t).unwrap();
    let surf = Surface::Cone(
        ocad_geom::Cone::try_new(apex, axis, x_dir, y_dir, semi_angle)
            .map_err(|e| format!("cone surface: {e}"))?
            .with_v_zero(v_zero),
    );
    let half1 = vec![
        EdgeUse {
            edge: ab1,
            sense: Sense::Forward,
        },
        EdgeUse {
            edge: rb,
            sense: Sense::Forward,
        },
        EdgeUse {
            edge: at1,
            sense: Sense::Reversed,
        },
        EdgeUse {
            edge: ra,
            sense: Sense::Reversed,
        },
    ];
    let half2 = vec![
        EdgeUse {
            edge: ab2,
            sense: Sense::Forward,
        },
        EdgeUse {
            edge: ra,
            sense: Sense::Forward,
        },
        EdgeUse {
            edge: at2,
            sense: Sense::Reversed,
        },
        EdgeUse {
            edge: rb,
            sense: Sense::Reversed,
        },
    ];
    let mut out_faces = Vec::new();
    for loop_ in [half1, half2] {
        out_faces.push(
            b.add_face(surf.clone(), true, vec![Loop { uses: loop_ }], &t)
                .unwrap(),
        );
    }
    let cap0 = vec![
        EdgeUse {
            edge: ab2,
            sense: Sense::Reversed,
        },
        EdgeUse {
            edge: ab1,
            sense: Sense::Reversed,
        },
    ];
    let cap1 = vec![
        EdgeUse {
            edge: at1,
            sense: Sense::Forward,
        },
        EdgeUse {
            edge: at2,
            sense: Sense::Forward,
        },
    ];
    out_faces.push(
        b.add_face(
            Surface::Plane(
                Plane::try_new(origin, x_dir, y_dir).expect("orthonormal frame checked"),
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
                Plane::try_new(top_center, x_dir, y_dir).expect("orthonormal frame checked"),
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

    /// The apex form (`pcone b 1 0 3`): volume pi r^2 h / 3, and the
    /// degenerated top rim sits at the apex.
    #[test]
    fn apex_cone_volume_identity() {
        let body = cone_body(0.0, 0.0, 1.0, 0.0, 0.0, 3.0).unwrap();
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t()).unwrap();
        let expected = std::f64::consts::PI;
        assert!(
            (volume - expected).abs() < 1e-9,
            "volume {volume} vs {expected}"
        );
    }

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

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod cylinder_tests {
    use super::*;

    /// The reference construction form: two vertices, three edges (the
    /// two closed cap circles through the seam vertex plus the seam), one
    /// wall face whose ring uses the seam twice, two caps. Volume and
    /// area stay the exact identities through the closed-edge rings, and
    /// the validity caliber (every edge exactly twice, positive volume)
    /// accepts the solid.
    #[test]
    fn cylinder_body_reference_form() {
        let body = cylinder_body(0.0, 0.0, 2.0, 1.0, 5.0);
        assert_eq!(body.topo().len_vertices(), 2, "seam vertex pair");
        assert_eq!(
            body.topo().len_edges(),
            3,
            "bottom circle, top circle, seam"
        );
        assert_eq!(body.topo().len_faces(), 3, "wall + two caps");
        let t = t();
        let volume = ocad_topoalgo::solid_volume(&body, ocad_topo::SolidId(0), &t).unwrap();
        let expected = std::f64::consts::PI * 4.0 * 4.0;
        assert!(
            (volume - expected).abs() < 1e-6 * expected,
            "volume {volume}"
        );
        let area = ocad_topoalgo::solid_area(&body, ocad_topo::SolidId(0), &t).unwrap();
        let expected_area =
            2.0 * std::f64::consts::PI * 2.0 * 4.0 + 2.0 * std::f64::consts::PI * 4.0;
        assert!(
            (area - expected_area).abs() < 1e-6 * expected_area,
            "area {area} vs {expected_area}"
        );
        // The validity caliber over the closed-edge rings.
        let mut uses: std::collections::BTreeMap<ocad_topo::EdgeId, usize> = Default::default();
        for face_use in body.solid_faces(ocad_topo::SolidId(0)).unwrap() {
            for loop_ in body.topo().face_loops(face_use.face).unwrap() {
                for use_ in &loop_.uses {
                    *uses.entry(use_.edge).or_default() += 1;
                }
            }
        }
        assert!(
            uses.values().all(|&n| n == 2),
            "every edge exactly twice: {uses:?}"
        );
    }
}
