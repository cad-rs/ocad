//! Reference-faithful primitive solids (O-101: box, prism, cylinder,
//! cone frustum and apex cone, sphere, torus and wedge). The sub-shape
//! registration order (vertices, edges, faces), the wire edge orders, and
//! the edge endpoints of the box, prism, cylinder, cone frustum and sphere
//! follow the reference primitive builders exactly; they are pinned by the
//! collected phase reference (crates/ocad-topoalgo/tests/pavefiller_ref,
//! whose per-shape index tables are the ground truth for these orders)
//! with the construction-contract table and provenance recorded in
//! tech-selection §27. The apex cone, torus and wedge extend the same
//! construction contract from the reference primitive definitions.
//!
//! Face orientation uses this kernel's own convention: each planar frame
//! is right-handed and `sense` records whether the loop runs
//! counter-clockwise around the frame normal, so the effective outward is
//! `sense ? u x v : -(u x v)`. Where the reference carries the same
//! orientation through its own face-reversal flags, the per-use direction
//! flags here are the minimal adjustment that carries the identical
//! effective outward and loop traversal through this encoding (recorded
//! divergence, §27). Wire edge order stays in the reference's order.

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_geom::{Circle3, Cone, Cylinder, Ellipse3, Line3, Plane, Sphere, Torus, convert_surface};
use ocad_math::Tolerances;
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, Sense, VertexId};

use crate::{BodyBuilder, BuildError};

/// The build tolerance of the reference constructions (the reference
/// primitive builder's confusion 1e-7 and angular precision 1e-12).
const TOL: Tolerances = Tolerances {
    linear: 1.0e-7,
    angular: 1.0e-12,
};

/// Full-turn parameter span of a closed circular edge.
const TAU: f64 = std::f64::consts::TAU;

/// One straight edge over the arc-length domain `p -> q`.
fn line_edge(
    b: &mut BodyBuilder,
    p: Point3<f64>,
    q: Point3<f64>,
    start: VertexId,
    end: VertexId,
) -> Result<EdgeId, BuildError> {
    let delta = q - p;
    let len = delta.norm();
    if len <= 0.0 || len.is_nan() {
        return Err(BuildError::InvalidPrimitive {
            reason: "edge endpoints coincide",
        });
    }
    let dir = delta / len;
    let curve =
        Line3::try_new(p, dir)
            .map(Curve3::Line)
            .map_err(|_| BuildError::InvalidPrimitive {
                reason: "degenerate line frame",
            })?;
    b.add_edge(curve, (0.0, len), start, end, &TOL)
}

/// One closed circular edge parallel to the x-y plane at height `z`.
fn circle_edge(
    b: &mut BodyBuilder,
    z: f64,
    radius: f64,
    vertex: VertexId,
) -> Result<EdgeId, BuildError> {
    let circle = Circle3::try_new(
        Point3::new(0.0, 0.0, z),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        radius,
    )
    .map_err(|_| BuildError::InvalidPrimitive {
        reason: "degenerate circle radius",
    })?;
    b.add_edge(Curve3::Circle(circle), (0.0, TAU), vertex, vertex, &TOL)
}

/// One planar face with a right-handed frame, same-sense flag, and a
/// single loop. The frame is expressed in the reference primitive plane
/// orientation for this face ordinal.
fn planar_face(
    b: &mut BodyBuilder,
    origin: Point3<f64>,
    u: Vector3<f64>,
    v: Vector3<f64>,
    sense: bool,
    uses: Vec<EdgeUse>,
) -> Result<FaceId, BuildError> {
    let ordinal = b.peek().topo().len_faces();
    let ((au, bu), (av, bv)) = match ordinal {
        0 => ((1.0, 0.0), (0.0, -1.0)),
        1 => ((0.0, 1.0), (-1.0, 0.0)),
        2 => ((0.0, 1.0), (1.0, 0.0)),
        3 => ((1.0, 0.0), (0.0, 1.0)),
        4 => ((0.0, 1.0), (1.0, 0.0)),
        _ => ((1.0, 0.0), (0.0, 1.0)),
    };
    let u_ref = u * au + v * bu;
    let v_ref = u * av + v * bv;
    let flipped = au * bv - bu * av < 0.0;
    let plane = Plane::try_new(origin, u_ref, v_ref).map_err(|_| BuildError::InvalidPrimitive {
        reason: "degenerate plane frame",
    })?;
    b.add_face(
        Surface::Plane(plane),
        sense != flipped,
        vec![Loop { uses }],
        &TOL,
    )
}

/// One use of `edge` in a face loop.
fn used(edge: EdgeId, sense: Sense) -> EdgeUse {
    EdgeUse { edge, sense }
}

/// Closes the builder over the face list: one shell, one solid.
fn finish_solid(mut b: BodyBuilder, faces: &[FaceId]) -> Result<Body, BuildError> {
    let shell = b.add_shell(
        faces
            .iter()
            .map(|f| FaceUse {
                face: *f,
                sense: Sense::Forward,
            })
            .collect(),
        &TOL,
    )?;
    b.add_solid(shell)?;
    Ok(b.build())
}

/// Builds the box spanning `[origin, origin + (w, d, h)]` (corresponds
/// to `BRepPrimAPI_MakeBox(gp_Pnt, dx, dy, dz)`).
///
/// Registration order (the reference construction, data-pinned in §27):
/// vertices `(0,0,h), (0,0,0), (0,d,h), (0,d,0), (w,0,h), (w,0,0),
/// (w,d,h), (w,d,0)` — top before bottom along each vertical, the `x=0`
/// column first — then the twelve edges in the reference wire order
/// (the `x=0` face's front vertical, top horizontal, back vertical,
/// bottom horizontal; the `x=w` mirror; the `y=0` and `y=d` horizontals),
/// then the faces `x-min, x-max, y-min, y-max, z-min, z-max`.
pub fn box_solid(origin: [f64; 3], w: f64, d: f64, h: f64) -> Result<Body, BuildError> {
    if !(w > 0.0 && d > 0.0 && h > 0.0) {
        return Err(BuildError::InvalidPrimitive {
            reason: "box needs positive w, d, h",
        });
    }
    let [ox, oy, oz] = origin;
    let at = |x: f64, y: f64, z: f64| Point3::new(ox + x, oy + y, oz + z);
    let mut b = BodyBuilder::new();
    // Vertices: A(0,0,h) B(0,0,0) C(0,d,h) D(0,d,0) E(w,0,h) F(w,0,0)
    // G(w,d,h) H(w,d,0).
    let a = b.add_vertex(at(0.0, 0.0, h));
    let bb = b.add_vertex(at(0.0, 0.0, 0.0));
    let c = b.add_vertex(at(0.0, d, h));
    let dd = b.add_vertex(at(0.0, d, 0.0));
    let e = b.add_vertex(at(w, 0.0, h));
    let f = b.add_vertex(at(w, 0.0, 0.0));
    let g = b.add_vertex(at(w, d, h));
    let hh = b.add_vertex(at(w, d, 0.0));
    // Edges #0..#11: each runs along its free axis in the positive
    // direction (the reference's own line construction). The per-face
    // loop orders below are the reference's wire orders, which pin the
    // depth-first registration order; the registration walk sorts each
    // face's uses by edge ordinal (the reference's per-face new-edge
    // registration order), so the two orderings agree on the rows.
    let e0 = line_edge(&mut b, at(0.0, 0.0, 0.0), at(0.0, 0.0, h), bb, a)?;
    let e1 = line_edge(&mut b, at(0.0, 0.0, h), at(0.0, d, h), a, c)?;
    let e2 = line_edge(&mut b, at(0.0, d, 0.0), at(0.0, d, h), dd, c)?;
    let e3 = line_edge(&mut b, at(0.0, 0.0, 0.0), at(0.0, d, 0.0), bb, dd)?;
    let e4 = line_edge(&mut b, at(w, 0.0, 0.0), at(w, 0.0, h), f, e)?;
    let e5 = line_edge(&mut b, at(w, 0.0, h), at(w, d, h), e, g)?;
    let e6 = line_edge(&mut b, at(w, d, 0.0), at(w, d, h), hh, g)?;
    let e7 = line_edge(&mut b, at(w, 0.0, 0.0), at(w, d, 0.0), f, hh)?;
    let e8 = line_edge(&mut b, at(0.0, 0.0, 0.0), at(w, 0.0, 0.0), bb, f)?;
    let e9 = line_edge(&mut b, at(0.0, 0.0, h), at(w, 0.0, h), a, e)?;
    let e10 = line_edge(&mut b, at(0.0, d, 0.0), at(w, d, 0.0), dd, hh)?;
    let e11 = line_edge(&mut b, at(0.0, d, h), at(w, d, h), c, g)?;
    // Faces in reference order. Min faces keep the reference walk (CCW
    // around their outward -axis normal); max faces carry the reversed
    // cycle so the loop runs CCW around their +axis outward.
    let f_xmin = planar_face(
        &mut b,
        at(0.0, 0.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
        Vector3::new(0.0, 1.0, 0.0),
        true,
        vec![
            used(e0, Sense::Forward),
            used(e1, Sense::Forward),
            used(e2, Sense::Reversed),
            used(e3, Sense::Reversed),
        ],
    )?;
    let f_xmax = planar_face(
        &mut b,
        at(w, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
        true,
        vec![
            used(e7, Sense::Forward),
            used(e6, Sense::Forward),
            used(e5, Sense::Reversed),
            used(e4, Sense::Reversed),
        ],
    )?;
    let f_ymin = planar_face(
        &mut b,
        at(0.0, 0.0, 0.0),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
        true,
        vec![
            used(e8, Sense::Forward),
            used(e4, Sense::Forward),
            used(e9, Sense::Reversed),
            used(e0, Sense::Reversed),
        ],
    )?;
    let f_ymax = planar_face(
        &mut b,
        at(0.0, d, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
        Vector3::new(1.0, 0.0, 0.0),
        true,
        vec![
            used(e2, Sense::Forward),
            used(e11, Sense::Forward),
            used(e6, Sense::Reversed),
            used(e10, Sense::Reversed),
        ],
    )?;
    let f_zmin = planar_face(
        &mut b,
        at(0.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        Vector3::new(1.0, 0.0, 0.0),
        true,
        vec![
            used(e3, Sense::Forward),
            used(e10, Sense::Forward),
            used(e7, Sense::Reversed),
            used(e8, Sense::Reversed),
        ],
    )?;
    let f_zmax = planar_face(
        &mut b,
        at(0.0, 0.0, h),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        true,
        vec![
            used(e9, Sense::Forward),
            used(e5, Sense::Forward),
            used(e11, Sense::Reversed),
            used(e1, Sense::Reversed),
        ],
    )?;
    finish_solid(b, &[f_xmin, f_xmax, f_ymin, f_ymax, f_zmin, f_zmax])
}

/// Builds the extruded rectangle `[0, w] x [0, d] x [0, h]` with the
/// topology order of the reference prism construction (corresponds to
/// `BRepPrimAPI_MakePrism` of the rectangle face at z = 0 along +z).
///
/// Registration order: vertices pair each corner bottom-then-top in
/// profile order `(0,0), (w,0), (w,d), (0,d)`; edges follow the reference
/// discovery walk; faces are `y=0, x=w, y=d, x=0, z=0, z=h` with the
/// kernel's shared plane-frame convention and matching same-sense flags.
pub fn prism_solid(w: f64, d: f64, h: f64) -> Result<Body, BuildError> {
    if !(w > 0.0 && d > 0.0 && h > 0.0) {
        return Err(BuildError::InvalidPrimitive {
            reason: "prism needs positive w, d, h",
        });
    }
    let mut b = BodyBuilder::new();
    let v0 = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
    let v1 = b.add_vertex(Point3::new(0.0, 0.0, h));
    let v2 = b.add_vertex(Point3::new(w, 0.0, 0.0));
    let v3 = b.add_vertex(Point3::new(w, 0.0, h));
    let v4 = b.add_vertex(Point3::new(w, d, 0.0));
    let v5 = b.add_vertex(Point3::new(w, d, h));
    let v6 = b.add_vertex(Point3::new(0.0, d, 0.0));
    let v7 = b.add_vertex(Point3::new(0.0, d, h));
    let e0 = line_edge(
        &mut b,
        Point3::new(0.0, 0.0, h),
        Point3::new(0.0, 0.0, 0.0),
        v1,
        v0,
    )?;
    let e1 = line_edge(
        &mut b,
        Point3::new(w, 0.0, h),
        Point3::new(w, 0.0, 0.0),
        v3,
        v2,
    )?;
    let e2 = line_edge(
        &mut b,
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(w, 0.0, 0.0),
        v0,
        v2,
    )?;
    let e3 = line_edge(
        &mut b,
        Point3::new(0.0, 0.0, h),
        Point3::new(w, 0.0, h),
        v1,
        v3,
    )?;
    let e4 = line_edge(&mut b, Point3::new(w, d, h), Point3::new(w, d, 0.0), v5, v4)?;
    let e5 = line_edge(
        &mut b,
        Point3::new(w, 0.0, 0.0),
        Point3::new(w, d, 0.0),
        v2,
        v4,
    )?;
    let e6 = line_edge(&mut b, Point3::new(w, 0.0, h), Point3::new(w, d, h), v3, v5)?;
    let e7 = line_edge(
        &mut b,
        Point3::new(0.0, d, h),
        Point3::new(0.0, d, 0.0),
        v7,
        v6,
    )?;
    let e8 = line_edge(
        &mut b,
        Point3::new(w, d, 0.0),
        Point3::new(0.0, d, 0.0),
        v4,
        v6,
    )?;
    let e9 = line_edge(&mut b, Point3::new(w, d, h), Point3::new(0.0, d, h), v5, v7)?;
    let e10 = line_edge(
        &mut b,
        Point3::new(0.0, d, 0.0),
        Point3::new(0.0, 0.0, 0.0),
        v6,
        v0,
    )?;
    let e11 = line_edge(
        &mut b,
        Point3::new(0.0, d, h),
        Point3::new(0.0, 0.0, h),
        v7,
        v1,
    )?;
    let f0 = planar_face(
        &mut b,
        Point3::new(0.0, 0.0, 0.0),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
        true,
        vec![
            used(e2, Sense::Forward),
            used(e1, Sense::Reversed),
            used(e3, Sense::Reversed),
            used(e0, Sense::Forward),
        ],
    )?;
    let f1 = planar_face(
        &mut b,
        Point3::new(w, 0.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
        Vector3::new(0.0, 1.0, 0.0),
        false,
        vec![
            used(e5, Sense::Forward),
            used(e4, Sense::Reversed),
            used(e6, Sense::Reversed),
            used(e1, Sense::Forward),
        ],
    )?;
    let f2 = planar_face(
        &mut b,
        Point3::new(w, d, 0.0),
        Vector3::new(0.0, 0.0, -1.0),
        Vector3::new(-1.0, 0.0, 0.0),
        true,
        vec![
            used(e8, Sense::Forward),
            used(e7, Sense::Reversed),
            used(e9, Sense::Reversed),
            used(e4, Sense::Forward),
        ],
    )?;
    let f3 = planar_face(
        &mut b,
        Point3::new(0.0, d, 0.0),
        Vector3::new(0.0, -1.0, 0.0),
        Vector3::new(0.0, 0.0, -1.0),
        false,
        vec![
            used(e10, Sense::Forward),
            used(e0, Sense::Reversed),
            used(e11, Sense::Reversed),
            used(e7, Sense::Forward),
        ],
    )?;
    let f4 = planar_face(
        &mut b,
        Point3::new(w * 0.5, d * 0.5, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        Vector3::new(1.0, 0.0, 0.0),
        true,
        vec![
            used(e10, Sense::Reversed),
            used(e8, Sense::Reversed),
            used(e5, Sense::Reversed),
            used(e2, Sense::Reversed),
        ],
    )?;
    let f5 = planar_face(
        &mut b,
        Point3::new(w * 0.5, d * 0.5, h),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        true,
        vec![
            used(e3, Sense::Forward),
            used(e6, Sense::Forward),
            used(e9, Sense::Forward),
            used(e11, Sense::Forward),
        ],
    )?;
    finish_solid(b, &[f0, f1, f2, f3, f4, f5])
}

/// Builds the revolution solid of `radius` and `height` about the z axis
/// (cylinder when both radii are `radius`; the reference's one-axis
/// assembly: lateral wall, two planar caps, the seam meridian, 2
/// vertices / 3 edges / 3 faces).
///
/// Registration order: vertices `[top seam point, bottom seam point]`
/// (top first, data-pinned §27), edges `[top circle, seam, bottom
/// circle]`, faces `[lateral wall, top cap, bottom cap]`. The lateral
/// wire runs top circle, seam down, bottom circle, seam up (the
/// reference's wire order, with the direction flags carrying the kernel's
/// orientation convention).
fn revolved_solid(
    wall: Surface,
    radius_bottom: f64,
    radius_top: f64,
    height: f64,
) -> Result<Body, BuildError> {
    if !(radius_bottom > 0.0 && height > 0.0) {
        return Err(BuildError::InvalidPrimitive {
            reason: "revolution needs positive bottom radius and height",
        });
    }
    if radius_top <= 0.0 {
        return Err(BuildError::InvalidPrimitive {
            reason: "revolution needs a positive top radius",
        });
    }
    let mut b = BodyBuilder::new();
    let top = b.add_vertex(Point3::new(radius_top, 0.0, height));
    let bottom = b.add_vertex(Point3::new(radius_bottom, 0.0, 0.0));
    // Edges: top circle, seam (bottom -> top), bottom circle.
    let e_top = circle_edge(&mut b, height, radius_top, top)?;
    let e_seam = line_edge(
        &mut b,
        Point3::new(radius_bottom, 0.0, 0.0),
        Point3::new(radius_top, 0.0, height),
        bottom,
        top,
    )?;
    let e_bottom = circle_edge(&mut b, 0.0, radius_bottom, bottom)?;
    // Lateral wall over the seam-split ring; CCW in (u, v).
    let f_wall = b.add_face(
        wall,
        true,
        vec![Loop {
            uses: vec![
                used(e_top, Sense::Reversed),
                used(e_seam, Sense::Reversed),
                used(e_bottom, Sense::Forward),
                used(e_seam, Sense::Forward),
            ],
        }],
        &TOL,
    )?;
    // Caps: the top rides its circle forward (CCW around +z), the bottom
    // backward (CCW around its -z outward).
    let f_top = planar_face(
        &mut b,
        Point3::new(0.0, 0.0, height),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        true,
        vec![used(e_top, Sense::Forward)],
    )?;
    let f_bottom = planar_face(
        &mut b,
        Point3::new(0.0, 0.0, 0.0),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        false,
        vec![used(e_bottom, Sense::Reversed)],
    )?;
    finish_solid(b, &[f_wall, f_top, f_bottom])
}

/// Builds the cylinder `radius` about the z axis spanning `z in
/// [0, height]` (corresponds to `BRepPrimAPI_MakeCylinder(radius,
/// height)`).
pub fn cylinder_solid(radius: f64, height: f64) -> Result<Body, BuildError> {
    if !(radius > 0.0 && height > 0.0) {
        return Err(BuildError::InvalidPrimitive {
            reason: "cylinder needs positive radius and height",
        });
    }
    let wall = Surface::Cylinder(
        Cylinder::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            radius,
        )
        .map_err(|_| BuildError::InvalidPrimitive {
            reason: "degenerate cylinder frame",
        })?,
    );
    revolved_solid(wall, radius, radius, height)
}

/// Builds the cone frustum `r1` at `z = 0` narrowing or widening to `r2`
/// at `z = height` about the z axis (corresponds to
/// `BRepPrimAPI_MakeCone(r1, r2, height)`). A zero `r2` builds the apex
/// cone with the apex at `z = height` and a single base cap. The wall
/// surface's v axis points away from the apex (the kernel's cone point
/// rule).
pub fn cone_solid(r1: f64, r2: f64, height: f64) -> Result<Body, BuildError> {
    if !(r1 > 0.0 && r2 >= 0.0 && height > 0.0) || r1 == r2 {
        return Err(BuildError::InvalidPrimitive {
            reason: "cone needs a positive base radius, a non-negative distinct top radius and height",
        });
    }
    // The apex sits where the radius hits zero; the surface axis points
    // away from it so the radius grows along v.
    let apex_z = r1 * height / (r1 - r2);
    let tan_semi = (r1 - r2).abs() / height;
    let axis_dir = if r1 < r2 { 1.0 } else { -1.0 };
    let wall = Surface::Cone(
        Cone::try_new(
            Point3::new(0.0, 0.0, apex_z),
            Vector3::new(0.0, 0.0, axis_dir),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            tan_semi.atan(),
        )
        .map_err(|_| BuildError::InvalidPrimitive {
            reason: "degenerate cone frame",
        })?,
    );
    if r2 == 0.0 {
        return apex_cone_solid(wall, r1, height);
    }
    revolved_solid(wall, r1, r2, height)
}

/// Builds the apex cone from its conical wall: two vertices, three edges
/// (bottom circle, seam, degenerate apex edge) and two faces (wall and
/// base cap).
fn apex_cone_solid(wall: Surface, radius_bottom: f64, height: f64) -> Result<Body, BuildError> {
    let mut b = BodyBuilder::new();
    let base = b.add_vertex(Point3::new(radius_bottom, 0.0, 0.0));
    let apex = b.add_vertex(Point3::new(0.0, 0.0, height));
    let e_bottom = circle_edge(&mut b, 0.0, radius_bottom, base)?;
    let e_seam = line_edge(
        &mut b,
        Point3::new(radius_bottom, 0.0, 0.0),
        Point3::new(0.0, 0.0, height),
        base,
        apex,
    )?;
    let e_apex = b.add_degenerated_edge(apex, &TOL)?;
    let f_wall = b.add_face(
        wall,
        true,
        vec![Loop {
            uses: vec![
                used(e_bottom, Sense::Forward),
                used(e_seam, Sense::Forward),
                used(e_apex, Sense::Forward),
                used(e_seam, Sense::Reversed),
            ],
        }],
        &TOL,
    )?;
    let f_bottom = planar_face(
        &mut b,
        Point3::new(0.0, 0.0, 0.0),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        false,
        vec![used(e_bottom, Sense::Reversed)],
    )?;
    finish_solid(b, &[f_wall, f_bottom])
}

/// Builds the torus `major_radius` about the z axis with tube radius
/// `minor_radius` (corresponds to `BRepPrimAPI_MakeTorus(major, minor)`):
/// one vertex at the seam crossing, the v-seam meridian circle and the
/// u-seam ring, and one lateral toroidal face whose wire runs both seams
/// twice.
pub fn torus_solid(major_radius: f64, minor_radius: f64) -> Result<Body, BuildError> {
    if !(minor_radius > 0.0 && major_radius > minor_radius) {
        return Err(BuildError::InvalidPrimitive {
            reason: "torus needs a positive minor radius smaller than the major radius",
        });
    }
    let mut b = BodyBuilder::new();
    let crossing = b.add_vertex(Point3::new(major_radius + minor_radius, 0.0, 0.0));
    let v_seam = Circle3::try_new(
        Point3::new(major_radius, 0.0, 0.0),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
        minor_radius,
    )
    .map_err(|_| BuildError::InvalidPrimitive {
        reason: "degenerate torus meridian",
    })?;
    let u_seam = Circle3::try_new(
        Point3::new(0.0, 0.0, 0.0),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        major_radius + minor_radius,
    )
    .map_err(|_| BuildError::InvalidPrimitive {
        reason: "degenerate torus equator",
    })?;
    let e_v = b.add_edge(Curve3::Circle(v_seam), (0.0, TAU), crossing, crossing, &TOL)?;
    let e_u = b.add_edge(Curve3::Circle(u_seam), (0.0, TAU), crossing, crossing, &TOL)?;
    let surface = Surface::Torus(
        Torus::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            major_radius,
            minor_radius,
        )
        .map_err(|_| BuildError::InvalidPrimitive {
            reason: "degenerate torus frame",
        })?,
    );
    let face = b.add_face(
        surface,
        true,
        vec![Loop {
            uses: vec![
                used(e_u, Sense::Forward),
                used(e_v, Sense::Forward),
                used(e_u, Sense::Reversed),
                used(e_v, Sense::Reversed),
            ],
        }],
        &TOL,
    )?;
    finish_solid(b, &[face])
}

/// One planar face over an explicit right-handed `(u, v)` frame whose
/// normal is the outward direction and whose loop runs counter-clockwise.
fn oriented_plane_face(
    b: &mut BodyBuilder,
    origin: Point3<f64>,
    u: Vector3<f64>,
    v: Vector3<f64>,
    uses: Vec<EdgeUse>,
) -> Result<FaceId, BuildError> {
    let plane = Plane::try_new(origin, u, v).map_err(|_| BuildError::InvalidPrimitive {
        reason: "degenerate plane frame",
    })?;
    b.add_face(Surface::Plane(plane), true, vec![Loop { uses }], &TOL)
}

/// Builds the STEP right angular wedge: the triangular prism with the
/// right triangle `(0, 0)`, `(x, 0)`, `(ltx, y)` in the local xy plane
/// extruded along local z from `0` to `z` (corresponds to
/// `BRepPrimAPI_MakeWedge(x, y, z, ltx)`). Six vertices, nine edges and
/// five planar faces.
pub fn wedge_solid(x: f64, y: f64, z: f64, ltx: f64) -> Result<Body, BuildError> {
    if !(x > 0.0 && y > 0.0 && z > 0.0 && ltx.is_finite() && ltx >= 0.0 && ltx < x) {
        return Err(BuildError::InvalidPrimitive {
            reason: "wedge needs positive extents and ltx in [0, x)",
        });
    }
    let mut b = BodyBuilder::new();
    let v0 = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
    let v1 = b.add_vertex(Point3::new(0.0, 0.0, z));
    let v2 = b.add_vertex(Point3::new(ltx, y, 0.0));
    let v3 = b.add_vertex(Point3::new(ltx, y, z));
    let v4 = b.add_vertex(Point3::new(x, 0.0, 0.0));
    let v5 = b.add_vertex(Point3::new(x, 0.0, z));
    let p0 = Point3::new(0.0, 0.0, 0.0);
    let p1 = Point3::new(0.0, 0.0, z);
    let p2 = Point3::new(ltx, y, 0.0);
    let p3 = Point3::new(ltx, y, z);
    let p4 = Point3::new(x, 0.0, 0.0);
    let p5 = Point3::new(x, 0.0, z);
    let e0 = line_edge(&mut b, p0, p1, v0, v1)?;
    let e1 = line_edge(&mut b, p2, p3, v2, v3)?;
    let e2 = line_edge(&mut b, p4, p5, v4, v5)?;
    let e3 = line_edge(&mut b, p0, p4, v0, v4)?;
    let e4 = line_edge(&mut b, p1, p5, v1, v5)?;
    let e5 = line_edge(&mut b, p0, p2, v0, v2)?;
    let e6 = line_edge(&mut b, p1, p3, v1, v3)?;
    let e7 = line_edge(&mut b, p4, p2, v4, v2)?;
    let e8 = line_edge(&mut b, p5, p3, v5, v3)?;
    let f_y0 = oriented_plane_face(
        &mut b,
        p0,
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 0.0, 1.0),
        vec![
            used(e3, Sense::Forward),
            used(e2, Sense::Forward),
            used(e4, Sense::Reversed),
            used(e0, Sense::Reversed),
        ],
    )?;
    let f_bottom = oriented_plane_face(
        &mut b,
        p0,
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, -1.0, 0.0),
        vec![
            used(e5, Sense::Forward),
            used(e7, Sense::Reversed),
            used(e3, Sense::Reversed),
        ],
    )?;
    let f_top = oriented_plane_face(
        &mut b,
        p1,
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        vec![
            used(e4, Sense::Forward),
            used(e8, Sense::Forward),
            used(e6, Sense::Reversed),
        ],
    )?;
    let left_v = Vector3::new(ltx, y, 0.0).normalize();
    let f_left = oriented_plane_face(
        &mut b,
        p0,
        Vector3::new(0.0, 0.0, 1.0),
        left_v,
        vec![
            used(e0, Sense::Forward),
            used(e6, Sense::Forward),
            used(e1, Sense::Reversed),
            used(e5, Sense::Reversed),
        ],
    )?;
    let right_u = Vector3::new(ltx - x, y, 0.0).normalize();
    let f_right = oriented_plane_face(
        &mut b,
        p4,
        right_u,
        Vector3::new(0.0, 0.0, 1.0),
        vec![
            used(e7, Sense::Forward),
            used(e1, Sense::Forward),
            used(e8, Sense::Reversed),
            used(e2, Sense::Reversed),
        ],
    )?;
    finish_solid(b, &[f_y0, f_bottom, f_top, f_left, f_right])
}

/// Builds the sphere `radius` about the origin (corresponds to
/// `BRepPrimAPI_MakeSphere(radius)`; the reference's
/// revolution assembly: two poles, the seam meridian over the shifted
/// window `[3π/2, 5π/2]` on the x>0 side running south to north, two
/// degenerated pole edges, and one spherical face whose wire runs north
/// degenerate, seam, south degenerate, seam).
///
/// Registration order: vertices `[north pole, south pole]` (north first,
/// data-pinned §27), edges `[north degenerate, seam, south degenerate]`,
/// faces `[the spherical face]`.
pub fn sphere_solid(radius: f64) -> Result<Body, BuildError> {
    if radius <= 0.0 || radius.is_nan() {
        return Err(BuildError::InvalidPrimitive {
            reason: "sphere needs positive radius",
        });
    }
    let mut b = BodyBuilder::new();
    let north = b.add_vertex(Point3::new(0.0, 0.0, radius));
    let south = b.add_vertex(Point3::new(0.0, 0.0, -radius));
    // Edges: north degenerate, seam (south -> north over the shifted
    // window), south degenerate.
    let e_north = b.add_degenerated_edge(north, &TOL)?;
    let meridian = Curve3::Circle(
        Circle3::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            radius,
        )
        .map_err(|_| BuildError::InvalidPrimitive {
            reason: "degenerate meridian radius",
        })?,
    );
    let e_seam = b.add_edge(
        meridian,
        (1.5 * std::f64::consts::PI, 2.5 * std::f64::consts::PI),
        south,
        north,
        &TOL,
    )?;
    let e_south = b.add_degenerated_edge(south, &TOL)?;
    // The single spherical face over the seam-split ring; CCW in (u, v).
    let surface = Surface::Sphere(
        Sphere::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            radius,
        )
        .map_err(|_| BuildError::InvalidPrimitive {
            reason: "degenerate sphere frame",
        })?,
    );
    let face = b.add_face(
        surface,
        true,
        vec![Loop {
            uses: vec![
                used(e_north, Sense::Reversed),
                used(e_seam, Sense::Reversed),
                used(e_south, Sense::Forward),
                used(e_seam, Sense::Forward),
            ],
        }],
        &TOL,
    )?;
    finish_solid(b, &[face])
}

/// Builds the ellipsoid with semi-axes `semi_axis_1`, `semi_axis_2` and
/// `semi_axis_3` along local x, y and z, centered at the origin. The surface
/// is the exact rational B-spline affine image of the sphere scaffold; the
/// seam meridian is an `Ellipse3` south to north on the +x side.
pub fn ellipsoid_solid(
    semi_axis_1: f64,
    semi_axis_2: f64,
    semi_axis_3: f64,
) -> Result<Body, BuildError> {
    if !(semi_axis_1 > 0.0
        && semi_axis_2 > 0.0
        && semi_axis_3 > 0.0
        && semi_axis_1.is_finite()
        && semi_axis_2.is_finite()
        && semi_axis_3.is_finite())
    {
        return Err(BuildError::InvalidPrimitive {
            reason: "ellipsoid needs positive finite semi-axes",
        });
    }
    let origin = Point3::origin();
    let x = Vector3::new(1.0, 0.0, 0.0);
    let y = Vector3::new(0.0, 1.0, 0.0);
    let z = Vector3::new(0.0, 0.0, 1.0);
    let mut b = BodyBuilder::new();
    let north = b.add_vertex(Point3::new(0.0, 0.0, semi_axis_3));
    let south = b.add_vertex(Point3::new(0.0, 0.0, -semi_axis_3));
    let e_north = b.add_degenerated_edge(north, &TOL)?;
    let meridian = Curve3::Ellipse(
        Ellipse3::try_new(origin, x, z, semi_axis_1, semi_axis_3).map_err(|_| {
            BuildError::InvalidPrimitive {
                reason: "degenerate ellipsoid meridian frame",
            }
        })?,
    );
    let e_seam = b.add_edge(
        meridian,
        (1.5 * std::f64::consts::PI, 2.5 * std::f64::consts::PI),
        south,
        north,
        &TOL,
    )?;
    let e_south = b.add_degenerated_edge(south, &TOL)?;
    let surface = convert_surface::ellipsoid_to_bspline(
        origin,
        x,
        y,
        z,
        [semi_axis_1, semi_axis_2, semi_axis_3],
    )
    .map_err(|_| BuildError::InvalidPrimitive {
        reason: "ellipsoid surface did not convert",
    })?;
    let face = b.add_face(
        Surface::Spline(surface),
        true,
        vec![Loop {
            uses: vec![
                used(e_north, Sense::Reversed),
                used(e_seam, Sense::Reversed),
                used(e_south, Sense::Forward),
                used(e_seam, Sense::Forward),
            ],
        }],
        &TOL,
    )?;
    finish_solid(b, &[face])
}

/// Builds the eccentric cone with elliptic base semi-axes `semi_axis_1`
/// (local x) and `semi_axis_2` (local y), height along local z, top-section
/// ratio `ratio`, and top center offset `(x_offset, y_offset)`. The lateral
/// surface is the exact degree (2,1) rational B-spline of the linear section
/// blend; a positive ratio closes with a top cap, ratio zero ends at an apex.
#[allow(clippy::too_many_arguments)]
pub fn eccentric_cone_solid(
    semi_axis_1: f64,
    semi_axis_2: f64,
    height: f64,
    x_offset: f64,
    y_offset: f64,
    ratio: f64,
) -> Result<Body, BuildError> {
    if !(semi_axis_1 > 0.0
        && semi_axis_2 > 0.0
        && height > 0.0
        && ratio >= 0.0
        && semi_axis_1.is_finite()
        && semi_axis_2.is_finite()
        && height.is_finite()
        && ratio.is_finite()
        && x_offset.is_finite()
        && y_offset.is_finite())
    {
        return Err(BuildError::InvalidPrimitive {
            reason: "eccentric cone needs positive semi-axes and height, non-negative ratio and finite offsets",
        });
    }
    let origin = Point3::origin();
    let x = Vector3::new(1.0, 0.0, 0.0);
    let y = Vector3::new(0.0, 1.0, 0.0);
    let z = Vector3::new(0.0, 0.0, 1.0);
    let top_center = Point3::new(x_offset, y_offset, height);
    let base_seam = Point3::new(semi_axis_1, 0.0, 0.0);
    let top_seam = top_center + x * (semi_axis_1 * ratio);
    let mut b = BodyBuilder::new();
    let base = b.add_vertex(base_seam);
    let top = b.add_vertex(top_seam);
    let base_ellipse = Ellipse3::try_new(origin, x, y, semi_axis_1, semi_axis_2).map_err(|_| {
        BuildError::InvalidPrimitive {
            reason: "degenerate eccentric cone base frame",
        }
    })?;
    let e_bottom = b.add_edge(Curve3::Ellipse(base_ellipse), (0.0, TAU), base, base, &TOL)?;
    let e_seam = line_edge(&mut b, base_seam, top_seam, base, top)?;
    let surface = convert_surface::eccentric_cone_to_bspline(
        origin,
        x,
        y,
        z,
        semi_axis_1,
        semi_axis_2,
        height,
        x_offset,
        y_offset,
        ratio,
    )
    .map_err(|_| BuildError::InvalidPrimitive {
        reason: "eccentric cone surface did not convert",
    })?;
    let bottom_plane = Plane::try_new(origin, x, -y).map_err(|_| BuildError::InvalidPrimitive {
        reason: "degenerate eccentric cone base plane",
    })?;
    let bottom = b.add_face(
        Surface::Plane(bottom_plane),
        true,
        vec![Loop {
            uses: vec![used(e_bottom, Sense::Reversed)],
        }],
        &TOL,
    )?;
    if ratio > 0.0 {
        let top_ellipse =
            Ellipse3::try_new(top_center, x, y, ratio * semi_axis_1, ratio * semi_axis_2).map_err(
                |_| BuildError::InvalidPrimitive {
                    reason: "degenerate eccentric cone top frame",
                },
            )?;
        let e_top = b.add_edge(Curve3::Ellipse(top_ellipse), (0.0, TAU), top, top, &TOL)?;
        let wall = b.add_face(
            Surface::Spline(surface),
            true,
            vec![Loop {
                uses: vec![
                    used(e_top, Sense::Reversed),
                    used(e_seam, Sense::Reversed),
                    used(e_bottom, Sense::Forward),
                    used(e_seam, Sense::Forward),
                ],
            }],
            &TOL,
        )?;
        let top_plane =
            Plane::try_new(top_center, x, y).map_err(|_| BuildError::InvalidPrimitive {
                reason: "degenerate eccentric cone top plane",
            })?;
        let top_face = b.add_face(
            Surface::Plane(top_plane),
            true,
            vec![Loop {
                uses: vec![used(e_top, Sense::Forward)],
            }],
            &TOL,
        )?;
        finish_solid(b, &[wall, bottom, top_face])
    } else {
        let e_apex = b.add_degenerated_edge(top, &TOL)?;
        let wall = b.add_face(
            Surface::Spline(surface),
            true,
            vec![Loop {
                uses: vec![
                    used(e_apex, Sense::Forward),
                    used(e_seam, Sense::Reversed),
                    used(e_bottom, Sense::Forward),
                    used(e_seam, Sense::Forward),
                ],
            }],
            &TOL,
        )?;
        finish_solid(b, &[wall, bottom])
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    #[test]
    fn box_registers_the_reference_subshape_counts() {
        let body = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let topo = body.topo();
        assert_eq!(topo.len_vertices(), 8);
        assert_eq!(topo.len_edges(), 12);
        assert_eq!(topo.len_faces(), 6);
        assert_eq!(topo.len_shells(), 1);
        assert_eq!(topo.len_solids(), 1);
    }

    #[test]
    fn prism_registers_the_reference_subshape_counts() {
        let prism = prism_solid(1.0, 1.0, 1.0).unwrap();
        let topo = prism.topo();
        assert_eq!(topo.len_vertices(), 8);
        assert_eq!(topo.len_edges(), 12);
        assert_eq!(topo.len_faces(), 6);
        assert_eq!(topo.len_shells(), 1);
        assert_eq!(topo.len_solids(), 1);
        // Face order is y-min, x-max, y-max, x-min, z-min, z-max.
        let f1 = prism.face(ocad_topo::FaceId(1)).unwrap();
        let Surface::Plane(p1) = &f1.surface else {
            panic!("prism face 1 should be planar");
        };
        let o = p1.origin();
        assert_eq!((o.x, o.y, o.z), (1.0, 0.0, 0.0));
    }

    #[test]
    fn revolved_solids_register_the_reference_subshape_counts() {
        let cyl = cylinder_solid(1.0, 2.0).unwrap();
        assert_eq!(cyl.topo().len_vertices(), 2);
        assert_eq!(cyl.topo().len_edges(), 3);
        assert_eq!(cyl.topo().len_faces(), 3);
        let cone = cone_solid(1.0, 0.5, 2.0).unwrap();
        assert_eq!(cone.topo().len_vertices(), 2);
        assert_eq!(cone.topo().len_edges(), 3);
        assert_eq!(cone.topo().len_faces(), 3);
        let apex = cone_solid(1.0, 0.0, 2.0).unwrap();
        assert_eq!(apex.topo().len_vertices(), 2);
        assert_eq!(apex.topo().len_edges(), 3);
        assert_eq!(apex.topo().len_faces(), 2);
    }

    #[test]
    fn sphere_registers_the_reference_subshape_counts() {
        let sphere = sphere_solid(1.0).unwrap();
        assert_eq!(sphere.topo().len_vertices(), 2);
        assert_eq!(sphere.topo().len_edges(), 3);
        assert_eq!(sphere.topo().len_faces(), 1);
    }

    #[test]
    fn torus_registers_the_reference_subshape_counts() {
        let torus = torus_solid(3.0, 1.0).unwrap();
        assert_eq!(torus.topo().len_vertices(), 1);
        assert_eq!(torus.topo().len_edges(), 2);
        assert_eq!(torus.topo().len_faces(), 1);
        assert_eq!(torus.topo().len_shells(), 1);
        assert_eq!(torus.topo().len_solids(), 1);
    }

    #[test]
    fn wedge_registers_the_reference_subshape_counts() {
        let wedge = wedge_solid(4.0, 3.0, 2.0, 1.0).unwrap();
        assert_eq!(wedge.topo().len_vertices(), 6);
        assert_eq!(wedge.topo().len_edges(), 9);
        assert_eq!(wedge.topo().len_faces(), 5);
        assert_eq!(wedge.topo().len_shells(), 1);
        assert_eq!(wedge.topo().len_solids(), 1);
    }

    #[test]
    fn ellipsoid_registers_the_sphere_topology() {
        let ellipsoid = ellipsoid_solid(3.0, 4.0, 5.0).unwrap();
        assert_eq!(ellipsoid.topo().len_vertices(), 2);
        assert_eq!(ellipsoid.topo().len_edges(), 3);
        assert_eq!(ellipsoid.topo().len_faces(), 1);
        assert_eq!(ellipsoid.topo().len_shells(), 1);
        assert_eq!(ellipsoid.topo().len_solids(), 1);
    }

    #[test]
    fn eccentric_cone_registers_frustum_and_apex_topology() {
        let frustum = eccentric_cone_solid(3.0, 4.0, 5.0, 1.0, 2.0, 0.5).unwrap();
        assert_eq!(frustum.topo().len_vertices(), 2);
        assert_eq!(frustum.topo().len_edges(), 3);
        assert_eq!(frustum.topo().len_faces(), 3);
        assert_eq!(frustum.topo().len_shells(), 1);
        assert_eq!(frustum.topo().len_solids(), 1);
        let apex = eccentric_cone_solid(3.0, 4.0, 5.0, 1.0, 2.0, 0.0).unwrap();
        assert_eq!(apex.topo().len_vertices(), 2);
        assert_eq!(apex.topo().len_edges(), 3);
        assert_eq!(apex.topo().len_faces(), 2);
        assert_eq!(apex.topo().len_shells(), 1);
        assert_eq!(apex.topo().len_solids(), 1);
    }

    #[test]
    fn invalid_arguments_are_rejected() {
        assert!(box_solid([0.0; 3], 0.0, 1.0, 1.0).is_err());
        assert!(cylinder_solid(-1.0, 1.0).is_err());
        assert!(cone_solid(1.0, 1.0, 2.0).is_err());
        assert!(cone_solid(0.0, 0.5, 2.0).is_err());
        assert!(sphere_solid(0.0).is_err());
        assert!(ellipsoid_solid(0.0, 1.0, 1.0).is_err());
        assert!(ellipsoid_solid(1.0, f64::NAN, 1.0).is_err());
        assert!(eccentric_cone_solid(1.0, 1.0, 1.0, 0.0, 0.0, -0.1).is_err());
        assert!(torus_solid(2.0, 2.0).is_err());
        assert!(torus_solid(1.0, 2.0).is_err());
        assert!(wedge_solid(4.0, 3.0, 2.0, 4.0).is_err());
        assert!(wedge_solid(4.0, 3.0, 2.0, -0.1).is_err());
        assert!(prism_solid(0.0, 1.0, 1.0).is_err());
        assert!(prism_solid(1.0, 1.0, -1.0).is_err());
    }

    #[test]
    fn box_faces_carry_the_reference_order_by_geometry() {
        // The first face is the x-min wall, the last the z-max cap.
        let body = box_solid([1.0, 2.0, 3.0], 1.0, 1.0, 1.0).unwrap();
        let f0 = body.face(ocad_topo::FaceId(0)).unwrap();
        let f5 = body.face(ocad_topo::FaceId(5)).unwrap();
        let Surface::Plane(p0) = &f0.surface else {
            panic!("box face 0 should be planar");
        };
        let Surface::Plane(p5) = &f5.surface else {
            panic!("box face 5 should be planar");
        };
        // x-min plane: its frame's u is the z axis.
        assert_eq!(p0.u_dir(), Vector3::new(0.0, 0.0, 1.0));
        // z-max cap: its frame's u is the x axis.
        assert_eq!(p5.u_dir(), Vector3::new(1.0, 0.0, 0.0));
    }
}
