//! Body-level analytic-to-spline conversion (the whole-shape
//! nurbs-conversion form of the reference): the topology, senses and
//! tolerances stay untouched while every analytic curve and surface
//! payload is replaced by its exact clamped rational B-spline
//! equivalent (K-03, S-06; provenance in tech-selection §28).
//!
//! Scope: line/circle/ellipse edge curves; plane, cylinder, cone,
//! sphere and torus faces. Full-turn revolution faces convert over the
//! whole turn; planar faces convert over their boundary's UV rectangle
//! (curve-exact for lines and in-plane circles, sampled otherwise);
//! axial heights come from the boundary's axis projections. Carriers
//! that are already splines pass through.

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_geom::{BSplineCurve, Plane, convert_curve, convert_surface};
use ocad_math::Tolerances;
use ocad_topo::FaceId;
use ocad_topo::Loop;

use crate::BuildError;

/// Wraps a shell's own tolerance into the builder's tolerance bundle
/// (the linear slot; the shell carries no fuzzy of its own).
fn tolerance_unit(tolerance: f64) -> Tolerances {
    Tolerances {
        linear: tolerance,
        ..Tolerances::spike()
    }
}

/// The whole-body conversion: same vertex positions, edge ranges, face
/// loops, senses and tolerances; analytic payloads become splines.
pub fn nurbs_convert_body(body: &Body, tolerances: &Tolerances) -> Result<Body, BuildError> {
    let mut out = crate::BodyBuilder::new();
    let topo = body.topo();
    for i in 0..topo.len_vertices() {
        let point = body
            .point(ocad_topo::VertexId(i as u32))
            .map_err(|_| BuildError::MissingPrerequisite)?;
        out.add_vertex(point);
    }
    for i in 0..topo.len_edges() {
        let edge = ocad_topo::EdgeId(i as u32);
        let (Some(start), Some(end)) = (topo.edge_start(edge), topo.edge_end(edge)) else {
            return Err(BuildError::MissingPrerequisite);
        };
        let geometry = body
            .edge(edge)
            .map_err(|_| BuildError::MissingPrerequisite)?;
        let shape_tolerances = Tolerances {
            linear: geometry.tolerance,
            ..*tolerances
        };
        if geometry.degenerated {
            out.add_degenerated_edge(start, &shape_tolerances)?;
            continue;
        }
        let curve = convert_edge_curve(&geometry.curve, geometry.range)?;
        out.add_edge(curve, geometry.range, start, end, &shape_tolerances)?;
    }
    for i in 0..topo.len_faces() {
        let face = FaceId(i as u32);
        let loops: Vec<Loop> = topo.face_loops(face).unwrap_or(&[]).to_vec();
        let geometry = body
            .face(face)
            .map_err(|_| BuildError::MissingPrerequisite)?;
        let surface = convert_face_surface(body, face, &geometry.surface, tolerances.linear)?;
        let shape_tolerances = Tolerances {
            linear: geometry.tolerance,
            ..*tolerances
        };
        let sense = geometry.sense != turns_over(&geometry.surface);
        let own_range = |edge| body.edge(edge).ok().map(|geometry| geometry.range);
        let told =
            crate::seam::seam_pcurves(body, face, (&surface, sense), own_range).filter(|pcurves| {
                let near = tolerances.linear.max(1.0e-7);
                crate::seam::follow_their_edges(&out.body, &surface, pcurves, near)
            });
        let made = out.add_face(surface, sense, loops, &shape_tolerances)?;
        for pcurve in told.into_iter().flatten() {
            out.add_face_pcurve_with_sense(
                made,
                pcurve.edge,
                pcurve.curve,
                pcurve.range,
                pcurve.sense,
            )?;
        }
    }
    for i in 0..topo.len_shells() {
        let shell = ocad_topo::ShellId(i as u32);
        let faces = topo.shell_faces(shell).unwrap_or(&[]).to_vec();
        let tolerance = body
            .shell_tolerance(shell)
            .map_err(|_| BuildError::MissingPrerequisite)?;
        out.add_shell(faces, &tolerance_unit(tolerance))
            .map_err(|_| BuildError::MissingPrerequisite)?;
    }
    for i in 0..topo.len_solids() {
        let solid = ocad_topo::SolidId(i as u32);
        let Some(shell) = topo.solid_shell(solid) else {
            return Err(BuildError::MissingPrerequisite);
        };
        out.add_solid(shell)
            .map_err(|_| BuildError::MissingPrerequisite)?;
    }
    Ok(out.build())
}

/// The spline rejection mapping: a conversion failure means the input
/// carrier left the covered scope.
fn reject(e: ocad_geom::GeomError) -> BuildError {
    let _ = e;
    BuildError::InvalidPrimitive {
        reason: "conversion covers line/circle/ellipse curves and plane/cylinder/cone/sphere/torus faces",
    }
}

/// One edge curve's spline form over the edge's own range.
pub(crate) fn convert_edge_curve(curve: &Curve3, range: (f64, f64)) -> Result<Curve3, BuildError> {
    match curve {
        Curve3::Line(line) => {
            let spline: BSplineCurve =
                convert_curve::line_to_bspline(line, range.0, range.1).map_err(reject)?;
            Ok(Curve3::Spline(spline))
        }
        Curve3::Circle(circle) => {
            let spline =
                convert_curve::circle_arc_to_bspline(circle, range.0, range.1).map_err(reject)?;
            Ok(Curve3::Spline(spline))
        }
        Curve3::Ellipse(ellipse) => {
            let spline =
                convert_curve::ellipse_arc_to_bspline(ellipse, range.0, range.1).map_err(reject)?;
            Ok(Curve3::Spline(spline))
        }
        Curve3::Spline(_) => Ok(curve.clone()),
        _ => Err(BuildError::InvalidPrimitive {
            reason: "conversion covers line/circle/ellipse edge curves",
        }),
    }
}

/// Whether the normal turns over when `surface` is written by its parameters.
/// An axial carrier's normal points away from its axis or centre whatever its
/// frame; the parameters of a left-handed frame give the opposite one.
pub(crate) fn turns_over(surface: &Surface) -> bool {
    let left = |x: Vector3<f64>, y: Vector3<f64>, z: Vector3<f64>| x.cross(&y).dot(&z) < 0.0;
    match surface {
        Surface::Cylinder(s) => left(s.x_dir(), s.y_dir(), s.axis()),
        Surface::Cone(s) => left(s.x_dir(), s.y_dir(), s.axis()),
        Surface::Sphere(s) => left(s.x_dir(), s.y_dir(), s.z_dir()),
        Surface::Torus(s) => left(s.x_dir(), s.y_dir(), s.z_dir()),
        _ => false,
    }
}

/// One face surface's spline form. Planar faces read their UV rectangle
/// off the boundary; axial faces read their height window the same way;
/// full quadrics convert over their natural domains.
pub(crate) fn convert_face_surface(
    body: &Body,
    face: FaceId,
    surface: &Surface,
    tolerance: f64,
) -> Result<Surface, BuildError> {
    match surface {
        Surface::Plane(plane) => {
            let (u1, u2, v1, v2) = plane_uv_rect(body, face, plane, tolerance)?;
            let spline =
                convert_surface::plane_to_bspline(plane, u1, u2, v1, v2).map_err(reject)?;
            Ok(Surface::Spline(spline))
        }
        Surface::Cylinder(cylinder) => {
            let (v1, v2) = axial_window(body, face, &cylinder.origin(), &cylinder.axis());
            let spline = convert_surface::cylinder_to_bspline(cylinder, v1, v2).map_err(reject)?;
            Ok(Surface::Spline(spline))
        }
        Surface::Cone(cone) => {
            let (v1, v2) = axial_window(body, face, &cone.apex(), &cone.axis());
            let spline = convert_surface::cone_to_bspline(cone, v1, v2).map_err(reject)?;
            Ok(Surface::Spline(spline))
        }
        Surface::Sphere(sphere) => {
            let spline = convert_surface::sphere_to_bspline(sphere).map_err(reject)?;
            Ok(Surface::Spline(spline))
        }
        Surface::Torus(torus) => {
            let spline = convert_surface::torus_to_bspline(torus).map_err(reject)?;
            Ok(Surface::Spline(spline))
        }
        Surface::Spline(_) => Ok(surface.clone()),
        _ => Err(BuildError::InvalidPrimitive {
            reason: "conversion covers plane/cylinder/cone/sphere/torus faces",
        }),
    }
}

/// The UV rectangle of a planar face's boundary: line edges contribute
/// their endpoints exactly, in-plane circles their bounding box
/// (an in-plane projection is an isometry), everything else a parameter
/// sweep. Vertex points join the sweep (pole hits).
fn plane_uv_rect(
    body: &Body,
    face: FaceId,
    plane: &Plane,
    tolerance: f64,
) -> Result<(f64, f64, f64, f64), BuildError> {
    let origin = plane.origin();
    let u_dir = plane.u_dir();
    let v_dir = plane.v_dir();
    let normal = u_dir.cross(&v_dir);
    let mut bounds = UvBounds::default();
    let include = |bounds: &mut UvBounds, p: &Point3<f64>| {
        let d = p - origin;
        bounds.include(d.dot(&u_dir), d.dot(&v_dir));
    };
    let loops = body
        .topo()
        .face_loops(face)
        .ok_or(BuildError::MissingPrerequisite)?;
    for loop_ in loops {
        for use_ in &loop_.uses {
            let geometry = body
                .edge(use_.edge)
                .map_err(|_| BuildError::MissingPrerequisite)?;
            if geometry.degenerated {
                continue;
            }
            match &geometry.curve {
                Curve3::Line(line) => {
                    include(&mut bounds, &line.point(geometry.range.0));
                    include(&mut bounds, &line.point(geometry.range.1));
                }
                Curve3::Circle(circle)
                    if ((circle.center() - origin).dot(&normal)).abs() <= tolerance
                        && (circle.normal().dot(&normal)).abs() >= 1.0 - tolerance =>
                {
                    // In-plane: the projection keeps the radius.
                    let c = circle.center() - origin;
                    let (cu, cv) = (c.dot(&u_dir), c.dot(&v_dir));
                    let r = circle.radius();
                    for &(du, dv) in &[(-r, 0.0), (r, 0.0), (0.0, -r), (0.0, r)] {
                        bounds.include(cu + du, cv + dv);
                    }
                }
                _ => {
                    for k in 0..=64 {
                        let t = geometry.range.0
                            + (geometry.range.1 - geometry.range.0) * k as f64 / 64.0;
                        if let Ok(p) = body.edge_point(use_.edge, t) {
                            include(&mut bounds, &p);
                        }
                    }
                }
            }
        }
    }
    let Some((u1, u2)) = bounds.u else {
        return Err(BuildError::InvalidPrimitive {
            reason: "planar face boundary has an empty UV rectangle",
        });
    };
    let Some((v1, v2)) = bounds.v else {
        return Err(BuildError::InvalidPrimitive {
            reason: "planar face boundary has an empty UV rectangle",
        });
    };
    if u2 <= u1 || v2 <= v1 {
        return Err(BuildError::InvalidPrimitive {
            reason: "planar face boundary has an empty UV rectangle",
        });
    }
    Ok((u1, u2, v1, v2))
}

/// A growing min/max pair for one parameter direction.
#[derive(Default, Clone, Copy)]
struct UvBounds {
    u: Option<(f64, f64)>,
    v: Option<(f64, f64)>,
}

impl UvBounds {
    fn include(&mut self, u: f64, v: f64) {
        self.u = Some(match self.u {
            Some((lo, hi)) => (lo.min(u), hi.max(u)),
            None => (u, u),
        });
        self.v = Some(match self.v {
            Some((lo, hi)) => (lo.min(v), hi.max(v)),
            None => (v, v),
        });
    }
}

/// The axial parameter window of a cylinder or cone wall: the boundary's
/// projections onto the axis.
fn axial_window(
    body: &Body,
    face: FaceId,
    anchor: &Point3<f64>,
    axis: &Vector3<f64>,
) -> (f64, f64) {
    let mut v_min = f64::INFINITY;
    let mut v_max = f64::NEG_INFINITY;
    let loops = body.topo().face_loops(face).unwrap_or(&[]).to_vec();
    for loop_ in &loops {
        for use_ in &loop_.uses {
            let Ok(geometry) = body.edge(use_.edge) else {
                continue;
            };
            let points = match &geometry.curve {
                Curve3::Line(line) => {
                    vec![line.point(geometry.range.0), line.point(geometry.range.1)]
                }
                _ => (0..=64)
                    .map(|k| {
                        let t = geometry.range.0
                            + (geometry.range.1 - geometry.range.0) * k as f64 / 64.0;
                        body.edge_point(use_.edge, t).unwrap_or(Point3::origin())
                    })
                    .collect(),
            };
            for p in points {
                let v = (p - *anchor).dot(axis);
                v_min = v_min.min(v);
                v_max = v_max.max(v);
            }
        }
    }
    if !v_min.is_finite() || v_max <= v_min {
        // An empty or flat window falls back to the anchor height so the
        // conversion's own guards reject a degenerate rectangle instead
        // of here.
        (0.0, 0.0)
    } else {
        (v_min, v_max)
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::prim;

    #[test]
    fn converted_box_keeps_the_counts_and_lands_all_spline() {
        let box_ = prim::box_solid([0.0, 0.0, 0.0], 1.0, 2.0, 3.0).unwrap();
        let converted = nurbs_convert_body(&box_, &Tolerances::spike()).unwrap();
        let (ta, tc) = (box_.topo(), converted.topo());
        assert_eq!(tc.len_vertices(), ta.len_vertices());
        assert_eq!(tc.len_edges(), ta.len_edges());
        assert_eq!(tc.len_faces(), ta.len_faces());
        assert_eq!(tc.len_shells(), ta.len_shells());
        assert_eq!(tc.len_solids(), ta.len_solids());
        for i in 0..tc.len_faces() {
            let surface = &converted.face(ocad_topo::FaceId(i as u32)).unwrap().surface;
            assert!(
                matches!(surface, Surface::Spline(_)),
                "face {i} stayed analytic"
            );
        }
        for i in 0..tc.len_edges() {
            let edge = ocad_topo::EdgeId(i as u32);
            let geometry = converted.edge(edge).unwrap();
            assert!(
                matches!(geometry.curve, Curve3::Spline(_)),
                "edge {i} stayed analytic"
            );
            // The analytic twin's ranges must survive: parameterization
            // preservation is what converted pave parameters ride on.
            assert_eq!(geometry.range, box_.edge(edge).unwrap().range);
        }
    }

    #[test]
    fn a_left_handed_wall_turns_its_face_over() {
        // The cone narrowing upwards has its axis down on an upright frame.
        for (r1, r2, turned) in [(2.0, 0.5, true), (0.5, 2.0, false)] {
            let cone = prim::cone_solid(r1, r2, 3.0).unwrap();
            let converted = nurbs_convert_body(&cone, &Tolerances::spike()).unwrap();
            let sense = |body: &Body| body.face(ocad_topo::FaceId(0)).unwrap().sense;
            assert_eq!(sense(&cone) != sense(&converted), turned);
        }
    }

    #[test]
    fn converted_sphere_keeps_the_pole_edges() {
        let sphere = prim::sphere_solid(1.5).unwrap();
        let converted = nurbs_convert_body(&sphere, &Tolerances::spike()).unwrap();
        let degenerated: Vec<bool> = (0..converted.topo().len_edges())
            .map(|i| {
                converted
                    .edge(ocad_topo::EdgeId(i as u32))
                    .unwrap()
                    .degenerated
            })
            .collect();
        assert_eq!(
            degenerated,
            vec![true, false, true],
            "pole edges must stay poles"
        );
        assert!(matches!(
            converted.face(ocad_topo::FaceId(0)).unwrap().surface,
            Surface::Spline(_)
        ));
        // The seam edge keeps its wrapping window.
        let seam = converted.edge(ocad_topo::EdgeId(1)).unwrap();
        let expected = sphere.edge(ocad_topo::EdgeId(1)).unwrap().range;
        assert_eq!(seam.range, expected);
    }
}
