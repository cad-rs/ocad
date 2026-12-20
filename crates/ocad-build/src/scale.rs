//! Positive uniform scaling of whole bodies: same topology, every geometric
//! payload scaled about a center, parameters mapped consistently across 3D
//! curves, surfaces, face windows and pcurves.

use nalgebra::{Point2, Point3, Vector2, Vector4};

use ocad_brep::{Body, DEFAULT_VERTEX_TOLERANCE, Pcurve};
use ocad_geom::{
    BSplineCurve, Circle2, Curve2, Ellipse2, Hyperbola2, Line2, OffsetCurve2, Parabola2,
    TrimmedCurve2,
};
use ocad_topo::{EdgeId, FaceId, ShellId, SolidId, VertexId};

fn scaled_point(center: Point3<f64>, factor: f64, point: Point3<f64>) -> Point3<f64> {
    center + (point - center) * factor
}

/// Errors raised while scaling a body.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum ScaleError {
    /// The scale factor must be finite and strictly positive.
    #[error("the scale factor must be finite and positive")]
    InvalidFactor,
    /// A carrier has no exact closed-form image under this scaling.
    #[error("the body carries a carrier without an exact scaling form")]
    UnsupportedCarrier,
    /// A vertex, edge or face referenced by topology is missing geometry.
    #[error("missing geometry for a topology entity")]
    MissingGeometry,
}

fn scale_vec2(v: Vector2<f64>, du: f64, dv: f64) -> Vector2<f64> {
    Vector2::new(v.x * du, v.y * dv)
}

fn scale_point2(p: Point2<f64>, du: f64, dv: f64) -> Point2<f64> {
    Point2::new(p.x * du, p.y * dv)
}

fn nearly_equal(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1.0e-9 * a.abs().max(b.abs()).max(1.0)
}

fn orthogonal_pair(a: Vector2<f64>, b: Vector2<f64>) -> bool {
    let (na, nb) = (a.norm(), b.norm());
    na.is_finite()
        && nb.is_finite()
        && na > 1.0e-14
        && nb > 1.0e-14
        && a.dot(&b).abs() <= 1.0e-9 * na * nb
}

/// Maps a 2D parameter-space curve by `P'(s) = D * P(s / g)` where `D` is
/// the diagonal surface parameter scaling `(du, dv)` and `g` is the edge
/// parameter scaling. `range` is the curve's old parameter window; it is
/// only needed when a straight carrier must become a degree-one spline to
/// preserve a non-unit parameter speed.
fn scale_curve2(
    curve: &Curve2,
    du: f64,
    dv: f64,
    g: f64,
    range: (f64, f64),
) -> Result<Curve2, ScaleError> {
    if !(du.is_finite() && dv.is_finite() && g.is_finite() && du > 0.0 && dv > 0.0 && g > 0.0) {
        return Err(ScaleError::UnsupportedCarrier);
    }
    match curve {
        Curve2::Line(line) => {
            let dir = scale_vec2(line.derivative(), du, dv) / g;
            let norm = dir.norm();
            if !norm.is_finite() || norm <= 1.0e-14 {
                return Err(ScaleError::UnsupportedCarrier);
            }
            if (norm - 1.0).abs() <= 1.0e-9 {
                return Line2::try_new(scale_point2(line.origin(), du, dv), dir)
                    .map(Curve2::Line)
                    .map_err(|_| ScaleError::UnsupportedCarrier);
            }
            if !(range.0.is_finite() && range.1.is_finite()) {
                return Err(ScaleError::UnsupportedCarrier);
            }
            let s0 = range.0 * g;
            let s1 = range.1 * g;
            let (lo, hi) = if s0 <= s1 { (s0, s1) } else { (s1, s0) };
            if !(hi - lo).is_finite() || hi <= lo {
                return Err(ScaleError::UnsupportedCarrier);
            }
            let at = |s: f64| {
                let p = line.point(s / g);
                Point2::new(p.x * du, p.y * dv)
            };
            let a = at(lo);
            let b = at(hi);
            BSplineCurve::try_new(
                1,
                vec![lo, lo, hi, hi],
                vec![
                    Vector4::new(a.x, a.y, 0.0, 1.0),
                    Vector4::new(b.x, b.y, 0.0, 1.0),
                ],
            )
            .map(Curve2::Spline)
            .map_err(|_| ScaleError::UnsupportedCarrier)
        }
        Curve2::Circle(circle) => {
            if !nearly_equal(g, 1.0) {
                return Err(ScaleError::UnsupportedCarrier);
            }
            let p = scale_vec2(circle.x_dir() * circle.radius(), du, dv);
            let q = scale_vec2(circle.y_dir() * circle.radius(), du, dv);
            if !orthogonal_pair(p, q) {
                return Err(ScaleError::UnsupportedCarrier);
            }
            let (lp, lq) = (p.norm(), q.norm());
            let center = scale_point2(circle.center(), du, dv);
            if nearly_equal(lp, lq) {
                let radius = 0.5 * (lp + lq);
                Circle2::try_new(center, p / lp, Some(q / lq), radius)
                    .map(Curve2::Circle)
                    .map_err(|_| ScaleError::UnsupportedCarrier)
            } else {
                Ellipse2::try_new(center, p / lp, Some(q / lq), lp, lq)
                    .map(Curve2::Ellipse)
                    .map_err(|_| ScaleError::UnsupportedCarrier)
            }
        }
        Curve2::Ellipse(ellipse) => {
            if !nearly_equal(g, 1.0) {
                return Err(ScaleError::UnsupportedCarrier);
            }
            let p = scale_vec2(ellipse.x_dir() * ellipse.major_radius(), du, dv);
            let q = scale_vec2(ellipse.y_dir() * ellipse.minor_radius(), du, dv);
            if !orthogonal_pair(p, q) {
                return Err(ScaleError::UnsupportedCarrier);
            }
            let (lp, lq) = (p.norm(), q.norm());
            Ellipse2::try_new(
                scale_point2(ellipse.center(), du, dv),
                p / lp,
                Some(q / lq),
                lp,
                lq,
            )
            .map(Curve2::Ellipse)
            .map_err(|_| ScaleError::UnsupportedCarrier)
        }
        Curve2::Parabola(parabola) => {
            let qx = scale_vec2(parabola.x_dir(), du, dv);
            let qy = scale_vec2(parabola.y_dir(), du, dv);
            if !nearly_equal(qy.norm(), g) || !orthogonal_pair(qx, qy) {
                return Err(ScaleError::UnsupportedCarrier);
            }
            let lx = qx.norm();
            let focal = parabola.focal() * g * g / lx;
            Parabola2::try_new_with_y(
                scale_point2(parabola.vertex(), du, dv),
                qx / lx,
                qy / qy.norm(),
                focal,
            )
            .map(Curve2::Parabola)
            .map_err(|_| ScaleError::UnsupportedCarrier)
        }
        Curve2::Hyperbola(hyperbola) => {
            if !nearly_equal(g, 1.0) {
                return Err(ScaleError::UnsupportedCarrier);
            }
            let qx = scale_vec2(hyperbola.x_dir(), du, dv);
            let qy = scale_vec2(hyperbola.y_dir(), du, dv);
            if !orthogonal_pair(qx, qy) {
                return Err(ScaleError::UnsupportedCarrier);
            }
            Hyperbola2::try_new(
                scale_point2(hyperbola.center(), du, dv),
                qx / qx.norm(),
                Some(qy / qy.norm()),
                hyperbola.major_radius() * qx.norm(),
                hyperbola.minor_radius() * qy.norm(),
            )
            .map(Curve2::Hyperbola)
            .map_err(|_| ScaleError::UnsupportedCarrier)
        }
        Curve2::Spline(spline) => {
            let controls = spline
                .controls()
                .iter()
                .map(|control| Vector4::new(control.x * du, control.y * dv, control.z, control.w))
                .collect();
            let knots = spline.knots().iter().map(|knot| knot * g).collect();
            BSplineCurve::try_new(spline.degree(), knots, controls)
                .map(Curve2::Spline)
                .map_err(|_| ScaleError::UnsupportedCarrier)
        }
        Curve2::Trimmed(trimmed) => {
            let (lo, hi) = if trimmed.u1 <= trimmed.u2 {
                (trimmed.u1, trimmed.u2)
            } else {
                (trimmed.u2, trimmed.u1)
            };
            let basis = scale_curve2(&trimmed.basis, du, dv, g, (lo, hi))?;
            Ok(Curve2::Trimmed(Box::new(TrimmedCurve2 {
                basis,
                u1: trimmed.u1 * g,
                u2: trimmed.u2 * g,
                sense: trimmed.sense,
            })))
        }
        Curve2::Offset(offset) => {
            let mean = 0.5 * (du + dv);
            if !nearly_equal(du, mean) || !nearly_equal(dv, mean) {
                return Err(ScaleError::UnsupportedCarrier);
            }
            let basis = scale_curve2(&offset.basis, du, dv, g, range)?;
            Ok(Curve2::Offset(Box::new(OffsetCurve2 {
                basis,
                distance: offset.distance * mean,
            })))
        }
    }
}

/// A new body mapped by the positive uniform scaling `p' = center + factor *
/// (p - center)`: same topology, scaled carrier dimensions, mapped parameter
/// ranges and face windows, transformed pcurves, and tolerances scaled by
/// `factor`. The whole-shape orientation flag is preserved (a positive
/// scaling is proper).
pub fn scaled_body(body: &Body, center: Point3<f64>, factor: f64) -> Result<Body, ScaleError> {
    if !(factor.is_finite() && factor > 0.0) {
        return Err(ScaleError::InvalidFactor);
    }
    let mut out = Body::new();
    let topo = body.topo();
    for i in 0..topo.len_vertices() {
        let vertex = VertexId(i as u32);
        let point = body
            .point(vertex)
            .map_err(|_| ScaleError::MissingGeometry)?;
        let tolerance = body
            .vertex_tolerance(vertex)
            .unwrap_or(DEFAULT_VERTEX_TOLERANCE);
        out.add_vertex_with_tolerance(scaled_point(center, factor, point), tolerance * factor);
    }
    for i in 0..topo.len_edges() {
        let edge = EdgeId(i as u32);
        let (Some(start), Some(end)) = (topo.edge_start(edge), topo.edge_end(edge)) else {
            return Err(ScaleError::MissingGeometry);
        };
        let geometry = body.edge(edge).map_err(|_| ScaleError::MissingGeometry)?;
        if geometry.degenerated {
            out.add_degenerated_edge(start, geometry.tolerance * factor)
                .ok_or(ScaleError::MissingGeometry)?;
            continue;
        }
        let scaling = geometry.curve.parameter_scaling(factor);
        let curve = geometry
            .curve
            .scaled(center, factor)
            .ok_or(ScaleError::UnsupportedCarrier)?;
        let range = (geometry.range.0 * scaling, geometry.range.1 * scaling);
        out.add_edge(start, end, curve, range, geometry.tolerance * factor)
            .ok_or(ScaleError::MissingGeometry)?;
    }
    for i in 0..topo.len_faces() {
        let face = FaceId(i as u32);
        let loops = topo.face_loops(face).unwrap_or(&[]).to_vec();
        let geometry = body.face(face).map_err(|_| ScaleError::MissingGeometry)?;
        let (du, dv) = geometry.surface.parameter_scaling(factor);
        let surface = geometry
            .surface
            .scaled(center, factor)
            .ok_or(ScaleError::UnsupportedCarrier)?;
        let face_id = out.add_face(loops, surface, geometry.sense, geometry.tolerance * factor);
        let window = geometry
            .window
            .map(|(u1, u2, v1, v2)| (u1 * du, u2 * du, v1 * dv, v2 * dv));
        out.set_face_window(face_id, window)
            .map_err(|_| ScaleError::MissingGeometry)?;
        out.set_face_outer(face_id, geometry.outer.clone())
            .map_err(|_| ScaleError::MissingGeometry)?;
        for internal in topo.face_internal_loops(face).unwrap_or(&[]) {
            out.add_internal_loop(face_id, internal.clone())
                .map_err(|_| ScaleError::MissingGeometry)?;
        }
        for pcurve in &geometry.pcurves {
            let edge_geometry = body
                .edge(pcurve.edge)
                .map_err(|_| ScaleError::MissingGeometry)?;
            let g = if edge_geometry.degenerated {
                1.0
            } else {
                edge_geometry.curve.parameter_scaling(factor)
            };
            let curve = scale_curve2(&pcurve.curve, du, dv, g, pcurve.range)?;
            out.add_face_pcurve(
                face_id,
                Pcurve {
                    edge: pcurve.edge,
                    curve,
                    range: (pcurve.range.0 * g, pcurve.range.1 * g),
                    sense: pcurve.sense,
                },
            )
            .map_err(|_| ScaleError::MissingGeometry)?;
        }
    }
    for i in 0..topo.len_shells() {
        let shell = ShellId(i as u32);
        let faces = topo.shell_faces(shell).unwrap_or(&[]).to_vec();
        let tolerance = body.shell_tolerance(shell).unwrap_or(0.0);
        out.add_shell(faces, tolerance * factor);
    }
    for i in 0..topo.len_solids() {
        let solid = SolidId(i as u32);
        if let Some(shell) = topo.solid_shell(solid) {
            let voids = topo.solid_voids(solid).unwrap_or(&[]).to_vec();
            out.add_solid_with_voids(shell, voids)
                .ok_or(ScaleError::MissingGeometry)?;
        }
    }
    out.orientation = body.orientation;
    Ok(out)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::{Point3, Vector3};
    use ocad_brep::{
        Curve3, ExtrusionSurface, OffsetCurve3, OffsetSurface, RevolutionSurface, Surface,
        TrimmedCurve3,
    };
    use ocad_geom::{
        BSplineSurface, Circle2, Circle3, Cone, Cylinder, Ellipse2, Ellipse3, Hyperbola2,
        Hyperbola3, Line2, Line3, Parabola2, Parabola3, Plane, Sphere, Torus,
    };

    fn sp(center: Point3<f64>, factor: f64, p: Point3<f64>) -> Point3<f64> {
        center + (p - center) * factor
    }

    #[test]
    fn surfaces_and_curves_scale_pointwise_with_mapped_parameters() {
        let center = Point3::new(0.7, -1.3, 2.1);
        let factor = 2.5;
        let x = Vector3::new(1.0, 0.0, 0.0);
        let y = Vector3::new(0.0, 1.0, 0.0);
        let z = Vector3::new(0.0, 0.0, 1.0);

        let line_basis =
            ocad_brep::Curve3::Line(Line3::try_new(Point3::new(1.0, 2.0, 0.0), x).unwrap());
        let circle_basis =
            Curve3::Circle(Circle3::try_new(Point3::new(0.5, 0.5, 1.0), x, y, 1.5).unwrap());

        let surfaces: Vec<(Surface, f64, f64)> = vec![
            (
                Surface::Plane(Plane::try_new(Point3::new(1.0, 2.0, 3.0), x, y).unwrap()),
                0.7,
                -1.2,
            ),
            (
                Surface::Cylinder(
                    Cylinder::try_new(Point3::new(0.0, 1.0, 2.0), z, x, y, 2.5).unwrap(),
                ),
                0.4,
                1.7,
            ),
            (
                Surface::Cone(
                    Cone::try_new(Point3::new(0.5, -1.0, 0.0), z, x, y, 0.35)
                        .unwrap()
                        .with_v_zero(2.0),
                ),
                0.6,
                1.3,
            ),
            (
                Surface::Sphere(Sphere::try_new(Point3::new(1.0, 0.0, 2.0), x, y, z, 3.0).unwrap()),
                1.0,
                -0.4,
            ),
            (
                Surface::Torus(
                    Torus::try_new(Point3::new(-1.0, 2.0, 0.5), x, y, z, 4.0, 1.2).unwrap(),
                ),
                0.7,
                1.1,
            ),
            (
                Surface::Extrusion(ExtrusionSurface::try_new(line_basis, z).unwrap()),
                1.5,
                0.8,
            ),
            (
                Surface::Extrusion(ExtrusionSurface::try_new(circle_basis.clone(), z).unwrap()),
                0.8,
                1.2,
            ),
            (
                Surface::Revolution(
                    RevolutionSurface::try_new(
                        Curve3::Line(Line3::try_new(Point3::new(2.0, 0.0, 1.0), z).unwrap()),
                        Point3::origin(),
                        z,
                    )
                    .unwrap(),
                ),
                0.9,
                1.4,
            ),
            (
                Surface::Spline(
                    BSplineSurface::try_new(
                        1,
                        1,
                        vec![0.0, 0.0, 1.0, 1.0],
                        vec![0.0, 0.0, 1.0, 1.0],
                        vec![
                            Vector4::new(0.0, 0.0, 0.0, 1.0),
                            Vector4::new(1.0, 0.0, 0.0, 1.0),
                            Vector4::new(0.0, 1.0, 0.0, 1.0),
                            Vector4::new(1.0, 1.0, 0.0, 1.0),
                        ],
                    )
                    .unwrap(),
                ),
                0.3,
                0.6,
            ),
            (
                Surface::Offset(Box::new(OffsetSurface {
                    basis: Surface::Cylinder(
                        Cylinder::try_new(Point3::new(0.0, 1.0, 2.0), z, x, y, 2.5).unwrap(),
                    ),
                    distance: 0.5,
                })),
                0.4,
                1.7,
            ),
        ];

        for (surface, u, v) in surfaces {
            let (du, dv) = surface.parameter_scaling(factor);
            let scaled = surface.scaled(center, factor).expect("scaled surface");
            let got = scaled.point(du * u, dv * v).unwrap();
            let want = sp(center, factor, surface.point(u, v).unwrap());
            assert!(
                (got - want).norm() < 1e-8,
                "surface {surface:?}: {got:?} vs {want:?}"
            );
        }

        let curves: Vec<(Curve3, f64)> = vec![
            (
                Curve3::Line(Line3::try_new(Point3::new(1.0, 2.0, 3.0), y).unwrap()),
                1.7,
            ),
            (
                Curve3::Circle(Circle3::try_new(Point3::new(1.0, -2.0, 0.5), x, y, 2.0).unwrap()),
                0.8,
            ),
            (
                Curve3::Ellipse(
                    Ellipse3::try_new(Point3::new(2.0, 1.0, 0.0), x, y, 3.0, 1.5).unwrap(),
                ),
                1.1,
            ),
            (
                Curve3::Parabola(
                    Parabola3::try_new_with_x(Point3::new(0.0, 1.0, 0.0), z, x, 1.5).unwrap(),
                ),
                0.7,
            ),
            (
                Curve3::Hyperbola(
                    Hyperbola3::try_new(Point3::new(1.0, 0.0, 0.0), x, y, 2.0, 1.0).unwrap(),
                ),
                0.6,
            ),
            (
                Curve3::Spline(
                    BSplineCurve::try_new(
                        1,
                        vec![0.0, 0.0, 1.0, 1.0],
                        vec![
                            Vector4::new(0.0, 0.0, 0.0, 1.0),
                            Vector4::new(2.0, 1.0, 0.0, 1.0),
                        ],
                    )
                    .unwrap(),
                ),
                0.5,
            ),
            (
                Curve3::Trimmed(Box::new(TrimmedCurve3 {
                    basis: Curve3::Line(Line3::try_new(Point3::new(1.0, 0.0, 0.0), x).unwrap()),
                    u1: 0.5,
                    u2: 2.5,
                    sense: true,
                })),
                1.2,
            ),
            (
                Curve3::Offset(Box::new(OffsetCurve3 {
                    basis: Curve3::Circle(
                        Circle3::try_new(Point3::new(0.0, 0.0, 1.0), x, y, 1.5).unwrap(),
                    ),
                    distance: 1.5,
                    ref_dir: z,
                })),
                0.5,
            ),
        ];

        for (curve, t) in curves {
            let g = curve.parameter_scaling(factor);
            let scaled = curve.scaled(center, factor).expect("scaled curve");
            let got = scaled.point(g * t).unwrap();
            let want = sp(center, factor, curve.point(t).unwrap());
            assert!(
                (got - want).norm() < 1e-8,
                "curve {curve:?}: {got:?} vs {want:?}"
            );
        }
    }

    #[test]
    fn box_and_sphere_scale_with_tolerances_ranges_and_orientation() {
        let center = Point3::new(1.0, 2.0, 3.0);
        let factor = 2.5;
        let box_body = crate::prim::box_solid([0.0, 0.0, 0.0], 4.0, 2.0, 6.0).unwrap();
        let scaled = scaled_body(&box_body, center, factor).unwrap();
        assert_eq!(scaled.topo().len_vertices(), box_body.topo().len_vertices());
        assert_eq!(scaled.topo().len_edges(), box_body.topo().len_edges());
        assert_eq!(scaled.topo().len_faces(), box_body.topo().len_faces());
        assert_eq!(scaled.topo().len_shells(), box_body.topo().len_shells());
        assert_eq!(scaled.topo().len_solids(), box_body.topo().len_solids());
        assert_eq!(scaled.orientation, box_body.orientation);
        for i in 0..box_body.topo().len_vertices() as u32 {
            let v = VertexId(i);
            let got = scaled.point(v).unwrap();
            let want = sp(center, factor, box_body.point(v).unwrap());
            assert!(
                (got - want).norm() < 1e-9,
                "vertex {i}: {got:?} vs {want:?}"
            );
            assert!(
                (scaled.vertex_tolerance(v).unwrap()
                    - box_body.vertex_tolerance(v).unwrap() * factor)
                    .abs()
                    < 1e-12
            );
        }
        for i in 0..box_body.topo().len_edges() as u32 {
            let e = EdgeId(i);
            let old = box_body.edge(e).unwrap();
            let new = scaled.edge(e).unwrap();
            let g = old.curve.parameter_scaling(factor);
            assert!((new.range.0 - old.range.0 * g).abs() < 1e-12);
            assert!((new.range.1 - old.range.1 * g).abs() < 1e-12);
            assert!((new.tolerance - old.tolerance * factor).abs() < 1e-12);
            let mid = 0.5 * (old.range.0 + old.range.1);
            let got = new.curve.point(mid * g).unwrap();
            let want = sp(center, factor, old.curve.point(mid).unwrap());
            assert!((got - want).norm() < 1e-8);
        }
        for i in 0..box_body.topo().len_faces() as u32 {
            let f = FaceId(i);
            let old = box_body.face(f).unwrap();
            let new = scaled.face(f).unwrap();
            assert!((new.tolerance - old.tolerance * factor).abs() < 1e-12);
        }
        for i in 0..box_body.topo().len_shells() as u32 {
            let s = ShellId(i);
            let old = box_body.shell_tolerance(s).unwrap();
            let new = scaled.shell_tolerance(s).unwrap();
            assert!((new - old * factor).abs() < 1e-12);
        }

        let sphere = crate::prim::sphere_solid(1.5).unwrap();
        let scaled_sphere = scaled_body(&sphere, center, 3.0).unwrap();
        let old_flags: Vec<bool> = (0..sphere.topo().len_edges() as u32)
            .map(|i| sphere.edge(EdgeId(i)).unwrap().degenerated)
            .collect();
        let new_flags: Vec<bool> = (0..scaled_sphere.topo().len_edges() as u32)
            .map(|i| scaled_sphere.edge(EdgeId(i)).unwrap().degenerated)
            .collect();
        assert_eq!(new_flags, old_flags);
        for i in 0..sphere.topo().len_vertices() as u32 {
            let v = VertexId(i);
            let got = scaled_sphere.point(v).unwrap();
            let want = sp(center, 3.0, sphere.point(v).unwrap());
            assert!((got - want).norm() < 1e-9);
        }
        for i in 0..sphere.topo().len_faces() as u32 {
            let face = FaceId(i);
            let old = sphere.face(face).unwrap();
            let new = scaled_sphere.face(face).unwrap();
            let (Surface::Sphere(old_s), Surface::Sphere(new_s)) = (&old.surface, &new.surface)
            else {
                panic!("sphere faces keep their carrier");
            };
            assert!((new_s.radius() - old_s.radius() * 3.0).abs() < 1e-12);
            assert!((new_s.center() - sp(center, 3.0, old_s.center())).norm() < 1e-12);
        }
    }

    #[test]
    fn face_windows_and_pcurves_follow_coordinate_and_parameter_scaling() {
        let x = Vector3::new(1.0, 0.0, 0.0);
        let y = Vector3::new(0.0, 1.0, 0.0);
        let mut body = Body::new();
        let v0 = body.add_vertex(Point3::origin());
        let v1 = body.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let edge = body
            .add_edge(
                v0,
                v1,
                Curve3::Line(Line3::try_new(Point3::origin(), x).unwrap()),
                (0.0, 1.0),
                2.0e-7,
            )
            .unwrap();
        let face = body.add_face(
            vec![],
            Surface::Plane(Plane::try_new(Point3::origin(), x, y).unwrap()),
            true,
            3.0e-7,
        );
        body.set_face_window(face, Some((0.0, 2.0, 0.0, 3.0)))
            .unwrap();
        body.add_face_pcurve(
            face,
            Pcurve {
                edge,
                curve: Curve2::Line(
                    Line2::try_new(Point2::new(1.0, 2.0), Vector2::new(1.0, 0.0)).unwrap(),
                ),
                range: (0.0, 1.0),
                sense: None,
            },
        )
        .unwrap();

        let center = Point3::new(1.0, 0.0, 0.0);
        let scaled = scaled_body(&body, center, 2.0).unwrap();
        let face_geometry = scaled.face(face).unwrap();
        assert_eq!(face_geometry.window, Some((0.0, 4.0, 0.0, 6.0)));
        assert!((face_geometry.tolerance - 6.0e-7).abs() < 1e-14);
        let pcurve = scaled.face_pcurve(face, edge).unwrap();
        assert_eq!(pcurve.range, (0.0, 2.0));
        for t in [0.0, 0.25, 0.75, 1.0] {
            let got = pcurve.curve.point(2.0 * t);
            let old = body.face_pcurve(face, edge).unwrap().curve.point(t);
            assert!((got.x - 2.0 * old.x).abs() < 1e-12);
            assert!((got.y - 2.0 * old.y).abs() < 1e-12);
        }
    }

    #[test]
    fn pcurve_carriers_scale_exactly_or_refuse_unsupported_forms() {
        let x = Vector2::new(1.0, 0.0);
        let y = Vector2::new(0.0, 1.0);
        let line = Curve2::Line(Line2::try_new(Point2::new(1.0, 2.0), x).unwrap());
        let scaled = scale_curve2(&line, 2.0, 2.0, 2.0, (0.0, 1.0)).unwrap();
        for t in [0.0, 0.3, 1.0] {
            let got = scaled.point(2.0 * t);
            let want = line.point(t) * 2.0;
            assert!((got - want).norm() < 1e-12);
        }

        let planar_line = scale_curve2(&line, 2.0, 2.0, 1.0, (0.0, 1.0)).unwrap();
        for s in [0.0, 0.4, 1.0] {
            let got = planar_line.point(s);
            let want = line.point(s) * 2.0;
            assert!((got - want).norm() < 1e-12);
        }

        let circle =
            Curve2::Circle(Circle2::try_new(Point2::new(1.0, 0.0), x, Some(y), 2.0).unwrap());
        let isotropic = scale_curve2(&circle, 2.0, 2.0, 1.0, (0.0, 6.0)).unwrap();
        let anisotropic = scale_curve2(&circle, 1.0, 2.0, 1.0, (0.0, 6.0)).unwrap();
        for t in [0.1, 0.9, 2.2] {
            let want = Point2::new(circle.point(t).x * 2.0, circle.point(t).y * 2.0);
            assert!((isotropic.point(t) - want).norm() < 1e-12);
            let want_aniso = Point2::new(circle.point(t).x, circle.point(t).y * 2.0);
            assert!((anisotropic.point(t) - want_aniso).norm() < 1e-12);
        }

        let ellipse = Curve2::Ellipse(
            Ellipse2::try_new(Point2::new(0.0, 1.0), x, Some(y), 3.0, 1.5).unwrap(),
        );
        let scaled_ellipse = scale_curve2(&ellipse, 2.0, 2.0, 1.0, (0.0, 6.0)).unwrap();
        for t in [0.2, 1.3] {
            let got = scaled_ellipse.point(t);
            let want = Point2::new(ellipse.point(t).x * 2.0, ellipse.point(t).y * 2.0);
            assert!((got - want).norm() < 1e-12);
        }

        let parabola = Curve2::Parabola(Parabola2::try_new(Point2::new(1.0, 0.0), x, 1.5).unwrap());
        let scaled_parabola = scale_curve2(&parabola, 2.0, 2.0, 2.0, (-1.0, 1.0)).unwrap();
        for t in [-0.4, 0.7] {
            let got = scaled_parabola.point(2.0 * t);
            let want = Point2::new(parabola.point(t).x * 2.0, parabola.point(t).y * 2.0);
            assert!((got - want).norm() < 1e-12);
        }

        let hyperbola = Curve2::Hyperbola(
            Hyperbola2::try_new(Point2::new(0.0, 1.0), x, Some(y), 2.0, 1.0).unwrap(),
        );
        let scaled_hyperbola = scale_curve2(&hyperbola, 2.0, 2.0, 1.0, (0.0, 2.0)).unwrap();
        for t in [0.2, 1.1] {
            let got = scaled_hyperbola.point(t);
            let want = Point2::new(hyperbola.point(t).x * 2.0, hyperbola.point(t).y * 2.0);
            assert!((got - want).norm() < 1e-12);
        }

        let spline = Curve2::Spline(
            BSplineCurve::try_new(
                1,
                vec![0.0, 0.0, 1.0, 1.0],
                vec![
                    Vector4::new(0.0, 1.0, 0.0, 1.0),
                    Vector4::new(2.0, 3.0, 0.0, 1.0),
                ],
            )
            .unwrap(),
        );
        let scaled_spline = scale_curve2(&spline, 2.0, 3.0, 2.0, (0.0, 1.0)).unwrap();
        for t in [0.1, 0.8] {
            let got = scaled_spline.point(2.0 * t);
            let want = Point2::new(spline.point(t).x * 2.0, spline.point(t).y * 3.0);
            assert!((got - want).norm() < 1e-12);
        }

        let trimmed = Curve2::Trimmed(Box::new(TrimmedCurve2 {
            basis: line.clone(),
            u1: 0.2,
            u2: 0.8,
            sense: true,
        }));
        let scaled_trimmed = scale_curve2(&trimmed, 2.0, 2.0, 2.0, (0.2, 0.8)).unwrap();
        for t in [0.2, 0.5, 0.8] {
            let got = scaled_trimmed.point(2.0 * t);
            let want = Point2::new(trimmed.point(t).x * 2.0, trimmed.point(t).y * 2.0);
            assert!((got - want).norm() < 1e-12);
        }

        let offset = Curve2::Offset(Box::new(OffsetCurve2 {
            basis: circle.clone(),
            distance: 1.0,
        }));
        let scaled_offset = scale_curve2(&offset, 2.0, 2.0, 1.0, (0.0, 6.0)).unwrap();
        for t in [0.2, 1.7] {
            let got = scaled_offset.point(t);
            let want = Point2::new(offset.point(t).x * 2.0, offset.point(t).y * 2.0);
            assert!((got - want).norm() < 1e-12);
        }

        let impossible = scale_curve2(&offset, 2.0, 3.0, 1.0, (0.0, 6.0));
        assert_eq!(impossible, Err(ScaleError::UnsupportedCarrier));
        assert!(matches!(
            scaled_body(&Body::new(), center(), 0.0),
            Err(ScaleError::InvalidFactor)
        ));
    }

    fn center() -> Point3<f64> {
        Point3::origin()
    }
}
