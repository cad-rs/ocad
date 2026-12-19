//! Closed-form conversion of analytic surfaces to clamped rational
//! B-spline surfaces (the spline-conversion slice; per-type semantics
//! follow the reference converter, provenance in tech-selection §28).
//!
//! Every conversion keeps the input parameterization: knot values carry
//! the original angle (or height / rectangle) parameters, so the
//! converted surface's domain equals the analytic face's UV rect. The
//! revolution directions (full turn) land as the clamped three-span
//! form — evaluation-identical to the reference's periodic storage
//! (recorded divergence, §28). Heights and rectangle directions are
//! linear and therefore preserved exactly.

use nalgebra::{Point3, Vector3, Vector4};
use ocad_math::deterministic::{cos, sin, tan};

use crate::{BSplineSurface, Cone, Cylinder, GeomError, Plane, Sphere, Torus};

const FULL_TURN: f64 = 2.0 * std::f64::consts::PI;

/// Expanded clamped knots of a full-turn revolution direction: three
/// spans, knots at 0, 2π/3, 4π/3, 2π, end multiplicity degree + 1.
fn turn_knots() -> Vec<f64> {
    let step = FULL_TURN / 3.0;
    let mut knots = Vec::with_capacity(10);
    for k in 0..=3 {
        let mult = if k == 0 || k == 3 { 3 } else { 2 };
        for _ in 0..mult {
            knots.push(k as f64 * step);
        }
    }
    knots
}

/// The full-turn pole scaffold of one revolution direction: pole angles
/// march in steps of α = 2π/6, odd poles sit a factor 1/cos α out with
/// weight cos α (the same structure the curve conversion uses).
const TURN_POLE_COUNT: usize = 7;

fn turn_scale(i: usize) -> f64 {
    if i.is_multiple_of(2) {
        1.0
    } else {
        1.0 / cos(FULL_TURN / 6.0)
    }
}

fn turn_weight(i: usize) -> f64 {
    if i.is_multiple_of(2) {
        1.0
    } else {
        cos(FULL_TURN / 6.0)
    }
}

fn turn_angle(i: usize) -> f64 {
    i as f64 * FULL_TURN / 6.0
}

/// The planar rectangle `[u1,u2] × [v1,v2]`: degree (1,1), four poles at
/// the corners, both domains preserved exactly (linear in both).
pub fn plane_to_bspline(
    plane: &Plane,
    u1: f64,
    u2: f64,
    v1: f64,
    v2: f64,
) -> Result<BSplineSurface, GeomError> {
    if !u1.is_finite()
        || !u2.is_finite()
        || !v1.is_finite()
        || !v2.is_finite()
        || u2 <= u1
        || v2 <= v1
    {
        return Err(GeomError::DegenerateDomain);
    }
    let origin = plane.origin();
    let x = plane.u_dir();
    let y = plane.v_dir();
    let mut controls = Vec::with_capacity(4);
    for v in [v1, v2] {
        for u in [u1, u2] {
            let p = origin + x * u + y * v;
            controls.push(Vector4::new(p.x, p.y, p.z, 1.0));
        }
    }
    BSplineSurface::try_new(1, 1, vec![u1, u1, u2, u2], vec![v1, v1, v2, v2], controls)
}

/// The cylinder wall over heights `[v1,v2]` with the full-turn
/// revolution direction: degree (2,1), rational in u, linear in v.
pub fn cylinder_to_bspline(
    cylinder: &Cylinder,
    v1: f64,
    v2: f64,
) -> Result<BSplineSurface, GeomError> {
    if !v1.is_finite() || !v2.is_finite() || v2 <= v1 {
        return Err(GeomError::DegenerateDomain);
    }
    let origin = cylinder.origin();
    let axis = cylinder.axis();
    let radius = cylinder.radius();
    let x = cylinder.x_dir();
    let y = cylinder.y_dir();
    let mut controls = Vec::with_capacity(TURN_POLE_COUNT * 2);
    for v in [v1, v2] {
        for i in 0..TURN_POLE_COUNT {
            let theta = turn_angle(i);
            let p =
                origin + axis * v + (x * cos(theta) + y * sin(theta)) * (radius * turn_scale(i));
            controls.push(Vector4::new(p.x, p.y, p.z, turn_weight(i)));
        }
    }
    BSplineSurface::try_new(2, 1, turn_knots(), vec![v1, v1, v2, v2], controls)
}

/// The cone wall over axial heights `[v1,v2]` measured from the apex:
/// the radius at height v is v·tan(semi-angle), linear in v, rational in
/// the full-turn revolution direction.
pub fn cone_to_bspline(cone: &Cone, v1: f64, v2: f64) -> Result<BSplineSurface, GeomError> {
    if !v1.is_finite() || !v2.is_finite() || v2 <= v1 || v1 < 0.0 {
        return Err(GeomError::DegenerateDomain);
    }
    let apex = cone.apex();
    let axis = cone.axis();
    let slope = tan(cone.semi_angle());
    let x = cone.x_dir();
    let y = cone.y_dir();
    let mut controls = Vec::with_capacity(TURN_POLE_COUNT * 2);
    for v in [v1, v2] {
        for i in 0..TURN_POLE_COUNT {
            let theta = turn_angle(i);
            let p =
                apex + axis * v + (x * cos(theta) + y * sin(theta)) * (v * slope * turn_scale(i));
            controls.push(Vector4::new(p.x, p.y, p.z, turn_weight(i)));
        }
    }
    BSplineSurface::try_new(2, 1, turn_knots(), vec![v1, v1, v2, v2], controls)
}

/// The whole sphere: degree (2,2); the equator direction is the clamped
/// full-turn form, the meridian direction runs pole to pole with five
/// pole rows (knots −π/2, 0, π/2, end multiplicity three).
pub fn sphere_to_bspline(sphere: &Sphere) -> Result<BSplineSurface, GeomError> {
    let radius = sphere.radius();
    ellipsoid_surface(
        sphere.center(),
        sphere.x_dir(),
        sphere.y_dir(),
        sphere.z_dir(),
        [radius, radius, radius],
    )
}

/// The whole ellipsoid aligned with the supplied orthonormal frame and
/// semi-axes: the affine image of the rational sphere scaffold, preserving
/// the sphere's degree, knots and weights.
pub fn ellipsoid_to_bspline(
    center: nalgebra::Point3<f64>,
    x_dir: nalgebra::Vector3<f64>,
    y_dir: nalgebra::Vector3<f64>,
    z_dir: nalgebra::Vector3<f64>,
    semi_axes: [f64; 3],
) -> Result<BSplineSurface, GeomError> {
    if semi_axes
        .iter()
        .any(|axis| !axis.is_finite() || *axis <= 0.0)
    {
        return Err(GeomError::InvalidRadius);
    }
    // Reuse the sphere frame validation for finite orthonormal directions.
    let _ = Sphere::try_new(center, x_dir, y_dir, z_dir, 1.0)?;
    ellipsoid_surface(center, x_dir, y_dir, z_dir, semi_axes)
}

fn ellipsoid_surface(
    center: nalgebra::Point3<f64>,
    x: nalgebra::Vector3<f64>,
    y: nalgebra::Vector3<f64>,
    z: nalgebra::Vector3<f64>,
    semi_axes: [f64; 3],
) -> Result<BSplineSurface, GeomError> {
    // Meridian scaffold: the arc formula over [-π/2, π/2].
    let alpha_v = std::f64::consts::FRAC_PI_4;
    let rows = 5;
    let mut controls = Vec::with_capacity(TURN_POLE_COUNT * rows);
    for j in 0..rows {
        let v = -std::f64::consts::FRAC_PI_2 + j as f64 * alpha_v;
        let even_row = j.is_multiple_of(2);
        let scale_v = if even_row { 1.0 } else { 1.0 / cos(alpha_v) };
        let weight_v = if even_row { 1.0 } else { cos(alpha_v) };
        // Row radius above the equator plane and height along z, both
        // following the meridian arc (odd rows sit at the tangent
        // intersection).
        let radial = cos(v) * scale_v;
        let height = sin(v) * scale_v;
        for i in 0..TURN_POLE_COUNT {
            let theta = turn_angle(i);
            let lateral = radial * turn_scale(i);
            let p = center
                + x * (semi_axes[0] * lateral * cos(theta))
                + y * (semi_axes[1] * lateral * sin(theta))
                + z * (semi_axes[2] * height);
            controls.push(Vector4::new(p.x, p.y, p.z, turn_weight(i) * weight_v));
        }
    }
    let mut knots_v = Vec::with_capacity(8);
    for k in 0..=2 {
        let value = -std::f64::consts::FRAC_PI_2 + k as f64 * (2.0 * alpha_v);
        let mult = if k == 0 || k == 2 { 3 } else { 2 };
        for _ in 0..mult {
            knots_v.push(value);
        }
    }
    BSplineSurface::try_new(2, 2, turn_knots(), knots_v, controls)
}

/// The whole torus: degree (2,2), clamped full-turn form in both the
/// ring direction and the tube direction.
pub fn torus_to_bspline(torus: &Torus) -> Result<BSplineSurface, GeomError> {
    let center = torus.center();
    let major = torus.major_radius();
    let minor = torus.minor_radius();
    let x = torus.x_dir();
    let y = torus.y_dir();
    let z = torus.z_dir();
    let alpha = FULL_TURN / 6.0;
    let mut controls = Vec::with_capacity(TURN_POLE_COUNT * TURN_POLE_COUNT);
    for j in 0..TURN_POLE_COUNT {
        let v = j as f64 * alpha;
        let even_v = j.is_multiple_of(2);
        let scale_v = if even_v { 1.0 } else { 1.0 / cos(alpha) };
        let weight_v = if even_v { 1.0 } else { cos(alpha) };
        let radial = major + minor * cos(v) * scale_v;
        let height = minor * sin(v) * scale_v;
        for i in 0..TURN_POLE_COUNT {
            let theta = turn_angle(i);
            let p =
                center + (x * cos(theta) + y * sin(theta)) * (radial * turn_scale(i)) + z * height;
            controls.push(Vector4::new(p.x, p.y, p.z, turn_weight(i) * weight_v));
        }
    }
    BSplineSurface::try_new(2, 2, turn_knots(), turn_knots(), controls)
}

/// The lateral surface of an eccentric cone: elliptic base of semi-axes
/// `semi_axis_1`/`semi_axis_2` in the frame's xy plane, top section similar
/// with radii multiplied by `ratio` and centered at
/// `(x_offset, y_offset, height)`. Degree (2,1): the ellipse direction is the
/// clamped full-turn rational scaffold and the height direction is linear.
#[allow(clippy::too_many_arguments)]
pub fn eccentric_cone_to_bspline(
    center: Point3<f64>,
    x_dir: Vector3<f64>,
    y_dir: Vector3<f64>,
    z_dir: Vector3<f64>,
    semi_axis_1: f64,
    semi_axis_2: f64,
    height: f64,
    x_offset: f64,
    y_offset: f64,
    ratio: f64,
) -> Result<BSplineSurface, GeomError> {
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
        return Err(GeomError::InvalidRadius);
    }
    // Reuse the sphere frame validation for finite orthonormal directions.
    let _ = Sphere::try_new(center, x_dir, y_dir, z_dir, 1.0)?;
    let top_center = center + x_dir * x_offset + y_dir * y_offset + z_dir * height;
    let mut controls = Vec::with_capacity(TURN_POLE_COUNT * 2);
    for (section_center, scale) in [(center, 1.0), (top_center, ratio)] {
        for i in 0..TURN_POLE_COUNT {
            let theta = turn_angle(i);
            let lateral = turn_scale(i);
            let p = section_center
                + x_dir * (semi_axis_1 * scale * lateral * cos(theta))
                + y_dir * (semi_axis_2 * scale * lateral * sin(theta));
            controls.push(Vector4::new(p.x, p.y, p.z, turn_weight(i)));
        }
    }
    BSplineSurface::try_new(2, 1, turn_knots(), vec![0.0, 0.0, height, height], controls)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::Circle3;
    use nalgebra::{Point3, Vector3};

    fn cylinder() -> Cylinder {
        Cylinder::try_new(
            Point3::new(1.0, 2.0, 3.0),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
        )
        .unwrap()
    }

    fn cone() -> Cone {
        Cone::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            std::f64::consts::FRAC_PI_6,
        )
        .unwrap()
    }

    fn sphere() -> Sphere {
        Sphere::try_new(
            Point3::new(1.0, -1.0, 2.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            3.0,
        )
        .unwrap()
    }

    fn torus() -> Torus {
        Torus::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            5.0,
            1.5,
        )
        .unwrap()
    }

    #[test]
    fn plane_preserves_the_rectangle_pointwise() {
        let plane = Plane::try_new(
            Point3::new(1.0, 2.0, 0.5),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        let s = plane_to_bspline(&plane, -1.0, 3.0, 0.0, 2.0).unwrap();
        assert_eq!(s.degree_u(), 1);
        assert_eq!(s.degree_v(), 1);
        assert_eq!(s.controls().len(), 4);
        for k in 0..=6 {
            for m in 0..=6 {
                let (u, v) = (-1.0 + 4.0 * k as f64 / 6.0, 2.0 * m as f64 / 6.0);
                let p = s.point(u, v).unwrap();
                let want = plane.point(u, v);
                assert!((p - want).norm() < 1.0e-15, "({u},{v}) {p} vs {want}");
            }
        }
    }

    #[test]
    fn cylinder_keeps_height_exact_and_stays_on_the_wall() {
        let cyl = cylinder();
        let s = cylinder_to_bspline(&cyl, 0.0, 2.0).unwrap();
        assert_eq!(s.degree_u(), 2);
        assert_eq!(s.degree_v(), 1);
        assert_eq!(s.n_u(), 7);
        assert_eq!(s.n_v(), 2);
        let axis = cyl.axis();
        for k in 0..=16 {
            for m in 0..=8 {
                let (u, v) = (FULL_TURN * k as f64 / 16.0, 2.0 * m as f64 / 8.0);
                let p = s.point(u, v).unwrap();
                // The height is a linear direction: exact everywhere.
                assert!(
                    ((p - cyl.origin()).dot(&axis) - v).abs() < 1.0e-13,
                    "u={u} v={v}: height drifted"
                );
                // The wall invariant: distance to the axis equals R.
                let radial = (p - cyl.origin()) - axis * (p - cyl.origin()).dot(&axis);
                assert!((radial.norm() - 2.0).abs() < 1.0e-13);
            }
        }
    }

    #[test]
    fn cone_radius_grows_linearly_with_height() {
        let c = cone();
        let s = cone_to_bspline(&c, 1.0, 3.0).unwrap();
        let axis = c.axis();
        for k in 0..=12 {
            for m in 0..=6 {
                let (u, v) = (FULL_TURN * k as f64 / 12.0, 1.0 + 2.0 * m as f64 / 6.0);
                let p = s.point(u, v).unwrap();
                let h = (p - c.apex()).dot(&axis);
                assert!((h - v).abs() < 1.0e-13, "u={u} v={v}: height {h}");
                let radial = (p - c.apex()) - axis * h;
                let want = v * tan(c.semi_angle());
                assert!((radial.norm() - want).abs() < 1.0e-13);
            }
        }
    }

    #[test]
    fn sphere_stays_on_the_sphere() {
        let sp = sphere();
        let s = sphere_to_bspline(&sp).unwrap();
        assert_eq!(s.degree_u(), 2);
        assert_eq!(s.degree_v(), 2);
        assert_eq!(s.n_u(), 7);
        assert_eq!(s.n_v(), 5);
        assert_eq!(s.controls().len(), 35);
        for k in 0..=16 {
            for m in 0..=12 {
                let u = FULL_TURN * k as f64 / 16.0;
                let v = -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * m as f64 / 12.0;
                let p = s.point(u, v).unwrap();
                assert!(
                    ((p - sp.center()).norm() - 3.0).abs() < 1.0e-13,
                    "({u},{v}) drifted off the sphere"
                );
            }
        }
    }

    #[test]
    fn ellipsoid_stays_on_the_ellipsoid() {
        let (a, b, c) = (3.0, 4.0, 5.0);
        let center = Point3::new(1.0, 2.0, 3.0);
        let s = ellipsoid_to_bspline(
            center,
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            [a, b, c],
        )
        .unwrap();
        assert_eq!(s.n_u(), 7);
        assert_eq!(s.n_v(), 5);
        for k in 0..=16 {
            for m in 0..=12 {
                let u = FULL_TURN * k as f64 / 16.0;
                let v = -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * m as f64 / 12.0;
                let p = s.point(u, v).unwrap();
                let d = p - center;
                let implicit = (d.x / a).powi(2) + (d.y / b).powi(2) + (d.z / c).powi(2);
                assert!(
                    (implicit - 1.0).abs() < 1.0e-12,
                    "({u},{v}) drifted: {implicit}"
                );
            }
        }
    }

    #[test]
    fn eccentric_cone_follows_its_linear_sections() {
        let (a, b, h, xo, yo, ratio) = (3.0, 4.0, 5.0, 1.5, -2.0, 0.4);
        let center = Point3::new(-1.0, 2.0, 3.0);
        let x = Vector3::new(1.0, 0.0, 0.0);
        let y = Vector3::new(0.0, 1.0, 0.0);
        let z = Vector3::new(0.0, 0.0, 1.0);
        let s = eccentric_cone_to_bspline(center, x, y, z, a, b, h, xo, yo, ratio).unwrap();
        assert_eq!(s.n_u(), 7);
        assert_eq!(s.n_v(), 2);
        for k in 0..=16 {
            for m in 0..=8 {
                let u = FULL_TURN * k as f64 / 16.0;
                let t = m as f64 / 8.0;
                let v = t * h;
                let p = s.point(u, v).unwrap();
                let section_center = center + x * (t * xo) + y * (t * yo) + z * v;
                let scale = 1.0 + t * (ratio - 1.0);
                let d = p - section_center;
                let implicit = (d.x / (scale * a)).powi(2) + (d.y / (scale * b)).powi(2);
                assert!(
                    (implicit - 1.0).abs() < 1.0e-12,
                    "({u},{t}) drifted: {implicit}"
                );
                assert!(d.z.abs() < 1.0e-12, "({u},{t}) z drift: {}", d.z);
            }
        }
    }

    #[test]
    fn torus_stays_on_the_tube() {
        let t = torus();
        let s = torus_to_bspline(&t).unwrap();
        assert_eq!(s.n_u(), 7);
        assert_eq!(s.n_v(), 7);
        assert_eq!(s.controls().len(), 49);
        let axis = t.z_dir();
        for k in 0..=12 {
            for m in 0..=12 {
                let (u, v) = (FULL_TURN * k as f64 / 12.0, FULL_TURN * m as f64 / 12.0);
                let p = s.point(u, v).unwrap();
                let q = p - t.center();
                let radial = q - axis * q.dot(&axis);
                let tube = (radial.norm() - t.major_radius()).powi(2) + q.dot(&axis).powi(2);
                assert!(
                    (tube - t.minor_radius().powi(2)).abs() < 1.0e-12,
                    "({u},{v}) left the tube"
                );
            }
        }
    }

    #[test]
    fn revolution_domains_start_at_zero_and_end_at_the_turn() {
        let s = cylinder_to_bspline(&cylinder(), 0.5, 1.5).unwrap();
        assert_eq!(s.domain(), ((0.0, FULL_TURN), (0.5, 1.5)));
        assert_eq!(s.knots_u().first().copied(), Some(0.0));
        assert_eq!(s.knots_u().last().copied(), Some(FULL_TURN));
    }

    #[test]
    fn degenerate_rectangles_and_heights_are_rejected() {
        let plane = Plane::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        assert!(plane_to_bspline(&plane, 0.0, 0.0, 0.0, 1.0).is_err());
        assert!(cylinder_to_bspline(&cylinder(), 2.0, 1.0).is_err());
        assert!(cone_to_bspline(&cone(), -1.0, 1.0).is_err());
    }

    #[test]
    fn circle_reference_still_holds_for_the_turn_scaffold() {
        // The turn scaffold must agree with the curve conversion: the
        // cylinder's bottom-row poles sit on the converted circle's poles.
        let cyl = cylinder();
        let s = cylinder_to_bspline(&cyl, 0.0, 0.0 + 1.0).unwrap();
        let circle =
            Circle3::try_new(cyl.origin(), cyl.x_dir(), cyl.y_dir(), cyl.radius()).unwrap();
        let c = crate::convert_curve::circle_to_bspline(&circle).unwrap();
        for i in 0..7 {
            let row = &s.controls()[..7];
            let pole = row[i];
            let want = c.controls()[i];
            assert!(
                (pole.x - want.x).abs() < 1.0e-13
                    && (pole.y - want.y).abs() < 1.0e-13
                    && (pole.z - want.z).abs() < 1.0e-13
                    && (pole.w - want.w).abs() < 1.0e-13,
                "pole {i} disagrees with the curve conversion"
            );
        }
    }
}
