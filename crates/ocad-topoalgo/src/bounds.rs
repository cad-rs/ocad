//! Conservative axis-aligned bounds of a B-rep body.
//!
//! The box is the union of all vertex positions, conservative bounds of every
//! non-degenerated edge curve over its parameter range, and a conservative
//! bound of every face's surface over the face domain. Curves use exact
//! extrema for lines, circles, ellipses, parabolas and hyperbolas, positive
//! weight control-point hulls for splines, recursive basis bounds expanded by
//! the offset distance for offset carriers, and basis recursion for trimmed
//! carriers. Surfaces use the face boundary edges for ruled/linear-in-v
//! carriers (planes and extrusions, cylinders and cones), analytic bounds for
//! spheres and tori, positive weight control-point hulls for splines,
//! boundary-box rotation for surfaces of revolution, and recursive basis
//! bounds expanded by the offset distance for offset surfaces.
//!
//! The result is conservative, not tight; it never relies on finite-only
//! sampling of curved geometry.

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_math::deterministic;
use ocad_topo::{EdgeId, FaceId, VertexId};

/// A conservative axis-aligned bounding box in model units.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BodyBounds {
    /// Lower corner.
    pub min: Point3<f64>,
    /// Upper corner.
    pub max: Point3<f64>,
}

impl BodyBounds {
    /// Whether all corner coordinates are finite and ordered.
    pub fn is_valid(&self) -> bool {
        self.min.x.is_finite()
            && self.min.y.is_finite()
            && self.min.z.is_finite()
            && self.max.x.is_finite()
            && self.max.y.is_finite()
            && self.max.z.is_finite()
            && self.min.x <= self.max.x
            && self.min.y <= self.max.y
            && self.min.z <= self.max.z
    }

    /// Box expanded by `margin` on every side.
    pub fn expanded(&self, margin: f64) -> Self {
        let margin = margin.abs();
        Self {
            min: self.min - Vector3::repeat(margin),
            max: self.max + Vector3::repeat(margin),
        }
    }

    /// Smallest box containing both boxes.
    pub fn union(&self, other: &Self) -> Self {
        Self {
            min: self.min.inf(&other.min),
            max: self.max.sup(&other.max),
        }
    }
}

/// Conservative axis-aligned bounds of `body`, or `None` when the body has no
/// bounded geometry or contains a carrier without a conservative bound.
pub fn body_bounds(body: &Body) -> Option<BodyBounds> {
    let topo = body.topo();
    let mut accumulator = Accumulator::default();
    for index in 0..topo.len_vertices() {
        let point = body.point(VertexId(index as u32)).ok()?;
        if !accumulator.include_point(point) {
            return None;
        }
    }
    let mut edge_bounds: Vec<Option<BodyBounds>> = vec![None; topo.len_edges()];
    for (index, slot) in edge_bounds.iter_mut().enumerate() {
        let edge = EdgeId(index as u32);
        let Ok(geometry) = body.edge(edge) else {
            continue;
        };
        if geometry.degenerated {
            continue;
        }
        let mut local = Accumulator::default();
        if !include_curve(&geometry.curve, geometry.range, 0, &mut local) {
            return None;
        }
        let Some(bounds) = local.bounds() else {
            continue;
        };
        *slot = Some(bounds);
        if !accumulator.include_bounds(bounds) {
            return None;
        }
    }
    for index in 0..topo.len_faces() {
        let face = FaceId(index as u32);
        let Ok(geometry) = body.face(face) else {
            continue;
        };
        let mut face_acc = Accumulator::default();
        if let Some(loops) = topo.face_loops(face) {
            for loop_ in loops {
                for use_ in &loop_.uses {
                    if let Some(Some(bounds)) = edge_bounds.get(use_.edge.0 as usize) {
                        if !face_acc.include_bounds(*bounds) {
                            return None;
                        }
                    }
                }
            }
        }
        let face_edges = face_acc.bounds();
        let surface_bounds = include_surface(&geometry.surface, face_edges, 0)?;
        if !accumulator.include_bounds(surface_bounds) {
            return None;
        }
    }
    accumulator.bounds()
}

#[derive(Debug, Clone, Copy)]
struct Accumulator {
    min: Point3<f64>,
    max: Point3<f64>,
    any: bool,
}

impl Default for Accumulator {
    fn default() -> Self {
        Self {
            min: Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY),
            max: Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY),
            any: false,
        }
    }
}

impl Accumulator {
    fn include_point(&mut self, point: Point3<f64>) -> bool {
        if !point.x.is_finite() || !point.y.is_finite() || !point.z.is_finite() {
            return false;
        }
        self.min = self.min.inf(&point);
        self.max = self.max.sup(&point);
        self.any = true;
        true
    }

    fn include_coordinate(&mut self, axis: usize, value: f64) -> bool {
        if !value.is_finite() {
            return false;
        }
        match axis {
            0 => {
                self.min.x = self.min.x.min(value);
                self.max.x = self.max.x.max(value);
            }
            1 => {
                self.min.y = self.min.y.min(value);
                self.max.y = self.max.y.max(value);
            }
            _ => {
                self.min.z = self.min.z.min(value);
                self.max.z = self.max.z.max(value);
            }
        }
        self.any = true;
        true
    }

    fn include_bounds(&mut self, bounds: BodyBounds) -> bool {
        if !bounds.is_valid() {
            return false;
        }
        self.min = self.min.inf(&bounds.min);
        self.max = self.max.sup(&bounds.max);
        self.any = true;
        true
    }

    fn bounds(&self) -> Option<BodyBounds> {
        self.any.then_some(BodyBounds {
            min: self.min,
            max: self.max,
        })
    }
}

fn include_curve(curve: &Curve3, range: (f64, f64), depth: usize, out: &mut Accumulator) -> bool {
    if depth > 16 || !range.0.is_finite() || !range.1.is_finite() {
        return false;
    }
    let (t0, t1) = if range.0 <= range.1 {
        (range.0, range.1)
    } else {
        (range.1, range.0)
    };
    match curve {
        Curve3::Line(line) => {
            out.include_point(line.point(t0)) && out.include_point(line.point(t1))
        }
        Curve3::Circle(circle) => include_conic_frame(
            circle.center(),
            circle.x_dir(),
            circle.y_dir(),
            circle.radius(),
            circle.radius(),
            out,
        ),
        Curve3::Ellipse(ellipse) => include_conic_frame(
            ellipse.center(),
            ellipse.x_dir(),
            ellipse.y_dir(),
            ellipse.major_radius(),
            ellipse.minor_radius(),
            out,
        ),
        Curve3::Parabola(parabola) => {
            let focal = parabola.focal();
            let x_dir = parabola.x_dir();
            let y_dir = parabola.y_dir();
            let mut candidates = vec![t0, t1];
            for axis in 0..3 {
                let x = x_dir[axis];
                let y = y_dir[axis];
                if x != 0.0 {
                    let u = -2.0 * focal * y / x;
                    if u.is_finite() && u >= t0 && u <= t1 {
                        candidates.push(u);
                    }
                }
            }
            for u in candidates {
                if !out.include_point(parabola.point(u)) {
                    return false;
                }
            }
            true
        }
        Curve3::Hyperbola(hyperbola) => {
            let a = hyperbola.major_radius();
            let b = hyperbola.minor_radius();
            let x_dir = hyperbola.x_dir();
            let y_dir = hyperbola.y_dir();
            let mut candidates = vec![t0, t1];
            for axis in 0..3 {
                let x = x_dir[axis];
                let y = y_dir[axis];
                if x != 0.0 && y != 0.0 {
                    let ratio = -(b * y) / (a * x);
                    if ratio.abs() < 1.0 {
                        let u = 0.5 * deterministic::log((1.0 + ratio) / (1.0 - ratio));
                        if u.is_finite() && u >= t0 && u <= t1 {
                            candidates.push(u);
                        }
                    }
                } else if x != 0.0 && y == 0.0 && t0 <= 0.0 && t1 >= 0.0 {
                    candidates.push(0.0);
                }
            }
            for u in candidates {
                if !out.include_point(hyperbola.point(u)) {
                    return false;
                }
            }
            true
        }
        Curve3::Spline(spline) => {
            for control in spline.controls() {
                if !control.w.is_finite() || control.w <= 0.0 {
                    return false;
                }
                if !out.include_point(Point3::new(control.x, control.y, control.z)) {
                    return false;
                }
            }
            true
        }
        Curve3::Trimmed(trimmed) => include_curve(&trimmed.basis, range, depth + 1, out),
        Curve3::Offset(offset) => {
            if !offset.distance.is_finite() {
                return false;
            }
            let mut inner = Accumulator::default();
            if !include_curve(&offset.basis, range, depth + 1, &mut inner) {
                return false;
            }
            let Some(bounds) = inner.bounds() else {
                return false;
            };
            out.include_bounds(bounds.expanded(offset.distance))
        }
    }
}

fn include_conic_frame(
    center: Point3<f64>,
    x_dir: Vector3<f64>,
    y_dir: Vector3<f64>,
    a: f64,
    b: f64,
    out: &mut Accumulator,
) -> bool {
    if !center.coords.iter().all(|v| v.is_finite())
        || !x_dir.iter().all(|v| v.is_finite())
        || !y_dir.iter().all(|v| v.is_finite())
        || !a.is_finite()
        || !b.is_finite()
    {
        return false;
    }
    for axis in 0..3 {
        let extent = (a * x_dir[axis]).hypot(b * y_dir[axis]).abs();
        if !out.include_coordinate(axis, center[axis] - extent)
            || !out.include_coordinate(axis, center[axis] + extent)
        {
            return false;
        }
    }
    true
}

fn include_surface(
    surface: &Surface,
    face_edges: Option<BodyBounds>,
    depth: usize,
) -> Option<BodyBounds> {
    if depth > 16 {
        return None;
    }
    match surface {
        Surface::Plane(_) | Surface::Extrusion(_) | Surface::Cylinder(_) | Surface::Cone(_) => {
            face_edges
        }
        Surface::Sphere(sphere) => {
            let center = sphere.center();
            let radius = sphere.radius();
            let mut out = Accumulator::default();
            if !(radius.is_finite()
                && radius >= 0.0
                && out.include_point(center - Vector3::repeat(radius))
                && out.include_point(center + Vector3::repeat(radius)))
            {
                return None;
            }
            out.bounds()
        }
        Surface::Torus(torus) => {
            let center = torus.center();
            let major = torus.major_radius();
            let minor = torus.minor_radius();
            let x_dir = torus.x_dir();
            let y_dir = torus.y_dir();
            let z_dir = torus.z_dir();
            if !(major.is_finite() && minor.is_finite() && major >= 0.0 && minor >= 0.0) {
                return None;
            }
            let mut out = Accumulator::default();
            for axis in 0..3 {
                let radial = (major + minor) * x_dir[axis].hypot(y_dir[axis]);
                let tube = minor * z_dir[axis].abs();
                let extent = radial + tube;
                if !out.include_coordinate(axis, center[axis] - extent)
                    || !out.include_coordinate(axis, center[axis] + extent)
                {
                    return None;
                }
            }
            out.bounds()
        }
        Surface::Spline(spline) => {
            let mut out = Accumulator::default();
            for control in spline.controls() {
                if !control.w.is_finite() || control.w <= 0.0 {
                    return None;
                }
                if !out.include_point(Point3::new(control.x, control.y, control.z)) {
                    return None;
                }
            }
            out.bounds()
        }
        Surface::Revolution(revolution) => {
            let mut out = Accumulator::default();
            if let Some(edges) = face_edges {
                let rotated = rotate_bounds_about_axis(&edges, revolution.origin, revolution.dir);
                if !out.include_bounds(rotated) {
                    return None;
                }
            }
            let (v0, v1) = revolution.basis.domain();
            if v0.is_finite() && v1.is_finite() {
                let mut local = Accumulator::default();
                if include_curve(&revolution.basis, (v0, v1), depth + 1, &mut local)
                    && let Some(basis_bounds) = local.bounds()
                {
                    let rotated =
                        rotate_bounds_about_axis(&basis_bounds, revolution.origin, revolution.dir);
                    if !out.include_bounds(rotated) {
                        return None;
                    }
                }
            }
            out.bounds()
        }
        Surface::Offset(offset) => {
            if !offset.distance.is_finite() {
                return None;
            }
            let edges = face_edges?;
            let proxy = edges.expanded(offset.distance);
            let basis = include_surface(&offset.basis, Some(proxy), depth + 1)?;
            Some(basis.expanded(offset.distance))
        }
    }
}

fn rotate_bounds_about_axis(
    bounds: &BodyBounds,
    origin: Point3<f64>,
    dir: Vector3<f64>,
) -> BodyBounds {
    let mut axial_min = f64::INFINITY;
    let mut axial_max = f64::NEG_INFINITY;
    let mut radial_max = 0.0f64;
    for x in [bounds.min.x, bounds.max.x] {
        for y in [bounds.min.y, bounds.max.y] {
            for z in [bounds.min.z, bounds.max.z] {
                let rel = Point3::new(x, y, z) - origin;
                let axial = rel.dot(&dir);
                axial_min = axial_min.min(axial);
                axial_max = axial_max.max(axial);
                let radial = (rel - dir * axial).norm();
                radial_max = radial_max.max(radial);
            }
        }
    }
    let mut out = Accumulator::default();
    for axis in 0..3 {
        let dir_axis = dir[axis];
        let a = origin[axis] + axial_min * dir_axis;
        let b = origin[axis] + axial_max * dir_axis;
        let (lo, hi) = if a <= b { (a, b) } else { (b, a) };
        let spread = radial_max * (1.0 - dir_axis * dir_axis).max(0.0).sqrt();
        let _ = out.include_coordinate(axis, lo - spread);
        let _ = out.include_coordinate(axis, hi + spread);
    }
    out.bounds().unwrap_or(BodyBounds {
        min: origin,
        max: origin,
    })
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::Matrix3;
    use ocad_build::prim::{box_solid, cone_solid, cylinder_solid, sphere_solid, torus_solid};
    use ocad_build::{nurbs_convert_body, transformed_body};
    use ocad_math::{Rigid3, Tolerances};

    fn assert_bounds(got: BodyBounds, min: [f64; 3], max: [f64; 3], tol: f64) {
        for axis in 0..3 {
            assert!(
                (got.min[axis] - min[axis]).abs() <= tol,
                "min[{axis}] {} vs {}",
                got.min[axis],
                min[axis]
            );
            assert!(
                (got.max[axis] - max[axis]).abs() <= tol,
                "max[{axis}] {} vs {}",
                got.max[axis],
                max[axis]
            );
        }
    }

    #[test]
    fn primitive_bounds_are_exact() {
        let block = box_solid([1.0, 2.0, 3.0], 2.0, 3.0, 4.0).unwrap();
        assert_bounds(
            body_bounds(&block).unwrap(),
            [1.0, 2.0, 3.0],
            [3.0, 5.0, 7.0],
            1e-12,
        );
        let cylinder = cylinder_solid(2.0, 5.0).unwrap();
        assert_bounds(
            body_bounds(&cylinder).unwrap(),
            [-2.0, -2.0, 0.0],
            [2.0, 2.0, 5.0],
            1e-12,
        );
        let cone = cone_solid(3.0, 1.0, 4.0).unwrap();
        assert_bounds(
            body_bounds(&cone).unwrap(),
            [-3.0, -3.0, 0.0],
            [3.0, 3.0, 4.0],
            1e-12,
        );
        let apex = cone_solid(2.0, 0.0, 3.0).unwrap();
        assert_bounds(
            body_bounds(&apex).unwrap(),
            [-2.0, -2.0, 0.0],
            [2.0, 2.0, 3.0],
            1e-12,
        );
        let sphere = sphere_solid(2.5).unwrap();
        assert_bounds(
            body_bounds(&sphere).unwrap(),
            [-2.5, -2.5, -2.5],
            [2.5, 2.5, 2.5],
            1e-12,
        );
        let torus = torus_solid(4.0, 1.0).unwrap();
        assert_bounds(
            body_bounds(&torus).unwrap(),
            [-5.0, -5.0, -1.0],
            [5.0, 5.0, 1.0],
            1e-12,
        );
    }

    #[test]
    fn rigid_transform_moves_the_bounds() {
        let block = box_solid([0.0, 0.0, 0.0], 2.0, 1.0, 0.5).unwrap();
        let quarter = Matrix3::new(0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0);
        let transform = Rigid3::new(quarter, Vector3::new(10.0, 2.0, 1.0));
        let moved = transformed_body(&block, &transform);
        assert_bounds(
            body_bounds(&moved).unwrap(),
            [9.0, 2.0, 1.0],
            [10.0, 4.0, 1.5],
            1e-12,
        );
    }

    #[test]
    fn spline_conversion_bounds_contain_the_original() {
        let block = box_solid([-1.0, 2.0, 0.5], 3.0, 2.0, 4.0).unwrap();
        let original = body_bounds(&block).unwrap();
        let converted = nurbs_convert_body(&block, &Tolerances::spike()).unwrap();
        let converted = body_bounds(&converted).unwrap();
        assert!(converted.is_valid());
        for axis in 0..3 {
            assert!(converted.min[axis] <= original.min[axis] + 1e-12);
            assert!(converted.max[axis] >= original.max[axis] - 1e-12);
        }
    }

    #[test]
    fn empty_body_has_no_bounds() {
        assert!(body_bounds(&Body::new()).is_none());
    }
}
