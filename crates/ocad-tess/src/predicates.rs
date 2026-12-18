//! Plane predicates for the constrained triangulation.
//!
//! The orientation test is exact (a filtered double evaluation falling back
//! to a non-overlapping floating-point expansion), so point location, flip
//! convexity and constraint-side tests agree with one another. The in-circle
//! predicate only chooses between two valid triangulations, so a rounded
//! evaluation is sufficient. The expansion form follows the classic
//! adaptive-precision formulation (Shewchuk 1997).

use nalgebra::{Point3, Vector2, Vector3};
use ocad_math::deterministic;

/// A 2D point in the triangulation plane.
pub(crate) type Vec2 = Vector2<f64>;

/// Twice the signed area of `(a, b, c)`, positive when counter-clockwise,
/// exactly zero only when the three points are collinear.
pub(crate) fn orient(a: Vec2, b: Vec2, c: Vec2) -> f64 {
    let left = (a.x - c.x) * (b.y - c.y);
    let right = (a.y - c.y) * (b.x - c.x);
    let det = left - right;
    let bound = 3.4e-16 * (left.abs() + right.abs());
    if det.abs() > bound {
        return det;
    }
    exact_orient(a, b, c)
}

fn exact_orient(a: Vec2, b: Vec2, c: Vec2) -> f64 {
    let terms = [
        (a.x, b.y),
        (-a.x, c.y),
        (-c.x, b.y),
        (-a.y, b.x),
        (a.y, c.x),
        (c.y, b.x),
    ];
    let mut expansion: Vec<f64> = Vec::with_capacity(12);
    for (p, q) in terms {
        let hi = p * q;
        let lo = p.mul_add(q, -hi);
        grow(&mut expansion, lo);
        grow(&mut expansion, hi);
    }
    expansion.last().copied().unwrap_or(0.0)
}

fn grow(expansion: &mut Vec<f64>, value: f64) {
    let mut q = value;
    let mut out = Vec::with_capacity(expansion.len() + 1);
    for &x in expansion.iter() {
        let sum = q + x;
        let bv = sum - q;
        let err = (q - (sum - bv)) + (x - bv);
        if err != 0.0 {
            out.push(err);
        }
        q = sum;
    }
    if q != 0.0 {
        out.push(q);
    }
    *expansion = out;
}

/// Distance from `p` to the segment `a..b`.
pub(crate) fn point_segment_distance(p: Point3<f64>, a: Point3<f64>, b: Point3<f64>) -> f64 {
    let ab = b - a;
    let len2 = ab.norm_squared();
    if len2 <= 1e-30 {
        return (p - a).norm();
    }
    let s = ((p - a).dot(&ab) / len2).clamp(0.0, 1.0);
    (p - (a + ab * s)).norm()
}

/// Whether the open segments `a..b` and `c..d` properly cross.
pub(crate) fn segments_cross(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool {
    let o1 = orient(a, b, c);
    let o2 = orient(a, b, d);
    let o3 = orient(c, d, a);
    let o4 = orient(c, d, b);
    (o1 > 0.0 && o2 < 0.0 || o1 < 0.0 && o2 > 0.0) && (o3 > 0.0 && o4 < 0.0 || o3 < 0.0 && o4 > 0.0)
}

/// Angle between two 3D vectors; a degenerate vector turns by `PI`.
pub(crate) fn angle_between(a: Vector3<f64>, b: Vector3<f64>) -> f64 {
    let an = a.norm();
    let bn = b.norm();
    if an <= 1e-14 || bn <= 1e-14 {
        return std::f64::consts::PI;
    }
    deterministic::acos((a.dot(&b) / (an * bn)).clamp(-1.0, 1.0))
}

/// Chord step for a circle of `radius` within `tolerance` sag.
pub(crate) fn chord_step_angle(radius: f64, tolerance: f64) -> f64 {
    if radius > tolerance {
        let x = (1.0 - tolerance / radius).clamp(-1.0, 1.0);
        2.0 * deterministic::acos(x)
    } else {
        std::f64::consts::PI
    }
}

/// Whether `d` lies clearly inside the circle through the
/// counter-clockwise triangle `(a, b, c)`.
pub(crate) fn in_circle(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool {
    let (ax, ay) = (a.x - d.x, a.y - d.y);
    let (bx, by) = (b.x - d.x, b.y - d.y);
    let (cx, cy) = (c.x - d.x, c.y - d.y);
    let (a2, b2, c2) = (ax * ax + ay * ay, bx * bx + by * by, cx * cx + cy * cy);
    let det = a2 * (bx * cy - cx * by) - b2 * (ax * cy - cx * ay) + c2 * (ax * by - bx * ay);
    let scale = a2 * (bx * cy).abs().max((cx * by).abs())
        + b2 * (ax * cy).abs().max((cx * ay).abs())
        + c2 * (ax * by).abs().max((bx * ay).abs());
    det > 1e-12 * scale
}

/// The centre of the circle through `(a, b, c)`, or `None` when collinear.
pub(crate) fn circumcenter(a: Vec2, b: Vec2, c: Vec2) -> Option<Vec2> {
    let b = b - a;
    let c = c - a;
    let d = 2.0 * (b.x * c.y - b.y * c.x);
    if d == 0.0 {
        return None;
    }
    let b2 = b.dot(&b);
    let c2 = c.dot(&c);
    let center = Vec2::new(c.y * b2 - b.y * c2, b.x * c2 - c.x * b2) / d;
    let out = a + center;
    (out.x.is_finite() && out.y.is_finite()).then_some(out)
}

/// Euclidean distance between two 3D points.
pub(crate) fn distance3(a: nalgebra::Point3<f64>, b: nalgebra::Point3<f64>) -> f64 {
    (a - b).norm()
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    #[test]
    fn orientation_is_exact_on_nearly_collinear_points() {
        let a = Vec2::new(0.5, 0.5);
        let b = Vec2::new(12.0, 12.0);
        let c = Vec2::new(24.0, 24.0);
        assert_eq!(orient(a, b, c), 0.0);
        let tiny = Vec2::new(0.5 + f64::EPSILON, 0.5);
        assert!(orient(tiny, b, c) < 0.0);
        let up = Vec2::new(0.5, 0.5 + f64::EPSILON);
        assert!(orient(up, b, c) > 0.0);
    }

    #[test]
    fn circumcenter_and_incircle_agree() {
        let a = Vec2::new(0.0, 0.0);
        let b = Vec2::new(2.0, 0.0);
        let c = Vec2::new(0.0, 2.0);
        assert_eq!(circumcenter(a, b, c), Some(Vec2::new(1.0, 1.0)));
        assert!(in_circle(a, b, c, Vec2::new(1.0, 1.0)));
        assert!(!in_circle(a, b, c, Vec2::new(2.0, 2.0)));
    }
}
