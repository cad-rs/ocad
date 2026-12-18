//! Curve-curve intersection, exact closed forms (K-05 slice).
//!
//! Covers the pairs the boolean spike needs for trimming section curves
//! against face boundaries: line-line, line-circle, and circle-circle in
//! three dimensions. Overlaps (collinear lines, coincident circles) are
//! reported as [`CurveCurveHit::Overlap`] — contact, not a point — and the
//! caller decides the policy, mirroring the surface-pair design.

use nalgebra::Point3;
use ocad_geom::{Circle3, Line3};
use ocad_math::Tolerances;

/// One hit between two curves: the parameters on both and the point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CurveCurvePoint {
    /// Parameter on the first curve.
    pub t_a: f64,
    /// Parameter on the second curve.
    pub t_b: f64,
    /// The shared point.
    pub point: Point3<f64>,
}

/// Outcome of a curve-curve query.
#[derive(Debug, Clone, PartialEq)]
pub enum CurveCurveHit {
    /// No shared points.
    None,
    /// One shared point (tangency between a line and a circle also lands
    /// here, as one point).
    Point(CurveCurvePoint),
    /// Two shared points (circle-circle, or a line through a circle).
    Two([CurveCurvePoint; 2]),
    /// The curves coincide along a common piece (parallel overlapping
    /// lines, identical circles) — contact to be classified by the caller.
    Overlap,
}

/// Intersects two curves in the closed-form slice.
pub fn curve_curve(a: &LineOrCircle<'_>, b: &LineOrCircle<'_>, t: &Tolerances) -> CurveCurveHit {
    match (a, b) {
        (LineOrCircle::Line(l1), LineOrCircle::Line(l2)) => line_line(l1, l2, t),
        (LineOrCircle::Line(l), LineOrCircle::Circle(c)) => line_circle(l, c, t),
        (LineOrCircle::Circle(c), LineOrCircle::Line(l)) => flip(line_circle(l, c, t)),
        (LineOrCircle::Circle(c1), LineOrCircle::Circle(c2)) => circle_circle(c1, c2, t),
    }
}

/// The curves this module handles: a line (by arc length) or a full circle
/// (by angle).
#[derive(Debug, Clone, Copy)]
pub enum LineOrCircle<'a> {
    /// An infinite straight line.
    Line(&'a Line3),
    /// A full circle in space.
    Circle(&'a Circle3),
}

fn flip(hit: CurveCurveHit) -> CurveCurveHit {
    match hit {
        CurveCurveHit::Point(p) => CurveCurveHit::Point(CurveCurvePoint {
            t_a: p.t_b,
            t_b: p.t_a,
            point: p.point,
        }),
        CurveCurveHit::Two(mut both) => {
            both.reverse();
            for p in &mut both {
                std::mem::swap(&mut p.t_a, &mut p.t_b);
            }
            CurveCurveHit::Two(both)
        }
        other => other,
    }
}

/// Line-line: parallel pairs are overlap-or-empty, coplanar pairs give the
/// single crossing, skew pairs (non-parallel, no common point) are empty.
fn line_line(l1: &Line3, l2: &Line3, t: &Tolerances) -> CurveCurveHit {
    let d1 = l1.derivative();
    let d2 = l2.derivative();
    let cross = d1.cross(&d2);
    let w0 = l2.point(0.0) - l1.point(0.0);
    if cross.norm() <= t.angular {
        // Parallel: overlap iff w0 is parallel to the direction too.
        if t.is_zero(w0.cross(&d1).norm()) {
            CurveCurveHit::Overlap
        } else {
            CurveCurveHit::None
        }
    } else {
        // Solve l1(s) = l2(u) in the basis (d1, -d2, cross).
        let inv = 1.0 / cross.norm_squared();
        let s = w0.cross(&d2).dot(&cross) * inv;
        let u = w0.cross(&d1).dot(&cross) * inv;
        let p1 = l1.point(s);
        let p2 = l2.point(u);
        if (p1 - p2).norm() <= t.linear {
            CurveCurveHit::Point(CurveCurvePoint {
                t_a: s,
                t_b: u,
                point: p1,
            })
        } else {
            CurveCurveHit::None
        }
    }
}

/// Line-circle: when the line pierces the circle's plane off-plane there is
/// at most one crossing (checked exactly); an in-plane line is solved in
/// the circle's own 2D frame and yields zero, one (tangent), or two points.
fn line_circle(l: &Line3, c: &Circle3, t: &Tolerances) -> CurveCurveHit {
    let n = c.normal();
    let d = l.derivative();
    let d_n = d.dot(&n);
    let o = l.point(0.0) - c.center();
    let o_n = o.dot(&n);
    if d_n.abs() > t.angular {
        // Off-plane: single candidate at the plane crossing.
        let s = -o_n / d_n;
        let p = l.point(s);
        let radial = (p - c.center()).norm() - c.radius();
        if radial.abs() <= t.linear {
            // The angle parameter on the circle, in its own frame.
            let u = angle_of(c, p);
            CurveCurveHit::Point(CurveCurvePoint {
                t_a: s,
                t_b: u,
                point: p,
            })
        } else {
            CurveCurveHit::None
        }
    } else if o_n.abs() <= t.linear {
        // Line lies in the circle plane: 2D quadratic a s^2 + b s + c = 0.
        let d_perp2 = d.norm_squared();
        let b = 2.0 * o.dot(&d);
        let cc = o.norm_squared() - c.radius() * c.radius();
        let disc = b * b - 4.0 * d_perp2 * cc;
        if disc < -t.linear {
            CurveCurveHit::None
        } else if disc <= t.linear {
            let s = -b / (2.0 * d_perp2);
            let p = l.point(s);
            let u = angle_of(c, p);
            CurveCurveHit::Point(CurveCurvePoint {
                t_a: s,
                t_b: u,
                point: p,
            })
        } else {
            let root = disc.sqrt();
            let roots = [(-b - root) / (2.0 * d_perp2), (-b + root) / (2.0 * d_perp2)];
            let points: [CurveCurvePoint; 2] = roots.map(|s| {
                let p = l.point(s);
                CurveCurvePoint {
                    t_a: s,
                    t_b: angle_of(c, p),
                    point: p,
                }
            });
            CurveCurveHit::Two(points)
        }
    } else {
        CurveCurveHit::None
    }
}

/// Circle-circle: coplanar pairs reduce to the 2D radical-line solution
/// (zero, one tangent, or two points); identical circles are contact;
/// non-coplanar pairs are outside this slice's needs and report empty
/// (documented limitation).
fn circle_circle(c1: &Circle3, c2: &Circle3, t: &Tolerances) -> CurveCurveHit {
    let n1 = c1.normal();
    let n2 = c2.normal();
    let cross = n1.cross(&n2);
    let center_gap = c2.center() - c1.center();
    if cross.norm() <= t.angular {
        if center_gap.dot(&n1).abs() > t.linear {
            return CurveCurveHit::None;
        }
        // Coplanar-parallel planes: overlap iff centers coincide within
        // tolerance and radii agree.
        if center_gap.norm() <= t.linear && t.within(c1.radius(), c2.radius()) {
            CurveCurveHit::Overlap
        } else {
            circle_circle_coplanar(c1, c2, t)
        }
    } else {
        circle_circle_skew(c1, c2, t)
    }
}

/// Circle-circle in two distinct planes: the planes meet along a line, and
/// each circle cuts it at roots offset from the line's closest point.
fn circle_circle_skew(c1: &Circle3, c2: &Circle3, t: &Tolerances) -> CurveCurveHit {
    let n1 = c1.normal();
    let n2 = c2.normal();
    let cross = n1.cross(&n2);
    let d2 = cross.norm_squared();
    if d2 <= t.angular * t.angular {
        return CurveCurveHit::None;
    }
    let dhat = cross / d2.sqrt();
    let c = n1.dot(&n2);
    let b = n2.dot(&(c2.center() - c1.center())) / d2;
    let a = -b * c;
    let line_point = c1.center() + a * n1 + b * n2;
    let along = line_point - c1.center();
    let h2 = c1.radius() * c1.radius() - along.norm_squared();
    if h2 < -t.linear {
        return CurveCurveHit::None;
    }
    let accept = |p: Point3<f64>| -> Option<CurveCurvePoint> {
        let r1 = ((p - c1.center()).norm() - c1.radius()).abs();
        let r2 = ((p - c2.center()).norm() - c2.radius()).abs();
        (r1 <= t.linear && r2 <= t.linear).then(|| CurveCurvePoint {
            t_a: angle_of(c1, p),
            t_b: angle_of(c2, p),
            point: p,
        })
    };
    if h2 <= t.linear {
        let p = line_point;
        return match accept(p) {
            Some(hit) => CurveCurveHit::Point(hit),
            None => CurveCurveHit::None,
        };
    }
    let h = h2.sqrt();
    let hit_a = accept(line_point + h * dhat);
    let hit_b = accept(line_point - h * dhat);
    match (hit_a, hit_b) {
        (Some(a), Some(b)) => CurveCurveHit::Two([a, b]),
        (Some(a), None) => CurveCurveHit::Point(a),
        (None, Some(b)) => CurveCurveHit::Point(b),
        (None, None) => CurveCurveHit::None,
    }
}

/// The 2D solution shared by the coplanar branch: centers o1, o2 with
/// distance d; a = (r1^2 - r2^2 + d^2) / 2d, h^2 = r1^2 - a^2.
fn circle_circle_coplanar(c1: &Circle3, c2: &Circle3, t: &Tolerances) -> CurveCurveHit {
    let o2 = c2.center() - c1.center();
    let d = o2.norm();
    let (r1, r2) = (c1.radius(), c2.radius());
    if d <= t.linear {
        return CurveCurveHit::None;
    }
    if d > r1 + r2 + t.linear || d < (r1 - r2).abs() - t.linear {
        return CurveCurveHit::None;
    }
    if t.within(d, r1 + r2) || t.within(d, (r1 - r2).abs()) {
        // Tangent point on the center line.
        let a = (r1 * r1 - r2 * r2 + d * d) / (2.0 * d);
        let p = c1.center() + a * (o2 / d);
        let u1 = angle_of(c1, p);
        let u2 = angle_of(c2, p);
        return CurveCurveHit::Point(CurveCurvePoint {
            t_a: u1,
            t_b: u2,
            point: p,
        });
    }
    let a = (r1 * r1 - r2 * r2 + d * d) / (2.0 * d);
    let h2 = r1 * r1 - a * a;
    let e = o2 / d;
    // Perpendicular in the shared plane: n1 x e is already in-plane.
    let n1 = c1.normal();
    let foot = n1.cross(&e);
    let h = h2.sqrt();
    let hit_at = |sign: f64| {
        let p = c1.center() + a * e + sign * h * foot;
        CurveCurvePoint {
            t_a: angle_of(c1, p),
            t_b: angle_of(c2, p),
            point: p,
        }
    };
    let [p0, p1] = [hit_at(1.0), hit_at(-1.0)];
    CurveCurveHit::Two([p0, p1])
}

/// The angle parameter of `p` on the circle, via `atan2` in the frame.
fn angle_of(c: &Circle3, p: Point3<f64>) -> f64 {
    let v = p - c.center();
    ocad_math::deterministic::atan2(v.dot(&c.y_dir()), v.dot(&c.x_dir()))
        .rem_euclid(std::f64::consts::TAU)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::{Vector3, point, vector};

    const X: Vector3<f64> = vector![1.0, 0.0, 0.0];
    const Y: Vector3<f64> = vector![0.0, 1.0, 0.0];
    const Z: Vector3<f64> = vector![0.0, 0.0, 1.0];
    const ORIGIN: Point3<f64> = point![0.0, 0.0, 0.0];
    fn tols() -> Tolerances {
        Tolerances::spike()
    }

    #[test]
    fn crossing_lines_meet_at_one_point() {
        let l1 = Line3::try_new(ORIGIN, X).unwrap();
        let l2 = Line3::try_new(point![0.5, -1.0, 0.0], Y).unwrap();
        let hit = curve_curve(&LineOrCircle::Line(&l1), &LineOrCircle::Line(&l2), &tols());
        let CurveCurveHit::Point(p) = hit else {
            panic!("expected a point, got {hit:?}");
        };
        assert!((p.t_a - 0.5).abs() < 1e-12);
        assert!((p.t_b - 1.0).abs() < 1e-12);
        assert_eq!(p.point, point![0.5, 0.0, 0.0]);
    }

    #[test]
    fn parallel_lines_are_overlap_or_empty() {
        let l1 = Line3::try_new(ORIGIN, X).unwrap();
        let shifted = Line3::try_new(point![0.0, 1.0, 0.0], X).unwrap();
        let same = Line3::try_new(point![3.0, 0.0, 0.0], X).unwrap();
        let hit = curve_curve(
            &LineOrCircle::Line(&l1),
            &LineOrCircle::Line(&shifted),
            &tols(),
        );
        assert_eq!(hit, CurveCurveHit::None);
        let hit = curve_curve(
            &LineOrCircle::Line(&l1),
            &LineOrCircle::Line(&same),
            &tols(),
        );
        assert_eq!(hit, CurveCurveHit::Overlap);
    }

    #[test]
    fn skew_lines_are_empty() {
        let l1 = Line3::try_new(ORIGIN, X).unwrap();
        let l2 = Line3::try_new(point![0.0, 0.0, 1.0], Y).unwrap();
        let hit = curve_curve(&LineOrCircle::Line(&l1), &LineOrCircle::Line(&l2), &tols());
        assert_eq!(hit, CurveCurveHit::None);
    }

    #[test]
    fn line_through_circle_in_its_plane_gives_two_points() {
        let c = Circle3::try_new(ORIGIN, X, Y, 1.0).unwrap();
        let l = Line3::try_new(point![-2.0, 0.5, 0.0], X).unwrap();
        let hit = curve_curve(&LineOrCircle::Line(&l), &LineOrCircle::Circle(&c), &tols());
        let CurveCurveHit::Two(both) = hit else {
            panic!("expected two points, got {hit:?}");
        };
        // x = +/- sqrt(1 - 0.25).
        let x_hit = (1.0 - 0.25f64).sqrt();
        let xs = [both[0].point.x, both[1].point.x];
        assert!(xs.iter().any(|v| (v - x_hit).abs() < 1e-12));
        assert!(xs.iter().any(|v| (v + x_hit).abs() < 1e-12));
        for p in &both {
            assert!((p.point.y - 0.5).abs() < 1e-12);
            assert!(((p.point - ORIGIN).norm() - 1.0).abs() < 1e-12);
        }
    }

    #[test]
    fn perpendicular_line_hits_the_circle_once() {
        // A vertical line through (1, 0) pierces the unit circle's plane
        // exactly on the circle.
        let c = Circle3::try_new(ORIGIN, X, Y, 1.0).unwrap();
        let l = Line3::try_new(point![1.0, 0.0, -3.0], Z).unwrap();
        let hit = curve_curve(&LineOrCircle::Line(&l), &LineOrCircle::Circle(&c), &tols());
        let CurveCurveHit::Point(p) = hit else {
            panic!("expected one point, got {hit:?}");
        };
        assert_eq!(p.point, point![1.0, 0.0, 0.0]);
        assert!((p.t_a - 3.0).abs() < 1e-12);
        assert!(p.t_b.abs() < 1e-12 || (p.t_b - std::f64::consts::TAU).abs() < 1e-12);
        // A vertical line through the center misses the circle.
        let center_line = Line3::try_new(ORIGIN, Z).unwrap();
        let hit = curve_curve(
            &LineOrCircle::Line(&center_line),
            &LineOrCircle::Circle(&c),
            &tols(),
        );
        assert_eq!(hit, CurveCurveHit::None);
    }

    #[test]
    fn coplanar_circles_overlap_twice() {
        let c1 = Circle3::try_new(point![0.0, 0.0, 0.0], X, Y, 2.0).unwrap();
        let c2 = Circle3::try_new(point![2.0, 0.0, 0.0], X, Y, 2.0).unwrap();
        let hit = curve_curve(
            &LineOrCircle::Circle(&c1),
            &LineOrCircle::Circle(&c2),
            &tols(),
        );
        let CurveCurveHit::Two(both) = hit else {
            panic!("expected two points, got {hit:?}");
        };
        for p in &both {
            // a = 1, h = sqrt(3): points (1, +/- sqrt(3), 0).
            assert!((p.point.x - 1.0).abs() < 1e-12);
            assert!((p.point.y.abs() - 3.0f64.sqrt()).abs() < 1e-12);
            assert!(((p.point - c1.center()).norm() - 2.0).abs() < 1e-12);
            assert!(((p.point - c2.center()).norm() - 2.0).abs() < 1e-12);
        }
    }

    #[test]
    fn tangent_circles_meet_once_and_nested_are_empty() {
        let c1 = Circle3::try_new(ORIGIN, X, Y, 2.0).unwrap();
        let touching = Circle3::try_new(point![4.0, 0.0, 0.0], X, Y, 2.0).unwrap();
        let hit = curve_curve(
            &LineOrCircle::Circle(&c1),
            &LineOrCircle::Circle(&touching),
            &tols(),
        );
        let CurveCurveHit::Point(p) = hit else {
            panic!("expected one point, got {hit:?}");
        };
        assert_eq!(p.point, point![2.0, 0.0, 0.0]);
        let nested = Circle3::try_new(point![0.5, 0.0, 0.0], X, Y, 1.0).unwrap();
        let hit = curve_curve(
            &LineOrCircle::Circle(&c1),
            &LineOrCircle::Circle(&nested),
            &tols(),
        );
        assert_eq!(hit, CurveCurveHit::None);
    }

    #[test]
    fn identical_circles_report_overlap() {
        let c1 = Circle3::try_new(ORIGIN, X, Y, 2.0).unwrap();
        let c2 = Circle3::try_new(ORIGIN, Y, X, 2.0).unwrap();
        let hit = curve_curve(
            &LineOrCircle::Circle(&c1),
            &LineOrCircle::Circle(&c2),
            &tols(),
        );
        assert_eq!(hit, CurveCurveHit::Overlap);
    }
    #[test]
    fn skew_plane_circles_meet_at_their_two_common_points() {
        let horizontal = Circle3::try_new(ORIGIN, X, Y, 5.0).unwrap();
        let vertical = Circle3::try_new(ORIGIN, X, Z, 5.0).unwrap();
        let hit = curve_curve(
            &LineOrCircle::Circle(&horizontal),
            &LineOrCircle::Circle(&vertical),
            &tols(),
        );
        let CurveCurveHit::Two(points) = hit else {
            panic!("expected two points, got {hit:?}");
        };
        for p in points {
            assert!((p.point.x.abs() - 5.0).abs() < 1e-12);
            assert!(p.point.y.abs() < 1e-12);
            assert!(p.point.z.abs() < 1e-12);
            assert!((p.point - horizontal.point(p.t_a)).norm() < 1e-12);
            assert!((p.point - vertical.point(p.t_b)).norm() < 1e-12);
        }
    }

    #[test]
    fn parallel_planes_do_not_intersect_even_with_overlapping_projections() {
        let lower = Circle3::try_new(ORIGIN, X, Y, 5.0).unwrap();
        let raised = Circle3::try_new(point![0.0, 0.0, 7.0], X, Y, 5.0).unwrap();
        let hit = curve_curve(
            &LineOrCircle::Circle(&lower),
            &LineOrCircle::Circle(&raised),
            &tols(),
        );
        assert!(matches!(hit, CurveCurveHit::None));
    }
}
