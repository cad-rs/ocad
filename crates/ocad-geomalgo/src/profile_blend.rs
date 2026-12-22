//! Planar profile blends (O-406): analytic 2D fillets and chamfers between
//! straight and circular profile edges.

use nalgebra::{Point2, Vector2};
use ocad_geom::{Circle2, Line2};
use ocad_kernel::precision::{ANGULAR, LINEAR};
use ocad_math::deterministic::{atan2, sin};

use crate::gcc_ana::int_ana2d::AnaIntersection;

const TAU: f64 = std::f64::consts::TAU;

/// One oriented profile edge in a plane.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ProfileEdge2 {
    /// Carrier geometry.
    pub kind: ProfileKind2,
    /// Traversal start point.
    pub start: Point2<f64>,
    /// Traversal end point.
    pub end: Point2<f64>,
}

/// The carrier of a planar profile edge.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ProfileKind2 {
    /// A straight segment between the edge end points.
    Line,
    /// A circular arc; `clockwise` is its traversal sense in the 2D frame.
    Arc {
        /// Circle center.
        center: Point2<f64>,
        /// Circle radius.
        radius: f64,
        /// Whether traversal from `start` to `end` runs clockwise.
        clockwise: bool,
    },
}

/// The analytic fillet arc built between two profile edges.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fillet2d {
    /// Fillet arc center.
    pub center: Point2<f64>,
    /// Fillet radius.
    pub radius: f64,
    /// Tangency point on the first edge.
    pub start: Point2<f64>,
    /// Tangency point on the second edge.
    pub end: Point2<f64>,
    /// Whether traversal from `start` to `end` runs clockwise.
    pub clockwise: bool,
}

/// The contacts of an analytic chamfer between two linear profile edges.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Chamfer2d {
    /// Contact point on the first edge.
    pub contact1: Point2<f64>,
    /// Contact point on the second edge.
    pub contact2: Point2<f64>,
}

/// Planar profile blend failures.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum ProfileBlendError {
    /// The two edge endpoints do not meet at a shared common point.
    #[error("the profile edges do not meet at a common point")]
    NoCommonPoint,
    /// A radius or distance is not finite and positive.
    #[error("the blend size must be finite and positive")]
    InvalidSize,
    /// The edge geometry cannot support the requested construction.
    #[error("degenerate profile geometry: {0}")]
    Degenerate(&'static str),
    /// The blend equations have no solution.
    #[error("the profile blend has no solution")]
    NoSolution,
    /// The blend would consume an entire edge or pass its far endpoint.
    #[error("the blend consumes more than the edge length")]
    EdgeTooShort,
    /// The chamfer expects two straight edges.
    #[error("the chamfer expects two linear edges")]
    NotLinear,
}

/// Builds the analytic fillet between two connected profile edges.
///
/// `edge1` ends at the common point and `edge2` starts at it. The result
/// tangency points lie between each common endpoint and that edge's far
/// endpoint; an edge consumed completely is rejected.
pub fn fillet_profile_2d(
    edge1: &ProfileEdge2,
    edge2: &ProfileEdge2,
    radius: f64,
) -> Result<Fillet2d, ProfileBlendError> {
    if !radius.is_finite() || radius <= LINEAR {
        return Err(ProfileBlendError::InvalidSize);
    }
    let little = 100.0 * LINEAR;
    match solve_fillet_once(edge1, edge2, radius) {
        Err(ProfileBlendError::EdgeTooShort) if radius > little + LINEAR => {
            match solve_fillet_once(edge1, edge2, radius - little) {
                Ok(result) => Ok(result),
                Err(_) => Err(ProfileBlendError::EdgeTooShort),
            }
        }
        result => result,
    }
}

/// Builds the analytic chamfer between two linear profile edges meeting at
/// a common point.
pub fn chamfer_profile_2d(
    edge1: &ProfileEdge2,
    edge2: &ProfileEdge2,
    distance1: f64,
    distance2: f64,
) -> Result<Chamfer2d, ProfileBlendError> {
    if !distance1.is_finite()
        || !distance2.is_finite()
        || distance1 <= LINEAR
        || distance2 <= LINEAR
    {
        return Err(ProfileBlendError::InvalidSize);
    }
    if !matches!(edge1.kind, ProfileKind2::Line) || !matches!(edge2.kind, ProfileKind2::Line) {
        return Err(ProfileBlendError::NotLinear);
    }
    let common = edge1.end;
    if (edge2.start - common).norm() > 10.0 * LINEAR {
        return Err(ProfileBlendError::NoCommonPoint);
    }
    let far1 = edge1.start - common;
    let far2 = edge2.end - common;
    let len1 = far1.norm();
    let len2 = far2.norm();
    if len1 <= LINEAR || len2 <= LINEAR {
        return Err(ProfileBlendError::Degenerate("zero-length edge"));
    }
    if distance1 > len1 - LINEAR || distance2 > len2 - LINEAR {
        return Err(ProfileBlendError::EdgeTooShort);
    }
    let dir1 = far1 / len1;
    let dir2 = far2 / len2;
    Ok(Chamfer2d {
        contact1: common + dir1 * distance1,
        contact2: common + dir2 * distance2,
    })
}

#[derive(Debug, Clone, Copy)]
struct LocalFillet {
    center: Vector2<f64>,
    start: Vector2<f64>,
    end: Vector2<f64>,
    clockwise: bool,
}

fn solve_fillet_once(
    edge1: &ProfileEdge2,
    edge2: &ProfileEdge2,
    radius: f64,
) -> Result<Fillet2d, ProfileBlendError> {
    let common = edge1.end;
    if (edge2.start - common).norm() > 10.0 * LINEAR {
        return Err(ProfileBlendError::NoCommonPoint);
    }
    if matches!(edge1.kind, ProfileKind2::Arc { .. }) && matches!(edge2.kind, ProfileKind2::Line) {
        let swapped_first = reverse_edge(edge2);
        let swapped_second = reverse_edge(edge1);
        let reversed = solve_fillet_once(&swapped_first, &swapped_second, radius)?;
        return Ok(Fillet2d {
            center: reversed.center,
            radius: reversed.radius,
            start: reversed.end,
            end: reversed.start,
            clockwise: !reversed.clockwise,
        });
    }

    let origin = vector_of(common);
    let p11 = vector_of(edge1.start) - origin;
    let p22 = vector_of(edge2.end) - origin;
    if p11.norm() <= LINEAR || p22.norm() <= LINEAR {
        return Err(ProfileBlendError::Degenerate("zero-length edge"));
    }

    let local = match (&edge1.kind, &edge2.kind) {
        (ProfileKind2::Line, ProfileKind2::Line) => solve_segment_segment(&p11, &p22, radius)?,
        (
            ProfileKind2::Line,
            ProfileKind2::Arc {
                center,
                radius: arc_radius,
                clockwise,
            },
        ) => {
            let center = vector_of(*center) - origin;
            solve_segment_arc(&p11, &center, *arc_radius, *clockwise, radius)?
        }
        (
            ProfileKind2::Arc {
                center: center1,
                radius: radius1,
                clockwise: cw1,
            },
            ProfileKind2::Arc {
                center: center2,
                radius: radius2,
                clockwise: cw2,
            },
        ) => {
            let c1 = vector_of(*center1) - origin;
            let c2 = vector_of(*center2) - origin;
            solve_arc_arc(&c1, *radius1, *cw1, &c2, *radius2, *cw2, radius)?
        }
        _ => return Err(ProfileBlendError::Degenerate("unexpected edge pair")),
    };

    let result = Fillet2d {
        center: point_of(local.center + origin),
        radius,
        start: point_of(local.start + origin),
        end: point_of(local.end + origin),
        clockwise: local.clockwise,
    };
    validate_edges(edge1, edge2, common, &result)?;
    Ok(result)
}

fn reverse_edge(edge: &ProfileEdge2) -> ProfileEdge2 {
    let kind = match edge.kind {
        ProfileKind2::Line => ProfileKind2::Line,
        ProfileKind2::Arc {
            center,
            radius,
            clockwise,
        } => ProfileKind2::Arc {
            center,
            radius,
            clockwise: !clockwise,
        },
    };
    ProfileEdge2 {
        kind,
        start: edge.end,
        end: edge.start,
    }
}

fn solve_segment_segment(
    p11: &Vector2<f64>,
    p22: &Vector2<f64>,
    radius: f64,
) -> Result<LocalFillet, ProfileBlendError> {
    let v1 = normalize(*p11).ok_or(ProfileBlendError::Degenerate("zero-length edge"))?;
    let v2 = normalize(*p22).ok_or(ProfileBlendError::Degenerate("zero-length edge"))?;
    let bisec = normalize(v1 + v2).ok_or(ProfileBlendError::NoSolution)?;
    let beta = signed_angle(v1, bisec);
    let sin_beta = sin(beta).abs();
    if sin_beta <= ANGULAR {
        return Err(ProfileBlendError::NoSolution);
    }
    let l = radius / sin_beta;
    let center = bisec * l;
    let shrink = (l * l - radius * radius).max(0.0).sqrt();
    Ok(LocalFillet {
        center,
        start: v1 * shrink,
        end: v2 * shrink,
        clockwise: beta > 0.0,
    })
}

fn solve_segment_arc(
    p11: &Vector2<f64>,
    center2: &Vector2<f64>,
    radius2: f64,
    cw2: bool,
    radius: f64,
) -> Result<LocalFillet, ProfileBlendError> {
    let v1 = normalize(*p11).ok_or(ProfileBlendError::Degenerate("zero-length edge"))?;
    let outward2 =
        normalize(-*center2).ok_or(ProfileBlendError::Degenerate("degenerate arc center"))?;
    let v2 = if cw2 {
        rotate_cw(outward2)
    } else {
        rotate_ccw(outward2)
    };
    let bisec = normalize(v1 + v2).ok_or(ProfileBlendError::NoSolution)?;
    let nearp = bisec * radius;
    let normal1 = rotate_ccw(v1);
    let side = if nearp.dot(&normal1) >= 0.0 {
        1.0
    } else {
        -1.0
    };
    let line_origin = normal1 * (side * radius);
    let line = Line2::try_new(point_of(line_origin), v1)
        .map_err(|_| ProfileBlendError::Degenerate("degenerate offset line"))?;

    let external = radius2 + radius;
    let near_circle_distance = ((nearp - *center2).norm() - external).abs();
    let offset_radius = if radius2 > radius && near_circle_distance > radius {
        radius2 - radius
    } else {
        external
    };
    let circle = Circle2::try_new(point_of(*center2), Vector2::x(), None, offset_radius)
        .map_err(|_| ProfileBlendError::Degenerate("degenerate offset circle"))?;

    let mut intersection = AnaIntersection::new();
    intersection.perform_lin_circ(&line, &circle);
    if !intersection.is_done() || intersection.nb_points() == 0 {
        return Err(ProfileBlendError::NoSolution);
    }
    let mut chosen: Option<(f64, Vector2<f64>)> = None;
    for i in 0..intersection.nb_points() {
        let p = vector_of(intersection.point(i).point);
        let distance = (bisec.x * p.y - bisec.y * p.x).abs();
        if chosen.is_none_or(|(best, _)| distance < best) {
            chosen = Some((distance, p));
        }
    }
    let center = chosen.ok_or(ProfileBlendError::NoSolution)?.1;

    let along = center.dot(&v1);
    if along < -LINEAR {
        return Err(ProfileBlendError::NoSolution);
    }
    let start = v1 * along.max(0.0);
    let d2 = center - *center2;
    let d2_len = d2.norm();
    if d2_len <= LINEAR {
        return Err(ProfileBlendError::NoSolution);
    }
    let end = *center2 + d2 * (radius2 / d2_len);
    let clockwise = signed_angle(v1, v2) > 0.0;
    Ok(LocalFillet {
        center,
        start,
        end,
        clockwise,
    })
}

fn solve_arc_arc(
    center1: &Vector2<f64>,
    radius1: f64,
    cw1: bool,
    center2: &Vector2<f64>,
    radius2: f64,
    cw2: bool,
    radius: f64,
) -> Result<LocalFillet, ProfileBlendError> {
    let outward1 =
        normalize(-*center1).ok_or(ProfileBlendError::Degenerate("degenerate arc center"))?;
    let outward2 =
        normalize(-*center2).ok_or(ProfileBlendError::Degenerate("degenerate arc center"))?;
    let v1 = if cw1 {
        rotate_ccw(outward1)
    } else {
        rotate_cw(outward1)
    };
    let v2 = if cw2 {
        rotate_cw(outward2)
    } else {
        rotate_ccw(outward2)
    };
    let bisec = normalize(v1 + v2).ok_or(ProfileBlendError::NoSolution)?;
    let nearp = bisec * radius;

    let external1 = radius1 + radius;
    let near1 = ((nearp - *center1).norm() - external1).abs();
    let offset1 = if radius1 > radius && near1 > radius {
        radius1 - radius
    } else {
        external1
    };
    let external2 = radius2 + radius;
    let near2 = ((nearp - *center2).norm() - external2).abs();
    let offset2 = if radius2 > radius && near2 > radius {
        radius2 - radius
    } else {
        external2
    };

    let circle1 = Circle2::try_new(point_of(*center1), Vector2::x(), None, offset1)
        .map_err(|_| ProfileBlendError::Degenerate("degenerate offset circle"))?;
    let circle2 = Circle2::try_new(point_of(*center2), Vector2::x(), None, offset2)
        .map_err(|_| ProfileBlendError::Degenerate("degenerate offset circle"))?;
    let mut intersection = AnaIntersection::new();
    intersection.perform_circ_circ(&circle1, &circle2);
    if !intersection.is_done() || intersection.nb_points() == 0 {
        return Err(ProfileBlendError::NoSolution);
    }
    let mut chosen: Option<(f64, Vector2<f64>)> = None;
    for i in 0..intersection.nb_points() {
        let p = vector_of(intersection.point(i).point);
        let distance = (p - nearp).norm_squared();
        if chosen.is_none_or(|(best, _)| distance < best) {
            chosen = Some((distance, p));
        }
    }
    let center = chosen.ok_or(ProfileBlendError::NoSolution)?.1;

    let angle = signed_angle(v1, v2);
    let clockwise = if angle.abs() < ANGULAR {
        signed_angle(*center1 - center, *center2 - center) < 0.0
    } else {
        angle > 0.0
    };

    let d1 = center - *center1;
    let d1_len = d1.norm();
    if d1_len <= LINEAR {
        return Err(ProfileBlendError::NoSolution);
    }
    let start = *center1 + d1 * (radius1 / d1_len);
    let d2 = center - *center2;
    let d2_len = d2.norm();
    if d2_len <= LINEAR {
        return Err(ProfileBlendError::NoSolution);
    }
    let end = *center2 + d2 * (radius2 / d2_len);
    Ok(LocalFillet {
        center,
        start,
        end,
        clockwise,
    })
}

fn validate_edges(
    edge1: &ProfileEdge2,
    edge2: &ProfileEdge2,
    common: Point2<f64>,
    result: &Fillet2d,
) -> Result<(), ProfileBlendError> {
    validate_leg(edge1, common, result.start, true)?;
    validate_leg(edge2, common, result.end, false)
}

fn validate_leg(
    edge: &ProfileEdge2,
    common: Point2<f64>,
    tangent: Point2<f64>,
    first_leg: bool,
) -> Result<(), ProfileBlendError> {
    let tol = 1.0e-9;
    match edge.kind {
        ProfileKind2::Line => {
            let far = if first_leg { edge.start } else { edge.end };
            let far_vec = far - common;
            let total = far_vec.norm();
            if total <= LINEAR {
                return Err(ProfileBlendError::Degenerate("zero-length edge"));
            }
            let dir = far_vec / total;
            let rel = tangent - common;
            let along = rel.dot(&dir);
            let perpendicular = (rel - dir * along).norm();
            if along < -LINEAR {
                return Err(ProfileBlendError::NoSolution);
            }
            if perpendicular > 1.0e-5 * total.max(1.0) {
                return Err(ProfileBlendError::Degenerate("tangent leaves the segment"));
            }
            if along > total - tol {
                return Err(ProfileBlendError::EdgeTooShort);
            }
            Ok(())
        }
        ProfileKind2::Arc {
            center,
            radius: _,
            clockwise,
        } => {
            let total = directed_sweep(center, edge.start, edge.end, clockwise)?;
            if total <= ANGULAR {
                return Err(ProfileBlendError::Degenerate("zero-sweep arc"));
            }
            let consumed = if first_leg {
                directed_sweep(center, tangent, edge.end, clockwise)?
            } else {
                directed_sweep(center, edge.start, tangent, clockwise)?
            };
            if consumed > total + tol {
                return Err(ProfileBlendError::EdgeTooShort);
            }
            if total - consumed <= tol {
                return Err(ProfileBlendError::EdgeTooShort);
            }
            Ok(())
        }
    }
}

fn directed_sweep(
    center: Point2<f64>,
    from: Point2<f64>,
    to: Point2<f64>,
    clockwise: bool,
) -> Result<f64, ProfileBlendError> {
    let a = from - center;
    let b = to - center;
    if a.norm() <= LINEAR || b.norm() <= LINEAR {
        return Err(ProfileBlendError::Degenerate("zero radial vector"));
    }
    let mut sweep = atan2(a.x * b.y - a.y * b.x, a.dot(&b));
    if clockwise {
        sweep = -sweep;
    }
    if sweep < -ANGULAR {
        sweep += TAU;
    } else if sweep < 0.0 {
        sweep = 0.0;
    }
    Ok(sweep)
}

fn normalize(v: Vector2<f64>) -> Option<Vector2<f64>> {
    let n = v.norm();
    if n.is_finite() && n > ANGULAR {
        Some(v / n)
    } else {
        None
    }
}

fn rotate_ccw(v: Vector2<f64>) -> Vector2<f64> {
    Vector2::new(-v.y, v.x)
}

fn rotate_cw(v: Vector2<f64>) -> Vector2<f64> {
    Vector2::new(v.y, -v.x)
}

fn signed_angle(from: Vector2<f64>, to: Vector2<f64>) -> f64 {
    atan2(from.x * to.y - from.y * to.x, from.dot(&to))
}

fn point_of(v: Vector2<f64>) -> Point2<f64> {
    Point2::new(v.x, v.y)
}

fn vector_of(p: Point2<f64>) -> Vector2<f64> {
    Vector2::new(p.x, p.y)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    fn line(start: (f64, f64), end: (f64, f64)) -> ProfileEdge2 {
        ProfileEdge2 {
            kind: ProfileKind2::Line,
            start: Point2::new(start.0, start.1),
            end: Point2::new(end.0, end.1),
        }
    }

    fn arc(
        center: (f64, f64),
        radius: f64,
        clockwise: bool,
        start: (f64, f64),
        end: (f64, f64),
    ) -> ProfileEdge2 {
        ProfileEdge2 {
            kind: ProfileKind2::Arc {
                center: Point2::new(center.0, center.1),
                radius,
                clockwise,
            },
            start: Point2::new(start.0, start.1),
            end: Point2::new(end.0, end.1),
        }
    }

    fn close(a: Point2<f64>, b: (f64, f64)) -> bool {
        (a.x - b.0).abs() < 1.0e-9 && (a.y - b.1).abs() < 1.0e-9
    }

    #[test]
    fn perpendicular_segments_produce_a_quarter_circle() {
        let first = line((100.0, 0.0), (0.0, 0.0));
        let second = line((0.0, 0.0), (0.0, 100.0));
        let fillet = fillet_profile_2d(&first, &second, 10.0).unwrap();
        assert!(close(fillet.center, (10.0, 10.0)));
        assert!(close(fillet.start, (10.0, 0.0)));
        assert!(close(fillet.end, (0.0, 10.0)));
        assert!(fillet.clockwise);
        assert_eq!(fillet.radius, 10.0);
    }

    #[test]
    fn segment_and_arc_match_the_reference_circle_center() {
        let first = line((200.0, 0.0), (100.0, 0.0));
        let second = arc((50.0, 0.0), 50.0, false, (100.0, 0.0), (0.0, 0.0));
        let fillet = fillet_profile_2d(&first, &second, 10.0).unwrap();
        let center_x = 50.0 + 3500.0_f64.sqrt();
        assert!(close(fillet.center, (center_x, 10.0)));
        assert!(close(fillet.start, (center_x, 0.0)));
        let expected_end = (50.0 + 50.0 / 60.0 * (center_x - 50.0), 50.0 / 60.0 * 10.0);
        assert!(close(fillet.end, expected_end));
        assert!(fillet.clockwise);
    }

    #[test]
    fn two_equal_semicircles_produce_the_symmetric_fillet() {
        let first = arc((150.0, 0.0), 50.0, false, (200.0, 0.0), (100.0, 0.0));
        let second = arc((50.0, 0.0), 50.0, false, (100.0, 0.0), (0.0, 0.0));
        let fillet = fillet_profile_2d(&first, &second, 10.0).unwrap();
        let height = 1100.0_f64.sqrt();
        assert!(close(fillet.center, (100.0, height)));
        assert!(close(
            fillet.start,
            (150.0 - 50.0 / 60.0 * 50.0, 50.0 / 60.0 * height)
        ));
        assert!(close(
            fillet.end,
            (50.0 + 50.0 / 60.0 * 50.0, 50.0 / 60.0 * height)
        ));
        assert!(fillet.clockwise);
    }

    #[test]
    fn arc_and_segment_reverse_the_swapped_solution() {
        let first = arc((50.0, 0.0), 50.0, false, (100.0, 0.0), (0.0, 0.0));
        let second = line((0.0, 0.0), (-100.0, 0.0));
        let fillet = fillet_profile_2d(&first, &second, 10.0).unwrap();
        let center_x = 50.0 - 3500.0_f64.sqrt();
        assert!(close(fillet.center, (center_x, 10.0)));
        assert!(close(
            fillet.start,
            (50.0 - 50.0 / 60.0 * 3500.0_f64.sqrt(), 50.0 / 60.0 * 10.0)
        ));
        assert!(close(fillet.end, (center_x, 0.0)));
        assert!(fillet.clockwise);
    }

    #[test]
    fn chamfer_contacts_follow_the_requested_lengths() {
        let first = line((100.0, 0.0), (0.0, 0.0));
        let second = line((0.0, 0.0), (0.0, 100.0));
        let chamfer = chamfer_profile_2d(&first, &second, 10.0, 20.0).unwrap();
        assert!(close(chamfer.contact1, (10.0, 0.0)));
        assert!(close(chamfer.contact2, (0.0, 20.0)));
        assert!(matches!(
            chamfer_profile_2d(&first, &second, 100.0, 20.0),
            Err(ProfileBlendError::EdgeTooShort)
        ));
    }

    #[test]
    fn oversized_fillet_is_rejected() {
        let first = line((100.0, 0.0), (0.0, 0.0));
        let second = line((0.0, 0.0), (0.0, 100.0));
        assert!(matches!(
            fillet_profile_2d(&first, &second, 200.0),
            Err(ProfileBlendError::EdgeTooShort)
        ));
    }
}
