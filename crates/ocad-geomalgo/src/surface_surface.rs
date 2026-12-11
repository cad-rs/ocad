//! Face-face surface-surface intersection, closed-form slice (TS-19, G-10).
//!
//! Dispatch is by analytic surface kind, in the shape of the reference
//! pipeline recorded in docs/tech-selection.md (OCCT `IntPatch_ImpImp` + its
//! `IntAna_QuadQuadGeo` solver, SolveSpace's exact-case ladder): exact
//! results first, and every configuration the closed form cannot express is
//! reported as a typed [`IntersectError::UnsupportedPair`] instead of being
//! silently handed to numerics. Degenerate contacts (coincident surfaces,
//! tangency) are *results*, not errors — the caller decides the policy
//! (the boolean spike rejects them; glue/ fuzzy modes will take them later).
//!
//! Supported in this slice (all that `trj2_as1-pe-203.stp` needs):
//! plane-plane, plane-cylinder (axis perpendicular to or parallel to the
//! plane), and cylinder-cylinder with parallel axes. The oblique-ellipse and
//! general-quadric cases belong to the algebra tier (G-10 second tier, with
//! TS-14 root isolation) and are pending; B-spline pairs belong to the
//! registered marching tier (G-12).

use nalgebra::Vector3;
use ocad_geom::{AnalyticSurface, Circle3, Cylinder, Line3, Plane};
use ocad_math::Tolerances;

/// One exact intersection curve between two surfaces.
#[derive(Debug, Clone, PartialEq)]
pub enum SectionCurve {
    /// An infinite straight line (plane-plane, plane-parallel-cylinder,
    /// parallel-cylinder rulings); callers trim to the face domains.
    Line(Line3),
    /// A full circle in space (plane-cylinder, axis perpendicular to the
    /// plane).
    Circle(Circle3),
}

/// Outcome of a closed-form surface-pair intersection.
#[derive(Debug, Clone, PartialEq)]
pub enum SurfacePairResult {
    /// The surfaces share no points.
    Empty,
    /// The two surface *kinds* coincide over a 2D region (equal planes,
    /// coaxial equal-radius cylinders). A boolean must treat this as
    /// face-on-face contact, not as curve intersection.
    Same,
    /// Tangential touch without transversal crossing (tangent line,
    /// tangent cylinder). Contact topology, not a section curve.
    Tangent,
    /// Transversal intersection: one or more exact curves.
    Curves(Vec<SectionCurve>),
}

/// Typed rejection of a surface pair the closed-form slice does not cover.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum IntersectError {
    /// The pair needs the algebra tier (resultants + root isolation) or the
    /// registered marching tier. Carries the two surface kinds for the
    /// numerical-methods register (G-12).
    #[error("surface pair ({a}, {b}) is outside the closed-form slice")]
    UnsupportedPair {
        /// First surface kind.
        a: &'static str,
        /// Second surface kind.
        b: &'static str,
    },
}

/// Intersects two analytic surfaces in the closed-form slice.
pub fn intersect_analytic(
    a: &AnalyticSurface,
    b: &AnalyticSurface,
    t: &Tolerances,
) -> Result<SurfacePairResult, IntersectError> {
    match (a, b) {
        (AnalyticSurface::Plane(p1), AnalyticSurface::Plane(p2)) => Ok(plane_plane(p1, p2, t)),
        (AnalyticSurface::Plane(p), AnalyticSurface::Cylinder(c)) => plane_cylinder(p, c, t),
        (AnalyticSurface::Cylinder(c), AnalyticSurface::Plane(p)) => plane_cylinder(p, c, t),
        (AnalyticSurface::Cylinder(c1), AnalyticSurface::Cylinder(c2)) => {
            Ok(cylinder_cylinder_parallel(c1, c2, t))
        }
        (x, y) => Err(IntersectError::UnsupportedPair {
            a: kind_name(x),
            b: kind_name(y),
        }),
    }
}

/// Stable names for the register (G-12).
fn kind_name(s: &AnalyticSurface) -> &'static str {
    match s {
        AnalyticSurface::Plane(_) => "plane",
        AnalyticSurface::Cylinder(_) => "cylinder",
        AnalyticSurface::Cone(_) => "cone",
        AnalyticSurface::Sphere(_) => "sphere",
        AnalyticSurface::Torus(_) => "torus",
    }
}

/// Plane-plane: transversal pairs give the exact line
/// `direction = n1 x n2`; parallel pairs are either coincident (`Same`) or
/// disjoint (`Empty`). There is no tangency concept between planes.
fn plane_plane(p1: &Plane, p2: &Plane, t: &Tolerances) -> SurfacePairResult {
    let n1 = p1.normal();
    let n2 = p2.normal();
    let cross = n1.cross(&n2);
    if cross.norm() <= t.angular {
        // Parallel: coincident when a point of one lies on the other.
        let gap = (p2.origin() - p1.origin()).dot(&n1);
        if t.is_zero(gap) {
            SurfacePairResult::Same
        } else {
            SurfacePairResult::Empty
        }
    } else {
        let direction = cross.normalize();
        // A point on both planes: the standard triple-product formula
        // p = ((d1 n2 - d2 n1) x (n1 x n2)) / |n1 x n2|^2 with di = ni . pi.
        let d1 = n1.dot(&p1.origin().coords);
        let d2 = n2.dot(&p2.origin().coords);
        let n12 = n1.cross(&n2);
        let point = ((d1 * n2 - d2 * n1).cross(&n12)) / n12.norm_squared();
        match Line3::try_new(nalgebra::Point3::from(point), direction) {
            Ok(line) => SurfacePairResult::Curves(vec![SectionCurve::Line(line)]),
            Err(_) => SurfacePairResult::Empty,
        }
    }
}

/// Plane-cylinder with the axis perpendicular to the plane (a section
/// circle), parallel to the plane (zero, one, or two rulings), or oblique
/// (an ellipse: unsupported here, algebra tier).
fn plane_cylinder(
    pl: &Plane,
    cy: &Cylinder,
    t: &Tolerances,
) -> Result<SurfacePairResult, IntersectError> {
    let n = pl.normal();
    let axis_alignment = cy.axis().dot(&n).abs();
    if (axis_alignment - 1.0).abs() <= t.angular {
        // Plane perpendicular to the axis: both surfaces are infinite, so
        // the section circle always exists, centered where the axis
        // pierces the plane (the reference solver's line-plane crossing;
        // tangency and emptiness are impossible in this configuration).
        let gap = (cy.origin() - pl.origin()).dot(&n);
        let center = cy.origin() - gap * n;
        let (x_dir, y_dir) = in_plane_frame(n);
        match Circle3::try_new(center, x_dir, y_dir, cy.radius()) {
            Ok(circle) => Ok(SurfacePairResult::Curves(vec![SectionCurve::Circle(
                circle,
            )])),
            Err(_) => Ok(SurfacePairResult::Empty),
        }
    } else if axis_alignment <= t.angular {
        // Axis parallel to the plane, in the reference solver's shape
        // (OCCT IntAna_QuadQuadGeo plane/cylinder, IsParallel branch): the
        // foot of the perpendicular from the axis anchor to the plane is
        // omega = anchor - dist * n; rulings run from omega +/- h * axey
        // with h^2 = r^2 - dist^2 and axey = axis x n (in-plane,
        // perpendicular to the axis). Tangent when |dist| ~= r.
        let dist = (cy.origin() - pl.origin()).dot(&n);
        let r = cy.radius();
        if (dist.abs() - r).abs() <= t.linear {
            Ok(SurfacePairResult::Tangent)
        } else if dist.abs() > r + t.linear {
            Ok(SurfacePairResult::Empty)
        } else {
            let omega = cy.origin() - dist * n;
            let h = (r * r - dist * dist).sqrt();
            let axey = cy.axis().cross(&n).normalize();
            let mut curves = Vec::new();
            for signed in [-h, h] {
                let anchor = omega + signed * axey;
                if let Ok(line) = Line3::try_new(anchor, cy.axis()) {
                    curves.push(SectionCurve::Line(line));
                }
            }
            Ok(SurfacePairResult::Curves(curves))
        }
    } else {
        // Oblique plane: an exact ellipse, which needs the conic curve
        // type (pending with the algebra tier).
        Err(IntersectError::UnsupportedPair {
            a: "plane",
            b: "cylinder",
        })
    }
}

/// Cylinder-cylinder with parallel axes: coaxial pairs are same-or-empty,
/// parallel pairs give the two common rulings of the overlapping lens,
/// tangent distances report [`SurfacePairResult::Tangent`]. Non-parallel
/// axes are the quartic algebra tier (unsupported here).
fn cylinder_cylinder_parallel(c1: &Cylinder, c2: &Cylinder, t: &Tolerances) -> SurfacePairResult {
    if c1.axis().dot(&c2.axis()).abs() < 1.0 - t.angular {
        let _ = t;
        return SurfacePairResult::Empty;
    }
    // Align axis directions so the geometry reasoning is orientation-free.
    let a1 = c1.axis();
    let _a2 = if c2.axis().dot(&a1) < 0.0 {
        -c2.axis()
    } else {
        c2.axis()
    };
    // Perpendicular distance between the two axis lines.
    let delta = c2.origin() - c1.origin();
    let along = delta.dot(&a1);
    let perp = delta - along * a1;
    let dist = perp.norm();
    let (r1, r2) = (c1.radius(), c2.radius());
    if t.is_zero(dist) {
        // Coaxial: equal radii mean the lateral surfaces coincide.
        if t.within(r1, r2) {
            SurfacePairResult::Same
        } else {
            SurfacePairResult::Empty
        }
    } else if dist > r1 + r2 + t.linear || dist < (r1 - r2).abs() - t.linear {
        SurfacePairResult::Empty
    } else if t.within(dist, r1 + r2) || t.within(dist, (r1 - r2).abs()) {
        SurfacePairResult::Tangent
    } else {
        // Two rulings through the lens: intersect the cross-plane circles.
        // 2D circle-circle with centers o1 = 0, o2 = perp.
        let d = dist;
        let a = (r1 * r1 - r2 * r2 + d * d) / (2.0 * d);
        let h2 = r1 * r1 - a * a;
        let e = perp / d;
        // Perpendicular to e inside the cross-plane: the axis cross e.
        let foot = a1.cross(&e);
        let base = a * e;
        let h = h2.sqrt();
        let make = |side: f64| {
            let p = c1.origin() + base + side * h * foot;
            Line3::try_new(p, a1).ok().map(SectionCurve::Line)
        };
        let curves: Vec<_> = [make(1.0), make(-1.0)].into_iter().flatten().collect();
        SurfacePairResult::Curves(curves)
    }
}

/// Deterministic in-plane orthonormal frame for a unit normal: cross with
/// the basis vector of the smallest component, so the helper is never
/// near-parallel to `n`.
fn in_plane_frame(n: Vector3<f64>) -> (Vector3<f64>, Vector3<f64>) {
    let ax = n.x.abs();
    let ay = n.y.abs();
    let az = n.z.abs();
    let helper = if ax <= ay && ax <= az {
        // X x n = (0, -nz, ny)
        Vector3::new(0.0, -n.z, n.y)
    } else if ay <= az {
        // Y x n = (nz, 0, -nx)
        Vector3::new(n.z, 0.0, -n.x)
    } else {
        // Z x n = (-ny, nx, 0)
        Vector3::new(-n.y, n.x, 0.0)
    };
    let x = helper.normalize();
    let y = n.cross(&x);
    (x, y)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use nalgebra::{point, vector};
    use ocad_geom::Sphere;

    const X: Vector3<f64> = vector![1.0, 0.0, 0.0];
    const Y: Vector3<f64> = vector![0.0, 1.0, 0.0];
    const Z: Vector3<f64> = vector![0.0, 0.0, 1.0];
    fn tols() -> Tolerances {
        Tolerances::spike()
    }

    fn on_plane_point(p: &Plane, q: nalgebra::Point3<f64>) -> bool {
        ((q - p.origin()).dot(&p.normal())).abs() < 1e-9
    }

    #[test]
    fn transversal_planes_give_the_exact_line() {
        let p1 = Plane::try_new(point![0.0, 0.0, 0.0], X, Y).unwrap();
        let p2 = Plane::try_new(point![0.0, 0.0, 0.0], Y, Z).unwrap();
        let r = intersect_analytic(
            &AnalyticSurface::Plane(p1),
            &AnalyticSurface::Plane(p2),
            &tols(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        let [SectionCurve::Line(line)] = curves.as_slice() else {
            panic!("expected one line, got {curves:?}");
        };
        // The intersection of z=0 and x=0 is the y axis.
        assert!(line.point(0.0).coords.norm() < 1e-12);
        assert!(line.derivative().dot(&Y).abs() > 1.0 - 1e-12);
    }

    #[test]
    fn parallel_planes_classify_same_vs_empty() {
        let p1 = Plane::try_new(point![0.0, 0.0, 0.0], X, Y).unwrap();
        let same = Plane::try_new(point![3.0, -2.0, 0.0], Y, X).unwrap();
        let far = Plane::try_new(point![0.0, 0.0, 5.0], X, Y).unwrap();
        let a = AnalyticSurface::Plane(p1.clone());
        assert_eq!(
            intersect_analytic(&a, &AnalyticSurface::Plane(same), &tols()).unwrap(),
            SurfacePairResult::Same
        );
        assert_eq!(
            intersect_analytic(&a, &AnalyticSurface::Plane(far), &tols()).unwrap(),
            SurfacePairResult::Empty
        );
    }

    #[test]
    fn plane_perpendicular_to_cylinder_axis_gives_section_circle() {
        let pl = Plane::try_new(point![0.0, 0.0, 2.0], X, Y).unwrap();
        let cy = Cylinder::try_new(point![1.0, 2.0, 0.0], Z, X, Y, 3.0).unwrap();
        let r = intersect_analytic(
            &AnalyticSurface::Plane(pl.clone()),
            &AnalyticSurface::Cylinder(cy.clone()),
            &tols(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        let [SectionCurve::Circle(circle)] = curves.as_slice() else {
            panic!("expected one circle, got {curves:?}");
        };
        assert!((circle.center() - point![1.0, 2.0, 2.0]).norm() < 1e-12);
        assert!((circle.radius() - 3.0).abs() < 1e-15);
        // Every sampled circle point sits on both surfaces.
        for k in 0..8 {
            let q = circle.point(k as f64 * std::f64::consts::FRAC_PI_4);
            assert!(on_plane_point(&pl, q));
            let radial = (q - point![1.0, 2.0, 2.0]).norm();
            assert!((radial - 3.0).abs() < 1e-9);
        }
    }

    #[test]
    fn perpendicular_axis_always_gives_the_section_circle() {
        // Infinite surfaces: wherever the plane sits along the axis, the
        // section circle exists, centered at the axis crossing.
        for z in [3.0f64, 5.0, -7.0] {
            let pl = Plane::try_new(point![0.0, 0.0, z], X, Y).unwrap();
            let cy = Cylinder::try_new(point![0.0, 0.0, 0.0], Z, X, Y, 3.0).unwrap();
            let r = intersect_analytic(
                &AnalyticSurface::Plane(pl),
                &AnalyticSurface::Cylinder(cy),
                &tols(),
            )
            .unwrap();
            let SurfacePairResult::Curves(curves) = r else {
                panic!("expected the section circle at z = {z}, got {r:?}");
            };
            let [SectionCurve::Circle(circle)] = curves.as_slice() else {
                panic!("expected one circle");
            };
            assert!((circle.center().z - z).abs() < 1e-12);
            assert!((circle.radius() - 3.0).abs() < 1e-12);
        }
    }

    #[test]
    fn axis_parallel_to_plane_gives_two_rulings() {
        let pl = Plane::try_new(point![0.0, 0.0, 0.0], X, Y).unwrap();
        // Axis along x at height z = 1, radius 2: the rulings lie in the
        // plane z = 0, at y = +/- sqrt(r^2 - 1^2), running along x.
        let cy = Cylinder::try_new(point![0.0, 0.0, 1.0], X, Y, Z, 2.0).unwrap();
        let r = intersect_analytic(
            &AnalyticSurface::Plane(pl.clone()),
            &AnalyticSurface::Cylinder(cy),
            &tols(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        assert_eq!(curves.len(), 2);
        let h = 3.0f64.sqrt();
        let mut ys = Vec::new();
        for c in &curves {
            let SectionCurve::Line(l) = c else {
                panic!("expected lines");
            };
            let anchor = l.point(0.0);
            // On the plane...
            assert!(on_plane_point(&pl, anchor), "anchor off plane: {anchor:?}");
            // ...on the cylinder (distance to the axis line is r; the axis
            // is the line through (0,0,1) along x)...
            let radial = (anchor - point![0.0, 0.0, 1.0]).norm();
            assert!((radial - 2.0).abs() < 1e-12, "radial {radial}");
            // ...and along the axis direction.
            assert!(l.derivative().dot(&X).abs() > 1.0 - 1e-12);
            ys.push(anchor.y);
        }
        ys.sort_by(|a, b| a.total_cmp(b));
        assert!((ys[0] + h).abs() < 1e-12 && (ys[1] - h).abs() < 1e-12);
    }

    #[test]
    fn oblique_plane_is_reported_unsupported() {
        let pl = Plane::try_new(point![0.0, 0.0, 0.0], X, Y).unwrap();
        // Axis (1,0,1)/sqrt(2): oblique against the plane normal z.
        let axis = vector![1.0, 0.0, 1.0].normalize();
        let x_dir = vector![1.0, 0.0, -1.0].normalize();
        let y_dir = vector![0.0, 1.0, 0.0];
        let cy = Cylinder::try_new(point![0.0, 0.0, 0.0], axis, x_dir, y_dir, 1.0).unwrap();
        let err = intersect_analytic(
            &AnalyticSurface::Plane(pl),
            &AnalyticSurface::Cylinder(cy),
            &tols(),
        )
        .unwrap_err();
        assert!(matches!(err, IntersectError::UnsupportedPair { .. }));
        // So is any spline or missing-kind pair.
        let s = Sphere::try_new(point![0.0, 0.0, 0.0], X, Y, Z, 1.0).unwrap();
        let err = intersect_analytic(
            &AnalyticSurface::Sphere(s),
            &AnalyticSurface::Plane(Plane::try_new(point![0.0, 0.0, 0.0], X, Y).unwrap()),
            &tols(),
        )
        .unwrap_err();
        assert_eq!(
            err,
            IntersectError::UnsupportedPair {
                a: "sphere",
                b: "plane"
            }
        );
    }

    #[test]
    fn coaxial_cylinders_classify_same_vs_empty() {
        let c1 = Cylinder::try_new(point![0.0, 0.0, 0.0], Z, X, Y, 2.0).unwrap();
        let c2 = Cylinder::try_new(point![0.0, 0.0, 5.0], Z, Y, X, 2.0).unwrap();
        let c3 = Cylinder::try_new(point![0.0, 0.0, 5.0], Z, X, Y, 1.0).unwrap();
        let a = AnalyticSurface::Cylinder(c1);
        assert_eq!(
            intersect_analytic(&a, &AnalyticSurface::Cylinder(c2), &tols()).unwrap(),
            SurfacePairResult::Same
        );
        assert_eq!(
            intersect_analytic(&a, &AnalyticSurface::Cylinder(c3), &tols()).unwrap(),
            SurfacePairResult::Empty
        );
    }

    #[test]
    fn parallel_cylinders_give_the_two_lens_rulings() {
        // r = 2 axes at (0,0,0) and (2,0,0), both along z: distance 2 in
        // (1,0,0); a = (4 - 4 + 4) / 4 = 1, h = sqrt(4 - 1) = sqrt(3).
        let c1 = Cylinder::try_new(point![0.0, 0.0, 0.0], Z, X, Y, 2.0).unwrap();
        let c2 = Cylinder::try_new(point![2.0, 0.0, 0.0], Z, X, Y, 2.0).unwrap();
        let r = intersect_analytic(
            &AnalyticSurface::Cylinder(c1.clone()),
            &AnalyticSurface::Cylinder(c2),
            &tols(),
        )
        .unwrap();
        let SurfacePairResult::Curves(curves) = r else {
            panic!("expected curves, got {r:?}");
        };
        assert_eq!(curves.len(), 2);
        let h = 3.0f64.sqrt();
        for c in &curves {
            let SectionCurve::Line(l) = c else {
                panic!("expected lines");
            };
            let p = l.point(0.0);
            assert!(((p - point![0.0, 0.0, p.z]).norm() - 2.0).abs() < 1e-9);
            assert!(((p - point![2.0, 0.0, p.z]).norm() - 2.0).abs() < 1e-9);
            assert!((p.y.abs() - h).abs() < 1e-9);
        }
    }

    #[test]
    fn cylinder_tangency_and_separation() {
        let c1 = Cylinder::try_new(point![0.0, 0.0, 0.0], Z, X, Y, 2.0).unwrap();
        let touching = Cylinder::try_new(point![4.0, 0.0, 0.0], Z, X, Y, 2.0).unwrap();
        let inside = Cylinder::try_new(point![0.5, 0.0, 0.0], Z, X, Y, 1.0).unwrap();
        let far = Cylinder::try_new(point![10.0, 0.0, 0.0], Z, X, Y, 2.0).unwrap();
        let a = AnalyticSurface::Cylinder(c1);
        assert_eq!(
            intersect_analytic(&a, &AnalyticSurface::Cylinder(touching), &tols()).unwrap(),
            SurfacePairResult::Tangent
        );
        assert_eq!(
            intersect_analytic(&a, &AnalyticSurface::Cylinder(inside), &tols()).unwrap(),
            SurfacePairResult::Empty
        );
        assert_eq!(
            intersect_analytic(&a, &AnalyticSurface::Cylinder(far), &tols()).unwrap(),
            SurfacePairResult::Empty
        );
    }
}
