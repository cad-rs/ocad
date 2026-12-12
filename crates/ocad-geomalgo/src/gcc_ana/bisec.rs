//! The GccAna bisector families (`GccAna_*Bisec.cxx`): the loci of centers
//! equidistant — in the tangency sense — from a pair of arguments. A locus is
//! a line (line/line, point/point), a parabola (line/point, circle/line), an
//! ellipse or hyperbola (circle/circle, circle/point), or a circle
//! (degenerate cases); OCCT carries them as `GccInt_Bisec` subtypes, ocad as
//! the [`Bisec`] enum.
//!
//! OCCT constructs every member unconditionally, and a few corners (the
//! interior hyperbola of two nested unequal circles) carry NaN axes there.
//! The ocad `Curve2` constructors reject non-finite input, so a member that
//! cannot be built is simply skipped — it never reaches the intersection
//! stage, which is the same corpus behavior without the NaN flow
//! (docs/tech-selection.md §11).

use nalgebra::{Point2, Vector2};
use ocad_geom::{Circle2, Ellipse2, Hyperbola2, Line2, Parabola2};

use super::int_ana2d::{CONFUSION, RESOLUTION};

/// The `GccInt_Bisec` carrier (GccInt_IType.hxx: Lin/Cir/Ell/Par/Hpr).
#[derive(Debug, Clone)]
pub enum Bisec {
    /// A line locus.
    Line(Line2),
    /// A circle locus.
    Circle(Circle2),
    /// An ellipse locus.
    Ellipse(Ellipse2),
    /// A parabola locus.
    Parabola(Parabola2),
    /// A hyperbola locus (one branch per member).
    Hyperbola(Hyperbola2),
}

/// The bisector of two lines (`GccAna_Lin2dBisec.cxx` L39-L123): the first
/// solution is the interior bisector (direction sum), the second the
/// exterior one (direction difference, reversed for a non-negative directed
/// angle Lin1 -> Lin2).
pub fn lin_lin_bisec(lin1: &Line2, lin2: &Line2) -> Vec<Line2> {
    let mut out = Vec::new();
    let mut intp = super::int_ana2d::AnaIntersection::new();
    intp.perform_lin_lin(lin1, lin2);
    if !intp.is_done() {
        return out;
    }
    let d1 = lin1.derivative();
    let d2 = lin2.derivative();
    if intp.parallel_elements() {
        if intp.identical_elements() {
            out.push(lin1.clone());
        } else {
            // Midline between the parallels; the SIGNED distance avoids the
            // `gp_Lin2d::Distance` concurrence trap (OCCT L66-L85).
            let w = lin1.origin() - lin2.origin();
            let mut dist = ((d2.x * w.y - d2.y * w.x).abs()) / 2.0;
            let cross = Vector2::new(-d2.y, d2.x).dot(&w);
            if cross < 0.0 {
                dist = -dist;
            }
            if let Ok(line) =
                Line2::try_new(lin2.origin() + Vector2::new(-d2.y * dist, d2.x * dist), d2)
            {
                out.push(line);
            }
        }
        return out;
    }
    for i in 0..intp.nb_points() {
        let p = intp.point(i).point;
        // OCCT L93-L103: the interior bisector first, the exterior second.
        // OCCT L104-L107: the exterior bisector reverses when the directed
        // angle Lin1 -> Lin2 is non-negative (cross >= 0).
        let cross = d1.x * d2.y - d1.y * d2.x;
        let exterior_dir = if cross >= 0.0 { -(d1 - d2) } else { d1 - d2 };
        if let Ok(line) = Line2::try_new(p, d1 + d2) {
            out.push(line);
        }
        if let Ok(line) = Line2::try_new(p, exterior_dir) {
            out.push(line);
        }
    }
    out
}

/// The bisector of a line and a point (`GccAna_LinPnt2dBisec.cxx` L32-L72):
/// one parabola with focus at the point, or the normal when the point is on
/// the line. `None` only when the normal direction is degenerate, which the
/// caller's non-degenerate line excludes.
#[must_use]
pub fn lin_pnt_bisec(line: &Line2, point: Point2<f64>) -> Option<Bisec> {
    let d = line.derivative();
    let o = line.origin();
    let w = point - o;
    let dist = (w - d.dot(&w) * d).norm();
    if dist > 1.0e-10 {
        // The side of the line the point is on orients the parabola axis.
        let side = -d.y * (point.x - o.x) + d.x * (point.y - o.y);
        let focal = dist / 2.0;
        let (vertex, axis) = if side > 0.0 {
            (
                point - (dist / 2.0) * Vector2::new(-d.y, d.x),
                Vector2::new(-d.y, d.x),
            )
        } else {
            (
                point + (dist / 2.0) * Vector2::new(-d.y, d.x),
                Vector2::new(d.y, -d.x),
            )
        };
        Parabola2::try_new(vertex, axis, focal)
            .ok()
            .map(Bisec::Parabola)
    } else {
        Line2::try_new(point, Vector2::new(-d.y, d.x))
            .ok()
            .map(Bisec::Line)
    }
}

/// The bisector family of a circle and a line (`GccAna_CircLin2dBisec.cxx`
/// L65-L148): always two solutions — two parabolas, the first replaced by
/// the center normal when the line is tangent to the circle.
pub fn circ_lin_bisec(circle: &Circle2, line: &Line2) -> Vec<Bisec> {
    let mut out = Vec::new();
    let d = line.derivative();
    let o = line.origin();
    let c = circle.center();
    let r1 = circle.radius();
    let w = c - o;
    let dist = (w - d.dot(&w) * d).norm();
    for index in 0..2usize {
        let first = index == 0;
        if (dist - r1).abs() <= RESOLUTION && first {
            // Tangent line: the bisector is the normal through the center
            // (OCCT L87-L93).
            if let Ok(l) = Line2::try_new(c, Vector2::new(-d.y, d.x)) {
                out.push(Bisec::Line(l));
            }
            continue;
        }
        let side = if -d.y * w.x + d.x * w.y > 0.0 {
            1.0
        } else {
            -1.0
        };
        let member = if dist != r1 {
            // Two parabolas, focal (dist +/- R1) / 2 (OCCT L108-L132).
            let (vertex, axis, focal) = if first {
                (
                    Point2::new(
                        c.x + side * d.y * (dist + r1) / 2.0,
                        c.y - side * d.x * (dist + r1) / 2.0,
                    ),
                    Vector2::new(-side * d.y, side * d.x),
                    (dist + r1) / 2.0,
                )
            } else {
                let axis = if dist < r1 {
                    Vector2::new(side * d.y, -side * d.x)
                } else {
                    Vector2::new(-side * d.y, side * d.x)
                };
                (
                    Point2::new(
                        c.x + side * d.y * (dist - r1) / 2.0,
                        c.y - side * d.x * (dist - r1) / 2.0,
                    ),
                    axis,
                    (dist - r1).abs() / 2.0,
                )
            };
            Parabola2::try_new(vertex, axis, focal).map(Bisec::Parabola)
        } else {
            // Tangent circle, second solution (OCCT L136-L144): the
            // offset-line parabola with focal R1.
            let vertex = Point2::new(
                c.x + side * d.y * (dist + r1) / 2.0,
                c.y - side * d.x * (dist + r1) / 2.0,
            );
            Parabola2::try_new(vertex, Vector2::new(-side * d.y, side * d.x), r1)
                .map(Bisec::Parabola)
        };
        if let Ok(member) = member {
            out.push(member);
        }
    }
    out
}

/// The bisector family of a circle and a point (`GccAna_CircPnt2dBisec.cxx`
/// L58-L184): ellipse (point inside), line (point on the circle), two
/// hyperbola branches (point outside), or the midpoint circle (point at the
/// center).
pub fn circ_pnt_bisec(circle: &Circle2, point: Point2<f64>) -> Vec<Bisec> {
    // GccAna_CircPnt2dBisec pins its tolerance at 1.e-10 (L39, L49).
    let tolerance = 1.0e-10_f64;
    let mut out = Vec::new();
    let r1 = circle.radius();
    let dist = (circle.center() - point).norm();
    let the_position = if (r1 - dist).abs() < tolerance {
        0
    } else if r1 - dist > 0.0 {
        -1
    } else {
        1
    };
    if dist < tolerance {
        if let Ok(c) = Circle2::try_new(point, Vector2::new(1.0, 0.0), None, r1 / 2.0) {
            out.push(Bisec::Circle(c));
        }
        return out;
    }
    let center = Point2::new(
        (point.x + circle.center().x) / 2.0,
        (point.y + circle.center().y) / 2.0,
    );
    let major_axis = point - circle.center();
    match the_position {
        -1 => {
            // Point inside: the ellipse with the point and the circle center
            // as foci (L129-L134).
            if let Ok(e) = Ellipse2::try_new(
                center,
                major_axis,
                None,
                r1 / 2.0,
                (r1 * r1 - dist * dist).sqrt() / 2.0,
            ) {
                out.push(Bisec::Ellipse(e));
            }
        }
        0 => {
            // Point on the circle: the line through the point and the center
            // (L142-L156).
            let dir = if circle.is_direct() {
                circle.center() - point
            } else {
                point - circle.center()
            };
            if let Ok(l) = Line2::try_new(point, dir) {
                out.push(Bisec::Line(l));
            }
        }
        _ => {
            // Point outside: two hyperbola branches (L163-L181).
            let d1 = (dist * dist - r1 * r1).sqrt() / 2.0;
            let d2 = r1 / 2.0;
            if let Ok(h) = Hyperbola2::try_new(center, major_axis, None, d2, d1) {
                out.push(Bisec::Hyperbola(h.clone()));
                out.push(Bisec::Hyperbola(h.other_branch()));
            }
        }
    }
    out
}

/// The bisector family of two circles (`GccAna_Circ2dBisec.cxx` L37-L397):
/// lines, ellipses and hyperbola branches according to how the circles meet.
/// The circles are ordered by decreasing radius first, and the
/// `intersection` class (0..4: exterior / externally tangent / two points /
/// internally tangent / interior) fixes the family size.
#[allow(clippy::many_single_char_names)]
pub fn circ_circ_bisec(circ1: &Circle2, circ2: &Circle2) -> Vec<Bisec> {
    const TOL: f64 = CONFUSION;
    let mut out = Vec::new();

    let r1_raw = circ1.radius();
    let r2_raw = circ2.radius();
    let sameradius = (r1_raw - r2_raw).abs() <= TOL;
    // circle1 carries the larger radius.
    let (circle1, circle2) = if r1_raw < r2_raw {
        (circ2.clone(), circ1.clone())
    } else {
        (circ1.clone(), circ2.clone())
    };
    let r1 = circle1.radius();
    let r2 = circle2.radius();
    let dist = (circle2.center() - circle1.center()).norm();

    let intersection = if r1 - dist - r2 > TOL {
        0
    } else if (r1 - dist - r2).abs() <= TOL {
        1
    } else if (dist + r2 - r1 > TOL) && (r1 - dist + r2 > TOL) {
        2
    } else if (r1 - dist + r2).abs() <= TOL {
        3
    } else {
        4
    };
    let nbr_sol = match intersection {
        0 => 2,
        1 if sameradius => 0,
        1 => 2,
        2 if sameradius => 2,
        2 => 3,
        3 if sameradius => 2,
        3 => 3,
        4 if sameradius => 3,
        4 => 4,
        _ => 0,
    };
    if nbr_sol == 0 {
        return out;
    }

    let pcen = Point2::new(
        (circle1.center().x + circle2.center().x) / 2.0,
        (circle1.center().y + circle2.center().y) / 2.0,
    );
    let to2 = circle2.center() - circle1.center();
    let dircen = if dist > 1.0e-14 {
        to2 / dist
    } else {
        Vector2::new(1.0, 0.0)
    };
    let medcen = Vector2::new(to2.y, -to2.x);

    let push_hyper = |out: &mut Vec<Bisec>, a: f64, b: f64, flip: bool| {
        if let Ok(h) = Hyperbola2::try_new(pcen, dircen, None, a, b) {
            out.push(Bisec::Hyperbola(if flip { h.other_branch() } else { h }));
        }
    };
    let push_ellipse = |out: &mut Vec<Bisec>, a: f64, b: f64| {
        if let Ok(e) = Ellipse2::try_new(pcen, dircen, None, a, b) {
            out.push(Bisec::Ellipse(e));
        }
    };
    let push_line = |out: &mut Vec<Bisec>, origin: Point2<f64>, dir: Vector2<f64>| {
        if let Ok(l) = Line2::try_new(origin, dir) {
            out.push(Bisec::Line(l));
        }
    };
    let push_circle = |out: &mut Vec<Bisec>, radius: f64| {
        if let Ok(c) = Circle2::try_new(pcen, Vector2::new(1.0, 0.0), None, radius) {
            out.push(Bisec::Circle(c));
        }
    };

    match intersection {
        // One circle inside the other, no contact (L178-L245): concentric
        // arguments give two circles, otherwise two ellipses.
        0 => {
            if (circle2.center().x - circle1.center().x).abs() < 1.0e-14
                && (circle2.center().y - circle1.center().y).abs() < 1.0e-14
            {
                push_circle(&mut out, (r1 + r2) / 2.0);
                push_circle(&mut out, (r1 - r2) / 2.0);
            } else {
                let s = (r1 * r1 + r2 * r2 - dist * dist) / 4.0;
                push_ellipse(&mut out, (r1 + r2) / 2.0, (s + r1 * r2 / 2.0).sqrt());
                push_ellipse(&mut out, (r1 - r2) / 2.0, (s - r1 * r2 / 2.0).sqrt());
            }
        }
        // Externally tangent (L193-L209).
        1 => {
            let s = (r1 * r1 + r2 * r2 - dist * dist) / 4.0;
            push_ellipse(&mut out, (r1 + r2) / 2.0, (s + r1 * r2 / 2.0).sqrt());
            push_line(&mut out, circle1.center(), dircen);
        }
        // Two intersection points (L247-L292).
        2 => {
            if sameradius {
                push_line(&mut out, pcen, medcen);
                push_ellipse(&mut out, r1, (r1 * r1 - dist * dist / 4.0).sqrt());
            } else {
                let a = (r1 - r2) / 2.0;
                let b = ((dist * dist - (r1 - r2) * (r1 - r2)).sqrt()) / 2.0;
                push_hyper(&mut out, a, b, false);
                push_hyper(&mut out, a, b, true);
                let s = (r1 * r1 + r2 * r2 - dist * dist) / 4.0;
                push_ellipse(&mut out, (r1 + r2) / 2.0, (s + r1 * r2 / 2.0).sqrt());
            }
        }
        // Internally tangent (L293-L335).
        3 => {
            if sameradius {
                push_line(&mut out, pcen, dircen);
                push_line(&mut out, pcen, medcen);
            } else {
                push_line(&mut out, pcen, dircen);
                let a = (r1 - r2) / 2.0;
                let b = ((dist * dist - (r1 - r2) * (r1 - r2)).sqrt()) / 2.0;
                push_hyper(&mut out, a, b, false);
                push_hyper(&mut out, a, b, true);
            }
        }
        // One inside the other (L336-L394).
        _ => {
            if sameradius {
                push_line(&mut out, pcen, medcen);
                let b = ((dist * dist - 4.0 * r1 * r1).sqrt()) / 2.0;
                push_hyper(&mut out, r1, b, false);
                push_hyper(&mut out, r1, b, true);
            } else {
                let a1 = (r1 - r2) / 2.0;
                let b1 = ((dist * dist - (r1 - r2) * (r1 - r2)).sqrt()) / 2.0;
                push_hyper(&mut out, a1, b1, false);
                push_hyper(&mut out, a1, b1, true);
                let a2 = (r1 + r2) / 2.0;
                let b2 = ((dist * dist - (r1 + r2) * (r1 + r2)).sqrt()) / 2.0;
                push_hyper(&mut out, a2, b2, false);
                push_hyper(&mut out, a2, b2, true);
            }
        }
    }
    out.truncate(nbr_sol);
    out
}

/// The bisector of two points (`GccAna_Pnt2dBisec.cxx` L30-L52): the
/// perpendicular bisector, or nothing when the points coincide.
pub fn pnt_pnt_bisec(point1: Point2<f64>, point2: Point2<f64>) -> Option<Line2> {
    if (point1 - point2).norm() > 1.0e-10 {
        let dir = point2 - point1;
        let mid = Point2::new((point2.x + point1.x) / 2.0, (point2.y + point1.y) / 2.0);
        Line2::try_new(mid, Vector2::new(-dir.y, dir.x)).ok()
    } else {
        None
    }
}
