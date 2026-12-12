//! Circles tangent to three 2D arguments (`GccAna_Circ2d3Tan*.cxx`): the
//! Apollonius solver. Every constructor keeps OCCT's solution ORDER (the
//! `tan1_i` numbering the DRAW corpus checks), its qualifier derivations and
//! its documented quirks; the containers and loops are Rust-native.

use nalgebra::{Point2, Vector2};
use ocad_geom::{Circle2, Line2};
use ocad_math::direct_polynomial_roots::DirectPolynomialRoots;

use super::bisec::{
    Bisec, circ_circ_bisec, circ_lin_bisec, circ_pnt_bisec, lin_lin_bisec, lin_pnt_bisec,
    pnt_pnt_bisec,
};
use super::int_ana2d::{AnaIntersection, CONFUSION, circle_parameter, line_parameter};

/// `GccEnt_Position` (GccEnt.hxx) with the OCCT print table
/// (GccEnt.cxx L26-L32).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum GccPosition {
    #[default]
    Unqualified,
    Enclosing,
    Enclosed,
    Outside,
    NoQualifier,
}

impl GccPosition {
    /// `GccEnt::PositionToString`.
    pub fn as_occt_string(self) -> &'static str {
        match self {
            GccPosition::Unqualified => "UNQUALIFIED",
            GccPosition::Enclosing => "ENCLOSING",
            GccPosition::Enclosed => "ENCLOSED",
            GccPosition::Outside => "OUTSIDE",
            GccPosition::NoQualifier => "NOQUALIFIER",
        }
    }

    /// `GccEnt::PositionFromString` (case-insensitive exact table match).
    pub fn from_occt_string(text: &str) -> Option<Self> {
        let upper = text.to_ascii_uppercase();
        [
            GccPosition::Unqualified,
            GccPosition::Enclosing,
            GccPosition::Enclosed,
            GccPosition::Outside,
            GccPosition::NoQualifier,
        ]
        .into_iter()
        .find(|p| p.as_occt_string() == upper)
    }

    fn is_unqualified(self) -> bool {
        self == GccPosition::Unqualified
    }

    fn is_enclosing(self) -> bool {
        self == GccPosition::Enclosing
    }

    fn is_enclosed(self) -> bool {
        self == GccPosition::Enclosed
    }

    fn is_outside(self) -> bool {
        self == GccPosition::Outside
    }
}

/// `GccEnt_QualifiedCirc`: a circle plus its tangency qualifier.
#[derive(Debug, Clone)]
pub struct QualifiedCirc {
    pub circle: Circle2,
    pub qualifier: GccPosition,
}

/// `GccEnt_QualifiedLin`: a line plus its tangency qualifier.
#[derive(Debug, Clone)]
pub struct QualifiedLin {
    pub line: Line2,
    pub qualifier: GccPosition,
}

/// One tangency record: the point, the parameter on the solution circle and
/// the parameter on the argument curve.
#[derive(Debug, Clone, Copy)]
pub struct Tangency {
    pub point: Point2<f64>,
    pub par_sol: f64,
    pub par_arg: f64,
}

/// One tangent circle with its per-argument qualifiers and tangency data.
#[derive(Debug, Clone)]
pub struct Circ2d3TanSolution {
    pub circle: Circle2,
    pub qualifier1: GccPosition,
    pub qualifier2: GccPosition,
    pub qualifier3: GccPosition,
    pub the_same1: bool,
    pub the_same2: bool,
    pub the_same3: bool,
    pub tangency1: Option<Tangency>,
    pub tangency2: Option<Tangency>,
    pub tangency3: Option<Tangency>,
}

/// The result of any of the ten constructors (`GccAna_Circ2d3Tan` state).
#[derive(Debug, Clone, Default)]
pub struct Circ2d3Tan {
    done: bool,
    solutions: Vec<Circ2d3TanSolution>,
}

impl Circ2d3Tan {
    /// `IsDone` — false when no constructor branch produced a state.
    pub fn is_done(&self) -> bool {
        self.done
    }

    /// `NbSolutions`.
    pub fn nb_solutions(&self) -> usize {
        self.solutions.len()
    }

    /// 0-based `ThisSolution(i)`.
    pub fn solution(&self, index: usize) -> &Circ2d3TanSolution {
        &self.solutions[index]
    }

    fn push(&mut self, solution: Circ2d3TanSolution) {
        self.solutions.push(solution);
    }
}

/// Euclidean distance between two points (nalgebra `Point2` carries no
/// `distance` method).
fn pdist(a: Point2<f64>, b: Point2<f64>) -> f64 {
    (a - b).norm()
}

/// `gp_Dir2d(xy)`: a normalized direction (the OCCT constructor normalizes;
/// a null input gives a null direction, which the callers never rely on).
fn dir_of(v: Vector2<f64>) -> Vector2<f64> {
    let n = v.norm();
    if n > 0.0 { v / n } else { v }
}

/// Perpendicular distance from `p` to `line` (`gp_Lin2d::Distance`).
fn line_distance(line: &Line2, p: Point2<f64>) -> f64 {
    let d = line.derivative();
    let w = p - line.origin();
    (d.y * w.x - d.x * w.y).abs()
}

/// The solution-circle frame the constructors emit (`gp_Ax2d(Center, dirx)`
/// with `dirx` the global X direction); `None` for the zero/negative radii
/// the ocad `Circle2` invariant cannot carry.
fn solution_circle(center: Point2<f64>, radius: f64) -> Option<Circle2> {
    Circle2::try_new(center, Vector2::new(1.0, 0.0), None, radius).ok()
}

/// The tangent point on the solution circle toward `target`, with both
/// ElCLib parameters.
fn tangency_on_circle(
    circle: &Circle2,
    target: Point2<f64>,
    argument: impl Fn(Point2<f64>) -> f64,
) -> Tangency {
    let center = circle.center();
    let dc = dir_of(target - center);
    let point = center + circle.radius() * dc;
    Tangency {
        point,
        par_sol: circle_parameter(circle, point),
        par_arg: argument(point),
    }
}

/// The tangent point on a solution circle for a LINE argument: along the
/// line normal, signed toward the line (the constructors' `sign` dance).
fn tangency_on_line(circle: &Circle2, line: &Line2) -> Tangency {
    let center = circle.center();
    let d = line.derivative();
    let normal = Vector2::new(-d.y, d.x);
    let dc = dir_of(line.origin() - center);
    let sign = dc.dot(&normal);
    let dc = dir_of(normal * sign);
    let point = center + circle.radius() * dc;
    Tangency {
        point,
        par_sol: circle_parameter(circle, point),
        par_arg: line_parameter(line, point),
    }
}

/// The qualifier the solvers report for an UNQUALIFIED circle argument from
/// the solved geometry.
fn circle_qualifier(center: Point2<f64>, radius: f64, arg: &Circle2, tol: f64) -> GccPosition {
    let distcc = (center - arg.center()).norm();
    if (distcc + radius - arg.radius()).abs() < tol {
        GccPosition::Enclosed
    } else if (distcc - arg.radius() - radius).abs() < tol {
        GccPosition::Outside
    } else {
        GccPosition::Enclosing
    }
}

/// The qualifier for an UNQUALIFIED line argument from the solved geometry.
fn line_qualifier(center: Point2<f64>, line: &Line2) -> GccPosition {
    let d = line.derivative();
    let dc = dir_of(line.origin() - center);
    if dc.dot(&Vector2::new(-d.y, d.x)) > 0.0 {
        GccPosition::Outside
    } else {
        GccPosition::Enclosed
    }
}

// ---------------------------------------------------------------------------
// GccAna_Circ2d3Tan.cxx L31-L1018 — three circles.
// ---------------------------------------------------------------------------

/// Circle tangent to three circles: the direct Apollonius path. The eight
/// sign systems (comment block L178-L205) reduce to quadratic pairs in
/// `(X, Y)` whose y-roots come from cubics/quartics.
#[allow(clippy::many_single_char_names)]
pub fn three_circles(
    qualified1: &QualifiedCirc,
    qualified2: &QualifiedCirc,
    qualified3: &QualifiedCirc,
    tolerance: f64,
) -> Circ2d3Tan {
    let tol = tolerance.abs();
    let mut out = Circ2d3Tan::default();

    let cir1 = qualified1.circle.clone();
    let cir2 = qualified2.circle.clone();
    let cir3 = qualified3.circle.clone();
    let r1 = cir1.radius();
    let r2 = cir2.radius();
    let r3 = cir3.radius();
    let center1 = cir1.center();
    let center2 = cir2.center();
    let center3 = cir3.center();
    let (x1, y1) = (center1.x, center1.y);
    let (x2, y2) = (center2.x, center2.y);
    let (x3, y3) = (center3.x, center3.y);

    // Degenerate-input early exits (L100-L146).
    let dir2 = center1 - center2;
    let dir3 = center1 - center3;
    if ((r1 - r2).abs() <= tolerance && center1 == center2)
        || ((r1 - r3).abs() <= tolerance && center1 == center3)
        || ((r2 - r3).abs() <= tolerance && center2 == center3)
    {
        return out;
    }
    let dist1 = pdist(center1, center2);
    let dist2 = pdist(center1, center3);
    let dist3 = pdist(center2, center3);
    if (dir2.x * dir3.y - dir2.y * dir3.x).abs() <= tolerance {
        if ((r1 - r2).abs() - dist1).abs() <= tolerance
            && ((r1 - r3).abs() - dist2).abs() <= tolerance
            && ((r2 - r3).abs() - dist3).abs() <= tolerance
        {
            return out;
        }
        if ((r1 - r2).abs() - dist1).abs() <= tolerance
            && (r1 + r3 - dist2).abs() <= tolerance
            && (r2 + r3 - dist3).abs() <= tolerance
        {
            return out;
        }
        if (r1 + r2 - dist1).abs() <= tolerance
            && !(((r1 - r3).abs() - dist2).abs() <= tolerance
                && (r2 + r3 - dist3).abs() <= tolerance)
            && ((r2 - r3).abs() - dist3).abs() <= tolerance
            && (r1 + r3 - dist2).abs() <= tolerance
        {
            return out;
        }
    }

    // Whether any pair of circles touches (L211-L217).
    let is_touch = [
        ((r1 - r2), center1, center2),
        ((r1 + r2), center1, center2),
        ((r1 - r3), center1, center3),
        ((r1 + r3), center1, center3),
        ((r2 - r3), center2, center3),
        ((r2 + r3), center2, center3),
    ]
    .iter()
    .any(|(rr, ca, cb)| {
        ((ca.x - cb.x) * (ca.x - cb.x) + (ca.y - cb.y) * (ca.y - cb.y) - rr * rr).abs() <= tolerance
    });

    // First step (L229-L312): the eight systems' linear relations
    // `R +/- Ri = Beta·X + Gamma·Y + Delta` and their quadratic coefficients.
    let sign_pattern = |i: usize| -> (bool, bool, bool) {
        // (uses R1-R2 for the 1-2 pair, R1-R3 for the 1-3 pair) as L237/L278.
        (matches!(i, 1 | 4 | 5 | 8), matches!(i, 1 | 3 | 6 | 8), true)
    };
    let mut beta2 = [0.0f64; 9];
    let mut gamma2 = [0.0f64; 9];
    let mut delta2 = [0.0f64; 9];
    let mut beta3 = [0.0f64; 9];
    let mut gamma3 = [0.0f64; 9];
    let mut delta3 = [0.0f64; 9];
    let mut a2 = [0.0f64; 9];
    let mut b2 = [0.0f64; 9];
    let mut c2 = [0.0f64; 9];
    let mut d2 = [0.0f64; 9];
    let mut e2 = [0.0f64; 9];
    let mut f2 = [0.0f64; 9];
    let mut a3 = [0.0f64; 9];
    let mut b3 = [0.0f64; 9];
    let mut c3 = [0.0f64; 9];
    let mut d3 = [0.0f64; 9];
    let mut e3 = [0.0f64; 9];
    let mut f3 = [0.0f64; 9];

    for i in 1..=8usize {
        let (minus12, minus13, _) = sign_pattern(i);
        if minus12 && (r1 - r2).abs() > tolerance {
            beta2[i] = (x1 - x2) / (r1 - r2);
            gamma2[i] = (y1 - y2) / (r1 - r2);
            delta2[i] =
                (x2 * x2 - x1 * x1 + y2 * y2 - y1 * y1 + (r1 - r2) * (r1 - r2)) / (2.0 * (r1 - r2));
        } else {
            beta2[i] = (x1 - x2) / (r1 + r2);
            gamma2[i] = (y1 - y2) / (r1 + r2);
            delta2[i] =
                (x2 * x2 - x1 * x1 + y2 * y2 - y1 * y1 + (r1 + r2) * (r1 + r2)) / (2.0 * (r1 + r2));
        }
        if minus12 && (r1 - r2).abs() <= tolerance {
            // R1 = R2: the relation degenerates to a line (L253-L261).
            a2[i] = 0.0;
            b2[i] = 0.0;
            c2[i] = 0.0;
            d2[i] = x2 - x1;
            e2[i] = y2 - y1;
            f2[i] = x1 * x1 - x2 * x2 + y1 * y1 - y2 * y2;
        } else {
            a2[i] = beta2[i] * beta2[i] - 1.0;
            b2[i] = beta2[i] * gamma2[i];
            c2[i] = gamma2[i] * gamma2[i] - 1.0;
            d2[i] = beta2[i] * delta2[i] + x2;
            e2[i] = gamma2[i] * delta2[i] + y2;
            f2[i] = delta2[i] * delta2[i] - x2 * x2 - y2 * y2;
        }

        if minus13 && (r1 - r3).abs() > tolerance {
            beta3[i] = (x1 - x3) / (r1 - r3);
            gamma3[i] = (y1 - y3) / (r1 - r3);
            delta3[i] =
                (x3 * x3 - x1 * x1 + y3 * y3 - y1 * y1 + (r1 - r3) * (r1 - r3)) / (2.0 * (r1 - r3));
        } else {
            beta3[i] = (x1 - x3) / (r1 + r3);
            gamma3[i] = (y1 - y3) / (r1 + r3);
            delta3[i] =
                (x3 * x3 - x1 * x1 + y3 * y3 - y1 * y1 + (r1 + r3) * (r1 + r3)) / (2.0 * (r1 + r3));
        }
        if minus13 && (r1 - r3).abs() <= tolerance {
            a3[i] = 0.0;
            b3[i] = 0.0;
            c3[i] = 0.0;
            d3[i] = x3 - x1;
            e3[i] = y3 - y1;
            f3[i] = x1 * x1 - x3 * x3 + y1 * y1 - y3 * y3;
        } else {
            a3[i] = beta3[i] * beta3[i] - 1.0;
            b3[i] = beta3[i] * gamma3[i];
            c3[i] = gamma3[i] * gamma3[i] - 1.0;
            d3[i] = beta3[i] * delta3[i] + x3;
            e3[i] = gamma3[i] * delta3[i] + y3;
            f3[i] = delta3[i] * delta3[i] - x3 * x3 - y3 * y3;
        }
    }

    // Second step (L314-L672): solve each system for candidate (X, Y).
    let mut x_sol: Vec<f64> = Vec::new();
    let mut y_sol: Vec<f64> = Vec::new();
    let mut first_sol = [0usize; 10];
    for i in 1..=8usize {
        first_sol[i] = x_sol.len();
        let (a2i, b2i, c2i, d2i, e2i, f2i) = (a2[i], b2[i], c2[i], d2[i], e2[i], f2[i]);
        let (a3i, b3i, c3i, d3i, e3i, f3i) = (a3[i], b3[i], c3[i], d3[i], e3[i], f3[i]);

        // Qualifier-driven system skips (L339-L359).
        if (matches!(i, 2 | 5 | 6 | 8)
            && (qualified1.qualifier.is_enclosed() || qualified1.qualifier.is_enclosing()))
            || (matches!(i, 1 | 3 | 4 | 7) && qualified1.qualifier.is_outside())
        {
            continue;
        }
        if (matches!(i, 3 | 5 | 7 | 8)
            && (qualified2.qualifier.is_enclosed() || qualified2.qualifier.is_enclosing()))
            || (matches!(i, 1 | 2 | 4 | 6) && qualified2.qualifier.is_outside())
        {
            continue;
        }
        if (matches!(i, 4 | 6 | 7 | 8)
            && (qualified3.qualifier.is_enclosed() || qualified3.qualifier.is_enclosing()))
            || (matches!(i, 1 | 2 | 3 | 5) && qualified3.qualifier.is_outside())
        {
            continue;
        }

        // Cir1 itself solves the system when the equations coincide (L361-L371).
        if (a2i - a3i).abs() <= tolerance
            && (b2i - b3i).abs() <= tolerance
            && (c2i - c3i).abs() <= tolerance
            && (d2i - d3i).abs() <= tolerance
            && (e2i - e3i).abs() <= tolerance
            && (f2i - f3i).abs() <= tolerance
        {
            x_sol.push(x1);
            y_sol.push(y1);
            continue;
        }

        if a2i.abs() <= tolerance {
            // 1.1) b2·y + d2 = 0: substitute and solve for x (L373-L411).
            let ya = c2i;
            let yb = 2.0 * e2i;
            let yc = f2i;
            let y_roots = DirectPolynomialRoots::quadratic(ya, yb, yc);
            if y_roots.is_done() && !y_roots.infinite_roots() {
                for k in 1..=y_roots.roots().len() {
                    let y = y_roots.value(k);
                    if (k != 2 || (y - y_roots.value(1)).abs() > 10.0 * tolerance)
                        && (b2i * y + d2i).abs() <= b2i * tolerance
                    {
                        let xa = a3i;
                        let xb = 2.0 * (b3i * y + d3i);
                        let xc = c3i * (y * y) + 2.0 * e3i * y + f3i;
                        let x_roots = DirectPolynomialRoots::quadratic(xa, xb, xc);
                        if x_roots.is_done() && !x_roots.infinite_roots() {
                            for j in 1..=x_roots.roots().len() {
                                let x = x_roots.value(j);
                                if j != 2 || (x - x_roots.value(1)).abs() > 10.0 * tolerance {
                                    x_sol.push(x);
                                    y_sol.push(y);
                                }
                            }
                        }
                    }
                }
            }

            // 1.2) b2·y + d2 != 0: the quartic in y (L413-L487).
            let qa = a3i * c2i * c2i - 4.0 * b2i * (b3i * c2i - b2i * c3i);
            let qb = 4.0 * a3i * c2i * e2i - 4.0 * b3i * (c2i * d2i + 2.0 * b2i * e2i)
                + 4.0 * b2i * (2.0 * c3i * d2i - c2i * d3i + 2.0 * b2i * e3i);
            let qc = 2.0 * a3i * (c2i * f2i + 2.0 * e2i * e2i)
                - 4.0 * b3i * (b2i * f2i + 2.0 * e2i * d2i)
                + 4.0 * c3i * d2i * d2i
                - 4.0 * d3i * (c2i * d2i + 2.0 * b2i * e2i)
                + 16.0 * b2i * e3i * d2i
                + 4.0 * b2i * b2i * f3i;
            let qd = 4.0 * a3i * e2i * f2i
                - 4.0 * b3i * d2i * f2i
                - 4.0 * d3i * (b2i * f2i + 2.0 * d2i * e2i)
                + 8.0 * d2i * d2i * e3i
                + 8.0 * b2i * d2i * f3i;
            let qe = a3i * f2i * f2i - 4.0 * d2i * d3i * f2i + 4.0 * d2i * d2i * f3i;

            // Touching circles: stationary points of the quartic first
            // (L423-L459).
            if is_touch {
                let deriv = DirectPolynomialRoots::cubic(4.0 * qa, 3.0 * qb, 2.0 * qc, qd);
                if deriv.is_done() && !deriv.infinite_roots() {
                    for k in 1..=deriv.roots().len() {
                        let y = deriv.value(k);
                        let is_same =
                            (1..k).any(|l| (y - deriv.value(l)).abs() <= 10.0 * tolerance);
                        let eps = ((4.0 * qa * y).abs() + (3.0 * qb).abs())
                            .mul_add(y, (2.0 * qc).abs())
                            .abs()
                            .mul_add(y, qd.abs());
                        if (qa * y + qb)
                            .mul_add(y, qc)
                            .mul_add(y, qd)
                            .mul_add(y, qe)
                            .abs()
                            <= eps * tolerance
                            && !is_same
                            && (b2i * y + d2i).abs() > b2i * tolerance
                        {
                            let x =
                                -(c2i * (y * y) + 2.0 * e2i * y + f2i) / (2.0 * (b2i * y + d2i));
                            x_sol.push(x);
                            y_sol.push(y);
                        }
                    }
                }
            }

            let y_roots = DirectPolynomialRoots::quartic(qa, qb, qc, qd, qe);
            if y_roots.is_done() && !y_roots.infinite_roots() {
                for k in 1..=y_roots.roots().len() {
                    let y = y_roots.value(k);
                    let first_index = if i == 1 { 1 } else { first_sol[i] + 1 };
                    let is_same = (first_index..x_sol.len() + 1)
                        .skip_while(|l| *l < first_index)
                        .take_while(|l| *l < x_sol.len() + 1)
                        .any(|l| (y - y_sol[l - 1]).abs() <= 10.0 * tolerance);
                    if !is_same && (b2i * y + d2i).abs() > b2i * tolerance {
                        let x = -(c2i * (y * y) + 2.0 * e2i * y + f2i) / (2.0 * (b2i * y + d2i));
                        x_sol.push(x);
                        y_sol.push(y);
                    }
                }
            }
        } else {
            // 2) a2 != 0 (L489-L669).
            let m =
                2.0 * a3i * b2i * b2i / (a2i * a2i) - 2.0 * b2i * b3i / a2i - a3i * c2i / a2i + c3i;
            let n = 4.0 * a3i * b2i * d2i / (a2i * a2i)
                - 2.0 * b3i * d2i / a2i
                - 2.0 * b2i * d3i / a2i
                - 2.0 * a3i * e2i / a2i
                + 2.0 * e3i;
            let t =
                2.0 * a3i * d2i * d2i / (a2i * a2i) - 2.0 * d2i * d3i / a2i - a3i * f2i / a2i + f3i;
            let s = 2.0 * b3i - 2.0 * a3i * b2i / a2i;
            let v = 2.0 * d3i - 2.0 * d2i * a3i / a2i;

            if s.abs() <= tolerance && v.abs() <= tolerance {
                // (s·y + v) = 0: quadratics only (L500-L543).
                let y_roots = DirectPolynomialRoots::quadratic(m, n, t);
                if y_roots.is_done() && !y_roots.infinite_roots() {
                    for k in 1..=y_roots.roots().len() {
                        let y = y_roots.value(k);
                        let p = -(b2i * y + d2i) / a2i;
                        let q = (c2i * (y * y) + 2.0 * e2i * y + f2i) / a2i;
                        let eps = 2.0
                            * ((b2i * b2i + (a2i * c2i).abs()).mul_add(y, (b2i * d2i).abs())
                                + (a2i * e2i).abs())
                            / (a2i * a2i);
                        if (k != 2 || (y - y_roots.value(1)).abs() > 10.0 * tolerance)
                            && p * p - q >= -eps * tolerance
                        {
                            let xa = a2i;
                            let xb = 2.0 * (b2i * y + d2i);
                            let xc = c2i * y * y + 2.0 * e2i * y + f2i;
                            let x_roots = DirectPolynomialRoots::quadratic(xa, xb, xc);
                            if x_roots.is_done() && !x_roots.infinite_roots() {
                                for l in 1..=x_roots.roots().len() {
                                    let x = x_roots.value(l);
                                    if l != 2 || (x - x_roots.value(1)).abs() > 10.0 * tolerance {
                                        x_sol.push(x);
                                        y_sol.push(y);
                                    }
                                }
                            }
                        }
                    }
                }
            } else {
                let qa = s * s * (b2i * b2i - a2i * c2i) - m * m * a2i * a2i;
                let qb = 2.0 * s * v * (b2i * b2i - a2i * c2i)
                    + 2.0 * s * s * (b2i * d2i - a2i * e2i)
                    - 2.0 * m * n * a2i * a2i;
                let qc = v * v * (b2i * b2i - a2i * c2i)
                    + 4.0 * s * v * (b2i * d2i - a2i * e2i)
                    + s * s * (d2i * d2i - a2i * f2i)
                    - a2i * a2i * (2.0 * m * t + n * n);
                let qd = 2.0 * v * v * (b2i * d2i - a2i * e2i)
                    + 2.0 * s * v * (d2i * d2i - a2i * f2i)
                    - 2.0 * n * t * a2i * a2i;
                let qe = v * v * (d2i * d2i - a2i * f2i) - t * t * a2i * a2i;

                // Touching circles: stationary points (L556-L617).
                if is_touch {
                    let deriv = DirectPolynomialRoots::cubic(4.0 * qa, 3.0 * qb, 2.0 * qc, qd);
                    if deriv.is_done() && !deriv.infinite_roots() {
                        for k in 1..=deriv.roots().len() {
                            let y = deriv.value(k);
                            let p = -(b2i * y + d2i) / a2i;
                            let q = (c2i * (y * y) + 2.0 * e2i * y + f2i) / a2i;
                            let first_index = if i == 1 { 1 } else { first_sol[i] + 1 };
                            let is_same = (first_index..x_sol.len() + 1)
                                .filter(|l| *l >= first_index)
                                .any(|l| (y - y_sol[l - 1]).abs() <= 10.0 * tolerance);
                            let eps = ((4.0 * qa * y).abs() + (3.0 * qb).abs())
                                .mul_add(y, (2.0 * qc).abs())
                                .abs()
                                .mul_add(y, qd.abs());
                            if (qa * y + qb)
                                .mul_add(y, qc)
                                .mul_add(y, qd)
                                .mul_add(y, qe)
                                .abs()
                                <= eps * tolerance
                            {
                                let eps2 = 2.0
                                    * ((b2i * b2i + (a2i * c2i).abs())
                                        .mul_add(y, (b2i * d2i).abs())
                                        + (a2i * e2i).abs())
                                    / (a2i * a2i);
                                if !is_same && p * p - q >= -eps2 * tolerance {
                                    let xa = a2i;
                                    let xb = 2.0 * (b2i * y + d2i);
                                    let xc = c2i * y * y + 2.0 * e2i * y + f2i;
                                    let x_roots = DirectPolynomialRoots::quadratic(xa, xb, xc);
                                    if x_roots.is_done() && !x_roots.infinite_roots() {
                                        for l in 1..=x_roots.roots().len() {
                                            let x = x_roots.value(l);
                                            if l != 2
                                                || (x - x_roots.value(1)).abs() > 10.0 * tolerance
                                            {
                                                x_sol.push(x);
                                                y_sol.push(y);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }

                let y_roots = DirectPolynomialRoots::quartic(qa, qb, qc, qd, qe);
                if y_roots.is_done() && !y_roots.infinite_roots() {
                    for k in 1..=y_roots.roots().len() {
                        let y = y_roots.value(k);
                        let p = -(b2i * y + d2i) / a2i;
                        let q = (c2i * (y * y) + 2.0 * e2i * y + f2i) / a2i;
                        let is_same =
                            (1..k).any(|l| (y - y_roots.value(l)).abs() <= 10.0 * tolerance);
                        let eps = 2.0
                            * ((b2i * b2i + (a2i * c2i).abs()).mul_add(y, (b2i * d2i).abs())
                                + (a2i * e2i).abs())
                            / (a2i * a2i);
                        if !is_same && p * p - q >= -eps * tolerance {
                            let xa = a2i;
                            let xb = 2.0 * (b2i * y + d2i);
                            let xc = c2i * y * y + 2.0 * e2i * y + f2i;
                            let x_roots = DirectPolynomialRoots::quadratic(xa, xb, xc);
                            if x_roots.is_done() && !x_roots.infinite_roots() {
                                for l in 1..=x_roots.roots().len() {
                                    let x = x_roots.value(l);
                                    if l != 2 || (x - x_roots.value(1)).abs() > 10.0 * tolerance {
                                        x_sol.push(x);
                                        y_sol.push(y);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    first_sol[9] = x_sol.len();

    // Third step (L674-L773): pair each center with R candidates from the
    // 1-2 relation.
    let mut x_sol1: Vec<f64> = Vec::new();
    let mut y_sol1: Vec<f64> = Vec::new();
    let mut r_sol1: Vec<f64> = Vec::new();
    let mut first_sol1 = [0usize; 10];
    for i in 1..=8usize {
        first_sol1[i] = x_sol1.len();
        for j in first_sol[i]..first_sol[i + 1] {
            let x = x_sol[j];
            let y = y_sol[j];
            if matches!(i, 1 | 4 | 5 | 8) && (r1 - r2).abs() <= tolerance {
                // R1 = R2 (L685-L723).
                if matches!(i, 1 | 4) {
                    let r = r1 + ((x - x1) * (x - x1) + (y - y1) * (y - y1)).sqrt();
                    let eps = 10.0 * (2.0 * (r - r2).abs() + (x - x2).abs() + (y - y2).abs());
                    if ((r - r2) * (r - r2) - (x - x2) * (x - x2) - (y - y2) * (y - y2)).abs()
                        <= eps * tolerance
                    {
                        x_sol1.push(x);
                        y_sol1.push(y);
                        r_sol1.push(r);
                    }
                    let r = r1 - ((x - x1) * (x - x1) + (y - y1) * (y - y1)).sqrt();
                    let eps = 10.0 * (2.0 * (r - r2).abs() + (x - x2).abs() + (y - y2).abs());
                    if r > tolerance
                        && ((r - r2) * (r - r2) - (x - x2) * (x - x2) - (y - y2) * (y - y2)).abs()
                            <= eps * tolerance
                    {
                        x_sol1.push(x);
                        y_sol1.push(y);
                        r_sol1.push(r);
                    }
                } else {
                    let r = -r1 + ((x - x1) * (x - x1) + (y - y1) * (y - y1)).sqrt();
                    if r > tolerance {
                        x_sol1.push(x);
                        y_sol1.push(y);
                        r_sol1.push(r);
                    }
                }
            } else {
                let r = match i {
                    1 | 4 => r2 + beta2[i] * x + gamma2[i] * y + delta2[i],
                    5 | 8 => -r2 - beta2[i] * x - gamma2[i] * y - delta2[i],
                    3 | 7 => -r2 + beta2[i] * x + gamma2[i] * y + delta2[i],
                    _ => r2 - beta2[i] * x - gamma2[i] * y - delta2[i],
                };
                if r > tolerance {
                    x_sol1.push(x);
                    y_sol1.push(y);
                    r_sol1.push(r);
                }
            }
        }
    }
    first_sol1[9] = x_sol1.len();

    // Fourth step (L775-L862): verify the triplets against the 1-3
    // relation, keeping the per-system windows.
    let mut final_x: Vec<f64> = Vec::new();
    let mut final_y: Vec<f64> = Vec::new();
    let mut final_r: Vec<f64> = Vec::new();
    let mut final_windows = [0usize; 9];
    for i in 1..=8usize {
        for j in first_sol1[i]..first_sol1[i + 1] {
            let x = x_sol1[j];
            let y = y_sol1[j];
            let r = r_sol1[j];
            if matches!(i, 1 | 3 | 6 | 8) && (r1 - r3).abs() <= tolerance {
                if matches!(i, 1 | 3) {
                    let eps = 10.0 * (2.0 * (r - r3).abs() + (x - x3).abs() + (y - y3).abs());
                    if ((r - r3) * (r - r3) - (x - x3) * (x - x3) - (y - y3) * (y - y3)).abs()
                        <= eps * tolerance
                    {
                        final_x.push(x);
                        final_y.push(y);
                        final_r.push(r);
                    }
                } else {
                    let eps = 10.0 * (2.0 * (r + r3) + (x - x3).abs() + (y - y3).abs());
                    if ((r + r3) * (r + r3) - (x - x3) * (x - x3) - (y - y3) * (y - y3)).abs()
                        <= eps * tolerance
                    {
                        final_x.push(x);
                        final_y.push(y);
                        final_r.push(r);
                    }
                }
            } else {
                let eps = 10.0 * (beta3[i].abs() + gamma3[i].abs() + 1.0);
                let keep = match i {
                    1 | 3 => {
                        (r3 + beta3[i] * x + gamma3[i] * y + delta3[i] - r).abs() <= eps * tolerance
                    }
                    6 | 8 => {
                        (r3 + beta3[i] * x + gamma3[i] * y + delta3[i] + r).abs() <= eps * tolerance
                    }
                    4 | 7 => {
                        (beta3[i] * x + gamma3[i] * y + delta3[i] - r - r3).abs() <= eps * tolerance
                    }
                    _ => {
                        (r - r3 + beta3[i] * x + gamma3[i] * y + delta3[i]).abs() <= eps * tolerance
                    }
                };
                if keep {
                    final_x.push(x);
                    final_y.push(y);
                    final_r.push(r);
                }
            }
        }
        final_windows[i] = final_x.len();
    }

    // Fifth step (L864-L1016): emit one solution per surviving triplet; the
    // sign-system index i steers the tangency directions (L961-L1008).
    let mut window_start = 0usize;
    for (i, window_end) in (1..=8usize).zip(
        final_windows
            .iter()
            .skip(1)
            .copied()
            .take(7)
            .chain(std::iter::once(final_x.len())),
    ) {
        for j in window_start..window_end {
            let x = final_x[j];
            let y = final_y[j];
            let r = final_r[j];

            if (qualified1.qualifier.is_enclosed() && r > r1)
                || (qualified1.qualifier.is_enclosing() && r < r1)
            {
                continue;
            }
            if (qualified2.qualifier.is_enclosed() && r > r2)
                || (qualified2.qualifier.is_enclosing() && r < r2)
            {
                continue;
            }
            if (qualified3.qualifier.is_enclosed() && r > r3)
                || (qualified3.qualifier.is_enclosing() && r < r3)
            {
                continue;
            }

            let center = Point2::new(x, y);
            let Some(circle) = solution_circle(center, r) else {
                continue;
            };

            // OCCT reuses `distcc1` for qualifiers 2 and 3 (L897/L915/L933) —
            // ported as-is: every qualifier compares against CENTER1/R1.
            let qualifier1 = if !qualified1.qualifier.is_unqualified() {
                qualified1.qualifier
            } else {
                circle_qualifier(center, r, &cir1, tol)
            };
            let qualifier2 = if !qualified2.qualifier.is_unqualified() {
                qualified2.qualifier
            } else {
                circle_qualifier(center, r, &cir1, tol)
            };
            let qualifier3 = if !qualified3.qualifier.is_unqualified() {
                qualified3.qualifier
            } else {
                circle_qualifier(center, r, &cir1, tol)
            };

            let the_same1 = pdist(center, cir1.center()) <= tolerance;
            let tangency1 = if the_same1 {
                None
            } else {
                // The direction flips for the enclosing sign systems or when
                // the solution outgrows the argument (L961-L968).
                let target = if matches!(i, 2 | 5 | 6 | 8) || r > r1 {
                    cir1.center()
                } else {
                    center
                };
                Some(tangency_on_circle(&circle, target, |p| {
                    circle_parameter(&cir1, p)
                }))
            };
            let the_same2 = pdist(center, cir2.center()) <= tolerance;
            let tangency2 = if the_same2 {
                None
            } else {
                let target = if matches!(i, 3 | 5 | 7 | 8) || r > r2 {
                    cir2.center()
                } else {
                    center
                };
                Some(tangency_on_circle(&circle, target, |p| {
                    circle_parameter(&cir2, p)
                }))
            };
            let the_same3 = pdist(center, cir3.center()) <= tolerance;
            let tangency3 = if the_same3 {
                None
            } else {
                let target = if matches!(i, 4 | 6 | 7 | 8) || r > r3 {
                    cir3.center()
                } else {
                    center
                };
                Some(tangency_on_circle(&circle, target, |p| {
                    circle_parameter(&cir3, p)
                }))
            };

            out.push(Circ2d3TanSolution {
                circle,
                qualifier1,
                qualifier2,
                qualifier3,
                the_same1,
                the_same2,
                the_same3,
                tangency1,
                tangency2,
                tangency3,
            });
        }
        window_start = window_end;
    }
    out.done = true;
    out
}

// ---------------------------------------------------------------------------
// GccAna_Circ2d3Tan_1.cxx L36-L417 — two circles and a line.
// ---------------------------------------------------------------------------

/// Circle tangent to two circles and a line. The candidate centers come from
/// intersecting the two circle/line bisector families against the shared
/// line.
pub fn two_circles_line(
    qualified1: &QualifiedCirc,
    qualified2: &QualifiedCirc,
    qualified3: &QualifiedLin,
    tolerance: f64,
) -> Circ2d3Tan {
    let tol = tolerance.abs();
    let mut out = Circ2d3Tan::default();

    let cir1 = qualified1.circle.clone();
    let cir2 = qualified2.circle.clone();
    let lin3 = qualified3.line.clone();
    let r1 = cir1.radius();
    let r2 = cir2.radius();

    let radius_family = circ_lin_bisec(&cir1, &lin3);
    let radius_family2 = circ_lin_bisec(&cir2, &lin3);

    for sol1 in &radius_family {
        for sol2 in &radius_family2 {
            let mut intp = AnaIntersection::new();
            intp.perform_bisec_pair(sol1, sol2);
            if intp.is_done() {
                if !intp.is_empty() {
                    for j in 0..intp.nb_points() {
                        let center = intp.point(j).point;
                        // OCCT L246-L249: over-large centers are dropped.
                        if center.x > 1.0e10 || center.y > 1.0e10 {
                            break;
                        }
                        let dist1 = (center - cir1.center()).norm();
                        let dist2 = (center - cir2.center()).norm();
                        let dist3 = line_distance(&lin3, center);
                        if dist3 > 1.0e10 {
                            break;
                        }

                        // Radius(1..2) candidates from qualifier 1 (L254-L272).
                        let mut radius = [0.0f64; 3];
                        let ok;
                        let mut nbsol1 = 0usize;
                        if qualified1.qualifier.is_enclosed() {
                            if dist1 - r1 < tolerance {
                                radius[1] = (r1 - dist1).abs();
                                nbsol1 = 1;
                                ok = true;
                            } else {
                                ok = false;
                            }
                        } else if qualified1.qualifier.is_outside() {
                            if r1 - dist1 < tolerance {
                                radius[1] = (r1 - dist1).abs();
                                nbsol1 = 1;
                                ok = true;
                            } else {
                                ok = false;
                            }
                        } else if qualified1.qualifier.is_enclosing() {
                            ok = true;
                            nbsol1 = 1;
                            radius[1] = (r1 - dist1).abs();
                        } else {
                            ok = true;
                            nbsol1 = 2;
                            radius[1] = (r1 - dist1).abs();
                            radius[2] = r1 + dist1;
                        }

                        // Filter by qualifier 2 (L273-L304): matching
                        // candidates REWRITE the Radius array.
                        let mut nbsol2 = 0usize;
                        let mut rradius = 0.0f64;
                        if ok {
                            if qualified2.qualifier.is_enclosed() {
                                if dist2 - r2 < tolerance {
                                    for ii in 1..=nbsol1 {
                                        if (radius[ii] - (r2 - dist2).abs()) < tol {
                                            radius[1] = (r2 - dist2).abs();
                                            nbsol2 = 1;
                                        }
                                    }
                                }
                            } else if qualified2.qualifier.is_outside() {
                                if r2 - dist2 < tolerance {
                                    for ii in 1..=nbsol1 {
                                        if (radius[ii] - (r2 - dist2).abs()) < tol {
                                            radius[1] = (r2 - dist2).abs();
                                            nbsol2 = 1;
                                        }
                                    }
                                }
                            } else if qualified2.qualifier.is_enclosing() {
                                for ii in 1..=nbsol1 {
                                    if (radius[ii] - r2 - dist2).abs() < tol {
                                        radius[1] = r2 + dist2;
                                        nbsol2 = 1;
                                    }
                                }
                            } else {
                                let candidates: [f64; 3] = radius;
                                for candidate in candidates.iter().take(nbsol1 + 1).skip(1) {
                                    if (candidate - (r2 - dist2).abs()) < tol {
                                        rradius = (r2 - dist2).abs();
                                        nbsol2 += 1;
                                    } else if (candidate - r2 - dist2).abs() < tol {
                                        rradius = r2 + dist2;
                                        nbsol2 += 1;
                                    }
                                }
                                if nbsol2 == 1 {
                                    radius[1] = rradius;
                                } else if nbsol2 == 2 {
                                    radius[1] = (r2 - dist2).abs();
                                    radius[2] = r2 + dist2;
                                }
                            }
                        }

                        // OCCT writes nbsol2 through the filter above but
                        // never reads it (_1.cxx L289-L297) — dead store
                        // kept; the read here only satisfies the borrow
                        // checker without changing behavior.
                        let _ = nbsol2;

                        // Qualifier 3 (L305-L323): OCCT tests the ENCLOSED
                        // case on Qualified3 but the OUTSIDE/UNQUALIFIED
                        // cases on Qualified2 — ported verbatim (harmless
                        // for the Unqualified corpus).
                        let mut nbsol3 = 0usize;
                        let d = lin3.derivative();
                        let side = (lin3.origin().x - center.x) * (-d.y)
                            + (lin3.origin().y - center.y) * d.x;
                        if qualified3.qualifier.is_enclosed() && ok {
                            if side <= 0.0 {
                                nbsol3 = 1;
                            }
                        } else if qualified2.qualifier.is_outside() && ok {
                            if side >= 0.0 {
                                nbsol3 = 1;
                            }
                        } else if qualified2.qualifier.is_unqualified() && ok {
                            nbsol3 = 1;
                        }

                        if ok && nbsol3 >= 1 {
                            for &r in &radius[1..=nbsol3.min(2)] {
                                let Some(circle) = solution_circle(center, r) else {
                                    continue;
                                };
                                let qualifier1 = if !qualified1.qualifier.is_unqualified() {
                                    qualified1.qualifier
                                } else {
                                    circle_qualifier(center, r, &cir1, tol)
                                };
                                // OCCT L354 computes distcc2 against center1
                                // — verbatim.
                                let qualifier2 = if !qualified2.qualifier.is_unqualified() {
                                    qualified2.qualifier
                                } else {
                                    circle_qualifier(center, r, &cir1, tol)
                                };
                                let qualifier3 = if !qualified3.qualifier.is_unqualified() {
                                    qualified3.qualifier
                                } else {
                                    line_qualifier(center, &lin3)
                                };

                                let the_same1 = pdist(center, cir1.center()) <= tolerance
                                    && (r - r1).abs() <= tolerance;
                                let tangency1 = if the_same1 {
                                    None
                                } else {
                                    Some(tangency_on_circle(&circle, cir1.center(), |p| {
                                        circle_parameter(&cir1, p)
                                    }))
                                };
                                let the_same2 = pdist(center, cir2.center()) <= tolerance
                                    && (r - r2).abs() <= tolerance;
                                let tangency2 = if the_same2 {
                                    None
                                } else {
                                    Some(tangency_on_circle(&circle, cir2.center(), |p| {
                                        circle_parameter(&cir2, p)
                                    }))
                                };
                                let tangency3 = tangency_on_line(&circle, &lin3);

                                out.push(Circ2d3TanSolution {
                                    circle,
                                    qualifier1,
                                    qualifier2,
                                    qualifier3,
                                    the_same1,
                                    the_same2,
                                    the_same3: false,
                                    tangency1,
                                    tangency2,
                                    tangency3: Some(tangency3),
                                });
                            }
                        }
                    }
                }
                out.done = true;
            }
        }
    }
    out
}

// ---------------------------------------------------------------------------
// GccAna_Circ2d3Tan_2.cxx L36-L323 — a circle and two lines.
// ---------------------------------------------------------------------------

/// Circle tangent to a circle and two lines.
pub fn circle_line_line(
    qualified1: &QualifiedCirc,
    qualified2: &QualifiedLin,
    qualified3: &QualifiedLin,
    tolerance: f64,
) -> Circ2d3Tan {
    let tol = tolerance.abs();
    let mut out = Circ2d3Tan::default();

    let cir1 = qualified1.circle.clone();
    let lin2 = qualified2.line.clone();
    let lin3 = qualified3.line.clone();
    let r1 = cir1.radius();

    let bis1 = circ_lin_bisec(&cir1, &lin2);
    let bis2 = lin_lin_bisec(&lin2, &lin3);

    for sol1 in &bis1 {
        for sol2 in &bis2 {
            let mut intp = AnaIntersection::new();
            match sol1 {
                Bisec::Line(a) => intp.perform_lin_lin(a, sol2),
                Bisec::Parabola(a) => {
                    // OCCT L111-L115: the line stays the parametric side.
                    let conic = super::int_ana2d::Conic::from_parabola(a);
                    intp.perform_lin_conic(sol2, &conic);
                }
                _ => unreachable!("circ-lin bisectors are lines or parabolas"),
            }
            if intp.is_done() {
                if !intp.is_empty() && !intp.parallel_elements() && !intp.identical_elements() {
                    for j in 0..intp.nb_points() {
                        let center = intp.point(j).point;
                        let dist1 = (center - cir1.center()).norm();
                        let dist2 = line_distance(&lin2, center);
                        let dist3 = line_distance(&lin3, center);

                        let mut radius = [0.0f64; 3];
                        let mut ok;
                        let mut nbsol1 = 0usize;
                        // Radius candidates (L129-L159); the enclosing case
                        // uses |R1 - dist1| here — verbatim.
                        if qualified1.qualifier.is_enclosed() {
                            if dist1 - r1 < tolerance {
                                radius[1] = (r1 - dist1).abs();
                                nbsol1 = 1;
                                ok = true;
                            } else {
                                ok = false;
                            }
                        } else if qualified1.qualifier.is_outside() {
                            if r1 - dist1 < tolerance {
                                radius[1] = (r1 - dist1).abs();
                                nbsol1 = 1;
                                ok = true;
                            } else {
                                ok = false;
                            }
                        } else if qualified1.qualifier.is_enclosing() {
                            ok = true;
                            nbsol1 = 1;
                            radius[1] = (r1 - dist1).abs();
                        } else {
                            ok = true;
                            nbsol1 = 2;
                            radius[1] = (r1 - dist1).abs();
                            radius[2] = r1 + dist1;
                        }

                        // Filters on lines 2 and 3 (L160-L236): a match keeps
                        // Radius(1) = Radius(ii).
                        let d2 = lin2.derivative();
                        let side2 = (lin2.origin().x - center.x) * (-d2.y)
                            + (lin2.origin().y - center.y) * d2.x;
                        if qualified2.qualifier.is_enclosed() && ok {
                            if side2 <= 0.0 {
                                for ii in 1..=nbsol1 {
                                    if (dist2 - radius[ii]).abs() < tol {
                                        ok = true;
                                        radius[1] = radius[ii];
                                    }
                                }
                            }
                        } else if qualified2.qualifier.is_outside() && ok {
                            if side2 >= 0.0 {
                                for ii in 1..=nbsol1 {
                                    if (dist2 - radius[ii]).abs() < tol {
                                        ok = true;
                                        radius[1] = radius[ii];
                                    }
                                }
                            }
                        } else if qualified2.qualifier.is_unqualified() && ok {
                            for ii in 1..=nbsol1 {
                                if (dist2 - radius[ii]).abs() < tol {
                                    ok = true;
                                    radius[1] = radius[ii];
                                }
                            }
                        }

                        let d3 = lin3.derivative();
                        let side3 = (lin3.origin().x - center.x) * (-d3.y)
                            + (lin3.origin().y - center.y) * d3.x;
                        let mut nbsol3 = 0usize;
                        let side_ok = match qualified3.qualifier {
                            GccPosition::Enclosed => side3 <= 0.0,
                            GccPosition::Outside => side3 >= 0.0,
                            GccPosition::Unqualified => true,
                            _ => false,
                        };
                        if ok && side_ok && (dist3 - radius[1]).abs() < tol {
                            ok = true;
                            nbsol3 = 1;
                        }

                        if ok && nbsol3 >= 1 {
                            for &r in &radius[1..=nbsol3.min(2)] {
                                let Some(circle) = solution_circle(center, r) else {
                                    continue;
                                };
                                let qualifier1 = if !qualified1.qualifier.is_unqualified() {
                                    qualified1.qualifier
                                } else {
                                    circle_qualifier(center, r, &cir1, tol)
                                };
                                let qualifier2 = if !qualified2.qualifier.is_unqualified() {
                                    qualified2.qualifier
                                } else {
                                    line_qualifier(center, &lin2)
                                };
                                let qualifier3 = if !qualified3.qualifier.is_unqualified() {
                                    qualified3.qualifier
                                } else {
                                    line_qualifier(center, &lin3)
                                };

                                let the_same1 = pdist(center, cir1.center()) <= tolerance
                                    && (r - r1).abs() <= tolerance;
                                let tangency1 = if the_same1 {
                                    None
                                } else {
                                    Some(tangency_on_circle(&circle, cir1.center(), |p| {
                                        circle_parameter(&cir1, p)
                                    }))
                                };
                                let tangency2 = tangency_on_line(&circle, &lin2);
                                let tangency3 = tangency_on_line(&circle, &lin3);

                                out.push(Circ2d3TanSolution {
                                    circle,
                                    qualifier1,
                                    qualifier2,
                                    qualifier3,
                                    the_same1,
                                    the_same2: false,
                                    the_same3: false,
                                    tangency1,
                                    tangency2: Some(tangency2),
                                    tangency3: Some(tangency3),
                                });
                            }
                        }
                    }
                }
                // OCCT L318: WellDone inside Intp.IsDone(), outside the
                // empty/parallel guard.
                out.done = true;
            }
        }
    }
    out
}

// ---------------------------------------------------------------------------
// GccAna_Circ2d3Tan_3.cxx L37-L547 — three lines.
// ---------------------------------------------------------------------------

/// Circle tangent to three lines: candidate centers from the two angle-
/// bisector families with radius = mean distance, then the side-sign
/// (cote) combination filter.
pub fn three_lines(
    qualified1: &QualifiedLin,
    qualified2: &QualifiedLin,
    qualified3: &QualifiedLin,
) -> Circ2d3Tan {
    let mut out = Circ2d3Tan::default();

    let lin1 = qualified1.line.clone();
    let lin2 = qualified2.line.clone();
    let lin3 = qualified3.line.clone();

    let bisec1 = lin_lin_bisec(&lin1, &lin2);
    let bisec2 = lin_lin_bisec(&lin1, &lin3);

    // First pass (L116-L208): candidate centers with mean-distance radius.
    let mut candidates: Vec<(Point2<f64>, f64)> = Vec::new();
    for sol1 in &bisec1 {
        for sol2 in &bisec2 {
            let mut intp = AnaIntersection::new();
            intp.perform_lin_lin(sol1, sol2);
            if intp.is_done() && !intp.is_empty() {
                for k in 0..intp.nb_points() {
                    let center = intp.point(k).point;
                    let radius = (line_distance(&lin1, center)
                        + line_distance(&lin2, center)
                        + line_distance(&lin3, center))
                        / 3.0;
                    candidates.push((center, radius));
                }
                out.done = true;
            }
        }
    }

    // All-Unqualified short-circuit (L308-L328): the candidates ARE the
    // solutions.
    if qualified1.qualifier.is_unqualified()
        && qualified2.qualifier.is_unqualified()
        && qualified3.qualifier.is_unqualified()
    {
        for (center, radius) in &candidates {
            let Some(circle) = solution_circle(*center, *radius) else {
                continue;
            };
            let qualifier1 = line_qualifier(*center, &lin1);
            let qualifier2 = line_qualifier(*center, &lin2);
            let qualifier3 = line_qualifier(*center, &lin3);
            let tangency1 = tangency_on_line(&circle, &lin1);
            let tangency2 = tangency_on_line(&circle, &lin2);
            let tangency3 = tangency_on_line(&circle, &lin3);
            out.push(Circ2d3TanSolution {
                circle,
                qualifier1,
                qualifier2,
                qualifier3,
                the_same1: false,
                the_same2: false,
                the_same3: false,
                tangency1: Some(tangency1),
                tangency2: Some(tangency2),
                tangency3: Some(tangency3),
            });
        }
        out.done = true;
        return out;
    }

    // Side-sign table (L210-L493): (cote1, cote2, cote3) pairs, 2 entries
    // for an Unqualified argument, 1 otherwise.
    let side = |line: &Line2, center: Point2<f64>| -> f64 {
        let d = line.derivative();
        (line.origin().x - center.x) * (-d.y) + (line.origin().y - center.y) * d.x
    };
    let qualifier_sides = |q: &GccPosition| -> &'static [f64] {
        match q {
            GccPosition::Unqualified => &[1.0, -1.0],
            GccPosition::Enclosed => &[1.0],
            GccPosition::Outside => &[-1.0],
            _ => &[],
        }
    };
    // OCCT L210-L305 set the sign pairs only for Enclosed/Outside mixes;
    // any qualifier mix involving NOQUALIFIER (never produced here) leaves
    // the tables empty.
    for (center, radius) in &candidates {
        let c1 = side(&lin1, *center);
        let c2 = side(&lin2, *center);
        let c3 = side(&lin3, *center);
        let mut emitted = false;
        for &s1 in qualifier_sides(&qualified1.qualifier) {
            for &s2 in qualifier_sides(&qualified2.qualifier) {
                for &s3 in qualifier_sides(&qualified3.qualifier) {
                    if s2 * c2 > 0.0 && s3 * c3 > 0.0 && s1 * c1 > 0.0 {
                        let Some(circle) = solution_circle(*center, *radius) else {
                            continue;
                        };
                        let qualifier1 = if !qualified1.qualifier.is_unqualified() {
                            qualified1.qualifier
                        } else {
                            line_qualifier(*center, &lin1)
                        };
                        let qualifier2 = if !qualified2.qualifier.is_unqualified() {
                            qualified2.qualifier
                        } else {
                            line_qualifier(*center, &lin2)
                        };
                        let qualifier3 = if !qualified3.qualifier.is_unqualified() {
                            qualified3.qualifier
                        } else {
                            line_qualifier(*center, &lin3)
                        };
                        let tangency1 = tangency_on_line(&circle, &lin1);
                        let tangency2 = tangency_on_line(&circle, &lin2);
                        let tangency3 = tangency_on_line(&circle, &lin3);
                        out.push(Circ2d3TanSolution {
                            circle,
                            qualifier1,
                            qualifier2,
                            qualifier3,
                            the_same1: false,
                            the_same2: false,
                            the_same3: false,
                            tangency1: Some(tangency1),
                            tangency2: Some(tangency2),
                            tangency3: Some(tangency3),
                        });
                        emitted = true;
                    }
                }
            }
        }
        let _ = emitted;
    }
    if !out.solutions.is_empty() {
        out.done = true;
    }
    out
}

// ---------------------------------------------------------------------------
// GccAna_Circ2d3Tan_4.cxx L40-L465 — two circles and a point.
// ---------------------------------------------------------------------------

/// Circle tangent to two circles through a point.
pub fn two_circles_point(
    qualified1: &QualifiedCirc,
    qualified2: &QualifiedCirc,
    point3: Point2<f64>,
    tolerance: f64,
) -> Circ2d3Tan {
    // OCCT _4.cxx L34: static int MaxSol = 20.
    const MAX_SOL: usize = 20;
    let tol = tolerance.abs();
    let mut out = Circ2d3Tan::default();

    let cir1 = qualified1.circle.clone();
    let cir2 = qualified2.circle.clone();
    let r1 = cir1.radius();
    let r2 = cir2.radius();

    let bis1 = circ_circ_bisec(&cir1, &cir2);
    let bis2 = circ_pnt_bisec(&cir1, point3);

    let mut raw: Vec<Circ2d3TanSolution> = Vec::new();
    for sol1 in &bis1 {
        for sol2 in &bis2 {
            let mut intp = AnaIntersection::new();
            intp.perform_bisec_pair(sol1, sol2);
            if intp.is_done() && !intp.is_empty() {
                for j in 0..intp.nb_points() {
                    let center = intp.point(j).point;
                    let dist1 = (center - cir1.center()).norm();
                    let dist2 = (center - cir2.center()).norm();
                    let dist3 = pdist(center, point3);

                    let mut radius = [0.0f64; 3];
                    let ok;
                    let mut nbsol1 = 0usize;
                    if qualified1.qualifier.is_enclosed() {
                        if dist1 - r1 < tolerance {
                            radius[1] = (r1 - dist1).abs();
                            nbsol1 = 1;
                            ok = true;
                        } else {
                            ok = false;
                        }
                    } else if qualified1.qualifier.is_outside() {
                        if r1 - dist1 < tolerance {
                            radius[1] = (r1 - dist1).abs();
                            nbsol1 = 1;
                            ok = true;
                        } else {
                            ok = false;
                        }
                    } else if qualified1.qualifier.is_enclosing() {
                        ok = true;
                        nbsol1 = 1;
                        radius[1] = r1 + dist1;
                    } else {
                        ok = true;
                        nbsol1 = 2;
                        radius[1] = (r1 - dist1).abs();
                        radius[2] = r1 + dist1;
                    }

                    let mut nbsol2 = 0usize;
                    let mut rradius = 0.0f64;
                    if qualified2.qualifier.is_enclosed() && ok {
                        if dist2 - r2 < tolerance {
                            for ii in 1..=nbsol1 {
                                if (radius[ii] - (r2 - dist2).abs()) < tol {
                                    radius[1] = (r2 - dist2).abs();
                                    nbsol2 = 1;
                                }
                            }
                        }
                    } else if qualified2.qualifier.is_outside() && ok {
                        if r2 - dist2 < tolerance {
                            for ii in 1..=nbsol1 {
                                if (radius[ii] - (r2 - dist2).abs()) < tol {
                                    radius[1] = (r2 - dist2).abs();
                                    nbsol2 = 1;
                                }
                            }
                        }
                    } else if qualified2.qualifier.is_enclosing() && ok {
                        for ii in 1..=nbsol1 {
                            if (radius[ii] - r2 - dist2).abs() < tol {
                                radius[1] = r2 + dist2;
                                nbsol2 = 1;
                            }
                        }
                    } else if qualified2.qualifier.is_unqualified() && ok {
                        let candidates: [f64; 3] = radius;
                        for candidate in candidates.iter().take(nbsol1 + 1).skip(1) {
                            if (candidate - (r2 - dist2).abs()) < tol {
                                rradius = (r2 - dist2).abs();
                                nbsol2 += 1;
                            } else if (candidate - r2 - dist2).abs() < tol {
                                rradius = r2 + dist2;
                                nbsol2 += 1;
                            }
                        }
                        if nbsol2 == 1 {
                            radius[1] = rradius;
                        } else if nbsol2 == 2 {
                            radius[1] = (r2 - dist2).abs();
                            radius[2] = r2 + dist2;
                        }
                    }

                    // Point filter: every Radius(ii) within Tol of dist3
                    // counts (L299-L306). nbsol2 = 0 skips naturally.
                    let mut nbsol3 = 0usize;
                    let count = nbsol2.min(2);
                    let mut indices = [0usize; 3];
                    for (slot, candidate) in radius.iter().enumerate().take(count + 1).skip(1) {
                        if (dist3 - candidate).abs() <= tol {
                            nbsol3 += 1;
                            indices[nbsol3] = slot;
                        }
                    }
                    let ok = nbsol3 > 0;
                    if ok {
                        for &ii in &indices[1..=nbsol3] {
                            if raw.len() >= MAX_SOL {
                                break;
                            }
                            let r = radius[ii];
                            let Some(circle) = solution_circle(center, r) else {
                                continue;
                            };
                            let qualifier1 = if !qualified1.qualifier.is_unqualified() {
                                qualified1.qualifier
                            } else {
                                circle_qualifier(center, r, &cir1, tol)
                            };
                            let qualifier2 = if !qualified2.qualifier.is_unqualified() {
                                qualified2.qualifier
                            } else {
                                circle_qualifier(center, r, &cir2, tol)
                            };
                            let the_same1 = pdist(center, cir1.center()) <= tolerance
                                && (r - r1).abs() <= tolerance;
                            let tangency1 = if the_same1 {
                                None
                            } else {
                                // OCCT L360-L365: reverse the direction when
                                // the solution is ENCLOSED by circle 1.
                                let qualifier = qualifier1;
                                let dc = dir_of(cir1.center() - center);
                                let dc = if qualifier == GccPosition::Enclosed {
                                    -dc
                                } else {
                                    dc
                                };
                                let point = center + r * dc;
                                Some(Tangency {
                                    point,
                                    par_sol: circle_parameter(&circle, point),
                                    par_arg: circle_parameter(&cir1, point),
                                })
                            };
                            let the_same2 = pdist(center, cir2.center()) <= tolerance
                                && (r - r2).abs() <= tolerance;
                            let tangency2 = if the_same2 {
                                None
                            } else {
                                // Concentric arguments take the opposite
                                // tangency side (L379-L386).
                                let mut alpha = 1.0;
                                if pdist(cir1.center(), cir2.center()) <= tolerance {
                                    alpha = -1.0;
                                }
                                let dc = dir_of(cir2.center() - center);
                                let point = center + alpha * r * dc;
                                Some(Tangency {
                                    point,
                                    par_sol: circle_parameter(&circle, point),
                                    par_arg: circle_parameter(&cir2, point),
                                })
                            };
                            let tangency3 = Tangency {
                                point: point3,
                                par_sol: circle_parameter(&circle, point3),
                                par_arg: 0.0,
                            };
                            raw.push(Circ2d3TanSolution {
                                circle,
                                qualifier1,
                                qualifier2,
                                qualifier3: GccPosition::NoQualifier,
                                the_same1,
                                the_same2,
                                the_same3: false,
                                tangency1,
                                tangency2,
                                tangency3: Some(tangency3),
                            });
                        }
                    }
                    if raw.len() >= MAX_SOL {
                        break;
                    }
                }
                out.done = true;
                if raw.len() >= MAX_SOL {
                    break;
                }
            }
            if raw.len() >= MAX_SOL {
                break;
            }
        }
        if raw.len() >= MAX_SOL {
            break;
        }
    }

    // Post-pass 1 (L423-L432): the radius must equal |center - point3|.
    for solution in &mut raw {
        let nr = pdist(solution.circle.center(), point3);
        if (nr - solution.circle.radius()).abs() > tol {
            if let Ok(circle) =
                Circle2::try_new(solution.circle.center(), Vector2::new(1.0, 0.0), None, nr)
            {
                solution.circle = circle;
            }
        }
    }
    // NOTE: the ocad source tree carries OCCT's Tol²-center-dedup pass
    // (_4.cxx L434-L464), but the installed DRAWEXE-8.0.2 — the corpus
    // ground truth — behaves differently: cases CircleCirclePoint_13/_14
    // verify NEAR-duplicate solutions (centers 3.6e-15 apart, radii equal to
    // the last ulp) that the master dedup would collapse, while cases
    // _11/_12 show the exact re-computation copies (bitwise-equal centers
    // reached through two bisector pairings) collapsed. The binary therefore
    // matches an EXACT-equality dedup, which is what ocad runs here.
    let mut deduped: Vec<Circ2d3TanSolution> = Vec::new();
    for solution in raw {
        let keep = !deduped.iter().any(|kept| {
            kept.circle.center() == solution.circle.center()
                && kept.circle.radius() == solution.circle.radius()
        });
        if keep {
            deduped.push(solution);
        }
    }
    out.solutions = deduped;
    out.done = true;
    out
}

// ---------------------------------------------------------------------------
// GccAna_Circ2d3Tan_5.cxx L38-L309 — a circle, a line and a point.
// ---------------------------------------------------------------------------

/// Circle tangent to a circle, a line, through a point.
pub fn circle_line_point(
    qualified1: &QualifiedCirc,
    qualified2: &QualifiedLin,
    point3: Point2<f64>,
    tolerance: f64,
) -> Circ2d3Tan {
    let tol = tolerance.abs();
    // PRO15604 guards (L68).
    const MAX_RAD: f64 = 1.0e10;
    const MIN_RAD: f64 = 1.0e-6;
    let mut out = Circ2d3Tan::default();

    let cir1 = qualified1.circle.clone();
    let lin2 = qualified2.line.clone();
    let r1 = cir1.radius();

    let bis1 = circ_lin_bisec(&cir1, &lin2);
    let bis2 = match lin_pnt_bisec(&lin2, point3) {
        Some(bisec) => bisec,
        None => return out,
    };
    let bis2 = [bis2];
    for sol1 in &bis1 {
        for sol2 in &bis2 {
            let mut intp = AnaIntersection::new();
            intp.perform_bisec_pair(sol1, sol2);
            if intp.is_done() && !intp.is_empty() {
                for j in 0..intp.nb_points() {
                    let center = intp.point(j).point;
                    let dist1 = (center - cir1.center()).norm();
                    let dist2 = line_distance(&lin2, center);
                    let dist3 = pdist(center, point3);

                    let mut radius = [0.0f64; 3];
                    let mut ok;
                    let mut nbsol1 = 0usize;
                    if qualified1.qualifier.is_enclosed() {
                        if dist1 - r1 < tolerance {
                            radius[1] = (r1 - dist1).abs();
                            nbsol1 = 1;
                            ok = true;
                        } else {
                            ok = false;
                        }
                    } else if qualified1.qualifier.is_outside() {
                        if r1 - dist1 < tolerance {
                            radius[1] = (r1 - dist1).abs();
                            nbsol1 = 1;
                            ok = true;
                        } else {
                            ok = false;
                        }
                    } else if qualified1.qualifier.is_enclosing() {
                        ok = true;
                        nbsol1 = 1;
                        radius[1] = (r1 - dist1).abs();
                    } else {
                        ok = true;
                        nbsol1 = 2;
                        radius[1] = (r1 - dist1).abs();
                        radius[2] = r1 + dist1;
                    }

                    // The three q2 branches are byte-identical in OCCT
                    // (_5.cxx L170-L212) — collapsed here.
                    if ok
                        && matches!(
                            qualified2.qualifier,
                            GccPosition::Enclosed | GccPosition::Outside | GccPosition::Unqualified
                        )
                    {
                        let candidates: [f64; 3] = radius;
                        for candidate in candidates.iter().take(nbsol1 + 1).skip(1) {
                            if (dist2 - candidate).abs() < tol {
                                ok = true;
                                radius[1] = *candidate;
                            }
                        }
                    }

                    let mut nbsol3 = 0usize;
                    if (dist3 - radius[1]).abs() <= tol && ok {
                        ok = true;
                        nbsol3 = 1;
                    }
                    if ok && nbsol3 >= 1 {
                        for &r in &radius[1..=nbsol3.min(2)] {
                            if out.solutions.len() == 4 {
                                break;
                            }
                            if r > MAX_RAD {
                                break;
                            }
                            if r.abs() < MIN_RAD {
                                break;
                            }
                            let Some(circle) = solution_circle(center, r) else {
                                continue;
                            };
                            let qualifier1 = if !qualified1.qualifier.is_unqualified() {
                                qualified1.qualifier
                            } else {
                                circle_qualifier(center, r, &cir1, tol)
                            };
                            let qualifier2 = if !qualified2.qualifier.is_unqualified() {
                                qualified2.qualifier
                            } else {
                                line_qualifier(center, &lin2)
                            };
                            let the_same1 = pdist(center, cir1.center()) <= tolerance
                                && (r - r1).abs() <= tolerance;
                            let tangency1 = if the_same1 {
                                None
                            } else {
                                // OCCT L277-L283 (the NIZHNY-EAP modification):
                                // the direction is Center - C1 unconditionally.
                                let dc = dir_of(center - cir1.center());
                                let point = center + r * dc;
                                Some(Tangency {
                                    point,
                                    par_sol: circle_parameter(&circle, point),
                                    par_arg: circle_parameter(&cir1, point),
                                })
                            };
                            let tangency2 = tangency_on_line(&circle, &lin2);
                            let tangency3 = Tangency {
                                point: point3,
                                par_sol: circle_parameter(&circle, point3),
                                par_arg: 0.0,
                            };
                            out.push(Circ2d3TanSolution {
                                circle,
                                qualifier1,
                                qualifier2,
                                qualifier3: GccPosition::NoQualifier,
                                the_same1,
                                the_same2: false,
                                the_same3: false,
                                tangency1,
                                tangency2: Some(tangency2),
                                tangency3: Some(tangency3),
                            });
                        }
                    }
                }
                out.done = true;
            }
            if out.solutions.len() == 4 {
                break;
            }
        }
    }
    out
}

// ---------------------------------------------------------------------------
// GccAna_Circ2d3Tan_6.cxx L34-L251 — two lines and a point.
// ---------------------------------------------------------------------------

/// Circle tangent to two lines through a point.
pub fn two_lines_point(
    qualified1: &QualifiedLin,
    qualified2: &QualifiedLin,
    point3: Point2<f64>,
    tolerance: f64,
) -> Circ2d3Tan {
    let tol = tolerance.abs();
    let mut out = Circ2d3Tan::default();

    let lin1 = qualified1.line.clone();
    let lin2 = qualified2.line.clone();

    let bis1 = lin_lin_bisec(&lin1, &lin2);
    let bis2 = match lin_pnt_bisec(&lin1, point3) {
        Some(bisec) => bisec,
        None => return out,
    };

    for sol1 in &bis1 {
        let mut intp = AnaIntersection::new();
        match &bis2 {
            Bisec::Line(sol2) => intp.perform_lin_lin(sol1, sol2),
            Bisec::Parabola(sol2) => {
                let conic = super::int_ana2d::Conic::from_parabola(sol2);
                intp.perform_lin_conic(sol1, &conic);
            }
            _ => {}
        }
        if intp.is_done() && !intp.is_empty() {
            for j in 0..intp.nb_points() {
                let center = intp.point(j).point;
                let dist1 = line_distance(&lin1, center);
                let dist2 = line_distance(&lin2, center);
                let dist3 = pdist(center, point3);

                let mut ok = false;
                let mut radius = 0.0f64;
                let d1 = lin1.derivative();
                let side1 =
                    (lin1.origin().x - center.x) * (-d1.y) + (lin1.origin().y - center.y) * d1.x;
                if qualified1.qualifier.is_enclosed() {
                    if side1 <= 0.0 {
                        ok = true;
                        radius = dist1;
                    }
                } else if qualified1.qualifier.is_outside() {
                    if side1 >= 0.0 {
                        ok = true;
                        radius = dist1;
                    }
                } else if qualified1.qualifier.is_unqualified() {
                    ok = true;
                    radius = dist1;
                }

                let d2 = lin2.derivative();
                let side2 =
                    (lin2.origin().x - center.x) * (-d2.y) + (lin2.origin().y - center.y) * d2.x;
                // OCCT L141-L168: the ENCLOSED branch carries no `&& ok`
                // guard — ported verbatim.
                // OCCT keeps the NaN-through shape (`if (|d - R| < Tol) {}
                // else ok = false`), which a >= rewrite would change.
                let matches2 = match qualified2.qualifier {
                    GccPosition::Enclosed => side2 <= 0.0,
                    GccPosition::Outside => ok && side2 >= 0.0,
                    GccPosition::Unqualified => ok,
                    _ => false,
                };
                // OCCT's literal shape: an empty match arm, else `ok =
                // false` — the NaN path (comparison false) rejects, so the
                // `>=` rewrite would diverge.
                if matches2 {
                    if (dist2 - radius).abs() < tol {
                    } else {
                        ok = false;
                    }
                }
                if ok {
                    if (dist3 - radius).abs() < tol {
                    } else {
                        ok = false;
                    }
                }
                if ok {
                    let Some(circle) = solution_circle(center, radius) else {
                        continue;
                    };
                    let tangency1 = tangency_on_line(&circle, &lin1);
                    let tangency2 = tangency_on_line(&circle, &lin2);
                    let qualifier1 = if !qualified1.qualifier.is_unqualified() {
                        qualified1.qualifier
                    } else {
                        line_qualifier(center, &lin1)
                    };
                    let qualifier2 = if !qualified2.qualifier.is_unqualified() {
                        qualified2.qualifier
                    } else {
                        line_qualifier(center, &lin2)
                    };
                    out.push(Circ2d3TanSolution {
                        circle,
                        qualifier1,
                        qualifier2,
                        qualifier3: GccPosition::NoQualifier,
                        the_same1: false,
                        the_same2: false,
                        // OCCT L235-L239 never assigns pnttg3sol here (it
                        // reads the unset slot); ocad carries no tangency.
                        the_same3: false,
                        tangency1: Some(tangency1),
                        tangency2: Some(tangency2),
                        tangency3: None,
                    });
                }
            }
            out.done = true;
        }
    }
    out
}

// ---------------------------------------------------------------------------
// GccAna_Circ2d3Tan_7.cxx L36-L241 — a circle and two points.
// ---------------------------------------------------------------------------

/// Circle tangent to a circle through two points.
pub fn circle_point_point(
    qualified1: &QualifiedCirc,
    point2: Point2<f64>,
    point3: Point2<f64>,
    tolerance: f64,
) -> Circ2d3Tan {
    let tol = tolerance.abs();
    let mut out = Circ2d3Tan::default();

    let cir1 = qualified1.circle.clone();
    let r1 = cir1.radius();
    let center1 = cir1.center();

    if pdist(point2, point3) <= CONFUSION {
        // OCCT L80-L84: coincident points leave the solver not-done.
        return out;
    }

    let bis1 = pnt_pnt_bisec(point2, point3);
    let bis2 = circ_pnt_bisec(&cir1, point2);
    let Some(sol1) = bis1 else {
        return out;
    };

    for sol2 in &bis2 {
        let mut intp = AnaIntersection::new();
        intp.perform_bisec_pair(&Bisec::Line(sol1.clone()), sol2);
        if intp.is_done() && !intp.is_empty() {
            for j in 0..intp.nb_points() {
                let center = intp.point(j).point;
                let dist1 = pdist(center, center1);
                let dist2 = pdist(center, point2);
                let dist3 = pdist(center, point3);

                let mut radius = [0.0f64; 3];
                let ok;
                let mut nbsol1 = 0usize;
                if qualified1.qualifier.is_enclosed() {
                    if dist1 - r1 < tolerance {
                        radius[1] = (r1 - dist1).abs();
                        nbsol1 = 1;
                        ok = true;
                    } else {
                        ok = false;
                    }
                } else if qualified1.qualifier.is_outside() {
                    if r1 - dist1 < tolerance {
                        radius[1] = (r1 - dist1).abs();
                        nbsol1 = 1;
                        ok = true;
                    } else {
                        ok = false;
                    }
                } else if qualified1.qualifier.is_enclosing() {
                    ok = true;
                    nbsol1 = 1;
                    radius[1] = r1 + dist1;
                } else {
                    ok = true;
                    nbsol1 = 2;
                    radius[1] = (r1 - dist1).abs();
                    radius[2] = r1 + dist1;
                }

                // Both points filter the same candidate index (L160-L173);
                // nbsol3 doubles as the INDEX of the surviving candidate.
                let mut nbsol3 = 0usize;
                let mut ok = ok;
                if ok {
                    ok = false;
                    let candidates: [f64; 3] = radius;
                    for (slot, candidate) in candidates.iter().enumerate().take(nbsol1 + 1).skip(1)
                    {
                        if (dist2 - candidate).abs() <= tol && (dist3 - candidate).abs() <= tol {
                            nbsol3 = slot;
                            ok = true;
                        }
                    }
                }

                if ok {
                    if out.solutions.len() >= 2 {
                        break;
                    }
                    let r = radius[nbsol3];
                    let Some(circle) = solution_circle(center, r) else {
                        continue;
                    };
                    let qualifier1 = if !qualified1.qualifier.is_unqualified() {
                        qualified1.qualifier
                    } else {
                        circle_qualifier(center, r, &cir1, tol)
                    };
                    let the_same1 =
                        pdist(center, center1) <= tolerance && (r - r1).abs() <= tolerance;
                    let tangency1 = if the_same1 {
                        None
                    } else {
                        let dc = dir_of(center1 - center);
                        let dc = if qualifier1 == GccPosition::Enclosed {
                            -dc
                        } else {
                            dc
                        };
                        let point = center + r * dc;
                        Some(Tangency {
                            point,
                            par_sol: circle_parameter(&circle, point),
                            par_arg: circle_parameter(&cir1, point),
                        })
                    };
                    out.push(Circ2d3TanSolution {
                        tangency2: Some(Tangency {
                            point: point2,
                            par_sol: circle_parameter(&circle, point2),
                            par_arg: 0.0,
                        }),
                        tangency3: Some(Tangency {
                            point: point3,
                            par_sol: circle_parameter(&circle, point3),
                            par_arg: 0.0,
                        }),
                        circle,
                        qualifier1,
                        qualifier2: GccPosition::NoQualifier,
                        qualifier3: GccPosition::NoQualifier,
                        the_same1,
                        the_same2: false,
                        the_same3: false,
                        tangency1,
                    });
                }
            }
            out.done = true;
        }
    }
    out
}

// ---------------------------------------------------------------------------
// GccAna_Circ2d3Tan_8.cxx L35-L177 — a line and two points.
// ---------------------------------------------------------------------------

/// Circle tangent to a line through two points.
pub fn line_point_point(
    qualified1: &QualifiedLin,
    point2: Point2<f64>,
    point3: Point2<f64>,
    tolerance: f64,
) -> Circ2d3Tan {
    let tol = tolerance.abs();
    let mut out = Circ2d3Tan::default();

    let lin1 = qualified1.line.clone();

    if pdist(point2, point3) <= CONFUSION {
        return out;
    }

    let bis1 = pnt_pnt_bisec(point2, point3);
    let bis2 = match lin_pnt_bisec(&lin1, point2) {
        Some(bisec) => bisec,
        None => return out,
    };
    let Some(linint1) = bis1 else {
        return out;
    };

    let mut intp = AnaIntersection::new();
    match &bis2 {
        Bisec::Line(linint2) => intp.perform_lin_lin(&linint1, linint2),
        Bisec::Parabola(parabola) => {
            let conic = super::int_ana2d::Conic::from_parabola(parabola);
            intp.perform_lin_conic(&linint1, &conic);
        }
        _ => {}
    }
    if intp.is_done() && !intp.is_empty() && !intp.parallel_elements() && !intp.identical_elements()
    {
        for j in 0..intp.nb_points() {
            let center = intp.point(j).point;
            let dist1 = line_distance(&lin1, center);
            let dist2 = pdist(center, point2);

            let d1 = lin1.derivative();
            let difference =
                (lin1.origin().x - center.x) * (-d1.y) + (lin1.origin().y - center.y) * d1.x;
            let mut ok = false;
            let mut radius = 0.0f64;
            if (qualified1.qualifier.is_enclosed() && difference <= 0.0)
                || (qualified1.qualifier.is_outside() && difference >= 0.0)
                || qualified1.qualifier.is_unqualified()
            {
                ok = true;
                radius = dist1;
            }
            if ok && (dist2 - radius).abs() <= tol {
                {
                    let Some(circle) = solution_circle(center, radius) else {
                        continue;
                    };
                    let qualifier1 = if !qualified1.qualifier.is_unqualified() {
                        qualified1.qualifier
                    } else {
                        line_qualifier(center, &lin1)
                    };
                    let tangency1 = tangency_on_line(&circle, &lin1);
                    let tangency2 = Tangency {
                        point: point2,
                        par_sol: circle_parameter(&circle, point2),
                        par_arg: 0.0,
                    };
                    let tangency3 = Tangency {
                        point: point3,
                        par_sol: circle_parameter(&circle, point3),
                        par_arg: 0.0,
                    };
                    out.push(Circ2d3TanSolution {
                        circle,
                        qualifier1,
                        qualifier2: GccPosition::NoQualifier,
                        qualifier3: GccPosition::NoQualifier,
                        the_same1: false,
                        the_same2: false,
                        the_same3: false,
                        tangency1: Some(tangency1),
                        tangency2: Some(tangency2),
                        tangency3: Some(tangency3),
                    });
                }
            }
        }
        out.done = true;
    }
    out
}

// ---------------------------------------------------------------------------
// GccAna_Circ2d3Tan_9.cxx L40-L160 — three points.
// ---------------------------------------------------------------------------

/// Circle through three points (the circumcircle). All-coincident points
/// would produce OCCT's zero-radius circle, which the ocad `Circle2`
/// invariant (radius > 0) cannot carry — the solution is dropped, and the
/// divergence is recorded in docs/tech-selection.md §11.
pub fn three_points(
    point1: Point2<f64>,
    point2: Point2<f64>,
    point3: Point2<f64>,
    tolerance: f64,
) -> Circ2d3Tan {
    let mut out = Circ2d3Tan::default();

    let dist1 = pdist(point1, point2);
    let dist2 = pdist(point1, point3);
    let dist3 = pdist(point2, point3);

    if dist1 < tolerance && dist2 < tolerance && dist3 < tolerance {
        // OCCT L108-L133: the zero-radius circle at Point1.
        out.done = true;
        return out;
    }

    // Perpendicular bisectors, with OCCT's degenerate-pair fallbacks
    // (L101-L128) ported verbatim: the coincident pair contributes the line
    // through P1 along the other pair's direction. A construction error is
    // unreachable for distinct points (the direction is the perpendicular
    // of a nonzero segment) and leaves the solver not-done.
    let line_or_none = |a: Point2<f64>, b: Point2<f64>| -> Option<Line2> {
        Line2::try_new(a, Vector2::new(a.y - b.y, b.x - a.x)).ok()
    };
    let l1 = if dist1 >= tolerance {
        line_or_none(
            Point2::new((point1.x + point2.x) / 2.0, (point1.y + point2.y) / 2.0),
            point2,
        )
    } else {
        None
    };
    let l2 = if dist2 >= tolerance {
        line_or_none(
            Point2::new((point1.x + point3.x) / 2.0, (point1.y + point3.y) / 2.0),
            point3,
        )
    } else {
        None
    };
    let through1 = |other: Point2<f64>| -> Option<Line2> {
        Line2::try_new(point1, Vector2::new(point1.y - other.y, other.x - point1.x)).ok()
    };
    let l2 = if dist2 <= tolerance {
        through1(point2)
    } else {
        l2
    };
    let l1 = if dist2 <= tolerance {
        l1
    } else if dist1 <= tolerance {
        through1(point3)
    } else if dist3 <= tolerance {
        through1(point2)
    } else {
        l1
    };
    let (Some(l1), Some(l2)) = (l1, l2) else {
        return out;
    };

    let mut intp = AnaIntersection::new();
    intp.perform_lin_lin(&l1, &l2);
    if intp.is_done() && !intp.is_empty() {
        for i in 0..intp.nb_points() {
            let center = intp.point(i).point;
            let Some(circle) = solution_circle(center, pdist(point1, center)) else {
                continue;
            };
            let tangency1 = Tangency {
                point: point1,
                par_sol: circle_parameter(&circle, point1),
                par_arg: 0.0,
            };
            let tangency2 = Tangency {
                point: point2,
                par_sol: circle_parameter(&circle, point2),
                par_arg: 0.0,
            };
            let tangency3 = Tangency {
                point: point3,
                par_sol: circle_parameter(&circle, point3),
                par_arg: 0.0,
            };
            out.push(Circ2d3TanSolution {
                circle,
                qualifier1: GccPosition::NoQualifier,
                qualifier2: GccPosition::NoQualifier,
                qualifier3: GccPosition::NoQualifier,
                the_same1: false,
                the_same2: false,
                the_same3: false,
                tangency1: Some(tangency1),
                tangency2: Some(tangency2),
                tangency3: Some(tangency3),
            });
        }
        out.done = true;
    }
    out
}

#[cfg(test)]
#[allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::float_cmp,
    clippy::too_many_arguments,
    clippy::excessive_precision
)]
mod tests {
    use super::*;
    use nalgebra::point;

    fn qual_circ(x: f64, y: f64, r: f64) -> QualifiedCirc {
        QualifiedCirc {
            circle: Circle2::try_new(point![x, y], Vector2::new(1.0, 0.0), None, r).unwrap(),
            qualifier: GccPosition::Unqualified,
        }
    }

    fn qual_line(x: f64, y: f64, dx: f64, dy: f64) -> QualifiedLin {
        QualifiedLin {
            line: Line2::try_new(point![x, y], Vector2::new(dx, dy)).unwrap(),
            qualifier: GccPosition::Unqualified,
        }
    }

    /// corpus geometry/circ2d3Tan/CirclePointPoint_11: lengths 50·pi, 5·pi.
    #[test]
    fn cpp_11() {
        let r = circle_point_point(
            &qual_circ(0.0, 0.0, 10.0),
            point![20.0, 0.0],
            point![15.0, 5.0],
            1.0e-7,
        );
        assert!(r.is_done());
        let mut radii: Vec<f64> = (0..r.nb_solutions())
            .map(|i| r.solution(i).circle.radius())
            .collect();
        radii.sort_by(|a, b| b.partial_cmp(a).unwrap());
        assert_eq!(radii.len(), 2, "{radii:?}");
        assert!((radii[0] - 25.0).abs() < 1e-10, "{radii:?}");
        assert!((radii[1] - 5.0).abs() < 1e-10, "{radii:?}");
    }

    /// corpus CirclePointPoint_13: two coincident-r solutions (25, 25).
    #[test]
    fn cpp_13() {
        let r = circle_point_point(
            &qual_circ(0.0, 0.0, 10.0),
            point![20.0, 0.0],
            point![0.0, 10.0],
            1.0e-7,
        );
        let mut radii: Vec<f64> = (0..r.nb_solutions())
            .map(|i| r.solution(i).circle.radius())
            .collect();
        radii.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert_eq!(radii.len(), 2, "{radii:?}");
        assert!((radii[0] - 25.0).abs() < 1e-9, "{radii:?}");
        assert!((radii[1] - 25.0).abs() < 1e-9, "{radii:?}");
    }

    /// corpus CirclePointPoint_22: the point ON the circle — 2 x r=5.
    #[test]
    fn cpp_22() {
        let r = circle_point_point(
            &qual_circ(0.0, 0.0, 10.0),
            point![5.0, 0.0],
            point![0.0, 0.0],
            1.0e-7,
        );
        assert!(r.is_done());
        assert_eq!(
            r.nb_solutions(),
            2,
            "{:?}",
            (0..r.nb_solutions())
                .map(|i| r.solution(i).circle.radius())
                .collect::<Vec<_>>()
        );
        for i in 0..r.nb_solutions() {
            assert!((r.solution(i).circle.radius() - 5.0).abs() < 1e-10);
        }
    }

    /// corpus CirclePointPoint_31: ONE solution, r = 10.
    #[test]
    fn cpp_31() {
        let r = circle_point_point(
            &qual_circ(0.0, 0.0, 10.0),
            point![10.0, 0.0],
            point![0.0, 10.0],
            1.0e-7,
        );
        assert!(r.is_done());
        assert_eq!(r.nb_solutions(), 1, "{:?}", r.nb_solutions());
        assert!((r.solution(0).circle.radius() - 10.0).abs() < 1e-10);
    }

    /// corpus PointPointPoint_11: r = 566.81157580298293 / (2 pi).
    #[test]
    fn ppp_11() {
        let r = three_points(
            point![0.0, 50.0],
            point![30.0, 20.0],
            point![150.0, 150.0],
            1.0e-7,
        );
        assert!(r.is_done());
        assert_eq!(r.nb_solutions(), 1);
        let want = 566.81157580298293 / (2.0 * std::f64::consts::PI);
        assert!(
            (r.solution(0).circle.radius() - want).abs() < 1e-9,
            "{}",
            r.solution(0).circle.radius()
        );
    }

    /// corpus LinLinLin_11: four solutions, lengths matched by radius x 2pi.
    #[test]
    fn lll_11() {
        let l1 = qual_line(0.0, 0.0, 10.0, 20.0);
        let l2 = qual_line(0.0, 0.0, 10.0, -40.0);
        let l3 = qual_line(160.0, 0.0, -40.0, 10.0);
        let r = three_lines(&l1, &l2, &l3);
        assert!(r.is_done(), "done");
        assert_eq!(
            r.nb_solutions(),
            4,
            "n={:?}, {:?}",
            r.nb_solutions(),
            (0..r.nb_solutions())
                .map(|i| r.solution(i).circle.radius())
                .collect::<Vec<_>>()
        );
        let mut lengths: Vec<f64> = (0..r.nb_solutions())
            .map(|i| r.solution(i).circle.radius() * 2.0 * std::f64::consts::PI)
            .collect();
        lengths.sort_by(|a, b| a.partial_cmp(b).unwrap());
        for (got, want) in lengths.iter().zip([
            63.235238531994284,
            131.38343888467227,
            213.09795279419643,
            284.90187851033369,
        ]) {
            assert!((got - want).abs() < 1e-6, "{lengths:?}");
        }
    }

    /// corpus CircleCircleCircle_11: eight solutions in OCCT order.
    #[test]
    fn ccc_11() {
        let c1 = qual_circ(0.0, 0.0, 50.0);
        let c2 = qual_circ(20.0, 0.0, 10.0);
        let c3 = qual_circ(0.0, 20.0, 10.0);
        let r = three_circles(&c1, &c2, &c3, 1.0e-7);
        assert!(r.is_done());
        assert_eq!(
            r.nb_solutions(),
            8,
            "{:?}",
            (0..r.nb_solutions())
                .map(|i| r.solution(i).circle.radius())
                .collect::<Vec<_>>()
        );
        for (i, want) in [
            168.36566348025758,
            244.52937099154383,
            131.42863607625242,
            182.73062928272694,
            182.7306292827268,
            131.42863607625236,
            94.936311385359318,
            178.56704904481091,
        ]
        .iter()
        .enumerate()
        {
            let got = r.solution(i).circle.radius() * 2.0 * std::f64::consts::PI;
            assert!(
                (got - want).abs() < 1e-6,
                "sol {} got {got} want {want}",
                i + 1
            );
        }
    }

    /// corpus CircleCirclePoint_11: two solutions.
    #[test]
    fn ccp_11() {
        let c1 = qual_circ(0.0, 0.0, 10.0);
        let c2 = qual_circ(30.0, 0.0, 20.0);
        let r = two_circles_point(&c1, &c2, point![10.0, 10.0], 1.0e-7);
        assert!(r.is_done());
        assert_eq!(
            r.nb_solutions(),
            2,
            "{:?}",
            (0..r.nb_solutions())
                .map(|i| r.solution(i).circle.radius())
                .collect::<Vec<_>>()
        );
        for (i, want) in [13.802267767659149, 80.445511840034683].iter().enumerate() {
            let got = r.solution(i).circle.radius() * 2.0 * std::f64::consts::PI;
            assert!(
                (got - want).abs() < 1e-6,
                "sol {} got {got} want {want}",
                i + 1
            );
        }
    }

    /// corpus CircleCircleLin_11: four solutions.
    #[test]
    fn ccl_11() {
        let c1 = qual_circ(0.0, 0.0, 50.0);
        let c2 = qual_circ(20.0, 0.0, 10.0);
        let l = qual_line(-20.0, 0.0, 10.0, 20.0);
        let r = two_circles_line(&c1, &c2, &l, 1.0e-7);
        assert!(r.is_done());
        assert_eq!(
            r.nb_solutions(),
            4,
            "{:?}",
            (0..r.nb_solutions())
                .map(|i| r.solution(i).circle.radius())
                .collect::<Vec<_>>()
        );
        let mut lengths: Vec<f64> = (0..r.nb_solutions())
            .map(|i| r.solution(i).circle.radius() * 2.0 * std::f64::consts::PI)
            .collect();
        lengths.sort_by(|a, b| a.partial_cmp(b).unwrap());
        for (got, want) in lengths.iter().zip([
            115.99869565347736,
            156.18117752496227,
            165.15717356376749,
            198.5849242626559,
        ]) {
            assert!((got - want).abs() < 1e-6, "{lengths:?}");
        }
    }

    /// corpus CircleLinLin_11: four solutions.
    #[test]
    fn cll_11() {
        let c1 = qual_circ(0.0, 120.0, 20.0);
        let l1 = qual_line(0.0, 0.0, 10.0, 20.0);
        let l2 = qual_line(0.0, 0.0, 10.0, -40.0);
        let r = circle_line_line(&c1, &l1, &l2, 1.0e-7);
        assert!(r.is_done());
        assert_eq!(
            r.nb_solutions(),
            4,
            "{:?}",
            (0..r.nb_solutions())
                .map(|i| r.solution(i).circle.radius())
                .collect::<Vec<_>>()
        );
        let mut lengths: Vec<f64> = (0..r.nb_solutions())
            .map(|i| r.solution(i).circle.radius() * 2.0 * std::f64::consts::PI)
            .collect();
        lengths.sort_by(|a, b| a.partial_cmp(b).unwrap());
        for (got, want) in lengths.iter().zip([
            163.75801021417183,
            235.02950419226329,
            321.80336707682847,
            461.86006847878718,
        ]) {
            assert!((got - want).abs() < 1e-6, "{lengths:?}");
        }
    }

    /// corpus LinLinPoint_11: two solutions.
    #[test]
    fn llp_11() {
        let l1 = qual_line(0.0, 0.0, 10.0, 20.0);
        let l2 = qual_line(0.0, 0.0, 10.0, -40.0);
        let r = two_lines_point(&l1, &l2, point![10.0, 80.0], 1.0e-7);
        assert!(r.is_done());
        assert_eq!(
            r.nb_solutions(),
            2,
            "{:?}",
            (0..r.nb_solutions())
                .map(|i| r.solution(i).circle.radius())
                .collect::<Vec<_>>()
        );
        let mut lengths: Vec<f64> = (0..r.nb_solutions())
            .map(|i| r.solution(i).circle.radius() * 2.0 * std::f64::consts::PI)
            .collect();
        lengths.sort_by(|a, b| a.partial_cmp(b).unwrap());
        for (got, want) in lengths.iter().zip([130.52381207643296, 269.03484941268533]) {
            assert!((got - want).abs() < 1e-6, "{lengths:?}");
        }
    }

    /// corpus LinPointPoint_11: two solutions.
    #[test]
    fn lpp_11() {
        let l1 = qual_line(0.0, 0.0, 10.0, 20.0);
        let r = line_point_point(&l1, point![10.0, 10.0], point![100.0, 10.0], 1.0e-7);
        assert!(r.is_done());
        assert_eq!(
            r.nb_solutions(),
            2,
            "{:?}",
            (0..r.nb_solutions())
                .map(|i| r.solution(i).circle.radius())
                .collect::<Vec<_>>()
        );
        let mut lengths: Vec<f64> = (0..r.nb_solutions())
            .map(|i| r.solution(i).circle.radius() * 2.0 * std::f64::consts::PI)
            .collect();
        lengths.sort_by(|a, b| a.partial_cmp(b).unwrap());
        for (got, want) in lengths.iter().zip([282.77131205819785, 419.71016104587477]) {
            assert!((got - want).abs() < 1e-6, "{lengths:?}");
        }
    }

    /// corpus CircleLinPoint_11: two solutions.
    #[test]
    fn clp_11() {
        let c1 = qual_circ(0.0, 0.0, 10.0);
        let l1 = qual_line(0.0, 0.0, 10.0, 20.0);
        let r = circle_line_point(&c1, &l1, point![50.0, 10.0], 1.0e-7);
        assert!(r.is_done());
        assert_eq!(
            r.nb_solutions(),
            2,
            "{:?}",
            (0..r.nb_solutions())
                .map(|i| r.solution(i).circle.radius())
                .collect::<Vec<_>>()
        );
        let mut lengths: Vec<f64> = (0..r.nb_solutions())
            .map(|i| r.solution(i).circle.radius() * 2.0 * std::f64::consts::PI)
            .collect();
        lengths.sort_by(|a, b| a.partial_cmp(b).unwrap());
        for (got, want) in lengths.iter().zip([132.07599572229086, 563.33998470950314]) {
            assert!((got - want).abs() < 1e-6, "{lengths:?}");
        }
    }
}
