//! Analytic 2D intersections (`IntAna2d_AnaIntersection*.cxx`): one curve is
//! parameterized and substituted into the other's implicit quadratic
//! (`IntAna2d_Conic`), giving a polynomial whose real roots are the
//! intersections. Line/line, line/circle and circle/circle have direct
//! closed forms; line/conic is a quadratic, circle- and ellipse/conic are
//! trigonometric, parabola- and hyperbola/conic are quartics.
//!
//! Ported 1:1 from OCCT (including `MyDirectPolynomialRoots`' degenerate
//! retry and `Traitement_Points_Confondus`), Rust-native containers.

use nalgebra::{Point2, Vector2};
use ocad_geom::{Circle2, Ellipse2, Hyperbola2, Line2, Parabola2};
use ocad_math::direct_polynomial_roots::DirectPolynomialRoots;
use ocad_math::trigonometric_function_roots::TrigonometricFunctionRoots;

use super::bisec::Bisec;

/// OCCT `Precision::Confusion`.
pub(crate) const CONFUSION: f64 = 1.0e-7;
/// OCCT `gp::Resolution` (`Precision::Resolution`).
pub(crate) const RESOLUTION: f64 = 1.0e-12;

/// OCCT `Epsilon(value)` — one machine epsilon scaled by the reference.
fn epsilon_of(value: f64) -> f64 {
    f64::EPSILON * value.abs()
}

/// The implicit quadratic `A·x² + B·y² + 2C·xy + 2D·x + 2E·y + F = 0`
/// (`IntAna2d_Conic.hxx`).
#[derive(Debug, Clone, Copy)]
pub struct Conic {
    pub a: f64,
    pub b: f64,
    pub c: f64,
    pub d: f64,
    pub e: f64,
    pub f: f64,
}

/// The local frame of a parameterized curve (an OCCT `gp_Ax2d`).
#[derive(Debug, Clone, Copy)]
pub struct Frame {
    pub location: Point2<f64>,
    pub direction: Vector2<f64>,
}

impl Frame {
    fn from_parts(location: Point2<f64>, direction: Vector2<f64>) -> Self {
        let n = direction.norm();
        Frame {
            location,
            direction: direction / n,
        }
    }
}

impl Conic {
    /// `IntAna2d_Conic::IntAna2d_Conic(const gp_Lin2d&)` (Conic.cxx L23-L31):
    /// the line coefficients with `f` doubled into the `2E·y` convention.
    pub fn from_line(line: &Line2) -> Self {
        let (dx, dy) = (line.derivative().x, line.derivative().y);
        let (lx, ly) = (line.origin().x, line.origin().y);
        // gp_Lin2d::Coefficients: A = dy, B = -dx, C = -(A·lx + B·ly).
        let a_coef = dy;
        let b_coef = -dx;
        let c_coef = -(a_coef * lx + b_coef * ly);
        Conic {
            a: 0.0,
            b: 0.0,
            c: 0.0,
            d: a_coef,
            e: b_coef,
            f: 2.0 * c_coef,
        }
    }

    /// `IntAna2d_Conic(const gp_Circ2d&)` — the direct implicit circle
    /// (gp_Circ2d.hxx L255-L270).
    pub fn from_circle(circle: &Circle2) -> Self {
        let (xc, yc) = (circle.center().x, circle.center().y);
        Conic {
            a: 1.0,
            b: 1.0,
            c: 0.0,
            d: -xc,
            e: -yc,
            f: xc * xc + yc * yc - circle.radius() * circle.radius(),
        }
    }

    /// `gp_Trsf2d::SetTransformation(XAxis)` as a coefficient table: the
    /// global-to-local projection `(u, v) = T·(x, y, 1)`.
    fn transform_table(frame: &Frame) -> [f64; 6] {
        let (cx, cy) = (frame.direction.x, frame.direction.y);
        let (lx, ly) = (frame.location.x, frame.location.y);
        [cx, cy, -(cx * lx + cy * ly), -cy, cx, cy * lx - cx * ly]
    }

    /// `IntAna2d_Conic(const gp_Elips2d&)` (gp_Elips2d.cxx Coefficients).
    pub fn from_ellipse(ellipse: &Ellipse2) -> Self {
        let dmaj = ellipse.major_radius() * ellipse.major_radius();
        let dmin = ellipse.minor_radius() * ellipse.minor_radius();
        if dmin <= RESOLUTION && dmaj <= RESOLUTION {
            return Conic {
                a: 0.0,
                b: 0.0,
                c: 0.0,
                d: 0.0,
                e: 0.0,
                f: 0.0,
            };
        }
        let [t11, t12, t13, t21, t22, t23] =
            Self::transform_table(&Frame::from_parts(ellipse.center(), ellipse.x_dir()));
        if dmin <= RESOLUTION {
            Conic {
                a: t11 * t11,
                b: t12 * t12,
                c: t11 * t12,
                d: t11 * t13,
                e: t12 * t13,
                f: t13 * t13 - dmaj,
            }
        } else {
            Conic {
                a: t11 * t11 / dmaj + t21 * t21 / dmin,
                b: t12 * t12 / dmaj + t22 * t22 / dmin,
                c: t11 * t12 / dmaj + t21 * t22 / dmin,
                d: t11 * t13 / dmaj + t21 * t23 / dmin,
                e: t12 * t13 / dmaj + t22 * t23 / dmin,
                f: t13 * t13 / dmaj + t23 * t23 / dmin - 1.0,
            }
        }
    }

    /// `IntAna2d_Conic(const gp_Parab2d&)` (gp_Parab2d.cxx Coefficients).
    pub fn from_parabola(parabola: &Parabola2) -> Self {
        let p = 2.0 * parabola.focal();
        let [t11, t12, t13, t21, t22, t23] =
            Self::transform_table(&Frame::from_parts(parabola.vertex(), parabola.x_dir()));
        Conic {
            a: t21 * t21,
            b: t22 * t22,
            c: t21 * t22,
            d: t21 * t23 - p * t11,
            e: t22 * t23 - p * t12,
            f: t23 * t23 - 2.0 * p * t13,
        }
    }

    /// `IntAna2d_Conic(const gp_Hypr2d&)` (gp_Hypr2d.cxx Coefficients).
    pub fn from_hyperbola(hyperbola: &Hyperbola2) -> Self {
        let dmaj = hyperbola.major_radius() * hyperbola.major_radius();
        let dmin = hyperbola.minor_radius() * hyperbola.minor_radius();
        if dmin <= RESOLUTION && dmaj <= RESOLUTION {
            return Conic {
                a: 0.0,
                b: 0.0,
                c: 0.0,
                d: 0.0,
                e: 0.0,
                f: 0.0,
            };
        }
        let [t11, t12, t13, t21, t22, t23] =
            Self::transform_table(&Frame::from_parts(hyperbola.center(), hyperbola.x_dir()));
        if dmin <= RESOLUTION {
            Conic {
                a: t11 * t11,
                b: t12 * t12,
                c: t11 * t12,
                d: t11 * t13,
                e: t12 * t13,
                f: t13 * t13 - dmaj,
            }
        } else {
            Conic {
                a: t11 * t11 / dmaj - t21 * t21 / dmin,
                b: t12 * t12 / dmaj - t22 * t22 / dmin,
                c: t11 * t12 / dmaj - t21 * t22 / dmin,
                d: t11 * t13 / dmaj - t21 * t23 / dmin,
                e: t12 * t13 / dmaj - t22 * t23 / dmin,
                f: t13 * t13 / dmaj - t23 * t23 / dmin - 1.0,
            }
        }
    }

    /// `IntAna2d_Conic::NewCoefficients` (Conic.cxx L55-L91): re-express the
    /// quadratic in the axis frame `(X, Y)` of `frame`.
    pub fn new_coefficients(&self, frame: &Frame) -> Conic {
        let t11 = frame.direction.x;
        let t21 = frame.direction.y;
        let t13 = frame.location.x;
        let t23 = frame.location.y;
        let t22 = t11;
        let t12 = -t21;

        let (a, b, c, d, e, f) = (self.a, self.b, self.c, self.d, self.e, self.f);
        Conic {
            a: t11 * (a * t11 + 2.0 * c * t21) + b * t21 * t21,
            b: t12 * (a * t12 + 2.0 * c * t22) + b * t22 * t22,
            c: t12 * (a * t11 + c * t21) + t22 * (c * t11 + b * t21),
            d: t11 * (d + a * t13) + t21 * (e + c * t13) + t23 * (c * t11 + b * t21),
            e: t12 * (d + a * t13) + t22 * (e + c * t13) + t23 * (c * t12 + b * t22),
            f: f + t13 * (2.0 * d + a * t13) + t23 * (2.0 * e + 2.0 * c * t13 + b * t23),
        }
    }
}

/// One intersection point with the parameter on the parameterized curve
/// (`IntAna2d_IntPoint`); conic-side parameters are not consumed by the
/// GccAna callers, so only the parametric one is kept.
#[derive(Debug, Clone, Copy)]
pub struct IntPoint2d {
    pub point: Point2<f64>,
    pub param: f64,
}

/// OCCT `Points_Confondus` (IntAna2d_Outils.cxx L250-L260).
fn points_confondus(x1: f64, y1: f64, x2: f64, y2: f64) -> bool {
    (x1 - x2).abs() < epsilon_of(x1) && (y1 - y2).abs() < epsilon_of(y1)
}

/// OCCT `Traitement_Points_Confondus` (IntAna2d_Outils.cxx L266-L297):
/// drop the later of each pair of coincident points.
fn traitement_points_confondus(points: &mut Vec<IntPoint2d>) {
    let mut i = points.len();
    while i > 1 {
        i -= 1;
        let mut merged = false;
        for j in (0..i).rev() {
            let (a, b) = (points[i], points[j]);
            if points_confondus(a.point.x, a.point.y, b.point.x, b.point.y) {
                points.remove(i);
                merged = true;
                break;
            }
        }
        let _ = merged;
    }
}

/// OCCT `Coord_Ancien_Repere` (IntAna2d_Outils.cxx L301-L320): local frame
/// coordinates -> global.
fn coord_ancien_repere(x1: &mut f64, y1: &mut f64, frame: &Frame) {
    let t11 = frame.direction.x;
    let t21 = frame.direction.y;
    let t13 = frame.location.x;
    let t23 = frame.location.y;
    let t22 = t11;
    let t12 = -t21;
    let x0 = t11 * *x1 + t12 * *y1 + t13;
    let y0 = t21 * *x1 + t22 * *y1 + t23;
    *x1 = x0;
    *y1 = y0;
}

/// The analytic intersection state (`IntAna2d_AnaIntersection.hxx`).
#[derive(Debug, Clone, Default)]
pub struct AnaIntersection {
    pub(crate) done: bool,
    pub(crate) para: bool,
    pub(crate) iden: bool,
    pub(crate) empt: bool,
    pub(crate) points: Vec<IntPoint2d>,
}

impl AnaIntersection {
    /// Fresh, not yet performed.
    pub fn new() -> Self {
        AnaIntersection::default()
    }

    /// `IsDone`.
    pub fn is_done(&self) -> bool {
        self.done
    }

    /// `IsEmpty` — no intersection point.
    pub fn is_empty(&self) -> bool {
        self.empt
    }

    /// `IdenticalElements`.
    pub fn identical_elements(&self) -> bool {
        self.iden
    }

    /// `ParallelElements`.
    pub fn parallel_elements(&self) -> bool {
        self.para
    }

    /// `NbPoints`.
    pub fn nb_points(&self) -> usize {
        self.points.len()
    }

    /// 0-based `Point(i)`.
    pub fn point(&self, index: usize) -> IntPoint2d {
        self.points[index]
    }

    /// `Perform(gp_Lin2d, gp_Lin2d)` (AnaIntersection_1.cxx L22-L129).
    pub fn perform_lin_lin(&mut self, l1: &Line2, l2: &Line2) {
        self.done = false;
        let coef = |l: &Line2| {
            let d = l.derivative();
            let o = l.origin();
            // gp_Lin2d::Coefficients: A = dy, B = -dx, C = -(A·lx + B·ly).
            (d.y, -d.x, -(d.y * o.x - d.x * o.y), o, d)
        };
        let (a1, b1, c1, o1, dir1) = coef(l1);
        let (a2, b2, c2, o2, dir2) = coef(l2);
        let _ = (dir1, dir2);

        let det = a1.abs().max(a2.abs()).max(b1.abs()).max(b2.abs());

        // Row-pivot swap so `al1` carries the largest coefficient.
        let (al1, be1, ga1, al2, be2, ga2, swapped): (f64, f64, f64, f64, f64, f64, bool) =
            if a1.abs() == det {
                (a1, b1, c1, a2, b2, c2, false)
            } else if b1.abs() == det {
                (b1, a1, c1, b2, a2, c2, true)
            } else if a2.abs() == det {
                (a2, b2, c2, a1, b1, c1, false)
            } else {
                (b2, a2, c2, b1, a1, c1, true)
            };

        let rap = al2 / al1;
        let denom = be2 - rap * be1;

        self.para = false;
        self.iden = false;
        self.empt = false;
        self.points.clear();
        if denom.abs() <= f64::EPSILON {
            // Coincident directions.
            self.para = true;
            if (ga2 - rap * ga1).abs() <= f64::EPSILON {
                self.iden = true;
            } else {
                self.empt = true;
            }
        } else {
            let mut xs = (be1 * ga2 / al1 - be2 * ga1 / al1) / denom;
            let mut ys = (rap * ga1 - ga2) / denom;
            // The pivot swap exchanges the solution coordinates (L101-L107).
            if swapped {
                std::mem::swap(&mut xs, &mut ys);
            }
            // Parameters on each line.
            let la = if a1.abs() >= b1.abs() {
                (ys - o1.y) / a1
            } else {
                (o1.x - xs) / b1
            };
            let mu = if a2.abs() >= b2.abs() {
                (ys - o2.y) / a2
            } else {
                (o2.x - xs) / b2
            };
            let _ = mu;
            self.points.push(IntPoint2d {
                point: Point2::new(xs, ys),
                param: la,
            });
        }
        self.done = true;
    }

    /// `Perform(gp_Lin2d, gp_Circ2d)` (AnaIntersection_3.cxx L24-L108).
    pub fn perform_lin_circ(&mut self, line: &Line2, circle: &Circle2) {
        self.done = false;
        self.iden = false;
        self.para = false;
        self.points.clear();
        let d = line.derivative();
        let o = line.origin();
        let a = d.y;
        let b = -d.x;
        let c = -(a * o.x + b * o.y);
        let dist = a * circle.center().x + b * circle.center().y + c;
        let r = circle.radius();

        if dist.abs() - r > epsilon_of(r) {
            self.empt = true;
        } else if (dist.abs() - r).abs() <= epsilon_of(r) {
            // Tangency.
            self.empt = false;
            let xs = circle.center().x - dist * a;
            let ys = circle.center().y - dist * b;
            let p = Point2::new(xs, ys);
            self.points.push(IntPoint2d {
                point: p,
                param: line_parameter(line, p),
            });
        } else {
            self.empt = false;
            let h = (r * r - dist * dist).sqrt();
            let p1 = Point2::new(
                circle.center().x - dist * a - h * b,
                circle.center().y - dist * b + h * a,
            );
            let p2 = Point2::new(
                circle.center().x - dist * a + h * b,
                circle.center().y - dist * b - h * a,
            );
            self.points.push(IntPoint2d {
                point: p1,
                param: line_parameter(line, p1),
            });
            self.points.push(IntPoint2d {
                point: p2,
                param: line_parameter(line, p2),
            });
        }
        self.done = true;
    }

    /// `Perform(gp_Circ2d, gp_Circ2d)` (AnaIntersection_2.cxx L22-L212).
    pub fn perform_circ_circ(&mut self, c1: &Circle2, c2: &Circle2) {
        self.done = false;
        let d = (c1.center() - c2.center()).norm();
        let r1 = c1.radius();
        let r2 = c2.radius();
        let sum = r1 + r2;
        let dif = (r1 - r2).abs();
        self.points.clear();
        self.para = false;
        self.iden = false;
        self.empt = false;

        let tau = std::f64::consts::TAU;
        if d <= f64::EPSILON {
            self.para = true;
            if dif <= f64::EPSILON {
                self.empt = false;
                self.iden = true;
            } else {
                self.empt = true;
            }
        } else if d - sum > epsilon_of(sum) {
            self.empt = true;
        } else if (d - sum).abs() <= epsilon_of(sum) {
            // Externally tangent.
            self.empt = false;
            let ax = c2.center() - c1.center();
            let xs = (c1.center().x * r2 + c2.center().x * r1) / sum;
            let ys = (c1.center().y * r2 + c2.center().y * r1) / sum;
            let mut ang1 = angle_of(c1.x_dir(), ax);
            let _ang2 = angle_of(c2.x_dir(), ax) + std::f64::consts::PI;
            if ang1 < 0.0 {
                ang1 += tau;
            }
            self.points.push(IntPoint2d {
                point: Point2::new(xs, ys),
                param: ang1,
            });
        } else if sum - d > epsilon_of(sum) && d - dif > epsilon_of(d + dif) {
            // Two points.
            self.empt = false;
            let ax = c2.center() - c1.center();
            let ref1 = angle_of(c1.x_dir(), ax);
            let ref2 = angle_of(c2.x_dir(), ax);
            let mut l1 = (d * d + r1 * r1 - r2 * r2) / (2.0 * d);
            if r1 * r1 - l1 * l1 < 0.0 {
                l1 = if l1 > 0.0 { r1 } else { -r1 };
            }
            let h = (r1 * r1 - l1 * l1).sqrt();
            let (axx, axy) = (ax.x / d, ax.y / d);
            let xs1 = c1.center().x + l1 * axx - h * axy;
            let ys1 = c1.center().y + l1 * axy + h * axx;
            let xs2 = c1.center().x + l1 * axx + h * axy;
            let ys2 = c1.center().y + l1 * axy - h * axx;
            let (sint1, cost1) = (h / r1, l1 / r1);
            let (sint2, cost2) = (h / r2, (l1 - d) / r2);
            let half = |sint: f64, cost: f64| -> f64 {
                if cost.abs() <= 0.707 {
                    ocad_math::deterministic::acos(cost)
                } else {
                    let a = ocad_math::deterministic::asin(sint);
                    if cost < 0.0 {
                        std::f64::consts::PI - a
                    } else {
                        a
                    }
                }
            };
            let ang1 = half(sint1, cost1);
            let ang2 = half(sint2, cost2);
            let norm = |mut a: f64| -> f64 {
                if a < 0.0 {
                    a += tau;
                } else if a >= tau {
                    a -= tau;
                }
                a
            };
            self.points.push(IntPoint2d {
                point: Point2::new(xs1, ys1),
                param: norm(ref1 + ang1),
            });
            self.points.push(IntPoint2d {
                point: Point2::new(xs2, ys2),
                param: norm(ref1 - ang1),
            });
            let _ = (ref2, ang2);
        } else if (d - dif).abs() <= epsilon_of(sum) {
            // Internally tangent.
            self.empt = false;
            let mut ax = c2.center() - c1.center();
            if r1 < r2 {
                ax = -ax;
            }
            let mut ang1 = angle_of(c1.x_dir(), ax);
            let _ang2 = angle_of(c2.x_dir(), ax);
            if ang1 < 0.0 {
                ang1 += tau;
            }
            let xs = (c1.center().x * r2 - c2.center().x * r1) / (r2 - r1);
            let ys = (c1.center().y * r2 - c2.center().y * r1) / (r2 - r1);
            self.points.push(IntPoint2d {
                point: Point2::new(xs, ys),
                param: ang1,
            });
        } else {
            // One circle inside the other.
            self.empt = true;
        }
        self.done = true;
    }

    /// `Perform(gp_Lin2d, IntAna2d_Conic)` (AnaIntersection_4.cxx L26-L77):
    /// the line parametrization `X = X0 - S·DR_B, Y = Y0 + S·DR_A`.
    pub fn perform_lin_conic(&mut self, line: &Line2, conic: &Conic) {
        self.done = false;
        self.para = false;
        self.iden = false;
        self.points.clear();
        let (a, b, c, d, e, f) = (conic.a, conic.b, conic.c, conic.d, conic.e, conic.f);
        // gp_Lin2d::Coefficients gives (A, B) = (dy, -dx); the OCCT
        // parametrization `X = X0 - S*DR_B, Y = Y0 + S*DR_A` then moves along
        // the TRUE line direction.
        let dir = line.derivative();
        let (dr_a, dr_b) = (dir.y, -dir.x);
        let (x0, y0) = (line.origin().x, line.origin().y);

        let px0 = f + x0 * (d + d + a * x0 + 2.0 * c * y0) + y0 * (e + e + b * y0);
        let px1 =
            2.0 * (e * dr_a - d * dr_b + x0 * (c * dr_a - a * dr_b) + y0 * (b * dr_a - c * dr_b));
        let px2 = dr_a * (b * dr_a - 2.0 * c * dr_b) + a * (dr_b * dr_b);

        let sol = my_quadratic(px2, px1, px0);
        if !sol.done {
            return;
        }
        if sol.infinite {
            self.iden = true;
            self.done = true;
            return;
        }
        for s in &sol.roots {
            let tx = x0 - s * dr_b;
            let ty = y0 + s * dr_a;
            self.points.push(IntPoint2d {
                point: Point2::new(tx, ty),
                param: *s,
            });
        }
        traitement_points_confondus(&mut self.points);
        self.empt = self.points.is_empty();
        self.done = true;
    }

    /// Shared body of the circle- and ellipse-vs-conic performers
    /// (AnaIntersection_5.cxx L25-L87 / _6.cxx L26-L87): the trigonometric
    /// route in the curve's own frame.
    fn perform_trig_conic(
        &mut self,
        frame: Frame,
        major: f64,
        minor: f64,
        is_direct: bool,
        conic: &Conic,
    ) {
        self.done = false;
        self.para = false;
        self.iden = false;
        self.empt = false;
        self.points.clear();

        let nc = conic.new_coefficients(&frame);

        let pss = nc.b * minor * minor;
        let pcc = nc.a * major * major - pss;
        let p2sc = nc.c * major * minor;
        let pc = 2.0 * nc.d * major;
        let ps = 2.0 * nc.e * minor;
        let pcte = nc.f + pss;

        let tau = std::f64::consts::TAU;
        let sol = TrigonometricFunctionRoots::new(pcc, p2sc, pc, ps, pcte, 0.0, tau);
        if !sol.is_done() {
            return;
        }
        if sol.infinite_roots() {
            self.iden = true;
            self.done = true;
            return;
        }
        for s in sol.roots() {
            let mut tx = major * ocad_math::deterministic::cos(*s);
            let mut ty = minor * ocad_math::deterministic::sin(*s);
            coord_ancien_repere(&mut tx, &mut ty, &frame);
            let mut param = *s;
            if !is_direct {
                param = tau - param;
            }
            self.points.push(IntPoint2d {
                point: Point2::new(tx, ty),
                param,
            });
        }
        traitement_points_confondus(&mut self.points);
        self.empt = self.points.is_empty();
        self.done = true;
    }

    /// `Perform(gp_Circ2d, IntAna2d_Conic)`.
    pub fn perform_circ_conic(&mut self, circle: &Circle2, conic: &Conic) {
        let frame = Frame::from_parts(circle.center(), circle.x_dir());
        self.perform_trig_conic(
            frame,
            circle.radius(),
            circle.radius(),
            circle.is_direct(),
            conic,
        );
    }

    /// `Perform(gp_Elips2d, IntAna2d_Conic)`.
    pub fn perform_ellipse_conic(&mut self, ellipse: &Ellipse2, conic: &Conic) {
        let frame = Frame::from_parts(ellipse.center(), ellipse.x_dir());
        self.perform_trig_conic(
            frame,
            ellipse.major_radius(),
            ellipse.minor_radius(),
            ellipse.is_direct(),
            conic,
        );
    }

    /// `Perform(gp_Parab2d, IntAna2d_Conic)` (AnaIntersection_7.cxx L26-L82):
    /// the parametrization `x = y²/(2p)`, `y = y`.
    pub fn perform_parabola_conic(&mut self, parabola: &Parabola2, conic: &Conic) {
        self.done = false;
        self.para = false;
        self.iden = false;
        self.empt = false;
        self.points.clear();

        let axe_rep = Frame::from_parts(parabola.vertex(), parabola.x_dir());
        let nc = conic.new_coefficients(&axe_rep);
        let (a, b, c, d, e, f) = (nc.a, nc.b, nc.c, nc.d, nc.e, nc.f);
        let un_sur_2p = 0.5 / (2.0 * parabola.focal());

        let px0 = f;
        let px1 = e + e;
        let px2 = b + un_sur_2p * (d + d);
        let px3 = (c + c) * un_sur_2p;
        let px4 = a * (un_sur_2p * un_sur_2p);

        let sol = my_quartic(px4, px3, px2, px1, px0);
        if !sol.done {
            return;
        }
        if sol.infinite {
            self.iden = true;
            self.done = true;
            return;
        }
        for s in &sol.roots {
            let mut tx = un_sur_2p * s * s;
            let mut ty = *s;
            coord_ancien_repere(&mut tx, &mut ty, &axe_rep);
            let mut param = *s;
            if !parabola.is_direct() {
                param = -param;
            }
            self.points.push(IntPoint2d {
                point: Point2::new(tx, ty),
                param,
            });
        }
        traitement_points_confondus(&mut self.points);
        self.empt = self.points.is_empty();
        self.done = true;
    }

    /// `Perform(gp_Hypr2d, IntAna2d_Conic)` (AnaIntersection_8.cxx L41-L123):
    /// `x = a·ch(t), y = b·sh(t)` rewritten in `S = exp(t)` (quartic), with
    /// the `S <= epsilon` roots rejected.
    pub fn perform_hyperbola_conic(&mut self, hyperbola: &Hyperbola2, conic: &Conic) {
        self.done = false;
        self.para = false;
        self.iden = false;
        self.empt = false;
        self.points.clear();

        let axe_rep = Frame::from_parts(hyperbola.center(), hyperbola.x_dir());
        let nc = conic.new_coefficients(&axe_rep);
        let (a, b, c, d, e, f) = (nc.a, nc.b, nc.c, nc.d, nc.e, nc.f);
        let major = hyperbola.major_radius();
        let minor = hyperbola.minor_radius();

        let a_maj = a * major * major;
        let b_min = b * minor * minor;
        let c_maj_min = c * 2.0 * major * minor;

        let px0 = a_maj - c_maj_min + b_min;
        let px1 = 4.0 * (d * major - e * minor);
        let px2 = 2.0 * (a_maj + 2.0 * f - b_min);
        let px3 = 4.0 * (d * major + e * minor);
        let px4 = a_maj + c_maj_min + b_min;

        let sol = my_quartic(px4, px3, px2, px1, px0);
        if !sol.done {
            return;
        }
        if sol.infinite {
            self.iden = true;
            self.done = true;
            return;
        }
        let mut nb_valid = 0usize;
        for s in &sol.roots {
            if *s > f64::EPSILON {
                let mut tx = 0.5 * major * (s + 1.0 / s);
                let mut ty = 0.5 * minor * (s - 1.0 / s);
                nb_valid += 1;
                coord_ancien_repere(&mut tx, &mut ty, &axe_rep);
                let mut param = ocad_math::deterministic::log(*s);
                if !hyperbola.is_direct() {
                    param = -param;
                }
                self.points.push(IntPoint2d {
                    point: Point2::new(tx, ty),
                    param,
                });
            }
        }
        let _ = nb_valid;
        traitement_points_confondus(&mut self.points);
        self.empt = self.points.is_empty();
        self.done = true;
    }

    /// The bisector-pair dispatcher the `GccAna_Circ2d3Tan` constructors
    /// inline (e.g. _4.cxx L108-L183): the FIRST argument keeps the
    /// parametric side wherever OCCT passes it first.
    pub fn perform_bisec_pair(&mut self, first: &Bisec, second: &Bisec) {
        use Bisec::*;
        let conic_of = |curve: &Bisec| -> Conic {
            match curve {
                Line(l) => Conic::from_line(l),
                Circle(c) => Conic::from_circle(c),
                Ellipse(e) => Conic::from_ellipse(e),
                Parabola(p) => Conic::from_parabola(p),
                Hyperbola(h) => Conic::from_hyperbola(h),
            }
        };
        match (first, second) {
            (Line(a), Line(b)) => self.perform_lin_lin(a, b),
            (Line(a), Circle(b)) => self.perform_lin_circ(a, b),
            (Line(a), other) => self.perform_lin_conic(a, &conic_of(other)),
            (Circle(a), Line(b)) => self.perform_lin_circ(b, a),
            (Circle(a), Circle(b)) => self.perform_circ_circ(a, b),
            (Circle(a), other) => self.perform_circ_conic(a, &conic_of(other)),
            (Ellipse(_), Line(b)) => self.perform_lin_conic(b, &conic_of(first)),
            (Ellipse(_), Circle(b)) => self.perform_circ_conic(b, &conic_of(first)),
            (Ellipse(a), other) => self.perform_ellipse_conic(a, &conic_of(other)),
            (Hyperbola(_), Line(b)) => self.perform_lin_conic(b, &conic_of(first)),
            (Hyperbola(_), Circle(b)) => self.perform_circ_conic(b, &conic_of(first)),
            (Hyperbola(_), Ellipse(b)) => self.perform_ellipse_conic(b, &conic_of(first)),
            (Hyperbola(_), Parabola(b)) => self.perform_parabola_conic(b, &conic_of(first)),
            (Hyperbola(_), Hyperbola(_)) => self.perform_hyperbola_conic(
                match second {
                    Bisec::Hyperbola(h) => h,
                    _ => unreachable!(),
                },
                &conic_of(first),
            ),
            (Parabola(_), Line(b)) => self.perform_lin_conic(b, &conic_of(first)),
            (Parabola(_), Circle(b)) => self.perform_circ_conic(b, &conic_of(first)),
            (Parabola(_), Parabola(_)) => self.perform_parabola_conic(
                match first {
                    Bisec::Parabola(p) => p,
                    _ => unreachable!(),
                },
                &conic_of(second),
            ),
            (Parabola(_), Hyperbola(b)) => self.perform_hyperbola_conic(b, &conic_of(first)),
            (Parabola(_), Ellipse(b)) => self.perform_ellipse_conic(b, &conic_of(first)),
        }
    }
}

/// Arc-length parameter of `p` on `line` (`ElCLib::Parameter`).
pub(crate) fn line_parameter(line: &Line2, p: Point2<f64>) -> f64 {
    (p - line.origin()).dot(&line.derivative())
}

/// `ElCLib::Parameter(gp_Circ2d, gp_Pnt2d)`: the angle in the circle frame,
/// normalized to `[0, 2π)`.
pub(crate) fn circle_parameter(circle: &Circle2, p: Point2<f64>) -> f64 {
    let d = p - circle.center();
    let u = d.dot(&circle.x_dir());
    let v = d.dot(&circle.y_dir());
    let mut a = ocad_math::deterministic::atan2(v, u);
    if a < 0.0 {
        a += std::f64::consts::TAU;
    }
    a
}

/// Angle from vector `from` to vector `to` in `(-π, π]` (gp_Vec2d::Angle).
fn angle_of(from: Vector2<f64>, to: Vector2<f64>) -> f64 {
    ocad_math::deterministic::atan2(from.x * to.y - from.y * to.x, from.x * to.x + from.y * to.y)
}

/// `MyDirectPolynomialRoots(A2, A1, A0)` (IntAna2d_Outils.cxx L217-L248) —
/// the plain quadratic without the degenerate retry.
struct MyRoots {
    done: bool,
    infinite: bool,
    roots: Vec<f64>,
}

fn my_quadratic(a2: f64, a1: f64, a0: f64) -> MyRoots {
    let mut out = MyRoots {
        done: true,
        infinite: false,
        roots: Vec::new(),
    };
    if (a2.abs() + a1.abs() + a0.abs()) < epsilon_of(10000.0) {
        out.infinite = true;
        return out;
    }
    let sol = DirectPolynomialRoots::quadratic(a2, a1, a0);
    if sol.is_done() {
        out.roots = sol.roots().to_vec();
    } else {
        out.done = false;
    }
    out
}

/// `MyDirectPolynomialRoots(A4..A0)` (IntAna2d_Outils.cxx L21-L215): the
/// full quartic first; when the results look numerically suspect, the
/// degree-reduced polynomials are also solved and merged, then the roots are
/// filtered by residual and kept in |val| order.
fn my_quartic(a4: f64, a3: f64, a2: f64, a1: f64, a0: f64) -> MyRoots {
    const MAX_ROOTS: usize = 16;
    let mut out = MyRoots {
        done: true,
        infinite: false,
        roots: Vec::new(),
    };
    let an_aa = [a0.abs(), a1.abs(), a2.abs(), a3.abs(), a4.abs()];
    if an_aa.iter().sum::<f64>() < epsilon_of(10000.0) {
        out.infinite = true;
        return out;
    }
    let tol = epsilon_of(100.0);

    let mut sol: Vec<f64> = Vec::new();
    let mut val: Vec<f64> = Vec::new();
    let poly = |x: f64| a0 + x * (a1 + x * (a2 + x * (a3 + x * a4)));

    let full = DirectPolynomialRoots::quartic(a4, a3, a2, a1, a0);
    let mut pb_possible = false;
    let mut nb_full = 0usize;
    if full.is_done() {
        nb_full = full.roots().len();
        for x in full.roots() {
            let v = poly(*x);
            if v > tol || v < -tol {
                pb_possible = true;
            }
            sol.push(*x);
            val.push(v);
        }
        if full.roots().len() & 1 == 1 {
            pb_possible = true;
        }
    } else {
        pb_possible = true;
    }

    if pb_possible {
        let mut a_min = f64::MAX;
        let mut a_max: f64 = -1.0;
        for &k in &an_aa {
            a_min = a_min.min(k.max(f64::EPSILON));
            a_max = a_max.max(k.max(f64::EPSILON));
        }
        let an_eps = 1.0e-4_f64.min(epsilon_of(1000.0 * a_max / a_min));

        let add_roots = |roots: &[f64], sol: &mut Vec<f64>, val: &mut Vec<f64>| {
            for x in roots {
                if sol.iter().any(|s| (s - x).abs() < an_eps) {
                    continue;
                }
                sol.push(*x);
                val.push(poly(*x));
            }
        };
        // L97/L122/L147: the shifted-coefficient windows (A4,A3,A2,A1) and
        // (A3,A2,A1,A0) are CUBICS in OCCT (the 4-arg constructor), and
        // (A3,A2,A1) is a quadratic — ported verbatim.
        let m4321 = DirectPolynomialRoots::cubic(a4, a3, a2, a1);
        if m4321.is_done() {
            add_roots(m4321.roots(), &mut sol, &mut val);
        }
        let m3210 = DirectPolynomialRoots::cubic(a3, a2, a1, a0);
        if m3210.is_done() {
            add_roots(m3210.roots(), &mut sol, &mut val);
        }
        let m210 = DirectPolynomialRoots::quadratic(a3, a2, a1);
        if m210.is_done() {
            add_roots(m210.roots(), &mut sol, &mut val);
        }

        // Sort jointly by |val| ascending (bubble, L177-L195).
        let n = sol.len();
        for i in 0..n {
            for j in 1..n - i {
                if val[j].abs() < val[j - 1].abs() {
                    sol.swap(j, j - 1);
                    val.swap(j, j - 1);
                }
            }
        }
        // Keep at least the complete polynomial's roots, then the small-
        // residual run that follows (L200-L203; the sentinel is RealLast).
        let mut kept = 0usize;
        while kept < nb_full || (kept < val.len() && val[kept].abs() < epsilon_of(10000.0)) {
            kept += 1;
        }
        sol.truncate(kept);
    }

    if sol.is_empty() {
        out.done = false;
    }
    if sol.len() > MAX_ROOTS.min(4) {
        out.infinite = true;
        out.roots = Vec::new();
        return out;
    }
    out.roots = sol;
    out
}
