//! Clamped B-spline curves and surfaces in rational form (K-03).
//!
//! One representation covers polynomial, rational, Bezier and NURBS cases
//! (TS-18): control points carry `(x, y, z)` plus a per-point weight `w`;
//! evaluation forms the homogeneous sum (`w*x, w*y, w*z, w`) internally.
//! All arithmetic is `+ - * /` on f64, so results are bit-identical across
//! native and wasm (5.3) without touching TS-11.

use nalgebra::{Point3, Vector3, Vector4};

use crate::GeomError;
use ocad_math::Rigid3;

/// Position and the two first partials (or first two derivatives) of a
/// spline carrier at one parameter pair.
type PointAndPartials = (Point3<f64>, Vector3<f64>, Vector3<f64>);

/// Clamped knot vectors allow `degree + 1` copies only at their two ends;
/// an interior knot may be repeated at most `degree` times.
fn validate_knot_multiplicities(degree: usize, knots: &[f64]) -> Result<(), GeomError> {
    let mut run_start = 0;
    while run_start < knots.len() {
        let mut run_end = run_start + 1;
        while run_end < knots.len() && knots[run_end] == knots[run_start] {
            run_end += 1;
        }
        let run = run_end - run_start;
        let interior = run_start > 0 && run_end < knots.len();
        if run > degree + 1 || (interior && run > degree) {
            return Err(GeomError::InvalidKnots);
        }
        run_start = run_end;
    }
    Ok(())
}

/// Clamped knot count for one surface direction: `knots - degree - 1`
/// poles, more than `degree`.
fn spline_axis_count(knot_count: usize, degree: usize) -> Result<usize, GeomError> {
    let span = degree.checked_add(1).ok_or(GeomError::CountsMismatch)?;
    match knot_count.checked_sub(span) {
        Some(count) if count > degree => Ok(count),
        _ => Err(GeomError::CountsMismatch),
    }
}

/// A clamped B-spline curve: rational when any weight differs from 1.
#[derive(Debug, Clone, PartialEq)]
pub struct BSplineCurve {
    degree: usize,
    knots: Vec<f64>,
    controls: Vec<Vector4<f64>>,
}

impl BSplineCurve {
    /// Builds a clamped curve. `controls.len()` must equal
    /// `knots.len() - degree - 1`; knots must be non-decreasing, clamped at
    /// both ends, have endpoint multiplicity `degree + 1` and interior
    /// multiplicity at most `degree`, and span a non-degenerate domain;
    /// weights must be positive. The `Vector4` carries `(x, y, z, w)` with
    /// the raw control position and its weight — not pre-multiplied
    /// homogeneous coordinates.
    pub fn try_new(
        degree: usize,
        knots: Vec<f64>,
        controls: Vec<Vector4<f64>>,
    ) -> Result<Self, GeomError> {
        if degree == 0 {
            return Err(GeomError::DegreeTooSmall);
        }
        let finite_knots = knots.iter().all(|k| k.is_finite());
        let finite_controls = controls.iter().all(|c| c.iter().all(|v| v.is_finite()));
        if !finite_knots || !finite_controls {
            return Err(GeomError::NonFinite);
        }
        if knots.windows(2).any(|w| w[0] > w[1]) {
            return Err(GeomError::InvalidKnots);
        }
        let n = controls.len();
        let min_controls = degree.checked_add(1).ok_or(GeomError::CountsMismatch)?;
        let required_knots = n
            .checked_add(degree)
            .and_then(|value| value.checked_add(1))
            .ok_or(GeomError::CountsMismatch)?;
        if n < min_controls || knots.len() != required_knots {
            return Err(GeomError::CountsMismatch);
        }
        let clamped_start = knots[..=degree].iter().all(|k| *k == knots[0]);
        let clamped_end = knots[n..].iter().all(|k| *k == knots[n]);
        if !clamped_start || !clamped_end {
            return Err(GeomError::InvalidKnots);
        }
        if knots[degree] >= knots[n] {
            return Err(GeomError::DegenerateDomain);
        }
        validate_knot_multiplicities(degree, &knots)?;
        if controls.iter().any(|c| c.w <= 0.0) {
            return Err(GeomError::NonPositiveWeight);
        }
        Ok(Self {
            degree,
            knots,
            controls,
        })
    }

    /// The same curve with its first and last pieces run on, as the
    /// polynomials they are, to `lo` and `hi`. Parameters keep their places.
    /// `None` where a weight would not stay positive out there.
    pub fn run_on(&self, lo: f64, hi: f64) -> Option<Self> {
        let ahead = self.run_on_ahead(hi)?;
        Some(ahead.turned_about().run_on_ahead(-lo)?.turned_about())
    }

    /// The curve run the other way, over the negated domain.
    fn turned_about(&self) -> Self {
        Self {
            degree: self.degree,
            knots: self.knots.iter().rev().map(|k| -k).collect(),
            controls: self.controls.iter().rev().copied().collect(),
        }
    }

    fn run_on_ahead(&self, to: f64) -> Option<Self> {
        let (p, n) = (self.degree, self.controls.len());
        if to <= self.knots[n] {
            return Some(self.clone());
        }
        let mut knots = self.knots.clone();
        knots[n..].fill(to);
        let mut controls = self.controls.clone();
        for (i, control) in controls.iter_mut().enumerate().skip(n - p) {
            *control = self.blossom(n - 1, &knots[i + 1..=i + p])?;
        }
        Self::try_new(p, knots, controls).ok()
    }

    /// The closed curve begun at `at` instead: the same points and pieces over
    /// `[at, at + period]`, where the old ends meet inside as smoothly as the
    /// curve is there. `None` where it is open or has a corner there.
    pub fn restarted(&self, at: f64) -> Option<Self> {
        let p = self.degree;
        let (lo, hi) = self.domain();
        let period = hi - lo;
        if !(lo < at && at < hi) {
            return None;
        }
        let size = self
            .controls
            .iter()
            .map(|c| c.xyz().amax())
            .fold(1.0, f64::max);
        let n = self.controls.len();
        let inner = &self.knots[p + 1..n];
        let close = |other: &Self| {
            const SAMPLES: usize = 7;
            let pieces = [lo].into_iter().chain(inner.iter().copied());
            let ends = inner.iter().copied().chain([hi]);
            pieces.zip(ends).all(|(a, b)| {
                (0..=SAMPLES).all(|k| {
                    let t = a + (b - a) * k as f64 / SAMPLES as f64;
                    let there = if t < at { t + period } else { t };
                    self.point(t)
                        .ok()
                        .zip(other.point(there).ok())
                        .is_some_and(|(p, q)| (p - q).norm() <= 1.0e-13 * size)
                })
            })
        };
        (1..p).find_map(|joint| {
            let mut knots = vec![at; p + 1];
            knots.extend(inner.iter().copied().filter(|&k| k > at));
            knots.extend(std::iter::repeat_n(hi, joint));
            knots.extend(inner.iter().filter(|&&k| k < at).map(|k| k + period));
            knots.extend(vec![at + period; p + 1]);
            let controls = (0..knots.len() - p - 1)
                .map(|i| {
                    // The widest piece the control point has a say in.
                    let (a, b) = knots[i..=i + p + 1]
                        .windows(2)
                        .map(|w| (w[0], w[1]))
                        .max_by(|x, y| (x.1 - x.0).total_cmp(&(y.1 - y.0)))?;
                    let middle = 0.5 * (a + b);
                    let back = if middle > hi { period } else { 0.0 };
                    let span = self.knots.partition_point(|&k| k <= middle - back) - 1;
                    let along: Vec<f64> = knots[i + 1..=i + p].iter().map(|k| k - back).collect();
                    self.blossom(span, &along)
                })
                .collect::<Option<Vec<_>>>()?;
            Self::try_new(p, knots, controls).ok().filter(close)
        })
    }

    /// The control point the piece over `knots[span..=span + 1]` has for the
    /// `degree` knots `along`. `None` where its weight is not positive.
    fn blossom(&self, span: usize, along: &[f64]) -> Option<Vector4<f64>> {
        let p = self.degree;
        let lifted = |c: &Vector4<f64>| Vector4::new(c.x * c.w, c.y * c.w, c.z * c.w, c.w);
        let mut d: Vec<_> = self.controls[span - p..=span].iter().map(lifted).collect();
        for (r, x) in (1..=p).zip(along) {
            for j in (r..=p).rev() {
                let (a, b) = (self.knots[span - p + j], self.knots[span + 1 + j - r]);
                let f = (x - a) / (b - a);
                d[j] = d[j - 1] * (1.0 - f) + d[j] * f;
            }
        }
        let q = d[p];
        (q.w > 1.0e-6).then(|| Vector4::new(q.x / q.w, q.y / q.w, q.z / q.w, q.w))
    }

    /// Degree of the polynomial pieces.
    pub fn degree(&self) -> usize {
        self.degree
    }

    /// Full knot vector, including the clamped ends.
    pub fn knots(&self) -> &[f64] {
        &self.knots
    }

    /// Control points in `(x, y, z, weight)` form (positions not pre-scaled).
    pub fn controls(&self) -> &[Vector4<f64>] {
        &self.controls
    }

    /// Valid parameter domain `[u_p, u_{n+1}]`.
    pub fn domain(&self) -> (f64, f64) {
        (self.knots[self.degree], self.knots[self.controls.len()])
    }

    /// `t` on the domain. A parameter worked out as the domain's own end can
    /// round a step past it, and means the end.
    fn in_domain(&self, t: f64) -> Result<f64, GeomError> {
        let (t0, t1) = self.domain();
        let slack = 4.0 * f64::EPSILON * t0.abs().max(t1.abs());
        if t >= t0 - slack && t <= t1 + slack {
            Ok(t.clamp(t0, t1))
        } else {
            Err(GeomError::OutOfDomain)
        }
    }

    /// Evaluates the curve point at `t`.
    pub fn point(&self, t: f64) -> Result<Point3<f64>, GeomError> {
        let t = self.in_domain(t)?;
        let p = self.degree;
        let k = span(&self.knots, self.controls.len(), p, t);
        if p < BASIS_STACK {
            let mut basis = [0.0; BASIS_STACK];
            basis_funs_slice(p, &self.knots, t, k, &mut basis);
            return Ok(self.point_from_basis(k, &basis[..=p]));
        }
        let mut basis = Vec::new();
        basis_funs_into(p, &self.knots, t, k, &mut basis);
        Ok(self.point_from_basis(k, &basis))
    }

    fn point_from_basis(&self, k: usize, basis: &[f64]) -> Point3<f64> {
        let p = self.degree;
        let (mut x, mut y, mut z, mut w) = (0.0, 0.0, 0.0, 0.0);
        for (j, &b) in basis.iter().enumerate() {
            let c = &self.controls[k - p + j];
            let hw = c.w * b;
            x += hw * c.x;
            y += hw * c.y;
            z += hw * c.z;
            w += hw;
        }
        Point3::new(x / w, y / w, z / w)
    }

    /// Position and first derivative at `t` in one basis pass.
    pub fn point_and_derivative(&self, t: f64) -> Result<(Point3<f64>, Vector3<f64>), GeomError> {
        let t = self.in_domain(t)?;
        self.point_and_derivative_extended(t)
    }

    /// Position and first derivative at an arbitrary parameter, extending the
    /// end polynomial past the clamped domain (the pinned end span's de Boor
    /// evaluation IS the polynomial extension — the reference's offset
    /// surfaces rely on evaluating their basis past the original trimming).
    pub fn point_and_derivative_extended(
        &self,
        t: f64,
    ) -> Result<(Point3<f64>, Vector3<f64>), GeomError> {
        let p = self.degree;
        let k = span(&self.knots, self.controls.len(), p, t);
        if p < BASIS_STACK {
            let mut basis = [0.0; BASIS_STACK];
            let mut table = [0.0; BASIS_STACK];
            basis_funs_slice(p, &self.knots, t, k, &mut basis);
            if p > 0 {
                basis_funs_slice(p - 1, &self.knots, t, k, &mut table);
            }
            return Ok(self.point_and_derivative_from_basis(k, &basis[..=p], &table[..p]));
        }
        let mut basis = Vec::new();
        basis_funs_into(p, &self.knots, t, k, &mut basis);
        let mut table = Vec::new();
        if p > 0 {
            basis_funs_into(p - 1, &self.knots, t, k, &mut table);
        }
        Ok(self.point_and_derivative_from_basis(k, &basis, &table))
    }

    fn point_and_derivative_from_basis(
        &self,
        k: usize,
        basis: &[f64],
        table: &[f64],
    ) -> (Point3<f64>, Vector3<f64>) {
        let p = self.degree;
        let (mut x0, mut y0, mut z0, mut w0) = (0.0, 0.0, 0.0, 0.0);
        let (mut x1, mut y1, mut z1, mut w1) = (0.0, 0.0, 0.0, 0.0);
        let pf = p as f64;
        for j in 0..=p {
            let c = &self.controls[k - p + j];
            let n0 = basis[j];
            let hx = c.w * c.x;
            let hy = c.w * c.y;
            let hz = c.w * c.z;
            let hw = c.w;
            x0 += n0 * hx;
            y0 += n0 * hy;
            z0 += n0 * hz;
            w0 += n0 * hw;
            if p == 0 {
                continue;
            }
            let i = k - p + j;
            let denom_left = self.knots[i + p] - self.knots[i];
            let term_left = if denom_left > 0.0 && j >= 1 {
                table[j - 1] / denom_left
            } else {
                0.0
            };
            let denom_right = self.knots[i + p + 1] - self.knots[i + 1];
            let term_right = if denom_right > 0.0 && j < p {
                table[j] / denom_right
            } else {
                0.0
            };
            let n1 = pf * (term_left - term_right);
            x1 += n1 * hx;
            y1 += n1 * hy;
            z1 += n1 * hz;
            w1 += n1 * hw;
        }
        let x = x0 / w0;
        let y = y0 / w0;
        let z = z0 / w0;
        (
            Point3::new(x, y, z),
            Vector3::new((x1 - x * w1) / w0, (y1 - y * w1) / w0, (z1 - z * w1) / w0),
        )
    }

    /// Position, first and second derivative at `t` in one basis pass;
    /// rational weights ride through the homogeneous quotient rule.
    pub fn point_derivatives(&self, t: f64) -> Result<PointAndPartials, GeomError> {
        let t = self.in_domain(t)?;
        self.point_derivatives_extended(t)
    }

    /// Position and the first two derivatives at an arbitrary parameter,
    /// extending the end polynomial past the clamped domain (the offset
    /// carriers evaluate their basis through the same natural extension).
    pub fn point_derivatives_extended(&self, t: f64) -> Result<PointAndPartials, GeomError> {
        let p = self.degree;
        let k = span(&self.knots, self.controls.len(), p, t);
        let ders = basis_funs_derivs(p, &self.knots, t, k, 2);
        let mut a0 = Vector4::zeros();
        let mut a1 = Vector4::zeros();
        let mut a2 = Vector4::zeros();
        for (j, ((&n0, &n1), &n2)) in ders[0]
            .iter()
            .zip(&ders[1])
            .zip(&ders[2])
            .enumerate()
            .take(p + 1)
        {
            let h = homogeneous(&self.controls[k - p + j]);
            a0 += h * n0;
            a1 += h * n1;
            a2 += h * n2;
        }
        let w = a0.w;
        let c = a0.xyz() / w;
        let d1 = (a1.xyz() - c * a1.w) / w;
        let d2 = if p < 2 {
            Vector3::zeros()
        } else {
            (a2.xyz() - 2.0 * d1 * a1.w - c * a2.w) / w
        };
        Ok((Point3::new(c.x, c.y, c.z), d1, d2))
    }

    /// First derivative `dC/dt` via the quotient rule, exact for rational
    /// curves: with `A = W * C` in homogeneous form, `C' = (A' - W' C) / W`.
    pub fn derivative(&self, t: f64) -> Result<Vector3<f64>, GeomError> {
        self.point_and_derivative(t).map(|(_, d1)| d1)
    }

    /// Second derivative `d2C/dt2` exactly, through the homogeneous
    /// quotient rule and the basis second-derivative weights.
    pub fn second_derivative(&self, t: f64) -> Result<Vector3<f64>, GeomError> {
        self.point_derivatives(t).map(|(_, _, d2)| d2)
    }

    /// Third derivative exactly, through the same homogeneous quotient
    /// chain as the second derivative (A3.3 one level further):
    /// the numerator A3 minus the weight terms, over W.
    pub fn third_derivative(&self, t: f64) -> Result<Vector3<f64>, GeomError> {
        let t = self.in_domain(t)?;
        if self.degree < 3 {
            return Ok(Vector3::zeros());
        }
        let p = self.degree;
        let flat = &self.knots;
        let a_poles: Vec<Vector4<f64>> = self.controls.iter().map(homogeneous).collect();
        let w_poles: Vec<Vector4<f64>> = self
            .controls
            .iter()
            .map(|c| Vector4::new(c.w, 0.0, 0.0, 1.0))
            .collect();
        let flat1 = &flat[1..flat.len() - 1];
        let a1 = derivative_poles(&a_poles, p, flat);
        let w1 = derivative_poles(&w_poles, p, flat);
        let flat2 = &flat1[1..flat1.len() - 1];
        let a2 = derivative_poles(&a1, p - 1, flat1);
        let w2 = derivative_poles(&w1, p - 1, flat1);
        let flat3 = &flat2[1..flat2.len() - 1];
        let a3 = derivative_poles(&a2, p - 2, flat2);
        let w3 = derivative_poles(&w2, p - 2, flat2);
        let a = plain_eval(p, flat, &a_poles, t);
        let w = a.w;
        let a1v = plain_eval(p - 1, flat1, &a1, t);
        let w1v = plain_eval(p - 1, flat1, &w1, t);
        let a2v = plain_eval(p - 2, flat2, &a2, t);
        let w2v = plain_eval(p - 2, flat2, &w2, t);
        let a3v = plain_eval(p - 3, flat3, &a3, t);
        let w3v = plain_eval(p - 3, flat3, &w3, t);
        let c = a.xyz() / w;
        let c1 = (a1v.xyz() - w1v.x * c) / w;
        let c2 = (a2v.xyz() - 2.0 * w1v.x * c1 - w2v.x * c) / w;
        Ok((a3v.xyz() - 3.0 * w1v.x * c2 - 3.0 * w2v.x * c1 - w3v.x * c) / w)
    }

    /// The curve under a rigid transform: control positions move, weights
    /// and knots stay, so the parameter domain is unchanged.
    pub fn transformed(&self, t: &Rigid3) -> Self {
        Self {
            degree: self.degree,
            knots: self.knots.clone(),
            controls: self
                .controls
                .iter()
                .map(|c| {
                    let p = t.apply_point(Point3::from(c.xyz()));
                    Vector4::new(p.x, p.y, p.z, c.w)
                })
                .collect(),
        }
    }
    // -----------------------------------------------------------------------
    // Pole-curve editing (the reference's bspline/bezier editing commands).
    //
    // The algorithms follow the standard references — Boehm insertion
    // (NURBS Book A5.1), Tiller removal (A5.5) and the reference's
    // move-point / move-point-and-tangent shapes
    // (docs/tech-selection.md holds the provenance). Degree elevation
    // deliberately diverges from the reference's
    // Prautzsch averaging (recorded in docs/tech-selection.md 11): the curve
    // is fully segmented (Boehm insertion of interior knots up to
    // multiplicity `degree`) and each Bezier piece is elevated with the
    // closed form, which produces the same geometry with the reference's
    // pole count but a different pole layout when interior knots exist.
    // -----------------------------------------------------------------------

    /// Compact knot view: the distinct knot values with their multiplicities.
    pub fn knots_mults(&self) -> (Vec<f64>, Vec<i32>) {
        let mut knots = Vec::new();
        let mut mults = Vec::new();
        for &k in &self.knots {
            match (knots.last(), mults.last_mut()) {
                (Some(&last), Some(mult)) if last == k => *mult += 1,
                _ => {
                    knots.push(k);
                    mults.push(1);
                }
            }
        }
        (knots, mults)
    }

    /// 1-based compact index of the domain-start knot (the reference's
    /// first-knot index): the first entry whose cumulative
    /// multiplicity passes `degree`.
    pub fn first_uknot_index(&self) -> i32 {
        let (_, mults) = self.knots_mults();
        let mut cum = 0;
        for (i, &m) in mults.iter().enumerate() {
            cum += m;
            if cum > self.degree as i32 {
                return i as i32 + 1;
            }
        }
        mults.len() as i32
    }

    /// 1-based compact index of the domain-end knot (the reference's
    /// last-knot index): the last entry whose cumulative
    /// multiplicity from the tail passes `degree`.
    pub fn last_uknot_index(&self) -> i32 {
        let (_, mults) = self.knots_mults();
        let mut cum = 0;
        for (i, &m) in mults.iter().enumerate().rev() {
            cum += m;
            if cum > self.degree as i32 {
                return i as i32 + 1;
            }
        }
        1
    }

    /// Whether the carrier is Bezier-shaped: one clamped span on `[0, 1]`
    /// (the `beziercurve` construction and the `InsertPoleAfter` family).
    pub fn is_bezier(&self) -> bool {
        self.knots.len() == 2 * (self.degree + 1)
            && self.knots[0] == 0.0
            && self.knots[self.knots.len() - 1] == 1.0
    }

    /// The reference's knot insertion: each pair
    /// `(knot, mult)` states the TARGET multiplicity at `knot` (the
    /// reference's `Add = false`). Validates the knot window and refines the
    /// poles through the reference Boor scheme (`bspl_ops`).
    pub fn insert_knots_pairs(&mut self, pairs: &[(f64, i32)]) -> Result<(), GeomError> {
        let (knots, mults) = self.knots_mults();
        let insertions: Vec<crate::bspl_ops::KnotInsertion> = pairs
            .iter()
            .map(|&(knot, target)| crate::bspl_ops::KnotInsertion::new(knot, target))
            .collect();
        if insertions.is_empty() {
            return Ok(());
        }
        let (nb_poles, _) =
            crate::bspl_ops::prepare_insertions(self.degree, &knots, &mults, &insertions, 1.0e-9)
                .ok_or(GeomError::InvalidKnots)?;
        if nb_poles == self.controls.len() {
            return Ok(());
        }
        // The blends run on the HOMOGENEOUS poles (w*x, w*y, w*z, w) — the
        // space they are exact in for rational carriers (the reference's
        // pole packing); the ops answer in the same space.
        let homogeneous = homogeneous_controls(&self.controls);
        let (np, nk, nm) =
            crate::bspl_ops::insert_knots(self.degree, &homogeneous, &knots, &mults, &insertions);
        self.controls = unhomogeneous_controls(&np);
        self.knots = expand_knots(&nk, &nm);
        Ok(())
    }

    /// Single-knot convenience wrapper over [`BSplineCurve::insert_knots_pairs`].
    pub fn insert_knot(&mut self, u: f64, target_mult: i32) -> Result<(), GeomError> {
        self.insert_knots_pairs(&[(u, target_mult)])
    }

    /// The exact piece of this clamped curve between `u1` and `u2`
    /// (`u1 < u2`), clamped at both ends with the same degree and control
    /// weights (the reference's segment constructor: insert each interior
    /// end to multiplicity `degree`, then keep the pole block between the
    /// two end control points and re-clamp the piece).
    pub fn segment(&self, u1: f64, u2: f64) -> Result<Self, GeomError> {
        let (dom0, dom1) = self.domain();
        let span = dom1 - dom0;
        if !u1.is_finite() || !u2.is_finite() || u1 >= u2 {
            return Err(GeomError::DegenerateDomain);
        }
        let snap = 1.0e-9 * span;
        if u1 < dom0 - snap || u2 > dom1 + snap {
            return Err(GeomError::OutOfDomain);
        }
        let snap_to_knot = |t: f64| -> f64 {
            let mut best = t;
            let mut best_d = snap;
            for &k in &self.knots {
                let d = (k - t).abs();
                if d <= best_d && k >= dom0 && k <= dom1 {
                    best_d = d;
                    best = k;
                }
            }
            best
        };
        let (a, b) = (
            snap_to_knot(u1).clamp(dom0, dom1),
            snap_to_knot(u2).clamp(dom0, dom1),
        );
        if a >= b {
            return Err(GeomError::DegenerateDomain);
        }
        let p = self.degree;
        let mut refined = self.clone();
        let pairs: Vec<(f64, i32)> = [a, b]
            .iter()
            .filter(|&&t| t > dom0 + snap && t < dom1 - snap)
            .map(|&t| (t, p as i32))
            .collect();
        if !pairs.is_empty() {
            refined.insert_knots_pairs(&pairs)?;
        }
        let knots = refined.knots();
        let count = |t: f64| knots.iter().filter(|&&k| k == t).count();
        let first_a = knots
            .iter()
            .position(|&k| k == a)
            .ok_or(GeomError::InvalidKnots)?;
        let first_b = knots
            .iter()
            .position(|&k| k == b)
            .ok_or(GeomError::InvalidKnots)?;
        let from = first_a + count(a) - 1 - p;
        let to = first_b - 1;
        if from > to || to >= refined.controls.len() {
            return Err(GeomError::CountsMismatch);
        }
        let controls = refined.controls[from..=to].to_vec();
        let mut new_knots = Vec::with_capacity(controls.len() + p + 1);
        new_knots.extend(std::iter::repeat_n(a, p + 1));
        new_knots.extend(knots.iter().copied().filter(|&k| k > a && k < b));
        new_knots.extend(std::iter::repeat_n(b, p + 1));
        if new_knots.len() != controls.len() + p + 1 {
            return Err(GeomError::CountsMismatch);
        }
        Self::try_new(p, new_knots, controls)
    }

    /// The reference's knot removal: reduce the multiplicity of the
    /// compact knot `index` (1-based) to `mult`, rejecting when the
    /// anti-Boor deviation exceeds `tol`. Returns true when the carrier is
    /// unchanged or the removal succeeded (the reference return convention).
    pub fn remove_knot(&mut self, index: i32, mult: i32, tol: f64) -> bool {
        if mult < 0 {
            return true;
        }
        let (knots, mults) = self.knots_mults();
        if index < 1 || index as usize > knots.len() {
            return false;
        }
        // Reference rule: step <= 0 is already at the target.
        if mults[(index - 1) as usize] <= mult {
            return true;
        }
        let homogeneous = homogeneous_controls(&self.controls);
        match crate::bspl_ops::remove_knot(
            index,
            mult,
            self.degree,
            &homogeneous,
            &knots,
            &mults,
            tol,
        ) {
            Some((np, nk, nm)) => {
                self.controls = unhomogeneous_controls(&np);
                self.knots = expand_knots(&nk, &nm);
                true
            }
            None => false,
        }
    }

    /// Degree elevation to `new_degree` (`incdeg`): full segmentation plus
    /// the closed-form Bezier elevation per piece — docs/tech-selection.md
    /// 11. The geometry is unchanged; the pole count matches the
    /// reference's degree increase (`poles + step * interior knot count`)
    /// and interior knots end at multiplicity `new_degree`.
    pub fn increase_degree(&mut self, new_degree: usize) -> Result<(), GeomError> {
        if new_degree <= self.degree {
            return Err(GeomError::DegreeTooSmall);
        }
        let (iknots, imults) = self.knots_mults();
        // Segment-ize: interior knots up to multiplicity `degree` turn each
        // span into a Bezier piece (the InsertKnots target semantics).
        for (i, &k) in iknots.iter().enumerate() {
            let interior = i > 0 && i + 1 < iknots.len();
            if interior && imults[i] < self.degree as i32 {
                self.insert_knot(k, self.degree as i32)?;
            }
        }
        // Fully segmented, the pole blocks overlap at each junction knot
        // (interior multiplicity = degree): piece j spans the poles
        // [j*degree .. j*degree + degree].
        let pieces = (self.controls.len() - 1) / self.degree;
        // The Bernstein elevation runs on the HOMOGENEOUS poles (w*x, w*y,
        // w*z, w), so rational weights elevate together with their
        // positions; the raw (x, y, z, w) controls come back at the end.
        let mut lifted: Vec<Vector4<f64>> = self.controls.iter().map(homogeneous).collect();
        for _ in self.degree..new_degree {
            let p = self.degree;
            let src = lifted.clone();
            let mut elevated = Vec::with_capacity(src.len() + pieces);
            for piece in 0..pieces {
                let at = piece * p;
                if piece == 0 {
                    // Q_0 = P_0; every later piece's first pole IS the
                    // previous piece's final push (the shared junction).
                    elevated.push(src[at]);
                }
                for i in 1..=p {
                    // Q_i = (i/(p+1)) P_{i-1} + (1 - i/(p+1)) P_i.
                    let t = i as f64 / (p + 1) as f64;
                    elevated.push(t * src[at + i - 1] + (1.0 - t) * src[at + i]);
                }
                elevated.push(src[at + p]);
            }
            lifted = elevated;
            self.degree += 1;
        }
        self.controls = lifted
            .iter()
            .map(|h| Vector4::new(h.x / h.w, h.y / h.w, h.z / h.w, h.w))
            .collect();
        // Rebuild the knot vector: ends at new_degree+1, interior knots at
        // new_degree (the reassembled Bezier pieces).
        let iknots = self.knots_mults().0;
        let mut rebuilt = Vec::with_capacity(iknots.len() * (self.degree + 1));
        for (i, &k) in iknots.iter().enumerate() {
            let m = if i == 0 || i + 1 == iknots.len() {
                self.degree + 1
            } else {
                self.degree
            };
            for _ in 0..m {
                rebuilt.push(k);
            }
        }
        self.knots = rebuilt;
        Ok(())
    }

    /// The reference's move-point: displace the curve point at `u` by
    /// `displ` through the poles in
    /// 1-based `[index1, index2]`, distributing the move over the active
    /// window by the inverse basis weights. Returns the modified pole range.
    ///
    /// The rational arm is always taken (the reference passes the weights
    /// even for unit weights; with `w = 1` the coefficient degenerates to
    /// the polynomial one).
    pub fn move_point(
        &mut self,
        u: f64,
        displ: nalgebra::Vector3<f64>,
        index1: i32,
        index2: i32,
    ) -> (i32, i32) {
        let p = self.degree as i32;
        let n = self.controls.len();
        let k = span(&self.knots, n, self.degree, u);
        let first_nonzero = k - self.degree; // 0-based pole of the window start
        let table = basis_funs(self.degree, &self.knots, u, k);
        // Basis value of the 1-based pole j: table[j - 1 - first_nonzero].
        let basis = |j: i32| -> f64 { table[(j - 1 - first_nonzero as i32) as usize] };
        let mut first_index = first_nonzero as i32 + 1;
        let mut last_index = first_nonzero as i32 + p;
        if first_index < index1 {
            first_index = index1;
        }
        if last_index > index2 {
            last_index = index2;
        }
        // kk1: the pole with the largest basis value in the allowed window.
        let mut kk1 = 0i32;
        let mut max_value = 0.0f64;
        for j in first_index..=last_index {
            if basis(j) > max_value {
                kk1 = j;
                max_value = basis(j);
            }
        }
        let mut kk2 = kk1;
        if kk1 < last_index && (basis(kk1 + 1) - max_value).abs() < 1.0e-10 {
            kk2 = kk1 + 1;
        }
        // D1 over the allowed window with the pole-distance weighting, D2
        // over the whole active window.
        let dval = |j: i32| -> f64 {
            if j < kk1 {
                (kk1 - j) as f64
            } else if j > kk2 {
                (j - kk2) as f64
            } else {
                0.0
            }
        };
        let mut d1 = 0.0;
        for j in first_index..=last_index {
            d1 += self.controls[(j - 1) as usize].w * basis(j) / (dval(j) + 1.0);
        }
        let mut d2 = 0.0;
        for (offset, &b) in table.iter().enumerate() {
            d2 += b * self.controls[first_nonzero + offset].w;
        }
        let coef = d2 / d1;
        for j in first_index..=last_index {
            let i = (j - 1) as usize;
            let step = (coef / (dval(j) + 1.0)) * displ;
            let c = &mut self.controls[i];
            c.x += step.x;
            c.y += step.y;
            c.z += step.z;
        }
        (first_index, last_index)
    }

    /// The reference's move-point-and-tangent: move the curve point at `u`
    /// by `delta` and its tangent by
    /// `delta_deriv` through two cubic ramp functions built over the
    /// Schoenberg (Greville) abscissae. `start_cond`/`end_cond` bound the
    /// pole range that may move (the reference's
    /// `StartingCondition`/`EndingCondition`,
    /// -1 ..= degree). Returns 0 on success, the reference's error status
    /// otherwise; the carrier is unchanged on a nonzero status.
    pub fn move_point_and_tangent(
        &mut self,
        u: f64,
        delta: nalgebra::Vector3<f64>,
        delta_deriv: nalgebra::Vector3<f64>,
        tolerance: f64,
        start_cond: i32,
        end_cond: i32,
    ) -> i32 {
        let p = self.degree;
        let num_poles = self.controls.len();
        let conditions = start_cond + end_cond + 4;
        if !(start_cond >= -1 && start_cond <= p as i32 && end_cond >= -1 && end_cond <= p as i32)
            || conditions as usize > num_poles
        {
            return 2;
        }
        // The window the poles may move in, on the FLAT knot vector (the
        // reference indexes are 1-based: flat knots from Lower + Degree up
        // to Upper - Degree = the domain ends).
        let (dom0, dom1) = self.domain();
        let within = if start_cond == -1 {
            dom0 <= u
        } else {
            dom0 + tolerance < u
        } && if end_cond == -1 {
            dom1 >= u
        } else {
            dom1 - tolerance > u
        };
        if !within {
            return 1;
        }
        // Schoenberg points: pole i (1-based) averages knots(i+1)..
        // knots(i+degree) in the reference, the 0-based window
        // knots[i..i+degree] for i = 1-based ii minus one — i.e. this
        // loop's `knots[i + 1..i + 1 + p]` (the reference's Schoenberg
        // indexing; an off-by-one here shifts every ramp anchor).
        let schoenberg: Vec<f64> = (0..num_poles)
            .map(|i| {
                let sum: f64 = self.knots[i + 1..i + 1 + p].iter().sum();
                sum / p as f64
            })
            .collect();
        let start_num_poles = (start_cond + 2) as usize; // 1-based pole index
        let end_num_poles = num_poles - end_cond as usize - 1;
        let index = locate_in_sorted(&schoenberg, u, start_num_poles - 1, end_num_poles - 1);
        // The reference compares against the FLAT knots in the third arm,
        // not the Schoenberg points — ported
        // verbatim.
        let other_index = if index == start_num_poles - 1 {
            index + 1
        } else if index == end_num_poles - 1 || u - self.knots[index] < self.knots[index + 1] - u {
            index - 1
        } else {
            index + 1
        };
        // Ramp anchors, extrapolated when the movable window touches the
        // curve ends.
        let start_value = if start_num_poles == 1 {
            2.0 * schoenberg[0] - schoenberg[num_poles - 1]
        } else {
            schoenberg[start_num_poles - 2]
        };
        let end_value = if end_num_poles == num_poles {
            2.0 * schoenberg[num_poles - 1] - schoenberg[0]
        } else {
            schoenberg[end_num_poles]
        };
        let mut first_fn = vec![0.0f64; num_poles];
        let mut second_fn = vec![0.0f64; num_poles];
        for ii in (start_num_poles - 1)..=index {
            let value = (schoenberg[ii] - start_value) / (schoenberg[index] - start_value);
            first_fn[ii] = value * value * value;
        }
        for ii in index..end_num_poles {
            let value = (end_value - schoenberg[ii]) / (end_value - schoenberg[index]);
            first_fn[ii] = value * value * value;
        }
        for ii in (start_num_poles - 1)..=other_index {
            let value = (schoenberg[ii] - start_value) / (schoenberg[other_index] - start_value);
            second_fn[ii] = value * value * value;
        }
        for ii in other_index..end_num_poles {
            let value = (end_value - schoenberg[ii]) / (end_value - schoenberg[other_index]);
            second_fn[ii] = value * value * value;
        }
        // Evaluate both ramps at `u` (value + derivative) in rational form
        // over the carrier's weights — the same arm of the reference's
        // homogeneous evaluation + rational derivatives takes.
        let f1 = self.eval_pole_function(&first_fn, u);
        let f2 = self.eval_pole_function(&second_fn, u);
        // The 2x2 system: f1(U) a + f2(U) b = delta and
        // f1'(U) a + f2'(U) b = delta_deriv, i.e. A^T [a; b] = [delta; dd].
        let det = f1[0] * f2[1] - f1[1] * f2[0];
        if det == 0.0 || !det.is_finite() {
            return 2;
        }
        let m00 = f2[1] / det;
        let m01 = -f1[1] / det;
        let m10 = -f2[0] / det;
        let m11 = f1[0] / det;
        // a = column 1 of A^{-1} dotted with (delta, dd) — the transpose
        // solve.
        let a = m00 * delta + m10 * delta_deriv;
        let b = m01 * delta + m11 * delta_deriv;
        for i in 0..num_poles {
            let step = first_fn[i] * a + second_fn[i] * b;
            let c = &mut self.controls[i];
            c.x += step.x;
            c.y += step.y;
            c.z += step.z;
        }
        0
    }

    /// Value and first derivative at `u` of the scalar spline whose poles
    /// are `values` under THIS carrier's knot vector and weights (the
    /// homogeneous-evaluation arm of the reference's ramp evaluation).
    fn eval_pole_function(&self, values: &[f64], u: f64) -> [f64; 2] {
        let n = self.controls.len();
        let k = span(&self.knots, n, self.degree, u);
        let table = basis_funs(self.degree, &self.knots, u, k);
        // Basis derivatives (A1.7 over the same window).
        let sub = basis_funs(self.degree - 1, &self.knots, u, k);
        let mut d_weights = vec![0.0f64; self.degree + 1];
        for j in 0..=self.degree {
            let i = k - self.degree + j;
            let denom_left = self.knots[i + self.degree] - self.knots[i];
            let term_left = if denom_left > 0.0 && j >= 1 {
                sub[j - 1] / denom_left
            } else {
                0.0
            };
            let denom_right = self.knots[i + self.degree + 1] - self.knots[i + 1];
            let term_right = if denom_right > 0.0 && j < self.degree {
                sub[j] / denom_right
            } else {
                0.0
            };
            d_weights[j] = self.degree as f64 * (term_left - term_right);
        }
        let mut value = 0.0;
        let mut dvalue = 0.0;
        let mut w = 0.0;
        let mut dw = 0.0;
        for (j, &b) in table.iter().enumerate() {
            let pole = k - self.degree + j;
            let weight = self.controls[pole].w;
            value += b * weight * values[pole];
            dvalue += d_weights[j] * weight * values[pole];
            w += b * weight;
            dw += d_weights[j] * weight;
        }
        // Rational form: (A/W)' = (A' - f W')/W (the reference's rational
        // derivative rule).
        let f = value / w;
        [f, (dvalue - f * dw) / w]
    }
}

/// The reference's parameter location over a strictly increasing array (the
/// Schoenberg
/// points): the position `index` in `[from, to-1]` with `a[index] <= u` and
/// `u <= a[index + 1]`, epsilon-snapped as in the reference (the
/// Hunt + epsilon bump + clamp; the zero-width-while loop is dead on a
/// strictly increasing array).
fn locate_in_sorted(a: &[f64], u: f64, from: usize, to: usize) -> usize {
    // Hunt: the largest index with a[index] <= u (a is ascending).
    let mut index = from;
    for (i, &v) in a.iter().enumerate().skip(from).take(to + 1 - from) {
        if v <= u {
            index = i;
        } else {
            break;
        }
    }
    // Epsilon snap to the next entry when u sits on it.
    let eps = f64::EPSILON * (a.last().unwrap_or(&0.0).abs().max(u.abs()));
    if index + 1 < a.len() && (u - a[index + 1]).abs() <= eps {
        index += 1;
    }
    index.min(to.saturating_sub(1)).max(from)
}

/// Largest `k` in `[degree, n-1]` with `knots[k] <= t`, clamped for `t` at the
/// upper domain end.
pub(crate) fn span(knots: &[f64], n: usize, degree: usize, t: f64) -> usize {
    if t >= knots[n] {
        return n - 1;
    }
    degree + knots[degree + 1..n].partition_point(|&knot| knot <= t)
}

/// Homogeneous lift of a control point: `(w*x, w*y, w*z, w)`.
fn homogeneous(c: &Vector4<f64>) -> Vector4<f64> {
    Vector4::new(c.w * c.x, c.w * c.y, c.w * c.z, c.w)
}

/// Cox-de Boor basis functions of degree `degree` on the control window whose
/// last index is the span `k`.
///
/// Zero-width knot spans contribute nothing (their quotients are skipped),
/// and the half-open span convention with a closed last span comes from
/// [`span`], so the clamped ends evaluate to exactly the first/last control.
pub(crate) fn basis_funs(degree: usize, knots: &[f64], t: f64, k: usize) -> Vec<f64> {
    let mut n = Vec::new();
    basis_funs_into(degree, knots, t, k, &mut n);
    n
}

/// Stack capacity for the basis values of one parameter direction.
const BASIS_STACK: usize = 32;

/// Fills the first `degree + 1` entries of `n` with the Cox-de Boor basis
/// functions of degree `degree` on the control window ending at span `k`.
fn basis_funs_slice(degree: usize, knots: &[f64], t: f64, k: usize, n: &mut [f64]) {
    // NURBS Book A2.2: n[r] holds the degree-(j-1) basis during level j, and
    // zero-width knot spans make the quotient zero (their basis is zero).
    let n = &mut n[..=degree];
    n.fill(0.0);
    n[0] = 1.0;
    for j in 1..=degree {
        let mut saved = 0.0;
        for r in 0..j {
            let denom = knots[k + 1 + r] - knots[k - j + 1 + r];
            let temp = if denom > 0.0 { n[r] / denom } else { 0.0 };
            n[r] = saved + (knots[k + 1 + r] - t) * temp;
            saved = (t - knots[k - j + 1 + r]) * temp;
        }
        n[j] = saved;
    }
    // The exact clamped domain end: every span left of k is zero-width at
    // the final knot, the half-open recursion collapses to all zeros, and
    // the basis there is the last one (the curve closes onto its final
    // control point).
    if n.iter().all(|&v| v == 0.0) {
        n[degree] = 1.0;
    }
}

/// Fills `n` with the Cox-de Boor basis functions of degree `degree` on the
/// control window whose last index is the span `k`, reusing the buffer.
pub(crate) fn basis_funs_into(degree: usize, knots: &[f64], t: f64, k: usize, n: &mut Vec<f64>) {
    n.clear();
    n.resize(degree + 1, 0.0);
    basis_funs_slice(degree, knots, t, k, n);
}

/// Basis functions and derivatives up to order `max_order` over the
/// control window ending at span `k`: `ders[order][j]` is the order
/// derivative of the basis multiplying control `k - degree + j`.
fn basis_funs_derivs(
    degree: usize,
    knots: &[f64],
    t: f64,
    k: usize,
    max_order: usize,
) -> Vec<Vec<f64>> {
    let p = degree;
    let max = max_order.min(p);
    let mut ders = vec![vec![0.0; p + 1]; max_order + 1];
    let mut base = Vec::new();
    basis_funs_into(p, knots, t, k, &mut base);
    ders[0][..=p].copy_from_slice(&base[..=p]);
    if max >= 1 {
        let mut table1 = Vec::new();
        basis_funs_into(p - 1, knots, t, k, &mut table1);
        let low1 = k + 1 - p;
        let n1 = |index: usize| -> f64 {
            if index >= low1 && index < low1 + table1.len() {
                table1[index - low1]
            } else {
                0.0
            }
        };
        let mut table2 = Vec::new();
        if max >= 2 && p >= 2 {
            basis_funs_into(p - 2, knots, t, k, &mut table2);
        }
        let low2 = k + 2 - p;
        let n2 = |index: usize| -> f64 {
            if index >= low2 && index < low2 + table2.len() {
                table2[index - low2]
            } else {
                0.0
            }
        };
        let denom_p = |index: usize| -> f64 {
            if index + p >= knots.len() {
                return 0.0;
            }
            let d = knots[index + p] - knots[index];
            if d > 0.0 { d } else { 0.0 }
        };
        let t_value = |index: usize| -> f64 {
            let d = denom_p(index);
            if d > 0.0 { n1(index) / d } else { 0.0 }
        };
        let t_prime = |index: usize| -> f64 {
            if p < 2 {
                return 0.0;
            }
            let d = denom_p(index);
            if d <= 0.0 {
                return 0.0;
            }
            let left = {
                let den = knots[index + p - 1] - knots[index];
                if den > 0.0 { n2(index) / den } else { 0.0 }
            };
            let right = {
                let den = knots[index + p] - knots[index + 1];
                if den > 0.0 { n2(index + 1) / den } else { 0.0 }
            };
            ((p - 1) as f64 * (left - right)) / d
        };
        for (j, value) in ders[1].iter_mut().enumerate().take(p + 1) {
            let i = k - p + j;
            *value = p as f64 * (t_value(i) - t_value(i + 1));
        }
        if max >= 2 {
            for (j, value) in ders[2].iter_mut().enumerate().take(p + 1) {
                let i = k - p + j;
                *value = p as f64 * (t_prime(i) - t_prime(i + 1));
            }
        }
    }
    ders
}

/// The controls in HOMOGENEOUS form `(w*x, w*y, w*z, w)` — the space the
/// knot-operation blends are exact in for rational carriers.
fn homogeneous_controls(controls: &[Vector4<f64>]) -> Vec<Vector4<f64>> {
    controls.iter().map(homogeneous).collect()
}

/// Window offset holding the largest basis value; ties keep the first.
fn basis_peak(basis: &[f64]) -> usize {
    let mut best = 0;
    for (index, &value) in basis.iter().enumerate().skip(1) {
        if value > basis[best] {
            best = index;
        }
    }
    best
}

/// The inverse of [`homogeneous_controls`].
fn unhomogeneous_controls(homogeneous: &[Vector4<f64>]) -> Vec<Vector4<f64>> {
    homogeneous
        .iter()
        .map(|c| Vector4::new(c.x / c.w, c.y / c.w, c.z / c.w, c.w))
        .collect()
}

/// The expanded knot vector from the compact (knots, mults) form.
fn expand_knots(knots: &[f64], mults: &[i32]) -> Vec<f64> {
    let mut flat = Vec::with_capacity(mults.iter().map(|&m| m.max(0) as usize).sum());
    for (&k, &m) in knots.iter().zip(mults.iter()) {
        for _ in 0..m.max(0) {
            flat.push(k);
        }
    }
    flat
}

/// The derivative-curve poles (NURBS Book A3.3): `Q_i = q (P_{i+1} - P_i)
/// / (V[i+q+1] - V[i+1])` over the SAME knot vector, for a degree-`q`
/// spline; the derivative spline itself runs on `knots[1..len-1]`. A zero
/// span (degenerate pair) contributes a zero pole.
fn derivative_poles(poles: &[Vector4<f64>], degree: usize, knots: &[f64]) -> Vec<Vector4<f64>> {
    let q = degree as f64;
    (0..poles.len().saturating_sub(1))
        .map(|i| {
            let denom = knots[i + degree + 1] - knots[i + 1];
            if denom == 0.0 {
                Vector4::zeros()
            } else {
                q * (poles[i + 1] - poles[i]) / denom
            }
        })
        .collect()
}

/// Plain de Boor evaluation of a polynomial spline in homogeneous pole form
/// (no further lift or division — the callers manage the quotient rule).
fn plain_eval(degree: usize, knots: &[f64], poles: &[Vector4<f64>], t: f64) -> Vector4<f64> {
    let k = span(knots, poles.len(), degree, t);
    let basis = basis_funs(degree, knots, t, k);
    let mut h = Vector4::zeros();
    for (offset, &b) in basis.iter().enumerate() {
        h += b * poles[k - degree + offset];
    }
    h
}

/// Elevates one pole line and pins the shared knot vector: the first line
/// donates its elevated knots, every later line must reproduce them (all
/// lines start from the same knots, so a mismatch would corrupt the tensor
/// product).
fn elevate_line(
    line: &mut BSplineCurve,
    new_degree: usize,
    knots: &mut Option<Vec<f64>>,
) -> Result<Vec<Vector4<f64>>, GeomError> {
    line.increase_degree(new_degree)?;
    match knots {
        Some(shared) if line.knots() != shared.as_slice() => Err(GeomError::InvalidKnots),
        Some(_) => Ok(line.controls().to_vec()),
        None => {
            *knots = Some(line.knots().to_vec());
            Ok(line.controls().to_vec())
        }
    }
}

impl BSplineCurve {
    /// The two poles of an affine degree-one spline: a straight segment.
    fn segment_ends(&self) -> Option<(Point3<f64>, Point3<f64>)> {
        if self.degree != 1 || self.controls.len() != 2 {
            return None;
        }
        let (p0, p1) = (self.controls[0], self.controls[1]);
        if p0.w <= 0.0 || p1.w <= 0.0 || (p0.w - p1.w).abs() > 1.0e-12 * p0.w.max(p1.w) {
            return None;
        }
        Some((Point3::new(p0.x, p0.y, p0.z), Point3::new(p1.x, p1.y, p1.z)))
    }

    /// The straight carrier of a degree-one two-pole spline under its own
    /// parameterization: the unit-speed line through the first pole and
    /// the scale from the spline's parameter to arc length, so that
    /// `point(u)` agrees with `line.point(scale * (u - domain.0))` over
    /// the whole domain. Differing weights answer `None`.
    pub fn straight(&self) -> Option<(crate::Line3, f64)> {
        let (a, b) = self.segment_ends()?;
        let delta = b - a;
        let chord = delta.norm();
        let (d0, d1) = self.domain();
        if !chord.is_finite() || chord <= 1.0e-12 || !(d1 - d0).is_finite() || d1 <= d0 {
            return None;
        }
        let line = crate::Line3::try_new(a, delta / chord).ok()?;
        Some((line, chord / (d1 - d0)))
    }

    /// The straight carrier of a degree-one two-pole spline over its own
    /// domain: the exact line whose arc-length parameterization the
    /// conversion preserves (`point(t)` agrees with the line over the
    /// whole domain). Differing weights or a domain span away from the
    /// chord answer `None`.
    pub fn line_view(&self) -> Option<crate::Line3> {
        let (line, scale) = self.straight()?;
        let (d0, d1) = self.domain();
        if (scale - 1.0).abs() * (d1 - d0) > 1.0e-9 * (scale * (d1 - d0)).max(1.0) {
            return None;
        }
        crate::Line3::try_new(line.origin() - line.derivative() * d0, line.derivative()).ok()
    }
}

/// An affine bilinear patch: `point(u, v) = origin + x * (u - u0) + y * (v - v0)`.
struct AffinePatch {
    origin: Point3<f64>,
    x: Vector3<f64>,
    y: Vector3<f64>,
    u0: f64,
    v0: f64,
}

impl BSplineSurface {
    /// The affine form of a degree-one two-pole-per-direction patch whose
    /// four equal-weight corners form a parallelogram.
    fn affine_patch(&self) -> Option<AffinePatch> {
        if self.degree_u != 1 || self.degree_v != 1 || self.n_u != 2 || self.n_v != 2 {
            return None;
        }
        if self.controls.len() != 4 {
            return None;
        }
        let weight = self.controls[0].w;
        if weight <= 0.0
            || self
                .controls
                .iter()
                .any(|c| (c.w - weight).abs() > 1.0e-12 * weight)
        {
            return None;
        }
        let corner = |idx: usize| {
            let c = self.controls[idx];
            Point3::new(c.x, c.y, c.z)
        };
        let (p00, p10, p01, p11) = (corner(0), corner(1), corner(2), corner(3));
        let ((u0, u1), (v0, v1)) = self.domain();
        if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite())
            || u1 <= u0
            || v1 <= v0
        {
            return None;
        }
        let x = (p10 - p00) / (u1 - u0);
        let y = (p01 - p00) / (v1 - v0);
        let scale = x.norm().max(y.norm()).max(1.0);
        if ((p11 - p10) - (p01 - p00)).norm() > 1.0e-9 * scale {
            return None;
        }
        Some(AffinePatch {
            origin: p00,
            x,
            y,
            u0,
            v0,
        })
    }

    /// The plane of an affine rectangular patch: degree one in both
    /// directions, four equal-weight corners forming a parallelogram with
    /// orthogonal axes. The returned frame is normalized; its
    /// `point(u, v)` matches the surface exactly when the axes are unit
    /// length (the exact image of a planar face conversion).
    pub fn planar_view(&self) -> Option<crate::Plane> {
        let patch = self.affine_patch()?;
        let x_norm = patch.x.norm();
        let y_norm = patch.y.norm();
        if x_norm <= 1.0e-12
            || y_norm <= 1.0e-12
            || patch.x.dot(&patch.y).abs() > 1.0e-9 * x_norm * y_norm
        {
            return None;
        }
        let x_dir = patch.x / x_norm;
        let y_dir = patch.y / y_norm;
        let origin = patch.origin - x_dir * patch.u0 - y_dir * patch.v0;
        crate::Plane::try_new(origin, x_dir, y_dir).ok()
    }

    /// The geometric plane of a planar spline surface: an affine bilinear
    /// patch, or any spline whose control points lie in one plane. The frame
    /// is orthonormal with its normal matching the parameterization's
    /// `Su x Sv` orientation; unlike [`Self::planar_view`] the parameters
    /// are not preserved.
    pub fn plane_carrier(&self) -> Option<crate::Plane> {
        if let Some(patch) = self.affine_patch() {
            let x_norm = patch.x.norm();
            let normal = patch.x.cross(&patch.y);
            let n_norm = normal.norm();
            if x_norm <= 1.0e-12 || n_norm <= 1.0e-12 {
                return None;
            }
            let x_dir = patch.x / x_norm;
            // The frame's second axis lies in the patch, perpendicular to the
            // first: the frame's normal is then the patch's.
            let y_dir = normal.cross(&x_dir) / n_norm;
            return crate::Plane::try_new(patch.origin, x_dir, y_dir).ok();
        }
        self.coplanar_plane()
    }

    /// The plane through all control points of a non-degenerate spline with
    /// positive weights. This covers planar surfaces whose parameterization
    /// is not bilinear (for example a degree-two patch with a still row of
    /// control points).
    fn coplanar_plane(&self) -> Option<crate::Plane> {
        let points: Vec<Point3<f64>> = self
            .controls
            .iter()
            .map(|c| {
                (c.w.is_finite()
                    && c.w > 0.0
                    && c.x.is_finite()
                    && c.y.is_finite()
                    && c.z.is_finite())
                .then_some(Point3::new(c.x, c.y, c.z))
            })
            .collect::<Option<Vec<_>>>()?;
        let p0 = *points.first()?;
        let scale = points
            .iter()
            .fold(1.0_f64, |acc, p| acc.max(p.coords.norm()));
        let tol = 1.0e-9 * scale;
        let e1 = points.iter().map(|p| p - p0).find(|v| v.norm() > tol)?;
        let normal = points
            .iter()
            .filter_map(|p| {
                let v = p - p0;
                let n = e1.cross(&v);
                (n.norm() > tol * e1.norm()).then_some(n)
            })
            .next()?
            .normalize();
        if points.iter().any(|p| (p - p0).dot(&normal).abs() > tol) {
            return None;
        }
        let ((u0, u1), (v0, v1)) = self.domain();
        if !(u0.is_finite()
            && u1.is_finite()
            && v0.is_finite()
            && v1.is_finite()
            && u1 > u0
            && v1 > v0)
        {
            return None;
        }
        let grid = 4usize;
        let mut alignment = 0.0_f64;
        'orient: for iu in 0..=grid {
            for iv in 0..=grid {
                let u = u0 + (u1 - u0) * iu as f64 / grid as f64;
                let v = v0 + (v1 - v0) * iv as f64 / grid as f64;
                let Ok((_, du, dv)) = self.point_and_derivatives(u, v) else {
                    continue;
                };
                let cross = du.cross(&dv);
                if cross.norm() > 1.0e-12 * du.norm() * dv.norm() {
                    alignment = cross.dot(&normal);
                    break 'orient;
                }
            }
        }
        if alignment == 0.0 {
            return None;
        }
        let normal = if alignment < 0.0 { -normal } else { normal };
        let (uc, vc) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let origin = self.point(uc, vc).ok()?;
        let x_dir = self
            .u_derivative(uc, vc)
            .ok()
            .filter(|d| d.norm() > 1.0e-12)
            .map(|d| d.normalize())
            .unwrap_or_else(|| {
                let axis = if normal.x.abs() < 0.9 {
                    nalgebra::Vector3::x()
                } else {
                    nalgebra::Vector3::y()
                };
                (axis - normal * axis.dot(&normal)).normalize()
            });
        let y_dir = normal.cross(&x_dir);
        crate::Plane::try_new(origin, x_dir, y_dir).ok()
    }

    /// The exact `(u, v)` of a point on a bilinear patch (degree one in
    /// both directions over four equal-weight poles): the affine closed
    /// form when the corners form a parallelogram, else a Gauss-Newton
    /// solve from the domain center. A point off the patch answers the
    /// nearest parameter inside the domain. Non-bilinear carriers answer
    /// `None`.
    pub fn bilinear_uv(&self, p: Point3<f64>) -> Option<(f64, f64)> {
        if let Some(uv) = self.affine_uv(p) {
            return Some(uv);
        }
        if self.degree_u != 1 || self.degree_v != 1 || self.n_u != 2 || self.n_v != 2 {
            return None;
        }
        if self.controls.len() != 4 {
            return None;
        }
        let weight = self.controls[0].w;
        if weight <= 0.0
            || self
                .controls
                .iter()
                .any(|c| (c.w - weight).abs() > 1.0e-12 * weight)
        {
            return None;
        }
        let ((u0, u1), (v0, v1)) = self.domain();
        if !(u0.is_finite() && u1.is_finite() && v0.is_finite() && v1.is_finite())
            || u1 <= u0
            || v1 <= v0
        {
            return None;
        }
        let mut u = 0.5 * (u0 + u1);
        let mut v = 0.5 * (v0 + v1);
        let scale = p.coords.norm().max(1.0);
        for _ in 0..24 {
            let q = self.point(u, v).ok()?;
            let r = p - q;
            if r.norm() <= 1.0e-12 * scale {
                break;
            }
            let du = self.u_derivative(u, v).ok()?;
            let dv = self.v_derivative(u, v).ok()?;
            let g00 = du.dot(&du);
            let g01 = du.dot(&dv);
            let g11 = dv.dot(&dv);
            let rhs0 = du.dot(&r);
            let rhs1 = dv.dot(&r);
            let det = g00 * g11 - g01 * g01;
            if det.abs() <= 1.0e-30 {
                return None;
            }
            let step_u = (g11 * rhs0 - g01 * rhs1) / det;
            let step_v = (g00 * rhs1 - g01 * rhs0) / det;
            u = (u + step_u).clamp(u0, u1);
            v = (v + step_v).clamp(v0, v1);
            if step_u.abs() + step_v.abs() <= 1.0e-14 {
                break;
            }
        }
        Some((u, v))
    }

    /// The exact `(u, v)` of a point on the affine patch's plane: the
    /// two-by-two normal-equation solve of [`Self::plane_carrier`]'s
    /// patch. Other surfaces answer `None`.
    pub fn affine_uv(&self, p: Point3<f64>) -> Option<(f64, f64)> {
        let patch = self.affine_patch()?;
        let d = p - patch.origin;
        let g00 = patch.x.dot(&patch.x);
        let g01 = patch.x.dot(&patch.y);
        let g11 = patch.y.dot(&patch.y);
        let det = g00 * g11 - g01 * g01;
        if !det.is_finite() || det <= 1.0e-30 {
            return None;
        }
        let a = d.dot(&patch.x);
        let b = d.dot(&patch.y);
        Some((
            (a * g11 - b * g01) / det + patch.u0,
            (b * g00 - a * g01) / det + patch.v0,
        ))
    }
}

/// A clamped tensor-product B-spline surface; controls form an `n_u * n_v`
/// grid in row-major order (`index = j * n_u + i`).
#[derive(Debug, Clone, PartialEq)]
pub struct BSplineSurface {
    degree_u: usize,
    degree_v: usize,
    knots_u: Vec<f64>,
    knots_v: Vec<f64>,
    n_u: usize,
    n_v: usize,
    controls: Vec<Vector4<f64>>,
    u_period: Option<f64>,
    v_period: Option<f64>,
}

impl BSplineSurface {
    /// Builds a clamped surface; both directions must satisfy the curve rules.
    pub fn try_new(
        degree_u: usize,
        degree_v: usize,
        knots_u: Vec<f64>,
        knots_v: Vec<f64>,
        controls: Vec<Vector4<f64>>,
    ) -> Result<Self, GeomError> {
        let n_u = spline_axis_count(knots_u.len(), degree_u)?;
        let n_v = spline_axis_count(knots_v.len(), degree_v)?;
        let expected = n_u.checked_mul(n_v).ok_or(GeomError::CountsMismatch)?;
        if controls.len() != expected {
            return Err(GeomError::CountsMismatch);
        }
        // Reuse the curve validation per direction by splitting the grid.
        for j in 0..n_v {
            BSplineCurve::try_new(
                degree_u,
                knots_u.clone(),
                controls[j * n_u..(j + 1) * n_u].to_vec(),
            )?;
        }
        for i in 0..n_u {
            let column: Vec<Vector4<f64>> = (0..n_v).map(|j| controls[j * n_u + i]).collect();
            BSplineCurve::try_new(degree_v, knots_v.clone(), column)?;
        }
        let mut surface = Self {
            degree_u,
            degree_v,
            knots_u,
            knots_v,
            n_u,
            n_v,
            controls,
            u_period: None,
            v_period: None,
        };
        surface.detect_periods();
        Ok(surface)
    }

    /// Marks a geometrically closed direction as periodic over its domain
    /// span: the two boundary rows/columns coincide along the sample sweep
    /// (the closure test the reference NURBS kernels run on construction).
    fn detect_periods(&mut self) {
        const CLOSE_TOL: f64 = 1.0e-7;
        const SAMPLES: usize = 12;
        let ((u0, u1), (v0, v1)) = self.domain();
        let mut closed_u = true;
        let mut closed_v = true;
        for k in 0..=SAMPLES {
            let t = k as f64 / SAMPLES as f64;
            let v = v0 + (v1 - v0) * t;
            let u = u0 + (u1 - u0) * t;
            if closed_u && let (Ok(a), Ok(b)) = (self.point(u0, v), self.point(u1, v)) {
                closed_u = (a - b).norm() <= CLOSE_TOL;
            } else {
                closed_u = false;
            }
            if closed_v && let (Ok(a), Ok(b)) = (self.point(u, v0), self.point(u, v1)) {
                closed_v = (a - b).norm() <= CLOSE_TOL;
            } else {
                closed_v = false;
            }
        }
        self.u_period = closed_u.then_some(u1 - u0);
        self.v_period = closed_v.then_some(v1 - v0);
    }

    /// The domain span when the `u` boundary rows coincide, else `None`.
    pub fn u_period(&self) -> Option<f64> {
        self.u_period
    }

    /// The domain span when the `v` boundary columns coincide, else `None`.
    pub fn v_period(&self) -> Option<f64> {
        self.v_period
    }

    /// Wraps each periodic axis into the surface domain; open axes pass
    /// through unchanged (callers clamp or reject them).
    pub fn wrap_parameters(&self, u: f64, v: f64) -> (f64, f64) {
        let ((u0, u1), (v0, v1)) = self.domain();
        let wrap = |x: f64, lo: f64, hi: f64, period: Option<f64>| match period {
            Some(p) if p > 0.0 => {
                let w = lo + (x - lo).rem_euclid(p);
                if w >= hi { lo } else { w }
            }
            _ => x,
        };
        (
            wrap(u, u0, u1, self.u_period),
            wrap(v, v0, v1, self.v_period),
        )
    }

    /// Control-point grid in `(x, y, z, weight)` form (positions not
    /// pre-scaled), row-major `index = j * n_u + i`.
    pub fn controls(&self) -> &[Vector4<f64>] {
        &self.controls
    }

    /// The parameter increments that move the surface point by `tol` along
    /// each axis, from the control-net derivative bound (the reference's
    /// surface resolution): the largest derivative the net's differences
    /// allow, weights included, inverted and scaled by `tol`.
    pub fn resolution(&self, tol: f64) -> (f64, f64) {
        let rational = self.controls.iter().any(|c| (c.w - 1.0).abs() > 1.0e-12);
        let min_weight = self
            .controls
            .iter()
            .map(|c| c.w)
            .fold(f64::INFINITY, f64::min);
        let inv_span = |knots: &[f64], i: usize, degree: usize| -> f64 {
            let d = knots[i + degree] - knots[i];
            if d.abs() > 0.0 { 1.0 / d } else { 0.0 }
        };
        let weighted_diff = |a: Vector4<f64>, b: Vector4<f64>, p: Vector4<f64>| -> f64 {
            let dx = ((p.x - a.x) * a.w - (p.x - b.x) * b.w).abs();
            let dy = ((p.y - a.y) * a.w - (p.y - b.y) * b.w).abs();
            let dz = ((p.z - a.z) * a.w - (p.z - b.z) * b.w).abs();
            dx + dy + dz
        };
        let mut max_du = 0.0f64;
        for i in 1..self.n_u {
            let inv = inv_span(&self.knots_u, i, self.degree_u);
            if !rational {
                for j in 0..self.n_v {
                    let a = self.controls[j * self.n_u + i];
                    let b = self.controls[j * self.n_u + i - 1];
                    let v = (a.x - b.x).abs() + (a.y - b.y).abs() + (a.z - b.z).abs();
                    max_du = max_du.max(v * inv);
                }
            } else {
                let lo_u = i.saturating_sub(self.degree_u + 1);
                let hi_u = (i + 2 * self.degree_u + 1).min(self.n_u - 1);
                for j in 0..self.n_v {
                    let lo_v = j.saturating_sub(self.degree_v + 1);
                    let hi_v = (j + 2 * self.degree_v + 1).min(self.n_v - 1);
                    let pi = self.controls[j * self.n_u + i];
                    let pm = self.controls[j * self.n_u + i - 1];
                    for pp in lo_u..=hi_u {
                        for qq in lo_v..=hi_v {
                            let p = self.controls[qq * self.n_u + pp];
                            max_du = max_du.max(weighted_diff(pi, pm, p) * inv);
                        }
                    }
                }
            }
        }
        if rational && min_weight > 0.0 {
            max_du /= min_weight;
        }
        max_du *= self.degree_u as f64 * std::f64::consts::SQRT_2;
        let mut max_dv = 0.0f64;
        for i in 1..self.n_v {
            let inv = inv_span(&self.knots_v, i, self.degree_v);
            if !rational {
                for j in 0..self.n_u {
                    let a = self.controls[i * self.n_u + j];
                    let b = self.controls[(i - 1) * self.n_u + j];
                    let v = (a.x - b.x).abs() + (a.y - b.y).abs() + (a.z - b.z).abs();
                    max_dv = max_dv.max(v * inv);
                }
            } else {
                let lo_v = i.saturating_sub(self.degree_v + 1);
                let hi_v = (i + 2 * self.degree_v + 1).min(self.n_v - 1);
                for j in 0..self.n_u {
                    let lo_u = j.saturating_sub(self.degree_u + 1);
                    let hi_u = (j + 2 * self.degree_u + 1).min(self.n_u - 1);
                    let pi = self.controls[i * self.n_u + j];
                    let pm = self.controls[(i - 1) * self.n_u + j];
                    for pp in lo_u..=hi_u {
                        for qq in lo_v..=hi_v {
                            let p = self.controls[qq * self.n_u + pp];
                            max_dv = max_dv.max(weighted_diff(pi, pm, p) * inv);
                        }
                    }
                }
            }
        }
        if rational && min_weight > 0.0 {
            max_dv /= min_weight;
        }
        max_dv *= self.degree_v as f64 * std::f64::consts::SQRT_2;
        let u = if max_du > 0.0 { tol / max_du } else { 0.0 };
        let v = if max_dv > 0.0 { tol / max_dv } else { 0.0 };
        (u, v)
    }

    /// Degree of the polynomial pieces along U.
    pub fn degree_u(&self) -> usize {
        self.degree_u
    }

    /// Degree of the polynomial pieces along V.
    pub fn degree_v(&self) -> usize {
        self.degree_v
    }

    /// Pole count along U.
    pub fn n_u(&self) -> usize {
        self.n_u
    }

    /// Pole count along V.
    pub fn n_v(&self) -> usize {
        self.n_v
    }

    /// The full U knot vector, clamped ends included.
    pub fn knots_u(&self) -> &[f64] {
        &self.knots_u
    }

    /// The full V knot vector, clamped ends included.
    pub fn knots_v(&self) -> &[f64] {
        &self.knots_v
    }

    /// Valid `(u, v)` domain.
    pub fn domain(&self) -> ((f64, f64), (f64, f64)) {
        (
            (self.knots_u[self.degree_u], self.knots_u[self.n_u]),
            (self.knots_v[self.degree_v], self.knots_v[self.n_v]),
        )
    }

    /// Evaluates the surface point at `(u, v)` by collapsing the `u` direction
    /// first, then the `v` direction.
    pub fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, GeomError> {
        let (u, v) = self.wrap_parameters(u, v);
        let ((u0, u1), (v0, v1)) = self.domain();
        if !(u0..=u1).contains(&u) || !(v0..=v1).contains(&v) {
            return Err(GeomError::OutOfDomain);
        }
        let ku = span(&self.knots_u, self.n_u, self.degree_u, u);
        let kv = span(&self.knots_v, self.n_v, self.degree_v, v);
        let u_start = ku - self.degree_u;
        let v_start = kv - self.degree_v;
        if self.degree_u < BASIS_STACK && self.degree_v < BASIS_STACK {
            let mut basis_u = [0.0; BASIS_STACK];
            let mut basis_v = [0.0; BASIS_STACK];
            basis_funs_slice(self.degree_u, &self.knots_u, u, ku, &mut basis_u);
            basis_funs_slice(self.degree_v, &self.knots_v, v, kv, &mut basis_v);
            return Ok(self.point_from_bases(
                u_start,
                v_start,
                &basis_u[..=self.degree_u],
                &basis_v[..=self.degree_v],
            ));
        }
        let mut basis_u = Vec::new();
        let mut basis_v = Vec::new();
        basis_funs_into(self.degree_u, &self.knots_u, u, ku, &mut basis_u);
        basis_funs_into(self.degree_v, &self.knots_v, v, kv, &mut basis_v);
        Ok(self.point_from_bases(u_start, v_start, &basis_u, &basis_v))
    }

    /// The box of each patch's controls, which with positive weights holds
    /// the patch.
    pub fn patch_boxes(&self) -> Vec<(Point3<f64>, Point3<f64>)> {
        let spans = |knots: &[f64], degree: usize, count: usize| -> Vec<usize> {
            (degree..count)
                .filter(|&k| knots[k] < knots[k + 1])
                .collect()
        };
        let along_u = spans(&self.knots_u, self.degree_u, self.n_u);
        let mut boxes = Vec::new();
        for kv in spans(&self.knots_v, self.degree_v, self.n_v) {
            for &ku in &along_u {
                let mut lo = Point3::from([f64::INFINITY; 3]);
                let mut hi = Point3::from([f64::NEG_INFINITY; 3]);
                for j in kv - self.degree_v..=kv {
                    let row = j * self.n_u;
                    for c in &self.controls[row + ku - self.degree_u..=row + ku] {
                        let c = Point3::new(c[0], c[1], c[2]);
                        lo = lo.inf(&c);
                        hi = hi.sup(&c);
                    }
                }
                boxes.push((lo, hi));
            }
        }
        boxes
    }

    /// Samples `(u, v, squared distance)` to start a projection of `p` from,
    /// nearest first, on a surface of many patches; `None` where the surface
    /// has few enough for an even grid over its domain to tell them apart.
    ///
    /// Patches are searched in the order of their controls' boxes, which hold
    /// them, and no patch is left out that could hold a nearer sample than
    /// the nearest found.
    pub fn samples_near(&self, p: &Point3<f64>) -> Option<Vec<(f64, f64, f64)>> {
        const FEW: usize = 8;
        let patches = |knots: &[f64], degree: usize, count: usize| -> Vec<usize> {
            (degree..count)
                .filter(|&k| knots[k] < knots[k + 1])
                .collect()
        };
        let along_u = patches(&self.knots_u, self.degree_u, self.n_u);
        let along_v = patches(&self.knots_v, self.degree_v, self.n_v);
        if along_u.len().max(along_v.len()) <= FEW {
            return None;
        }
        let mut order = Vec::with_capacity(along_u.len() * along_v.len());
        for &kv in &along_v {
            for &ku in &along_u {
                let mut lo = [f64::INFINITY; 3];
                let mut hi = [f64::NEG_INFINITY; 3];
                for j in kv - self.degree_v..=kv {
                    let row = j * self.n_u;
                    for c in &self.controls[row + ku - self.degree_u..=row + ku] {
                        for axis in 0..3 {
                            lo[axis] = lo[axis].min(c[axis]);
                            hi[axis] = hi[axis].max(c[axis]);
                        }
                    }
                }
                let gap: f64 = (0..3)
                    .map(|a| (lo[a] - p[a]).max(p[a] - hi[a]).max(0.0).powi(2))
                    .sum();
                order.push((gap, ku, kv));
            }
        }
        order.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut nearest = f64::INFINITY;
        let mut samples = Vec::new();
        for (gap, ku, kv) in order {
            if gap > nearest {
                break;
            }
            let at = |knots: &[f64], k: usize, share: usize| {
                knots[k] + (knots[k + 1] - knots[k]) * share as f64 / 2.0
            };
            for i in 0..=2 {
                for j in 0..=2 {
                    let (u, v) = (at(&self.knots_u, ku, i), at(&self.knots_v, kv, j));
                    if let Ok(q) = self.point(u, v) {
                        let distance = (q - p).norm_squared();
                        nearest = nearest.min(distance);
                        samples.push((u, v, distance));
                    }
                }
            }
        }
        // Where the surface closes on itself, the point on its seam nearest `p`
        // is there twice: the lower parameter goes first.
        samples.sort_by(|a, b| {
            let place = a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1));
            a.2.total_cmp(&b.2).then(place)
        });
        Some(samples)
    }

    fn point_from_bases(
        &self,
        u_start: usize,
        v_start: usize,
        basis_u: &[f64],
        basis_v: &[f64],
    ) -> Point3<f64> {
        let (mut x, mut y, mut z, mut w) = (0.0, 0.0, 0.0, 0.0);
        for (ov, &bv) in basis_v.iter().enumerate() {
            let row = (v_start + ov) * self.n_u + u_start;
            for (ou, &bu) in basis_u.iter().enumerate() {
                let c = &self.controls[row + ou];
                let coeff = bu * bv;
                let hw = coeff * c.w;
                x += hw * c.x;
                y += hw * c.y;
                z += hw * c.z;
                w += hw;
            }
        }
        Point3::new(x / w, y / w, z / w)
    }

    /// Position and the two first partials in a single tensor-product pass.
    pub fn point_and_derivatives(&self, u: f64, v: f64) -> Result<PointAndPartials, GeomError> {
        let (u, v) = self.wrap_parameters(u, v);
        let ((u0, u1), (v0, v1)) = self.domain();
        if !(u0..=u1).contains(&u) || !(v0..=v1).contains(&v) {
            return Err(GeomError::OutOfDomain);
        }
        self.point_and_derivatives_extended(u, v)
    }

    /// Position and partials at an arbitrary parameter, extending the end
    /// polynomial past the clamped domain (the same natural extension the
    /// offset carriers evaluate their basis through).
    pub fn point_and_derivatives_extended(
        &self,
        u: f64,
        v: f64,
    ) -> Result<PointAndPartials, GeomError> {
        let ku = span(&self.knots_u, self.n_u, self.degree_u, u);
        let kv = span(&self.knots_v, self.n_v, self.degree_v, v);
        let u_start = ku - self.degree_u;
        let v_start = kv - self.degree_v;
        if self.degree_u < BASIS_STACK && self.degree_v < BASIS_STACK {
            let mut basis_u = [0.0; BASIS_STACK];
            let mut basis_v = [0.0; BASIS_STACK];
            let mut sub = [0.0; BASIS_STACK];
            let mut weights_u = [0.0; BASIS_STACK];
            let mut weights_v = [0.0; BASIS_STACK];
            basis_funs_slice(self.degree_u, &self.knots_u, u, ku, &mut basis_u);
            basis_funs_slice(self.degree_v, &self.knots_v, v, kv, &mut basis_v);
            if self.degree_u > 0 {
                basis_funs_slice(self.degree_u - 1, &self.knots_u, u, ku, &mut sub);
                self.derivative_weights(
                    self.degree_u,
                    &self.knots_u,
                    ku,
                    &sub[..self.degree_u],
                    &mut weights_u[..=self.degree_u],
                );
            }
            if self.degree_v > 0 {
                basis_funs_slice(self.degree_v - 1, &self.knots_v, v, kv, &mut sub);
                self.derivative_weights(
                    self.degree_v,
                    &self.knots_v,
                    kv,
                    &sub[..self.degree_v],
                    &mut weights_v[..=self.degree_v],
                );
            }
            return Ok(self.point_and_derivatives_from_bases(
                u_start,
                v_start,
                &basis_u[..=self.degree_u],
                &basis_v[..=self.degree_v],
                &weights_u[..=self.degree_u],
                &weights_v[..=self.degree_v],
            ));
        }
        let mut basis_u = Vec::new();
        let mut basis_v = Vec::new();
        basis_funs_into(self.degree_u, &self.knots_u, u, ku, &mut basis_u);
        basis_funs_into(self.degree_v, &self.knots_v, v, kv, &mut basis_v);
        let mut sub = Vec::new();
        let mut weights_u = vec![0.0; self.degree_u + 1];
        if self.degree_u > 0 {
            basis_funs_into(self.degree_u - 1, &self.knots_u, u, ku, &mut sub);
            self.derivative_weights(self.degree_u, &self.knots_u, ku, &sub, &mut weights_u);
        }
        let mut weights_v = vec![0.0; self.degree_v + 1];
        if self.degree_v > 0 {
            basis_funs_into(self.degree_v - 1, &self.knots_v, v, kv, &mut sub);
            self.derivative_weights(self.degree_v, &self.knots_v, kv, &sub, &mut weights_v);
        }
        Ok(self.point_and_derivatives_from_bases(
            u_start, v_start, &basis_u, &basis_v, &weights_u, &weights_v,
        ))
    }

    #[allow(clippy::too_many_arguments)]
    fn point_and_derivatives_from_bases(
        &self,
        u_start: usize,
        v_start: usize,
        basis_u: &[f64],
        basis_v: &[f64],
        weights_u: &[f64],
        weights_v: &[f64],
    ) -> (Point3<f64>, Vector3<f64>, Vector3<f64>) {
        let peak_u = basis_peak(basis_u);
        let peak_v = basis_peak(basis_v);
        let origin_control = &self.controls[(v_start + peak_v) * self.n_u + u_start + peak_u];
        let origin = Point3::new(origin_control.x, origin_control.y, origin_control.z);
        let (mut px, mut py, mut pz, mut pw) = (0.0, 0.0, 0.0, 0.0);
        let (mut ux, mut uy, mut uz, mut uw) = (0.0, 0.0, 0.0, 0.0);
        let (mut vx, mut vy, mut vz, mut vw) = (0.0, 0.0, 0.0, 0.0);
        for (ov, &bv) in basis_v.iter().enumerate() {
            let row = (v_start + ov) * self.n_u + u_start;
            let wv = weights_v[ov];
            for (ou, &bu) in basis_u.iter().enumerate() {
                let c = &self.controls[row + ou];
                let cx = c.w * (c.x - origin.x);
                let cy = c.w * (c.y - origin.y);
                let cz = c.w * (c.z - origin.z);
                let cw = c.w;
                let cp = bu * bv;
                px += cp * cx;
                py += cp * cy;
                pz += cp * cz;
                pw += cp * cw;
                let cu = weights_u[ou] * bv;
                ux += cu * cx;
                uy += cu * cy;
                uz += cu * cz;
                uw += cu * cw;
                let cv = bu * wv;
                vx += cv * cx;
                vy += cv * cy;
                vz += cv * cz;
                vw += cv * cw;
            }
        }
        let rx = px / pw;
        let ry = py / pw;
        let rz = pz / pw;
        let d1 = Vector3::new(
            (ux - rx * uw) / pw,
            (uy - ry * uw) / pw,
            (uz - rz * uw) / pw,
        );
        let d2 = Vector3::new(
            (vx - rx * vw) / pw,
            (vy - ry * vw) / pw,
            (vz - rz * vw) / pw,
        );
        (
            Point3::new(origin.x + rx, origin.y + ry, origin.z + rz),
            d1,
            d2,
        )
    }

    /// The two first partials `(dS/du, dS/dv)` in a single tensor-product
    /// pass; the quotient rule uses the same centered homogeneous collapse
    /// as the one-direction accessors.
    pub fn derivatives(&self, u: f64, v: f64) -> Result<(Vector3<f64>, Vector3<f64>), GeomError> {
        self.point_and_derivatives(u, v).map(|(_, du, dv)| (du, dv))
    }

    fn derivative_weights(
        &self,
        degree: usize,
        knots: &[f64],
        k: usize,
        sub: &[f64],
        weights: &mut [f64],
    ) {
        let p = degree as f64;
        for (j, weight) in weights.iter_mut().enumerate() {
            let i = k - degree + j;
            let denom_left = knots[i + degree] - knots[i];
            let term_left = if denom_left > 0.0 && j >= 1 {
                sub[j - 1] / denom_left
            } else {
                0.0
            };
            let denom_right = knots[i + degree + 1] - knots[i + 1];
            let term_right = if denom_right > 0.0 && j < degree {
                sub[j] / denom_right
            } else {
                0.0
            };
            *weight = p * (term_left - term_right);
        }
    }

    /// `dS/du` through the quotient rule on the tensor-product collapse:
    /// the rows collapse with the u-derivative basis (the A1.7 subtable —
    /// the same arm [`BSplineCurve::derivative`] runs), then the v
    /// direction collapses with plain basis values.
    pub fn u_derivative(&self, u: f64, v: f64) -> Result<Vector3<f64>, GeomError> {
        self.derivatives(u, v).map(|(du, _)| du)
    }

    /// `dS/dv` — the transpose of [`BSplineSurface::u_derivative`].
    pub fn v_derivative(&self, u: f64, v: f64) -> Result<Vector3<f64>, GeomError> {
        self.derivatives(u, v).map(|(_, dv)| dv)
    }

    /// The exact iso curve at fixed `u = u0` (the reference's u-iso):
    /// the tensor product makes `S(u0, ·)` a B-spline whose poles are the
    /// u-basis values weighting the pole columns — in homogeneous form, so
    /// rational weights ride along exactly.
    pub fn iso_curve_u(&self, u0: f64) -> Result<BSplineCurve, GeomError> {
        let (u0, _) = self.wrap_parameters(u0, 0.0);
        let (u_dom, _) = self.domain();
        if !(u_dom.0..=u_dom.1).contains(&u0) {
            return Err(GeomError::OutOfDomain);
        }
        let ku = span(&self.knots_u, self.n_u, self.degree_u, u0);
        let values = basis_funs(self.degree_u, &self.knots_u, u0, ku);
        let mut poles = Vec::with_capacity(self.n_v);
        for j in 0..self.n_v {
            let mut h = Vector4::zeros();
            for (offset, &b) in values.iter().enumerate() {
                h += b * homogeneous(&self.controls[j * self.n_u + ku - self.degree_u + offset]);
            }
            poles.push(Vector4::new(h.x / h.w, h.y / h.w, h.z / h.w, h.w));
        }
        BSplineCurve::try_new(self.degree_v, self.knots_v.clone(), poles)
    }

    /// The exact iso curve at fixed `v = v0` (the reference's v-iso).
    pub fn iso_curve_v(&self, v0: f64) -> Result<BSplineCurve, GeomError> {
        let (_, v0) = self.wrap_parameters(0.0, v0);
        let (_, v_dom) = self.domain();
        if !(v_dom.0..=v_dom.1).contains(&v0) {
            return Err(GeomError::OutOfDomain);
        }
        let kv = span(&self.knots_v, self.n_v, self.degree_v, v0);
        let values = basis_funs(self.degree_v, &self.knots_v, v0, kv);
        let mut poles = Vec::with_capacity(self.n_u);
        for i in 0..self.n_u {
            let mut h = Vector4::zeros();
            for (offset, &b) in values.iter().enumerate() {
                h += b * homogeneous(&self.controls[(kv - self.degree_v + offset) * self.n_u + i]);
            }
            poles.push(Vector4::new(h.x / h.w, h.y / h.w, h.z / h.w, h.w));
        }
        BSplineCurve::try_new(self.degree_u, self.knots_u.clone(), poles)
    }

    /// The reference's `MovePole(row, col, dp)` (1-based; row indexes U,
    /// col V — the corpus `movep` convention): displace one pole by `dp`.
    pub fn move_pole(&mut self, row: usize, col: usize, dp: Vector3<f64>) -> Result<(), GeomError> {
        if row < 1 || row > self.n_u || col < 1 || col > self.n_v {
            return Err(GeomError::OutOfDomain);
        }
        let at = (col - 1) * self.n_u + (row - 1);
        let pole = &mut self.controls[at];
        pole.x += dp.x;
        pole.y += dp.y;
        pole.z += dp.z;
        self.detect_periods();
        Ok(())
    }

    /// Degree elevation in U (the reference's surface degree increase, U
    /// arm): every v-row elevates as a curve; the rows share their knot
    /// vector, so the elevated layout stays a consistent tensor product.
    pub fn increase_degree_u(&mut self, new_degree: usize) -> Result<(), GeomError> {
        if new_degree <= self.degree_u {
            return Err(GeomError::DegreeTooSmall);
        }
        let input_knots = self.knots_u.clone();
        let mut knots = None;
        let mut elevated = Vec::with_capacity(self.controls.len());
        for j in 0..self.n_v {
            let mut line = BSplineCurve::try_new(
                self.degree_u,
                input_knots.clone(),
                self.controls[j * self.n_u..(j + 1) * self.n_u].to_vec(),
            )?;
            elevated.extend(elevate_line(&mut line, new_degree, &mut knots)?);
        }
        self.controls = elevated;
        self.degree_u = new_degree;
        self.knots_u = knots.ok_or(GeomError::CountsMismatch)?;
        self.n_u = self.knots_u.len() - new_degree - 1;
        Ok(())
    }

    /// Degree elevation in V (the [`BSplineSurface::increase_degree_u`]
    /// transpose over the pole columns).
    pub fn increase_degree_v(&mut self, new_degree: usize) -> Result<(), GeomError> {
        if new_degree <= self.degree_v {
            return Err(GeomError::DegreeTooSmall);
        }
        let input_knots = self.knots_v.clone();
        let mut knots = None;
        let mut elevated = Vec::with_capacity(self.controls.len());
        for i in 0..self.n_u {
            let column: Vec<Vector4<f64>> = (0..self.n_v)
                .map(|j| self.controls[j * self.n_u + i])
                .collect();
            let mut line = BSplineCurve::try_new(self.degree_v, input_knots.clone(), column)?;
            elevated.extend(elevate_line(&mut line, new_degree, &mut knots)?);
        }
        // The column loops produced v-major order; re-interleave to the
        // row-major grid.
        let new_n_v = elevated.len() / self.n_u;
        let mut grid = Vec::with_capacity(elevated.len());
        for j in 0..new_n_v {
            for i in 0..self.n_u {
                grid.push(elevated[i * new_n_v + j]);
            }
        }
        self.controls = grid;
        self.degree_v = new_degree;
        self.knots_v = knots.ok_or(GeomError::CountsMismatch)?;
        self.n_v = new_n_v;
        Ok(())
    }

    /// The surface under a rigid transform: control positions move, weights
    /// and knots stay, so the parameter domain is unchanged.
    pub fn transformed(&self, t: &Rigid3) -> Self {
        Self {
            degree_u: self.degree_u,
            degree_v: self.degree_v,
            knots_u: self.knots_u.clone(),
            knots_v: self.knots_v.clone(),
            n_u: self.n_u,
            n_v: self.n_v,
            controls: self
                .controls
                .iter()
                .map(|c| {
                    let p = t.apply_point(Point3::from(c.xyz()));
                    Vector4::new(p.x, p.y, p.z, c.w)
                })
                .collect(),
            u_period: self.u_period,
            v_period: self.v_period,
        }
    }
}

#[cfg(test)]
#[allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    clippy::excessive_precision
)]
mod tests {
    use super::*;

    fn controls_xyz(points: &[(f64, f64, f64)]) -> Vec<Vector4<f64>> {
        points
            .iter()
            .map(|(x, y, z)| Vector4::new(*x, *y, *z, 1.0))
            .collect()
    }

    #[test]
    fn rejects_interior_and_excess_knot_multiplicities() {
        let controls = controls_xyz(&[(0., 0., 0.), (1., 0., 0.), (2., 0., 0.), (3., 0., 0.)]);
        // Degree 1 with an interior knot repeated degree + 1 times splits the
        // curve into two disconnected pieces and is not a valid basis.
        let err =
            BSplineCurve::try_new(1, vec![0., 0., 1., 1., 2., 2.], controls.clone()).unwrap_err();
        assert_eq!(err, GeomError::InvalidKnots);

        // Endpoint multiplicity above degree + 1 is equally invalid.
        let err =
            BSplineCurve::try_new(1, vec![0., 0., 0., 1., 1.], controls[..3].to_vec()).unwrap_err();
        assert_eq!(err, GeomError::InvalidKnots);

        // Interior multiplicity equal to degree is a valid C0 knot.
        let valid = BSplineCurve::try_new(
            2,
            vec![0., 0., 0., 1., 1., 2., 2., 2.],
            controls_xyz(&[
                (0., 0., 0.),
                (1., 0., 0.),
                (2., 1., 0.),
                (3., 1., 0.),
                (4., 0., 0.),
            ]),
        )
        .unwrap();
        assert_eq!(valid.degree(), 2);

        let surface_err = BSplineSurface::try_new(
            1,
            1,
            vec![0., 0., 1., 1., 2., 2.],
            vec![0., 0., 1., 1.],
            controls_xyz(&[
                (0., 0., 0.),
                (1., 0., 0.),
                (0., 1., 0.),
                (1., 1., 0.),
                (2., 0., 0.),
                (3., 0., 0.),
                (2., 1., 0.),
                (3., 1., 0.),
            ]),
        )
        .unwrap_err();
        assert_eq!(surface_err, GeomError::InvalidKnots);
    }

    #[test]
    fn rejects_impossible_degrees_without_overflow() {
        let controls = controls_xyz(&[(0., 0., 0.), (1., 0., 0.)]);
        let err = BSplineCurve::try_new(usize::MAX, vec![0., 1.], controls.clone()).unwrap_err();
        assert_eq!(err, GeomError::CountsMismatch);
        let err =
            BSplineSurface::try_new(usize::MAX, 1, vec![0., 1.], vec![0., 0., 1., 1.], controls)
                .unwrap_err();
        assert_eq!(err, GeomError::CountsMismatch);
    }

    // ------------------------------------------------------------------
    // Knot-operation invariants (the bspl_ops math contract): geometry
    // preservation, count bookkeeping and the reference return conventions.
    // ------------------------------------------------------------------

    /// Max point deviation between two curves over a dense domain sweep
    /// (junction knots included: the carriers agree at least C0 there).
    fn sample_error(a: &BSplineCurve, b: &BSplineCurve) -> f64 {
        let (t0, t1) = a.domain();
        let mut worst = 0.0f64;
        for k in 0..=200 {
            let t = t0 + (t1 - t0) * (k as f64 / 200.0);
            let pa = a.point(t).unwrap();
            let pb = b.point(t).unwrap();
            worst = worst.max((pa - pb).norm());
        }
        worst
    }

    /// The corpus `bsplinecurve/A3` shape: degree 3, three interior knots.
    fn poly_three_segment() -> BSplineCurve {
        BSplineCurve::try_new(
            3,
            vec![0., 0., 0., 0., 1., 2., 3., 4., 4., 4., 4.],
            vec![
                Vector4::new(0., 0., 0., 1.),
                Vector4::new(1., 2., 0., 1.),
                Vector4::new(2., 2., 0., 1.),
                Vector4::new(2., 2., 0., 1.),
                Vector4::new(3., 2., 0., 1.),
                Vector4::new(4., 2., 0., 1.),
                Vector4::new(5., 4., 0., 1.),
            ],
        )
        .unwrap()
    }

    /// The corpus `bsplinecurve/A5` shape: rational, three interior knots.
    fn rational_three_segment() -> BSplineCurve {
        BSplineCurve::try_new(
            3,
            vec![0., 0., 0., 0., 1., 2., 3., 4., 4., 4., 4.],
            vec![
                Vector4::new(0., 0., 0., 0.8),
                Vector4::new(1., 0.5, 0., 0.6),
                Vector4::new(2., 1., 0., 0.5),
                Vector4::new(2., 2., 0., 1.),
                Vector4::new(3., 1.5, 0., 1.),
                Vector4::new(4., 1.5, 0., 1.),
                Vector4::new(5., 2., 0., 1.),
            ],
        )
        .unwrap()
    }

    fn cubic_bezier_weighted(w1: f64, w2: f64) -> BSplineCurve {
        BSplineCurve::try_new(
            3,
            vec![0., 0., 0., 0., 1., 1., 1., 1.],
            vec![
                Vector4::new(0., 0., 0., 1.),
                Vector4::new(1., 0., 0., w1),
                Vector4::new(1., 1., 0., w2),
                Vector4::new(0., 1., 0., 1.),
            ],
        )
        .unwrap()
    }

    #[test]
    fn insert_knot_preserves_the_geometry() {
        /// One insert sweep: a name, the carrier and the requested
        /// (knot, target multiplicity) pairs.
        type InsertCase<'a> = (&'a str, BSplineCurve, Vec<(f64, i32)>);
        let cases: Vec<InsertCase> = vec![
            (
                "poly1",
                cubic_bezier_weighted(1.0, 1.0),
                vec![(0.5, 1), (0.5, 3), (0.0, 1), (0.3, 2)],
            ),
            (
                "poly3",
                poly_three_segment(),
                vec![(0.5, 1), (1.0, 2), (1.5, 1), (2.0, 3), (3.9, 1), (0.3, 2)],
            ),
            (
                "rat1",
                cubic_bezier_weighted(0.6, 0.6),
                vec![(0.5, 2), (0.25, 1)],
            ),
            (
                "rat3",
                rational_three_segment(),
                vec![(0.5, 1), (2.0, 2), (1.5, 2), (0.3, 1)],
            ),
        ];
        for (name, base, inserts) in cases {
            for (u, m) in inserts {
                let mut c = base.clone();
                c.insert_knots_pairs(&[(u, m)]).unwrap();
                let err = sample_error(&base, &c);
                assert!(err < 1e-10, "{name} insert ({u},{m}): err {err}");
                // Count bookkeeping: n = sigma - degree - 1.
                let (_, mults) = c.knots_mults();
                let sigma: i32 = mults.iter().sum();
                assert_eq!(
                    c.controls().len(),
                    (sigma - c.degree() as i32 - 1) as usize,
                    "{name} insert ({u},{m})"
                );
            }
        }
    }

    #[test]
    fn insert_knot_target_semantics_and_window() {
        // A target multiplicity at or below the existing one is a no-op.
        let mut c = poly_three_segment();
        let before = c.clone();
        c.insert_knots_pairs(&[(2.0, 1)]).unwrap();
        assert_eq!(c.controls().len(), before.controls().len());
        assert_eq!(c.knots_mults(), before.knots_mults());
        // A knot outside the domain window is refused.
        assert!(c.insert_knots_pairs(&[(5.0, 1)]).is_err());
        assert!(c.insert_knots_pairs(&[(-1.0, 1)]).is_err());
        // Decreasing knot lists are refused.
        assert!(c.insert_knots_pairs(&[(2.5, 1), (1.5, 1)]).is_err());
        // The refusal leaves the carrier untouched.
        assert_eq!(c.controls().len(), before.controls().len());
    }

    #[test]
    fn remove_knot_round_trips_an_inserted_knot() {
        let base = poly_three_segment();
        let mut c = base.clone();
        c.insert_knots_pairs(&[(1.5, 1)]).unwrap();
        let (knots, _) = c.knots_mults();
        let at = knots.iter().position(|&k| k == 1.5).unwrap() as i32 + 1;
        assert!(
            c.remove_knot(at, 0, 1e-9),
            "a freshly inserted knot removes exactly"
        );
        let err = sample_error(&base, &c);
        assert!(err < 1e-10, "round-trip err {err}");
        assert_eq!(c.knots_mults(), base.knots_mults());
        assert_eq!(c.controls().len(), base.controls().len());
    }

    #[test]
    fn remove_knot_rejects_and_guards() {
        // Removing an original interior knot moves the curve: rejected
        // below the anti-Boor deviation (1.0 for this corner), accepted
        // above it. The accept path is anchored against the local
        // reference `remknot b 2 0 100` run (same construction): the
        // resulting poles are exactly the reference dump.
        let mut c = poly_three_segment();
        let before = c.clone();
        assert!(!c.remove_knot(2, 0, 1e-12));
        assert!(!c.remove_knot(2, 0, 0.5), "the corner deviation is 1.0");
        assert_eq!(c.controls().len(), before.controls().len());
        assert_eq!(c.knots_mults(), before.knots_mults());
        // The clamped end knots are not removable.
        assert!(!c.remove_knot(1, 0, 1.0));
        assert!(!c.remove_knot(5, 0, 1.0));
        // Accepted at a generous tolerance; the reference anchor.
        assert!(c.remove_knot(2, 0, 100.0));
        let want: Vec<Vector4<f64>> = [
            [0.0, 0.0, 0.0],
            [2.0, 4.0, 0.0],
            [1.83333333333333, 0.0, 0.0],
            [3.0, 2.0, 0.0],
            [4.0, 2.0, 0.0],
            [5.0, 4.0, 0.0],
        ]
        .iter()
        .map(|p| Vector4::new(p[0], p[1], p[2], 1.0))
        .collect();
        let got: Vec<_> = c.controls().to_vec();
        for (i, (g, w)) in got.iter().zip(want.iter()).enumerate() {
            assert!((g - w).norm() < 1e-12, "pole {i}: {g:?} vs {w:?}");
        }
        assert_eq!(c.knots_mults().0, vec![0.0, 2.0, 3.0, 4.0]);
        assert_eq!(c.knots_mults().1, vec![4, 1, 1, 4]);
    }

    #[test]
    fn increase_degree_preserves_the_geometry() {
        let cases: [(&str, BSplineCurve, usize); 4] = [
            ("poly1", cubic_bezier_weighted(1.0, 1.0), 6),
            ("poly3", poly_three_segment(), 6),
            ("rat1", cubic_bezier_weighted(0.6, 0.6), 6),
            ("rat3", rational_three_segment(), 6),
        ];
        for (name, base, target) in cases {
            let mut c = base.clone();
            c.increase_degree(target).unwrap();
            let err = sample_error(&base, &c);
            assert!(err < 1e-9, "{name} to deg {target}: err {err}");
            // Layout: ends at target+1, interior knots at target, and the
            // pole count consistent with the knot vector.
            let (_, mults) = c.knots_mults();
            assert_eq!(mults[0], (target + 1) as i32, "{name}");
            assert_eq!(*mults.last().unwrap(), (target + 1) as i32, "{name}");
            for &m in &mults[1..mults.len() - 1] {
                assert_eq!(m, target as i32, "{name}");
            }
            let sigma: i32 = mults.iter().sum();
            assert_eq!(
                c.controls().len(),
                (sigma - target as i32 - 1) as usize,
                "{name}"
            );
            assert_eq!(c.degree(), target, "{name}");
        }
        // Degree reduction and repeats are refused.
        let mut c = poly_three_segment();
        assert!(c.increase_degree(3).is_err());
        assert!(c.increase_degree(2).is_err());
    }

    #[test]
    fn move_point_hits_the_target_exactly() {
        for (name, base, u) in [
            ("poly3", poly_three_segment(), 1.7),
            ("poly1", cubic_bezier_weighted(1.0, 1.0), 0.3),
            ("rat3", rational_three_segment(), 1.7),
            ("rat1", cubic_bezier_weighted(0.6, 0.6), 0.5),
        ] {
            let mut c = base.clone();
            let before = c.point(u).unwrap();
            let displ = nalgebra::Vector3::new(0.0, 0.5, 0.0);
            let np = c.controls().len() as i32;
            let (first, last) = c.move_point(u, displ, 0, np);
            assert!(first >= 1 && last <= np, "{name}");
            let after = c.point(u).unwrap();
            let want = before + displ;
            assert!(
                (after - want).norm() < 1e-9,
                "{name}: {after:?} vs {want:?}"
            );
            // Poles outside the reported window are untouched.
            let base_controls = base.controls();
            let controls = c.controls();
            for i in 0..base_controls.len() {
                let j = i as i32 + 1;
                if j < first || j > last {
                    assert_eq!(controls[i], base_controls[i], "{name} pole {i}");
                }
            }
        }
    }

    #[test]
    fn move_point_and_tangent_hits_both_targets() {
        for (name, base, u, cond) in [
            ("poly3", poly_three_segment(), 1.7, 1),
            ("poly1", cubic_bezier_weighted(1.0, 1.0), 0.5, 0),
            ("rat3", rational_three_segment(), 1.7, 1),
            ("rat1", cubic_bezier_weighted(0.6, 0.6), 0.5, 0),
        ] {
            let mut c = base.clone();
            let p0 = c.point(u).unwrap();
            let d0 = c.derivative(u).unwrap();
            let target_point = p0 + nalgebra::Vector3::new(0.0, 0.5, 0.0);
            let target_tangent = d0 * 2.0;
            let status = c.move_point_and_tangent(
                u,
                target_point - p0,
                target_tangent - d0,
                1.0e-5,
                cond,
                cond,
            );
            assert_eq!(status, 0, "{name}");
            let p1 = c.point(u).unwrap();
            let d1 = c.derivative(u).unwrap();
            assert!((p1 - target_point).norm() < 1e-9, "{name} point {p1:?}");
            assert!((d1 - target_tangent).norm() < 1e-9, "{name} tangent {d1:?}");
        }
    }

    #[test]
    fn move_point_and_tangent_reports_the_error_statuses() {
        let mut c = poly_three_segment();
        let before = c.clone();
        // conditions = start + end + 4 > num_poles: status 2, no change.
        let status = c.move_point_and_tangent(
            1.7,
            nalgebra::Vector3::new(0.0, 0.1, 0.0),
            nalgebra::Vector3::zeros(),
            1.0e-5,
            4,
            4,
        );
        assert_eq!(status, 2);
        assert_eq!(c.controls(), before.controls());
        // u outside the movable window: status 1, no change.
        let status = c.move_point_and_tangent(
            4.5,
            nalgebra::Vector3::new(0.0, 0.1, 0.0),
            nalgebra::Vector3::zeros(),
            1.0e-5,
            1,
            1,
        );
        assert_eq!(status, 1);
        assert_eq!(c.controls(), before.controls());
    }

    #[test]
    fn second_derivative_is_exact_at_the_domain_ends() {
        // Polynomial cubic: C''(t) = 6[(1-t)(P2-2P1+P0) + t(P3-2P2+P1)].
        let c = cubic_bezier_weighted(1.0, 1.0);
        let p: Vec<_> = c.controls().iter().map(|q| q.xyz()).collect();
        for k in 0..=20 {
            let t = k as f64 / 20.0;
            let want =
                6.0 * ((1.0 - t) * (p[2] - 2.0 * p[1] + p[0]) + t * (p[3] - 2.0 * p[2] + p[1]));
            let got = c.second_derivative(t).unwrap();
            assert!((got - want).norm() < 1e-12, "t={t} {got:?} vs {want:?}");
        }
        // The rational quarter circle: the reference C'' comes from the
        // closed Bernstein form of the homogeneous numerator/denominator
        // (N = sum B_i w_i P_i, D = sum B_i w_i; C'' = (N'' - 2 C' D'
        // - C D'')/D). The u parameter is NOT the arc angle, so the naive
        // -(C - center) identity does not hold.
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let circle = BSplineCurve::try_new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![
                Vector4::new(1.0, 0.0, 0.0, 1.0),
                Vector4::new(1.0, 1.0, 0.0, w),
                Vector4::new(0.0, 1.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        let b2 = |i: usize, u: f64| -> f64 {
            match i {
                0 => (1.0 - u) * (1.0 - u),
                1 => 2.0 * u * (1.0 - u),
                _ => u * u,
            }
        };
        let db2 = |i: usize, u: f64| -> f64 {
            match i {
                0 => -2.0 * (1.0 - u),
                1 => 2.0 - 4.0 * u,
                _ => 2.0 * u,
            }
        };
        let poles: Vec<_> = circle.controls().iter().map(|c| c.xyz()).collect();
        let weights: Vec<_> = circle.controls().iter().map(|c| c.w).collect();
        for k in 0..=10 {
            let u = k as f64 / 10.0;
            let mut n = nalgebra::Vector3::zeros();
            let mut d = 0.0;
            let mut dn = nalgebra::Vector3::zeros();
            let mut dd = 0.0;
            let mut d2n = nalgebra::Vector3::zeros();
            let mut d2d = 0.0;
            for i in 0..3 {
                let bw = weights[i];
                n += b2(i, u) * bw * poles[i];
                d += b2(i, u) * bw;
                dn += db2(i, u) * bw * poles[i];
                dd += db2(i, u) * bw;
                let d2 = match i {
                    0 => 2.0,
                    1 => -4.0,
                    _ => 2.0,
                };
                d2n += d2 * bw * poles[i];
                d2d += d2 * bw;
            }
            let c = n / d;
            let c1 = (dn - c * dd) / d;
            let want = (d2n - 2.0 * c1 * dd - c * d2d) / d;
            let got = circle.second_derivative(u).unwrap();
            assert!((got - want).norm() < 1e-12, "u={u} {got:?} vs {want:?}");
        }
        // Cross-check against a centered difference of the exact first
        // derivative at interior points.
        let c3 = poly_three_segment();
        let (t0, t1) = c3.domain();
        let h = 1e-6;
        for k in 1..20 {
            let t = t0 + (t1 - t0) * (k as f64 / 20.0);
            let minus = c3.derivative(t - h).unwrap();
            let plus = c3.derivative(t + h).unwrap();
            let want = (plus - minus) / (2.0 * h);
            let got = c3.second_derivative(t).unwrap();
            assert!((got - want).norm() < 1e-5, "t={t} {got:?} vs {want:?}");
        }
    }

    #[test]
    fn linear_curve_is_a_polyline() {
        let c = BSplineCurve::try_new(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            controls_xyz(&[(0.0, 0.0, 0.0), (2.0, 0.0, 0.0)]),
        )
        .unwrap();
        assert_eq!(c.point(0.0).unwrap(), Point3::new(0.0, 0.0, 0.0));
        assert_eq!(c.point(0.5).unwrap(), Point3::new(1.0, 0.0, 0.0));
        assert_eq!(c.point(1.0).unwrap(), Point3::new(2.0, 0.0, 0.0));
        let d = c.derivative(0.5).unwrap();
        assert!(d.x > 0.0 && d.y == 0.0);
    }

    #[test]
    fn three_point_polyline_with_c0_break() {
        let c = BSplineCurve::try_new(
            1,
            vec![0.0, 0.0, 1.0, 2.0, 2.0],
            controls_xyz(&[(0.0, 0.0, 0.0), (2.0, 0.0, 0.0), (2.0, 2.0, 0.0)]),
        )
        .unwrap();
        assert_eq!(c.point(1.0).unwrap(), Point3::new(2.0, 0.0, 0.0));
        assert_eq!(c.point(2.0).unwrap(), Point3::new(2.0, 2.0, 0.0));
        assert_eq!(c.point(0.5).unwrap(), Point3::new(1.0, 0.0, 0.0));
    }

    #[test]
    fn cubic_bezier_matches_de_casteljau() {
        let c = BSplineCurve::try_new(
            3,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            controls_xyz(&[
                (0.0, 0.0, 0.0),
                (1.0, 0.0, 0.0),
                (1.0, 1.0, 0.0),
                (0.0, 1.0, 0.0),
            ]),
        )
        .unwrap();
        let p = c.point(0.5).unwrap();
        let expected = Point3::new(0.75, 0.5, 0.0);
        let distance = (p - expected).norm();
        assert!(distance < 1e-12, "{p:?}");
    }

    #[test]
    fn rational_quarter_circle() {
        // The standard quadratic rational form of the quarter unit circle:
        // controls (1,0), (1,1), (0,1) with weights 1, sqrt(2)/2, 1.
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let controls = vec![
            Vector4::new(1.0, 0.0, 0.0, 1.0),
            Vector4::new(1.0, 1.0, 0.0, w),
            Vector4::new(0.0, 1.0, 0.0, 1.0),
        ];
        let c = BSplineCurve::try_new(2, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0], controls).unwrap();
        let p = c.point(0.5).unwrap();
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let distance = (p - Point3::new(s, s, 0.0)).norm();
        assert!(distance < 1e-12, "{p:?}");
        // Tangent at t=0 runs in +y direction (times the domain scaling).
        let d = c.derivative(0.0).unwrap();
        assert!(d.x.abs() < 1e-12 && d.y > 0.0);
    }

    #[test]
    fn surface_bilinear_grid() {
        let controls = controls_xyz(&[
            (0.0, 0.0, 0.0),
            (2.0, 0.0, 0.0),
            (0.0, 2.0, 1.0),
            (2.0, 2.0, 1.0),
        ]);
        let s = BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        let p = s.point(0.5, 0.5).unwrap();
        let distance = (p - Point3::new(1.0, 1.0, 0.5)).norm();
        assert!(distance < 1e-12, "{p:?}");
    }

    /// The tensor collapse of a surface with varying weights per BOTH
    /// directions: the second direction blends already-homogeneous row
    /// entries, so a plane of varying-weight poles keeps its constant
    /// coordinate exactly (a re-lift there would square the row weights
    /// and bend the plane).
    #[test]
    fn rational_surface_keeps_the_second_direction_exact() {
        // weights[row j][column i], varying in both directions
        let weights = [[1.0, 1.0], [2.0, 3.0]];
        let mut controls = Vec::new();
        for (j, row) in weights.iter().enumerate() {
            for (i, &w) in row.iter().enumerate() {
                controls.push(Vector4::new(i as f64, j as f64, 5.0, w));
            }
        }
        let s = BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        for k in 1..10 {
            for m in 1..10 {
                let (u, v) = (k as f64 / 10.0, m as f64 / 10.0);
                let p = s.point(u, v).unwrap();
                assert!(
                    (p.z - 5.0).abs() < 1.0e-12,
                    "({u},{v}): z drifted to {}",
                    p.z
                );
                // Closed form of this very weight matrix.
                let den = (1.0 - u) * ((1.0 - v) + 2.0 * v) + u * ((1.0 - v) + 3.0 * v);
                let want_x = u * ((1.0 - v) + 3.0 * v) / den;
                let want_y = v * (2.0 * (1.0 - u) + 3.0 * u) / den;
                assert!((p.x - want_x).abs() < 1.0e-12, "({u},{v}): x {p:?}");
                assert!((p.y - want_y).abs() < 1.0e-12, "({u},{v}): y {p:?}");
            }
        }
    }

    /// The iso of a tensor-product surface is exactly the pole collapse:
    /// the u-iso at u=0.5 of the bilinear grid is the v-line through the
    /// interpolated edge midpoints.
    #[test]
    fn iso_curves_collapse_the_poles_exactly() {
        let controls = controls_xyz(&[
            (0.0, 0.0, 0.0),
            (2.0, 0.0, 0.0),
            (0.0, 2.0, 1.0),
            (2.0, 2.0, 1.0),
        ]);
        let s = BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        let u_iso = s.iso_curve_u(0.5).unwrap();
        assert_eq!(u_iso.degree(), 1);
        for k in 0..=4 {
            let v = k as f64 / 4.0;
            let got = u_iso.point(v).unwrap();
            let want = s.point(0.5, v).unwrap();
            assert!((got - want).norm() < 1e-12, "v={v}: {got:?} vs {want:?}");
        }
        let v_iso = s.iso_curve_v(0.25).unwrap();
        for k in 0..=4 {
            let u = k as f64 / 4.0;
            let got = v_iso.point(u).unwrap();
            let want = s.point(u, 0.25).unwrap();
            assert!((got - want).norm() < 1e-12, "u={u}: {got:?} vs {want:?}");
        }
    }

    /// Rational quadratic patch with weights varying in both directions:
    /// point and first derivatives against finite differences (the
    /// homogeneous row collapse must not re-lift already-homogeneous rows).
    #[test]
    fn rational_quadratic_surface_derivatives_match_finite_differences() {
        let mut controls = Vec::new();
        for j in 0..2usize {
            for i in 0..3usize {
                let w = 1.0 + 0.5 * i as f64 + 0.25 * j as f64;
                controls.push(Vector4::new(
                    i as f64,
                    j as f64,
                    (i * i + j) as f64 * 0.25,
                    w,
                ));
            }
        }
        let s = BSplineSurface::try_new(
            2,
            1,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        let h = 1e-7;
        for k in 1..9 {
            for m in 1..9 {
                let (u, v) = (k as f64 / 10.0, m as f64 / 10.0);
                let du = s.u_derivative(u, v).unwrap();
                let want_u = (s.point(u + h, v).unwrap() - s.point(u - h, v).unwrap()) / (2.0 * h);
                assert!(
                    (du - want_u).norm() < 1e-4,
                    "u={u} v={v}: {du:?} vs {want_u:?}"
                );
                let dv = s.v_derivative(u, v).unwrap();
                let want_v = (s.point(u, v + h).unwrap() - s.point(u, v - h).unwrap()) / (2.0 * h);
                assert!(
                    (dv - want_v).norm() < 1e-4,
                    "u={u} v={v}: {dv:?} vs {want_v:?}"
                );
            }
        }
        let u_iso = s.iso_curve_u(0.4).unwrap();
        for k in 0..=4 {
            let v = k as f64 / 4.0;
            assert!(
                (u_iso.point(v).unwrap() - s.point(0.4, v).unwrap()).norm() < 1e-12,
                "u-iso drifted at v={v}"
            );
        }
        let v_iso = s.iso_curve_v(0.6).unwrap();
        for k in 0..=4 {
            let u = k as f64 / 4.0;
            assert!(
                (v_iso.point(u).unwrap() - s.point(u, 0.6).unwrap()).norm() < 1e-12,
                "v-iso drifted at u={u}"
            );
        }
    }

    /// Surface derivatives against finite differences on the bulged patch
    /// the corpus iso chain builds (pole (2,2) lifted in z).
    #[test]
    fn surface_derivatives_match_finite_differences() {
        let controls = controls_xyz(&[
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
            (1.0, 1.0, 1.0),
        ]);
        let s = BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        let h = 1e-7;
        for k in 1..9 {
            let (u, v) = (k as f64 / 10.0, (10 - k) as f64 / 10.0);
            let du = s.u_derivative(u, v).unwrap();
            let plus = s.point(u + h, v).unwrap();
            let minus = s.point(u - h, v).unwrap();
            let want = (plus - minus) / (2.0 * h);
            assert!((du - want).norm() < 1e-4, "u={u} v={v}: {du:?} vs {want:?}");
            let dv = s.v_derivative(u, v).unwrap();
            let plus = s.point(u, v + h).unwrap();
            let minus = s.point(u, v - h).unwrap();
            let want = (plus - minus) / (2.0 * h);
            assert!((dv - want).norm() < 1e-4, "u={u} v={v}: {dv:?} vs {want:?}");
        }
    }

    /// Degree elevation on the corpus iso chain's patch: bilinear corners
    /// elevated to 3x3 reproduce the reference pole grid
    /// ((i-1)/3, (j-1)/3, 0) with pole (2,2) lifted by movep.
    #[test]
    fn increase_degree_and_move_pole_reproduce_the_corpus_patch() {
        let controls = controls_xyz(&[
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
            (1.0, 1.0, 0.0),
        ]);
        let mut s = BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        s.increase_degree_u(3).unwrap();
        s.increase_degree_v(3).unwrap();
        s.move_pole(2, 2, Vector3::new(0.0, 0.0, 1.0)).unwrap();
        assert_eq!((s.degree_u(), s.degree_v()), (3, 3));
        assert_eq!((s.n_u(), s.n_v()), (4, 4));
        assert_eq!(s.knots_u(), &[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]);
        for i in 1..=4usize {
            for j in 1..=4usize {
                let pole = s.controls()[(j - 1) * 4 + (i - 1)];
                let lift = if (i, j) == (2, 2) { 1.0 } else { 0.0 };
                let want = [(i as f64 - 1.0) / 3.0, (j as f64 - 1.0) / 3.0, lift];
                assert!(
                    (pole.xyz() - nalgebra::Vector3::from(want)).norm() < 1e-12,
                    "pole ({i},{j}): {pole:?} vs {want:?}"
                );
            }
        }
        // Out-of-range poles are refused.
        assert!(s.move_pole(5, 1, Vector3::zeros()).is_err());
        assert!(s.move_pole(1, 5, Vector3::zeros()).is_err());
        // Degree reduction is refused.
        let mut s2 = s.clone();
        assert!(s2.increase_degree_u(2).is_err());
    }

    #[test]
    fn rejects_bad_constructions() {
        assert_eq!(
            BSplineCurve::try_new(1, vec![0.0, 1.0], controls_xyz(&[(0.0, 0.0, 0.0)])),
            Err(GeomError::CountsMismatch)
        );
        let bad_knots = vec![1.0, 0.0, 1.0, 1.0];
        assert_eq!(
            BSplineCurve::try_new(
                1,
                bad_knots,
                controls_xyz(&[(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)])
            ),
            Err(GeomError::InvalidKnots)
        );
        let zero_weight = vec![
            Vector4::new(0.0, 0.0, 0.0, 0.0),
            Vector4::new(1.0, 0.0, 0.0, 1.0),
        ];
        assert_eq!(
            BSplineCurve::try_new(1, vec![0.0, 0.0, 1.0, 1.0], zero_weight),
            Err(GeomError::NonPositiveWeight)
        );
    }

    #[test]
    fn transform_moves_points_and_keeps_domain() {
        let t = ocad_math::Rigid3::new(
            nalgebra::Matrix3::identity(),
            nalgebra::Vector3::new(1.0, 2.0, 3.0),
        );
        let c = BSplineCurve::try_new(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            controls_xyz(&[(0.0, 0.0, 0.0), (2.0, 0.0, 0.0)]),
        )
        .unwrap();
        let moved = c.transformed(&t);
        assert_eq!(moved.domain(), c.domain());
        assert_eq!(moved.point(0.5).unwrap(), Point3::new(2.0, 2.0, 3.0));
        // Rational weights survive untouched.
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let quarter = BSplineCurve::try_new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![
                Vector4::new(1.0, 0.0, 0.0, 1.0),
                Vector4::new(1.0, 1.0, 0.0, w),
                Vector4::new(0.0, 1.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        let moved = quarter.transformed(&t);
        let p = moved.point(1.0).unwrap();
        assert!((p - Point3::new(1.0, 3.0, 3.0)).norm() < 1e-12);
    }

    #[test]
    fn surface_transform_moves_grid() {
        let t = ocad_math::Rigid3::new(
            nalgebra::Matrix3::identity(),
            nalgebra::Vector3::new(0.0, 0.0, -1.0),
        );
        let controls = controls_xyz(&[
            (0.0, 0.0, 0.0),
            (2.0, 0.0, 0.0),
            (0.0, 2.0, 1.0),
            (2.0, 2.0, 1.0),
        ]);
        let s = BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        let moved = s.transformed(&t);
        assert_eq!(moved.domain(), s.domain());
        let p = moved.point(0.25, 0.75).unwrap();
        assert!(p.z < 0.0, "{p:?}");
    }

    #[test]
    fn collapsed_pole_edge_keeps_an_exact_zero_partial_and_clean_nearby_direction() {
        // A quadratic patch whose u = 0 control column collapses to one
        // far-from-origin apex: the v partial is mathematically zero along
        // that line and grows linearly in u. Centring the derivative frame
        // keeps it exactly zero on the pole and accurate at tiny u instead
        // of letting absolute-coordinate cancellation rotate its direction.
        let apex = Point3::new(100.0, 200.0, 300.0);
        let rows = [
            [
                apex,
                Point3::new(100.5, 200.0, 300.0),
                Point3::new(101.0, 200.0, 300.0),
            ],
            [
                apex,
                Point3::new(100.5, 201.0, 298.0),
                Point3::new(100.5, 201.5, 298.0),
            ],
            [
                apex,
                Point3::new(100.0, 202.0, 296.0),
                Point3::new(100.0, 202.5, 295.0),
            ],
        ];
        let mut controls = Vec::new();
        for (j, row) in rows.iter().enumerate() {
            for (i, p) in row.iter().enumerate() {
                let w = 1.0 + 0.5 * j as f64 + 0.25 * i as f64;
                controls.push(Vector4::new(p.x, p.y, p.z, w));
            }
        }
        let s = BSplineSurface::try_new(
            2,
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        for k in 1..10 {
            let v = k as f64 / 10.0;
            assert_eq!(s.v_derivative(0.0, v).unwrap(), Vector3::zeros());
            assert!(s.u_derivative(0.0, v).unwrap().norm() > 1.0);
            let tiny = s.v_derivative(1.0e-13, v).unwrap();
            let tenth = s.v_derivative(1.0e-12, v).unwrap();
            assert!(tiny.norm() > 0.0);
            assert!(
                ((tiny * 10.0) - tenth).norm() <= 1.0e-6 * tenth.norm(),
                "near-pole partial not linear: {tiny:?} vs {tenth:?}"
            );
            assert!(
                (tiny.normalize() - tenth.normalize()).norm() < 1.0e-9,
                "near-pole direction noisy: {tiny:?} vs {tenth:?}"
            );
        }
    }

    #[test]
    fn closed_surface_reports_period_and_wraps_across_the_seam() {
        use crate::analytic::{Cylinder, Plane};
        let cylinder = Cylinder::try_new(
            Point3::origin(),
            Vector3::z(),
            Vector3::x(),
            Vector3::y(),
            2.0,
        )
        .unwrap();
        let closed = crate::convert_surface::cylinder_to_bspline(&cylinder, 0.0, 3.0).unwrap();
        let period = std::f64::consts::TAU;
        assert_eq!(closed.u_period(), Some(period));
        assert_eq!(closed.v_period(), None);
        let direct = closed.point(0.4, 1.5).unwrap();
        let wrapped = closed.point(0.4 + period, 1.5).unwrap();
        assert!(
            (direct - wrapped).norm() < 1e-12,
            "{direct:?} vs {wrapped:?}"
        );
        let d_direct = closed.u_derivative(0.4, 1.5).unwrap();
        let d_wrapped = closed.u_derivative(0.4 - period, 1.5).unwrap();
        assert!((d_direct - d_wrapped).norm() < 1e-12);

        let plane = Plane::try_new(Point3::origin(), Vector3::x(), Vector3::y()).unwrap();
        let open = crate::convert_surface::plane_to_bspline(&plane, 0.0, 1.0, 0.0, 1.0).unwrap();
        assert_eq!(open.u_period(), None);
        assert_eq!(open.v_period(), None);
    }

    #[test]
    fn line_view_matches_linear_parameterized_spline() {
        let curve = BSplineCurve::try_new(
            1,
            vec![0.0, 0.0, 2.0, 2.0],
            controls_xyz(&[(1.0, 0.0, 0.0), (3.0, 0.0, 0.0)]),
        )
        .unwrap();
        let line = curve.line_view().unwrap();
        for k in 0..=8 {
            let t = 2.0 * k as f64 / 8.0;
            assert!((line.point(t) - curve.point(t).unwrap()).norm() < 1.0e-12);
        }
        let short_domain = BSplineCurve::try_new(
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            controls_xyz(&[(0.0, 0.0, 0.0), (2.0, 0.0, 0.0)]),
        )
        .unwrap();
        assert!(short_domain.line_view().is_none());
        let differing_weights = BSplineCurve::try_new(
            1,
            vec![0.0, 0.0, 2.0, 2.0],
            vec![
                Vector4::new(0.0, 0.0, 0.0, 1.0),
                Vector4::new(2.0, 0.0, 0.0, 2.0),
            ],
        )
        .unwrap();
        assert!(differing_weights.line_view().is_none());
    }

    #[test]
    fn planar_view_matches_plane_conversion_and_rejects_non_affine() {
        let plane =
            crate::Plane::try_new(Point3::new(1.0, 2.0, 3.0), Vector3::x(), Vector3::y()).unwrap();
        let patch = crate::convert_surface::plane_to_bspline(&plane, 0.0, 2.0, 1.0, 4.0).unwrap();
        let view = patch.planar_view().unwrap();
        assert!((view.origin() - plane.origin()).norm() < 1.0e-12);
        assert!((view.u_dir() - plane.u_dir()).norm() < 1.0e-12);
        assert!((view.v_dir() - plane.v_dir()).norm() < 1.0e-12);
        for k in 0..=4 {
            let u = 2.0 * k as f64 / 4.0;
            let v = 1.0 + 3.0 * k as f64 / 4.0;
            assert!((view.point(u, v) - patch.point(u, v).unwrap()).norm() < 1.0e-12);
        }
        let scaled = BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            vec![
                Vector4::new(0.0, 0.0, 0.0, 1.0),
                Vector4::new(2.0, 0.0, 0.0, 1.0),
                Vector4::new(0.0, 3.0, 0.0, 1.0),
                Vector4::new(2.0, 3.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        let scaled_view = scaled
            .planar_view()
            .expect("orthogonal axes need not be unit");
        assert!((scaled_view.normal() - Vector3::z()).norm() < 1.0e-12);
        assert!((scaled_view.u_dir() - Vector3::x()).norm() < 1.0e-12);
        assert!((scaled_view.v_dir() - Vector3::y()).norm() < 1.0e-12);
        let shear = BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            vec![
                Vector4::new(0.0, 0.0, 0.0, 1.0),
                Vector4::new(1.0, 0.0, 0.0, 1.0),
                Vector4::new(1.0, 1.0, 0.0, 1.0),
                Vector4::new(2.0, 1.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        assert!(shear.planar_view().is_none());
        let rational = BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            vec![
                Vector4::new(0.0, 0.0, 0.0, 1.0),
                Vector4::new(1.0, 0.0, 0.0, 1.0),
                Vector4::new(0.0, 1.0, 0.0, 1.0),
                Vector4::new(1.0, 1.0, 0.0, 2.0),
            ],
        )
        .unwrap();
        assert!(rational.planar_view().is_none());
    }

    #[test]
    fn plane_carrier_accepts_a_planar_quadratic_patch() {
        // Degree two in u with a still first row; all control points lie
        // in the plane z = 5 + x / 10 + y / 20.
        let controls = vec![
            Vector4::new(0.0, 0.0, 5.0, 1.0),
            Vector4::new(0.0, 0.0, 5.0, 1.0),
            Vector4::new(10.0, 0.0, 6.0, 1.0),
            Vector4::new(20.0, 0.0, 7.0, 1.0),
            Vector4::new(0.0, 20.0, 6.0, 1.0),
            Vector4::new(0.0, 20.0, 6.0, 1.0),
            Vector4::new(10.0, 20.0, 7.0, 1.0),
            Vector4::new(20.0, 20.0, 8.0, 1.0),
        ];
        let surface = BSplineSurface::try_new(
            2,
            1,
            vec![0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        let plane = surface
            .plane_carrier()
            .expect("coplanar quadratic patch has a plane carrier");
        assert!(surface.planar_view().is_none());
        assert!((plane.normal() - Vector3::new(-0.1, -0.05, 1.0).normalize()).norm() < 1.0e-12);
        for k in 0..=4 {
            let u = k as f64 / 4.0;
            let v = k as f64 / 4.0;
            let p = surface.point(u, v).unwrap();
            let signed = (p - plane.origin()).dot(&plane.normal());
            assert!(signed.abs() < 1.0e-10, "{p:?} off plane by {signed}");
        }
    }

    #[test]
    fn segment_pieces_match_the_rational_curve_and_keep_weights() {
        let curve = rational_three_segment();
        for (a, b) in [(0.5, 3.5), (1.0, 4.0), (0.3, 1.7), (0.0, 4.0)] {
            let piece = curve.segment(a, b).unwrap();
            assert_eq!(piece.degree(), curve.degree());
            assert_eq!(piece.domain(), (a, b));
            for k in 0..=24 {
                let t = a + (b - a) * k as f64 / 24.0;
                let p = curve.point(t).unwrap();
                let q = piece.point(t).unwrap();
                assert!(
                    (p - q).norm() < 1e-12,
                    "segment ({a},{b}) at {t}: {p:?} vs {q:?}"
                );
            }
            let lo = piece.point(a).unwrap();
            let hi = piece.point(b).unwrap();
            assert!((lo - curve.point(a).unwrap()).norm() < 1e-13);
            assert!((hi - curve.point(b).unwrap()).norm() < 1e-13);
        }
        assert!(curve.segment(2.0, 2.0).is_err());
        assert!(curve.segment(3.0, 1.0).is_err());
        assert!(curve.segment(-1.0, 2.0).is_err());
    }

    #[test]
    fn surfaces_resolution_matches_the_reference_values() {
        let tol = 1.0e-7;
        let close = |actual: f64, expected: f64| {
            assert!(
                (actual - expected).abs() <= expected.abs() * 1.0e-12,
                "resolution {actual:e} != reference {expected:e}"
            );
        };
        let bilinear = BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls_xyz(&[
                (0.0, 0.0, 0.0),
                (1.0, 0.0, 0.0),
                (0.0, 1.0, 0.0),
                (1.0, 1.0, 0.0),
            ]),
        )
        .unwrap();
        let (u, v) = bilinear.resolution(tol);
        close(u, 7.071_067_811_865_474_5e-8);
        close(v, 7.071_067_811_865_474_5e-8);

        let rational = BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            vec![
                Vector4::new(0.0, 0.0, 0.0, 1.0),
                Vector4::new(1.0, 0.0, 0.0, 2.0),
                Vector4::new(0.0, 1.0, 0.0, 3.0),
                Vector4::new(1.0, 1.0, 0.0, 4.0),
            ],
        )
        .unwrap();
        let (u, v) = rational.resolution(tol);
        close(u, 1.414_213_562_373_095e-8);
        close(v, 1.178_511_301_977_579e-8);

        let mut controls = Vec::new();
        for j in 1..=7 {
            for i in 1..=7 {
                controls.push(Vector4::new(
                    (i - 1) as f64 * 2.5,
                    (j - 1) as f64 * 1.5,
                    ((i * j) % 5) as f64 * 0.75,
                    1.0,
                ));
            }
        }
        let mut knots = vec![0.0; 4];
        knots.push(0.25);
        knots.push(0.5);
        knots.push(0.75);
        knots.extend([1.0; 4]);
        let bicubic = BSplineSurface::try_new(3, 3, knots.clone(), knots, controls).unwrap();
        let (u, v) = bicubic.resolution(tol);
        close(u, 1.473_139_127_471_973_7e-9);
        close(v, 1.964_185_503_295_965_1e-9);
    }

    #[test]
    fn a_curve_runs_on_as_its_end_pieces() {
        let c = |x: f64, y: f64, z: f64, w: f64| Vector4::new(x, y, z, w);
        let controls = vec![
            c(0.0, 0.0, 0.0, 1.0),
            c(1.0, 2.0, 0.5, 0.9),
            c(3.0, 1.0, -1.0, 1.1),
            c(4.0, 3.0, 0.0, 1.0),
            c(6.0, 2.0, 1.0, 1.0),
        ];
        let knots = vec![0.0, 0.0, 0.0, 0.0, 0.4, 1.0, 1.0, 1.0, 1.0];
        let curve = BSplineCurve::try_new(3, knots, controls).unwrap();
        let longer = curve.run_on(-0.2, 1.3).unwrap();
        assert_eq!(longer.domain(), (-0.2, 1.3));
        for k in 0..=20 {
            let u = f64::from(k) / 20.0;
            let gap = (longer.point(u).unwrap() - curve.point(u).unwrap()).norm();
            assert!(gap < 1.0e-12, "{u}: {gap}");
        }
        // No break where the old ends were.
        for (end, side) in [(0.0, -1.0), (1.0, 1.0)] {
            let slope = curve.derivative(end).unwrap();
            let step = 1.0e-6 * side;
            let ran = longer.point(end + step).unwrap() - longer.point(end).unwrap();
            assert!((ran / step - slope).norm() < 1.0e-3);
        }
    }

    #[test]
    fn a_closed_spline_begins_anywhere() {
        // A periodic cubic, clamped where it was closed.
        let ring: Vec<_> = (0..7)
            .map(|k| {
                let turn = std::f64::consts::TAU * f64::from(k % 7) / 7.0;
                let (x, y) = (3.0 * turn.cos(), 2.0 * turn.sin());
                Vector4::new(x, y, 0.1 * f64::from(k), 1.0 + 0.1 * f64::from(k % 3))
            })
            .collect();
        let loose: Vec<f64> = (-3..=10).map(f64::from).collect();
        let point = |i: i32, t: f64| {
            let f = t - f64::from(i);
            let g = 1.0 - f;
            let w = [
                g * g * g / 6.0,
                (3.0 * f * f * f - 6.0 * f * f + 4.0) / 6.0,
                (3.0 * g * g * g - 6.0 * g * g + 4.0) / 6.0,
                f * f * f / 6.0,
            ];
            let mut q = Vector4::zeros();
            for (j, w) in w.into_iter().enumerate() {
                let c = ring[(i as usize + j) % 7];
                q += Vector4::new(c.x * c.w, c.y * c.w, c.z * c.w, c.w) * w;
            }
            Point3::new(q.x / q.w, q.y / q.w, q.z / q.w)
        };
        assert_eq!(loose.len(), 14);
        // Clamped by reading each piece's Bezier points off its blossom.
        let clamped = {
            let mut knots = vec![0.0; 4];
            knots.extend((1..7).map(f64::from));
            knots.extend([7.0; 4]);
            let controls = (0..10)
                .map(|i: usize| {
                    let piece = i.saturating_sub(3).min(6);
                    let mut d: Vec<Vector4<f64>> = (0..4)
                        .map(|j| {
                            let c = ring[(piece + j) % 7];
                            Vector4::new(c.x * c.w, c.y * c.w, c.z * c.w, c.w)
                        })
                        .collect();
                    for r in 1..=3 {
                        let x = knots[i + r];
                        for j in (r..=3).rev() {
                            let a = (piece + j) as f64 - 3.0;
                            let f = (x - a) / (4.0 - r as f64);
                            d[j] = d[j - 1] * (1.0 - f) + d[j] * f;
                        }
                    }
                    let q = d[3];
                    Vector4::new(q.x / q.w, q.y / q.w, q.z / q.w, q.w)
                })
                .collect();
            BSplineCurve::try_new(3, knots, controls).unwrap()
        };
        for k in 0..70 {
            let t = f64::from(k) * 0.1 + 0.03;
            assert!((clamped.point(t).unwrap() - point(t as i32, t)).norm() < 1.0e-13);
        }
        for at in [0.4, 3.0, 6.7] {
            let turned = clamped.restarted(at).unwrap();
            assert_eq!(turned.domain(), (at, at + 7.0));
            // The old ends meet as smoothly as any other knot.
            assert_eq!(turned.knots().iter().filter(|&&k| k == 7.0).count(), 1);
            for k in 0..70 {
                let t = at + 7.0 * f64::from(k) / 70.0;
                let there = point((t as i32) % 7, t.rem_euclid(7.0));
                assert!((turned.point(t).unwrap() - there).norm() < 1.0e-13);
            }
        }
        // A corner where the ends meet stays the start.
        let open = BSplineCurve::try_new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            vec![
                Vector4::new(0.0, 0.0, 0.0, 1.0),
                Vector4::new(1.0, 1.0, 0.0, 1.0),
                Vector4::new(0.0, 2.0, 0.0, 1.0),
            ],
        );
        assert!(open.unwrap().restarted(0.5).is_none());
    }
}
