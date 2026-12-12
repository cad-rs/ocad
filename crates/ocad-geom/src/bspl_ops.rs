//! B-spline knot operations on compact `(knots, mults)` curves, in plain
//! Rust over homogeneous `Vector4` poles.
//!
//! The semantics follow the reference B-spline library (checked against the
//! local reference runs and scipy anchors, `temp/bspl-ref`;
//! docs/tech-selection.md holds the provenance):
//!
//! * insertion — sequential single-step Boehm refinement (NURBS Book
//!   A5.1): each step is the de Casteljau blend over the affected pole
//!   window. A request states the TARGET multiplicity at the knot (the
//!   reference's insert with `Add = false`), capped at the degree;
//! * removal — the reverted Boor scheme (the reference's anti-Boor
//!   step): two cascades through the strided pole
//!   window whose meeting-point deviations gate the acceptance;
//! * validation — the reference's insertion pre-check: the added knots
//!   must be non-decreasing and sit inside `[FirstUKnot, LastUKnot]` up to
//!   the parametric tolerance.
//!
//! The pole buffers are HOMOGENEOUS `(w*x, w*y, w*z, w)` — the space the
//! blends are exact in for rational curves; polynomial carriers carry
//! `w = 1` and are unaffected. The periodic branches of the reference's
//! algorithms are not carried (ocad carriers are clamped and non-periodic);
//! docs/tech-selection.md 11 records the restriction.

use nalgebra::Vector4;

/// A refined curve: the homogeneous poles and the compact knot vector.
pub type RefinedCurve = (Vec<Vector4<f64>>, Vec<f64>, Vec<i32>);

/// One knot-insertion request: raise the multiplicity of `knot` to
/// `target_mult` (a knot absent from the vector starts from zero).
#[derive(Debug, Clone, Copy)]
pub struct KnotInsertion {
    /// The knot to refine.
    pub knot: f64,
    /// The multiplicity the knot should end up with.
    pub target_mult: i32,
}

impl KnotInsertion {
    /// One refinement request at `knot`.
    pub fn new(knot: f64, target_mult: i32) -> Self {
        Self { knot, target_mult }
    }
}

/// The reference's precision epsilon for `the_value`: the gap to the next
/// representable value (rcad precision.rs, `std::nextafter` over the bit
/// representation).
pub fn epsilon_of(the_value: f64) -> f64 {
    if the_value == 0.0 {
        return f64::from_bits(1);
    }
    let bits = the_value.to_bits();
    let next = if the_value > 0.0 { bits + 1 } else { bits - 1 };
    f64::from_bits(next).abs() - the_value.abs()
}

/// The reference's first-knot index `(Degree, Mults)`: the 1-based compact
/// index of the domain-start knot.
pub fn first_uknot_index(degree: usize, mults: &[i32]) -> i32 {
    let mut index = 1usize;
    let mut sigma = mults[0];
    while sigma <= degree as i32 {
        index += 1;
        sigma += mults[index - 1];
    }
    index as i32
}

/// The reference's last-knot index `(Degree, Mults)`: the 1-based compact
/// index of the domain-end knot.
pub fn last_uknot_index(degree: usize, mults: &[i32]) -> i32 {
    let mut index = mults.len();
    let mut sigma = mults[index - 1];
    while sigma <= degree as i32 {
        index -= 1;
        sigma += mults[index - 1];
    }
    index as i32
}

/// The reference's insertion pre-check (non-periodic): the insertion list
/// must be non-decreasing and inside the knot window up to the tolerance.
/// Duplicate knots merge into their strongest target (the reference's
/// epsilon-accumulation). Returns the refined (pole, compact-knot) counts.
pub fn prepare_insertions(
    degree: usize,
    knots: &[f64],
    mults: &[i32],
    insertions: &[KnotInsertion],
    tolerance: f64,
) -> Option<(usize, usize)> {
    if insertions.is_empty() {
        return None;
    }
    let first_knot = knots[(first_uknot_index(degree, mults) - 1) as usize];
    let last_knot = knots[(last_uknot_index(degree, mults) - 1) as usize];
    if first_knot - insertions[0].knot > tolerance
        || insertions[insertions.len() - 1].knot - last_knot > tolerance
    {
        return None;
    }
    // Merge duplicates (the reference's epsilon-accumulation loop).
    let mut merged: Vec<KnotInsertion> = Vec::with_capacity(insertions.len());
    for ins in insertions {
        let eps = tolerance.max(epsilon_of(ins.knot));
        match merged.last_mut() {
            Some(last) if (ins.knot - last.knot).abs() <= eps => {
                last.target_mult = last.target_mult.max(ins.target_mult);
            }
            _ => merged.push(*ins),
        }
        if merged.len() >= 2
            && merged[merged.len() - 1].knot < merged[merged.len() - 2].knot - tolerance
        {
            return None;
        }
    }

    // The refined counts: walk the merged insertions against the knots.
    let mut nb_knots = 0usize;
    let mut sigma = 0i32;
    let mut k = 0usize;
    for ins in &merged {
        let eps = tolerance.max(epsilon_of(ins.knot));
        while k < knots.len() && knots[k] - ins.knot <= eps {
            nb_knots += 1;
            sigma += mults[k];
            k += 1;
        }
        let at_existing = k < knots.len() && (ins.knot - knots[k]).abs() <= eps;
        let mut added = ins.target_mult.max(0).min(degree as i32);
        if at_existing {
            added = (added - mults[k]).max(0);
            if added == 0 {
                continue;
            }
        } else {
            nb_knots += 1;
        }
        sigma += added;
    }
    while k < knots.len() {
        nb_knots += 1;
        sigma += mults[k];
        k += 1;
    }
    Some(((sigma - degree as i32 - 1).max(0) as usize, nb_knots))
}

/// Largest flat-knot index `k` with `knots[k] <= u` (the span convention of
/// [`crate::spline`]; the clamped closes close from the left).
fn flat_span(knots: &[f64], u: f64) -> usize {
    let last = knots.len() - 1;
    if u >= knots[last] {
        return last - 1;
    }
    let mut k = 0usize;
    while k + 1 < last && knots[k + 1] <= u {
        k += 1;
    }
    k
}

/// One Boehm step: insert a single copy of `u`
/// (NURBS Book A5.1, the de Casteljau blend over the affected window).
fn insert_one(degree: usize, poles: &mut Vec<Vector4<f64>>, flat: &mut Vec<f64>, u: f64) {
    let p = degree;
    let k = flat_span(flat, u);
    // Current multiplicity at `u`: its copies end at the span index.
    let s = flat[(k + 1 - p)..=k]
        .iter()
        .filter(|&&knot| knot == u)
        .count();
    if s >= p {
        return;
    }
    let mut q = Vec::with_capacity(poles.len() + 1);
    q.extend_from_slice(&poles[..=k - p]);
    for i in (k - p + 1)..=(k - s) {
        // alpha weights the pole at `i`: (u - U[i]) / (U[i+p] - U[i]).
        let alpha = (u - flat[i]) / (flat[i + p] - flat[i]);
        q.push((1.0 - alpha) * poles[i - 1] + alpha * poles[i]);
    }
    q.extend_from_slice(&poles[(k - s)..]);
    *poles = q;
    flat.insert(k + 1, u);
}

/// The compact (knots, mults) view of a flat knot vector.
fn compact_view(flat: &[f64]) -> (Vec<f64>, Vec<i32>) {
    let mut knots = Vec::new();
    let mut mults = Vec::new();
    for &k in flat {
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

/// Refine the curve to the requested target multiplicities. Returns the
/// refined homogeneous poles and compact knots.
pub fn insert_knots(
    degree: usize,
    poles: &[Vector4<f64>],
    knots: &[f64],
    mults: &[i32],
    insertions: &[KnotInsertion],
) -> RefinedCurve {
    let mut p = poles.to_vec();
    let mut flat: Vec<f64> = knots
        .iter()
        .zip(mults.iter())
        .flat_map(|(&k, &m)| std::iter::repeat_n(k, m.max(0) as usize))
        .collect();
    for ins in insertions {
        let target = ins.target_mult.max(0).min(degree as i32);
        loop {
            let current = flat.iter().filter(|&&k| k == ins.knot).count() as i32;
            if current >= target {
                break;
            }
            let before = p.len();
            insert_one(degree, &mut p, &mut flat, ins.knot);
            if p.len() == before {
                break; // already at full multiplicity
            }
        }
    }
    let (knots, mults) = compact_view(&flat);
    (p, knots, mults)
}

/// The reference's strided pole index — the strided slot of window pole
/// `i` (`depth` copies removed, `length = degree - mult`).
fn boor_index(index: i32, length: i32, depth: i32) -> usize {
    if index <= depth {
        index as usize
    } else if index <= length {
        (2 * index - depth) as usize
    } else {
        (length + index - depth) as usize
    }
}

/// The 2*degree local flat-knot window around a compact index (0-based):
/// the degree knots walking backward from `at` (inclusive) by
/// multiplicity, then the degree knots forward from `at + 1`.
fn local_knot_window(degree: usize, knots: &[f64], mults: &[i32], at: usize) -> Vec<f64> {
    let mut window = vec![0.0f64; 2 * degree];
    let mut ilow = at as i32;
    let mut mlow = 0i32;
    for i in 0..degree {
        mlow += 1;
        if mlow > mults[ilow as usize] {
            mlow = 1;
            ilow -= 1;
        }
        window[degree - 1 - i] = knots[ilow as usize];
    }
    let mut iupp = at as i32 + 1;
    let mut mupp = 0i32;
    for i in 0..degree {
        mupp += 1;
        if mupp > mults[iupp as usize] {
            mupp = 1;
            iupp += 1;
        }
        window[degree + i] = knots[iupp as usize];
    }
    window
}

/// The reference's anti-Boor scheme (non-periodic) over homogeneous poles:
/// the reverted Boor cascades whose meeting-point deviations gate the
/// removal. `poles` is the strided window (2*degree+1 slots); `knots` the
/// local 2*degree window. Returns false when any deviation exceeds the
/// tolerance.
fn anti_boor_scheme(
    u: f64,
    degree: usize,
    knots: &[f64],
    poles: &mut [Vector4<f64>],
    depth: usize,
    length: usize,
    tolerance: f64,
) -> bool {
    if length == 1 {
        // Only the central point is verified.
        let x = (knots[degree] - u) / (knots[degree] - knots[0]);
        let y = 1.0 - x;
        let z = x * poles[depth - 1] + y * poles[depth + 1];
        return (z - poles[depth]).norm() <= tolerance;
    }
    for step in (0..depth).rev() {
        // First cascade, left to right: each step recomputes the slot
        // ABOVE its pole from the pole and the slot below it.
        for i in step..length.saturating_sub(1) {
            let at = depth + 2 * (i - step);
            let x = (knots[i + degree - step] - u) / (knots[i + degree - step] - knots[i]);
            let y = 1.0 - x;
            poles[at + 1] = (poles[at] - x * poles[at - 1]) / y;
        }
        // Second cascade, right to left over half the window (the
        // reference's overflow guard), checking each meeting point.
        let half_length = (length - 1 + step) / 2;
        let mut at = depth + 2 * (length - 1 - step) + 2;
        let mut i = length - 1;
        while i > half_length {
            at -= 2;
            let x = (knots[i + degree - step] - u) / (knots[i + degree - step] - knots[i]);
            let y = 1.0 - x;
            let z = (poles[at] - y * poles[at + 1]) / x;
            if (z - poles[at - 1]).norm() > tolerance {
                return false;
            }
            poles[at - 1] = (poles[at - 1] + z) / 2.0;
            i -= 1;
        }
    }
    true
}

/// The reference's knot removal (non-periodic): reduce the multiplicity of
/// the compact knot `occt_index` (1-BASED, the corpus command's units) to
/// `mult`, rejecting when the anti-Boor deviation exceeds `tolerance`.
/// Returns the refined curve, or `None` when the removal is rejected or
/// the index is outside the interior knots.
pub fn remove_knot(
    occt_index: i32,
    mult: i32,
    degree: usize,
    poles: &[Vector4<f64>],
    knots: &[f64],
    mults: &[i32],
    tolerance: f64,
) -> Option<RefinedCurve> {
    if mult < 0 {
        return Some((poles.to_vec(), knots.to_vec(), mults.to_vec()));
    }
    let first = first_uknot_index(degree, mults);
    let last = last_uknot_index(degree, mults);
    if occt_index <= first || occt_index >= last {
        return None;
    }
    let the_index = (occt_index - 1) as usize; // 0-based compact index
    let depth = (mults[the_index] - mult).max(0) as usize;
    if depth == 0 {
        return Some((poles.to_vec(), knots.to_vec(), mults.to_vec()));
    }
    let length = degree - mult as usize;

    // The strided anti-Boor window: the `length + depth + 1` poles from
    // the reference's pole index of the slot before `the_index`, offset by
    // `mult`.
    let mut consumed = 0i32;
    for &m in &mults[..the_index] {
        consumed += m;
    }
    let start_pole = (consumed - degree as i32 - 1 + mult).max(0) as usize;
    let mut window = vec![Vector4::zeros(); 2 * degree + 1];
    for i in 0..=(length + depth) {
        window[boor_index(i as i32, length as i32, depth as i32)] = poles[start_pole + i];
    }

    // The reference builds both windows and splices: build #1 at
    // TheIndex - 1, build
    // #2 at TheIndex, then the first `mult` entries of build #1 drop and
    // build #2 splices from slot `degree - mult` on.
    let mut local = local_knot_window(degree, knots, mults, the_index - 1);
    let build2 = local_knot_window(degree, knots, mults, the_index);
    let mult_u = mult as usize;
    local.copy_within(mult_u..degree, 0);
    local[degree - mult_u..2 * degree].copy_from_slice(&build2[degree - mult_u..2 * degree]);

    let u = knots[the_index];
    if !anti_boor_scheme(u, degree, &local, &mut window, depth, length, tolerance) {
        return None;
    }

    // Reassemble: the unmodified poles through the
    // window head (index_pole + 1 of them), the re-blended middle from the
    // depth-0 slots, and the unmodified tail after the window.
    let mut out = Vec::with_capacity(poles.len() - depth);
    out.extend_from_slice(&poles[..=start_pole]);
    for i in 1..=length as i32 {
        out.push(window[boor_index(i, length as i32, 0)]);
    }
    out.extend_from_slice(&poles[start_pole + length + depth + 1..]);

    let mut new_knots = knots.to_vec();
    let mut new_mults = mults.to_vec();
    if mult > 0 {
        new_mults[the_index] = mult;
    } else {
        new_knots.remove(the_index);
        new_mults.remove(the_index);
    }
    Some((out, new_knots, new_mults))
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;

    fn unit_poles(xyz: &[(f64, f64, f64)]) -> Vec<Vector4<f64>> {
        xyz.iter()
            .map(|&(x, y, z)| Vector4::new(x, y, z, 1.0))
            .collect()
    }

    fn assert_poles(poles: &[Vector4<f64>], want: &[(f64, f64)]) {
        for (i, ((x, y), pole)) in want.iter().zip(poles.iter()).enumerate() {
            assert!(
                (pole.x - x).abs() < 1e-12 && (pole.y - y).abs() < 1e-12,
                "pole {i}: ({}, {}) vs ({x}, {y})",
                pole.x,
                pole.y
            );
        }
    }

    /// scipy anchors for the corpus A3 shape: degree 3 over
    /// knots [0x4, 1, 2, 3, 4x4] (generated once with
    /// scipy.interpolate.BSpline::insert_knot, `temp/bspl-ref`).
    #[test]
    fn insert_matches_the_scipy_anchors() {
        let knots = vec![0.0, 1.0, 2.0, 3.0, 4.0];
        let mults = vec![4, 1, 1, 1, 4];
        let poles = unit_poles(&[
            (0.0, 0.0, 0.0),
            (1.0, 2.0, 0.0),
            (2.0, 2.0, 0.0),
            (2.0, 2.0, 0.0),
            (3.0, 2.0, 0.0),
            (4.0, 2.0, 0.0),
            (5.0, 4.0, 0.0),
        ]);
        // One copy at the new knot 1.5.
        let (p, k, m) = insert_knots(3, &poles, &knots, &mults, &[KnotInsertion::new(1.5, 1)]);
        assert_eq!(k, vec![0.0, 1.0, 1.5, 2.0, 3.0, 4.0]);
        assert_eq!(m, vec![4, 1, 1, 1, 1, 4]);
        assert_poles(
            &p,
            &[
                (0.0, 0.0),
                (1.0, 2.0),
                (1.75, 2.0),
                (2.0, 2.0),
                (2.1666666666666667, 2.0),
                (3.0, 2.0),
                (4.0, 2.0),
                (5.0, 4.0),
            ],
        );
        // Two copies at the new knot 0.5.
        let (p, k, m) = insert_knots(3, &poles, &knots, &mults, &[KnotInsertion::new(0.5, 2)]);
        assert_eq!(k, vec![0.0, 0.5, 1.0, 2.0, 3.0, 4.0]);
        assert_eq!(m, vec![4, 2, 1, 1, 1, 4]);
        assert_poles(
            &p,
            &[
                (0.0, 0.0),
                (0.5, 1.0),
                (0.875, 1.5),
                (1.4375, 2.0),
                (2.0, 2.0),
                (2.0, 2.0),
                (3.0, 2.0),
                (4.0, 2.0),
                (5.0, 4.0),
            ],
        );
        // Two copies at the existing knot 2 (multiplicity 1 -> 3).
        let (p, k, m) = insert_knots(3, &poles, &knots, &mults, &[KnotInsertion::new(2.0, 3)]);
        assert_eq!(k, vec![0.0, 1.0, 2.0, 3.0, 4.0]);
        assert_eq!(m, vec![4, 1, 3, 1, 4]);
        assert_poles(
            &p,
            &[
                (0.0, 0.0),
                (1.0, 2.0),
                (2.0, 2.0),
                (2.0, 2.0),
                (2.1666666666666667, 2.0),
                (2.3333333333333335, 2.0),
                (3.0, 2.0),
                (4.0, 2.0),
                (5.0, 4.0),
            ],
        );
    }

    /// The removal of a freshly inserted knot restores the original curve;
    /// the corner-knot removal follows the local reference ground truth.
    #[test]
    fn remove_matches_drawexe_and_inverts_insert() {
        let knots = vec![0.0, 1.0, 2.0, 3.0, 4.0];
        let mults = vec![4, 1, 1, 1, 4];
        let poles = unit_poles(&[
            (0.0, 0.0, 0.0),
            (1.0, 2.0, 0.0),
            (2.0, 2.0, 0.0),
            (2.0, 2.0, 0.0),
            (3.0, 2.0, 0.0),
            (4.0, 2.0, 0.0),
            (5.0, 4.0, 0.0),
        ]);
        let (refined, rk, rm) =
            insert_knots(3, &poles, &knots, &mults, &[KnotInsertion::new(1.5, 1)]);
        let at = rk.iter().position(|&k| k == 1.5).unwrap() as i32 + 1;
        let (back, bk, bm) = remove_knot(at, 0, 3, &refined, &rk, &rm, 1e-9).unwrap();
        assert_eq!(bk, knots);
        assert_eq!(bm, mults);
        for (i, (a, b)) in poles.iter().zip(back.iter()).enumerate() {
            assert!((a - b).norm() < 1e-10, "pole {i}: {a:?} vs {b:?}");
        }
        // Guards: the clamped end knots are refused.
        assert!(remove_knot(1, 0, 3, &refined, &rk, &rm, 1e-9).is_none());
        assert!(remove_knot(6, 0, 3, &refined, &rk, &rm, 1e-9).is_none());
        // Reference ground truth: removing the corner knot (compact 2,
        // value 1) is refused at tol 0.5 (the anti-Boor deviation is 1.0)
        // and accepted at 100 with exactly the dumped poles.
        assert!(remove_knot(2, 0, 3, &poles, &knots, &mults, 0.5).is_none());
        let (out, k, m) = remove_knot(2, 0, 3, &poles, &knots, &mults, 100.0).unwrap();
        assert_eq!(k, vec![0.0, 2.0, 3.0, 4.0]);
        assert_eq!(m, vec![4, 1, 1, 4]);
        assert_poles(
            &out,
            &[
                (0.0, 0.0),
                (2.0, 4.0),
                (1.83333333333333, 0.0),
                (3.0, 2.0),
                (4.0, 2.0),
                (5.0, 4.0),
            ],
        );
    }
}
