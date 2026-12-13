//! The pairing scan over the split table's row bounds (tech-selection
//! §27.1 `PairScan`): the pairs whose gap-widened boxes interfere,
//! cross-operand, excluding a shape against its own sub-shapes, emitted in
//! a deterministic order.
//!
//! Divergence (recorded in §27): the reference drives the scan with a
//! bounding-volume hierarchy; the pair set is exactly "boxes interfere",
//! which this sweep-and-prune pass reproduces without a tree dependency.
//! The sweep sorts rows by their x extent and prunes with an active
//! window; the final list is sorted lexicographically, so the output is
//! independent of the pruning order.
//!
//! Kernel crate: pure computation (chapter 6, rule 4).

use crate::ledger::{RowId, RowKind, SplitTable};

/// One axis overlap test with both gaps included: the boxes (plus gaps)
/// must share the axis interval.
fn axis_overlap(a_min: f64, a_max: f64, a_gap: f64, b_min: f64, b_max: f64, b_gap: f64) -> bool {
    a_min - a_gap <= b_max + b_gap && b_min - b_gap <= a_max + a_gap
}

/// Whether two rows' boxes (gap included) interfere.
fn boxes_interfere(table: &SplitTable, a: RowId, b: RowId) -> bool {
    let (ba, bb) = (table.bounds_of(a), table.bounds_of(b));
    axis_overlap(ba.min.x, ba.max.x, ba.gap, bb.min.x, bb.max.x, bb.gap)
        && axis_overlap(ba.min.y, ba.max.y, ba.gap, bb.min.y, bb.max.y, bb.gap)
        && axis_overlap(ba.min.z, ba.max.z, ba.gap, bb.min.z, bb.max.z, bb.gap)
}

/// The box-interference test for one row pair, usable outside the source
/// sweep (the sub-iteration passes mix source faces with new rows).
pub(crate) fn interfere(table: &SplitTable, a: RowId, b: RowId) -> bool {
    boxes_interfere(table, a, b)
}

/// Whether either row is registered as a sub-shape of the other (the
/// parent/own-sub-shape filter of the reference scan).
fn is_subshape_pair(table: &SplitTable, a: RowId, b: RowId) -> bool {
    table.row(a).sub_rows.contains(&b) || table.row(b).sub_rows.contains(&a)
}

/// The scan pairs for one type combination. When `k1 == k2` both rows
/// carry that kind; otherwise the pair is one row of each kind. Cross
/// operand only (pairs inside one operand's range never interfere here,
/// mirroring the reference's per-operand range filter).
pub fn scan(table: &SplitTable, k1: RowKind, k2: RowKind) -> Vec<(RowId, RowId)> {
    let mut rows: Vec<RowId> = (0..table.nb_source())
        .map(|i| RowId(i as u32))
        .filter(|&r| {
            let kind = table.row(r).kind;
            if k1 == k2 {
                kind == k1
            } else {
                kind == k1 || kind == k2
            }
        })
        .collect();
    rows.sort_by(|&a, &b| {
        let (xa, xb) = (table.bounds_of(a).min.x, table.bounds_of(b).min.x);
        xa.partial_cmp(&xb)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.0.cmp(&b.0))
    });
    let mut pairs = Vec::new();
    for (i, &a) in rows.iter().enumerate() {
        let ba = table.bounds_of(a);
        for &b in rows[i + 1..].iter() {
            let bb = table.bounds_of(b);
            // Sorted by min x; once b starts past a's end (gaps included),
            // no later b can overlap either.
            if bb.min.x - bb.gap > ba.max.x + ba.gap {
                break;
            }
            let (ka, kb) = (table.row(a).kind, table.row(b).kind);
            let types_match = if k1 == k2 {
                ka == k1 && kb == k2
            } else {
                (ka == k1 && kb == k2) || (ka == k2 && kb == k1)
            };
            if !types_match {
                continue;
            }
            if table.row(a).operand == table.row(b).operand {
                continue;
            }
            if is_subshape_pair(table, a, b) {
                continue;
            }
            if !boxes_interfere(table, a, b) {
                continue;
            }
            pairs.push(if a.0 < b.0 { (a, b) } else { (b, a) });
        }
    }
    pairs.sort_by(|a, b| a.0.cmp(&b.0).then(a.1.cmp(&b.1)));
    pairs
}
