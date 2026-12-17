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

use std::collections::BTreeSet;

use crate::ledger::{Bounds, RowId, RowKind, SplitTable};

/// One axis overlap test with both gaps included: the boxes (plus gaps)
/// must share the axis interval.
fn axis_overlap(a_min: f64, a_max: f64, a_gap: f64, b_min: f64, b_max: f64, b_gap: f64) -> bool {
    a_min - a_gap <= b_max + b_gap && b_min - b_gap <= a_max + a_gap
}

/// Whether two boxes (gap included) interfere.
fn bounds_interfere(ba: &Bounds, bb: &Bounds) -> bool {
    axis_overlap(ba.min.x, ba.max.x, ba.gap, bb.min.x, bb.max.x, bb.gap)
        && axis_overlap(ba.min.y, ba.max.y, ba.gap, bb.min.y, bb.max.y, bb.gap)
        && axis_overlap(ba.min.z, ba.max.z, ba.gap, bb.min.z, bb.max.z, bb.gap)
}

/// Whether two rows' boxes (gap included) interfere.
fn boxes_interfere(table: &SplitTable, a: RowId, b: RowId) -> bool {
    bounds_interfere(&table.bounds_of(a), &table.bounds_of(b))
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

/// The extra interfering pairs of the repeat-intersection pass: the
/// tolerance-increased source vertices, boxed through their same-surface
/// targets, re-scanned against every source vertex, edge, and face of the
/// other operand. The type-specific pair lists are sorted by row id.
pub(crate) struct ExtraPairs {
    /// Vertex/vertex pairs.
    pub vv: Vec<(RowId, RowId)>,
    /// Vertex/edge pairs.
    pub ve: Vec<(RowId, RowId)>,
    /// Vertex/face pairs.
    pub vf: Vec<(RowId, RowId)>,
}

pub(crate) fn extra_pairs(table: &SplitTable, increased: &BTreeSet<RowId>) -> ExtraPairs {
    let rows: Vec<RowId> = (0..table.nb_source())
        .map(|i| RowId(i as u32))
        .filter(|&r| {
            matches!(
                table.row(r).kind,
                RowKind::Vertex | RowKind::Edge | RowKind::Face
            )
        })
        .collect();
    let box_of = |r: RowId| -> Bounds {
        if table.row(r).kind == RowKind::Vertex && increased.contains(&r) {
            let sd = table.resolve_same_surface(r);
            table.bounds_of(sd)
        } else {
            table.bounds_of(r)
        }
    };
    let mut seen: BTreeSet<(u32, u32)> = BTreeSet::new();
    let mut out = ExtraPairs {
        vv: Vec::new(),
        ve: Vec::new(),
        vf: Vec::new(),
    };
    for &i in increased {
        let bi = box_of(i);
        let operand = table.row(i).operand;
        for &j in &rows {
            if table.row(j).operand == operand {
                continue;
            }
            if is_subshape_pair(table, i, j) {
                continue;
            }
            if !bounds_interfere(&bi, &box_of(j)) {
                continue;
            }
            let key = if i.0 < j.0 { (i.0, j.0) } else { (j.0, i.0) };
            if !seen.insert(key) {
                continue;
            }
            let pair = (RowId(key.0), RowId(key.1));
            match table.row(j).kind {
                RowKind::Vertex => out.vv.push(pair),
                RowKind::Edge => out.ve.push(pair),
                RowKind::Face => out.vf.push(pair),
                _ => {}
            }
        }
    }
    out.vv.sort();
    out.ve.sort();
    out.vf.sort();
    out
}
