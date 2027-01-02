// SPDX-License-Identifier: MIT
//
// Copyright (c) 2026 Springcraft, Inc.
//
// Adapted from springrep (https://github.com/springcraft-ai/springrep), commit
// 701a81715b666a9ba2c40cef1ce7b8176f749517, the boundary's insertion order in
// src/mesh/face.rs. Changed to order bare places of the plane.

//! An order to put many points into a triangulation in.

use crate::predicates::Vec2;

/// The places in rounds of doubling size, each a fixed pick from all of them and
/// in an order that stays near within a round: put into a triangulation so,
/// each is found and fitted in a few steps.
pub(crate) fn scattered(places: Vec<Vec2>, lo: Vec2, hi: Vec2) -> Vec<Vec2> {
    const CELLS: f64 = 65535.0;
    let span = hi - lo;
    let spread = |x: f64| {
        let mut x = (x.clamp(0.0, 1.0) * CELLS) as u64;
        x = (x | (x << 8)) & 0x00ff_00ff;
        x = (x | (x << 4)) & 0x0f0f_0f0f;
        x = (x | (x << 2)) & 0x3333_3333;
        (x | (x << 1)) & 0x5555_5555
    };
    let mut keyed: Vec<((u32, u64, usize), Vec2)> = places
        .into_iter()
        .enumerate()
        .map(|(k, q)| {
            let pick = (k as u64 + 1).wrapping_mul(0x9e37_79b9_7f4a_7c15);
            let round = u32::MAX - pick.leading_zeros();
            let at = (q - lo).component_div(&span);
            ((round, spread(at.x) | (spread(at.y) << 1), k), q)
        })
        .collect();
    keyed.sort_unstable_by_key(|(key, _)| *key);
    keyed.into_iter().map(|(_, q)| q).collect()
}
