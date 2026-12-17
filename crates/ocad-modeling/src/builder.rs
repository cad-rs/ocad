//! Boolean builder stage snapshots (the second stage of the boolean
//! pipeline).
//!
//! The intersection stage (`ocad_topoalgo::SplitEngine`) freezes the split
//! table; the builder turns that table into the result body through the
//! reference stage sequence. This module owns the staged contract: one
//! [`StageSnapshot`] per reference stage carries the frozen DS counts and
//! the result topology counts accumulated at that boundary. The stage
//! bodies that construct the result images and final body land slice by
//! slice; until a stage body lands its result counts stay at the empty
//! result.

use ocad_brep::Body;
use ocad_math::Tolerances;
use ocad_topoalgo::SplitEngine;

use crate::boolean::{BoolError, BoolOp};

/// The builder stages in execution order. The labels are the reference
/// stage names — the alignment contract's interface literals.
pub const STAGE_ORDER: [&str; 10] = [
    "after_FillImagesVertices",
    "after_FillImagesEdges",
    "after_BuildResultWire",
    "after_FillImagesFaces",
    "after_BuildResultShell",
    "after_FillImagesSolids",
    "after_BuildResultCompSolid",
    "after_FillImagesCompounds",
    "after_PrepareHistory",
    "after_PostTreat",
];

/// One builder stage snapshot: the frozen DS counts plus the result
/// topology counts at the stage boundary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StageSnapshot {
    /// One-based stage index (`1..=10`).
    pub stage: u8,
    /// Reference stage label.
    pub stage_name: &'static str,
    /// DS vertex count.
    pub n_ds_vertices: usize,
    /// DS edge count.
    pub n_ds_edges: usize,
    /// DS face count.
    pub n_ds_faces: usize,
    /// Pooled pave-block (segment) total.
    pub n_ds_pave_blocks: usize,
    /// Section curve count.
    pub n_ds_intersection_curves: usize,
    /// Face/face contact count.
    pub n_ds_interf_ff: usize,
    /// Result vertex count.
    pub n_brep_vertices: usize,
    /// Result edge count.
    pub n_brep_edges: usize,
    /// Result face count.
    pub n_brep_faces: usize,
    /// Result shell count.
    pub n_brep_shells: usize,
    /// Result solid count.
    pub n_brep_solids: usize,
}

/// Stage-by-stage builder over a finished split engine.
#[derive(Debug, Clone, Copy)]
pub struct Builder<'a> {
    engine: &'a SplitEngine,
    /// Boolean operation being built.
    pub operation: BoolOp,
    /// Tolerances the build runs under.
    pub tolerance: Tolerances,
}

impl<'a> Builder<'a> {
    /// Creates a builder over the intersection stage's split table.
    pub fn new(engine: &'a SplitEngine, operation: BoolOp, tolerance: Tolerances) -> Self {
        Self {
            engine,
            operation,
            tolerance,
        }
    }

    /// Runs the builder pipeline stage by stage and returns the result
    /// body with one snapshot per stage.
    ///
    /// The result-construction stage bodies are not wired yet: every stage
    /// reports the empty result, which matches the reference through
    /// `after_BuildResultShell` and leaves the solid-image and final-body
    /// stages as the recorded pending gap.
    pub fn build_with_history_stage_by_stage(
        &self,
    ) -> Result<(Body, Vec<StageSnapshot>), BoolError> {
        let summary = self.engine.summary();
        let result = Body::default();
        let counts = topology_counts(&result);
        let stages = STAGE_ORDER
            .iter()
            .enumerate()
            .map(|(index, stage_name)| StageSnapshot {
                stage: index as u8 + 1,
                stage_name,
                n_ds_vertices: summary.counts.n_v,
                n_ds_edges: summary.counts.n_e,
                n_ds_faces: summary.counts.n_f,
                n_ds_pave_blocks: summary.n_segments,
                n_ds_intersection_curves: summary.n_curves,
                n_ds_interf_ff: summary.n_ff,
                n_brep_vertices: counts.0,
                n_brep_edges: counts.1,
                n_brep_faces: counts.2,
                n_brep_shells: counts.3,
                n_brep_solids: counts.4,
            })
            .collect();
        Ok((result, stages))
    }
}

/// The result's topology counts `(vertices, edges, faces, shells, solids)`.
fn topology_counts(body: &Body) -> (usize, usize, usize, usize, usize) {
    let topo = body.topo();
    (
        topo.len_vertices(),
        topo.len_edges(),
        topo.len_faces(),
        topo.len_shells(),
        topo.len_solids(),
    )
}
