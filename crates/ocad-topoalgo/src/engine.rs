//! The split engine: the phase sequence host of the intersection stage
//! (tech-selection §27.3).
//!
//! Slice 1 carries the skeleton: the phase order, the stop-after hook for
//! phase-boundary summaries, and the reference-schema summary emission
//! used by the alignment tooling. The phase bodies land slice by slice
//! (§27.7); each stub below names its landing slice.
//!
//! Kernel crate: pure computation (chapter 6, rule 4).

use std::collections::BTreeSet;

use nalgebra::Point3;
use ocad_brep::{Body, Pcurve};

use crate::ledger::{LedgerError, RowId, RowKind, SegmentId, SplitTable, SplitTolerance};

/// One phase of the intersection stage, in execution order. The string
/// labels are the reference stage names — the alignment contract's
/// interface literals (the comparison tooling keys on them, like the
/// corpus schema files).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    /// Table load (registration, bounds, vertex-edge map).
    Init,
    /// Pcurve pre-build on plane-based faces.
    Prepare,
    /// Vertex/vertex coincidence.
    Vv,
    /// Vertex/edge.
    Ve,
    /// Edge/edge.
    Ee,
    /// Vertex/face.
    Vf,
    /// Edge/face.
    Ef,
    /// Bounded re-run for tolerance-increased vertices (lands with the
    /// tolerance events, slice 3).
    RepeatIntersection,
    /// Forced edge/edge over common-group members (slice 3).
    ForceEe,
    /// Forced edge/face for riding segments (slice 3).
    ForceEf,
    /// Face/face (slice 3).
    Ff,
    /// Split edges from segments (slice 4).
    MakeSplitEdges,
    /// Face zones from segments and section edges (slice 4).
    MakeBlocks,
    /// Face pcurves (slice 5).
    MakePcurves,
    /// Degenerate edges (deferred; honest rejection on this subset).
    ProcessDe,
}

impl Phase {
    /// All phases in execution order.
    pub const ALL: [Phase; 15] = [
        Phase::Init,
        Phase::Prepare,
        Phase::Vv,
        Phase::Ve,
        Phase::Ee,
        Phase::Vf,
        Phase::Ef,
        Phase::RepeatIntersection,
        Phase::ForceEe,
        Phase::ForceEf,
        Phase::Ff,
        Phase::MakeSplitEdges,
        Phase::MakeBlocks,
        Phase::MakePcurves,
        Phase::ProcessDe,
    ];

    /// The reference stage label (`"after_"` prefix included), the key the
    /// alignment tooling matches against the collected reference JSON.
    pub fn stage_label(self) -> &'static str {
        match self {
            Phase::Init => "after_Init",
            Phase::Prepare => "after_Prepare",
            Phase::Vv => "after_PerformVV",
            Phase::Ve => "after_PerformVE",
            Phase::Ee => "after_PerformEE",
            Phase::Vf => "after_PerformVF",
            Phase::Ef => "after_PerformEF",
            Phase::RepeatIntersection => "after_RepeatIntersection",
            Phase::ForceEe => "after_ForceInterfEE",
            Phase::ForceEf => "after_ForceInterfEF",
            Phase::Ff => "after_PerformFF",
            Phase::MakeSplitEdges => "after_MakeSplitEdges",
            Phase::MakeBlocks => "after_MakeBlocks",
            Phase::MakePcurves => "after_MakePCurves",
            Phase::ProcessDe => "after_ProcessDE",
        }
    }

    /// The slice that lands this phase's body (§27.7).
    pub fn landing_slice(self) -> &'static str {
        match self {
            Phase::Init => "slice 1",
            Phase::Prepare | Phase::Vv | Phase::Ve | Phase::Ee => "slice 2",
            Phase::Vf
            | Phase::Ef
            | Phase::RepeatIntersection
            | Phase::ForceEe
            | Phase::ForceEf
            | Phase::Ff => "slice 3",
            Phase::MakeSplitEdges | Phase::MakeBlocks => "slice 4",
            Phase::MakePcurves => "slice 5",
            Phase::ProcessDe => "deferred",
        }
    }
}

/// The vertex record of a phase summary (position and tolerance; the
/// reference schema's vertex entry).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SummaryVertex {
    /// Position.
    pub point: Point3<f64>,
    /// Tolerance.
    pub tolerance: f64,
}

/// The per-phase DS summary, field-aligned with the collected reference
/// JSON (tech-selection §27.9): counts, vertices, contact counts and pair
/// lists, section curve count, total pooled segments, per-face sides, and
/// per-edge segment counts.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PhaseSummary {
    /// Total counts.
    pub counts: SummaryCounts,
    /// Vertex records (capped, mirroring the reference dump).
    pub vertices: Vec<SummaryVertex>,
    /// Vertex/vertex contact count.
    pub n_vv: usize,
    /// Vertex/edge contact count.
    pub n_ve: usize,
    /// Vertex/face contact count.
    pub n_vf: usize,
    /// Edge/edge contact count.
    pub n_ee: usize,
    /// Edge/face contact count.
    pub n_ef: usize,
    /// Face/face contact count.
    pub n_ff: usize,
    /// Section curve count.
    pub n_curves: usize,
    /// Total pooled segments.
    pub n_segments: usize,
    /// Per-face side counts (source face rows only).
    pub faces: Vec<SummaryFace>,
    /// Per-edge segment counts (source edge rows only).
    pub edges: Vec<SummaryEdge>,
}

/// The count block of a phase summary.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SummaryCounts {
    /// Vertex rows.
    pub n_v: usize,
    /// Edge rows.
    pub n_e: usize,
    /// Face rows.
    pub n_f: usize,
    /// Source rows.
    pub n_source: usize,
    /// New vertex rows.
    pub n_new_v: usize,
    /// New edge rows.
    pub n_new_e: usize,
}

/// The per-face block of a phase summary.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SummaryFace {
    /// The face row.
    pub face: RowId,
    /// IN segments.
    pub pb_in: usize,
    /// ON segments.
    pub pb_on: usize,
    /// SC segments.
    pub pb_sc: usize,
    /// Standalone vertices.
    pub n_alone_v: usize,
    /// IN vertices.
    pub n_v_in: usize,
    /// ON vertices.
    pub n_v_on: usize,
}

/// The per-edge block of a phase summary.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct SummaryEdge {
    /// The edge row.
    pub edge: RowId,
    /// Pooled segment count.
    pub n_segments: usize,
    /// The row's flag (degenerate marker; always negative in this slice).
    pub flag: i64,
}

/// The run report of the engine: one summary per executed phase.
#[derive(Debug, Clone, Default)]
pub struct RunReport {
    /// `(phase, summary)` pairs in execution order.
    pub summaries: Vec<(Phase, PhaseSummary)>,
}

struct DomainCacheSlot(std::cell::RefCell<crate::domain::FaceDomainCache>);

impl std::fmt::Debug for DomainCacheSlot {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("FaceDomainCache")
    }
}

impl DomainCacheSlot {
    fn new() -> Self {
        Self(std::cell::RefCell::new(
            crate::domain::FaceDomainCache::new(),
        ))
    }
}

/// The split engine.
#[derive(Debug)]
pub struct SplitEngine {
    /// The shared table.
    pub table: SplitTable,
    /// The operands (the phase bodies classify against their geometry).
    pub bodies: Vec<Body>,
    /// Phases the run stops after (diagnostic hook).
    pub stop_after: Option<Phase>,
    /// The face/pave-block pairs submitted to the edge/face phase (the
    /// reference's done fence; the forced edge/face pass skips them
    /// unless its tolerance addition makes a re-run necessary).
    pub(crate) ef_done: BTreeSet<(RowId, SegmentId)>,
    /// The per-operand face-domain tables cached across the phases (the
    /// reference's per-face 2D classifiers held by its context).
    face_domains: Vec<DomainCacheSlot>,
}

impl SplitEngine {
    /// Loads two operands into the engine's table.
    pub fn load(a: &Body, b: &Body, tolerance: SplitTolerance) -> Result<SplitEngine, LedgerError> {
        Self::load_many(&[a, b], tolerance)
    }

    /// Loads any number of operands; each is split against all the others.
    pub fn load_many(
        operands: &[&Body],
        tolerance: SplitTolerance,
    ) -> Result<SplitEngine, LedgerError> {
        Ok(SplitEngine {
            table: SplitTable::load_many(operands, tolerance)?,
            bodies: operands.iter().map(|&body| body.clone()).collect(),
            stop_after: None,
            ef_done: BTreeSet::new(),
            face_domains: operands.iter().map(|_| DomainCacheSlot::new()).collect(),
        })
    }

    /// Face-domain membership backed by the engine's per-face cache.
    pub(crate) fn point_in_domain_cached(
        &self,
        face: RowId,
        u: f64,
        v: f64,
        t: &ocad_math::Tolerances,
    ) -> Result<crate::domain::DomainSide, crate::domain::DomainError> {
        let row = self.table.row(face);
        let operand = row.operand as usize;
        let body = self
            .bodies
            .get(operand)
            .ok_or(crate::domain::DomainError::Missing)?;
        let mut cache = self
            .face_domains
            .get(operand)
            .ok_or(crate::domain::DomainError::Missing)?
            .0
            .borrow_mut();
        cache.point_in_domain(body, ocad_topo::FaceId(row.source), u, v, t)
    }

    /// The operand body a table row belongs to.
    pub(crate) fn row_body(&self, row: RowId) -> Option<&Body> {
        let r = self.table.row(row);
        self.bodies.get(r.operand as usize)
    }

    /// The face geometry a face row addresses in its operand body.
    pub(crate) fn face_geometry(&self, row: RowId) -> Option<&ocad_brep::FaceGeometry> {
        let r = self.table.row(row);
        self.bodies
            .get(r.operand as usize)?
            .face(ocad_topo::FaceId(r.source))
            .ok()
    }

    /// The carried surface of a face row.
    pub(crate) fn face_surface(&self, row: RowId) -> Option<ocad_brep::Surface> {
        self.face_geometry(row).map(|g| g.surface.clone())
    }

    /// Runs the phase sequence in order, capturing a summary after each
    /// phase. Landed phase bodies live in the phase module; later slices
    /// replace the remaining stubs (§27.7).
    pub fn run(&mut self) -> Result<RunReport, LedgerError> {
        let mut report = RunReport::default();
        for &phase in Phase::ALL.iter() {
            match phase {
                Phase::Prepare
                | Phase::Vv
                | Phase::Ve
                | Phase::Ee
                | Phase::Vf
                | Phase::Ef
                | Phase::RepeatIntersection
                | Phase::ForceEe
                | Phase::ForceEf
                | Phase::Ff
                | Phase::MakeSplitEdges
                | Phase::MakeBlocks
                | Phase::MakePcurves
                | Phase::ProcessDe => crate::phases::run_phase(self, phase),
                _ => self.phase_stub(phase)?,
            }
            report.summaries.push((phase, self.summary()));
            if self.stop_after == Some(phase) {
                break;
            }
        }
        Ok(report)
    }

    /// Phase-body stub: every phase is a no-op until its landing slice
    /// (§27.7) replaces it; the skeleton never fabricates results.
    fn phase_stub(&mut self, phase: Phase) -> Result<(), LedgerError> {
        let _ = phase;
        Ok(())
    }

    /// A copy of one operand carrying the split table's pcurves on its
    /// source faces. Only images attached to source edge rows are
    /// materialized: a table image replaces the body's existing rows for
    /// the edge-face pair; a seam image with a twin becomes two oriented
    /// rows (the FORWARD use reads the high-side branch, the REVERSED use
    /// the low-side branch); pairs without a table image keep the body's
    /// rows. Images on split and section edge rows stay in the split
    /// table, since the body has no such edges before a rebuild.
    pub fn operand_with_pcurves(&self, operand: usize) -> Option<Body> {
        let body = self.bodies.get(operand)?;
        let table = &self.table;
        let mut updates: Vec<(ocad_topo::FaceId, Vec<Pcurve>)> = Vec::new();
        for i in 0..table.nb_source() {
            let frow = RowId(i as u32);
            if table.row(frow).kind != RowKind::Face || table.row(frow).operand as usize != operand
            {
                continue;
            }
            let face_id = ocad_topo::FaceId(table.row(frow).source);
            let mut rows: Vec<Pcurve> = body.face(face_id).ok()?.pcurves.clone();
            let mut touched = false;
            for entry in table.pcurves().iter().filter(|p| p.face == frow) {
                let erow = table.row(entry.edge);
                if erow.operand as usize != operand {
                    continue;
                }
                let edge_id = ocad_topo::EdgeId(erow.source);
                rows.retain(|p| p.edge != edge_id);
                if entry.twin.is_some() {
                    let forward = table
                        .pcurve_branch(entry.edge, frow, ocad_topo::Sense::Forward)
                        .unwrap_or(&entry.curve)
                        .clone();
                    let reversed = table
                        .pcurve_branch(entry.edge, frow, ocad_topo::Sense::Reversed)
                        .unwrap_or(&entry.curve)
                        .clone();
                    rows.push(Pcurve {
                        edge: edge_id,
                        curve: forward,
                        range: entry.range,
                        sense: Some(ocad_topo::Sense::Forward),
                    });
                    rows.push(Pcurve {
                        edge: edge_id,
                        curve: reversed,
                        range: entry.range,
                        sense: Some(ocad_topo::Sense::Reversed),
                    });
                } else {
                    rows.push(Pcurve {
                        edge: edge_id,
                        curve: entry.curve.clone(),
                        range: entry.range,
                        sense: None,
                    });
                }
                touched = true;
            }
            if touched {
                updates.push((face_id, rows));
            }
        }
        let mut out = body.clone();
        for (face, rows) in updates {
            out.set_face_pcurves(face, rows).ok()?;
        }
        Some(out)
    }

    /// The current table summary.
    pub fn summary(&self) -> PhaseSummary {
        let t = &self.table;
        let mut counts = SummaryCounts {
            n_source: t.nb_source(),
            ..SummaryCounts::default()
        };
        let mut vertices = Vec::new();
        for i in 0..t.nb_rows() {
            let row = t.row(RowId(i as u32));
            match row.kind {
                RowKind::Vertex => {
                    counts.n_v += 1;
                    if t.is_new_row(RowId(i as u32)) {
                        counts.n_new_v += 1;
                    }
                    if vertices.len() < 20 {
                        vertices.push(SummaryVertex {
                            point: row.bounds.min,
                            tolerance: row.tolerance,
                        });
                    }
                }
                RowKind::Edge => {
                    counts.n_e += 1;
                    if t.is_new_row(RowId(i as u32)) {
                        counts.n_new_e += 1;
                    }
                }
                RowKind::Face => counts.n_f += 1,
                _ => {}
            }
        }
        // New edge rows carry a pool slot only once the split-edge phase
        // attaches them; the count walks the pools.
        let mut n_segments = 0;
        let mut edges = Vec::new();
        for i in 0..t.nb_source() {
            let row = t.row(RowId(i as u32));
            if row.kind != RowKind::Edge {
                continue;
            }
            let rid = RowId(i as u32);
            let n = t.segments_of(rid).len();
            n_segments += n;
            edges.push(SummaryEdge {
                edge: rid,
                n_segments: n,
                flag: t.row(rid).flag.map(|f| f.0 as i64).unwrap_or(-1),
            });
        }
        let mut faces = Vec::new();
        for i in 0..t.nb_source() {
            let row = t.row(RowId(i as u32));
            if row.kind != RowKind::Face {
                continue;
            }
            let rid = RowId(i as u32);
            let (pb_in, pb_on, pb_sc, n_alone_v, n_v_in, n_v_on) = match t.sides_of(rid) {
                Some(s) => {
                    // The reference's AloneVertices: IN/SC vertices that
                    // are not endpoints of any IN/SC pave block.
                    let mut block_verts: BTreeSet<RowId> = BTreeSet::new();
                    for &sid in s.blocks_in.iter().chain(s.blocks_sc.iter()) {
                        let seg = t.segment(sid);
                        let (v1, v2) = seg.indices();
                        block_verts.insert(t.resolve_same_surface(v1));
                        block_verts.insert(t.resolve_same_surface(v2));
                    }
                    let mut alone: BTreeSet<RowId> = BTreeSet::new();
                    for &v in s.vertices_in.iter().chain(s.vertices_sc.iter()) {
                        let v = t.resolve_same_surface(v);
                        if !block_verts.contains(&v) {
                            alone.insert(v);
                        }
                    }
                    (
                        s.blocks_in.len(),
                        s.blocks_on.len(),
                        s.blocks_sc.len(),
                        alone.len(),
                        s.vertices_in.len(),
                        s.vertices_on.len(),
                    )
                }
                None => (0, 0, 0, 0, 0, 0),
            };
            faces.push(SummaryFace {
                face: rid,
                pb_in,
                pb_on,
                pb_sc,
                n_alone_v,
                n_v_in,
                n_v_on,
            });
        }
        PhaseSummary {
            counts,
            vertices,
            n_vv: t.contacts_vv().len(),
            n_ve: t.contacts_ve().len(),
            n_vf: t.contacts_vf().len(),
            n_ee: t.contacts_ee().len(),
            n_ef: t.contacts_ef().len(),
            n_ff: t.contacts_ff().len(),
            n_curves: t.section_curves().len(),
            n_segments,
            faces,
            edges,
        }
    }

    /// Emits a phase summary as JSON, field-aligned with the collected
    /// reference schema (`stage`/`ds.counts`/`ds.vertices`/`ds.interf`/
    /// `ds.curves`/`ds.split`/`ds.face_info`/`ds.edge_pb`) so the
    /// alignment tooling can diff the two directly. Hand-rolled emitter:
    /// the kernel crates stay dependency-free (JSON tooling lives in
    /// xtask per repo convention).
    pub fn summary_json(&self, phase: Phase, pattern: &str, seq: usize) -> String {
        let s = self.summary();
        let mut out = String::with_capacity(4096);
        out.push_str("{\n");
        out.push_str(&format!("  \"stage\": \"{}\",\n", phase.stage_label()));
        out.push_str(&format!("  \"seq\": {seq},\n"));
        out.push_str(&format!("  \"pattern\": \"{pattern}\",\n"));
        out.push_str("  \"ds\": {\n");
        let c = &s.counts;
        out.push_str(&format!(
            "    \"counts\": {{\n      \"nV\": {},\n      \"nE\": {},\n      \"nF\": {},\n      \"nSource\": {},\n      \"nNewV\": {},\n      \"nNewE\": {}\n    }},\n",
            c.n_v, c.n_e, c.n_f, c.n_source, c.n_new_v, c.n_new_e
        ));
        out.push_str("    \"vertices\": [\n");
        for (i, v) in s.vertices.iter().enumerate() {
            out.push_str(&format!(
                "      {{ \"x\": {}, \"y\": {}, \"z\": {}, \"tol\": {} }}{}\n",
                v.point.x,
                v.point.y,
                v.point.z,
                v.tolerance,
                if i + 1 < s.vertices.len() { "," } else { "" }
            ));
        }
        out.push_str("    ],\n");
        out.push_str(&format!(
            "    \"interf\": {{\n      \"VV\": {},\n      \"VE\": {},\n      \"VF\": {},\n      \"EE\": {},\n      \"EF\": {},\n      \"FF\": {}\n    }},\n",
            s.n_vv, s.n_ve, s.n_vf, s.n_ee, s.n_ef, s.n_ff
        ));
        out.push_str(&format!(
            "    \"curves\": {{\n      \"nIC\": {}\n    }},\n",
            s.n_curves
        ));
        out.push_str(&format!(
            "    \"split\": {{\n      \"nPB\": {}\n    }},\n",
            s.n_segments
        ));
        out.push_str("    \"face_info\": [\n");
        for (i, f) in s.faces.iter().enumerate() {
            out.push_str(&format!(
                "      {{ \"f\": {}, \"pbIn\": {}, \"pbOn\": {}, \"pbSc\": {}, \"nAV\": {}, \"nVIn\": {}, \"nVOn\": {} }}{}\n",
                f.face.0,
                f.pb_in,
                f.pb_on,
                f.pb_sc,
                f.n_alone_v,
                f.n_v_in,
                f.n_v_on,
                if i + 1 < s.faces.len() { "," } else { "" }
            ));
        }
        out.push_str("    ],\n");
        out.push_str("    \"edge_pb\": [\n");
        for (i, e) in s.edges.iter().enumerate() {
            out.push_str(&format!(
                "      {{ \"e\": {}, \"nPB\": {}, \"flag\": {} }}{}\n",
                e.edge.0,
                e.n_segments,
                e.flag,
                if i + 1 < s.edges.len() { "," } else { "" }
            ));
        }
        out.push_str("    ]\n");
        out.push_str("  }\n}\n");
        out
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use ocad_build::BodyBuilder;
    use ocad_geom::{Line3, Plane};
    use ocad_math::Tolerances;
    use ocad_topo::{EdgeUse, FaceUse, Loop, Sense};

    const TOL: Tolerances = Tolerances::spike();

    /// One quad face between four vertices, as a one-face body: enough for
    /// the skeleton tests (registration + run + dump). 4V+4E+1F+1Sh+1So =
    /// 11 rows per operand.
    fn quad_body() -> Body {
        let mut b = BodyBuilder::new();
        let corners = [
            [0.0f64, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ];
        let v: Vec<_> = corners
            .map(|p| b.add_vertex(nalgebra::Point3::from(p)))
            .to_vec();
        let e: Vec<_> = [(0usize, 1usize), (1, 2), (2, 3), (3, 0)]
            .into_iter()
            .map(|(a, c)| {
                let pa = nalgebra::Point3::from(corners[a]);
                let pc = nalgebra::Point3::from(corners[c]);
                let line = Line3::try_new(pa, pc - pa).unwrap();
                b.add_edge(ocad_brep::Curve3::Line(line), (0.0, 1.0), v[a], v[c], &TOL)
                    .unwrap()
            })
            .collect();
        let f = b
            .add_face(
                ocad_brep::Surface::Plane(
                    Plane::try_new(
                        nalgebra::Point3::origin(),
                        nalgebra::Vector3::new(1.0, 0.0, 0.0),
                        nalgebra::Vector3::new(0.0, 1.0, 0.0),
                    )
                    .unwrap(),
                ),
                true,
                vec![Loop {
                    uses: e
                        .iter()
                        .map(|edge| EdgeUse {
                            edge: *edge,
                            sense: Sense::Forward,
                        })
                        .collect(),
                }],
                &TOL,
            )
            .unwrap();
        let shell = b
            .add_shell(
                vec![FaceUse {
                    face: f,
                    sense: Sense::Forward,
                }],
                &TOL,
            )
            .unwrap();
        b.add_solid(shell).unwrap();
        b.build()
    }

    #[test]
    fn run_records_summaries_for_every_phase_in_order() {
        let a = quad_body();
        let b = quad_body();
        let mut engine = SplitEngine::load(
            &a,
            &b,
            SplitTolerance {
                vertex: 1.0e-9,
                fuzzy: 0.0,
            },
        )
        .unwrap();
        let report = engine.run().unwrap();
        let names: Vec<_> = report
            .summaries
            .iter()
            .map(|(p, _)| p.stage_label())
            .collect();
        let expected: Vec<_> = Phase::ALL.iter().map(|p| p.stage_label()).collect();
        assert_eq!(names, expected);
        let init = &report.summaries[0].1;
        assert_eq!(init.counts.n_source, 22, "4V+4E+1F+1Sh+1So per operand");
    }

    #[test]
    fn stop_after_halts_the_sequence() {
        let a = quad_body();
        let b = quad_body();
        let mut engine = SplitEngine::load(
            &a,
            &b,
            SplitTolerance {
                vertex: 1.0e-9,
                fuzzy: 0.0,
            },
        )
        .unwrap();
        engine.stop_after = Some(Phase::Ve);
        let report = engine.run().unwrap();
        assert_eq!(report.summaries.len(), 4, "Init, Prepare, Vv, Ve");
        assert_eq!(report.summaries.last().map(|(p, _)| *p), Some(Phase::Ve));
    }

    #[test]
    fn summary_json_matches_the_reference_schema_keys() {
        let a = quad_body();
        let b = quad_body();
        let engine = SplitEngine::load(
            &a,
            &b,
            SplitTolerance {
                vertex: 1.0e-9,
                fuzzy: 0.0,
            },
        )
        .unwrap();
        let json = engine.summary_json(Phase::Init, "unit_quad", 1);
        let v: serde_json::Value = serde_json::from_str(&json).unwrap();
        let ds = &v["ds"];
        for key in [
            "counts",
            "vertices",
            "interf",
            "curves",
            "split",
            "face_info",
            "edge_pb",
        ] {
            assert!(ds.get(key).is_some(), "ds.{key} present");
        }
        assert_eq!(v["stage"], "after_Init");
        for key in ["nV", "nE", "nF", "nSource", "nNewV", "nNewE"] {
            assert!(ds["counts"].get(key).is_some(), "counts.{key} present");
        }
        for key in ["VV", "VE", "VF", "EE", "EF", "FF"] {
            assert!(ds["interf"].get(key).is_some(), "interf.{key} present");
        }
    }
}
