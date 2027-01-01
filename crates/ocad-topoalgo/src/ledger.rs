//! The split table: the shared record of the intersection stage
//! (tech-selection §27.2).
//!
//! One dense row arena registers every entity of both operands; edge
//! segments, common groups, face sides, typed contact records, and the
//! same-surface chain hang off it. The shape follows the reference split
//! table's data model (tech-selection §27, provenance recorded there);
//! the Rust form diverges deliberately where ocad's model differs:
//! - operands are independent [`Body`]s, so rows are namespaced per
//!   operand instead of deduplicated by shared instance identity;
//! - segment identity is a stable arena index instead of a shared handle
//!   (single-threaded slice; no interior mutability);
//! - ordered sets are `BTreeSet` for determinism without new dependencies.
//!
//! Kernel crate: pure computation (chapter 6, rule 4).

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::Point3;
use ocad_brep::{Body, Curve3, Surface};
use ocad_geom::{Curve2, ParamCurve2};
use ocad_topo::{EdgeId, FaceId, ShellId, SolidId, VertexId};

/// Errors of the split table.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
pub enum LedgerError {
    /// An operand body rejected a lookup (no bound geometry).
    #[error("entity lookup failed")]
    Body(#[from] ocad_brep::BodyError),
    /// A referenced entity has no bound geometry or topology payload.
    #[error("entity lookup failed")]
    Missing,
    /// Bound geometry failed to evaluate.
    #[error("geometric evaluation failed")]
    Evaluation,
    /// More operands than the table can number.
    #[error("too many operands")]
    TooManyOperands,
}

/// A typed index into the split table's row arena.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Default)]
pub struct RowId(pub u32);

/// The sentinel original edge of a section segment (the reference's
/// negative original edge index).
pub const NO_EDGE: RowId = RowId(u32::MAX);

/// The kind of entity a row registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RowKind {
    /// A vertex.
    Vertex,
    /// An edge.
    Edge,
    /// A face.
    Face,
    /// A shell.
    Shell,
    /// A solid.
    Solid,
}

/// An axis-aligned bounding box with a tolerance gap, following the
/// reference's box-with-gap convention: the gap rides outside the corners
/// and unions take the maximum of the two gaps.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bounds {
    /// Lower corner.
    pub min: Point3<f64>,
    /// Upper corner.
    pub max: Point3<f64>,
    /// Tolerance gap around the box.
    pub gap: f64,
}

impl Bounds {
    /// The void box (no extent); unions treat it as identity. The corners
    /// sit at the infinities so any first point overwrites them whole.
    pub fn void() -> Self {
        let inf = f64::INFINITY;
        Bounds {
            min: Point3::new(inf, inf, inf),
            max: Point3::new(-inf, -inf, -inf),
            gap: 0.0,
        }
    }

    /// Whether the box carries no extent yet.
    pub fn is_void(&self) -> bool {
        self.min.x > self.max.x || self.min.y > self.max.y || self.min.z > self.max.z
    }

    /// A degenerate box around one point with the given gap.
    pub fn around_point(p: Point3<f64>, gap: f64) -> Self {
        Bounds {
            min: p,
            max: p,
            gap,
        }
    }

    /// Unions `other` into `self`; a void operand is ignored. The gap
    /// becomes the maximum of the two (the reference's box-union rule).
    pub fn union(&mut self, other: &Bounds) {
        if other.is_void() {
            return;
        }
        if self.is_void() {
            *self = *other;
            return;
        }
        self.min = self.min.inf(&other.min);
        self.max = self.max.sup(&other.max);
        self.gap = self.gap.max(other.gap);
    }

    /// Grows the gap to at least `gap`.
    pub fn set_gap(&mut self, gap: f64) {
        self.gap = self.gap.max(gap);
    }

    /// Adds a point to the extent (gap unchanged).
    pub fn add_point(&mut self, p: Point3<f64>) {
        if self.is_void() {
            self.min = p;
            self.max = p;
            return;
        }
        self.min = self.min.inf(&p);
        self.max = self.max.sup(&p);
    }
}

/// One registered entity of the operand trees (the reference's shape row).
#[derive(Debug, Clone)]
pub struct ShapeRow {
    /// Entity kind.
    pub kind: RowKind,
    /// Which operand (0-based) the entity belongs to.
    pub operand: u8,
    /// The operand-local entity id payload.
    pub source: u32,
    /// Bounding box with tolerance gap.
    pub bounds: Bounds,
    /// The entity's own tolerance (the bound geometry's; vertices grow
    /// in place through the phase bodies).
    pub tolerance: f64,
    /// The edge's bound curve (edges only; the phases evaluate it
    /// directly, mirroring rows carrying their shapes).
    pub curve: Option<Curve3>,
    /// Flattened sub-shape rows: face rows list edges and vertices (not
    /// loops); shell and solid rows list faces and edges (skipping the
    /// level between) — the reference's flatten rule.
    pub sub_rows: Vec<RowId>,
    /// The edge's own parameter range (edges only).
    pub edge_range: Option<(f64, f64)>,
    /// Pool slot of the row's edge segments, once initialized.
    pub segments_slot: Option<usize>,
    /// Pool slot of the row's face sides, once initialized.
    pub sides_slot: Option<usize>,
    /// The degenerated marker (the reference's row flag): `Some` marks a
    /// degenerated edge, carrying the face row whose boundary collapses
    /// through it (or the edge's own row when it belongs to no face).
    pub flag: Option<RowId>,
}

/// An edge cut: a vertex row on an edge at a curve parameter (the
/// reference's pave).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EdgeCut {
    /// The vertex row.
    pub vertex: RowId,
    /// The parameter on the edge curve.
    pub parameter: f64,
}

/// A typed index into the segment arena.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct SegmentId(pub u32);

/// One edge segment between two cuts, with pending interior cuts and the
/// shrunk range (the reference's pave block).
#[derive(Debug, Clone)]
pub struct EdgeSegment {
    /// The (possibly split) edge row this segment belongs to; `None` for
    /// section segments and fresh sub-segments whose edge is attached
    /// later by the split-edge phase.
    pub edge: Option<RowId>,
    /// The original (source) edge row.
    pub original_edge: RowId,
    /// Segment start cut.
    pub first: EdgeCut,
    /// Segment end cut.
    pub last: EdgeCut,
    extra_cuts: Vec<EdgeCut>,
    extra_fence: BTreeSet<u32>,
    /// Shrunk range start (§27.4).
    pub ts1: f64,
    /// Shrunk range end (§27.4).
    pub ts2: f64,
    /// Shrunk box; `None` until the shrunk data is computed.
    pub shrunk_bounds: Option<Bounds>,
    /// Whether the segment is long enough to split (set together with the
    /// shrunk data, §27.4).
    pub splittable: bool,
}

impl EdgeSegment {
    /// A segment over one cut pair of an edge row.
    pub fn new(edge: Option<RowId>, original_edge: RowId, first: EdgeCut, last: EdgeCut) -> Self {
        EdgeSegment {
            edge,
            original_edge,
            first,
            last,
            extra_cuts: Vec::new(),
            extra_fence: BTreeSet::new(),
            ts1: 0.0,
            ts2: 0.0,
            shrunk_bounds: None,
            splittable: false,
        }
    }

    /// The (first, last) parameter range.
    pub fn range(&self) -> (f64, f64) {
        (self.first.parameter, self.last.parameter)
    }

    /// The (first, last) vertex rows.
    pub fn indices(&self) -> (RowId, RowId) {
        (self.first.vertex, self.last.vertex)
    }

    /// Whether an edge row is attached.
    pub fn has_edge(&self) -> bool {
        self.edge.is_some()
    }

    /// Appends an interior cut unless its vertex row is already fenced;
    /// answers whether the cut was accepted.
    pub fn append_extra_cut(&mut self, cut: EdgeCut) -> bool {
        if self.extra_fence.insert(cut.vertex.0) {
            self.extra_cuts.push(cut);
            true
        } else {
            false
        }
    }

    /// Appends an interior cut without the vertex fence: a degenerate
    /// edge splits at several parameters of its single vertex, so the
    /// fence keyed by vertex row cannot arbitrate those cuts.
    pub fn append_bypass_cut(&mut self, cut: EdgeCut) {
        self.extra_cuts.push(cut);
    }

    /// Removes the interior cut of `vertex`, releasing its fence so a
    /// later append of the same vertex is accepted again.
    pub fn remove_extra_cut(&mut self, vertex: RowId) {
        if self.extra_fence.contains(&vertex.0) {
            self.extra_cuts.retain(|c| c.vertex != vertex);
            self.extra_fence.remove(&vertex.0);
        }
    }

    /// The pending interior cuts.
    pub fn extra_cuts(&self) -> &[EdgeCut] {
        &self.extra_cuts
    }

    /// The pending interior cuts, mutably (the same-surface vertex rewrite).
    pub(crate) fn extra_cuts_mut(&mut self) -> &mut [EdgeCut] {
        &mut self.extra_cuts
    }

    /// Whether interior cuts are pending (the update trigger).
    pub fn is_to_update(&self) -> bool {
        !self.extra_cuts.is_empty()
    }

    /// Whether an interior cut of `vertex` sits within `tolerance` of
    /// `parameter`.
    pub fn contains_parameter(&self, vertex: RowId, parameter: f64, tolerance: f64) -> bool {
        self.extra_cuts
            .iter()
            .any(|c| c.vertex == vertex && (c.parameter - parameter).abs() < tolerance)
    }

    /// Splits this segment at the pending interior cuts into consecutive
    /// sub-segments appended to `segments` in parameter order. With
    /// `with_ends`, the endpoint cuts join the sort. Sub-segments carry no
    /// edge of their own until the split-edge phase attaches one. Answers
    /// the new segment ids; the segment itself is left with no pending
    /// cuts. Fewer than two cuts make no segments.
    pub fn update(&mut self, segments: &mut Vec<EdgeSegment>, with_ends: bool) -> Vec<SegmentId> {
        let mut cuts: Vec<EdgeCut> = std::mem::take(&mut self.extra_cuts);
        self.extra_fence.clear();
        if with_ends {
            cuts.push(self.first);
            cuts.push(self.last);
        }
        if cuts.len() <= 1 {
            return Vec::new();
        }
        cuts.sort_by(|a, b| {
            a.parameter
                .partial_cmp(&b.parameter)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        let mut made = Vec::new();
        let mut start: Option<EdgeCut> = None;
        for cut in cuts {
            match start {
                None => start = Some(cut),
                Some(first) => {
                    segments.push(EdgeSegment::new(None, self.original_edge, first, cut));
                    made.push(SegmentId((segments.len() - 1) as u32));
                    start = Some(cut);
                }
            }
        }
        made
    }

    /// Records the shrunk data (range, box, splittable flag).
    pub fn set_shrunk_data(
        &mut self,
        ts1: f64,
        ts2: f64,
        bounds: Option<Bounds>,
        splittable: bool,
    ) {
        self.ts1 = ts1;
        self.ts2 = ts2;
        self.shrunk_bounds = bounds;
        self.splittable = splittable;
    }

    /// Whether shrunk data is present.
    pub fn has_shrunk_data(&self) -> bool {
        self.shrunk_bounds.is_some()
    }
}

/// A typed index into the common-group arena.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct GroupId(pub u32);

/// A group of geometrically coincident edge segments across same-surface
/// faces (the reference's common block). The member with the smallest
/// original edge row leads the list and is the group's representative.
#[derive(Debug, Clone, Default)]
pub struct CommonGroup {
    members: Vec<SegmentId>,
    /// The face rows sharing the group's geometry (duplicates allowed).
    pub faces: Vec<RowId>,
    /// The group tolerance (computed by the tolerance-event phases, §27.5).
    pub tolerance: f64,
}

impl CommonGroup {
    /// The member segment ids, representative first.
    pub fn members(&self) -> &[SegmentId] {
        &self.members
    }

    /// The representative (first) member.
    pub fn representative(&self) -> Option<SegmentId> {
        self.members.first().copied()
    }
}

/// The per-face record of collected boundary (ON), interior (IN), and
/// section (SC) segments and vertices (the reference's face info).
#[derive(Debug, Clone, Default)]
pub struct FaceSides {
    /// The face row these sides belong to.
    pub face: Option<RowId>,
    /// Segments lying inside this face's region.
    pub blocks_in: BTreeSet<SegmentId>,
    /// Boundary segments of this face (through group representatives).
    pub blocks_on: BTreeSet<SegmentId>,
    /// Section segments produced on this face.
    pub blocks_sc: BTreeSet<SegmentId>,
    /// Same-surface vertices of interior points.
    pub vertices_in: BTreeSet<RowId>,
    /// Boundary vertices.
    pub vertices_on: BTreeSet<RowId>,
    /// Section vertices.
    pub vertices_sc: BTreeSet<RowId>,
}

impl FaceSides {
    /// Clears only the IN members (SC survives — the reference's clear
    /// rule). The ON side keeps its creation-time snapshot until the
    /// face/face refresh rebuilds it; the edge/face phase never touches it.
    pub fn clear_in(&mut self) {
        self.blocks_in.clear();
        self.vertices_in.clear();
    }
}

/// The face-pair ON/IN book collections the reference's SubShapesOnIn
/// derives: the union of both faces' ON/IN vertices and blocks, and the
/// subset shared by both faces.
#[derive(Debug, Clone, Default)]
pub struct FaceOnInCollections {
    /// Union of the ON/IN vertices of the two faces.
    pub on_in_vertices: BTreeSet<RowId>,
    /// Vertices present in both faces' ON/IN books.
    pub common_vertices: BTreeSet<RowId>,
    /// Union of the ON/IN blocks of the two faces.
    pub on_in_blocks: BTreeSet<SegmentId>,
    /// Blocks present in both faces' ON/IN books.
    pub common_blocks: BTreeSet<SegmentId>,
}

/// The common-part kind of an edge/face contact: a crossing point or a
/// riding segment (the edge lies on the face — the same-surface family).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CommonPart {
    /// The edge crosses the face at one point.
    Point,
    /// The edge rides on the face over a parameter range.
    Ride,
}

/// Vertex/vertex contact.
#[derive(Debug, Clone)]
pub struct ContactVv {
    /// First vertex row.
    pub v1: RowId,
    /// Second vertex row.
    pub v2: RowId,
    /// The unified vertex row, once the pair is fused.
    pub new_vertex: Option<RowId>,
}

/// Vertex/edge contact.
#[derive(Debug, Clone)]
pub struct ContactVe {
    /// The vertex row.
    pub vertex: RowId,
    /// The edge row.
    pub edge: RowId,
    /// The parameter of the vertex on the edge.
    pub parameter: f64,
    /// The unified vertex row, when tolerance growth replaced the vertex.
    pub new_vertex: Option<RowId>,
}

/// Edge/edge contact.
#[derive(Debug, Clone)]
pub struct ContactEe {
    /// First edge row.
    pub e1: RowId,
    /// Second edge row.
    pub e2: RowId,
    /// The intersection point.
    pub point: Point3<f64>,
    /// Parameter on the first edge.
    pub param1: f64,
    /// Parameter on the second edge.
    pub param2: f64,
    /// The new vertex row produced at the point.
    pub new_vertex: Option<RowId>,
}

/// Vertex/face contact.
#[derive(Debug, Clone)]
pub struct ContactVf {
    /// The vertex row.
    pub vertex: RowId,
    /// The face row.
    pub face: RowId,
    /// U of the vertex projection on the face surface.
    pub u: f64,
    /// V of the vertex projection on the face surface.
    pub v: f64,
    /// The unified vertex row, when tolerance growth replaced the vertex.
    pub new_vertex: Option<RowId>,
}

/// Edge/face contact.
#[derive(Debug, Clone)]
pub struct ContactEf {
    /// The edge row.
    pub edge: RowId,
    /// The face row.
    pub face: RowId,
    /// The contact point.
    pub point: Point3<f64>,
    /// Parameter on the edge.
    pub edge_parameter: f64,
    /// The new vertex row produced at the point.
    pub new_vertex: Option<RowId>,
    /// The common part kind, when the contact is a point or a ride.
    pub common: Option<CommonPart>,
}

/// One contact point of a face/face pair, before promotion to a row.
#[derive(Debug, Clone, Copy)]
pub struct FfPoint {
    /// The 3D intersection point.
    pub point: Point3<f64>,
    /// UV on the first face.
    pub uv1: (f64, f64),
    /// UV on the second face.
    pub uv2: (f64, f64),
    /// The associated vertex row, once assigned.
    pub vertex: Option<RowId>,
}

/// Face/face contact: section curves and touch points of one pair.
#[derive(Debug, Clone)]
pub struct ContactFf {
    /// First face row.
    pub f1: RowId,
    /// Second face row.
    pub f2: RowId,
    /// Indices into [`SplitTable::section_curves`].
    pub curves: Vec<usize>,
    /// Touch points.
    pub points: Vec<FfPoint>,
    /// Whether the faces are tangent along the intersection.
    pub tangent: bool,
}

/// A section curve produced by a face/face intersection, with the
/// segments later built on it (the per-face pcurves land with the
/// face-zone phase, §27.3 slice 5).
#[derive(Debug, Clone)]
pub struct SectionCurve {
    /// The section curve.
    pub curve: Curve3,
    /// The curve's parameter range.
    pub t_range: (f64, f64),
    /// The curve tolerance.
    pub tolerance: f64,
    /// The tangential tolerance.
    pub tang_tolerance: f64,
    /// Segments built on this curve.
    pub segments: Vec<SegmentId>,
}

/// One pcurve of the split table: the image of an edge row on a face
/// row's carrier, evaluated at the edge parameter (§27.21).
#[derive(Debug, Clone, PartialEq)]
pub struct FacePcurve {
    /// The edge row.
    pub edge: RowId,
    /// The face row whose carrier the image lives on.
    pub face: RowId,
    /// The 2D image, evaluated at the edge row's own parameter.
    pub curve: Curve2,
    /// The other placement of a closed edge on a periodic face (the
    /// seam's second side), translated by one period along the seam axis.
    pub twin: Option<Curve2>,
    /// The image parameter range: the edge row's range, or the face
    /// parameter window of a degenerate pole edge.
    pub range: (f64, f64),
    /// The reached 3D deviation between the edge curve and the lifted
    /// image.
    pub tolerance: f64,
}

/// Tolerance inputs of the split table. ocad binds no per-vertex
/// tolerance yet, so the vertex tolerance stands at the table level
/// (recorded divergence; the per-vertex tolerance model lands with the
/// tolerance-event phases, §27.5).
#[derive(Debug, Clone, Copy)]
pub struct SplitTolerance {
    /// The vertex tolerance used for rows and boxes.
    pub vertex: f64,
    /// The fuzzy value widening coincidence tests.
    pub fuzzy: f64,
}

impl Default for SplitTolerance {
    fn default() -> Self {
        SplitTolerance {
            vertex: ocad_math::Tolerances::spike().linear,
            fuzzy: 0.0,
        }
    }
}

#[derive(Debug, Default, Clone)]
struct PerOperand {
    vertex: Vec<RowId>,
    edge: Vec<RowId>,
    face: Vec<RowId>,
    shell: Vec<RowId>,
    solid: Vec<RowId>,
}

/// The split table: the intersection stage's shared record.
#[derive(Debug, Default)]
pub struct SplitTable {
    tolerance: SplitTolerance,
    /// Rows belonging to the source operands; later rows are new.
    nb_source: usize,
    /// Per-argument row range, `(first, last)` inclusive.
    ranges: Vec<(usize, usize)>,
    rows: Vec<ShapeRow>,
    lookup: Vec<PerOperand>,
    /// The segment arena; identity is the arena index.
    segments: Vec<EdgeSegment>,
    /// Per-edge segment pool slots.
    pools: Vec<Vec<SegmentId>>,
    groups: Vec<CommonGroup>,
    segment_group: Vec<Option<GroupId>>,
    sides: Vec<FaceSides>,
    /// The same-surface chain: row -> successor row.
    sd: Vec<Option<u32>>,
    /// Vertex row -> incident edge rows.
    vertex_edges: Vec<Vec<RowId>>,
    /// Interfered sorted pairs (the contact dedup table).
    pair_table: BTreeSet<(u32, u32)>,
    /// Vertices whose tolerance grew in place (the repeat-intersection
    /// trigger set, §27.5).
    increased: Vec<RowId>,
    /// Vertices exempted from further tolerance growth by the touching
    /// arms (§27.5).
    avoid_extension: BTreeSet<u32>,
    interfered: Vec<bool>,
    contact_vv: Vec<ContactVv>,
    contact_ve: Vec<ContactVe>,
    contact_vf: Vec<ContactVf>,
    contact_ee: Vec<ContactEe>,
    contact_ef: Vec<ContactEf>,
    contact_ff: Vec<ContactFf>,
    section_curves: Vec<SectionCurve>,
    pcurves: Vec<FacePcurve>,
    pcurve_index: BTreeMap<(u32, u32), usize>,
}

impl SplitTable {
    /// Loads two operands; see [`SplitTable::load_many`].
    pub fn load(a: &Body, b: &Body, tolerance: SplitTolerance) -> Result<SplitTable, LedgerError> {
        Self::load_many(&[a, b], tolerance)
    }

    /// Loads the operands into a fresh table: registration (row arena,
    /// ranges, flattened sub-rows), bounds preparation, and the
    /// vertex-to-edge map.
    pub fn load_many(
        operands: &[&Body],
        tolerance: SplitTolerance,
    ) -> Result<SplitTable, LedgerError> {
        // New rows carry the last operand number.
        if operands.len() >= u8::MAX as usize {
            return Err(LedgerError::TooManyOperands);
        }
        let mut table = SplitTable {
            tolerance,
            lookup: operands.iter().map(|_| PerOperand::default()).collect(),
            ..SplitTable::default()
        };
        let t = tolerance.vertex.max(1.0e-7) * 0.5;
        for (operand, body) in (0u8..).zip(operands) {
            let first = table.rows.len();
            table.register_operand(operand, body, t)?;
            let last = table.rows.len() - 1;
            table.ranges.push((first, last));
        }
        table.nb_source = table.rows.len();
        table.build_vertex_edge_map(operands)?;
        Ok(table)
    }

    fn register_operand(&mut self, operand: u8, body: &Body, t: f64) -> Result<(), LedgerError> {
        let topo = body.topo();
        // The per-operand lookup slots sit at their shape's own ordinal
        // (the accessors' contract); the row ids inside follow the
        // registration order.
        let slot = &mut self.lookup[operand as usize];
        slot.vertex = vec![RowId(u32::MAX); topo.len_vertices()];
        slot.edge = vec![RowId(u32::MAX); topo.len_edges()];
        slot.face = vec![RowId(u32::MAX); topo.len_faces()];
        slot.shell = vec![RowId(u32::MAX); topo.len_shells()];
        slot.solid = vec![RowId(u32::MAX); topo.len_solids()];
        // Geometry-first pass: the per-shape bounds are computed off-row so
        // the registration can emit rows in the reference's depth-first
        // first-touch order (solid, shell, then each face with its wire's
        // edges and their vertices in traversal order). Wire rows are not
        // registered (the recorded divergence behind the nSource gap,
        // §27.2); deleting them keeps the reference's relative row order,
        // which the interference pair ordering and the vertex tables ride
        // on.
        let mut vertex_bounds = Vec::with_capacity(topo.len_vertices());
        for vi in 0..topo.len_vertices() {
            let id = VertexId(vi as u32);
            let p = body.point(id)?;
            // Each vertex's box gap rides its own tolerance (the bound
            // geometry's), as in the reference's vertex preparation.
            vertex_bounds.push(Bounds::around_point(p, body.vertex_tolerance(id)? + t));
        }
        let mut edge_bounds = Vec::with_capacity(topo.len_edges());
        for ei in 0..topo.len_edges() {
            let id = EdgeId(ei as u32);
            let geo = body.edge(id)?;
            let mut bounds = curve_extent_box(&geo.curve, geo.range)?;
            bounds.set_gap(geo.tolerance);
            let v0 = topo.edge_start(id).ok_or(LedgerError::Missing)?;
            let v1 = topo.edge_end(id).ok_or(LedgerError::Missing)?;
            bounds.union(&vertex_bounds[v0.0 as usize]);
            if v1 != v0 {
                bounds.union(&vertex_bounds[v1.0 as usize]);
            }
            bounds.set_gap(bounds.gap + t);
            edge_bounds.push(bounds);
        }
        let mut face_bounds = Vec::with_capacity(topo.len_faces());
        for fi in 0..topo.len_faces() {
            let id = FaceId(fi as u32);
            let geo = body.face(id)?;
            let mut bounds = Bounds::void();
            let mut twice_used = false;
            let mut seen_uses = std::collections::BTreeSet::new();
            let mut v_lo = f64::INFINITY;
            let mut v_hi = f64::NEG_INFINITY;
            for r in topo.iter_face_edge_uses(id) {
                bounds.union(&edge_bounds[r.edge.0 as usize]);
                if !seen_uses.insert(r.edge) {
                    twice_used = true;
                }
                let eg = body.edge(r.edge)?;
                for t_end in [eg.range.0, eg.range.1] {
                    if let Ok(p) = eg.curve.point(t_end)
                        && let Ok((_, v)) = crate::domain::surface_to_uv(&geo.surface, p)
                    {
                        v_lo = v_lo.min(v);
                        v_hi = v_hi.max(v);
                    }
                }
            }
            // The seam-split full-turn revolution wall carries the
            // surface's own UV-window box (§27.2): its boundary edges
            // (a meridian and two poles on a sphere) do not span the
            // face, and the missing extent drops wall pairs at the scan.
            if twice_used
                && matches!(geo.surface, Surface::Cylinder(_) | Surface::Cone(_))
                && v_lo.is_finite()
                && v_hi.is_finite()
            {
                let mut sampled = Bounds::void();
                for k in 0..=8 {
                    let v = v_lo + (v_hi - v_lo) * (k as f64) / 8.0;
                    for j in 0..8 {
                        let u = std::f64::consts::TAU * (j as f64) / 8.0;
                        if let Ok(p) = crate::domain::uv_to_surface_point(&geo.surface, u, v) {
                            sampled.add_point(p);
                        }
                    }
                }
                bounds.union(&sampled);
            }
            // A sphere or torus bulges past its boundary edges whatever
            // they are, and its seams span little of it: the box of the
            // whole carrier holds any part.
            if matches!(geo.surface, Surface::Sphere(_) | Surface::Torus(_))
                && let Some(whole) = crate::bounds::include_surface(&geo.surface, None, 0)
            {
                bounds.add_point(whole.min);
                bounds.add_point(whole.max);
            }
            bounds.set_gap(geo.tolerance + t);
            face_bounds.push(bounds);
        }
        // The registration walk: one row per shape, vertices deduped
        // across their edges (a closed edge registers its single vertex
        // once).
        let mut seen_v = vec![false; topo.len_vertices()];
        let mut seen_e = vec![false; topo.len_edges()];
        let mut seen_f = vec![false; topo.len_faces()];
        let mut seen_s = vec![false; topo.len_shells()];
        // One solid/shell subtree: the shell row, then each face with its
        // wire's edges and their vertices in traversal order, then the
        // flattening over the registered rows.
        for soi in 0..topo.len_solids() {
            let id = SolidId(soi as u32);
            let shell = topo.solid_shell(id).ok_or(LedgerError::Missing)?;
            let mut extent = Bounds::void();
            for fu in topo.shell_faces(shell).ok_or(LedgerError::Missing)? {
                extent.union(&face_bounds[fu.face.0 as usize]);
            }
            let solid_row = self.push_row(RowKind::Solid, operand, soi as u32, extent, 0.0);
            self.lookup[operand as usize].solid[soi] = solid_row;
            if !seen_s[shell.0 as usize] {
                seen_s[shell.0 as usize] = true;
                self.register_shell(
                    operand,
                    body,
                    shell,
                    extent,
                    &vertex_bounds,
                    &edge_bounds,
                    &face_bounds,
                    &mut seen_v,
                    &mut seen_e,
                    &mut seen_f,
                )?;
            }
            // The solid flattening over the registered rows (the shell
            // index replacement of §27.2).
            let mut solid_sub: Vec<RowId> = Vec::new();
            for fu in topo.shell_faces(shell).ok_or(LedgerError::Missing)? {
                let frow = self.lookup[operand as usize].face[fu.face.0 as usize];
                solid_sub.push(frow);
                solid_sub.extend(self.rows[frow.0 as usize].sub_rows.iter().copied());
            }
            self.rows[solid_row.0 as usize].sub_rows = solid_sub;
        }
        // Shells outside any solid (sheet bodies).
        for (si, seen) in seen_s.iter_mut().enumerate() {
            if *seen {
                continue;
            }
            *seen = true;
            let id = ShellId(si as u32);
            let mut extent = Bounds::void();
            for fu in topo.shell_faces(id).ok_or(LedgerError::Missing)? {
                extent.union(&face_bounds[fu.face.0 as usize]);
            }
            self.register_shell(
                operand,
                body,
                id,
                extent,
                &vertex_bounds,
                &edge_bounds,
                &face_bounds,
                &mut seen_v,
                &mut seen_e,
                &mut seen_f,
            )?;
        }
        // Faces outside any shell (face-only sheet bodies from `explode`).
        for (fi, seen) in seen_f.iter_mut().enumerate() {
            if *seen {
                continue;
            }
            *seen = true;
            self.register_face(
                operand,
                body,
                fi,
                &face_bounds,
                &vertex_bounds,
                &edge_bounds,
                &mut seen_v,
                &mut seen_e,
            )?;
        }
        Ok(())
    }

    /// Registers one shell's subtree: the shell row, then each face with
    /// its wire's edges and their vertices in traversal order (the
    /// reference's depth-first first-touch rows), then the shell's
    /// flattening.
    #[allow(clippy::too_many_arguments)]
    fn register_shell(
        &mut self,
        operand: u8,
        body: &Body,
        shell: ShellId,
        extent: Bounds,
        vertex_bounds: &[Bounds],
        edge_bounds: &[Bounds],
        face_bounds: &[Bounds],
        seen_v: &mut [bool],
        seen_e: &mut [bool],
        seen_f: &mut [bool],
    ) -> Result<(), LedgerError> {
        let topo = body.topo();
        let tol = body.shell_tolerance(shell)?;
        let shell_row = self.push_row(RowKind::Shell, operand, shell.0, extent, tol);
        self.lookup[operand as usize].shell[shell.0 as usize] = shell_row;
        for fu in topo.shell_faces(shell).ok_or(LedgerError::Missing)? {
            let fi = fu.face.0 as usize;
            if seen_f[fi] {
                continue;
            }
            seen_f[fi] = true;
            self.register_face(
                operand,
                body,
                fi,
                face_bounds,
                vertex_bounds,
                edge_bounds,
                seen_v,
                seen_e,
            )?;
        }
        // The shell flattening over the registered rows: the face rows
        // plus each face's edge+vertex subs.
        let mut shell_sub: Vec<RowId> = Vec::new();
        for fu in topo.shell_faces(shell).ok_or(LedgerError::Missing)? {
            let frow = self.lookup[operand as usize].face[fu.face.0 as usize];
            shell_sub.push(frow);
            shell_sub.extend(self.rows[frow.0 as usize].sub_rows.iter().copied());
        }
        self.rows[shell_row.0 as usize].sub_rows = shell_sub;
        Ok(())
    }

    /// Registers one face row and its wire's edge/vertex rows, flattening
    /// the face's sub-shapes in deterministic row order.
    #[allow(clippy::too_many_arguments)]
    fn register_face(
        &mut self,
        operand: u8,
        body: &Body,
        fi: usize,
        face_bounds: &[Bounds],
        vertex_bounds: &[Bounds],
        edge_bounds: &[Bounds],
        seen_v: &mut [bool],
        seen_e: &mut [bool],
    ) -> Result<RowId, LedgerError> {
        let topo = body.topo();
        let geo = body.face(FaceId(fi as u32))?;
        let face_row = self.push_row(
            RowKind::Face,
            operand,
            fi as u32,
            face_bounds[fi],
            geo.tolerance.max(crate::shrink::CONFUSION),
        );
        self.lookup[operand as usize].face[fi] = face_row;
        let mut flat: std::collections::BTreeSet<RowId> = std::collections::BTreeSet::new();
        let loops = topo
            .face_loops(FaceId(fi as u32))
            .ok_or(LedgerError::Missing)?;
        let mut ordered_uses: Vec<&ocad_topo::EdgeUse> =
            loops.iter().flat_map(|uses| uses.uses.iter()).collect();
        ordered_uses.sort_by_key(|use_| use_.edge.0);
        for use_ in ordered_uses {
            let ei = use_.edge.0 as usize;
            let erow = if seen_e[ei] {
                self.lookup[operand as usize].edge[ei]
            } else {
                seen_e[ei] = true;
                let geo_e = body.edge(use_.edge)?;
                let erow = self.push_row(
                    RowKind::Edge,
                    operand,
                    ei as u32,
                    edge_bounds[ei],
                    geo_e.tolerance,
                );
                self.lookup[operand as usize].edge[ei] = erow;
                self.rows[erow.0 as usize].curve = Some(geo_e.curve.clone());
                self.rows[erow.0 as usize].edge_range = Some(geo_e.range);
                if geo_e.degenerated {
                    self.rows[erow.0 as usize].flag = Some(erow);
                }
                let v0 = topo.edge_start(use_.edge).ok_or(LedgerError::Missing)?;
                let v1 = topo.edge_end(use_.edge).ok_or(LedgerError::Missing)?;
                let mut rows: Vec<RowId> = Vec::with_capacity(2);
                for vi in [v1, v0] {
                    let vrow = if seen_v[vi.0 as usize] {
                        self.lookup[operand as usize].vertex[vi.0 as usize]
                    } else {
                        seen_v[vi.0 as usize] = true;
                        let vrow = self.push_row(
                            RowKind::Vertex,
                            operand,
                            vi.0,
                            vertex_bounds[vi.0 as usize],
                            body.vertex_tolerance(vi)?,
                        );
                        self.lookup[operand as usize].vertex[vi.0 as usize] = vrow;
                        vrow
                    };
                    rows.push(vrow);
                }
                let mut edge_sub = vec![rows[1]];
                if v1 != v0 {
                    edge_sub.push(rows[0]);
                }
                self.rows[erow.0 as usize].sub_rows = edge_sub;
                erow
            };
            flat.insert(erow);
            flat.extend(self.rows[erow.0 as usize].sub_rows.iter().copied());
        }
        let sub_rows: Vec<RowId> = flat.into_iter().collect();
        for erow in sub_rows.iter() {
            if self.rows[erow.0 as usize].kind == RowKind::Edge
                && self.rows[erow.0 as usize].flag.is_some()
            {
                self.rows[erow.0 as usize].flag = Some(face_row);
            }
        }
        self.rows[face_row.0 as usize].sub_rows = sub_rows;
        Ok(face_row)
    }

    fn push_row(
        &mut self,
        kind: RowKind,
        operand: u8,
        source: u32,
        bounds: Bounds,
        tolerance: f64,
    ) -> RowId {
        let id = RowId(self.rows.len() as u32);
        self.rows.push(ShapeRow {
            kind,
            operand,
            source,
            bounds,
            tolerance,
            curve: None,
            sub_rows: Vec::new(),
            edge_range: None,
            segments_slot: None,
            sides_slot: None,
            flag: None,
        });
        self.interfered.push(false);
        self.sd.push(None);
        id
    }

    fn build_vertex_edge_map(&mut self, operands: &[&Body]) -> Result<(), LedgerError> {
        self.vertex_edges = vec![Vec::new(); self.nb_source];
        for (operand, body) in operands.iter().enumerate() {
            let topo = body.topo();
            for vi in 0..topo.len_vertices() {
                let vrow = self.lookup[operand].vertex[vi];
                if vrow.0 == u32::MAX {
                    continue;
                }
                let incident = topo
                    .vertex_edges(VertexId(vi as u32))
                    .ok_or(LedgerError::Missing)?
                    .to_vec();
                for eid in incident {
                    let erow = self.lookup[operand].edge[eid.0 as usize];
                    if erow.0 == u32::MAX {
                        continue;
                    }
                    let list = &mut self.vertex_edges[vrow.0 as usize];
                    if !list.contains(&erow) {
                        list.push(erow);
                    }
                }
            }
        }
        Ok(())
    }

    // -- queries ---------------------------------------------------------

    /// The tolerance inputs.
    pub fn tolerance(&self) -> SplitTolerance {
        self.tolerance
    }

    /// Total row count.
    pub fn nb_rows(&self) -> usize {
        self.rows.len()
    }

    /// Rows that belong to the source operands; later rows are new.
    pub fn nb_source(&self) -> usize {
        self.nb_source
    }

    /// Whether `row` was produced by the phases (not a source row).
    pub fn is_new_row(&self, row: RowId) -> bool {
        row.0 as usize >= self.nb_source
    }

    /// Which operand a row belongs to, or `None` for new rows.
    pub fn rank(&self, row: RowId) -> Option<u8> {
        for (i, &(first, last)) in self.ranges.iter().enumerate() {
            if (row.0 as usize) >= first && (row.0 as usize) <= last {
                return Some(i as u8);
            }
        }
        None
    }

    /// The row.
    pub fn row(&self, row: RowId) -> &ShapeRow {
        &self.rows[row.0 as usize]
    }

    /// The row id of an operand-local vertex.
    pub fn vertex_row(&self, operand: u8, v: VertexId) -> RowId {
        self.lookup[operand as usize].vertex[v.0 as usize]
    }

    /// The row id of an operand-local edge.
    pub fn edge_row(&self, operand: u8, e: EdgeId) -> RowId {
        self.lookup[operand as usize].edge[e.0 as usize]
    }

    /// The row id of an operand-local face.
    pub fn face_row(&self, operand: u8, f: FaceId) -> RowId {
        self.lookup[operand as usize].face[f.0 as usize]
    }

    /// Incident edges of a vertex row.
    pub fn edges_of_vertex(&self, row: RowId) -> &[RowId] {
        &self.vertex_edges[row.0 as usize]
    }

    /// The bounds of a row.
    pub fn bounds_of(&self, row: RowId) -> Bounds {
        self.rows[row.0 as usize].bounds
    }

    /// The row's own tolerance.
    pub fn tolerance_of(&self, row: RowId) -> f64 {
        self.rows[row.0 as usize].tolerance
    }

    /// The vertex row's position.
    pub fn vertex_point(&self, row: RowId) -> Point3<f64> {
        self.rows[row.0 as usize].bounds.min
    }

    /// The edge row's bound curve.
    pub fn edge_curve(&self, row: RowId) -> Option<&Curve3> {
        self.rows[row.0 as usize].curve.as_ref()
    }

    /// Whether `row` interferes with any sub-shape of `other`'s row (the
    /// any-shape rule the phase skips key on).
    pub fn interfered_shape_subshapes(&self, row: RowId, other: RowId) -> bool {
        self.rows[other.0 as usize]
            .sub_rows
            .iter()
            .any(|&sub| self.has_interference(row, sub))
    }

    // -- segments --------------------------------------------------------

    /// The segment pool of an edge row, initializing it on first access.
    /// The start cut takes the range start and the end cut the range end,
    /// from the edge's own vertex/param binding; a closed edge — one
    /// vertex carrying both ends — receives both cuts (§27.2).
    pub fn init_segments(&mut self, edge: RowId) {
        if self.rows[edge.0 as usize].segments_slot.is_some()
            || self.rows[edge.0 as usize].flag.is_some()
        {
            return;
        }
        let (sub_rows, edge_range) = {
            let row = &self.rows[edge.0 as usize];
            (row.sub_rows.clone(), row.edge_range)
        };
        let Some((t0, t1)) = edge_range else {
            return;
        };
        // Cut vertices resolve through the same-surface chain (the fused
        // rows are the segments' shared identity).
        let resolved: Vec<RowId> = sub_rows
            .iter()
            .map(|&v| self.resolve_same_surface(v))
            .collect();
        let seg = match resolved.as_slice() {
            [v] => EdgeSegment::new(
                Some(edge),
                edge,
                EdgeCut {
                    vertex: *v,
                    parameter: t0,
                },
                EdgeCut {
                    vertex: *v,
                    parameter: t1,
                },
            ),
            [v0, v1] => EdgeSegment::new(
                Some(edge),
                edge,
                EdgeCut {
                    vertex: *v0,
                    parameter: t0,
                },
                EdgeCut {
                    vertex: *v1,
                    parameter: t1,
                },
            ),
            _ => return,
        };
        let slot = self.pools.len();
        self.segments.push(seg);
        let sid = SegmentId((self.segments.len() - 1) as u32);
        self.pools.push(vec![sid]);
        self.rows[edge.0 as usize].segments_slot = Some(slot);
    }

    /// The segments of an edge row (empty until initialized).
    pub fn segments_of(&self, edge: RowId) -> &[SegmentId] {
        match self.rows[edge.0 as usize].segments_slot {
            Some(slot) => &self.pools[slot],
            None => &[],
        }
    }

    /// The segment.
    pub fn segment(&self, id: SegmentId) -> &EdgeSegment {
        &self.segments[id.0 as usize]
    }

    /// The segment, mutably.
    pub fn segment_mut(&mut self, id: SegmentId) -> &mut EdgeSegment {
        &mut self.segments[id.0 as usize]
    }

    /// Sorted, deduplicated cuts of an edge row over its segments.
    pub fn paves_of(&self, edge: RowId) -> Vec<EdgeCut> {
        let mut out: Vec<EdgeCut> = Vec::new();
        for &sid in self.segments_of(edge) {
            let seg = self.segment(sid);
            for cut in [seg.first, seg.last] {
                if !out
                    .iter()
                    .any(|c| c.vertex == cut.vertex && c.parameter == cut.parameter)
                {
                    out.push(cut);
                }
            }
        }
        out.sort_by(|a, b| {
            a.parameter
                .partial_cmp(&b.parameter)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        out
    }

    /// Appends sub-segments produced by [`EdgeSegment::update`] bookkeeping:
    /// the split lands through [`Self::segment_mut`] on the segment and the
    /// returned ids are added to the owning edge's pool by the caller.
    pub fn extend_segments(&mut self, made: Vec<EdgeSegment>) -> Vec<SegmentId> {
        let mut ids = Vec::with_capacity(made.len());
        for seg in made {
            self.segments.push(seg);
            ids.push(SegmentId((self.segments.len() - 1) as u32));
        }
        self.segment_group.resize(self.segments.len(), None);
        ids
    }

    /// Appends a segment to an edge row's pool (creating the slot when the
    /// edge has none yet, e.g. for section segments whose edge row was
    /// attached before any pool existed).
    pub fn pool_append(&mut self, edge: RowId, id: SegmentId) {
        let slot = match self.rows[edge.0 as usize].segments_slot {
            Some(slot) => slot,
            None => {
                let slot = self.pools.len();
                self.pools.push(Vec::new());
                self.rows[edge.0 as usize].segments_slot = Some(slot);
                slot
            }
        };
        self.pools[slot].push(id);
    }

    /// Replaces an edge row's pool contents (the split pass rewrites the
    /// pool as pending segments are consumed and their pieces appended).
    pub fn pool_replace(&mut self, edge: RowId, ids: Vec<SegmentId>) {
        let slot = match self.rows[edge.0 as usize].segments_slot {
            Some(slot) => slot,
            None => {
                let slot = self.pools.len();
                self.pools.push(Vec::new());
                self.rows[edge.0 as usize].segments_slot = Some(slot);
                slot
            }
        };
        self.pools[slot] = ids;
    }

    /// Total segment count over all pools (the reference's nPB).
    pub fn nb_pooled_segments(&self) -> usize {
        self.pools.iter().map(|p| p.len()).sum()
    }

    // -- common groups ---------------------------------------------------

    /// Adds a member to a group (creating it when `gid` is `None`),
    /// keeping the smallest-original-edge member first. Answers the group
    /// id.
    pub fn add_group_member(&mut self, gid: Option<GroupId>, member: SegmentId) -> GroupId {
        let original = self.segment(member).original_edge;
        let gid = match gid {
            Some(gid) => gid,
            None => {
                self.groups.push(CommonGroup::default());
                let gid = GroupId((self.groups.len() - 1) as u32);
                self.groups[gid.0 as usize].members.push(member);
                self.segment_group.resize(self.segments.len(), None);
                self.segment_group[member.0 as usize] = Some(gid);
                return gid;
            }
        };
        let lead = self.groups[gid.0 as usize].representative();
        let lead_original = lead.map(|lead| self.segment(lead).original_edge);
        self.groups[gid.0 as usize].members.push(member);
        self.segment_group.resize(self.segments.len(), None);
        self.segment_group[member.0 as usize] = Some(gid);
        if lead_original.is_some_and(|lead| original < lead) {
            // Move the new member to the front (the smallest original edge
            // row leads, mirroring the reference's add order).
            let members = &mut self.groups[gid.0 as usize].members;
            let pos = members.iter().position(|m| *m == member);
            if let Some(pos) = pos {
                let m = members.remove(pos);
                members.insert(0, m);
            }
        }
        gid
    }

    /// Takes members out of a group.
    pub fn remove_group_members(&mut self, gid: GroupId, gone: &[SegmentId]) {
        self.groups[gid.0 as usize]
            .members
            .retain(|member| !gone.contains(member));
        for member in gone {
            if self.group_of(*member) == Some(gid) {
                self.segment_group[member.0 as usize] = None;
            }
        }
    }

    /// Appends face rows to a group's shared-face list (deduplicated).
    pub fn group_append_faces(&mut self, gid: GroupId, faces: &[RowId]) {
        let group = &mut self.groups[gid.0 as usize];
        for f in faces {
            if !group.faces.contains(f) {
                group.faces.push(*f);
            }
        }
    }

    /// Moves a group member to the front (the representative slot), the
    /// reference's SetRealPaveBlock reordering.
    pub fn set_group_representative(&mut self, id: GroupId, member: SegmentId) {
        let members = &mut self.groups[id.0 as usize].members;
        if let Some(pos) = members.iter().position(|m| *m == member)
            && pos > 0
        {
            let m = members.remove(pos);
            members.insert(0, m);
        }
    }

    /// The group of a segment, if any.
    pub fn group_of(&self, id: SegmentId) -> Option<GroupId> {
        self.segment_group.get(id.0 as usize).copied().flatten()
    }

    /// The group.
    pub fn group(&self, id: GroupId) -> &CommonGroup {
        &self.groups[id.0 as usize]
    }

    /// The number of common groups.
    pub fn group_count(&self) -> usize {
        self.groups.len()
    }

    /// Merges the groups owning any of `segments` (and the segments
    /// themselves) into one common group, preserving the union of their
    /// shared faces; the smallest original edge row leads. Answers the
    /// merged group's id.
    pub fn merge_into_group(&mut self, segments: &[SegmentId]) -> Option<GroupId> {
        if segments.is_empty() {
            return None;
        }
        let mut gids: Vec<GroupId> = Vec::new();
        for &s in segments {
            if let Some(g) = self.group_of(s)
                && !gids.contains(&g)
            {
                gids.push(g);
            }
        }
        let mut merged_tol = 0.0f64;
        let mut members: Vec<SegmentId> = Vec::new();
        let mut faces: Vec<RowId> = Vec::new();
        for &g in &gids {
            let group = &self.groups[g.0 as usize];
            merged_tol = merged_tol.max(group.tolerance);
            for &m in group.members() {
                if !members.contains(&m) {
                    members.push(m);
                }
            }
            for &f in &group.faces {
                if !faces.contains(&f) {
                    faces.push(f);
                }
            }
        }
        for &s in segments {
            if !members.contains(&s) {
                members.push(s);
            }
        }
        let gid = match gids.first() {
            Some(&g) => g,
            None => {
                self.groups.push(CommonGroup::default());
                GroupId((self.groups.len() - 1) as u32)
            }
        };
        for &g in &gids {
            if g != gid {
                self.groups[g.0 as usize].members.clear();
                self.groups[g.0 as usize].faces.clear();
                self.groups[g.0 as usize].tolerance = 0.0;
            }
        }
        members.sort_by_key(|m| (self.segment(*m).original_edge.0, m.0));
        self.segment_group.resize(self.segments.len(), None);
        for &m in &members {
            self.segment_group[m.0 as usize] = Some(gid);
        }
        let group = &mut self.groups[gid.0 as usize];
        group.members = members;
        group.faces = faces;
        group.tolerance = merged_tol;
        Some(gid)
    }

    /// Sets the recomputed group tolerance (the common-block tolerance
    /// the tolerance-event phases compute, §27.5).
    pub fn set_group_tolerance(&mut self, id: GroupId, tolerance: f64) {
        self.groups[id.0 as usize].tolerance = tolerance;
    }

    /// The representative segment of `id`'s group, or `id` itself.
    pub fn real_segment(&self, id: SegmentId) -> SegmentId {
        match self.group_of(id) {
            Some(gid) => self.group(gid).representative().unwrap_or(id),
            None => id,
        }
    }

    /// Whether the segment belongs to a multi-member group.
    pub fn is_in_multi_group(&self, id: SegmentId) -> bool {
        self.group_of(id)
            .is_some_and(|g| self.group(g).members().len() > 1)
    }

    // -- face sides ------------------------------------------------------

    /// The face sides of a face row, initializing the pool slot on first
    /// access: ON members come from the face's own edge rows (endpoint
    /// vertices plus group-resolved segments).
    fn init_sides_slot(&mut self, face: RowId) -> usize {
        if let Some(slot) = self.rows[face.0 as usize].sides_slot {
            return slot;
        }
        let (blocks_on, vertices_on) = self.on_book_of(face);
        let mut sides = FaceSides {
            face: Some(face),
            ..FaceSides::default()
        };
        sides.blocks_on = blocks_on;
        sides.vertices_on = vertices_on;
        let slot = self.sides.len();
        self.sides.push(sides);
        self.rows[face.0 as usize].sides_slot = Some(slot);
        slot
    }

    /// The sides of a face row (`None` until initialized).
    pub fn sides_of(&self, face: RowId) -> Option<&FaceSides> {
        self.rows[face.0 as usize]
            .sides_slot
            .map(|s| &self.sides[s])
    }

    /// The sides of a face row, mutably (initializing first).
    pub fn sides_mut(&mut self, face: RowId) -> &mut FaceSides {
        let slot = self.init_sides_slot(face);
        &mut self.sides[slot]
    }

    /// The face's boundary book straight from its own sub-rows: every
    /// segment of every edge row (endpoint vertices through the
    /// same-surface chain, blocks through their group representatives)
    /// plus the directly listed vertices.
    fn on_book_of(&self, face: RowId) -> (BTreeSet<SegmentId>, BTreeSet<RowId>) {
        let mut blocks = BTreeSet::new();
        let mut vertices = BTreeSet::new();
        for &r in &self.rows[face.0 as usize].sub_rows {
            match self.rows[r.0 as usize].kind {
                RowKind::Edge => {
                    for &sid in self.segments_of(r) {
                        let seg = self.segment(sid);
                        vertices.insert(self.resolve_same_surface(seg.first.vertex));
                        vertices.insert(self.resolve_same_surface(seg.last.vertex));
                        blocks.insert(self.real_segment(sid));
                    }
                }
                RowKind::Vertex => {
                    vertices.insert(self.resolve_same_surface(r));
                }
                _ => {}
            }
        }
        (blocks, vertices)
    }

    /// Releases the pool of every untouched edge: exactly one segment,
    /// no common group, and both endpoints source vertices. The split
    /// pass gave such an edge no image, so later passes must not list
    /// it among the split edges (the reference's release pass ahead of
    /// the boundary-book rebuild).
    pub fn release_segments(&mut self) {
        for i in 0..self.rows.len() {
            if self.rows[i].kind != RowKind::Edge {
                continue;
            }
            let Some(slot) = self.rows[i].segments_slot else {
                continue;
            };
            if self.pools[slot].len() != 1 {
                continue;
            }
            let sid = self.pools[slot][0];
            if self.group_of(sid).is_some() {
                continue;
            }
            let seg = &self.segments[sid.0 as usize];
            let (v1, v2) = seg.indices();
            if !self.is_new_row(v1) && !self.is_new_row(v2) {
                self.pools[slot].clear();
                self.rows[i].segments_slot = None;
            }
        }
    }

    /// Rebuilds every face's boundary book from its own sub-rows and
    /// drops the blocks whose edge row was never attached (the
    /// reference's boundary-book refine; interior and section books
    /// stay untouched).
    pub fn refine_face_on(&mut self) {
        for i in 0..self.rows.len() {
            if self.rows[i].kind != RowKind::Face {
                continue;
            }
            let Some(slot) = self.rows[i].sides_slot else {
                continue;
            };
            let (blocks, vertices) = self.on_book_of(RowId(i as u32));
            let attached: BTreeSet<SegmentId> = blocks
                .into_iter()
                .filter(|&sid| self.segment(sid).has_edge())
                .collect();
            let sides = &mut self.sides[slot];
            sides.blocks_on = attached;
            sides.vertices_on = vertices;
        }
    }

    /// Removes from every face's IN block book the blocks also present
    /// in its ON book (the reference's RefineFaceInfoIn).
    pub fn refine_face_info_in(&mut self) {
        let nb = self.nb_source;
        for i in 0..nb {
            if self.rows[i].kind != RowKind::Face {
                continue;
            }
            let Some(slot) = self.rows[i].sides_slot else {
                continue;
            };
            let sides = &mut self.sides[slot];
            let on: &BTreeSet<SegmentId> = &sides.blocks_on;
            let in_blocks: &mut BTreeSet<SegmentId> = &mut sides.blocks_in;
            if in_blocks.is_empty() || on.is_empty() {
                continue;
            }
            let to_remove: Vec<SegmentId> = in_blocks.intersection(on).copied().collect();
            for sid in to_remove {
                in_blocks.remove(&sid);
            }
        }
    }

    /// The reference's SubShapesOnIn for a face pair: collects both faces'
    /// ON/IN blocks and vertices, their endpoints, and the shared subset.
    pub fn sub_shapes_on_in(&self, f1: RowId, f2: RowId) -> FaceOnInCollections {
        let mut out = FaceOnInCollections::default();
        let add_block = |sid: SegmentId, out: &mut FaceOnInCollections| {
            out.on_in_blocks.insert(sid);
            let seg = self.segment(sid);
            let (v1, v2) = seg.indices();
            out.on_in_vertices.insert(self.resolve_same_surface(v1));
            out.on_in_vertices.insert(self.resolve_same_surface(v2));
        };
        let add_face_blocks = |face: Option<&FaceSides>, out: &mut FaceOnInCollections| {
            if let Some(s) = face {
                for &sid in &s.blocks_on {
                    add_block(sid, out);
                }
                for &sid in &s.blocks_in {
                    add_block(sid, out);
                }
            }
        };
        let s1 = self.sides_of(f1);
        let s2 = self.sides_of(f2);
        add_face_blocks(s1, &mut out);
        add_face_blocks(s2, &mut out);
        if let (Some(a), Some(b)) = (s1, s2) {
            for &sid in a.blocks_on.iter().chain(a.blocks_in.iter()) {
                if b.blocks_on.contains(&sid) || b.blocks_in.contains(&sid) {
                    out.common_blocks.insert(sid);
                    let seg = self.segment(sid);
                    let (v1, v2) = seg.indices();
                    out.common_vertices.insert(self.resolve_same_surface(v1));
                    out.common_vertices.insert(self.resolve_same_surface(v2));
                }
            }
            for &v in a.vertices_on.iter().chain(a.vertices_in.iter()) {
                let v = self.resolve_same_surface(v);
                out.on_in_vertices.insert(v);
                if b.vertices_on.contains(&v) || b.vertices_in.contains(&v) {
                    out.common_vertices.insert(v);
                }
            }
            for &v in b.vertices_on.iter().chain(b.vertices_in.iter()) {
                out.on_in_vertices.insert(self.resolve_same_surface(v));
            }
        }
        out
    }

    /// The reference's SharedEdges: edge rows of face1 (through their
    /// segments' real edges, or the edge row itself when unsegmented)
    /// also used by face2; answers the ordered list with duplicates.
    pub fn shared_edges(&self, f1: RowId, f2: RowId) -> Vec<RowId> {
        let mut first: BTreeSet<RowId> = BTreeSet::new();
        let edge_set = |face: RowId, this: &Self| -> Vec<RowId> {
            let mut out = Vec::new();
            for &r in &this.rows[face.0 as usize].sub_rows {
                if this.rows[r.0 as usize].kind != RowKind::Edge {
                    continue;
                }
                let segs = this.segments_of(r);
                if segs.is_empty() {
                    out.push(r);
                } else {
                    for &sid in segs {
                        let rep = this.real_segment(sid);
                        let seg = this.segment(rep);
                        out.push(seg.edge.unwrap_or(seg.original_edge));
                    }
                }
            }
            out
        };
        for e in edge_set(f1, self) {
            first.insert(e);
        }
        let mut list = Vec::new();
        for e in edge_set(f2, self) {
            if first.contains(&e) {
                list.push(e);
            }
        }
        list
    }

    // -- same-surface chain ---------------------------------------------

    /// Adds a same-surface link `row -> successor`; self links are
    /// rejected. Answers whether the link was added.
    pub fn add_same_surface(&mut self, row: RowId, successor: RowId) -> bool {
        if row == successor {
            return false;
        }
        self.sd[row.0 as usize] = Some(successor.0);
        true
    }

    /// The end of `row`'s same-surface chain, or `None` when the row has
    /// no successor.
    pub fn has_same_surface(&self, row: RowId) -> Option<RowId> {
        let mut cur = self.sd.get(row.0 as usize).copied().flatten();
        let mut end = None;
        let mut guard = 0;
        while let Some(next) = cur {
            end = Some(RowId(next));
            cur = self.sd.get(next as usize).copied().flatten();
            guard += 1;
            if guard > 1000 {
                break;
            }
        }
        end
    }

    /// Resolves the same-surface chain to its end (`row` itself when it
    /// has no successor).
    pub fn resolve_same_surface(&self, row: RowId) -> RowId {
        self.has_same_surface(row).unwrap_or(row)
    }

    /// Rewrites every segment's endpoint and pending-cut vertices through
    /// the same-surface chain (the reference's update-pave-blocks pass
    /// after each phase that can move the chain targets).
    pub fn update_segments_with_sd_vertices(&mut self) {
        let mut updates: Vec<(usize, RowId, RowId, Vec<RowId>)> = Vec::new();
        for (i, seg) in self.segments.iter().enumerate() {
            let v1 = self.resolve_same_surface(seg.first.vertex);
            let v2 = self.resolve_same_surface(seg.last.vertex);
            let extra: Vec<RowId> = seg
                .extra_cuts()
                .iter()
                .map(|c| self.resolve_same_surface(c.vertex))
                .collect();
            let extra_changed = seg
                .extra_cuts()
                .iter()
                .zip(extra.iter())
                .any(|(c, &v)| c.vertex != v);
            if v1 != seg.first.vertex || v2 != seg.last.vertex || extra_changed {
                updates.push((i, v1, v2, extra));
            }
        }
        for (i, v1, v2, extra) in updates {
            let seg = &mut self.segments[i];
            seg.first.vertex = v1;
            seg.last.vertex = v2;
            let cuts = seg.extra_cuts_mut();
            for (cut, v) in cuts.iter_mut().zip(extra) {
                cut.vertex = v;
            }
        }
    }

    // -- contacts --------------------------------------------------------

    /// Registers an interference pair (sorted); answers whether it was
    /// new, marking the participants.
    pub fn add_interference(&mut self, a: RowId, b: RowId) -> bool {
        let key = if a.0 <= b.0 { (a.0, b.0) } else { (b.0, a.0) };
        if self.pair_table.insert(key) {
            self.interfered[a.0 as usize] = true;
            self.interfered[b.0 as usize] = true;
            true
        } else {
            false
        }
    }

    /// Whether the pair already interferes.
    pub fn has_interference(&self, a: RowId, b: RowId) -> bool {
        let key = if a.0 <= b.0 { (a.0, b.0) } else { (b.0, a.0) };
        self.pair_table.contains(&key)
    }

    /// Whether a row participates in any interference.
    pub fn is_interfered(&self, row: RowId) -> bool {
        self.interfered
            .get(row.0 as usize)
            .copied()
            .unwrap_or(false)
    }

    /// Whether a row sits in the tolerance-increased set.
    pub fn is_increased(&self, row: RowId) -> bool {
        self.increased.contains(&row)
    }

    /// Marks a row tolerance-increased (deduplicated).
    pub fn mark_increased(&mut self, row: RowId) {
        if !self.is_increased(row) {
            self.increased.push(row);
        }
    }

    /// Whether a row is exempt from further tolerance growth.
    pub fn avoids_extension(&self, row: RowId) -> bool {
        self.avoid_extension.contains(&row.0)
    }

    /// Marks a row exempt from further tolerance growth.
    pub fn mark_avoid_extension(&mut self, row: RowId) {
        self.avoid_extension.insert(row.0);
    }

    /// The vertex/vertex contacts.
    pub fn contacts_vv(&self) -> &[ContactVv] {
        &self.contact_vv
    }

    /// The vertex/vertex contacts, mutably.
    pub fn contacts_vv_mut(&mut self) -> &mut Vec<ContactVv> {
        &mut self.contact_vv
    }

    /// The vertex/edge contacts.
    pub fn contacts_ve(&self) -> &[ContactVe] {
        &self.contact_ve
    }

    /// The vertex/edge contacts, mutably.
    pub fn contacts_ve_mut(&mut self) -> &mut Vec<ContactVe> {
        &mut self.contact_ve
    }

    /// The vertex/face contacts.
    pub fn contacts_vf(&self) -> &[ContactVf] {
        &self.contact_vf
    }

    /// The vertex/face contacts, mutably.
    pub fn contacts_vf_mut(&mut self) -> &mut Vec<ContactVf> {
        &mut self.contact_vf
    }

    /// The edge/edge contacts.
    pub fn contacts_ee(&self) -> &[ContactEe] {
        &self.contact_ee
    }

    /// The edge/edge contacts, mutably.
    pub fn contacts_ee_mut(&mut self) -> &mut Vec<ContactEe> {
        &mut self.contact_ee
    }

    /// The edge/face contacts.
    pub fn contacts_ef(&self) -> &[ContactEf] {
        &self.contact_ef
    }

    /// The edge/face contacts, mutably.
    pub fn contacts_ef_mut(&mut self) -> &mut Vec<ContactEf> {
        &mut self.contact_ef
    }

    /// The face/face contacts.
    pub fn contacts_ff(&self) -> &[ContactFf] {
        &self.contact_ff
    }

    /// The face/face contacts, mutably.
    pub fn contacts_ff_mut(&mut self) -> &mut Vec<ContactFf> {
        &mut self.contact_ff
    }

    /// The section curves.
    pub fn section_curves(&self) -> &[SectionCurve] {
        &self.section_curves
    }

    /// The section curves, mutably.
    pub fn section_curves_mut(&mut self) -> &mut Vec<SectionCurve> {
        &mut self.section_curves
    }

    /// Releases an edge row's segment pool: the slot is forgotten so the
    /// row reads as unsegmented again (the reference's empty-list
    /// release of untouched edge rows).
    pub fn clear_edge_pool(&mut self, edge: RowId) {
        if let Some(slot) = self.rows[edge.0 as usize].segments_slot.take() {
            self.pools[slot].clear();
        }
    }

    /// Appends a split edge row of a degenerate pole edge: one placeholder
    /// curve (none), the face-parameter range `range` as the edge range,
    /// the end vertices, and the degenerate marker carrying `face`.
    pub fn push_degenerate_split_edge(
        &mut self,
        face: RowId,
        v_start: RowId,
        v_end: RowId,
        range: (f64, f64),
        tolerance: f64,
    ) -> RowId {
        let p_start = self.vertex_point(v_start);
        let mut bounds = Bounds::around_point(p_start, tolerance + 1.0e-7);
        if v_end != v_start {
            bounds.add_point(self.vertex_point(v_end));
        }
        let id = self.push_row(RowKind::Edge, u8::MAX, u32::MAX, bounds, tolerance);
        self.vertex_edges.push(Vec::new());
        let row = &mut self.rows[id.0 as usize];
        row.edge_range = Some(range);
        row.sub_rows = if v_start == v_end {
            vec![v_start]
        } else {
            vec![v_start, v_end]
        };
        row.flag = Some(face);
        id
    }

    // -- pcurves ---------------------------------------------------------

    /// The pcurve of an edge row on a face row, once attached.
    pub fn pcurve_of(&self, edge: RowId, face: RowId) -> Option<&FacePcurve> {
        self.pcurve_index
            .get(&(edge.0, face.0))
            .map(|&i| &self.pcurves[i])
    }

    /// Every attached pcurve, in attachment order.
    pub fn pcurves(&self) -> &[FacePcurve] {
        &self.pcurves
    }

    /// Attaches the pcurve of `edge` on `face`, replacing an earlier one.
    pub fn attach_pcurve(
        &mut self,
        edge: RowId,
        face: RowId,
        curve: Curve2,
        tolerance: f64,
        range: (f64, f64),
    ) {
        let key = (edge.0, face.0);
        let entry = FacePcurve {
            edge,
            face,
            curve,
            twin: None,
            range,
            tolerance,
        };
        match self.pcurve_index.get(&key) {
            Some(&i) => self.pcurves[i] = entry,
            None => {
                self.pcurves.push(entry);
                self.pcurve_index.insert(key, self.pcurves.len() - 1);
            }
        }
    }

    /// Sets the second placement of a closed edge's image.
    pub fn set_pcurve_twin(&mut self, edge: RowId, face: RowId, twin: Curve2) {
        if let Some(&i) = self.pcurve_index.get(&(edge.0, face.0)) {
            self.pcurves[i].twin = Some(twin);
        }
    }

    /// The branch of an edge's image selected by the traversal sense:
    /// when a twin placement exists, the FORWARD use reads the branch on
    /// the high side of the periodic frame and the REVERSED use the low
    /// side (the reference primitive's closed-edge read convention); an
    /// ordinary image serves both senses.
    pub fn pcurve_branch(
        &self,
        edge: RowId,
        face: RowId,
        sense: ocad_topo::Sense,
    ) -> Option<&Curve2> {
        let entry = self.pcurve_of(edge, face)?;
        let Some(twin) = &entry.twin else {
            return Some(&entry.curve);
        };
        let (lo, hi) = (
            entry.range.0.min(entry.range.1),
            entry.range.0.max(entry.range.1),
        );
        let mid = 0.5 * (lo + hi);
        let (Ok(a), Ok(b)) = (entry.curve.value(mid), twin.value(mid)) else {
            return Some(&entry.curve);
        };
        let twin_is_high = if (b.x - a.x).abs() >= (b.y - a.y).abs() {
            b.x >= a.x
        } else {
            b.y >= a.y
        };
        let want_twin = sense.is_forward() == twin_is_high;
        if want_twin {
            Some(twin)
        } else {
            Some(&entry.curve)
        }
    }

    /// The source edge row behind an edge row: the row itself for a
    /// source edge, the original edge recorded by the segment for a
    /// split edge row, and the row itself when no segment points at it.
    pub fn original_edge_of(&self, edge: RowId) -> RowId {
        if !self.is_new_row(edge) {
            return edge;
        }
        self.segments
            .iter()
            .find(|seg| seg.edge == Some(edge))
            .map(|seg| {
                if seg.original_edge == NO_EDGE {
                    edge
                } else {
                    seg.original_edge
                }
            })
            .unwrap_or(edge)
    }

    /// Drops the pcurves of every edge row in `edges`.
    pub fn remove_pcurves_of(&mut self, edges: &BTreeSet<RowId>) {
        if self.pcurves.is_empty() {
            return;
        }
        let mut kept = Vec::with_capacity(self.pcurves.len());
        self.pcurve_index.clear();
        for entry in std::mem::take(&mut self.pcurves) {
            if edges.contains(&entry.edge) {
                continue;
            }
            self.pcurve_index
                .insert((entry.edge.0, entry.face.0), kept.len());
            kept.push(entry);
        }
        self.pcurves = kept;
    }

    // -- new rows --------------------------------------------------------

    /// Appends a new vertex row at `p` with tolerance `tolerance`; the row
    /// lands past [`Self::nb_source`].
    pub fn push_vertex(&mut self, p: Point3<f64>, tolerance: f64) -> RowId {
        let bounds = Bounds::around_point(p, tolerance + 1.0e-7);
        let id = self.push_row(RowKind::Vertex, u8::MAX, u32::MAX, bounds, tolerance);
        self.vertex_edges.push(Vec::new());
        id
    }

    /// Appends a split edge row: the original edge's curve clipped to
    /// `range` with the two endpoint vertices (the reference's split edge
    /// shape). New edge rows keep the vertex-edge map aligned for later
    /// vertex rows.
    pub fn push_split_edge(
        &mut self,
        curve: Curve3,
        range: (f64, f64),
        v_start: RowId,
        v_end: RowId,
        tolerance: f64,
    ) -> Result<RowId, LedgerError> {
        let mut bounds = curve_extent_box(&curve, range)?;
        bounds.set_gap(tolerance + 1.0e-7);
        let id = self.push_row(RowKind::Edge, u8::MAX, u32::MAX, bounds, tolerance);
        self.vertex_edges.push(Vec::new());
        let row = &mut self.rows[id.0 as usize];
        row.curve = Some(curve);
        row.edge_range = Some(range);
        row.sub_rows = if v_start == v_end {
            vec![v_start]
        } else {
            vec![v_start, v_end]
        };
        Ok(id)
    }

    /// Appends a section segment over a new edge row: the edge holds the
    /// clipped curve and its two endpoint vertices; the segment lives in
    /// the arena without an owning pool (the reference's section pave
    /// block has no original edge and no source pool slot).
    pub fn push_section_segment(
        &mut self,
        curve: Curve3,
        range: (f64, f64),
        v_start: RowId,
        v_end: RowId,
        tolerance: f64,
    ) -> Result<(RowId, SegmentId), LedgerError> {
        let edge = self.push_split_edge(curve, range, v_start, v_end, tolerance)?;
        let seg = EdgeSegment::new(
            Some(edge),
            NO_EDGE,
            EdgeCut {
                vertex: v_start,
                parameter: range.0,
            },
            EdgeCut {
                vertex: v_end,
                parameter: range.1,
            },
        );
        let sid = SegmentId(self.segments.len() as u32);
        self.segments.push(seg);
        self.segment_group.resize(self.segments.len(), None);
        Ok((edge, sid))
    }

    /// Grows an edge row's tolerance (only upward) and widens its box
    /// gap. Answers whether the tolerance grew.
    pub fn grow_edge_tolerance(&mut self, row: RowId, new_tolerance: f64) -> bool {
        let Some(r) = self.rows.get_mut(row.0 as usize) else {
            return false;
        };
        let grew = new_tolerance > r.tolerance;
        if grew {
            r.tolerance = new_tolerance;
            r.bounds.set_gap(r.bounds.gap.max(new_tolerance + 1.0e-7));
        }
        grew
    }

    /// Moves a vertex row onto `p` with tolerance `tolerance` (the fused
    /// position of a unified vertex) and rebuilds its bounds. The fused
    /// tolerance replaces the row's own (the bounding vertex of the
    /// component's shapes).
    pub fn set_vertex_point(&mut self, row: RowId, p: Point3<f64>, tolerance: f64) {
        if let Some(r) = self.rows.get_mut(row.0 as usize) {
            r.bounds = Bounds::around_point(p, tolerance + 1.0e-7);
            r.tolerance = tolerance;
        }
    }

    /// Sets an edge row's tolerance to exactly `tolerance` (the section
    /// tolerance reduction pass, §27.5).
    pub fn set_edge_tolerance(&mut self, row: RowId, tolerance: f64) {
        if let Some(r) = self.rows.get_mut(row.0 as usize) {
            r.tolerance = tolerance;
        }
    }

    /// Sets a vertex row's tolerance to exactly `tolerance` and rebuilds
    /// its bounds around the existing point (the section tolerance
    /// reduction pass, §27.5).
    pub fn set_vertex_tolerance(&mut self, row: RowId, tolerance: f64) {
        if let Some(r) = self.rows.get_mut(row.0 as usize) {
            let p = r.bounds.min;
            r.bounds = Bounds::around_point(p, tolerance + 1.0e-7);
            r.tolerance = tolerance;
        }
    }

    /// Grows the tolerance of a vertex row (only upward) and rebuilds its
    /// bounds. Answers whether the row now counts as tolerance-increased
    /// (the repeat-intersection trigger set, §27.5).
    pub fn grow_vertex_tolerance(&mut self, row: RowId, new_tolerance: f64) -> bool {
        let Some(r) = self.rows.get_mut(row.0 as usize) else {
            return false;
        };
        let p = r.bounds.min;
        let grew = new_tolerance > r.tolerance;
        if grew {
            r.tolerance = new_tolerance;
            r.bounds = Bounds::around_point(p, new_tolerance + 1.0e-7);
        }
        grew
    }
}

/// The extent box of a bounded curve on its window: exact for lines
/// (endpoints) and circles (endpoints + arc extremes); sampled for the
/// later carriers (a conservative margin rides on the gap there).
pub(crate) fn curve_extent_box(curve: &Curve3, range: (f64, f64)) -> Result<Bounds, LedgerError> {
    let mut bounds = Bounds::void();
    for t in [range.0, range.1] {
        let p = curve.point(t).map_err(|_| LedgerError::Evaluation)?;
        bounds.add_point(p);
    }
    if matches!(curve, Curve3::Circle(_)) {
        for t in arc_extreme_parameters(curve, range) {
            bounds.add_point(curve.point(t).map_err(|_| LedgerError::Evaluation)?);
        }
        return Ok(bounds);
    }
    if let Curve3::Spline(spline) = curve {
        // The control polygon bounds the curve; a degree-one conversion
        // collapses to its exact endpoint box.
        let mut poles = Bounds::void();
        let (lo, hi) = (range.0.min(range.1), range.0.max(range.1));
        for arc in ocad_geom::ParamCurve3::arcs(spline, (lo, hi)) {
            poles.add_point(arc.low);
            poles.add_point(arc.high);
        }
        if poles.is_void() {
            for c in spline.controls() {
                poles.add_point(Point3::new(c.x, c.y, c.z));
            }
        }
        return Ok(poles);
    }
    if !matches!(curve, Curve3::Line(_)) {
        // Non-analytic carriers: uniform samples plus the half-chord
        // margin of the largest sample gap.
        let mut max_chord = 0.0f64;
        let mut prev = curve.point(range.0).map_err(|_| LedgerError::Evaluation)?;
        for i in 1..=SAMPLE_STEPS {
            let t = crate::projection::parameter_at(range, i, SAMPLE_STEPS);
            let p = curve.point(t).map_err(|_| LedgerError::Evaluation)?;
            bounds.add_point(p);
            max_chord = max_chord.max((p - prev).norm() * 0.5);
            prev = p;
        }
        bounds.set_gap(max_chord);
    }
    Ok(bounds)
}

const SAMPLE_STEPS: usize = 32;

/// The whole turns that bring `angle` into `range`, lowest first. An arc may
/// begin a turn or more away from an angle's principal value.
pub(crate) fn turns_into(angle: f64, range: (f64, f64)) -> impl Iterator<Item = f64> {
    const TURN: f64 = std::f64::consts::TAU;
    let first = ((range.0 - angle) / TURN).floor() as i64;
    let last = ((range.1 - angle) / TURN).ceil() as i64;
    (first..=last)
        .map(|k| k as f64 * TURN)
        .filter(move |turn| (range.0..=range.1).contains(&(angle + turn)))
}

/// The parameters inside `range` where a circular arc reaches the world
/// coordinate extremes: per world axis, the angles where the in-plane
/// projection of the axis peaks (each tested across the wrap).
fn arc_extreme_parameters(curve: &Curve3, range: (f64, f64)) -> Vec<f64> {
    let Curve3::Circle(c) = curve else {
        return Vec::new();
    };
    let x = c.x_dir();
    let y = c.y_dir();
    let mut out = Vec::new();
    for axis in [
        nalgebra::Vector3::new(1.0, 0.0, 0.0),
        nalgebra::Vector3::new(0.0, 1.0, 0.0),
        nalgebra::Vector3::new(0.0, 0.0, 1.0),
    ] {
        let (xa, ya) = (x.dot(&axis), y.dot(&axis));
        if xa.hypot(ya) < 1e-12 {
            continue;
        }
        let base = ya.atan2(xa);
        for k in 0..2u32 {
            let t = base + k as f64 * std::f64::consts::PI;
            out.extend(turns_into(t, range).map(|turn| t + turn));
        }
    }
    out.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    out.dedup_by(|a, b| (*a - *b).abs() < 1e-12);
    out
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use ocad_build::BodyBuilder;
    use ocad_geom::{Circle3, Line3, Plane};
    use ocad_math::Tolerances;
    use ocad_topo::{EdgeUse, FaceUse, Loop, Sense};

    const ORIGIN: Point3<f64> = Point3::new(0.0, 0.0, 0.0);
    const TOL: Tolerances = Tolerances::spike();

    fn x(v: f64) -> nalgebra::Vector3<f64> {
        nalgebra::Vector3::new(v, 0.0, 0.0)
    }
    fn y(v: f64) -> nalgebra::Vector3<f64> {
        nalgebra::Vector3::new(0.0, v, 0.0)
    }
    fn z(v: f64) -> nalgebra::Vector3<f64> {
        nalgebra::Vector3::new(0.0, 0.0, v)
    }

    /// A unit cube solid (8V/12E/6F/1 shell/1 solid) built like the draw
    /// fixture primitives.
    fn box_body(lo: [f64; 3], hi: [f64; 3]) -> Body {
        let mut b = BodyBuilder::new();
        let pts = [
            [lo[0], lo[1], lo[2]],
            [hi[0], lo[1], lo[2]],
            [hi[0], hi[1], lo[2]],
            [lo[0], hi[1], lo[2]],
            [lo[0], lo[1], hi[2]],
            [hi[0], lo[1], hi[2]],
            [hi[0], hi[1], hi[2]],
            [lo[0], hi[1], hi[2]],
        ];
        let v: Vec<_> = pts.map(|p| b.add_vertex(Point3::from(p))).to_vec();
        // The 12 cube edges, built once and shared by the adjacent faces.
        let mut edge_of = |a: usize, c: usize| -> ocad_topo::EdgeId {
            let curve = Curve3::Line(
                Line3::try_new(
                    Point3::from(pts[a]),
                    Point3::from(pts[c]) - Point3::from(pts[a]),
                )
                .unwrap(),
            );
            b.add_edge(curve, (0.0, 1.0), v[a], v[c], &TOL).unwrap()
        };
        let (e01, e12, e23, e30) = (edge_of(0, 1), edge_of(1, 2), edge_of(2, 3), edge_of(3, 0));
        let (e45, e56, e67, e74) = (edge_of(4, 5), edge_of(5, 6), edge_of(6, 7), edge_of(7, 4));
        let (e15, e26, e37, e04) = (edge_of(1, 5), edge_of(2, 6), edge_of(3, 7), edge_of(0, 4));
        let use_of = |e: ocad_topo::EdgeId, sense: Sense| EdgeUse { edge: e, sense };
        let bottom = [
            use_of(e01, Sense::Forward),
            use_of(e12, Sense::Forward),
            use_of(e23, Sense::Forward),
            use_of(e30, Sense::Forward),
        ];
        let top = [
            use_of(e45, Sense::Forward),
            use_of(e56, Sense::Forward),
            use_of(e67, Sense::Forward),
            use_of(e74, Sense::Forward),
        ];
        let side0 = [
            use_of(e01, Sense::Forward),
            use_of(e15, Sense::Forward),
            use_of(e45, Sense::Reversed),
            use_of(e04, Sense::Reversed),
        ];
        let side1 = [
            use_of(e12, Sense::Forward),
            use_of(e26, Sense::Forward),
            use_of(e56, Sense::Reversed),
            use_of(e15, Sense::Reversed),
        ];
        let side2 = [
            use_of(e23, Sense::Forward),
            use_of(e37, Sense::Forward),
            use_of(e67, Sense::Reversed),
            use_of(e26, Sense::Reversed),
        ];
        let side3 = [
            use_of(e30, Sense::Forward),
            use_of(e04, Sense::Forward),
            use_of(e74, Sense::Reversed),
            use_of(e37, Sense::Reversed),
        ];
        let mut face = |plane: Plane, uses: [EdgeUse; 4]| -> ocad_topo::FaceId {
            b.add_face(
                ocad_brep::Surface::Plane(plane),
                true,
                vec![Loop {
                    uses: uses.into_iter().collect(),
                }],
                &TOL,
            )
            .unwrap()
        };
        let f_bottom = face(
            Plane::try_new(Point3::from(lo), x(1.0), y(1.0)).unwrap(),
            bottom,
        );
        let f_top = face(
            Plane::try_new(Point3::from([lo[0], lo[1], hi[2]]), x(1.0), y(1.0)).unwrap(),
            top,
        );
        let f0 = face(
            Plane::try_new(Point3::from(lo), y(1.0), z(1.0)).unwrap(),
            side0,
        );
        let f1 = face(
            Plane::try_new(Point3::from([hi[0], lo[1], lo[2]]), y(1.0), z(1.0)).unwrap(),
            side1,
        );
        let f2 = face(
            Plane::try_new(Point3::from([hi[0], hi[1], lo[2]]), x(-1.0), z(1.0)).unwrap(),
            side2,
        );
        let f3 = face(
            Plane::try_new(Point3::from(lo), y(1.0), z(1.0)).unwrap(),
            side3,
        );
        let shell = b
            .add_shell(
                [f_bottom, f_top, f0, f1, f2, f3]
                    .map(|f| FaceUse {
                        face: f,
                        sense: Sense::Forward,
                    })
                    .into_iter()
                    .collect(),
                &TOL,
            )
            .unwrap();
        b.add_solid(shell).unwrap();
        b.build()
    }

    /// A single-face body whose only edge is closed (one vertex, full
    /// circle range): the closed-edge cut convention fixture.
    fn disc_with_closed_rim() -> Body {
        let mut b = BodyBuilder::new();
        let v = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let rim = Circle3::try_new(ORIGIN, x(1.0), y(1.0), 1.0).unwrap();
        let e = b
            .add_edge(
                Curve3::Circle(rim),
                (0.0, std::f64::consts::TAU),
                v,
                v,
                &TOL,
            )
            .unwrap();
        let f = b
            .add_face(
                ocad_brep::Surface::Plane(Plane::try_new(ORIGIN, x(1.0), y(1.0)).unwrap()),
                true,
                vec![Loop {
                    uses: vec![EdgeUse {
                        edge: e,
                        sense: Sense::Forward,
                    }],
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

    fn load_two(a: &Body, b: &Body) -> SplitTable {
        SplitTable::load(
            a,
            b,
            SplitTolerance {
                vertex: 1.0e-9,
                fuzzy: 0.0,
            },
        )
        .unwrap()
    }

    #[test]
    fn box_loads_rows_ranges_and_ranks() {
        let a = box_body([0.0; 3], [1.0, 1.0, 1.0]);
        let b = box_body([2.0, 0.0, 0.0], [3.0, 1.0, 1.0]);
        let table = load_two(&a, &b);
        // 8+12+6+1+1 = 28 rows per operand.
        assert_eq!(table.nb_source(), 56);
        assert_eq!(table.nb_rows(), 56);
        let counts = |t: &SplitTable, from: usize, to: usize| {
            (from..to)
                .map(|i| t.row(RowId(i as u32)).kind)
                .collect::<Vec<_>>()
        };
        let kinds = counts(&table, 0, 28);
        assert_eq!(kinds.iter().filter(|k| **k == RowKind::Vertex).count(), 8);
        assert_eq!(kinds.iter().filter(|k| **k == RowKind::Edge).count(), 12);
        assert_eq!(kinds.iter().filter(|k| **k == RowKind::Face).count(), 6);
        assert_eq!(kinds.iter().filter(|k| **k == RowKind::Shell).count(), 1);
        assert_eq!(kinds.iter().filter(|k| **k == RowKind::Solid).count(), 1);
        // Ranges partition the rows; rank answers per operand.
        assert_eq!(table.rank(RowId(0)), Some(0));
        assert_eq!(table.rank(RowId(27)), Some(0));
        assert_eq!(table.rank(RowId(28)), Some(1));
        assert_eq!(table.rank(RowId(55)), Some(1));
        // A face row's flattened sub-rows carry its 4 edges and 4 vertices.
        let f0 = table.face_row(0, ocad_topo::FaceId(0));
        assert_eq!(table.row(f0).sub_rows.len(), 8);
        // Vertex-to-edge map: a cube corner carries 3 edges.
        let v0 = table.vertex_row(0, ocad_topo::VertexId(0));
        assert_eq!(table.edges_of_vertex(v0).len(), 3);
    }

    #[test]
    fn segments_initialize_with_endpoint_and_closed_edge_cuts() {
        let a = box_body([0.0; 3], [1.0, 1.0, 1.0]);
        let b = box_body([2.0, 0.0, 0.0], [3.0, 1.0, 1.0]);
        let mut table = load_two(&a, &b);
        let e0 = table.edge_row(0, ocad_topo::EdgeId(0));
        table.init_segments(e0);
        let segs = table.segments_of(e0).to_vec();
        assert_eq!(segs.len(), 1);
        let seg = table.segment(segs[0]);
        assert_eq!(seg.range(), (0.0, 1.0));
        assert!(seg.has_edge());
        // Closed edge: one vertex row carrying both cuts.
        let disc = disc_with_closed_rim();
        let c = box_body([0.0; 3], [1.0, 1.0, 1.0]);
        let mut t2 = load_two(&disc, &c);
        let rim = t2.edge_row(0, ocad_topo::EdgeId(0));
        assert_eq!(
            t2.row(rim).sub_rows.len(),
            1,
            "closed edge registers one vertex"
        );
        t2.init_segments(rim);
        let cuts = t2.paves_of(rim);
        assert_eq!(cuts.len(), 2);
        assert_eq!(cuts[0].vertex, cuts[1].vertex);
        assert!((cuts[0].parameter - 0.0).abs() < 1e-12);
        assert!((cuts[1].parameter - std::f64::consts::TAU).abs() < 1e-12);
    }

    #[test]
    fn segment_update_splits_at_interior_cuts_in_order() {
        let v0 = RowId(0);
        let v1 = RowId(1);
        let vm = RowId(2);
        let mut seg = EdgeSegment::new(
            Some(RowId(3)),
            RowId(3),
            EdgeCut {
                vertex: v0,
                parameter: 0.0,
            },
            EdgeCut {
                vertex: v1,
                parameter: 10.0,
            },
        );
        // The fence drops a duplicate vertex row.
        assert!(seg.append_extra_cut(EdgeCut {
            vertex: vm,
            parameter: 7.0
        }));
        assert!(!seg.append_extra_cut(EdgeCut {
            vertex: vm,
            parameter: 7.5
        }));
        assert!(seg.append_extra_cut(EdgeCut {
            vertex: v0,
            parameter: 3.0
        }));
        let mut arena: Vec<EdgeSegment> = Vec::new();
        // Reference flag=false semantics: consecutive interior cuts only —
        // the end pieces stay with the original segment and their disposal
        // is the caller's decision.
        let made = seg.update(&mut arena, false);
        assert_eq!(made.len(), 1);
        assert_eq!(arena[0].range(), (3.0, 7.0));
        assert!(!arena[0].has_edge(), "sub-segments carry no edge yet");
        assert_eq!(arena[0].original_edge, RowId(3));
        assert!(!seg.is_to_update());
        // with_ends covers the full range: the endpoints join the sort.
        let mut seg_full = EdgeSegment::new(
            Some(RowId(3)),
            RowId(3),
            EdgeCut {
                vertex: v0,
                parameter: 0.0,
            },
            EdgeCut {
                vertex: v1,
                parameter: 10.0,
            },
        );
        seg_full.append_extra_cut(EdgeCut {
            vertex: vm,
            parameter: 7.0,
        });
        seg_full.append_extra_cut(EdgeCut {
            vertex: v0,
            parameter: 3.0,
        });
        let mut arena2: Vec<EdgeSegment> = Vec::new();
        let made2 = seg_full.update(&mut arena2, true);
        assert_eq!(made2.len(), 3);
        assert_eq!(arena2[0].range(), (0.0, 3.0));
        assert_eq!(arena2[1].range(), (3.0, 7.0));
        assert_eq!(arena2[2].range(), (7.0, 10.0));
        // contains_parameter answers the vertex row of a pending cut.
        let mut seg2 = EdgeSegment::new(
            None,
            RowId(0),
            EdgeCut {
                vertex: v0,
                parameter: 0.0,
            },
            EdgeCut {
                vertex: v1,
                parameter: 1.0,
            },
        );
        seg2.append_extra_cut(EdgeCut {
            vertex: vm,
            parameter: 0.5,
        });
        assert!(seg2.contains_parameter(vm, 0.505, 0.01));
        assert!(!seg2.contains_parameter(v1, 0.505, 0.01));
    }

    #[test]
    fn same_surface_chain_resolves_and_rejects_self_links() {
        let a = box_body([0.0; 3], [1.0, 1.0, 1.0]);
        let b = box_body([2.0, 0.0, 0.0], [3.0, 1.0, 1.0]);
        let mut table = load_two(&a, &b);
        let f0 = table.face_row(0, ocad_topo::FaceId(0));
        assert!(!table.add_same_surface(f0, f0), "self link rejected");
        let nv = table.push_vertex(ORIGIN, 1.0e-9);
        assert!(table.add_same_surface(f0, nv));
        let nv2 = table.push_vertex(ORIGIN, 1.0e-9);
        assert!(table.add_same_surface(nv, nv2));
        assert_eq!(table.resolve_same_surface(f0), nv2);
        assert_eq!(table.resolve_same_surface(nv2), nv2);
        assert_eq!(table.has_same_surface(nv2), None);
        assert!(!table.is_new_row(f0));
        assert!(table.is_new_row(nv));
    }

    #[test]
    fn interference_pairs_dedup_and_mark_participants() {
        let a = box_body([0.0; 3], [1.0, 1.0, 1.0]);
        let b = box_body([2.0, 0.0, 0.0], [3.0, 1.0, 1.0]);
        let mut table = load_two(&a, &b);
        let e0 = table.edge_row(0, ocad_topo::EdgeId(0));
        let e1 = table.edge_row(1, ocad_topo::EdgeId(0));
        assert!(table.add_interference(e0, e1));
        assert!(!table.add_interference(e1, e0), "sorted pair dedup");
        assert!(table.has_interference(e0, e1));
        assert!(table.is_interfered(e0));
        assert!(table.is_interfered(e1));
        assert!(!table.is_interfered(RowId(5)));
    }

    #[test]
    fn groups_keep_the_smallest_original_edge_first() {
        let a = box_body([0.0; 3], [1.0, 1.0, 1.0]);
        let b = box_body([2.0, 0.0, 0.0], [3.0, 1.0, 1.0]);
        let mut table = load_two(&a, &b);
        let e_a = table.edge_row(0, ocad_topo::EdgeId(0));
        let e_b = table.edge_row(1, ocad_topo::EdgeId(0));
        table.init_segments(e_a);
        table.init_segments(e_b);
        let sa = table.segments_of(e_a)[0];
        let sb = table.segments_of(e_b)[0];
        let gid = table.add_group_member(None, sa);
        let gid2 = table.add_group_member(Some(gid), sb);
        assert_eq!(gid, gid2);
        let members = table.group(gid).members().to_vec();
        assert_eq!(members.len(), 2);
        assert_eq!(
            table.real_segment(sb),
            members[0],
            "smaller original edge row leads"
        );
        assert!(table.is_in_multi_group(sa));
        assert_eq!(table.group_of(members[1]), Some(gid));
    }

    #[test]
    fn refine_face_info_in_drops_on_blocks_and_helpers_collect_face_books() {
        let a = box_body([0.0; 3], [1.0, 1.0, 1.0]);
        let b = box_body([2.0, 0.0, 0.0], [3.0, 1.0, 1.0]);
        let mut table = load_two(&a, &b);
        let faces: Vec<RowId> = (0..table.nb_source())
            .map(|i| RowId(i as u32))
            .filter(|&r| table.row(r).kind == RowKind::Face && table.row(r).operand == 0)
            .collect();
        let f1 = faces[0];
        let edges1: Vec<RowId> = table
            .row(f1)
            .sub_rows
            .iter()
            .copied()
            .filter(|&r| table.row(r).kind == RowKind::Edge)
            .collect();
        let e1 = edges1[0];
        table.init_segments(e1);
        let s1 = table.segments_of(e1)[0];
        let (v1, v2) = table.segment(s1).indices();
        {
            let sides = table.sides_mut(f1);
            sides.blocks_in.insert(s1);
            sides.blocks_on.insert(s1);
            sides.blocks_sc.insert(s1);
            sides.vertices_in.insert(v1);
            sides.vertices_on.insert(v2);
        }
        table.refine_face_info_in();
        let sides = table.sides_of(f1).unwrap();
        assert!(!sides.blocks_in.contains(&s1), "ON block leaves IN");
        assert!(sides.blocks_on.contains(&s1));
        assert!(sides.blocks_sc.contains(&s1), "SC survives");
        assert!(sides.vertices_in.contains(&v1));

        // Shared edge between two adjacent faces of the box.
        let shared_pair = faces.iter().find_map(|&f| {
            if f == f1 {
                return None;
            }
            let shared = table
                .row(f)
                .sub_rows
                .iter()
                .copied()
                .find(|&r| table.row(r).kind == RowKind::Edge && edges1.contains(&r));
            shared.map(|e| (f, e))
        });
        let (f3, e3) = shared_pair.expect("two adjacent box faces share an edge");
        let shared = table.shared_edges(f1, f3);
        assert!(shared.contains(&e3));

        // SubShapesOnIn unions and intersections.
        table.init_segments(e3);
        let s3 = table.segments_of(e3)[0];
        let (w1, w2) = table.segment(s3).indices();
        {
            let sides = table.sides_mut(f3);
            sides.blocks_in.insert(s3);
            sides.vertices_in.insert(w1);
            sides.vertices_on.insert(w2);
        }
        let coll = table.sub_shapes_on_in(f1, f3);
        assert!(coll.on_in_blocks.contains(&s1) && coll.on_in_blocks.contains(&s3));
        assert!(coll.on_in_vertices.contains(&v1) && coll.on_in_vertices.contains(&w1));
        assert!(coll.common_vertices.contains(&v1) || coll.common_vertices.contains(&v2));
    }

    #[test]
    fn face_sides_collect_boundary_members_and_clear_keeps_sc() {
        let a = box_body([0.0; 3], [1.0, 1.0, 1.0]);
        let b = box_body([2.0, 0.0, 0.0], [3.0, 1.0, 1.0]);
        let mut table = load_two(&a, &b);
        let f0 = table.face_row(0, ocad_topo::FaceId(0));
        let edge_rows = table.row(f0).sub_rows.clone();
        for erow in &edge_rows {
            if table.row(*erow).kind == RowKind::Edge {
                table.init_segments(*erow);
            }
        }
        table.init_sides_slot(f0);
        let sides = table.sides_of(f0).expect("initialized");
        assert_eq!(
            sides.blocks_on.len(),
            4,
            "the face's own four boundary segments"
        );
        assert_eq!(sides.vertices_on.len(), 4);
        assert!(sides.blocks_sc.is_empty());
    }
}
