//! ISO 10303-21 writer for bodies (the WP1.7 STEP export slice).
//!
//! The writer emits AP203, AP214 (default) or AP242 files for [`Body`]
//! values in kernel units (millimetres, radians), with analytic and B-spline
//! surfaces and curves, solids (including void shells) and sheet shell
//! models, a complete product structure and deterministic entity order.
//! Geometry outside the kernel's STEP subset is refused with a typed error
//! instead of being approximated.
//!
//! The entity shapes mirror the reader's accepted layouts: simple and
//! complex B-spline records, `SURFACE_CURVE`-free edge curves, vertex
//! loops for degenerated pole edges, oriented shell wrappers for reversed
//! shells, and the presentation chain for item colours.
//!
//! Assembly trees share a child product whose [`StepProduct::share_key`]
//! was already written: it keeps one product chain and shape representation,
//! and every occurrence adds only its own usage record, placement shape,
//! frame transform and context-dependent relationship. Occurrence usage
//! records get unique sequential id strings.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

use nalgebra::{Point2, Point3, Vector2, Vector3, Vector4};
use ocad_brep::{Body, Curve3, Surface};
use ocad_geom::Curve2;
use ocad_math::Rigid3;
use ocad_tess::{TessellationParams, tessellate_body};
use ocad_topo::{EdgeId, FaceId, ShellId, SolidId, VertexId};

use crate::geom::trimmed_axis_flip;

/// The STEP application protocol the writer targets.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum StepSchema {
    /// AP203 (`CONFIG_CONTROL_DESIGN`).
    Ap203,
    /// AP214 (`AUTOMOTIVE_DESIGN`), the default.
    #[default]
    Ap214,
    /// AP242 (`AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF`).
    Ap242,
}

impl StepSchema {
    /// The `FILE_SCHEMA` identifier.
    pub const fn identifier(self) -> &'static str {
        match self {
            Self::Ap203 => "CONFIG_CONTROL_DESIGN",
            Self::Ap214 => "AUTOMOTIVE_DESIGN",
            Self::Ap242 => "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF",
        }
    }

    /// The `APPLICATION_CONTEXT` description.
    pub const fn application_context(self) -> &'static str {
        match self {
            Self::Ap203 => "configuration controlled 3d designs of mechanical parts and assemblies",
            Self::Ap214 => "core data for automotive mechanical design processes",
            Self::Ap242 => "managed model based 3d engineering",
        }
    }

    /// The `APPLICATION_PROTOCOL_DEFINITION` protocol name.
    pub const fn protocol(self) -> &'static str {
        match self {
            Self::Ap203 => "config_control_design",
            Self::Ap214 => "automotive_design",
            Self::Ap242 => "ap242_managed_model_based_3d_engineering",
        }
    }

    /// The protocol publication year.
    pub const fn protocol_year(self) -> u64 {
        match self {
            Self::Ap203 => 1994,
            Self::Ap214 => 2000,
            Self::Ap242 => 2014,
        }
    }
}

/// The linear unit the written file measures in. Kernel values are
/// millimetres; the writer divides every length by [`Self::mm_per_unit`]
/// and describes the unit in the representation context (SI prefixes for
/// metric units, a conversion-based unit over the millimetre for INCH and
/// FOOT).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum StepLengthUnit {
    /// Millimetre (the kernel unit; values pass through unchanged).
    #[default]
    Millimetre,
    /// Centimetre.
    Centimetre,
    /// Metre.
    Metre,
    /// Inch (25.4 mm).
    Inch,
    /// Foot (304.8 mm).
    Foot,
}

impl StepLengthUnit {
    /// Millimetres per one file unit.
    pub const fn mm_per_unit(self) -> f64 {
        match self {
            Self::Millimetre => 1.0,
            Self::Centimetre => 10.0,
            Self::Metre => 1000.0,
            Self::Inch => 25.4,
            Self::Foot => 304.8,
        }
    }

    /// The `CONVERSION_BASED_UNIT` name; empty for the SI forms.
    pub const fn conversion_name(self) -> &'static str {
        match self {
            Self::Inch => "INCH",
            Self::Foot => "FOOT",
            _ => "",
        }
    }
}

/// Write options for a STEP file.
#[derive(Debug, Clone, PartialEq)]
pub struct StepWriteOptions {
    /// Target application protocol.
    pub schema: StepSchema,
    /// `PRODUCT` name.
    pub product_name: String,
    /// `FILE_NAME` name.
    pub file_name: String,
    /// Fixed `FILE_NAME` timestamp (deterministic output).
    pub timestamp: String,
    /// `FILE_NAME` author.
    pub author: String,
    /// `FILE_NAME` organization.
    pub organization: String,
    /// The linear unit the file measures in (kernel values are always
    /// millimetres).
    pub length_unit: StepLengthUnit,
    /// Optional custom millimetres per file unit overriding `length_unit`
    /// when rewriting a source document whose unit is outside the standard
    /// variants.
    pub custom_length_scale_mm: Option<f64>,
    /// Emit bodies as native tessellated representations (`TESSELLATED_SOLID`
    /// or `TESSELLATED_SHELL` with `TRIANGULATED_FACE` and `COORDINATES_LIST`)
    /// instead of B-rep geometry.
    pub tessellated: bool,
    /// Rewrite identical raw entity bodies to the lowest-id representative
    /// before writing preserved documents. Off by default so lossless raw
    /// round trips keep duplicate source entities unchanged.
    pub deduplicate_entities: bool,
    /// Linear deflection in millimetres for tessellated export.
    pub tessellation_linear_mm: f64,
    /// Angular deflection in radians for tessellated export.
    pub tessellation_angular_rad: f64,
}

impl Default for StepWriteOptions {
    fn default() -> Self {
        Self {
            schema: StepSchema::Ap214,
            product_name: "part".to_string(),
            file_name: "part.stp".to_string(),
            timestamp: "1970-01-01T00:00:00".to_string(),
            author: String::new(),
            organization: String::new(),
            length_unit: StepLengthUnit::Millimetre,
            custom_length_scale_mm: None,
            tessellated: false,
            deduplicate_entities: false,
            tessellation_linear_mm: 0.1,
            tessellation_angular_rad: 0.5,
        }
    }
}

impl StepWriteOptions {
    /// Millimetres per file length unit, using the custom scale override when
    /// present.
    pub fn mm_per_unit(&self) -> f64 {
        self.custom_length_scale_mm
            .unwrap_or_else(|| self.length_unit.mm_per_unit())
    }
}

/// One body with its export name and optional appearance.
#[derive(Debug, Clone)]
pub struct StepPart {
    /// Body to export.
    pub body: Body,
    /// Name written on the body's B-rep item.
    pub name: String,
    /// Optional RGB fill colour (components in `0..=1`).
    pub colour: Option<[f64; 3]>,
    /// Optional transparency in `0..=1` (0 opaque, 1 invisible); requires
    /// `colour` and is written as a surface rendering property.
    pub transparency: Option<f64>,
    /// Optional names for the body's topology entities.
    pub labels: crate::source::BodyLabels,
    /// Optional named topology groups with description/tag payloads.
    pub groups: Vec<crate::source::BodyGroup>,
    /// Optional STEP provenance of the body topology; semantic writers use
    /// it to rewrite original entity references to the emitted topology.
    pub source: Option<crate::source::BodySource>,
    /// Per-face fill colours keyed by kernel face index.
    pub face_colours: BTreeMap<u32, [f64; 3]>,
    /// Kernel face indices hidden in the exported file.
    pub hidden_faces: BTreeSet<u32>,
    /// Per-edge fill (curve) colours keyed by kernel edge index.
    pub edge_colours: BTreeMap<u32, [f64; 3]>,
    /// Kernel edge indices hidden in the exported file.
    pub hidden_edges: BTreeSet<u32>,
    /// When true the part's styled items are listed in INVISIBILITY.
    pub hidden: bool,
}

impl<'a> From<&'a Body> for StepPart {
    fn from(body: &'a Body) -> Self {
        Self {
            body: body.clone(),
            name: String::new(),
            colour: None,
            transparency: None,
            labels: crate::source::BodyLabels::default(),
            groups: Vec::new(),
            source: None,
            face_colours: BTreeMap::new(),
            hidden_faces: BTreeSet::new(),
            edge_colours: BTreeMap::new(),
            hidden_edges: BTreeSet::new(),
            hidden: false,
        }
    }
}

impl StepPart {
    /// Attaches topology names resolved from a source file.
    pub fn with_labels(mut self, labels: crate::source::BodyLabels) -> Self {
        self.labels = labels;
        self
    }

    /// Attaches named topology groups to this part.
    pub fn with_groups(mut self, groups: Vec<crate::source::BodyGroup>) -> Self {
        self.groups = groups;
        self
    }

    /// Attaches the source STEP provenance of the body topology.
    pub fn with_source(mut self, source: crate::source::BodySource) -> Self {
        self.source = Some(source);
        self
    }

    /// Attaches a per-face fill colour keyed by kernel face index.
    pub fn with_face_colour(mut self, face: u32, colour: [f64; 3]) -> Self {
        self.face_colours.insert(face, colour);
        self
    }

    /// Marks one kernel face hidden in the exported file.
    pub fn with_hidden_face(mut self, face: u32) -> Self {
        self.hidden_faces.insert(face);
        self
    }

    /// Attaches a per-edge curve colour keyed by kernel edge index.
    pub fn with_edge_colour(mut self, edge: u32, colour: [f64; 3]) -> Self {
        self.edge_colours.insert(edge, colour);
        self
    }

    /// Marks one kernel edge hidden in the exported file.
    pub fn with_hidden_edge(mut self, edge: u32) -> Self {
        self.hidden_edges.insert(edge);
        self
    }

    /// Attaches a part-level RGB fill colour.
    pub fn with_colour(mut self, colour: [f64; 3]) -> Self {
        self.colour = Some(colour);
        self
    }

    /// Hides or shows the whole exported part.
    pub fn with_hidden(mut self, hidden: bool) -> Self {
        self.hidden = hidden;
        self
    }
}

/// STEP entity ids allocated for one written part body, in kernel topology
/// id order. This is the reverse of [`crate::source::BodySource`]: it lets
/// callers rewrite references (PMI anchors, groups, external links) to the
/// geometry a write just emitted.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct WrittenTopology {
    /// Representation items written for the body (solid or shell model).
    pub items: Vec<u64>,
    /// `VERTEX_POINT` id per `VertexId`.
    pub vertices: Vec<u64>,
    /// `EDGE_CURVE` id per `EdgeId` (`None` for a degenerated edge).
    pub edges: Vec<Option<u64>>,
    /// `ADVANCED_FACE` id per `FaceId`.
    pub faces: Vec<u64>,
    /// Shell entity id per `ShellId` (or its oriented wrapper).
    pub shells: Vec<u64>,
    /// Solid item id per `SolidId`.
    pub solids: Vec<u64>,
    /// Written surface entity id per face, when the body has faces.
    pub face_surfaces: Vec<Option<u64>>,
    /// Written cartesian point entity id per vertex.
    pub vertex_points: Vec<Option<u64>>,
    /// Written base curve entity id per edge.
    pub edge_curves: Vec<Option<u64>>,
    /// Original body provenance when the part carried one.
    pub source: Option<crate::source::BodySource>,
}

impl WrittenTopology {
    /// Written STEP entity id of a kernel topology entity.
    pub fn step_id(&self, entity: crate::source::SourceTopology) -> Option<u64> {
        use crate::source::SourceTopology;
        let slot = |values: &[u64], index: u32| values.get(index as usize).copied();
        match entity {
            SourceTopology::Vertex(id) => slot(&self.vertices, id.0),
            SourceTopology::Edge(id) => self.edges.get(id.0 as usize).copied().flatten(),
            SourceTopology::Face(id) => slot(&self.faces, id.0),
            SourceTopology::Shell(id) => slot(&self.shells, id.0),
            SourceTopology::Solid(id) => slot(&self.solids, id.0),
        }
    }
}

/// A written STEP document together with the topology id maps of its body
/// parts.
#[derive(Debug, Clone)]
pub struct WrittenStep {
    /// Complete Part 21 file text.
    pub text: String,
    /// Written topology maps in part write order.
    pub bodies: Vec<WrittenTopology>,
    /// Every emitted DATA entity body keyed by its written id.
    pub entities: std::collections::BTreeMap<u64, String>,
    /// Written root product definition id.
    pub root_definition: u64,
    /// Written root product-definition shape id.
    pub root_definition_shape: u64,
    /// Source product-definition/share key -> written product-definition
    /// shape id.
    pub product_shapes: std::collections::BTreeMap<u64, u64>,
    /// Source product-definition/share key -> written shape representation id.
    pub product_representations: std::collections::BTreeMap<u64, u64>,
    /// Source occurrence id -> written occurrence product-definition shape id.
    pub occurrence_shapes: std::collections::BTreeMap<u64, u64>,
}

/// One assembly node: a named product, its own geometry, and the children
/// placed inside it.
#[derive(Debug, Clone)]
pub struct StepProduct {
    /// Product name.
    pub name: String,
    /// Identity of this node across the tree: nodes with equal keys share
    /// one written product chain and shape representation, and every
    /// occurrence of them only adds its placement records. `None` keeps
    /// nodes unshared (each occurrence writes its own geometry).
    pub share_key: Option<u64>,
    /// Geometry carried directly by this product (empty for pure assemblies).
    pub parts: Vec<StepPart>,
    /// Children placed in this product's frame, in occurrence order.
    pub children: Vec<StepOccurrence>,
}

impl StepProduct {
    /// A single product holding `parts` with no children and no share key.
    pub fn from_parts(name: impl Into<String>, parts: Vec<StepPart>) -> Self {
        Self {
            name: name.into(),
            share_key: None,
            parts,
            children: Vec::new(),
        }
    }
}

/// One child occurrence: a child product and the similarity transform that
/// maps its frame into the parent product's frame.
#[derive(Debug, Clone)]
pub struct StepOccurrence {
    /// The child product.
    pub child: StepProduct,
    /// Child-local frame to parent-frame rigid part (rotation and
    /// translation), applied after the positive uniform scale.
    pub transform: Rigid3,
    /// Positive uniform scale applied before `transform`.
    pub scale: f64,
    /// Occurrence label written as the usage occurrence's name; an empty
    /// label falls back to the child product's name.
    pub name: String,
    /// Source occurrence id carried through a rebuild so written occurrence
    /// shapes can be mapped back to their source entities.
    pub source_id: Option<u64>,
    /// Optional RGB fill colour for the occurrence's placed geometry.
    pub colour: Option<[f64; 3]>,
    /// Per-face fill colours keyed by `(child body index, face index)`.
    pub face_colours: BTreeMap<(u32, u32), [f64; 3]>,
    /// Child faces hidden in this occurrence `(body index, face index)`.
    pub hidden_faces: BTreeSet<(u32, u32)>,
    /// Per-edge curve colours keyed by `(child body index, edge index)`.
    pub edge_colours: BTreeMap<(u32, u32), [f64; 3]>,
    /// Child edges hidden in this occurrence `(body index, edge index)`.
    pub hidden_edges: BTreeSet<(u32, u32)>,
    /// When true the placed occurrence is hidden in the exported file.
    pub hidden: bool,
}

impl StepOccurrence {
    /// Attaches an occurrence-level RGB fill colour.
    pub fn with_colour(mut self, colour: [f64; 3]) -> Self {
        self.colour = Some(colour);
        self
    }

    /// Attaches a per-face RGB fill colour keyed by child body and face index.
    pub fn with_face_colour(mut self, body: u32, face: u32, colour: [f64; 3]) -> Self {
        self.face_colours.insert((body, face), colour);
        self
    }

    /// Marks one child face hidden in this occurrence.
    pub fn with_hidden_face(mut self, body: u32, face: u32) -> Self {
        self.hidden_faces.insert((body, face));
        self
    }

    /// Attaches a per-edge curve colour keyed by child body and edge index.
    pub fn with_edge_colour(mut self, body: u32, edge: u32, colour: [f64; 3]) -> Self {
        self.edge_colours.insert((body, edge), colour);
        self
    }

    /// Marks one child edge hidden in this occurrence.
    pub fn with_hidden_edge(mut self, body: u32, edge: u32) -> Self {
        self.hidden_edges.insert((body, edge));
        self
    }

    /// Hides or shows the whole placed occurrence.
    pub fn with_hidden(mut self, hidden: bool) -> Self {
        self.hidden = hidden;
        self
    }
}

/// Why a body could not be written as STEP.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum WriteError {
    /// No bodies were supplied.
    #[error("no bodies to export")]
    NoBodies,
    /// Geometry outside the exported subset.
    #[error("unsupported geometry in STEP export: {0}")]
    UnsupportedGeometry(&'static str),
    /// A topology record has no bound geometry.
    #[error("missing geometry in STEP export: {0}")]
    Missing(&'static str),
    /// A coordinate or direction is not finite.
    #[error("non-finite value in STEP export: {0}")]
    NonFinite(&'static str),
    /// An input shape cannot be represented in the emitted subset.
    #[error("invalid topology in STEP export: {0}")]
    Invalid(&'static str),
    /// Native tessellated export could not tessellate a body.
    #[error("tessellation failed in STEP export: {0}")]
    Tessellation(String),
    /// Reading bodies from a source model failed during export.
    #[error("body construction failed in STEP export: {0}")]
    Import(String),
    /// An output sink failed while streaming a document.
    #[error("STEP output sink failed: {0}")]
    Io(String),
}

/// Writes bodies as a deterministic STEP exchange file.
///
/// The default options target AP214 in millimetres; all bodies share one
/// product. Use [`write_parts`] to attach per-body names and colours and
/// [`write_assembly`] to emit a product tree with occurrence transforms.
pub fn write_step(bodies: &[&Body], options: &StepWriteOptions) -> Result<String, WriteError> {
    write_step_with_topology(bodies, options).map(|written| written.text)
}

/// Writes bodies and returns the written entity ids for each body topology.
pub fn write_step_with_topology(
    bodies: &[&Body],
    options: &StepWriteOptions,
) -> Result<WrittenStep, WriteError> {
    if bodies.is_empty() {
        return Err(WriteError::NoBodies);
    }
    let parts: Vec<StepPart> = bodies.iter().map(|body| StepPart::from(*body)).collect();
    write_parts_with_topology(&parts, options)
}

/// Writes named and coloured bodies as one deterministic STEP file.
///
/// The bodies share one product and one shape representation: the single-part
/// shape emitted for a non-assembly file.
pub fn write_parts(parts: &[StepPart], options: &StepWriteOptions) -> Result<String, WriteError> {
    write_parts_with_topology(parts, options).map(|written| written.text)
}

/// Writes named/coloured parts and returns the written topology id maps of
/// every part body.
pub fn write_parts_with_topology(
    parts: &[StepPart],
    options: &StepWriteOptions,
) -> Result<WrittenStep, WriteError> {
    write_parts_with_topology_at(parts, options, 0)
}

fn write_parts_with_topology_at(
    parts: &[StepPart],
    options: &StepWriteOptions,
    base: u64,
) -> Result<WrittenStep, WriteError> {
    if parts.is_empty() {
        return Err(WriteError::NoBodies);
    }
    let root = StepProduct::from_parts(options.product_name.clone(), parts.to_vec());
    write_assembly_with_topology_at(&root, options, base)
}

/// Writes B-rep geometry and a PMI model into one STEP document. The
/// geometry is emitted above the PMI model's id range, PMI attachment
/// `identified_item` references are remapped through `sources` and the
/// geometry's written topology ids, and the PMI writer keeps the emitted
/// geometry rows as external entities so attachments reference the real
/// written faces, edges and vertices.
pub fn write_parts_with_pmi(
    parts: &[StepPart],
    sources: &[crate::source::BodySource],
    pmi: &crate::pmi::PmiModel,
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    if sources.len() != parts.len() {
        return Err(WriteError::Invalid(
            "one body source is required per written part",
        ));
    }
    let base = crate::pmi_write::model_max_id(pmi);
    let geometry = write_parts_with_topology_at(parts, options, base)?;
    let pairs: Vec<(&crate::source::BodySource, &WrittenTopology)> =
        sources.iter().zip(&geometry.bodies).collect();
    let mut model = pmi.clone();
    remap_pmi_to_written(&mut model, &pairs, None, &geometry);
    crate::pmi_write::write_pmi_step_with_external(&model, options, &geometry.entities)
}

/// Writes the geometry carried by a mapped file together with its PMI model
/// into one STEP document. Flat files use their first non-empty product
/// definition; assembly files write the full product tree.
/// Product-definition-shape links are remapped per definition and every PMI
/// attachment is rewritten to the emitted body topology ids.
pub fn write_mapped_pmi_step(
    file: &crate::geom::MappedFile,
    t: &ocad_math::Tolerances,
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    let build = build_mapped_pmi(file, t, options, false, false, true, true)?;
    crate::pmi_write::write_pmi_step_with_external(
        &build.model,
        &build.options,
        &build.geometry.entities,
    )
}

/// Writes rebuilt B-rep geometry and PMI together with the preserved
/// structured semantic domains (annotation, feature history, FEA, kinematics,
/// mapping and validation properties) in one STEP document. Source geometry
/// and PMI entity ids are remapped to the emitted geometry; semantic records
/// keep their source ids and raw non-body dependencies are copied through
/// their reference closure.
pub fn write_mapped_document_step(
    file: &crate::geom::MappedFile,
    t: &ocad_math::Tolerances,
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    let build = build_mapped_pmi(file, t, options, true, true, false, false)?;
    let effective = build.options;
    let (pmi_defined, mut rows) = if crate::pmi_write::model_is_empty(&build.model) {
        (
            std::collections::BTreeSet::new(),
            build.geometry.entities.clone(),
        )
    } else {
        crate::pmi_write::pmi_rows_with_external(
            &build.model,
            &effective,
            &build.geometry.entities,
        )?
    };
    let mut remap = std::collections::BTreeMap::new();
    for topology in &build.geometry.bodies {
        let Some(source) = &topology.source else {
            continue;
        };
        for (index, source_id) in source.vertices.iter().enumerate() {
            if let (Some(source_id), Some(written)) = (source_id, topology.vertices.get(index)) {
                remap.entry(*source_id).or_insert(*written);
            }
            if let (Some(Some(source_point)), Some(Some(written_point))) =
                (source.points.get(index), topology.vertex_points.get(index))
            {
                remap.entry(*source_point).or_insert(*written_point);
            }
        }
        for (index, source_id) in source.edges.iter().enumerate() {
            if let (Some(source_id), Some(Some(written))) = (source_id, topology.edges.get(index)) {
                remap.entry(*source_id).or_insert(*written);
            }
            if let (Some(Some(source_curve)), Some(Some(written_curve))) = (
                source.edge_curves.get(index),
                topology.edge_curves.get(index),
            ) {
                remap.entry(*source_curve).or_insert(*written_curve);
            }
        }
        for (index, source_id) in source.faces.iter().enumerate() {
            if let (Some(source_id), Some(written)) = (source_id, topology.faces.get(index)) {
                remap.entry(*source_id).or_insert(*written);
            }
            if let (Some(Some(source_surface)), Some(Some(written_surface))) = (
                source.face_surfaces.get(index),
                topology.face_surfaces.get(index),
            ) {
                remap.entry(*source_surface).or_insert(*written_surface);
            }
        }
        for (index, source_id) in source.shells.iter().enumerate() {
            if let (Some(source_id), Some(written)) = (source_id, topology.shells.get(index)) {
                remap.entry(*source_id).or_insert(*written);
            }
        }
        for (index, source_id) in source.solids.iter().enumerate() {
            if let (Some(source_id), Some(written)) = (source_id, topology.solids.get(index)) {
                remap.entry(*source_id).or_insert(*written);
            }
        }
        if source.item != 0 && topology.items.len() == 1 {
            remap.entry(source.item).or_insert(topology.items[0]);
        }
        if source.item != 0
            && topology.items.len() == 1
            && let Some(set) = file.geometric_sets.iter().find(|set| set.id == source.item)
            && let Some(body) = build.geometry.entities.get(&topology.items[0])
        {
            let mut emitted = Vec::new();
            crate::document::body_references(body, &mut emitted);
            let all_curves = set
                .elements
                .iter()
                .all(|&element| file.model.curve(element).is_some());
            let all_points = set
                .elements
                .iter()
                .all(|&element| file.model.point(element).is_some());
            if emitted.len() == set.elements.len() && (all_curves || all_points) {
                for (&source_id, &written_id) in set.elements.iter().zip(&emitted) {
                    remap.entry(source_id).or_insert(written_id);
                }
            }
        }
    }
    for (&pds, &definition) in &file.assembly().product_definition_shapes {
        if let Some(&written) = build.geometry.product_shapes.get(&definition) {
            remap.insert(pds, written);
        } else if let Some(&written) = build.geometry.occurrence_shapes.get(&definition) {
            remap.insert(pds, written);
        }
    }
    for product in &file.assembly().products {
        if let (Some(old_rep), Some(&written_rep)) = (
            product.shape_rep,
            build
                .geometry
                .product_representations
                .get(&product.definition),
        ) {
            remap.insert(old_rep, written_rep);
        }
    }
    let raw = crate::document::raw_entity_bodies(file)?;
    let mut domain_external = raw.clone();
    domain_external.extend(rows.iter().map(|(&id, body)| (id, body.clone())));
    let domains = [
        crate::document::DocumentDomain::Annotation,
        crate::document::DocumentDomain::Feature,
        crate::document::DocumentDomain::Fea,
        crate::document::DocumentDomain::Kinematics,
        crate::document::DocumentDomain::Mapping,
        crate::document::DocumentDomain::Validation,
        crate::document::DocumentDomain::Style,
        crate::document::DocumentDomain::Groups,
    ];
    let mut domain_rows = std::collections::BTreeMap::new();
    for domain in domains {
        let generated =
            match crate::document::domain_entities(file, domain, &effective, &domain_external) {
                Ok(rows) => rows,
                Err(WriteError::Invalid(message)) if is_empty_domain_error(domain, message) => {
                    continue;
                }
                Err(error) => return Err(error),
            };
        for (id, body) in generated {
            let body = crate::document::rewrite_references(&body, &remap);
            if let Some(existing) = rows.get(&id) {
                if existing == &body {
                    domain_external.insert(id, body);
                    continue;
                }
                if !pmi_defined.contains(&id) && !build.geometry.entities.contains_key(&id) {
                    rows.insert(id, body.clone());
                    domain_external.insert(id, body);
                    continue;
                }
                return Err(WriteError::Invalid(
                    "domain entity conflicts with written geometry or PMI",
                ));
            }
            if let Some(existing) = domain_rows.get(&id) {
                if existing != &body {
                    let complex_source = file
                        .entities
                        .get(&id)
                        .is_some_and(|entity| entity.keyword.contains('&'));
                    if complex_source && let Some(raw_body) = raw.get(&id) {
                        let body = crate::document::rewrite_references(raw_body, &remap);
                        domain_rows.insert(id, body.clone());
                        domain_external.insert(id, body);
                        continue;
                    }
                    return Err(WriteError::Invalid(
                        "conflicting entity ids across semantic domains",
                    ));
                }
                domain_external.insert(id, body);
                continue;
            }
            domain_external.insert(id, body.clone());
            domain_rows.insert(id, body);
        }
    }
    rows.extend(domain_rows);
    let mut brep_roots = Vec::new();
    for topology in &build.geometry.bodies {
        let Some(source) = &topology.source else {
            continue;
        };
        brep_roots.extend(source.vertices.iter().flatten().copied());
        brep_roots.extend(source.points.iter().flatten().copied());
        brep_roots.extend(source.edges.iter().flatten().copied());
        brep_roots.extend(source.faces.iter().flatten().copied());
        brep_roots.extend(source.face_surfaces.iter().flatten().copied());
        brep_roots.extend(source.shells.iter().flatten().copied());
        brep_roots.extend(source.solids.iter().flatten().copied());
        if source.item != 0 {
            brep_roots.push(source.item);
        }
    }
    let brep_raw = raw_reference_closure(&raw, brep_roots);
    let product_raw: std::collections::BTreeSet<u64> = file
        .entities
        .iter()
        .filter(|(_, entity)| is_product_structure_keyword(entity.keyword))
        .map(|(id, _)| *id)
        .collect();
    let mut preserved = std::collections::BTreeMap::new();
    for (id, body) in &raw {
        if rows.contains_key(id)
            || remap.contains_key(id)
            || brep_raw.contains(id)
            || product_raw.contains(id)
        {
            continue;
        }
        preserved.insert(*id, crate::document::rewrite_references(body, &remap));
    }
    loop {
        let candidate_ids: std::collections::BTreeSet<u64> = preserved.keys().copied().collect();
        let mut dropped = Vec::new();
        for (id, body) in &preserved {
            let mut refs = Vec::new();
            crate::document::body_references(body, &mut refs);
            for referenced in refs {
                if rows.contains_key(&referenced) || candidate_ids.contains(&referenced) {
                    continue;
                }
                if file.entities.contains_key(&referenced) {
                    dropped.push(*id);
                    break;
                }
            }
        }
        if dropped.is_empty() {
            break;
        }
        for id in dropped {
            preserved.remove(&id);
        }
    }
    rows.extend(preserved);
    restore_missing_raw_dependencies(&mut rows, &raw, &remap);
    crate::document::write_document_bodies(file, &rows, &effective)
}

/// Copies raw records still referenced by written or preserved rows back into
/// the output, rewriting their references through `remap`. Rebuilt geometry
/// and semantic domains can keep references to source records that the
/// topology replacement classified as raw; without this closure those
/// references would dangle in the emitted document.
fn restore_missing_raw_dependencies(
    rows: &mut std::collections::BTreeMap<u64, String>,
    raw: &std::collections::BTreeMap<u64, String>,
    remap: &std::collections::BTreeMap<u64, u64>,
) {
    let mut references = Vec::new();
    let mut stack = Vec::new();
    for body in rows.values() {
        references.clear();
        crate::document::body_references(body, &mut references);
        for &referenced in &references {
            if !rows.contains_key(&referenced) && raw.contains_key(&referenced) {
                stack.push(referenced);
            }
        }
    }
    while let Some(id) = stack.pop() {
        if rows.contains_key(&id) {
            continue;
        }
        let Some(body) = raw.get(&id) else {
            continue;
        };
        let body = crate::document::rewrite_references(body, remap);
        references.clear();
        crate::document::body_references(&body, &mut references);
        for &referenced in &references {
            if !rows.contains_key(&referenced) && raw.contains_key(&referenced) {
                stack.push(referenced);
            }
        }
        rows.insert(id, body);
    }
}

fn raw_reference_closure(
    raw: &std::collections::BTreeMap<u64, String>,
    roots: impl IntoIterator<Item = u64>,
) -> std::collections::BTreeSet<u64> {
    let mut visited = std::collections::BTreeSet::new();
    let mut queue: Vec<u64> = roots.into_iter().collect();
    while let Some(id) = queue.pop() {
        if !visited.insert(id) {
            continue;
        }
        let Some(body) = raw.get(&id) else {
            continue;
        };
        let mut refs = Vec::new();
        crate::document::body_references(body, &mut refs);
        queue.extend(refs);
    }
    visited
}

fn is_product_structure_keyword(keyword: &str) -> bool {
    keyword.split('&').any(|group| {
        matches!(
            group,
            "application_context"
                | "application_protocol_definition"
                | "product"
                | "product_context"
                | "product_definition"
                | "product_definition_formation"
                | "product_definition_formation_with_specified_source"
                | "product_definition_shape"
                | "shape_definition_representation"
                | "next_assembly_usage_occurrence"
                | "context_dependent_shape_representation"
                | "item_defined_transformation"
                | "representation_relationship_with_transformation"
                | "shape_representation_relationship"
                | "product_related_product_category"
        )
    })
}

fn is_empty_domain_error(domain: crate::document::DocumentDomain, message: &'static str) -> bool {
    use crate::document::DocumentDomain;
    match domain {
        DocumentDomain::Pmi => message == "empty PMI model",
        DocumentDomain::Annotation => message == "empty annotation model",
        DocumentDomain::Feature => message == "empty feature model",
        DocumentDomain::Fea => message == "empty FEA model",
        DocumentDomain::Kinematics => message == "empty kinematics model",
        DocumentDomain::Mapping => message == "empty mapping model",
        DocumentDomain::Validation => message == "empty validation property model",
        DocumentDomain::Tessellated => message == "empty tessellated model",
        DocumentDomain::Csg => message == "empty CSG model",
        DocumentDomain::Style => message == "empty presentation style model",
        DocumentDomain::Groups => message == "empty group model",
    }
}

struct MappedPmiBuild {
    geometry: WrittenStep,
    model: crate::pmi::PmiModel,
    options: StepWriteOptions,
}

fn build_mapped_pmi(
    file: &crate::geom::MappedFile,
    t: &ocad_math::Tolerances,
    options: &StepWriteOptions,
    align_units_always: bool,
    reserve_raw_ids: bool,
    include_part_groups: bool,
    include_part_styles: bool,
) -> Result<MappedPmiBuild, WriteError> {
    let tree = if !file.assembly().occurrences.is_empty() {
        crate::assembly_tree::assembly_product_tree(file, t)
            .map_err(|error| WriteError::Import(error.to_string()))?
    } else {
        None
    };
    let mut root = if let Some(tree) = tree {
        tree
    } else {
        let mut chosen = Vec::new();
        for product in &file.assembly().products {
            let parts = file
                .definition_bodies_with_sources(product.definition, t)
                .map_err(|error| WriteError::Import(error.to_string()))?
                .into_iter()
                .map(|mapped| {
                    let (face_colours, hidden_faces) =
                        crate::assembly_build::source_face_metadata(file, &mapped.source);
                    let (edge_colours, hidden_edges) =
                        crate::assembly_build::source_edge_metadata(file, &mapped.source);
                    StepPart {
                        labels: file.body_labels(&mapped.source),
                        groups: file.body_groups(&mapped.source),
                        source: Some(mapped.source),
                        body: mapped.body,
                        name: String::new(),
                        colour: crate::assembly_build::definition_colour(file, product.definition),
                        transparency: None,
                        face_colours,
                        hidden_faces,
                        edge_colours,
                        hidden_edges,
                        hidden: !crate::assembly_build::definition_visible(
                            file,
                            product.definition,
                        ),
                    }
                })
                .collect::<Vec<_>>();
            if !parts.is_empty() {
                chosen.push((product, parts));
            }
        }
        match chosen.len() {
            0 => return Err(WriteError::NoBodies),
            1 => {
                let (product, parts) = chosen.pop().ok_or(WriteError::NoBodies)?;
                let mut root = StepProduct::from_parts(
                    if product.name.is_empty() {
                        options.product_name.clone()
                    } else {
                        product.name.clone()
                    },
                    parts,
                );
                root.share_key = Some(product.definition);
                root
            }
            _ => StepProduct {
                name: options.product_name.clone(),
                share_key: None,
                parts: Vec::new(),
                children: chosen
                    .into_iter()
                    .map(|(product, parts)| StepOccurrence {
                        child: StepProduct {
                            name: if product.name.is_empty() {
                                format!("product {}", product.definition)
                            } else {
                                product.name.clone()
                            },
                            share_key: Some(product.definition),
                            parts,
                            children: Vec::new(),
                        },
                        transform: ocad_math::Rigid3::new(
                            nalgebra::Matrix3::identity(),
                            nalgebra::Vector3::zeros(),
                        ),
                        scale: 1.0,
                        name: String::new(),

                        source_id: None,

                        colour: None,
                        face_colours: BTreeMap::new(),
                        hidden_faces: BTreeSet::new(),
                        edge_colours: BTreeMap::new(),
                        hidden_edges: BTreeSet::new(),
                        hidden: false,
                    })
                    .collect(),
            },
        }
    };
    if !include_part_groups {
        clear_product_groups(&mut root);
    }
    if !include_part_styles {
        clear_product_styles(&mut root);
    }
    let mut attached_items = std::collections::BTreeSet::new();
    for dimension in &file.pmi.dimensions {
        attached_items.extend(
            dimension
                .attachments
                .iter()
                .map(|attachment| attachment.identified_item),
        );
    }
    for tolerance in &file.pmi.geometric_tolerances {
        attached_items.extend(
            tolerance
                .attachments
                .iter()
                .map(|attachment| attachment.identified_item),
        );
    }
    for datum in &file.pmi.datums {
        attached_items.extend(
            datum
                .attachments
                .iter()
                .map(|attachment| attachment.identified_item),
        );
    }
    let isolated_roots: Vec<u64> = attached_items
        .into_iter()
        .filter(|id| file.entities.contains_key(id) && !product_has_source(&root, *id))
        .collect();
    let anchors = crate::document::raw_entity_closure(file, isolated_roots)?;
    let anchor_max = anchors.keys().next_back().copied().unwrap_or(0);
    let mut base = crate::pmi_write::model_max_id(&file.pmi).max(anchor_max);
    if reserve_raw_ids {
        base = base.max(file.entities.keys().next_back().copied().unwrap_or(0));
    }
    let mut effective_options = options.clone();
    if align_units_always || !anchors.is_empty() {
        crate::document::apply_source_length_unit(&mut effective_options, file.units.length_to_mm);
    }
    let mut geometry = write_assembly_with_topology_at(&root, &effective_options, base)?;
    for (id, body) in anchors {
        if geometry.entities.insert(id, body).is_some() {
            return Err(WriteError::Invalid(
                "PMI isolated anchor id collides with written geometry",
            ));
        }
    }
    let pairs: Vec<(&crate::source::BodySource, &WrittenTopology)> = geometry
        .bodies
        .iter()
        .filter_map(|topology| topology.source.as_ref().map(|source| (source, topology)))
        .collect();
    let mut model = file.pmi.clone();
    remap_pmi_to_written(
        &mut model,
        &pairs,
        Some(&file.assembly().product_definition_shapes),
        &geometry,
    );
    Ok(MappedPmiBuild {
        geometry,
        model,
        options: effective_options,
    })
}

fn clear_product_styles(product: &mut StepProduct) {
    for part in &mut product.parts {
        part.colour = None;
        part.transparency = None;
        part.face_colours.clear();
        part.hidden_faces.clear();
        part.edge_colours.clear();
        part.hidden_edges.clear();
        part.hidden = false;
    }
    for child in &mut product.children {
        child.colour = None;
        child.face_colours.clear();
        child.hidden_faces.clear();
        child.edge_colours.clear();
        child.hidden_edges.clear();
        child.hidden = false;
        clear_product_styles(&mut child.child);
    }
}

fn clear_product_groups(product: &mut StepProduct) {
    for part in &mut product.parts {
        part.groups.clear();
    }
    for child in &mut product.children {
        clear_product_groups(&mut child.child);
    }
}

fn product_has_source(product: &StepProduct, entity_id: u64) -> bool {
    product.parts.iter().any(|part| {
        part.source
            .as_ref()
            .is_some_and(|source| source.find(entity_id).is_some())
    }) || product
        .children
        .iter()
        .any(|occurrence| product_has_source(&occurrence.child, entity_id))
}

fn remap_pmi_to_written(
    model: &mut crate::pmi::PmiModel,
    pairs: &[(&crate::source::BodySource, &WrittenTopology)],
    pds_map: Option<&std::collections::BTreeMap<u64, u64>>,
    geometry: &WrittenStep,
) {
    for shape_aspect in &mut model.shape_aspects {
        if let Some(original) = shape_aspect.of_shape {
            let mapped = match pds_map.and_then(|map| map.get(&original).copied()) {
                Some(definition) => geometry
                    .product_shapes
                    .get(&definition)
                    .or_else(|| geometry.occurrence_shapes.get(&definition))
                    .copied(),
                None => Some(geometry.root_definition_shape),
            };
            if let Some(mapped) = mapped {
                shape_aspect.of_shape = Some(mapped);
            }
        }
    }
    let remap = |id: &mut u64| {
        for (source, topology) in pairs {
            if let Some(entity) = source.find(*id)
                && let Some(written) = topology.step_id(entity)
            {
                *id = written;
                return;
            }
        }
    };
    for dimension in &mut model.dimensions {
        for attachment in &mut dimension.attachments {
            remap(&mut attachment.identified_item);
        }
    }
    for tolerance in &mut model.geometric_tolerances {
        for attachment in &mut tolerance.attachments {
            remap(&mut attachment.identified_item);
        }
    }
    for datum in &mut model.datums {
        for attachment in &mut datum.attachments {
            remap(&mut attachment.identified_item);
        }
        for target in &mut datum.targets {
            remap(&mut target.feature_entity_id);
        }
    }
    for usage in &mut model.item_usages {
        for item in &mut usage.identified_items {
            remap(item);
        }
    }
    for range in &mut model.value_ranges {
        for item in &mut range.items {
            remap(item);
        }
    }
}

/// Writes a product tree as a deterministic STEP file.
///
/// Every node becomes its own `PRODUCT`/`PRODUCT_DEFINITION` with a shape
/// representation; each child occurrence carries a
/// `NEXT_ASSEMBLY_USAGE_OCCURRENCE`, a `PRODUCT_DEFINITION_SHAPE` and a
/// rigid `ITEM_DEFINED_TRANSFORMATION` placement (or a Cartesian
/// transformation operator when the occurrence has a non-unit scale).
/// Geometry is written once per
/// part, in the part's own frame; occurrences carry the placement. Children
/// whose [`StepProduct::share_key`] repeats reuse the already-written chain
/// and representation, so a shared definition's geometry appears once in the
/// file no matter how many occurrences place it.
pub fn write_assembly(
    root: &StepProduct,
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    write_assembly_with_topology(root, options).map(|written| written.text)
}

/// Writes a product tree and returns the written topology id maps of its
/// part bodies, in write order.
pub fn write_assembly_with_topology(
    root: &StepProduct,
    options: &StepWriteOptions,
) -> Result<WrittenStep, WriteError> {
    write_assembly_with_topology_at(root, options, 0)
}

fn write_assembly_with_topology_at(
    root: &StepProduct,
    options: &StepWriteOptions,
    base: u64,
) -> Result<WrittenStep, WriteError> {
    if options.tessellated {
        if options.schema == StepSchema::Ap203 {
            return Err(WriteError::Invalid(
                "tessellated export requires AP214 or AP242",
            ));
        }
        if !options.tessellation_linear_mm.is_finite()
            || options.tessellation_linear_mm <= 0.0
            || !options.tessellation_angular_rad.is_finite()
            || options.tessellation_angular_rad <= 0.0
        {
            return Err(WriteError::Invalid("invalid tessellation deflection"));
        }
    }
    let uncertainty = product_tolerance(root).max(1e-6);
    let mut ctx = Context::new_at(options, uncertainty, base)?;
    let written_root = ctx.write_product(root, false)?;
    if !ctx.any_geometry {
        return Err(WriteError::NoBodies);
    }
    ctx.emit_invisibility();
    let bodies = std::mem::take(&mut ctx.topologies);
    let product_shapes = std::mem::take(&mut ctx.product_shapes);
    let product_representations = std::mem::take(&mut ctx.product_representations);
    let occurrence_shapes = std::mem::take(&mut ctx.occurrence_shapes);
    let (text, entities) = ctx.finish()?;
    Ok(WrittenStep {
        text,
        bodies,
        entities,
        root_definition: written_root.definition,
        root_definition_shape: written_root.definition_shape,
        product_shapes,
        product_representations,
        occurrence_shapes,
    })
}

/// The largest tolerance across a product subtree's bodies; written as the
/// file's uncertainty so a reader reconstructs edges with the same limits.
fn product_tolerance(product: &StepProduct) -> f64 {
    let mut worst = 0.0f64;
    for part in &product.parts {
        let body = &part.body;
        let topo = body.topo();
        for index in 0..topo.len_edges() {
            if let Ok(edge) = body.edge(EdgeId(index as u32)) {
                worst = worst.max(edge.tolerance);
            }
        }
        for index in 0..topo.len_faces() {
            if let Ok(face) = body.face(FaceId(index as u32)) {
                worst = worst.max(face.tolerance);
            }
        }
        for index in 0..topo.len_shells() {
            if let Ok(tolerance) = body.shell_tolerance(ShellId(index as u32)) {
                worst = worst.max(tolerance);
            }
        }
    }
    for child in &product.children {
        worst = worst.max(product_tolerance(&child.child));
    }
    worst
}

/// A placement carried by the parent representation: a rigid placement axis
/// wrapped by `ITEM_DEFINED_TRANSFORMATION`, or a similarity operator used
/// directly as the transformation.
#[derive(Debug, Clone, Copy)]
enum PlacementTarget {
    Axis(u64),
    Operator(u64),
}

impl PlacementTarget {
    fn id(self) -> u64 {
        match self {
            Self::Axis(id) | Self::Operator(id) => id,
        }
    }
}

/// One occurrence link passed to the writer's occurrence emitter.
struct OccurrenceLink<'a> {
    child: &'a WrittenProduct,
    placement: PlacementTarget,
    occurrence: &'a StepOccurrence,
}

/// A product node after its chain, representation and placement axes exist.
#[derive(Debug, Clone)]
struct WrittenProduct {
    /// `PRODUCT_DEFINITION` id.
    definition: u64,
    /// `PRODUCT_DEFINITION_SHAPE` id.
    definition_shape: u64,
    /// Shape representation id (the child side of an occurrence).
    representation: u64,
    /// Identity placement axis carried by a child representation.
    origin_axis: Option<u64>,
    /// Product name, for the occurrence's instance name.
    name: String,
    /// Geometry representation items an occurrence style can target.
    geometry_items: Vec<u64>,
    /// Written face item ids keyed by `(part index, face index)`.
    face_items: BTreeMap<(u32, u32), u64>,
    /// Written non-degenerate edge curve item ids keyed by `(part index, edge index)`.
    edge_items: BTreeMap<(u32, u32), u64>,
}

/// Shared entity table, header and product/unit context.
struct Context {
    builder: Builder,
    options: StepWriteOptions,
    application: u64,
    context: u64,
    context_2d: u64,
    any_geometry: bool,
    /// Already-written products by share key: one chain, one representation,
    /// referenced by every occurrence of the same definition.
    written: BTreeMap<u64, WrittenProduct>,
    /// Unique sequential occurrence id strings.
    occurrence_count: usize,
    /// Written topology maps of each part body.
    topologies: Vec<WrittenTopology>,
    /// Source definition/share key -> written product-definition shape id.
    product_shapes: std::collections::BTreeMap<u64, u64>,
    /// Source definition/share key -> written shape representation id.
    product_representations: std::collections::BTreeMap<u64, u64>,
    /// Source occurrence id -> written occurrence product-definition shape id.
    occurrence_shapes: std::collections::BTreeMap<u64, u64>,
    /// Styled items whose targets are hidden in the exported file.
    hidden_styled_items: Vec<u64>,
}

impl Context {
    fn new_at(
        options: &StepWriteOptions,
        uncertainty_value: f64,
        base: u64,
    ) -> Result<Self, WriteError> {
        validate_write_options(options)?;
        let mut builder = Builder {
            unit_scale: options.mm_per_unit(),
            base,
            ..Builder::default()
        };
        let schema = options.schema;
        let application = builder.add(format!(
            "APPLICATION_CONTEXT('{}')",
            schema.application_context()
        ));
        builder.add(format!(
            "APPLICATION_PROTOCOL_DEFINITION('international standard','{}',{},#{application})",
            schema.protocol(),
            schema.protocol_year()
        ));
        let units = add_writer_units(options, uncertainty_value, |text| builder.add(text))?;
        let context = builder.add(format!(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{})) GLOBAL_UNIT_ASSIGNED_CONTEXT((#{},#{},#{})) REPRESENTATION_CONTEXT('',''))",
            units.uncertainty, units.length, units.angle, units.solid_angle
        ));
        // The 2D context is geometric: readers reject a bare parametric
        // context as the definitional representation's context.
        let context_2d = builder.add(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(2) PARAMETRIC_REPRESENTATION_CONTEXT() REPRESENTATION_CONTEXT('2D SPACE',''))"
                .into(),
        );
        Ok(Self {
            builder,
            options: options.clone(),
            application,
            context,
            context_2d,
            any_geometry: false,
            written: BTreeMap::new(),
            occurrence_count: 0,
            topologies: Vec::new(),
            product_shapes: std::collections::BTreeMap::new(),
            product_representations: std::collections::BTreeMap::new(),
            occurrence_shapes: std::collections::BTreeMap::new(),
            hidden_styled_items: Vec::new(),
        })
    }

    /// Writes one product node and its whole subtree; returns its definition
    /// and representation so the parent can wire an occurrence.
    fn write_product(
        &mut self,
        product: &StepProduct,
        is_child: bool,
    ) -> Result<WrittenProduct, WriteError> {
        let mut items = Vec::new();
        let mut solid_items = Vec::new();
        let mut surface_items = Vec::new();
        let mut curve_items = Vec::new();
        let mut styled_items = Vec::new();
        let mut geometry_items = Vec::new();
        let mut face_items = BTreeMap::new();
        let mut edge_items = BTreeMap::new();
        let mut shape_count = 0usize;
        for (part_index, part) in product.parts.iter().enumerate() {
            let curve_only = part.body.topo().len_faces() == 0
                && part.body.topo().len_shells() == 0
                && part.body.topo().len_solids() == 0;
            if let Some(colour) = part.colour {
                validate_colour(colour, "colour")?;
            }
            for colour in part.face_colours.values() {
                validate_colour(*colour, "face colour")?;
            }
            for colour in part.edge_colours.values() {
                validate_colour(*colour, "edge colour")?;
            }
            if let Some(transparency) = part.transparency {
                if !transparency.is_finite() {
                    return Err(WriteError::NonFinite("transparency"));
                }
                if !(0.0..=1.0).contains(&transparency) {
                    return Err(WriteError::Invalid("transparency"));
                }
                if part.colour.is_none() {
                    return Err(WriteError::Invalid("transparency without colour"));
                }
            }
            let (body_items, topology) = if self.options.tessellated {
                (self.write_tessellated_body(&part.body, &part.name)?, None)
            } else {
                let mut writer =
                    BodyWriter::new(&mut self.builder, self.context_2d, self.options.schema);
                let items = writer.write_body(&part.body, &part.name, &part.labels)?;
                writer.write_groups(&part.groups)?;
                let topology = writer.written_topology(&items, part.source.as_ref())?;
                (items, Some(topology))
            };
            let part_styled_start = styled_items.len();
            let mut face_styled: BTreeMap<u32, u64> = BTreeMap::new();
            if !part.face_colours.is_empty() || !part.hidden_faces.is_empty() {
                let Some(topology) = topology.as_ref() else {
                    return Err(WriteError::Invalid("face styles require B-rep export"));
                };
                let mut assignments: BTreeMap<[u64; 3], u64> = BTreeMap::new();
                for (&face_index, &colour) in &part.face_colours {
                    let Some(&item) = topology.faces.get(face_index as usize) else {
                        return Err(WriteError::Invalid("face index out of range"));
                    };
                    let key = colour.map(f64::to_bits);
                    let assignment = match assignments.get(&key) {
                        Some(&assignment) => assignment,
                        None => {
                            let assignment = self.style_assignment(colour, None)?;
                            assignments.insert(key, assignment);
                            assignment
                        }
                    };
                    let styled = self.add_styled_item(assignment, item)?;
                    face_styled.insert(face_index, styled);
                    styled_items.push(styled);
                }
                for &face_index in &part.hidden_faces {
                    let Some(&item) = topology.faces.get(face_index as usize) else {
                        return Err(WriteError::Invalid("face index out of range"));
                    };
                    let styled = match face_styled.get(&face_index) {
                        Some(&styled) => styled,
                        None => {
                            let default_colour = [1.0, 1.0, 1.0];
                            let key = default_colour.map(f64::to_bits);
                            let assignment = match assignments.get(&key) {
                                Some(&assignment) => assignment,
                                None => {
                                    let assignment = self.style_assignment(default_colour, None)?;
                                    assignments.insert(key, assignment);
                                    assignment
                                }
                            };
                            let styled = self.add_styled_item(assignment, item)?;
                            face_styled.insert(face_index, styled);
                            styled_items.push(styled);
                            styled
                        }
                    };
                    self.hidden_styled_items.push(styled);
                }
            }
            let mut edge_styled: BTreeMap<u32, u64> = BTreeMap::new();
            if !part.edge_colours.is_empty() || !part.hidden_edges.is_empty() {
                let Some(topology) = topology.as_ref() else {
                    return Err(WriteError::Invalid("edge styles require B-rep export"));
                };
                let mut assignments: BTreeMap<[u64; 3], u64> = BTreeMap::new();
                for (&edge_index, &colour) in &part.edge_colours {
                    let Some(item) = topology.edges.get(edge_index as usize).copied().flatten()
                    else {
                        return Err(WriteError::Invalid("edge index out of range or degenerate"));
                    };
                    let key = colour.map(f64::to_bits);
                    let assignment = match assignments.get(&key) {
                        Some(&assignment) => assignment,
                        None => {
                            let assignment = self.curve_style_assignment(colour)?;
                            assignments.insert(key, assignment);
                            assignment
                        }
                    };
                    let styled = self.add_styled_item(assignment, item)?;
                    edge_styled.insert(edge_index, styled);
                    styled_items.push(styled);
                }
                for &edge_index in &part.hidden_edges {
                    let Some(item) = topology.edges.get(edge_index as usize).copied().flatten()
                    else {
                        return Err(WriteError::Invalid("edge index out of range or degenerate"));
                    };
                    let styled = match edge_styled.get(&edge_index) {
                        Some(&styled) => styled,
                        None => {
                            let default_colour = [1.0, 1.0, 1.0];
                            let key = default_colour.map(f64::to_bits);
                            let assignment = match assignments.get(&key) {
                                Some(&assignment) => assignment,
                                None => {
                                    let assignment = self.curve_style_assignment(default_colour)?;
                                    assignments.insert(key, assignment);
                                    assignment
                                }
                            };
                            let styled = self.add_styled_item(assignment, item)?;
                            edge_styled.insert(edge_index, styled);
                            styled_items.push(styled);
                            styled
                        }
                    };
                    self.hidden_styled_items.push(styled);
                }
            }
            if let Some(topology) = topology.as_ref() {
                if let Ok(part_index) = u32::try_from(part_index) {
                    for (face_index, face_item) in topology.faces.iter().enumerate() {
                        if let Ok(face_index) = u32::try_from(face_index) {
                            face_items.insert((part_index, face_index), *face_item);
                        }
                    }
                    for (edge_index, edge_item) in topology.edges.iter().enumerate() {
                        if let (Ok(edge_index), Some(edge_item)) =
                            (u32::try_from(edge_index), edge_item)
                        {
                            edge_items.insert((part_index, edge_index), *edge_item);
                        }
                    }
                }
            }
            if let Some(topology) = topology {
                self.topologies.push(topology);
            }
            let mut part_items = Vec::with_capacity(body_items.len());
            shape_count += body_items.len();
            for (item, is_solid) in body_items {
                if is_solid {
                    solid_items.push(item);
                } else if curve_only {
                    curve_items.push(item);
                } else {
                    surface_items.push(item);
                }
                part_items.push(item);
                geometry_items.push(item);
            }
            items.extend(part_items.iter().copied());
            if let Some(colour) = part.colour {
                styled_items.extend(self.style_items(&part_items, colour, part.transparency)?);
            }
            if part.hidden {
                if part.colour.is_none() && !part_items.is_empty() {
                    let assignment = self.style_assignment([1.0, 1.0, 1.0], None)?;
                    for &item in &part_items {
                        let styled = self.add_styled_item(assignment, item)?;
                        styled_items.push(styled);
                    }
                }
                self.hidden_styled_items
                    .extend(styled_items[part_styled_start..].iter().copied());
            }
            self.any_geometry = true;
        }
        let origin_axis = if is_child {
            let axis = self.builder.axis2(
                Point3::origin(),
                Vector3::new(0.0, 0.0, 1.0),
                Vector3::new(1.0, 0.0, 0.0),
            )?;
            items.push(axis);
            Some(axis)
        } else {
            None
        };
        // Children first: their definitions and representations must exist
        // before the parent's occurrence records reference them. A shared
        // child (equal share key) reuses the written chain; only the
        // occurrence records are written per instance.
        let mut children = Vec::with_capacity(product.children.len());
        for occurrence in &product.children {
            if let Some(colour) = occurrence.colour {
                validate_colour(colour, "occurrence colour")?;
            }
            for colour in occurrence.face_colours.values() {
                validate_colour(*colour, "occurrence face colour")?;
            }
            for colour in occurrence.edge_colours.values() {
                validate_colour(*colour, "occurrence edge colour")?;
            }
            let written = match occurrence.child.share_key {
                Some(key) => {
                    if let Some(shared) = self.written.get(&key) {
                        shared.clone()
                    } else {
                        let fresh = self.write_product(&occurrence.child, true)?;
                        self.written.insert(key, fresh.clone());
                        fresh
                    }
                }
                None => self.write_product(&occurrence.child, true)?,
            };
            let placement = self.placement_target(occurrence.transform, occurrence.scale)?;
            children.push((written, placement, occurrence));
        }
        let (_, definition) = self.product_chain(&product.name)?;
        for (_, placement, _) in &children {
            items.push(placement.id());
        }
        let representation = self.representation(
            &items,
            &solid_items,
            &surface_items,
            &curve_items,
            shape_count,
        );
        let shape = self
            .builder
            .add(format!("PRODUCT_DEFINITION_SHAPE('','',#{definition})"));
        if let Some(source_definition) = product.share_key {
            self.product_shapes.insert(source_definition, shape);
            self.product_representations
                .insert(source_definition, representation);
        }
        self.builder.add(format!(
            "SHAPE_DEFINITION_REPRESENTATION(#{shape},#{representation})"
        ));
        for (written, placement, occurrence) in children {
            let link = OccurrenceLink {
                child: &written,
                placement,
                occurrence,
            };
            self.occurrence(definition, representation, link, &mut styled_items)?;
        }
        if !styled_items.is_empty() {
            let list = refs(&styled_items);
            self.builder.add(format!(
                "MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',({list}),#{})",
                self.context
            ));
        }
        Ok(WrittenProduct {
            definition,
            definition_shape: shape,
            representation,
            origin_axis,
            name: product.name.clone(),
            geometry_items,
            face_items,
            edge_items,
        })
    }

    /// Writes one body as a `TESSELLATED_SOLID` (when it has solids) or
    /// `TESSELLATED_SHELL` built from `TRIANGULATED_FACE` items sharing one
    /// `COORDINATES_LIST`. Coordinates are in the file's linear unit with
    /// one-based corners; each face carries unit corner normals deduplicated
    /// into point-normal slots (`pnmax` slots, `pnindex` mapping each slot to
    /// the shared coordinates table, triangles indexing the slots).
    fn write_tessellated_body(
        &mut self,
        body: &Body,
        name: &str,
    ) -> Result<Vec<(u64, bool)>, WriteError> {
        let params = TessellationParams::new(
            self.options.tessellation_linear_mm,
            self.options.tessellation_angular_rad,
        );
        let mesh = tessellate_body(body, &params)
            .map_err(|error| WriteError::Tessellation(error.to_string()))?;
        if !mesh.errors.is_empty() {
            return Err(WriteError::Tessellation(format!(
                "{} face(s) failed to tessellate",
                mesh.errors.len()
            )));
        }
        let vertex_count = u32::try_from(mesh.vertices.len())
            .map_err(|_| WriteError::Tessellation("coordinate list exceeds index range".into()))?;
        let mut coordinates = None;
        let mut faces = Vec::new();
        for face in &mesh.faces {
            let end = face.start.saturating_add(face.count);
            let Some(triangles) = mesh.triangles.get(face.start..end) else {
                return Err(WriteError::Tessellation(
                    "face triangle range out of bounds".into(),
                ));
            };
            if triangles.is_empty() {
                continue;
            }
            let coords = match coordinates {
                Some(id) => id,
                None => {
                    let id = self.write_tessellated_coordinates(&mesh.vertices)?;
                    coordinates = Some(id);
                    id
                }
            };
            let Some(corner_normals) = mesh.normals.get(face.start..end) else {
                return Err(WriteError::Tessellation(
                    "face normal range out of bounds".into(),
                ));
            };
            if corner_normals.len() != triangles.len() {
                return Err(WriteError::Tessellation(
                    "triangle and normal counts differ".into(),
                ));
            }
            // One slot per distinct (vertex, corner normal) pair; triangles
            // index slots and `pnindex` resolves each slot to the shared
            // coordinates table.
            let mut lookup: BTreeMap<(u32, i64, i64, i64), u32> = BTreeMap::new();
            let mut slots: Vec<(u32, [f64; 3])> = Vec::new();
            let mut rows = Vec::with_capacity(triangles.len());
            for (triangle, normals) in triangles.iter().zip(corner_normals) {
                let mut corners = [0u32; 3];
                for (slot, (corner, normal)) in triangle.iter().zip(normals).enumerate() {
                    if *corner >= vertex_count {
                        return Err(WriteError::Tessellation(
                            "triangle vertex index out of bounds".into(),
                        ));
                    }
                    let normal = unit_corner_normal(*normal);
                    let key = (
                        *corner,
                        (normal[0] * 1.0e9).round() as i64,
                        (normal[1] * 1.0e9).round() as i64,
                        (normal[2] * 1.0e9).round() as i64,
                    );
                    let index = match lookup.get(&key) {
                        Some(&index) => index,
                        None => {
                            let index = slots.len() as u32;
                            slots.push((*corner, normal));
                            lookup.insert(key, index);
                            index
                        }
                    };
                    corners[slot] = index;
                }
                rows.push(format!(
                    "({},{},{})",
                    corners[0] + 1,
                    corners[1] + 1,
                    corners[2] + 1
                ));
            }
            let mut normal_rows = Vec::with_capacity(slots.len());
            let mut pnindex = Vec::with_capacity(slots.len());
            for (vertex, normal) in &slots {
                normal_rows.push(format!(
                    "({},{},{})",
                    real(normal[0])?,
                    real(normal[1])?,
                    real(normal[2])?
                ));
                pnindex.push(format!("{}", vertex + 1));
            }
            let pnmax = slots.len();
            let geometry = body
                .face(face.face)
                .map_err(|_| WriteError::Missing("tessellated face geometry"))?;
            let geometric_link = {
                let mut writer = BodyWriter {
                    builder: &mut self.builder,
                    context_2d: self.context_2d,
                    schema: self.options.schema,
                    vertex_ids: Vec::new(),
                    edge_ids: Vec::new(),
                    face_ids: Vec::new(),
                    face_surfaces: Vec::new(),
                    vertex_points: Vec::new(),
                    edge_curves: Vec::new(),
                    shell_refs: Vec::new(),
                    solid_ids: Vec::new(),
                };
                writer.write_face_surface_with_flip(geometry, false)?.0
            };
            let face_item = self.builder.add(format!(
                "TRIANGULATED_FACE('',#{coords},{pnmax},({}),#{geometric_link},({}),({}))",
                normal_rows.join(","),
                pnindex.join(","),
                rows.join(",")
            ));
            faces.push(face_item);
        }
        if faces.is_empty() {
            return Err(WriteError::Invalid("body has no triangles to tessellate"));
        }
        let keyword = if body.topo().len_solids() > 0 {
            "TESSELLATED_SOLID"
        } else {
            "TESSELLATED_SHELL"
        };
        let solid = keyword == "TESSELLATED_SOLID";
        let shape = self.builder.add(format!(
            "{keyword}('{}',({}),$)",
            escape_text(name),
            refs(&faces)
        ));
        Ok(vec![(shape, solid)])
    }

    fn write_tessellated_coordinates(&mut self, vertices: &[[f64; 3]]) -> Result<u64, WriteError> {
        let mut rows = Vec::with_capacity(vertices.len());
        for point in vertices {
            let x = self.builder.length_real(point[0])?;
            let y = self.builder.length_real(point[1])?;
            let z = self.builder.length_real(point[2])?;
            rows.push(format!("({x},{y},{z})"));
        }
        let coordinates = self.builder.add(format!(
            "COORDINATES_LIST('',{},({}))",
            vertices.len(),
            rows.join(",")
        ));
        Ok(coordinates)
    }

    fn product_chain(&mut self, name: &str) -> Result<(u64, u64), WriteError> {
        let application = self.application;
        let ap203 = self.options.schema == StepSchema::Ap203;
        let product_context = self.builder.add(if ap203 {
            format!("MECHANICAL_CONTEXT('',#{application},'mechanical')")
        } else {
            format!("PRODUCT_CONTEXT('',#{application},'mechanical')")
        });
        let product = self.builder.add(format!(
            "PRODUCT('{}','{}','',(#{product_context}))",
            escape_text(name),
            escape_text(name)
        ));
        let category = if ap203 { "detail" } else { "part" };
        self.builder.add(format!(
            "PRODUCT_RELATED_PRODUCT_CATEGORY('{category}',$,(#{product}))"
        ));
        let formation = self.builder.add(if ap203 {
            format!(
                "PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE('','',#{product},.NOT_KNOWN.)"
            )
        } else {
            format!("PRODUCT_DEFINITION_FORMATION('','',#{product})")
        });
        let definition_context = self.builder.add(if ap203 {
            format!("DESIGN_CONTEXT('',#{application},'design')")
        } else {
            format!("PRODUCT_DEFINITION_CONTEXT('part definition',#{application},'design')")
        });
        let definition = self.builder.add(format!(
            "PRODUCT_DEFINITION('design','',#{formation},#{definition_context})"
        ));
        Ok((product, definition))
    }

    fn representation(
        &mut self,
        items: &[u64],
        solids: &[u64],
        surfaces: &[u64],
        curves: &[u64],
        shape_count: usize,
    ) -> u64 {
        let keyword = if self.options.tessellated && shape_count > 0 {
            "TESSELLATED_SHAPE_REPRESENTATION"
        } else if shape_count == 1 && !solids.is_empty() {
            "ADVANCED_BREP_SHAPE_REPRESENTATION"
        } else if shape_count == 1 && !surfaces.is_empty() {
            "MANIFOLD_SURFACE_SHAPE_REPRESENTATION"
        } else if shape_count == 1 && !curves.is_empty() {
            "GEOMETRICALLY_BOUNDED_WIREFRAME_SHAPE_REPRESENTATION"
        } else {
            "SHAPE_REPRESENTATION"
        };
        let items_text = if items.is_empty() {
            "()".to_string()
        } else {
            format!("({})", refs(items))
        };
        self.builder
            .add(format!("{keyword}('',{items_text},#{})", self.context))
    }

    /// One occurrence: the usage record, its placement shape, the frame
    /// transform and the context-dependent relationship. The usage record's
    /// id string is unique per occurrence (a shared child is referenced by
    /// several of them); the name carries the child product's label.
    fn occurrence(
        &mut self,
        parent: u64,
        parent_rep: u64,
        link: OccurrenceLink<'_>,
        styled_items: &mut Vec<u64>,
    ) -> Result<(), WriteError> {
        let OccurrenceLink {
            child,
            placement,
            occurrence,
        } = link;
        let label = occurrence.name.as_str();
        let source_id = occurrence.source_id;
        self.occurrence_count += 1;
        let origin = child
            .origin_axis
            .ok_or(WriteError::Invalid("child has no origin axis"))?;
        let occurrence_name = if label.is_empty() { &child.name } else { label };
        let nauo = self.builder.add(format!(
            "NEXT_ASSEMBLY_USAGE_OCCURRENCE('{}','{}','',#{parent},#{},$)",
            self.occurrence_count,
            escape_text(occurrence_name),
            child.definition
        ));
        let occurrence_shape = self
            .builder
            .add(format!("PRODUCT_DEFINITION_SHAPE('Placement','',#{nauo})"));
        if let Some(source_id) = source_id {
            self.occurrence_shapes.insert(source_id, occurrence_shape);
        }
        let placement_axis = match placement {
            PlacementTarget::Axis(axis) => Some(axis),
            PlacementTarget::Operator(_) => None,
        };
        let transformation = match placement {
            PlacementTarget::Axis(axis) => self.builder.add(format!(
                "ITEM_DEFINED_TRANSFORMATION('','',#{origin},#{axis})"
            )),
            PlacementTarget::Operator(operator) => operator,
        };
        let relationship = self.builder.add(format!(
            "(REPRESENTATION_RELATIONSHIP('','',#{},#{parent_rep}) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{transformation}) SHAPE_REPRESENTATION_RELATIONSHIP())",
            child.representation
        ));
        self.builder.add(format!(
            "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{relationship},#{occurrence_shape})"
        ));
        let has_face_styles =
            !occurrence.face_colours.is_empty() || !occurrence.hidden_faces.is_empty();
        let has_edge_styles =
            !occurrence.edge_colours.is_empty() || !occurrence.hidden_edges.is_empty();
        let styled_start = styled_items.len();
        let mut geometry_styled = false;
        if occurrence.colour.is_some() || has_face_styles || has_edge_styles || occurrence.hidden {
            let Some(axis) = placement_axis else {
                return Err(WriteError::Invalid(
                    "occurrence style requires rigid placement",
                ));
            };
            if occurrence.colour.is_some() && child.geometry_items.is_empty() {
                return Err(WriteError::Invalid(
                    "occurrence colour requires child geometry",
                ));
            }
            if has_face_styles && child.face_items.is_empty() {
                return Err(WriteError::Invalid(
                    "occurrence face style requires child geometry",
                ));
            }
            if has_edge_styles && child.edge_items.is_empty() {
                return Err(WriteError::Invalid(
                    "occurrence edge style requires child geometry",
                ));
            }
            let context_rep = self.builder.add(format!(
                "SHAPE_REPRESENTATION('',(#{axis}),#{})",
                self.context
            ));
            self.builder.add(format!(
                "SHAPE_DEFINITION_REPRESENTATION(#{occurrence_shape},#{context_rep})"
            ));
            let mut assignments: BTreeMap<[u64; 3], u64> = BTreeMap::new();
            if let Some(colour) = occurrence.colour {
                let assignment =
                    self.context_style_assignment(context_rep, colour, &mut assignments)?;
                for &item in &child.geometry_items {
                    let styled = self.add_styled_item(assignment, item)?;
                    styled_items.push(styled);
                }
                geometry_styled = true;
            }
            let mut face_styled: BTreeMap<(u32, u32), u64> = BTreeMap::new();
            for (&key, &colour) in &occurrence.face_colours {
                let Some(&item) = child.face_items.get(&key) else {
                    return Err(WriteError::Invalid("occurrence face index out of range"));
                };
                let assignment =
                    self.context_style_assignment(context_rep, colour, &mut assignments)?;
                let styled = self.add_styled_item(assignment, item)?;
                face_styled.insert(key, styled);
                styled_items.push(styled);
            }
            for &key in &occurrence.hidden_faces {
                let Some(&item) = child.face_items.get(&key) else {
                    return Err(WriteError::Invalid("occurrence face index out of range"));
                };
                let styled = match face_styled.get(&key) {
                    Some(&styled) => styled,
                    None => {
                        let default_colour = [1.0, 1.0, 1.0];
                        let assignment = self.context_style_assignment(
                            context_rep,
                            default_colour,
                            &mut assignments,
                        )?;
                        let styled = self.add_styled_item(assignment, item)?;
                        face_styled.insert(key, styled);
                        styled_items.push(styled);
                        styled
                    }
                };
                self.hidden_styled_items.push(styled);
            }
            let mut curve_assignments: BTreeMap<[u64; 3], u64> = BTreeMap::new();
            let mut edge_styled: BTreeMap<(u32, u32), u64> = BTreeMap::new();
            for (&key, &colour) in &occurrence.edge_colours {
                let Some(&item) = child.edge_items.get(&key) else {
                    return Err(WriteError::Invalid("occurrence edge index out of range"));
                };
                let assignment = self.context_curve_style_assignment(
                    context_rep,
                    colour,
                    &mut curve_assignments,
                )?;
                let styled = self.add_styled_item(assignment, item)?;
                edge_styled.insert(key, styled);
                styled_items.push(styled);
            }
            for &key in &occurrence.hidden_edges {
                let Some(&item) = child.edge_items.get(&key) else {
                    return Err(WriteError::Invalid("occurrence edge index out of range"));
                };
                let styled = match edge_styled.get(&key) {
                    Some(&styled) => styled,
                    None => {
                        let default_colour = [1.0, 1.0, 1.0];
                        let assignment = self.context_curve_style_assignment(
                            context_rep,
                            default_colour,
                            &mut curve_assignments,
                        )?;
                        let styled = self.add_styled_item(assignment, item)?;
                        edge_styled.insert(key, styled);
                        styled_items.push(styled);
                        styled
                    }
                };
                self.hidden_styled_items.push(styled);
            }
            if occurrence.hidden {
                if !geometry_styled {
                    if child.geometry_items.is_empty() {
                        return Err(WriteError::Invalid(
                            "occurrence visibility requires child geometry",
                        ));
                    }
                    let assignment = self.context_style_assignment(
                        context_rep,
                        [1.0, 1.0, 1.0],
                        &mut assignments,
                    )?;
                    for &item in &child.geometry_items {
                        let styled = self.add_styled_item(assignment, item)?;
                        styled_items.push(styled);
                    }
                }
                self.hidden_styled_items
                    .extend(styled_items[styled_start..].iter().copied());
            }
        }
        Ok(())
    }

    /// The placement carrying one occurrence similarity: a rigid axis for
    /// scale one, or a transformation operator when the scale differs.
    fn placement_target(
        &mut self,
        transform: Rigid3,
        scale: f64,
    ) -> Result<PlacementTarget, WriteError> {
        if !scale.is_finite() || scale <= 0.0 {
            return Err(WriteError::Invalid("occurrence scale must be positive"));
        }
        if (scale - 1.0).abs() <= 1e-9 {
            let origin = Point3::from(transform.translation);
            let z = transform.rotation * Vector3::new(0.0, 0.0, 1.0);
            let x = transform.rotation * Vector3::new(1.0, 0.0, 0.0);
            return self.builder.axis2(origin, z, x).map(PlacementTarget::Axis);
        }
        let origin = self.builder.point(Point3::from(transform.translation))?;
        let x = self
            .builder
            .direction(transform.rotation * Vector3::new(1.0, 0.0, 0.0))?;
        let y = self
            .builder
            .direction(transform.rotation * Vector3::new(0.0, 1.0, 0.0))?;
        let z = self
            .builder
            .direction(transform.rotation * Vector3::new(0.0, 0.0, 1.0))?;
        let factor = self.builder.real(scale)?;
        let operator = self.builder.add(format!(
            "CARTESIAN_TRANSFORMATION_OPERATOR_3D('',#{x},#{y},#{origin},{factor},#{z})"
        ));
        Ok(PlacementTarget::Operator(operator))
    }

    fn style_items(
        &mut self,
        items: &[u64],
        colour: [f64; 3],
        transparency: Option<f64>,
    ) -> Result<Vec<u64>, WriteError> {
        if items.is_empty() {
            return Ok(Vec::new());
        }
        let assignment = self.style_assignment(colour, transparency)?;
        items
            .iter()
            .map(|item| self.add_styled_item(assignment, *item))
            .collect()
    }

    fn style_assignment(
        &mut self,
        colour: [f64; 3],
        transparency: Option<f64>,
    ) -> Result<u64, WriteError> {
        let usage = self.surface_style_usage(colour, transparency)?;
        Ok(self
            .builder
            .add(format!("PRESENTATION_STYLE_ASSIGNMENT((#{usage}))")))
    }

    fn surface_style_usage(
        &mut self,
        colour: [f64; 3],
        transparency: Option<f64>,
    ) -> Result<u64, WriteError> {
        let red = self.builder.real(colour[0])?;
        let green = self.builder.real(colour[1])?;
        let blue = self.builder.real(colour[2])?;
        let rgb = self
            .builder
            .add(format!("COLOUR_RGB('',{red},{green},{blue})"));
        let fill_colour = self
            .builder
            .add(format!("FILL_AREA_STYLE_COLOUR('',#{rgb})"));
        let fill = self
            .builder
            .add(format!("FILL_AREA_STYLE('',(#{fill_colour}))"));
        let surface = self
            .builder
            .add(format!("SURFACE_STYLE_FILL_AREA(#{fill})"));
        let side_items = if let Some(transparency) = transparency {
            let value = self.builder.real(transparency)?;
            let transparent = self
                .builder
                .add(format!("SURFACE_STYLE_TRANSPARENT({value})"));
            let rendering = self.builder.add(format!(
                "SURFACE_STYLE_RENDERING_WITH_PROPERTIES(.NORMAL_SHADING.,#{rgb},(#{transparent}))"
            ));
            format!("#{surface},#{rendering}")
        } else {
            format!("#{surface}")
        };
        let side = self
            .builder
            .add(format!("SURFACE_SIDE_STYLE('',({side_items}))"));
        Ok(self
            .builder
            .add(format!("SURFACE_STYLE_USAGE(.BOTH.,#{side})")))
    }

    fn add_styled_item(&mut self, assignment: u64, item: u64) -> Result<u64, WriteError> {
        Ok(self
            .builder
            .add(format!("STYLED_ITEM('',(#{assignment}),#{item})")))
    }

    fn context_style_assignment(
        &mut self,
        context_rep: u64,
        colour: [f64; 3],
        assignments: &mut BTreeMap<[u64; 3], u64>,
    ) -> Result<u64, WriteError> {
        let key = colour.map(f64::to_bits);
        if let Some(&assignment) = assignments.get(&key) {
            return Ok(assignment);
        }
        let usage = self.surface_style_usage(colour, None)?;
        let assignment = self.builder.add(format!(
            "PRESENTATION_STYLE_BY_CONTEXT((#{usage}),#{context_rep})"
        ));
        assignments.insert(key, assignment);
        Ok(assignment)
    }

    fn curve_style_usage(&mut self, colour: [f64; 3]) -> Result<u64, WriteError> {
        let red = self.builder.real(colour[0])?;
        let green = self.builder.real(colour[1])?;
        let blue = self.builder.real(colour[2])?;
        let rgb = self
            .builder
            .add(format!("COLOUR_RGB('',{red},{green},{blue})"));
        let font = self
            .builder
            .add("DRAUGHTING_PRE_DEFINED_CURVE_FONT('continuous')".into());
        Ok(self.builder.add(format!(
            "CURVE_STYLE('',#{font},POSITIVE_LENGTH_MEASURE(0.1),#{rgb})"
        )))
    }

    fn curve_style_assignment(&mut self, colour: [f64; 3]) -> Result<u64, WriteError> {
        let style = self.curve_style_usage(colour)?;
        Ok(self
            .builder
            .add(format!("PRESENTATION_STYLE_ASSIGNMENT((#{style}))")))
    }

    fn context_curve_style_assignment(
        &mut self,
        context_rep: u64,
        colour: [f64; 3],
        assignments: &mut BTreeMap<[u64; 3], u64>,
    ) -> Result<u64, WriteError> {
        let key = colour.map(f64::to_bits);
        if let Some(&assignment) = assignments.get(&key) {
            return Ok(assignment);
        }
        let style = self.curve_style_usage(colour)?;
        let assignment = self.builder.add(format!(
            "PRESENTATION_STYLE_BY_CONTEXT((#{style}),#{context_rep})"
        ));
        assignments.insert(key, assignment);
        Ok(assignment)
    }

    fn emit_invisibility(&mut self) {
        if self.hidden_styled_items.is_empty() {
            return;
        }
        self.hidden_styled_items.sort_unstable();
        self.hidden_styled_items.dedup();
        let list = refs(&self.hidden_styled_items);
        self.builder.add(format!("INVISIBILITY(({list}))"));
    }

    fn finish(self) -> Result<(String, BTreeMap<u64, String>), WriteError> {
        let options = &self.options;
        let mut out = String::new();
        let mut entities = BTreeMap::new();
        write_file_header(&mut out, options, "ocad step export");
        for (index, row) in self.builder.rows.iter().enumerate() {
            if let Some(row) = row {
                let id = self.builder.base + index as u64 + 1;
                let _ = writeln!(out, "#{id}={row};");
                entities.insert(id, row.clone());
            }
        }
        write_file_footer(&mut out);
        Ok((out, entities))
    }
}

/// Deterministic entity table: every allocation takes the next id. Length
/// values pass through [`Self::point`] and [`Self::length_real`], which
/// divide by the linear unit's millimetres-per-unit (1 for the default
/// millimetre file, so those paths are byte-stable).
#[derive(Default)]
struct Builder {
    rows: Vec<Option<String>>,
    /// First allocated entity id minus one (zero for ordinary writers).
    base: u64,
    point_ids: BTreeMap<[u64; 3], u64>,
    point2_ids: BTreeMap<[u64; 2], u64>,
    direction2_ids: BTreeMap<[u64; 2], u64>,
    /// Millimetres per one file unit.
    unit_scale: f64,
    /// Content-level dedup for pure-geometry entities (directions,
    /// vectors, placements, analytic surfaces and curves): a row identical
    /// to an existing one reuses that entity's id. Topology (vertex points,
    /// edge curves) and product structure stay out of this table — their
    /// identity is not their text.
    dedup: BTreeMap<String, u64>,
}

impl Builder {
    fn add(&mut self, text: String) -> u64 {
        let id = self.base + self.rows.len() as u64 + 1;
        self.rows.push(Some(text));
        id
    }

    /// Adds a pure-geometry entity, sharing an earlier identical one.
    fn add_dedup(&mut self, text: String) -> u64 {
        if let Some(&id) = self.dedup.get(&text) {
            return id;
        }
        let id = self.add(text.clone());
        self.dedup.insert(text, id);
        id
    }

    fn real(&self, value: f64) -> Result<String, WriteError> {
        real(value)
    }

    /// Formats a kernel (millimetre) length in the file's unit.
    fn length_real(&self, value: f64) -> Result<String, WriteError> {
        real(value / self.unit_scale)
    }

    fn point(&mut self, point: Point3<f64>) -> Result<u64, WriteError> {
        let point = Point3::new(
            point.x / self.unit_scale,
            point.y / self.unit_scale,
            point.z / self.unit_scale,
        );
        let key = [
            canonical_bits(point.x),
            canonical_bits(point.y),
            canonical_bits(point.z),
        ];
        if let Some(&id) = self.point_ids.get(&key) {
            return Ok(id);
        }
        let x = real(point.x)?;
        let y = real(point.y)?;
        let z = real(point.z)?;
        let id = self.add(format!("CARTESIAN_POINT('',({x},{y},{z}))"));
        self.point_ids.insert(key, id);
        Ok(id)
    }

    fn direction(&mut self, direction: Vector3<f64>) -> Result<u64, WriteError> {
        let length = direction.norm();
        if !length.is_finite() || length <= 1e-30 {
            return Err(WriteError::NonFinite("direction"));
        }
        let d = direction / length;
        let x = real(d.x)?;
        let y = real(d.y)?;
        let z = real(d.z)?;
        Ok(self.add_dedup(format!("DIRECTION('',({x},{y},{z}))")))
    }

    /// A parameter-space point: exactly two coordinates (a pcurve whose
    /// control points carry three is dropped).
    fn point2(&mut self, point: Point2<f64>) -> Result<u64, WriteError> {
        let key = [canonical_bits(point.x), canonical_bits(point.y)];
        if let Some(&id) = self.point2_ids.get(&key) {
            return Ok(id);
        }
        let x = real(point.x)?;
        let y = real(point.y)?;
        let id = self.add(format!("CARTESIAN_POINT('',({x},{y}))"));
        self.point2_ids.insert(key, id);
        Ok(id)
    }

    fn direction2(&mut self, direction: Vector2<f64>) -> Result<u64, WriteError> {
        let length = direction.norm();
        if !length.is_finite() || length <= 1e-30 {
            return Err(WriteError::NonFinite("2D direction"));
        }
        let d = direction / length;
        let key = [canonical_bits(d.x), canonical_bits(d.y)];
        if let Some(&id) = self.direction2_ids.get(&key) {
            return Ok(id);
        }
        let x = real(d.x)?;
        let y = real(d.y)?;
        let id = self.add(format!("DIRECTION('',({x},{y}))"));
        self.direction2_ids.insert(key, id);
        Ok(id)
    }

    /// A 2D axis placement (the frame of a parameter-space conic).
    fn axis2_2d(&mut self, origin: Point2<f64>, x: Vector2<f64>) -> Result<u64, WriteError> {
        let location = self.point2(origin)?;
        let direction = self.direction2(x)?;
        Ok(self.add_dedup(format!("AXIS2_PLACEMENT_2D('',#{location},#{direction})")))
    }

    fn vector(&mut self, direction: Vector3<f64>, magnitude: f64) -> Result<u64, WriteError> {
        let dir = self.direction(direction)?;
        let mag = real(magnitude)?;
        Ok(self.add_dedup(format!("VECTOR('',#{dir},{mag})")))
    }

    fn axis2(
        &mut self,
        origin: Point3<f64>,
        z: Vector3<f64>,
        x: Vector3<f64>,
    ) -> Result<u64, WriteError> {
        let location = self.point(origin)?;
        let axis = self.direction(z)?;
        let ref_direction = self.direction(x)?;
        Ok(self.add_dedup(format!(
            "AXIS2_PLACEMENT_3D('',#{location},#{axis},#{ref_direction})"
        )))
    }

    fn axis1(&mut self, origin: Point3<f64>, axis: Vector3<f64>) -> Result<u64, WriteError> {
        let location = self.point(origin)?;
        let direction = self.direction(axis)?;
        Ok(self.add_dedup(format!("AXIS1_PLACEMENT('',#{location},#{direction})")))
    }
}

struct BSplineSurfaceGroups {
    degree_u: usize,
    degree_v: usize,
    rows: String,
    u_mults: String,
    v_mults: String,
    u_knots: String,
    v_knots: String,
    knot_spec: &'static str,
    weights: Option<String>,
}

enum SurfaceParts {
    Simple {
        keyword: &'static str,
        attributes: String,
    },
    Spline(BSplineSurfaceGroups),
}

/// The part of a spline an edge runs along, in the spline's own parameter,
/// where that is not all of it. A reader takes an edge from where its first
/// vertex lies on the curve to where its second does; a curve that comes by
/// a vertex again elsewhere would leave it a choice.
fn own_stretch(edge: &ocad_brep::EdgeGeometry) -> Option<Curve3> {
    let Curve3::Spline(spline) = &edge.curve else {
        return None;
    };
    let (from, to) = spline.domain();
    let (start, end) = (
        edge.range.0.min(edge.range.1).max(from),
        edge.range.0.max(edge.range.1).min(to),
    );
    let slack = 1.0e-9 * (to - from);
    if start <= from + slack && end >= to - slack {
        return None;
    }
    spline.segment(start, end).ok().map(Curve3::Spline)
}

struct BodyWriter<'a> {
    builder: &'a mut Builder,
    context_2d: u64,
    schema: StepSchema,
    vertex_ids: Vec<u64>,
    edge_ids: Vec<Option<u64>>,
    face_ids: Vec<u64>,
    face_surfaces: Vec<Option<u64>>,
    vertex_points: Vec<Option<u64>>,
    edge_curves: Vec<Option<u64>>,
    shell_refs: Vec<Option<ShellEntity>>,
    solid_ids: Vec<u64>,
}

struct ShellEntity {
    reference: u64,
}

/// One pcurve attached to an edge: the `PCURVE` entity, the surface it
/// belongs to and the loop-use direction it serves.
struct PcurveEntry {
    pcurve: u64,
    surface: u64,
    forward: bool,
}

impl<'a> BodyWriter<'a> {
    fn new(builder: &'a mut Builder, context_2d: u64, schema: StepSchema) -> Self {
        Self {
            builder,
            context_2d,
            schema,
            vertex_ids: Vec::new(),
            edge_ids: Vec::new(),
            face_ids: Vec::new(),
            face_surfaces: Vec::new(),
            vertex_points: Vec::new(),
            edge_curves: Vec::new(),
            shell_refs: Vec::new(),
            solid_ids: Vec::new(),
        }
    }

    fn write_body(
        &mut self,
        body: &Body,
        name: &str,
        labels: &crate::source::BodyLabels,
    ) -> Result<Vec<(u64, bool)>, WriteError> {
        let topo = body.topo();
        self.face_surfaces.clear();
        let face_only = topo.len_solids() == 0 && topo.len_shells() == 0;
        if face_only && topo.len_faces() == 0 {
            let loose_name = if name.is_empty() {
                labels.body.as_deref().unwrap_or("")
            } else {
                name
            };
            return self.write_loose_body(body, loose_name);
        }
        if face_only && has_loose_face_edges(body) {
            return self.write_loose_geometric_set_body(body, name, labels);
        }
        self.vertex_ids = Vec::with_capacity(topo.len_vertices());
        self.vertex_points.clear();
        self.edge_curves.clear();
        self.solid_ids.clear();
        for index in 0..topo.len_vertices() {
            let point = body
                .point(VertexId(index as u32))
                .map_err(|_| WriteError::Missing("vertex point"))?;
            let location = self.builder.point(point)?;
            let vertex_name = labels
                .vertex(VertexId(index as u32))
                .map(escape_text)
                .unwrap_or_default();
            let vertex = self
                .builder
                .add(format!("VERTEX_POINT('{vertex_name}',#{location})"));
            self.vertex_ids.push(vertex);
            self.vertex_points.push(Some(location));
        }
        // Surfaces first: a pcurve references its face's surface, and an
        // edge curve's surface-curve wrapper references its pcurves.
        let mut surface_ids = Vec::with_capacity(topo.len_faces());
        for index in 0..topo.len_faces() {
            let face = body
                .face(FaceId(index as u32))
                .map_err(|_| WriteError::Missing("face geometry"))?;
            surface_ids.push(self.write_face_surface_with_flip(face, false)?);
        }
        self.face_surfaces = surface_ids
            .iter()
            .map(|(surface, _, _)| Some(*surface))
            .collect();
        let pcurves = self.write_pcurves(body, &surface_ids)?;
        self.edge_ids = Vec::with_capacity(topo.len_edges());
        for index in 0..topo.len_edges() {
            let edge_id = EdgeId(index as u32);
            let geometry = body
                .edge(edge_id)
                .map_err(|_| WriteError::Missing("edge geometry"))?;
            if geometry.degenerated {
                self.edge_ids.push(None);
                self.edge_curves.push(None);
                continue;
            }
            let start = topo
                .edge_start(edge_id)
                .ok_or(WriteError::Missing("edge start"))?;
            let end = topo
                .edge_end(edge_id)
                .ok_or(WriteError::Missing("edge end"))?;
            let base_curve = match own_stretch(geometry) {
                Some(stretch) => self.write_curve(&stretch)?,
                None => self.write_curve(&geometry.curve)?,
            };
            let curve = match pcurves.get(&edge_id) {
                Some(entries) if !entries.is_empty() => {
                    let refs_text = refs(&entries.iter().map(|e| e.pcurve).collect::<Vec<_>>());
                    let keyword = if entries.len() > 1
                        && entries.iter().all(|e| e.surface == entries[0].surface)
                    {
                        "SEAM_CURVE"
                    } else {
                        "SURFACE_CURVE"
                    };
                    self.builder.add_dedup(format!(
                        "{keyword}('',#{base_curve},({refs_text}),.PCURVE_S1.)"
                    ))
                }
                _ => base_curve,
            };
            let start_id = self.vertex_ref(start)?;
            let end_id = self.vertex_ref(end)?;
            let same_sense = match (
                geometry.curve.point(geometry.range.0),
                body.point(start),
                body.point(end),
            ) {
                (Ok(q), Ok(ps), Ok(pe)) => (q - ps).norm() <= (q - pe).norm(),
                _ => true,
            };
            let edge_name = labels.edge(edge_id).map(escape_text).unwrap_or_default();
            let edge = self.builder.add(format!(
                "EDGE_CURVE('{edge_name}',#{start_id},#{end_id},#{curve},{})",
                logical(same_sense)
            ));
            self.edge_ids.push(Some(edge));
            self.edge_curves.push(Some(base_curve));
        }
        self.face_ids = Vec::with_capacity(topo.len_faces());
        let all_faces_inverted = topo.len_faces() > 0
            && (0..topo.len_faces()).all(|index| {
                body.face(FaceId(index as u32))
                    .map(|geometry| !geometry.sense)
                    .unwrap_or(false)
            });
        for (index, &(surface, _, _)) in surface_ids.iter().enumerate() {
            let face = self.write_face(
                body,
                FaceId(index as u32),
                surface,
                all_faces_inverted,
                labels,
            )?;
            self.face_ids.push(face);
        }
        self.shell_refs.clear();
        self.shell_refs.resize_with(topo.len_shells(), || None);
        for index in 0..topo.len_shells() {
            let shell_id = ShellId(index as u32);
            let entity = self.write_shell(body, shell_id, labels)?;
            self.shell_refs[index] = Some(entity);
        }
        let mut items = Vec::new();
        let mut used_shells = Vec::new();
        for index in 0..topo.len_solids() {
            let solid_id = SolidId(index as u32);
            let solid = body
                .solid(solid_id)
                .map_err(|_| WriteError::Missing("solid"))?;
            let outer = self.shell_reference(solid.shell)?;
            used_shells.push(solid.shell);
            let solid_name = labels
                .solid(solid_id)
                .map(escape_text)
                .unwrap_or_else(|| escape_text(name));
            let item = if solid.voids.is_empty() {
                self.builder
                    .add(format!("MANIFOLD_SOLID_BREP('{solid_name}',#{outer})"))
            } else {
                let mut void_refs = Vec::with_capacity(solid.voids.len());
                for void in &solid.voids {
                    void_refs.push(self.shell_reference(*void)?);
                    used_shells.push(*void);
                }
                self.builder.add(format!(
                    "BREP_WITH_VOIDS('{solid_name}',#{outer},({}))",
                    refs(&void_refs)
                ))
            };
            self.solid_ids.push(item);
            items.push((item, true));
        }
        let free_shells: Vec<u64> = (0..topo.len_shells())
            .filter_map(|index| {
                let shell = ShellId(index as u32);
                (!used_shells.contains(&shell)).then(|| self.shell_reference(shell))
            })
            .collect::<Result<Vec<_>, _>>()?;
        if !free_shells.is_empty() {
            let item = self.builder.add(format!(
                "SHELL_BASED_SURFACE_MODEL('{}',({}))",
                escape_text(name),
                refs(&free_shells)
            ));
            items.push((item, false));
        }
        if face_only {
            let shell = self.builder.add(format!(
                "OPEN_SHELL('{}',({}))",
                escape_text(name),
                refs(&self.face_ids)
            ));
            let item = self.builder.add(format!(
                "SHELL_BASED_SURFACE_MODEL('{}',(#{shell}))",
                escape_text(name)
            ));
            items.push((item, false));
        }
        if items.is_empty() {
            return Err(WriteError::Invalid("body has no solid or shell"));
        }
        Ok(items)
    }

    fn write_groups(&mut self, groups: &[crate::source::BodyGroup]) -> Result<(), WriteError> {
        for group in groups {
            let mut ids = Vec::new();
            for member in &group.members {
                let id = match member {
                    crate::source::SourceTopology::Vertex(vertex) => {
                        self.vertex_ids.get(vertex.0 as usize).copied()
                    }
                    crate::source::SourceTopology::Edge(edge) => {
                        self.edge_ids.get(edge.0 as usize).copied().flatten()
                    }
                    crate::source::SourceTopology::Face(face) => {
                        self.face_ids.get(face.0 as usize).copied()
                    }
                    crate::source::SourceTopology::Shell(shell) => {
                        self.shell_reference(*shell).ok()
                    }
                    crate::source::SourceTopology::Solid(solid) => {
                        self.solid_ids.get(solid.0 as usize).copied()
                    }
                };
                if let Some(id) = id
                    && !ids.contains(&id)
                {
                    ids.push(id);
                }
            }
            if ids.is_empty() {
                continue;
            }
            validate_text(&group.name)?;
            if let Some(description) = &group.description {
                validate_text(description)?;
            }
            let description = match &group.description {
                Some(value) if !value.is_empty() => format!("'{}'", escape_text(value)),
                _ => "$".to_string(),
            };
            let group_id = self.builder.add(format!(
                "GROUP('{}',{description})",
                escape_text(&group.name)
            ));
            self.builder.add(format!(
                "APPLIED_GROUP_ASSIGNMENT(#{group_id},({}))",
                refs(&ids)
            ));
        }
        Ok(())
    }

    fn vertex_ref(&self, vertex: VertexId) -> Result<u64, WriteError> {
        self.vertex_ids
            .get(vertex.0 as usize)
            .copied()
            .ok_or(WriteError::Missing("vertex"))
    }

    /// Writes a face-less, shell-less body (loose curve geometry): edges
    /// become trimmed curves and isolated vertices points inside one
    /// `GEOMETRIC_CURVE_SET`.
    fn written_topology(
        &self,
        items: &[(u64, bool)],
        source: Option<&crate::source::BodySource>,
    ) -> Result<WrittenTopology, WriteError> {
        let shells = self
            .shell_refs
            .iter()
            .map(|entry| {
                entry
                    .as_ref()
                    .map(|shell| shell.reference)
                    .ok_or(WriteError::Missing("shell"))
            })
            .collect::<Result<Vec<_>, _>>()?;
        Ok(WrittenTopology {
            items: items.iter().map(|(id, _)| *id).collect(),
            vertices: self.vertex_ids.clone(),
            edges: self.edge_ids.clone(),
            faces: self.face_ids.clone(),
            shells,
            solids: self.solid_ids.clone(),
            face_surfaces: self.face_surfaces.clone(),
            vertex_points: self.vertex_points.clone(),
            edge_curves: self.edge_curves.clone(),
            source: source.cloned(),
        })
    }

    fn write_loose_geometric_set_body(
        &mut self,
        body: &Body,
        name: &str,
        labels: &crate::source::BodyLabels,
    ) -> Result<Vec<(u64, bool)>, WriteError> {
        let topo = body.topo();
        let mut items = Vec::new();
        let mut face_edges: BTreeSet<EdgeId> = BTreeSet::new();
        for face_index in 0..topo.len_faces() {
            let face_id = FaceId(face_index as u32);
            let face = body
                .face(face_id)
                .map_err(|_| WriteError::Missing("face geometry"))?;
            let (surface, _, _) = self.write_face_surface_with_flip(face, false)?;
            items.push(surface);
            if let Some(loops) = topo.face_loops(face_id) {
                for lp in loops {
                    for use_ in &lp.uses {
                        face_edges.insert(use_.edge);
                    }
                }
            }
        }
        let mut used_vertices: BTreeSet<VertexId> = BTreeSet::new();
        for &edge_id in &face_edges {
            if let (Some(start), Some(end)) = (topo.edge_start(edge_id), topo.edge_end(edge_id)) {
                used_vertices.insert(start);
                used_vertices.insert(end);
            }
        }
        for edge_index in 0..topo.len_edges() {
            let edge_id = EdgeId(edge_index as u32);
            if face_edges.contains(&edge_id) {
                continue;
            }
            let geometry = body
                .edge(edge_id)
                .map_err(|_| WriteError::Missing("edge geometry"))?;
            if geometry.degenerated {
                continue;
            }
            let curve = self.write_loose_curve_item(&geometry.curve, geometry.range)?;
            items.push(curve);
            if let (Some(start), Some(end)) = (topo.edge_start(edge_id), topo.edge_end(edge_id)) {
                used_vertices.insert(start);
                used_vertices.insert(end);
            }
        }
        for vertex_index in 0..topo.len_vertices() {
            let vertex = VertexId(vertex_index as u32);
            if used_vertices.contains(&vertex) {
                continue;
            }
            let point = body
                .point(vertex)
                .map_err(|_| WriteError::Missing("vertex point"))?;
            items.push(self.builder.point(point)?);
        }
        if items.is_empty() {
            return Err(WriteError::Invalid("body has no solid or shell"));
        }
        let loose_name = if name.is_empty() {
            labels.body.as_deref().unwrap_or("")
        } else {
            name
        };
        let id = self.builder.add(format!(
            "GEOMETRIC_SET('{}',({}))",
            escape_text(loose_name),
            refs(&items)
        ));
        Ok(vec![(id, false)])
    }

    fn write_loose_body(
        &mut self,
        body: &Body,
        name: &str,
    ) -> Result<Vec<(u64, bool)>, WriteError> {
        let topo = body.topo();
        let mut items = Vec::new();
        for edge_index in 0..topo.len_edges() {
            let edge_id = EdgeId(edge_index as u32);
            let geometry = body
                .edge(edge_id)
                .map_err(|_| WriteError::Missing("edge geometry"))?;
            if geometry.degenerated {
                continue;
            }
            let curve = self.write_loose_curve_item(&geometry.curve, geometry.range)?;
            items.push(curve);
        }
        let mut used_vertices: BTreeSet<VertexId> = BTreeSet::new();
        for edge_index in 0..topo.len_edges() {
            let edge_id = EdgeId(edge_index as u32);
            if let (Some(start), Some(end)) = (topo.edge_start(edge_id), topo.edge_end(edge_id)) {
                used_vertices.insert(start);
                used_vertices.insert(end);
            }
        }
        for vertex_index in 0..topo.len_vertices() {
            let vertex = VertexId(vertex_index as u32);
            if used_vertices.contains(&vertex) {
                continue;
            }
            let point = body
                .point(vertex)
                .map_err(|_| WriteError::Missing("vertex point"))?;
            items.push(self.builder.point(point)?);
        }
        if items.is_empty() {
            return Err(WriteError::Invalid("body has no solid or shell"));
        }
        let loose_name = escape_text(name);
        let id = self.builder.add(format!(
            "GEOMETRIC_CURVE_SET('{loose_name}',({}))",
            refs(&items)
        ));
        Ok(vec![(id, false)])
    }

    /// Writes one loose edge's carrier as a trimmed curve over the unwrapped
    /// basis (the reader rebuilds the edge from the trimmed segment).
    fn write_loose_curve_item(
        &mut self,
        curve: &Curve3,
        range: (f64, f64),
    ) -> Result<u64, WriteError> {
        let mut basis = curve;
        while let Curve3::Trimmed(trimmed) = basis {
            basis = &trimmed.basis;
        }
        let base = self.write_curve(basis)?;
        let factor = curve_written_parameter_factor(basis, self.builder.unit_scale);
        let u1 = self.builder.real(range.0 / factor)?;
        let u2 = self.builder.real(range.1 / factor)?;
        Ok(self.builder.add_dedup(format!(
            "TRIMMED_CURVE('',#{base},(PARAMETER_VALUE({u1})),(PARAMETER_VALUE({u2})),.T.,.PARAMETER.)"
        )))
    }

    /// The face's surface, wrapped in a rectangular trimmed surface when the
    /// face carries a natural parameter window. Without a window, a reversed
    /// loose face is wrapped in an oriented surface so the carrier keeps its
    /// sense; a plain face keeps the unwrapped carrier. A negative-angle cone
    /// is written with its axis reversed and positive angle, which reflects
    /// both surface parameters (`u' = 2*pi - u`, `v' = -v`); the returned
    /// flags describe that reflection for pcurve writers.
    fn write_face_surface_with_flip(
        &mut self,
        face: &ocad_brep::FaceGeometry,
        reverse_surface: bool,
    ) -> Result<(u64, bool, bool), WriteError> {
        let negative_cone = surface_is_negative_cone(&face.surface);
        // The file's frame is right-handed: a left-handed carrier is written
        // with its `u` turning the other way (its normal, which the face's
        // sense refers to, points away from the axis either way), and a
        // negative cone with its axis reversed, which reflects both
        // parameters.
        let reflect_u = negative_cone ^ surface_is_mirrored(&face.surface);
        let reflect_v = negative_cone;
        match face.window {
            Some((mut u1, mut u2, mut v1, mut v2)) => {
                let basis = self.write_surface(&face.surface)?;
                if reflect_u || reflect_v {
                    let (ruf, rus, rvf, rvs) =
                        surface_reflection_affine(&face.surface, reflect_u, reflect_v);
                    (u1, u2, v1, v2) = (
                        rus + ruf * u1,
                        rus + ruf * u2,
                        rvs + rvf * v1,
                        rvs + rvf * v2,
                    );
                }
                let (uf, vf) = pcurve_factors(&face.surface, self.builder.unit_scale);
                let (u1, u2, v1, v2) = (u1 / uf, u2 / uf, v1 / vf, v2 / vf);
                let bounds = self.reals(&[u1, u2, v1, v2])?;
                let (periodic_u, periodic_v) = surface_parameter_periodicity(&face.surface);
                let (u_sense, v_sense) = if reverse_surface {
                    let u_sense = if periodic_u { false } else { u2 <= u1 };
                    let v_sense = if periodic_v { true } else { v2 > v1 };
                    (u_sense, v_sense)
                } else {
                    let u_sense = if periodic_u { true } else { u2 > u1 };
                    let v_sense = if periodic_v { true } else { v2 > v1 };
                    (u_sense, v_sense)
                };
                let reverse_u = trimmed_axis_flip(periodic_u, u_sense, u1, u2) ^ reflect_u;
                let reverse_v = trimmed_axis_flip(periodic_v, v_sense, v1, v2) ^ reflect_v;
                Ok((
                    self.builder.add_dedup(format!(
                        "RECTANGULAR_TRIMMED_SURFACE('',#{basis},{bounds},{},{})",
                        logical(u_sense),
                        logical(v_sense)
                    )),
                    reverse_u,
                    reverse_v,
                ))
            }
            None if reverse_surface => {
                if self.schema == StepSchema::Ap203 {
                    return Err(WriteError::UnsupportedGeometry(
                        "oriented surface requires AP214 or AP242",
                    ));
                }
                Ok((
                    self.write_oriented_surface(&face.surface)?,
                    reflect_u,
                    reflect_v,
                ))
            }
            None => Ok((self.write_surface(&face.surface)?, reflect_u, reflect_v)),
        }
    }

    /// Writes every face-edge pcurve and groups the `PCURVE` entity ids by
    /// edge. A seam edge gets one pcurve per loop-use direction; the
    /// canonical (forward) branch is listed first.
    fn write_pcurves(
        &mut self,
        body: &Body,
        surface_ids: &[(u64, bool, bool)],
    ) -> Result<BTreeMap<EdgeId, Vec<PcurveEntry>>, WriteError> {
        let mut by_edge: BTreeMap<EdgeId, Vec<PcurveEntry>> = BTreeMap::new();
        for (index, &(surface, reverse_u, reverse_v)) in surface_ids.iter().enumerate() {
            let face_id = FaceId(index as u32);
            let face = body
                .face(face_id)
                .map_err(|_| WriteError::Missing("face geometry"))?;
            let Some(loops) = body.topo().face_loops(face_id) else {
                continue;
            };
            for lp in loops {
                for use_ in &lp.uses {
                    let Some(pcurve) = body.face_pcurve_for_use(face_id, use_.edge, use_.sense)
                    else {
                        continue;
                    };
                    let Some(curve) =
                        self.write_pcurve_curve(pcurve, &face.surface, reverse_u, reverse_v)?
                    else {
                        continue;
                    };
                    let representation = self.builder.add_dedup(format!(
                        "DEFINITIONAL_REPRESENTATION('',(#{curve}),#{})",
                        self.context_2d
                    ));
                    let entity = self
                        .builder
                        .add_dedup(format!("PCURVE('',#{surface},#{representation})"));
                    let entry = PcurveEntry {
                        pcurve: entity,
                        surface,
                        forward: use_.sense.is_forward(),
                    };
                    let entries = by_edge.entry(use_.edge).or_default();
                    if !entries.iter().any(|e| e.pcurve == entry.pcurve) {
                        entries.push(entry);
                    }
                }
            }
        }
        for entries in by_edge.values_mut() {
            entries.sort_by_key(|e| !e.forward);
        }
        Ok(by_edge)
    }

    /// A pcurve's 2D carrier in file parameter units: the kernel parameter
    /// values divided by the surface's parameter factors. `None` for a
    /// plane's circle or ellipse that turns clockwise in its own frame: a
    /// file's two-dimensional placement is right-handed, so the curve would
    /// read back turning the other way, and a plane's own parameters place
    /// the edge without it.
    fn write_pcurve_curve(
        &mut self,
        pcurve: &ocad_brep::Pcurve,
        surface: &Surface,
        reverse_u: bool,
        reverse_v: bool,
    ) -> Result<Option<u64>, WriteError> {
        let (uf, vf) = pcurve_factors(surface, self.builder.unit_scale);
        let reflected;
        let curve = if reverse_u || reverse_v {
            let (ruf, rus, rvf, rvs) = surface_reflection_affine(surface, reverse_u, reverse_v);
            reflected =
                crate::brep::transform_pcurve(&pcurve.curve, ruf, rus, rvf, rvs, pcurve.range)
                    .ok_or(WriteError::UnsupportedGeometry(
                        "reversed pcurve reflection",
                    ))?;
            &reflected
        } else {
            &pcurve.curve
        };
        if matches!(surface, Surface::Plane(_)) && turns_clockwise(curve) {
            return Ok(None);
        }
        self.write_curve2(curve, (uf, vf), pcurve.range).map(Some)
    }

    /// A 2D carrier. Lines are written as degree-1 B-spline segments so the
    /// reader's linear re-base is exact for any parameter window; conics use
    /// a 2D axis placement.
    fn write_curve2(
        &mut self,
        curve: &Curve2,
        factors: (f64, f64),
        range: (f64, f64),
    ) -> Result<u64, WriteError> {
        let (uf, vf) = factors;
        let scale = |p: Point2<f64>| Point2::new(p.x / uf, p.y / vf);
        match curve {
            Curve2::Line(line) => {
                let a = line.point(range.0);
                let b = line.point(range.1);
                self.write_linear_segment(scale(a), scale(b), range)
            }
            Curve2::Circle(circle) => {
                let center = scale(circle.center());
                let x = circle.x_dir();
                let y = circle.y_dir();
                let rx = circle.radius() / uf;
                let ry = circle.radius() / vf;
                self.write_conic2(center, x, y, rx, ry)
            }
            Curve2::Ellipse(ellipse) => {
                let center = scale(ellipse.center());
                let x = ellipse.x_dir();
                let y = ellipse.y_dir();
                let rx = ellipse.major_radius() / uf;
                let ry = ellipse.minor_radius() / vf;
                self.write_conic2(center, x, y, rx, ry)
            }
            Curve2::Spline(spline) => {
                let controls: Vec<Vector4<f64>> = spline
                    .controls()
                    .iter()
                    .map(|c| Vector4::new(c.x / uf, c.y / vf, 0.0, c.w))
                    .collect();
                let scaled = ocad_geom::BSplineCurve::try_new(
                    spline.degree(),
                    spline.knots().to_vec(),
                    controls,
                )
                .map_err(|_| WriteError::Invalid("scaled pcurve spline"))?;
                self.write_bspline_curve2(&scaled)
            }
            Curve2::Trimmed(trimmed) => {
                // The trimmed carrier evaluates as its basis over the same
                // parameters, so the basis alone is the co-parameterized
                // curve; the edge vertices carry the trim.
                self.write_curve2(&trimmed.basis, factors, range)
            }
            // Conic pcurves stay exact under a uniform axis scale (vertex /
            // center and focal / radii scale, the parabola's length
            // parameter and the hyperbola's dimensionless angle keep their
            // meaning); an anisotropic scale is not the same conic, so it
            // stays an honest refusal.
            Curve2::Parabola(parabola) => {
                if (uf - vf).abs() > 1e-12 * uf.abs().max(vf.abs()).max(1.0) {
                    return Err(WriteError::UnsupportedGeometry("parabola pcurve scale"));
                }
                let vertex = scale(parabola.vertex());
                let placement = self.builder.axis2_2d(vertex, parabola.x_dir())?;
                let focal = self.builder.real(parabola.focal() / uf)?;
                Ok(self
                    .builder
                    .add_dedup(format!("PARABOLA('',#{placement},{focal})")))
            }
            Curve2::Hyperbola(hyperbola) => {
                if (uf - vf).abs() > 1e-12 * uf.abs().max(vf.abs()).max(1.0) {
                    return Err(WriteError::UnsupportedGeometry("hyperbola pcurve scale"));
                }
                let center = scale(hyperbola.center());
                let placement = self.builder.axis2_2d(center, hyperbola.x_dir())?;
                let semi = self.builder.real(hyperbola.major_radius() / uf)?;
                let imag = self.builder.real(hyperbola.minor_radius() / uf)?;
                Ok(self
                    .builder
                    .add_dedup(format!("HYPERBOLA('',#{placement},{semi},{imag})")))
            }
            Curve2::Offset(offset) => {
                if (uf - vf).abs() > 1e-12 * uf.abs().max(vf.abs()).max(1.0) {
                    return Err(WriteError::UnsupportedGeometry("offset pcurve scale"));
                }
                let basis = self.write_curve2(&offset.basis, factors, range)?;
                // STEP's left normal is the negative of the kernel carrier's
                // clockwise normal.
                let distance = self.builder.real(-offset.distance / uf)?;
                Ok(self
                    .builder
                    .add_dedup(format!("OFFSET_CURVE_2D('',#{basis},{distance},.F.)")))
            }
        }
    }

    fn write_linear_segment(
        &mut self,
        a: Point2<f64>,
        b: Point2<f64>,
        range: (f64, f64),
    ) -> Result<u64, WriteError> {
        let pa = self.builder.point2(a)?;
        let pb = self.builder.point2(b)?;
        let (lo, hi) = (range.0.min(range.1), range.0.max(range.1));
        let k0 = self.builder.real(lo)?;
        let k1 = self.builder.real(hi)?;
        Ok(self.builder.add_dedup(format!(
            "B_SPLINE_CURVE_WITH_KNOTS('',1,(#{pa},#{pb}),.UNSPECIFIED.,.F.,.F.,(2,2),({k0},{k1}),.PIECEWISE_BEZIER_KNOTS.)"
        )))
    }

    fn write_conic2(
        &mut self,
        center: Point2<f64>,
        x: Vector2<f64>,
        y: Vector2<f64>,
        rx: f64,
        ry: f64,
    ) -> Result<u64, WriteError> {
        // STEP conics are major/minor ordered; keep the frame on the major
        // axis so the reader does not swap and rotate the parameterization.
        let (x, major, minor) = if rx >= ry { (x, rx, ry) } else { (y, ry, rx) };
        let placement = self.builder.axis2_2d(center, x)?;
        let major = self.builder.real(major)?;
        let minor = self.builder.real(minor)?;
        if (rx - ry).abs() <= 1e-12 * rx.abs().max(ry.abs()).max(1.0) {
            Ok(self
                .builder
                .add_dedup(format!("CIRCLE('',#{placement},{major})")))
        } else {
            Ok(self
                .builder
                .add_dedup(format!("ELLIPSE('',#{placement},{major},{minor})")))
        }
    }

    fn write_bspline_curve2(&mut self, curve: &ocad_geom::BSplineCurve) -> Result<u64, WriteError> {
        let controls = curve.controls();
        let mut point_refs = Vec::with_capacity(controls.len());
        for control in controls {
            let point = self.builder.point2(Point2::new(control.x, control.y))?;
            point_refs.push(point);
        }
        let controls_text = refs(&point_refs);
        if polyline_controls(curve).is_some() {
            return Ok(self
                .builder
                .add_dedup(format!("POLYLINE('',({controls_text}))")));
        }
        let (distinct, mults) = knot_mults(curve.knots());
        let mults_text = ints(&mults);
        let knots_text = self.reals(&distinct)?;
        let knot_spec = knot_form(curve.degree(), curve.knots()).token();
        let rational = controls.iter().any(|c| c.w != 1.0);
        if rational {
            let weights = self.reals(&controls.iter().map(|c| c.w).collect::<Vec<_>>())?;
            Ok(self.builder.add_dedup(format!(
                "(BOUNDED_CURVE() B_SPLINE_CURVE({},({controls_text}),.UNSPECIFIED.,.F.,.F.) B_SPLINE_CURVE_WITH_KNOTS(({mults_text}),({knots_text}),{knot_spec}) CURVE() GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE(({weights})) REPRESENTATION_ITEM(''))",
                curve.degree()
            )))
        } else {
            Ok(self.builder.add_dedup(format!(
                "B_SPLINE_CURVE_WITH_KNOTS('',{},({controls_text}),.UNSPECIFIED.,.F.,.F.,({mults_text}),({knots_text}),{knot_spec})",
                curve.degree()
            )))
        }
    }

    fn write_face(
        &mut self,
        body: &Body,
        face_id: FaceId,
        surface: u64,
        all_faces_inverted: bool,
        labels: &crate::source::BodyLabels,
    ) -> Result<u64, WriteError> {
        let geometry = body
            .face(face_id)
            .map_err(|_| WriteError::Missing("face geometry"))?;
        let loops = body
            .topo()
            .face_loops(face_id)
            .ok_or(WriteError::Missing("face loops"))?;
        let face_sense = geometry.sense;
        // The reader reverses loops on a globally inverted cylinder/cone
        // shell because latitude loops have no signed uv area to renormalize.
        // Writing those bounds inverted cancels that pass on re-read, keeping
        // the bound orientation of a reversed face.
        let parity_flip = all_faces_inverted
            && !face_sense
            && matches!(geometry.surface, Surface::Cylinder(_) | Surface::Cone(_));
        let bound_orientation = logical(!parity_flip);
        let mut bounds = Vec::with_capacity(loops.len());
        for (index, lp) in loops.iter().enumerate() {
            let mut regular = Vec::new();
            let mut degenerate_vertices = Vec::new();
            for use_ in &lp.uses {
                let edge_geometry = body
                    .edge(use_.edge)
                    .map_err(|_| WriteError::Missing("edge geometry"))?;
                if edge_geometry.degenerated {
                    let vertex = body
                        .topo()
                        .edge_start(use_.edge)
                        .ok_or(WriteError::Missing("edge start"))?;
                    degenerate_vertices.push(self.vertex_ref(vertex)?);
                } else {
                    regular.push(use_);
                }
            }
            let regular_bound = !regular.is_empty();
            if regular_bound {
                let loop_id = self.edge_loop(&regular)?;
                let keyword = if is_outer_loop(&geometry.outer, index) {
                    "FACE_OUTER_BOUND"
                } else {
                    "FACE_BOUND"
                };
                bounds.push(
                    self.builder
                        .add(format!("{keyword}('',#{loop_id},{bound_orientation})")),
                );
            }
            for (vertex_index, vertex) in degenerate_vertices.into_iter().enumerate() {
                let vertex_loop = self.builder.add(format!("VERTEX_LOOP('',#{vertex})"));
                let outer =
                    is_outer_loop(&geometry.outer, index) && !regular_bound && vertex_index == 0;
                let keyword = if outer {
                    "FACE_OUTER_BOUND"
                } else {
                    "FACE_BOUND"
                };
                bounds.push(
                    self.builder
                        .add(format!("{keyword}('',#{vertex_loop},{bound_orientation})")),
                );
            }
        }
        let face_name = labels.face(face_id).map(escape_text).unwrap_or_default();
        Ok(self.builder.add(format!(
            "ADVANCED_FACE('{face_name}',({}),#{surface},{})",
            refs(&bounds),
            logical(face_sense)
        )))
    }

    fn edge_loop(&mut self, uses: &[&ocad_topo::EdgeUse]) -> Result<u64, WriteError> {
        let mut oriented = Vec::with_capacity(uses.len());
        for use_ in uses {
            let edge = self
                .edge_ids
                .get(use_.edge.0 as usize)
                .copied()
                .flatten()
                .ok_or(WriteError::Missing("edge curve"))?;
            let oriented_edge = self.builder.add(format!(
                "ORIENTED_EDGE('',*,*,#{edge},{})",
                logical(use_.sense.is_forward())
            ));
            oriented.push(oriented_edge);
        }
        Ok(self
            .builder
            .add(format!("EDGE_LOOP('',({}))", refs(&oriented))))
    }

    fn write_shell(
        &mut self,
        body: &Body,
        shell_id: ShellId,
        labels: &crate::source::BodyLabels,
    ) -> Result<ShellEntity, WriteError> {
        let faces = body
            .topo()
            .shell_faces(shell_id)
            .ok_or(WriteError::Missing("shell faces"))?;
        let mut reversed = None;
        let mut face_refs = Vec::with_capacity(faces.len());
        for use_ in faces {
            let face = self
                .face_ids
                .get(use_.face.0 as usize)
                .copied()
                .ok_or(WriteError::Missing("face"))?;
            let is_reversed = !use_.sense.is_forward();
            if let Some(previous) = reversed {
                if previous != is_reversed {
                    return Err(WriteError::Invalid("mixed shell face orientation"));
                }
            } else {
                reversed = Some(is_reversed);
            }
            face_refs.push(face);
        }
        let closed = shell_is_closed(body, faces.iter().map(|f| f.face))?;
        let keyword = if closed { "CLOSED_SHELL" } else { "OPEN_SHELL" };
        let shell_name = labels.shell(shell_id).map(escape_text).unwrap_or_default();
        let base = self
            .builder
            .add(format!("{keyword}('{shell_name}',({}))", refs(&face_refs)));
        let reference = if reversed.unwrap_or(false) && !faces.is_empty() {
            let oriented_keyword = if closed {
                "ORIENTED_CLOSED_SHELL"
            } else {
                "ORIENTED_OPEN_SHELL"
            };
            self.builder
                .add(format!("{oriented_keyword}('',*,#{base},.F.)"))
        } else {
            base
        };
        Ok(ShellEntity { reference })
    }

    fn shell_reference(&self, shell_id: ShellId) -> Result<u64, WriteError> {
        self.shell_refs
            .get(shell_id.0 as usize)
            .and_then(|s| s.as_ref())
            .map(|s| s.reference)
            .ok_or(WriteError::Missing("shell"))
    }

    fn write_curve(&mut self, curve: &Curve3) -> Result<u64, WriteError> {
        match curve {
            Curve3::Line(line) => {
                let origin = self.builder.point(line.origin())?;
                let vector = self.builder.vector(line.derivative(), 1.0)?;
                Ok(self
                    .builder
                    .add_dedup(format!("LINE('',#{origin},#{vector})")))
            }
            Curve3::Circle(circle) => {
                let placement =
                    self.builder
                        .axis2(circle.center(), circle.normal(), circle.x_dir())?;
                let radius = self.builder.length_real(circle.radius())?;
                Ok(self
                    .builder
                    .add_dedup(format!("CIRCLE('',#{placement},{radius})")))
            }
            Curve3::Ellipse(ellipse) => {
                let placement =
                    self.builder
                        .axis2(ellipse.center(), ellipse.normal(), ellipse.x_dir())?;
                let axis1 = self.builder.length_real(ellipse.major_radius())?;
                let axis2 = self.builder.length_real(ellipse.minor_radius())?;
                Ok(self
                    .builder
                    .add_dedup(format!("ELLIPSE('',#{placement},{axis1},{axis2})")))
            }
            Curve3::Parabola(parabola) => {
                // The placement origin is the vertex, z the plane normal,
                // x the focal axis.
                let placement =
                    self.builder
                        .axis2(parabola.vertex(), parabola.normal(), parabola.x_dir())?;
                let focal = self.builder.length_real(parabola.focal())?;
                Ok(self
                    .builder
                    .add_dedup(format!("PARABOLA('',#{placement},{focal})")))
            }
            Curve3::Hyperbola(hyperbola) => {
                let normal = hyperbola.x_dir().cross(&hyperbola.y_dir());
                let placement =
                    self.builder
                        .axis2(hyperbola.center(), normal, hyperbola.x_dir())?;
                let semi = self.builder.length_real(hyperbola.major_radius())?;
                let imag = self.builder.length_real(hyperbola.minor_radius())?;
                Ok(self
                    .builder
                    .add_dedup(format!("HYPERBOLA('',#{placement},{semi},{imag})")))
            }
            Curve3::Spline(spline) => self.write_bspline_curve(spline),
            Curve3::Trimmed(trimmed) => {
                let basis = self.write_curve(&trimmed.basis)?;
                let parameter =
                    curve_written_parameter_factor(&trimmed.basis, self.builder.unit_scale);
                let u1 = self.builder.real(trimmed.u1 / parameter)?;
                let u2 = self.builder.real(trimmed.u2 / parameter)?;
                Ok(self.builder.add_dedup(format!(
                    "TRIMMED_CURVE('',#{basis},(PARAMETER_VALUE({u1})),(PARAMETER_VALUE({u2})),{},.PARAMETER.)",
                    logical(trimmed.sense)
                )))
            }
            Curve3::Offset(offset) => {
                let basis = self.write_curve(&offset.basis)?;
                // STEP's ref_direction x tangent is the negative of the
                // kernel carrier's tangent x ref_direction.
                let distance = self.builder.length_real(-offset.distance)?;
                let direction = self.builder.direction(offset.ref_dir)?;
                Ok(self.builder.add_dedup(format!(
                    "OFFSET_CURVE_3D('',#{basis},{distance},.F.,#{direction})"
                )))
            }
        }
    }

    fn write_bspline_curve(&mut self, curve: &ocad_geom::BSplineCurve) -> Result<u64, WriteError> {
        let controls = curve.controls();
        let mut point_refs = Vec::with_capacity(controls.len());
        for control in controls {
            let point = self
                .builder
                .point(Point3::new(control.x, control.y, control.z))?;
            point_refs.push(point);
        }
        let controls_text = refs(&point_refs);
        if polyline_controls(curve).is_some() {
            return Ok(self
                .builder
                .add_dedup(format!("POLYLINE('',({controls_text}))")));
        }
        let (distinct, mults) = knot_mults(curve.knots());
        let mults_text = ints(&mults);
        let knots_text = self.reals(&distinct)?;
        let knot_spec = knot_form(curve.degree(), curve.knots()).token();
        let rational = controls.iter().any(|c| c.w != 1.0);
        if rational {
            let weights = self.reals(&controls.iter().map(|c| c.w).collect::<Vec<_>>())?;
            Ok(self.builder.add_dedup(format!(
                "(BOUNDED_CURVE() B_SPLINE_CURVE({},({controls_text}),.UNSPECIFIED.,.F.,.F.) B_SPLINE_CURVE_WITH_KNOTS(({mults_text}),({knots_text}),{knot_spec}) CURVE() GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE(({weights})) REPRESENTATION_ITEM(''))",
                curve.degree()
            )))
        } else {
            Ok(self.builder.add_dedup(format!(
                "B_SPLINE_CURVE_WITH_KNOTS('',{},({controls_text}),.UNSPECIFIED.,.F.,.F.,({mults_text}),({knots_text}),{knot_spec})",
                curve.degree()
            )))
        }
    }

    fn write_surface(&mut self, surface: &Surface) -> Result<u64, WriteError> {
        match self.surface_parts(surface)? {
            SurfaceParts::Simple {
                keyword,
                attributes,
            } => Ok(self
                .builder
                .add_dedup(format!("{keyword}('',{attributes})"))),
            SurfaceParts::Spline(parts) => self.write_spline_surface_groups(&parts, false),
        }
    }

    /// Writes a surface whose parameterization normal is the reverse of the
    /// kernel carrier's, as an `ORIENTED_SURFACE` complex instance. Loose
    /// faces without a parameter window have no other STEP place to carry
    /// their reversed sense.
    fn write_oriented_surface(&mut self, surface: &Surface) -> Result<u64, WriteError> {
        match self.surface_parts(surface)? {
            SurfaceParts::Simple {
                keyword,
                attributes,
            } => Ok(self.builder.add_dedup(format!(
                "(ORIENTED_SURFACE(.F.) {keyword}({attributes}) SURFACE() GEOMETRIC_REPRESENTATION_ITEM() REPRESENTATION_ITEM(''))"
            ))),
            SurfaceParts::Spline(parts) => self.write_spline_surface_groups(&parts, true),
        }
    }

    /// The carrier's keyword and attributes, or its spline group fields. The
    /// attributes exclude the inherited `name` slot so the same material can
    /// form a simple entity or a complex oriented-surface group.
    fn surface_parts(&mut self, surface: &Surface) -> Result<SurfaceParts, WriteError> {
        Ok(match surface {
            Surface::Plane(plane) => {
                let placement =
                    self.builder
                        .axis2(plane.origin(), plane.normal(), plane.u_dir())?;
                SurfaceParts::Simple {
                    keyword: "PLANE",
                    attributes: format!("#{placement}"),
                }
            }
            Surface::Cylinder(cylinder) => {
                let placement =
                    self.builder
                        .axis2(cylinder.origin(), cylinder.axis(), cylinder.x_dir())?;
                let radius = self.builder.length_real(cylinder.radius())?;
                SurfaceParts::Simple {
                    keyword: "CYLINDRICAL_SURFACE",
                    attributes: format!("#{placement},{radius}"),
                }
            }
            Surface::Cone(cone) => {
                let negative = cone.semi_angle() < 0.0;
                let axis = if negative { -cone.axis() } else { cone.axis() };
                let placement = self.builder.axis2(cone.apex(), axis, cone.x_dir())?;
                let radius = self.builder.length_real(0.0)?;
                let angle = self.builder.real(cone.semi_angle().abs())?;
                SurfaceParts::Simple {
                    keyword: "CONICAL_SURFACE",
                    attributes: format!("#{placement},{radius},{angle}"),
                }
            }
            Surface::Sphere(sphere) => {
                let placement =
                    self.builder
                        .axis2(sphere.center(), sphere.z_dir(), sphere.x_dir())?;
                let radius = self.builder.length_real(sphere.radius())?;
                SurfaceParts::Simple {
                    keyword: "SPHERICAL_SURFACE",
                    attributes: format!("#{placement},{radius}"),
                }
            }
            Surface::Torus(torus) => {
                let placement = self
                    .builder
                    .axis2(torus.center(), torus.z_dir(), torus.x_dir())?;
                let major = self.builder.length_real(torus.major_radius())?;
                let minor = self.builder.length_real(torus.minor_radius())?;
                // A self-intersecting torus selects its outer sheet explicitly;
                // the kernel torus carrier is the outer sheet.
                if torus.major_radius() < torus.minor_radius() {
                    SurfaceParts::Simple {
                        keyword: "DEGENERATE_TOROIDAL_SURFACE",
                        attributes: format!("#{placement},{major},{minor},.T."),
                    }
                } else {
                    SurfaceParts::Simple {
                        keyword: "TOROIDAL_SURFACE",
                        attributes: format!("#{placement},{major},{minor}"),
                    }
                }
            }
            Surface::Spline(spline) => SurfaceParts::Spline(self.spline_surface_groups(spline)?),
            Surface::Revolution(revolution) => {
                let basis = self.write_curve(&revolution.basis)?;
                let axis = self.builder.axis1(revolution.origin, revolution.dir)?;
                SurfaceParts::Simple {
                    keyword: "SURFACE_OF_REVOLUTION",
                    attributes: format!("#{basis},#{axis}"),
                }
            }
            Surface::Extrusion(extrusion) => {
                let basis = self.write_curve(&extrusion.basis)?;
                let direction = self.builder.vector(extrusion.dir, 1.0)?;
                SurfaceParts::Simple {
                    keyword: "SURFACE_OF_LINEAR_EXTRUSION",
                    attributes: format!("#{basis},#{direction}"),
                }
            }
            Surface::Offset(offset) => {
                let basis = self.write_surface(&offset.basis)?;
                let distance = self.builder.length_real(offset.distance)?;
                // The flag says nothing the geometry does not carry, so the
                // written value is unset.
                SurfaceParts::Simple {
                    keyword: "OFFSET_SURFACE",
                    attributes: format!("#{basis},{distance},.F."),
                }
            }
        })
    }

    #[cfg(test)]
    fn write_bspline_surface(
        &mut self,
        surface: &ocad_geom::BSplineSurface,
    ) -> Result<u64, WriteError> {
        let parts = self.spline_surface_groups(surface)?;
        self.write_spline_surface_groups(&parts, false)
    }

    fn spline_surface_groups(
        &mut self,
        surface: &ocad_geom::BSplineSurface,
    ) -> Result<BSplineSurfaceGroups, WriteError> {
        let controls = surface.controls();
        let (n_u, n_v) = (surface.n_u(), surface.n_v());
        let mut row_refs = Vec::with_capacity(n_u);
        for i in 0..n_u {
            let mut row = Vec::with_capacity(n_v);
            for j in 0..n_v {
                let control = &controls[j * n_u + i];
                let point = self
                    .builder
                    .point(Point3::new(control.x, control.y, control.z))?;
                row.push(point);
            }
            row_refs.push(row);
        }
        let rows = row_refs
            .iter()
            .map(|row| format!("({})", refs(row)))
            .collect::<Vec<_>>()
            .join(",");
        let (u_distinct, u_mults) = knot_mults(surface.knots_u());
        let (v_distinct, v_mults) = knot_mults(surface.knots_v());
        let u_mults = ints(&u_mults);
        let v_mults = ints(&v_mults);
        let u_knots = self.reals(&u_distinct)?;
        let v_knots = self.reals(&v_distinct)?;
        let weights = if controls.iter().any(|c| c.w != 1.0) {
            Some(
                (0..n_u)
                    .map(|i| {
                        let row: Vec<f64> = (0..n_v).map(|j| controls[j * n_u + i].w).collect();
                        Ok(format!("({})", self.reals(&row)?))
                    })
                    .collect::<Result<Vec<_>, WriteError>>()?
                    .join(","),
            )
        } else {
            None
        };
        let knot_spec = surface_knot_spec(surface);
        Ok(BSplineSurfaceGroups {
            degree_u: surface.degree_u(),
            degree_v: surface.degree_v(),
            rows,
            u_mults,
            v_mults,
            u_knots,
            v_knots,
            knot_spec,
            weights,
        })
    }

    fn write_spline_surface_groups(
        &mut self,
        parts: &BSplineSurfaceGroups,
        oriented: bool,
    ) -> Result<u64, WriteError> {
        if oriented || parts.weights.is_some() {
            let rational = parts
                .weights
                .as_ref()
                .map(|weights| format!(" RATIONAL_B_SPLINE_SURFACE(({weights}))"))
                .unwrap_or_default();
            let orientation = if oriented {
                " ORIENTED_SURFACE(.F.)"
            } else {
                ""
            };
            Ok(self.builder.add_dedup(format!(
                "(BOUNDED_SURFACE() B_SPLINE_SURFACE({},{},({}),.UNSPECIFIED.,.F.,.F.,.F.) B_SPLINE_SURFACE_WITH_KNOTS(({}),({}),({}),({}),{}) GEOMETRIC_REPRESENTATION_ITEM(){orientation}{rational} REPRESENTATION_ITEM('') SURFACE())",
                parts.degree_u,
                parts.degree_v,
                parts.rows,
                parts.u_mults,
                parts.v_mults,
                parts.u_knots,
                parts.v_knots,
                parts.knot_spec
            )))
        } else {
            Ok(self.builder.add_dedup(format!(
                "B_SPLINE_SURFACE_WITH_KNOTS('',{},{},({}),.UNSPECIFIED.,.F.,.F.,.F.,({}),({}),({}),({}),{})",
                parts.degree_u,
                parts.degree_v,
                parts.rows,
                parts.u_mults,
                parts.v_mults,
                parts.u_knots,
                parts.v_knots,
                parts.knot_spec
            )))
        }
    }

    fn reals(&self, values: &[f64]) -> Result<String, WriteError> {
        values
            .iter()
            .map(|&value| real(value))
            .collect::<Result<Vec<_>, WriteError>>()
            .map(|parts| parts.join(","))
    }
}

/// Whether the carrier's frame is left-handed relative to its axis: the
/// reader reconstructs a right-handed placement frame, so the surface
/// parameterization is mirrored about the axis.
#[cfg(test)]
fn surface_left_handed(surface: &Surface) -> bool {
    match surface {
        Surface::Cylinder(c) => c.x_dir().cross(&c.y_dir()).dot(&c.axis()) < 0.0,
        Surface::Cone(c) => c.x_dir().cross(&c.y_dir()).dot(&c.axis()) < 0.0,
        Surface::Sphere(s) => s.x_dir().cross(&s.y_dir()).dot(&s.z_dir()) < 0.0,
        Surface::Torus(t) => t.x_dir().cross(&t.y_dir()).dot(&t.z_dir()) < 0.0,
        _ => false,
    }
}

/// Whether a kernel curve's parameterization is periodic (circle/ellipse
/// or an offset over one), matching the reader's trimmed-surface sense rule.
fn curve_parameter_periodic(curve: &ocad_brep::Curve3) -> bool {
    match curve {
        ocad_brep::Curve3::Circle(_) | ocad_brep::Curve3::Ellipse(_) => true,
        ocad_brep::Curve3::Offset(offset) => curve_parameter_periodic(&offset.basis),
        _ => false,
    }
}

/// The `(u, v)` parameter periodicities of a kernel surface.
fn surface_parameter_periodicity(surface: &Surface) -> (bool, bool) {
    match surface {
        Surface::Plane(_) | Surface::Spline(_) => (false, false),
        Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) => (true, false),
        Surface::Torus(_) => (true, true),
        Surface::Revolution(revolution) => (true, curve_parameter_periodic(&revolution.basis)),
        Surface::Extrusion(extrusion) => (curve_parameter_periodic(&extrusion.basis), false),
        Surface::Offset(offset) => surface_parameter_periodicity(&offset.basis),
    }
}

/// Whether the kernel carrier is a cone opening against its axis, which
/// cannot be written as a STEP semi-angle; its canonical form reverses the
/// axis and reflects both surface parameters.
/// Whether an elementary carrier's frame is left-handed (`x × y` against
/// its axis): a file's placement can only be right-handed, so such a
/// carrier is written with `u` turning the other way, and its pcurves
/// with it. Offset carriers are left as they are.
fn surface_is_mirrored(surface: &Surface) -> bool {
    match surface {
        Surface::Cylinder(c) => c.x_dir().cross(&c.y_dir()).dot(&c.axis()) < 0.0,
        Surface::Cone(c) => c.x_dir().cross(&c.y_dir()).dot(&c.axis()) < 0.0,
        Surface::Sphere(s) => s.x_dir().cross(&s.y_dir()).dot(&s.z_dir()) < 0.0,
        Surface::Torus(s) => s.x_dir().cross(&s.y_dir()).dot(&s.z_dir()) < 0.0,
        _ => false,
    }
}

fn surface_is_negative_cone(surface: &Surface) -> bool {
    match surface {
        Surface::Cone(cone) => cone.semi_angle() < 0.0,
        Surface::Offset(offset) => surface_is_negative_cone(&offset.basis),
        _ => false,
    }
}

/// The constant of a kernel curve's reversed-parameter relation
/// `t' = center - t` (lines and parabolas negate around zero, circles and
/// ellipses mirror around one turn, splines mirror their knot domain, and
/// trimmed/offset carriers delegate to their basis).
fn kernel_curve_reversal_center(curve: &Curve3) -> f64 {
    match curve {
        Curve3::Line(_) | Curve3::Parabola(_) | Curve3::Hyperbola(_) => 0.0,
        Curve3::Circle(_) | Curve3::Ellipse(_) => std::f64::consts::TAU,
        Curve3::Spline(spline) => {
            let (a, b) = spline.domain();
            a + b
        }
        Curve3::Trimmed(trimmed) => kernel_curve_reversal_center(&trimmed.basis),
        Curve3::Offset(offset) => kernel_curve_reversal_center(&offset.basis),
    }
}

fn surface_u_reversal_center(surface: &Surface) -> f64 {
    match surface {
        Surface::Plane(_) => 0.0,
        Surface::Cylinder(_)
        | Surface::Cone(_)
        | Surface::Sphere(_)
        | Surface::Torus(_)
        | Surface::Revolution(_) => std::f64::consts::TAU,
        Surface::Spline(spline) => {
            let ((u0, u1), _) = spline.domain();
            u0 + u1
        }
        Surface::Extrusion(extrusion) => kernel_curve_reversal_center(&extrusion.basis),
        Surface::Offset(offset) => surface_u_reversal_center(&offset.basis),
    }
}

fn surface_v_reversal_center(surface: &Surface) -> f64 {
    match surface {
        Surface::Plane(_)
        | Surface::Cylinder(_)
        | Surface::Cone(_)
        | Surface::Sphere(_)
        | Surface::Extrusion(_) => 0.0,
        Surface::Torus(_) => std::f64::consts::TAU,
        Surface::Revolution(revolution) => kernel_curve_reversal_center(&revolution.basis),
        Surface::Spline(spline) => {
            let (_, (v0, v1)) = spline.domain();
            v0 + v1
        }
        Surface::Offset(offset) => surface_v_reversal_center(&offset.basis),
    }
}

/// The affine reflection of kernel surface parameters matching a reversed
/// trimmed-surface axis, as `(uf, us, vf, vs)` with `q' = s + f*q`.
/// Whether a 2D circle or ellipse, bare or trimmed, turns clockwise in its
/// own frame (its `y` direction a quarter turn clockwise from its `x`).
fn turns_clockwise(curve: &Curve2) -> bool {
    let left = |x: Vector2<f64>, y: Vector2<f64>| x.x * y.y - x.y * y.x < 0.0;
    match curve {
        Curve2::Circle(circle) => left(circle.x_dir(), circle.y_dir()),
        Curve2::Ellipse(ellipse) => left(ellipse.x_dir(), ellipse.y_dir()),
        Curve2::Trimmed(trimmed) => turns_clockwise(&trimmed.basis),
        _ => false,
    }
}

fn surface_reflection_affine(
    surface: &Surface,
    reverse_u: bool,
    reverse_v: bool,
) -> (f64, f64, f64, f64) {
    let (uf, us) = if reverse_u {
        (-1.0, surface_u_reversal_center(surface))
    } else {
        (1.0, 0.0)
    };
    let (vf, vs) = if reverse_v {
        (-1.0, surface_v_reversal_center(surface))
    } else {
        (1.0, 0.0)
    };
    (uf, us, vf, vs)
}

/// The divisor from a curve's kernel parameter values to the parameters a
/// written surface or trim uses: a line's or parabola's parameter is a
/// length scaled by the unit, trimmed and offset carriers inherit their
/// basis, and every other carrier's parameter is dimensionless.
fn curve_written_parameter_factor(basis: &Curve3, unit_scale: f64) -> f64 {
    match basis {
        Curve3::Line(_) | Curve3::Parabola(_) => unit_scale,
        Curve3::Trimmed(trimmed) => curve_written_parameter_factor(&trimmed.basis, unit_scale),
        Curve3::Offset(offset) => curve_written_parameter_factor(&offset.basis, unit_scale),
        _ => 1.0,
    }
}

fn pcurve_factors(surface: &Surface, unit_scale: f64) -> (f64, f64) {
    match surface {
        Surface::Plane(_) => (unit_scale, unit_scale),
        Surface::Cylinder(_) | Surface::Cone(_) => (1.0, unit_scale),
        Surface::Revolution(revolution) => (
            1.0,
            curve_written_parameter_factor(&revolution.basis, unit_scale),
        ),
        Surface::Extrusion(extrusion) => (
            curve_written_parameter_factor(&extrusion.basis, unit_scale),
            unit_scale,
        ),
        Surface::Offset(offset) => pcurve_factors(&offset.basis, unit_scale),
        _ => (1.0, 1.0),
    }
}

/// The controls of a degree-one clamped spline with the native polyline knot
/// layout `0,0,1,...,n-2,n-1,n-1` and unit weights, if it has that form.
fn polyline_controls(spline: &ocad_geom::BSplineCurve) -> Option<&[Vector4<f64>]> {
    let controls = spline.controls();
    if controls.len() < 2 || spline.degree() != 1 {
        return None;
    }
    if controls
        .iter()
        .any(|control| (control.w - 1.0).abs() > 1e-12)
    {
        return None;
    }
    let count = controls.len();
    let last = (count - 1) as f64;
    let mut expected = Vec::with_capacity(count + 2);
    expected.extend([0.0, 0.0]);
    for index in 1..count - 1 {
        expected.push(index as f64);
    }
    expected.extend([last, last]);
    let knots = spline.knots();
    if knots.len() != expected.len() {
        return None;
    }
    if knots
        .iter()
        .zip(&expected)
        .any(|(actual, expected)| (actual - expected).abs() > 1e-12 * (1.0 + expected.abs()))
    {
        return None;
    }
    Some(controls)
}

/// Whether loop `index` is an outer bound; the first loop is the outer one
/// when the face's outer table is shorter than the loop list.
fn is_outer_loop(outer: &[bool], index: usize) -> bool {
    outer.get(index).copied().unwrap_or(index == 0)
}

fn shell_is_closed(body: &Body, faces: impl Iterator<Item = FaceId>) -> Result<bool, WriteError> {
    let mut counts: BTreeMap<EdgeId, usize> = BTreeMap::new();
    for face in faces {
        for use_ in body.topo().iter_face_edge_uses(face) {
            let geometry = body
                .edge(use_.edge)
                .map_err(|_| WriteError::Missing("edge geometry"))?;
            if geometry.degenerated {
                continue;
            }
            *counts.entry(use_.edge).or_insert(0) += 1;
        }
    }
    Ok(!counts.is_empty() && counts.values().all(|&count| count == 2))
}

fn canonical_bits(value: f64) -> u64 {
    if value == 0.0 { 0 } else { value.to_bits() }
}

fn logical(value: bool) -> &'static str {
    if value { ".T." } else { ".F." }
}

fn has_loose_face_edges(body: &Body) -> bool {
    let topo = body.topo();
    let mut face_edges = BTreeSet::new();
    for face_index in 0..topo.len_faces() {
        if let Some(loops) = topo.face_loops(FaceId(face_index as u32)) {
            for lp in loops {
                for use_ in &lp.uses {
                    face_edges.insert(use_.edge);
                }
            }
        }
    }
    (0..topo.len_edges()).any(|index| {
        let edge = EdgeId(index as u32);
        body.edge(edge).is_ok_and(|geometry| !geometry.degenerated) && !face_edges.contains(&edge)
    })
}

fn validate_colour(colour: [f64; 3], field: &'static str) -> Result<(), WriteError> {
    if colour
        .iter()
        .any(|component| !component.is_finite() || !(0.0..=1.0).contains(component))
    {
        return Err(WriteError::NonFinite(field));
    }
    Ok(())
}

fn refs(ids: &[u64]) -> String {
    ids.iter()
        .map(|id| format!("#{id}"))
        .collect::<Vec<_>>()
        .join(",")
}

fn ints(values: &[usize]) -> String {
    values
        .iter()
        .map(usize::to_string)
        .collect::<Vec<_>>()
        .join(",")
}

fn knot_mults(knots: &[f64]) -> (Vec<f64>, Vec<usize>) {
    let mut distinct = Vec::new();
    let mut mults = Vec::new();
    for &knot in knots {
        if distinct.last() == Some(&knot) {
            if let Some(last) = mults.last_mut() {
                *last += 1;
            }
        } else {
            distinct.push(knot);
            mults.push(1);
        }
    }
    (distinct, mults)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum KnotForm {
    NonUniform,
    Uniform,
    QuasiUniform,
    PiecewiseBezier,
}

impl KnotForm {
    fn token(self) -> &'static str {
        match self {
            Self::NonUniform => ".UNSPECIFIED.",
            Self::Uniform => ".UNIFORM_KNOTS.",
            Self::QuasiUniform => ".QUASI_UNIFORM_KNOTS.",
            Self::PiecewiseBezier => ".PIECEWISE_BEZIER_KNOTS.",
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum MultiplicityForm {
    Constant,
    QuasiConstant,
    NonConstant,
}

fn adjacent_epsilon(value: f64) -> f64 {
    let next = f64::from_bits(value.to_bits() + 1);
    if value >= 0.0 {
        next - value
    } else {
        value - next
    }
}

fn uniform_knots(knots: &[f64]) -> bool {
    if knots.len() < 2 {
        return true;
    }
    let mut ui = knots[0].abs();
    let mut uj = knots[1].abs();
    let mut du0 = (knots[1] - knots[0]).abs();
    let mut eps = adjacent_epsilon(ui) + adjacent_epsilon(uj) + adjacent_epsilon(du0);
    for i in 1..knots.len() - 1 {
        ui = knots[i].abs();
        uj = knots[i + 1].abs();
        let du1 = (knots[i + 1] - knots[i]).abs();
        if (du1 - du0).abs() > eps {
            return false;
        }
        du0 = du1;
        eps = adjacent_epsilon(ui) + adjacent_epsilon(uj) + adjacent_epsilon(du0);
    }
    true
}

fn multiplicity_form(mults: &[usize]) -> MultiplicityForm {
    if mults.len() < 2 {
        return MultiplicityForm::Constant;
    }
    let first = mults[0];
    let mut form = MultiplicityForm::Constant;
    let mut current = mults[1];
    let last = mults.len() - 1;
    for (i, &value) in mults.iter().enumerate().skip(1) {
        if i == 1 {
            if current != first {
                form = MultiplicityForm::QuasiConstant;
            }
        } else if i == last {
            let expected = if form == MultiplicityForm::QuasiConstant {
                first
            } else {
                current
            };
            if value != expected {
                form = MultiplicityForm::NonConstant;
            }
        } else {
            if current != value {
                return MultiplicityForm::NonConstant;
            }
            current = value;
        }
    }
    form
}

fn knot_form(degree: usize, knots: &[f64]) -> KnotForm {
    let (distinct, mults) = knot_mults(knots);
    if uniform_knots(&distinct) {
        match multiplicity_form(&mults) {
            MultiplicityForm::Constant if distinct.len() == 2 => {
                return KnotForm::PiecewiseBezier;
            }
            MultiplicityForm::Constant if mults.first() == Some(&1) => {
                return KnotForm::Uniform;
            }
            MultiplicityForm::QuasiConstant if mults.first() == Some(&(degree + 1)) => {
                if let Some(&inner) = mults.get(1) {
                    if inner == degree {
                        return KnotForm::PiecewiseBezier;
                    }
                    if inner == 1 {
                        return KnotForm::QuasiUniform;
                    }
                }
            }
            _ => {}
        }
    }
    KnotForm::NonUniform
}

fn surface_knot_spec(surface: &ocad_geom::BSplineSurface) -> &'static str {
    let u = knot_form(surface.degree_u(), surface.knots_u());
    let v = knot_form(surface.degree_v(), surface.knots_v());
    if u == v {
        u.token()
    } else {
        KnotForm::NonUniform.token()
    }
}

/// A unit corner normal for the tessellated writer: normalized when finite
/// and nonzero, else the default +Z direction.
fn unit_corner_normal(normal: [f64; 3]) -> [f64; 3] {
    let length = (normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]).sqrt();
    if length.is_finite() && length > 1.0e-12 {
        [normal[0] / length, normal[1] / length, normal[2] / length]
    } else {
        [0.0, 0.0, 1.0]
    }
}

pub(crate) fn real(value: f64) -> Result<String, WriteError> {
    let mut out = String::new();
    push_real(&mut out, value)?;
    Ok(out)
}

/// Appends the deterministic STEP real spelling for `value` directly to `out`.
pub(crate) fn push_real(out: &mut String, value: f64) -> Result<(), WriteError> {
    if !value.is_finite() {
        return Err(WriteError::NonFinite("number"));
    }
    if value == 0.0 {
        out.push_str("0.");
        return Ok(());
    }
    let start = out.len();
    let _ = write!(out, "{value:?}");
    let end = out.len();
    let bytes = out.as_bytes();
    let mut exponent = None;
    let mut dot = false;
    for (offset, &byte) in bytes[start..end].iter().enumerate() {
        match byte {
            b'.' => dot = true,
            b'e' | b'E' => {
                exponent = Some(start + offset);
                break;
            }
            _ => {}
        }
    }
    if let Some(exponent) = exponent {
        if !dot {
            out.insert(exponent, '.');
            out.replace_range(exponent + 1..exponent + 2, "E");
        } else {
            out.replace_range(exponent..exponent + 1, "E");
        }
    } else if !dot {
        out.push('.');
    }
    Ok(())
}

pub(crate) fn escape_text(value: &str) -> String {
    let mut out = String::with_capacity(value.len());
    push_escaped_text(&mut out, value);
    out
}

/// Appends the escaped STEP string body for `value` directly to `out`.
pub(crate) fn push_escaped_text(out: &mut String, value: &str) {
    let mut encoded = Vec::new();
    let flush = |out: &mut String, encoded: &mut Vec<u16>| {
        if !encoded.is_empty() {
            out.push_str("\\X2\\");
            for unit in encoded.drain(..) {
                let _ = write!(out, "{unit:04X}");
            }
            out.push_str("\\X0\\");
        }
    };
    for ch in value.chars() {
        match ch {
            '\'' => {
                flush(out, &mut encoded);
                out.push_str("''");
            }
            '\\' => {
                flush(out, &mut encoded);
                out.push_str("\\\\");
            }
            '\n' => {
                flush(out, &mut encoded);
                out.push_str("\\N\\");
            }
            '\t' => {
                flush(out, &mut encoded);
                out.push_str("\\T\\");
            }
            c if (' '..='~').contains(&c) => {
                flush(out, &mut encoded);
                out.push(c);
            }
            _ => {
                let mut buffer = [0u16; 2];
                encoded.extend_from_slice(ch.encode_utf16(&mut buffer));
            }
        }
    }
    flush(out, &mut encoded);
}

fn validate_text(value: &str) -> Result<(), WriteError> {
    if value.contains('\0') {
        return Err(WriteError::Invalid("string contains NUL"));
    }
    Ok(())
}

/// Validates the string fields shared by both writers.
pub(crate) fn validate_write_options(options: &StepWriteOptions) -> Result<(), WriteError> {
    if let Some(scale) = options.custom_length_scale_mm {
        if !scale.is_finite() {
            return Err(WriteError::NonFinite("custom length unit scale"));
        }
        if scale <= 0.0 {
            return Err(WriteError::Invalid("custom length unit scale"));
        }
    }
    validate_text(&options.file_name)?;
    validate_text(&options.product_name)?;
    validate_text(&options.timestamp)?;
    validate_text(&options.author)?;
    validate_text(&options.organization)?;
    Ok(())
}

/// Writes the ISO header and DATA-section preamble.
pub(crate) fn write_file_header(out: &mut String, options: &StepWriteOptions, description: &str) {
    out.push_str("ISO-10303-21;\nHEADER;\n");
    let _ = writeln!(out, "FILE_DESCRIPTION(('{description}'),'2;1');");
    let _ = writeln!(
        out,
        "FILE_NAME('{}','{}',('{}'),('{}'),'ocad-step','ocad-step','');",
        escape_text(&options.file_name),
        escape_text(&options.timestamp),
        escape_text(&options.author),
        escape_text(&options.organization)
    );
    let _ = writeln!(out, "FILE_SCHEMA(('{}'));", options.schema.identifier());
    out.push_str("ENDSEC;\nDATA;\n");
}

/// Writes the DATA-section footer.
pub(crate) fn write_file_footer(out: &mut String) {
    out.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
}

/// Unit entity ids shared by both writers' representation contexts.
#[derive(Debug, Clone, Copy)]
pub(crate) struct WriterUnits {
    pub(crate) length: u64,
    pub(crate) angle: u64,
    pub(crate) solid_angle: u64,
    pub(crate) uncertainty: u64,
}

/// Adds the length, angle, solid-angle and uncertainty entities through `add`.
///
/// The millimetre unit is emitted only for millimetre files or as the
/// conversion base of inch/foot files, avoiding an unreferenced entity in
/// centimetre and metre files.
pub(crate) fn add_writer_units(
    options: &StepWriteOptions,
    uncertainty_mm: f64,
    mut add: impl FnMut(String) -> u64,
) -> Result<WriterUnits, WriteError> {
    let length = if let Some(scale_mm) = options.custom_length_scale_mm {
        let millimetre = add("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))".into());
        let scale = real(scale_mm)?;
        let measure = add(format!(
            "LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({scale}),#{millimetre})"
        ));
        let exponents = add("DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.)".into());
        add(format!(
            "(CONVERSION_BASED_UNIT('USER_UNIT',#{measure}) LENGTH_UNIT() NAMED_UNIT(#{exponents}))"
        ))
    } else {
        match options.length_unit {
            StepLengthUnit::Millimetre => {
                add("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))".into())
            }
            StepLengthUnit::Centimetre => {
                add("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.CENTI.,.METRE.))".into())
            }
            StepLengthUnit::Metre => add("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT($,.METRE.))".into()),
            StepLengthUnit::Inch | StepLengthUnit::Foot => {
                let millimetre =
                    add("(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.))".into());
                let scale = real(options.length_unit.mm_per_unit())?;
                let measure = add(format!(
                    "LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({scale}),#{millimetre})"
                ));
                let exponents = add("DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.)".into());
                add(format!(
                    "(CONVERSION_BASED_UNIT('{}',#{measure}) LENGTH_UNIT() NAMED_UNIT(#{exponents}))",
                    options.length_unit.conversion_name()
                ))
            }
        }
    };
    let angle = add("(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.))".into());
    let solid_angle = add("(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT())".into());
    let uncertainty_text = real(uncertainty_mm / options.mm_per_unit())?;
    let uncertainty = add(format!(
        "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE({uncertainty_text}),#{length},'distance_accuracy_value','')"
    ));
    Ok(WriterUnits {
        length,
        angle,
        solid_angle,
        uncertainty,
    })
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::parser::Driver;
    use crate::test_support::parse_text;
    use ocad_build::prim::{box_solid, cone_solid, cylinder_solid, sphere_solid};
    use ocad_math::Tolerances;
    use ocad_topo::{Loop, SolidId};

    fn read_bodies(text: &str) -> Vec<Body> {
        let file = parse_text(text);
        assert!(
            file.unsupported.is_empty(),
            "unsupported: {:?}; reasons: {:?}",
            file.unsupported,
            file.skip_reasons
        );
        file.instantiated_bodies(&Tolerances::spike()).unwrap()
    }

    fn sorted_points(body: &Body) -> Vec<[f64; 3]> {
        let mut points: Vec<[f64; 3]> = (0..body.topo().len_vertices())
            .map(|index| {
                let p = body.point(VertexId(index as u32)).unwrap();
                [p.x, p.y, p.z]
            })
            .collect();
        points.sort_by(|a, b| a.partial_cmp(b).unwrap());
        points
    }

    fn sorted_edge_samples(body: &Body) -> Vec<[f64; 3]> {
        let mut samples = Vec::new();
        for index in 0..body.topo().len_edges() {
            let edge = EdgeId(index as u32);
            let geometry = body.edge(edge).unwrap();
            if geometry.degenerated {
                continue;
            }
            let (t0, t1) = geometry.range;
            for t in [t0, 0.5 * (t0 + t1), t1] {
                let p = geometry.curve.point(t).unwrap();
                samples.push([p.x, p.y, p.z]);
            }
        }
        samples.sort_by(|a, b| a.partial_cmp(b).unwrap());
        samples
    }

    fn assert_samples_close(left: &[[f64; 3]], right: &[[f64; 3]]) {
        assert_eq!(left.len(), right.len());
        for a in left {
            let best = right
                .iter()
                .map(|b| {
                    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
                })
                .fold(f64::INFINITY, f64::min);
            assert!(
                best < 1e-6,
                "sample drifted: {a:?} nearest {best}\nleft={left:?}\nright={right:?}"
            );
        }
    }

    fn assert_surfaces_close(a: &Surface, b: &Surface) {
        let params = [(0.25, 0.5), (0.5, 0.25), (0.75, 0.75)];
        let mirror = surface_left_handed(a);
        for (u, v) in params {
            let p = a.point(u, v).unwrap();
            let q = b.point(if mirror { -u } else { u }, v).unwrap();
            assert!(
                (p - q).norm() < 1e-7,
                "surface point drifted at ({u},{v}): {p:?} vs {q:?}"
            );
        }
        if !mirror {
            if let (Ok((du_a, dv_a)), Ok((du_b, dv_b))) =
                (a.derivatives(0.5, 0.25), b.derivatives(0.5, 0.25))
            {
                assert!((du_a - du_b).norm() < 1e-6, "du drifted");
                assert!((dv_a - dv_b).norm() < 1e-6, "dv drifted");
            }
        }
    }

    fn assert_bodies_close(original: &Body, back: &Body) {
        let ot = original.topo();
        let bt = back.topo();
        assert_eq!(ot.len_vertices(), bt.len_vertices());
        assert_eq!(ot.len_edges(), bt.len_edges());
        assert_eq!(ot.len_faces(), bt.len_faces());
        assert_eq!(ot.len_shells(), bt.len_shells());
        assert_eq!(ot.len_solids(), bt.len_solids());
        assert_samples_close(&sorted_points(original), &sorted_points(back));
        assert_samples_close(&sorted_edge_samples(original), &sorted_edge_samples(back));
        for index in 0..ot.len_faces() {
            let a = original.face(FaceId(index as u32)).unwrap();
            let b = back.face(FaceId(index as u32)).unwrap();
            assert_surfaces_close(&a.surface, &b.surface);
        }
    }

    #[test]
    fn round_trips_mixed_loose_face_and_edge_body() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#3=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));\n\
#4=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));\n\
#5=(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT());\n\
#10=APPLICATION_CONTEXT('core data for automotive mechanical design processes');\n\
#11=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#10);\n\
#20=PRODUCT('p','Mixed','',(#10));\n\
#21=PRODUCT_DEFINITION_FORMATION('','',#20);\n\
#22=PRODUCT_DEFINITION('design','',#21,#11);\n\
#23=PRODUCT_DEFINITION_SHAPE('','',#22);\n\
#30=SHAPE_REPRESENTATION('',(#50),#40);\n\
#31=SHAPE_DEFINITION_REPRESENTATION(#23,#30);\n\
#40=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#3,#4,#5)) REPRESENTATION_CONTEXT('',''));\n\
#50=GEOMETRIC_SET('mixed',(#60,#80));\n\
#60=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#61,#62),(#63,#64)),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);\n\
#61=CARTESIAN_POINT('',(0.,0.,0.));\n\
#62=CARTESIAN_POINT('',(0.,1.,0.));\n\
#63=CARTESIAN_POINT('',(1.,0.,0.));\n\
#64=CARTESIAN_POINT('',(1.,1.,0.));\n\
#80=B_SPLINE_CURVE_WITH_KNOTS('',1,(#81,#82),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.);\n\
#81=CARTESIAN_POINT('',(2.,0.,0.));\n\
#82=CARTESIAN_POINT('',(3.,0.,0.));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let bodies = read_bodies(text);
        assert_eq!(bodies.len(), 1);
        let body = &bodies[0];
        assert_eq!(body.topo().len_faces(), 1);
        assert!(body.topo().len_edges() > 0);
        assert!(
            (0..body.topo().len_edges()).any(|index| {
                let edge = EdgeId(index as u32);
                body.topo().face_loops(FaceId(0)).is_none_or(|loops| {
                    loops
                        .iter()
                        .all(|lp| lp.uses.iter().all(|use_| use_.edge != edge))
                })
            }),
            "fixture must carry a loose edge"
        );
        let out = write_step(&[body], &StepWriteOptions::default()).unwrap();
        assert!(out.contains("GEOMETRIC_SET("));
        assert!(!out.contains("SHELL_BASED_SURFACE_MODEL("));
        let back = read_bodies(&out);
        assert_eq!(back.len(), 1);
        assert_bodies_close(body, &back[0]);
    }

    #[test]
    fn round_trips_the_primitive_solids() {
        let cases = [
            (
                "box",
                box_solid([1.0, 2.0, 3.0], 2.0, 3.0, 4.0).unwrap(),
                24.0,
            ),
            (
                "cylinder",
                cylinder_solid(2.0, 5.0).unwrap(),
                20.0 * std::f64::consts::PI,
            ),
            (
                "cone",
                cone_solid(3.0, 1.0, 4.0).unwrap(),
                52.0 * std::f64::consts::PI / 3.0,
            ),
            (
                "sphere",
                sphere_solid(2.0).unwrap(),
                32.0 * std::f64::consts::PI / 3.0,
            ),
        ];
        let options = StepWriteOptions::default();
        for (name, body, expected_volume) in cases {
            let text = write_step(&[&body], &options).unwrap();
            let bodies = read_bodies(&text);
            assert_eq!(bodies.len(), 1, "{name}: body count");
            let back = &bodies[0];
            assert_bodies_close(&body, back);
            let original_volume =
                ocad_topoalgo::solid_volume(&body, SolidId(0), &Tolerances::spike()).unwrap();
            let volume =
                ocad_topoalgo::solid_volume(back, SolidId(0), &Tolerances::spike()).unwrap();
            assert!(
                (original_volume - expected_volume).abs() < 1e-7 * expected_volume,
                "{name}: original volume {original_volume} vs {expected_volume}"
            );
            assert!(
                (volume - expected_volume).abs() < 1e-7 * expected_volume,
                "{name}: volume {volume} vs {expected_volume}"
            );
        }
    }

    #[test]
    fn round_trips_a_rational_spline_sheet() {
        let controls = vec![
            nalgebra::Vector4::new(0.0, 0.0, 0.0, 1.0),
            nalgebra::Vector4::new(2.0, 0.0, 1.0, 2.0),
            nalgebra::Vector4::new(0.0, 1.0, 1.0, 3.0),
            nalgebra::Vector4::new(2.0, 1.0, 0.0, 0.5),
        ];
        let surface = ocad_geom::BSplineSurface::try_new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            controls,
        )
        .unwrap();
        let corners = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 1.0),
            Point3::new(2.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 1.0),
        ];
        let mut builder = ocad_build::BodyBuilder::new();
        let vertices: Vec<_> = corners.iter().map(|&p| builder.add_vertex(p)).collect();
        let mut edges = Vec::new();
        for index in 0..4 {
            let from = corners[index];
            let to = corners[(index + 1) % 4];
            let delta = to - from;
            let length = delta.norm();
            let edge = builder
                .add_edge(
                    Curve3::Line(ocad_geom::Line3::try_new(from, delta / length).unwrap()),
                    (0.0, length),
                    vertices[index],
                    vertices[(index + 1) % 4],
                    &Tolerances::spike(),
                )
                .unwrap();
            edges.push(edge);
        }
        let uses = edges
            .iter()
            .map(|&edge| ocad_topo::EdgeUse {
                edge,
                sense: ocad_topo::Sense::Forward,
            })
            .collect();
        let face = builder
            .add_face(
                Surface::Spline(surface),
                true,
                vec![Loop { uses }],
                &Tolerances::spike(),
            )
            .unwrap();
        let shell = builder
            .add_shell(
                vec![ocad_topo::FaceUse {
                    face,
                    sense: ocad_topo::Sense::Forward,
                }],
                &Tolerances::spike(),
            )
            .unwrap();
        let _ = shell;
        let body = builder.build();
        let text = write_step(&[&body], &StepWriteOptions::default()).unwrap();
        assert!(text.contains("RATIONAL_B_SPLINE_SURFACE"));
        let bodies = read_bodies(&text);
        assert_eq!(bodies.len(), 1);
        assert_bodies_close(&body, &bodies[0]);
        assert_eq!(bodies[0].topo().len_shells(), 1);
        assert_eq!(bodies[0].topo().len_solids(), 0);
    }

    #[test]
    fn round_trips_a_spindle_torus_sheet() {
        // A self-intersecting torus (major below minor, like the corpus
        // files that carry one): the band between two tube circles writes
        // the degenerate subtype on its outer sheet and reads back to the
        // same parametrization.
        let torus = Surface::Torus(
            ocad_geom::Torus::try_new(
                Point3::origin(),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                2.3,
                5.1,
            )
            .unwrap(),
        );
        let tube_circle = |builder: &mut ocad_build::BodyBuilder, u: f64| {
            let radial = Vector3::new(u.cos(), u.sin(), 0.0);
            let center = nalgebra::Point3::from(radial * 2.3);
            let circle =
                ocad_geom::Circle3::try_new(center, radial, Vector3::new(0.0, 0.0, 1.0), 5.1)
                    .unwrap();
            let vertex = builder.add_vertex(center + radial * 5.1);
            builder
                .add_edge(
                    Curve3::Circle(circle),
                    (0.0, std::f64::consts::TAU),
                    vertex,
                    vertex,
                    &Tolerances::spike(),
                )
                .unwrap()
        };
        let mut builder = ocad_build::BodyBuilder::new();
        let first = tube_circle(&mut builder, 0.0);
        let second = tube_circle(&mut builder, std::f64::consts::FRAC_PI_2);
        let face = builder
            .add_face(
                torus.clone(),
                true,
                vec![
                    Loop {
                        uses: vec![ocad_topo::EdgeUse {
                            edge: second,
                            sense: ocad_topo::Sense::Forward,
                        }],
                    },
                    Loop {
                        uses: vec![ocad_topo::EdgeUse {
                            edge: first,
                            sense: ocad_topo::Sense::Reversed,
                        }],
                    },
                ],
                &Tolerances::spike(),
            )
            .unwrap();
        builder
            .add_shell(
                vec![ocad_topo::FaceUse {
                    face,
                    sense: ocad_topo::Sense::Forward,
                }],
                &Tolerances::spike(),
            )
            .unwrap();
        let body = builder.build();
        let text = write_step(&[&body], &StepWriteOptions::default()).unwrap();
        assert!(
            text.contains("DEGENERATE_TOROIDAL_SURFACE('',#") && text.contains(",2.3,5.1,.T.)"),
            "text:\n{text}"
        );
        let bodies = read_bodies(&text);
        assert_eq!(bodies.len(), 1);
        assert_eq!(bodies[0].topo().len_faces(), 1);
        assert_eq!(bodies[0].topo().len_edges(), 2);
        for index in 0..bodies[0].topo().len_edges() {
            let geometry = bodies[0].edge(EdgeId(index as u32)).unwrap();
            let Curve3::Circle(circle) = &geometry.curve else {
                panic!("expected a circle edge, got {:?}", geometry.curve);
            };
            assert!((circle.radius() - 5.1).abs() < 1e-9);
            assert!(
                (geometry.range.1 - geometry.range.0 - std::f64::consts::TAU).abs() < 1e-9,
                "closed tube circle range {:?}",
                geometry.range
            );
        }
        let Surface::Torus(back) = &bodies[0].face(face).unwrap().surface else {
            panic!("expected a torus face");
        };
        assert!((back.major_radius() - 2.3).abs() < 1e-9);
        assert!((back.minor_radius() - 5.1).abs() < 1e-9);
        // Sample both faces along the band: the round trip lands on the
        // same surface points.
        for &u in &[0.0, 0.4, 1.2] {
            for &v in &[0.3, 2.0, 4.4] {
                let expected = torus.point(u, v).unwrap();
                let got = back.point(u, v);
                assert!(
                    (expected - got).norm() < 1e-9,
                    "({u},{v}): {expected:?} vs {got:?}"
                );
            }
        }
    }

    #[test]
    fn inverted_cone_shell_keeps_latitude_loop_orientation_through_round_trip() {
        let t = Tolerances::spike();
        let apex = Point3::new(1.0, -2.0, 0.5);
        let axis = Vector3::new(0.0, 0.0, 1.0);
        let x_dir = Vector3::new(1.0, 0.0, 0.0);
        let y_dir = Vector3::new(0.0, 1.0, 0.0);
        let semi_angle = 0.5f64;
        let cone = ocad_geom::Cone::try_new(apex, axis, x_dir, y_dir, semi_angle).unwrap();
        let mut builder = ocad_build::BodyBuilder::new();
        let mut circle_edge = |v: f64| {
            let radius = v * semi_angle.tan();
            let center = apex + axis * v;
            let circle = ocad_geom::Circle3::try_new(center, x_dir, y_dir, radius).unwrap();
            let vertex = builder.add_vertex(center + x_dir * radius);
            builder
                .add_edge(
                    Curve3::Circle(circle),
                    (0.0, std::f64::consts::TAU),
                    vertex,
                    vertex,
                    &t,
                )
                .unwrap()
        };
        let outer = circle_edge(1.0);
        let inner = circle_edge(2.0);
        let face = builder
            .add_face(
                Surface::Cone(cone),
                false,
                vec![
                    Loop {
                        uses: vec![ocad_topo::EdgeUse {
                            edge: outer,
                            sense: ocad_topo::Sense::Forward,
                        }],
                    },
                    Loop {
                        uses: vec![ocad_topo::EdgeUse {
                            edge: inner,
                            sense: ocad_topo::Sense::Reversed,
                        }],
                    },
                ],
                &t,
            )
            .unwrap();
        let shell = builder
            .add_shell(
                vec![ocad_topo::FaceUse {
                    face,
                    sense: ocad_topo::Sense::Forward,
                }],
                &t,
            )
            .unwrap();
        let solid = builder.add_solid(shell).unwrap();
        let body = builder.build();
        let volume = ocad_topoalgo::solid_volume(&body, solid, &t).unwrap();
        assert!(volume.is_finite() && volume.abs() > 1e-3, "volume {volume}");

        let text = write_step(&[&body], &StepWriteOptions::default()).unwrap();
        let bodies = read_bodies(&text);
        assert_eq!(bodies.len(), 1);
        let back_volume = ocad_topoalgo::solid_volume(&bodies[0], SolidId(0), &t).unwrap();
        assert!(
            (back_volume - volume).abs() <= 1e-9 * volume.abs(),
            "volume {volume} vs round-trip {back_volume}\n{text}"
        );
        let loops = bodies[0].topo().face_loops(FaceId(0)).unwrap();
        assert_eq!(loops.len(), 2);
        assert!(loops[0].uses[0].sense.is_forward());
        assert!(!loops[1].uses[0].sense.is_forward());
    }

    #[test]
    fn round_trips_a_reversed_loose_spindle_torus_face() {
        let torus = Surface::Torus(
            ocad_geom::Torus::try_new(
                Point3::origin(),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                2.3,
                5.1,
            )
            .unwrap(),
        );
        let tube_circle = |builder: &mut ocad_build::BodyBuilder, u: f64| {
            let radial = Vector3::new(u.cos(), u.sin(), 0.0);
            let center = nalgebra::Point3::from(radial * 2.3);
            let circle =
                ocad_geom::Circle3::try_new(center, radial, Vector3::new(0.0, 0.0, 1.0), 5.1)
                    .unwrap();
            let vertex = builder.add_vertex(center + radial * 5.1);
            builder
                .add_edge(
                    Curve3::Circle(circle),
                    (0.0, std::f64::consts::TAU),
                    vertex,
                    vertex,
                    &Tolerances::spike(),
                )
                .unwrap()
        };
        let mut builder = ocad_build::BodyBuilder::new();
        let first = tube_circle(&mut builder, 0.0);
        let second = tube_circle(&mut builder, std::f64::consts::FRAC_PI_2);
        builder
            .add_face(
                torus.clone(),
                false,
                vec![
                    Loop {
                        uses: vec![ocad_topo::EdgeUse {
                            edge: second,
                            sense: ocad_topo::Sense::Forward,
                        }],
                    },
                    Loop {
                        uses: vec![ocad_topo::EdgeUse {
                            edge: first,
                            sense: ocad_topo::Sense::Reversed,
                        }],
                    },
                ],
                &Tolerances::spike(),
            )
            .unwrap();
        let body = builder.build();
        let text = write_step(&[&body], &StepWriteOptions::default()).unwrap();
        assert!(
            text.contains("DEGENERATE_TOROIDAL_SURFACE(") && text.contains(",2.3,5.1,.T.)"),
            "text:\n{text}"
        );
        assert!(text.contains("ADVANCED_FACE("), "text:\n{text}");
        assert!(
            text.contains("MANIFOLD_SURFACE_SHAPE_REPRESENTATION("),
            "text:\n{text}"
        );
        let bodies = read_bodies(&text);
        assert_eq!(bodies.len(), 1);
        assert_eq!(bodies[0].topo().len_faces(), 1);
        let face = FaceId(0);
        let geometry = bodies[0].face(face).unwrap();
        assert!(!geometry.sense);
        let Surface::Torus(back) = &geometry.surface else {
            panic!("expected a torus carrier after the oriented round trip");
        };
        assert!((back.major_radius() - 2.3).abs() < 1e-9);
        assert!((back.minor_radius() - 5.1).abs() < 1e-9);
    }

    #[test]
    fn writes_schema_variants_and_is_deterministic() {
        let body = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let schemas = [
            (StepSchema::Ap203, "CONFIG_CONTROL_DESIGN"),
            (StepSchema::Ap214, "AUTOMOTIVE_DESIGN"),
            (
                StepSchema::Ap242,
                "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF",
            ),
        ];
        for (schema, identifier) in schemas {
            let options = StepWriteOptions {
                schema,
                ..StepWriteOptions::default()
            };
            let first = write_step(&[&body], &options).unwrap();
            let second = write_step(&[&body], &options).unwrap();
            assert_eq!(first, second, "{schema:?} output is not deterministic");
            assert!(
                first.contains(&format!("FILE_SCHEMA(('{identifier}'))")),
                "{schema:?} schema missing"
            );
            assert!(first.contains("SI_UNIT(.MILLI.,.METRE.)"));
            assert!(first.contains("PRODUCT_DEFINITION("));
        }
    }

    #[test]
    fn ap203_writes_the_specified_source_product_chain() {
        let body = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let options = StepWriteOptions {
            schema: StepSchema::Ap203,
            ..StepWriteOptions::default()
        };
        let text = write_step(&[&body], &options).unwrap();
        assert!(text.contains("MECHANICAL_CONTEXT('',#"), "{text}");
        assert!(text.contains("DESIGN_CONTEXT('',#"), "{text}");
        assert!(
            text.contains("PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE('','',#"),
            "{text}"
        );
        assert!(text.contains(".NOT_KNOWN.)"), "{text}");
        assert!(
            text.contains("PRODUCT_RELATED_PRODUCT_CATEGORY('detail',$,(#"),
            "{text}"
        );
        assert!(!text.contains("PRODUCT_CONTEXT("), "{text}");
        assert!(!text.contains("PRODUCT_DEFINITION_FORMATION("), "{text}");
        let back = &read_bodies(&text)[0];
        assert_eq!(back.topo().len_faces(), 6);
    }

    #[test]
    fn wireframe_body_uses_wireframe_shape_representation() {
        let tols = Tolerances::spike();
        let mut builder = ocad_build::BodyBuilder::new();
        let v0 = builder.add_vertex(Point3::origin());
        let v1 = builder.add_vertex(Point3::new(1.0, 0.0, 0.0));
        builder
            .add_edge(
                Curve3::Line(
                    ocad_geom::Line3::try_new(Point3::origin(), Vector3::new(1.0, 0.0, 0.0))
                        .unwrap(),
                ),
                (0.0, 1.0),
                v0,
                v1,
                &tols,
            )
            .unwrap();
        let body = builder.build();
        let text = write_step(&[&body], &StepWriteOptions::default()).unwrap();
        assert!(text.contains("GEOMETRIC_CURVE_SET("), "{text}");
        assert!(
            text.contains("GEOMETRICALLY_BOUNDED_WIREFRAME_SHAPE_REPRESENTATION("),
            "{text}"
        );
        assert!(
            !text.contains("MANIFOLD_SURFACE_SHAPE_REPRESENTATION("),
            "{text}"
        );
        let back = &read_bodies(&text)[0];
        assert_eq!(back.topo().len_edges(), 1);
        assert_eq!(back.topo().len_faces(), 0);
    }

    #[test]
    fn written_topology_maps_kernel_ids_to_emitted_step_entities() {
        use crate::source::SourceTopology;
        let body = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let written = write_step_with_topology(&[&body], &StepWriteOptions::default()).unwrap();
        assert_eq!(written.bodies.len(), 1);
        let topology = &written.bodies[0];
        let topo = body.topo();
        assert_eq!(topology.items.len(), 1);
        assert_eq!(topology.vertices.len(), topo.len_vertices());
        assert_eq!(topology.edges.len(), topo.len_edges());
        assert_eq!(topology.faces.len(), topo.len_faces());
        assert_eq!(topology.shells.len(), topo.len_shells());
        assert_eq!(topology.solids.len(), topo.len_solids());
        let parsed = parse_text(&written.text);
        for id in &topology.vertices {
            assert_eq!(
                parsed.entities.get(id).map(|entity| entity.keyword),
                Some("vertex_point")
            );
        }
        for id in topology.edges.iter().flatten() {
            assert_eq!(
                parsed.entities.get(id).map(|entity| entity.keyword),
                Some("edge_curve")
            );
        }
        for id in &topology.faces {
            assert_eq!(
                parsed.entities.get(id).map(|entity| entity.keyword),
                Some("advanced_face")
            );
        }
        for id in &topology.solids {
            assert_eq!(
                parsed.entities.get(id).map(|entity| entity.keyword),
                Some("manifold_solid_brep")
            );
        }
        assert_eq!(
            topology.step_id(SourceTopology::Face(FaceId(0))),
            topology.faces.first().copied()
        );
        assert_eq!(
            topology.step_id(SourceTopology::Vertex(VertexId(0))),
            topology.vertices.first().copied()
        );
        assert_eq!(
            topology.step_id(SourceTopology::Solid(SolidId(0))),
            topology.solids.first().copied()
        );
    }

    #[test]
    fn writes_part_names_and_fill_colours() {
        let body = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let part = StepPart {
            body,
            name: "plate 'A' Ω".to_string(),
            colour: Some([0.25, 0.5, 0.75]),
            transparency: None,
            labels: Default::default(),
            groups: Default::default(),
            source: None,
            face_colours: BTreeMap::new(),
            hidden_faces: BTreeSet::new(),
            edge_colours: BTreeMap::new(),
            hidden_edges: BTreeSet::new(),
            hidden: false,
        };
        let text = write_parts(&[part], &StepWriteOptions::default()).unwrap();
        let file = parse_text(&text);
        let solid = file.solids[0].id;
        assert_eq!(file.item_name(solid), Some("plate 'A' Ω"));
        let colour = file.colour_of(solid).unwrap();
        assert!((colour.red - 0.25).abs() < 1e-12);
        assert!((colour.green - 0.5).abs() < 1e-12);
        assert!((colour.blue - 0.75).abs() < 1e-12);
        assert!(text.contains("\\X2\\03A9\\X0\\"));
        assert!(text.contains("MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',"));
        let presentation = &file.metadata().presentation_representations;
        assert_eq!(presentation.len(), 1);
        assert_eq!(
            presentation[0].items.len(),
            file.metadata().styled_items.len()
        );
        assert!(presentation[0].context.is_some());
    }

    #[test]
    fn writes_face_styles_and_hidden_faces() {
        let body = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        assert!(body.topo().len_faces() >= 3);
        let part = StepPart::from(&body)
            .with_face_colour(0, [1.0, 0.0, 0.0])
            .with_face_colour(1, [0.0, 1.0, 0.0])
            .with_hidden_face(1)
            .with_hidden_face(2);
        let written = write_parts_with_topology(&[part], &StepWriteOptions::default()).unwrap();
        assert_eq!(written.text.matches("INVISIBILITY((").count(), 1);
        let faces = &written.bodies[0].faces;
        let file = parse_text(&written.text);
        let colour = |face: u64| {
            file.plain_colour_of(face)
                .map(|colour| [colour.red, colour.green, colour.blue])
        };
        assert_eq!(colour(faces[0]), Some([1.0, 0.0, 0.0]));
        assert_eq!(colour(faces[1]), Some([0.0, 1.0, 0.0]));
        assert_eq!(colour(faces[2]), Some([1.0, 1.0, 1.0]));
        assert!(file.item_visible(faces[0]));
        assert!(!file.item_visible(faces[1]));
        assert!(!file.item_visible(faces[2]));

        let out_of_range = StepPart::from(&body).with_face_colour(99, [1.0, 0.0, 0.0]);
        assert_eq!(
            write_parts(&[out_of_range], &StepWriteOptions::default()),
            Err(WriteError::Invalid("face index out of range"))
        );
        let hidden_out_of_range = StepPart::from(&body).with_hidden_face(99);
        assert_eq!(
            write_parts(&[hidden_out_of_range], &StepWriteOptions::default()),
            Err(WriteError::Invalid("face index out of range"))
        );
        let tessellated = StepWriteOptions {
            tessellated: true,
            ..StepWriteOptions::default()
        };
        let styled = StepPart::from(&body).with_face_colour(0, [1.0, 0.0, 0.0]);
        assert_eq!(
            write_parts(&[styled], &tessellated),
            Err(WriteError::Invalid("face styles require B-rep export"))
        );
    }

    #[test]
    fn escape_text_emits_control_and_unicode_directives() {
        assert_eq!(
            escape_text("a\nb\tc'd\\e Ω"),
            "a\\N\\b\\T\\c''d\\\\e \\X2\\03A9\\X0\\"
        );
    }

    #[test]
    fn rejects_empty_and_invalid_inputs() {
        assert_eq!(
            write_step(&[], &StepWriteOptions::default()),
            Err(WriteError::NoBodies)
        );
        let body = Body::new();
        assert!(write_step(&[&body], &StepWriteOptions::default()).is_err());
        let body = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let part = StepPart {
            body,
            name: String::new(),
            colour: Some([1.5, 0.0, 0.0]),
            transparency: None,
            labels: Default::default(),
            groups: Default::default(),
            source: None,
            face_colours: BTreeMap::new(),
            hidden_faces: BTreeSet::new(),
            edge_colours: BTreeMap::new(),
            hidden_edges: BTreeSet::new(),
            hidden: false,
        };
        assert_eq!(
            write_parts(&[part], &StepWriteOptions::default()),
            Err(WriteError::NonFinite("colour"))
        );
        let body = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let part = StepPart {
            body,
            name: String::new(),
            colour: Some([0.25, 0.5, 0.75]),
            transparency: Some(1.5),
            labels: Default::default(),
            groups: Default::default(),
            source: None,
            face_colours: BTreeMap::new(),
            hidden_faces: BTreeSet::new(),
            edge_colours: BTreeMap::new(),
            hidden_edges: BTreeSet::new(),
            hidden: false,
        };
        assert_eq!(
            write_parts(&[part], &StepWriteOptions::default()),
            Err(WriteError::Invalid("transparency"))
        );
        let body = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let part = StepPart {
            body,
            name: String::new(),
            colour: None,
            transparency: Some(0.5),
            labels: Default::default(),
            groups: Default::default(),
            source: None,
            face_colours: BTreeMap::new(),
            hidden_faces: BTreeSet::new(),
            edge_colours: BTreeMap::new(),
            hidden_edges: BTreeSet::new(),
            hidden: false,
        };
        assert_eq!(
            write_parts(&[part], &StepWriteOptions::default()),
            Err(WriteError::Invalid("transparency without colour"))
        );
    }

    #[test]
    fn writes_part_transparency_and_reads_back_surface_style() {
        let body = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let part = StepPart {
            body,
            name: "glass".to_string(),
            colour: Some([0.25, 0.5, 0.75]),
            transparency: Some(0.4),
            labels: Default::default(),
            groups: Default::default(),
            source: None,
            face_colours: BTreeMap::new(),
            hidden_faces: BTreeSet::new(),
            edge_colours: BTreeMap::new(),
            hidden_edges: BTreeSet::new(),
            hidden: false,
        };
        let text = write_parts(&[part], &StepWriteOptions::default()).unwrap();
        assert!(text.contains("SURFACE_STYLE_TRANSPARENT("));
        assert!(text.contains("SURFACE_STYLE_RENDERING_WITH_PROPERTIES(.NORMAL_SHADING.,"));
        let file = parse_text(&text);
        let solid = file.solids[0].id;
        let styled = &file.metadata().styled_items[0];
        assert_eq!(styled.item, solid);
        assert_eq!(styled.surface_styles.len(), 1);
        let style = &styled.surface_styles[0];
        assert_eq!(style.side, crate::SurfaceSide::Both);
        let fill = style.fill.as_ref().unwrap();
        assert_eq!(fill.rgb, Some([0.25, 0.5, 0.75]));
        assert_eq!(
            style.rendering.as_ref().unwrap().rgb,
            Some([0.25, 0.5, 0.75])
        );
        assert_eq!(style.transparency, Some(0.4));
    }

    /// A planar face with one pcurved edge (two seam branches in the file,
    /// one attached after the reader's direction selection).
    const PCURVE_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(1.,0.,0.));\n\
#3=CARTESIAN_POINT('',(1.,1.,0.));\n\
#4=CARTESIAN_POINT('',(0.,1.,0.));\n\
#5=VERTEX_POINT('',#1);\n\
#6=VERTEX_POINT('',#2);\n\
#7=VERTEX_POINT('',#3);\n\
#8=VERTEX_POINT('',#4);\n\
#9=DIRECTION('',(0.,0.,1.));\n\
#10=DIRECTION('',(1.,0.,0.));\n\
#11=DIRECTION('',(0.,1.,0.));\n\
#12=DIRECTION('',(-1.,0.,0.));\n\
#13=DIRECTION('',(0.,-1.,0.));\n\
#14=VECTOR('',#10,1.);\n\
#15=VECTOR('',#11,1.);\n\
#16=VECTOR('',#12,1.);\n\
#17=VECTOR('',#13,1.);\n\
#18=LINE('',#1,#14);\n\
#19=LINE('',#2,#15);\n\
#20=LINE('',#3,#16);\n\
#21=LINE('',#4,#17);\n\
#47=SURFACE_CURVE('',#18,(#45,#65),.PCURVE_S1.);\n\
#22=EDGE_CURVE('',#5,#6,#47,.T.);\n\
#23=EDGE_CURVE('',#6,#7,#19,.T.);\n\
#24=EDGE_CURVE('',#7,#8,#20,.T.);\n\
#25=EDGE_CURVE('',#8,#5,#21,.T.);\n\
#26=ORIENTED_EDGE('',*,*,#22,.T.);\n\
#27=ORIENTED_EDGE('',*,*,#23,.T.);\n\
#28=ORIENTED_EDGE('',*,*,#24,.T.);\n\
#29=ORIENTED_EDGE('',*,*,#25,.T.);\n\
#30=EDGE_LOOP('',(#26,#27,#28,#29));\n\
#31=FACE_OUTER_BOUND('',#30,.T.);\n\
#32=AXIS2_PLACEMENT_3D('',#1,#9,#10);\n\
#33=PLANE('',#32);\n\
#34=ADVANCED_FACE('',(#31),#33,.T.);\n\
#35=CLOSED_SHELL('',(#34));\n\
#36=MANIFOLD_SOLID_BREP('',#35);\n\
#40=CARTESIAN_POINT('',(0.,0.));\n\
#41=DIRECTION('',(1.,0.));\n\
#42=VECTOR('',#41,1.);\n\
#43=LINE('',#40,#42);\n\
#44=DEFINITIONAL_REPRESENTATION('',(#43),$);\n\
#45=PCURVE('',#33,#44);\n\
#60=CARTESIAN_POINT('',(0.,1.));\n\
#61=DIRECTION('',(1.,0.));\n\
#62=VECTOR('',#61,1.);\n\
#63=LINE('',#60,#62);\n\
#64=DEFINITIONAL_REPRESENTATION('',(#63),$);\n\
#65=PCURVE('',#33,#64);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn round_trips_pcurves_through_a_surface_curve() {
        let body = &read_bodies(PCURVE_FIXTURE)[0];
        let face = FaceId(0);
        let edge = EdgeId(0);
        assert!(body.face_pcurve(face, edge).is_some());
        let text = write_step(&[body], &StepWriteOptions::default()).unwrap();
        assert!(text.contains("PCURVE("), "no PCURVE");
        assert!(text.contains("DEFINITIONAL_REPRESENTATION("));
        assert!(text.contains("SURFACE_CURVE("));
        assert!(text.contains("GEOMETRIC_REPRESENTATION_CONTEXT(2)"));
        assert!(text.contains("CARTESIAN_POINT('',(0.,0.))"));
        let back = &read_bodies(&text)[0];
        let pcurve = back
            .face_pcurve(face, edge)
            .expect("pcurve lost in round-trip");
        let uv = pcurve.curve.point(0.25);
        assert!((uv.x - 0.25).abs() < 1e-9, "uv {uv:?}");
        assert!(uv.y.abs() < 1e-9, "uv {uv:?}");
    }

    #[test]
    fn round_trips_a_face_parameter_window() {
        let mut body = read_bodies(PCURVE_FIXTURE).pop().unwrap();
        body.set_face_window(FaceId(0), Some((0.0, 1.0, 0.0, 1.0)))
            .unwrap();
        let text = write_step(&[&body], &StepWriteOptions::default()).unwrap();
        assert!(text.contains("RECTANGULAR_TRIMMED_SURFACE("));
        let back = &read_bodies(&text)[0];
        assert_eq!(
            back.face(FaceId(0)).unwrap().window,
            Some((0.0, 1.0, 0.0, 1.0))
        );
    }

    #[test]
    fn writes_face_windows_in_file_units() {
        let mut body = read_bodies(PCURVE_FIXTURE).pop().unwrap();
        body.set_face_window(FaceId(0), Some((25.4, 50.8, 0.0, 25.4)))
            .unwrap();
        let options = StepWriteOptions {
            length_unit: StepLengthUnit::Inch,
            ..StepWriteOptions::default()
        };
        let text = write_step(&[&body], &options).unwrap();
        assert!(
            text.contains("RECTANGULAR_TRIMMED_SURFACE('',#")
                && text.contains(",1.0,2.0,0.,1.0,.T.,.T.)"),
            "window not in inches:\n{text}"
        );
        let back = &read_bodies(&text)[0];
        let window = back.face(FaceId(0)).unwrap().window.unwrap();
        assert!((window.0 - 25.4).abs() < 1e-9, "{window:?}");
        assert!((window.1 - 50.8).abs() < 1e-9, "{window:?}");
        assert!(window.2.abs() < 1e-9, "{window:?}");
        assert!((window.3 - 25.4).abs() < 1e-9, "{window:?}");
    }

    #[test]
    fn loose_face_pcurves_follow_a_reversed_trimmed_surface() {
        use ocad_topo::{EdgeUse, Sense};
        let tols = Tolerances::spike();
        let mut b = ocad_build::BodyBuilder::new();
        let v0 = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v2 = b.add_vertex(Point3::new(1.0, 1.0, 0.0));
        let v3 = b.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let line = |origin: Point3<f64>, direction: Vector3<f64>| {
            Curve3::Line(ocad_geom::Line3::try_new(origin, direction).unwrap())
        };
        let e0 = b
            .add_edge(
                line(Point3::new(0.0, 0.0, 0.0), Vector3::new(1.0, 0.0, 0.0)),
                (0.0, 1.0),
                v0,
                v1,
                &tols,
            )
            .unwrap();
        let e1 = b
            .add_edge(
                line(Point3::new(1.0, 0.0, 0.0), Vector3::new(0.0, 1.0, 0.0)),
                (0.0, 1.0),
                v1,
                v2,
                &tols,
            )
            .unwrap();
        let e2 = b
            .add_edge(
                line(Point3::new(1.0, 1.0, 0.0), Vector3::new(-1.0, 0.0, 0.0)),
                (0.0, 1.0),
                v2,
                v3,
                &tols,
            )
            .unwrap();
        let e3 = b
            .add_edge(
                line(Point3::new(0.0, 1.0, 0.0), Vector3::new(0.0, -1.0, 0.0)),
                (0.0, 1.0),
                v3,
                v0,
                &tols,
            )
            .unwrap();
        let plane = ocad_geom::Plane::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        let face = b
            .add_face(
                Surface::Plane(plane),
                false,
                vec![Loop {
                    uses: [e0, e1, e2, e3]
                        .into_iter()
                        .map(|edge| EdgeUse {
                            edge,
                            sense: Sense::Forward,
                        })
                        .collect(),
                }],
                &tols,
            )
            .unwrap();
        b.set_face_window(face, Some((0.0, 1.0, 0.0, 1.0))).unwrap();
        let pcurve =
            ocad_geom::Line2::try_new(Point2::new(0.0, 0.0), Vector2::new(1.0, 0.0)).unwrap();
        b.add_face_pcurve(face, e0, Curve2::Line(pcurve), (0.0, 1.0))
            .unwrap();
        let body = b.build();
        let text = write_step(&[&body], &StepWriteOptions::default()).unwrap();
        assert!(
            text.contains("RECTANGULAR_TRIMMED_SURFACE('',#") && text.contains("ADVANCED_FACE("),
            "loose reversed window missing:\n{text}"
        );
        assert!(
            text.contains("SHELL_BASED_SURFACE_MODEL(")
                && text.contains("MANIFOLD_SURFACE_SHAPE_REPRESENTATION("),
            "loose face shell model missing:\n{text}"
        );
        let back = &read_bodies(&text)[0];
        let face = FaceId(0);
        assert_eq!(back.topo().len_faces(), 1);
        assert!(!back.face(face).unwrap().sense);
        let pcurve = back
            .face_pcurve(face, EdgeId(0))
            .expect("loose pcurve lost");
        let uv = pcurve.curve.point(0.5);
        assert!((uv.x - 0.5).abs() < 1e-9 && uv.y.abs() < 1e-9, "{uv:?}");
        let on_surface = back.face(face).unwrap().surface.point(uv.x, uv.y).unwrap();
        let on_edge = back.edge(EdgeId(0)).unwrap().curve.point(0.5).unwrap();
        assert!(
            (on_surface - on_edge).norm() < 1e-9,
            "{on_surface:?} vs {on_edge:?}"
        );
    }

    #[test]
    fn loose_unwindowed_face_sense_round_trips_through_advanced_face() {
        use ocad_topo::{EdgeUse, Sense};
        let tols = Tolerances::spike();
        let make_body = |sense: bool| -> Body {
            let mut b = ocad_build::BodyBuilder::new();
            let v0 = b.add_vertex(Point3::new(0.0, 0.0, 0.0));
            let v1 = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
            let v2 = b.add_vertex(Point3::new(1.0, 1.0, 0.0));
            let v3 = b.add_vertex(Point3::new(0.0, 1.0, 0.0));
            let line = |origin: Point3<f64>, direction: Vector3<f64>| {
                Curve3::Line(ocad_geom::Line3::try_new(origin, direction).unwrap())
            };
            let edges = [
                b.add_edge(
                    line(Point3::new(0.0, 0.0, 0.0), Vector3::new(1.0, 0.0, 0.0)),
                    (0.0, 1.0),
                    v0,
                    v1,
                    &tols,
                )
                .unwrap(),
                b.add_edge(
                    line(Point3::new(1.0, 0.0, 0.0), Vector3::new(0.0, 1.0, 0.0)),
                    (0.0, 1.0),
                    v1,
                    v2,
                    &tols,
                )
                .unwrap(),
                b.add_edge(
                    line(Point3::new(1.0, 1.0, 0.0), Vector3::new(-1.0, 0.0, 0.0)),
                    (0.0, 1.0),
                    v2,
                    v3,
                    &tols,
                )
                .unwrap(),
                b.add_edge(
                    line(Point3::new(0.0, 1.0, 0.0), Vector3::new(0.0, -1.0, 0.0)),
                    (0.0, 1.0),
                    v3,
                    v0,
                    &tols,
                )
                .unwrap(),
            ];
            let plane = ocad_geom::Plane::try_new(
                Point3::origin(),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
            )
            .unwrap();
            let face = b
                .add_face(
                    Surface::Plane(plane),
                    sense,
                    vec![Loop {
                        uses: edges
                            .into_iter()
                            .map(|edge| EdgeUse {
                                edge,
                                sense: Sense::Forward,
                            })
                            .collect(),
                    }],
                    &tols,
                )
                .unwrap();
            let pcurve =
                ocad_geom::Line2::try_new(Point2::new(0.0, 0.0), Vector2::new(1.0, 0.0)).unwrap();
            b.add_face_pcurve(face, edges[0], Curve2::Line(pcurve), (0.0, 1.0))
                .unwrap();
            b.build()
        };
        for (sense, outward_z) in [(false, -1.0), (true, 1.0)] {
            let body = make_body(sense);
            let text = write_step(&[&body], &StepWriteOptions::default()).unwrap();
            assert!(text.contains("ADVANCED_FACE("), "{text}");
            assert!(!text.contains("ORIENTED_SURFACE("), "{text}");
            assert!(
                text.contains("SHELL_BASED_SURFACE_MODEL(")
                    && text.contains("MANIFOLD_SURFACE_SHAPE_REPRESENTATION("),
                "{text}"
            );
            let back = &read_bodies(&text)[0];
            let face = FaceId(0);
            assert_eq!(back.topo().len_faces(), 1);
            let geometry = back.face(face).unwrap();
            assert_eq!(geometry.sense, sense);
            let normal = geometry.surface.parametrization_normal().unwrap();
            let outward = back.face_outward_normal(face, normal);
            assert!(
                (outward - Vector3::new(0.0, 0.0, outward_z)).norm() < 1e-9,
                "outward {outward:?}"
            );
            let pcurve = back
                .face_pcurve(face, EdgeId(0))
                .expect("loose pcurve lost");
            let uv = pcurve.curve.point(0.5);
            assert!((uv.x - 0.5).abs() < 1e-9 && uv.y.abs() < 1e-9, "{uv:?}");
            let on_surface = geometry.surface.point(uv.x, uv.y).unwrap();
            let on_edge = back.edge(EdgeId(0)).unwrap().curve.point(0.5).unwrap();
            assert!(
                (on_surface - on_edge).norm() < 1e-9,
                "{on_surface:?} vs {on_edge:?}"
            );
        }
        let ap203 = StepWriteOptions {
            schema: StepSchema::Ap203,
            ..StepWriteOptions::default()
        };
        let body = make_body(false);
        let text = write_step(&[&body], &ap203).unwrap();
        assert!(text.contains("ADVANCED_FACE("), "{text}");
    }

    #[test]
    fn loose_unwindowed_spline_face_sense_round_trips_through_advanced_face() {
        let tols = Tolerances::spike();
        for rational in [false, true] {
            let weight = |w: f64| if rational { w } else { 1.0 };
            let controls = vec![
                Vector4::new(0.0, 0.0, 0.0, weight(1.0)),
                Vector4::new(1.0, 0.0, 0.0, weight(2.0)),
                Vector4::new(0.0, 1.0, 0.0, weight(1.0)),
                Vector4::new(1.0, 1.0, 0.0, weight(1.5)),
            ];
            let surface = ocad_geom::BSplineSurface::try_new(
                1,
                1,
                vec![0.0, 0.0, 1.0, 1.0],
                vec![0.0, 0.0, 1.0, 1.0],
                controls,
            )
            .unwrap();
            let mut b = ocad_build::BodyBuilder::new();
            b.add_face(Surface::Spline(surface), false, Vec::new(), &tols)
                .unwrap();
            let body = b.build();
            let text = write_step(&[&body], &StepWriteOptions::default()).unwrap();
            assert!(
                text.contains("ADVANCED_FACE(") && text.contains("B_SPLINE_SURFACE"),
                "{text}"
            );
            assert!(
                text.contains("SHELL_BASED_SURFACE_MODEL(")
                    && text.contains("MANIFOLD_SURFACE_SHAPE_REPRESENTATION("),
                "{text}"
            );
            assert!(!text.contains("GEOMETRICALLY_BOUNDED_SURFACE"), "{text}");
            if rational {
                assert!(text.contains("RATIONAL_B_SPLINE_SURFACE("), "{text}");
            } else {
                assert!(!text.contains("RATIONAL_B_SPLINE_SURFACE"), "{text}");
            }
            let back = &read_bodies(&text)[0];
            assert_eq!(back.topo().len_faces(), 1);
            assert!(!back.face(FaceId(0)).unwrap().sense);
        }
    }

    #[test]
    fn round_trips_an_offset_pcurve() {
        let tols = Tolerances::spike();
        let mut b = ocad_build::BodyBuilder::new();
        let seam = b.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let circle = ocad_geom::Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let edge = b
            .add_edge(
                Curve3::Circle(circle),
                (0.0, std::f64::consts::TAU),
                seam,
                seam,
                &tols,
            )
            .unwrap();
        let plane = ocad_geom::Plane::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
        )
        .unwrap();
        let face = b
            .add_face(
                Surface::Plane(plane),
                true,
                vec![ocad_topo::Loop {
                    uses: vec![ocad_topo::EdgeUse {
                        edge,
                        sense: ocad_topo::Sense::Forward,
                    }],
                }],
                &tols,
            )
            .unwrap();
        let basis = Curve2::Circle(
            ocad_geom::Circle2::try_new(Point2::origin(), Vector2::new(1.0, 0.0), None, 0.5)
                .unwrap(),
        );
        let offset = Curve2::Offset(Box::new(ocad_geom::OffsetCurve2 {
            basis,
            distance: 0.5,
        }));
        b.add_face_pcurve(face, edge, offset, (0.0, std::f64::consts::TAU))
            .unwrap();
        b.add_shell(
            vec![ocad_topo::FaceUse {
                face,
                sense: ocad_topo::Sense::Forward,
            }],
            &tols,
        )
        .unwrap();
        let body = b.build();
        let text = write_step(&[&body], &StepWriteOptions::default()).unwrap();
        assert!(text.contains("OFFSET_CURVE_2D('',#"), "{text}");
        let back = &read_bodies(&text)[0];
        let pcurve = back
            .face_pcurve(FaceId(0), EdgeId(0))
            .expect("offset pcurve lost");
        let Curve2::Offset(offset) = &pcurve.curve else {
            panic!("expected offset pcurve");
        };
        assert!((offset.distance - 0.5).abs() < 1e-9, "{}", offset.distance);
        let p = pcurve.curve.point(0.0);
        assert!((p.x - 1.0).abs() < 1e-9 && p.y.abs() < 1e-9, "{p:?}");
    }

    #[test]
    fn writes_cone_pcurves_in_axial_parameterization() {
        let tols = Tolerances::spike();
        let mut b = ocad_build::BodyBuilder::new();
        let seam = b.add_vertex(Point3::new(1.0, 0.0, 1.0));
        let circle = ocad_geom::Circle3::try_new(
            Point3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
        )
        .unwrap();
        let edge = b
            .add_edge(
                Curve3::Circle(circle),
                (0.0, std::f64::consts::TAU),
                seam,
                seam,
                &tols,
            )
            .unwrap();
        let cone = ocad_geom::Cone::try_new(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            std::f64::consts::FRAC_PI_4,
        )
        .unwrap();
        let face = b
            .add_face(
                Surface::Cone(cone),
                true,
                vec![ocad_topo::Loop {
                    uses: vec![ocad_topo::EdgeUse {
                        edge,
                        sense: ocad_topo::Sense::Forward,
                    }],
                }],
                &tols,
            )
            .unwrap();
        let pcurve =
            ocad_geom::Line2::try_new(Point2::new(0.0, 1.0), Vector2::new(1.0, 0.0)).unwrap();
        b.add_face_pcurve(
            face,
            edge,
            Curve2::Line(pcurve),
            (0.0, std::f64::consts::TAU),
        )
        .unwrap();
        b.add_shell(
            vec![ocad_topo::FaceUse {
                face,
                sense: ocad_topo::Sense::Forward,
            }],
            &tols,
        )
        .unwrap();
        let body = b.build();
        let factors = pcurve_factors(&body.face(face).unwrap().surface, 1.0);
        assert!((factors.1 - 1.0).abs() < 1e-12, "cone v factor {factors:?}");
        let text = write_step(&[&body], &StepWriteOptions::default()).unwrap();
        assert!(
            text.contains("CARTESIAN_POINT('',(0.,1.0))"),
            "cone pcurve v was not written in axial parameters:\n{text}"
        );
        let back = &read_bodies(&text)[0];
        let pcurve = back
            .face_pcurve(FaceId(0), EdgeId(0))
            .expect("cone pcurve lost");
        for t in [0.0, 0.5, 1.5] {
            let uv = pcurve.curve.point(t);
            assert!((uv.x - t).abs() < 1e-9, "u drifted at {t}: {uv:?}");
            assert!((uv.y - 1.0).abs() < 1e-7, "v drifted at {t}: {uv:?}");
            let on_cone = back
                .face(FaceId(0))
                .unwrap()
                .surface
                .point(uv.x, uv.y)
                .unwrap();
            let on_edge = back.edge(EdgeId(0)).unwrap().curve.point(t).unwrap();
            assert!(
                (on_cone - on_edge).norm() < 1e-7,
                "pcurve drift at {t}: {on_cone:?} vs {on_edge:?}"
            );
        }
    }

    #[test]
    fn writes_negative_cone_as_positive_angle_with_reflected_pcurve() {
        let tols = Tolerances::spike();
        let tau = std::f64::consts::TAU;
        for window in [false, true] {
            let mut b = ocad_build::BodyBuilder::new();
            let seam = b.add_vertex(Point3::new(1.0, 0.0, 1.0));
            let circle = ocad_geom::Circle3::try_new(
                Point3::new(0.0, 0.0, 1.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                1.0,
            )
            .unwrap();
            let edge = b
                .add_edge(Curve3::Circle(circle), (0.0, tau), seam, seam, &tols)
                .unwrap();
            let cone = ocad_geom::Cone::try_new(
                Point3::origin(),
                Vector3::new(0.0, 0.0, 1.0),
                Vector3::new(1.0, 0.0, 0.0),
                Vector3::new(0.0, 1.0, 0.0),
                -std::f64::consts::FRAC_PI_4,
            )
            .unwrap();
            let face = b
                .add_face(
                    Surface::Cone(cone.clone()),
                    true,
                    vec![Loop {
                        uses: vec![ocad_topo::EdgeUse {
                            edge,
                            sense: ocad_topo::Sense::Forward,
                        }],
                    }],
                    &tols,
                )
                .unwrap();
            if window {
                b.set_face_window(face, Some((0.0, tau, 1.0, 2.0))).unwrap();
            }
            let pcurve = ocad_geom::Line2::try_new(
                Point2::new(std::f64::consts::PI, 1.0),
                Vector2::new(1.0, 0.0),
            )
            .unwrap();
            b.add_face_pcurve(face, edge, Curve2::Line(pcurve), (0.0, tau))
                .unwrap();
            b.add_shell(
                vec![ocad_topo::FaceUse {
                    face,
                    sense: ocad_topo::Sense::Forward,
                }],
                &tols,
            )
            .unwrap();
            let body = b.build();
            let text = write_step(&[&body], &StepWriteOptions::default()).unwrap();
            let cone_line = text
                .lines()
                .find(|line| line.contains("=CONICAL_SURFACE("))
                .unwrap();
            let angle: f64 = cone_line
                .rsplit(',')
                .next()
                .unwrap()
                .trim_end_matches(");")
                .parse()
                .unwrap();
            assert!(
                (angle - std::f64::consts::FRAC_PI_4).abs() < 1e-12,
                "negative cone angle was not canonicalized: {cone_line}"
            );
            let back = &read_bodies(&text)[0];
            let face_geometry = back.face(face).unwrap();
            let Surface::Cone(back_cone) = &face_geometry.surface else {
                panic!("expected a cone after the round trip");
            };
            assert!((back_cone.semi_angle() - std::f64::consts::FRAC_PI_4).abs() < 1e-12);
            match face_geometry.window {
                Some((u1, u2, v1, v2)) if window => {
                    assert!((u1 - tau).abs() < 1e-9, "window u1 {u1}");
                    assert!(u2.abs() < 1e-9, "window u2 {u2}");
                    assert!((v1 + 1.0).abs() < 1e-9, "window v1 {v1}");
                    assert!((v2 + 2.0).abs() < 1e-9, "window v2 {v2}");
                }
                None if !window => {}
                other => panic!("unexpected window {other:?}"),
            }
            let pcurve = back.face_pcurve(face, EdgeId(0)).expect("cone pcurve lost");
            for t in [0.0, 0.5, 1.5, 4.0] {
                let uv = pcurve.curve.point(t);
                let on_cone = face_geometry.surface.point(uv.x, uv.y).unwrap();
                let on_edge = back.edge(EdgeId(0)).unwrap().curve.point(t).unwrap();
                assert!(
                    (on_cone - on_edge).norm() < 1e-7,
                    "pcurve drift at {t}: {on_cone:?} vs {on_edge:?}"
                );
            }
            let original = ocad_geom::AnalyticSurface::Cone(cone.clone());
            let canonical = ocad_geom::AnalyticSurface::Cone(back_cone.clone());
            for (u, v) in [(0.3, 0.7), (2.0, 1.5)] {
                let expected = cone.point(u, v);
                let mapped = ((tau - u).rem_euclid(tau), -v);
                let got = back_cone.point(mapped.0, mapped.1);
                assert!(
                    (expected - got).norm() < 1e-9,
                    "negative cone point drifted at ({u},{v}): {expected:?} vs {got:?}"
                );
                let original_normal = original.evaluate(u, v).normal;
                let canonical_normal = canonical.evaluate(mapped.0, mapped.1).normal;
                assert!(
                    (original_normal - canonical_normal).norm() < 1e-9,
                    "negative cone normal drifted at ({u},{v}): {original_normal:?} vs {canonical_normal:?}"
                );
            }
        }
    }

    #[test]
    fn round_trips_a_seam_bounded_whole_sphere_with_pole_loops() {
        // The shape the whole-sphere heal merge emits: one meridian seam
        // with two period-apart pcurve branches plus one degenerate pole
        // loop per pole.
        let tols = Tolerances::spike();
        let mut b = ocad_build::BodyBuilder::new();
        let south = b.add_vertex(Point3::new(0.0, 0.0, -1.0));
        let north = b.add_vertex(Point3::new(0.0, 0.0, 1.0));
        let meridian = ocad_geom::Circle3::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            1.0,
        )
        .unwrap();
        let seam = b
            .add_edge(
                Curve3::Circle(meridian),
                (-0.5 * std::f64::consts::PI, 0.5 * std::f64::consts::PI),
                south,
                north,
                &tols,
            )
            .unwrap();
        let pole_north = b.add_degenerated_edge(north, &tols).unwrap();
        let pole_south = b.add_degenerated_edge(south, &tols).unwrap();
        let sphere = ocad_geom::Sphere::try_new(
            Point3::origin(),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            1.0,
        )
        .unwrap();
        let face = b
            .add_face(
                Surface::Sphere(sphere),
                true,
                vec![
                    Loop {
                        uses: vec![
                            ocad_topo::EdgeUse {
                                edge: seam,
                                sense: ocad_topo::Sense::Forward,
                            },
                            ocad_topo::EdgeUse {
                                edge: seam,
                                sense: ocad_topo::Sense::Reversed,
                            },
                        ],
                    },
                    Loop {
                        uses: vec![ocad_topo::EdgeUse {
                            edge: pole_north,
                            sense: ocad_topo::Sense::Forward,
                        }],
                    },
                    Loop {
                        uses: vec![ocad_topo::EdgeUse {
                            edge: pole_south,
                            sense: ocad_topo::Sense::Forward,
                        }],
                    },
                ],
                &tols,
            )
            .unwrap();
        b.set_face_outer(face, vec![true, false, false]).unwrap();
        let half_pi = 0.5 * std::f64::consts::PI;
        let tau = std::f64::consts::TAU;
        // The line parameter is the edge parameter: origin at t = 0, unit
        // rise, so v(t) = t on both branches; the reversed branch sits a
        // whole turn away in u.
        let up = Curve2::Line(
            ocad_geom::Line2::try_new(Point2::new(0.0, 0.0), Vector2::new(0.0, 1.0)).unwrap(),
        );
        let down = Curve2::Line(
            ocad_geom::Line2::try_new(Point2::new(tau, 0.0), Vector2::new(0.0, 1.0)).unwrap(),
        );
        let seam_range = (-half_pi, half_pi);
        b.add_face_pcurve_with_sense(
            face,
            seam,
            up.clone(),
            seam_range,
            Some(ocad_topo::Sense::Forward),
        )
        .unwrap();
        b.add_face_pcurve_with_sense(
            face,
            seam,
            down.clone(),
            seam_range,
            Some(ocad_topo::Sense::Reversed),
        )
        .unwrap();
        b.add_shell(
            vec![ocad_topo::FaceUse {
                face,
                sense: ocad_topo::Sense::Forward,
            }],
            &tols,
        )
        .unwrap();
        let body = b.build();
        let text = write_step(&[&body], &StepWriteOptions::default()).unwrap();
        assert!(text.contains("SEAM_CURVE("), "no seam curve:\n{text}");
        assert!(
            text.contains("VERTEX_LOOP("),
            "no pole vertex loops:\n{text}"
        );
        let back = &read_bodies(&text)[0];
        assert_eq!(back.topo().len_faces(), 1);
        assert_eq!(back.topo().len_edges(), 3);
        assert_eq!(back.topo().len_vertices(), 2);
        let loops = back.topo().face_loops(FaceId(0)).unwrap();
        assert_eq!(loops.len(), 3);
        assert_eq!(loops[0].uses.len(), 2);
        let back_seam = loops[0].uses[0].edge;
        let branches: Vec<_> = back.face_pcurves(FaceId(0), back_seam).collect();
        assert_eq!(branches.len(), 2, "seam lost a pcurve branch");
        // Each branch stays at one longitude; the two longitudes differ by a
        // whole turn. The reader may re-base the parameter window, so both
        // evaluations ride the branch's own range.
        let u: Vec<f64> = branches
            .iter()
            .map(|p| {
                let lo = p.range.0.min(p.range.1);
                let hi = p.range.0.max(p.range.1);
                let a = p.curve.point(lo);
                let b = p.curve.point(hi);
                assert!((a.x - b.x).abs() < 1e-9, "branch drifts in u: {a:?} {b:?}");
                assert!(
                    ((a.y + half_pi).abs() < 1e-9 && (b.y - half_pi).abs() < 1e-9)
                        || ((b.y + half_pi).abs() < 1e-9 && (a.y - half_pi).abs() < 1e-9),
                    "branch v must span the poles: {a:?} {b:?}"
                );
                a.x
            })
            .collect();
        assert!(
            ((u[0] - u[1]).abs() - tau).abs() < 1e-9,
            "branch u must differ by a whole turn: {u:?}"
        );
        for pole_loop in &loops[1..] {
            assert!(back.edge(pole_loop.uses[0].edge).unwrap().degenerated);
        }
    }

    #[test]
    fn writes_an_assembly_tree_with_occurrence_transforms() {
        let base = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let post = box_solid([2.0, 0.0, 0.0], 2.0, 2.0, 2.0).unwrap();
        let root = StepProduct {
            name: "root".to_string(),
            share_key: None,
            parts: vec![StepPart {
                body: base,
                name: "base".to_string(),
                colour: None,
                transparency: None,
                labels: Default::default(),
                groups: Default::default(),
                source: None,
                face_colours: BTreeMap::new(),
                hidden_faces: BTreeSet::new(),
                edge_colours: BTreeMap::new(),
                hidden_edges: BTreeSet::new(),
                hidden: false,
            }],
            children: vec![StepOccurrence {
                child: StepProduct {
                    name: "post".to_string(),
                    share_key: Some(7),
                    parts: vec![StepPart {
                        body: post,
                        name: "post".to_string(),
                        colour: None,
                        transparency: None,
                        labels: Default::default(),
                        groups: Default::default(),
                        source: None,
                        face_colours: BTreeMap::new(),
                        hidden_faces: BTreeSet::new(),
                        edge_colours: BTreeMap::new(),
                        hidden_edges: BTreeSet::new(),
                        hidden: false,
                    }],
                    children: Vec::new(),
                },
                transform: Rigid3::new(
                    nalgebra::Matrix3::identity(),
                    nalgebra::Vector3::new(5.0, 0.0, 0.0),
                ),
                scale: 1.0,
                name: String::new(),
                source_id: None,
                colour: None,
                face_colours: BTreeMap::new(),
                hidden_faces: BTreeSet::new(),
                edge_colours: BTreeMap::new(),
                hidden_edges: BTreeSet::new(),
                hidden: false,
            }],
        };
        let text = write_assembly(&root, &StepWriteOptions::default()).unwrap();
        assert!(text.contains("NEXT_ASSEMBLY_USAGE_OCCURRENCE("));
        assert!(text.contains("ITEM_DEFINED_TRANSFORMATION("));
        assert!(text.contains("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION("));
        assert!(text.contains("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION("));
        let file = parse_text(&text);
        assert_eq!(file.assembly.occurrences.len(), 1);
        let occurrence = &file.assembly.occurrences[0];
        assert_eq!(occurrence.name, "post");
        let transform = file
            .occurrence_transform(occurrence)
            .expect("occurrence placement lost");
        assert!((transform.translation.x - 5.0).abs() < 1e-12);
        let (min, max) = file
            .instantiated_bounds()
            .expect("instantiated bounds missing");
        assert!(min.x.abs() < 1e-9 && max.x > 8.0, "bounds {min:?}..{max:?}");
        assert_eq!(file.assembly_root(), Some(occurrence.parent_definition));
        let bodies = file.instantiated_bodies(&Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 2, "assembly instances");
        let mut xs: Vec<f64> = bodies
            .iter()
            .map(|body| {
                (0..body.topo().len_vertices())
                    .filter_map(|index| body.point(VertexId(index as u32)).ok())
                    .map(|p| p.x)
                    .fold(f64::INFINITY, f64::min)
            })
            .collect();
        xs.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert!((xs[0] - 0.0).abs() < 1e-9, "base min x {}", xs[0]);
        assert!((xs[1] - 7.0).abs() < 1e-9, "child min x {}", xs[1]);
    }

    #[test]
    fn assembly_topology_maps_each_source_definition_to_its_product_shape() {
        let base = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let post = box_solid([2.0, 0.0, 0.0], 2.0, 2.0, 2.0).unwrap();
        let root = StepProduct {
            name: "root".to_string(),
            share_key: Some(1),
            parts: vec![StepPart::from(&base)],
            children: vec![StepOccurrence {
                child: StepProduct {
                    name: "post".to_string(),
                    share_key: Some(7),
                    parts: vec![StepPart::from(&post)],
                    children: Vec::new(),
                },
                transform: Rigid3::new(
                    nalgebra::Matrix3::identity(),
                    nalgebra::Vector3::new(5.0, 0.0, 0.0),
                ),
                scale: 1.0,
                name: String::new(),

                source_id: None,

                colour: None,
                face_colours: BTreeMap::new(),
                hidden_faces: BTreeSet::new(),
                edge_colours: BTreeMap::new(),
                hidden_edges: BTreeSet::new(),
                hidden: false,
            }],
        };
        let written = write_assembly_with_topology(&root, &StepWriteOptions::default()).unwrap();
        assert_eq!(
            written.product_shapes.get(&1),
            Some(&written.root_definition_shape)
        );
        let child_shape = *written
            .product_shapes
            .get(&7)
            .expect("child product definition shape");
        assert_ne!(child_shape, written.root_definition_shape);
        let file = parse_text(&written.text);
        let child_entity = file
            .entities
            .get(&child_shape)
            .expect("written child product definition shape");
        let definition = child_entity
            .params
            .iter()
            .filter_map(|param| match param {
                crate::parser::Param::Reference(id) => Some(*id),
                _ => None,
            })
            .next_back()
            .expect("child definition reference");
        assert_ne!(definition, written.root_definition);
    }

    #[test]
    fn writes_scaled_occurrence_similarity_and_reads_back_scaled_body() {
        let body = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let root = StepProduct {
            name: "asm".to_string(),
            share_key: None,
            parts: Vec::new(),
            children: vec![StepOccurrence {
                child: StepProduct::from_parts("part", vec![StepPart::from(&body)]),
                transform: Rigid3::new(
                    nalgebra::Matrix3::identity(),
                    nalgebra::Vector3::new(10.0, 0.0, 0.0),
                ),
                scale: 2.0,
                name: String::new(),

                source_id: None,

                colour: None,
                face_colours: BTreeMap::new(),
                hidden_faces: BTreeSet::new(),
                edge_colours: BTreeMap::new(),
                hidden_edges: BTreeSet::new(),
                hidden: false,
            }],
        };
        let text = write_assembly(&root, &StepWriteOptions::default()).unwrap();
        assert!(
            text.contains("CARTESIAN_TRANSFORMATION_OPERATOR_3D("),
            "scaled occurrence was flattened:\n{text}"
        );
        let file = parse_text(&text);
        assert_eq!(file.assembly.occurrences.len(), 1);
        let occurrence = &file.assembly.occurrences[0];
        let transform = file
            .occurrence_transform(occurrence)
            .expect("scaled occurrence transform");
        assert!((transform.scale - 2.0).abs() < 1e-12);
        assert!((transform.translation - nalgebra::Vector3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
        let (min, max) = file.instantiated_bounds().unwrap();
        assert!(
            (min - nalgebra::Point3::new(10.0, 0.0, 0.0)).norm() < 1e-9,
            "{min:?}"
        );
        assert!(
            (max - nalgebra::Point3::new(12.0, 2.0, 2.0)).norm() < 1e-9,
            "{max:?}"
        );
        let bodies = file.instantiated_bodies(&Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 1);
        let tree = crate::assembly_tree::assembly_product_tree(&file, &Tolerances::spike())
            .unwrap()
            .unwrap();
        assert_eq!(tree.children.len(), 1);
        assert!((tree.children[0].scale - 2.0).abs() < 1e-12);
        let written = write_assembly(&tree, &StepWriteOptions::default()).unwrap();
        let back = parse_text(&written);
        let back_transform = back
            .occurrence_transform(&back.assembly.occurrences[0])
            .unwrap();
        assert!((back_transform.scale - 2.0).abs() < 1e-12);
    }

    /// A definition placed twice must keep its single product chain and
    /// geometry: the file carries one solid and two usage records, and the
    /// re-read tree resolves both placements back to distinct transforms.
    #[test]
    fn writes_a_shared_child_definition_once() {
        let bolt = cylinder_solid(1.0, 4.0).unwrap();
        let child = StepProduct {
            name: "bolt".to_string(),
            share_key: Some(42),
            parts: vec![StepPart::from(&bolt)],
            children: Vec::new(),
        };
        let root = StepProduct {
            name: "plate".to_string(),
            share_key: Some(1),
            parts: Vec::new(),
            children: vec![
                StepOccurrence {
                    child: child.clone(),
                    transform: Rigid3::new(
                        nalgebra::Matrix3::identity(),
                        nalgebra::Vector3::new(0.0, 0.0, 0.0),
                    ),
                    scale: 1.0,
                    name: String::new(),

                    source_id: None,

                    colour: None,
                    face_colours: BTreeMap::new(),
                    hidden_faces: BTreeSet::new(),
                    edge_colours: BTreeMap::new(),
                    hidden_edges: BTreeSet::new(),
                    hidden: false,
                },
                StepOccurrence {
                    child,
                    transform: Rigid3::new(
                        nalgebra::Matrix3::identity(),
                        nalgebra::Vector3::new(10.0, 0.0, 0.0),
                    ),
                    scale: 1.0,
                    name: String::new(),

                    source_id: None,

                    colour: None,
                    face_colours: BTreeMap::new(),
                    hidden_faces: BTreeSet::new(),
                    edge_colours: BTreeMap::new(),
                    hidden_edges: BTreeSet::new(),
                    hidden: false,
                },
            ],
        };
        let text = write_assembly(&root, &StepWriteOptions::default()).unwrap();
        assert_eq!(text.matches("MANIFOLD_SOLID_BREP(").count(), 1);
        assert_eq!(text.matches("NEXT_ASSEMBLY_USAGE_OCCURRENCE(").count(), 2);
        assert!(text.contains("NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','bolt'"));
        assert!(text.contains("NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','bolt'"));
        let file = parse_text(&text);
        assert_eq!(file.assembly.occurrences.len(), 2);
        let transforms: Vec<_> = file
            .assembly
            .occurrences
            .iter()
            .map(|o| file.occurrence_transform(o).unwrap())
            .collect();
        assert!((transforms[0].translation.x - 0.0).abs() < 1e-12);
        assert!((transforms[1].translation.x - 10.0).abs() < 1e-12);
        assert!(file.assembly_root().is_some());
        let bodies = file.instantiated_bodies(&Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 2, "both occurrences instantiate");
        let (min, max) = file.instantiated_bounds().unwrap();
        assert!((min.x - -1.0).abs() < 1e-9 && (max.x - 11.0).abs() < 1e-9);
    }

    /// A root with no own geometry is a pure assembly: its representation
    /// holds only the placement axes, and the children still resolve.
    #[test]
    fn writes_edge_styles_and_hidden_edges() {
        let body = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        assert!(body.topo().len_edges() >= 3);
        let part = StepPart::from(&body)
            .with_edge_colour(0, [1.0, 0.0, 0.0])
            .with_edge_colour(1, [0.0, 1.0, 0.0])
            .with_hidden_edge(1)
            .with_hidden_edge(2);
        let written = write_parts_with_topology(&[part], &StepWriteOptions::default()).unwrap();
        assert!(written.text.contains("CURVE_STYLE("));
        assert!(
            written
                .text
                .contains("DRAUGHTING_PRE_DEFINED_CURVE_FONT('continuous')")
        );
        let file = parse_text(&written.text);
        let edges: Vec<u64> = written.bodies[0]
            .edges
            .iter()
            .map(|edge| edge.expect("non-degenerate box edge"))
            .collect();
        let curve_colour = |index: usize| {
            file.plain_curve_colour_of(edges[index])
                .map(|colour| [colour.red, colour.green, colour.blue])
        };
        assert_eq!(curve_colour(0), Some([1.0, 0.0, 0.0]));
        assert_eq!(curve_colour(1), Some([0.0, 1.0, 0.0]));
        assert_eq!(curve_colour(2), Some([1.0, 1.0, 1.0]));
        assert!(file.item_visible(edges[0]));
        assert!(!file.item_visible(edges[1]));
        assert!(!file.item_visible(edges[2]));

        let out_of_range = StepPart::from(&body).with_edge_colour(99, [1.0, 0.0, 0.0]);
        assert_eq!(
            write_parts(&[out_of_range], &StepWriteOptions::default()),
            Err(WriteError::Invalid("edge index out of range or degenerate"))
        );
        let tessellated = StepWriteOptions {
            tessellated: true,
            ..StepWriteOptions::default()
        };
        let styled = StepPart::from(&body).with_edge_colour(0, [1.0, 0.0, 0.0]);
        assert_eq!(
            write_parts(&[styled], &tessellated),
            Err(WriteError::Invalid("edge styles require B-rep export"))
        );
    }

    #[test]
    fn writes_occurrence_edge_styles_and_hidden_edges() {
        let child_body = box_solid([0.0, 0.0, 0.0], 1.0, 2.0, 3.0).unwrap();
        assert!(child_body.topo().len_edges() >= 3);
        let child = StepProduct {
            name: "child".to_string(),
            share_key: Some(7),
            parts: vec![StepPart::from(&child_body)],
            children: Vec::new(),
        };
        let root = StepProduct {
            name: "root".to_string(),
            share_key: Some(1),
            parts: Vec::new(),
            children: vec![StepOccurrence {
                child,
                transform: Rigid3::identity(),
                scale: 1.0,
                name: "styled".to_string(),
                source_id: Some(40),
                colour: None,
                face_colours: BTreeMap::new(),
                hidden_faces: BTreeSet::new(),
                edge_colours: BTreeMap::from([((0, 0), [0.0, 0.0, 1.0])]),
                hidden_edges: BTreeSet::from([(0, 1)]),
                hidden: false,
            }],
        };
        let text = write_assembly(&root, &StepWriteOptions::default()).unwrap();
        assert!(text.contains("CURVE_STYLE("));
        assert!(text.contains("INVISIBILITY(("));
        let file = parse_text(&text);
        let occurrence = file
            .assembly()
            .occurrences
            .iter()
            .find(|occurrence| occurrence.name == "styled")
            .unwrap();
        let child_definition = file
            .assembly()
            .products
            .iter()
            .find(|product| product.name == "child")
            .unwrap()
            .definition;
        let bodies = file
            .definition_bodies_with_sources(child_definition, &Tolerances::spike())
            .unwrap();
        let source = &bodies[0].source;
        let edge = |index: usize| source.edges[index].unwrap();
        let colour = |index: usize| {
            file.curve_colour_of(edge(index), Some(occurrence.id))
                .map(|colour| [colour.red, colour.green, colour.blue])
        };
        assert_eq!(colour(0), Some([0.0, 0.0, 1.0]));
        assert_eq!(colour(1), Some([1.0, 1.0, 1.0]));
        assert!(
            file.metadata()
                .contextual_hidden_items
                .get(&occurrence.id)
                .is_some_and(|hidden| hidden.contains(&edge(1)))
        );
        let tree = crate::assembly_tree::assembly_product_tree(&file, &Tolerances::spike())
            .unwrap()
            .unwrap();
        assert_eq!(
            tree.children[0].edge_colours.get(&(0, 0)),
            Some(&[0.0, 0.0, 1.0])
        );
        assert!(tree.children[0].hidden_edges.contains(&(0, 1)));
    }

    #[test]
    fn writes_hidden_parts_and_occurrences() {
        let body = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let part = StepPart::from(&body).with_hidden(true);
        let text = write_parts(&[part], &StepWriteOptions::default()).unwrap();
        assert!(text.contains("INVISIBILITY(("));
        let file = parse_text(&text);
        assert_eq!(file.metadata().styled_items.len(), 1);
        assert!(!file.metadata().styled_items[0].visible);
        let step = crate::build_step_assembly(
            &file,
            &Tolerances::spike(),
            &crate::AssemblyBuildOptions::structure_only(),
        )
        .unwrap();
        let root = step.root_instance(0).or_else(|| {
            file.assembly()
                .products
                .first()
                .and_then(|product| step.root_instance(product.definition))
        });
        if let Some(root) = root {
            assert!(!step.assembly().instance(root).unwrap().visible());
        }

        let coloured = StepPart::from(&body)
            .with_colour([0.2, 0.4, 0.6])
            .with_hidden(true);
        let colour_text = write_parts(&[coloured], &StepWriteOptions::default()).unwrap();
        let colour_file = parse_text(&colour_text);
        assert_eq!(colour_file.metadata().styled_items.len(), 1);
        assert!(!colour_file.metadata().styled_items[0].visible);

        let child = StepProduct {
            name: "child".to_string(),
            share_key: Some(7),
            parts: vec![StepPart::from(&body)],
            children: Vec::new(),
        };
        let root = StepProduct {
            name: "root".to_string(),
            share_key: Some(1),
            parts: Vec::new(),
            children: vec![StepOccurrence {
                child,
                transform: Rigid3::identity(),
                scale: 1.0,
                name: "hidden".to_string(),
                source_id: Some(50),
                colour: None,
                face_colours: BTreeMap::new(),
                hidden_faces: BTreeSet::new(),
                edge_colours: BTreeMap::new(),
                hidden_edges: BTreeSet::new(),
                hidden: true,
            }],
        };
        let text = write_assembly(&root, &StepWriteOptions::default()).unwrap();
        let file = parse_text(&text);
        let occurrence = file
            .assembly()
            .occurrences
            .iter()
            .find(|occurrence| occurrence.name == "hidden")
            .unwrap();
        assert!(file.metadata().hidden_items.contains(&occurrence.id));
        let step = crate::build_step_assembly(
            &file,
            &Tolerances::spike(),
            &crate::AssemblyBuildOptions::with_geometry(),
        )
        .unwrap();
        let instance = step.occurrence_id(occurrence.id).unwrap();
        assert!(!step.assembly().instance(instance).unwrap().visible());
        let tree = crate::assembly_tree::assembly_product_tree(&file, &Tolerances::spike())
            .unwrap()
            .unwrap();
        assert!(tree.children[0].hidden);
    }

    #[test]
    fn writes_occurrence_colour_with_context_style() {
        let child_body = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let child = StepProduct {
            name: "child".to_string(),
            share_key: Some(7),
            parts: vec![StepPart::from(&child_body)],
            children: Vec::new(),
        };
        let root = StepProduct {
            name: "root".to_string(),
            share_key: Some(1),
            parts: Vec::new(),
            children: vec![
                StepOccurrence {
                    child: child.clone(),
                    transform: Rigid3::identity(),
                    scale: 1.0,
                    name: "coloured".to_string(),
                    source_id: Some(20),
                    colour: Some([0.2, 0.4, 0.6]),
                    face_colours: BTreeMap::new(),
                    hidden_faces: BTreeSet::new(),
                    edge_colours: BTreeMap::new(),
                    hidden_edges: BTreeSet::new(),
                    hidden: false,
                },
                StepOccurrence {
                    child,
                    transform: Rigid3::new(
                        nalgebra::Matrix3::identity(),
                        nalgebra::Vector3::new(5.0, 0.0, 0.0),
                    ),
                    scale: 1.0,
                    name: "plain".to_string(),
                    source_id: Some(21),
                    colour: None,
                    face_colours: BTreeMap::new(),
                    hidden_faces: BTreeSet::new(),
                    edge_colours: BTreeMap::new(),
                    hidden_edges: BTreeSet::new(),
                    hidden: false,
                },
            ],
        };
        let text = write_assembly(&root, &StepWriteOptions::default()).unwrap();
        assert!(text.contains("PRESENTATION_STYLE_BY_CONTEXT("));
        let file = parse_text(&text);
        let coloured = file
            .assembly()
            .occurrences
            .iter()
            .find(|occurrence| occurrence.name == "coloured")
            .unwrap();
        let plain = file
            .assembly()
            .occurrences
            .iter()
            .find(|occurrence| occurrence.name == "plain")
            .unwrap();
        let colour = file.colour_of(coloured.id).unwrap();
        assert_eq!([colour.red, colour.green, colour.blue], [0.2, 0.4, 0.6]);
        assert!(file.colour_of(plain.id).is_none());
        let tree = crate::assembly_tree::assembly_product_tree(&file, &Tolerances::spike())
            .unwrap()
            .unwrap();
        assert_eq!(tree.children[0].colour, Some([0.2, 0.4, 0.6]));
        assert_eq!(tree.children[1].colour, None);
    }

    #[test]
    fn writes_occurrence_face_styles_and_hidden_faces() {
        let child_body = box_solid([0.0, 0.0, 0.0], 1.0, 2.0, 3.0).unwrap();
        assert!(child_body.topo().len_faces() >= 3);
        let child = StepProduct {
            name: "child".to_string(),
            share_key: Some(7),
            parts: vec![StepPart::from(&child_body)],
            children: Vec::new(),
        };
        let root = StepProduct {
            name: "root".to_string(),
            share_key: Some(1),
            parts: Vec::new(),
            children: vec![StepOccurrence {
                child,
                transform: Rigid3::identity(),
                scale: 1.0,
                name: "styled".to_string(),
                source_id: Some(30),
                colour: None,
                face_colours: BTreeMap::from([
                    ((0, 0), [1.0, 0.0, 0.0]),
                    ((0, 1), [0.0, 1.0, 0.0]),
                ]),
                hidden_faces: BTreeSet::from([(0, 1), (0, 2)]),
                edge_colours: BTreeMap::new(),
                hidden_edges: BTreeSet::new(),
                hidden: false,
            }],
        };
        let text = write_assembly(&root, &StepWriteOptions::default()).unwrap();
        assert!(text.contains("INVISIBILITY(("));
        let file = parse_text(&text);
        let occurrence = file
            .assembly()
            .occurrences
            .iter()
            .find(|occurrence| occurrence.name == "styled")
            .unwrap();
        let child_definition = file
            .assembly()
            .products
            .iter()
            .find(|product| product.name == "child")
            .unwrap()
            .definition;
        let bodies = file
            .definition_bodies_with_sources(child_definition, &Tolerances::spike())
            .unwrap();
        let source = &bodies[0].source;
        let face = |index: usize| source.faces[index].unwrap();
        let colour = |index: usize| {
            file.face_colour_of(face(index), Some(occurrence.id))
                .map(|colour| [colour.red, colour.green, colour.blue])
        };
        assert_eq!(colour(0), Some([1.0, 0.0, 0.0]));
        assert_eq!(colour(1), Some([0.0, 1.0, 0.0]));
        assert_eq!(colour(2), Some([1.0, 1.0, 1.0]));
        let visibility = file.face_visibility(source, Some(occurrence.id));
        assert_eq!(&visibility[..3], &[true, false, false]);
        let tree = crate::assembly_tree::assembly_product_tree(&file, &Tolerances::spike())
            .unwrap()
            .unwrap();
        assert_eq!(
            tree.children[0].face_colours.get(&(0, 0)),
            Some(&[1.0, 0.0, 0.0])
        );
        assert_eq!(
            tree.children[0].face_colours.get(&(0, 1)),
            Some(&[0.0, 1.0, 0.0])
        );
        assert!(tree.children[0].hidden_faces.contains(&(0, 2)));
    }

    #[test]
    fn writes_a_pure_assembly_root() {
        let a = box_solid([0.0, 0.0, 0.0], 1.0, 1.0, 1.0).unwrap();
        let b = box_solid([0.0, 0.0, 0.0], 2.0, 2.0, 2.0).unwrap();
        let root = StepProduct {
            name: "stack".to_string(),
            share_key: None,
            parts: Vec::new(),
            children: vec![
                StepOccurrence {
                    child: StepProduct::from_parts("lower", vec![StepPart::from(&a)]),
                    transform: Rigid3::identity(),
                    scale: 1.0,
                    name: String::new(),

                    source_id: None,

                    colour: None,
                    face_colours: BTreeMap::new(),
                    hidden_faces: BTreeSet::new(),
                    edge_colours: BTreeMap::new(),
                    hidden_edges: BTreeSet::new(),
                    hidden: false,
                },
                StepOccurrence {
                    child: StepProduct::from_parts("upper", vec![StepPart::from(&b)]),
                    transform: Rigid3::new(
                        nalgebra::Matrix3::identity(),
                        nalgebra::Vector3::new(0.0, 0.0, 5.0),
                    ),
                    scale: 1.0,
                    name: String::new(),

                    source_id: None,

                    colour: None,
                    face_colours: BTreeMap::new(),
                    hidden_faces: BTreeSet::new(),
                    edge_colours: BTreeMap::new(),
                    hidden_edges: BTreeSet::new(),
                    hidden: false,
                },
            ],
        };
        let text = write_assembly(&root, &StepWriteOptions::default()).unwrap();
        let file = parse_text(&text);
        let root_def = file.assembly_root().expect("pure assembly root");
        let product = file.product_of_definition(root_def).unwrap();
        assert_eq!(product.name, "stack");
        let root_rep = product.shape_rep.expect("root shape representation");
        let items = &file.assembly.rep_items[&root_rep];
        // Only the two placement axes, no solid item.
        assert_eq!(items.len(), 2, "root items {items:?}");
        assert!(file.definition_solids(root_def).is_empty());
        let bodies = file.instantiated_bodies(&Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 2);
        let (min, max) = file.instantiated_bounds().unwrap();
        assert!(
            (max.z - 7.0).abs() < 1e-9,
            "stacked bounds {min:?}..{max:?}"
        );
    }

    /// Pure-geometry entities dedup by content: a box's shared directions,
    /// placements, planes and lines collapse to their distinct rows while
    /// topology keeps one vertex point per body vertex, and the geometry
    /// re-reads identically.
    #[test]
    fn pure_geometry_entities_dedup_and_geometry_survives() {
        let body = box_solid([0.0, 0.0, 0.0], 3.0, 2.0, 1.0).unwrap();
        let text = write_step(&[&body], &StepWriteOptions::default()).unwrap();
        // A box carries its plane-frame and line directions, six face
        // placements and six planes — one entity each, however many faces
        // reference them.
        for row in [
            "DIRECTION('',(1.0,0.,0.))",
            "DIRECTION('',(0.,1.0,0.))",
            "DIRECTION('',(0.,0.,1.0))",
        ] {
            assert_eq!(text.matches(row).count(), 1, "{row}");
        }
        assert_eq!(text.matches("PLANE('',#").count(), 6);
        assert_eq!(text.matches("AXIS2_PLACEMENT_3D(").count(), 6);
        // The twelve edges have twelve distinct (origin, direction) lines.
        assert_eq!(text.matches("LINE('',#").count(), 12);
        // Topology keeps its identity: one vertex point per body vertex.
        assert_eq!(
            text.matches("VERTEX_POINT(").count(),
            body.topo().len_vertices()
        );
        // The dedup did not change the geometry.
        let bodies = read_bodies(&text);
        assert_eq!(bodies.len(), 1);
        assert_eq!(sorted_points(&bodies[0]), sorted_points(&body));
    }

    /// Geometry rows are shared across parts: two identical bodies write
    /// one set of geometry entities and keep their own topology records.
    #[test]
    fn duplicate_geometry_is_shared_across_parts() {
        let a = cylinder_solid(2.0, 5.0).unwrap();
        let b = cylinder_solid(2.0, 5.0).unwrap();
        let single = write_step(&[&a], &StepWriteOptions::default()).unwrap();
        let double = write_parts(
            &[StepPart::from(&a), StepPart::from(&b)],
            &StepWriteOptions::default(),
        )
        .unwrap();
        for keyword in [
            "LINE('',#",
            "CIRCLE('',#",
            "PLANE('',#",
            "CYLINDRICAL_SURFACE('',#",
            "AXIS2_PLACEMENT_3D(",
            "CARTESIAN_POINT(",
            "DIRECTION('',",
        ] {
            assert_eq!(
                double.matches(keyword).count(),
                single.matches(keyword).count(),
                "{keyword}"
            );
        }
        let single_vertices = single.matches("VERTEX_POINT(").count();
        assert!(single_vertices > 0);
        assert_eq!(double.matches("VERTEX_POINT(").count(), 2 * single_vertices);
        assert_eq!(double.matches("MANIFOLD_SOLID_BREP(").count(), 2);
        let bodies = read_bodies(&double);
        assert_eq!(bodies.len(), 2);
        assert_eq!(sorted_points(&bodies[0]), sorted_points(&bodies[1]));
    }

    #[test]
    fn knot_form_follows_reference_classification() {
        let curve = |degree: usize, knots: &[f64]| knot_form(degree, knots);
        // A single clamped span is piecewise Bezier (two knots, constant
        // multiplicity).
        assert_eq!(
            curve(2, &[0., 0., 0., 1., 1., 1.]),
            KnotForm::PiecewiseBezier
        );
        assert_eq!(curve(1, &[0., 0., 2., 2.]), KnotForm::PiecewiseBezier);
        // Uniform spacing with clamped ends (degree + 1, 1, 1, degree + 1).
        assert_eq!(
            curve(2, &[0., 0., 0., 1., 2., 3., 3., 3.]),
            KnotForm::QuasiUniform
        );
        // Unequal spacing stays unspecified.
        assert_eq!(
            curve(2, &[0., 0., 0., 1., 2., 4., 4., 4.]),
            KnotForm::NonUniform
        );
        assert_eq!(
            curve(2, &[0., 0., 0., 1., 2., 3., 3., 3.]).token(),
            ".QUASI_UNIFORM_KNOTS."
        );
    }

    #[test]
    fn spline_writer_emits_the_classified_knot_spec() {
        let tols = Tolerances::spike();
        let mut builder = ocad_build::BodyBuilder::new();
        let start = builder.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let end = builder.add_vertex(Point3::new(2.0, 0.0, 0.0));
        let spline = ocad_geom::BSplineCurve::try_new(
            2,
            vec![0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 3.0, 3.0],
            vec![
                Vector4::new(0.0, 0.0, 0.0, 1.0),
                Vector4::new(0.5, 1.0, 0.0, 1.0),
                Vector4::new(1.0, 0.0, 0.0, 1.0),
                Vector4::new(1.5, -1.0, 0.0, 1.0),
                Vector4::new(2.0, 0.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        builder
            .add_edge(Curve3::Spline(spline), (0.0, 3.0), start, end, &tols)
            .unwrap();
        let body = builder.build();
        let text = write_step(&[&body], &StepWriteOptions::default()).unwrap();
        assert!(text.contains(".QUASI_UNIFORM_KNOTS."), "{text}");
        let back = &read_bodies(&text)[0];
        assert_eq!(back.topo().len_edges(), 1);
    }

    #[test]
    fn polyline_splines_write_native_polyline_entities() {
        let mut builder = Builder {
            unit_scale: 1.0,
            ..Builder::default()
        };
        let (id3, id2) = {
            let mut writer = BodyWriter::new(&mut builder, 1, StepSchema::Ap214);
            let spline3 = ocad_geom::BSplineCurve::try_new(
                1,
                vec![0.0, 0.0, 1.0, 2.0, 2.0],
                vec![
                    Vector4::new(0.0, 0.0, 0.0, 1.0),
                    Vector4::new(2.0, 0.0, 0.0, 1.0),
                    Vector4::new(2.0, 3.0, 0.0, 1.0),
                ],
            )
            .unwrap();
            let id3 = writer.write_curve(&Curve3::Spline(spline3)).unwrap();
            let spline2 = ocad_geom::BSplineCurve::try_new(
                1,
                vec![0.0, 0.0, 1.0, 2.0, 2.0],
                vec![
                    Vector4::new(0.0, 0.0, 0.0, 1.0),
                    Vector4::new(2.0, 0.0, 0.0, 1.0),
                    Vector4::new(2.0, 3.0, 0.0, 1.0),
                ],
            )
            .unwrap();
            let id2 = writer.write_bspline_curve2(&spline2).unwrap();
            (id3, id2)
        };
        let row = |id: u64| builder.rows[id as usize - 1].as_deref().unwrap();
        assert!(row(id3).starts_with("POLYLINE('',("), "{}", row(id3));
        assert!(row(id2).starts_with("POLYLINE('',("), "{}", row(id2));
    }

    #[test]
    fn polyline_edge_round_trips_through_native_polyline() {
        let mut builder = ocad_build::BodyBuilder::new();
        let start = builder.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let end = builder.add_vertex(Point3::new(2.0, 3.0, 0.0));
        let spline = ocad_geom::BSplineCurve::try_new(
            1,
            vec![0.0, 0.0, 1.0, 2.0, 2.0],
            vec![
                Vector4::new(0.0, 0.0, 0.0, 1.0),
                Vector4::new(2.0, 0.0, 0.0, 1.0),
                Vector4::new(2.0, 3.0, 0.0, 1.0),
            ],
        )
        .unwrap();
        builder
            .add_edge(
                Curve3::Spline(spline),
                (0.0, 2.0),
                start,
                end,
                &Tolerances::spike(),
            )
            .unwrap();
        let body = builder.build();
        let text = write_step(&[&body], &StepWriteOptions::default()).unwrap();
        assert!(text.contains("POLYLINE('',("), "{text}");
        let file = parse_text(&text);
        let bodies = file.instantiated_bodies(&Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 1);
        let edge = bodies[0].edge(EdgeId(0)).unwrap();
        let basis = match &edge.curve {
            Curve3::Spline(spline) => spline,
            Curve3::Trimmed(trimmed) => match &trimmed.basis {
                Curve3::Spline(spline) => spline,
                other => panic!("expected spline basis, got {other:?}"),
            },
            other => panic!("expected polyline spline edge, got {other:?}"),
        };
        assert_eq!(basis.degree(), 1);
        assert_eq!(basis.controls().len(), 3);
        assert!((basis.point(1.0).unwrap() - Point3::new(2.0, 0.0, 0.0)).norm() < 1e-12);
        assert!((basis.point(2.0).unwrap() - Point3::new(2.0, 3.0, 0.0)).norm() < 1e-12);
    }

    /// Pure-geometry writers reuse an existing row for an identical carrier,
    /// including lines, conics, B-splines and parameter-space curves.
    #[test]
    fn identical_geometry_carriers_reuse_their_entity() {
        let mut builder = Builder {
            unit_scale: 1.0,
            ..Builder::default()
        };
        {
            let mut writer = BodyWriter::new(&mut builder, 1, StepSchema::Ap214);
            let line = Curve3::Line(
                ocad_geom::Line3::try_new(Point3::origin(), Vector3::new(1.0, 0.0, 0.0)).unwrap(),
            );
            assert_eq!(
                writer.write_curve(&line).unwrap(),
                writer.write_curve(&line).unwrap()
            );
            let circle = Curve3::Circle(
                ocad_geom::Circle3::try_new(
                    Point3::origin(),
                    Vector3::new(1.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                    2.0,
                )
                .unwrap(),
            );
            assert_eq!(
                writer.write_curve(&circle).unwrap(),
                writer.write_curve(&circle).unwrap()
            );
            let spline = ocad_geom::BSplineCurve::try_new(
                1,
                vec![0.0, 0.0, 1.0, 1.0],
                vec![
                    Vector4::new(0.0, 0.0, 0.0, 1.0),
                    Vector4::new(1.0, 0.0, 0.0, 1.0),
                ],
            )
            .unwrap();
            assert_eq!(
                writer.write_bspline_curve(&spline).unwrap(),
                writer.write_bspline_curve(&spline).unwrap()
            );
            let surface = ocad_geom::BSplineSurface::try_new(
                1,
                1,
                vec![0.0, 0.0, 1.0, 1.0],
                vec![0.0, 0.0, 1.0, 1.0],
                vec![
                    Vector4::new(0.0, 0.0, 0.0, 1.0),
                    Vector4::new(0.0, 1.0, 0.0, 1.0),
                    Vector4::new(1.0, 0.0, 0.0, 1.0),
                    Vector4::new(1.0, 1.0, 0.0, 1.0),
                ],
            )
            .unwrap();
            assert_eq!(
                writer.write_bspline_surface(&surface).unwrap(),
                writer.write_bspline_surface(&surface).unwrap()
            );
            let mut segment = || {
                writer
                    .write_linear_segment(Point2::new(0.0, 0.0), Point2::new(1.0, 0.0), (0.0, 1.0))
                    .unwrap()
            };
            assert_eq!(segment(), segment());
            let mut conic = |rx: f64, ry: f64| {
                writer
                    .write_conic2(
                        Point2::new(1.0, 2.0),
                        Vector2::new(1.0, 0.0),
                        Vector2::new(0.0, 1.0),
                        rx,
                        ry,
                    )
                    .unwrap()
            };
            assert_eq!(conic(2.0, 2.0), conic(2.0, 2.0));
            assert_eq!(conic(2.0, 1.0), conic(2.0, 1.0));
            let spline2 = ocad_geom::BSplineCurve::try_new(
                1,
                vec![0.0, 0.0, 1.0, 1.0],
                vec![
                    Vector4::new(0.0, 0.0, 0.0, 1.0),
                    Vector4::new(1.0, 0.0, 0.0, 1.0),
                ],
            )
            .unwrap();
            assert_eq!(
                writer.write_bspline_curve2(&spline2).unwrap(),
                writer.write_bspline_curve2(&spline2).unwrap()
            );
        }
    }

    /// A file written in a non-millimetre linear unit re-reads with the
    /// matching length factor and the same millimetre geometry: the unit
    /// description, the divided coordinate values, and the reader's unit
    /// conversion close the loop for every choice.
    #[test]
    fn length_units_round_trip_through_the_reader() {
        let body = box_solid([0.0, 0.0, 0.0], 50.8, 25.4, 12.7).unwrap();
        let expected_points = sorted_points(&body);
        for (unit, marker) in [
            (StepLengthUnit::Inch, "CONVERSION_BASED_UNIT('INCH',#"),
            (StepLengthUnit::Foot, "CONVERSION_BASED_UNIT('FOOT',#"),
            (StepLengthUnit::Metre, "SI_UNIT($,.METRE.)"),
            (StepLengthUnit::Centimetre, "SI_UNIT(.CENTI.,.METRE.)"),
        ] {
            let options = StepWriteOptions {
                length_unit: unit,
                ..StepWriteOptions::default()
            };
            let text = write_step(&[&body], &options).unwrap();
            assert!(text.contains(marker), "{unit:?}: missing {marker}:\n{text}");
            if matches!(unit, StepLengthUnit::Centimetre | StepLengthUnit::Metre) {
                assert!(
                    !text.contains("SI_UNIT(.MILLI.,.METRE.)"),
                    "{unit:?}: orphan millimetre unit:\n{text}"
                );
            }
            let file = parse_text(&text);
            let factor = file.units.length_to_mm;
            assert!(
                (factor - unit.mm_per_unit()).abs() < 1e-9,
                "{unit:?}: length_to_mm {factor}"
            );
            let bodies = file
                .instantiated_bodies(&Tolerances::spike())
                .expect("bodies re-read");
            assert_eq!(bodies.len(), 1, "{unit:?}");
            assert_eq!(sorted_points(&bodies[0]), expected_points, "{unit:?}");
        }
    }

    /// An inch-unit write of a body read from an inch file keeps the file's
    /// own unit end to end: the seam pcurve, the line parameters and the
    /// uncertainty all stay in inches and re-read to the same geometry.
    #[test]
    fn an_inch_body_rewrites_in_inches_and_closes() {
        // The seam edge must ride its surface curve for the pcurves to be
        // reachable from the file text (the same rewrites the seam test in
        // the brep bridge makes).
        let fixture = crate::brep::tests::CYLINDER_INCH_DEGREE_SEAM
            .replace(
                "#36=EDGE_CURVE('',#29,#31,#34,.T.);\n",
                "#36=EDGE_CURVE('',#29,#31,#71,.T.);\n",
            )
            .replace(
                "#37=EDGE_CURVE('',#29,#29,#26,.T.);\n",
                "#37=EDGE_CURVE('',#29,#29,#86,.T.);\n",
            );
        let file = parse_text(&fixture);
        let body = crate::brep::solid_body(&file, 58, &Tolerances::spike()).unwrap();
        let expected_points = sorted_points(&body);
        let options = StepWriteOptions {
            length_unit: StepLengthUnit::Inch,
            ..StepWriteOptions::default()
        };
        let text = write_step(&[&body], &options).unwrap();
        assert!(text.contains("CONVERSION_BASED_UNIT('INCH',#"));
        let back = parse_text(&text);
        assert!((back.units.length_to_mm - 25.4).abs() < 1e-9);
        assert!(back.unsupported.is_empty(), "{:?}", back.unsupported);
        let bodies = back.instantiated_bodies(&Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 1);
        assert_eq!(sorted_points(&bodies[0]), expected_points);
        // A seam pcurve still resolves its parameter space in the file's
        // unit: the seam v at mid-height is 1 inch.
        let side = (0..bodies[0].topo().len_faces())
            .map(|fi| FaceId(fi as u32))
            .find(|id| matches!(bodies[0].face(*id).unwrap().surface, Surface::Cylinder(_)))
            .unwrap();
        let seam = bodies[0]
            .topo()
            .face_loops(side)
            .unwrap()
            .iter()
            .flat_map(|lp| &lp.uses)
            .map(|u| u.edge)
            .find(|&e| {
                let geometry = bodies[0].edge(e).unwrap();
                !geometry.degenerated
                    && bodies[0].topo().edge_start(e) != bodies[0].topo().edge_end(e)
            })
            .unwrap();
        let geometry = bodies[0].edge(seam).unwrap();
        let mid = 0.5 * (geometry.range.0 + geometry.range.1);
        // The attached pcurve resolves in the body's kernel space: the seam
        // v at mid-height is 25.4 mm (the file's own inch value round-trips
        // through the unit conversion).
        let uv = bodies[0]
            .edge_parameter_to_uv_for_use(side, seam, ocad_topo::Sense::Forward, mid)
            .unwrap();
        assert!((uv.y - 25.4).abs() < 1e-9, "seam v {uv:?}");
    }

    #[test]
    fn tessellated_export_writes_solid_shell_and_assembly() {
        let body = box_solid([1.0, 2.0, 3.0], 2.0, 3.0, 4.0).unwrap();
        let options = StepWriteOptions {
            tessellated: true,
            tessellation_linear_mm: 0.25,
            tessellation_angular_rad: 0.5,
            ..StepWriteOptions::default()
        };
        let text = write_step(&[&body], &options).unwrap();
        assert!(text.contains("TESSELLATED_SOLID("));
        assert!(text.contains("TESSELLATED_SHAPE_REPRESENTATION("));
        assert!(text.contains("TRIANGULATED_FACE("));
        assert!(text.contains("COORDINATES_LIST("));
        let file = parse_text(&text);
        assert!(
            file.unsupported.is_empty(),
            "unsupported: {:?}; reasons: {:?}",
            file.unsupported,
            file.skip_reasons
        );
        assert_eq!(file.tessellated_shapes.len(), 1);
        assert!(file.tessellated_shapes[0].solid);
        assert_eq!(file.coordinates_lists.len(), 1);
        let coordinates = &file.coordinates_lists[0];
        for point in &coordinates.points {
            assert!(point.x >= 0.999 && point.x <= 3.001, "{point:?}");
            assert!(point.y >= 1.999 && point.y <= 5.001, "{point:?}");
            assert!(point.z >= 2.999 && point.z <= 7.001, "{point:?}");
        }
        let triangles: usize = file
            .tessellated_faces
            .iter()
            .map(|face| face.triangles.len())
            .sum();
        assert!(triangles >= 12, "box triangles {triangles}");
        for face in &file.tessellated_faces {
            assert_eq!(face.coordinates, coordinates.id);
        }
        let bodies = file.instantiated_bodies(&Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 1);
        assert_eq!(bodies[0].topo().len_solids(), 1);
        let volume =
            ocad_topoalgo::solid_volume(&bodies[0], SolidId(0), &Tolerances::spike()).unwrap();
        assert!((volume - 24.0).abs() < 1e-6, "volume {volume}");

        // A single planar face is a tessellated shell, not a solid.
        let mut builder = ocad_build::BodyBuilder::new();
        let corners = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(2.0, 0.0, 0.0),
            Point3::new(2.0, 3.0, 0.0),
            Point3::new(0.0, 3.0, 0.0),
        ];
        let vertices: Vec<_> = corners
            .iter()
            .map(|&point| builder.add_vertex(point))
            .collect();
        let mut edges = Vec::new();
        for index in 0..4 {
            let from = corners[index];
            let to = corners[(index + 1) % 4];
            let delta = to - from;
            let edge = builder
                .add_edge(
                    Curve3::Line(ocad_geom::Line3::try_new(from, delta / delta.norm()).unwrap()),
                    (0.0, delta.norm()),
                    vertices[index],
                    vertices[(index + 1) % 4],
                    &Tolerances::spike(),
                )
                .unwrap();
            edges.push(edge);
        }
        let uses = edges
            .iter()
            .map(|&edge| ocad_topo::EdgeUse {
                edge,
                sense: ocad_topo::Sense::Forward,
            })
            .collect();
        let face = builder
            .add_face(
                Surface::Plane(
                    ocad_geom::Plane::try_new(
                        Point3::origin(),
                        Vector3::new(1.0, 0.0, 0.0),
                        Vector3::new(0.0, 1.0, 0.0),
                    )
                    .unwrap(),
                ),
                true,
                vec![Loop { uses }],
                &Tolerances::spike(),
            )
            .unwrap();
        builder
            .add_shell(
                vec![ocad_topo::FaceUse {
                    face,
                    sense: ocad_topo::Sense::Forward,
                }],
                &Tolerances::spike(),
            )
            .unwrap();
        let sheet = builder.build();
        let text = write_step(&[&sheet], &options).unwrap();
        assert!(text.contains("TESSELLATED_SHELL("));
        let file = parse_text(&text);
        assert_eq!(file.tessellated_shapes.len(), 1);
        assert!(!file.tessellated_shapes[0].solid);
        let triangles: usize = file
            .tessellated_faces
            .iter()
            .map(|face| face.triangles.len())
            .sum();
        assert!(triangles >= 2, "sheet triangles {triangles}");

        // An assembly child keeps its tessellated representation under the
        // placement chain.
        let root = StepProduct {
            name: "asm".to_string(),
            share_key: None,
            parts: Vec::new(),
            children: vec![StepOccurrence {
                child: StepProduct::from_parts("part", vec![StepPart::from(&body)]),
                transform: Rigid3::new(
                    nalgebra::Matrix3::identity(),
                    nalgebra::Vector3::new(5.0, 0.0, 0.0),
                ),
                scale: 1.0,
                name: String::new(),

                source_id: None,

                colour: None,
                face_colours: BTreeMap::new(),
                hidden_faces: BTreeSet::new(),
                edge_colours: BTreeMap::new(),
                hidden_edges: BTreeSet::new(),
                hidden: false,
            }],
        };
        let text = write_assembly(&root, &options).unwrap();
        assert!(text.contains("TESSELLATED_SOLID("));
        let file = parse_text(&text);
        assert_eq!(file.assembly.occurrences.len(), 1);
        assert_eq!(file.tessellated_shapes.len(), 1);
        let bodies = file.instantiated_bodies(&Tolerances::spike()).unwrap();
        assert_eq!(bodies.len(), 1);
        let (min, max) = file.instantiated_bounds().unwrap();
        assert!((max.x - 8.0).abs() < 1e-6, "{min:?}..{max:?}");
        assert!((max.y - 5.0).abs() < 1e-6, "{min:?}..{max:?}");
        assert!((max.z - 7.0).abs() < 1e-6, "{min:?}..{max:?}");
    }

    #[test]
    fn custom_length_scale_round_trips_through_the_reader() {
        let body = box_solid([0.0, 0.0, 0.0], 12.5, 7.5, 5.0).unwrap();
        let expected_points = sorted_points(&body);
        let options = StepWriteOptions {
            custom_length_scale_mm: Some(2.5),
            ..StepWriteOptions::default()
        };
        let text = write_step(&[&body], &options).unwrap();
        assert!(text.contains("CONVERSION_BASED_UNIT('USER_UNIT',#"));
        let file = parse_text(&text);
        assert!((file.units.length_to_mm - 2.5).abs() < 1e-9);
        let bodies = file
            .instantiated_bodies(&Tolerances::spike())
            .expect("custom unit bodies re-read");
        assert_eq!(sorted_points(&bodies[0]), expected_points);
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let options = StepWriteOptions {
                custom_length_scale_mm: Some(bad),
                ..StepWriteOptions::default()
            };
            assert!(write_step(&[&body], &options).is_err(), "scale {bad}");
        }
    }

    #[test]
    fn tessellated_export_respects_length_units_and_rejects_invalid_options() {
        let body = box_solid([1.0, 2.0, 3.0], 2.0, 3.0, 4.0).unwrap();
        let inch = StepWriteOptions {
            tessellated: true,
            length_unit: StepLengthUnit::Inch,
            ..StepWriteOptions::default()
        };
        let text = write_step(&[&body], &inch).unwrap();
        assert!(text.contains("CONVERSION_BASED_UNIT('INCH',#"));
        let file = parse_text(&text);
        assert!((file.units.length_to_mm - 25.4).abs() < 1e-9);
        let coordinates = &file.coordinates_lists[0];
        for point in &coordinates.points {
            assert!(point.x >= 0.999 && point.x <= 3.001, "{point:?}");
            assert!(point.y >= 1.999 && point.y <= 5.001, "{point:?}");
            assert!(point.z >= 2.999 && point.z <= 7.001, "{point:?}");
        }
        let ap203 = StepWriteOptions {
            tessellated: true,
            schema: StepSchema::Ap203,
            ..StepWriteOptions::default()
        };
        assert!(matches!(
            write_step(&[&body], &ap203),
            Err(WriteError::Invalid(_))
        ));
        let bad_deflection = StepWriteOptions {
            tessellated: true,
            tessellation_linear_mm: 0.0,
            ..StepWriteOptions::default()
        };
        assert!(matches!(
            write_step(&[&body], &bad_deflection),
            Err(WriteError::Invalid(_))
        ));
    }

    /// Collects DATA-section entities verbatim from a written file.
    struct RawEntities(Vec<crate::parser::Entity>);

    impl crate::parser::EntitySink for RawEntities {
        fn entity(&mut self, entity: crate::parser::Entity) -> Result<(), crate::StepError> {
            self.0.push(entity);
            Ok(())
        }
    }

    fn raw_entities(text: &str) -> Vec<crate::parser::Entity> {
        let mut driver = Driver::new();
        let mut raw = RawEntities(Vec::new());
        driver.feed(text.as_bytes(), &mut raw).unwrap();
        driver.finish(&mut raw).unwrap();
        raw.0
    }

    fn param_list(p: &crate::parser::Param) -> Vec<&crate::parser::Param> {
        match p {
            crate::parser::Param::List(items) => items.iter().collect(),
            other => panic!("expected a list, got {other:?}"),
        }
    }

    fn param_real(p: &crate::parser::Param) -> f64 {
        match p {
            crate::parser::Param::Real(v) => *v,
            crate::parser::Param::Int(v) => *v as f64,
            other => panic!("expected a number, got {other:?}"),
        }
    }

    fn param_int(p: &crate::parser::Param) -> i64 {
        match p {
            crate::parser::Param::Int(v) => *v,
            other => panic!("expected an integer, got {other:?}"),
        }
    }

    fn tessellated_normals(entities: &[crate::parser::Entity]) -> Vec<f64> {
        let Some(face) = entities
            .iter()
            .find(|entity| entity.keyword == "triangulated_face")
        else {
            panic!("no triangulated face");
        };
        param_list(&face.params[3])
            .iter()
            .flat_map(|row| {
                param_list(row)
                    .into_iter()
                    .map(param_real)
                    .collect::<Vec<_>>()
            })
            .collect()
    }

    #[test]
    fn tessellated_export_writes_unit_normals_and_pnindex_slots() {
        let body = box_solid([1.0, 2.0, 3.0], 2.0, 3.0, 4.0).unwrap();
        let options = StepWriteOptions {
            tessellated: true,
            tessellation_linear_mm: 0.25,
            tessellation_angular_rad: 0.5,
            ..StepWriteOptions::default()
        };
        let text = write_step(&[&body], &options).unwrap();
        let entities = raw_entities(&text);
        let faces: Vec<_> = entities
            .iter()
            .filter(|entity| entity.keyword == "triangulated_face")
            .collect();
        assert!(!faces.is_empty(), "no triangulated faces");
        for face in &faces {
            // (name, coordinates, pnmax, normals, geometric_link, pnindex, triangles)
            assert_eq!(face.params.len(), 7, "unexpected triangulated face arity");
            let crate::parser::Param::Reference(link) = face.params[4] else {
                panic!(
                    "tessellated face lost its geometric link: {:?}",
                    face.params[4]
                );
            };
            let linked = entities
                .iter()
                .find(|entity| entity.id == link)
                .expect("geometric link entity");
            assert_eq!(linked.keyword, "plane", "box face link should be a plane");
            let pnmax = param_int(&face.params[2]);
            assert!(pnmax > 0, "pnmax {pnmax}");
            let normals = param_list(&face.params[3]);
            let pnindex = param_list(&face.params[5]);
            let triangles = param_list(&face.params[6]);
            assert_eq!(normals.len() as i64, pnmax, "normals count != pnmax");
            assert_eq!(pnindex.len() as i64, pnmax, "pnindex count != pnmax");
            assert!(!triangles.is_empty(), "empty triangle list");
            for row in &normals {
                let coords = param_list(row);
                assert_eq!(coords.len(), 3, "normal row arity");
                let length2: f64 = coords.iter().map(|v| param_real(v).powi(2)).sum();
                assert!((length2 - 1.0).abs() < 1e-9, "normal not unit: {length2}");
                for value in &coords {
                    let v = param_real(value);
                    // A box face's normals lie along one axis.
                    assert!(
                        (v.abs() - 1.0).abs() < 1e-9 || v.abs() < 1e-9,
                        "box normal component {v}"
                    );
                }
            }
            for value in &pnindex {
                assert!(param_int(value) >= 1, "pnindex entry below 1");
            }
            for row in &triangles {
                let corners = param_list(row);
                assert_eq!(corners.len(), 3, "triangle arity");
                for corner in &corners {
                    let index = param_int(corner);
                    assert!(
                        (1..=pnmax).contains(&index),
                        "corner {index} out of 1..={pnmax}"
                    );
                }
            }
        }
        // Inches scale coordinates but leave direction vectors untouched.
        let inch = StepWriteOptions {
            tessellated: true,
            length_unit: StepLengthUnit::Inch,
            ..options
        };
        let inch_text = write_step(&[&body], &inch).unwrap();
        let inch_entities = raw_entities(&inch_text);
        assert_eq!(
            tessellated_normals(&entities),
            tessellated_normals(&inch_entities)
        );
    }

    #[test]
    fn mapped_document_writer_remaps_loose_geometric_set_styles() {
        let tols = Tolerances::spike();
        let mut builder = ocad_build::BodyBuilder::new();
        let v0 = builder.add_vertex(Point3::origin());
        let v1 = builder.add_vertex(Point3::new(1.0, 0.0, 0.0));
        builder
            .add_edge(
                Curve3::Line(
                    ocad_geom::Line3::try_new(Point3::origin(), Vector3::new(1.0, 0.0, 0.0))
                        .unwrap(),
                ),
                (0.0, 1.0),
                v0,
                v1,
                &tols,
            )
            .unwrap();
        let body = builder.build();
        let base = write_step(&[&body], &StepWriteOptions::default()).unwrap();
        let parsed = parse_text(&base);
        let target = parsed.geometric_sets[0].elements[0];
        let extra = format!(
            "#900=COLOUR_RGB('red',1.,0.,0.);\n\
#901=PRE_DEFINED_POINT_MARKER_SYMBOL('x');\n\
#902=POINT_STYLE('marker',#901,POSITIVE_LENGTH_MEASURE(1.),#900);\n\
#903=PRESENTATION_STYLE_ASSIGNMENT((#902));\n\
#904=STYLED_ITEM('paint',(#903),#{target});\n\
#905=FUTURE_RECORD('keep',#{target});\n"
        );
        let text = base.replacen(
            "ENDSEC;\nEND-ISO-10303-21;\n",
            &format!("{extra}ENDSEC;\nEND-ISO-10303-21;\n"),
            1,
        );
        let file = parse_text(&text);
        assert_eq!(file.metadata.styled_items.len(), 1);
        let written =
            write_mapped_document_step(&file, &tols, &StepWriteOptions::default()).unwrap();
        let back = parse_text(&written);
        assert_eq!(back.metadata.styled_items.len(), 1);
        let styled = &back.metadata.styled_items[0];
        assert!(
            back.entities.contains_key(&styled.item),
            "styled target {} missing",
            styled.item
        );
        let kept = back
            .entities
            .values()
            .find(|entity| entity.keyword == "future_record")
            .expect("preserved raw record");
        let mut references = Vec::new();
        crate::document::body_references(
            &crate::document::raw_entity_body(&back, kept.id)
                .unwrap()
                .unwrap(),
            &mut references,
        );
        assert_eq!(references, vec![styled.item]);
    }
}
