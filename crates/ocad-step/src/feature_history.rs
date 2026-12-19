//! AP242 feature-history validation and evaluation.
//!
//! Validates the AP242 feature and history records (constructive geometry
//! representations/relationships, feature components and shape aspects,
//! feature relations, make-from and product-formation relationships,
//! operation sequences, imported references, functional history models,
//! parametrized extrusions, fixed-radius edge blends and APLL points) against
//! the mapped geometry and representations, then evaluates a functional
//! history model into its ordered operation chain and final shape bodies.

use std::collections::{BTreeMap, BTreeSet};

use ocad_brep::Body;
use ocad_math::Tolerances;

use crate::brep::{BrepError, csg_body};
use crate::feature::{FeatureRelationKind, FeatureShapeAspectKind};
use crate::geom::{
    BooleanOperator, CsgPrimitiveKind, CsgPrimitivePlacement, MappedDirection, MappedFile,
    MappedSurface,
};
use crate::pmi::ShapeAspectKind;

/// Category of one feature-history validation or evaluation issue.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FeatureIssueKind {
    /// A required or referenced entity is absent.
    MissingReference,
    /// A reference points at an entity of the wrong kind.
    WrongReferenceKind,
    /// A numeric value or list cardinality is invalid.
    InvalidValue,
    /// The record's fields or operation order are inconsistent.
    InconsistentData,
    /// Body construction for an operation or shape representation failed.
    EvaluationError,
}

/// One feature-history validation or evaluation issue.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeatureIssue {
    /// Entity id that carries the invalid reference or value.
    pub entity_id: u64,
    /// Issue category.
    pub kind: FeatureIssueKind,
    /// Human-readable description.
    pub message: String,
}

/// Resolved kind of one operation-sequence item.
#[derive(Debug, Clone, PartialEq)]
pub enum FeatureOperationKind {
    /// Mapped face record.
    Face,
    /// `PARAMETRIC_EXTRUDED_FACE_SOLID`.
    ParametricExtrusion {
        /// Swept face reference.
        face: Option<u64>,
        /// Extrusion direction reference.
        direction: Option<u64>,
        /// Extrusion length in millimetres.
        length_mm: Option<f64>,
    },
    /// `EDGE_BLEND_FILLET_FIXED_RADIUS`.
    EdgeBlend {
        /// Relating feature reference.
        relating: Option<u64>,
        /// Number of referenced edges.
        edges: usize,
        /// Radii in millimetres.
        radii_mm: Vec<f64>,
    },
    /// CSG primitive operation.
    CsgPrimitive(CsgPrimitiveKind),
    /// CSG boolean-result operation.
    BooleanResult {
        /// Boolean operation.
        operator: BooleanOperator,
        /// First operand entity id.
        first_operand: u64,
        /// Second operand entity id.
        second_operand: u64,
    },
    /// Recognized operation item of another kind.
    Other,
}

/// One evaluated operation in a feature-history sequence.
#[derive(Debug, Clone)]
pub struct FeatureOperation {
    /// Owning operation sequence id.
    pub sequence: u64,
    /// Position in the operation sequence.
    pub order: usize,
    /// Operation entity id.
    pub entity_id: u64,
    /// Resolved operation kind.
    pub kind: FeatureOperationKind,
    /// Direct input references in record order.
    pub references: Vec<u64>,
    /// References to earlier operations in the same sequence.
    pub dependencies: Vec<u64>,
    /// Evaluated CSG body for CSG primitive and boolean operations.
    pub evaluated_body: Option<Body>,
}

/// Evaluated functional parametric history model.
#[derive(Debug, Clone)]
pub struct FeatureHistoryEvaluation {
    /// `FUNCTIONAL_PARAMETRIC_HISTORY_MODEL` entity id.
    pub model: u64,
    /// Shape representation reference.
    pub shape_representation: Option<u64>,
    /// Construction-history representation reference.
    pub history_representation: Option<u64>,
    /// Imported reference element reference.
    pub imported_reference: Option<u64>,
    /// Items of the referenced imported reference element.
    pub imported_items: Vec<u64>,
    /// Operation sequences resolved from the history representation.
    pub operation_sequences: Vec<u64>,
    /// Operations in sequence order.
    pub operations: Vec<FeatureOperation>,
    /// Last evaluated operation id.
    pub final_operation: Option<u64>,
    /// Bodies built from the model's shape representation.
    pub shape_bodies: Vec<Body>,
    /// Validation and evaluation issues relevant to this model.
    pub issues: Vec<FeatureIssue>,
}

impl MappedFile {
    /// Validates AP242 feature-history records against the mapped geometry,
    /// representations and feature records.
    pub fn validate_feature_history(&self) -> Vec<FeatureIssue> {
        let features = &self.features;
        let mut issues = Vec::new();
        let mut issue = |entity_id: u64, kind: FeatureIssueKind, message: String| {
            issues.push(FeatureIssue {
                entity_id,
                kind,
                message,
            });
        };
        let imported_ids: BTreeSet<u64> = features
            .imported_reference_elements
            .iter()
            .map(|record| record.entity_id)
            .collect();

        for sequence in &features.operation_sequences {
            if sequence.items.is_empty() {
                issue(
                    sequence.entity_id,
                    FeatureIssueKind::InconsistentData,
                    "operation sequence has no items".into(),
                );
            }
            let mut seen = BTreeSet::new();
            let mut positions = BTreeMap::new();
            for (order, &item) in sequence.items.iter().enumerate() {
                if item == 0 {
                    issue(
                        sequence.entity_id,
                        FeatureIssueKind::MissingReference,
                        "operation item id must be nonzero".into(),
                    );
                    continue;
                }
                if !seen.insert(item) {
                    issue(
                        sequence.entity_id,
                        FeatureIssueKind::InconsistentData,
                        format!("duplicate operation item #{item}"),
                    );
                }
                positions.entry(item).or_insert(order);
                if classify_operation(self, item).is_none() {
                    issue(
                        sequence.entity_id,
                        FeatureIssueKind::MissingReference,
                        format!("operation item #{item} is not a known feature or geometry record"),
                    );
                }
            }
            for (order, &item) in sequence.items.iter().enumerate() {
                let Some((_, references)) = classify_operation(self, item) else {
                    continue;
                };
                for reference in references {
                    if let Some(&dependency_order) = positions.get(&reference)
                        && dependency_order >= order
                    {
                        issue(
                            item,
                            FeatureIssueKind::InconsistentData,
                            format!("operation depends on #{reference} which does not precede it"),
                        );
                    }
                }
            }
        }

        for element in &features.imported_reference_elements {
            if element.items.is_empty() {
                issue(
                    element.entity_id,
                    FeatureIssueKind::InconsistentData,
                    "imported reference element has no items".into(),
                );
            }
            let mut seen = BTreeSet::new();
            for &item in &element.items {
                if item == 0 || !is_known_item(self, item) {
                    issue(
                        element.entity_id,
                        FeatureIssueKind::MissingReference,
                        format!("imported item #{item} is not a known geometry or feature record"),
                    );
                } else if !seen.insert(item) {
                    issue(
                        element.entity_id,
                        FeatureIssueKind::InconsistentData,
                        format!("duplicate imported item #{item}"),
                    );
                }
            }
        }

        for model in &features.functional_history_models {
            for (label, reference) in [
                ("shape_representation", model.shape_representation),
                ("history_representation", model.history_representation),
            ] {
                match reference {
                    None => issue(
                        model.entity_id,
                        FeatureIssueKind::MissingReference,
                        format!("missing {label}"),
                    ),
                    Some(id) if is_known_representation(self, id) => {}
                    Some(id) if is_known_item(self, id) => issue(
                        model.entity_id,
                        FeatureIssueKind::WrongReferenceKind,
                        format!("{label} references non-representation #{id}"),
                    ),
                    Some(id) => issue(
                        model.entity_id,
                        FeatureIssueKind::MissingReference,
                        format!("{label} references unknown representation #{id}"),
                    ),
                }
            }
            match model.imported_reference {
                None => issue(
                    model.entity_id,
                    FeatureIssueKind::MissingReference,
                    "missing imported_reference".into(),
                ),
                Some(id) if imported_ids.contains(&id) => {}
                Some(id) if is_known_item(self, id) => issue(
                    model.entity_id,
                    FeatureIssueKind::WrongReferenceKind,
                    format!("imported_reference references non-imported-element #{id}"),
                ),
                Some(id) => issue(
                    model.entity_id,
                    FeatureIssueKind::MissingReference,
                    format!("imported_reference references unknown element #{id}"),
                ),
            }
        }

        for extrusion in &features.parametric_extrusions {
            let face = match extrusion.face {
                None => {
                    issue(
                        extrusion.entity_id,
                        FeatureIssueKind::MissingReference,
                        "missing extrusion face".into(),
                    );
                    None
                }
                Some(id) => match self.faces.iter().find(|face| face.id == id) {
                    Some(face) => Some(face),
                    None if is_known_item(self, id) => {
                        issue(
                            extrusion.entity_id,
                            FeatureIssueKind::WrongReferenceKind,
                            format!("extrusion face #{id} is not a mapped face"),
                        );
                        None
                    }
                    None => {
                        issue(
                            extrusion.entity_id,
                            FeatureIssueKind::MissingReference,
                            format!("extrusion face #{id} is unknown"),
                        );
                        None
                    }
                },
            };
            let direction = match extrusion.direction {
                None => {
                    issue(
                        extrusion.entity_id,
                        FeatureIssueKind::MissingReference,
                        "missing extrusion direction".into(),
                    );
                    None
                }
                Some(id) => match self.model.direction(id) {
                    Some(MappedDirection::D3(vector))
                        if vector.iter().all(|value| value.is_finite()) && vector.norm() > 0.5 =>
                    {
                        Some(*vector)
                    }
                    Some(_) => {
                        issue(
                            extrusion.entity_id,
                            FeatureIssueKind::WrongReferenceKind,
                            format!("extrusion direction #{id} is not a 3D direction"),
                        );
                        None
                    }
                    None if is_known_item(self, id) => {
                        issue(
                            extrusion.entity_id,
                            FeatureIssueKind::WrongReferenceKind,
                            format!("extrusion direction #{id} is not a mapped 3D direction"),
                        );
                        None
                    }
                    None => {
                        issue(
                            extrusion.entity_id,
                            FeatureIssueKind::MissingReference,
                            format!("extrusion direction #{id} is unknown"),
                        );
                        None
                    }
                },
            };
            match extrusion.length_mm {
                None => issue(
                    extrusion.entity_id,
                    FeatureIssueKind::MissingReference,
                    "missing extrusion length".into(),
                ),
                Some(length) if !length.is_finite() || length <= 0.0 => issue(
                    extrusion.entity_id,
                    FeatureIssueKind::InvalidValue,
                    "extrusion length must be positive".into(),
                ),
                Some(_) => {}
            }
            if let (Some(face), Some(direction)) = (face, direction)
                && let Some(MappedSurface::Plane(plane)) = self.model.surface(face.surface)
                && plane.normal().dot(&direction).abs() <= 1e-9
            {
                issue(
                    extrusion.entity_id,
                    FeatureIssueKind::InvalidValue,
                    "extrusion direction lies in the face plane".into(),
                );
            }
        }

        for blend in &features.edge_blends {
            match blend.of_shape {
                None | Some(0) => issue(
                    blend.entity_id,
                    FeatureIssueKind::MissingReference,
                    "missing blend of_shape".into(),
                ),
                Some(_) => {}
            }
            if blend.product_definitional.is_none() {
                issue(
                    blend.entity_id,
                    FeatureIssueKind::MissingReference,
                    "missing blend product_definitional".into(),
                );
            }
            match blend.relating {
                None => issue(
                    blend.entity_id,
                    FeatureIssueKind::MissingReference,
                    "missing blend relating feature".into(),
                ),
                Some(id) if classify_operation(self, id).is_some() => {}
                Some(id) if is_known_item(self, id) => issue(
                    blend.entity_id,
                    FeatureIssueKind::WrongReferenceKind,
                    format!("blend relating #{id} is not an operation record"),
                ),
                Some(id) => issue(
                    blend.entity_id,
                    FeatureIssueKind::MissingReference,
                    format!("blend relating #{id} is unknown"),
                ),
            }
            if blend.edges.is_empty() {
                issue(
                    blend.entity_id,
                    FeatureIssueKind::InconsistentData,
                    "edge blend has no edges".into(),
                );
            }
            for &edge in &blend.edges {
                if edge == 0 || !is_known_item(self, edge) {
                    issue(
                        blend.entity_id,
                        FeatureIssueKind::MissingReference,
                        format!("blend edge #{edge} is unknown"),
                    );
                } else if !self.edge_curves.iter().any(|record| record.id == edge) {
                    issue(
                        blend.entity_id,
                        FeatureIssueKind::WrongReferenceKind,
                        format!("blend edge #{edge} is not an edge curve"),
                    );
                }
            }
            if blend.radii_mm.is_empty() {
                issue(
                    blend.entity_id,
                    FeatureIssueKind::InvalidValue,
                    "edge blend has no radii".into(),
                );
            } else if blend
                .radii_mm
                .iter()
                .any(|radius| !radius.is_finite() || *radius <= 0.0)
            {
                issue(
                    blend.entity_id,
                    FeatureIssueKind::InvalidValue,
                    "edge blend radii must be positive".into(),
                );
            }
            if blend.radii_mm.len() > 1
                && !blend.edges.is_empty()
                && blend.radii_mm.len() != blend.edges.len()
            {
                issue(
                    blend.entity_id,
                    FeatureIssueKind::InconsistentData,
                    "edge blend radius count does not match edge count".into(),
                );
            }
        }

        for point in &features.apll_points {
            if !(2..=3).contains(&point.coordinates_mm.len()) {
                issue(
                    point.entity_id,
                    FeatureIssueKind::InvalidValue,
                    "APLL point needs two or three coordinates".into(),
                );
            }
            if point
                .coordinates_mm
                .iter()
                .any(|coordinate| !coordinate.is_finite())
            {
                issue(
                    point.entity_id,
                    FeatureIssueKind::InvalidValue,
                    "APLL point coordinates must be finite".into(),
                );
            }
            if point.marker.is_none() {
                issue(
                    point.entity_id,
                    FeatureIssueKind::MissingReference,
                    "APLL point is missing its marker".into(),
                );
            }
            if let Some(surface) = point.surface
                && self.model.surface(surface).is_none()
                && !self.faces.iter().any(|face| face.id == surface)
            {
                if is_known_item(self, surface) {
                    issue(
                        point.entity_id,
                        FeatureIssueKind::WrongReferenceKind,
                        format!("APLL surface #{surface} is not a mapped surface or face"),
                    );
                } else {
                    issue(
                        point.entity_id,
                        FeatureIssueKind::MissingReference,
                        format!("APLL surface #{surface} is unknown"),
                    );
                }
            }
        }
        for representation in &features.constructive_geometry_representations {
            match representation.context {
                None | Some(0) => issue(
                    representation.entity_id,
                    FeatureIssueKind::MissingReference,
                    "constructive geometry representation has no context".into(),
                ),
                Some(_) => {}
            }
            if representation.items.is_empty() {
                issue(
                    representation.entity_id,
                    FeatureIssueKind::InconsistentData,
                    "constructive geometry representation has no items".into(),
                );
            }
            let mut seen = BTreeSet::new();
            for &item in &representation.items {
                if item == 0 {
                    issue(
                        representation.entity_id,
                        FeatureIssueKind::MissingReference,
                        "constructive geometry representation item id must be nonzero".into(),
                    );
                } else if !seen.insert(item) {
                    issue(
                        representation.entity_id,
                        FeatureIssueKind::InconsistentData,
                        format!("duplicate constructive geometry item #{item}"),
                    );
                }
            }
        }
        for relationship in &features.constructive_geometry_relationships {
            let relating = match relationship.relating {
                None | Some(0) => {
                    issue(
                        relationship.entity_id,
                        FeatureIssueKind::MissingReference,
                        "constructive geometry relationship has no relating representation".into(),
                    );
                    None
                }
                Some(id) if is_known_representation(self, id) => Some(id),
                Some(id) if is_known_item(self, id) => {
                    issue(
                        relationship.entity_id,
                        FeatureIssueKind::WrongReferenceKind,
                        format!(
                            "constructive geometry relationship relating #{id} is not a representation"
                        ),
                    );
                    None
                }
                Some(id) => {
                    issue(
                        relationship.entity_id,
                        FeatureIssueKind::MissingReference,
                        format!("constructive geometry relationship relating #{id} is unknown"),
                    );
                    None
                }
            };
            let related = match relationship.related {
                None | Some(0) => {
                    issue(
                        relationship.entity_id,
                        FeatureIssueKind::MissingReference,
                        "constructive geometry relationship has no related representation".into(),
                    );
                    None
                }
                Some(id)
                    if features
                        .constructive_geometry_representations
                        .iter()
                        .any(|record| record.entity_id == id) =>
                {
                    Some(id)
                }
                Some(id) if is_known_representation(self, id) || is_known_item(self, id) => {
                    issue(
                        relationship.entity_id,
                        FeatureIssueKind::WrongReferenceKind,
                        format!(
                            "constructive geometry relationship related #{id} is not a constructive geometry representation"
                        ),
                    );
                    None
                }
                Some(id) => {
                    issue(
                        relationship.entity_id,
                        FeatureIssueKind::MissingReference,
                        format!("constructive geometry relationship related #{id} is unknown"),
                    );
                    None
                }
            };
            if let (Some(relating), Some(related)) = (relating, related) {
                let context = |id: u64| {
                    features
                        .constructive_geometry_representations
                        .iter()
                        .find(|record| record.entity_id == id)
                        .and_then(|record| record.context)
                };
                if let (Some(left), Some(right)) = (context(relating), context(related))
                    && left != right
                {
                    issue(
                        relationship.entity_id,
                        FeatureIssueKind::InconsistentData,
                        format!(
                            "constructive geometry relationship contexts #{left} and #{right} differ"
                        ),
                    );
                }
            }
        }
        for aspect in &features.feature_shape_aspects {
            match aspect.of_shape {
                None | Some(0) => issue(
                    aspect.entity_id,
                    FeatureIssueKind::MissingReference,
                    "feature shape aspect has no of_shape".into(),
                ),
                Some(id) => match self.assembly.product_definition_shapes.get(&id).copied() {
                    Some(definition) => {
                        if matches!(
                            aspect.kind,
                            FeatureShapeAspectKind::PathFeatureComponent
                                | FeatureShapeAspectKind::HoleBottom
                        ) && !is_feature_component_definition(self, definition)
                        {
                            issue(
                                aspect.entity_id,
                                FeatureIssueKind::WrongReferenceKind,
                                format!(
                                    "shape aspect of_shape definition #{definition} is not a feature component definition"
                                ),
                            );
                        }
                    }
                    None if is_known_item(self, id) => issue(
                        aspect.entity_id,
                        FeatureIssueKind::WrongReferenceKind,
                        format!("shape aspect of_shape #{id} is not a product definition shape"),
                    ),
                    None => issue(
                        aspect.entity_id,
                        FeatureIssueKind::MissingReference,
                        format!("shape aspect of_shape #{id} is unknown"),
                    ),
                },
            }
            if aspect.product_definitional.is_none() {
                issue(
                    aspect.entity_id,
                    FeatureIssueKind::MissingReference,
                    "feature shape aspect has no product_definitional flag".into(),
                );
            }
            let description = aspect.description.as_deref();
            match aspect.kind {
                FeatureShapeAspectKind::PathFeatureComponent => {
                    if !matches!(
                        description,
                        Some("partial circular" | "complete circular" | "linear" | "complex")
                    ) {
                        issue(
                            aspect.entity_id,
                            FeatureIssueKind::InvalidValue,
                            "path feature component description is not an allowed value".into(),
                        );
                    }
                }
                FeatureShapeAspectKind::HoleBottom => {
                    if !matches!(
                        description,
                        Some(
                            "through"
                                | "flat"
                                | "flat with radius"
                                | "flat with taper"
                                | "spherical"
                                | "conical"
                        )
                    ) {
                        issue(
                            aspect.entity_id,
                            FeatureIssueKind::InvalidValue,
                            "hole bottom description is not an allowed value".into(),
                        );
                    }
                }
                FeatureShapeAspectKind::CentreOfSymmetry => {}
            }
        }
        for relation in &features.feature_relations {
            let check_aspect = |id: Option<u64>,
                                label: &str|
             -> Result<u64, (FeatureIssueKind, String)> {
                match id {
                    None | Some(0) => Err((
                        FeatureIssueKind::MissingReference,
                        format!("feature relation has no {label} shape aspect"),
                    )),
                    Some(id) if is_known_shape_aspect(self, id) => Ok(id),
                    Some(id) if is_known_item(self, id) || is_known_feature_record(self, id) => {
                        Err((
                            FeatureIssueKind::WrongReferenceKind,
                            format!("feature relation {label} #{id} is not a shape aspect"),
                        ))
                    }
                    Some(id) => Err((
                        FeatureIssueKind::MissingReference,
                        format!("feature relation {label} #{id} is unknown"),
                    )),
                }
            };
            let relating = match check_aspect(relation.relating, "relating") {
                Ok(id) => Some(id),
                Err((kind, message)) => {
                    issue(relation.entity_id, kind, message);
                    None
                }
            };
            let related = match check_aspect(relation.related, "related") {
                Ok(id) => Some(id),
                Err((kind, message)) => {
                    issue(relation.entity_id, kind, message);
                    None
                }
            };
            match relation.kind {
                FeatureRelationKind::ShapeAspectAssociativity => {
                    if let Some(id) = relating
                        && is_known_shape_aspect(self, id)
                    {
                        match shape_aspect_product_definitional(self, id) {
                            Some(true) => {}
                            Some(false) => issue(
                                relation.entity_id,
                                FeatureIssueKind::InconsistentData,
                                "shape aspect associativity relating aspect is not product-definitional".into(),
                            ),
                            None => issue(
                                relation.entity_id,
                                FeatureIssueKind::MissingReference,
                                "shape aspect associativity relating aspect has no product_definitional flag".into(),
                            ),
                        }
                    }
                    if let Some(id) = related
                        && is_known_shape_aspect(self, id)
                    {
                        match shape_aspect_product_definitional(self, id) {
                            Some(false) => {}
                            Some(true) => issue(
                                relation.entity_id,
                                FeatureIssueKind::InconsistentData,
                                "shape aspect associativity related aspect is product-definitional".into(),
                            ),
                            None => issue(
                                relation.entity_id,
                                FeatureIssueKind::MissingReference,
                                "shape aspect associativity related aspect has no product_definitional flag".into(),
                            ),
                        }
                    }
                }
                FeatureRelationKind::FeatureComponent => {
                    if let Some(id) = relating
                        && is_known_shape_aspect(self, id)
                    {
                        let composite = self.pmi.shape_aspects.iter().any(|aspect| {
                            aspect.entity_id == id
                                && matches!(
                                    aspect.kind,
                                    ShapeAspectKind::Composite | ShapeAspectKind::CompositeGroup
                                )
                        });
                        let defines_component = shape_aspect_of_shape(self, id)
                            .and_then(|pds| self.assembly.product_definition_shapes.get(&pds))
                            .is_some_and(|definition| {
                                is_feature_component_definition(self, *definition)
                            });
                        if !composite && !defines_component {
                            issue(
                                relation.entity_id,
                                FeatureIssueKind::InconsistentData,
                                "feature component relationship relating aspect is not a feature component or composite shape aspect".into(),
                            );
                        }
                    }
                }
                FeatureRelationKind::ShapeDefining => {}
            }
        }
        for option in &features.make_from_usage_options {
            for (label, reference) in [
                ("relating product definition", option.relating),
                ("related product definition", option.related),
            ] {
                match reference {
                    None | Some(0) => issue(
                        option.entity_id,
                        FeatureIssueKind::MissingReference,
                        format!("make-from usage option has no {label}"),
                    ),
                    Some(id) if self.assembly.product_definitions.contains(&id) => {}
                    Some(id) => issue(
                        option.entity_id,
                        FeatureIssueKind::MissingReference,
                        format!("make-from usage option {label} #{id} is unknown"),
                    ),
                }
            }
            if option.ranking.is_none() {
                issue(
                    option.entity_id,
                    FeatureIssueKind::MissingReference,
                    "make-from usage option has no ranking".into(),
                );
            }
            if option.quantity.is_none_or(|id| id == 0) {
                issue(
                    option.entity_id,
                    FeatureIssueKind::MissingReference,
                    "make-from usage option has no quantity".into(),
                );
            }
        }
        for relationship in &features.product_formation_relationships {
            for (label, reference) in [
                ("relating formation", relationship.relating),
                ("related formation", relationship.related),
            ] {
                match reference {
                    None | Some(0) => issue(
                        relationship.entity_id,
                        FeatureIssueKind::MissingReference,
                        format!("product formation relationship has no {label}"),
                    ),
                    Some(id) if self.assembly.product_definition_formations.contains(&id) => {}
                    Some(id) => issue(
                        relationship.entity_id,
                        FeatureIssueKind::MissingReference,
                        format!("product formation relationship {label} #{id} is unknown"),
                    ),
                }
            }
        }
        issues.sort_by(|left, right| {
            (left.entity_id, &left.message).cmp(&(right.entity_id, &right.message))
        });
        issues
    }

    /// Evaluates every functional parametric history model in entity-id
    /// order.
    pub fn feature_history_evaluations(&self, t: &Tolerances) -> Vec<FeatureHistoryEvaluation> {
        self.features
            .functional_history_models
            .iter()
            .filter_map(|model| self.evaluate_feature_history(model.entity_id, t))
            .collect()
    }

    /// Evaluates one functional parametric history model into its ordered
    /// operation chain and final shape bodies.
    pub fn evaluate_feature_history(
        &self,
        model_id: u64,
        t: &Tolerances,
    ) -> Option<FeatureHistoryEvaluation> {
        let model = self
            .features
            .functional_history_models
            .iter()
            .find(|model| model.entity_id == model_id)?;
        let mut evaluation_issues = Vec::new();
        let mut sequence_ids = Vec::new();
        if let Some(history_rep) = model.history_representation {
            for item in self.connected_representation_items(history_rep) {
                if self
                    .features
                    .operation_sequences
                    .iter()
                    .any(|sequence| sequence.entity_id == item)
                    && !sequence_ids.contains(&item)
                {
                    sequence_ids.push(item);
                }
            }
        }
        if sequence_ids.is_empty() {
            sequence_ids = self
                .features
                .operation_sequences
                .iter()
                .map(|sequence| sequence.entity_id)
                .collect();
        }
        let imported_items = model
            .imported_reference
            .and_then(|id| {
                self.features
                    .imported_reference_elements
                    .iter()
                    .find(|element| element.entity_id == id)
            })
            .map(|element| element.items.clone())
            .unwrap_or_default();
        let mut operations = Vec::new();
        for &sequence_id in &sequence_ids {
            let Some(sequence) = self
                .features
                .operation_sequences
                .iter()
                .find(|sequence| sequence.entity_id == sequence_id)
            else {
                continue;
            };
            let sequence_position = |item: u64| {
                sequence
                    .items
                    .iter()
                    .position(|&candidate| candidate == item)
            };
            let sequence_items: BTreeSet<u64> = sequence.items.iter().copied().collect();
            for (order, &item) in sequence.items.iter().enumerate() {
                let Some((kind, references)) = classify_operation(self, item) else {
                    evaluation_issues.push(FeatureIssue {
                        entity_id: item,
                        kind: FeatureIssueKind::MissingReference,
                        message: format!(
                            "operation item #{item} is not a known feature or geometry record"
                        ),
                    });
                    operations.push(FeatureOperation {
                        sequence: sequence_id,
                        order,
                        entity_id: item,
                        kind: FeatureOperationKind::Other,
                        references: Vec::new(),
                        dependencies: Vec::new(),
                        evaluated_body: None,
                    });
                    continue;
                };
                let mut dependencies = Vec::new();
                for &reference in &references {
                    if sequence_items.contains(&reference) && !dependencies.contains(&reference) {
                        dependencies.push(reference);
                    }
                }
                for &dependency in &dependencies {
                    if let Some(dependency_order) = sequence_position(dependency)
                        && dependency_order >= order
                    {
                        evaluation_issues.push(FeatureIssue {
                            entity_id: item,
                            kind: FeatureIssueKind::InconsistentData,
                            message: format!(
                                "operation depends on #{dependency} which does not precede it"
                            ),
                        });
                    }
                }
                let evaluated_body = match &kind {
                    FeatureOperationKind::CsgPrimitive(_)
                    | FeatureOperationKind::BooleanResult { .. } => match csg_body(self, item, t) {
                        Ok(body) => body,
                        Err(BrepError::Missing(_)) => None,
                        Err(error) => {
                            evaluation_issues.push(FeatureIssue {
                                entity_id: item,
                                kind: FeatureIssueKind::EvaluationError,
                                message: format!("operation body evaluation failed: {error}"),
                            });
                            None
                        }
                    },
                    _ => None,
                };
                operations.push(FeatureOperation {
                    sequence: sequence_id,
                    order,
                    entity_id: item,
                    kind,
                    references,
                    dependencies,
                    evaluated_body,
                });
            }
        }
        let mut shape_bodies = Vec::new();
        if let Some(representation) = model.shape_representation {
            match self.representation_bodies(representation, t) {
                Ok(bodies) => shape_bodies = bodies,
                Err(error) => evaluation_issues.push(FeatureIssue {
                    entity_id: representation,
                    kind: FeatureIssueKind::EvaluationError,
                    message: format!("shape representation body evaluation failed: {error}"),
                }),
            }
        }
        let final_operation = operations.last().map(|operation| operation.entity_id);
        let mut relevant = BTreeSet::new();
        relevant.insert(model.entity_id);
        if let Some(id) = model.shape_representation {
            relevant.insert(id);
        }
        if let Some(id) = model.history_representation {
            relevant.insert(id);
        }
        if let Some(id) = model.imported_reference {
            relevant.insert(id);
        }
        relevant.extend(sequence_ids.iter().copied());
        relevant.extend(imported_items.iter().copied());
        for operation in &operations {
            relevant.insert(operation.entity_id);
            relevant.extend(operation.dependencies.iter().copied());
        }
        let mut issues: Vec<FeatureIssue> = self
            .validate_feature_history()
            .into_iter()
            .filter(|issue| relevant.contains(&issue.entity_id))
            .collect();
        issues.extend(evaluation_issues);
        issues.sort_by(|left, right| {
            (left.entity_id, &left.message).cmp(&(right.entity_id, &right.message))
        });
        issues.dedup();
        Some(FeatureHistoryEvaluation {
            model: model.entity_id,
            shape_representation: model.shape_representation,
            history_representation: model.history_representation,
            imported_reference: model.imported_reference,
            imported_items,
            operation_sequences: sequence_ids,
            operations,
            final_operation,
            shape_bodies,
            issues,
        })
    }
}

fn classify_operation(file: &MappedFile, item: u64) -> Option<(FeatureOperationKind, Vec<u64>)> {
    if let Some(face) = file.faces.iter().find(|face| face.id == item) {
        let mut references = vec![face.surface];
        references.extend(face.bounds.iter().copied());
        return Some((FeatureOperationKind::Face, references));
    }
    if let Some(extrusion) = file
        .features
        .parametric_extrusions
        .iter()
        .find(|extrusion| extrusion.entity_id == item)
    {
        let mut references = Vec::new();
        if let Some(face) = extrusion.face {
            references.push(face);
        }
        if let Some(direction) = extrusion.direction {
            references.push(direction);
        }
        return Some((
            FeatureOperationKind::ParametricExtrusion {
                face: extrusion.face,
                direction: extrusion.direction,
                length_mm: extrusion.length_mm,
            },
            references,
        ));
    }
    if let Some(blend) = file
        .features
        .edge_blends
        .iter()
        .find(|blend| blend.entity_id == item)
    {
        let mut references = Vec::new();
        if let Some(relating) = blend.relating {
            references.push(relating);
        }
        references.extend(blend.edges.iter().copied());
        return Some((
            FeatureOperationKind::EdgeBlend {
                relating: blend.relating,
                edges: blend.edges.len(),
                radii_mm: blend.radii_mm.clone(),
            },
            references,
        ));
    }
    if let Some(primitive) = file
        .csg_primitives
        .iter()
        .find(|primitive| primitive.id == item)
    {
        let placement = match primitive.placement {
            CsgPrimitivePlacement::Axis1(id)
            | CsgPrimitivePlacement::Axis2(id)
            | CsgPrimitivePlacement::Point(id)
            | CsgPrimitivePlacement::Surface(id) => Some(id),
            CsgPrimitivePlacement::World => None,
        };
        return Some((
            FeatureOperationKind::CsgPrimitive(primitive.kind()),
            placement.into_iter().collect(),
        ));
    }
    if let Some(result) = file.boolean_results.iter().find(|result| result.id == item) {
        return Some((
            FeatureOperationKind::BooleanResult {
                operator: result.operator,
                first_operand: result.first_operand,
                second_operand: result.second_operand,
            },
            vec![result.first_operand, result.second_operand],
        ));
    }
    if is_known_feature_record(file, item) || is_known_item(file, item) {
        Some((FeatureOperationKind::Other, Vec::new()))
    } else {
        None
    }
}

fn complex_shape_aspect_params(file: &MappedFile, id: u64) -> Option<&[crate::parser::Param]> {
    file.complex_groups
        .get(&id)?
        .iter()
        .find(|(group, _)| group == "shape_aspect")
        .map(|(_, params)| params.as_slice())
}

fn is_known_shape_aspect(file: &MappedFile, id: u64) -> bool {
    file.features
        .feature_shape_aspects
        .iter()
        .any(|aspect| aspect.entity_id == id)
        || file
            .pmi
            .shape_aspects
            .iter()
            .any(|aspect| aspect.entity_id == id)
        || file
            .circular_closed_profiles
            .iter()
            .any(|profile| profile.id == id)
        || complex_shape_aspect_params(file, id).is_some()
}

fn shape_aspect_product_definitional(file: &MappedFile, id: u64) -> Option<bool> {
    file.features
        .feature_shape_aspects
        .iter()
        .find(|aspect| aspect.entity_id == id)
        .and_then(|aspect| aspect.product_definitional)
        .or_else(|| {
            file.pmi
                .shape_aspects
                .iter()
                .find(|aspect| aspect.entity_id == id)
                .and_then(|aspect| aspect.product_definitional)
        })
        .or_else(|| {
            file.circular_closed_profiles
                .iter()
                .find(|profile| profile.id == id)
                .map(|profile| profile.product_definitional)
        })
        .or_else(|| {
            complex_shape_aspect_params(file, id)
                .and_then(|params| crate::access::boolean_at(params, 3))
        })
}

fn shape_aspect_of_shape(file: &MappedFile, id: u64) -> Option<u64> {
    file.features
        .feature_shape_aspects
        .iter()
        .find(|aspect| aspect.entity_id == id)
        .and_then(|aspect| aspect.of_shape)
        .or_else(|| {
            file.pmi
                .shape_aspects
                .iter()
                .find(|aspect| aspect.entity_id == id)
                .and_then(|aspect| aspect.of_shape)
        })
        .or_else(|| {
            file.circular_closed_profiles
                .iter()
                .find(|profile| profile.id == id)
                .map(|profile| profile.of_shape)
        })
        .or_else(|| {
            complex_shape_aspect_params(file, id)
                .and_then(|params| crate::access::reference_at(params, 2))
        })
}

fn is_feature_component_definition(file: &MappedFile, id: u64) -> bool {
    file.features
        .feature_component_definitions
        .iter()
        .any(|record| record.entity_id == id)
}

fn is_known_representation(file: &MappedFile, id: u64) -> bool {
    file.assembly.rep_items.contains_key(&id)
        || file
            .features
            .constructive_geometry_representations
            .iter()
            .any(|representation| representation.entity_id == id)
}

fn is_known_feature_record(file: &MappedFile, id: u64) -> bool {
    let features = &file.features;
    features
        .constructive_geometry_representations
        .iter()
        .any(|record| record.entity_id == id)
        || features
            .constructive_geometry_relationships
            .iter()
            .any(|record| record.entity_id == id)
        || features
            .feature_component_definitions
            .iter()
            .any(|record| record.entity_id == id)
        || features
            .feature_relations
            .iter()
            .any(|record| record.entity_id == id)
        || features
            .feature_shape_aspects
            .iter()
            .any(|record| record.entity_id == id)
        || features
            .operation_sequences
            .iter()
            .any(|record| record.entity_id == id)
        || features
            .imported_reference_elements
            .iter()
            .any(|record| record.entity_id == id)
        || features
            .functional_history_models
            .iter()
            .any(|record| record.entity_id == id)
        || features
            .parametric_extrusions
            .iter()
            .any(|record| record.entity_id == id)
        || features
            .edge_blends
            .iter()
            .any(|record| record.entity_id == id)
        || features
            .make_from_usage_options
            .iter()
            .any(|record| record.entity_id == id)
        || features
            .product_formation_relationships
            .iter()
            .any(|record| record.entity_id == id)
        || features
            .apll_points
            .iter()
            .any(|record| record.entity_id == id)
}

fn is_known_item(file: &MappedFile, id: u64) -> bool {
    file.model.point(id).is_some()
        || file.model.direction(id).is_some()
        || file.model.vector(id).is_some()
        || file.model.frame(id).is_some()
        || file.model.frame2d(id).is_some()
        || file.model.axis1(id).is_some()
        || file.model.curve(id).is_some()
        || file.model.curve2d(id).is_some()
        || file.model.surface(id).is_some()
        || file.faces.iter().any(|record| record.id == id)
        || file.shells.iter().any(|record| record.id == id)
        || file.solids.iter().any(|record| record.id == id)
        || file.solid_replicas.iter().any(|record| record.id == id)
        || file
            .geometric_set_replicas
            .iter()
            .any(|record| record.id == id)
        || file.shell_models.iter().any(|record| record.id == id)
        || file
            .connected_face_sets
            .iter()
            .any(|record| record.id == id)
        || file
            .face_based_surface_models
            .iter()
            .any(|record| record.id == id)
        || file
            .shell_based_wireframe_models
            .iter()
            .any(|record| record.id == id)
        || file
            .rectangular_composite_surfaces
            .iter()
            .any(|record| record.id == id)
        || file
            .extruded_area_solids
            .iter()
            .any(|record| record.id == id)
        || file
            .extruded_face_solids
            .iter()
            .any(|record| record.id == id)
        || file
            .revolved_area_solids
            .iter()
            .any(|record| record.id == id)
        || file
            .revolved_face_solids
            .iter()
            .any(|record| record.id == id)
        || file
            .surface_curve_swept_area_solids
            .iter()
            .any(|record| record.id == id)
        || file
            .surface_curve_swept_face_solids
            .iter()
            .any(|record| record.id == id)
        || file.swept_disk_solids.iter().any(|record| record.id == id)
        || file.edge_curves.iter().any(|record| record.id == id)
        || file.vertex_points.iter().any(|record| record.id == id)
        || file.csg_primitives.iter().any(|record| record.id == id)
        || file.boolean_results.iter().any(|record| record.id == id)
        || file.geometric_sets.iter().any(|record| record.id == id)
        || file.tessellated_faces.iter().any(|record| record.id == id)
        || file.tessellated_shapes.iter().any(|record| record.id == id)
        || file.assembly.rep_items.contains_key(&id)
        || file
            .assembly
            .rep_items
            .values()
            .any(|items| items.contains(&id))
        || is_known_feature_record(file, id)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::feature::ApllPointRecord;
    use crate::test_support::parse_text;
    use ocad_topo::SolidId;

    const FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#10=CARTESIAN_POINT('',(0.,0.,0.));\n\
#11=DIRECTION('',(0.,0.,1.));\n\
#12=DIRECTION('',(1.,0.,0.));\n\
#13=AXIS2_PLACEMENT_3D('',#10,#11,#12);\n\
#21=PLANE('',#13);\n\
#22=FACE_SURFACE('',(),#21,.T.);\n\
#24=PARAMETRIC_EXTRUDED_FACE_SOLID('extrude',#22,#11,5.);\n\
#30=CARTESIAN_POINT('',(0.,0.,0.));\n\
#31=CARTESIAN_POINT('',(1.,0.,0.));\n\
#32=VERTEX_POINT('',#30);\n\
#33=VERTEX_POINT('',#31);\n\
#35=VECTOR('',#12,1.);\n\
#36=LINE('',#30,#35);\n\
#37=EDGE_CURVE('',#32,#33,#36,.T.);\n\
#38=EDGE_BLEND_FILLET_FIXED_RADIUS('fillet',' ',#22,.T.,#24,(#37),(2.));\n\
#39=IMPORTED_REFERENCE_ELEMENT('imp',(#37,#24));\n\
#40=OPERATION_SEQUENCE('ops',(#22,#24,#38,#50,#53,#54));\n\
#41=SHAPE_REPRESENTATION('shape',(#54),#3);\n\
#42=CONSTRUCTION_HISTORY_SHAPE_REPRESENTATION('history',(#40),#3);\n\
#43=FUNCTIONAL_PARAMETRIC_HISTORY_MODEL('hist',#41,#42,#39);\n\
#50=BLOCK('block1',#13,1.,1.,1.);\n\
#51=CARTESIAN_POINT('',(2.,0.,0.));\n\
#52=AXIS2_PLACEMENT_3D('',#51,#11,#12);\n\
#53=BLOCK('block2',#52,1.,1.,1.);\n\
#54=BOOLEAN_RESULT('join',.UNION.,#50,#53);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn feature_history_validates_and_evaluates_operations_and_shape() {
        let file = parse_text(FIXTURE);
        assert!(file.validate_feature_history().is_empty());
        let t = Tolerances::spike();
        let evaluation = file.evaluate_feature_history(43, &t).unwrap();
        assert_eq!(evaluation.model, 43);
        assert_eq!(evaluation.shape_representation, Some(41));
        assert_eq!(evaluation.history_representation, Some(42));
        assert_eq!(evaluation.imported_reference, Some(39));
        assert_eq!(evaluation.imported_items, vec![37, 24]);
        assert_eq!(evaluation.operation_sequences, vec![40]);
        assert_eq!(evaluation.final_operation, Some(54));
        assert!(evaluation.issues.is_empty());
        assert_eq!(evaluation.operations.len(), 6);
        let kinds: Vec<_> = evaluation
            .operations
            .iter()
            .map(|operation| operation.entity_id)
            .collect();
        assert_eq!(kinds, vec![22, 24, 38, 50, 53, 54]);
        assert!(matches!(
            evaluation.operations[0].kind,
            FeatureOperationKind::Face
        ));
        assert!(matches!(
            evaluation.operations[1].kind,
            FeatureOperationKind::ParametricExtrusion {
                face: Some(22),
                direction: Some(11),
                length_mm: Some(_),
            }
        ));
        assert_eq!(evaluation.operations[1].dependencies, vec![22]);
        assert!(matches!(
            evaluation.operations[2].kind,
            FeatureOperationKind::EdgeBlend {
                relating: Some(24),
                edges: 1,
                ..
            }
        ));
        assert_eq!(evaluation.operations[2].dependencies, vec![24]);
        assert!(matches!(
            evaluation.operations[3].kind,
            FeatureOperationKind::CsgPrimitive(CsgPrimitiveKind::Block)
        ));
        assert!(evaluation.operations[3].evaluated_body.is_some());
        assert!(matches!(
            evaluation.operations[5].kind,
            FeatureOperationKind::BooleanResult {
                operator: BooleanOperator::Union,
                first_operand: 50,
                second_operand: 53,
            }
        ));
        assert_eq!(evaluation.operations[5].dependencies, vec![50, 53]);
        assert_eq!(evaluation.shape_bodies.len(), 1);
        let volume =
            ocad_topoalgo::solid_volume(&evaluation.shape_bodies[0], SolidId(0), &t).unwrap();
        assert!((volume - 2.0).abs() < 1e-9, "{volume}");
        assert_eq!(file.feature_history_evaluations(&t).len(), 1);
        assert!(file.evaluate_feature_history(999, &t).is_none());
    }

    const GENERIC_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#10=CARTESIAN_POINT('',(0.,0.,0.));\n\
#11=DIRECTION('',(0.,0.,1.));\n\
#12=DIRECTION('',(1.,0.,0.));\n\
#13=AXIS2_PLACEMENT_3D('',#10,#11,#12);\n\
#20=PRODUCT('p','p','',());\n\
#21=PRODUCT_DEFINITION_FORMATION('v1','',#20);\n\
#22=PRODUCT_DEFINITION_FORMATION('v2','',#20);\n\
#23=PRODUCT_DEFINITION('d1','',#21,());\n\
#24=PRODUCT_DEFINITION('d2','',#22,());\n\
#30=FEATURE_COMPONENT_DEFINITION('comp','');\n\
#31=PRODUCT_DEFINITION_SHAPE('','',#30);\n\
#32=PATH_FEATURE_COMPONENT('path','linear',#31,.F.);\n\
#33=SHAPE_ASPECT('','occ',#31,.F.);\n\
#34=SHAPE_DEFINING_RELATIONSHIP('','',#32,#33);\n\
#35=SHAPE_ASPECT('','rel',#31,.T.);\n\
#36=SHAPE_ASPECT('','rel2',#31,.F.);\n\
#37=SHAPE_ASPECT_ASSOCIATIVITY('','',#35,#36);\n\
#38=FEATURE_COMPONENT_RELATIONSHIP('','',#32,#33);\n\
#39=SHAPE_ASPECT('','other',#45,.F.);\n\
#40=CONSTRUCTIVE_GEOMETRY_REPRESENTATION('supp',(#13),#3);\n\
#41=SHAPE_REPRESENTATION('shape',(#13),#3);\n\
#42=CONSTRUCTIVE_GEOMETRY_REPRESENTATION_RELATIONSHIP('','',#41,#40);\n\
#43=MAKE_FROM_USAGE_OPTION('id','name','desc',#23,#24,1,'first',#50);\n\
#44=PRODUCT_DEFINITION_FORMATION_RELATIONSHIP('id','name','desc',#21,#22);\n\
#45=PRODUCT_DEFINITION_SHAPE('','',#13);\n\
#50=MEASURE_WITH_UNIT(COUNT_MEASURE(1.),#1);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn feature_validation_covers_generic_records() {
        let file = parse_text(GENERIC_FIXTURE);
        assert!(file.validate_feature_history().is_empty());

        let mut file = parse_text(GENERIC_FIXTURE);
        file.features.constructive_geometry_representations[0]
            .items
            .clear();
        file.features.constructive_geometry_relationships[0].related = Some(41);
        file.features.feature_shape_aspects[0].description = Some("bad".into());
        file.features.feature_shape_aspects[0].of_shape = Some(999);
        file.features.feature_relations[1].related = Some(35);
        file.features.feature_relations[2].relating = Some(39);
        file.features.make_from_usage_options[0].relating = Some(999);
        file.features.make_from_usage_options[0].ranking = None;
        file.features.make_from_usage_options[0].quantity = None;
        file.features.product_formation_relationships[0].related = Some(23);
        let issues = file.validate_feature_history();
        let has = |entity_id: u64, kind: FeatureIssueKind, needle: &str| {
            issues.iter().any(|issue| {
                issue.entity_id == entity_id && issue.kind == kind && issue.message.contains(needle)
            })
        };
        assert!(has(40, FeatureIssueKind::InconsistentData, "no items"));
        assert!(has(
            42,
            FeatureIssueKind::WrongReferenceKind,
            "not a constructive geometry representation"
        ));
        assert!(has(32, FeatureIssueKind::InvalidValue, "description"));
        assert!(has(32, FeatureIssueKind::MissingReference, "of_shape"));
        assert!(has(
            37,
            FeatureIssueKind::InconsistentData,
            "related aspect is product-definitional"
        ));
        assert!(has(
            38,
            FeatureIssueKind::InconsistentData,
            "not a feature component or composite"
        ));
        assert!(has(
            43,
            FeatureIssueKind::MissingReference,
            "relating product definition"
        ));
        assert!(has(43, FeatureIssueKind::MissingReference, "ranking"));
        assert!(has(43, FeatureIssueKind::MissingReference, "quantity"));
        assert!(has(
            44,
            FeatureIssueKind::MissingReference,
            "related formation"
        ));
    }

    #[test]
    fn feature_history_validation_reports_schema_violations() {
        let mut file = parse_text(FIXTURE);
        file.features.parametric_extrusions[0].direction = Some(12);
        file.features.edge_blends[0].radii_mm = vec![0.0];
        file.features.operation_sequences[0].items.reverse();
        file.features.apll_points.push(ApllPointRecord {
            entity_id: 90,
            name: None,
            coordinates_mm: vec![1.0],
            marker: None,
            surface: Some(999),
        });
        let issues = file.validate_feature_history();
        assert!(issues.iter().any(|issue| {
            issue.entity_id == 24
                && issue.kind == FeatureIssueKind::InvalidValue
                && issue.message.contains("face plane")
        }));
        assert!(issues.iter().any(|issue| {
            issue.entity_id == 38 && issue.kind == FeatureIssueKind::InvalidValue
        }));
        assert!(issues.iter().any(|issue| {
            issue.kind == FeatureIssueKind::InconsistentData
                && issue.message.contains("does not precede")
        }));
        assert!(issues.iter().any(|issue| {
            issue.entity_id == 90
                && issue.kind == FeatureIssueKind::InvalidValue
                && issue.message.contains("two or three coordinates")
        }));
        assert!(issues.iter().any(|issue| {
            issue.entity_id == 90
                && issue.kind == FeatureIssueKind::MissingReference
                && issue.message.contains("marker")
        }));
        assert!(issues.iter().any(|issue| {
            issue.entity_id == 90
                && issue.kind == FeatureIssueKind::MissingReference
                && issue.message.contains("surface #999")
        }));
    }
}
