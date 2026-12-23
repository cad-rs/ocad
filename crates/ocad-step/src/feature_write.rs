//! ISO 10303-21 writer for AP242 feature and construction-history records.
//!
//! The writer keeps every feature entity id from the model so references
//! between feature records stay stable across a write/read round trip.
//! References to entities outside the model are emitted as minimal
//! placeholders of the schema role (an origin placement, a unit direction, a
//! plane, a shape representation, or a unit-bearing context) unless the
//! caller supplies their entity text through
//! [`write_feature_step_with_external`].

use std::collections::{BTreeMap, BTreeSet};

use crate::entity_writer::{
    EntityTable, ReferenceRole, ReferenceRoles, domain_entities, standalone_text, validate_external,
};
use crate::feature::{FeatureModel, FeatureRelationKind, FeatureShapeAspectKind};
use crate::write::{StepWriteOptions, WriteError, validate_write_options};

/// Role of an entity referenced by a feature record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RefRole {
    Context,
    Direction,
    Representation,
    Surface,
    Other,
}

impl ReferenceRole for RefRole {
    fn priority(self) -> u8 {
        match self {
            Self::Context => 5,
            Self::Direction => 4,
            Self::Representation => 3,
            Self::Surface => 2,
            Self::Other => 1,
        }
    }
}

struct FeatureWriter<'a> {
    table: EntityTable<'a>,
    refs: ReferenceRoles<RefRole>,
}

/// Writes a feature model as a deterministic standalone STEP file using
/// generated placeholders for referenced entities outside the model.
pub fn write_feature_step(
    model: &FeatureModel,
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    write_feature_step_with_external(model, options, &BTreeMap::new())
}

/// Writes a feature model as a deterministic standalone STEP file.
/// `external` maps source entity ids to complete Part 21 entity bodies
/// (`KEYWORD(...)`, without `#id=` and `;`) for referenced non-feature
/// entities such as contexts, directions, surfaces and geometry.
pub fn write_feature_step_with_external(
    model: &FeatureModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<String, WriteError> {
    let (_, rows) = feature_rows_with_external(model, options, external)?;
    Ok(standalone_text(&rows, options, "ocad feature export"))
}

/// Returns the domain-owned rows (model records and synthesized domain helpers)
/// with raw external rows omitted; shared-document writers merge these into the
/// preserved source table without replacing unrelated records.
fn feature_rows_with_external(
    model: &FeatureModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<(BTreeSet<u64>, BTreeMap<u64, String>), WriteError> {
    if model_is_empty(model) {
        return Err(WriteError::Invalid("empty feature model"));
    }
    validate_write_options(options)?;
    validate_external(external)?;
    let mut writer = FeatureWriter {
        table: EntityTable::new(options, external, 1),
        refs: ReferenceRoles::default(),
    };
    writer.emit_records(model)?;
    let defined = writer.table.rows.keys().copied().collect::<BTreeSet<u64>>();
    let rows = writer.finish_rows()?;
    Ok((defined, rows))
}

/// Returns the domain-owned rows (model records and synthesized domain helpers)
/// with raw external rows omitted; shared-document writers merge these into the
/// preserved source table without replacing unrelated records.
pub(crate) fn feature_entities_with_external(
    model: &FeatureModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<BTreeMap<u64, String>, WriteError> {
    let (defined, rows) = feature_rows_with_external(model, options, external)?;
    Ok(domain_entities(&defined, rows, external))
}

pub(crate) fn model_is_empty(model: &FeatureModel) -> bool {
    model.constructive_geometry_representations.is_empty()
        && model.constructive_geometry_relationships.is_empty()
        && model.feature_component_definitions.is_empty()
        && model.feature_relations.is_empty()
        && model.feature_shape_aspects.is_empty()
        && model.operation_sequences.is_empty()
        && model.imported_reference_elements.is_empty()
        && model.functional_history_models.is_empty()
        && model.parametric_extrusions.is_empty()
        && model.edge_blends.is_empty()
        && model.make_from_usage_options.is_empty()
        && model.product_formation_relationships.is_empty()
        && model.apll_points.is_empty()
}

impl FeatureWriter<'_> {
    fn emit_records(&mut self, model: &FeatureModel) -> Result<(), WriteError> {
        for rep in &model.constructive_geometry_representations {
            let body = format!(
                "CONSTRUCTIVE_GEOMETRY_REPRESENTATION({},{},{})",
                self.table.string_opt(rep.name.as_deref()),
                self.refs.reference_list(&rep.items, RefRole::Other),
                self.refs.reference(rep.context, RefRole::Context)
            );
            self.add_record(rep.entity_id, body)?;
        }
        for relationship in &model.constructive_geometry_relationships {
            let body = format!(
                "CONSTRUCTIVE_GEOMETRY_REPRESENTATION_RELATIONSHIP({},{},{},{})",
                self.table.string_opt(relationship.name.as_deref()),
                self.table.string_opt(relationship.description.as_deref()),
                self.refs
                    .reference(relationship.relating, RefRole::Representation),
                self.refs
                    .reference(relationship.related, RefRole::Representation)
            );
            self.add_record(relationship.entity_id, body)?;
        }
        for definition in &model.feature_component_definitions {
            let body = format!(
                "FEATURE_COMPONENT_DEFINITION({},{})",
                self.table.string_opt(definition.name.as_deref()),
                self.table.string_opt(definition.description.as_deref())
            );
            self.add_record(definition.entity_id, body)?;
        }
        for relationship in &model.feature_relations {
            let keyword = match relationship.kind {
                FeatureRelationKind::FeatureComponent => "FEATURE_COMPONENT_RELATIONSHIP",
                FeatureRelationKind::ShapeDefining => "SHAPE_DEFINING_RELATIONSHIP",
                FeatureRelationKind::ShapeAspectAssociativity => "SHAPE_ASPECT_ASSOCIATIVITY",
            };
            let body = format!(
                "{keyword}({},{},{},{})",
                self.table.string_opt(relationship.name.as_deref()),
                self.table.string_opt(relationship.description.as_deref()),
                self.refs.reference(relationship.relating, RefRole::Other),
                self.refs.reference(relationship.related, RefRole::Other)
            );
            self.add_record(relationship.entity_id, body)?;
        }
        for aspect in &model.feature_shape_aspects {
            let keyword = match aspect.kind {
                FeatureShapeAspectKind::PathFeatureComponent => "PATH_FEATURE_COMPONENT",
                FeatureShapeAspectKind::HoleBottom => "HOLE_BOTTOM",
                FeatureShapeAspectKind::CentreOfSymmetry => "CENTRE_OF_SYMMETRY",
            };
            let body = format!(
                "{keyword}({},{},{},{})",
                self.table.string_opt(aspect.name.as_deref()),
                self.table.string_opt(aspect.description.as_deref()),
                self.refs.reference(aspect.of_shape, RefRole::Other),
                self.table.bool_opt(aspect.product_definitional)
            );
            self.add_record(aspect.entity_id, body)?;
        }
        for sequence in &model.operation_sequences {
            let body = format!(
                "OPERATION_SEQUENCE({},{})",
                self.table.string_opt(sequence.name.as_deref()),
                self.refs.reference_list(&sequence.items, RefRole::Other)
            );
            self.add_record(sequence.entity_id, body)?;
        }
        for element in &model.imported_reference_elements {
            let body = format!(
                "IMPORTED_REFERENCE_ELEMENT({},{})",
                self.table.string_opt(element.name.as_deref()),
                self.refs.reference_list(&element.items, RefRole::Other)
            );
            self.add_record(element.entity_id, body)?;
        }
        for extrusion in &model.parametric_extrusions {
            let body = format!(
                "PARAMETRIC_EXTRUDED_FACE_SOLID({},{},{},{})",
                self.table.string_opt(extrusion.name.as_deref()),
                self.refs.reference(extrusion.face, RefRole::Other),
                self.refs.reference(extrusion.direction, RefRole::Direction),
                self.length_opt(extrusion.length_mm)?
            );
            self.add_record(extrusion.entity_id, body)?;
        }
        for model in &model.functional_history_models {
            let body = format!(
                "FUNCTIONAL_PARAMETRIC_HISTORY_MODEL({},{},{},{})",
                self.table.string_opt(model.name.as_deref()),
                self.refs
                    .reference(model.shape_representation, RefRole::Representation),
                self.refs
                    .reference(model.history_representation, RefRole::Representation),
                self.refs
                    .reference(model.imported_reference, RefRole::Other)
            );
            self.add_record(model.entity_id, body)?;
        }
        for blend in &model.edge_blends {
            let body = format!(
                "EDGE_BLEND_FILLET_FIXED_RADIUS({},{},{},{},{},{},{})",
                self.table.string_opt(blend.name.as_deref()),
                self.table.string_opt(blend.description.as_deref()),
                self.refs.reference(blend.of_shape, RefRole::Other),
                self.table.bool_opt(blend.product_definitional),
                self.refs.reference(blend.relating, RefRole::Other),
                self.refs.reference_list(&blend.edges, RefRole::Other),
                self.length_list(&blend.radii_mm)?
            );
            self.add_record(blend.entity_id, body)?;
        }
        for option in &model.make_from_usage_options {
            let body = format!(
                "MAKE_FROM_USAGE_OPTION({},{},{},{},{},{},{},{})",
                self.table.string_opt(option.id.as_deref()),
                self.table.string_opt(option.name.as_deref()),
                self.table.string_opt(option.description.as_deref()),
                self.refs.reference(option.relating, RefRole::Other),
                self.refs.reference(option.related, RefRole::Other),
                self.table.int_opt(option.ranking),
                self.table.string_opt(option.ranking_rationale.as_deref()),
                self.refs.reference(option.quantity, RefRole::Other)
            );
            self.add_record(option.entity_id, body)?;
        }
        for relationship in &model.product_formation_relationships {
            let body = format!(
                "PRODUCT_DEFINITION_FORMATION_RELATIONSHIP({},{},{},{},{})",
                self.table.string_opt(relationship.id.as_deref()),
                self.table.string_opt(relationship.name.as_deref()),
                self.table.string_opt(relationship.description.as_deref()),
                self.refs.reference(relationship.relating, RefRole::Other),
                self.refs.reference(relationship.related, RefRole::Other)
            );
            self.add_record(relationship.entity_id, body)?;
        }
        for point in &model.apll_points {
            let coordinates = self.length_list(&point.coordinates_mm)?;
            let marker = match &point.marker {
                Some(token) => format!(".{token}."),
                None => "$".into(),
            };
            let body = match point.surface {
                Some(surface) => format!(
                    "APLL_POINT_WITH_SURFACE({},{},{},{})",
                    self.table.string_opt(point.name.as_deref()),
                    coordinates,
                    marker,
                    self.refs.reference(Some(surface), RefRole::Surface)
                ),
                None => format!(
                    "APLL_POINT({},{},{})",
                    self.table.string_opt(point.name.as_deref()),
                    coordinates,
                    marker
                ),
            };
            self.add_record(point.entity_id, body)?;
        }
        Ok(())
    }

    fn add_record(&mut self, id: u64, body: String) -> Result<(), WriteError> {
        self.table.insert_record(
            id,
            body,
            "feature entity id must be nonzero",
            "duplicate feature entity id",
        )
    }

    fn length_opt(&self, value: Option<f64>) -> Result<String, WriteError> {
        match value {
            Some(value) => self.table.length_real(value),
            None => Ok("$".into()),
        }
    }

    fn length_list(&self, values: &[f64]) -> Result<String, WriteError> {
        let mut parts = Vec::with_capacity(values.len());
        for &value in values {
            parts.push(self.table.length_real(value)?);
        }
        Ok(format!("({})", parts.join(",")))
    }

    fn finish_rows(mut self) -> Result<BTreeMap<u64, String>, WriteError> {
        self.table
            .resolve_references(&self.refs.roles, false, |table, _, role| {
                placeholder(table, role)
            })?;
        // Declare the writer's units even when no record references a
        // context: scaled lengths cannot be read back without them.
        self.table.ensure_context()?;
        Ok(self.table.rows)
    }
}

fn placeholder(table: &mut EntityTable<'_>, role: RefRole) -> Result<String, WriteError> {
    match role {
        RefRole::Context => table.context_body(),
        RefRole::Direction => Ok("DIRECTION('',(0.,0.,1.))".into()),
        RefRole::Representation => {
            let context = table.ensure_context()?;
            Ok(format!("SHAPE_REPRESENTATION('',(),#{context})"))
        }
        RefRole::Surface => {
            let axis = table.ensure_axis_placement();
            Ok(format!("PLANE('',#{axis})"))
        }
        RefRole::Other => {
            let point = table.ensure_point();
            let z = table.ensure_direction_z();
            let x = table.ensure_direction_x();
            Ok(format!("AXIS2_PLACEMENT_3D('',#{point},#{z},#{x})"))
        }
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;

    const FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#10=CARTESIAN_POINT('',(0.,0.,0.));\n\
#11=DIRECTION('',(0.,0.,1.));\n\
#12=CARTESIAN_POINT('',(1.,0.,0.));\n\
#21=CONSTRUCTIVE_GEOMETRY_REPRESENTATION('supp',(#10,#11),#3);\n\
#22=CONSTRUCTIVE_GEOMETRY_REPRESENTATION_RELATIONSHIP('supp','',#3,#21);\n\
#23=FEATURE_COMPONENT_DEFINITION('feat','desc');\n\
#24=FEATURE_COMPONENT_RELATIONSHIP('fc','r',#10,#11);\n\
#25=SHAPE_DEFINING_RELATIONSHIP('diameter','profile usage',#10,#12);\n\
#26=SHAPE_ASPECT_ASSOCIATIVITY('assoc','',#11,#12);\n\
#27=PATH_FEATURE_COMPONENT('path','linear',#10,.F.);\n\
#28=HOLE_BOTTOM('bottom','through',#10,.T.);\n\
#29=CENTRE_OF_SYMMETRY('centre','single',#10,.T.);\n\
#30=OPERATION_SEQUENCE('ops',(#10,#11,#12));\n\
#31=IMPORTED_REFERENCE_ELEMENT('imp',(#10,#11));\n\
#32=PARAMETRIC_EXTRUDED_FACE_SOLID('extrude',#12,#11,8.0);\n\
#33=FUNCTIONAL_PARAMETRIC_HISTORY_MODEL('history',#10,#11,#12);\n\
#34=EDGE_BLEND_FILLET_FIXED_RADIUS('fillet',' ',#10,.T.,#32,(#10,#11),(2.0,0.5));\n\
#35=MAKE_FROM_USAGE_OPTION('id','name','desc',#10,#11,1,'first',#12);\n\
#36=PRODUCT_DEFINITION_FORMATION_RELATIONSHIP('id','name','desc',#10,#11);\n\
#37=APLL_POINT('pt',(1.,2.,3.),.DOT.);\n\
#38=APLL_POINT_WITH_SURFACE('pt2',(4.,5.,6.),.POSITIVE_ARROWHEAD.,#12);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn feature_round_trip_through_the_writer() {
        let file = parse_text(FIXTURE);
        let options = StepWriteOptions::default();
        let text = write_feature_step(file.features(), &options).unwrap();
        let back = parse_text(&text);
        assert_eq!(back.features(), file.features());
    }

    #[test]
    fn feature_writer_keeps_values_in_inches() {
        let file = parse_text(FIXTURE);
        let options = StepWriteOptions {
            length_unit: crate::write::StepLengthUnit::Inch,
            ..StepWriteOptions::default()
        };
        let text = write_feature_step(file.features(), &options).unwrap();
        assert!(
            text.contains("CONVERSION_BASED_UNIT('INCH'"),
            "inch unit not written:\n{text}"
        );
        let back = parse_text(&text);
        let (original, converted) = (file.features(), back.features());
        assert_eq!(
            original.constructive_geometry_representations,
            converted.constructive_geometry_representations
        );
        assert_eq!(
            original.feature_component_definitions,
            converted.feature_component_definitions
        );
        assert_eq!(original.operation_sequences, converted.operation_sequences);
        assert_eq!(original.apll_points.len(), converted.apll_points.len());
        for (left, right) in original.apll_points.iter().zip(&converted.apll_points) {
            assert_eq!(left.entity_id, right.entity_id);
            assert_eq!(left.name, right.name);
            assert_eq!(left.marker, right.marker);
            assert_eq!(left.surface, right.surface);
            assert_eq!(left.coordinates_mm.len(), right.coordinates_mm.len());
            for (a, b) in left.coordinates_mm.iter().zip(&right.coordinates_mm) {
                assert!((a - b).abs() <= 1e-9 * a.abs().max(1.0), "{a} vs {b}");
            }
        }
        for (left, right) in original
            .parametric_extrusions
            .iter()
            .zip(&converted.parametric_extrusions)
        {
            let (Some(a), Some(b)) = (left.length_mm, right.length_mm) else {
                panic!("extrusion length lost");
            };
            assert!((a - b).abs() <= 1e-9 * a.abs().max(1.0), "{a} vs {b}");
        }
        for (left, right) in original.edge_blends.iter().zip(&converted.edge_blends) {
            assert_eq!(left.edges, right.edges);
            assert_eq!(left.radii_mm.len(), right.radii_mm.len());
            for (a, b) in left.radii_mm.iter().zip(&right.radii_mm) {
                assert!((a - b).abs() <= 1e-9 * a.abs().max(1.0), "{a} vs {b}");
            }
        }
    }

    #[test]
    fn feature_writer_uses_supplied_external_entities() {
        let file = parse_text(FIXTURE);
        let mut external = BTreeMap::new();
        external.insert(10, "CARTESIAN_POINT('custom',(1.,2.,3.))".to_string());
        let text = write_feature_step_with_external(
            file.features(),
            &StepWriteOptions::default(),
            &external,
        )
        .unwrap();
        assert!(text.contains("#10=CARTESIAN_POINT('custom',(1.,2.,3.));"));
        let back = parse_text(&text);
        assert_eq!(back.features(), file.features());
    }

    #[test]
    fn empty_feature_model_is_rejected() {
        let empty = FeatureModel::default();
        let result = write_feature_step(&empty, &StepWriteOptions::default());
        assert!(matches!(result, Err(WriteError::Invalid(_))));
    }
}
