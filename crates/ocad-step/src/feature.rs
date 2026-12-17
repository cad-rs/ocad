//! AP242 design-feature and history records: constructive geometry
//! representations and relationships, feature components and shape aspects,
//! operation sequences, imported references, parametrized extrusions and
//! blend features.

use std::collections::BTreeMap;

use crate::geom::MappedFile;
use crate::parser::{Entity, Param};

/// Shape-aspect subtype used by feature history records.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FeatureShapeAspectKind {
    /// `PATH_FEATURE_COMPONENT`.
    PathFeatureComponent,
    /// `HOLE_BOTTOM`.
    HoleBottom,
    /// `CENTRE_OF_SYMMETRY`.
    CentreOfSymmetry,
}

/// One feature-history shape aspect record.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeatureShapeAspectRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Shape-aspect subtype.
    pub kind: FeatureShapeAspectKind,
    /// Aspect name.
    pub name: Option<String>,
    /// Aspect description.
    pub description: Option<String>,
    /// Owning product-definition shape.
    pub of_shape: Option<u64>,
    /// Product-definitional flag, when present.
    pub product_definitional: Option<bool>,
}

/// Shape-aspect relationship subtype used by feature history records.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FeatureRelationKind {
    /// `FEATURE_COMPONENT_RELATIONSHIP`.
    FeatureComponent,
    /// `SHAPE_DEFINING_RELATIONSHIP`.
    ShapeDefining,
    /// `SHAPE_ASPECT_ASSOCIATIVITY`.
    ShapeAspectAssociativity,
}

/// One feature-history shape-aspect relationship.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeatureRelationRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Relationship subtype.
    pub kind: FeatureRelationKind,
    /// Relationship name.
    pub name: Option<String>,
    /// Relationship description.
    pub description: Option<String>,
    /// Relating shape aspect.
    pub relating: Option<u64>,
    /// Related shape aspect.
    pub related: Option<u64>,
}

/// One constructive geometry representation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConstructiveGeometryRepresentationRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Representation name.
    pub name: Option<String>,
    /// Item references in representation order.
    pub items: Vec<u64>,
    /// Representation context reference.
    pub context: Option<u64>,
}

/// One constructive geometry representation relationship.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConstructiveGeometryRelationshipRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Relationship name.
    pub name: Option<String>,
    /// Relationship description.
    pub description: Option<String>,
    /// First related representation.
    pub relating: Option<u64>,
    /// Second related representation.
    pub related: Option<u64>,
}

/// One feature component definition.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FeatureComponentDefinitionRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Component name.
    pub name: Option<String>,
    /// Component description.
    pub description: Option<String>,
}

/// One operation sequence.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OperationSequenceRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Sequence name.
    pub name: Option<String>,
    /// Operation item references in written order.
    pub items: Vec<u64>,
}

/// One imported reference element.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ImportedReferenceElementRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Element name.
    pub name: Option<String>,
    /// Referenced items in written order.
    pub items: Vec<u64>,
}

/// One parametrized extruded face solid.
#[derive(Debug, Clone, PartialEq)]
pub struct ParametricExtrudedFaceSolidRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Solid name.
    pub name: Option<String>,
    /// Swept face reference.
    pub face: Option<u64>,
    /// Extrusion direction reference.
    pub direction: Option<u64>,
    /// Extrusion length in millimetres.
    pub length_mm: Option<f64>,
}

/// One functional parametric history model.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FunctionalParametricHistoryModelRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Model name.
    pub name: Option<String>,
    /// Shape representation reference.
    pub shape_representation: Option<u64>,
    /// Construction-history representation reference.
    pub history_representation: Option<u64>,
    /// Imported reference element reference.
    pub imported_reference: Option<u64>,
}

/// One fixed-radius edge blend fillet feature.
#[derive(Debug, Clone, PartialEq)]
pub struct EdgeBlendFilletFixedRadiusRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Fillet name.
    pub name: Option<String>,
    /// Fillet description.
    pub description: Option<String>,
    /// Owning product-definition shape.
    pub of_shape: Option<u64>,
    /// Product-definitional flag, when present.
    pub product_definitional: Option<bool>,
    /// Relating feature item reference.
    pub relating: Option<u64>,
    /// Referenced edges.
    pub edges: Vec<u64>,
    /// Radii in millimetres.
    pub radii_mm: Vec<f64>,
}

/// One make-from usage option relationship.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MakeFromUsageOptionRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Relationship identifier.
    pub id: Option<String>,
    /// Relationship name.
    pub name: Option<String>,
    /// Relationship description.
    pub description: Option<String>,
    /// Relating product definition.
    pub relating: Option<u64>,
    /// Related product definition.
    pub related: Option<u64>,
    /// Ranking value.
    pub ranking: Option<i64>,
    /// Ranking rationale.
    pub ranking_rationale: Option<String>,
    /// Quantity reference.
    pub quantity: Option<u64>,
}

/// One product-definition formation relationship.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ProductDefinitionFormationRelationshipRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Relationship identifier.
    pub id: Option<String>,
    /// Relationship name.
    pub name: Option<String>,
    /// Relationship description.
    pub description: Option<String>,
    /// Relating product-definition formation.
    pub relating: Option<u64>,
    /// Related product-definition formation.
    pub related: Option<u64>,
}

/// One annotation-plane located point record.
#[derive(Debug, Clone, PartialEq)]
pub struct ApllPointRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Point name.
    pub name: Option<String>,
    /// Coordinates in millimetres (two or three values as written).
    pub coordinates_mm: Vec<f64>,
    /// Marker token, upper-cased.
    pub marker: Option<String>,
    /// Optional surface reference (`APLL_POINT_WITH_SURFACE`).
    pub surface: Option<u64>,
}

/// All feature and construction-history records extracted from one file.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct FeatureModel {
    /// Constructive geometry representations in entity-id order.
    pub constructive_geometry_representations: Vec<ConstructiveGeometryRepresentationRecord>,
    /// Constructive geometry relationships in entity-id order.
    pub constructive_geometry_relationships: Vec<ConstructiveGeometryRelationshipRecord>,
    /// Feature component definitions in entity-id order.
    pub feature_component_definitions: Vec<FeatureComponentDefinitionRecord>,
    /// Feature shape-aspect relationships in entity-id order.
    pub feature_relations: Vec<FeatureRelationRecord>,
    /// Feature-history shape aspects in entity-id order.
    pub feature_shape_aspects: Vec<FeatureShapeAspectRecord>,
    /// Operation sequences in entity-id order.
    pub operation_sequences: Vec<OperationSequenceRecord>,
    /// Imported reference elements in entity-id order.
    pub imported_reference_elements: Vec<ImportedReferenceElementRecord>,
    /// Functional parametric history models in entity-id order.
    pub functional_history_models: Vec<FunctionalParametricHistoryModelRecord>,
    /// Parametrized extruded face solids in entity-id order.
    pub parametric_extrusions: Vec<ParametricExtrudedFaceSolidRecord>,
    /// Fixed-radius edge blend fillets in entity-id order.
    pub edge_blends: Vec<EdgeBlendFilletFixedRadiusRecord>,
    /// Make-from usage option relationships in entity-id order.
    pub make_from_usage_options: Vec<MakeFromUsageOptionRecord>,
    /// Product-definition formation relationships in entity-id order.
    pub product_formation_relationships: Vec<ProductDefinitionFormationRelationshipRecord>,
    /// Annotation-plane located points in entity-id order.
    pub apll_points: Vec<ApllPointRecord>,
}

impl MappedFile {
    /// Feature and construction-history records for this file.
    pub fn features(&self) -> &FeatureModel {
        &self.features
    }
}

fn simple_keyword(entity: &Entity, keyword: &str) -> bool {
    entity.keyword == keyword
}

fn string_at(params: &[Param], index: usize) -> Option<String> {
    match params.get(index) {
        Some(Param::Str(value)) if !value.trim().is_empty() => Some(value.clone()),
        _ => None,
    }
}

fn number_of(param: &Param) -> Option<f64> {
    match param {
        Param::Real(value) => Some(*value),
        Param::Int(value) => Some(*value as f64),
        Param::Typed(_, inner) => number_of(inner),
        _ => None,
    }
}

fn number_at(params: &[Param], index: usize) -> Option<f64> {
    number_of(params.get(index)?)
}

fn integer_at(params: &[Param], index: usize) -> Option<i64> {
    match params.get(index) {
        Some(Param::Int(value)) => Some(*value),
        Some(Param::Real(value)) if value.is_finite() && (value - value.trunc()).abs() <= 1e-9 => {
            Some(*value as i64)
        }
        _ => None,
    }
}

fn reference_at(params: &[Param], index: usize) -> Option<u64> {
    match params.get(index) {
        Some(Param::Reference(id)) => Some(*id),
        _ => None,
    }
}

fn boolean_at(params: &[Param], index: usize) -> Option<bool> {
    match params.get(index) {
        Some(Param::Enumeration(token)) if token == "t" => Some(true),
        Some(Param::Enumeration(token)) if token == "f" => Some(false),
        _ => None,
    }
}

fn enum_at(params: &[Param], index: usize) -> Option<String> {
    match params.get(index) {
        Some(Param::Enumeration(token)) => Some(token.to_ascii_uppercase()),
        _ => None,
    }
}

fn collect_references(param: &Param, out: &mut Vec<u64>) {
    match param {
        Param::Reference(id) => out.push(*id),
        Param::List(items) => {
            for item in items {
                collect_references(item, out);
            }
        }
        Param::Typed(_, inner) => collect_references(inner, out),
        _ => {}
    }
}

fn references_at(params: &[Param], index: usize) -> Vec<u64> {
    let Some(param) = params.get(index) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    collect_references(param, &mut out);
    out
}

fn numbers_at(params: &[Param], index: usize) -> Vec<f64> {
    let Some(Param::List(items)) = params.get(index) else {
        return Vec::new();
    };
    items.iter().filter_map(number_of).collect()
}

fn parse_feature_shape_aspect(
    entity: &Entity,
    kind: FeatureShapeAspectKind,
) -> FeatureShapeAspectRecord {
    let params = &entity.params;
    FeatureShapeAspectRecord {
        entity_id: entity.id,
        kind,
        name: string_at(params, 0),
        description: string_at(params, 1),
        of_shape: reference_at(params, 2),
        product_definitional: boolean_at(params, 3),
    }
}

fn parse_feature_relation(entity: &Entity, kind: FeatureRelationKind) -> FeatureRelationRecord {
    let params = &entity.params;
    FeatureRelationRecord {
        entity_id: entity.id,
        kind,
        name: string_at(params, 0),
        description: string_at(params, 1),
        relating: reference_at(params, 2),
        related: reference_at(params, 3),
    }
}

fn extract_model(instances: &BTreeMap<u64, Entity>, file: &MappedFile) -> FeatureModel {
    let length_factor = file.units.length_to_mm;
    let mut out = FeatureModel::default();
    for entity in instances.values() {
        let id = entity.id;
        let params = &entity.params;
        if simple_keyword(entity, "constructive_geometry_representation") {
            out.constructive_geometry_representations.push(
                ConstructiveGeometryRepresentationRecord {
                    entity_id: id,
                    name: string_at(params, 0),
                    items: references_at(params, 1),
                    context: reference_at(params, 2),
                },
            );
        } else if simple_keyword(entity, "constructive_geometry_representation_relationship") {
            out.constructive_geometry_relationships
                .push(ConstructiveGeometryRelationshipRecord {
                    entity_id: id,
                    name: string_at(params, 0),
                    description: string_at(params, 1),
                    relating: reference_at(params, 2),
                    related: reference_at(params, 3),
                });
        } else if simple_keyword(entity, "feature_component_definition") {
            out.feature_component_definitions
                .push(FeatureComponentDefinitionRecord {
                    entity_id: id,
                    name: string_at(params, 0),
                    description: string_at(params, 1),
                });
        } else if simple_keyword(entity, "feature_component_relationship") {
            out.feature_relations.push(parse_feature_relation(
                entity,
                FeatureRelationKind::FeatureComponent,
            ));
        } else if simple_keyword(entity, "shape_defining_relationship") {
            out.feature_relations.push(parse_feature_relation(
                entity,
                FeatureRelationKind::ShapeDefining,
            ));
        } else if simple_keyword(entity, "shape_aspect_associativity") {
            out.feature_relations.push(parse_feature_relation(
                entity,
                FeatureRelationKind::ShapeAspectAssociativity,
            ));
        } else if simple_keyword(entity, "path_feature_component") {
            out.feature_shape_aspects.push(parse_feature_shape_aspect(
                entity,
                FeatureShapeAspectKind::PathFeatureComponent,
            ));
        } else if simple_keyword(entity, "hole_bottom") {
            out.feature_shape_aspects.push(parse_feature_shape_aspect(
                entity,
                FeatureShapeAspectKind::HoleBottom,
            ));
        } else if simple_keyword(entity, "centre_of_symmetry") {
            out.feature_shape_aspects.push(parse_feature_shape_aspect(
                entity,
                FeatureShapeAspectKind::CentreOfSymmetry,
            ));
        } else if simple_keyword(entity, "operation_sequence") {
            out.operation_sequences.push(OperationSequenceRecord {
                entity_id: id,
                name: string_at(params, 0),
                items: references_at(params, 1),
            });
        } else if simple_keyword(entity, "imported_reference_element") {
            out.imported_reference_elements
                .push(ImportedReferenceElementRecord {
                    entity_id: id,
                    name: string_at(params, 0),
                    items: references_at(params, 1),
                });
        } else if simple_keyword(entity, "parametric_extruded_face_solid") {
            out.parametric_extrusions
                .push(ParametricExtrudedFaceSolidRecord {
                    entity_id: id,
                    name: string_at(params, 0),
                    face: reference_at(params, 1),
                    direction: reference_at(params, 2),
                    length_mm: number_at(params, 3).map(|value| value * length_factor),
                });
        } else if simple_keyword(entity, "functional_parametric_history_model") {
            out.functional_history_models
                .push(FunctionalParametricHistoryModelRecord {
                    entity_id: id,
                    name: string_at(params, 0),
                    shape_representation: reference_at(params, 1),
                    history_representation: reference_at(params, 2),
                    imported_reference: reference_at(params, 3),
                });
        } else if simple_keyword(entity, "edge_blend_fillet_fixed_radius") {
            out.edge_blends.push(EdgeBlendFilletFixedRadiusRecord {
                entity_id: id,
                name: string_at(params, 0),
                description: string_at(params, 1),
                of_shape: reference_at(params, 2),
                product_definitional: boolean_at(params, 3),
                relating: reference_at(params, 4),
                edges: references_at(params, 5),
                radii_mm: numbers_at(params, 6)
                    .into_iter()
                    .map(|value| value * length_factor)
                    .collect(),
            });
        } else if simple_keyword(entity, "make_from_usage_option") {
            out.make_from_usage_options.push(MakeFromUsageOptionRecord {
                entity_id: id,
                id: string_at(params, 0),
                name: string_at(params, 1),
                description: string_at(params, 2),
                relating: reference_at(params, 3),
                related: reference_at(params, 4),
                ranking: integer_at(params, 5),
                ranking_rationale: string_at(params, 6),
                quantity: reference_at(params, 7),
            });
        } else if simple_keyword(entity, "product_definition_formation_relationship") {
            out.product_formation_relationships.push(
                ProductDefinitionFormationRelationshipRecord {
                    entity_id: id,
                    id: string_at(params, 0),
                    name: string_at(params, 1),
                    description: string_at(params, 2),
                    relating: reference_at(params, 3),
                    related: reference_at(params, 4),
                },
            );
        } else if simple_keyword(entity, "apll_point")
            || simple_keyword(entity, "apll_point_with_surface")
        {
            let with_surface = simple_keyword(entity, "apll_point_with_surface");
            out.apll_points.push(ApllPointRecord {
                entity_id: id,
                name: string_at(params, 0),
                coordinates_mm: numbers_at(params, 1)
                    .into_iter()
                    .map(|value| value * length_factor)
                    .collect(),
                marker: enum_at(params, 2),
                surface: if with_surface {
                    reference_at(params, 3)
                } else {
                    None
                },
            });
        }
    }
    out
}

/// Extracts feature and history records from the buffered instances.
pub(crate) fn extract_features(instances: &BTreeMap<u64, Entity>, file: &mut MappedFile) {
    let features = extract_model(instances, file);
    file.features = features;
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::geom::GeometryMapper;
    use crate::parser::Driver;

    fn parse_text(text: &str) -> MappedFile {
        let mut driver = Driver::new();
        let mut mapper = GeometryMapper::new();
        driver.feed(text.as_bytes(), &mut mapper).unwrap();
        driver.finish(&mut mapper).unwrap();
        mapper.finalize().unwrap()
    }

    #[test]
    fn feature_history_records_extract_with_units_and_relations() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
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
        let file = parse_text(text);
        let features = file.features();

        assert_eq!(features.constructive_geometry_representations.len(), 1);
        let representation = &features.constructive_geometry_representations[0];
        assert_eq!(representation.entity_id, 21);
        assert_eq!(representation.name.as_deref(), Some("supp"));
        assert_eq!(representation.items, vec![10, 11]);
        assert_eq!(representation.context, Some(3));

        assert_eq!(features.constructive_geometry_relationships.len(), 1);
        let relationship = &features.constructive_geometry_relationships[0];
        assert_eq!(relationship.entity_id, 22);
        assert_eq!(relationship.relating, Some(3));
        assert_eq!(relationship.related, Some(21));

        assert_eq!(features.feature_component_definitions.len(), 1);
        let definition = &features.feature_component_definitions[0];
        assert_eq!(definition.entity_id, 23);
        assert_eq!(definition.name.as_deref(), Some("feat"));
        assert_eq!(definition.description.as_deref(), Some("desc"));

        assert_eq!(features.feature_relations.len(), 3);
        assert_eq!(
            features.feature_relations[0].kind,
            FeatureRelationKind::FeatureComponent
        );
        assert_eq!(features.feature_relations[0].entity_id, 24);
        assert_eq!(
            features.feature_relations[1].kind,
            FeatureRelationKind::ShapeDefining
        );
        assert_eq!(
            features.feature_relations[1].name.as_deref(),
            Some("diameter")
        );
        assert_eq!(features.feature_relations[1].related, Some(12));
        assert_eq!(
            features.feature_relations[2].kind,
            FeatureRelationKind::ShapeAspectAssociativity
        );
        assert_eq!(features.feature_relations[2].relating, Some(11));

        assert_eq!(features.feature_shape_aspects.len(), 3);
        assert_eq!(
            features.feature_shape_aspects[0].kind,
            FeatureShapeAspectKind::PathFeatureComponent
        );
        assert_eq!(features.feature_shape_aspects[0].entity_id, 27);
        assert_eq!(
            features.feature_shape_aspects[0].product_definitional,
            Some(false)
        );
        assert_eq!(
            features.feature_shape_aspects[1].kind,
            FeatureShapeAspectKind::HoleBottom
        );
        assert_eq!(
            features.feature_shape_aspects[1].description.as_deref(),
            Some("through")
        );
        assert_eq!(
            features.feature_shape_aspects[2].kind,
            FeatureShapeAspectKind::CentreOfSymmetry
        );
        assert_eq!(features.feature_shape_aspects[2].entity_id, 29);

        assert_eq!(features.operation_sequences.len(), 1);
        assert_eq!(features.operation_sequences[0].name.as_deref(), Some("ops"));
        assert_eq!(features.operation_sequences[0].items, vec![10, 11, 12]);

        assert_eq!(features.imported_reference_elements.len(), 1);
        assert_eq!(
            features.imported_reference_elements[0].name.as_deref(),
            Some("imp")
        );
        assert_eq!(features.imported_reference_elements[0].items, vec![10, 11]);

        assert_eq!(features.parametric_extrusions.len(), 1);
        let extrusion = &features.parametric_extrusions[0];
        assert_eq!(extrusion.name.as_deref(), Some("extrude"));
        assert_eq!(extrusion.face, Some(12));
        assert_eq!(extrusion.direction, Some(11));
        assert!((extrusion.length_mm.unwrap() - 8.0).abs() < 1e-12);

        assert_eq!(features.functional_history_models.len(), 1);
        let history = &features.functional_history_models[0];
        assert_eq!(history.name.as_deref(), Some("history"));
        assert_eq!(history.shape_representation, Some(10));
        assert_eq!(history.history_representation, Some(11));
        assert_eq!(history.imported_reference, Some(12));

        assert_eq!(features.edge_blends.len(), 1);
        let blend = &features.edge_blends[0];
        assert_eq!(blend.entity_id, 34);
        assert_eq!(blend.name.as_deref(), Some("fillet"));
        assert!(blend.description.is_none());
        assert_eq!(blend.of_shape, Some(10));
        assert_eq!(blend.product_definitional, Some(true));
        assert_eq!(blend.relating, Some(32));
        assert_eq!(blend.edges, vec![10, 11]);
        assert_eq!(blend.radii_mm, vec![2.0, 0.5]);

        assert_eq!(features.make_from_usage_options.len(), 1);
        let option = &features.make_from_usage_options[0];
        assert_eq!(option.id.as_deref(), Some("id"));
        assert_eq!(option.name.as_deref(), Some("name"));
        assert_eq!(option.description.as_deref(), Some("desc"));
        assert_eq!(option.relating, Some(10));
        assert_eq!(option.related, Some(11));
        assert_eq!(option.ranking, Some(1));
        assert_eq!(option.ranking_rationale.as_deref(), Some("first"));
        assert_eq!(option.quantity, Some(12));

        assert_eq!(features.product_formation_relationships.len(), 1);
        let formation = &features.product_formation_relationships[0];
        assert_eq!(formation.id.as_deref(), Some("id"));
        assert_eq!(formation.name.as_deref(), Some("name"));
        assert_eq!(formation.description.as_deref(), Some("desc"));
        assert_eq!(formation.relating, Some(10));
        assert_eq!(formation.related, Some(11));

        assert_eq!(features.apll_points.len(), 2);
        assert_eq!(features.apll_points[0].coordinates_mm, vec![1.0, 2.0, 3.0]);
        assert_eq!(features.apll_points[0].marker.as_deref(), Some("DOT"));
        assert!(features.apll_points[0].surface.is_none());
        assert_eq!(features.apll_points[1].coordinates_mm, vec![4.0, 5.0, 6.0]);
        assert_eq!(
            features.apll_points[1].marker.as_deref(),
            Some("POSITIVE_ARROWHEAD")
        );
        assert_eq!(features.apll_points[1].surface, Some(12));
    }
}
