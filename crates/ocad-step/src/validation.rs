//! Geometric validation properties: the CAx-IF recommended volume, surface
//! area and centroid figures attached to a file's product shapes so a reader
//! can compare what it built with what the writing system measured.
//!
//! Each property is a `PROPERTY_DEFINITION` named
//! `geometric validation property` whose target is a product-definition shape
//! or shape aspect, linked through `PROPERTY_DEFINITION_REPRESENTATION` to a
//! representation of `MEASURE_REPRESENTATION_ITEM`s and `CARTESIAN_POINT`s.
//! Length-derived figures are converted to millimetres through the item's
//! derived unit; centroids use the representation context's length unit.

use std::collections::{BTreeMap, BTreeSet};

use nalgebra::Point3;

use crate::access::{
    first_string, has_group, keyword_has_group, number_of, reference_at, reference_of,
    simple_keyword, string_at,
};
use crate::geom::MappedFile;
use crate::parser::{Entity, Param};
use crate::units::{Facet, group_params, unit_factor};

/// What a geometric validation property is attached to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ValidationTarget {
    /// A `PRODUCT_DEFINITION_SHAPE` entity id.
    ProductDefinitionShape(u64),
    /// A `SHAPE_ASPECT` (or subtype) entity id.
    ShapeAspect(u64),
}

impl ValidationTarget {
    /// The STEP entity id of the target.
    pub const fn entity_id(self) -> u64 {
        match self {
            Self::ProductDefinitionShape(id) | Self::ShapeAspect(id) => id,
        }
    }
}

/// One measured geometric validation quantity, in millimetres.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ValidationQuantity {
    /// Solid volume in cubic millimetres.
    VolumeMm3(f64),
    /// Total surface area in square millimetres.
    SurfaceAreaMm2(f64),
    /// Outer-shell (wetted) area in square millimetres.
    WettedAreaMm2(f64),
    /// Surface-model (independent) area in square millimetres.
    SheetAreaMm2(f64),
    /// Solid centroid in millimetres.
    CentroidMm(Point3<f64>),
    /// Surface-model centroid in millimetres.
    SheetCentroidMm(Point3<f64>),
}

impl ValidationQuantity {
    /// Whether the quantity describes surface models rather than solids.
    pub fn of_sheets(self) -> bool {
        matches!(self, Self::SheetAreaMm2(_) | Self::SheetCentroidMm(_))
    }
}

/// One representation item carrying a validation quantity.
#[derive(Debug, Clone, PartialEq)]
pub struct ValidationItemRecord {
    /// Representation item entity id.
    pub entity_id: u64,
    /// Item name slot (`volume measure`, `centre point`, ...).
    pub name: Option<String>,
    /// Quantity value in millimetres.
    pub quantity: ValidationQuantity,
}

/// One `PROPERTY_DEFINITION_REPRESENTATION` validation property group.
#[derive(Debug, Clone, PartialEq)]
pub struct ValidationPropertyRecord {
    /// `PROPERTY_DEFINITION_REPRESENTATION` entity id.
    pub pdr_entity: u64,
    /// `PROPERTY_DEFINITION` entity id.
    pub property_entity: u64,
    /// `REPRESENTATION` entity id.
    pub representation_entity: u64,
    /// Property definition name.
    pub name: Option<String>,
    /// Property definition description.
    pub description: Option<String>,
    /// Representation name.
    pub representation_name: Option<String>,
    /// Target shape entity.
    pub target: ValidationTarget,
    /// Resolved product definition when the target names a part shape.
    pub product_definition: Option<u64>,
    /// Representation context entity id.
    pub context: Option<u64>,
    /// Recognized validation items in representation order.
    pub items: Vec<ValidationItemRecord>,
}

/// All geometric validation properties extracted from one file.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ValidationModel {
    /// Validation property groups in entity-id order.
    pub properties: Vec<ValidationPropertyRecord>,
}

impl MappedFile {
    /// Geometric validation properties parsed from this file.
    pub fn validation(&self) -> &ValidationModel {
        &self.validation
    }
}

const PROPERTY_NAME: &str = "geometric validation property";

/// Extracts geometric validation property records from buffered instances.
pub(crate) fn extract_validation(instances: &BTreeMap<u64, Entity>, file: &mut MappedFile) {
    let fallback_length = file.units.length_to_mm;
    let mut out = ValidationModel::default();
    for entity in instances.values() {
        if !simple_keyword(entity, "property_definition_representation") {
            continue;
        }
        let (Some(property_id), Some(rep_id)) = (
            reference_at(&entity.params, 0),
            reference_at(&entity.params, 1),
        ) else {
            continue;
        };
        let Some(property) = instances.get(&property_id) else {
            continue;
        };
        if !simple_keyword(property, "property_definition") {
            continue;
        }
        let Some(name) = string_at(&property.params, 0) else {
            continue;
        };
        if !name.trim().eq_ignore_ascii_case(PROPERTY_NAME) {
            continue;
        }
        let Some(target_id) = reference_at(&property.params, 2) else {
            continue;
        };
        let Some(target) = resolve_target(instances, target_id) else {
            continue;
        };
        let product_definition = resolve_product_definition(instances, target);
        let Some(representation) = instances.get(&rep_id) else {
            continue;
        };
        let Some((items, context)) = representation_items(representation) else {
            continue;
        };
        let length = context
            .map(|id| context_length_factor(instances, id, fallback_length))
            .unwrap_or(fallback_length);
        let mut seen = BTreeSet::new();
        let mut parsed_items = Vec::new();
        for item_id in items {
            if !seen.insert(item_id) {
                continue;
            }
            let Some(item) = instances.get(&item_id) else {
                continue;
            };
            if let Some(quantity) = parse_quantity(instances, item, length) {
                parsed_items.push(ValidationItemRecord {
                    entity_id: item_id,
                    name: item_name(item),
                    quantity,
                });
            }
        }
        if parsed_items.is_empty() {
            continue;
        }
        out.properties.push(ValidationPropertyRecord {
            pdr_entity: entity.id,
            property_entity: property_id,
            representation_entity: rep_id,
            name: Some(name),
            description: string_at(&property.params, 1),
            representation_name: string_at(&representation.params, 0),
            target,
            product_definition,
            context,
            items: parsed_items,
        });
    }
    file.validation = out;
}

fn resolve_target(instances: &BTreeMap<u64, Entity>, id: u64) -> Option<ValidationTarget> {
    let entity = instances.get(&id)?;
    if has_group(entity, "product_definition_shape") {
        return Some(ValidationTarget::ProductDefinitionShape(id));
    }
    if let Some(of_shape) = reference_at(&entity.params, 2)
        && instances
            .get(&of_shape)
            .is_some_and(|pds| has_group(pds, "product_definition_shape"))
    {
        return Some(ValidationTarget::ShapeAspect(id));
    }
    None
}

fn resolve_product_definition(
    instances: &BTreeMap<u64, Entity>,
    target: ValidationTarget,
) -> Option<u64> {
    let pds = match target {
        ValidationTarget::ProductDefinitionShape(id) => id,
        ValidationTarget::ShapeAspect(id) => {
            let of_shape = reference_at(&instances.get(&id)?.params, 2)?;
            if instances
                .get(&of_shape)
                .is_some_and(|pds| has_group(pds, "product_definition_shape"))
            {
                of_shape
            } else {
                return None;
            }
        }
    };
    let definition = reference_at(&instances.get(&pds)?.params, 2)?;
    let entity = instances.get(&definition)?;
    (has_group(entity, "product_definition")
        || has_group(entity, "product_definition_with_associated_documents"))
    .then_some(definition)
}

fn representation_items(entity: &Entity) -> Option<(Vec<u64>, Option<u64>)> {
    let params = if entity.keyword.contains('&') {
        group_params(&entity.keyword, &entity.params, "representation")
            .or_else(|| group_params(&entity.keyword, &entity.params, "shape_representation"))?
    } else {
        entity.params.as_slice()
    };
    let Param::List(items) = params.get(1)? else {
        return None;
    };
    let context = reference_at(params, 2);
    Some((
        items
            .iter()
            .filter_map(|item| match item {
                Param::Reference(id) => Some(*id),
                _ => None,
            })
            .collect(),
        context,
    ))
}

fn context_length_factor(instances: &BTreeMap<u64, Entity>, context_id: u64, fallback: f64) -> f64 {
    let Some(entity) = instances.get(&context_id) else {
        return fallback;
    };
    let Some(slice) = group_params(
        &entity.keyword,
        &entity.params,
        "global_unit_assigned_context",
    ) else {
        return fallback;
    };
    let Some(Param::List(units)) = slice.first() else {
        return fallback;
    };
    for unit in units {
        let Some(id) = reference_of(unit) else {
            continue;
        };
        if let Some((Facet::Length, factor)) = unit_factor(instances, id, 0) {
            return factor;
        }
    }
    fallback
}

fn item_name(entity: &Entity) -> Option<String> {
    if entity.keyword.contains('&') {
        if keyword_has_group(&entity.keyword, "representation_item") {
            group_params(&entity.keyword, &entity.params, "representation_item")
                .and_then(|slice| string_at(slice, 0))
        } else {
            first_string(&entity.params)
        }
    } else {
        string_at(&entity.params, 0)
    }
}

fn parse_quantity(
    instances: &BTreeMap<u64, Entity>,
    entity: &Entity,
    length_mm: f64,
) -> Option<ValidationQuantity> {
    if keyword_has_group(&entity.keyword, "cartesian_point") {
        let (name, coordinates) = if entity.keyword.contains('&') {
            let name = group_params(&entity.keyword, &entity.params, "representation_item")
                .and_then(|slice| string_at(slice, 0));
            let coordinates = group_params(&entity.keyword, &entity.params, "cartesian_point")
                .and_then(|slice| slice.first());
            (name, coordinates?)
        } else {
            (string_at(&entity.params, 0), entity.params.get(1)?)
        };
        let Param::List(values) = coordinates else {
            return None;
        };
        if values.len() != 3 {
            return None;
        }
        let mut coords = [0.0f64; 3];
        for (index, value) in values.iter().enumerate() {
            coords[index] = number_of(value)? * length_mm;
        }
        if !coords.iter().all(|value| value.is_finite()) {
            return None;
        }
        let name = name?;
        let name = name.trim();
        if name.eq_ignore_ascii_case("centre point") {
            return Some(ValidationQuantity::CentroidMm(Point3::from(coords)));
        }
        if name.eq_ignore_ascii_case("surface centre point") {
            return Some(ValidationQuantity::SheetCentroidMm(Point3::from(coords)));
        }
        return None;
    }
    if !keyword_has_group(&entity.keyword, "measure_representation_item") {
        return None;
    }
    let simple = !entity.keyword.contains('&');
    let (name, value, unit_id) = if simple {
        (
            string_at(&entity.params, 0)?,
            entity.params.get(1)?,
            reference_at(&entity.params, 2)?,
        )
    } else {
        let name = group_params(&entity.keyword, &entity.params, "representation_item")
            .and_then(|slice| string_at(slice, 0))
            .or_else(|| first_string(&entity.params))?;
        let measure = group_params(&entity.keyword, &entity.params, "measure_with_unit")?;
        (name, measure.first()?, reference_of(measure.get(1)?)?)
    };
    let Param::Typed(kind, inner) = value else {
        return None;
    };
    let raw = number_of(inner)?;
    let name = name.trim();
    let (dimension, make): (i32, fn(f64) -> ValidationQuantity) = if kind
        .eq_ignore_ascii_case("volume_measure")
        && name.eq_ignore_ascii_case("volume measure")
    {
        (3, ValidationQuantity::VolumeMm3)
    } else if kind.eq_ignore_ascii_case("area_measure")
        && name.eq_ignore_ascii_case("surface area measure")
    {
        (2, ValidationQuantity::SurfaceAreaMm2)
    } else if kind.eq_ignore_ascii_case("area_measure")
        && name.eq_ignore_ascii_case("wetted area measure")
    {
        (2, ValidationQuantity::WettedAreaMm2)
    } else if kind.eq_ignore_ascii_case("area_measure")
        && name.eq_ignore_ascii_case("independent surface area measure")
    {
        (2, ValidationQuantity::SheetAreaMm2)
    } else {
        return None;
    };
    let scale = derived_unit_scale(instances, unit_id, dimension)?;
    let scaled = raw * scale;
    scaled.is_finite().then(|| make(scaled))
}

fn derived_unit_scale(
    instances: &BTreeMap<u64, Entity>,
    unit_id: u64,
    dimension: i32,
) -> Option<f64> {
    let entity = instances.get(&unit_id)?;
    let elements = ["derived_unit", "area_unit", "volume_unit"]
        .into_iter()
        .find_map(|keyword| {
            if entity.keyword == keyword {
                Some(entity.params.as_slice())
            } else if entity.keyword.contains('&') {
                group_params(&entity.keyword, &entity.params, keyword)
            } else {
                None
            }
        })?;
    let Param::List(items) = elements.first()? else {
        return None;
    };
    let mut scale = 1.0f64;
    let mut total = 0i32;
    for item in items {
        let element_id = reference_of(item)?;
        let element = instances.get(&element_id)?;
        let params = if element.keyword.contains('&') {
            group_params(&element.keyword, &element.params, "derived_unit_element")?
        } else if simple_keyword(element, "derived_unit_element") {
            element.params.as_slice()
        } else {
            return None;
        };
        let unit_id = reference_at(params, 0)?;
        let exponent_raw = number_of(params.get(1)?)?;
        if !exponent_raw.is_finite() || (exponent_raw - exponent_raw.round()).abs() > 1e-9 {
            return None;
        }
        let exponent = exponent_raw.round() as i32;
        if !(-3..=3).contains(&exponent) {
            return None;
        }
        let (Facet::Length, factor_mm) = unit_factor(instances, unit_id, 0)? else {
            return None;
        };
        scale *= factor_mm.powi(exponent);
        total += exponent;
    }
    (total == dimension && scale.is_finite() && scale > 0.0).then_some(scale)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::geom::GeometryMapper;
    use crate::parser::Driver;
    use crate::write::StepWriteOptions;

    const FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('','3D') );\n\
#4=DERIVED_UNIT_ELEMENT(#1,3.);\n\
#5=DERIVED_UNIT((#4));\n\
#6=DERIVED_UNIT_ELEMENT(#1,2.);\n\
#7=DERIVED_UNIT((#6));\n\
#10=PRODUCT('p','part','',());\n\
#11=PRODUCT_DEFINITION_FORMATION('','',#10);\n\
#12=PRODUCT_DEFINITION('design','',#11,$);\n\
#13=PRODUCT_DEFINITION_SHAPE('','part shape',#12);\n\
#20=PROPERTY_DEFINITION('geometric validation property','part figures',#13);\n\
#21=MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(1000.),#5);\n\
#22=MEASURE_REPRESENTATION_ITEM('surface area measure',AREA_MEASURE(600.),#7);\n\
#23=CARTESIAN_POINT('centre point',(1.,2.,3.));\n\
#24=REPRESENTATION('figures',(#21,#22,#23),#3);\n\
#25=PROPERTY_DEFINITION_REPRESENTATION(#20,#24);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn reads_validation_properties_in_millimetres() {
        let mut driver = Driver::new();
        let mut mapper = GeometryMapper::new();
        driver.feed(FIXTURE.as_bytes(), &mut mapper).unwrap();
        driver.finish(&mut mapper).unwrap();
        let file = mapper.finalize().unwrap();
        assert_eq!(file.validation.properties.len(), 1);
        let record = &file.validation.properties[0];
        assert_eq!(record.pdr_entity, 25);
        assert_eq!(record.property_entity, 20);
        assert_eq!(record.representation_entity, 24);
        assert_eq!(record.target, ValidationTarget::ProductDefinitionShape(13));
        assert_eq!(record.product_definition, Some(12));
        assert_eq!(record.items.len(), 3);
        assert_eq!(
            record.items[0].quantity,
            ValidationQuantity::VolumeMm3(1000.0)
        );
        assert_eq!(
            record.items[1].quantity,
            ValidationQuantity::SurfaceAreaMm2(600.0)
        );
        assert_eq!(
            record.items[2].quantity,
            ValidationQuantity::CentroidMm(Point3::new(1.0, 2.0, 3.0))
        );
    }

    const INCH_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#1);\n\
#4=DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);\n\
#5=( CONVERSION_BASED_UNIT('INCH',#3) LENGTH_UNIT() NAMED_UNIT(#4) );\n\
#6=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#5,#2)) REPRESENTATION_CONTEXT('','3D') );\n\
#7=DERIVED_UNIT_ELEMENT(#5,3.);\n\
#8=DERIVED_UNIT((#7));\n\
#10=PRODUCT('p','part','',());\n\
#11=PRODUCT_DEFINITION_FORMATION('','',#10);\n\
#12=PRODUCT_DEFINITION('design','',#11,$);\n\
#13=PRODUCT_DEFINITION_SHAPE('','part shape',#12);\n\
#20=PROPERTY_DEFINITION('geometric validation property','part figures',#13);\n\
#21=MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(1.),#8);\n\
#23=CARTESIAN_POINT('centre point',(1.,2.,3.));\n\
#24=REPRESENTATION('figures',(#21,#23),#6);\n\
#25=PROPERTY_DEFINITION_REPRESENTATION(#20,#24);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    fn parse(text: &str) -> MappedFile {
        let mut driver = Driver::new();
        let mut mapper = GeometryMapper::new();
        driver.feed(text.as_bytes(), &mut mapper).unwrap();
        driver.finish(&mut mapper).unwrap();
        mapper.finalize().unwrap()
    }

    #[test]
    fn scales_validation_measures_and_centroids_from_inch_context() {
        let file = parse(INCH_FIXTURE);
        let record = &file.validation.properties[0];
        let ValidationQuantity::VolumeMm3(volume) = record.items[0].quantity else {
            panic!("expected volume");
        };
        let expected_volume = 25.4f64.powi(3);
        assert!((volume - expected_volume).abs() <= expected_volume * 1e-12);
        let ValidationQuantity::CentroidMm(centroid) = record.items[1].quantity else {
            panic!("expected centroid");
        };
        assert!((centroid - Point3::new(25.4, 50.8, 76.2)).norm() < 1e-9);
    }

    #[test]
    fn validation_writer_round_trips_source_records_with_external() {
        let file = parse(FIXTURE);
        let raw = crate::document::raw_entity_bodies(&file).unwrap();
        let written = crate::validation_write::write_validation_step_with_external(
            &file.validation,
            &StepWriteOptions::default(),
            &raw,
        )
        .unwrap();
        let back = parse(&written);
        assert_eq!(back.validation, file.validation);
    }

    #[test]
    fn validation_writer_standalone_emits_placeholders_and_values() {
        let file = parse(FIXTURE);
        let written = crate::validation_write::write_validation_step(
            &file.validation,
            &StepWriteOptions::default(),
        )
        .unwrap();
        let back = parse(&written);
        assert_eq!(back.validation.properties.len(), 1);
        assert_eq!(
            back.validation.properties[0].items[0].quantity,
            ValidationQuantity::VolumeMm3(1000.0)
        );
        assert_eq!(
            back.validation.properties[0].target,
            ValidationTarget::ProductDefinitionShape(13)
        );
        assert_eq!(back.validation.properties[0].product_definition, None);
    }

    #[test]
    fn validation_document_rewrite_updates_values_and_preserves_unknown_records() {
        let text = FIXTURE.replace(
            "ENDSEC;\nEND-ISO-10303-21;\n",
            "#99=FUTURE_RECORD('kept',#25);\nENDSEC;\nEND-ISO-10303-21;\n",
        );
        let mut file = parse(&text);
        file.validation.properties[0].items[0].quantity = ValidationQuantity::VolumeMm3(2000.0);
        file.validation.properties[0].description = Some("updated figures".to_string());
        let written = crate::document::write_document_with_domain(
            &file,
            crate::document::DocumentDomain::Validation,
            &StepWriteOptions::default(),
        )
        .unwrap();
        assert!(written.contains(
            "PROPERTY_DEFINITION('geometric validation property','updated figures',#13);"
        ));
        assert!(written.contains("VOLUME_MEASURE(2000.0)"));
        assert!(written.contains("#99=FUTURE_RECORD('kept',#25);"));
        let back = parse(&written);
        assert_eq!(back.validation, file.validation);
        assert!(back.entities.contains_key(&99));
    }
}
