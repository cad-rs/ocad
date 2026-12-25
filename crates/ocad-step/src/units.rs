//! STEP unit and uncertainty extraction (ISO 10303-41/43).
//!
//! Geometry values are converted into millimetres and radians at mapping
//! time. SI prefixes give the length factor in millimetres
//! (`SI_UNIT(.MILLI.,.METRE.)` → 1), a conversion-based unit multiplies its
//! measure value by the target unit's factor
//! (`CONVERSION_BASED_UNIT('INCH', 25.4 mm)` → 25.4), and plane angles
//! default to degrees when a representation context carries no plane-angle
//! unit (`π/180` default; files that declare radians resolve to 1). Without
//! any unit context the identity factors are kept.
//!
//! A file with several `GLOBAL_UNIT_ASSIGNED_CONTEXT` records resolves with
//! the context of the shape representation that carries the B-rep records
//! (solids or shell models); the last context's units are the fallback for
//! files whose representations name no B-rep items (single-context files
//! keep that fallback).

use crate::access::{keyword_has_group, number_of};
use crate::entity_table::EntityLookup;
use crate::parser::Param;

/// Length and plane-angle conversion factors of a mapped file.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FileUnits {
    /// Millimetres per file length unit.
    pub length_to_mm: f64,
    /// Radians per file plane angle unit.
    pub angle_to_rad: f64,
    /// Steradians per file solid angle unit.
    pub solid_angle_to_sr: f64,
    /// Kilograms per file mass unit.
    pub mass_to_kg: f64,
    /// Kelvins per file thermodynamic temperature unit.
    pub temperature_to_k: f64,
    /// Seconds per file time unit.
    pub time_to_s: f64,
}

impl Default for FileUnits {
    fn default() -> Self {
        Self {
            length_to_mm: 1.0,
            angle_to_rad: 1.0,
            solid_angle_to_sr: 1.0,
            mass_to_kg: 1.0,
            temperature_to_k: 1.0,
            time_to_s: 1.0,
        }
    }
}

/// Extracted units plus the file's distance uncertainty in millimetres.
#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub(crate) struct ExtractedUnits {
    /// Conversion factors applied to mapped geometry.
    pub units: FileUnits,
    /// Largest distance uncertainty stated by the file, in millimetres.
    pub uncertainty_mm: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Facet {
    Length,
    PlaneAngle,
    SolidAngle,
    Mass,
    Temperature,
    Time,
    Ratio,
    Other,
}

fn facet_of(keyword: &str) -> Facet {
    if keyword_has_group(keyword, "length_unit") {
        Facet::Length
    } else if keyword_has_group(keyword, "plane_angle_unit") {
        Facet::PlaneAngle
    } else if keyword_has_group(keyword, "solid_angle_unit") {
        Facet::SolidAngle
    } else if keyword_has_group(keyword, "mass_unit") {
        Facet::Mass
    } else if keyword_has_group(keyword, "thermodynamic_temperature_unit") {
        Facet::Temperature
    } else if keyword_has_group(keyword, "time_unit") {
        Facet::Time
    } else if keyword_has_group(keyword, "ratio_unit") {
        Facet::Ratio
    } else {
        Facet::Other
    }
}

/// Parameter count of each complex-instance group, derived from the
/// schema tables instead of a hand-maintained list: a group contributes
/// its own (non-inherited) attribute count to the concatenated parameter
/// list. Unit classes are integrated-resource definitions with identical
/// layouts in both schema editions, so one table serves every file.
fn group_arity(keyword: &str) -> Option<usize> {
    use std::collections::BTreeMap;
    use std::sync::OnceLock;
    static ARITY: OnceLock<BTreeMap<&'static str, usize>> = OnceLock::new();
    let arity = ARITY.get_or_init(|| {
        let schema = crate::schema::ap214();
        schema
            .entities
            .iter()
            .map(|entity| (entity.name, entity.own_attributes.len()))
            .collect()
    });
    arity.get(keyword).copied()
}

pub(crate) fn group_params<'a>(
    keyword: &str,
    params: &'a [Param],
    wanted: &str,
) -> Option<&'a [Param]> {
    crate::access::group_params_with(keyword, params, wanted, group_arity)
}

pub(crate) fn si_prefix(prefix: &str) -> Option<f64> {
    match prefix {
        "exa" => Some(1e18),
        "peta" => Some(1e15),
        "tera" => Some(1e12),
        "giga" => Some(1e9),
        "mega" => Some(1e6),
        "kilo" => Some(1e3),
        "hecto" => Some(1e2),
        "deca" => Some(1e1),
        "deci" => Some(1e-1),
        "centi" => Some(1e-2),
        "milli" => Some(1e-3),
        "micro" => Some(1e-6),
        "nano" => Some(1e-9),
        "pico" => Some(1e-12),
        "femto" => Some(1e-15),
        "atto" => Some(1e-18),
        _ => None,
    }
}

/// `(value, unit reference)` of a measure-with-unit record, simple or
/// complex.
fn measure_pair(params: &[Param]) -> Option<(f64, u64)> {
    let value = number_of(params.first()?)?;
    let unit = match params.get(1)? {
        Param::Reference(id) => *id,
        _ => return None,
    };
    Some((value, unit))
}

pub(crate) fn measure_record(entities: &impl EntityLookup, id: u64) -> Option<(f64, u64)> {
    let entity = entities.get(&id)?;
    if let Some(slice) = group_params(entity.keyword, &entity.params, "measure_with_unit") {
        return measure_pair(slice);
    }
    if !entity.keyword.contains('&')
        && (entity.keyword == "measure_with_unit" || entity.keyword.ends_with("_measure_with_unit"))
    {
        return measure_pair(&entity.params);
    }
    None
}

/// A unit's facet and factor into internal units: millimetres for length
/// units and radians for plane-angle units.
pub(crate) fn unit_factor(
    entities: &impl EntityLookup,
    id: u64,
    depth: usize,
) -> Option<(Facet, f64)> {
    if depth > 8 {
        return None;
    }
    let entity = entities.get(&id)?;
    let facet = facet_of(entity.keyword);
    if facet == Facet::Other {
        return None;
    }
    if keyword_has_group(entity.keyword, "si_unit") {
        let slice = group_params(entity.keyword, &entity.params, "si_unit")?;
        let prefix = match slice.first() {
            Some(Param::Enumeration(name)) => si_prefix(name)?,
            _ => 1.0,
        };
        let name = match slice.get(1) {
            Some(Param::Enumeration(name)) => &**name,
            _ => return None,
        };
        let factor = match (facet, name) {
            (Facet::Length, "metre") => prefix * 1000.0,
            (Facet::PlaneAngle, "radian") => prefix,
            (Facet::SolidAngle, "steradian") => prefix,
            (Facet::Mass, "gram") => prefix * 0.001,
            (Facet::Mass, "kilogram") => prefix,
            (Facet::Temperature, "kelvin") => prefix,
            (Facet::Time, "second") => prefix,
            (Facet::Ratio, "one") => prefix,
            _ => return None,
        };
        return (factor.is_finite() && factor > 0.0).then_some((facet, factor));
    }
    if keyword_has_group(entity.keyword, "conversion_based_unit") {
        let slice = group_params(entity.keyword, &entity.params, "conversion_based_unit")?;
        let measure_ref = match slice.get(1) {
            Some(Param::Reference(reference)) => *reference,
            _ => return None,
        };
        let (value, target_unit) = measure_record(entities, measure_ref)?;
        let (target_facet, target_factor) = unit_factor(entities, target_unit, depth + 1)?;
        if target_facet != facet {
            return None;
        }
        let factor = value * target_factor;
        return (factor.is_finite() && factor > 0.0).then_some((facet, factor));
    }
    None
}

/// Whether the entity is a shape representation (items plus a context), not
/// a representation *context* whose keyword also carries the suffix.
fn is_shape_rep(keyword: &str) -> bool {
    crate::access::is_shape_representation_keyword(keyword)
}

/// Whether the item entity is a B-rep record a solid or shell model is built
/// from.
pub(crate) fn is_brep_item(keyword: &str) -> bool {
    keyword == "manifold_solid_brep"
        || keyword == "brep_with_voids"
        || keyword == "faceted_brep"
        || keyword.ends_with("shell")
}

/// Extracts file units and the largest stated distance uncertainty.
pub(crate) fn extract(instances: &impl EntityLookup) -> ExtractedUnits {
    // Contexts in file order: (entity id, unit references).
    let mut contexts: Vec<(u64, Vec<u64>)> = Vec::new();
    for entity in instances.values() {
        let Some(slice) = group_params(
            entity.keyword,
            &entity.params,
            "global_unit_assigned_context",
        ) else {
            continue;
        };
        let units = slice.first().and_then(|param| match param {
            Param::List(items) => Some(
                items
                    .iter()
                    .filter_map(|item| match item {
                        Param::Reference(id) => Some(*id),
                        _ => None,
                    })
                    .collect::<Vec<_>>(),
            ),
            _ => None,
        });
        if let Some(units) = units
            && !units.is_empty()
        {
            contexts.push((entity.id, units));
        }
    }
    // The context of the shape representation carrying the B-rep records
    // decides; without one, the last context in file order.
    let mut preferred: Option<u64> = None;
    'reps: for entity in instances.values() {
        if !is_shape_rep(entity.keyword) {
            continue;
        }
        let items = match entity.params.get(1) {
            Some(Param::List(items)) => items,
            _ => continue,
        };
        let context = match entity.params.get(2) {
            Some(Param::Reference(id)) => *id,
            _ => continue,
        };
        for item in items {
            let Param::Reference(id) = item else {
                continue;
            };
            if instances
                .get(id)
                .is_some_and(|record| is_brep_item(record.keyword))
            {
                preferred = Some(context);
                break 'reps;
            }
        }
    }
    let selected = contexts
        .iter()
        .rev()
        .find(|(id, _)| preferred.is_some_and(|picked| picked == *id))
        .or_else(|| contexts.last());
    let mut units = FileUnits::default();
    if let Some((_, context_units)) = selected {
        let mut length_to_mm = 1.0;
        let mut angle_to_rad = std::f64::consts::PI / 180.0;
        let mut solid_angle_to_sr = 1.0;
        let mut mass_to_kg = 1.0;
        let mut temperature_to_k = 1.0;
        let mut time_to_s = 1.0;
        for unit_id in context_units {
            if let Some((facet, factor)) = unit_factor(instances, *unit_id, 0) {
                match facet {
                    Facet::Length => length_to_mm = factor,
                    Facet::PlaneAngle => angle_to_rad = factor,
                    Facet::SolidAngle => solid_angle_to_sr = factor,
                    Facet::Mass => mass_to_kg = factor,
                    Facet::Temperature => temperature_to_k = factor,
                    Facet::Time => time_to_s = factor,
                    Facet::Ratio | Facet::Other => {}
                }
            }
        }
        units = FileUnits {
            length_to_mm,
            angle_to_rad,
            solid_angle_to_sr,
            mass_to_kg,
            temperature_to_k,
            time_to_s,
        };
    }
    let mut uncertainty_mm: Option<f64> = None;
    for entity in instances.values() {
        let pair = group_params(
            entity.keyword,
            &entity.params,
            "uncertainty_measure_with_unit",
        )
        .and_then(measure_pair);
        let Some((value, unit_id)) = pair else {
            continue;
        };
        let factor = unit_factor(instances, unit_id, 0)
            .filter(|(facet, _)| *facet == Facet::Length)
            .map(|(_, factor)| factor)
            .unwrap_or(units.length_to_mm);
        let mm = value * factor;
        if mm.is_finite() && mm > 0.0 {
            uncertainty_mm = Some(uncertainty_mm.map_or(mm, |old: f64| old.max(mm)));
        }
    }
    ExtractedUnits {
        units,
        uncertainty_mm,
    }
}

#[cfg(test)]
#[test]
fn schema_derived_group_arity_matches_the_hand_values() {
    // The old hand-maintained table, with two semantic corrections: a
    // complex-instance group contributes only the attributes declared
    // in that group (Part 21 writes inherited attributes in the
    // declaring group), so shape_representation contributes 0 and
    // uncertainty_measure_with_unit contributes 2 rather than the
    // simple serialization counts the old table carried; representation
    // keeps 3 because this edition declares `name` on representation.
    let expected: &[(&str, usize)] = &[
        ("length_unit", 0),
        ("plane_angle_unit", 0),
        ("solid_angle_unit", 0),
        ("measure_representation_item", 0),
        ("length_measure_with_unit", 0),
        ("derived_unit", 1),
        ("named_unit", 1),
        ("representation_item", 1),
        ("qualified_representation_item", 1),
        ("cartesian_point", 1),
        ("derived_unit_element", 2),
        ("si_unit", 2),
        ("conversion_based_unit", 2),
        ("measure_with_unit", 2),
        ("representation_context", 2),
        ("global_unit_assigned_context", 1),
        ("global_uncertainty_assigned_context", 1),
        ("geometric_representation_context", 1),
        ("representation", 3),
        ("shape_representation", 0),
        ("uncertainty_measure_with_unit", 2),
    ];
    for (keyword, arity) in expected {
        assert_eq!(
            group_arity(keyword),
            Some(*arity),
            "arity drift for {keyword}"
        );
    }
    // Groups the old table did not know resolve now: the schema knows
    // every own-attribute layout.
    assert_eq!(group_arity("colour_rgb"), Some(3));
    assert_eq!(group_arity("organization"), Some(3));
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::parser::Entity;
    use std::collections::BTreeMap;

    fn entity(id: u64, keyword: &'static str, params: Vec<Param>) -> (u64, Entity) {
        (
            id,
            Entity {
                id,
                keyword,
                params: params.into(),
            },
        )
    }

    fn si_unit(
        id: u64,
        facet: &str,
        prefix: Option<&'static str>,
        name: &'static str,
    ) -> (u64, Entity) {
        let keyword = match facet {
            "length" => "length_unit&named_unit&si_unit",
            "angle" => "named_unit&plane_angle_unit&si_unit",
            _ => "named_unit&si_unit&solid_angle_unit",
        };
        let prefix = match prefix {
            Some(p) => Param::Enumeration(p),
            None => Param::Unset,
        };
        // All three spellings place NAMED_UNIT(*) first and SI_UNIT's two
        // attributes next, so the concatenated parameter list is the same.
        entity(
            id,
            keyword,
            vec![Param::Derived, prefix, Param::Enumeration(name)],
        )
    }

    #[test]
    fn non_geometric_units_extract_factors() {
        let mut instances = BTreeMap::new();
        let unit =
            |id: u64, keyword: &'static str, prefix: Option<&'static str>, name: &'static str| {
                (
                    id,
                    Entity {
                        id,
                        keyword,
                        params: vec![
                            Param::Derived,
                            prefix.map_or(Param::Unset, Param::Enumeration),
                            Param::Enumeration(name),
                        ]
                        .into(),
                    },
                )
            };
        for (id, entity) in [
            unit(1, "mass_unit&named_unit&si_unit", Some("milli"), "gram"),
            unit(
                2,
                "named_unit&si_unit&thermodynamic_temperature_unit",
                None,
                "kelvin",
            ),
            unit(3, "named_unit&si_unit&time_unit", Some("milli"), "second"),
            unit(4, "length_unit&named_unit&si_unit", Some("milli"), "metre"),
        ] {
            instances.insert(id, entity);
        }
        let context = Entity {
            id: 5,
            keyword: "geometric_representation_context&global_unit_assigned_context&representation_context",
            params: vec![
                Param::Int(3),
                Param::List(
                    vec![
                        Param::Reference(1),
                        Param::Reference(2),
                        Param::Reference(3),
                        Param::Reference(4),
                    ]
                    .into(),
                ),
                Param::Str("".into()),
                Param::Str("3D".into()),
            ]
            .into(),
        };
        instances.insert(5, context);
        let extracted = extract(&instances);
        assert!((extracted.units.mass_to_kg - 1e-6).abs() < 1e-15);
        assert!((extracted.units.temperature_to_k - 1.0).abs() < 1e-15);
        assert!((extracted.units.time_to_s - 1e-3).abs() < 1e-15);
        assert!((extracted.units.length_to_mm - 1.0).abs() < 1e-15);
    }

    #[test]
    fn si_metre_and_radian_units_resolve() {
        let mut instances = BTreeMap::new();
        for (id, entity) in [
            si_unit(1, "length", Some("milli"), "metre"),
            si_unit(2, "angle", None, "radian"),
            si_unit(3, "solid", None, "steradian"),
        ] {
            instances.insert(id, entity);
        }
        let context = Entity {
            id: 4,
            keyword: "geometric_representation_context&global_unit_assigned_context&representation_context",
            params: vec![
                Param::Int(3),
                Param::List(
                    vec![
                        Param::Reference(1),
                        Param::Reference(2),
                        Param::Reference(3),
                    ]
                    .into(),
                ),
                Param::Str("".into()),
                Param::Str("3D".into()),
            ]
            .into(),
        };
        instances.insert(4, context);
        let extracted = extract(&instances);
        assert!((extracted.units.length_to_mm - 1.0).abs() < 1e-12);
        assert!((extracted.units.angle_to_rad - 1.0).abs() < 1e-12);
        assert_eq!(extracted.uncertainty_mm, None);
    }

    #[test]
    fn conversion_based_inch_and_degree_and_uncertainty_resolve() {
        let mut instances = BTreeMap::new();
        for (id, entity) in [
            si_unit(1, "length", Some("milli"), "metre"),
            si_unit(2, "angle", None, "radian"),
        ] {
            instances.insert(id, entity);
        }
        instances.insert(
            3,
            Entity {
                id: 3,
                keyword: "length_measure_with_unit",
                params: vec![
                    Param::Typed(
                        "length_measure".to_string().into(),
                        Box::new(Param::Real(25.4)),
                    ),
                    Param::Reference(1),
                ]
                .into(),
            },
        );
        instances.insert(
            4,
            Entity {
                id: 4,
                keyword: "conversion_based_unit&length_unit&named_unit",
                params: vec![
                    Param::Str("INCH".into()),
                    Param::Reference(3),
                    Param::Derived,
                ]
                .into(),
            },
        );
        instances.insert(
            5,
            Entity {
                id: 5,
                keyword: "plane_angle_measure_with_unit",
                params: vec![
                    Param::Typed(
                        "plane_angle_measure".to_string().into(),
                        Box::new(Param::Real(std::f64::consts::PI / 180.0)),
                    ),
                    Param::Reference(2),
                ]
                .into(),
            },
        );
        instances.insert(
            6,
            Entity {
                id: 6,
                keyword: "conversion_based_unit&named_unit&plane_angle_unit",
                params: vec![
                    Param::Str("DEGREE".into()),
                    Param::Reference(5),
                    Param::Derived,
                ]
                .into(),
            },
        );
        instances.insert(
            7,
            Entity {
                id: 7,
                keyword: "uncertainty_measure_with_unit",
                params: vec![
                    Param::Typed(
                        "length_measure".to_string().into(),
                        Box::new(Param::Real(1e-6)),
                    ),
                    Param::Reference(4),
                    Param::Str("".into()),
                    Param::Str("".into()),
                ]
                .into(),
            },
        );
        instances.insert(
            8,
            Entity {
                id: 8,
                keyword: "geometric_representation_context&global_uncertainty_assigned_context&global_unit_assigned_context&representation_context",
                params: vec![
                    Param::Int(3),
                    Param::List(vec![Param::Reference(7)].into()),
                    Param::List(vec![Param::Reference(4), Param::Reference(6)].into()),
                    Param::Str("".into()),
                    Param::Str("3D".into()),
                ].into(),
            },
        );
        let extracted = extract(&instances);
        assert!(
            (extracted.units.length_to_mm - 25.4).abs() < 1e-12,
            "got {:?}",
            extracted.units
        );
        assert!((extracted.units.angle_to_rad - std::f64::consts::PI / 180.0).abs() < 1e-12);
        let uncertainty = extracted.uncertainty_mm.unwrap();
        assert!((uncertainty - 25.4e-6).abs() < 1e-12);
    }

    #[test]
    fn absent_context_keeps_identity_factors() {
        let mut instances = BTreeMap::new();
        instances.insert(1, entity(1, "cartesian_point", vec![]).1);
        let extracted = extract(&instances);
        assert_eq!(
            extracted.units,
            FileUnits {
                length_to_mm: 1.0,
                angle_to_rad: 1.0,
                ..FileUnits::default()
            }
        );
        assert_eq!(extracted.uncertainty_mm, None);
    }

    /// A context entity (degree angle implied) plus its length unit
    /// records. A unitary `length_factor` is the millimetre; anything else is
    /// an inch conversion over a centi-metre base (2.54 cm = 25.4 mm).
    fn unit_context(
        id: u64,
        length_id: u64,
        length_factor: f64,
    ) -> ((u64, Entity), Vec<(u64, Entity)>) {
        let length_units: Vec<(u64, Entity)> = if (length_factor - 1.0).abs() < 1e-12 {
            vec![si_unit(length_id, "length", Some("milli"), "metre")]
        } else {
            vec![
                si_unit(length_id, "length", Some("centi"), "metre"),
                entity(
                    length_id + 100,
                    "length_measure_with_unit",
                    vec![
                        // The centi-metre base makes the measure a tenth of
                        // the millimetre factor (2.54 cm = 25.4 mm).
                        Param::Typed(
                            "length_measure".to_string().into(),
                            Box::new(Param::Real(length_factor / 10.0)),
                        ),
                        Param::Reference(length_id),
                    ],
                ),
                entity(
                    length_id + 101,
                    "conversion_based_unit&length_unit&named_unit",
                    vec![
                        Param::Str("INCH".into()),
                        Param::Reference(length_id + 100),
                        Param::Derived,
                    ],
                ),
            ]
        };
        let context = entity(
            id,
            "geometric_representation_context&global_unit_assigned_context&representation_context",
            vec![
                Param::Int(3),
                Param::List(
                    length_units
                        .iter()
                        .map(|(unit_id, _)| Param::Reference(*unit_id))
                        .collect(),
                ),
                Param::Str("".into()),
                Param::Str("3D".into()),
            ],
        )
        .1;
        ((id, context), length_units)
    }

    #[test]
    fn the_brep_representation_context_wins_over_a_later_context() {
        // The NIST geometry-only files declare the solid in an inch context
        // (over a centi-metre base) first and a millimetre context second;
        // the solid's representation must decide, not the file order.
        let mut instances = BTreeMap::new();
        let ((ctx_a, ctx_a_entity), units_a) = unit_context(42, 38, 25.4);
        let ((ctx_b, ctx_b_entity), units_b) = unit_context(73, 69, 1.0);
        for (id, record) in units_a.into_iter().chain(units_b) {
            instances.insert(id, record);
        }
        instances.insert(ctx_a, ctx_a_entity);
        instances.insert(ctx_b, ctx_b_entity);
        let shell = entity(7819, "closed_shell", vec![Param::Str("".into())]).1;
        let solid = entity(
            7820,
            "manifold_solid_brep",
            vec![Param::Str("Solid1".into()), Param::Reference(7819)],
        )
        .1;
        let rep = entity(
            7830,
            "advanced_brep_shape_representation",
            vec![
                Param::Str("ABSR".into()),
                Param::List(vec![Param::Reference(7820)].into()),
                Param::Reference(42),
            ],
        )
        .1;
        for (id, record) in [(7819, shell), (7820, solid), (7830, rep)] {
            instances.insert(id, record);
        }
        let extracted = extract(&instances);
        assert!(
            (extracted.units.length_to_mm - 25.4).abs() < 1e-12,
            "got {:?}",
            extracted.units
        );
    }

    #[test]
    fn without_a_brep_item_the_last_context_still_wins() {
        let mut instances = BTreeMap::new();
        let ((ctx_a, ctx_a_entity), units_a) = unit_context(42, 38, 25.4);
        let ((ctx_b, ctx_b_entity), units_b) = unit_context(73, 69, 1.0);
        for (id, record) in units_a.into_iter().chain(units_b) {
            instances.insert(id, record);
        }
        instances.insert(ctx_a, ctx_a_entity);
        instances.insert(ctx_b, ctx_b_entity);
        let point = entity(43, "cartesian_point", vec![]).1;
        let rep = entity(
            47,
            "shape_representation",
            vec![
                Param::Str("".into()),
                Param::List(vec![Param::Reference(43)].into()),
                Param::Reference(42),
            ],
        )
        .1;
        for (id, record) in [(43, point), (47, rep)] {
            instances.insert(id, record);
        }
        let extracted = extract(&instances);
        assert!((extracted.units.length_to_mm - 1.0).abs() < 1e-12);
    }
}
