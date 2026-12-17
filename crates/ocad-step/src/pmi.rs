//! Semantic PMI extraction: dimensions, geometric tolerances, datums and
//! annotation planes recovered from AP242/AP214 STEP records.
//!
//! The extractor follows the reference reader's GDT and annotation-plane
//! chains: dimensions resolve through
//! `DIMENSIONAL_CHARACTERISTIC_REPRESENTATION` -> `SHAPE_DIMENSION_REPRESENTATION`
//! items and `PLUS_MINUS_TOLERANCE` / `TOLERANCE_VALUE`; geometric tolerances
//! resolve their magnitude measure, datum-system references, modifiers and
//! tolerance-zone chain; datums resolve through
//! `SHAPE_ASPECT_RELATIONSHIP` and `FEATURE_FOR_DATUM_TARGET_RELATIONSHIP`;
//! annotation planes resolve through `DRAUGHTING_MODEL_ITEM_ASSOCIATION`
//! links whose name carries the PMI presentation phrase. Attachment anchors
//! resolve the identified edge or face geometry, and every length measure is
//! scaled to millimetres through its cited unit entity.

use std::collections::BTreeMap;

use nalgebra::{Point3, Vector3};

use crate::geom::{MappedFile, MappedPoint};
use crate::parser::{Entity, Param};
use crate::units::{Facet, group_params, unit_factor};

/// A resolved PMI plane frame: origin, normal and reference direction.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PmiFrame {
    /// Placement origin in millimetres.
    pub origin: Point3<f64>,
    /// Unit plane normal.
    pub normal: Vector3<f64>,
    /// Unit reference direction in the plane.
    pub x_direction: Vector3<f64>,
}

/// The geometry anchor of a PMI shape aspect: the identified item and its
/// resolved edge endpoints and/or face vertex centroid, in millimetres.
#[derive(Debug, Clone, PartialEq)]
pub struct PmiAttachment {
    /// `SHAPE_ASPECT` entity id.
    pub shape_aspect: u64,
    /// Identified geometric item entity id.
    pub identified_item: u64,
    /// Edge endpoint coordinates in written order, when an edge resolves.
    pub edge_vertices: Option<(Point3<f64>, Point3<f64>)>,
    /// Mean of boundary edge endpoints, when a face resolves.
    pub face_centroid: Option<Point3<f64>>,
}

/// One semantic dimension recovered from the file.
#[derive(Debug, Clone, PartialEq)]
pub struct PmiDimension {
    /// Dimension characteristic entity id (`DIMENSIONAL_SIZE` / location).
    pub entity_id: u64,
    /// Characteristic name (dimension type carrier).
    pub name: Option<String>,
    /// Whether the characteristic is a `DIMENSIONAL_LOCATION`.
    pub is_location: bool,
    /// Nominal value in millimetres.
    pub nominal_mm: Option<f64>,
    /// Upper deviation magnitude in millimetres from plus/minus tolerance.
    pub upper_deviation_mm: Option<f64>,
    /// Lower deviation magnitude in millimetres from plus/minus tolerance.
    pub lower_deviation_mm: Option<f64>,
    /// Upper absolute limit in millimetres, when written.
    pub upper_limit_mm: Option<f64>,
    /// Lower absolute limit in millimetres, when written.
    pub lower_limit_mm: Option<f64>,
    /// Attachment anchors in referenced shape-aspect order.
    pub attachments: Vec<PmiAttachment>,
}

/// Geometric tolerance kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ToleranceKind {
    /// Angularity tolerance.
    Angularity,
    /// Circular runout tolerance.
    CircularRunout,
    /// Roundness (circularity) tolerance.
    Roundness,
    /// Coaxiality tolerance.
    Coaxiality,
    /// Concentricity tolerance.
    Concentricity,
    /// Cylindricity tolerance.
    Cylindricity,
    /// Flatness tolerance.
    Flatness,
    /// Parallelism tolerance.
    Parallelism,
    /// Perpendicularity tolerance.
    Perpendicularity,
    /// Position tolerance.
    Position,
    /// Line profile tolerance.
    LineProfile,
    /// Surface profile tolerance.
    SurfaceProfile,
    /// Straightness tolerance.
    Straightness,
    /// Symmetry tolerance.
    Symmetry,
    /// Total runout tolerance.
    TotalRunout,
}

impl ToleranceKind {
    fn from_token(token: &str) -> Option<Self> {
        Some(match token {
            "angularity_tolerance" => Self::Angularity,
            "circular_runout_tolerance" => Self::CircularRunout,
            "roundness_tolerance" => Self::Roundness,
            "coaxiality_tolerance" => Self::Coaxiality,
            "concentricity_tolerance" => Self::Concentricity,
            "cylindricity_tolerance" => Self::Cylindricity,
            "flatness_tolerance" => Self::Flatness,
            "parallelism_tolerance" => Self::Parallelism,
            "perpendicularity_tolerance" => Self::Perpendicularity,
            "position_tolerance" => Self::Position,
            "line_profile_tolerance" => Self::LineProfile,
            "surface_profile_tolerance" => Self::SurfaceProfile,
            "straightness_tolerance" => Self::Straightness,
            "symmetry_tolerance" => Self::Symmetry,
            "total_runout_tolerance" => Self::TotalRunout,
            _ => return None,
        })
    }
}

/// Material-requirement modifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MaterialRequirement {
    /// Maximum material requirement / condition.
    Maximum,
    /// Least material requirement / condition.
    Least,
}

/// Tolerance-zone shape modifier.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ZoneShape {
    /// Cylindrical or circular zone.
    Diameter,
    /// Spherical zone.
    SphericalDiameter,
}

/// One tolerance-zone definition.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ZoneDefinition {
    /// Projected zone definition with its projection length in millimetres.
    Projected {
        /// Projection length in millimetres.
        length_mm: Option<f64>,
    },
    /// Runout zone definition with its aperture angle in degrees.
    Runout {
        /// Aperture angle in degrees.
        angle_deg: Option<f64>,
    },
}

/// One datum reference of a geometric tolerance.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PmiDatumReference {
    /// `DATUM` entity id.
    pub datum: u64,
    /// Datum identification label.
    pub identification: Option<String>,
}

/// One semantic geometric tolerance recovered from the file.
#[derive(Debug, Clone, PartialEq)]
pub struct PmiGeometricTolerance {
    /// Tolerance entity id.
    pub entity_id: u64,
    /// Tolerance kind.
    pub kind: ToleranceKind,
    /// Tolerance magnitude in millimetres.
    pub value_mm: Option<f64>,
    /// Material requirement modifier, when present.
    pub material_requirement: Option<MaterialRequirement>,
    /// Other modifier tokens, uppercase without dot delimiters.
    pub other_modifiers: Vec<String>,
    /// Maximum tolerance value in millimetres, when present.
    pub max_value_mm: Option<f64>,
    /// Tolerance-zone shape, when a zone targets this tolerance.
    pub zone_shape: Option<ZoneShape>,
    /// Tolerance-zone definition, when present.
    pub zone_definition: Option<ZoneDefinition>,
    /// Referenced datums in compartment order.
    pub datum_references: Vec<PmiDatumReference>,
    /// Attachment anchors of the toleranced shape aspect.
    pub attachments: Vec<PmiAttachment>,
}

/// Datum-target specifics of a datum.
#[derive(Debug, Clone, PartialEq)]
pub struct PmiDatumTarget {
    /// Target feature entity id (`PLACED_DATUM_TARGET_FEATURE` / `DATUM_TARGET`).
    pub feature_entity_id: u64,
    /// Target-kind token (point / line / rectangle / circle / area ...).
    pub kind_token: Option<String>,
    /// Target number.
    pub number: Option<u32>,
    /// Target length or diameter in millimetres.
    pub length_mm: Option<f64>,
    /// Target width in millimetres.
    pub width_mm: Option<f64>,
    /// Orientation axis frame, when present.
    pub axis: Option<PmiFrame>,
}

/// One semantic datum recovered from the file.
#[derive(Debug, Clone, PartialEq)]
pub struct PmiDatum {
    /// `DATUM` entity id.
    pub entity_id: u64,
    /// Datum identification label.
    pub identification: Option<String>,
    /// Attachment anchors of the linked datum feature(s).
    pub attachments: Vec<PmiAttachment>,
    /// Placed datum-target specifics linked to this datum, in feature order.
    pub targets: Vec<PmiDatumTarget>,
}

/// One annotation-plane association recovered from the file.
#[derive(Debug, Clone, PartialEq)]
pub struct PmiAnnotationPlane {
    /// Owning PMI entity id (dimension/tolerance/datum).
    pub owner_entity_id: u64,
    /// Plane origin in millimetres.
    pub origin: Point3<f64>,
    /// Unit plane normal.
    pub normal: Vector3<f64>,
    /// Unit reference direction in the plane.
    pub x_direction: Vector3<f64>,
}

/// All semantic PMI records extracted from one file.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PmiModel {
    /// Semantic dimensions in entity-id order.
    pub dimensions: Vec<PmiDimension>,
    /// Semantic geometric tolerances in entity-id order.
    pub geometric_tolerances: Vec<PmiGeometricTolerance>,
    /// Semantic datums in entity-id order.
    pub datums: Vec<PmiDatum>,
    /// Annotation-plane associations in association order.
    pub annotation_planes: Vec<PmiAnnotationPlane>,
}

impl MappedFile {
    /// Semantic PMI extracted from this file.
    pub fn pmi(&self) -> &PmiModel {
        &self.pmi
    }
}

fn has_group(entity: &Entity, name: &str) -> bool {
    entity.keyword.split('&').any(|group| group == name)
}

fn group_arity(group: &str) -> Option<usize> {
    Some(match group {
        "geometric_tolerance" => 4,
        "geometric_tolerance_with_datum_reference" => 1,
        "geometric_tolerance_with_modifiers" => 1,
        "geometric_tolerance_with_maximum_tolerance" => 1,
        "geometric_tolerance_with_defined_unit" => 1,
        "geometric_tolerance_with_defined_area_unit" => 2,
        "modified_geometric_tolerance" => 1,
        "unequally_disposed_geometric_tolerance" => 1,
        "angularity_tolerance"
        | "circular_runout_tolerance"
        | "coaxiality_tolerance"
        | "concentricity_tolerance"
        | "cylindricity_tolerance"
        | "flatness_tolerance"
        | "line_profile_tolerance"
        | "parallelism_tolerance"
        | "perpendicularity_tolerance"
        | "position_tolerance"
        | "roundness_tolerance"
        | "straightness_tolerance"
        | "surface_profile_tolerance"
        | "symmetry_tolerance"
        | "total_runout_tolerance" => 0,
        "length_measure_with_unit"
        | "plane_angle_measure_with_unit"
        | "area_measure_with_unit"
        | "volume_measure_with_unit"
        | "solid_angle_measure_with_unit"
        | "mass_measure_with_unit"
        | "measure_representation_item"
        | "geometric_representation_item" => 0,
        "measure_with_unit" => 2,
        "representation_item" | "qualified_representation_item" => 1,
        _ => return None,
    })
}

fn group_slice<'a>(entity: &'a Entity, wanted: &str) -> Option<&'a [Param]> {
    if !entity.keyword.contains('&') {
        return (entity.keyword == wanted).then_some(entity.params.as_slice());
    }
    let mut offset = 0usize;
    for group in entity.keyword.split('&') {
        let arity = group_arity(group)?;
        let end = offset.checked_add(arity)?;
        let slice = entity.params.get(offset..end)?;
        if group == wanted {
            return Some(slice);
        }
        offset = end;
    }
    None
}

fn number(param: &Param) -> Option<f64> {
    match param {
        Param::Real(value) => Some(*value),
        Param::Int(value) => Some(*value as f64),
        Param::Typed(_, inner) => number(inner),
        _ => None,
    }
}

fn reference(param: &Param) -> Option<u64> {
    match param {
        Param::Reference(id) => Some(*id),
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

fn references_of(param: &Param) -> Vec<u64> {
    let mut out = Vec::new();
    collect_references(param, &mut out);
    out
}

fn collect_enumerations(param: &Param, out: &mut Vec<String>) {
    match param {
        Param::Enumeration(token) => out.push(token.to_ascii_uppercase()),
        Param::List(items) => {
            for item in items {
                collect_enumerations(item, out);
            }
        }
        Param::Typed(_, inner) => collect_enumerations(inner, out),
        _ => {}
    }
}

fn first_string(params: &[Param]) -> Option<String> {
    for param in params {
        if let Param::Str(value) = param
            && !value.is_empty()
        {
            return Some(value.clone());
        }
    }
    None
}

fn string_at(params: &[Param], index: usize) -> Option<String> {
    match params.get(index) {
        Some(Param::Str(value)) if !value.is_empty() => Some(value.clone()),
        _ => None,
    }
}

fn length_factor(entities: &BTreeMap<u64, Entity>, unit: u64) -> f64 {
    match unit_factor(entities, unit, 0) {
        Some((Facet::Length, factor)) => factor,
        _ => 1.0,
    }
}

fn angle_factor(entities: &BTreeMap<u64, Entity>, unit: u64) -> f64 {
    if let Some((Facet::PlaneAngle, factor)) = unit_factor(entities, unit, 0) {
        return factor;
    }
    // The reference reader accepts any SI angular carrier, including the
    // metre-name fallback emitted for a plane-angle measure.
    let Some(entity) = entities.get(&unit) else {
        return 1.0;
    };
    if !has_group(entity, "plane_angle_unit") {
        return 1.0;
    }
    let Some(slice) = group_params(&entity.keyword, &entity.params, "si_unit") else {
        return 1.0;
    };
    let prefix = match slice.first() {
        Some(Param::Enumeration(prefix)) => match prefix.as_str() {
            "exa" => 1e18,
            "peta" => 1e15,
            "tera" => 1e12,
            "giga" => 1e9,
            "mega" => 1e6,
            "kilo" => 1e3,
            "hecto" => 1e2,
            "deca" => 10.0,
            "deci" => 1e-1,
            "centi" => 1e-2,
            "milli" => 1e-3,
            "micro" => 1e-6,
            "nano" => 1e-9,
            _ => 1.0,
        },
        _ => 1.0,
    };
    let name = match slice.get(1) {
        Some(Param::Enumeration(name)) => name.as_str(),
        _ => return 1.0,
    };
    if matches!(name, "metre" | "radian" | "steradian") {
        prefix
    } else {
        1.0
    }
}

fn measure_raw_and_unit(params: &[Param]) -> Option<(f64, Option<u64>)> {
    let value = number(params.first()?)?;
    let unit = match params.get(1) {
        Some(Param::Reference(id)) => Some(*id),
        _ => None,
    };
    Some((value, unit))
}

fn length_measure_params(entities: &BTreeMap<u64, Entity>, params: &[Param]) -> Option<f64> {
    let (value, unit) = measure_raw_and_unit(params)?;
    let factor = unit.map_or(1.0, |unit| length_factor(entities, unit));
    Some(value * factor)
}

fn angle_measure_params(entities: &BTreeMap<u64, Entity>, params: &[Param]) -> Option<f64> {
    let (value, unit) = measure_raw_and_unit(params)?;
    let factor = unit.map_or(1.0, |unit| angle_factor(entities, unit));
    Some(value * factor * 180.0 / std::f64::consts::PI)
}

/// Resolve a `*_MEASURE_WITH_UNIT` record id to millimetres.
fn measure_record_mm(entities: &BTreeMap<u64, Entity>, id: u64) -> Option<f64> {
    let entity = entities.get(&id)?;
    if entity.keyword.contains('&') {
        let slice = group_slice(entity, "measure_with_unit")?;
        length_measure_params(entities, slice)
    } else if entity.keyword.ends_with("measure_with_unit") {
        length_measure_params(entities, &entity.params)
    } else {
        None
    }
}

/// Resolve a measure record id to an angle in degrees.
fn measure_record_deg(entities: &BTreeMap<u64, Entity>, id: u64) -> Option<f64> {
    let entity = entities.get(&id)?;
    if entity.keyword.contains('&') {
        let slice = group_slice(entity, "measure_with_unit")?;
        angle_measure_params(entities, slice)
    } else if entity.keyword.ends_with("measure_with_unit") {
        angle_measure_params(entities, &entity.params)
    } else {
        None
    }
}

/// A measure representation item's name and millimetre value.
fn measure_item_value_mm(entities: &BTreeMap<u64, Entity>, id: u64) -> Option<(String, f64)> {
    let entity = entities.get(&id)?;
    if entity.keyword.contains('&') {
        let name = group_slice(entity, "representation_item")
            .and_then(|slice| slice.first())
            .and_then(|param| match param {
                Param::Str(value) => Some(value.clone()),
                _ => None,
            })
            .unwrap_or_default();
        let slice = group_slice(entity, "measure_with_unit")?;
        let value = length_measure_params(entities, slice)?;
        return Some((name, value));
    }
    if entity.keyword == "measure_representation_item" {
        let name = match entity.params.first() {
            Some(Param::Str(value)) => value.clone(),
            _ => String::new(),
        };
        let value = number(entity.params.get(1)?)?;
        let factor = match entity.params.get(2) {
            Some(Param::Reference(unit)) => length_factor(entities, *unit),
            _ => 1.0,
        };
        return Some((name, value * factor));
    }
    if entity.keyword.ends_with("measure_with_unit") {
        let value = length_measure_params(entities, &entity.params)?;
        return Some((String::new(), value));
    }
    None
}

fn measure_param_mm(
    entities: &BTreeMap<u64, Entity>,
    fallback_length: f64,
    param: Option<&Param>,
) -> Option<f64> {
    match param? {
        Param::Reference(id) => measure_record_mm(entities, *id),
        other => number(other).map(|value| value * fallback_length),
    }
}

fn tolerance_kind(entity: &Entity) -> Option<ToleranceKind> {
    for group in entity.keyword.split('&') {
        if group.ends_with("_tolerance") && !group.starts_with("geometric_tolerance") {
            if let Some(kind) = ToleranceKind::from_token(group) {
                return Some(kind);
            }
        }
    }
    None
}

struct ParsedTolerance<'a> {
    kind: ToleranceKind,
    magnitude: Option<&'a Param>,
    aspect: u64,
    datum_system_refs: Vec<u64>,
    modifiers: Vec<String>,
    max_value: Option<&'a Param>,
}

fn parse_tolerance(entity: &Entity) -> Option<ParsedTolerance<'_>> {
    let kind = tolerance_kind(entity)?;
    if entity.keyword.contains('&') {
        let base = group_slice(entity, "geometric_tolerance")?;
        let magnitude = base.get(2);
        let aspect = reference(base.get(3)?)?;
        let mut datum_system_refs = Vec::new();
        if let Some(slice) = group_slice(entity, "geometric_tolerance_with_datum_reference")
            && let Some(param) = slice.first()
        {
            datum_system_refs = references_of(param);
        }
        let mut modifiers = Vec::new();
        for group in [
            "geometric_tolerance_with_modifiers",
            "modified_geometric_tolerance",
        ] {
            if let Some(slice) = group_slice(entity, group) {
                for param in slice {
                    collect_enumerations(param, &mut modifiers);
                }
            }
        }
        let max_value = group_slice(entity, "geometric_tolerance_with_maximum_tolerance")
            .and_then(|slice| slice.first());
        Some(ParsedTolerance {
            kind,
            magnitude,
            aspect,
            datum_system_refs,
            modifiers,
            max_value,
        })
    } else {
        let params = &entity.params;
        let magnitude = params.get(2);
        let aspect = reference(params.get(3)?)?;
        let datum_system_refs = params.get(4).map(references_of).unwrap_or_default();
        Some(ParsedTolerance {
            kind,
            magnitude,
            aspect,
            datum_system_refs,
            modifiers: Vec::new(),
            max_value: None,
        })
    }
}

fn datum_identification(entities: &BTreeMap<u64, Entity>, datum: u64) -> Option<String> {
    let entity = entities.get(&datum)?;
    (entity.keyword == "datum")
        .then(|| string_at(&entity.params, 4))
        .flatten()
}

fn resolve_datum_references(
    entities: &BTreeMap<u64, Entity>,
    dsor_refs: &[u64],
) -> Vec<PmiDatumReference> {
    let mut out = Vec::new();
    for &dsor in dsor_refs {
        let Some(entity) = entities.get(&dsor) else {
            continue;
        };
        if entity.keyword == "datum_system" {
            let Some(params) = entity.params.get(4) else {
                continue;
            };
            for &compartment in &references_of(params) {
                let Some(comp) = entities.get(&compartment) else {
                    continue;
                };
                if comp.keyword != "datum_reference_compartment"
                    && comp.keyword != "datum_reference_element"
                {
                    continue;
                }
                let Some(base) = comp.params.get(4).and_then(reference) else {
                    continue;
                };
                out.push(PmiDatumReference {
                    datum: base,
                    identification: datum_identification(entities, base),
                });
            }
        } else if entity.keyword == "datum_reference" {
            let Some(datum) = entity.params.get(1).and_then(reference) else {
                continue;
            };
            out.push(PmiDatumReference {
                datum,
                identification: datum_identification(entities, datum),
            });
        }
    }
    out
}

fn resolve_zone_chain(
    entities: &BTreeMap<u64, Entity>,
    zone_by_target: &BTreeMap<u64, (u64, Option<u64>)>,
    tolerance_id: u64,
) -> (Option<ZoneShape>, Option<ZoneDefinition>) {
    let Some(&(zone_id, form_ref)) = zone_by_target.get(&tolerance_id) else {
        return (None, None);
    };
    let zone_shape = form_ref
        .and_then(|form| entities.get(&form))
        .and_then(|entity| {
            if entity.keyword == "tolerance_zone_form" {
                first_string(&entity.params)
            } else {
                None
            }
        })
        .and_then(|name| match name.to_ascii_lowercase().as_str() {
            "cylindrical or circular" => Some(ZoneShape::Diameter),
            "spherical" => Some(ZoneShape::SphericalDiameter),
            _ => None,
        });
    let mut zone_definition = None;
    for entity in entities.values() {
        match entity.keyword.as_str() {
            "projected_zone_definition" => {
                if entity.params.first().and_then(reference) != Some(zone_id) {
                    continue;
                }
                let length_mm = entity.params.iter().skip(2).find_map(|param| match param {
                    Param::Reference(id) => measure_record_mm(entities, *id),
                    _ => None,
                });
                zone_definition = Some(ZoneDefinition::Projected { length_mm });
                break;
            }
            "runout_zone_definition" => {
                if entity.params.first().and_then(reference) != Some(zone_id) {
                    continue;
                }
                let angle_deg = entity
                    .params
                    .iter()
                    .skip(2)
                    .filter_map(reference)
                    .find_map(|id| {
                        let orientation = entities.get(&id)?;
                        if orientation.keyword != "runout_zone_orientation" {
                            return None;
                        }
                        orientation.params.iter().find_map(|param| match param {
                            Param::Reference(measure) => measure_record_deg(entities, *measure),
                            other => {
                                number(other).map(|value| value * 180.0 / std::f64::consts::PI)
                            }
                        })
                    });
                zone_definition = Some(ZoneDefinition::Runout { angle_deg });
                break;
            }
            _ => {}
        }
    }
    (zone_shape, zone_definition)
}

fn vertex_point(file: &MappedFile, vertex_id: u64) -> Option<Point3<f64>> {
    let vertex = file.vertex_points.iter().find(|v| v.id == vertex_id)?;
    match file.model.point(vertex.point)? {
        MappedPoint::P3(point) => Some(*point),
        MappedPoint::P2(_) => None,
    }
}

fn resolve_edge_record(file: &MappedFile, id: u64) -> Option<&crate::geom::EdgeCurveRecord> {
    if let Some(edge) = file.edge_curves.iter().find(|e| e.id == id) {
        return Some(edge);
    }
    let oriented = file.oriented_edges.iter().find(|o| o.id == id)?;
    file.edge_curves.iter().find(|e| e.id == oriented.element)
}

fn edge_endpoints(file: &MappedFile, id: u64) -> Option<(Point3<f64>, Point3<f64>)> {
    let edge = resolve_edge_record(file, id)?;
    Some((
        vertex_point(file, edge.start)?,
        vertex_point(file, edge.end)?,
    ))
}

fn face_vertex_centroid(file: &MappedFile, face_id: u64) -> Option<Point3<f64>> {
    let face = file.faces.iter().find(|f| f.id == face_id)?;
    let mut sum = Vector3::zeros();
    let mut count = 0usize;
    for bound_id in &face.bounds {
        let Some(bound) = file.bounds.iter().find(|b| b.id == *bound_id) else {
            continue;
        };
        let Some(loop_record) = file.loops.iter().find(|l| l.id == bound.bound) else {
            continue;
        };
        for oriented_id in &loop_record.edges {
            let Some(oriented) = file.oriented_edges.iter().find(|o| o.id == *oriented_id) else {
                continue;
            };
            if let Some((v1, v2)) = edge_endpoints(file, oriented.element) {
                sum += v1.coords;
                sum += v2.coords;
                count += 2;
            }
        }
    }
    (count > 0).then(|| Point3::from(sum / count as f64))
}

fn attachment_anchor(
    entities: &BTreeMap<u64, Entity>,
    file: &MappedFile,
    gisu_by_aspect: &BTreeMap<u64, Vec<u64>>,
    aspect: u64,
) -> Option<PmiAttachment> {
    let identified = *gisu_by_aspect.get(&aspect)?.first()?;
    let _ = entities;
    let edge_vertices = edge_endpoints(file, identified);
    let face_centroid = face_vertex_centroid(file, identified);
    Some(PmiAttachment {
        shape_aspect: aspect,
        identified_item: identified,
        edge_vertices,
        face_centroid,
    })
}

fn simple_keyword(entity: &Entity, keyword: &str) -> bool {
    entity.keyword == keyword
}

fn representation_items(entity: &Entity) -> Vec<u64> {
    let Some(Param::List(items)) = entity.params.get(1) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for item in items {
        collect_references(item, &mut out);
    }
    out
}

fn placement_frame(file: &MappedFile, placement_id: u64) -> Option<PmiFrame> {
    let frame = file.model.frame(placement_id)?;
    Some(PmiFrame {
        origin: frame.origin,
        normal: frame.z,
        x_direction: frame.x,
    })
}

fn plane_frame(
    entities: &BTreeMap<u64, Entity>,
    file: &MappedFile,
    plane_id: u64,
) -> Option<PmiFrame> {
    let entity = entities.get(&plane_id)?;
    let placement = match entity.keyword.as_str() {
        "plane" => entity.params.get(1).and_then(reference)?,
        "planar_box" => entity.params.get(3).and_then(reference)?,
        _ => return None,
    };
    placement_frame(file, placement)
}

#[derive(Clone, Copy, Default)]
struct TargetParameters {
    length_mm: Option<f64>,
    width_mm: Option<f64>,
    axis: Option<PmiFrame>,
}

fn build_pmi(instances: &BTreeMap<u64, Entity>, file: &MappedFile) -> PmiModel {
    let mut gisu_by_aspect: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut dcr_by_characteristic: BTreeMap<u64, u64> = BTreeMap::new();
    let mut plus_minus: BTreeMap<u64, (Option<f64>, Option<f64>)> = BTreeMap::new();
    let mut feature_by_datum: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut target_feature_aspect: BTreeMap<u64, u64> = BTreeMap::new();
    let mut repr_by_property: BTreeMap<u64, u64> = BTreeMap::new();
    let mut zone_by_target: BTreeMap<u64, (u64, Option<u64>)> = BTreeMap::new();
    let mut plane_item_by_callout: BTreeMap<u64, u64> = BTreeMap::new();

    for (&id, entity) in instances {
        if simple_keyword(entity, "geometric_item_specific_usage") {
            let Some(definition) = entity.params.get(2).and_then(reference) else {
                continue;
            };
            let Some(identified) = entity.params.get(4) else {
                continue;
            };
            gisu_by_aspect
                .entry(definition)
                .or_default()
                .extend(references_of(identified));
        } else if simple_keyword(entity, "dimensional_characteristic_representation") {
            let Some(characteristic) = entity.params.first().and_then(reference) else {
                continue;
            };
            let Some(representation) = entity.params.get(1).and_then(reference) else {
                continue;
            };
            dcr_by_characteristic.insert(characteristic, representation);
        } else if simple_keyword(entity, "plus_minus_tolerance") {
            let Some(value_id) = entity.params.first().and_then(reference) else {
                continue;
            };
            let Some(characteristic) = entity.params.get(1).and_then(reference) else {
                continue;
            };
            let Some(value_entity) = instances.get(&value_id) else {
                continue;
            };
            if value_entity.keyword != "tolerance_value" {
                continue;
            }
            let lower = measure_param_mm(
                instances,
                file.units.length_to_mm,
                value_entity.params.first(),
            );
            let upper = measure_param_mm(
                instances,
                file.units.length_to_mm,
                value_entity.params.get(1),
            );
            plus_minus.insert(characteristic, (lower, upper));
        } else if simple_keyword(entity, "shape_aspect_relationship")
            || simple_keyword(entity, "shape_aspect_deriving_relationship")
        {
            let Some(relating) = entity.params.get(2).and_then(reference) else {
                continue;
            };
            let Some(related) = entity.params.get(3).and_then(reference) else {
                continue;
            };
            feature_by_datum.entry(related).or_default().push(relating);
        } else if simple_keyword(entity, "feature_for_datum_target_relationship") {
            let Some(relating) = entity.params.get(2).and_then(reference) else {
                continue;
            };
            let Some(related) = entity.params.get(3).and_then(reference) else {
                continue;
            };
            target_feature_aspect.insert(related, relating);
        } else if simple_keyword(entity, "shape_definition_representation") {
            let Some(definition) = entity.params.first().and_then(reference) else {
                continue;
            };
            let Some(representation) = entity.params.get(1).and_then(reference) else {
                continue;
            };
            repr_by_property.insert(definition, representation);
        } else if simple_keyword(entity, "tolerance_zone") {
            let Some(zones) = entity.params.get(4) else {
                continue;
            };
            let form = entity.params.get(5).and_then(reference);
            for target in references_of(zones) {
                zone_by_target.insert(target, (id, form));
            }
        } else if simple_keyword(entity, "annotation_plane") {
            let Some(item) = entity.params.get(2).and_then(reference) else {
                continue;
            };
            let Some(elements) = entity.params.get(3) else {
                continue;
            };
            for callout in references_of(elements) {
                plane_item_by_callout.insert(callout, item);
            }
        }
    }

    // Datum-target parameters: the property definition points at the target
    // feature and a shape-definition representation carries the target's
    // length/width/axis items.
    let mut target_params: BTreeMap<u64, TargetParameters> = BTreeMap::new();
    for (&property_id, entity) in instances {
        if !simple_keyword(entity, "property_definition") {
            continue;
        }
        let Some(definition) = entity.params.get(2).and_then(reference) else {
            continue;
        };
        let Some(representation_id) = repr_by_property.get(&property_id).copied() else {
            continue;
        };
        let Some(representation) = instances.get(&representation_id) else {
            continue;
        };
        if representation.keyword != "shape_representation_with_parameters" {
            continue;
        }
        let entry = target_params.entry(definition).or_default();
        for item in representation_items(representation) {
            if let Some((name, value_mm)) = measure_item_value_mm(instances, item) {
                let lowered = name.to_ascii_lowercase();
                if lowered.contains("width") {
                    entry.width_mm = Some(value_mm);
                } else if lowered.contains("length") || lowered.contains("diameter") {
                    entry.length_mm = Some(value_mm);
                }
                continue;
            }
            if instances
                .get(&item)
                .is_some_and(|item_entity| item_entity.keyword == "axis2_placement_3d")
            {
                entry.axis = placement_frame(file, item);
            }
        }
    }

    let mut out = PmiModel::default();

    for (&id, entity) in instances {
        let is_size = simple_keyword(entity, "dimensional_size")
            || simple_keyword(entity, "dimensional_size_with_path")
            || simple_keyword(entity, "dimensional_size_with_datum_feature");
        let is_location = simple_keyword(entity, "dimensional_location")
            || simple_keyword(entity, "dimensional_location_with_path")
            || simple_keyword(entity, "directed_dimensional_location");
        if !is_size && !is_location {
            continue;
        }
        let aspects: Vec<u64> = if simple_keyword(entity, "dimensional_size_with_datum_feature") {
            let mut aspects = Vec::new();
            if let Some(aspect) = entity.params.get(4).and_then(reference) {
                aspects.push(aspect);
            }
            aspects
        } else if is_size {
            let mut aspects = Vec::new();
            if let Some(aspect) = entity.params.first().and_then(reference) {
                aspects.push(aspect);
            }
            aspects
        } else {
            [2usize, 3]
                .iter()
                .filter_map(|index| entity.params.get(*index).and_then(reference))
                .collect()
        };
        let name = first_string(&entity.params);
        let mut nominal = None;
        let mut upper_limit = None;
        let mut lower_limit = None;
        if let Some(representation_id) = dcr_by_characteristic.get(&id).copied()
            && let Some(representation) = instances.get(&representation_id)
            && representation.keyword == "shape_dimension_representation"
        {
            for item in representation_items(representation) {
                let Some((item_name, value_mm)) = measure_item_value_mm(instances, item) else {
                    continue;
                };
                let lowered = item_name.to_ascii_lowercase();
                if lowered.contains("upper") || lowered.contains("maximum") {
                    upper_limit = Some(value_mm);
                } else if lowered.contains("lower") || lowered.contains("minimum") {
                    lower_limit = Some(value_mm);
                } else if nominal.is_none() {
                    nominal = Some(value_mm);
                }
            }
        }
        let Some(nominal) = nominal else {
            continue;
        };
        let attachments = aspects
            .iter()
            .filter_map(|aspect| attachment_anchor(instances, file, &gisu_by_aspect, *aspect))
            .collect();
        let (upper_deviation_mm, lower_deviation_mm) =
            plus_minus.get(&id).copied().unwrap_or((None, None));
        out.dimensions.push(PmiDimension {
            entity_id: id,
            name,
            is_location,
            nominal_mm: Some(nominal),
            upper_deviation_mm,
            lower_deviation_mm,
            upper_limit_mm: upper_limit,
            lower_limit_mm: lower_limit,
            attachments,
        });
    }

    for (&id, entity) in instances {
        let Some(parsed) = parse_tolerance(entity) else {
            continue;
        };
        let value_mm = measure_param_mm(instances, file.units.length_to_mm, parsed.magnitude);
        let mut material_requirement = None;
        let mut other_modifiers = Vec::new();
        for token in &parsed.modifiers {
            match token.as_str() {
                "MAXIMUM_MATERIAL_REQUIREMENT" | "MAXIMUM_MATERIAL_CONDITION" => {
                    material_requirement = Some(MaterialRequirement::Maximum);
                }
                "LEAST_MATERIAL_REQUIREMENT" | "LEAST_MATERIAL_CONDITION" => {
                    material_requirement = Some(MaterialRequirement::Least);
                }
                _ => other_modifiers.push(token.clone()),
            }
        }
        let max_value_mm = measure_param_mm(instances, file.units.length_to_mm, parsed.max_value);
        let (zone_shape, zone_definition) = resolve_zone_chain(instances, &zone_by_target, id);
        let datum_references = resolve_datum_references(instances, &parsed.datum_system_refs);
        let attachments = attachment_anchor(instances, file, &gisu_by_aspect, parsed.aspect)
            .into_iter()
            .collect();
        out.geometric_tolerances.push(PmiGeometricTolerance {
            entity_id: id,
            kind: parsed.kind,
            value_mm,
            material_requirement,
            other_modifiers,
            max_value_mm,
            zone_shape,
            zone_definition,
            datum_references,
            attachments,
        });
    }

    for (&id, entity) in instances {
        if !simple_keyword(entity, "datum") {
            continue;
        }
        let identification = string_at(&entity.params, 4);
        let mut attachments = Vec::new();
        let mut targets = Vec::new();
        for feature in feature_by_datum.get(&id).cloned().unwrap_or_default() {
            let Some(feature_entity) = instances.get(&feature) else {
                continue;
            };
            let is_placed_target = feature_entity.keyword == "placed_datum_target_feature"
                || feature_entity.keyword == "datum_target";
            if is_placed_target {
                let kind_token = string_at(&feature_entity.params, 1);
                let number = match feature_entity.params.get(4) {
                    Some(Param::Str(value)) => value.trim().parse::<u32>().ok(),
                    Some(Param::Int(value)) => u32::try_from(*value).ok(),
                    _ => None,
                };
                let parameters = target_params.get(&feature).copied().unwrap_or_default();
                targets.push(PmiDatumTarget {
                    feature_entity_id: feature,
                    kind_token,
                    number,
                    length_mm: parameters.length_mm,
                    width_mm: parameters.width_mm,
                    axis: parameters.axis,
                });
                if let Some(aspect) = target_feature_aspect.get(&feature) {
                    if let Some(anchor) =
                        attachment_anchor(instances, file, &gisu_by_aspect, *aspect)
                    {
                        attachments.push(anchor);
                    }
                }
                continue;
            }
            if let Some(anchor) = attachment_anchor(instances, file, &gisu_by_aspect, feature) {
                attachments.push(anchor);
            }
        }
        out.datums.push(PmiDatum {
            entity_id: id,
            identification,
            attachments,
            targets,
        });
    }

    for entity in instances.values() {
        if entity.keyword != "draughting_model_item_association"
            && entity.keyword != "draughting_model_item_association_with_placeholder"
        {
            continue;
        }
        let Some(name) = string_at(&entity.params, 0) else {
            continue;
        };
        if !name
            .to_ascii_lowercase()
            .contains("pmi representation to presentation link")
        {
            continue;
        }
        let Some(definition) = entity.params.get(2).and_then(reference) else {
            continue;
        };
        let Some(identified) = entity.params.get(4) else {
            continue;
        };
        let Some(callout) = references_of(identified).first().copied() else {
            continue;
        };
        let Some(plane_item) = plane_item_by_callout.get(&callout).copied() else {
            continue;
        };
        let Some(frame) = plane_frame(instances, file, plane_item) else {
            continue;
        };
        let owner_entity_id = if instances
            .get(&definition)
            .is_some_and(|owner| has_group(owner, "datum_feature"))
        {
            feature_by_datum
                .iter()
                .find(|(_, features)| features.contains(&definition))
                .map(|(datum, _)| *datum)
                .unwrap_or(definition)
        } else {
            definition
        };
        out.annotation_planes.push(PmiAnnotationPlane {
            owner_entity_id,
            origin: frame.origin,
            normal: frame.normal,
            x_direction: frame.x_direction,
        });
    }

    out
}

/// Extracts PMI records from the buffered instances into `file`.
pub(crate) fn extract_pmi(instances: &BTreeMap<u64, Entity>, file: &mut MappedFile) {
    let pmi = build_pmi(instances, file);
    file.pmi = pmi;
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
    fn dimension_plus_minus_scales_metre_units() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT($,.METRE.) );\n\
#2=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(0.05),#1) REPRESENTATION_ITEM('nominal value') );\n\
#3=SHAPE_DIMENSION_REPRESENTATION('',(#2),#4);\n\
#4=( GEOMETRIC_REPRESENTATION_CONTEXT(3) REPRESENTATION_CONTEXT('C','3D') );\n\
#5=SHAPE_ASPECT('','',#4,.T.);\n\
#6=DIMENSIONAL_SIZE(#5,'curve length');\n\
#7=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#6,#3);\n\
#8=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.05),#1);\n\
#9=TOLERANCE_VALUE(#8,#8);\n\
#10=PLUS_MINUS_TOLERANCE(#9,#6);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let pmi = file.pmi();
        assert_eq!(pmi.dimensions.len(), 1);
        let dimension = &pmi.dimensions[0];
        assert_eq!(dimension.entity_id, 6);
        assert!(!dimension.is_location);
        assert_eq!(dimension.name.as_deref(), Some("curve length"));
        assert!((dimension.nominal_mm.unwrap() - 50.0).abs() < 1e-9);
        assert!((dimension.upper_deviation_mm.unwrap() - 50.0).abs() < 1e-9);
        assert!((dimension.lower_deviation_mm.unwrap() - 50.0).abs() < 1e-9);
    }

    #[test]
    fn complex_tolerance_datum_attachment_and_annotation_plane() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=CARTESIAN_POINT('',(0.,0.,0.));\n\
#3=CARTESIAN_POINT('',(0.,0.,10.));\n\
#4=DIRECTION('',(0.,0.,1.));\n\
#5=VECTOR('',#4,1.);\n\
#6=LINE('',#2,#5);\n\
#7=VERTEX_POINT('',#2);\n\
#8=VERTEX_POINT('',#3);\n\
#9=EDGE_CURVE('',#7,#8,#6,.T.);\n\
#10=SHAPE_ASPECT('','',#2,.T.);\n\
#11=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#10,#2,#9);\n\
#12=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.1),#1);\n\
#13=DATUM('',$,#2,.F.,'A');\n\
#14=DATUM_REFERENCE_COMPARTMENT('',$,#2,.F.,#13,$);\n\
#15=DATUM_SYSTEM('',$,#2,.F.,(#14));\n\
#16=( GEOMETRIC_TOLERANCE('pos','',#12,#10) GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE((#15)) GEOMETRIC_TOLERANCE_WITH_MODIFIERS((.MAXIMUM_MATERIAL_REQUIREMENT.)) POSITION_TOLERANCE() );\n\
#17=TOLERANCE_ZONE_FORM('cylindrical or circular');\n\
#18=TOLERANCE_ZONE('',$,#2,.F.,(#16),#17);\n\
#19=DATUM_FEATURE('datum feature',$,#2,.T.);\n\
#20=SHAPE_ASPECT_RELATIONSHIP('',$,#19,#13);\n\
#21=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#19,#2,#9);\n\
#22=DRAUGHTING_CALLOUT('callout',());\n\
#23=CARTESIAN_POINT('',(1.,2.,3.));\n\
#24=DIRECTION('',(0.,0.,1.));\n\
#25=DIRECTION('',(1.,0.,0.));\n\
#26=AXIS2_PLACEMENT_3D('',#23,#24,#25);\n\
#27=PLANE('',#26);\n\
#28=ANNOTATION_PLANE('',(),#27,(#22));\n\
#29=DRAUGHTING_MODEL_ITEM_ASSOCIATION('PMI representation to presentation link','',#19,#30,#22);\n\
#30=SHAPE_REPRESENTATION('',(),$);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let pmi = file.pmi();
        assert_eq!(pmi.geometric_tolerances.len(), 1);
        let tolerance = &pmi.geometric_tolerances[0];
        assert_eq!(tolerance.entity_id, 16);
        assert_eq!(tolerance.kind, ToleranceKind::Position);
        assert!((tolerance.value_mm.unwrap() - 0.1).abs() < 1e-12);
        assert_eq!(
            tolerance.material_requirement,
            Some(MaterialRequirement::Maximum)
        );
        assert!(tolerance.other_modifiers.is_empty());
        assert_eq!(tolerance.zone_shape, Some(ZoneShape::Diameter));
        assert_eq!(tolerance.datum_references.len(), 1);
        assert_eq!(tolerance.datum_references[0].datum, 13);
        assert_eq!(
            tolerance.datum_references[0].identification.as_deref(),
            Some("A")
        );
        assert_eq!(tolerance.attachments.len(), 1);
        let (v1, v2) = tolerance.attachments[0].edge_vertices.unwrap();
        assert!((v1 - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-12);
        assert!((v2 - Point3::new(0.0, 0.0, 10.0)).norm() < 1e-12);

        assert_eq!(pmi.datums.len(), 1);
        let datum = &pmi.datums[0];
        assert_eq!(datum.entity_id, 13);
        assert_eq!(datum.identification.as_deref(), Some("A"));
        assert_eq!(datum.attachments.len(), 1);
        assert_eq!(datum.attachments[0].identified_item, 9);
        assert!(datum.targets.is_empty());

        assert_eq!(pmi.annotation_planes.len(), 1);
        let plane = &pmi.annotation_planes[0];
        assert_eq!(plane.owner_entity_id, 13);
        assert!((plane.origin - Point3::new(1.0, 2.0, 3.0)).norm() < 1e-12);
        assert!((plane.normal - Vector3::new(0.0, 0.0, 1.0)).norm() < 1e-12);
        assert!((plane.x_direction - Vector3::new(1.0, 0.0, 0.0)).norm() < 1e-12);
    }

    #[test]
    fn datum_target_parameters_and_axis_resolve() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=CARTESIAN_POINT('',(0.,0.,0.));\n\
#3=DIRECTION('',(0.,0.,1.));\n\
#4=DIRECTION('',(1.,0.,0.));\n\
#5=AXIS2_PLACEMENT_3D('',#2,#3,#4);\n\
#6=MEASURE_REPRESENTATION_ITEM('target length',LENGTH_MEASURE(12.),#1);\n\
#7=MEASURE_REPRESENTATION_ITEM('target width',LENGTH_MEASURE(4.),#1);\n\
#8=SHAPE_REPRESENTATION_WITH_PARAMETERS('',(#6,#7,#5),#9);\n\
#9=( GEOMETRIC_REPRESENTATION_CONTEXT(3) REPRESENTATION_CONTEXT('C','3D') );\n\
#10=PROPERTY_DEFINITION('',$,#11);\n\
#11=DATUM_TARGET('K','area',#2,.T.,'1');\n\
#12=DATUM('',$,#2,.F.,'K');\n\
#13=SHAPE_ASPECT_RELATIONSHIP('',$,#11,#12);\n\
#14=SHAPE_DEFINITION_REPRESENTATION(#10,#8);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let pmi = file.pmi();
        assert_eq!(pmi.datums.len(), 1);
        let datum = &pmi.datums[0];
        assert_eq!(datum.identification.as_deref(), Some("K"));
        assert_eq!(datum.targets.len(), 1);
        let target = &datum.targets[0];
        assert_eq!(target.feature_entity_id, 11);
        assert_eq!(target.kind_token.as_deref(), Some("area"));
        assert_eq!(target.number, Some(1));
        assert!((target.length_mm.unwrap() - 12.0).abs() < 1e-12);
        assert!((target.width_mm.unwrap() - 4.0).abs() < 1e-12);
        let axis = target.axis.unwrap();
        assert!((axis.origin - Point3::new(0.0, 0.0, 0.0)).norm() < 1e-12);
        assert!((axis.normal - Vector3::new(0.0, 0.0, 1.0)).norm() < 1e-12);
    }
}
