//! Semantic PMI extraction: dimensions, geometric tolerances, datums and
//! annotation planes recovered from AP242/AP214 STEP records.
//!
//! The extractor follows the GDT and annotation-plane chains: dimensions
//! resolve through
//! `DIMENSIONAL_CHARACTERISTIC_REPRESENTATION` -> `SHAPE_DIMENSION_REPRESENTATION`
//! items and `PLUS_MINUS_TOLERANCE` / `TOLERANCE_VALUE`; geometric tolerances
//! resolve their magnitude measure, datum-system references, modifiers and
//! tolerance-zone chain; datums resolve through
//! `SHAPE_ASPECT_RELATIONSHIP` and `FEATURE_FOR_DATUM_TARGET_RELATIONSHIP`;
//! annotation planes resolve through `DRAUGHTING_MODEL_ITEM_ASSOCIATION`
//! links whose name carries the PMI presentation phrase. Attachment anchors
//! resolve the identified edge or face geometry, and every length measure is
//! scaled to millimetres through its cited unit entity.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};

use nalgebra::{Point3, Vector3};

use crate::access::{
    boolean_at, collect_enumerations, collect_references, enum_at, first_string, has_group,
    number_of as number, reference_of as reference, references_of, simple_keyword, string_at,
};
use crate::entity_table::EntityLookup;
use crate::geom::{MappedFile, MappedPoint};
use crate::parser::{Entity, Param};
use crate::source::{MappedBody, SourceTopology};
use crate::units::{Facet, group_params, si_prefix, unit_factor};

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
    /// Lowercase source keyword.
    pub keyword: String,
    /// Characteristic name (dimension type carrier).
    pub name: Option<String>,
    /// Shape-aspect name for `DIMENSIONAL_SIZE_WITH_DATUM_FEATURE`.
    pub shape_aspect_name: Option<String>,
    /// Shape-aspect description for `DIMENSIONAL_SIZE_WITH_DATUM_FEATURE`.
    pub shape_aspect_description: Option<String>,
    /// Shape-aspect of_shape reference for `DIMENSIONAL_SIZE_WITH_DATUM_FEATURE`.
    pub shape_aspect_of_shape: Option<u64>,
    /// Shape-aspect product-definitional flag for `DIMENSIONAL_SIZE_WITH_DATUM_FEATURE`.
    pub shape_aspect_product_definitional: Option<bool>,
    /// Applied shape-aspect reference for `DIMENSIONAL_SIZE_WITH_DATUM_FEATURE`.
    pub shape_aspect_applies_to: Option<u64>,
    /// Relating shape-aspect reference of a dimensional location.
    pub relating_aspect: Option<u64>,
    /// Related shape-aspect reference of a dimensional location.
    pub related_aspect: Option<u64>,
    /// Whether the characteristic is a `DIMENSIONAL_LOCATION`.
    pub is_location: bool,
    /// Whether the characteristic is an angular size or location.
    pub is_angular: bool,
    /// Angular selection token (`EQUAL` / `LARGE` / `SMALL`), when present.
    pub angle_selection: Option<AngularSelection>,
    /// Referenced path shape aspect of a `DIMENSIONAL_*_WITH_PATH`.
    pub path: Option<u64>,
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
    /// Nominal value in degrees for an angular dimension.
    pub nominal_deg: Option<f64>,
    /// Upper deviation magnitude in degrees from plus/minus tolerance.
    pub upper_deviation_deg: Option<f64>,
    /// Lower deviation magnitude in degrees from plus/minus tolerance.
    pub lower_deviation_deg: Option<f64>,
    /// Upper absolute limit in degrees, when written.
    pub upper_limit_deg: Option<f64>,
    /// Lower absolute limit in degrees, when written.
    pub lower_limit_deg: Option<f64>,
    /// Attached `LIMITS_AND_FITS` record id, when the tolerance range uses one.
    pub limits_and_fits: Option<u64>,
    /// Qualifiers attached to the nominal measure item.
    pub nominal_qualifiers: Vec<PmiQualifier>,
    /// Qualifiers attached to the upper-limit measure item.
    pub upper_limit_qualifiers: Vec<PmiQualifier>,
    /// Qualifiers attached to the lower-limit measure item.
    pub lower_limit_qualifiers: Vec<PmiQualifier>,
    /// Qualifiers attached to the upper-deviation measure.
    pub upper_deviation_qualifiers: Vec<PmiQualifier>,
    /// Qualifiers attached to the lower-deviation measure.
    pub lower_deviation_qualifiers: Vec<PmiQualifier>,
    /// Attachment anchors in referenced shape-aspect order.
    pub attachments: Vec<PmiAttachment>,
}

/// Angular dimension selection token.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AngularSelection {
    /// Equal-angle selection.
    Equal,
    /// Large-angle selection.
    Large,
    /// Small-angle selection.
    Small,
}

/// Shape-aspect subtype.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ShapeAspectKind {
    /// Plain `SHAPE_ASPECT`.
    ShapeAspect,
    /// `COMPOSITE_SHAPE_ASPECT`.
    Composite,
    /// `COMPOSITE_GROUP_SHAPE_ASPECT`.
    CompositeGroup,
    /// `ALL_AROUND_SHAPE_ASPECT`.
    AllAround,
    /// `DATUM_FEATURE`.
    DatumFeature,
}

/// One limits-and-fits tolerance class record.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PmiLimitsAndFits {
    /// Entity id.
    pub entity_id: u64,
    /// Written form-variance field.
    pub form_variance: Option<String>,
    /// Written zone-variance field.
    pub zone_variance: Option<String>,
    /// Written grade field.
    pub grade: Option<String>,
    /// Written source field.
    pub source: Option<String>,
}

/// One value-range compound representation item.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PmiValueRange {
    /// Entity id.
    pub entity_id: u64,
    /// Item name.
    pub name: Option<String>,
    /// Referenced element items in written order.
    pub items: Vec<u64>,
}

/// Decoded numeric format of a `VALUE_FORMAT_TYPE_QUALIFIER`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PmiValueFormat {
    /// Format code (`NR2`, `NR3`, `NR1`, or another format type).
    pub format_type: String,
    /// Whether the signed (`S`) marker is present.
    pub signed: bool,
    /// Whether the variable-length (`..`) marker is present.
    pub variable_length: bool,
    /// Digits before the decimal mark, when specified.
    pub integer_digits: Option<u32>,
    /// Digits after the decimal mark, when specified.
    pub fractional_digits: Option<u32>,
}

/// One value qualifier referenced by a measure qualification or QRI group.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PmiQualifier {
    /// Entity id.
    pub entity_id: u64,
    /// Upper-cased entity keyword.
    pub kind: String,
    /// First textual or numeric value, as written.
    pub text: Option<String>,
    /// Integer precision value of a `PRECISION_QUALIFIER`.
    pub precision: Option<i64>,
    /// Decoded numeric format of a `VALUE_FORMAT_TYPE_QUALIFIER`.
    pub value_format: Option<PmiValueFormat>,
    /// Type name of a `TYPE_QUALIFIER`.
    pub type_name: Option<String>,
}

/// One measure qualification record.
#[derive(Debug, Clone, PartialEq)]
pub struct PmiMeasureQualification {
    /// Entity id.
    pub entity_id: u64,
    /// Qualification name.
    pub name: Option<String>,
    /// Qualification description.
    pub description: Option<String>,
    /// Referenced qualified measure.
    pub qualified_measure: Option<u64>,
    /// Resolved qualifier records.
    pub qualifiers: Vec<PmiQualifier>,
    /// Resolved value of the qualified measure in millimetres.
    pub qualified_value_mm: Option<f64>,
    /// Resolved value of the qualified measure in degrees.
    pub qualified_value_deg: Option<f64>,
    /// Qualifiers attached to the qualified item through a
    /// `QUALIFIED_REPRESENTATION_ITEM` group.
    pub qualified_item_qualifiers: Vec<PmiQualifier>,
}

/// One shape aspect record.
#[derive(Debug, Clone, PartialEq)]
pub struct PmiShapeAspect {
    /// Entity id.
    pub entity_id: u64,
    /// Source keyword (for example `derived_shape_aspect`).
    pub keyword: String,
    /// Shape-aspect subtype.
    pub kind: ShapeAspectKind,
    /// Aspect name.
    pub name: Option<String>,
    /// Aspect description.
    pub description: Option<String>,
    /// Owning product-definition shape.
    pub of_shape: Option<u64>,
    /// Product-definitional flag, when present.
    pub product_definitional: Option<bool>,
    /// Parallel-offset distance reference, when present.
    pub offset: Option<u64>,
    /// General-datum-reference single base datum reference, when present.
    pub datum_base: Option<u64>,
    /// General-datum-reference base datum reference element list.
    pub datum_base_elements: Vec<u64>,
    /// General-datum-reference datum modifiers.
    pub datum_modifiers: Vec<PmiDatumModifier>,
    /// Common-datum embedded datum name.
    pub datum_name: Option<String>,
    /// Common-datum embedded datum description.
    pub datum_description: Option<String>,
    /// Common-datum embedded datum of_shape reference.
    pub datum_of_shape: Option<u64>,
    /// Common-datum embedded datum product-definitional flag.
    pub datum_product_definitional: Option<bool>,
    /// Common-datum embedded datum identification.
    pub datum_identification: Option<String>,
}

/// One shape-aspect relationship record.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PmiShapeAspectRelationship {
    /// Entity id.
    pub entity_id: u64,
    /// Source keyword.
    pub keyword: String,
    /// Whether this is a `SHAPE_ASPECT_DERIVING_RELATIONSHIP`.
    pub deriving: bool,
    /// Relationship name.
    pub name: Option<String>,
    /// Relationship description.
    pub description: Option<String>,
    /// Relating shape aspect.
    pub relating: Option<u64>,
    /// Related shape aspect.
    pub related: Option<u64>,
}

/// One geometric-tolerance relationship record.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PmiGeometricToleranceRelationship {
    /// Entity id.
    pub entity_id: u64,
    /// Relationship name.
    pub name: Option<String>,
    /// Relationship description.
    pub description: Option<String>,
    /// Relating geometric tolerance.
    pub relating: Option<u64>,
    /// Related geometric tolerance.
    pub related: Option<u64>,
}

/// One item-identified representation usage record.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PmiItemUsage {
    /// Entity id.
    pub entity_id: u64,
    /// Usage name.
    pub name: Option<String>,
    /// Usage description.
    pub description: Option<String>,
    /// Definition select reference (shape aspect, tolerance or other item).
    pub definition: Option<u64>,
    /// Representation the items are identified in.
    pub used_representation: Option<u64>,
    /// Identified representation item references in written order.
    pub identified_items: Vec<u64>,
}

/// One characterized item within a representation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PmiCharacterizedItem {
    /// Entity id.
    pub entity_id: u64,
    /// Item name.
    pub name: Option<String>,
    /// Item description.
    pub description: Option<String>,
    /// Characterized item reference (callout or annotation occurrence).
    pub item: Option<u64>,
    /// Representation carrying the item.
    pub representation: Option<u64>,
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
#[derive(Debug, Clone, PartialEq)]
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
    /// Non-uniform zone definition with its boundary shape aspects.
    NonUniform {
        /// Boundary shape aspect references in written order.
        boundaries: Vec<u64>,
    },
    /// Generic tolerance-zone definition with its boundary shape aspects.
    ToleranceZone {
        /// Boundary shape aspect references in written order.
        boundaries: Vec<u64>,
    },
}

/// One datum-reference modifier of a compartment or element.
#[derive(Debug, Clone, PartialEq)]
pub enum PmiDatumModifier {
    /// Simple enumeration modifier (`FREE_STATE`, `BASIC`, ...).
    Simple(String),
    /// Modifier with a length value (`CIRCULAR_OR_CYLINDRICAL`,
    /// `SPHERICAL`, `DISTANCE`, `PROJECTED`) in millimetres.
    WithValue {
        /// Uppercase modifier type token.
        kind: String,
        /// Length value in millimetres.
        value_mm: f64,
    },
}

/// One datum reference of a geometric tolerance.
#[derive(Debug, Clone, PartialEq)]
pub struct PmiDatumReference {
    /// `DATUM` entity id.
    pub datum: u64,
    /// Datum identification label.
    pub identification: Option<String>,
    /// Modifiers attached to the reference compartment or element.
    pub modifiers: Vec<PmiDatumModifier>,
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
    /// Defined unit size in millimetres (`GEOMETRIC_TOLERANCE_WITH_DEFINED_UNIT`).
    pub defined_unit_size_mm: Option<f64>,
    /// Area unit type token (`CIRCULAR`, `RECTANGULAR`, `SQUARE`).
    pub area_unit_type: Option<String>,
    /// Second unit size in millimetres for an area-unit tolerance.
    pub second_unit_size_mm: Option<f64>,
    /// Limit condition of a modified geometric tolerance.
    pub limit_condition: Option<String>,
    /// Unequally disposed displacement in millimetres.
    pub displacement_mm: Option<f64>,
    /// Qualifiers attached to the magnitude measure.
    pub magnitude_qualifiers: Vec<PmiQualifier>,
    /// Qualifiers attached to the maximum-tolerance value measure.
    pub max_value_qualifiers: Vec<PmiQualifier>,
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
    /// Source keyword of the target feature.
    pub keyword: String,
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
    /// Association entity id (`DRAUGHTING_MODEL_ITEM_ASSOCIATION`).
    pub entity_id: u64,
    /// Owning PMI entity id (dimension/tolerance/datum).
    pub owner_entity_id: u64,
    /// Plane origin in millimetres.
    pub origin: Point3<f64>,
    /// Unit plane normal.
    pub normal: Vector3<f64>,
    /// Unit reference direction in the plane.
    pub x_direction: Vector3<f64>,
    /// Annotation placeholder reference for
    /// `DRAUGHTING_MODEL_ITEM_ASSOCIATION_WITH_PLACEHOLDER`.
    pub placeholder: Option<u64>,
}

/// Geometry target of a PMI attachment that is not B-rep topology.
#[derive(Debug, Clone, PartialEq)]
pub enum PmiGeometryAnchor {
    /// Isolated `CARTESIAN_POINT` item, in millimetres.
    Point(Point3<f64>),
    /// Isolated curve item with evaluated window endpoints, in millimetres.
    Curve {
        /// Curve window start point, when the carrier resolves.
        start: Option<Point3<f64>>,
        /// Curve window end point, when the carrier resolves.
        end: Option<Point3<f64>>,
    },
}

/// A PMI attachment bound to a preserved isolated geometry item.
#[derive(Debug, Clone, PartialEq)]
pub struct PmiAttachmentAnchor {
    /// `SHAPE_ASPECT` entity id.
    pub shape_aspect: u64,
    /// Identified geometric item entity id.
    pub identified_item: u64,
    /// Resolved isolated point or curve anchor.
    pub anchor: PmiGeometryAnchor,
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
    /// Limits-and-fits tolerance class records in entity-id order.
    pub limits_and_fits: Vec<PmiLimitsAndFits>,
    /// Measure qualifications in entity-id order.
    pub measure_qualifications: Vec<PmiMeasureQualification>,
    /// Value-range compound items in entity-id order.
    pub value_ranges: Vec<PmiValueRange>,
    /// Shape aspects in entity-id order.
    pub shape_aspects: Vec<PmiShapeAspect>,
    /// Shape-aspect relationships in entity-id order.
    pub shape_aspect_relationships: Vec<PmiShapeAspectRelationship>,
    /// Geometric-tolerance relationships in entity-id order.
    pub geometric_tolerance_relationships: Vec<PmiGeometricToleranceRelationship>,
    /// Item-identified representation usages in entity-id order.
    pub item_usages: Vec<PmiItemUsage>,
    /// Characterized items within representations in entity-id order.
    pub characterized_items: Vec<PmiCharacterizedItem>,
}

/// A PMI attachment aligned with the imported body topology entity built
/// from its identified STEP item.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PmiAttachmentTarget {
    /// Owning `SHAPE_ASPECT` entity id.
    pub shape_aspect: u64,
    /// Identified geometric item entity id.
    pub identified_item: u64,
    /// Index in the body list returned with the provenance sidecars.
    pub body: usize,
    /// Kernel topology entity built from `identified_item`.
    pub topology: SourceTopology,
}

impl PmiAttachment {
    /// Resolves this attachment's identified item against imported bodies,
    /// returning the body index and kernel topology entity carrying it.
    pub fn resolve(&self, bodies: &[MappedBody]) -> Option<(usize, SourceTopology)> {
        bodies.iter().enumerate().find_map(|(index, mapped)| {
            mapped
                .source
                .find(self.identified_item)
                .map(|topology| (index, topology))
        })
    }
}

impl PmiModel {
    /// Resolves every dimension, geometric-tolerance and datum attachment to
    /// the imported body topology entity that carries its identified item.
    /// Attachments whose identified item belongs to a body without a source
    /// entry are skipped.
    pub fn attachment_targets(&self, bodies: &[MappedBody]) -> Vec<PmiAttachmentTarget> {
        let mut out = Vec::new();
        let visit = |attachments: &[PmiAttachment], out: &mut Vec<PmiAttachmentTarget>| {
            for attachment in attachments {
                if let Some((body, topology)) = attachment.resolve(bodies) {
                    out.push(PmiAttachmentTarget {
                        shape_aspect: attachment.shape_aspect,
                        identified_item: attachment.identified_item,
                        body,
                        topology,
                    });
                }
            }
        };
        for dimension in &self.dimensions {
            visit(&dimension.attachments, &mut out);
        }
        for tolerance in &self.geometric_tolerances {
            visit(&tolerance.attachments, &mut out);
        }
        for datum in &self.datums {
            visit(&datum.attachments, &mut out);
        }
        out
    }

    /// Resolves every attachment whose identified item is an isolated point or
    /// curve outside the imported B-rep bodies. Attachments already bound to
    /// body topology are skipped; isolated point and curve items resolve to
    /// their millimetre coordinates and trimmed window endpoints.
    pub fn isolated_attachment_anchors(
        &self,
        file: &MappedFile,
        bodies: &[MappedBody],
    ) -> Vec<PmiAttachmentAnchor> {
        let mut out = Vec::new();
        let visit = |attachments: &[PmiAttachment], out: &mut Vec<PmiAttachmentAnchor>| {
            for attachment in attachments {
                if attachment.resolve(bodies).is_some() {
                    continue;
                }
                let id = attachment.identified_item;
                let anchor = if let Some(MappedPoint::P3(point)) = file.model.point(id) {
                    Some(PmiGeometryAnchor::Point(*point))
                } else if let Some(curve) = file.model.curve(id) {
                    let finite = |point: Option<Point3<f64>>| {
                        point.filter(|point| {
                            point.x.is_finite() && point.y.is_finite() && point.z.is_finite()
                        })
                    };
                    let (start, end) = match curve {
                        crate::geom::MappedCurve::Trimmed { basis, u1, u2, .. } => (
                            finite(crate::geom::mapped_curve_point(basis, *u1)),
                            finite(crate::geom::mapped_curve_point(basis, *u2)),
                        ),
                        _ => crate::brep::mapped_curve_to_curve3(curve)
                            .map(|curve| {
                                let (lo, hi) = curve.domain();
                                (finite(curve.point(lo).ok()), finite(curve.point(hi).ok()))
                            })
                            .unwrap_or((None, None)),
                    };
                    Some(PmiGeometryAnchor::Curve { start, end })
                } else {
                    None
                };
                if let Some(anchor) = anchor {
                    out.push(PmiAttachmentAnchor {
                        shape_aspect: attachment.shape_aspect,
                        identified_item: id,
                        anchor,
                    });
                }
            }
        };
        for dimension in &self.dimensions {
            visit(&dimension.attachments, &mut out);
        }
        for tolerance in &self.geometric_tolerances {
            visit(&tolerance.attachments, &mut out);
        }
        for datum in &self.datums {
            visit(&datum.attachments, &mut out);
        }
        out
    }
}

impl MappedFile {
    /// Semantic PMI extracted from this file.
    pub fn pmi(&self) -> &PmiModel {
        &self.pmi
    }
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
        "shape_aspect" => 4,
        "composite_shape_aspect"
        | "composite_group_shape_aspect"
        | "all_around_shape_aspect"
        | "continuos_shape_aspect"
        | "datum_feature"
        | "shape_aspect_deriving_relationship" => 0,
        _ => return None,
    })
}

fn group_slice<'a>(entity: &'a Entity, wanted: &str) -> Option<&'a [Param]> {
    crate::access::group_params_with(entity.keyword, &entity.params, wanted, group_arity)
}

fn length_factor(entities: &impl EntityLookup, unit: u64) -> f64 {
    match unit_factor(entities, unit, 0) {
        Some((Facet::Length, factor)) => factor,
        _ => 1.0,
    }
}

fn angle_factor(entities: &impl EntityLookup, unit: u64) -> f64 {
    if let Some((Facet::PlaneAngle, factor)) = unit_factor(entities, unit, 0) {
        return factor;
    }
    // Any SI angular carrier is accepted, including the metre-name fallback
    // emitted for a plane-angle measure.
    let Some(entity) = entities.get(&unit) else {
        return 1.0;
    };
    if !has_group(entity, "plane_angle_unit") {
        return 1.0;
    }
    let Some(slice) = group_params(entity.keyword, &entity.params, "si_unit") else {
        return 1.0;
    };
    let prefix = match slice.first() {
        Some(Param::Enumeration(prefix)) => si_prefix(prefix).unwrap_or(1.0),
        _ => 1.0,
    };
    let name = match slice.get(1) {
        Some(Param::Enumeration(name)) => &**name,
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

fn length_measure_params(entities: &impl EntityLookup, params: &[Param]) -> Option<f64> {
    let (value, unit) = measure_raw_and_unit(params)?;
    let factor = unit.map_or(1.0, |unit| length_factor(entities, unit));
    Some(value * factor)
}

fn angle_measure_params(entities: &impl EntityLookup, params: &[Param]) -> Option<f64> {
    let (value, unit) = measure_raw_and_unit(params)?;
    let factor = unit.map_or(1.0, |unit| angle_factor(entities, unit));
    Some(value * factor * 180.0 / std::f64::consts::PI)
}

/// Resolve a `*_MEASURE_WITH_UNIT` record id to millimetres.
fn measure_record_mm(entities: &impl EntityLookup, id: u64) -> Option<f64> {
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
fn measure_record_deg(entities: &impl EntityLookup, id: u64) -> Option<f64> {
    let entity = entities.get(&id)?;
    let (slice, named_angle) = if entity.keyword.contains('&') {
        let named_angle = entity
            .keyword
            .split('&')
            .any(|group| group == "plane_angle_measure_with_unit");
        (group_slice(entity, "measure_with_unit")?, named_angle)
    } else if entity.keyword.ends_with("measure_with_unit") {
        (
            entity.params.as_ref(),
            entity.keyword == "plane_angle_measure_with_unit",
        )
    } else {
        return None;
    };
    if !named_angle {
        let unit = match slice.get(1) {
            Some(Param::Reference(unit)) => *unit,
            _ => return None,
        };
        if !matches!(unit_factor(entities, unit, 0), Some((Facet::PlaneAngle, _))) {
            return None;
        }
    }
    angle_measure_params(entities, slice)
}

/// A measure representation item's name and millimetre value.
fn measure_item_value_mm(entities: &impl EntityLookup, id: u64) -> Option<(String, f64)> {
    let entity = entities.get(&id)?;
    if entity.keyword.contains('&') {
        let name = group_slice(entity, "representation_item")
            .and_then(|slice| slice.first())
            .and_then(|param| match param {
                Param::Str(value) => Some(value.to_string()),
                _ => None,
            })
            .unwrap_or_default();
        let slice = group_slice(entity, "measure_with_unit")?;
        let value = length_measure_params(entities, slice)?;
        return Some((name, value));
    }
    if entity.keyword == "measure_representation_item" {
        let name = match entity.params.first() {
            Some(Param::Str(value)) => value.to_string(),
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
    entities: &impl EntityLookup,
    fallback_length: f64,
    param: Option<&Param>,
) -> Option<f64> {
    match param? {
        Param::Reference(id) => measure_record_mm(entities, *id),
        other => number(other).map(|value| value * fallback_length),
    }
}

/// Resolve a measure parameter to degrees, requiring a plane-angle measure.
fn measure_param_deg(
    entities: &impl EntityLookup,
    fallback_angle_to_rad: f64,
    param: Option<&Param>,
) -> Option<f64> {
    match param? {
        Param::Reference(id) => measure_record_deg(entities, *id),
        other => {
            number(other).map(|value| value * fallback_angle_to_rad * 180.0 / std::f64::consts::PI)
        }
    }
}

/// A measure representation item's name and plane-angle value in degrees.
fn measure_item_value_deg(entities: &impl EntityLookup, id: u64) -> Option<(String, f64)> {
    let entity = entities.get(&id)?;
    if entity.keyword.contains('&') {
        let name = group_slice(entity, "representation_item")
            .and_then(|slice| slice.first())
            .and_then(|param| match param {
                Param::Str(value) => Some(value.to_string()),
                _ => None,
            })
            .unwrap_or_default();
        let named_angle = entity
            .keyword
            .split('&')
            .any(|group| group == "plane_angle_measure_with_unit");
        let named_length = entity
            .keyword
            .split('&')
            .any(|group| group == "length_measure_with_unit");
        if named_length && !named_angle {
            return None;
        }
        let slice = group_slice(entity, "measure_with_unit")?;
        if !named_angle {
            let unit = match slice.get(1) {
                Some(Param::Reference(unit)) => *unit,
                _ => return None,
            };
            if !matches!(unit_factor(entities, unit, 0), Some((Facet::PlaneAngle, _))) {
                return None;
            }
        }
        let value = angle_measure_params(entities, slice)?;
        return Some((name, value));
    }
    if entity.keyword == "measure_representation_item" {
        let name = match entity.params.first() {
            Some(Param::Str(value)) => value.to_string(),
            _ => String::new(),
        };
        let value = number(entity.params.get(1)?)?;
        let unit = match entity.params.get(2) {
            Some(Param::Reference(unit)) => *unit,
            _ => return None,
        };
        if !matches!(unit_factor(entities, unit, 0), Some((Facet::PlaneAngle, _))) {
            return None;
        }
        let factor = angle_factor(entities, unit);
        return Some((name, value * factor * 180.0 / std::f64::consts::PI));
    }
    if entity.keyword.ends_with("measure_with_unit") {
        let named_angle = entity.keyword == "plane_angle_measure_with_unit";
        if !named_angle {
            let unit = match entity.params.get(1) {
                Some(Param::Reference(unit)) => *unit,
                _ => return None,
            };
            if !matches!(unit_factor(entities, unit, 0), Some((Facet::PlaneAngle, _))) {
                return None;
            }
        }
        let value = angle_measure_params(entities, &entity.params)?;
        return Some((String::new(), value));
    }
    None
}

fn parse_qualifier(entities: &impl EntityLookup, id: u64) -> Option<PmiQualifier> {
    let qualifier = entities.get(&id)?;
    let kind = qualifier.keyword.to_ascii_uppercase();
    let text = match qualifier.params.first() {
        Some(Param::Str(value)) => Some(value.to_string()),
        Some(Param::Int(value)) => Some(value.to_string()),
        Some(Param::Real(value)) => Some(value.to_string()),
        _ => None,
    };
    let precision = if kind == "PRECISION_QUALIFIER" {
        qualifier.params.first().and_then(integer_param)
    } else {
        None
    };
    let type_name = (kind == "TYPE_QUALIFIER").then(|| text.clone()).flatten();
    let value_format = if kind == "VALUE_FORMAT_TYPE_QUALIFIER" {
        text.as_deref().and_then(parse_value_format)
    } else {
        None
    };
    Some(PmiQualifier {
        entity_id: id,
        kind,
        text,
        precision,
        value_format,
        type_name,
    })
}

fn integer_param(param: &Param) -> Option<i64> {
    match param {
        Param::Int(value) => Some(*value),
        Param::Real(value) if value.is_finite() && value.fract() == 0.0 => Some(*value as i64),
        Param::Str(text) => text.trim().parse().ok(),
        _ => None,
    }
}

fn parse_value_format(text: &str) -> Option<PmiValueFormat> {
    let trimmed = text.trim();
    if trimmed.is_empty() {
        return None;
    }
    let head_end = trimmed
        .find(|c: char| !c.is_ascii_alphanumeric())
        .unwrap_or(trimmed.len());
    let head = &trimmed[..head_end];
    let (code, signed) = match head.strip_suffix('S') {
        Some(code) => (code, true),
        None => (head, false),
    };
    let split = code
        .find(|c: char| c.is_ascii_digit())
        .unwrap_or(code.len());
    let (letters, digits) = code.split_at(split);
    if letters.is_empty()
        || !letters.chars().all(|c| c.is_ascii_uppercase())
        || !digits.chars().all(|c| c.is_ascii_digit())
    {
        return None;
    }
    let mut rest = trimmed[head_end..].trim_start();
    let variable_length = match rest.strip_prefix("..") {
        Some(after) => {
            rest = after;
            true
        }
        None => false,
    };
    let core = rest.split(['E', 'e']).next().unwrap_or("").trim();
    let (integer_digits, fractional_digits) = if !code.starts_with("NR") || core.is_empty() {
        (None, None)
    } else if let Some((whole, fractional)) = core.split_once('.') {
        (
            whole.trim().parse::<u32>().ok(),
            fractional.trim().parse::<u32>().ok(),
        )
    } else {
        (core.parse::<u32>().ok(), None)
    };
    Some(PmiValueFormat {
        format_type: code.to_string(),
        signed,
        variable_length,
        integer_digits,
        fractional_digits,
    })
}

fn resolve_qualifiers(entities: &impl EntityLookup, ids: &[u64]) -> Vec<PmiQualifier> {
    let mut out = Vec::new();
    for &id in ids {
        let Some(qualifier) = parse_qualifier(entities, id) else {
            continue;
        };
        if !out.iter().any(|entry: &PmiQualifier| entry.entity_id == id) {
            out.push(qualifier);
        }
    }
    out
}

fn collect_qualified_item_qualifiers(
    entities: &impl EntityLookup,
) -> BTreeMap<u64, Vec<PmiQualifier>> {
    let mut out = BTreeMap::new();
    for (&id, entity) in entities.iter() {
        let ids = if entity.keyword.contains('&') {
            let Some(slice) = group_slice(entity, "qualified_representation_item") else {
                continue;
            };
            slice.first().map(references_of).unwrap_or_default()
        } else if entity.keyword == "qualified_representation_item" {
            entity.params.get(1).map(references_of).unwrap_or_default()
        } else {
            continue;
        };
        let qualifiers = resolve_qualifiers(entities, &ids);
        if !qualifiers.is_empty() {
            out.insert(id, qualifiers);
        }
    }
    out
}

fn collect_measure_qualification_qualifiers(
    entities: &impl EntityLookup,
) -> BTreeMap<u64, Vec<PmiQualifier>> {
    let mut out: BTreeMap<u64, Vec<PmiQualifier>> = BTreeMap::new();
    for entity in entities.values() {
        if !simple_keyword(entity, "measure_qualification") {
            continue;
        }
        let Some(target) = entity.params.get(2).and_then(reference) else {
            continue;
        };
        let ids = entity.params.get(3).map(references_of).unwrap_or_default();
        let qualifiers = resolve_qualifiers(entities, &ids);
        let entry = out.entry(target).or_default();
        for qualifier in qualifiers {
            if !entry
                .iter()
                .any(|existing| existing.entity_id == qualifier.entity_id)
            {
                entry.push(qualifier);
            }
        }
    }
    out
}

fn qualifiers_for_measure(
    qri: &BTreeMap<u64, Vec<PmiQualifier>>,
    mq: &BTreeMap<u64, Vec<PmiQualifier>>,
    measure: u64,
) -> Vec<PmiQualifier> {
    let mut out = Vec::new();
    for source in [qri.get(&measure), mq.get(&measure)] {
        let Some(qualifiers) = source else {
            continue;
        };
        for qualifier in qualifiers {
            if !out
                .iter()
                .any(|existing: &PmiQualifier| existing.entity_id == qualifier.entity_id)
            {
                out.push(qualifier.clone());
            }
        }
    }
    out
}

fn qualifiers_for_param(
    param: Option<&Param>,
    qri: &BTreeMap<u64, Vec<PmiQualifier>>,
    mq: &BTreeMap<u64, Vec<PmiQualifier>>,
) -> Vec<PmiQualifier> {
    match param {
        Some(Param::Reference(id)) => qualifiers_for_measure(qri, mq, *id),
        _ => Vec::new(),
    }
}

fn measure_ref(param: Option<&Param>) -> Option<u64> {
    match param {
        Some(Param::Reference(id)) => Some(*id),
        _ => None,
    }
}

fn qualified_measure_values(entities: &impl EntityLookup, id: u64) -> (Option<f64>, Option<f64>) {
    if let Some(deg) = measure_record_deg(entities, id) {
        return (None, Some(deg));
    }
    if let Some((_, deg)) = measure_item_value_deg(entities, id) {
        return (None, Some(deg));
    }
    if let Some(mm) = measure_record_mm(entities, id) {
        return (Some(mm), None);
    }
    if let Some((_, mm)) = measure_item_value_mm(entities, id) {
        return (Some(mm), None);
    }
    (None, None)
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

fn select_token_text(param: &Param) -> Option<String> {
    match param {
        Param::Enumeration(token) => Some(token.to_ascii_uppercase()),
        Param::Str(value) if !value.is_empty() => Some(value.to_string()),
        Param::Typed(_, inner) => select_token_text(inner),
        Param::List(items) => items.iter().find_map(select_token_text),
        _ => None,
    }
}

struct ParsedTolerance<'a> {
    kind: ToleranceKind,
    magnitude: Option<&'a Param>,
    aspect: u64,
    datum_system_refs: Vec<u64>,
    modifiers: Vec<String>,
    max_value: Option<&'a Param>,
    defined_unit: Option<&'a Param>,
    area_type: Option<String>,
    second_unit_size: Option<&'a Param>,
    limit_condition: Option<String>,
    displacement: Option<&'a Param>,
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
        if let Some(slice) = group_slice(entity, "geometric_tolerance_with_modifiers") {
            for param in slice {
                collect_enumerations(param, &mut modifiers);
            }
        }
        let max_value = group_slice(entity, "geometric_tolerance_with_maximum_tolerance")
            .and_then(|slice| slice.first());
        let defined_unit = group_slice(entity, "geometric_tolerance_with_defined_unit")
            .and_then(|slice| slice.first());
        let area_slice = group_slice(entity, "geometric_tolerance_with_defined_area_unit");
        let area_type = area_slice
            .and_then(|slice| slice.first())
            .and_then(select_token_text);
        let second_unit_size = area_slice.and_then(|slice| slice.get(1));
        let limit_condition = group_slice(entity, "modified_geometric_tolerance")
            .and_then(|slice| slice.first())
            .and_then(select_token_text);
        let displacement = group_slice(entity, "unequally_disposed_geometric_tolerance")
            .and_then(|slice| slice.first());
        Some(ParsedTolerance {
            kind,
            magnitude,
            aspect,
            datum_system_refs,
            modifiers,
            max_value,
            defined_unit,
            area_type,
            second_unit_size,
            limit_condition,
            displacement,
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
            defined_unit: None,
            area_type: None,
            second_unit_size: None,
            limit_condition: None,
            displacement: None,
        })
    }
}

fn datum_identification(entities: &impl EntityLookup, datum: u64) -> Option<String> {
    let entity = entities.get(&datum)?;
    match entity.keyword {
        "datum" => string_at(&entity.params, 4),
        "common_datum" => string_at(&entity.params, 8),
        _ => None,
    }
}

fn parse_datum_modifiers(
    entities: &impl EntityLookup,
    param: Option<&Param>,
) -> Vec<PmiDatumModifier> {
    let Some(Param::List(items)) = param else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for item in items {
        match item {
            Param::Enumeration(token) => {
                out.push(PmiDatumModifier::Simple(token.to_ascii_uppercase()));
            }
            Param::Reference(id) => {
                let Some(entity) = entities.get(id) else {
                    continue;
                };
                if entity.keyword != "datum_reference_modifier_with_value" {
                    continue;
                }
                let Some(kind) = enum_at(&entity.params, 0) else {
                    continue;
                };
                let Some(value_mm) = entity
                    .params
                    .get(1)
                    .and_then(reference)
                    .and_then(|measure| measure_record_mm(entities, measure))
                else {
                    continue;
                };
                out.push(PmiDatumModifier::WithValue { kind, value_mm });
            }
            _ => {}
        }
    }
    out
}

fn resolve_datum_item(
    entities: &impl EntityLookup,
    param: &Param,
    inherited_modifiers: Option<&Param>,
    out: &mut Vec<PmiDatumReference>,
) {
    match param {
        Param::Reference(id) => {
            if let Some(entity) = entities.get(id)
                && entity.keyword == "datum_reference_element"
            {
                let own = entity
                    .params
                    .get(5)
                    .filter(|param| !matches!(param, Param::Unset | Param::Derived));
                let modifiers = own.or(inherited_modifiers);
                if let Some(base) = entity.params.get(4) {
                    resolve_datum_item(entities, base, modifiers, out);
                }
                return;
            }
            out.push(PmiDatumReference {
                datum: *id,
                identification: datum_identification(entities, *id),
                modifiers: parse_datum_modifiers(entities, inherited_modifiers),
            });
        }
        Param::List(items) => {
            for item in items {
                resolve_datum_item(entities, item, inherited_modifiers, out);
            }
        }
        Param::Typed(_, inner) => {
            resolve_datum_item(entities, inner, inherited_modifiers, out);
        }
        _ => {}
    }
}

fn resolve_datum_references(
    entities: &impl EntityLookup,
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
                let Some(base) = comp.params.get(4) else {
                    continue;
                };
                resolve_datum_item(entities, base, comp.params.get(5), &mut out);
            }
        } else if entity.keyword == "datum_reference" {
            let Some(datum) = entity.params.get(1).and_then(reference) else {
                continue;
            };
            out.push(PmiDatumReference {
                datum,
                identification: datum_identification(entities, datum),
                modifiers: Vec::new(),
            });
        }
    }
    out
}

fn resolve_zone_chain(
    entities: &impl EntityLookup,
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
        match entity.keyword {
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
            "non_uniform_zone_definition" => {
                if entity.params.first().and_then(reference) != Some(zone_id) {
                    continue;
                }
                let boundaries = entity.params.get(1).map(references_of).unwrap_or_default();
                zone_definition = Some(ZoneDefinition::NonUniform { boundaries });
                break;
            }
            "tolerance_zone_definition" => {
                if entity.params.first().and_then(reference) != Some(zone_id) {
                    continue;
                }
                let boundaries = entity.params.get(1).map(references_of).unwrap_or_default();
                zone_definition = Some(ZoneDefinition::ToleranceZone { boundaries });
                break;
            }
            _ => {}
        }
    }
    (zone_shape, zone_definition)
}

fn select_records<'a, T>(
    records: &'a [T],
    wanted: &HashSet<u64>,
    id: impl Fn(&T) -> u64,
) -> HashMap<u64, &'a T> {
    let mut out = HashMap::with_capacity(wanted.len().min(records.len()));
    for record in records {
        let record_id = id(record);
        if wanted.contains(&record_id) {
            out.entry(record_id).or_insert(record);
        }
    }
    out
}

/// Topology records reachable from the PMI identified items, indexed once so
/// each attachment resolves in constant time instead of scanning the file.
struct AttachmentTopology<'a> {
    faces: HashMap<u64, &'a crate::geom::FaceRecord>,
    bounds: HashMap<u64, &'a crate::geom::BoundRecord>,
    loops: HashMap<u64, &'a crate::geom::LoopRecord>,
    oriented_edges: HashMap<u64, &'a crate::geom::OrientedEdgeRecord>,
    edge_curves: HashMap<u64, &'a crate::geom::EdgeCurveRecord>,
    vertices: HashMap<u64, &'a crate::geom::VertexPointRecord>,
}

impl<'a> AttachmentTopology<'a> {
    fn build(file: &'a MappedFile, identified: &HashSet<u64>) -> Self {
        let faces = select_records(&file.faces, identified, |face| face.id);
        let wanted_bounds: HashSet<u64> = faces
            .values()
            .flat_map(|face| face.bounds.iter().copied())
            .collect();
        let bounds = select_records(&file.bounds, &wanted_bounds, |bound| bound.id);
        let wanted_loops: HashSet<u64> = bounds.values().map(|bound| bound.bound).collect();
        let loops = select_records(&file.loops, &wanted_loops, |loop_record| loop_record.id);
        let mut wanted_oriented = identified.clone();
        wanted_oriented.extend(
            loops
                .values()
                .flat_map(|loop_record| loop_record.edges.iter().copied()),
        );
        let oriented_edges = select_records(&file.oriented_edges, &wanted_oriented, |edge| edge.id);
        let mut wanted_edges = identified.clone();
        wanted_edges.extend(oriented_edges.values().map(|edge| edge.element));
        let edge_curves = select_records(&file.edge_curves, &wanted_edges, |edge| edge.id);
        let mut wanted_vertices = HashSet::new();
        for edge in edge_curves.values() {
            wanted_vertices.insert(edge.start);
            wanted_vertices.insert(edge.end);
        }
        let vertices = select_records(&file.vertex_points, &wanted_vertices, |vertex| vertex.id);
        Self {
            faces,
            bounds,
            loops,
            oriented_edges,
            edge_curves,
            vertices,
        }
    }

    fn vertex_point(&self, file: &MappedFile, vertex_id: u64) -> Option<Point3<f64>> {
        let vertex = *self.vertices.get(&vertex_id)?;
        match file.model.point(vertex.point)? {
            MappedPoint::P3(point) => Some(*point),
            MappedPoint::P2(_) => None,
        }
    }

    fn edge_record(&self, id: u64) -> Option<&crate::geom::EdgeCurveRecord> {
        if let Some(edge) = self.edge_curves.get(&id) {
            return Some(*edge);
        }
        let oriented = *self.oriented_edges.get(&id)?;
        self.edge_curves.get(&oriented.element).copied()
    }

    fn edge_endpoints(&self, file: &MappedFile, id: u64) -> Option<(Point3<f64>, Point3<f64>)> {
        let edge = self.edge_record(id)?;
        Some((
            self.vertex_point(file, edge.start)?,
            self.vertex_point(file, edge.end)?,
        ))
    }

    fn face_vertex_centroid(&self, file: &MappedFile, face_id: u64) -> Option<Point3<f64>> {
        let face = *self.faces.get(&face_id)?;
        let mut sum = Vector3::zeros();
        let mut count = 0usize;
        for bound_id in &face.bounds {
            let Some(bound) = self.bounds.get(bound_id) else {
                continue;
            };
            let Some(loop_record) = self.loops.get(&bound.bound) else {
                continue;
            };
            for oriented_id in &loop_record.edges {
                let Some(oriented) = self.oriented_edges.get(oriented_id) else {
                    continue;
                };
                if let Some((v1, v2)) = self.edge_endpoints(file, oriented.element) {
                    sum += v1.coords;
                    sum += v2.coords;
                    count += 2;
                }
            }
        }
        (count > 0).then(|| Point3::from(sum / count as f64))
    }

    fn attachment_anchor(
        &self,
        file: &MappedFile,
        gisu_by_aspect: &BTreeMap<u64, Vec<u64>>,
        aspect: u64,
    ) -> Option<PmiAttachment> {
        let identified = *gisu_by_aspect.get(&aspect)?.first()?;
        let edge_vertices = self.edge_endpoints(file, identified);
        let face_centroid = self.face_vertex_centroid(file, identified);
        Some(PmiAttachment {
            shape_aspect: aspect,
            identified_item: identified,
            edge_vertices,
            face_centroid,
        })
    }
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

fn plane_frame(entities: &impl EntityLookup, file: &MappedFile, plane_id: u64) -> Option<PmiFrame> {
    let entity = entities.get(&plane_id)?;
    let placement = match entity.keyword {
        "plane" => entity.params.get(1).and_then(reference)?,
        "planar_box" => entity.params.get(3).and_then(reference)?,
        _ => return None,
    };
    placement_frame(file, placement)
}

#[derive(Clone, Copy, Default)]
struct DimensionTolerance {
    lower_mm: Option<f64>,
    upper_mm: Option<f64>,
    lower_deg: Option<f64>,
    upper_deg: Option<f64>,
    lower_measure: Option<u64>,
    upper_measure: Option<u64>,
    limits_and_fits: Option<u64>,
}

fn angular_selection_at(params: &[Param], index: usize) -> Option<AngularSelection> {
    match params.get(index) {
        Some(Param::Enumeration(token)) => match token.to_ascii_uppercase().as_str() {
            "EQUAL" => Some(AngularSelection::Equal),
            "LARGE" => Some(AngularSelection::Large),
            "SMALL" => Some(AngularSelection::Small),
            _ => None,
        },
        _ => None,
    }
}

fn expand_value_range_items(instances: &impl EntityLookup, items: Vec<u64>) -> Vec<u64> {
    let mut out = Vec::new();
    for item in items {
        if let Some(entity) = instances.get(&item)
            && entity.keyword == "value_range"
            && let Some(element) = entity.params.get(1)
        {
            out.extend(references_of(element));
            continue;
        }
        out.push(item);
    }
    out
}

fn shape_aspect_subtypes() -> &'static BTreeSet<&'static str> {
    use std::sync::OnceLock;
    static SUBTYPES: OnceLock<BTreeSet<&'static str>> = OnceLock::new();
    SUBTYPES.get_or_init(|| {
        let mut subtypes = BTreeSet::new();
        for schema in [crate::schema::ap214(), crate::schema::ap242()] {
            let Some(base) = schema.entity("shape_aspect") else {
                continue;
            };
            for entity in schema.entities {
                if entity.attributes.len() == 4 && schema.is_subtype(entity, base) {
                    subtypes.insert(entity.name);
                }
            }
        }
        subtypes
    })
}

fn is_shape_aspect_subtype(keyword: &str) -> bool {
    shape_aspect_subtypes().contains(keyword)
}

/// Keywords that can hold any PMI record consumed by the extractor; files
/// are dominated by unrelated geometry records that these loops otherwise
/// scan and parse repeatedly.
fn pmi_record_keywords() -> &'static BTreeSet<&'static str> {
    use std::sync::OnceLock;
    static KEYWORDS: OnceLock<BTreeSet<&'static str>> = OnceLock::new();
    KEYWORDS.get_or_init(|| {
        let mut keywords = shape_aspect_subtypes().clone();
        keywords.extend([
            "shape_aspect",
            "composite_shape_aspect",
            "composite_group_shape_aspect",
            "all_around_shape_aspect",
            "datum_feature",
            "apex",
            "between_shape_aspect",
            "continuos_shape_aspect",
            "continuous_shape_aspect",
            "derived_shape_aspect",
            "geometric_alignment",
            "geometric_node",
            "perpendicular_to",
            "parallel_offset",
            "general_datum_reference",
            "datum_reference_element",
            "common_datum",
            "geometric_item_specific_usage",
            "dimensional_characteristic_representation",
            "plus_minus_tolerance",
            "shape_aspect_relationship",
            "shape_aspect_deriving_relationship",
            "shape_aspect_transition",
            "feature_for_datum_target_relationship",
            "shape_definition_representation",
            "tolerance_zone",
            "annotation_plane",
            "property_definition",
            "dimensional_size",
            "dimensional_size_with_path",
            "dimensional_size_with_datum_feature",
            "angular_size",
            "dimensional_location",
            "dimensional_location_with_path",
            "directed_dimensional_location",
            "angular_location",
            "datum",
            "limits_and_fits",
            "value_range",
            "measure_qualification",
            "geometric_tolerance_relationship",
            "item_identified_representation_usage",
            "characterized_item_within_representation",
            "draughting_model_item_association",
            "draughting_model_item_association_with_placeholder",
            "qualified_representation_item",
            "angularity_tolerance",
            "circular_runout_tolerance",
            "roundness_tolerance",
            "coaxiality_tolerance",
            "concentricity_tolerance",
            "cylindricity_tolerance",
            "flatness_tolerance",
            "parallelism_tolerance",
            "perpendicularity_tolerance",
            "position_tolerance",
            "line_profile_tolerance",
            "surface_profile_tolerance",
            "straightness_tolerance",
            "symmetry_tolerance",
            "total_runout_tolerance",
        ]);
        keywords
    })
}

fn is_pmi_keyword(keyword: &str) -> bool {
    keyword.contains('&') || pmi_record_keywords().contains(keyword)
}

fn parse_shape_aspect(entity: &Entity, instances: &impl EntityLookup) -> Option<PmiShapeAspect> {
    let simple = !entity.keyword.contains('&');
    let (kind, params, keyword) = if simple {
        let keyword = entity.keyword;
        let kind = match keyword {
            "shape_aspect" => ShapeAspectKind::ShapeAspect,
            "composite_shape_aspect" => ShapeAspectKind::Composite,
            "composite_group_shape_aspect" => ShapeAspectKind::CompositeGroup,
            "all_around_shape_aspect" => ShapeAspectKind::AllAround,
            "datum_feature" => ShapeAspectKind::DatumFeature,
            "apex"
            | "between_shape_aspect"
            | "continuos_shape_aspect"
            | "continuous_shape_aspect"
            | "derived_shape_aspect"
            | "geometric_alignment"
            | "geometric_node"
            | "perpendicular_to"
            | "parallel_offset" => ShapeAspectKind::ShapeAspect,
            "general_datum_reference" | "datum_reference_element" => ShapeAspectKind::ShapeAspect,
            "common_datum" => ShapeAspectKind::Composite,
            _ if is_shape_aspect_subtype(keyword) => ShapeAspectKind::ShapeAspect,
            _ => return None,
        };
        (kind, entity.params.as_ref(), keyword.to_string())
    } else {
        let kind = if has_group(entity, "composite_group_shape_aspect") {
            ShapeAspectKind::CompositeGroup
        } else if has_group(entity, "composite_shape_aspect") {
            ShapeAspectKind::Composite
        } else if has_group(entity, "all_around_shape_aspect") {
            ShapeAspectKind::AllAround
        } else if has_group(entity, "datum_feature") {
            ShapeAspectKind::DatumFeature
        } else if has_group(entity, "shape_aspect") {
            ShapeAspectKind::ShapeAspect
        } else {
            return None;
        };
        let keyword = match kind {
            ShapeAspectKind::CompositeGroup => "composite_group_shape_aspect",
            ShapeAspectKind::Composite => "composite_shape_aspect",
            ShapeAspectKind::AllAround => "all_around_shape_aspect",
            ShapeAspectKind::DatumFeature => "datum_feature",
            ShapeAspectKind::ShapeAspect => "shape_aspect",
        };
        (
            kind,
            group_slice(entity, "shape_aspect")?,
            keyword.to_string(),
        )
    };
    let offset = if keyword == "parallel_offset" {
        params.get(4).and_then(reference)
    } else {
        None
    };
    let (datum_base, datum_base_elements, datum_modifiers) =
        if keyword == "general_datum_reference" || keyword == "datum_reference_element" {
            let (base, elements) = match params.get(4) {
                Some(Param::Reference(id)) => (Some(*id), Vec::new()),
                Some(param) => (None, references_of(param)),
                None => (None, Vec::new()),
            };
            (
                base,
                elements,
                parse_datum_modifiers(instances, params.get(5)),
            )
        } else {
            (None, Vec::new(), Vec::new())
        };
    let common = keyword == "common_datum";
    Some(PmiShapeAspect {
        entity_id: entity.id,
        keyword,
        kind,
        name: string_at(params, 0),
        description: string_at(params, 1),
        of_shape: params.get(2).and_then(reference),
        product_definitional: boolean_at(params, 3),
        offset,
        datum_base,
        datum_base_elements,
        datum_modifiers,
        datum_name: if common { string_at(params, 4) } else { None },
        datum_description: if common { string_at(params, 5) } else { None },
        datum_of_shape: if common {
            params.get(6).and_then(reference)
        } else {
            None
        },
        datum_product_definitional: if common { boolean_at(params, 7) } else { None },
        datum_identification: if common { string_at(params, 8) } else { None },
    })
}

fn parse_shape_aspect_relationship(entity: &Entity) -> Option<PmiShapeAspectRelationship> {
    let simple = !entity.keyword.contains('&');
    let deriving = if simple {
        entity.keyword == "shape_aspect_deriving_relationship"
    } else {
        has_group(entity, "shape_aspect_deriving_relationship")
    };
    let transition = simple && entity.keyword == "shape_aspect_transition";
    let relation = if simple {
        entity.keyword == "shape_aspect_relationship" || deriving || transition
    } else {
        has_group(entity, "shape_aspect_relationship")
    };
    if !relation {
        return None;
    }
    let (params, keyword) = if simple {
        (entity.params.as_ref(), entity.keyword.to_string())
    } else {
        (
            group_slice(entity, "shape_aspect_relationship")?,
            if deriving {
                "shape_aspect_deriving_relationship".to_string()
            } else {
                "shape_aspect_relationship".to_string()
            },
        )
    };
    Some(PmiShapeAspectRelationship {
        entity_id: entity.id,
        keyword,
        deriving,
        name: string_at(params, 0),
        description: string_at(params, 1),
        relating: params.get(2).and_then(reference),
        related: params.get(3).and_then(reference),
    })
}

#[derive(Clone, Copy, Default)]
struct TargetParameters {
    length_mm: Option<f64>,
    width_mm: Option<f64>,
    axis: Option<PmiFrame>,
}

fn build_pmi(instances: &impl EntityLookup, file: &MappedFile) -> PmiModel {
    let mut gisu_by_aspect: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut dcr_by_characteristic: BTreeMap<u64, u64> = BTreeMap::new();
    let mut plus_minus: BTreeMap<u64, DimensionTolerance> = BTreeMap::new();
    let mut feature_by_datum: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut target_feature_aspect: BTreeMap<u64, u64> = BTreeMap::new();
    let mut repr_by_property: BTreeMap<u64, u64> = BTreeMap::new();
    let mut zone_by_target: BTreeMap<u64, (u64, Option<u64>)> = BTreeMap::new();
    let mut plane_item_by_callout: BTreeMap<u64, u64> = BTreeMap::new();
    let qri_qualifiers = collect_qualified_item_qualifiers(instances);
    let mq_qualifiers = collect_measure_qualification_qualifiers(instances);
    let candidates: Vec<&Entity> = instances
        .values()
        .filter(|entity| is_pmi_keyword(entity.keyword))
        .collect();

    for &entity in &candidates {
        let id = entity.id;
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
            let entry = plus_minus.entry(characteristic).or_default();
            if value_entity.keyword == "tolerance_value" {
                let lower = value_entity.params.first();
                let upper = value_entity.params.get(1);
                entry.lower_mm =
                    measure_param_mm(instances, file.units.length_to_mm, lower).map(f64::abs);
                entry.upper_mm =
                    measure_param_mm(instances, file.units.length_to_mm, upper).map(f64::abs);
                entry.lower_deg =
                    measure_param_deg(instances, file.units.angle_to_rad, lower).map(f64::abs);
                entry.upper_deg =
                    measure_param_deg(instances, file.units.angle_to_rad, upper).map(f64::abs);
                entry.lower_measure = measure_ref(lower);
                entry.upper_measure = measure_ref(upper);
            } else if value_entity.keyword == "limits_and_fits" {
                entry.limits_and_fits = Some(value_id);
            }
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
    for &entity in &candidates {
        let property_id = entity.id;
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

    let identified_items: HashSet<u64> = gisu_by_aspect
        .values()
        .flat_map(|items| items.iter().copied())
        .collect();
    let topology = AttachmentTopology::build(file, &identified_items);
    let mut out = PmiModel::default();

    for &entity in &candidates {
        let id = entity.id;
        let is_with_datum_feature = simple_keyword(entity, "dimensional_size_with_datum_feature");
        let is_angular =
            simple_keyword(entity, "angular_size") || simple_keyword(entity, "angular_location");
        let is_size = simple_keyword(entity, "dimensional_size")
            || simple_keyword(entity, "dimensional_size_with_path")
            || simple_keyword(entity, "dimensional_size_with_datum_feature")
            || simple_keyword(entity, "angular_size");
        let is_location = simple_keyword(entity, "dimensional_location")
            || simple_keyword(entity, "dimensional_location_with_path")
            || simple_keyword(entity, "directed_dimensional_location")
            || simple_keyword(entity, "angular_location");
        if !is_size && !is_location {
            continue;
        }
        let relating_aspect = if is_location {
            entity.params.get(2).and_then(reference)
        } else {
            None
        };
        let related_aspect = if is_location {
            entity.params.get(3).and_then(reference)
        } else {
            None
        };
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
        let name = if is_with_datum_feature {
            string_at(&entity.params, 5).or_else(|| string_at(&entity.params, 0))
        } else {
            first_string(&entity.params)
        };
        let (
            shape_aspect_name,
            shape_aspect_description,
            shape_aspect_of_shape,
            shape_aspect_product_definitional,
            shape_aspect_applies_to,
        ) = if is_with_datum_feature {
            (
                string_at(&entity.params, 0),
                string_at(&entity.params, 1),
                entity.params.get(2).and_then(reference),
                boolean_at(&entity.params, 3),
                entity.params.get(4).and_then(reference),
            )
        } else {
            (None, None, None, None, None)
        };
        let path = if simple_keyword(entity, "dimensional_size_with_path") {
            entity.params.get(2).and_then(reference)
        } else if simple_keyword(entity, "dimensional_location_with_path") {
            entity.params.get(4).and_then(reference)
        } else {
            None
        };
        let angle_selection = if simple_keyword(entity, "angular_size") {
            angular_selection_at(&entity.params, 2)
        } else if simple_keyword(entity, "angular_location") {
            angular_selection_at(&entity.params, 4)
        } else {
            None
        };
        let mut nominal_mm = None;
        let mut upper_limit_mm = None;
        let mut lower_limit_mm = None;
        let mut nominal_deg = None;
        let mut upper_limit_deg = None;
        let mut lower_limit_deg = None;
        let mut nominal_qualifiers = Vec::new();
        let mut upper_limit_qualifiers = Vec::new();
        let mut lower_limit_qualifiers = Vec::new();
        if let Some(representation_id) = dcr_by_characteristic.get(&id).copied()
            && let Some(representation) = instances.get(&representation_id)
            && representation.keyword == "shape_dimension_representation"
        {
            let items = expand_value_range_items(instances, representation_items(representation));
            for item in items {
                let qualifiers = qualifiers_for_measure(&qri_qualifiers, &mq_qualifiers, item);
                if is_angular {
                    let Some((item_name, value)) = measure_item_value_deg(instances, item) else {
                        continue;
                    };
                    let lowered = item_name.to_ascii_lowercase();
                    if lowered.contains("upper") || lowered.contains("maximum") {
                        upper_limit_deg = Some(value);
                        upper_limit_qualifiers = qualifiers;
                    } else if lowered.contains("lower") || lowered.contains("minimum") {
                        lower_limit_deg = Some(value);
                        lower_limit_qualifiers = qualifiers;
                    } else if nominal_deg.is_none() {
                        nominal_deg = Some(value);
                        nominal_qualifiers = qualifiers;
                    }
                } else {
                    let Some((item_name, value_mm)) = measure_item_value_mm(instances, item) else {
                        continue;
                    };
                    let lowered = item_name.to_ascii_lowercase();
                    if lowered.contains("upper") || lowered.contains("maximum") {
                        upper_limit_mm = Some(value_mm);
                        upper_limit_qualifiers = qualifiers;
                    } else if lowered.contains("lower") || lowered.contains("minimum") {
                        lower_limit_mm = Some(value_mm);
                        lower_limit_qualifiers = qualifiers;
                    } else if nominal_mm.is_none() {
                        nominal_mm = Some(value_mm);
                        nominal_qualifiers = qualifiers;
                    }
                }
            }
        }
        if nominal_mm.is_none()
            && nominal_deg.is_none()
            && upper_limit_mm.is_none()
            && lower_limit_mm.is_none()
            && upper_limit_deg.is_none()
            && lower_limit_deg.is_none()
        {
            continue;
        }
        let attachments = aspects
            .iter()
            .filter_map(|aspect| topology.attachment_anchor(file, &gisu_by_aspect, *aspect))
            .collect();
        let tolerance = plus_minus.get(&id).copied().unwrap_or_default();
        let upper_deviation_qualifiers = tolerance
            .upper_measure
            .map(|measure| qualifiers_for_measure(&qri_qualifiers, &mq_qualifiers, measure))
            .unwrap_or_default();
        let lower_deviation_qualifiers = tolerance
            .lower_measure
            .map(|measure| qualifiers_for_measure(&qri_qualifiers, &mq_qualifiers, measure))
            .unwrap_or_default();
        out.dimensions.push(PmiDimension {
            entity_id: id,
            keyword: entity.keyword.to_string(),
            name,
            shape_aspect_name,
            shape_aspect_description,
            shape_aspect_of_shape,
            shape_aspect_product_definitional,
            shape_aspect_applies_to,
            relating_aspect,
            related_aspect,
            is_location,
            is_angular,
            angle_selection,
            path,
            nominal_mm,
            upper_deviation_mm: tolerance.upper_mm,
            lower_deviation_mm: tolerance.lower_mm,
            upper_limit_mm,
            lower_limit_mm,
            nominal_deg,
            upper_deviation_deg: tolerance.upper_deg,
            lower_deviation_deg: tolerance.lower_deg,
            upper_limit_deg,
            lower_limit_deg,
            limits_and_fits: tolerance.limits_and_fits,
            nominal_qualifiers,
            upper_limit_qualifiers,
            lower_limit_qualifiers,
            upper_deviation_qualifiers,
            lower_deviation_qualifiers,
            attachments,
        });
    }

    for &entity in &candidates {
        let id = entity.id;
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
        let defined_unit_size_mm =
            measure_param_mm(instances, file.units.length_to_mm, parsed.defined_unit);
        let second_unit_size_mm =
            measure_param_mm(instances, file.units.length_to_mm, parsed.second_unit_size);
        let displacement_mm =
            measure_param_mm(instances, file.units.length_to_mm, parsed.displacement);
        let magnitude_qualifiers =
            qualifiers_for_param(parsed.magnitude, &qri_qualifiers, &mq_qualifiers);
        let max_value_qualifiers =
            qualifiers_for_param(parsed.max_value, &qri_qualifiers, &mq_qualifiers);
        let (zone_shape, zone_definition) = resolve_zone_chain(instances, &zone_by_target, id);
        let datum_references = resolve_datum_references(instances, &parsed.datum_system_refs);
        let attachments = topology
            .attachment_anchor(file, &gisu_by_aspect, parsed.aspect)
            .into_iter()
            .collect();
        out.geometric_tolerances.push(PmiGeometricTolerance {
            entity_id: id,
            kind: parsed.kind,
            value_mm,
            material_requirement,
            other_modifiers,
            max_value_mm,
            defined_unit_size_mm,
            area_unit_type: parsed.area_type,
            second_unit_size_mm,
            limit_condition: parsed.limit_condition,
            displacement_mm,
            magnitude_qualifiers,
            max_value_qualifiers,
            zone_shape,
            zone_definition,
            datum_references,
            attachments,
        });
    }

    for &entity in &candidates {
        let id = entity.id;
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
                    keyword: feature_entity.keyword.to_string(),
                    kind_token,
                    number,
                    length_mm: parameters.length_mm,
                    width_mm: parameters.width_mm,
                    axis: parameters.axis,
                });
                if let Some(aspect) = target_feature_aspect.get(&feature) {
                    if let Some(anchor) = topology.attachment_anchor(file, &gisu_by_aspect, *aspect)
                    {
                        attachments.push(anchor);
                    }
                }
                continue;
            }
            if let Some(anchor) = topology.attachment_anchor(file, &gisu_by_aspect, feature) {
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

    for &entity in &candidates {
        let id = entity.id;
        if simple_keyword(entity, "limits_and_fits") {
            out.limits_and_fits.push(PmiLimitsAndFits {
                entity_id: id,
                form_variance: string_at(&entity.params, 0),
                zone_variance: string_at(&entity.params, 1),
                grade: string_at(&entity.params, 2),
                source: string_at(&entity.params, 3),
            });
        } else if simple_keyword(entity, "value_range") {
            out.value_ranges.push(PmiValueRange {
                entity_id: id,
                name: string_at(&entity.params, 0),
                items: entity.params.get(1).map(references_of).unwrap_or_default(),
            });
        } else if simple_keyword(entity, "measure_qualification") {
            let qualifier_ids = entity.params.get(3).map(references_of).unwrap_or_default();
            let qualifiers = resolve_qualifiers(instances, &qualifier_ids);
            let qualified_measure = entity.params.get(2).and_then(reference);
            let (qualified_value_mm, qualified_value_deg) = qualified_measure
                .map(|target| qualified_measure_values(instances, target))
                .unwrap_or((None, None));
            let qualified_item_qualifiers = qualified_measure
                .and_then(|target| qri_qualifiers.get(&target).cloned())
                .unwrap_or_default();
            out.measure_qualifications.push(PmiMeasureQualification {
                entity_id: id,
                name: string_at(&entity.params, 0),
                description: string_at(&entity.params, 1),
                qualified_measure,
                qualifiers,
                qualified_value_mm,
                qualified_value_deg,
                qualified_item_qualifiers,
            });
        } else if simple_keyword(entity, "geometric_tolerance_relationship") {
            out.geometric_tolerance_relationships
                .push(PmiGeometricToleranceRelationship {
                    entity_id: id,
                    name: string_at(&entity.params, 0),
                    description: string_at(&entity.params, 1),
                    relating: entity.params.get(2).and_then(reference),
                    related: entity.params.get(3).and_then(reference),
                });
        } else if simple_keyword(entity, "item_identified_representation_usage") {
            out.item_usages.push(PmiItemUsage {
                entity_id: id,
                name: string_at(&entity.params, 0),
                description: string_at(&entity.params, 1),
                definition: entity
                    .params
                    .get(2)
                    .map(references_of)
                    .and_then(|refs| refs.first().copied()),
                used_representation: entity.params.get(3).and_then(reference),
                identified_items: entity.params.get(4).map(references_of).unwrap_or_default(),
            });
        } else if simple_keyword(entity, "characterized_item_within_representation") {
            out.characterized_items.push(PmiCharacterizedItem {
                entity_id: id,
                name: string_at(&entity.params, 0),
                description: string_at(&entity.params, 1),
                item: entity.params.get(2).and_then(reference),
                representation: entity.params.get(3).and_then(reference),
            });
        } else if let Some(aspect) = parse_shape_aspect(entity, instances) {
            out.shape_aspects.push(aspect);
        } else if let Some(relationship) = parse_shape_aspect_relationship(entity) {
            out.shape_aspect_relationships.push(relationship);
        }
    }

    for &entity in &candidates {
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
            entity_id: entity.id,
            owner_entity_id,
            origin: frame.origin,
            normal: frame.normal,
            x_direction: frame.x_direction,
            placeholder: if entity.keyword == "draughting_model_item_association_with_placeholder" {
                entity.params.get(5).and_then(reference)
            } else {
                None
            },
        });
    }

    out
}

/// Extracts PMI records from the buffered instances into `file`.
pub(crate) fn extract_pmi(instances: &impl EntityLookup, file: &mut MappedFile) {
    let pmi = build_pmi(instances, file);
    file.pmi = pmi;
}
#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;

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

    #[test]
    fn angular_dimensions_limits_fits_and_residual_pmi_records_extract() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.017453292519943295),#2);\n\
#4=( CONVERSION_BASED_UNIT('DEGREE',#3) NAMED_UNIT(*) PLANE_ANGLE_UNIT() );\n\
#10=SHAPE_ASPECT('','',#4,.F.);\n\
#11=ANGULAR_LOCATION('angle',$,#10,#10,.LARGE.);\n\
#12=( MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(60.0),#4) PLANE_ANGLE_MEASURE_WITH_UNIT() REPRESENTATION_ITEM('nominal value') );\n\
#13=SHAPE_DIMENSION_REPRESENTATION('',(#12),#4);\n\
#14=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#11,#13);\n\
#15=( MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(-0.5),#4) PLANE_ANGLE_MEASURE_WITH_UNIT() REPRESENTATION_ITEM('') );\n\
#16=( MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.5),#4) PLANE_ANGLE_MEASURE_WITH_UNIT() REPRESENTATION_ITEM('') );\n\
#17=TOLERANCE_VALUE(#15,#16);\n\
#18=PLUS_MINUS_TOLERANCE(#17,#11);\n\
#20=SHAPE_ASPECT('D16','',#10,.T.);\n\
#21=DIMENSIONAL_SIZE(#20,'diametral size dimension');\n\
#22=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(LENGTH_MEASURE(0.95),#1) REPRESENTATION_ITEM('lower limit') );\n\
#23=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(LENGTH_MEASURE(1.05),#1) REPRESENTATION_ITEM('upper limit') );\n\
#24=VALUE_RANGE('D16',SET_REPRESENTATION_ITEM((#22,#23)));\n\
#25=SHAPE_DIMENSION_REPRESENTATION('D16',(#24),#1);\n\
#26=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#21,#25);\n\
#27=DIMENSIONAL_SIZE(#20,'diameter');\n\
#28=LIMITS_AND_FITS('G6','hole','','');\n\
#29=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(LENGTH_MEASURE(12.0),#1) REPRESENTATION_ITEM('nominal value') );\n\
#30=SHAPE_DIMENSION_REPRESENTATION('D17',(#29),#1);\n\
#31=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#27,#30);\n\
#32=PLUS_MINUS_TOLERANCE(#28,#27);\n\
#33=VALUE_FORMAT_TYPE_QUALIFIER('NR2 0.2');\n\
#34=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.2),#1);\n\
#35=MEASURE_QUALIFICATION('q','desc',#34,(#33));\n\
#36=( GEOMETRIC_TOLERANCE('a','',#34,#10) FLATNESS_TOLERANCE() );\n\
#37=( GEOMETRIC_TOLERANCE('b','',#34,#10) FLATNESS_TOLERANCE() );\n\
#38=GEOMETRIC_TOLERANCE_RELATIONSHIP('composite','',#36,#37);\n\
#40=SHAPE_REPRESENTATION('',(),#1);\n\
#41=DRAUGHTING_CALLOUT('callout',());\n\
#42=ITEM_IDENTIFIED_REPRESENTATION_USAGE('comp','desc',#10,#40,SET_REPRESENTATION_ITEM((#33,#34)));\n\
#43=CHARACTERIZED_ITEM_WITHIN_REPRESENTATION('ci','desc',#41,#40);\n\
#44=COMPOSITE_SHAPE_ASPECT('csa','composite',#10,.T.);\n\
#45=COMPOSITE_GROUP_SHAPE_ASPECT('cgsa','group',#10,.F.);\n\
#46=ALL_AROUND_SHAPE_ASPECT('all','around',#10,.T.);\n\
#47=DATUM_FEATURE('df','feature',#10,.T.);\n\
#48=( COMPOSITE_GROUP_SHAPE_ASPECT() COMPOSITE_SHAPE_ASPECT() DATUM_FEATURE() SHAPE_ASPECT('complex','composite',#10,.T.) );\n\
#49=SHAPE_ASPECT_DERIVING_RELATIONSHIP('derived','desc',#10,#44);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let pmi = file.pmi();

        let angular = pmi
            .dimensions
            .iter()
            .find(|dimension| dimension.entity_id == 11)
            .unwrap();
        assert!(angular.is_location);
        assert!(angular.is_angular);
        assert_eq!(angular.angle_selection, Some(AngularSelection::Large));
        assert!(angular.nominal_mm.is_none());
        assert!((angular.nominal_deg.unwrap() - 60.0).abs() < 1e-9);
        assert!((angular.upper_deviation_deg.unwrap() - 0.5).abs() < 1e-9);
        assert!((angular.lower_deviation_deg.unwrap() - 0.5).abs() < 1e-9);

        let range = pmi
            .dimensions
            .iter()
            .find(|dimension| dimension.entity_id == 21)
            .unwrap();
        assert!(!range.is_angular);
        assert!(range.nominal_mm.is_none());
        assert!((range.lower_limit_mm.unwrap() - 0.95).abs() < 1e-9);
        assert!((range.upper_limit_mm.unwrap() - 1.05).abs() < 1e-9);
        assert_eq!(pmi.value_ranges.len(), 1);
        assert_eq!(pmi.value_ranges[0].entity_id, 24);
        assert_eq!(pmi.value_ranges[0].name.as_deref(), Some("D16"));
        assert_eq!(pmi.value_ranges[0].items, vec![22, 23]);

        let fitted = pmi
            .dimensions
            .iter()
            .find(|dimension| dimension.entity_id == 27)
            .unwrap();
        assert!((fitted.nominal_mm.unwrap() - 12.0).abs() < 1e-9);
        assert_eq!(fitted.limits_and_fits, Some(28));
        assert_eq!(pmi.limits_and_fits.len(), 1);
        let limits = &pmi.limits_and_fits[0];
        assert_eq!(limits.entity_id, 28);
        assert_eq!(limits.form_variance.as_deref(), Some("G6"));
        assert_eq!(limits.zone_variance.as_deref(), Some("hole"));
        assert!(limits.grade.is_none());
        assert!(limits.source.is_none());

        assert_eq!(pmi.measure_qualifications.len(), 1);
        let qualification = &pmi.measure_qualifications[0];
        assert_eq!(qualification.entity_id, 35);
        assert_eq!(qualification.name.as_deref(), Some("q"));
        assert_eq!(qualification.description.as_deref(), Some("desc"));
        assert_eq!(qualification.qualified_measure, Some(34));
        assert_eq!(qualification.qualifiers.len(), 1);
        assert_eq!(
            qualification.qualifiers[0].kind,
            "VALUE_FORMAT_TYPE_QUALIFIER"
        );
        assert_eq!(qualification.qualifiers[0].text.as_deref(), Some("NR2 0.2"));

        assert_eq!(pmi.geometric_tolerance_relationships.len(), 1);
        let relation = &pmi.geometric_tolerance_relationships[0];
        assert_eq!(relation.entity_id, 38);
        assert_eq!(relation.name.as_deref(), Some("composite"));
        assert_eq!(relation.relating, Some(36));
        assert_eq!(relation.related, Some(37));

        assert_eq!(pmi.item_usages.len(), 1);
        let usage = &pmi.item_usages[0];
        assert_eq!(usage.entity_id, 42);
        assert_eq!(usage.definition, Some(10));
        assert_eq!(usage.used_representation, Some(40));
        assert_eq!(usage.identified_items, vec![33, 34]);

        assert_eq!(pmi.characterized_items.len(), 1);
        let item = &pmi.characterized_items[0];
        assert_eq!(item.entity_id, 43);
        assert_eq!(item.name.as_deref(), Some("ci"));
        assert_eq!(item.description.as_deref(), Some("desc"));
        assert_eq!(item.item, Some(41));
        assert_eq!(item.representation, Some(40));

        let complex = pmi
            .shape_aspects
            .iter()
            .find(|aspect| aspect.entity_id == 48)
            .unwrap();
        assert_eq!(complex.kind, ShapeAspectKind::CompositeGroup);
        assert_eq!(complex.name.as_deref(), Some("complex"));
        assert_eq!(complex.description.as_deref(), Some("composite"));
        assert_eq!(complex.of_shape, Some(10));
        assert_eq!(complex.product_definitional, Some(true));
        assert_eq!(
            pmi.shape_aspects
                .iter()
                .find(|aspect| aspect.entity_id == 44)
                .unwrap()
                .kind,
            ShapeAspectKind::Composite
        );
        let grouped = pmi
            .shape_aspects
            .iter()
            .find(|aspect| aspect.entity_id == 45)
            .unwrap();
        assert_eq!(grouped.kind, ShapeAspectKind::CompositeGroup);
        assert_eq!(grouped.product_definitional, Some(false));
        assert_eq!(
            pmi.shape_aspects
                .iter()
                .find(|aspect| aspect.entity_id == 46)
                .unwrap()
                .kind,
            ShapeAspectKind::AllAround
        );
        assert_eq!(
            pmi.shape_aspects
                .iter()
                .find(|aspect| aspect.entity_id == 47)
                .unwrap()
                .kind,
            ShapeAspectKind::DatumFeature
        );

        assert_eq!(pmi.shape_aspect_relationships.len(), 1);
        let derived = &pmi.shape_aspect_relationships[0];
        assert_eq!(derived.entity_id, 49);
        assert!(derived.deriving);
        assert_eq!(derived.name.as_deref(), Some("derived"));
        assert_eq!(derived.relating, Some(10));
        assert_eq!(derived.related, Some(44));
    }

    #[test]
    fn measure_qualification_numerics_and_qri_links_extract() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#4=CARTESIAN_POINT('',(0.,0.,0.));\n\
#5=SHAPE_ASPECT('','',#4,.T.);\n\
#6=VALUE_FORMAT_TYPE_QUALIFIER('NR2S 3.2');\n\
#7=PRECISION_QUALIFIER(4);\n\
#8=TYPE_QUALIFIER('minimum');\n\
#9=VALUE_FORMAT_TYPE_QUALIFIER('NR2..2.3');\n\
#10=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(LENGTH_MEASURE(10.),#1) QUALIFIED_REPRESENTATION_ITEM((#6)) REPRESENTATION_ITEM('nominal value') );\n\
#11=SHAPE_DIMENSION_REPRESENTATION('',(#10),#3);\n\
#12=DIMENSIONAL_SIZE(#5,'width');\n\
#13=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#12,#11);\n\
#14=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.2),#1);\n\
#15=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.1),#1);\n\
#16=TOLERANCE_VALUE(#15,#14);\n\
#17=PLUS_MINUS_TOLERANCE(#16,#12);\n\
#18=MEASURE_QUALIFICATION('dev','',#14,(#6));\n\
#19=MEASURE_QUALIFICATION('dev2','',#15,(#9));\n\
#20=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.05),#1);\n\
#21=( GEOMETRIC_TOLERANCE('tol','',#20,#5) FLATNESS_TOLERANCE() );\n\
#22=MEASURE_QUALIFICATION('tolq','',#20,(#8));\n\
#23=MEASURE_QUALIFICATION('qri','desc',#10,(#7,#8));\n\
#24=PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.5),#2);\n\
#25=MEASURE_QUALIFICATION('ang','',#24,());\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let pmi = file.pmi();

        let qualification = |id: u64| {
            pmi.measure_qualifications
                .iter()
                .find(|record| record.entity_id == id)
                .unwrap()
        };
        let format = qualification(18).qualifiers[0]
            .value_format
            .clone()
            .unwrap();
        assert_eq!(format.format_type, "NR2");
        assert!(format.signed);
        assert!(!format.variable_length);
        assert_eq!(format.integer_digits, Some(3));
        assert_eq!(format.fractional_digits, Some(2));
        assert_eq!(qualification(18).qualified_value_mm, Some(0.2));
        assert_eq!(qualification(18).qualified_value_deg, None);
        assert!(qualification(18).qualified_item_qualifiers.is_empty());

        let variable = qualification(19).qualifiers[0]
            .value_format
            .clone()
            .unwrap();
        assert_eq!(variable.format_type, "NR2");
        assert!(!variable.signed);
        assert!(variable.variable_length);
        assert_eq!(variable.integer_digits, Some(2));
        assert_eq!(variable.fractional_digits, Some(3));

        let precision = &qualification(23).qualifiers[0];
        assert_eq!(precision.kind, "PRECISION_QUALIFIER");
        assert_eq!(precision.text.as_deref(), Some("4"));
        assert_eq!(precision.precision, Some(4));
        assert!(precision.value_format.is_none());
        assert!(precision.type_name.is_none());
        let kind = &qualification(23).qualifiers[1];
        assert_eq!(kind.kind, "TYPE_QUALIFIER");
        assert_eq!(kind.type_name.as_deref(), Some("minimum"));
        assert!(kind.precision.is_none());
        assert_eq!(qualification(23).qualified_value_mm, Some(10.0));
        assert_eq!(qualification(23).qualified_item_qualifiers.len(), 1);
        assert_eq!(
            qualification(23).qualified_item_qualifiers[0]
                .value_format
                .as_ref()
                .unwrap()
                .format_type,
            "NR2"
        );
        assert_eq!(qualification(25).qualified_value_mm, None);
        assert!(
            (qualification(25).qualified_value_deg.unwrap() - 0.5_f64.to_degrees()).abs() < 1e-9
        );

        let dimension = pmi
            .dimensions
            .iter()
            .find(|dimension| dimension.entity_id == 12)
            .unwrap();
        assert_eq!(dimension.nominal_mm, Some(10.0));
        assert_eq!(
            dimension
                .nominal_qualifiers
                .iter()
                .map(|qualifier| qualifier.entity_id)
                .collect::<Vec<_>>(),
            vec![6, 7, 8]
        );
        assert_eq!(
            dimension
                .upper_deviation_qualifiers
                .iter()
                .map(|qualifier| qualifier.entity_id)
                .collect::<Vec<_>>(),
            vec![6]
        );
        assert_eq!(
            dimension
                .lower_deviation_qualifiers
                .iter()
                .map(|qualifier| qualifier.entity_id)
                .collect::<Vec<_>>(),
            vec![9]
        );
        assert!(dimension.upper_limit_qualifiers.is_empty());

        let tolerance = pmi
            .geometric_tolerances
            .iter()
            .find(|tolerance| tolerance.entity_id == 21)
            .unwrap();
        assert_eq!(
            tolerance
                .magnitude_qualifiers
                .iter()
                .map(|qualifier| qualifier.entity_id)
                .collect::<Vec<_>>(),
            vec![8]
        );
        assert!(tolerance.max_value_qualifiers.is_empty());
    }
}
