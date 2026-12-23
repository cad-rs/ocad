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

use nalgebra::{Point3, Vector3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_math::Tolerances;
use ocad_topo::FaceId;

use crate::access::{
    entities_matching, first_string, has_group, keyword_has_group, number_of, reference_at,
    reference_of, simple_keyword, string_at,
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

/// Relative tolerance used when comparing a stated validation figure with the
/// measured bodies.
pub const VALIDATION_RELATIVE_TOLERANCE: f64 = 1e-3;

/// Outcome of comparing one stated validation item with the imported bodies.
#[derive(Debug, Clone, PartialEq)]
pub enum ValidationCheckStatus {
    /// The measured bodies agree with the stated figure within tolerance.
    Matched,
    /// The measured bodies do not agree with the stated figure.
    Mismatched,
    /// The figure could not be measured (missing target, unmeasured body or
    /// unsupported tessellation/measurement).
    Unchecked,
}

/// One stated validation item compared against the bodies of its product
/// definition.
#[derive(Debug, Clone, PartialEq)]
pub struct ValidationCheck {
    /// `PROPERTY_DEFINITION_REPRESENTATION` entity id.
    pub pdr_entity: u64,
    /// `PROPERTY_DEFINITION` entity id.
    pub property_entity: u64,
    /// Resolved product definition, when the target names a part shape.
    pub product_definition: Option<u64>,
    /// Stated quantity in millimetres.
    pub quantity: ValidationQuantity,
    /// Measured quantity when available.
    pub measured: Option<ValidationQuantity>,
    /// Comparison outcome.
    pub status: ValidationCheckStatus,
    /// Human-readable explanation.
    pub message: String,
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

    /// Compares every stated validation item against the bodies imported for
    /// its product definition. Values are compared in millimetres with a
    /// relative tolerance of [`VALIDATION_RELATIVE_TOLERANCE`].
    pub fn check_validation(&self, t: &Tolerances) -> Vec<ValidationCheck> {
        let mut out = Vec::new();
        for property in &self.validation.properties {
            let definition = property.product_definition;
            let measured = definition.map(|definition| measure_definition(self, definition, t));
            let label = property
                .description
                .as_deref()
                .filter(|text| !text.trim().is_empty())
                .unwrap_or("validation figure");
            for item in &property.items {
                let skip = |reason: &str| ValidationCheck {
                    pdr_entity: property.pdr_entity,
                    property_entity: property.property_entity,
                    product_definition: definition,
                    quantity: item.quantity,
                    measured: None,
                    status: ValidationCheckStatus::Unchecked,
                    message: format!("{label}: {reason}"),
                };
                if !matches!(property.target, ValidationTarget::ProductDefinitionShape(_)) {
                    out.push(skip(
                        "shape aspect target is not compared with whole part bodies",
                    ));
                    continue;
                }
                let Some(definition) = definition else {
                    out.push(skip("target is not a product definition shape"));
                    continue;
                };
                let Some(measured) = &measured else {
                    out.push(skip("part bodies could not be read"));
                    continue;
                };
                let check = compare_quantity(property, item.quantity, measured, label, definition);
                out.push(check);
            }
        }
        out
    }
}

struct MeasuredPart {
    solid_volume: f64,
    solid_area: f64,
    sheet_area: f64,
    solid_centroid: Option<Point3<f64>>,
    sheet_centroid: Option<Point3<f64>>,
    solid_has_voids: bool,
    solid_unmeasured: bool,
    sheet_unmeasured: bool,
    has_solids: bool,
    has_sheets: bool,
}

fn measure_definition(file: &MappedFile, definition: u64, t: &Tolerances) -> MeasuredPart {
    let mut part = MeasuredPart {
        solid_volume: 0.0,
        solid_area: 0.0,
        sheet_area: 0.0,
        solid_centroid: Some(Point3::origin()),
        sheet_centroid: Some(Point3::origin()),
        solid_has_voids: false,
        solid_unmeasured: false,
        sheet_unmeasured: false,
        has_solids: false,
        has_sheets: false,
    };
    let Ok(bodies) = file.definition_bodies_with_sources(definition, t) else {
        part.solid_unmeasured = true;
        part.sheet_unmeasured = true;
        return part;
    };
    let mut solid_weight = 0.0;
    let mut solid_moment = Vector3::zeros();
    let mut sheet_weight = 0.0;
    let mut sheet_moment = Vector3::zeros();
    for mapped in bodies {
        let body = &mapped.body;
        let solids = body.topo().len_solids();
        if solids > 0 {
            part.has_solids = true;
            let mut volume = 0.0;
            let mut area = 0.0;
            for index in 0..solids {
                let solid = ocad_topo::SolidId(index as u32);
                match ocad_topoalgo::solid_volume(body, solid, t) {
                    Ok(value) => volume += value,
                    Err(_) => part.solid_unmeasured = true,
                }
                match ocad_topoalgo::solid_area(body, solid, t) {
                    Ok(value) => area += value,
                    Err(_) => part.solid_unmeasured = true,
                }
                if let Ok(data) = body.solid(solid)
                    && !data.voids.is_empty()
                {
                    part.solid_has_voids = true;
                }
            }
            let volume = volume.abs();
            part.solid_volume += volume;
            part.solid_area += area;
            match planar_solid_centroid(body).or_else(|| mesh_centroid(body, true)) {
                Some(centroid) if volume > 0.0 => {
                    solid_moment += centroid.coords * volume;
                    solid_weight += volume;
                }
                _ => part.solid_centroid = None,
            }
        } else if body.topo().len_shells() > 0 {
            part.has_sheets = true;
            let mut area = 0.0;
            for index in 0..body.topo().len_shells() {
                let shell = ocad_topo::ShellId(index as u32);
                if let Some(faces) = body.topo().shell_faces(shell) {
                    for use_ in faces {
                        match ocad_topoalgo::measure::face_area(body, use_, t) {
                            Ok(value) => area += value,
                            Err(_) => part.sheet_unmeasured = true,
                        }
                    }
                }
            }
            part.sheet_area += area;
            match planar_sheet_centroid(body).or_else(|| mesh_centroid(body, false)) {
                Some(centroid) if area > 0.0 => {
                    sheet_moment += centroid.coords * area;
                    sheet_weight += area;
                }
                _ => part.sheet_centroid = None,
            }
        }
    }
    part.solid_centroid = if solid_weight > 0.0 && part.solid_centroid.is_some() {
        Some(Point3::from(solid_moment / solid_weight))
    } else {
        None
    };
    part.sheet_centroid = if sheet_weight > 0.0 && part.sheet_centroid.is_some() {
        Some(Point3::from(sheet_moment / sheet_weight))
    } else {
        None
    };
    part
}

fn planar_face_moments(
    body: &Body,
    face: FaceId,
    n_out: Vector3<f64>,
) -> Option<(Point3<f64>, f64)> {
    let geometry = body.face(face).ok()?;
    let Surface::Plane(plane) = &geometry.surface else {
        return None;
    };
    let origin = plane.origin();
    let u = plane.u_dir();
    let mut v = plane.v_dir();
    if plane.normal().dot(&n_out) < 0.0 {
        v = -v;
    }
    let loops = body.topo().face_loops(face)?;
    if loops.is_empty() {
        return None;
    }
    const ORDER: usize = 24;
    let xs = ocad_math::gauss_points::gauss_points(ORDER);
    let ws = ocad_math::gauss_points::gauss_weights(ORDER);
    let mut area = 0.0;
    let mut moment_x = 0.0;
    let mut moment_y = 0.0;
    for lp in loops {
        for use_ in &lp.uses {
            let edge = body.edge(use_.edge).ok()?;
            let (start, end) = if use_.sense.is_forward() {
                (edge.range.0, edge.range.1)
            } else {
                (edge.range.1, edge.range.0)
            };
            let lo = start.min(end);
            let hi = start.max(end);
            let orientation = if end >= start { 1.0 } else { -1.0 };
            let mut breaks = vec![lo, hi];
            if let Curve3::Spline(spline) = &edge.curve {
                for &knot in spline.knots() {
                    if knot > lo && knot < hi {
                        breaks.push(knot);
                    }
                }
            }
            breaks.sort_by(|a, b| a.total_cmp(b));
            breaks.dedup_by(|a, b| (*a - *b).abs() <= 1e-12);
            for window in breaks.windows(2) {
                let (a, b) = (window[0], window[1]);
                if b <= a {
                    continue;
                }
                let mid = 0.5 * (a + b);
                let half = 0.5 * (b - a) * orientation;
                for (&xi, &wi) in xs.iter().zip(&ws) {
                    let t = mid + (b - a) * 0.5 * xi;
                    let weight = half * wi;
                    let (point, derivative) = edge.curve.point_and_derivative(t).ok()?;
                    let p = point - origin;
                    let x = p.dot(&u);
                    let y = p.dot(&v);
                    let dx = derivative.dot(&u);
                    let dy = derivative.dot(&v);
                    area += 0.5 * (x * dy - y * dx) * weight;
                    moment_x += 0.5 * x * x * dy * weight;
                    moment_y += -0.5 * y * y * dx * weight;
                }
            }
        }
    }
    if area.abs() <= 1e-18 || !area.is_finite() {
        return None;
    }
    let x = moment_x / area;
    let y = moment_y / area;
    if !x.is_finite() || !y.is_finite() {
        return None;
    }
    Some((origin + u * x + v * y, area))
}

fn planar_solid_centroid(body: &Body) -> Option<Point3<f64>> {
    let mut total_volume = 0.0;
    let mut moment = Vector3::zeros();
    let mut any = false;
    for index in 0..body.topo().len_faces() {
        let face = FaceId(index as u32);
        let geometry = body.face(face).ok()?;
        let Surface::Plane(plane) = &geometry.surface else {
            return None;
        };
        let n_out = body.face_outward_normal(face, plane.normal());
        let (centroid, area) = planar_face_moments(body, face, n_out)?;
        let offset = n_out.dot(&plane.origin().coords);
        let volume = offset * area / 3.0;
        total_volume += volume;
        moment += centroid.coords * (0.75 * volume);
        any = true;
    }
    if !any || total_volume.abs() <= 1e-18 {
        return None;
    }
    Some(Point3::from(moment / total_volume))
}

fn planar_sheet_centroid(body: &Body) -> Option<Point3<f64>> {
    let mut total_area = 0.0;
    let mut moment = Vector3::zeros();
    let mut any = false;
    for index in 0..body.topo().len_faces() {
        let face = FaceId(index as u32);
        let geometry = body.face(face).ok()?;
        let Surface::Plane(plane) = &geometry.surface else {
            return None;
        };
        let (centroid, area) = planar_face_moments(body, face, plane.normal())?;
        let area = area.abs();
        total_area += area;
        moment += centroid.coords * area;
        any = true;
    }
    if !any || total_area <= 1e-18 {
        return None;
    }
    Some(Point3::from(moment / total_area))
}

fn mesh_centroid(body: &ocad_brep::Body, volume_weighted: bool) -> Option<Point3<f64>> {
    let mut min = Vector3::from_element(f64::INFINITY);
    let mut max = Vector3::from_element(f64::NEG_INFINITY);
    for index in 0..body.topo().len_vertices() {
        let point = body.point(ocad_topo::VertexId(index as u32)).ok()?;
        min = min.inf(&point.coords);
        max = max.sup(&point.coords);
    }
    let size = (max - min).norm();
    if !size.is_finite() || size <= 0.0 {
        return None;
    }
    let params = ocad_tess::TessellationParams::new((size * 1e-4).max(1e-9), 0.1);
    let mesh = ocad_tess::tessellate_body(body, &params).ok()?;
    if !mesh.errors.is_empty() {
        return None;
    }
    if volume_weighted {
        let mut volume = 0.0;
        let mut moment = Vector3::zeros();
        for triangle in &mesh.triangles {
            let a = Point3::from(mesh.vertices.get(triangle[0] as usize).copied()?);
            let b = Point3::from(mesh.vertices.get(triangle[1] as usize).copied()?);
            let c = Point3::from(mesh.vertices.get(triangle[2] as usize).copied()?);
            let six_volume = a.coords.dot(&b.coords.cross(&c.coords));
            if !six_volume.is_finite() {
                return None;
            }
            let tetra = six_volume / 6.0;
            volume += tetra;
            moment += (a.coords + b.coords + c.coords) * (tetra / 4.0);
        }
        if volume.abs() <= 1e-18 {
            return None;
        }
        Some(Point3::from(moment / volume))
    } else {
        let mut area = 0.0;
        let mut moment = Vector3::zeros();
        for triangle in &mesh.triangles {
            let a = Point3::from(mesh.vertices.get(triangle[0] as usize).copied()?);
            let b = Point3::from(mesh.vertices.get(triangle[1] as usize).copied()?);
            let c = Point3::from(mesh.vertices.get(triangle[2] as usize).copied()?);
            let tri_area = (b.coords - a.coords).cross(&(c.coords - a.coords)).norm() / 2.0;
            if !tri_area.is_finite() {
                return None;
            }
            area += tri_area;
            moment += (a.coords + b.coords + c.coords) * (tri_area / 3.0);
        }
        if area <= 1e-18 {
            return None;
        }
        Some(Point3::from(moment / area))
    }
}

fn compare_quantity(
    property: &ValidationPropertyRecord,
    quantity: ValidationQuantity,
    measured: &MeasuredPart,
    label: &str,
    definition: u64,
) -> ValidationCheck {
    let base = |measured_quantity: Option<ValidationQuantity>,
                status: ValidationCheckStatus,
                message: String| ValidationCheck {
        pdr_entity: property.pdr_entity,
        property_entity: property.property_entity,
        product_definition: Some(definition),
        quantity,
        measured: measured_quantity,
        status,
        message,
    };
    let scalar = |stated: f64, actual: f64, unit: &str| {
        let tolerance = (VALIDATION_RELATIVE_TOLERANCE * stated.abs()).max(1e-9);
        let difference = (actual - stated).abs();
        let matched = difference <= tolerance;
        let measured_quantity = match quantity {
            ValidationQuantity::VolumeMm3(_) => ValidationQuantity::VolumeMm3(actual),
            ValidationQuantity::SurfaceAreaMm2(_) => ValidationQuantity::SurfaceAreaMm2(actual),
            ValidationQuantity::WettedAreaMm2(_) => ValidationQuantity::WettedAreaMm2(actual),
            ValidationQuantity::SheetAreaMm2(_) => ValidationQuantity::SheetAreaMm2(actual),
            _ => quantity,
        };
        let message = if matched {
            format!("{label}: {unit} {actual:.6} matches stated {stated:.6}")
        } else {
            format!(
                "{label}: stated {unit} {stated:.6}; measured {actual:.6} ({:.3}% off)",
                100.0 * difference / stated.abs().max(1e-12)
            )
        };
        base(
            Some(measured_quantity),
            if matched {
                ValidationCheckStatus::Matched
            } else {
                ValidationCheckStatus::Mismatched
            },
            message,
        )
    };
    let centroid = |stated: Point3<f64>, actual: Option<Point3<f64>>, size: f64, sheet: bool| {
        let Some(actual) = actual else {
            return base(
                None,
                ValidationCheckStatus::Unchecked,
                format!("{label}: centroid could not be measured"),
            );
        };
        let tolerance = (VALIDATION_RELATIVE_TOLERANCE * size).max(1e-9);
        let difference = (actual - stated).norm();
        let matched = difference <= tolerance;
        let measured_quantity = if sheet {
            ValidationQuantity::SheetCentroidMm(actual)
        } else {
            ValidationQuantity::CentroidMm(actual)
        };
        let message = if matched {
            format!(
                "{label}: centroid ({:.4},{:.4},{:.4}) matches stated ({:.4},{:.4},{:.4})",
                actual.x, actual.y, actual.z, stated.x, stated.y, stated.z
            )
        } else {
            format!(
                "{label}: stated centroid ({:.4},{:.4},{:.4}) mm; measured ({:.4},{:.4},{:.4}) mm ({difference:.4} mm off)",
                stated.x, stated.y, stated.z, actual.x, actual.y, actual.z
            )
        };
        base(
            Some(measured_quantity),
            if matched {
                ValidationCheckStatus::Matched
            } else {
                ValidationCheckStatus::Mismatched
            },
            message,
        )
    };
    match quantity {
        ValidationQuantity::VolumeMm3(stated) => {
            if measured.solid_unmeasured {
                base(
                    None,
                    ValidationCheckStatus::Unchecked,
                    format!("{label}: solid could not be measured"),
                )
            } else if !measured.has_solids {
                base(
                    None,
                    ValidationCheckStatus::Unchecked,
                    format!("{label}: no solid bodies"),
                )
            } else {
                scalar(stated, measured.solid_volume, "mm³")
            }
        }
        ValidationQuantity::SurfaceAreaMm2(stated) => {
            if measured.solid_unmeasured {
                base(
                    None,
                    ValidationCheckStatus::Unchecked,
                    format!("{label}: solid could not be measured"),
                )
            } else if !measured.has_solids {
                base(
                    None,
                    ValidationCheckStatus::Unchecked,
                    format!("{label}: no solid bodies"),
                )
            } else {
                scalar(stated, measured.solid_area, "mm²")
            }
        }
        ValidationQuantity::WettedAreaMm2(stated) => {
            if measured.solid_has_voids {
                base(
                    None,
                    ValidationCheckStatus::Unchecked,
                    format!("{label}: solids have voids"),
                )
            } else if measured.solid_unmeasured || !measured.has_solids {
                base(
                    None,
                    ValidationCheckStatus::Unchecked,
                    format!("{label}: no single-shell solids"),
                )
            } else {
                scalar(stated, measured.solid_area, "mm²")
            }
        }
        ValidationQuantity::SheetAreaMm2(stated) => {
            if measured.sheet_unmeasured {
                base(
                    None,
                    ValidationCheckStatus::Unchecked,
                    format!("{label}: sheet could not be measured"),
                )
            } else if !measured.has_sheets {
                base(
                    None,
                    ValidationCheckStatus::Unchecked,
                    format!("{label}: no sheet bodies"),
                )
            } else {
                scalar(stated, measured.sheet_area, "mm²")
            }
        }
        ValidationQuantity::CentroidMm(stated) => {
            let size = measured.solid_volume.max(0.0).cbrt();
            centroid(stated, measured.solid_centroid, size, false)
        }
        ValidationQuantity::SheetCentroidMm(stated) => {
            let size = measured.sheet_area.max(0.0).sqrt();
            centroid(stated, measured.sheet_centroid, size, true)
        }
    }
}

const PROPERTY_NAME: &str = "geometric validation property";

/// Definition and representation references of a property-definition
/// representation record, accepting the shape-definition subtype used by
/// several AP203/AP214 writers for validation properties.
fn property_representation_pair(entity: &Entity) -> Option<(u64, u64)> {
    let params = if simple_keyword(entity, "property_definition_representation")
        || simple_keyword(entity, "shape_definition_representation")
    {
        entity.params.as_slice()
    } else if keyword_has_group(&entity.keyword, "property_definition_representation") {
        group_params(
            &entity.keyword,
            &entity.params,
            "property_definition_representation",
        )?
    } else if keyword_has_group(&entity.keyword, "shape_definition_representation") {
        group_params(
            &entity.keyword,
            &entity.params,
            "shape_definition_representation",
        )?
    } else {
        return None;
    };
    Some((reference_at(params, 0)?, reference_at(params, 1)?))
}

fn is_validation_keyword(keyword: &str) -> bool {
    if !keyword.contains('&') {
        return keyword == "property_definition_representation"
            || keyword == "shape_definition_representation";
    }
    keyword.split('&').any(|group| {
        group == "property_definition_representation" || group == "shape_definition_representation"
    })
}

/// Extracts geometric validation property records from buffered instances.
pub(crate) fn extract_validation(instances: &BTreeMap<u64, Entity>, file: &mut MappedFile) {
    let fallback_length = file.units.length_to_mm;
    let mut out = ValidationModel::default();
    for entity in entities_matching(instances, is_validation_keyword) {
        let Some((property_id, rep_id)) = property_representation_pair(entity) else {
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
        let normalized = name.trim().replace('_', " ").to_ascii_lowercase();
        if normalized != PROPERTY_NAME {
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
        let mut coords = [0.0f64; 3];
        match coordinates {
            Param::List(values) => {
                if values.len() != 3 {
                    return None;
                }
                for (index, value) in values.iter().enumerate() {
                    coords[index] = number_of(value)? * length_mm;
                }
            }
            Param::Coords3(values) => {
                for (index, value) in values.iter().enumerate() {
                    coords[index] = value * length_mm;
                }
            }
            _ => return None,
        }
        if !coords.iter().all(|value| value.is_finite()) {
            return None;
        }
        let _ = name;
        let lower = name
            .map(|value| value.trim().to_ascii_lowercase())
            .unwrap_or_default();
        let sheet = lower.contains("surface centre")
            || lower.contains("surface center")
            || lower.contains("sheet");
        return Some(if sheet {
            ValidationQuantity::SheetCentroidMm(Point3::from(coords))
        } else {
            ValidationQuantity::CentroidMm(Point3::from(coords))
        });
    }
    if !keyword_has_group(&entity.keyword, "measure_representation_item") {
        return None;
    }
    let simple = !entity.keyword.contains('&');
    let raw_name = |param: Option<&Param>| match param {
        Some(Param::Str(value)) => value.to_string(),
        _ => String::new(),
    };
    let (name, value, unit_id) = if simple {
        (
            raw_name(entity.params.first()),
            entity.params.get(1)?,
            reference_at(&entity.params, 2)?,
        )
    } else {
        let name = group_params(&entity.keyword, &entity.params, "representation_item")
            .and_then(|slice| slice.first())
            .map(|param| raw_name(Some(param)))
            .unwrap_or_default();
        let measure = group_params(&entity.keyword, &entity.params, "measure_with_unit")?;
        (name, measure.first()?, reference_of(measure.get(1)?)?)
    };
    let Param::Typed(kind, inner) = value else {
        return None;
    };
    let raw = number_of(inner.as_ref())?;
    let lower = name.trim().to_ascii_lowercase();
    let (dimension, make): (i32, fn(f64) -> ValidationQuantity) =
        if kind.eq_ignore_ascii_case("volume_measure") {
            (3, ValidationQuantity::VolumeMm3)
        } else if kind.eq_ignore_ascii_case("area_measure") {
            if lower.contains("wetted") {
                (2, ValidationQuantity::WettedAreaMm2)
            } else if lower.contains("independent") || lower.contains("sheet") {
                (2, ValidationQuantity::SheetAreaMm2)
            } else {
                (2, ValidationQuantity::SurfaceAreaMm2)
            }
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
    if let Some(Param::List(items)) = elements.first() {
        let mut scale = 1.0f64;
        let mut total = 0i32;
        let mut complete = true;
        for item in items {
            let Some(element_id) = reference_of(item) else {
                complete = false;
                break;
            };
            let Some(element) = instances.get(&element_id) else {
                complete = false;
                break;
            };
            let params = if element.keyword.contains('&') {
                group_params(&element.keyword, &element.params, "derived_unit_element")
            } else if simple_keyword(element, "derived_unit_element") {
                Some(element.params.as_slice())
            } else {
                None
            };
            let (Some(exponent_raw), Some(unit_id)) = (
                params.and_then(|slice| number_of(slice.get(1)?)),
                params.and_then(|slice| reference_at(slice, 0)),
            ) else {
                complete = false;
                break;
            };
            if !exponent_raw.is_finite() || (exponent_raw - exponent_raw.round()).abs() > 1e-9 {
                complete = false;
                break;
            }
            let exponent = exponent_raw.round() as i32;
            if !(-3..=3).contains(&exponent) {
                complete = false;
                break;
            }
            let Some((Facet::Length, factor_mm)) = unit_factor(instances, unit_id, 0) else {
                complete = false;
                break;
            };
            scale *= factor_mm.powi(exponent);
            total += exponent;
        }
        if complete {
            return (total == dimension && scale.is_finite() && scale > 0.0).then_some(scale);
        }
    }
    // Complex area/volume units built from a base length unit
    // (`(AREA_UNIT() CONVERSION_BASED_UNIT('INCH', ...) NAMED_UNIT(#))` or
    // `(... SI_UNIT(.MILLI., .METRE.) VOLUME_UNIT())`).
    let base_factor = base_length_factor(instances, entity, 0)?;
    let implied = if keyword_has_group(&entity.keyword, "area_unit") {
        2
    } else if keyword_has_group(&entity.keyword, "volume_unit") {
        3
    } else if keyword_has_group(&entity.keyword, "length_unit") {
        1
    } else {
        dimension
    };
    let scale = base_factor.powi(dimension);
    (implied == dimension && scale.is_finite() && scale > 0.0).then_some(scale)
}

fn base_length_factor(
    instances: &BTreeMap<u64, Entity>,
    entity: &Entity,
    depth: usize,
) -> Option<f64> {
    if depth > 8 {
        return None;
    }
    if keyword_has_group(&entity.keyword, "si_unit") {
        let slice = group_params(&entity.keyword, &entity.params, "si_unit")?;
        let prefix = match slice.first() {
            Some(Param::Enumeration(name)) => crate::units::si_prefix(name)?,
            _ => 1.0,
        };
        let name = match slice.get(1) {
            Some(Param::Enumeration(name)) => &**name,
            _ => return None,
        };
        if name == "metre" {
            return Some(prefix * 1000.0);
        }
        return None;
    }
    if keyword_has_group(&entity.keyword, "conversion_based_unit") {
        let slice = group_params(&entity.keyword, &entity.params, "conversion_based_unit")?;
        let measure_ref = match slice.get(1) {
            Some(Param::Reference(reference)) => *reference,
            _ => return None,
        };
        let (value, target_unit) = crate::units::measure_record(instances, measure_ref)?;
        let target = instances.get(&target_unit)?;
        let target_factor = base_length_factor(instances, target, depth + 1)?;
        let factor = value * target_factor;
        return (factor.is_finite() && factor > 0.0).then_some(factor);
    }
    None
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;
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
    fn planar_solid_centroid_matches_box_center() {
        let body = ocad_build::prim::box_solid([1.0, 2.0, 3.0], 2.0, 4.0, 6.0).unwrap();
        let centroid = planar_solid_centroid(&body).expect("planar centroid");
        assert!((centroid - Point3::new(2.0, 4.0, 6.0)).norm() < 1e-9);
    }

    #[test]
    fn accepts_underscore_property_names() {
        let fixture = FIXTURE.replace(
            "'geometric validation property'",
            "'geometric_validation_property'",
        );
        let file = parse_text(&fixture);
        assert_eq!(file.validation.properties.len(), 1);
    }

    #[test]
    fn reads_validation_properties_in_millimetres() {
        let file = parse_text(FIXTURE);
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

    #[test]
    fn scales_validation_measures_and_centroids_from_inch_context() {
        let file = parse_text(INCH_FIXTURE);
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
        let file = parse_text(FIXTURE);
        let raw = crate::document::raw_entity_bodies(&file).unwrap();
        let written = crate::validation_write::write_validation_step_with_external(
            &file.validation,
            &StepWriteOptions::default(),
            &raw,
        )
        .unwrap();
        let back = parse_text(&written);
        assert_eq!(back.validation, file.validation);
    }

    #[test]
    fn validation_writer_standalone_emits_placeholders_and_values() {
        let file = parse_text(FIXTURE);
        let written = crate::validation_write::write_validation_step(
            &file.validation,
            &StepWriteOptions::default(),
        )
        .unwrap();
        let back = parse_text(&written);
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
    fn validation_check_compares_stated_figures_with_measured_box() {
        let body = ocad_build::prim::box_solid([0.0, 0.0, 0.0], 10.0, 20.0, 30.0).unwrap();
        let text = crate::write::write_step(&[&body], &StepWriteOptions::default()).unwrap();
        let mut file = parse_text(&text);
        let (&pds, &definition) = file
            .assembly
            .product_definition_shapes
            .iter()
            .next()
            .expect("product definition shape");
        file.validation.properties.push(ValidationPropertyRecord {
            pdr_entity: 900,
            property_entity: 901,
            representation_entity: 902,
            name: Some("geometric validation property".to_string()),
            description: Some("box figures".to_string()),
            representation_name: None,
            target: ValidationTarget::ProductDefinitionShape(pds),
            product_definition: Some(definition),
            context: None,
            items: vec![
                ValidationItemRecord {
                    entity_id: 903,
                    name: Some("volume measure".to_string()),
                    quantity: ValidationQuantity::VolumeMm3(6000.0),
                },
                ValidationItemRecord {
                    entity_id: 904,
                    name: Some("surface area measure".to_string()),
                    quantity: ValidationQuantity::SurfaceAreaMm2(2200.0),
                },
                ValidationItemRecord {
                    entity_id: 905,
                    name: Some("centre point".to_string()),
                    quantity: ValidationQuantity::CentroidMm(Point3::new(5.0, 10.0, 15.0)),
                },
            ],
        });
        let checks = file.check_validation(&Tolerances::spike());
        assert_eq!(checks.len(), 3);
        for check in &checks {
            assert_eq!(
                check.status,
                ValidationCheckStatus::Matched,
                "{}",
                check.message
            );
        }
        file.validation.properties[0].items[0].quantity = ValidationQuantity::VolumeMm3(7000.0);
        let checks = file.check_validation(&Tolerances::spike());
        assert_eq!(checks[0].status, ValidationCheckStatus::Mismatched);
        assert!(matches!(
            checks[0].measured,
            Some(ValidationQuantity::VolumeMm3(value)) if (value - 6000.0).abs() < 1e-6
        ));
        assert_eq!(checks[1].status, ValidationCheckStatus::Matched);
        assert_eq!(checks[2].status, ValidationCheckStatus::Matched);
    }

    #[test]
    fn validation_document_rewrite_updates_values_and_preserves_unknown_records() {
        let text = FIXTURE.replace(
            "ENDSEC;\nEND-ISO-10303-21;\n",
            "#99=FUTURE_RECORD('kept',#25);\nENDSEC;\nEND-ISO-10303-21;\n",
        );
        let mut file = parse_text(&text);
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
        let back = parse_text(&written);
        assert_eq!(back.validation, file.validation);
        assert!(back.entities.contains_key(&99));
    }
}
