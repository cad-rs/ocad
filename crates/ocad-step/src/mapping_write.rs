//! ISO 10303-21 writer for representation-mapping records.
//!
//! The writer keeps every representation-map and mapped-item entity id from
//! the model and reconstructs placement frames whose relative frames match
//! each mapped item's resolved transform. Shared placement references are
//! solved as displacement constraints so the written origin and target
//! frames reproduce the stored transforms on read-back. References to
//! entities outside the model are emitted as minimal placeholders (an empty
//! shape representation, an inert representation item, or the synthesized
//! placement) unless the caller supplies their entity text through
//! [`write_mapping_step_with_external`].

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::fmt::Write as _;

use nalgebra::{Matrix2, Matrix3, Vector2, Vector3};

use crate::mapping::{MappingModel, MappingTransform, MappingTransform2D, MappingTransform3D};
use crate::write::{
    StepWriteOptions, WriteError, WriterUnits, add_writer_units, escape_text, real,
    validate_write_options, write_file_footer, write_file_header,
};

/// Role of an entity referenced by a mapping record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RefRole {
    Placement,
    Representation,
    Other,
}

impl RefRole {
    fn priority(self) -> u8 {
        match self {
            Self::Placement => 3,
            Self::Representation => 2,
            Self::Other => 1,
        }
    }
}

#[derive(Debug, Clone, Copy)]
enum PlacementFrame {
    Three(MappingTransform3D),
    Two(MappingTransform2D),
}

#[derive(Debug, Clone, Copy)]
struct Constraint {
    neighbor: u64,
    transform: MappingTransform,
    forward: bool,
}

struct MappingWriter<'a> {
    options: &'a StepWriteOptions,
    external: &'a BTreeMap<u64, String>,
    rows: BTreeMap<u64, String>,
    defined: BTreeSet<u64>,
    roles: BTreeMap<u64, RefRole>,
    frames: BTreeMap<u64, PlacementFrame>,
    next_extra: u64,
    units: Option<WriterUnits>,
    context: Option<u64>,
}

/// Writes a mapping model as a deterministic standalone STEP file using
/// generated placeholders for referenced entities outside the model.
pub fn write_mapping_step(
    model: &MappingModel,
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    write_mapping_step_with_external(model, options, &BTreeMap::new())
}

/// Writes a mapping model as a deterministic standalone STEP file.
/// `external` maps source entity ids to complete Part 21 entity bodies
/// (`KEYWORD(...)`, without `#id=` and `;`) for referenced non-mapping
/// entities such as representations, placements and mapped geometry.
pub fn write_mapping_step_with_external(
    model: &MappingModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<String, WriteError> {
    let (_, rows) = mapping_rows_with_external(model, options, external)?;
    let mut out = String::new();
    write_file_header(&mut out, options, "ocad mapping export");
    for (id, body) in &rows {
        let _ = writeln!(out, "#{id}={body};");
    }
    write_file_footer(&mut out);
    Ok(out)
}

/// Returns the domain-owned rows (model records and synthesized domain helpers)
/// with raw external rows omitted; shared-document writers merge these into the
/// preserved source table without replacing unrelated records.
fn mapping_rows_with_external(
    model: &MappingModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<(BTreeSet<u64>, BTreeMap<u64, String>), WriteError> {
    if model_is_empty(model) {
        return Err(WriteError::Invalid("empty mapping model"));
    }
    validate_write_options(options)?;
    for (id, text) in external {
        if *id == 0 {
            return Err(WriteError::Invalid("external entity id must be nonzero"));
        }
        if text.contains(['\0', '\n', '\r']) {
            return Err(WriteError::Invalid(
                "external entity text contains NUL or line break",
            ));
        }
    }
    validate_model(model)?;
    let frames = solve_placement_frames(model)?;
    let mut writer = MappingWriter {
        options,
        external,
        rows: BTreeMap::new(),
        defined: BTreeSet::new(),
        roles: BTreeMap::new(),
        frames,
        next_extra: 1,
        units: None,
        context: None,
    };
    writer.emit_records(model)?;
    let defined = writer.rows.keys().copied().collect::<BTreeSet<u64>>();
    let rows = writer.finish_rows()?;
    Ok((defined, rows))
}

/// Returns the domain-owned rows (model records and synthesized domain helpers)
/// with raw external rows omitted; shared-document writers merge these into the
/// preserved source table without replacing unrelated records.
pub(crate) fn mapping_entities_with_external(
    model: &MappingModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<BTreeMap<u64, String>, WriteError> {
    let (defined, rows) = mapping_rows_with_external(model, options, external)?;
    let mut out = BTreeMap::new();
    for (id, body) in rows {
        if defined.contains(&id) || !external.contains_key(&id) {
            out.insert(id, body);
        }
    }
    Ok(out)
}

fn model_is_empty(model: &MappingModel) -> bool {
    model.representation_maps.is_empty() && model.mapped_items.is_empty()
}

fn validate_model(model: &MappingModel) -> Result<(), WriteError> {
    for map in &model.representation_maps {
        if map.mapping_origin.is_none() && map.mapped_representation.is_some() {
            return Err(WriteError::Invalid(
                "representation map mapped representation requires mapping origin",
            ));
        }
    }
    for item in &model.mapped_items {
        if item.mapping_source.is_none() && item.mapping_target.is_some() {
            return Err(WriteError::Invalid(
                "mapped item target requires a mapping source",
            ));
        }
        let source_map = item.mapping_source.and_then(|source| {
            model
                .representation_maps
                .iter()
                .find(|map| map.entity_id == source)
        });
        if let Some(map) = source_map {
            if item.mapping_origin != map.mapping_origin
                || item.mapped_representation != map.mapped_representation
            {
                return Err(WriteError::Invalid(
                    "mapped item fields do not match its representation map",
                ));
            }
        } else if item.mapping_origin.is_some()
            || item.mapped_representation.is_some()
            || item.transform.is_some()
        {
            return Err(WriteError::Invalid(
                "mapped item source map is missing from the model",
            ));
        }
        if item.transform.is_some() {
            let Some(map) = source_map else {
                return Err(WriteError::Invalid(
                    "mapped item transform requires a mapping source",
                ));
            };
            if map.mapping_origin.is_none() || item.mapping_target.is_none() {
                return Err(WriteError::Invalid(
                    "mapped item transform requires mapping origin and target",
                ));
            }
        }
    }
    Ok(())
}

fn solve_placement_frames(
    model: &MappingModel,
) -> Result<BTreeMap<u64, PlacementFrame>, WriteError> {
    let mut adjacency: BTreeMap<u64, Vec<Constraint>> = BTreeMap::new();
    for item in &model.mapped_items {
        let Some(transform) = item.transform else {
            continue;
        };
        let Some(source) = item.mapping_source else {
            return Err(WriteError::Invalid(
                "mapped item transform requires a mapping source",
            ));
        };
        let Some(map) = model
            .representation_maps
            .iter()
            .find(|map| map.entity_id == source)
        else {
            return Err(WriteError::Invalid(
                "mapped item source map is missing from the model",
            ));
        };
        let Some(origin) = map.mapping_origin else {
            return Err(WriteError::Invalid(
                "mapped item transform requires mapping origin and target",
            ));
        };
        let Some(target) = item.mapping_target else {
            return Err(WriteError::Invalid(
                "mapped item transform requires mapping origin and target",
            ));
        };
        adjacency.entry(origin).or_default().push(Constraint {
            neighbor: target,
            transform,
            forward: true,
        });
        adjacency.entry(target).or_default().push(Constraint {
            neighbor: origin,
            transform,
            forward: false,
        });
    }
    let mut frames: BTreeMap<u64, PlacementFrame> = BTreeMap::new();
    for (&root, edges) in &adjacency {
        if frames.contains_key(&root) {
            continue;
        }
        let Some(first) = edges.first() else {
            continue;
        };
        let root_frame = match first.transform {
            MappingTransform::ThreeD(_) => PlacementFrame::Three(MappingTransform3D {
                rotation: Matrix3::identity(),
                translation: Vector3::zeros(),
                scale: 1.0,
            }),
            MappingTransform::TwoD(_) => PlacementFrame::Two(MappingTransform2D {
                rotation: Matrix2::identity(),
                translation: Vector2::zeros(),
                scale: 1.0,
            }),
        };
        frames.insert(root, root_frame);
        let mut queue = VecDeque::new();
        queue.push_back(root);
        while let Some(id) = queue.pop_front() {
            let current = frames[&id];
            let Some(edges) = adjacency.get(&id) else {
                continue;
            };
            for edge in edges {
                let candidate = apply_constraint(edge, current)?;
                match frames.get(&edge.neighbor) {
                    Some(existing) => {
                        if !frames_close(existing, &candidate) {
                            return Err(WriteError::Invalid(
                                "conflicting mapping placement constraints",
                            ));
                        }
                    }
                    None => {
                        frames.insert(edge.neighbor, candidate);
                        queue.push_back(edge.neighbor);
                    }
                }
            }
        }
    }
    Ok(frames)
}

fn apply_constraint(
    constraint: &Constraint,
    frame: PlacementFrame,
) -> Result<PlacementFrame, WriteError> {
    let transform = if constraint.forward {
        constraint.transform
    } else {
        invert_transform(&constraint.transform)
    };
    compose_transform(&transform, frame)
}

fn invert_transform(transform: &MappingTransform) -> MappingTransform {
    match transform {
        MappingTransform::ThreeD(rigid) => {
            let rotation = rigid.rotation.transpose();
            let scale = 1.0 / rigid.scale;
            let translation = -(rotation * rigid.translation) * scale;
            MappingTransform::ThreeD(MappingTransform3D {
                rotation,
                translation,
                scale,
            })
        }
        MappingTransform::TwoD(two) => {
            let rotation = two.rotation.transpose();
            let scale = 1.0 / two.scale;
            let translation = -(rotation * two.translation) * scale;
            MappingTransform::TwoD(MappingTransform2D {
                rotation,
                translation,
                scale,
            })
        }
    }
}

fn compose_transform(
    transform: &MappingTransform,
    frame: PlacementFrame,
) -> Result<PlacementFrame, WriteError> {
    match (transform, frame) {
        (MappingTransform::ThreeD(outer), PlacementFrame::Three(inner)) => {
            Ok(PlacementFrame::Three(MappingTransform3D {
                rotation: outer.rotation * inner.rotation,
                translation: outer.rotation * (inner.translation * outer.scale) + outer.translation,
                scale: outer.scale * inner.scale,
            }))
        }
        (MappingTransform::TwoD(outer), PlacementFrame::Two(inner)) => {
            Ok(PlacementFrame::Two(MappingTransform2D {
                rotation: outer.rotation * inner.rotation,
                translation: outer.rotation * (inner.translation * outer.scale) + outer.translation,
                scale: outer.scale * inner.scale,
            }))
        }
        _ => Err(WriteError::Invalid(
            "mapping placement mixes 2D and 3D transforms",
        )),
    }
}

fn frames_close(a: &PlacementFrame, b: &PlacementFrame) -> bool {
    const EPS: f64 = 1e-7;
    match (a, b) {
        (PlacementFrame::Three(a), PlacementFrame::Three(b)) => {
            matrix3_diff(&a.rotation, &b.rotation) <= EPS
                && vector3_diff(a.translation, b.translation)
                    <= EPS * (1.0 + a.translation.norm().max(b.translation.norm()))
                && (a.scale - b.scale).abs() <= EPS * (1.0 + a.scale.abs().max(b.scale.abs()))
        }
        (PlacementFrame::Two(a), PlacementFrame::Two(b)) => {
            matrix2_diff(&a.rotation, &b.rotation) <= EPS
                && vector2_diff(a.translation, b.translation)
                    <= EPS * (1.0 + a.translation.norm().max(b.translation.norm()))
                && (a.scale - b.scale).abs() <= EPS * (1.0 + a.scale.abs().max(b.scale.abs()))
        }
        _ => false,
    }
}

fn matrix3_diff(a: &Matrix3<f64>, b: &Matrix3<f64>) -> f64 {
    a.iter()
        .zip(b.iter())
        .map(|(x, y)| (x - y).abs())
        .fold(0.0, f64::max)
}

fn matrix2_diff(a: &Matrix2<f64>, b: &Matrix2<f64>) -> f64 {
    a.iter()
        .zip(b.iter())
        .map(|(x, y)| (x - y).abs())
        .fold(0.0, f64::max)
}

fn vector3_diff(a: Vector3<f64>, b: Vector3<f64>) -> f64 {
    (a - b).norm()
}

fn vector2_diff(a: Vector2<f64>, b: Vector2<f64>) -> f64 {
    (a - b).norm()
}

impl MappingWriter<'_> {
    fn emit_records(&mut self, model: &MappingModel) -> Result<(), WriteError> {
        for record in &model.representation_maps {
            let origin = self.reference(record.mapping_origin, RefRole::Placement);
            let mapped = self.reference(record.mapped_representation, RefRole::Representation);
            let keyword = if record.camera_usage {
                "CAMERA_USAGE"
            } else {
                "REPRESENTATION_MAP"
            };
            self.add_record(record.entity_id, format!("{keyword}({origin},{mapped})"))?;
        }
        for record in &model.mapped_items {
            let name = self.string_opt(record.name.as_deref());
            let source = self.reference(record.mapping_source, RefRole::Other);
            let target = self.reference(record.mapping_target, RefRole::Placement);
            let body = if let Some(kind) = &record.camera_image_kind {
                let kind = match kind.as_str() {
                    "camera_image_3d_with_scale" => "CAMERA_IMAGE_3D_WITH_SCALE",
                    "camera_image_2d_with_scale" => "CAMERA_IMAGE_2D_WITH_SCALE",
                    _ => "CAMERA_IMAGE",
                };
                let parent = if kind == "CAMERA_IMAGE" {
                    String::new()
                } else {
                    " CAMERA_IMAGE()".to_string()
                };
                format!(
                    "( {kind}(){parent} GEOMETRIC_REPRESENTATION_ITEM() MAPPED_ITEM({source},{target}) REPRESENTATION_ITEM({name}) )"
                )
            } else if record.camera_image {
                format!(
                    "( CAMERA_IMAGE() GEOMETRIC_REPRESENTATION_ITEM() MAPPED_ITEM({source},{target}) REPRESENTATION_ITEM({name}) )"
                )
            } else {
                format!("MAPPED_ITEM({name},{source},{target})")
            };
            self.add_record(record.entity_id, body)?;
        }
        Ok(())
    }

    fn add_record(&mut self, id: u64, body: String) -> Result<(), WriteError> {
        if id == 0 {
            return Err(WriteError::Invalid("mapping entity id must be nonzero"));
        }
        if self.rows.contains_key(&id) || !self.defined.insert(id) {
            return Err(WriteError::Invalid("duplicate mapping entity id"));
        }
        self.rows.insert(id, body);
        Ok(())
    }

    fn string_opt(&self, value: Option<&str>) -> String {
        match value {
            Some(value) => format!("'{}'", escape_text(value)),
            None => "$".into(),
        }
    }

    fn remember(&mut self, id: u64, role: RefRole) -> String {
        self.roles
            .entry(id)
            .and_modify(|old| {
                if role.priority() > old.priority() {
                    *old = role;
                }
            })
            .or_insert(role);
        format!("#{id}")
    }

    fn reference(&mut self, id: Option<u64>, role: RefRole) -> String {
        match id {
            Some(id) => self.remember(id, role),
            None => "$".into(),
        }
    }

    fn finish_rows(mut self) -> Result<BTreeMap<u64, String>, WriteError> {
        let mut max_id = self.rows.keys().next_back().copied().unwrap_or(0);
        for &id in self.roles.keys().chain(self.external.keys()) {
            max_id = max_id.max(id);
        }
        self.next_extra = max_id + 1;
        let external_ids: Vec<(u64, RefRole)> = self
            .roles
            .iter()
            .filter(|(id, _)| !self.defined.contains(id))
            .map(|(id, role)| (*id, *role))
            .collect();
        for (id, role) in external_ids {
            if self.rows.contains_key(&id) {
                continue;
            }
            if let Some(text) = self.external.get(&id) {
                self.rows
                    .insert(id, text.trim().trim_end_matches(';').to_string());
                continue;
            }
            if let Some(frame) = self.frames.get(&id).copied() {
                let body = self.frame_body(frame)?;
                self.rows.insert(id, body);
                continue;
            }
            let body = match role {
                RefRole::Representation => "SHAPE_REPRESENTATION('',(),$)".to_string(),
                RefRole::Placement | RefRole::Other => "REPRESENTATION_ITEM('')".to_string(),
            };
            self.rows.insert(id, body);
        }
        self.ensure_context()?;
        Ok(self.rows)
    }

    fn frame_body(&mut self, frame: PlacementFrame) -> Result<String, WriteError> {
        match frame {
            PlacementFrame::Three(rigid) => {
                let unit_scale = self.options.mm_per_unit();
                let tx = real(rigid.translation.x / unit_scale)?;
                let ty = real(rigid.translation.y / unit_scale)?;
                let tz = real(rigid.translation.z / unit_scale)?;
                let point = self.alloc_extra(format!("CARTESIAN_POINT('',({tx},{ty},{tz}))"));
                if (rigid.scale - 1.0).abs() <= 1e-9 {
                    let zx = real(rigid.rotation[(0, 2)])?;
                    let zy = real(rigid.rotation[(1, 2)])?;
                    let zz = real(rigid.rotation[(2, 2)])?;
                    let xx = real(rigid.rotation[(0, 0)])?;
                    let xy = real(rigid.rotation[(1, 0)])?;
                    let xz = real(rigid.rotation[(2, 0)])?;
                    let z = self.alloc_extra(format!("DIRECTION('',({zx},{zy},{zz}))"));
                    let x = self.alloc_extra(format!("DIRECTION('',({xx},{xy},{xz}))"));
                    Ok(format!("AXIS2_PLACEMENT_3D('',#{point},#{z},#{x})"))
                } else {
                    if !rigid.scale.is_finite() || rigid.scale <= 0.0 {
                        return Err(WriteError::Invalid(
                            "mapping 3D transform scale must be positive",
                        ));
                    }
                    let xx = real(rigid.rotation[(0, 0)])?;
                    let xy = real(rigid.rotation[(1, 0)])?;
                    let xz = real(rigid.rotation[(2, 0)])?;
                    let yx = real(rigid.rotation[(0, 1)])?;
                    let yy = real(rigid.rotation[(1, 1)])?;
                    let yz = real(rigid.rotation[(2, 1)])?;
                    let zx = real(rigid.rotation[(0, 2)])?;
                    let zy = real(rigid.rotation[(1, 2)])?;
                    let zz = real(rigid.rotation[(2, 2)])?;
                    let factor = real(rigid.scale)?;
                    let x = self.alloc_extra(format!("DIRECTION('',({xx},{xy},{xz}))"));
                    let y = self.alloc_extra(format!("DIRECTION('',({yx},{yy},{yz}))"));
                    let z = self.alloc_extra(format!("DIRECTION('',({zx},{zy},{zz}))"));
                    Ok(format!(
                        "CARTESIAN_TRANSFORMATION_OPERATOR_3D('',#{x},#{y},#{point},{factor},#{z})"
                    ))
                }
            }
            PlacementFrame::Two(two)
                if two.rotation.determinant() < 0.0 || (two.scale - 1.0).abs() > 1e-9 =>
            {
                if !two.scale.is_finite() || two.scale <= 0.0 {
                    return Err(WriteError::Invalid(
                        "mapping 2D transform scale must be positive",
                    ));
                }
                let px = real(two.translation.x)?;
                let py = real(two.translation.y)?;
                let xx = real(two.rotation[(0, 0)])?;
                let xy = real(two.rotation[(1, 0)])?;
                let yx = real(two.rotation[(0, 1)])?;
                let yy = real(two.rotation[(1, 1)])?;
                let scale = real(two.scale)?;
                let point = self.alloc_extra(format!("CARTESIAN_POINT('',({px},{py}))"));
                let x = self.alloc_extra(format!("DIRECTION('',({xx},{xy}))"));
                let y = self.alloc_extra(format!("DIRECTION('',({yx},{yy}))"));
                Ok(format!(
                    "CARTESIAN_TRANSFORMATION_OPERATOR_2D('',#{x},#{y},#{point},{scale})"
                ))
            }
            PlacementFrame::Two(two) => {
                let px = real(two.translation.x)?;
                let py = real(two.translation.y)?;
                let dx = real(two.rotation[(0, 0)])?;
                let dy = real(two.rotation[(1, 0)])?;
                let point = self.alloc_extra(format!("CARTESIAN_POINT('',({px},{py}))"));
                let direction = self.alloc_extra(format!("DIRECTION('',({dx},{dy}))"));
                Ok(format!("AXIS2_PLACEMENT_2D('',#{point},#{direction})"))
            }
        }
    }

    fn ensure_units(&mut self) -> Result<WriterUnits, WriteError> {
        if let Some(units) = self.units {
            return Ok(units);
        }
        let units = add_writer_units(self.options, 1e-6, |text| self.alloc_extra(text))?;
        self.units = Some(units);
        Ok(units)
    }

    fn context_body(&mut self) -> Result<String, WriteError> {
        let units = self.ensure_units()?;
        Ok(format!(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{})) GLOBAL_UNIT_ASSIGNED_CONTEXT((#{},#{},#{})) REPRESENTATION_CONTEXT('',''))",
            units.uncertainty, units.length, units.angle, units.solid_angle
        ))
    }

    fn ensure_context(&mut self) -> Result<u64, WriteError> {
        if let Some(id) = self.context {
            return Ok(id);
        }
        let body = self.context_body()?;
        let id = self.alloc_extra(body);
        self.context = Some(id);
        Ok(id)
    }

    fn alloc_extra(&mut self, body: String) -> u64 {
        let id = self.next_extra;
        self.next_extra += 1;
        self.rows.insert(id, body);
        id
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;

    const FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CARTESIAN_POINT('',(10.,0.,0.));\n\
#6=AXIS2_PLACEMENT_3D('',#5,#2,#3);\n\
#7=SHAPE_REPRESENTATION('src',(),$);\n\
#8=REPRESENTATION_MAP(#4,#7);\n\
#9=MAPPED_ITEM('placed',#8,#6);\n\
#10=CARTESIAN_POINT('',(1.,2.));\n\
#11=DIRECTION('',(1.,0.));\n\
#12=AXIS2_PLACEMENT_2D('',#10,#11);\n\
#13=CARTESIAN_POINT('',(5.,2.));\n\
#14=DIRECTION('',(0.,1.));\n\
#15=AXIS2_PLACEMENT_2D('',#13,#14);\n\
#16=GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION('src2',(),$);\n\
#17=REPRESENTATION_MAP(#12,#16);\n\
#18=MAPPED_ITEM('flat',#17,#15);\n\
#19=( CAMERA_IMAGE_3D_WITH_SCALE() CAMERA_IMAGE() MAPPED_ITEM(#8,#6) GEOMETRIC_REPRESENTATION_ITEM() REPRESENTATION_ITEM(' ') );\n\
#20=CAMERA_USAGE(#4,#7);\n\
#22=REPRESENTATION_MAP(#23,#7);\n\
#23=REPRESENTATION_ITEM('opaque');\n\
#24=MAPPED_ITEM('none',#22,#23);\n\
#25=REPRESENTATION_MAP(#12,#16);\n\
#26=MAPPED_ITEM('mixed',#25,#6);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    fn assert_models_close(original: &MappingModel, converted: &MappingModel) {
        assert_eq!(original.representation_maps, converted.representation_maps);
        assert_eq!(original.mapped_items.len(), converted.mapped_items.len());
        for (left, right) in original.mapped_items.iter().zip(&converted.mapped_items) {
            assert_eq!(left.entity_id, right.entity_id);
            assert_eq!(left.name, right.name);
            assert_eq!(left.mapping_source, right.mapping_source);
            assert_eq!(left.mapping_target, right.mapping_target);
            assert_eq!(left.mapped_representation, right.mapped_representation);
            assert_eq!(left.mapping_origin, right.mapping_origin);
            assert_eq!(left.camera_image, right.camera_image);
            assert_eq!(left.camera_image_kind, right.camera_image_kind);
            match (left.transform, right.transform) {
                (None, None) => {}
                (Some(a), Some(b)) => assert!(transforms_close(&a, &b), "{a:?} vs {b:?}"),
                other => panic!("transform mismatch: {other:?}"),
            }
        }
    }

    fn transforms_close(a: &MappingTransform, b: &MappingTransform) -> bool {
        match (a, b) {
            (MappingTransform::ThreeD(a), MappingTransform::ThreeD(b)) => {
                matrix3_diff(&a.rotation, &b.rotation) <= 1e-9
                    && vector3_diff(a.translation, b.translation) <= 1e-7
                    && (a.scale - b.scale).abs() <= 1e-9
            }
            (MappingTransform::TwoD(a), MappingTransform::TwoD(b)) => {
                matrix2_diff(&a.rotation, &b.rotation) <= 1e-9
                    && vector2_diff(a.translation, b.translation) <= 1e-7
                    && (a.scale - b.scale).abs() <= 1e-9
            }
            _ => false,
        }
    }

    #[test]
    fn mapping_round_trip_through_the_writer() {
        let file = parse_text(FIXTURE);
        let options = StepWriteOptions::default();
        let text = write_mapping_step(file.mappings(), &options).unwrap();
        let back = parse_text(&text);
        assert_eq!(back.mappings(), file.mappings());
    }

    #[test]
    fn mapping_writer_keeps_transforms_in_inches() {
        let file = parse_text(FIXTURE);
        let options = StepWriteOptions {
            length_unit: crate::write::StepLengthUnit::Inch,
            ..StepWriteOptions::default()
        };
        let text = write_mapping_step(file.mappings(), &options).unwrap();
        assert!(
            text.contains("CONVERSION_BASED_UNIT('INCH'"),
            "inch unit not written:\n{text}"
        );
        let back = parse_text(&text);
        assert_models_close(file.mappings(), back.mappings());
    }

    #[test]
    fn mapping_writer_uses_supplied_external_entities() {
        let file = parse_text(FIXTURE);
        let mut external = BTreeMap::new();
        external.insert(7, "SHAPE_REPRESENTATION('custom',(),$)".to_string());
        let text = write_mapping_step_with_external(
            file.mappings(),
            &StepWriteOptions::default(),
            &external,
        )
        .unwrap();
        assert!(text.contains("#7=SHAPE_REPRESENTATION('custom',(),$);"));
        let back = parse_text(&text);
        assert_eq!(back.mappings(), file.mappings());
    }

    #[test]
    fn conflicting_mapping_placements_are_rejected() {
        let file = parse_text(FIXTURE);
        let mut model = file.mappings().clone();
        let item = model
            .mapped_items
            .iter_mut()
            .find(|item| item.entity_id == 19)
            .unwrap();
        item.transform = Some(MappingTransform::ThreeD(MappingTransform3D {
            rotation: Matrix3::identity(),
            translation: Vector3::new(99.0, 0.0, 0.0),
            scale: 1.0,
        }));
        let result = write_mapping_step(&model, &StepWriteOptions::default());
        assert!(matches!(result, Err(WriteError::Invalid(_))));
    }

    #[test]
    fn inconsistent_mapped_item_fields_are_rejected() {
        let file = parse_text(FIXTURE);
        let mut model = file.mappings().clone();
        model.mapped_items[0].mapped_representation = Some(999);
        let result = write_mapping_step(&model, &StepWriteOptions::default());
        assert!(matches!(result, Err(WriteError::Invalid(_))));
    }

    #[test]
    fn empty_mapping_model_is_rejected() {
        let empty = MappingModel::default();
        let result = write_mapping_step(&empty, &StepWriteOptions::default());
        assert!(matches!(result, Err(WriteError::Invalid(_))));
    }
}
