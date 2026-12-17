//! Representation mapping records: `REPRESENTATION_MAP`, `MAPPED_ITEM` and
//! camera image mapped items.
//!
//! A mapped item references a representation map whose origin placement and
//! mapped representation define a local source frame. The target placement
//! defines where that frame lands in the referring representation, so the
//! resolved transform is `target * origin^-1` (the same composition the
//! reference readers apply to mapped items). Both 3D axis placements and 2D
//! drawing placements resolve; other placement forms stay recorded with
//! their references and no resolved transform.

use std::collections::BTreeMap;

use nalgebra::{Matrix2, Matrix3, Point2, Vector2};

use crate::geom::MappedFile;
use crate::parser::{Entity, Param};

/// A resolved 2D rigid transform: `p' = translation + rotation * p`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MappingTransform2D {
    /// 2x2 rotation matrix.
    pub rotation: Matrix2<f64>,
    /// Translation applied after rotation.
    pub translation: Vector2<f64>,
}

impl MappingTransform2D {
    /// Applies the transform to a 2D point.
    pub fn apply(&self, p: Point2<f64>) -> Point2<f64> {
        Point2::from(self.translation + self.rotation * p.coords)
    }
}

/// A resolved mapped-item transform.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MappingTransform {
    /// 3D rigid transform from the mapping origin frame to the target frame.
    ThreeD(ocad_math::Rigid3),
    /// 2D rigid transform from the mapping origin frame to the target frame.
    TwoD(MappingTransform2D),
}

/// One `REPRESENTATION_MAP` or `CAMERA_USAGE` record.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RepresentationMapRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Mapping origin item reference.
    pub mapping_origin: Option<u64>,
    /// Mapped representation reference.
    pub mapped_representation: Option<u64>,
    /// Whether the record is a `CAMERA_USAGE` subtype.
    pub camera_usage: bool,
}

/// One `MAPPED_ITEM` (or camera-image mapped item) record.
#[derive(Debug, Clone, PartialEq)]
pub struct MappedItemRecord {
    /// Entity id.
    pub entity_id: u64,
    /// Item name.
    pub name: Option<String>,
    /// Mapping source (`REPRESENTATION_MAP` / `CAMERA_USAGE`) reference.
    pub mapping_source: Option<u64>,
    /// Mapping target placement (or planar box) reference.
    pub mapping_target: Option<u64>,
    /// Mapped representation resolved through the source map.
    pub mapped_representation: Option<u64>,
    /// Mapping origin item resolved through the source map.
    pub mapping_origin: Option<u64>,
    /// Resolved transform from mapping origin to target placement.
    pub transform: Option<MappingTransform>,
    /// Whether the record is a `CAMERA_IMAGE` complex instance.
    pub camera_image: bool,
}

/// All representation-mapping records extracted from one file.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MappingModel {
    /// Representation maps in entity-id order.
    pub representation_maps: Vec<RepresentationMapRecord>,
    /// Mapped items in entity-id order.
    pub mapped_items: Vec<MappedItemRecord>,
}

impl MappedFile {
    /// Representation mapping records for this file.
    pub fn mappings(&self) -> &MappingModel {
        &self.mappings
    }
}

fn has_group(entity: &Entity, group: &str) -> bool {
    entity.keyword.split('&').any(|item| item == group)
}

fn top_level_references(params: &[Param]) -> Vec<u64> {
    params
        .iter()
        .filter_map(|param| match param {
            Param::Reference(id) => Some(*id),
            _ => None,
        })
        .collect()
}

fn entity_name(entity: &Entity) -> Option<String> {
    entity.params.iter().find_map(|param| match param {
        Param::Str(value) if !value.trim().is_empty() => Some(value.trim().to_string()),
        _ => None,
    })
}

fn transform_between(file: &MappedFile, origin: u64, target: u64) -> Option<MappingTransform> {
    if let (Some(from), Some(to)) = (file.model.frame(origin), file.model.frame(target)) {
        let from_basis = Matrix3::from_columns(&[from.x, from.y, from.z]);
        let to_basis = Matrix3::from_columns(&[to.x, to.y, to.z]);
        let rotation = to_basis * from_basis.transpose();
        let translation = to.origin.coords - rotation * from.origin.coords;
        return Some(MappingTransform::ThreeD(ocad_math::Rigid3::new(
            rotation,
            translation,
        )));
    }
    if let (Some(from), Some(to)) = (file.model.frame2d(origin), file.model.frame2d(target)) {
        let from_basis = Matrix2::from_columns(&[from.x, from.y]);
        let to_basis = Matrix2::from_columns(&[to.x, to.y]);
        let rotation = to_basis * from_basis.transpose();
        let translation = to.origin.coords - rotation * from.origin.coords;
        return Some(MappingTransform::TwoD(MappingTransform2D {
            rotation,
            translation,
        }));
    }
    None
}

fn extract_model(instances: &BTreeMap<u64, Entity>, file: &MappedFile) -> MappingModel {
    let mut out = MappingModel::default();
    let mut by_id: BTreeMap<u64, RepresentationMapRecord> = BTreeMap::new();
    for entity in instances.values() {
        let camera_usage = entity.keyword == "camera_usage";
        if entity.keyword != "representation_map" && !camera_usage {
            continue;
        }
        let reference_list = top_level_references(&entity.params);
        let record = RepresentationMapRecord {
            entity_id: entity.id,
            mapping_origin: reference_list.first().copied(),
            mapped_representation: reference_list.get(1).copied(),
            camera_usage,
        };
        by_id.insert(entity.id, record.clone());
        out.representation_maps.push(record);
    }
    for entity in instances.values() {
        let simple = !entity.keyword.contains('&');
        let is_mapped_item = if simple {
            entity.keyword == "mapped_item"
                || entity.keyword == "camera_image_3d_with_scale"
                || entity.keyword == "camera_image_2d_with_scale"
        } else {
            has_group(entity, "mapped_item")
        };
        if !is_mapped_item {
            continue;
        }
        let refs = top_level_references(&entity.params);
        let mapping_source = refs.first().copied();
        let mapping_target = refs.get(1).copied();
        let source_record = mapping_source.and_then(|id| by_id.get(&id));
        let mapped_representation = source_record.and_then(|record| record.mapped_representation);
        let mapping_origin = source_record.and_then(|record| record.mapping_origin);
        let transform = mapping_origin
            .zip(mapping_target)
            .and_then(|(origin, target)| transform_between(file, origin, target));
        out.mapped_items.push(MappedItemRecord {
            entity_id: entity.id,
            name: entity_name(entity),
            mapping_source,
            mapping_target,
            mapped_representation,
            mapping_origin,
            transform,
            camera_image: has_group(entity, "camera_image")
                || (simple && entity.keyword.starts_with("camera_image")),
        });
    }
    out
}

/// Extracts representation mapping records from the buffered instances.
pub(crate) fn extract_mappings(instances: &BTreeMap<u64, Entity>, file: &mut MappedFile) {
    let mappings = extract_model(instances, file);
    file.mappings = mappings;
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
    fn mapped_items_resolve_3d_and_2d_transforms() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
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
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let mappings = file.mappings();
        assert_eq!(mappings.representation_maps.len(), 2);
        assert_eq!(mappings.representation_maps[0].mapping_origin, Some(4));
        assert_eq!(
            mappings.representation_maps[0].mapped_representation,
            Some(7)
        );
        assert_eq!(mappings.mapped_items.len(), 3);

        let placed = &mappings.mapped_items[0];
        assert_eq!(placed.name.as_deref(), Some("placed"));
        assert_eq!(placed.mapping_source, Some(8));
        assert_eq!(placed.mapping_target, Some(6));
        assert_eq!(placed.mapped_representation, Some(7));
        let MappingTransform::ThreeD(transform) = placed.transform.unwrap() else {
            panic!("expected 3D transform");
        };
        let p = transform.apply_point(nalgebra::Point3::new(0.0, 0.0, 0.0));
        assert!((p - nalgebra::Point3::new(10.0, 0.0, 0.0)).norm() < 1e-12);

        let flat = &mappings.mapped_items[1];
        assert_eq!(flat.mapped_representation, Some(16));
        let MappingTransform::TwoD(transform) = flat.transform.unwrap() else {
            panic!("expected 2D transform");
        };
        let p = transform.apply(Point2::new(1.0, 2.0));
        assert!((p - Point2::new(5.0, 2.0)).norm() < 1e-12);

        let camera = &mappings.mapped_items[2];
        assert!(camera.camera_image);
        assert_eq!(camera.mapping_source, Some(8));
        assert_eq!(camera.mapping_target, Some(6));
        assert!(camera.name.is_none());
    }
}
