//! Representation mapping records: `REPRESENTATION_MAP`, `MAPPED_ITEM` and
//! camera image mapped items.
//!
//! A mapped item references a representation map whose origin placement and
//! mapped representation define a local source frame. The target placement
//! defines where that frame lands in the referring representation, so the
//! resolved transform is `target * origin^-1`. 3D targets may be an axis
//! placement or a cartesian transformation operator carrying a positive
//! uniform scale (simple or split
//! across complex components, with one, two or three inherited name labels);
//! 2D axis placements and 2D transformation operators resolve too, carrying
//! uniform scale and reflections. Other placement forms stay recorded with
//! their references and no resolved transform.

use std::collections::BTreeMap;

use nalgebra::{Matrix2, Matrix3, Point2, Point3, Vector2, Vector3};

use crate::access::{entities_matching, first_string, has_group, top_level_references};
use crate::entity_table::EntityLookup;
use crate::geom::{MappedDirection, MappedFile, MappedPoint};
use crate::parser::Param;

/// A resolved 2D similarity transform: `p' = translation + scale * rotation * p`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MappingTransform2D {
    /// Orthogonal 2x2 linear part (a rotation, or a reflection when its
    /// determinant is negative).
    pub rotation: Matrix2<f64>,
    /// Translation applied after scaling and rotation.
    pub translation: Vector2<f64>,
    /// Positive uniform scale factor.
    pub scale: f64,
}

impl MappingTransform2D {
    /// Applies the transform to a 2D point.
    pub fn apply(&self, p: Point2<f64>) -> Point2<f64> {
        Point2::from(self.translation + self.rotation * (p.coords * self.scale))
    }
}

/// A resolved 3D similarity transform: `p' = translation + scale * rotation * p`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MappingTransform3D {
    /// Orthogonal 3x3 linear part (a proper rotation).
    pub rotation: Matrix3<f64>,
    /// Translation applied after scaling and rotation.
    pub translation: Vector3<f64>,
    /// Positive uniform scale factor.
    pub scale: f64,
}

impl MappingTransform3D {
    /// Applies the transform to a 3D point.
    pub fn apply_point(&self, p: Point3<f64>) -> Point3<f64> {
        Point3::from(self.translation + self.rotation * (p.coords * self.scale))
    }
}

/// A resolved mapped-item transform.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MappingTransform {
    /// 3D similarity transform from the mapping origin frame to the target frame.
    ThreeD(MappingTransform3D),
    /// 2D similarity transform from the mapping origin frame to the target frame.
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
    /// Camera-image subtype keyword (`camera_image`, `camera_image_3d_with_scale`,
    /// `camera_image_2d_with_scale`) when this is a camera-image record.
    pub camera_image_kind: Option<String>,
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

fn placement_frame(
    instances: &impl EntityLookup,
    file: &MappedFile,
    id: u64,
) -> Option<MappingTransform3D> {
    if let Some(frame) = file.model.frame(id) {
        let rigid = crate::assembly::Rigid3::from_frame(frame);
        return Some(MappingTransform3D {
            rotation: rigid.rotation,
            translation: rigid.translation,
            scale: 1.0,
        });
    }
    let entity = instances.get(&id)?;
    if entity
        .keyword
        .split('&')
        .any(|group| group.eq_ignore_ascii_case("camera_model_d3"))
    {
        if let Some(Param::Reference(view)) = entity.params.get(1) {
            return placement_frame(instances, file, *view);
        }
        return None;
    }
    if !entity
        .keyword
        .split('&')
        .any(|group| group.eq_ignore_ascii_case("cartesian_transformation_operator_3d"))
    {
        return None;
    }
    let similarity = crate::assembly::parse_similarity_operator(entity, file).ok()?;
    Some(MappingTransform3D {
        rotation: similarity.rotation,
        translation: similarity.translation,
        scale: similarity.scale,
    })
}

fn transform_between(
    instances: &impl EntityLookup,
    file: &MappedFile,
    origin: u64,
    target: u64,
) -> Option<MappingTransform> {
    if let (Some(from), Some(to)) = (
        placement_frame(instances, file, origin),
        placement_frame(instances, file, target),
    ) {
        let rotation = to.rotation * from.rotation.transpose();
        let scale = to.scale / from.scale;
        let translation = to.translation - (rotation * from.translation) * scale;
        return Some(MappingTransform::ThreeD(MappingTransform3D {
            rotation,
            translation,
            scale,
        }));
    }
    if let (Some(from), Some(to)) = (
        placement_frame_2d(instances, file, origin),
        placement_frame_2d(instances, file, target),
    ) {
        let rotation = to.rotation * from.rotation.transpose();
        let scale = to.scale / from.scale;
        let translation = to.translation - (rotation * from.translation) * scale;
        return Some(MappingTransform::TwoD(MappingTransform2D {
            rotation,
            translation,
            scale,
        }));
    }
    None
}

fn placement_frame_2d(
    instances: &impl EntityLookup,
    file: &MappedFile,
    id: u64,
) -> Option<MappingTransform2D> {
    if let Some(frame) = file.model.frame2d(id) {
        return Some(MappingTransform2D {
            rotation: Matrix2::from_columns(&[frame.x, frame.y]),
            translation: frame.origin.coords,
            scale: 1.0,
        });
    }
    let entity = instances.get(&id)?;
    if !entity
        .keyword
        .split('&')
        .any(|group| group.eq_ignore_ascii_case("cartesian_transformation_operator_2d"))
    {
        return None;
    }
    let attrs = crate::assembly::operator_attributes(entity, file, 2)?;
    let axis = |slot: Option<&Param>| -> Option<Option<Vector2<f64>>> {
        match slot {
            None | Some(Param::Unset) | Some(Param::Derived) => Some(None),
            Some(Param::Reference(direction)) => match file.model.direction(*direction) {
                Some(MappedDirection::D2(direction)) => Some(Some(*direction)),
                _ => None,
            },
            _ => None,
        }
    };
    let axis1 = axis(attrs.axis1.as_ref())?;
    let axis2 = axis(attrs.axis2.as_ref())?;
    let scale = match attrs.scale.as_ref() {
        Some(Param::Real(value)) => *value,
        Some(Param::Int(value)) => *value as f64,
        _ => 1.0,
    };
    if !scale.is_finite() || scale <= 0.0 {
        return None;
    }
    let origin_id = attrs.origin.as_ref().and_then(|param| match param {
        Param::Reference(id) => Some(*id),
        _ => None,
    })?;
    let Some(MappedPoint::P2(origin)) = file.model.point(origin_id) else {
        return None;
    };
    let origin = *origin;
    let axes = crate::assembly::operator_axes_2d(axis1, axis2).ok()?;
    Some(MappingTransform2D {
        rotation: Matrix2::from_columns(&axes),
        translation: origin.coords,
        scale,
    })
}

fn is_mapping_keyword(keyword: &str) -> bool {
    if !keyword.contains('&') {
        return matches!(
            keyword,
            "representation_map"
                | "camera_usage"
                | "mapped_item"
                | "camera_image_3d_with_scale"
                | "camera_image_2d_with_scale"
        );
    }
    keyword.split('&').any(|group| group == "mapped_item")
}

fn extract_model(instances: &impl EntityLookup, file: &MappedFile) -> MappingModel {
    let mut out = MappingModel::default();
    let mut by_id: BTreeMap<u64, RepresentationMapRecord> = BTreeMap::new();
    let candidates = entities_matching(instances, is_mapping_keyword);
    for entity in candidates.iter().copied() {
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
    for entity in candidates.iter().copied() {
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
            .and_then(|(origin, target)| transform_between(instances, file, origin, target));
        out.mapped_items.push(MappedItemRecord {
            entity_id: entity.id,
            name: first_string(&entity.params),
            mapping_source,
            mapping_target,
            mapped_representation,
            mapping_origin,
            transform,
            camera_image: has_group(entity, "camera_image")
                || (simple && entity.keyword.starts_with("camera_image")),
            camera_image_kind: entity
                .keyword
                .split('&')
                .find(|group| group.starts_with("camera_image"))
                .map(str::to_string),
        });
    }
    out
}

/// Extracts representation mapping records from the buffered instances.
pub(crate) fn extract_mappings(instances: &impl EntityLookup, file: &mut MappedFile) {
    let mappings = extract_model(instances, file);
    file.mappings = mappings;
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;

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

    #[test]
    fn camera_model_mapping_origin_resolves_to_view_reference_system() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CAMERA_MODEL_D3('cam',#4,$);\n\
#6=SHAPE_REPRESENTATION('src',(),$);\n\
#7=REPRESENTATION_MAP(#5,#6);\n\
#8=MAPPED_ITEM('placed',#7,#4);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let item = &file.mappings().mapped_items[0];
        let MappingTransform::ThreeD(transform) = item.transform.unwrap() else {
            panic!("expected 3D transform");
        };
        let p = transform.apply_point(nalgebra::Point3::new(0.0, 0.0, 0.0));
        assert!(p.coords.norm() < 1e-12);
    }

    #[test]
    fn mapped_items_resolve_operator_targets() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CARTESIAN_POINT('',(10.,0.,0.));\n\
#6=DIRECTION('',(0.,1.,0.));\n\
#7=DIRECTION('',(-1.,0.,0.));\n\
#8=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',#6,#7,#5,1.,$);\n\
#9=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','desc',#6,#7,#5,1.,$);\n\
#10=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','','',$, $, #5, $, $);\n\
#11=SHAPE_REPRESENTATION('src',(),$);\n\
#12=REPRESENTATION_MAP(#4,#11);\n\
#13=MAPPED_ITEM('operator',#12,#8);\n\
#14=MAPPED_ITEM('described',#12,#9);\n\
#15=CARTESIAN_TRANSFORMATION_OPERATOR_3D('', $, $, #5, 2., $);\n\
#16=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','','',$, $, #5, $, $);\n\
#17=MAPPED_ITEM('triple',#12,#16);\n\
#18=MAPPED_ITEM('scaled',#12,#15);\n\
#19=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#5,1.,#3);\n\
#20=MAPPED_ITEM('projected',#12,#19);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let mappings = file.mappings();
        assert_eq!(mappings.mapped_items.len(), 5);
        for id in [13u64, 14] {
            let item = mappings
                .mapped_items
                .iter()
                .find(|item| item.entity_id == id)
                .unwrap();
            let MappingTransform::ThreeD(transform) = item.transform.unwrap() else {
                panic!("expected 3D operator transform for #{id}");
            };
            let p = transform.apply_point(nalgebra::Point3::new(1.0, 0.0, 0.0));
            assert!((p - nalgebra::Point3::new(10.0, 1.0, 0.0)).norm() < 1e-12);
        }
        let triple = mappings
            .mapped_items
            .iter()
            .find(|item| item.entity_id == 17)
            .unwrap();
        let MappingTransform::ThreeD(transform) = triple.transform.unwrap() else {
            panic!("expected triple-label operator transform");
        };
        assert!((transform.rotation - nalgebra::Matrix3::identity()).norm() < 1e-12);
        assert!((transform.translation - nalgebra::Vector3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
        let scaled = mappings
            .mapped_items
            .iter()
            .find(|item| item.entity_id == 18)
            .unwrap();
        let MappingTransform::ThreeD(transform) = scaled.transform.unwrap() else {
            panic!("expected scaled 3D operator transform");
        };
        assert!((transform.scale - 2.0).abs() < 1e-12);
        assert!((transform.rotation - nalgebra::Matrix3::identity()).norm() < 1e-12);
        assert!((transform.translation - nalgebra::Vector3::new(10.0, 0.0, 0.0)).norm() < 1e-12);
        let p = transform.apply_point(Point3::new(1.0, 0.0, 0.0));
        assert!((p - Point3::new(12.0, 0.0, 0.0)).norm() < 1e-12, "{p:?}");
        assert_eq!(scaled.mapping_target, Some(15));
        assert_eq!(scaled.mapping_origin, Some(4));
        assert_eq!(scaled.mapped_representation, Some(11));
        let projected = mappings
            .mapped_items
            .iter()
            .find(|item| item.entity_id == 20)
            .unwrap();
        let MappingTransform::ThreeD(transform) = projected.transform.unwrap() else {
            panic!("expected projected-axis operator transform");
        };
        let p = transform.apply_point(nalgebra::Point3::new(1.0, 0.0, 0.0));
        assert!(
            (p - nalgebra::Point3::new(10.0, 1.0, 0.0)).norm() < 1e-12,
            "{p:?}"
        );

        let written = crate::mapping_write::write_mapping_step(
            mappings,
            &crate::write::StepWriteOptions::default(),
        )
        .unwrap();
        let back = parse_text(&written);
        assert_eq!(back.mappings(), file.mappings());
    }

    #[test]
    fn mapped_items_resolve_2d_operator_targets() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(1.,2.));\n\
#2=DIRECTION('',(1.,0.));\n\
#3=AXIS2_PLACEMENT_2D('',#1,#2);\n\
#4=CARTESIAN_POINT('',(5.,2.));\n\
#5=DIRECTION('',(0.,1.));\n\
#6=CARTESIAN_TRANSFORMATION_OPERATOR_2D('',#5,$,#4,$);\n\
#7=CARTESIAN_TRANSFORMATION_OPERATOR_2D('','desc',#5,$,#4,$);\n\
#8=CARTESIAN_TRANSFORMATION_OPERATOR_2D('','','',#5,$,#4,$);\n\
#9=GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION('src',(),$);\n\
#10=REPRESENTATION_MAP(#3,#9);\n\
#11=MAPPED_ITEM('op2',#10,#6);\n\
#12=MAPPED_ITEM('op2b',#10,#7);\n\
#13=MAPPED_ITEM('op2c',#10,#8);\n\
#14=CARTESIAN_TRANSFORMATION_OPERATOR_2D('',#5,$,#4,2.);\n\
#15=MAPPED_ITEM('scaled',#10,#14);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let mappings = file.mappings();
        assert_eq!(mappings.mapped_items.len(), 4);
        for id in [11u64, 12, 13] {
            let item = mappings
                .mapped_items
                .iter()
                .find(|item| item.entity_id == id)
                .unwrap();
            let MappingTransform::TwoD(transform) = item.transform.unwrap() else {
                panic!("expected 2D operator transform for #{id}");
            };
            let p = transform.apply(Point2::new(1.0, 2.0));
            assert!((p - Point2::new(5.0, 2.0)).norm() < 1e-12);
        }
        let scaled = mappings
            .mapped_items
            .iter()
            .find(|item| item.entity_id == 15)
            .unwrap();
        let MappingTransform::TwoD(transform) = scaled.transform.unwrap() else {
            panic!("expected scaled 2D operator transform");
        };
        assert!((transform.scale - 2.0).abs() < 1e-12);
        let p = transform.apply(Point2::new(2.0, 2.0));
        assert!(
            (p - Point2::new(5.0, 4.0)).norm() < 1e-12,
            "scaled 2D operator point {p:?}"
        );
        assert_eq!(scaled.mapping_target, Some(14));
        let written = crate::mapping_write::write_mapping_step(
            mappings,
            &crate::write::StepWriteOptions::default(),
        )
        .unwrap();
        assert!(
            written.contains("CARTESIAN_TRANSFORMATION_OPERATOR_2D('',#")
                && written.contains(",2.0)"),
            "{written}"
        );
        let back = parse_text(&written);
        assert_eq!(back.mappings(), file.mappings());
    }

    #[test]
    fn mapped_items_use_2d_operator_base_axis_projection() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(1.,2.));\n\
#2=DIRECTION('',(1.,0.));\n\
#3=AXIS2_PLACEMENT_2D('',#1,#2);\n\
#4=CARTESIAN_POINT('',(5.,2.));\n\
#5=DIRECTION('',(0.,1.));\n\
#6=DIRECTION('',(1.,0.));\n\
#7=DIRECTION('',(-1.,0.));\n\
#8=CARTESIAN_TRANSFORMATION_OPERATOR_2D('',#5,$,#4,$);\n\
#9=CARTESIAN_TRANSFORMATION_OPERATOR_2D('',#5,#6,#4,$);\n\
#10=CARTESIAN_TRANSFORMATION_OPERATOR_2D('',$,#6,#4,$);\n\
#11=CARTESIAN_TRANSFORMATION_OPERATOR_2D('',#5,#7,#4,$);\n\
#12=GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION('src',(),$);\n\
#13=REPRESENTATION_MAP(#3,#12);\n\
#14=MAPPED_ITEM('axis1',#13,#8);\n\
#15=MAPPED_ITEM('flip',#13,#9);\n\
#16=MAPPED_ITEM('axis2',#13,#10);\n\
#17=MAPPED_ITEM('keep',#13,#11);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let mappings = file.mappings();
        let transform = |id: u64| -> MappingTransform2D {
            let item = mappings
                .mapped_items
                .iter()
                .find(|item| item.entity_id == id)
                .unwrap();
            let MappingTransform::TwoD(transform) = item.transform.unwrap() else {
                panic!("expected 2D transform for #{id}");
            };
            transform
        };
        let axis1 = transform(14);
        assert!((axis1.apply(Point2::new(2.0, 2.0)) - Point2::new(5.0, 3.0)).norm() < 1e-12);
        assert!((axis1.apply(Point2::new(1.0, 3.0)) - Point2::new(4.0, 2.0)).norm() < 1e-12);
        let flip = transform(15);
        assert!((flip.apply(Point2::new(2.0, 2.0)) - Point2::new(5.0, 3.0)).norm() < 1e-12);
        assert!((flip.apply(Point2::new(1.0, 3.0)) - Point2::new(6.0, 2.0)).norm() < 1e-12);
        let axis2 = transform(16);
        assert!((axis2.apply(Point2::new(2.0, 2.0)) - Point2::new(5.0, 1.0)).norm() < 1e-12);
        assert!((axis2.apply(Point2::new(1.0, 3.0)) - Point2::new(6.0, 2.0)).norm() < 1e-12);
        let keep = transform(17);
        assert!((keep.apply(Point2::new(1.0, 3.0)) - Point2::new(4.0, 2.0)).norm() < 1e-12);
        let written = crate::mapping_write::write_mapping_step(
            mappings,
            &crate::write::StepWriteOptions::default(),
        )
        .unwrap();
        assert!(
            written.contains("AXIS2_PLACEMENT_2D(")
                && written.contains("CARTESIAN_TRANSFORMATION_OPERATOR_2D('',#"),
            "{written}"
        );
        let back = parse_text(&written);
        assert_eq!(back.mappings(), file.mappings());
    }

    #[test]
    fn mapped_items_combine_scaled_and_reflected_2d_operators() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(1.,2.));\n\
#2=DIRECTION('',(1.,0.));\n\
#3=DIRECTION('',(0.,1.));\n\
#4=CARTESIAN_TRANSFORMATION_OPERATOR_2D('',#2,$,#1,2.);\n\
#5=CARTESIAN_POINT('',(5.,2.));\n\
#6=CARTESIAN_TRANSFORMATION_OPERATOR_2D('',#3,#2,#5,4.);\n\
#7=GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION('src',(),$);\n\
#8=REPRESENTATION_MAP(#4,#7);\n\
#9=MAPPED_ITEM('combo',#8,#6);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let mappings = file.mappings();
        let item = mappings
            .mapped_items
            .iter()
            .find(|item| item.entity_id == 9)
            .unwrap();
        let MappingTransform::TwoD(transform) = item.transform.unwrap() else {
            panic!("expected combined 2D transform");
        };
        assert!((transform.scale - 2.0).abs() < 1e-12);
        let origin = transform.apply(Point2::new(1.0, 2.0));
        assert!(
            (origin - Point2::new(5.0, 2.0)).norm() < 1e-12,
            "{origin:?}"
        );
        let offset = transform.apply(Point2::new(2.0, 2.0));
        assert!(
            (offset - Point2::new(5.0, 4.0)).norm() < 1e-12,
            "{offset:?}"
        );
        let written = crate::mapping_write::write_mapping_step(
            mappings,
            &crate::write::StepWriteOptions::default(),
        )
        .unwrap();
        assert!(
            written.contains("CARTESIAN_TRANSFORMATION_OPERATOR_2D('',#"),
            "{written}"
        );
        let back = parse_text(&written);
        assert_eq!(back.mappings(), file.mappings());
    }

    #[test]
    fn mapped_items_accept_complex_transformation_operator_components() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,1.,0.));\n\
#3=DIRECTION('',(-1.,0.,0.));\n\
#4=CARTESIAN_POINT('',(10.,0.,0.));\n\
#5=DIRECTION('',(0.,0.,1.));\n\
#6=( CARTESIAN_TRANSFORMATION_OPERATOR(#2,#3,#4,1.) CARTESIAN_TRANSFORMATION_OPERATOR_3D(#5) FUNCTIONALLY_DEFINED_TRANSFORMATION('','') GEOMETRIC_REPRESENTATION_ITEM() REPRESENTATION_ITEM('') );\n\
#7=CARTESIAN_POINT('',(0.,0.,0.));\n\
#8=DIRECTION('',(0.,0.,1.));\n\
#9=DIRECTION('',(1.,0.,0.));\n\
#10=AXIS2_PLACEMENT_3D('',#7,#8,#9);\n\
#11=SHAPE_REPRESENTATION('src',(),$);\n\
#12=REPRESENTATION_MAP(#10,#11);\n\
#13=MAPPED_ITEM('complex3d',#12,#6);\n\
#14=CARTESIAN_POINT('',(1.,2.));\n\
#15=DIRECTION('',(1.,0.));\n\
#16=AXIS2_PLACEMENT_2D('',#14,#15);\n\
#17=CARTESIAN_POINT('',(5.,2.));\n\
#18=DIRECTION('',(0.,1.));\n\
#19=( CARTESIAN_TRANSFORMATION_OPERATOR(#18,$,#17,2.) CARTESIAN_TRANSFORMATION_OPERATOR_2D() FUNCTIONALLY_DEFINED_TRANSFORMATION('','') GEOMETRIC_REPRESENTATION_ITEM() REPRESENTATION_ITEM('') );\n\
#20=GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION('src2',(),$);\n\
#21=REPRESENTATION_MAP(#16,#20);\n\
#22=MAPPED_ITEM('complex2d',#21,#19);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let mappings = file.mappings();
        let item = mappings
            .mapped_items
            .iter()
            .find(|item| item.entity_id == 13)
            .unwrap();
        let MappingTransform::ThreeD(transform) = item.transform.unwrap() else {
            panic!("expected complex 3D operator transform");
        };
        let p = transform.apply_point(nalgebra::Point3::new(1.0, 0.0, 0.0));
        assert!(
            (p - nalgebra::Point3::new(10.0, 1.0, 0.0)).norm() < 1e-12,
            "{p:?}"
        );
        let item = mappings
            .mapped_items
            .iter()
            .find(|item| item.entity_id == 22)
            .unwrap();
        let MappingTransform::TwoD(transform) = item.transform.unwrap() else {
            panic!("expected complex 2D operator transform");
        };
        assert!((transform.scale - 2.0).abs() < 1e-12);
        let origin = transform.apply(Point2::new(1.0, 2.0));
        assert!(
            (origin - Point2::new(5.0, 2.0)).norm() < 1e-12,
            "{origin:?}"
        );
        let offset = transform.apply(Point2::new(2.0, 2.0));
        assert!(
            (offset - Point2::new(5.0, 4.0)).norm() < 1e-12,
            "{offset:?}"
        );
        let written = crate::mapping_write::write_mapping_step(
            mappings,
            &crate::write::StepWriteOptions::default(),
        )
        .unwrap();
        let back = parse_text(&written);
        assert_eq!(back.mappings(), file.mappings());
    }
}
