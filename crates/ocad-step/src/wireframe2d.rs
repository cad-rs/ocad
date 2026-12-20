//! 2D wireframe representation synthesis.
//!
//! `GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION` records carry 2D
//! points, polylines, bounded curves and composites inside geometric sets,
//! plus 2D mapped items whose source is another 2D wireframe
//! representation. This module resolves those items into millimetre points
//! and polylines without requiring a 3D carrier frame.

use nalgebra::Point2;

use ocad_geom::Curve2;

use crate::geom::{
    MappedFile, MappedPoint, WireframeRepresentationKind, WireframeRepresentationRecord,
};
use crate::mapping::{MappingTransform, MappingTransform2D};

const SAMPLE_SEGMENTS: usize = 32;
const MAX_DEPTH: usize = 8;
const WELD_TOLERANCE: f64 = 1e-9;

/// Resolved geometry of one `GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION`.
#[derive(Debug, Clone, PartialEq)]
pub struct Wireframe2DGeometry {
    /// Owning representation entity id.
    pub representation_id: u64,
    /// Standalone points in millimetres, in item order.
    pub points: Vec<Point2<f64>>,
    /// Sampled curve chains in millimetres, in item order.
    pub curves: Vec<Vec<Point2<f64>>>,
}

impl MappedFile {
    /// Resolves the points and sampled curves of one 2D wireframe
    /// representation into millimetres.
    ///
    /// Geometric sets contribute 2D points, polylines, composite curves and
    /// bounded 2D curves (fixed 32-segment sampling; trimmed carriers with a
    /// reversed sense are traversed back to front). Resolved 2D mapped items
    /// recurse into their source representation with the composed placement
    /// transform; placement-only items and unresolved or 3D mapped items are
    /// skipped. Returns `None` when `representation_id` is not a
    /// `GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION`.
    pub fn wireframe_2d_geometry(&self, representation_id: u64) -> Option<Wireframe2DGeometry> {
        let record = self.wireframe_representations.iter().find(|record| {
            record.id == representation_id && record.kind == WireframeRepresentationKind::TwoD
        })?;
        let mut geometry = Wireframe2DGeometry {
            representation_id,
            points: Vec::new(),
            curves: Vec::new(),
        };
        collect_representation(
            self,
            record,
            None,
            self.units.length_to_mm,
            0,
            &mut vec![representation_id],
            &mut geometry,
        );
        Some(geometry)
    }

    /// Resolves every 2D wireframe representation in entity-id order.
    pub fn wireframe_2d_geometries(&self) -> Vec<Wireframe2DGeometry> {
        self.wireframe_representations
            .iter()
            .filter(|record| record.kind == WireframeRepresentationKind::TwoD)
            .filter_map(|record| self.wireframe_2d_geometry(record.id))
            .collect()
    }
}

fn collect_representation(
    file: &MappedFile,
    record: &WireframeRepresentationRecord,
    transform: Option<MappingTransform2D>,
    scale: f64,
    depth: usize,
    visited: &mut Vec<u64>,
    geometry: &mut Wireframe2DGeometry,
) {
    if depth > MAX_DEPTH {
        return;
    }
    for &item in &record.items {
        collect_item(file, item, transform, scale, depth + 1, visited, geometry);
    }
}

fn collect_item(
    file: &MappedFile,
    item: u64,
    transform: Option<MappingTransform2D>,
    scale: f64,
    depth: usize,
    visited: &mut Vec<u64>,
    geometry: &mut Wireframe2DGeometry,
) {
    if depth > MAX_DEPTH {
        return;
    }
    if let Some(set) = file.geometric_sets.iter().find(|set| set.id == item) {
        for &element in &set.elements {
            collect_item(
                file,
                element,
                transform,
                scale,
                depth + 1,
                visited,
                geometry,
            );
        }
        return;
    }
    if let Some(mapped) = file
        .mappings
        .mapped_items
        .iter()
        .find(|mapped| mapped.entity_id == item)
    {
        let Some(MappingTransform::TwoD(local)) = mapped.transform else {
            return;
        };
        let Some(representation) = mapped.mapped_representation else {
            return;
        };
        if visited.contains(&representation) {
            return;
        }
        let combined = match transform {
            Some(outer) => Some(compose_2d(outer, local)),
            None => Some(local),
        };
        let Some(source) = file.wireframe_representations.iter().find(|record| {
            record.id == representation && record.kind == WireframeRepresentationKind::TwoD
        }) else {
            return;
        };
        visited.push(representation);
        collect_representation(file, source, combined, scale, depth + 1, visited, geometry);
        visited.pop();
        return;
    }
    if let Some(MappedPoint::P2(point)) = file.model.point(item) {
        geometry.points.push(map_point(*point, transform, scale));
        return;
    }
    if let Some(points) = sample_path(file, item, depth) {
        geometry.curves.push(map_curve(points, transform, scale));
        return;
    }
    if let Some(curve) = file.model.curve2d(item)
        && let Some(points) = sample_curve2d(curve)
    {
        geometry.curves.push(map_curve(points, transform, scale));
    }
}

fn sample_path(file: &MappedFile, item: u64, depth: usize) -> Option<Vec<Point2<f64>>> {
    if depth > MAX_DEPTH {
        return None;
    }
    if let Some(polyline) = file.polylines.iter().find(|polyline| polyline.id == item) {
        let mut points = Vec::with_capacity(polyline.points.len());
        for &point_id in &polyline.points {
            match file.model.point(point_id) {
                Some(MappedPoint::P2(point)) => points.push(*point),
                _ => return None,
            }
        }
        return (points.len() >= 2).then_some(points);
    }
    let composite = file
        .composite_curves
        .iter()
        .find(|curve| curve.id == item)?;
    if composite.segments.is_empty() {
        return None;
    }
    let mut chain = Vec::new();
    for &segment_id in &composite.segments {
        let segment = file
            .composite_segments
            .iter()
            .find(|segment| segment.id == segment_id)?;
        let mut points = sample_parent_curve(file, segment.parent_curve, depth + 1)?;
        if !segment.same_sense {
            points.reverse();
        }
        if let Some(first) = points.first()
            && let Some(last) = chain.last()
            && (last - first).norm() <= WELD_TOLERANCE
        {
            points.remove(0);
        }
        chain.extend(points);
    }
    (chain.len() >= 2).then_some(chain)
}

fn sample_parent_curve(file: &MappedFile, curve_id: u64, depth: usize) -> Option<Vec<Point2<f64>>> {
    if let Some(points) = sample_path(file, curve_id, depth) {
        return Some(points);
    }
    let curve = file.model.curve2d(curve_id)?;
    sample_curve2d(curve)
}

fn sample_curve2d(curve: &Curve2) -> Option<Vec<Point2<f64>>> {
    let (t0, t1) = curve.domain();
    if !(t0.is_finite() && t1.is_finite() && t1 > t0) {
        return None;
    }
    let mut points = Vec::with_capacity(SAMPLE_SEGMENTS + 1);
    for step in 0..=SAMPLE_SEGMENTS {
        let t = t0 + (t1 - t0) * step as f64 / SAMPLE_SEGMENTS as f64;
        let point = curve.point(t);
        if !point.iter().all(|value| value.is_finite()) {
            return None;
        }
        points.push(point);
    }
    if !curve2_forward(curve) {
        points.reverse();
    }
    Some(points)
}

fn curve2_forward(curve: &Curve2) -> bool {
    match curve {
        Curve2::Trimmed(trimmed) => trimmed.sense && curve2_forward(&trimmed.basis),
        Curve2::Offset(offset) => curve2_forward(&offset.basis),
        _ => true,
    }
}

fn compose_2d(outer: MappingTransform2D, inner: MappingTransform2D) -> MappingTransform2D {
    MappingTransform2D {
        rotation: outer.rotation * inner.rotation,
        translation: outer.rotation * (inner.translation * outer.scale) + outer.translation,
        scale: outer.scale * inner.scale,
    }
}

fn map_point(point: Point2<f64>, transform: Option<MappingTransform2D>, scale: f64) -> Point2<f64> {
    let point = match transform {
        Some(transform) => transform.apply(point),
        None => point,
    };
    Point2::new(point.x * scale, point.y * scale)
}

fn map_curve(
    points: Vec<Point2<f64>>,
    transform: Option<MappingTransform2D>,
    scale: f64,
) -> Vec<Point2<f64>> {
    points
        .into_iter()
        .map(|point| map_point(point, transform, scale))
        .collect()
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;

    #[test]
    fn wireframe_2d_geometry_resolves_points_polylines_and_sampled_curves() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );\n\
#3=( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );\n\
#4=( GEOMETRIC_REPRESENTATION_CONTEXT(2) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3)) REPRESENTATION_CONTEXT('2D','') );\n\
#5=CARTESIAN_POINT('',(1.,2.));\n\
#6=CARTESIAN_POINT('',(4.,2.));\n\
#7=CARTESIAN_POINT('',(7.,2.));\n\
#8=POLYLINE('',(#5,#6,#7));\n\
#9=CARTESIAN_POINT('',(0.,0.));\n\
#10=DIRECTION('',(1.,0.));\n\
#11=VECTOR('',#10,1.);\n\
#12=LINE('',#9,#11);\n\
#13=CARTESIAN_POINT('',(2.,0.));\n\
#14=CARTESIAN_POINT('',(5.,0.));\n\
#15=TRIMMED_CURVE('',#12,(#13,PARAMETER_VALUE(2.)),(#14,PARAMETER_VALUE(5.)),.F.,.PARAMETER.);\n\
#16=CARTESIAN_POINT('',(10.,0.));\n\
#17=DIRECTION('',(1.,0.));\n\
#18=AXIS2_PLACEMENT_2D('',#16,#17);\n\
#19=CIRCLE('',#18,2.);\n\
#20=GEOMETRIC_CURVE_SET('',(#5,#8,#15,#19));\n\
#21=AXIS2_PLACEMENT_2D('',#9,#10);\n\
#22=GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION('2D',(#20,#21),#4);\n\
#23=GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION('empty',(#21),#4);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let geometry = file.wireframe_2d_geometry(22).unwrap();
        assert_eq!(geometry.representation_id, 22);
        assert_eq!(geometry.points, vec![Point2::new(1.0, 2.0)]);
        assert_eq!(geometry.curves.len(), 3);

        let polyline = &geometry.curves[0];
        assert_eq!(
            polyline,
            &vec![
                Point2::new(1.0, 2.0),
                Point2::new(4.0, 2.0),
                Point2::new(7.0, 2.0)
            ]
        );

        let trimmed = &geometry.curves[1];
        assert_eq!(trimmed.len(), SAMPLE_SEGMENTS + 1);
        assert!((trimmed[0] - Point2::new(5.0, 0.0)).norm() < 1e-12);
        assert!((trimmed[16] - Point2::new(3.5, 0.0)).norm() < 1e-12);
        assert!((trimmed[32] - Point2::new(2.0, 0.0)).norm() < 1e-12);

        let circle = &geometry.curves[2];
        assert_eq!(circle.len(), SAMPLE_SEGMENTS + 1);
        assert!((circle[0] - Point2::new(12.0, 0.0)).norm() < 1e-12);
        assert!((circle[8] - Point2::new(10.0, 2.0)).norm() < 1e-12);
        assert!((circle[32] - Point2::new(12.0, 0.0)).norm() < 1e-12);

        let empty = file.wireframe_2d_geometry(23).unwrap();
        assert!(empty.points.is_empty());
        assert!(empty.curves.is_empty());
        assert!(file.wireframe_2d_geometry(20).is_none());

        let all = file.wireframe_2d_geometries();
        assert_eq!(
            all.iter()
                .map(|geometry| geometry.representation_id)
                .collect::<Vec<_>>(),
            vec![22, 23]
        );
    }

    #[test]
    fn wireframe_2d_geometry_scales_file_units_to_millimetres() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);\n\
#3=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#1);\n\
#4=( CONVERSION_BASED_UNIT('INCH',#3) LENGTH_UNIT() NAMED_UNIT(#2) );\n\
#5=( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );\n\
#6=( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );\n\
#7=( GEOMETRIC_REPRESENTATION_CONTEXT(2) GLOBAL_UNIT_ASSIGNED_CONTEXT((#4,#5,#6)) REPRESENTATION_CONTEXT('2D','') );\n\
#8=CARTESIAN_POINT('',(1.,2.));\n\
#9=CARTESIAN_POINT('',(3.,2.));\n\
#10=POLYLINE('',(#8,#9));\n\
#11=GEOMETRIC_CURVE_SET('',(#8,#10));\n\
#12=GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION('inch',(#11),#7);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let geometry = file.wireframe_2d_geometry(12).unwrap();
        assert_eq!(geometry.points.len(), 1);
        assert!((geometry.points[0] - Point2::new(25.4, 50.8)).norm() < 1e-9);
        assert_eq!(geometry.curves.len(), 1);
        assert!((geometry.curves[0][0] - Point2::new(25.4, 50.8)).norm() < 1e-9);
        assert!((geometry.curves[0][1] - Point2::new(76.2, 50.8)).norm() < 1e-9);
    }

    #[test]
    fn wireframe_2d_geometry_applies_nested_mapped_item_transforms() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );\n\
#3=( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );\n\
#4=( GEOMETRIC_REPRESENTATION_CONTEXT(2) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3)) REPRESENTATION_CONTEXT('2D','') );\n\
#5=CARTESIAN_POINT('',(0.,0.));\n\
#6=DIRECTION('',(1.,0.));\n\
#7=VECTOR('',#6,1.);\n\
#8=LINE('',#5,#7);\n\
#9=CARTESIAN_POINT('',(0.,0.));\n\
#10=CARTESIAN_POINT('',(2.,0.));\n\
#11=TRIMMED_CURVE('',#8,(#9,PARAMETER_VALUE(0.)),(#10,PARAMETER_VALUE(2.)),.T.,.PARAMETER.);\n\
#12=CARTESIAN_POINT('',(2.,0.));\n\
#13=CARTESIAN_POINT('',(3.,0.));\n\
#14=POLYLINE('',(#12,#13));\n\
#15=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#11);\n\
#16=COMPOSITE_CURVE_SEGMENT(.CONTINUOUS.,.T.,#14);\n\
#17=COMPOSITE_CURVE('',(#15,#16),.F.);\n\
#18=GEOMETRIC_CURVE_SET('',(#17));\n\
#19=GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION('src',(#18),$);\n\
#20=CARTESIAN_POINT('',(0.,0.));\n\
#21=DIRECTION('',(1.,0.));\n\
#22=AXIS2_PLACEMENT_2D('',#20,#21);\n\
#23=REPRESENTATION_MAP(#22,#19);\n\
#24=CARTESIAN_POINT('',(10.,5.));\n\
#25=DIRECTION('',(0.,1.));\n\
#26=AXIS2_PLACEMENT_2D('',#24,#25);\n\
#27=MAPPED_ITEM('first',#23,#26);\n\
#28=GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION('mid',(#27),$);\n\
#29=CARTESIAN_POINT('',(5.,0.));\n\
#30=DIRECTION('',(1.,0.));\n\
#31=AXIS2_PLACEMENT_2D('',#29,#30);\n\
#32=REPRESENTATION_MAP(#22,#28);\n\
#33=MAPPED_ITEM('second',#32,#31);\n\
#34=CARTESIAN_POINT('',(1.,1.));\n\
#35=GEOMETRIC_CURVE_SET('',(#34));\n\
#36=GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION('outer',(#35,#33),#4);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let geometry = file.wireframe_2d_geometry(36).unwrap();
        assert_eq!(geometry.points, vec![Point2::new(1.0, 1.0)]);
        assert_eq!(geometry.curves.len(), 1);
        let curve = &geometry.curves[0];
        assert_eq!(curve.len(), SAMPLE_SEGMENTS + 2);
        assert!((curve[0] - Point2::new(15.0, 5.0)).norm() < 1e-12);
        assert!((curve[32] - Point2::new(15.0, 7.0)).norm() < 1e-12);
        assert!((curve[33] - Point2::new(15.0, 8.0)).norm() < 1e-12);
        for point in curve {
            assert!((point.x - 15.0).abs() < 1e-12);
            assert!(point.y >= 5.0 && point.y <= 8.0);
        }
    }

    #[test]
    fn wireframe_2d_geometry_applies_scaled_reflected_mapping() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );\n\
#3=( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );\n\
#4=( GEOMETRIC_REPRESENTATION_CONTEXT(2) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2,#3)) REPRESENTATION_CONTEXT('2D','') );\n\
#5=CARTESIAN_POINT('',(1.,0.));\n\
#6=GEOMETRIC_CURVE_SET('',(#5));\n\
#7=GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION('src',(#6),#4);\n\
#8=CARTESIAN_POINT('',(0.,0.));\n\
#9=DIRECTION('',(1.,0.));\n\
#10=AXIS2_PLACEMENT_2D('',#8,#9);\n\
#11=REPRESENTATION_MAP(#10,#7);\n\
#12=CARTESIAN_POINT('',(10.,0.));\n\
#16=DIRECTION('',(0.,1.));\n\
#13=CARTESIAN_TRANSFORMATION_OPERATOR_2D('',#16,#9,#12,2.);\n\
#14=MAPPED_ITEM('scaled',#11,#13);\n\
#15=GEOMETRICALLY_BOUNDED_2D_WIREFRAME_REPRESENTATION('outer',(#14),#4);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let geometry = file.wireframe_2d_geometry(15).unwrap();
        assert_eq!(geometry.points, vec![Point2::new(10.0, 2.0)]);
    }

    #[test]
    fn compose_2d_preserves_uniform_scale() {
        let outer = MappingTransform2D {
            rotation: nalgebra::Matrix2::identity(),
            translation: nalgebra::Vector2::new(10.0, 0.0),
            scale: 2.0,
        };
        let inner = MappingTransform2D {
            rotation: nalgebra::Matrix2::identity(),
            translation: nalgebra::Vector2::new(1.0, 0.0),
            scale: 3.0,
        };
        let combined = compose_2d(outer, inner);
        assert!((combined.scale - 6.0).abs() < 1e-12);
        assert!((combined.apply(Point2::new(0.0, 0.0)) - Point2::new(12.0, 0.0)).norm() < 1e-12);
        assert!((combined.apply(Point2::new(1.0, 0.0)) - Point2::new(18.0, 0.0)).norm() < 1e-12);
    }
}
