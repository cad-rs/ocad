//! ISO 10303-21 writer for CSG primitive, half-space and boolean-result
//! records.
//!
//! The writer keeps every record entity id from the mapped file and rebuilds
//! each referenced placement, centre point, plane or enclosure box from the
//! resolved geometry at its original id. References that are not CSG
//! records in the file are emitted as minimal placeholders unless the caller
//! supplies their entity text through [`write_csg_step_with_external`].

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

use crate::geom::{
    BooleanOperator, CsgBoxDomain, CsgPrimitivePlacement, CsgPrimitiveShape, MappedFile,
    MappedPoint, MappedSurface,
};
use crate::write::{
    StepWriteOptions, WriteError, WriterUnits, add_writer_units, escape_text, real,
    validate_write_options, write_file_footer, write_file_header,
};

struct CsgWriter<'a> {
    options: &'a StepWriteOptions,
    external: &'a BTreeMap<u64, String>,
    file: &'a MappedFile,
    rows: BTreeMap<u64, String>,
    references: BTreeSet<u64>,
    next_extra: u64,
    units: Option<WriterUnits>,
    context: Option<u64>,
}

/// Writes the CSG primitive and boolean-result records of a mapped file as a
/// deterministic standalone STEP file.
pub fn write_csg_step(file: &MappedFile, options: &StepWriteOptions) -> Result<String, WriteError> {
    write_csg_step_with_external(file, options, &BTreeMap::new())
}

/// Writes the CSG primitive and boolean-result records as a deterministic
/// standalone STEP file. `external` maps source entity ids to complete Part 21
/// bodies (`KEYWORD(...)`, without `#id=` and `;`) for referenced placements,
/// centre points, base surfaces, enclosures and boolean operands outside the
/// CSG records.
pub fn write_csg_step_with_external(
    file: &MappedFile,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<String, WriteError> {
    if file.csg_primitives.is_empty() && file.boolean_results.is_empty() {
        return Err(WriteError::Invalid("empty CSG model"));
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
    validate_model(file)?;
    let base = model_max_id(file).max(external.keys().copied().max().unwrap_or(0));
    let mut writer = CsgWriter {
        options,
        external,
        file,
        rows: BTreeMap::new(),
        references: BTreeSet::new(),
        next_extra: base + 1,
        units: None,
        context: None,
    };
    writer.emit_records()?;
    writer.finish()
}

fn validate_model(file: &MappedFile) -> Result<(), WriteError> {
    let mut ids = BTreeSet::new();
    for primitive in &file.csg_primitives {
        let placement = match primitive.placement {
            CsgPrimitivePlacement::Axis1(id)
            | CsgPrimitivePlacement::Axis2(id)
            | CsgPrimitivePlacement::Point(id)
            | CsgPrimitivePlacement::Surface(id) => Some(id),
            CsgPrimitivePlacement::World => None,
        };
        if primitive.id == 0 || placement == Some(0) {
            return Err(WriteError::Invalid("CSG entity id must be nonzero"));
        }
        if !ids.insert(primitive.id) {
            return Err(WriteError::Invalid("duplicate CSG entity id"));
        }
        if let CsgPrimitiveShape::HalfSpace {
            enclosure: Some(enclosure),
            ..
        } = &primitive.shape
        {
            if enclosure.id == 0 || enclosure.corner == 0 {
                return Err(WriteError::Invalid("CSG entity id must be nonzero"));
            }
        }
    }
    for result in &file.boolean_results {
        if result.id == 0 || result.first_operand == 0 || result.second_operand == 0 {
            return Err(WriteError::Invalid("CSG entity id must be nonzero"));
        }
        if !ids.insert(result.id) {
            return Err(WriteError::Invalid("duplicate CSG entity id"));
        }
    }
    Ok(())
}

fn model_max_id(file: &MappedFile) -> u64 {
    let mut max = 0u64;
    for primitive in &file.csg_primitives {
        max = max.max(primitive.id);
        max = match primitive.placement {
            CsgPrimitivePlacement::Axis1(id)
            | CsgPrimitivePlacement::Axis2(id)
            | CsgPrimitivePlacement::Point(id)
            | CsgPrimitivePlacement::Surface(id) => max.max(id),
            CsgPrimitivePlacement::World => max,
        };
        if let CsgPrimitiveShape::HalfSpace {
            enclosure: Some(enclosure),
            ..
        } = &primitive.shape
        {
            max = max.max(enclosure.id).max(enclosure.corner);
        }
    }
    for result in &file.boolean_results {
        max = max
            .max(result.id)
            .max(result.first_operand)
            .max(result.second_operand);
    }
    max
}

impl CsgWriter<'_> {
    fn emit_records(&mut self) -> Result<(), WriteError> {
        let scale = self.options.length_unit.mm_per_unit();
        for primitive in &self.file.csg_primitives {
            let name = self.string_opt(primitive.name.as_deref());
            let body = match (&primitive.placement, &primitive.shape) {
                (
                    CsgPrimitivePlacement::Axis1(position),
                    CsgPrimitiveShape::RightCircularCylinder {
                        height_mm,
                        radius_mm,
                    },
                ) => {
                    let position = self.axis1_ref(*position)?;
                    let height = real(*height_mm / scale)?;
                    let radius = real(*radius_mm / scale)?;
                    format!("RIGHT_CIRCULAR_CYLINDER({name},{position},{height},{radius})")
                }
                (
                    CsgPrimitivePlacement::Axis1(position),
                    CsgPrimitiveShape::RightCircularCone {
                        height_mm,
                        radius_mm,
                        semi_angle_rad,
                    },
                ) => {
                    let position = self.axis1_ref(*position)?;
                    let height = real(*height_mm / scale)?;
                    let radius = real(*radius_mm / scale)?;
                    let angle = real(*semi_angle_rad)?;
                    format!("RIGHT_CIRCULAR_CONE({name},{position},{height},{radius},{angle})")
                }
                (
                    CsgPrimitivePlacement::Axis1(position),
                    CsgPrimitiveShape::Torus {
                        major_radius_mm,
                        minor_radius_mm,
                    },
                ) => {
                    let position = self.axis1_ref(*position)?;
                    let major = real(*major_radius_mm / scale)?;
                    let minor = real(*minor_radius_mm / scale)?;
                    format!("TORUS({name},{position},{major},{minor})")
                }
                (CsgPrimitivePlacement::Point(centre), CsgPrimitiveShape::Sphere { radius_mm }) => {
                    let centre = self.point_ref(*centre)?;
                    let radius = real(*radius_mm / scale)?;
                    format!("SPHERE({name},{radius},{centre})")
                }
                (
                    CsgPrimitivePlacement::Axis2(position),
                    CsgPrimitiveShape::Block { x_mm, y_mm, z_mm },
                ) => {
                    let position = self.axis2_ref(*position)?;
                    let x = real(*x_mm / scale)?;
                    let y = real(*y_mm / scale)?;
                    let z = real(*z_mm / scale)?;
                    format!("BLOCK({name},{position},{x},{y},{z})")
                }
                (
                    CsgPrimitivePlacement::Axis2(position),
                    CsgPrimitiveShape::RightAngularWedge {
                        x_mm,
                        y_mm,
                        z_mm,
                        ltx_mm,
                    },
                ) => {
                    let position = self.axis2_ref(*position)?;
                    let x = real(*x_mm / scale)?;
                    let y = real(*y_mm / scale)?;
                    let z = real(*z_mm / scale)?;
                    let ltx = real(*ltx_mm / scale)?;
                    format!("RIGHT_ANGULAR_WEDGE({name},{position},{x},{y},{z},{ltx})")
                }
                (
                    CsgPrimitivePlacement::Axis2(position),
                    CsgPrimitiveShape::RectangularPyramid {
                        x_mm,
                        y_mm,
                        height_mm,
                    },
                ) => {
                    let position = self.axis2_ref(*position)?;
                    let x = real(*x_mm / scale)?;
                    let y = real(*y_mm / scale)?;
                    let height = real(*height_mm / scale)?;
                    format!("RECTANGULAR_PYRAMID({name},{position},{x},{y},{height})")
                }
                (CsgPrimitivePlacement::World, CsgPrimitiveShape::Tetrahedron { points_mm }) => {
                    let points = self.faceted_points(points_mm)?;
                    format!("TETRAHEDRON({name},{points})")
                }
                (
                    CsgPrimitivePlacement::World,
                    CsgPrimitiveShape::ConvexHexahedron { points_mm },
                ) => {
                    let points = self.faceted_points(points_mm)?;
                    format!("CONVEX_HEXAHEDRON({name},{points})")
                }
                (
                    CsgPrimitivePlacement::Axis2(position),
                    CsgPrimitiveShape::Ellipsoid {
                        semi_axis_1_mm,
                        semi_axis_2_mm,
                        semi_axis_3_mm,
                    },
                ) => {
                    let position = self.axis2_ref(*position)?;
                    let a = real(*semi_axis_1_mm / scale)?;
                    let b = real(*semi_axis_2_mm / scale)?;
                    let c = real(*semi_axis_3_mm / scale)?;
                    format!("ELLIPSOID({name},{position},{a},{b},{c})")
                }
                (
                    CsgPrimitivePlacement::Axis2(position),
                    CsgPrimitiveShape::EccentricCone {
                        semi_axis_1_mm,
                        semi_axis_2_mm,
                        height_mm,
                        x_offset_mm,
                        y_offset_mm,
                        ratio,
                    },
                ) => {
                    let position = self.axis2_ref(*position)?;
                    let a = real(*semi_axis_1_mm / scale)?;
                    let b = real(*semi_axis_2_mm / scale)?;
                    let height = real(*height_mm / scale)?;
                    let x_offset = real(*x_offset_mm / scale)?;
                    let y_offset = real(*y_offset_mm / scale)?;
                    let ratio = real(*ratio)?;
                    format!(
                        "ECCENTRIC_CONE({name},{position},{a},{b},{height},{x_offset},{y_offset},{ratio})"
                    )
                }
                (
                    CsgPrimitivePlacement::Surface(surface),
                    CsgPrimitiveShape::HalfSpace {
                        agreement_flag,
                        enclosure,
                    },
                ) => {
                    let surface = self.surface_ref(*surface)?;
                    let flag = if *agreement_flag { ".T." } else { ".F." };
                    match enclosure {
                        Some(enclosure) => {
                            let enclosure = self.box_domain_ref(enclosure)?;
                            format!("BOXED_HALF_SPACE({name},{surface},{flag},{enclosure})")
                        }
                        None => format!("HALF_SPACE_SOLID({name},{surface},{flag})"),
                    }
                }
                _ => {
                    return Err(WriteError::Invalid(
                        "CSG primitive placement does not match its kind",
                    ));
                }
            };
            self.add_record(primitive.id, body)?;
        }
        for result in &self.file.boolean_results {
            let operator = match result.operator {
                BooleanOperator::Union => ".UNION.",
                BooleanOperator::Intersection => ".INTERSECTION.",
                BooleanOperator::Difference => ".DIFFERENCE.",
            };
            let first = self.operand_ref(result.first_operand);
            let second = self.operand_ref(result.second_operand);
            let name = self.string_opt(result.name.as_deref());
            let body = format!("BOOLEAN_RESULT({name},{operator},{first},{second})");
            self.add_record(result.id, body)?;
        }
        Ok(())
    }

    fn axis1_ref(&mut self, position: u64) -> Result<String, WriteError> {
        if self.rows.contains_key(&position) {
            return Ok(format!("#{position}"));
        }
        if self.external.contains_key(&position) {
            self.references.insert(position);
            return Ok(format!("#{position}"));
        }
        let Some(frame) = self.file.model.axis1(position).copied() else {
            self.references.insert(position);
            return Ok(format!("#{position}"));
        };
        let body = self.axis1_body(frame.origin, frame.dir)?;
        self.add_record(position, body)?;
        Ok(format!("#{position}"))
    }

    fn axis2_ref(&mut self, position: u64) -> Result<String, WriteError> {
        if self.rows.contains_key(&position) {
            return Ok(format!("#{position}"));
        }
        if self.external.contains_key(&position) {
            self.references.insert(position);
            return Ok(format!("#{position}"));
        }
        let Some(frame) = self.file.model.frame(position).copied() else {
            self.references.insert(position);
            return Ok(format!("#{position}"));
        };
        let body = self.axis2_body(frame.origin, frame.z, frame.x)?;
        self.add_record(position, body)?;
        Ok(format!("#{position}"))
    }

    fn point_ref(&mut self, point: u64) -> Result<String, WriteError> {
        if self.rows.contains_key(&point) {
            return Ok(format!("#{point}"));
        }
        if self.external.contains_key(&point) {
            self.references.insert(point);
            return Ok(format!("#{point}"));
        }
        let Some(MappedPoint::P3(coords)) = self.file.model.point(point) else {
            self.references.insert(point);
            return Ok(format!("#{point}"));
        };
        let scale = self.options.length_unit.mm_per_unit();
        let x = real(coords.x / scale)?;
        let y = real(coords.y / scale)?;
        let z = real(coords.z / scale)?;
        self.add_record(point, format!("CARTESIAN_POINT('',({x},{y},{z}))"))?;
        Ok(format!("#{point}"))
    }

    fn faceted_points(
        &mut self,
        points_mm: &[nalgebra::Point3<f64>],
    ) -> Result<String, WriteError> {
        let scale = self.options.length_unit.mm_per_unit();
        let mut refs = Vec::with_capacity(points_mm.len());
        for point in points_mm {
            let x = real(point.x / scale)?;
            let y = real(point.y / scale)?;
            let z = real(point.z / scale)?;
            let id = self.alloc_extra(format!("CARTESIAN_POINT('',({x},{y},{z}))"));
            refs.push(format!("#{id}"));
        }
        Ok(format!("({})", refs.join(",")))
    }

    fn surface_ref(&mut self, surface: u64) -> Result<String, WriteError> {
        if self.rows.contains_key(&surface) {
            return Ok(format!("#{surface}"));
        }
        if self.external.contains_key(&surface) {
            self.references.insert(surface);
            return Ok(format!("#{surface}"));
        }
        let Some(MappedSurface::Plane(plane)) = self.file.model.surface(surface) else {
            self.references.insert(surface);
            return Ok(format!("#{surface}"));
        };
        let plane = plane.clone();
        let placement = self.axis2_body(plane.origin(), plane.normal(), plane.u_dir())?;
        let placement = self.alloc_extra(placement);
        self.add_record(surface, format!("PLANE('',#{placement})"))?;
        Ok(format!("#{surface}"))
    }

    fn box_domain_ref(&mut self, domain: &CsgBoxDomain) -> Result<String, WriteError> {
        if self.rows.contains_key(&domain.id) {
            return Ok(format!("#{}", domain.id));
        }
        if self.external.contains_key(&domain.id) {
            self.references.insert(domain.id);
            return Ok(format!("#{}", domain.id));
        }
        let corner = self.point_ref(domain.corner)?;
        let scale = self.options.length_unit.mm_per_unit();
        let x = real(domain.x_mm / scale)?;
        let y = real(domain.y_mm / scale)?;
        let z = real(domain.z_mm / scale)?;
        self.add_record(domain.id, format!("BOX_DOMAIN({corner},{x},{y},{z})"))?;
        Ok(format!("#{}", domain.id))
    }

    fn axis1_body(
        &mut self,
        origin: nalgebra::Point3<f64>,
        direction: nalgebra::Vector3<f64>,
    ) -> Result<String, WriteError> {
        let scale = self.options.length_unit.mm_per_unit();
        let ox = real(origin.x / scale)?;
        let oy = real(origin.y / scale)?;
        let oz = real(origin.z / scale)?;
        let dx = real(direction.x)?;
        let dy = real(direction.y)?;
        let dz = real(direction.z)?;
        let point = self.alloc_extra(format!("CARTESIAN_POINT('',({ox},{oy},{oz}))"));
        let direction = self.alloc_extra(format!("DIRECTION('',({dx},{dy},{dz}))"));
        Ok(format!("AXIS1_PLACEMENT('',#{point},#{direction})"))
    }

    fn axis2_body(
        &mut self,
        origin: nalgebra::Point3<f64>,
        axis: nalgebra::Vector3<f64>,
        ref_dir: nalgebra::Vector3<f64>,
    ) -> Result<String, WriteError> {
        let scale = self.options.length_unit.mm_per_unit();
        let ox = real(origin.x / scale)?;
        let oy = real(origin.y / scale)?;
        let oz = real(origin.z / scale)?;
        let ax = real(axis.x)?;
        let ay = real(axis.y)?;
        let az = real(axis.z)?;
        let rx = real(ref_dir.x)?;
        let ry = real(ref_dir.y)?;
        let rz = real(ref_dir.z)?;
        let point = self.alloc_extra(format!("CARTESIAN_POINT('',({ox},{oy},{oz}))"));
        let axis = self.alloc_extra(format!("DIRECTION('',({ax},{ay},{az}))"));
        let ref_dir = self.alloc_extra(format!("DIRECTION('',({rx},{ry},{rz}))"));
        Ok(format!(
            "AXIS2_PLACEMENT_3D('',#{point},#{axis},#{ref_dir})"
        ))
    }

    fn operand_ref(&mut self, operand: u64) -> String {
        let in_model = self
            .file
            .csg_primitives
            .iter()
            .any(|primitive| primitive.id == operand)
            || self
                .file
                .boolean_results
                .iter()
                .any(|result| result.id == operand);
        if !in_model {
            self.references.insert(operand);
        }
        format!("#{operand}")
    }

    fn string_opt(&self, value: Option<&str>) -> String {
        match value {
            Some(value) => format!("'{}'", escape_text(value)),
            None => "$".into(),
        }
    }

    fn ensure_units(&mut self) -> Result<WriterUnits, WriteError> {
        if let Some(units) = self.units {
            return Ok(units);
        }
        let unit = self.options.length_unit;
        let units = add_writer_units(unit, 1e-6, |text| self.alloc_extra(text))?;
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

    fn add_record(&mut self, id: u64, body: String) -> Result<(), WriteError> {
        if id == 0 {
            return Err(WriteError::Invalid("CSG entity id must be nonzero"));
        }
        if self.rows.contains_key(&id) {
            return Err(WriteError::Invalid("duplicate CSG entity id"));
        }
        self.rows.insert(id, body);
        Ok(())
    }

    fn alloc_extra(&mut self, body: String) -> u64 {
        let id = self.next_extra;
        self.next_extra += 1;
        self.rows.insert(id, body);
        id
    }

    fn finish(mut self) -> Result<String, WriteError> {
        let mut max_id = self.rows.keys().next_back().copied().unwrap_or(0);
        for &id in self.references.iter().chain(self.external.keys()) {
            max_id = max_id.max(id);
        }
        self.next_extra = max_id + 1;
        let references: Vec<u64> = self.references.iter().copied().collect();
        for id in references {
            if self.rows.contains_key(&id) {
                continue;
            }
            if let Some(text) = self.external.get(&id) {
                self.rows
                    .insert(id, text.trim().trim_end_matches(';').to_string());
                continue;
            }
            self.rows.insert(id, "REPRESENTATION_ITEM('')".into());
        }
        self.ensure_context()?;
        let mut out = String::new();
        write_file_header(&mut out, self.options, "ocad CSG export");
        for (id, body) in &self.rows {
            let _ = writeln!(out, "#{id}={body};");
        }
        write_file_footer(&mut out);
        Ok(out)
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;

    const FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=( PLANE_ANGLE_UNIT() NAMED_UNIT(*) SI_UNIT($,.RADIAN.) );\n\
#3=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1,#2)) REPRESENTATION_CONTEXT('C','3D') );\n\
#10=CARTESIAN_POINT('',(1.,2.,3.));\n\
#11=DIRECTION('',(0.,0.,1.));\n\
#12=AXIS1_PLACEMENT('',#10,#11);\n\
#13=RIGHT_CIRCULAR_CYLINDER('cyl',#12,2.,1.);\n\
#14=CARTESIAN_POINT('',(0.,0.,0.));\n\
#15=DIRECTION('',(1.,0.,0.));\n\
#16=AXIS1_PLACEMENT('',#14,#15);\n\
#17=RIGHT_CIRCULAR_CONE('cone',#16,1.,0.5,0.6);\n\
#18=BOOLEAN_RESULT('join',.UNION.,#13,#17);\n\
#19=BOOLEAN_RESULT('cut',.DIFFERENCE.,#18,#13);\n\
#20=RIGHT_CIRCULAR_CYLINDER('shared',#12,3.,0.25);\n\
#21=CARTESIAN_POINT('',(2.,3.,4.));\n\
#22=DIRECTION('',(0.,0.,1.));\n\
#23=DIRECTION('',(1.,0.,0.));\n\
#24=AXIS2_PLACEMENT_3D('',#21,#22,#23);\n\
#25=BLOCK('block',#24,2.,3.,4.);\n\
#26=RIGHT_ANGULAR_WEDGE('wedge',#24,4.,3.,2.,1.);\n\
#27=CARTESIAN_POINT('',(5.,6.,7.));\n\
#28=SPHERE('ball',2.5,#27);\n\
#29=AXIS1_PLACEMENT('',#14,#22);\n\
#30=TORUS('ring',#29,4.,1.);\n\
#31=CARTESIAN_POINT('',(0.,0.,0.));\n\
#32=PLANE('',#33);\n\
#33=AXIS2_PLACEMENT_3D('',#31,#22,#23);\n\
#34=HALF_SPACE_SOLID('hs',#32,.T.);\n\
#35=BOX_DOMAIN(#14,2.,3.,4.);\n\
#36=BOXED_HALF_SPACE('boxed',#32,.F.,#35);\n\
#60=RECTANGULAR_PYRAMID('pyr',#24,2.,3.,6.);\n\
#61=CARTESIAN_POINT('',(0.,0.,0.));\n\
#62=CARTESIAN_POINT('',(1.,0.,0.));\n\
#63=CARTESIAN_POINT('',(0.,1.,0.));\n\
#64=CARTESIAN_POINT('',(0.,0.,1.));\n\
#65=TETRAHEDRON('tet',(#61,#62,#63,#64));\n\
#70=CARTESIAN_POINT('',(0.,0.,0.));\n\
#71=CARTESIAN_POINT('',(2.,0.,0.));\n\
#72=CARTESIAN_POINT('',(2.,3.,0.));\n\
#73=CARTESIAN_POINT('',(0.,3.,0.));\n\
#74=CARTESIAN_POINT('',(0.,0.,4.));\n\
#75=CARTESIAN_POINT('',(2.,0.,4.));\n\
#76=CARTESIAN_POINT('',(2.,3.,4.));\n\
#77=CARTESIAN_POINT('',(0.,3.,4.));\n\
#78=CONVEX_HEXAHEDRON('hex',(#70,#71,#72,#73,#74,#75,#76,#77));\n\
#80=ELLIPSOID('ell',#24,3.,4.,5.);\n\
#82=ECCENTRIC_CONE('ecc',#24,3.,4.,5.,1.,2.,0.5);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    fn close(a: f64, b: f64) {
        assert!((a - b).abs() <= 1e-7 * a.abs().max(1.0), "{a} vs {b}");
    }

    fn points_close(a: &[nalgebra::Point3<f64>], b: &[nalgebra::Point3<f64>]) {
        assert_eq!(a.len(), b.len());
        for (pa, pb) in a.iter().zip(b) {
            close(pa.x, pb.x);
            close(pa.y, pb.y);
            close(pa.z, pb.z);
        }
    }

    fn assert_primitives_close(original: &MappedFile, converted: &MappedFile) {
        assert_eq!(
            original.csg_primitives.len(),
            converted.csg_primitives.len()
        );
        for (a, b) in original
            .csg_primitives
            .iter()
            .zip(&converted.csg_primitives)
        {
            assert_eq!(a.id, b.id);
            assert_eq!(a.name, b.name);
            assert_eq!(a.kind(), b.kind());
            assert_eq!(a.placement, b.placement);
            match (&a.shape, &b.shape) {
                (
                    CsgPrimitiveShape::RightCircularCylinder {
                        height_mm: ah,
                        radius_mm: ar,
                    },
                    CsgPrimitiveShape::RightCircularCylinder {
                        height_mm: bh,
                        radius_mm: br,
                    },
                ) => {
                    close(*ah, *bh);
                    close(*ar, *br);
                }
                (
                    CsgPrimitiveShape::RightCircularCone {
                        height_mm: ah,
                        radius_mm: ar,
                        semi_angle_rad: aa,
                    },
                    CsgPrimitiveShape::RightCircularCone {
                        height_mm: bh,
                        radius_mm: br,
                        semi_angle_rad: ba,
                    },
                ) => {
                    close(*ah, *bh);
                    close(*ar, *br);
                    assert!((aa - ba).abs() <= 1e-6);
                }
                (
                    CsgPrimitiveShape::Sphere { radius_mm: ar },
                    CsgPrimitiveShape::Sphere { radius_mm: br },
                ) => close(*ar, *br),
                (
                    CsgPrimitiveShape::Block {
                        x_mm: ax,
                        y_mm: ay,
                        z_mm: az,
                    },
                    CsgPrimitiveShape::Block {
                        x_mm: bx,
                        y_mm: by,
                        z_mm: bz,
                    },
                ) => {
                    close(*ax, *bx);
                    close(*ay, *by);
                    close(*az, *bz);
                }
                (
                    CsgPrimitiveShape::RightAngularWedge {
                        x_mm: ax,
                        y_mm: ay,
                        z_mm: az,
                        ltx_mm: al,
                    },
                    CsgPrimitiveShape::RightAngularWedge {
                        x_mm: bx,
                        y_mm: by,
                        z_mm: bz,
                        ltx_mm: bl,
                    },
                ) => {
                    close(*ax, *bx);
                    close(*ay, *by);
                    close(*az, *bz);
                    close(*al, *bl);
                }
                (
                    CsgPrimitiveShape::Torus {
                        major_radius_mm: amaj,
                        minor_radius_mm: amin,
                    },
                    CsgPrimitiveShape::Torus {
                        major_radius_mm: bmaj,
                        minor_radius_mm: bmin,
                    },
                ) => {
                    close(*amaj, *bmaj);
                    close(*amin, *bmin);
                }
                (
                    CsgPrimitiveShape::RectangularPyramid {
                        x_mm: ax,
                        y_mm: ay,
                        height_mm: ah,
                    },
                    CsgPrimitiveShape::RectangularPyramid {
                        x_mm: bx,
                        y_mm: by,
                        height_mm: bh,
                    },
                ) => {
                    close(*ax, *bx);
                    close(*ay, *by);
                    close(*ah, *bh);
                }
                (
                    CsgPrimitiveShape::Tetrahedron { points_mm: ap },
                    CsgPrimitiveShape::Tetrahedron { points_mm: bp },
                )
                | (
                    CsgPrimitiveShape::ConvexHexahedron { points_mm: ap },
                    CsgPrimitiveShape::ConvexHexahedron { points_mm: bp },
                ) => points_close(ap, bp),
                (
                    CsgPrimitiveShape::Ellipsoid {
                        semi_axis_1_mm: a1,
                        semi_axis_2_mm: a2,
                        semi_axis_3_mm: a3,
                    },
                    CsgPrimitiveShape::Ellipsoid {
                        semi_axis_1_mm: b1,
                        semi_axis_2_mm: b2,
                        semi_axis_3_mm: b3,
                    },
                ) => {
                    close(*a1, *b1);
                    close(*a2, *b2);
                    close(*a3, *b3);
                }
                (
                    CsgPrimitiveShape::EccentricCone {
                        semi_axis_1_mm: a1,
                        semi_axis_2_mm: a2,
                        height_mm: ah,
                        x_offset_mm: axo,
                        y_offset_mm: ayo,
                        ratio: ar,
                    },
                    CsgPrimitiveShape::EccentricCone {
                        semi_axis_1_mm: b1,
                        semi_axis_2_mm: b2,
                        height_mm: bh,
                        x_offset_mm: bxo,
                        y_offset_mm: byo,
                        ratio: br,
                    },
                ) => {
                    close(*a1, *b1);
                    close(*a2, *b2);
                    close(*ah, *bh);
                    close(*axo, *bxo);
                    close(*ayo, *byo);
                    close(*ar, *br);
                }
                (
                    CsgPrimitiveShape::HalfSpace {
                        agreement_flag: aflag,
                        enclosure: ae,
                    },
                    CsgPrimitiveShape::HalfSpace {
                        agreement_flag: bflag,
                        enclosure: be,
                    },
                ) => {
                    assert_eq!(aflag, bflag);
                    match (ae, be) {
                        (None, None) => {}
                        (Some(ae), Some(be)) => {
                            assert_eq!(ae.id, be.id);
                            assert_eq!(ae.corner, be.corner);
                            close(ae.x_mm, be.x_mm);
                            close(ae.y_mm, be.y_mm);
                            close(ae.z_mm, be.z_mm);
                        }
                        (x, y) => panic!("enclosure mismatch: {x:?} vs {y:?}"),
                    }
                }
                (x, y) => panic!("shape mismatch: {x:?} vs {y:?}"),
            }
        }
        for (a, b) in original
            .csg_primitives
            .iter()
            .zip(&converted.csg_primitives)
        {
            match (&a.placement, &b.placement) {
                (CsgPrimitivePlacement::Axis1(ai), CsgPrimitivePlacement::Axis1(bi)) => {
                    let fa = original.model.axis1(*ai).unwrap();
                    let fb = converted.model.axis1(*bi).unwrap();
                    assert!((fa.origin - fb.origin).norm() <= 1e-6);
                    assert!((fa.dir - fb.dir).norm() <= 1e-9);
                }
                (CsgPrimitivePlacement::Axis2(ai), CsgPrimitivePlacement::Axis2(bi)) => {
                    let fa = original.model.frame(*ai).unwrap();
                    let fb = converted.model.frame(*bi).unwrap();
                    assert!((fa.origin - fb.origin).norm() <= 1e-6);
                    assert!((fa.x - fb.x).norm() <= 1e-9);
                    assert!((fa.z - fb.z).norm() <= 1e-9);
                }
                (CsgPrimitivePlacement::Point(ai), CsgPrimitivePlacement::Point(bi)) => {
                    let pa = original.model.point(*ai).unwrap();
                    let pb = converted.model.point(*bi).unwrap();
                    let (MappedPoint::P3(pa), MappedPoint::P3(pb)) = (pa, pb) else {
                        panic!("sphere centre should be 3D");
                    };
                    assert!((pa - pb).norm() <= 1e-6);
                }
                (CsgPrimitivePlacement::Surface(ai), CsgPrimitivePlacement::Surface(bi)) => {
                    let Some(MappedSurface::Plane(pa)) = original.model.surface(*ai) else {
                        panic!("half-space base should be a plane");
                    };
                    let Some(MappedSurface::Plane(pb)) = converted.model.surface(*bi) else {
                        panic!("half-space base should be a plane");
                    };
                    assert!((pa.origin() - pb.origin()).norm() <= 1e-6);
                    assert!((pa.normal() - pb.normal()).norm() <= 1e-9);
                }
                (CsgPrimitivePlacement::World, CsgPrimitivePlacement::World) => {}
                (x, y) => panic!("placement mismatch: {x:?} vs {y:?}"),
            }
        }
        assert_eq!(original.boolean_results, converted.boolean_results);
    }

    #[test]
    fn csg_round_trip_preserves_records_positions_and_units() {
        let file = parse_text(FIXTURE);
        let written = write_csg_step(&file, &StepWriteOptions::default()).unwrap();
        assert_eq!(written.matches("AXIS1_PLACEMENT").count(), 3);
        assert_eq!(written.matches("AXIS2_PLACEMENT_3D").count(), 2);
        assert_eq!(written.matches("RIGHT_CIRCULAR_CYLINDER").count(), 2);
        assert!(written.contains("SPHERE('ball',2.5,"));
        assert!(written.contains("BLOCK('block',"));
        assert!(written.contains("RIGHT_ANGULAR_WEDGE('wedge',"));
        assert!(written.contains("TORUS('ring',"));
        assert!(written.contains("HALF_SPACE_SOLID('hs',"));
        assert!(written.contains("BOXED_HALF_SPACE('boxed',"));
        assert!(written.contains("RECTANGULAR_PYRAMID('pyr',"));
        assert!(written.contains("TETRAHEDRON('tet',"));
        assert!(written.contains("CONVEX_HEXAHEDRON('hex',"));
        assert!(written.contains("ELLIPSOID('ell',"));
        assert!(written.contains("ECCENTRIC_CONE('ecc',"));
        assert_eq!(written.matches("PLANE('',").count(), 1);
        assert_eq!(written.matches("BOX_DOMAIN(").count(), 1);
        let back = parse_text(&written);
        assert_primitives_close(&file, &back);

        let options = StepWriteOptions {
            length_unit: crate::write::StepLengthUnit::Inch,
            ..StepWriteOptions::default()
        };
        let written = write_csg_step(&file, &options).unwrap();
        assert!(written.contains("CONVERSION_BASED_UNIT('INCH'"));
        let back = parse_text(&written);
        assert_primitives_close(&file, &back);
    }

    #[test]
    fn csg_writer_uses_external_operands_and_rejects_empty_models() {
        let mut file = parse_text(FIXTURE);
        file.boolean_results.push(crate::geom::BooleanResultRecord {
            id: 40,
            name: Some("external".into()),
            operator: BooleanOperator::Intersection,
            first_operand: 13,
            second_operand: 50,
        });
        let mut external = BTreeMap::new();
        external.insert(50, "MANIFOLD_SOLID_BREP('ext',#51)".to_string());
        let written =
            write_csg_step_with_external(&file, &StepWriteOptions::default(), &external).unwrap();
        assert!(written.contains("#50=MANIFOLD_SOLID_BREP('ext',#51);"));
        let back = parse_text(&written);
        assert_primitives_close(&file, &back);
        assert_eq!(back.boolean_results.len(), 3);
        assert_eq!(back.boolean_results[2].second_operand, 50);

        let empty = crate::geom::MappedFile::default();
        assert!(matches!(
            write_csg_step(&empty, &StepWriteOptions::default()),
            Err(WriteError::Invalid(_))
        ));
    }
}
