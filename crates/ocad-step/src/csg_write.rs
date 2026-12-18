//! ISO 10303-21 writer for CSG primitive and boolean-result records.
//!
//! The writer keeps every primitive and boolean-result entity id from the
//! mapped file and rebuilds each primitive's `AXIS1_PLACEMENT` from the
//! resolved axis frame at its original id. Boolean operands that are not CSG
//! records in the file are emitted as minimal placeholders unless the caller
//! supplies their entity text through [`write_csg_step_with_external`].

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

use crate::geom::{BooleanOperator, CsgPrimitiveKind, MappedFile};
use crate::write::{
    StepWriteOptions, WriteError, WriterUnits, add_writer_units, escape_text, real,
    validate_write_options, write_file_footer, write_file_header,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum CsgRefRole {
    Position,
    Operand,
}

struct CsgWriter<'a> {
    options: &'a StepWriteOptions,
    external: &'a BTreeMap<u64, String>,
    file: &'a MappedFile,
    rows: BTreeMap<u64, String>,
    roles: BTreeMap<u64, CsgRefRole>,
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
/// bodies (`KEYWORD(...)`, without `#id=` and `;`) for referenced positions
/// and boolean operands outside the CSG records.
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
        roles: BTreeMap::new(),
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
        if primitive.id == 0 || primitive.position == 0 {
            return Err(WriteError::Invalid("CSG entity id must be nonzero"));
        }
        if !ids.insert(primitive.id) {
            return Err(WriteError::Invalid("duplicate CSG entity id"));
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
        max = max.max(primitive.id).max(primitive.position);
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
            let position = self.position_ref(primitive.position)?;
            let name = self.string_opt(primitive.name.as_deref());
            let height = real(primitive.height_mm / scale)?;
            let radius = real(primitive.radius_mm / scale)?;
            let body = match primitive.kind {
                CsgPrimitiveKind::RightCircularCylinder => {
                    format!("RIGHT_CIRCULAR_CYLINDER({name},{position},{height},{radius})")
                }
                CsgPrimitiveKind::RightCircularCone => {
                    let Some(semi_angle) = primitive.semi_angle_rad else {
                        return Err(WriteError::Invalid("cone primitive missing semi-angle"));
                    };
                    let angle = real(semi_angle)?;
                    format!("RIGHT_CIRCULAR_CONE({name},{position},{height},{radius},{angle})")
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

    fn position_ref(&mut self, position: u64) -> Result<String, WriteError> {
        if self.rows.contains_key(&position) {
            return Ok(format!("#{position}"));
        }
        if self.external.contains_key(&position) {
            self.roles.insert(position, CsgRefRole::Position);
            return Ok(format!("#{position}"));
        }
        let Some(frame) = self.file.model.axis1(position).copied() else {
            self.roles.insert(position, CsgRefRole::Position);
            return Ok(format!("#{position}"));
        };
        let scale = self.options.length_unit.mm_per_unit();
        let ox = real(frame.origin.x / scale)?;
        let oy = real(frame.origin.y / scale)?;
        let oz = real(frame.origin.z / scale)?;
        let dx = real(frame.dir.x)?;
        let dy = real(frame.dir.y)?;
        let dz = real(frame.dir.z)?;
        let point = self.alloc_extra(format!("CARTESIAN_POINT('',({ox},{oy},{oz}))"));
        let direction = self.alloc_extra(format!("DIRECTION('',({dx},{dy},{dz}))"));
        let body = format!("AXIS1_PLACEMENT('',#{point},#{direction})");
        self.add_record(position, body)?;
        Ok(format!("#{position}"))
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
            self.roles.insert(operand, CsgRefRole::Operand);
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
        for &id in self.roles.keys().chain(self.external.keys()) {
            max_id = max_id.max(id);
        }
        self.next_extra = max_id + 1;
        let roles: Vec<(u64, CsgRefRole)> =
            self.roles.iter().map(|(&id, &role)| (id, role)).collect();
        for (id, _) in roles {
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
ENDSEC;\nEND-ISO-10303-21;\n";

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
            assert_eq!(a.kind, b.kind);
            assert_eq!(a.position, b.position);
            assert!((a.height_mm - b.height_mm).abs() <= 1e-7 * a.height_mm.abs().max(1.0));
            assert!((a.radius_mm - b.radius_mm).abs() <= 1e-7 * a.radius_mm.abs().max(1.0));
            match (a.semi_angle_rad, b.semi_angle_rad) {
                (None, None) => {}
                (Some(x), Some(y)) => assert!((x - y).abs() <= 1e-6),
                (x, y) => panic!("semi-angle mismatch: {x:?} vs {y:?}"),
            }
            let fa = original.model.axis1(a.position).unwrap();
            let fb = converted.model.axis1(b.position).unwrap();
            assert!((fa.origin - fb.origin).norm() <= 1e-6);
            assert!((fa.dir - fb.dir).norm() <= 1e-9);
        }
        assert_eq!(original.boolean_results, converted.boolean_results);
    }

    #[test]
    fn csg_round_trip_preserves_records_positions_and_units() {
        let file = parse_text(FIXTURE);
        let written = write_csg_step(&file, &StepWriteOptions::default()).unwrap();
        assert_eq!(written.matches("AXIS1_PLACEMENT").count(), 2);
        assert_eq!(written.matches("RIGHT_CIRCULAR_CYLINDER").count(), 2);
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
            id: 30,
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
