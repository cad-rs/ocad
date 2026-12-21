//! Lossless Part 21 document writer over the mapper's raw entity table.
//!
//! The structured writers (`write_step`, `write_pmi_step`, ...) emit a
//! model they understand and regenerate helper entities. This module writes
//! the complete preserved DATA section instead: every entity id, keyword,
//! complex-instance group split and parameter tree survives a read/write
//! cycle, including records no structured extractor consumes.

use std::collections::BTreeMap;
use std::fmt::Write as _;

use crate::geom::MappedFile;
use crate::parser::Param;
use crate::write::{
    StepWriteOptions, WriteError, escape_text, real, validate_write_options, write_file_footer,
    write_file_header,
};

/// Structured semantic domains that can be re-emitted inside a preserved
/// source document without replacing unrelated records.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DocumentDomain {
    /// PMI and GD&T records.
    Pmi,
    /// Annotation and drawing presentation records.
    Annotation,
    /// AP242 feature and construction-history records.
    Feature,
    /// Finite-element analysis records.
    Fea,
    /// Kinematics schema records.
    Kinematics,
    /// Representation mapping records.
    Mapping,
}

/// Writes a preserved STEP document: the header records from the file when
/// present (otherwise a canonical header from `options`) and every raw DATA
/// entity in id order, keeping ids, group boundaries and unknown keywords.
pub fn write_document(file: &MappedFile, options: &StepWriteOptions) -> Result<String, WriteError> {
    validate_write_options(options)?;
    let bodies = raw_entity_bodies(file)?;
    write_document_bodies(file, &bodies, options)
}

/// Writes the preserved document with entity overrides keyed by STEP id.
/// Override bodies use the writers' external convention (`KEYWORD(...)`,
/// without `#id=` or `;`); untouched raw records keep their original text.
pub fn write_document_with_entities(
    file: &MappedFile,
    overrides: &BTreeMap<u64, String>,
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    validate_write_options(options)?;
    let mut bodies = raw_entity_bodies(file)?;
    for (id, body) in overrides {
        if *id == 0 {
            return Err(WriteError::Invalid("override entity id must be nonzero"));
        }
        if body.contains(['\0', '\n', '\r']) {
            return Err(WriteError::Invalid(
                "override entity body contains NUL or line break",
            ));
        }
        let normalized = body.trim().trim_end_matches(';').to_string();
        if normalized.is_empty() {
            return Err(WriteError::Invalid("override entity body is empty"));
        }
        bodies.insert(*id, normalized);
    }
    write_document_bodies(file, &bodies, options)
}

/// Rewrites one structured semantic domain in place inside the preserved
/// source document, preserving the header, geometry and every other entity.
pub fn write_document_with_domain(
    file: &MappedFile,
    domain: DocumentDomain,
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    write_document_with_domains(file, &[domain], options)
}

/// Rewrites several structured semantic domains in place inside the preserved
/// source document. Domain writers keep source entity ids and receive the raw
/// source table as their external map, so references to geometry and other
/// domains resolve to the preserved records instead of synthesized placeholders.
pub fn write_document_with_domains(
    file: &MappedFile,
    domains: &[DocumentDomain],
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    validate_write_options(options)?;
    if domains.is_empty() {
        return write_document(file, options);
    }
    let mut external = raw_entity_bodies(file)?;
    let mut overrides = BTreeMap::new();
    let mut seen = Vec::new();
    for &domain in domains {
        if seen.contains(&domain) {
            continue;
        }
        seen.push(domain);
        let rows = domain_entities(file, domain, options, &external)?;
        for (id, body) in rows {
            if let Some(previous) = overrides.get(&id) {
                if previous != &body {
                    return Err(WriteError::Invalid(
                        "conflicting entity ids across semantic domains",
                    ));
                }
            } else {
                external.insert(id, body.clone());
                overrides.insert(id, body);
            }
        }
    }
    write_document_with_entities(file, &overrides, options)
}

fn domain_entities(
    file: &MappedFile,
    domain: DocumentDomain,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<BTreeMap<u64, String>, WriteError> {
    match domain {
        DocumentDomain::Pmi => {
            crate::pmi_write::pmi_entities_with_external(&file.pmi, options, external)
        }
        DocumentDomain::Annotation => crate::annotation_write::annotation_entities_with_external(
            &file.annotations,
            options,
            external,
        ),
        DocumentDomain::Feature => {
            crate::feature_write::feature_entities_with_external(&file.features, options, external)
        }
        DocumentDomain::Fea => {
            crate::fea_write::fea_entities_with_external(&file.fea, options, external)
        }
        DocumentDomain::Kinematics => crate::kinematics_write::kinematics_entities_with_external(
            &file.kinematics,
            options,
            external,
        ),
        DocumentDomain::Mapping => {
            crate::mapping_write::mapping_entities_with_external(&file.mappings, options, external)
        }
    }
}

fn write_document_bodies(
    file: &MappedFile,
    bodies: &BTreeMap<u64, String>,
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    let mut out = String::new();
    if file.header.is_empty() {
        write_file_header(&mut out, options, "ocad step document");
    } else {
        out.push_str("ISO-10303-21;\nHEADER;\n");
        for (keyword, params) in &file.header {
            write_keyword(&mut out, keyword);
            write_param_list(&mut out, params)?;
            out.push_str(";\n");
        }
        out.push_str("ENDSEC;\nDATA;\n");
    }
    for (id, body) in bodies {
        let _ = writeln!(out, "#{id}={body};");
    }
    write_file_footer(&mut out);
    Ok(out)
}

/// Serializes one raw DATA entity body (`KEYWORD(...)`, without `#id=` and
/// the trailing semicolon), ready for the semantic writers' `external` maps.
pub fn raw_entity_body(file: &MappedFile, id: u64) -> Result<Option<String>, WriteError> {
    let Some(entity) = file.entities.get(&id) else {
        return Ok(None);
    };
    let mut out = String::new();
    write_entity_body(file, entity, &mut out)?;
    Ok(Some(out))
}

/// Serializes every raw DATA entity body keyed by entity id in id order.
pub fn raw_entity_bodies(
    file: &MappedFile,
) -> Result<std::collections::BTreeMap<u64, String>, WriteError> {
    let mut out = std::collections::BTreeMap::new();
    for (id, entity) in &file.entities {
        let mut body = String::new();
        write_entity_body(file, entity, &mut body)?;
        out.insert(*id, body);
    }
    Ok(out)
}

fn write_entity_body(
    file: &MappedFile,
    entity: &crate::parser::Entity,
    out: &mut String,
) -> Result<(), WriteError> {
    if let Some(groups) = file.complex_groups.get(&entity.id) {
        out.push('(');
        for (index, (group, params)) in groups.iter().enumerate() {
            if index > 0 {
                out.push(' ');
            }
            write_keyword(out, group);
            write_param_list(out, params)?;
        }
        out.push(')');
    } else {
        write_keyword(out, &entity.keyword);
        write_param_list(out, &entity.params)?;
    }
    Ok(())
}

fn write_keyword(out: &mut String, keyword: &str) {
    out.push_str(&keyword.to_ascii_uppercase());
}

fn write_param_list(out: &mut String, params: &[Param]) -> Result<(), WriteError> {
    out.push('(');
    for (index, param) in params.iter().enumerate() {
        if index > 0 {
            out.push(',');
        }
        write_param(out, param)?;
    }
    out.push(')');
    Ok(())
}

fn write_param(out: &mut String, param: &Param) -> Result<(), WriteError> {
    match param {
        Param::Reference(id) => {
            let _ = write!(out, "#{id}");
        }
        Param::Int(value) => {
            let _ = write!(out, "{value}");
        }
        Param::Real(value) => out.push_str(&real(*value)?),
        Param::Str(value) => {
            if value.contains('\0') {
                return Err(WriteError::Invalid("string contains NUL"));
            }
            out.push('\'');
            out.push_str(&escape_text(value));
            out.push('\'');
        }
        Param::Binary(value) => {
            out.push('"');
            out.push_str(value);
            out.push('"');
        }
        Param::Enumeration(token) => {
            out.push('.');
            out.push_str(&token.to_ascii_uppercase());
            out.push('.');
        }
        Param::List(items) => write_param_list(out, items)?,
        Param::Typed(keyword, inner) => {
            write_keyword(out, keyword);
            out.push('(');
            write_param(out, inner)?;
            out.push(')');
        }
        Param::Unset => out.push('$'),
        Param::Derived => out.push('*'),
    }
    Ok(())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::geom::GeometryMapper;
    use crate::parser::Driver;

    fn parse(text: &str) -> MappedFile {
        let mut driver = Driver::new();
        let mut mapper = GeometryMapper::new();
        driver.feed(text.as_bytes(), &mut mapper).unwrap();
        driver.finish(&mut mapper).unwrap();
        mapper.finalize().unwrap()
    }

    #[test]
    fn document_writer_preserves_header_complex_and_unknown_records() {
        let text = "ISO-10303-21;\n\
HEADER;\n\
FILE_DESCRIPTION(('test ''quoted'' \\\\ path'),'2;1');\n\
FILE_NAME('part.stp','2026-01-01T00:00:00',('a'),('o'),'p','s','');\n\
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\n\
ENDSEC;\n\
DATA;\n\
#1=FUTURE_RECORD('kept',.ENUM_VAL.,#2,(#3,2.5),$);\n\
#2=(GROUP_A() GROUP_B(0.5)\n\
  LENGTH_MEASURE(1.0));\n\
#3=ODD_BINARY(\"0ABC\");\n\
ENDSEC;\n\
END-ISO-10303-21;\n";
        let first = parse(text);
        assert_eq!(first.header.len(), 3);
        assert_eq!(first.entities.len(), 3);
        let written = write_document(&first, &StepWriteOptions::default()).unwrap();
        assert!(written.contains("FUTURE_RECORD('kept',.ENUM_VAL.,#2,(#3,2.5),$)"));
        let bodies = raw_entity_bodies(&first).unwrap();
        assert_eq!(
            bodies.get(&2).map(String::as_str),
            Some("(GROUP_A() GROUP_B(0.5) LENGTH_MEASURE(1.0))")
        );
        assert_eq!(
            raw_entity_body(&first, 1).unwrap().as_deref(),
            Some("FUTURE_RECORD('kept',.ENUM_VAL.,#2,(#3,2.5),$)")
        );
        assert!(raw_entity_body(&first, 99).unwrap().is_none());
        assert!(written.contains("#2=(GROUP_A() GROUP_B(0.5) LENGTH_MEASURE(1.0));"));
        let second = parse(&written);
        assert_eq!(first.header, second.header);
        assert_eq!(first.entities, second.entities);
        assert_eq!(first.complex_groups, second.complex_groups);
        let rewritten = write_document(&second, &StepWriteOptions::default()).unwrap();
        assert_eq!(written, rewritten);
    }

    const PMI_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=SHAPE_ASPECT('','',#1,.T.);\n\
#3=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#2,#1,#99);\n\
#4=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(50.),#5) REPRESENTATION_ITEM('nominal value') );\n\
#5=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#6=DIMENSIONAL_SIZE(#2,'face size');\n\
#7=SHAPE_DIMENSION_REPRESENTATION('',(#4),#8);\n\
#8=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#5)) REPRESENTATION_CONTEXT('C','3D') );\n\
#9=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#6,#7);\n\
#20=FUTURE_RECORD('kept',#2);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn document_domain_rewrite_preserves_unrelated_records_and_updates_pmi() {
        let mut file = parse(PMI_FIXTURE);
        assert_eq!(file.pmi.dimensions.len(), 1);
        file.pmi.dimensions[0].nominal_mm = Some(75.0);
        let written =
            write_document_with_domain(&file, DocumentDomain::Pmi, &StepWriteOptions::default())
                .unwrap();
        assert!(written.contains("#20=FUTURE_RECORD('kept',#2);"));
        assert!(written.contains("LENGTH_MEASURE(75.0)"));
        let back = parse(&written);
        assert_eq!(back.pmi.dimensions.len(), 1);
        assert_eq!(back.pmi.dimensions[0].nominal_mm, Some(75.0));
        assert_eq!(back.header, file.header);
        assert_eq!(
            back.entities.get(&20).map(|entity| entity.keyword.as_str()),
            Some("future_record")
        );
    }

    const COMBINED_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(1.,0.,0.));\n\
#3=AXIS2_PLACEMENT_2D('',#1,#2);\n\
#4=PRESENTATION_STYLE_ASSIGNMENT(());\n\
#5=TEXT_LITERAL('t','TXT',#3,'left',.RIGHT.,#6);\n\
#6=DRAUGHTING_PRE_DEFINED_TEXT_FONT('ISO');\n\
#10=( ANNOTATION_OCCURRENCE() ANNOTATION_TEXT_OCCURRENCE() DRAUGHTING_ANNOTATION_OCCURRENCE() REPRESENTATION_ITEM('note') STYLED_ITEM((#4),#5) );\n\
#99=FUTURE_RECORD('kept',#10);\n\
#101=CARTESIAN_POINT('',(0.,0.,0.));\n\
#102=SHAPE_ASPECT('','',#101,.T.);\n\
#103=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#102,#101,#99);\n\
#104=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(50.),#105) REPRESENTATION_ITEM('nominal value') );\n\
#105=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#106=DIMENSIONAL_SIZE(#102,'face size');\n\
#107=SHAPE_DIMENSION_REPRESENTATION('',(#104),#108);\n\
#108=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#105)) REPRESENTATION_CONTEXT('C','3D') );\n\
#109=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#106,#107);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn document_multi_domain_rewrite_merges_pmi_and_annotation_rows() {
        let mut file = parse(COMBINED_FIXTURE);
        assert_eq!(file.pmi.dimensions.len(), 1);
        assert!(!file.annotations.texts.is_empty());
        file.pmi.dimensions[0].nominal_mm = Some(64.0);
        file.annotations.texts[0].literal = "UPDATED".to_string();
        let written = write_document_with_domains(
            &file,
            &[DocumentDomain::Pmi, DocumentDomain::Annotation],
            &StepWriteOptions::default(),
        )
        .unwrap();
        assert!(written.contains("#99=FUTURE_RECORD('kept',#10);"));
        assert!(written.contains("LENGTH_MEASURE(64.0)"));
        assert!(written.contains("UPDATED"));
        let back = parse(&written);
        assert_eq!(back.pmi.dimensions[0].nominal_mm, Some(64.0));
        assert_eq!(back.annotations.texts[0].literal, "UPDATED");
        assert_eq!(back.pmi, file.pmi);
        assert_eq!(back.annotations, file.annotations);
        assert!(back.entities.contains_key(&99));
    }

    const MAPPING_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=CARTESIAN_POINT('',(10.,0.,0.));\n\
#6=AXIS2_PLACEMENT_3D('',#5,#2,#3);\n\
#7=SHAPE_REPRESENTATION('src',(),$);\n\
#8=REPRESENTATION_MAP(#4,#7);\n\
#9=MAPPED_ITEM('placed',#8,#6);\n\
#99=FUTURE_RECORD('kept',#9);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn document_mapping_rewrite_updates_rows_and_preserves_geometry() {
        let mut file = parse(MAPPING_FIXTURE);
        assert_eq!(file.mappings.mapped_items.len(), 1);
        file.mappings.mapped_items[0].name = Some("moved".to_string());
        let written = write_document_with_domain(
            &file,
            DocumentDomain::Mapping,
            &StepWriteOptions::default(),
        )
        .unwrap();
        assert!(written.contains("MAPPED_ITEM('moved',#8,#6);"));
        assert!(written.contains("#99=FUTURE_RECORD('kept',#9);"));
        let back = parse(&written);
        assert_eq!(back.mappings.mapped_items[0].name.as_deref(), Some("moved"));
        assert!(back.entities.len() >= file.entities.len());
        assert!(back.entities.contains_key(&99));
    }

    #[test]
    fn document_writer_uses_canonical_header_when_none_was_kept() {
        let mut file = MappedFile::default();
        file.entities.insert(
            7,
            crate::parser::Entity {
                id: 7,
                keyword: "cartesian_point".into(),
                params: vec![
                    Param::Str(String::new()),
                    Param::List(vec![Param::Real(1.0), Param::Real(2.0), Param::Real(3.0)]),
                ],
            },
        );
        let options = StepWriteOptions::default();
        let text = write_document(&file, &options).unwrap();
        assert!(text.contains("FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));"));
        assert!(text.contains("#7=CARTESIAN_POINT('',(1.0,2.0,3.0));"));
    }
}
