//! Lossless Part 21 document writer over the mapper's raw entity table.
//!
//! The structured writers (`write_step`, `write_pmi_step`, ...) emit a
//! model they understand and regenerate helper entities. This module writes
//! the complete preserved DATA section instead: every entity id, keyword,
//! complex-instance group split and parameter tree survives a read/write
//! cycle, including records no structured extractor consumes.

use std::fmt::Write as _;

use crate::geom::MappedFile;
use crate::parser::Param;
use crate::write::{
    StepWriteOptions, WriteError, escape_text, real, validate_write_options, write_file_footer,
    write_file_header,
};

/// Writes a preserved STEP document: the header records from the file when
/// present (otherwise a canonical header from `options`) and every raw DATA
/// entity in id order, keeping ids, group boundaries and unknown keywords.
pub fn write_document(file: &MappedFile, options: &StepWriteOptions) -> Result<String, WriteError> {
    validate_write_options(options)?;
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
    let bodies = raw_entity_bodies(file)?;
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
