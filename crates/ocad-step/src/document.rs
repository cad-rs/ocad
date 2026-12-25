//! Lossless Part 21 document writer over the mapper's raw entity table.
//!
//! The structured writers (`write_step`, `write_pmi_step`, ...) emit a
//! model they understand and regenerate helper entities. This module writes
//! the complete preserved DATA section instead: every entity id, keyword,
//! complex-instance group split and parameter tree survives a read/write
//! cycle, including records no structured extractor consumes.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

use crate::geom::MappedFile;
use crate::parser::Param;
use crate::write::{
    StepWriteOptions, WriteError, push_escaped_text, push_real, validate_write_options,
    write_file_footer, write_file_header,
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
    /// Geometric validation property records.
    Validation,
    /// Tessellated shape and triangulation records.
    Tessellated,
    /// CSG primitive, half-space and boolean-result records.
    Csg,
    /// Presentation style and colour records.
    Style,
    /// Named groups, assignments and group relationships.
    Groups,
}

impl DocumentDomain {
    /// Every semantic domain in canonical rewrite order.
    pub const ALL: [DocumentDomain; 11] = [
        DocumentDomain::Pmi,
        DocumentDomain::Annotation,
        DocumentDomain::Feature,
        DocumentDomain::Fea,
        DocumentDomain::Kinematics,
        DocumentDomain::Mapping,
        DocumentDomain::Validation,
        DocumentDomain::Tessellated,
        DocumentDomain::Csg,
        DocumentDomain::Style,
        DocumentDomain::Groups,
    ];

    /// Whether `file` carries at least one record in this domain.
    pub fn is_present(self, file: &MappedFile) -> bool {
        match self {
            DocumentDomain::Pmi => !crate::pmi_write::model_is_empty(&file.pmi),
            DocumentDomain::Annotation => {
                !crate::annotation_write::model_is_empty(&file.annotations)
            }
            DocumentDomain::Feature => !crate::feature_write::model_is_empty(&file.features),
            DocumentDomain::Fea => !crate::fea_write::model_is_empty(&file.fea),
            DocumentDomain::Kinematics => {
                !crate::kinematics_write::model_is_empty(&file.kinematics)
            }
            DocumentDomain::Mapping => !crate::mapping_write::model_is_empty(&file.mappings),
            DocumentDomain::Validation => {
                !crate::validation_write::model_is_empty(&file.validation)
            }
            DocumentDomain::Tessellated => {
                !crate::tessellated_write::tessellated_model_is_empty(file)
            }
            DocumentDomain::Csg => !crate::csg_write::csg_model_is_empty(file),
            DocumentDomain::Style => !crate::style_write::model_is_empty(&file.metadata),
            DocumentDomain::Groups => !crate::groups_write::model_is_empty(&file.metadata),
        }
    }
}

/// Writes a preserved STEP document: the header records from the file when
/// present (otherwise a canonical header from `options`) and every raw DATA
/// entity in id order, keeping ids, group boundaries and unknown keywords.
pub fn write_document(file: &MappedFile, options: &StepWriteOptions) -> Result<String, WriteError> {
    let mut out = String::new();
    stream_document(file, options, |chunk| {
        out.push_str(chunk);
        Ok(())
    })?;
    Ok(out)
}

/// Streams a preserved STEP document as a sequence of string chunks.
///
/// The callback receives the header, one complete `#id=KEYWORD(...);` line
/// per entity, and the footer. No full raw-body map or full output string is
/// retained by this function; callers can forward chunks to an external sink.
pub fn stream_document(
    file: &MappedFile,
    options: &StepWriteOptions,
    mut emit: impl FnMut(&str) -> Result<(), WriteError>,
) -> Result<(), WriteError> {
    validate_write_options(options)?;
    let mut header = String::new();
    write_document_header(&mut header, file, options)?;
    emit(&header)?;
    if options.deduplicate_entities {
        let mut bodies = raw_entity_bodies(file)?;
        deduplicate_bodies(&mut bodies);
        let mut line = String::new();
        for (id, body) in bodies {
            line.clear();
            let _ = writeln!(line, "#{id}={body};");
            emit(&line)?;
        }
    } else {
        let mut line = String::new();
        for (id, entity) in &file.entities {
            line.clear();
            let _ = write!(line, "#{id}=");
            write_entity_body(file, entity, &mut line)?;
            line.push_str(";\n");
            emit(&line)?;
        }
    }
    emit("ENDSEC;\nEND-ISO-10303-21;\n")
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
    if options.deduplicate_entities {
        deduplicate_bodies(&mut bodies);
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
/// Unreferenced raw rows connected to a rewritten domain are pruned, and a
/// source representation context keeps its units: the writers emit values in
/// the source length unit instead of adding a competing context.
pub fn write_document_with_domains(
    file: &MappedFile,
    domains: &[DocumentDomain],
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    validate_write_options(options)?;
    if domains.is_empty() {
        return write_document(file, options);
    }
    let raw = raw_entity_bodies(file)?;
    let source_has_context = file.entities.values().any(|entity| {
        entity.keyword.split('&').any(|group| {
            group == "geometric_representation_context" || group == "representation_context"
        })
    });
    let mut domain_options = options.clone();
    if source_has_context {
        apply_source_length_unit(&mut domain_options, file.units.length_to_mm);
    }
    let mut external = raw.clone();
    let mut overrides = BTreeMap::new();
    let mut generated_keywords = BTreeSet::new();
    let mut seen = Vec::new();
    for &domain in domains {
        if seen.contains(&domain) {
            continue;
        }
        seen.push(domain);
        let mut rows = domain_entities(file, domain, &domain_options, &external)?;
        if source_has_context {
            filter_synthetic_context(&mut rows)?;
        }
        for (id, body) in rows {
            let mut row_keywords = BTreeSet::new();
            body_keyword_groups(&body, &mut row_keywords)?;
            generated_keywords.extend(row_keywords);
            if let Some(previous) = overrides.get(&id) {
                if previous != &body {
                    let complex_source = file
                        .entities
                        .get(&id)
                        .is_some_and(|entity| entity.keyword.contains('&'));
                    if complex_source && let Some(raw_body) = raw.get(&id) {
                        external.insert(id, raw_body.clone());
                        overrides.insert(id, raw_body.clone());
                        continue;
                    }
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
    let stale = stale_domain_rows(file, &raw, &overrides, &generated_keywords)?;
    let mut bodies = raw;
    for id in stale {
        bodies.remove(&id);
    }
    for (id, body) in &overrides {
        bodies.insert(*id, body.clone());
    }
    write_document_bodies(file, &bodies, options)
}

pub(crate) fn apply_source_length_unit(options: &mut StepWriteOptions, mm_per_unit: f64) {
    if !mm_per_unit.is_finite() || mm_per_unit <= 0.0 {
        return;
    }
    if let Some(unit) = source_length_unit(mm_per_unit) {
        options.length_unit = unit;
        options.custom_length_scale_mm = None;
    } else {
        options.length_unit = crate::write::StepLengthUnit::Millimetre;
        options.custom_length_scale_mm = Some(mm_per_unit);
    }
}

pub(crate) fn source_length_unit(mm_per_unit: f64) -> Option<crate::write::StepLengthUnit> {
    use crate::write::StepLengthUnit;
    [
        StepLengthUnit::Millimetre,
        StepLengthUnit::Centimetre,
        StepLengthUnit::Metre,
        StepLengthUnit::Inch,
        StepLengthUnit::Foot,
    ]
    .into_iter()
    .find(|unit| {
        let factor = unit.mm_per_unit();
        (mm_per_unit - factor).abs() <= 1e-9 * factor.max(1.0)
    })
}

fn filter_synthetic_context(rows: &mut BTreeMap<u64, String>) -> Result<(), WriteError> {
    let mut refs: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut context_rows = Vec::new();
    for (id, body) in rows.iter() {
        let mut keywords = BTreeSet::new();
        body_keyword_groups(body, &mut keywords)?;
        if keywords.contains("geometric_representation_context")
            || keywords.contains("representation_context")
        {
            context_rows.push(*id);
        }
        let mut targets = Vec::new();
        body_references(body, &mut targets);
        refs.insert(*id, targets);
    }
    if context_rows.is_empty() {
        return Ok(());
    }
    let kept_referenced: BTreeSet<u64> = rows
        .keys()
        .filter(|id| !context_rows.contains(id))
        .flat_map(|id| refs.get(id).into_iter().flatten().copied())
        .collect();
    let mut candidates = BTreeSet::new();
    let mut queue = Vec::new();
    for id in context_rows {
        if kept_referenced.contains(&id) {
            continue;
        }
        rows.remove(&id);
        queue.push(id);
    }
    while let Some(id) = queue.pop() {
        for &target in refs.get(&id).into_iter().flatten() {
            if rows.contains_key(&target) && candidates.insert(target) {
                queue.push(target);
            }
        }
    }
    loop {
        let referenced_by_kept: BTreeSet<u64> = rows
            .keys()
            .filter(|id| !candidates.contains(id))
            .flat_map(|id| refs.get(id).into_iter().flatten().copied())
            .collect();
        let kept: Vec<u64> = candidates
            .iter()
            .copied()
            .filter(|id| referenced_by_kept.contains(id))
            .collect();
        if kept.is_empty() {
            break;
        }
        for id in kept {
            candidates.remove(&id);
        }
    }
    for id in candidates {
        rows.remove(&id);
    }
    Ok(())
}

fn stale_domain_rows(
    file: &MappedFile,
    raw: &BTreeMap<u64, String>,
    overrides: &BTreeMap<u64, String>,
    generated_keywords: &BTreeSet<String>,
) -> Result<BTreeSet<u64>, WriteError> {
    let domain_like = |id: u64| -> bool {
        file.entities.get(&id).is_some_and(|entity| {
            entity
                .keyword
                .split('&')
                .any(|group| generated_keywords.contains(group))
        })
    };
    let included = |id: u64| overrides.contains_key(&id) || domain_like(id);
    let mut adjacency: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    for (id, body) in raw {
        if !included(*id) {
            continue;
        }
        let mut refs = Vec::new();
        body_references(body, &mut refs);
        for referenced in refs {
            if raw.contains_key(&referenced) && included(referenced) {
                adjacency.entry(*id).or_default().push(referenced);
                adjacency.entry(referenced).or_default().push(*id);
            }
        }
    }
    let mut component = BTreeSet::new();
    let mut queue: Vec<u64> = raw
        .keys()
        .copied()
        .filter(|id| overrides.contains_key(id))
        .collect();
    component.extend(queue.iter().copied());
    while let Some(id) = queue.pop() {
        if let Some(neighbors) = adjacency.get(&id) {
            for &neighbor in neighbors {
                if component.insert(neighbor) {
                    queue.push(neighbor);
                }
            }
        }
    }
    let generated_bodies: BTreeSet<String> = overrides
        .values()
        .map(|body| body.trim().trim_end_matches(';').to_string())
        .collect();
    let mut candidates: BTreeSet<u64> = component
        .into_iter()
        .filter(|id| !overrides.contains_key(id) && domain_like(*id))
        .collect();
    for (id, body) in raw {
        if !overrides.contains_key(id)
            && domain_like(*id)
            && generated_bodies.contains(body.trim().trim_end_matches(';'))
        {
            candidates.insert(*id);
        }
    }
    let mut reachable = BTreeSet::new();
    let mut queue = Vec::new();
    for &id in raw.keys() {
        let is_context = file.entities.get(&id).is_some_and(|entity| {
            entity.keyword.split('&').any(|group| {
                group == "geometric_representation_context" || group == "representation_context"
            })
        });
        if (is_context || !candidates.contains(&id))
            && !overrides.contains_key(&id)
            && reachable.insert(id)
        {
            queue.push(id);
        }
    }
    for &id in overrides.keys() {
        if reachable.insert(id) {
            queue.push(id);
        }
    }
    while let Some(id) = queue.pop() {
        let Some(body) = overrides.get(&id).or_else(|| raw.get(&id)) else {
            continue;
        };
        let mut refs = Vec::new();
        body_references(body, &mut refs);
        for referenced in refs {
            if raw.contains_key(&referenced) && reachable.insert(referenced) {
                queue.push(referenced);
            }
        }
    }
    Ok(candidates
        .into_iter()
        .filter(|id| !reachable.contains(id))
        .collect())
}

/// Rewrites `#id` references in one entity body through `map`, leaving
/// string literals and unmapped ids untouched.
pub(crate) fn rewrite_references(body: &str, map: &BTreeMap<u64, u64>) -> String {
    if map.is_empty() {
        return body.to_string();
    }
    let bytes = body.as_bytes();
    let mut out = String::with_capacity(body.len());
    let mut index = 0usize;
    while index < bytes.len() {
        let byte = bytes[index];
        if byte == b'\'' {
            out.push('\'');
            index += 1;
            while index < bytes.len() {
                let inner = bytes[index];
                out.push(inner as char);
                index += 1;
                if inner == b'\'' {
                    if index < bytes.len() && bytes[index] == b'\'' {
                        out.push('\'');
                        index += 1;
                    } else {
                        break;
                    }
                }
            }
            continue;
        }
        if byte == b'#' {
            let start = index + 1;
            let mut end = start;
            while end < bytes.len() && bytes[end].is_ascii_digit() {
                end += 1;
            }
            if end > start {
                if let Ok(id) = body[start..end].parse::<u64>()
                    && let Some(mapped) = map.get(&id)
                {
                    out.push('#');
                    out.push_str(&mapped.to_string());
                } else {
                    out.push_str(&body[index..end]);
                }
                index = end;
                continue;
            }
        }
        out.push(byte as char);
        index += 1;
    }
    out
}

fn body_keyword_groups(body: &str, out: &mut BTreeSet<String>) -> Result<(), WriteError> {
    let bytes = body.as_bytes();
    let mut index = 0usize;
    while index < bytes.len() && bytes[index].is_ascii_whitespace() {
        index += 1;
    }
    if index >= bytes.len() {
        return Err(WriteError::Invalid("empty entity body"));
    }
    if bytes[index] != b'(' {
        let start = index;
        while index < bytes.len() && (bytes[index].is_ascii_alphanumeric() || bytes[index] == b'_')
        {
            index += 1;
        }
        if index == start {
            return Err(WriteError::Invalid("entity body has no keyword"));
        }
        out.insert(body[start..index].to_ascii_lowercase());
        return Ok(());
    }
    index += 1;
    loop {
        while index < bytes.len() && bytes[index].is_ascii_whitespace() {
            index += 1;
        }
        if index >= bytes.len() {
            return Err(WriteError::Invalid("unterminated complex entity body"));
        }
        if bytes[index] == b')' {
            return Ok(());
        }
        let start = index;
        while index < bytes.len() && (bytes[index].is_ascii_alphanumeric() || bytes[index] == b'_')
        {
            index += 1;
        }
        if index == start {
            return Err(WriteError::Invalid("malformed complex entity group"));
        }
        out.insert(body[start..index].to_ascii_lowercase());
        while index < bytes.len() && bytes[index].is_ascii_whitespace() {
            index += 1;
        }
        if index >= bytes.len() || bytes[index] != b'(' {
            return Err(WriteError::Invalid(
                "complex entity group has no parameters",
            ));
        }
        let mut depth = 0usize;
        let mut quote = false;
        while index < bytes.len() {
            let byte = bytes[index];
            if quote {
                if byte == b'\'' {
                    if index + 1 < bytes.len() && bytes[index + 1] == b'\'' {
                        index += 1;
                    } else {
                        quote = false;
                    }
                }
            } else if byte == b'\'' {
                quote = true;
            } else if byte == b'(' {
                depth += 1;
            } else if byte == b')' {
                depth -= 1;
                if depth == 0 {
                    index += 1;
                    break;
                }
            }
            index += 1;
        }
    }
}

pub(crate) fn body_references(body: &str, out: &mut Vec<u64>) {
    let bytes = body.as_bytes();
    let mut index = 0usize;
    let mut quote = false;
    while index < bytes.len() {
        let byte = bytes[index];
        if quote {
            if byte == b'\'' {
                if index + 1 < bytes.len() && bytes[index + 1] == b'\'' {
                    index += 1;
                } else {
                    quote = false;
                }
            }
            index += 1;
            continue;
        }
        if byte == b'\'' {
            quote = true;
            index += 1;
            continue;
        }
        if byte == b'#' {
            let start = index + 1;
            let mut end = start;
            while end < bytes.len() && bytes[end].is_ascii_digit() {
                end += 1;
            }
            if end > start
                && let Ok(id) = body[start..end].parse::<u64>()
            {
                out.push(id);
            }
            index = end;
            continue;
        }
        index += 1;
    }
}

pub(crate) fn domain_entities(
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
        DocumentDomain::Validation => crate::validation_write::validation_entities_with_external(
            &file.validation,
            options,
            external,
        ),
        DocumentDomain::Tessellated => {
            crate::tessellated_write::tessellated_entities_with_external(file, options, external)
        }
        DocumentDomain::Csg => {
            crate::csg_write::csg_entities_with_external(file, options, external)
        }
        DocumentDomain::Style => {
            crate::style_write::style_entities_with_external(&file.metadata, options, external)
        }
        DocumentDomain::Groups => {
            crate::groups_write::group_entities_with_external(&file.metadata, options, external)
        }
    }
}

pub(crate) fn write_document_bodies(
    file: &MappedFile,
    bodies: &BTreeMap<u64, String>,
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    let mut out = String::new();
    write_document_header(&mut out, file, options)?;
    for (id, body) in bodies {
        let _ = writeln!(out, "#{id}={body};");
    }
    write_file_footer(&mut out);
    Ok(out)
}

fn deduplicate_bodies(bodies: &mut BTreeMap<u64, String>) {
    loop {
        let mut representatives: BTreeMap<String, u64> = BTreeMap::new();
        let mut replacements: BTreeMap<u64, u64> = BTreeMap::new();
        for (&id, body) in bodies.iter() {
            if let Some(&representative) = representatives.get(body) {
                replacements.insert(id, representative);
            } else {
                representatives.insert(body.clone(), id);
            }
        }
        if replacements.is_empty() {
            break;
        }
        for body in bodies.values_mut() {
            *body = rewrite_references(body, &replacements);
        }
        for id in replacements.keys() {
            bodies.remove(id);
        }
    }
}

fn write_document_header(
    out: &mut String,
    file: &MappedFile,
    options: &StepWriteOptions,
) -> Result<(), WriteError> {
    if file.header.is_empty() {
        write_file_header(out, options, "ocad step document");
    } else {
        out.push_str("ISO-10303-21;\nHEADER;\n");
        for (keyword, params) in &file.header {
            write_keyword(out, keyword);
            write_param_list(out, params)?;
            out.push_str(";\n");
        }
        out.push_str("ENDSEC;\nDATA;\n");
    }
    Ok(())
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

/// Serializes the raw entities reachable from `roots` through reference
/// parameters, including the roots themselves when present.
pub(crate) fn raw_entity_closure(
    file: &MappedFile,
    roots: impl IntoIterator<Item = u64>,
) -> Result<BTreeMap<u64, String>, WriteError> {
    let mut reachable = BTreeSet::new();
    let mut queue: Vec<u64> = roots.into_iter().collect();
    while let Some(id) = queue.pop() {
        if !reachable.insert(id) {
            continue;
        }
        let Some(entity) = file.entities.get(&id) else {
            continue;
        };
        let mut refs = Vec::new();
        param_references(&entity.params, &mut refs);
        for referenced in refs {
            if file.entities.contains_key(&referenced) && !reachable.contains(&referenced) {
                queue.push(referenced);
            }
        }
    }
    let mut out = BTreeMap::new();
    for id in reachable {
        if let Some(entity) = file.entities.get(&id) {
            let mut body = String::new();
            write_entity_body(file, entity, &mut body)?;
            out.insert(id, body);
        }
    }
    Ok(out)
}

fn param_references(params: &[Param], out: &mut Vec<u64>) {
    for param in params {
        match param {
            Param::Reference(id) => out.push(*id),
            Param::List(items) => param_references(items, out),
            Param::Typed(_, inner) => {
                if let Param::Reference(id) = inner.as_ref() {
                    out.push(*id);
                } else if let Param::List(items) = inner.as_ref() {
                    param_references(items, out);
                }
            }
            _ => {}
        }
    }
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
        write_keyword(out, entity.keyword);
        write_param_list(out, &entity.params)?;
    }
    Ok(())
}

fn write_keyword(out: &mut String, keyword: &str) {
    if keyword.is_ascii() {
        for byte in keyword.bytes() {
            out.push(byte.to_ascii_uppercase() as char);
        }
    } else {
        out.push_str(&keyword.to_ascii_uppercase());
    }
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
        Param::Real(value) => push_real(out, *value)?,
        Param::Str(value) => {
            if value.contains('\0') {
                return Err(WriteError::Invalid("string contains NUL"));
            }
            out.push('\'');
            push_escaped_text(out, value);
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
        Param::Coords2(values) => {
            out.push('(');
            push_real(out, values[0])?;
            out.push(',');
            push_real(out, values[1])?;
            out.push(')');
        }
        Param::Coords3(values) => {
            out.push('(');
            push_real(out, values[0])?;
            out.push(',');
            push_real(out, values[1])?;
            out.push(',');
            push_real(out, values[2])?;
            out.push(')');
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
    use crate::test_support::parse_text;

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
        let first = parse_text(text);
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
        let second = parse_text(&written);
        assert_eq!(first.header, second.header);
        assert_eq!(first.entities, second.entities);
        assert_eq!(first.complex_groups, second.complex_groups);
        let rewritten = write_document(&second, &StepWriteOptions::default()).unwrap();
        assert_eq!(written, rewritten);
        let merged =
            write_document_with_entities(&second, &BTreeMap::new(), &StepWriteOptions::default())
                .unwrap();
        assert_eq!(rewritten, merged);
    }

    #[test]
    fn geometry_mapper_can_discard_raw_entities_after_extraction() {
        let full = parse_text(PMI_FIXTURE);
        assert!(!full.entities.is_empty());
        let mut driver = Driver::new();
        let mut mapper = GeometryMapper::new().discard_raw_entities();
        driver.feed(PMI_FIXTURE.as_bytes(), &mut mapper).unwrap();
        driver.finish(&mut mapper).unwrap();
        let compact = mapper.finalize().unwrap();
        assert!(compact.entities.is_empty());
        assert!(compact.complex_groups.is_empty());
        assert_eq!(compact.header, full.header);
        assert_eq!(compact.counts, full.counts);
        assert_eq!(compact.pmi, full.pmi);
    }

    #[test]
    fn parallel_parsers_and_document_writers_are_independent() {
        let expected =
            write_document(&parse_text(COMBINED_FIXTURE), &StepWriteOptions::default()).unwrap();
        let handles: Vec<_> = (0..8)
            .map(|_| {
                let expected = expected.clone();
                std::thread::spawn(move || {
                    for _ in 0..4 {
                        let file = parse_text(COMBINED_FIXTURE);
                        let written = write_document(&file, &StepWriteOptions::default()).unwrap();
                        assert_eq!(written, expected);
                    }
                })
            })
            .collect();
        for handle in handles {
            handle.join().unwrap();
        }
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
        let mut file = parse_text(PMI_FIXTURE);
        assert_eq!(file.pmi.dimensions.len(), 1);
        file.pmi.dimensions[0].nominal_mm = Some(75.0);
        let written =
            write_document_with_domain(&file, DocumentDomain::Pmi, &StepWriteOptions::default())
                .unwrap();
        assert!(written.contains("#20=FUTURE_RECORD('kept',#2);"));
        assert!(written.contains("LENGTH_MEASURE(75.0)"));
        assert!(!written.contains("#7=SHAPE_DIMENSION_REPRESENTATION"));
        let back = parse_text(&written);
        assert_eq!(back.pmi.dimensions.len(), 1);
        assert_eq!(back.pmi.dimensions[0].nominal_mm, Some(75.0));
        assert_eq!(back.header, file.header);
        assert_eq!(
            back.entities.get(&20).map(|entity| entity.keyword),
            Some("future_record")
        );
        assert!(!back.entities.contains_key(&7));
        assert!(!back.entities.contains_key(&9));
        let again =
            write_document_with_domain(&back, DocumentDomain::Pmi, &StepWriteOptions::default())
                .unwrap();
        let second = parse_text(&again);
        assert_eq!(second.pmi, back.pmi);
        assert_eq!(second.entities.len(), back.entities.len());
    }

    const INCH_PMI_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);\n\
#3=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#1);\n\
#4=( CONVERSION_BASED_UNIT('INCH',#3) LENGTH_UNIT() NAMED_UNIT(#2) );\n\
#5=( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );\n\
#6=( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );\n\
#7=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#4,#5,#6)) REPRESENTATION_CONTEXT('','3D') );\n\
#8=CARTESIAN_POINT('',(0.,0.,0.));\n\
#9=SHAPE_ASPECT('','',#8,.T.);\n\
#10=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#9,#8,#8);\n\
#11=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(2.),#4) REPRESENTATION_ITEM('nominal value') );\n\
#12=DIMENSIONAL_SIZE(#9,'width');\n\
#13=SHAPE_DIMENSION_REPRESENTATION('',(#11),#7);\n\
#14=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#12,#13);\n\
#20=FUTURE_RECORD('kept',#12);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn document_domain_rewrite_respects_source_length_unit() {
        let file = parse_text(INCH_PMI_FIXTURE);
        assert!((file.units.length_to_mm - 25.4).abs() < 1e-12);
        assert_eq!(file.pmi.dimensions.len(), 1);
        assert!((file.pmi.dimensions[0].nominal_mm.unwrap() - 50.8).abs() < 1e-9);
        let written =
            write_document_with_domain(&file, DocumentDomain::Pmi, &StepWriteOptions::default())
                .unwrap();
        let back = parse_text(&written);
        assert!((back.units.length_to_mm - 25.4).abs() < 1e-12);
        assert!(back.entities.contains_key(&7));
        assert_eq!(back.pmi.dimensions.len(), 1);
        assert!((back.pmi.dimensions[0].nominal_mm.unwrap() - 50.8).abs() < 1e-9);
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
        let mut file = parse_text(COMBINED_FIXTURE);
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
        let back = parse_text(&written);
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

    const CUSTOM_UNIT_FIXTURE: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;\nDATA;\n\
#1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#2=DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);\n\
#3=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(2.5),#1);\n\
#4=( CONVERSION_BASED_UNIT('CUSTOM',#3) LENGTH_UNIT() NAMED_UNIT(#2) );\n\
#5=( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );\n\
#7=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#4,#5)) REPRESENTATION_CONTEXT('','3D') );\n\
#8=CARTESIAN_POINT('',(0.,0.,0.));\n\
#9=SHAPE_ASPECT('','',#8,.T.);\n\
#10=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#9,#8,#8);\n\
#11=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(2.),#4) REPRESENTATION_ITEM('nominal value') );\n\
#12=DIMENSIONAL_SIZE(#9,'width');\n\
#13=SHAPE_DIMENSION_REPRESENTATION('',(#11),#7);\n\
#14=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#12,#13);\n\
#20=FUTURE_RECORD('kept',#12);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    #[test]
    fn document_domain_rewrite_respects_custom_length_unit() {
        let file = parse_text(CUSTOM_UNIT_FIXTURE);
        assert!((file.units.length_to_mm - 2.5).abs() < 1e-12);
        assert_eq!(file.pmi.dimensions.len(), 1);
        assert!((file.pmi.dimensions[0].nominal_mm.unwrap() - 5.0).abs() < 1e-9);
        let written =
            write_document_with_domain(&file, DocumentDomain::Pmi, &StepWriteOptions::default())
                .unwrap();
        let back = parse_text(&written);
        assert!((back.units.length_to_mm - 2.5).abs() < 1e-12);
        assert!(back.entities.contains_key(&7));
        assert_eq!(back.pmi.dimensions.len(), 1);
        assert!((back.pmi.dimensions[0].nominal_mm.unwrap() - 5.0).abs() < 1e-9);
    }

    #[test]
    fn document_mapping_rewrite_updates_rows_and_preserves_geometry() {
        let mut file = parse_text(MAPPING_FIXTURE);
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
        let back = parse_text(&written);
        assert_eq!(back.mappings.mapped_items[0].name.as_deref(), Some("moved"));
        assert!(back.entities.len() >= file.entities.len());
        assert!(back.entities.contains_key(&99));
    }

    #[test]
    fn document_writer_can_deduplicate_identical_entities() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(1.,0.,0.));\n\
#2=CARTESIAN_POINT('',(2.,0.,0.));\n\
#3=COLOUR_RGB('red',1.,0.,0.);\n\
#4=COLOUR_RGB('red',1.,0.,0.);\n\
#5=UNKNOWN_FUTURE('uses',#4,#1);\n\
#6=UNKNOWN_FUTURE('alias',#4);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        let plain = write_document(&file, &StepWriteOptions::default()).unwrap();
        assert!(plain.contains("#4=COLOUR_RGB"));
        assert!(plain.contains("#5=UNKNOWN_FUTURE('uses',#4,#1);"));
        let options = StepWriteOptions {
            deduplicate_entities: true,
            ..StepWriteOptions::default()
        };
        let deduplicated = write_document(&file, &options).unwrap();
        assert!(!deduplicated.contains("#4=COLOUR_RGB('red',1.,0.,0.);"));
        assert!(deduplicated.contains("#3=COLOUR_RGB"));
        assert!(deduplicated.contains("#5=UNKNOWN_FUTURE('uses',#3,#1);"));
        assert!(deduplicated.contains("#6=UNKNOWN_FUTURE('alias',#3);"));
        let back = parse_text(&deduplicated);
        assert!(!back.entities.contains_key(&4));
        assert_eq!(
            back.entities.get(&5).map(|entity| entity.params.len()),
            Some(3)
        );
    }

    #[test]
    fn streamed_document_matches_buffered_document() {
        let file = parse_text(COMBINED_FIXTURE);
        let buffered = write_document(&file, &StepWriteOptions::default()).unwrap();
        let mut chunks = Vec::new();
        stream_document(&file, &StepWriteOptions::default(), |chunk| {
            chunks.push(chunk.to_string());
            Ok(())
        })
        .unwrap();
        assert_eq!(chunks.concat(), buffered);
        assert!(chunks.len() > 5);
    }

    #[test]
    fn document_writer_uses_canonical_header_when_none_was_kept() {
        let mut file = MappedFile::default();
        file.entities.insert(
            7,
            crate::parser::Entity {
                id: 7,
                keyword: "cartesian_point",
                params: vec![
                    Param::Str("".into()),
                    Param::List(vec![Param::Real(1.0), Param::Real(2.0), Param::Real(3.0)].into()),
                ]
                .into(),
            },
        );
        let options = StepWriteOptions::default();
        let text = write_document(&file, &options).unwrap();
        assert!(text.contains("FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));"));
        assert!(text.contains("#7=CARTESIAN_POINT('',(1.0,2.0,3.0));"));
    }
    #[test]
    fn merged_annotation_and_style_domains_agree_on_draughting_model_name() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;\nDATA;\n\
#1=DRAUGHTING_MODEL('',(#2),$);\n\
#2=CARTESIAN_POINT('',(0.,0.,0.));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert_eq!(file.annotations.models.len(), 1);
        assert_eq!(file.metadata.presentation_representations.len(), 1);
        let written = write_document_with_domains(
            &file,
            &[DocumentDomain::Annotation, DocumentDomain::Style],
            &StepWriteOptions::default(),
        )
        .unwrap();
        assert!(
            written.contains("#1=DRAUGHTING_MODEL('',(#2),$);"),
            "{written}"
        );
        let back = parse_text(&written);
        assert_eq!(back.annotations.models.len(), 1);
        assert_eq!(back.metadata.presentation_representations.len(), 1);
    }

    #[test]
    fn merged_pmi_and_feature_domains_preserve_shape_aspect_subtype_keyword() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));ENDSEC;\nDATA;\n\
#10=SHAPE_ASPECT('base','',$,.T.);\n\
#11=CENTRE_OF_SYMMETRY('sym','desc',#10,.T.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert_eq!(file.features.feature_shape_aspects.len(), 1);
        assert!(
            file.pmi
                .shape_aspects
                .iter()
                .any(|aspect| aspect.keyword == "centre_of_symmetry")
        );
        let written = write_document_with_domains(
            &file,
            &[DocumentDomain::Pmi, DocumentDomain::Feature],
            &StepWriteOptions::default(),
        )
        .unwrap();
        assert!(
            written.contains("#11=CENTRE_OF_SYMMETRY('sym','desc',#10,.T.);"),
            "{written}"
        );
        let back = parse_text(&written);
        assert_eq!(back.features.feature_shape_aspects.len(), 1);
        assert!(
            back.pmi
                .shape_aspects
                .iter()
                .any(|aspect| aspect.keyword == "centre_of_symmetry")
        );
    }

    #[test]
    fn domain_presence_lists_only_models_carried_by_the_file() {
        assert_eq!(
            DocumentDomain::ALL,
            [
                DocumentDomain::Pmi,
                DocumentDomain::Annotation,
                DocumentDomain::Feature,
                DocumentDomain::Fea,
                DocumentDomain::Kinematics,
                DocumentDomain::Mapping,
                DocumentDomain::Validation,
                DocumentDomain::Tessellated,
                DocumentDomain::Csg,
                DocumentDomain::Style,
                DocumentDomain::Groups,
            ]
        );
        let pmi = parse_text(PMI_FIXTURE);
        assert!(DocumentDomain::Pmi.is_present(&pmi));
        assert!(!DocumentDomain::Annotation.is_present(&pmi));
        let mapping = parse_text(MAPPING_FIXTURE);
        assert!(DocumentDomain::Mapping.is_present(&mapping));
        assert!(!DocumentDomain::Pmi.is_present(&mapping));
    }

    #[test]
    fn merged_annotation_and_style_domains_reuse_source_point_marker() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=COLOUR_RGB('red',1.,0.,0.);\n\
#3=PRE_DEFINED_POINT_MARKER_SYMBOL('x');\n\
#4=POINT_STYLE('marker',#3,POSITIVE_LENGTH_MEASURE(1.),#2);\n\
#5=PRESENTATION_STYLE_ASSIGNMENT((#4));\n\
#6=STYLED_ITEM('paint',(#5),#1);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert!(DocumentDomain::Annotation.is_present(&file));
        assert!(DocumentDomain::Style.is_present(&file));
        let written = write_document_with_domains(
            &file,
            &[DocumentDomain::Annotation, DocumentDomain::Style],
            &StepWriteOptions::default(),
        )
        .unwrap();
        let back = parse_text(&written);
        assert_eq!(
            back.entities
                .values()
                .filter(|entity| entity.keyword == "pre_defined_point_marker_symbol")
                .count(),
            1,
            "{written}"
        );
        assert_eq!(back.metadata.point_styles, file.metadata.point_styles);
        assert_eq!(back.metadata.styled_items, file.metadata.styled_items);
    }

    #[test]
    fn merged_domains_preserve_shared_complex_annotation_style_record() {
        let text = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=DIRECTION('',(0.,0.,1.));\n\
#3=DIRECTION('',(1.,0.,0.));\n\
#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
#5=PRESENTATION_STYLE_ASSIGNMENT(());\n\
#10=(ANNOTATION_OCCURRENCE() ANNOTATION_TEXT_OCCURRENCE() DRAUGHTING_ANNOTATION_OCCURRENCE() REPRESENTATION_ITEM('wis') STYLED_ITEM((#5),#4));\n\
ENDSEC;\nEND-ISO-10303-21;\n";
        let file = parse_text(text);
        assert!(DocumentDomain::Annotation.is_present(&file));
        assert!(DocumentDomain::Style.is_present(&file));
        let written = write_document_with_domains(
            &file,
            &[DocumentDomain::Annotation, DocumentDomain::Style],
            &StepWriteOptions::default(),
        )
        .unwrap();
        assert!(
            written.contains("ANNOTATION_TEXT_OCCURRENCE()"),
            "{written}"
        );
        assert!(written.contains("STYLED_ITEM((#5),#4)"), "{written}");
        let back = parse_text(&written);
        assert_eq!(back.annotations, file.annotations);
        assert_eq!(back.metadata.styled_items, file.metadata.styled_items);
    }
}
