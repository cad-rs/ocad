//! Writer for named STEP groups, group assignments and group relationships.
//!
//! Source entity ids are kept so group membership and hierarchy remain stable
//! across a round trip. Referenced groups and member entities resolve through
//! the supplied `external` map; standalone writes synthesize minimal
//! placeholders for missing references.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

use crate::metadata::MetadataModel;
use crate::write::{
    StepWriteOptions, WriteError, escape_text, validate_write_options, write_file_footer,
    write_file_header,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RefRole {
    Group,
    Item,
}

struct GroupWriter<'a> {
    external: &'a BTreeMap<u64, String>,
    rows: BTreeMap<u64, String>,
    parts: BTreeMap<u64, Vec<String>>,
    defined: BTreeSet<u64>,
    roles: BTreeMap<u64, RefRole>,
}

fn model_is_empty(model: &MetadataModel) -> bool {
    model.groups.is_empty()
        && model.group_assignments.is_empty()
        && model.group_relationships.is_empty()
}

/// Writes a group model as a deterministic standalone STEP file.
pub fn write_groups_step(
    model: &MetadataModel,
    options: &StepWriteOptions,
) -> Result<String, WriteError> {
    write_groups_step_with_external(model, options, &BTreeMap::new())
}

/// Writes a group model as a deterministic standalone STEP file with caller
/// supplied external entities keyed by id.
pub fn write_groups_step_with_external(
    model: &MetadataModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<String, WriteError> {
    let (_, rows) = group_rows_with_external(model, options, external)?;
    let mut out = String::new();
    write_file_header(&mut out, options, "ocad group export");
    for (id, body) in &rows {
        let _ = writeln!(out, "#{id}={body};");
    }
    write_file_footer(&mut out);
    Ok(out)
}

/// Returns group-domain rows for preserved-document merging.
pub(crate) fn group_entities_with_external(
    model: &MetadataModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<BTreeMap<u64, String>, WriteError> {
    let (defined, rows) = group_rows_with_external(model, options, external)?;
    let mut out = BTreeMap::new();
    for (id, body) in rows {
        if defined.contains(&id) || !external.contains_key(&id) {
            out.insert(id, body);
        }
    }
    Ok(out)
}

fn group_rows_with_external(
    model: &MetadataModel,
    options: &StepWriteOptions,
    external: &BTreeMap<u64, String>,
) -> Result<(BTreeSet<u64>, BTreeMap<u64, String>), WriteError> {
    if model_is_empty(model) {
        return Err(WriteError::Invalid("empty group model"));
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
    let mut writer = GroupWriter {
        external,
        rows: BTreeMap::new(),
        parts: BTreeMap::new(),
        defined: BTreeSet::new(),
        roles: BTreeMap::new(),
    };
    writer.emit_records(model)?;
    let defined = writer.rows.keys().copied().collect();
    let rows = writer.finish_rows();
    Ok((defined, rows))
}

impl GroupWriter<'_> {
    fn emit_records(&mut self, model: &MetadataModel) -> Result<(), WriteError> {
        for record in &model.groups {
            let name = self.text(&record.name)?;
            let description = match &record.description {
                Some(value) if !value.is_empty() => self.text(value)?,
                _ => "$".to_string(),
            };
            let keyword = match record.keyword.as_str() {
                "group" => "GROUP".to_string(),
                "class" => "CLASS".to_string(),
                "rep_item_group" => "REP_ITEM_GROUP".to_string(),
                _ => record.keyword.to_ascii_uppercase(),
            };
            let body = if record.keyword == "rep_item_group" {
                let item_name =
                    self.text(record.representation_item_name.as_deref().unwrap_or(""))?;
                format!("{keyword}({name},{description},{item_name})")
            } else {
                format!("{keyword}({name},{description})")
            };
            self.add_record(record.id, body)?;
        }
        for assignment in &model.group_assignments {
            let group = match assignment.group {
                Some(group) => self.reference(group, RefRole::Group),
                None => "$".to_string(),
            };
            let items = assignment
                .items
                .iter()
                .map(|&item| self.reference(item, RefRole::Item))
                .collect::<Vec<_>>()
                .join(",");
            let keyword = match assignment.keyword.as_str() {
                "group_assignment" => "GROUP_ASSIGNMENT".to_string(),
                _ => assignment.keyword.to_ascii_uppercase(),
            };
            self.add_record(assignment.id, format!("{keyword}({group},({items}))"))?;
        }
        for relationship in &model.group_relationships {
            let name = self.text(relationship.name.as_deref().unwrap_or(""))?;
            let description = match &relationship.description {
                Some(value) if !value.is_empty() => self.text(value)?,
                _ => "$".to_string(),
            };
            let relating = match relationship.relating_group {
                Some(group) => self.reference(group, RefRole::Group),
                None => "$".to_string(),
            };
            let related = match relationship.related_group {
                Some(group) => self.reference(group, RefRole::Group),
                None => "$".to_string(),
            };
            let keyword = match relationship.keyword.as_str() {
                "group_relationship" => "GROUP_RELATIONSHIP".to_string(),
                _ => relationship.keyword.to_ascii_uppercase(),
            };
            self.add_record(
                relationship.id,
                format!("{keyword}({name},{description},{relating},{related})"),
            )?;
        }
        Ok(())
    }

    fn text(&self, value: &str) -> Result<String, WriteError> {
        if value.contains('\0') {
            return Err(WriteError::Invalid("string contains NUL"));
        }
        Ok(format!("'{}'", escape_text(value)))
    }

    fn reference(&mut self, id: u64, role: RefRole) -> String {
        if !self.defined.contains(&id) && !self.rows.contains_key(&id) {
            self.roles.entry(id).or_insert(role);
        }
        format!("#{id}")
    }

    fn add_record(&mut self, id: u64, body: String) -> Result<(), WriteError> {
        if id == 0 {
            return Err(WriteError::Invalid("group entity id must be nonzero"));
        }
        self.defined.insert(id);
        let parts = self.parts.entry(id).or_default();
        if !parts.contains(&body) {
            parts.push(body);
        }
        Ok(())
    }

    fn finish_rows(mut self) -> BTreeMap<u64, String> {
        for (id, parts) in self.parts {
            let body = if parts.len() == 1 {
                parts.into_iter().next().unwrap_or_default()
            } else {
                format!("({})", parts.join(" "))
            };
            self.rows.insert(id, body);
        }
        let roles: Vec<(u64, RefRole)> = self
            .roles
            .iter()
            .filter(|(id, _)| !self.rows.contains_key(id))
            .map(|(id, role)| (*id, *role))
            .collect();
        for (id, role) in roles {
            if self.rows.contains_key(&id) {
                continue;
            }
            if let Some(text) = self.external.get(&id) {
                self.rows
                    .insert(id, text.trim().trim_end_matches(';').to_string());
                continue;
            }
            let body = match role {
                RefRole::Group => "GROUP('',$)".into(),
                RefRole::Item => "REPRESENTATION_ITEM('')".into(),
            };
            self.rows.insert(id, body);
        }
        self.rows
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::test_support::parse_text;

    #[test]
    fn rep_item_group_round_trips_three_parameters() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;\nDATA;\n\
#1=REP_ITEM_GROUP('group','desc','item');\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let model = file.metadata();
        assert_eq!(model.groups.len(), 1);
        assert_eq!(model.groups[0].keyword, "rep_item_group");
        assert_eq!(
            model.groups[0].representation_item_name.as_deref(),
            Some("item")
        );
        let text = write_groups_step(model, &StepWriteOptions::default()).unwrap();
        assert!(
            text.contains("REP_ITEM_GROUP('group','desc','item');"),
            "{text}"
        );
        let reread = parse_text(&text);
        assert_eq!(reread.metadata().groups, model.groups);
    }
}
