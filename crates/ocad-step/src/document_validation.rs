//! Structural validation of the preserved STEP document.
//!
//! This is a schema-independent integrity gate: it checks that every
//! reference in the raw entity table resolves, that real values are finite,
//! and reports keywords the mapper could not consume. It complements the
//! semantic validation-property check in [`crate::validation`].

use std::collections::BTreeSet;

use crate::geom::MappedFile;
use crate::parser::Param;

/// Severity of a document validation issue.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum DocumentIssueSeverity {
    /// The document cannot be consumed reliably as-is.
    Error,
    /// The record is retained but not understood by the mapper.
    Warning,
}

/// Kind of a document validation issue.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum DocumentIssueKind {
    /// A `#id` parameter does not resolve to an entity in the DATA section.
    DanglingReference,
    /// A real parameter is NaN or infinite.
    NonFiniteValue,
    /// An entity keyword was not consumed by the mapper.
    UnsupportedEntity,
}

/// One document validation issue.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct DocumentIssue {
    /// Entity id the issue belongs to, when applicable.
    pub entity: Option<u64>,
    /// Severity.
    pub severity: DocumentIssueSeverity,
    /// Issue kind.
    pub kind: DocumentIssueKind,
    /// Human-readable detail.
    pub detail: String,
}

/// Result of validating one preserved STEP document.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct DocumentValidationReport {
    /// Issues in deterministic order.
    pub issues: Vec<DocumentIssue>,
}

impl DocumentValidationReport {
    /// Whether any error-severity issue was found.
    pub fn has_errors(&self) -> bool {
        self.issues
            .iter()
            .any(|issue| issue.severity == DocumentIssueSeverity::Error)
    }

    /// Number of error-severity issues.
    pub fn error_count(&self) -> usize {
        self.issues
            .iter()
            .filter(|issue| issue.severity == DocumentIssueSeverity::Error)
            .count()
    }

    /// Number of warning-severity issues.
    pub fn warning_count(&self) -> usize {
        self.issues
            .iter()
            .filter(|issue| issue.severity == DocumentIssueSeverity::Warning)
            .count()
    }
}

/// Validates the preserved raw document. It does not require an EXPRESS
/// schema: reference resolution and numeric finiteness are checked from the
/// raw entity table, and unsupported keywords are reported as warnings.
pub fn validate_document(file: &MappedFile) -> DocumentValidationReport {
    let mut issues = Vec::new();
    let mut dangling = BTreeSet::new();
    let mut nonfinite = BTreeSet::new();

    for (id, entity) in &file.entities {
        check_params(
            Some(*id),
            &entity.params,
            file,
            &mut dangling,
            &mut nonfinite,
        );
    }
    for (id, groups) in &file.complex_groups {
        for (_, params) in groups {
            check_params(Some(*id), params, file, &mut dangling, &mut nonfinite);
        }
    }
    for (_, params) in &file.header {
        check_params(None, params, file, &mut dangling, &mut nonfinite);
    }

    for (entity, target) in dangling {
        issues.push(DocumentIssue {
            entity: Some(entity),
            severity: DocumentIssueSeverity::Error,
            kind: DocumentIssueKind::DanglingReference,
            detail: format!("#{target}"),
        });
    }
    for (entity, detail) in nonfinite {
        issues.push(DocumentIssue {
            entity,
            severity: DocumentIssueSeverity::Error,
            kind: DocumentIssueKind::NonFiniteValue,
            detail,
        });
    }
    for (keyword, count) in &file.unsupported {
        issues.push(DocumentIssue {
            entity: None,
            severity: DocumentIssueSeverity::Warning,
            kind: DocumentIssueKind::UnsupportedEntity,
            detail: format!("{keyword}: {count}"),
        });
    }
    for (reason, count) in &file.skip_reasons {
        issues.push(DocumentIssue {
            entity: None,
            severity: DocumentIssueSeverity::Warning,
            kind: DocumentIssueKind::UnsupportedEntity,
            detail: format!("skipped {reason}: {count}"),
        });
    }
    issues.sort();
    DocumentValidationReport { issues }
}

fn check_params(
    entity: Option<u64>,
    params: &[Param],
    file: &MappedFile,
    dangling: &mut BTreeSet<(u64, u64)>,
    nonfinite: &mut BTreeSet<(Option<u64>, String)>,
) {
    for param in params {
        check_param(entity, param, file, dangling, nonfinite);
    }
}

fn check_param(
    entity: Option<u64>,
    param: &Param,
    file: &MappedFile,
    dangling: &mut BTreeSet<(u64, u64)>,
    nonfinite: &mut BTreeSet<(Option<u64>, String)>,
) {
    match param {
        Param::Reference(target) => {
            if let Some(entity) = entity {
                if !file.entities.contains_key(target) {
                    dangling.insert((entity, *target));
                }
            }
        }
        Param::Real(value) if !value.is_finite() => {
            nonfinite.insert((entity, format!("{value}")));
        }
        Param::List(items) => {
            for item in items {
                check_param(entity, item, file, dangling, nonfinite);
            }
        }
        Param::Typed(_, inner) => check_param(entity, inner, file, dangling, nonfinite),
        _ => {}
    }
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
    fn valid_document_has_no_errors() {
        let file = parse(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=CARTESIAN_POINT('',(0.,0.,0.));\n\
#2=CARTESIAN_POINT('',(1.,2.,3.));\n\
#3=DIRECTION('',(0.,0.,1.));\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let report = validate_document(&file);
        assert!(!report.has_errors(), "{:?}", report.issues);
    }

    #[test]
    fn dangling_reference_is_an_error() {
        let file = parse(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=COLOUR_RGB('',1.,0.,0.);\n\
#2=UNKNOWN_FUTURE('uses',#99);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let report = validate_document(&file);
        assert!(report.has_errors());
        assert!(report.issues.iter().any(|issue| {
            issue.kind == DocumentIssueKind::DanglingReference
                && issue.entity == Some(2)
                && issue.detail == "#99"
        }));
    }

    #[test]
    fn unsupported_keyword_is_a_warning() {
        let file = parse(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=SWEPT_SURFACE('',*,*,*,*);\n\
ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let report = validate_document(&file);
        assert!(!report.has_errors());
        assert!(report.warning_count() >= 1);
        assert!(report.issues.iter().any(|issue| {
            issue.kind == DocumentIssueKind::UnsupportedEntity
                && issue.detail.starts_with("swept_surface:")
        }));
    }
}
