//! A counting [`EntitySink`] for the data-model audit (WP0.11) and quick
//! file surveys: entity counts by keyword, header schema and file name,
//! assembly-structure markers. A survey tool, not part of the published
//! reader API.

use crate::error::StepError;
use crate::parser::{Entity, EntitySink, Param};
use std::collections::BTreeMap;

/// Counts entities by keyword while streaming past.
#[derive(Debug, Default)]
pub struct CountingSink {
    counts: BTreeMap<String, u64>,
    total: u64,
    schemas: Vec<String>,
    file_name: Option<String>,
    header_records: u64,
}

impl CountingSink {
    /// An empty counter.
    pub fn new() -> Self {
        Self::default()
    }

    /// Entity count per uppercase keyword, sorted by keyword.
    pub fn counts(&self) -> &BTreeMap<String, u64> {
        &self.counts
    }

    /// Total DATA-section entities seen.
    pub fn total(&self) -> u64 {
        self.total
    }

    /// Schemas declared in FILE_SCHEMA.
    pub fn schemas(&self) -> &[String] {
        &self.schemas
    }

    /// File name from FILE_NAME.
    pub fn file_name(&self) -> Option<&str> {
        self.file_name.as_deref()
    }

    /// Number of HEADER records.
    pub fn header_records(&self) -> u64 {
        self.header_records
    }

    /// Count of next-assembly-usage-occurrence entities.
    pub fn assembly_instances(&self) -> u64 {
        self.counts
            .get("next_assembly_usage_occurrence")
            .copied()
            .unwrap_or(0)
    }
}

impl EntitySink for CountingSink {
    fn entity(&mut self, entity: Entity) -> Result<(), StepError> {
        // Keywords arrive lowercased from the lexer; keep them as-is.
        *self.counts.entry(entity.keyword.to_string()).or_insert(0) += 1;
        self.total += 1;
        Ok(())
    }

    fn header(&mut self, keyword: &str, params: &[Param]) -> Result<(), StepError> {
        self.header_records += 1;
        match keyword {
            "file_schema" => {
                for param in params {
                    if let Param::List(items) = param {
                        for item in items {
                            if let Param::Str(name) = item {
                                self.schemas.push(name.to_string());
                            }
                        }
                    }
                }
            }
            "file_name" => {
                if let Some(Param::Str(name)) = params.first() {
                    self.file_name = Some(name.to_string());
                }
            }
            _ => {}
        }
        Ok(())
    }
}
