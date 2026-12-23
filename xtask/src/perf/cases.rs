//! Declarative benchmark cases and their expected results.

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::PathBuf;

use cadperf_protocol::{BuildStep, TimeParams, VerifyMetrics};
use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::corpus_common::repo_root;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Case {
    pub id: String,
    pub group: String,
    #[serde(default)]
    pub requires: Vec<String>,
    #[serde(default)]
    pub prepare: Vec<BuildStep>,
    pub timed: TimeParams,
    pub verify: VerifySpec,
    #[serde(default = "default_timeout_s")]
    pub timeout_s: u64,
}

fn default_timeout_s() -> u64 {
    120
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct VerifySpec {
    pub expect: Expect,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Expect {
    #[serde(default)]
    pub valid: Option<bool>,
    #[serde(default)]
    pub closed: Option<bool>,
    #[serde(default)]
    pub volume: Option<f64>,
    #[serde(default = "default_rel")]
    pub volume_rel: f64,
    #[serde(default)]
    pub area: Option<f64>,
    #[serde(default = "default_rel")]
    pub area_rel: f64,
}

fn default_rel() -> f64 {
    1e-6
}

pub fn cases_root() -> PathBuf {
    repo_root().join("perf/cases")
}

pub fn load_cases() -> Result<Vec<Case>, String> {
    let root = cases_root();
    let mut files = Vec::new();
    walk(&root, &mut files)?;
    files.sort();
    let mut cases = Vec::new();
    for path in files {
        if path.extension().and_then(|e| e.to_str()) != Some("json") {
            continue;
        }
        let text = fs::read_to_string(&path)
            .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
        let case: Case =
            serde_json::from_str(&text).map_err(|e| format!("bad case {}: {e}", path.display()))?;
        validate(&case, &path)?;
        if cases.iter().any(|c: &Case| c.id == case.id) {
            return Err(format!("duplicate case id {}", case.id));
        }
        cases.push(case);
    }
    Ok(cases)
}

fn walk(dir: &std::path::Path, out: &mut Vec<PathBuf>) -> Result<(), String> {
    let entries = fs::read_dir(dir).map_err(|e| format!("cannot read {}: {e}", dir.display()))?;
    for entry in entries {
        let entry = entry.map_err(|e| e.to_string())?;
        let path = entry.path();
        if path.is_dir() {
            walk(&path, out)?;
        } else {
            out.push(path);
        }
    }
    Ok(())
}

fn validate(case: &Case, path: &std::path::Path) -> Result<(), String> {
    if case.id.is_empty() || case.group.is_empty() {
        return Err(format!("{}: case needs id and group", path.display()));
    }
    if case.timed.op.is_empty() {
        return Err(format!("{}: timed.op is empty", path.display()));
    }
    if case.timed.max_iters == 0 {
        return Err(format!(
            "{}: timed.max_iters must be positive",
            path.display()
        ));
    }
    if case.timeout_s == 0 {
        return Err(format!("{}: timeout_s must be positive", path.display()));
    }
    if case.verify.expect.valid.is_none()
        && case.verify.expect.closed.is_none()
        && case.verify.expect.volume.is_none()
        && case.verify.expect.area.is_none()
    {
        return Err(format!(
            "{}: case has no verifiable expectation",
            path.display()
        ));
    }
    let required: BTreeSet<&str> = case.requires.iter().map(String::as_str).collect();
    let mut used = BTreeSet::new();
    for step in &case.prepare {
        used.insert(step.op.as_str());
    }
    used.insert(case.timed.op.as_str());
    for op in used {
        if !required.contains(op) {
            return Err(format!(
                "{}: operation {op} is used but not listed in requires",
                path.display()
            ));
        }
    }
    let mut names = BTreeSet::new();
    for step in &case.prepare {
        if let Some(name) = &step.let_name {
            if name.is_empty() || !names.insert(name.as_str()) {
                return Err(format!(
                    "{}: prepare let name {name:?} is empty or duplicated",
                    path.display()
                ));
            }
        }
    }
    Ok(())
}

pub fn resolve_args(value: &Value, handles: &BTreeMap<String, u64>) -> Result<Value, String> {
    Ok(match value {
        Value::String(text) if text.starts_with('$') => {
            let name = &text[1..];
            let handle = handles
                .get(name)
                .ok_or_else(|| format!("unknown prepare handle ${name}"))?;
            Value::from(*handle)
        }
        Value::Array(items) => Value::Array(
            items
                .iter()
                .map(|item| resolve_args(item, handles))
                .collect::<Result<Vec<_>, _>>()?,
        ),
        Value::Object(map) => {
            let mut out = serde_json::Map::new();
            for (key, item) in map {
                out.insert(key.clone(), resolve_args(item, handles)?);
            }
            Value::Object(out)
        }
        other => other.clone(),
    })
}

pub fn check_expectations(expect: &Expect, metrics: &VerifyMetrics) -> Result<(), String> {
    if let Some(want) = expect.valid {
        if metrics.valid != want {
            return Err(format!("expected valid={want}, got {}", metrics.valid));
        }
    }
    if let Some(want) = expect.closed {
        if metrics.closed != want {
            return Err(format!("expected closed={want}, got {}", metrics.closed));
        }
    }
    if let Some(want) = expect.volume {
        let got = metrics
            .volume
            .ok_or_else(|| "verify returned no volume".to_string())?;
        let diff = (got - want).abs();
        let tolerance = expect.volume_rel * want.abs().max(1.0);
        if !diff.is_finite() || diff > tolerance {
            return Err(format!(
                "volume {got} differs from {want} by {diff} (tolerance {tolerance})"
            ));
        }
    }
    if let Some(want) = expect.area {
        let got = metrics
            .area
            .ok_or_else(|| "verify returned no area".to_string())?;
        let diff = (got - want).abs();
        let tolerance = expect.area_rel * want.abs().max(1.0);
        if !diff.is_finite() || diff > tolerance {
            return Err(format!(
                "area {got} differs from {want} by {diff} (tolerance {tolerance})"
            ));
        }
    }
    Ok(())
}
