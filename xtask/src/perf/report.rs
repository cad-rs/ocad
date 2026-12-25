//! Result records, aggregation, and Markdown/TSV/JSON reports.

use std::collections::BTreeMap;
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};

use cadperf_protocol::VerifyMetrics;
use serde::{Deserialize, Serialize};
use serde_json::Value;

use crate::corpus_common::take_value;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SampleRecord {
    pub round: u64,
    pub kernel: String,
    pub case: String,
    pub group: String,
    pub status: String,
    #[serde(default)]
    pub reason: Option<String>,
    #[serde(default)]
    pub durations_ns: Vec<u64>,
    #[serde(default)]
    pub precopy_ns: Vec<u64>,
    #[serde(default)]
    pub metrics: Option<VerifyMetrics>,
    #[serde(default)]
    pub peak_rss_bytes: Option<u64>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SummaryRow {
    pub kernel: String,
    pub case: String,
    pub group: String,
    pub status: String,
    #[serde(default)]
    pub reason: Option<String>,
    pub n: usize,
    pub median_ns: Option<f64>,
    pub p99_ns: Option<f64>,
    pub min_ns: Option<u64>,
    pub max_ns: Option<u64>,
    pub median_precopy_ns: Option<f64>,
    #[serde(default)]
    pub peak_rss_bytes: Option<u64>,
    pub ratio: Option<f64>,
    pub volume: Option<f64>,
    pub area: Option<f64>,
    pub faces: Option<usize>,
    pub edges: Option<usize>,
    pub vertices: Option<usize>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SummaryDoc {
    pub manifest: Value,
    pub rows: Vec<SummaryRow>,
}

pub fn write_run(
    out_dir: &Path,
    manifest: &Value,
    samples: &[SampleRecord],
    kernel_order: &[String],
    case_order: &[String],
    baseline: Option<&str>,
) -> Result<SummaryDoc, String> {
    let raw_dir = out_dir.join("raw");
    for sample in samples {
        let dir = raw_dir.join(&sample.kernel);
        fs::create_dir_all(&dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
        let name = format!("{}.jsonl", safe_name(&sample.case));
        let path = dir.join(name);
        let line = serde_json::to_string(sample).map_err(|e| e.to_string())?;
        let mut file = fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(&path)
            .map_err(|e| format!("cannot open {}: {e}", path.display()))?;
        writeln!(file, "{line}").map_err(|e| format!("write {}: {e}", path.display()))?;
    }
    let mut rows = summarize(samples, kernel_order, case_order);
    apply_ratios(&mut rows, baseline);
    let doc = SummaryDoc {
        manifest: manifest.clone(),
        rows,
    };
    let manifest_text = serde_json::to_string_pretty(manifest).map_err(|e| e.to_string())?;
    fs::write(out_dir.join("manifest.json"), manifest_text)
        .map_err(|e| format!("write manifest: {e}"))?;
    let summary_json = serde_json::to_string_pretty(&doc).map_err(|e| e.to_string())?;
    fs::write(out_dir.join("summary.json"), summary_json)
        .map_err(|e| format!("write summary.json: {e}"))?;
    fs::write(out_dir.join("summary.md"), render_markdown(&doc))
        .map_err(|e| format!("write summary.md: {e}"))?;
    fs::write(out_dir.join("summary.tsv"), render_tsv(&doc))
        .map_err(|e| format!("write summary.tsv: {e}"))?;
    Ok(doc)
}

fn safe_name(name: &str) -> String {
    name.chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect()
}

fn summarize(
    samples: &[SampleRecord],
    kernel_order: &[String],
    case_order: &[String],
) -> Vec<SummaryRow> {
    let mut rows = Vec::new();
    for case in case_order {
        for kernel in kernel_order {
            let group = samples
                .iter()
                .find(|s| &s.case == case && &s.kernel == kernel)
                .map(|s| s.group.clone())
                .unwrap_or_default();
            let group_samples: Vec<&SampleRecord> = samples
                .iter()
                .filter(|s| &s.case == case && &s.kernel == kernel)
                .collect();
            if group_samples.is_empty() {
                continue;
            }
            let failure = group_samples.iter().find(|s| s.status != "ok");
            let status = failure
                .map(|s| s.status.clone())
                .unwrap_or_else(|| "ok".to_string());
            let reason = failure.and_then(|s| s.reason.clone());
            let mut durations = Vec::new();
            let mut precopy = Vec::new();
            for sample in &group_samples {
                if sample.status == "ok" {
                    durations.extend_from_slice(&sample.durations_ns);
                    precopy.extend_from_slice(&sample.precopy_ns);
                }
            }
            durations.sort_unstable();
            precopy.sort_unstable();
            let n = durations.len();
            let median_ns = median(&durations);
            let p99_ns = if n >= 100 {
                let index = ((n as f64 * 0.99).ceil() as usize).saturating_sub(1);
                durations.get(index).map(|&v| v as f64)
            } else {
                None
            };
            let metrics = group_samples.iter().rev().find_map(|s| s.metrics.clone());
            let peak_rss_bytes = group_samples.iter().filter_map(|s| s.peak_rss_bytes).max();
            rows.push(SummaryRow {
                kernel: kernel.clone(),
                case: case.clone(),
                group,
                status,
                reason,
                n,
                median_ns,
                p99_ns,
                min_ns: durations.first().copied(),
                max_ns: durations.last().copied(),
                median_precopy_ns: median(&precopy),
                peak_rss_bytes,
                ratio: None,
                volume: metrics.as_ref().and_then(|m| m.volume),
                area: metrics.as_ref().and_then(|m| m.area),
                faces: metrics.as_ref().and_then(|m| m.faces),
                edges: metrics.as_ref().and_then(|m| m.edges),
                vertices: metrics.as_ref().and_then(|m| m.vertices),
            });
        }
    }
    rows
}

fn median(sorted: &[u64]) -> Option<f64> {
    if sorted.is_empty() {
        return None;
    }
    let mid = sorted.len() / 2;
    if sorted.len() % 2 == 1 {
        Some(sorted[mid] as f64)
    } else {
        Some((sorted[mid - 1] as f64 + sorted[mid] as f64) / 2.0)
    }
}

fn apply_ratios(rows: &mut [SummaryRow], baseline: Option<&str>) {
    let Some(baseline) = baseline else {
        return;
    };
    let baseline_rows: BTreeMap<String, (String, Option<f64>)> = rows
        .iter()
        .filter(|row| row.kernel == baseline)
        .map(|row| (row.case.clone(), (row.status.clone(), row.median_ns)))
        .collect();
    for row in rows {
        if let Some((status, median)) = baseline_rows.get(&row.case) {
            if row.status == "ok" && status == "ok" {
                if let (Some(own), Some(base)) = (row.median_ns, median) {
                    if *base > 0.0 {
                        row.ratio = Some(own / base);
                    }
                }
            }
        }
    }
}

pub fn render_markdown(doc: &SummaryDoc) -> String {
    let mut out = String::new();
    out.push_str("# cadperf run\n\n");
    if let Some(os) = doc.manifest.get("os").and_then(Value::as_str) {
        if let Some(arch) = doc.manifest.get("arch").and_then(Value::as_str) {
            out.push_str(&format!("Platform: `{os}/{arch}`"));
            if let Some(rounds) = doc.manifest.get("rounds").and_then(Value::as_u64) {
                out.push_str(&format!(", rounds: {rounds}"));
            }
            if let Some(baseline) = doc.manifest.get("baseline").and_then(Value::as_str) {
                out.push_str(&format!(", baseline: `{baseline}`"));
            }
            out.push_str("\n\n");
        }
    }
    out.push_str("| group | case | kernel | status | median ms | p99 ms | n | ratio | volume | area | faces | rss mb | detail |\n");
    out.push_str("|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|\n");
    for row in &doc.rows {
        let median = row
            .median_ns
            .map(|v| format!("{:.4}", v / 1_000_000.0))
            .unwrap_or_default();
        let p99 = row
            .p99_ns
            .map(|v| format!("{:.4}", v / 1_000_000.0))
            .unwrap_or_default();
        let ratio = row.ratio.map(|v| format!("{v:.3}")).unwrap_or_default();
        let volume = row.volume.map(|v| format!("{v:.6}")).unwrap_or_default();
        let area = row.area.map(|v| format!("{v:.6}")).unwrap_or_default();
        let faces = row.faces.map(|v| v.to_string()).unwrap_or_default();
        let rss = row
            .peak_rss_bytes
            .map(|v| format!("{:.2}", v as f64 / (1024.0 * 1024.0)))
            .unwrap_or_default();
        let detail = row.reason.as_deref().unwrap_or("").replace('|', "/");
        out.push_str(&format!(
            "| {} | {} | {} | {} | {median} | {p99} | {} | {ratio} | {volume} | {area} | {faces} | {rss} | {detail} |\n",
            row.group, row.case, row.kernel, row.status, row.n
        ));
    }
    out
}

pub fn render_tsv(doc: &SummaryDoc) -> String {
    let mut out = String::from(
        "group\tcase\tkernel\tstatus\tn\tmedian_ns\tp99_ns\tmin_ns\tmax_ns\tmedian_precopy_ns\tpeak_rss_bytes\tratio\tvolume\tarea\tfaces\tedges\tvertices\treason\n",
    );
    for row in &doc.rows {
        let opt_f = |v: Option<f64>| v.map(|x| x.to_string()).unwrap_or_default();
        let opt_u = |v: Option<u64>| v.map(|x| x.to_string()).unwrap_or_default();
        let opt_n = |v: Option<usize>| v.map(|x| x.to_string()).unwrap_or_default();
        out.push_str(&format!(
            "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\n",
            row.group,
            row.case,
            row.kernel,
            row.status,
            row.n,
            opt_f(row.median_ns),
            opt_f(row.p99_ns),
            opt_u(row.min_ns),
            opt_u(row.max_ns),
            opt_f(row.median_precopy_ns),
            opt_u(row.peak_rss_bytes),
            opt_f(row.ratio),
            opt_f(row.volume),
            opt_f(row.area),
            opt_n(row.faces),
            opt_n(row.edges),
            opt_n(row.vertices),
            row.reason.as_deref().unwrap_or("").replace('\t', " "),
        ));
    }
    out
}

pub fn run(args: &[String]) -> Result<(), String> {
    let mut run_dir: Option<PathBuf> = None;
    let mut format = "md".to_string();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--run" => run_dir = Some(PathBuf::from(take_value(args, &mut i, "--run")?)),
            "--format" => format = take_value(args, &mut i, "--format")?,
            other => return Err(format!("unknown report argument {other}")),
        }
        i += 1;
    }
    let run_dir = run_dir.ok_or_else(|| "report needs --run DIR".to_string())?;
    let text = fs::read_to_string(run_dir.join("summary.json")).map_err(|e| {
        format!(
            "cannot read {}: {e}",
            run_dir.join("summary.json").display()
        )
    })?;
    let doc: SummaryDoc =
        serde_json::from_str(&text).map_err(|e| format!("bad summary.json: {e}"))?;
    match format.as_str() {
        "md" => print!("{}", render_markdown(&doc)),
        "tsv" => print!("{}", render_tsv(&doc)),
        "json" => println!(
            "{}",
            serde_json::to_string_pretty(&doc).map_err(|e| e.to_string())?
        ),
        other => return Err(format!("unknown report format {other}")),
    }
    Ok(())
}
