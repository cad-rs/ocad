//! Large-file STEP throughput and peak-memory benchmark.
//!
//! Generates a synthetic AP214 document of the requested size, streams it
//! through the incremental parser and geometry mapper, then streams the
//! preserved document back out. Reports wall time, throughput and peak RSS
//! so a 500 MB run can be compared against earlier revisions.

use std::fs::{self, File};
use std::io::{BufReader, BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use std::time::Instant;

use ocad_math::Tolerances;
use ocad_step::{Driver, GeometryMapper, StepWriteOptions};

use crate::bench_support::peak_rss_mb;

const DEFAULT_DIR: &str = "temp/step-bench";

pub fn run(args: &[String]) -> Result<(), String> {
    let mut size_mb = 50usize;
    let mut dir = PathBuf::from(DEFAULT_DIR);
    let mut out: Option<PathBuf> = None;
    let mut keep = false;
    let mut min_mb_s: Option<f64> = None;
    let mut max_rss_mb: Option<f64> = None;
    let mut heavy = false;
    let mut build_bodies = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--size-mb" => {
                i += 1;
                size_mb = args
                    .get(i)
                    .ok_or_else(|| "--size-mb needs a value".to_string())?
                    .parse()
                    .map_err(|_| "--size-mb must be an integer".to_string())?;
            }
            "--dir" => {
                i += 1;
                dir = PathBuf::from(
                    args.get(i)
                        .ok_or_else(|| "--dir needs a value".to_string())?,
                );
            }
            "--out" => {
                i += 1;
                out = Some(PathBuf::from(
                    args.get(i)
                        .ok_or_else(|| "--out needs a value".to_string())?,
                ));
            }
            "--keep" => keep = true,
            "--profile" => {
                i += 1;
                match args.get(i).map(String::as_str) {
                    Some("points") => heavy = false,
                    Some("heavy") => heavy = true,
                    _ => return Err("--profile must be points or heavy".to_string()),
                }
            }
            "--heavy" => heavy = true,
            "--bodies" => build_bodies = true,
            "--min-mb-s" => {
                i += 1;
                min_mb_s = Some(
                    args.get(i)
                        .ok_or_else(|| "--min-mb-s needs a value".to_string())?
                        .parse()
                        .map_err(|_| "--min-mb-s must be a number".to_string())?,
                );
            }
            "--max-rss-mb" => {
                i += 1;
                max_rss_mb = Some(
                    args.get(i)
                        .ok_or_else(|| "--max-rss-mb needs a value".to_string())?
                        .parse()
                        .map_err(|_| "--max-rss-mb must be a number".to_string())?,
                );
            }
            other => return Err(format!("unknown step-bench argument {other}")),
        }
        i += 1;
    }
    if size_mb == 0 {
        return Err("--size-mb must be positive".to_string());
    }
    fs::create_dir_all(&dir).map_err(|e| format!("create {}: {e}", dir.display()))?;
    let path = dir.join(if heavy {
        format!("heavy_{size_mb}mb.step")
    } else {
        format!("synthetic_{size_mb}mb.step")
    });
    if !path.exists() {
        if heavy {
            let layout = crate::step_bench_heavy::generate(&path, size_mb)?;
            println!("step-bench {layout}");
        } else {
            generate(&path, size_mb)?;
        }
    }
    let file_size = fs::metadata(&path)
        .map_err(|e| format!("stat {}: {e}", path.display()))?
        .len();
    let size_mb_f = file_size as f64 / (1024.0 * 1024.0);

    let parse_start = Instant::now();
    let mut driver = Driver::new();
    let mut mapper = GeometryMapper::new();
    let mut input = BufReader::with_capacity(
        1 << 20,
        File::open(&path).map_err(|e| format!("open {}: {e}", path.display()))?,
    );
    let mut buf = vec![0u8; 1 << 20];
    loop {
        let read = input.read(&mut buf).map_err(|e| format!("read: {e}"))?;
        if read == 0 {
            break;
        }
        driver
            .feed(&buf[..read], &mut mapper)
            .map_err(|e| format!("parse: {e}"))?;
    }
    driver
        .finish(&mut mapper)
        .map_err(|e| format!("parse: {e}"))?;
    let file = mapper.finalize().map_err(|e| format!("map: {e}"))?;
    let parse_s = parse_start.elapsed().as_secs_f64();
    let parse_mb_s = if parse_s > 0.0 {
        size_mb_f / parse_s
    } else {
        0.0
    };
    let rss_after_parse = peak_rss_mb();
    if heavy {
        let assembly = file.assembly();
        println!(
            "step-bench heavy: entities={} faces={} solids={} products={} occurrences={} pmi_dimensions={} pmi_tolerances={}",
            file.entities.len(),
            file.faces.len(),
            file.solids.len(),
            assembly.products.len(),
            assembly.occurrences.len(),
            file.pmi.dimensions.len(),
            file.pmi.geometric_tolerances.len()
        );
    }
    if build_bodies {
        let start = Instant::now();
        let tolerances = Tolerances::spike();
        let mut built = 0usize;
        let mut failed = 0usize;
        for solid in &file.solids {
            match ocad_step::solid_body(&file, solid.id, &tolerances) {
                Ok(_) => built += 1,
                Err(_) => failed += 1,
            }
        }
        println!(
            "step-bench bodies: solids={} built={} failed={} time={:.3}s",
            file.solids.len(),
            built,
            failed,
            start.elapsed().as_secs_f64()
        );
    }

    let write_path = dir.join(if heavy {
        format!("heavy_{size_mb}mb.out.step")
    } else {
        format!("synthetic_{size_mb}mb.out.step")
    });
    let write_start = Instant::now();
    let output = BufWriter::with_capacity(
        1 << 20,
        File::create(&write_path).map_err(|e| format!("create {}: {e}", write_path.display()))?,
    );
    let mut writer = CountingWriter {
        inner: output,
        bytes: 0,
    };
    ocad_step::stream_document(&file, &StepWriteOptions::default(), |chunk| {
        writer
            .write_all(chunk.as_bytes())
            .map_err(|e| ocad_step::WriteError::Io(e.to_string()))
    })
    .map_err(|e| format!("write: {e}"))?;
    writer.flush().map_err(|e| format!("flush: {e}"))?;
    let write_s = write_start.elapsed().as_secs_f64();
    let write_mb_s = if write_s > 0.0 {
        size_mb_f / write_s
    } else {
        0.0
    };
    let peak_rss = peak_rss_mb();

    let row = format!(
        "{size_mb_f:.1}\t{}\t{parse_s:.3}\t{parse_mb_s:.1}\t{write_s:.3}\t{write_mb_s:.1}\t{peak_rss:.1}\t{}",
        file.entities.len(),
        path.display()
    );
    let out_path = out.unwrap_or_else(|| dir.join("bench.tsv"));
    let is_new = !out_path.exists();
    let mut report = BufWriter::new(
        fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(&out_path)
            .map_err(|e| format!("open {}: {e}", out_path.display()))?,
    );
    if is_new {
        writeln!(
            report,
            "size_mb\tentities\tparse_s\tparse_mb_s\twrite_s\twrite_mb_s\tpeak_rss_mb\tfile"
        )
        .map_err(|e| format!("write report: {e}"))?;
    }
    writeln!(report, "{row}").map_err(|e| format!("write report: {e}"))?;
    report.flush().map_err(|e| format!("flush report: {e}"))?;

    println!(
        "step-bench: size={size_mb_f:.1} MB entities={} parse={parse_s:.3}s ({parse_mb_s:.1} MB/s) parse_rss={rss_after_parse:.1} MB write={write_s:.3}s ({write_mb_s:.1} MB/s) peak_rss={peak_rss:.1} MB",
        file.entities.len()
    );
    println!("wrote {}", out_path.display());
    if !keep {
        let _ = fs::remove_file(&path);
        let _ = fs::remove_file(&write_path);
    }
    if let Some(min) = min_mb_s {
        if parse_mb_s < min {
            return Err(format!(
                "parse throughput {parse_mb_s:.1} MB/s is below the {min:.1} MB/s gate"
            ));
        }
    }
    if let Some(max) = max_rss_mb {
        if peak_rss > max {
            return Err(format!(
                "peak RSS {peak_rss:.1} MB is above the {max:.1} MB gate"
            ));
        }
    }
    let _ = rss_after_parse;
    Ok(())
}

fn generate(path: &Path, size_mb: usize) -> Result<(), String> {
    let target = size_mb as u64 * 1024 * 1024;
    let mut out = BufWriter::with_capacity(
        1 << 20,
        File::create(path).map_err(|e| format!("create {}: {e}", path.display()))?,
    );
    let header = "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('bench'),'2;1');\n\
                  FILE_NAME('bench.step','2026-12-21T00:00:00',(''),(''),'ocad','ocad','');\n\
                  FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 3 1 1 }'));\n\
                  ENDSEC;\nDATA;\n";
    out.write_all(header.as_bytes())
        .map_err(|e| format!("write: {e}"))?;
    let mut written = header.len() as u64;
    let footer = "ENDSEC;\nEND-ISO-10303-21;\n";
    let mut id = 1u64;
    let mut chunk = String::with_capacity(1 << 20);
    while written + (footer.len() as u64) < target {
        chunk.clear();
        while chunk.len() < (1 << 20) {
            let x = (id % 1000) as f64 * 0.001;
            let y = ((id / 1000) % 1000) as f64 * 0.001;
            let z = ((id / 1_000_000) % 1000) as f64 * 0.001;
            use std::fmt::Write as _;
            let _ = writeln!(chunk, "#{id}=CARTESIAN_POINT('',({x:.6},{y:.6},{z:.6}));");
            id += 1;
        }
        out.write_all(chunk.as_bytes())
            .map_err(|e| format!("write: {e}"))?;
        written += chunk.len() as u64;
    }
    out.write_all(footer.as_bytes())
        .map_err(|e| format!("write: {e}"))?;
    out.flush().map_err(|e| format!("flush: {e}"))?;
    Ok(())
}

struct CountingWriter<W: Write> {
    inner: W,
    bytes: u64,
}

impl<W: Write> Write for CountingWriter<W> {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        let n = self.inner.write(buf)?;
        self.bytes += n as u64;
        Ok(n)
    }

    fn flush(&mut self) -> std::io::Result<()> {
        self.inner.flush()
    }
}
