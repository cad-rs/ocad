//! Synthetic large-assembly benchmark (WP0.12).
//!
//! Builds an in-memory [`ocad_assembly::Assembly`] from a small set of shared
//! part prototypes and nested sub-assembly definitions, expands it, builds a
//! [`ocad_assembly::SpatialIndex`] and runs box/ray queries. Reports structure
//! build, traversal, index build, query and update times plus peak RSS.
//!
//! `--instances N` is the target expanded leaf occurrence count. With
//! `--depth D --fanout F` the tree has `D` sub-assembly levels, each holding
//! `F` child occurrences, and the root holds `ceil(N / F^D)` instances, so the
//! actual expanded count is `ceil(N / F^D) * F^D` (equal to N when N is a
//! multiple of `F^D`). With `--depth 0` the root holds `N` part occurrences
//! directly.

use std::fs::{self, OpenOptions};
use std::io::{BufWriter, Write};
use std::path::PathBuf;
use std::time::Instant;

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_assembly::{Assembly, Bounds, DefinitionId, IndexUpdate, Metadata, Parent, SpatialIndex};
use ocad_math::Similarity3;

use crate::bench_support::{parse_f64, parse_usize, peak_rss_mb};

const DEFAULT_OUT: &str = "temp/assembly-bench/bench.tsv";

struct Options {
    instances: usize,
    prototypes: usize,
    fanout: usize,
    depth: usize,
    queries: usize,
    seed: u64,
    out: PathBuf,
    max_rss_mb: Option<f64>,
    max_structure_ms: Option<f64>,
    max_index_ms: Option<f64>,
    max_visibility_ms: Option<f64>,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            instances: 10_000,
            prototypes: 100,
            fanout: 10,
            depth: 2,
            queries: 1_000,
            seed: 1,
            out: PathBuf::from(DEFAULT_OUT),
            max_rss_mb: None,
            max_structure_ms: None,
            max_index_ms: None,
            max_visibility_ms: None,
        }
    }
}

pub fn run(args: &[String]) -> Result<(), String> {
    let mut options = Options::default();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--instances" => {
                i += 1;
                options.instances = parse_usize(args.get(i), "--instances")?;
            }
            "--prototypes" => {
                i += 1;
                options.prototypes = parse_usize(args.get(i), "--prototypes")?;
            }
            "--fanout" => {
                i += 1;
                options.fanout = parse_usize(args.get(i), "--fanout")?;
            }
            "--depth" => {
                i += 1;
                options.depth = parse_usize(args.get(i), "--depth")?;
            }
            "--queries" => {
                i += 1;
                options.queries = parse_usize(args.get(i), "--queries")?;
            }
            "--seed" => {
                i += 1;
                options.seed = args
                    .get(i)
                    .ok_or_else(|| "--seed needs a value".to_string())?
                    .parse()
                    .map_err(|_| "--seed must be an integer".to_string())?;
            }
            "--out" => {
                i += 1;
                options.out = PathBuf::from(
                    args.get(i)
                        .ok_or_else(|| "--out needs a value".to_string())?,
                );
            }
            "--max-rss-mb" => {
                i += 1;
                options.max_rss_mb = Some(parse_f64(args.get(i), "--max-rss-mb")?);
            }
            "--max-structure-ms" => {
                i += 1;
                options.max_structure_ms = Some(parse_f64(args.get(i), "--max-structure-ms")?);
            }
            "--max-index-ms" => {
                i += 1;
                options.max_index_ms = Some(parse_f64(args.get(i), "--max-index-ms")?);
            }
            "--max-visibility-ms" => {
                i += 1;
                options.max_visibility_ms = Some(parse_f64(args.get(i), "--max-visibility-ms")?);
            }
            other => return Err(format!("unknown assembly-bench argument {other}")),
        }
        i += 1;
    }
    if options.instances == 0 || options.prototypes == 0 || options.fanout == 0 {
        return Err("--instances, --prototypes and --fanout must be positive".to_string());
    }
    if options.depth > 8 {
        return Err("--depth must be at most 8".to_string());
    }

    let structure_start = Instant::now();
    let (mut assembly, expanded, expected_bounds) = generate(&options)?;
    let structure_s = structure_start.elapsed().as_secs_f64();
    let rss_after_structure = peak_rss_mb();

    let traverse_start = Instant::now();
    let mut visited = 0usize;
    assembly
        .visit_placed(|placed| {
            if placed.is_part() {
                visited += 1;
            }
        })
        .map_err(|e| format!("traverse: {e}"))?;
    let bounds = assembly
        .world_bounds()
        .map_err(|e| format!("world bounds: {e}"))?
        .ok_or_else(|| "world bounds missing".to_string())?;
    let traverse_s = traverse_start.elapsed().as_secs_f64();
    if visited != expanded {
        return Err(format!("visited {visited} leaves, expected {expanded}"));
    }
    if (bounds.min - expected_bounds.min).norm() > 1e-6
        || (bounds.max - expected_bounds.max).norm() > 1e-6
    {
        return Err(format!(
            "world bounds mismatch: got {:?}..{:?}, expected {:?}..{:?}",
            bounds.min, bounds.max, expected_bounds.min, expected_bounds.max
        ));
    }

    let index_start = Instant::now();
    let mut index = SpatialIndex::build(&assembly).map_err(|e| format!("index: {e}"))?;
    let index_s = index_start.elapsed().as_secs_f64();
    if index.len() != expanded {
        return Err(format!(
            "index has {} entries, expected {expanded}",
            index.len()
        ));
    }
    let rss_after_index = peak_rss_mb();

    let query_start = Instant::now();
    let (box_hits, ray_hits) = run_queries(&index, &bounds, options.queries, options.seed);
    let query_s = query_start.elapsed().as_secs_f64();

    let update_start = Instant::now();
    let update = index
        .update(&assembly)
        .map_err(|e| format!("update: {e}"))?;
    let update_s = update_start.elapsed().as_secs_f64();
    if update != IndexUpdate::UpToDate {
        return Err(format!("unchanged index update returned {update:?}"));
    }

    let visibility_start = Instant::now();
    let root = assembly
        .root_instances()
        .first()
        .copied()
        .ok_or_else(|| "assembly has no root occurrences".to_string())?;
    assembly
        .set_instance_visible(root, false)
        .map_err(|e| format!("hide root: {e}"))?;
    let visibility_update = index
        .update(&assembly)
        .map_err(|e| format!("visibility update: {e}"))?;
    let visibility_s = visibility_start.elapsed().as_secs_f64();
    if visibility_update != IndexUpdate::Refitted {
        return Err(format!(
            "visibility index update returned {visibility_update:?}"
        ));
    }
    if index.visible_len() >= index.len() {
        return Err(format!(
            "hiding root did not reduce visible entries: visible={} total={}",
            index.visible_len(),
            index.len()
        ));
    }
    let peak_rss = rss_after_index.max(rss_after_structure).max(peak_rss_mb());

    let stored_instances = assembly.instance_count();
    let stored_definitions = assembly.definition_count();
    let row = format!(
        "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{:.6}\t{}\t{}\t{:.1}\t{:.6}",
        options.instances,
        options.prototypes,
        options.depth,
        options.fanout,
        stored_definitions,
        stored_instances,
        expanded,
        options.queries,
        structure_s,
        traverse_s,
        index_s,
        query_s,
        update_s,
        box_hits,
        ray_hits,
        peak_rss,
        visibility_s
    );
    if let Some(parent) = options.out.parent()
        && !parent.as_os_str().is_empty()
    {
        fs::create_dir_all(parent).map_err(|e| format!("create {}: {e}", parent.display()))?;
    }
    let is_new = !options.out.exists();
    let mut report = BufWriter::new(
        OpenOptions::new()
            .create(true)
            .append(true)
            .open(&options.out)
            .map_err(|e| format!("open {}: {e}", options.out.display()))?,
    );
    if is_new {
        writeln!(
            report,
            "target_instances\tprototypes\tdepth\tfanout\tstored_definitions\tstored_instances\texpanded_instances\tqueries\tstructure_s\ttraverse_s\tindex_s\tquery_s\tupdate_s\tbox_hits\tray_hits\tpeak_rss_mb\tvisibility_update_s"
        )
        .map_err(|e| format!("write report: {e}"))?;
    }
    writeln!(report, "{row}").map_err(|e| format!("write report: {e}"))?;
    report.flush().map_err(|e| format!("flush report: {e}"))?;

    println!(
        "assembly-bench: prototypes={} depth={} fanout={} stored_defs={} stored_instances={} expanded={} structure={structure_s:.4}s traverse={traverse_s:.4}s index={index_s:.4}s query={query_s:.4}s update={update_s:.4}s visibility_update={visibility_s:.4}s box_hits={box_hits} ray_hits={ray_hits} peak_rss={peak_rss:.1} MB",
        options.prototypes,
        options.depth,
        options.fanout,
        stored_definitions,
        stored_instances,
        expanded
    );
    println!("wrote {}", options.out.display());

    if let Some(max) = options.max_rss_mb
        && peak_rss > max
    {
        return Err(format!(
            "peak RSS {peak_rss:.1} MB is above the {max:.1} MB gate"
        ));
    }
    if let Some(max) = options.max_structure_ms
        && structure_s * 1000.0 > max
    {
        return Err(format!(
            "structure build {:.1} ms is above the {max:.1} ms gate",
            structure_s * 1000.0
        ));
    }
    if let Some(max) = options.max_index_ms
        && index_s * 1000.0 > max
    {
        return Err(format!(
            "spatial index build {:.1} ms is above the {max:.1} ms gate",
            index_s * 1000.0
        ));
    }
    if let Some(max) = options.max_visibility_ms
        && visibility_s * 1000.0 > max
    {
        return Err(format!(
            "visibility update {:.1} ms is above the {max:.1} ms gate",
            visibility_s * 1000.0
        ));
    }
    Ok(())
}

fn grid_offset(index: usize) -> Similarity3 {
    const SIDE: usize = 16;
    let x = (index % SIDE) as f64 * 2.0;
    let y = ((index / SIDE) % SIDE) as f64 * 2.0;
    let z = (index / (SIDE * SIDE)) as f64 * 2.0;
    Similarity3::new(Matrix3::identity(), Vector3::new(x, y, z), 1.0)
}

fn unit_bounds() -> Bounds {
    Bounds::new(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0))
}

fn generate(options: &Options) -> Result<(Assembly, usize, Bounds), String> {
    let mut assembly = Assembly::new(format!(
        "assembly-bench-{}-p{}-d{}-f{}",
        options.instances, options.prototypes, options.depth, options.fanout
    ));
    let mut prototypes: Vec<DefinitionId> = Vec::with_capacity(options.prototypes);
    for index in 0..options.prototypes {
        let definition = assembly
            .add_part(Metadata::named(format!("part_{index}")).with_number(format!("P-{index:06}")))
            .map_err(|e| format!("add part: {e}"))?;
        assembly
            .set_part_bounds(definition, unit_bounds())
            .map_err(|e| format!("set bounds: {e}"))?;
        prototypes.push(definition);
    }

    let mut max_root = [0.0f64; 3];
    let mut max_child = [0.0f64; 3];
    let expanded;
    let mut max_sum = [0.0f64; 3];
    if options.depth == 0 {
        expanded = options.instances;
        for k in 0..options.instances {
            let transform = grid_offset(k);
            max_root = [
                max_root[0].max(transform.translation.x),
                max_root[1].max(transform.translation.y),
                max_root[2].max(transform.translation.z),
            ];
            assembly
                .place(Parent::Root, prototypes[k % prototypes.len()], transform)
                .map_err(|e| format!("place root: {e}"))?;
        }
        max_sum = max_root;
    } else {
        let leaves_per_top = options
            .fanout
            .checked_pow(options.depth as u32)
            .ok_or_else(|| "fanout^depth overflows".to_string())?;
        let root_count = options.instances.div_ceil(leaves_per_top).max(1);
        expanded = root_count
            .checked_mul(leaves_per_top)
            .ok_or_else(|| "expanded instance count overflows".to_string())?;
        let mut levels: Vec<DefinitionId> = Vec::with_capacity(options.depth);
        for level in 0..options.depth {
            let definition = assembly
                .add_subassembly(Metadata::named(format!("level_{level}")))
                .map_err(|e| format!("add subassembly: {e}"))?;
            levels.push(definition);
        }
        for (level, &definition) in levels.iter().enumerate() {
            for k in 0..options.fanout {
                let transform = grid_offset(k);
                max_child = [
                    max_child[0].max(transform.translation.x),
                    max_child[1].max(transform.translation.y),
                    max_child[2].max(transform.translation.z),
                ];
                let child = if level == 0 {
                    prototypes[k % prototypes.len()]
                } else {
                    levels[level - 1]
                };
                assembly
                    .place(Parent::Definition(definition), child, transform)
                    .map_err(|e| format!("place child: {e}"))?;
            }
        }
        let top = levels[options.depth - 1];
        for k in 0..root_count {
            let transform = grid_offset(k);
            max_root = [
                max_root[0].max(transform.translation.x),
                max_root[1].max(transform.translation.y),
                max_root[2].max(transform.translation.z),
            ];
            assembly
                .place(Parent::Root, top, transform)
                .map_err(|e| format!("place root: {e}"))?;
        }
        for axis in 0..3 {
            max_sum[axis] = max_root[axis] + options.depth as f64 * max_child[axis];
        }
    }
    let expected_bounds = Bounds::new(
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(max_sum[0] + 1.0, max_sum[1] + 1.0, max_sum[2] + 1.0),
    );
    Ok((assembly, expanded, expected_bounds))
}

fn run_queries(index: &SpatialIndex, bounds: &Bounds, queries: usize, seed: u64) -> (usize, usize) {
    let span = bounds.max - bounds.min;
    let mut state = seed ^ 0xD1B5_4A32_D192_ED03;
    let mut next = || {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        ((state >> 11) as f64) / ((1u64 << 53) as f64)
    };
    let mut box_hits = 0usize;
    let mut ray_hits = 0usize;
    let mut box_buffer = Vec::new();
    let box_size = Vector3::new(
        (span.x * 0.01).max(2.0),
        (span.y * 0.01).max(2.0),
        (span.z * 0.01).max(2.0),
    );
    for _ in 0..queries {
        let x = bounds.min.x + next() * span.x.max(1.0);
        let y = bounds.min.y + next() * span.y.max(1.0);
        let z = bounds.min.z + next() * span.z.max(1.0);
        let query = Bounds::new(
            Point3::new(x, y, z),
            Point3::new(x + box_size.x, y + box_size.y, z + box_size.z),
        );
        index.query_bounds_into(&query, &mut box_buffer);
        box_hits += box_buffer.len();

        let origin = Point3::new(bounds.max.x + 1.0, bounds.min.y + 0.5, bounds.min.z + 0.5);
        let direction = Vector3::new(-1.0, 0.0, 0.0);
        ray_hits += index.query_ray(origin, direction).len();
    }
    (box_hits, ray_hits)
}
