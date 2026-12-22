//! End-to-end large STEP assembly benchmark (L-04/L-05).
//!
//! Generates a deterministic synthetic AP214 assembly with shared part
//! prototypes and one placement per occurrence, then measures the full
//! streaming pipeline: structure-only streaming read, selective geometry
//! load for a subset of prototypes, spatial index build/query/update, and
//! peak RSS. Reports a TSV row and optional regression gates.

use std::fmt::Write as _;
use std::fs::{self, File, OpenOptions};
use std::io::{BufWriter, Read, Write};
use std::path::{Path, PathBuf};
use std::time::Instant;

use nalgebra::{Point3, Vector3};
use ocad_assembly::{Bounds, IndexUpdate, SpatialIndex};
use ocad_math::Tolerances;
use ocad_step::{StepAssemblyStreamError, StepChunkSource, StepError, read_step_assembly_stream};

use crate::bench_support::{parse_f64, parse_usize, peak_rss_mb};

const DEFAULT_DIR: &str = "temp/assembly-bench";
const GRID_SIDE: usize = 16;
const GRID_STEP: f64 = 2.0;
const ROOT_DEFINITION: u64 = 5;
const ROOT_REPRESENTATION: u64 = 8;
const PROTOTYPE_FIRST_ID: u64 = 13;
const PROTOTYPE_STRIDE: u64 = 12;
const OCCURRENCE_STRIDE: u64 = 7;

struct Options {
    instances: usize,
    prototypes: usize,
    load_prototypes: usize,
    queries: usize,
    chunk_kb: usize,
    dir: PathBuf,
    out: Option<PathBuf>,
    keep: bool,
    max_rss_mb: Option<f64>,
    max_structure_ms: Option<f64>,
    max_geometry_ms: Option<f64>,
    max_index_ms: Option<f64>,
}

impl Default for Options {
    fn default() -> Self {
        Self {
            instances: 5_000,
            prototypes: 100,
            load_prototypes: 4,
            queries: 200,
            chunk_kb: 64,
            dir: PathBuf::from(DEFAULT_DIR),
            out: None,
            keep: false,
            max_rss_mb: None,
            max_structure_ms: None,
            max_geometry_ms: None,
            max_index_ms: None,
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
            "--load-prototypes" => {
                i += 1;
                options.load_prototypes = parse_usize(args.get(i), "--load-prototypes")?;
            }
            "--queries" => {
                i += 1;
                options.queries = parse_usize(args.get(i), "--queries")?;
            }
            "--chunk-kb" => {
                i += 1;
                options.chunk_kb = parse_usize(args.get(i), "--chunk-kb")?;
            }
            "--dir" => {
                i += 1;
                options.dir = PathBuf::from(
                    args.get(i)
                        .ok_or_else(|| "--dir needs a value".to_string())?,
                );
            }
            "--out" => {
                i += 1;
                options.out = Some(PathBuf::from(
                    args.get(i)
                        .ok_or_else(|| "--out needs a value".to_string())?,
                ));
            }
            "--keep" => options.keep = true,
            "--max-rss-mb" => {
                i += 1;
                options.max_rss_mb = Some(parse_f64(args.get(i), "--max-rss-mb")?);
            }
            "--max-structure-ms" => {
                i += 1;
                options.max_structure_ms = Some(parse_f64(args.get(i), "--max-structure-ms")?);
            }
            "--max-geometry-ms" => {
                i += 1;
                options.max_geometry_ms = Some(parse_f64(args.get(i), "--max-geometry-ms")?);
            }
            "--max-index-ms" => {
                i += 1;
                options.max_index_ms = Some(parse_f64(args.get(i), "--max-index-ms")?);
            }
            other => return Err(format!("unknown step-assembly-bench argument {other}")),
        }
        i += 1;
    }
    if options.instances == 0 || options.prototypes == 0 {
        return Err("--instances and --prototypes must be positive".to_string());
    }
    if options.prototypes > options.instances {
        return Err("--prototypes must not exceed --instances".to_string());
    }
    if options.load_prototypes == 0 || options.load_prototypes > options.prototypes {
        return Err("--load-prototypes must be in 1..=prototypes".to_string());
    }
    if options.chunk_kb == 0 {
        return Err("--chunk-kb must be positive".to_string());
    }

    fs::create_dir_all(&options.dir)
        .map_err(|e| format!("create {}: {e}", options.dir.display()))?;
    let path = options.dir.join(format!(
        "assembly_e2e_{}i_{}p.step",
        options.instances, options.prototypes
    ));
    let layout = if path.exists() {
        layout_for(options.prototypes)
    } else {
        generate(&path, options.instances, options.prototypes)?
    };
    let file_size = fs::metadata(&path)
        .map_err(|e| format!("stat {}: {e}", path.display()))?
        .len();
    let file_mb = file_size as f64 / (1024.0 * 1024.0);
    let mut source = FileChunkSource::new(path.clone(), options.chunk_kb << 10);

    let structure_start = Instant::now();
    let mut step = read_step_assembly_stream(&mut source, &Tolerances::spike())
        .map_err(|e| format!("structure stream: {e}"))?;
    let structure_s = structure_start.elapsed().as_secs_f64();
    let peak_rss_structure = peak_rss_mb();

    validate_structure(&step, &layout, options.instances)?;

    let selected_definitions: Vec<u64> = layout
        .prototype_definitions
        .iter()
        .take(options.load_prototypes)
        .copied()
        .collect();
    let geometry_start = Instant::now();
    let loaded_bodies = step
        .load_definitions_geometry_stream(&mut source, &selected_definitions, &Tolerances::spike())
        .map_err(|e| format!("geometry stream: {e}"))?;
    let geometry_s = geometry_start.elapsed().as_secs_f64();
    let peak_rss_geometry = peak_rss_mb();
    if loaded_bodies != options.load_prototypes {
        return Err(format!(
            "expected {} bodies, loaded {loaded_bodies}",
            options.load_prototypes
        ));
    }
    let expected_bounds = expected_world_bounds(
        options.instances,
        options.prototypes,
        options.load_prototypes,
        &layout.prototype_lengths,
    );
    validate_geometry(&step, &layout, options.load_prototypes, expected_bounds)?;

    let index_start = Instant::now();
    let mut index =
        SpatialIndex::build(step.assembly()).map_err(|e| format!("spatial index: {e}"))?;
    let index_s = index_start.elapsed().as_secs_f64();
    let expected_entries = (options.instances / options.prototypes) * options.load_prototypes
        + (options.instances % options.prototypes).min(options.load_prototypes);
    if index.len() != expected_entries {
        return Err(format!(
            "expected {expected_entries} indexed entries, got {}",
            index.len()
        ));
    }
    let index_bounds = index
        .bounds()
        .ok_or_else(|| "spatial index has no bounds".to_string())?;
    let expected = expected_bounds.ok_or_else(|| "expected bounds missing".to_string())?;
    if (index_bounds.min - expected.min).norm() > 1e-9
        || (index_bounds.max - expected.max).norm() > 1e-9
    {
        return Err(format!(
            "index bounds {:?}..{:?}, expected {:?}..{:?}",
            index_bounds.min, index_bounds.max, expected.min, expected.max
        ));
    }

    let query_start = Instant::now();
    let (box_hits, ray_hits) = run_queries(&index, &options, &layout.prototype_lengths)?;
    let query_s = query_start.elapsed().as_secs_f64();
    let update_start = Instant::now();
    let update = index
        .update(step.assembly())
        .map_err(|e| format!("spatial update: {e}"))?;
    let update_s = update_start.elapsed().as_secs_f64();
    if update != IndexUpdate::UpToDate {
        return Err(format!(
            "expected UpToDate after clean read, got {update:?}"
        ));
    }
    let peak_rss = peak_rss_mb();
    let stored_definitions = step.assembly().definition_count();
    let stored_instances = step.assembly().instance_count();

    let row = format!(
        "{file_mb:.2}\t{}\t{}\t{}\t{}\t{}\t{}\t{structure_s:.4}\t{geometry_s:.4}\t{index_s:.4}\t{query_s:.4}\t{update_s:.4}\t{loaded_bodies}\t{}\t{box_hits}\t{ray_hits}\t{peak_rss_structure:.1}\t{peak_rss_geometry:.1}\t{peak_rss:.1}\t{}\t{}",
        options.prototypes,
        options.instances,
        options.load_prototypes,
        stored_definitions,
        stored_instances,
        options.queries,
        index.len(),
        source.passes,
        path.display()
    );
    let out_path = options
        .out
        .unwrap_or_else(|| options.dir.join("step-e2e.tsv"));
    let is_new = !out_path.exists();
    let mut report = BufWriter::new(
        OpenOptions::new()
            .create(true)
            .append(true)
            .open(&out_path)
            .map_err(|e| format!("open {}: {e}", out_path.display()))?,
    );
    if is_new {
        writeln!(
            report,
            "file_mb\tprototypes\tinstances\tloaded_prototypes\tstored_definitions\tstored_instances\tqueries\tstructure_s\tgeometry_s\tindex_s\tquery_s\tupdate_s\tloaded_bodies\tindex_entries\tbox_hits\tray_hits\tpeak_rss_structure_mb\tpeak_rss_geometry_mb\tpeak_rss_mb\tpasses\tfile"
        )
        .map_err(|e| format!("write report: {e}"))?;
    }
    writeln!(report, "{row}").map_err(|e| format!("write report: {e}"))?;
    report.flush().map_err(|e| format!("flush report: {e}"))?;

    println!(
        "step-assembly-bench: file={file_mb:.2} MB prototypes={} instances={} loaded={} passes={} structure={structure_s:.4}s geometry={geometry_s:.4}s index={index_s:.4}s query={query_s:.4}s update={update_s:.4}s bodies={loaded_bodies} entries={} peak_rss={peak_rss:.1} MB",
        options.prototypes,
        options.instances,
        options.load_prototypes,
        source.passes,
        index.len()
    );
    println!("wrote {}", out_path.display());
    if !options.keep {
        let _ = fs::remove_file(&path);
    }
    if let Some(limit) = options.max_rss_mb
        && peak_rss > limit
    {
        return Err(format!(
            "peak RSS {peak_rss:.1} MB is above the {limit:.1} MB gate"
        ));
    }
    if let Some(limit) = options.max_structure_ms
        && structure_s * 1000.0 > limit
    {
        return Err(format!(
            "structure time {:.1} ms is above the {limit:.1} ms gate",
            structure_s * 1000.0
        ));
    }
    if let Some(limit) = options.max_geometry_ms
        && geometry_s * 1000.0 > limit
    {
        return Err(format!(
            "geometry time {:.1} ms is above the {limit:.1} ms gate",
            geometry_s * 1000.0
        ));
    }
    if let Some(limit) = options.max_index_ms
        && index_s * 1000.0 > limit
    {
        return Err(format!(
            "index time {:.1} ms is above the {limit:.1} ms gate",
            index_s * 1000.0
        ));
    }
    Ok(())
}

struct FileChunkSource {
    path: PathBuf,
    chunk_bytes: usize,
    passes: usize,
}

impl FileChunkSource {
    fn new(path: PathBuf, chunk_bytes: usize) -> Self {
        Self {
            path,
            chunk_bytes,
            passes: 0,
        }
    }
}

impl StepChunkSource for FileChunkSource {
    fn feed_chunks(
        &mut self,
        feed: &mut dyn FnMut(&[u8]) -> Result<(), StepError>,
    ) -> Result<(), StepAssemblyStreamError> {
        let mut file = File::open(&self.path).map_err(|e| {
            StepAssemblyStreamError::Source(format!("open {}: {e}", self.path.display()))
        })?;
        let mut buffer = vec![0u8; self.chunk_bytes];
        loop {
            let read = file.read(&mut buffer).map_err(|e| {
                StepAssemblyStreamError::Source(format!("read {}: {e}", self.path.display()))
            })?;
            if read == 0 {
                break;
            }
            feed(&buffer[..read])?;
        }
        self.passes += 1;
        Ok(())
    }
}

struct GeneratedLayout {
    root_definition: u64,
    prototype_definitions: Vec<u64>,
    prototype_representations: Vec<u64>,
    prototype_lengths: Vec<f64>,
}

fn prototype_length(index: usize) -> f64 {
    1.0 + (index % 8) as f64
}

fn layout_for(prototypes: usize) -> GeneratedLayout {
    let ids = || 0..prototypes;
    GeneratedLayout {
        root_definition: ROOT_DEFINITION,
        prototype_definitions: ids()
            .map(|p| PROTOTYPE_FIRST_ID + p as u64 * PROTOTYPE_STRIDE + 2)
            .collect(),
        prototype_representations: ids()
            .map(|p| PROTOTYPE_FIRST_ID + p as u64 * PROTOTYPE_STRIDE + 5)
            .collect(),
        prototype_lengths: ids().map(prototype_length).collect(),
    }
}

fn grid_position(index: usize) -> (f64, f64, f64) {
    let x = ((index % GRID_SIDE) as f64) * GRID_STEP;
    let y = (((index / GRID_SIDE) % GRID_SIDE) as f64) * GRID_STEP;
    let z = ((index / (GRID_SIDE * GRID_SIDE)) as f64) * GRID_STEP;
    (x, y, z)
}

fn generate(path: &Path, instances: usize, prototypes: usize) -> Result<GeneratedLayout, String> {
    let layout = layout_for(prototypes);
    let file = File::create(path).map_err(|e| format!("create {}: {e}", path.display()))?;
    let mut out = BufWriter::with_capacity(1 << 20, file);
    let mut buf = String::with_capacity(1 << 16);
    buf.push_str(
        "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('assembly bench'),'2;1');\n\
         FILE_NAME('assembly.step','2026-12-21T00:00:00',(''),(''),'ocad','ocad','');\n\
         FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 3 1 1 }'));\n\
         ENDSEC;\nDATA;\n",
    );
    let _ = write!(
        buf,
        "#1=APPLICATION_CONTEXT('core data for automotive mechanical design processes');\n\
         #2=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#1);\n\
         #3=PRODUCT('assembly','assembly','',(#1));\n\
         #4=PRODUCT_DEFINITION_FORMATION('','',#3);\n\
         #{ROOT_DEFINITION}=PRODUCT_DEFINITION('design','',#4,#2);\n\
         #6=PRODUCT_DEFINITION_SHAPE('','',#{ROOT_DEFINITION});\n\
         #7=SHAPE_DEFINITION_REPRESENTATION(#6,#{ROOT_REPRESENTATION});\n\
         #{ROOT_REPRESENTATION}=SHAPE_REPRESENTATION('',(),#2);\n\
         #9=DIRECTION('',(0.,0.,1.));\n\
         #10=DIRECTION('',(1.,0.,0.));\n\
         #11=CARTESIAN_POINT('',(0.,0.,0.));\n\
         #12=AXIS2_PLACEMENT_3D('',#11,#9,#10);\n"
    );
    for (p, (&definition, &rep)) in layout
        .prototype_definitions
        .iter()
        .zip(&layout.prototype_representations)
        .enumerate()
    {
        let base = PROTOTYPE_FIRST_ID + p as u64 * PROTOTYPE_STRIDE;
        let product = base;
        let formation = base + 1;
        let shape = definition + 1;
        let sdr = definition + 2;
        let geom_set = rep + 1;
        let trimmed = rep + 2;
        let line = rep + 3;
        let vector = rep + 4;
        let direction = rep + 5;
        let point = rep + 6;
        let length = layout.prototype_lengths[p];
        let _ = writeln!(
            buf,
            "#{product}=PRODUCT('P{p:05}','part_{p:05}','',(#1));\n\
             #{formation}=PRODUCT_DEFINITION_FORMATION('','',#{product});\n\
             #{definition}=PRODUCT_DEFINITION('design','',#{formation},#2);\n\
             #{shape}=PRODUCT_DEFINITION_SHAPE('','',#{definition});\n\
             #{sdr}=SHAPE_DEFINITION_REPRESENTATION(#{shape},#{rep});\n\
             #{rep}=SHAPE_REPRESENTATION('',(#{geom_set}),#2);\n\
             #{geom_set}=GEOMETRIC_SET('',(#{trimmed}));\n\
             #{trimmed}=TRIMMED_CURVE('',#{line},(0.),({length:.1}),.T.,.PARAMETER.);\n\
             #{line}=LINE('',#{point},#{vector});\n\
             #{vector}=VECTOR('',#{direction},1.);\n\
             #{direction}=DIRECTION('',(1.,0.,0.));\n\
             #{point}=CARTESIAN_POINT('',(0.,0.,0.));"
        );
        if buf.len() >= (1 << 15) {
            out.write_all(buf.as_bytes())
                .map_err(|e| format!("write {}: {e}", path.display()))?;
            buf.clear();
        }
    }
    let first_occurrence_id = PROTOTYPE_FIRST_ID + prototypes as u64 * PROTOTYPE_STRIDE;
    for i in 0..instances {
        let p = i % prototypes;
        let part_definition = layout.prototype_definitions[p];
        let part_rep = layout.prototype_representations[p];
        let (gx, gy, gz) = grid_position(i);
        let base = first_occurrence_id + i as u64 * OCCURRENCE_STRIDE;
        let usage = base;
        let shape = base + 1;
        let point = base + 2;
        let frame = base + 3;
        let transform = base + 4;
        let relationship = base + 5;
        let cdsr = base + 6;
        let _ = writeln!(
            buf,
            "#{usage}=NEXT_ASSEMBLY_USAGE_OCCURRENCE('{i}','p{p}_{i}','',#{ROOT_DEFINITION},#{part_definition},$);\n\
             #{shape}=PRODUCT_DEFINITION_SHAPE('Placement','',#{usage});\n\
             #{point}=CARTESIAN_POINT('',({gx:.1},{gy:.1},{gz:.1}));\n\
             #{frame}=AXIS2_PLACEMENT_3D('',#{point},#9,#10);\n\
             #{transform}=ITEM_DEFINED_TRANSFORMATION('','',#12,#{frame});\n\
             #{relationship}=( REPRESENTATION_RELATIONSHIP('','',#{part_rep},#{ROOT_REPRESENTATION}) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{transform}) SHAPE_REPRESENTATION_RELATIONSHIP() );\n\
             #{cdsr}=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{relationship},#{shape});"
        );
        if buf.len() >= (1 << 15) {
            out.write_all(buf.as_bytes())
                .map_err(|e| format!("write {}: {e}", path.display()))?;
            buf.clear();
        }
    }
    buf.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
    out.write_all(buf.as_bytes())
        .map_err(|e| format!("write {}: {e}", path.display()))?;
    out.flush()
        .map_err(|e| format!("flush {}: {e}", path.display()))?;
    Ok(layout)
}

fn validate_structure(
    step: &ocad_step::StepAssembly,
    layout: &GeneratedLayout,
    instances: usize,
) -> Result<(), String> {
    let assembly = step.assembly();
    let expected_definitions = layout.prototype_definitions.len() + 1;
    if assembly.definition_count() != expected_definitions {
        return Err(format!(
            "expected {expected_definitions} definitions, got {}",
            assembly.definition_count()
        ));
    }
    if assembly.instance_count() != instances + 1 {
        return Err(format!(
            "expected {} stored instances, got {}",
            instances + 1,
            assembly.instance_count()
        ));
    }
    if step.definition_id(layout.root_definition).is_none()
        || step.root_instance(layout.root_definition).is_none()
    {
        return Err("root product definition missing".to_string());
    }
    if step.shape_representation(layout.root_definition) != Some(ROOT_REPRESENTATION) {
        return Err("root shape representation mismatch".to_string());
    }
    for (index, (&definition, &rep)) in layout
        .prototype_definitions
        .iter()
        .zip(&layout.prototype_representations)
        .enumerate()
    {
        if step.definition_id(definition).is_none() {
            return Err(format!("prototype {index} definition missing"));
        }
        if step.shape_representation(definition) != Some(rep) {
            return Err(format!("prototype {index} representation mismatch"));
        }
        if step.part_id(definition).is_none() {
            return Err(format!("prototype {index} part mapping missing"));
        }
    }
    let usage = assembly
        .definition_usage()
        .map_err(|e| format!("definition usage: {e}"))?;
    let expanded_parts: u64 = usage
        .iter()
        .filter(|entry| {
            assembly
                .definition(entry.definition)
                .is_ok_and(|definition| definition.is_part())
        })
        .map(|entry| entry.occurrences)
        .sum();
    if expanded_parts as usize != instances {
        return Err(format!(
            "expected {instances} expanded parts, got {expanded_parts}"
        ));
    }
    Ok(())
}

fn validate_geometry(
    step: &ocad_step::StepAssembly,
    layout: &GeneratedLayout,
    loaded_prototypes: usize,
    expected_bounds: Option<Bounds>,
) -> Result<(), String> {
    let assembly = step.assembly();
    for (p, &definition) in layout.prototype_definitions.iter().enumerate() {
        let part = step
            .part_id(definition)
            .ok_or_else(|| format!("prototype {p} has no part"))?;
        let bodies = assembly
            .part_bodies(part)
            .map_err(|e| format!("part bodies {p}: {e}"))?;
        if p < loaded_prototypes {
            let bodies = bodies.ok_or_else(|| format!("prototype {p} bodies missing"))?;
            if bodies.len() != 1 {
                return Err(format!(
                    "prototype {p} expected 1 body, got {}",
                    bodies.len()
                ));
            }
            if assembly
                .part_bounds(part)
                .map_err(|e| format!("part bounds {p}: {e}"))?
                .is_none()
            {
                return Err(format!("prototype {p} bounds missing"));
            }
        } else if bodies.is_some() {
            return Err(format!("unselected prototype {p} unexpectedly loaded"));
        }
    }
    let Some(expected) = expected_bounds else {
        return Ok(());
    };
    let world = assembly
        .world_bounds()
        .map_err(|e| format!("world bounds: {e}"))?
        .ok_or_else(|| "world bounds missing".to_string())?;
    if (world.min - expected.min).norm() > 1e-9 || (world.max - expected.max).norm() > 1e-9 {
        return Err(format!(
            "world bounds {:?}..{:?}, expected {:?}..{:?}",
            world.min, world.max, expected.min, expected.max
        ));
    }
    Ok(())
}

fn expected_world_bounds(
    instances: usize,
    prototypes: usize,
    loaded_prototypes: usize,
    lengths: &[f64],
) -> Option<Bounds> {
    let mut total: Option<Bounds> = None;
    for i in 0..instances {
        let p = i % prototypes;
        if p >= loaded_prototypes {
            continue;
        }
        let (x, y, z) = grid_position(i);
        let current = Bounds::new(Point3::new(x, y, z), Point3::new(x + lengths[p], y, z));
        total = Some(total.map_or(current, |acc| acc.union(&current)));
    }
    total
}

fn run_queries(
    index: &SpatialIndex,
    options: &Options,
    lengths: &[f64],
) -> Result<(u64, u64), String> {
    let mut box_buffer = Vec::new();
    let mut box_hits = 0u64;
    let mut ray_hits = 0u64;
    let occurrences_per_prototype = options.instances / options.prototypes;
    for q in 0..options.queries {
        let p = q % options.load_prototypes;
        let occurrence =
            p + options.prototypes * ((q / options.load_prototypes) % occurrences_per_prototype);
        let (gx, gy, gz) = grid_position(occurrence);
        let query = Bounds::new(
            Point3::new(gx - 0.01, gy - 0.01, gz - 0.01),
            Point3::new(gx + lengths[p] + 0.01, gy + 0.01, gz + 0.01),
        );
        index.query_bounds_into(&query, &mut box_buffer);
        if box_buffer.is_empty() {
            return Err(format!("query {q} missed occurrence {occurrence}"));
        }
        box_hits += box_buffer.len() as u64;
        let origin = Point3::new(gx - 0.5, gy, gz);
        let direction = Vector3::new(1.0, 0.0, 0.0);
        ray_hits += index.query_ray(origin, direction).len() as u64;
    }
    Ok((box_hits, ray_hits))
}
