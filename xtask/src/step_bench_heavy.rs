//! Near-realistic heavy STEP benchmark generator: a large AP214 assembly
//! with repeated B-rep solids, product occurrences and PMI annotations.

use std::collections::BTreeSet;
use std::fmt::Write as _;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::Path;

use ocad_step::{MappedFile, Param, StepWriteOptions};

const ROOT_DEFINITION: u64 = 5;
const ROOT_REPRESENTATION: u64 = 8;
const CONTEXT: u64 = 12;
const LENGTH_UNIT: u64 = 9;
const Z_DIRECTION: u64 = 13;
const X_DIRECTION: u64 = 14;
const ROOT_FRAME: u64 = 16;

const OCCURRENCES_PER_PROTOTYPE: usize = 2;
const SOLIDS_PER_PROTOTYPE: usize = 16;

struct Template {
    rows: Vec<(u64, String)>,
    max_id: u64,
    solid: u64,
    face: u64,
}

struct HeavyLayout {
    prototypes: usize,
    occurrences: usize,
}

fn collect_references(params: &[Param], out: &mut Vec<u64>) {
    for param in params {
        match param {
            Param::Reference(id) => out.push(*id),
            Param::List(items) => collect_references(items, out),
            Param::Typed(_, inner) => collect_references(std::slice::from_ref(inner.as_ref()), out),
            Param::Coords2(_) | Param::Coords3(_) => {}
            _ => {}
        }
    }
}

fn collect_template(file: &MappedFile) -> Result<Template, String> {
    let solid = file
        .solids
        .first()
        .map(|record| record.id)
        .ok_or_else(|| "template box has no solid".to_string())?;
    let face = file
        .faces
        .first()
        .map(|record| record.id)
        .ok_or_else(|| "template box has no face".to_string())?;
    let mut visited = BTreeSet::new();
    let mut stack = vec![solid];
    while let Some(id) = stack.pop() {
        if !visited.insert(id) {
            continue;
        }
        let Some(entity) = file.entities.get(&id) else {
            continue;
        };
        let mut refs = Vec::new();
        collect_references(&entity.params, &mut refs);
        for referenced in refs {
            if file.entities.contains_key(&referenced) && !visited.contains(&referenced) {
                stack.push(referenced);
            }
        }
    }
    let bodies = ocad_step::raw_entity_bodies(file).map_err(|e| format!("template bodies: {e}"))?;
    let mut rows = Vec::with_capacity(visited.len());
    for id in &visited {
        let body = bodies
            .get(id)
            .ok_or_else(|| format!("template body #{id} missing"))?;
        rows.push((*id, body.clone()));
    }
    let max_id = *visited
        .iter()
        .next_back()
        .ok_or_else(|| "template closure is empty".to_string())?;
    Ok(Template {
        rows,
        max_id,
        solid,
        face,
    })
}

fn rewrite_ids(body: &str, offset: u64) -> String {
    let bytes = body.as_bytes();
    let mut out = String::with_capacity(body.len() + 16);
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
                if let Ok(id) = body[start..end].parse::<u64>() {
                    let _ = write!(out, "#{}", id.saturating_add(offset));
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

fn grid_position(index: usize) -> (f64, f64, f64) {
    let side = 64usize;
    let step = 2.0f64;
    let x = ((index % side) as f64) * step;
    let y = (((index / side) % side) as f64) * step;
    let z = ((index / (side * side)) as f64) * step;
    (x, y, z)
}

pub(crate) fn generate(path: &Path, size_mb: usize) -> Result<String, String> {
    let target = size_mb as u64 * 1024 * 1024;
    let box_body = ocad_build::prim::box_solid([0.0, 0.0, 0.0], 10.0, 20.0, 30.0)
        .map_err(|e| format!("template box: {e}"))?;
    let box_text = ocad_step::write_step(&[&box_body], &StepWriteOptions::default())
        .map_err(|e| format!("template write: {e}"))?;
    let box_file = crate::step_parse::parse_mapped(box_text.as_bytes())
        .map_err(|e| format!("template parse: {e}"))?;
    let template = collect_template(&box_file)?;

    let file = File::create(path).map_err(|e| format!("create {}: {e}", path.display()))?;
    let mut out = BufWriter::with_capacity(1 << 20, file);
    let header = "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('heavy bench'),'2;1');\n\
                  FILE_NAME('heavy.step','2026-12-24T00:00:00',(''),(''),'ocad','ocad','');\n\
                  FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 3 1 1 }'));\n\
                  ENDSEC;\nDATA;\n\
#1=APPLICATION_CONTEXT('core data for automotive mechanical design processes');\n\
#2=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#1);\n\
#3=PRODUCT('assembly','assembly','',(#1));\n\
#4=PRODUCT_DEFINITION_FORMATION('','',#3);\n\
#5=PRODUCT_DEFINITION('design','',#4,#2);\n\
#6=PRODUCT_DEFINITION_SHAPE('','',#5);\n\
#7=SHAPE_DEFINITION_REPRESENTATION(#6,#8);\n\
#8=SHAPE_REPRESENTATION('',(),#12);\n\
#9=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
#10=( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );\n\
#11=( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() );\n\
#12=( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#9,#10,#11)) REPRESENTATION_CONTEXT('','3D') );\n\
#13=DIRECTION('',(0.,0.,1.));\n\
#14=DIRECTION('',(1.,0.,0.));\n\
#15=CARTESIAN_POINT('',(0.,0.,0.));\n\
#16=AXIS2_PLACEMENT_3D('',#15,#13,#14);\n";
    out.write_all(header.as_bytes())
        .map_err(|e| format!("write {}: {e}", path.display()))?;
    let footer = "ENDSEC;\nEND-ISO-10303-21;\n";
    let mut bytes_written = header.len() as u64;
    let mut block = String::with_capacity(64 * 1024);
    let mut out_buffer = String::with_capacity(1 << 20);
    let mut next_id = 64u64;
    let mut prototype_count = 0usize;
    let mut occurrence_index = 0usize;
    loop {
        block.clear();
        let base_offset = next_id.saturating_sub(1);
        let mut geom_end = next_id;
        let mut solids = Vec::with_capacity(SOLIDS_PER_PROTOTYPE);
        let mut face = 0u64;
        for box_index in 0..SOLIDS_PER_PROTOTYPE {
            let offset =
                base_offset.saturating_add((box_index as u64).saturating_mul(template.max_id));
            for (local_id, body) in &template.rows {
                let _ = writeln!(
                    block,
                    "#{}={};",
                    local_id.saturating_add(offset),
                    rewrite_ids(body, offset)
                );
            }
            let solid = template.solid.saturating_add(offset);
            if box_index == 0 {
                face = template.face.saturating_add(offset);
            }
            solids.push(solid);
            geom_end = offset.saturating_add(template.max_id).saturating_add(1);
        }
        let mut alloc = geom_end;
        let mut alloc_id = || {
            let id = alloc;
            alloc = alloc.saturating_add(1);
            id
        };
        let product = alloc_id();
        let formation = alloc_id();
        let definition = alloc_id();
        let pds = alloc_id();
        let sdr = alloc_id();
        let rep = alloc_id();
        let p = prototype_count;
        let _ = writeln!(
            block,
            "#{product}=PRODUCT('P{p:05}','part_{p:05}','',(#1));\n\
             #{formation}=PRODUCT_DEFINITION_FORMATION('','',#{product});\n\
             #{definition}=PRODUCT_DEFINITION('design','',#{formation},#2);\n\
             #{pds}=PRODUCT_DEFINITION_SHAPE('','',#{definition});\n\
             #{sdr}=SHAPE_DEFINITION_REPRESENTATION(#{pds},#{rep});\n\
             #{rep}=ADVANCED_BREP_SHAPE_REPRESENTATION('',({}),#{CONTEXT});",
            solids
                .iter()
                .map(|solid| format!("#{solid}"))
                .collect::<Vec<_>>()
                .join(",")
        );
        let aspect = alloc_id();
        let usage = alloc_id();
        let measure = alloc_id();
        let dim_rep = alloc_id();
        let dim = alloc_id();
        let dim_char = alloc_id();
        let tol_measure = alloc_id();
        let tol_value = alloc_id();
        let pm_tol = alloc_id();
        let gtol = alloc_id();
        let _ = writeln!(
            block,
            "#{aspect}=SHAPE_ASPECT('','',#{pds},.T.);\n\
             #{usage}=GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{aspect},#{rep},#{face});\n\
             #{measure}=( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(10.),#{LENGTH_UNIT}) REPRESENTATION_ITEM('nominal value') );\n\
             #{dim_rep}=SHAPE_DIMENSION_REPRESENTATION('',(#{measure}),#{CONTEXT});\n\
             #{dim}=DIMENSIONAL_SIZE(#{aspect},'feature size');\n\
             #{dim_char}=DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#{dim},#{dim_rep});\n\
             #{tol_measure}=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.05),#{LENGTH_UNIT});\n\
             #{tol_value}=TOLERANCE_VALUE(#{tol_measure},#{tol_measure});\n\
             #{pm_tol}=PLUS_MINUS_TOLERANCE(#{tol_value},#{dim});\n\
             #{gtol}=( GEOMETRIC_TOLERANCE('flatness','',#{tol_measure},#{aspect}) FLATNESS_TOLERANCE() );"
        );
        let mut block_occurrences = 0usize;
        for _ in 0..OCCURRENCES_PER_PROTOTYPE {
            let (gx, gy, gz) = grid_position(occurrence_index);
            let index = occurrence_index;
            occurrence_index += 1;
            block_occurrences += 1;
            let use_id = alloc_id();
            let shape = alloc_id();
            let point = alloc_id();
            let frame = alloc_id();
            let transform = alloc_id();
            let relationship = alloc_id();
            let cdsr = alloc_id();
            let _ = writeln!(
                block,
                "#{use_id}=NEXT_ASSEMBLY_USAGE_OCCURRENCE('{index}','p{p}_{index}','',#{ROOT_DEFINITION},#{definition},$);\n\
                 #{shape}=PRODUCT_DEFINITION_SHAPE('Placement','',#{use_id});\n\
                 #{point}=CARTESIAN_POINT('',({gx:.1},{gy:.1},{gz:.1}));\n\
                 #{frame}=AXIS2_PLACEMENT_3D('',#{point},#{Z_DIRECTION},#{X_DIRECTION});\n\
                 #{transform}=ITEM_DEFINED_TRANSFORMATION('','',#{ROOT_FRAME},#{frame});\n\
                 #{relationship}=( REPRESENTATION_RELATIONSHIP('','',#{rep},#{ROOT_REPRESENTATION}) REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{transform}) SHAPE_REPRESENTATION_RELATIONSHIP() );\n\
                 #{cdsr}=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{relationship},#{shape});"
            );
        }
        if bytes_written + out_buffer.len() as u64 + block.len() as u64 + footer.len() as u64
            > target
        {
            occurrence_index -= block_occurrences;
            break;
        }
        out_buffer.push_str(&block);
        bytes_written += block.len() as u64;
        if out_buffer.len() >= (1 << 20) {
            out.write_all(out_buffer.as_bytes())
                .map_err(|e| format!("write {}: {e}", path.display()))?;
            out_buffer.clear();
        }
        next_id = alloc;
        prototype_count += 1;
    }
    out_buffer.push_str(footer);
    out.write_all(out_buffer.as_bytes())
        .map_err(|e| format!("write {}: {e}", path.display()))?;
    out.flush()
        .map_err(|e| format!("flush {}: {e}", path.display()))?;
    let layout = HeavyLayout {
        prototypes: prototype_count,
        occurrences: occurrence_index,
    };
    Ok(format!(
        "heavy prototypes={} occurrences={} bytes={}",
        layout.prototypes,
        layout.occurrences,
        bytes_written + footer.len() as u64
    ))
}
