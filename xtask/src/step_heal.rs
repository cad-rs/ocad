//! STEP heal pipeline driver: reads a body, runs the healing chain
//! (`ocad_healing::heal`), writes the healed body back, re-reads it, and
//! checks the repair survived the round trip.
//!
//! The defect cases are built by injecting file-level defects into the
//! written STEP text of a healthy box, mirroring the reference readers'
//! optional shape-processing hook: transfer first, then a repair pass over
//! the transferred shape before it reaches the application.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};

use ocad_brep::Body;
use ocad_healing::{HealResult, HealingOptions};
use ocad_math::Tolerances;
use ocad_step::{Driver, GeometryMapper, StepPart, StepWriteOptions};
use rayon::prelude::*;

use crate::corpus_common::{repo_root, take_value};

/// Tolerances the heal pipeline runs with (the corpus spike profile).
fn options() -> HealingOptions {
    HealingOptions::new(Tolerances::spike())
}

fn parse_step(bytes: &[u8]) -> Result<ocad_step::MappedFile, String> {
    let mut driver = Driver::new();
    let mut mapper = GeometryMapper::new();
    for chunk in bytes.chunks(64 * 1024) {
        driver
            .feed(chunk, &mut mapper)
            .map_err(|e| format!("parse: {e}"))?;
    }
    driver
        .finish(&mut mapper)
        .map_err(|e| format!("parse: {e}"))?;
    mapper.finalize().map_err(|e| format!("map: {e}"))
}

/// The written STEP text of a healthy box, the base for defect injection.
pub fn healthy_box_text() -> String {
    let body = ocad_build::prim::box_solid([0.0, 0.0, 0.0], 30.0, 20.0, 10.0).unwrap();
    let part = StepPart {
        body,
        name: String::new(),
        colour: None,
        transparency: None,
        labels: Default::default(),
        groups: Default::default(),
        source: None,
        face_colours: BTreeMap::new(),
        hidden_faces: BTreeSet::new(),
        edge_colours: BTreeMap::new(),
        hidden_edges: BTreeSet::new(),
        hidden: false,
    };
    ocad_step::write_parts(&[part], &StepWriteOptions::default()).unwrap()
}

/// Flips every advanced face's same-sense flag: the shell's faces read
/// inside out and the solid's signed volume goes negative.
pub fn inject_inverted_faces(text: &str) -> String {
    let mut chars: Vec<char> = text.chars().collect();
    let mut statement_start = 0usize;
    let mut in_string = false;
    let mut in_comment = false;
    let mut i = 0usize;
    while i < chars.len() {
        let ch = chars[i];
        if in_comment {
            if ch == '*' && chars.get(i + 1) == Some(&'/') {
                in_comment = false;
                i += 2;
                continue;
            }
        } else if in_string {
            if ch == '\'' {
                if chars.get(i + 1) == Some(&'\'') {
                    i += 2;
                    continue;
                }
                in_string = false;
            }
        } else if ch == '/' && chars.get(i + 1) == Some(&'*') {
            in_comment = true;
            i += 2;
            continue;
        } else if ch == '\'' {
            in_string = true;
        } else if ch == ';' {
            flip_statement_face_flags(&mut chars[statement_start..=i]);
            statement_start = i + 1;
        }
        i += 1;
    }
    chars.into_iter().collect()
}

/// Flips the final boolean of one Part 21 statement when it belongs to a
/// face or face-bound record. Statements may span physical lines; strings
/// and comments are excluded before the caller splits on the semicolon.
fn flip_statement_face_flags(statement: &mut [char]) {
    let head: String = statement.iter().take(256).collect();
    if !head.contains("ADVANCED_FACE")
        && !head.contains("FACE_BOUND")
        && !head.contains("FACE_OUTER_BOUND")
    {
        return;
    }
    if statement.len() < 3 {
        return;
    }
    for index in (0..=statement.len() - 3).rev() {
        let token = &statement[index..index + 3];
        if token[0] != '.' || token[2] != '.' || (token[1] != 'T' && token[1] != 'F') {
            continue;
        }
        let suffix: String = statement[index + 3..]
            .iter()
            .filter(|ch| !ch.is_whitespace())
            .collect();
        if suffix != ");" {
            continue;
        }
        statement[index + 1] = if token[1] == 'T' { 'F' } else { 'T' };
        return;
    }
}

/// Detaches the first vertex point from its curves: the vertex gets a
/// private point entity shifted by `delta`, so its edges' curves end a
/// real gap away and the healer must pull them together.
pub fn inject_vertex_gap(text: &str, delta: f64) -> String {
    fn entity_id(line: &str) -> Option<u64> {
        let rest = line.trim_start().strip_prefix('#')?;
        let digits: String = rest.chars().take_while(char::is_ascii_digit).collect();
        digits.parse().ok()
    }
    fn point_coords(line: &str) -> Option<(f64, f64, f64)> {
        // The coordinate list is the last parenthesized group on the line
        // (the name slot carries its own parens); its close is the first
        // paren after the open, because the entity's own close follows it.
        let open = line.rfind('(')?;
        let close = open + line[open..].find(')')?;
        let body = &line[open + 1..close];
        let mut parts = body.split(',').map(str::trim);
        let x: f64 = parts.next()?.parse().ok()?;
        let y: f64 = parts.next()?.parse().ok()?;
        let z: f64 = parts.next()?.parse().ok()?;
        Some((x, y, z))
    }
    let points: std::collections::BTreeMap<u64, (f64, f64, f64)> = text
        .lines()
        .filter(|l| l.contains("CARTESIAN_POINT('',("))
        .filter_map(|l| entity_id(l).zip(point_coords(l)))
        .collect();
    let mut max_id = text.lines().filter_map(entity_id).max().unwrap_or(0);
    let mut done = false;
    let mut out = Vec::new();
    for line in text.lines() {
        if done || !line.contains("VERTEX_POINT('',#") {
            out.push(line.to_string());
            continue;
        }
        let Some(vertex_id) = entity_id(line) else {
            out.push(line.to_string());
            continue;
        };
        // The point reference is the last '#' on the line (the first one
        // starts the entity's own id).
        let Some(reference) = line
            .rfind('#')
            .and_then(|at| {
                line[at + 1..]
                    .split(|c: char| !c.is_ascii_digit())
                    .next()
                    .map(str::to_string)
            })
            .and_then(|digits| digits.parse::<u64>().ok())
        else {
            out.push(line.to_string());
            continue;
        };
        let Some((x, y, z)) = points.get(&reference).copied() else {
            out.push(line.to_string());
            continue;
        };
        max_id += 1;
        let new_point = max_id;
        out.push(format!(
            "#{new_point}=CARTESIAN_POINT('',({x},{y},{}));",
            real(z + delta)
        ));
        out.push(format!("#{vertex_id}=VERTEX_POINT('',#{new_point});"));
        done = true;
    }
    out.join("\n")
}

/// Formats a float the way the writer does (shortest with a decimal point).
fn real(value: f64) -> String {
    if value == 0.0 {
        return "0.".to_string();
    }
    let mut shortest = format!("{value}");
    if !shortest.contains('.') && !shortest.contains('E') && !shortest.contains('e') {
        shortest.push_str(".0");
    }
    shortest
}

/// The built-in defect cases: (name, injected text, expected action).
pub fn cases() -> Vec<(String, String)> {
    let healthy = healthy_box_text();
    vec![
        (
            "inverted-shell".to_string(),
            inject_inverted_faces(&healthy),
        ),
        (
            "vertex-gap".to_string(),
            inject_vertex_gap(&healthy, 5.0e-4),
        ),
    ]
}

/// Runs the built-in cases through the pipeline.
fn synthetic_rows() -> Vec<CaseRow> {
    cases()
        .into_iter()
        .map(|(name, text)| heal_case(&name, &text).0)
        .collect()
}

/// One TSV row of the heal pipeline report.
#[derive(Debug, Clone)]
pub struct CaseRow {
    /// Case name.
    pub case: String,
    /// Signed volume of the body as read (millimetres cubed).
    pub volume_in: f64,
    /// Defects the analyzer found before healing.
    pub defects_in: usize,
    /// Comma-separated heal action names.
    pub actions: String,
    /// Signed volume of the body re-read after the healed write.
    pub volume_out: f64,
    /// Pipeline failure, if any.
    pub error: Option<String>,
}

fn write_tsv(path: &Path, rows: &[CaseRow]) -> Result<(), String> {
    let mut out = String::from("case\tvolume_in\tdefects_in\tactions\tvolume_out\terror\n");
    for row in rows {
        let error = row
            .error
            .as_deref()
            .unwrap_or("")
            .replace(['\t', '\n', '\r'], " ");
        let _ = writeln!(
            out,
            "{}\t{:.6e}\t{}\t{}\t{:.6e}\t{}",
            row.case, row.volume_in, row.defects_in, row.actions, row.volume_out, error
        );
    }
    fs::write(path, out).map_err(|e| format!("cannot write {}: {e}", path.display()))
}

/// Runs both injections over one corpus file: the healthy file's signed
/// volume is the reference, and the healed write must return to it
/// (orientation flips may make the injected volume arbitrary; only the
/// healed result closes).
fn corpus_rows(rel: &str, healthy_text: &str) -> Vec<(CaseRow, String)> {
    let (reference, gap_delta) = match parse_step(healthy_text.as_bytes()) {
        Ok(file) => {
            // The gap injection shifts a point in file units; divide the
            // kernel gap by the file's length factor so every file carries
            // the same 5e-4 mm defect.
            let delta = 5.0e-4 / file.units.length_to_mm;
            match file.instantiated_bodies(&Tolerances::spike()) {
                Ok(bodies) if !bodies.is_empty() => (solid_volume(&bodies[0]), delta),
                _ => {
                    return vec![skipped_row(rel, "no-brep", None)];
                }
            }
        }
        Err(e) => {
            return vec![skipped_row(rel, "no-brep", Some(format!("parse: {e}")))];
        }
    };
    let inverted_text = inject_inverted_faces(healthy_text);
    let gap_text = inject_vertex_gap(healthy_text, gap_delta);
    let (inverted_case, gap_case) = rayon::join(
        || heal_case(&format!("{rel}/inverted"), &inverted_text),
        || heal_case(&format!("{rel}/gap"), &gap_text),
    );
    let mut rows = Vec::new();
    for (injection, (mut row, healed_text)) in [("inverted", inverted_case), ("gap", gap_case)] {
        if row.error.is_none() && reference.is_finite() {
            // The gap vertex move legitimately shifts the volume a little;
            // orientation repair restores it exactly. The comparison is on
            // magnitudes: a source shell that reads inverted keeps its
            // negative reference, while the healer canonicalizes every
            // repaired shell to outward, so the healed sign is the
            // convention's choice, not a defect (the magnitude must still
            // return to the source's exactly).
            let gate = if injection == "gap" { 1.0e-4 } else { 1.0e-6 };
            let scale = reference.abs().max(1.0);
            let deviation = ((row.volume_out.abs() - reference.abs()) / scale).abs();
            if row.volume_out.is_nan() || deviation > gate {
                row.error = Some(format!(
                    "volume did not close: out {:.6e} vs reference {:.6e} (rel {:.2e})",
                    row.volume_out, reference, deviation
                ));
            }
        }
        rows.push((row, healed_text));
    }
    rows
}

/// The single skip row for a part the pipeline cannot even read.
fn skipped_row(rel: &str, kind: &str, error: Option<String>) -> (CaseRow, String) {
    (
        CaseRow {
            case: format!("{rel}/{kind}"),
            volume_in: f64::NAN,
            defects_in: 0,
            actions: String::new(),
            volume_out: f64::NAN,
            error,
        },
        String::new(),
    )
}

pub fn run(args: &[String]) -> Result<(), String> {
    let mut dir = repo_root().join("temp").join("corpus").join("step");
    let mut out: Option<PathBuf> = None;
    let mut dump: Option<PathBuf> = None;
    let mut corpus_batch = false;
    let mut with_occt = false;
    let mut occt_dir: Option<PathBuf> = None;
    let mut filter: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            "--dump" => dump = Some(PathBuf::from(take_value(args, &mut i, "--dump")?)),
            "--corpus" => corpus_batch = true,
            "--filter" => filter = Some(take_value(args, &mut i, "--filter")?),
            "--occt" => with_occt = true,
            "--occt-dir" => occt_dir = Some(PathBuf::from(take_value(args, &mut i, "--occt-dir")?)),
            other => return Err(format!("unknown step-heal argument {other}")),
        }
        i += 1;
    }
    if with_occt && !corpus_batch {
        return Err("--occt needs --corpus; single-file healing keeps --dir/--out".to_string());
    }
    let out_path = out.unwrap_or_else(|| {
        dir.join("report").join(match (corpus_batch, with_occt) {
            (true, true) => "step_heal_corpus_occt.tsv",
            (true, false) => "step_heal_corpus.tsv",
            (false, _) => "step_heal.tsv",
        })
    });
    let mut rows = synthetic_rows();
    let batch_started = std::time::Instant::now();
    if corpus_batch {
        // Both injections over every catalogued corpus part: the heal
        // chain against real geometry at scale. Parts run in parallel and
        // the collected rows are ordered back into catalog order, so the
        // report stays deterministic.
        let source = crate::step_corpus::corpus_source(false, with_occt, occt_dir)?;
        let parts = crate::step_corpus::corpus_parts(&dir, &source)?;
        let keep_text = dump.is_some();
        let mut results: Vec<(usize, Vec<CaseRow>, Vec<String>)> = parts
            .par_iter()
            .enumerate()
            .filter(|(_, part)| {
                filter
                    .as_ref()
                    .is_none_or(|filter| part.rel.contains(filter.as_str()))
            })
            .map(|(case_index, part)| {
                let case_started = std::time::Instant::now();
                let Ok(text) = fs::read_to_string(&part.path) else {
                    return (case_index, Vec::new(), Vec::new());
                };
                let mut part_rows = Vec::new();
                let mut part_texts = Vec::new();
                for (row, healed_text) in corpus_rows(&format!("corpus/{}", part.rel), &text) {
                    if keep_text {
                        part_texts.push(healed_text);
                    }
                    part_rows.push(row);
                }
                eprintln!(
                    "heal {}/{} {} {:.1}s",
                    case_index + 1,
                    parts.len(),
                    part.rel,
                    case_started.elapsed().as_secs_f64()
                );
                (case_index, part_rows, part_texts)
            })
            .collect();
        results.sort_by_key(|(case_index, ..)| *case_index);
        for (_, part_rows, part_texts) in results {
            if let Some(dump) = &dump {
                fs::create_dir_all(dump).map_err(|e| format!("cannot create {dump:?}: {e}"))?;
                for (row, healed_text) in part_rows.iter().zip(part_texts) {
                    fs::write(dump.join(format!("{}.step", row.case)), &healed_text)
                        .map_err(|e| format!("dump: {e}"))?;
                }
            }
            rows.extend(part_rows);
        }
    } else {
        for (name, text) in cases() {
            let (row, healed_text) = heal_case(&name, &text);
            if let Some(dump) = &dump {
                fs::create_dir_all(dump).map_err(|e| format!("cannot create {dump:?}: {e}"))?;
                fs::write(dump.join(format!("{name}.step")), &healed_text)
                    .map_err(|e| format!("dump: {e}"))?;
            }
            rows.push(row);
        }
    }
    if let Some(parent) = out_path.parent() {
        fs::create_dir_all(parent).map_err(|e| format!("cannot create {parent:?}: {e}"))?;
    }
    write_tsv(&out_path, &rows)?;
    let clean = rows.iter().filter(|r| r.error.is_none()).count();
    println!(
        "step-heal: cases={} clean={} failed={} batch={:.1}s",
        rows.len(),
        clean,
        rows.len() - clean,
        batch_started.elapsed().as_secs_f64()
    );
    for row in &rows {
        if let Some(error) = &row.error {
            println!("  {}: {error}", row.case);
        }
    }
    println!("wrote {}", out_path.display());
    Ok(())
}

/// One heal pipeline case: read the (defective) file, heal, write, re-read.
/// Returns the report row and the healed STEP text.
/// Marks the row failed and returns it with no healed text (a previous
/// closure form returned the replaced row and silently dropped failures).
fn fail(mut row: CaseRow, error: String) -> (CaseRow, String) {
    row.error = Some(error);
    (row, String::new())
}

pub fn heal_case(case: &str, text: &str) -> (CaseRow, String) {
    let mut row = CaseRow {
        case: case.to_string(),
        volume_in: f64::NAN,
        defects_in: 0,
        actions: String::new(),
        volume_out: f64::NAN,
        error: None,
    };
    let file = match parse_step(text.as_bytes()) {
        Ok(file) => file,
        Err(e) => return fail(row, e),
    };
    let tolerances = Tolerances::spike();
    let bodies = match file.instantiated_bodies(&tolerances) {
        Ok(bodies) if !bodies.is_empty() => bodies,
        Ok(_) => return fail(row, "no bodies".to_string()),
        Err(e) => return fail(row, format!("instantiate: {e}")),
    };
    row.volume_in = solid_volume(&bodies[0]);
    let healed: HealResult = match ocad_healing::heal(&bodies[0], &options()) {
        Ok(healed) => healed,
        Err(e) => return fail(row, format!("heal: {e}")),
    };
    row.defects_in = healed.report.defects.len();
    row.actions = healed
        .report
        .actions
        .iter()
        .map(|action| {
            let label = format!("{action:?}");
            label
                .split(['(', '{'])
                .next()
                .unwrap_or(&label)
                .trim()
                .to_string()
        })
        .collect::<Vec<_>>()
        .join(",");
    let part = StepPart {
        body: healed.body.clone(),
        name: String::new(),
        colour: None,
        transparency: None,
        labels: Default::default(),
        groups: Default::default(),
        source: None,
        face_colours: BTreeMap::new(),
        hidden_faces: BTreeSet::new(),
        edge_colours: BTreeMap::new(),
        hidden_edges: BTreeSet::new(),
        hidden: false,
    };
    let out = match ocad_step::write_parts(&[part], &StepWriteOptions::default()) {
        Ok(text) => text,
        Err(e) => return fail(row, format!("write: {e}")),
    };
    let back = match parse_step(out.as_bytes()) {
        Ok(back) => back,
        Err(e) => return fail(row, format!("reparse: {e}")),
    };
    let bodies_back = match back.instantiated_bodies(&tolerances) {
        Ok(bodies) if !bodies.is_empty() => bodies,
        Ok(_) => return fail(row, "no bodies after heal write".to_string()),
        Err(e) => return fail(row, format!("re-instantiate: {e}")),
    };
    row.volume_out = solid_volume(&bodies_back[0]);
    (row, out)
}

fn solid_volume(body: &Body) -> f64 {
    let tolerances = Tolerances::spike();
    if body.topo().len_solids() == 0 {
        return f64::NAN;
    }
    ocad_topoalgo::solid_volume(body, ocad_topo::SolidId(0), &tolerances).unwrap_or(f64::NAN)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;

    /// The corpus batch closure check: both injections over a healthy
    /// text return to the reference volume, and a no-solid body is
    /// skipped rather than failed.
    #[test]
    fn corpus_rows_close_and_skip_without_volume() {
        let healthy = healthy_box_text();
        let rows = corpus_rows("synthetic", &healthy);
        assert_eq!(rows.len(), 2);
        for (row, _) in &rows {
            assert!(
                row.error.is_none(),
                "{:?} {}",
                row.case,
                row.error.is_some()
            );
            assert!(
                (row.volume_out - 30.0 * 20.0 * 10.0).abs() < 1e-6,
                "{} volume {}",
                row.case,
                row.volume_out
            );
        }
        // The closure gate is relative to each case's own reference, so a
        // rerun over the healed text (already repaired once) still closes.
        let healed = corpus_rows("synthetic", &healthy);
        let healed_text = healed
            .last()
            .map(|(_, text)| text.clone())
            .unwrap_or_default();
        let rows = corpus_rows("synthetic-again", &healed_text);
        for (row, _) in &rows {
            assert!(
                row.error.is_none(),
                "{:?} {}",
                row.case,
                row.error.is_some()
            );
        }
    }

    /// A source whose shell itself reads inverted keeps its negative
    /// reference while the healer canonicalizes the repaired shells to
    /// outward; the closure check compares magnitudes, so both injections
    /// still close instead of flagging a sign flip as a defect.
    #[test]
    fn inverted_source_closes_on_magnitude() {
        let inverted_source = inject_inverted_faces(&healthy_box_text());
        let rows = corpus_rows("inverted-source", &inverted_source);
        assert_eq!(rows.len(), 2);
        for (row, _) in &rows {
            assert!(row.error.is_none(), "{:?} {:?}", row.case, row.error);
            assert!(
                (row.volume_out.abs() - 30.0 * 20.0 * 10.0).abs() < 1e-6,
                "{} healed volume {}",
                row.case,
                row.volume_out
            );
        }
    }

    #[test]
    fn inverted_face_injection_handles_multiline_records_and_semicolon_strings() {
        let text = "#1=DESCRIPTIVE_REPRESENTATION_ITEM('semi;colon','kept');\n\
#2=ADVANCED_FACE('F',(#3,\n   #4),\n   #5,.T.);\n\
#6=FACE_OUTER_BOUND('F',#7,.F.);\n";
        let flipped = inject_inverted_faces(text);
        assert!(flipped.contains("#1=DESCRIPTIVE_REPRESENTATION_ITEM('semi;colon','kept');\n"));
        assert!(flipped.contains("#5,.F.);"));
        assert!(flipped.contains("#6=FACE_OUTER_BOUND('F',#7,.T.);"));
    }

    #[test]
    fn inverted_face_injection_accepts_spaced_syntax() {
        let text = "#54 = ADVANCED_FACE ( \'NONE\', ( #48 ), #53, .F. ) ;\n\
#55 = FACE_OUTER_BOUND ( \'NONE\', #47, .T. ) ;\n";
        let flipped = inject_inverted_faces(text);
        assert!(flipped.contains("ADVANCED_FACE ( 'NONE', ( #48 ), #53, .T. ) ;"));
        assert!(flipped.contains("FACE_OUTER_BOUND ( 'NONE', #47, .F. ) ;"));
    }

    /// The inverted-shell case reads with a negative volume, the heal
    /// repairs the orientation, and the healed write re-reads with the
    /// box's positive volume back.
    #[test]
    fn inverted_shell_heals_and_round_trips() {
        let healthy = healthy_box_text();
        let healthy_volume = heal_case("healthy", &healthy).0;
        assert!(
            (healthy_volume.volume_in - 30.0 * 20.0 * 10.0).abs() < 1e-6,
            "healthy volume {}",
            healthy_volume.volume_in
        );
        let (row, _) = heal_case(
            "inverted-shell",
            &inject_inverted_faces(&healthy_box_text()),
        );
        assert!(row.error.is_none(), "{:?}", row.error);
        assert!(
            row.volume_in < 0.0,
            "injected defect must read negative: {}",
            row.volume_in
        );
        assert!(
            row.actions.contains("OrientationRepaired"),
            "actions {}",
            row.actions
        );
        assert!(
            (row.volume_out - 30.0 * 20.0 * 10.0).abs() < 1e-6,
            "healed volume {}",
            row.volume_out
        );
    }

    /// The detached-vertex case carries a real gap; the healer either
    /// pulls the vertex back or raises tolerances, and the healed write
    /// re-reads at the box volume with no error.
    #[test]
    fn vertex_gap_closes_and_round_trips() {
        let (row, _) = heal_case(
            "vertex-gap",
            &inject_vertex_gap(&healthy_box_text(), 5.0e-4),
        );
        assert!(row.error.is_none(), "{:?}", row.error);
        assert!(
            row.actions.contains("GapsClosed") || row.actions.contains("TolerancesRecomputed"),
            "actions {}",
            row.actions
        );
        assert!(
            (row.volume_out - 30.0 * 20.0 * 10.0).abs() < 1e-3,
            "healed volume {}",
            row.volume_out
        );
    }
}
