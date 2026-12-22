//! STEP entity-coverage report over a corpus: counts every entity keyword
//! across the corpus files (parser only, no geometry mapping), classifies
//! each against the read and write ledgers in `ocad-step`, and emits a
//! tracking report.

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::PathBuf;

use ocad_step::read_ledger::{Status, WRITE, classify};
use ocad_step::{CountingSink, Driver};

/// Per-keyword aggregate over the corpus.
struct Coverage {
    rows: BTreeMap<String, (u64, BTreeSet<String>)>,
}

impl Coverage {
    fn new() -> Self {
        Self {
            rows: BTreeMap::new(),
        }
    }

    fn add(&mut self, keyword: &str, file: &str) {
        let entry = self.rows.entry(keyword.to_string()).or_default();
        entry.0 += 1;
        entry.1.insert(file.to_string());
    }

    fn write_tsv(&self, path: &std::path::Path) -> Result<(), String> {
        let mut out = String::from("keyword\tcount\tfiles\tread\twrite\tstatus\tfamily\n");
        for (keyword, (count, files)) in &self.rows {
            let (status, family) = classify(keyword);
            let write = if WRITE.contains(&keyword.as_str()) {
                "yes"
            } else {
                "no"
            };
            let read = match status {
                Status::Read => "yes",
                Status::Gap | Status::Ignore | Status::Unknown => "no",
            };
            out.push_str(&format!(
                "{keyword}\t{count}\t{}\t{read}\t{write}\t{status:?}\t{family}\n",
                files.len()
            ));
        }
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent).map_err(|e| format!("cannot create {parent:?}: {e}"))?;
        }
        fs::write(path, out).map_err(|e| format!("cannot write {}: {e}", path.display()))
    }
}

pub fn run(args: &[String]) -> Result<(), String> {
    let mut dir = repo_root().join("temp").join("corpus").join("step");
    let mut out: Option<PathBuf> = None;
    let mut with_occt = false;
    let mut with_nist = false;
    let mut occt_dir: Option<PathBuf> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dir" => dir = PathBuf::from(take_value(args, &mut i, "--dir")?),
            "--out" => out = Some(PathBuf::from(take_value(args, &mut i, "--out")?)),
            "--occt" => with_occt = true,
            "--nist" => with_nist = true,
            "--occt-dir" => occt_dir = Some(PathBuf::from(take_value(args, &mut i, "--occt-dir")?)),
            other => return Err(format!("unknown step-corpus coverage argument {other}")),
        }
        i += 1;
    }
    let source = crate::step_corpus::corpus_source(with_nist, with_occt, occt_dir)?;
    let parts = crate::step_corpus::corpus_parts(&dir, &source)?;
    let source_tag = match source {
        crate::step_corpus::CorpusSource::Occt(_) => "occt",
        crate::step_corpus::CorpusSource::Nist => "nist",
        _ => "repo",
    };
    let out_path = out.unwrap_or_else(|| {
        dir.join("report")
            .join(format!("step_coverage_{source_tag}.tsv"))
    });

    let mut coverage = Coverage::new();
    let mut parsed = 0usize;
    for part in &parts {
        let Ok(bytes) = fs::read(&part.path) else {
            continue;
        };
        let mut sink = CountingSink::new();
        let mut driver = Driver::new();
        let fed = (0..)
            .map(|step| {
                let start = step * 64 * 1024;
                if start >= bytes.len() {
                    None
                } else {
                    let end = (start + 64 * 1024).min(bytes.len());
                    Some(&bytes[start..end])
                }
            })
            .take_while(Option::is_some);
        let mut error = false;
        for chunk in fed.flatten() {
            if driver.feed(chunk, &mut sink).is_err() {
                error = true;
                break;
            }
        }
        if error || driver.finish(&mut sink).is_err() {
            continue;
        }
        parsed += 1;
        for keyword in sink.counts().keys() {
            coverage.add(keyword, &part.rel);
        }
    }

    coverage.write_tsv(&out_path)?;

    let mut per_status: BTreeMap<&'static str, (u64, usize)> = BTreeMap::new();
    let mut gaps: Vec<(String, u64, usize, &'static str)> = Vec::new();
    let mut unknown: Vec<(String, u64, usize)> = Vec::new();
    for (keyword, (count, files)) in &coverage.rows {
        let (status, family) = classify(keyword);
        let bucket = match status {
            Status::Read => "read",
            Status::Gap => "gap",
            Status::Ignore => "ignore",
            Status::Unknown => "unknown",
        };
        let entry = per_status.entry(bucket).or_default();
        entry.0 += count;
        entry.1 += 1;
        match status {
            Status::Gap => gaps.push((keyword.clone(), *count, files.len(), family)),
            Status::Unknown => unknown.push((keyword.clone(), *count, files.len())),
            _ => {}
        }
    }
    println!(
        "step-corpus coverage: parts={} parsed={} entities={} distinct={}",
        parts.len(),
        parsed,
        coverage.rows.values().map(|(c, _)| c).sum::<u64>(),
        coverage.rows.len(),
    );
    for (bucket, (count, kinds)) in &per_status {
        println!("  {bucket}: {count} instances / {kinds} keywords");
    }
    gaps.sort_by(|a, b| b.2.cmp(&a.2).then(b.1.cmp(&a.1)));
    println!("gap ledger (by file hits):");
    for (keyword, count, files, family) in &gaps {
        println!("  {keyword} [{family}]: {count} in {files} files");
    }
    if !unknown.is_empty() {
        unknown.sort_by_key(|row| std::cmp::Reverse(row.2));
        println!("UNCLASSIFIED (extend the ledger):");
        for (keyword, count, files) in &unknown {
            println!("  {keyword}: {count} in {files} files");
        }
    }
    println!("wrote {}", out_path.display());
    Ok(())
}

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("xtask lives in the workspace root")
        .to_path_buf()
}

fn take_value(args: &[String], i: &mut usize, name: &str) -> Result<String, String> {
    *i += 1;
    args.get(*i)
        .cloned()
        .ok_or_else(|| format!("{name} needs a value"))
}

/// Abstract supertypes: OCCT keeps a reader for internal dispatch but
/// files always carry a concrete subtype.
#[allow(dead_code)]
const OCCT_ABSTRACT_SUPERTYPES: &[&str] = &[
    "conic",
    "curve",
    "surface",
    "edge",
    "face",
    "loop",
    "path",
    "vertex",
    "point",
    "solid_model",
    "elementary_surface",
    "swept_surface",
    "connected_face_set",
    "connected_edge_set",
    "placement",
    "topological_representation_item",
    "geometric_representation_item",
    "bounded_curve",
    "bounded_surface",
    "representation",
    "representation_item",
    "pcursor",
    "colour",
    "camera_model",
    "cartesian_transformation_operator",
    "tessellated_item",
    "tessellated_structured_item",
];

/// OCCT data-only records: OCCT reads them as model data but never
/// translates them to shapes; the reader ignores them the same way.
#[allow(dead_code)]
const OCCT_DATA_ONLY: &[&str] = &[
    "subedge",
    "subface",
    "seam_edge",
    "oriented_path",
    "csg_solid",
    "boolean_result",
    "block",
    "half_space_solid",
    "boxed_half_space",
    "solid_replica",
    "right_angular_wedge",
    "su_parameters",
    "precision_qualifier",
    "tangent",
    "extension",
    "template",
    "template_instance",
    "euler_angles",
];

#[test]
fn every_occt_reader_class_is_accounted_for() {
    let snapshot = include_str!("occt_reader_classes.txt");
    let ledger: std::collections::BTreeSet<String> = ocad_step::read_ledger::all_keywords()
        .map(|k| k.replace('_', ""))
        .collect();
    let _canon = |s: &str| s.replace('_', "").to_string();
    let mut unaccounted = Vec::new();
    for line in snapshot.lines() {
        if line.starts_with("//") || line.trim().is_empty() {
            continue;
        }
        let (name, _domain) = line.split_once('\t').unwrap_or((line, ""));
        if name.is_empty() {
            continue;
        }
        if OCCT_ABSTRACT_SUPERTYPES.contains(&name) || OCCT_DATA_ONLY.contains(&name) {
            continue;
        }
        let bare = name.replace('_', "");
        let status = classify(name).0;
        let by_prefix = ocad_step::read_ledger::prefix_status(name);
        let accounted = status != Status::Unknown
            || ledger.contains(&bare)
            || by_prefix.is_some()
            || bare.ends_with("shaperepresentation")
            || bare.ends_with("tolerance");
        if !accounted {
            unaccounted.push(name);
        }
    }
    assert!(
        unaccounted.is_empty(),
        "OCCT reader classes missing from the ledger: {unaccounted:?}"
    );
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;

    #[test]
    fn simple_classifications_follow_the_ledger() {
        assert_eq!(classify("cartesian_point"), (Status::Read, "geometry"));
        assert_eq!(classify("toroidal_surface"), (Status::Read, "geometry"));
        assert_eq!(
            classify("degenerate_toroidal_surface"),
            (Status::Read, "geometry")
        );
        assert_eq!(classify("composite_curve"), (Status::Read, "geometry"));
        assert_eq!(
            classify("composite_curve_on_surface"),
            (Status::Read, "geometry")
        );
        assert_eq!(
            classify("reparametrised_composite_curve_segment"),
            (Status::Read, "geometry")
        );
        assert_eq!(
            classify("bounded_surface_curve"),
            (Status::Read, "geometry")
        );
        assert_eq!(classify("boolean_result"), (Status::Read, "geometry"));
        assert_eq!(
            classify("constructive_geometry_representation"),
            (Status::Read, "feature")
        );
        assert_eq!(classify("apll_point"), (Status::Read, "feature"));
        assert_eq!(classify("fea_model_3d"), (Status::Read, "fea"));
        assert_eq!(
            classify("volume_3d_element_representation"),
            (Status::Read, "fea")
        );
        assert_eq!(
            classify("edge_based_wireframe_model"),
            (Status::Read, "topology")
        );
        assert_eq!(classify("wire_shell"), (Status::Read, "topology"));
        assert_eq!(classify("vertex_shell"), (Status::Read, "topology"));
        assert_eq!(
            classify("shell_based_wireframe_model"),
            (Status::Read, "topology")
        );
        assert_eq!(
            classify("shell_based_wireframe_shape_representation"),
            (Status::Read, "assembly")
        );
        assert_eq!(classify("mapped_item"), (Status::Read, "assembly"));
        assert_eq!(
            classify("cartesian_transformation_operator_2d"),
            (Status::Read, "assembly")
        );
        assert_eq!(
            classify("cartesian_transformation_operator_3d"),
            (Status::Read, "assembly")
        );
        assert_eq!(classify("swept_surface"), (Status::Gap, "geometry"));
        assert_eq!(classify("degenerate_pcurve"), (Status::Read, "geometry"));
        assert_eq!(classify("point_replica"), (Status::Read, "geometry"));
        assert_eq!(classify("offset_curve_2d"), (Status::Read, "geometry"));
        assert_eq!(classify("oriented_surface"), (Status::Read, "geometry"));
        assert_eq!(classify("surface_patch"), (Status::Read, "geometry"));
        assert_eq!(classify("rectangular_pyramid"), (Status::Read, "geometry"));
        assert_eq!(classify("tetrahedron"), (Status::Read, "geometry"));
        assert_eq!(classify("convex_hexahedron"), (Status::Read, "geometry"));
        assert_eq!(classify("ellipsoid"), (Status::Read, "geometry"));
        assert_eq!(classify("eccentric_cone"), (Status::Read, "geometry"));
        assert_eq!(
            classify("rectangular_composite_surface"),
            (Status::Read, "geometry")
        );
        assert_eq!(classify("connected_face_set"), (Status::Read, "topology"));
        assert_eq!(classify("solid_replica"), (Status::Read, "topology"));
        assert_eq!(
            classify("geometric_set_replica"),
            (Status::Read, "geometry")
        );
        assert_eq!(
            classify("face_based_surface_model"),
            (Status::Read, "topology")
        );
        assert_eq!(classify("extruded_area_solid"), (Status::Read, "topology"));
        assert_eq!(classify("extruded_face_solid"), (Status::Read, "topology"));
        assert_eq!(classify("revolved_area_solid"), (Status::Read, "topology"));
        assert_eq!(classify("revolved_face_solid"), (Status::Read, "topology"));
        assert_eq!(
            classify("surface_curve_swept_area_solid"),
            (Status::Read, "topology")
        );
        assert_eq!(
            classify("surface_curve_swept_face_solid"),
            (Status::Read, "topology")
        );
        assert_eq!(classify("swept_disk_solid"), (Status::Read, "topology"));
        assert_eq!(classify("approval"), (Status::Ignore, "management"));
        assert_eq!(
            classify("advanced_brep_shape_representation"),
            (Status::Read, "assembly")
        );
        assert_eq!(
            classify("draughting_pre_defined_colour"),
            (Status::Read, "style")
        );
        assert_eq!(classify("curve_style"), (Status::Read, "style"));
        assert_eq!(
            classify("surface_style_rendering_with_properties"),
            (Status::Read, "style")
        );
        assert_eq!(
            classify("surface_style_transparent"),
            (Status::Read, "style")
        );
        assert_eq!(
            classify("presentation_style_by_context"),
            (Status::Read, "style")
        );
        for keyword in [
            "curve_style_font",
            "curve_style_font_pattern",
            "externally_defined_text_font",
            "point_style",
            "surface_style_boundary",
            "surface_style_parameter_line",
            "surface_texture_representation",
            "presented_item_representation",
            "applied_presented_item",
            "presentation_view",
            "invisibility",
            "context_dependent_invisibility",
            "text_style",
            "text_style_for_defined_font",
            "text_style_with_box_characteristics",
        ] {
            assert_eq!(classify(keyword), (Status::Read, "style"), "{keyword}");
        }
    }

    #[test]
    fn complex_instances_reduce_to_the_strongest_group() {
        // Rational with-knots complex: one read group wins.
        let (status, _) = classify(
            "b_spline_curve_with_knots&bounded_curve&b_spline_curve&curve&geometric_\
representation_item&rational_b_spline_curve&representation_item",
        );
        assert_eq!(status, Status::Read);
        // Tessellated complex: a gap group beats the structural riders.
        let (status, family) =
            classify("tessellated_face&tessellated_geometry_representation&tessellated_item");
        assert_eq!(status, Status::Gap);
        assert_eq!(family, "tessellated");
        // Repositioned tessellated presentation set: the read groups win.
        assert_eq!(
            classify(
                "geometric_representation_item&repositioned_tessellated_item&representation_item&tessellated_geometric_set&tessellated_item"
            ),
            (Status::Read, "tessellated")
        );
    }

    #[test]
    fn prefix_rules_cover_whole_families() {
        assert_eq!(
            classify(
                "geometric_tolerance&geometric_tolerance_with_datum_reference&position_tolerance"
            ),
            (Status::Read, "pmi")
        );
        assert_eq!(
            classify("dimensional_characteristic_representation"),
            (Status::Read, "pmi")
        );
        assert_eq!(
            classify("tessellated_shape_representation"),
            (Status::Read, "tessellated")
        );
        assert_eq!(classify("kinematic_pair"), (Status::Gap, "kinematics"));
        assert_eq!(classify("kinematic_link"), (Status::Read, "kinematics"));
        assert_eq!(classify("oriented_joint"), (Status::Read, "kinematics"));
        assert_eq!(classify("surface_pair"), (Status::Read, "kinematics"));
        assert_eq!(classify("revolute_pair"), (Status::Read, "kinematics"));
        assert_eq!(
            classify("kinematic_pair_value"),
            (Status::Gap, "kinematics")
        );
        assert_eq!(classify("annotation_plane"), (Status::Read, "annotation"));
        assert_eq!(classify("draughting_callout"), (Status::Read, "annotation"));
        assert_eq!(
            classify(
                "dimension_curve_directed_callout&draughting_callout&draughting_elements&geometric_representation_item&linear_dimension&representation_item"
            ),
            (Status::Read, "annotation")
        );
        assert_eq!(
            classify("drawing_unknown_record"),
            (Status::Gap, "annotation")
        );
        assert_eq!(classify("all_around_shape_aspect"), (Status::Read, "pmi"));
        assert_eq!(classify("value_range"), (Status::Read, "pmi"));
        assert_eq!(classify("measure_qualification"), (Status::Read, "pmi"));
        assert_eq!(
            classify("shape_aspect_deriving_relationship"),
            (Status::Read, "feature")
        );
        assert_eq!(
            classify("cubic_bezier_triangulated_face"),
            (Status::Read, "tessellated")
        );
        assert_eq!(
            classify("cubic_bezier_tessellated_edge"),
            (Status::Read, "tessellated")
        );
    }

    #[test]
    fn unknown_catch_all_reports_for_triage() {
        assert_eq!(classify("mystery_widget_9000"), (Status::Unknown, "other"));
    }

    #[test]
    fn write_list_stays_inside_the_read_ledger() {
        // The writer only emits entities the reader accepts back; its
        // context/product-chain records are management data the reader
        // deliberately skips, so Ignore is allowed next to Read.
        for keyword in WRITE {
            let (status, _) = classify(keyword);
            assert!(
                matches!(status, Status::Read | Status::Ignore),
                "write keyword {keyword} classified {status:?}"
            );
        }
    }
}
