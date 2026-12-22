//! DRAW offset command family: the reference `offsetparameter`,
//! `offsetload`, `offsetonface`, `offsetperform`, `offsetshape`,
//! `offsetcompshape`, `thickshell`, `mkoffsetshape` and
//! `offsetshapesimple` handlers over the ocad offset kernel, plus the
//! `unifysamedom` cleanup they use.

use std::collections::BTreeMap;

use ocad_brep::Body;
use ocad_math::Tolerances;
use ocad_modeling::{
    NothingHollowed, OffsetJoin, OffsetOptions, OffsetSheetRecord, ShellOptions, offset_face,
    offset_face_with_records, offset_per_face_with_records, offset_sheet,
    offset_sheet_with_records, offset_solid, offset_solid_with_records, shell,
};
use ocad_topo::FaceId;

use crate::session::{Session, real, trim_zeros};

const CONFUSION: f64 = ocad_kernel::precision::LINEAR;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum OffsetJoinMode {
    #[default]
    Arc,
    Intersection,
    Tangent,
}

#[derive(Debug, Clone)]
pub(crate) struct LoadedOffset {
    source: Body,
    distance: f64,
    bouchons: Vec<String>,
    thicken: bool,
    face_offsets: BTreeMap<FaceId, f64>,
}

#[derive(Debug, Clone)]
pub(crate) struct OffsetState {
    tolerance: f64,
    complete: bool,
    join: OffsetJoinMode,
    remove_internal_edges: bool,
    loaded: Option<LoadedOffset>,
}

impl Default for OffsetState {
    fn default() -> Self {
        Self {
            tolerance: CONFUSION,
            complete: false,
            join: OffsetJoinMode::Arc,
            remove_internal_edges: false,
            loaded: None,
        }
    }
}

fn draw_tolerances(linear: f64) -> Tolerances {
    let linear = if linear.is_finite() && linear > 0.0 {
        linear
    } else {
        CONFUSION
    };
    Tolerances {
        linear,
        angular: ocad_kernel::precision::ANGULAR,
    }
}

fn join_option(mode: OffsetJoinMode, tolerance: &Tolerances) -> Result<OffsetJoin, String> {
    match mode {
        OffsetJoinMode::Arc => Ok(OffsetJoin::Round),
        OffsetJoinMode::Intersection => Ok(OffsetJoin::Sharp),
        OffsetJoinMode::Tangent => {
            let _ = tolerance;
            Err("Tangent offset join is not supported".to_string())
        }
    }
}

fn point_matches(a: nalgebra::Point3<f64>, b: nalgebra::Point3<f64>, tolerance: f64) -> bool {
    (a - b).norm() <= tolerance
}

fn loop_geometry_matches(
    source: &Body,
    source_face: FaceId,
    target: &Body,
    target_face: FaceId,
    tolerance: f64,
) -> bool {
    let (Some(source_loops), Some(target_loops)) = (
        source.topo().face_loops(source_face),
        target.topo().face_loops(target_face),
    ) else {
        return false;
    };
    if source_loops.len() != target_loops.len() {
        return false;
    }
    for (source_loop, target_loop) in source_loops.iter().zip(target_loops) {
        if source_loop.uses.len() != target_loop.uses.len() {
            return false;
        }
        for (source_use, target_use) in source_loop.uses.iter().zip(&target_loop.uses) {
            if source_use.sense != target_use.sense {
                return false;
            }
            let (Ok(source_edge), Ok(target_edge)) =
                (source.edge(source_use.edge), target.edge(target_use.edge))
            else {
                return false;
            };
            for fraction in [0.0, 0.25, 0.5, 0.75, 1.0] {
                let source_parameter =
                    source_edge.range.0 + (source_edge.range.1 - source_edge.range.0) * fraction;
                let target_parameter =
                    target_edge.range.0 + (target_edge.range.1 - target_edge.range.0) * fraction;
                let (Ok(source_point), Ok(target_point)) = (
                    source_edge.curve.point(source_parameter),
                    target_edge.curve.point(target_parameter),
                ) else {
                    return false;
                };
                if !point_matches(source_point, target_point, tolerance) {
                    return false;
                }
            }
        }
    }
    true
}

pub(crate) fn find_face(owner: &Body, face_shape: &Body) -> Option<FaceId> {
    if face_shape.topo().len_faces() != 1 || face_shape.topo().len_solids() != 0 {
        return None;
    }
    let face = FaceId(0);
    let geometry = face_shape.face(face).ok()?;
    let tolerance = 1.0e-6;
    for index in 0..owner.topo().len_faces() as u32 {
        let candidate = FaceId(index);
        let Ok(candidate_geometry) = owner.face(candidate) else {
            continue;
        };
        if candidate_geometry.surface != geometry.surface
            || candidate_geometry.sense != geometry.sense
        {
            continue;
        }
        if loop_geometry_matches(owner, candidate, face_shape, face, tolerance) {
            return Some(candidate);
        }
    }
    None
}

fn resolve_faces(session: &Session, source: &Body, names: &[String]) -> Vec<FaceId> {
    let mut faces = Vec::new();
    for name in names {
        let Some(shape) = session.shape(name) else {
            continue;
        };
        let Some(face) = find_face(source, &shape) else {
            continue;
        };
        if !faces.contains(&face) {
            faces.push(face);
        }
    }
    faces
}

fn offset_whole(
    source: &Body,
    distance: f64,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<Body, String> {
    if source.topo().len_solids() > 0 {
        return offset_solid(source, distance, options, tolerances)
            .map_err(|error| error.to_string());
    }
    if source.topo().len_faces() == 1 {
        return offset_face(source, FaceId(0), distance, options, tolerances)
            .map_err(|error| error.to_string());
    }
    offset_sheet(source, distance, options, tolerances).map_err(|error| error.to_string())
}

fn offset_whole_with_records(
    source: &Body,
    distance: f64,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<(Body, Vec<OffsetSheetRecord>), String> {
    if source.topo().len_solids() > 0 {
        return offset_solid_with_records(source, distance, options, tolerances)
            .map_err(|error| error.to_string());
    }
    if source.topo().len_faces() == 1 {
        return offset_face_with_records(source, FaceId(0), distance, options, tolerances)
            .map_err(|error| error.to_string());
    }
    offset_sheet_with_records(source, distance, options, tolerances)
        .map_err(|error| error.to_string())
}

fn execute_loaded_with_records(
    session: &Session,
    loaded: &LoadedOffset,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<(Body, Vec<OffsetSheetRecord>), String> {
    if loaded.thicken {
        if source_has_no_solid(&loaded.source) {
            return Err("thick solid expects a closed solid".to_string());
        }
        let faces = resolve_faces(session, &loaded.source, &loaded.bouchons);
        let thickness = loaded.distance.abs();
        if !thickness.is_finite() || thickness <= tolerances.linear {
            return Err("offset distance must be non-zero".to_string());
        }
        let per_face = loaded
            .face_offsets
            .iter()
            .map(|(&face, &value)| (face, value.abs()))
            .collect();
        let shell_options = ShellOptions {
            join: options.join,
            per_face,
            nothing_hollowed: NothingHollowed::Refuse,
            outward: loaded.distance > 0.0,
        };
        let body = shell(
            &loaded.source,
            &faces,
            thickness,
            &shell_options,
            tolerances,
        )
        .map_err(|error| error.to_string())?;
        return Ok((body, Vec::new()));
    }
    if loaded.face_offsets.is_empty() {
        return offset_whole_with_records(&loaded.source, loaded.distance, options, tolerances);
    }
    let mut displacements = BTreeMap::new();
    for index in 0..loaded.source.topo().len_faces() as u32 {
        displacements.insert(FaceId(index), loaded.distance);
    }
    for (&face, &value) in &loaded.face_offsets {
        if (face.0 as usize) < loaded.source.topo().len_faces() {
            displacements.insert(face, value);
        }
    }
    offset_per_face_with_records(&loaded.source, &displacements, options, tolerances)
        .map_err(|error| error.to_string())
}

fn source_has_no_solid(source: &Body) -> bool {
    source.topo().len_solids() == 0
}

/// `offsetparameter [tol inter join [remove]]`: the reference offset state
/// machine.
pub fn offsetparameter(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        let state = &session.offset;
        let inter = if state.complete {
            "Complete"
        } else {
            "Partial"
        };
        let join = match state.join {
            OffsetJoinMode::Arc => "Arc",
            OffsetJoinMode::Intersection => "Intersection",
            OffsetJoinMode::Tangent => "Tangent",
        };
        let internal = if state.remove_internal_edges {
            "Remove"
        } else {
            "Keep"
        };
        let mut out = String::new();
        out.push_str(
            " offsetparameter Tol Inter(c/p) JoinType(a/i/t) [RemoveInternalEdges(r/k)]\n",
        );
        out.push_str(" Current Values\n");
        out.push_str(&format!(
            "   --> Tolerance : {}\n",
            trim_zeros(&format!("{}", state.tolerance))
        ));
        out.push_str(&format!("   --> TheInter  : {inter}\n"));
        out.push_str(&format!("   --> TheJoin   : {join}\n"));
        out.push_str(&format!("   --> Internal Edges : {internal}\n"));
        return Ok(out);
    }
    if args.len() < 3 {
        return Err("Syntax error".to_string());
    }
    let tolerance = real(session, &args[0])?;
    if tolerance.is_finite() && tolerance > 0.0 {
        session.offset.tolerance = tolerance;
    }
    session.offset.complete = args[1] != "p";
    match args[2].as_str() {
        "a" => session.offset.join = OffsetJoinMode::Arc,
        "i" => session.offset.join = OffsetJoinMode::Intersection,
        "t" => session.offset.join = OffsetJoinMode::Tangent,
        _ => {}
    }
    session.offset.remove_internal_edges = args.get(3).is_some_and(|flag| flag == "r");
    Ok(String::new())
}

/// `offsetload shape offset [bouchon1 bouchon2 ...]`.
pub fn offsetload(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 2 {
        return Err("Syntax error".to_string());
    }
    let Some(source) = session.shape(&args[0]) else {
        return Err("offsetload: shape is null".to_string());
    };
    let distance = real(session, &args[1])?;
    let bouchons = args[2..].to_vec();
    let thicken = args.len() > 2;
    session.offset.loaded = Some(LoadedOffset {
        source,
        distance,
        bouchons,
        thicken,
        face_offsets: BTreeMap::new(),
    });
    Ok(String::new())
}

/// `offsetonface face1 offset1 face2 offset2 ...`.
pub fn offsetonface(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 2 {
        return Err("Syntax error".to_string());
    }
    let mut index = 0;
    while index + 1 < args.len() {
        let name = args[index].clone();
        let value = real(session, &args[index + 1])?;
        if let Some(shape) = session.shape(&name)
            && let Some(loaded) = session.offset.loaded.as_mut()
            && let Some(face) = find_face(&loaded.source, &shape)
        {
            loaded.face_offsets.insert(face, value);
        }
        index += 2;
    }
    Ok(String::new())
}

/// `offsetperform result`: runs the state loaded by `offsetload`.
pub fn offsetperform(session: &mut Session, args: &[String]) -> Result<String, String> {
    let Some(result_name) = args.first() else {
        return Err("Syntax error".to_string());
    };
    let result_name = result_name.clone();
    let Some(loaded) = session.offset.loaded.clone() else {
        return Err("ERROR. offsetperform operation not done.\nNo offset shape loaded".to_string());
    };
    let tolerances = draw_tolerances(session.offset.tolerance);
    let join = join_option(session.offset.join, &tolerances)
        .map_err(|error| format!("ERROR. offsetperform operation not done.\n{error}"))?;
    let options = OffsetOptions {
        join,
        certify: false,
    };
    let (body, records) = execute_loaded_with_records(session, &loaded, &options, &tolerances)
        .map_err(|error| format!("ERROR. offsetperform operation not done.\n{error}"))?;
    if session.history_needed {
        session.history = Some(crate::history::OperationHistory::from_offset(
            &loaded.source,
            &body,
            &records,
        ));
    }
    session.set_shape(&result_name, body);
    Ok(String::new())
}

fn parse_tolerance(session: &mut Session, args: &[String], index: usize) -> Result<f64, String> {
    match args.get(index) {
        Some(text) => real(session, text),
        None => Ok(CONFUSION),
    }
}

fn offsetshape_common(
    session: &mut Session,
    args: &[String],
    complete: bool,
) -> Result<String, String> {
    if args.len() < 3 {
        return Err("Syntax error".to_string());
    }
    let target_name = args[0].clone();
    let Some(source) = session.shape(&args[1]) else {
        return Err("offsetshape: shape is null".to_string());
    };
    let distance = real(session, &args[2])?;
    let mut tolerance = CONFUSION;
    let mut face_start = 3usize;
    if args.len() > 3 {
        let face_named = session
            .shape(&args[3])
            .is_some_and(|shape| shape.topo().len_faces() == 1 && shape.topo().len_solids() == 0);
        if !face_named {
            tolerance = real(session, &args[3])?;
            face_start = 4;
        }
    }
    let faces = resolve_faces(session, &source, &args[face_start..]);
    let tolerances = draw_tolerances(tolerance);
    let options = OffsetOptions {
        join: OffsetJoin::Round,
        certify: false,
    };
    let _ = complete;
    let body = if faces.is_empty() {
        offset_whole(&source, distance, &options, &tolerances)?
    } else {
        if source_has_no_solid(&source) {
            return Err("offset thick solid expects a closed solid".to_string());
        }
        let thickness = distance.abs();
        if !thickness.is_finite() || thickness <= tolerances.linear {
            return Err("offset distance must be non-zero".to_string());
        }
        let shell_options = ShellOptions {
            join: OffsetJoin::Round,
            per_face: BTreeMap::new(),
            nothing_hollowed: NothingHollowed::Refuse,
            outward: distance > 0.0,
        };
        shell(&source, &faces, thickness, &shell_options, &tolerances)
            .map_err(|error| error.to_string())?
    };
    session.set_shape(&target_name, body);
    Ok(String::new())
}

/// `offsetshape result shape offset [tol] [face ...]`.
pub fn offsetshape(session: &mut Session, args: &[String]) -> Result<String, String> {
    offsetshape_common(session, args, false)
}

/// `offsetcompshape result shape offset [face ...]`.
pub fn offsetcompshape(session: &mut Session, args: &[String]) -> Result<String, String> {
    offsetshape_common(session, args, true)
}

/// `thickshell result shape offset [jointype [tol]]`.
pub fn thickshell(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 3 {
        return Err("Syntax error".to_string());
    }
    let target_name = args[0].clone();
    let Some(source) = session.shape(&args[1]) else {
        return Err("thickshell: shape is null".to_string());
    };
    let distance = real(session, &args[2])?;
    let join_mode = match args.get(3).map(String::as_str) {
        Some("i") => OffsetJoinMode::Intersection,
        Some("t") => OffsetJoinMode::Tangent,
        _ => OffsetJoinMode::Arc,
    };
    let tolerance = parse_tolerance(session, args, 4)?;
    let tolerances = draw_tolerances(tolerance);
    let join = join_option(join_mode, &tolerances)?;
    let options = OffsetOptions {
        join,
        certify: false,
    };
    let body = offset_whole(&source, distance, &options, &tolerances)?;
    session.set_shape(&target_name, body);
    Ok(String::new())
}

/// `mkoffsetshape result shape offset [tol] [intersection] [selfint]
/// [jointype] [removeint]`.
pub fn mkoffsetshape(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 3 {
        return Err("Syntax error".to_string());
    }
    let target_name = args[0].clone();
    let Some(source) = session.shape(&args[1]) else {
        return Err("mkoffsetshape: shape is null".to_string());
    };
    let distance = real(session, &args[2])?;
    let tolerance = parse_tolerance(session, args, 3)?;
    let _intersection = match args.get(4) {
        Some(text) => real(session, text)? != 0.0,
        None => false,
    };
    let _self_inter = match args.get(5) {
        Some(text) => real(session, text)? != 0.0,
        None => false,
    };
    let join_mode = match args.get(6).map(String::as_str) {
        Some("i") => OffsetJoinMode::Intersection,
        Some("t") => OffsetJoinMode::Tangent,
        _ => OffsetJoinMode::Arc,
    };
    let _remove_internal_edges = match args.get(7) {
        Some(text) => real(session, text)? != 0.0,
        None => false,
    };
    let tolerances = draw_tolerances(tolerance);
    let join = join_option(join_mode, &tolerances)?;
    let options = OffsetOptions {
        join,
        certify: false,
    };
    let body = offset_whole(&source, distance, &options, &tolerances)?;
    session.set_shape(&target_name, body);
    Ok(String::new())
}

/// `offsetshapesimple result shape offset [solid] [tol]`.
pub fn offsetshapesimple(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 3 {
        return Err("Syntax error".to_string());
    }
    let target_name = args[0].clone();
    let Some(source) = session.shape(&args[1]) else {
        return Ok("Input shape is null".to_string());
    };
    let distance = real(session, &args[2])?;
    if !distance.is_finite() || distance.abs() <= ocad_kernel::precision::LINEAR * 1.0e-3 {
        return Ok("Null offset value".to_string());
    }
    let make_solid = args
        .get(3)
        .is_some_and(|flag| flag.eq_ignore_ascii_case("solid"));
    let tolerance = if make_solid {
        parse_tolerance(session, args, 4)?
    } else {
        parse_tolerance(session, args, 3)?
    };
    let tolerances = draw_tolerances(tolerance);
    let options = OffsetOptions {
        join: OffsetJoin::Sharp,
        certify: false,
    };
    let body = offset_whole(&source, distance, &options, &tolerances)?;
    session.set_shape(&target_name, body);
    Ok(String::new())
}

/// `unifysamedom result shape`: merges same-domain faces through the
/// healing same-domain pass.
pub fn unifysamedom(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.len() < 2 {
        return Err("Syntax error".to_string());
    }
    let Some(source) = session.shape(&args[1]) else {
        return Err("unifysamedom: shape is null".to_string());
    };
    let tolerances = draw_tolerances(CONFUSION);
    let options = ocad_healing::HealingOptions::new(tolerances);
    let repair = ocad_healing::unify_same_domain(&source, &options)
        .map_err(|error| format!("unifysamedom: {error}"))?;
    session.set_shape(&args[0], repair.body);
    Ok(String::new())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::primitives::{pcone, pcylinder};
    use crate::props::vprops;
    use crate::shapes::explode;
    use ocad_topo::SolidId;

    fn t() -> Tolerances {
        Tolerances::spike()
    }

    fn volume(session: &Session, name: &str) -> f64 {
        let body = session.shape(name).unwrap();
        ocad_topoalgo::solid_volume(&body, SolidId(0), &t()).unwrap()
    }

    #[test]
    fn offset_state_machine_offsets_a_solid() {
        let mut session = Session::new();
        pcylinder(&mut session, &["s".into(), "5".into(), "15".into()]).unwrap();
        offsetparameter(&mut session, &["1e-7".into(), "c".into(), "i".into()]).unwrap();
        offsetload(&mut session, &["s".into(), "1".into()]).unwrap();
        offsetperform(&mut session, &["result".into()]).unwrap();
        let v = volume(&session, "result");
        assert!(
            (v - std::f64::consts::PI * 36.0 * 17.0).abs() < 1.0e-3,
            "{v}"
        );
        let text = vprops(&mut session, &["result".into()]).unwrap();
        assert!(text.contains("Mass :"), "{text}");
    }

    #[test]
    fn offsetload_with_exploded_face_opens_the_shell() {
        let mut session = Session::new();
        pcylinder(&mut session, &["s".into(), "5".into(), "15".into()]).unwrap();
        explode(&mut session, &["s".into(), "f".into()]).unwrap();
        offsetparameter(&mut session, &["1e-7".into(), "c".into(), "i".into()]).unwrap();
        offsetload(&mut session, &["s".into(), "1".into(), "s_2".into()]).unwrap();
        offsetperform(&mut session, &["result".into()]).unwrap();
        let v = volume(&session, "result");
        assert!((v - 631.46).abs() < 0.02, "{v}");
    }

    #[test]
    fn offsetonface_changes_one_face_of_a_zero_base_offset() {
        let mut session = Session::new();
        pcylinder(&mut session, &["s".into(), "5".into(), "15".into()]).unwrap();
        offsetparameter(&mut session, &["1e-7".into(), "c".into(), "i".into()]).unwrap();
        offsetload(&mut session, &["s".into(), "0".into()]).unwrap();
        explode(&mut session, &["s".into(), "f".into()]).unwrap();
        offsetonface(&mut session, &["s_2".into(), "1".into()]).unwrap();
        offsetperform(&mut session, &["result".into()]).unwrap();
        assert!(session.shape("result").is_some());
        let v = volume(&session, "result");
        assert!(v.is_finite() && v > 0.0, "{v}");
    }

    #[test]
    fn offsetshape_and_thickshell_and_simple_wrap_the_core() {
        let mut session = Session::new();
        pcone(
            &mut session,
            &["s".into(), "10".into(), "5".into(), "20".into()],
        )
        .unwrap();
        offsetshape(&mut session, &["r".into(), "s".into(), "1".into()]).unwrap();
        let expected_round = ocad_modeling::offset_solid(
            &session.shape("s").unwrap(),
            1.0,
            &OffsetOptions {
                join: OffsetJoin::Round,
                certify: false,
            },
            &t(),
        )
        .map(|body| ocad_topoalgo::solid_volume(&body, SolidId(0), &t()).unwrap())
        .unwrap();
        let v = volume(&session, "r");
        assert!(
            (v - expected_round).abs() < 1.0e-3,
            "{v} vs {expected_round}"
        );
        offsetshapesimple(&mut session, &["q".into(), "s".into(), "-1".into()]).unwrap();
        let v = volume(&session, "q");
        assert!((v - 2462.04).abs() < 1.0, "{v}");
        thickshell(
            &mut session,
            &["t".into(), "s".into(), "-1".into(), "i".into()],
        )
        .unwrap();
        let v = volume(&session, "t");
        assert!((v - 2462.04).abs() < 1.0, "{v}");
        mkoffsetshape(
            &mut session,
            &[
                "m".into(),
                "s".into(),
                "1".into(),
                "1e-7".into(),
                "0".into(),
                "0".into(),
                "i".into(),
            ],
        )
        .unwrap();
        let v = volume(&session, "m");
        assert!((v - 5204.02).abs() < 1.0, "{v}");
        unifysamedom(&mut session, &["u".into(), "r".into()]).unwrap();
        assert!(session.shape("u").is_some());
    }

    #[test]
    fn offsetshape_with_bouchon_face_builds_the_open_shell() {
        let mut session = Session::new();
        crate::commands::box_cmd(
            &mut session,
            &["s".into(), "100".into(), "100".into(), "100".into()],
        )
        .unwrap();
        explode(&mut session, &["s".into(), "f".into()]).unwrap();
        offsetshape(
            &mut session,
            &["result".into(), "s".into(), "-10".into(), "s_1".into()],
        )
        .unwrap();
        let v = volume(&session, "result");
        assert!((v - 424000.0).abs() < 1.0, "{v}");
    }
}
