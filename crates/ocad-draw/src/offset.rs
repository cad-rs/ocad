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

/// Offset intersection mode selected by `offsetparameter` (`c`/`p`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum OffsetMode {
    /// Partial intersections; the reference default.
    #[default]
    Partial,
    /// Complete intersections (`c`).
    Complete,
}

impl OffsetMode {
    /// Parses the `offsetparameter` token (`p` partial, every other token
    /// complete, matching the reference's `strcmp(token, "p") != 0`).
    #[must_use]
    pub fn parse(token: &str) -> Self {
        if token == "p" {
            Self::Partial
        } else {
            Self::Complete
        }
    }

    /// The reference state-report label.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::Partial => "Partial",
            Self::Complete => "Complete",
        }
    }
}

/// Offset join style selected by `offsetparameter` / the command options.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum OffsetJoinMode {
    /// Rolling-ball arc join (the reference default).
    #[default]
    Arc,
    /// Extended-face intersection join.
    Intersection,
    /// Tangent join (accepted by the state parser, rejected by the kernel).
    Tangent,
}

impl OffsetJoinMode {
    /// Parses `a`/`i`/`t`; unknown tokens are rejected so callers can keep
    /// the previous state (the reference parameter command behavior).
    #[must_use]
    pub fn parse(token: &str) -> Option<Self> {
        match token {
            "a" => Some(Self::Arc),
            "i" => Some(Self::Intersection),
            "t" => Some(Self::Tangent),
            _ => None,
        }
    }

    /// The reference state-report label.
    #[must_use]
    pub fn label(self) -> &'static str {
        match self {
            Self::Arc => "Arc",
            Self::Intersection => "Intersection",
            Self::Tangent => "Tangent",
        }
    }

    /// Maps the DRAW join mode to the kernel join option.
    ///
    /// # Errors
    ///
    /// Returns an error for [`OffsetJoinMode::Tangent`], which the unified
    /// kernel path does not implement yet.
    pub fn kernel_join(self) -> Result<OffsetJoin, String> {
        match self {
            Self::Arc => Ok(OffsetJoin::Round),
            Self::Intersection => Ok(OffsetJoin::Sharp),
            Self::Tangent => Err("Tangent offset join is not supported".to_string()),
        }
    }
}

/// The argument bundle loaded by `offsetload`.
#[derive(Debug, Clone)]
pub struct LoadedOffset {
    source: Body,
    distance: f64,
    bouchons: Vec<FaceId>,
    thicken: bool,
    face_offsets: BTreeMap<FaceId, f64>,
}

impl LoadedOffset {
    /// The source body.
    #[must_use]
    pub fn source(&self) -> &Body {
        &self.source
    }

    /// The signed offset distance.
    #[must_use]
    pub fn distance(&self) -> f64 {
        self.distance
    }

    /// The closing faces resolved from the `offsetload` bouchon names.
    #[must_use]
    pub fn bouchons(&self) -> &[FaceId] {
        &self.bouchons
    }

    /// Whether closing faces were supplied (thick-solid mode).
    #[must_use]
    pub fn is_thicken(&self) -> bool {
        self.thicken
    }

    /// Per-face offsets set by `offsetonface`.
    #[must_use]
    pub fn face_offsets(&self) -> &BTreeMap<FaceId, f64> {
        &self.face_offsets
    }

    /// Sets or replaces one face's displacement.
    pub fn set_face_offset(&mut self, face: FaceId, distance: f64) {
        self.face_offsets.insert(face, distance);
    }
}

/// Persistent DRAW offset state (`offsetparameter` / `offsetload` / ...).
#[derive(Debug, Clone)]
pub struct OffsetState {
    tolerance: f64,
    mode: OffsetMode,
    join: OffsetJoinMode,
    remove_internal_edges: bool,
    loaded: Option<LoadedOffset>,
}

impl Default for OffsetState {
    fn default() -> Self {
        Self {
            tolerance: CONFUSION,
            mode: OffsetMode::Partial,
            join: OffsetJoinMode::Arc,
            remove_internal_edges: false,
            loaded: None,
        }
    }
}

impl OffsetState {
    /// The configured linear tolerance.
    #[must_use]
    pub fn tolerance(&self) -> f64 {
        self.tolerance
    }

    /// The configured intersection mode.
    #[must_use]
    pub fn mode(&self) -> OffsetMode {
        self.mode
    }

    /// The configured join mode.
    #[must_use]
    pub fn join_mode(&self) -> OffsetJoinMode {
        self.join
    }

    /// Whether internal edges are requested removed.
    #[must_use]
    pub fn remove_internal_edges(&self) -> bool {
        self.remove_internal_edges
    }

    /// The loaded offset request, if any.
    #[must_use]
    pub fn loaded(&self) -> Option<&LoadedOffset> {
        self.loaded.as_ref()
    }

    /// Tolerances derived from the configured linear tolerance.
    #[must_use]
    pub fn tolerances(&self) -> Tolerances {
        draw_tolerances(self.tolerance)
    }

    /// Kernel options for the current state.
    ///
    /// # Errors
    ///
    /// Returns an error for an unsupported join mode.
    pub fn kernel_options(&self) -> Result<OffsetOptions, String> {
        Ok(OffsetOptions {
            join: self.join.kernel_join()?,
            certify: false,
        })
    }

    /// Applies parsed `offsetparameter` arguments.
    pub fn configure(
        &mut self,
        tolerance: f64,
        mode: OffsetMode,
        join: Option<OffsetJoinMode>,
        remove_internal_edges: bool,
    ) {
        if tolerance.is_finite() && tolerance > 0.0 {
            self.tolerance = tolerance;
        }
        self.mode = mode;
        if let Some(join) = join {
            self.join = join;
        }
        self.remove_internal_edges = remove_internal_edges;
    }

    /// The no-argument reference state report.
    #[must_use]
    pub fn describe(&self) -> String {
        let internal = if self.remove_internal_edges {
            "Remove"
        } else {
            "Keep"
        };
        format!(
            " offsetparameter Tol Inter(c/p) JoinType(a/i/t) [RemoveInternalEdges(r/k)]\n Current Values\n   --> Tolerance : {}\n   --> TheInter  : {}\n   --> TheJoin   : {}\n   --> Internal Edges : {}\n",
            trim_zeros(&format!("{}", self.tolerance)),
            self.mode.label(),
            self.join.label(),
            internal,
        )
    }
}

/// The output of one loaded offset execution.
#[derive(Debug, Clone)]
pub struct OffsetExecution {
    /// The resulting body.
    pub body: Body,
    /// Provenance records for history translation.
    pub records: Vec<OffsetSheetRecord>,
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
    let _ = tolerance;
    mode.kernel_join()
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

/// Resolves named face shapes against a source body (invalid names ignored,
/// matching the reference's null-face skip).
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

/// Offsets a whole body through the kernel operation matching its shape
/// class: solid, single face, or sheet.
///
/// # Errors
///
/// Returns the kernel error text when the offset is refused.
pub fn offset_whole(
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

/// [`offset_whole`] keeping the kernel provenance records.
///
/// # Errors
///
/// Returns the kernel error text when the offset is refused.
pub fn offset_whole_with_records(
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

/// Executes a loaded offset request with the supplied kernel options.
///
/// Closing faces select shell mode (signed thickness), per-face offsets
/// select the per-face path, and everything else offsets the whole body.
///
/// # Errors
///
/// Returns a typed command-level error text when the request is invalid or
/// the kernel refuses the offset.
pub fn execute_loaded(
    loaded: &LoadedOffset,
    options: &OffsetOptions,
    tolerances: &Tolerances,
) -> Result<OffsetExecution, String> {
    if loaded.thicken {
        if source_has_no_solid(&loaded.source) {
            return Err("thick solid expects a closed solid".to_string());
        }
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
            &loaded.bouchons,
            thickness,
            &shell_options,
            tolerances,
        )
        .map_err(|error| error.to_string())?;
        return Ok(OffsetExecution {
            body,
            records: Vec::new(),
        });
    }
    if loaded.face_offsets.is_empty() {
        let (body, records) =
            offset_whole_with_records(&loaded.source, loaded.distance, options, tolerances)?;
        return Ok(OffsetExecution { body, records });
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
    let (body, records) =
        offset_per_face_with_records(&loaded.source, &displacements, options, tolerances)
            .map_err(|error| error.to_string())?;
    Ok(OffsetExecution { body, records })
}

fn source_has_no_solid(source: &Body) -> bool {
    source.topo().len_solids() == 0
}

/// `offsetparameter [tol inter join [remove]]`: the reference offset state
/// machine.
pub fn offsetparameter(session: &mut Session, args: &[String]) -> Result<String, String> {
    if args.is_empty() {
        return Ok(session.offset.describe());
    }
    if args.len() < 3 {
        return Err("Syntax error".to_string());
    }
    let tolerance = real(session, &args[0])?;
    let mode = OffsetMode::parse(&args[1]);
    let join = OffsetJoinMode::parse(&args[2]);
    let remove = args.get(3).is_some_and(|flag| flag == "r");
    session.offset.configure(tolerance, mode, join, remove);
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
    let bouchons = resolve_faces(session, &source, &args[2..]);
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
            && let Some(face) = find_face(loaded.source(), &shape)
        {
            loaded.set_face_offset(face, value);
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
    let tolerances = session.offset.tolerances();
    let options = session
        .offset
        .kernel_options()
        .map_err(|error| format!("ERROR. offsetperform operation not done.\n{error}"))?;
    let execution = execute_loaded(&loaded, &options, &tolerances)
        .map_err(|error| format!("ERROR. offsetperform operation not done.\n{error}"))?;
    if session.history_needed {
        session.history = Some(crate::history::OperationHistory::from_offset(
            loaded.source(),
            &execution.body,
            &execution.records,
        ));
    }
    session.set_shape(&result_name, execution.body);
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
    let join_mode = args
        .get(3)
        .and_then(|token| OffsetJoinMode::parse(token))
        .unwrap_or(OffsetJoinMode::Arc);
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
    if args.len() == 3 {
        return offsetshapesimple(session, args);
    }
    let tolerance = parse_tolerance(session, args, 3)?;
    let _intersection = match args.get(4) {
        Some(text) => real(session, text)? != 0.0,
        None => false,
    };
    let _self_inter = match args.get(5) {
        Some(text) => real(session, text)? != 0.0,
        None => false,
    };
    let join_mode = args
        .get(6)
        .and_then(|token| OffsetJoinMode::parse(token))
        .unwrap_or(OffsetJoinMode::Arc);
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
    #[test]
    fn offset_state_api_parses_parameter_and_kernel_options() {
        let mut session = Session::new();
        let initial = session.offset.describe();
        assert!(initial.contains("TheInter  : Partial"), "{initial}");
        assert!(initial.contains("TheJoin   : Arc"), "{initial}");
        assert!(initial.contains("Internal Edges : Keep"), "{initial}");

        offsetparameter(
            &mut session,
            &["1e-5".into(), "c".into(), "i".into(), "r".into()],
        )
        .unwrap();
        assert_eq!(session.offset.tolerance(), 1e-5);
        assert_eq!(session.offset.mode(), OffsetMode::Complete);
        assert_eq!(session.offset.join_mode(), OffsetJoinMode::Intersection);
        assert!(session.offset.remove_internal_edges());
        let options = session.offset.kernel_options().unwrap();
        assert_eq!(options.join, OffsetJoin::Sharp);
        assert!(!options.certify);
        assert!(session.offset.describe().contains("TheInter  : Complete"));

        // An unknown join token leaves the previous join unchanged.
        offsetparameter(&mut session, &["1e-5".into(), "p".into(), "x".into()]).unwrap();
        assert_eq!(session.offset.mode(), OffsetMode::Partial);
        assert_eq!(session.offset.join_mode(), OffsetJoinMode::Intersection);
        assert!(!session.offset.remove_internal_edges());

        // Tangent is parsed for state reporting but rejected by execution.
        offsetparameter(&mut session, &["1e-5".into(), "c".into(), "t".into()]).unwrap();
        assert_eq!(session.offset.join_mode(), OffsetJoinMode::Tangent);
        assert!(session.offset.kernel_options().is_err());
    }

    #[test]
    fn execute_loaded_api_offsets_a_solid_and_returns_records() {
        let mut session = Session::new();
        pcylinder(&mut session, &["s".into(), "5".into(), "15".into()]).unwrap();
        offsetload(&mut session, &["s".into(), "1".into()]).unwrap();
        let loaded = session.offset.loaded().unwrap().clone();
        let options = OffsetOptions {
            join: OffsetJoin::Sharp,
            certify: false,
        };
        let execution = execute_loaded(&loaded, &options, &session.offset.tolerances()).unwrap();
        assert!(!execution.records.is_empty());
        let v = ocad_topoalgo::solid_volume(&execution.body, SolidId(0), &t()).unwrap();
        let expected = std::f64::consts::PI * 36.0 * 17.0;
        assert!((v - expected).abs() < 1e-3, "{v} vs {expected}");
    }

    #[test]
    fn offsetload_resolves_bouchons_and_marks_thick_solid() {
        let mut session = Session::new();
        pcylinder(&mut session, &["s".into(), "5".into(), "15".into()]).unwrap();
        explode(&mut session, &["s".into(), "f".into()]).unwrap();
        offsetload(&mut session, &["s".into(), "1".into(), "s_2".into()]).unwrap();
        let loaded = session.offset.loaded().unwrap();
        assert!(loaded.is_thicken());
        assert_eq!(loaded.bouchons().len(), 1);
        assert_eq!(loaded.distance(), 1.0);
        offsetonface(&mut session, &["s_2".into(), "0".into()]).unwrap();
        let loaded = session.offset.loaded().unwrap();
        assert_eq!(loaded.face_offsets().len(), 1);
    }

    #[test]
    fn offsetperform_reports_missing_state_and_tangent_join() {
        let mut session = Session::new();
        let error = offsetperform(&mut session, &["r".into()]).unwrap_err();
        assert!(error.contains("No offset shape loaded"), "{error}");

        pcylinder(&mut session, &["s".into(), "5".into(), "15".into()]).unwrap();
        offsetparameter(&mut session, &["1e-7".into(), "c".into(), "t".into()]).unwrap();
        offsetload(&mut session, &["s".into(), "1".into()]).unwrap();
        let error = offsetperform(&mut session, &["r".into()]).unwrap_err();
        assert!(error.contains("Tangent offset join"), "{error}");
    }

    #[test]
    fn mkoffsetshape_simple_form_and_zero_distance_guards() {
        let mut session = Session::new();
        pcone(
            &mut session,
            &["s".into(), "10".into(), "5".into(), "20".into()],
        )
        .unwrap();
        mkoffsetshape(&mut session, &["m".into(), "s".into(), "-1".into()]).unwrap();
        let v = volume(&session, "m");
        assert!((v - 2462.04).abs() < 1.0, "{v}");
        let text = offsetshapesimple(&mut session, &["z".into(), "s".into(), "0".into()]).unwrap();
        assert_eq!(text, "Null offset value");
        assert!(session.shape("z").is_none());
    }

    #[test]
    fn offset_mode_and_join_mode_api_contract() {
        assert_eq!(OffsetMode::parse("p"), OffsetMode::Partial);
        assert_eq!(OffsetMode::parse("c"), OffsetMode::Complete);
        assert_eq!(OffsetMode::parse("x"), OffsetMode::Complete);
        assert_eq!(OffsetMode::Partial.label(), "Partial");
        assert_eq!(OffsetMode::Complete.label(), "Complete");

        assert_eq!(OffsetJoinMode::parse("a"), Some(OffsetJoinMode::Arc));
        assert_eq!(
            OffsetJoinMode::parse("i"),
            Some(OffsetJoinMode::Intersection)
        );
        assert_eq!(OffsetJoinMode::parse("t"), Some(OffsetJoinMode::Tangent));
        assert_eq!(OffsetJoinMode::parse("x"), None);
        assert_eq!(
            OffsetJoinMode::Arc.kernel_join().unwrap(),
            OffsetJoin::Round
        );
        assert_eq!(
            OffsetJoinMode::Intersection.kernel_join().unwrap(),
            OffsetJoin::Sharp
        );
        assert!(OffsetJoinMode::Tangent.kernel_join().is_err());
        assert_eq!(OffsetJoinMode::Arc.label(), "Arc");
        assert_eq!(OffsetJoinMode::Intersection.label(), "Intersection");
        assert_eq!(OffsetJoinMode::Tangent.label(), "Tangent");
    }

    #[test]
    fn command_handlers_reject_malformed_input() {
        let mut session = Session::new();
        assert!(offsetparameter(&mut session, &["1e-7".into(), "c".into()]).is_err());
        assert!(offsetload(&mut session, &["s".into()]).is_err());
        assert!(offsetload(&mut session, &["missing".into(), "1".into()]).is_err());
        assert!(offsetonface(&mut session, &["s_1".into()]).is_err());
        assert!(offsetshape(&mut session, &["r".into(), "s".into()]).is_err());
        assert!(offsetshape(&mut session, &["r".into(), "missing".into(), "1".into()]).is_err());
        assert!(thickshell(&mut session, &["r".into(), "missing".into(), "1".into()]).is_err());
        assert!(offsetshapesimple(&mut session, &["r".into(), "s".into()]).is_err());
        assert!(unifysamedom(&mut session, &["r".into()]).is_err());
        assert!(unifysamedom(&mut session, &["r".into(), "missing".into()]).is_err());
    }

    #[test]
    fn offsetshape_and_offsetcompshape_parse_faces_and_tolerances() {
        let mut session = Session::new();
        crate::commands::box_cmd(
            &mut session,
            &["s".into(), "100".into(), "100".into(), "100".into()],
        )
        .unwrap();
        explode(&mut session, &["s".into(), "f".into()]).unwrap();
        // Tolerance-first form: result shape offset tolerance face...
        offsetshape(
            &mut session,
            &[
                "with_tol".into(),
                "s".into(),
                "-10".into(),
                "1e-7".into(),
                "s_1".into(),
            ],
        )
        .unwrap();
        let v = volume(&session, "with_tol");
        assert!((v - 424000.0).abs() < 1.0, "{v}");
        // Face-first form (no tolerance).
        offsetcompshape(
            &mut session,
            &["comp".into(), "s".into(), "-10".into(), "s_1".into()],
        )
        .unwrap();
        let v = volume(&session, "comp");
        assert!((v - 424000.0).abs() < 1.0, "{v}");
    }

    #[test]
    fn thickshell_and_mkoffsetshape_map_join_modes() {
        let mut session = Session::new();
        pcone(
            &mut session,
            &["s".into(), "10".into(), "5".into(), "20".into()],
        )
        .unwrap();
        thickshell(
            &mut session,
            &["t".into(), "s".into(), "-1".into(), "i".into()],
        )
        .unwrap();
        let v = volume(&session, "t");
        assert!((v - 2462.04).abs() < 1.0, "{v}");
        thickshell(
            &mut session,
            &["t2".into(), "s".into(), "1".into(), "t".into()],
        )
        .expect_err("tangent join must be rejected");
        assert!(session.shape("t2").is_none());
        mkoffsetshape(
            &mut session,
            &[
                "m".into(),
                "s".into(),
                "1".into(),
                "1e-7".into(),
                "1".into(),
                "0".into(),
                "i".into(),
                "1".into(),
            ],
        )
        .unwrap();
        let v = volume(&session, "m");
        assert!((v - 5204.02).abs() < 1.0, "{v}");
    }

    #[test]
    fn offsetshapesimple_with_solid_flag_keeps_the_shape() {
        let mut session = Session::new();
        pcone(
            &mut session,
            &["s".into(), "10".into(), "5".into(), "20".into()],
        )
        .unwrap();
        offsetshapesimple(
            &mut session,
            &[
                "q".into(),
                "s".into(),
                "-1".into(),
                "solid".into(),
                "1e-7".into(),
            ],
        )
        .unwrap();
        let v = volume(&session, "q");
        assert!(v.is_finite() && v > 0.0, "{v}");
    }
}
