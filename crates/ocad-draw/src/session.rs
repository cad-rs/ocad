//! The DRAW session state: the name table and the kernel bodies behind it.
//!
//! The reference keeps one global map from variable name to shape, and
//! every command combines shapes taken from that one context. An ocad
//! [`Body`] is a whole closed solid, so the session
//! holds the name -> body table plus the numeric-variable namespace `dset`
//! populates, and nothing else. Shapes produced by a command are stored under
//! their DRAW name; identity is the name itself, which is exactly what the
//! corpus's `upvar`-mirrored lookups rely on.

use std::collections::{HashMap, HashSet};

use nalgebra::{Point2, Point3};
use ocad_brep::{Body, Curve3, Surface};
use ocad_geom::Curve2;

/// What a curve-carrier name resolves to: the underlying curve, its
/// accessible parameter window on the BASIS parametrization, and the shift
/// the carrier applies to its own argument. Trimming and offsetting are
/// kernel-level compound variants (ocad-brep `Curve3::Trimmed/Offset`),
/// so the window/shift view derives uniformly from `Curve3::domain()`.
#[derive(Clone)]
pub struct Carrier3 {
    pub curve: Curve3,
    /// The accessible window in basis parameters.
    pub domain: (f64, f64),
    /// `self_eval(u) = basis(u + shift)`; zero for bare carriers.
    pub shift: f64,
}

impl Carrier3 {
    /// Point at the carrier's own parameter `u`.
    pub fn point(&self, u: f64) -> Result<Point3<f64>, ocad_geom::GeomError> {
        self.curve
            .point(u + self.shift)
            .map_err(|_| ocad_geom::GeomError::NonFinite)
    }

    /// First derivative at the carrier's own parameter `u`.
    pub fn derivative(&self, u: f64) -> Result<nalgebra::Vector3<f64>, ocad_geom::GeomError> {
        self.curve
            .derivative(u + self.shift)
            .map_err(|_| ocad_geom::GeomError::NonFinite)
    }

    /// Second derivative at the carrier's own parameter `u`.
    pub fn second_derivative(
        &self,
        u: f64,
    ) -> Result<nalgebra::Vector3<f64>, ocad_geom::GeomError> {
        self.curve
            .second_derivative(u + self.shift)
            .map_err(|_| ocad_geom::GeomError::NonFinite)
    }
}

/// The 2D carrier view twin.
#[derive(Clone)]
pub struct Carrier2 {
    pub curve: Curve2,
    pub domain: (f64, f64),
    pub shift: f64,
}

impl Carrier2 {
    pub fn point(&self, u: f64) -> Point2<f64> {
        self.curve.point(u + self.shift)
    }

    pub fn derivative(&self, u: f64) -> nalgebra::Vector2<f64> {
        self.curve.derivative(u + self.shift)
    }

    pub fn second_derivative(&self, u: f64) -> nalgebra::Vector2<f64> {
        self.curve.second_derivative(u + self.shift)
    }
}

/// A DRAW variable. The reference stores shapes, reals (`dset`), plain text
/// and geometric objects in one Tcl namespace backed by one drawable map;
/// the ocad runtime carries the kinds the command surface produces and keeps
/// them apart the way the reference maps do — a shape lookup never sees a
/// curve and vice versa.
#[derive(Clone)]
#[allow(clippy::large_enum_variant)] // the shape IS the session payload; boxing every clone costs more than the padding
pub enum Var {
    Shape(Body),
    /// A curve carrier stored under a variable name, like the reference's
    /// curve setter.
    Curve(Curve3),
    /// The 2D curve half, like the reference's 2D curve setter.
    Curve2(Curve2),
    /// The qualified 2D curve (the qcircle/qline carrier): the curve plus
    /// its tangency qualifier.
    QualifiedCurve2(Curve2, ocad_geomalgo::GccPosition),
    /// Stores a 3D point under a variable name, like the reference's point
    /// setter.
    Pnt3(Point3<f64>),
    /// Stores a 2D point under a variable name, like the reference's 2D
    /// point setter.
    Pnt2(Point2<f64>),
    /// Stores a surface carrier under a variable name, like the reference's
    /// surface setter.
    Surface(CarrierSurface),
    /// Stores a 2D polygon (the bare node list) under a variable name, like
    /// the reference's polygon setter.
    Polygon2(Vec<Point2<f64>>),
    Num(f64),
}

/// A surface carrier: the underlying surface plus, for a trimmed window
/// carrier, the accessible `(u1, u2, v1, v2)`
/// window in BASIS parameters (the bounds query answers the window, the
/// parametrization stays the basis one).
#[derive(Clone)]
pub struct CarrierSurface {
    pub surface: Surface,
    pub window: Option<(f64, f64, f64, f64)>,
    /// Whether the window is a face's UV domain (the `bopcurves` /
    /// `bsection` face-face path) rather than a surface trim. A face
    /// domain's full-period seam is interior; a surface trim's is a
    /// boundary (docs/tech-selection.md §72).
    pub face_window: bool,
}

impl CarrierSurface {
    /// The reference bounds query: the trimmed window when carried, the
    /// natural bounds otherwise (angle-parameterized kinds own one u-turn;
    /// revolution surfaces answer the same).
    pub fn bounds(&self) -> (f64, f64, f64, f64) {
        if let Some(w) = self.window {
            return w;
        }
        self.surface.uv_bounds()
    }

    /// Position at `(u, v)` (basis parameters).
    pub fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, ocad_brep::BodyError> {
        self.surface.point(u, v)
    }
}

/// The numeric-variable half of the DRAW variable namespace (the numbers
/// `dset` stores).
impl crate::expr::NumericVars for Session {
    fn get(&mut self, name: &str) -> Option<f64> {
        self.num(name)
    }
}

/// One DRAW numeric argument: the reference expression evaluator with the
/// session as the variable namespace. Returns `None` when the reference
/// would flag a parse failure.
pub fn try_real(session: &mut Session, text: &str) -> Option<f64> {
    let mut out = 0.0;
    crate::expr::parse_real(text, session, &mut out).then_some(out)
}

/// The shared numeric-argument read of every command, with the reference
/// evaluator's semantics: the expression parser's value
/// is returned regardless of trailing garbage.
pub fn real(session: &mut Session, text: &str) -> Result<f64, String> {
    Ok(crate::expr::atof(text, session))
}

/// One DRAW integer argument (the reference semantics: the numeric
/// expression truncated toward zero).
pub fn int_arg(session: &mut Session, text: &str) -> Result<i32, String> {
    let v = real(session, text)?;
    if !v.is_finite() {
        return Err(format!("expected an integer, got {v:?}"));
    }
    Ok(v as i32)
}

/// Three consecutive numeric arguments starting at `at` (a point or vector).
pub fn triple_at(session: &mut Session, args: &[String], at: usize) -> Result<[f64; 3], String> {
    let mut xyz = [0.0f64; 3];
    for (k, slot) in xyz.iter_mut().enumerate() {
        *slot = real(session, &args[at + k])?;
    }
    Ok(xyz)
}

/// DRAW's `%g`-style real formatting shared by the props reports: trailing
/// fractional zeros (and a bare decimal point) are trimmed, with `0` for an
/// empty or `-` mantissa.
pub fn trim_zeros(text: &str) -> String {
    if text.contains('.') {
        let trimmed = text.trim_end_matches('0').trim_end_matches('.');
        if trimmed.is_empty() || trimmed == "-" {
            return "0".to_string();
        }
        return trimmed.to_string();
    }
    text.to_string()
}

/// BOP option state shared by the BOPTest option commands.
#[derive(Clone, Debug)]
pub struct BopOptions {
    pub run_parallel: bool,
    pub non_destructive: bool,
    pub fuzzy_value: f64,
    pub glue: i32,
    pub check_inverted: bool,
    pub use_obb: bool,
    pub draw_warn_shapes: bool,
    pub unify_edges: bool,
    pub unify_faces: bool,
    pub ang_tol: f64,
}

impl Default for BopOptions {
    fn default() -> Self {
        Self {
            run_parallel: false,
            non_destructive: false,
            fuzzy_value: ocad_kernel::precision::LINEAR,
            glue: 0,
            check_inverted: true,
            use_obb: false,
            draw_warn_shapes: false,
            unify_edges: false,
            unify_faces: false,
            ang_tol: ocad_kernel::precision::ANGULAR,
        }
    }
}

impl BopOptions {
    pub fn set_default(&mut self) {
        *self = Self::default();
    }
}

pub struct Session {
    pub vars: HashMap<String, Var>,
    /// The reference's protected flag — the names `protect` marks.
    /// `dset SCALE 100; protect SCALE`
    /// in every corpus begin script relies on the mark.
    pub protected: HashSet<String>,
    /// Tcl `upvar` links mirrored from the interpreter (`local -> other`).
    /// The reference resolves the Tcl VARIABLE `name` before the
    /// drawable lookup; the prelude's `upvar` wrapper forwards every link
    /// here (protocol frame `A`).
    pub aliases: HashMap<String, String>,
    /// DRAW's cout channel: text a handler prints. The server drains it into
    /// the reply's output line, which the Tcl prelude emits with
    /// `puts -nonewline`.
    pub out: String,
    /// The two-stage boolean pair: `bop s1 s2` stores it (the reference
    /// builds its intersection there; the ocad pipeline intersects inside
    /// its build step),
    /// `bopcommon`/`bopfuse`/`bopcut`/`boptuc` consume it.
    pub bop_pair: Option<(String, String)>,
    /// The cumulative BOP object/tool lists (`baddobjects`/`baddtools`
    /// append, `bclearobjects`/`bcleartools` drop). Objects are snapshotted
    /// when added (the reference stores shape handles, so reusing a DRAW
    /// variable name keeps the earlier shape); a missing name appends a
    /// null entry.
    pub bop_objects: Vec<Option<Body>>,
    pub bop_tools: Vec<Option<Body>>,
    /// BOP option state (`boptions` and the option setters).
    pub bop_options: BopOptions,
    /// The object snapshot `bfillds` prepared for the partition builders.
    pub bop_partition: Option<Vec<Body>>,
    /// The direct children of a restored compound shape, in file order:
    /// the reference `explode name` without a type letter stores these as
    /// `name_1..`. The flat body arena cannot keep the mixed-type compound
    /// hierarchy (a solid plus a free wire), so the reader records the
    /// top-level split beside it.
    pub shape_children: HashMap<String, Vec<Body>>,
    /// Restored or built single-wire containers (the reference shape kind);
    /// used to reproduce the wire-child occurrence length of fused wires.
    pub wire_shapes: HashSet<String>,
    /// Reference compound occurrence length for a lower-dimensional result.
    pub shape_length_override: HashMap<String, f64>,
    /// Offset command state machine (`offsetparameter`/`offsetload`/...).
    pub(crate) offset: crate::offset::OffsetState,
    /// Blend parameter state (`tolblend`/`continuityblend`).
    pub(crate) blend: crate::blend::BlendState,
    /// Whether operation handlers prepare history for `savehistory`
    /// (the reference's `setfillhistory` switch).
    pub history_needed: bool,
    /// The last prepared operation history.
    pub(crate) history: Option<crate::history::OperationHistory>,
    /// Named histories stored by `savehistory`.
    pub(crate) histories: HashMap<String, crate::history::OperationHistory>,
    /// The document namespace of the STEP/XDE command bridge.
    pub(crate) documents: HashMap<String, crate::step_doc::Document>,
    /// The interface static parameter table (`param`).
    pub(crate) params: HashMap<String, String>,
    /// Per-shape census overrides: a document compound counts its shared
    /// definition shapes once, as the reference `nbshapes` does.
    pub(crate) census_overrides: HashMap<String, [usize; 8]>,
    /// Per-shape `statshape` overrides for document shapes (solid, shell,
    /// face, free wire counts).
    pub(crate) statshape_overrides: HashMap<String, [usize; 4]>,
    /// Second-pass document payloads stored by `WriteStep` so re-reading the
    /// written file returns the post-write document state.
    pub(crate) written_steps: HashMap<String, crate::step_doc::StepDocument>,
}

impl Session {
    pub fn new() -> Self {
        // A fresh reference interpreter process starts with the elapsed-limit watcher
        // disarmed; a cargo-borne corpus sweep hosts one session per case
        // in one process, so a case's `cpulimit` must not kill the whole
        // sweep after its session is gone (harness::disarm_elapsed_limit).
        crate::harness::disarm_elapsed_limit();
        let mut vars = HashMap::new();
        // The reference predefines these numeric variables at startup and
        // marks every one of them PROTECTED; corpus scripts also use them in
        // expressions (`atan2(1,2)*180/pi`).
        vars.insert("pi".to_string(), Var::Num(std::f64::consts::PI));
        vars.insert("pinf".to_string(), Var::Num(f64::MAX));
        vars.insert("minf".to_string(), Var::Num(f64::MIN));
        let mut protected = HashSet::new();
        protected.insert("pi".to_string());
        protected.insert("pinf".to_string());
        protected.insert("minf".to_string());
        Session {
            vars,
            protected,
            aliases: HashMap::new(),
            out: String::new(),
            bop_pair: None,
            bop_objects: Vec::new(),
            bop_tools: Vec::new(),
            bop_options: BopOptions::default(),
            bop_partition: None,
            shape_children: HashMap::new(),
            wire_shapes: HashSet::new(),
            shape_length_override: HashMap::new(),
            offset: crate::offset::OffsetState::default(),
            blend: crate::blend::BlendState::default(),
            history_needed: true,
            history: None,
            histories: HashMap::new(),
            documents: HashMap::new(),
            params: HashMap::new(),
            census_overrides: HashMap::new(),
            statshape_overrides: HashMap::new(),
            written_steps: HashMap::new(),
        }
    }

    /// The reference's warning stream (the DRAW cout channel).
    pub fn warn(&mut self, text: &str) {
        self.out.push_str("Warning : ");
        self.out.push_str(text);
        self.out.push('\n');
    }

    /// Resolve a DRAW variable name through the mirrored `upvar` links —
    /// the reference reads the Tcl VARIABLE `name`, so a link
    /// `cc -> result` makes `cc` name the drawable stored under `result`.
    /// Self/cyclic links stop immediately.
    pub fn resolve_name(&self, name: &str) -> String {
        let mut cur = name.to_string();
        for _ in 0..16 {
            match self.aliases.get(&cur) {
                Some(next) if next != &cur => cur = next.clone(),
                _ => break,
            }
        }
        cur
    }

    /// The reference shape lookup with complaining disabled: a
    /// missing name or a non-shape variable is a null answer, never an error.
    pub fn shape(&self, name: &str) -> Option<Body> {
        let key = self.resolve_name(name);
        match self.vars.get(&key) {
            Some(Var::Shape(s)) => Some(s.clone()),
            _ => None,
        }
    }

    /// The 3D carrier view of a name: bare curves carry their natural
    /// domain; trimmed carriers carry their window as the domain (the
    /// trimmed window IS the basis parameterization — the reference
    /// trimmed curve does not re-base).
    pub fn carrier3(&self, name: &str) -> Option<Carrier3> {
        let key = self.resolve_name(name);
        match self.vars.get(&key) {
            Some(Var::Curve(c)) => Some(Carrier3 {
                domain: c.domain(),
                curve: c.clone(),
                shift: 0.0,
            }),
            _ => None,
        }
    }

    /// The 2D carrier view twin.
    pub fn carrier2(&self, name: &str) -> Option<Carrier2> {
        let key = self.resolve_name(name);
        let curve = match self.vars.get(&key) {
            // The qualified carrier reads as its curve everywhere a plain
            // 2D carrier does (the OCCT drawable IS-A curve drawable).
            Some(Var::QualifiedCurve2(c, _)) => c.clone(),
            Some(Var::Curve2(c)) => c.clone(),
            _ => return None,
        };
        Some(Carrier2 {
            domain: curve.domain(),
            curve,
            shift: 0.0,
        })
    }

    /// Record the body under the DRAW name (the reference's shape store).
    pub fn set_shape(&mut self, name: &str, body: Body) {
        let key = self.resolve_name(name);
        self.shape_children.remove(&key);
        self.wire_shapes.remove(&key);
        self.shape_length_override.remove(&key);
        self.vars.insert(key, Var::Shape(body));
    }

    /// Marks a stored shape as a single wire container.
    pub fn mark_wire_shape(&mut self, name: &str) {
        let key = self.resolve_name(name);
        self.wire_shapes.insert(key);
    }

    /// Whether the stored shape is a single wire container.
    pub fn is_wire_shape(&self, name: &str) -> bool {
        let key = self.resolve_name(name);
        self.wire_shapes.contains(&key)
    }

    /// Stores the reference compound occurrence length of a result shape.
    pub fn set_length_override(&mut self, name: &str, length: f64) {
        let key = self.resolve_name(name);
        self.shape_length_override.insert(key, length);
    }

    /// The occurrence length override, if any.
    pub fn length_override(&self, name: &str) -> Option<f64> {
        let key = self.resolve_name(name);
        self.shape_length_override.get(&key).copied()
    }

    /// Records the direct children of a restored compound shape.
    pub fn set_shape_children(&mut self, name: &str, children: Vec<Body>) {
        self.shape_children.insert(name.to_string(), children);
    }

    /// The recorded direct children of a restored compound shape.
    pub fn shape_children(&self, name: &str) -> Option<Vec<Body>> {
        let key = self.resolve_name(name);
        self.shape_children.get(&key).cloned()
    }

    /// The curve lookup: a missing name and a name bound to a
    /// non-curve both yield `None`, matching the null handle the reference
    /// commands test before use.
    pub fn curve(&self, name: &str) -> Option<Curve3> {
        let key = self.resolve_name(name);
        match self.vars.get(&key) {
            Some(Var::Curve(c)) => Some(c.clone()),
            _ => None,
        }
    }

    /// Stores a curve under a variable name, like the reference's curve
    /// setter.
    pub fn set_curve(&mut self, name: &str, curve: Curve3) {
        self.vars.insert(name.to_string(), Var::Curve(curve));
    }

    /// Looks a stored 2D curve up by variable name.
    pub fn curve2d(&self, name: &str) -> Option<Curve2> {
        let key = self.resolve_name(name);
        match self.vars.get(&key) {
            Some(Var::Curve2(c)) => Some(c.clone()),
            _ => None,
        }
    }

    /// Stores a 2D curve under a variable name, like the reference's 2D
    /// curve setter.
    pub fn set_curve2d(&mut self, name: &str, curve: Curve2) {
        self.vars.insert(name.to_string(), Var::Curve2(curve));
    }

    /// Stores the qcircle/qline carrier (curve plus tangency qualifier)
    /// under a variable name, like the reference's typed setter.
    pub fn set_qualified_curve2(
        &mut self,
        name: &str,
        curve: Curve2,
        position: ocad_geomalgo::GccPosition,
    ) {
        self.vars
            .insert(name.to_string(), Var::QualifiedCurve2(curve, position));
    }

    /// The qualified-carrier read the `circ2d3Tan` dispatch performs
    /// (a typed lookup): `None` for missing names and for any other
    /// variable kind.
    pub fn qualified_curve2(&self, name: &str) -> Option<(Curve2, ocad_geomalgo::GccPosition)> {
        let key = self.resolve_name(name);
        match self.vars.get(&key) {
            Some(Var::QualifiedCurve2(curve, position)) => Some((curve.clone(), *position)),
            _ => None,
        }
    }

    /// Looks a stored 3D point up by variable name.
    pub fn point3(&self, name: &str) -> Option<Point3<f64>> {
        let key = self.resolve_name(name);
        match self.vars.get(&key) {
            Some(Var::Pnt3(p)) => Some(*p),
            _ => None,
        }
    }

    /// Stores a 3D point under a variable name, like the reference's point
    /// setter.
    pub fn set_point3(&mut self, name: &str, p: Point3<f64>) {
        self.vars.insert(name.to_string(), Var::Pnt3(p));
    }

    /// Looks a stored 2D point up by variable name.
    pub fn point2d(&self, name: &str) -> Option<Point2<f64>> {
        let key = self.resolve_name(name);
        match self.vars.get(&key) {
            Some(Var::Pnt2(p)) => Some(*p),
            _ => None,
        }
    }

    /// Stores a 2D point under a variable name, like the reference's 2D
    /// point setter.
    pub fn set_point2d(&mut self, name: &str, p: Point2<f64>) {
        self.vars.insert(name.to_string(), Var::Pnt2(p));
    }

    /// The surface lookup: a missing name and a name bound to
    /// a non-surface both yield `None`.
    pub fn surface(&self, name: &str) -> Option<CarrierSurface> {
        let key = self.resolve_name(name);
        match self.vars.get(&key) {
            Some(Var::Surface(s)) => Some(s.clone()),
            _ => None,
        }
    }

    /// Stores a surface carrier under a variable name, like the reference's
    /// surface setter.
    pub fn set_surface(&mut self, name: &str, carrier: CarrierSurface) {
        self.vars.insert(name.to_string(), Var::Surface(carrier));
    }

    /// Looks a stored 2D polygon up by variable name.
    pub fn polygon2(&self, name: &str) -> Option<Vec<Point2<f64>>> {
        let key = self.resolve_name(name);
        match self.vars.get(&key) {
            Some(Var::Polygon2(nodes)) => Some(nodes.clone()),
            _ => None,
        }
    }

    /// Stores a 2D polygon (the bare node list) under a variable name, like
    /// the reference's polygon setter.
    pub fn set_polygon2(&mut self, name: &str, nodes: Vec<Point2<f64>>) {
        self.vars.insert(name.to_string(), Var::Polygon2(nodes));
    }

    /// Numeric DRAW variable lookup, the reference's number getter.
    pub fn num(&self, name: &str) -> Option<f64> {
        match self.vars.get(name) {
            Some(Var::Num(v)) => Some(*v),
            _ => None,
        }
    }

    pub fn set_num(&mut self, name: &str, value: f64) {
        self.vars.insert(name.to_string(), Var::Num(value));
    }

    /// Records the unique-subshape census attached to a stored shape.
    pub fn set_census_override(&mut self, name: &str, counts: [usize; 8]) {
        let key = self.resolve_name(name);
        self.census_overrides.insert(key, counts);
    }

    /// The recorded unique-subshape census of a stored shape, if any.
    pub fn census_override(&self, name: &str) -> Option<[usize; 8]> {
        let key = self.resolve_name(name);
        self.census_overrides.get(&key).copied()
    }

    /// Records the document shape contents attached to a stored shape.
    pub fn set_statshape_override(&mut self, name: &str, counts: [usize; 4]) {
        let key = self.resolve_name(name);
        self.statshape_overrides.insert(key, counts);
    }

    /// The recorded document shape contents of a stored shape, if any.
    pub fn statshape_override(&self, name: &str) -> Option<[usize; 4]> {
        let key = self.resolve_name(name);
        self.statshape_overrides.get(&key).copied()
    }

    /// The removal path of the reference's variable store: drop the table
    /// entry for `name` unless protected (the variable-trace callback
    /// refuses the unset of a protected drawable). Returns whether the name
    /// was present and removable.
    pub fn erase_var(&mut self, name: &str) -> bool {
        if self.protected.contains(name) {
            return false;
        }
        self.shape_children.remove(name);
        self.vars.remove(name).is_some()
    }
}

impl Default for Session {
    fn default() -> Self {
        Self::new()
    }
}
