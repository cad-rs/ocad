//! The DRAW session state: the name table and the kernel bodies behind it.
//!
//! OCCT keeps one global map from variable name to `TopoDS_Shape`
//! (`DBRep::Set`/`DBRep::Get`), and every command combines shapes taken from
//! that one context. An ocad [`Body`] is a whole closed solid, so the session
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

/// A DRAW variable. OCCT stores shapes (DBRep), reals (`dset`), plain text and
/// geometric objects in one Tcl namespace backed by one drawable map; the ocad
/// runtime carries the kinds the command surface produces and keeps them
/// apart the way the OCCT maps do — a shape lookup never sees a curve and
/// vice versa.
#[derive(Clone)]
#[allow(clippy::large_enum_variant)] // the shape IS the session payload; boxing every clone costs more than the padding
pub enum Var {
    Shape(Body),
    /// DrawTrSurf curve carrier (`DrawTrSurf::Set(name, Geom_Curve)`).
    Curve(Curve3),
    /// The Geom2d half (`DrawTrSurf::Set(name, Geom2d_Curve)`).
    Curve2(Curve2),
    /// `GeometryTest_DrawableQualifiedCurve2d` (the qcircle/qline carrier):
    /// the curve plus its GccEnt tangency qualifier.
    QualifiedCurve2(Curve2, ocad_geomalgo::GccPosition),
    /// `DrawTrSurf::Set(name, gp_Pnt)`.
    Pnt3(Point3<f64>),
    /// `DrawTrSurf::Set(name, gp_Pnt2d)`.
    Pnt2(Point2<f64>),
    /// `DrawTrSurf::Set(name, Geom_Surface)`.
    Surface(CarrierSurface),
    /// `DrawTrSurf::Set(name, Poly_Polygon2D)` — the bare node list.
    Polygon2(Vec<Point2<f64>>),
    Num(f64),
}

/// A surface carrier: the underlying surface plus, for a
/// Geom_RectangularTrimmedSurface, the accessible `(u1, u2, v1, v2)`
/// window in BASIS parameters (`Bounds()` answers the window, the
/// parametrization stays the basis one).
#[derive(Clone)]
pub struct CarrierSurface {
    pub surface: Surface,
    pub window: Option<(f64, f64, f64, f64)>,
}

impl CarrierSurface {
    /// OCCT `Geom_Surface::Bounds`: the trimmed window when carried, the
    /// natural bounds otherwise (angle-parameterized kinds own one u-turn;
    /// revolution surfaces answer the same).
    pub fn bounds(&self) -> (f64, f64, f64, f64) {
        if let Some(w) = self.window {
            return w;
        }
        match &self.surface {
            Surface::Plane(s) => {
                // The plane is infinite in both directions; its DRAW
                // natural bounds are the infinite uv range.
                let _ = s;
                (
                    f64::NEG_INFINITY,
                    f64::INFINITY,
                    f64::NEG_INFINITY,
                    f64::INFINITY,
                )
            }
            Surface::Cylinder(_) | Surface::Cone(_) => {
                (0.0, std::f64::consts::TAU, f64::NEG_INFINITY, f64::INFINITY)
            }
            Surface::Sphere(_) => (
                0.0,
                std::f64::consts::TAU,
                -std::f64::consts::FRAC_PI_2,
                std::f64::consts::FRAC_PI_2,
            ),
            Surface::Torus(_) => (0.0, std::f64::consts::TAU, 0.0, std::f64::consts::TAU),
            Surface::Spline(s) => {
                let ((u0, u1), (v0, v1)) = s.domain();
                (u0, u1, v0, v1)
            }
            Surface::Revolution(s) => {
                let (v0, v1) = s.v_domain();
                (0.0, std::f64::consts::TAU, v0, v1)
            }
            Surface::Offset(s) => match s.domain() {
                Ok(((u0, u1), (v0, v1))) => (u0, u1, v0, v1),
                Err(_) => (
                    f64::NEG_INFINITY,
                    f64::INFINITY,
                    f64::NEG_INFINITY,
                    f64::INFINITY,
                ),
            },
        }
    }

    /// Position at `(u, v)` (basis parameters).
    pub fn point(&self, u: f64, v: f64) -> Result<Point3<f64>, ocad_brep::GeomError> {
        self.surface.point(u, v)
    }
}

/// `Draw::Get(name, double&)` — the numeric-variable half of the DRAW variable
/// namespace (`Draw_Number`, set by `dset`).
impl crate::expr::NumericVars for Session {
    fn get(&mut self, name: &str) -> Option<f64> {
        match self.vars.get(name) {
            Some(Var::Num(v)) => Some(*v),
            _ => None,
        }
    }
}

/// One DRAW numeric argument: `Draw::Atof` with the session as the variable
/// namespace. Returns `None` when OCCT would set `Draw_ParseFailed`.
pub fn draw_real(session: &mut Session, text: &str) -> Option<f64> {
    let mut out = 0.0;
    crate::expr::parse_real(text, session, &mut out).then_some(out)
}

/// The shared numeric-argument read of every command: OCCT `Draw::Atof`
/// (Draw_VariableCommands.cxx L1230-1248) — the expression parser's PREFIX
/// value is returned regardless of trailing garbage.
pub fn real(session: &mut Session, text: &str) -> Result<f64, String> {
    Ok(crate::expr::atof(text, session))
}

/// Three consecutive numeric arguments starting at `at` (`gp_Pnt`/`gp_Vec`).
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

pub struct Session {
    pub vars: HashMap<String, Var>,
    /// OCCT `Draw_Drawable3D::Protected` — the names `protect` marks
    /// (Draw_VariableCommands.cxx L380-L397). `dset SCALE 100; protect SCALE`
    /// in every corpus begin script relies on the mark.
    pub protected: HashSet<String>,
    /// Tcl `upvar` links mirrored from the interpreter (`local -> other`).
    /// OCCT's `Draw::Get(name)` resolves the Tcl VARIABLE `name` before the
    /// drawable lookup; the prelude's `upvar` wrapper forwards every link
    /// here (protocol frame `A`).
    pub aliases: HashMap<String, String>,
    /// DRAW's cout channel: text a handler prints. The server drains it into
    /// the reply's output line, which the Tcl prelude emits with
    /// `puts -nonewline`.
    pub out: String,
}

impl Session {
    pub fn new() -> Self {
        // A fresh DRAWEXE process starts with the elapsed-limit watcher
        // disarmed; a cargo-borne corpus sweep hosts one session per case
        // in one process, so a case's `cpulimit` must not kill the whole
        // sweep after its session is gone (harness::disarm_elapsed_limit).
        crate::harness::disarm_elapsed_limit();
        let mut vars = HashMap::new();
        // OCCT `Draw::Set` predefines these numeric variables at startup and
        // marks every one of them PROTECTED (Draw_VariableCommands.cxx
        // L1369-L1379); corpus scripts also use them in expressions
        // (`atan2(1,2)*180/pi`).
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
        }
    }

    /// OCCT `Message::SendWarning() << ...` (the DRAW cout channel).
    pub fn warn(&mut self, text: &str) {
        self.out.push_str("Warning : ");
        self.out.push_str(text);
        self.out.push('\n');
    }

    /// Resolve a DRAW variable name through the mirrored `upvar` links —
    /// OCCT `Draw::Get(name)` reads the Tcl VARIABLE `name`, so a link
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

    /// OCCT `DBRep::Get(name)` with the default `theToComplain = false`: a
    /// missing name or a non-shape variable is `IsNull()`, never an error.
    pub fn shape(&self, name: &str) -> Option<Body> {
        let key = self.resolve_name(name);
        match self.vars.get(&key) {
            Some(Var::Shape(s)) => Some(s.clone()),
            _ => None,
        }
    }

    /// The 3D carrier view of a name: bare curves carry their natural
    /// domain; trimmed carriers carry their window as the domain (the
    /// trimmed window IS the basis parameterization — OCCT's
    /// Geom_TrimmedCurve does not re-base).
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
        if let Some(Var::QualifiedCurve2(c, _)) = self.vars.get(&key) {
            // The qualified carrier reads as its curve everywhere a plain
            // 2D carrier does (the OCCT drawable IS-A curve drawable).
            let c2 = c.clone();
            let domain = match &c2 {
                Curve2::Trimmed(t2) => (t2.u1, t2.u2),
                Curve2::Offset(o) => match &o.basis {
                    Curve2::Circle(_) | Curve2::Ellipse(_) => (0.0, std::f64::consts::TAU),
                    _ => (f64::NEG_INFINITY, f64::INFINITY),
                },
                Curve2::Spline(s) => s.domain(),
                Curve2::Circle(_) | Curve2::Ellipse(_) => (0.0, std::f64::consts::TAU),
                Curve2::Line(_) | Curve2::Parabola(_) | Curve2::Hyperbola(_) => {
                    (f64::NEG_INFINITY, f64::INFINITY)
                }
            };
            return Some(Carrier2 {
                domain,
                curve: c2,
                shift: 0.0,
            });
        }
        match self.vars.get(&key) {
            Some(Var::Curve2(c)) => Some(Carrier2 {
                domain: match c {
                    Curve2::Line(_) | Curve2::Parabola(_) | Curve2::Hyperbola(_) => {
                        (f64::NEG_INFINITY, f64::INFINITY)
                    }
                    Curve2::Circle(_) | Curve2::Ellipse(_) => (0.0, std::f64::consts::TAU),
                    Curve2::Trimmed(t2) => (t2.u1, t2.u2),
                    Curve2::Offset(o) => match o.basis {
                        Curve2::Circle(_) | Curve2::Ellipse(_) => (0.0, std::f64::consts::TAU),
                        _ => (f64::NEG_INFINITY, f64::INFINITY),
                    },
                    Curve2::Spline(s) => s.domain(),
                },
                curve: c.clone(),
                shift: 0.0,
            }),

            _ => None,
        }
    }

    /// OCCT `DBRep::Set(name, shape)` — record the body under the DRAW name.
    pub fn set_shape(&mut self, name: &str, body: Body) {
        self.vars.insert(name.to_string(), Var::Shape(body));
    }

    /// `DrawTrSurf::GetCurve(name)`: a missing name and a name bound to a
    /// non-curve both yield `None`, matching the null handle the OCCT
    /// commands test before use.
    pub fn curve(&self, name: &str) -> Option<Curve3> {
        let key = self.resolve_name(name);
        match self.vars.get(&key) {
            Some(Var::Curve(c)) => Some(c.clone()),
            _ => None,
        }
    }

    /// `DrawTrSurf::Set(name, Geom_Curve)`.
    pub fn set_curve(&mut self, name: &str, curve: Curve3) {
        self.vars.insert(name.to_string(), Var::Curve(curve));
    }

    /// `DrawTrSurf::GetCurve2d(name)`.
    pub fn curve2d(&self, name: &str) -> Option<Curve2> {
        let key = self.resolve_name(name);
        match self.vars.get(&key) {
            Some(Var::Curve2(c)) => Some(c.clone()),
            _ => None,
        }
    }

    /// `DrawTrSurf::Set(name, Geom2d_Curve)`.
    pub fn set_curve2d(&mut self, name: &str, curve: Curve2) {
        self.vars.insert(name.to_string(), Var::Curve2(curve));
    }

    /// `Draw::Set(name, GeometryTest_DrawableQualifiedCurve2d)` — the
    /// qcircle/qline carrier.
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
    /// (`Draw::Get` downcast): `None` for missing names and for any other
    /// variable kind.
    pub fn qualified_curve2(&self, name: &str) -> Option<(Curve2, ocad_geomalgo::GccPosition)> {
        let key = self.resolve_name(name);
        match self.vars.get(&key) {
            Some(Var::QualifiedCurve2(curve, position)) => Some((curve.clone(), *position)),
            _ => None,
        }
    }

    /// `DrawTrSurf::GetPoint(name)`.
    pub fn point3(&self, name: &str) -> Option<Point3<f64>> {
        let key = self.resolve_name(name);
        match self.vars.get(&key) {
            Some(Var::Pnt3(p)) => Some(*p),
            _ => None,
        }
    }

    /// `DrawTrSurf::Set(name, gp_Pnt)`.
    pub fn set_point3(&mut self, name: &str, p: Point3<f64>) {
        self.vars.insert(name.to_string(), Var::Pnt3(p));
    }

    /// `DrawTrSurf::GetPoint2d(name)`.
    pub fn point2d(&self, name: &str) -> Option<Point2<f64>> {
        let key = self.resolve_name(name);
        match self.vars.get(&key) {
            Some(Var::Pnt2(p)) => Some(*p),
            _ => None,
        }
    }

    /// `DrawTrSurf::Set(name, gp_Pnt2d)`.
    pub fn set_point2d(&mut self, name: &str, p: Point2<f64>) {
        self.vars.insert(name.to_string(), Var::Pnt2(p));
    }

    /// `DrawTrSurf::GetSurface(name)`: a missing name and a name bound to
    /// a non-surface both yield `None`.
    pub fn surface(&self, name: &str) -> Option<CarrierSurface> {
        let key = self.resolve_name(name);
        match self.vars.get(&key) {
            Some(Var::Surface(s)) => Some(s.clone()),
            _ => None,
        }
    }

    /// `DrawTrSurf::Set(name, Geom_Surface)`.
    pub fn set_surface(&mut self, name: &str, carrier: CarrierSurface) {
        self.vars.insert(name.to_string(), Var::Surface(carrier));
    }

    /// `DrawTrSurf::GetPolygon2D(name)`.
    pub fn polygon2(&self, name: &str) -> Option<Vec<Point2<f64>>> {
        let key = self.resolve_name(name);
        match self.vars.get(&key) {
            Some(Var::Polygon2(nodes)) => Some(nodes.clone()),
            _ => None,
        }
    }

    /// `DrawTrSurf::Set(name, Poly_Polygon2D)`.
    pub fn set_polygon2(&mut self, name: &str, nodes: Vec<Point2<f64>>) {
        self.vars.insert(name.to_string(), Var::Polygon2(nodes));
    }

    /// OCCT `Draw::Get(name, double&)` — numeric DRAW variable lookup.
    pub fn num(&self, name: &str) -> Option<f64> {
        match self.vars.get(name) {
            Some(Var::Num(v)) => Some(*v),
            _ => None,
        }
    }

    pub fn set_num(&mut self, name: &str, value: f64) {
        self.vars.insert(name.to_string(), Var::Num(value));
    }

    /// OCCT `Draw::Set(name, null)` (the removal path): drop the table entry
    /// for `name` unless protected (the `tracevar` callback refuses the
    /// unset of a protected drawable, L754-L778). Returns whether the name
    /// was present and removable.
    pub fn erase_var(&mut self, name: &str) -> bool {
        if self.protected.contains(name) {
            return false;
        }
        self.vars.remove(name).is_some()
    }
}

impl Default for Session {
    fn default() -> Self {
        Self::new()
    }
}
