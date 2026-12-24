//! Kernel-neutral conformance adapter: the JSON-line protocol over the ocad
//! kernel, invoked as `cargo xtask conformance adapter`.
//!
//! One JSON request object per input line, one JSON reply object per output
//! line. Solids live in this worker behind positive integer handles. The
//! protocol surface is frozen in [`FUNCTIONS`] and [`COMMANDS`]; functions
//! this adapter does not offer yet answer a typed `unsupported` refusal.
//! An adapter is a thin mapping from protocol calls to kernel calls, so a
//! refusal kind reports what the kernel's own error says.

use std::collections::BTreeMap;
use std::io::{self, BufRead, Write};
use std::panic::{AssertUnwindSafe, catch_unwind};

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_brep::{Body, Pcurve};
use ocad_math::{Rigid3, Tolerances};
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, ShellId, SolidId, VertexId};
use ocad_topoalgo::{ClassifyCache, ClassifyError, PointClass};
use serde_json::{Value, json};

/// The protocol version this adapter speaks: `hello` reports it.
pub const PROTOCOL_VERSION: &str = "1.1.0";

/// The kernel name reported in `hello`.
pub const KERNEL_NAME: &str = "ocad";

/// The kernel release reported in `hello`.
pub const KERNEL_VERSION: &str = env!("CARGO_PKG_VERSION");

/// The linear tolerance the kernel declares, in mm.
pub const KERNEL_TOLERANCE: f64 = 1.0e-9;

/// Every function of protocol 1.1.0, in the order of the published API.
pub const FUNCTIONS: &[&str] = &[
    "box",
    "cylinder",
    "sphere",
    "torus",
    "cone",
    "extrude",
    "revolve",
    "screw",
    "loft",
    "loft_through",
    "sweep",
    "sweep_path",
    "slab",
    "union",
    "intersection",
    "difference",
    "union_all",
    "difference_all",
    "fillet",
    "fillet_radii",
    "fillet_variable",
    "fillet_conic",
    "fillet_g2",
    "fillet_setback",
    "fillet_setback_g2",
    "fillet_faces",
    "full_round",
    "chamfer",
    "chamfer_two",
    "chamfer_distances",
    "offset",
    "offset_faces",
    "delete_faces",
    "move_faces",
    "thicken",
    "shell",
    "draft",
    "write_step",
    "sew",
    "read_step",
    "volume",
    "area",
    "classify",
    "closest",
    "normal",
    "curvature",
    "check",
    "centroid",
    "inertia",
    "distance",
    "interference",
    "betti",
    "section_area",
    "section",
    "project",
    "bounding_box",
    "split",
    "mesh",
    "display",
    "raycast",
    "transform",
    "affine",
];

/// The functions this adapter offers, in protocol order.
pub const SUPPORTED_FUNCTIONS: &[&str] = &[
    "box",
    "cylinder",
    "sphere",
    "union",
    "intersection",
    "difference",
    "write_step",
    "sew",
    "read_step",
    "volume",
    "area",
    "classify",
    "check",
];

/// Why a kernel declined a request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RefusalKind {
    /// The kernel has no way to do what is asked.
    Unsupported,
    /// The request is at fault.
    Invalid,
    /// The kernel took the request as fair and could not carry it out.
    Failed,
}

impl RefusalKind {
    /// The wire word of the kind.
    pub fn word(self) -> &'static str {
        match self {
            RefusalKind::Unsupported => "unsupported",
            RefusalKind::Invalid => "invalid",
            RefusalKind::Failed => "failed",
        }
    }

    /// The kind a wire word names; an unknown or missing word is a failure.
    pub fn from_word(word: Option<&str>) -> RefusalKind {
        match word {
            Some("unsupported") => RefusalKind::Unsupported,
            Some("invalid") => RefusalKind::Invalid,
            _ => RefusalKind::Failed,
        }
    }
}

/// A declined request: its kind and the kernel's reason in its own words.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Refusal {
    /// Why the kernel declined.
    pub kind: RefusalKind,
    /// The kernel's reason.
    pub reason: String,
}

impl Refusal {
    /// Builds a refusal of the given kind.
    pub fn new(kind: RefusalKind, reason: impl Into<String>) -> Refusal {
        Refusal {
            kind,
            reason: reason.into(),
        }
    }

    /// The kernel does not offer the function or the arguments' geometry.
    pub fn unsupported(reason: impl Into<String>) -> Refusal {
        Refusal::new(RefusalKind::Unsupported, reason)
    }

    /// The request describes no valid input.
    pub fn invalid(reason: impl Into<String>) -> Refusal {
        Refusal::new(RefusalKind::Invalid, reason)
    }

    /// The kernel took the request as fair and could not carry it out.
    pub fn failed(reason: impl Into<String>) -> Refusal {
        Refusal::new(RefusalKind::Failed, reason)
    }

    /// The refusal as the wire reply object.
    pub fn to_value(&self) -> Value {
        json!({"err": self.reason, "kind": self.kind.word()})
    }
}

/// One reply line: a value, a refusal, or a recovered panic.
#[derive(Clone, Debug, PartialEq)]
pub enum Reply {
    /// The call completed.
    Ok(Value),
    /// The kernel declined the call.
    Err(Refusal),
    /// The kernel panicked; the worker carries on.
    Crash(String),
}

impl Reply {
    /// A completed call.
    pub fn ok(value: impl Into<Value>) -> Reply {
        Reply::Ok(value.into())
    }

    /// A declined call.
    pub fn err(refusal: Refusal) -> Reply {
        Reply::Err(refusal)
    }

    /// A recovered panic.
    pub fn crash(message: impl Into<String>) -> Reply {
        Reply::Crash(message.into())
    }

    /// The reply as the wire reply object.
    pub fn to_value(&self) -> Value {
        match self {
            Reply::Ok(value) => json!({"ok": value}),
            Reply::Err(refusal) => refusal.to_value(),
            Reply::Crash(message) => json!({"crash": message}),
        }
    }
}

/// The `hello` reply fields.
#[derive(Clone, Debug, PartialEq)]
pub struct Hello {
    /// Kernel name.
    pub name: String,
    /// Kernel release.
    pub version: String,
    /// Declared linear tolerance, mm.
    pub tolerance: f64,
    /// Kernel settings changed from the defaults.
    pub configuration: String,
    /// Protocol version.
    pub protocol: String,
    /// Functions the kernel offers.
    pub supports: Vec<String>,
}

impl Hello {
    /// The hello reply as a JSON value.
    pub fn to_value(&self) -> Value {
        json!({
            "name": self.name,
            "version": self.version,
            "tolerance": self.tolerance,
            "configuration": self.configuration,
            "protocol": self.protocol,
            "supports": self.supports,
        })
    }
}

/// One worker's solid table and dispatch state.
pub struct Adapter {
    solids: BTreeMap<u64, Body>,
    next: u64,
    tolerances: Tolerances,
}

impl Default for Adapter {
    fn default() -> Self {
        Adapter::new()
    }
}

impl Adapter {
    /// A fresh worker with no solids.
    pub fn new() -> Adapter {
        Adapter {
            solids: BTreeMap::new(),
            next: 1,
            tolerances: Tolerances::spike(),
        }
    }

    /// Releases every solid; handles stay monotonic across resets.
    pub fn reset(&mut self) {
        self.solids.clear();
    }

    /// The `hello` payload.
    pub fn hello(&self) -> Hello {
        Hello {
            name: KERNEL_NAME.to_string(),
            version: KERNEL_VERSION.to_string(),
            tolerance: KERNEL_TOLERANCE,
            configuration: String::new(),
            protocol: PROTOCOL_VERSION.to_string(),
            supports: self
                .supports()
                .iter()
                .filter(|name| FUNCTIONS.contains(name))
                .map(|name| (*name).to_string())
                .collect(),
        }
    }

    /// The functions this adapter offers.
    pub fn supports(&self) -> &'static [&'static str] {
        SUPPORTED_FUNCTIONS
    }

    /// Answers one parsed request.
    pub fn dispatch(&mut self, request: &Value) -> Reply {
        dispatch(self, request)
    }

    fn store(&mut self, body: Body) -> Value {
        let handle = self.next;
        self.next += 1;
        self.solids.insert(handle, body);
        json!(handle)
    }

    fn solid(&self, request: &Value, key: &str) -> Result<Body, Refusal> {
        let value = request
            .get(key)
            .ok_or_else(|| Refusal::failed(format!("`{key}` is missing")))?;
        let handle =
            integer(value).ok_or_else(|| Refusal::failed(format!("{value} is not a handle")))?;
        self.solids
            .get(&handle)
            .cloned()
            .ok_or_else(|| Refusal::failed(format!("no solid {handle}")))
    }
}

/// One command handler in the dispatch table.
#[derive(Clone, Copy)]
pub struct Command {
    /// Protocol command name.
    pub name: &'static str,
    /// Whether this adapter offers the command.
    pub offered: bool,
    /// Handler invoked for the command.
    pub handler: fn(&mut Adapter, &Value) -> Reply,
}

fn not_implemented(_adapter: &mut Adapter, _request: &Value) -> Reply {
    Reply::err(Refusal::unsupported(
        "this function is not supported by the adapter",
    ))
}

fn cmd_box(adapter: &mut Adapter, request: &Value) -> Reply {
    let frame = match parse_frame(request) {
        Ok(frame) => frame,
        Err(error) => return Reply::err(error),
    };
    let size = match vec3_field(request, "size") {
        Ok(size) => size,
        Err(error) => return Reply::err(error),
    };
    if size.iter().any(|side| *side <= 0.0) {
        return Reply::err(Refusal::invalid("box requires positive sides"));
    }
    match ocad_build::prim::box_solid([0.0; 3], size[0], size[1], size[2]) {
        Ok(local) => Reply::ok(adapter.store(place(local, &frame))),
        Err(error) => Reply::err(Refusal::failed(format!("box: {error}"))),
    }
}

fn cmd_cylinder(adapter: &mut Adapter, request: &Value) -> Reply {
    let frame = match parse_frame(request) {
        Ok(frame) => frame,
        Err(error) => return Reply::err(error),
    };
    let radius = match number_field(request, "radius") {
        Ok(value) => value,
        Err(error) => return Reply::err(error),
    };
    let height = match number_field(request, "height") {
        Ok(value) => value,
        Err(error) => return Reply::err(error),
    };
    if radius <= 0.0 {
        return Reply::err(Refusal::invalid("cylinder requires a positive radius"));
    }
    if height <= 0.0 {
        return Reply::err(Refusal::invalid("cylinder requires a positive height"));
    }
    match ocad_build::prim::cylinder_solid(radius, height) {
        Ok(local) => Reply::ok(adapter.store(place(local, &frame))),
        Err(error) => Reply::err(Refusal::failed(format!("cylinder: {error}"))),
    }
}

fn cmd_sphere(adapter: &mut Adapter, request: &Value) -> Reply {
    let frame = match parse_frame(request) {
        Ok(frame) => frame,
        Err(error) => return Reply::err(error),
    };
    let radius = match number_field(request, "radius") {
        Ok(value) => value,
        Err(error) => return Reply::err(error),
    };
    if radius <= 0.0 {
        return Reply::err(Refusal::invalid("sphere requires a positive radius"));
    }
    match ocad_build::prim::sphere_solid(radius) {
        Ok(local) => Reply::ok(adapter.store(place(local, &frame))),
        Err(error) => Reply::err(Refusal::failed(format!("sphere: {error}"))),
    }
}

fn boolean_command(adapter: &mut Adapter, request: &Value, op: ocad_modeling::BoolOp) -> Reply {
    let a = match adapter.solid(request, "a") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    let b = match adapter.solid(request, "b") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    match ocad_modeling::boolean_with_builder(op, &a, &b, &adapter.tolerances) {
        Ok(body) => Reply::ok(adapter.store(body)),
        Err(error) => Reply::err(boolean_refusal(error)),
    }
}

fn cmd_union(adapter: &mut Adapter, request: &Value) -> Reply {
    boolean_command(adapter, request, ocad_modeling::BoolOp::Fuse)
}

fn cmd_intersection(adapter: &mut Adapter, request: &Value) -> Reply {
    boolean_command(adapter, request, ocad_modeling::BoolOp::Common)
}

fn cmd_difference(adapter: &mut Adapter, request: &Value) -> Reply {
    boolean_command(adapter, request, ocad_modeling::BoolOp::Cut)
}

fn cmd_volume(adapter: &mut Adapter, request: &Value) -> Reply {
    let body = match adapter.solid(request, "s") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    match body_volume(&body, &adapter.tolerances) {
        Ok(volume) => Reply::Ok(json!(volume)),
        Err(error) => Reply::err(error),
    }
}

fn cmd_area(adapter: &mut Adapter, request: &Value) -> Reply {
    let body = match adapter.solid(request, "s") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    match body_area(&body, &adapter.tolerances) {
        Ok(area) => Reply::Ok(json!(area)),
        Err(error) => Reply::err(error),
    }
}

fn cmd_check(adapter: &mut Adapter, request: &Value) -> Reply {
    let body = match adapter.solid(request, "s") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    let issues = check_body(&body, &adapter.tolerances);
    Reply::Ok(json!(issues))
}

fn cmd_classify(adapter: &mut Adapter, request: &Value) -> Reply {
    let body = match adapter.solid(request, "s") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    let points = match vec3_list(request, "points") {
        Ok(points) => points,
        Err(error) => return Reply::err(error),
    };
    let solids = body.topo().len_solids();
    if solids == 0 {
        let words: Vec<&str> = points.iter().map(|_| "out").collect();
        return Reply::Ok(json!(words));
    }
    let t = adapter.tolerances;
    let mut caches: Vec<ClassifyCache> = (0..solids).map(|_| ClassifyCache::new()).collect();
    let mut words = Vec::with_capacity(points.len());
    for point in &points {
        let p = Point3::new(point[0], point[1], point[2]);
        let mut inside = false;
        let mut on_boundary = false;
        for (index, cache) in caches.iter_mut().enumerate() {
            match ocad_topoalgo::classify_point_cached(&body, SolidId(index as u32), p, &t, cache) {
                Ok(PointClass::Inside) => {
                    inside = true;
                    break;
                }
                Ok(PointClass::OnBoundary) => on_boundary = true,
                Ok(PointClass::Outside) => {}
                Err(ClassifyError::Unsupported) => {
                    return Reply::err(Refusal::unsupported(
                        "classify is not supported for this solid",
                    ));
                }
                Err(error) => {
                    return Reply::err(Refusal::failed(format!("classify: {error}")));
                }
            }
        }
        words.push(if inside {
            "in"
        } else if on_boundary {
            "on"
        } else {
            "out"
        });
    }
    Reply::Ok(json!(words))
}

fn cmd_write_step(adapter: &mut Adapter, request: &Value) -> Reply {
    let body = match adapter.solid(request, "s") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    if body.topo().len_solids() == 0 && body.topo().len_faces() == 0 {
        return Reply::err(Refusal::failed("the empty solid has no STEP file"));
    }
    let options = ocad_step::StepWriteOptions::default();
    match ocad_step::write_step(&[&body], &options) {
        Ok(text) => Reply::Ok(json!(text)),
        Err(error) => Reply::err(Refusal::failed(format!("STEP write: {error}"))),
    }
}

fn cmd_sew(adapter: &mut Adapter, request: &Value) -> Reply {
    let Some(text) = request.get("text").and_then(Value::as_str) else {
        return Reply::err(Refusal::invalid("`text` is not a string"));
    };
    let Some(tolerance) = request.get("tolerance").and_then(Value::as_f64) else {
        return Reply::err(Refusal::invalid("`tolerance` is not a number"));
    };
    if !tolerance.is_finite() || tolerance <= 0.0 {
        return Reply::err(Refusal::invalid("`tolerance` must be positive"));
    }
    let file = match crate::step_parse::parse_mapped(text.as_bytes()) {
        Ok(file) => file,
        Err(error) => return Reply::err(Refusal::invalid(error)),
    };
    let mut effective = adapter.tolerances;
    if let Some(uncertainty) = file.uncertainty_mm {
        effective.linear = effective.linear.max(uncertainty);
    }
    let bodies = match file.instantiated_bodies(&effective) {
        Ok(bodies) => bodies,
        Err(error) => return Reply::err(Refusal::invalid(format!("instantiate: {error}"))),
    };
    if bodies.is_empty() {
        return Reply::err(Refusal::failed("no faces to sew"));
    }
    let refs: Vec<&Body> = bodies.iter().collect();
    let mut options = ocad_healing::HealingOptions::new(effective);
    options.sew_tolerance = tolerance;
    let sewn = match ocad_healing::sew(&refs, &options) {
        Ok(result) => result,
        Err(error) => return Reply::err(Refusal::failed(format!("sew: {error}"))),
    };
    if sewn.body.topo().len_solids() == 0 {
        return Reply::err(Refusal::failed("sewn faces do not close into a solid"));
    }
    Reply::ok(adapter.store(sewn.body))
}

fn cmd_read_step(adapter: &mut Adapter, request: &Value) -> Reply {
    let Some(text) = request.get("text").and_then(Value::as_str) else {
        return Reply::err(Refusal::invalid("`text` is not a string"));
    };
    match read_step_body(text, adapter.tolerances) {
        Ok(body) => Reply::ok(adapter.store(body)),
        Err(error) => Reply::err(error),
    }
}

fn cmd_reset(adapter: &mut Adapter, _request: &Value) -> Reply {
    adapter.reset();
    Reply::Ok(Value::Null)
}

fn cmd_hello(adapter: &mut Adapter, _request: &Value) -> Reply {
    Reply::Ok(adapter.hello().to_value())
}

/// The frozen dispatch table: every protocol function has an entry, and the
/// `offered` flag is what `hello.supports` derives from.
pub static COMMANDS: &[Command] = &[
    Command {
        name: "box",
        offered: true,
        handler: cmd_box,
    },
    Command {
        name: "cylinder",
        offered: true,
        handler: cmd_cylinder,
    },
    Command {
        name: "sphere",
        offered: true,
        handler: cmd_sphere,
    },
    Command {
        name: "torus",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "cone",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "extrude",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "revolve",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "screw",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "loft",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "loft_through",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "sweep",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "sweep_path",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "slab",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "union",
        offered: true,
        handler: cmd_union,
    },
    Command {
        name: "intersection",
        offered: true,
        handler: cmd_intersection,
    },
    Command {
        name: "difference",
        offered: true,
        handler: cmd_difference,
    },
    Command {
        name: "union_all",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "difference_all",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "fillet",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "fillet_radii",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "fillet_variable",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "fillet_conic",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "fillet_g2",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "fillet_setback",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "fillet_setback_g2",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "fillet_faces",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "full_round",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "chamfer",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "chamfer_two",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "chamfer_distances",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "offset",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "offset_faces",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "delete_faces",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "move_faces",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "thicken",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "shell",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "draft",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "write_step",
        offered: true,
        handler: cmd_write_step,
    },
    Command {
        name: "sew",
        offered: true,
        handler: cmd_sew,
    },
    Command {
        name: "read_step",
        offered: true,
        handler: cmd_read_step,
    },
    Command {
        name: "volume",
        offered: true,
        handler: cmd_volume,
    },
    Command {
        name: "area",
        offered: true,
        handler: cmd_area,
    },
    Command {
        name: "classify",
        offered: true,
        handler: cmd_classify,
    },
    Command {
        name: "closest",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "normal",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "curvature",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "check",
        offered: true,
        handler: cmd_check,
    },
    Command {
        name: "centroid",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "inertia",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "distance",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "interference",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "betti",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "section_area",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "section",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "project",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "bounding_box",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "split",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "mesh",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "display",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "raycast",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "transform",
        offered: false,
        handler: not_implemented,
    },
    Command {
        name: "affine",
        offered: false,
        handler: not_implemented,
    },
];

/// Answers one parsed request through the dispatch table.
pub fn dispatch(adapter: &mut Adapter, request: &Value) -> Reply {
    let Some(command) = request.get("cmd").and_then(Value::as_str) else {
        return Reply::err(Refusal::unsupported("unknown command `null`"));
    };
    match command {
        "hello" => return cmd_hello(adapter, request),
        "reset" => return cmd_reset(adapter, request),
        _ => {}
    }
    match COMMANDS.iter().find(|entry| entry.name == command) {
        Some(entry) if entry.offered => (entry.handler)(adapter, request),
        Some(_) => Reply::err(Refusal::unsupported(format!(
            "`{command}` is not supported by the adapter"
        ))),
        None => Reply::err(Refusal::unsupported(format!("unknown command `{command}`"))),
    }
}

/// Handles one input line and returns the reply line (without the newline).
pub fn handle_line(adapter: &mut Adapter, line: &str) -> String {
    let reply = match serde_json::from_str::<Value>(line) {
        Err(error) => Reply::err(Refusal::failed(format!("not JSON: {error}"))),
        Ok(request) => match catch_unwind(AssertUnwindSafe(|| adapter.dispatch(&request))) {
            Ok(reply) => reply,
            Err(payload) => Reply::crash(panic_message(&payload)),
        },
    };
    serde_json::to_string(&reply.to_value())
        .unwrap_or_else(|_| "{\"err\":\"cannot encode reply\",\"kind\":\"failed\"}".to_string())
}

/// Answers lines until the reader closes. A panic becomes a `crash` reply;
/// the worker carries on. Blank lines are answered as malformed requests.
pub fn serve<R: BufRead, W: Write>(
    adapter: &mut Adapter,
    input: R,
    output: &mut W,
) -> io::Result<()> {
    let quiet = std::panic::take_hook();
    std::panic::set_hook(Box::new(|_| {}));
    let result = (|| {
        for line in input.lines() {
            let line = line?;
            let reply = handle_line(adapter, &line);
            writeln!(output, "{reply}")?;
            output.flush()?;
        }
        Ok(())
    })();
    std::panic::set_hook(quiet);
    result
}

/// Serves the protocol on the process's stdin and stdout; stdin closing
/// ends the worker with success.
pub fn serve_stdio() -> io::Result<()> {
    let mut adapter = Adapter::new();
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut out = stdout.lock();
    serve(&mut adapter, stdin.lock(), &mut out)
}

/// The `conformance adapter` entry point: serves the protocol on stdin and
/// stdout.
pub fn run(args: &[String]) -> Result<(), String> {
    if !args.is_empty() {
        return Err(format!(
            "usage: cargo xtask conformance adapter  (unknown argument {})",
            args[0]
        ));
    }
    serve_stdio().map_err(|error| format!("adapter io: {error}"))
}

fn panic_message(payload: &(dyn std::any::Any + Send)) -> String {
    payload
        .downcast_ref::<String>()
        .cloned()
        .or_else(|| {
            payload
                .downcast_ref::<&str>()
                .map(|text| (*text).to_string())
        })
        .unwrap_or_else(|| "panic".to_string())
}

fn integer(value: &Value) -> Option<u64> {
    const MAX: u64 = 1 << 53;
    if let Some(n) = value.as_u64() {
        return (n <= MAX).then_some(n);
    }
    let d = value.as_f64()?;
    (d >= 0.0 && d <= MAX as f64 && d.fract() == 0.0).then_some(d as u64)
}

fn number_field(request: &Value, key: &str) -> Result<f64, Refusal> {
    request
        .get(key)
        .and_then(Value::as_f64)
        .filter(|value| value.is_finite())
        .ok_or_else(|| Refusal::invalid(format!("`{key}` is not a finite number")))
}

fn vector(value: &Value, what: &str) -> Result<Vector3<f64>, Refusal> {
    let Some(items) = value.as_array() else {
        return Err(Refusal::invalid(format!("`{what}` is not an array")));
    };
    if items.len() != 3 {
        return Err(Refusal::invalid(format!("`{what}` is not a 3-vector")));
    }
    let mut out = [0.0; 3];
    for (slot, item) in out.iter_mut().zip(items) {
        *slot = item
            .as_f64()
            .filter(|value| value.is_finite())
            .ok_or_else(|| Refusal::invalid(format!("`{what}` holds a non-finite number")))?;
    }
    Ok(Vector3::new(out[0], out[1], out[2]))
}

fn vec3_field(request: &Value, key: &str) -> Result<[f64; 3], Refusal> {
    let value = request
        .get(key)
        .ok_or_else(|| Refusal::invalid(format!("`{key}` is missing")))?;
    let v = vector(value, key)?;
    Ok([v[0], v[1], v[2]])
}

fn vec3_list(request: &Value, key: &str) -> Result<Vec<[f64; 3]>, Refusal> {
    let value = request
        .get(key)
        .ok_or_else(|| Refusal::invalid(format!("`{key}` is missing")))?;
    let items = value
        .as_array()
        .ok_or_else(|| Refusal::invalid(format!("`{key}` is not an array")))?;
    items
        .iter()
        .enumerate()
        .map(|(index, item)| {
            let v = vector(item, &format!("{key}[{index}]"))?;
            Ok([v[0], v[1], v[2]])
        })
        .collect()
}

#[derive(Clone, Debug)]
struct Frame {
    origin: Vector3<f64>,
    x: Vector3<f64>,
    y: Vector3<f64>,
    z: Vector3<f64>,
}

fn parse_frame(request: &Value) -> Result<Frame, Refusal> {
    let frame = request
        .get("frame")
        .ok_or_else(|| Refusal::invalid("`frame` is missing"))?;
    let axis = |key: &str| -> Result<Vector3<f64>, Refusal> {
        let value = frame
            .get(key)
            .ok_or_else(|| Refusal::invalid(format!("frame `{key}` is missing")))?;
        let v = vector(value, &format!("frame.{key}"))?;
        if (v.norm() - 1.0).abs() > 1.0e-7 {
            return Err(Refusal::invalid(format!(
                "frame axis `{key}` is not unit length"
            )));
        }
        Ok(v)
    };
    let origin = {
        let value = frame
            .get("origin")
            .ok_or_else(|| Refusal::invalid("frame `origin` is missing"))?;
        vector(value, "frame.origin")?
    };
    let x = axis("x")?;
    let y = axis("y")?;
    let z = axis("z")?;
    let near_zero = 1.0e-7;
    if x.dot(&y).abs() > near_zero || x.dot(&z).abs() > near_zero || y.dot(&z).abs() > near_zero {
        return Err(Refusal::invalid("frame axes are not orthogonal"));
    }
    if x.cross(&y).dot(&z) < 0.0 {
        return Err(Refusal::invalid("frame axes are not right-handed"));
    }
    Ok(Frame { origin, x, y, z })
}

fn place(body: Body, frame: &Frame) -> Body {
    let rotation = Matrix3::from_columns(&[frame.x, frame.y, frame.z]);
    let rigid = Rigid3::new(rotation, frame.origin);
    ocad_build::transformed_body(&body, &rigid)
}

fn boolean_refusal(error: ocad_modeling::BoolError) -> Refusal {
    match error {
        ocad_modeling::BoolError::UnsupportedGeometry(message) => Refusal::unsupported(message),
        other => Refusal::failed(other.to_string()),
    }
}

fn body_volume(body: &Body, t: &Tolerances) -> Result<f64, Refusal> {
    let mut total = 0.0;
    for index in 0..body.topo().len_solids() {
        let value = ocad_topoalgo::solid_volume(body, SolidId(index as u32), t)
            .map_err(|error| Refusal::failed(format!("volume: {error}")))?;
        total += value;
    }
    Ok(total)
}

fn body_area(body: &Body, t: &Tolerances) -> Result<f64, Refusal> {
    let mut total = 0.0;
    if body.topo().len_solids() > 0 {
        for index in 0..body.topo().len_solids() {
            let value = ocad_topoalgo::solid_area(body, SolidId(index as u32), t)
                .map_err(|error| Refusal::failed(format!("area: {error}")))?;
            total += value;
        }
    } else {
        for index in 0..body.topo().len_faces() {
            let face = FaceId(index as u32);
            let use_ = FaceUse {
                face,
                sense: ocad_topo::Sense::Forward,
            };
            let value = ocad_topoalgo::face_area(body, &use_, t)
                .map_err(|error| Refusal::failed(format!("area: {error}")))?;
            total += value;
        }
    }
    Ok(total)
}

fn check_body(body: &Body, t: &Tolerances) -> Vec<String> {
    let options = ocad_healing::HealingOptions::new(*t);
    let analysis = ocad_healing::analyze(body, &options);
    let mut issues = Vec::new();
    for defect in analysis.defects {
        if defect.is_validity_failure() {
            issues.push(format!("{defect:?}"));
        }
    }
    issues
}

fn read_step_body(text: &str, t: Tolerances) -> Result<Body, Refusal> {
    let file = crate::step_parse::parse_mapped(text.as_bytes()).map_err(Refusal::invalid)?;
    let mut effective = t;
    if let Some(uncertainty) = file.uncertainty_mm {
        effective.linear = effective.linear.max(uncertainty);
    }
    let bodies = file
        .instantiated_bodies(&effective)
        .map_err(|error| Refusal::invalid(format!("instantiate: {error}")))?;
    let mut iter = bodies.into_iter();
    let Some(first) = iter.next() else {
        return Err(Refusal::invalid("no bodies in file"));
    };
    if iter.len() == 0 {
        return Ok(first);
    }
    let mut combined = Body::new();
    append_body(&mut combined, &first)?;
    for body in iter {
        append_body(&mut combined, &body)?;
    }
    Ok(combined)
}

fn append_body(dst: &mut Body, src: &Body) -> Result<(), Refusal> {
    let topo = src.topo();
    let vertex_base = dst.topo().len_vertices() as u32;
    let edge_base = dst.topo().len_edges() as u32;
    let face_base = dst.topo().len_faces() as u32;
    let shell_base = dst.topo().len_shells() as u32;
    for index in 0..topo.len_vertices() {
        let vertex = VertexId(index as u32);
        let point = src
            .point(vertex)
            .map_err(|error| Refusal::failed(format!("STEP body: {error}")))?;
        let tolerance = src.vertex_tolerance(vertex).unwrap_or(1.0e-7);
        dst.add_vertex_with_tolerance(point, tolerance);
    }
    let vertex_map = |vertex: VertexId| VertexId(vertex_base + vertex.0);
    let edge_map = |edge: EdgeId| EdgeId(edge_base + edge.0);
    let face_map = |face: FaceId| FaceId(face_base + face.0);
    let shell_map = |shell: ShellId| ShellId(shell_base + shell.0);
    let map_loop = |loop_: &Loop| Loop {
        uses: loop_
            .uses
            .iter()
            .map(|use_| EdgeUse {
                edge: edge_map(use_.edge),
                sense: use_.sense,
            })
            .collect(),
    };
    for index in 0..topo.len_edges() {
        let edge = EdgeId(index as u32);
        let geometry = src
            .edge(edge)
            .map_err(|error| Refusal::failed(format!("STEP body: {error}")))?;
        let start = topo
            .edge_start(edge)
            .ok_or_else(|| Refusal::failed("STEP body: edge has no start"))?;
        let end = topo
            .edge_end(edge)
            .ok_or_else(|| Refusal::failed("STEP body: edge has no end"))?;
        let added = if geometry.degenerated {
            dst.add_degenerated_edge(vertex_map(start), geometry.tolerance)
        } else {
            dst.add_edge(
                vertex_map(start),
                vertex_map(end),
                geometry.curve.clone(),
                geometry.range,
                geometry.tolerance,
            )
        };
        if added.is_none() {
            return Err(Refusal::failed("STEP body: cannot copy edge"));
        }
    }
    for index in 0..topo.len_faces() {
        let face = FaceId(index as u32);
        let geometry = src
            .face(face)
            .map_err(|error| Refusal::failed(format!("STEP body: {error}")))?;
        let loops = topo
            .face_loops(face)
            .unwrap_or(&[])
            .iter()
            .map(&map_loop)
            .collect();
        let new_face = dst.add_face(
            loops,
            geometry.surface.clone(),
            geometry.sense,
            geometry.tolerance,
        );
        if let Some(internal) = topo.face_internal_loops(face) {
            for loop_ in internal {
                dst.add_internal_loop(new_face, map_loop(loop_))
                    .map_err(|error| Refusal::failed(format!("STEP body: {error}")))?;
            }
        }
        dst.set_face_window(new_face, geometry.window)
            .map_err(|error| Refusal::failed(format!("STEP body: {error}")))?;
        dst.set_face_outer(new_face, geometry.outer.clone())
            .map_err(|error| Refusal::failed(format!("STEP body: {error}")))?;
        for pcurve in &geometry.pcurves {
            let mapped = Pcurve {
                edge: edge_map(pcurve.edge),
                curve: pcurve.curve.clone(),
                range: pcurve.range,
                sense: pcurve.sense,
            };
            dst.add_face_pcurve(new_face, mapped)
                .map_err(|error| Refusal::failed(format!("STEP body: {error}")))?;
        }
    }
    for index in 0..topo.len_shells() {
        let shell = ShellId(index as u32);
        let faces = topo
            .shell_faces(shell)
            .unwrap_or(&[])
            .iter()
            .map(|use_| FaceUse {
                face: face_map(use_.face),
                sense: use_.sense,
            })
            .collect();
        let tolerance = src.shell_tolerance(shell).unwrap_or(1.0e-7);
        dst.add_shell(faces, tolerance);
    }
    for index in 0..topo.len_solids() {
        let solid = SolidId(index as u32);
        let shell = topo
            .solid_shell(solid)
            .ok_or_else(|| Refusal::failed("STEP body: solid has no shell"))?;
        let voids = topo
            .solid_voids(solid)
            .unwrap_or(&[])
            .iter()
            .map(|void| shell_map(*void))
            .collect();
        dst.add_solid_with_voids(shell_map(shell), voids)
            .ok_or_else(|| Refusal::failed("STEP body: cannot copy solid"))?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Cursor;

    fn identity_frame() -> Value {
        json!({
            "origin": [0.0, 0.0, 0.0],
            "x": [1.0, 0.0, 0.0],
            "y": [0.0, 1.0, 0.0],
            "z": [0.0, 0.0, 1.0],
        })
    }

    fn ok_value(reply: Reply) -> Value {
        match reply {
            Reply::Ok(value) => value,
            other => panic!("expected ok, got {other:?}"),
        }
    }

    fn call(adapter: &mut Adapter, request: Value) -> Reply {
        adapter.dispatch(&request)
    }

    #[test]
    fn hello_and_supports_are_the_frozen_surface() {
        assert_eq!(
            SUPPORTED_FUNCTIONS,
            &[
                "box",
                "cylinder",
                "sphere",
                "union",
                "intersection",
                "difference",
                "write_step",
                "sew",
                "read_step",
                "volume",
                "area",
                "classify",
                "check",
            ]
        );
        for name in SUPPORTED_FUNCTIONS {
            assert!(
                FUNCTIONS.contains(name),
                "{name} not in the protocol surface"
            );
            let entry = COMMANDS
                .iter()
                .find(|entry| entry.name == *name)
                .expect("supported function has a command entry");
            assert!(entry.offered, "{name} entry must be offered");
        }
        assert_eq!(
            COMMANDS.len(),
            FUNCTIONS.len(),
            "every protocol function has one dispatch entry"
        );
        for name in FUNCTIONS {
            assert!(
                COMMANDS.iter().any(|entry| entry.name == *name),
                "{name} has no dispatch entry"
            );
        }
        let mut adapter = Adapter::new();
        let hello = ok_value(call(&mut adapter, json!({"cmd": "hello"})));
        assert_eq!(hello["name"], KERNEL_NAME);
        assert_eq!(hello["protocol"], PROTOCOL_VERSION);
        assert_eq!(hello["configuration"], "");
        assert_eq!(hello["supports"], json!(SUPPORTED_FUNCTIONS));
        let supported: Vec<&str> = hello["supports"]
            .as_array()
            .expect("supports array")
            .iter()
            .filter_map(Value::as_str)
            .collect();
        assert_eq!(supported, SUPPORTED_FUNCTIONS);
    }

    #[test]
    fn unknown_and_unimplemented_commands_refuse_as_unsupported() {
        let mut adapter = Adapter::new();
        for request in [
            json!({"cmd": "no_such_command"}),
            json!({}),
            json!({"cmd": "fillet", "s": 1, "edges": [], "radius": 1.0}),
            json!({"cmd": "distance", "a": 1, "b": 2}),
        ] {
            match call(&mut adapter, request) {
                Reply::Err(refusal) => assert_eq!(refusal.kind, RefusalKind::Unsupported),
                other => panic!("expected unsupported, got {other:?}"),
            }
        }
    }

    #[test]
    fn malformed_line_is_a_failed_refusal() {
        let mut adapter = Adapter::new();
        let line = handle_line(&mut adapter, "not json");
        let value: Value = serde_json::from_str(&line).expect("reply is JSON");
        assert_eq!(value["kind"], "failed");
        assert!(value["err"].as_str().is_some());
    }

    #[test]
    fn box_volume_area_check_and_reset() {
        let mut adapter = Adapter::new();
        let handle = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [2.0, 3.0, 4.0]}),
        ));
        assert_eq!(handle, json!(1));
        let volume = ok_value(call(&mut adapter, json!({"cmd": "volume", "s": 1})));
        assert_eq!(volume.as_f64(), Some(24.0));
        let area = ok_value(call(&mut adapter, json!({"cmd": "area", "s": 1})));
        assert_eq!(area.as_f64(), Some(52.0));
        let issues = ok_value(call(&mut adapter, json!({"cmd": "check", "s": 1})));
        assert_eq!(issues, json!([]));
        let reset = call(&mut adapter, json!({"cmd": "reset"}));
        assert_eq!(reset, Reply::Ok(Value::Null));
        match call(&mut adapter, json!({"cmd": "volume", "s": 1})) {
            Reply::Err(refusal) => assert_eq!(refusal.kind, RefusalKind::Failed),
            other => panic!("expected missing-solid failure, got {other:?}"),
        }
        let next = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [1.0, 1.0, 1.0]}),
        ));
        assert_eq!(next, json!(2), "handles stay monotonic across reset");
    }

    #[test]
    fn invalid_sizes_are_invalid_refusals() {
        let mut adapter = Adapter::new();
        for request in [
            json!({"cmd": "box", "frame": identity_frame(), "size": [0.0, 1.0, 1.0]}),
            json!({"cmd": "box", "frame": identity_frame(), "size": [1.0, -1.0, 1.0]}),
            json!({"cmd": "cylinder", "frame": identity_frame(), "radius": 0.0, "height": 1.0}),
            json!({"cmd": "cylinder", "frame": identity_frame(), "radius": 1.0, "height": -1.0}),
            json!({"cmd": "sphere", "frame": identity_frame(), "radius": 0.0}),
            json!({"cmd": "box", "frame": identity_frame(), "size": [1.0, 1.0]}),
        ] {
            match call(&mut adapter, request) {
                Reply::Err(refusal) => assert_eq!(refusal.kind, RefusalKind::Invalid),
                other => panic!("expected invalid refusal, got {other:?}"),
            }
        }
    }

    #[test]
    fn box_pair_booleans_meet_the_closed_forms() {
        let mut adapter = Adapter::new();
        let _ = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [4.0, 2.0, 2.0]}),
        ));
        let b_frame = json!({
            "origin": [1.0, 0.5, 1.0],
            "x": [1.0, 0.0, 0.0],
            "y": [0.0, 1.0, 0.0],
            "z": [0.0, 0.0, 1.0],
        });
        let _ = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": b_frame, "size": [2.0, 2.0, 2.0]}),
        ));
        let union = ok_value(call(&mut adapter, json!({"cmd": "union", "a": 1, "b": 2})));
        let common = ok_value(call(
            &mut adapter,
            json!({"cmd": "intersection", "a": 1, "b": 2}),
        ));
        let cut = ok_value(call(
            &mut adapter,
            json!({"cmd": "difference", "a": 1, "b": 2}),
        ));
        let volume = |adapter: &mut Adapter, handle: Value| -> f64 {
            ok_value(call(adapter, json!({"cmd": "volume", "s": handle})))
                .as_f64()
                .expect("volume number")
        };
        let (union, common, cut) = (
            union.as_u64().expect("union handle"),
            common.as_u64().expect("common handle"),
            cut.as_u64().expect("cut handle"),
        );
        let v_union = volume(&mut adapter, json!(union));
        let v_common = volume(&mut adapter, json!(common));
        let v_cut = volume(&mut adapter, json!(cut));
        let v_a = volume(&mut adapter, json!(1));
        let v_b = volume(&mut adapter, json!(2));
        assert!((v_a - 16.0).abs() < 1e-9);
        assert!((v_b - 8.0).abs() < 1e-9);
        assert!((v_common - 3.0).abs() < 1e-7, "common={v_common}");
        assert!((v_union + v_common - v_a - v_b).abs() < 1e-7);
        assert!((v_cut + v_common - v_a).abs() < 1e-7);
        for handle in [union, common, cut] {
            let issues = ok_value(call(&mut adapter, json!({"cmd": "check", "s": handle})));
            assert_eq!(issues, json!([]), "result {handle} must be valid");
        }
        let points = json!([[0.5, 0.5, 0.5], [2.0, 1.0, 1.5], [10.0, 10.0, 10.0]]);
        let sides = |adapter: &mut Adapter, handle: u64| -> Value {
            ok_value(call(
                adapter,
                json!({"cmd": "classify", "s": handle, "points": points}),
            ))
        };
        assert_eq!(sides(&mut adapter, union), json!(["in", "in", "out"]));
        assert_eq!(sides(&mut adapter, common), json!(["out", "in", "out"]));
        assert_eq!(sides(&mut adapter, cut), json!(["in", "out", "out"]));
    }

    #[test]
    fn step_round_trip_preserves_measurements() {
        let mut adapter = Adapter::new();
        let _ = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [2.0, 3.0, 4.0]}),
        ));
        let text = ok_value(call(&mut adapter, json!({"cmd": "write_step", "s": 1})));
        let text = text.as_str().expect("STEP text");
        assert!(text.contains("ISO-10303-21"));
        let handle = ok_value(call(
            &mut adapter,
            json!({"cmd": "read_step", "text": text}),
        ));
        let handle = handle.as_u64().expect("read handle");
        let volume = ok_value(call(&mut adapter, json!({"cmd": "volume", "s": handle})));
        assert_eq!(volume.as_f64(), Some(24.0));
        let area = ok_value(call(&mut adapter, json!({"cmd": "area", "s": handle})));
        assert_eq!(area.as_f64(), Some(52.0));
        let issues = ok_value(call(&mut adapter, json!({"cmd": "check", "s": handle})));
        assert_eq!(issues, json!([]));
    }

    #[test]
    fn serve_answers_lines_in_order() {
        let input = Cursor::new(
            "{\"cmd\":\"hello\"}\n{\"cmd\":\"box\",\"frame\":{\"origin\":[0,0,0],\"x\":[1,0,0],\"y\":[0,1,0],\"z\":[0,0,1]},\"size\":[1,1,1]}\n{\"cmd\":\"volume\",\"s\":1}\n",
        );
        let mut output = Vec::new();
        let mut adapter = Adapter::new();
        serve(&mut adapter, input, &mut output).expect("serve");
        let text = String::from_utf8(output).expect("utf8");
        let lines: Vec<Value> = text
            .lines()
            .map(|line| serde_json::from_str(line).expect("reply json"))
            .collect();
        assert_eq!(lines.len(), 3);
        assert_eq!(lines[0]["ok"]["protocol"], PROTOCOL_VERSION);
        assert_eq!(lines[1]["ok"], 1);
        assert_eq!(lines[2]["ok"], 1.0);
    }
}
