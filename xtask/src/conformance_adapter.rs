//! Kernel-neutral conformance adapter: the JSON-line protocol over the ocad
//! kernel, invoked as `cargo xtask conformance adapter`.
//!
//! One JSON request object per input line, one JSON reply object per output
//! line. Solids live in this worker behind positive integer handles. The
//! protocol surface is frozen in [`FUNCTIONS`] and [`COMMANDS`]; functions
//! this adapter does not offer yet answer a typed `unsupported` refusal.
//! An adapter is a thin mapping from protocol calls to kernel calls, so a
//! refusal kind reports what the kernel's own error says.

use ocad_kernel::fast_path::{self, PathId};
use std::collections::BTreeMap;
use std::io::{self, BufRead, Write};
use std::panic::{AssertUnwindSafe, catch_unwind};

use nalgebra::{Matrix3, Point3, Vector3};
use ocad_brep::{Body, Pcurve};
use ocad_math::{Rigid3, Tolerances};
use ocad_topo::{EdgeId, EdgeUse, FaceId, FaceUse, Loop, ShellId, SolidId, VertexId};
use ocad_topoalgo::{ClassifyCache, ClassifyError, PointClass};
use serde_json::{Value, json};

mod modeling;
use modeling::{
    cmd_chamfer, cmd_chamfer_distances, cmd_chamfer_two, cmd_delete_faces, cmd_draft, cmd_extrude,
    cmd_fillet, cmd_fillet_conic, cmd_fillet_faces, cmd_fillet_g2, cmd_fillet_radii,
    cmd_fillet_variable, cmd_full_round, cmd_loft, cmd_loft_through, cmd_move_faces, cmd_offset,
    cmd_offset_faces, cmd_revolve, cmd_screw, cmd_shell, cmd_slab, cmd_sweep, cmd_sweep_path,
    cmd_thicken,
};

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
    /// Each stored solid's centroid and inertia, integrated once: the suite
    /// asks for both, one after the other, and a stored solid never changes.
    moments: BTreeMap<u64, Moments>,
}

/// A solid's centroid and inertia about it, `None` with no solid, or the
/// refusal of both.
type Moments = Result<Option<(Point3<f64>, Matrix3<f64>)>, Refusal>;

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
            moments: BTreeMap::new(),
        }
    }

    /// Releases every solid; handles stay monotonic across resets.
    pub fn reset(&mut self) {
        self.solids.clear();
        self.moments.clear();
    }

    /// The moments of the solid that `request[key]` names, from the cache
    /// or integrated now.
    fn moments(&mut self, request: &Value, key: &str) -> Moments {
        let value = request
            .get(key)
            .ok_or_else(|| Refusal::failed(format!("`{key}` is missing")))?;
        let handle =
            integer(value).ok_or_else(|| Refusal::failed(format!("{value} is not a handle")))?;
        if let Some(known) = self.moments.get(&handle) {
            return known.clone();
        }
        let body = self.solid_by_handle(handle)?;
        let moments = ocad_topoalgo::mass_moments(&body, &self.tolerances).map_err(query_refusal);
        self.moments.insert(handle, moments.clone());
        moments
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
        self.solid_by_handle(handle)
    }

    fn solid_by_handle(&self, handle: u64) -> Result<Body, Refusal> {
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

fn cmd_torus(adapter: &mut Adapter, request: &Value) -> Reply {
    let frame = match parse_frame(request) {
        Ok(frame) => frame,
        Err(error) => return Reply::err(error),
    };
    let major = match number_field(request, "major") {
        Ok(value) => value,
        Err(error) => return Reply::err(error),
    };
    let minor = match number_field(request, "minor") {
        Ok(value) => value,
        Err(error) => return Reply::err(error),
    };
    if minor <= 0.0 || major < minor {
        return Reply::err(Refusal::invalid(
            "torus requires major >= minor > 0, including the horn torus",
        ));
    }
    match ocad_build::prim::torus_solid(major, minor) {
        Ok(local) => Reply::ok(adapter.store(place(local, &frame))),
        Err(error) => Reply::err(Refusal::failed(format!("torus: {error}"))),
    }
}

fn cmd_cone(adapter: &mut Adapter, request: &Value) -> Reply {
    let frame = match parse_frame(request) {
        Ok(frame) => frame,
        Err(error) => return Reply::err(error),
    };
    let bottom = match number_field(request, "bottom") {
        Ok(value) => value,
        Err(error) => return Reply::err(error),
    };
    let top = match number_field(request, "top") {
        Ok(value) => value,
        Err(error) => return Reply::err(error),
    };
    let height = match number_field(request, "height") {
        Ok(value) => value,
        Err(error) => return Reply::err(error),
    };
    if height <= 0.0 || bottom < 0.0 || top < 0.0 || (bottom == 0.0 && top == 0.0) {
        return Reply::err(Refusal::invalid(
            "cone requires positive height, non-negative radii and at least one nonzero radius",
        ));
    }
    let local = if bottom == top {
        // Equal radii make the cone a cylinder.
        ocad_build::prim::cylinder_solid(bottom, height)
    } else if bottom == 0.0 {
        // The primitive keeps its apex on top: build the cone upside
        // down and turn it a half turn about x, back onto its base.
        ocad_build::prim::cone_solid(top, 0.0, height).map(|upside_down| {
            let turn = Matrix3::new(1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0);
            ocad_build::transformed_body(
                &upside_down,
                &Rigid3::new(turn, Vector3::new(0.0, 0.0, height)),
            )
        })
    } else {
        ocad_build::prim::cone_solid(bottom, top, height)
    };
    match local {
        Ok(local) => Reply::ok(adapter.store(place(local, &frame))),
        Err(error) => Reply::err(Refusal::failed(format!("cone: {error}"))),
    }
}

fn handle_list(request: &Value, key: &str) -> Result<Vec<u64>, Refusal> {
    let items = request
        .get(key)
        .and_then(Value::as_array)
        .ok_or_else(|| Refusal::invalid(format!("`{key}` is not an array")))?;
    items
        .iter()
        .enumerate()
        .map(|(index, item)| {
            integer(item)
                .ok_or_else(|| Refusal::invalid(format!("`{key}[{index}]` is not a handle")))
        })
        .collect()
}

fn cmd_union_all(adapter: &mut Adapter, request: &Value) -> Reply {
    let handles = match handle_list(request, "solids") {
        Ok(handles) => handles,
        Err(error) => return Reply::err(error),
    };
    if handles.len() < 2 {
        return Reply::err(Refusal::invalid("union_all requires at least two solids"));
    }
    // Solids proved apart fuse by copying, with no section work at all.
    let solids: Result<Vec<Body>, Refusal> = handles
        .iter()
        .map(|&handle| adapter.solid_by_handle(handle))
        .collect();
    let solids = match solids {
        Ok(solids) => solids,
        Err(error) => return Reply::err(error),
    };
    let refs: Vec<&Body> = solids.iter().collect();
    if let Some(fused) = fast_path::attempt(PathId::DisjointTools, || {
        ocad_modeling::fuse_disjoint(&refs, &adapter.tolerances)
            .ok()
            .flatten()
    }) {
        return Reply::ok(adapter.store(without_seams(fused, &adapter.tolerances)));
    }
    let mut result = match adapter.solid_by_handle(handles[0]) {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    for &handle in &handles[1..] {
        let body = match adapter.solid_by_handle(handle) {
            Ok(body) => body,
            Err(error) => return Reply::err(error),
        };
        result = match ocad_modeling::boolean_with_builder(
            ocad_modeling::BoolOp::Fuse,
            &result,
            &body,
            &adapter.tolerances,
        ) {
            Ok(body) => body,
            Err(error) => return Reply::err(boolean_refusal(error)),
        };
    }
    Reply::ok(adapter.store(without_seams(result, &adapter.tolerances)))
}

fn cmd_difference_all(adapter: &mut Adapter, request: &Value) -> Reply {
    let mut result = match adapter.solid(request, "target") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    let tools = match handle_list(request, "tools") {
        Ok(handles) => handles,
        Err(error) => return Reply::err(error),
    };
    if tools.is_empty() {
        return Reply::err(Refusal::invalid(
            "difference_all requires at least one tool",
        ));
    }
    // Tools proved apart from one another cut as one: a single section
    // pass over the target, not one per tool over a target grown by every
    // hole before it. Where that cut declines, the tools cut one by one.
    let bodies: Result<Vec<Body>, Refusal> = tools
        .iter()
        .map(|&handle| adapter.solid_by_handle(handle))
        .collect();
    let bodies = match bodies {
        Ok(bodies) => bodies,
        Err(error) => return Reply::err(error),
    };
    let refs: Vec<&Body> = bodies.iter().collect();
    if let Some(body) = fast_path::attempt(PathId::DisjointTools, || {
        let fused = ocad_modeling::fuse_disjoint(&refs, &adapter.tolerances).ok()??;
        ocad_modeling::boolean_with_builder(
            ocad_modeling::BoolOp::Cut,
            &result,
            &fused,
            &adapter.tolerances,
        )
        .ok()
    }) {
        return Reply::ok(adapter.store(without_seams(body, &adapter.tolerances)));
    }
    for handle in tools {
        let tool = match adapter.solid_by_handle(handle) {
            Ok(body) => body,
            Err(error) => return Reply::err(error),
        };
        result = match ocad_modeling::boolean_with_builder(
            ocad_modeling::BoolOp::Cut,
            &result,
            &tool,
            &adapter.tolerances,
        ) {
            Ok(body) => body,
            Err(error) => return Reply::err(boolean_refusal(error)),
        };
    }
    Reply::ok(adapter.store(without_seams(result, &adapter.tolerances)))
}

fn cmd_bounding_box(adapter: &mut Adapter, request: &Value) -> Reply {
    let body = match adapter.solid(request, "s") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    let Some(bounds) =
        ocad_topoalgo::body_bounds_tight(&body).or_else(|| ocad_topoalgo::body_bounds(&body))
    else {
        return Reply::err(Refusal::failed(
            "bounding box: body has no bounded geometry",
        ));
    };
    Reply::Ok(json!([
        [bounds.min.x, bounds.min.y, bounds.min.z],
        [bounds.max.x, bounds.max.y, bounds.max.z]
    ]))
}

fn cmd_mesh(adapter: &mut Adapter, request: &Value) -> Reply {
    let body = match adapter.solid(request, "s") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    let tolerance = match number_field(request, "tolerance") {
        Ok(value) if value > 0.0 => value,
        Ok(_) => return Reply::err(Refusal::invalid("mesh requires a positive tolerance")),
        Err(error) => return Reply::err(error),
    };
    let params = ocad_tess::TessellationParams::new(tolerance, 0.5);
    match ocad_tess::tessellate_body(&body, &params) {
        Ok(mesh) => {
            if let Some(failure) = mesh.errors.first() {
                return Reply::err(Refusal::failed(format!(
                    "mesh: face {:?}: {}",
                    failure.face, failure.reason
                )));
            }
            // Wind every face outward, whichever way its carrier faces.
            let flips = ocad_tess::outward_face_flips(&mesh);
            let mut triangles = mesh.triangles.clone();
            for (range, flip) in mesh.faces.iter().zip(flips) {
                if flip {
                    for triangle in triangles.iter_mut().skip(range.start).take(range.count) {
                        triangle.swap(1, 2);
                    }
                }
            }
            Reply::Ok(json!({
                "positions": mesh.vertices,
                "triangles": triangles,
            }))
        }
        Err(error) => Reply::err(Refusal::failed(format!("mesh: {error}"))),
    }
}

/// The protocol's view plane for a line of sight `d`: across `u = d x z`
/// (or `d x x` when `d` runs along z), up `v = -d x u`.
fn view_axes(d: Vector3<f64>) -> (Vector3<f64>, Vector3<f64>) {
    let across = d.cross(&Vector3::z());
    let across = if across.norm() <= 1.0e-12 * d.norm() {
        d.cross(&Vector3::x())
    } else {
        across
    };
    let u = across.normalize();
    (u, -d.cross(&u))
}

fn cmd_project(adapter: &mut Adapter, request: &Value) -> Reply {
    let body = match adapter.solid(request, "s") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    let direction = match vec3_field(request, "direction") {
        Ok(direction) => Vector3::from(direction),
        Err(error) => return Reply::err(error),
    };
    let Some(d) = direction.try_normalize(f64::MIN_POSITIVE) else {
        return Reply::err(Refusal::invalid("`direction` is the zero vector"));
    };
    let tolerance = match number_field(request, "tolerance") {
        Ok(value) if value > 0.0 => value,
        Ok(_) => return Reply::err(Refusal::invalid("`tolerance` must be positive")),
        Err(error) => return Reply::err(error),
    };
    let (u, v) = view_axes(d);
    let view = match ocad_hlr::HlrView::parallel(d, v) {
        Ok(view) => view,
        Err(error) => return Reply::err(Refusal::invalid(format!("project: {error}"))),
    };
    let mut params = ocad_hlr::HlrParams::new(tolerance);
    params.tolerances = adapter.tolerances;
    let curves = match ocad_hlr::hlr_lines(&body, &view, &params, &ocad_tess::CancelToken::never())
    {
        Ok(curves) => curves,
        Err(error) => return Reply::err(Refusal::failed(format!("project: {error}"))),
    };
    // A seam marks no change in the shape: the face that uses it twice
    // closes on itself there.
    let topo = body.topo();
    let is_seam = |edge: EdgeId| {
        (0..topo.len_faces()).any(|index| {
            let uses = topo
                .face_loops(FaceId(index as u32))
                .unwrap_or(&[])
                .iter()
                .flat_map(|loop_| loop_.uses.iter())
                .filter(|use_| use_.edge == edge)
                .count();
            uses >= 2
        })
    };
    let mut visible = Vec::new();
    let mut hidden = Vec::new();
    for curve in curves {
        if curve.kind == ocad_hlr::HlrLineKind::Smooth {
            continue;
        }
        if let ocad_hlr::HlrSource::Edge(edge) = curve.source
            && is_seam(edge)
        {
            continue;
        }
        let points: Vec<[f64; 2]> = curve
            .points
            .iter()
            .map(|p| {
                let p = Vector3::new(p[0], p[1], p[2]);
                [p.dot(&u), p.dot(&v)]
            })
            .collect();
        if points.len() < 2 {
            continue;
        }
        match curve.visibility {
            ocad_hlr::HlrVisibility::Hidden => hidden.push(points),
            // An undecided stretch grazes a face; it is drawn as seen.
            ocad_hlr::HlrVisibility::Visible | ocad_hlr::HlrVisibility::Uncertain => {
                visible.push(points)
            }
        }
    }
    Reply::Ok(json!({"visible": visible, "hidden": hidden}))
}

fn cmd_display(adapter: &mut Adapter, request: &Value) -> Reply {
    let body = match adapter.solid(request, "s") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    let tolerance = match number_field(request, "tolerance") {
        Ok(value) if value > 0.0 => value,
        Ok(_) => return Reply::err(Refusal::invalid("display requires a positive tolerance")),
        Err(error) => return Reply::err(error),
    };
    let display = match ocad_tess::display_body(&body, tolerance) {
        Ok(display) => display,
        Err(ocad_tess::DisplayError::InvalidInput { reason }) => {
            return Reply::err(Refusal::invalid(reason));
        }
        Err(error) => return Reply::err(Refusal::failed(format!("display: {error}"))),
    };
    let point = |p: &Point3<f64>| json!([p.x, p.y, p.z]);
    let faces: Vec<Value> = display
        .faces
        .iter()
        .map(|face| {
            json!({
                "positions": face.positions.iter().map(point).collect::<Vec<_>>(),
                "normals": face.normals.iter().map(|n| json!([n.x, n.y, n.z])).collect::<Vec<_>>(),
                "triangles": face.triangles,
            })
        })
        .collect();
    let index_of = |id: FaceId| display.faces.iter().position(|face| face.face == id);
    let mut edge_faces = Vec::with_capacity(display.edges.len());
    for edge in &display.edges {
        let mut indices = Vec::with_capacity(edge.faces.len());
        for &face in &edge.faces {
            match index_of(face) {
                Some(index) => indices.push(index),
                None => {
                    return Reply::err(Refusal::failed("display: an edge names a face it lacks"));
                }
            }
        }
        edge_faces.push(indices);
    }
    Reply::Ok(json!({
        "faces": faces,
        "edges": display.edges.iter().map(|e| e.points.iter().map(point).collect::<Vec<_>>()).collect::<Vec<_>>(),
        "edge_faces": edge_faces,
        "edge_turns": display.edges.iter().map(|e| e.turn.map_or(Value::Null, |t| json!(t))).collect::<Vec<_>>(),
        "edge_split": display.edges.iter().map(|e| e.split).collect::<Vec<_>>(),
        "seams": display.seams.iter().map(|s| s.iter().map(point).collect::<Vec<_>>()).collect::<Vec<_>>(),
    }))
}

/// A boolean's result with the faces it left side by side in one plane made
/// one, and so the straight edges they part. As it came where that cannot be done.
fn without_seams(body: Body, t: &Tolerances) -> Body {
    let options = ocad_healing::HealingOptions::new(*t);
    let Ok(repair) = ocad_healing::unify_planar_faces(&body, &options) else {
        return body;
    };
    let faces = |body: &Body| body.topo().len_faces();
    let edges = |body: &Body| body.topo().len_edges();
    let fewer = faces(&repair.body) < faces(&body) || edges(&repair.body) < edges(&body);
    if fewer && ocad_healing::analyze(&repair.body, &options).is_valid() {
        repair.body
    } else {
        body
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
        Ok(body) => Reply::ok(adapter.store(without_seams(body, &adapter.tolerances))),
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

fn query_refusal(error: ocad_topoalgo::QueryError) -> Refusal {
    match error {
        ocad_topoalgo::QueryError::InvalidInput { .. } => Refusal::invalid(error.to_string()),
        ocad_topoalgo::QueryError::NotImplemented { .. }
        | ocad_topoalgo::QueryError::UnsupportedGeometry { .. } => {
            Refusal::unsupported(error.to_string())
        }
    }
}

/// The suite's linear tolerance: `normal` and `curvature` read a point
/// within `10·ε` of the boundary as on it.
const SUITE_TOLERANCE: f64 = 1.0e-7;

/// Answers one per-point query for every point of `points`.
fn per_point(
    adapter: &Adapter,
    request: &Value,
    answer: impl Fn(&Body, Point3<f64>, &Tolerances) -> Result<Value, ocad_topoalgo::QueryError>,
) -> Reply {
    let body = match adapter.solid(request, "s") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    let points = match vec3_list(request, "points") {
        Ok(points) => points,
        Err(error) => return Reply::err(error),
    };
    let mut t = adapter.tolerances;
    t.linear = t.linear.max(SUITE_TOLERANCE);
    let mut answers = Vec::with_capacity(points.len());
    for point in points {
        match answer(&body, Point3::from(point), &t) {
            Ok(value) => answers.push(value),
            Err(error) => return Reply::err(query_refusal(error)),
        }
    }
    Reply::Ok(Value::Array(answers))
}

fn cmd_closest(adapter: &mut Adapter, request: &Value) -> Reply {
    per_point(adapter, request, |body, point, t| {
        ocad_topoalgo::closest_point(body, point, t).map(|q| json!([q.x, q.y, q.z]))
    })
}

fn cmd_normal(adapter: &mut Adapter, request: &Value) -> Reply {
    per_point(adapter, request, |body, point, t| {
        ocad_topoalgo::normal_at(body, point, t)
            .map(|n| n.map_or(Value::Null, |n| json!([n.x, n.y, n.z])))
    })
}

fn cmd_curvature(adapter: &mut Adapter, request: &Value) -> Reply {
    per_point(adapter, request, |body, point, t| {
        ocad_topoalgo::curvature_at(body, point, t).map(|k| k.map_or(Value::Null, |k| json!(k)))
    })
}

fn cmd_centroid(adapter: &mut Adapter, request: &Value) -> Reply {
    match adapter.moments(request, "s") {
        Ok(Some((point, _))) => Reply::Ok(json!([point.x, point.y, point.z])),
        Ok(None) => Reply::Ok(Value::Null),
        Err(error) => Reply::err(error),
    }
}

fn cmd_inertia(adapter: &mut Adapter, request: &Value) -> Reply {
    match adapter.moments(request, "s") {
        Ok(moments) => {
            let tensor = moments.map_or_else(Matrix3::zeros, |(_, tensor)| tensor);
            let rows: Vec<[f64; 3]> = (0..3)
                .map(|row| [tensor[(row, 0)], tensor[(row, 1)], tensor[(row, 2)]])
                .collect();
            Reply::Ok(json!(rows))
        }
        Err(error) => Reply::err(error),
    }
}

fn cmd_distance(adapter: &mut Adapter, request: &Value) -> Reply {
    let a = match adapter.solid(request, "a") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    let b = match adapter.solid(request, "b") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    match ocad_topoalgo::distance(&a, &b, &adapter.tolerances) {
        Ok(gap) => Reply::Ok(json!(gap)),
        Err(error) => Reply::err(query_refusal(error)),
    }
}

fn cmd_interference(adapter: &mut Adapter, request: &Value) -> Reply {
    let a = match adapter.solid(request, "a") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    let b = match adapter.solid(request, "b") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    let t = adapter.tolerances;
    let shared =
        match ocad_modeling::boolean_with_builder(ocad_modeling::BoolOp::Common, &a, &b, &t) {
            Ok(body) => body,
            Err(error) => return Reply::err(boolean_refusal(error)),
        };
    let volume = match body_volume(&shared, &t) {
        Ok(volume) => volume.max(0.0),
        Err(error) => return Reply::err(error),
    };
    // Solids that share material have no gap; the rest are measured.
    let gap = if volume > 0.0 {
        0.0
    } else {
        match ocad_topoalgo::distance(&a, &b, &t) {
            Ok(gap) => gap,
            Err(error) => return Reply::err(query_refusal(error)),
        }
    };
    Reply::Ok(json!({"volume": volume, "gap": gap}))
}

fn cmd_betti(adapter: &mut Adapter, request: &Value) -> Reply {
    let body = match adapter.solid(request, "s") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    match ocad_topoalgo::betti(&body, &adapter.tolerances) {
        Ok(counts) => Reply::Ok(json!(counts)),
        Err(error) => Reply::err(query_refusal(error)),
    }
}

fn cast_ray(
    adapter: &Adapter,
    body: &Body,
    (origin, direction): (&Value, &Value),
    cache: &mut ClassifyCache,
) -> Result<Vec<f64>, Refusal> {
    let origin = vector(origin, "origin")?;
    let direction = vector(direction, "direction")?;
    ocad_topoalgo::raycast_cached(
        body,
        Point3::from(origin),
        direction,
        &adapter.tolerances,
        cache,
    )
    .map_err(query_refusal)
}

fn cmd_raycast(adapter: &mut Adapter, request: &Value) -> Reply {
    let body = match adapter.solid(request, "s") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    if let Some(rays) = request.get("rays") {
        let Some(rays) = rays.as_array() else {
            return Reply::err(Refusal::invalid("`rays` is not an array"));
        };
        let mut answers = Vec::with_capacity(rays.len());
        // One cache for every ray of the request: the faces' ray tables
        // are built once.
        let mut cache = ClassifyCache::new();
        for (index, ray) in rays.iter().enumerate() {
            let Some([origin, direction]) = ray.as_array().map(Vec::as_slice) else {
                return Reply::err(Refusal::invalid(format!(
                    "`rays[{index}]` is not an origin and a direction"
                )));
            };
            match cast_ray(adapter, &body, (origin, direction), &mut cache) {
                Ok(distances) => answers.push(distances),
                Err(error) => return Reply::err(error),
            }
        }
        return Reply::Ok(json!(answers));
    }
    let (Some(origin), Some(direction)) = (request.get("origin"), request.get("direction")) else {
        return Reply::err(Refusal::invalid("`origin` and `direction` are required"));
    };
    match cast_ray(
        adapter,
        &body,
        (origin, direction),
        &mut ClassifyCache::new(),
    ) {
        Ok(distances) => Reply::Ok(json!(distances)),
        Err(error) => Reply::err(error),
    }
}

/// The faces of `body` that lie in the plane through `origin` square to the
/// unit `normal`.
fn faces_in_plane(
    body: &Body,
    origin: Point3<f64>,
    normal: Vector3<f64>,
    t: &Tolerances,
) -> Result<Vec<FaceId>, Refusal> {
    let mut faces = Vec::new();
    for index in 0..body.topo().len_faces() {
        let face = FaceId(index as u32);
        let geometry = body
            .face(face)
            .map_err(|error| Refusal::failed(format!("section: {error}")))?;
        let Some(plane) = ocad_topoalgo::domain::geometric_plane(&geometry.surface) else {
            continue;
        };
        let along = plane.normal().normalize();
        if along.cross(&normal).norm() <= 1.0e-9
            && (plane.origin() - origin).dot(&normal).abs() <= t.linear
        {
            faces.push(face);
        }
    }
    Ok(faces)
}

fn faces_area(body: &Body, faces: &[FaceId], t: &Tolerances) -> Result<f64, Refusal> {
    let mut total = 0.0;
    for &face in faces {
        let use_ = FaceUse {
            face,
            sense: ocad_topo::Sense::Forward,
        };
        total += ocad_topoalgo::face_area(body, &use_, t)
            .map_err(|error| Refusal::failed(format!("section: {error}")))?;
    }
    Ok(total)
}

/// The cut a plane makes through one solid, as faces of one body lying in the
/// plane: the cap of the planar slice that holds all of the plane the solid
/// holds (on a ledge the wider side's cap carries the ledge, so the larger
/// cap answers), or the solid's own faces in the plane when the plane does
/// not divide it.
fn solid_cut(
    body: &Body,
    origin: Point3<f64>,
    unit: Vector3<f64>,
    t: &Tolerances,
) -> Result<Option<(Body, Vec<FaceId>)>, Refusal> {
    let tool = ocad_modeling::SliceTool::Plane {
        origin,
        normal: unit,
    };
    match ocad_modeling::slice(body, tool, ocad_modeling::Keep::Both, t) {
        Ok(result) => {
            let mut best: Option<(f64, Body, Vec<FaceId>)> = None;
            for piece in [result.front, result.behind].into_iter().flatten() {
                let faces = faces_in_plane(&piece, origin, unit, t)?;
                let area = faces_area(&piece, &faces, t)?;
                if best.as_ref().is_none_or(|(largest, _, _)| area > *largest) {
                    best = Some((area, piece, faces));
                }
            }
            Ok(best.map(|(_, piece, faces)| (piece, faces)))
        }
        Err(ocad_modeling::SliceError::ToolDoesNotDivide) => {
            let faces = faces_in_plane(body, origin, unit, t)?;
            Ok(Some((body.clone(), faces)))
        }
        Err(ocad_modeling::SliceError::NotSolid) => Err(Refusal::unsupported(
            "a plane cut takes a single closed solid for now",
        )),
        Err(error) => Err(Refusal::failed(format!("plane cut: {error}"))),
    }
}

/// The cuts a plane makes through the solids of `body`, one by one.
fn plane_cut(
    body: &Body,
    origin: Point3<f64>,
    unit: Vector3<f64>,
    t: &Tolerances,
) -> Result<Vec<(Body, Vec<FaceId>)>, Refusal> {
    let solids = ocad_modeling::solids_of(body, t)
        .map_err(|error| Refusal::failed(format!("plane cut: {error}")))?;
    let mut cuts = Vec::new();
    for solid in &solids {
        cuts.extend(solid_cut(solid, origin, unit, t)?);
    }
    Ok(cuts)
}

/// The origin, the unit normal and the body of a plane query.
fn plane_query(
    adapter: &Adapter,
    request: &Value,
) -> Result<(Body, Point3<f64>, Vector3<f64>), Refusal> {
    let body = adapter.solid(request, "s")?;
    let origin = Point3::from(vec3_field(request, "origin")?);
    let normal = Vector3::from(vec3_field(request, "normal")?);
    let unit = normal
        .try_normalize(f64::MIN_POSITIVE)
        .ok_or_else(|| Refusal::invalid("`normal` is the zero vector"))?;
    Ok((body, origin, unit))
}

fn cmd_section_area(adapter: &mut Adapter, request: &Value) -> Reply {
    let (body, origin, unit) = match plane_query(adapter, request) {
        Ok(query) => query,
        Err(error) => return Reply::err(error),
    };
    let t = adapter.tolerances;
    let area = plane_cut(&body, origin, unit, &t).and_then(|cuts| {
        cuts.iter()
            .map(|(piece, faces)| faces_area(piece, faces, &t))
            .sum::<Result<f64, Refusal>>()
    });
    match area {
        Ok(area) => Reply::Ok(json!(area)),
        Err(error) => Reply::err(error),
    }
}

/// Points along `curve` from `range.0` to `range.1` whose chords stay
/// within `tolerance` of it: each chord is bisected until three points of
/// its stretch lie within half the tolerance of it.
fn polyline(
    curve: &ocad_brep::Curve3,
    range: (f64, f64),
    tolerance: f64,
) -> Result<Vec<[f64; 3]>, Refusal> {
    let at = |t: f64| {
        curve
            .point(t)
            .map_err(|error| Refusal::failed(format!("section: {error}")))
    };
    let chord_gap = |a: Point3<f64>, b: Point3<f64>, p: Point3<f64>| {
        let ab = b - a;
        let length = ab.norm_squared();
        let s = if length > 0.0 {
            ((p - a).dot(&ab) / length).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (p - (a + ab * s)).norm()
    };
    let (t0, t1) = range;
    let mut points = vec![at(t0)?];
    // Each pending stretch: (start, end, end point, depth).
    let mut pending = vec![(t0, t1, at(t1)?, 0u32)];
    while let Some((a, b, pb, depth)) = pending.pop() {
        let pa = *points
            .last()
            .ok_or_else(|| Refusal::failed("section: empty polyline"))?;
        let mut worst = 0.0f64;
        for k in 1..4 {
            let probe = at(a + (b - a) * k as f64 / 4.0)?;
            worst = worst.max(chord_gap(pa, pb, probe));
        }
        if worst <= 0.5 * tolerance || depth >= 24 {
            points.push(pb);
            continue;
        }
        let mid = 0.5 * (a + b);
        let pm = at(mid)?;
        pending.push((mid, b, pb, depth + 1));
        pending.push((a, mid, pm, depth + 1));
    }
    Ok(points.into_iter().map(|p| [p.x, p.y, p.z]).collect())
}

fn cmd_section(adapter: &mut Adapter, request: &Value) -> Reply {
    let (body, origin, unit) = match plane_query(adapter, request) {
        Ok(query) => query,
        Err(error) => return Reply::err(error),
    };
    let tolerance = match number_field(request, "tolerance") {
        Ok(value) if value > 0.0 => value,
        Ok(_) => return Reply::err(Refusal::invalid("`tolerance` must be positive")),
        Err(error) => return Reply::err(error),
    };
    let t = adapter.tolerances;
    let outlines = plane_cut(&body, origin, unit, &t).and_then(|cuts| {
        let mut outlines = Vec::new();
        for (piece, faces) in &cuts {
            outlines.extend(cut_outline(piece, faces, tolerance)?);
        }
        Ok(outlines)
    });
    match outlines {
        Ok(outlines) => Reply::Ok(json!(outlines)),
        Err(error) => Reply::err(error),
    }
}

/// The boundary of a cut's `faces` in `piece`, edge by edge.
fn cut_outline(
    piece: &Body,
    faces: &[FaceId],
    tolerance: f64,
) -> Result<Vec<Vec<[f64; 3]>>, Refusal> {
    // The cut's boundary: the edges its faces use once between them; an
    // edge two of its faces share lies inside the cut.
    let mut uses: BTreeMap<u32, u32> = BTreeMap::new();
    for &face in faces {
        for loop_ in piece.topo().face_loops(face).unwrap_or(&[]) {
            for use_ in &loop_.uses {
                *uses.entry(use_.edge.0).or_insert(0) += 1;
            }
        }
    }
    let mut pieces = Vec::new();
    for (edge, count) in uses {
        if count != 1 {
            continue;
        }
        let geometry = piece
            .edge(EdgeId(edge))
            .map_err(|error| Refusal::failed(format!("section: {error}")))?;
        if geometry.degenerated {
            continue;
        }
        let closed = piece.topo().edge_start(EdgeId(edge)) == piece.topo().edge_end(EdgeId(edge));
        let mut points = polyline(&geometry.curve, geometry.range, tolerance)?;
        // A whole closed curve ends on its first point.
        if let (true, Some(&first)) = (closed, points.first())
            && let Some(last) = points.last_mut()
        {
            *last = first;
        }
        pieces.push(points);
    }
    Ok(pieces)
}

fn cmd_split(adapter: &mut Adapter, request: &Value) -> Reply {
    let body = match adapter.solid(request, "s") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    let origin = match vec3_field(request, "origin") {
        Ok(origin) => Point3::from(origin),
        Err(error) => return Reply::err(error),
    };
    let normal = match vec3_field(request, "normal") {
        Ok(normal) => Vector3::from(normal),
        Err(error) => return Reply::err(error),
    };
    if normal.norm().is_nan() || normal.norm() <= 0.0 {
        return Reply::err(Refusal::invalid("`normal` is the zero vector"));
    }
    let (front, behind) = if body.topo().len_solids() == 0 {
        (Body::new(), Body::new())
    } else {
        let tool = ocad_modeling::SliceTool::Plane { origin, normal };
        match ocad_modeling::slice(&body, tool, ocad_modeling::Keep::Both, &adapter.tolerances) {
            Ok(result) => (
                result.front.unwrap_or_else(Body::new),
                result.behind.unwrap_or_else(Body::new),
            ),
            Err(ocad_modeling::SliceError::ToolDoesNotDivide) => {
                // The whole solid lies on one side: its bounds' centre says
                // which, since the plane at most touches it.
                let Some(bounds) = ocad_topoalgo::body_bounds(&body) else {
                    return Reply::err(Refusal::failed("split: the solid has no bounds"));
                };
                let centre = nalgebra::center(&bounds.min, &bounds.max);
                if (centre - origin).dot(&normal) > 0.0 {
                    (body, Body::new())
                } else {
                    (Body::new(), body)
                }
            }
            Err(ocad_modeling::SliceError::NotSolid) => {
                return Reply::err(Refusal::unsupported(
                    "split takes a single closed solid for now",
                ));
            }
            Err(error) => return Reply::err(Refusal::failed(format!("split: {error}"))),
        }
    };
    let front = adapter.store(front);
    let behind = adapter.store(behind);
    Reply::Ok(json!([front, behind]))
}

/// The `[M | t]` rows of a `Number[3][4]` field.
fn placement_field(request: &Value, key: &str) -> Result<(Matrix3<f64>, Vector3<f64>), Refusal> {
    let rows = request
        .get(key)
        .and_then(Value::as_array)
        .filter(|rows| rows.len() == 3)
        .ok_or_else(|| Refusal::invalid(format!("`{key}` is not three rows")))?;
    let mut linear = Matrix3::zeros();
    let mut translation = Vector3::zeros();
    for (row, values) in rows.iter().enumerate() {
        let values = values
            .as_array()
            .filter(|values| values.len() == 4)
            .ok_or_else(|| Refusal::invalid(format!("`{key}[{row}]` is not four numbers")))?;
        for (column, value) in values.iter().enumerate() {
            let number = value
                .as_f64()
                .filter(|number| number.is_finite())
                .ok_or_else(|| {
                    Refusal::invalid(format!("`{key}[{row}][{column}]` is not a finite number"))
                })?;
            if column < 3 {
                linear[(row, column)] = number;
            } else {
                translation[row] = number;
            }
        }
    }
    Ok((linear, translation))
}

/// Similarity tolerance of the protocol: `|M^T M - c^2 I| <= 1e-8 c^2`.
const SIMILARITY_TOLERANCE: f64 = 1.0e-8;

fn cmd_transform(adapter: &mut Adapter, request: &Value) -> Reply {
    let body = match adapter.solid(request, "s") {
        Ok(body) => body,
        Err(error) => return Reply::err(error),
    };
    let (linear, translation) = match placement_field(request, "matrix") {
        Ok(placement) => placement,
        Err(error) => return Reply::err(error),
    };
    let gram = linear.transpose() * linear;
    let scale_squared = gram.trace() / 3.0;
    if !(scale_squared.is_finite() && scale_squared > 0.0) {
        return Reply::err(Refusal::invalid("the transform matrix is singular"));
    }
    if (gram - Matrix3::identity() * scale_squared).norm() > SIMILARITY_TOLERANCE * scale_squared {
        return Reply::err(Refusal::invalid("the transform matrix is not a similarity"));
    }
    let scale = scale_squared.sqrt();
    let mut orthogonal = linear / scale;
    // A mirror reflects across the plane x = 0 first, so what remains,
    // `Q diag(-1, 1, 1)`, is a proper rotation.
    let body = if orthogonal.determinant() < 0.0 {
        orthogonal *= Matrix3::from_diagonal(&Vector3::new(-1.0, 1.0, 1.0));
        match ocad_build::affine::mirrored_body(&body, Point3::origin(), Vector3::x()) {
            Ok(mirrored) => mirrored,
            Err(error) => return Reply::err(transform_refusal(error)),
        }
    } else {
        body
    };
    // The nearest rotation, from the polar factor.
    let gram = orthogonal.transpose() * orthogonal;
    let rotation = if (gram - Matrix3::identity()).norm() <= f64::EPSILON {
        orthogonal
    } else {
        let svd = orthogonal.svd(true, true);
        match (svd.u, svd.v_t) {
            (Some(u), Some(v_t)) => u * v_t,
            _ => return Reply::err(Refusal::failed("the rotation has no polar factor")),
        }
    };
    let similarity = ocad_math::Similarity3 {
        rotation,
        scale,
        translation,
    };
    match ocad_build::affine::similarity_body(&body, &similarity, &adapter.tolerances) {
        Ok(moved) => Reply::ok(adapter.store(moved)),
        Err(error) => Reply::err(transform_refusal(error)),
    }
}

fn cmd_affine(adapter: &mut Adapter, request: &Value) -> Reply {
    let mapped = adapter.solid(request, "s").and_then(|body| {
        let (linear, translation) = placement_field(request, "matrix")?;
        ocad_build::affine_body(&body, &linear, &translation, &adapter.tolerances)
            .map_err(transform_refusal)
    });
    match mapped {
        Ok(body) => Reply::ok(adapter.store(body)),
        Err(error) => Reply::err(error),
    }
}

fn transform_refusal(error: ocad_build::affine::TransformError) -> Refusal {
    match error {
        ocad_build::affine::TransformError::Singular => Refusal::invalid(error.to_string()),
        ocad_build::affine::TransformError::NotImplemented { .. }
        | ocad_build::affine::TransformError::UnsupportedCarrier => {
            Refusal::unsupported(error.to_string())
        }
    }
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
        offered: true,
        handler: cmd_torus,
    },
    Command {
        name: "cone",
        offered: true,
        handler: cmd_cone,
    },
    Command {
        name: "extrude",
        offered: true,
        handler: cmd_extrude,
    },
    Command {
        name: "revolve",
        offered: true,
        handler: cmd_revolve,
    },
    Command {
        name: "screw",
        offered: true,
        handler: cmd_screw,
    },
    Command {
        name: "loft",
        offered: true,
        handler: cmd_loft,
    },
    Command {
        name: "loft_through",
        offered: true,
        handler: cmd_loft_through,
    },
    Command {
        name: "sweep",
        offered: true,
        handler: cmd_sweep,
    },
    Command {
        name: "sweep_path",
        offered: true,
        handler: cmd_sweep_path,
    },
    Command {
        name: "slab",
        offered: true,
        handler: cmd_slab,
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
        offered: true,
        handler: cmd_union_all,
    },
    Command {
        name: "difference_all",
        offered: true,
        handler: cmd_difference_all,
    },
    Command {
        name: "fillet",
        offered: true,
        handler: cmd_fillet,
    },
    Command {
        name: "fillet_radii",
        offered: true,
        handler: cmd_fillet_radii,
    },
    Command {
        name: "fillet_variable",
        offered: true,
        handler: cmd_fillet_variable,
    },
    Command {
        name: "fillet_conic",
        offered: true,
        handler: cmd_fillet_conic,
    },
    Command {
        name: "fillet_g2",
        offered: true,
        handler: cmd_fillet_g2,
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
        offered: true,
        handler: cmd_fillet_faces,
    },
    Command {
        name: "full_round",
        offered: true,
        handler: cmd_full_round,
    },
    Command {
        name: "chamfer",
        offered: true,
        handler: cmd_chamfer,
    },
    Command {
        name: "chamfer_two",
        offered: true,
        handler: cmd_chamfer_two,
    },
    Command {
        name: "chamfer_distances",
        offered: true,
        handler: cmd_chamfer_distances,
    },
    Command {
        name: "offset",
        offered: true,
        handler: cmd_offset,
    },
    Command {
        name: "offset_faces",
        offered: true,
        handler: cmd_offset_faces,
    },
    Command {
        name: "delete_faces",
        offered: true,
        handler: cmd_delete_faces,
    },
    Command {
        name: "move_faces",
        offered: true,
        handler: cmd_move_faces,
    },
    Command {
        name: "thicken",
        offered: true,
        handler: cmd_thicken,
    },
    Command {
        name: "shell",
        offered: true,
        handler: cmd_shell,
    },
    Command {
        name: "draft",
        offered: true,
        handler: cmd_draft,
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
        offered: true,
        handler: cmd_closest,
    },
    Command {
        name: "normal",
        offered: true,
        handler: cmd_normal,
    },
    Command {
        name: "curvature",
        offered: true,
        handler: cmd_curvature,
    },
    Command {
        name: "check",
        offered: true,
        handler: cmd_check,
    },
    Command {
        name: "centroid",
        offered: true,
        handler: cmd_centroid,
    },
    Command {
        name: "inertia",
        offered: true,
        handler: cmd_inertia,
    },
    Command {
        name: "distance",
        offered: true,
        handler: cmd_distance,
    },
    Command {
        name: "interference",
        offered: true,
        handler: cmd_interference,
    },
    Command {
        name: "betti",
        offered: true,
        handler: cmd_betti,
    },
    Command {
        name: "section_area",
        offered: true,
        handler: cmd_section_area,
    },
    Command {
        name: "section",
        offered: true,
        handler: cmd_section,
    },
    Command {
        name: "project",
        offered: true,
        handler: cmd_project,
    },
    Command {
        name: "bounding_box",
        offered: true,
        handler: cmd_bounding_box,
    },
    Command {
        name: "split",
        offered: true,
        handler: cmd_split,
    },
    Command {
        name: "mesh",
        offered: true,
        handler: cmd_mesh,
    },
    Command {
        name: "display",
        offered: true,
        handler: cmd_display,
    },
    Command {
        name: "raycast",
        offered: true,
        handler: cmd_raycast,
    },
    Command {
        name: "transform",
        offered: true,
        handler: cmd_transform,
    },
    Command {
        name: "affine",
        offered: true,
        handler: cmd_affine,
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
/// With a `log`, also appends one line per request to it: the worker's
/// process id, the milliseconds the request took, the request, and the head
/// of the reply, a diagnostic for slow or puzzling cases of a suite run.
pub fn serve<R: BufRead, W: Write>(
    adapter: &mut Adapter,
    input: R,
    output: &mut W,
    mut log: Option<std::fs::File>,
) -> io::Result<()> {
    let quiet = std::panic::take_hook();
    std::panic::set_hook(Box::new(|_| {}));
    let result = (|| {
        for line in input.lines() {
            let line = line?;
            let started = std::time::Instant::now();
            let reply = handle_line(adapter, &line);
            writeln!(output, "{reply}")?;
            output.flush()?;
            if let Some(log) = log.as_mut() {
                let head: String = reply.chars().take(LOGGED_REPLY_CHARS).collect();
                // One write per entry: workers share the file, opened to append.
                let entry = format!(
                    "{}\t{:.1}\t{line}\t{head}\n",
                    std::process::id(),
                    started.elapsed().as_secs_f64() * 1e3
                );
                log.write_all(entry.as_bytes())?;
            }
        }
        Ok(())
    })();
    std::panic::set_hook(quiet);
    result
}

/// How much of each reply the request log keeps.
const LOGGED_REPLY_CHARS: usize = 400;

/// Serves the protocol on the process's stdin and stdout, logging to `log`
/// if given; stdin closing ends the worker with success.
fn serve_stdio(log: Option<std::fs::File>) -> io::Result<()> {
    let mut adapter = Adapter::new();
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut out = stdout.lock();
    serve(&mut adapter, stdin.lock(), &mut out, log)
}

/// The `conformance adapter` entry point: serves the protocol on stdin and
/// stdout. `--log FILE` appends a line per request to `FILE` (see
/// [`serve`]); `--trace CHANNELS` writes the kernel's trace channels
/// (comma separated, `all` for every one) to stderr.
pub fn run(args: &[String]) -> Result<(), String> {
    let usage = |what: &str| {
        format!("usage: cargo xtask conformance adapter [--log FILE] [--trace CHANNELS]  ({what})")
    };
    let mut log = None;
    let mut rest = args;
    while let [flag, tail @ ..] = rest {
        let Some((value, tail)) = tail.split_first() else {
            return Err(usage(&format!("{flag} needs a value")));
        };
        match flag.as_str() {
            "--log" => {
                log = Some(
                    std::fs::OpenOptions::new()
                        .create(true)
                        .append(true)
                        .open(value)
                        .map_err(|error| format!("cannot open the log {value}: {error}"))?,
                );
            }
            "--trace" => install_trace(value),
            _ => return Err(usage(&format!("unknown argument {flag}"))),
        }
        rest = tail;
    }
    serve_stdio(log).map_err(|error| format!("adapter io: {error}"))
}

/// Routes the kernel's trace channels named in `spec` to stderr (the
/// kernel holds no I/O of its own; see `ocad_modeling::trace`).
fn install_trace(spec: &str) {
    static CHANNELS: std::sync::OnceLock<std::collections::BTreeSet<String>> =
        std::sync::OnceLock::new();
    let _ = CHANNELS.set(
        spec.split(',')
            .map(str::trim)
            .filter(|name| !name.is_empty())
            .map(String::from)
            .collect(),
    );
    let _ = ocad_modeling::trace::set_sink(ocad_modeling::trace::TraceSink {
        enabled: |channel| {
            CHANNELS
                .get()
                .is_some_and(|names| names.contains("all") || names.contains(channel))
        },
        write: |channel, line| eprintln!("[{channel}] {line}"),
    });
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
            json!({"cmd": "fillet_setback_g2", "s": 1, "edges": [], "radius": 1.0}),
            json!({"cmd": "fillet_setback", "s": 1, "edges": [], "radius": 1.0}),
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
    fn primitives_bounding_box_and_mesh() {
        let mut adapter = Adapter::new();
        let torus = ok_value(call(
            &mut adapter,
            json!({"cmd": "torus", "frame": identity_frame(), "major": 10.0, "minor": 2.0}),
        ));
        let torus_volume = ok_value(call(&mut adapter, json!({"cmd": "volume", "s": torus})));
        let expected = 2.0 * std::f64::consts::PI.powi(2) * 10.0 * 4.0;
        assert!(
            (torus_volume.as_f64().expect("torus volume") - expected).abs() < 1e-6,
            "torus volume {torus_volume}"
        );
        let cone = ok_value(call(
            &mut adapter,
            json!({
                "cmd": "cone",
                "frame": identity_frame(),
                "bottom": 5.0,
                "top": 2.0,
                "height": 10.0,
            }),
        ));
        let cone_volume = ok_value(call(&mut adapter, json!({"cmd": "volume", "s": cone})));
        let expected_cone = std::f64::consts::PI * 10.0 / 3.0 * (25.0 + 10.0 + 4.0);
        assert!(
            (cone_volume.as_f64().expect("cone volume") - expected_cone).abs() < 1e-6,
            "cone volume {cone_volume}"
        );
        let prism = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [10.0, 20.0, 30.0]}),
        ));
        let bounds = ok_value(call(
            &mut adapter,
            json!({"cmd": "bounding_box", "s": prism}),
        ));
        assert_eq!(bounds, json!([[0.0, 0.0, 0.0], [10.0, 20.0, 30.0]]));
        let mesh = ok_value(call(
            &mut adapter,
            json!({"cmd": "mesh", "s": prism, "tolerance": 0.5}),
        ));
        assert_eq!(
            mesh["triangles"].as_array().map(Vec::len),
            Some(12),
            "box mesh triangles"
        );
        let positions = mesh["positions"].as_array().expect("positions array");
        assert!(positions.len() >= 8, "box mesh has at least eight vertices");
    }

    #[test]
    fn boolean_all_folds_pairwise_boolean() {
        let mut adapter = Adapter::new();
        let _ = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [10.0, 10.0, 10.0]}),
        ));
        let offset = json!({
            "origin": [5.0, 0.0, 0.0],
            "x": [1.0, 0.0, 0.0],
            "y": [0.0, 1.0, 0.0],
            "z": [0.0, 0.0, 1.0],
        });
        let _ = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": offset, "size": [10.0, 10.0, 10.0]}),
        ));
        let union = ok_value(call(
            &mut adapter,
            json!({"cmd": "union_all", "solids": [1, 2]}),
        ));
        let volume = ok_value(call(&mut adapter, json!({"cmd": "volume", "s": union})));
        assert!((volume.as_f64().expect("union volume") - 1500.0).abs() < 1e-7);
        let cut = ok_value(call(
            &mut adapter,
            json!({"cmd": "difference_all", "target": 1, "tools": [2]}),
        ));
        let volume = ok_value(call(&mut adapter, json!({"cmd": "volume", "s": cut})));
        assert!((volume.as_f64().expect("cut volume") - 500.0).abs() < 1e-7);
        for handle in [union, cut] {
            let issues = ok_value(call(&mut adapter, json!({"cmd": "check", "s": handle})));
            assert_eq!(issues, json!([]));
        }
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

    fn frame_at(origin: [f64; 3]) -> Value {
        json!({
            "origin": origin,
            "x": [1.0, 0.0, 0.0],
            "y": [0.0, 1.0, 0.0],
            "z": [0.0, 0.0, 1.0],
        })
    }

    fn number(adapter: &mut Adapter, request: Value) -> f64 {
        ok_value(call(adapter, request))
            .as_f64()
            .expect("number reply")
    }

    /// Volume, first moment and second moment about the world origin, as
    /// the contract reads them back from `centroid` and `inertia`.
    fn raw_moments(adapter: &mut Adapter, handle: u64) -> (f64, Vector3<f64>, Matrix3<f64>) {
        let volume = number(adapter, json!({"cmd": "volume", "s": handle}));
        let c = ok_value(call(adapter, json!({"cmd": "centroid", "s": handle})));
        let c = Vector3::new(
            c[0].as_f64().expect("x"),
            c[1].as_f64().expect("y"),
            c[2].as_f64().expect("z"),
        );
        let j = ok_value(call(adapter, json!({"cmd": "inertia", "s": handle})));
        let mut tensor = Matrix3::zeros();
        for row in 0..3 {
            for column in 0..3 {
                tensor[(row, column)] = j[row][column].as_f64().expect("entry");
            }
        }
        let spread = Matrix3::identity() * (tensor.trace() / 2.0) - tensor;
        (volume, c * volume, spread + c * c.transpose() * volume)
    }

    /// The suite's `booleans/tolerance/half-space-a-millionth-off-a-face`:
    /// two boxes whose faces lie a millionth of a degree apart meet in a
    /// sliver about a micron thick. Its section edges are as true as the
    /// tolerance, which the moment integration's volume check must allow
    /// wherever the sliver lies.
    #[test]
    fn a_sliver_a_micron_thick_has_a_centroid() {
        let mut adapter = Adapter::new();
        let a = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "size": [10.0, 10.0, 10.0], "frame": {
                "origin": [-12.925923339530463, 5.518512913744077, -1.9107016762589044],
                "x": [0.391356534389671, 0.45123474897979776, -0.802014503798806],
                "y": [0.7298003115704724, 0.3787043754805315, 0.5691875799976156],
                "z": [0.5605636165700978, -0.8080657134819169, -0.18110282845061487]}}),
        ));
        let b = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "size": [40.0, 40.0, 20.0], "frame": {
                "origin": [-18.276740111472524, -4.978432673257791, -26.853571632236967],
                "x": [0.8281118583721877, 0.5469935694758413, 0.12259194498595656],
                "y": [0.0, -0.2186943657516241, 0.9757934076373415],
                "z": [0.5605628867695059, -0.8080660921858883, -0.1811033976381043]}}),
        ));
        let sliver = ok_value(call(
            &mut adapter,
            json!({"cmd": "intersection", "a": a, "b": b}),
        ));
        let volume = number(&mut adapter, json!({"cmd": "volume", "s": sliver}));
        assert!((volume - 1.25e-4).abs() < 1e-7, "{volume}");
        let c = ok_value(call(&mut adapter, json!({"cmd": "centroid", "s": sliver})));
        let want = [-4.147303480899321, 0.32501223468602947, -6.78303838959918];
        for (got, want) in c.as_array().expect("point").iter().zip(want) {
            assert!(
                (got.as_f64().expect("coordinate") - want).abs() < 1e-6,
                "{c}"
            );
        }
        // Read from the text the suite sends, every number parses to the bit,
        // and the sliver is the same: the replies agree to the last digit.
        let mut reader = Adapter::new();
        let mut last = String::new();
        for request in [
            json!({"cmd": "box", "size": [10.0, 10.0, 10.0], "frame": {
                "origin": [-12.925923339530463, 5.518512913744077, -1.9107016762589044],
                "x": [0.391356534389671, 0.45123474897979776, -0.802014503798806],
                "y": [0.7298003115704724, 0.3787043754805315, 0.5691875799976156],
                "z": [0.5605636165700978, -0.8080657134819169, -0.18110282845061487]}}),
            json!({"cmd": "box", "size": [40.0, 40.0, 20.0], "frame": {
                "origin": [-18.276740111472524, -4.978432673257791, -26.853571632236967],
                "x": [0.8281118583721877, 0.5469935694758413, 0.12259194498595656],
                "y": [0.0, -0.2186943657516241, 0.9757934076373415],
                "z": [0.5605628867695059, -0.8080660921858883, -0.1811033976381043]}}),
            json!({"cmd": "intersection", "a": 1, "b": 2}),
            json!({"cmd": "centroid", "s": 3}),
        ] {
            last = handle_line(&mut reader, &request.to_string());
        }
        assert_eq!(last, json!({ "ok": c }).to_string());
    }

    /// Tools apart from one another cut as one and solids apart fuse by
    /// copying; tools that overlap still cut one by one. Each result is the
    /// same solid either way.
    #[test]
    fn many_tools_apart_cut_at_once_and_overlapping_ones_in_turn() {
        let mut adapter = Adapter::new();
        let plate = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [40.0, 40.0, 5.0]}),
        ));
        let rod = |adapter: &mut Adapter, x: f64, y: f64| {
            ok_value(call(
                adapter,
                json!({"cmd": "cylinder", "radius": 2.0, "height": 7.0, "frame": {
                    "origin": [x, y, -1.0], "x": [1.0, 0.0, 0.0], "y": [0.0, 1.0, 0.0],
                    "z": [0.0, 0.0, 1.0]}}),
            ))
        };
        let apart: Vec<Value> = (0..4)
            .map(|k| {
                rod(
                    &mut adapter,
                    10.0 + 20.0 * (k / 2) as f64,
                    10.0 + 20.0 * (k % 2) as f64,
                )
            })
            .collect();
        let drilled = ok_value(call(
            &mut adapter,
            json!({"cmd": "difference_all", "target": plate, "tools": apart}),
        ));
        let rod_volume = std::f64::consts::PI * 4.0 * 5.0;
        let volume = number(&mut adapter, json!({"cmd": "volume", "s": drilled}));
        assert!(
            (volume - (8000.0 - 4.0 * rod_volume)).abs() < 1e-7,
            "{volume}"
        );
        let issues = ok_value(call(&mut adapter, json!({"cmd": "check", "s": drilled})));
        assert_eq!(issues, json!([]));
        // Two rods that overlap: the cut runs one tool at a time.
        let overlapping = vec![rod(&mut adapter, 10.0, 10.0), rod(&mut adapter, 11.0, 10.0)];
        let notched = ok_value(call(
            &mut adapter,
            json!({"cmd": "difference_all", "target": plate, "tools": overlapping}),
        ));
        let union = ok_value(call(
            &mut adapter,
            json!({"cmd": "union", "a": overlapping[0], "b": overlapping[1]}),
        ));
        let union_volume = number(&mut adapter, json!({"cmd": "volume", "s": union}));
        let volume = number(&mut adapter, json!({"cmd": "volume", "s": notched}));
        assert!(
            (volume - (8000.0 - union_volume * 5.0 / 7.0)).abs() < 1e-6,
            "{volume}"
        );
        // Solids apart fuse by copying.
        let fused = ok_value(call(
            &mut adapter,
            json!({"cmd": "union_all", "solids": apart}),
        ));
        let volume = number(&mut adapter, json!({"cmd": "volume", "s": fused}));
        assert!(
            (volume - 4.0 * std::f64::consts::PI * 4.0 * 7.0).abs() < 1e-7,
            "{volume}"
        );
    }

    #[test]
    fn centroid_inertia_and_betti_meet_the_closed_forms() {
        let mut adapter = Adapter::new();
        let prism = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [10.0, 20.0, 30.0]}),
        ));
        let c = ok_value(call(&mut adapter, json!({"cmd": "centroid", "s": prism})));
        for (got, want) in c.as_array().expect("point").iter().zip([5.0, 10.0, 15.0]) {
            assert!((got.as_f64().expect("coordinate") - want).abs() < 1e-9);
        }
        let j = ok_value(call(&mut adapter, json!({"cmd": "inertia", "s": prism})));
        for (k, want) in [650000.0, 500000.0, 250000.0].into_iter().enumerate() {
            assert!(
                (j[k][k].as_f64().expect("moment") - want).abs() < 1e-6,
                "{j}"
            );
        }
        // One integration served both, and stays with the handle.
        assert_eq!(adapter.moments.len(), 1);
        let again = ok_value(call(&mut adapter, json!({"cmd": "inertia", "s": prism})));
        assert_eq!(again, j);
        assert_eq!(
            ok_value(call(&mut adapter, json!({"cmd": "betti", "s": prism}))),
            json!([1, 0, 0])
        );

        let plate = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [10.0, 10.0, 10.0]}),
        ));
        let rod = ok_value(call(
            &mut adapter,
            json!({"cmd": "cylinder", "frame": frame_at([5.0, 5.0, -5.0]), "radius": 2.0, "height": 20.0}),
        ));
        let holed = ok_value(call(
            &mut adapter,
            json!({"cmd": "difference", "a": plate, "b": rod}),
        ));
        assert_eq!(
            ok_value(call(&mut adapter, json!({"cmd": "betti", "s": holed}))),
            json!([1, 1, 0])
        );
        let (volume, first, _) = raw_moments(&mut adapter, holed.as_u64().expect("handle"));
        let expected = 1000.0 - std::f64::consts::PI * 4.0 * 10.0;
        assert!((volume - expected).abs() < 1e-7, "holed volume {volume}");
        assert!((first / volume - Vector3::new(5.0, 5.0, 5.0)).norm() < 1e-9);

        let ball = ok_value(call(
            &mut adapter,
            json!({"cmd": "sphere", "frame": frame_at([10.0, 5.0, 5.0]), "radius": 4.0}),
        ));
        let half = ok_value(call(
            &mut adapter,
            json!({"cmd": "intersection", "a": plate, "b": ball}),
        ));
        let (volume, first, _) = raw_moments(&mut adapter, half.as_u64().expect("handle"));
        let expected = 2.0 / 3.0 * std::f64::consts::PI * 64.0;
        assert!(
            (volume - expected).abs() < 1e-7,
            "half ball volume {volume}"
        );
        let centroid = first / volume;
        assert!(
            (centroid - Vector3::new(10.0 - 1.5, 5.0, 5.0)).norm() < 1e-9,
            "half ball centroid {centroid:?}"
        );
        adapter.reset();
        assert!(adapter.moments.is_empty(), "a reset forgets the moments");
    }

    #[test]
    fn boolean_moments_add_up_as_volumes_do() {
        let mut adapter = Adapter::new();
        let a = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [10.0, 10.0, 10.0]}),
        ))
        .as_u64()
        .expect("handle");
        let b = ok_value(call(
            &mut adapter,
            json!({"cmd": "cylinder", "frame": frame_at([7.0, 4.0, 5.0]), "radius": 4.0, "height": 9.0}),
        ))
        .as_u64()
        .expect("handle");
        let mut result = |op: &str| -> u64 {
            ok_value(call(&mut adapter, json!({"cmd": op, "a": a, "b": b})))
                .as_u64()
                .expect("handle")
        };
        let (union, common, cut) = (
            result("union"),
            result("intersection"),
            result("difference"),
        );
        let ma = raw_moments(&mut adapter, a);
        let mb = raw_moments(&mut adapter, b);
        let mu = raw_moments(&mut adapter, union);
        let mi = raw_moments(&mut adapter, common);
        let md = raw_moments(&mut adapter, cut);
        let bound_first = 1e-6;
        let bound_second = 1e-5;
        assert!((mu.0 + mi.0 - ma.0 - mb.0).abs() < 1e-7);
        assert!(
            (mu.1 + mi.1 - ma.1 - mb.1).norm() < bound_first,
            "B11 first"
        );
        assert!(
            (mu.2 + mi.2 - ma.2 - mb.2).norm() < bound_second,
            "B11 second"
        );
        assert!((md.1 + mi.1 - ma.1).norm() < bound_first, "B11 cut first");
        assert!((md.2 + mi.2 - ma.2).norm() < bound_second, "B11 cut second");
    }

    #[test]
    fn transform_moves_rigidly_and_refuses_the_rest() {
        let mut adapter = Adapter::new();
        let prism = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [10.0, 20.0, 30.0]}),
        ));
        let turned = ok_value(call(
            &mut adapter,
            json!({"cmd": "transform", "s": prism, "matrix": [[0, -1, 0, 5], [1, 0, 0, 0], [0, 0, 1, 1]]}),
        ));
        let volume = number(&mut adapter, json!({"cmd": "volume", "s": turned}));
        assert!((volume - 6000.0).abs() < 1e-9);
        let c = ok_value(call(&mut adapter, json!({"cmd": "centroid", "s": turned})));
        for (got, want) in c.as_array().expect("point").iter().zip([-5.0, 5.0, 16.0]) {
            assert!(
                (got.as_f64().expect("coordinate") - want).abs() < 1e-9,
                "{c}"
            );
        }
        assert_eq!(
            ok_value(call(&mut adapter, json!({"cmd": "check", "s": turned}))),
            json!([])
        );
        for (matrix, kind) in [
            (
                json!([[1, 1, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]]),
                RefusalKind::Invalid,
            ),
            (
                json!([[1, 0, 0], [0, 1, 0], [0, 0, 1]]),
                RefusalKind::Invalid,
            ),
        ] {
            match call(
                &mut adapter,
                json!({"cmd": "transform", "s": prism, "matrix": matrix}),
            ) {
                Reply::Err(refusal) => assert_eq!(refusal.kind, kind, "{matrix}"),
                other => panic!("expected a refusal for {matrix}, got {other:?}"),
            }
        }
    }

    #[test]
    fn split_and_raycast_answer_the_protocol_examples() {
        let mut adapter = Adapter::new();
        let prism = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [10.0, 20.0, 30.0]}),
        ));
        let pieces = ok_value(call(
            &mut adapter,
            json!({"cmd": "split", "s": prism, "origin": [0, 0, 12], "normal": [0, 0, 1]}),
        ));
        let (upper, lower) = (pieces[0].clone(), pieces[1].clone());
        let upper_volume = number(&mut adapter, json!({"cmd": "volume", "s": upper}));
        let lower_volume = number(&mut adapter, json!({"cmd": "volume", "s": lower}));
        assert!((upper_volume - 3600.0).abs() < 1e-7, "upper {upper_volume}");
        assert!((lower_volume - 2400.0).abs() < 1e-7, "lower {lower_volume}");
        for piece in [&upper, &lower] {
            assert_eq!(
                ok_value(call(&mut adapter, json!({"cmd": "check", "s": piece}))),
                json!([])
            );
        }
        let sides = ok_value(call(
            &mut adapter,
            json!({"cmd": "classify", "s": upper, "points": [[5, 10, 20], [5, 10, 5]]}),
        ));
        assert_eq!(sides, json!(["in", "out"]));
        let missed = ok_value(call(
            &mut adapter,
            json!({"cmd": "split", "s": prism, "origin": [0, 0, 40], "normal": [0, 0, 1]}),
        ));
        let below = number(&mut adapter, json!({"cmd": "volume", "s": missed[1]}));
        let above = number(&mut adapter, json!({"cmd": "volume", "s": missed[0]}));
        assert!(
            (below - 6000.0).abs() < 1e-9 && above == 0.0,
            "{above} {below}"
        );

        let hits = ok_value(call(
            &mut adapter,
            json!({"cmd": "raycast", "s": prism, "origin": [-5, 10, 15], "direction": [1, 0, 0]}),
        ));
        assert_eq!(hits, json!([5.0, 15.0]));
        let many = ok_value(call(
            &mut adapter,
            json!({"cmd": "raycast", "s": prism, "rays": [[[-5, 10, 15], [1, 0, 0]], [[5, 10, -1], [0, 0, 3]]]}),
        ));
        assert_eq!(many, json!([[5.0, 15.0], [1.0, 31.0]]));
    }

    #[test]
    fn section_areas_meet_the_closed_forms() {
        let mut adapter = Adapter::new();
        let prism = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [10.0, 20.0, 30.0]}),
        ));
        let area = |adapter: &mut Adapter, s: &Value, origin: Value, normal: Value| -> f64 {
            number(
                adapter,
                json!({"cmd": "section_area", "s": s, "origin": origin, "normal": normal}),
            )
        };
        let mid = area(&mut adapter, &prism, json!([0, 0, 15]), json!([0, 0, 1]));
        assert!((mid - 200.0).abs() < 1e-9, "mid {mid}");
        let top = area(&mut adapter, &prism, json!([0, 0, 30]), json!([0, 0, -2]));
        assert!((top - 200.0).abs() < 1e-9, "top {top}");
        let miss = area(&mut adapter, &prism, json!([0, 0, 31]), json!([0, 0, 1]));
        assert_eq!(miss, 0.0);
        let rod = ok_value(call(
            &mut adapter,
            json!({"cmd": "cylinder", "frame": identity_frame(), "radius": 3.0, "height": 8.0}),
        ));
        let axial = area(&mut adapter, &rod, json!([0, 0, 0]), json!([1, 0, 0]));
        assert!((axial - 48.0).abs() < 1e-7, "axial {axial}");
        let ball = ok_value(call(
            &mut adapter,
            json!({"cmd": "sphere", "frame": identity_frame(), "radius": 3.0}),
        ));
        let cap = area(&mut adapter, &ball, json!([0, 0, 1]), json!([0, 0, 1]));
        assert!((cap - std::f64::consts::PI * 8.0).abs() < 1e-7, "cap {cap}");
    }

    fn vector_close(value: &Value, want: [f64; 3]) -> bool {
        value.as_array().is_some_and(|v| {
            v.iter()
                .zip(want)
                .all(|(a, b)| (a.as_f64().unwrap_or(f64::NAN) - b).abs() < 1e-9)
        })
    }

    #[test]
    fn closest_normal_and_curvature_answer_the_protocol_examples() {
        let mut adapter = Adapter::new();
        let prism = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [10.0, 20.0, 30.0]}),
        ));
        let nearest = ok_value(call(
            &mut adapter,
            json!({"cmd": "closest", "s": prism, "points": [[5, 10, 15], [20, 10, 15], [-3, -4, 35]]}),
        ));
        assert!(vector_close(&nearest[0], [5.0, 10.0, 15.0]), "{nearest}");
        assert!(vector_close(&nearest[1], [10.0, 10.0, 15.0]), "{nearest}");
        assert!(vector_close(&nearest[2], [0.0, 0.0, 30.0]), "{nearest}");
        let normals = ok_value(call(
            &mut adapter,
            json!({"cmd": "normal", "s": prism, "points": [[5, 10, 30], [0, 0, 15], [5, 10, 31]]}),
        ));
        assert!(vector_close(&normals[0], [0.0, 0.0, 1.0]), "{normals}");
        assert_eq!(normals[1], Value::Null, "an edge is a crease");
        assert_eq!(normals[2], Value::Null, "off the boundary");

        let rod = ok_value(call(
            &mut adapter,
            json!({"cmd": "cylinder", "frame": identity_frame(), "radius": 5.0, "height": 20.0}),
        ));
        let k = ok_value(call(
            &mut adapter,
            json!({"cmd": "curvature", "s": rod, "points": [[5, 0, 10], [1, 0, 10]]}),
        ));
        for row in k.as_array().expect("rows") {
            let (k1, k2) = (row[0].as_f64().expect("k1"), row[1].as_f64().expect("k2"));
            assert!((k1 - 0.2).abs() < 1e-7 && k2.abs() < 1e-7, "{k}");
        }
        let plate = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [10.0, 10.0, 10.0]}),
        ));
        let drill = ok_value(call(
            &mut adapter,
            json!({"cmd": "cylinder", "frame": frame_at([5.0, 5.0, -5.0]), "radius": 2.0, "height": 20.0}),
        ));
        let holed = ok_value(call(
            &mut adapter,
            json!({"cmd": "difference", "a": plate, "b": drill}),
        ));
        let k = ok_value(call(
            &mut adapter,
            json!({"cmd": "curvature", "s": holed, "points": [[7, 5, 5]]}),
        ));
        let (k1, k2) = (k[0][0].as_f64().expect("k1"), k[0][1].as_f64().expect("k2"));
        assert!(k1.abs() < 1e-7 && (k2 + 0.5).abs() < 1e-7, "hole {k}");
        let n = ok_value(call(
            &mut adapter,
            json!({"cmd": "normal", "s": holed, "points": [[7, 5, 5]]}),
        ));
        assert!(vector_close(&n[0], [-1.0, 0.0, 0.0]), "hole normal {n}");
        let ball = ok_value(call(
            &mut adapter,
            json!({"cmd": "sphere", "frame": identity_frame(), "radius": 4.0}),
        ));
        let n = ok_value(call(
            &mut adapter,
            json!({"cmd": "normal", "s": ball, "points": [[0, 0, 4]]}),
        ));
        assert!(vector_close(&n[0], [0.0, 0.0, 1.0]), "pole normal {n}");
        // A cone narrowing upward: its side leans `alpha` from the axis,
        // the outward normal tips up, and the curvature is `cos(alpha) / rho`.
        let cone = ok_value(call(
            &mut adapter,
            json!({"cmd": "cone", "frame": identity_frame(), "bottom": 3.0, "top": 0.0, "height": 5.0}),
        ));
        let slant = 34.0f64.sqrt();
        let n = ok_value(call(
            &mut adapter,
            json!({"cmd": "normal", "s": cone, "points": [[1.5, 0, 2.5]]}),
        ));
        assert!(
            vector_close(&n[0], [5.0 / slant, 0.0, 3.0 / slant]),
            "cone normal {n}"
        );
        let k = ok_value(call(
            &mut adapter,
            json!({"cmd": "curvature", "s": cone, "points": [[1.5, 0, 2.5]]}),
        ));
        let k1 = k[0][0].as_f64().expect("k1");
        assert!(
            (k1 - (5.0 / slant) / 1.5).abs() < 1e-6 && k[0][1].as_f64().expect("k2").abs() < 1e-6,
            "cone curvature {k}"
        );
    }

    #[test]
    fn distance_and_interference_answer_the_protocol_examples() {
        let mut adapter = Adapter::new();
        let prism = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [10.0, 20.0, 30.0]}),
        ));
        let ball = ok_value(call(
            &mut adapter,
            json!({"cmd": "sphere", "frame": frame_at([30.0, 0.0, 0.0]), "radius": 5.0}),
        ));
        let gap = number(
            &mut adapter,
            json!({"cmd": "distance", "a": prism, "b": ball}),
        );
        assert!((gap - 15.0).abs() < 1e-9, "gap {gap}");
        let rod = ok_value(call(
            &mut adapter,
            json!({"cmd": "cylinder", "frame": identity_frame(), "radius": 5.0, "height": 20.0}),
        ));
        let clash = ok_value(call(
            &mut adapter,
            json!({"cmd": "interference", "a": prism, "b": rod}),
        ));
        let volume = clash["volume"].as_f64().expect("volume");
        assert!((volume - 392.699081699).abs() < 1e-6, "{clash}");
        assert_eq!(clash["gap"].as_f64(), Some(0.0));
        let apart = ok_value(call(
            &mut adapter,
            json!({"cmd": "interference", "a": prism, "b": ball}),
        ));
        assert_eq!(apart["volume"].as_f64(), Some(0.0));
        assert!(
            (apart["gap"].as_f64().expect("gap") - 15.0).abs() < 1e-9,
            "{apart}"
        );
        let touching = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": frame_at([10.0, 0.0, 0.0]), "size": [5.0, 5.0, 5.0]}),
        ));
        let gap = number(
            &mut adapter,
            json!({"cmd": "distance", "a": prism, "b": touching}),
        );
        assert_eq!(gap, 0.0, "touching boxes");
    }

    #[test]
    fn mirrors_and_scalings_keep_valid_outward_solids() {
        let mut adapter = Adapter::new();
        let mirror_x = json!([[-1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]]);
        let turn_mirror = json!([[0, 1, 0, 3], [1, 0, 0, -2], [0, 0, 1, 1]]);
        let double = json!([[2, 0, 0, 1], [0, 2, 0, 0], [0, 0, 2, 0]]);
        // Each solid with a point it holds.
        let solids = [
            (
                json!({"cmd": "box", "frame": identity_frame(), "size": [10.0, 20.0, 30.0]}),
                [5.0, 10.0, 15.0],
            ),
            (
                json!({"cmd": "cylinder", "frame": frame_at([4.0, 0.0, 0.0]), "radius": 3.0, "height": 8.0}),
                [4.5, 0.5, 4.0],
            ),
            (
                json!({"cmd": "sphere", "frame": frame_at([5.0, 1.0, 2.0]), "radius": 2.0}),
                [5.5, 1.0, 2.5],
            ),
            (
                json!({"cmd": "torus", "frame": frame_at([0.0, 6.0, 0.0]), "major": 5.0, "minor": 1.5}),
                [5.0, 6.5, 0.5],
            ),
            (
                json!({"cmd": "cone", "frame": frame_at([2.0, 2.0, 2.0]), "bottom": 4.0, "top": 1.0, "height": 6.0}),
                [2.5, 2.0, 4.0],
            ),
        ];
        for (request, held) in solids {
            let solid = ok_value(call(&mut adapter, request.clone()));
            let (volume, first, _) = raw_moments(&mut adapter, solid.as_u64().expect("handle"));
            let area = number(&mut adapter, json!({"cmd": "area", "s": solid}));
            for (matrix, factor) in [(&mirror_x, 1.0), (&turn_mirror, 1.0), (&double, 2.0)] {
                let moved = ok_value(call(
                    &mut adapter,
                    json!({"cmd": "transform", "s": solid, "matrix": matrix}),
                ));
                assert_eq!(
                    ok_value(call(&mut adapter, json!({"cmd": "check", "s": moved}))),
                    json!([]),
                    "{request} by {matrix}"
                );
                let (moved_volume, moved_first, _) =
                    raw_moments(&mut adapter, moved.as_u64().expect("handle"));
                let moved_area = number(&mut adapter, json!({"cmd": "area", "s": moved}));
                let cube = factor * factor * factor;
                assert!(
                    (moved_volume - cube * volume).abs() < 1e-7 * cube * volume,
                    "{request} by {matrix}: volume {moved_volume} against {}",
                    cube * volume
                );
                assert!(
                    (moved_area - factor * factor * area).abs() < 1e-6 * factor * factor * area,
                    "{request} by {matrix}: area"
                );
                let rows: Vec<Vec<f64>> = serde_json::from_value(matrix.clone()).expect("rows");
                let c = first / volume;
                let image = Vector3::new(
                    rows[0][0] * c.x + rows[0][1] * c.y + rows[0][2] * c.z + rows[0][3],
                    rows[1][0] * c.x + rows[1][1] * c.y + rows[1][2] * c.z + rows[1][3],
                    rows[2][0] * c.x + rows[2][1] * c.y + rows[2][2] * c.z + rows[2][3],
                );
                assert!(
                    (moved_first / moved_volume - image).norm() < 1e-7,
                    "{request} by {matrix}: centroid"
                );
                let map = |p: [f64; 3], row: usize| {
                    rows[row][0] * p[0] + rows[row][1] * p[1] + rows[row][2] * p[2] + rows[row][3]
                };
                let probe = [map(held, 0), map(held, 1), map(held, 2)];
                assert_eq!(
                    ok_value(call(
                        &mut adapter,
                        json!({"cmd": "classify", "s": moved, "points": [probe]})
                    )),
                    json!(["in"]),
                    "{request} by {matrix}: a held point stays held"
                );
            }
        }
        // A part joined to its own mirror image across its face on x = 0.
        let part = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [10.0, 20.0, 30.0]}),
        ));
        let image = ok_value(call(
            &mut adapter,
            json!({"cmd": "transform", "s": part, "matrix": mirror_x}),
        ));
        let joined = ok_value(call(
            &mut adapter,
            json!({"cmd": "union", "a": part, "b": image}),
        ));
        let volume = number(&mut adapter, json!({"cmd": "volume", "s": joined}));
        assert!((volume - 12000.0).abs() < 1e-7, "joined {volume}");
        assert_eq!(
            ok_value(call(&mut adapter, json!({"cmd": "check", "s": joined}))),
            json!([])
        );
    }

    /// The total polyline length of a section and its farthest point from
    /// the plane `z = height`.
    fn section_measure(pieces: &Value, height: f64) -> (usize, f64, f64) {
        let mut length = 0.0;
        let mut off = 0.0f64;
        let pieces = pieces.as_array().expect("pieces");
        for piece in pieces {
            let points: Vec<Vector3<f64>> = piece
                .as_array()
                .expect("points")
                .iter()
                .map(|p| {
                    Vector3::new(
                        p[0].as_f64().expect("x"),
                        p[1].as_f64().expect("y"),
                        p[2].as_f64().expect("z"),
                    )
                })
                .collect();
            for pair in points.windows(2) {
                length += (pair[1] - pair[0]).norm();
            }
            for p in &points {
                off = off.max((p.z - height).abs());
            }
        }
        (pieces.len(), length, off)
    }

    #[test]
    fn sections_lie_on_the_plane_and_have_their_length() {
        let mut adapter = Adapter::new();
        let prism = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [10.0, 20.0, 30.0]}),
        ));
        let cut = ok_value(call(
            &mut adapter,
            json!({"cmd": "section", "s": prism, "origin": [0, 0, 15], "normal": [0, 0, 1], "tolerance": 0.01}),
        ));
        let (count, length, off) = section_measure(&cut, 15.0);
        assert_eq!(count, 4, "{cut}");
        assert!(
            (length - 60.0).abs() < 1e-9 && off < 1e-9,
            "box {length} {off}"
        );
        let top = ok_value(call(
            &mut adapter,
            json!({"cmd": "section", "s": prism, "origin": [0, 0, 30], "normal": [0, 0, 1], "tolerance": 0.01}),
        ));
        let (count, length, _) = section_measure(&top, 30.0);
        assert_eq!(count, 4, "{top}");
        assert!((length - 60.0).abs() < 1e-9, "top {length}");
        let miss = ok_value(call(
            &mut adapter,
            json!({"cmd": "section", "s": prism, "origin": [0, 0, 31], "normal": [0, 0, 1], "tolerance": 0.01}),
        ));
        assert_eq!(miss, json!([]));
        let rod = ok_value(call(
            &mut adapter,
            json!({"cmd": "cylinder", "frame": identity_frame(), "radius": 3.0, "height": 8.0}),
        ));
        let ring = ok_value(call(
            &mut adapter,
            json!({"cmd": "section", "s": rod, "origin": [0, 0, 4], "normal": [0, 0, 1], "tolerance": 0.001}),
        ));
        let (_, length, off) = section_measure(&ring, 4.0);
        let full = 2.0 * std::f64::consts::PI * 3.0;
        assert!(length <= full && full - length < 1e-3, "circle {length}");
        assert!(off < 1e-9, "circle off the plane {off}");
        for piece in ring.as_array().expect("pieces") {
            let points = piece.as_array().expect("points");
            assert_eq!(
                points.first(),
                points.last(),
                "a whole circle closes on itself"
            );
            for p in points {
                let r = p[0].as_f64().expect("x").hypot(p[1].as_f64().expect("y"));
                assert!((r - 3.0).abs() < 1e-9, "point off the boundary {r}");
            }
        }
        let plate = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [10.0, 10.0, 10.0]}),
        ));
        let drill = ok_value(call(
            &mut adapter,
            json!({"cmd": "cylinder", "frame": frame_at([5.0, 5.0, -5.0]), "radius": 2.0, "height": 20.0}),
        ));
        let holed = ok_value(call(
            &mut adapter,
            json!({"cmd": "difference", "a": plate, "b": drill}),
        ));
        let cut = ok_value(call(
            &mut adapter,
            json!({"cmd": "section", "s": holed, "origin": [0, 0, 5], "normal": [0, 0, 1], "tolerance": 0.001}),
        ));
        let (_, length, off) = section_measure(&cut, 5.0);
        let expected = 40.0 + 4.0 * std::f64::consts::PI;
        assert!(
            length <= expected + 1e-9 && expected - length < 1e-3,
            "holed {length}"
        );
        assert!(off < 1e-9, "holed off the plane {off}");
    }

    fn mesh_volume(positions: &Value, triangles: &Value) -> f64 {
        let p = |i: &Value| {
            let row = &positions[i.as_u64().expect("index") as usize];
            Vector3::new(
                row[0].as_f64().expect("x"),
                row[1].as_f64().expect("y"),
                row[2].as_f64().expect("z"),
            )
        };
        triangles
            .as_array()
            .expect("triangles")
            .iter()
            .map(|t| p(&t[0]).dot(&p(&t[1]).cross(&p(&t[2]))) / 6.0)
            .sum()
    }

    #[test]
    fn display_and_mesh_close_the_solid_facing_outward() {
        let mut adapter = Adapter::new();
        let prism = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [10.0, 20.0, 30.0]}),
        ));
        let shown = ok_value(call(
            &mut adapter,
            json!({"cmd": "display", "s": prism, "tolerance": 0.1}),
        ));
        assert_eq!(shown["faces"].as_array().map(Vec::len), Some(6));
        assert_eq!(shown["edges"].as_array().map(Vec::len), Some(12));
        assert_eq!(shown["seams"], json!([]));
        for (faces, turn) in shown["edge_faces"]
            .as_array()
            .expect("edge faces")
            .iter()
            .zip(shown["edge_turns"].as_array().expect("turns"))
        {
            assert_eq!(faces.as_array().map(Vec::len), Some(2));
            let half = std::f64::consts::FRAC_PI_2;
            assert!(
                (turn[0].as_f64().expect("least") - half).abs() < 1e-9,
                "{turn}"
            );
        }
        let volume: f64 = shown["faces"]
            .as_array()
            .expect("faces")
            .iter()
            .map(|face| mesh_volume(&face["positions"], &face["triangles"]))
            .sum();
        assert!((volume - 6000.0).abs() < 1e-9, "display volume {volume}");
        for (bottom, top, exact) in [
            (3.0, 0.0, 47.123_889_803_846_9),
            (3.0, 1.0, 68.06784082777885),
        ] {
            let cone = ok_value(call(
                &mut adapter,
                json!({"cmd": "cone", "frame": identity_frame(), "bottom": bottom, "top": top, "height": 5.0}),
            ));
            let mesh = ok_value(call(
                &mut adapter,
                json!({"cmd": "mesh", "s": cone, "tolerance": 0.01}),
            ));
            let volume = mesh_volume(&mesh["positions"], &mesh["triangles"]);
            assert!(
                (volume - exact).abs() < 0.5,
                "cone {bottom}/{top} mesh volume {volume}"
            );
        }
        let drilled = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [10.0, 10.0, 10.0]}),
        ));
        let drill = ok_value(call(
            &mut adapter,
            json!({"cmd": "cylinder", "frame": frame_at([5.0, 5.0, -5.0]), "radius": 2.0, "height": 20.0}),
        ));
        let holed = ok_value(call(
            &mut adapter,
            json!({"cmd": "difference", "a": drilled, "b": drill}),
        ));
        let shown = ok_value(call(
            &mut adapter,
            json!({"cmd": "display", "s": holed, "tolerance": 0.01}),
        ));
        let volume: f64 = shown["faces"]
            .as_array()
            .expect("faces")
            .iter()
            .map(|face| mesh_volume(&face["positions"], &face["triangles"]))
            .sum();
        let exact = 1000.0 - std::f64::consts::PI * 40.0;
        // B42's bound: twice the tolerance times the area.
        let area = 600.0 - 8.0 * std::f64::consts::PI + 40.0 * std::f64::consts::PI;
        assert!(
            (volume - exact).abs() < 2.0 * 0.01 * area,
            "drilled display volume {volume}"
        );
        for turn in shown["edge_turns"].as_array().expect("turns") {
            if turn.is_null() {
                continue;
            }
            let least = turn[0].as_f64().expect("least");
            assert!(
                (least.abs() - std::f64::consts::FRAC_PI_2).abs() < 1e-3,
                "drilled turn {turn}"
            );
        }
    }

    /// Total drawn length of a list of view-plane polylines.
    fn drawn_length(lines: &Value) -> f64 {
        let mut length = 0.0;
        for line in lines.as_array().expect("lines") {
            let points: Vec<(f64, f64)> = line
                .as_array()
                .expect("points")
                .iter()
                .map(|p| (p[0].as_f64().expect("u"), p[1].as_f64().expect("v")))
                .collect();
            for pair in points.windows(2) {
                length += (pair[1].0 - pair[0].0).hypot(pair[1].1 - pair[0].1);
            }
        }
        length
    }

    #[test]
    fn projections_draw_the_seen_and_hidden_edges() {
        let mut adapter = Adapter::new();
        let prism = ok_value(call(
            &mut adapter,
            json!({"cmd": "box", "frame": identity_frame(), "size": [10.0, 20.0, 30.0]}),
        ));
        // Looking straight down: the top rectangle is seen, the bottom one
        // lies under it, hidden, and the upright edges shrink to points.
        let down = ok_value(call(
            &mut adapter,
            json!({"cmd": "project", "s": prism, "direction": [0, 0, -1], "tolerance": 0.01}),
        ));
        let seen = drawn_length(&down["visible"]);
        let behind = drawn_length(&down["hidden"]);
        assert!((seen - 60.0).abs() < 1e-6, "seen {seen} {down}");
        assert!(behind < 60.0 + 1e-6, "hidden {behind}");
        // A cylinder seen from its side: two outlines and the two rim
        // ellipses (seen as lines), the far halves of the rims hidden.
        let rod = ok_value(call(
            &mut adapter,
            json!({"cmd": "cylinder", "frame": identity_frame(), "radius": 3.0, "height": 8.0}),
        ));
        let side = ok_value(call(
            &mut adapter,
            json!({"cmd": "project", "s": rod, "direction": [0, -1, 0], "tolerance": 0.01}),
        ));
        let seen = drawn_length(&side["visible"]);
        // Outlines 2 * 8 and the top and bottom rims seen edge-on, 2 * 6.
        assert!((seen - 28.0).abs() < 0.05, "cylinder seen {seen}");
        for line in side["visible"].as_array().expect("lines") {
            for p in line.as_array().expect("points") {
                let (a, b) = (p[0].as_f64().expect("u"), p[1].as_f64().expect("v"));
                assert!(
                    a.abs() <= 3.0 + 1e-6 && (-1e-6..=8.0 + 1e-6).contains(&b),
                    "off the drawing {p}"
                );
            }
        }
    }

    #[test]
    fn cones_with_their_apex_below_or_equal_radii_are_built() {
        let mut adapter = Adapter::new();
        for (bottom, top, centroid_z) in [(0.0, 3.0, 3.75), (2.0, 2.0, 2.5), (3.0, 0.0, 1.25)] {
            let cone = ok_value(call(
                &mut adapter,
                json!({"cmd": "cone", "frame": frame_at([1.0, 2.0, 3.0]), "bottom": bottom, "top": top, "height": 5.0}),
            ));
            let (volume, first, _) = raw_moments(&mut adapter, cone.as_u64().expect("handle"));
            let exact =
                std::f64::consts::PI * 5.0 / 3.0 * (bottom * bottom + bottom * top + top * top);
            assert!(
                (volume - exact).abs() < 1e-7,
                "cone {bottom}/{top}: volume {volume}"
            );
            let c = first / volume;
            assert!(
                (c - Vector3::new(1.0, 2.0, 3.0 + centroid_z)).norm() < 1e-7,
                "cone {bottom}/{top}: centroid {c:?}"
            );
            assert_eq!(
                ok_value(call(&mut adapter, json!({"cmd": "check", "s": cone}))),
                json!([])
            );
        }
    }

    #[test]
    fn serve_answers_lines_in_order() {
        let input = Cursor::new(
            "{\"cmd\":\"hello\"}\n{\"cmd\":\"box\",\"frame\":{\"origin\":[0,0,0],\"x\":[1,0,0],\"y\":[0,1,0],\"z\":[0,0,1]},\"size\":[1,1,1]}\n{\"cmd\":\"volume\",\"s\":1}\n",
        );
        let mut output = Vec::new();
        let mut adapter = Adapter::new();
        serve(&mut adapter, input, &mut output, None).expect("serve");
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
