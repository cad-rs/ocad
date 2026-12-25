//! cadperf adapter over the OCCT-Rust (occt-rs) pure-Rust kernel workspace.

use std::collections::BTreeMap;
use std::process::ExitCode;
use std::time::Instant;

use cadperf_adapter_sdk::{serve, AdapterError, Backend, HandleTable, TimedResult};
use cadperf_protocol::{Hello, VerifyMetrics, PROTOCOL_VERSION};
use occt_bop::{Common, Cut, Fuse};
use occt_brepadaptor::BRepAdaptorCurve;
use occt_check::{Analyzer, Status};
use occt_fillet::{MakeChamfer, MakeFillet};
use occt_gp::{Ax2, Dir, Pnt};
use occt_gprop::{surface_properties, volume_properties};
use occt_io::{read_step, write_step};
use occt_prim::api::{MakeBox, MakeOneAxis};
use occt_topo::top_exp;
use occt_topo::topods::edge as to_edge;
use occt_topo::{Edge, IndexedMapOfShape, Shape, ShapeEnum};
use serde_json::{json, Value};

// The upstream geometry crate declares glibc's `sincos`, which macOS libSystem
// does not provide; forward it to separate libm calls on macOS only.
#[cfg(target_os = "macos")]
#[unsafe(no_mangle)]
pub extern "C" fn sincos(x: f64, sin: *mut f64, cos: *mut f64) {
    let s = x.sin();
    let c = std::hint::black_box(x).cos();
    if !sin.is_null() {
        unsafe {
            *sin = s;
        }
    }
    if !cos.is_null() {
        unsafe {
            *cos = c;
        }
    }
}

const OPS: &[&str] = &[
    "box",
    "cylinder",
    "sphere",
    "cone",
    "torus",
    "union",
    "difference",
    "intersection",
    "fillet",
    "chamfer",
    "load_file",
    "step_read",
    "step_write",
];

enum OcctRustEntity {
    Body(Shape),
    Bytes(Vec<u8>),
}

struct OcctRustBackend;

impl Backend for OcctRustBackend {
    type Entity = OcctRustEntity;

    fn hello(&self) -> Hello {
        Hello {
            name: "occtrust".to_string(),
            version: "0.1.0 (0225436f)".to_string(),
            protocol: PROTOCOL_VERSION,
            ops: OPS.iter().map(|op| (*op).to_string()).collect(),
            config: json!({
                "backend": "OCCT-Rust workspace (occt-prim, occt-bop, occt-fillet, occt-io)",
                "upstream": "https://github.com/Thrivima-Labs/OCCT-Rust",
                "pin": "0225436fec7d8786bdc011a1c1d16bfce424457e",
                "threads": "single-threaded kernel baseline",
                "validity": "shape validity analyzer with geometry controls and gprop mass properties",
            }),
        }
    }

    fn build(
        &mut self,
        op: &str,
        args: &Value,
        _handles: &mut HandleTable<Self::Entity>,
    ) -> Result<Self::Entity, AdapterError> {
        match op {
            "box" => build_box(args).map(|(shape, _)| OcctRustEntity::Body(shape)),
            "cylinder" => build_cylinder(args).map(|(shape, _)| OcctRustEntity::Body(shape)),
            "sphere" => build_sphere(args).map(|(shape, _)| OcctRustEntity::Body(shape)),
            "cone" => build_cone(args).map(|(shape, _)| OcctRustEntity::Body(shape)),
            "torus" => build_torus(args).map(|(shape, _)| OcctRustEntity::Body(shape)),
            "union" | "difference" | "intersection" => {
                run_boolean(op, args, _handles).map(|(shape, _)| OcctRustEntity::Body(shape))
            }
            "fillet" | "chamfer" => {
                run_blend(op, args, _handles).map(|(shape, _)| OcctRustEntity::Body(shape))
            }
            "load_file" => load_file(args).map(OcctRustEntity::Bytes),
            other => Err(AdapterError::unsupported(format!(
                "occtrust adapter does not implement {other}"
            ))),
        }
    }

    fn invoke(
        &mut self,
        op: &str,
        args: &Value,
        handles: &mut HandleTable<Self::Entity>,
    ) -> Result<TimedResult<Self::Entity>, AdapterError> {
        match op {
            "box" => {
                let (shape, duration_ns) = build_box(args)?;
                Ok(TimedResult {
                    value: OcctRustEntity::Body(shape),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cylinder" => {
                let (shape, duration_ns) = build_cylinder(args)?;
                Ok(TimedResult {
                    value: OcctRustEntity::Body(shape),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "sphere" => {
                let (shape, duration_ns) = build_sphere(args)?;
                Ok(TimedResult {
                    value: OcctRustEntity::Body(shape),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cone" => {
                let (shape, duration_ns) = build_cone(args)?;
                Ok(TimedResult {
                    value: OcctRustEntity::Body(shape),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "torus" => {
                let (shape, duration_ns) = build_torus(args)?;
                Ok(TimedResult {
                    value: OcctRustEntity::Body(shape),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "union" | "difference" | "intersection" => {
                let (shape, duration_ns) = run_boolean(op, args, handles)?;
                Ok(TimedResult {
                    value: OcctRustEntity::Body(shape),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "fillet" | "chamfer" => {
                let (shape, duration_ns) = run_blend(op, args, handles)?;
                Ok(TimedResult {
                    value: OcctRustEntity::Body(shape),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "step_read" => {
                let bytes = match handles.get(handle(args, "file")?)? {
                    OcctRustEntity::Bytes(bytes) => bytes.as_slice(),
                    OcctRustEntity::Body(_) => {
                        return Err(AdapterError::invalid("step_read expects a file handle"));
                    }
                };
                let start = Instant::now();
                let result = read_step(bytes);
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let import = result.map_err(|err| AdapterError::failed(err.to_string()))?;
                Ok(TimedResult {
                    value: OcctRustEntity::Body(import.shape),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "step_write" => {
                let shape = body_handle(handles, handle(args, "body")?)?;
                let start = Instant::now();
                let result = write_step(shape, "part");
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let text = result.map_err(|err| AdapterError::failed(err.to_string()))?;
                Ok(TimedResult {
                    value: OcctRustEntity::Bytes(text.into_bytes()),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            other => Err(AdapterError::unsupported(format!(
                "occtrust adapter does not implement {other}"
            ))),
        }
    }

    fn verify(&mut self, entity: &Self::Entity) -> Result<VerifyMetrics, AdapterError> {
        match entity {
            OcctRustEntity::Body(shape) => Ok(metrics_for(shape)),
            OcctRustEntity::Bytes(bytes) => {
                let mut metrics = match read_step(bytes) {
                    Ok(import) => metrics_for(&import.shape),
                    Err(err) => {
                        let mut extra = BTreeMap::new();
                        extra.insert("step_bytes".to_string(), json!(bytes.len()));
                        extra.insert("parse_error".to_string(), json!(err.to_string()));
                        return Ok(VerifyMetrics {
                            valid: false,
                            closed: false,
                            extra,
                            ..VerifyMetrics::default()
                        });
                    }
                };
                metrics
                    .extra
                    .insert("step_bytes".to_string(), json!(bytes.len()));
                metrics
                    .extra
                    .insert("verified_from_step".to_string(), json!(true));
                Ok(metrics)
            }
        }
    }
}

fn metrics_for(shape: &Shape) -> VerifyMetrics {
    let mut issues = Vec::new();
    let mut notes = Vec::new();
    let mut valid = false;
    let analyzed = match Analyzer::new(shape, true) {
        Ok(analyzer) => Ok((analyzer, None)),
        Err(occt_check::Error::NotImplemented(reason)) => {
            Analyzer::new(shape, false).map(|analyzer| {
                (
                    analyzer,
                    Some(format!("geometry controls skipped: {reason}")),
                )
            })
        }
        Err(err) => Err(err),
    };
    match analyzed {
        Ok((analyzer, note)) => {
            if let Some(note) = note {
                notes.push(note);
            }
            match analyzer.is_valid_shape() {
                Ok(result) => {
                    valid = result;
                    if !result {
                        let mut counts: BTreeMap<String, usize> = BTreeMap::new();
                        for i in 1..=analyzer.extent() {
                            if let Some(check) = analyzer.result_at(i) {
                                for status in check.status() {
                                    if *status != Status::NoError {
                                        *counts.entry(format!("{status:?}")).or_default() += 1;
                                    }
                                }
                            }
                        }
                        for (status, count) in counts {
                            issues.push(format!("{status} x{count}"));
                        }
                        if issues.is_empty() {
                            issues.push("validity check reported invalid".to_string());
                        }
                    }
                }
                Err(err) => issues.push(format!("validity check error: {err}")),
            }
        }
        Err(err) => issues.push(format!("validity check error: {err}")),
    }
    let volume = match volume_properties(shape, false, false) {
        Ok(props) => Some(props.mass()),
        Err(err) => {
            issues.push(format!("volume error: {err}"));
            None
        }
    };
    let area = match surface_properties(shape, false) {
        Ok(props) => Some(props.mass()),
        Err(err) => {
            issues.push(format!("area error: {err}"));
            None
        }
    };
    let solids = count_shapes(shape, ShapeEnum::Solid);
    let mut extra = BTreeMap::new();
    extra.insert("solids".to_string(), json!(solids));
    extra.insert("check_issues".to_string(), json!(issues));
    extra.insert("check_notes".to_string(), json!(notes));
    extra.insert(
        "check_method".to_string(),
        json!("shape validity analyzer (geometry controls on, topology-only fallback for port gaps) and gprop mass properties"),
    );
    VerifyMetrics {
        valid,
        closed: valid && solids > 0,
        volume,
        area,
        faces: Some(count_shapes(shape, ShapeEnum::Face)),
        edges: Some(count_shapes(shape, ShapeEnum::Edge)),
        vertices: Some(count_shapes(shape, ShapeEnum::Vertex)),
        extra,
    }
}

fn count_shapes(shape: &Shape, kind: ShapeEnum) -> usize {
    let mut map = IndexedMapOfShape::new();
    top_exp::map_shapes(shape, kind, &mut map);
    map.extent()
}

fn load_file(args: &Value) -> Result<Vec<u8>, AdapterError> {
    let path = args
        .get("path")
        .and_then(Value::as_str)
        .ok_or_else(|| AdapterError::invalid("load_file needs a string path"))?;
    std::fs::read(path).map_err(|err| AdapterError::failed(format!("read {path}: {err}")))
}

fn array3(args: &Value, key: &str, default: Option<[f64; 3]>) -> Result<[f64; 3], AdapterError> {
    let Some(value) = args.get(key) else {
        return default.ok_or_else(|| AdapterError::invalid(format!("missing argument {key}")));
    };
    let array = value
        .as_array()
        .ok_or_else(|| AdapterError::invalid(format!("{key} must be an array of three numbers")))?;
    if array.len() != 3 {
        return Err(AdapterError::invalid(format!(
            "{key} must have three elements"
        )));
    }
    let mut out = [0.0; 3];
    for (slot, item) in out.iter_mut().zip(array) {
        *slot = item
            .as_f64()
            .ok_or_else(|| AdapterError::invalid(format!("{key} must contain numbers")))?;
    }
    if !out.iter().all(|v| v.is_finite()) {
        return Err(AdapterError::invalid(format!("{key} must be finite")));
    }
    Ok(out)
}

fn number(args: &Value, key: &str) -> Result<f64, AdapterError> {
    let value = args
        .get(key)
        .and_then(Value::as_f64)
        .ok_or_else(|| AdapterError::invalid(format!("missing numeric argument {key}")))?;
    if !value.is_finite() {
        return Err(AdapterError::invalid(format!("{key} must be finite")));
    }
    Ok(value)
}

fn handle(args: &Value, key: &str) -> Result<u64, AdapterError> {
    args.get(key)
        .and_then(Value::as_u64)
        .ok_or_else(|| AdapterError::invalid(format!("missing handle argument {key}")))
}

fn point(array: [f64; 3]) -> Pnt {
    Pnt::new(array[0], array[1], array[2])
}

fn z_axis(origin: [f64; 3]) -> Ax2 {
    Ax2::from_pnt_dir(
        point(origin),
        Dir::new(0.0, 0.0, 1.0).expect("axis direction"),
    )
}

fn build_box(args: &Value) -> Result<(Shape, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let size = array3(args, "size", None)?;
    if !size.iter().all(|&value| value > 0.0) {
        return Err(AdapterError::invalid("box size must be positive"));
    }
    let start = Instant::now();
    let shape = MakeBox::from_pnt(&point(origin), size[0], size[1], size[2])
        .solid()
        .map_err(|err| AdapterError::failed(err.to_string()))?
        .into_shape();
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((shape, duration_ns))
}

fn build_cylinder(args: &Value) -> Result<(Shape, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let radius = number(args, "radius")?;
    let height = number(args, "height")?;
    if radius <= 0.0 || height <= 0.0 {
        return Err(AdapterError::invalid(
            "cylinder radius and height must be positive",
        ));
    }
    let axes = z_axis(origin);
    let start = Instant::now();
    let shape = MakeOneAxis::cylinder_axes(axes, radius, height)
        .solid()
        .map_err(|err| AdapterError::failed(err.to_string()))?
        .into_shape();
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((shape, duration_ns))
}

fn build_sphere(args: &Value) -> Result<(Shape, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let radius = number(args, "radius")?;
    if radius <= 0.0 {
        return Err(AdapterError::invalid("sphere radius must be positive"));
    }
    let center = point(center);
    let start = Instant::now();
    let shape = MakeOneAxis::sphere_center(center, radius)
        .solid()
        .map_err(|err| AdapterError::failed(err.to_string()))?
        .into_shape();
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((shape, duration_ns))
}

fn build_cone(args: &Value) -> Result<(Shape, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let base = number(args, "base_radius")?;
    let top = number(args, "top_radius")?;
    let height = number(args, "height")?;
    if base < 0.0 || top < 0.0 || base + top <= 0.0 || height <= 0.0 || base == top {
        return Err(AdapterError::invalid("cone radii/height out of range"));
    }
    let axes = z_axis(origin);
    let start = Instant::now();
    let shape = MakeOneAxis::cone_axes(axes, base, top, height)
        .and_then(|mut make| make.solid())
        .map_err(|err| AdapterError::failed(err.to_string()))?
        .into_shape();
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((shape, duration_ns))
}

fn build_torus(args: &Value) -> Result<(Shape, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let major = number(args, "major_radius")?;
    let minor = number(args, "minor_radius")?;
    if minor <= 0.0 || minor >= major {
        return Err(AdapterError::invalid("torus needs 0 < minor < major"));
    }
    let axes = z_axis(center);
    let start = Instant::now();
    let shape = MakeOneAxis::torus_axes(axes, major, minor)
        .solid()
        .map_err(|err| AdapterError::failed(err.to_string()))?
        .into_shape();
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((shape, duration_ns))
}

fn body_handle<'a>(
    handles: &'a HandleTable<OcctRustEntity>,
    id: u64,
) -> Result<&'a Shape, AdapterError> {
    match handles.get(id)? {
        OcctRustEntity::Body(shape) => Ok(shape),
        OcctRustEntity::Bytes(_) => {
            Err(AdapterError::invalid(format!("handle {id} is not a body")))
        }
    }
}

fn run_boolean(
    op: &str,
    args: &Value,
    handles: &HandleTable<OcctRustEntity>,
) -> Result<(Shape, u64), AdapterError> {
    let a = body_handle(handles, handle(args, "a")?)?.clone();
    let b = body_handle(handles, handle(args, "b")?)?.clone();
    let start = Instant::now();
    let (shape, ok, report) = match op {
        "union" => {
            let result = Fuse::new(a, b);
            (
                result.shape().clone(),
                result.is_done() && !result.has_errors(),
                format!("{:?}", result.report().errors()),
            )
        }
        "difference" => {
            let result = Cut::new(a, b);
            (
                result.shape().clone(),
                result.is_done() && !result.has_errors(),
                format!("{:?}", result.report().errors()),
            )
        }
        "intersection" => {
            let result = Common::new(a, b);
            (
                result.shape().clone(),
                result.is_done() && !result.has_errors(),
                format!("{:?}", result.report().errors()),
            )
        }
        other => {
            return Err(AdapterError::unsupported(format!(
                "unknown boolean {other}"
            )));
        }
    };
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    if !ok || shape.is_null() {
        return Err(AdapterError::failed(format!(
            "boolean {op} failed: {report}"
        )));
    }
    Ok((shape, duration_ns))
}

fn edge_distance(edge: &Edge, target: &Pnt) -> Option<f64> {
    let curve = BRepAdaptorCurve::new(edge).ok()?;
    let first = curve.first_parameter();
    let last = curve.last_parameter();
    if !(first.is_finite() && last.is_finite()) {
        return None;
    }
    const SAMPLES: usize = 32;
    let step = (last - first) / SAMPLES as f64;
    let mut best_t = first;
    let mut best = f64::INFINITY;
    for i in 0..=SAMPLES {
        let t = first + step * i as f64;
        if let Ok(p) = curve.d0(t) {
            let d = p.distance(target);
            if d < best {
                best = d;
                best_t = t;
            }
        }
    }
    let mut lo = (best_t - step).max(first);
    let mut hi = (best_t + step).min(last);
    for _ in 0..60 {
        let m1 = lo + (hi - lo) / 3.0;
        let m2 = hi - (hi - lo) / 3.0;
        let d1 = curve
            .d0(m1)
            .map(|p| p.distance(target))
            .unwrap_or(f64::INFINITY);
        let d2 = curve
            .d0(m2)
            .map(|p| p.distance(target))
            .unwrap_or(f64::INFINITY);
        if d1 <= d2 {
            hi = m2;
        } else {
            lo = m1;
        }
    }
    let mid = 0.5 * (lo + hi);
    if let Ok(p) = curve.d0(mid) {
        let d = p.distance(target);
        if d < best {
            best = d;
        }
    }
    Some(best)
}

fn edge_through(shape: &Shape, through: [f64; 3]) -> Result<Edge, AdapterError> {
    let target = point(through);
    let mut map = IndexedMapOfShape::new();
    top_exp::map_shapes(shape, ShapeEnum::Edge, &mut map);
    let mut best: Option<(f64, Edge)> = None;
    for i in 1..=map.extent() {
        let Ok(edge) = to_edge(map.find_key(i)) else {
            continue;
        };
        let Some(distance) = edge_distance(&edge, &target) else {
            continue;
        };
        if best.as_ref().is_none_or(|(current, _)| distance < *current) {
            best = Some((distance, edge));
        }
    }
    match best {
        Some((distance, edge)) if distance <= 1e-4 => Ok(edge),
        Some((distance, _)) => Err(AdapterError::failed(format!(
            "no edge through the given point (closest edge is {distance} mm away)"
        ))),
        None => Err(AdapterError::failed("body has no edges")),
    }
}

fn run_blend(
    op: &str,
    args: &Value,
    handles: &HandleTable<OcctRustEntity>,
) -> Result<(Shape, u64), AdapterError> {
    let shape = body_handle(handles, handle(args, "body")?)?.clone();
    let through = array3(args, "through", None)?;
    let size_key = if op == "fillet" { "radius" } else { "distance" };
    let size = number(args, size_key)?;
    if size <= 0.0 {
        return Err(AdapterError::invalid("blend size must be positive"));
    }
    let edge = edge_through(&shape, through)?;
    let start = Instant::now();
    let result = if op == "fillet" {
        let mut make = MakeFillet::new(shape);
        make.add_radius(size, &edge);
        make.build();
        blend_result(
            make.is_done(),
            make.shape().map(Clone::clone),
            make.last_error(),
        )
    } else {
        let mut make = MakeChamfer::new(shape);
        make.add_sym(size, &edge);
        make.build();
        blend_result(
            make.is_done(),
            make.shape().map(Clone::clone),
            make.last_error(),
        )
    };
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let result = result?;
    Ok((result, duration_ns))
}

fn blend_result(
    done: bool,
    shape: Result<Shape, occt_fillet::Error>,
    last_error: Option<&occt_fillet::Error>,
) -> Result<Shape, AdapterError> {
    match shape {
        Ok(shape) if done && !shape.is_null() => Ok(shape),
        Ok(_) => Err(AdapterError::failed(format!(
            "blend did not complete: {}",
            last_error
                .map(ToString::to_string)
                .unwrap_or_else(|| "no result".to_string())
        ))),
        Err(err) => Err(AdapterError::failed(err.to_string())),
    }
}

fn main() -> ExitCode {
    match serve(OcctRustBackend) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("occtrust adapter: {err}");
            ExitCode::FAILURE
        }
    }
}
