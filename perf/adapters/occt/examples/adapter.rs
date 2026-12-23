//! cadperf adapter over OCCT 8 through cadrum.

use std::collections::BTreeMap;
use std::process::ExitCode;
use std::time::Instant;

use cadperf_adapter_sdk::{AdapterError, Backend, HandleTable, TimedResult, serve};
use cadperf_protocol::{Hello, PROTOCOL_VERSION, VerifyMetrics};
use cadrum::{Boolean, DVec3, Solid, Step};
use serde_json::{Value, json};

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

enum OcctEntity {
    Bodies(Vec<Solid>),
    Bytes(Vec<u8>),
}

struct OcctBackend;

impl Backend for OcctBackend {
    type Entity = OcctEntity;

    fn hello(&self) -> Hello {
        Hello {
            name: "occt".to_string(),
            version: "8.0.2 (cadrum 0.9.3)".to_string(),
            protocol: PROTOCOL_VERSION,
            ops: OPS.iter().map(|op| (*op).to_string()).collect(),
            config: json!({
                "backend": "cadrum 0.9.3 wrapping OCCT 8.0.2 (statically linked, headless)",
                "features": "cadrum default features disabled (no PNG rasterizer)",
                "threads": "single-threaded kernel baseline",
                "validity": "cadrum exposes mass properties and topology counts but no BRepCheck"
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
            "box" => build_box(args).map(|(body, _)| OcctEntity::Bodies(vec![body])),
            "cylinder" => build_cylinder(args).map(|(body, _)| OcctEntity::Bodies(vec![body])),
            "sphere" => build_sphere(args).map(|(body, _)| OcctEntity::Bodies(vec![body])),
            "cone" => build_cone(args).map(|(body, _)| OcctEntity::Bodies(vec![body])),
            "torus" => build_torus(args).map(|(body, _)| OcctEntity::Bodies(vec![body])),
            "load_file" => load_file(args).map(OcctEntity::Bytes),
            other => Err(AdapterError::unsupported(format!(
                "occt adapter does not implement {other}"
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
                let (body, duration_ns) = build_box(args)?;
                Ok(TimedResult {
                    value: OcctEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cylinder" => {
                let (body, duration_ns) = build_cylinder(args)?;
                Ok(TimedResult {
                    value: OcctEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "sphere" => {
                let (body, duration_ns) = build_sphere(args)?;
                Ok(TimedResult {
                    value: OcctEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cone" => {
                let (body, duration_ns) = build_cone(args)?;
                Ok(TimedResult {
                    value: OcctEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "torus" => {
                let (body, duration_ns) = build_torus(args)?;
                Ok(TimedResult {
                    value: OcctEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "union" | "difference" | "intersection" => {
                let (body, duration_ns) = run_boolean(op, args, handles)?;
                Ok(TimedResult {
                    value: OcctEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "fillet" | "chamfer" => {
                let (body, duration_ns) = run_blend(op, args, handles)?;
                Ok(TimedResult {
                    value: OcctEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "step_read" => {
                let bytes = match handles.get(handle(args, "file")?)? {
                    OcctEntity::Bytes(bytes) => bytes.as_slice(),
                    OcctEntity::Bodies(_) => {
                        return Err(AdapterError::invalid("step_read expects a file handle"));
                    }
                };
                let start = Instant::now();
                let result = read_step(bytes);
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let bodies = result.map_err(AdapterError::failed)?;
                Ok(TimedResult {
                    value: OcctEntity::Bodies(bodies),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "step_write" => {
                let bodies = bodies_handle(handles, handle(args, "body")?)?;
                if bodies.is_empty() {
                    return Err(AdapterError::failed("step_write body is empty"));
                }
                let step = Step::default();
                let start = Instant::now();
                let mut bytes = Vec::new();
                let result = Solid::write_step(bodies.iter(), &mut bytes, step);
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                result.map_err(|err| AdapterError::failed(err.to_string()))?;
                Ok(TimedResult {
                    value: OcctEntity::Bytes(bytes),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            other => Err(AdapterError::unsupported(format!(
                "occt adapter does not implement {other}"
            ))),
        }
    }

    fn verify(&mut self, entity: &Self::Entity) -> Result<VerifyMetrics, AdapterError> {
        match entity {
            OcctEntity::Bodies(bodies) => metrics_for(bodies),
            OcctEntity::Bytes(bytes) => {
                let bodies = match read_step(bytes) {
                    Ok(bodies) => bodies,
                    Err(err) => {
                        let mut extra = BTreeMap::new();
                        extra.insert("step_bytes".to_string(), json!(bytes.len()));
                        extra.insert("parse_error".to_string(), json!(err));
                        return Ok(VerifyMetrics {
                            valid: false,
                            closed: false,
                            extra,
                            ..VerifyMetrics::default()
                        });
                    }
                };
                let mut metrics = metrics_for(&bodies)?;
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

fn metrics_for(bodies: &[Solid]) -> Result<VerifyMetrics, AdapterError> {
    let mut valid = !bodies.is_empty();
    let mut issues = Vec::new();
    let mut volume = 0.0;
    let mut area = 0.0;
    let mut faces = 0usize;
    let mut edges = 0usize;
    for solid in bodies {
        let solid_volume = solid.volume();
        let solid_area = solid.area();
        let [low, high] = solid.bounding_box();
        let face_count = solid.iter_face().count();
        let edge_count = solid.iter_edge().count();
        if !(solid_volume.is_finite()
            && solid_volume > 0.0
            && solid_area.is_finite()
            && solid_area > 0.0
            && low.is_finite()
            && high.is_finite()
            && face_count > 0
            && edge_count > 0)
        {
            valid = false;
            issues.push(format!(
                "volume={solid_volume} area={solid_area} faces={face_count} edges={edge_count} bbox={low:?}..{high:?}"
            ));
        }
        volume += solid_volume;
        area += solid_area;
        faces += face_count;
        edges += edge_count;
    }
    let mut extra = BTreeMap::new();
    extra.insert("bodies".to_string(), json!(bodies.len()));
    extra.insert("check_issues".to_string(), json!(issues));
    extra.insert(
        "check_method".to_string(),
        json!("mass properties finite/non-zero and topology non-empty (cadrum has no BRepCheck)"),
    );
    Ok(VerifyMetrics {
        valid,
        closed: valid,
        volume: Some(volume),
        area: Some(area),
        faces: Some(faces),
        edges: Some(edges),
        vertices: None,
        extra,
    })
}

fn read_step(bytes: &[u8]) -> Result<Vec<Solid>, String> {
    let mut reader = bytes;
    let solids = Solid::read_step(&mut reader, Step::default()).map_err(|err| err.to_string())?;
    if solids.is_empty() {
        return Err("STEP file has no solids".to_string());
    }
    Ok(solids)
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

fn point(array: [f64; 3]) -> DVec3 {
    DVec3::new(array[0], array[1], array[2])
}

fn place(solid: Solid, offset: [f64; 3]) -> Solid {
    if offset == [0.0, 0.0, 0.0] {
        solid
    } else {
        solid.translate(point(offset))
    }
}

fn build_box(args: &Value) -> Result<(Solid, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let size = array3(args, "size", None)?;
    if !size.iter().all(|&value| value > 0.0) {
        return Err(AdapterError::invalid("box size must be positive"));
    }
    let corner0 = point(origin);
    let corner1 = DVec3::new(
        origin[0] + size[0],
        origin[1] + size[1],
        origin[2] + size[2],
    );
    let start = Instant::now();
    let body = Solid::cube(corner0, corner1);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((body, duration_ns))
}

fn build_cylinder(args: &Value) -> Result<(Solid, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let radius = number(args, "radius")?;
    let height = number(args, "height")?;
    if radius <= 0.0 || height <= 0.0 {
        return Err(AdapterError::invalid(
            "cylinder radius and height must be positive",
        ));
    }
    let axis = DVec3::Z * height;
    let start = Instant::now();
    let body = place(Solid::cylinder(radius, axis), origin);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((body, duration_ns))
}

fn build_sphere(args: &Value) -> Result<(Solid, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let radius = number(args, "radius")?;
    if radius <= 0.0 {
        return Err(AdapterError::invalid("sphere radius must be positive"));
    }
    let start = Instant::now();
    let body = place(Solid::sphere(radius), center);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((body, duration_ns))
}

fn build_cone(args: &Value) -> Result<(Solid, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let base = number(args, "base_radius")?;
    let top = number(args, "top_radius")?;
    let height = number(args, "height")?;
    if base < 0.0 || top < 0.0 || base + top <= 0.0 || height <= 0.0 || base == top {
        return Err(AdapterError::invalid("cone radii/height out of range"));
    }
    let axis = DVec3::Z * height;
    let start = Instant::now();
    let body = place(Solid::cone(base, top, axis), origin);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((body, duration_ns))
}

fn build_torus(args: &Value) -> Result<(Solid, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let major = number(args, "major_radius")?;
    let minor = number(args, "minor_radius")?;
    if minor <= 0.0 || minor >= major {
        return Err(AdapterError::invalid("torus needs 0 < minor < major"));
    }
    let start = Instant::now();
    let body = place(Solid::torus(major, minor, DVec3::Z), center);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((body, duration_ns))
}

fn bodies_handle(handles: &HandleTable<OcctEntity>, id: u64) -> Result<&[Solid], AdapterError> {
    match handles.get(id)? {
        OcctEntity::Bodies(bodies) => Ok(bodies),
        OcctEntity::Bytes(_) => Err(AdapterError::invalid(format!("handle {id} is not a body"))),
    }
}

fn body_handle(handles: &HandleTable<OcctEntity>, id: u64) -> Result<&Solid, AdapterError> {
    bodies_handle(handles, id)?
        .first()
        .ok_or_else(|| AdapterError::failed("body handle is empty"))
}

fn run_boolean(
    op: &str,
    args: &Value,
    handles: &HandleTable<OcctEntity>,
) -> Result<(Solid, u64), AdapterError> {
    let a = body_handle(handles, handle(args, "a")?)?;
    let b = body_handle(handles, handle(args, "b")?)?;
    let start = Instant::now();
    let result = match op {
        "union" => (Boolean::from(a) + b).build(),
        "difference" => (Boolean::from(a) - b).build(),
        "intersection" => (Boolean::from(a) * b).build(),
        other => {
            return Err(AdapterError::unsupported(format!(
                "unknown boolean {other}"
            )));
        }
    };
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let body = result.map_err(|err| AdapterError::failed(err.to_string()))?;
    Ok((body, duration_ns))
}

fn edge_through(solid: &Solid, through: [f64; 3]) -> Result<usize, AdapterError> {
    let target = point(through);
    let mut best: Option<(f64, usize)> = None;
    for (index, edge) in solid.iter_edge().enumerate() {
        let (closest, _) = edge.project(target);
        let distance = (closest - target).length();
        if best.is_none_or(|(current, _)| distance < current) {
            best = Some((distance, index));
        }
    }
    match best {
        Some((distance, index)) if distance <= 1e-4 => Ok(index),
        Some((distance, _)) => Err(AdapterError::failed(format!(
            "no edge through the given point (closest edge is {distance} mm away)"
        ))),
        None => Err(AdapterError::failed("body has no edges")),
    }
}

fn run_blend(
    op: &str,
    args: &Value,
    handles: &HandleTable<OcctEntity>,
) -> Result<(Solid, u64), AdapterError> {
    let solid = body_handle(handles, handle(args, "body")?)?;
    let through = array3(args, "through", None)?;
    let size_key = if op == "fillet" { "radius" } else { "distance" };
    let size = number(args, size_key)?;
    if size <= 0.0 {
        return Err(AdapterError::invalid("blend size must be positive"));
    }
    let index = edge_through(solid, through)?;
    let edge = solid
        .iter_edge()
        .nth(index)
        .ok_or_else(|| AdapterError::failed("selected edge disappeared"))?;
    let start = Instant::now();
    let result = if op == "fillet" {
        solid.fillet_edges(size, std::iter::once(edge))
    } else {
        solid.chamfer_edges(size, std::iter::once(edge))
    };
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let body = result.map_err(|err| AdapterError::failed(err.to_string()))?;
    Ok((body, duration_ns))
}

fn main() -> ExitCode {
    match serve(OcctBackend) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("occt adapter: {err}");
            ExitCode::FAILURE
        }
    }
}
