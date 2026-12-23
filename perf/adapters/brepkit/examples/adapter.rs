//! cadperf adapter over brepkit.

use std::collections::BTreeMap;
use std::process::ExitCode;
use std::time::Instant;

use brepkit_io::arena_io::{deserialize_solid, serialize_solid};
use brepkit_math::mat::Mat4;
use brepkit_operations::boolean::{BooleanOp, boolean};
use brepkit_operations::measure::{solid_surface_area, solid_volume};
use brepkit_operations::primitives::{make_box, make_cone, make_cylinder, make_sphere, make_torus};
use brepkit_operations::transform::transform_solid;
use brepkit_operations::validate::validate_solid;
use brepkit_topology::Topology;
use brepkit_topology::explorer::{solid_edges, solid_faces, solid_vertices};
use brepkit_topology::solid::SolidId;
use cadperf_adapter_sdk::{AdapterError, Backend, HandleTable, TimedResult, serve};
use cadperf_protocol::{Hello, PROTOCOL_VERSION, VerifyMetrics};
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
    "load_file",
    "step_read",
    "step_write",
];

enum BrepkitEntity {
    Body(Box<SolidBody>),
    Bytes(Vec<u8>),
}

struct SolidBody {
    topo: Topology,
    solids: Vec<SolidId>,
}

struct BrepkitBackend;

impl Backend for BrepkitBackend {
    type Entity = BrepkitEntity;

    fn hello(&self) -> Hello {
        Hello {
            name: "brepkit".to_string(),
            version: "4.12.9".to_string(),
            protocol: PROTOCOL_VERSION,
            ops: OPS.iter().map(|op| (*op).to_string()).collect(),
            config: json!({
                "backend": "brepkit-operations primitives + boolean, brepkit-io STEP",
                "volume_deflection": 0.001,
                "area_deflection": 0.001,
                "threads": "single-threaded kernel"
            }),
        }
    }

    fn build(
        &mut self,
        op: &str,
        args: &Value,
        handles: &mut HandleTable<Self::Entity>,
    ) -> Result<Self::Entity, AdapterError> {
        match op {
            "box" => build_box(args).map(|(body, _)| BrepkitEntity::Body(Box::new(body))),
            "cylinder" => build_cylinder(args).map(|(body, _)| BrepkitEntity::Body(Box::new(body))),
            "sphere" => build_sphere(args).map(|(body, _)| BrepkitEntity::Body(Box::new(body))),
            "cone" => build_cone(args).map(|(body, _)| BrepkitEntity::Body(Box::new(body))),
            "torus" => build_torus(args).map(|(body, _)| BrepkitEntity::Body(Box::new(body))),
            "union" | "difference" | "intersection" => run_boolean(op, args, handles)
                .map(|(body, _, _)| BrepkitEntity::Body(Box::new(body))),
            "load_file" => load_file(args).map(BrepkitEntity::Bytes),
            other => Err(AdapterError::unsupported(format!(
                "brepkit adapter does not implement {other}"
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
                    value: BrepkitEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cylinder" => {
                let (body, duration_ns) = build_cylinder(args)?;
                Ok(TimedResult {
                    value: BrepkitEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "sphere" => {
                let (body, duration_ns) = build_sphere(args)?;
                Ok(TimedResult {
                    value: BrepkitEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cone" => {
                let (body, duration_ns) = build_cone(args)?;
                Ok(TimedResult {
                    value: BrepkitEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "torus" => {
                let (body, duration_ns) = build_torus(args)?;
                Ok(TimedResult {
                    value: BrepkitEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "union" | "difference" | "intersection" => {
                let (body, duration_ns, precopy_ns) = run_boolean(op, args, handles)?;
                Ok(TimedResult {
                    value: BrepkitEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: Some(precopy_ns),
                })
            }
            "step_read" => {
                let bytes = match handles.get(handle(args, "file")?)? {
                    BrepkitEntity::Bytes(bytes) => bytes.as_slice(),
                    BrepkitEntity::Body(_) => {
                        return Err(AdapterError::invalid("step_read expects a file handle"));
                    }
                };
                let text = std::str::from_utf8(bytes)
                    .map_err(|err| AdapterError::failed(format!("utf8: {err}")))?;
                let start = Instant::now();
                let result = import_step(text);
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let body = result.map_err(AdapterError::failed)?;
                Ok(TimedResult {
                    value: BrepkitEntity::Body(Box::new(body)),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "step_write" => {
                let body = match handles.get(handle(args, "body")?)? {
                    BrepkitEntity::Body(body) => body.as_ref(),
                    BrepkitEntity::Bytes(_) => {
                        return Err(AdapterError::invalid("step_write expects a body handle"));
                    }
                };
                let start = Instant::now();
                let result = brepkit_io::step::write_step(&body.topo, &body.solids);
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let text = result.map_err(|err| AdapterError::failed(err.to_string()))?;
                Ok(TimedResult {
                    value: BrepkitEntity::Bytes(text.into_bytes()),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            other => Err(AdapterError::unsupported(format!(
                "brepkit adapter does not implement {other}"
            ))),
        }
    }

    fn verify(&mut self, entity: &Self::Entity) -> Result<VerifyMetrics, AdapterError> {
        match entity {
            BrepkitEntity::Body(body) => metrics_for(&body.topo, &body.solids),
            BrepkitEntity::Bytes(bytes) => {
                let mut metrics = match std::str::from_utf8(bytes)
                    .map_err(|err| err.to_string())
                    .and_then(import_step)
                {
                    Ok(body) => metrics_for(&body.topo, &body.solids)?,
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

fn import_step(text: &str) -> Result<SolidBody, String> {
    let mut topo = Topology::new();
    let solids =
        brepkit_io::step::read_step(text, &mut topo).map_err(|err| format!("STEP read: {err}"))?;
    if solids.is_empty() {
        return Err("STEP file has no solids".to_string());
    }
    Ok(SolidBody { topo, solids })
}

fn metrics_for(topo: &Topology, solids: &[SolidId]) -> Result<VerifyMetrics, AdapterError> {
    let mut valid = !solids.is_empty();
    let mut faces = 0usize;
    let mut edges = 0usize;
    let mut vertices = 0usize;
    let mut volume = 0.0;
    let mut area = 0.0;
    let mut extra = BTreeMap::new();
    let mut issues = Vec::new();
    for &solid in solids {
        match validate_solid(topo, solid) {
            Ok(report) => {
                if !report.is_valid() {
                    valid = false;
                    issues.extend(
                        report
                            .issues
                            .iter()
                            .filter(|issue| {
                                issue.severity == brepkit_operations::validate::Severity::Error
                            })
                            .map(|issue| issue.description.clone()),
                    );
                }
            }
            Err(err) => {
                valid = false;
                issues.push(err.to_string());
            }
        }
        faces += solid_faces(topo, solid)
            .map_err(|err| AdapterError::failed(err.to_string()))?
            .len();
        edges += solid_edges(topo, solid)
            .map_err(|err| AdapterError::failed(err.to_string()))?
            .len();
        vertices += solid_vertices(topo, solid)
            .map_err(|err| AdapterError::failed(err.to_string()))?
            .len();
        volume += solid_volume(topo, solid, 0.001)
            .map_err(|err| AdapterError::failed(err.to_string()))?;
        area += solid_surface_area(topo, solid, 0.001)
            .map_err(|err| AdapterError::failed(err.to_string()))?;
    }
    extra.insert("bodies".to_string(), json!(solids.len()));
    extra.insert("check_issues".to_string(), json!(issues));
    Ok(VerifyMetrics {
        valid,
        closed: valid,
        volume: Some(volume),
        area: Some(area),
        faces: Some(faces),
        edges: Some(edges),
        vertices: Some(vertices),
        extra,
    })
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

fn placed(topo: &mut Topology, solid: SolidId, offset: [f64; 3]) -> Result<(), AdapterError> {
    if offset == [0.0, 0.0, 0.0] {
        return Ok(());
    }
    let transform = Mat4::translation(offset[0], offset[1], offset[2]);
    transform_solid(topo, solid, &transform).map_err(|err| AdapterError::failed(err.to_string()))
}

fn body(solid: SolidId, topo: Topology) -> SolidBody {
    SolidBody {
        topo,
        solids: vec![solid],
    }
}

fn build_box(args: &Value) -> Result<(SolidBody, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let size = array3(args, "size", None)?;
    if !size.iter().all(|&value| value > 0.0) {
        return Err(AdapterError::invalid("box size must be positive"));
    }
    let start = Instant::now();
    let mut topo = Topology::new();
    let result = make_box(&mut topo, size[0], size[1], size[2])
        .map_err(|err| AdapterError::failed(err.to_string()))
        .and_then(|solid| {
            placed(&mut topo, solid, origin)?;
            Ok(body(solid, topo))
        });
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((result?, duration_ns))
}

fn build_cylinder(args: &Value) -> Result<(SolidBody, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let radius = number(args, "radius")?;
    let height = number(args, "height")?;
    if radius <= 0.0 || height <= 0.0 {
        return Err(AdapterError::invalid(
            "cylinder radius and height must be positive",
        ));
    }
    let start = Instant::now();
    let mut topo = Topology::new();
    let result = make_cylinder(&mut topo, radius, height)
        .map_err(|err| AdapterError::failed(err.to_string()))
        .and_then(|solid| {
            placed(&mut topo, solid, origin)?;
            Ok(body(solid, topo))
        });
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((result?, duration_ns))
}

fn build_sphere(args: &Value) -> Result<(SolidBody, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let radius = number(args, "radius")?;
    if radius <= 0.0 {
        return Err(AdapterError::invalid("sphere radius must be positive"));
    }
    let start = Instant::now();
    let mut topo = Topology::new();
    let result = make_sphere(&mut topo, radius, 32)
        .map_err(|err| AdapterError::failed(err.to_string()))
        .and_then(|solid| {
            placed(&mut topo, solid, center)?;
            Ok(body(solid, topo))
        });
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((result?, duration_ns))
}

fn build_cone(args: &Value) -> Result<(SolidBody, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let base = number(args, "base_radius")?;
    let top = number(args, "top_radius")?;
    let height = number(args, "height")?;
    if base < 0.0 || top < 0.0 || base + top <= 0.0 || height <= 0.0 || base == top {
        return Err(AdapterError::invalid("cone radii/height out of range"));
    }
    let start = Instant::now();
    let mut topo = Topology::new();
    let result = make_cone(&mut topo, base, top, height)
        .map_err(|err| AdapterError::failed(err.to_string()))
        .and_then(|solid| {
            placed(&mut topo, solid, origin)?;
            Ok(body(solid, topo))
        });
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((result?, duration_ns))
}

fn build_torus(args: &Value) -> Result<(SolidBody, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let major = number(args, "major_radius")?;
    let minor = number(args, "minor_radius")?;
    if minor <= 0.0 || minor >= major {
        return Err(AdapterError::invalid("torus needs 0 < minor < major"));
    }
    let start = Instant::now();
    let mut topo = Topology::new();
    let result = make_torus(&mut topo, major, minor, 32)
        .map_err(|err| AdapterError::failed(err.to_string()))
        .and_then(|solid| {
            placed(&mut topo, solid, center)?;
            Ok(body(solid, topo))
        });
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((result?, duration_ns))
}

fn body_handle(handles: &HandleTable<BrepkitEntity>, id: u64) -> Result<&SolidBody, AdapterError> {
    match handles.get(id)? {
        BrepkitEntity::Body(body) => Ok(body.as_ref()),
        BrepkitEntity::Bytes(_) => Err(AdapterError::invalid(format!("handle {id} is not a body"))),
    }
}

fn run_boolean(
    op: &str,
    args: &Value,
    handles: &HandleTable<BrepkitEntity>,
) -> Result<(SolidBody, u64, u64), AdapterError> {
    let a = body_handle(handles, handle(args, "a")?)?;
    let b = body_handle(handles, handle(args, "b")?)?;
    let Some(&a_solid) = a.solids.first() else {
        return Err(AdapterError::failed("boolean operand a has no solid"));
    };
    let Some(&b_solid) = b.solids.first() else {
        return Err(AdapterError::failed("boolean operand b has no solid"));
    };
    let kind = match op {
        "union" => BooleanOp::Fuse,
        "difference" => BooleanOp::Cut,
        "intersection" => BooleanOp::Intersect,
        other => {
            return Err(AdapterError::unsupported(format!(
                "unknown boolean {other}"
            )));
        }
    };
    let copy_start = Instant::now();
    let b_bytes =
        serialize_solid(&b.topo, b_solid).map_err(|err| AdapterError::failed(err.to_string()))?;
    let mut topo = a.topo.clone();
    let b_in_a = deserialize_solid(&b_bytes, &mut topo)
        .map_err(|err| AdapterError::failed(err.to_string()))?;
    let precopy_ns = u64::try_from(copy_start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let start = Instant::now();
    let result = boolean(&mut topo, kind, a_solid, b_in_a);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let solid = result.map_err(|err| AdapterError::failed(err.to_string()))?;
    Ok((body(solid, topo), duration_ns, precopy_ns))
}

fn main() -> ExitCode {
    match serve(BrepkitBackend) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("brepkit adapter: {err}");
            ExitCode::FAILURE
        }
    }
}
