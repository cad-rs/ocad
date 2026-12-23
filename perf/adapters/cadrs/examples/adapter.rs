//! cadperf adapter over cadrs_kernel.

use std::collections::BTreeMap;
use std::process::ExitCode;
use std::time::Instant;

use cadperf_adapter_sdk::{AdapterError, Backend, HandleTable, TimedResult, serve};
use cadperf_protocol::{Hello, PROTOCOL_VERSION, VerifyMetrics};
use cadrs_kernel::exchange::ExchangeFormat;
use cadrs_kernel::{BodyId, BoolOp, DefaultKernel, Kernel, Primitive, Spindle};
use nalgebra::{Point3, Unit, Vector3};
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

enum CadrsEntity {
    Bodies(Vec<BodyId>),
    Bytes(Vec<u8>),
}

struct CadrsBackend {
    kernel: DefaultKernel,
    last_timed: Vec<BodyId>,
}

impl CadrsBackend {
    fn new() -> Self {
        Self {
            kernel: DefaultKernel::new(),
            last_timed: Vec::new(),
        }
    }

    fn clear_timed(&mut self) {
        for body in self.last_timed.drain(..) {
            self.kernel.release(body);
        }
    }
}

impl Backend for CadrsBackend {
    type Entity = CadrsEntity;

    fn hello(&self) -> Hello {
        Hello {
            name: "cadrs".to_string(),
            version: "0.2.12-beta".to_string(),
            protocol: PROTOCOL_VERSION,
            ops: OPS.iter().map(|op| (*op).to_string()).collect(),
            config: json!({
                "backend": "cadrs_kernel native primitive/boolean + exchange STEP",
                "tolerance": "cadrs_kernel defaults",
                "threads": "single-threaded baseline; driver sets RAYON_NUM_THREADS=1"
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
            "box" => build_box(&mut self.kernel, args).map(|(entity, _)| entity),
            "cylinder" => build_cylinder(&mut self.kernel, args).map(|(entity, _)| entity),
            "sphere" => build_sphere(&mut self.kernel, args).map(|(entity, _)| entity),
            "cone" => build_cone(&mut self.kernel, args).map(|(entity, _)| entity),
            "torus" => build_torus(&mut self.kernel, args).map(|(entity, _)| entity),
            "load_file" => load_file(args).map(CadrsEntity::Bytes),
            other => Err(AdapterError::unsupported(format!(
                "cadrs adapter does not implement {other}"
            ))),
        }
    }

    fn invoke(
        &mut self,
        op: &str,
        args: &Value,
        handles: &mut HandleTable<Self::Entity>,
    ) -> Result<TimedResult<Self::Entity>, AdapterError> {
        self.clear_timed();
        match op {
            "box" => {
                let (entity, duration_ns) = build_box(&mut self.kernel, args)?;
                self.note_timed(&entity);
                Ok(TimedResult {
                    value: entity,
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cylinder" => {
                let (entity, duration_ns) = build_cylinder(&mut self.kernel, args)?;
                self.note_timed(&entity);
                Ok(TimedResult {
                    value: entity,
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "sphere" => {
                let (entity, duration_ns) = build_sphere(&mut self.kernel, args)?;
                self.note_timed(&entity);
                Ok(TimedResult {
                    value: entity,
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cone" => {
                let (entity, duration_ns) = build_cone(&mut self.kernel, args)?;
                self.note_timed(&entity);
                Ok(TimedResult {
                    value: entity,
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "torus" => {
                let (entity, duration_ns) = build_torus(&mut self.kernel, args)?;
                self.note_timed(&entity);
                Ok(TimedResult {
                    value: entity,
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "union" | "difference" | "intersection" => {
                let (entity, duration_ns) = self.run_boolean(op, args, handles)?;
                self.note_timed(&entity);
                Ok(TimedResult {
                    value: entity,
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "step_read" => {
                let bytes = match handles.get(handle(args, "file")?)? {
                    CadrsEntity::Bytes(bytes) => bytes.as_slice(),
                    CadrsEntity::Bodies(_) => {
                        return Err(AdapterError::invalid("step_read expects a file handle"));
                    }
                };
                let start = Instant::now();
                let result = self.kernel.import_model(ExchangeFormat::Step, bytes);
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let model = result.map_err(|err| AdapterError::failed(err.to_string()))?;
                let bodies: Vec<BodyId> = model.parts.into_iter().map(|part| part.body).collect();
                if bodies.is_empty() {
                    return Err(AdapterError::failed("STEP file has no bodies"));
                }
                let entity = CadrsEntity::Bodies(bodies);
                self.note_timed(&entity);
                Ok(TimedResult {
                    value: entity,
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "step_write" => {
                let bodies = match handles.get(handle(args, "body")?)? {
                    CadrsEntity::Bodies(bodies) => bodies,
                    CadrsEntity::Bytes(_) => {
                        return Err(AdapterError::invalid("step_write expects a body handle"));
                    }
                };
                let parts: Vec<(BodyId, String)> = bodies
                    .iter()
                    .enumerate()
                    .map(|(index, body)| (*body, format!("part{index}")))
                    .collect();
                let start = Instant::now();
                let result = self
                    .kernel
                    .export_model(ExchangeFormat::Step, "part", &parts, &[]);
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let bytes = result.map_err(|err| AdapterError::failed(err.to_string()))?;
                Ok(TimedResult {
                    value: CadrsEntity::Bytes(bytes),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            other => Err(AdapterError::unsupported(format!(
                "cadrs adapter does not implement {other}"
            ))),
        }
    }

    fn verify(&mut self, entity: &Self::Entity) -> Result<VerifyMetrics, AdapterError> {
        match entity {
            CadrsEntity::Bodies(bodies) => self.metrics_for(bodies),
            CadrsEntity::Bytes(bytes) => {
                let result = self.verify_step_bytes(bytes);
                let mut metrics = match result {
                    Ok(metrics) => metrics,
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

impl CadrsBackend {
    fn note_timed(&mut self, entity: &CadrsEntity) {
        if let CadrsEntity::Bodies(bodies) = entity {
            self.last_timed = bodies.clone();
        }
    }

    fn run_boolean(
        &mut self,
        op: &str,
        args: &Value,
        handles: &HandleTable<CadrsEntity>,
    ) -> Result<(CadrsEntity, u64), AdapterError> {
        let target = bodies_handle(handles, handle(args, "a")?)?;
        let tools = bodies_handle(handles, handle(args, "b")?)?;
        let Some(&target_id) = target.first() else {
            return Err(AdapterError::failed("boolean target has no body"));
        };
        let kind = match op {
            "union" => BoolOp::Union,
            "difference" => BoolOp::Subtract,
            "intersection" => BoolOp::Intersect,
            other => {
                return Err(AdapterError::unsupported(format!(
                    "unknown boolean {other}"
                )));
            }
        };
        let start = Instant::now();
        let result = self.kernel.boolean(kind, target_id, tools);
        let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
        let result = result.map_err(|err| AdapterError::failed(err.to_string()))?;
        if result.bodies.is_empty() {
            return Err(AdapterError::failed("boolean returned no bodies"));
        }
        Ok((CadrsEntity::Bodies(result.bodies), duration_ns))
    }

    fn metrics_for(&self, bodies: &[BodyId]) -> Result<VerifyMetrics, AdapterError> {
        let mut valid = !bodies.is_empty();
        let mut issues = Vec::new();
        let mut volume = 0.0;
        let mut area = 0.0;
        let mut faces = 0usize;
        let mut edges = 0usize;
        let mut vertices = 0usize;
        for &body in bodies {
            let checked = self
                .kernel
                .get(body)
                .map_err(|err| AdapterError::failed(err.to_string()))?;
            let problems = checked.check();
            if !problems.is_empty() {
                valid = false;
                issues.extend(problems);
            }
            let mass = self
                .kernel
                .mass_properties(body)
                .map_err(|err| AdapterError::failed(err.to_string()))?;
            volume += mass.volume;
            area += mass.surface_area;
            faces += self
                .kernel
                .faces(body)
                .map_err(|err| AdapterError::failed(err.to_string()))?
                .len();
            edges += self
                .kernel
                .edges(body)
                .map_err(|err| AdapterError::failed(err.to_string()))?
                .len();
            vertices += self
                .kernel
                .vertices(body)
                .map_err(|err| AdapterError::failed(err.to_string()))?
                .len();
        }
        let mut extra = BTreeMap::new();
        extra.insert("bodies".to_string(), json!(bodies.len()));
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

    fn verify_step_bytes(&mut self, bytes: &[u8]) -> Result<VerifyMetrics, String> {
        let model = self
            .kernel
            .import_model(ExchangeFormat::Step, bytes)
            .map_err(|err| err.to_string())?;
        let bodies: Vec<BodyId> = model.parts.into_iter().map(|part| part.body).collect();
        let metrics = self.metrics_for(&bodies).map_err(|err| err.reason)?;
        for body in bodies {
            self.kernel.release(body);
        }
        Ok(metrics)
    }
}

fn bodies_handle(
    handles: &HandleTable<CadrsEntity>,
    id: u64,
) -> Result<&Vec<BodyId>, AdapterError> {
    match handles.get(id)? {
        CadrsEntity::Bodies(bodies) => Ok(bodies),
        CadrsEntity::Bytes(_) => Err(AdapterError::invalid(format!("handle {id} is not a body"))),
    }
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

fn load_file(args: &Value) -> Result<Vec<u8>, AdapterError> {
    let path = args
        .get("path")
        .and_then(Value::as_str)
        .ok_or_else(|| AdapterError::invalid("load_file needs a string path"))?;
    std::fs::read(path).map_err(|err| AdapterError::failed(format!("read {path}: {err}")))
}

fn point(p: [f64; 3]) -> Point3<f64> {
    Point3::new(p[0], p[1], p[2])
}

fn z_axis() -> Unit<Vector3<f64>> {
    Unit::new_normalize(Vector3::z())
}

fn x_axis() -> Unit<Vector3<f64>> {
    Unit::new_normalize(Vector3::x())
}

fn primitive_timed(
    kernel: &mut DefaultKernel,
    primitive: &Primitive,
) -> Result<(CadrsEntity, u64), AdapterError> {
    let start = Instant::now();
    let result = kernel.primitive(primitive);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let result = result.map_err(|err| AdapterError::failed(err.to_string()))?;
    if result.bodies.is_empty() {
        return Err(AdapterError::failed("primitive returned no bodies"));
    }
    Ok((CadrsEntity::Bodies(result.bodies), duration_ns))
}

fn build_box(kernel: &mut DefaultKernel, args: &Value) -> Result<(CadrsEntity, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let size = array3(args, "size", None)?;
    if !size.iter().all(|&value| value > 0.0) {
        return Err(AdapterError::invalid("box size must be positive"));
    }
    let min = point(origin);
    let max = Point3::new(
        origin[0] + size[0],
        origin[1] + size[1],
        origin[2] + size[2],
    );
    primitive_timed(kernel, &Primitive::Box { min, max })
}

fn build_cylinder(
    kernel: &mut DefaultKernel,
    args: &Value,
) -> Result<(CadrsEntity, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let radius = number(args, "radius")?;
    let height = number(args, "height")?;
    if radius <= 0.0 || height <= 0.0 {
        return Err(AdapterError::invalid(
            "cylinder radius and height must be positive",
        ));
    }
    primitive_timed(
        kernel,
        &Primitive::Cylinder {
            base: point(origin),
            axis: z_axis(),
            radius,
            height,
        },
    )
}

fn build_sphere(
    kernel: &mut DefaultKernel,
    args: &Value,
) -> Result<(CadrsEntity, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let radius = number(args, "radius")?;
    if radius <= 0.0 {
        return Err(AdapterError::invalid("sphere radius must be positive"));
    }
    primitive_timed(
        kernel,
        &Primitive::Sphere {
            center: point(center),
            radius,
            axis: z_axis(),
            seam: x_axis(),
        },
    )
}

fn build_cone(
    kernel: &mut DefaultKernel,
    args: &Value,
) -> Result<(CadrsEntity, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let base_radius = number(args, "base_radius")?;
    let top_radius = number(args, "top_radius")?;
    let height = number(args, "height")?;
    if base_radius < 0.0
        || top_radius < 0.0
        || base_radius + top_radius <= 0.0
        || height <= 0.0
        || base_radius == top_radius
    {
        return Err(AdapterError::invalid("cone radii/height out of range"));
    }
    primitive_timed(
        kernel,
        &Primitive::Cone {
            base: point(origin),
            axis: z_axis(),
            base_radius,
            top_radius,
            height,
        },
    )
}

fn build_torus(
    kernel: &mut DefaultKernel,
    args: &Value,
) -> Result<(CadrsEntity, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let major = number(args, "major_radius")?;
    let minor = number(args, "minor_radius")?;
    if minor <= 0.0 || minor >= major {
        return Err(AdapterError::invalid("torus needs 0 < minor < major"));
    }
    primitive_timed(
        kernel,
        &Primitive::Torus {
            center: point(center),
            axis: z_axis(),
            major,
            minor,
            spindle: Spindle::Refuse,
        },
    )
}

fn main() -> ExitCode {
    match serve(CadrsBackend::new()) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("cadrs adapter: {err}");
            ExitCode::FAILURE
        }
    }
}
