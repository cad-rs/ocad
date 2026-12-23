//! cadperf adapter over popkern.

use std::collections::BTreeMap;
use std::process::ExitCode;
use std::sync::Arc;
use std::time::Instant;

use cadperf_adapter_sdk::{AdapterError, Backend, HandleTable, TimedResult, serve};
use cadperf_protocol::{Hello, PROTOCOL_VERSION, VerifyMetrics};
use popkern_bool::{BoolOperation, boolean};
use popkern_core::geometry::{Point3, Transform3, Vec3};
use popkern_core::tolerance::Tolerance;
use popkern_core::topology::BRep;
use popkern_io::{
    OpaqueBag, ProductMetadata, RepresentationContext, ShapeRep, ShapeRepKind, StepDocument,
    StepExportOptions, StepImportOptions, StepProductNode, UnitContext, export_step, import_step,
};
use popkern_measure::{body_surface_area, body_volume};
use serde_json::{Value, json};

const OPS: &[&str] = &[
    "box",
    "cylinder",
    "sphere",
    "torus",
    "union",
    "difference",
    "intersection",
    "load_file",
    "step_read",
    "step_write",
];

enum PopkernEntity {
    Bodies(Vec<BRep>),
    Bytes(Vec<u8>),
}

struct PopkernBackend;

impl Backend for PopkernBackend {
    type Entity = PopkernEntity;

    fn hello(&self) -> Hello {
        Hello {
            name: "popkern".to_string(),
            version: "0.1.0".to_string(),
            protocol: PROTOCOL_VERSION,
            ops: OPS.iter().map(|op| (*op).to_string()).collect(),
            config: json!({
                "backend": "popkern-core constructors + popkern-bool + popkern-io STEP",
                "tolerance": "Tolerance::default (linear 1e-6, angular 1e-4)",
                "threads": "single-threaded kernel baseline"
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
            "box" => build_box(args).map(|(body, _)| PopkernEntity::Bodies(vec![body])),
            "cylinder" => build_cylinder(args).map(|(body, _)| PopkernEntity::Bodies(vec![body])),
            "sphere" => build_sphere(args).map(|(body, _)| PopkernEntity::Bodies(vec![body])),
            "torus" => build_torus(args).map(|(body, _)| PopkernEntity::Bodies(vec![body])),
            "load_file" => load_file(args).map(PopkernEntity::Bytes),
            other => Err(AdapterError::unsupported(format!(
                "popkern adapter does not implement {other}"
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
                    value: PopkernEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cylinder" => {
                let (body, duration_ns) = build_cylinder(args)?;
                Ok(TimedResult {
                    value: PopkernEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "sphere" => {
                let (body, duration_ns) = build_sphere(args)?;
                Ok(TimedResult {
                    value: PopkernEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "torus" => {
                let (body, duration_ns) = build_torus(args)?;
                Ok(TimedResult {
                    value: PopkernEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "union" | "difference" | "intersection" => {
                let (entity, duration_ns, precopy_ns) = run_boolean(op, args, handles)?;
                Ok(TimedResult {
                    value: entity,
                    duration_ns,
                    precopy_ns: Some(precopy_ns),
                })
            }
            "step_read" => {
                let bytes = match handles.get(handle(args, "file")?)? {
                    PopkernEntity::Bytes(bytes) => bytes.as_slice(),
                    PopkernEntity::Bodies(_) => {
                        return Err(AdapterError::invalid("step_read expects a file handle"));
                    }
                };
                let start = Instant::now();
                let result = import_step(bytes, &StepImportOptions::default());
                let bodies = result.map(|result| {
                    let mut solids = Vec::new();
                    for product in result.document.products {
                        for shape in product.shapes {
                            solids.extend(shape.solids.iter().cloned());
                        }
                    }
                    solids
                });
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let bodies = bodies.map_err(|err| AdapterError::failed(err.to_string()))?;
                if bodies.is_empty() {
                    return Err(AdapterError::failed("STEP file has no solids"));
                }
                Ok(TimedResult {
                    value: PopkernEntity::Bodies(bodies),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "step_write" => {
                let bodies = match handles.get(handle(args, "body")?)? {
                    PopkernEntity::Bodies(bodies) => bodies,
                    PopkernEntity::Bytes(_) => {
                        return Err(AdapterError::invalid("step_write expects a body handle"));
                    }
                };
                let copy_start = Instant::now();
                let doc = document_from_bodies(bodies);
                let precopy_ns = u64::try_from(copy_start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let start = Instant::now();
                let result = export_step(&doc, &StepExportOptions::default());
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let bytes = result.map_err(|err| AdapterError::failed(err.to_string()))?;
                Ok(TimedResult {
                    value: PopkernEntity::Bytes(bytes),
                    duration_ns,
                    precopy_ns: Some(precopy_ns),
                })
            }
            other => Err(AdapterError::unsupported(format!(
                "popkern adapter does not implement {other}"
            ))),
        }
    }

    fn verify(&mut self, entity: &Self::Entity) -> Result<VerifyMetrics, AdapterError> {
        match entity {
            PopkernEntity::Bodies(bodies) => metrics_for(bodies),
            PopkernEntity::Bytes(bytes) => {
                let result = std::str::from_utf8(bytes)
                    .map_err(|err| err.to_string())
                    .and_then(|_| {
                        import_step(bytes, &StepImportOptions::default())
                            .map_err(|err| err.to_string())
                    })
                    .map(|result| {
                        let mut solids = Vec::new();
                        for product in result.document.products {
                            for shape in product.shapes {
                                solids.extend(shape.solids.iter().cloned());
                            }
                        }
                        solids
                    });
                let mut metrics = match result {
                    Ok(bodies) => metrics_for(&bodies)?,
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

fn document_from_bodies(bodies: &[BRep]) -> StepDocument {
    let shape = ShapeRep {
        kind: ShapeRepKind::AdvancedBrep,
        solids: bodies.to_vec(),
        context: RepresentationContext::default(),
        non_brep_items: Vec::new(),
    };
    let product = StepProductNode {
        name: "part".to_string(),
        id: "part".to_string(),
        children: Vec::new(),
        shapes: vec![Arc::new(shape)],
        metadata: ProductMetadata::default(),
    };
    StepDocument {
        products: vec![product],
        roots: vec![0],
        units: UnitContext::default(),
        opaque_bag: OpaqueBag::default(),
    }
}

fn metrics_for(bodies: &[BRep]) -> Result<VerifyMetrics, AdapterError> {
    let tolerance = Tolerance::default();
    let mut valid = !bodies.is_empty();
    let mut issues = Vec::new();
    let mut volume = 0.0;
    let mut area = 0.0;
    let mut faces = 0usize;
    let mut edges = 0usize;
    let mut vertices = 0usize;
    for body in bodies {
        let problems = body.validate_all();
        if !problems.is_empty() {
            valid = false;
            issues.extend(problems.iter().map(|problem| format!("{problem:?}")));
        }
        volume +=
            body_volume(body, &tolerance).map_err(|err| AdapterError::failed(err.to_string()))?;
        area += body_surface_area(body, &tolerance)
            .map_err(|err| AdapterError::failed(err.to_string()))?;
        faces += body.faces.len();
        edges += body.edges.len();
        vertices += body.vertices.len();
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

fn translate(body: BRep, offset: [f64; 3]) -> Result<BRep, AdapterError> {
    if offset == [0.0, 0.0, 0.0] {
        return Ok(body);
    }
    body.transform(&Transform3::translation(offset[0], offset[1], offset[2]))
        .map_err(|err| AdapterError::failed(err.to_string()))
}

fn build_box(args: &Value) -> Result<(BRep, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let size = array3(args, "size", None)?;
    if !size.iter().all(|&value| value > 0.0) {
        return Err(AdapterError::invalid("box size must be positive"));
    }
    let profile = [
        Point3::new(0.0, 0.0, 0.0),
        Point3::new(size[0], 0.0, 0.0),
        Point3::new(size[0], size[1], 0.0),
        Point3::new(0.0, size[1], 0.0),
    ];
    let start = Instant::now();
    let result = BRep::prism(
        &profile,
        Vec3::new(0.0, 0.0, 1.0),
        size[2],
        Tolerance::default(),
    )
    .map_err(|err| AdapterError::failed(err.to_string()))
    .and_then(|body| translate(body, origin));
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((result?, duration_ns))
}

fn build_cylinder(args: &Value) -> Result<(BRep, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let radius = number(args, "radius")?;
    let height = number(args, "height")?;
    if radius <= 0.0 || height <= 0.0 {
        return Err(AdapterError::invalid(
            "cylinder radius and height must be positive",
        ));
    }
    let start = Instant::now();
    let result = BRep::cylinder(radius, height, Tolerance::default())
        .map_err(|err| AdapterError::failed(err.to_string()))
        .and_then(|body| translate(body, origin));
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((result?, duration_ns))
}

fn build_sphere(args: &Value) -> Result<(BRep, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let radius = number(args, "radius")?;
    if radius <= 0.0 {
        return Err(AdapterError::invalid("sphere radius must be positive"));
    }
    let start = Instant::now();
    let result = BRep::sphere(radius, Tolerance::default())
        .map_err(|err| AdapterError::failed(err.to_string()))
        .and_then(|body| translate(body, center));
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((result?, duration_ns))
}

fn build_torus(args: &Value) -> Result<(BRep, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let major = number(args, "major_radius")?;
    let minor = number(args, "minor_radius")?;
    if minor <= 0.0 || minor >= major {
        return Err(AdapterError::invalid("torus needs 0 < minor < major"));
    }
    let start = Instant::now();
    let result = BRep::torus(major, minor, Tolerance::default())
        .map_err(|err| AdapterError::failed(err.to_string()))
        .and_then(|body| translate(body, center));
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    Ok((result?, duration_ns))
}

fn bodies_handle(
    handles: &HandleTable<PopkernEntity>,
    id: u64,
) -> Result<&Vec<BRep>, AdapterError> {
    match handles.get(id)? {
        PopkernEntity::Bodies(bodies) => Ok(bodies),
        PopkernEntity::Bytes(_) => Err(AdapterError::invalid(format!("handle {id} is not a body"))),
    }
}

fn run_boolean(
    op: &str,
    args: &Value,
    handles: &HandleTable<PopkernEntity>,
) -> Result<(PopkernEntity, u64, u64), AdapterError> {
    let a = bodies_handle(handles, handle(args, "a")?)?;
    let b = bodies_handle(handles, handle(args, "b")?)?;
    let Some(a_body) = a.first() else {
        return Err(AdapterError::failed("boolean operand a has no body"));
    };
    let Some(b_body) = b.first() else {
        return Err(AdapterError::failed("boolean operand b has no body"));
    };
    let kind = match op {
        "union" => BoolOperation::Union,
        "difference" => BoolOperation::Subtraction,
        "intersection" => BoolOperation::Intersection,
        other => {
            return Err(AdapterError::unsupported(format!(
                "unknown boolean {other}"
            )));
        }
    };
    let copy_start = Instant::now();
    let a_copy = a_body.clone();
    let b_copy = b_body.clone();
    let precopy_ns = u64::try_from(copy_start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let start = Instant::now();
    let result = boolean(kind, a_copy, b_copy, Tolerance::default(), None);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let body = result.map_err(|err| AdapterError::failed(err.to_string()))?;
    Ok((PopkernEntity::Bodies(vec![body]), duration_ns, precopy_ns))
}

fn main() -> ExitCode {
    match serve(PopkernBackend) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("popkern adapter: {err}");
            ExitCode::FAILURE
        }
    }
}
