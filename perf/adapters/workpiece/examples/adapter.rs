//! cadperf adapter over Workpiece.

use std::collections::BTreeMap;
use std::process::ExitCode;
use std::time::Instant;

use cadperf_adapter_sdk::{AdapterError, Backend, HandleTable, TimedResult, serve};
use cadperf_protocol::{Hello, PROTOCOL_VERSION, VerifyMetrics};
use serde_json::{Value, json};
use workpiece_boolean::{Op, Solid, combine, measure, read, write};
use workpiece_core::math::{Axis, Point2, Point3};
use workpiece_core::world::topo::{BodyId, Topo};
use workpiece_core::world::{Datum, DatumFrame};
use workpiece_core::{Measure, Pose, Reference, Source, Standalone, Unit};
use workpiece_ops_blend::{Chamfer, ChamferArgs, Fillet, FilletArgs};
use workpiece_ops_sketch::{Shape, SketchArgs};
use workpiece_ops_sweep::{Extent, ExtrudeArgs, RevolveArgs};
use workpiece_shape::Combine;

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

enum WorkpieceEntity {
    Bodies(Vec<Solid>),
    Bytes(Vec<u8>),
}

struct WorkpieceBackend;

impl Backend for WorkpieceBackend {
    type Entity = WorkpieceEntity;

    fn hello(&self) -> Hello {
        Hello {
            name: "workpiece".to_string(),
            version: "0.2.1".to_string(),
            protocol: PROTOCOL_VERSION,
            ops: OPS.iter().map(|op| (*op).to_string()).collect(),
            config: json!({
                "backend": "workpiece-ops-sketch + workpiece-ops-sweep + workpiece-ops-blend + workpiece-boolean + workpiece-ops-step",
                "primitives": "sketch + extrude/revolve per operation",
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
            "box" => build_box(args).map(|(body, _)| WorkpieceEntity::Bodies(vec![body])),
            "cylinder" => build_cylinder(args).map(|(body, _)| WorkpieceEntity::Bodies(vec![body])),
            "sphere" => build_sphere(args).map(|(body, _)| WorkpieceEntity::Bodies(vec![body])),
            "cone" => build_cone(args).map(|(body, _)| WorkpieceEntity::Bodies(vec![body])),
            "torus" => build_torus(args).map(|(body, _)| WorkpieceEntity::Bodies(vec![body])),
            "load_file" => load_file(args).map(WorkpieceEntity::Bytes),
            other => Err(AdapterError::unsupported(format!(
                "workpiece adapter does not implement {other}"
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
                    value: WorkpieceEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cylinder" => {
                let (body, duration_ns) = build_cylinder(args)?;
                Ok(TimedResult {
                    value: WorkpieceEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "sphere" => {
                let (body, duration_ns) = build_sphere(args)?;
                Ok(TimedResult {
                    value: WorkpieceEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "cone" => {
                let (body, duration_ns) = build_cone(args)?;
                Ok(TimedResult {
                    value: WorkpieceEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "torus" => {
                let (body, duration_ns) = build_torus(args)?;
                Ok(TimedResult {
                    value: WorkpieceEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "union" | "difference" | "intersection" => {
                let (body, duration_ns) = run_boolean(op, args, handles)?;
                Ok(TimedResult {
                    value: WorkpieceEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "fillet" | "chamfer" => {
                let (body, duration_ns) = run_blend(op, args, handles)?;
                Ok(TimedResult {
                    value: WorkpieceEntity::Bodies(vec![body]),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "step_read" => {
                let bytes = match handles.get(handle(args, "file")?)? {
                    WorkpieceEntity::Bytes(bytes) => bytes.as_slice(),
                    WorkpieceEntity::Bodies(_) => {
                        return Err(AdapterError::invalid("step_read expects a file handle"));
                    }
                };
                let start = Instant::now();
                let result = read_step(bytes);
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let bodies = result.map_err(|err| AdapterError::failed(err))?;
                Ok(TimedResult {
                    value: WorkpieceEntity::Bodies(bodies),
                    duration_ns,
                    precopy_ns: None,
                })
            }
            "step_write" => {
                let bodies = bodies_handle(handles, handle(args, "body")?)?;
                let Some(body) = bodies.first() else {
                    return Err(AdapterError::failed("step_write body is empty"));
                };
                let copy_start = Instant::now();
                let payload = vec![("body".to_string(), body.clone())];
                let precopy_ns = u64::try_from(copy_start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let start = Instant::now();
                let result = workpiece_ops_step::export("part", &payload, Unit::Millimetre);
                let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
                let text = result.map_err(|err| AdapterError::failed(format!("{err:#}")))?;
                Ok(TimedResult {
                    value: WorkpieceEntity::Bytes(text.into_bytes()),
                    duration_ns,
                    precopy_ns: Some(precopy_ns),
                })
            }
            other => Err(AdapterError::unsupported(format!(
                "workpiece adapter does not implement {other}"
            ))),
        }
    }

    fn verify(&mut self, entity: &Self::Entity) -> Result<VerifyMetrics, AdapterError> {
        match entity {
            WorkpieceEntity::Bodies(bodies) => metrics_for(bodies),
            WorkpieceEntity::Bytes(bytes) => {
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
    let mut closed = valid;
    let mut issues = Vec::new();
    let mut volume = 0.0;
    let mut area = 0.0;
    let mut faces = 0usize;
    let mut edges = 0usize;
    let mut vertices = 0usize;
    for solid in bodies {
        let mut topo = Topo::new();
        match write(&mut topo, solid, "body") {
            Ok(_) => {
                if let Err(errors) = topo.validate() {
                    valid = false;
                    closed = false;
                    issues.extend(errors.iter().map(|error| format!("{error:?}")));
                }
            }
            Err(err) => {
                valid = false;
                closed = false;
                issues.push(err.to_string());
            }
        }
        let measured = measure(solid);
        volume += measured.volume;
        area += measured.area;
        faces += solid.faces.len();
        edges += solid.edges.len();
        vertices += solid.vertices.len();
    }
    let mut extra = BTreeMap::new();
    extra.insert("bodies".to_string(), json!(bodies.len()));
    extra.insert("check_issues".to_string(), json!(issues));
    Ok(VerifyMetrics {
        valid,
        closed,
        volume: Some(volume),
        area: Some(area),
        faces: Some(faces),
        edges: Some(edges),
        vertices: Some(vertices),
        extra,
    })
}

fn read_step(bytes: &[u8]) -> Result<Vec<Solid>, String> {
    let imported = workpiece_ops_step::import(bytes).map_err(|err| format!("{err:#}"))?;
    if imported.bodies.is_empty() {
        return Err(format!(
            "STEP file has no solids (refused: {:?})",
            imported.refused
        ));
    }
    Ok(imported.bodies.into_iter().map(|body| body.solid).collect())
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

fn insert_frame(b: &mut Standalone, at: [f64; 3]) -> Result<String, AdapterError> {
    let pose = Pose::from_translation(Point3::new(at[0], at[1], at[2]));
    let frame = DatumFrame::from_pose(pose)
        .map_err(|err| AdapterError::invalid(format!("invalid frame: {err}")))?;
    let name = "frame".to_string();
    b.world.datums.insert(name.clone(), Datum::Frame(frame));
    Ok(name)
}

fn take_solid(b: &Standalone) -> Result<Solid, AdapterError> {
    let id = b
        .world
        .topo
        .resolve::<BodyId>("body")
        .ok_or_else(|| AdapterError::failed("operation made no body"))?;
    read(&b.world.topo, id).map_err(|err| AdapterError::failed(err.to_string()))
}

fn apply_block(b: &mut Standalone, frame: &str, size: [f64; 3]) -> Result<(), AdapterError> {
    let mut sketch = SketchArgs::new("body-sketch");
    sketch.args.plane = Some(Reference::frame_axis(frame, Axis::Z));
    let [hx, hy] = [size[0] / 2.0, size[1] / 2.0];
    let corners = [[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]]
        .map(|point| sketch.args.add_point(Point2::from_array(point)));
    for k in 0..4 {
        sketch.args.add_line(corners[k], corners[(k + 1) % 4]);
    }
    sketch
        .apply(b)
        .map_err(|err| AdapterError::failed(format!("{err:#}")))?;
    let mut extrude = ExtrudeArgs::of("body", Some("body-sketch".to_string()), false);
    extrude.args.extent = Extent::Symmetric;
    extrude.args.distance = Measure::new(size[2]);
    extrude.args.combine = Combine::NewBody;
    extrude
        .apply(b)
        .map_err(|err| AdapterError::failed(format!("{err:#}")))
}

fn apply_cylinder(
    b: &mut Standalone,
    frame: &str,
    radius: f64,
    height: f64,
) -> Result<(), AdapterError> {
    let mut sketch = SketchArgs::new("body-sketch");
    sketch.args.plane = Some(Reference::frame_axis(frame, Axis::Z));
    let center = sketch.args.add_point(Point2::ZERO);
    sketch.args.add(Shape::Circle { center, radius });
    sketch
        .apply(b)
        .map_err(|err| AdapterError::failed(format!("{err:#}")))?;
    let mut extrude = ExtrudeArgs::of("body", Some("body-sketch".to_string()), false);
    extrude.args.distance = Measure::new(height);
    extrude.args.combine = Combine::NewBody;
    extrude
        .apply(b)
        .map_err(|err| AdapterError::failed(format!("{err:#}")))
}

fn apply_turned(
    b: &mut Standalone,
    frame: &str,
    points: &[[f64; 2]],
    arcs: &[([f64; 2], [f64; 2], [f64; 2])],
    circle: Option<([f64; 2], f64)>,
) -> Result<(), AdapterError> {
    let along = |[r, h]: [f64; 2]| Point2::new(h, r);
    let mut sketch = SketchArgs::new("body-sketch");
    sketch.args.plane = Some(Reference::frame_axis(frame, Axis::Y));
    {
        let args = &mut sketch.args;
        let ids: Vec<_> = points
            .iter()
            .map(|&point| args.add_point(along(point)))
            .collect();
        for pair in ids.windows(2) {
            args.add_line(pair[0], pair[1]);
        }
        for &(center, from, to) in arcs {
            let [center, from, to] = [center, from, to].map(|point| args.add_point(along(point)));
            args.add(Shape::Arc {
                center,
                start: from,
                end: to,
            });
        }
        if let Some((center, radius)) = circle {
            let center = args.add_point(along(center));
            args.add(Shape::Circle { center, radius });
        }
    }
    sketch
        .apply(b)
        .map_err(|err| AdapterError::failed(format!("{err:#}")))?;
    let mut revolve = RevolveArgs::of("body", Some("body-sketch".to_string()), false);
    revolve.args.axis = Some(Reference::frame_axis(frame, Axis::Z));
    revolve.args.combine = Combine::NewBody;
    revolve
        .apply(b)
        .map_err(|err| AdapterError::failed(format!("{err:#}")))
}

fn build_box(args: &Value) -> Result<(Solid, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let size = array3(args, "size", None)?;
    if !size.iter().all(|&value| value > 0.0) {
        return Err(AdapterError::invalid("box size must be positive"));
    }
    let center = [
        origin[0] + size[0] / 2.0,
        origin[1] + size[1] / 2.0,
        origin[2] + size[2] / 2.0,
    ];
    let mut b = Standalone::new();
    let frame = insert_frame(&mut b, center)?;
    let start = Instant::now();
    let result = apply_block(&mut b, &frame, size);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    result?;
    Ok((take_solid(&b)?, duration_ns))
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
    let mut b = Standalone::new();
    let frame = insert_frame(&mut b, origin)?;
    let start = Instant::now();
    let result = apply_cylinder(&mut b, &frame, radius, height);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    result?;
    Ok((take_solid(&b)?, duration_ns))
}

fn build_sphere(args: &Value) -> Result<(Solid, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let radius = number(args, "radius")?;
    if radius <= 0.0 {
        return Err(AdapterError::invalid("sphere radius must be positive"));
    }
    let mut b = Standalone::new();
    let frame = insert_frame(&mut b, center)?;
    let start = Instant::now();
    let result = apply_turned(
        &mut b,
        &frame,
        &[[0.0, radius], [0.0, -radius]],
        &[([0.0, 0.0], [0.0, radius], [0.0, -radius])],
        None,
    );
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    result?;
    Ok((take_solid(&b)?, duration_ns))
}

fn build_cone(args: &Value) -> Result<(Solid, u64), AdapterError> {
    let origin = array3(args, "origin", Some([0.0, 0.0, 0.0]))?;
    let base = number(args, "base_radius")?;
    let top = number(args, "top_radius")?;
    let height = number(args, "height")?;
    if base < 0.0 || top < 0.0 || base + top <= 0.0 || height <= 0.0 || base == top {
        return Err(AdapterError::invalid("cone radii/height out of range"));
    }
    let mut points = vec![[0.0, 0.0], [base, 0.0], [top, height], [0.0, height]];
    if top == 0.0 {
        points.pop();
    }
    points.push([0.0, 0.0]);
    let mut b = Standalone::new();
    let frame = insert_frame(&mut b, origin)?;
    let start = Instant::now();
    let result = apply_turned(&mut b, &frame, &points, &[], None);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    result?;
    Ok((take_solid(&b)?, duration_ns))
}

fn build_torus(args: &Value) -> Result<(Solid, u64), AdapterError> {
    let center = array3(args, "center", Some([0.0, 0.0, 0.0]))?;
    let major = number(args, "major_radius")?;
    let minor = number(args, "minor_radius")?;
    if minor <= 0.0 || minor >= major {
        return Err(AdapterError::invalid("torus needs 0 < minor < major"));
    }
    let mut b = Standalone::new();
    let frame = insert_frame(&mut b, center)?;
    let start = Instant::now();
    let result = apply_turned(&mut b, &frame, &[], &[], Some(([major, 0.0], minor)));
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    result?;
    Ok((take_solid(&b)?, duration_ns))
}

fn bodies_handle(
    handles: &HandleTable<WorkpieceEntity>,
    id: u64,
) -> Result<&[Solid], AdapterError> {
    match handles.get(id)? {
        WorkpieceEntity::Bodies(bodies) => Ok(bodies),
        WorkpieceEntity::Bytes(_) => {
            Err(AdapterError::invalid(format!("handle {id} is not a body")))
        }
    }
}

fn body_handle(handles: &HandleTable<WorkpieceEntity>, id: u64) -> Result<&Solid, AdapterError> {
    bodies_handle(handles, id)?
        .first()
        .ok_or_else(|| AdapterError::failed("body handle is empty"))
}

fn run_boolean(
    op: &str,
    args: &Value,
    handles: &HandleTable<WorkpieceEntity>,
) -> Result<(Solid, u64), AdapterError> {
    let a = body_handle(handles, handle(args, "a")?)?;
    let b = body_handle(handles, handle(args, "b")?)?;
    let kind = match op {
        "union" => Op::Union,
        "difference" => Op::Cut,
        "intersection" => Op::Intersect,
        other => {
            return Err(AdapterError::unsupported(format!(
                "unknown boolean {other}"
            )));
        }
    };
    let start = Instant::now();
    let result = combine(kind, a, b);
    let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
    let outcome = result.map_err(|err| AdapterError::failed(err.to_string()))?;
    Ok((outcome.solid, duration_ns))
}

fn edge_through(solid: &Solid, through: [f64; 3]) -> Result<String, AdapterError> {
    let target = Point3::new(through[0], through[1], through[2]);
    let mut best: Option<(f64, usize)> = None;
    for (index, edge) in solid.edges.iter().enumerate() {
        let point = edge.point(edge.middle());
        let distance = (point - target).length();
        if best.is_none_or(|(current, _)| distance < current) {
            best = Some((distance, index));
        }
    }
    let Some((distance, index)) = best else {
        return Err(AdapterError::failed("body has no edges"));
    };
    if distance > 1e-4 {
        return Err(AdapterError::failed(format!(
            "no edge through the given point (closest edge is {distance} mm away)"
        )));
    }
    let edge = &solid.edges[index];
    edge.name
        .clone()
        .or_else(|| edge.also.first().cloned())
        .ok_or_else(|| AdapterError::failed("the selected edge has no name"))
}

fn run_blend(
    op: &str,
    args: &Value,
    handles: &HandleTable<WorkpieceEntity>,
) -> Result<(Solid, u64), AdapterError> {
    let solid = body_handle(handles, handle(args, "body")?)?;
    let through = array3(args, "through", None)?;
    let size_key = if op == "fillet" { "radius" } else { "distance" };
    let size = number(args, size_key)?;
    if size <= 0.0 {
        return Err(AdapterError::invalid("blend size must be positive"));
    }
    let edge_name = edge_through(solid, through)?;
    let mut b = Standalone::new();
    write(&mut b.world.topo, solid, "body").map_err(|err| AdapterError::failed(err.to_string()))?;
    let (result, duration_ns) = if op == "fillet" {
        let args = FilletArgs {
            edges: Reference::each([Source::Topology(edge_name)]),
            size: Measure::new(size),
            ..Default::default()
        };
        let step = Fillet {
            id: "fillet".to_string(),
            args,
        };
        let start = Instant::now();
        let result = step.apply(&mut b);
        let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
        (result, duration_ns)
    } else {
        let args = ChamferArgs {
            edges: Reference::each([Source::Topology(edge_name)]),
            distance: Measure::new(size),
            ..Default::default()
        };
        let step = Chamfer {
            id: "chamfer".to_string(),
            args,
        };
        let start = Instant::now();
        let result = step.apply(&mut b);
        let duration_ns = u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX);
        (result, duration_ns)
    };
    result.map_err(|err| AdapterError::failed(format!("{err:#}")))?;
    Ok((take_solid(&b)?, duration_ns))
}

fn main() -> ExitCode {
    match serve(WorkpieceBackend) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("workpiece adapter: {err}");
            ExitCode::FAILURE
        }
    }
}
