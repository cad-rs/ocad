//! Shared serve loop for cadperf adapter processes.
//!
//! An adapter implements [`Backend`] for its kernel's body type. The SDK owns the JSON-line
//! transport, the handle table, request dispatch, warm-up/measurement loops and panic capture.

use std::collections::BTreeMap;
use std::io::{self, BufRead, Write};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::time::{Duration, Instant};

use cadperf_protocol::{
    BuildStep, ErrorKind, Hello, PrepareParams, PrepareReply, ProtocolError, Request, Response,
    TimeParams, TimeReply, VerifyMetrics, VerifyParams,
};
use serde_json::{Value, json};

/// A typed adapter error.
#[derive(Clone, Debug)]
pub struct AdapterError {
    /// Error category carried on the wire.
    pub kind: ErrorKind,
    /// Human-readable reason.
    pub reason: String,
}

impl AdapterError {
    /// A request for an operation or geometry the kernel does not support.
    pub fn unsupported(reason: impl Into<String>) -> Self {
        Self {
            kind: ErrorKind::Unsupported,
            reason: reason.into(),
        }
    }

    /// A malformed request or missing handle.
    pub fn invalid(reason: impl Into<String>) -> Self {
        Self {
            kind: ErrorKind::Invalid,
            reason: reason.into(),
        }
    }

    /// A kernel call that was accepted and failed.
    pub fn failed(reason: impl Into<String>) -> Self {
        Self {
            kind: ErrorKind::Failed,
            reason: reason.into(),
        }
    }
}

impl From<AdapterError> for ProtocolError {
    fn from(value: AdapterError) -> Self {
        ProtocolError::new(value.kind, value.reason)
    }
}

/// One kernel invocation with the kernel-call duration measured by the adapter.
#[derive(Debug)]
pub struct TimedResult<T> {
    /// Result entity.
    pub value: T,
    /// Duration around the kernel call, in nanoseconds.
    pub duration_ns: u64,
    /// Optional pre-copy duration, in nanoseconds.
    pub precopy_ns: Option<u64>,
}

/// A table of kernel entities addressed by positive integer handles.
#[derive(Debug)]
pub struct HandleTable<T> {
    next: u64,
    items: BTreeMap<u64, T>,
}

impl<T> Default for HandleTable<T> {
    fn default() -> Self {
        Self {
            next: 1,
            items: BTreeMap::new(),
        }
    }
}

impl<T> HandleTable<T> {
    /// An empty table.
    pub fn new() -> Self {
        Self::default()
    }

    /// Store an entity and return its handle.
    pub fn insert(&mut self, value: T) -> u64 {
        let id = self.next;
        self.next += 1;
        self.items.insert(id, value);
        id
    }

    /// Borrow an entity by handle.
    pub fn get(&self, id: u64) -> Result<&T, AdapterError> {
        self.items
            .get(&id)
            .ok_or_else(|| AdapterError::invalid(format!("no handle {id}")))
    }

    /// Remove an entity by handle.
    pub fn remove(&mut self, id: u64) -> bool {
        self.items.remove(&id).is_some()
    }

    /// Drop every entity.
    pub fn clear(&mut self) {
        self.items.clear();
    }
}

/// Kernel-specific behavior behind the protocol.
pub trait Backend {
    /// Entity type stored in the handle table.
    type Entity;

    /// Report kernel name, version, supported operations and configuration.
    fn hello(&self) -> Hello;

    /// Build or load an input without timing.
    fn build(
        &mut self,
        op: &str,
        args: &Value,
        handles: &mut HandleTable<Self::Entity>,
    ) -> Result<Self::Entity, AdapterError>;

    /// Run one timed operation and measure the kernel call itself.
    fn invoke(
        &mut self,
        op: &str,
        args: &Value,
        handles: &mut HandleTable<Self::Entity>,
    ) -> Result<TimedResult<Self::Entity>, AdapterError>;

    /// Measure and validate a result entity.
    fn verify(&mut self, entity: &Self::Entity) -> Result<VerifyMetrics, AdapterError>;
}

/// Serve requests from stdin until `shutdown` or EOF.
pub fn serve<B: Backend>(mut backend: B) -> Result<(), String> {
    let stdin = io::stdin();
    let mut stdout = io::stdout().lock();
    let mut handles: HandleTable<B::Entity> = HandleTable::new();
    let mut names: BTreeMap<String, u64> = BTreeMap::new();

    for line in stdin.lock().lines() {
        let line = line.map_err(|e| format!("read stdin: {e}"))?;
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        let request: Request = match serde_json::from_str(trimmed) {
            Ok(request) => request,
            Err(err) => {
                let response = Response::err(
                    0,
                    ProtocolError::new(ErrorKind::Invalid, format!("bad request JSON: {err}")),
                );
                write_response(&mut stdout, &response)?;
                continue;
            }
        };
        let id = request.id;
        let outcome = catch_unwind(AssertUnwindSafe(|| {
            dispatch(&mut backend, &mut handles, &mut names, &request)
        }));
        let response = match outcome {
            Ok(Ok((value, stop))) => {
                write_response(&mut stdout, &Response::ok(id, value))?;
                if stop {
                    break;
                }
                continue;
            }
            Ok(Err(err)) => Response::err(id, err.into()),
            Err(payload) => Response::crash(id, panic_message(payload)),
        };
        write_response(&mut stdout, &response)?;
    }
    Ok(())
}

fn write_response(stdout: &mut impl Write, response: &Response) -> Result<(), String> {
    let text = serde_json::to_string(response).map_err(|e| format!("encode response: {e}"))?;
    writeln!(stdout, "{text}").map_err(|e| format!("write stdout: {e}"))?;
    stdout.flush().map_err(|e| format!("flush stdout: {e}"))
}

fn panic_message(payload: Box<dyn std::any::Any + Send>) -> String {
    if let Some(message) = payload.downcast_ref::<&str>() {
        (*message).to_string()
    } else if let Some(message) = payload.downcast_ref::<String>() {
        message.clone()
    } else {
        "panic".to_string()
    }
}

fn dispatch<B: Backend>(
    backend: &mut B,
    handles: &mut HandleTable<B::Entity>,
    names: &mut BTreeMap<String, u64>,
    request: &Request,
) -> Result<(Value, bool), AdapterError> {
    let value = match request.method.as_str() {
        "hello" => serde_json::to_value(backend.hello())
            .map_err(|e| AdapterError::failed(format!("encode hello: {e}")))?,
        "prepare" => {
            let params: PrepareParams = serde_json::from_value(request.params.clone())
                .map_err(|e| AdapterError::invalid(format!("prepare params: {e}")))?;
            let reply = prepare(backend, handles, names, params)?;
            serde_json::to_value(reply)
                .map_err(|e| AdapterError::failed(format!("encode prepare: {e}")))?
        }
        "time" => {
            let params: TimeParams = serde_json::from_value(request.params.clone())
                .map_err(|e| AdapterError::invalid(format!("time params: {e}")))?;
            let reply = time(backend, handles, params)?;
            serde_json::to_value(reply)
                .map_err(|e| AdapterError::failed(format!("encode time: {e}")))?
        }
        "verify" => {
            let params: VerifyParams = serde_json::from_value(request.params.clone())
                .map_err(|e| AdapterError::invalid(format!("verify params: {e}")))?;
            let entity = handles.get(params.handle)?;
            let metrics = backend.verify(entity)?;
            serde_json::to_value(metrics)
                .map_err(|e| AdapterError::failed(format!("encode verify: {e}")))?
        }
        "release" => {
            let handle = request
                .params
                .get("handle")
                .and_then(Value::as_u64)
                .ok_or_else(|| AdapterError::invalid("release needs a numeric handle"))?;
            handles.remove(handle);
            json!({})
        }
        "reset" => {
            handles.clear();
            names.clear();
            json!({})
        }
        "shutdown" => return Ok((json!({}), true)),
        other => {
            return Err(AdapterError::unsupported(format!("unknown method {other}")));
        }
    };
    Ok((value, false))
}

fn prepare<B: Backend>(
    backend: &mut B,
    handles: &mut HandleTable<B::Entity>,
    names: &mut BTreeMap<String, u64>,
    params: PrepareParams,
) -> Result<PrepareReply, AdapterError> {
    let mut reply = PrepareReply::default();
    for BuildStep { let_name, op, args } in params.script {
        let args = resolve_args(&args, names)?;
        let entity = backend.build(&op, &args, handles)?;
        let handle = handles.insert(entity);
        if let Some(name) = let_name {
            names.insert(name.clone(), handle);
            reply.handles.insert(name, handle);
        }
    }
    Ok(reply)
}

fn time<B: Backend>(
    backend: &mut B,
    handles: &mut HandleTable<B::Entity>,
    params: TimeParams,
) -> Result<TimeReply, AdapterError> {
    let TimeParams {
        op,
        args,
        min_time_ms,
        max_iters,
        warmup,
    } = params;
    if max_iters == 0 {
        return Err(AdapterError::invalid("max_iters must be positive"));
    }
    for _ in 0..warmup {
        let _ = backend.invoke(&op, &args, handles)?;
    }
    let mut durations_ns = Vec::new();
    let mut precopy_ns = Vec::new();
    let mut last: Option<B::Entity> = None;
    let target = Duration::from_millis(min_time_ms);
    let start = Instant::now();
    let mut measured = 0u64;
    while measured < max_iters {
        let timed = backend.invoke(&op, &args, handles)?;
        durations_ns.push(timed.duration_ns);
        if let Some(precopy) = timed.precopy_ns {
            precopy_ns.push(precopy);
        }
        last = Some(timed.value);
        measured += 1;
        if min_time_ms == 0 || (measured >= 1 && start.elapsed() >= target) {
            break;
        }
    }
    let result =
        handles.insert(last.ok_or_else(|| AdapterError::failed("time loop produced no result"))?);
    Ok(TimeReply {
        result,
        iters: measured,
        durations_ns,
        precopy_ns,
        meta: json!({}),
    })
}

fn resolve_args(value: &Value, names: &BTreeMap<String, u64>) -> Result<Value, AdapterError> {
    Ok(match value {
        Value::String(text) if text.starts_with('$') => {
            let name = &text[1..];
            let handle = names
                .get(name)
                .ok_or_else(|| AdapterError::invalid(format!("unknown handle name ${name}")))?;
            Value::from(*handle)
        }
        Value::Array(items) => Value::Array(
            items
                .iter()
                .map(|item| resolve_args(item, names))
                .collect::<Result<Vec<_>, _>>()?,
        ),
        Value::Object(map) => {
            let mut out = serde_json::Map::new();
            for (key, item) in map {
                out.insert(key.clone(), resolve_args(item, names)?);
            }
            Value::Object(out)
        }
        other => other.clone(),
    })
}
