//! Wire types for the JSON-line protocol between the cadperf driver and kernel adapters.
//!
//! One request object per line on stdin, one response object per line on stdout. Handles are
//! positive integers in an adapter-owned table; `prepare` builds inputs without timing and
//! `time` measures one kernel operation repeatedly inside the adapter process.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
use serde_json::Value;

/// Protocol version reported by `hello`.
pub const PROTOCOL_VERSION: u32 = 1;

/// Default minimum measurement time in milliseconds.
pub const DEFAULT_MIN_TIME_MS: u64 = 100;

/// Default upper bound on measured iterations.
pub const DEFAULT_MAX_ITERS: u64 = 10_000;

/// Default number of warm-up invocations.
pub const DEFAULT_WARMUP: u64 = 1;

/// Why an adapter declined a request.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ErrorKind {
    /// The kernel does not offer the requested operation or geometry class.
    Unsupported,
    /// The request is malformed or names a missing handle.
    Invalid,
    /// The kernel accepted the request and could not carry it out.
    Failed,
}

/// A typed refusal.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ProtocolError {
    /// Why the request was declined.
    pub kind: ErrorKind,
    /// The adapter's reason.
    pub reason: String,
}

impl ProtocolError {
    /// Build a refusal of the given kind.
    pub fn new(kind: ErrorKind, reason: impl Into<String>) -> Self {
        Self {
            kind,
            reason: reason.into(),
        }
    }
}

/// One request line.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Request {
    /// Request sequence number echoed in the response.
    pub id: u64,
    /// Method name.
    pub method: String,
    /// Method parameters.
    #[serde(default)]
    pub params: Value,
}

/// One response line.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Response {
    /// Request sequence number.
    pub id: u64,
    /// Successful payload.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ok: Option<Value>,
    /// Typed refusal.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub err: Option<ProtocolError>,
    /// Recovered panic message.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub crash: Option<String>,
}

impl Response {
    /// A successful response.
    pub fn ok(id: u64, value: impl Into<Value>) -> Self {
        Self {
            id,
            ok: Some(value.into()),
            err: None,
            crash: None,
        }
    }

    /// A refused response.
    pub fn err(id: u64, err: ProtocolError) -> Self {
        Self {
            id,
            ok: None,
            err: Some(err),
            crash: None,
        }
    }

    /// A response reporting a caught panic.
    pub fn crash(id: u64, message: impl Into<String>) -> Self {
        Self {
            id,
            ok: None,
            err: None,
            crash: Some(message.into()),
        }
    }
}

/// Capabilities reported by `hello`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Hello {
    /// Kernel name.
    pub name: String,
    /// Kernel version.
    pub version: String,
    /// Protocol version spoken by the adapter.
    pub protocol: u32,
    /// Operations the adapter can build, run and verify.
    pub ops: Vec<String>,
    /// Effective configuration recorded with the run.
    #[serde(default)]
    pub config: Value,
}

/// One untimed build step in a `prepare` request.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct BuildStep {
    /// Optional name the resulting handle is stored under.
    #[serde(rename = "let", default, skip_serializing_if = "Option::is_none")]
    pub let_name: Option<String>,
    /// Operation name.
    pub op: String,
    /// Operation arguments; `"$name"` strings reference earlier named handles.
    #[serde(default)]
    pub args: Value,
}

/// Parameters of `prepare`.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct PrepareParams {
    /// Build steps executed in order.
    #[serde(default)]
    pub script: Vec<BuildStep>,
}

/// Reply to `prepare`.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct PrepareReply {
    /// Named handles produced by the script.
    pub handles: BTreeMap<String, u64>,
}

/// Parameters of `time`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TimeParams {
    /// Operation name.
    pub op: String,
    /// Operation arguments with numeric handles.
    #[serde(default)]
    pub args: Value,
    /// Minimum wall time to keep measuring, in milliseconds.
    #[serde(default = "default_min_time_ms")]
    pub min_time_ms: u64,
    /// Maximum measured iterations.
    #[serde(default = "default_max_iters")]
    pub max_iters: u64,
    /// Warm-up invocations before measurement.
    #[serde(default = "default_warmup")]
    pub warmup: u64,
}

fn default_min_time_ms() -> u64 {
    DEFAULT_MIN_TIME_MS
}

fn default_max_iters() -> u64 {
    DEFAULT_MAX_ITERS
}

fn default_warmup() -> u64 {
    DEFAULT_WARMUP
}

/// Reply to `time`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TimeReply {
    /// Handle of the last result.
    pub result: u64,
    /// Number of measured iterations.
    pub iters: u64,
    /// One measured duration per iteration, in nanoseconds.
    pub durations_ns: Vec<u64>,
    /// Optional pre-copy cost per iteration, in nanoseconds.
    #[serde(default)]
    pub precopy_ns: Vec<u64>,
    /// Adapter metadata.
    #[serde(default)]
    pub meta: Value,
}

/// Parameters of `verify`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct VerifyParams {
    /// Handle to inspect.
    pub handle: u64,
}

/// Measurement and validity results reported by `verify`.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct VerifyMetrics {
    /// Kernel validity check passed.
    pub valid: bool,
    /// Result is closed/solid where applicable.
    pub closed: bool,
    /// Enclosed volume in mm^3.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub volume: Option<f64>,
    /// Surface area in mm^2.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub area: Option<f64>,
    /// Face count.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub faces: Option<usize>,
    /// Edge count.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub edges: Option<usize>,
    /// Vertex count.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vertices: Option<usize>,
    /// Additional kernel-specific measurements.
    #[serde(flatten)]
    pub extra: BTreeMap<String, Value>,
}
