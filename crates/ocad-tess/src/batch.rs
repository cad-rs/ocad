//! On-demand, resumable batches of tessellation requests (T-04).
//!
//! A batch only works on the requests the caller feeds it, cache hits cost
//! no tessellation, and [`TessellationBatch::step`] lets the caller drain the
//! queue in bounded slices while sharing a [`CancelToken`] with the run.

use std::sync::Arc;

use ocad_brep::Body;

use crate::cache::{PrototypeId, TessellationCache};
use crate::cancel::CancelToken;
use crate::{BodyMesh, TessError, TessellationParams};

/// One prototype/precision pair to tessellate on demand.
#[derive(Debug, Clone, Copy)]
pub struct TessellationRequest<'a> {
    /// Prototype identifier used as the cache key.
    pub prototype: PrototypeId,
    /// Immutable prototype geometry.
    pub body: &'a Body,
    /// Requested deflection limits.
    pub params: TessellationParams,
}

/// A finished request, sharing the cached mesh handle.
#[derive(Debug, Clone)]
pub struct TessellationResult {
    /// Prototype identifier of the request.
    pub prototype: PrototypeId,
    /// Precision setting of the request.
    pub params: TessellationParams,
    /// Cached mesh handle shared across instances.
    pub mesh: Arc<BodyMesh>,
}

/// A resumable queue of tessellation requests (T-04).
///
/// Requests are processed in submission order. Completed results stay in the
/// cache, so later instances or repeated precision requests are hits.
#[derive(Debug)]
pub struct TessellationBatch<'a> {
    requests: Vec<TessellationRequest<'a>>,
    next: usize,
}

impl<'a> TessellationBatch<'a> {
    /// Builds a batch from requests in processing order.
    pub fn new(requests: impl IntoIterator<Item = TessellationRequest<'a>>) -> Self {
        Self {
            requests: requests.into_iter().collect(),
            next: 0,
        }
    }

    /// Number of requests not processed yet.
    pub fn remaining(&self) -> usize {
        self.requests.len().saturating_sub(self.next)
    }

    /// Whether the batch has no pending requests.
    pub fn is_empty(&self) -> bool {
        self.remaining() == 0
    }

    /// Processes at most `limit` pending requests against `cache`.
    ///
    /// A request that hits the cache costs no tessellation. A cancelled run
    /// returns [`TessError::Canceled`] without consuming the interrupted
    /// request; requests finished before it stay in the cache and leave the
    /// queue. A non-cancel error consumes its failing request and is
    /// returned to the caller.
    pub fn step(
        &mut self,
        cache: &mut TessellationCache,
        limit: usize,
        cancel: &CancelToken,
    ) -> Result<Vec<TessellationResult>, TessError> {
        cancel.check()?;
        let end = self.next.saturating_add(limit).min(self.requests.len());
        let mut results = Vec::with_capacity(end.saturating_sub(self.next));
        while self.next < end {
            cancel.check()?;
            let request = self.requests[self.next];
            match cache.mesh(request.prototype, request.body, &request.params, cancel) {
                Ok(mesh) => {
                    self.next += 1;
                    results.push(TessellationResult {
                        prototype: request.prototype,
                        params: request.params,
                        mesh,
                    });
                }
                Err(TessError::Canceled) => return Err(TessError::Canceled),
                Err(error) => {
                    self.next += 1;
                    return Err(error);
                }
            }
        }
        Ok(results)
    }
}
