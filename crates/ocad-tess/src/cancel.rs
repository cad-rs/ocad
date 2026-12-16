//! Cooperative cancellation for tessellation runs.
//!
//! A token is shared by its clones, so a caller can stop a run from another
//! thread or inspect whether it was stopped. Cancellation never changes an
//! uncancelled run's result: it only returns [`TessError::Canceled`] at the
//! next poll.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use crate::TessError;

/// A shared cancel flag for one tessellation run.
///
/// [`CancelToken::default`] (also [`CancelToken::never`]) is inert: it never
/// cancels and allocates nothing. [`CancelToken::new`] creates an active
/// token; clones share one flag, so cancelling any clone stops every run
/// polling the others.
#[derive(Clone, Debug, Default)]
pub struct CancelToken {
    state: Option<Arc<CancelState>>,
}

#[derive(Debug, Default)]
struct CancelState {
    canceled: AtomicBool,
    #[cfg(test)]
    polls: std::sync::atomic::AtomicU64,
    #[cfg(test)]
    cancel_at: std::sync::atomic::AtomicU64,
}

impl CancelToken {
    /// Creates an active token that has not been cancelled yet.
    pub fn new() -> Self {
        Self {
            state: Some(Arc::new(CancelState::default())),
        }
    }

    /// Creates an inert token that is never cancelled.
    pub const fn never() -> Self {
        Self { state: None }
    }

    /// Marks the run cancelled; every poll from now on returns
    /// [`TessError::Canceled`].
    pub fn cancel(&self) {
        if let Some(state) = &self.state {
            state.canceled.store(true, Ordering::Relaxed);
        }
    }

    /// Whether this token has been cancelled.
    pub fn is_canceled(&self) -> bool {
        self.state
            .as_ref()
            .is_some_and(|state| state.canceled.load(Ordering::Relaxed))
    }

    /// Returns `Err(Canceled)` when the run was cancelled. Called between
    /// bounded work units so a cancelled run stops promptly.
    pub(crate) fn check(&self) -> Result<(), TessError> {
        #[cfg(test)]
        if let Some(state) = &self.state {
            let polls = state.polls.fetch_add(1, Ordering::Relaxed) + 1;
            let at = state.cancel_at.load(Ordering::Relaxed);
            if at != 0 && polls >= at {
                state.canceled.store(true, Ordering::Relaxed);
            }
        }
        if self.is_canceled() {
            Err(TessError::Canceled)
        } else {
            Ok(())
        }
    }

    #[cfg(test)]
    pub(crate) fn cancel_after(&self, polls: u64) {
        if let Some(state) = &self.state {
            state.cancel_at.store(polls, Ordering::Relaxed);
        }
    }

    #[cfg(test)]
    pub(crate) fn poll_count(&self) -> u64 {
        self.state
            .as_ref()
            .map_or(0, |state| state.polls.load(Ordering::Relaxed))
    }
}
