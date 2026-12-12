//! Channel-gated diagnostic tracing for bring-up and tests.
//!
//! Channels are enabled with the `OCAD_TRACE` environment variable
//! (comma-separated names; `all` enables every channel). Output goes to
//! stderr. The [`trace!`] and [`trace_dump!`] macros check the gate before
//! formatting anything, so instrumented call sites cost nothing in normal
//! runs — no compile-time feature flag, no dead-string buildup.

use std::collections::HashSet;
use std::sync::OnceLock;

fn channels() -> &'static Option<HashSet<String>> {
    static CHANNELS: OnceLock<Option<HashSet<String>>> = OnceLock::new();
    CHANNELS.get_or_init(|| {
        let spec = std::env::var("OCAD_TRACE").ok()?;
        let names: HashSet<String> = spec
            .split(',')
            .map(str::trim)
            .filter(|name| !name.is_empty())
            .map(String::from)
            .collect();
        Some(names)
    })
}

/// Whether one trace channel is enabled.
pub fn channel_enabled(channel: &str) -> bool {
    match channels() {
        Some(names) => names.contains("all") || names.contains(channel),
        None => false,
    }
}

/// Emits one formatted line to stderr when the channel is enabled. The
/// arguments are formatted only when the channel is on.
///
/// ```ignore
/// crate::trace!("regions", "face {face:?}: {} pieces", pieces.len());
/// ```
#[macro_export]
macro_rules! trace {
    ($channel:literal, $($arg:tt)*) => {
        if $crate::trace::channel_enabled($channel) {
            eprintln!($($arg)*);
        }
    };
}

/// Emits a titled multi-line dump to stderr when the channel is enabled.
/// The body expression is evaluated only when the channel is on.
///
/// ```ignore
/// crate::trace_dump!("sections", "stage-1 sections", debug_sections(...));
/// ```
#[macro_export]
macro_rules! trace_dump {
    ($channel:literal, $title:literal, $body:expr) => {
        if $crate::trace::channel_enabled($channel) {
            eprintln!("--- {} ---\n{}", $title, $body);
        }
    };
}
