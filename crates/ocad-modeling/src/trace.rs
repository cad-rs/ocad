//! Channel-gated diagnostic tracing for bring-up and tests.
//!
//! The kernel stays pure (chapter 6, rule 4: no I/O, no environment reads),
//! so this module holds only a sink pointer: the top layer installs a
//! [`TraceSink`] once at startup (the DRAW layer reads `OCAD_TRACE` and
//! writes to stderr there), and instrumented call sites emit through it.
//! With no sink installed every call is a cheap no-op — no compile-time
//! feature flag, no dead-string buildup.
//!
//! ```ignore
//! crate::trace!("regions", "face {face:?}: {} pieces", pieces.len());
//! ```

use std::fmt;
use std::sync::OnceLock;

/// The diagnostic sink the top layer installs: a channel gate and a writer.
///
/// `enabled` is consulted before any formatting happens, so a disabled
/// channel costs nothing beyond the check; `write` receives the already
/// formatted line.
pub struct TraceSink {
    /// Whether one trace channel is enabled.
    pub enabled: fn(&str) -> bool,
    /// Writes one formatted line for an enabled channel.
    pub write: fn(&str, &str),
}

static SINK: OnceLock<TraceSink> = OnceLock::new();

/// Installs the diagnostic sink. The first installation wins; later calls
/// report `false` and change nothing.
pub fn set_sink(sink: TraceSink) -> bool {
    SINK.set(sink).is_ok()
}

/// Whether one trace channel is enabled (no sink installed: `false`).
pub fn channel_enabled(channel: &str) -> bool {
    match SINK.get() {
        Some(sink) => (sink.enabled)(channel),
        None => test_fallback_enabled(channel),
    }
}

/// Emits one formatted line to the sink when the channel is enabled
/// (macro-internal; call the [`trace!`]/[`trace_dump!`][`crate::trace_dump`]
/// macros instead).
pub fn emit(channel: &str, args: fmt::Arguments) {
    if channel_enabled(channel) {
        if let Some(sink) = SINK.get() {
            (sink.write)(channel, &fmt::format(args));
        } else {
            test_fallback_write(channel, &fmt::format(args));
        }
    }
}

/// Under `cargo test` the crate keeps the historical environment-gated
/// stderr behavior so probe channels still work from test code; the
/// published library path never reaches this (a sink is installed by the
/// top layer, and without one `channel_enabled` already returned `false`
/// above).
#[cfg(test)]
fn test_fallback_enabled(channel: &str) -> bool {
    static CHANNELS: OnceLock<Option<std::collections::HashSet<String>>> = OnceLock::new();
    let names = CHANNELS.get_or_init(|| {
        std::env::var("OCAD_TRACE").ok().map(|spec| {
            spec.split(',')
                .map(str::trim)
                .filter(|name| !name.is_empty())
                .map(String::from)
                .collect()
        })
    });
    names
        .as_ref()
        .is_some_and(|names| names.contains("all") || names.contains(channel))
}

#[cfg(test)]
fn test_fallback_write(_channel: &str, line: &str) {
    eprintln!("{line}");
}

#[cfg(not(test))]
fn test_fallback_enabled(_channel: &str) -> bool {
    false
}

#[cfg(not(test))]
fn test_fallback_write(_channel: &str, _line: &str) {}

/// Emits one formatted line when the channel is enabled. The arguments are
/// formatted only when the channel is on.
#[macro_export]
macro_rules! trace {
    ($channel:literal, $($arg:tt)*) => {
        if $crate::trace::channel_enabled($channel) {
            $crate::trace::emit($channel, format_args!($($arg)*));
        }
    };
}

/// Emits a titled multi-line dump when the channel is enabled. The body
/// expression is evaluated only when the channel is on.
#[macro_export]
macro_rules! trace_dump {
    ($channel:literal, $title:literal, $body:expr) => {
        if $crate::trace::channel_enabled($channel) {
            $crate::trace::emit($channel, format_args!("--- {} ---\n{}", $title, $body));
        }
    };
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use std::sync::Mutex;

    fn written() -> &'static Mutex<Vec<String>> {
        static WRITTEN: OnceLock<Mutex<Vec<String>>> = OnceLock::new();
        WRITTEN.get_or_init(|| Mutex::new(Vec::new()))
    }

    #[test]
    fn set_sink_gates_and_writes() {
        // The first installation wins for the whole test binary; peers that
        // run after an install just observe its gate.
        let installed = SINK
            .set(TraceSink {
                enabled: |channel| channel == "regions",
                write: |_channel, line| written().lock().unwrap().push(line.into()),
            })
            .is_ok();
        assert!(installed);
        assert!(channel_enabled("regions"));
        assert!(!channel_enabled("sections"));
        trace!("regions", "face {}: {} pieces", "f0", 3);
        trace!("sections", "hidden");
        assert_eq!(*written().lock().unwrap(), vec!["face f0: 3 pieces"]);
    }
}
