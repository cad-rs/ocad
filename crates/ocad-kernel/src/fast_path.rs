//! Runtime switch for the geometric fast-path reductions.
//!
//! Each fast path keeps its reduced implementation in the tree; call sites
//! consult [`skip_fast_path`] to decide whether the general algorithm runs
//! instead. The switch is a process-wide environment setting,
//! `SKIP_FAST_PATH`, read once on first use.
//!
//! During the general-algorithm alignment stage the fast paths are closed
//! by default (an unset or positive `SKIP_FAST_PATH` skips them). Setting
//! `SKIP_FAST_PATH=0`, `false`, `off`, or `none` re-enables them for
//! comparison.

use std::sync::OnceLock;

fn parse_skip(value: Option<&str>) -> bool {
    match value {
        None => true,
        Some(raw) => !matches!(
            raw.trim().to_ascii_lowercase().as_str(),
            "0" | "false" | "no" | "off" | "none"
        ),
    }
}

/// Whether the current process skips every fast-path reduction.
pub fn skip_fast_path() -> bool {
    static SKIP: OnceLock<bool> = OnceLock::new();
    *SKIP.get_or_init(|| parse_skip(std::env::var("SKIP_FAST_PATH").ok().as_deref()))
}

/// Whether a fast-path branch may run in this process: the inverse of
/// [`skip_fast_path`].
pub fn fast_path_enabled() -> bool {
    !skip_fast_path()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unset_and_positive_values_skip_fast_paths() {
        for value in [
            None,
            Some(""),
            Some("1"),
            Some("true"),
            Some("all"),
            Some("yes"),
        ] {
            assert!(parse_skip(value), "{value:?} must skip fast paths");
        }
    }

    #[test]
    fn explicit_false_values_enable_fast_paths() {
        for value in [
            Some("0"),
            Some("false"),
            Some("FALSE"),
            Some("no"),
            Some("off"),
            Some("none"),
            Some(" 0 "),
        ] {
            assert!(!parse_skip(value), "{value:?} must enable fast paths");
        }
    }
}
