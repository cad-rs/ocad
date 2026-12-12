//! The ocad-draw wire protocol (ported from rcad-draw's proven frame codec,
//! which runs OCCT's own Tcl corpus unchanged).
//!
//! The Tcl side (`prelude.rs`) owns the only serializer; this module is its
//! exact inverse. Frames are line oriented because DRAW arguments are arbitrary
//! Tcl strings (paths, messages, dump text) that may contain newlines, braces,
//! non-ASCII and NUL-adjacent bytes:
//!
//! ```text
//! request :  "C" <argc NL>  then <argc> lines, each one escaped argument
//! reply   :  "R" <status NL> then two lines: escaped result, escaped output
//! ```
//!
//! Escaping is the whole of `escape()`/`unescape()`: backslash, LF and CR are
//! the only bytes that cannot appear literally inside a frame line. Everything
//! else (including UTF-8 continuation bytes) passes through unchanged, so the
//! peer's UTF-8 text survives byte for byte.

/// Encodes one frame payload line (OCCT Draw::Atof-style raw text in, escaped
/// text out). Kept as a byte-level map so a literal backslash can never be
/// double-escaped by a second pass.
pub fn escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 8);
    for c in s.chars() {
        match c {
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            _ => out.push(c),
        }
    }
    out
}

/// Decodes one frame payload line. Unknown escapes are a protocol error rather
/// than a silent passthrough: a silently dropped backslash would corrupt every
/// later argument without any visible symptom.
pub fn unescape(s: &str) -> Result<String, String> {
    let mut out = String::with_capacity(s.len());
    let mut it = s.chars();
    while let Some(c) = it.next() {
        if c != '\\' {
            out.push(c);
            continue;
        }
        match it.next() {
            Some('\\') => out.push('\\'),
            Some('n') => out.push('\n'),
            Some('r') => out.push('\r'),
            Some(other) => return Err(format!("bad escape \\{other} in frame payload")),
            None => return Err("trailing backslash in frame payload".to_string()),
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round_trip_covers_the_reserved_bytes() {
        for s in [
            "",
            "plain",
            "a b\tc",
            "\\",
            "a\\b",
            "\n",
            "a\nb\r\nc",
            "C:\\path\\to\\file",
            "é中",
            "-1.5e-3",
        ] {
            assert_eq!(unescape(&escape(s)).unwrap(), s);
        }
    }

    #[test]
    fn unknown_escape_is_rejected() {
        assert!(unescape(r"\q").is_err());
        assert!(unescape("\\").is_err());
    }
}
