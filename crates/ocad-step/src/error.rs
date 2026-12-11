//! Typed STEP errors (K-08): lexer and parser failures, with byte offsets.
//!
//! Every failure path returns this enum; no public API panics (5.4).

use thiserror::Error;

/// A STEP lexing or parsing failure.
#[derive(Debug, Clone, PartialEq, Eq, Error)]
pub enum StepError {
    /// A byte the grammar does not allow at this position.
    #[error("unexpected byte 0x{0:02x} at offset {1}")]
    UnexpectedByte(u8, u64),
    /// A string literal reached end of input while still open.
    #[error("unterminated string at offset {0}")]
    UnterminatedString(u64),
    /// A string escape sequence is malformed or unsupported.
    #[error("invalid escape sequence at offset {0}")]
    InvalidEscape(u64),
    /// A numeric literal could not be parsed.
    #[error("bad number near offset {0}")]
    BadNumber(u64),
    /// End of input where more tokens were required.
    #[error("unexpected end of input at offset {0}")]
    UnexpectedEnd(u64),
    /// A token the current grammar state does not allow.
    #[error("unexpected token at offset {0}: {1}")]
    UnexpectedToken(u64, &'static str),
    /// An entity reference `#0` or invalid id.
    #[error("bad entity reference at offset {0}")]
    BadEntityReference(u64),
    /// Bytes after the closing `END-ISO-10303-21;`.
    #[error("trailing content after end of file marker at offset {0}")]
    TrailingContent(u64),
}
