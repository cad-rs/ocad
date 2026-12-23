//! Incremental Part 21 lexer (TS-24 layer 1).
//!
//! The caller feeds byte chunks ([`Lexer::feed`]) and receives every token
//! they complete. A token that would span a chunk boundary is lexed with
//! backtracking: on "need more input" the lexer rewinds to the token start
//! and retries after the next feed. Re-scanning cost is bounded by the token
//! size; a stateful string scanner can replace this at F-03 if profiling
//! ever demands it. Consumed bytes are drained so memory stays bounded.

use crate::error::StepError;

/// A lexical token of the ISO 10303-21 exchange structure.
#[derive(Debug, Clone, PartialEq)]
pub enum Token {
    /// `#123` — entity instance reference.
    EntityId(u64),
    /// A keyword, lowercased (keywords are case-insensitive), interned to
    /// a leaked static string: the vocabulary is bounded, so tokens never
    /// allocate after the first occurrence of a spelling.
    Keyword(&'static str),
    /// An integer literal.
    Int(i64),
    /// A real literal (decoded with `str::parse`, deterministic).
    Real(f64),
    /// A string literal with escapes decoded.
    Str(String),
    /// An enumeration without the dots, lowercased (`.T.` -> `t`),
    /// interned like keywords.
    Enumeration(&'static str),
    /// A binary literal's inner hex text.
    Binary(String),
    /// `=` between `#id` and the keyword.
    Assign,
    /// `(`.
    ListOpen,
    /// `)`.
    ListClose,
    /// `,`.
    Comma,
    /// `;`.
    StatementEnd,
    /// `*`.
    Asterisk,
    /// `$`.
    Dollar,
}

/// Incremental lexer over fed byte chunks.
#[derive(Debug, Default)]
pub struct Lexer {
    buf: Vec<u8>,
    pos: usize,
    eof: bool,
    base: u64,
}

/// Interns a lowercased keyword or enumeration spelling to a leaked static
/// string. Lookups hash the lowered bytes directly, avoiding UTF-8 validation
/// on every repeated spelling; the vocabulary is bounded, so tokens stop
/// allocating after the first occurrence.
pub(crate) fn intern_lowercase_bytes(bytes: &[u8]) -> &'static str {
    use std::collections::HashMap;
    use std::sync::{OnceLock, RwLock};
    static TABLE: OnceLock<RwLock<HashMap<Vec<u8>, &'static str>>> = OnceLock::new();
    let table = TABLE.get_or_init(|| RwLock::new(HashMap::new()));
    {
        let guard = match table.read() {
            Ok(guard) => guard,
            Err(poisoned) => poisoned.into_inner(),
        };
        if let Some(interned) = guard.get(bytes).copied() {
            return interned;
        }
    }
    let mut guard = match table.write() {
        Ok(guard) => guard,
        Err(poisoned) => poisoned.into_inner(),
    };
    if let Some(interned) = guard.get(bytes).copied() {
        return interned;
    }
    let leaked: &'static str = match std::str::from_utf8(bytes) {
        Ok(text) => Box::leak(text.to_owned().into_boxed_str()),
        Err(_) => Box::leak(String::from_utf8_lossy(bytes).into_owned().into_boxed_str()),
    };
    guard.insert(leaked.as_bytes().to_vec(), leaked);
    leaked
}

/// Lowercases and interns an ASCII keyword token without a heap allocation
/// for the common short spellings.
fn intern_ascii_keyword(bytes: &[u8]) -> &'static str {
    let mut stack = [0u8; 64];
    if bytes.len() <= stack.len() {
        for (slot, byte) in stack.iter_mut().zip(bytes) {
            *slot = byte.to_ascii_lowercase();
        }
        return intern_lowercase_bytes(&stack[..bytes.len()]);
    }
    let lowered: Vec<u8> = bytes.iter().map(u8::to_ascii_lowercase).collect();
    intern_lowercase_bytes(&lowered)
}

impl Lexer {
    /// An empty lexer.
    pub fn new() -> Self {
        Self::default()
    }

    /// Absolute byte offset of the current read position (for diagnostics).
    pub fn offset(&self) -> u64 {
        self.base + self.pos as u64
    }

    /// Feeds a chunk and returns every token completed by it.
    pub fn feed(&mut self, chunk: &[u8]) -> Result<Vec<Token>, StepError> {
        self.buf.extend_from_slice(chunk);
        let mut out = Vec::with_capacity(chunk.len() / 3);
        while let Some(token) = self.lex_one()? {
            out.push(token);
        }
        self.compact();
        Ok(out)
    }

    /// Marks end of input and flushes the remaining tokens.
    pub fn finish(&mut self) -> Result<Vec<Token>, StepError> {
        self.eof = true;
        let mut out = Vec::new();
        while let Some(token) = self.lex_one()? {
            out.push(token);
        }
        self.skip_space();
        if self.pos < self.buf.len() {
            return Err(StepError::UnexpectedByte(self.buf[self.pos], self.offset()));
        }
        self.compact();
        Ok(out)
    }

    /// Drops consumed bytes so the buffer stays bounded on large files.
    fn compact(&mut self) {
        if self.pos > 0 {
            self.buf.drain(..self.pos);
            self.base += self.pos as u64;
            self.pos = 0;
        }
    }

    fn skip_space(&mut self) {
        while self.pos < self.buf.len() {
            match self.buf[self.pos] {
                b' ' | b'\t' | b'\r' | b'\n' | b'\0' => self.pos += 1,
                _ => return,
            }
        }
    }

    /// Lexes one token, or `None` when the buffer ends inside a token and
    /// more input is needed (end of input turns that into an error instead).
    fn lex_one(&mut self) -> Result<Option<Token>, StepError> {
        loop {
            self.skip_space();
            if self.pos >= self.buf.len() {
                return Ok(None);
            }
            let b = self.buf[self.pos];
            match b {
                b'#' => return self.lex_entity_id(),
                b'=' => {
                    self.pos += 1;
                    return Ok(Some(Token::Assign));
                }
                b'(' => {
                    self.pos += 1;
                    return Ok(Some(Token::ListOpen));
                }
                b')' => {
                    self.pos += 1;
                    return Ok(Some(Token::ListClose));
                }
                b',' => {
                    self.pos += 1;
                    return Ok(Some(Token::Comma));
                }
                b';' => {
                    self.pos += 1;
                    return Ok(Some(Token::StatementEnd));
                }
                b'*' => {
                    self.pos += 1;
                    return Ok(Some(Token::Asterisk));
                }
                b'$' => {
                    self.pos += 1;
                    return Ok(Some(Token::Dollar));
                }
                b'\'' => return self.lex_string(),
                b'"' => return self.lex_binary(),
                b'.' => return self.lex_enumeration(),
                b'+' | b'-' | b'0'..=b'9' => return self.lex_number(),
                b'a'..=b'z' | b'A'..=b'Z' | b'_' => return self.lex_keyword(),
                b'/' => {
                    if self.buf[self.pos..].len() < 2 {
                        // The `/*` marker itself may still arrive.
                        return if self.eof {
                            Err(StepError::UnexpectedByte(b'/', self.offset()))
                        } else {
                            Ok(None)
                        };
                    }
                    if !self.starts_with(b"/*") {
                        return Err(StepError::UnexpectedByte(b'/', self.offset()));
                    }
                    match find_subslice(&self.buf[self.pos + 2..], b"*/") {
                        Some(at) => self.pos += 2 + at + 2,
                        None => {
                            return if self.eof {
                                Err(StepError::UnexpectedByte(b'/', self.offset()))
                            } else {
                                Ok(None)
                            };
                        }
                    }
                }
                _ => return Err(StepError::UnexpectedByte(b, self.offset())),
            }
        }
    }

    fn starts_with(&self, needle: &[u8]) -> bool {
        self.buf[self.pos..].starts_with(needle)
    }

    /// `true` when `at` hits the buffer end while more input may still come.
    fn need_more(&self, at: usize) -> bool {
        at >= self.buf.len() && !self.eof
    }

    fn lex_entity_id(&mut self) -> Result<Option<Token>, StepError> {
        let start = self.pos + 1;
        let mut end = start;
        while end < self.buf.len() && self.buf[end].is_ascii_digit() {
            end += 1;
        }
        if end == start {
            // A lone '#' may still become a valid id after the next feed.
            return if self.eof {
                Err(StepError::BadEntityReference(self.offset()))
            } else {
                Ok(None)
            };
        }
        if self.need_more(end) {
            return Ok(None);
        }
        let mut id = 0u64;
        for &byte in &self.buf[start..end] {
            let digit = u64::from(byte - b'0');
            id = id
                .checked_mul(10)
                .and_then(|value| value.checked_add(digit))
                .ok_or(StepError::BadEntityReference(self.offset()))?;
        }
        self.pos = end;
        Ok(Some(Token::EntityId(id)))
    }

    fn lex_number(&mut self) -> Result<Option<Token>, StepError> {
        let start = self.pos;
        let mut end = start;
        if self.buf[end] == b'+' || self.buf[end] == b'-' {
            end += 1;
        }
        let digits_start = end;
        while end < self.buf.len() && self.buf[end].is_ascii_digit() {
            end += 1;
        }
        if end >= self.buf.len() && !self.eof {
            return Ok(None);
        }
        if digits_start == end {
            return Err(StepError::BadNumber(self.offset()));
        }
        let mut is_real = false;
        if end < self.buf.len() && self.buf[end] == b'.' {
            is_real = true;
            end += 1;
            while end < self.buf.len() && self.buf[end].is_ascii_digit() {
                end += 1;
            }
            if end >= self.buf.len() && !self.eof {
                return Ok(None);
            }
        }
        if end < self.buf.len() && (self.buf[end] == b'E' || self.buf[end] == b'e') {
            is_real = true;
            end += 1;
            if end < self.buf.len() && (self.buf[end] == b'+' || self.buf[end] == b'-') {
                end += 1;
            }
            let exp_start = end;
            while end < self.buf.len() && self.buf[end].is_ascii_digit() {
                end += 1;
            }
            if exp_start == end {
                return if self.need_more(end) {
                    Ok(None)
                } else {
                    Err(StepError::BadNumber(self.offset()))
                };
            }
            // More exponent digits may still arrive; committing here would
            // split a number like `0.E+000` into Real + Int at the boundary.
            if end >= self.buf.len() && !self.eof {
                return Ok(None);
            }
        }
        let text = std::str::from_utf8(&self.buf[start..end])
            .map_err(|_| StepError::BadNumber(self.offset()))?;
        let token = if is_real {
            let value = text
                .parse::<f64>()
                .map_err(|_| StepError::BadNumber(self.offset()))?;
            Token::Real(value)
        } else {
            let value = text
                .parse::<i64>()
                .map_err(|_| StepError::BadNumber(self.offset()))?;
            Token::Int(value)
        };
        self.pos = end;
        Ok(Some(token))
    }

    fn lex_keyword(&mut self) -> Result<Option<Token>, StepError> {
        let start = self.pos;
        let mut end = start;
        while end < self.buf.len()
            && (self.buf[end].is_ascii_alphanumeric()
                || self.buf[end] == b'_'
                || self.buf[end] == b'-')
        {
            end += 1;
        }
        if self.need_more(end) {
            return Ok(None);
        }
        let token = intern_ascii_keyword(&self.buf[start..end]);
        self.pos = end;
        Ok(Some(Token::Keyword(token)))
    }

    fn lex_enumeration(&mut self) -> Result<Option<Token>, StepError> {
        let start = self.pos + 1;
        let mut end = start;
        while end < self.buf.len()
            && (self.buf[end].is_ascii_alphanumeric() || self.buf[end] == b'_')
        {
            end += 1;
        }
        if self.need_more(end) {
            return Ok(None);
        }
        if end >= self.buf.len() || self.buf[end] != b'.' {
            return Err(StepError::UnexpectedByte(
                self.buf[end.min(self.buf.len() - 1)],
                self.offset(),
            ));
        }
        let token = intern_ascii_keyword(&self.buf[start..end]);
        self.pos = end + 1;
        Ok(Some(Token::Enumeration(token)))
    }

    fn lex_binary(&mut self) -> Result<Option<Token>, StepError> {
        let start = self.pos + 1;
        let mut end = start;
        while end < self.buf.len() && self.buf[end] != b'"' {
            end += 1;
        }
        if self.need_more(end) {
            return Ok(None);
        }
        if end >= self.buf.len() {
            return Err(StepError::UnterminatedString(self.offset()));
        }
        let text = std::str::from_utf8(&self.buf[start..end])
            .map_err(|_| StepError::UnexpectedByte(b'"', self.offset()))?;
        self.pos = end + 1;
        Ok(Some(Token::Binary(text.to_string())))
    }

    /// Scans a string literal with all escape forms. On any truncated read it
    /// rewinds to the opening quote and reports "need more input"; at end of
    /// input the rewind precedes the error so offsets stay diagnostic.
    fn lex_string(&mut self) -> Result<Option<Token>, StepError> {
        let entry = self.pos;
        let error_at = |lexer: &Lexer| StepError::UnterminatedString(lexer.base + entry as u64);
        let start = entry + 1;
        let mut scan = start;
        while scan < self.buf.len() {
            match self.buf[scan] {
                b'\\' => break,
                b'\'' => {
                    if self.need_more(scan + 1) {
                        self.pos = entry;
                        return Ok(None);
                    }
                    if scan + 1 < self.buf.len() && self.buf[scan + 1] == b'\'' {
                        break;
                    }
                    let mut next = scan + 1;
                    while next < self.buf.len()
                        && matches!(self.buf[next], b' ' | b'\t' | b'\r' | b'\n')
                    {
                        next += 1;
                    }
                    if next >= self.buf.len() || self.buf[next] == b')' || self.buf[next] == b',' {
                        let bytes = &self.buf[start..scan];
                        let text = match std::str::from_utf8(bytes) {
                            Ok(text) => text.to_owned(),
                            Err(_) => String::from_utf8_lossy(bytes).into_owned(),
                        };
                        self.pos = scan + 1;
                        return Ok(Some(Token::Str(text)));
                    }
                    break;
                }
                _ => scan += 1,
            }
        }
        if scan >= self.buf.len() {
            self.pos = entry;
            return if self.eof {
                Err(error_at(self))
            } else {
                Ok(None)
            };
        }
        self.pos += 1; // opening quote
        let mut out: Vec<u8> = Vec::new();
        let mut code_page = 0u8;
        loop {
            if self.need_more(self.pos) {
                self.pos = entry;
                return Ok(None);
            }
            if self.pos >= self.buf.len() {
                self.pos = entry;
                return Err(error_at(self));
            }
            let b = self.buf[self.pos];
            match b {
                b'\'' => {
                    // Close rule: the string ends here when the blanks after
                    // this apostrophe
                    // are followed by `)` or `,` (or input ends); a doubled
                    // apostrophe is one content quote; anything else is an
                    // undoubled content apostrophe (files carry those inside
                    // names).
                    if self.need_more(self.pos + 1) {
                        self.pos = entry;
                        return Ok(None);
                    }
                    if self.pos + 1 < self.buf.len() && self.buf[self.pos + 1] == b'\'' {
                        out.push(b'\'');
                        self.pos += 2;
                        continue;
                    }
                    let mut j = self.pos + 1;
                    while j < self.buf.len() && matches!(self.buf[j], b' ' | b'\t' | b'\r' | b'\n')
                    {
                        j += 1;
                    }
                    if j >= self.buf.len() || self.buf[j] == b')' || self.buf[j] == b',' {
                        self.pos += 1;
                        return Ok(Some(Token::Str(String::from_utf8_lossy(&out).into_owned())));
                    }
                    out.push(b'\'');
                    self.pos += 1;
                }
                b'\\' => {
                    // Escape dispatch. Every branch either rewinds to `entry`
                    // and returns "need more input" on truncation, or falls
                    // back to keeping the backslash as literal data when the
                    // form is unknown or malformed: a bad escape never fails
                    // a file.
                    self.pos += 1;
                    if self.need_more(self.pos) {
                        self.pos = entry;
                        return Ok(None);
                    }
                    if self.pos >= self.buf.len() {
                        self.pos = entry;
                        return Err(error_at(self));
                    }
                    let letter = self.buf[self.pos];
                    // \ \ (doubled backslash): one literal backslash.
                    if letter == b'\\' {
                        out.push(b'\\');
                        self.pos += 1;
                        continue;
                    }
                    // Simple one-letter escapes \A\ \B\ \T\ \N\ \F\ \R\ \E\.
                    let simple_byte = match letter {
                        b'A' => Some(0x07),
                        b'B' => Some(0x08),
                        b'T' => Some(b'\t'),
                        b'N' => Some(b'\n'),
                        b'F' => Some(0x0c),
                        b'R' => Some(b'\r'),
                        b'E' => Some(0x1b),
                        _ => None,
                    };
                    if let Some(byte) = simple_byte {
                        if !self.need_more(self.pos + 1)
                            && self.pos + 1 < self.buf.len()
                            && self.buf[self.pos + 1] == b'\\'
                        {
                            out.push(byte);
                            self.pos += 2;
                            continue;
                        }
                        if self.need_more(self.pos + 1) {
                            self.pos = entry;
                            return Ok(None);
                        }
                        // Malformed (no closing slash): literal fallback.
                        out.push(b'\\');
                        continue;
                    }
                    if letter == b'S' {
                        // \S\<char>: set the high bit and decode through the
                        // code page selected by the preceding \P\ directive.
                        if self.need_more(self.pos + 2) {
                            self.pos = entry;
                            return Ok(None);
                        }
                        if self.pos + 2 < self.buf.len() && self.buf[self.pos + 1] == b'\\' {
                            let payload = self.buf[self.pos + 2];
                            if (b' '..=b'~').contains(&payload) {
                                push_code_page_byte(code_page, payload | 0x80, &mut out);
                                self.pos += 3;
                                continue;
                            }
                        }
                        out.push(b'\\');
                        continue;
                    }
                    if letter == b'P' {
                        // \P<page>\ selects the ISO 8859-1..9 page for later
                        // \S\ directives in this string; invalid page letters
                        // leave the current page unchanged.
                        if self.need_more(self.pos + 2) {
                            self.pos = entry;
                            return Ok(None);
                        }
                        if self.pos + 2 < self.buf.len() && self.buf[self.pos + 2] == b'\\' {
                            let page = self.buf[self.pos + 1].to_ascii_uppercase();
                            if (b'A'..=b'I').contains(&page) {
                                code_page = page - b'A';
                            }
                            self.pos += 3;
                            continue;
                        }
                        out.push(b'\\');
                        continue;
                    }
                    if letter == b'X' {
                        if self.need_more(self.pos + 1) {
                            self.pos = entry;
                            return Ok(None);
                        }
                        if self.pos + 1 >= self.buf.len() {
                            self.pos = entry;
                            return Err(error_at(self));
                        }
                        match self.buf[self.pos + 1] {
                            // \X\hh: two hex digits (one byte, U+00FF range).
                            b'\\' => {
                                if self.need_more(self.pos + 3) {
                                    self.pos = entry;
                                    return Ok(None);
                                }
                                let (Some(hi), Some(lo)) = (
                                    hex_digit(self.buf.get(self.pos + 2).copied().unwrap_or(b' ')),
                                    hex_digit(self.buf.get(self.pos + 3).copied().unwrap_or(b' ')),
                                ) else {
                                    out.push(b'\\');
                                    continue;
                                };
                                push_char(&mut out, u32::from(hi << 4 | lo));
                                self.pos += 4;
                                continue;
                            }
                            // \X2\...\X0\ and \X4\...\X0\ open a UTF-16 or
                            // UTF-32 hex segment. A stray \X0\ without an
                            // open segment is consumed silently.
                            b'0' => {
                                self.pos += 3;
                                continue;
                            }
                            kind @ (b'2' | b'4') => {
                                if self.need_more(self.pos + 2) {
                                    self.pos = entry;
                                    return Ok(None);
                                }
                                if self.pos + 2 >= self.buf.len() || self.buf[self.pos + 2] != b'\\'
                                {
                                    out.push(b'\\');
                                    continue;
                                }
                                if self.need_more(self.pos + 3) {
                                    self.pos = entry;
                                    return Ok(None);
                                }
                                if self.pos + 3 >= self.buf.len() {
                                    self.pos = entry;
                                    return Err(error_at(self));
                                }
                                // Skip past the directive itself: the
                                // segment scan starts at the hex content.
                                self.pos += 3;
                                if !self.hex_segment(entry, &mut out, kind == b'2')? {
                                    return Ok(None);
                                }
                                continue;
                            }
                            _ => {
                                out.push(b'\\');
                                continue;
                            }
                        }
                    }
                    // Unknown directive letter: keep the backslash literally;
                    // the next character is reprocessed as ordinary data.
                    out.push(b'\\');
                    continue;
                }
                _ => {
                    out.push(b);
                    self.pos += 1;
                }
            }
        }
    }

    /// Scans a `\X2\/\X4\ ... \X0\` segment of hexadecimal code units:
    /// UTF-16BE groups of four digits (three-digit groups occur in files and
    /// are accepted) or UTF-32 groups of
    /// eight. A non-hex byte ends the segment where the content stops (files
    /// occur without the `\X0\` terminator before the closing quote),
    /// leaving the rest for ordinary processing. Returns `false` (with the
    /// position rewound to `entry`) when the terminator is not yet in the
    /// buffer; the caller must stop and wait for more bytes.
    fn hex_segment(
        &mut self,
        entry: usize,
        out: &mut Vec<u8>,
        utf16: bool,
    ) -> Result<bool, StepError> {
        let mut digits: Vec<u8> = Vec::new();
        loop {
            if self.starts_with(b"\\X0\\") {
                self.pos += 4;
                break;
            }
            if self.need_more(self.pos) {
                self.pos = entry;
                return Ok(false);
            }
            if self.pos >= self.buf.len() {
                self.pos = entry;
                return Err(StepError::UnterminatedString(self.base + entry as u64));
            }
            let Some(digit) = hex_digit(self.buf[self.pos]) else {
                break;
            };
            digits.push(digit);
            self.pos += 1;
        }
        if utf16 {
            let step = if digits.len().is_multiple_of(4) { 4 } else { 3 };
            if digits.len().is_multiple_of(step) {
                let mut units: Vec<u16> = Vec::new();
                for group in digits.chunks(step) {
                    let mut unit = 0u16;
                    let shift = 4 * group.len() as u16 - 4;
                    for (k, d) in group.iter().enumerate() {
                        unit |= u16::from(*d) << (shift - 4 * k as u16);
                    }
                    units.push(unit);
                }
                out.extend_from_slice(String::from_utf16_lossy(&units).as_bytes());
            } else {
                out.push(b'?');
            }
        } else {
            for group in digits.chunks(8) {
                if group.len() < 8 {
                    out.push(b'?');
                    continue;
                }
                let mut code = 0u32;
                for d in group {
                    code = code << 4 | u32::from(*d);
                }
                match char::from_u32(code) {
                    Some(c) => {
                        let mut buffer = [0u8; 4];
                        out.extend_from_slice(c.encode_utf8(&mut buffer).as_bytes());
                    }
                    None => out.push(b'?'),
                }
            }
        }
        Ok(true)
    }
}

const ISO_8859_PAGES: [[u16; 128]; 9] = [
    [
        0x0080, 0x0081, 0x0082, 0x0083, 0x0084, 0x0085, 0x0086, 0x0087, 0x0088, 0x0089, 0x008A,
        0x008B, 0x008C, 0x008D, 0x008E, 0x008F, 0x0090, 0x0091, 0x0092, 0x0093, 0x0094, 0x0095,
        0x0096, 0x0097, 0x0098, 0x0099, 0x009A, 0x009B, 0x009C, 0x009D, 0x009E, 0x009F, 0x00A0,
        0x00A1, 0x00A2, 0x00A3, 0x00A4, 0x00A5, 0x00A6, 0x00A7, 0x00A8, 0x00A9, 0x00AA, 0x00AB,
        0x00AC, 0x00AD, 0x00AE, 0x00AF, 0x00B0, 0x00B1, 0x00B2, 0x00B3, 0x00B4, 0x00B5, 0x00B6,
        0x00B7, 0x00B8, 0x00B9, 0x00BA, 0x00BB, 0x00BC, 0x00BD, 0x00BE, 0x00BF, 0x00C0, 0x00C1,
        0x00C2, 0x00C3, 0x00C4, 0x00C5, 0x00C6, 0x00C7, 0x00C8, 0x00C9, 0x00CA, 0x00CB, 0x00CC,
        0x00CD, 0x00CE, 0x00CF, 0x00D0, 0x00D1, 0x00D2, 0x00D3, 0x00D4, 0x00D5, 0x00D6, 0x00D7,
        0x00D8, 0x00D9, 0x00DA, 0x00DB, 0x00DC, 0x00DD, 0x00DE, 0x00DF, 0x00E0, 0x00E1, 0x00E2,
        0x00E3, 0x00E4, 0x00E5, 0x00E6, 0x00E7, 0x00E8, 0x00E9, 0x00EA, 0x00EB, 0x00EC, 0x00ED,
        0x00EE, 0x00EF, 0x00F0, 0x00F1, 0x00F2, 0x00F3, 0x00F4, 0x00F5, 0x00F6, 0x00F7, 0x00F8,
        0x00F9, 0x00FA, 0x00FB, 0x00FC, 0x00FD, 0x00FE, 0x00FF,
    ],
    [
        0x0080, 0x0081, 0x0082, 0x0083, 0x0084, 0x0085, 0x0086, 0x0087, 0x0088, 0x0089, 0x008A,
        0x008B, 0x008C, 0x008D, 0x008E, 0x008F, 0x0090, 0x0091, 0x0092, 0x0093, 0x0094, 0x0095,
        0x0096, 0x0097, 0x0098, 0x0099, 0x009A, 0x009B, 0x009C, 0x009D, 0x009E, 0x009F, 0x00A0,
        0x0104, 0x02D8, 0x0141, 0x00A4, 0x013D, 0x015A, 0x00A7, 0x00A8, 0x0160, 0x015E, 0x0164,
        0x0179, 0x00AD, 0x017D, 0x017B, 0x00B0, 0x0105, 0x02DB, 0x0142, 0x00B4, 0x013E, 0x015B,
        0x02C7, 0x00B8, 0x0161, 0x015F, 0x0165, 0x017A, 0x02DD, 0x017E, 0x017C, 0x0154, 0x00C1,
        0x00C2, 0x0102, 0x00C4, 0x0139, 0x0106, 0x00C7, 0x010C, 0x00C9, 0x0118, 0x00CB, 0x011A,
        0x00CD, 0x00CE, 0x010E, 0x0110, 0x0143, 0x0147, 0x00D3, 0x00D4, 0x0150, 0x00D6, 0x00D7,
        0x0158, 0x016E, 0x00DA, 0x0170, 0x00DC, 0x00DD, 0x0162, 0x00DF, 0x0155, 0x00E1, 0x00E2,
        0x0103, 0x00E4, 0x013A, 0x0107, 0x00E7, 0x010D, 0x00E9, 0x0119, 0x00EB, 0x011B, 0x00ED,
        0x00EE, 0x010F, 0x0111, 0x0144, 0x0148, 0x00F3, 0x00F4, 0x0151, 0x00F6, 0x00F7, 0x0159,
        0x016F, 0x00FA, 0x0171, 0x00FC, 0x00FD, 0x0163, 0x02D9,
    ],
    [
        0x0080, 0x0081, 0x0082, 0x0083, 0x0084, 0x0085, 0x0086, 0x0087, 0x0088, 0x0089, 0x008A,
        0x008B, 0x008C, 0x008D, 0x008E, 0x008F, 0x0090, 0x0091, 0x0092, 0x0093, 0x0094, 0x0095,
        0x0096, 0x0097, 0x0098, 0x0099, 0x009A, 0x009B, 0x009C, 0x009D, 0x009E, 0x009F, 0x00A0,
        0x0126, 0x02D8, 0x00A3, 0x00A4, 0x0000, 0x0124, 0x00A7, 0x00A8, 0x0130, 0x015E, 0x011E,
        0x0134, 0x00AD, 0x0000, 0x017B, 0x00B0, 0x0127, 0x00B2, 0x00B3, 0x00B4, 0x00B5, 0x0125,
        0x00B7, 0x00B8, 0x0131, 0x015F, 0x011F, 0x0135, 0x00BD, 0x0000, 0x017C, 0x00C0, 0x00C1,
        0x00C2, 0x0000, 0x00C4, 0x010A, 0x0108, 0x00C7, 0x00C8, 0x00C9, 0x00CA, 0x00CB, 0x00CC,
        0x00CD, 0x00CE, 0x00CF, 0x0000, 0x00D1, 0x00D2, 0x00D3, 0x00D4, 0x0120, 0x00D6, 0x00D7,
        0x011C, 0x00D9, 0x00DA, 0x00DB, 0x00DC, 0x016C, 0x015C, 0x00DF, 0x00E0, 0x00E1, 0x00E2,
        0x0000, 0x00E4, 0x010B, 0x0109, 0x00E7, 0x00E8, 0x00E9, 0x00EA, 0x00EB, 0x00EC, 0x00ED,
        0x00EE, 0x00EF, 0x0000, 0x00F1, 0x00F2, 0x00F3, 0x00F4, 0x0121, 0x00F6, 0x00F7, 0x011D,
        0x00F9, 0x00FA, 0x00FB, 0x00FC, 0x016D, 0x015D, 0x02D9,
    ],
    [
        0x0080, 0x0081, 0x0082, 0x0083, 0x0084, 0x0085, 0x0086, 0x0087, 0x0088, 0x0089, 0x008A,
        0x008B, 0x008C, 0x008D, 0x008E, 0x008F, 0x0090, 0x0091, 0x0092, 0x0093, 0x0094, 0x0095,
        0x0096, 0x0097, 0x0098, 0x0099, 0x009A, 0x009B, 0x009C, 0x009D, 0x009E, 0x009F, 0x00A0,
        0x0104, 0x0138, 0x0156, 0x00A4, 0x0128, 0x013B, 0x00A7, 0x00A8, 0x0160, 0x0112, 0x0122,
        0x0166, 0x00AD, 0x017D, 0x00AF, 0x00B0, 0x0105, 0x02DB, 0x0157, 0x00B4, 0x0129, 0x013C,
        0x02C7, 0x00B8, 0x0161, 0x0113, 0x0123, 0x0167, 0x014A, 0x017E, 0x014B, 0x0100, 0x00C1,
        0x00C2, 0x00C3, 0x00C4, 0x00C5, 0x00C6, 0x012E, 0x010C, 0x00C9, 0x0118, 0x00CB, 0x0116,
        0x00CD, 0x00CE, 0x012A, 0x0110, 0x0145, 0x014C, 0x0136, 0x00D4, 0x00D5, 0x00D6, 0x00D7,
        0x00D8, 0x0172, 0x00DA, 0x00DB, 0x00DC, 0x0168, 0x016A, 0x00DF, 0x0101, 0x00E1, 0x00E2,
        0x00E3, 0x00E4, 0x00E5, 0x00E6, 0x012F, 0x010D, 0x00E9, 0x0119, 0x00EB, 0x0117, 0x00ED,
        0x00EE, 0x012B, 0x0111, 0x0146, 0x014D, 0x0137, 0x00F4, 0x00F5, 0x00F6, 0x00F7, 0x00F8,
        0x0173, 0x00FA, 0x00FB, 0x00FC, 0x0169, 0x016B, 0x02D9,
    ],
    [
        0x0080, 0x0081, 0x0082, 0x0083, 0x0084, 0x0085, 0x0086, 0x0087, 0x0088, 0x0089, 0x008A,
        0x008B, 0x008C, 0x008D, 0x008E, 0x008F, 0x0090, 0x0091, 0x0092, 0x0093, 0x0094, 0x0095,
        0x0096, 0x0097, 0x0098, 0x0099, 0x009A, 0x009B, 0x009C, 0x009D, 0x009E, 0x009F, 0x00A0,
        0x0401, 0x0402, 0x0403, 0x0404, 0x0405, 0x0406, 0x0407, 0x0408, 0x0409, 0x040A, 0x040B,
        0x040C, 0x00AD, 0x040E, 0x040F, 0x0410, 0x0411, 0x0412, 0x0413, 0x0414, 0x0415, 0x0416,
        0x0417, 0x0418, 0x0419, 0x041A, 0x041B, 0x041C, 0x041D, 0x041E, 0x041F, 0x0420, 0x0421,
        0x0422, 0x0423, 0x0424, 0x0425, 0x0426, 0x0427, 0x0428, 0x0429, 0x042A, 0x042B, 0x042C,
        0x042D, 0x042E, 0x042F, 0x0430, 0x0431, 0x0432, 0x0433, 0x0434, 0x0435, 0x0436, 0x0437,
        0x0438, 0x0439, 0x043A, 0x043B, 0x043C, 0x043D, 0x043E, 0x043F, 0x0440, 0x0441, 0x0442,
        0x0443, 0x0444, 0x0445, 0x0446, 0x0447, 0x0448, 0x0449, 0x044A, 0x044B, 0x044C, 0x044D,
        0x044E, 0x044F, 0x2116, 0x0451, 0x0452, 0x0453, 0x0454, 0x0455, 0x0456, 0x0457, 0x0458,
        0x0459, 0x045A, 0x045B, 0x045C, 0x00A7, 0x045E, 0x045F,
    ],
    [
        0x0080, 0x0081, 0x0082, 0x0083, 0x0084, 0x0085, 0x0086, 0x0087, 0x0088, 0x0089, 0x008A,
        0x008B, 0x008C, 0x008D, 0x008E, 0x008F, 0x0090, 0x0091, 0x0092, 0x0093, 0x0094, 0x0095,
        0x0096, 0x0097, 0x0098, 0x0099, 0x009A, 0x009B, 0x009C, 0x009D, 0x009E, 0x009F, 0x00A0,
        0x0000, 0x0000, 0x0000, 0x00A4, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
        0x060C, 0x00AD, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
        0x0000, 0x0000, 0x0000, 0x0000, 0x061B, 0x0000, 0x0000, 0x0000, 0x061F, 0x0000, 0x0621,
        0x0622, 0x0623, 0x0624, 0x0625, 0x0626, 0x0627, 0x0628, 0x0629, 0x062A, 0x062B, 0x062C,
        0x062D, 0x062E, 0x062F, 0x0630, 0x0631, 0x0632, 0x0633, 0x0634, 0x0635, 0x0636, 0x0637,
        0x0638, 0x0639, 0x063A, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0640, 0x0641, 0x0642,
        0x0643, 0x0644, 0x0645, 0x0646, 0x0647, 0x0648, 0x0649, 0x064A, 0x064B, 0x064C, 0x064D,
        0x064E, 0x064F, 0x0650, 0x0651, 0x0652, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
        0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    ],
    [
        0x0080, 0x0081, 0x0082, 0x0083, 0x0084, 0x0085, 0x0086, 0x0087, 0x0088, 0x0089, 0x008A,
        0x008B, 0x008C, 0x008D, 0x008E, 0x008F, 0x0090, 0x0091, 0x0092, 0x0093, 0x0094, 0x0095,
        0x0096, 0x0097, 0x0098, 0x0099, 0x009A, 0x009B, 0x009C, 0x009D, 0x009E, 0x009F, 0x00A0,
        0x2018, 0x2019, 0x00A3, 0x0000, 0x0000, 0x00A6, 0x00A7, 0x00A8, 0x00A9, 0x0000, 0x00AB,
        0x00AC, 0x00AD, 0x0000, 0x2015, 0x00B0, 0x00B1, 0x00B2, 0x00B3, 0x0384, 0x0385, 0x0386,
        0x00B7, 0x0388, 0x0389, 0x038A, 0x00BB, 0x038C, 0x00BD, 0x038E, 0x038F, 0x0390, 0x0391,
        0x0392, 0x0393, 0x0394, 0x0395, 0x0396, 0x0397, 0x0398, 0x0399, 0x039A, 0x039B, 0x039C,
        0x039D, 0x039E, 0x039F, 0x03A0, 0x03A1, 0x0000, 0x03A3, 0x03A4, 0x03A5, 0x03A6, 0x03A7,
        0x03A8, 0x03A9, 0x03AA, 0x03AB, 0x03AC, 0x03AD, 0x03AE, 0x03AF, 0x03B0, 0x03B1, 0x03B2,
        0x03B3, 0x03B4, 0x03B5, 0x03B6, 0x03B7, 0x03B8, 0x03B9, 0x03BA, 0x03BB, 0x03BC, 0x03BD,
        0x03BE, 0x03BF, 0x03C0, 0x03C1, 0x03C2, 0x03C3, 0x03C4, 0x03C5, 0x03C6, 0x03C7, 0x03C8,
        0x03C9, 0x03CA, 0x03CB, 0x03CC, 0x03CD, 0x03CE, 0x0000,
    ],
    [
        0x0080, 0x0081, 0x0082, 0x0083, 0x0084, 0x0085, 0x0086, 0x0087, 0x0088, 0x0089, 0x008A,
        0x008B, 0x008C, 0x008D, 0x008E, 0x008F, 0x0090, 0x0091, 0x0092, 0x0093, 0x0094, 0x0095,
        0x0096, 0x0097, 0x0098, 0x0099, 0x009A, 0x009B, 0x009C, 0x009D, 0x009E, 0x009F, 0x00A0,
        0x0000, 0x00A2, 0x00A3, 0x00A4, 0x00A5, 0x00A6, 0x00A7, 0x00A8, 0x00A9, 0x00D7, 0x00AB,
        0x00AC, 0x00AD, 0x00AE, 0x203E, 0x00B0, 0x00B1, 0x00B2, 0x00B3, 0x00B4, 0x00B5, 0x00B6,
        0x00B7, 0x00B8, 0x00B9, 0x00F7, 0x00BB, 0x00BC, 0x00BD, 0x00BE, 0x0000, 0x0000, 0x0000,
        0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
        0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
        0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x2017, 0x05D0, 0x05D1, 0x05D2,
        0x05D3, 0x05D4, 0x05D5, 0x05D6, 0x05D7, 0x05D8, 0x05D9, 0x05DA, 0x05DB, 0x05DC, 0x05DD,
        0x05DE, 0x05DF, 0x05E0, 0x05E1, 0x05E2, 0x05E3, 0x05E4, 0x05E5, 0x05E6, 0x05E7, 0x05E8,
        0x05E9, 0x05EA, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    ],
    [
        0x0080, 0x0081, 0x0082, 0x0083, 0x0084, 0x0085, 0x0086, 0x0087, 0x0088, 0x0089, 0x008A,
        0x008B, 0x008C, 0x008D, 0x008E, 0x008F, 0x0090, 0x0091, 0x0092, 0x0093, 0x0094, 0x0095,
        0x0096, 0x0097, 0x0098, 0x0099, 0x009A, 0x009B, 0x009C, 0x009D, 0x009E, 0x009F, 0x00A0,
        0x00A1, 0x00A2, 0x00A3, 0x00A4, 0x00A5, 0x00A6, 0x00A7, 0x00A8, 0x00A9, 0x00AA, 0x00AB,
        0x00AC, 0x00AD, 0x00AE, 0x00AF, 0x00B0, 0x00B1, 0x00B2, 0x00B3, 0x00B4, 0x00B5, 0x00B6,
        0x00B7, 0x00B8, 0x00B9, 0x00BA, 0x00BB, 0x00BC, 0x00BD, 0x00BE, 0x00BF, 0x00C0, 0x00C1,
        0x00C2, 0x00C3, 0x00C4, 0x00C5, 0x00C6, 0x00C7, 0x00C8, 0x00C9, 0x00CA, 0x00CB, 0x00CC,
        0x00CD, 0x00CE, 0x00CF, 0x011E, 0x00D1, 0x00D2, 0x00D3, 0x00D4, 0x00D5, 0x00D6, 0x00D7,
        0x00D8, 0x00D9, 0x00DA, 0x00DB, 0x00DC, 0x0130, 0x015E, 0x00DF, 0x00E0, 0x00E1, 0x00E2,
        0x00E3, 0x00E4, 0x00E5, 0x00E6, 0x00E7, 0x00E8, 0x00E9, 0x00EA, 0x00EB, 0x00EC, 0x00ED,
        0x00EE, 0x00EF, 0x011F, 0x00F1, 0x00F2, 0x00F3, 0x00F4, 0x00F5, 0x00F6, 0x00F7, 0x00F8,
        0x00F9, 0x00FA, 0x00FB, 0x00FC, 0x0131, 0x015F, 0x00FF,
    ],
];

fn push_char(out: &mut Vec<u8>, code_point: u32) {
    let ch = char::from_u32(code_point).unwrap_or('?');
    let mut buffer = [0u8; 4];
    out.extend_from_slice(ch.encode_utf8(&mut buffer).as_bytes());
}

fn push_code_page_byte(page: u8, byte: u8, out: &mut Vec<u8>) {
    if byte < 0x80 {
        out.push(byte);
        return;
    }
    let code_point = if usize::from(page) < ISO_8859_PAGES.len() {
        ISO_8859_PAGES[usize::from(page)][usize::from(byte - 0x80)]
    } else {
        0
    };
    if code_point == 0 {
        out.push(b'?');
    } else {
        push_char(out, u32::from(code_point));
    }
}

fn hex_digit(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'a'..=b'f' => Some(b - b'a' + 10),
        b'A'..=b'F' => Some(b - b'A' + 10),
        _ => None,
    }
}

fn find_subslice(haystack: &[u8], needle: &[u8]) -> Option<usize> {
    haystack
        .windows(needle.len())
        .position(|window| window == needle)
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use Token::*;

    fn tokens(input: &str) -> Vec<Token> {
        let mut lexer = Lexer::new();
        let mut out = match lexer.feed(input.as_bytes()) {
            Ok(v) => v,
            Err(e) => panic!("feed error {e:?}"),
        };
        match lexer.finish() {
            Ok(v) => out.extend(v),
            Err(e) => panic!("finish error {e:?} at offset {}", lexer.offset()),
        }
        out
    }

    #[test]
    fn numbers_and_keywords() {
        let got = tokens("#12 = CYLINDER('a',1.5E-3,42,.T.,$,*);");
        assert_eq!(
            got,
            vec![
                EntityId(12),
                Assign,
                Keyword("cylinder"),
                ListOpen,
                Str("a".into()),
                Comma,
                Real(1.5e-3),
                Comma,
                Int(42),
                Comma,
                Enumeration("t"),
                Comma,
                Dollar,
                Comma,
                Asterisk,
                ListClose,
                StatementEnd,
            ]
        );
    }

    #[test]
    fn string_escapes() {
        let got = tokens("'a''b\\X\\41\\T\\'");
        // \X\41 -> 'A', \T\ -> tab, \N\ -> newline, trailing \' error-free.
        match &got[..] {
            [Str(s)] => {
                assert_eq!(s, "a'bA\t");
            }
            other => panic!("unexpected {other:?}"),
        }
    }

    #[test]
    fn newline_escape() {
        let got = tokens("'\\N\\'");
        match &got[..] {
            [Str(s)] => assert_eq!(s, "\n"),
            other => panic!("unexpected {other:?}"),
        }
    }

    #[test]
    fn unicode_escape_segment() {
        let got = tokens(r"'\X2\0041\X0\'");
        match &got[..] {
            [Str(s)] => assert_eq!(s, "A"),
            other => panic!("unexpected {other:?}"),
        }
    }

    #[test]
    fn latin1_and_code_page_escapes_decode_to_unicode() {
        let got = tokens(r"'\X\E9|\S\a|\PE\\S\a|\PG\\S\a|\PB\\S\1'");
        assert_eq!(got, vec![Str("é|á|с|α|ą".into())]);

        // The code page directive is scoped to its string literal.
        let got = tokens(r"'\PE\\S\a','\S\a'");
        assert_eq!(got, vec![Str("с".into()), Comma, Str("á".into())]);
    }

    #[test]
    fn malformed_hex_groups_do_not_panic() {
        let got = tokens(r"'\X2\12345\X0\'");
        assert_eq!(got, vec![Str("?".into())]);
    }

    #[test]
    fn comments_and_whitespace() {
        let got = tokens("( /* hi\n still */ 1 ) ;");
        assert_eq!(got, vec![ListOpen, Int(1), ListClose, StatementEnd]);
    }

    #[test]
    fn unterminated_string_reports_an_error() {
        let mut lexer = Lexer::new();
        lexer.feed(b"#1=LABEL('open").unwrap();
        assert!(lexer.finish().is_err());
    }

    /// Text exercising every token form, especially the real literals
    /// (`0.E+000`, `30.`, `5.E-001`) whose suffixes are legal prefixes of
    /// longer numbers — the classic incremental-lexing trap.
    const KITCHEN_SINK: &str = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('A''B'));ENDSEC;\nDATA;\n\
/* comment */ #1=CARTESIAN_POINT('',(0.E+000,1.5E-3,30.));\n\
#2=DIRECTION('',(1.,-0.E+000));\n\
#3=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));\n\
#4=B_SPLINE_CURVE_WITH_KNOTS('',3,(#1,#1,#1,#1),.UNSPECIFIED.,.F.,.F.,(4,4),(0.,1.),\
.PIECEWISE_BEZIER_KNOTS.);\n\
#5=LABEL('\\X2\\2764\\X0\\');\n\
#6=THING('a''b',\"0123ABC\",.T.,$,*);\n\
#7=LABEL('\\X\\E9\\S\\a\\PE\\\\S\\a');\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    /// Every chunk size must produce exactly the same tokens as one-shot
    /// feeding: a token may only be committed once its next byte proves it
    /// cannot continue.
    #[test]
    fn every_chunk_size_is_identical() {
        let one_shot = tokens(KITCHEN_SINK);
        let bytes = KITCHEN_SINK.as_bytes();
        for chunk in 1..=bytes.len() {
            let mut lexer = Lexer::new();
            let mut fed = Vec::new();
            for piece in bytes.chunks(chunk) {
                fed.extend(
                    lexer
                        .feed(piece)
                        .unwrap_or_else(|e| panic!("chunk size {chunk}: feed {e}")),
                );
            }
            fed.extend(
                lexer
                    .finish()
                    .unwrap_or_else(|e| panic!("chunk size {chunk}: finish {e}")),
            );
            assert_eq!(fed, one_shot, "chunk size {chunk}");
        }
    }

    /// Unknown and malformed escapes stay literal data, and the doubled
    /// backslash decodes to one backslash — the leniency both reference
    /// implementations apply (33 corpus files carry Windows paths like
    /// `I:\\isr` and would otherwise fail).
    #[test]
    fn unknown_and_malformed_escapes_stay_literal() {
        let got = tokens(r"#1=PRODUCT('I:\isr\design','x\A2y','y\');");
        match &got[..] {
            [
                EntityId(1),
                Assign,
                Keyword(k),
                ListOpen,
                Str(p),
                Comma,
                Str(form),
                Comma,
                Str(end),
                ListClose,
                StatementEnd,
            ] => {
                assert_eq!(*k, "product");
                assert_eq!(p, "I:\\isr\\design"); // \\ decodes to one backslash
                assert_eq!(form, "x\\A2y"); // malformed \A falls back to literal
                assert_eq!(end, "y\\"); // trailing unknown escape stays literal
            }
            other => panic!("unexpected {other:?}"),
        }
    }

    /// The same property end-to-end: entity counts must not depend on how
    /// the bytes are cut.
    #[test]
    fn every_chunk_size_parses_identically() {
        let bytes = KITCHEN_SINK.as_bytes();
        let mut expected = None;
        for chunk in [1usize, 2, 3, 5, 8, 13, 64, bytes.len()] {
            let mut driver = crate::parser::Driver::new();
            let mut sink = crate::stats::CountingSink::new();
            for piece in bytes.chunks(chunk) {
                driver
                    .feed(piece, &mut sink)
                    .unwrap_or_else(|e| panic!("chunk size {chunk}: feed {e}"));
            }
            driver
                .finish(&mut sink)
                .unwrap_or_else(|e| panic!("chunk size {chunk}: finish {e}"));
            let total = sink.total();
            match &expected {
                None => expected = Some((total, sink.counts().clone())),
                Some((e_total, e_counts)) => {
                    assert_eq!(&total, e_total, "chunk size {chunk}");
                    assert_eq!(sink.counts(), e_counts, "chunk size {chunk}");
                }
            }
        }
    }
}
