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
    /// A keyword, lowercased (keywords are case-insensitive).
    Keyword(String),
    /// An integer literal.
    Int(i64),
    /// A real literal (decoded with `str::parse`, deterministic).
    Real(f64),
    /// A string literal with escapes decoded.
    Str(String),
    /// An enumeration without the dots, lowercased (`.T.` -> `t`).
    Enumeration(String),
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

impl Lexer {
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
        let mut out = Vec::new();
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
        let id = std::str::from_utf8(&self.buf[start..end])
            .ok()
            .and_then(|text| text.parse::<u64>().ok())
            .ok_or(StepError::BadEntityReference(self.offset()))?;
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
        let text = std::str::from_utf8(&self.buf[start..end])
            .map_err(|_| StepError::UnexpectedByte(self.buf[start], self.offset()))?;
        self.pos = end;
        Ok(Some(Token::Keyword(text.to_ascii_lowercase())))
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
        let text = std::str::from_utf8(&self.buf[start..end])
            .map_err(|_| StepError::UnexpectedByte(b'.', self.offset()))?;
        self.pos = end + 1;
        Ok(Some(Token::Enumeration(text.to_ascii_lowercase())))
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
        let error_at = |lexer: &Lexer, kind: StringError| {
            let at = lexer.base + entry as u64;
            match kind {
                StringError::Unterminated => StepError::UnterminatedString(at),
            }
        };
        self.pos += 1; // opening quote
        let mut out: Vec<u8> = Vec::new();
        loop {
            if self.need_more(self.pos) {
                self.pos = entry;
                return Ok(None);
            }
            if self.pos >= self.buf.len() {
                self.pos = entry;
                return Err(error_at(self, StringError::Unterminated));
            }
            let b = self.buf[self.pos];
            match b {
                b'\'' => {
                    // Close rule (aligned with the reference scanner): the
                    // string ends here when the blanks after this apostrophe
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
                    // form is unknown or malformed — the reference
                    // implementations never fail a file on a bad escape.
                    self.pos += 1;
                    if self.need_more(self.pos) {
                        self.pos = entry;
                        return Ok(None);
                    }
                    if self.pos >= self.buf.len() {
                        self.pos = entry;
                        return Err(error_at(self, StringError::Unterminated));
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
                        // \S\<byte>: the payload byte is kept literally
                        // (the reference applies an ISO-8859 code page from
                        // a preceding \P\ directive; recorded pending
                        // question).
                        if self.need_more(self.pos + 2) {
                            self.pos = entry;
                            return Ok(None);
                        }
                        if self.pos + 2 < self.buf.len() && self.buf[self.pos + 1] == b'\\' {
                            out.push(self.buf[self.pos + 2]);
                            self.pos += 3;
                            continue;
                        }
                        out.push(b'\\');
                        continue;
                    }
                    if letter == b'P' {
                        // \P<N>\ selects the code page for following \S\
                        // directives; we consume it silently (no code-page
                        // conversion; same pending question).
                        if self.need_more(self.pos + 2) {
                            self.pos = entry;
                            return Ok(None);
                        }
                        if self.pos + 2 < self.buf.len() && self.buf[self.pos + 2] == b'\\' {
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
                            return Err(error_at(self, StringError::Unterminated));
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
                                out.push(hi << 4 | lo);
                                self.pos += 4;
                                continue;
                            }
                            // \X2\...\X0\: a UTF-16BE hex segment. A stray
                            // \X0\ without an open segment is consumed
                            // silently (the reference decode does the same).
                            // \X4\ is not supported and falls through as
                            // literal data (zero files in the corpus; pending
                            // question).
                            // A stray \X0\ without an open segment is
                            // consumed silently (the reference decode does
                            // the same); \X2\/\X4\ open a hex segment.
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
                                    return Err(error_at(self, StringError::Unterminated));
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
    /// are accepted like the reference decode does) or UTF-32 groups of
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
            let step = if digits.len().is_multiple_of(4) {
                4
            } else if digits.len().is_multiple_of(3) {
                3
            } else {
                digits.len()
            };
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

enum StringError {
    Unterminated,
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
                Keyword("cylinder".into()),
                ListOpen,
                Str("a".into()),
                Comma,
                Real(1.5e-3),
                Comma,
                Int(42),
                Comma,
                Enumeration("t".into()),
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
                assert_eq!(k, "product");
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
