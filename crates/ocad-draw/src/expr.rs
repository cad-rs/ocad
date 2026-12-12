//! OCCT `Draw::Atof` / `Draw::ParseReal` — the DRAW numeric-expression
//! evaluator.
//!
//! 1:1 transcription of `src/Draw/TKDraw/Draw/Draw_VariableCommands.cxx`
//! L979-L1270 (`Numeric`, `Alphabetic`, `ParseValue`, `ParseFactor`, `Parse`,
//! `Draw::Atof`, `Draw::ParseReal`).
//!
//! Two branches of the original are resolved locally instead of through the
//! DRAW interpretor, with the difference recorded here rather than hidden:
//!   * the bare-identifier branch (`Draw::Get(name, double&)`): the session's
//!     numeric table (populated by `dset`) is the DRAW variable namespace, so
//!     the lookup is a table read.
//!   * the function-call branch (`aCommands.Eval(theName)`, which runs the
//!     string as a Tcl command): OCCT registers exactly seven math commands
//!     (`cos sin tan acos asin atan2 sqrt`, Draw_VariableCommands.cxx
//!     L1391-L1397). Those seven are applied directly; any other name answers
//!     `0` with no parse-failure flag (OCCT's failed-Eval result, minus the
//!     cout diagnostic). A script that defines its OWN Tcl function and calls
//!     it from an expression would therefore differ — not observed in the
//!     corpus.

use std::cell::RefCell;

thread_local! {
    static PARSE_FAILED: RefCell<bool> = const { RefCell::new(false) };
}

fn set_failed(value: bool) {
    PARSE_FAILED.with(|f| *f.borrow_mut() = value);
}

fn failed() -> bool {
    PARSE_FAILED.with(|f| *f.borrow())
}

/// The variable namespace `Draw::Get(name, double&)` reads.
pub trait NumericVars {
    fn get(&mut self, name: &str) -> Option<f64>;
}

/// OCCT `Draw::Atof(const char*)`: parse one expression and report whether
/// anything was left over.
pub fn atof<V: NumericVars>(text: &str, vars: &mut V) -> f64 {
    let bytes = text.as_bytes();
    let mut pos = 0usize;
    set_failed(false);
    let value = parse_expr(bytes, &mut pos, vars);
    skip_blanks(bytes, &mut pos);
    if pos != bytes.len() {
        set_failed(true);
    }
    value
}

/// OCCT `Draw::ParseReal`.
pub fn parse_real<V: NumericVars>(text: &str, vars: &mut V, out: &mut f64) -> bool {
    let value = atof(text, vars);
    if failed() {
        set_failed(false);
        return false;
    }
    *out = value;
    true
}

fn is_blank(c: u8) -> bool {
    c == b' ' || c == b'\t'
}

/// OCCT `Numeric`.
fn numeric(c: u8) -> bool {
    c == b'.' || c.is_ascii_digit()
}

/// OCCT `Alphabetic`.
fn alphabetic(c: u8) -> bool {
    c.is_ascii_alphabetic() || c == b'_'
}

fn skip_blanks(bytes: &[u8], pos: &mut usize) {
    while *pos < bytes.len() && is_blank(bytes[*pos]) {
        *pos += 1;
    }
}

/// OCCT `ParseFactor`.
fn parse_factor<V: NumericVars>(b: &[u8], pos: &mut usize, vars: &mut V) -> f64 {
    let mut x = parse_value(b, pos, vars);
    loop {
        if *pos >= b.len() {
            return x;
        }
        let c = b[*pos];
        *pos += 1;
        match c {
            b'*' => x *= parse_value(b, pos, vars),
            b'/' => x /= parse_value(b, pos, vars),
            _ => {
                *pos -= 1;
                return x;
            }
        }
    }
}

/// OCCT `Parse`.
fn parse_expr<V: NumericVars>(b: &[u8], pos: &mut usize, vars: &mut V) -> f64 {
    let mut x = parse_factor(b, pos, vars);
    loop {
        if *pos >= b.len() {
            return x;
        }
        let c = b[*pos];
        *pos += 1;
        match c {
            b'+' => x += parse_factor(b, pos, vars),
            b'-' => x -= parse_factor(b, pos, vars),
            _ => {
                *pos -= 1;
                return x;
            }
        }
    }
}

/// The literal conversion of the token: C `atof`/`strtod` converts the longest
/// valid prefix and ignores the rest (so "1.5abc" is 1.5).
fn strtod_prefix(token: &[u8]) -> Option<f64> {
    let mut end = token.len();
    while end > 0 {
        if let Ok(text) = std::str::from_utf8(&token[..end]) {
            if let Ok(v) = text.parse::<f64>() {
                return Some(v);
            }
        }
        end -= 1;
    }
    None
}

/// OCCT `ParseValue`.
fn parse_value<V: NumericVars>(b: &[u8], pos: &mut usize, vars: &mut V) -> f64 {
    skip_blanks(b, pos);
    let mut x = 0.0;
    if *pos >= b.len() {
        return x;
    }
    match b[*pos] {
        b'(' => {
            *pos += 1;
            x = parse_expr(b, pos, vars);
            if *pos < b.len() {
                *pos += 1;
            }
        }
        b'+' => {
            *pos += 1;
            x = parse_value(b, pos, vars);
        }
        b'-' => {
            *pos += 1;
            x = -parse_value(b, pos, vars);
        }
        _ => {
            let start = *pos;
            while *pos < b.len() && numeric(b[*pos]) {
                *pos += 1;
            }
            if *pos < b.len() && (b[*pos] == b'e' || b[*pos] == b'E') {
                let mut j = *pos + 1;
                if j < b.len() && (b[j] == b'+' || b[j] == b'-') {
                    j += 1;
                }
                if j < b.len() && b[j].is_ascii_digit() {
                    *pos = j;
                    while *pos < b.len() && b[*pos].is_ascii_digit() {
                        *pos += 1;
                    }
                }
            }
            while *pos < b.len() && (numeric(b[*pos]) || alphabetic(b[*pos])) {
                *pos += 1;
            }
            let token = &b[start..*pos];
            if numeric(token[0]) {
                // OCCT C `atof` on the truncated token.
                x = strtod_prefix(token).unwrap_or(0.0);
            } else {
                let name = match std::str::from_utf8(token) {
                    Ok(name) => name,
                    Err(_) => {
                        set_failed(true);
                        return x;
                    }
                };
                if let Some(value) = vars.get(name) {
                    x = value;
                } else {
                    x = call_function(b, pos, name, vars);
                }
            }
        }
    }
    skip_blanks(b, pos);
    x
}

/// The function-call arm of `ParseValue`: `name(a, b, ...)` with the argument
/// list already scanned. OCCT rewrites the text into `name a b ...` and lets
/// the interpretor run it; here the seven registered DRAW math commands are
/// applied and anything else fails exactly like OCCT's failed `Eval`.
fn call_function<V: NumericVars>(b: &[u8], pos: &mut usize, name: &str, vars: &mut V) -> f64 {
    let mut q = *pos;
    skip_blanks(b, &mut q);
    if q >= b.len() || b[q] != b'(' {
        // OCCT: no argument list -> the identifier is not a resolvable variable.
        set_failed(true);
        return 0.0;
    }
    // Argument counting (OCCT: `argc = 2` once the '(' is seen, comma at depth 1
    // increments). Nested parentheses belong to the argument text.
    let mut depth = 1i32;
    let mut argc = 2usize;
    q += 1;
    while depth > 0 && q < b.len() {
        match b[q] {
            b'(' => depth += 1,
            b')' => depth -= 1,
            b',' if depth == 1 => argc += 1,
            _ => {}
        }
        q += 1;
    }
    if depth > 0 {
        *pos = q;
        return 0.0;
    }
    // The argument text is everything between the outer parentheses.
    let close = q - 1;
    let open = *pos + 1; // the '(' itself
    let args_text = match std::str::from_utf8(&b[open..close]) {
        Ok(text) => text,
        Err(_) => {
            set_failed(true);
            *pos = q;
            return 0.0;
        }
    };
    *pos = q;

    // Each argument is itself an expression (OCCT hands the rewritten text to
    // the command, whose handler calls Draw::Atof on its own argument).
    let mut args: Vec<f64> = Vec::with_capacity(argc.saturating_sub(1));
    for part in split_args(args_text) {
        let mut inner = 0usize;
        args.push(parse_expr(part.as_bytes(), &mut inner, vars));
    }

    // The seven commands DRAW registers for expressions
    // (Draw_VariableCommands.cxx L1391-L1397, `trigo`).
    match name {
        "cos" => cosine(args.first().copied().unwrap_or(0.0)),
        "sin" => args.first().copied().unwrap_or(0.0).sin(),
        "tan" => args.first().copied().unwrap_or(0.0).tan(),
        "sqrt" => args.first().copied().unwrap_or(0.0).sqrt(),
        "acos" => args.first().copied().unwrap_or(0.0).acos(),
        "asin" => args.first().copied().unwrap_or(0.0).asin(),
        "atan2" => {
            let x = args.first().copied().unwrap_or(0.0);
            let y = args.get(1).copied().unwrap_or(0.0);
            x.atan2(y)
        }
        _ => 0.0,
    }
}

/// `std::cos`, named so the dispatch table reads like OCCT's if-chain.
fn cosine(x: f64) -> f64 {
    x.cos()
}

fn split_args(text: &str) -> Vec<&str> {
    let mut out = Vec::new();
    let mut depth = 0i32;
    let mut start = 0usize;
    for (i, c) in text.char_indices() {
        match c {
            '(' => depth += 1,
            ')' => depth -= 1,
            ',' if depth == 0 => {
                out.push(text[start..i].trim());
                start = i + 1;
            }
            _ => {}
        }
    }
    out.push(text[start..].trim());
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Vars(std::collections::HashMap<String, f64>);
    impl NumericVars for Vars {
        fn get(&mut self, name: &str) -> Option<f64> {
            self.0.get(name).copied()
        }
    }

    fn vars(pairs: &[(&str, f64)]) -> Vars {
        Vars(pairs.iter().map(|(k, v)| (k.to_string(), *v)).collect())
    }

    #[test]
    fn literals_and_expressions() {
        let mut v = vars(&[]);
        for (text, want) in [
            ("1", 1.0),
            ("1.5", 1.5),
            (" 2.5", 2.5),
            ("-3", -3.0),
            ("+4", 4.0),
            (".5", 0.5),
            ("1e-3", 0.001),
            ("1E+2", 100.0),
            ("3.", 3.0),
            ("1+2*3", 7.0),
            ("(1+2)*3", 9.0),
            ("10/4", 2.5),
            ("2*-3", -6.0),
            ("- (1+1)", -2.0),
            ("1.5abc", 1.5), // trailing letters are absorbed by the token
        ] {
            assert_eq!(atof(text, &mut v), want, "{text:?}");
            assert!(!failed(), "{text:?} must not set parse_failed");
        }
    }

    #[test]
    fn variables_and_functions() {
        let mut v = vars(&[("r", 2.0), ("SCALE", 100.0)]);
        assert_eq!(atof("r", &mut v), 2.0);
        assert_eq!(atof("r/2", &mut v), 1.0);
        assert_eq!(atof("sqrt(2)", &mut v), std::f64::consts::SQRT_2);
        assert_eq!(atof("sqrt ( r )", &mut v), 2.0f64.sqrt());
        assert_eq!(atof("2*SCALE + r", &mut v), 202.0);
        assert_eq!(atof("atan2(1, 1)", &mut v), std::f64::consts::FRAC_PI_4);
        assert_eq!(atof("cos(0)", &mut v), 1.0);
        assert_eq!(atof("sin(0)", &mut v), 0.0);
        assert_eq!(atof("tan(0)", &mut v), 0.0);
        assert_eq!(atof("acos(1)", &mut v), 0.0);
        assert_eq!(atof("asin(0)", &mut v), 0.0);
        assert!(!failed());
    }

    #[test]
    fn failures_match_occt() {
        let mut v = vars(&[("r", 2.0)]);
        // An unresolvable identifier without an argument list is a parse failure.
        assert!(!parse_real("nosuch", &mut v, &mut 0.0));
        // A second expression after a blank is left over.
        assert!(!parse_real("1 2", &mut v, &mut 0.0));
        // An unknown function follows OCCT's failed-Eval path: value 0, no flag.
        assert_eq!(atof("frobnicate(3)", &mut v), 0.0);
        assert!(!failed());
    }
}
