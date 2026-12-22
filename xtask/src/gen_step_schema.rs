//! Generate the EXPRESS schema tables used by `ocad-step`'s schema validator.
//!
//! The generator reads one or more longform EXPRESS files and writes a Rust
//! module with compact entity/type tables. It is intentionally a subset
//! parser: it understands entity inheritance, attribute declarations,
//! redeclarations, derived attributes, selects, enumerations and aggregates.
//! WHERE rules are counted but not evaluated.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::path::Path;

#[derive(Clone, Debug, PartialEq, Eq)]
enum TokKind {
    Ident,
    Str,
    Num,
    Punct,
}

#[derive(Clone, Debug)]
struct Token {
    kind: TokKind,
    text: String,
}

fn lex(src: &str) -> Result<Vec<Token>, String> {
    let bytes = src.as_bytes();
    let mut out = Vec::new();
    let mut i = 0;
    while i < bytes.len() {
        let b = bytes[i];
        if b.is_ascii_whitespace() {
            i += 1;
            continue;
        }
        if b == b'(' && i + 1 < bytes.len() && bytes[i + 1] == b'*' {
            let mut depth = 1;
            i += 2;
            while i < bytes.len() && depth > 0 {
                if bytes[i] == b'(' && i + 1 < bytes.len() && bytes[i + 1] == b'*' {
                    depth += 1;
                    i += 2;
                } else if bytes[i] == b'*' && i + 1 < bytes.len() && bytes[i + 1] == b')' {
                    depth -= 1;
                    i += 2;
                } else {
                    i += 1;
                }
            }
            continue;
        }
        if b == b'-' && i + 1 < bytes.len() && bytes[i + 1] == b'-' {
            while i < bytes.len() && bytes[i] != b'\n' {
                i += 1;
            }
            continue;
        }
        if b == b'\'' {
            let mut s = String::new();
            i += 1;
            while i < bytes.len() {
                if bytes[i] == b'\'' {
                    if i + 1 < bytes.len() && bytes[i + 1] == b'\'' {
                        s.push('\'');
                        i += 2;
                    } else {
                        i += 1;
                        break;
                    }
                } else {
                    s.push(bytes[i] as char);
                    i += 1;
                }
            }
            out.push(Token {
                kind: TokKind::Str,
                text: s,
            });
            continue;
        }
        if b.is_ascii_alphabetic() || b == b'_' {
            let start = i;
            i += 1;
            while i < bytes.len() && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_') {
                i += 1;
            }
            out.push(Token {
                kind: TokKind::Ident,
                text: src[start..i].to_ascii_lowercase(),
            });
            continue;
        }
        if b.is_ascii_digit() {
            let start = i;
            i += 1;
            while i < bytes.len() && (bytes[i].is_ascii_digit() || bytes[i] == b'.') {
                i += 1;
            }
            if i < bytes.len() && (bytes[i] == b'e' || bytes[i] == b'E') {
                i += 1;
                if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
                    i += 1;
                }
                while i < bytes.len() && bytes[i].is_ascii_digit() {
                    i += 1;
                }
            }
            out.push(Token {
                kind: TokKind::Num,
                text: src[start..i].to_string(),
            });
            continue;
        }
        out.push(Token {
            kind: TokKind::Punct,
            text: (b as char).to_string(),
        });
        i += 1;
    }
    Ok(out)
}

struct Parser {
    toks: Vec<Token>,
    pos: usize,
}

impl Parser {
    fn new(toks: Vec<Token>) -> Self {
        Self { toks, pos: 0 }
    }

    fn peek(&self) -> Option<&Token> {
        self.toks.get(self.pos)
    }

    fn next(&mut self) -> Option<Token> {
        let t = self.toks.get(self.pos).cloned();
        if t.is_some() {
            self.pos += 1;
        }
        t
    }

    fn ident(&mut self) -> Option<String> {
        match self.peek() {
            Some(Token {
                kind: TokKind::Ident,
                text,
            }) => {
                let s = text.clone();
                self.pos += 1;
                Some(s)
            }
            _ => None,
        }
    }

    fn punct(&mut self) -> Option<char> {
        match self.peek() {
            Some(Token {
                kind: TokKind::Punct,
                text,
            }) => {
                let c = text.chars().next().unwrap_or('?');
                self.pos += 1;
                Some(c)
            }
            _ => None,
        }
    }

    fn expect_punct(&mut self, c: char) -> Result<(), String> {
        match self.punct() {
            Some(x) if x == c => Ok(()),
            other => Err(format!(
                "expected '{c}', got {other:?} at token {}",
                self.pos
            )),
        }
    }

    fn skip_until_punct(&mut self, c: char) -> Result<(), String> {
        let mut depth = 0i32;
        while let Some(t) = self.next() {
            if t.kind == TokKind::Punct {
                match t.text.as_str() {
                    "(" | "[" => depth += 1,
                    ")" | "]" => depth -= 1,
                    _ if t.text == c.to_string() && depth == 0 => return Ok(()),
                    _ => {}
                }
            }
        }
        Err(format!("unterminated statement looking for '{c}'"))
    }

    fn skip_block(&mut self, end: &str) -> Result<(), String> {
        while let Some(t) = self.next() {
            if t.kind == TokKind::Ident && t.text == end {
                if matches!(self.peek(), Some(Token { kind: TokKind::Punct, text }) if text == ";")
                {
                    self.pos += 1;
                }
                return Ok(());
            }
        }
        Err(format!("missing {end}"))
    }
}

#[derive(Clone, Debug)]
enum TypeExpr {
    Named(String),
    Select(Vec<String>),
    Enumeration(Vec<String>),
    Aggregate {
        kind: String,
        min: Option<u32>,
        max: Option<u32>,
        unique: bool,
        element: Box<TypeExpr>,
    },
    Simple(SimpleType),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum SimpleType {
    String(Option<u32>),
    Integer,
    Real,
    Number,
    Boolean,
    Logical,
    Binary(Option<u32>),
    Generic,
    GenericEntity,
}

#[derive(Clone, Debug)]
struct AttrDef {
    name: String,
    ty: TypeExpr,
    redeclared: bool,
    optional: bool,
}

#[derive(Clone, Debug)]
struct WhereRuleDef {
    label: String,
    expression: String,
}

#[derive(Clone, Debug)]
struct EntityDef {
    name: String,
    is_abstract: bool,
    supertypes: Vec<String>,
    attrs: Vec<AttrDef>,
    derived: Vec<String>,
    where_rules: Vec<WhereRuleDef>,
}

#[derive(Clone, Debug)]
struct TypeDef {
    name: String,
    ty: TypeExpr,
}

fn parse_schema(path: &Path) -> Result<(String, Vec<EntityDef>, Vec<TypeDef>), String> {
    let src = std::fs::read_to_string(path).map_err(|e| format!("read {}: {e}", path.display()))?;
    let toks = lex(&src)?;
    let mut p = Parser::new(toks);
    let mut schema = String::from("<anonymous>");
    let mut entities = Vec::new();
    let mut types = Vec::new();
    while let Some(t) = p.next() {
        if t.kind != TokKind::Ident {
            continue;
        }
        match t.text.as_str() {
            "schema" => {
                if let Some(name) = p.ident() {
                    schema = name;
                }
                p.skip_until_punct(';')?;
            }
            "entity" => entities.push(parse_entity(&mut p)?),
            "type" => types.push(parse_type(&mut p)?),
            "function" | "procedure" | "rule" | "constant" | "alias" => {
                let end = format!("end_{}", t.text);
                p.skip_block(&end)?;
            }
            "use" | "reference" => p.skip_until_punct(';')?,
            _ => {}
        }
    }
    Ok((schema, entities, types))
}

#[allow(clippy::collapsible_match)]
fn parse_entity(p: &mut Parser) -> Result<EntityDef, String> {
    let name = p.ident().ok_or_else(|| "entity without name".to_string())?;
    let mut is_abstract = false;
    let mut supertypes = Vec::new();
    let mut depth = 0i32;
    loop {
        let t = p
            .next()
            .ok_or_else(|| "unterminated entity header".to_string())?;
        match t.kind {
            TokKind::Punct => match t.text.as_str() {
                "(" => depth += 1,
                ")" => depth -= 1,
                ";" if depth == 0 => break,
                _ => {}
            },
            TokKind::Ident => match t.text.as_str() {
                "abstract" => is_abstract = true,
                "subtype" => {
                    if p.ident().as_deref() == Some("of") {
                        p.expect_punct('(')?;
                        loop {
                            match p.next() {
                                Some(Token {
                                    kind: TokKind::Ident,
                                    text,
                                }) => {
                                    let name = text.rsplit('.').next().unwrap_or(&text).to_string();
                                    supertypes.push(name);
                                }
                                Some(Token {
                                    kind: TokKind::Punct,
                                    text,
                                }) if text == ")" => break,
                                Some(Token {
                                    kind: TokKind::Punct,
                                    text,
                                }) if text == "," => {}
                                Some(_) => {}
                                None => return Err("unterminated SUBTYPE OF".to_string()),
                            }
                        }
                    }
                }
                _ => {}
            },
            _ => {}
        }
    }
    let mut attrs = Vec::new();
    let mut derived = Vec::new();
    let mut where_rules = Vec::new();
    let mut section = "attr";
    loop {
        let t = p
            .next()
            .ok_or_else(|| "unterminated entity body".to_string())?;
        match t.kind {
            TokKind::Punct if t.text == ";" => continue,
            TokKind::Ident => match t.text.as_str() {
                "end_entity" => {
                    if matches!(p.peek(), Some(Token { kind: TokKind::Punct, text }) if text == ";")
                    {
                        p.pos += 1;
                    }
                    break;
                }
                "derive" => {
                    section = "derive";
                    continue;
                }
                "inverse" => {
                    section = "inverse";
                    continue;
                }
                "unique" => {
                    section = "unique";
                    continue;
                }
                "where" => {
                    section = "where";
                    continue;
                }
                _ => {}
            },
            _ => {}
        }
        if section == "attr" || section == "derive" {
            let mut path = vec![t.text.clone()];
            loop {
                match p.next() {
                    Some(Token {
                        kind: TokKind::Punct,
                        text,
                    }) if text == ":" => break,
                    Some(Token {
                        kind: TokKind::Ident,
                        text,
                    }) => path.push(text),
                    Some(Token {
                        kind: TokKind::Punct,
                        text,
                    }) if text == "\\" || text == "." => {}
                    Some(_) => {}
                    None => return Err("unterminated attribute".to_string()),
                }
            }
            let attr_name = path.last().cloned().unwrap_or_default();
            let redeclared = path.len() > 1;
            let mut expr = Vec::new();
            let mut d = 0i32;
            loop {
                let t = p
                    .next()
                    .ok_or_else(|| "unterminated attribute type".to_string())?;
                match t.kind {
                    TokKind::Punct => match t.text.as_str() {
                        "(" | "[" => {
                            d += 1;
                            expr.push(t);
                        }
                        ")" | "]" => {
                            d -= 1;
                            expr.push(t);
                        }
                        ";" if d == 0 => break,
                        _ => expr.push(t),
                    },
                    _ => expr.push(t),
                }
            }
            if section == "attr" {
                let optional = matches!(expr.first(), Some(Token { kind: TokKind::Ident, text }) if text == "optional");
                attrs.push(AttrDef {
                    name: attr_name,
                    ty: parse_type_expr(&expr)?,
                    redeclared,
                    optional,
                });
            } else {
                derived.push(attr_name);
            }
        } else {
            // INVERSE and UNIQUE statements are not serialized. WHERE rules
            // are kept as text for the scoped evaluator.
            let mut label = if section == "where" {
                t.text.clone()
            } else {
                String::new()
            };
            let mut expr = Vec::new();
            let mut d = 0i32;
            let mut seen_colon = false;
            loop {
                let t = p.next().ok_or_else(|| "unterminated rule".to_string())?;
                if t.kind == TokKind::Punct {
                    match t.text.as_str() {
                        "(" | "[" => {
                            d += 1;
                            if section == "where" && seen_colon {
                                expr.push(t);
                            }
                        }
                        ")" | "]" => {
                            d -= 1;
                            if section == "where" && seen_colon {
                                expr.push(t);
                            }
                        }
                        ":" if section == "where" && !seen_colon => {
                            seen_colon = true;
                        }
                        ";" if d == 0 => break,
                        _ => {
                            if section == "where" && seen_colon {
                                expr.push(t);
                            }
                        }
                    }
                } else if section == "where" {
                    if seen_colon {
                        expr.push(t);
                    } else {
                        label.push_str(&t.text);
                    }
                }
            }
            if section == "where" {
                where_rules.push(WhereRuleDef {
                    label,
                    expression: expr_to_string(&expr),
                });
            }
        }
    }
    Ok(EntityDef {
        name,
        is_abstract,
        supertypes,
        attrs,
        derived,
        where_rules,
    })
}

fn expr_to_string(tokens: &[Token]) -> String {
    let mut out = String::new();
    for t in tokens {
        if !out.is_empty() {
            out.push(' ');
        }
        match t.kind {
            TokKind::Str => {
                out.push('\'');
                out.push_str(&t.text.replace('\'', "''"));
                out.push('\'');
            }
            _ => out.push_str(&t.text),
        }
    }
    out
}

fn parse_type(p: &mut Parser) -> Result<TypeDef, String> {
    let name = p.ident().ok_or_else(|| "type without name".to_string())?;
    p.expect_punct('=')?;
    let mut expr = Vec::new();
    let mut d = 0i32;
    loop {
        let t = p.next().ok_or_else(|| "unterminated type".to_string())?;
        match t.kind {
            TokKind::Punct => match t.text.as_str() {
                "(" | "[" => {
                    d += 1;
                    expr.push(t);
                }
                ")" | "]" => {
                    d -= 1;
                    expr.push(t);
                }
                ";" if d == 0 => break,
                _ => expr.push(t),
            },
            _ => expr.push(t),
        }
    }
    Ok(TypeDef {
        name,
        ty: parse_type_expr(&expr)?,
    })
}

fn parse_type_expr(tokens: &[Token]) -> Result<TypeExpr, String> {
    let mut i = 0;
    while i < tokens.len() {
        if let TokKind::Ident = tokens[i].kind {
            if tokens[i].text == "optional" || tokens[i].text == "unique" {
                i += 1;
                continue;
            }
        }
        break;
    }
    if i >= tokens.len() {
        return Ok(TypeExpr::Named("unknown".to_string()));
    }
    let head = match &tokens[i].kind {
        TokKind::Ident => tokens[i].text.clone(),
        _ => return Ok(TypeExpr::Named("unknown".to_string())),
    };
    match head.as_str() {
        "set" | "list" | "bag" | "array" => {
            i += 1;
            let mut min = None;
            let mut max = None;
            if i < tokens.len() && tokens[i].text == "[" {
                i += 1;
                if i < tokens.len() && tokens[i].kind == TokKind::Num {
                    min = tokens[i].text.parse().ok();
                    i += 1;
                }
                if i < tokens.len() && tokens[i].text == ":" {
                    i += 1;
                }
                if i < tokens.len() && tokens[i].kind == TokKind::Num {
                    max = tokens[i].text.parse().ok();
                    i += 1;
                }
                while i < tokens.len() && tokens[i].text != "]" {
                    i += 1;
                }
                if i < tokens.len() {
                    i += 1;
                }
            }
            if i < tokens.len() && tokens[i].text == "of" {
                i += 1;
            }
            let mut unique = false;
            while i < tokens.len() {
                if tokens[i].text == "unique" {
                    unique = true;
                    i += 1;
                } else if tokens[i].text == "optional" {
                    i += 1;
                } else {
                    break;
                }
            }
            let element = parse_type_expr(&tokens[i..])?;
            Ok(TypeExpr::Aggregate {
                kind: head,
                min,
                max,
                unique,
                element: Box::new(element),
            })
        }
        "select" => {
            i += 1;
            if i < tokens.len() && tokens[i].text == "(" {
                i += 1;
            }
            let mut alts = Vec::new();
            let mut cur = Vec::new();
            let mut d = 0i32;
            while i < tokens.len() {
                let t = &tokens[i];
                match t.kind {
                    TokKind::Punct if t.text == "(" => {
                        d += 1;
                        cur.push(t.clone());
                    }
                    TokKind::Punct if t.text == ")" => {
                        if d == 0 {
                            break;
                        }
                        d -= 1;
                        cur.push(t.clone());
                    }
                    TokKind::Punct if t.text == "," && d == 0 => {
                        if let Some(name) = named_alt(&cur) {
                            alts.push(name);
                        }
                        cur.clear();
                    }
                    _ => cur.push(t.clone()),
                }
                i += 1;
            }
            if let Some(name) = named_alt(&cur) {
                alts.push(name);
            }
            Ok(TypeExpr::Select(alts))
        }
        "enumeration" => {
            i += 1;
            if i < tokens.len() && tokens[i].text == "of" {
                i += 1;
            }
            if i < tokens.len() && tokens[i].text == "(" {
                i += 1;
            }
            let mut values = Vec::new();
            while i < tokens.len() {
                match &tokens[i].kind {
                    TokKind::Ident => values.push(tokens[i].text.clone()),
                    TokKind::Punct if tokens[i].text == ")" => break,
                    _ => {}
                }
                i += 1;
            }
            Ok(TypeExpr::Enumeration(values))
        }
        "string" => {
            i += 1;
            let width = parse_width(tokens, &mut i);
            Ok(TypeExpr::Simple(SimpleType::String(width)))
        }
        "binary" => {
            i += 1;
            let width = parse_width(tokens, &mut i);
            Ok(TypeExpr::Simple(SimpleType::Binary(width)))
        }
        "integer" => Ok(TypeExpr::Simple(SimpleType::Integer)),
        "real" => Ok(TypeExpr::Simple(SimpleType::Real)),
        "number" => Ok(TypeExpr::Simple(SimpleType::Number)),
        "boolean" => Ok(TypeExpr::Simple(SimpleType::Boolean)),
        "logical" => Ok(TypeExpr::Simple(SimpleType::Logical)),
        "generic" => Ok(TypeExpr::Simple(SimpleType::Generic)),
        "generic_entity" => Ok(TypeExpr::Simple(SimpleType::GenericEntity)),
        _ => Ok(TypeExpr::Named(head)),
    }
}

fn parse_width(tokens: &[Token], i: &mut usize) -> Option<u32> {
    if *i < tokens.len() && tokens[*i].text == "(" {
        *i += 1;
        let width = tokens.get(*i).and_then(|t| t.text.parse().ok());
        while *i < tokens.len() && tokens[*i].text != ")" {
            *i += 1;
        }
        if *i < tokens.len() {
            *i += 1;
        }
        width
    } else {
        None
    }
}

fn named_alt(tokens: &[Token]) -> Option<String> {
    let mut last = None;
    for t in tokens {
        if let TokKind::Ident = t.kind {
            last = Some(t.text.clone());
        }
    }
    last
}

#[derive(Clone, Debug)]
struct FlatAttr {
    name: String,
    ty: TypeExpr,
    derived: bool,
    optional: bool,
    decl: String,
}

fn flatten(
    name: &str,
    entities: &BTreeMap<String, EntityDef>,
    memo: &mut BTreeMap<String, Vec<FlatAttr>>,
    stack: &mut BTreeSet<String>,
) -> Result<Vec<FlatAttr>, String> {
    if let Some(v) = memo.get(name) {
        return Ok(v.clone());
    }
    if !stack.insert(name.to_string()) {
        return Err(format!("inheritance cycle at {name}"));
    }
    let e = entities
        .get(name)
        .ok_or_else(|| format!("unknown entity {name}"))?;
    let mut out: Vec<FlatAttr> = Vec::new();
    for s in &e.supertypes {
        if let Some(parent) = entities.get(s) {
            let _ = parent;
            for a in flatten(s, entities, memo, stack)? {
                if !out.iter().any(|x| x.decl == a.decl) {
                    out.push(a);
                }
            }
        }
    }
    for a in &e.attrs {
        let decl = format!("{name}.{}", a.name);
        if a.redeclared {
            if let Some(slot) = out.iter_mut().find(|x| x.name == a.name) {
                *slot = FlatAttr {
                    name: a.name.clone(),
                    ty: a.ty.clone(),
                    derived: false,
                    optional: a.optional,
                    decl,
                };
            } else {
                out.push(FlatAttr {
                    name: a.name.clone(),
                    ty: a.ty.clone(),
                    derived: false,
                    optional: a.optional,
                    decl,
                });
            }
        } else {
            out.push(FlatAttr {
                name: a.name.clone(),
                ty: a.ty.clone(),
                derived: false,
                optional: a.optional,
                decl,
            });
        }
    }
    for d in &e.derived {
        if let Some(slot) = out.iter_mut().find(|x| &x.name == d) {
            slot.derived = true;
        }
    }
    stack.remove(name);
    memo.insert(name.to_string(), out.clone());
    Ok(out)
}

#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum ResolvedType {
    Entity(String),
    Select {
        name: Option<String>,
        alternatives: Vec<(String, u32)>,
    },
    Enumeration {
        name: Option<String>,
        values: Vec<String>,
    },
    Simple(SimpleType),
    Aggregate {
        name: Option<String>,
        element: u32,
        min: Option<u32>,
        max: Option<u32>,
        unique: bool,
    },
    Unknown(String),
}

struct TypeTable {
    types: Vec<ResolvedType>,
    index: BTreeMap<String, u32>,
}

impl TypeTable {
    fn new() -> Self {
        Self {
            types: Vec::new(),
            index: BTreeMap::new(),
        }
    }

    fn intern(&mut self, ty: ResolvedType, key: String) -> u32 {
        if let Some(i) = self.index.get(&key) {
            return *i;
        }
        let i = self.types.len() as u32;
        self.types.push(ty);
        self.index.insert(key, i);
        i
    }
}

fn resolve_type(
    expr: &TypeExpr,
    type_name: Option<&str>,
    entities: &BTreeMap<String, EntityDef>,
    types: &BTreeMap<String, TypeDef>,
    table: &mut TypeTable,
    stack: &mut BTreeSet<String>,
) -> Result<u32, String> {
    match expr {
        TypeExpr::Named(name) => {
            if entities.contains_key(name) {
                let key = format!("entity:{name}");
                return Ok(table.intern(ResolvedType::Entity(name.clone()), key));
            }
            if let Some(def) = types.get(name) {
                if !stack.insert(name.clone()) {
                    let key = format!("unknown:{name}");
                    return Ok(table.intern(ResolvedType::Unknown(name.clone()), key));
                }
                let r = resolve_type(&def.ty, Some(name), entities, types, table, stack);
                stack.remove(name);
                return r;
            }
            let key = format!("unknown:{name}");
            Ok(table.intern(ResolvedType::Unknown(name.clone()), key))
        }
        TypeExpr::Select(alts) => {
            let mut resolved = Vec::new();
            for alt in alts {
                let idx = resolve_type(
                    &TypeExpr::Named(alt.clone()),
                    Some(alt),
                    entities,
                    types,
                    table,
                    stack,
                )?;
                resolved.push((alt.clone(), idx));
            }
            let key = format!(
                "select:{}:{}",
                type_name.unwrap_or(""),
                resolved
                    .iter()
                    .map(|(n, i)| format!("{n}={i}"))
                    .collect::<Vec<_>>()
                    .join("|")
            );
            Ok(table.intern(
                ResolvedType::Select {
                    name: type_name.map(str::to_string),
                    alternatives: resolved,
                },
                key,
            ))
        }
        TypeExpr::Enumeration(values) => {
            let key = format!("enum:{}:{}", type_name.unwrap_or(""), values.join(","));
            Ok(table.intern(
                ResolvedType::Enumeration {
                    name: type_name.map(str::to_string),
                    values: values.clone(),
                },
                key,
            ))
        }
        TypeExpr::Simple(s) => {
            let key = format!("simple:{s:?}");
            Ok(table.intern(ResolvedType::Simple(*s), key))
        }
        TypeExpr::Aggregate {
            kind,
            min,
            max,
            unique,
            element,
        } => {
            let element = resolve_type(element, type_name, entities, types, table, stack)?;
            let key = format!(
                "agg:{}:{}:{}:{:?}:{:?}:{}:{}",
                type_name.unwrap_or(""),
                kind,
                min.map(|v| v.to_string()).unwrap_or_default(),
                max.map(|v| v.to_string()).unwrap_or_default(),
                unique,
                element,
                ""
            );
            Ok(table.intern(
                ResolvedType::Aggregate {
                    name: type_name.map(str::to_string),
                    element,
                    min: *min,
                    max: *max,
                    unique: *unique,
                },
                key,
            ))
        }
    }
}

fn emit_schema(
    out: &mut String,
    schema_name: &str,
    entities: &[EntityDef],
    types: &[TypeDef],
) -> Result<(), String> {
    let entity_map: BTreeMap<String, EntityDef> = entities
        .iter()
        .map(|e| (e.name.clone(), e.clone()))
        .collect();
    let type_map: BTreeMap<String, TypeDef> =
        types.iter().map(|t| (t.name.clone(), t.clone())).collect();
    let mut memo = BTreeMap::new();
    let mut flat = BTreeMap::new();
    for e in entities {
        let mut stack = BTreeSet::new();
        flat.insert(
            e.name.clone(),
            flatten(&e.name, &entity_map, &mut memo, &mut stack)?,
        );
    }
    let mut table = TypeTable::new();
    let mut attr_types = BTreeMap::new();
    for e in entities {
        for a in &flat[&e.name] {
            let mut stack = BTreeSet::new();
            let idx = resolve_type(&a.ty, None, &entity_map, &type_map, &mut table, &mut stack)?;
            attr_types.insert(format!("{}.{}", e.name, a.name), idx);
        }
    }
    let mut sorted: Vec<&EntityDef> = entities.iter().collect();
    sorted.sort_by(|a, b| a.name.cmp(&b.name));
    let entity_index: BTreeMap<String, u16> = sorted
        .iter()
        .enumerate()
        .map(|(i, e)| (e.name.clone(), i as u16))
        .collect();
    let mut ancestors: BTreeMap<String, Vec<u16>> = BTreeMap::new();
    for e in &sorted {
        let mut set = BTreeSet::new();
        let mut stack: Vec<String> = e.supertypes.clone();
        while let Some(s) = stack.pop() {
            if let Some(idx) = entity_index.get(&s) {
                set.insert(*idx);
                if let Some(parent) = entity_map.get(&s) {
                    stack.extend(parent.supertypes.clone());
                }
            }
        }
        ancestors.insert(e.name.clone(), set.into_iter().collect());
    }

    let prefix = schema_name.to_ascii_uppercase();
    let types_name = format!("TYPES_{prefix}");
    let entities_name = format!("ENTITIES_{prefix}");
    writeln!(out, "static {types_name}: &[SchemaType] = &[").unwrap();
    for ty in &table.types {
        match ty {
            ResolvedType::Entity(name) => {
                writeln!(out, "    SchemaType::Entity({name:?}),").unwrap();
            }
            ResolvedType::Select { name, alternatives } => {
                write!(out, "    SchemaType::Select {{ name: ").unwrap();
                match name {
                    Some(n) => write!(out, "Some({n:?})").unwrap(),
                    None => write!(out, "None").unwrap(),
                }
                write!(out, ", alternatives: &[").unwrap();
                for (alt_name, idx) in alternatives {
                    write!(
                        out,
                        "SchemaSelectAlternative {{ name: {alt_name:?}, ty: {idx} }}, "
                    )
                    .unwrap();
                }
                writeln!(out, "] }},").unwrap();
            }
            ResolvedType::Enumeration { name, values } => {
                write!(out, "    SchemaType::Enumeration {{ name: ").unwrap();
                match name {
                    Some(n) => write!(out, "Some({n:?})").unwrap(),
                    None => write!(out, "None").unwrap(),
                }
                write!(out, ", values: &[").unwrap();
                for v in values {
                    write!(out, "{v:?}, ").unwrap();
                }
                writeln!(out, "] }},").unwrap();
            }
            ResolvedType::Simple(s) => {
                writeln!(out, "    SchemaType::Simple(SimpleType::{s:?}),").unwrap();
            }
            ResolvedType::Aggregate {
                name,
                element,
                min,
                max,
                unique,
            } => {
                write!(out, "    SchemaType::Aggregate {{ name: ").unwrap();
                match name {
                    Some(n) => write!(out, "Some({n:?})").unwrap(),
                    None => write!(out, "None").unwrap(),
                }
                write!(out, ", element: {element}, min: ").unwrap();
                match min {
                    Some(v) => write!(out, "Some({v})").unwrap(),
                    None => write!(out, "None").unwrap(),
                }
                write!(out, ", max: ").unwrap();
                match max {
                    Some(v) => write!(out, "Some({v})").unwrap(),
                    None => write!(out, "None").unwrap(),
                }
                writeln!(out, ", unique: {unique} }},").unwrap();
            }
            ResolvedType::Unknown(name) => {
                writeln!(out, "    SchemaType::Unknown({name:?}),").unwrap();
            }
        }
    }
    writeln!(out, "];").unwrap();

    writeln!(out, "static {entities_name}: &[SchemaEntity] = &[").unwrap();
    for e in &sorted {
        let attrs = &flat[&e.name];
        let own: Vec<&FlatAttr> = e
            .attrs
            .iter()
            .filter(|a| !a.redeclared)
            .map(|a| {
                attrs
                    .iter()
                    .find(|f| f.name == a.name)
                    .unwrap_or_else(|| panic!("missing own attr {}", a.name))
            })
            .collect();
        write!(
            out,
            "    SchemaEntity {{ name: {:?}, is_abstract: {}, where_rules: &[",
            e.name, e.is_abstract
        )
        .unwrap();
        for rule in &e.where_rules {
            write!(
                out,
                "SchemaWhereRule {{ label: {:?}, expression: {:?} }},",
                rule.label, rule.expression
            )
            .unwrap();
        }
        write!(out, "], ").unwrap();
        write!(out, "attributes: &[").unwrap();
        for a in attrs {
            let ty = attr_types[&format!("{}.{}", e.name, a.name)];
            write!(
                out,
                "SchemaAttribute {{ name: {:?}, ty: {ty}, optional: {}, derived: {} }},",
                a.name, a.optional, a.derived
            )
            .unwrap();
        }
        write!(out, "], own_attributes: &[").unwrap();
        for a in own {
            let ty = attr_types[&format!("{}.{}", e.name, a.name)];
            write!(
                out,
                "SchemaAttribute {{ name: {:?}, ty: {ty}, optional: {}, derived: false }},",
                a.name, a.optional
            )
            .unwrap();
        }
        write!(out, "], supertypes: &[").unwrap();
        for s in &e.supertypes {
            if let Some(i) = entity_index.get(s) {
                write!(out, "{i}, ").unwrap();
            }
        }
        write!(out, "], ancestors: &[").unwrap();
        for a in &ancestors[&e.name] {
            write!(out, "{a}, ").unwrap();
        }
        writeln!(out, "] }},").unwrap();
    }
    writeln!(out, "];").unwrap();
    writeln!(
        out,
        "pub static {prefix}: Schema = Schema {{ name: {schema_name:?}, entities: {entities_name}, types: {types_name} }};"
    )
    .unwrap();
    Ok(())
}

pub fn run(args: &[String]) -> Result<(), String> {
    let mut ap214 = None;
    let mut ap242 = None;
    let mut out_path = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--ap214" => {
                i += 1;
                ap214 = args.get(i).cloned();
            }
            "--ap242" => {
                i += 1;
                ap242 = args.get(i).cloned();
            }
            "--out" => {
                i += 1;
                out_path = args.get(i).cloned();
            }
            other => {
                return Err(format!("unknown argument: {other}"));
            }
        }
        i += 1;
    }
    let (Some(ap214), Some(ap242), Some(out_path)) = (ap214, ap242, out_path) else {
        return Err("usage: cargo xtask gen-step-schema --ap214 <AP214.exp> --ap242 <AP242.exp> --out <schema_data.rs>".to_string());
    };
    let (name214, entities214, types214) = match parse_schema(Path::new(&ap214)) {
        Ok(v) => v,
        Err(e) => return Err(format!("AP214: {e}")),
    };
    let (name242, entities242, types242) = match parse_schema(Path::new(&ap242)) {
        Ok(v) => v,
        Err(e) => return Err(format!("AP242: {e}")),
    };
    let mut out = String::new();
    out.push_str("//! Generated by `cargo xtask gen-step-schema`; do not edit.\n");
    out.push_str("#![allow(clippy::all)]\n#![allow(missing_docs)]\n\n");
    out.push_str("use super::{Schema, SchemaAttribute, SchemaEntity, SchemaSelectAlternative, SchemaType, SchemaWhereRule, SimpleType};\n\n");
    emit_schema(&mut out, &name214, &entities214, &types214)
        .map_err(|e| format!("AP214 emit: {e}"))?;
    out.push('\n');
    emit_schema(&mut out, &name242, &entities242, &types242)
        .map_err(|e| format!("AP242 emit: {e}"))?;
    std::fs::write(&out_path, out).map_err(|e| format!("write {out_path}: {e}"))?;
    // The workspace fmt gate covers generated files too.
    let status = std::process::Command::new("rustfmt")
        .arg("--edition")
        .arg("2024")
        .arg(&out_path)
        .status()
        .map_err(|e| format!("run rustfmt: {e}"))?;
    if !status.success() {
        return Err("rustfmt failed on the generated schema data".to_string());
    }
    println!(
        "wrote {} ({} AP214 entities, {} AP242 entities)",
        out_path,
        entities214.len(),
        entities242.len()
    );
    Ok(())
}
