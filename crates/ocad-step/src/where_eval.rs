//! Scoped evaluation of EXPRESS WHERE rules.
//!
//! The evaluator covers the decidable subset used by the generated schema
//! tables: attribute chains, `EXISTS`, `SIZEOF`, `TYPEOF`, `HIINDEX`,
//! `LOINDEX`, comparisons, `IN`, `AND`/`OR`/`NOT`, list literals, entity-id
//! literals and a small set of schema-local functions. `QUERY`, `USEDIN`,
//! other function calls and derived-attribute values are reported as unknown
//! instead of being guessed.

use std::collections::BTreeSet;

use crate::geom::MappedFile;
use crate::parser::Param;
use crate::schema::{Schema, SchemaEntity, SchemaType, SelectIndex};

/// Result of evaluating one WHERE rule.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Outcome {
    /// The rule holds.
    True,
    /// The rule is false for this instance.
    False,
    /// The rule uses constructs outside the scoped evaluator.
    Unknown,
}

/// One reference from an entity attribute to a target entity.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Usage {
    /// Referencing entity id.
    pub entity: u64,
    /// Referencing entity keyword.
    pub keyword: &'static str,
    /// Referencing attribute name.
    pub attr: &'static str,
}

/// Inverse reference index: target id to referencing usages.
pub(crate) type InverseIndex = std::collections::BTreeMap<u64, Vec<Usage>>;

/// Builds the inverse reference index used by `USEDIN`.
pub(crate) fn build_inverse(schema: &Schema, file: &MappedFile) -> InverseIndex {
    let mut index = InverseIndex::new();
    for (id, entity) in &file.entities {
        if file.complex_groups.contains_key(id) {
            continue;
        }
        let Some(schema_entity) = schema.entity(&entity.keyword) else {
            continue;
        };
        for (attr, param) in schema_entity.attributes.iter().zip(&entity.params) {
            let mut refs = Vec::new();
            collect_refs(param, &mut refs);
            for target in refs {
                index.entry(target).or_default().push(Usage {
                    entity: *id,
                    keyword: schema_entity.name,
                    attr: attr.name,
                });
            }
        }
    }
    for (id, groups) in &file.complex_groups {
        for (keyword, params) in groups {
            let Some(schema_entity) = schema.entity(keyword) else {
                continue;
            };
            for (attr, param) in schema_entity.attributes.iter().zip(params) {
                let mut refs = Vec::new();
                collect_refs(param, &mut refs);
                for target in refs {
                    index.entry(target).or_default().push(Usage {
                        entity: *id,
                        keyword: schema_entity.name,
                        attr: attr.name,
                    });
                }
            }
        }
    }
    index
}

fn collect_refs(param: &Param, out: &mut Vec<u64>) {
    match param {
        Param::Reference(id) => out.push(*id),
        Param::List(items) => {
            for item in items {
                collect_refs(item, out);
            }
        }
        Param::Typed(_, inner) => collect_refs(inner, out),
        _ => {}
    }
}

/// Per-group view of one complex entity instance.
pub(crate) struct ComplexView<'a> {
    /// Group keyword, group parameters and schema entity.
    pub groups: Vec<(&'a str, &'a [Param], &'a SchemaEntity)>,
}

/// Evaluates one WHERE rule expression against one simple entity instance.
#[allow(clippy::too_many_arguments)]
pub(crate) fn evaluate(
    schema: &Schema,
    file: &MappedFile,
    inverse: &InverseIndex,
    selects: &SelectIndex,
    entity_id: u64,
    entity: &SchemaEntity,
    params: &[Param],
    complex: Option<&ComplexView<'_>>,
    expression: &str,
) -> Outcome {
    let tokens = tokenize(expression);
    let mut parser = Parser { tokens, pos: 0 };
    let Some(ast) = parser.parse_expr() else {
        return Outcome::Unknown;
    };
    if parser.pos != parser.tokens.len() {
        return Outcome::Unknown;
    }
    let ctx = Ctx {
        schema,
        file,
        inverse,
        selects,
        entity_id,
        entity,
        params,
        complex,
        vars: std::collections::BTreeMap::new(),
    };
    match ctx.eval(&ast) {
        Value::Bool(true) => Outcome::True,
        Value::Bool(false) => Outcome::False,
        _ => Outcome::Unknown,
    }
}

#[derive(Clone, Debug, PartialEq)]
enum Tok {
    Ident(String),
    Str(String),
    Num(String),
    Punct(char),
}

fn tokenize(text: &str) -> Vec<Tok> {
    let chars: Vec<char> = text.chars().collect();
    let mut out = Vec::new();
    let mut i = 0;
    while i < chars.len() {
        let c = chars[i];
        if c.is_whitespace() {
            i += 1;
            continue;
        }
        if c == '\'' {
            let mut s = String::new();
            i += 1;
            while i < chars.len() {
                if chars[i] == '\'' {
                    if i + 1 < chars.len() && chars[i + 1] == '\'' {
                        s.push('\'');
                        i += 2;
                    } else {
                        i += 1;
                        break;
                    }
                } else {
                    s.push(chars[i]);
                    i += 1;
                }
            }
            out.push(Tok::Str(s));
            continue;
        }
        if c.is_ascii_alphabetic() || c == '_' {
            let start = i;
            i += 1;
            while i < chars.len() && (chars[i].is_ascii_alphanumeric() || chars[i] == '_') {
                i += 1;
            }
            out.push(Tok::Ident(
                chars[start..i]
                    .iter()
                    .collect::<String>()
                    .to_ascii_lowercase(),
            ));
            continue;
        }
        if c.is_ascii_digit() {
            let start = i;
            i += 1;
            while i < chars.len() && (chars[i].is_ascii_digit() || chars[i] == '.') {
                i += 1;
            }
            if i < chars.len() && (chars[i] == 'e' || chars[i] == 'E') {
                i += 1;
                if i < chars.len() && (chars[i] == '+' || chars[i] == '-') {
                    i += 1;
                }
                while i < chars.len() && chars[i].is_ascii_digit() {
                    i += 1;
                }
            }
            out.push(Tok::Num(chars[start..i].iter().collect()));
            continue;
        }
        if c == '<' && i + 1 < chars.len() && chars[i + 1] == '=' {
            out.push(Tok::Punct('<'));
            out.push(Tok::Punct('='));
            i += 2;
            continue;
        }
        if c == '>' && i + 1 < chars.len() && chars[i + 1] == '=' {
            out.push(Tok::Punct('>'));
            out.push(Tok::Punct('='));
            i += 2;
            continue;
        }
        if c == '<' && i + 1 < chars.len() && chars[i + 1] == '>' {
            out.push(Tok::Punct('<'));
            out.push(Tok::Punct('>'));
            i += 2;
            continue;
        }
        out.push(Tok::Punct(c));
        i += 1;
    }
    out
}

#[derive(Clone, Debug)]
enum Expr {
    Or(Box<Expr>, Box<Expr>),
    And(Box<Expr>, Box<Expr>),
    Not(Box<Expr>),
    Compare(CmpOp, Box<Expr>, Box<Expr>),
    In(Box<Expr>, Box<Expr>),
    Exists(Box<Expr>),
    Sizeof(Box<Expr>),
    Typeof(Box<Expr>),
    Hiindex(Box<Expr>),
    Loindex(Box<Expr>),
    Query {
        var: String,
        collection: Box<Expr>,
        predicate: Box<Expr>,
    },
    Usedin(Box<Expr>, String),
    Xor(Box<Expr>, Box<Expr>),
    Sub(Box<Expr>, Box<Expr>),
    Add(Box<Expr>, Box<Expr>),
    Mul(Box<Expr>, Box<Expr>),
    Div(Box<Expr>, Box<Expr>),
    BagToSet(Box<Expr>),
    ListToSet(Box<Expr>),
    UsingRepresentations(Box<Expr>),
    UsingItems {
        item: Box<Expr>,
        checked: Box<Expr>,
    },
    DimensionalExponents(Vec<Expr>),
    DeriveDimensionalExponents(Box<Expr>),
    DimensionsForSiUnit(Box<Expr>),
    ValidUnits(Box<Expr>),
    ValidMeasureValue(Box<Expr>),
    ValidCalendarDate(Box<Expr>),
    ValidTime(Box<Expr>),
    LeapYear(Box<Expr>),
    GetPropertyDefinitionRepresentations(Box<Expr>),
    GetShapeAspectPropertyDefinitionRepresentations(Box<Expr>),
    GetShapeAspects(Box<Expr>),
    MemberOf(Box<Expr>, Box<Expr>),
    SpaceDimension(Box<Expr>),
    ItemInContext(Box<Expr>, Box<Expr>),
    ListFaceLoops(Box<Expr>),
    MixedLoopTypeSet(Box<Expr>),
    MsbShells(Box<Expr>),
    DotProduct(Box<Expr>, Box<Expr>),
    AssociatedSurface(Box<Expr>),
    PathHeadToTail(Box<Expr>),
    NmsfSurfaceCheck(Box<Expr>),
    NmsfCurveCheck(Box<Expr>),
    AdvancedFaceProperties(Box<Expr>),
    CrossProduct(Box<Expr>, Box<Expr>),
    ConstraintsParamBSpline([Box<Expr>; 5]),
    AcyclicMappedRepresentation(Box<Expr>, Box<Expr>),
    ConstraintsShellModel(Box<Expr>),
    CurveWeightsPositive(Box<Expr>),
    ValueRangeWr1(Box<Expr>),
    ValueRangeWr2(Box<Expr>),
    ValueRangeWr3(Box<Expr>),
    CcDesignCorrelation(Box<Expr>),
    Member {
        base: Box<Expr>,
        name: String,
    },
    Attr {
        names: Vec<String>,
        indices: Vec<Expr>,
    },
    Value(Value),
    List(Vec<Expr>),
    Call,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CmpOp {
    Eq,
    Ne,
    Lt,
    Le,
    Gt,
    Ge,
    /// `:=:` instance identity.
    SameAs,
    /// `:<>:` instance inequality.
    NotSameAs,
}

#[derive(Clone, Debug, PartialEq)]
enum Value {
    Bool(bool),
    Int(i64),
    Real(f64),
    Str(String),
    Enum(String),
    Ref(u64),
    List(Vec<Value>),
    /// A computed vector (cross product): direction ratios and magnitude,
    /// standing in for a vector instance.
    Vector(Vec<f64>, f64),
    Unset,
    Derived,
    Unknown,
}

struct Parser {
    tokens: Vec<Tok>,
    pos: usize,
}

impl Parser {
    fn peek(&self) -> Option<&Tok> {
        self.tokens.get(self.pos)
    }

    fn next(&mut self) -> Option<Tok> {
        let t = self.tokens.get(self.pos).cloned();
        if t.is_some() {
            self.pos += 1;
        }
        t
    }

    fn eat_ident(&mut self, name: &str) -> bool {
        if matches!(self.peek(), Some(Tok::Ident(s)) if s == name) {
            self.pos += 1;
            true
        } else {
            false
        }
    }

    fn eat_punct(&mut self, c: char) -> bool {
        if matches!(self.peek(), Some(Tok::Punct(x)) if *x == c) {
            self.pos += 1;
            true
        } else {
            false
        }
    }

    fn parse_expr(&mut self) -> Option<Expr> {
        self.parse_or()
    }

    fn parse_or(&mut self) -> Option<Expr> {
        let mut left = self.parse_xor()?;
        while self.eat_ident("or") {
            let right = self.parse_xor()?;
            left = Expr::Or(Box::new(left), Box::new(right));
        }
        Some(left)
    }

    fn parse_xor(&mut self) -> Option<Expr> {
        let mut left = self.parse_and()?;
        while self.eat_ident("xor") {
            let right = self.parse_and()?;
            left = Expr::Xor(Box::new(left), Box::new(right));
        }
        Some(left)
    }

    fn parse_and(&mut self) -> Option<Expr> {
        let mut left = self.parse_compare()?;
        while self.eat_ident("and") {
            let right = self.parse_compare()?;
            left = Expr::And(Box::new(left), Box::new(right));
        }
        Some(left)
    }

    fn parse_compare(&mut self) -> Option<Expr> {
        let left = self.parse_additive()?;
        if let Some(op) = self.parse_cmp_op() {
            let right = self.parse_additive()?;
            return Some(Expr::Compare(op, Box::new(left), Box::new(right)));
        }
        if self.eat_ident("in") {
            let right = self.parse_additive()?;
            return Some(Expr::In(Box::new(left), Box::new(right)));
        }
        Some(left)
    }

    fn parse_additive(&mut self) -> Option<Expr> {
        let mut left = self.parse_multiplicative()?;
        loop {
            if self.eat_punct('-') {
                let right = self.parse_multiplicative()?;
                left = Expr::Sub(Box::new(left), Box::new(right));
            } else if self.eat_punct('+') {
                let right = self.parse_multiplicative()?;
                left = Expr::Add(Box::new(left), Box::new(right));
            } else {
                break;
            }
        }
        Some(left)
    }

    fn parse_multiplicative(&mut self) -> Option<Expr> {
        let mut left = self.parse_unary()?;
        loop {
            if self.eat_punct('*') {
                let right = self.parse_unary()?;
                left = Expr::Mul(Box::new(left), Box::new(right));
            } else if self.eat_punct('/') {
                let right = self.parse_unary()?;
                left = Expr::Div(Box::new(left), Box::new(right));
            } else {
                break;
            }
        }
        Some(left)
    }

    fn parse_cmp_op(&mut self) -> Option<CmpOp> {
        match self.peek() {
            Some(Tok::Punct(':')) => {
                self.pos += 1;
                if self.eat_punct('=') && self.eat_punct(':') {
                    Some(CmpOp::SameAs)
                } else if self.eat_punct('<') && self.eat_punct('>') && self.eat_punct(':') {
                    Some(CmpOp::NotSameAs)
                } else {
                    None
                }
            }
            Some(Tok::Punct('=')) => {
                self.pos += 1;
                Some(CmpOp::Eq)
            }
            Some(Tok::Punct('<')) => {
                self.pos += 1;
                if self.eat_punct('=') {
                    Some(CmpOp::Le)
                } else if self.eat_punct('>') {
                    Some(CmpOp::Ne)
                } else {
                    Some(CmpOp::Lt)
                }
            }
            Some(Tok::Punct('>')) => {
                self.pos += 1;
                if self.eat_punct('=') {
                    Some(CmpOp::Ge)
                } else {
                    Some(CmpOp::Gt)
                }
            }
            _ => None,
        }
    }

    fn parse_unary(&mut self) -> Option<Expr> {
        if self.eat_ident("not") {
            return Some(Expr::Not(Box::new(self.parse_unary()?)));
        }
        self.parse_primary()
    }

    fn parse_primary(&mut self) -> Option<Expr> {
        let mut expr = self.parse_primary_inner()?;
        // Postfix member access on computed values, e.g. the magnitude of a
        // cross product result.
        while self.eat_punct('.') {
            let name = match self.next() {
                Some(Tok::Ident(name)) => name,
                _ => return None,
            };
            expr = Expr::Member {
                base: Box::new(expr),
                name,
            };
        }
        Some(expr)
    }

    fn parse_primary_inner(&mut self) -> Option<Expr> {
        match self.next()? {
            Tok::Str(s) => Some(Expr::Value(Value::Str(s))),
            Tok::Num(n) => Some(Expr::Value(parse_number(&n))),
            Tok::Punct('(') => {
                let e = self.parse_expr()?;
                self.eat_punct(')');
                Some(e)
            }
            Tok::Punct('[') => {
                let mut items = Vec::new();
                while !self.eat_punct(']') {
                    items.push(self.parse_expr()?);
                    if self.eat_punct(',') {
                        continue;
                    }
                    self.eat_punct(']');
                    break;
                }
                Some(Expr::List(items))
            }
            Tok::Punct('-') => match self.next()? {
                Tok::Num(n) => Some(Expr::Value(parse_negative(&n))),
                _ => None,
            },
            Tok::Punct('{') => {
                let low = self.parse_additive()?;
                let low_op = match self.next()? {
                    Tok::Punct('<') if self.eat_punct('=') => CmpOp::Le,
                    Tok::Punct('<') => CmpOp::Lt,
                    _ => return None,
                };
                let mid = self.parse_additive()?;
                let high_op = match self.next()? {
                    Tok::Punct('<') if self.eat_punct('=') => CmpOp::Le,
                    Tok::Punct('<') => CmpOp::Lt,
                    _ => return None,
                };
                let high = self.parse_additive()?;
                self.eat_punct('}');
                Some(Expr::And(
                    Box::new(Expr::Compare(low_op, Box::new(low), Box::new(mid.clone()))),
                    Box::new(Expr::Compare(high_op, Box::new(mid), Box::new(high))),
                ))
            }
            Tok::Punct('#') => match self.next()? {
                Tok::Num(n) => n.parse::<u64>().ok().map(|id| Expr::Value(Value::Ref(id))),
                _ => None,
            },
            Tok::Ident(name) => match name.as_str() {
                "true" => Some(Expr::Value(Value::Bool(true))),
                "false" => Some(Expr::Value(Value::Bool(false))),
                "unknown" => Some(Expr::Value(Value::Unknown)),
                "exists" => {
                    self.eat_punct('(');
                    let e = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::Exists(Box::new(e)))
                }
                "sizeof" => {
                    self.eat_punct('(');
                    let e = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::Sizeof(Box::new(e)))
                }
                "typeof" => {
                    self.eat_punct('(');
                    let e = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::Typeof(Box::new(e)))
                }
                "hiindex" => {
                    self.eat_punct('(');
                    let e = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::Hiindex(Box::new(e)))
                }
                "loindex" => {
                    self.eat_punct('(');
                    let e = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::Loindex(Box::new(e)))
                }
                "xor" => {
                    self.eat_punct('(');
                    let left = self.parse_expr()?;
                    if !self.eat_punct(',') {
                        return None;
                    }
                    let right = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::Xor(Box::new(left), Box::new(right)))
                }
                "list_to_set" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::ListToSet(Box::new(value)))
                }
                "item_in_context" => {
                    self.eat_punct('(');
                    let item = self.parse_expr()?;
                    if !self.eat_punct(',') {
                        return None;
                    }
                    let context = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::ItemInContext(Box::new(item), Box::new(context)))
                }
                "list_face_loops" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::ListFaceLoops(Box::new(value)))
                }
                "mixed_loop_type_set" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::MixedLoopTypeSet(Box::new(value)))
                }
                "msb_shells" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::MsbShells(Box::new(value)))
                }
                "dot_product" => {
                    self.eat_punct('(');
                    let left = self.parse_expr()?;
                    if !self.eat_punct(',') {
                        return None;
                    }
                    let right = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::DotProduct(Box::new(left), Box::new(right)))
                }
                "associated_surface" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::AssociatedSurface(Box::new(value)))
                }
                "path_head_to_tail" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::PathHeadToTail(Box::new(value)))
                }
                "nmsf_surface_check" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::NmsfSurfaceCheck(Box::new(value)))
                }
                "nmsf_curve_check" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::NmsfCurveCheck(Box::new(value)))
                }
                "advanced_face_properties" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::AdvancedFaceProperties(Box::new(value)))
                }
                "cross_product" => {
                    self.eat_punct('(');
                    let left = self.parse_expr()?;
                    if !self.eat_punct(',') {
                        return None;
                    }
                    let right = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::CrossProduct(Box::new(left), Box::new(right)))
                }
                "constraints_param_b_spline" => {
                    self.eat_punct('(');
                    let mut args = Vec::new();
                    for i in 0..5 {
                        if i > 0 && !self.eat_punct(',') {
                            return None;
                        }
                        args.push(Box::new(self.parse_expr()?));
                    }
                    self.eat_punct(')');
                    let [a, b, c, d, e] = args.try_into().ok()?;
                    Some(Expr::ConstraintsParamBSpline([a, b, c, d, e]))
                }
                "acyclic_mapped_representation" => {
                    self.eat_punct('(');
                    let parents = self.parse_expr()?;
                    if !self.eat_punct(',') {
                        return None;
                    }
                    let children = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::AcyclicMappedRepresentation(
                        Box::new(parents),
                        Box::new(children),
                    ))
                }
                "constraints_geometry_shell_based_surface_model" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::ConstraintsShellModel(Box::new(value)))
                }
                "curve_weights_positive" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::CurveWeightsPositive(Box::new(value)))
                }
                "value_range_wr1" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::ValueRangeWr1(Box::new(value)))
                }
                "value_range_wr2" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::ValueRangeWr2(Box::new(value)))
                }
                "value_range_wr3" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::ValueRangeWr3(Box::new(value)))
                }
                "cc_design_person_and_organization_correlation" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::CcDesignCorrelation(Box::new(value)))
                }
                "msf_surface_check" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    // The AP214 manifold check is the same ladder as the
                    // AP242 non-manifold one.
                    Some(Expr::NmsfSurfaceCheck(Box::new(value)))
                }
                "msf_curve_check" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::NmsfCurveCheck(Box::new(value)))
                }
                "bag_to_set" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::BagToSet(Box::new(value)))
                }
                "member_of" => {
                    self.eat_punct('(');
                    let item = self.parse_expr()?;
                    if !self.eat_punct(',') {
                        return None;
                    }
                    let set = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::MemberOf(Box::new(item), Box::new(set)))
                }
                "space_dimension" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::SpaceDimension(Box::new(value)))
                }
                "get_property_definition_representations" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::GetPropertyDefinitionRepresentations(Box::new(value)))
                }
                "get_shape_aspect_property_definition_representations" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::GetShapeAspectPropertyDefinitionRepresentations(
                        Box::new(value),
                    ))
                }
                "get_shape_aspects" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::GetShapeAspects(Box::new(value)))
                }
                "using_representations" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::UsingRepresentations(Box::new(value)))
                }
                "using_items" => {
                    self.eat_punct('(');
                    let item = self.parse_expr()?;
                    if !self.eat_punct(',') {
                        return None;
                    }
                    let checked = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::UsingItems {
                        item: Box::new(item),
                        checked: Box::new(checked),
                    })
                }
                "dimensional_exponents" => {
                    self.eat_punct('(');
                    let mut args = Vec::new();
                    while !self.eat_punct(')') {
                        args.push(self.parse_expr()?);
                        if self.eat_punct(',') {
                            continue;
                        }
                        self.eat_punct(')');
                        break;
                    }
                    Some(Expr::DimensionalExponents(args))
                }
                "derive_dimensional_exponents" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::DeriveDimensionalExponents(Box::new(value)))
                }
                "dimensions_for_si_unit" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::DimensionsForSiUnit(Box::new(value)))
                }
                "valid_units" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::ValidUnits(Box::new(value)))
                }
                "valid_measure_value" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::ValidMeasureValue(Box::new(value)))
                }
                "valid_calendar_date" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::ValidCalendarDate(Box::new(value)))
                }
                "valid_time" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::ValidTime(Box::new(value)))
                }
                "leap_year" => {
                    self.eat_punct('(');
                    let value = self.parse_expr()?;
                    self.eat_punct(')');
                    Some(Expr::LeapYear(Box::new(value)))
                }
                "usedin" => {
                    self.eat_punct('(');
                    let target = self.parse_expr()?;
                    if !self.eat_punct(',') {
                        return None;
                    }
                    let path = match self.next()? {
                        Tok::Str(path) => path,
                        _ => return None,
                    };
                    self.eat_punct(')');
                    Some(Expr::Usedin(Box::new(target), path))
                }
                "query" => {
                    self.eat_punct('(');
                    let var = match self.next()? {
                        Tok::Ident(name) => name,
                        _ => return None,
                    };
                    if !self.eat_punct('<') || !self.eat_punct('*') {
                        return None;
                    }
                    let mut collection_tokens = Vec::new();
                    let mut depth = 0i32;
                    while let Some(token) = self.peek().cloned() {
                        if token == Tok::Punct('|') && depth == 0 {
                            self.pos += 1;
                            break;
                        }
                        match &token {
                            Tok::Punct('(') => depth += 1,
                            Tok::Punct(')') => depth -= 1,
                            _ => {}
                        }
                        collection_tokens.push(token);
                        self.pos += 1;
                    }
                    let mut predicate_tokens = Vec::new();
                    let mut depth = 1i32;
                    while let Some(token) = self.next() {
                        match &token {
                            Tok::Punct('(') => {
                                depth += 1;
                                predicate_tokens.push(token);
                            }
                            Tok::Punct(')') => {
                                depth -= 1;
                                if depth == 0 {
                                    break;
                                }
                                predicate_tokens.push(token);
                            }
                            _ => predicate_tokens.push(token),
                        }
                    }
                    let mut collection_parser = Parser {
                        tokens: collection_tokens,
                        pos: 0,
                    };
                    let collection = collection_parser.parse_expr()?;
                    if collection_parser.pos != collection_parser.tokens.len() {
                        return None;
                    }
                    let mut predicate_parser = Parser {
                        tokens: predicate_tokens,
                        pos: 0,
                    };
                    let predicate = predicate_parser.parse_expr()?;
                    if predicate_parser.pos != predicate_parser.tokens.len() {
                        return None;
                    }
                    Some(Expr::Query {
                        var,
                        collection: Box::new(collection),
                        predicate: Box::new(predicate),
                    })
                }
                _ => {
                    if matches!(self.peek(), Some(Tok::Punct('('))) {
                        self.pos += 1;
                        let mut args = Vec::new();
                        while !self.eat_punct(')') {
                            args.push(self.parse_expr()?);
                            if self.eat_punct(',') {
                                continue;
                            }
                            self.eat_punct(')');
                            break;
                        }
                        let _ = (name, args);
                        Some(Expr::Call)
                    } else {
                        Some(self.parse_chain(name))
                    }
                }
            },
            _ => None,
        }
    }

    fn parse_chain(&mut self, first: String) -> Expr {
        let mut names = vec![first];
        let mut indices = Vec::new();
        loop {
            if self.eat_punct('.') || self.eat_punct('\\') {
                match self.next() {
                    Some(Tok::Ident(name)) => names.push(name),
                    _ => break,
                }
            } else if self.eat_punct('[') {
                if let Some(index) = self.parse_expr() {
                    indices.push(index);
                }
                self.eat_punct(']');
            } else {
                break;
            }
        }
        Expr::Attr { names, indices }
    }
}

fn parse_number(text: &str) -> Value {
    if let Ok(i) = text.parse::<i64>() {
        Value::Int(i)
    } else if let Ok(f) = text.parse::<f64>() {
        Value::Real(f)
    } else {
        Value::Unknown
    }
}

fn parse_negative(text: &str) -> Value {
    if let Ok(i) = text.parse::<i64>() {
        Value::Int(-i)
    } else if let Ok(f) = text.parse::<f64>() {
        Value::Real(-f)
    } else {
        Value::Unknown
    }
}

struct Ctx<'a> {
    schema: &'a Schema,
    file: &'a MappedFile,
    inverse: &'a InverseIndex,
    selects: &'a SelectIndex,
    entity_id: u64,
    entity: &'a SchemaEntity,
    params: &'a [Param],
    complex: Option<&'a ComplexView<'a>>,
    vars: std::collections::BTreeMap<String, Value>,
}

impl Ctx<'_> {
    fn eval(&self, expr: &Expr) -> Value {
        match expr {
            Expr::Or(a, b) => tri_or(self.eval(a), self.eval(b)),
            Expr::And(a, b) => tri_and(self.eval(a), self.eval(b)),
            Expr::Not(a) => match self.eval(a) {
                Value::Bool(v) => Value::Bool(!v),
                _ => Value::Unknown,
            },
            Expr::Compare(op, a, b) => compare(*op, self.eval(a), self.eval(b)),
            Expr::In(a, b) => {
                let left = self.eval(a);
                if matches!(left, Value::Unknown | Value::Derived | Value::Unset) {
                    return Value::Unknown;
                }
                let right = self.eval(b);
                match right {
                    Value::List(items) => Value::Bool(items.iter().any(|x| values_equal(&left, x))),
                    _ => Value::Unknown,
                }
            }
            Expr::Exists(a) => match self.eval(a) {
                Value::Unset => Value::Bool(false),
                Value::Derived | Value::Unknown => Value::Unknown,
                _ => Value::Bool(true),
            },
            Expr::Sizeof(a) => match self.eval(a) {
                Value::List(items) => Value::Int(items.len() as i64),
                Value::Str(s) => Value::Int(s.chars().count() as i64),
                _ => Value::Unknown,
            },
            Expr::Typeof(a) => self.typeof_value(a),
            Expr::Hiindex(a) => match self.eval(a) {
                Value::List(items) => items.last().cloned().unwrap_or(Value::Unknown),
                _ => Value::Unknown,
            },
            Expr::Loindex(a) => match self.eval(a) {
                Value::List(items) => items.first().cloned().unwrap_or(Value::Unknown),
                _ => Value::Unknown,
            },
            Expr::Query {
                var,
                collection,
                predicate,
            } => {
                let Value::List(items) = self.eval(collection) else {
                    return Value::Unknown;
                };
                let mut matched = Vec::new();
                let mut unknown = false;
                for item in items {
                    let mut vars = self.vars.clone();
                    vars.insert(var.clone(), item.clone());
                    let ctx = Ctx {
                        schema: self.schema,
                        file: self.file,
                        inverse: self.inverse,
                        selects: self.selects,
                        entity_id: self.entity_id,
                        entity: self.entity,
                        params: self.params,
                        complex: self.complex,
                        vars,
                    };
                    match ctx.eval(predicate) {
                        Value::Bool(true) => matched.push(item),
                        Value::Bool(false) => {}
                        _ => unknown = true,
                    }
                }
                if unknown {
                    Value::Unknown
                } else {
                    Value::List(matched)
                }
            }
            Expr::Usedin(target, path) => self.usedin(target, path),
            Expr::Xor(a, b) => match (self.eval(a), self.eval(b)) {
                (Value::Bool(a), Value::Bool(b)) => Value::Bool(a != b),
                _ => Value::Unknown,
            },
            Expr::Add(a, b) => match (self.eval(a), self.eval(b)) {
                (Value::List(left), Value::List(right)) => {
                    let mut out = left;
                    for item in right {
                        if !out.iter().any(|existing| values_equal(existing, &item)) {
                            out.push(item);
                        }
                    }
                    Value::List(out)
                }
                (Value::Str(left), Value::Str(right)) => Value::Str(format!("{left}{right}")),
                (Value::Int(left), Value::Int(right)) => Value::Int(left + right),
                (Value::Int(left), Value::Real(right)) => Value::Real(left as f64 + right),
                (Value::Real(left), Value::Int(right)) => Value::Real(left + right as f64),
                (Value::Real(left), Value::Real(right)) => Value::Real(left + right),
                _ => Value::Unknown,
            },
            Expr::Sub(a, b) => match (self.eval(a), self.eval(b)) {
                (Value::List(left), Value::List(right)) => Value::List(
                    left.into_iter()
                        .filter(|item| !right.iter().any(|other| values_equal(item, other)))
                        .collect(),
                ),
                (Value::Int(left), Value::Int(right)) => Value::Int(left - right),
                (Value::Int(left), Value::Real(right)) => Value::Real(left as f64 - right),
                (Value::Real(left), Value::Int(right)) => Value::Real(left - right as f64),
                (Value::Real(left), Value::Real(right)) => Value::Real(left - right),
                _ => Value::Unknown,
            },
            Expr::Mul(a, b) => match (self.eval(a), self.eval(b)) {
                (Value::List(left), Value::List(right)) => Value::List(
                    left.into_iter()
                        .filter(|item| right.iter().any(|other| values_equal(item, other)))
                        .collect(),
                ),
                (Value::Int(left), Value::Int(right)) => Value::Int(left * right),
                (Value::Int(left), Value::Real(right)) => Value::Real(left as f64 * right),
                (Value::Real(left), Value::Int(right)) => Value::Real(left * right as f64),
                (Value::Real(left), Value::Real(right)) => Value::Real(left * right),
                _ => Value::Unknown,
            },
            Expr::Div(a, b) => match (self.eval(a), self.eval(b)) {
                (Value::Int(left), Value::Int(right)) if right != 0 => {
                    Value::Real(left as f64 / right as f64)
                }
                (Value::Int(left), Value::Real(right)) if right != 0.0 => {
                    Value::Real(left as f64 / right)
                }
                (Value::Real(left), Value::Int(right)) if right != 0 => {
                    Value::Real(left / right as f64)
                }
                (Value::Real(left), Value::Real(right)) if right != 0.0 => {
                    Value::Real(left / right)
                }
                _ => Value::Unknown,
            },
            Expr::ListToSet(value) => match self.eval(value) {
                Value::List(items) => {
                    let mut out = Vec::new();
                    for item in items {
                        if !out.iter().any(|existing| values_equal(existing, &item)) {
                            out.push(item);
                        }
                    }
                    Value::List(out)
                }
                _ => Value::Unknown,
            },
            Expr::ItemInContext(item, context) => match (self.eval(item), self.eval(context)) {
                (Value::Ref(item), Value::Ref(context)) => {
                    Value::Bool(self.item_in_context(item, context, &mut BTreeSet::new()))
                }
                _ => Value::Unknown,
            },
            Expr::ListFaceLoops(value) => match self.eval(value) {
                Value::Ref(face) => {
                    let Value::List(bounds) = self.ref_attr(face, "bounds") else {
                        return Value::Unknown;
                    };
                    let mut out = Vec::new();
                    for bound in bounds {
                        let Value::Ref(bound) = bound else {
                            return Value::Unknown;
                        };
                        match self.ref_attr(bound, "bound") {
                            Value::Ref(loop_) => {
                                if !out
                                    .iter()
                                    .any(|existing| values_equal(existing, &Value::Ref(loop_)))
                                {
                                    out.push(Value::Ref(loop_));
                                }
                            }
                            _ => return Value::Unknown,
                        }
                    }
                    Value::List(out)
                }
                _ => Value::Unknown,
            },
            Expr::MixedLoopTypeSet(value) => match self.eval(value) {
                Value::List(items) if items.len() <= 1 => Value::Bool(false),
                Value::List(items) => {
                    let Some(first_poly) = items.first().and_then(|item| match item {
                        Value::Ref(id) => Some(self.instance_is_subtype(*id, "poly_loop")),
                        _ => None,
                    }) else {
                        return Value::Unknown;
                    };
                    let mut mixed = false;
                    for item in &items {
                        let Value::Ref(id) = item else {
                            return Value::Unknown;
                        };
                        if self.instance_is_subtype(*id, "poly_loop") != first_poly {
                            mixed = true;
                            break;
                        }
                    }
                    Value::Bool(mixed)
                }
                _ => Value::Unknown,
            },
            Expr::MsbShells(value) => match self.eval(value) {
                Value::Ref(brep) => {
                    let Value::Ref(outer) = self.ref_attr(brep, "outer") else {
                        return Value::Unknown;
                    };
                    let mut out = vec![Value::Ref(outer)];
                    if self.instance_is_subtype(brep, "brep_with_voids") {
                        match self.ref_attr(brep, "voids") {
                            Value::List(voids) => {
                                for void in voids {
                                    if !out.iter().any(|existing| values_equal(existing, &void)) {
                                        out.push(void);
                                    }
                                }
                            }
                            Value::Unset => {}
                            _ => return Value::Unknown,
                        }
                    }
                    Value::List(out)
                }
                _ => Value::Unknown,
            },
            Expr::DotProduct(a, b) => {
                let (left, right) = (self.eval(a), self.eval(b));
                if matches!(left, Value::Unset | Value::Derived | Value::Unknown)
                    || matches!(right, Value::Unset | Value::Derived | Value::Unknown)
                {
                    return Value::Unknown;
                }
                let (Some(left), Some(right)) = (
                    self.direction_ratios_of(&left),
                    self.direction_ratios_of(&right),
                ) else {
                    return Value::Unknown;
                };
                if left.len() != right.len() {
                    return Value::Unknown;
                }
                let (Some(left), Some(right)) = (normalise_vec(&left), normalise_vec(&right))
                else {
                    return Value::Unknown;
                };
                Value::Real(dot3(&left, &right))
            }
            Expr::AssociatedSurface(value) => match self.eval(value) {
                Value::Ref(id) if self.instance_is_subtype(id, "pcurve") => {
                    match self.ref_attr(id, "basis_surface") {
                        Value::Ref(basis) => Value::Ref(basis),
                        _ => Value::Unknown,
                    }
                }
                Value::Ref(id) => Value::Ref(id),
                _ => Value::Unknown,
            },
            Expr::PathHeadToTail(value) => match self.eval(value) {
                Value::Ref(path) => match self.path_head_to_tail(path) {
                    Some(ok) => Value::Bool(ok),
                    None => Value::Unknown,
                },
                _ => Value::Unknown,
            },
            Expr::NmsfSurfaceCheck(value) => match self.eval(value) {
                Value::Ref(surf) => match self.nmsf_surface_check(surf, &mut Vec::new()) {
                    Some(ok) => Value::Bool(ok),
                    None => Value::Unknown,
                },
                _ => Value::Unknown,
            },
            Expr::NmsfCurveCheck(value) => match self.eval(value) {
                Value::Ref(cv) => match self.nmsf_curve_check(cv, &mut Vec::new()) {
                    Some(ok) => Value::Bool(ok),
                    None => Value::Unknown,
                },
                _ => Value::Unknown,
            },
            Expr::AdvancedFaceProperties(value) => match self.eval(value) {
                Value::Ref(face) => Value::Bool(self.advanced_face_properties(face)),
                _ => Value::Unknown,
            },
            Expr::CrossProduct(a, b) => {
                let (left, right) = (self.eval(a), self.eval(b));
                let (Some(left), Some(right)) = (
                    self.direction_ratios_of(&left),
                    self.direction_ratios_of(&right),
                ) else {
                    return Value::Unknown;
                };
                // The reference rejects 2D operands; normalise both inputs
                // first and propagate their zero-magnitude failure.
                if left.len() == 2 || right.len() == 2 || left.len() != right.len() {
                    return Value::Unknown;
                }
                let (Some(left), Some(right)) = (normalise_vec(&left), normalise_vec(&right))
                else {
                    return Value::Unknown;
                };
                let ratios = cross3(&left, &right);
                let magnitude = dot3(&ratios, &ratios).sqrt();
                Value::Vector(ratios, magnitude)
            }
            Expr::ConstraintsParamBSpline([degree, up_knots, up_cp, knot_mult, knots]) => {
                let (Some(degree), Some(up_knots), Some(up_cp)) = (
                    self.integer_of(degree),
                    self.integer_of(up_knots),
                    self.integer_of(up_cp),
                ) else {
                    return Value::Unknown;
                };
                let (Value::List(mult), Value::List(knots)) =
                    (self.eval(knot_mult), self.eval(knots))
                else {
                    return Value::Unknown;
                };
                let mult: Option<Vec<i64>> = mult
                    .iter()
                    .map(|v| match v {
                        Value::Int(v) => Some(*v),
                        _ => None,
                    })
                    .collect();
                let knots: Option<Vec<f64>> = knots
                    .iter()
                    .map(|v| match v {
                        Value::Real(v) => Some(*v),
                        Value::Int(v) => Some(*v as f64),
                        _ => None,
                    })
                    .collect();
                let (Some(mult), Some(knots)) = (mult, knots) else {
                    return Value::Unknown;
                };
                // Indices are 1-based in the reference; bail when the file
                // lists are too short to verify.
                let up_knots = up_knots as usize;
                if mult.len() < up_knots || knots.len() < up_knots {
                    return Value::Unknown;
                }
                let sum: i64 = mult[..up_knots].iter().sum();
                if degree < 1
                    || (up_knots as i64) < 2
                    || up_cp < degree
                    || sum != degree + up_cp + 2
                {
                    return Value::Bool(false);
                }
                if mult[0] < 1 || mult[0] > degree + 1 {
                    return Value::Bool(false);
                }
                let mut previous_knot = knots[0];
                for (i, m) in mult.iter().enumerate().take(up_knots).skip(1) {
                    let knot = knots[i];
                    if *m < 1 || knot <= previous_knot {
                        return Value::Bool(false);
                    }
                    let last = i + 1 == up_knots;
                    if (!last && *m > degree) || (last && *m > degree + 1) {
                        return Value::Bool(false);
                    }
                    previous_knot = knot;
                }
                Value::Bool(true)
            }
            Expr::AcyclicMappedRepresentation(parents, children) => {
                let Value::List(parent_list) = self.eval(parents) else {
                    return Value::Unknown;
                };
                let Value::List(child_list) = self.eval(children) else {
                    return Value::Unknown;
                };
                let mut parent_set = BTreeSet::new();
                for parent in &parent_list {
                    let Value::Ref(id) = parent else {
                        return Value::Unknown;
                    };
                    parent_set.insert(*id);
                }
                let children: Vec<u64> = child_list
                    .iter()
                    .filter_map(|v| match v {
                        Value::Ref(id) => Some(*id),
                        _ => None,
                    })
                    .collect();
                match self.acyclic_mapped_representation(&parent_set, &children, 0) {
                    Some(ok) => Value::Bool(ok),
                    None => Value::Unknown,
                }
            }
            Expr::ConstraintsShellModel(value) => match self.eval(value) {
                Value::Ref(model) => {
                    let Value::List(boundaries) = self.ref_attr(model, "sbsm_boundary") else {
                        return Value::Unknown;
                    };
                    for boundary in &boundaries {
                        let Value::Ref(id) = boundary else {
                            return Value::Unknown;
                        };
                        if !self.instance_is_subtype(*id, "open_shell")
                            && !self.instance_is_subtype(*id, "closed_shell")
                        {
                            return Value::Bool(false);
                        }
                    }
                    Value::Bool(true)
                }
                _ => Value::Unknown,
            },
            Expr::CurveWeightsPositive(value) => match self.eval(value) {
                Value::Ref(id) => match self.ref_attr(id, "weights_data") {
                    Value::List(items) => {
                        for item in &items {
                            match item {
                                Value::Real(v) if *v > 0.0 => {}
                                Value::Int(v) if *v > 0 => {}
                                Value::Real(_) | Value::Int(_) => return Value::Bool(false),
                                _ => return Value::Unknown,
                            }
                        }
                        Value::Bool(true)
                    }
                    _ => Value::Unknown,
                },
                _ => Value::Unknown,
            },
            Expr::ValueRangeWr1(value) => {
                let items = self.compound_items(value);
                match items {
                    Some(items) => {
                        let is_measure =
                            |id: u64| self.instance_is_subtype(id, "measure_representation_item");
                        let is_value =
                            |id: u64| self.instance_is_subtype(id, "value_representation_item");
                        Value::Bool(
                            items.len() == 2
                                && (items.iter().all(|id| is_measure(*id))
                                    || items.iter().all(|id| is_value(*id))),
                        )
                    }
                    None => Value::Unknown,
                }
            }
            Expr::ValueRangeWr2(value) => {
                let items = self.compound_items(value);
                match items {
                    Some(items) => {
                        let named = |label: &str| {
                            items
                                .iter()
                                .filter(|id| {
                                    matches!(self.ref_attr(**id, "name"), Value::Str(s) if s == label)
                                })
                                .count()
                        };
                        Value::Bool(named("upper limit") == 1 && named("lower limit") == 1)
                    }
                    None => Value::Unknown,
                }
            }
            Expr::ValueRangeWr3(value) => {
                let items = self.compound_items(value);
                match items {
                    Some(items) => {
                        let measure: Vec<u64> = items
                            .iter()
                            .filter(|id| {
                                self.instance_is_subtype(**id, "measure_representation_item")
                            })
                            .copied()
                            .collect();
                        let units_equal = |a: u64, b: u64| {
                            matches!(
                                (self.ref_attr(a, "unit_component"), self.ref_attr(b, "unit_component")),
                                (Value::Ref(x), Value::Ref(y)) if x == y
                            )
                        };
                        let paired = measure
                            .iter()
                            .filter(|a| measure.iter().any(|b| *b != **a && units_equal(**a, *b)))
                            .count();
                        Value::Bool(paired == 2)
                    }
                    None => Value::Unknown,
                }
            }
            Expr::CcDesignCorrelation(value) => match self.eval(value) {
                Value::Ref(id) => {
                    let Value::Str(role) = self.ref_attr(
                        match self.ref_attr(id, "role") {
                            Value::Ref(role) => role,
                            _ => return Value::Unknown,
                        },
                        "name",
                    ) else {
                        return Value::Unknown;
                    };
                    let allowed: &[&str] = match role.as_str() {
                        "request_recipient" => &["change_request", "start_request"],
                        "initiator" => &["change_request", "start_request", "start_work", "change"],
                        "creator" => &["product_definition_formation", "product_definition"],
                        "part_supplier" | "design_supplier" => &["product_definition_formation"],
                        "design_owner" => &["product"],
                        "configuration_manager" => &["configuration_item"],
                        "contractor" => &["contract"],
                        "classification_officer" => &["security_classification"],
                        _ => {
                            return Value::Bool(true);
                        }
                    };
                    let Value::List(items) = self.ref_attr(id, "items") else {
                        return Value::Unknown;
                    };
                    let mut valid = 0usize;
                    for item in &items {
                        let Value::Ref(item) = item else {
                            return Value::Unknown;
                        };
                        let matches = allowed
                            .iter()
                            .filter(|name| self.instance_is_subtype(*item, name))
                            .count();
                        if matches == 1 {
                            valid += 1;
                        }
                    }
                    Value::Bool(valid == items.len())
                }
                _ => Value::Unknown,
            },
            Expr::Member { base, name } => match self.eval(base) {
                Value::Ref(id) => self.ref_attr(id, name),
                Value::Vector(ratios, magnitude) => match name.as_str() {
                    "magnitude" => Value::Real(magnitude),
                    "orientation" => Value::List(ratios.iter().map(|v| Value::Real(*v)).collect()),
                    _ => Value::Unknown,
                },
                _ => Value::Unknown,
            },
            Expr::BagToSet(value) => match self.eval(value) {
                Value::List(items) => {
                    let mut out: Vec<Value> = Vec::new();
                    for item in items {
                        if !out.iter().any(|existing| values_equal(existing, &item)) {
                            out.push(item);
                        }
                    }
                    if out.is_empty() {
                        Value::Unknown
                    } else {
                        Value::List(out)
                    }
                }
                _ => Value::Unknown,
            },
            Expr::GetPropertyDefinitionRepresentations(value) => {
                self.property_definition_representations(value, false)
            }
            Expr::GetShapeAspectPropertyDefinitionRepresentations(value) => {
                self.property_definition_representations(value, true)
            }
            Expr::GetShapeAspects(value) => self.shape_aspects(value),
            Expr::MemberOf(item, set) => {
                let item = self.eval(item);
                match self.eval(set) {
                    Value::List(items) => {
                        Value::Bool(items.iter().any(|other| values_equal(&item, other)))
                    }
                    _ => Value::Unknown,
                }
            }
            Expr::SpaceDimension(value) => match self.eval(value) {
                Value::Ref(representation) => match self.ref_attr(representation, "context") {
                    Value::Ref(context) => self.ref_attr(context, "coordinate_space_dimension"),
                    _ => Value::Unknown,
                },
                _ => Value::Unknown,
            },
            Expr::UsingRepresentations(value) => match self.eval(value) {
                Value::Ref(target) => {
                    let mut out = BTreeSet::new();
                    for id in self.usedin_refs(target, "representation", "items") {
                        out.insert(id);
                    }
                    for id in self.using_items(target, &BTreeSet::new()) {
                        out.extend(self.usedin_refs(id, "representation", "items"));
                    }
                    if out.is_empty() {
                        Value::Unknown
                    } else {
                        Value::List(out.into_iter().map(Value::Ref).collect())
                    }
                }
                _ => Value::Unknown,
            },
            Expr::DimensionalExponents(args) => {
                let mut out = Vec::with_capacity(args.len());
                for arg in args {
                    match self.eval(arg) {
                        Value::Int(value) => out.push(Value::Real(value as f64)),
                        Value::Real(value) => out.push(Value::Real(value)),
                        _ => return Value::Unknown,
                    }
                }
                Value::List(out)
            }
            Expr::DeriveDimensionalExponents(value) => match self.eval(value) {
                Value::Ref(target) => self.derive_dimensional_exponents(target),
                _ => Value::Unknown,
            },
            Expr::DimensionsForSiUnit(value) => {
                let name = match self.eval(value) {
                    Value::Enum(name) => name,
                    _ => return Value::Unknown,
                };
                match dimensional_exponents_for_si_unit(&name) {
                    Some(exponents) => real_exponents(exponents),
                    None => Value::Unknown,
                }
            }
            Expr::ValidUnits(value) => match self.eval(value) {
                Value::Ref(target) => self.valid_units(target),
                _ => Value::Unknown,
            },
            Expr::ValidMeasureValue(value) => match self.eval(value) {
                Value::Real(value) => Value::Bool(value > 0.0),
                Value::Int(value) => Value::Bool(value > 0),
                Value::Unset | Value::Derived | Value::Unknown => Value::Unknown,
                _ => Value::Bool(true),
            },
            Expr::ValidCalendarDate(value) => match self.eval(value) {
                Value::Ref(target) => self.valid_calendar_date(target),
                _ => Value::Unknown,
            },
            Expr::ValidTime(value) => match self.eval(value) {
                Value::Ref(target) => self.valid_time(target),
                _ => Value::Unknown,
            },
            Expr::LeapYear(value) => match self.eval(value) {
                Value::Int(year) => Value::Bool(leap_year(year)),
                _ => Value::Unknown,
            },
            Expr::UsingItems { item, checked } => match self.eval(item) {
                Value::Ref(target) => {
                    let checked = match self.eval(checked) {
                        Value::List(items) => items
                            .into_iter()
                            .filter_map(|item| match item {
                                Value::Ref(id) => Some(id),
                                _ => None,
                            })
                            .collect::<BTreeSet<_>>(),
                        _ => BTreeSet::new(),
                    };
                    let out = self.using_items(target, &checked);
                    if out.is_empty() {
                        Value::Unknown
                    } else {
                        Value::List(out.into_iter().map(Value::Ref).collect())
                    }
                }
                _ => Value::Unknown,
            },
            Expr::Attr { names, indices } => self.resolve_attr(names, indices),
            Expr::Value(v) => v.clone(),
            Expr::List(items) => Value::List(items.iter().map(|x| self.eval(x)).collect()),
            Expr::Call => Value::Unknown,
        }
    }

    fn usedin_refs(&self, target: u64, entity_type: &str, attr: &str) -> Vec<u64> {
        let Some(expected) = self.schema.entity(entity_type) else {
            return Vec::new();
        };
        let mut out = BTreeSet::new();
        if let Some(usages) = self.inverse.get(&target) {
            for usage in usages {
                if usage.attr == attr
                    && self
                        .schema
                        .entity(usage.keyword)
                        .is_some_and(|actual| self.schema.is_subtype(actual, expected))
                {
                    out.insert(usage.entity);
                }
            }
        }
        out.into_iter().collect()
    }

    fn derive_dimensional_exponents(&self, target: u64) -> Value {
        if self.instance_is_subtype(target, "derived_unit") {
            let Value::List(elements) = self.ref_attr(target, "elements") else {
                return Value::Unknown;
            };
            let mut out = [0.0f64; 7];
            for element in elements {
                let Value::Ref(element) = element else {
                    return Value::Unknown;
                };
                let Value::Real(exponent) = self.ref_attr(element, "exponent") else {
                    return Value::Unknown;
                };
                let Value::Ref(unit) = self.ref_attr(element, "unit") else {
                    return Value::Unknown;
                };
                let Value::List(exponents) = self.derive_dimensional_exponents(unit) else {
                    return Value::Unknown;
                };
                if exponents.len() != 7 {
                    return Value::Unknown;
                }
                for (axis, weight) in exponents.iter().enumerate() {
                    let Value::Real(weight) = weight else {
                        return Value::Unknown;
                    };
                    out[axis] += exponent * weight;
                }
            }
            return real_exponents(out);
        }
        if self.instance_is_subtype(target, "si_unit") {
            let Value::Enum(name) = self.ref_attr(target, "name") else {
                return Value::Unknown;
            };
            return dimensional_exponents_for_si_unit(&name)
                .map(real_exponents)
                .unwrap_or(Value::Unknown);
        }
        if self.file.entities.contains_key(&target) {
            match self.ref_attr(target, "dimensions") {
                Value::Ref(exponents) => self
                    .dimensional_exponents_value(exponents)
                    .unwrap_or(Value::Unknown),
                _ => Value::Unknown,
            }
        } else {
            Value::Unknown
        }
    }

    fn dimensional_exponents_value(&self, target: u64) -> Option<Value> {
        let entity = self.file.entities.get(&target)?;
        let schema_entity = self.schema.entity(&entity.keyword)?;
        let mut out = Vec::with_capacity(schema_entity.attributes.len());
        for attr in schema_entity.attributes {
            match self.ref_attr(target, attr.name) {
                Value::Int(value) => out.push(Value::Real(value as f64)),
                Value::Real(value) => out.push(Value::Real(value)),
                _ => return None,
            }
        }
        (out.len() == 7).then_some(Value::List(out))
    }

    fn valid_units(&self, target: u64) -> Value {
        let Value::Ref(unit) = self.ref_attr(target, "unit_component") else {
            return Value::Unknown;
        };
        let Value::List(actual) = self.derive_dimensional_exponents(unit) else {
            return Value::Unknown;
        };
        let Some(typed_name) = self.ref_typed_name(target, "value_component") else {
            return Value::Unknown;
        };
        let Some(expected) = expected_unit_dimensions(&typed_name) else {
            return Value::Unknown;
        };
        Value::Bool(values_equal(
            &real_exponents(expected),
            &Value::List(actual),
        ))
    }

    fn valid_calendar_date(&self, target: u64) -> Value {
        let Value::Int(year) = self.ref_attr(target, "year_component") else {
            return Value::Unknown;
        };
        let Value::Int(day) = self.ref_attr(target, "day_component") else {
            return Value::Unknown;
        };
        let Value::Int(month) = self.ref_attr(target, "month_component") else {
            return Value::Unknown;
        };
        let max_day = match month {
            4 | 6 | 9 | 11 => 30,
            2 if leap_year(year) => 29,
            2 => 28,
            _ => 31,
        };
        Value::Bool((1..=max_day).contains(&day))
    }

    fn valid_time(&self, target: u64) -> Value {
        match self.ref_attr(target, "second_component") {
            Value::Unset => Value::Bool(true),
            Value::Derived | Value::Unknown => Value::Unknown,
            _ => match self.ref_attr(target, "minute_component") {
                Value::Unset => Value::Bool(false),
                Value::Derived | Value::Unknown => Value::Unknown,
                _ => Value::Bool(true),
            },
        }
    }

    fn instance_is_subtype(&self, target: u64, base: &str) -> bool {
        let Some(base_entity) = self.schema.entity(base) else {
            return false;
        };
        if let Some(entity) = self.file.entities.get(&target) {
            return entity.keyword.split('&').any(|keyword| {
                self.schema
                    .entity(keyword)
                    .is_some_and(|actual| self.schema.is_subtype(actual, base_entity))
            });
        }
        self.file.complex_groups.get(&target).is_some_and(|groups| {
            groups.iter().any(|(keyword, _)| {
                self.schema
                    .entity(keyword)
                    .is_some_and(|actual| self.schema.is_subtype(actual, base_entity))
            })
        })
    }

    /// Whether `item` is used by a representation in `context`, directly or
    /// through intervening representation items.
    fn item_in_context(&self, item: u64, context: u64, visited: &mut BTreeSet<u64>) -> bool {
        for representation in self.usedin_refs(item, "representation", "items") {
            if self.ref_attr(representation, "context_of_items") == Value::Ref(context) {
                return true;
            }
        }
        if !visited.insert(item) {
            return false;
        }
        for id in self.using_items(item, &BTreeSet::new()) {
            for representation in self.usedin_refs(id, "representation", "items") {
                if self.ref_attr(representation, "context_of_items") == Value::Ref(context) {
                    return true;
                }
            }
            if self.item_in_context(id, context, visited) {
                return true;
            }
        }
        false
    }

    /// Whether the optional logical `self_intersect` flag is not TRUE (FALSE
    /// or UNKNOWN per the reference checks). Unreadable values count as
    /// unknown.
    fn self_intersect_not_true(&self, id: u64) -> bool {
        !matches!(self.ref_attr(id, "self_intersect"), Value::Bool(true))
    }

    fn nmsf_surface_check(&self, surf: u64, visited: &mut Vec<u64>) -> Option<bool> {
        if visited.contains(&surf) {
            return None;
        }
        visited.push(surf);
        if self.instance_is_subtype(surf, "elementary_surface") {
            return Some(true);
        }
        if self.instance_is_subtype(surf, "swept_surface") {
            let Value::Ref(curve) = self.ref_attr(surf, "swept_curve") else {
                return None;
            };
            return self.nmsf_curve_check(curve, visited);
        }
        if self.instance_is_subtype(surf, "offset_surface") && self.self_intersect_not_true(surf) {
            let Value::Ref(basis) = self.ref_attr(surf, "basis_surface") else {
                return None;
            };
            return self.nmsf_surface_check(basis, visited);
        }
        if self.instance_is_subtype(surf, "surface_replica") {
            let Value::Ref(parent) = self.ref_attr(surf, "parent_surface") else {
                return None;
            };
            return self.nmsf_surface_check(parent, visited);
        }
        if self.instance_is_subtype(surf, "b_spline_surface") && self.self_intersect_not_true(surf)
        {
            return Some(true);
        }
        Some(false)
    }

    fn nmsf_curve_check(&self, cv: u64, visited: &mut Vec<u64>) -> Option<bool> {
        if visited.contains(&cv) {
            return None;
        }
        visited.push(cv);
        // A complex curve combining a bounded/conic/replica/line/offset
        // branch is not valid in a non-manifold surface model.
        let branches = [
            "bounded_curve",
            "conic",
            "curve_replica",
            "line",
            "offset_curve_3d",
        ]
        .iter()
        .filter(|name| self.instance_is_subtype(cv, name))
        .count();
        if branches > 1 {
            return Some(false);
        }
        if self.instance_is_subtype(cv, "b_spline_curve") && self.self_intersect_not_true(cv) {
            return Some(true);
        }
        if self.instance_is_subtype(cv, "conic") || self.instance_is_subtype(cv, "line") {
            return Some(true);
        }
        if self.instance_is_subtype(cv, "curve_replica") {
            let Value::Ref(parent) = self.ref_attr(cv, "parent_curve") else {
                return None;
            };
            return self.nmsf_curve_check(parent, visited);
        }
        if self.instance_is_subtype(cv, "offset_curve_3d") && self.self_intersect_not_true(cv) {
            let Value::Ref(basis) = self.ref_attr(cv, "basis_curve") else {
                return None;
            };
            if self.instance_is_subtype(basis, "polyline") {
                return Some(false);
            }
            return self.nmsf_curve_check(basis, visited);
        }
        if self.instance_is_subtype(cv, "pcurve") {
            let Value::Ref(representation) = self.ref_attr(cv, "reference_to_curve") else {
                return None;
            };
            let Value::List(items) = self.ref_attr(representation, "items") else {
                return None;
            };
            let Some(Value::Ref(item)) = items.first() else {
                return None;
            };
            let curve_ok = self.nmsf_curve_check(*item, visited)?;
            let Value::Ref(basis) = self.ref_attr(cv, "basis_surface") else {
                return None;
            };
            let surface_ok = self.nmsf_surface_check(basis, visited)?;
            return Some(curve_ok && surface_ok);
        }
        if self.instance_is_subtype(cv, "surface_curve") {
            let Value::Ref(curve_3d) = self.ref_attr(cv, "curve_3d") else {
                return None;
            };
            if self.nmsf_curve_check(curve_3d, visited) == Some(true) {
                let Value::List(associated) = self.ref_attr(cv, "associated_geometry") else {
                    return None;
                };
                for geometry in &associated {
                    let Value::Ref(id) = geometry else {
                        return None;
                    };
                    if self.instance_is_subtype(*id, "surface")
                        && self.nmsf_surface_check(*id, visited) != Some(true)
                    {
                        return Some(false);
                    }
                    if self.instance_is_subtype(*id, "pcurve")
                        && self.nmsf_curve_check(*id, visited) != Some(true)
                    {
                        return Some(false);
                    }
                }
                return Some(true);
            }
            return Some(false);
        }
        if self.instance_is_subtype(cv, "polyline") {
            let Value::List(points) = self.ref_attr(cv, "points") else {
                return None;
            };
            return Some(points.len() >= 3);
        }
        Some(false)
    }

    fn advanced_face_properties(&self, face: u64) -> bool {
        if self.instance_is_subtype(face, "advanced_face") {
            return true;
        }
        if self.instance_is_subtype(face, "subface") {
            if let Value::Ref(parent) = self.ref_attr(face, "parent_face") {
                return self.advanced_face_properties(parent);
            }
        }
        false
    }

    fn path_head_to_tail(&self, path: u64) -> Option<bool> {
        let Value::List(edges) = self.ref_attr(path, "edge_list") else {
            return None;
        };
        let mut ends = Vec::with_capacity(edges.len());
        for edge in &edges {
            let Value::Ref(id) = edge else {
                return None;
            };
            ends.push(self.oriented_edge_ends(*id)?);
        }
        for window in ends.windows(2) {
            if window[0].1 != window[1].0 {
                return Some(false);
            }
        }
        Some(true)
    }

    /// oriented_edge start/end resolved through `edge_element` and the
    /// orientation flip (the reference derived formulas; WR1 forbids nested
    /// oriented elements).
    fn oriented_edge_ends(&self, edge: u64) -> Option<(Value, Value)> {
        let Value::Bool(orientation) = self.ref_attr(edge, "orientation") else {
            return None;
        };
        let Value::Ref(element) = self.ref_attr(edge, "edge_element") else {
            return None;
        };
        let start = self.ref_attr(element, "edge_start");
        let end = self.ref_attr(element, "edge_end");
        if matches!(start, Value::Derived | Value::Unknown)
            || matches!(end, Value::Derived | Value::Unknown)
        {
            return None;
        }
        if orientation {
            Some((start, end))
        } else {
            Some((end, start))
        }
    }

    /// Direction ratios from a direction instance or a computed ratio list.
    fn direction_ratios_of(&self, value: &Value) -> Option<Vec<f64>> {
        match value {
            Value::Ref(id) => self.instance_direction_ratios(*id),
            Value::List(items) => {
                let mut out = Vec::with_capacity(items.len());
                for item in items {
                    match item {
                        Value::Real(v) => out.push(*v),
                        Value::Int(v) => out.push(*v as f64),
                        _ => return None,
                    }
                }
                Some(out)
            }
            _ => None,
        }
    }

    fn instance_direction_ratios(&self, id: u64) -> Option<Vec<f64>> {
        let Value::List(items) = self.ref_attr(id, "direction_ratios") else {
            return None;
        };
        let mut out = Vec::with_capacity(items.len());
        for item in &items {
            match item {
                Value::Real(v) => out.push(*v),
                Value::Int(v) => out.push(*v as f64),
                _ => return None,
            }
        }
        Some(out)
    }

    /// Items of a `compound_item_definition` argument: the list itself, or
    /// a single reference as a one-element list.
    fn compound_items(&self, value: &Expr) -> Option<Vec<u64>> {
        match self.eval(value) {
            Value::List(items) => {
                let mut out = Vec::with_capacity(items.len());
                for item in &items {
                    let Value::Ref(id) = item else {
                        return None;
                    };
                    out.push(*id);
                }
                Some(out)
            }
            Value::Ref(id) => Some(vec![id]),
            _ => None,
        }
    }

    /// Reads an optional direction attribute: `Ok(None)` when the attribute
    /// is absent, `Err` when it cannot be resolved.
    fn optional_direction(&self, id: u64, name: &str) -> Result<Option<Vec<f64>>, ()> {
        match self.ref_attr(id, name) {
            Value::Ref(target) => self.instance_direction_ratios(target).ok_or(()).map(Some),
            Value::Unset => Ok(None),
            _ => Err(()),
        }
    }

    /// The derived `p` frame of an `axis2_placement_3d`, following the
    /// reference build_axes / first_proj_axis / cross_product construction.
    fn axis2_placement_3d_p(&self, placement: u64) -> Value {
        let (Ok(axis), Ok(ref_direction)) = (
            self.optional_direction(placement, "axis"),
            self.optional_direction(placement, "ref_direction"),
        ) else {
            return Value::Unknown;
        };
        // NVL(normalise(axis), default z axis).
        let d1 = match &axis {
            Some(v) => normalise_vec(v).unwrap_or_else(|| vec![0.0, 0.0, 1.0]),
            None => vec![0.0, 0.0, 1.0],
        };
        let Some(p1) = first_proj_axis(&d1, ref_direction.as_ref()) else {
            return Value::Unknown;
        };
        let Some(p2) = normalise_vec(&cross3(&d1, &p1)) else {
            return Value::Unknown;
        };
        Value::List(
            vec![p1, p2, d1]
                .into_iter()
                .map(|v| Value::List(v.into_iter().map(Value::Real).collect()))
                .collect(),
        )
    }

    /// An integer-valued expression (attribute, literal or computed).
    fn integer_of(&self, expr: &Expr) -> Option<i64> {
        match self.eval(expr) {
            Value::Int(v) => Some(v),
            _ => None,
        }
    }

    /// Derived attributes referenced by WHERE rules but not serialized in
    /// Part 21, computed per the reference DERIVE formulas.
    fn derived_attr_value(&self, entity: &str, target: u64, name: &str) -> Option<Value> {
        let count_of = |attr: &str| -> Option<Value> {
            match self.ref_attr(target, attr) {
                Value::List(items) => Some(Value::Int(items.len() as i64)),
                _ => None,
            }
        };
        let count_minus_one_of = |attr: &str| -> Option<Value> {
            match self.ref_attr(target, attr) {
                Value::List(items) => Some(Value::Int(items.len() as i64 - 1)),
                _ => None,
            }
        };
        match (entity, name) {
            ("axis2_placement_3d", "p") => Some(self.axis2_placement_3d_p(target)),
            ("b_spline_curve_with_knots", "upper_index_on_knots") => count_of("knots"),
            ("b_spline_curve_with_knots", "upper_index_on_control_points")
            | ("b_spline_curve", "upper_index_on_control_points") => {
                count_minus_one_of("control_points_list")
            }
            ("b_spline_surface_with_knots", "knot_u_upper") => count_of("u_knots"),
            ("b_spline_surface_with_knots", "knot_v_upper") => count_of("v_knots"),
            ("b_spline_surface", "u_upper") => count_minus_one_of("control_points_list"),
            ("b_spline_surface", "v_upper") => match self.ref_attr(target, "control_points_list") {
                Value::List(rows) => Some(Value::Int(
                    rows.first()
                        .and_then(|row| match row {
                            Value::List(points) => Some(points.len() as i64 - 1),
                            _ => None,
                        })
                        .unwrap_or(-1),
                )),
                _ => None,
            },
            _ => None,
        }
    }

    /// `acyclic_mapped_representation` per the reference: no mapped item in
    /// the walked item graph may map a representation from `parents`. The
    /// depth cap stands in for the reference's implicit termination on
    /// cyclic usage graphs.
    fn acyclic_mapped_representation(
        &self,
        parents: &BTreeSet<u64>,
        children: &[u64],
        depth: usize,
    ) -> Option<bool> {
        if depth > 100 {
            return None;
        }
        for child in children {
            if !self.instance_is_subtype(*child, "mapped_item") {
                continue;
            }
            let Value::Ref(source) = self.ref_attr(*child, "mapping_source") else {
                return None;
            };
            let Value::Ref(representation) = self.ref_attr(source, "mapped_representation") else {
                return None;
            };
            if parents.contains(&representation) {
                return Some(false);
            }
            let Value::List(items) = self.ref_attr(representation, "items") else {
                return None;
            };
            let mut next_items = Vec::with_capacity(items.len());
            for item in &items {
                let Value::Ref(id) = item else {
                    return None;
                };
                next_items.push(*id);
            }
            let mut next_parents = parents.clone();
            next_parents.insert(representation);
            if !self.acyclic_mapped_representation(&next_parents, &next_items, depth + 1)? {
                return Some(false);
            }
        }
        // Items that are not mapped items: walk the entities referencing
        // them and keep checking.
        for child in children {
            if self.instance_is_subtype(*child, "mapped_item") {
                continue;
            }
            let referencing: Vec<u64> = self
                .using_items(*child, &BTreeSet::new())
                .into_iter()
                .filter(|id| self.instance_is_subtype(*id, "representation_item"))
                .collect();
            if referencing.is_empty() {
                continue;
            }
            if !self.acyclic_mapped_representation(parents, &referencing, depth + 1)? {
                return Some(false);
            }
        }
        Some(true)
    }

    fn ref_typed_name(&self, target: u64, name: &str) -> Option<String> {
        if let Some(entity) = self.file.entities.get(&target) {
            let schema_entity = self.schema.entity(&entity.keyword)?;
            let index = schema_entity
                .attributes
                .iter()
                .position(|attr| attr.name == name)?;
            typed_param_name(entity.params.get(index)?).map(|name| name.to_ascii_lowercase())
        } else if let Some(groups) = self.file.complex_groups.get(&target) {
            for (keyword, params) in groups {
                let Some(schema_entity) = self.schema.entity(keyword) else {
                    continue;
                };
                if let Some(index) = schema_entity
                    .own_attributes
                    .iter()
                    .position(|attr| attr.name == name)
                {
                    return typed_param_name(params.get(index)?)
                        .map(|name| name.to_ascii_lowercase());
                }
            }
            None
        } else {
            None
        }
    }

    /// The representation items and founded items that use `target`, directly
    /// or indirectly, matching the schema-local `USING_ITEMS` function.
    fn using_items(&self, target: u64, checked: &BTreeSet<u64>) -> BTreeSet<u64> {
        let representation_item = self.schema.entity("representation_item");
        let founded_item = self.schema.entity("founded_item");
        let mut result = BTreeSet::new();
        let mut visited = checked.clone();
        visited.insert(target);
        let mut queue = std::collections::VecDeque::from([target]);
        while let Some(id) = queue.pop_front() {
            let Some(usages) = self.inverse.get(&id) else {
                continue;
            };
            for usage in usages {
                let Some(actual) = self.schema.entity(usage.keyword) else {
                    continue;
                };
                let is_item = representation_item
                    .is_some_and(|base| self.schema.is_subtype(actual, base))
                    || founded_item.is_some_and(|base| self.schema.is_subtype(actual, base));
                if is_item && visited.insert(usage.entity) {
                    result.insert(usage.entity);
                    queue.push_back(usage.entity);
                }
            }
        }
        result
    }

    fn property_definition_representations(&self, value: &Expr, shape_aspect_only: bool) -> Value {
        let Value::Ref(target) = self.eval(value) else {
            return Value::Unknown;
        };
        let pds = self.usedin_refs(target, "property_definition", "definition");
        let mut out = BTreeSet::new();
        for pd in pds {
            for pdr in self.usedin_refs(pd, "property_definition_representation", "definition") {
                if !shape_aspect_only
                    || self
                        .file
                        .entities
                        .get(&pdr)
                        .and_then(|entity| self.schema.entity(&entity.keyword))
                        .is_some_and(|entity| {
                            self.schema
                                .entity("shape_definition_representation")
                                .is_some_and(|base| self.schema.is_subtype(entity, base))
                        })
                {
                    out.insert(pdr);
                }
            }
        }
        Value::List(out.into_iter().map(Value::Ref).collect())
    }

    fn shape_aspects(&self, value: &Expr) -> Value {
        let Value::Ref(target) = self.eval(value) else {
            return Value::Unknown;
        };
        let mut out = BTreeSet::new();
        for pds in self.usedin_refs(target, "property_definition", "definition") {
            let is_product_definition_shape = self
                .file
                .entities
                .get(&pds)
                .and_then(|entity| self.schema.entity(&entity.keyword))
                .is_some_and(|entity| {
                    self.schema
                        .entity("product_definition_shape")
                        .is_some_and(|base| self.schema.is_subtype(entity, base))
                });
            if !is_product_definition_shape {
                continue;
            }
            for aspect in self.usedin_refs(pds, "shape_aspect", "of_shape") {
                out.insert(aspect);
            }
        }
        Value::List(out.into_iter().map(Value::Ref).collect())
    }

    fn usedin(&self, target: &Expr, path: &str) -> Value {
        let Value::Ref(target) = self.eval(target) else {
            return Value::Unknown;
        };
        let mut parts = path.split('.').filter(|part| !part.is_empty());
        let Some(attr) = parts.next_back() else {
            return Value::Unknown;
        };
        let Some(entity_type) = parts.next_back() else {
            return Value::Unknown;
        };
        let entity_type = entity_type.to_ascii_lowercase();
        let Some(expected) = self.schema.entity(&entity_type) else {
            return Value::Unknown;
        };
        let mut out = Vec::new();
        if let Some(usages) = self.inverse.get(&target) {
            for usage in usages {
                if usage.attr.eq_ignore_ascii_case(attr)
                    && self
                        .schema
                        .entity(usage.keyword)
                        .is_some_and(|actual| self.schema.is_subtype(actual, expected))
                {
                    out.push(Value::Ref(usage.entity));
                }
            }
        }
        Value::List(out)
    }

    fn typeof_value(&self, expr: &Expr) -> Value {
        if let Expr::Attr { names, indices } = expr {
            if names.len() == 1 && names[0] == "self" && indices.is_empty() {
                return Value::List(self.self_type_names());
            }
            let value = self.resolve_attr(names, indices);
            if let Value::Ref(target) = value {
                if let Some(entity) = self.file.entities.get(&target) {
                    return Value::List(self.entity_type_names(&entity.keyword));
                }
            }
            if let Value::List(items) = value {
                let names = self.aggregate_member_names(&items);
                if !names.is_empty() {
                    return Value::List(names);
                }
            }
        }
        Value::Unknown
    }

    /// Named aggregate types of which a list value is a member: every named
    /// aggregate whose element entity accepts all list elements.
    fn aggregate_member_names(&self, items: &[Value]) -> Vec<Value> {
        let mut out = Vec::new();
        for ty in self.schema.types.iter() {
            let SchemaType::Aggregate {
                name: Some(name),
                element,
                ..
            } = ty
            else {
                continue;
            };
            let Some(SchemaType::Entity(element_name)) = self.schema.type_at(*element) else {
                continue;
            };
            let Some(element_entity) = self.schema.entity(element_name) else {
                continue;
            };
            let all_match = !items.is_empty()
                && items.iter().all(|item| match item {
                    Value::Ref(id) => self
                        .file
                        .entities
                        .get(id)
                        .and_then(|entity| self.schema.entity(&entity.keyword))
                        .is_some_and(|actual| self.schema.is_subtype(actual, element_entity)),
                    _ => false,
                });
            if all_match {
                out.push(Value::Str((*name).to_string()));
                out.push(Value::Str(name.to_uppercase()));
                out.push(Value::Str(format!(
                    "{}.{}",
                    self.schema.name.to_uppercase(),
                    name.to_uppercase()
                )));
            }
        }
        out
    }

    fn self_type_names(&self) -> Vec<Value> {
        let names: Vec<String> = match self.complex {
            Some(complex) if !complex.groups.is_empty() => complex
                .groups
                .iter()
                .map(|(name, _, _)| name.to_ascii_lowercase())
                .collect(),
            _ => vec![self.entity.name.to_string()],
        };
        let mut out = Vec::new();
        for name in &names {
            out.extend(self.entity_type_names(name));
        }
        out
    }

    /// Type names of the instance named by `keyword`, which may be an
    /// `&`-joined complex group: each group's own name forms (even when the
    /// group is not in the schema) plus, for known groups, ancestors and the
    /// select types the group is a member of.
    fn entity_type_names(&self, keyword: &str) -> Vec<Value> {
        let mut out = Vec::new();
        for name in keyword.split('&') {
            let lower = name.to_ascii_lowercase();
            out.extend(self.type_names(&lower));
            if let Some(schema_entity) = self.schema.entity(&lower) {
                for select in self.selects.names(schema_entity.name) {
                    out.push(Value::Str((*select).to_string()));
                    out.push(Value::Str(select.to_uppercase()));
                    out.push(Value::Str(format!(
                        "{}.{}",
                        self.schema.name.to_uppercase(),
                        select.to_uppercase()
                    )));
                }
            }
        }
        out
    }

    fn type_names(&self, name: &str) -> Vec<Value> {
        let mut out = Vec::new();
        let mut names = vec![name.to_string()];
        if let Some(entity) = self.schema.entity(name) {
            names.extend(
                entity
                    .ancestors
                    .iter()
                    .map(|index| self.schema.entities[*index as usize].name.to_string()),
            );
        }
        for name in names {
            out.push(Value::Str(name.clone()));
            out.push(Value::Str(name.to_uppercase()));
            out.push(Value::Str(format!(
                "{}.{}",
                self.schema.name.to_uppercase(),
                name.to_uppercase()
            )));
        }
        out
    }

    fn resolve_attr(&self, names: &[String], indices: &[Expr]) -> Value {
        let mut names = names.to_vec();
        if names.first().map(String::as_str) == Some("self") {
            names.remove(0);
        }
        if names.len() > 1 && self.schema.entity(&names[0]).is_some() {
            names.remove(0);
        }
        if names.len() == 2
            && self
                .schema
                .enumeration_values(&names[0])
                .is_some_and(|values| values.contains(&names[1].as_str()))
        {
            return Value::Enum(names[1].clone());
        }
        let Some(first) = names.first() else {
            return Value::Ref(self.entity_id);
        };
        let mut value = if let Some(value) = self.vars.get(first) {
            value.clone()
        } else {
            self.attr_value(first)
        };
        for name in &names[1..] {
            value = match value {
                Value::Ref(target) => self.ref_attr(target, name),
                Value::Vector(ratios, magnitude) => match name.as_str() {
                    "magnitude" => Value::Real(magnitude),
                    "orientation" => Value::List(ratios.iter().map(|v| Value::Real(*v)).collect()),
                    _ => Value::Unknown,
                },
                _ => Value::Unknown,
            };
        }
        for index in indices {
            let index = match self.eval(index) {
                Value::Int(i) if i >= 1 => i as usize,
                _ => return Value::Unknown,
            };
            value = match value {
                Value::List(items) => items.get(index - 1).cloned().unwrap_or(Value::Unknown),
                _ => Value::Unknown,
            };
        }
        value
    }

    fn attr_value(&self, name: &str) -> Value {
        if let Some(complex) = self.complex {
            for (_, params, entity) in &complex.groups {
                if let Some(index) = entity.own_attributes.iter().position(|a| a.name == name) {
                    return params.get(index).map(param_value).unwrap_or(Value::Unset);
                }
            }
            // Derived attributes are not serialized; compute them from the
            // group entity that declares them.
            for (_, _, entity) in &complex.groups {
                if let Some(value) = self.derived_attr_value(entity.name, self.entity_id, name) {
                    return value;
                }
            }
        }
        let Some(attr) = self.entity.attributes.iter().find(|attr| attr.name == name) else {
            return self
                .derived_attr_value(self.entity.name, self.entity_id, name)
                .unwrap_or(Value::Unknown);
        };
        if attr.derived {
            return self
                .derived_attr_value(self.entity.name, self.entity_id, name)
                .unwrap_or(Value::Derived);
        }
        let index = self
            .entity
            .attributes
            .iter()
            .position(|a| a.name == name)
            .unwrap_or(usize::MAX);
        if index >= self.params.len() {
            return Value::Unset;
        }
        param_value(&self.params[index])
    }

    fn ref_attr(&self, target: u64, name: &str) -> Value {
        if let Some(groups) = self.file.complex_groups.get(&target) {
            for (keyword, params) in groups {
                let Some(entity) = self.schema.entity(keyword) else {
                    continue;
                };
                if let Some(index) = entity
                    .own_attributes
                    .iter()
                    .position(|attr| attr.name == name)
                {
                    return params.get(index).map(param_value).unwrap_or(Value::Unset);
                }
            }
            return Value::Unknown;
        }
        let Some(entity) = self.file.entities.get(&target) else {
            return Value::Unknown;
        };
        let Some(schema_entity) = self.schema.entity(&entity.keyword) else {
            return Value::Unknown;
        };
        // Derived attributes are not serialized and therefore absent from the
        // attribute tables; compute them from the reference formulas.
        if let Some(value) = self.derived_attr_value(schema_entity.name, target, name) {
            return value;
        }
        let Some(index) = schema_entity
            .attributes
            .iter()
            .position(|attr| attr.name == name)
        else {
            return Value::Unknown;
        };
        if schema_entity.attributes[index].derived {
            return Value::Derived;
        }
        entity
            .params
            .get(index)
            .map(param_value)
            .unwrap_or(Value::Unset)
    }
}

fn typed_param_name(param: &Param) -> Option<&str> {
    match param {
        Param::Typed(name, _) => Some(name.as_str()),
        _ => None,
    }
}

fn real_exponents(values: [f64; 7]) -> Value {
    Value::List(values.into_iter().map(Value::Real).collect())
}

fn dimensional_exponents_for_si_unit(name: &str) -> Option<[f64; 7]> {
    let exponents = match name {
        "metre" => [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        "gram" => [0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        "second" => [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
        "ampere" => [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
        "kelvin" => [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        "mole" => [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        "candela" => [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        "radian" | "steradian" => [0.0; 7],
        "hertz" => [0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0],
        "newton" => [1.0, 1.0, -2.0, 0.0, 0.0, 0.0, 0.0],
        "pascal" => [-1.0, 1.0, -2.0, 0.0, 0.0, 0.0, 0.0],
        "joule" => [2.0, 1.0, -2.0, 0.0, 0.0, 0.0, 0.0],
        "watt" => [2.0, 1.0, -3.0, 0.0, 0.0, 0.0, 0.0],
        "coulomb" => [0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0],
        "volt" => [2.0, 1.0, -3.0, -1.0, 0.0, 0.0, 0.0],
        "farad" => [-2.0, -1.0, 4.0, 1.0, 0.0, 0.0, 0.0],
        "ohm" => [2.0, 1.0, -3.0, -2.0, 0.0, 0.0, 0.0],
        "siemens" => [-2.0, -1.0, 3.0, 2.0, 0.0, 0.0, 0.0],
        "weber" => [2.0, 1.0, -2.0, -1.0, 0.0, 0.0, 0.0],
        "tesla" => [0.0, 1.0, -2.0, -1.0, 0.0, 0.0, 0.0],
        "henry" => [2.0, 1.0, -2.0, -2.0, 0.0, 0.0, 0.0],
        "degree_celsius" => [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        "lumen" => [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        "lux" => [-2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        "becquerel" => [0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0],
        "gray" | "sievert" => [2.0, 0.0, -2.0, 0.0, 0.0, 0.0, 0.0],
        _ => return None,
    };
    Some(exponents)
}

fn expected_unit_dimensions(measure_type: &str) -> Option<[f64; 7]> {
    let exponents = match measure_type {
        "length_measure" | "positive_length_measure" => [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        "mass_measure" => [0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        "time_measure" => [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
        "electric_current_measure" => [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
        "thermodynamic_temperature_measure" => [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
        "amount_of_substance_measure" => [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
        "luminous_intensity_measure" => [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
        "plane_angle_measure" | "solid_angle_measure" | "ratio_measure" => [0.0; 7],
        "area_measure" => [2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        "volume_measure" => [3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        _ => return None,
    };
    Some(exponents)
}

fn leap_year(year: i64) -> bool {
    (year % 4 == 0 && year % 100 != 0) || year % 400 == 0
}

fn param_value(param: &Param) -> Value {
    match param {
        Param::Reference(id) => Value::Ref(*id),
        Param::Int(value) => Value::Int(*value),
        Param::Real(value) => Value::Real(*value),
        Param::Str(value) => Value::Str(value.clone()),
        Param::Binary(value) => Value::Str(value.clone()),
        Param::Enumeration(value) => match value.as_str() {
            "t" | "true" => Value::Bool(true),
            "f" | "false" => Value::Bool(false),
            "u" | "unknown" => Value::Unknown,
            _ => Value::Enum(value.clone()),
        },
        Param::List(items) => Value::List(items.iter().map(param_value).collect()),
        Param::Typed(_, inner) => param_value(inner),
        Param::Unset => Value::Unset,
        Param::Derived => Value::Derived,
    }
}

fn tri_and(a: Value, b: Value) -> Value {
    match (a, b) {
        (Value::Bool(false), _) | (_, Value::Bool(false)) => Value::Bool(false),
        (Value::Bool(true), Value::Bool(true)) => Value::Bool(true),
        _ => Value::Unknown,
    }
}

fn tri_or(a: Value, b: Value) -> Value {
    match (a, b) {
        (Value::Bool(true), _) | (_, Value::Bool(true)) => Value::Bool(true),
        (Value::Bool(false), Value::Bool(false)) => Value::Bool(false),
        _ => Value::Unknown,
    }
}

/// `:=:` instance equality: identity for entity references, plain equality
/// for everything else.
fn instance_same_as(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Ref(x), Value::Ref(y)) => x == y,
        _ => values_equal(a, b),
    }
}

fn compare(op: CmpOp, a: Value, b: Value) -> Value {
    if matches!(a, Value::Unknown | Value::Derived | Value::Unset)
        || matches!(b, Value::Unknown | Value::Derived | Value::Unset)
    {
        return Value::Unknown;
    }
    match op {
        CmpOp::Eq => Value::Bool(values_equal(&a, &b)),
        CmpOp::Ne => Value::Bool(!values_equal(&a, &b)),
        CmpOp::SameAs => Value::Bool(instance_same_as(&a, &b)),
        CmpOp::NotSameAs => Value::Bool(!instance_same_as(&a, &b)),
        CmpOp::Lt | CmpOp::Le | CmpOp::Gt | CmpOp::Ge => {
            let ordering = match (&a, &b) {
                (Value::Int(x), Value::Int(y)) => x.partial_cmp(y),
                (Value::Real(x), Value::Real(y)) => x.partial_cmp(y),
                (Value::Int(x), Value::Real(y)) => (*x as f64).partial_cmp(y),
                (Value::Real(x), Value::Int(y)) => x.partial_cmp(&(*y as f64)),
                (Value::Str(x), Value::Str(y)) => Some(x.cmp(y)),
                _ => None,
            };
            match ordering {
                Some(ordering) => Value::Bool(match op {
                    CmpOp::Lt => ordering.is_lt(),
                    CmpOp::Le => ordering.is_le(),
                    CmpOp::Gt => ordering.is_gt(),
                    CmpOp::Ge => ordering.is_ge(),
                    _ => false,
                }),
                None => Value::Unknown,
            }
        }
    }
}

fn normalise_vec(v: &[f64]) -> Option<Vec<f64>> {
    let magnitude = v.iter().map(|x| x * x).sum::<f64>().sqrt();
    if magnitude > 0.0 {
        Some(v.iter().map(|x| x / magnitude).collect())
    } else {
        None
    }
}

fn dot3(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

fn cross3(a: &[f64], b: &[f64]) -> Vec<f64> {
    vec![
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn project_out(v: &[f64], axis: &[f64]) -> Vec<f64> {
    let factor = dot3(v, axis);
    v.iter().zip(axis).map(|(x, y)| x - factor * y).collect()
}

/// `first_proj_axis(z, arg)` per the reference; `arg` is the optional
/// ref_direction.
fn first_proj_axis(z: &[f64], arg: Option<&Vec<f64>>) -> Option<Vec<f64>> {
    let v = match arg {
        None => {
            if z == [1.0, 0.0, 0.0] || z == [-1.0, 0.0, 0.0] {
                vec![0.0, 1.0, 0.0]
            } else {
                vec![1.0, 0.0, 0.0]
            }
        }
        Some(v) => {
            if v.len() != 3 {
                return None;
            }
            let cross = cross3(v, z);
            if dot3(&cross, &cross) == 0.0 {
                return None;
            }
            normalise_vec(v)?
        }
    };
    normalise_vec(&project_out(&v, z))
}

fn values_equal(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Bool(x), Value::Bool(y)) => x == y,
        (Value::Int(x), Value::Int(y)) => x == y,
        (Value::Real(x), Value::Real(y)) => x == y,
        (Value::Int(x), Value::Real(y)) => (*x as f64) == *y,
        (Value::Real(x), Value::Int(y)) => *x == (*y as f64),
        (Value::Str(x), Value::Str(y)) => x == y,
        (Value::Enum(x), Value::Enum(y)) => x == y,
        (Value::Ref(x), Value::Ref(y)) => x == y,
        (Value::List(x), Value::List(y)) => {
            x.len() == y.len() && x.iter().zip(y).all(|(a, b)| values_equal(a, b))
        }
        _ => false,
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::schema::{ap214, ap242};
    use crate::test_support::parse_text;

    /// Test wrapper building the select index per call.
    #[allow(clippy::too_many_arguments)]
    fn evaluate(
        schema: &Schema,
        file: &MappedFile,
        inverse: &InverseIndex,
        entity_id: u64,
        entity: &SchemaEntity,
        params: &[Param],
        complex: Option<&ComplexView<'_>>,
        expression: &str,
    ) -> Outcome {
        let selects = SelectIndex::build(schema);
        super::evaluate(
            schema, file, inverse, &selects, entity_id, entity, params, complex, expression,
        )
    }

    #[test]
    fn get_shape_aspects_is_evaluated() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n\
             #1=PRODUCT_DEFINITION_SHAPE('','',#2);\n\
             #2=PRODUCT_DEFINITION('design','',#3,#4);\n\
             #3=PRODUCT_DEFINITION_FORMATION('','',#5);\n\
             #4=PRODUCT_DEFINITION_CONTEXT('part definition',#6,'design');\n\
             #5=PRODUCT('p','n','',(#7));\n\
             #6=APPLICATION_CONTEXT('core');\n\
             #7=PRODUCT_CONTEXT('',#6,'mechanical');\n\
             #8=SHAPE_ASPECT('','',#1,.T.);\n\
             ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let schema = ap214();
        let entity = schema.entity("product_definition").unwrap();
        let params = &file.entities.get(&2).unwrap().params;
        let inverse = build_inverse(schema, &file);
        assert_eq!(
            evaluate(
                schema,
                &file,
                &inverse,
                2,
                entity,
                params,
                None,
                "sizeof(get_shape_aspects(self)) = 1"
            ),
            Outcome::True
        );
    }

    #[test]
    fn using_items_and_representations_follow_reference_chains() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n\
             #1=CARTESIAN_POINT('',(0.,0.,0.));\n\
             #2=DIRECTION('',(0.,0.,1.));\n\
             #3=DIRECTION('',(1.,0.,0.));\n\
             #4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n\
             #5=PLANE('',#4);\n\
             #6=SHAPE_REPRESENTATION('',(#5),#7);\n\
             #7=GEOMETRIC_REPRESENTATION_CONTEXT(3);\n\
             ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let schema = ap214();
        let entity = schema.entity("cartesian_point").unwrap();
        let params = &file.entities.get(&1).unwrap().params;
        let inverse = build_inverse(schema, &file);
        assert_eq!(
            evaluate(
                schema,
                &file,
                &inverse,
                1,
                entity,
                params,
                None,
                "sizeof(using_items(#1,[])) = 2"
            ),
            Outcome::True
        );
        assert_eq!(
            evaluate(
                schema,
                &file,
                &inverse,
                1,
                entity,
                params,
                None,
                "#5 in using_items(#1,[])"
            ),
            Outcome::True
        );
        assert_eq!(
            evaluate(
                schema,
                &file,
                &inverse,
                1,
                entity,
                params,
                None,
                "#6 in using_representations(#1)"
            ),
            Outcome::True
        );
    }

    #[test]
    fn geometric_context_and_topology_functions_are_evaluated() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n\
             #1=REPRESENTATION_CONTEXT('ctx','');\n\
             #2=REPRESENTATION('rep',(#3),#1);\n\
             #3=ADVANCED_FACE('face',(#4),#11,.T.);\n\
             #4=FACE_BOUND('',#5,.T.);\n\
             #5=EDGE_LOOP('',(#6));\n\
             #6=ORIENTED_EDGE('','',#7,.T.);\n\
             #7=EDGE_CURVE('','#8','#8',#9,.T.);\n\
             #8=VERTEX_POINT('',#10);\n\
             #9=LINE('',#12,VECTOR('',#13,1.));\n\
             #10=CARTESIAN_POINT('',(0.,0.,0.));\n\
             #11=PLANE('',#14);\n\
             #12=CARTESIAN_POINT('',(0.,0.,0.));\n\
             #13=DIRECTION('',(1.,0.,0.));\n\
             #14=AXIS2_PLACEMENT_3D('',#10,#13,#15);\n\
             #15=DIRECTION('',(0.,0.,1.));\n\
             #16=CLOSED_SHELL('',(#3));\n\
             #17=MANIFOLD_SOLID_BREP('solid',#16);\n\
             #18=CLOSED_SHELL('',(#3));\n\
             #19=BREP_WITH_VOIDS('voided',#16,(#18));\n\
             #20=POLY_LOOP('',(#10,#12,#10));\n\
             ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let schema = ap214();
        let inverse = build_inverse(schema, &file);
        let evaluate_on = |id: u64, expression: &str| {
            let entity = schema
                .entity(&file.entities.get(&id).unwrap().keyword)
                .unwrap();
            let params = &file.entities.get(&id).unwrap().params;
            evaluate(
                schema, &file, &inverse, id, entity, params, None, expression,
            )
        };
        assert_eq!(evaluate_on(3, "item_in_context(self,#1)"), Outcome::True);
        assert_eq!(
            evaluate_on(3, "sizeof(list_face_loops(self)) = 1"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(
                3,
                "not mixed_loop_type_set(list_to_set(list_face_loops(self)))"
            ),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(3, "mixed_loop_type_set([#5,#20])"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(17, "sizeof(msb_shells(self)) = 1"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(19, "sizeof(msb_shells(self)) = 2"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(2, "sizeof(list_to_set([#3]) + list_to_set([#3,#5])) = 2"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(3, "'AUTOMOTIVE_DESIGN.' + 'ADVANCED_FACE' in typeof(self)"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(17, "sizeof(msb_shells(self)) + 1 = 2"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(17, "sizeof(msb_shells(self)) * 2 = 2"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(17, "sizeof(msb_shells(self)) - 2 = -1"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(17, "(sizeof(msb_shells(self)) + 2) / 3 = 1"),
            Outcome::True
        );
        assert_eq!(evaluate_on(17, "1 / 0 = 1"), Outcome::Unknown);
        assert_eq!(
            evaluate_on(17, "{ 1 < = ( sizeof(msb_shells(self)) + 2 ) < = 3 }"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(17, "{ 4 < = sizeof(msb_shells(self)) < = 5 }"),
            Outcome::False
        );
    }

    #[test]
    fn typeof_exposes_select_membership() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n\
             #1=PRODUCT_DEFINITION_SHAPE('','',#2);\n\
             #2=PRODUCT_DEFINITION('design','',#3,#4);\n\
             #3=PRODUCT_DEFINITION_FORMATION('','',#5);\n\
             #4=PRODUCT_CONTEXT('',#6,'');\n\
             #5=PRODUCT('p','p','',#6);\n\
             #6=APPLICATION_CONTEXT('');\n\
             ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let schema = ap214();
        let inverse = build_inverse(schema, &file);
        let evaluate_on = |id: u64, expression: &str| {
            let entity = schema
                .entity(&file.entities.get(&id).unwrap().keyword)
                .unwrap();
            let params = &file.entities.get(&id).unwrap().params;
            evaluate(
                schema, &file, &inverse, id, entity, params, None, expression,
            )
        };
        // product_definition_shape.wr1 as written in the schema.
        assert_eq!(
            evaluate_on(
                1,
                "sizeof ( [ 'AUTOMOTIVE_DESIGN.CHARACTERIZED_PRODUCT_DEFINITION' , 'AUTOMOTIVE_DESIGN.CHARACTERIZED_OBJECT' ] * typeof ( self \\ property_definition . definition ) ) > 0"
            ),
            Outcome::True
        );
        // A select the value is not a member of stays absent.
        assert_eq!(
            evaluate_on(
                1,
                "sizeof ( [ 'AUTOMOTIVE_DESIGN.CHARACTERIZED_OBJECT' ] * typeof ( self \\ property_definition . definition ) ) = 0"
            ),
            Outcome::True
        );
        // Nested select names are exposed too, bare and schema-qualified.
        assert_eq!(
            evaluate_on(
                1,
                "'AUTOMOTIVE_DESIGN.CHARACTERIZED_DEFINITION' in typeof(self\\property_definition.definition)"
            ),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(
                2,
                "'AUTOMOTIVE_DESIGN.CHARACTERIZED_PRODUCT_DEFINITION' in typeof(self)"
            ),
            Outcome::True
        );
    }

    #[test]
    fn geometric_validity_functions_follow_reference_bodies() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n\
             #1=DIRECTION('',(0.,0.,1.));\n\
             #2=CARTESIAN_POINT('',(0.,0.,0.));\n\
             #3=AXIS2_PLACEMENT_3D('',#2,#1,$);\n\
             #4=PLANE('',#3);\n\
             #5=DIRECTION('',(1.,0.,0.));\n\
             #6=DIRECTION('',(0.,1.,0.));\n\
             #7=DIRECTION('',(3.,0.,0.));\n\
             #11=DIRECTION('',(1.,1.));\n\
             #24=PLANE('',#3);\n\
             #25=PLANE('',#3);\n\
             #30=VECTOR('',#5,1.);\n\
             #27=LINE('',#2,#30);\n\
             #26=DEFINITIONAL_REPRESENTATION('',(#27),$);\n\
             #28=PCURVE('',#24,#26);\n\
             #29=PCURVE('',#25,#26);\n\
             #31=PCURVE('',#24,#26);\n\
             #41=CARTESIAN_POINT('',(1.,0.,0.));\n\
             #42=CARTESIAN_POINT('',(1.,1.,0.));\n\
             #43=VECTOR('',#5,1.);\n\
             #44=LINE('',#2,#43);\n\
             #45=EDGE_CURVE('',#2,#41,#44,.T.);\n\
             #46=VECTOR('',#6,1.);\n\
             #47=LINE('',#41,#46);\n\
             #48=EDGE_CURVE('',#41,#42,#47,.T.);\n\
             #49=ORIENTED_EDGE('',*,*,#45,.T.);\n\
             #50=ORIENTED_EDGE('',*,*,#48,.T.);\n\
             #51=ORIENTED_EDGE('',*,*,#48,.F.);\n\
             #52=PATH('',(#49,#50));\n\
             #53=PATH('',(#49,#51));\n\
             #60=SURFACE_OF_LINEAR_EXTRUSION('',#44,#1);\n\
             #61=SURFACE_REPLICA('',#24,#3);\n\
             #62=OFFSET_SURFACE('',#24,1.,.T.);\n\
             #65=EDGE_LOOP('',(#49));\n\
             #63=FACE_BOUND('',#65,.T.);\n\
             #70=ADVANCED_FACE('',(#63),#24,.T.);\n\
             #71=SUBFACE('',(#63),#70);\n\
             ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let schema = ap214();
        let inverse = build_inverse(schema, &file);
        let evaluate_on = |id: u64, expression: &str| {
            let entity = schema
                .entity(&file.entities.get(&id).unwrap().keyword)
                .unwrap();
            let params = &file.entities.get(&id).unwrap().params;
            evaluate(
                schema, &file, &inverse, id, entity, params, None, expression,
            )
        };
        // dot_product: orthogonal, parallel after normalise, dimension check.
        assert_eq!(evaluate_on(4, "dot_product(#5, #6) = 0"), Outcome::True);
        assert_eq!(evaluate_on(4, "dot_product(#5, #7) = 1"), Outcome::True);
        assert_eq!(evaluate_on(4, "dot_product(#1, #5) = 0"), Outcome::True);
        assert_eq!(evaluate_on(4, "dot_product(#5, #11) = 0"), Outcome::Unknown);
        // The derived p frame of the plane's placement.
        assert_eq!(
            evaluate_on(4, "dot_product(self.position.p[3], #1) = 1"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(4, "dot_product(self.position.p[1], #5) = 1"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(4, "dot_product(self.position.p[2], #6) = 1"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(4, "dot_product(self.position.p[3], #5) <> 0"),
            Outcome::False
        );
        // associated_surface unwraps pcurves and passes surfaces through.
        assert_eq!(
            evaluate_on(4, "associated_surface(#28) <> associated_surface(#29)"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(4, "associated_surface(#28) = associated_surface(#31)"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(4, "associated_surface(#24) = #24"),
            Outcome::True
        );
        // path_head_to_tail over oriented edges with orientation flips.
        assert_eq!(evaluate_on(52, "path_head_to_tail(self)"), Outcome::True);
        assert_eq!(evaluate_on(53, "path_head_to_tail(self)"), Outcome::False);
        // nmsf_surface_check per the reference surface ladder.
        assert_eq!(evaluate_on(24, "nmsf_surface_check(#24)"), Outcome::True);
        assert_eq!(evaluate_on(24, "nmsf_surface_check(#60)"), Outcome::True);
        assert_eq!(evaluate_on(24, "nmsf_surface_check(#61)"), Outcome::True);
        assert_eq!(evaluate_on(24, "nmsf_surface_check(#62)"), Outcome::False);
        assert_eq!(
            evaluate_on(70, "advanced_face_properties(self)"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(24, "advanced_face_properties(#71)"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(24, "advanced_face_properties(#24)"),
            Outcome::False
        );
    }

    #[test]
    fn bspline_and_mapping_functions_follow_reference_bodies() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n\
             #1=DIRECTION('',(0.,0.,1.));\n\
             #2=CARTESIAN_POINT('',(0.,0.,0.));\n\
             #3=AXIS2_PLACEMENT_3D('',#2,#1,#8);\n\
             #5=CARTESIAN_POINT('',(1.,0.,0.));\n\
             #6=CARTESIAN_POINT('',(1.,1.,0.));\n\
             #8=DIRECTION('',(1.,0.,0.));\n\
             #9=VECTOR('',#8,1.);\n\
             #10=LINE('',#2,#9);\n\
             #11=EDGE_CURVE('',#2,#5,#10,.T.);\n\
             #12=ORIENTED_EDGE('',*,*,#11,.T.);\n\
             #13=EDGE_LOOP('',(#12));\n\
             #14=FACE_BOUND('',#13,.T.);\n\
             #15=PLANE('',#3);\n\
             #16=FACE_SURFACE('',(#14),#15,.T.);\n\
             #17=OPEN_SHELL('',(#16));\n\
             #18=SHELL_BASED_SURFACE_MODEL('',(#17));\n\
             #19=SHELL_BASED_SURFACE_MODEL('',(#2));\n\
             #20=AXIS2_PLACEMENT_3D('',#2,#1,#21);\n\
             #21=DIRECTION('',(0.,0.,2.));\n\
             #22=B_SPLINE_CURVE_WITH_KNOTS('',2,(#2,#5,#6),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);\n\
             #23=B_SPLINE_CURVE_WITH_KNOTS('',2,(#2,#5,#6),.UNSPECIFIED.,.F.,.F.,(4,4),(0.,1.),.UNSPECIFIED.);\n\
             #24=RATIONAL_B_SPLINE_CURVE('',2,(#2,#5,#6),.UNSPECIFIED.,.F.,.F.,(1.,1.,1.));\n\
             #25=RATIONAL_B_SPLINE_CURVE('',2,(#2,#5,#6),.UNSPECIFIED.,.F.,.F.,(1.,-1.,1.));\n\
             #26=REPRESENTATION_CONTEXT('','');\n\
             #27=REPRESENTATION('r1',(#29),#26);\n\
             #28=REPRESENTATION_MAP(#2,#27);\n\
             #40=CARTESIAN_POINT('',(9.,0.,0.));\n             #29=MAPPED_ITEM('',#28,#40);\n\
             #31=REPRESENTATION('r2',(#32),#26);\n\
             #41=CARTESIAN_POINT('',(0.,9.,0.));\n             #32=MAPPED_ITEM('',#33,#41);\n\
             #33=REPRESENTATION_MAP(#2,#34);\n\
             #34=REPRESENTATION('r3',(#2),#26);\n\
             ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let schema = ap214();
        let inverse = build_inverse(schema, &file);
        let evaluate_on = |id: u64, expression: &str| {
            let entity = schema
                .entity(&file.entities.get(&id).unwrap().keyword)
                .unwrap();
            let params = &file.entities.get(&id).unwrap().params;
            evaluate(
                schema, &file, &inverse, id, entity, params, None, expression,
            )
        };
        // Shell boundaries must be open or closed shells.
        assert_eq!(
            evaluate_on(18, "constraints_geometry_shell_based_surface_model(self)"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(19, "constraints_geometry_shell_based_surface_model(self)"),
            Outcome::False
        );
        // cross_product magnitude over placement axes (wr4 shape).
        assert_eq!(
            evaluate_on(
                3,
                "( not ( exists ( axis ) ) ) or ( not ( exists ( ref_direction ) ) ) or ( cross_product ( axis , ref_direction ) . magnitude > 0.0 )"
            ),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(
                20,
                "( not ( exists ( axis ) ) ) or ( not ( exists ( ref_direction ) ) ) or ( cross_product ( axis , ref_direction ) . magnitude > 0.0 )"
            ),
            Outcome::False
        );
        assert_eq!(
            evaluate_on(3, "cross_product(axis, #8).magnitude = 1.0"),
            Outcome::True
        );
        // Knot multiplicity constraints over the derived index attributes.
        assert_eq!(
            evaluate_on(
                22,
                "constraints_param_b_spline ( degree , upper_index_on_knots , upper_index_on_control_points , knot_multiplicities , knots )"
            ),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(
                23,
                "constraints_param_b_spline ( degree , upper_index_on_knots , upper_index_on_control_points , knot_multiplicities , knots )"
            ),
            Outcome::False
        );
        // Weights must be positive for rational b-splines.
        assert_eq!(
            evaluate_on(24, "curve_weights_positive(self)"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(25, "curve_weights_positive(self)"),
            Outcome::False
        );
        // Mapped representations must not map themselves (directly or up the
        // usage graph).
        assert_eq!(
            evaluate_on(29, "sizeof(usedin(#29, 'representation.items')) = 1"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(29, "exists(using_representations(self))"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(
                29,
                "acyclic_mapped_representation ( using_representations ( self ) , [ self ] )"
            ),
            Outcome::False
        );
        assert_eq!(
            evaluate_on(
                32,
                "acyclic_mapped_representation ( using_representations ( self ) , [ self ] )"
            ),
            Outcome::True
        );
    }

    #[test]
    fn qualifier_and_correlation_functions_follow_reference_bodies() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));\nENDSEC;\nDATA;\n\
             #1=CARTESIAN_POINT('',(0.,0.,0.));\n\
             #2=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
             #27=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
             #3=MEASURE_REPRESENTATION_ITEM('upper limit',LENGTH_MEASURE(5.),#2);\n\
             #4=MEASURE_REPRESENTATION_ITEM('lower limit',LENGTH_MEASURE(1.),#2);\n\
             #5=VALUE_RANGE('range',(#3,#4));\n\
             #6=VALUE_RANGE('one',(#3));\n\
             #7=MEASURE_REPRESENTATION_ITEM('x',LENGTH_MEASURE(5.),#2);\n\
             #8=MEASURE_REPRESENTATION_ITEM('y',LENGTH_MEASURE(1.),#27);\n\
             #9=VALUE_RANGE('bad',(#7,#8));\n\
             #12=PERSON_AND_ORGANIZATION_ROLE('creator');\n\
             #16=PRODUCT_DEFINITION_FORMATION('a','v',#18);\n\
             #17=PRODUCT_DEFINITION('','d',#16,#19);\n\
             #18=PRODUCT('p','p','d',#19);\n\
             #19=APPLICATION_CONTEXT('');\n\
             #28=CC_DESIGN_PERSON_AND_ORGANIZATION_ASSIGNMENT(#1,#12,(#16,#17));\n\
             #29=CC_DESIGN_PERSON_AND_ORGANIZATION_ASSIGNMENT(#1,#12,(#18));\n\
             #30=PERSON_AND_ORGANIZATION_ROLE('weird');\n\
             #31=CC_DESIGN_PERSON_AND_ORGANIZATION_ASSIGNMENT(#1,#30,(#16));\n\
             ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let schema = ap242();
        let inverse = build_inverse(schema, &file);
        let evaluate_on = |id: u64, expression: &str| {
            let entity = schema
                .entity(&file.entities.get(&id).unwrap().keyword)
                .unwrap();
            let params = &file.entities.get(&id).unwrap().params;
            evaluate(
                schema, &file, &inverse, id, entity, params, None, expression,
            )
        };
        // The list value is a member of its named aggregate type.
        assert_eq!(
            evaluate_on(
                5,
                "'AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF.SET_REPRESENTATION_ITEM' in typeof(item_element)"
            ),
            Outcome::True
        );
        // Instance identity operators.
        assert_eq!(evaluate_on(5, "#3 :=: #3"), Outcome::True);
        assert_eq!(evaluate_on(5, "#3 :=: #4"), Outcome::False);
        assert_eq!(evaluate_on(5, "#3 :<>: #4"), Outcome::True);
        assert_eq!(evaluate_on(5, "#3 :<>: #3"), Outcome::False);
        // value_range_wr1: two items of the same representation item kind.
        assert_eq!(
            evaluate_on(5, "value_range_wr1(item_element)"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(6, "value_range_wr1(item_element)"),
            Outcome::False
        );
        // value_range_wr2: one upper and one lower limit by name.
        assert_eq!(
            evaluate_on(5, "value_range_wr2(item_element)"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(9, "value_range_wr2(item_element)"),
            Outcome::False
        );
        // value_range_wr3: two measures over the same unit instance.
        assert_eq!(
            evaluate_on(5, "value_range_wr3(item_element)"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(9, "value_range_wr3(item_element)"),
            Outcome::False
        );
        // cc_design correlation per role.
        assert_eq!(
            evaluate_on(28, "cc_design_person_and_organization_correlation(self)"),
            Outcome::True
        );
        assert_eq!(
            evaluate_on(29, "cc_design_person_and_organization_correlation(self)"),
            Outcome::False
        );
        assert_eq!(
            evaluate_on(31, "cc_design_person_and_organization_correlation(self)"),
            Outcome::True
        );
    }

    #[test]
    fn unit_and_calendar_where_functions_are_evaluated() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n\
             #1=( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
             #2=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.),#1);\n\
             #3=CALENDAR_DATE(2024,29,2);\n\
             #4=CALENDAR_DATE(2023,29,2);\n\
             #5=LOCAL_TIME(0,$,0.,$);\n\
             #6=LOCAL_TIME(0,0,0.,$);\n\
             ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let schema = ap214();
        let inverse = build_inverse(schema, &file);
        let evaluate_on = |id: u64, expression: &str| {
            let entity = schema
                .entity(&file.entities.get(&id).unwrap().keyword)
                .unwrap();
            let params = &file.entities.get(&id).unwrap().params;
            evaluate(
                schema, &file, &inverse, id, entity, params, None, expression,
            )
        };
        assert!(
            matches!(
                evaluate_on(2, "self.unit_component = self.unit_component"),
                Outcome::True
            ),
            "attr equality probe failed"
        );
        assert_eq!(
            evaluate_on(
                2,
                "derive_dimensional_exponents(self.unit_component) = dimensional_exponents(1.,0.,0.,0.,0.,0.,0.)"
            ),
            Outcome::True
        );
        assert_eq!(evaluate_on(2, "valid_units(self)"), Outcome::True);
        assert_eq!(
            evaluate_on(
                2,
                "derive_dimensional_exponents(self.unit_component) = dimensions_for_si_unit(si_unit_name.metre)"
            ),
            Outcome::True
        );
        assert_eq!(evaluate_on(3, "valid_calendar_date(self)"), Outcome::True);
        assert_eq!(evaluate_on(4, "valid_calendar_date(self)"), Outcome::False);
        assert_eq!(evaluate_on(5, "valid_time(self)"), Outcome::False);
        assert_eq!(evaluate_on(6, "valid_time(self)"), Outcome::True);
        assert_eq!(
            evaluate_on(3, "leap_year(self.year_component)"),
            Outcome::True
        );
    }

    #[test]
    fn xor_and_bag_to_set_are_evaluated() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n\
             #1=CARTESIAN_POINT('',(0.,0.,0.));\n\
             ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let schema = ap214();
        let entity = schema.entity("cartesian_point").unwrap();
        let params = &file.entities.get(&1).unwrap().params;
        let inverse = build_inverse(schema, &file);
        assert_eq!(
            evaluate(
                schema,
                &file,
                &inverse,
                1,
                entity,
                params,
                None,
                "true xor false"
            ),
            Outcome::True
        );
        assert_eq!(
            evaluate(
                schema,
                &file,
                &inverse,
                1,
                entity,
                params,
                None,
                "sizeof(bag_to_set([1,1,2])) = 2"
            ),
            Outcome::True
        );
        assert_eq!(
            evaluate(
                schema,
                &file,
                &inverse,
                1,
                entity,
                params,
                None,
                "sizeof([1,2,3] - [2]) = 2"
            ),
            Outcome::True
        );
        assert_eq!(
            evaluate(
                schema,
                &file,
                &inverse,
                1,
                entity,
                params,
                None,
                "sizeof([1,2] * [2,3]) = 1"
            ),
            Outcome::True
        );
        assert_eq!(
            evaluate(
                schema,
                &file,
                &inverse,
                1,
                entity,
                params,
                None,
                "member_of(1,[1,2])"
            ),
            Outcome::True
        );
    }

    #[test]
    fn instance_comparison_operators_are_evaluated() {
        let file = parse_text(
            "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n\
             #1=PRODUCT_DEFINITION_SHAPE('','',#2);\n\
             #2=PRODUCT_DEFINITION_SHAPE('','',#1);\n\
             ENDSEC;\nEND-ISO-10303-21;\n",
        );
        let schema = ap214();
        let entity = schema.entity("cartesian_point").unwrap();
        let params = &file.entities.get(&1).unwrap().params;
        let inverse = build_inverse(schema, &file);
        let evaluate_on = |expression: &str| {
            evaluate(schema, &file, &inverse, 1, entity, params, None, expression)
        };
        // Entity references compare by instance identity: #1 and #2 name
        // distinct instances even though they share shape and structure.
        assert_eq!(evaluate_on("#1 :=: #1"), Outcome::True);
        assert_eq!(evaluate_on("#1 :=: #2"), Outcome::False);
        assert_eq!(evaluate_on("#1 :<>: #2"), Outcome::True);
        assert_eq!(evaluate_on("#1 :<>: #1"), Outcome::False);
        // Simple values fall back to plain equality.
        assert_eq!(evaluate_on("'a' :=: 'a'"), Outcome::True);
        assert_eq!(evaluate_on("'a' :=: 'b'"), Outcome::False);
        assert_eq!(evaluate_on("1 :<>: 2"), Outcome::True);
    }
}
