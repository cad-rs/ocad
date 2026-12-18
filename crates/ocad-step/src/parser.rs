//! Incremental Part 21 parser (TS-24 layer 2).
//!
//! The parser consumes tokens from the [`Driver`], which owns the lexer and
//! the pending queue; parsed entities go straight to an [`EntitySink`] and
//! are never stored globally, so memory stays bounded on large files (F-03,
//! L-04). Complex instances arrive as one entity whose keyword is the group
//! keywords joined with `&`, and whose parameters are the concatenation of
//! the groups' parameter lists; the sink also receives the per-group
//! parameter slices through [`EntitySink::complex_entity`].
//!
//! Malformed DATA-section statements are skipped through their terminating
//! `;`, mirroring the reference reader's statement-level error recovery:
//! damaged files still deliver every intact record after the corruption.

use crate::error::StepError;
use crate::lexer::{Lexer, Token};

/// A parsed parameter value.
#[derive(Debug, Clone, PartialEq)]
pub enum Param {
    /// `#123`.
    Reference(u64),
    /// Integer literal.
    Int(i64),
    /// Real literal.
    Real(f64),
    /// String literal, escapes decoded.
    Str(String),
    /// Binary literal `"0123ABC"` (contents kept as written, no bit
    /// unpacking yet).
    Binary(String),
    /// Enumeration without dots, lowercased.
    Enumeration(String),
    /// Nested list.
    List(Vec<Param>),
    /// `KEYWORD(param)`.
    Typed(String, Box<Param>),
    /// `$`.
    Unset,
    /// `*`.
    Derived,
}

/// One parsed entity instance from the DATA section.
#[derive(Debug, Clone)]
pub struct Entity {
    /// `#id`.
    pub id: u64,
    /// Lowercased keyword; complex instances join their groups with `&`.
    pub keyword: String,
    /// Parameter list; complex instances concatenate their groups.
    pub params: Vec<Param>,
}

/// Per-group parameter lists of one complex instance.
pub type ComplexGroups = Vec<(String, Vec<Param>)>;

/// Receives parse results as they stream past.
pub trait EntitySink {
    /// Called once per DATA-section entity instance.
    fn entity(&mut self, entity: Entity) -> Result<(), StepError> {
        let _ = entity;
        Ok(())
    }

    /// Called before [`Self::entity`] for a complex instance, with each
    /// group keyword (lowercased) and its own parameter list.
    fn complex_entity(
        &mut self,
        id: u64,
        groups: &[(String, Vec<Param>)],
    ) -> Result<(), StepError> {
        let _ = (id, groups);
        Ok(())
    }

    /// Called once per HEADER-section record (FILE_NAME, FILE_SCHEMA, ...).
    fn header(&mut self, keyword: &str, params: &[Param]) -> Result<(), StepError> {
        let _ = (keyword, params);
        Ok(())
    }
}

#[derive(Default)]
enum Section {
    #[default]
    BeforeHeader,
    Header,
    BetweenSections,
    Data,
    AfterData,
    Done,
}

/// Drives lexer + parser together: feed chunks, parse what completes.
#[derive(Default)]
pub struct Driver {
    lexer: Lexer,
    pending: std::collections::VecDeque<Token>,
    section: Section,
    finished: bool,
    eof: bool,
    skipped: usize,
}

impl Driver {
    /// A fresh driver with no input yet.
    pub fn new() -> Self {
        Self::default()
    }

    /// Number of malformed DATA statements skipped during recovery.
    pub fn skipped_statements(&self) -> usize {
        self.skipped
    }

    /// Feeds a chunk and parses every statement it completes.
    pub fn feed(&mut self, chunk: &[u8], sink: &mut dyn EntitySink) -> Result<(), StepError> {
        let tokens = self.lexer.feed(chunk)?;
        self.pending.extend(tokens);
        self.step(sink)
    }

    /// Marks end of input, parses the rest, and checks the file is complete.
    pub fn finish(&mut self, sink: &mut dyn EntitySink) -> Result<(), StepError> {
        self.eof = true;
        let tokens = self.lexer.finish()?;
        self.pending.extend(tokens);
        self.step(sink)?;
        if !self.finished {
            return Err(StepError::UnexpectedEnd(self.lexer.offset()));
        }
        Ok(())
    }

    fn step(&mut self, sink: &mut dyn EntitySink) -> Result<(), StepError> {
        loop {
            // Pause until the terminating `;` of the next statement has
            // arrived: statements are small, so the scan is cheap, and the
            // parse then never runs dry mid-statement while streaming (F-03).
            // At end of input everything left is parsed, and truncation
            // surfaces as a real error.
            if !self.eof
                && !self
                    .pending
                    .iter()
                    .any(|t| matches!(t, Token::StatementEnd))
            {
                return Ok(());
            }
            match self.section {
                Section::BeforeHeader => {
                    let keyword = self.take_keyword()?;
                    self.take_statement_end()?;
                    if keyword != "iso-10303-21" {
                        return Err(StepError::UnexpectedToken(
                            self.lexer.offset(),
                            "expected the ISO-10303-21; marker",
                        ));
                    }
                    self.section = Section::Header;
                }
                Section::Header => {
                    let keyword = match self.take_keyword_opt() {
                        Some(k) => k,
                        None => return Ok(()),
                    };
                    if keyword == "header" {
                        // The HEADER; section marker itself is not a record.
                        self.take_statement_end()?;
                        continue;
                    }
                    if keyword == "endsec" {
                        self.take_statement_end()?;
                        self.section = Section::BetweenSections;
                        continue;
                    }
                    let params = self.take_params()?;
                    self.take_statement_end()?;
                    sink.header(&keyword, &params)?;
                }
                Section::BetweenSections => {
                    let keyword = match self.take_keyword_opt() {
                        Some(k) => k,
                        None => return Ok(()),
                    };
                    match keyword.as_str() {
                        "data" => {
                            self.take_statement_end()?;
                            self.section = Section::Data;
                        }
                        "endsec" => self.take_statement_end()?,
                        _ => {
                            return Err(StepError::UnexpectedToken(
                                self.lexer.offset(),
                                "expected DATA or ENDSEC",
                            ));
                        }
                    }
                }
                Section::Data => {
                    // ENDSEC ends the section; every other statement here is
                    // `#id = KEYWORD(params);` or the complex-instance form.
                    match self.pending.front() {
                        None => return Ok(()),
                        Some(Token::Keyword(k)) if k == "endsec" => {
                            self.pending.pop_front();
                            self.take_statement_end()?;
                            self.section = Section::AfterData;
                            continue;
                        }
                        Some(_) => {}
                    }
                    let statement = (|| {
                        let id = self.take_entity_id()?;
                        self.take_assign()?;
                        let (entity, groups) = self.take_entity(id)?;
                        self.take_statement_end()?;
                        Ok::<_, StepError>((entity, groups))
                    })();
                    match statement {
                        Ok((entity, groups)) => {
                            if let Some(groups) = &groups {
                                sink.complex_entity(entity.id, groups)?;
                            }
                            sink.entity(entity)?;
                        }
                        Err(error) => {
                            let Some(end) = self
                                .pending
                                .iter()
                                .position(|token| matches!(token, Token::StatementEnd))
                            else {
                                return Err(error);
                            };
                            self.pending.drain(..=end);
                            self.skipped += 1;
                        }
                    }
                }
                Section::AfterData => {
                    let keyword = match self.take_keyword_opt() {
                        Some(k) => k,
                        None => return Ok(()),
                    };
                    if keyword != "end-iso-10303-21" {
                        return Err(StepError::UnexpectedToken(
                            self.lexer.offset(),
                            "expected END-ISO-10303-21",
                        ));
                    }
                    self.take_statement_end()?;
                    self.section = Section::Done;
                    self.finished = true;
                }
                Section::Done => {
                    if self.pending.pop_front().is_some() {
                        return Err(StepError::TrailingContent(self.lexer.offset()));
                    }
                    return Ok(());
                }
            }
        }
    }

    /// Parses `#id = KEYWORD(params);` or the complex-instance form
    /// `#id = (A(params) B(params) ...);`. Complex instances also return
    /// their per-group parameter lists.
    fn take_entity(&mut self, id: u64) -> Result<(Entity, Option<ComplexGroups>), StepError> {
        match self.pending.front() {
            Some(Token::ListOpen) => {
                self.pending.pop_front();
                let mut keyword = String::new();
                let mut params = Vec::new();
                let mut groups = Vec::new();
                loop {
                    let group = match self.take_keyword_opt() {
                        Some(k) => k,
                        None => {
                            return Err(StepError::UnexpectedToken(
                                self.lexer.offset(),
                                "expected a group keyword",
                            ));
                        }
                    };
                    let group_params = self.take_params()?;
                    if !keyword.is_empty() {
                        keyword.push('&');
                    }
                    keyword.push_str(&group);
                    groups.push((group, group_params.clone()));
                    params.extend(group_params);
                    match self.pending.front() {
                        Some(Token::ListClose) => {
                            self.pending.pop_front();
                            break;
                        }
                        Some(_) => continue,
                        None => return Err(StepError::UnexpectedEnd(self.lexer.offset())),
                    }
                }
                Ok((
                    Entity {
                        id,
                        keyword,
                        params,
                    },
                    Some(groups),
                ))
            }
            Some(Token::Keyword(k)) => {
                let keyword = k.clone();
                self.pending.pop_front();
                let params = self.take_params()?;
                Ok((
                    Entity {
                        id,
                        keyword,
                        params,
                    },
                    None,
                ))
            }
            _ => Err(StepError::UnexpectedToken(
                self.lexer.offset(),
                "expected a keyword or a complex-instance group",
            )),
        }
    }

    fn take_keyword_opt(&mut self) -> Option<String> {
        match self.pending.front() {
            Some(Token::Keyword(k)) => {
                let k = k.clone();
                self.pending.pop_front();
                Some(k)
            }
            _ => None,
        }
    }

    fn take_keyword(&mut self) -> Result<String, StepError> {
        self.take_keyword_opt()
            .ok_or(StepError::UnexpectedEnd(self.lexer.offset()))
    }

    fn take_entity_id(&mut self) -> Result<u64, StepError> {
        match self.pending.pop_front() {
            Some(Token::EntityId(id)) => Ok(id),
            Some(_) => Err(StepError::UnexpectedToken(
                self.lexer.offset(),
                "expected #id",
            )),
            None => Err(StepError::UnexpectedEnd(self.lexer.offset())),
        }
    }

    fn take_assign(&mut self) -> Result<(), StepError> {
        match self.pending.pop_front() {
            Some(Token::Assign) => Ok(()),
            Some(_) => Err(StepError::UnexpectedToken(
                self.lexer.offset(),
                "expected =",
            )),
            None => Err(StepError::UnexpectedEnd(self.lexer.offset())),
        }
    }

    fn take_statement_end(&mut self) -> Result<(), StepError> {
        match self.pending.pop_front() {
            Some(Token::StatementEnd) => Ok(()),
            Some(_) => Err(StepError::UnexpectedToken(
                self.lexer.offset(),
                "expected ;",
            )),
            None => Err(StepError::UnexpectedEnd(self.lexer.offset())),
        }
    }

    /// `(` param-list `)` — empty lists allowed.
    fn take_params(&mut self) -> Result<Vec<Param>, StepError> {
        match self.pending.pop_front() {
            Some(Token::ListOpen) => {}
            Some(_) => {
                return Err(StepError::UnexpectedToken(
                    self.lexer.offset(),
                    "expected (",
                ));
            }
            None => return Err(StepError::UnexpectedEnd(self.lexer.offset())),
        }
        self.take_list_body()
    }

    /// Comma-separated parameters up to and including the closing `)`.
    fn take_list_body(&mut self) -> Result<Vec<Param>, StepError> {
        if matches!(self.pending.front(), Some(Token::ListClose)) {
            self.pending.pop_front();
            return Ok(Vec::new());
        }
        let mut params = vec![self.take_param()?];
        loop {
            match self.pending.front() {
                Some(Token::Comma) => {
                    self.pending.pop_front();
                    params.push(self.take_param()?);
                }
                Some(Token::ListClose) => {
                    self.pending.pop_front();
                    break;
                }
                Some(_) => {
                    return Err(StepError::UnexpectedToken(
                        self.lexer.offset(),
                        "expected , or )",
                    ));
                }
                None => return Err(StepError::UnexpectedEnd(self.lexer.offset())),
            }
        }
        Ok(params)
    }

    fn take_param(&mut self) -> Result<Param, StepError> {
        match self.pending.pop_front() {
            Some(Token::EntityId(id)) => Ok(Param::Reference(id)),
            Some(Token::Int(v)) => Ok(Param::Int(v)),
            Some(Token::Real(v)) => Ok(Param::Real(v)),
            Some(Token::Str(s)) => Ok(Param::Str(s)),
            Some(Token::Binary(s)) => Ok(Param::Binary(s)),
            Some(Token::Enumeration(e)) => Ok(Param::Enumeration(e)),
            Some(Token::Dollar) => Ok(Param::Unset),
            Some(Token::Asterisk) => Ok(Param::Derived),
            Some(Token::ListOpen) => Ok(Param::List(self.take_list_body()?)),
            Some(Token::Keyword(k)) => {
                match self.pending.pop_front() {
                    Some(Token::ListOpen) => {}
                    _ => {
                        return Err(StepError::UnexpectedToken(
                            self.lexer.offset(),
                            "expected ( after a typed-parameter keyword",
                        ));
                    }
                }
                let inner = self.take_param()?;
                match self.pending.pop_front() {
                    Some(Token::ListClose) => {}
                    _ => {
                        return Err(StepError::UnexpectedToken(
                            self.lexer.offset(),
                            "expected ) closing a typed parameter",
                        ));
                    }
                }
                Ok(Param::Typed(k, Box::new(inner)))
            }
            Some(_) => Err(StepError::UnexpectedToken(
                self.lexer.offset(),
                "expected a parameter",
            )),
            None => Err(StepError::UnexpectedEnd(self.lexer.offset())),
        }
    }
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used, clippy::panic)]
mod tests {
    use super::*;
    use crate::stats::CountingSink;

    const SAMPLE: &str = "ISO-10303-21;\nHEADER;\nFILE_NAME('part',('a'));\n\
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;\nDATA;\n\
#1=APPLICATION_CONTEXT('core');\n\
#2=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));\n\
#3=CARTESIAN_POINT('',(1.0,2.0,3.0));\n\
#4=B_SPLINE_CURVE_WITH_KNOTS('',3,(#1,#1,#1),.UNSPECIFIED.,.F.,.F.,(4,4),(0.,1.),.PIECEWISE_BEZIER_KNOTS.);\n\
ENDSEC;\nEND-ISO-10303-21;\n";

    fn run_chunked(input: &str, chunk: usize) -> Result<CountingSink, StepError> {
        let mut driver = Driver::new();
        let mut sink = CountingSink::new();
        let bytes = input.as_bytes();
        for piece in bytes.chunks(chunk) {
            driver.feed(piece, &mut sink)?;
        }
        driver.finish(&mut sink)?;
        Ok(sink)
    }

    #[test]
    fn parses_the_sample_in_one_shot() {
        let sink = run_chunked(SAMPLE, SAMPLE.len()).unwrap();
        assert_eq!(sink.total(), 4);
        assert_eq!(sink.header_records(), 2);
        assert_eq!(sink.schemas(), ["AUTOMOTIVE_DESIGN"]);
        assert_eq!(sink.file_name(), Some("part"));
        let complex = sink
            .counts()
            .get("length_unit&named_unit&si_unit")
            .copied()
            .unwrap_or(0);
        assert_eq!(complex, 1);
        assert!(sink.counts().contains_key("b_spline_curve_with_knots"));
    }

    #[test]
    fn chunk_sizes_do_not_change_results() {
        for chunk in [1usize, 2, 3, 7, 64] {
            let sink = run_chunked(SAMPLE, chunk).unwrap();
            assert_eq!(sink.total(), 4, "chunk {chunk}");
            assert_eq!(sink.schemas(), ["AUTOMOTIVE_DESIGN"], "chunk {chunk}");
        }
    }

    #[test]
    fn parses_string_escapes() {
        let input = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#9=LABEL('\\X2\\2764\\X0\\ line''s');\nENDSEC;\nEND-ISO-10303-21;\n";
        let mut driver = Driver::new();
        let mut sink = CountingSink::new();
        driver.feed(input.as_bytes(), &mut sink).unwrap();
        driver.finish(&mut sink).unwrap();
        assert_eq!(sink.total(), 1);
    }

    #[test]
    fn truncated_input_reports_unexpected_end() {
        let input = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n#1=PRODUCT(";
        assert!(matches!(
            run_chunked(input, 64),
            Err(StepError::UnexpectedEnd(_))
        ));
    }

    #[test]
    fn missing_marker_reports_a_token_error() {
        let input = "ISO-99999;\n";
        assert!(matches!(
            run_chunked(input, 64),
            Err(StepError::UnexpectedToken(_, _))
        ));
    }

    #[test]
    fn malformed_data_statements_are_skipped() {
        let input = "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('X'));ENDSEC;\nDATA;\n\
#1=BROKEN keyword without args;\n\
#2=CARTESIAN_POINT('',(1.0,2.0,3.0));\n\
#3=also broken;\n\
#4=DIRECTION('',(1.0,0.0,0.0));\nENDSEC;\nEND-ISO-10303-21;\n";
        for chunk in [1usize, 7, 64, input.len()] {
            let mut driver = Driver::new();
            let mut sink = CountingSink::new();
            for piece in input.as_bytes().chunks(chunk) {
                driver.feed(piece, &mut sink).unwrap();
            }
            driver.finish(&mut sink).unwrap();
            assert_eq!(sink.total(), 2, "chunk {chunk}");
            assert_eq!(driver.skipped_statements(), 2, "chunk {chunk}");
        }
    }

    /// Manual probe against a real file: set OCAD_STEP_PROBE and run with
    /// `cargo test -p ocad-step -- --ignored --nocapture`.
    #[test]
    #[ignore = "external-file probe; set OCAD_STEP_PROBE"]
    #[allow(clippy::print_stdout)]
    fn real_file_probe() {
        let path = std::env::var("OCAD_STEP_PROBE").expect("set OCAD_STEP_PROBE");
        let bytes = std::fs::read(&path).expect("read probe file");
        let mut driver = Driver::new();
        let mut sink = CountingSink::new();
        for chunk in bytes.chunks(64 * 1024) {
            driver.feed(chunk, &mut sink).unwrap();
        }
        driver.finish(&mut sink).unwrap();
        println!("file: {:?}", sink.file_name());
        println!("schemas: {:?}", sink.schemas());
        println!("total entities: {}", sink.total());
        println!("assembly instances: {}", sink.assembly_instances());
        let mut top: Vec<_> = sink.counts().iter().collect();
        top.sort_by(|a, b| b.1.cmp(a.1).then(a.0.cmp(b.0)));
        for (keyword, count) in top.iter().take(15) {
            println!("{count:>7}  {keyword}");
        }
        assert!(sink.total() > 0);
    }
}
