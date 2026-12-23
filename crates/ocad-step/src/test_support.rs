//! Shared helpers for the crate's unit tests.

use crate::error::StepError;
use crate::geom::{GeometryMapper, MappedFile};
use crate::parser::{Driver, Entity, Param};

/// Parses and finalizes `text` into a mapped file.
#[allow(clippy::expect_used)]
pub(crate) fn parse_text(text: &str) -> MappedFile {
    parse_text_result(text).expect("test STEP text should parse")
}

/// Result-returning form of [`parse_text`].
pub(crate) fn parse_text_result(text: &str) -> Result<MappedFile, StepError> {
    let mut driver = Driver::new();
    let mut mapper = GeometryMapper::new();
    driver.feed(text.as_bytes(), &mut mapper)?;
    driver.finish(&mut mapper)?;
    mapper.finalize()
}

/// Builds a `Param::Real`.
pub(crate) fn r(v: f64) -> Param {
    Param::Real(v)
}

/// Builds a `Param::Int`.
pub(crate) fn i(v: i64) -> Param {
    Param::Int(v)
}

/// Builds a `Param::Reference`.
pub(crate) fn rr(id: u64) -> Param {
    Param::Reference(id)
}

/// Builds a `CARTESIAN_POINT` entity.
pub(crate) fn pt(id: u64, x: f64, y: f64, z: f64) -> Entity {
    Entity {
        id,
        keyword: "cartesian_point",
        params: vec![
            Param::Str("".into()),
            Param::List(vec![r(x), r(y), r(z)].into()),
        ]
        .into(),
    }
}

/// Builds a `DIRECTION` entity.
pub(crate) fn dir(id: u64, x: f64, y: f64, z: f64) -> Entity {
    Entity {
        id,
        keyword: "direction",
        params: vec![
            Param::Str("".into()),
            Param::List(vec![r(x), r(y), r(z)].into()),
        ]
        .into(),
    }
}

/// Builds an `AXIS2_PLACEMENT_3D` entity.
pub(crate) fn placement(id: u64, loc: u64, axis: u64, ref_dir: u64) -> Entity {
    Entity {
        id,
        keyword: "axis2_placement_3d",
        params: vec![Param::Str("".into()), rr(loc), rr(axis), rr(ref_dir)].into(),
    }
}
