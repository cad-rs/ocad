//! Shared STEP parse-and-map helper for the xtask corpus tools.

use ocad_step::{Driver, GeometryMapper, MappedFile};

/// Parses and maps STEP bytes in 64 KiB chunks; failures carry the corpus
/// report prefixes (`parse:` or `map:`).
pub fn parse_mapped(bytes: &[u8]) -> Result<MappedFile, String> {
    let mut driver = Driver::new();
    let mut mapper = GeometryMapper::new();
    for chunk in bytes.chunks(64 * 1024) {
        driver
            .feed(chunk, &mut mapper)
            .map_err(|error| format!("parse: {error}"))?;
    }
    driver
        .finish(&mut mapper)
        .map_err(|error| format!("parse: {error}"))?;
    mapper.finalize().map_err(|error| format!("map: {error}"))
}
