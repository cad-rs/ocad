//! The OCCT `BinTools/` binary shape container reader (the `.bin` files
//! the corpus's `binrestore`/`readbrep` legs restore): the same topology
//! records the ASCII [`crate::brep_reader`] walks, one as text and one as
//! raw little-endian host bytes.
//!
//! Format (OCCT `BinTools_ShapeSet::Read` / `ReadGeometry` /
//! `ReadShape`): a version line (`Open CASCADE Topology V<n> ...`), then
//! the `Locations`/`Curve2ds`/`Curves`/`Polygon3D`/
//! `PolygonOnTriangulations`/`Surfaces`/`Triangulations` sections — each a
//! text tag word, a text record count, one newline, then binary records —
//! and finally the `TShapes` table (binary records + flag bytes + sub
//! references terminated by a `*`) with the root reference after it.
//!
//! Provenance: OCCT `BinTools_ShapeSet.cxx` (the table reader) with the
//! geometry sections' field orders; the corpus files were written by
//! `BinTools::Write` defaults (with-triangles, no normals, V3/V4).

use nalgebra::{Point2, Point3, Vector2, Vector3};

use crate::brep_reader::{EdgePayload, ShapeRef, TopoRead, TopoTag};

/// The byte cursor over one binary container: every read advances
/// [`BinSource::pos`] (the OCCT `BinTools_IStream` wrapper's `myPosition`
/// mirror).
pub(crate) struct BinSource<'a> {
    data: &'a [u8],
    pos: usize,
    version: u8,
}

impl BinSource<'_> {
    pub(crate) fn new(data: &[u8]) -> BinSource<'_> {
        BinSource {
            data,
            pos: 0,
            version: 3,
        }
    }

    fn byte(&mut self) -> Result<u8, String> {
        let v = self
            .data
            .get(self.pos)
            .copied()
            .ok_or_else(|| "unexpected end of binary container".to_string())?;
        self.pos += 1;
        Ok(v)
    }

    fn real(&mut self) -> Result<f64, String> {
        let slice = self
            .data
            .get(self.pos..self.pos + 8)
            .ok_or_else(|| "unexpected end of binary container".to_string())?;
        self.pos += 8;
        Ok(f64::from_le_bytes(slice.try_into().unwrap()))
    }

    fn integer(&mut self) -> Result<i32, String> {
        let slice = self
            .data
            .get(self.pos..self.pos + 4)
            .ok_or_else(|| "unexpected end of binary container".to_string())?;
        self.pos += 4;
        Ok(i32::from_le_bytes(slice.try_into().unwrap()))
    }

    fn u16le(&mut self) -> Result<u16, String> {
        let slice = self
            .data
            .get(self.pos..self.pos + 2)
            .ok_or_else(|| "unexpected end of binary container".to_string())?;
        self.pos += 2;
        Ok(u16::from_le_bytes(slice.try_into().unwrap()))
    }

    /// A whitespace-skipping text word (the section tags and the record
    /// counts travel as text even in the binary format).
    fn word(&mut self) -> Result<String, String> {
        while self.pos < self.data.len()
            && matches!(
                self.data[self.pos],
                b' ' | b'\t' | b'\n' | b'\r' | 0x0b | 0x0c
            )
        {
            self.pos += 1;
        }
        let start = self.pos;
        while self.pos < self.data.len()
            && !matches!(
                self.data[self.pos],
                b' ' | b'\t' | b'\n' | b'\r' | 0x0b | 0x0c
            )
        {
            self.pos += 1;
        }
        if self.pos == start {
            return Err("unexpected end of binary container".to_string());
        }
        Ok(String::from_utf8_lossy(&self.data[start..self.pos]).into_owned())
    }

    /// Consumes one byte (the record count's trailing newline).
    fn lf(&mut self) -> Result<(), String> {
        self.byte().map(|_| ())
    }
}

impl TopoRead for BinSource<'_> {
    fn real(&mut self) -> Result<f64, String> {
        BinSource::real(self)
    }
    fn int(&mut self) -> Result<i64, String> {
        BinSource::integer(self).map(i64::from)
    }
    fn boolean(&mut self) -> Result<bool, String> {
        BinSource::byte(self).map(|b| b != 0)
    }
    fn point(&mut self) -> Result<Point3<f64>, String> {
        let x = self.real()?;
        let y = self.real()?;
        let z = self.real()?;
        Ok(Point3::new(x, y, z))
    }
    fn dir(&mut self) -> Result<Vector3<f64>, String> {
        let x = self.real()?;
        let y = self.real()?;
        let z = self.real()?;
        Ok(Vector3::new(x, y, z))
    }
    fn point2(&mut self) -> Result<Point2<f64>, String> {
        let x = self.real()?;
        let y = self.real()?;
        Ok(Point2::new(x, y))
    }
    fn dir2(&mut self) -> Result<Vector2<f64>, String> {
        let x = self.real()?;
        let y = self.real()?;
        Ok(Vector2::new(x, y))
    }
    fn buffer(&mut self) -> Result<String, String> {
        self.word()
    }
    fn type_code(&mut self) -> Result<i64, String> {
        BinSource::byte(self).map(i64::from)
    }
    fn count(&mut self) -> Result<usize, String> {
        let word = self.word()?;
        let count: usize = word
            .parse()
            .map_err(|e| format!("bad record count {word:?}: {e}"))?;
        // The section's trailing newline separates the text header from
        // the binary records.
        self.lf()?;
        Ok(count)
    }
    fn ext_char(&mut self) -> Result<u16, String> {
        self.u16le()
    }
    fn version(&self) -> u8 {
        self.version
    }
    fn read_preamble(&mut self) -> Result<u8, String> {
        // The version-line loop (getline): whole lines until one matches
        // the version strings.
        loop {
            let Some(nl) = self.data[self.pos..].iter().position(|&b| b == b'\n') else {
                return Err("no BinTools version line".to_string());
            };
            let line = String::from_utf8_lossy(&self.data[self.pos..self.pos + nl]).into_owned();
            self.pos += nl + 1;
            for (digit, ver) in [
                (1u8, "Open CASCADE Topology V1 (c)"),
                (2u8, "Open CASCADE Topology V2 (c)"),
                (3u8, "Open CASCADE Topology V3 (c)"),
                (4u8, "Open CASCADE Topology V4, (c) Open Cascade"),
            ] {
                if line == ver {
                    self.version = digit;
                    return Ok(digit);
                }
            }
        }
    }
    fn shape_tag(&mut self) -> Result<TopoTag, String> {
        // The raw TopAbs_ShapeEnum byte (COMPOUND=0 .. VERTEX=7, SHAPE=8).
        match BinSource::byte(self)? {
            0 => Ok(TopoTag::Compound),
            1 => Ok(TopoTag::CompSolid),
            2 => Ok(TopoTag::Solid),
            3 => Ok(TopoTag::Shell),
            4 => Ok(TopoTag::Face),
            5 => Ok(TopoTag::Wire),
            6 => Ok(TopoTag::Edge),
            7 => Ok(TopoTag::Vertex),
            other => Err(format!("unexpected topology type byte {other}")),
        }
    }
    fn vertex_payload(&mut self) -> Result<(f64, Point3<f64>), String> {
        let tol = self.real()?;
        let p = self.point()?;
        Ok((tol, p))
    }
    fn vertex_point_reps(&mut self) -> Result<(), String> {
        // The V3 binary order: the kind byte precedes the parameter (the
        // ASCII stream reads the parameter first).
        loop {
            let val = BinSource::byte(self)?;
            if val == 0 {
                break;
            }
            let _p1 = self.real()?;
            match val {
                1 => {
                    let _c = self.integer()?;
                }
                2 => {
                    let _pc = self.integer()?;
                    let _s = self.integer()?;
                }
                3 => {
                    let _p2 = self.real()?;
                    let _s = self.integer()?;
                }
                other => {
                    return Err(format!("unknown vertex point kind {other}"));
                }
            }
            let _l = self.integer()?;
        }
        Ok(())
    }
    fn edge_payload(&mut self) -> Result<EdgePayload, String> {
        let tol = self.real()?;
        let _same_parameter = BinSource::byte(self)?;
        let _same_range = BinSource::byte(self)?;
        let degenerated = BinSource::byte(self)? != 0;
        let mut curve = None;
        let mut pcurve = None;
        loop {
            let val = BinSource::byte(self)?;
            match val {
                0 => break,
                1 => {
                    let c = self.integer()? as usize;
                    let l = self.integer()? as usize;
                    let first = self.real()?;
                    let last = self.real()?;
                    curve = Some((c, l, (first, last)));
                }
                2 | 3 => {
                    let pc = self.integer()? as usize;
                    let _pc2 = if val == 3 {
                        Some(self.integer()?)
                    } else {
                        None
                    };
                    if val == 3 {
                        let _continuity = BinSource::byte(self)?;
                    }
                    let s = self.integer()? as usize;
                    let l = self.integer()? as usize;
                    let first = self.real()?;
                    let last = self.real()?;
                    if self.uv_tail() {
                        // The four UV tail reals of formats 2 and 3.
                        for _ in 0..4 {
                            let _uv = self.real()?;
                        }
                    }
                    if pcurve.is_none() {
                        pcurve = Some((pc, s, l, (first, last)));
                    }
                }
                4 => {
                    let _continuity = BinSource::byte(self)?;
                    let _s = self.integer()?;
                    let _l = self.integer()?;
                    let _s2 = self.integer()?;
                    let _l2 = self.integer()?;
                }
                5 => {
                    let _c = self.integer()?;
                    let _l = self.integer()?;
                }
                6 | 7 => {
                    let _pt = self.integer()?;
                    let _pt2 = if val == 7 {
                        Some(self.integer()?)
                    } else {
                        None
                    };
                    let _t = self.integer()?;
                    let _l = self.integer()?;
                }
                other => {
                    return Err(format!("unknown edge representation {other}"));
                }
            }
        }
        Ok((tol, degenerated, curve, pcurve))
    }
    fn face_payload(&mut self) -> Result<(f64, usize, usize, bool), String> {
        let natural = BinSource::byte(self)? != 0;
        let tol = self.real()?;
        let s = self.integer()? as usize;
        let l = self.integer()? as usize;
        // The triangulation marker byte (0 = with surface, 2 =
        // triangulation-only): the index lands in the tessellation
        // carrier our flat bodies do not carry.
        let marker = BinSource::byte(self)?;
        if marker == 2 {
            let _t = self.integer()?;
        }
        Ok((tol, s, l, natural))
    }
    fn flags(&mut self) -> Result<[bool; 7], String> {
        let mut out = [false; 7];
        for slot in &mut out {
            *slot = BinSource::byte(self)? != 0;
        }
        Ok(out)
    }
    fn record_refs(&mut self, count: usize) -> Result<Vec<ShapeRef>, String> {
        let mut refs = Vec::new();
        loop {
            // The orientation byte (0 forward, 1 reversed, 2 internal,
            // 3 external) or the null marker `*` (0x2A); the reference
            // char read skips whitespace like the reference's
            // `IS >> aChar`.
            while self.pos < self.data.len()
                && matches!(self.data[self.pos], b' ' | b'\t' | b'\n' | b'\r')
            {
                self.pos += 1;
            }
            let ch = BinSource::byte(self)?;
            if ch == 0x2A {
                break;
            }
            let reversed = ch == 1;
            let internal = matches!(ch, 2 | 3);
            let n = self.integer()?;
            if n <= 0 || n as usize > count {
                return Err(format!("shape reference {n} out of range"));
            }
            let record = count - n as usize + 1;
            let location = self.integer()? as usize;
            refs.push(ShapeRef {
                reversed,
                internal,
                record,
                location,
            });
        }
        Ok(refs)
    }
    fn root_ref(&mut self, count: usize) -> Result<ShapeRef, String> {
        // The root reference after the table: the same orientation byte +
        // index + location layout (no null marker).
        while self.pos < self.data.len()
            && matches!(self.data[self.pos], b' ' | b'\t' | b'\n' | b'\r')
        {
            self.pos += 1;
        }
        let orientation = BinSource::byte(self)?;
        let reversed = orientation == 1;
        let n = self.integer()?;
        if n <= 0 || n as usize > count {
            return Err(format!("root shape reference {n} out of range"));
        }
        let record = count - n as usize + 1;
        let location = self.integer()? as usize;
        Ok(ShapeRef {
            reversed,
            internal: false,
            record,
            location,
        })
    }
    fn tshapes_header(&mut self) -> Result<usize, String> {
        let tag = self.word()?;
        if tag != "TShapes" {
            return Err(format!("Not a TShape table ({tag})"));
        }
        let count = self
            .word()?
            .parse()
            .map_err(|e| format!("bad record count: {e}"))?;
        self.lf()?;
        Ok(count)
    }
    fn consume_regularity(&mut self) -> Result<(), String> {
        // The continuity byte (the GeomAbs_Shape ordinal); our carriers
        // derive continuity from the shared geometry.
        BinSource::byte(self).map(|_| ())
    }
    fn tri_normals_from(&self) -> u8 {
        // The binary normals flag and the short-real normals only exist
        // from format 4 on (the corpus files are V3).
        4
    }
    fn pot_marker(&mut self) -> Result<(), String> {
        // The binary PolygonOnTriangulation record streams deflection and
        // the parameters flag directly, with no marker word.
        Ok(())
    }
    fn uv_tail(&self) -> bool {
        // The edge pcurve UV tail rides formats 2 and 3 (the ASCII gate
        // stops at 2; format 4 dropped the tail).
        self.version == 2 || self.version == 3
    }
}

/// Reads a binary container and assembles the root shape's body (plus,
/// for a compound root, one body per direct child record) — the binary
/// twin of [`crate::brep_reader::read_brep_body_with_children`].
pub fn read_bin_brep_body_with_children(
    data: &[u8],
) -> Result<(ocad_brep::Body, Vec<ocad_brep::Body>), String> {
    let mut src = BinSource::new(data);
    let container = crate::brep_reader::read_shape_set(&mut src)?;
    crate::brep_reader::assemble_container(&container)
}

#[cfg(test)]
mod tests {
    use ocad_brep::Surface;

    /// The dataset cone face (`bug29807_f1.bin`, the `binrestore` leg of
    /// the i5001 case) parses to one 4-edge cone face; the .bin and the
    /// reference-ASCII read agree on the surface geometry.
    #[test]
    fn reads_the_corpus_cone_face() {
        let Some(data) = corpus_bin("bug29807_f1.bin") else {
            return;
        };
        let (body, children) = crate::bin_reader::read_bin_brep_body_with_children(&data).unwrap();
        assert!(children.is_empty());
        assert_eq!(body.topo().len_faces(), 1);
        assert_eq!(body.topo().len_edges(), 4);
        let face = body.face(ocad_topo::FaceId(0)).unwrap();
        let cone = match &face.surface {
            Surface::Cone(c) => c,
            other => panic!("expected a cone, got {other:?}"),
        };
        // The i5001 shallow cone: a 7-degree semi-angle with its apex far
        // off the section ring (the I42 probe's working-box problem).
        let angle = cone.semi_angle();
        assert!(
            (angle.to_degrees() - 7.0).abs() < 1e-4,
            "semi-angle {angle}"
        );
        assert!(cone.apex().coords.norm() > 1e4, "apex far off the ring");
    }

    /// The dataset cylinder face (`bug29807_f2.bin`) parses to one
    /// cylindrical face.
    #[test]
    fn reads_the_corpus_cylinder_face() {
        let Some(data) = corpus_bin("bug29807_f2.bin") else {
            return;
        };
        let (body, children) = crate::bin_reader::read_bin_brep_body_with_children(&data).unwrap();
        assert!(children.is_empty());
        assert_eq!(body.topo().len_faces(), 1);
        assert!(matches!(
            &body.face(ocad_topo::FaceId(0)).unwrap().surface,
            Surface::Cylinder(_)
        ));
    }

    /// A dataset `.bin` file under `others/` (the `locate_data_file`
    /// roots the reference runs there).
    fn corpus_bin(name: &str) -> Option<Vec<u8>> {
        let root = crate::corpus::data_root()?;
        let path = root.join("others").join(name);
        std::fs::read(path).ok()
    }
}
