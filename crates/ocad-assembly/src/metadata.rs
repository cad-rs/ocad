//! Names, identifiers and colours carried by definitions and occurrences.

use std::collections::{BTreeMap, BTreeSet};

/// Descriptive metadata for a definition or an occurrence (L-06).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Metadata {
    /// Display or product name.
    pub name: String,
    /// Part or product number, when the source carries one.
    pub number: Option<String>,
    /// Free-form description.
    pub description: String,
    /// Fill colour in the source's normalised RGB range when known.
    pub colour: Option<[f64; 3]>,
    /// Per-face fill colours keyed by `(body index, face index)`.
    pub face_colours: BTreeMap<(u32, u32), [f64; 3]>,
    /// Per-face hidden flags keyed by `(body index, face index)`.
    pub hidden_faces: BTreeSet<(u32, u32)>,
}

impl Metadata {
    /// Metadata with a name and no other fields.
    pub fn named(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            ..Self::default()
        }
    }

    /// Attaches a part or product number.
    pub fn with_number(mut self, number: impl Into<String>) -> Self {
        self.number = Some(number.into());
        self
    }

    /// Attaches a description.
    pub fn with_description(mut self, description: impl Into<String>) -> Self {
        self.description = description.into();
        self
    }

    /// Attaches an RGB colour in the source's normalised range.
    pub fn with_colour(mut self, colour: [f64; 3]) -> Self {
        self.colour = Some(colour);
        self
    }

    /// Attaches a per-face RGB colour keyed by body and face index.
    pub fn with_face_colour(mut self, body: u32, face: u32, colour: [f64; 3]) -> Self {
        self.face_colours.insert((body, face), colour);
        self
    }

    /// Marks one face hidden.
    pub fn with_hidden_face(mut self, body: u32, face: u32) -> Self {
        self.hidden_faces.insert((body, face));
        self
    }

    /// Effective colour of one face, falling back to the part colour.
    pub fn face_colour(&self, body: u32, face: u32) -> Option<[f64; 3]> {
        self.face_colours
            .get(&(body, face))
            .copied()
            .or(self.colour)
    }

    /// Whether one face is visible.
    pub fn face_visible(&self, body: u32, face: u32) -> bool {
        !self.hidden_faces.contains(&(body, face))
    }

    /// Layers this metadata over `base`: each field set here replaces the
    /// base field, while empty names, empty descriptions and missing numbers
    /// or colours keep the base value. Used to resolve an occurrence's
    /// metadata over its definition's.
    pub fn overlay(&self, base: &Metadata) -> Metadata {
        Metadata {
            name: if self.name.is_empty() {
                base.name.clone()
            } else {
                self.name.clone()
            },
            number: self.number.clone().or_else(|| base.number.clone()),
            description: if self.description.is_empty() {
                base.description.clone()
            } else {
                self.description.clone()
            },
            colour: self.colour.or(base.colour),
            face_colours: {
                let mut colours = base.face_colours.clone();
                colours.extend(self.face_colours.iter().map(|(key, value)| (*key, *value)));
                colours
            },
            hidden_faces: {
                let mut hidden = base.hidden_faces.clone();
                hidden.extend(self.hidden_faces.iter().copied());
                hidden
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn face_metadata_overlays_by_body_and_face_index() {
        let base = Metadata::named("part")
            .with_colour([0.1, 0.1, 0.1])
            .with_face_colour(0, 2, [1.0, 0.0, 0.0])
            .with_hidden_face(0, 1);
        let overlay = Metadata::named("occ")
            .with_face_colour(0, 2, [0.0, 1.0, 0.0])
            .with_face_colour(1, 0, [0.0, 0.0, 1.0])
            .with_hidden_face(1, 3);
        let effective = overlay.overlay(&base);
        assert_eq!(effective.face_colour(0, 2), Some([0.0, 1.0, 0.0]));
        assert_eq!(effective.face_colour(1, 0), Some([0.0, 0.0, 1.0]));
        assert_eq!(effective.face_colour(0, 9), Some([0.1, 0.1, 0.1]));
        assert!(!effective.face_visible(0, 1));
        assert!(!effective.face_visible(1, 3));
        assert!(effective.face_visible(0, 2));
    }
}
