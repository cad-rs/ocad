//! Names, identifiers and colours carried by definitions and occurrences.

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
        }
    }
}
