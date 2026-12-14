//! The shape-orientation commands (the reference shape commands'
//! `orientation` / `treverse` / `complement` handler over the session's
//! stored shapes): one shared three-mode arm that sets or flips the
//! whole-shape orientation flag of every named shape.
//!
//! The ocad bodies carry the flag on [`ocad_brep::Body::orientation`]
//! (forward by default); the per-entity senses stay on the edge uses and
//! face uses and are not touched — a consumer composes the flag when it
//! takes the shape as a sub-shape. INTERNAL/EXTERNAL are kept as flag
//! values only; the ocad carriers have no interior/exterior region
//! semantics beyond the flag itself (the recorded model limit).

use ocad_topo::Orientation;

use crate::session::Session;

pub fn treverse(session: &mut Session, args: &[String]) -> Result<String, String> {
    apply(Orientation::flipped, session, args)
}

pub fn complement(session: &mut Session, args: &[String]) -> Result<String, String> {
    apply(Orientation::complemented, session, args)
}

/// `orientation name1 name2 .. F|R|E|I` — the selector is the LAST
/// argument and is consumed even when it names no direction; an
/// unrecognised selector leaves the flag at forward.
pub fn orientation(session: &mut Session, args: &[String]) -> Result<String, String> {
    // The reference guards on the command word included (n <= 2 fails).
    let n_with_word = args.len() + 1;
    if n_with_word <= 2 {
        return Err("Syntax error".to_string());
    }
    let selector = args.last().map(String::as_str).unwrap_or("");
    let ori = match selector.chars().next() {
        Some('F') => Orientation::Forward,
        Some('R') => Orientation::Reversed,
        Some('I') => Orientation::Internal,
        Some('E') => Orientation::External,
        // The reference switch falls through with the forward initialiser.
        _ => Orientation::Forward,
    };
    apply(|_| ori, session, &args[..args.len() - 1])
}

fn apply(
    flip: impl Fn(Orientation) -> Orientation,
    session: &mut Session,
    args: &[String],
) -> Result<String, String> {
    if args.is_empty() {
        return Err("Syntax error".to_string());
    }
    for name in args {
        // The reference skips a null lookup silently.
        if let Some(mut shape) = session.shape(name) {
            shape.orientation = flip(shape.orientation);
            session.set_shape(name, shape);
        }
    }
    Ok(String::new())
}

#[cfg(test)]
#[allow(clippy::unwrap_used, clippy::expect_used)]
mod tests {
    use super::*;
    use crate::commands;

    #[test]
    fn orientation_tables_match_the_flip_semantics() {
        for o in [
            Orientation::Forward,
            Orientation::Reversed,
            Orientation::Internal,
            Orientation::External,
        ] {
            assert_eq!(o.flipped().flipped(), o);
            assert_eq!(o.complemented().complemented(), o);
        }
        // Only F/R swap under flip, only I/E swap under complement.
        assert_eq!(Orientation::Internal.flipped(), Orientation::Internal);
        assert_eq!(Orientation::External.flipped(), Orientation::External);
        assert_eq!(Orientation::Forward.complemented(), Orientation::Forward);
        assert_eq!(Orientation::Reversed.complemented(), Orientation::Reversed);
    }

    /// The corpus form `orientation wire R` before an `add`, plus the
    /// arity and selector quirks of the shared handler.
    #[test]
    fn set_and_flip_leave_the_pool_intact() {
        let mut s = Session::new();
        commands::box_cmd(&mut s, &["b".into(), "1".into(), "1".into(), "1".into()]).unwrap();
        assert_eq!(s.shape("b").unwrap().orientation, Orientation::Forward);

        treverse(&mut s, &["b".into()]).unwrap();
        assert_eq!(s.shape("b").unwrap().orientation, Orientation::Reversed);

        // An unknown name is skipped like the reference's null lookup.
        treverse(&mut s, &["nope".into()]).unwrap();

        // The selector is consumed as the LAST token.
        orientation(&mut s, &["b".into(), "R".into()]).unwrap();
        assert_eq!(s.shape("b").unwrap().orientation, Orientation::Reversed);
        orientation(&mut s, &["b".into(), "I".into()]).unwrap();
        assert_eq!(s.shape("b").unwrap().orientation, Orientation::Internal);
        // An unrecognised selector falls through to forward.
        orientation(&mut s, &["b".into(), "Z".into()]).unwrap();
        assert_eq!(s.shape("b").unwrap().orientation, Orientation::Forward);
        // The failure arity: command word included (n <= 2).
        assert!(orientation(&mut s, &[]).is_err());
        assert!(orientation(&mut s, &["b".into()]).is_err());

        // Complement only swaps I/E: a forward flag stays.
        complement(&mut s, &["b".into()]).unwrap();
        assert_eq!(s.shape("b").unwrap().orientation, Orientation::Forward);
        orientation(&mut s, &["b".into(), "I".into()]).unwrap();
        complement(&mut s, &["b".into()]).unwrap();
        assert_eq!(s.shape("b").unwrap().orientation, Orientation::External);

        // The flag composes into the container at `add` time (the loop
        // senses flip) — covered by the topology tests of `add`.
    }
}
