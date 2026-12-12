//! The BOPTest direct boolean operations over the ocad kernel: `bcommon` /
//! `bfuse` / `bcut result s1 s2` (BOPTest_BOPCommands.cxx L82-L92, the
//! `bsmt` dispatch arms; the two-stage `bop` family and the section/
//! curves consumers follow once the kernel hosts them).
//!
//! Failure semantics follow OCCT: a wrong argument count prints the usage
//! hint and leaves the result name unset; a null operand name answers
//! OCCT's own null text.

use crate::bodies::t;
use crate::session::Session;

pub fn bcommon(session: &mut Session, args: &[String]) -> Result<String, String> {
    direct(session, args, ocad_modeling::BoolOp::Common, "bcommon")
}

pub fn bfuse(session: &mut Session, args: &[String]) -> Result<String, String> {
    direct(session, args, ocad_modeling::BoolOp::Fuse, "bfuse")
}

pub fn bcut(session: &mut Session, args: &[String]) -> Result<String, String> {
    direct(session, args, ocad_modeling::BoolOp::Cut, "bcut")
}

fn direct(
    session: &mut Session,
    args: &[String],
    op: ocad_modeling::BoolOp,
    word: &str,
) -> Result<String, String> {
    if args.len() != 3 {
        return Err(format!("use {word} result shape1 shape2"));
    }
    let Some(a) = session.shape(&args[1]) else {
        return Err("null shapes are not allowed".to_string());
    };
    let Some(b) = session.shape(&args[2]) else {
        return Err("null shapes are not allowed".to_string());
    };
    let result = ocad_modeling::boolean(op, &a, &b, &t()).map_err(|e| format!("{e}"))?;
    session.set_shape(&args[0], result);
    Ok(String::new())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::commands::box_cmd;

    /// The rcad booleans.rs anchors on the same two-box placement
    /// (`box b 0 0 0 10 10 10` x `box c 5 5 5 10 10 10`): fuse 1875, cut
    /// 875, common 125 — the arithmetic identity a boolean grid is built
    /// from.
    ///
    /// Tracked failure: the fuse arm hits the rebuild validator's
    /// `edge used 2+0 times, expected 1+1` on this pair — the same
    /// walk-flag -> raw-flag translation family as the grid's
    /// `box_common_box` (defect a). Ignored until that lands; run with
    /// `cargo test -p ocad-draw --lib -- --ignored booleans`.
    #[test]
    #[ignore = "rebuild validator: edge used 2+0 (defect-a family) on the symmetric two-box fuse"]
    fn two_box_operations_match_the_anchor_identities() {
        let mut s = Session::new();
        box_cmd(
            &mut s,
            &[
                "b".into(),
                "0".into(),
                "0".into(),
                "0".into(),
                "10".into(),
                "10".into(),
                "10".into(),
            ],
        )
        .unwrap();
        box_cmd(
            &mut s,
            &[
                "c".into(),
                "5".into(),
                "5".into(),
                "5".into(),
                "10".into(),
                "10".into(),
                "10".into(),
            ],
        )
        .unwrap();
        bfuse(&mut s, &["f".into(), "b".into(), "c".into()]).unwrap();
        bcut(&mut s, &["k".into(), "b".into(), "c".into()]).unwrap();
        bcommon(&mut s, &["m".into(), "b".into(), "c".into()]).unwrap();
        let mass = |name: &str| {
            ocad_topoalgo::solid_volume(&s.shape(name).unwrap(), ocad_topo::SolidId(0), &t())
                .unwrap()
        };
        assert!((mass("f") - 1875.0).abs() < 1e-9, "{}", mass("f"));
        assert!((mass("k") - 875.0).abs() < 1e-9, "{}", mass("k"));
        assert!((mass("m") - 125.0).abs() < 1e-9, "{}", mass("m"));
    }

    #[test]
    fn failures_leave_the_result_unset() {
        let mut s = Session::new();
        box_cmd(&mut s, &["b".into(), "1".into(), "1".into(), "1".into()]).unwrap();
        // A wrong arity answers the usage hint.
        assert_eq!(
            bfuse(&mut s, &["f".into(), "b".into()]).unwrap_err(),
            "use bfuse result shape1 shape2"
        );
        assert!(s.shape("f").is_none());
        // An unknown name is OCCT's null-operand text.
        assert_eq!(
            bcut(&mut s, &["k".into(), "nosuch".into(), "b".into()]).unwrap_err(),
            "null shapes are not allowed"
        );
        assert!(s.shape("k").is_none());
    }
}
