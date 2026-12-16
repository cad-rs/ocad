//! The intss tolerance-family pin: each row runs the original corpus case
//! unchanged through the ocad runtime and checks our reported section
//! tolerance stays inside the reference's own approximation-noise band.
//! The per-case ceilings are the largest `Tolerance Reached` value the
//! reference interpreter printed while replaying the same cases (the
//! provenance and per-case table live in docs/tech-selection.md §69).
//! The corpus checkreal gates compare against the reference's archived
//! noise value and are deliberately not loosened; this pin records the
//! band the honest 3D deviation must not exceed.

use ocad_draw::corpus::{missing_prerequisite, run_corpus_case_epilogued, tests_root};

struct Row {
    case: &'static str,
    /// Our result variables (the Tcl variables the case's regexp sets).
    vars: &'static [&'static str],
    /// Reference noise ceiling: max reported tolerance over the case's
    /// bopcurves calls (reference 8.0.1 and 8.0.2 replay identically).
    band: f64,
    /// Reference result curve count; `None` for rows with a recorded
    /// residual count divergence (docs/tech-selection.md §69/§71; currently
    /// bug26509_1 and bug26509_6).
    reference_count: Option<usize>,
}

const ROWS: [Row; 27] = [
    Row {
        case: "bug23948_1",
        vars: &["Toler"],
        band: 9.208571689344139e-7,
        reference_count: Some(2),
    },
    Row {
        case: "bug25890",
        vars: &["Toler"],
        band: 1.5361107690544547e-7,
        reference_count: Some(1),
    },
    Row {
        case: "bug30354",
        vars: &["Toler1", "Toler2"],
        band: 1.0e-7,
        reference_count: Some(1),
    },
    Row {
        case: "bug26509_1",
        vars: &["Toler"],
        band: 3.6450895771934056e-7,
        reference_count: None,
    },
    Row {
        case: "bug26509_2",
        vars: &["Toler"],
        band: 3.645042373598708e-7,
        reference_count: Some(1),
    },
    Row {
        case: "bug26509_3",
        vars: &["Toler"],
        band: 3.645041987731979e-7,
        reference_count: Some(2),
    },
    Row {
        case: "bug26509_4",
        vars: &["Toler"],
        band: 3.6450414533232773e-7,
        reference_count: Some(2),
    },
    Row {
        case: "bug26509_5",
        vars: &["Toler"],
        band: 3.645041822726042e-7,
        reference_count: Some(2),
    },
    Row {
        case: "bug26509_6",
        vars: &["Toler"],
        band: 3.645041811522317e-7,
        reference_count: None,
    },
    Row {
        case: "bug26684_1",
        vars: &["Tolerance", "Tolerance_2d"],
        band: 1.4878346392709334e-7,
        reference_count: Some(3),
    },
    Row {
        case: "bug26684_2",
        vars: &["Tolerance", "Tolerance_2d"],
        band: 0.0004049792484511947,
        reference_count: Some(2),
    },
    Row {
        case: "bug29807_i1001",
        vars: &["Toler"],
        band: 0.0001529737933623537,
        reference_count: Some(2),
    },
    Row {
        case: "bug29807_i1006",
        vars: &["Toler"],
        band: 0.0016057966432956234,
        reference_count: Some(2),
    },
    Row {
        case: "bug29807_i2001",
        vars: &["Toler"],
        band: 2.693336906196208e-8,
        reference_count: Some(2),
    },
    Row {
        case: "bug29807_i2002",
        vars: &["Toler"],
        band: 2.9119212182491625e-7,
        reference_count: Some(2),
    },
    Row {
        case: "bug29807_i2003",
        vars: &["Toler"],
        band: 2.412545136524861e-8,
        reference_count: Some(2),
    },
    Row {
        case: "bug29807_i2004",
        vars: &["Toler"],
        band: 2.6039507152032206e-7,
        reference_count: Some(2),
    },
    Row {
        case: "bug29807_i2005",
        vars: &["Toler"],
        band: 6.4774617008685355e-6,
        reference_count: Some(2),
    },
    Row {
        case: "bug29807_i2006",
        vars: &["Toler"],
        band: 2.5480549832034465e-7,
        reference_count: Some(2),
    },
    Row {
        case: "bug29807_i3001",
        vars: &["Toler"],
        band: 0.00015297379334372192,
        reference_count: Some(2),
    },
    Row {
        case: "bug29807_i3003",
        vars: &["Toler"],
        band: 5.096389118839315e-5,
        reference_count: Some(2),
    },
    Row {
        case: "bug29807_i4001",
        vars: &["Toler"],
        band: 2.693337154924723e-8,
        reference_count: Some(2),
    },
    Row {
        case: "bug29807_i4002",
        vars: &["Toler"],
        band: 2.9119209588131256e-7,
        reference_count: Some(2),
    },
    Row {
        case: "bug29807_i4003",
        vars: &["Toler"],
        band: 2.4125471737707365e-8,
        reference_count: Some(2),
    },
    Row {
        case: "bug29807_i4004",
        vars: &["Toler"],
        band: 2.6039674326940557e-7,
        reference_count: Some(2),
    },
    Row {
        case: "bug29807_i4005",
        vars: &["Toler"],
        band: 6.477461853785382e-6,
        reference_count: Some(2),
    },
    Row {
        case: "bug30082_1",
        vars: &["Toler"],
        band: 7.075430328703705e-7,
        reference_count: Some(1),
    },
];

const EPILOGUE: &str = r#"
foreach v {Toler Toler1 Toler2 Tolerance Tolerance_2d} {
  if {[info exists $v]} { puts "@TVAR $v [set $v]" }
}
if {[catch {set _curves [directory c_*]}]} { set _curves {} }
puts "@NCUR [llength $_curves]"
"#;

#[test]
#[allow(clippy::unwrap_used, clippy::expect_used)]
fn tolerance_family_stays_inside_the_reference_noise_band() {
    if let Some(reason) = missing_prerequisite() {
        eprintln!("SKIP: {reason}");
        return;
    }
    let root = tests_root().expect("checked above");
    let mut checked = 0usize;
    for row in &ROWS {
        let (wrapper, report) =
            run_corpus_case_epilogued(&root, "lowalgos", "intss", row.case, EPILOGUE);
        let _ = std::fs::remove_file(wrapper);
        let mut values = Vec::new();
        let mut count: Option<usize> = None;
        for line in report.stdout.lines() {
            if let Some(rest) = line.strip_prefix("@TVAR ") {
                let mut parts = rest.split_whitespace();
                let name = parts.next().unwrap_or("");
                if row.vars.contains(&name) {
                    let value: f64 = parts
                        .next()
                        .unwrap_or_else(|| panic!("{}: missing {name} value", row.case))
                        .parse()
                        .unwrap_or_else(|e| panic!("{}: {name} parse: {e}", row.case));
                    values.push(value);
                }
            } else if let Some(rest) = line.strip_prefix("@NCUR ") {
                count = rest.trim().parse().ok();
            }
        }
        assert_eq!(
            values.len(),
            row.vars.len(),
            "{}: expected tolerances {:?}, got {values:?}\n{}",
            row.case,
            row.vars,
            report.stdout
        );
        for (name, value) in row.vars.iter().zip(values.iter()) {
            assert!(
                value.is_finite() && *value <= row.band,
                "{}: our {name} = {value} exceeds the reference noise band {}",
                row.case,
                row.band
            );
        }
        if let Some(expected) = row.reference_count {
            assert_eq!(
                count,
                Some(expected),
                "{}: our curve count differs from the reference ({expected})\n{}",
                row.case,
                report.stdout
            );
        }
        checked += 1;
    }
    assert_eq!(checked, ROWS.len());
}
