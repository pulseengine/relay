//! kani-cover-check: Kani exits 0 and prints `VERIFICATION:- SUCCESSFUL` even
//! when a harness's assumptions exclude every input, so a green exit is not
//! evidence (D-20261217-spec-cover). This reads a `cargo kani` log and fails
//! unless every harness verified AND carries at least one `kani::cover`, every
//! one of them SATISFIED. A log with no harness at all also fails.
//!
//! Usage: kani-cover-check <cargo-kani-log>   (exit 0 pass, 1 fail, 2 usage/IO)

mod kani_log;

use std::process::ExitCode;

/// Violations in a parsed log; empty means pass.
pub fn check(text: &str) -> (usize, usize, Vec<String>) {
    let logs = kani_log::parse_kani_log(text);
    let mut v = Vec::new();
    if logs.is_empty() {
        v.push("no `Checking harness` line: an empty log is not evidence".to_string());
    }
    let mut covers = 0;
    for (name, h) in &logs {
        if !h.verified {
            v.push(format!("{name}: not VERIFICATION:- SUCCESSFUL"));
        }
        if h.covers.is_empty() {
            v.push(format!("{name}: no kani::cover check"));
        }
        for (desc, status) in &h.covers {
            covers += 1;
            if status != "SATISFIED" {
                v.push(format!("{name}: cover \"{desc}\" is {status}"));
            }
        }
    }
    (logs.len(), covers, v)
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().collect();
    if args.len() != 2 || args[1].starts_with('-') {
        eprintln!("usage: kani-cover-check <cargo-kani-log>");
        return ExitCode::from(2);
    }
    let text = match std::fs::read_to_string(&args[1]) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("kani-cover-check: cannot read {}: {e}", args[1]);
            return ExitCode::from(2);
        }
    };
    let (harnesses, covers, v) = check(&text);
    for line in &v {
        println!("FAIL {line}");
    }
    if v.is_empty() {
        println!("kani-cover-check: PASS {harnesses} harnesses, {covers} covers, all SATISFIED");
        ExitCode::SUCCESS
    } else {
        println!(
            "kani-cover-check: FAIL {} violation(s) over {harnesses} harnesses, {covers} covers",
            v.len()
        );
        ExitCode::from(1)
    }
}

#[cfg(test)]
mod tests {
    use super::check;

    const GREEN: &str = include_str!("../tests/fixtures/fsafe-green.log");
    const IMPOSSIBLE: &str = include_str!("../tests/fixtures/fsafe-impossible-assume.log");

    #[test]
    fn real_green_log_passes() {
        let (h, c, v) = check(GREEN);
        assert_eq!((h, c), (7, 18));
        assert!(v.is_empty(), "{v:?}");
    }

    /// Control 1: an impossible assume. Kani still said SUCCESSFUL.
    #[test]
    fn impossible_assume_fails_though_kani_said_successful() {
        assert!(IMPOSSIBLE.contains("VERIFICATION:- SUCCESSFUL"));
        assert!(!IMPOSSIBLE.contains("VERIFICATION:- FAILED"));
        let (_, _, v) = check(IMPOSSIBLE);
        assert_eq!(v.len(), 4, "{v:?}");
        assert!(v.iter().all(|l| l.ends_with("is UNREACHABLE")));
    }

    /// Control 2: an empty log.
    #[test]
    fn empty_log_fails() {
        assert_eq!(check("").2.len(), 1);
        assert_eq!(
            check("Compiling relay-fsafe\nComplete - 0 successfully verified harnesses\n")
                .2
                .len(),
            1
        );
    }

    #[test]
    fn harness_without_cover_fails() {
        let log = "Checking harness m::h...\nCheck 1: m::h.assertion.1\n\t - Status: SUCCESS\n\t - Description: \"x\"\nVERIFICATION:- SUCCESSFUL\n";
        assert_eq!(check(log).2, vec!["m::h: no kani::cover check".to_string()]);
    }

    #[test]
    fn failed_harness_fails_even_with_satisfied_cover() {
        let log = "Checking harness m::h...\nCheck 1: m::h.cover.1\n\t - Status: SATISFIED\n\t - Description: \"c\"\nVERIFICATION:- FAILED\n";
        assert_eq!(
            check(log).2,
            vec!["m::h: not VERIFICATION:- SUCCESSFUL".to_string()]
        );
    }

    #[test]
    fn unsatisfiable_cover_fails() {
        let log = "Checking harness m::h...\nCheck 1: m::h.cover.1\n\t - Status: UNSATISFIABLE\n\t - Description: \"c\"\nVERIFICATION:- SUCCESSFUL\n";
        assert_eq!(
            check(log).2,
            vec!["m::h: cover \"c\" is UNSATISFIABLE".to_string()]
        );
    }
}
