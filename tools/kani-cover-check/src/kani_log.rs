//! Kani log parser, vendored verbatim from pulseengine/kiln
//! `kiln-build-core/src/proof_ledger.rs` at c9a6c0ab (kiln#776, proof-ledger
//! rule 7), MIT. Kept byte-identical so the shared checker that replaces it
//! after the pilot can be diffed against this copy.

use std::collections::{BTreeMap, BTreeSet};

/// One harness's result in a `cargo kani` log.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct HarnessLog {
    /// An exact `VERIFICATION:- SUCCESSFUL` line and no `VERIFICATION:- FAILED`.
    pub verified: bool,
    /// Each `kani::cover` check as (description, status). Kani reports
    /// SATISFIED, UNSATISFIABLE or UNREACHABLE, and an UNSATISFIABLE or
    /// UNREACHABLE cover still ends in `VERIFICATION:- SUCCESSFUL`.
    pub covers: Vec<(String, String)>,
}

/// Parse `cargo kani` output: harness name -> its result.
///
/// A harness is verified only if its section has an exact
/// `VERIFICATION:- SUCCESSFUL` line and no `VERIFICATION:- FAILED` line, and it
/// was checked only once (a second `Checking harness` for the same name with a
/// failure keeps it failed). A cover is a `Check N: <harness>.cover.K` entry;
/// its `- Status:` and `- Description:` lines follow it.
pub fn parse_kani_log(text: &str) -> BTreeMap<String, HarnessLog> {
    let mut out: BTreeMap<String, HarnessLog> = BTreeMap::new();
    let mut failed: BTreeSet<String> = BTreeSet::new();
    let mut current: Option<String> = None;
    // (status, description) of the cover check being read.
    let mut cover: Option<(Option<String>, Option<String>)> = None;
    let flush = |out: &mut BTreeMap<String, HarnessLog>,
                 current: &Option<String>,
                 cover: &mut Option<(Option<String>, Option<String>)>| {
        if let (Some(name), Some((status, desc))) = (current, cover.take()) {
            out.entry(name.clone()).or_default().covers.push((
                desc.unwrap_or_default(),
                status.unwrap_or_else(|| "NO STATUS".to_string()),
            ));
        }
    };
    for line in text.lines() {
        let t = line.trim();
        if let Some(rest) = t.strip_prefix("Checking harness ") {
            flush(&mut out, &current, &mut cover);
            let name = rest.trim().trim_end_matches('.').trim().to_string();
            out.entry(name.clone()).or_default();
            current = Some(name);
        } else if t.starts_with("Check ") && t.contains(": ") {
            flush(&mut out, &current, &mut cover);
            if t.contains(".cover.") {
                cover = Some((None, None));
            }
        } else if let Some(s) = t.strip_prefix("- Status: ") {
            if let Some((status, _)) = cover.as_mut() {
                *status = Some(s.trim().to_string());
            }
        } else if let Some(d) = t.strip_prefix("- Description: ") {
            if let Some((_, desc)) = cover.as_mut() {
                *desc = Some(d.trim().trim_matches('"').to_string());
            }
        } else if t == "VERIFICATION:- SUCCESSFUL" {
            flush(&mut out, &current, &mut cover);
            if let Some(name) = &current {
                out.entry(name.clone()).or_default().verified = true;
            }
        } else if t == "VERIFICATION:- FAILED" {
            flush(&mut out, &current, &mut cover);
            if let Some(name) = &current {
                failed.insert(name.clone());
            }
        }
    }
    flush(&mut out, &current, &mut cover);
    for name in &failed {
        if let Some(h) = out.get_mut(name) {
            h.verified = false;
        }
    }
    out
}
