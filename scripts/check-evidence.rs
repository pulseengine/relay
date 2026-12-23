#!/usr/bin/env rust-script
//! Does every `verified` artifact rest on evidence that exists and runs?
//!
//! WHY THIS EXISTS (#415, SWREQ-RELAY-EVIDENCE-P01). A census of the
//! verification artifacts found `verified` statuses whose cited evidence cannot
//! execute: a "Gazebo" run that builds the stub backend (no `--features
//! gazebo`), a `cd` that cannot reach the next step (each step is its own
//! subprocess), MC/DC claims whose steps are `$WITNESS` and `/path/to/...`
//! placeholders. A `verified` status on evidence that cannot run is the
//! traceability form of a gate that cannot fail.
//!
//! ONE SOURCE OF TRUTH FOR "DOES THIS STEP RUN". Steps are not re-classified
//! here: this tool reads the verification gate's own dry-run labels
//! (scripts/run-falcon-verification.py --dry-run over ALL artifacts). A step
//! counts as executed evidence if the gate runs it (`dry-run`, and the record
//! carries a tag the gate's own sweep selects, see below), the required
//! Kani gate does (`enforced-by-kani-gate`), or it is a `bazel test` of a
//! //proofs/lean, //proofs/rocq or //proofs/gappa target — the gate labels those
//! bench-only, but lean.yml and rocq.yml run `//proofs/lean:all` and
//! `//proofs/rocq:all //proofs/gappa:all` on every main push, and both were
//! green on 9eacd4a and 916fbca (measured 2026-09-17). `enforced-by-verus-gate`
//! is NOT counted: verus.yml failed on those same commits and has verified
//! nothing since 2026-09-11 (#405), so today that label is a claim, not
//! evidence. Artifacts resting on it alone are reported apart.
//!
//! OTHER WORKFLOWS THAT RUN A STEP are read from the workflow file itself, never
//! from a copy here ([`Workflows::runs`]): `bazel build //:x` counts if
//! bazel.yml's MUST list names the target and its WAIVED list doesn't;
//! `spar parse`, `spar analyze --root R` and `spar codegen --root R` count for
//! the roots of spar/wit-codegen.tsv; any other step can name its workflow in a
//! comment, `# ci: gazebo.yml: <text of the command there>`, and counts if that
//! text stands in a line of that file that is not a comment.
//!
//! THE DRY RUN HERE COVERS EVERY RECORD, THE GATE'S SWEEP DOES NOT. Its default
//! filter is read from verification-gate.yml. A record without a tag it selects
//! is run by nobody after the pull request that named it, so its `dry-run` steps
//! don't count (36 of 204 verified records on main 72f1e7ea). A plain `cargo test`
//! of a workspace crate still does: ci.yml runs the whole workspace.
//!
//! EVERY STEP COUNTS, not one of them. A verified artifact with a step that
//! nothing runs (a Kani step the gate waives is one) fails, unless the step says `# measured locally`; those are
//! listed apart and must not be counted as verified on a release page.
//!
//! VERIFIED MEANS THE CONDITION IS SHOWN, not that the steps passed. A verified
//! artifact that is not in scripts/evidence-without-table.txt (those verified
//! before the table was asked for; ids only ever leave that list, which
//! check-verification-independence.sh enforces) carries `clauses`: one entry per
//! clause of what it verifies, with the number of the step that shows it, or
//! `not shown`. An entry `not shown` keeps the artifact from being verified.
//! A verified requirement that is not in the list needs a verified verifier with
//! such a table.
//! This tool sees that the table is there and complete in form; whether a step
//! really shows its clause is for a reader who did not write the record.
//!
//! Findings on `verified`/`accepted` artifacts fail (exit 1); findings on other
//! statuses are reported but do not fail. Exit 2 = could not evaluate.
//!
//! Usage:
//!   scripts/check-evidence.rs                      # runs the gate dry-run itself
//!   scripts/check-evidence.rs --dry-run-file out.txt
//!   rust-script --test scripts/check-evidence.rs
//!
//! ```cargo
//! [dependencies]
//! anyhow = "1"
//! serde_yaml = "0.9"
//! toml = "0.8"
//! regex = "1"
//! walkdir = "2"
//! ```

use anyhow::{bail, Context, Result};
use regex::Regex;
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

#[derive(Debug, Clone)]
struct Step {
    label: String,
    cmd: String,
}

/// What a step citation is checked against.
struct Tree {
    root: PathBuf,
    /// package name -> crate directory
    packages: BTreeMap<String, PathBuf>,
}

impl Tree {
    fn exists(&self, rel: &str) -> bool {
        self.root.join(rel).exists()
    }

    /// Does any `fn` under the crate's directory contain `needle`?
    fn has_fn_containing(&self, pkg: &str, needle: &str) -> bool {
        let Some(dir) = self.packages.get(pkg) else { return false };
        // cargo's filter matches the test PATH, so a module name matches too.
        // `mod x;` (an out-of-line module, e.g. after a test module moves to
        // its own file) is as valid a filter target as `mod x {`.
        let pat = Regex::new(&format!(r"\b(?:fn\s+\w*{n}\w*\s*[<({{]|mod\s+\w*{n}\w*\s*[{{;])", n = regex::escape(needle))).expect("escaped regex");
        walkdir::WalkDir::new(dir)
            .into_iter()
            .filter_map(|e| e.ok())
            .filter(|e| e.path().extension().is_some_and(|x| x == "rs"))
            .filter(|e| !e.path().components().any(|c| c.as_os_str() == "target"))
            .any(|e| std::fs::read_to_string(e.path()).map(|t| pat.is_match(&t)).unwrap_or(false))
    }
}

/// What the CI workflows outside the verification gate run.
#[derive(Default)]
struct Workflows {
    /// file name -> text without comment lines
    text: BTreeMap<String, String>,
    bazel_built: Vec<String>,
    bazel_waived: Vec<String>,
    spar_roots: Vec<String>,
    /// the tags the verification gate's default sweep selects
    gate_tags: Vec<String>,
    /// crates that ci.yml's `cargo test --workspace` tests
    tested: Vec<String>,
}

/// The tags of the gate's default filter: `(has-tag "a")` or an `or` of those.
/// Any other form gives none, so that `run` refuses instead of guessing.
fn sweep_tags(gate: &str) -> Vec<String> {
    let form = Regex::new(r#"(?m)^\s*DEFAULT='((?:\(has-tag "[\w-]+"\))|(?:\(or(?: \(has-tag "[\w-]+"\))+\)))'\s*$"#).unwrap();
    let tag = Regex::new(r#"has-tag "([\w-]+)""#).unwrap();
    form.captures(gate).map(|c| tag.captures_iter(&c[1]).map(|t| t[1].to_owned()).collect()).unwrap_or_default()
}

/// The words of a shell assignment `NAME="..."` in a workflow, over lines;
/// `None` if the assignment is not there.
fn words_of(text: &str, name: &str) -> Option<Vec<String>> {
    let re = Regex::new(&format!(r#"(?m)^\s*{name}="([^"$]*)""#)).unwrap();
    re.captures(text).map(|c| c[1].split_whitespace().map(str::to_owned).collect())
}

impl Workflows {
    fn read(root: &Path) -> Result<Self> {
        let mut w = Workflows::default();
        for e in std::fs::read_dir(root.join(".github/workflows")).context("reading .github/workflows")? {
            let p = e?.path();
            if p.extension().is_some_and(|x| x == "yml") {
                let t = std::fs::read_to_string(&p)?;
                let code: Vec<&str> = t.lines().filter(|l| !l.trim_start().starts_with('#')).collect();
                w.text.insert(p.file_name().unwrap().to_string_lossy().into_owned(), code.join("\n"));
            }
        }
        if let Some(t) = w.text.get("bazel.yml").filter(|t| t.contains("bazel build $TARGETS")) {
            w.bazel_built = words_of(t, "MUST").unwrap_or_default();
            w.bazel_waived = words_of(t, "WAIVED").context("bazel.yml's WAIVED list can't be read any more; refusing to guess")?;
        }
        if w.has("spar.yml", "/swc\" --spar") {
            w.spar_roots = std::fs::read_to_string(root.join("spar/wit-codegen.tsv"))?
                .lines()
                .filter(|l| !l.trim_start().starts_with('#'))
                .filter_map(|l| l.split('\t').next())
                .filter(|r| !r.trim().is_empty())
                .map(str::to_owned)
                .collect();
        }
        if let Some(t) = w.text.get("verification-gate.yml") {
            w.gate_tags = sweep_tags(t);
        }
        if w.has("ci.yml", "run: cargo test --locked --workspace --all-targets") {
            let doc: toml::Value = toml::from_str(&std::fs::read_to_string(root.join("Cargo.toml"))?)?;
            for m in doc["workspace"]["members"].as_array().into_iter().flatten().filter_map(|m| m.as_str()) {
                let c: toml::Value = toml::from_str(&std::fs::read_to_string(root.join(m).join("Cargo.toml"))?)
                    .with_context(|| format!("reading the workspace member {m}"))?;
                w.tested.extend(c["package"]["name"].as_str().map(str::to_owned));
            }
        }
        Ok(w)
    }

    fn has(&self, file: &str, needle: &str) -> bool {
        self.text.get(file).is_some_and(|t| t.contains(needle))
    }

    /// Does a workflow outside the gate run this step?
    fn runs(&self, cmd: &str) -> bool {
        let (code, note) = cmd.split_once("  #").unwrap_or((cmd, ""));
        let words: Vec<&str> = code.split_whitespace().collect();
        let root_of = || words.iter().position(|w| *w == "--root").and_then(|i| words.get(i + 1));
        match words.as_slice() {
            ["bazel", "test", rest @ ..] => {
                let t: Vec<_> = rest.iter().filter(|w| !w.starts_with("--")).collect();
                !t.is_empty()
                    && t.iter().all(|t| {
                        (t.starts_with("//proofs/lean:") && self.has("lean.yml", "bazel test //proofs/lean:all"))
                            || ((t.starts_with("//proofs/rocq:") || t.starts_with("//proofs/gappa:"))
                                && self.has("rocq.yml", "bazel test //proofs/rocq:all //proofs/gappa:all"))
                    })
            }
            // Only the plain form: a feature, another manifest, `--ignored` or a
            // second command is not what ci.yml runs.
            ["cargo", "test", "-p", krate, rest @ ..] => {
                self.tested.iter().any(|t| t == krate)
                    && rest.iter().all(|w| {
                        *w == "--lib" || *w == "--test" || w.chars().all(|c| c.is_alphanumeric() || "_:-".contains(c)) && !w.starts_with('-')
                    })
            }
            // Never by comment: a waived target stands in the file as well.
            ["bazel", "build", rest @ ..] => {
                let t: Vec<_> = rest.iter().filter(|w| !w.starts_with("--")).collect();
                !t.is_empty()
                    && t.iter().all(|t| {
                        self.bazel_built.iter().any(|b| b == *t) && !self.bazel_waived.iter().any(|b| b == *t)
                    })
            }
            ["spar", "parse", files @ ..] => {
                !files.is_empty()
                    && files.iter().all(|f| f.starts_with("spar/") && f.ends_with(".aadl"))
                    && self.has("spar.yml", "parse spar/*.aadl")
            }
            ["spar", "analyze", ..] => root_of().is_some_and(|r| self.spar_roots.iter().any(|x| x == r)),
            ["spar", "codegen", ..] => {
                code.contains("--format wit") && root_of().is_some_and(|r| self.spar_roots.iter().any(|x| x == r))
            }
            _ => Regex::new(r"\bci: ([a-z0-9-]+\.yml): (.+)$")
                .unwrap()
                .captures(note)
                .is_some_and(|c| c[2].trim().len() >= 12 && self.has(&c[1], c[2].trim())),
        }
    }
}

/// What the artifact YAML says about one verifier, beyond its steps.
#[derive(Default, Clone)]
struct Record {
    /// the record's type, e.g. `sw-req`
    kind: String,
    /// the ids it links to with `verifies`
    verifies: Vec<String>,
    status: String,
    steps: usize,
    tags: Vec<String>,
    /// not among those verified before the table was asked for
    needs_table: bool,
    /// (clause, shown by); `None` = the record has no table.
    clauses: Option<Vec<(String, String)>>,
}

/// Every reason the clause table of a verified artifact is not complete.
fn check_clauses(rec: &Record) -> Vec<String> {
    let due = rec.needs_table;
    let Some(rows) = &rec.clauses else {
        return if due { vec!["no `clauses` table: which step shows which clause of the condition?".into()] } else { vec![] };
    };
    let mut out = Vec::new();
    if rows.is_empty() {
        out.push("the `clauses` table is empty".to_string());
    }
    for (clause, by) in rows {
        let steps: Vec<Option<usize>> = by.split(',').map(|n| n.trim().parse().ok()).collect();
        if clause.trim().is_empty() {
            out.push("a row of `clauses` names no clause".into());
        } else if by.trim() == "not shown" {
            out.push(format!("clause not shown: {clause}"));
        } else if !steps.iter().all(|n| n.is_some_and(|n| n >= 1 && n <= rec.steps)) {
            out.push(format!("clause `{clause}`: `{by}` is not a step of this record (1 to {})", rec.steps));
        }
    }
    out
}

const KNOWN_ENV: &[&str] = &["HOME", "PATH", "PWD", "REPO", "RUNNER_TEMP", "CARGO_TARGET_DIR", "TMPDIR"];

/// `cmd` with single-quoted segments removed. The shell expands nothing inside
/// '...', so `$VAR` and `<name>` there are literal text (a grep pattern, say),
/// not an unset variable or an unfilled placeholder.
fn unquoted(cmd: &str) -> String {
    let mut out = String::with_capacity(cmd.len());
    let mut in_single = false;
    for ch in cmd.chars() {
        if ch == '\'' {
            in_single = !in_single;
            continue;
        }
        if !in_single {
            out.push(ch);
        }
    }
    out
}

/// Every reason one step's citation does not resolve. Pure given `tree`.
fn check_step(cmd: &str, tree: &Tree) -> Vec<String> {
    let mut out = Vec::new();
    let expanded = unquoted(cmd);

    // A step that is only `cd <dir>`: each step is its own subprocess, so it
    // changes nothing for the next one.
    if Regex::new(r"^\s*cd\s+\S+\s*$").unwrap().is_match(cmd) {
        out.push("a lone `cd` — steps run as separate processes, the next step starts at the repo root".into());
    }

    // Commands the GATE'S RUNNERS do not have. A step can exist, resolve and
    // run on a laptop and still be unrunnable where the gate executes it —
    // which is a step that verifies nothing. `gh` is the measured case: it is
    // not installed on the self-hosted fleet (#153/#436), and an artifact that
    // cited `gh pr view` as its evidence failed the gate with rc=127 on
    // 2026-09-18. Composite actions install it for WORKFLOWS; an artifact step
    // gets no such help.
    if Regex::new(r"(?:^|[\s;&|(])gh\s").unwrap().is_match(&expanded) {
        out.push(
            "`gh` is not installed on the gate's runners — this step cannot run where it is checked (#153/#436)"
                .into(),
        );
    }

    // Placeholders that were never filled in.
    if cmd.contains("/path/to/") {
        out.push("placeholder path `/path/to/…`".into());
    }
    // Variables the step ASSIGNS itself (`OUT=/tmp/x … $OUT`) are defined for
    // the rest of that command, so they are not placeholders.
    let assigned: Vec<String> = Regex::new(r"(?:^|[;&|(]|\s)([A-Z][A-Z0-9_]*)=")
        .unwrap()
        .captures_iter(&expanded)
        .map(|c| c[1].to_string())
        .collect();
    for c in Regex::new(r"\$\{?([A-Z][A-Z0-9_]*)").unwrap().captures_iter(&expanded) {
        let v = &c[1];
        // DELIBERATELY NOT `std::env::var(v)`. Reading the tool's OWN
        // environment made the verdict depend on the machine: a placeholder
        // like `$WITNESS` was refused on a laptop and silently accepted on any
        // runner whose profile happened to export that name — the census would
        // disagree with itself across environments. The oracle is the artifact
        // text plus the variables the gate supplies, nothing ambient.
        if !KNOWN_ENV.contains(&v)
            && !v.starts_with("GITHUB_")
            && !assigned.iter().any(|a| a == v)
        {
            out.push(format!("unset variable `${v}`"));
        }
    }
    // `<crate>`-style placeholders, but not generics such as `Option<f32>`.
    if Regex::new(r"(?:^|[\s/=])<[a-z][a-z0-9_-]*>").unwrap().is_match(&expanded) && !expanded.contains("<<") {
        out.push("angle-bracket placeholder `<…>`".into());
    }

    // The gz stub trap: without the feature, falcon-sitl-gz builds a stub
    // backend that reports plausible numbers and never touches Gazebo.
    // An artifact that verifies the stub itself says so explicitly in the step.
    if cmd.contains("--backend=gazebo") && cmd.contains("cargo run") && !cmd.contains("--features gazebo") && !cmd.contains("intentionally the STUB") {
        out.push("`--backend=gazebo` without `--features gazebo` runs the STUB backend".into());
    }

    // A bare `.wasm` filename with no path is not reproducible from the root.
    for c in Regex::new(r"(?:^|\s)([A-Za-z0-9_.-]+\.wasm)\b").unwrap().captures_iter(cmd) {
        out.push(format!("bare `{}` — no path, only exists inside a build tree", &c[1]));
    }

    // Repo paths must exist.
    let path_re = Regex::new(
        r"(?:^|[\s='(])(?:\./)?((?:scripts|crates|examples|tools|wit|proofs|docs|tests|host|wasm|artifacts|spar|\.github)/[^\s'\x22`|;&)>]+)",
    )
    .unwrap();
    for c in path_re.captures_iter(cmd) {
        let p = c[1].trim_end_matches([',', '.', ':']);
        if p.contains('*') || p.contains('$') || p.contains('{') || p.contains("/target/") {
            continue;
        }
        if !tree.exists(p) {
            out.push(format!("path `{p}` does not exist"));
        }
    }

    // cargo -p <pkg> must be a package; a cargo test name filter must match a fn.
    let cargo = Regex::new(r"\bcargo\s+(test|run|build|bench|check|clippy|kani)\b(.*)").unwrap();
    if let Some(c) = cargo.captures(cmd) {
        let sub = c[1].to_string();
        // a trailing shell comment is not a test filter
        let rest = c[2].split("  #").next().unwrap_or("").split(" -- ").next().unwrap_or("").to_string();
        let toks: Vec<&str> = rest.split_whitespace().collect();
        let mut pkg: Option<&str> = None;
        let mut positional: Option<&str> = None;
        let mut i = 0;
        while i < toks.len() {
            let t = toks[i];
            let takes_value = matches!(
                t,
                "-p" | "--package" | "--features" | "-F" | "--test" | "--bin" | "--example" | "--manifest-path"
                    | "--target" | "--harness" | "--profile" | "-j" | "--jobs" | "--bench"
            );
            if t == "-p" || t == "--package" {
                pkg = toks.get(i + 1).copied();
            }
            if takes_value {
                i += 2;
                continue;
            }
            if !t.starts_with('-') && positional.is_none() && sub == "test" {
                positional = Some(t);
            }
            i += 1;
        }
        if let Some(p) = pkg {
            if !tree.packages.contains_key(p) {
                out.push(format!("cargo package `{p}` does not exist"));
            } else if let Some(f) = positional {
                let needle = f.rsplit("::").find(|s| !s.is_empty()).unwrap_or(f);
                if !tree.has_fn_containing(p, needle) {
                    out.push(format!("`cargo test -p {p} {f}` matches no fn in {p} — a filter that matches nothing passes vacuously"));
                }
            }
        }
    }
    out
}

fn parse_dry_run(text: &str) -> BTreeMap<String, Vec<Step>> {
    let re = Regex::new(r"^\s*\[\s*([A-Za-z-]+)\]\s+(\S+?)(?: step \d+)?:\s(.*)$").unwrap();
    let mut by: BTreeMap<String, Vec<Step>> = BTreeMap::new();
    for line in text.lines() {
        if let Some(c) = re.captures(line) {
            by.entry(c[2].to_string()).or_default().push(Step { label: c[1].to_string(), cmd: c[3].to_string() });
        }
    }
    by
}

const OLD_LIST: &str = "scripts/evidence-without-table.txt";

/// The ids of a list file, one a line, `#` comments left out.
fn ids_of(text: &str) -> BTreeSet<String> {
    text.lines().map(|l| l.split('#').next().unwrap_or("").trim()).filter(|l| !l.is_empty()).map(str::to_owned).collect()
}

fn is_verified(rec: &Record) -> bool {
    rec.status == "verified" || rec.status == "accepted"
}

/// Mark who needs a table, and return the listed ids that are not verified (any
/// more): they have to leave the list, so that a later promotion needs a table.
fn apply_old_list(st: &mut BTreeMap<String, Record>, old: &BTreeSet<String>) -> Vec<String> {
    for (id, rec) in st.iter_mut() {
        rec.needs_table = is_verified(rec) && !old.contains(id);
    }
    old.iter()
        .filter(|id| !st.get(*id).is_some_and(is_verified))
        .cloned()
        .collect()
}

/// The verified requirements that are not listed and have no verified verifier
/// with a table. Without this, a requirement that was set back could return on
/// its old verifier, which is listed and needs none.
fn requirements_without_table(st: &BTreeMap<String, Record>) -> Vec<String> {
    let shown: BTreeSet<&String> =
        st.values().filter(|r| r.kind.ends_with("-verification") && is_verified(r) && r.clauses.is_some()).flat_map(|r| &r.verifies).collect();
    st.iter()
        .filter(|(id, r)| r.kind.ends_with("-req") && r.needs_table && !shown.contains(id))
        .map(|(id, _)| id.clone())
        .collect()
}

fn records(root: &Path) -> Result<BTreeMap<String, Record>> {
    let mut out = BTreeMap::new();
    for e in walkdir::WalkDir::new(root.join("artifacts")) {
        let e = e.context("walking artifacts/")?;
        // rivet reads both endings.
        if !e.path().extension().is_some_and(|x| x == "yaml" || x == "yml") {
            continue;
        }
        let doc: serde_yaml::Value = serde_yaml::from_str(&std::fs::read_to_string(e.path())?)
            .with_context(|| format!("parsing {}", e.path().display()))?;
        for a in doc["artifacts"].as_sequence().into_iter().flatten() {
            let (Some(id), Some(st)) = (a["id"].as_str(), a["status"].as_str()) else { continue };
            let fields = &a["fields"];
            let text = |v: &serde_yaml::Value| match v {
                serde_yaml::Value::String(s) => s.clone(),
                serde_yaml::Value::Number(n) => n.to_string(),
                _ => String::new(),
            };
            let clauses = match &fields["clauses"] {
                serde_yaml::Value::Null => None,
                v => Some(
                    v.as_sequence().into_iter().flatten().map(|r| (text(&r["clause"]), text(&r["shown-by"]))).collect(),
                ),
            };
            out.insert(
                id.to_owned(),
                Record {
                    status: st.to_owned(),
                    kind: text(&a["type"]),
                    verifies: a["links"]
                        .as_sequence()
                        .into_iter()
                        .flatten()
                        .filter(|l| l["type"].as_str() == Some("verifies"))
                        .map(|l| text(&l["target"]))
                        .collect(),
                    steps: fields["steps"].as_sequence().map_or(0, |s| s.len()),
                    tags: a["tags"].as_sequence().into_iter().flatten().map(&text).collect(),
                    needs_table: false,
                    clauses,
                },
            );
        }
    }
    Ok(out)
}

fn packages(root: &Path) -> Result<BTreeMap<String, PathBuf>> {
    let mut out = BTreeMap::new();
    for e in walkdir::WalkDir::new(root).into_iter().filter_entry(|e| {
        let n = e.file_name().to_string_lossy();
        // `.claude` holds agent worktrees: full copies of the repo whose
        // stale crates would otherwise overwrite the real package paths.
        n != "target" && n != ".git" && n != "node_modules" && n != ".claude"
    }) {
        let e = e?;
        if e.file_name() != "Cargo.toml" {
            continue;
        }
        let Ok(t) = toml::from_str::<toml::Value>(&std::fs::read_to_string(e.path())?) else { continue };
        if let Some(name) = t.get("package").and_then(|p| p.get("name")).and_then(|n| n.as_str()) {
            out.insert(name.to_owned(), e.path().parent().unwrap().to_path_buf());
        }
    }
    Ok(out)
}

#[derive(Default)]
struct Report {
    failing: Vec<(String, String, Vec<String>)>,
    other: Vec<(String, String, Vec<String>)>,
    verus_only: Vec<String>,
    /// verified, with a step marked `measured locally`
    measured_locally: Vec<String>,
}

fn evaluate(dry: &BTreeMap<String, Vec<Step>>, st: &BTreeMap<String, Record>, tree: &Tree, wf: &Workflows) -> Report {
    let mut r = Report::default();
    for (id, steps) in dry {
        let rec = st.get(id).cloned().unwrap_or_else(|| Record { status: "?".into(), ..Record::default() });
        let status = rec.status.clone();
        let terminal = is_verified(&rec);
        let mut findings = check_clauses(&rec);
        let swept = rec.tags.iter().any(|t| wf.gate_tags.contains(t));
        let runs = |s: &Step| {
            (s.label == "dry-run" && swept) || s.label == "enforced-by-kani-gate" || wf.runs(&s.cmd)
        };
        let executed = steps.iter().filter(|s| runs(s)).count();
        let mut local = false;
        // Every label but these two is a step that has to run somewhere, so a
        // label the gate adds later is refused rather than passed over.
        for s in steps.iter().filter(|s| !matches!(s.label.as_str(), "skip-no-steps" | "enforced-by-verus-gate") && !runs(s)) {
            if s.cmd.contains("# measured locally") {
                local = true;
            } else {
                let why = match s.label.as_str() {
                    "dry-run" => " (the gate's sweep does not select the record's tags)",
                    "WAIVED-kani-gate" => " (the gate waives this Kani proof)",
                    _ => "",
                };
                findings.push(format!(
                    "no gate and no workflow runs this step{why}: {}; name the workflow (`# ci: <file>.yml: <text>`) or say `# measured locally`",
                    s.cmd.chars().take(90).collect::<String>()
                ));
            }
        }
        if terminal && local {
            r.measured_locally.push(id.clone());
        }
        let verus = steps.iter().filter(|s| s.label == "enforced-by-verus-gate").count();
        if terminal && executed == 0 {
            if verus > 0 {
                r.verus_only.push(id.clone());
            } else {
                findings.push("verified, but NO step is executed by the verification gate, the Kani gate or another workflow".to_string());
            }
        }
        for s in steps.iter().filter(|s| s.label != "skip-no-steps") {
            for f in check_step(&s.cmd, tree) {
                findings.push(format!("[{}] {} — {}", s.label, s.cmd.chars().take(90).collect::<String>(), f));
            }
        }
        if !findings.is_empty() {
            if terminal { r.failing.push((id.clone(), status, findings)) } else { r.other.push((id.clone(), status, findings)) }
        }
    }
    r
}

fn run() -> Result<(Report, usize)> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let root = PathBuf::from(".");
    let dry = match args.iter().position(|a| a == "--dry-run-file").and_then(|i| args.get(i + 1)) {
        Some(f) => std::fs::read_to_string(f)?,
        None => {
            let o = std::process::Command::new("python3")
                .args(["scripts/run-falcon-verification.py", "--filter", "(not (= id \"\"))", "--dry-run"])
                .output()
                .context("running the verification gate in dry-run")?;
            if !o.status.success() {
                bail!("gate dry-run failed: {}", String::from_utf8_lossy(&o.stderr));
            }
            String::from_utf8(o.stdout)?
        }
    };
    let steps = parse_dry_run(&dry);
    if steps.is_empty() {
        bail!("the gate dry-run listed no artifacts — refusing to report a clean census");
    }
    let tree = Tree { packages: packages(&root)?, root };
    let wf = Workflows::read(Path::new("."))?;
    if wf.bazel_built.is_empty() || wf.spar_roots.is_empty() {
        bail!("bazel.yml's MUST list or the spar roots can't be read any more; refusing to guess");
    }
    if wf.gate_tags.is_empty() || wf.tested.is_empty() {
        bail!("the gate's default filter or ci.yml's workspace test can't be read any more; refusing to guess");
    }
    let mut st = records(Path::new("."))?;
    let old = ids_of(&std::fs::read_to_string(OLD_LIST).with_context(|| format!("reading {OLD_LIST}"))?);
    if let Some(id) = steps.keys().find(|id| !st.contains_key(*id)) {
        bail!("the gate lists {id}, but no file under artifacts/ that this tool reads holds it");
    }
    let gone = apply_old_list(&mut st, &old);
    let mut r = evaluate(&steps, &st, &tree, &wf);
    for id in gone {
        let status = st.get(&id).map_or("no such record".into(), |r| r.status.clone());
        r.failing.push((id, status, vec![format!("listed in {OLD_LIST} but not verified: take the line out")]));
    }
    for id in requirements_without_table(&st) {
        r.failing.push((id, "verified".into(), vec!["a promoted requirement needs a verified verifier with a `clauses` table".into()]));
    }
    Ok((r, steps.len()))
}

fn main() -> ExitCode {
    let (r, n) = match run() {
        Ok(v) => v,
        Err(e) => {
            eprintln!("check-evidence: could not evaluate: {e:#}");
            return ExitCode::from(2);
        }
    };
    println!(
        "checked {n} verification artifacts: {} verified/accepted with unresolved evidence, {} others, {} verified resting only on the (dark) Verus gate",
        r.failing.len(),
        r.other.len(),
        r.verus_only.len()
    );
    for (title, list) in [("FAIL (verified/accepted)", &r.failing), ("report only (not verified)", &r.other)] {
        if list.is_empty() {
            continue;
        }
        println!("\n== {title}");
        for (id, st, fs) in list {
            println!("{id} [{st}]");
            for f in fs {
                println!("    {f}");
            }
        }
    }
    if !r.verus_only.is_empty() {
        println!("\n== verified on the Verus gate alone (dark since 2026-09-11, #405): {}", r.verus_only.join(", "));
    }
    if !r.measured_locally.is_empty() {
        println!("\n== MEASURED LOCALLY, not to be counted as verified on a release page: {}", r.measured_locally.join(", "));
    }
    if r.failing.is_empty() { ExitCode::SUCCESS } else { ExitCode::from(1) }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A fixture tree unique to the calling test: tests run in parallel, and a
    /// shared directory let one test's cleanup delete another's files.
    fn tree_named(name: &str) -> Tree {
        let root = std::env::temp_dir().join(format!("check-evidence-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(root.join("scripts")).unwrap();
        std::fs::create_dir_all(root.join("crates/demo/src")).unwrap();
        std::fs::write(root.join("scripts/real.rs"), "").unwrap();
        std::fs::write(root.join("crates/demo/src/lib.rs"), "#[test]\nfn absent_battery_blocks_arming() {}\n").unwrap();
        Tree { packages: BTreeMap::from([("demo".to_string(), root.join("crates/demo"))]), root }
    }

    #[test]
    fn a_gh_step_is_refused_because_the_runners_have_no_gh() {
        let tree = tree_named("gh-rule");
        let found = check_step("gh pr view 458 --repo pulseengine/relay --json state", &tree);
        assert!(
            found.iter().any(|f| f.contains("`gh` is not installed")),
            "a step that calls gh must be refused: {found:?}"
        );
        // A word that merely contains "gh" must not trip it.
        assert!(
            check_step("cargo test -p demo --lib flight_gh_guard", &tree)
                .iter()
                .all(|f| !f.contains("`gh` is not installed")),
            "substring matches must not trip it"
        );
    }

    #[test]
    fn the_415_gazebo_stub_trap_is_caught() {
        let f = check_step("cargo run -p falcon-sitl-gz -- --backend=gazebo --world=falcon --model=quad", &tree_named("the_415_gazebo_stub_trap_is_caught"));
        assert!(f.iter().any(|m| m.contains("STUB")), "{f:?}");
        assert!(check_step("cargo run -p demo --features gazebo -- --backend=gazebo", &tree_named("the_415_gazebo_stub_trap_is_caught")).iter().all(|m| !m.contains("STUB")));
        assert!(check_step("cargo run -p demo -- --backend=gazebo  # intentionally the STUB backend: verifies the scaffold", &tree_named("the_415_gazebo_stub_trap_is_caught")).is_empty());
    }

    #[test]
    fn placeholders_and_bare_wasm_are_caught() {
        let t = tree_named("placeholders_and_bare_wasm_are_caught");
        assert!(check_step("witness run /path/to/instrumented.wasm", &t).iter().any(|m| m.contains("/path/to/")));
        assert!(check_step("$WITNESS_UNSET_FOR_TEST report", &t).iter().any(|m| m.contains("unset variable")));
        assert!(check_step("wasm-tools print falcon_mixer_cm.wasm", &t).iter().any(|m| m.contains("bare")));
        assert!(check_step("cd wasm/cm/rate", &t).iter().any(|m| m.contains("lone `cd`")));
    }

    #[test]
    fn paths_packages_and_test_filters_resolve_or_are_reported() {
        let t = tree_named("paths_packages_and_test_filters_resolve_or_are_reported");
        assert!(check_step("rust-script scripts/real.rs", &t).is_empty());
        assert!(check_step("rust-script scripts/missing.rs", &t).iter().any(|m| m.contains("does not exist")));
        assert!(check_step("cargo test -p demo --release absent_battery_blocks_arming", &t).is_empty());
        assert!(check_step("cargo test -p demo tests::absent_battery", &t).is_empty(), "module-qualified substring");
        assert!(check_step("cargo test -p demo  # measured locally", &t).is_empty(), "a comment is no filter");
        assert!(check_step("cargo test -p demo no_such_test", &t).iter().any(|m| m.contains("matches no fn")));
        assert!(check_step("cargo test -p nope", &t).iter().any(|m| m.contains("does not exist")));
    }

    #[test]
    fn generics_are_not_placeholders_and_module_filters_resolve() {
        let t = tree_named("generics_are_not_placeholders_and_module_filters_resolve");
        assert!(check_step("grep -A1 'fn read(&mut self) -> Option<f32>' scripts/real.rs", &t).is_empty());
        assert!(check_step("tool --crate <crate>", &t).iter().any(|m| m.contains("placeholder")));
        std::fs::write(t.root.join("crates/demo/src/extra.rs"), "mod flow_tests {\n}\n").unwrap();
        assert!(check_step("cargo test -p demo flow_tests", &t).is_empty(), "a module name is a valid filter");
        std::fs::write(t.root.join("crates/demo/src/extra.rs"), "#[cfg(test)]\nmod split_tests;\n").unwrap();
        assert!(check_step("cargo test -p demo split_tests", &t).is_empty(), "an out-of-line `mod x;` is a valid filter");
        assert!(check_step("cargo test -p demo no_such_mod", &t).iter().any(|m| m.contains("matches no fn")), "still fails on a name that is not there");
    }

    #[test]
    fn single_quoted_text_is_literal_not_a_variable_or_placeholder() {
        let t = tree_named("single_quoted_text_is_literal_not_a_variable_or_placeholder");
        std::fs::write(t.root.join("scripts/verification-tracks.rs"), "").unwrap();
        // FV-RELAY-VGATE-005's real step: `$OUT` is grep pattern text, not a variable.
        let step = "grep -q './scripts/verification-tracks.rs --sha \"$(git rev-parse HEAD)\" >> \"$OUT\" || rc=$?' scripts/real.rs";
        assert!(check_step(step, &t).is_empty(), "{:?}", check_step(step, &t));
        assert!(check_step("grep -q '<crate>' scripts/real.rs", &t).is_empty());
        // Outside quotes the same text is still caught.
        assert!(check_step("echo $OUT_UNSET_FOR_TEST", &t).iter().any(|m| m.contains("unset variable")));
    }

    #[test]
    fn lean_and_rocq_workflow_targets_count_as_executed() {
        let t = tree_named("lean_and_rocq_workflow_targets_count_as_executed");
        let dry = parse_dry_run("  [   skip-bench-only] FV-L: bazel test //proofs/lean:strict_lyapunov_test\n");
        let st = BTreeMap::from([verified("FV-L")]);
        assert!(evaluate(&dry, &st, &t, &workflows()).failing.is_empty());
        assert_eq!(evaluate(&dry, &st, &t, &Workflows::default()).failing.len(), 1, "no lean.yml, no evidence");
    }

    fn verified(id: &str) -> (String, Record) {
        (id.to_string(), Record { kind: "sw-verification".into(), status: "verified".into(), steps: 2, tags: vec!["falcon".into()], ..Record::default() })
    }

    fn workflows() -> Workflows {
        let text = |f: &str, t: &str| (f.to_string(), t.to_string());
        let bazel = "MUST=\"//:lc-stream\n   //:sch-stream //:fused\"\n WAIVED=\"//:old //:x\n   //:fused\"\nbazel build $TARGETS";
        Workflows {
            text: BTreeMap::from([
                text("lean.yml", "run: bazel test //proofs/lean:all --test_output=errors"),
                text("spar.yml", "run: spar parse spar/*.aadl"),
                text("gazebo.yml", "DIFFERENTIAL=1 BACKEND=gazebo ./cascade-sitl-wasm x"),
            ]),
            bazel_built: words_of(bazel, "MUST").unwrap(),
            bazel_waived: words_of(bazel, "WAIVED").unwrap(),
            spar_roots: vec!["Pkg::Sys.Impl".into()],
            gate_tags: sweep_tags("  DEFAULT='(has-tag \"falcon\")'"),
            tested: vec!["demo".into()],
        }
    }

    #[test]
    fn a_step_counts_only_if_the_workflow_really_runs_it() {
        let w = workflows();
        for yes in [
            "bazel build //:lc-stream",
            "bazel build //:lc-stream //:sch-stream",
            "cargo test -p demo --lib tests::a_b",
            "cargo test -p demo --test fdi",
            "spar parse spar/a.aadl",
            "spar analyze --root Pkg::Sys.Impl spar/a.aadl",
            "spar codegen --root Pkg::Sys.Impl --format wit spar/a.aadl",
            "cascade-sitl-wasm x.wasm  # ci: gazebo.yml: DIFFERENTIAL=1 BACKEND=gazebo",
        ] {
            assert!(w.runs(yes), "{yes}");
        }
        for no in [
            // planted: built nowhere, waived, and waived with a comment that
            // would find the name in the file
            "cargo test -p nested a",
            "cargo test -p demo --features x a",
            "cargo test -p demo a -- --ignored",
            "cargo test -p demo a && ./other.sh",
            "cargo test --workspace",
            "bazel build //:unknown",
            "bazel build //:fused",
            "bazel build //:fused  # ci: gazebo.yml: DIFFERENTIAL=1 BACKEND=gazebo",
            "bazel build //:lc-stream //:fused",
            "bazel build",
            "bazel test //:lc-stream",
            "bazel test //proofs/rocq:x",
            "spar analyze --root Pkg::Other.Impl spar/a.aadl",
            "spar analyze spar/a.aadl",
            "spar render --root Pkg::Sys.Impl spar/a.aadl",
            "tool x  # ci: gazebo.yml: BACKEND=hardware ./cascade",
            "tool x  # ci: missing.yml: DIFFERENTIAL=1 BACKEND=gazebo",
            "tool x  # ci: gazebo.yml: DIFF",
            "tool x",
        ] {
            assert!(!w.runs(no), "{no}");
        }
    }

    #[test]
    fn one_step_that_nothing_runs_fails_a_verified_artifact() {
        let t = tree_named("one_step_that_nothing_runs_fails_a_verified_artifact");
        let line = |note: &str| {
            parse_dry_run(&format!("  [dry-run] FV-A step 1: true\n  [   skip-bench-only] FV-A: rate-loop-proof{note}\n"))
        };
        let st = BTreeMap::from([verified("FV-A")]);
        let r = evaluate(&line(""), &st, &t, &workflows());
        assert_eq!(r.failing.len(), 1);
        let r = evaluate(&line("  # measured locally"), &st, &t, &workflows());
        assert!(r.failing.is_empty());
        assert_eq!(r.measured_locally, vec!["FV-A".to_string()], "named, so that no page counts it");
    }

    #[test]
    fn a_record_the_sweep_does_not_select_is_not_run_by_the_gate() {
        let t = tree_named("a_record_the_sweep_does_not_select_is_not_run_by_the_gate");
        let of = |cmd: &str, tag: &str| {
            let (id, mut rec) = verified("FV-A");
            rec.tags = vec![tag.into()];
            evaluate(&parse_dry_run(&format!("  [dry-run] FV-A step 1: {cmd}\n")), &BTreeMap::from([(id, rec)]), &t, &workflows())
        };
        assert!(of("test -f scripts/real.rs", "falcon").failing.is_empty());
        assert_eq!(of("test -f scripts/real.rs", "relay").failing.len(), 1);
        assert!(of("cargo test -p demo absent_battery", "relay").failing.is_empty(), "ci.yml runs it");
        // The filter is read, and an unknown form gives nothing to go by.
        assert_eq!(sweep_tags(" DEFAULT='(or (has-tag \"falcon\") (has-tag \"relay\"))'"), ["falcon", "relay"]);
        assert!(sweep_tags(" DEFAULT='(and (has-tag \"falcon\") (has-tag \"relay\"))'").is_empty());
        assert!(sweep_tags(" # DEFAULT is '(has-tag \"falcon\")'").is_empty());
    }

    #[test]
    fn a_table_needs_every_clause_shown() {
        let bad = |needs_table: bool, rows: Option<&[(&str, &str)]>| {
            let clauses = rows.map(|r| r.iter().map(|(a, b)| (a.to_string(), b.to_string())).collect());
            !check_clauses(&Record { needs_table, clauses, ..verified("FV-A").1 }).is_empty()
        };
        assert!(!bad(false, None), "verified before: not asked for one");
        assert!(bad(true, None));
        assert!(bad(true, Some(&[])));
        assert!(!bad(true, Some(&[("a", "1"), ("b", "1, 2")])));
        assert!(bad(true, Some(&[("a", "1"), ("b", "not shown")])));
        assert!(bad(false, Some(&[("b", "not shown")])), "a table that is there is read");
        assert!(bad(true, Some(&[("a", "3")])), "no such step");
        assert!(bad(true, Some(&[("a", "by reading")])));
        assert!(bad(true, Some(&[("", "1")])));
    }

    #[test]
    fn a_promoted_requirement_needs_a_verifier_with_a_table() {
        let req = |id: &str, status: &str| (id.to_string(), Record { kind: "sw-req".into(), status: status.into(), ..Record::default() });
        let fv = |id: &str, status: &str, of: &str, table: bool| {
            (id.to_string(), Record { status: status.into(), verifies: vec![of.into()], clauses: table.then(|| vec![("a".into(), "1".into())]), ..verified("x").1 })
        };
        let refused = |list: &str, recs: Vec<(String, Record)>| {
            let mut st = BTreeMap::from_iter(recs);
            apply_old_list(&mut st, &ids_of(list));
            requirements_without_table(&st)
        };
        // Set back once, promoted again on the old, listed verifier.
        assert_eq!(refused("FV-A", vec![req("R", "verified"), fv("FV-A", "verified", "R", false)]), ["R"]);
        assert_eq!(refused("FV-A", vec![req("R", "verified")]), ["R"], "no verifier at all");
        assert_eq!(refused("", vec![req("R", "verified"), fv("FV-A", "implemented", "R", true)]), ["R"], "its verifier is not verified");
        assert_eq!(refused("", vec![req("R", "verified"), fv("FV-A", "verified", "OTHER", true)]), ["R"]);
        assert!(refused("", vec![req("R", "verified"), fv("FV-A", "verified", "R", true)]).is_empty());
        assert!(refused("R\nFV-A", vec![req("R", "verified"), fv("FV-A", "verified", "R", false)]).is_empty(), "verified before");
        assert!(refused("", vec![req("R", "implemented")]).is_empty());
        let mut own = req("R", "verified");
        own.1.verifies = vec!["R".into()];
        own.1.clauses = Some(vec![("a".into(), "not shown".into())]);
        assert_eq!(refused("", vec![own]), ["R"], "a requirement does not show itself");
    }

    #[test]
    fn a_waived_kani_proof_is_not_run() {
        let t = tree_named("a_waived_kani_proof_is_not_run");
        let of = |note: &str| {
            let dry = format!("  [dry-run] FV-A step 1: true\n  [ WAIVED-kani-gate] FV-A: cargo kani -p demo --harness h{note} — deferred, see x\n");
            evaluate(&parse_dry_run(&dry), &BTreeMap::from([verified("FV-A")]), &t, &workflows())
        };
        assert_eq!(of("").failing.len(), 1);
        let r = of("  # measured locally");
        assert!(r.failing.is_empty());
        assert_eq!(r.measured_locally, vec!["FV-A".to_string()]);
    }

    #[test]
    fn a_promotion_needs_a_table_whatever_release_it_names() {
        let old = ids_of("# before\nFV-OLD\nFV-BACK  # set back since\n\nFV-GONE\n");
        let mut back = verified("FV-BACK");
        back.1.status = "implemented".into();
        let mut st = BTreeMap::from([verified("FV-OLD"), verified("FV-NEW"), back]);
        assert_eq!(apply_old_list(&mut st, &old), ["FV-BACK", "FV-GONE"], "these leave the list");
        assert!(check_clauses(&st["FV-OLD"]).is_empty());
        assert!(!check_clauses(&st["FV-NEW"]).is_empty(), "no release named, still needs a table");
        // Off the list and promoted again: the table is due.
        let mut again = BTreeMap::from([verified("FV-BACK")]);
        apply_old_list(&mut again, &ids_of("FV-OLD"));
        assert!(!check_clauses(&again["FV-BACK"]).is_empty());
    }

    #[test]
    fn a_missing_list_is_not_an_empty_one() {
        assert_eq!(words_of(" WAIVED=\"\"", "WAIVED"), Some(vec![]));
        assert_eq!(words_of(" WAVED=\"//:x\"", "WAIVED"), None);
    }

    #[test]
    fn verified_with_nothing_executed_fails_but_verus_only_is_reported_apart() {
        let t = tree_named("verified_with_nothing_executed_fails_but_verus_only_is_reported_apart");
        let dry = parse_dry_run(
            "  [   skip-bench-only] FV-A: some bench thing\n  [enforced-by-verus-gate] FV-B: bazel test //:x_verus_test\n  [dry-run] FV-C step 1: rust-script scripts/real.rs\n",
        );
        let st = BTreeMap::from([
            verified("FV-A"),
            verified("FV-B"),
            verified("FV-C"),
        ]);
        let r = evaluate(&dry, &st, &t, &workflows());
        assert_eq!(r.failing.len(), 1);
        assert_eq!(r.failing[0].0, "FV-A");
        assert_eq!(r.verus_only, vec!["FV-B".to_string()]);
    }
}
