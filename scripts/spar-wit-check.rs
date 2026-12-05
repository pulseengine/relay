//! spar-wit-check — the AADL models are load-bearing: every system root
//! analyzes clean, and every WIT file the models generate is committed and
//! byte-identical to a fresh `spar codegen`.
//!
//! Inputs, all relative to --repo (default "."):
//!   spar/*.aadl            the models
//!   spar/wit-codegen.tsv   `root <TAB> generated-file <TAB> committed-path`
//!   wit/HANDWRITTEN.txt    the .wit files no model generates, each with
//!                          `<TAB>blocked-by: spar#N`, under a `# ceiling: N`
//!
//! Checks, each a violation (exit 1) when it fails:
//!   1. every `system implementation` in spar/*.aadl is a root in the manifest,
//!      so a new root cannot be left out of the gate;
//!   2. `spar analyze --root R` exits 0 for every root (spar exits 1 on any
//!      Error diagnostic; the exit code is the verdict, spar#471);
//!   3. `spar codegen --root R --format wit` output: every generated file is
//!      mapped in the manifest, and each mapped file equals the committed one
//!      ("drift: <path>");
//!   4. every wit/**/*.wit is either generated (manifest) or listed in
//!      wit/HANDWRITTEN.txt, never both, and every listed file exists
//!      ("unlisted: <path>").
//!
//! Usage:
//!   rustc --edition 2021 -O scripts/spar-wit-check.rs -o swc
//!   ./swc --spar /path/to/spar [--repo DIR] [--write]
//! --write regenerates the committed files instead of comparing (check 3).
//! Exit: 0 ok, 1 violation, 2 could not run spar or read an input.

use std::collections::BTreeSet;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};

struct Row {
    root: String,
    generated: String,
    committed: String,
}

fn fatal(msg: String) -> ExitCode {
    eprintln!("spar-wit-check: {msg}");
    ExitCode::from(2)
}

fn aadl_files(repo: &Path) -> std::io::Result<Vec<PathBuf>> {
    let mut v: Vec<PathBuf> = fs::read_dir(repo.join("spar"))?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().is_some_and(|x| x == "aadl"))
        .collect();
    v.sort();
    Ok(v)
}

/// `Pkg::Sys.Impl` for every `system implementation Sys.Impl` in a file whose
/// `package Pkg` line precedes it.
fn system_roots(src: &str) -> Vec<String> {
    let mut pkg = String::new();
    let mut out = Vec::new();
    for line in src.lines() {
        let t = line.trim();
        if t.starts_with("--") {
            continue;
        }
        let w: Vec<&str> = t.split_whitespace().collect();
        if w.len() >= 2 && w[0] == "package" {
            pkg = w[1].to_string();
        } else if w.len() >= 3 && w[0] == "system" && w[1] == "implementation" {
            out.push(format!("{pkg}::{}", w[2]));
        }
    }
    out
}

fn wit_files(dir: &Path, base: &Path, out: &mut BTreeSet<String>) -> std::io::Result<()> {
    for e in fs::read_dir(dir)? {
        let p = e?.path();
        if p.is_dir() {
            wit_files(&p, base, out)?;
        } else if p.extension().is_some_and(|x| x == "wit") {
            out.insert(p.strip_prefix(base).unwrap().to_string_lossy().replace('\\', "/"));
        }
    }
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let flag = |n: &str| args.windows(2).find(|w| w[0] == n).map(|w| w[1].clone());
    let spar = flag("--spar").unwrap_or_else(|| "spar".into());
    let repo = PathBuf::from(flag("--repo").unwrap_or_else(|| ".".into()));
    let write = args.iter().any(|a| a == "--write");
    let repo = match fs::canonicalize(&repo) {
        Ok(p) => p,
        Err(e) => return fatal(format!("--repo {}: {e}", repo.display())),
    };

    let manifest = match fs::read_to_string(repo.join("spar/wit-codegen.tsv")) {
        Ok(s) => s,
        Err(e) => return fatal(format!("spar/wit-codegen.tsv: {e}")),
    };
    let mut rows = Vec::new();
    for (i, line) in manifest.lines().enumerate() {
        let t = line.trim();
        if t.is_empty() || t.starts_with('#') {
            continue;
        }
        let f: Vec<&str> = t.split('\t').collect();
        if f.len() != 3 {
            return fatal(format!("spar/wit-codegen.tsv:{}: want 3 tab-separated fields", i + 1));
        }
        rows.push(Row { root: f[0].into(), generated: f[1].into(), committed: f[2].into() });
    }
    if rows.is_empty() {
        // An empty manifest would compare nothing and pass.
        return fatal("spar/wit-codegen.tsv lists no roots".into());
    }
    let roots: BTreeSet<String> = rows.iter().map(|r| r.root.clone()).collect();

    let aadl = match aadl_files(&repo) {
        Ok(v) if !v.is_empty() => v,
        Ok(_) => return fatal("no spar/*.aadl".into()),
        Err(e) => return fatal(format!("spar/: {e}")),
    };

    let mut bad = 0usize;
    let mut fail = |msg: String| {
        println!("::error::{msg}");
        bad += 1;
    };

    // 1. every system root is gated
    for f in &aadl {
        let src = match fs::read_to_string(f) {
            Ok(s) => s,
            Err(e) => return fatal(format!("{}: {e}", f.display())),
        };
        for r in system_roots(&src) {
            if !roots.contains(&r) {
                fail(format!("ungated root: {r} ({}) is not in spar/wit-codegen.tsv", f.display()));
            }
        }
    }

    let tmp = std::env::temp_dir().join(format!("spar-wit-check-{}", std::process::id()));
    let mut generated_paths = BTreeSet::new();
    for root in &roots {
        // 2. analyze, exit code is the verdict
        let out = match Command::new(&spar).arg("analyze").arg("--root").arg(root).args(&aadl).output() {
            Ok(o) => o,
            Err(e) => return fatal(format!("could not run {spar}: {e}")),
        };
        let both = format!("{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr));
        let summary = both
            .lines()
            .rev()
            .find(|l| l.contains("Analysis complete"))
            .unwrap_or("")
            .to_string();
        println!("analyze {root}: exit {} {summary}", out.status.code().unwrap_or(-1));
        if !out.status.success() {
            print!("{both}");
            fail(format!("analyze failed: {root}"));
        }

        // 3. codegen into a clean temp dir (spar writes ./generated/wit)
        let _ = fs::remove_dir_all(&tmp);
        if let Err(e) = fs::create_dir_all(&tmp) {
            return fatal(format!("{}: {e}", tmp.display()));
        }
        let out = match Command::new(&spar)
            .current_dir(&tmp)
            .args(["codegen", "--root", root, "--format", "wit"])
            .args(&aadl)
            .output()
        {
            Ok(o) => o,
            Err(e) => return fatal(format!("could not run {spar}: {e}")),
        };
        if !out.status.success() {
            print!("{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr));
            fail(format!("codegen failed: {root}"));
            continue;
        }
        let gdir = tmp.join("generated/wit");
        let mut produced: BTreeSet<String> = BTreeSet::new();
        if let Ok(rd) = fs::read_dir(&gdir) {
            for e in rd.flatten() {
                produced.insert(e.file_name().to_string_lossy().into_owned());
            }
        }
        let mapped: Vec<&Row> = rows.iter().filter(|r| &r.root == root).collect();
        for p in &produced {
            if !mapped.iter().any(|r| &r.generated == p) {
                fail(format!("unmapped output: {root} generates {p}; add it to spar/wit-codegen.tsv"));
            }
        }
        for r in mapped {
            generated_paths.insert(r.committed.clone());
            let fresh = match fs::read(gdir.join(&r.generated)) {
                Ok(b) => b,
                Err(_) => {
                    fail(format!("missing output: {root} no longer generates {}", r.generated));
                    continue;
                }
            };
            let dest = repo.join(&r.committed);
            if write {
                if let Some(d) = dest.parent() {
                    let _ = fs::create_dir_all(d);
                }
                if let Err(e) = fs::write(&dest, &fresh) {
                    return fatal(format!("{}: {e}", dest.display()));
                }
                println!("wrote {}", r.committed);
            } else if fs::read(&dest).ok().as_deref() != Some(&fresh[..]) {
                let _ = fs::write(tmp.join("fresh.wit"), &fresh);
                let d = Command::new("diff").arg("-u").arg(&dest).arg(tmp.join("fresh.wit")).output();
                if let Ok(d) = d {
                    print!("{}", String::from_utf8_lossy(&d.stdout));
                }
                fail(format!(
                    "drift: {} differs from `spar codegen --root {root}` ({}); regenerate with --write",
                    r.committed, r.generated
                ));
            }
        }
    }
    let _ = fs::remove_dir_all(&tmp);

    // 4. every .wit is accounted for
    let hand_src = match fs::read_to_string(repo.join("wit/HANDWRITTEN.txt")) {
        Ok(s) => s,
        Err(e) => return fatal(format!("wit/HANDWRITTEN.txt: {e}")),
    };
    // `<path> <TAB> blocked-by: spar#N[,spar#M]`, and a `# ceiling: N` header.
    // Owner rule: what spar cannot model is a spar issue, so every entry cites
    // one, and the list only shrinks.
    let mut hand: BTreeSet<String> = BTreeSet::new();
    let mut ceiling: Option<usize> = None;
    for line in hand_src.lines().map(str::trim) {
        if let Some(c) = line.strip_prefix("# ceiling:") {
            ceiling = c.trim().parse().ok();
            continue;
        }
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let (path, rest) = line.split_once('\t').unwrap_or((line, ""));
        let issues = rest.trim().strip_prefix("blocked-by:").map(str::trim).unwrap_or("");
        let valid = !issues.is_empty()
            && issues.split(',').all(|i| {
                i.trim().strip_prefix("spar#").is_some_and(|n| !n.is_empty() && n.chars().all(|c| c.is_ascii_digit()))
            });
        if !valid {
            fail(format!("unblocked: wit/HANDWRITTEN.txt entry {path} cites no `blocked-by: spar#N`"));
        }
        hand.insert(path.trim().to_string());
    }
    match ceiling {
        None => fail("no ceiling: wit/HANDWRITTEN.txt has no `# ceiling: N` line".into()),
        Some(c) if hand.len() > c => {
            fail(format!("grown: wit/HANDWRITTEN.txt lists {} files, over its ceiling of {c}; the list only shrinks", hand.len()))
        }
        _ => {}
    }
    let mut all = BTreeSet::new();
    if let Err(e) = wit_files(&repo.join("wit"), &repo, &mut all) {
        return fatal(format!("wit/: {e}"));
    }
    for w in &all {
        let g = generated_paths.contains(w);
        let h = hand.contains(w);
        if g && h {
            fail(format!("both: {w} is generated and listed in wit/HANDWRITTEN.txt"));
        } else if !g && !h {
            fail(format!("unlisted: {w} is neither generated (spar/wit-codegen.tsv) nor in wit/HANDWRITTEN.txt"));
        }
    }
    for h in &hand {
        if !all.contains(h) {
            fail(format!("stale: wit/HANDWRITTEN.txt lists {h}, which does not exist"));
        }
    }

    println!(
        "spar-wit-check: {} roots, {} generated files, {} hand-written, {} violation(s)",
        roots.len(),
        generated_paths.len(),
        hand.len(),
        bad
    );
    if bad > 0 { ExitCode::from(1) } else { ExitCode::SUCCESS }
}
