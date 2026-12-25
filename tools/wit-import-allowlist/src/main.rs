//! wit-import-allowlist: fail a built component whose top-level imports are
//! not on its allow-list.
//!
//! A component may only import what the allow-list names for it. The
//! allow-list is one line per allowed import, `<component> <import>`, where
//! `<component>` is the file stem without its `-v<version>` suffix
//! (falcon-rate-vci.wasm -> falcon-rate) and `<import>` is the exact import
//! name, version included. `<component> -` lists a component that may import
//! nothing. `#` starts a comment.
//!
//! The check fails (exit 1) on: a component not in the allow-list, an import
//! not allowed for its component, and a listed component with no built file
//! (a gate that checks nothing must not pass). Exit 2: usage, an unreadable
//! file, an unparsable binary, or no components found.
//!
//! Usage: wit-import-allowlist <allowlist> <dir-or-wasm>...

mod component;

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::process::ExitCode;

pub type AllowList = BTreeMap<String, BTreeSet<String>>;

pub fn parse_allowlist(text: &str) -> Result<AllowList, String> {
    let mut out: AllowList = BTreeMap::new();
    for (n, raw) in text.lines().enumerate() {
        let line = raw.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        let mut parts = line.split_whitespace();
        let (Some(comp), Some(import), None) = (parts.next(), parts.next(), parts.next()) else {
            return Err(format!(
                "allow-list line {}: expected `<component> <import>`",
                n + 1
            ));
        };
        let set = out.entry(comp.to_string()).or_default();
        if import != "-" {
            set.insert(import.to_string());
        }
    }
    if out.is_empty() {
        return Err("allow-list names no component".to_string());
    }
    Ok(out)
}

/// falcon-rate-vci.wasm -> falcon-rate; falcon-rate.wasm -> falcon-rate.
pub fn component_key(path: &Path) -> String {
    let stem = path.file_stem().and_then(|s| s.to_str()).unwrap_or("");
    match stem.rsplit_once("-v") {
        Some((base, ver)) if !base.is_empty() && !ver.is_empty() => base.to_string(),
        _ => stem.to_string(),
    }
}

pub fn check(allow: &AllowList, built: &BTreeMap<String, Vec<String>>) -> Vec<String> {
    let mut v = Vec::new();
    for (comp, imports) in built {
        match allow.get(comp) {
            None => v.push(format!("{comp}: not in the allow-list")),
            Some(ok) => {
                for i in imports {
                    if !ok.contains(i) {
                        v.push(format!("{comp}: import `{i}` is not allowed"));
                    }
                }
            }
        }
    }
    for comp in allow.keys() {
        if !built.contains_key(comp) {
            v.push(format!("{comp}: listed but no built component found"));
        }
    }
    v
}

fn wasm_files(arg: &Path) -> Result<Vec<PathBuf>, String> {
    if arg.is_dir() {
        let mut out = Vec::new();
        let rd = std::fs::read_dir(arg).map_err(|e| format!("{}: {e}", arg.display()))?;
        for e in rd {
            let p = e.map_err(|e| format!("{}: {e}", arg.display()))?.path();
            if p.extension().and_then(|x| x.to_str()) == Some("wasm") {
                out.push(p);
            }
        }
        out.sort();
        Ok(out)
    } else {
        Ok(vec![arg.to_path_buf()])
    }
}

fn run(args: &[String]) -> Result<Vec<String>, String> {
    let [allow_path, inputs @ ..] = args else {
        return Err("usage: wit-import-allowlist <allowlist> <dir-or-wasm>...".to_string());
    };
    if inputs.is_empty() {
        return Err("usage: wit-import-allowlist <allowlist> <dir-or-wasm>...".to_string());
    }
    let text = std::fs::read_to_string(allow_path).map_err(|e| format!("{allow_path}: {e}"))?;
    let allow = parse_allowlist(&text)?;
    let mut built: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for a in inputs {
        for f in wasm_files(Path::new(a))? {
            let bytes = std::fs::read(&f).map_err(|e| format!("{}: {e}", f.display()))?;
            let imports = component::top_level_imports(&bytes)
                .map_err(|e| format!("{}: {e}", f.display()))?;
            let key = component_key(&f);
            if built.contains_key(&key) {
                return Err(format!(
                    "{}: a second file for component {key}",
                    f.display()
                ));
            }
            built.insert(key, imports);
        }
    }
    if built.is_empty() {
        return Err("no .wasm component found in the inputs".to_string());
    }
    for (c, i) in &built {
        println!(
            "{c}: {}",
            if i.is_empty() {
                "-".to_string()
            } else {
                i.join(", ")
            }
        );
    }
    let v = check(&allow, &built);
    if v.is_empty() {
        let n: usize = built.values().map(Vec::len).sum();
        println!(
            "wit-import-allowlist: PASS {} components, {n} imports, all allowed",
            built.len()
        );
    }
    Ok(v)
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match run(&args) {
        Ok(v) if v.is_empty() => ExitCode::SUCCESS,
        Ok(v) => {
            for m in &v {
                eprintln!("wit-import-allowlist: FAIL {m}");
            }
            ExitCode::from(1)
        }
        Err(e) => {
            eprintln!("wit-import-allowlist: {e}");
            ExitCode::from(2)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TYPES: &str = "pulseengine:falcon-cascade/types@0.13.0";

    fn fixture(name: &str) -> Vec<u8> {
        std::fs::read(
            Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("tests/fixtures")
                .join(name),
        )
        .unwrap()
    }

    fn built(entries: &[(&str, &[&str])]) -> BTreeMap<String, Vec<String>> {
        entries
            .iter()
            .map(|(c, i)| (c.to_string(), i.iter().map(|s| s.to_string()).collect()))
            .collect()
    }

    #[test]
    fn reads_the_imports_of_a_real_component() {
        // Agrees with `wasm-tools component wit` on this file.
        let imports = component::top_level_imports(&fixture("falcon-rate-vci.wasm")).unwrap();
        assert_eq!(imports, vec![TYPES.to_string()]);
    }

    #[test]
    fn reads_instance_and_func_imports() {
        let imports = component::top_level_imports(&fixture("falcon-rate-planted.wasm")).unwrap();
        assert_eq!(imports, vec![TYPES, "wasi:cli/environment@0.2.0", "log"]);
    }

    #[test]
    fn a_planted_import_fails_the_check() {
        let allow = parse_allowlist(&format!("falcon-rate {TYPES}\n")).unwrap();
        let imports = component::top_level_imports(&fixture("falcon-rate-planted.wasm")).unwrap();
        let mut b = BTreeMap::new();
        b.insert("falcon-rate".to_string(), imports);
        let v = check(&allow, &b);
        assert_eq!(v.len(), 2, "{v:?}");
        assert!(v[0].contains("wasi:cli/environment@0.2.0"));
        assert!(v[1].contains("`log`"));
    }

    #[test]
    fn the_shipped_allowlist_passes_the_real_component() {
        let allow = parse_allowlist(include_str!("../allowlist.txt")).unwrap();
        let imports = component::top_level_imports(&fixture("falcon-rate-vci.wasm")).unwrap();
        let mut only_rate = BTreeMap::new();
        only_rate.insert("falcon-rate".to_string(), imports);
        let v = check(&allow, &only_rate);
        // Only the other listed components are reported missing, each once.
        assert_eq!(v.len(), allow.len() - 1, "{v:?}");
        assert!(v
            .iter()
            .all(|m| m.ends_with("listed but no built component found")));
    }

    #[test]
    fn a_core_module_is_refused() {
        assert_eq!(
            component::top_level_imports(&fixture("core-module.wasm")),
            Err(component::ParseError::CoreModule)
        );
        assert_eq!(
            component::top_level_imports(b"not wasm"),
            Err(component::ParseError::NotWasm)
        );
    }

    #[test]
    fn unlisted_and_missing_components_fail() {
        let allow = parse_allowlist("falcon-flight -\n").unwrap();
        let v = check(&allow, &built(&[("falcon-new", &[])]));
        assert_eq!(
            v,
            vec![
                "falcon-new: not in the allow-list",
                "falcon-flight: listed but no built component found"
            ]
        );
    }

    #[test]
    fn a_dash_line_allows_nothing() {
        let allow = parse_allowlist("falcon-flight -\n").unwrap();
        assert!(check(&allow, &built(&[("falcon-flight", &[])])).is_empty());
        assert_eq!(
            check(&allow, &built(&[("falcon-flight", &[TYPES])])).len(),
            1
        );
    }

    #[test]
    fn allowlist_errors() {
        assert!(parse_allowlist("# only a comment\n").is_err());
        assert!(parse_allowlist("falcon-rate\n").is_err());
        assert!(parse_allowlist("falcon-rate a b\n").is_err());
    }

    #[test]
    fn component_keys_drop_the_version_suffix() {
        assert_eq!(
            component_key(Path::new("d/falcon-rate-vci.wasm")),
            "falcon-rate"
        );
        assert_eq!(
            component_key(Path::new("falcon-rate-v1.145.wasm")),
            "falcon-rate"
        );
        assert_eq!(component_key(Path::new("falcon-rate.wasm")), "falcon-rate");
    }

    #[test]
    fn empty_input_is_an_error_not_a_pass() {
        let dir = std::env::temp_dir().join(format!("wia-empty-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let allow = Path::new(env!("CARGO_MANIFEST_DIR")).join("allowlist.txt");
        let r = run(&[allow.display().to_string(), dir.display().to_string()]);
        assert!(r.is_err());
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
