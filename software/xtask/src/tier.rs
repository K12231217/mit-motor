//! H3 hardware-evidence binding (`cargo xtask tier [base] [--committed-only]`).
//!
//! Tier B follows real link dependencies of `software/firmware`, and proof is a structured
//! `bench` receipt (`.scratch/hil/bench-receipt.json` or committed `governance/bench-receipt.json`):
//! `pass=true`, valid `elf_sha256`, `git_head` an ancestor of HEAD, and no newer Tier B change.

use std::path::Path;
use std::process::Command;

use crate::hil_bench::BENCH_RECEIPT_PATH;
use crate::policy::parse_json;
use crate::scope::collect_changed_paths;
use crate::support::{git, git_ok};

const FIRMWARE_CARGO_TOML: &str = "software/firmware/Cargo.toml";
const COMMITTED_RECEIPT_PATH: &str = "governance/bench-receipt.json";

const ALWAYS_TIER_B_PREFIXES: [&str; 6] = [
    "software/firmware/",
    "software/bsp/",
    "software/system/",
    "software/app/",
    "software/contracts/src/motor/config_hw.rs",
    "software/contracts/src/joint/config_budget.rs",
];

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BenchReceipt {
    pub git_head: String,
    pub elf_sha256: String,
    pub mode: String,
    pub pass: bool,
}

pub fn run(rest: &[String]) -> Result<(), String> {
    let mut base_arg: Option<String> = None;
    let mut committed_only = false;
    for arg in rest {
        match arg.as_str() {
            "--committed-only" => committed_only = true,
            other if other.starts_with('-') => {
                return Err(format!(
                    "usage: cargo xtask tier [base] [--committed-only] (unexpected `{other}`)"
                ))
            }
            other if base_arg.is_none() => base_arg = Some(other.to_string()),
            _ => return Err("`tier` 至多接受一个基线参数 [base]".to_string()),
        }
    }
    let base = base_arg
        .or_else(|| std::env::var("TIER_BASE").ok())
        .unwrap_or_else(|| "origin/main".to_string());
    if base.bytes().all(|b| b == b'0') {
        println!("PASS  H3  基线是空提交（新分支），没有可比较的历史");
        return Ok(());
    }

    let merge_base = resolve_merge_base(&base)?;
    let fw_manifest = std::fs::read_to_string(FIRMWARE_CARGO_TOML)
        .map_err(|e| format!("无法读取 {FIRMWARE_CARGO_TOML}: {e}"))?;
    let prefixes = active_tier_b_prefixes(&fw_manifest);
    let changed = collect_changed_paths(Some(&base), committed_only)?;
    let tier_b: Vec<&String> = changed
        .iter()
        .filter(|path| is_tier_b_change(&merge_base, path, &prefixes, committed_only))
        .collect();

    if tier_b.is_empty() {
        println!(
            "PASS  H3  {} 个文件相对 `{base}` 有改动，全部非 Tier B（动态前缀 {} 项）",
            changed.len(),
            prefixes.len()
        );
        return Ok(());
    }

    let receipt_path = if Path::new(BENCH_RECEIPT_PATH).is_file() {
        BENCH_RECEIPT_PATH
    } else if Path::new(COMMITTED_RECEIPT_PATH).is_file() {
        COMMITTED_RECEIPT_PATH
    } else {
        return Err(fail_missing_receipt(&base, &tier_b));
    };
    let receipt = parse_bench_receipt(
        &std::fs::read_to_string(receipt_path)
            .map_err(|e| fail("无法读取 bench 回执", vec![format!("{receipt_path}: {e}")]))?,
    )
    .map_err(|e| fail("bench 回执校验失败", vec![format!("{receipt_path}: {e}")]))?;

    if !git_ok(
        Path::new("."),
        &["merge-base", "--is-ancestor", &receipt.git_head, "HEAD"],
    ) {
        return Err(fail(
            "bench 回执的 git_head 不是当前 HEAD 祖先",
            vec![format!(
                "{receipt_path}: git_head={} 无法关联当前分支",
                receipt.git_head
            )],
        ));
    }

    let since_receipt = collect_changed_paths(Some(&receipt.git_head), committed_only)?;
    let stale: Vec<&String> = since_receipt
        .iter()
        .filter(|path| is_tier_b_change(&receipt.git_head, path, &prefixes, committed_only))
        .collect();
    if !stale.is_empty() {
        let mut details: Vec<String> = stale.iter().map(|p| (*p).clone()).collect();
        details.push(format!(
            "以上 Tier B 文件在 bench 回执（{}）之后又有改动，请重新运行 `cargo xtask bench`",
            &receipt.git_head[..receipt.git_head.len().min(12)]
        ));
        return Err(fail("bench 回执已过期", details));
    }

    println!(
        "PASS  H3  Tier B 改动 {} 个，已由结构化回执 `{receipt_path}`（mode={} elf={}）验证",
        tier_b.len(),
        receipt.mode,
        receipt.elf_sha256
    );
    Ok(())
}

fn fail_missing_receipt(base: &str, tier_b: &[&String]) -> String {
    let mut details: Vec<String> = tier_b.iter().map(|path| (*path).clone()).collect();
    details.push(String::new());
    details.push(format!(
        "Tier B 改动相对 `{base}` 缺少机器生成的实板回执（手写 `HIL: PASS` 不再算数）。请由 Adjudicator/人工运行："
    ));
    details.push("  cargo xtask bench [--enable-zero]".to_string());
    details.push(format!(
        "生成 `{BENCH_RECEIPT_PATH}`（或提交 `{COMMITTED_RECEIPT_PATH}`）后再合入。"
    ));
    fail("Tier B 改动缺少结构化 bench 回执", details)
}

fn active_tier_b_prefixes(firmware_cargo_toml: &str) -> Vec<&'static str> {
    let mut prefixes = ALWAYS_TIER_B_PREFIXES.to_vec();
    for (pkg, prefix) in [
        ("foc-fast-core", "software/foc-fast-core/src/"),
        ("algorithms", "software/algorithms/src/"),
        ("motor-safety", "software/motor-safety/src/"),
    ] {
        if cargo_toml_has_dep(firmware_cargo_toml, pkg) {
            prefixes.push(prefix);
        }
    }
    prefixes
}

fn cargo_toml_has_dep(cargo_toml: &str, pkg: &str) -> bool {
    let mut in_deps = false;
    let table_exact = format!("[dependencies.{pkg}]");
    for raw in cargo_toml.lines() {
        let line = raw.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        if line == table_exact {
            return true;
        }
        if line.starts_with('[') {
            in_deps = line == "[dependencies]";
            continue;
        }
        if in_deps {
            if let Some((key, _)) = line.split_once('=') {
                if key.trim().trim_matches('"') == pkg {
                    return true;
                }
            }
        }
    }
    false
}

fn parse_bench_receipt(text: &str) -> Result<BenchReceipt, String> {
    let json = parse_json(text)?;
    let pass = json.bool_field("pass")?;
    if !pass {
        return Err("receipt has pass=false".to_string());
    }
    let hex = |key: &str, min: usize| -> Result<String, String> {
        let value = json.string_field(key)?;
        if value.len() < min || !value.chars().all(|c| c.is_ascii_hexdigit()) {
            return Err(format!("invalid {key} `{value}`"));
        }
        Ok(value)
    };
    Ok(BenchReceipt {
        git_head: hex("git_head", 7)?,
        elf_sha256: hex("elf_sha256", 16)?,
        mode: json.string_field("mode")?,
        pass,
    })
}

fn resolve_merge_base(base: &str) -> Result<String, String> {
    match git(Path::new("."), &["merge-base", base, "HEAD"]) {
        Ok(out) => Ok(out.trim().to_string()),
        Err(e) => {
            let details = e
                .lines()
                .filter(|line| line.starts_with("fatal:") || line.starts_with("error:"))
                .map(str::to_string)
                .chain(std::iter::once(format!(
                    "基线 `{base}` 不存在？PR 里先 `git fetch origin <base>:refs/remotes/origin/<base>`"
                )))
                .collect();
            Err(fail("无法与基线比较", details))
        }
    }
}

fn is_tier_b_change(base_rev: &str, path: &str, prefixes: &[&str], committed_only: bool) -> bool {
    if !is_tier_b_path(path, prefixes) {
        return false;
    }
    if path.ends_with(".rs") {
        let new_src = if committed_only {
            git_blob("HEAD", path)
        } else {
            std::fs::read_to_string(path)
                .ok()
                .or_else(|| git_blob("HEAD", path))
        };
        if let (Some(old), Some(new)) = (git_blob(base_rev, path), new_src) {
            if same_non_comment_rust(&old, &new) {
                return false;
            }
        }
    }
    true
}

/// Whether a path couples hardware or the target ELF.
fn is_tier_b_path(path: &str, prefixes: &[&str]) -> bool {
    let matched = prefixes
        .iter()
        .any(|prefix| match prefix.strip_suffix('/') {
            Some(dir) => path.starts_with(&format!("{dir}/")),
            None => path == *prefix,
        });
    matched
        && !path.ends_with("/.gitignore")
        && !path.ends_with(".md")
        && path != "software/bsp/Cargo.lock"
        && !path.ends_with("/tests.rs")
}

fn git_blob(rev: &str, path: &str) -> Option<String> {
    let out = Command::new("git")
        .args(["show", &format!("{rev}:{path}")])
        .output()
        .ok()?;
    out.status
        .success()
        .then(|| String::from_utf8_lossy(&out.stdout).into_owned())
}

fn same_non_comment_rust(a: &str, b: &str) -> bool {
    match (strip_line_comments_exact(a), strip_line_comments_exact(b)) {
        (Some(ca), Some(cb)) => ca == cb,
        _ => false,
    }
}

/// Strip comments and collapse whitespace while preserving literals; `None` on unlexable input.
fn strip_line_comments_exact(src: &str) -> Option<String> {
    let bytes = src.as_bytes();
    let mut out: Vec<u8> = Vec::with_capacity(bytes.len());
    let (mut i, mut in_str, mut last_ws) = (0usize, false, true);
    while i < bytes.len() {
        let b = bytes[i];
        if in_str {
            out.push(b);
            if b == b'\\' && i + 1 < bytes.len() {
                out.push(bytes[i + 1]);
                i += 2;
                continue;
            }
            in_str = b != b'"';
            i += 1;
            continue;
        }
        if b == b'\'' {
            if i + 2 < bytes.len() && bytes[i + 2] == b'\'' && matches!(bytes[i + 1], b'"' | b'/') {
                out.extend_from_slice(&bytes[i..i + 3]);
                last_ws = false;
                i += 3;
                continue;
            }
            if i + 3 < bytes.len()
                && bytes[i + 1] == b'\\'
                && bytes[i + 3] == b'\''
                && matches!(bytes[i + 2], b'"' | b'\'')
            {
                out.extend_from_slice(&bytes[i..i + 4]);
                last_ws = false;
                i += 4;
                continue;
            }
        }
        if b == b'/' && bytes.get(i + 1) == Some(&b'*') {
            return None;
        }
        if b == b'r' && bytes.get(i + 1).is_some_and(|n| matches!(n, b'"' | b'#')) {
            let prev_ident =
                i > 0 && (bytes[i - 1].is_ascii_alphanumeric() || bytes[i - 1] == b'_');
            if !prev_ident {
                return None;
            }
        }
        if b == b'/' && bytes.get(i + 1) == Some(&b'/') {
            i += 2;
            while i < bytes.len() && bytes[i] != b'\n' {
                i += 1;
            }
            continue;
        }
        if b == b'"' {
            in_str = true;
            last_ws = false;
            out.push(b);
        } else if b.is_ascii_whitespace() {
            if !last_ws {
                out.push(b' ');
                last_ws = true;
            }
        } else {
            out.push(b);
            last_ws = false;
        }
        i += 1;
    }
    if in_str {
        return None;
    }
    if out.last() == Some(&b' ') {
        out.pop();
    }
    String::from_utf8(out).ok()
}

fn fail(summary: &str, details: Vec<String>) -> String {
    println!("FAIL  H3  {summary}");
    for line in &details {
        if line.is_empty() {
            println!();
        } else {
            println!("          {line}");
        }
    }
    println!();
    println!("tier: FAIL —— 见上面 FAIL 行");
    String::new()
}

#[cfg(test)]
mod tests {
    use super::{
        active_tier_b_prefixes, is_tier_b_path, parse_bench_receipt, same_non_comment_rust,
    };

    #[test]
    fn dynamic_tier_b_follows_firmware_cargo_toml_dependencies() {
        let unlinked = "\
[package]
name = \"mit-motor\"
[dependencies]
bsp = { path = \"../bsp\" }
contracts = { path = \"../contracts\" }
";
        let p = active_tier_b_prefixes(unlinked);
        for path in [
            "software/firmware/src/bin/main.rs",
            "software/bsp/src/motor/bus_pwm.rs",
            "software/contracts/src/motor/config_hw.rs",
            "software/contracts/src/joint/config_budget.rs",
        ] {
            assert!(is_tier_b_path(path, &p), "{path}");
        }
        for path in [
            "software/foc-fast-core/src/motor/chain_current.rs",
            "software/algorithms/src/motor/config_policy.rs",
            "software/motor-safety/src/motor/service_safety.rs",
        ] {
            assert!(!is_tier_b_path(path, &p), "{path}");
        }

        let linked = "\
[package]
name = \"mit-motor\"
[dependencies]
bsp = { path = \"../bsp\" }
foc-fast-core = { path = \"../foc-fast-core\" }
algorithms = { path = \"../algorithms\" }
motor-safety = { path = \"../motor-safety\" }
";
        let p = active_tier_b_prefixes(linked);
        for path in [
            "software/foc-fast-core/src/motor/chain_current.rs",
            "software/algorithms/src/motor/config_policy.rs",
            "software/motor-safety/src/motor/service_safety.rs",
        ] {
            assert!(is_tier_b_path(path, &p), "{path}");
        }
        for path in [
            "software/foc-fast-core/src/motor/chain_fast/tests.rs",
            "software/firmware/README.md",
            "software/bsp/.gitignore",
            "software/bsp/Cargo.lock",
        ] {
            assert!(!is_tier_b_path(path, &p), "{path}");
        }
    }

    #[test]
    fn comment_only_rust_diff_is_exact_and_rejects_code_or_literal_edits() {
        let before = "\
/// doc
pub fn label(x: &'static str) -> &'static str {
    let s = \"line1\n// inside string\";
    let _ = ('\"', '/', s);
    x // trailing note
}
";
        let fixed = before
            .replace("/// doc", "/// updated doc")
            .replace("x // trailing note", "x");
        assert!(same_non_comment_rust(before, &fixed));
        assert!(!same_non_comment_rust(
            before,
            &fixed.replace("// inside string", "// changed string")
        ));
        assert!(!same_non_comment_rust(
            before,
            &fixed.replace("x\n}", "\"other\"\n}")
        ));
        assert!(!same_non_comment_rust(
            "/* a */ pub fn f() {}",
            "pub fn f() {}"
        ));
    }

    #[test]
    fn receipt_parser_requires_valid_passing_json_not_prose() {
        assert!(parse_bench_receipt("HIL: PASS 2026-12-02 forged").is_err());
        assert!(parse_bench_receipt(
            r#"{"git_head":"c3f2729aff46bbdf","elf_sha256":"cc0f2890ebd62972","mode":"safe-off","pass":false}"#
        )
        .is_err());
        let r = parse_bench_receipt(
            r#"{"git_head":"c3f2729aff46bbdf20b9a9c5a52724ad279a2a3b","elf_sha256":"cc0f2890ebd62972","mode":"safe-off","pass":true}"#,
        )
        .expect("valid receipt");
        assert!(r.pass);
        assert_eq!(r.elf_sha256, "cc0f2890ebd62972");
    }
}
