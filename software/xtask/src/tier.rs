//! H3 分级门禁：耦合硬件的改动没有本次新增的台架证据就不得进 main。
//!
//! 分级按路径（`TIER_B_PREFIXES`）+ 词法等价性自动做：
//! - 绝不参与目标 ELF / 烧录的文件（`.gitignore`、`*.md`、纯库 `software/bsp/Cargo.lock`）豁免；
//! - 修改的 `.rs` 文件若与 `base` 去掉行注释后非注释词法序列逐字一致（零代码改动），豁免；
//! - 其余一切改动必须由 `git diff -U0 <base>...HEAD -- .scratch/handoff.md` 中**本次净新增**的
//!   `HIL: PASS <日期/说明>` 行放行，存量旧记录与搬行不算数。

use std::collections::BTreeSet;
use std::process::Command;

const TIER_B_PREFIXES: [&str; 4] = [
    "software/firmware/",
    "software/bsp/",
    "software/system/",
    "software/app/",
];
const HANDOFF: &str = ".scratch/handoff.md";
const HIL_MARKER: &str = "HIL: PASS";

/// 比较 `base...HEAD`，Tier B 实质改动且无新增 HIL 证据则 FAIL。
pub fn run(rest: &[String]) -> Result<(), String> {
    let base = match rest {
        [] => std::env::var("TIER_BASE").unwrap_or_else(|_| "origin/main".to_string()),
        [base] => base.clone(),
        _ => return Err("`tier` 至多接受一个参数：[base]".to_string()),
    };

    if base.bytes().all(|b| b == b'0') {
        println!("PASS  H3  基线是空提交（新分支），没有可比较的历史");
        return Ok(());
    }

    let merge_base = resolve_merge_base(&base)?;
    let range = format!("{base}...HEAD");
    let output = Command::new("git")
        .args(["diff", "--name-only", "--diff-filter=ACMR", &range])
        .output()
        .map_err(|e| format!("无法运行 git: {e}"))?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        return Err(fail(
            "无法与基线比较",
            stderr.lines().map(str::to_string).collect(),
        ));
    }

    let changed: Vec<String> = String::from_utf8_lossy(&output.stdout)
        .lines()
        .map(str::to_string)
        .filter(|line| !line.is_empty())
        .collect();
    let tier_b: Vec<&String> = changed
        .iter()
        .filter(|path| is_tier_b_change(&merge_base, path))
        .collect();

    if tier_b.is_empty() {
        println!(
            "PASS  H3  {} 个文件相对 `{base}` 有改动，全部是 Tier A（无目标代码/配置变更）",
            changed.len()
        );
        return Ok(());
    }

    let diff_out = Command::new("git")
        .args(["diff", "-U0", &range, "--", HANDOFF])
        .output()
        .map_err(|e| format!("无法读取 {HANDOFF} 的 git diff: {e}"))?;
    if !diff_out.status.success() {
        return Err(fail(
            "无法读取 HIL 证据 diff",
            vec![String::from_utf8_lossy(&diff_out.stderr).trim().to_string()],
        ));
    }
    let diff_text = String::from_utf8_lossy(&diff_out.stdout);

    if has_new_hil_pass(&diff_text) {
        println!(
            "PASS  H3  Tier B 改动 {} 个，{HANDOFF} 在 `{range}` 内有新增 `{HIL_MARKER}` 记录",
            tier_b.len()
        );
        return Ok(());
    }

    let mut details: Vec<String> = tier_b.iter().map(|path| (*path).clone()).collect();
    details.push(String::new());
    details.push(format!(
        "Tier B 改动需要 `{range}` 本次新增的台架证据才能进 main（存量旧记录不算）。二选一："
    ));
    details.push("  1) 把改动留在 hil-pending 分支 / Draft PR，先不合 main；".to_string());
    details.push(format!(
        "  2) 跑实测（RTT、示波器、电流采样），在 {HANDOFF} §3 新增一行 `{HIL_MARKER} <日期> <摘要>`。"
    ));
    Err(fail("Tier B 改动没有本次新增的 HIL 证据", details))
}

fn resolve_merge_base(base: &str) -> Result<String, String> {
    let output = Command::new("git")
        .args(["merge-base", base, "HEAD"])
        .output()
        .map_err(|e| format!("无法运行 git merge-base: {e}"))?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        let mut details: Vec<String> = stderr
            .lines()
            .filter(|line| line.starts_with("fatal:") || line.starts_with("error:"))
            .map(str::to_string)
            .collect();
        if details.is_empty() {
            details = stderr.lines().map(str::to_string).collect();
        }
        details.push(format!(
            "基线 `{base}` 不存在？PR 里先 `git fetch origin <base>:refs/remotes/origin/<base>`"
        ));
        return Err(fail("无法与基线比较", details));
    }
    Ok(String::from_utf8_lossy(&output.stdout).trim().to_string())
}

fn is_tier_b_change(merge_base: &str, path: &str) -> bool {
    if !is_tier_b_path(path) {
        return false;
    }
    if path.ends_with(".rs") {
        if let (Some(old_src), Some(new_src)) = (git_blob(merge_base, path), git_blob("HEAD", path))
        {
            if same_non_comment_rust(&old_src, &new_src) {
                return false;
            }
        }
    }
    true
}

/// 判定路径是否耦合硬件 / 目标 ELF。
fn is_tier_b_path(path: &str) -> bool {
    if !TIER_B_PREFIXES
        .iter()
        .any(|prefix| path.starts_with(prefix))
    {
        return false;
    }
    if path.ends_with("/.gitignore") || path.ends_with(".md") {
        return false;
    }
    if path == "software/bsp/Cargo.lock" {
        return false;
    }
    true
}

fn git_blob(rev: &str, path: &str) -> Option<String> {
    let spec = format!("{rev}:{path}");
    let out = Command::new("git").args(["show", &spec]).output().ok()?;
    out.status
        .success()
        .then(|| String::from_utf8_lossy(&out.stdout).into_owned())
}

/// 比较两份 `.rs` 源码在剔除 `//` 行注释与注释外空白折叠后是否逐字节相同。
///
/// 遇到块注释 `/*` 或原始字符串 `r"` / `r#` 一律保守返回 `false`（按有代码改动处理）。
fn same_non_comment_rust(a: &str, b: &str) -> bool {
    match (strip_line_comments_exact(a), strip_line_comments_exact(b)) {
        (Some(ca), Some(cb)) => ca == cb,
        _ => false,
    }
}

fn strip_line_comments_exact(src: &str) -> Option<String> {
    let bytes = src.as_bytes();
    let mut out: Vec<u8> = Vec::with_capacity(bytes.len());
    let mut i = 0usize;
    let mut in_str = false;
    let mut last_ws = true;

    while i < bytes.len() {
        let b = bytes[i];
        if in_str {
            out.push(b);
            if b == b'\\' && i + 1 < bytes.len() {
                out.push(bytes[i + 1]);
                i += 2;
                continue;
            }
            if b == b'"' {
                in_str = false;
            }
            i += 1;
            continue;
        }

        // 含 `"` 或 `/` 的字符字面量整体拷贝，避免误判成字符串起点或注释，同时不影响 `'static` 生命周期。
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

        // 块注释与原始字符串保守拒绝，交给人工 HIL。
        if b == b'/' && i + 1 < bytes.len() && bytes[i + 1] == b'*' {
            return None;
        }
        if b == b'r' && i + 1 < bytes.len() && matches!(bytes[i + 1], b'"' | b'#') {
            let prev_ident =
                i > 0 && (bytes[i - 1].is_ascii_alphanumeric() || bytes[i - 1] == b'_');
            if !prev_ident {
                return None;
            }
        }

        // 行注释（含 `///`、`//!`）跳到换行符；换行自身按空白处理以保留前后 token 分隔。
        if b == b'/' && i + 1 < bytes.len() && bytes[i + 1] == b'/' {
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
            i += 1;
            continue;
        }

        if b.is_ascii_whitespace() {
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

/// 从 `git diff -U0` 输出里找净新增的 `HIL: PASS <非空说明>` 行。
fn has_new_hil_pass(diff: &str) -> bool {
    let mut added = BTreeSet::new();
    let mut removed = BTreeSet::new();

    for raw in diff.lines() {
        let line = raw.trim_end_matches('\r');
        if let Some(rest) = line.strip_prefix('+') {
            if !line.starts_with("+++") {
                if let Some(norm) = normalize_hil_line(rest) {
                    added.insert(norm);
                }
            }
        } else if let Some(rest) = line.strip_prefix('-') {
            if !line.starts_with("---") {
                if let Some(norm) = normalize_hil_line(rest) {
                    removed.insert(norm);
                }
            }
        }
    }

    added.difference(&removed).next().is_some()
}

fn normalize_hil_line(line: &str) -> Option<String> {
    let trimmed = line.trim_start_matches(['-', '*', ' ', '\t']).trim_end();
    let payload = trimmed.strip_prefix(HIL_MARKER)?.trim();
    (!payload.is_empty()).then(|| trimmed.to_string())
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
    use super::{has_new_hil_pass, is_tier_b_path, same_non_comment_rust};

    #[test]
    fn tier_b_keeps_build_and_flash_inputs_strict() {
        assert!(is_tier_b_path("software/firmware/src/bin/main.rs"));
        assert!(is_tier_b_path("software/firmware/memory.x"));
        assert!(is_tier_b_path("software/firmware/Cargo.toml"));
        assert!(is_tier_b_path("software/firmware/Cargo.lock"));
        assert!(is_tier_b_path("software/firmware/.cargo/config.toml"));
        assert!(is_tier_b_path("software/bsp/src/motor/bus_pwm.rs"));
        assert!(is_tier_b_path("software/bsp/Cargo.toml"));

        assert!(!is_tier_b_path("software/algorithms/src/lib.rs"));
        assert!(!is_tier_b_path("software/firmware/README.md"));
        assert!(!is_tier_b_path("software/bsp/.gitignore"));
        assert!(!is_tier_b_path("software/bsp/Cargo.lock"));
    }

    #[test]
    fn comment_only_rust_diff_is_exact_and_rejects_code_or_literal_edits() {
        let before = "\
/// [`TRACE_FLAG_FROZEN`] / [`TRACE_FLAG_SELFTEST`] 位。
pub fn label(x: &'static str) -> &'static str {
    let s = \"line1\n// inside string\";
    let _ = ('\"', '/', s);
    x // trailing note
}
";
        let doc_fixed = "\
/// [`TRACE_FLAG_FROZEN`] 位。
/// 新增一段说明。
pub fn label(x: &'static str) -> &'static str {
    let s = \"line1\n// inside string\";
    let _ = ('\"', '/', s);
    x
}
";
        assert!(same_non_comment_rust(before, doc_fixed));

        // 字符串内部的 `//` 改动属于代码改动，绝不能当成注释放行。
        let literal_changed = doc_fixed.replace("// inside string", "// changed string");
        assert!(!same_non_comment_rust(before, &literal_changed));

        // 任意标识符/数字改动必须判定不等价。
        let code_changed = doc_fixed.replace("x\n}", "\"other\"\n}");
        assert!(!same_non_comment_rust(before, &code_changed));

        // 块注释保守拒绝。
        assert!(!same_non_comment_rust(
            "/* a */ pub fn f() {}",
            "pub fn f() {}"
        ));
    }

    #[test]
    fn hil_evidence_must_be_newly_added_and_non_empty() {
        assert!(!has_new_hil_pass(""));

        let moved = "\
--- a/.scratch/handoff.md
+++ b/.scratch/handoff.md
@@ -26 +40 @@
-HIL: PASS 2026-11-28 T-015 复跑
+HIL: PASS 2026-11-28 T-015 复跑
";
        assert!(!has_new_hil_pass(moved));
        assert!(!has_new_hil_pass("+HIL: PASS   \n"));

        let fresh = "+HIL: PASS 2026-12-01 T-017 STM32G474RBT3 实板验证\n";
        assert!(has_new_hil_pass(fresh));
    }
}
