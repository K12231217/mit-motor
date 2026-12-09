//! Shared plumbing: subprocess capture, git, file IO, check reporting, JSON emission.

use std::io::Read;
use std::path::Path;
use std::process::Command;

use crate::fs::rel;
use crate::policy::json_escape;

pub type CheckResult = Result<String, (String, Vec<String>)>;

pub fn fail(summary: impl Into<String>, details: Vec<String>) -> (String, Vec<String>) {
    (summary.into(), details)
}

/// Print `PASS/FAIL <id>` blocks; a single FAIL fails the gate (the error is already printed).
pub fn report(label: &str, ids: &str, checks: &[(&str, CheckResult)]) -> Result<(), String> {
    let mut failed = false;
    for (id, result) in checks {
        match result {
            Ok(summary) => println!("PASS  {id}  {summary}"),
            Err((summary, hits)) => {
                failed = true;
                println!("FAIL  {id}  {summary}");
                for hit in hits {
                    println!("          {hit}");
                }
            }
        }
    }
    println!();
    if failed {
        println!("{label}: FAIL —— 见上面 FAIL 行");
        Err(String::new())
    } else {
        println!("{label}: PASS —— {ids} 全部通过");
        Ok(())
    }
}

pub fn read(path: &Path) -> CheckResult {
    std::fs::read_to_string(path)
        .map_err(|e| fail(format!("无法读取 {}", rel(path)), vec![e.to_string()]))
}

pub fn read_str(path: impl AsRef<Path>) -> Result<String, String> {
    let path = path.as_ref();
    std::fs::read_to_string(path).map_err(|e| format!("无法读取 {}: {e}", path.display()))
}

/// Run a program and require a zero exit status; returns stdout.
pub fn capture(program: &Path, args: &[&str]) -> Result<String, String> {
    let out = Command::new(program)
        .args(args)
        .output()
        .map_err(|e| format!("无法运行 {}: {e}", program.display()))?;
    if !out.status.success() {
        return Err(format!(
            "{} {} 失败 ({}): {}",
            program.display(),
            args.join(" "),
            out.status,
            String::from_utf8_lossy(&out.stderr).trim()
        ));
    }
    Ok(String::from_utf8_lossy(&out.stdout).into_owned())
}

pub fn git(dir: &Path, args: &[&str]) -> Result<String, String> {
    let out = Command::new("git")
        .current_dir(dir)
        .args(args)
        .output()
        .map_err(|e| format!("无法运行 git {}: {e}", args.join(" ")))?;
    if out.status.success() {
        Ok(String::from_utf8_lossy(&out.stdout).into_owned())
    } else {
        Err(format!(
            "git {} 在 {} 失败: {}",
            args.join(" "),
            dir.display(),
            String::from_utf8_lossy(&out.stderr).trim()
        ))
    }
}

pub fn git_ok(dir: &Path, args: &[&str]) -> bool {
    Command::new("git")
        .current_dir(dir)
        .args(args)
        .output()
        .map(|o| o.status.success())
        .unwrap_or(false)
}

pub fn write_atomic(path: &Path, body: &str) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)
            .map_err(|e| format!("无法创建 {}: {e}", parent.display()))?;
    }
    let tmp = path.with_extension("tmp");
    std::fs::write(&tmp, body).map_err(|e| format!("无法写入 {}: {e}", tmp.display()))?;
    std::fs::rename(&tmp, path).map_err(|e| format!("无法安装 {}: {e}", path.display()))
}

pub fn clip(text: &str, max_chars: usize) -> String {
    let count = text.chars().count();
    if count <= max_chars {
        return text.to_string();
    }
    let mut out: String = text.chars().skip(count - max_chars).collect();
    out.insert_str(0, "…[truncated]\n");
    out
}

pub fn tail(path: &Path, max_chars: usize) -> String {
    let mut text = String::new();
    if let Ok(mut file) = std::fs::File::open(path) {
        let _ = file.read_to_string(&mut text);
    }
    clip(&text, max_chars)
}

pub fn jstr(s: &str) -> String {
    format!("\"{}\"", json_escape(s))
}

/// Emit a JSON object from pre-encoded values, one field per line.
pub fn jobject(rows: &[(&str, String)]) -> String {
    let body = rows
        .iter()
        .map(|(key, value)| format!("  {}: {value}", jstr(key)))
        .collect::<Vec<_>>()
        .join(",\n");
    format!("{{\n{body}\n}}\n")
}

pub fn jarray(items: &[String]) -> String {
    format!("[{}]", items.join(", "))
}
