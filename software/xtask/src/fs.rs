//! Source-tree traversal and path display, shared by `arch` and `hygiene`.

use std::path::{Path, PathBuf};

/// 固件/算法源码树（I2/I7/I8/I9 与 hygiene H2/H4/H5/H6 共用的唯一清单）。
pub const FIRMWARE_SRC_ROOTS: [&str; 6] = [
    "software/contracts/src",
    "software/foc-fast-core/src",
    "software/algorithms/src",
    "software/motor-safety/src",
    "software/bsp/src",
    "software/firmware/src",
];

pub fn collect_rs(dir: &Path, out: &mut Vec<PathBuf>) -> std::io::Result<()> {
    for entry in std::fs::read_dir(dir)? {
        let path = entry?.path();
        if path.is_dir() {
            collect_rs(&path, out)?;
        } else if path.extension().is_some_and(|ext| ext == "rs") {
            out.push(path);
        }
    }
    Ok(())
}

/// 路径 → 正斜杠写法（命中行与注册表统一这一种）。
pub fn rel(path: &Path) -> String {
    path.to_string_lossy().replace('\\', "/")
}

/// 去掉一行的字符串字面量与 `//` 注释，返回代码骨架。
///
/// 边界：块注释（H5 已禁止）与 `'{'` 字符字面量不在覆盖内。
pub fn code_only(line: &str) -> String {
    let mut out = String::with_capacity(line.len());
    let (mut in_str, mut escaped, mut prev) = (false, false, '\0');
    for ch in line.chars() {
        if in_str {
            if escaped {
                escaped = false;
            } else if ch == '\\' {
                escaped = true;
            } else if ch == '"' {
                in_str = false;
            }
        } else if ch == '/' && prev == '/' {
            out.pop();
            break;
        } else if ch == '"' {
            in_str = true;
        } else {
            out.push(ch);
        }
        prev = ch;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::code_only;

    #[test]
    fn code_only_drops_literals_and_line_comments() {
        assert_eq!(
            code_only("let s = \"{\"; let t = 1;"),
            "let s = ; let t = 1;"
        );
        assert_eq!(code_only("    if x { // } 注释"), "    if x { ");
        assert_eq!(code_only("// todo!() mention"), "");
        assert_eq!(code_only("let u = a / b; // 除法"), "let u = a / b; ");
    }
}
