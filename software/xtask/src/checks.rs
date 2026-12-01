//! 架构不变量检查（docs/software-architecture.md §9）。
//!
//! I1 / I2 / I3 全部在本进程内实现，不经过 shell：命令的可用性不取决于 PATH
//! 里哪个 bash 先命中。检查没法执行时（命令失败、产物缺失）一律 FAIL，不降级
//! 成 N/A —— N/A 不是通过。

use std::path::{Path, PathBuf};
use std::process::Command;

use crate::fs::{collect_rs, rel};
use crate::{elf_path, host_triple, rustc_output, tool};

const SCAN_ROOTS: [&str; 3] = [
    "software/contracts/src",
    "software/foc-fast-core/src",
    "software/algorithms/src",
];

/// 单层依赖契约：直接依赖走白名单（防止悄悄挂新 crate），全传递树走黑名单（防止跨层反向穿透）。
struct DepRule {
    dir: &'static str,
    pkg: &'static str,
    allowed_direct: &'static [&'static str],
    banned_transitive: &'static [&'static str],
}

/// I1 分层依赖矩阵：`contracts ← foc-fast-core ← algorithms`，`contracts ← bsp`。
///
/// `foc-fast-core` 是 20 kHz 快环纯计算内核：在依赖图上物理断绝对 `algorithms`（含
/// `GainGate`/`service_fsm`）、`bsp`、HAL、`rtic` 与 `defmt` 的访问。
const DEP_RULES: [DepRule; 4] = [
    DepRule {
        dir: ".",
        pkg: "contracts",
        allowed_direct: &[],
        banned_transitive: &[],
    },
    DepRule {
        dir: ".",
        pkg: "foc-fast-core",
        allowed_direct: &["contracts"],
        banned_transitive: &[
            "algorithms",
            "bsp",
            "system",
            "app",
            "mit-motor",
            "embassy-stm32",
            "embassy-executor",
            "rtic",
            "defmt",
        ],
    },
    DepRule {
        dir: ".",
        pkg: "algorithms",
        allowed_direct: &["contracts", "foc-fast-core"],
        banned_transitive: &[
            "bsp",
            "system",
            "app",
            "mit-motor",
            "embassy-stm32",
            "embassy-executor",
            "rtic",
        ],
    },
    DepRule {
        dir: "software/bsp",
        pkg: "bsp",
        allowed_direct: &["contracts", "cortex-m", "embassy-stm32"],
        banned_transitive: &[
            "foc-fast-core",
            "algorithms",
            "system",
            "app",
            "mit-motor",
            "embassy-executor",
            "rtic",
        ],
    },
];

enum Outcome {
    Pass(String),
    Fail {
        summary: String,
        details: Vec<String>,
    },
}

struct Report {
    id: &'static str,
    outcome: Outcome,
}

/// 跑全部检查并打印报告；有 FAIL 则返回错误（main 映射成退出码 1）。
pub fn run() -> Result<(), String> {
    let reports = [
        Report {
            id: "I1",
            outcome: check_deps(),
        },
        Report {
            id: "I2",
            outcome: check_unsafe(),
        },
        Report {
            id: "I3",
            outcome: check_no_heap(),
        },
        Report {
            id: "I4",
            outcome: check_isr_purity(),
        },
        Report {
            id: "I7",
            outcome: check_fsm_single_owner(),
        },
    ];

    let mut failed = false;
    for report in &reports {
        match &report.outcome {
            Outcome::Pass(msg) => println!("PASS  {:<3} {msg}", report.id),
            Outcome::Fail { summary, details } => {
                failed = true;
                println!("FAIL  {:<3} {summary}", report.id);
                for line in details {
                    println!("          {line}");
                }
            }
        }
    }

    println!();
    if failed {
        println!("arch_check: FAIL —— 见上面 FAIL 行");
        // 报告已经打印过，这里不再让 main 追加一条没信息量的 `xtask: `。
        Err(String::new())
    } else {
        println!("arch_check: PASS —— I1/I2/I3/I4/I7 全部通过");
        Ok(())
    }
}

/// I1 —— 分层依赖矩阵：`contracts` 零依赖、`algorithms` 仅依赖 `contracts`、`bsp` 不反向依赖上层或运行时。
fn check_deps() -> Outcome {
    let mut violations = Vec::new();

    for rule in &DEP_RULES {
        let direct = match cargo_tree(rule.dir, rule.pkg, &["--depth", "1"]) {
            Ok(out) => out,
            Err((summary, details)) => return Outcome::Fail { summary, details },
        };
        let full = match cargo_tree(rule.dir, rule.pkg, &[]) {
            Ok(out) => out,
            Err((summary, details)) => return Outcome::Fail { summary, details },
        };
        violations.extend(evaluate_dep_rule(rule, &direct, &full));
    }

    if violations.is_empty() {
        Outcome::Pass(
            "contracts 零依赖；foc-fast-core → {contracts}；algorithms → {contracts, foc-fast-core}；bsp → {contracts, cortex-m, embassy-stm32} 且无反向依赖"
                .to_string(),
        )
    } else {
        Outcome::Fail {
            summary: "分层依赖矩阵违反 I1：".to_string(),
            details: violations,
        }
    }
}

fn cargo_tree(dir: &str, pkg: &str, extra: &[&str]) -> Result<String, (String, Vec<String>)> {
    let mut cmd = Command::new("cargo");
    cmd.current_dir(dir)
        .args([
            "tree", "--locked", "-p", pkg, "--edges", "no-dev", "--prefix", "none",
        ])
        .args(extra);
    let output = cmd
        .output()
        .map_err(|e| (format!("cargo tree -p {pkg} 无法启动"), vec![e.to_string()]))?;
    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        let mut details: Vec<String> = stderr.lines().map(str::to_string).collect();
        details.push(format!("exit status: {}", output.status));
        return Err((format!("cargo tree -p {pkg} 失败"), details));
    }
    Ok(String::from_utf8_lossy(&output.stdout).into_owned())
}

fn evaluate_dep_rule(rule: &DepRule, direct_tree: &str, full_tree: &str) -> Vec<String> {
    let mut hits = Vec::new();
    for line in direct_tree.lines() {
        let Some(name) = tree_pkg_name(line) else {
            continue;
        };
        if name != rule.pkg && !rule.allowed_direct.contains(&name) {
            hits.push(format!("{} 未授权直接依赖：{line}", rule.pkg));
        }
    }
    for line in full_tree.lines() {
        let Some(name) = tree_pkg_name(line) else {
            continue;
        };
        if rule.banned_transitive.contains(&name) {
            hits.push(format!("{} 传递树出现禁用包：{line}", rule.pkg));
        }
    }
    hits
}

/// `--prefix none` 的每行形如 `<name> v<version>`，可带 `(path)` 或 `(*)`。
/// 只认"包名 + 版本"两列，避免命中路径里出现的同名字符串。
fn tree_pkg_name(line: &str) -> Option<&str> {
    let mut it = line.split_whitespace();
    let (name, version) = (it.next()?, it.next()?);
    version
        .strip_prefix('v')
        .is_some_and(|v| v.starts_with(|c: char| c.is_ascii_digit()))
        .then_some(name)
}

/// I2 —— 禁止 `unsafe`，唯一豁免是 lint 名 `unsafe_code`。
fn check_unsafe() -> Outcome {
    let mut files = Vec::new();
    for root in SCAN_ROOTS {
        if let Err(e) = collect_rs(Path::new(root), &mut files) {
            return Outcome::Fail {
                summary: format!("无法扫描 {root}"),
                details: vec![e.to_string()],
            };
        }
    }
    files.sort();

    let mut hits = Vec::new();
    for file in &files {
        let bytes = match std::fs::read(file) {
            Ok(bytes) => bytes,
            Err(e) => {
                return Outcome::Fail {
                    summary: format!("无法读取 {}", rel(file)),
                    details: vec![e.to_string()],
                }
            }
        };
        let path = rel(file);
        for (idx, raw) in bytes.split(|b| *b == b'\n').enumerate() {
            let line = String::from_utf8_lossy(raw);
            let line = line.trim_end_matches('\r');
            if line.contains("unsafe") && !line.contains("unsafe_code") {
                hits.push(format!("{path}:{}:{}", idx + 1, line.trim_end()));
            }
        }
    }

    if hits.is_empty() {
        Outcome::Pass(format!(
            "{} 中 unsafe 零命中（已豁免 lint 名 unsafe_code）",
            SCAN_ROOTS.join(", ")
        ))
    } else {
        Outcome::Fail {
            summary: format!("以下位置出现 unsafe（扫描：{}）：", SCAN_ROOTS.join(", ")),
            details: hits,
        }
    }
}

/// I3 —— 无堆：链接产物里没有分配器符号。
///
/// ELF 路径由 `cargo metadata` 推出（`cargo xtask rel` 的产物）。不存在就直接
/// FAIL 并给出下一步命令，不自动构建、不静默通过。
fn check_no_heap() -> Outcome {
    let elf = match elf_path() {
        Ok(path) => path,
        Err(e) => {
            return Outcome::Fail {
                summary: "无法从 cargo metadata 推出 ELF 路径".to_string(),
                details: vec![e],
            }
        }
    };
    if !elf.is_file() {
        return Outcome::Fail {
            summary: format!("release ELF 不存在：{}", elf.display()),
            details: vec!["先跑 `cargo xtask rel` 生成 ELF（本检查不自动构建）".to_string()],
        };
    }

    let nm = match llvm_nm() {
        Ok(nm) => nm,
        Err(e) => {
            return Outcome::Fail {
                summary: "找不到 llvm-nm".to_string(),
                details: vec![e],
            }
        }
    };

    let output = match Command::new(&nm).arg(&elf).output() {
        Ok(output) => output,
        Err(e) => {
            return Outcome::Fail {
                summary: format!("无法运行 {}", nm.display()),
                details: vec![e.to_string()],
            }
        }
    };
    if !output.status.success() {
        let mut details: Vec<String> = String::from_utf8_lossy(&output.stderr)
            .lines()
            .map(str::to_string)
            .collect();
        details.push(format!("exit status: {}", output.status));
        return Outcome::Fail {
            summary: format!("llvm-nm {} 失败", elf.display()),
            details,
        };
    }

    let hits: Vec<String> = String::from_utf8_lossy(&output.stdout)
        .lines()
        .filter(|line| line.contains("__rust_alloc") || line.contains("__rg_alloc"))
        .map(str::to_string)
        .collect();
    if hits.is_empty() {
        Outcome::Pass(format!(
            "llvm-nm {}：无 __rust_alloc/__rg_alloc",
            elf.display()
        ))
    } else {
        Outcome::Fail {
            summary: format!("{} 含分配器符号：", elf.display()),
            details: hits,
        }
    }
}

/// I4 —— 20 kHz 任务只由硬件事件驱动：ISR 函数体内无 `defmt`/`await`/锁/解包。
///
/// 只看 `#[task(binds = TIM1_UP…)]` 的函数体，不看整个文件：`init`/`monitor` 本来
/// 就用 `defmt`。锚点找不到即 FAIL —— 任务改名或挪走不能让这条不变量悄悄失效。
fn check_isr_purity() -> Outcome {
    const SOURCE: &str = "software/firmware/src/bin/main.rs";
    const NEEDLES: [&str; 5] = ["defmt", ".await", ".lock(", "unwrap(", "expect("];

    let text = match std::fs::read_to_string(SOURCE) {
        Ok(text) => text,
        Err(e) => {
            return Outcome::Fail {
                summary: format!("无法读取 {SOURCE}"),
                details: vec![e.to_string()],
            }
        }
    };
    let lines: Vec<&str> = text.lines().collect();
    let Some((start, end)) = isr_body(&lines) else {
        let anchored = lines
            .iter()
            .any(|line| line.contains("#[task(binds = TIM1_UP"));
        return Outcome::Fail {
            summary: if anchored {
                format!("{SOURCE}：TIM1 ISR 的花括号不配对，无法确定扫描区间")
            } else {
                format!("{SOURCE} 里找不到 `#[task(binds = TIM1_UP…)] fn current`")
            },
            details: vec!["锚点改名或函数体失衡时，本检查必须 FAIL，不能降级成 N/A".to_string()],
        };
    };

    let mut hits = Vec::new();
    for (offset, line) in lines[start..=end].iter().enumerate() {
        for needle in NEEDLES {
            if line.contains(needle) {
                hits.push(format!(
                    "{SOURCE}:{}:{}",
                    start + offset + 1,
                    line.trim_end()
                ));
                break;
            }
        }
    }

    if hits.is_empty() {
        Outcome::Pass(format!(
            "{SOURCE}:{}–{} 的 TIM1 更新 ISR 无 defmt/await/锁/解包",
            start + 1,
            end + 1
        ))
    } else {
        Outcome::Fail {
            summary: "20 kHz ISR 体内出现禁用构造：".to_string(),
            details: hits,
        }
    }
}

/// 从 `#[task(binds = TIM1_UP…)]` 之后的 `fn current(` 起，按花括号配对截出函数体。
fn isr_body(lines: &[&str]) -> Option<(usize, usize)> {
    let anchor = lines
        .iter()
        .position(|line| line.contains("#[task(binds = TIM1_UP"))?;
    let start = anchor
        + lines[anchor..]
            .iter()
            .position(|l| l.contains("fn current("))?;

    let mut depth = 0i32;
    let mut opened = false;
    for (offset, line) in lines[start..].iter().enumerate() {
        for ch in crate::fs::code_only(line).chars() {
            match ch {
                '{' => {
                    depth += 1;
                    opened = true;
                }
                '}' => depth -= 1,
                _ => {}
            }
        }
        if opened && depth == 0 {
            return Some((start, start + offset));
        }
    }
    None
}

/// I7 —— 状态迁移只有一处：`MotorState` 只允许在 `fsm.rs`、其测试模块与 crate 根出现。
///
/// 判据是"命名"而不是"语义"：只要别处拿到 `MotorState`，就能写出第二条迁移路径。
/// 一条 grep 挡不住逻辑错误，但能挡住"在 CAN 任务里顺手改一下状态"这种最贵的退化。
fn check_fsm_single_owner() -> Outcome {
    const ALLOWED: [&str; 5] = [
        "software/contracts/src/joint/protocol_fsm.rs",
        "software/contracts/src/lib.rs",
        "software/algorithms/src/joint/service_fsm.rs",
        "software/algorithms/src/joint/service_fsm/tests.rs",
        "software/algorithms/src/lib.rs",
    ];
    const NEEDLE: &str = "MotorState";

    let mut files = Vec::new();
    for root in SCAN_ROOTS {
        if let Err(e) = collect_rs(Path::new(root), &mut files) {
            return Outcome::Fail {
                summary: format!("无法扫描 {root}"),
                details: vec![e.to_string()],
            };
        }
    }
    files.sort();

    let mut hits = Vec::new();
    let mut scanned = 0usize;
    for file in &files {
        let path = rel(file);
        if ALLOWED.contains(&path.as_str()) {
            continue;
        }
        scanned += 1;
        let bytes = match std::fs::read(file) {
            Ok(bytes) => bytes,
            Err(e) => {
                return Outcome::Fail {
                    summary: format!("无法读取 {}", rel(file)),
                    details: vec![e.to_string()],
                }
            }
        };
        for (idx, raw) in bytes.split(|b| *b == b'\n').enumerate() {
            let line = String::from_utf8_lossy(raw);
            let line = line.trim_end_matches('\r');
            if line.contains(NEEDLE) {
                hits.push(format!("{path}:{}:{}", idx + 1, line.trim_end()));
            }
        }
    }

    if hits.is_empty() {
        Outcome::Pass(format!(
            "{NEEDLE} 仅在 fsm.rs、其测试模块与 crate 根出现（扫描 {} 个文件）",
            scanned
        ))
    } else {
        Outcome::Fail {
            summary: format!("{NEEDLE} 出现在迁移矩阵之外："),
            details: hits,
        }
    }
}

fn llvm_nm() -> Result<PathBuf, String> {
    let host = host_triple()?;
    let sysroot = rustc_output(&["--print", "sysroot"])?;
    let bin = PathBuf::from(sysroot.trim())
        .join("lib")
        .join("rustlib")
        .join(host.trim())
        .join("bin");
    tool(&bin, "llvm-nm")
}

#[cfg(test)]
mod tests {
    //! 门禁的判据本身也要有反例：I4 的锚点或花括号配对写错时，
    //! 正确的代码会 PASS、错误的代码也会 PASS，这比没有检查更危险。

    use super::isr_body;

    /// 外层是真实的 `#[task]` 锚点，`monitor` 里的 `defmt` 必须落在区间之外。
    const SNIPPET: &[&str] = &[
        "    #[task(binds = TIM1_UP_TIM16, priority = 8, local = [current])]",
        "    fn current(cx: current::Context) {",
        "        let text = \"{ not a brace }\";",
        "        if cx.local.current.samples > 0 {",
        "            let _ = text;",
        "        }",
        "    }",
        "",
        "    #[task(priority = 1)]",
        "    async fn monitor(_cx: monitor::Context) {",
        "        defmt::info!(\"outside\");",
        "    }",
    ];

    #[test]
    fn isr_body_covers_only_the_tim1_task() {
        let (start, end) = isr_body(SNIPPET).expect("anchor must be found");
        assert_eq!(start, 1);
        assert_eq!(end, 6);
        assert!(SNIPPET[start..=end]
            .iter()
            .any(|l| l.contains("samples > 0")));
        assert!(!SNIPPET[start..=end].iter().any(|l| l.contains("monitor")));
    }

    #[test]
    fn isr_body_requires_the_binds_anchor() {
        let no_anchor = ["    fn current(cx: current::Context) {", "    }"];
        assert!(isr_body(&no_anchor).is_none());

        let unclosed = [
            "    #[task(binds = TIM1_UP_TIM16)]",
            "    fn current(cx: current::Context) {",
        ];
        assert!(isr_body(&unclosed).is_none());
    }

    #[test]
    fn isr_body_ignores_braces_in_comments() {
        let snippet = [
            "    #[task(binds = TIM1_UP_TIM16)]",
            "    fn current(_cx: current::Context) {",
            "        // 保持 } 配对（注释里的花括号不算）",
            "        let _ = 1;",
            "    }",
            "    #[task(priority = 1)]",
            "    async fn monitor(_cx: monitor::Context) {}",
        ];
        let (start, end) = isr_body(&snippet).expect("comment braces must not close the body");
        assert_eq!((start, end), (1, 4));
    }

    #[test]
    fn dep_rule_catches_unlisted_direct_and_reverse_transitive_deps() {
        use super::{evaluate_dep_rule, DEP_RULES};

        let bsp_rule = DEP_RULES
            .iter()
            .find(|r| r.pkg == "bsp")
            .expect("bsp rule present");
        let fast_rule = DEP_RULES
            .iter()
            .find(|r| r.pkg == "foc-fast-core")
            .expect("foc-fast-core rule present");

        let clean_direct = "bsp v0.1.0\ncontracts v0.1.0\ncortex-m v0.7.10\nembassy-stm32 v0.1.0\n";
        let clean_full = format!("{clean_direct}stm32-metapac v15.0.0\n");
        assert!(evaluate_dep_rule(bsp_rule, clean_direct, &clean_full).is_empty());

        let reverse_direct = format!("{clean_direct}algorithms v0.1.0\n");
        let reverse_full = format!("{clean_full}algorithms v0.1.0\nrtic v2.1.2\n");
        let hits = evaluate_dep_rule(bsp_rule, &reverse_direct, &reverse_full);
        assert_eq!(hits.len(), 3);

        // foc-fast-core 必须物理隔离 algorithms / defmt / bsp。
        let fast_clean = "foc-fast-core v0.1.0\ncontracts v0.1.0\n";
        assert!(evaluate_dep_rule(fast_rule, fast_clean, fast_clean).is_empty());
        let fast_bad =
            "foc-fast-core v0.1.0\ncontracts v0.1.0\nalgorithms v0.1.0\ndefmt v0.3.101\n";
        assert!(!evaluate_dep_rule(fast_rule, fast_bad, fast_bad).is_empty());
    }
}
