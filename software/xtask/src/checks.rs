//! 架构不变量检查（docs/software-architecture.md §9）。
//!
//! I1 / I2 / I3 / I4 / I7 / I8 / I9 全部在本进程内实现，不经过 shell：检查没法执行时
//! （命令失败、产物缺失或过期）一律 FAIL，不降级成 N/A —— N/A 不是通过。

use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::SystemTime;

use crate::fs::{code_only, collect_rs, rel};
use crate::{elf_path, host_triple, rustc_output, tool};

const SCAN_ROOTS: [&str; 4] = [
    "software/contracts/src",
    "software/foc-fast-core/src",
    "software/algorithms/src",
    "software/motor-safety/src",
];

const ALL_FIRMWARE_SRC_ROOTS: [&str; 6] = [
    "software/contracts/src",
    "software/foc-fast-core/src",
    "software/algorithms/src",
    "software/motor-safety/src",
    "software/bsp/src",
    "software/firmware/src",
];

const ELF_INPUT_FILES: [&str; 7] = [
    "software/contracts/Cargo.toml",
    "software/foc-fast-core/Cargo.toml",
    "software/algorithms/Cargo.toml",
    "software/motor-safety/Cargo.toml",
    "software/bsp/Cargo.toml",
    "software/firmware/Cargo.toml",
    "software/firmware/memory.x",
];

/// 单层依赖契约：直接依赖走白名单（防止悄悄挂新 crate），全传递树走黑名单（防止跨层反向穿透）。
struct DepRule {
    dir: &'static str,
    pkg: &'static str,
    allowed_direct: &'static [&'static str],
    banned_transitive: &'static [&'static str],
}

/// I1 分层依赖矩阵（星形拓扑）：`contracts` 在中心，
/// `foc-fast-core` / `algorithms` / `motor-safety` 三个纯 crate 互不依赖，`contracts ← bsp`。
const DEP_RULES: [DepRule; 5] = [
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
            "motor-safety",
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
            "motor-safety",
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
        dir: ".",
        pkg: "motor-safety",
        allowed_direct: &["contracts"],
        banned_transitive: &[
            "foc-fast-core",
            "algorithms",
            "bsp",
            "firmware",
            "mit-motor",
            "stm32",
            "stm32-metapac",
            "cortex-m",
            "embassy",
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
            "motor-safety",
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
        Report {
            id: "I8",
            outcome: check_no_allow_attrs(),
        },
        Report {
            id: "I9",
            outcome: check_no_static_mut_or_dyn(),
        },
        Report {
            id: "I10",
            outcome: check_rt_silicon_guards(),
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
        Err(String::new())
    } else {
        println!("arch_check: PASS —— I1/I2/I3/I4/I7/I8/I9/I10 全部通过");
        Ok(())
    }
}

/// I1 —— 分层依赖矩阵。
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
            "contracts 零依赖；foc-fast-core → {contracts}；algorithms → {contracts, foc-fast-core}；motor-safety → {contracts}；三个纯 crate 互不依赖；bsp → {contracts, cortex-m, embassy-stm32} 且无反向依赖"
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

/// I3 —— 无堆 + ELF 新鲜度校验：链接产物必须不旧于任何源码/清单/memory.x，且无分配器符号。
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

    let elf_mtime = match std::fs::metadata(&elf).and_then(|m| m.modified()) {
        Ok(t) => t,
        Err(e) => {
            return Outcome::Fail {
                summary: format!("无法读取 ELF 时间戳：{}", elf.display()),
                details: vec![e.to_string()],
            }
        }
    };
    if let Some((newer_path, _)) = newest_input_after(elf_mtime) {
        return Outcome::Fail {
            summary: format!("release ELF 过期：{} 晚于 ELF 构建时间", newer_path),
            details: vec![
                "源码或构建输入已变更，禁止拿旧 ELF 报 PASS；请先运行 `cargo xtask rel`"
                    .to_string(),
            ],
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
            "llvm-nm {}（新鲜）：无 __rust_alloc/__rg_alloc",
            elf.display()
        ))
    } else {
        Outcome::Fail {
            summary: format!("{} 含分配器符号：", elf.display()),
            details: hits,
        }
    }
}

fn newest_input_after(elf_mtime: SystemTime) -> Option<(String, SystemTime)> {
    let mut files = Vec::new();
    for root in ALL_FIRMWARE_SRC_ROOTS {
        let _ = collect_rs(Path::new(root), &mut files);
    }
    for extra in ELF_INPUT_FILES {
        files.push(PathBuf::from(extra));
    }
    find_newer_file(elf_mtime, &files)
}

fn find_newer_file(elf_mtime: SystemTime, inputs: &[PathBuf]) -> Option<(String, SystemTime)> {
    let mut newest: Option<(String, SystemTime)> = None;
    for path in inputs {
        let Ok(mtime) = std::fs::metadata(path).and_then(|m| m.modified()) else {
            continue;
        };
        if mtime > elf_mtime && newest.as_ref().is_none_or(|(_, t)| mtime > *t) {
            newest = Some((rel(path), mtime));
        }
    }
    newest
}

/// I4 —— 20 kHz 任务只由硬件事件驱动：ISR 函数体内无 `defmt`/`await`/锁/解包。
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
        for ch in code_only(line).chars() {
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

/// I8 —— 禁止未授权 `#[allow(...)]` / `#![allow(...)]`（防止绕过 clippy/panic 门禁）。
fn check_no_allow_attrs() -> Outcome {
    let mut files = Vec::new();
    for root in ALL_FIRMWARE_SRC_ROOTS {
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
        let src = match std::fs::read_to_string(file) {
            Ok(s) => s,
            Err(e) => {
                return Outcome::Fail {
                    summary: format!("无法读取 {}", rel(file)),
                    details: vec![e.to_string()],
                }
            }
        };
        let path = rel(file);
        for (idx, line) in src.lines().enumerate() {
            if line_has_allow_attr(line) {
                hits.push(format!("{path}:{}:{}", idx + 1, line.trim()));
            }
        }
    }

    if hits.is_empty() {
        Outcome::Pass(format!(
            "{} 个固件/算法源码文件零未授权 #[allow(...)]",
            files.len()
        ))
    } else {
        Outcome::Fail {
            summary: "出现未授权 #[allow(...)] / #![allow(...)]：".to_string(),
            details: hits,
        }
    }
}

/// I9 —— MECH-01/02 静态禁止 `static mut` 与 `dyn `（零全局可变静态与动态分发）。
fn check_no_static_mut_or_dyn() -> Outcome {
    let mut files = Vec::new();
    for root in ALL_FIRMWARE_SRC_ROOTS {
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
        let src = match std::fs::read_to_string(file) {
            Ok(s) => s,
            Err(e) => {
                return Outcome::Fail {
                    summary: format!("无法读取 {}", rel(file)),
                    details: vec![e.to_string()],
                }
            }
        };
        let path = rel(file);
        for (idx, line) in src.lines().enumerate() {
            if let Some(reason) = line_has_static_mut_or_dyn(line) {
                hits.push(format!("{path}:{}: {reason}: {}", idx + 1, line.trim()));
            }
        }
    }

    if hits.is_empty() {
        Outcome::Pass(format!(
            "{} 个固件/算法源码文件零 `static mut`、零 `dyn`",
            files.len()
        ))
    } else {
        Outcome::Fail {
            summary: "违反 MECH-01/02（禁止 static mut 与 dyn）：".to_string(),
            details: hits,
        }
    }
}

fn line_has_allow_attr(line: &str) -> bool {
    let code = code_only(line);
    code.contains("#[allow(") || code.contains("#![allow(")
}

fn line_has_static_mut_or_dyn(line: &str) -> Option<&'static str> {
    let code = code_only(line);
    if has_keyword_pair(&code, "static", "mut") {
        return Some("static mut");
    }
    if has_keyword_dyn(&code) {
        return Some("dyn");
    }
    None
}

fn has_keyword_pair(code: &str, a: &str, b: &str) -> bool {
    let tokens: Vec<&str> = code
        .split(|c: char| !(c.is_ascii_alphanumeric() || c == '_'))
        .filter(|t| !t.is_empty())
        .collect();
    tokens.windows(2).any(|w| w[0] == a && w[1] == b)
}

fn has_keyword_dyn(code: &str) -> bool {
    let bytes = code.as_bytes();
    for (idx, _) in code.match_indices("dyn") {
        let prev_ok = idx == 0 || !is_ident_byte(bytes[idx - 1]);
        let next_pos = idx + 3;
        let next_is_ws = next_pos < bytes.len() && bytes[next_pos].is_ascii_whitespace();
        if prev_ok && next_is_ws {
            return true;
        }
    }
    false
}

fn is_ident_byte(b: u8) -> bool {
    b.is_ascii_alphanumeric() || b == b'_'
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

/// I10 —— 实时性能与硅片时序防回归锁（PR #10–#13 实证固化）。
///
/// 锁死：1) firmware release thin/fat LTO + single CGU；2) `FLASH_ACR.PRFTEN=1` 与 `verify()` 回读；
/// 3) `init_ccmram()` 严格早于一切 `.ccmram` 调用与 `enable_update_irq()`；
/// 4) RM0440 §7.2.17 `RCC.ahb2enr()` 时钟门回读；5) `PRFTEN=1` 下的硬件建立延时下限。
fn check_rt_silicon_guards() -> Outcome {
    let read = |path: &str| -> Result<String, Outcome> {
        std::fs::read_to_string(path).map_err(|e| Outcome::Fail {
            summary: format!("无法读取 {path}"),
            details: vec![e.to_string()],
        })
    };

    let cargo = match read("software/firmware/Cargo.toml") {
        Ok(s) => s,
        Err(o) => return o,
    };
    let clock = match read("software/bsp/src/motor/service_clock.rs") {
        Ok(s) => s,
        Err(o) => return o,
    };
    let main_rs = match read("software/firmware/src/bin/main.rs") {
        Ok(s) => s,
        Err(o) => return o,
    };
    let bus_adc = match read("software/bsp/src/motor/bus_adc.rs") {
        Ok(s) => s,
        Err(o) => return o,
    };
    let bus_comp = match read("software/bsp/src/motor/bus_comp.rs") {
        Ok(s) => s,
        Err(o) => return o,
    };
    let bus_enc = match read("software/bsp/src/motor/bus_encoder.rs") {
        Ok(s) => s,
        Err(o) => return o,
    };
    let bus_pwm = match read("software/bsp/src/motor/bus_pwm.rs") {
        Ok(s) => s,
        Err(o) => return o,
    };

    let hits = evaluate_rt_silicon_guards(
        &cargo, &clock, &main_rs, &bus_adc, &bus_comp, &bus_enc, &bus_pwm,
    );
    if hits.is_empty() {
        Outcome::Pass(
            "release LTO/CGU=1 · FLASH_ACR.PRFTEN · init_ccmram 顺序 · RCC 时钟门回读 · 硅片建立延时下限全过"
                .to_string(),
        )
    } else {
        Outcome::Fail {
            summary: "实时性能或硅片时序防回归约束被破坏：".to_string(),
            details: hits,
        }
    }
}

fn strip_comments_source(src: &str) -> String {
    src.lines().map(code_only).collect::<Vec<_>>().join("\n")
}

/// 从 `cortex_m::asm::delay(<expr>)` 提取纯整数周期字面量（允许 `_` 分隔）。
fn extract_literal_delays(code: &str) -> Vec<u32> {
    let mut out = Vec::new();
    let needle = "cortex_m::asm::delay(";
    let mut rest = code;
    while let Some(idx) = rest.find(needle) {
        rest = &rest[idx + needle.len()..];
        let Some(end) = rest.find(')') else {
            break;
        };
        let arg = rest[..end].trim().replace('_', "");
        if let Ok(n) = arg.parse::<u32>() {
            out.push(n);
        }
        rest = &rest[end + 1..];
    }
    out
}

fn evaluate_rt_silicon_guards(
    cargo_toml: &str,
    service_clock: &str,
    main_rs: &str,
    bus_adc: &str,
    bus_comp: &str,
    bus_enc: &str,
    bus_pwm: &str,
) -> Vec<String> {
    let mut hits = Vec::new();

    // 1. firmware release profile: thin/fat LTO + codegen-units = 1
    let rel_section = cargo_toml.split("[profile.release]").nth(1).unwrap_or("");
    let rel_code: String = rel_section
        .lines()
        .map(|l| l.split('#').next().unwrap_or(""))
        .collect::<Vec<_>>()
        .join("\n");
    if !(rel_code.contains("lto = \"thin\"") || rel_code.contains("lto = \"fat\"")) {
        hits.push(
            "software/firmware/Cargo.toml: `[profile.release]` 缺少 `lto = \"thin\"`（或 `fat`）"
                .to_string(),
        );
    }
    if !rel_code.contains("codegen-units = 1") {
        hits.push(
            "software/firmware/Cargo.toml: `[profile.release]` 缺少 `codegen-units = 1`"
                .to_string(),
        );
    }

    // 2. FLASH_ACR.PRFTEN = 1 + dsb/isb + verify() readback
    let clock_code = strip_comments_source(service_clock);
    if !clock_code.contains("set_prften(true)")
        || !clock_code.contains("dsb()")
        || !clock_code.contains("isb()")
        || !clock_code.contains(".prften()")
    {
        hits.push(
            "software/bsp/src/motor/service_clock.rs: 必须设置 `set_prften(true)` + `dsb`/`isb` 并在 `verify()` 回读 `.prften()`"
                .to_string(),
        );
    }

    // 3. main::init() 关键启动顺序：emergency_moe_off < init_ccmram < {take_sample_init, FastLoop::new, enable_update_irq}
    //    以及 embassy_stm32::init < enable_flash_prefetch < service_clock::verify
    let main_code = strip_comments_source(main_rs);
    let init_slice = main_code.split("fn init(").nth(1).unwrap_or("");
    let pos = |needle: &str| init_slice.find(needle);
    match (
        pos("emergency_moe_off()"),
        pos("init_ccmram()"),
        pos("take_sample_init()"),
        pos("FastLoop::new("),
        pos("enable_update_irq()"),
    ) {
        (Some(moe), Some(ccm), Some(adc_init), Some(fl), Some(irq))
            if moe < ccm && ccm < adc_init && ccm < fl && ccm < irq => {}
        _ => hits.push(
            "software/firmware/src/bin/main.rs: `init()` 必须保证 `emergency_moe_off() < init_ccmram() < {take_sample_init, FastLoop::new, enable_update_irq}`"
                .to_string(),
        ),
    }
    match (
        pos("embassy_stm32::init("),
        pos("enable_flash_prefetch()"),
        pos("service_clock::verify()"),
    ) {
        (Some(emb), Some(prf), Some(ver)) if emb < prf && prf < ver => {}
        _ => hits.push(
            "software/firmware/src/bin/main.rs: `init()` 必须保证 `embassy_stm32::init < enable_flash_prefetch < service_clock::verify`"
                .to_string(),
        ),
    }

    // 4. RM0440 §7.2.17：AHB2 外设时钟门使能后必须哑回读 RCC.ahb2enr()
    let comp_code = strip_comments_source(bus_comp);
    if !comp_code.contains("ahb2enr().read()") {
        hits.push(
            "software/bsp/src/motor/bus_comp.rs: 开启 DAC4EN 后缺少 RM0440 §7.2.17 `RCC.ahb2enr().read()` 回读"
                .to_string(),
        );
    }
    let adc_code = strip_comments_source(bus_adc);
    if !adc_code.contains("ahb2enr().read()") {
        hits.push(
            "software/bsp/src/motor/bus_adc.rs: 开启 ADC12EN/ADC345EN 后缺少 RM0440 §7.2.17 `RCC.ahb2enr().read()` 回读"
                .to_string(),
        );
    }

    // 5. PRFTEN=1 @ 170 MHz 下的硬件建立延时下限（防退回依赖 4-WS 慢 Flash 的欠裕量常数）
    // 5a. bus_adc::configure_adc: ADVREGEN >= 3_400 cyc (20 us), ADCAL->ADEN >= 170 cyc (1 us)
    let adc_cfg = adc_code.split("fn configure_adc(").nth(1).unwrap_or("");
    let adc_delays = extract_literal_delays(adc_cfg);
    if adc_delays.first().copied().unwrap_or(0) < 3_400 {
        hits.push(format!(
            "software/bsp/src/motor/bus_adc.rs: `configure_adc` ADVREGEN 建立延时 {:?} < 3,400 cyc（DS12288 20 µs 下限）",
            adc_delays.first()
        ));
    }
    if adc_delays.get(1).copied().unwrap_or(0) < 170 {
        hits.push(format!(
            "software/bsp/src/motor/bus_adc.rs: `configure_adc` ADCAL->ADEN 延时 {:?} < 170 cyc",
            adc_delays.get(1)
        ));
    }

    // 5b. bus_comp::init_ovp: DAC4 wakeup >= 2_040 cyc (12 us), COMP6 start >= 850 cyc (5 us)
    let comp_init = comp_code.split("fn init_ovp(").nth(1).unwrap_or("");
    let comp_delays: Vec<u32> = extract_literal_delays(comp_init)
        .into_iter()
        .filter(|&d| d > 32)
        .collect();
    if comp_delays.first().copied().unwrap_or(0) < 2_040 {
        hits.push(format!(
            "software/bsp/src/motor/bus_comp.rs: DAC4 唤醒延时 {:?} < 2,040 cyc（DS12288 12 µs max）",
            comp_delays.first()
        ));
    }
    if comp_delays.get(1).copied().unwrap_or(0) < 850 {
        hits.push(format!(
            "software/bsp/src/motor/bus_comp.rs: COMP6 启动延时 {:?} < 850 cyc（DS12288 5 µs max）",
            comp_delays.get(1)
        ));
    }

    // 5c. bus_encoder: CS setup/hold >= 34 cyc (200 ns = 2x MT6701 100 ns min)
    let enc_code = strip_comments_source(bus_enc);
    let enc_delays = extract_literal_delays(&enc_code);
    if enc_delays.is_empty() || enc_delays.iter().any(|&d| d < 34) {
        hits.push(format!(
            "software/bsp/src/motor/bus_encoder.rs: MT6701 CS 建立/保持延时 {enc_delays:?} 低于 34 cyc（200 ns 下限）"
        ));
    }

    // 5d. bus_pwm::enable: nSLEEP settle delay present and not shrunken below 1 ms
    let pwm_code = strip_comments_source(bus_pwm);
    let pwm_en = pwm_code.split("pub fn enable(").nth(1).unwrap_or("");
    if !(pwm_en.contains("cortex_m::asm::delay(SYS_CLK_HZ / 500)")
        || pwm_en.contains("cortex_m::asm::delay(SYS_CLK_HZ / 1_000)"))
    {
        hits.push(
            "software/bsp/src/motor/bus_pwm.rs: `Pwm::enable` 缺少 `>= 1 ms` (`SYS_CLK_HZ / 500` 或 `/ 1_000`) 的 nSLEEP 建立延时"
                .to_string(),
        );
    }

    hits
}

#[cfg(test)]
mod tests {
    use std::time::{Duration, SystemTime};

    use super::{find_newer_file, isr_body, line_has_allow_attr, line_has_static_mut_or_dyn};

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

        let fast_clean = "foc-fast-core v0.1.0\ncontracts v0.1.0\n";
        assert!(evaluate_dep_rule(fast_rule, fast_clean, fast_clean).is_empty());
        let fast_bad =
            "foc-fast-core v0.1.0\ncontracts v0.1.0\nalgorithms v0.1.0\ndefmt v0.3.101\n";
        assert!(!evaluate_dep_rule(fast_rule, fast_bad, fast_bad).is_empty());
    }

    #[test]
    fn allow_and_static_mut_dyn_scanners_catch_code_and_ignore_comments() {
        assert!(line_has_allow_attr("#[allow(clippy::indexing_slicing)]"));
        assert!(line_has_allow_attr("  #![allow(dead_code)]"));
        assert!(!line_has_allow_attr("// #[allow(clippy::unwrap_used)]"));

        assert_eq!(
            line_has_static_mut_or_dyn("static mut STATE: u32 = 0;"),
            Some("static mut")
        );
        assert_eq!(
            line_has_static_mut_or_dyn("fn run(d: &dyn Motor) {}"),
            Some("dyn")
        );
        assert_eq!(line_has_static_mut_or_dyn("let dynamic_gain = 1.0;"), None);
        assert_eq!(
            line_has_static_mut_or_dyn("// static mut & dyn Trait"),
            None
        );
    }

    #[test]
    fn elf_freshness_catches_newer_source_file() {
        let dir = std::env::temp_dir().join(format!("mit-motor-fresh-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("temp dir");
        let src = dir.join("edited.rs");
        std::fs::write(&src, "pub fn f() {}\n").expect("write");

        let stale_elf = SystemTime::now() - Duration::from_secs(60);
        assert!(find_newer_file(stale_elf, std::slice::from_ref(&src)).is_some());

        let fresh_elf = SystemTime::now() + Duration::from_secs(60);
        assert!(find_newer_file(fresh_elf, std::slice::from_ref(&src)).is_none());

        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn rt_silicon_guards_pass_valid_config_and_catch_every_regression() {
        use super::evaluate_rt_silicon_guards;

        let cargo = "[profile.release]\ndebug = 2\nlto = \"thin\"\ncodegen-units = 1\n";
        let clock = "pub fn enable_flash_prefetch(){ FLASH.acr().modify(|w| w.set_prften(true)); dsb(); isb(); }\npub fn verify() -> bool { FLASH.acr().read().prften() }\n";
        let main_rs = "fn init() { emergency_moe_off(); service_ccm::init_ccmram(); embassy_stm32::init(c); service_clock::enable_flash_prefetch(); service_clock::verify(); adc.take_sample_init(); FastLoop::new(); pwm.enable_update_irq(); }\n";
        let adc = "RCC.ahb2enr().modify(|w| w.set_adc12en(true)); let _ = RCC.ahb2enr().read();\nfn configure_adc() { cortex_m::asm::delay(6_800); cortex_m::asm::delay(340); }\n";
        let comp = "fn init_ovp() { RCC.ahb2enr().modify(|w| w.0 |= 1); let _ = RCC.ahb2enr().read(); cortex_m::asm::delay(16); cortex_m::asm::delay(6_800); cortex_m::asm::delay(2_000); }\n";
        let enc = "cortex_m::asm::delay(60); cortex_m::asm::delay(60);\n";
        let pwm = "pub fn enable() { cortex_m::asm::delay(SYS_CLK_HZ / 500); }\n";

        assert!(evaluate_rt_silicon_guards(cargo, clock, main_rs, adc, comp, enc, pwm).is_empty());

        // Regression: drop LTO, drop PRFTEN, drop RCC readback, shrink ADVREGEN/DAC4/CS delays, swap init_ccmram.
        let bad_cargo = "[profile.release]\ndebug = 2\n";
        let bad_clock = "pub fn verify() -> bool { true }\n";
        let bad_main = "fn init() { emergency_moe_off(); adc.take_sample_init(); service_ccm::init_ccmram(); embassy_stm32::init(c); service_clock::verify(); service_clock::enable_flash_prefetch(); FastLoop::new(); pwm.enable_update_irq(); }\n";
        let bad_adc =
            "fn configure_adc() { cortex_m::asm::delay(1_700); cortex_m::asm::delay(100); }\n";
        let bad_comp =
            "fn init_ovp() { cortex_m::asm::delay(2_000); cortex_m::asm::delay(500); }\n";
        let bad_enc = "cortex_m::asm::delay(20);\n";
        let bad_pwm = "pub fn enable() {}\n";

        let hits = evaluate_rt_silicon_guards(
            bad_cargo, bad_clock, bad_main, bad_adc, bad_comp, bad_enc, bad_pwm,
        );
        assert!(
            hits.len() >= 10,
            "expected >=10 regression hits, got: {hits:?}"
        );
    }
}
