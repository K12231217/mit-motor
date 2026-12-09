//! Architecture invariants I1/I2/I3/I4/I7/I8/I9/I10.
//!
//! Any inability to execute a check (missing artifact, failed command) is FAIL, never N/A.

use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::time::SystemTime;

use crate::fs::{code_only, collect_rs, rel, FIRMWARE_SRC_ROOTS};
use crate::support::{fail, report, CheckResult};
use crate::{elf_path, llvm_tool};

const SCAN_ROOTS: [&str; 4] = [
    FIRMWARE_SRC_ROOTS[0],
    FIRMWARE_SRC_ROOTS[1],
    FIRMWARE_SRC_ROOTS[2],
    FIRMWARE_SRC_ROOTS[3],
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

struct DepRule {
    dir: &'static str,
    pkg: &'static str,
    allowed_direct: &'static [&'static str],
    banned_transitive: &'static [&'static str],
}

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

pub fn run() -> Result<(), String> {
    report(
        "arch_check",
        "I1/I2/I3/I4/I7/I8/I9/I10",
        &[
            ("I1", check_deps()),
            ("I2", check_unsafe()),
            ("I3", check_no_heap()),
            ("I4", check_isr_purity()),
            ("I7", check_fsm_single_owner()),
            ("I8", check_no_allow_attrs()),
            ("I9", check_no_static_mut_or_dyn()),
            ("I10", check_rt_silicon_guards()),
        ],
    )
}

fn collect_sorted(roots: &[&str]) -> Result<Vec<PathBuf>, (String, Vec<String>)> {
    let mut files = Vec::new();
    for root in roots {
        collect_rs(Path::new(root), &mut files)
            .map_err(|e| fail(format!("无法扫描 {root}"), vec![e.to_string()]))?;
    }
    files.sort();
    Ok(files)
}

fn scan(
    files: &[PathBuf],
    check: impl Fn(&str, usize, &str) -> Option<String>,
) -> Result<Vec<String>, (String, Vec<String>)> {
    let mut hits = Vec::new();
    for file in files {
        let bytes = std::fs::read(file)
            .map_err(|e| fail(format!("无法读取 {}", rel(file)), vec![e.to_string()]))?;
        let path = rel(file);
        for (idx, raw) in bytes.split(|b| *b == b'\n').enumerate() {
            let line = String::from_utf8_lossy(raw);
            if let Some(hit) = check(&path, idx + 1, line.trim_end_matches('\r')) {
                hits.push(hit);
            }
        }
    }
    Ok(hits)
}

fn done(hits: Vec<String>, pass: impl Into<String>, summary: impl Into<String>) -> CheckResult {
    if hits.is_empty() {
        Ok(pass.into())
    } else {
        Err(fail(summary, hits))
    }
}

fn stderr_lines(out: &Output) -> Vec<String> {
    let mut lines: Vec<String> = String::from_utf8_lossy(&out.stderr)
        .lines()
        .map(str::to_string)
        .collect();
    lines.push(format!("exit status: {}", out.status));
    lines
}

fn check_deps() -> CheckResult {
    let mut violations = Vec::new();
    for rule in &DEP_RULES {
        let direct = cargo_tree(rule.dir, rule.pkg, &["--depth", "1"])?;
        let full = cargo_tree(rule.dir, rule.pkg, &[])?;
        violations.extend(evaluate_dep_rule(rule, &direct, &full));
    }
    done(
        violations,
        "contracts 零依赖；foc-fast-core → {contracts}；algorithms → {contracts, foc-fast-core}；motor-safety → {contracts}；三个纯 crate 互不依赖；bsp → {contracts, cortex-m, embassy-stm32} 且无反向依赖",
        "分层依赖矩阵违反 I1：",
    )
}

fn cargo_tree(dir: &str, pkg: &str, extra: &[&str]) -> Result<String, (String, Vec<String>)> {
    let out = Command::new("cargo")
        .current_dir(dir)
        .args([
            "tree", "--locked", "-p", pkg, "--edges", "no-dev", "--prefix", "none",
        ])
        .args(extra)
        .output()
        .map_err(|e| (format!("cargo tree -p {pkg} 无法启动"), vec![e.to_string()]))?;
    if !out.status.success() {
        return Err((format!("cargo tree -p {pkg} 失败"), stderr_lines(&out)));
    }
    Ok(String::from_utf8_lossy(&out.stdout).into_owned())
}

fn evaluate_dep_rule(rule: &DepRule, direct_tree: &str, full_tree: &str) -> Vec<String> {
    let mut hits = Vec::new();
    for line in direct_tree.lines() {
        if let Some(name) = tree_pkg_name(line) {
            if name != rule.pkg && !rule.allowed_direct.contains(&name) {
                hits.push(format!("{} 未授权直接依赖：{line}", rule.pkg));
            }
        }
    }
    for line in full_tree.lines() {
        if let Some(name) = tree_pkg_name(line) {
            if rule.banned_transitive.contains(&name) {
                hits.push(format!("{} 传递树出现禁用包：{line}", rule.pkg));
            }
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

fn check_unsafe() -> CheckResult {
    let files = collect_sorted(&SCAN_ROOTS)?;
    let hits = scan(&files, |path, n, line| {
        (line.contains("unsafe") && !line.contains("unsafe_code"))
            .then(|| format!("{path}:{n}:{}", line.trim_end()))
    })?;
    done(
        hits,
        format!(
            "{} 中 unsafe 零命中（已豁免 lint 名 unsafe_code）",
            SCAN_ROOTS.join(", ")
        ),
        format!("以下位置出现 unsafe（扫描：{}）：", SCAN_ROOTS.join(", ")),
    )
}

/// I3: no heap symbols and the ELF must be newer than every source/manifest/memory.x input.
fn check_no_heap() -> CheckResult {
    let elf = elf_path().map_err(|e| fail("无法从 cargo metadata 推出 ELF 路径", vec![e]))?;
    if !elf.is_file() {
        return Err(fail(
            format!("release ELF 不存在：{}", elf.display()),
            vec!["先跑 `cargo xtask rel` 生成 ELF（本检查不自动构建）".to_string()],
        ));
    }
    let mtime = std::fs::metadata(&elf)
        .and_then(|m| m.modified())
        .map_err(|e| {
            fail(
                format!("无法读取 ELF 时间戳：{}", elf.display()),
                vec![e.to_string()],
            )
        })?;
    if let Some((newer, _)) = newest_input_after(mtime) {
        return Err(fail(
            format!("release ELF 过期：{newer} 晚于 ELF 构建时间"),
            vec![
                "源码或构建输入已变更，禁止拿旧 ELF 报 PASS；请先运行 `cargo xtask rel`"
                    .to_string(),
            ],
        ));
    }
    let nm = llvm_tool("llvm-nm").map_err(|e| fail("找不到 llvm-nm", vec![e]))?;
    let out = Command::new(&nm)
        .arg(&elf)
        .output()
        .map_err(|e| fail(format!("无法运行 {}", nm.display()), vec![e.to_string()]))?;
    if !out.status.success() {
        return Err(fail(
            format!("llvm-nm {} 失败", elf.display()),
            stderr_lines(&out),
        ));
    }
    let hits: Vec<String> = String::from_utf8_lossy(&out.stdout)
        .lines()
        .filter(|line| line.contains("__rust_alloc") || line.contains("__rg_alloc"))
        .map(str::to_string)
        .collect();
    done(
        hits,
        format!(
            "llvm-nm {}（新鲜）：无 __rust_alloc/__rg_alloc",
            elf.display()
        ),
        format!("{} 含分配器符号：", elf.display()),
    )
}

fn newest_input_after(elf_mtime: SystemTime) -> Option<(String, SystemTime)> {
    let mut files = Vec::new();
    for root in FIRMWARE_SRC_ROOTS {
        let _ = collect_rs(Path::new(root), &mut files);
    }
    files.extend(ELF_INPUT_FILES.map(PathBuf::from));
    newer_files(elf_mtime, &files)
}

fn newer_files(elf_mtime: SystemTime, inputs: &[PathBuf]) -> Option<(String, SystemTime)> {
    inputs
        .iter()
        .filter_map(|path| {
            let mtime = std::fs::metadata(path).and_then(|m| m.modified()).ok()?;
            (mtime > elf_mtime).then(|| (rel(path), mtime))
        })
        .max_by_key(|(_, t)| *t)
}

/// I4: the 20 kHz TIM1 ISR body has no defmt/await/lock/unwrap/expect.
fn check_isr_purity() -> CheckResult {
    const SOURCE: &str = "software/firmware/src/bin/main.rs";
    const NEEDLES: [&str; 5] = ["defmt", ".await", ".lock(", "unwrap(", "expect("];
    let text = std::fs::read_to_string(SOURCE)
        .map_err(|e| fail(format!("无法读取 {SOURCE}"), vec![e.to_string()]))?;
    let lines: Vec<&str> = text.lines().collect();
    let Some((start, end)) = isr_body(&lines) else {
        let anchored = lines
            .iter()
            .any(|line| line.contains("#[task(binds = TIM1_UP"));
        return Err(fail(
            if anchored {
                format!("{SOURCE}：TIM1 ISR 的花括号不配对，无法确定扫描区间")
            } else {
                format!("{SOURCE} 里找不到 `#[task(binds = TIM1_UP…)] fn current`")
            },
            vec!["锚点改名或函数体失衡时，本检查必须 FAIL，不能降级成 N/A".to_string()],
        ));
    };
    let hits = lines[start..=end]
        .iter()
        .enumerate()
        .filter(|(_, line)| NEEDLES.iter().any(|needle| line.contains(needle)))
        .map(|(offset, line)| format!("{SOURCE}:{}:{}", start + offset + 1, line.trim_end()))
        .collect();
    done(
        hits,
        format!(
            "{SOURCE}:{}–{} 的 TIM1 更新 ISR 无 defmt/await/锁/解包",
            start + 1,
            end + 1
        ),
        "20 kHz ISR 体内出现禁用构造：",
    )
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

/// I7: `MotorState` may only appear in the migration matrix.
fn check_fsm_single_owner() -> CheckResult {
    const ALLOWED: [&str; 5] = [
        "software/contracts/src/joint/protocol_fsm.rs",
        "software/contracts/src/lib.rs",
        "software/algorithms/src/joint/service_fsm.rs",
        "software/algorithms/src/joint/service_fsm/tests.rs",
        "software/algorithms/src/lib.rs",
    ];
    const NEEDLE: &str = "MotorState";
    let files: Vec<PathBuf> = collect_sorted(&SCAN_ROOTS)?
        .into_iter()
        .filter(|file| !ALLOWED.contains(&rel(file).as_str()))
        .collect();
    let scanned = files.len();
    let hits = scan(&files, |path, n, line| {
        line.contains(NEEDLE)
            .then(|| format!("{path}:{n}:{}", line.trim_end()))
    })?;
    done(
        hits,
        format!("{NEEDLE} 仅在 fsm.rs、其测试模块与 crate 根出现（扫描 {scanned} 个文件）"),
        format!("{NEEDLE} 出现在迁移矩阵之外："),
    )
}

fn check_no_allow_attrs() -> CheckResult {
    let files = collect_sorted(&FIRMWARE_SRC_ROOTS)?;
    let hits = scan(&files, |path, n, line| {
        line_has_allow_attr(line).then(|| format!("{path}:{n}:{line}"))
    })?;
    done(
        hits,
        format!("{} 个固件/算法源码文件零未授权 #[allow(...)]", files.len()),
        "出现未授权 #[allow(...)] / #![allow(...)]：",
    )
}

fn check_no_static_mut_or_dyn() -> CheckResult {
    let files = collect_sorted(&FIRMWARE_SRC_ROOTS)?;
    let hits = scan(&files, |path, n, line| {
        line_has_static_mut_or_dyn(line).map(|reason| format!("{path}:{n}: {reason}: {line}"))
    })?;
    done(
        hits,
        format!(
            "{} 个固件/算法源码文件零 `static mut`、零 `dyn`",
            files.len()
        ),
        "违反 MECH-01/02（禁止 static mut 与 dyn）：",
    )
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
    has_keyword_dyn(&code).then_some("dyn")
}

fn has_keyword_pair(code: &str, a: &str, b: &str) -> bool {
    let mut prev = "";
    for token in code
        .split(|c: char| !(c.is_ascii_alphanumeric() || c == '_'))
        .filter(|token| !token.is_empty())
    {
        if prev == a && token == b {
            return true;
        }
        prev = token;
    }
    false
}

fn has_keyword_dyn(code: &str) -> bool {
    let bytes = code.as_bytes();
    code.match_indices("dyn").any(|(idx, _)| {
        let prev_ok = idx == 0 || !is_ident_byte(bytes[idx - 1]);
        let next = idx + 3;
        prev_ok && bytes.get(next).is_some_and(u8::is_ascii_whitespace)
    })
}

fn is_ident_byte(b: u8) -> bool {
    b.is_ascii_alphanumeric() || b == b'_'
}

/// I10: LTO/CGU=1, FLASH_ACR.PRFTEN readback, init ordering, RCC clock-gate readback, settle delays.
fn check_rt_silicon_guards() -> CheckResult {
    let read = |path: &str| crate::support::read(Path::new(path));
    let hits = evaluate_rt_silicon_guards(
        &read("software/firmware/Cargo.toml")?,
        &read("software/bsp/src/motor/service_clock.rs")?,
        &read("software/firmware/src/bin/main.rs")?,
        &read("software/bsp/src/motor/bus_adc.rs")?,
        &read("software/bsp/src/motor/bus_comp.rs")?,
        &read("software/bsp/src/motor/bus_encoder.rs")?,
        &read("software/bsp/src/motor/bus_pwm.rs")?,
    );
    done(
        hits,
        "release LTO/CGU=1 · FLASH_ACR.PRFTEN · init_ccmram 顺序 · RCC 时钟门回读 · 硅片建立延时下限全过",
        "实时性能或硅片时序防回归约束被破坏：",
    )
}

fn strip_comments_source(src: &str) -> String {
    src.lines().map(code_only).collect::<Vec<_>>().join("\n")
}

/// Extract pure integer cycle literals from `cortex_m::asm::delay(<expr>)`.
fn extract_literal_delays(code: &str) -> Vec<u32> {
    let mut out = Vec::new();
    let needle = "cortex_m::asm::delay(";
    let mut rest = code;
    while let Some(idx) = rest.find(needle) {
        rest = &rest[idx + needle.len()..];
        let Some(end) = rest.find(')') else { break };
        if let Ok(n) = rest[..end].trim().replace('_', "").parse::<u32>() {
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

    let clock_code = strip_comments_source(service_clock);
    if !["set_prften(true)", "dsb()", "isb()", ".prften()"]
        .iter()
        .all(|n| clock_code.contains(n))
    {
        hits.push("software/bsp/src/motor/service_clock.rs: 必须设置 `set_prften(true)` + `dsb`/`isb` 并在 `verify()` 回读 `.prften()`".to_string());
    }

    let main_code = strip_comments_source(main_rs);
    let init_slice = main_code.split("fn init(").nth(1).unwrap_or("");
    let pos = |needle: &str| init_slice.find(needle);
    let ordered = |seq: &[Option<usize>]| seq.windows(2).all(|w| w[0] < w[1]);
    if !ordered(&[
        pos("emergency_moe_off()"),
        pos("init_ccmram()"),
        pos("take_sample_init()").or(pos("FastLoop::new(")),
        pos("FastLoop::new("),
        pos("enable_update_irq()"),
    ]) {
        hits.push("software/firmware/src/bin/main.rs: `init()` 必须保证 `emergency_moe_off() < init_ccmram() < {take_sample_init, FastLoop::new, enable_update_irq}`".to_string());
    }
    if !ordered(&[
        pos("embassy_stm32::init("),
        pos("enable_flash_prefetch()"),
        pos("service_clock::verify()"),
    ]) {
        hits.push("software/firmware/src/bin/main.rs: `init()` 必须保证 `embassy_stm32::init < enable_flash_prefetch < service_clock::verify`".to_string());
    }

    let comp_code = strip_comments_source(bus_comp);
    let adc_code = strip_comments_source(bus_adc);
    if !comp_code.contains("ahb2enr().read()") {
        hits.push("software/bsp/src/motor/bus_comp.rs: 开启 DAC4EN 后缺少 RM0440 §7.2.17 `RCC.ahb2enr().read()` 回读".to_string());
    }
    if !adc_code.contains("ahb2enr().read()") {
        hits.push("software/bsp/src/motor/bus_adc.rs: 开启 ADC12EN/ADC345EN 后缺少 RM0440 §7.2.17 `RCC.ahb2enr().read()` 回读".to_string());
    }

    let adc_cfg = adc_code.split("fn configure_adc(").nth(1).unwrap_or("");
    let adc_delays = extract_literal_delays(adc_cfg);
    if adc_delays.first().copied().unwrap_or(0) < 3_400 {
        hits.push(format!("software/bsp/src/motor/bus_adc.rs: `configure_adc` ADVREGEN 建立延时 {:?} < 3,400 cyc（DS12288 20 µs 下限）", adc_delays.first()));
    }
    if adc_delays.get(1).copied().unwrap_or(0) < 170 {
        hits.push(format!(
            "software/bsp/src/motor/bus_adc.rs: `configure_adc` ADCAL->ADEN 延时 {:?} < 170 cyc",
            adc_delays.get(1)
        ));
    }

    let comp_init = comp_code.split("fn init_ovp(").nth(1).unwrap_or("");
    let comp_delays: Vec<u32> = extract_literal_delays(comp_init)
        .into_iter()
        .filter(|&d| d > 32)
        .collect();
    if comp_delays.first().copied().unwrap_or(0) < 2_040 {
        hits.push(format!("software/bsp/src/motor/bus_comp.rs: DAC4 唤醒延时 {:?} < 2,040 cyc（DS12288 12 µs max）", comp_delays.first()));
    }
    if comp_delays.get(1).copied().unwrap_or(0) < 850 {
        hits.push(format!(
            "software/bsp/src/motor/bus_comp.rs: COMP6 启动延时 {:?} < 850 cyc（DS12288 5 µs max）",
            comp_delays.get(1)
        ));
    }

    let enc_delays = extract_literal_delays(&strip_comments_source(bus_enc));
    if enc_delays.is_empty() || enc_delays.iter().any(|&d| d < 34) {
        hits.push(format!("software/bsp/src/motor/bus_encoder.rs: MT6701 CS 建立/保持延时 {enc_delays:?} 低于 34 cyc（200 ns 下限）"));
    }

    let pwm_code = strip_comments_source(bus_pwm);
    let pwm_en = pwm_code.split("pub fn enable(").nth(1).unwrap_or("");
    if !(pwm_en.contains("cortex_m::asm::delay(SYS_CLK_HZ / 500)")
        || pwm_en.contains("cortex_m::asm::delay(SYS_CLK_HZ / 1_000)"))
    {
        hits.push("software/bsp/src/motor/bus_pwm.rs: `Pwm::enable` 缺少 `>= 1 ms` (`SYS_CLK_HZ / 500` 或 `/ 1_000`) 的 nSLEEP 建立延时".to_string());
    }
    hits
}

#[cfg(test)]
mod tests {
    use std::time::{Duration, SystemTime};

    use super::{
        evaluate_dep_rule, evaluate_rt_silicon_guards, isr_body, line_has_allow_attr,
        line_has_static_mut_or_dyn, newer_files, DEP_RULES,
    };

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
        assert_eq!((start, end), (1, 6));
        assert!(SNIPPET[start..=end]
            .iter()
            .any(|l| l.contains("samples > 0")));
        assert!(!SNIPPET[start..=end].iter().any(|l| l.contains("monitor")));
        assert!(isr_body(&["    fn current(cx: current::Context) {", "    }"]).is_none());
        assert!(isr_body(&[
            "    #[task(binds = TIM1_UP_TIM16)]",
            "    fn current(cx: current::Context) {"
        ])
        .is_none());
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
        assert_eq!(isr_body(&snippet), Some((1, 4)));
    }

    #[test]
    fn dep_rule_catches_unlisted_direct_and_reverse_transitive_deps() {
        let bsp_rule = DEP_RULES.iter().find(|r| r.pkg == "bsp").expect("bsp rule");
        let fast_rule = DEP_RULES
            .iter()
            .find(|r| r.pkg == "foc-fast-core")
            .expect("fast rule");
        let clean_direct = "bsp v0.1.0\ncontracts v0.1.0\ncortex-m v0.7.10\nembassy-stm32 v0.1.0\n";
        let clean_full = format!("{clean_direct}stm32-metapac v15.0.0\n");
        assert!(evaluate_dep_rule(bsp_rule, clean_direct, &clean_full).is_empty());

        let reverse_direct = format!("{clean_direct}algorithms v0.1.0\n");
        let reverse_full = format!("{clean_full}algorithms v0.1.0\nrtic v2.1.2\n");
        assert_eq!(
            evaluate_dep_rule(bsp_rule, &reverse_direct, &reverse_full).len(),
            3
        );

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
        let now = SystemTime::now();
        assert!(newer_files(now - Duration::from_secs(60), std::slice::from_ref(&src)).is_some());
        assert!(newer_files(now + Duration::from_secs(60), std::slice::from_ref(&src)).is_none());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn rt_silicon_guards_pass_valid_config_and_catch_every_regression() {
        let cargo = "[profile.release]\ndebug = 2\nlto = \"thin\"\ncodegen-units = 1\n";
        let clock = "pub fn enable_flash_prefetch(){ FLASH.acr().modify(|w| w.set_prften(true)); dsb(); isb(); }\npub fn verify() -> bool { FLASH.acr().read().prften() }\n";
        let main_rs = "fn init() { emergency_moe_off(); service_ccm::init_ccmram(); embassy_stm32::init(c); service_clock::enable_flash_prefetch(); service_clock::verify(); adc.take_sample_init(); FastLoop::new(); pwm.enable_update_irq(); }\n";
        let adc = "RCC.ahb2enr().modify(|w| w.set_adc12en(true)); let _ = RCC.ahb2enr().read();\nfn configure_adc() { cortex_m::asm::delay(6_800); cortex_m::asm::delay(340); }\n";
        let comp = "fn init_ovp() { RCC.ahb2enr().modify(|w| w.0 |= 1); let _ = RCC.ahb2enr().read(); cortex_m::asm::delay(16); cortex_m::asm::delay(6_800); cortex_m::asm::delay(2_000); }\n";
        let enc = "cortex_m::asm::delay(60); cortex_m::asm::delay(60);\n";
        let pwm = "pub fn enable() { cortex_m::asm::delay(SYS_CLK_HZ / 500); }\n";
        assert!(evaluate_rt_silicon_guards(cargo, clock, main_rs, adc, comp, enc, pwm).is_empty());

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
