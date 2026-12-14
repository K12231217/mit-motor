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

fn unquote(s: &str) -> &str {
    s.trim().trim_matches(|c| c == '"' || c == '\'')
}

/// Split a dotted TOML key path on `.` outside quotes and normalize each segment.
fn split_key_path(raw: &str) -> Option<Vec<String>> {
    let mut segments = Vec::new();
    let mut current = String::new();
    let mut quote: Option<char> = None;
    let mut escaped = false;
    for ch in raw.chars() {
        if let Some(q) = quote {
            current.push(ch);
            if escaped {
                escaped = false;
            } else if ch == '\\' {
                escaped = true;
            } else if ch == q {
                quote = None;
            }
            continue;
        }
        match ch {
            '"' | '\'' => {
                quote = Some(ch);
                current.push(ch);
            }
            '.' => {
                segments.push(unquote(&current).to_string());
                current.clear();
            }
            _ => current.push(ch),
        }
    }
    if quote.is_some() {
        return None;
    }
    segments.push(unquote(&current).to_string());
    Some(segments)
}

const COLD_PACKAGES: [&str; 3] = ["embassy-stm32", "algorithms", "defmt-rtt"];

/// Strip a TOML comment: `#` starts one only outside quoted strings.
fn strip_comment(line: &str) -> &str {
    let mut quote: Option<char> = None;
    let mut escaped = false;
    for (index, ch) in line.char_indices() {
        if let Some(q) = quote {
            if escaped {
                escaped = false;
            } else if ch == '\\' {
                escaped = true;
            } else if ch == q {
                quote = None;
            }
            continue;
        }
        match ch {
            '"' | '\'' => quote = Some(ch),
            '#' => return &line[..index],
            _ => {}
        }
    }
    line
}

struct PackageOverride {
    spec: String,
    keys: Vec<(String, String)>,
}

#[derive(Default)]
struct ReleaseProfile {
    keys: Vec<(String, String)>,
    packages: Vec<PackageOverride>,
    violations: Vec<String>,
}

impl ReleaseProfile {
    fn value(&self, key: &str) -> Option<&str> {
        self.keys
            .iter()
            .rev()
            .find(|(name, _)| name == key)
            .map(|(_, value)| value.as_str())
    }
}

fn header_involves_profile_release(path: Option<&[String]>, raw_inner: &str) -> bool {
    let exact = path.is_some_and(|segments| {
        segments.iter().any(|segment| segment.as_str() == "profile")
            && segments.iter().any(|segment| segment.as_str() == "release")
    });
    exact || (raw_inner.contains("profile") && raw_inner.contains("release"))
}

fn release_profile(cargo_toml: &str) -> ReleaseProfile {
    let mut profile = ReleaseProfile::default();
    let mut table: Vec<String> = Vec::new();
    for line in cargo_toml.lines() {
        let code = strip_comment(line).trim();
        if code.is_empty() {
            continue;
        }
        if let Some(bracket_body) = code.strip_prefix('[') {
            let inner = bracket_body.strip_suffix(']');
            let path = inner.and_then(split_key_path);
            let raw_inner = inner.unwrap_or(bracket_body);
            if header_involves_profile_release(path.as_deref(), raw_inner) {
                let allowed = match path.as_deref() {
                    Some([a, b]) if a.as_str() == "profile" && b.as_str() == "release" => true,
                    Some([a, b, c, spec])
                        if a.as_str() == "profile"
                            && b.as_str() == "release"
                            && c.as_str() == "package"
                            && COLD_PACKAGES.contains(&spec.as_str()) =>
                    {
                        let spec = spec.clone();
                        if !profile.packages.iter().any(|package| package.spec == spec) {
                            profile.packages.push(PackageOverride {
                                spec,
                                keys: Vec::new(),
                            });
                        }
                        true
                    }
                    _ => false,
                };
                if allowed {
                    table = path.unwrap_or_default();
                } else {
                    profile.violations.push(format!(
                        "software/firmware/Cargo.toml: 非法表头 `{code}`：只允许 [profile.release] 与冷包 [profile.release.package.<embassy-stm32|algorithms|defmt-rtt>]"
                    ));
                    table = Vec::new();
                }
            } else {
                table = path.unwrap_or_default();
            }
            continue;
        }
        let Some((lhs, rhs)) = code.split_once('=') else {
            continue;
        };
        let Some(key) = split_key_path(lhs) else {
            continue;
        };
        let Some(first) = key.first().map(String::as_str) else {
            continue;
        };
        if table.is_empty() && first == "profile" {
            profile.violations.push(format!(
                "software/firmware/Cargo.toml: 根级不允许 `{}`（profile 必须写在表头内）",
                key.join(".")
            ));
            continue;
        }
        if table.len() == 1 && table[0] == "profile" && first == "release" {
            profile.violations.push(format!(
                "software/firmware/Cargo.toml: `[profile]` 下不允许 `{}`（禁止 release 内联表/点键）",
                key.join(".")
            ));
            continue;
        }
        if table.len() == 2
            && table[0] == "profile"
            && table[1] == "release"
            && matches!(first, "package" | "build-override")
        {
            profile.violations.push(format!(
                "software/firmware/Cargo.toml: `[profile.release]` 下不允许 `{}`（表/内联表/点键一律禁止）",
                key.join(".")
            ));
            continue;
        }
        let mut path = table.clone();
        path.extend(key);
        let value = unquote(rhs).to_string();
        let mut it = path.iter().map(String::as_str);
        if it.next() != Some("profile") || it.next() != Some("release") {
            continue;
        }
        let rest: Vec<&str> = it.collect();
        if let [key] = rest.as_slice() {
            profile.keys.push(((*key).to_string(), value));
        } else if let ["package", spec, keys @ ..] = rest.as_slice() {
            let key = keys.join(".");
            match profile.packages.iter_mut().find(|p| p.spec == *spec) {
                Some(package) => package.keys.push((key, value)),
                None => profile.packages.push(PackageOverride {
                    spec: (*spec).to_string(),
                    keys: vec![(key, value)],
                }),
            }
        }
    }
    profile
}

/// Exact `key = value` lookup inside `[profile.release]`, ignoring comments.
#[cfg(test)]
fn release_profile_value(cargo_toml: &str, key: &str) -> Option<String> {
    release_profile(cargo_toml).value(key).map(str::to_string)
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
    let profile = release_profile(cargo_toml);
    match profile.value("lto") {
        Some("thin" | "fat") => {}
        Some(other) => hits.push(format!(
            "software/firmware/Cargo.toml: `[profile.release]` 的 `lto = {other}` 破坏跨 crate 内联（期望 thin/fat）"
        )),
        None => hits.push(
            "software/firmware/Cargo.toml: `[profile.release]` 缺少 `lto = \"thin\"`（或 `fat`）"
                .to_string(),
        ),
    }
    match profile.value("codegen-units") {
        Some("1") => {}
        Some(other) => hits.push(format!(
            "software/firmware/Cargo.toml: `[profile.release]` 的 `codegen-units = {other}` 必须为 1"
        )),
        None => hits.push(
            "software/firmware/Cargo.toml: `[profile.release]` 缺少 `codegen-units = 1`"
                .to_string(),
        ),
    }
    if let Some(level) = profile.value("opt-level") {
        if level != "3" {
            hits.push(format!(
                "software/firmware/Cargo.toml: `[profile.release]` 的 `opt-level = {level}` 必须为 3"
            ));
        }
    }
    for package in &profile.packages {
        if !COLD_PACKAGES.contains(&package.spec.as_str()) {
            hits.push(format!(
                "software/firmware/Cargo.toml: `[profile.release.package.{}]` 不在冷包白名单 {COLD_PACKAGES:?} 内（非白名单重载一律禁止，含 opt-level = 3）",
                package.spec
            ));
            continue;
        }
        for (key, _) in &package.keys {
            if key != "opt-level" {
                hits.push(format!(
                    "software/firmware/Cargo.toml: `[profile.release.package.{}]` 的 `{key}` 不允许，冷包重载只能设 `opt-level`",
                    package.spec
                ));
            }
        }
    }
    hits.extend(profile.violations);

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
        line_has_static_mut_or_dyn, newer_files, release_profile_value, DEP_RULES,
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
    fn i10_exact_release_profile_keys_and_values() {
        assert_eq!(
            release_profile_value("[profile.release]\ncodegen-units = 1\n", "codegen-units"),
            Some("1".to_string())
        );
        assert_eq!(
            release_profile_value("[profile.release]\ncodegen-units = 16\n", "codegen-units"),
            Some("16".to_string())
        );
        assert_eq!(
            release_profile_value("[profile.release]\n# codegen-units = 1\n", "codegen-units"),
            None
        );
        assert_eq!(
            release_profile_value("[profile.dev]\ncodegen-units = 1\n", "codegen-units"),
            None
        );
        assert_eq!(
            release_profile_value("[profile.release]\n\"opt-level\" = 1\n", "opt-level"),
            Some("1".to_string())
        );
        assert_eq!(
            release_profile_value("[profile.release]\n'codegen-units' = 2\n", "codegen-units"),
            Some("2".to_string())
        );
        assert_eq!(
            release_profile_value(
                "[profile.release]\nlto = \"thi#n\" # trailing comment\n",
                "lto"
            ),
            Some("thi#n".to_string())
        );

        let clock = "pub fn enable_flash_prefetch(){ FLASH.acr().modify(|w| w.set_prften(true)); dsb(); isb(); }\npub fn verify() -> bool { FLASH.acr().read().prften() }\n";
        let main_rs = "fn init() { emergency_moe_off(); service_ccm::init_ccmram(); embassy_stm32::init(c); service_clock::enable_flash_prefetch(); service_clock::verify(); adc.take_sample_init(); FastLoop::new(); pwm.enable_update_irq(); }\n";
        let adc = "RCC.ahb2enr().modify(|w| w.set_adc12en(true)); let _ = RCC.ahb2enr().read();\nfn configure_adc() { cortex_m::asm::delay(6_800); cortex_m::asm::delay(340); }\n";
        let comp = "fn init_ovp() { RCC.ahb2enr().modify(|w| w.0 |= 1); let _ = RCC.ahb2enr().read(); cortex_m::asm::delay(16); cortex_m::asm::delay(6_800); cortex_m::asm::delay(2_000); }\n";
        let enc = "cortex_m::asm::delay(60); cortex_m::asm::delay(60);\n";
        let pwm = "pub fn enable() { cortex_m::asm::delay(SYS_CLK_HZ / 500); }\n";
        let guards =
            |cargo: &str| evaluate_rt_silicon_guards(cargo, clock, main_rs, adc, comp, enc, pwm);

        assert!(guards("[profile.release]\nlto = \"thin\"\ncodegen-units = 1\n").is_empty());
        let bad_cgu = guards("[profile.release]\nlto = \"thin\"\ncodegen-units = 16\n");
        assert!(bad_cgu.iter().any(|h| h.contains("codegen-units = 16")));
        let bad_lto = guards("[profile.release]\nlto = \"off\"\ncodegen-units = 1\n");
        assert!(bad_lto.iter().any(|h| h.contains("lto = off")));
        let bad_opt =
            guards("[profile.release]\nlto = \"thin\"\ncodegen-units = 1\nopt-level = 1\n");
        assert!(bad_opt.iter().any(|h| h.contains("opt-level = 1")));
        let quoted_opt =
            guards("[profile.release]\nlto = \"thin\"\ncodegen-units = 1\n\"opt-level\" = 1\n");
        assert!(quoted_opt.iter().any(|h| h.contains("opt-level = 1")));

        let spaced = guards("[ profile . release ]\nlto = \"thin\"\ncodegen-units = 1\n");
        assert!(
            spaced.is_empty(),
            "spaced [profile.release] header must parse"
        );

        let base = "[profile.release]\nlto = \"thin\"\ncodegen-units = 1\n";
        for cold in ["embassy-stm32", "algorithms", "defmt-rtt"] {
            for spec in [cold.to_string(), format!("\"{cold}\"")] {
                let allowed = guards(&format!(
                    "{base}\n[profile.release.package.{spec}]\n\"opt-level\" = \"s\"\n"
                ));
                assert!(allowed.is_empty(), "cold package {spec} must pass");
            }
            let extra = guards(&format!(
                "{base}\n[profile.release.package.{cold}]\nopt-level = \"s\"\ncodegen-units = 16\n"
            ));
            assert!(
                extra.iter().any(|h| h.contains("codegen-units")),
                "cold package {cold} forbids non-opt-level keys"
            );
        }
        let empty_cold = guards(&format!("{base}\n[profile.release.package.algorithms]\n"));
        assert!(empty_cold.is_empty(), "empty cold subtable must pass");
        let empty_hot = guards(&format!("{base}\n[profile.release.package.bsp]\n"));
        assert!(
            empty_hot.iter().any(|h| h.contains("bsp")),
            "empty non-whitelist subtable must fail"
        );
        for hot in ["mit-motor", "foc-fast-core", "motor-safety", "bsp"] {
            let plain = guards(&format!(
                "{base}\n[profile.release.package.{hot}]\nopt-level = 1\n"
            ));
            assert!(
                plain.iter().any(|h| h.contains(hot)),
                "hot package {hot} override must fail"
            );
            let quoted = guards(&format!(
                "{base}\n[profile.release.package.\"{hot}\"]\n\"opt-level\" = \"s\"\n"
            ));
            assert!(
                quoted.iter().any(|h| h.contains(hot)),
                "quoted hot package {hot} override must fail"
            );
            let full = guards(&format!(
                "{base}\n[profile.release.package.{hot}]\nopt-level = 3\n"
            ));
            assert!(
                full.iter().any(|h| h.contains(hot)),
                "non-whitelist {hot} must fail even at opt-level = 3"
            );
        }
        for spec in ["\"bsp@0.1.0\"", "\"*\"", "\"https://github.com/foo/bar\""] {
            let bad = guards(&format!(
                "{base}\n[profile.release.package.{spec}]\nopt-level = 1\n"
            ));
            assert!(
                bad.iter().any(|h| h.contains(spec.trim_matches('"'))),
                "selector {spec} must fail"
            );
        }
        let bsp_extra = guards(&format!(
            "{base}\n[profile.release.package.bsp]\nopt-level = 3\ncodegen-units = 16\n"
        ));
        assert!(bsp_extra.iter().any(|h| h.contains("bsp")));
        let spaced_pkg = guards(&format!(
            "{base}\n[ profile.release.package.bsp ]\nopt-level = 1\n"
        ));
        assert!(spaced_pkg.iter().any(|h| h.contains("bsp")));
        let dotted = guards(&format!("{base}package.bsp.opt-level = 1\n"));
        assert!(dotted.iter().any(|h| h.contains("bsp")));
        let missing = guards(&format!(
            "{base}\n[profile.release.package.bsp]\ndebug = true\n"
        ));
        assert!(missing.iter().any(|h| h.contains("bsp")));

        let inline_pkg = guards(&format!(
            "{base}package = {{ bsp = {{ opt-level = 1 }} }}\n"
        ));
        assert!(!inline_pkg.is_empty(), "inline package table must fail");
        let url_hash = guards(&format!(
            "{base}\n[profile.release.package.path+file:///tmp/bsp#bsp]\nopt-level = 1\n"
        ));
        assert!(!url_hash.is_empty(), "unquoted # URL selector must fail");
        let url_hash_quoted = guards(&format!(
            "{base}\n[profile.release.package.\"path+file:///tmp/bsp#bsp\"]\nopt-level = 1\n"
        ));
        assert!(
            !url_hash_quoted.is_empty(),
            "quoted # URL selector must fail"
        );
        let profile_inline = guards(&format!(
            "{base}\n[profile]\nrelease = {{ lto = \"thin\" }}\n"
        ));
        assert!(
            !profile_inline.is_empty(),
            "[profile] release inline must fail"
        );
        let build_override = guards(&format!(
            "{base}\n[profile.release.build-override]\nopt-level = 1\n"
        ));
        assert!(!build_override.is_empty(), "build-override table must fail");
        let malformed = guards(&format!("{base}\n[profile.release.package.bsp\n"));
        assert!(
            !malformed.is_empty(),
            "malformed profile.release header must fail"
        );
        let root_profile = guards(
            "profile.release.package = { bsp = { opt-level = 1 } }\n[profile.release]\nlto = \"thin\"\ncodegen-units = 1\n",
        );
        assert!(
            !root_profile.is_empty(),
            "root-level profile.release.package must fail"
        );
        let root_inline = guards(
            "profile = { release = { lto = \"thin\" } }\n[profile.release]\nlto = \"thin\"\ncodegen-units = 1\n",
        );
        assert!(
            !root_inline.is_empty(),
            "root-level profile inline table must fail"
        );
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
