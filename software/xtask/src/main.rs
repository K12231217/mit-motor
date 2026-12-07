//! Repo entry point: `cargo xtask <cmd>`.
//!
//! Every build / check / size / audit / scope / bench action lives here so IDEs,
//! agents and CI execute the same code path. Zero external crate dependencies.

mod anchors;
mod bench_guard;
mod checks;
mod circuit;
mod elf_audit;
mod fs;
mod hil_bench;
mod hygiene;
mod orchestrate;
mod policy;
mod scope;
mod tier;

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode, ExitStatus, Stdio};
use std::thread;
use std::time::{Duration, Instant};

use crate::bench_guard::BenchGuard;

pub(crate) const FW: &str = "software/firmware";
pub(crate) const XTASK: &str = "software/xtask";
pub(crate) const BSP: &str = "software/bsp";

/// Distinct circuit-breaker exit codes for mechanical sandbox halting.
pub(crate) const EXIT_CIRCUIT_SCOPE: u8 = 42;
pub(crate) const EXIT_CIRCUIT_REPEAT: u8 = 43;
pub(crate) const EXIT_CONSTITUTIONAL: u8 = 44;

/// Structured xtask error carrying process exit code (1 = normal, 42 = scope/Tier/role break, 43 = repeat break).
#[derive(Clone, Debug)]
pub struct TaskError {
    pub code: u8,
    pub message: String,
}

impl TaskError {
    pub fn generic(message: String) -> Self {
        Self { code: 1, message }
    }

    pub fn with_code(code: u8, message: String) -> Self {
        Self { code, message }
    }
}

impl From<String> for TaskError {
    fn from(message: String) -> Self {
        Self::generic(message)
    }
}

struct Workspace {
    dir: &'static str,
    lint_targets: &'static [&'static str],
    doc_targets: &'static [&'static str],
}

/// 验证类命令（`check` / `clippy` / `doc` / `fmt` / `fmt-check`）的唯一覆盖面。
const WORKSPACES: [Workspace; 4] = [
    Workspace {
        dir: FW,
        lint_targets: &["--bins"],
        doc_targets: &["--bins"],
    },
    Workspace {
        dir: ".",
        lint_targets: &["--workspace", "--all-targets"],
        doc_targets: &["--workspace"],
    },
    Workspace {
        dir: XTASK,
        lint_targets: &["--all-targets"],
        doc_targets: &[],
    },
    Workspace {
        dir: BSP,
        lint_targets: &[],
        doc_targets: &[],
    },
];

/// `AGENTS.md` §2 对外承诺的门禁子命令（H7 用来比对文档与分发器一致）。
pub(crate) const GATE_COMMANDS: [&str; 15] = [
    "verify",
    "sandbox-check",
    "scope-check",
    "test",
    "check",
    "fmt-check",
    "clippy",
    "rel",
    "size",
    "arch",
    "audit",
    "stack",
    "doc",
    "hygiene",
    "tier",
];

/// 验证类命令覆盖的四个独立 workspace 目录（H7 用来校验 `Cargo.lock` 齐全）。
pub(crate) const WORKSPACE_DIRS: [&str; 4] = [FW, ".", XTASK, BSP];

fn main() -> ExitCode {
    let mut args = std::env::args().skip(1);
    let cmd = args.next().unwrap_or_else(|| "help".to_string());
    let rest: Vec<String> = args.collect();

    match dispatch(&cmd, &rest) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            if !err.message.is_empty() {
                eprintln!("xtask: {}", err.message);
            }
            ExitCode::from(err.code)
        }
    }
}

pub(crate) fn dispatch(cmd: &str, rest: &[String]) -> Result<(), TaskError> {
    match cmd {
        "check" => each_workspace(|ws| cargo_in(ws.dir, "check", ws.lint_targets, &[], &[]))
            .map_err(TaskError::from),
        "build" => cargo(&["build", "--locked"]).map_err(TaskError::from),
        "rel" | "release" => cargo(&["build", "--release", "--locked"]).map_err(TaskError::from),
        "fmt" => each_workspace(|ws| fmt_in(ws.dir, &[])).map_err(TaskError::from),
        "fmt-check" => {
            each_workspace(|ws| fmt_in(ws.dir, &["--", "--check"])).map_err(TaskError::from)
        }
        "clippy" => each_workspace(|ws| {
            cargo_in(ws.dir, "clippy", ws.lint_targets, &["-D", "warnings"], &[])
        })
        .map_err(TaskError::from),
        "test" => cargo_in(".", "test", &["--workspace"], &[], &[])
            .and_then(|()| cargo_in(XTASK, "test", &[], &[], &[]))
            .map_err(TaskError::from),
        "doc" => each_workspace(|ws| {
            cargo_in(
                ws.dir,
                "doc",
                &[&["--no-deps"], ws.doc_targets].concat(),
                &[],
                &[("RUSTDOCFLAGS", "-D warnings")],
            )
        })
        .map_err(TaskError::from),
        "size" => size().map_err(TaskError::from),
        "flash" => flash(),
        "rtt" => rtt(rest),
        "hil" => hil(rest),
        "bench" | "hil-bench" => hil_bench::run(rest),
        "recover" => recover(rest),
        "dac" => dac(rest),
        "arch" if rest.is_empty() => checks::run().map_err(TaskError::from),
        "arch" => Err(TaskError::generic(format!(
            "`arch` takes no arguments (got {})",
            rest.join(" ")
        ))),
        "audit" => elf_audit::run_audit(rest).map_err(TaskError::from),
        "stack" => elf_audit::run_stack(rest).map_err(TaskError::from),
        "hygiene" if rest.is_empty() => hygiene::run().map_err(TaskError::from),
        "hygiene" => Err(TaskError::generic(format!(
            "`hygiene` takes no arguments (got {})",
            rest.join(" ")
        ))),
        "tier" => tier::run(rest).map_err(TaskError::from),
        "scope-check" => scope::run(rest),
        "sandbox-check" => circuit::run_sandbox_check(rest),
        "circuit-reset" => circuit::run_reset(rest),
        "orchestrate" => orchestrate::run(rest),
        "verify" => verify(rest),
        "help" | "-h" | "--help" => {
            help();
            Ok(())
        }
        other => {
            eprintln!("xtask: unknown command `{other}`");
            help();
            Err(TaskError::generic(String::new()))
        }
    }
}

/// 一键完整软件门禁（无硬件访问）：覆盖四 workspace 检查、host+xtask 单测、ELF/crate 审计、栈深、卫生与 tier。
fn verify(rest: &[String]) -> Result<(), TaskError> {
    let steps: Vec<(&str, Vec<String>)> = vec![
        ("fmt-check", vec![]),
        ("check", vec![]),
        ("clippy", vec![]),
        ("rel", vec![]),
        ("size", vec![]),
        ("test", vec![]),
        ("doc", vec![]),
        ("arch", vec![]),
        ("audit", vec![]),
        (
            "audit",
            vec!["--crate".to_string(), "foc-fast-core".to_string()],
        ),
        (
            "audit",
            vec!["--crate".to_string(), "algorithms".to_string()],
        ),
        (
            "audit",
            vec!["--crate".to_string(), "motor-safety".to_string()],
        ),
        ("stack", vec![]),
        (
            "stack",
            vec!["--crate".to_string(), "foc-fast-core".to_string()],
        ),
        (
            "stack",
            vec!["--crate".to_string(), "motor-safety".to_string()],
        ),
        ("hygiene", vec![]),
        ("tier", rest.to_vec()),
    ];

    for (cmd, extra) in &steps {
        let label = if extra.is_empty() {
            (*cmd).to_string()
        } else {
            format!("{cmd} {}", extra.join(" "))
        };
        println!("=== verify: cargo xtask {label} ===");
        dispatch(cmd, extra)?;
    }

    println!();
    println!("verify: PASS (all {} gates green)", steps.len());
    Ok(())
}

fn help() {
    println!(
        "\
usage: cargo xtask <command> [args]

  verify [tier-args]
              run all software gates end-to-end (fmt-check, check, clippy, rel, size,
              test, doc, arch, audit [firmware + foc-fast-core + algorithms + motor-safety],
              stack [firmware + foc-fast-core + motor-safety], hygiene, tier)
  sandbox-check --allow <path>... [--base <ref>] [--max-retries <2|3>] [--crate <c>]
              Production Sandbox gate + mechanical circuit breaker (exit 42 on scope/Tier
              violation, exit 43 after repeated identical failures)
  circuit-reset
              clear .scratch/circuit-state.json lock (Adjudicator / human only)
  orchestrate <full|explore|green> [...]
              one-click exploration -> adjudication -> clean-room prod -> verify ratchet
              (see `cargo xtask orchestrate help` and .scratch/orchestrate/<run>/REPORT.md)
  scope-check --mode <prod|explore|adjudicator|merge> [--base <ref>] [--allow <p>]...
              [--committed-only] [--allow-constitutional]
              enforce Tier-1 Physical Survival Lock, Tier-2 Oracle/Contract Lock,
              Exploration isolation, and Adjudicator business-code read-only rule (exit 42)
  check       cargo check --locked            (firmware + root + xtask + bsp)
  build       cargo build --locked            (firmware, dev profile)
  rel         cargo build --release --locked  (firmware, acceptance profile)
  fmt         cargo fmt --all                 (firmware + root + xtask + bsp)
  fmt-check   cargo fmt --all -- --check      (same four workspaces)
  clippy      cargo clippy --locked -- -D warnings (all four workspaces)
  test        cargo test --locked --workspace (root) + cargo test --locked (xtask)
  doc         cargo doc --locked --no-deps    (all four workspaces, -D warnings)
  size        build --release --locked, then print ELF sections and flash image
              against the FLASH length in software/firmware/memory.x
  arch        architecture invariants: I1 deps, I2 unsafe, I3 fresh no-heap, I4 ISR purity,
              I7 FSM owner, I8 no #[allow], I9 no static mut / dyn
  audit [--crate <foc-fast-core|algorithms|motor-safety>] [--save-baseline] [--json]
              Release ELF or standalone crate thumbv7em objdump audit: banned symbols
              (incl. do_panic & soft-float), zero indirect calls, governance/quotas.json
  stack [--crate <foc-fast-core|algorithms|motor-safety>] [--max-bytes <N>] [--json]
              -Z emit-stack-sizes worst-case call-chain & per-symbol stack quotas
  hygiene     H2 TODO(owner, trigger), H4 file tree, H5 comment structure,
              H6 module registry, H7 control-doc links/paths/command sync
  tier [base] [--committed-only]
              H3 hardware-linked Tier B gate (dynamic firmware Cargo.toml deps) bound
              to structured bench-receipt.json (hand-written HIL: PASS no longer passes)
  bench | hil-bench [--enable-zero] [--max-cycles <N>] [--timeout-secs <S>] [--lock-wait-secs <S>]
              guarded Adjudicator/human safe-mode bench runner (role check + OS board mutex,
              manual KA3005P power) -> writes .scratch/hil/bench-receipt.json
  flash       guarded release flash via probe-rs (--no-catch-reset + board mutex)
  rtt         guarded probe-rs attach (--no-catch-reset + board mutex)
  hil [...]   guarded interactive bench bring-up capture (+ board mutex)
  recover [--no-reset]
              guarded DEMCR.VC_CORERESET clear (+ board mutex)
  dac <1|2> <code>
              guarded DAC1 bench hold (+ board mutex)"
    );
}

pub(crate) fn cargo(args: &[&str]) -> Result<(), String> {
    let mut cmd = Command::new("cargo");
    cmd.current_dir(FW).args(args);
    run(&mut cmd)
}

fn each_workspace(f: impl Fn(&Workspace) -> Result<(), String>) -> Result<(), String> {
    WORKSPACES.iter().try_for_each(|ws| {
        println!("xtask: [{}]", ws.dir);
        f(ws)
    })
}

fn cargo_in(
    dir: &str,
    sub: &str,
    targets: &[&str],
    tail: &[&str],
    envs: &[(&str, &str)],
) -> Result<(), String> {
    let mut cmd = Command::new("cargo");
    cmd.current_dir(dir).arg(sub).arg("--locked").args(targets);
    if !tail.is_empty() {
        cmd.arg("--").args(tail);
    }
    cmd.envs(envs.iter().copied());
    run(&mut cmd)
}

fn fmt_in(dir: &str, tail: &[&str]) -> Result<(), String> {
    let mut cmd = Command::new("cargo");
    cmd.current_dir(dir).args(["fmt", "--all"]).args(tail);
    run(&mut cmd)
}

pub(crate) fn run(cmd: &mut Command) -> Result<(), String> {
    let program = cmd.get_program().to_string_lossy().into_owned();
    let status = cmd
        .status()
        .map_err(|e| format!("cannot run `{program}`: {e}"))?;
    if status.success() {
        Ok(())
    } else {
        Err(format!("`{program}` failed ({status})"))
    }
}

pub(crate) fn elf_path() -> Result<PathBuf, String> {
    let manifest = Path::new(FW).join("Cargo.toml");
    let out = Command::new("cargo")
        .args([
            "metadata",
            "--no-deps",
            "--format-version",
            "1",
            "--manifest-path",
        ])
        .arg(&manifest)
        .output()
        .map_err(|e| format!("cannot run cargo metadata: {e}"))?;
    if !out.status.success() {
        return Err(format!(
            "cargo metadata failed: {}",
            String::from_utf8_lossy(&out.stderr).trim()
        ));
    }
    let text = String::from_utf8_lossy(&out.stdout);
    let target_dir = json_string_field(&text, "target_directory")
        .ok_or_else(|| "cargo metadata: no target_directory".to_string())?;
    let bin =
        first_bin_name(&text).ok_or_else(|| "cargo metadata: no [[bin]] target".to_string())?;
    let triple = build_target()?;
    Ok(PathBuf::from(target_dir)
        .join(triple)
        .join("release")
        .join(bin))
}

fn json_string_field(text: &str, key: &str) -> Option<String> {
    let needle = format!("\"{key}\":");
    let start = text.find(&needle)? + needle.len();
    let rest = &text[start..];
    let quote = rest.find('"')?;
    let mut out = String::new();
    let mut chars = rest[quote + 1..].chars();
    while let Some(c) = chars.next() {
        match c {
            '"' => return Some(out),
            '\\' => match chars.next()? {
                '\\' => out.push('\\'),
                '"' => out.push('"'),
                'n' => out.push('\n'),
                'r' => out.push('\r'),
                't' => out.push('\t'),
                other => out.push(other),
            },
            _ => out.push(c),
        }
    }
    None
}

fn first_bin_name(text: &str) -> Option<String> {
    let mut rest = text;
    while let Some(i) = rest.find("\"kind\"") {
        let after = &rest[i + "\"kind\"".len()..];
        let Some(bin) = after.find("\"bin\"") else {
            rest = after;
            continue;
        };
        let between = &after[..bin];
        if between
            .chars()
            .all(|c| c.is_whitespace() || matches!(c, '"' | '[' | ':' | ',' | ']'))
        {
            let tail = &after[bin + "\"bin\"".len()..];
            if let Some(name) = json_string_field(tail, "name") {
                return Some(name);
            }
        }
        rest = after;
    }
    None
}

fn build_target() -> Result<String, String> {
    let path = Path::new(FW).join(".cargo").join("config.toml");
    let src = std::fs::read_to_string(&path)
        .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    for line in src.lines() {
        let line = line.trim();
        if let Some(value) = line.strip_prefix("target =") {
            return Ok(value.trim().trim_matches('"').to_string());
        }
    }
    Err(format!("no `target = ...` in {}", path.display()))
}

fn size() -> Result<(), String> {
    cargo(&["build", "--release", "--locked"])?;

    let elf = elf_path()?;
    let elf = elf
        .to_str()
        .ok_or_else(|| format!("non-UTF-8 path: {}", elf.display()))?;

    let host = host_triple()?;
    let sysroot = rustc_output(&["--print", "sysroot"])?;
    let bin = PathBuf::from(sysroot.trim())
        .join("lib")
        .join("rustlib")
        .join(host.trim())
        .join("bin");

    let llvm_size = tool(&bin, "llvm-size")?;
    let objcopy = tool(&bin, "llvm-objcopy")?;
    let objdump = tool(&bin, "llvm-objdump")?;

    let out = Command::new(&llvm_size)
        .args(["-A", elf])
        .output()
        .map_err(|e| format!("cannot run {}: {e}", llvm_size.display()))?;
    if !out.status.success() {
        return Err("llvm-size failed".to_string());
    }

    let mut sections: BTreeMap<String, u64> = BTreeMap::new();
    for line in String::from_utf8_lossy(&out.stdout).lines() {
        let mut it = line.split_whitespace();
        let (Some(name), Some(size)) = (it.next(), it.next()) else {
            continue;
        };
        if matches!(name, ".text" | ".rodata" | ".data" | ".bss") {
            if let Ok(n) = size.parse::<u64>() {
                sections.insert(name.to_string(), n);
            }
        }
    }

    let tmp: PathBuf = std::env::temp_dir().join("mit-motor-flash.bin");
    run(Command::new(&objcopy)
        .args(["-O", "binary"])
        .arg(elf)
        .arg(&tmp))?;
    let image = std::fs::metadata(&tmp)
        .map_err(|e| format!("cannot stat {}: {e}", tmp.display()))?
        .len();
    let _ = std::fs::remove_file(&tmp);

    // `.ccmram` 的 VMA 在 CCM-SRAM、LMA 在 FLASH；objcopy -O binary 按 LMA 生成镜像，
    // 因此它的 Flash 负载必须被 image 覆盖，不能只按 VMA 看 `.text` 缩小就以为省了 Flash。
    let header = Command::new(&objdump)
        .args(["-h", elf])
        .output()
        .map_err(|e| format!("cannot run {}: {e}", objdump.display()))?;
    if !header.status.success() {
        return Err("llvm-objdump -h failed".to_string());
    }
    let mut ccmram: Option<(u64, u64, u64)> = None; // (vma, lma, size)
    for line in String::from_utf8_lossy(&header.stdout).lines() {
        let mut it = line.split_whitespace();
        let (Some(_idx), Some(name), Some(size), Some(vma), Some(lma)) =
            (it.next(), it.next(), it.next(), it.next(), it.next())
        else {
            continue;
        };
        if name != ".ccmram" {
            continue;
        }
        let parse = |s: &str| {
            u64::from_str_radix(s, 16).map_err(|_| format!("invalid .ccmram header field `{s}`"))
        };
        ccmram = Some((parse(vma)?, parse(lma)?, parse(size)?));
    }

    let (flash_origin, flash) = memory_region("FLASH")?;
    let (ccm_origin, ccm_len) = memory_region("CCMRAM")?;
    let Some((ccm_vma, ccm_lma, ccm_size)) = ccmram else {
        return Err(
            "missing `.ccmram` section in release ELF (20 kHz hot path regressed out of CCM-SRAM)"
                .to_string(),
        );
    };
    let pct = |n: u64| 100.0 * n as f64 / flash as f64;
    let ccm_pct = 100.0 * ccm_size as f64 / ccm_len as f64;

    println!("flash region   {:>12} B  ({})", group(flash), kib(flash));
    println!(
        "flash image    {:>12} B  ({:.1} % used, {} left)",
        group(image),
        pct(image),
        group(flash.saturating_sub(image))
    );
    for (name, n) in &sections {
        println!("  {name:<8}   {:>12} B", group(*n));
    }
    println!(
        "  .ccmram    {:>12} B  ({:.1} % of {} CCM-SRAM; vma=0x{ccm_vma:08x} lma=0x{ccm_lma:08x})",
        group(ccm_size),
        ccm_pct,
        kib(ccm_len)
    );
    if image > flash {
        return Err(format!(
            "image exceeds the {} region by {} B",
            kib(flash),
            group(image - flash)
        ));
    }
    // 20 kHz 快环 + ISR 热路径必须落入 `.ccmram`（空段或仅剩 4 B 占位即说明热路径回退到 Flash）。
    const CCM_MIN_HOT_BYTES: u64 = 2_000;
    if ccm_size < CCM_MIN_HOT_BYTES {
        return Err(format!(
            ".ccmram ({} B) is smaller than {CCM_MIN_HOT_BYTES} B floor (hot path regressed to Flash)",
            group(ccm_size)
        ));
    }
    if ccm_size > ccm_len {
        return Err(format!(
            ".ccmram ({} B) exceeds the {} CCM-SRAM region by {} B",
            group(ccm_size),
            kib(ccm_len),
            group(ccm_size - ccm_len)
        ));
    }
    if ccm_vma != ccm_origin {
        return Err(format!(
            ".ccmram vma 0x{ccm_vma:08x} must start at CCMRAM origin 0x{ccm_origin:08x}"
        ));
    }
    if ccm_vma % 4 != 0 || ccm_lma % 4 != 0 || ccm_size % 4 != 0 {
        return Err(format!(
            ".ccmram vma=0x{ccm_vma:08x} lma=0x{ccm_lma:08x} size={ccm_size} must be 4-byte aligned for word copy"
        ));
    }
    if ccm_vma + ccm_size > ccm_origin + ccm_len {
        return Err(format!(
            ".ccmram vma 0x{ccm_vma:08x}+{} B is outside CCM-SRAM 0x{ccm_origin:08x}+{} B",
            group(ccm_size),
            group(ccm_len)
        ));
    }
    if ccm_lma < flash_origin || ccm_lma + ccm_size > flash_origin + flash {
        return Err(format!(
            ".ccmram lma 0x{ccm_lma:08x}+{} B is outside FLASH 0x{flash_origin:08x}+{} B",
            group(ccm_size),
            group(flash)
        ));
    }
    let covered = ccm_lma - flash_origin + ccm_size;
    if image < covered {
        return Err(format!(
            "flash image {} B does not cover .ccmram LMA payload ending at +{} B (objcopy -O binary omitted it)",
            group(image),
            group(covered)
        ));
    }
    Ok(())
}

/// 解析 `memory.x` 中某个区域的 `(ORIGIN, LENGTH)`。
fn memory_region(name: &str) -> Result<(u64, u64), String> {
    let path = Path::new(FW).join("memory.x");
    let src = std::fs::read_to_string(&path)
        .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    for line in src.lines() {
        let trimmed = line.trim_start();
        if !trimmed.starts_with(name) {
            continue;
        }
        let rest = &trimmed[name.len()..];
        // 防止 `FLASH` 误匹配 `FLASH_BANK2`。
        if !rest.starts_with(|c: char| c.is_whitespace() || c == ':') {
            continue;
        }
        let origin = memory_value(rest, "ORIGIN")?;
        let len = memory_value(rest, "LENGTH")?;
        return Ok((origin, len));
    }
    Err(format!("no `{name}` region in {}", path.display()))
}

fn memory_value(text: &str, key: &str) -> Result<u64, String> {
    let idx = text
        .find(key)
        .ok_or_else(|| format!("memory region missing `{key}`: {text}"))?;
    let after = &text[idx + key.len()..];
    let eq = after
        .find('=')
        .ok_or_else(|| format!("memory region missing `{key} =`: {text}"))?;
    let val = after[eq + 1..].trim_start();
    let end = val
        .find(|c: char| c == ',' || c.is_whitespace())
        .unwrap_or(val.len());
    let token = &val[..end];
    if let Some(hex) = token
        .strip_prefix("0x")
        .or_else(|| token.strip_prefix("0X"))
    {
        return u64::from_str_radix(hex, 16)
            .map_err(|_| format!("invalid `{key}` value `{token}`"));
    }
    let digits: String = token.chars().take_while(|c| c.is_ascii_digit()).collect();
    let n = digits
        .parse::<u64>()
        .map_err(|_| format!("invalid `{key}` value `{token}`"))?;
    let mult = if token.ends_with('K') || token.ends_with('k') {
        1024
    } else if token.ends_with('M') || token.ends_with('m') {
        1024 * 1024
    } else {
        1
    };
    Ok(n * mult)
}

fn flash() -> Result<(), TaskError> {
    let _guard = BenchGuard::acquire(0)?;
    cargo(&["build", "--release", "--locked"]).map_err(TaskError::from)?;
    let chip = chip_name().map_err(TaskError::from)?;
    let elf = elf_path().map_err(TaskError::from)?;
    let mut cmd = Command::new("probe-rs");
    cmd.current_dir(FW)
        .arg("run")
        .arg("--no-catch-reset")
        .args(["--chip", &chip])
        .arg(&elf);
    add_configured_probe(&mut cmd);
    run_attached(&mut cmd).map_err(TaskError::from)
}

fn rtt(rest: &[String]) -> Result<(), TaskError> {
    let _guard = BenchGuard::acquire(0)?;
    cargo(&["build", "--release", "--locked"]).map_err(TaskError::from)?;
    let chip = chip_name().map_err(TaskError::from)?;
    let elf = elf_path().map_err(TaskError::from)?;
    let mut cmd = Command::new("probe-rs");
    cmd.current_dir(FW)
        .arg("attach")
        .arg("--no-catch-reset")
        .args(["--chip", &chip]);
    add_configured_probe(&mut cmd);
    cmd.arg(&elf).args(rest);
    run_attached(&mut cmd).map_err(TaskError::from)
}

fn configured_probe() -> Option<String> {
    let text = std::fs::read_to_string(".embeddedskills/config.json").ok()?;
    let start = text.find("\"probe\"")?;
    let after_key = &text[start + "\"probe\"".len()..];
    let colon = after_key.find(':')?;
    let value = after_key[colon + 1..].trim_start();
    let value = value.strip_prefix('"')?;
    let end = value.find('"')?;
    let probe = &value[..end];
    (!probe.is_empty()).then(|| probe.to_string())
}

pub(crate) fn add_configured_probe(cmd: &mut Command) {
    if let Some(probe) = configured_probe() {
        cmd.arg("--probe").arg(probe);
    }
}

const DEMCR: u32 = 0xE000_EDFC;
const DHCSR: u32 = 0xE000_EDF0;

pub(crate) fn clear_reset_vector_catch(chip: &str) -> Result<bool, String> {
    let demcr = probe_read_u32(chip, DEMCR)?;
    if demcr & 1 == 0 {
        return Ok(false);
    }
    probe_write_u32(chip, DEMCR, demcr & !1)?;
    Ok(true)
}

fn probe_read_u32(chip: &str, address: u32) -> Result<u32, String> {
    let mut cmd = Command::new("probe-rs");
    cmd.args([
        "read",
        "b32",
        &format!("0x{address:08x}"),
        "1",
        "--chip",
        chip,
    ])
    .stdout(Stdio::piped())
    .stderr(Stdio::piped());
    add_configured_probe(&mut cmd);
    let out = cmd
        .output()
        .map_err(|e| format!("probe-rs read 启动失败: {e}"))?;
    if !out.status.success() {
        return Err(format!(
            "probe-rs read 0x{address:08x} 失败: {}",
            String::from_utf8_lossy(&out.stderr).trim()
        ));
    }
    let text = String::from_utf8_lossy(&out.stdout);
    let token = text
        .split_whitespace()
        .next()
        .ok_or_else(|| format!("probe-rs read 0x{address:08x} 无输出"))?;
    u32::from_str_radix(token.trim_start_matches("0x"), 16)
        .map_err(|e| format!("无法解析 probe-rs 输出 `{token}`: {e}"))
}

fn probe_write_u32(chip: &str, address: u32, value: u32) -> Result<(), String> {
    let mut cmd = Command::new("probe-rs");
    cmd.args([
        "write",
        "b32",
        &format!("0x{address:08x}"),
        &format!("0x{value:08x}"),
        "--chip",
        chip,
    ])
    .stdout(Stdio::null())
    .stderr(Stdio::piped());
    add_configured_probe(&mut cmd);
    let out = cmd
        .output()
        .map_err(|e| format!("probe-rs write 启动失败: {e}"))?;
    if !out.status.success() {
        return Err(format!(
            "probe-rs write 0x{address:08x} 失败: {}",
            String::from_utf8_lossy(&out.stderr).trim()
        ));
    }
    Ok(())
}

fn recover(args: &[String]) -> Result<(), TaskError> {
    let _guard = BenchGuard::acquire(0)?;
    let mut reset = true;
    for arg in args {
        match arg.as_str() {
            "--no-reset" => reset = false,
            _ => {
                return Err(TaskError::generic(
                    "usage: cargo xtask recover [--no-reset]".to_string(),
                ))
            }
        }
    }
    let chip = chip_name().map_err(TaskError::from)?;
    let cleared = clear_reset_vector_catch(&chip).map_err(TaskError::from)?;
    println!(
        "recover: DEMCR.VC_CORERESET {}",
        if cleared { "cleared" } else { "already clear" }
    );
    if reset {
        let mut cmd = Command::new("probe-rs");
        cmd.args(["reset", "--chip", &chip]).stdout(Stdio::null());
        add_configured_probe(&mut cmd);
        run(&mut cmd).map_err(TaskError::from)?;
        println!("recover: target reset released");
    }
    let dhcsr = probe_read_u32(&chip, DHCSR).map_err(TaskError::from)?;
    println!(
        "recover: DHCSR=0x{dhcsr:08x} C_HALT={} S_RESET_ST={}",
        (dhcsr >> 1) & 1,
        (dhcsr >> 25) & 1
    );
    Ok(())
}

fn dac(args: &[String]) -> Result<(), TaskError> {
    let _guard = BenchGuard::acquire(0)?;
    if args.len() != 2 {
        return Err(TaskError::generic(
            "usage: cargo xtask dac <1|2> <0..4095>".to_string(),
        ));
    }
    let channel = match args[0].as_str() {
        "1" => 1usize,
        "2" => 2usize,
        _ => return Err(TaskError::generic("DAC channel must be 1 or 2".to_string())),
    };
    let code: u16 = args[1]
        .parse()
        .map_err(|_| TaskError::generic("DAC code must be an integer 0..4095".to_string()))?;
    if code > 4095 {
        return Err(TaskError::generic("DAC code must be 0..4095".to_string()));
    }
    let address = 0x5000_0800u32 + 8 + (channel - 1) as u32 * 12;
    let chip = chip_name().map_err(TaskError::from)?;
    let mut cmd = Command::new("probe-rs");
    cmd.current_dir(FW)
        .args(["write", "b32"])
        .arg(format!("0x{address:08x}"))
        .arg(code.to_string())
        .args(["--chip", &chip]);
    add_configured_probe(&mut cmd);
    run(&mut cmd).map_err(TaskError::from)
}

fn hil(args: &[String]) -> Result<(), TaskError> {
    let _guard = BenchGuard::acquire(0)?;
    let mut boot_freeze = false;
    let mut enable_zero = false;
    let mut encoder_fsm = false;
    let mut safety = false;
    let mut dac_ramp = false;
    let mut calib = false;
    let mut secs = 2u64;
    let mut i = 0usize;
    while i < args.len() {
        match args[i].as_str() {
            "--boot-freeze" => boot_freeze = true,
            "--enable-zero" => enable_zero = true,
            "--encoder-fsm" => encoder_fsm = true,
            "--safety" => safety = true,
            "--dac-ramp" => dac_ramp = true,
            "--calib-test" => calib = true,
            "--secs" => {
                let Some(val) = args.get(i + 1) else {
                    return Err(TaskError::generic("--secs needs a value (1..60)".to_string()));
                };
                secs = val
                    .parse::<u64>()
                    .map_err(|_| TaskError::generic(format!("invalid --secs: `{val}`")))?
                    .clamp(1, 60);
                i += 1;
            }
            other => {
                return Err(TaskError::generic(format!(
                    "usage: cargo xtask hil [--boot-freeze] [--enable-zero] [--encoder-fsm] [--safety] [--dac-ramp] [--calib-test] [--secs <N>] (got `{other}`)"
                )))
            }
        }
        i += 1;
    }
    println!("HIL bench card (fixed test points, docs/instrumentation.md):");
    println!("  CH1 PA4/TP1  DAC1_OUT1 residual     0 A = 1.25 V (VREF+ = 2.5 V)");
    println!("  CH2 PA5/TP2  DAC1_OUT2 freeze       0 V normal / 2.49 V frozen");
    println!("  CH3 PB6      TP_SYNC_LOOP           20 kHz ISR envelope");
    println!("  CH4 PB7      TP_SYNC_FREEZE         frozen window");
    println!("  trigger: CH2 rising, single; start 10 ms/div, then 20 us/div for PWM");
    println!(
        "  capture: waits for the 1 s summary, then --secs more (default 2); reset stays live"
    );
    println!();

    let mut features = Vec::new();
    if boot_freeze {
        features.push("hil-boot-freeze");
    }
    if enable_zero {
        features.push("hil-enable-zero");
    }
    if encoder_fsm {
        features.push("hil-encoder-fsm");
    }
    if safety {
        features.push("hil-safety");
    }
    if dac_ramp {
        features.push("hil-dac-ramp");
    }
    if calib {
        features.push("hil-calib-test");
    }
    if features.is_empty() {
        cargo(&["build", "--release", "--locked"]).map_err(TaskError::from)?;
    } else {
        cargo(&[
            "build",
            "--release",
            "--locked",
            "--features",
            &features.join(","),
        ])
        .map_err(TaskError::from)?;
    }
    let chip = chip_name().map_err(TaskError::from)?;
    let elf = elf_path().map_err(TaskError::from)?;
    let log_dir = std::env::current_dir()
        .map_err(|e| TaskError::generic(format!("cannot get cwd: {e}")))?
        .join(".scratch")
        .join("hil");
    std::fs::create_dir_all(&log_dir)
        .map_err(|e| TaskError::generic(format!("cannot create {}: {e}", log_dir.display())))?;
    let log = log_dir.join("run.log");
    let _ = std::fs::remove_file(&log);
    println!("RTT log: {}", log.display());

    let mut cmd = Command::new("probe-rs");
    cmd.current_dir(FW)
        .arg("run")
        .arg("--no-catch-reset")
        .args(["--chip", &chip]);
    add_configured_probe(&mut cmd);
    cmd.arg("--target-output-file")
        .arg(&log)
        .arg(&elf)
        .stdout(Stdio::null())
        .stderr(Stdio::piped());
    let mut child = cmd.spawn().map_err(|e| {
        TaskError::generic(format!("无法启动 probe-rs（检查探针连接与 PATH）: {e}"))
    })?;
    let start = Instant::now();
    let mut early: Option<ExitStatus> = None;
    let mut saw_summary = false;
    while start.elapsed() < Duration::from_secs(25) {
        if let Ok(Some(status)) = child.try_wait() {
            early = Some(status);
            break;
        }
        if std::fs::read_to_string(&log)
            .map(|text| text.contains("current errors="))
            .unwrap_or(false)
        {
            saw_summary = true;
            break;
        }
        thread::sleep(Duration::from_millis(200));
    }
    if saw_summary {
        thread::sleep(Duration::from_secs(secs));
    }
    if early.is_none() {
        let _ = child.kill();
        let _ = child.wait();
    }
    println!(
        "hil: {} -> {}",
        if saw_summary {
            format!("summary seen, +{secs}s capture")
        } else {
            "no summary".to_string()
        },
        log.display()
    );
    if let Ok(text) = std::fs::read_to_string(&log) {
        let mut shown = 0usize;
        for line in text.lines().filter(|l| {
            l.contains("current errors=")
                || l.contains("adc0 ")
                || l.contains("=ok")
                || l.contains("pass")
                || l.contains("fail")
                || l.contains("calib ")
                || l.contains("fault")
        }) {
            println!("{line}");
            shown += 1;
            if shown >= 20 {
                break;
            }
        }
    }
    match early {
        Some(status) if !status.success() => Err(TaskError::generic(format!(
            "probe-rs run exited early ({status})"
        ))),
        _ if !saw_summary => Err(TaskError::generic(format!(
            "25 s 内未收到 `current errors=` 汇总行（日志：{}）",
            log.display()
        ))),
        _ => Ok(()),
    }
}

fn run_attached(cmd: &mut Command) -> Result<(), String> {
    let program = cmd.get_program().to_string_lossy().into_owned();
    let status = cmd
        .status()
        .map_err(|e| format!("cannot run `{program}`: {e}"))?;
    if status.success() || is_ctrl_c(status) {
        Ok(())
    } else {
        Err(format!("`{program}` failed ({status})"))
    }
}

fn is_ctrl_c(status: ExitStatus) -> bool {
    matches!(status.code(), Some(130) | Some(-1_073_741_510))
}

pub(crate) fn chip_name() -> Result<String, String> {
    let path = Path::new(FW).join(".cargo").join("config.toml");
    let src = std::fs::read_to_string(&path)
        .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    for line in src.lines() {
        if !line.trim_start().starts_with("runner") {
            continue;
        }
        if let Some(i) = line.find("--chip ") {
            if let Some(name) = line[i + 7..].split_whitespace().next() {
                return Ok(name.trim_matches('"').to_string());
            }
        }
    }
    Err(format!("no `--chip <name>` in {}", path.display()))
}

pub(crate) fn rustc_output(args: &[&str]) -> Result<String, String> {
    let out = Command::new("rustc")
        .args(args)
        .output()
        .map_err(|e| format!("cannot run rustc: {e}"))?;
    if !out.status.success() {
        return Err("rustc failed".to_string());
    }
    Ok(String::from_utf8_lossy(&out.stdout).into_owned())
}

pub(crate) fn host_triple() -> Result<String, String> {
    let verbose = rustc_output(&["-vV"])?;
    verbose
        .lines()
        .find_map(|l| l.strip_prefix("host: "))
        .map(str::to_string)
        .ok_or_else(|| "rustc -vV has no host line".to_string())
}

pub(crate) fn tool(dir: &Path, name: &str) -> Result<PathBuf, String> {
    let plain = dir.join(name);
    if plain.is_file() {
        return Ok(plain);
    }
    let exe = dir.join(format!("{name}.exe"));
    if exe.is_file() {
        return Ok(exe);
    }
    Err(format!(
        "{} not found (needs the `llvm-tools` component: rustup component add llvm-tools)",
        plain.display()
    ))
}

fn kib(n: u64) -> String {
    format!("{} KiB", n / 1024)
}

fn group(n: u64) -> String {
    let s = n.to_string();
    let mut out = String::with_capacity(s.len() + s.len() / 3);
    for (i, c) in s.chars().enumerate() {
        if i > 0 && (s.len() - i).is_multiple_of(3) {
            out.push(',');
        }
        out.push(c);
    }
    out
}
