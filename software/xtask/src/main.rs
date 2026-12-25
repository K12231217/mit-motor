//! Repo entry point: `cargo xtask <cmd>`. One code path for IDEs, agents and CI.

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
mod support;
mod tier;

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode, ExitStatus, Stdio};
use std::thread;
use std::time::{Duration, Instant};

use crate::bench_guard::BenchGuard;
use crate::policy::{parse_json, Json};

pub(crate) const FW: &str = "software/firmware";
pub(crate) const XTASK: &str = "software/xtask";
pub(crate) const BSP: &str = "software/bsp";

pub(crate) const EXIT_CIRCUIT_SCOPE: u8 = 42;
pub(crate) const EXIT_CIRCUIT_REPEAT: u8 = 43;
pub(crate) const EXIT_CONSTITUTIONAL: u8 = 44;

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

pub(crate) struct Workspace {
    pub(crate) dir: &'static str,
    lint_targets: &'static [&'static str],
    doc_targets: &'static [&'static str],
}

pub(crate) const WORKSPACES: [Workspace; 4] = [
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

/// Gate subcommands exposed by `cargo xtask help` (unit-tested against `HELP`).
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

fn no_args(
    cmd: &'static str,
    rest: &[String],
    f: impl FnOnce() -> Result<(), String>,
) -> Result<(), TaskError> {
    if !rest.is_empty() {
        return Err(TaskError::generic(format!(
            "`{cmd}` takes no arguments (got {})",
            rest.join(" ")
        )));
    }
    f().map_err(TaskError::from)
}

pub(crate) fn dispatch(cmd: &str, rest: &[String]) -> Result<(), TaskError> {
    let text = |r: Result<(), String>| r.map_err(TaskError::from);
    match cmd {
        "check" => text(each_workspace(|ws| {
            cargo_in(ws.dir, "check", ws.lint_targets, &[], &[])
        })),
        "build" => text(cargo(&["build", "--locked"])),
        "rel" | "release" => text(cargo(&["build", "--release", "--locked"])),
        "fmt" => text(each_workspace(|ws| fmt_in(ws.dir, &[]))),
        "fmt-check" => text(each_workspace(|ws| fmt_in(ws.dir, &["--", "--check"]))),
        "clippy" => text(each_workspace(|ws| {
            cargo_in(ws.dir, "clippy", ws.lint_targets, &["-D", "warnings"], &[])
        })),
        "test" => text(
            cargo_in(".", "test", &["--workspace"], &[], &[])
                .and_then(|()| cargo_in(XTASK, "test", &[], &[], &[])),
        ),
        "doc" => text(each_workspace(|ws| {
            cargo_in(
                ws.dir,
                "doc",
                &[&["--no-deps"], ws.doc_targets].concat(),
                &[],
                &[("RUSTDOCFLAGS", "-D warnings")],
            )
        })),
        "size" => text(size()),
        "flash" => flash(),
        "rtt" => rtt(rest),
        "hil" => hil(rest),
        "bench" | "hil-bench" => hil_bench::run(rest),
        "recover" => recover(rest),
        "dac" => dac(rest),
        "arch" => no_args("arch", rest, checks::run),
        "audit" => text(elf_audit::run_audit(rest)),
        "stack" => text(elf_audit::run_stack(rest)),
        "hygiene" => no_args("hygiene", rest, hygiene::run),
        "tier" => text(tier::run(rest)),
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

/// Full software gate (no hardware): four workspaces, host tests, ELF/crate audit, stack, hygiene, tier.
fn verify(rest: &[String]) -> Result<(), TaskError> {
    let mut steps: Vec<(&str, Vec<String>)> = [
        "fmt-check",
        "check",
        "clippy",
        "rel",
        "size",
        "test",
        "doc",
        "arch",
    ]
    .iter()
    .map(|cmd| (*cmd, vec![]))
    .collect();
    for gate in ["audit", "stack"] {
        steps.push((gate, vec![]));
        for krate in ["foc-fast-core", "algorithms", "motor-safety"] {
            steps.push((gate, vec!["--crate".to_string(), krate.to_string()]));
        }
    }
    steps.push(("hygiene", vec![]));
    steps.push(("tier", rest.to_vec()));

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

const HELP: &str = "\
usage: cargo xtask <command> [args]

  verify [tier-args]          all gates: fmt-check, check, clippy, rel, size, test, doc, arch,
                              audit/stack (firmware + 3 crates), hygiene, tier
  sandbox-check --allow <path>... [--base <ref>] [--max-retries <2|3>] [--crate <c>]
                              prod sandbox gate + circuit breaker (42 scope/Tier, 43 repeats)
  circuit-reset               clear .scratch/circuit-state.json (Adjudicator / human only)
  orchestrate <full|explore|probe|green> [...]
                              probe -> blind exploration -> contract freeze -> clean prod -> verify
  scope-check --mode <prod|explore|probe|adjudicator|merge> [--base <ref>] [--allow <p>]...
                              [--committed-only] [--allow-constitutional] (exit 42)
  check | build | rel | fmt | fmt-check | clippy | test | doc
                              four-workspace cargo gates (firmware + root + xtask + bsp)
  size                        release ELF sections and flash image vs memory.x FLASH
  arch                        I1 deps, I2 unsafe, I3 fresh no-heap, I4 ISR purity, I7 FSM owner,
                              I8 no #[allow], I9 no static mut/dyn, I10 silicon guards
  audit [--crate <c>] [--save-baseline] [--json]
                              banned symbols, indirect calls, quotas (release ELF or crate obj)
  stack [--crate <c>] [--max-bytes <N>] [--json]
                              -Z emit-stack-sizes worst-case chain and per-symbol quotas
  hygiene                     H2 TODO(owner, trigger), H5 comments, H6 registry, H7 control docs,
                              H8 iron plates, H9 single pin-table source
  tier [base] [--committed-only]
                              H3 hardware-linked Tier B bound to structured bench-receipt.json
  bench | hil-bench [--enable-zero] [--max-cycles <N>] [--timeout-secs <S>] [--lock-wait-secs <S>]
                              guarded real-board bench -> .scratch/hil/bench-receipt.json
  flash | rtt | recover [--no-reset] | hil [--enable-zero] [--secs <N>] | dac <1|2> <code>
                              guarded probe-rs hardware access (board mutex + role check)";

fn help() {
    debug_assert!(GATE_COMMANDS.iter().all(|command| {
        HELP.split(|c: char| !(c.is_ascii_alphanumeric() || c == '-'))
            .any(|token| token == *command)
    }));
    println!("{HELP}");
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
    finish(cmd, false)
}

fn run_attached(cmd: &mut Command) -> Result<(), String> {
    finish(cmd, true)
}

/// Run a child; `accept_ctrl_c` lets interactive attach treat Ctrl-C as a clean exit.
fn finish(cmd: &mut Command, accept_ctrl_c: bool) -> Result<(), String> {
    let program = cmd.get_program().to_string_lossy().into_owned();
    let status = cmd
        .status()
        .map_err(|e| format!("cannot run `{program}`: {e}"))?;
    if status.success() || (accept_ctrl_c && is_ctrl_c(status)) {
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
    let meta = parse_json(&String::from_utf8_lossy(&out.stdout))
        .map_err(|e| format!("cargo metadata: invalid JSON: {e}"))?;
    let target_dir = meta
        .get("target_directory")
        .and_then(Json::as_str)
        .ok_or_else(|| "cargo metadata: no target_directory".to_string())?;
    let bin =
        first_bin_name(&meta).ok_or_else(|| "cargo metadata: no [[bin]] target".to_string())?;
    Ok(PathBuf::from(target_dir)
        .join(build_target()?)
        .join("release")
        .join(bin))
}

fn first_bin_name(meta: &Json) -> Option<&str> {
    meta.get("packages")?.as_array()?.iter().find_map(|pkg| {
        pkg.get("targets")?.as_array()?.iter().find_map(|target| {
            let is_bin = target
                .get("kind")
                .and_then(Json::as_array)
                .is_some_and(|k| k.iter().any(|k| k.as_str() == Some("bin")));
            is_bin
                .then(|| target.get("name").and_then(Json::as_str))
                .flatten()
        })
    })
}

/// Sole reader of `software/firmware/.cargo/config.toml` (target and runner both come from it).
fn firmware_config() -> Result<(PathBuf, String), String> {
    let path = Path::new(FW).join(".cargo").join("config.toml");
    let src = std::fs::read_to_string(&path)
        .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    Ok((path, src))
}

fn build_target() -> Result<String, String> {
    let (path, src) = firmware_config()?;
    src.lines()
        .find_map(|line| {
            line.trim()
                .strip_prefix("target =")
                .map(|v| v.trim().trim_matches('"').to_string())
        })
        .ok_or_else(|| format!("no `target = ...` in {}", path.display()))
}

fn size() -> Result<(), String> {
    cargo(&["build", "--release", "--locked"])?;
    let elf = elf_path()?;
    let elf = elf
        .to_str()
        .ok_or_else(|| format!("non-UTF-8 path: {}", elf.display()))?;
    let bin = llvm_bin_dir()?;
    let (llvm_size, objcopy, objdump, nm) = (
        tool(&bin, "llvm-size")?,
        tool(&bin, "llvm-objcopy")?,
        tool(&bin, "llvm-objdump")?,
        tool(&bin, "llvm-nm")?,
    );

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
        if let (Some(name), Some(size)) = (it.next(), it.next()) {
            if matches!(name, ".text" | ".rodata" | ".data" | ".bss") {
                if let Ok(n) = size.parse::<u64>() {
                    sections.insert(name.to_string(), n);
                }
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

    // `.ccmram` VMA lives in CCM-SRAM while its LMA is in FLASH: `objcopy -O binary` follows the
    // LMA, so the image must cover that payload even when `.text` shrinks by VMA.
    let header = Command::new(&objdump)
        .args(["-h", elf])
        .output()
        .map_err(|e| format!("cannot run {}: {e}", objdump.display()))?;
    if !header.status.success() {
        return Err("llvm-objdump -h failed".to_string());
    }
    let mut ccmram: Option<(u64, u64, u64)> = None;
    for line in String::from_utf8_lossy(&header.stdout).lines() {
        let mut it = line.split_whitespace();
        let (Some(_), Some(name), Some(size), Some(vma), Some(lma)) =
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
    let (ccm_vma, ccm_lma, ccm_size) = ccmram.ok_or_else(|| {
        "missing `.ccmram` section in release ELF (20 kHz hot path regressed out of CCM-SRAM)"
            .to_string()
    })?;
    let pct = |n: u64| 100.0 * n as f64 / flash as f64;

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
        100.0 * ccm_size as f64 / ccm_len as f64,
        kib(ccm_len)
    );
    if image > flash {
        print_top_flash_symbols(&nm, elf, 10);
        return Err(format!(
            "image exceeds the {} region by {} B",
            kib(flash),
            group(image - flash)
        ));
    }
    let failures = [
        (ccm_size < 2_000, format!(".ccmram ({} B) is smaller than 2000 B floor (hot path regressed to Flash)", group(ccm_size))),
        (ccm_size > ccm_len, format!(".ccmram ({}) exceeds the {} CCM-SRAM region", group(ccm_size), kib(ccm_len))),
        (ccm_vma != ccm_origin, format!(".ccmram vma 0x{ccm_vma:08x} must start at CCMRAM origin 0x{ccm_origin:08x}")),
        (
            ccm_vma % 4 != 0 || ccm_lma % 4 != 0 || ccm_size % 4 != 0,
            format!(".ccmram vma=0x{ccm_vma:08x} lma=0x{ccm_lma:08x} size={ccm_size} must be 4-byte aligned for word copy"),
        ),
        (
            ccm_vma + ccm_size > ccm_origin + ccm_len,
            format!(".ccmram vma 0x{ccm_vma:08x}+{} B is outside CCM-SRAM 0x{ccm_origin:08x}+{} B", group(ccm_size), group(ccm_len)),
        ),
        (
            ccm_lma < flash_origin || ccm_lma + ccm_size > flash_origin + flash,
            format!(".ccmram lma 0x{ccm_lma:08x}+{} B is outside FLASH 0x{flash_origin:08x}+{} B", group(ccm_size), group(flash)),
        ),
    ];
    for (bad, message) in failures {
        if bad {
            return Err(message);
        }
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

fn print_top_flash_symbols(nm: &Path, elf: &str, limit: usize) {
    let Ok(out) = Command::new(nm)
        .args([
            "-S",
            "--size-sort",
            "--reverse-sort",
            "--defined-only",
            "--demangle",
            elf,
        ])
        .output()
    else {
        return;
    };
    if !out.status.success() {
        return;
    }
    let rows = parse_top_flash_symbols(&String::from_utf8_lossy(&out.stdout), limit);
    if rows.is_empty() {
        return;
    }
    println!();
    println!("top {} flash symbols (for budget attribution):", rows.len());
    for (bytes, kind, name) in rows {
        println!("  {:>7} B  [{kind}]  {name}", group(bytes));
    }
}

/// Extract the largest Flash-resident symbols from `llvm-nm -S --size-sort --reverse-sort`.
fn parse_top_flash_symbols(nm_text: &str, limit: usize) -> Vec<(u64, String, String)> {
    let mut rows = Vec::new();
    for line in nm_text.lines() {
        let mut it = line.split_whitespace();
        let (Some(_addr), Some(size_hex), Some(kind)) = (it.next(), it.next(), it.next()) else {
            continue;
        };
        if !matches!(kind, "T" | "t" | "R" | "r" | "D" | "d" | "W" | "w") {
            continue;
        }
        let Ok(size) = u64::from_str_radix(size_hex, 16) else {
            continue;
        };
        if size == 0 {
            continue;
        }
        let rest = it.collect::<Vec<_>>().join(" ");
        if rest.is_empty() {
            continue;
        }
        let clean = policy::strip_rust_hash(&rest).to_string();
        rows.push((size, kind.to_string(), clean));
        if rows.len() >= limit {
            break;
        }
    }
    rows
}

/// `(ORIGIN, LENGTH)` of a `memory.x` region.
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
        // Avoid `FLASH` matching `FLASH_BANK2`.
        if !rest.starts_with(|c: char| c.is_whitespace() || c == ':') {
            continue;
        }
        return Ok((memory_value(rest, "ORIGIN")?, memory_value(rest, "LENGTH")?));
    }
    Err(format!("no `{name}` region in {}", path.display()))
}

fn memory_value(text: &str, key: &str) -> Result<u64, String> {
    let after = &text[text
        .find(key)
        .ok_or_else(|| format!("memory region missing `{key}`: {text}"))?
        + key.len()..];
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
    let mult = match token.chars().last() {
        Some('K' | 'k') => 1024,
        Some('M' | 'm') => 1024 * 1024,
        _ => 1,
    };
    Ok(n * mult)
}

fn flash() -> Result<(), TaskError> {
    let _guard = BenchGuard::acquire(0)?;
    cargo(&["build", "--release", "--locked"])?;
    let chip = chip_name()?;
    let elf = elf_path()?;
    let mut cmd = Command::new("probe-rs");
    cmd.current_dir(FW)
        .args(["run", "--no-catch-reset"])
        .args(["--chip", &chip])
        .arg(&elf);
    add_configured_probe(&mut cmd);
    run_attached(&mut cmd).map_err(TaskError::from)
}

fn rtt(rest: &[String]) -> Result<(), TaskError> {
    let _guard = BenchGuard::acquire(0)?;
    cargo(&["build", "--release", "--locked"])?;
    let chip = chip_name()?;
    let elf = elf_path()?;
    let mut cmd = Command::new("probe-rs");
    cmd.current_dir(FW)
        .args(["attach", "--no-catch-reset"])
        .args(["--chip", &chip]);
    add_configured_probe(&mut cmd);
    cmd.arg(&elf).args(rest);
    run_attached(&mut cmd).map_err(TaskError::from)
}

fn configured_probe() -> Option<String> {
    let text = std::fs::read_to_string(".embeddedskills/config.json").ok()?;
    let after_key = &text[text.find("\"probe\"")? + "\"probe\"".len()..];
    let value = after_key[after_key.find(':')? + 1..]
        .trim_start()
        .strip_prefix('"')?;
    let probe = &value[..value.find('"')?];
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

fn probe_b32(chip: &str, verb: &str, values: &[String], address: u32) -> Result<String, String> {
    let mut cmd = Command::new("probe-rs");
    cmd.args([verb, "b32"])
        .args(values)
        .args(["--chip", chip])
        .stdout(Stdio::piped())
        .stderr(Stdio::piped());
    add_configured_probe(&mut cmd);
    let out = cmd
        .output()
        .map_err(|e| format!("probe-rs {verb} 启动失败: {e}"))?;
    if !out.status.success() {
        return Err(format!(
            "probe-rs {verb} 0x{address:08x} 失败: {}",
            String::from_utf8_lossy(&out.stderr).trim()
        ));
    }
    Ok(String::from_utf8_lossy(&out.stdout).into_owned())
}

fn probe_read_u32(chip: &str, address: u32) -> Result<u32, String> {
    let text = probe_b32(
        chip,
        "read",
        &[format!("0x{address:08x}"), "1".to_string()],
        address,
    )?;
    let token = text
        .split_whitespace()
        .next()
        .ok_or_else(|| format!("probe-rs read 0x{address:08x} 无输出"))?;
    u32::from_str_radix(token.trim_start_matches("0x"), 16)
        .map_err(|e| format!("无法解析 probe-rs 输出 `{token}`: {e}"))
}

fn probe_write_u32(chip: &str, address: u32, value: u32) -> Result<(), String> {
    probe_b32(
        chip,
        "write",
        &[format!("0x{address:08x}"), format!("0x{value:08x}")],
        address,
    )
    .map(|_| ())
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
    let chip = chip_name()?;
    let cleared = clear_reset_vector_catch(&chip)?;
    println!(
        "recover: DEMCR.VC_CORERESET {}",
        if cleared { "cleared" } else { "already clear" }
    );
    if reset {
        let mut cmd = Command::new("probe-rs");
        cmd.args(["reset", "--chip", &chip]).stdout(Stdio::null());
        add_configured_probe(&mut cmd);
        run(&mut cmd)?;
        println!("recover: target reset released");
    }
    let dhcsr = probe_read_u32(&chip, DHCSR)?;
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
        "1" => 1u32,
        "2" => 2u32,
        _ => return Err(TaskError::generic("DAC channel must be 1 or 2".to_string())),
    };
    let code: u16 = args[1]
        .parse()
        .map_err(|_| TaskError::generic("DAC code must be an integer 0..4095".to_string()))?;
    if code > 4095 {
        return Err(TaskError::generic("DAC code must be 0..4095".to_string()));
    }
    let address = 0x5000_0800u32 + 8 + (channel - 1) * 12;
    let chip = chip_name()?;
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
    let (mut enable_zero, mut secs) = (false, 2u64);
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--enable-zero" => enable_zero = true,
            "--secs" => {
                let Some(val) = args.get(i + 1) else {
                    return Err(TaskError::generic(
                        "--secs needs a value (1..60)".to_string(),
                    ));
                };
                secs = val
                    .parse::<u64>()
                    .map_err(|_| TaskError::generic(format!("invalid --secs: `{val}`")))?
                    .clamp(1, 60);
                i += 1;
            }
            other => {
                return Err(TaskError::generic(format!(
                    "usage: cargo xtask hil [--enable-zero] [--secs <N>] (got `{other}`)"
                )))
            }
        }
        i += 1;
    }
    println!("HIL bench card (fixed test points):");
    println!("  CH1 PA4/TP1  DAC1_OUT1 residual     0 A = 1.25 V (VREF+ = 2.5 V)");
    println!("  CH2 PA5/TP2  DAC1_OUT2 freeze       0 V normal / 2.49 V frozen");
    println!("  CH3 PB6      TP_SYNC_LOOP           20 kHz ISR envelope");
    println!("  CH4 PB7      TP_SYNC_FREEZE         frozen window");
    println!("  trigger: CH2 rising, single; start 10 ms/div, then 20 us/div for PWM");
    println!(
        "  capture: waits for the 1 s summary, then --secs more (default 2); reset stays live\n"
    );

    let mut build = vec!["build", "--release", "--locked"];
    if enable_zero {
        build.extend(["--features", "hil-enable-zero"]);
    }
    cargo(&build)?;
    let chip = chip_name()?;
    let elf = elf_path()?;
    let log_dir = scratch_hil_dir()?;
    let log = log_dir.join("run.log");
    let _ = std::fs::remove_file(&log);
    println!("RTT log: {}", log.display());

    let mut child = probe_run_cmd(&chip, &log, &elf).spawn().map_err(|e| {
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
        if std::fs::read_to_string(&log).is_ok_and(|text| text.contains("current errors=")) {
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
        for line in text
            .lines()
            .filter(|l| {
                [
                    "current errors=",
                    "adc0 ",
                    "=ok",
                    "pass",
                    "fail",
                    "calib ",
                    "fault",
                ]
                .iter()
                .any(|n| l.contains(n))
            })
            .take(20)
        {
            println!("{line}");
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

fn is_ctrl_c(status: ExitStatus) -> bool {
    matches!(status.code(), Some(130) | Some(-1_073_741_510))
}

pub(crate) fn chip_name() -> Result<String, String> {
    let (path, src) = firmware_config()?;
    src.lines()
        .filter(|line| line.trim_start().starts_with("runner"))
        .find_map(|line| line.find("--chip ").map(|i| &line[i + 7..]))
        .and_then(|rest| rest.split_whitespace().next())
        .map(|name| name.trim_matches('"').to_string())
        .ok_or_else(|| format!("no `--chip <name>` in {}", path.display()))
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
    rustc_output(&["-vV"])?
        .lines()
        .find_map(|l| l.strip_prefix("host: ").map(str::to_string))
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

pub(crate) fn llvm_bin_dir() -> Result<PathBuf, String> {
    let host = host_triple()?;
    let sysroot = rustc_output(&["--print", "sysroot"])?;
    Ok(PathBuf::from(sysroot.trim())
        .join("lib")
        .join("rustlib")
        .join(host.trim())
        .join("bin"))
}

pub(crate) fn llvm_tool(name: &str) -> Result<PathBuf, String> {
    tool(&llvm_bin_dir()?, name)
}

/// Repo root: `CARGO_MANIFEST_DIR` is `software/xtask`.
pub(crate) fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .map(Path::to_path_buf)
        .unwrap_or_else(|| PathBuf::from("."))
}

/// The one `probe-rs run --no-catch-reset` shape (RTT to `log`, stdout silent).
pub(crate) fn probe_run_cmd(chip: &str, log: &Path, elf: &Path) -> Command {
    let mut cmd = Command::new("probe-rs");
    cmd.current_dir(FW)
        .args(["run", "--no-catch-reset"])
        .args(["--chip", chip]);
    add_configured_probe(&mut cmd);
    cmd.arg("--target-output-file")
        .arg(log)
        .arg(elf)
        .stdout(Stdio::null())
        .stderr(Stdio::piped());
    cmd
}

/// `.scratch/hil` log directory (created on demand).
pub(crate) fn scratch_hil_dir() -> Result<PathBuf, String> {
    let dir = std::env::current_dir()
        .map_err(|e| format!("cannot get cwd: {e}"))?
        .join(".scratch")
        .join("hil");
    std::fs::create_dir_all(&dir).map_err(|e| format!("cannot create {}: {e}", dir.display()))?;
    Ok(dir)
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

#[cfg(test)]
mod tests {
    use super::{parse_top_flash_symbols, GATE_COMMANDS, HELP};

    #[test]
    fn help_lists_every_gate_command() {
        for command in GATE_COMMANDS {
            assert!(
                HELP.split(|c: char| !(c.is_ascii_alphanumeric() || c == '-'))
                    .any(|token| token == command),
                "HELP missing gate command `{command}`"
            );
        }
    }

    #[test]
    fn top_flash_symbols_skips_bss_and_strips_rust_hash() {
        let nm = "\
20014000 00003020 b main::trace::BLACKBOX::h553df1df3e4fd382
08001000 000009a4 t main::app::run_fast_step::hcccc647266431c1a
08002000 00000400 R core::fmt::float::DEC_TABLE
08003000 00000000 T zero_sized
";
        let rows = parse_top_flash_symbols(nm, 2);
        assert_eq!(rows.len(), 2);
        assert_eq!(
            rows[0],
            (
                0x09a4,
                "t".to_string(),
                "main::app::run_fast_step".to_string()
            )
        );
        assert_eq!(
            rows[1],
            (
                0x0400,
                "R".to_string(),
                "core::fmt::float::DEC_TABLE".to_string()
            )
        );
    }
}
