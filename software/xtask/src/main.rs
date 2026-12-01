//! Repo entry point: `cargo xtask <cmd>`.
//!
//! Every build / check / size / flash action lives here so CLion, VS Code and
//! CI execute the same code path. No extra tools (just, make) are required.
//!
//! Commands: check build rel fmt fmt-check clippy test doc size flash rtt hil hil-bench
//!           dac arch audit stack hygiene tier help

mod checks;
mod elf_audit;
mod fs;
mod hil_bench;
mod hygiene;
mod tier;

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode, ExitStatus};

pub(crate) const FW: &str = "software/firmware";

/// 门禁工具自己的 workspace 根；`fmt-check`/`clippy` 也必须覆盖它。
pub(crate) const XTASK: &str = "software/xtask";

/// `bsp` 是独立 thumb crate，自带 `.cargo/config.toml`；`fmt`/`clippy` 也要覆盖它。
pub(crate) const BSP: &str = "software/bsp";

/// 一个独立 cargo workspace，以及它在验证类命令里的目标选择。
struct Workspace {
    dir: &'static str,
    /// `check` / `clippy` 的目标选择。
    lint_targets: &'static [&'static str],
    /// `doc` 的目标选择。
    doc_targets: &'static [&'static str],
}

/// 验证类命令（`check` / `clippy` / `doc` / `fmt` / `fmt-check`）的唯一覆盖面。
///
/// 每个命令都遍历整张表，新增 workspace 只改这里；覆盖面不会在命令之间分叉。
/// 产物类命令（`build` / `rel` / `size` / `flash` / `hil`）只针对 firmware。
const WORKSPACES: [Workspace; 4] = [
    // thumb bin，没有 lib：`--all-targets` 会拉需要 std 的测试装置。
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
    // no_std lib：同理只查 lib。
    Workspace {
        dir: BSP,
        lint_targets: &[],
        doc_targets: &[],
    },
];

fn main() -> ExitCode {
    let mut args = std::env::args().skip(1);
    let cmd = args.next().unwrap_or_else(|| "help".to_string());
    let rest: Vec<String> = args.collect();

    let result = match cmd.as_str() {
        "check" => each_workspace(|ws| cargo_in(ws.dir, "check", ws.lint_targets, &[], &[])),
        "build" => cargo(&["build", "--locked"]),
        "rel" | "release" => cargo(&["build", "--release", "--locked"]),
        "fmt" => each_workspace(|ws| fmt_in(ws.dir, &[])),
        "fmt-check" => each_workspace(|ws| fmt_in(ws.dir, &["--", "--check"])),
        // `-D warnings` 把文档与 clippy 提示一律升级为错误，测试目标同样拦。
        "clippy" => each_workspace(|ws| {
            cargo_in(ws.dir, "clippy", ws.lint_targets, &["-D", "warnings"], &[])
        }),
        // 根 workspace（host crate）的回归测试，不是 firmware；xtask 的检查器也要自测。
        "test" => cargo_in(".", "test", &["--workspace"], &[], &[])
            .and_then(|()| cargo_in(XTASK, "test", &[], &[], &[])),
        // 文档门禁：四个 workspace 的 rustdoc，任何警告即失败。
        "doc" => each_workspace(|ws| {
            cargo_in(
                ws.dir,
                "doc",
                &[&["--no-deps"], ws.doc_targets].concat(),
                &[],
                &[("RUSTDOCFLAGS", "-D warnings")],
            )
        }),
        "size" => size(),
        // `probe-rs run` comes from software/firmware/.cargo/config.toml (single source).
        "flash" => cargo(&["run", "--release", "--locked"]),
        "rtt" => rtt(&rest),
        // 台架主入口：编译 + 烧录 + 从复位开始抓 RTT，同时落一份日志。
        "hil" => hil(&rest),
        // 自动化实板 DWT 传感器：安全工况烧录 + 1 s 采数 + JSON 输出与硬约束判定。
        "hil-bench" => hil_bench::run(&rest),
        "dac" => dac(&rest),
        // 架构不变量（docs/software-architecture.md §9）的唯一实现在 checks.rs。
        "arch" if rest.is_empty() => checks::run(),
        "arch" => Err(format!(
            "`arch` takes no arguments (got {})",
            rest.join(" ")
        )),
        // 最终 Release ELF 审计：ISR 反汇编尺寸、基线对比、调用链禁用符号扫描。
        "audit" => elf_audit::run_audit(&rest),
        // ISR 栈深度门禁：-Z emit-stack-sizes 解析 .stack_sizes 与最坏累计栈消耗。
        "stack" => elf_audit::run_stack(&rest),
        // 协作卫生（docs/archive/agent-guardrails.md H2/H4/H5/H6）的唯一实现在 hygiene.rs。
        "hygiene" if rest.is_empty() => hygiene::run(),
        "hygiene" => Err(format!(
            "`hygiene` takes no arguments (got {})",
            rest.join(" ")
        )),
        // 分级门禁（H3）：Tier B 改动无 HIL 证据不得进 main。
        "tier" => tier::run(&rest),
        "help" | "-h" | "--help" => {
            help();
            Ok(())
        }
        other => {
            eprintln!("xtask: unknown command `{other}`");
            help();
            Err(String::new())
        }
    };

    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(msg) => {
            if !msg.is_empty() {
                eprintln!("xtask: {msg}");
            }
            ExitCode::FAILURE
        }
    }
}

/// `AGENTS.md` §2 对外承诺的十二条门禁子命令（H7 用来比对文档与分发器一致）。
pub(crate) const GATE_COMMANDS: [&str; 12] = [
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

fn help() {
    println!(
        "\
usage: cargo xtask <command> [args]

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
  flash       cargo run --release --locked (probe-rs runner from .cargo/config.toml)
  rtt         probe-rs attach --chip <chip from .cargo/config.toml> [args]
  hil [--boot-freeze] [--enable-zero] [--encoder-fsm] [--safety]
              build + flash + RTT from reset; log to .scratch/hil/run.log
              --boot-freeze holds TP2/PB7 high for 1 s at reset for probe capture
              --encoder-fsm drives EncoderMonitor with live + synthetic valid frames
              --safety logs the safe-off snapshot and marks nSLEEP->nFAULT on PB6
              --dac-ramp runs HR-804 (needs the J_SYNC jumper; else reports no correlation)
              --calib-test writes a calibration record into the older bank-2 slot
              --enable-zero sets MOE with zero vector (no motor; current-limited)
  hil-bench [--enable-zero] [--max-cycles <N>] [--timeout-secs <S>]
              automated safe-mode HIL sensor: flash + 1 s RTT capture -> JSON
              with DWT isr_last/isr_max/isr_overruns/calib_dropped; non-zero on fail
  dac <1|2> <code>
              hold DAC1 channel on the target (e.g. `dac 2 4095` for TP2)
  arch        architecture invariants, pure Rust (docs/software-
              architecture.md §9): I1 layer dependency matrix (contracts/algorithms/bsp),
              I2 unsafe whitelist, I3 no heap, I4 20 kHz ISR purity, I7 FSM owner
  audit [--save-baseline]
              final Release ELF audit: TIM1_UP_TIM16 disasm/size, baseline delta,
              transitive ISR call-graph scan for banned symbols (core::fmt, defmt,
              __rust_alloc, soft-float __aeabi_, panic paths)
  stack [--max-bytes <N>]
              ISR stack-depth gate via `-Z emit-stack-sizes` + `.stack_sizes`
              worst-case call-chain check (default threshold <= 256 B)
  hygiene     collaboration & control-doc checks (docs/archive/agent-guardrails.md):
              H2 TODO(owner, trigger), H4 file tree, H5 comment markers,
              H6 module registry, H7 control-doc links/paths/command sync
  tier [base] H3 tier gate: code/config changes under Tier B paths vs `base`
              (default origin/main or $TIER_BASE) require a NEW `HIL: PASS`
              line added in `base...HEAD` of .scratch/handoff.md"
    );
}

/// firmware 产物类命令（build / rel / run）；调用方自己带 `--locked`。
pub(crate) fn cargo(args: &[&str]) -> Result<(), String> {
    let mut cmd = Command::new("cargo");
    cmd.current_dir(FW).args(args);
    run(&mut cmd)
}

/// 按 [`WORKSPACES`] 顺序执行，遇到第一个失败即停。
fn each_workspace(f: impl Fn(&Workspace) -> Result<(), String>) -> Result<(), String> {
    WORKSPACES.iter().try_for_each(|ws| {
        println!("xtask: [{}]", ws.dir);
        f(ws)
    })
}

/// 在 `dir` 里跑 `cargo <sub> --locked <targets> [-- <tail>]`。
///
/// `--locked` 让每个 workspace 都按入库的 `Cargo.lock` 解析依赖：lock 过期或缺失即失败，
/// 而不是悄悄换一套依赖版本通过门禁。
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

/// `cargo fmt` 不解析依赖，没有 `--locked`。
fn fmt_in(dir: &str, tail: &[&str]) -> Result<(), String> {
    let mut cmd = Command::new("cargo");
    cmd.current_dir(dir).args(["fmt", "--all"]).args(tail);
    run(&mut cmd)
}

fn run(cmd: &mut Command) -> Result<(), String> {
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

/// Release ELF 路径：从 `cargo metadata` 读目标目录、bin 名，从
/// `software/firmware/.cargo/config.toml` 读目标三元组。改包名/文件名不再改 xtask。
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

/// 找 `"kind":["bin"]` 后面的 `"name"`；`custom-build` 的 `crate_types` 也含
/// `"bin"`，所以先检查 `kind` 与 `"bin"` 之间只有 JSON 标点。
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

    let flash = flash_len()?;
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
    if image > flash {
        return Err(format!(
            "image exceeds the {} region by {} B",
            kib(flash),
            group(image - flash)
        ));
    }
    Ok(())
}

fn flash_len() -> Result<u64, String> {
    let path = Path::new(FW).join("memory.x");
    let src = std::fs::read_to_string(&path)
        .map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    for line in src.lines() {
        if !line.trim_start().starts_with("FLASH") {
            continue;
        }
        let Some(idx) = line.find("LENGTH") else {
            continue;
        };
        let digits: String = line[idx..]
            .chars()
            .skip_while(|c| !c.is_ascii_digit())
            .take_while(|c| c.is_ascii_digit())
            .collect();
        if let Ok(k) = digits.parse::<u64>() {
            return Ok(k * 1024);
        }
    }
    Err("no FLASH ... LENGTH = <n>K line in software/firmware/memory.x".to_string())
}

fn rtt(rest: &[String]) -> Result<(), String> {
    cargo(&["build", "--release", "--locked"])?;
    let chip = chip_name()?;
    // probe-rs attach wants the ELF (for defmt symbol decoding), and paths are
    // resolved from the firmware dir, same as the `flash` runner.
    let elf = elf_path()?;
    let mut cmd = Command::new("probe-rs");
    cmd.current_dir(FW).arg("attach").args(["--chip", &chip]);
    add_configured_probe(&mut cmd);
    cmd.arg(&elf).args(rest);
    run_attached(&mut cmd)
}

/// 读 `.embeddedskills/config.json` 的 `probe-rs.probe`；多探针时不允许交互猜测。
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

/// Hold a DAC1 channel for bench measurement; no firmware rebuild/reset.
///
/// DAC1 DHR12R1 = 0x5000_0808, DHR12R2 = 0x5000_0814 (G474).
fn dac(args: &[String]) -> Result<(), String> {
    if args.len() != 2 {
        return Err("usage: cargo xtask dac <1|2> <0..4095>".to_string());
    }
    let channel = match args[0].as_str() {
        "1" => 1usize,
        "2" => 2usize,
        _ => return Err("DAC channel must be 1 or 2".to_string()),
    };
    let code: u16 = args[1]
        .parse()
        .map_err(|_| "DAC code must be an integer 0..4095".to_string())?;
    if code > 4095 {
        return Err("DAC code must be 0..4095".to_string());
    }
    let address = 0x5000_0800u32 + 8 + (channel - 1) as u32 * 12;
    let chip = chip_name()?;
    let mut cmd = Command::new("probe-rs");
    cmd.current_dir(FW)
        .args(["write", "b32"])
        .arg(format!("0x{address:08x}"))
        .arg(code.to_string())
        .args(["--chip", &chip]);
    add_configured_probe(&mut cmd);
    run(&mut cmd)
}

/// 台架主入口：release 构型 + 烧录 + 从复位开始抓 RTT，并落盘。
///
/// `probe-rs run` 同时完成 flash 和 RTT，避免“先 flash、再 attach，启动日志已丢”的
/// 常见操作失误。固定测试点只认 `docs/instrumentation.md`，本命令不引入新探针。
fn hil(args: &[String]) -> Result<(), String> {
    let mut boot_freeze = false;
    let mut enable_zero = false;
    let mut encoder_fsm = false;
    let mut safety = false;
    let mut dac_ramp = false;
    let mut calib = false;
    for arg in args {
        match arg.as_str() {
            "--boot-freeze" => boot_freeze = true,
            "--enable-zero" => enable_zero = true,
            "--encoder-fsm" => encoder_fsm = true,
            "--safety" => safety = true,
            "--dac-ramp" => dac_ramp = true,
            "--calib-test" => calib = true,
            _ => {
                return Err(
                    "usage: cargo xtask hil [--boot-freeze] [--enable-zero] [--encoder-fsm] [--safety] [--dac-ramp] [--calib-test]"
                        .to_string(),
                )
            }
        }
    }
    println!("HIL bench card (fixed test points, docs/instrumentation.md):");
    println!("  CH1 PA4/TP1  DAC1_OUT1 residual     0 A = 1.25 V (VREF+ = 2.5 V)");
    println!("  CH2 PA5/TP2  DAC1_OUT2 freeze       0 V normal / 2.49 V frozen");
    println!("  CH3 PB6      TP_SYNC_LOOP           20 kHz ISR envelope");
    println!("  CH4 PB7      TP_SYNC_FREEZE         frozen window");
    println!("  trigger: CH2 rising, single; start 10 ms/div, then 20 us/div for PWM");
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
        cargo(&["build", "--release", "--locked"])?;
    } else {
        cargo(&[
            "build",
            "--release",
            "--locked",
            "--features",
            &features.join(","),
        ])?;
    }
    let chip = chip_name()?;
    let elf = elf_path()?;
    let log_dir = std::env::current_dir()
        .map_err(|e| format!("cannot get cwd: {e}"))?
        .join(".scratch")
        .join("hil");
    std::fs::create_dir_all(&log_dir)
        .map_err(|e| format!("cannot create {}: {e}", log_dir.display()))?;
    let log = log_dir.join("run.log");
    println!("RTT log: {}", log.display());

    let mut cmd = Command::new("probe-rs");
    cmd.current_dir(FW).arg("run").args(["--chip", &chip]);
    add_configured_probe(&mut cmd);
    cmd.arg("--target-output-file").arg(&log).arg(&elf);
    run_attached(&mut cmd)
}

/// RTT 会话以 Ctrl+C 结束；Windows 返回 `STATUS_CONTROL_C_EXIT`，Unix 返回 130。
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

/// Reads the probe-rs chip name out of the firmware runner, so the chip name
/// exists in exactly one place.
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
