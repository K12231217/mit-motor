//! Final release ELF and standalone-crate target audit (`audit` / `stack`).
//!
//! Reuses the toolchain's `llvm-objdump` / `llvm-nm` / `llvm-readobj` (zero external crates):
//! - `audit`: banned symbols (`core::fmt`, `defmt`, allocators, soft-float, soft-int-div, panic
//!   paths), banned real-time/trap instructions (`cpsid`, `wfi`, `wfe`, `udf`, `bkpt`), indirect
//!   calls, `governance/quotas.json` size/instruction quotas, CCM/Flash placement, vector table and
//!   `sin_cos` ordering.
//! - `stack`: `-Z emit-stack-sizes` worst-case chain and per-symbol stack quotas.

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::path::{Path, PathBuf};
use std::process::Command;

use crate::policy::{normalize_demangled_symbol, strip_rust_hash, Quotas, SymbolQuota};
use crate::support::{capture, jarray, jobject, jstr};
use crate::{cargo, elf_path, llvm_bin_dir, rustc_output, tool, FW};

const ISR_ENTRY: &str = "TIM1_UP_TIM16";
const AUDIT_BASELINE_PATH: &str = ".scratch/audit-baseline.txt";
const AUDIT_DISASM_PATH: &str = ".scratch/audit-isr.asm";
const STACK_TARGET_SUBDIR: &str = "target/stack-sizes";
const CRATE_AUDIT_TARGET_DIR: &str = "target/audit-crate";
const CRATE_STACK_TARGET_DIR: &str = "target/stack-crate";
const ALLOWED_AUDIT_CRATES: [&str; 3] = ["foc-fast-core", "algorithms", "motor-safety"];
const CRATE_QUOTA_PREFIXES: [&str; 3] = ["algorithms::", "foc_fast_core::", "motor_safety::"];
/// Measured on fe3a1ee against the final Release ELF: only `Pwm::coast` has DWARF inline evidence;
/// `Trace::dac_codes` and `Trace::freeze_level` are trimmed because the default firmware never
/// calls them. All three still define symbols in the rlibs, so their size quotas stay enforced
/// whenever emitted; requiring standalone presence in the firmware ELF would be a false FAIL.
const ABSENT_FIRMWARE_QUOTA_PREFIXES: [&str; 3] = [
    "bsp::motor::bus_pwm::Pwm::coast",
    "bsp::motor::service_trace::Trace::dac_codes",
    "bsp::motor::service_trace::Trace::freeze_level",
];
const UNRESOLVED_VENEER_PREFIX: &str = "__ccmram_audit_unresolved_veneer_";

const FLASH_BANK1_START: u64 = 0x0800_0000;
const FLASH_BANK1_END: u64 = 0x0801_0000;
const CCMRAM_START: u64 = 0x1000_0000;
const CCMRAM_END: u64 = 0x1000_8000;
const SRAM2_START: u64 = 0x2001_4000;
const SRAM2_END: u64 = 0x2001_8000;

#[derive(Clone, Debug, PartialEq, Eq)]
struct FnInfo {
    addr: u64,
    mangled: String,
    demangled: String,
    size_bytes: u64,
    insns: usize,
    callees: BTreeSet<String>,
    indirect_calls: usize,
    banned_insns: BTreeSet<String>,
    /// Linker long-branch veneer target (`movw/movt r12; bx r12`), Thumb bit preserved.
    veneer_target: Option<u64>,
    veneer_target_sym: Option<String>,
    disasm: String,
}

#[derive(Clone, Debug, PartialEq, Eq)]
struct AuditBaseline {
    elf_sha256: String,
    isr_bytes: u64,
    isr_insns: usize,
    reachable_fns: usize,
}

struct WorstStack {
    total_bytes: u64,
    path: Vec<String>,
}

fn audit_usage() -> String {
    "usage: cargo xtask audit [--crate <foc-fast-core|algorithms|motor-safety>] [--save-baseline] [--json]".to_string()
}

fn stack_usage() -> String {
    "usage: cargo xtask stack [--crate <foc-fast-core|algorithms|motor-safety>] [--max-bytes <N>] [--json]".to_string()
}

fn crate_arg(args: &[String], i: &mut usize, usage: fn() -> String) -> Result<String, String> {
    let Some(val) = args.get(*i + 1) else {
        return Err(usage());
    };
    if !ALLOWED_AUDIT_CRATES.contains(&val.as_str()) {
        return Err(format!(
            "unsupported --crate `{val}` (allowed: {})",
            ALLOWED_AUDIT_CRATES.join(", ")
        ));
    }
    *i += 2;
    Ok(val.clone())
}

struct AuditReport<'a> {
    target: &'a str,
    sha: &'a str,
    fns: Vec<&'a FnInfo>,
    banned: Vec<String>,
    indirect: Vec<String>,
    quota: Vec<String>,
    layout: Vec<String>,
}

impl AuditReport<'_> {
    fn pass(&self) -> bool {
        self.banned.is_empty()
            && self.indirect.is_empty()
            && self.quota.is_empty()
            && self.layout.is_empty()
    }

    fn finish(&self, json_out: bool) -> Result<(), String> {
        if json_out {
            let mut quota = self.quota.clone();
            quota.extend(self.layout.iter().cloned());
            println!(
                "{}",
                audit_json(
                    self.target,
                    self.sha,
                    &self.fns,
                    &self.banned,
                    &self.indirect,
                    &quota,
                    self.pass()
                )
            );
        } else if self.pass() {
            println!(
                "audit ({}): PASS —— {} 个函数无禁用符号、无间接调用、满足配额",
                self.target,
                self.fns.len()
            );
        } else {
            println!("audit ({}): FAIL ——", self.target);
            print_hits(&self.banned, &self.indirect, &self.quota, &self.layout);
        }
        match self.pass() {
            true => Ok(()),
            false => Err(format!(
                "audit {} FAIL: banned={} indirect={} quota={} layout={}",
                self.target,
                self.banned.len(),
                self.indirect.len(),
                self.quota.len(),
                self.layout.len()
            )),
        }
    }
}

pub fn run_audit(args: &[String]) -> Result<(), String> {
    let (mut save_baseline, mut json_out) = (false, false);
    let mut crate_name: Option<String> = None;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--save-baseline" => {
                save_baseline = true;
                i += 1;
            }
            "--json" => {
                json_out = true;
                i += 1;
            }
            "--crate" => crate_name = Some(crate_arg(args, &mut i, audit_usage)?),
            other => return Err(format!("{} (unexpected `{other}`)", audit_usage())),
        }
    }
    let quotas = Quotas::load()?;
    if let Some(pkg) = crate_name {
        if save_baseline {
            return Err("--save-baseline is only supported for firmware ELF audit".to_string());
        }
        return run_crate_audit(&pkg, &quotas, json_out);
    }

    let toolchain = read_toolchain_channel()?;
    let rustc_ver = rustc_output(&["--version"])?.trim().to_string();
    cargo(&["build", "--release", "--locked"])?;
    let elf = elf_path()?;
    if !elf.is_file() {
        return Err(format!("release ELF 不存在：{}", elf.display()));
    }
    let bytes = std::fs::read(&elf).map_err(|e| format!("无法读取 ELF {}: {e}", elf.display()))?;
    let sha256 = sha256_hex(&bytes);
    let bin = llvm_bin_dir()?;
    let (objdump, objcopy, nm) = (
        tool(&bin, "llvm-objdump")?,
        tool(&bin, "llvm-objcopy")?,
        tool(&bin, "llvm-nm")?,
    );
    let raw_disasm = capture(&objdump, &["-d", elf_str(&elf)?])?;
    let (mangled, demangled, names) = read_symbol_maps(&nm, &elf)?;
    let graph = parse_objdump_functions(&raw_disasm, &mangled, &demangled, &names);
    for (list, label) in [
        (
            unresolved_veneers(&graph),
            "长跳 veneer 目标无法解析成符号（CCM-SRAM 会变成审计盲区）",
        ),
        (illegal_veneer_targets(&graph), "长跳 veneer 目标越界"),
    ] {
        if !list.is_empty() {
            return Err(format!("audit FAIL: {label}：{}", list.join("; ")));
        }
    }
    let Some(entry) = graph.get(ISR_ENTRY) else {
        return Err(format!(
            "最终 ELF 中找不到 20 kHz ISR 入口符号 `{ISR_ENTRY}`"
        ));
    };
    let disasm = capture(
        &objdump,
        &[
            "-d",
            "--demangle",
            &format!("--disassemble-symbols={ISR_ENTRY}"),
            elf_str(&elf)?,
        ],
    )?;
    if let Some(parent) = Path::new(AUDIT_DISASM_PATH).parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    let _ = std::fs::write(AUDIT_DISASM_PATH, &disasm);

    let paths = reachable_paths(&graph, ISR_ENTRY);
    let (mut banned, mut indirect, mut quota) = (Vec::new(), Vec::new(), Vec::new());
    for (sym, chain) in &paths {
        let dem = graph
            .get(sym)
            .map(|f| f.demangled.as_str())
            .unwrap_or(sym.as_str());
        if let Some(reason) = banned_symbol_reason(sym, dem) {
            banned.push(format!("{reason}: {}", format_chain(chain, &graph)));
        }
        if let Some(info) = graph.get(sym) {
            if !info.banned_insns.is_empty() {
                let list: Vec<&str> = info.banned_insns.iter().map(String::as_str).collect();
                banned.push(format!(
                    "banned-insn ({}): {}",
                    list.join(", "),
                    format_chain(chain, &graph)
                ));
            }
            if info.indirect_calls > 0 {
                indirect.push(format!(
                    "{} ({} indirect call(s))",
                    info.demangled, info.indirect_calls
                ));
            }
            quota.extend(check_symbol_audit_quota(info, &quotas));
        }
    }
    quota.extend(firmware_quota_hits(
        "firmware",
        &quotas,
        paths
            .keys()
            .filter_map(|sym| graph.get(sym).map(|f| f.demangled.as_str())),
    ));
    let mut layout = check_memory_placement(&graph, &paths);
    layout.extend(check_sincos_before_adc(&entry.disasm));
    layout.extend(check_vector_table(
        &vector_table_bytes(&objcopy, &elf)?,
        entry.addr,
    ));
    layout.extend(check_blackbox_layout(
        &capture(
            &nm,
            &["-n", "-S", "--defined-only", "--demangle", elf_str(&elf)?],
        )?,
        &capture(&objdump, &["-h", elf_str(&elf)?])?,
    ));

    if save_baseline {
        save_baseline_file(
            Path::new(AUDIT_BASELINE_PATH),
            &AuditBaseline {
                elf_sha256: sha256[..16].to_string(),
                isr_bytes: entry.size_bytes,
                isr_insns: entry.insns,
                reachable_fns: paths.len(),
            },
        )?;
    }
    if !json_out {
        println!("ELF audit (final Release ELF)");
        println!("  toolchain : {toolchain} ({rustc_ver})");
        println!("  elf       : {}", elf.display());
        println!("  sha256    : {}", &sha256[..16]);
        println!(
            "  entry     : {ISR_ENTRY} @ 0x{:08x}  size={} B  insns={}",
            entry.addr, entry.size_bytes, entry.insns
        );
        println!("  disasm    : {AUDIT_DISASM_PATH}");
        println!("  reachable : {} symbol(s) from {ISR_ENTRY}", paths.len());
        let ccm = paths
            .keys()
            .filter(|s| {
                graph
                    .get(*s)
                    .is_some_and(|i| (CCMRAM_START..CCMRAM_END).contains(&i.addr))
            })
            .count();
        println!("  ccm       : {ccm} reachable symbol(s) in CCM-SRAM");
        match load_baseline(Path::new(AUDIT_BASELINE_PATH)) {
            Some(base) => println!(
                "  baseline  : {}  delta_bytes={:+} B  delta_insns={:+}  delta_reachable={:+}",
                base.elf_sha256,
                entry.size_bytes as i64 - base.isr_bytes as i64,
                entry.insns as i64 - base.isr_insns as i64,
                paths.len() as i64 - base.reachable_fns as i64
            ),
            None => {
                println!("  baseline  : (none; run `cargo xtask audit --save-baseline` to record)")
            }
        }
        if save_baseline {
            println!("  saved baseline -> {AUDIT_BASELINE_PATH}");
        }
        println!();
    }
    AuditReport {
        target: "firmware",
        sha: &sha256[..16],
        fns: paths.keys().filter_map(|k| graph.get(k)).collect(),
        banned,
        indirect,
        quota,
        layout,
    }
    .finish(json_out)
}

fn vector_table_bytes(objcopy: &Path, elf: &Path) -> Result<Vec<u8>, String> {
    let tmp = std::env::temp_dir().join(format!("mit-motor-vec-{}.bin", std::process::id()));
    let ok = Command::new(objcopy)
        .args(["-O", "binary", "-j", ".vector_table", elf_str(elf)?])
        .arg(&tmp)
        .status()
        .map_err(|e| format!("cannot run {}: {e}", objcopy.display()))?
        .success();
    let bytes = ok
        .then(|| std::fs::read(&tmp))
        .transpose()
        .map_err(|e| format!("cannot read vector table binary: {e}"))?;
    let _ = std::fs::remove_file(&tmp);
    bytes.ok_or_else(|| "llvm-objcopy 提取 `.vector_table` 失败".to_string())
}

fn run_crate_audit(pkg: &str, quotas: &Quotas, json_out: bool) -> Result<(), String> {
    let obj = compile_crate_obj(pkg, CRATE_AUDIT_TARGET_DIR, false)?;
    let bytes =
        std::fs::read(&obj).map_err(|e| format!("无法读取对象文件 {}: {e}", obj.display()))?;
    let sha256 = sha256_hex(&bytes);
    let bin = llvm_bin_dir()?;
    let (objdump, nm) = (tool(&bin, "llvm-objdump")?, tool(&bin, "llvm-nm")?);
    let raw_disasm = capture(&objdump, &["-d", "-r", elf_str(&obj)?])?;
    let demangled = read_demangled_by_mangled(&nm, &obj)?;
    let graph = parse_objdump_object(&raw_disasm, &demangled);
    if graph.is_empty() {
        return Err(format!(
            "audit --crate {pkg} FAIL: 目标对象 {} 中未发射任何函数符号（拒绝静默空通过）",
            obj.display()
        ));
    }

    let (mut banned, mut indirect, mut quota) = (Vec::new(), Vec::new(), Vec::new());
    for info in graph.values() {
        if !info.banned_insns.is_empty() {
            let list: Vec<&str> = info.banned_insns.iter().map(String::as_str).collect();
            banned.push(format!(
                "banned-insn ({}): {}",
                list.join(", "),
                info.demangled
            ));
        }
        if info.indirect_calls > 0 {
            indirect.push(format!(
                "{} ({} indirect call(s))",
                info.demangled, info.indirect_calls
            ));
        }
        for callee in &info.callees {
            let dem = demangled
                .get(callee)
                .map(String::as_str)
                .unwrap_or(callee.as_str());
            if let Some(reason) = banned_symbol_reason(callee, dem) {
                banned.push(format!("{reason}: {} -> {dem}", info.demangled));
            }
        }
        quota.extend(check_symbol_audit_quota(info, quotas));
    }
    for (mangled, dem) in read_undefined_symbols(&nm, &obj)? {
        if let Some(reason) = banned_symbol_reason(&mangled, &dem) {
            if !banned.iter().any(|h| h.contains(&dem)) {
                banned.push(format!("{reason}: unresolved {dem}"));
            }
        }
    }
    quota.extend(missing_quota_hits(
        pkg,
        &crate_quota_prefixes(quotas, pkg),
        graph.values().map(|f| f.demangled.as_str()),
    ));
    if !json_out {
        println!("Crate target audit ({pkg}, thumbv7em-none-eabihf --emit=obj)");
        println!("  obj       : {}", obj.display());
        println!("  sha256    : {}", &sha256[..16]);
        println!("  emitted   : {} function(s)\n", graph.len());
    }
    AuditReport {
        target: pkg,
        sha: &sha256[..16],
        fns: graph.values().collect(),
        banned,
        indirect,
        quota,
        layout: Vec::new(),
    }
    .finish(json_out)
}

fn print_hits(banned: &[String], indirect: &[String], quota: &[String], layout: &[String]) {
    for (label, hits) in [
        ("[banned]", banned),
        ("[indirect]", indirect),
        ("[quota]", quota),
        ("[layout]", layout),
    ] {
        for hit in hits {
            println!("  {label:<10} {hit}");
        }
    }
}
pub fn run_stack(args: &[String]) -> Result<(), String> {
    let quotas = Quotas::load()?;
    let (mut limit_override, mut crate_name, mut json_out) = (None, None, false);
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--max-bytes" => {
                let Some(val) = args.get(i + 1) else {
                    return Err(stack_usage());
                };
                limit_override = Some(
                    val.parse::<u64>()
                        .map_err(|_| format!("invalid --max-bytes value: `{val}`"))?,
                );
                i += 2;
            }
            "--crate" => crate_name = Some(crate_arg(args, &mut i, stack_usage)?),
            "--json" => {
                json_out = true;
                i += 1;
            }
            other => return Err(format!("{} (unexpected `{other}`)", stack_usage())),
        }
    }

    if let Some(pkg) = crate_name {
        let default_cap = quotas
            .crate_stack_limit_bytes
            .get(&pkg)
            .copied()
            .unwrap_or(quotas.isr_stack_limit_bytes);
        return run_crate_stack(
            &pkg,
            limit_override.unwrap_or(default_cap),
            &quotas,
            json_out,
        );
    }
    let limit = limit_override.unwrap_or(quotas.isr_stack_limit_bytes);

    let mut cmd = Command::new("cargo");
    cmd.current_dir(FW)
        .args([
            "build",
            "--release",
            "--locked",
            "--target-dir",
            STACK_TARGET_SUBDIR,
        ])
        .env("RUSTFLAGS", "-Z emit-stack-sizes");
    crate::run(&mut cmd)?;

    let stack_elf = stack_elf_path()?;
    if !stack_elf.is_file() {
        return Err(format!("stack-sizes ELF 不存在：{}", stack_elf.display()));
    }
    let bytes = std::fs::read(&stack_elf)
        .map_err(|e| format!("无法读取 ELF {}: {e}", stack_elf.display()))?;
    let sha256 = sha256_hex(&bytes);
    let bin = llvm_bin_dir()?;
    let (readobj, objdump, nm) = (
        tool(&bin, "llvm-readobj")?,
        tool(&bin, "llvm-objdump")?,
        tool(&bin, "llvm-nm")?,
    );

    let frame_sizes = parse_stack_sizes(&capture(
        &readobj,
        &["--stack-sizes", elf_str(&stack_elf)?],
    )?);
    let raw_disasm = capture(&objdump, &["-d", elf_str(&stack_elf)?])?;
    let (mangled_map, demangled_map, function_names) = read_symbol_maps(&nm, &stack_elf)?;
    let graph = parse_objdump_functions(&raw_disasm, &mangled_map, &demangled_map, &function_names);
    if !graph.contains_key(ISR_ENTRY) {
        return Err(format!("stack-sizes ELF 缺少 `{ISR_ENTRY}`"));
    }
    for (list, label) in [
        (
            unresolved_veneers(&graph),
            "长跳 veneer 目标无法解析（栈深链会断在 CCM-SRAM 入口）",
        ),
        (illegal_veneer_targets(&graph), "长跳 veneer 目标越界"),
    ] {
        if !list.is_empty() {
            return Err(format!("stack FAIL: {label}：{}", list.join("; ")));
        }
    }

    let paths = reachable_paths(&graph, ISR_ENTRY);
    let worst = worst_case_stack(&graph, &frame_sizes, ISR_ENTRY)?;
    let mut missing_frames = Vec::new();
    let mut quota_hits = firmware_quota_hits(
        "firmware",
        &quotas,
        paths
            .keys()
            .filter_map(|sym| graph.get(sym).map(|f| f.demangled.as_str())),
    );
    for sym in paths.keys() {
        let label = graph
            .get(sym)
            .map(|f| f.demangled.as_str())
            .unwrap_or(sym.as_str());
        match frame_sizes.get(sym) {
            Some(sz) => quota_hits.extend(check_symbol_stack_quota(label, *sz, &quotas)),
            None if sym == ISR_ENTRY => missing_frames.push(sym.clone()),
            None => {}
        }
    }
    let pass = missing_frames.is_empty() && worst.total_bytes <= limit && quota_hits.is_empty();

    if json_out {
        println!(
            "{}",
            jobject(&[
                ("target", jstr("firmware")),
                ("sha256", jstr(&sha256[..16])),
                ("limit_bytes", limit.to_string()),
                ("worst_case_bytes", worst.total_bytes.to_string()),
                ("worst_path", jstr(&format_chain(&worst.path, &graph))),
                ("quota_violations", quota_hits.len().to_string()),
                ("pass", pass.to_string()),
            ])
        );
    } else {
        println!("ISR stack gate (-Z emit-stack-sizes, final Release ELF)");
        println!("  elf       : {}", stack_elf.display());
        println!("  sha256    : {}", &sha256[..16]);
        println!("  threshold : <= {limit} B (software frames only; excludes HW exception frame 32 B / 104 B with FPU)");
        println!("  frames    : {} reachable from {ISR_ENTRY}", paths.len());
        println!(
            "  worst-case: {} B  path: {}",
            worst.total_bytes,
            format_chain(&worst.path, &graph)
        );
        println!();
    }

    if pass {
        if !json_out {
            println!(
                "stack: PASS —— {ISR_ENTRY} 最坏累计栈消耗 {} B <= {} B（逐符号配额全过）",
                worst.total_bytes, limit
            );
        }
        return Ok(());
    }
    if !json_out {
        if !missing_frames.is_empty() {
            println!("stack: FAIL —— 入口符号 {ISR_ENTRY} 缺少 .stack_sizes 记录");
        }
        if worst.total_bytes > limit {
            println!(
                "stack: FAIL —— {ISR_ENTRY} 最坏累计栈消耗 {} B 超过硬阈值 {} B（越界路径：{}）",
                worst.total_bytes,
                limit,
                format_chain(&worst.path, &graph)
            );
        }
        for hit in &quota_hits {
            println!("stack: FAIL [quota] {hit}");
        }
    }
    Err(format!(
        "stack FAIL: worst={} B limit={} B quota_violations={}",
        worst.total_bytes,
        limit,
        quota_hits.len()
    ))
}

fn run_crate_stack(pkg: &str, limit: u64, quotas: &Quotas, json_out: bool) -> Result<(), String> {
    let obj = compile_crate_obj(pkg, CRATE_STACK_TARGET_DIR, true)?;
    let bytes =
        std::fs::read(&obj).map_err(|e| format!("无法读取对象文件 {}: {e}", obj.display()))?;
    let sha256 = sha256_hex(&bytes);
    let bin = llvm_bin_dir()?;
    let (readobj, objdump, nm) = (
        tool(&bin, "llvm-readobj")?,
        tool(&bin, "llvm-objdump")?,
        tool(&bin, "llvm-nm")?,
    );

    let frame_sizes = parse_stack_sizes(&capture(&readobj, &["--stack-sizes", elf_str(&obj)?])?);
    if frame_sizes.is_empty() {
        return Err(format!(
            "stack --crate {pkg} FAIL: 目标对象 {} 缺少 .stack_sizes 记录（拒绝静默空通过）",
            obj.display()
        ));
    }
    let raw_disasm = capture(&objdump, &["-d", "-r", elf_str(&obj)?])?;
    let graph = parse_objdump_object(&raw_disasm, &read_demangled_by_mangled(&nm, &obj)?);
    if graph.is_empty() {
        return Err(format!(
            "stack --crate {pkg} FAIL: 目标对象 {} 未发射任何函数符号",
            obj.display()
        ));
    }

    let mut worst_bytes = 0u64;
    let mut worst_path: Vec<String> = Vec::new();
    let mut quota_hits = missing_quota_hits(
        pkg,
        &crate_quota_prefixes(quotas, pkg),
        graph.values().map(|f| f.demangled.as_str()),
    );
    for (sym, info) in &graph {
        if let Some(sz) = frame_sizes.get(sym) {
            quota_hits.extend(check_symbol_stack_quota(&info.demangled, *sz, quotas));
        }
        let w = worst_case_stack(&graph, &frame_sizes, sym)?;
        if w.total_bytes > worst_bytes {
            worst_bytes = w.total_bytes;
            worst_path = w.path;
        }
    }
    let pass = worst_bytes <= limit && quota_hits.is_empty();

    if json_out {
        println!(
            "{}",
            jobject(&[
                ("target", jstr(pkg)),
                ("sha256", jstr(&sha256[..16])),
                ("emitted_fns", graph.len().to_string()),
                ("limit_bytes", limit.to_string()),
                ("worst_case_bytes", worst_bytes.to_string()),
                ("worst_path", jstr(&format_chain(&worst_path, &graph))),
                ("quota_violations", quota_hits.len().to_string()),
                ("pass", pass.to_string()),
            ])
        );
    } else {
        println!("Crate stack gate ({pkg}, -Z emit-stack-sizes --emit=obj)");
        println!("  obj       : {}", obj.display());
        println!("  sha256    : {}", &sha256[..16]);
        println!("  threshold : <= {limit} B");
        println!("  frames    : {} emitted", graph.len());
        println!(
            "  worst-case: {worst_bytes} B  path: {}",
            format_chain(&worst_path, &graph)
        );
        println!();
    }
    if pass {
        if !json_out {
            println!("stack ({pkg}): PASS —— 最坏累计栈深 {worst_bytes} B <= {limit} B");
        }
        return Ok(());
    }
    if !json_out {
        if worst_bytes > limit {
            println!("stack ({pkg}): FAIL —— 最坏栈深 {worst_bytes} B > {limit} B");
        }
        for hit in &quota_hits {
            println!("stack ({pkg}): FAIL [quota] {hit}");
        }
    }
    Err(format!(
        "stack --crate {pkg} FAIL: worst={worst_bytes} B limit={limit} B quota_violations={}",
        quota_hits.len()
    ))
}

fn compile_crate_obj(
    pkg: &str,
    target_dir: &str,
    emit_stack_sizes: bool,
) -> Result<PathBuf, String> {
    let abs_dir = std::env::current_dir()
        .map_err(|e| format!("cannot get cwd: {e}"))?
        .join(target_dir);
    std::fs::create_dir_all(&abs_dir)
        .map_err(|e| format!("cannot create {}: {e}", abs_dir.display()))?;
    let obj_path = abs_dir.join(format!("{}.o", pkg.replace('-', "_")));
    let emit_arg = format!("--emit=obj={}", elf_str(&obj_path)?);
    let mut cmd = Command::new("cargo");
    cmd.current_dir(".").args([
        "rustc",
        "--release",
        "--locked",
        "--target",
        "thumbv7em-none-eabihf",
        "--target-dir",
        target_dir,
        "-p",
        pkg,
        "--lib",
        "--",
        &emit_arg,
        "-C",
        "codegen-units=1",
    ]);
    if emit_stack_sizes {
        cmd.env("RUSTFLAGS", "-Z emit-stack-sizes");
    }
    crate::run(&mut cmd)?;
    if !obj_path.is_file() {
        return Err(format!("未生成目标对象 {}", obj_path.display()));
    }
    Ok(obj_path)
}

fn crate_quota_prefixes<'a>(quotas: &'a Quotas, pkg: &str) -> Vec<&'a SymbolQuota> {
    let module = format!("{}::", pkg.replace('-', "_"));
    quotas
        .symbols
        .iter()
        .filter(|quota| quota.prefix.starts_with(&module))
        .collect()
}

fn firmware_quota_prefixes(quotas: &Quotas) -> Vec<&SymbolQuota> {
    quotas
        .symbols
        .iter()
        .filter(|quota| {
            !CRATE_QUOTA_PREFIXES
                .iter()
                .any(|prefix| quota.prefix.starts_with(prefix))
                && !ABSENT_FIRMWARE_QUOTA_PREFIXES.contains(&quota.prefix.as_str())
        })
        .collect()
}

/// A renamed or moved quota symbol must fail the target instead of silently disabling its budget.
fn firmware_quota_hits<'a>(
    target: &str,
    quotas: &Quotas,
    emitted: impl Iterator<Item = &'a str>,
) -> Vec<String> {
    missing_quota_hits(target, &firmware_quota_prefixes(quotas), emitted)
}

fn missing_quota_hits<'a>(
    target: &str,
    required: &[&SymbolQuota],
    emitted: impl Iterator<Item = &'a str>,
) -> Vec<String> {
    let names: BTreeSet<String> = emitted
        .map(|sym| normalize_demangled_symbol(sym).into_owned())
        .collect();
    required
        .iter()
        .filter(|quota| !names.contains(quota.prefix.as_str()))
        .map(|quota| {
            format!(
                "quota symbol `{}` 在 {target} 构建中没有发射符号（改名或移动会让配额静默失效）",
                quota.prefix
            )
        })
        .collect()
}

fn check_symbol_audit_quota(info: &FnInfo, quotas: &Quotas) -> Vec<String> {
    let Some(q) = quotas.find_symbol(&info.demangled) else {
        return Vec::new();
    };
    let name = strip_rust_hash(&info.demangled);
    let mut hits = Vec::new();
    if let Some(max_b) = q.max_bytes.filter(|m| info.size_bytes > *m) {
        hits.push(format!(
            "{name}: size {} B > quota {max_b} B",
            info.size_bytes
        ));
    }
    if let Some(max_i) = q.max_insns.filter(|m| info.insns > *m) {
        hits.push(format!(
            "{name}: {} insns > quota {max_i} insns",
            info.insns
        ));
    }
    hits
}

fn check_symbol_stack_quota(demangled: &str, stack_bytes: u64, quotas: &Quotas) -> Option<String> {
    let max_s = quotas.find_symbol(demangled)?.max_stack_bytes?;
    (stack_bytes > max_s).then(|| {
        format!(
            "{}: frame {stack_bytes} B > quota {max_s} B",
            strip_rust_hash(demangled)
        )
    })
}

fn audit_json(
    target: &str,
    sha16: &str,
    fns: &[&FnInfo],
    banned: &[String],
    indirect: &[String],
    quota: &[String],
    pass: bool,
) -> String {
    let rows: Vec<String> = fns
        .iter()
        .map(|f| {
            jobject(&[
                ("symbol", jstr(strip_rust_hash(&f.demangled))),
                ("bytes", f.size_bytes.to_string()),
                ("insns", f.insns.to_string()),
                ("indirect_calls", f.indirect_calls.to_string()),
            ])
            .trim_end()
            .to_string()
        })
        .collect();
    jobject(&[
        ("target", jstr(target)),
        ("sha256", jstr(sha16)),
        ("function_count", fns.len().to_string()),
        ("banned_count", banned.len().to_string()),
        ("indirect_count", indirect.len().to_string()),
        ("quota_violation_count", quota.len().to_string()),
        ("pass", pass.to_string()),
        ("functions", jarray(&rows)),
    ])
}

/// Max cumulative stack from `entry`; a recursion cycle is an error.
fn worst_case_stack(
    graph: &BTreeMap<String, FnInfo>,
    frames: &BTreeMap<String, u64>,
    entry: &str,
) -> Result<WorstStack, String> {
    let mut visiting = BTreeSet::new();
    let mut memo = BTreeMap::new();
    let (total_bytes, path) = dfs_max_stack(entry, graph, frames, &mut visiting, &mut memo)?;
    Ok(WorstStack { total_bytes, path })
}

fn dfs_max_stack(
    node: &str,
    graph: &BTreeMap<String, FnInfo>,
    frames: &BTreeMap<String, u64>,
    visiting: &mut BTreeSet<String>,
    memo: &mut BTreeMap<String, (u64, Vec<String>)>,
) -> Result<(u64, Vec<String>), String> {
    if let Some(cached) = memo.get(node) {
        return Ok(cached.clone());
    }
    if !visiting.insert(node.to_string()) {
        return Err(format!("调用链存在递归环（节点 `{node}`），栈深无界"));
    }
    let mut best_sub = 0u64;
    let mut best_tail: Vec<String> = Vec::new();
    if let Some(info) = graph.get(node) {
        for callee in &info.callees {
            let (sub_bytes, sub_path) = dfs_max_stack(callee, graph, frames, visiting, memo)?;
            if sub_bytes > best_sub || (sub_bytes == best_sub && best_tail.is_empty()) {
                best_sub = sub_bytes;
                best_tail = sub_path;
            }
        }
    }
    visiting.remove(node);
    let mut path = vec![node.to_string()];
    path.extend(best_tail);
    let total = frames
        .get(node)
        .copied()
        .unwrap_or(0)
        .saturating_add(best_sub);
    memo.insert(node.to_string(), (total, path.clone()));
    Ok((total, path))
}

/// Parse `llvm-readobj --stack-sizes` into `mangled_symbol -> stack_bytes`.
fn parse_stack_sizes(text: &str) -> BTreeMap<String, u64> {
    let mut map: BTreeMap<String, u64> = BTreeMap::new();
    let mut cur_fns: Vec<String> = Vec::new();
    for raw in text.lines() {
        let line = raw.trim();
        if let Some(rest) = line.strip_prefix("Functions:") {
            cur_fns = rest
                .trim()
                .trim_start_matches('[')
                .trim_end_matches(']')
                .split(',')
                .map(|s| s.trim().to_string())
                .filter(|s| !s.is_empty())
                .collect();
        } else if let Some(rest) = line.strip_prefix("Size:") {
            let val = rest.trim();
            let parsed = match val.strip_prefix("0x").or_else(|| val.strip_prefix("0X")) {
                Some(hex) => u64::from_str_radix(hex, 16).ok(),
                None => val.parse::<u64>().ok(),
            };
            if let Some(size) = parsed {
                for f in cur_fns.drain(..) {
                    map.entry(f)
                        .and_modify(|prev| *prev = (*prev).max(size))
                        .or_insert(size);
                }
            }
        }
    }
    map
}

fn parse_objdump_functions(
    disasm: &str,
    mangled_by_addr: &BTreeMap<u64, String>,
    demangled_by_addr: &BTreeMap<u64, String>,
    function_names: &BTreeSet<String>,
) -> BTreeMap<String, FnInfo> {
    parse_objdump_inner(
        disasm,
        |addr, sym| {
            let mangled = if function_names.contains(sym) {
                sym.to_string()
            } else {
                mangled_by_addr
                    .get(&addr)
                    .cloned()
                    .unwrap_or_else(|| sym.to_string())
            };
            let demangled = demangled_by_addr
                .get(&addr)
                .cloned()
                .unwrap_or_else(|| mangled.clone());
            (mangled, demangled)
        },
        true,
    )
}

fn parse_objdump_object(
    disasm: &str,
    demangled_by_mangled: &BTreeMap<String, String>,
) -> BTreeMap<String, FnInfo> {
    parse_objdump_inner(
        disasm,
        |_, sym| {
            (
                sym.to_string(),
                demangled_by_mangled
                    .get(sym)
                    .cloned()
                    .unwrap_or_else(|| sym.to_string()),
            )
        },
        false,
    )
}

fn parse_objdump_inner(
    disasm: &str,
    resolve: impl Fn(u64, &str) -> (String, String),
    linked: bool,
) -> BTreeMap<String, FnInfo> {
    let mut map: BTreeMap<String, FnInfo> = BTreeMap::new();
    let mut current: Option<FnInfo> = None;
    let mut last_end_addr = 0u64;
    for line in disasm.lines() {
        if let Some((addr, sym)) = parse_fn_header(line) {
            if let Some(mut prev) = current.take() {
                finalize_fn(&mut prev, last_end_addr, linked);
                map.insert(prev.mangled.clone(), prev);
            }
            let (mangled, demangled) = resolve(addr, &sym);
            last_end_addr = addr;
            current = Some(FnInfo {
                addr,
                mangled,
                demangled,
                size_bytes: 0,
                insns: 0,
                callees: BTreeSet::new(),
                indirect_calls: 0,
                banned_insns: BTreeSet::new(),
                veneer_target: None,
                veneer_target_sym: None,
                disasm: String::new(),
            });
            continue;
        }
        let Some(info) = current.as_mut() else {
            continue;
        };
        if let Some(target) = parse_reloc_call_target(line) {
            if target != info.mangled {
                info.callees.insert(target);
            }
            continue;
        }
        if let Some((insn_addr, byte_len, mnemonic, operands)) = parse_insn_line(line) {
            info.disasm.push_str(line);
            info.disasm.push('\n');
            last_end_addr = insn_addr + byte_len;
            if !mnemonic.starts_with('.') {
                info.insns += 1;
                if is_banned_rt_insn(mnemonic) {
                    info.banned_insns
                        .insert(mnemonic_base(mnemonic).to_string());
                }
            }
            if is_indirect_call(mnemonic, operands) {
                info.indirect_calls += 1;
            } else if is_branch_or_call(mnemonic) {
                if let Some(target) = extract_target_symbol(operands).filter(|t| *t != info.mangled)
                {
                    info.callees.insert(target);
                }
            }
        }
    }
    if let Some(mut prev) = current.take() {
        finalize_fn(&mut prev, last_end_addr, linked);
        map.insert(prev.mangled.clone(), prev);
    }
    if linked {
        resolve_veneers(&mut map);
    }
    map
}

/// Size from the last instruction end; linked ELFs additionally fold long-branch veneers.
fn finalize_fn(info: &mut FnInfo, last_end_addr: u64, linked: bool) {
    if last_end_addr >= info.addr {
        info.size_bytes = last_end_addr - info.addr;
    }
    if !linked {
        return;
    }
    let Some(target) = detect_veneer(&info.disasm) else {
        return;
    };
    info.veneer_target = Some(target);
    // `bx r12` is a static jump, and trailing padding may disassemble as fake calls/traps.
    info.indirect_calls = 0;
    info.banned_insns.clear();
    info.callees.clear();
}

fn detect_veneer(disasm: &str) -> Option<u64> {
    let mut insns = disasm.lines().filter_map(parse_insn_line);
    let (_, _, m0, o0) = insns.next()?;
    let (_, _, m1, o1) = insns.next()?;
    let (_, _, m2, o2) = insns.next()?;
    let ok =
        mnemonic_base(m0) == "movw" && mnemonic_base(m1) == "movt" && mnemonic_base(m2) == "bx";
    if !(ok && is_r12(o0) && is_r12(o1) && is_r12(o2)) {
        return None;
    }
    Some((parse_immediate(o1)? << 16) | parse_immediate(o0)?)
}

fn mnemonic_base(mnemonic: &str) -> &str {
    mnemonic.split('.').next().unwrap_or(mnemonic)
}

fn is_r12(operands: &str) -> bool {
    let op = operands.split('@').next().unwrap_or(operands).trim();
    let reg = op.split(',').next().unwrap_or(op).trim();
    reg == "r12" || reg == "ip"
}

fn parse_immediate(operands: &str) -> Option<u64> {
    let (_, rest) = operands.split_once('#')?;
    let token = rest
        .split(|c: char| c == ',' || c.is_whitespace())
        .next()?
        .trim();
    let parsed = match token
        .strip_prefix("0x")
        .or_else(|| token.strip_prefix("0X"))
    {
        Some(hex) => u64::from_str_radix(hex, 16).ok()?,
        None => token.parse::<u64>().ok()?,
    };
    (parsed <= u32::from(u16::MAX) as u64).then_some(parsed)
}

fn resolve_veneers(map: &mut BTreeMap<String, FnInfo>) {
    let ranges: Vec<(u64, u64, String)> = map
        .values()
        .map(|f| (f.addr, f.size_bytes, f.mangled.clone()))
        .collect();
    for info in map.values_mut() {
        let Some(raw) = info.veneer_target else {
            continue;
        };
        let target = raw & !1;
        let resolved = ranges
            .iter()
            .find(|(addr, _, _)| *addr == target)
            .or_else(|| {
                ranges.iter().find(|(addr, size, _)| {
                    target > *addr && target < addr.saturating_add((*size).max(1))
                })
            })
            .map(|(_, _, sym)| sym.clone());
        match resolved {
            Some(sym) => {
                info.callees.insert(sym.clone());
                info.veneer_target_sym = Some(sym);
            }
            None => {
                info.callees
                    .insert(format!("{UNRESOLVED_VENEER_PREFIX}0x{target:x}"));
            }
        }
    }
}

fn unresolved_veneers(graph: &BTreeMap<String, FnInfo>) -> Vec<String> {
    graph
        .values()
        .flat_map(|info| {
            info.callees
                .iter()
                .filter(|c| c.starts_with(UNRESOLVED_VENEER_PREFIX))
                .map(|c| {
                    format!(
                        "{} -> {}",
                        info.demangled,
                        c.trim_start_matches(UNRESOLVED_VENEER_PREFIX)
                    )
                })
        })
        .collect()
}

fn veneer_target_in_legal_region(raw: u64) -> bool {
    let addr = raw & !1;
    (FLASH_BANK1_START..FLASH_BANK1_END).contains(&addr)
        || (CCMRAM_START..CCMRAM_END).contains(&addr)
}

fn illegal_veneer_targets(graph: &BTreeMap<String, FnInfo>) -> Vec<String> {
    graph
        .values()
        .filter_map(|info| {
            let raw = info.veneer_target?;
            (!veneer_target_in_legal_region(raw)).then(|| {
                format!(
                    "{} -> 0x{:08x} (outside Flash bank 1 / CCM-SRAM)",
                    info.demangled,
                    raw & !1
                )
            })
        })
        .collect()
}

/// 20 kHz hot path in 0-WS CCM-SRAM; reset/exception/mover functions stay in Flash bank 1.
fn check_memory_placement(
    graph: &BTreeMap<String, FnInfo>,
    paths: &BTreeMap<String, Vec<String>>,
) -> Vec<String> {
    const MUST_BE_CCM: [&str; 4] = [
        "TIM1_UP_TIM16",
        "run_fast_step",
        "take_sample_bounded",
        "clamp_vq_saturated",
    ];
    const MUST_BE_FLASH: [&str; 4] = ["Reset", "HardFault", "rust_begin_unwind", "init_ccmram"];
    let mut hits = Vec::new();
    for needle in MUST_BE_CCM {
        let matched: Vec<&FnInfo> = paths
            .keys()
            .filter_map(|sym| graph.get(sym))
            .filter(|info| info.veneer_target.is_none())
            .filter(|info| info.mangled == needle || info.demangled.contains(needle))
            .collect();
        if matched.is_empty() {
            hits.push(format!("CCM 热路径缺失可达符号 `{needle}`"));
        }
        for info in matched {
            if !(CCMRAM_START..CCMRAM_END).contains(&info.addr) {
                hits.push(format!(
                    "热路径 `{}` 回退到 0x{:08x}（必须在 CCM-SRAM 0x1000_0000..0x1000_8000）",
                    info.demangled, info.addr
                ));
            }
        }
    }
    for needle in MUST_BE_FLASH {
        let matched: Vec<&FnInfo> = graph
            .values()
            .filter(|info| info.veneer_target.is_none())
            .filter(|info| {
                if needle == "Reset" || needle == "HardFault" {
                    info.mangled == needle || info.demangled == needle
                } else {
                    info.mangled.contains(needle) || info.demangled.contains(needle)
                }
            })
            .collect();
        if matched.is_empty() {
            hits.push(format!("安全/启动符号 `{needle}` 在 ELF 中缺失"));
        }
        for info in matched {
            if !(FLASH_BANK1_START..FLASH_BANK1_END).contains(&info.addr) {
                hits.push(format!(
                    "安全/启动符号 `{}` 误落入 0x{:08x}（必须留守 Flash bank 1 0x0800_0000..0x0801_0000）",
                    info.demangled, info.addr
                ));
            }
        }
    }
    hits
}

/// `llvm-objdump -h` row: `Idx Name Size VMA LMA Type`.
fn parse_section_header(line: &str) -> Option<(&str, u64, u64, u64, &str)> {
    let mut it = line.split_whitespace();
    it.next()?;
    let name = it.next()?;
    let size = u64::from_str_radix(it.next()?, 16).ok()?;
    let vma = u64::from_str_radix(it.next()?, 16).ok()?;
    let lma = u64::from_str_radix(it.next()?, 16).ok()?;
    let kind = it.next()?;
    it.next().is_none().then_some((name, size, vma, lma, kind))
}

/// `llvm-nm -S` row: `addr size kind name`.
fn parse_nm_sized_line(line: &str) -> Option<(u64, u64, &str, &str)> {
    let mut it = line.split_whitespace();
    let addr = u64::from_str_radix(it.next()?, 16).ok()?;
    let size = u64::from_str_radix(it.next()?, 16).ok()?;
    let kind = it.next()?;
    let name = it.next()?;
    Some((addr, size, kind, name))
}

fn is_blackbox_symbol(name: &str) -> bool {
    let mut segments = name.split("::");
    while let Some(segment) = segments.next() {
        if segment != "BLACKBOX" {
            continue;
        }
        return segments.next().is_none_or(|hash| {
            hash.len() > 1
                && hash.starts_with('h')
                && hash[1..].bytes().all(|b| b.is_ascii_hexdigit())
        });
    }
    false
}

/// BLACKBOX (`.uninit.blackbox`) must sit in SRAM2, be NOLOAD, and stay outside
/// both reset-clear intervals; a `memory.x` insertion point that advances `__ebss`
/// silently wipes the black box on every boot.
fn check_blackbox_layout(nm_defined: &str, objdump_headers: &str) -> Vec<String> {
    let symbol = |needle: &str| -> Option<(u64, u64)> {
        nm_defined.lines().find_map(|line| {
            let (addr, size, _, name) = parse_nm_sized_line(line)?;
            (name == needle).then_some((addr, size))
        })
    };
    let blackbox = nm_defined.lines().find_map(|line| {
        let (addr, size, _, name) = parse_nm_sized_line(line)?;
        is_blackbox_symbol(name).then_some((addr, size))
    });
    let section = objdump_headers.lines().find_map(|line| {
        let (name, size, vma, lma, kind) = parse_section_header(line)?;
        (name == ".uninit.blackbox").then_some((size, vma, lma, kind))
    });
    let mut hits = Vec::new();
    let Some((size, vma, lma, kind)) = section else {
        hits.push("ELF 缺少 `.uninit.blackbox` 段".to_string());
        return hits;
    };
    let end = vma.saturating_add(size);
    if size == 0 || vma < SRAM2_START || end > SRAM2_END {
        hits.push(format!(
            "`.uninit.blackbox` 0x{vma:08x}..0x{end:08x}（{size} B）不在 SRAM2 0x{SRAM2_START:08x}..0x{SRAM2_END:08x}"
        ));
    }
    if kind != "BSS" || lma != vma {
        hits.push(format!(
            "`.uninit.blackbox` 必须 NOLOAD（当前 type={kind} LMA=0x{lma:08x} VMA=0x{vma:08x}），否则占用 Flash"
        ));
    }
    match blackbox {
        None => hits.push("ELF 缺少 `trace::BLACKBOX` 符号".to_string()),
        Some((addr, symbol_size)) => {
            if symbol_size != size {
                hits.push(format!(
                    "`trace::BLACKBOX` 符号大小 {symbol_size} B 与 `.uninit.blackbox` 段大小 {size} B 不一致"
                ));
            }
            if addr != vma {
                hits.push(format!(
                    "`trace::BLACKBOX` @ 0x{addr:08x} 与 `.uninit.blackbox` VMA 0x{vma:08x} 不一致（必须同址）"
                ));
            }
        }
    }
    for (start_sym, end_sym) in [("__sbss", "__ebss"), ("__sdata", "__edata")] {
        match (symbol(start_sym), symbol(end_sym)) {
            (Some((start, _)), Some((clear_end, _))) if start <= clear_end => {
                if start < clear_end && start < end && vma < clear_end {
                    hits.push(format!(
                        "[{start_sym}, {end_sym}) = 0x{start:08x}..0x{clear_end:08x} 与 BLACKBOX 0x{vma:08x}..0x{end:08x} 重叠"
                    ));
                }
            }
            (Some(_), Some(_)) => {
                hits.push(format!("`{start_sym}` 地址大于 `{end_sym}`，清零区间反向"))
            }
            _ => hits.push(format!("ELF 缺少有效的 `{start_sym}`/`{end_sym}` 区间符号")),
        }
    }
    if let Some((clear_end, _)) = symbol("__ebss") {
        if clear_end > SRAM2_START {
            hits.push(format!(
                "__ebss = 0x{clear_end:08x} 越过 SRAM2 起点 0x{SRAM2_START:08x}：Reset 清零循环会擦掉 BLACKBOX"
            ));
        }
    }
    hits
}

fn check_vector_table(vec_bytes: &[u8], expected_isr_addr: u64) -> Vec<String> {
    const SYSTEM_SLOTS: [(usize, &str); 9] = [
        (1, "Reset"),
        (2, "NMI"),
        (3, "HardFault"),
        (4, "MemManage"),
        (5, "BusFault"),
        (6, "UsageFault"),
        (11, "SVCall"),
        (14, "PendSV"),
        (15, "SysTick"),
    ];
    const TIM1_UP_SLOT: usize = 16 + 25;
    let mut hits = Vec::new();
    let needed = (TIM1_UP_SLOT + 1) * 4;
    if vec_bytes.len() < needed {
        hits.push(format!(
            "`.vector_table` 仅 {} B，不足 IRQ25 槽位（需 >= {needed} B）",
            vec_bytes.len()
        ));
        return hits;
    }
    let read_slot = |slot: usize| -> u64 {
        let off = slot * 4;
        u64::from(u32::from_le_bytes([
            vec_bytes[off],
            vec_bytes[off + 1],
            vec_bytes[off + 2],
            vec_bytes[off + 3],
        ]))
    };
    for (slot, name) in SYSTEM_SLOTS {
        let raw = read_slot(slot);
        if (raw & 1) == 0 || !(FLASH_BANK1_START..FLASH_BANK1_END).contains(&(raw & !1)) {
            hits.push(format!(
                "向量表槽位 {slot} ({name}) = 0x{raw:08x} 非合法 Flash bank 1 Thumb 入口"
            ));
        }
    }
    let isr_raw = read_slot(TIM1_UP_SLOT);
    let expected_raw = expected_isr_addr | 1;
    if isr_raw != expected_raw || !(CCMRAM_START..CCMRAM_END).contains(&(isr_raw & !1)) {
        hits.push(format!("向量表 IRQ25 (TIM1_UP_TIM16) = 0x{isr_raw:08x}，期望 CCM-SRAM 入口 0x{expected_raw:08x}"));
    }
    hits
}

/// `update_encoder_view < sin_cos FPU < take_sample` inside the TIM1 ISR.
fn check_sincos_before_adc(isr_disasm: &str) -> Vec<String> {
    let (mut enc, mut fpu, mut adc) = (None, None, None);
    for line in isr_disasm.lines() {
        let Some((addr, _, mnemonic, operands)) = parse_insn_line(line) else {
            continue;
        };
        if enc.is_none() && operands.contains("update_encoder_view") {
            enc = Some(addr);
        }
        if adc.is_none()
            && (operands.contains("take_sample") || operands.contains("take_sample_bounded"))
        {
            adc = Some(addr);
        }
        if enc.is_some()
            && adc.is_none()
            && fpu.is_none()
            && matches!(mnemonic_base(mnemonic), "vmla" | "vfma" | "vfnma" | "vmls")
        {
            fpu = Some(addr);
        }
    }
    match (enc, fpu, adc) {
        (Some(e), Some(f), Some(a)) if e < f && f < a => Vec::new(),
        _ => vec![format!(
            "TIM1_UP_TIM16 反汇编未满足 `update_encoder_view < sin_cos(FPU) < take_sample` 顺序（enc={enc:?}, fpu={fpu:?}, adc={adc:?}）"
        )],
    }
}

fn parse_reloc_call_target(line: &str) -> Option<String> {
    let (_, after_colon) = line.trim().split_once(':')?;
    let mut parts = after_colon.split_whitespace();
    if !matches!(
        parts.next()?,
        "R_ARM_THM_CALL" | "R_ARM_THM_JUMP24" | "R_ARM_CALL" | "R_ARM_JUMP24"
    ) {
        return None;
    }
    let sym = parts.next()?.split('+').next()?.trim();
    (!sym.is_empty()).then(|| sym.to_string())
}

fn parse_fn_header(line: &str) -> Option<(u64, String)> {
    let (addr_str, sym) = line.strip_suffix(">:")?.split_once(" <")?;
    let addr = u64::from_str_radix(addr_str.trim(), 16).ok()?;
    Some((addr, sym.to_string()))
}

fn parse_insn_line(line: &str) -> Option<(u64, u64, &str, &str)> {
    let trimmed = line.trim_start();
    let (addr_hex, after_colon) = trimmed.split_once(':')?;
    if addr_hex.is_empty() || !addr_hex.chars().all(|c| c.is_ascii_hexdigit()) {
        return None;
    }
    let addr = u64::from_str_radix(addr_hex, 16).ok()?;
    let (bytes_col, asm_part) = after_colon.trim_start().split_once('\t')?;
    let byte_len: u64 = bytes_col
        .split_whitespace()
        .map(|tok| (tok.len() / 2) as u64)
        .sum();
    let asm_part = asm_part.trim_start();
    let (mnemonic, operands) = match asm_part.find(|c: char| c.is_whitespace()) {
        Some(idx) => (&asm_part[..idx], asm_part[idx..].trim()),
        None => (asm_part, ""),
    };
    Some((addr, byte_len.max(2), mnemonic, operands))
}

fn is_branch_or_call(mnemonic: &str) -> bool {
    matches!(
        mnemonic_base(mnemonic),
        "bl" | "blx"
            | "b"
            | "beq"
            | "bne"
            | "bcs"
            | "bhs"
            | "bcc"
            | "blo"
            | "bmi"
            | "bpl"
            | "bvs"
            | "bvc"
            | "bhi"
            | "bls"
            | "bge"
            | "blt"
            | "bgt"
            | "ble"
            | "cbz"
            | "cbnz"
    )
}

fn is_indirect_call(mnemonic: &str, operands: &str) -> bool {
    let op = operands.split('@').next().unwrap_or(operands).trim();
    match mnemonic_base(mnemonic) {
        "blx" => !op.starts_with("0x") && !op.contains('<'),
        "bx" => op != "lr",
        _ => false,
    }
}

fn extract_target_symbol(operands: &str) -> Option<String> {
    let start = operands.find('<')? + 1;
    let end = operands[start..].find('>')? + start;
    let raw = &operands[start..end];
    let sym = raw.split('+').next().unwrap_or(raw).trim();
    (!sym.is_empty()).then(|| sym.to_string())
}

fn reachable_paths(graph: &BTreeMap<String, FnInfo>, entry: &str) -> BTreeMap<String, Vec<String>> {
    let mut visited: BTreeMap<String, Vec<String>> = BTreeMap::new();
    visited.insert(entry.to_string(), vec![entry.to_string()]);
    let mut queue = VecDeque::from([entry.to_string()]);
    while let Some(cur) = queue.pop_front() {
        let Some(info) = graph.get(&cur) else {
            continue;
        };
        let base = visited.get(&cur).cloned().unwrap_or_default();
        for callee in &info.callees {
            if !visited.contains_key(callee) {
                let mut path = base.clone();
                path.push(callee.clone());
                visited.insert(callee.clone(), path);
                queue.push_back(callee.clone());
            }
        }
    }
    visited
}

fn banned_symbol_reason(mangled: &str, demangled: &str) -> Option<&'static str> {
    if demangled.contains("core::fmt") || mangled.contains("4core3fmt") {
        return Some("core::fmt");
    }
    if demangled.contains("defmt::") || mangled.contains("5defmt") {
        return Some("defmt");
    }
    if mangled.contains("__rust_alloc")
        || mangled.contains("__rg_alloc")
        || demangled.contains("__rust_alloc")
        || demangled.contains("__rg_alloc")
    {
        return Some("heap-alloc");
    }
    if demangled.contains("core::panicking")
        || demangled.contains("rust_begin_unwind")
        || demangled.contains("panic_probe")
        || demangled.contains("::do_panic::")
        || demangled.contains("do_panic")
        || mangled.contains("9panicking")
        || mangled.contains("8do_panic")
        || mangled.contains("rust_begin_unwind")
    {
        return Some("panic-path");
    }
    if is_softfloat_aeabi(mangled) || is_softfloat_aeabi(demangled) {
        return Some("soft-float __aeabi_");
    }
    (is_softint_div_aeabi(mangled) || is_softint_div_aeabi(demangled))
        .then_some("soft-int-div __aeabi_")
}

/// Disallowed real-time / trap instructions in 20 kHz ISR-reachable or core-crate code.
/// `cpsid` masks PRIMASK (firmware uses BASEPRI only); `wfi`/`wfe` stall; `udf`/`bkpt` trap.
fn is_banned_rt_insn(mnemonic: &str) -> bool {
    matches!(
        mnemonic_base(mnemonic),
        "cpsid" | "wfi" | "wfe" | "udf" | "bkpt"
    )
}

/// Software integer division/modulo helpers (64-bit divide on Cortex-M4F has no HW insn).
fn is_softint_div_aeabi(sym: &str) -> bool {
    const PREFIXES: [&str; 6] = [
        "__aeabi_ldivmod",
        "__aeabi_uldivmod",
        "__aeabi_idiv",
        "__aeabi_uidiv",
        "__aeabi_idivmod",
        "__aeabi_uidivmod",
    ];
    PREFIXES.iter().any(|p| sym.starts_with(p))
}

/// Soft-float `__aeabi_*` detection (memory-move `__aeabi_mem*` variants are allowed).
fn is_softfloat_aeabi(sym: &str) -> bool {
    const PREFIXES: [&str; 12] = [
        "__aeabi_f",
        "__aeabi_d",
        "__aeabi_cf",
        "__aeabi_cd",
        "__aeabi_i2f",
        "__aeabi_u2f",
        "__aeabi_l2f",
        "__aeabi_ul2f",
        "__aeabi_i2d",
        "__aeabi_u2d",
        "__aeabi_l2d",
        "__aeabi_ul2d",
    ];
    PREFIXES.iter().any(|p| sym.starts_with(p))
}

fn format_chain(chain: &[String], graph: &BTreeMap<String, FnInfo>) -> String {
    chain
        .iter()
        .map(|s| {
            graph
                .get(s)
                .map(|f| f.demangled.as_str())
                .unwrap_or(s.as_str())
        })
        .collect::<Vec<_>>()
        .join(" -> ")
}

type SymbolMaps = (
    BTreeMap<u64, String>,
    BTreeMap<u64, String>,
    BTreeSet<String>,
);

fn read_symbol_maps(nm: &Path, elf: &Path) -> Result<SymbolMaps, String> {
    let raw = capture(nm, &["-n", elf_str(elf)?])?;
    let dem = capture(nm, &["-n", "--demangle", elf_str(elf)?])?;
    let (mut mangled_by_addr, mut demangled_by_addr, mut function_names) =
        (BTreeMap::new(), BTreeMap::new(), BTreeSet::new());
    for (r, d) in raw.lines().zip(dem.lines()) {
        let Some((addr, kind, name)) = parse_nm_line(r) else {
            continue;
        };
        if !matches!(kind, "T" | "t" | "W" | "w") {
            continue;
        }
        let demangled_name = parse_nm_line(d).map(|(_, _, n)| n).unwrap_or(name);
        mangled_by_addr
            .entry(addr)
            .or_insert_with(|| name.to_string());
        demangled_by_addr
            .entry(addr)
            .or_insert_with(|| demangled_name.to_string());
        function_names.insert(name.to_string());
    }
    Ok((mangled_by_addr, demangled_by_addr, function_names))
}

fn parse_nm_line(line: &str) -> Option<(u64, &str, &str)> {
    let mut it = line.splitn(3, ' ');
    let addr = u64::from_str_radix(it.next()?.trim(), 16).ok()?;
    let kind = it.next()?;
    let name = it.next()?.trim();
    (!name.is_empty()).then_some((addr, kind, name))
}

/// Run `llvm-nm` twice (raw + `--demangle`) and pair symbol names by line.
fn nm_symbol_pairs(nm: &Path, flags: &[&str], obj: &Path) -> Result<Vec<(String, String)>, String> {
    let file = elf_str(obj)?;
    let (mut raw_args, mut dem_args) = (flags.to_vec(), flags.to_vec());
    raw_args.push(file);
    dem_args.extend(["--demangle", file]);
    let raw = capture(nm, &raw_args)?;
    let dem = capture(nm, &dem_args)?;
    Ok(raw
        .lines()
        .zip(dem.lines())
        .filter_map(|(r, d)| {
            Some((
                nm_symbol_name(r)?.to_string(),
                nm_symbol_name(d)?.to_string(),
            ))
        })
        .collect())
}

fn read_demangled_by_mangled(nm: &Path, obj: &Path) -> Result<BTreeMap<String, String>, String> {
    Ok(nm_symbol_pairs(nm, &["--no-sort"], obj)?
        .into_iter()
        .collect())
}

fn read_undefined_symbols(nm: &Path, obj: &Path) -> Result<Vec<(String, String)>, String> {
    nm_symbol_pairs(nm, &["--no-sort", "--undefined-only"], obj)
}

fn nm_symbol_name(line: &str) -> Option<&str> {
    let trimmed = line.trim();
    if trimmed.is_empty() {
        return None;
    }
    if let Some(rest) = trimmed.strip_prefix("U ") {
        return Some(rest.trim());
    }
    let mut parts = trimmed.splitn(3, ' ');
    parts.next()?;
    parts.next()?;
    Some(parts.next()?.trim())
}

fn stack_elf_path() -> Result<PathBuf, String> {
    let release_elf = elf_path()?;
    let bin_name = release_elf
        .file_name()
        .ok_or_else(|| "invalid ELF filename".to_string())?;
    let triple = release_elf
        .parent()
        .and_then(Path::parent)
        .and_then(Path::file_name)
        .ok_or_else(|| "cannot infer target triple from ELF path".to_string())?;
    Ok(Path::new(FW)
        .join(STACK_TARGET_SUBDIR)
        .join(triple)
        .join("release")
        .join(bin_name))
}

fn read_toolchain_channel() -> Result<String, String> {
    let text = std::fs::read_to_string("rust-toolchain.toml")
        .map_err(|e| format!("无法读取 rust-toolchain.toml: {e}"))?;
    text.lines()
        .find_map(|line| {
            line.trim()
                .strip_prefix("channel")?
                .split_once('=')
                .map(|(_, v)| v.trim().trim_matches('"').to_string())
        })
        .ok_or_else(|| "rust-toolchain.toml 缺少 channel 字段".to_string())
}

fn elf_str(path: &Path) -> Result<&str, String> {
    path.to_str()
        .ok_or_else(|| format!("non-UTF-8 path: {}", path.display()))
}

fn load_baseline(path: &Path) -> Option<AuditBaseline> {
    let text = std::fs::read_to_string(path).ok()?;
    let get = |key: &str| {
        text.lines()
            .find_map(|l| l.strip_prefix(&format!("{key}=")).map(str::trim))
    };
    Some(AuditBaseline {
        elf_sha256: get("elf_sha256")?.to_string(),
        isr_bytes: get("isr_bytes")?.parse().ok()?,
        isr_insns: get("isr_insns")?.parse().ok()?,
        reachable_fns: get("reachable_fns")?.parse().ok()?,
    })
}

fn save_baseline_file(path: &Path, base: &AuditBaseline) -> Result<(), String> {
    let body = format!(
        "elf_sha256={}\nisr_bytes={}\nisr_insns={}\nreachable_fns={}\n",
        base.elf_sha256, base.isr_bytes, base.isr_insns, base.reachable_fns
    );
    crate::support::write_atomic(path, &body)
}

/// Pure-std FIPS 180-4 SHA-256.
pub(crate) fn sha256_hex(data: &[u8]) -> String {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
        0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
        0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
        0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
        0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
        0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
        0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2,
    ];
    let mut h: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
        0x5be0cd19,
    ];
    let bit_len = (data.len() as u64).wrapping_mul(8);
    let mut padded = Vec::with_capacity((data.len() + 9).div_ceil(64) * 64);
    padded.extend_from_slice(data);
    padded.push(0x80);
    while padded.len() % 64 != 56 {
        padded.push(0);
    }
    padded.extend_from_slice(&bit_len.to_be_bytes());
    for chunk in padded.as_chunks::<64>().0 {
        let mut w = [0u32; 64];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([
                chunk[i * 4],
                chunk[i * 4 + 1],
                chunk[i * 4 + 2],
                chunk[i * 4 + 3],
            ]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut hh] = h;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let t1 = hh
                .wrapping_add(s1)
                .wrapping_add((e & f) ^ ((!e) & g))
                .wrapping_add(K[i])
                .wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let t2 = s0.wrapping_add((a & b) ^ (a & c) ^ (b & c));
            hh = g;
            g = f;
            f = e;
            e = d.wrapping_add(t1);
            d = c;
            c = b;
            b = a;
            a = t1.wrapping_add(t2);
        }
        for (slot, v) in h.iter_mut().zip([a, b, c, d, e, f, g, hh]) {
            *slot = slot.wrapping_add(v);
        }
    }
    h.iter().map(|word| format!("{word:08x}")).collect()
}

#[cfg(test)]
mod tests {
    use std::collections::{BTreeMap, BTreeSet};

    use super::{
        banned_symbol_reason, check_blackbox_layout, check_memory_placement,
        check_sincos_before_adc, check_symbol_audit_quota, check_symbol_stack_quota,
        check_vector_table, crate_quota_prefixes, firmware_quota_hits, firmware_quota_prefixes,
        missing_quota_hits, parse_objdump_functions, parse_objdump_object, parse_stack_sizes,
        reachable_paths, sha256_hex, unresolved_veneers, worst_case_stack,
    };
    use crate::policy::Quotas;

    const BLACKBOX_NM: &str = "\
20000000 00000000 D __sdata
20000040 00000000 D __edata
20000040 00000000 B __sbss
200007b0 00000000 B __ebss
20014000 00003020 b main::trace::BLACKBOX::h553df1df3e4fd382
";
    const BLACKBOX_HEADERS: &str = "\
Sections:
Idx Name             Size     VMA      LMA      Type
  6 .bss             00000738 20000078 20000078 BSS
  7 .uninit.blackbox 00003020 20014000 20014000 BSS
  8 .uninit          00000758 200007b0 200007b0 BSS
";

    #[test]
    fn blackbox_layout_rejects_reset_clear_overlap_and_non_noload() {
        assert!(check_blackbox_layout(BLACKBOX_NM, BLACKBOX_HEADERS).is_empty());

        let wiped = BLACKBOX_NM.replace("200007b0 00000000 B __ebss", "20017020 00000000 B __ebss");
        assert!(!check_blackbox_layout(&wiped, BLACKBOX_HEADERS).is_empty());

        let data_overlap =
            BLACKBOX_NM.replace("20000040 00000000 D __edata", "20015000 00000000 D __edata");
        assert!(!check_blackbox_layout(&data_overlap, BLACKBOX_HEADERS).is_empty());

        let loaded = BLACKBOX_HEADERS.replace("20014000 20014000 BSS", "20014000 0800cfa0 DATA");
        assert!(!check_blackbox_layout(BLACKBOX_NM, &loaded).is_empty());

        let outside = BLACKBOX_HEADERS.replace("20014000 20014000", "2001f000 2001f000");
        assert!(!check_blackbox_layout(BLACKBOX_NM, &outside).is_empty());

        assert!(
            !check_blackbox_layout("20000040 00000000 B __sbss\n", BLACKBOX_HEADERS).is_empty()
        );
    }

    #[test]
    fn blackbox_layout_requires_exact_symbol_and_matching_size() {
        let backup =
            BLACKBOX_NM.replace("main::trace::BLACKBOX::", "main::trace::BLACKBOX_BACKUP::");
        assert!(check_blackbox_layout(&backup, BLACKBOX_HEADERS)
            .iter()
            .any(|h| h.contains("缺少 `trace::BLACKBOX`")));

        let sized = BLACKBOX_NM.replace(
            "00003020 b main::trace::BLACKBOX",
            "00003000 b main::trace::BLACKBOX",
        );
        assert!(check_blackbox_layout(&sized, BLACKBOX_HEADERS)
            .iter()
            .any(|h| h.contains("大小")));

        let shifted = BLACKBOX_NM.replace(
            "20014000 00003020 b main::trace::BLACKBOX",
            "20014004 00003020 b main::trace::BLACKBOX",
        );
        assert!(check_blackbox_layout(&shifted, BLACKBOX_HEADERS)
            .iter()
            .any(|h| h.contains("必须同址")));
    }

    #[test]
    fn blackbox_layout_allows_empty_data_and_bss() {
        let empty = BLACKBOX_NM
            .replace("20000040 00000000 D __edata", "20000000 00000000 D __edata")
            .replace("20000040 00000000 B __sbss", "200007b0 00000000 B __sbss");
        assert!(check_blackbox_layout(&empty, BLACKBOX_HEADERS).is_empty());
    }

    #[test]
    fn sha256_matches_nist_abc_vector() {
        assert_eq!(
            sha256_hex(b"abc"),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
    }

    #[test]
    fn objdump_call_graph_tracks_direct_calls_and_catches_banned_symbols() {
        let disasm = "\
08000230 <TIM1_UP_TIM16>:
 8000230: b580         \tpush\t{r7, lr}
 8000232: f002 fc19    \tbl\t0x8002abc <helper_ok> @ imm = #0x2832
 8000236: d1fc         \tbne\t0x8000230 <TIM1_UP_TIM16+0x0>
 8000238: bd80         \tpop\t{r7, pc}

08002abc <helper_ok>:
 8002abc: f003 f800    \tbl\t0x8006000 <_ZN4core3fmt5writeE>
 80002ac0: 4770         \tbx\tlr

08006000 <_ZN4core3fmt5writeE>:
 8006000: 4770         \tbx\tlr
";
        let demangled = BTreeMap::from([
            (0x08000230, "TIM1_UP_TIM16".to_string()),
            (0x08002abc, "helper_ok".to_string()),
            (0x08006000, "core::fmt::write".to_string()),
        ]);
        let graph = parse_objdump_functions(disasm, &BTreeMap::new(), &demangled, &BTreeSet::new());
        assert_eq!(graph["TIM1_UP_TIM16"].insns, 4);
        assert_eq!(graph["TIM1_UP_TIM16"].size_bytes, 10);
        assert_eq!(graph["TIM1_UP_TIM16"].indirect_calls, 0);
        let paths = reachable_paths(&graph, "TIM1_UP_TIM16");
        assert_eq!(
            paths["_ZN4core3fmt5writeE"],
            vec!["TIM1_UP_TIM16", "helper_ok", "_ZN4core3fmt5writeE"]
        );
        assert_eq!(
            banned_symbol_reason("_ZN4core3fmt5writeE", "core::fmt::write"),
            Some("core::fmt")
        );
        assert_eq!(
            banned_symbol_reason(
                "_ZN4core3f328do_panic7runtimeE",
                "core::f32::<impl f32>::clamp::do_panic::runtime"
            ),
            Some("panic-path")
        );
        assert_eq!(
            banned_symbol_reason("__aeabi_fadd", "__aeabi_fadd"),
            Some("soft-float __aeabi_")
        );
        assert_eq!(
            banned_symbol_reason("__aeabi_memcpy4", "__aeabi_memcpy4"),
            None
        );
        assert_eq!(
            banned_symbol_reason("__aeabi_uldivmod", "__aeabi_uldivmod"),
            Some("soft-int-div __aeabi_")
        );
        assert_eq!(
            banned_symbol_reason("__aeabi_ldivmod", "__aeabi_ldivmod"),
            Some("soft-int-div __aeabi_")
        );
    }

    #[test]
    fn banned_rt_instructions_caught_while_basepri_barriers_and_veneer_padding_pass() {
        let disasm = "\
10000100 <TIM1_UP_TIM16>:
10000100: f3ef 8011    \tmrs\tr0, basepri
10000104: f3bf 8f5f    \tdmb\tsy
10000108: f3bf 8f6f    \tisb\tsy
1000010c: ee80 0a01    \tvdiv.f32\ts0, s0, s1
10000110: 4770         \tbx\tlr

10000200 <bad_rt>:
10000200: b672         \tcpsid\ti
10000202: bf30         \twfi
10000204: de00         \tudf\t#0
10000206: 4770         \tbx\tlr

08001000 <__Thumbv7ABSLongThunk_ccm>:
 8001000: f240 0c01    \tmovw\tr12, #0x1
 8001004: f2c1 0c00    \tmovt\tr12, #0x1000
 8001008: 4760         \tbx\tr12
 800100a: de00         \tudf\t#0
";
        let graph =
            parse_objdump_functions(disasm, &BTreeMap::new(), &BTreeMap::new(), &BTreeSet::new());
        assert!(graph["TIM1_UP_TIM16"].banned_insns.is_empty());
        assert!(graph["__Thumbv7ABSLongThunk_ccm"].banned_insns.is_empty());
        assert_eq!(
            graph["bad_rt"].banned_insns,
            BTreeSet::from(["cpsid".to_string(), "udf".to_string(), "wfi".to_string()])
        );
    }

    #[test]
    fn quota_presence_detects_renamed_or_moved_symbols() {
        let quotas = Quotas::parse(
            r#"{"isr_stack_limit_bytes": 256, "symbols": [
                {"prefix": "algorithms::motor::service_gate::GainGate::step", "max_bytes": 4600},
                {"prefix": "algorithms::joint::service_fsm::step", "max_bytes": 480},
                {"prefix": "foc_fast_core::motor::chain_pid::Pi::update", "max_bytes": 160},
                {"prefix": "TIM1_UP_TIM16", "max_bytes": 1800},
                {"prefix": "bsp::motor::bus_adc::Adc::take_sample", "max_bytes": 360},
                {"prefix": "bsp::motor::bus_pwm::Pwm::coast", "max_bytes": 96}
            ]}"#,
        )
        .expect("quotas");

        let algorithms = crate_quota_prefixes(&quotas, "algorithms");
        assert_eq!(algorithms.len(), 2);
        let emitted = [
            "algorithms::joint::service_fsm::step::h0123456789abcdef",
            "<algorithms::motor::service_gate::GainGate>::step",
        ];
        assert!(missing_quota_hits("algorithms", &algorithms, emitted.iter().copied()).is_empty());

        let renamed = [
            "algorithms::joint::service_fsm::step::h0123456789abcdef",
            "<algorithms::motor::service_gate::gain::GainGate>::step",
        ];
        let hits = missing_quota_hits("algorithms", &algorithms, renamed.iter().copied());
        assert_eq!(hits.len(), 1, "{hits:?}");
        assert!(hits[0].contains("service_gate::GainGate::step"), "{hits:?}");

        let trait_impl = [
            "algorithms::joint::service_fsm::step",
            "<algorithms::motor::service_gate::GainGate as core::ops::Deref>::step",
        ];
        let hits = missing_quota_hits("algorithms", &algorithms, trait_impl.iter().copied());
        assert_eq!(hits.len(), 1, "{hits:?}");
        assert!(
            hits[0].contains("service_gate::GainGate::step"),
            "a trait impl must not be flattened into the inherent quota name: {hits:?}"
        );

        assert_eq!(crate_quota_prefixes(&quotas, "foc-fast-core").len(), 1);
        let firmware = firmware_quota_prefixes(&quotas);
        let names: Vec<&str> = firmware.iter().map(|quota| quota.prefix.as_str()).collect();
        assert_eq!(
            names,
            vec!["TIM1_UP_TIM16", "bsp::motor::bus_adc::Adc::take_sample"]
        );
        assert!(
            names.contains(&"bsp::motor::bus_adc::Adc::take_sample"),
            "take_sample is an emitted inherent method, not an absent helper"
        );
        assert!(
            !names.contains(&"bsp::motor::bus_pwm::Pwm::coast"),
            "inlined/trimmed BSP helpers must not be demanded as standalone symbols"
        );
    }

    #[test]
    fn firmware_stack_quota_presence_rejects_trimmed_required_symbol() {
        let quotas = Quotas::parse(
            r#"{"isr_stack_limit_bytes": 256, "symbols": [
                {"prefix": "TIM1_UP_TIM16", "max_bytes": 1800, "max_stack_bytes": 160},
                {"prefix": "bsp::motor::bus_adc::Adc::take_sample", "max_bytes": 360},
                {"prefix": "bsp::motor::bus_pwm::Pwm::coast", "max_bytes": 96}
            ]}"#,
        )
        .expect("quotas");
        let present = ["TIM1_UP_TIM16", "<bsp::motor::bus_adc::Adc>::take_sample"];
        assert!(firmware_quota_hits("firmware", &quotas, present.iter().copied()).is_empty());

        let missing_isr = ["<bsp::motor::bus_adc::Adc>::take_sample"];
        let hits = firmware_quota_hits("firmware", &quotas, missing_isr.iter().copied());
        assert_eq!(hits.len(), 1, "{hits:?}");
        assert!(hits[0].contains("TIM1_UP_TIM16"), "{hits:?}");

        let missing_adc = ["TIM1_UP_TIM16"];
        let hits = firmware_quota_hits("firmware", &quotas, missing_adc.iter().copied());
        assert_eq!(hits.len(), 1, "{hits:?}");
        assert!(
            hits[0].contains("Adc::take_sample"),
            "v0 take_sample must satisfy the same required-presence check: {hits:?}"
        );
    }

    #[test]
    fn object_parser_captures_reloc_targets_indirect_calls_and_quota_overruns() {
        let obj_disasm = "\
00000000 <_ZN13foc_fast_core5motor9chain_pid2Pi6update17h7e06a17950c5903aE>:
       0: b580         \tpush\t{r7, lr}
       2: 4780         \tblx\tr0
       4: f7ff fffe    \tbl\t0x4 <self+0x4>
\t\t\t00000004:  R_ARM_THM_CALL\t_ZN4core3f328do_panic7runtimeE
       8: bd80         \tpop\t{r7, pc}
";
        let key = "_ZN13foc_fast_core5motor9chain_pid2Pi6update17h7e06a17950c5903aE";
        let dem = BTreeMap::from([(
            key.to_string(),
            "foc_fast_core::motor::chain_pid::Pi::update::h7e06a17950c5903a".to_string(),
        )]);
        let graph = parse_objdump_object(obj_disasm, &dem);
        let info = &graph[key];
        assert_eq!(info.indirect_calls, 1);
        assert!(info.callees.contains("_ZN4core3f328do_panic7runtimeE"));

        let quotas = Quotas::parse(
            r#"{"isr_stack_limit_bytes": 256, "symbols": [{"prefix": "foc_fast_core::motor::chain_pid::Pi::update", "max_bytes": 4, "max_insns": 2, "max_stack_bytes": 4}]}"#,
        )
        .expect("quotas");
        assert_eq!(check_symbol_audit_quota(info, &quotas).len(), 2);
        assert!(check_symbol_stack_quota(&info.demangled, 8, &quotas).is_some());
        assert!(check_symbol_stack_quota(&info.demangled, 4, &quotas).is_none());
    }

    #[test]
    fn long_branch_veneer_is_followed_into_ccmram_and_not_indirect() {
        let disasm = "\
08000230 <TIM1_UP_TIM16>:
 8000230: f000 f800    \tbl\t0x8001000 <__Thumbv7ABSLongThunk_ccm>
 8000234: 4770         \tbx\tlr

08001000 <__Thumbv7ABSLongThunk_ccm>:
 8001000: f240 0c01    \tmovw\tr12, #0x1
 8001004: f2c1 0c00    \tmovt\tr12, #0x1000
 8001008: 4760         \tbx\tr12
 800100a: d4d4         \tbmi\t0x8000f00 <bogus_padding>

10000000 <ccm_hot>:
10000000: 4770         \tbx\tlr
";
        let graph =
            parse_objdump_functions(disasm, &BTreeMap::new(), &BTreeMap::new(), &BTreeSet::new());
        let thunk = &graph["__Thumbv7ABSLongThunk_ccm"];
        assert_eq!(thunk.veneer_target, Some(0x1000_0001));
        assert_eq!(thunk.veneer_target_sym.as_deref(), Some("ccm_hot"));
        assert_eq!(thunk.indirect_calls, 0);
        assert!(thunk.callees.contains("ccm_hot"));
        assert!(!thunk.callees.contains("bogus_padding"));
        let paths = reachable_paths(&graph, "TIM1_UP_TIM16");
        assert_eq!(
            paths["ccm_hot"],
            vec!["TIM1_UP_TIM16", "__Thumbv7ABSLongThunk_ccm", "ccm_hot"]
        );
        let frames = BTreeMap::from([
            ("TIM1_UP_TIM16".to_string(), 100),
            ("ccm_hot".to_string(), 80),
        ]);
        let worst = worst_case_stack(&graph, &frames, "TIM1_UP_TIM16").expect("acyclic");
        assert_eq!(worst.total_bytes, 180);
        assert!(worst.path.iter().any(|s| s == "ccm_hot"));
    }

    #[test]
    fn unresolved_long_branch_veneer_is_a_hard_failure() {
        let disasm = "\
08000230 <TIM1_UP_TIM16>:
 8000230: f000 f800    \tbl\t0x8001000 <__Thumbv7ABSLongThunk_missing>
 8000234: 4770         \tbx\tlr

08001000 <__Thumbv7ABSLongThunk_missing>:
 8001000: f240 0c01    \tmovw\tr12, #0x1
 8001004: f2c1 0c20    \tmovt\tr12, #0x2000
 8001008: 4760         \tbx\tr12
";
        let graph =
            parse_objdump_functions(disasm, &BTreeMap::new(), &BTreeMap::new(), &BTreeSet::new());
        let unresolved = unresolved_veneers(&graph);
        assert_eq!(unresolved.len(), 1);
        assert!(unresolved[0].contains("0x20000000"));
    }

    #[test]
    fn stack_sizes_parser_and_worst_case_catches_overbudget_callee() {
        let readobj = "\
StackSizes [
  Entry {
    Functions: [TIM1_UP_TIM16]
    Size: 0x68
  }
  Entry {
    Functions: [take_sample]
    Size: 0x18
  }
  Entry {
    Functions: [gain_step]
    Size: 0x1D8
  }
]
";
        let disasm = "\
08000230 <TIM1_UP_TIM16>:
 8000230: f002 fc19    \tbl\t0x8002abc <take_sample>
 8000234: f004 fe91    \tbl\t0x800506c <gain_step>
 8000238: 4770         \tbx\tlr

08002abc <take_sample>:
 8002abc: 4770         \tbx\tlr

0800506c <gain_step>:
 800506c: 4770         \tbx\tlr
";
        let frames = parse_stack_sizes(readobj);
        let graph =
            parse_objdump_functions(disasm, &BTreeMap::new(), &BTreeMap::new(), &BTreeSet::new());
        let worst = worst_case_stack(&graph, &frames, "TIM1_UP_TIM16").expect("acyclic");
        assert_eq!(worst.total_bytes, 104 + 472);
        assert_eq!(worst.path, vec!["TIM1_UP_TIM16", "gain_step"]);
    }

    #[test]
    fn memory_placement_and_vector_table_and_sincos_order_catch_regressions() {
        let good_disasm = "\
080001d8 <Reset>:
 80001d8: 4770         \tbx\tlr

08002708 <init_ccmram>:
 8002708: 4770         \tbx\tlr

08006cbe <rust_begin_unwind>:
 8006cbe: 4770         \tbx\tlr

08008ff2 <HardFault>:
 8008ff2: 4770         \tbx\tlr

10000100 <TIM1_UP_TIM16>:
10000100: f000 f800    \tbl\t0x10000300 <update_encoder_view>
10000104: ee06 1a03    \tvmla.f32\ts2, s12, s6
10000108: f000 f800    \tbl\t0x10000200 <take_sample_bounded>
1000010c: f000 f800    \tbl\t0x10000400 <run_fast_step>
10000110: 4770         \tbx\tlr

10000200 <take_sample_bounded>:
10000200: 4770         \tbx\tlr

10000300 <update_encoder_view>:
10000300: 4770         \tbx\tlr

10000400 <run_fast_step>:
10000400: f000 f800    \tbl\t0x10000500 <clamp_vq_saturated>
10000404: 4770         \tbx\tlr

10000500 <clamp_vq_saturated>:
10000500: 4770         \tbx\tlr
";
        let graph = parse_objdump_functions(
            good_disasm,
            &BTreeMap::new(),
            &BTreeMap::new(),
            &BTreeSet::new(),
        );
        let paths = reachable_paths(&graph, "TIM1_UP_TIM16");
        assert!(check_memory_placement(&graph, &paths).is_empty());
        assert!(check_sincos_before_adc(&graph["TIM1_UP_TIM16"].disasm).is_empty());

        let bad_disasm = good_disasm
            .replace("08008ff2 <HardFault>:", "10000600 <HardFault>:")
            .replace(" 8008ff2:", "10000600:")
            .replace("10000400 <run_fast_step>:", "08004000 <run_fast_step>:")
            .replace("10000400:", " 8004000:")
            .replace("10000404:", " 8004004:");
        let bad_graph = parse_objdump_functions(
            &bad_disasm,
            &BTreeMap::new(),
            &BTreeMap::new(),
            &BTreeSet::new(),
        );
        let hits =
            check_memory_placement(&bad_graph, &reachable_paths(&bad_graph, "TIM1_UP_TIM16"));
        assert!(hits.iter().any(|h| h.contains("HardFault")));
        assert!(hits.iter().any(|h| h.contains("run_fast_step")));

        let no_sincos = "\
10000100: f000 f800    \tbl\t0x10000300 <update_encoder_view>
10000104: f000 f800    \tbl\t0x10000200 <take_sample_bounded>
";
        assert!(!check_sincos_before_adc(no_sincos).is_empty());

        let mut vt = vec![0u8; 42 * 4];
        for slot in [1, 2, 3, 4, 5, 6, 11, 14, 15] {
            vt[slot * 4..slot * 4 + 4].copy_from_slice(&0x0800_01d9u32.to_le_bytes());
        }
        vt[41 * 4..41 * 4 + 4].copy_from_slice(&0x1000_0101u32.to_le_bytes());
        assert!(check_vector_table(&vt, 0x1000_0100).is_empty());
        vt[3 * 4..3 * 4 + 4].copy_from_slice(&0x1000_0601u32.to_le_bytes());
        vt[41 * 4..41 * 4 + 4].copy_from_slice(&0x0800_1001u32.to_le_bytes());
        assert_eq!(check_vector_table(&vt, 0x1000_0100).len(), 2);
    }
}
