//! 最终 Release ELF 与独立 crate 目标码审计（`cargo xtask audit` / `cargo xtask stack`）。
//!
//! 复用工具链自带的 `llvm-objdump`、`llvm-nm` 与 `llvm-readobj`（零外部 crate 依赖）：
//! - `audit [--crate <foc-fast-core|algorithms|motor-safety>] [--save-baseline] [--json]`：
//!   反汇编最终 Release ELF（`TIM1_UP_TIM16` 可达调用图）或独立 crate `thumbv7em-none-eabihf`
//!   目标对象（`--emit=obj`），强制拦截禁用符号（`core::fmt`、`defmt`、`__rust_alloc`、
//!   软浮点 `__aeabi_*`、`core::panicking` / `rust_begin_unwind` / `panic_probe` / `do_panic`）、
//!   间接调用（`blx rN` / 非 `lr` 的 `bx`）与 `governance/quotas.json` 尺寸/指令配额超限。
//! - `stack [--crate <foc-fast-core|algorithms|motor-safety>] [--max-bytes <N>] [--json]`：
//!   开启 `-Z emit-stack-sizes` 解析 `.stack_sizes` 段并校验最坏累计栈深与逐符号栈配额。

use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::path::{Path, PathBuf};
use std::process::Command;

use crate::policy::{json_escape, strip_rust_hash, Quotas};
use crate::{cargo, elf_path, host_triple, rustc_output, tool, FW};

/// 20 kHz 硬件中断入口符号。
const ISR_ENTRY: &str = "TIM1_UP_TIM16";

/// `audit` 基线文件（`.scratch/` 下，不强制入库；`--save-baseline` 更新）。
const AUDIT_BASELINE_PATH: &str = ".scratch/audit-baseline.txt";

/// `audit` 抽取的 ISR 反汇编落盘路径。
const AUDIT_DISASM_PATH: &str = ".scratch/audit-isr.asm";

/// `stack` 专用 target-dir（位于已 gitignore 的 `software/firmware/target/` 内），
/// 避免 `-Z emit-stack-sizes` 污染常规 `release` 缓存。
const STACK_TARGET_SUBDIR: &str = "target/stack-sizes";

/// 独立 crate `thumbv7em-none-eabihf` 审计专用 target-dir（根 workspace 已 gitignore 的 `target/` 内）。
const CRATE_AUDIT_TARGET_DIR: &str = "target/audit-crate";
const CRATE_STACK_TARGET_DIR: &str = "target/stack-crate";

/// 支持独立 `--crate` 目标审计的纯算 crate 白名单。
const ALLOWED_AUDIT_CRATES: [&str; 3] = ["foc-fast-core", "algorithms", "motor-safety"];

/// 单个函数的反汇编摘要。
#[derive(Clone, Debug, PartialEq, Eq)]
struct FnInfo {
    addr: u64,
    mangled: String,
    demangled: String,
    size_bytes: u64,
    insns: usize,
    callees: BTreeSet<String>,
    indirect_calls: usize,
    /// 链接器长跳 veneer 的静态目标地址（`movw r12` + `movt r12` + `bx r12`），保留 Thumb 位。
    veneer_target: Option<u64>,
    /// veneer 目标解析出的符号名；未解析时为 `None`。
    veneer_target_sym: Option<String>,
    disasm: String,
}

/// 未解析的长跳 veneer 目标占位前缀（命中即 FAIL，绝不静默跳过）。
const UNRESOLVED_VENEER_PREFIX: &str = "__ccmram_audit_unresolved_veneer_";

/// 基线快照（`audit --save-baseline` 生成）。
#[derive(Clone, Debug, PartialEq, Eq)]
struct AuditBaseline {
    elf_sha256: String,
    isr_bytes: u64,
    isr_insns: usize,
    reachable_fns: usize,
}

/// 入口：`cargo xtask audit [--crate <foc-fast-core|algorithms|motor-safety>] [--save-baseline] [--json]`。
pub fn run_audit(args: &[String]) -> Result<(), String> {
    let mut save_baseline = false;
    let mut crate_name: Option<String> = None;
    let mut json_out = false;

    let mut i = 0usize;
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
            "--crate" => {
                let Some(val) = args.get(i + 1) else {
                    return Err(audit_usage());
                };
                if !ALLOWED_AUDIT_CRATES.contains(&val.as_str()) {
                    return Err(format!(
                        "unsupported --crate `{val}` (allowed: {})",
                        ALLOWED_AUDIT_CRATES.join(", ")
                    ));
                }
                crate_name = Some(val.clone());
                i += 2;
            }
            other => {
                return Err(format!("{} (unexpected `{other}`)", audit_usage()));
            }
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

    // 1. 编译最终 Release ELF（严禁只看独立 rlib）。
    cargo(&["build", "--release", "--locked"])?;
    let elf = elf_path()?;
    if !elf.is_file() {
        return Err(format!("release ELF 不存在：{}", elf.display()));
    }

    let elf_bytes =
        std::fs::read(&elf).map_err(|e| format!("无法读取 ELF {}: {e}", elf.display()))?;
    let sha256 = sha256_hex(&elf_bytes);

    let bin = llvm_bin_dir()?;
    let objdump = tool(&bin, "llvm-objdump")?;
    let objcopy = tool(&bin, "llvm-objcopy")?;
    let nm = tool(&bin, "llvm-nm")?;

    // 2. 反汇编整份 .text（mangled 用于精确边匹配），再通过 llvm-nm 取 demangled 名称。
    let raw_disasm = run_capture(&objdump, &["-d", elf_str(&elf)?])?;
    let (mangled_map, demangled_map, function_names) = read_symbol_maps(&nm, &elf)?;
    let graph = parse_objdump_functions(&raw_disasm, &mangled_map, &demangled_map, &function_names);

    let unresolved = unresolved_veneers(&graph);
    if !unresolved.is_empty() {
        return Err(format!(
            "audit FAIL: 长跳 veneer 目标无法解析成符号（CCM-SRAM 会变成审计盲区）：{}",
            unresolved.join("; ")
        ));
    }
    let illegal = illegal_veneer_targets(&graph);
    if !illegal.is_empty() {
        return Err(format!(
            "audit FAIL: 长跳 veneer 目标越界：{}",
            illegal.join("; ")
        ));
    }

    let Some(entry) = graph.get(ISR_ENTRY) else {
        return Err(format!(
            "最终 ELF 中找不到 20 kHz ISR 入口符号 `{ISR_ENTRY}`"
        ));
    };

    // 3. 落盘 ISR 入口符号反汇编供人工与 Adjudicator 审计。
    let disasm_flag = format!("--disassemble-symbols={ISR_ENTRY}");
    let entry_demangled_disasm = run_capture(
        &objdump,
        &["-d", "--demangle", &disasm_flag, elf_str(&elf)?],
    )?;
    if let Some(parent) = Path::new(AUDIT_DISASM_PATH).parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    let _ = std::fs::write(AUDIT_DISASM_PATH, &entry_demangled_disasm);

    // 4. BFS 构造从 TIM1_UP_TIM16 出发的完整静态可达调用图、禁用符号、间接调用与配额判定。
    let paths = reachable_paths(&graph, ISR_ENTRY);
    let mut banned_hits: Vec<String> = Vec::new();
    let mut indirect_hits: Vec<String> = Vec::new();
    let mut quota_hits: Vec<String> = Vec::new();
    let mut layout_hits: Vec<String> = Vec::new();

    for (sym, chain) in &paths {
        let demangled = graph
            .get(sym)
            .map(|f| f.demangled.as_str())
            .unwrap_or(sym.as_str());
        if let Some(reason) = banned_symbol_reason(sym, demangled) {
            let pretty_chain = format_chain(chain, &graph);
            banned_hits.push(format!("{reason}: {pretty_chain}"));
        }
        if let Some(info) = graph.get(sym) {
            if info.indirect_calls > 0 {
                indirect_hits.push(format!(
                    "{} ({} indirect call(s))",
                    info.demangled, info.indirect_calls
                ));
            }
            quota_hits.extend(check_symbol_audit_quota(info, &quotas));
        }
    }

    // 4b. 机械防回归：CCM 热路径落位、安全底线留守 Flash、向量表槽位与 ADC 窗内 sin_cos 顺序。
    layout_hits.extend(check_memory_placement(&graph, &paths));
    layout_hits.extend(check_sincos_before_adc(&entry.disasm));
    let vec_tmp = std::env::temp_dir().join(format!("mit-motor-vec-{}.bin", std::process::id()));
    let vec_ok = Command::new(&objcopy)
        .args(["-O", "binary", "-j", ".vector_table", elf_str(&elf)?])
        .arg(&vec_tmp)
        .status()
        .map_err(|e| format!("cannot run {}: {e}", objcopy.display()))?
        .success();
    if vec_ok {
        let vec_bytes =
            std::fs::read(&vec_tmp).map_err(|e| format!("cannot read vector table binary: {e}"))?;
        let _ = std::fs::remove_file(&vec_tmp);
        layout_hits.extend(check_vector_table(&vec_bytes, entry.addr));
    } else {
        let _ = std::fs::remove_file(&vec_tmp);
        layout_hits.push("llvm-objcopy 提取 `.vector_table` 失败".to_string());
    }

    let pass = banned_hits.is_empty()
        && indirect_hits.is_empty()
        && quota_hits.is_empty()
        && layout_hits.is_empty();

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

    if json_out {
        let mut combined_quota = quota_hits.clone();
        combined_quota.extend(layout_hits.iter().cloned());
        println!(
            "{}",
            format_audit_json(
                "firmware",
                &sha256[..16],
                paths.len(),
                &paths
                    .keys()
                    .filter_map(|k| graph.get(k))
                    .collect::<Vec<_>>(),
                &banned_hits,
                &indirect_hits,
                &combined_quota,
                pass,
            )
        );
    } else {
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
        for (sym, chain) in &paths {
            let info = graph.get(sym);
            let bytes = info.map(|f| f.size_bytes).unwrap_or(0);
            let insns = info.map(|f| f.insns).unwrap_or(0);
            let label = info.map(|f| f.demangled.as_str()).unwrap_or(sym.as_str());
            let depth = chain.len().saturating_sub(1);
            println!("    [d={depth}] {bytes:>5} B  {insns:>4} insns  {label}");
        }

        let veneers: Vec<&FnInfo> = paths
            .keys()
            .filter_map(|sym| graph.get(sym))
            .filter(|info| info.veneer_target.is_some())
            .collect();
        if !veneers.is_empty() {
            println!("  long-branch veneers (followed, not treated as indirect):");
            for info in veneers {
                if let Some(raw) = info.veneer_target {
                    let target = info
                        .veneer_target_sym
                        .as_deref()
                        .and_then(|sym| graph.get(sym))
                        .map(|f| f.demangled.as_str())
                        .or(info.veneer_target_sym.as_deref())
                        .unwrap_or("?");
                    println!("    {} -> {} @ 0x{:08x}", info.demangled, target, raw & !1);
                }
            }
        }

        let ccm: Vec<(&str, &Vec<String>)> = paths
            .iter()
            .filter(|(sym, _)| {
                graph
                    .get(*sym)
                    .is_some_and(|info| (0x1000_0000..0x1000_8000).contains(&info.addr))
            })
            .map(|(sym, chain)| (sym.as_str(), chain))
            .collect();
        if !ccm.is_empty() {
            println!("  CCM-SRAM reachable call chains:");
            for (sym, chain) in ccm {
                let label = graph.get(sym).map(|f| f.demangled.as_str()).unwrap_or(sym);
                println!("    {label}  <= {}", format_chain(chain, &graph));
            }
        }

        if let Some(base) = load_baseline(Path::new(AUDIT_BASELINE_PATH)) {
            let d_bytes = entry.size_bytes as i64 - base.isr_bytes as i64;
            let d_insns = entry.insns as i64 - base.isr_insns as i64;
            let d_reach = paths.len() as i64 - base.reachable_fns as i64;
            println!(
                "  baseline  : {}  delta_bytes={:+} B  delta_insns={:+}  delta_reachable={:+}",
                base.elf_sha256, d_bytes, d_insns, d_reach
            );
        } else {
            println!("  baseline  : (none; run `cargo xtask audit --save-baseline` to record)");
        }
        if save_baseline {
            println!("  saved baseline -> {AUDIT_BASELINE_PATH}");
        }
        println!();
    }

    if pass {
        if !json_out {
            println!(
                "audit: PASS —— {ISR_ENTRY} 可达链（{} 符号）无禁用符号、无间接调用、满足配额",
                paths.len()
            );
        }
        Ok(())
    } else {
        if !json_out {
            println!("audit: FAIL —— {ISR_ENTRY} 审计未通过：");
            for hit in &banned_hits {
                println!("  [banned]   {hit}");
            }
            for hit in &indirect_hits {
                println!("  [indirect] {hit}");
            }
            for hit in &quota_hits {
                println!("  [quota]    {hit}");
            }
            for hit in &layout_hits {
                println!("  [layout]   {hit}");
            }
        }
        Err(format!(
            "audit FAIL: banned={} indirect={} quota={} layout={}",
            banned_hits.len(),
            indirect_hits.len(),
            quota_hits.len(),
            layout_hits.len()
        ))
    }
}

/// 独立 crate `thumbv7em-none-eabihf` 目标对象审计（`--emit=obj`，不依赖 `main.rs` 链接）。
fn run_crate_audit(pkg: &str, quotas: &Quotas, json_out: bool) -> Result<(), String> {
    let obj = compile_crate_obj(pkg, CRATE_AUDIT_TARGET_DIR, false)?;
    let obj_bytes =
        std::fs::read(&obj).map_err(|e| format!("无法读取对象文件 {}: {e}", obj.display()))?;
    let sha256 = sha256_hex(&obj_bytes);

    let bin = llvm_bin_dir()?;
    let objdump = tool(&bin, "llvm-objdump")?;
    let nm = tool(&bin, "llvm-nm")?;

    // `-d -r` 同时打印重定位目标，捕获未链接 `.o` 内的跨函数 `bl`/`b` 目标。
    let raw_disasm = run_capture(&objdump, &["-d", "-r", elf_str(&obj)?])?;
    let demangled_by_mangled = read_demangled_by_mangled(&nm, &obj)?;
    let graph = parse_objdump_object(&raw_disasm, &demangled_by_mangled);
    if graph.is_empty() {
        return Err(format!(
            "audit --crate {pkg} FAIL: 目标对象 {} 中未发射任何函数符号（拒绝静默空通过）",
            obj.display()
        ));
    }

    let undef_syms = read_undefined_symbols(&nm, &obj)?;
    let mut banned_hits = Vec::new();
    let mut indirect_hits = Vec::new();
    let mut quota_hits = Vec::new();

    for info in graph.values() {
        if info.indirect_calls > 0 {
            indirect_hits.push(format!(
                "{} ({} indirect call(s))",
                info.demangled, info.indirect_calls
            ));
        }
        for callee in &info.callees {
            let callee_dem = demangled_by_mangled
                .get(callee)
                .map(String::as_str)
                .unwrap_or(callee.as_str());
            if let Some(reason) = banned_symbol_reason(callee, callee_dem) {
                banned_hits.push(format!("{reason}: {} -> {callee_dem}", info.demangled));
            }
        }
        quota_hits.extend(check_symbol_audit_quota(info, quotas));
    }

    for (mangled, demangled) in &undef_syms {
        if let Some(reason) = banned_symbol_reason(mangled, demangled) {
            let entry = format!("{reason}: unresolved {demangled}");
            if !banned_hits.iter().any(|h| h.contains(demangled)) {
                banned_hits.push(entry);
            }
        }
    }

    let pass = banned_hits.is_empty() && indirect_hits.is_empty() && quota_hits.is_empty();
    let fns: Vec<&FnInfo> = graph.values().collect();

    if json_out {
        println!(
            "{}",
            format_audit_json(
                pkg,
                &sha256[..16],
                fns.len(),
                &fns,
                &banned_hits,
                &indirect_hits,
                &quota_hits,
                pass,
            )
        );
    } else {
        println!("Crate target audit ({pkg}, thumbv7em-none-eabihf --emit=obj)");
        println!("  obj       : {}", obj.display());
        println!("  sha256    : {}", &sha256[..16]);
        println!("  emitted   : {} function(s)", fns.len());
        for info in &fns {
            println!(
                "    {:>5} B  {:>4} insns  {}",
                info.size_bytes, info.insns, info.demangled
            );
        }
        println!();
    }

    if pass {
        if !json_out {
            println!(
                "audit ({pkg}): PASS —— {} 个发射函数无禁用符号、无间接调用、满足配额",
                fns.len()
            );
        }
        Ok(())
    } else {
        if !json_out {
            println!("audit ({pkg}): FAIL ——");
            for hit in &banned_hits {
                println!("  [banned]   {hit}");
            }
            for hit in &indirect_hits {
                println!("  [indirect] {hit}");
            }
            for hit in &quota_hits {
                println!("  [quota]    {hit}");
            }
        }
        Err(format!(
            "audit --crate {pkg} FAIL: banned={} indirect={} quota={}",
            banned_hits.len(),
            indirect_hits.len(),
            quota_hits.len()
        ))
    }
}

/// 入口：`cargo xtask stack [--crate <foc-fast-core|algorithms|motor-safety>] [--max-bytes <N>] [--json]`。
pub fn run_stack(args: &[String]) -> Result<(), String> {
    let quotas = Quotas::load()?;
    let mut limit_override: Option<u64> = None;
    let mut crate_name: Option<String> = None;
    let mut json_out = false;

    let mut i = 0usize;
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
            "--crate" => {
                let Some(val) = args.get(i + 1) else {
                    return Err(stack_usage());
                };
                if !ALLOWED_AUDIT_CRATES.contains(&val.as_str()) {
                    return Err(format!(
                        "unsupported --crate `{val}` (allowed: {})",
                        ALLOWED_AUDIT_CRATES.join(", ")
                    ));
                }
                crate_name = Some(val.clone());
                i += 2;
            }
            "--json" => {
                json_out = true;
                i += 1;
            }
            other => {
                return Err(format!("{} (unexpected `{other}`)", stack_usage()));
            }
        }
    }

    if let Some(pkg) = crate_name {
        let default_cap = quotas
            .crate_stack_limit_bytes
            .get(&pkg)
            .copied()
            .unwrap_or(quotas.isr_stack_limit_bytes);
        let limit = limit_override.unwrap_or(default_cap);
        return run_crate_stack(&pkg, limit, &quotas, json_out);
    }

    let limit = limit_override.unwrap_or(quotas.isr_stack_limit_bytes);

    // 1. 开启 -Z emit-stack-sizes 编译独立 target-dir 的最终 Release ELF。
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
    let elf_bytes = std::fs::read(&stack_elf)
        .map_err(|e| format!("无法读取 ELF {}: {e}", stack_elf.display()))?;
    let sha256 = sha256_hex(&elf_bytes);

    let bin = llvm_bin_dir()?;
    let readobj = tool(&bin, "llvm-readobj")?;
    let objdump = tool(&bin, "llvm-objdump")?;
    let nm = tool(&bin, "llvm-nm")?;

    // 2. 解析 .stack_sizes 段与静态调用图。
    let stack_out = run_capture(&readobj, &["--stack-sizes", elf_str(&stack_elf)?])?;
    let frame_sizes = parse_stack_sizes(&stack_out);

    let raw_disasm = run_capture(&objdump, &["-d", elf_str(&stack_elf)?])?;
    let (mangled_map, demangled_map, function_names) = read_symbol_maps(&nm, &stack_elf)?;
    let graph = parse_objdump_functions(&raw_disasm, &mangled_map, &demangled_map, &function_names);

    if !graph.contains_key(ISR_ENTRY) {
        return Err(format!("stack-sizes ELF 缺少 `{ISR_ENTRY}`"));
    }

    let unresolved = unresolved_veneers(&graph);
    if !unresolved.is_empty() {
        return Err(format!(
            "stack FAIL: 长跳 veneer 目标无法解析（栈深链会断在 CCM-SRAM 入口）：{}",
            unresolved.join("; ")
        ));
    }
    let illegal = illegal_veneer_targets(&graph);
    if !illegal.is_empty() {
        return Err(format!(
            "stack FAIL: 长跳 veneer 目标越界：{}",
            illegal.join("; ")
        ));
    }

    let paths = reachable_paths(&graph, ISR_ENTRY);
    let worst = worst_case_stack(&graph, &frame_sizes, ISR_ENTRY)?;

    let mut missing_frames = Vec::new();
    let mut quota_hits = Vec::new();
    for sym in paths.keys() {
        let label = graph
            .get(sym)
            .map(|f| f.demangled.as_str())
            .unwrap_or(sym.as_str());
        if let Some(sz) = frame_sizes.get(sym) {
            if let Some(hit) = check_symbol_stack_quota(label, *sz, &quotas) {
                quota_hits.push(hit);
            }
        } else if sym == ISR_ENTRY {
            missing_frames.push(sym.clone());
        }
    }

    let pass = missing_frames.is_empty() && worst.total_bytes <= limit && quota_hits.is_empty();

    if json_out {
        println!(
            "{{\n  \"target\": \"firmware\",\n  \"sha256\": \"{}\",\n  \"limit_bytes\": {limit},\n  \"worst_case_bytes\": {},\n  \"worst_path\": \"{}\",\n  \"quota_violations\": {},\n  \"pass\": {pass}\n}}",
            &sha256[..16],
            worst.total_bytes,
            json_escape(&format_chain(&worst.path, &graph)),
            quota_hits.len()
        );
    } else {
        println!("ISR stack gate (-Z emit-stack-sizes, final Release ELF)");
        println!("  elf       : {}", stack_elf.display());
        println!("  sha256    : {}", &sha256[..16]);
        println!("  threshold : <= {limit} B (software frames only; excludes HW exception frame 32 B / 104 B with FPU)");
        println!("  reachable frames from {ISR_ENTRY}:");
        for sym in paths.keys() {
            let label = graph
                .get(sym)
                .map(|f| f.demangled.as_str())
                .unwrap_or(sym.as_str());
            match frame_sizes.get(sym) {
                Some(sz) => println!("    {sz:>5} B  {label}"),
                None => println!("      n/a  {label}  (no .stack_sizes entry)"),
            }
        }
        println!(
            "  worst-case: {} B  path: {}",
            worst.total_bytes,
            format_chain(&worst.path, &graph)
        );
        println!();
    }

    if !pass {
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
    } else {
        if !json_out {
            println!(
                "stack: PASS —— {ISR_ENTRY} 最坏累计栈消耗 {} B <= {} B（逐符号配额全过）",
                worst.total_bytes, limit
            );
        }
        Ok(())
    }
}

/// 独立 crate `thumbv7em-none-eabihf` 栈深门禁（`-Z emit-stack-sizes --emit=obj`）。
fn run_crate_stack(pkg: &str, limit: u64, quotas: &Quotas, json_out: bool) -> Result<(), String> {
    let obj = compile_crate_obj(pkg, CRATE_STACK_TARGET_DIR, true)?;
    let obj_bytes =
        std::fs::read(&obj).map_err(|e| format!("无法读取对象文件 {}: {e}", obj.display()))?;
    let sha256 = sha256_hex(&obj_bytes);

    let bin = llvm_bin_dir()?;
    let readobj = tool(&bin, "llvm-readobj")?;
    let objdump = tool(&bin, "llvm-objdump")?;
    let nm = tool(&bin, "llvm-nm")?;

    let stack_out = run_capture(&readobj, &["--stack-sizes", elf_str(&obj)?])?;
    let frame_sizes = parse_stack_sizes(&stack_out);
    if frame_sizes.is_empty() {
        return Err(format!(
            "stack --crate {pkg} FAIL: 目标对象 {} 缺少 .stack_sizes 记录（拒绝静默空通过）",
            obj.display()
        ));
    }

    let raw_disasm = run_capture(&objdump, &["-d", "-r", elf_str(&obj)?])?;
    let demangled_by_mangled = read_demangled_by_mangled(&nm, &obj)?;
    let graph = parse_objdump_object(&raw_disasm, &demangled_by_mangled);
    if graph.is_empty() {
        return Err(format!(
            "stack --crate {pkg} FAIL: 目标对象 {} 未发射任何函数符号",
            obj.display()
        ));
    }

    let mut worst_bytes = 0u64;
    let mut worst_path: Vec<String> = Vec::new();
    let mut quota_hits = Vec::new();

    for (sym, info) in &graph {
        if let Some(sz) = frame_sizes.get(sym) {
            if let Some(hit) = check_symbol_stack_quota(&info.demangled, *sz, quotas) {
                quota_hits.push(hit);
            }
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
            "{{\n  \"target\": \"{}\",\n  \"sha256\": \"{}\",\n  \"emitted_fns\": {},\n  \"limit_bytes\": {limit},\n  \"worst_case_bytes\": {worst_bytes},\n  \"worst_path\": \"{}\",\n  \"quota_violations\": {},\n  \"pass\": {pass}\n}}",
            json_escape(pkg),
            &sha256[..16],
            graph.len(),
            json_escape(&format_chain(&worst_path, &graph)),
            quota_hits.len()
        );
    } else {
        println!("Crate stack gate ({pkg}, -Z emit-stack-sizes --emit=obj)");
        println!("  obj       : {}", obj.display());
        println!("  sha256    : {}", &sha256[..16]);
        println!("  threshold : <= {limit} B");
        for (sym, info) in &graph {
            match frame_sizes.get(sym) {
                Some(sz) => println!("    {sz:>5} B  {}", info.demangled),
                None => println!("      n/a  {}", info.demangled),
            }
        }
        println!(
            "  worst-case: {worst_bytes} B  path: {}",
            format_chain(&worst_path, &graph)
        );
        println!();
    }

    if !pass {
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
    } else {
        if !json_out {
            println!("stack ({pkg}): PASS —— 最坏累计栈深 {worst_bytes} B <= {limit} B");
        }
        Ok(())
    }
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

fn check_symbol_audit_quota(info: &FnInfo, quotas: &Quotas) -> Vec<String> {
    let mut hits = Vec::new();
    let Some(q) = quotas.find_symbol(&info.demangled) else {
        return hits;
    };
    let name = strip_rust_hash(&info.demangled);
    if let Some(max_b) = q.max_bytes {
        if info.size_bytes > max_b {
            hits.push(format!(
                "{name}: size {} B > quota {max_b} B",
                info.size_bytes
            ));
        }
    }
    if let Some(max_i) = q.max_insns {
        if info.insns > max_i {
            hits.push(format!(
                "{name}: {} insns > quota {max_i} insns",
                info.insns
            ));
        }
    }
    hits
}

fn check_symbol_stack_quota(demangled: &str, stack_bytes: u64, quotas: &Quotas) -> Option<String> {
    let q = quotas.find_symbol(demangled)?;
    let max_s = q.max_stack_bytes?;
    if stack_bytes > max_s {
        Some(format!(
            "{}: frame {stack_bytes} B > quota {max_s} B",
            strip_rust_hash(demangled)
        ))
    } else {
        None
    }
}

#[allow(clippy::too_many_arguments)]
fn format_audit_json(
    target: &str,
    sha16: &str,
    fn_count: usize,
    fns: &[&FnInfo],
    banned: &[String],
    indirect: &[String],
    quotas: &[String],
    pass: bool,
) -> String {
    let mut sym_rows = Vec::with_capacity(fns.len());
    for f in fns {
        sym_rows.push(format!(
            "    {{\"symbol\": \"{}\", \"bytes\": {}, \"insns\": {}, \"indirect_calls\": {}}}",
            json_escape(strip_rust_hash(&f.demangled)),
            f.size_bytes,
            f.insns,
            f.indirect_calls
        ));
    }
    format!(
        "{{\n  \"target\": \"{}\",\n  \"sha256\": \"{sha16}\",\n  \"function_count\": {fn_count},\n  \"banned_count\": {},\n  \"indirect_count\": {},\n  \"quota_violation_count\": {},\n  \"pass\": {pass},\n  \"functions\": [\n{}\n  ]\n}}",
        json_escape(target),
        banned.len(),
        indirect.len(),
        quotas.len(),
        sym_rows.join(",\n")
    )
}

fn audit_usage() -> String {
    "usage: cargo xtask audit [--crate <foc-fast-core|algorithms|motor-safety>] [--save-baseline] [--json]"
        .to_string()
}

fn stack_usage() -> String {
    "usage: cargo xtask stack [--crate <foc-fast-core|algorithms|motor-safety>] [--max-bytes <N>] [--json]"
        .to_string()
}

struct WorstStack {
    total_bytes: u64,
    path: Vec<String>,
}

/// 在 DAG 上求从 `entry` 出发的最大累计栈消耗；若发现递归环直接返回 Err。
fn worst_case_stack(
    graph: &BTreeMap<String, FnInfo>,
    frames: &BTreeMap<String, u64>,
    entry: &str,
) -> Result<WorstStack, String> {
    let mut visiting = BTreeSet::new();
    let mut memo: BTreeMap<String, (u64, Vec<String>)> = BTreeMap::new();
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

    let self_frame = frames.get(node).copied().unwrap_or(0);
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
    let mut path = Vec::with_capacity(1 + best_tail.len());
    path.push(node.to_string());
    path.extend(best_tail);
    let total = self_frame.saturating_add(best_sub);
    memo.insert(node.to_string(), (total, path.clone()));
    Ok((total, path))
}

/// 解析 `llvm-readobj --stack-sizes` 输出，返回 `mangled_symbol -> stack_bytes`。
fn parse_stack_sizes(text: &str) -> BTreeMap<String, u64> {
    let mut map = BTreeMap::new();
    let mut cur_fns: Vec<String> = Vec::new();

    for raw in text.lines() {
        let line = raw.trim();
        if let Some(rest) = line.strip_prefix("Functions:") {
            let inner = rest.trim().trim_start_matches('[').trim_end_matches(']');
            cur_fns = inner
                .split(',')
                .map(|s| s.trim().to_string())
                .filter(|s| !s.is_empty())
                .collect();
        } else if let Some(rest) = line.strip_prefix("Size:") {
            let val = rest.trim();
            let parsed =
                if let Some(hex) = val.strip_prefix("0x").or_else(|| val.strip_prefix("0X")) {
                    u64::from_str_radix(hex, 16).ok()
                } else {
                    val.parse::<u64>().ok()
                };
            if let Some(size) = parsed {
                for f in cur_fns.drain(..) {
                    map.entry(f)
                        .and_modify(|prev| {
                            if size > *prev {
                                *prev = size;
                            }
                        })
                        .or_insert(size);
                }
            }
        }
    }
    map
}

/// 解析已链接 ELF 的 `llvm-objdump -d <elf>` 构建函数表与直接调用边。
///
/// 已链接 ELF 会在 Flash ↔ CCM-SRAM 之间插入长跳 veneer（`movw r12/movt r12/bx r12`）；
/// 这里把 veneer 的静态目标解析成真实符号并加入调用边，保证 `audit` 与 `stack`
/// 继续穿透到 CCM-SRAM，而不是把 `bx r12` 当成间接调用或断链。
fn parse_objdump_functions(
    disasm: &str,
    mangled_by_addr: &BTreeMap<u64, String>,
    demangled_by_addr: &BTreeMap<u64, String>,
    function_names: &BTreeSet<String>,
) -> BTreeMap<String, FnInfo> {
    parse_objdump_inner(
        disasm,
        |addr, sym| {
            // 链接脚本符号（如 `_sccmram`）可能与函数同地址并成为 objdump 标签；
            // 只在这种情况下改用 nm 的真实函数名，避免把链接符号当成函数。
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

/// 解析未链接 `.o` 的 `llvm-objdump -d -r <obj>`（各 section 地址均从 0 起，按 mangled 名查 demangled）。
fn parse_objdump_object(
    disasm: &str,
    demangled_by_mangled: &BTreeMap<String, String>,
) -> BTreeMap<String, FnInfo> {
    parse_objdump_inner(
        disasm,
        |_addr, sym| {
            let demangled = demangled_by_mangled
                .get(sym)
                .cloned()
                .unwrap_or_else(|| sym.to_string());
            (sym.to_string(), demangled)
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
                veneer_target: None,
                veneer_target_sym: None,
                disasm: String::new(),
            });
            continue;
        }

        let Some(ref mut info) = current else {
            continue;
        };

        // 未链接 `.o` 文件的重定位行（如 `000000b8:  R_ARM_THM_CALL\t_ZN...`）。
        if let Some(reloc_target) = parse_reloc_call_target(line) {
            if reloc_target != info.mangled {
                info.callees.insert(reloc_target);
            }
            continue;
        }

        if let Some((insn_addr, byte_len, mnemonic, operands)) = parse_insn_line(line) {
            info.disasm.push_str(line);
            info.disasm.push('\n');
            last_end_addr = insn_addr + byte_len;
            if !mnemonic.starts_with('.') {
                info.insns += 1;
            }
            if is_indirect_call(mnemonic, operands) {
                info.indirect_calls += 1;
            } else if is_branch_or_call(mnemonic) {
                if let Some(target) = extract_target_symbol(operands) {
                    if target != info.mangled {
                        info.callees.insert(target);
                    }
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

/// 计算函数尺寸；链接后的 ELF 里再识别长跳 veneer 并清掉其伪调用边/间接调用计数。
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
    // veneer 的 `bx r12` 是链接器生成的静态跳转，不是间接调用；后面的填充字节
    // 还可能被反汇编成伪指令（如 `bmi`），所以清空解析阶段收集的所有调用边。
    info.indirect_calls = 0;
    info.callees.clear();
}

/// 识别 `movw r12, #lo; movt r12, #hi; bx r12` 固定序列并返回静态目标地址。
fn detect_veneer(disasm: &str) -> Option<u64> {
    let mut insns = disasm.lines().filter_map(parse_insn_line);
    let (_, _, m0, o0) = insns.next()?;
    let (_, _, m1, o1) = insns.next()?;
    let (_, _, m2, o2) = insns.next()?;
    if mnemonic_base(m0) != "movw" || mnemonic_base(m1) != "movt" || mnemonic_base(m2) != "bx" {
        return None;
    }
    if !is_r12(o0) || !is_r12(o1) || !is_r12(o2) {
        return None;
    }
    let lo = parse_immediate(o0)?;
    let hi = parse_immediate(o1)?;
    Some((hi << 16) | lo)
}

fn mnemonic_base(mnemonic: &str) -> &str {
    mnemonic.split('.').next().unwrap_or(mnemonic)
}

/// `r12, #0x1234` → true；接受 LLVM 的 `r12` 与 ARM 别名 `ip`。
fn is_r12(operands: &str) -> bool {
    let op = operands.split('@').next().unwrap_or(operands).trim();
    let reg = op.split(',').next().unwrap_or(op).trim();
    reg == "r12" || reg == "ip"
}

/// 从 `r12, #0x1234` 中取 `#` 后的 16 位立即数。
fn parse_immediate(operands: &str) -> Option<u64> {
    let (_, rest) = operands.split_once('#')?;
    let token = rest
        .split(|c: char| c == ',' || c.is_whitespace())
        .next()?
        .trim();
    let parsed = if let Some(hex) = token
        .strip_prefix("0x")
        .or_else(|| token.strip_prefix("0X"))
    {
        u64::from_str_radix(hex, 16).ok()?
    } else {
        token.parse::<u64>().ok()?
    };
    (parsed <= u32::from(u16::MAX) as u64).then_some(parsed)
}

/// 把 veneer 的静态目标地址解析成函数符号；未解析的目标写成显式占位符，由调用方 FAIL。
fn resolve_veneers(map: &mut BTreeMap<String, FnInfo>) {
    let ranges: Vec<(u64, u64, String)> = map
        .values()
        .map(|f| (f.addr, f.size_bytes, f.mangled.clone()))
        .collect();

    for info in map.values_mut() {
        let Some(raw) = info.veneer_target else {
            continue;
        };
        // `bx r12` 的目标带 Thumb 位；查符号时清掉。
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

/// 收集未解析的 veneer 目标（`audit` / `stack` 都必须 FAIL，不能把 CCM-SRAM 变成盲区）。
fn unresolved_veneers(graph: &BTreeMap<String, FnInfo>) -> Vec<String> {
    let mut hits = Vec::new();
    for info in graph.values() {
        for callee in &info.callees {
            if callee.starts_with(UNRESOLVED_VENEER_PREFIX) {
                hits.push(format!(
                    "{} -> {}",
                    info.demangled,
                    callee.trim_start_matches(UNRESOLVED_VENEER_PREFIX)
                ));
            }
        }
    }
    hits
}

/// veneer 目标必须落在 Flash bank 1 或 CCM-SRAM 的合法符号区间。
fn veneer_target_in_legal_region(raw: u64) -> bool {
    let addr = raw & !1;
    (0x0800_0000..0x0801_0000).contains(&addr) || (0x1000_0000..0x1000_8000).contains(&addr)
}

/// 收集越界的 veneer 目标（例如链接脚本把热路径放到未声明的内存）。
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

const FLASH_BANK1_START: u64 = 0x0800_0000;
const FLASH_BANK1_END: u64 = 0x0801_0000;
const CCMRAM_START: u64 = 0x1000_0000;
const CCMRAM_END: u64 = 0x1000_8000;

/// 核验 20 kHz 热路径落入 0-WS CCM-SRAM，而复位/异常处理/搬运函数 100% 留守 Flash bank 1。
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
            continue;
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
            continue;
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

/// 核验向量表：系统异常全部指向 Flash bank 1，IRQ25 (`TIM1_UP_TIM16`) 指向 CCM-SRAM 入口。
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
        let addr = raw & !1;
        if (raw & 1) == 0 || !(FLASH_BANK1_START..FLASH_BANK1_END).contains(&addr) {
            hits.push(format!(
                "向量表槽位 {slot} ({name}) = 0x{raw:08x} 非合法 Flash bank 1 Thumb 入口"
            ));
        }
    }

    let isr_raw = read_slot(TIM1_UP_SLOT);
    let expected_raw = expected_isr_addr | 1;
    let isr_addr = isr_raw & !1;
    if isr_raw != expected_raw || !(CCMRAM_START..CCMRAM_END).contains(&isr_addr) {
        hits.push(format!(
            "向量表 IRQ25 (TIM1_UP_TIM16) = 0x{isr_raw:08x}，期望 CCM-SRAM 入口 0x{expected_raw:08x}"
        ));
    }

    hits
}

/// 核验 `TIM1_UP_TIM16` 在进入 ADC 采样前执行 `sin_cos` 浮点多项式（与 592 cyc 转换窗重叠）。
fn check_sincos_before_adc(isr_disasm: &str) -> Vec<String> {
    let mut enc_addr: Option<u64> = None;
    let mut fpu_addr: Option<u64> = None;
    let mut adc_addr: Option<u64> = None;

    for line in isr_disasm.lines() {
        let Some((addr, _, mnemonic, operands)) = parse_insn_line(line) else {
            continue;
        };
        if enc_addr.is_none() && operands.contains("update_encoder_view") {
            enc_addr = Some(addr);
        }
        if adc_addr.is_none()
            && (operands.contains("take_sample") || operands.contains("take_sample_bounded"))
        {
            adc_addr = Some(addr);
        }
        if enc_addr.is_some()
            && adc_addr.is_none()
            && fpu_addr.is_none()
            && matches!(mnemonic_base(mnemonic), "vmla" | "vfma" | "vfnma" | "vmls")
        {
            fpu_addr = Some(addr);
        }
    }

    match (enc_addr, fpu_addr, adc_addr) {
        (Some(e), Some(f), Some(a)) if e < f && f < a => Vec::new(),
        _ => vec![format!(
            "TIM1_UP_TIM16 反汇编未满足 `update_encoder_view < sin_cos(FPU) < take_sample` 顺序（enc={enc_addr:?}, fpu={fpu_addr:?}, adc={adc_addr:?}）"
        )],
    }
}

fn parse_reloc_call_target(line: &str) -> Option<String> {
    let trimmed = line.trim();
    let (_, after_colon) = trimmed.split_once(':')?;
    let mut parts = after_colon.split_whitespace();
    let reloc_type = parts.next()?;
    if !matches!(
        reloc_type,
        "R_ARM_THM_CALL" | "R_ARM_THM_JUMP24" | "R_ARM_CALL" | "R_ARM_JUMP24"
    ) {
        return None;
    }
    let sym = parts.next()?.split('+').next()?.trim();
    (!sym.is_empty()).then(|| sym.to_string())
}

fn parse_fn_header(line: &str) -> Option<(u64, String)> {
    let rest = line.strip_suffix(">:")?;
    let (addr_str, sym) = rest.split_once(" <")?;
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
    let after_colon = after_colon.trim_start();
    let (bytes_col, asm_part) = after_colon.split_once('\t')?;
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
    let base = mnemonic.split('.').next().unwrap_or(mnemonic);
    matches!(
        base,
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
    let base = mnemonic.split('.').next().unwrap_or(mnemonic);
    let op = operands.split('@').next().unwrap_or(operands).trim();
    match base {
        "blx" => !op.starts_with("0x") && !op.contains('<'),
        "bx" => op != "lr",
        _ => false,
    }
}

/// 从操作数中提取 `<symbol>` 目标（去掉 `+0x...` 偏移）。
fn extract_target_symbol(operands: &str) -> Option<String> {
    let start = operands.find('<')? + 1;
    let end = operands[start..].find('>')? + start;
    let raw = &operands[start..end];
    let sym = raw.split('+').next().unwrap_or(raw).trim();
    (!sym.is_empty()).then(|| sym.to_string())
}

/// BFS 从 `entry` 出发，返回 `reachable_symbol -> 最短调用路径`。
fn reachable_paths(graph: &BTreeMap<String, FnInfo>, entry: &str) -> BTreeMap<String, Vec<String>> {
    let mut visited: BTreeMap<String, Vec<String>> = BTreeMap::new();
    let mut queue = VecDeque::new();
    visited.insert(entry.to_string(), vec![entry.to_string()]);
    queue.push_back(entry.to_string());

    while let Some(cur) = queue.pop_front() {
        let Some(info) = graph.get(&cur) else {
            continue;
        };
        let cur_path = visited.get(&cur).cloned().unwrap_or_default();
        for callee in &info.callees {
            if !visited.contains_key(callee) {
                let mut next_path = cur_path.clone();
                next_path.push(callee.clone());
                visited.insert(callee.clone(), next_path);
                queue.push_back(callee.clone());
            }
        }
    }
    visited
}

/// 判定某符号是否命中 20 kHz ISR / 纯算目标码禁区（零豁免，含 `::do_panic::`）。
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
    None
}

/// 软浮点 `__aeabi_*` 符号判定（放行内存搬运 `__aeabi_memcpy*` / `__aeabi_memclr*` / `__aeabi_memset*`）。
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
    let raw = run_capture(nm, &["-n", elf_str(elf)?])?;
    let dem = run_capture(nm, &["-n", "--demangle", elf_str(elf)?])?;
    let mut mangled_by_addr = BTreeMap::new();
    let mut demangled_by_addr = BTreeMap::new();
    let mut function_names = BTreeSet::new();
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

/// 针对 `.o` 文件建立 `mangled -> demangled` 映射（行号配对，避免多 section 同为地址 0 冲突）。
fn read_demangled_by_mangled(nm: &Path, obj: &Path) -> Result<BTreeMap<String, String>, String> {
    let raw = run_capture(nm, &["--no-sort", elf_str(obj)?])?;
    let dem = run_capture(nm, &["--no-sort", "--demangle", elf_str(obj)?])?;
    let mut map = BTreeMap::new();
    for (r, d) in raw.lines().zip(dem.lines()) {
        if let (Some(rsym), Some(dsym)) = (nm_symbol_name(r), nm_symbol_name(d)) {
            map.insert(rsym.to_string(), dsym.to_string());
        }
    }
    Ok(map)
}

fn read_undefined_symbols(nm: &Path, obj: &Path) -> Result<Vec<(String, String)>, String> {
    let raw = run_capture(nm, &["--no-sort", "--undefined-only", elf_str(obj)?])?;
    let dem = run_capture(
        nm,
        &["--no-sort", "--undefined-only", "--demangle", elf_str(obj)?],
    )?;
    let mut out = Vec::new();
    for (r, d) in raw.lines().zip(dem.lines()) {
        if let (Some(rsym), Some(dsym)) = (nm_symbol_name(r), nm_symbol_name(d)) {
            out.push((rsym.to_string(), dsym.to_string()));
        }
    }
    Ok(out)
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
    let _addr = parts.next()?;
    let _kind = parts.next()?;
    Some(parts.next()?.trim())
}

fn llvm_bin_dir() -> Result<PathBuf, String> {
    let host = host_triple()?;
    let sysroot = rustc_output(&["--print", "sysroot"])?;
    Ok(PathBuf::from(sysroot.trim())
        .join("lib")
        .join("rustlib")
        .join(host.trim())
        .join("bin"))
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
    for line in text.lines() {
        let trimmed = line.trim();
        if let Some(rest) = trimmed.strip_prefix("channel") {
            if let Some((_, val)) = rest.split_once('=') {
                return Ok(val.trim().trim_matches('"').to_string());
            }
        }
    }
    Err("rust-toolchain.toml 缺少 channel 字段".to_string())
}

fn elf_str(path: &Path) -> Result<&str, String> {
    path.to_str()
        .ok_or_else(|| format!("non-UTF-8 path: {}", path.display()))
}

fn run_capture(program: &Path, args: &[&str]) -> Result<String, String> {
    let out = Command::new(program)
        .args(args)
        .output()
        .map_err(|e| format!("无法运行 {}: {e}", program.display()))?;
    if !out.status.success() {
        return Err(format!(
            "{} failed ({}): {}",
            program.display(),
            out.status,
            String::from_utf8_lossy(&out.stderr).trim()
        ));
    }
    Ok(String::from_utf8_lossy(&out.stdout).into_owned())
}

fn load_baseline(path: &Path) -> Option<AuditBaseline> {
    let text = std::fs::read_to_string(path).ok()?;
    let mut sha = None;
    let mut bytes = None;
    let mut insns = None;
    let mut reach = None;
    for line in text.lines() {
        let Some((k, v)) = line.split_once('=') else {
            continue;
        };
        match k.trim() {
            "elf_sha256" => sha = Some(v.trim().to_string()),
            "isr_bytes" => bytes = v.trim().parse().ok(),
            "isr_insns" => insns = v.trim().parse().ok(),
            "reachable_fns" => reach = v.trim().parse().ok(),
            _ => {}
        }
    }
    Some(AuditBaseline {
        elf_sha256: sha?,
        isr_bytes: bytes?,
        isr_insns: insns?,
        reachable_fns: reach?,
    })
}

fn save_baseline_file(path: &Path, base: &AuditBaseline) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)
            .map_err(|e| format!("无法创建目录 {}: {e}", parent.display()))?;
    }
    let body = format!(
        "elf_sha256={}\nisr_bytes={}\nisr_insns={}\nreachable_fns={}\n",
        base.elf_sha256, base.isr_bytes, base.isr_insns, base.reachable_fns
    );
    std::fs::write(path, body).map_err(|e| format!("无法写入 {}: {e}", path.display()))
}

/// 纯标准库 FIPS 180-4 SHA-256（零外部依赖，保持 xtask Cargo.lock 最小化）。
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
    while (padded.len() % 64) != 56 {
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
            let ch = (e & f) ^ ((!e) & g);
            let t1 = hh
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(K[i])
                .wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let t2 = s0.wrapping_add(maj);

            hh = g;
            g = f;
            f = e;
            e = d.wrapping_add(t1);
            d = c;
            c = b;
            b = a;
            a = t1.wrapping_add(t2);
        }

        h[0] = h[0].wrapping_add(a);
        h[1] = h[1].wrapping_add(b);
        h[2] = h[2].wrapping_add(c);
        h[3] = h[3].wrapping_add(d);
        h[4] = h[4].wrapping_add(e);
        h[5] = h[5].wrapping_add(f);
        h[6] = h[6].wrapping_add(g);
        h[7] = h[7].wrapping_add(hh);
    }

    let mut hex = String::with_capacity(64);
    for word in h {
        hex.push_str(&format!("{word:08x}"));
    }
    hex
}

#[cfg(test)]
mod tests {
    use std::collections::{BTreeMap, BTreeSet};

    use super::{
        banned_symbol_reason, check_memory_placement, check_sincos_before_adc,
        check_symbol_audit_quota, check_symbol_stack_quota, check_vector_table,
        parse_objdump_functions, parse_objdump_object, parse_stack_sizes, reachable_paths,
        sha256_hex, unresolved_veneers, worst_case_stack,
    };
    use crate::policy::Quotas;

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
 8002ac0: 4770         \tbx\tlr

08006000 <_ZN4core3fmt5writeE>:
 8006000: 4770         \tbx\tlr
";
        let mut demangled = BTreeMap::new();
        demangled.insert(0x08000230, "TIM1_UP_TIM16".to_string());
        demangled.insert(0x08002abc, "helper_ok".to_string());
        demangled.insert(0x08006000, "core::fmt::write".to_string());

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
        let mut dem = BTreeMap::new();
        dem.insert(
            "_ZN13foc_fast_core5motor9chain_pid2Pi6update17h7e06a17950c5903aE".to_string(),
            "foc_fast_core::motor::chain_pid::Pi::update::h7e06a17950c5903a".to_string(),
        );
        let graph = parse_objdump_object(obj_disasm, &dem);
        let info = &graph["_ZN13foc_fast_core5motor9chain_pid2Pi6update17h7e06a17950c5903aE"];
        assert_eq!(info.indirect_calls, 1);
        assert!(info.callees.contains("_ZN4core3f328do_panic7runtimeE"));

        let quotas = Quotas::parse(
            r#"{
              "isr_stack_limit_bytes": 256,
              "symbols": [
                {
                  "prefix": "foc_fast_core::motor::chain_pid::Pi::update",
                  "max_bytes": 4,
                  "max_insns": 2,
                  "max_stack_bytes": 4
                }
              ]
            }"#,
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

        let mut frames = BTreeMap::new();
        frames.insert("TIM1_UP_TIM16".to_string(), 100);
        frames.insert("ccm_hot".to_string(), 80);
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

        // Regression 1: HardFault accidentally moved to CCM-SRAM and run_fast_step dropped to Flash.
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
        let bad_paths = reachable_paths(&bad_graph, "TIM1_UP_TIM16");
        let hits = check_memory_placement(&bad_graph, &bad_paths);
        assert!(hits.iter().any(|h| h.contains("HardFault")));
        assert!(hits.iter().any(|h| h.contains("run_fast_step")));

        // Regression 2: sin_cos FPU instruction missing before take_sample_bounded.
        let no_sincos = "\
10000100: f000 f800    \tbl\t0x10000300 <update_encoder_view>
10000104: f000 f800    \tbl\t0x10000200 <take_sample_bounded>
";
        assert!(!check_sincos_before_adc(no_sincos).is_empty());

        // Regression 3: Vector table check catches HardFault in CCM or TIM1_UP in Flash.
        let mut vt = vec![0u8; 42 * 4];
        for slot in [1, 2, 3, 4, 5, 6, 11, 14, 15] {
            vt[slot * 4..slot * 4 + 4].copy_from_slice(&0x0800_01d9u32.to_le_bytes());
        }
        vt[41 * 4..41 * 4 + 4].copy_from_slice(&0x1000_0101u32.to_le_bytes());
        assert!(check_vector_table(&vt, 0x1000_0100).is_empty());

        vt[3 * 4..3 * 4 + 4].copy_from_slice(&0x1000_0601u32.to_le_bytes());
        vt[41 * 4..41 * 4 + 4].copy_from_slice(&0x0800_1001u32.to_le_bytes());
        let vt_hits = check_vector_table(&vt, 0x1000_0100);
        assert_eq!(vt_hits.len(), 2);
    }
}
