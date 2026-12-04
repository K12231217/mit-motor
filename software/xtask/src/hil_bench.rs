//! 自动化实板 DWT 传感器（`cargo xtask bench` / `cargo xtask hil-bench`）。
//!
//! 受 [`crate::bench_guard::BenchGuard`] 保护（拒绝 sandbox 角色、持有本机单板 OS 互斥锁）。
//! KA3005P 电源由人手工操作，本命令不控制串口电源。
//!
//! 仅允许在安全工况（默认 `MOE=0` 或无电机零矢量 `--enable-zero`）下执行：
//! 1. 获取单板互斥锁并编译最终 Release ELF（`--locked`）计算 SHA-256；
//! 2. 通过 `probe-rs run --no-catch-reset` 烧录并采集 RTT 汇总行；
//! 3. 判定硬约束并写出结构化回执 `.scratch/hil/bench-receipt.json`（供 `tier` 校验）与
//!    `.scratch/hil/bench.json`。

use std::path::Path;
use std::process::{Command, Stdio};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::bench_guard::BenchGuard;
use crate::elf_audit::sha256_hex;
use crate::policy::json_escape;
use crate::{add_configured_probe, cargo, chip_name, elf_path, TaskError, FW};

/// 默认采集超时（秒）：含烧录 ~4 s + 1 s 采样 + 余量。
const DEFAULT_TIMEOUT_SECS: u64 = 15;

/// 供 `cargo xtask tier` 校验的机器生成实板回执路径。
pub const BENCH_RECEIPT_PATH: &str = ".scratch/hil/bench-receipt.json";

/// 从 `current errors=...` RTT 行解析出的实板 DWT 遥测样本。
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BenchSample {
    pub adc_errors: u32,
    pub isr_last: u32,
    pub isr_max: u32,
    pub isr_overruns: u32,
    pub isr_budget: u32,
    pub isr_count: u32,
    pub ovp: u32,
    pub calib_steps: u32,
    pub calib_dropped: u32,
    /// 三相 CCR 回读（`hil-enable-zero` 的零矢量判据；旧固件无此字段时为 `None`）。
    pub ccr: Option<[u16; 3]>,
}

/// 入口：`cargo xtask bench|hil-bench [--enable-zero] [--max-cycles <N>] [--timeout-secs <S>] [--lock-wait-secs <S>]`。
pub fn run(args: &[String]) -> Result<(), TaskError> {
    let mut enable_zero = false;
    let mut max_cycles: Option<u32> = None;
    let mut timeout_secs = DEFAULT_TIMEOUT_SECS;
    let mut lock_wait_secs = 0u64;

    let mut i = 0usize;
    while i < args.len() {
        match args[i].as_str() {
            "--enable-zero" => {
                enable_zero = true;
                i += 1;
            }
            "--max-cycles" => {
                let Some(val) = args.get(i + 1) else {
                    return Err(TaskError::generic(usage()));
                };
                max_cycles =
                    Some(val.parse::<u32>().map_err(|_| {
                        TaskError::generic(format!("invalid --max-cycles: `{val}`"))
                    })?);
                i += 2;
            }
            "--timeout-secs" => {
                let Some(val) = args.get(i + 1) else {
                    return Err(TaskError::generic(usage()));
                };
                timeout_secs = val
                    .parse::<u64>()
                    .map_err(|_| TaskError::generic(format!("invalid --timeout-secs: `{val}`")))?;
                i += 2;
            }
            "--lock-wait-secs" => {
                let Some(val) = args.get(i + 1) else {
                    return Err(TaskError::generic(usage()));
                };
                lock_wait_secs = val.parse::<u64>().map_err(|_| {
                    TaskError::generic(format!("invalid --lock-wait-secs: `{val}`"))
                })?;
                i += 2;
            }
            _ => return Err(TaskError::generic(usage())),
        }
    }

    // 0. 角色检查 + 本机单板 OS 互斥锁（Drop 自动释放）。
    let _guard = BenchGuard::acquire(lock_wait_secs)?;

    // 1. 仅允许安全工况构型：默认 MOE=0，或无电机零矢量 hil-enable-zero。
    let mode = if enable_zero {
        cargo(&[
            "build",
            "--release",
            "--locked",
            "--features",
            "hil-enable-zero",
        ])
        .map_err(TaskError::generic)?;
        "enable-zero"
    } else {
        cargo(&["build", "--release", "--locked"]).map_err(TaskError::generic)?;
        "safe-off"
    };

    let elf = elf_path().map_err(TaskError::generic)?;
    let elf_bytes = std::fs::read(&elf)
        .map_err(|e| TaskError::generic(format!("无法读取 ELF {}: {e}", elf.display())))?;
    let sha256 = sha256_hex(&elf_bytes);
    let sha16 = &sha256[..16];
    let git_head = current_git_head().map_err(TaskError::generic)?;

    let chip = chip_name().map_err(TaskError::generic)?;
    let log_dir = std::env::current_dir()
        .map_err(|e| TaskError::generic(format!("cannot get cwd: {e}")))?
        .join(".scratch")
        .join("hil");
    std::fs::create_dir_all(&log_dir)
        .map_err(|e| TaskError::generic(format!("cannot create {}: {e}", log_dir.display())))?;
    let log_path = log_dir.join("bench.log");
    let _ = std::fs::remove_file(&log_path);

    // 2. 启动 probe-rs run 烧录并从复位抓 RTT，检测到汇总行后立即优雅终止。
    let mut cmd = Command::new("probe-rs");
    cmd.current_dir(FW)
        .arg("run")
        .arg("--no-catch-reset")
        .args(["--chip", &chip]);
    add_configured_probe(&mut cmd);
    cmd.arg("--target-output-file")
        .arg(&log_path)
        .arg(&elf)
        .stdout(Stdio::null())
        .stderr(Stdio::piped());

    let mut child = cmd.spawn().map_err(|e| {
        TaskError::generic(format!("无法启动 probe-rs（检查探针连接与 PATH）: {e}"))
    })?;

    let start = Instant::now();
    let deadline = Duration::from_secs(timeout_secs);
    let mut parsed: Option<BenchSample> = None;

    while start.elapsed() < deadline {
        if let Ok(text) = std::fs::read_to_string(&log_path) {
            if let Some(sample) = parse_summary_log(&text) {
                parsed = Some(sample);
                break;
            }
        }
        if let Ok(Some(status)) = child.try_wait() {
            if !status.success() {
                let output = child.wait_with_output().ok();
                let stderr = output
                    .map(|o| String::from_utf8_lossy(&o.stderr).trim().to_string())
                    .unwrap_or_default();
                return Err(TaskError::generic(format!(
                    "probe-rs 提前退出 ({status}): {stderr}"
                )));
            }
            break;
        }
        thread::sleep(Duration::from_millis(200));
    }

    let _ = child.kill();
    let _ = child.wait();

    if parsed.is_none() {
        if let Ok(text) = std::fs::read_to_string(&log_path) {
            parsed = parse_summary_log(&text);
        }
    }

    let Some(sample) = parsed else {
        return Err(TaskError::generic(format!(
            "在 {timeout_secs} s 内未收到实板 `current errors=...` 汇总行（日志：{}）",
            log_path.display()
        )));
    };

    // 3. 判定硬约束并输出标准 JSON + 结构化回执。
    let mut fail_reasons: Vec<String> = Vec::new();
    if sample.adc_errors > 0 {
        fail_reasons.push(format!("adc_errors={} > 0", sample.adc_errors));
    }
    if sample.isr_overruns > 0 {
        fail_reasons.push(format!("isr_overruns={} > 0", sample.isr_overruns));
    }
    if sample.isr_max > sample.isr_budget {
        fail_reasons.push(format!(
            "isr_max={} > isr_budget={}",
            sample.isr_max, sample.isr_budget
        ));
    }
    if let Some(cap) = max_cycles {
        if sample.isr_max > cap {
            fail_reasons.push(format!("isr_max={} > max_cycles={cap}", sample.isr_max));
        }
    }
    if sample.calib_dropped > 0 {
        fail_reasons.push(format!("calib_dropped={} > 0", sample.calib_dropped));
    }
    if let Some(reason) = zero_vector_violation(enable_zero, sample.ccr) {
        fail_reasons.push(reason);
    }

    let pass = fail_reasons.is_empty();
    let ts_unix = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    let receipt_json = format_receipt_json(
        &git_head, mode, sha16, &sample, max_cycles, pass, ts_unix, &log_path,
    );

    let _ = std::fs::write(log_dir.join("bench.json"), &receipt_json);
    let _ = std::fs::write(Path::new(BENCH_RECEIPT_PATH), &receipt_json);
    println!("{receipt_json}");

    if pass {
        Ok(())
    } else {
        Err(TaskError::generic(format!(
            "bench FAIL: {}",
            fail_reasons.join("; ")
        )))
    }
}

fn current_git_head() -> Result<String, String> {
    let out = Command::new("git")
        .args(["rev-parse", "HEAD"])
        .output()
        .map_err(|e| format!("cannot run git rev-parse HEAD: {e}"))?;
    if !out.status.success() {
        return Err("git rev-parse HEAD failed".to_string());
    }
    Ok(String::from_utf8_lossy(&out.stdout).trim().to_string())
}

fn usage() -> String {
    "usage: cargo xtask bench|hil-bench [--enable-zero] [--max-cycles <N>] [--timeout-secs <S>] [--lock-wait-secs <S>]"
        .to_string()
}

/// 从 RTT 日志文本中解析最后一条 `current errors=...` 汇总行。
pub(crate) fn parse_summary_log(text: &str) -> Option<BenchSample> {
    let line = text.lines().rev().find(|l| l.contains("current errors="))?;
    let mut adc_errors = None;
    let mut isr_last = None;
    let mut isr_max = None;
    let mut isr_overruns = None;
    let mut isr_budget = None;
    let mut isr_count = None;
    let mut ovp = None;
    let mut calib_steps = None;
    let mut calib_dropped = None;
    let mut ccr = None;

    for tok in line.split_whitespace() {
        let Some((k, v)) = tok.split_once('=') else {
            continue;
        };
        match k {
            "errors" => adc_errors = v.parse().ok(),
            "isr_last" => isr_last = v.parse().ok(),
            "isr_max" => isr_max = v.parse().ok(),
            "isr_overruns" => isr_overruns = v.parse().ok(),
            "isr_budget" => isr_budget = v.parse().ok(),
            "isr_count" => isr_count = v.parse().ok(),
            "ovp" => ovp = v.parse().ok(),
            "calib_steps" => calib_steps = v.parse().ok(),
            "calib_dropped" => calib_dropped = v.parse().ok(),
            "ccr" => ccr = parse_ccr(v),
            _ => {}
        }
    }

    Some(BenchSample {
        adc_errors: adc_errors?,
        isr_last: isr_last?,
        isr_max: isr_max?,
        isr_overruns: isr_overruns?,
        isr_budget: isr_budget?,
        isr_count: isr_count?,
        ovp: ovp?,
        calib_steps: calib_steps?,
        calib_dropped: calib_dropped?,
        ccr,
    })
}

/// 解析 `ccr=<a>,<b>,<c>`；任一字段非法则视为缺失。
fn parse_ccr(text: &str) -> Option<[u16; 3]> {
    let mut it = text.split(',');
    let a = it.next()?.parse().ok()?;
    let b = it.next()?.parse().ok()?;
    let c = it.next()?.parse().ok()?;
    if it.next().is_some() {
        return None;
    }
    Some([a, b, c])
}

/// `--enable-zero` 的机械判据：零矢量要求三相 CCR 相等（差 ≤ 1 个计数）。
///
/// 空载下电流环会对采样偏置积分，把“零矢量”跑成大电压矢量（实测占空比
/// 0.20/0.52/0.80），采样窗随之失效；仅靠人看日志抓不到。
pub(crate) fn zero_vector_violation(enable_zero: bool, ccr: Option<[u16; 3]>) -> Option<String> {
    if !enable_zero {
        return None;
    }
    let Some([a, b, c]) = ccr else {
        return Some("zero_vector_ccr 回读缺失（固件汇总行没有 ccr=）".to_string());
    };
    let mut max = a;
    let mut min = a;
    for v in [b, c] {
        if v > max {
            max = v;
        }
        if v < min {
            min = v;
        }
    }
    if max - min > 1 {
        return Some(format!(
            "zero_vector_ccr 不一致: {a}/{b}/{c} (spread={})",
            max - min
        ));
    }
    None
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn format_receipt_json(
    git_head: &str,
    mode: &str,
    elf_sha256: &str,
    s: &BenchSample,
    max_cycles: Option<u32>,
    pass: bool,
    timestamp_unix: u64,
    log_path: &Path,
) -> String {
    let cap_json = match max_cycles {
        Some(v) => v.to_string(),
        None => "null".to_string(),
    };
    let log_str = json_escape(&log_path.to_string_lossy().replace('\\', "/"));
    let ccr_json = match s.ccr {
        Some([a, b, c]) => format!("[{a}, {b}, {c}]"),
        None => "null".to_string(),
    };
    format!(
        "{{\n  \"git_head\": \"{}\",\n  \"mode\": \"{mode}\",\n  \"elf_sha256\": \"{elf_sha256}\",\n  \"pass\": {pass},\n  \"timestamp_utc\": {timestamp_unix},\n  \"max_cycles_cap\": {cap_json},\n  \"zero_vector_ccr\": {ccr_json},\n  \"dwt\": {{\n    \"isr_last\": {},\n    \"isr_max\": {},\n    \"isr_overruns\": {},\n    \"isr_budget\": {},\n    \"isr_count\": {},\n    \"adc_errors\": {},\n    \"ovp\": {},\n    \"calib_steps\": {},\n    \"calib_dropped\": {}\n  }},\n  \"log\": \"{log_str}\"\n}}\n",
        json_escape(git_head),
        s.isr_last,
        s.isr_max,
        s.isr_overruns,
        s.isr_budget,
        s.isr_count,
        s.adc_errors,
        s.ovp,
        s.calib_steps,
        s.calib_dropped
    )
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    use super::{format_receipt_json, parse_summary_log};
    use crate::policy::parse_json;

    #[test]
    fn parses_real_rtt_summary_line_and_emits_valid_receipt_json() {
        let log = "\
0.050345 [INFO ] current=go (20 kHz TIM1_UP) (main src/bin/main.rs:797)
1.050931 [INFO ] current errors=0 isr_last=1704 isr_max=1830 isr_overruns=0 isr_budget=4250 isr_count=20013 ovp=0 calib_steps=19997 calib_dropped=0 recorder pre=512 post=1536 len=2048 total=3536 trigger=true locked=true stride=1 (main src/bin/main.rs:915)
";
        let s = parse_summary_log(log).expect("summary must parse");
        assert_eq!(s.adc_errors, 0);
        assert_eq!(s.isr_last, 1704);
        assert_eq!(s.isr_max, 1830);
        assert_eq!(s.isr_overruns, 0);
        assert_eq!(s.isr_budget, 4250);
        assert_eq!(s.isr_count, 20013);
        assert_eq!(s.ovp, 0);
        assert_eq!(s.calib_steps, 19997);
        assert_eq!(s.calib_dropped, 0);

        let receipt = format_receipt_json(
            "c3f2729aff46bbdf20b9a9c5a52724ad279a2a3b",
            "safe-off",
            "cc0f2890ebd62972",
            &s,
            None,
            true,
            1_700_000_000,
            Path::new(".scratch/hil/bench.log"),
        );
        let parsed = parse_json(&receipt).expect("receipt json must parse");
        assert!(parsed.bool_field("pass").unwrap());
        assert_eq!(
            parsed.string_field("elf_sha256").unwrap(),
            "cc0f2890ebd62972"
        );
        assert_eq!(
            parsed.get("dwt").unwrap().u64_field("isr_max").unwrap(),
            1830
        );
    }

    #[test]
    fn enable_zero_requires_equal_three_phase_ccr() {
        use super::{parse_ccr, zero_vector_violation};

        assert_eq!(parse_ccr("2125,2125,2125"), Some([2125, 2125, 2125]));
        assert_eq!(parse_ccr("2045,3394,856"), Some([2045, 3394, 856]));
        assert_eq!(parse_ccr("1,2"), None);
        assert_eq!(zero_vector_violation(false, None), None);
        assert_eq!(zero_vector_violation(true, Some([2125, 2125, 2125])), None);
        assert!(zero_vector_violation(true, Some([2045, 3394, 856])).is_some());
        assert!(zero_vector_violation(true, None).is_some());
    }

    #[test]
    fn rejects_incomplete_log_without_summary() {
        let log = "0.000004 [INFO ] clock=ok (HSE 16M / PLL 170M)\n";
        assert!(parse_summary_log(log).is_none());
    }
}
