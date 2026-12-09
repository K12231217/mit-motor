//! Guarded real-board DWT telemetry (`cargo xtask bench` / `hil-bench`).
//!
//! Only safe states are allowed (default `MOE=0`, or no-motor zero vector with `--enable-zero`).
//! It flashes the release ELF, captures the RTT summary, enforces hard bounds and writes the
//! structured receipt consumed by `tier`. KA3005P power stays manual.

use std::path::Path;
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use crate::bench_guard::BenchGuard;
use crate::elf_audit::sha256_hex;
use crate::support::{git, jobject, jstr};
use crate::{cargo, chip_name, elf_path, TaskError};

const DEFAULT_TIMEOUT_SECS: u64 = 15;
pub const BENCH_RECEIPT_PATH: &str = ".scratch/hil/bench-receipt.json";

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
    /// Three-phase CCR readback (zero-vector proof; absent on older firmware).
    pub ccr: Option<[u16; 3]>,
    /// Enabled-state zero check: `mean(code) - used offset` in milli-LSB.
    pub zero_chk: Option<ZeroChk>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ZeroChk {
    pub n: u32,
    pub d_milli: [i32; 3],
}

struct Receipt<'a> {
    git_head: &'a str,
    mode: &'a str,
    elf_sha256: &'a str,
    pass: bool,
    timestamp_unix: u64,
    max_cycles: Option<u32>,
    log: &'a Path,
}

fn usage() -> String {
    "usage: cargo xtask bench|hil-bench [--enable-zero] [--max-cycles <N>] [--timeout-secs <S>] [--lock-wait-secs <S>]".to_string()
}

pub fn run(args: &[String]) -> Result<(), TaskError> {
    let (mut enable_zero, mut max_cycles, mut timeout_secs, mut lock_wait_secs) =
        (false, None, DEFAULT_TIMEOUT_SECS, 0u64);
    let mut i = 0;
    while i < args.len() {
        let value = || {
            args.get(i + 1)
                .map(String::as_str)
                .ok_or_else(|| TaskError::generic(usage()))
        };
        match args[i].as_str() {
            "--enable-zero" => {
                enable_zero = true;
                i += 1;
            }
            "--max-cycles" => {
                let raw = value()?;
                max_cycles =
                    Some(raw.parse::<u32>().map_err(|_| {
                        TaskError::generic(format!("invalid --max-cycles: `{raw}`"))
                    })?);
                i += 2;
            }
            "--timeout-secs" => {
                let raw = value()?;
                timeout_secs = raw
                    .parse()
                    .map_err(|_| TaskError::generic(format!("invalid --timeout-secs: `{raw}`")))?;
                i += 2;
            }
            "--lock-wait-secs" => {
                let raw = value()?;
                lock_wait_secs = raw.parse().map_err(|_| {
                    TaskError::generic(format!("invalid --lock-wait-secs: `{raw}`"))
                })?;
                i += 2;
            }
            _ => return Err(TaskError::generic(usage())),
        }
    }
    let _guard = BenchGuard::acquire(lock_wait_secs)?;

    let (mode, feature_args): (&str, &[&str]) = if enable_zero {
        ("enable-zero", &["--features", "hil-enable-zero"])
    } else {
        ("safe-off", &[])
    };
    cargo(&[&["build", "--release", "--locked"], feature_args].concat())
        .map_err(TaskError::generic)?;

    let elf = elf_path().map_err(TaskError::generic)?;
    let bytes = std::fs::read(&elf)
        .map_err(|e| TaskError::generic(format!("无法读取 ELF {}: {e}", elf.display())))?;
    let sha256 = sha256_hex(&bytes);
    let git_head = git(Path::new("."), &["rev-parse", "HEAD"])
        .map_err(TaskError::generic)?
        .trim()
        .to_string();
    let chip = chip_name().map_err(TaskError::generic)?;
    let log_dir = crate::scratch_hil_dir().map_err(TaskError::generic)?;
    let log_path = log_dir.join("bench.log");
    let _ = std::fs::remove_file(&log_path);

    let mut cmd = crate::probe_run_cmd(&chip, &log_path, &elf);
    let mut child = cmd.spawn().map_err(|e| {
        TaskError::generic(format!("无法启动 probe-rs（检查探针连接与 PATH）: {e}"))
    })?;
    let start = Instant::now();
    let mut parsed: Option<BenchSample> = None;
    while start.elapsed() < Duration::from_secs(timeout_secs) {
        if let Ok(text) = std::fs::read_to_string(&log_path) {
            if let Some(sample) = parse_summary_log(&text) {
                parsed = Some(sample);
                break;
            }
        }
        if let Ok(Some(status)) = child.try_wait() {
            if !status.success() {
                let stderr = child
                    .wait_with_output()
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
    let Some(mut sample) = parsed else {
        return Err(TaskError::generic(format!(
            "在 {timeout_secs} s 内未收到实板 `current errors=...` 汇总行（日志：{}）",
            log_path.display()
        )));
    };
    if let Ok(text) = std::fs::read_to_string(&log_path) {
        sample.zero_chk = parse_zero_chk(&text);
    }

    let mut fail_reasons = Vec::new();
    for (bad, reason) in [
        (
            sample.adc_errors > 0,
            format!("adc_errors={} > 0", sample.adc_errors),
        ),
        (
            sample.isr_overruns > 0,
            format!("isr_overruns={} > 0", sample.isr_overruns),
        ),
        (
            sample.isr_max > sample.isr_budget,
            format!(
                "isr_max={} > isr_budget={}",
                sample.isr_max, sample.isr_budget
            ),
        ),
        (
            max_cycles.is_some_and(|cap| sample.isr_max > cap),
            max_cycles
                .map(|c| format!("isr_max={} > max_cycles={c}", sample.isr_max))
                .unwrap_or_default(),
        ),
        (
            sample.calib_dropped > 0,
            format!("calib_dropped={} > 0", sample.calib_dropped),
        ),
    ] {
        if bad {
            fail_reasons.push(reason);
        }
    }
    fail_reasons.extend(zero_vector_violation(enable_zero, sample.ccr));
    fail_reasons.extend(zero_offset_violation(enable_zero, sample.zero_chk.as_ref()));

    let pass = fail_reasons.is_empty();
    let receipt = Receipt {
        git_head: &git_head,
        mode,
        elf_sha256: &sha256[..16],
        pass,
        timestamp_unix: SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0),
        max_cycles,
        log: &log_path,
    };
    let json = format_receipt_json(&receipt, &sample);
    let _ = std::fs::write(log_dir.join("bench.json"), &json);
    let _ = std::fs::write(Path::new(BENCH_RECEIPT_PATH), &json);
    println!("{json}");

    if pass {
        Ok(())
    } else {
        Err(TaskError::generic(format!(
            "bench FAIL: {}",
            fail_reasons.join("; ")
        )))
    }
}

fn keyed_tokens(line: &str) -> impl Iterator<Item = (&str, &str)> {
    line.split_whitespace()
        .filter_map(|tok| tok.split_once('='))
}

/// Last `current errors=...` RTT summary line.
pub(crate) fn parse_summary_log(text: &str) -> Option<BenchSample> {
    let line = text.lines().rev().find(|l| l.contains("current errors="))?;
    let mut f = std::collections::BTreeMap::new();
    let mut ccr = None;
    for (k, v) in keyed_tokens(line) {
        match k {
            "errors" | "isr_last" | "isr_max" | "isr_overruns" | "isr_budget" | "isr_count"
            | "ovp" | "calib_steps" | "calib_dropped" => {
                f.insert(k, v.parse::<u32>().ok()?);
            }
            "ccr" => ccr = parse_ccr(v),
            _ => {}
        }
    }
    let get = |key: &str| f.get(key).copied();
    Some(BenchSample {
        adc_errors: get("errors")?,
        isr_last: get("isr_last")?,
        isr_max: get("isr_max")?,
        isr_overruns: get("isr_overruns")?,
        isr_budget: get("isr_budget")?,
        isr_count: get("isr_count")?,
        ovp: get("ovp")?,
        calib_steps: get("calib_steps")?,
        calib_dropped: get("calib_dropped")?,
        ccr,
        zero_chk: None,
    })
}

fn parse_ccr(text: &str) -> Option<[u16; 3]> {
    let mut it = text.split(',');
    let out = [
        it.next()?.parse().ok()?,
        it.next()?.parse().ok()?,
        it.next()?.parse().ok()?,
    ];
    it.next().is_none().then_some(out)
}

/// `--enable-zero` gate: the enabled-state mean must match the used offset (B/C `|d| <= 2 LSB`).
///
/// A zero captured before `Trace::init` (DAC1 power) biases B/C by +7..+9 LSB = +16..+20 mA,
/// the same magnitude as the 18 mA target. Phase A itself dithers over ~5 LSB, so its `d` is
/// reported but not gated.
pub(crate) fn zero_offset_violation(enable_zero: bool, zc: Option<&ZeroChk>) -> Option<String> {
    if !enable_zero {
        return None;
    }
    let Some(zc) = zc else {
        return Some("zero_chk 行缺失（固件未输出使能态零位自检）".to_string());
    };
    if zc.n < 1024 {
        return Some(format!("zero_chk n={} < 1024，统计窗不足", zc.n));
    }
    let worst = zc.d_milli[1].abs().max(zc.d_milli[2].abs());
    (worst > 2_000).then(|| {
        format!(
            "zero_chk B/C |d|={worst} mLSB > 2000（d={}/{}/{} mLSB）：零位标定态与采样态不一致",
            zc.d_milli[0], zc.d_milli[1], zc.d_milli[2]
        )
    })
}

pub(crate) fn parse_zero_chk(text: &str) -> Option<ZeroChk> {
    let line = text.lines().rev().find(|l| l.contains("zero_chk"))?;
    let mut n = None;
    let mut d = [None; 3];
    for (k, v) in keyed_tokens(line) {
        match k {
            "n" => n = v.parse().ok(),
            "d_a_milli" => d[0] = v.parse().ok(),
            "d_b_milli" => d[1] = v.parse().ok(),
            "d_c_milli" => d[2] = v.parse().ok(),
            _ => {}
        }
    }
    Some(ZeroChk {
        n: n?,
        d_milli: [d[0]?, d[1]?, d[2]?],
    })
}

/// `--enable-zero` gate: the three CCR values must agree within one count.
pub(crate) fn zero_vector_violation(enable_zero: bool, ccr: Option<[u16; 3]>) -> Option<String> {
    if !enable_zero {
        return None;
    }
    let Some([a, b, c]) = ccr else {
        return Some("zero_vector_ccr 回读缺失（固件汇总行没有 ccr=）".to_string());
    };
    let (max, min) = (*[a, b, c].iter().max()?, *[a, b, c].iter().min()?);
    (max - min > 1).then(|| format!("zero_vector_ccr 不一致: {a}/{b}/{c} (spread={})", max - min))
}

fn format_receipt_json(r: &Receipt<'_>, s: &BenchSample) -> String {
    let cap = r.max_cycles.map_or("null".to_string(), |v| v.to_string());
    let ccr = s
        .ccr
        .map_or("null".to_string(), |[a, b, c]| format!("[{a}, {b}, {c}]"));
    let zero = s.zero_chk.as_ref().map_or("null".to_string(), |zc| {
        jobject(&[
            ("n", zc.n.to_string()),
            (
                "d_milli",
                format!("[{}, {}, {}]", zc.d_milli[0], zc.d_milli[1], zc.d_milli[2]),
            ),
        ])
        .trim_end()
        .to_string()
    });
    let dwt = jobject(&[
        ("isr_last", s.isr_last.to_string()),
        ("isr_max", s.isr_max.to_string()),
        ("isr_overruns", s.isr_overruns.to_string()),
        ("isr_budget", s.isr_budget.to_string()),
        ("isr_count", s.isr_count.to_string()),
        ("adc_errors", s.adc_errors.to_string()),
        ("ovp", s.ovp.to_string()),
        ("calib_steps", s.calib_steps.to_string()),
        ("calib_dropped", s.calib_dropped.to_string()),
    ])
    .trim_end()
    .to_string();
    jobject(&[
        ("git_head", jstr(r.git_head)),
        ("mode", jstr(r.mode)),
        ("elf_sha256", jstr(r.elf_sha256)),
        ("pass", r.pass.to_string()),
        ("timestamp_utc", r.timestamp_unix.to_string()),
        ("max_cycles_cap", cap),
        ("zero_vector_ccr", ccr),
        ("zero_chk", zero),
        ("dwt", dwt),
        ("log", jstr(&r.log.to_string_lossy().replace('\\', "/"))),
    ])
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    use super::{
        format_receipt_json, parse_ccr, parse_summary_log, parse_zero_chk, zero_offset_violation,
        zero_vector_violation, Receipt, ZeroChk,
    };
    use crate::policy::parse_json;

    #[test]
    fn parses_real_rtt_summary_line_and_emits_valid_receipt_json() {
        let log = "\
0.050345 [INFO ] current=go (20 kHz TIM1_UP) (main src/bin/main.rs:797)
1.050931 [INFO ] current errors=0 isr_last=1704 isr_max=1830 isr_overruns=0 isr_budget=4250 isr_count=20013 ovp=0 calib_steps=19997 calib_dropped=0 recorder pre=512 post=1536 len=2048 total=3536 trigger=true locked=true stride=1 (main src/bin/main.rs:915)
";
        let s = parse_summary_log(log).expect("summary must parse");
        assert_eq!(
            (
                s.adc_errors,
                s.isr_last,
                s.isr_max,
                s.isr_overruns,
                s.isr_budget,
                s.isr_count,
                s.ovp,
                s.calib_steps,
                s.calib_dropped
            ),
            (0, 1704, 1830, 0, 4250, 20013, 0, 19997, 0)
        );
        let receipt = format_receipt_json(
            &Receipt {
                git_head: "c3f2729aff46bbdf20b9a9c5a52724ad279a2a3b",
                mode: "safe-off",
                elf_sha256: "cc0f2890ebd62972",
                pass: true,
                timestamp_unix: 1_700_000_000,
                max_cycles: None,
                log: Path::new(".scratch/hil/bench.log"),
            },
            &s,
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
        assert_eq!(parse_ccr("2125,2125,2125"), Some([2125, 2125, 2125]));
        assert_eq!(parse_ccr("2045,3394,856"), Some([2045, 3394, 856]));
        assert_eq!(parse_ccr("1,2"), None);
        assert_eq!(zero_vector_violation(false, None), None);
        assert_eq!(zero_vector_violation(true, Some([2125, 2125, 2125])), None);
        assert!(zero_vector_violation(true, Some([2045, 3394, 856])).is_some());
        assert!(zero_vector_violation(true, None).is_some());
    }

    #[test]
    fn zero_offset_gate_parses_milli_and_covers_b_c_only() {
        let text = "0.1 [INFO ] zero_chk n=20008 d_a_milli=6124 d_b_milli=54 d_c_milli=94 (main)";
        let zc = parse_zero_chk(text).expect("zero_chk must parse");
        assert_eq!(zc.n, 20008);
        assert_eq!(zc.d_milli, [6124, 54, 94]);
        assert_eq!(zero_offset_violation(false, Some(&zc)), None);
        assert_eq!(zero_offset_violation(true, Some(&zc)), None);
        assert!(zero_offset_violation(
            true,
            Some(&ZeroChk {
                n: 20008,
                d_milli: [0, 7412, 9001]
            })
        )
        .is_some());
        assert!(zero_offset_violation(
            true,
            Some(&ZeroChk {
                n: 100,
                d_milli: [0, 1, 1]
            })
        )
        .is_some());
        assert!(zero_offset_violation(true, None).is_some());
    }

    #[test]
    fn rejects_incomplete_log_without_summary() {
        assert!(parse_summary_log("0.000004 [INFO ] clock=ok (HSE 16M / PLL 170M)\n").is_none());
    }
}
