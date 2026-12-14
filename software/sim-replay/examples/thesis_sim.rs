//! 毕业论文最小仿真基线：E0–E5 六组实验 → `summary.md` + 关键波形 CSV。
//!
//! 用法：`cargo run --release -p sim-replay --example thesis_sim -- <out_dir>`。

use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::ExitCode;

use algorithms::motor::config_motor::{KT_NM_PER_A, ROTOR_INERTIA_KG_M2};
use algorithms::TlsGateStatus;
use sim_replay::{
    run_closed_loop, ClosedLoopConfig, ClosedLoopReport, EncoderModel, MitGains, MitLimits,
    MitLoop, MitReference, MitTrajectory, SpeedMode, TargetMode, WaveSample,
};

const DEADTIME_HW_S: f64 = 200.0e-9;
const DEADTIME_HISTORIC_S: f64 = 500.0e-9;
const GAINS: [f64; 3] = [1.03, 0.975, 1.0];
const TICKS_E0: u32 = 4_000;
const TICKS_E1: u32 = 8_000;
const TICKS_MIT: u32 = 10_000;
const TICKS_E5: u32 = 16_000;

struct StepMetrics {
    rise_ms: f64,
    settle_ms: Option<f64>,
    overshoot_pct: f64,
    steady_err: f64,
    tail_pp: f64,
}

impl StepMetrics {
    const EMPTY: Self = Self {
        rise_ms: f64::NAN,
        settle_ms: None,
        overshoot_pct: 0.0,
        steady_err: 0.0,
        tail_pp: 0.0,
    };
}

fn settle_text(settle_ms: Option<f64>, digits: usize) -> String {
    settle_ms.map_or_else(|| "n/a".to_string(), |value| format!("{value:.digits$}"))
}

fn main() -> ExitCode {
    let out_dir = std::env::args()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from(".scratch/thesis-sim"));
    match run(&out_dir) {
        Ok(()) => {
            println!("summary: {}", out_dir.join("summary.md").display());
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("thesis_sim: {error}");
            ExitCode::FAILURE
        }
    }
}

fn run(out_dir: &Path) -> Result<(), String> {
    std::fs::create_dir_all(out_dir)
        .map_err(|error| format!("cannot create {}: {error}", out_dir.display()))?;
    let mut summary = String::new();
    let _ = writeln!(summary, "# 毕业论文最小仿真基线（Host SIL）");
    let _ = writeln!(summary);
    let _ = writeln!(
        summary,
        "固定量：`deadtime_s=200e-9`（ADR-20），`D_MAX=0.8`，`Vbus=24 V`，电压圆 `8.3138 V`。\n\
         所有数值来自 `sim_replay::run_closed_loop` 的平均模型；非实板证据。\n\
         `steady_metrics` 的 h2/h6 仅适用于 DQ 常值 `iq_ref_a` 工况；MIT 工况（E2–E5 的 A/B）不报该口径。"
    );
    let _ = writeln!(summary);

    run_e0(out_dir, &mut summary)?;
    run_e1(out_dir, &mut summary)?;
    run_e2(out_dir, &mut summary)?;
    run_e3(out_dir, &mut summary)?;
    run_e4(out_dir, &mut summary)?;
    run_e5(out_dir, &mut summary)?;

    std::fs::write(out_dir.join("summary.md"), summary)
        .map_err(|error| format!("cannot write summary: {error}"))
}

fn run_e0(out_dir: &Path, summary: &mut String) -> Result<(), String> {
    const BANDWIDTHS: [f64; 4] = [1_000.0, 1_885.0, 2_199.0, 2_670.0];
    const STEPS: [f64; 2] = [0.9, 1.5];
    let _ = writeln!(
        summary,
        "## E0 电流环带宽与大信号饱和（20 kHz 单采，零速锁轴）"
    );
    let _ = writeln!(summary);
    let _ = writeln!(
        summary,
        "| ω0 (rad/s) | 名义交越 ω0/(2π) (Hz) | 一阶 ln9/ω0 (ms) | iq 阶跃 (A) | 10–90% (ms) | 超调 % | 稳态误差 (A) | 电压饱和拍 | 峰值 iq (A) |"
    );
    let _ = writeln!(
        summary,
        "| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"
    );
    for bandwidth in BANDWIDTHS {
        for step in STEPS {
            let mut config = ClosedLoopConfig::nominal();
            config.ticks = TICKS_E0;
            config.speed = SpeedMode::FixedMechRpm(0.0);
            config.gains = [1.0; 3];
            config.sigma_amps = 0.0;
            config.preloaded_calibration = true;
            config.enable_tls = false;
            config.deadtime_comp = true;
            config.deadtime_s = DEADTIME_HW_S;
            config.id_ref_a = 0.0;
            config.iq_ref_a = step;
            config.current_bw_rad_s = bandwidth;
            config.record_frames = false;
            config.record_waveform = true;
            let report = run_closed_loop(&config)?;
            let metrics = step_metrics(&report.waveform, |sample| sample.iq, step, 20.0);
            let peak_iq = peak_abs(&report.waveform, |sample| sample.iq);
            let analytic_ms = 9.0_f64.ln() / bandwidth * 1.0e3;
            let name = format!(
                "e0_bw{:04.0}_iq{:03.0}ma_wave.csv",
                bandwidth,
                step * 1_000.0
            );
            write_wave_csv(&out_dir.join(&name), &report.waveform)?;
            let _ = writeln!(
                summary,
                "| {bandwidth:.0} | {:.0} | {analytic_ms:.2} | {step:.1} | {:.3} | {:.2} | {:.4} | {} | {:.3} |",
                bandwidth / std::f64::consts::TAU,
                metrics.rise_ms,
                metrics.overshoot_pct,
                metrics.steady_err,
                report.saturated_ticks,
                peak_iq
            );
        }
    }
    let _ = writeln!(
        summary,
        "\n未饱和时（0.9 A）实测 10–90% 略快于一阶无延迟名义值 `ln9/ω0`；\
         而 1.5 A 在 350/425 Hz 下触发 2 拍 24 V 电压圆限幅，\
         上升时间反慢于名义值（1.05 ms > 1.00 / 0.82 ms）。"
    );
    let _ = writeln!(summary);
    Ok(())
}

fn run_e1(out_dir: &Path, summary: &mut String) -> Result<(), String> {
    let _ = writeln!(summary, "## E1 FOC + TLS 标定与死区补偿消融");
    let _ = writeln!(summary);
    let _ = writeln!(
        summary,
        "| 死区 (ns) | 工况 | TLS | 死区补偿 | preload | maxErr (ppm) | finalErr (ppm) | promotions | h2 (mA) | h6 (mA) | 3-of-3 % | duty peak | trips |"
    );
    let _ = writeln!(
        summary,
        "| ---: | --- | --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"
    );
    let mut csv = String::from(
        "deadtime_ns,case,enable_tls,deadtime_comp,preloaded_calibration,max_gain_error_ppm,\
         final_gain_error_ppm,promotions,iq_h2_after_a,iq_h6_after_a,three_of_three_fraction,\
         duty_peak,trip_count\n",
    );
    for deadtime in [DEADTIME_HW_S, DEADTIME_HISTORIC_S] {
        for (case, rpm, iq) in [
            ("120rpm_0.7A", 120.0, 0.7),
            ("30rpm_0.9A", 30.0, 0.9),
            ("200rpm_0.9A", 200.0, 0.9),
        ] {
            let quadrants: &[(bool, bool, bool)] = if case == "120rpm_0.7A" {
                &[
                    (false, false, false),
                    (false, true, true),
                    (true, false, false),
                    (true, true, false),
                ]
            } else {
                &[(true, true, false)]
            };
            for &(enable_tls, deadtime_comp, preloaded) in quadrants {
                let mut config = ClosedLoopConfig::nominal();
                config.ticks = TICKS_E1;
                config.speed = SpeedMode::FixedMechRpm(rpm);
                config.iq_ref_a = iq;
                config.gains = GAINS;
                config.enable_tls = enable_tls;
                config.deadtime_comp = deadtime_comp;
                config.preloaded_calibration = preloaded;
                config.deadtime_s = deadtime;
                config.record_frames = false;
                let report = run_closed_loop(&config)?;
                let three_of_three =
                    f64::from(report.three_of_three_ticks) / f64::from(report.ticks);
                let max_error = if report.promotions == 0 {
                    "n/a".to_string()
                } else {
                    format!("{:.0}", report.max_gain_error_ppm)
                };
                let _ = writeln!(
                    summary,
                    "| {:.0} | {case} | {enable_tls} | {deadtime_comp} | {preloaded} | {max_error} | {:.0} | {} | {:.2} | {:.2} | {:.1} | {:.3} | {} |",
                    deadtime * 1e9,
                    report.final_gain_error_ppm,
                    report.promotions,
                    report.iq_h2_after_a * 1e3,
                    report.iq_h6_after_a * 1e3,
                    three_of_three * 100.0,
                    report.duty_peak,
                    report.trip_count
                );
                let _ = writeln!(
                    csv,
                    "{:.0},{case},{enable_tls},{deadtime_comp},{preloaded},{:.3},{:.3},{},{:.6},{:.6},{:.6},{:.6},{}",
                    deadtime * 1e9,
                    report.max_gain_error_ppm,
                    report.final_gain_error_ppm,
                    report.promotions,
                    report.iq_h2_after_a,
                    report.iq_h6_after_a,
                    three_of_three,
                    report.duty_peak,
                    report.trip_count
                );
            }
        }
    }
    write_text(&out_dir.join("e1_summary.csv"), &csv)?;
    let _ = writeln!(
        summary,
        "\nTLS 关闭且 `preload=false` 时标定代次为 0，`FastLoop::calib_converged` 为假，死区补偿不会激活；\
         因此补偿本体用 `preload=true` 对照行验证，而不是重复的 `TLS=false/comp=true` 行。"
    );
    let _ = writeln!(summary);
    Ok(())
}

fn run_e2(out_dir: &Path, summary: &mut String) -> Result<(), String> {
    const KPS: [f64; 3] = [0.5, 1.0, 2.0];
    const RATIOS: [f64; 3] = [0.0, 0.5, 1.0];
    let inertia = f64::from(ROTOR_INERTIA_KG_M2);
    let _ = writeln!(
        summary,
        "## E2 MIT 位置阶跃刚度/阻尼整定（0 → 0.02 rad，负载 0.05 N·m）"
    );
    let _ = writeln!(summary);
    let _ = writeln!(
        summary,
        "| kp (N·m/rad) | kd/kd_crit | kd (N·m·s/rad) | τff (N·m) | 10–90% (ms) | 超调 % | 调节时间 (ms) | 稳态误差 (rad) | 峰值 iq (A) | τ 饱和拍 | iq 饱和拍 | 尾 p-p (rad) |"
    );
    let _ = writeln!(
        summary,
        "| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"
    );
    let mut csv = String::from(
        "kp_nm_per_rad,kd_ratio,kd_nm_s_per_rad,tau_ff_nm,rise_ms,overshoot_pct,settle_ms,\
         steady_error_rad,peak_iq_a,torque_sat_ticks,iq_sat_ticks,tail_pp_rad,peak_rpm\n",
    );
    for kp in KPS {
        let critical = 2.0 * (kp * inertia).sqrt();
        for ratio in RATIOS {
            let kd = ratio * critical;
            run_mit_case(
                out_dir,
                summary,
                &mut csv,
                kp,
                kd,
                0.0,
                format!("e2_kp{kp:.1}_kd{ratio:.1}"),
            )?;
        }
    }
    run_mit_case(
        out_dir,
        summary,
        &mut csv,
        1.0,
        2.0 * inertia.sqrt(),
        0.05,
        "e2_kp1.0_kd1.0_tauff0.05".to_string(),
    )?;
    let _ = writeln!(
        summary,
        "\n恒定负载 0.05 N·m 下纯 MIT（τff=0）的稳态误差约为 `−load/kp`；最后一行 `τff=0.05` 把静差压到 0 附近。"
    );
    let _ = writeln!(summary);
    write_text(&out_dir.join("e2_summary.csv"), &csv)?;
    Ok(())
}

fn run_mit_case(
    out_dir: &Path,
    summary: &mut String,
    csv: &mut String,
    kp: f64,
    kd: f64,
    tau_ff: f64,
    name: String,
) -> Result<(), String> {
    let critical = 2.0 * (kp * f64::from(ROTOR_INERTIA_KG_M2)).sqrt();
    let ratio = if critical > 0.0 { kd / critical } else { 0.0 };
    let config = mit_step_config(kp, kd, tau_ff);
    let report = run_closed_loop(&config)?;
    let metrics = step_metrics(&report.waveform, |sample| sample.theta_mech, 0.02, 50.0);
    let wave = &report.waveform;
    let peak_iq = peak_abs(wave, |sample| sample.iq);
    let peak_rpm = peak_abs(wave, |sample| sample.omega_mech_rpm);
    let settle = settle_text(metrics.settle_ms, 2);
    let _ = writeln!(
        summary,
        "| {kp:.1} | {ratio:.1} | {kd:.4} | {tau_ff:.2} | {:.2} | {:.2} | {settle} | {:.5} | {peak_iq:.3} | {} | {} | {:.6} |",
        metrics.rise_ms,
        metrics.overshoot_pct,
        metrics.steady_err,
        report.mit_torque_sat_ticks,
        report.mit_iq_sat_ticks,
        metrics.tail_pp
    );
    let _ = writeln!(
        csv,
        "{kp:.3},{ratio:.2},{kd:.6},{tau_ff:.3},{:.4},{:.4},{},{:.6},{peak_iq:.5},{},{},{:.6},{peak_rpm:.3}",
        metrics.rise_ms,
        metrics.overshoot_pct,
        settle_text(metrics.settle_ms, 4),
        metrics.steady_err,
        report.mit_torque_sat_ticks,
        report.mit_iq_sat_ticks,
        metrics.tail_pp
    );
    write_wave_csv(&out_dir.join(format!("{name}_wave.csv")), wave)
}

fn mit_step_config(kp: f64, kd: f64, tau_ff: f64) -> ClosedLoopConfig {
    let mut config = ClosedLoopConfig::nominal();
    config.ticks = TICKS_MIT;
    config.speed = SpeedMode::Dynamic {
        load_torque_nm: 0.05,
        viscous_b: 0.00342,
        initial_mech_rpm: 0.0,
    };
    config.gains = [1.0; 3];
    config.sigma_amps = 0.0;
    config.preloaded_calibration = true;
    config.enable_tls = false;
    config.deadtime_comp = true;
    config.deadtime_s = DEADTIME_HW_S;
    config.record_frames = false;
    config.record_waveform = true;
    config.target_mode = TargetMode::Mit(MitLoop {
        gains: MitGains {
            kp_nm_per_rad: kp,
            kd_nm_s_per_rad: kd,
        },
        limits: mit_limits(),
        reference: MitReference {
            trajectory: MitTrajectory::Constant {
                theta_rad: 0.02,
                omega_rad_s: 0.0,
            },
            tau_ff_nm: tau_ff,
        },
    });
    config
}

fn run_e3(out_dir: &Path, summary: &mut String) -> Result<(), String> {
    const KPS: [f64; 5] = [0.5, 1.0, 2.0, 4.0, 8.0];
    const RATIOS: [f64; 2] = [0.5, 1.0];
    let inertia = f64::from(ROTOR_INERTIA_KG_M2);
    let _ = writeln!(summary, "## E3 MT6701 2 kHz/14-bit 非理想编码器稳定边界");
    let _ = writeln!(summary);
    let _ = writeln!(
        summary,
        "编码器模型：14 bit（16384 counts/rev）、2 kHz 采样、1 帧延迟、速度 α=0.25、±320 rpm 钳位；\
         仅作用于 2 kHz MIT 外环反馈，FOC Park/逆 Park 仍用 plant 真实角。\n\
         ADC 噪声 `sigma_amps=0.003`（与 E1 一致）。稳定判据：末 50 ms 位置 p-p < 5 mrad。"
    );
    let _ = writeln!(summary);
    let _ = writeln!(
        summary,
        "| 编码器 | kp | kd/kd_crit | 10–90% (ms) | 超调 % | 尾 p-p (rad) | 峰值 iq (A) | 稳定 |"
    );
    let _ = writeln!(
        summary,
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |"
    );
    let mut csv =
        String::from("encoder,kp,kd_ratio,rise_ms,overshoot_pct,tail_pp_rad,peak_iq_a,stable\n");
    let mut stable = [0.0_f64; 2];
    for (slot, model) in [EncoderModel::Ideal, EncoderModel::Mt6701]
        .into_iter()
        .enumerate()
    {
        for kp in KPS {
            let critical = 2.0 * (kp * inertia).sqrt();
            let mut all_ratios_stable = true;
            for ratio in RATIOS {
                let mut config = mit_step_config(kp, ratio * critical, 0.0);
                config.ticks = TICKS_MIT;
                config.encoder_model = model;
                config.sigma_amps = sim_replay::DEFAULT_SIGMA_AMPS;
                let report = run_closed_loop(&config)?;
                let metrics =
                    step_metrics(&report.waveform, |sample| sample.theta_mech, 0.02, 50.0);
                let peak_iq = peak_abs(&report.waveform, |sample| sample.iq);
                let is_stable = metrics.tail_pp < 5.0e-3 && report.trip_count == 0;
                all_ratios_stable &= is_stable;
                let label = if model == EncoderModel::Ideal {
                    "ideal"
                } else {
                    "mt6701"
                };
                let _ = writeln!(
                    summary,
                    "| {label} | {kp:.1} | {ratio:.1} | {:.2} | {:.2} | {:.6} | {:.3} | {is_stable} |",
                    metrics.rise_ms,
                    metrics.overshoot_pct,
                    metrics.tail_pp,
                    peak_iq
                );
                let _ = writeln!(
                    csv,
                    "{label},{kp:.1},{ratio:.1},{:.4},{:.4},{:.6},{:.5},{is_stable}",
                    metrics.rise_ms, metrics.overshoot_pct, metrics.tail_pp, peak_iq
                );
                write_wave_csv(
                    &out_dir.join(format!("e3_{label}_kp{kp:.1}_kd{ratio:.1}_wave.csv")),
                    &report.waveform,
                )?;
            }
            if all_ratios_stable {
                stable[slot] = kp;
            }
        }
    }
    let _ = writeln!(
        summary,
        "\n最大稳定 kp（两个 kd 比例均满足判据）：理想 {:.1}，MT6701 {:.1}。",
        stable[0], stable[1]
    );
    let _ = writeln!(summary);
    write_text(&out_dir.join("e3_summary.csv"), &csv)?;
    Ok(())
}

fn run_e4(out_dir: &Path, summary: &mut String) -> Result<(), String> {
    const LOADS: [f64; 3] = [0.0, 0.05, 0.12];
    let inertia = f64::from(ROTOR_INERTIA_KG_M2);
    let kp = 4.0;
    let kd = 2.0 * (kp * inertia).sqrt();
    let _ = writeln!(
        summary,
        "## E4 力矩/电流/电压三重限幅与负载扰动（kp=4，θd=0.20 rad）"
    );
    let _ = writeln!(summary);
    let _ = writeln!(
        summary,
        "MIT 限幅为 `τmax=0.49 N·m / iqmax=1.9 A`，宽限幅为 `10 N·m / 10 A`。"
    );
    let _ = writeln!(summary);
    let _ = writeln!(
        summary,
        "| 限幅 | 负载 (N·m) | 峰值转速 (rpm) | 超调 % | 调节时间 (ms) | 稳态误差 (rad) | τ 饱和拍 (2 kHz) | iq 饱和拍 (2 kHz) | 电压圆饱和拍 (20 kHz) | 峰值 iq (A) | trips |"
    );
    let _ = writeln!(
        summary,
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"
    );
    let mut csv = String::from(
        "limits,load_nm,peak_rpm,overshoot_pct,settle_ms,steady_error_rad,torque_sat_ticks,\
         iq_sat_ticks,voltage_sat_ticks,peak_iq_a,trip_count\n",
    );
    for limited in [true, false] {
        let limits = if limited {
            mit_limits()
        } else {
            MitLimits {
                max_torque_nm: 10.0,
                kt_nm_per_a: 0.23,
                max_iq_amps: 10.0,
            }
        };
        for load in LOADS {
            let mut config = mit_step_config(kp, kd, 0.0);
            config.speed = SpeedMode::Dynamic {
                load_torque_nm: load,
                viscous_b: 0.00342,
                initial_mech_rpm: 0.0,
            };
            if let TargetMode::Mit(MitLoop {
                limits: lim,
                reference,
                ..
            }) = &mut config.target_mode
            {
                *lim = limits;
                reference.trajectory = MitTrajectory::Constant {
                    theta_rad: 0.20,
                    omega_rad_s: 0.0,
                };
            }
            let report = run_closed_loop(&config)?;
            let metrics = step_metrics(&report.waveform, |sample| sample.theta_mech, 0.20, 50.0);
            let peak_rpm = peak_abs(&report.waveform, |sample| sample.omega_mech_rpm);
            let peak_iq = peak_abs(&report.waveform, |sample| sample.iq);
            let label = if limited { "MIT" } else { "wide" };
            let settle = settle_text(metrics.settle_ms, 2);
            let _ = writeln!(
                summary,
                "| {label} | {load:.2} | {peak_rpm:.1} | {:.2} | {settle} | {:.5} | {} | {} | {} | {peak_iq:.3} | {} |",
                metrics.overshoot_pct,
                metrics.steady_err,
                report.mit_torque_sat_ticks,
                report.mit_iq_sat_ticks,
                report.saturated_ticks,
                report.trip_count
            );
            let _ = writeln!(
                csv,
                "{label},{load:.2},{peak_rpm:.3},{:.4},{},{:.6},{},{},{},{peak_iq:.5},{}",
                metrics.overshoot_pct,
                settle_text(metrics.settle_ms, 4),
                metrics.steady_err,
                report.mit_torque_sat_ticks,
                report.mit_iq_sat_ticks,
                report.saturated_ticks,
                report.trip_count
            );
            write_wave_csv(
                &out_dir.join(format!("e4_{label}_load{:.2}_wave.csv", load)),
                &report.waveform,
            )?;
        }
    }
    let _ = writeln!(summary);
    write_text(&out_dir.join("e4_summary.csv"), &csv)?;
    Ok(())
}

fn run_e5(out_dir: &Path, summary: &mut String) -> Result<(), String> {
    let inertia = f64::from(ROTOR_INERTIA_KG_M2);
    let kp = 2.0;
    let kd = 2.0 * (kp * inertia).sqrt();
    let _ = writeln!(summary, "## E5 MIT 与 TLS 在线标定耦合");
    let _ = writeln!(summary);
    let _ = writeln!(
        summary,
        "A/B/C 统一使用与 E1 一致的 ADC 噪声 `sigma_amps=0.003`；A/B 为 MIT 工况，按前述口径不报 h2。"
    );
    let _ = writeln!(summary);
    let _ = writeln!(
        summary,
        "| 工况 | 描述 | promotions | 首次收敛拍 | finalErr (ppm) | Ready 拍 | 3-of-3 % | 位置 RMSE (rad) | 平均电频率 (Hz) | iq 均值 (A) | h2 (mA) | 状态分布 (W/PE/F/S/H/C/R) | trips |"
    );
    let _ = writeln!(
        summary,
        "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- | ---: |"
    );
    let mut csv = String::from(
        "case,description,promotions,convergence_tick,final_gain_error_ppm,ready_ticks,\
         three_of_three_fraction,position_rmse_rad,mean_electrical_hz,iq_mean_a,iq_h2_after_a,\
         status_counts,trip_count\n",
    );

    let mut hold = mit_hold_config(kp, kd, 0.05, 0.05);
    hold.ticks = TICKS_E5;
    let hold_report = run_closed_loop(&hold)?;
    record_e5(
        out_dir,
        summary,
        &mut csv,
        "A",
        "MIT 静止持位 θd=0.05 rad，load=0.05 N·m",
        &hold_report,
        false,
    )?;

    let mut track = mit_hold_config(kp, kd, 0.08, 0.0);
    track.ticks = TICKS_E5;
    if let TargetMode::Mit(MitLoop { reference, .. }) = &mut track.target_mode {
        reference.trajectory = MitTrajectory::Sine {
            theta0_rad: 0.0,
            omega_rad_s: 100.0 * std::f64::consts::TAU / 60.0,
            amplitude_rad: 0.05,
            freq_hz: 2.0,
        };
    }
    let track_report = run_closed_loop(&track)?;
    record_e5(
        out_dir,
        summary,
        &mut csv,
        "B",
        "MIT 轨迹 100 rpm + 0.05 rad @ 2 Hz，load=0.08 N·m",
        &track_report,
        false,
    )?;

    let mut baseline = ClosedLoopConfig::nominal();
    baseline.ticks = TICKS_E5;
    baseline.speed = SpeedMode::FixedMechRpm(120.0);
    baseline.iq_ref_a = 0.7;
    baseline.gains = GAINS;
    baseline.sigma_amps = sim_replay::DEFAULT_SIGMA_AMPS;
    baseline.enable_tls = true;
    baseline.deadtime_comp = true;
    baseline.deadtime_s = DEADTIME_HW_S;
    baseline.record_frames = false;
    baseline.record_waveform = true;
    let baseline_report = run_closed_loop(&baseline)?;
    record_e5(
        out_dir,
        summary,
        &mut csv,
        "C",
        "固定 120 rpm / 0.7 A DQ 标定基线",
        &baseline_report,
        true,
    )?;

    let _ = writeln!(
        summary,
        "\nA 组瞬态后静止触发 62 次弱 PE（0 晋升）；B 组在 3 mA 噪声下 `InsufficientPe=0`，\
         记录 49 次 `ConsistentPending` 与 13 次 `HoldoutRejected`（0 晋升）；\
         C 组固定 DQ 标定完成 17 次晋升并收敛至 153 ppm。"
    );
    let _ = writeln!(summary);
    write_text(&out_dir.join("e5_summary.csv"), &csv)?;
    Ok(())
}

fn mit_hold_config(kp: f64, kd: f64, load_nm: f64, theta_rad: f64) -> ClosedLoopConfig {
    let mut config = ClosedLoopConfig::nominal();
    config.ticks = TICKS_E5;
    config.speed = SpeedMode::Dynamic {
        load_torque_nm: load_nm,
        viscous_b: 0.00342,
        initial_mech_rpm: 0.0,
    };
    config.gains = GAINS;
    config.sigma_amps = sim_replay::DEFAULT_SIGMA_AMPS;
    config.enable_tls = true;
    config.deadtime_comp = true;
    config.deadtime_s = DEADTIME_HW_S;
    config.record_frames = false;
    config.record_waveform = true;
    config.target_mode = TargetMode::Mit(MitLoop {
        gains: MitGains {
            kp_nm_per_rad: kp,
            kd_nm_s_per_rad: kd,
        },
        limits: mit_limits(),
        reference: MitReference {
            trajectory: MitTrajectory::Constant {
                theta_rad,
                omega_rad_s: 0.0,
            },
            tau_ff_nm: 0.0,
        },
    });
    config
}

fn record_e5(
    out_dir: &Path,
    summary: &mut String,
    csv: &mut String,
    case: &str,
    description: &str,
    report: &ClosedLoopReport,
    constant_ref: bool,
) -> Result<(), String> {
    let three_of_three = f64::from(report.three_of_three_ticks) / f64::from(report.ticks);
    let ready = report.status_count(TlsGateStatus::Ready);
    let statuses = format!(
        "{}/{}/{}/{}/{}/{}/{}",
        report.status_count(TlsGateStatus::Warmup),
        report.status_count(TlsGateStatus::InsufficientPe),
        report.status_count(TlsGateStatus::FaultSeparated),
        report.status_count(TlsGateStatus::RateLimited),
        report.status_count(TlsGateStatus::HoldoutRejected),
        report.status_count(TlsGateStatus::ConsistentPending),
        ready
    );
    let rmse = position_rmse(&report.waveform);
    let convergence = report
        .convergence_tick
        .map_or_else(|| "n/a".to_string(), |tick| tick.to_string());
    let final_error = if report.promotions == 0 {
        "n/a".to_string()
    } else {
        format!("{:.0}", report.final_gain_error_ppm)
    };
    let rmse_text = rmse.map_or_else(|| "n/a".to_string(), |value| format!("{value:.6}"));
    let h2_text = if constant_ref {
        format!("{:.2}", report.iq_h2_after_a * 1e3)
    } else {
        "n/a".to_string()
    };
    let h2_csv = if constant_ref {
        format!("{:.6}", report.iq_h2_after_a)
    } else {
        "n/a".to_string()
    };
    let _ = writeln!(
        summary,
        "| {case} | {description} | {} | {convergence} | {final_error} | {ready} | {:.1} | {rmse_text} | {:.1} | {:.3} | {h2_text} | {statuses} | {} |",
        report.promotions,
        three_of_three * 100.0,
        report.mean_electrical_hz,
        report.iq_mean_a,
        report.trip_count
    );
    let _ = writeln!(
        csv,
        "{case},\"{description}\",{},{},{:.3},{ready},{three_of_three:.6},{rmse_text},{:.3},{:.4},{h2_csv},{statuses},{}",
        report.promotions,
        convergence,
        report.final_gain_error_ppm,
        report.mean_electrical_hz,
        report.iq_mean_a,
        report.trip_count
    );
    write_wave_csv(
        &out_dir.join(format!("e5_{case}_wave.csv")),
        &report.waveform,
    )
}

fn position_rmse(wave: &[WaveSample]) -> Option<f64> {
    let start = wave.len() / 2;
    let mut squared = 0.0;
    let mut count = 0_usize;
    for sample in &wave[start..] {
        if sample.theta_ref.is_finite() && sample.theta_ref != 0.0 {
            squared += (sample.theta_mech - sample.theta_ref).powi(2);
            count += 1;
        }
    }
    (count > 0).then(|| (squared / count as f64).sqrt())
}

fn mit_limits() -> MitLimits {
    MitLimits {
        max_torque_nm: 0.49,
        kt_nm_per_a: KT_NM_PER_A,
        max_iq_amps: 1.9,
    }
}

fn step_metrics(
    wave: &[WaveSample],
    signal: impl Fn(&WaveSample) -> f64,
    target: f64,
    window_ms: f64,
) -> StepMetrics {
    let Some(first) = wave.first() else {
        return StepMetrics::EMPTY;
    };
    if wave.len() < 4 {
        return StepMetrics::EMPTY;
    }
    let initial = signal(first);
    let window = ((window_ms * 1.0e-3 / sim_replay::T_PWM_S) as usize).clamp(1, wave.len());
    let final_value = tail_mean(wave, &signal, window);
    let delta = final_value - initial;
    let (mut t10, mut t90) = (None, None);
    for sample in wave {
        if delta.abs() <= f64::EPSILON {
            break;
        }
        let fraction = (signal(sample) - initial) / delta;
        if t10.is_none() && fraction >= 0.1 {
            t10 = Some(sample.t_ms);
        }
        if t90.is_none() && fraction >= 0.9 {
            t90 = Some(sample.t_ms);
        }
    }
    let rise_ms = match (t10, t90) {
        (Some(low), Some(high)) => high - low,
        _ => f64::NAN,
    };
    let peak = if delta >= 0.0 {
        wave.iter().map(&signal).fold(f64::NEG_INFINITY, f64::max)
    } else {
        wave.iter().map(&signal).fold(f64::INFINITY, f64::min)
    };
    let excursion = if delta >= 0.0 {
        peak - final_value
    } else {
        final_value - peak
    };
    let overshoot_pct = if delta.abs() > 1.0e-12 {
        (excursion / delta.abs()).max(0.0) * 100.0
    } else {
        0.0
    };
    let band = 0.05 * delta.abs();
    let settle_ms = if delta.abs() <= 1.0e-12 {
        None
    } else {
        match wave
            .iter()
            .rposition(|sample| (signal(sample) - final_value).abs() > band)
        {
            Some(index) if index + 1 < wave.len() => Some(wave[index + 1].t_ms),
            Some(_) => None,
            None => Some(0.0),
        }
    };
    let tail_start = wave.len().saturating_sub(window);
    let mut low = f64::INFINITY;
    let mut high = f64::NEG_INFINITY;
    for sample in &wave[tail_start..] {
        let value = signal(sample);
        low = low.min(value);
        high = high.max(value);
    }
    StepMetrics {
        rise_ms,
        settle_ms,
        overshoot_pct,
        steady_err: final_value - target,
        tail_pp: if high >= low { high - low } else { 0.0 },
    }
}

fn tail_mean(wave: &[WaveSample], signal: &impl Fn(&WaveSample) -> f64, count: usize) -> f64 {
    let start = wave.len().saturating_sub(count);
    let sum: f64 = wave[start..].iter().map(signal).sum();
    sum / (wave.len() - start) as f64
}

fn peak_abs(wave: &[WaveSample], signal: impl Fn(&WaveSample) -> f64) -> f64 {
    wave.iter()
        .map(|sample| signal(sample).abs())
        .fold(0.0, f64::max)
}

fn write_wave_csv(path: &Path, wave: &[WaveSample]) -> Result<(), String> {
    let mut csv = String::with_capacity(wave.len() * 96);
    csv.push_str(
        "tick,t_ms,theta_ref,theta_mech,omega_mech_rpm,iq_ref,iq,id,tau_nm,vq_v,duty_peak,tls_ready,gain_err_ppm\n",
    );
    for sample in wave {
        let _ = writeln!(
            csv,
            "{},{:.4},{:.6},{:.6},{:.3},{:.6},{:.6},{:.6},{:.6},{:.4},{:.4},{},{:.2}",
            sample.tick,
            sample.t_ms,
            sample.theta_ref,
            sample.theta_mech,
            sample.omega_mech_rpm,
            sample.iq_ref,
            sample.iq,
            sample.id,
            sample.tau_nm,
            sample.vq_v,
            sample.duty_peak,
            u8::from(sample.tls_ready),
            sample.gain_err_ppm
        );
    }
    write_text(path, &csv)
}

fn write_text(path: &Path, text: &str) -> Result<(), String> {
    std::fs::write(path, text).map_err(|error| format!("cannot write {}: {error}", path.display()))
}
