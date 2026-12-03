//! 三相标定端到端契约：发布零位、2-of-3 盲性、TLS 精度、慢漂预算、带宽与电压圆。

use algorithms::motor::config_policy::{self, CURRENT_BW_RAD_S};
use algorithms::{TlsGainGate, TlsGateStatus, TlsSampleInput};
use contracts::joint::protocol_wire::modulation_to_duty_norm;
use contracts::motor::config_hw as hw;
use contracts::motor::protocol_safety::{
    RawTraceFrame, FLAG_RAIL_CLIP, FLAG_RECONSTRUCTED, FLAG_WINDOW_A, FLAG_WINDOW_B, FLAG_WINDOW_C,
};
use contracts::motor::protocol_types::DqTarget;
use foc_fast_core::motor::chain_current::{CurrentLoop, MotorParams};
use foc_fast_core::motor::chain_foc::Dq;
use foc_fast_core::motor::chain_svpwm::space_vector_pwm;
use motor_safety::{CalibrationBank, SafetySupervisor};
use sim_replay::{generate_rotating_trace, generate_trace, replay_trace, Scenario, TwinConfig};

fn input(frame: RawTraceFrame) -> TlsSampleInput {
    TlsSampleInput {
        code: frame.code,
        window_all_three: frame.has_flag(FLAG_WINDOW_A)
            && frame.has_flag(FLAG_WINDOW_B)
            && frame.has_flag(FLAG_WINDOW_C),
        reconstructed: frame.has_flag(FLAG_RECONSTRUCTED),
        rail_clip: frame.has_flag(FLAG_RAIL_CLIP),
    }
}

// 校正因子真值 `c ∝ 1/S`，`Σ c = 3`。
fn correction_truth(gains: [f64; 3]) -> [f32; 3] {
    let inv = [1.0 / gains[0], 1.0 / gains[1], 1.0 / gains[2]];
    let sum = inv[0] + inv[1] + inv[2];
    [
        (3.0 * inv[0] / sum) as f32,
        (3.0 * inv[1] / sum) as f32,
        (3.0 * inv[2] / sum) as f32,
    ]
}

fn max_abs_error(actual: [f32; 3], expected: [f32; 3]) -> f32 {
    let [a0, a1, a2] = actual;
    let [e0, e1, e2] = expected;
    (a0 - e0).abs().max((a1 - e1).abs()).max((a2 - e2).abs())
}

/// `Ready` 发布的 `ActiveCalibration.offset_lsb` 必须严格保留 C0 `boot_offset`。
#[test]
fn ready_candidate_preserves_boot_offset() {
    let boot = [2_035.0_f32, 2_042.0, 2_051.0];
    let trace = generate_trace(Scenario::NominalRotating);
    let mut gate = TlsGainGate::new_with_offset(boot);
    assert_eq!(gate.boot_offset(), boot);

    let mut safety = SafetySupervisor::with_boot_offset(boot);
    let bank = CalibrationBank::new();
    let mut generation = 0_u32;
    let mut published = false;

    for frame in trace {
        if gate.step(input(frame)) != TlsGateStatus::Ready {
            continue;
        }
        let Some(candidate) = gate.candidate() else {
            panic!("Ready without candidate");
        };
        assert_eq!(candidate.offset_lsb, boot);
        generation += 1;
        let calibration = candidate.into_active(generation);
        let Some(permit) = safety.authorize_promotion(&calibration) else {
            panic!("valid candidate rejected by S-Plane: {calibration:?}");
        };
        assert!(bank.publish(calibration, permit));
        published = true;
        break;
    }

    assert!(published, "nominal trace must publish");
    let Some(active) = bank.snapshot() else {
        panic!("bank is empty after a successful publish");
    };
    assert_eq!(active.offset_lsb, boot);
}

/// 2-of-3 样本 `(a, b, −a−b)` 的协方差零空间恒为 `[1,1,1]`，对相对增益全盲；
/// 正确打标的帧不进入标定，绕过打标也只能得到单位校正因子。
#[test]
fn two_of_three_reconstruction_is_calibration_blind() {
    let trace = generate_trace(Scenario::ReconstructedMix);
    let reconstructed: Vec<RawTraceFrame> = trace
        .iter()
        .copied()
        .filter(|frame| frame.has_flag(FLAG_RECONSTRUCTED))
        .collect();
    assert_eq!(reconstructed.len(), 500);

    // 正确路径：带标志的 2-of-3 帧被跳过，永不 Ready。
    let mut guarded = TlsGainGate::new();
    for frame in &reconstructed {
        let status = guarded.step(input(*frame));
        assert_ne!(status, TlsGateStatus::Ready);
        assert!(guarded.candidate().is_none());
        assert!(!frame.has_flag(FLAG_WINDOW_C));
    }

    // 绕过准入（错误地把 2-of-3 当 3-of-3）：TLS 仍只能解出 [1,1,1]。
    let mut unguarded = TlsGainGate::new();
    let mut estimates = 0_u32;
    for frame in &reconstructed {
        let status = unguarded.step(TlsSampleInput {
            code: frame.code,
            window_all_three: true,
            reconstructed: false,
            rail_clip: false,
        });
        if let Some(estimate) = unguarded.last_estimate() {
            estimates += 1;
            for value in estimate {
                assert!(
                    (value - 1.0).abs() < 5.0e-3,
                    "2-of-3 estimate must be blind, got {estimate:?}"
                );
            }
        }
        assert_ne!(status, TlsGateStatus::Ready);
    }
    assert!(estimates >= 5, "expected at least five blind windows");
    assert!(unguarded.candidate().is_none());
}

fn tls_ready_error(gains: [f64; 3], amps: f64, seed: u64) -> (f32, u32) {
    let config = TwinConfig {
        frames: 4_000,
        amplitude_amps: amps,
        frequency_hz: 70.0,
        theta0_rad: 0.0,
        gains,
        offset_amps: [0.012, -0.008, 0.005],
        sigma_amps: 0.003,
        seed,
    };
    let trace = generate_rotating_trace(&config);
    let mut gate = TlsGainGate::new();
    let mut ready_tick = None;
    for frame in &trace {
        if gate.step(input(*frame)) == TlsGateStatus::Ready {
            ready_tick = Some(frame.tick);
            break;
        }
    }
    let Some(tick) = ready_tick else {
        panic!(
            "TLS never reached Ready at {amps} A (status {:?})",
            gate.status()
        );
    };
    let Some(candidate) = gate.candidate() else {
        panic!("Ready without candidate at {amps} A");
    };
    let error = max_abs_error(candidate.gain, correction_truth(gains));
    (error, tick)
}

/// 5 % 灵敏度失配下，0.5/2/4 A 都在 200 ms 内发布且误差 < 0.5 %。
#[test]
fn tls_error_below_half_percent_and_ready_under_200ms() {
    let gains = [1.05, 0.96, 0.99];
    for (index, amps) in [0.5_f64, 2.0, 4.0].into_iter().enumerate() {
        let (error, tick) = tls_ready_error(gains, amps, 0x5EED_0100 + index as u64);
        println!("amps={amps} ready_tick={tick} err={error:.6}");
        assert!(tick < 4_000, "{amps} A: Ready at tick {tick} (>= 200 ms)");
        assert!(error < 5.0e-3, "{amps} A: TLS error {error} >= 0.5 %");
    }
}

/// 0.5 %/s 单向缓漂在 2 % 累计预算内持续跟踪并发布，超出预算即冻结。
#[test]
fn slow_drift_stays_tracked_within_budget() {
    let summary = replay_trace(&generate_trace(Scenario::SlowSolderDrift));
    println!(
        "drift promoted={} promotions={} status={:?} gain={:?}",
        summary.tls_promoted, summary.promotions_authorized, summary.tls_status, summary.tls_gain
    );
    assert!(summary.tls_promoted);
    assert!(
        summary.promotions_authorized > 1,
        "drift must keep updating"
    );
    // 锚点在首次 Ready 时 ≈ [1,1,1]（漂移起点），终值与它的距离就是预算用量。
    let Some(gain) = summary.tls_gain else {
        panic!("drift trace must keep a tracked candidate");
    };
    let used = max_abs_error(gain, [1.0; 3]);
    assert!(
        used <= config_policy::TLS_MAX_CUMULATIVE_DRIFT + 1.0e-3,
        "slow drift used {used} of the cumulative budget; gain={gain:?}"
    );
}

struct StepMetrics {
    peak: f32,
    rise_us: f32,
    overshoot_pct: f32,
    peak_volts: f32,
}

fn q_step(loop_: &mut CurrentLoop, target_a: f32, vbus_v: f32) -> StepMetrics {
    const DT: f32 = 50.0e-6;
    const STEPS: usize = 800;
    const R: f32 = 5.16;
    const L: f32 = 2.38e-3;
    let mut iq = 0.0_f32;
    let mut peak = 0.0_f32;
    let mut peak_volts = 0.0_f32;
    let mut rise_us = f32::INFINITY;
    for step in 0..STEPS {
        let volts = loop_.current_loop(
            Dq {
                d_amps: 0.0,
                q_amps: iq,
            },
            DqTarget {
                d_amps: 0.0,
                q_amps: target_a,
            },
            0.0,
            vbus_v,
            DT,
        );
        peak_volts = peak_volts.max(volts.q_v.abs());
        iq += DT * (volts.q_v - R * iq) / L;
        peak = peak.max(iq);
        if rise_us.is_infinite() && iq >= 0.9 * target_a {
            rise_us = step as f32 * DT * 1.0e6;
        }
    }
    StepMetrics {
        peak,
        rise_us,
        overshoot_pct: (peak - target_a) / target_a * 100.0,
        peak_volts,
    }
}

/// 159 Hz 下电压命令始终落在 SVPWM 线性区内切圆内，且阶跃能到达目标。
#[test]
fn bandwidth_and_voltage_circle() {
    let motor = MotorParams {
        r_ohm: 5.16,
        ld_h: 2.38e-3,
        lq_h: 2.38e-3,
        flux_wb: 0.0,
    };
    let vbus = 24.0_f32;
    let linear_limit = (2.0 * hw::D_MAX - 1.0) / 3.0_f32.sqrt() * vbus;

    for target in [0.5_f32, 1.6] {
        let Some(mut loop_) = CurrentLoop::new(motor, CURRENT_BW_RAD_S) else {
            panic!("valid motor rejected");
        };
        let metrics = q_step(&mut loop_, target, vbus);
        println!(
            "target={target} peak={:.4} rise_us={:.1} overshoot={:.2}% peak_v={:.4}",
            metrics.peak, metrics.rise_us, metrics.overshoot_pct, metrics.peak_volts
        );
        assert!(
            metrics.peak_volts <= linear_limit + 1.0e-4,
            "|v| {} exceeds linear circle {linear_limit}",
            metrics.peak_volts
        );
        assert!(metrics.peak.is_finite() && metrics.peak >= target - 1.0e-3);
    }

    // 0.1 % 内缩避免把“恰好落在边界”的 Q15 量化算成削顶。
    let max_duty = hw::D_MAX;
    let min_duty = 1.0 - hw::D_MAX;
    let m_mag = 1.5 * linear_limit / vbus * 0.999;
    let mut clipped = 0_u32;
    for degree in 0..360 {
        let theta = f32::to_radians(degree as f32);
        for duty in space_vector_pwm(m_mag * theta.cos(), m_mag * theta.sin()) {
            let norm = modulation_to_duty_norm(duty);
            if norm >= max_duty - 1.0 / f32::from(hw::PWM_ARR)
                || norm <= min_duty + 1.0 / f32::from(hw::PWM_ARR)
            {
                clipped += 1;
            }
        }
    }
    assert_eq!(clipped, 0, "linear circle must not clip");
}
