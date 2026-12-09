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
    (0..3)
        .map(|i| (actual[i] - expected[i]).abs())
        .fold(0.0, f32::max)
}
#[test]
fn ready_candidate_preserves_boot_offset() {
    let boot = [2_035.0_f32, 2_042.0, 2_051.0];
    let mut gate = TlsGainGate::new_with_offset(boot);
    assert_eq!(gate.boot_offset(), boot);
    let mut safety = SafetySupervisor::with_boot_offset(boot);
    let bank = CalibrationBank::new();
    let mut generation = 0_u32;
    let mut published = false;
    for frame in generate_trace(Scenario::NominalRotating) {
        if gate.step(input(frame)) != TlsGateStatus::Ready {
            continue;
        }
        let candidate = gate.candidate().expect("Ready without candidate");
        assert_eq!(candidate.offset_lsb, boot);
        generation += 1;
        let calibration = candidate.into_active(generation);
        let permit = safety
            .authorize_promotion(&calibration)
            .expect("valid candidate rejected by S-Plane");
        assert!(bank.publish(calibration, permit));
        published = true;
        break;
    }
    assert!(published, "nominal trace must publish");
    let active = bank
        .snapshot()
        .expect("bank is empty after a successful publish");
    assert_eq!(active.offset_lsb, boot);
}
#[test]
fn two_of_three_reconstruction_is_calibration_blind() {
    let reconstructed: Vec<RawTraceFrame> = generate_trace(Scenario::ReconstructedMix)
        .into_iter()
        .filter(|frame| frame.has_flag(FLAG_RECONSTRUCTED))
        .collect();
    assert_eq!(reconstructed.len(), 500);
    let mut guarded = TlsGainGate::new();
    for frame in &reconstructed {
        assert_ne!(guarded.step(input(*frame)), TlsGateStatus::Ready);
        assert!(guarded.candidate().is_none());
        assert!(!frame.has_flag(FLAG_WINDOW_C));
    }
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
    let mut gate = TlsGainGate::new();
    let mut ready_tick = None;
    for frame in &generate_rotating_trace(&config) {
        if gate.step(input(*frame)) == TlsGateStatus::Ready {
            ready_tick = Some(frame.tick);
            break;
        }
    }
    let tick = ready_tick.unwrap_or_else(|| {
        panic!(
            "TLS never reached Ready at {amps} A (status {:?})",
            gate.status()
        )
    });
    let candidate = gate.candidate().expect("Ready without candidate");
    (max_abs_error(candidate.gain, correction_truth(gains)), tick)
}
#[test]
fn tls_error_below_half_percent_and_ready_under_200ms() {
    let gains = [1.05, 0.96, 0.99];
    for (index, amps) in [0.5_f64, 2.0, 4.0].into_iter().enumerate() {
        let (error, tick) = tls_ready_error(gains, amps, 0x5EED_0100 + index as u64);
        assert!(tick < 4_000, "{amps} A: Ready at tick {tick} (>= 200 ms)");
        assert!(error < 5.0e-3, "{amps} A: TLS error {error} >= 0.5 %");
    }
}
#[test]
fn slow_drift_stays_tracked_within_budget() {
    let summary = replay_trace(&generate_trace(Scenario::SlowSolderDrift));
    assert!(summary.tls_promoted);
    assert!(
        summary.promotions_authorized > 1,
        "drift must keep updating"
    );
    let gain = summary
        .tls_gain
        .expect("drift trace must keep a tracked candidate");
    let used = max_abs_error(gain, [1.0; 3]);
    assert!(
        used <= config_policy::TLS_MAX_CUMULATIVE_DRIFT + 1.0e-3,
        "slow drift used {used} of the cumulative budget; gain={gain:?}"
    );
}
struct StepMetrics {
    peak: f32,
    peak_volts: f32,
}
fn q_step(loop_: &mut CurrentLoop, target_a: f32, vbus_v: f32) -> StepMetrics {
    const DT: f32 = 50.0e-6;
    const R: f32 = 5.16;
    const L: f32 = 2.38e-3;
    let (mut iq, mut peak, mut peak_volts) = (0.0_f32, 0.0_f32, 0.0_f32);
    for _ in 0..800 {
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
    }
    StepMetrics { peak, peak_volts }
}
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
        let mut loop_ = CurrentLoop::new(motor, CURRENT_BW_RAD_S).expect("valid motor rejected");
        let metrics = q_step(&mut loop_, target, vbus);
        assert!(
            metrics.peak_volts <= linear_limit + 1.0e-4,
            "|v| {} exceeds linear circle {linear_limit}",
            metrics.peak_volts
        );
        assert!(metrics.peak.is_finite() && metrics.peak >= target - 1.0e-3);
    }
    let m_mag = 1.5 * linear_limit / vbus * 0.999;
    let mut clipped = 0_u32;
    for degree in 0..360 {
        let theta = f32::to_radians(degree as f32);
        for duty in space_vector_pwm(m_mag * theta.cos(), m_mag * theta.sin()) {
            let norm = modulation_to_duty_norm(duty);
            if norm >= hw::D_MAX - 1.0 / f32::from(hw::PWM_ARR)
                || norm <= 1.0 - hw::D_MAX + 1.0 / f32::from(hw::PWM_ARR)
            {
                clipped += 1;
            }
        }
    }
    assert_eq!(clipped, 0, "linear circle must not clip");
}
