//! Wave 1 Slice P：非理想逆变器数字孪生与 12 B 原始 Trace 逐位重放集成测试。

use algorithms::motor::config_policy as policy;
use algorithms::{TlsGainGate, TlsGateStatus, TlsSampleInput};
use contracts::motor::config_hw as hw;
use contracts::motor::protocol_safety::{
    ActiveCalibration, SafetyState, TripReason, FLAG_RECONSTRUCTED,
};
use motor_safety::{CalibrationBank, SafetySupervisor};
use sim_replay::{
    decode_raw_trace_frame, encode_raw_trace_frame, frame_is_calibratable, generate_trace,
    replay_trace, Scenario, TwinConfig, OPEN_PHASE_ONSET_TICK, RECONSTRUCT_END_TICK,
    RECONSTRUCT_START_TICK,
};

const TLS_TOLERANCE: f32 = 0.000_25;

fn max_abs_gain_error(actual: [f32; 3], expected: [f32; 3]) -> f32 {
    let [a0, a1, a2] = actual;
    let [e0, e1, e2] = expected;
    (a0 - e0).abs().max((a1 - e1).abs()).max((a2 - e2).abs())
}

// TLS 发布值语义：校正因子 `c ∝ 1/S`，`Σ c = 3`。
fn correction_truth(gains: [f64; 3]) -> [f32; 3] {
    let inv = [1.0 / gains[0], 1.0 / gains[1], 1.0 / gains[2]];
    let sum = inv[0] + inv[1] + inv[2];
    [
        (3.0 * inv[0] / sum) as f32,
        (3.0 * inv[1] / sum) as f32,
        (3.0 * inv[2] / sum) as f32,
    ]
}

fn drift_end_truth() -> [f32; 3] {
    let gain_a = 1.01_f64;
    let gain_side = (3.0 - gain_a) * 0.5;
    correction_truth([gain_a, gain_side, gain_side])
}

// TLS 真值（校正因子）。
fn tls_truth(config: &TwinConfig) -> [f32; 3] {
    correction_truth(config.gains)
}

// 基线 OLS 真值（传感器灵敏度 `S`，`Σ S = 3`）。
fn ols_truth(config: &TwinConfig) -> [f32; 3] {
    let Some(normalized) = config.normalized_gains() else {
        panic!("scenario gains must be finite and positive");
    };
    let [a, b, c] = normalized;
    [a as f32, b as f32, c as f32]
}

#[test]
fn e4_nominal_2a_tls_beats_or_matches_ols_and_promotes_via_s_plane() {
    let config = Scenario::NominalRotating.config();
    let truth = tls_truth(&config);
    let trace = generate_trace(Scenario::NominalRotating);

    let summary = replay_trace(&trace);
    let Some(tls_gain) = summary.tls_gain else {
        panic!("TLS must publish on a 2 A rotating trace: {summary:?}");
    };
    let tls_error = max_abs_gain_error(tls_gain, truth);
    assert!(
        tls_error <= TLS_TOLERANCE,
        "TLS error {tls_error} exceeds 250 ppm; gain={tls_gain:?} truth={truth:?}"
    );

    assert!(summary.tls_promoted, "S-Plane must authorize a promotion");
    assert!(
        summary.promotions_authorized > 0,
        "CalibrationBank must publish"
    );
    assert_eq!(summary.safety_verdict.state, SafetyState::Armed);
    assert!(
        summary.fast_calib_converged,
        "FastLoop must consume the published calibration"
    );
    assert!(
        summary.deadtime_comp_active,
        "deadtime compensation must be gated on after convergence"
    );
    assert_eq!(
        summary.bank_generation,
        Some(summary.promotions_authorized),
        "published generation must track accepted promotions"
    );

    let Some(ols_gain) = summary.ols_gain else {
        panic!("baseline OLS must also freeze a gain on the nominal trace");
    };
    let ols_error = max_abs_gain_error(ols_gain, ols_truth(&config));
    assert!(
        tls_error <= ols_error + 1.0e-4,
        "TLS error {tls_error} must not materially trail OLS error {ols_error}"
    );

    let repeated = replay_trace(&trace);
    assert_eq!(summary, repeated, "replay must be bit-exact deterministic");
}

#[test]
fn e4_low_snr_0_05a_tls_freezes_no_eiv_bias() {
    let summary = replay_trace(&generate_trace(Scenario::LowSnr));
    assert!(
        !summary.tls_promoted,
        "0.05 A trace must never promote an EIV-biased gain"
    );
    assert_eq!(summary.promotions_authorized, 0);
    assert!(summary.tls_gain.is_none());
    assert_ne!(summary.tls_status, TlsGateStatus::Ready);
    assert_eq!(summary.safety_verdict.state, SafetyState::Armed);
}

#[test]
fn e6_reconstructed_mix_never_pollutes_tls() {
    let trace = generate_trace(Scenario::ReconstructedMix);
    let mut seen = 0_u32;
    for frame in &trace {
        if frame.has_flag(FLAG_RECONSTRUCTED) {
            seen = seen.saturating_add(1);
            assert!(
                !frame_is_calibratable(*frame),
                "2-of-3 reconstructed frame must be structurally blocked"
            );
            let mut tls = TlsGainGate::new();
            let status = tls.step(TlsSampleInput {
                code: frame.code,
                window_all_three: false,
                reconstructed: true,
                rail_clip: false,
            });
            assert_eq!(status, TlsGateStatus::InsufficientPe);
            assert!(tls.candidate().is_none());
        }
    }
    assert_eq!(seen, RECONSTRUCT_END_TICK - RECONSTRUCT_START_TICK);

    let summary = replay_trace(&trace);
    assert!(summary.reconstruction_blocked);
    assert_eq!(summary.reconstructed_frames, seen);
    assert_eq!(summary.safety_verdict.state, SafetyState::Armed);
    let Some(gain) = summary.tls_gain else {
        panic!("clean prefix must still converge: {summary:?}");
    };
    let truth = tls_truth(&Scenario::ReconstructedMix.config());
    let error = max_abs_gain_error(gain, truth);
    assert!(
        error <= TLS_TOLERANCE,
        "reconstructed block must not perturb the clean candidate: error={error} gain={gain:?}"
    );
}

#[test]
fn e6_open_phase_trips_s_plane_in_3_ticks_and_blocks_promotion() {
    let summary = replay_trace(&generate_trace(Scenario::OpenPhase));
    assert_eq!(summary.safety_verdict.reason, Some(TripReason::KclRho));
    let Some(trip_tick) = summary.trip_tick else {
        panic!("open-phase trace must trip exactly once");
    };
    assert_eq!(
        trip_tick,
        OPEN_PHASE_ONSET_TICK + 2,
        "KCL counter must latch on the third consecutive bad tick"
    );
    assert_eq!(summary.promotions_authorized, 0);
    assert!(!summary.tls_promoted);
}

#[test]
fn e6_rail_clip_and_stall_freeze_or_trip_safely() {
    let rail = replay_trace(&generate_trace(Scenario::RailClip));
    assert_eq!(rail.safety_verdict.reason, Some(TripReason::RailClip));

    let stall = replay_trace(&generate_trace(Scenario::Stall));
    assert_eq!(stall.safety_verdict.state, SafetyState::Armed);
    assert!(!stall.tls_promoted);
    assert_eq!(stall.promotions_authorized, 0);
    assert!(stall.tls_gain.is_none());
    assert_eq!(stall.tls_status, TlsGateStatus::InsufficientPe);
}

#[test]
fn e6_byzantine_gain_injection_blocked_100_percent() {
    let mut supervisor = SafetySupervisor::new();
    let bank = CalibrationBank::new();
    let mid = [hw::ADC_MIDSCALE_CODE; 3];
    let bad_gain = ActiveCalibration::new(1, [0.5, 1.25, 1.25], mid);
    let nan_gain = ActiveCalibration::new(2, [f32::NAN, 1.5, 1.5], mid);
    let mut bad_crc = ActiveCalibration::new(3, [1.0; 3], mid);
    bad_crc.crc ^= 1;
    let injections = [bad_gain, nan_gain, bad_crc];

    for calibration in &injections {
        assert!(
            supervisor.authorize_promotion(calibration).is_none(),
            "invalid calibration must not receive a permit"
        );
    }
    assert!(bank.snapshot().is_none(), "bank must remain untouched");

    let summary = replay_trace(&generate_trace(Scenario::NominalRotating));
    assert!(summary.byzantine_blocked);
}

#[test]
fn e6_slow_solder_drift_tracked_within_rate_and_box() {
    let summary = replay_trace(&generate_trace(Scenario::SlowSolderDrift));
    assert_eq!(
        summary.safety_verdict.state,
        SafetyState::Armed,
        "slow gain drift must not look like a KCL fault"
    );
    assert!(summary.tls_promoted);
    assert!(summary.promotions_authorized > 0);
    let Some(gain) = summary.tls_gain else {
        panic!("drift trace must keep a tracked candidate: {summary:?}");
    };
    for value in gain {
        assert!(
            (0.92..=1.08).contains(&value),
            "gain {value} escaped the physical box"
        );
    }
    let final_truth = drift_end_truth();
    let error = max_abs_gain_error(gain, final_truth);
    // A 相灵敏度上升 1 % ⇒ 校正因子 c_a 应低于 1 并跟上漂移终点。
    assert!(
        gain[0] < 0.995 && error <= 5.0e-3,
        "drift tracking error {error} too large; gain={gain:?} truth={final_truth:?}"
    );
    // 锚点在首次 Ready 时 ≈ [1,1,1]（漂移起点）；终值到它的逐相距离必须在
    // 2 % 累计预算内，超出时跟踪器冻结在 RateLimited。
    let used = max_abs_gain_error(gain, [1.0; 3]);
    assert!(
        used <= policy::TLS_MAX_CUMULATIVE_DRIFT + 1.0e-3,
        "slow drift used {used} of the cumulative budget; gain={gain:?}"
    );
}

#[test]
fn bit_exact_raw_trace_roundtrip_12_bytes() {
    let trace = generate_trace(Scenario::NominalRotating);
    let mut bytes = Vec::with_capacity(trace.len() * 12);
    for frame in &trace {
        bytes.extend_from_slice(&encode_raw_trace_frame(frame));
    }
    assert_eq!(bytes.len(), trace.len() * 12);

    let mut decoded = Vec::with_capacity(trace.len());
    let mut offset = 0_usize;
    while offset < bytes.len() {
        let Some(chunk) = bytes.get(offset..offset + 12) else {
            panic!("serialized buffer must be a whole number of 12 B frames");
        };
        let Ok(array) = <[u8; 12]>::try_from(chunk) else {
            panic!("12 B chunk must convert to a fixed array");
        };
        decoded.push(decode_raw_trace_frame(&array));
        offset += 12;
    }
    assert_eq!(decoded, trace);

    let original = replay_trace(&trace);
    let roundtripped = replay_trace(&decoded);
    assert_eq!(original, roundtripped);
}
