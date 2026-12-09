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
    (0..3)
        .map(|i| (actual[i] - expected[i]).abs())
        .fold(0.0, f32::max)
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
fn tls_truth(config: &TwinConfig) -> [f32; 3] {
    correction_truth(config.gains)
}
fn ols_truth(config: &TwinConfig) -> [f32; 3] {
    let [a, b, c] = config
        .normalized_gains()
        .expect("scenario gains must normalize");
    [a as f32, b as f32, c as f32]
}
#[test]
fn e4_nominal_2a_tls_beats_or_matches_ols_and_promotes_via_s_plane() {
    let config = Scenario::NominalRotating.config();
    let truth = tls_truth(&config);
    let trace = generate_trace(Scenario::NominalRotating);
    let summary = replay_trace(&trace);
    let tls_gain = summary
        .tls_gain
        .expect("TLS must publish on a 2 A rotating trace");
    let tls_error = max_abs_gain_error(tls_gain, truth);
    assert!(
        tls_error <= TLS_TOLERANCE,
        "TLS error {tls_error} exceeds 250 ppm"
    );
    assert!(summary.tls_promoted, "S-Plane must authorize a promotion");
    assert!(summary.promotions_authorized > 0);
    assert_eq!(summary.safety_verdict.state, SafetyState::Armed);
    assert!(summary.fast_calib_converged);
    assert!(summary.deadtime_comp_active);
    assert_eq!(summary.bank_generation, Some(summary.promotions_authorized));
    let ols_gain = summary.ols_gain.expect("baseline OLS must freeze a gain");
    let ols_error = max_abs_gain_error(ols_gain, ols_truth(&config));
    assert!(tls_error <= ols_error + 1.0e-4);
    assert_eq!(
        replay_trace(&trace),
        summary,
        "replay must be bit-exact deterministic"
    );
}
#[test]
fn e4_low_snr_0_05a_tls_freezes_no_eiv_bias() {
    let summary = replay_trace(&generate_trace(Scenario::LowSnr));
    assert!(!summary.tls_promoted);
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
            seen += 1;
            assert!(!frame_is_calibratable(*frame));
            let mut tls = TlsGainGate::new();
            assert_eq!(
                tls.step(TlsSampleInput {
                    code: frame.code,
                    window_all_three: false,
                    reconstructed: true,
                    rail_clip: false,
                }),
                TlsGateStatus::InsufficientPe
            );
            assert!(tls.candidate().is_none());
        }
    }
    assert_eq!(seen, RECONSTRUCT_END_TICK - RECONSTRUCT_START_TICK);
    let summary = replay_trace(&trace);
    assert!(summary.reconstruction_blocked);
    assert_eq!(summary.reconstructed_frames, seen);
    assert_eq!(summary.safety_verdict.state, SafetyState::Armed);
    let gain = summary.tls_gain.expect("clean prefix must still converge");
    let error = max_abs_gain_error(gain, tls_truth(&Scenario::ReconstructedMix.config()));
    assert!(error <= TLS_TOLERANCE);
}
#[test]
fn e6_open_phase_trips_s_plane_in_3_ticks_and_blocks_promotion() {
    let summary = replay_trace(&generate_trace(Scenario::OpenPhase));
    assert_eq!(summary.safety_verdict.reason, Some(TripReason::KclRho));
    assert_eq!(summary.trip_tick, Some(OPEN_PHASE_ONSET_TICK + 2));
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
    let mut bad_crc = ActiveCalibration::new(3, [1.0; 3], mid);
    bad_crc.crc ^= 1;
    let injections = [
        ActiveCalibration::new(1, [0.5, 1.25, 1.25], mid),
        ActiveCalibration::new(2, [f32::NAN, 1.5, 1.5], mid),
        bad_crc,
    ];
    for calibration in &injections {
        assert!(supervisor.authorize_promotion(calibration).is_none());
    }
    assert!(bank.snapshot().is_none());
    assert!(replay_trace(&generate_trace(Scenario::NominalRotating)).byzantine_blocked);
}
#[test]
fn e6_slow_solder_drift_tracked_within_rate_and_box() {
    let summary = replay_trace(&generate_trace(Scenario::SlowSolderDrift));
    assert_eq!(summary.safety_verdict.state, SafetyState::Armed);
    assert!(summary.tls_promoted);
    assert!(summary.promotions_authorized > 0);
    let gain = summary
        .tls_gain
        .expect("drift trace must keep a tracked candidate");
    for value in gain {
        assert!((0.92..=1.08).contains(&value));
    }
    let gain_a = 1.01_f64;
    let gain_side = (3.0 - gain_a) * 0.5;
    let final_truth = correction_truth([gain_a, gain_side, gain_side]);
    let error = max_abs_gain_error(gain, final_truth);
    assert!(gain[0] < 0.995 && error <= 5.0e-3);
    let used = max_abs_gain_error(gain, [1.0; 3]);
    assert!(used <= policy::TLS_MAX_CUMULATIVE_DRIFT + 1.0e-3);
}
#[test]
fn bit_exact_raw_trace_roundtrip_12_bytes() {
    let trace = generate_trace(Scenario::NominalRotating);
    let bytes: Vec<u8> = trace.iter().flat_map(encode_raw_trace_frame).collect();
    assert_eq!(bytes.len(), trace.len() * 12);
    let decoded: Vec<_> = bytes
        .chunks_exact(12)
        .map(|chunk| decode_raw_trace_frame(&chunk.try_into().expect("12 B chunk")))
        .collect();
    assert_eq!(decoded, trace);
    assert_eq!(replay_trace(&trace), replay_trace(&decoded));
}
