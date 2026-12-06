//! 闭环物理 SIL 的行为门禁：收敛、消融、包线边界、故障分离与 CSV 往返。

use algorithms::TlsGateStatus;
use sim_replay::{
    classify_operating_regime, frames_from_csv, frames_to_csv, render_sim_params_json,
    replay_trace, run_closed_loop, verify_sim_params_json, ClosedLoopConfig, ClosedLoopReport,
    GainStep, OperatingRegime, SpeedMode, CONVERGENCE_PPM, T_PWM_S,
};

fn run(config: &ClosedLoopConfig) -> ClosedLoopReport {
    match run_closed_loop(config) {
        Ok(report) => report,
        Err(error) => panic!("closed loop failed: {error}"),
    }
}

fn assert_finite(report: &ClosedLoopReport) {
    let finite = report.iq_mean_a.is_finite()
        && report.iq_rms_error_a.is_finite()
        && report.iq_h2_after_a.is_finite()
        && report.final_speed_mech_rpm.is_finite()
        && report.duty_peak.is_finite();
    assert!(finite, "non-finite metric: {report:?}");
}

#[test]
fn nominal_closed_loop_converges_and_suppresses_second_harmonic() {
    let mut enabled = ClosedLoopConfig::nominal();
    enabled.record_frames = false;
    enabled.speed = SpeedMode::FixedMechRpm(120.0);
    enabled.iq_ref_a = 0.7;
    let mut disabled = enabled;
    disabled.enable_tls = false;

    let with_tls = run(&enabled);
    let without_tls = run(&disabled);
    assert_finite(&with_tls);
    assert!(
        with_tls.promotions > 0,
        "TLS never published: {:?}",
        with_tls.status_counts
    );
    assert!(
        with_tls.max_gain_error_ppm <= CONVERGENCE_PPM,
        "gain error {} ppm",
        with_tls.max_gain_error_ppm
    );
    assert!(with_tls.convergence_tick.is_some());
    assert_eq!(with_tls.trip_count, 0);
    assert!(
        with_tls.iq_h2_after_a < 0.35 * without_tls.iq_h2_after_a,
        "2nd harmonic not suppressed: on={} off={}",
        with_tls.iq_h2_after_a,
        without_tls.iq_h2_after_a
    );
    assert!(
        without_tls.iq_h2_after_a > 0.005,
        "open-loop gain mismatch should leave 2nd harmonic: {}",
        without_tls.iq_h2_after_a
    );
    assert!(
        (with_tls.iq_mean_a - enabled.iq_ref_a).abs() < 0.05,
        "i_q mean {}",
        with_tls.iq_mean_a
    );

    let mut starved = enabled;
    starved.speed = SpeedMode::FixedMechRpm(200.0);
    starved.iq_ref_a = 0.9;
    let starved = run(&starved);
    assert_eq!(starved.promotions, 0);
    assert!(
        starved.three_of_three_ticks * 10 < starved.ticks,
        "200 rpm at 0.9 A should starve 3-of-3 windows: {}",
        starved.three_of_three_ticks
    );
    assert_eq!(
        classify_operating_regime(&starved),
        OperatingRegime::R3WindowOrSat
    );
}

#[test]
fn deadtime_and_tls_ablation_do_not_fight() {
    let mut results = Vec::new();
    for deadtime_comp in [false, true] {
        for enable_tls in [false, true] {
            let mut config = ClosedLoopConfig::nominal();
            config.record_frames = false;
            config.speed = SpeedMode::FixedMechRpm(120.0);
            config.iq_ref_a = 0.7;
            config.deadtime_comp = deadtime_comp;
            config.enable_tls = enable_tls;
            config.preloaded_calibration = deadtime_comp && !enable_tls;
            let report = run(&config);
            assert_finite(&report);
            assert_eq!(report.trip_count, 0, "ablation tripped: {report:?}");
            if enable_tls {
                assert!(
                    report.promotions > 0 && report.max_gain_error_ppm <= CONVERGENCE_PPM,
                    "TLS accuracy broke (deadtime_comp={deadtime_comp}): {} ppm",
                    report.max_gain_error_ppm
                );
            }
            results.push(report);
        }
    }
    let dt_off_tls_off = results[0].clone();
    let dt_off_tls_on = results[1].clone();
    let dt_on_tls_off = results[2].clone();
    let dt_on_tls_on = results[3].clone();

    let distortion_off = dt_off_tls_off.iq_h6_after_a
        + dt_off_tls_off.phase_h5_after_a
        + dt_off_tls_off.phase_h7_after_a;
    let distortion_on = dt_on_tls_off.iq_h6_after_a
        + dt_on_tls_off.phase_h5_after_a
        + dt_on_tls_off.phase_h7_after_a;
    assert!(
        distortion_on < 0.75 * distortion_off,
        "deadtime compensation did not reduce distortion: on={distortion_on} off={distortion_off}"
    );
    for report in [&dt_off_tls_on, &dt_on_tls_on] {
        assert!(
            report.iq_h2_after_a < 0.5 * dt_off_tls_off.iq_h2_after_a,
            "TLS must suppress 2nd harmonic under both deadtime modes: {}",
            report.iq_h2_after_a
        );
        assert!(report.max_gain_error_ppm <= CONVERGENCE_PPM);
    }
}

#[test]
fn low_speed_pe_starvation_yields_no_promotion_and_no_trip() {
    let mut config = ClosedLoopConfig::nominal();
    config.record_frames = false;
    config.speed = SpeedMode::FixedMechRpm(30.0);
    let report = run(&config);
    assert_finite(&report);
    assert_eq!(report.promotions, 0, "weak PE must not publish");
    assert_eq!(report.trip_count, 0);
    assert!(
        report.status_count(TlsGateStatus::InsufficientPe) > 0,
        "expected InsufficientPe dominance: {:?}",
        report.status_counts
    );
    assert_eq!(
        classify_operating_regime(&report),
        OperatingRegime::R2WeakPe
    );
}

#[test]
fn high_modulation_starves_windows_without_corrupting_calibration() {
    let mut config = ClosedLoopConfig::nominal();
    config.record_frames = false;
    config.speed = SpeedMode::FixedMechRpm(150.0);
    config.iq_ref_a = 1.6;
    let report = run(&config);
    assert_finite(&report);
    assert!(
        report.saturated_ticks > 0,
        "voltage circle should saturate: duty_peak={}",
        report.duty_peak
    );
    assert!(
        report.three_of_three_ticks < report.ticks,
        "duty above TLS_CAL_D_MAX must cost windows"
    );
    assert!(
        report.two_of_three_ticks + report.invalid_window_ticks > 0,
        "expected 2-of-3 or invalid windows"
    );
    assert_eq!(report.hw_window_violation_ticks, 0);
    assert_eq!(report.trip_count, 0);
    if report.promotions > 0 {
        assert!(
            report.final_gain_error_ppm <= CONVERGENCE_PPM,
            "saturated run published a corrupted gain: {} ppm",
            report.final_gain_error_ppm
        );
    }
    assert_eq!(
        classify_operating_regime(&report),
        OperatingRegime::R3WindowOrSat
    );
}

#[test]
fn sensitivity_step_and_open_channel_are_separated_from_calibration() {
    for delta in [-0.25_f64, -0.095] {
        let mut config = ClosedLoopConfig::nominal();
        config.record_frames = false;
        config.speed = SpeedMode::FixedMechRpm(120.0);
        config.iq_ref_a = 0.7;
        config.ticks = 6_000;
        config.gain_step = Some(GainStep {
            at_tick: 3_000,
            delta: [delta, 0.0, 0.0],
        });
        let report = run(&config);
        assert_finite(&report);
        let frozen = report.last_promotion_tick.is_some_and(|tick| tick < 3_000);
        assert!(
            frozen || report.trip_count > 0,
            "step {delta} was not separated: last={:?} trips={}",
            report.last_promotion_tick,
            report.trip_count
        );
        assert!(
            report.final_gain_error_ppm <= CONVERGENCE_PPM,
            "step {delta} was absorbed: {} ppm",
            report.final_gain_error_ppm
        );
    }

    let mut open = ClosedLoopConfig::nominal();
    open.speed = SpeedMode::FixedMechRpm(120.0);
    open.iq_ref_a = 0.7;
    open.ticks = 6_000;
    open.open_phase_tick = Some(3_000);
    let report = run(&open);
    assert_finite(&report);
    assert!(
        report.trip_count > 0,
        "open channel must trip the supervisor"
    );
    assert!(report.trip_tick.is_some_and(|tick| tick >= 3_000));
    assert!(
        report
            .frames
            .iter()
            .any(|frame| frame.has_flag(contracts::motor::protocol_safety::FLAG_TRIPPED)),
        "trip must be recorded in the trace"
    );
    assert!(
        report.final_gain_error_ppm <= CONVERGENCE_PPM,
        "pre-fault calibration must survive: {} ppm",
        report.final_gain_error_ppm
    );
}

#[test]
fn dynamic_rotor_accelerates_and_converges() {
    let mut config = ClosedLoopConfig::nominal();
    config.record_frames = false;
    config.iq_ref_a = 0.7;
    config.ticks = 20_000;
    config.speed = SpeedMode::Dynamic {
        load_torque_nm: 0.12,
        viscous_b: 0.00342,
        initial_mech_rpm: 90.0,
    };
    let report = run(&config);
    assert_finite(&report);
    assert!(
        report.final_speed_mech_rpm > 105.0,
        "rotor did not accelerate: {} rpm",
        report.final_speed_mech_rpm
    );
    assert!(report.promotions > 0, "{:?}", report.status_counts);
    assert!(report.max_gain_error_ppm <= CONVERGENCE_PPM);
    assert_eq!(report.trip_count, 0);
}

#[test]
fn csv_roundtrip_preserves_frames_and_replay_verdict() {
    let mut config = ClosedLoopConfig::nominal();
    config.speed = SpeedMode::FixedMechRpm(120.0);
    config.iq_ref_a = 0.7;
    config.ticks = 1_500;
    let report = run(&config);
    assert!(!report.frames.is_empty());
    let csv = frames_to_csv(&report.frames);
    let decoded = match frames_from_csv(&csv) {
        Ok(frames) => frames,
        Err(error) => panic!("CSV decode failed: {error}"),
    };
    assert_eq!(decoded, report.frames);
    assert_eq!(
        replay_trace(&decoded),
        replay_trace(&report.frames),
        "replay verdict must match bit-for-bit"
    );

    let bad_columns = "tick,code_a,code_b,code_c,flags\n1,2,3,4\n";
    assert!(frames_from_csv(bad_columns).is_err());
    let out_of_range = "tick,code_a,code_b,code_c,flags\n1,70000,3,4,0\n";
    assert!(frames_from_csv(out_of_range).is_err());
}

#[test]
fn coast_after_trip_decays_current_without_short_circuit() {
    let mut config = ClosedLoopConfig::nominal();
    config.speed = SpeedMode::FixedMechRpm(120.0);
    config.iq_ref_a = 0.7;
    config.ticks = 6_000;
    config.open_phase_tick = Some(3_000);
    let report = run(&config);
    assert_finite(&report);
    assert!(report.trip_count > 0, "open channel must trip");
    assert!(
        report.iq_mean_a.abs() < 0.01,
        "Coast must decay current, not sustain a short-circuit: mean={}",
        report.iq_mean_a
    );
}

fn correction_at(config: &ClosedLoopConfig, tick: u32) -> [f64; 3] {
    let seconds = f64::from(tick.saturating_sub(config.drift_start_tick)) * T_PWM_S;
    let [gain_a, gain_b, gain_c] = config.gains;
    let [drift_a, drift_b, drift_c] = config.drift_per_s;
    let [s_a, s_b, s_c] = [
        gain_a * (1.0 + drift_a * seconds),
        gain_b * (1.0 + drift_b * seconds),
        gain_c * (1.0 + drift_c * seconds),
    ];
    let [inverse_a, inverse_b, inverse_c] = [1.0 / s_a, 1.0 / s_b, 1.0 / s_c];
    let sum = inverse_a + inverse_b + inverse_c;
    [
        3.0 * inverse_a / sum,
        3.0 * inverse_b / sum,
        3.0 * inverse_c / sum,
    ]
}

#[test]
fn benign_thermal_drift_tracks_within_anchor_budget() {
    let mut config = ClosedLoopConfig::nominal();
    config.record_frames = false;
    config.speed = SpeedMode::FixedMechRpm(120.0);
    config.iq_ref_a = 0.7;
    config.drift_start_tick = 3_000;
    config.drift_per_s = [0.002, 0.0, 0.0];
    let report = run(&config);
    assert_finite(&report);
    assert!(report.promotions > 0, "{:?}", report.status_counts);
    assert!(
        report.final_gain_error_ppm <= CONVERGENCE_PPM,
        "benign drift nominal error: {} ppm",
        report.final_gain_error_ppm
    );
    assert!(
        report.final_tracking_error_ppm <= CONVERGENCE_PPM,
        "benign drift not tracked: {} ppm",
        report.final_tracking_error_ppm
    );
    assert!(
        report.last_promotion_tick.is_some_and(|tick| tick > 7_000),
        "TLS must keep tracking during benign drift: {:?}",
        report.last_promotion_tick
    );
    assert_eq!(report.trip_count, 0);
}

#[test]
fn excessive_thermal_drift_freezes_at_anchor_cap() {
    let mut config = ClosedLoopConfig::nominal();
    config.record_frames = false;
    config.speed = SpeedMode::FixedMechRpm(120.0);
    config.iq_ref_a = 0.7;
    config.ticks = 60_000;
    config.drift_start_tick = 3_000;
    config.drift_per_s = [0.015, 0.0, 0.0];
    let report = run(&config);
    assert_finite(&report);
    assert!(report.promotions > 0, "{:?}", report.status_counts);
    assert!(
        report.status_count(TlsGateStatus::RateLimited) > 0,
        "2% anchor budget must freeze tracking: {:?}",
        report.status_counts
    );
    let Some(final_gain) = report.final_gain else {
        panic!("expected at least one published calibration");
    };
    let Some(anchor_tick) = report.convergence_tick else {
        panic!("expected a clean pre-drift convergence");
    };
    let anchor = correction_at(&config, anchor_tick);
    for (published, expected) in final_gain.iter().zip(anchor.iter()) {
        assert!(
            (f64::from(*published) - expected).abs() <= 0.022,
            "tracked gain escaped the 2% anchor cap: {published} vs {expected}"
        );
    }
    assert!(
        report.final_tracking_error_ppm > 3_000.0,
        "frozen gain should lag the fast drift: {} ppm",
        report.final_tracking_error_ppm
    );
    assert_eq!(report.trip_count, 0);
}

#[test]
fn parameter_json_matches_compiled_constants() {
    let json = render_sim_params_json();
    assert_eq!(verify_sim_params_json(&json), Ok(()));
}
