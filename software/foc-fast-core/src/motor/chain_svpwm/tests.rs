// 上游 oxifoc `foc/svpwm.rs` 测试的本地 API 版本 + 死区补偿测试。

use super::{
    apply_deadtime_comp, get_sector, normalize_volts, normalize_volts_with_inv, space_vector_pwm,
    DeadtimeCompConfig, DeadtimeCompState, Sector,
};
use contracts::joint::protocol_wire::modulation_to_duty_norm;
use contracts::motor::config_hw as hw;
use contracts::motor::protocol_types::{ClampedModulation, PhaseCurrent, MODULATION_MAX_RAW, Q15};

const ONE_BY_SQRT3: f32 = 0.577_350_27;
const ARR: f32 = hw::PWM_ARR as f32;

fn duty_norm(m: ClampedModulation) -> f32 {
    modulation_to_duty_norm(m)
}

fn duty_counts(m: ClampedModulation) -> i32 {
    (duty_norm(m) * ARR) as i32
}

fn modulation_from_duty(duty: f32) -> ClampedModulation {
    ClampedModulation::new_clamped(Q15::from_ratio(2.0 * duty - 1.0))
}

fn phase(a: f32, b: f32, c: f32) -> PhaseCurrent {
    PhaseCurrent {
        a_amps: a,
        b_amps: b,
        c_amps: c,
    }
}

const DT_CFG: DeadtimeCompConfig = DeadtimeCompConfig {
    dt_duty: 0.01,
    i_hyst_amps: 0.1,
};

#[test]
fn zero_voltage_is_midpoint_on_all_phases() {
    let expected = hw::PWM_ARR / 2;
    for m in space_vector_pwm(0.0, 0.0) {
        let duty = duty_counts(m);
        assert!((duty - i32::from(expected)).abs() <= 1, "duty = {duty}");
    }
}

#[test]
fn duties_realize_the_requested_vector() {
    for angle_deg in 0..360 {
        let angle_rad = f32::to_radians(angle_deg as f32);
        for magnitude in [0.05, 0.3, 0.5] {
            let alpha = magnitude * angle_rad.cos();
            let beta = magnitude * angle_rad.sin();
            let [a, b, c] = space_vector_pwm(alpha, beta).map(duty_norm);
            let got_alpha = 1.5 * (2.0 * a - b - c) / 3.0;
            let got_beta = 1.5 * (b - c) * ONE_BY_SQRT3;
            assert!(
                (got_alpha - alpha).abs() < 4.0 / ARR && (got_beta - beta).abs() < 4.0 / ARR,
                "{angle_deg}° m={magnitude}: asked ({alpha}, {beta}), got ({got_alpha}, {got_beta})"
            );
        }
    }
}

#[test]
fn zero_vectors_are_split_evenly() {
    for angle_deg in (0..360).step_by(7) {
        let angle_rad = f32::to_radians(angle_deg as f32);
        let duties = space_vector_pwm(0.6 * angle_rad.cos(), 0.6 * angle_rad.sin());
        let hi = duties.iter().copied().map(duty_counts).max().unwrap_or(0);
        let lo = duties.iter().copied().map(duty_counts).min().unwrap_or(0);
        assert!(
            (hi + lo - i32::from(hw::PWM_ARR)).abs() <= 2,
            "{angle_deg}°: {hi} + {lo} != {}",
            hw::PWM_ARR
        );
    }
}

#[test]
fn sector_detection_matches_the_source_table() {
    let cases = [
        (0.5, 0.1, Sector::S1),
        (0.1, 0.5, Sector::S2),
        (-0.4, 0.4, Sector::S3),
        (-0.5, -0.1, Sector::S4),
        (-0.1, -0.5, Sector::S5),
        (0.4, -0.4, Sector::S6),
    ];
    for (alpha, beta, expected) in cases {
        assert_eq!(get_sector(alpha, beta), expected, "({alpha}, {beta})");
    }
}

#[test]
fn duties_stay_within_the_register_and_dmax_range() {
    let min_duty = (f32::from(hw::PWM_ARR) * (1.0 - hw::D_MAX)) as i32;
    let max_duty = (f32::from(hw::PWM_ARR) * hw::D_MAX) as i32;
    for alpha in [-4.0, -1.0, 0.0, 1.0, 4.0] {
        for beta in [-4.0, -1.0, 0.0, 1.0, 4.0] {
            for m in space_vector_pwm(alpha, beta) {
                let raw = m.get().raw();
                assert!(raw.abs() <= MODULATION_MAX_RAW, "raw = {raw}");
                let duty = duty_counts(m);
                assert!(
                    (min_duty..=max_duty).contains(&duty),
                    "duty = {duty} outside [{min_duty}, {max_duty}]"
                );
            }
        }
    }
}

#[test]
fn duty_norm_and_clamped_modulation_round_trip() {
    let max_duty = (f32::from(hw::PWM_ARR) * hw::D_MAX).round() as i32;
    let min_duty = (f32::from(hw::PWM_ARR) * (1.0 - hw::D_MAX)).round() as i32;
    for duty in [min_duty, 0, 1_000, 2_125, 3_000, max_duty] {
        let expected = duty.clamp(min_duty, max_duty);
        let m = modulation_from_duty(expected as f32 / ARR);
        let back = duty_norm(m) * ARR;
        assert!(
            (back - expected as f32).abs() <= 1.0,
            "duty {duty} clamped {expected} -> {back}"
        );
    }
}

#[test]
fn normalizing_volts_uses_the_source_contract() {
    let Some((alpha, beta)) = normalize_volts(2.0, 3.0, 24.0) else {
        panic!("valid bus must normalize");
    };
    assert!((alpha - 1.5 * 2.0 / 24.0).abs() < 1e-6);
    assert!((beta - 1.5 * 3.0 / 24.0).abs() < 1e-6);
    assert!(normalize_volts(0.0, 0.0, 0.0).is_none());
    assert!(normalize_volts(0.0, 0.0, -24.0).is_none());
    assert!(normalize_volts(0.0, 0.0, f32::NAN).is_none());
    assert!(normalize_volts(f32::NAN, 0.0, 24.0).is_none());
}

#[test]
fn cached_inverse_bus_matches_direct_normalization() {
    let vbus = 24.0f32;
    assert_eq!(
        normalize_volts(3.0, -2.0, vbus),
        normalize_volts_with_inv(3.0, -2.0, 1.0 / vbus)
    );
    assert_eq!(normalize_volts_with_inv(3.0, -2.0, 0.0), None);
    assert_eq!(normalize_volts_with_inv(3.0, -2.0, f32::NAN), None);
}

#[test]
fn from_timing_converts_deadtime_to_duty_fraction() {
    let cfg = DeadtimeCompConfig::from_timing(500e-9, 50e-6, 0.25);
    assert!((cfg.dt_duty - 0.01).abs() < 1e-9, "dt_duty={}", cfg.dt_duty);
    assert_eq!(cfg.i_hyst_amps, 0.25);
}

#[test]
fn compensation_is_strictly_gated_on_calibration() {
    let duty = [
        modulation_from_duty(0.5),
        modulation_from_duty(0.4),
        modulation_from_duty(0.6),
    ];
    let mut state = DeadtimeCompState::default();
    let out = apply_deadtime_comp(duty, phase(1.0, -1.0, 1.0), DT_CFG, &mut state, false);
    assert_eq!(out, duty);
    assert_eq!(state.sign, [0; 3]);
}

#[test]
fn sign_follows_current_with_hysteresis() {
    let duty = [ClampedModulation::ZERO; 3];
    let mut state = DeadtimeCompState::default();
    let _ = apply_deadtime_comp(duty, phase(0.5, -0.5, 0.05), DT_CFG, &mut state, true);
    assert_eq!(state.sign, [1, -1, 0]);
    let _ = apply_deadtime_comp(duty, phase(0.05, -0.05, 0.05), DT_CFG, &mut state, true);
    assert_eq!(state.sign, [1, -1, 0]);
    let _ = apply_deadtime_comp(duty, phase(-0.5, 0.5, -0.5), DT_CFG, &mut state, true);
    assert_eq!(state.sign, [-1, 1, -1]);
}

#[test]
fn duty_shift_matches_sign_times_dt_and_reclamps() {
    let base = [
        modulation_from_duty(0.5),
        modulation_from_duty(0.4),
        modulation_from_duty(0.75),
    ];
    let mut state = DeadtimeCompState::default();
    let out = apply_deadtime_comp(base, phase(1.0, -1.0, 1.0), DT_CFG, &mut state, true);
    assert_eq!(state.sign, [1, -1, 1]);
    let expected = [0.51_f64, 0.39_f64, 0.76_f64];
    let got: [f64; 3] = out.map(|m| f64::from(modulation_to_duty_norm(m)));
    for (g, e) in got.into_iter().zip(expected) {
        assert!((g - e).abs() < 1e-3, "got {g} expected {e}");
    }
    for m in out {
        let raw = m.get().raw();
        assert!(raw.abs() <= MODULATION_MAX_RAW, "raw={raw}");
    }
}

#[test]
fn compensation_reclamps_at_both_dmax_edges() {
    let base = [
        modulation_from_duty(0.21),
        modulation_from_duty(0.795),
        modulation_from_duty(0.5),
    ];
    let mut state = DeadtimeCompState::default();
    let out = apply_deadtime_comp(base, phase(-1.0, 1.0, 0.0), DT_CFG, &mut state, true);
    let got: [f64; 3] = out.map(|m| f64::from(modulation_to_duty_norm(m)));
    let expected = [0.20_f64, 0.80_f64, 0.50_f64];
    for (g, e) in got.into_iter().zip(expected) {
        assert!((g - e).abs() < 1e-3, "got {g} expected {e}");
    }
}

#[test]
fn zero_sign_leaves_modulation_untouched() {
    let base = [
        modulation_from_duty(0.5),
        modulation_from_duty(0.3),
        modulation_from_duty(0.7),
    ];
    let mut state = DeadtimeCompState::default();
    let out = apply_deadtime_comp(base, phase(0.0, 0.0, 0.0), DT_CFG, &mut state, true);
    assert_eq!(out, base);
}
