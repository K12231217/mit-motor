//! `FastLoop` 标定/角度超前单测 + 全链路 `f64` 真值 100,000 组差分性质测试。

use core::f32::consts::FRAC_PI_2;

use contracts::joint::protocol_wire::modulation_to_duty_norm;
use contracts::motor::config_hw as hw;
use contracts::motor::protocol_safety::ActiveCalibration;
use contracts::motor::protocol_types::{DqTarget, PhaseCurrent};

use super::{FastInput, FastLoop, FastOutput};
use crate::motor::chain_current::{CurrentLoop, MotorParams};
use crate::motor::chain_foc::{clarke, inverse_park_with, park_with, sin_cos, Dq, SinCos};
use crate::motor::chain_mit::{mit_impedance, MitCommand, MitFeedback, MitLimits};
use crate::motor::chain_sampling::{classify_windows, reconstruct_ctl, SampleClass};
use crate::motor::chain_sense::{currents, SenseParams};
use crate::motor::chain_svpwm::{
    apply_deadtime_comp, normalize_volts_with_inv, space_vector_pwm, DeadtimeCompConfig,
    DeadtimeCompState,
};
use crate::motor::service_math::clamp_symmetric;

/// 输出角超前补偿：逆 Park 使用 `theta_e + omega_e·delay_s`。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct AngleLeadConfig {
    enabled: bool,
    delay_s: f32,
}

impl AngleLeadConfig {
    const DISABLED: Self = Self {
        enabled: false,
        delay_s: 0.0,
    };
}

fn calibration_converged(cal: &ActiveCalibration) -> bool {
    cal.generation > 0 && cal.is_valid()
}

const MOTOR: MotorParams = MotorParams {
    r_ohm: 0.1,
    ld_h: 1e-4,
    lq_h: 1e-4,
    flux_wb: 0.01,
};

const ORACLE_MOTOR: MotorParams = MotorParams {
    r_ohm: 0.45,
    ld_h: 2.2e-4,
    lq_h: 2.5e-4,
    flux_wb: 0.012,
};

const BW: f32 = 1_000.0;
const DT: f32 = 50e-6;
const CASES: usize = 100_000;

const CFG: DeadtimeCompConfig = DeadtimeCompConfig {
    dt_duty: 0.01,
    i_hyst_amps: 0.01,
};

const LEAD_50US: AngleLeadConfig = AngleLeadConfig {
    enabled: true,
    delay_s: 50e-6,
};

fn fast_loop() -> FastLoop {
    let Some(loop_) = FastLoop::new(SenseParams::nominal(), MOTOR, BW) else {
        panic!("valid motor params rejected");
    };
    loop_
}

fn input(theta_e_rad: f32, omega_e_rad_s: f32) -> FastInput {
    FastInput {
        code: [2_600, 1_500, 2_000],
        theta_e_rad,
        omega_e_rad_s,
        target: DqTarget {
            d_amps: 0.0,
            q_amps: 1.0,
        },
        vbus_v: 24.0,
        inv_vbus: 1.0 / 24.0,
        dt_s: DT,
    }
}

fn step_bits(loop_: &mut FastLoop, input: FastInput, frame: SinCos) -> FastOutput {
    let Some(out) = loop_.step_with_frame(input, frame) else {
        panic!("finite input rejected by fast loop");
    };
    out
}

fn step_bits_with_lead(
    loop_: &mut FastLoop,
    input: FastInput,
    frame: SinCos,
    cfg: AngleLeadConfig,
) -> FastOutput {
    let Some(out) = step_with_angle_lead(loop_, input, frame, cfg) else {
        panic!("finite input rejected by fast loop");
    };
    out
}

fn lead_rotation(v_d_v: f32, v_q_v: f32, delta: f32) -> (f32, f32) {
    let d2 = delta * delta;
    let sin_delta = delta * (1.0 + d2 * (-1.0 / 6.0 + d2 * (1.0 / 120.0 - d2 / 5040.0)));
    let cos_delta = 1.0 + d2 * (-0.5 + d2 * (1.0 / 24.0 - d2 / 720.0));
    (
        v_d_v * cos_delta - v_q_v * sin_delta,
        v_d_v * sin_delta + v_q_v * cos_delta,
    )
}

fn step_with_angle_lead(
    fast: &mut FastLoop,
    input: FastInput,
    frame: SinCos,
    cfg: AngleLeadConfig,
) -> Option<FastOutput> {
    let mut output = fast.step_with_frame(input, frame)?;
    let delay_s = cfg.delay_s;
    if !(cfg.enabled && delay_s.is_finite() && delay_s > 0.0 && input.omega_e_rad_s.is_finite()) {
        return Some(output);
    }
    let delta = clamp_symmetric(input.omega_e_rad_s * delay_s, FRAC_PI_2);
    let (vd_rot, vq_rot) = lead_rotation(output.v_dq.d_v, output.v_dq.q_v, delta);
    let v_ab = inverse_park_with(frame, vd_rot, vq_rot);
    let Some((m_alpha, m_beta)) =
        normalize_volts_with_inv(v_ab.alpha_v, v_ab.beta_v, input.inv_vbus)
    else {
        fast.reset();
        return None;
    };
    output.duty = space_vector_pwm(m_alpha, m_beta);
    Some(output)
}

fn step_with_deadtime(
    fast: &mut FastLoop,
    input: FastInput,
    lead: AngleLeadConfig,
    dt_cfg: DeadtimeCompConfig,
    deadtime: &mut DeadtimeCompState,
    calib_converged: bool,
) -> Option<FastOutput> {
    let (sin, cos) = sin_cos(input.theta_e_rad);
    let mut output = step_with_angle_lead(fast, input, SinCos { sin, cos }, lead)?;
    let phase_i = currents(&fast.sense(), input.code);
    output.duty = apply_deadtime_comp(output.duty, phase_i, dt_cfg, deadtime, calib_converged);
    Some(output)
}

fn assert_same_bits(left: &FastOutput, right: &FastOutput) {
    for (l, r) in left.duty.iter().zip(right.duty.iter()) {
        assert_eq!(l.get().raw(), r.get().raw());
    }
    assert_eq!(left.i_dq.d_amps.to_bits(), right.i_dq.d_amps.to_bits());
    assert_eq!(left.i_dq.q_amps.to_bits(), right.i_dq.q_amps.to_bits());
    assert_eq!(left.v_dq.d_v.to_bits(), right.v_dq.d_v.to_bits());
    assert_eq!(left.v_dq.q_v.to_bits(), right.v_dq.q_v.to_bits());
}

fn assert_finite(out: &FastOutput) {
    assert!(out.i_dq.d_amps.is_finite() && out.i_dq.q_amps.is_finite());
    assert!(out.v_dq.d_v.is_finite() && out.v_dq.q_v.is_finite());
}

fn duty_differs(left: &FastOutput, right: &FastOutput) -> bool {
    left.duty
        .iter()
        .zip(right.duty.iter())
        .any(|(l, r)| l.get().raw() != r.get().raw())
}

fn clamped_delta(omega_e_rad_s: f32, delay_s: f32) -> f32 {
    (omega_e_rad_s * delay_s).clamp(-FRAC_PI_2, FRAC_PI_2)
}

fn oracle_rotate(d_v: f32, q_v: f32, delta: f32) -> (f64, f64) {
    let (sin, cos) = (f64::from(delta).sin(), f64::from(delta).cos());
    (
        cos * f64::from(d_v) - sin * f64::from(q_v),
        sin * f64::from(d_v) + cos * f64::from(q_v),
    )
}

/// `SplitMix64`：确定性、零依赖。
struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Self {
        Self(seed)
    }
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }
    fn unit(&mut self) -> f32 {
        ((self.next_u64() >> 40) as f32) / 16_777_216.0
    }
    fn range(&mut self, lo: f32, hi: f32) -> f32 {
        lo + (hi - lo) * self.unit()
    }
    fn range_f64(&mut self, lo: f64, hi: f64) -> f64 {
        let u = ((self.next_u64() >> 11) as f64) * (1.0 / ((1u64 << 53) as f64));
        lo + u * (hi - lo)
    }
}

#[test]
fn fresh_loop_keeps_nominal_sense() {
    let loop_ = fast_loop();
    assert_eq!(loop_.sense(), SenseParams::nominal());
}

#[test]
fn set_calibration_updates_sense_from_snapshot() {
    let mut loop_ = fast_loop();
    let generation_zero = ActiveCalibration::new(0, [1.0, 1.0, 1.0], [2_048.0; 3]);
    loop_.set_calibration(&generation_zero);
    assert_eq!(loop_.sense(), SenseParams::nominal());
    let published = ActiveCalibration::new(7, [1.02, 0.99, 0.99], [2_050.0, 2_046.0, 2_048.0]);
    loop_.set_calibration(&published);
    let sense = loop_.sense();
    assert_eq!(sense.offset_code, published.offset_lsb);
    assert_eq!(sense.gain, published.gain);
    let mut tampered = ActiveCalibration::new(9, [1.03, 0.98, 0.99], [2_051.0, 2_045.0, 2_047.0]);
    tampered.crc ^= 1;
    loop_.set_calibration(&tampered);
    let sense = loop_.sense();
    assert_eq!(sense.offset_code, tampered.offset_lsb);
    assert_eq!(sense.gain, tampered.gain);
}

#[test]
fn deadtime_gate_holds_until_calibration_converges() {
    let mut plain = fast_loop();
    let mut compensated = fast_loop();
    let mut dt_state = DeadtimeCompState::default();
    let baseline = plain.step(input(0.3, 1.0));
    let gated = step_with_deadtime(
        &mut compensated,
        input(0.3, 1.0),
        AngleLeadConfig::DISABLED,
        CFG,
        &mut dt_state,
        false,
    );
    assert_eq!(baseline, gated);

    let generation_zero = ActiveCalibration::new(0, [1.0; 3], [2_048.0; 3]);
    assert!(!calibration_converged(&generation_zero));
    compensated.set_calibration(&generation_zero);
    let gated_zero = step_with_deadtime(
        &mut compensated,
        input(0.3, 1.0),
        AngleLeadConfig::DISABLED,
        CFG,
        &mut dt_state,
        calibration_converged(&generation_zero),
    );
    let plain_zero = plain.step(input(0.3, 1.0));
    assert_eq!(plain_zero, gated_zero);

    let valid = ActiveCalibration::new(1, [1.0; 3], [2_048.0; 3]);
    assert!(calibration_converged(&valid));
    compensated.set_calibration(&valid);
    let compensated_out = step_with_deadtime(
        &mut compensated,
        input(0.3, 1.0),
        AngleLeadConfig::DISABLED,
        CFG,
        &mut dt_state,
        calibration_converged(&valid),
    );
    let plain_out = plain.step(input(0.3, 1.0));
    assert_ne!(compensated_out, plain_out);

    let mut tampered = valid;
    tampered.crc ^= 1;
    assert!(!calibration_converged(&tampered));
    compensated.set_calibration(&tampered);
    let gated_tampered = step_with_deadtime(
        &mut compensated,
        input(0.3, 1.0),
        AngleLeadConfig::DISABLED,
        CFG,
        &mut dt_state,
        calibration_converged(&tampered),
    );
    let plain_tampered = plain.step(input(0.3, 1.0));
    assert_eq!(plain_tampered, gated_tampered);
}

#[test]
fn step_with_frame_is_bit_exact_with_step() {
    let thetas = [0.0f32, 0.3, -0.7, 1.9, 6.0, 12.5, -31.0];
    for &theta in &thetas {
        let mut plain = fast_loop();
        let mut framed = fast_loop();
        for tick in 0u16..8 {
            let code = [
                2_048u16.wrapping_add(tick.wrapping_mul(37)),
                2_048u16.wrapping_sub(tick.wrapping_mul(53)),
                2_048u16.wrapping_add(tick.wrapping_mul(11)),
            ];
            let mut input = input(theta, 1.0);
            input.code = code;
            let (sin, cos) = sin_cos(theta);
            let (Some(by_step), Some(by_frame)) = (
                plain.step(input),
                framed.step_with_frame(input, SinCos { sin, cos }),
            ) else {
                panic!("step / step_with_frame returned different Some-ness");
            };
            assert_same_bits(&by_step, &by_frame);
        }
    }
}

#[test]
fn default_is_disabled_and_reuses_the_measured_frame() {
    let bogus = SinCos {
        sin: 0.37,
        cos: -0.91,
    };
    let input = input(0.3, 2_500.0);
    let mut default_loop = fast_loop();
    assert_eq!(AngleLeadConfig::default(), AngleLeadConfig::DISABLED);
    let mut explicit_off = fast_loop();
    let mut zero_delay = fast_loop();
    let mut negative_delay = fast_loop();
    let base = step_bits(&mut default_loop, input, bogus);
    let off_out = step_bits_with_lead(
        &mut explicit_off,
        input,
        bogus,
        AngleLeadConfig {
            enabled: false,
            delay_s: 50e-6,
        },
    );
    let zero_out = step_bits_with_lead(
        &mut zero_delay,
        input,
        bogus,
        AngleLeadConfig {
            enabled: true,
            delay_s: 0.0,
        },
    );
    let negative_out = step_bits_with_lead(
        &mut negative_delay,
        input,
        bogus,
        AngleLeadConfig {
            enabled: true,
            delay_s: -50e-6,
        },
    );
    assert_same_bits(&base, &off_out);
    assert_same_bits(&base, &zero_out);
    assert_same_bits(&base, &negative_out);
    let mut lead = fast_loop();
    let lead_out = step_bits_with_lead(&mut lead, input, bogus, LEAD_50US);
    assert!(duty_differs(&base, &lead_out));
    assert_finite(&lead_out);
}

#[test]
fn oracle_f64_rotation_matches_polynomial_and_end_to_end() {
    const GRID: [f32; 9] = [-FRAC_PI_2, -1.2, -0.8, -0.5, 0.0, 0.5, 0.8, 1.2, FRAC_PI_2];
    const DELAYS: [f32; 3] = [25e-6, 50e-6, 100e-6];
    const RANDOM_CASES: usize = 1_000;
    let mut rng = Rng::new(0xA16E_1EAD_2026_1208);
    let mut checked = 0usize;
    let mut max_err = 0.0_f64;
    let mut check = |delta: f32, d_v: f32, q_v: f32| {
        let (alpha_v, beta_v) = lead_rotation(d_v, q_v, delta);
        let (alpha_ref, beta_ref) = oracle_rotate(d_v, q_v, delta);
        let tolerance = 1.1e-3 * (f64::from(d_v.abs()) + f64::from(q_v.abs())) + 1e-6;
        let err = (f64::from(alpha_v) - alpha_ref)
            .abs()
            .max((f64::from(beta_v) - beta_ref).abs());
        assert!(
            err <= tolerance,
            "delta={delta} d={d_v} q={q_v} err={err} tol={tolerance}"
        );
        max_err = max_err.max(err);
        checked += 1;
    };
    for &delta in &GRID {
        for &(d_v, q_v) in &[(12.5f32, -7.75), (20.0, 20.0), (-20.0, 20.0), (0.0, -5.0)] {
            check(delta, d_v, q_v);
        }
    }
    for _ in 0..RANDOM_CASES {
        let delta = rng.range(-FRAC_PI_2, FRAC_PI_2);
        let d_v = rng.range(-20.0, 20.0);
        let q_v = rng.range(-20.0, 20.0);
        check(delta, d_v, q_v);
    }
    assert!(checked >= 1_000, "checked={checked}");
    assert!(max_err <= 1.1e-3 * 40.0 + 1e-6, "max_err={max_err}");
    for &delay_s in &DELAYS {
        let (sin, cos) = sin_cos(0.3);
        let frame = SinCos { sin, cos };
        let input = input(0.3, 2_000.0);
        let mut off_loop = fast_loop();
        let off_out = step_bits(&mut off_loop, input, frame);
        let mut on_loop = fast_loop();
        let on_out = step_bits_with_lead(
            &mut on_loop,
            input,
            frame,
            AngleLeadConfig {
                enabled: true,
                delay_s,
            },
        );
        assert_eq!(off_out.i_dq.d_amps.to_bits(), on_out.i_dq.d_amps.to_bits());
        assert_eq!(off_out.i_dq.q_amps.to_bits(), on_out.i_dq.q_amps.to_bits());
        assert_eq!(off_out.v_dq.d_v.to_bits(), on_out.v_dq.d_v.to_bits());
        assert_eq!(off_out.v_dq.q_v.to_bits(), on_out.v_dq.q_v.to_bits());
        assert!(duty_differs(&off_out, &on_out));
        let delta = clamped_delta(input.omega_e_rad_s, delay_s);
        let (vd_ref, vq_ref) = oracle_rotate(off_out.v_dq.d_v, off_out.v_dq.q_v, delta);
        let v_ab = inverse_park_with(frame, vd_ref as f32, vq_ref as f32);
        let Some((m_alpha, m_beta)) =
            normalize_volts_with_inv(v_ab.alpha_v, v_ab.beta_v, input.inv_vbus)
        else {
            panic!("finite rotation rejected by normalize");
        };
        let expected = space_vector_pwm(m_alpha, m_beta);
        for (got, want) in on_out.duty.iter().zip(expected.iter()) {
            let diff = i32::from(got.get().raw()) - i32::from(want.get().raw());
            assert!(diff.abs() <= 2, "delay={delay_s} raw diff={diff}");
        }
    }
}

#[test]
fn adversarial_delay_and_omega_stay_finite_and_clamp_at_quarter_pi() {
    let theta = 0.7f32;
    let (sin, cos) = sin_cos(theta);
    let frame = SinCos { sin, cos };
    for &delay_s in &[f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -50e-6, 0.0] {
        let mut compensated = fast_loop();
        let out = step_bits_with_lead(
            &mut compensated,
            input(theta, 1_234.0),
            frame,
            AngleLeadConfig {
                enabled: true,
                delay_s,
            },
        );
        assert_finite(&out);
        let mut baseline = fast_loop();
        let plain = step_bits(&mut baseline, input(theta, 1_234.0), frame);
        assert_same_bits(&plain, &out);
    }
    let mut compensated = fast_loop();
    for &omega in &[f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        let out = step_bits_with_lead(&mut compensated, input(theta, omega), frame, LEAD_50US);
        assert_finite(&out);
        let mut baseline = fast_loop();
        let plain = step_bits(&mut baseline, input(theta, omega), frame);
        assert_same_bits(&plain, &out);
    }
    for &omega in &[1e8f32, -1e8] {
        let out = step_bits_with_lead(&mut compensated, input(theta, omega), frame, LEAD_50US);
        assert_finite(&out);
    }
    for &(omega, delta) in &[(1e8f32, FRAC_PI_2), (-1e8f32, -FRAC_PI_2)] {
        assert_eq!(clamped_delta(omega, 50e-6), delta);
        let (alpha_v, beta_v) = lead_rotation(12.5, -7.75, delta);
        let (alpha_ref, beta_ref) = oracle_rotate(12.5, -7.75, delta);
        assert!((f64::from(alpha_v) - alpha_ref).abs() <= 1.1e-3 * 20.25 + 1e-6);
        assert!((f64::from(beta_v) - beta_ref).abs() <= 1.1e-3 * 20.25 + 1e-6);
    }
}

#[test]
fn theta_e_is_decoupled_from_angle_lead() {
    let (sin, cos) = sin_cos(0.9);
    let frame = SinCos { sin, cos };
    let reference = input(0.9, 2_000.0);
    let mut base_loop = fast_loop();
    let base_out = step_bits_with_lead(&mut base_loop, reference, frame, LEAD_50US);
    assert_finite(&base_out);
    for &theta in &[f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 1e8, 2e10, -2e10] {
        let mut loop_ = fast_loop();
        let out = step_bits_with_lead(
            &mut loop_,
            input(theta, reference.omega_e_rad_s),
            frame,
            LEAD_50US,
        );
        assert_finite(&out);
        assert_same_bits(&base_out, &out);
    }
}

#[test]
fn normalize_failure_resets_pi_integrators() {
    let (sin, cos) = sin_cos(0.4);
    let frame = SinCos { sin, cos };
    let valid = input(0.4, 1_500.0);
    let mut after_failure = fast_loop();
    for _ in 0..5 {
        step_bits_with_lead(&mut after_failure, valid, frame, LEAD_50US);
    }
    let mut bad = valid;
    bad.inv_vbus = f32::NAN;
    assert!(step_with_angle_lead(&mut after_failure, bad, frame, LEAD_50US).is_none());
    let resumed = step_bits_with_lead(&mut after_failure, valid, frame, LEAD_50US);
    let mut fresh = fast_loop();
    let expected = step_bits_with_lead(&mut fresh, valid, frame, LEAD_50US);
    assert_same_bits(&expected, &resumed);
}

#[test]
fn step_with_deadtime_inherits_angle_lead() {
    let input = input(1.1, -2_400.0);
    let mut inherited = fast_loop();
    let mut direct = fast_loop();
    let mut dt_state = DeadtimeCompState::default();
    let Some(via_deadtime) =
        step_with_deadtime(&mut inherited, input, LEAD_50US, CFG, &mut dt_state, false)
    else {
        panic!("finite input rejected by fast loop");
    };
    let (sin, cos) = sin_cos(input.theta_e_rad);
    let via_step = step_bits_with_lead(&mut direct, input, SinCos { sin, cos }, LEAD_50US);
    assert_same_bits(&via_deadtime, &via_step);
    let mut baseline = fast_loop();
    let Some(uncompensated) = step_with_deadtime(
        &mut baseline,
        input,
        AngleLeadConfig::DISABLED,
        CFG,
        &mut DeadtimeCompState::default(),
        false,
    ) else {
        panic!("finite input rejected by fast loop");
    };
    assert!(duty_differs(&uncompensated, &via_deadtime));
}

#[test]
fn oracle_f64_clarke_park_inverse_park_100k() {
    let mut rng = Rng::new(0xF0C0_2026_1201_0001);
    let inv_sqrt3_64 = 1.0_f64 / 3.0_f64.sqrt();
    let mut max_sin_err = 0.0_f64;
    let mut max_cos_err = 0.0_f64;
    let mut max_alpha_err = 0.0_f64;
    let mut max_beta_err = 0.0_f64;
    let mut max_park_err = 0.0_f64;
    for _ in 0..CASES {
        let ia = rng.range_f64(-50.0, 50.0) as f32;
        let ib = rng.range_f64(-50.0, 50.0) as f32;
        let ic = -(ia + ib);
        let theta = rng.range_f64(
            -100.0 * core::f64::consts::PI,
            100.0 * core::f64::consts::PI,
        ) as f32;
        let (s32, c32) = sin_cos(theta);
        let (s64, c64) = f64::from(theta).sin_cos();
        let sin_err = (f64::from(s32) - s64).abs();
        let cos_err = (f64::from(c32) - c64).abs();
        max_sin_err = max_sin_err.max(sin_err);
        max_cos_err = max_cos_err.max(cos_err);
        let ab = clarke(PhaseCurrent {
            a_amps: ia,
            b_amps: ib,
            c_amps: ic,
        });
        let alpha64 = (2.0 * f64::from(ia) - f64::from(ib) - f64::from(ic)) / 3.0;
        let beta64 = inv_sqrt3_64 * (f64::from(ib) - f64::from(ic));
        max_alpha_err = max_alpha_err.max((f64::from(ab.alpha_amps) - alpha64).abs());
        max_beta_err = max_beta_err.max((f64::from(ab.beta_amps) - beta64).abs());
        let frame = SinCos { sin: s32, cos: c32 };
        let dq = park_with(frame, ab);
        let d64 = f64::from(c32) * alpha64 + f64::from(s32) * beta64;
        let q64 = f64::from(c32) * beta64 - f64::from(s32) * alpha64;
        let park_err = (f64::from(dq.d_amps) - d64)
            .abs()
            .max((f64::from(dq.q_amps) - q64).abs());
        max_park_err = max_park_err.max(park_err);
        let back = inverse_park_with(frame, dq.d_amps, dq.q_amps);
        let norm2 = f64::from(s32) * f64::from(s32) + f64::from(c32) * f64::from(c32);
        let rt_alpha_err = (f64::from(back.alpha_v) - alpha64 * norm2).abs();
        let rt_beta_err = (f64::from(back.beta_v) - beta64 * norm2).abs();
        assert!(rt_alpha_err < 1e-3, "rt_alpha_err={rt_alpha_err}");
        assert!(rt_beta_err < 1e-3, "rt_beta_err={rt_beta_err}");
    }
    assert!(max_sin_err <= 2.1e-3, "max_sin_err={max_sin_err}");
    assert!(max_cos_err <= 2.1e-3, "max_cos_err={max_cos_err}");
    assert!(max_alpha_err <= 1e-4, "max_alpha_err={max_alpha_err}");
    assert!(max_beta_err <= 1e-4, "max_beta_err={max_beta_err}");
    assert!(max_park_err <= 1e-3, "max_park_err={max_park_err}");
}

#[test]
fn oracle_f64_svpwm_100k_and_boundaries() {
    let mut rng = Rng::new(0xF0C0_2026_1201_0002);
    let sqrt3_64 = 3.0_f64.sqrt();
    let d_max_64 = f64::from(hw::D_MAX);
    let mut max_linear_err = 0.0_f64;
    for i in 0..CASES {
        let vbus = rng.range_f64(8.0, 48.0) as f32;
        let inv_vbus = 1.0 / vbus;
        let (v_alpha, v_beta) = if i < CASES / 10 {
            let sector = (i % 6) as f64;
            let jitter = rng.range_f64(-1e-5, 1e-5);
            let angle = sector * (core::f64::consts::FRAC_PI_3) + jitter;
            let mag = rng.range_f64(0.0, f64::from(vbus) * 0.55);
            ((mag * angle.cos()) as f32, (mag * angle.sin()) as f32)
        } else {
            let mag = rng.range_f64(0.0, f64::from(vbus) * 1.5);
            let angle = rng.range_f64(-core::f64::consts::PI, core::f64::consts::PI);
            ((mag * angle.cos()) as f32, (mag * angle.sin()) as f32)
        };
        let Some((m_a, m_b)) = normalize_volts_with_inv(v_alpha, v_beta, inv_vbus) else {
            panic!("finite positive vbus rejected at case {i}");
        };
        let [d0, d1, d2] = space_vector_pwm(m_a, m_b).map(|cm| {
            let ratio = f64::from(modulation_to_duty_norm(cm));
            assert!(ratio.is_finite(), "non-finite duty at case {i}");
            assert!(
                ratio >= 1.0 - d_max_64 && ratio <= d_max_64,
                "duty out of [1 - D_MAX, D_MAX]: ratio={ratio} d_max={d_max_64}"
            );
            ratio
        });
        let m_mag = f64::from(m_a).hypot(f64::from(m_b));
        if m_mag <= 0.50 {
            let ma_got = 1.5 * (2.0 * d0 - d1 - d2) / 3.0;
            let mb_got = 1.5 * (d1 - d2) / sqrt3_64;
            let err = (ma_got - f64::from(m_a))
                .abs()
                .max((mb_got - f64::from(m_b)).abs());
            max_linear_err = max_linear_err.max(err);
        }
    }
    // 量化误差上界：ARR=4250（~2.4e-4）+ Q15（~3e-5）。
    assert!(max_linear_err <= 2.5e-3, "max_linear_err={max_linear_err}");
    for &(a, b, inv_v) in &[
        (f32::NAN, 0.0, 1.0 / 24.0),
        (0.0, f32::NAN, 1.0 / 24.0),
        (f32::INFINITY, 0.0, 1.0 / 24.0),
        (0.0, f32::NEG_INFINITY, 1.0 / 24.0),
        (1.0, 1.0, 0.0),
        (1.0, 1.0, -0.05),
        (1.0, 1.0, f32::NAN),
        (1.0, 1.0, f32::INFINITY),
    ] {
        assert!(normalize_volts_with_inv(a, b, inv_v).is_none());
    }
}

/// `CurrentLoop` 单拍 `f64` 真值：返回 `(vd_ref, vq_ref, max_v)`。
fn oracle_current_loop(
    i_d: f32,
    i_q: f32,
    t_d: f32,
    t_q: f32,
    omega: f32,
    vbus: f32,
) -> (f64, f64, f64) {
    let inv_sqrt3_64 = 1.0_f64 / 3.0_f64.sqrt();
    let max_v_per_vbus_64 = (2.0 * f64::from(hw::D_MAX) - 1.0) * inv_sqrt3_64;
    let ed = f64::from(t_d) - f64::from(i_d);
    let eq = f64::from(t_q) - f64::from(i_q);
    let ki = f64::from(ORACLE_MOTOR.r_ohm) * f64::from(BW);
    let pi_d = f64::from(ORACLE_MOTOR.ld_h) * f64::from(BW) * ed + ki * ed * f64::from(DT);
    let pi_q = f64::from(ORACLE_MOTOR.lq_h) * f64::from(BW) * eq + ki * eq * f64::from(DT);
    let vd_raw = pi_d - f64::from(i_q) * f64::from(omega) * f64::from(ORACLE_MOTOR.lq_h);
    let vq_raw = pi_q
        + f64::from(i_d) * f64::from(omega) * f64::from(ORACLE_MOTOR.ld_h)
        + f64::from(omega) * f64::from(ORACLE_MOTOR.flux_wb);
    let max_v = max_v_per_vbus_64 * f64::from(vbus);
    let vd_ref = vd_raw.clamp(-max_v, max_v);
    let rem = (max_v * max_v - vd_ref * vd_ref).max(0.0).sqrt();
    (vd_ref, vq_raw.clamp(-rem, rem), max_v)
}

#[test]
fn oracle_f64_current_loop_and_fast_loop_100k() {
    let mut rng = Rng::new(0xF0C0_2026_1201_0003);
    let mut max_v_err = 0.0_f64;
    for _ in 0..CASES {
        let Some(mut loop_dut) = CurrentLoop::new(ORACLE_MOTOR, BW) else {
            panic!("valid motor rejected");
        };
        let i_d = rng.range_f64(-20.0, 20.0) as f32;
        let i_q = rng.range_f64(-20.0, 20.0) as f32;
        let t_d = rng.range_f64(-20.0, 20.0) as f32;
        let t_q = rng.range_f64(-20.0, 20.0) as f32;
        let omega = rng.range_f64(-1500.0, 1500.0) as f32;
        let vbus = rng.range_f64(10.0, 48.0) as f32;
        let out = loop_dut.current_loop(
            Dq {
                d_amps: i_d,
                q_amps: i_q,
            },
            DqTarget {
                d_amps: t_d,
                q_amps: t_q,
            },
            omega,
            vbus,
            DT,
        );
        let (vd_ref, vq_ref, max_v) = oracle_current_loop(i_d, i_q, t_d, t_q, omega, vbus);
        max_v_err = max_v_err.max(
            (f64::from(out.d_v) - vd_ref)
                .abs()
                .max((f64::from(out.q_v) - vq_ref).abs()),
        );
        let mag = f64::from(out.d_v).hypot(f64::from(out.q_v));
        assert!(
            mag <= max_v + 1e-3,
            "voltage circle violated: {mag} > {max_v}"
        );
    }
    assert!(max_v_err <= 1e-3, "max_v_err={max_v_err}");
    let Some(mut fast) = FastLoop::new(SenseParams::nominal(), ORACLE_MOTOR, BW) else {
        panic!("valid fast loop rejected");
    };
    let ok = fast.step(FastInput {
        code: [2048, 2048, 2048],
        theta_e_rad: 0.5,
        omega_e_rad_s: 0.0,
        target: DqTarget {
            d_amps: 0.0,
            q_amps: 1.0,
        },
        vbus_v: 24.0,
        inv_vbus: 1.0 / 24.0,
        dt_s: DT,
    });
    assert!(ok.is_some());
    let bad = fast.step(FastInput {
        code: [2048, 2048, 2048],
        theta_e_rad: 0.5,
        omega_e_rad_s: 0.0,
        target: DqTarget {
            d_amps: 0.0,
            q_amps: 1.0,
        },
        vbus_v: 24.0,
        inv_vbus: 0.0,
        dt_s: DT,
    });
    assert!(bad.is_none());
}

fn clamp_symmetric_f64(x: f64, lim: f64) -> f64 {
    x.clamp(-lim, lim)
}

fn class_of_mask(mask: u8) -> SampleClass {
    match mask {
        0b111 => SampleClass::ThreeOfThree,
        0b011 => SampleClass::TwoOfThree { missing_phase: 2 },
        0b101 => SampleClass::TwoOfThree { missing_phase: 1 },
        0b110 => SampleClass::TwoOfThree { missing_phase: 0 },
        _ => SampleClass::Invalid,
    }
}

#[test]
fn oracle_f64_mit_impedance_100k() {
    let mut rng = Rng::new(0xF0C0_2026_1201_0004);
    let mut max_tau_err = 0.0_f64;
    let mut max_iq_err = 0.0_f64;
    let mut tau_saturated = 0usize;
    let mut iq_saturated = 0usize;
    for i in 0..CASES {
        let theta_d = rng.range_f64(-1.0, 1.0);
        let theta = rng.range_f64(-1.0, 1.0);
        let omega_d = rng.range_f64(-5.0, 5.0);
        let omega = rng.range_f64(-5.0, 5.0);
        let kp = rng.range_f64(0.0, 50.0);
        let kd = rng.range_f64(0.0, 10.0);
        let tau_ff = rng.range_f64(-5.0, 5.0);
        let tau_max = rng.range_f64(0.5, 20.0);
        let iq_max = rng.range_f64(0.5, 50.0);
        let kt = rng.range_f64(0.2, 2.0);
        let cmd = MitCommand {
            theta_des_rad: theta_d as f32,
            omega_des_rad_s: omega_d as f32,
            kp_nm_per_rad: kp as f32,
            kd_nm_s_per_rad: kd as f32,
            tau_ff_nm: tau_ff as f32,
        };
        let fb = MitFeedback {
            theta_rad: theta as f32,
            omega_rad_s: omega as f32,
        };
        let lim = MitLimits {
            max_torque_nm: tau_max as f32,
            kt_nm_per_a: kt as f32,
            max_iq_amps: iq_max as f32,
        };
        let Some(out) = mit_impedance(cmd, fb, lim) else {
            panic!("finite physical inputs rejected at case {i}");
        };
        let tau_raw = kp * (theta_d - theta) + kd * (omega_d - omega) + tau_ff;
        let tau_ref = clamp_symmetric_f64(tau_raw, tau_max);
        let iq_ref = clamp_symmetric_f64(tau_ref / kt, iq_max);
        let tau = f64::from(out.tau_nm);
        let iq = f64::from(out.iq_ref_amps);
        assert!(
            tau.abs() <= tau_max + 1e-5,
            "case {i}: |tau|={} > tau_max={tau_max}",
            tau.abs()
        );
        assert!(
            iq.abs() <= iq_max + 1e-5,
            "case {i}: |iq|={} > iq_max={iq_max}",
            iq.abs()
        );
        if tau_raw.abs() > tau_max {
            tau_saturated += 1;
        }
        if (tau_ref / kt).abs() > iq_max {
            iq_saturated += 1;
        }
        max_tau_err = max_tau_err.max((tau - tau_ref).abs());
        max_iq_err = max_iq_err.max((iq - iq_ref).abs());
    }
    assert!(max_tau_err <= 2e-4, "max_tau_err={max_tau_err}");
    assert!(max_iq_err <= 2e-3, "max_iq_err={max_iq_err}");
    assert!(tau_saturated > CASES / 10, "tau saturation coverage");
    assert!(iq_saturated > 0, "iq saturation coverage");
    let base_cmd = MitCommand {
        theta_des_rad: 0.5,
        omega_des_rad_s: 1.0,
        kp_nm_per_rad: 10.0,
        kd_nm_s_per_rad: 0.5,
        tau_ff_nm: 0.2,
    };
    let base_fb = MitFeedback {
        theta_rad: 0.1,
        omega_rad_s: 0.0,
    };
    let base_lim = MitLimits {
        max_torque_nm: 5.0,
        kt_nm_per_a: 0.5,
        max_iq_amps: 10.0,
    };
    let nan = f32::NAN;
    let inf = f32::INFINITY;
    let bad = [
        (
            MitCommand {
                kp_nm_per_rad: -1.0,
                ..base_cmd
            },
            base_fb,
            base_lim,
        ),
        (
            MitCommand {
                kd_nm_s_per_rad: -0.1,
                ..base_cmd
            },
            base_fb,
            base_lim,
        ),
        (
            MitCommand {
                theta_des_rad: nan,
                ..base_cmd
            },
            base_fb,
            base_lim,
        ),
        (
            MitCommand {
                omega_des_rad_s: inf,
                ..base_cmd
            },
            base_fb,
            base_lim,
        ),
        (
            MitCommand {
                tau_ff_nm: f32::NEG_INFINITY,
                ..base_cmd
            },
            base_fb,
            base_lim,
        ),
        (
            base_cmd,
            MitFeedback {
                theta_rad: nan,
                ..base_fb
            },
            base_lim,
        ),
        (
            base_cmd,
            MitFeedback {
                omega_rad_s: inf,
                ..base_fb
            },
            base_lim,
        ),
        (
            base_cmd,
            base_fb,
            MitLimits {
                max_torque_nm: -1.0,
                ..base_lim
            },
        ),
        (
            base_cmd,
            base_fb,
            MitLimits {
                max_iq_amps: -2.0,
                ..base_lim
            },
        ),
        (
            base_cmd,
            base_fb,
            MitLimits {
                kt_nm_per_a: 0.0,
                ..base_lim
            },
        ),
        (
            base_cmd,
            base_fb,
            MitLimits {
                kt_nm_per_a: nan,
                ..base_lim
            },
        ),
        (
            base_cmd,
            base_fb,
            MitLimits {
                max_torque_nm: inf,
                ..base_lim
            },
        ),
    ];
    for (case, (cmd, fb, lim)) in bad.iter().enumerate() {
        assert!(
            mit_impedance(*cmd, *fb, *lim).is_none(),
            "illegal input accepted at bad case {case}"
        );
    }
}

#[test]
fn oracle_f64_sampling_projection_100k() {
    let mut rng = Rng::new(0xF0C0_2026_1201_0005);
    let d_gate = hw::D_MAX;
    let d_gate_64 = f64::from(d_gate);
    let mut max_proj_err = 0.0_f64;
    let mut max_kcl_err = 0.0_f64;
    for i in 0..CASES {
        let ia = rng.range_f64(-50.0, 50.0) as f32;
        let ib = rng.range_f64(-50.0, 50.0) as f32;
        let ic = -(ia + ib);
        let measured = PhaseCurrent {
            a_amps: ia,
            b_amps: ib,
            c_amps: ic,
        };
        let Some(projected) = reconstruct_ctl(measured, SampleClass::ThreeOfThree) else {
            panic!("3-of-3 rejected at case {i}");
        };
        assert_eq!(projected.class, SampleClass::ThreeOfThree);
        assert!(projected.is_calibratable());
        let common = (f64::from(ia) + f64::from(ib) + f64::from(ic)) / 3.0;
        for (got, src) in [
            (projected.current.a_amps, ia),
            (projected.current.b_amps, ib),
            (projected.current.c_amps, ic),
        ] {
            max_proj_err = max_proj_err.max((f64::from(got) - (f64::from(src) - common)).abs());
        }
        for missing in 0_u8..3 {
            let class = SampleClass::TwoOfThree {
                missing_phase: missing,
            };
            let Some(rebuilt) = reconstruct_ctl(measured, class) else {
                panic!("2-of-3 (missing {missing}) rejected at case {i}");
            };
            assert!(!rebuilt.is_calibratable());
            let sum = rebuilt.current.a_amps + rebuilt.current.b_amps + rebuilt.current.c_amps;
            max_kcl_err = max_kcl_err.max(f64::from(sum).abs());
            let (got, expected) = match missing {
                0 => (rebuilt.current.a_amps, -(f64::from(ib) + f64::from(ic))),
                1 => (rebuilt.current.b_amps, -(f64::from(ia) + f64::from(ic))),
                _ => (rebuilt.current.c_amps, -(f64::from(ia) + f64::from(ib))),
            };
            assert!(
                (f64::from(got) - expected).abs() <= 1e-4,
                "case {i} missing {missing}: got {got} expected {expected}"
            );
        }
        assert!(reconstruct_ctl(measured, SampleClass::Invalid).is_none());
        for mask in 0_u8..8 {
            let mut duty = [0.0_f32; 3];
            for (k, slot) in duty.iter_mut().enumerate() {
                let valid = mask & (1_u8 << k) != 0;
                let value = if valid {
                    rng.range_f64(0.0, d_gate_64)
                } else {
                    rng.range_f64(d_gate_64 + 1e-3, 1.0)
                };
                *slot = value as f32;
            }
            let class = classify_windows(duty, d_gate);
            assert_eq!(
                class,
                class_of_mask(mask),
                "case {i} mask {mask:b}: duty {duty:?}"
            );
            if duty[0].max(duty[1]).max(duty[2]) <= d_gate {
                assert_eq!(class, SampleClass::ThreeOfThree);
            }
        }
    }
    assert!(max_proj_err <= 1e-4, "max_proj_err={max_proj_err}");
    assert!(max_kcl_err <= 1e-4, "max_kcl_err={max_kcl_err}");
}

#[test]
fn oracle_f64_voltage_circle_d_priority_100k() {
    let mut rng = Rng::new(0xF0C0_2026_1201_0006);
    let mut saturated = 0usize;
    let mut d_preserved = 0usize;
    let mut max_vq_err = 0.0_f64;
    for i in 0..CASES {
        let Some(mut loop_dut) = CurrentLoop::new(ORACLE_MOTOR, BW) else {
            panic!("valid motor rejected at case {i}");
        };
        let i_d = rng.range_f64(-20.0, 20.0) as f32;
        let i_q = rng.range_f64(-20.0, 20.0) as f32;
        let t_d = rng.range_f64(-20.0, 20.0) as f32;
        let t_q = rng.range_f64(-20.0, 20.0) as f32;
        let omega = rng.range_f64(-3000.0, 3000.0) as f32;
        let vbus = rng.range_f64(8.0, 24.0) as f32;
        let out = loop_dut.current_loop(
            Dq {
                d_amps: i_d,
                q_amps: i_q,
            },
            DqTarget {
                d_amps: t_d,
                q_amps: t_q,
            },
            omega,
            vbus,
            DT,
        );
        let (vd_raw, vq_raw) = {
            let ed = f64::from(t_d) - f64::from(i_d);
            let eq = f64::from(t_q) - f64::from(i_q);
            let ki = f64::from(ORACLE_MOTOR.r_ohm) * f64::from(BW);
            let pi_d = f64::from(ORACLE_MOTOR.ld_h) * f64::from(BW) * ed + ki * ed * f64::from(DT);
            let pi_q = f64::from(ORACLE_MOTOR.lq_h) * f64::from(BW) * eq + ki * eq * f64::from(DT);
            (
                pi_d - f64::from(i_q) * f64::from(omega) * f64::from(ORACLE_MOTOR.lq_h),
                pi_q + f64::from(i_d) * f64::from(omega) * f64::from(ORACLE_MOTOR.ld_h)
                    + f64::from(omega) * f64::from(ORACLE_MOTOR.flux_wb),
            )
        };
        let (_, vq_ref, max_v) = oracle_current_loop(i_d, i_q, t_d, t_q, omega, vbus);
        let vd = f64::from(out.d_v);
        let vq = f64::from(out.q_v);
        assert!(
            vd.hypot(vq) <= max_v + 1e-3,
            "case {i}: |v|={} > max_v={max_v}",
            vd.hypot(vq)
        );
        assert!(vd.abs() <= max_v + 1e-3, "case {i}: |vd| exceeds max_v");
        if vd_raw.hypot(vq_raw) > max_v {
            saturated += 1;
        }
        if vd_raw.abs() <= max_v - 1e-3 && vd_raw.hypot(vq_raw) > max_v {
            d_preserved += 1;
            assert!(
                (vd - vd_raw).abs() <= 2e-3,
                "case {i}: d-axis scaled down: vd={vd} raw={vd_raw} max_v={max_v}"
            );
        }
        max_vq_err = max_vq_err.max((vq - vq_ref).abs());
    }
    assert!(max_vq_err <= 2e-3, "max_vq_err={max_vq_err}");
    assert!(
        saturated > CASES / 4,
        "saturation coverage too low: {saturated}"
    );
    assert!(
        d_preserved > CASES / 50,
        "d-priority branch uncovered: {d_preserved}"
    );
}
