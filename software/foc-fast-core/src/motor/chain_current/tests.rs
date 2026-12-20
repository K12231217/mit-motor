use super::{CurrentLoop, MotorParams, MAX_VOLTS_PER_VBUS};
use crate::motor::chain_foc::Dq;
use crate::motor::chain_svpwm::space_vector_pwm;
use crate::motor::service_math::SQRT3;
use contracts::joint::protocol_wire::modulation_to_duty_norm;
use contracts::motor::config_hw as hw;
use contracts::motor::protocol_types::{DqTarget, DqVolts};

const TEST_BW_RAD_S: f32 = 1_000.0;
const DT_S: f32 = 50e-6;
const VBUS_V: f32 = 24.0;
const R_OHM: f32 = 0.1;
const LD_H: f32 = 100e-6;
const LQ_H: f32 = 150e-6;
const FLUX_WB: f32 = 0.01;

fn params() -> MotorParams {
    MotorParams {
        r_ohm: R_OHM,
        ld_h: LD_H,
        lq_h: LQ_H,
        flux_wb: FLUX_WB,
    }
}

fn new_loop() -> CurrentLoop {
    let Some(current_loop) = CurrentLoop::new(params(), TEST_BW_RAD_S) else {
        panic!("valid motor parameters rejected");
    };
    current_loop
}

fn voltage_limit(vbus_v: f32) -> f32 {
    (2.0 * hw::D_MAX - 1.0) * vbus_v / SQRT3
}

fn rl_step(current_a: f32, voltage_v: f32) -> f32 {
    current_a + DT_S * (voltage_v - R_OHM * current_a) / LD_H
}

#[test]
fn first_order_rl_step_tracks_reference() {
    let mut current_loop = new_loop();
    let mut current_a = 0.0f32;
    for _ in 0..4_000 {
        let volts = current_loop.current_loop(
            Dq {
                d_amps: current_a,
                q_amps: 0.0,
            },
            DqTarget {
                d_amps: 1.0,
                q_amps: 0.0,
            },
            0.0,
            VBUS_V,
            DT_S,
        );
        current_a = rl_step(current_a, volts.d_v);
    }
    assert!(current_a.is_finite());
    assert!((current_a - 1.0).abs() < 0.01, "i_d = {current_a}");
}

#[test]
fn voltage_vector_stays_within_limit_and_recovers() {
    let mut current_loop = new_loop();
    let vbus_v = 1.0;
    let limit_v = voltage_limit(vbus_v);
    let mut current_a = 0.0f32;
    for _ in 0..1_000 {
        let volts = current_loop.current_loop(
            Dq {
                d_amps: current_a,
                q_amps: 0.0,
            },
            DqTarget {
                d_amps: 50.0,
                q_amps: 0.0,
            },
            0.0,
            vbus_v,
            DT_S,
        );
        let magnitude_v2 = volts.d_v * volts.d_v + volts.q_v * volts.q_v;
        assert!(
            magnitude_v2 <= limit_v * limit_v + 1e-6,
            "|v| exceeds limit: {magnitude_v2}"
        );
        assert!(volts.d_v.abs() <= limit_v + 1e-6);
        current_a = rl_step(current_a, volts.d_v);
    }
    for _ in 0..4_000 {
        let volts = current_loop.current_loop(
            Dq {
                d_amps: current_a,
                q_amps: 0.0,
            },
            DqTarget {
                d_amps: 0.0,
                q_amps: 0.0,
            },
            0.0,
            vbus_v,
            DT_S,
        );
        current_a = rl_step(current_a, volts.d_v);
    }
    assert!(current_a.abs() < 0.01, "i_d after recovery = {current_a}");
}

#[test]
fn d_axis_saturation_shrinks_q_axis_limit() {
    let mut current_loop = new_loop();
    let limit_v = voltage_limit(VBUS_V);
    let mut last = DqVolts::ZERO;
    for _ in 0..400 {
        last = current_loop.current_loop(
            Dq {
                d_amps: 0.0,
                q_amps: 0.0,
            },
            DqTarget {
                d_amps: 50.0,
                q_amps: 50.0,
            },
            0.0,
            VBUS_V,
            DT_S,
        );
    }
    assert!(last.d_v.abs() <= limit_v + 1e-6);
    assert!((last.d_v.abs() - limit_v).abs() < 1e-3);
    let remaining_v2 = (limit_v * limit_v - last.d_v * last.d_v).max(0.0);
    assert!(last.q_v.abs() <= remaining_v2.sqrt() + 1e-3);
    assert!(last.q_v.abs() < 1e-3, "q_v = {}", last.q_v);
}

#[test]
fn non_finite_inputs_fall_back_to_zero() {
    let mut current_loop = new_loop();
    let good_current = Dq {
        d_amps: 0.0,
        q_amps: 0.0,
    };
    let good_target = DqTarget {
        d_amps: 0.0,
        q_amps: 0.0,
    };
    let bad_current = Dq {
        d_amps: f32::NAN,
        q_amps: 0.0,
    };
    assert_eq!(
        current_loop.current_loop(bad_current, good_target, 0.0, VBUS_V, DT_S),
        DqVolts::ZERO
    );
    let bad_target = DqTarget {
        d_amps: f32::INFINITY,
        q_amps: 0.0,
    };
    assert_eq!(
        current_loop.current_loop(good_current, bad_target, 0.0, VBUS_V, DT_S),
        DqVolts::ZERO
    );
    assert_eq!(
        current_loop.current_loop(good_current, good_target, f32::NAN, VBUS_V, DT_S),
        DqVolts::ZERO
    );
    assert_eq!(
        current_loop.current_loop(good_current, good_target, 0.0, f32::NAN, DT_S),
        DqVolts::ZERO
    );
    assert_eq!(
        current_loop.current_loop(good_current, good_target, 0.0, VBUS_V, 0.0),
        DqVolts::ZERO
    );
    let volts = current_loop.current_loop(good_current, good_target, 0.0, VBUS_V, DT_S);
    assert!(volts.d_v.is_finite() && volts.q_v.is_finite());
    assert!(CurrentLoop::new(
        MotorParams {
            r_ohm: 0.0,
            ..params()
        },
        TEST_BW_RAD_S
    )
    .is_none());
    assert!(CurrentLoop::new(params(), 0.0).is_none());
}

#[test]
fn takeover_preloads_from_measured_voltage() {
    let mut current_loop = new_loop();
    let vbus_v = 48.0;
    let measured = DqVolts {
        d_v: 0.0,
        q_v: 10.5,
    };
    let current = Dq {
        d_amps: 0.0,
        q_amps: 0.0,
    };
    let target = DqTarget {
        d_amps: 0.0,
        q_amps: 0.0,
    };
    assert!(current_loop.preload_from_measured(measured, current, target, 1_000.0));
    let preloaded = current_loop.current_loop(current, target, 1_000.0, vbus_v, DT_S);
    assert!((preloaded.q_v - measured.q_v).abs() < 1e-3);
    let mut fresh = new_loop();
    let without = fresh.current_loop(current, target, 1_000.0, vbus_v, DT_S);
    assert!((without.q_v - 10.0).abs() < 1e-3);
    assert!(!current_loop.preload_from_measured(
        DqVolts {
            d_v: f32::NAN,
            q_v: 0.0,
        },
        current,
        target,
        0.0,
    ));
    let safe = current_loop.current_loop(current, target, 0.0, VBUS_V, DT_S);
    assert!(safe.d_v.is_finite() && safe.q_v.is_finite());
}

#[test]
fn back_emf_feedforward_uses_flux_linkage() {
    let mut current_loop = new_loop();
    let volts = current_loop.current_loop(
        Dq {
            d_amps: 0.0,
            q_amps: 0.0,
        },
        DqTarget {
            d_amps: 0.0,
            q_amps: 0.0,
        },
        1_000.0,
        48.0,
        DT_S,
    );
    assert!(volts.d_v.abs() < 1e-6, "d_v = {}", volts.d_v);
    assert!((volts.q_v - 10.0).abs() < 1e-4, "q_v = {}", volts.q_v);
}

#[test]
fn voltage_circle_is_svpwm_linear_inscribed_circle() {
    let vbus_v = 24.0_f32;
    let limit = MAX_VOLTS_PER_VBUS * vbus_v;
    assert!(
        (MAX_VOLTS_PER_VBUS - (2.0 * hw::D_MAX - 1.0) / SQRT3).abs() < 1.0e-7,
        "MAX_VOLTS_PER_VBUS = {MAX_VOLTS_PER_VBUS}"
    );
    let arr = f32::from(hw::PWM_ARR);
    let max_duty = hw::D_MAX;
    let min_duty = 1.0 - hw::D_MAX;
    let m_mag = 1.5 * 0.999 * limit / vbus_v;
    for degree in 0..360 {
        let theta = f32::to_radians(degree as f32);
        for duty in space_vector_pwm(m_mag * theta.cos(), m_mag * theta.sin()) {
            let norm = modulation_to_duty_norm(duty);
            assert!(
                norm >= min_duty - 2.0 / arr && norm < max_duty,
                "{degree}°: duty {norm} touches the clamp [{min_duty}, {max_duty}]"
            );
            let counts = norm * arr;
            assert!(counts >= 0.0 && counts <= arr);
        }
    }
    let m_mag = 1.5 * limit / vbus_v;
    for degree in 0..360 {
        let theta = f32::to_radians(degree as f32);
        for duty in space_vector_pwm(m_mag * theta.cos(), m_mag * theta.sin()) {
            let norm = modulation_to_duty_norm(duty);
            assert!(
                norm >= min_duty - 2.0 / arr && norm <= max_duty + 2.0 / arr,
                "{degree}°: duty {norm} outside [{min_duty}, {max_duty}]"
            );
        }
    }
}

const HIGH_BW_RAD_S: f32 = 6_667.0;
const WK_R_OHM: f32 = 5.16;
const WK_L_H: f32 = 2.38e-3;
const WK_FLUX_WB: f32 = 0.23 / (1.5 * 14.0);
const RATED_AMPS: f32 = 0.9;
const OMEGA_E_504_RPM: f32 = 504.0 * core::f32::consts::TAU / 60.0 * 14.0;

fn wk_params() -> MotorParams {
    MotorParams {
        r_ohm: WK_R_OHM,
        ld_h: WK_L_H,
        lq_h: WK_L_H,
        flux_wb: WK_FLUX_WB,
    }
}

fn high_bw_loop() -> CurrentLoop {
    let Some(current_loop) = CurrentLoop::new(wk_params(), HIGH_BW_RAD_S) else {
        panic!("valid WK4310H parameters rejected");
    };
    current_loop
}

fn high_bw_kp() -> f32 {
    WK_L_H * HIGH_BW_RAD_S
}

fn high_bw_ki() -> f32 {
    WK_R_OHM * HIGH_BW_RAD_S
}

fn rl_step_wk(current_a: f32, voltage_v: f32) -> f32 {
    current_a + DT_S * (voltage_v - WK_R_OHM * current_a) / WK_L_H
}

#[test]
fn clamp_back_calc_preserves_linear_backward_euler_pi() {
    let kp = high_bw_kp();
    let ki = high_bw_ki();
    let limit = voltage_limit(VBUS_V);

    let mut current_loop = high_bw_loop();
    let i_dq = Dq {
        d_amps: 0.0005,
        q_amps: -0.0002,
    };
    let target = DqTarget {
        d_amps: 0.002,
        q_amps: 0.001,
    };
    let e_d = target.d_amps - i_dq.d_amps;
    let e_q = target.q_amps - i_dq.q_amps;
    let ref_id = ki * e_d * DT_S;
    let ref_iq = ki * e_q * DT_S;
    let expected_d = kp * e_d + ref_id;
    let expected_q = kp * e_q + ref_iq;
    let volts = current_loop.current_loop(i_dq, target, 0.0, VBUS_V, DT_S);
    assert!((volts.d_v - expected_d).abs() <= 1e-6);
    assert!((volts.q_v - expected_q).abs() <= 1e-6);
    assert!((current_loop.pi_d.integral_v() - ref_id).abs() <= 1e-6);
    assert!((current_loop.pi_q.integral_v() - ref_iq).abs() <= 1e-6);
    assert!(volts.d_v.abs() < limit && volts.q_v.abs() < limit);

    let mut current_loop = high_bw_loop();
    let mut ref_id = 0.0f32;
    let mut ref_iq = 0.0f32;
    let samples = [
        (
            Dq {
                d_amps: 0.0,
                q_amps: 0.0,
            },
            DqTarget {
                d_amps: 0.001,
                q_amps: 0.0005,
            },
        ),
        (
            Dq {
                d_amps: 0.0004,
                q_amps: -0.0003,
            },
            DqTarget {
                d_amps: 0.0015,
                q_amps: 0.0002,
            },
        ),
        (
            Dq {
                d_amps: -0.0002,
                q_amps: 0.0004,
            },
            DqTarget {
                d_amps: -0.001,
                q_amps: -0.0005,
            },
        ),
        (
            Dq {
                d_amps: 0.0001,
                q_amps: 0.0002,
            },
            DqTarget {
                d_amps: 0.0012,
                q_amps: -0.0004,
            },
        ),
    ];
    for (tick, &(i_dq, target)) in samples.iter().cycle().take(64).enumerate() {
        let e_d = target.d_amps - i_dq.d_amps;
        let e_q = target.q_amps - i_dq.q_amps;
        ref_id += ki * e_d * DT_S;
        ref_iq += ki * e_q * DT_S;
        let expected_d = kp * e_d + ref_id;
        let expected_q = kp * e_q + ref_iq;
        let volts = current_loop.current_loop(i_dq, target, 0.0, VBUS_V, DT_S);
        assert!((volts.d_v - expected_d).abs() <= 1e-6, "tick {tick}");
        assert!((volts.q_v - expected_q).abs() <= 1e-6, "tick {tick}");
        assert!((current_loop.pi_d.integral_v() - ref_id).abs() <= 1e-6);
        assert!((current_loop.pi_q.integral_v() - ref_iq).abs() <= 1e-6);
        assert!(volts.d_v.abs() < limit && volts.q_v.abs() < limit);
    }
}

#[test]
fn zero_rpm_large_step_saturation_never_integrates_negative() {
    let mut current_loop = high_bw_loop();
    let target = DqTarget {
        d_amps: RATED_AMPS,
        q_amps: 0.0,
    };
    let limit = voltage_limit(VBUS_V);
    let mut i_d = 0.0f32;
    for tick in 0..400 {
        let volts = current_loop.current_loop(
            Dq {
                d_amps: i_d,
                q_amps: 0.0,
            },
            target,
            0.0,
            VBUS_V,
            DT_S,
        );
        if tick == 0 {
            assert!(volts.d_v >= limit - 1e-3, "d_v = {}", volts.d_v);
        }
        assert!(
            current_loop.pi_d.integral_v() >= 0.0,
            "tick {tick}: integral_v = {}",
            current_loop.pi_d.integral_v()
        );
        i_d = rl_step_wk(i_d, volts.d_v);
    }
    assert!((i_d - RATED_AMPS).abs() < 0.01, "i_d = {i_d}");
}

#[test]
fn high_speed_bemf_saturation_clamps_integral_and_limits_reverse_braking() {
    let mut current_loop = high_bw_loop();
    let limit = voltage_limit(VBUS_V);
    let omega_e = OMEGA_E_504_RPM;
    let mut i_d = 0.0f32;
    let mut i_q = 0.0f32;

    // 504 rpm 下 BEMF = ωe·ψf ≈ 8.09 V，接近 Vmax ≈ 8.31 V；施加 q 轴 0.9 A 阶跃触发强正饱和。
    let target_q = DqTarget {
        d_amps: 0.0,
        q_amps: RATED_AMPS,
    };
    for tick in 0..20 {
        let step_volts = current_loop.current_loop(
            Dq {
                d_amps: i_d,
                q_amps: i_q,
            },
            target_q,
            omega_e,
            VBUS_V,
            DT_S,
        );
        if tick == 0 {
            assert!(
                step_volts.q_v >= limit - 1e-3,
                "expected q-axis BEMF saturation, got d_v={}, q_v={}",
                step_volts.d_v,
                step_volts.q_v
            );
            assert!(step_volts.d_v.abs() < 1e-3, "d_v = {}", step_volts.d_v);
        }
        assert!(
            current_loop.pi_q.integral_v() >= 0.0,
            "tick {tick}: q-axis integral went negative under positive saturation: {}",
            current_loop.pi_q.integral_v()
        );
        let di_d = (step_volts.d_v - WK_R_OHM * i_d + omega_e * WK_L_H * i_q) / WK_L_H;
        let di_q =
            (step_volts.q_v - WK_R_OHM * i_q - omega_e * WK_L_H * i_d - omega_e * WK_FLUX_WB)
                / WK_L_H;
        i_d += DT_S * di_d;
        i_q += DT_S * di_q;
    }

    // 指令归零退饱和：不得出现旧无约束反算导致的 -0.19..-0.40 A 反向制动下冲。
    let target_zero = DqTarget {
        d_amps: 0.0,
        q_amps: 0.0,
    };
    let mut min_id_after_zero = i_d;
    let mut min_iq_after_zero = i_q;
    for _ in 0..400 {
        let volts = current_loop.current_loop(
            Dq {
                d_amps: i_d,
                q_amps: i_q,
            },
            target_zero,
            omega_e,
            VBUS_V,
            DT_S,
        );
        let di_d = (volts.d_v - WK_R_OHM * i_d + omega_e * WK_L_H * i_q) / WK_L_H;
        let di_q =
            (volts.q_v - WK_R_OHM * i_q - omega_e * WK_L_H * i_d - omega_e * WK_FLUX_WB) / WK_L_H;
        i_d += DT_S * di_d;
        i_q += DT_S * di_q;
        min_id_after_zero = min_id_after_zero.min(i_d);
        min_iq_after_zero = min_iq_after_zero.min(i_q);
    }
    assert!(
        min_id_after_zero > -0.02,
        "reverse braking d-axis undershoot = {min_id_after_zero}"
    );
    assert!(
        min_iq_after_zero > -0.02,
        "reverse braking q-axis undershoot = {min_iq_after_zero}"
    );
    assert!(
        i_d.abs() < 1e-3 && i_q.abs() < 1e-3,
        "i_d = {i_d}, i_q = {i_q}"
    );
}

#[test]
fn negative_saturation_symmetry_never_integrates_positive() {
    let mut current_loop = high_bw_loop();
    let target = DqTarget {
        d_amps: -RATED_AMPS,
        q_amps: 0.0,
    };
    let limit = voltage_limit(VBUS_V);
    let mut i_d = 0.0f32;
    for tick in 0..400 {
        let volts = current_loop.current_loop(
            Dq {
                d_amps: i_d,
                q_amps: 0.0,
            },
            target,
            0.0,
            VBUS_V,
            DT_S,
        );
        if tick == 0 {
            assert!(volts.d_v <= -limit + 1e-3, "d_v = {}", volts.d_v);
        }
        assert!(
            current_loop.pi_d.integral_v() <= 0.0,
            "tick {tick}: integral_v = {}",
            current_loop.pi_d.integral_v()
        );
        i_d = rl_step_wk(i_d, volts.d_v);
    }
    assert!((i_d + RATED_AMPS).abs() < 0.01, "i_d = {i_d}");
}
