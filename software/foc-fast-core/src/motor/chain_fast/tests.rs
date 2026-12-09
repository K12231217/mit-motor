//! 宿主机 `f64` 数学真值 Oracle + 100,000 组差分性质测试。
//!
//! 用独立无损 `f64` 参考实现轰炸随机输入、扇区切换边界、过调制、饱和与 `NaN`/`±∞`
//! 极值，给出 `foc-fast-core` 全链路的最大绝对误差数学上界证明。

use contracts::joint::protocol_wire::modulation_to_duty_norm;
use contracts::motor::config_hw as hw;
use contracts::motor::protocol_types::{DqTarget, PhaseCurrent};

use super::{FastInput, FastLoop};
use crate::motor::chain_current::{CurrentLoop, MotorParams};
use crate::motor::chain_foc::{clarke, inverse_park_with, park_with, sin_cos, Dq, SinCos};
use crate::motor::chain_mit::{mit_impedance, MitCommand, MitFeedback, MitLimits};
use crate::motor::chain_sampling::{classify_windows, reconstruct_ctl, SampleClass};
use crate::motor::chain_sense::SenseParams;
use crate::motor::chain_svpwm::{normalize_volts_with_inv, space_vector_pwm};

const CASES: usize = 100_000;

/// 确定性 `SplitMix64` PRNG：零外部依赖、可复现、100k 组在 host 上 < 0.1 s。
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

    /// 均匀分布 `[lo, hi]`。
    fn range_f64(&mut self, lo: f64, hi: f64) -> f64 {
        let u = ((self.next_u64() >> 11) as f64) * (1.0 / ((1u64 << 53) as f64));
        lo + u * (hi - lo)
    }
}

#[test]
fn oracle_f64_clarke_park_inverse_park_100k() {
    let mut rng = Rng::new(0xF0C0_2026_1201_0001);
    let inv_sqrt3_64 = 1.0_f64 / 3.0_f64.sqrt();

    let mut max_sin_err = 0.0_f64;
    let mut max_cos_err = 0.0_f64;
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

        // 1. sin_cos vs f64::sin_cos Oracle
        let (s32, c32) = sin_cos(theta);
        let (s64, c64) = f64::from(theta).sin_cos();
        let sin_err = (f64::from(s32) - s64).abs();
        let cos_err = (f64::from(c32) - c64).abs();
        if sin_err > max_sin_err {
            max_sin_err = sin_err;
        }
        if cos_err > max_cos_err {
            max_cos_err = cos_err;
        }

        // 2. Clarke vs f64 Oracle
        let ab = clarke(PhaseCurrent {
            a_amps: ia,
            b_amps: ib,
            c_amps: ic,
        });
        let alpha64 = f64::from(ia);
        let beta64 = inv_sqrt3_64 * (f64::from(ia) + 2.0 * f64::from(ib));
        assert_eq!(f64::from(ab.alpha_amps), alpha64);
        let beta_err = (f64::from(ab.beta_amps) - beta64).abs();
        if beta_err > max_beta_err {
            max_beta_err = beta_err;
        }

        // 3. Park + InversePark vs f64 Oracle (using same frame for exact orthogonality)
        let frame = SinCos { sin: s32, cos: c32 };
        let dq = park_with(frame, ab);
        let d64 = f64::from(c32) * alpha64 + f64::from(s32) * beta64;
        let q64 = f64::from(c32) * beta64 - f64::from(s32) * alpha64;
        let park_err = (f64::from(dq.d_amps) - d64)
            .abs()
            .max((f64::from(dq.q_amps) - q64).abs());
        if park_err > max_park_err {
            max_park_err = park_err;
        }

        let back = inverse_park_with(frame, dq.d_amps, dq.q_amps);
        let norm2 = f64::from(s32) * f64::from(s32) + f64::from(c32) * f64::from(c32);
        let rt_alpha_err = (f64::from(back.alpha_v) - alpha64 * norm2).abs();
        let rt_beta_err = (f64::from(back.beta_v) - beta64 * norm2).abs();
        assert!(rt_alpha_err < 1e-3, "rt_alpha_err={rt_alpha_err}");
        assert!(rt_beta_err < 1e-3, "rt_beta_err={rt_beta_err}");
    }

    assert!(max_sin_err <= 2.1e-3, "max_sin_err={max_sin_err}");
    assert!(max_cos_err <= 2.1e-3, "max_cos_err={max_cos_err}");
    assert!(max_beta_err <= 1e-4, "max_beta_err={max_beta_err}");
    assert!(max_park_err <= 1e-3, "max_park_err={max_park_err}");
}

#[test]
fn oracle_f64_svpwm_100k_and_boundaries() {
    let mut rng = Rng::new(0xF0C0_2026_1201_0002);
    let sqrt3_64 = 3.0_f64.sqrt();
    let d_max_64 = f64::from(hw::D_MAX);
    let mut max_linear_err = 0.0_f64;

    // 100,000 组随机电压（覆盖线性区、六边形边界与深度过调制）
    for i in 0..CASES {
        let vbus = rng.range_f64(8.0, 48.0) as f32;
        let inv_vbus = 1.0 / vbus;
        // 前 10% 专门轰炸 6 个扇区切换边界 ±1e-5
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
        let duties = space_vector_pwm(m_a, m_b);

        // 不变量：无论过调制多深，三相占空比永远有限且严格落在 [0, D_MAX]
        let [d0, d1, d2] = duties.map(|cm| {
            let ratio = f64::from(modulation_to_duty_norm(cm));
            assert!(ratio.is_finite(), "non-finite duty at case {i}");
            assert!(
                ratio >= 1.0 - d_max_64 && ratio <= d_max_64,
                "duty out of [1 - D_MAX, D_MAX]: ratio={ratio} d_max={d_max_64}"
            );
            ratio
        });

        // D_MAX=0.80 未夹紧线性区内（|m| <= 0.50）对照无损 f64 线电压还原 Oracle：
        // 1.5 * (2*da - db - dc)/3 = m_alpha，1.5 * (db - dc)/√3 = m_beta
        let m_mag = f64::from(m_a).hypot(f64::from(m_b));
        if m_mag <= 0.50 {
            let ma_got = 1.5 * (2.0 * d0 - d1 - d2) / 3.0;
            let mb_got = 1.5 * (d1 - d2) / sqrt3_64;
            let err = (ma_got - f64::from(m_a))
                .abs()
                .max((mb_got - f64::from(m_b)).abs());
            if err > max_linear_err {
                max_linear_err = err;
            }
        }
    }

    // 量化误差上界：ARR=4250（~2.4e-4）+ Q15（~3e-5）
    assert!(max_linear_err <= 2.5e-3, "max_linear_err={max_linear_err}");

    // 边界 / 异常输入：NaN、±∞、vbus<=0 全部被 normalize_volts_with_inv 拒绝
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

#[test]
fn oracle_f64_current_loop_and_fast_loop_100k() {
    let mut rng = Rng::new(0xF0C0_2026_1201_0003);
    let motor = MotorParams {
        r_ohm: 0.45,
        ld_h: 2.2e-4,
        lq_h: 2.5e-4,
        flux_wb: 0.012,
    };
    let bw = 1_000.0_f32;
    let dt = 50e-6_f32;
    let inv_sqrt3_64 = 1.0_f64 / 3.0_f64.sqrt();
    let max_v_per_vbus_64 = (2.0 * f64::from(hw::D_MAX) - 1.0) * inv_sqrt3_64;

    let mut max_v_err = 0.0_f64;

    for _ in 0..CASES {
        let Some(mut loop_dut) = CurrentLoop::new(motor, bw) else {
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
            dt,
        );

        // 独立 f64 单拍真值 Oracle（零初始积分）
        let ed = f64::from(t_d) - f64::from(i_d);
        let eq = f64::from(t_q) - f64::from(i_q);
        let ki = f64::from(motor.r_ohm) * f64::from(bw);
        let pi_d = f64::from(motor.ld_h) * f64::from(bw) * ed + ki * ed * f64::from(dt);
        let pi_q = f64::from(motor.lq_h) * f64::from(bw) * eq + ki * eq * f64::from(dt);
        let vd_raw = pi_d - f64::from(i_q) * f64::from(omega) * f64::from(motor.lq_h);
        let vq_raw = pi_q
            + f64::from(i_d) * f64::from(omega) * f64::from(motor.ld_h)
            + f64::from(omega) * f64::from(motor.flux_wb);
        let max_v = max_v_per_vbus_64 * f64::from(vbus);
        let vd_ref = vd_raw.clamp(-max_v, max_v);
        let rem = (max_v * max_v - vd_ref * vd_ref).max(0.0).sqrt();
        let vq_ref = vq_raw.clamp(-rem, rem);

        let err = (f64::from(out.d_v) - vd_ref)
            .abs()
            .max((f64::from(out.q_v) - vq_ref).abs());
        if err > max_v_err {
            max_v_err = err;
        }

        // 电压圆硬约束
        let mag = f64::from(out.d_v).hypot(f64::from(out.q_v));
        assert!(
            mag <= max_v + 1e-3,
            "voltage circle violated: {mag} > {max_v}"
        );
    }

    assert!(max_v_err <= 1e-3, "max_v_err={max_v_err}");

    // 端到端 FastLoop::step 正常与故障注入验证
    let Some(mut fast) = FastLoop::new(SenseParams::nominal(), motor, bw) else {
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
        dt_s: dt,
    });
    assert!(ok.is_some());

    // 注入非法 inv_vbus=0 必须返回 None，不输出非法占空比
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
        dt_s: dt,
    });
    assert!(bad.is_none());
}

/// `f64` 参考实现的对称夹紧；`lim >= 0` 由调用方保证。
fn clamp_symmetric_f64(x: f64, lim: f64) -> f64 {
    x.clamp(-lim, lim)
}

/// 8 种三相窗口掩码对应的 `SampleClass`；掩码位 0/1/2 对应 A/B/C 有效。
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

        // 独立无损 f64 参考：力矩夹紧 → 除以 kt → 电流夹紧。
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

    // f32 单拍误差上界：项和 ≤ 155 N·m，4 次舍入 ≈ 4e-5。
    assert!(max_tau_err <= 2e-4, "max_tau_err={max_tau_err}");
    assert!(max_iq_err <= 2e-3, "max_iq_err={max_iq_err}");
    assert!(tau_saturated > CASES / 10, "tau saturation coverage");
    assert!(iq_saturated > 0, "iq saturation coverage");

    // 非法限幅、负刚度/阻尼与非有限输入必须全部返回 None，且不 panic。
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
                theta_des_rad: f32::NAN,
                ..base_cmd
            },
            base_fb,
            base_lim,
        ),
        (
            MitCommand {
                omega_des_rad_s: f32::INFINITY,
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
                theta_rad: f32::NAN,
                ..base_fb
            },
            base_lim,
        ),
        (
            base_cmd,
            MitFeedback {
                omega_rad_s: f32::INFINITY,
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
                kt_nm_per_a: f32::NAN,
                ..base_lim
            },
        ),
        (
            base_cmd,
            base_fb,
            MitLimits {
                max_torque_nm: f32::INFINITY,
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

        // 3-of-3：零和 KCL 最小 L2 投影，可与 f64 真值逐相比较，且可标定。
        let Some(projected) = reconstruct_ctl(measured, SampleClass::ThreeOfThree) else {
            panic!("3-of-3 rejected at case {i}");
        };
        assert_eq!(projected.class, SampleClass::ThreeOfThree);
        assert!(projected.is_calibratable());
        let common = (f64::from(ia) + f64::from(ib) + f64::from(ic)) / 3.0;
        let pairs = [
            (projected.current.a_amps, ia),
            (projected.current.b_amps, ib),
            (projected.current.c_amps, ic),
        ];
        for (got, src) in pairs {
            let err = (f64::from(got) - (f64::from(src) - common)).abs();
            max_proj_err = max_proj_err.max(err);
        }

        // 三个 2-of-3 掩码：缺失相由 KCL 补齐，三相和为零，且不可标定。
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

        // 8 种窗口掩码全覆盖：有效相 duty ≤ D_MAX，无效相 > D_MAX。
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
    let motor = MotorParams {
        r_ohm: 0.45,
        ld_h: 2.2e-4,
        lq_h: 2.5e-4,
        flux_wb: 0.012,
    };
    let bw = 1_000.0_f32;
    let dt = 50e-6_f32;
    let inv_sqrt3_64 = 1.0_f64 / 3.0_f64.sqrt();
    let max_v_per_vbus_64 = (2.0 * f64::from(hw::D_MAX) - 1.0) * inv_sqrt3_64;
    let mut saturated = 0usize;
    let mut d_preserved = 0usize;
    let mut max_vq_err = 0.0_f64;

    for i in 0..CASES {
        let Some(mut loop_dut) = CurrentLoop::new(motor, bw) else {
            panic!("valid motor rejected at case {i}");
        };
        let i_d = rng.range_f64(-20.0, 20.0) as f32;
        let i_q = rng.range_f64(-20.0, 20.0) as f32;
        let t_d = rng.range_f64(-20.0, 20.0) as f32;
        let t_q = rng.range_f64(-20.0, 20.0) as f32;
        let omega = rng.range_f64(-3000.0, 3000.0) as f32;
        // 低母线电压让电压圆频繁饱和，覆盖 d 轴优先与 q 轴夹紧两支。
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
            dt,
        );

        let ed = f64::from(t_d) - f64::from(i_d);
        let eq = f64::from(t_q) - f64::from(i_q);
        let ki = f64::from(motor.r_ohm) * f64::from(bw);
        let pi_d = f64::from(motor.ld_h) * f64::from(bw) * ed + ki * ed * f64::from(dt);
        let pi_q = f64::from(motor.lq_h) * f64::from(bw) * eq + ki * eq * f64::from(dt);
        let vd_raw = pi_d - f64::from(i_q) * f64::from(omega) * f64::from(motor.lq_h);
        let vq_raw = pi_q
            + f64::from(i_d) * f64::from(omega) * f64::from(motor.ld_h)
            + f64::from(omega) * f64::from(motor.flux_wb);

        let max_v = max_v_per_vbus_64 * f64::from(vbus);
        let vd_ref = clamp_symmetric_f64(vd_raw, max_v);
        let remaining = (max_v * max_v - vd_ref * vd_ref).max(0.0);
        let vq_ref = clamp_symmetric_f64(vq_raw, remaining.sqrt());

        let vd = f64::from(out.d_v);
        let vq = f64::from(out.q_v);

        // 电压圆硬约束：|v| ≤ max_v，且 |vd| ≤ max_v。
        assert!(
            vd.hypot(vq) <= max_v + 1e-3,
            "case {i}: |v|={} > max_v={max_v}",
            vd.hypot(vq)
        );
        assert!(vd.abs() <= max_v + 1e-3, "case {i}: |vd| exceeds max_v");

        if vd_raw.hypot(vq_raw) > max_v {
            saturated += 1;
        }
        // d 轴优先：d 轴本身装得下而合成电压超标时，d 轴必须原样保留，只夹 q 轴。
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
