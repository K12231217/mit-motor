//! 空间矢量调制：αβ 调制量 → 三相占空比。
//!
//! 移植自 `okhsunrog/oxifoc@3d48332` 的 `oxifoc-core/src/foc/svpwm.rs`
//! （Apache-2.0，注释自述源自 VESC 的 `foc_svm`）：几何法判扇区、算两个有效矢量
//! 的作用时间、中心对齐拆分零矢量，最后夹到比较寄存器范围。
//!
//! 与源码的唯一结构差异：扇区用 `enum` 表达，`match` 因此穷尽，不出现
//! `unreachable!` 的隐式 panic 分支（MECH-04）。
//!
//! 归一化约定沿用源码：`m = 1.5 · v / vbus`，即 [`normalize_volts`]；
//! 调制度幅值不超过 `√3/2` 才是线性区。
//!
//! 输出边界只有一处：比较值先用 [`hw::PWM_ARR`] 算，再夹到 `ARR·D_MAX`，最后换成
//! [`ClampedModulation`]。调用方拿不到 `max_duty`，也就无法绕过低边采样窗口约束。

use contracts::motor::config_hw as hw;
use contracts::motor::protocol_types::{ClampedModulation, PhaseCurrent, Q15};

use crate::motor::service_math::INV_SQRT3;

/// 6 个扇区，编号与源码的整数 1–6 一致。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sector {
    /// 0°–60°。
    S1,
    /// 60°–120°。
    S2,
    /// 120°–180°。
    S3,
    /// 180°–240°。
    S4,
    /// 240°–300°。
    S5,
    /// 300°–360°。
    S6,
}

/// 用几何法判扇区（源 `get_sector`）。αβ 是调制量，不是伏特。
#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
pub fn get_sector(alpha: f32, beta: f32) -> Sector {
    let one_by_sqrt3 = INV_SQRT3;
    let sector = if beta >= 0.0 {
        if alpha >= 0.0 {
            if one_by_sqrt3 * beta > alpha {
                2
            } else {
                1
            }
        } else if -one_by_sqrt3 * beta > alpha {
            3
        } else {
            2
        }
    } else if alpha >= 0.0 {
        if -one_by_sqrt3 * beta > alpha {
            5
        } else {
            6
        }
    } else if one_by_sqrt3 * beta > alpha {
        4
    } else {
        5
    };

    match sector {
        2 => Sector::S2,
        3 => Sector::S3,
        4 => Sector::S4,
        5 => Sector::S5,
        6 => Sector::S6,
        _ => Sector::S1,
    }
}

/// `2/√3`：SVPWM 作用时间的常数乘子，编译期折叠。
const TWO_BY_SQRT3: f32 = 2.0 * INV_SQRT3;

/// αβ 调制量 → 三相调制量（源 `space_vector_pwm`）。
///
/// 返回顺序 A/B/C。比较值以 [`hw::PWM_ARR`] 为满量程计算，再夹到 `ARR·D_MAX`；
/// 最后的 `f32 → Q15` 转换由 [`ClampedModulation`] 唯一完成。
#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
#[inline]
pub fn space_vector_pwm(alpha: f32, beta: f32) -> [ClampedModulation; 3] {
    let sector = get_sector(alpha, beta);
    let pwm_full = i32::from(hw::PWM_ARR);
    let max_duty = (f32::from(hw::PWM_ARR) * hw::D_MAX) as i32;
    let pwm_full_f = pwm_full as f32;
    let one_by_sqrt3 = INV_SQRT3;

    let (ta, tb, tc) = match sector {
        Sector::S1 => {
            let t1 = ((alpha - one_by_sqrt3 * beta) * pwm_full_f) as i32;
            let t2 = (TWO_BY_SQRT3 * beta * pwm_full_f) as i32;
            let ta = (pwm_full + t1 + t2) / 2;
            (ta, ta - t1, ta - t1 - t2)
        }
        Sector::S2 => {
            let t2 = ((alpha + one_by_sqrt3 * beta) * pwm_full_f) as i32;
            let t3 = ((-alpha + one_by_sqrt3 * beta) * pwm_full_f) as i32;
            let tb = (pwm_full + t2 + t3) / 2;
            (tb - t3, tb, tb - t3 - t2)
        }
        Sector::S3 => {
            let t3 = (TWO_BY_SQRT3 * beta * pwm_full_f) as i32;
            let t4 = ((-alpha - one_by_sqrt3 * beta) * pwm_full_f) as i32;
            let tb = (pwm_full + t3 + t4) / 2;
            let tc = tb - t3;
            (tc - t4, tb, tc)
        }
        Sector::S4 => {
            let t4 = ((-alpha + one_by_sqrt3 * beta) * pwm_full_f) as i32;
            let t5 = (-TWO_BY_SQRT3 * beta * pwm_full_f) as i32;
            let tc = (pwm_full + t4 + t5) / 2;
            let tb = tc - t5;
            (tb - t4, tb, tc)
        }
        Sector::S5 => {
            let t5 = ((-alpha - one_by_sqrt3 * beta) * pwm_full_f) as i32;
            let t6 = ((alpha - one_by_sqrt3 * beta) * pwm_full_f) as i32;
            let tc = (pwm_full + t5 + t6) / 2;
            let ta = tc - t5;
            (ta, ta - t6, tc)
        }
        Sector::S6 => {
            let t6 = (-TWO_BY_SQRT3 * beta * pwm_full_f) as i32;
            let t1 = ((alpha + one_by_sqrt3 * beta) * pwm_full_f) as i32;
            let ta = (pwm_full + t6 + t1) / 2;
            let tc = ta - t1;
            (ta, tc - t6, tc)
        }
    };

    let inv_full = 1.0 / (pwm_full as f32);
    let to_mod = |duty: i32| {
        let clamped = if duty < 0 {
            0
        } else if duty > max_duty {
            max_duty
        } else {
            duty
        };
        let ratio = (clamped as f32) * inv_full;
        ClampedModulation::new_clamped(Q15::from_ratio(2.0 * ratio - 1.0))
    };
    [to_mod(ta), to_mod(tb), to_mod(tc)]
}

/// 伏特 → 调制量：`m = 1.5 · v / vbus`（源文档的 `voltage_normalize`）。
///
/// 母线电压必须为正且有限，否则返回 `None`，由调用方进故障而不是让 `inf`/`NaN`
/// 流进比较寄存器。该归一化在初始化时确定一次（MECH-03）。
#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
pub fn normalize_volts(alpha_v: f32, beta_v: f32, vbus_v: f32) -> Option<(f32, f32)> {
    if vbus_v <= 0.0 || !vbus_v.is_finite() {
        return None;
    }
    normalize_volts_with_inv(alpha_v, beta_v, 1.0 / vbus_v)
}

/// 已缓存 `1/vbus` 时的归一化入口：20 kHz 环只做乘法，除法留在 1 kHz 慢任务。
#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
#[inline]
pub fn normalize_volts_with_inv(alpha_v: f32, beta_v: f32, inv_vbus: f32) -> Option<(f32, f32)> {
    if inv_vbus <= 0.0 || !inv_vbus.is_finite() {
        return None;
    }
    if !alpha_v.is_finite() || !beta_v.is_finite() {
        return None;
    }
    let scale = 1.5 * inv_vbus;
    Some((alpha_v * scale, beta_v * scale))
}

/// 死区补偿参数：每拍占空比修正量与电流滞环阈值。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DeadtimeCompConfig {
    /// 由死区时间折算的占空比修正量 `t_dead / t_pwm`。
    pub dt_duty: f32,
    /// 电流符号翻转的滞环阈值，单位 A。
    pub i_hyst_amps: f32,
}

impl DeadtimeCompConfig {
    /// 由死区时间、PWM 周期与电流滞环构造配置。
    pub const fn from_timing(t_dead_s: f32, t_pwm_s: f32, i_hyst_amps: f32) -> Self {
        Self {
            dt_duty: t_dead_s / t_pwm_s,
            i_hyst_amps,
        }
    }
}

/// 死区补偿的逐相电流符号状态。
///
/// `+1` / `-1` 表示已建立的电流方向，`0` 表示尚未越过滞环、暂不补偿。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DeadtimeCompState {
    /// 三相电流符号，顺序 A/B/C。
    pub sign: [i8; 3],
}

/// 单个调制量加死区占空比修正后重新量化。
///
/// 占空比 `d` 与调制量 `m = 2d - 1` 同尺度，因此占空比偏移 `sign·dt_duty` 等价于
/// 调制量偏移 `2·sign·dt_duty`；最后经 `ClampedModulation` 重新夹到 `D_MAX`。
#[inline]
fn compensated_modulation(m: ClampedModulation, sign: i8, dt_duty: f32) -> ClampedModulation {
    let ratio = m.get().to_ratio() + 2.0 * (sign as f32) * dt_duty;
    ClampedModulation::new_clamped(Q15::from_ratio(ratio))
}

#[inline]
fn next_sign(previous: i8, current_a: f32, i_hyst_amps: f32) -> i8 {
    if current_a > i_hyst_amps {
        1
    } else if current_a < -i_hyst_amps {
        -1
    } else {
        previous
    }
}

/// 三相死区补偿；`calib_converged == false` 时原样返回输入。
///
/// 只有标定收敛后，逐相电流的符号才有可靠的零位与增益，补偿才被允许生效。每相先用
/// 滞环更新 [`DeadtimeCompState::sign`]，再按 `+sign·dt_duty` 修正占空比并重新夹紧。
#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
pub fn apply_deadtime_comp(
    duty: [ClampedModulation; 3],
    phase_i: PhaseCurrent,
    cfg: DeadtimeCompConfig,
    state: &mut DeadtimeCompState,
    calib_converged: bool,
) -> [ClampedModulation; 3] {
    if !calib_converged {
        return duty;
    }

    let [prev_a, prev_b, prev_c] = state.sign;
    let [i_a, i_b, i_c] = [phase_i.a_amps, phase_i.b_amps, phase_i.c_amps];
    let signs = [
        next_sign(prev_a, i_a, cfg.i_hyst_amps),
        next_sign(prev_b, i_b, cfg.i_hyst_amps),
        next_sign(prev_c, i_c, cfg.i_hyst_amps),
    ];
    state.sign = signs;

    let [m_a, m_b, m_c] = duty;
    let [sign_a, sign_b, sign_c] = signs;
    [
        compensated_modulation(m_a, sign_a, cfg.dt_duty),
        compensated_modulation(m_b, sign_b, cfg.dt_duty),
        compensated_modulation(m_c, sign_c, cfg.dt_duty),
    ]
}

#[cfg(test)]
mod deadtime_tests {
    use super::{apply_deadtime_comp, DeadtimeCompConfig, DeadtimeCompState};
    use contracts::joint::protocol_wire::modulation_to_duty_norm;
    use contracts::motor::protocol_types::{ClampedModulation, PhaseCurrent, Q15};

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

    const CFG: DeadtimeCompConfig = DeadtimeCompConfig {
        dt_duty: 0.01,
        i_hyst_amps: 0.1,
    };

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
        let out = apply_deadtime_comp(duty, phase(1.0, -1.0, 1.0), CFG, &mut state, false);
        assert_eq!(out, duty);
        assert_eq!(state.sign, [0; 3]);
    }

    #[test]
    fn sign_follows_current_with_hysteresis() {
        let duty = [ClampedModulation::ZERO; 3];
        let mut state = DeadtimeCompState::default();

        let _ = apply_deadtime_comp(duty, phase(0.5, -0.5, 0.05), CFG, &mut state, true);
        assert_eq!(state.sign, [1, -1, 0]);

        // 回到滞环带内保持上一次符号。
        let _ = apply_deadtime_comp(duty, phase(0.05, -0.05, 0.05), CFG, &mut state, true);
        assert_eq!(state.sign, [1, -1, 0]);

        // 反向越过滞环才翻转。
        let _ = apply_deadtime_comp(duty, phase(-0.5, 0.5, -0.5), CFG, &mut state, true);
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
        let out = apply_deadtime_comp(base, phase(1.0, -1.0, 1.0), CFG, &mut state, true);
        assert_eq!(state.sign, [1, -1, 1]);
        let expected = [0.51_f64, 0.39_f64, 0.76_f64];
        let got: [f64; 3] = out.map(|m| f64::from(modulation_to_duty_norm(m)));
        for (g, e) in got.into_iter().zip(expected) {
            assert!((g - e).abs() < 1e-3, "got {g} expected {e}");
        }
        // 越界方向必须重新夹回 D_MAX 边界，不能越过类型边界。
        for m in out {
            let raw = m.get().raw();
            assert!(
                raw.abs() <= contracts::motor::protocol_types::MODULATION_MAX_RAW,
                "raw={raw}"
            );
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
        let out = apply_deadtime_comp(base, phase(-1.0, 1.0, 0.0), CFG, &mut state, true);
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
        let out = apply_deadtime_comp(base, phase(0.0, 0.0, 0.0), CFG, &mut state, true);
        assert_eq!(out, base);
    }
}

#[cfg(test)]
mod tests;
