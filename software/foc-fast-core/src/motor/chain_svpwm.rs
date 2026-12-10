//! 空间矢量调制：αβ 调制量 → 三相占空比；几何扇区 + 中心对齐零矢量。

use contracts::motor::config_hw as hw;
use contracts::motor::protocol_types::{ClampedModulation, PhaseCurrent, Q15};

use crate::motor::service_math::INV_SQRT3;

/// 6 个扇区，编号与源实现 1–6 一致。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sector {
    S1,
    S2,
    S3,
    S4,
    S5,
    S6,
}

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

const TWO_BY_SQRT3: f32 = 2.0 * INV_SQRT3;

/// αβ 调制量 → 三相调制量；比较值夹到 `ARR·D_MAX`，`Q15` 量化由 `ClampedModulation` 唯一完成。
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

/// `m = 1.5·v/vbus`；母线非法返回 `None`。
#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
pub fn normalize_volts(alpha_v: f32, beta_v: f32, vbus_v: f32) -> Option<(f32, f32)> {
    if vbus_v <= 0.0 || !vbus_v.is_finite() {
        return None;
    }
    normalize_volts_with_inv(alpha_v, beta_v, 1.0 / vbus_v)
}

/// 已缓存 `1/vbus` 的归一化入口：20 kHz 环只做乘法。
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

/// 死区补偿参数：占空比修正量与电流滞环阈值。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DeadtimeCompConfig {
    pub dt_duty: f32,
    pub i_hyst_amps: f32,
}

impl DeadtimeCompConfig {
    pub const fn from_timing(t_dead_s: f32, t_pwm_s: f32, i_hyst_amps: f32) -> Self {
        Self {
            dt_duty: t_dead_s / t_pwm_s,
            i_hyst_amps,
        }
    }
}

/// 逐相电流符号状态：`+1`/`-1` 已建立方向，`0` 未越滞环。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DeadtimeCompState {
    pub sign: [i8; 3],
}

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

/// 三相死区补偿；标定未收敛时原样返回。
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
mod tests;
