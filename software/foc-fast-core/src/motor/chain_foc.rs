//! FOC 坐标变换：三相 ↔ αβ ↔ dq，幅值不变约定（Clarke 不乘 2/3）。

use core::f32::consts::FRAC_1_PI;

use contracts::motor::protocol_types::PhaseCurrent;

use crate::motor::service_math::INV_SQRT3;

const INV_3: f32 = 1.0 / 3.0;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AlphaBeta {
    pub alpha_amps: f32,
    pub beta_amps: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Dq {
    pub d_amps: f32,
    pub q_amps: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AlphaBetaVolts {
    pub alpha_v: f32,
    pub beta_v: f32,
}

/// 三相零和 Clarke 投影：`i_α = (2·i_a − i_b − i_c)/3`，`i_β = (i_b − i_c)/√3`；
/// 平衡三相下与 2 相公式代数等价，任意三相共模偏置 `(+c, +c, +c)` 精确零泄漏。
#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
#[inline]
pub fn clarke(currents: PhaseCurrent) -> AlphaBeta {
    AlphaBeta {
        alpha_amps: (2.0 * currents.a_amps - currents.b_amps - currents.c_amps) * INV_3,
        beta_amps: (currents.b_amps - currents.c_amps) * INV_SQRT3,
    }
}

/// 同一拍角度的 `sin`/`cos` 缓存，Park 与逆 Park 共用。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SinCos {
    pub sin: f32,
    pub cos: f32,
}

#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
pub fn park(currents: AlphaBeta, theta_rad: f32) -> Dq {
    let (sin, cos) = sin_cos(theta_rad);
    park_with(SinCos { sin, cos }, currents)
}

#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
#[inline]
pub fn park_with(frame: SinCos, currents: AlphaBeta) -> Dq {
    Dq {
        d_amps: frame.cos * currents.alpha_amps + frame.sin * currents.beta_amps,
        q_amps: frame.cos * currents.beta_amps - frame.sin * currents.alpha_amps,
    }
}

#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
pub fn inverse_park(d_v: f32, q_v: f32, theta_rad: f32) -> AlphaBetaVolts {
    let (sin, cos) = sin_cos(theta_rad);
    inverse_park_with(SinCos { sin, cos }, d_v, q_v)
}

#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
#[inline]
pub fn inverse_park_with(frame: SinCos, d_v: f32, q_v: f32) -> AlphaBetaVolts {
    AlphaBetaVolts {
        alpha_v: frame.cos * d_v - frame.sin * q_v,
        beta_v: frame.sin * d_v + frame.cos * q_v,
    }
}

/// 抛物线近似 `sin`/`cos`，最大绝对误差 0.002；`floor` 用截断加一步修正替代。
#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
#[inline]
pub fn sin_cos(theta_rad: f32) -> (f32, f32) {
    let v = theta_rad * (FRAC_1_PI / 2.0);
    let base = floor_f32(v);
    let cos_floor = if v - base >= 0.75 { base + 1.0 } else { base };
    (cos_poly(v - 0.5 - base), cos_poly(v - 0.25 - cos_floor))
}

#[inline]
fn cos_poly(mut value: f32) -> f32 {
    value *= 16.0 * (value.abs() - 0.5);
    value + 0.225 * value * (value.abs() - 1.0)
}

fn floor_f32(x: f32) -> f32 {
    let truncated = x as i32 as f32;
    if truncated > x {
        truncated - 1.0
    } else {
        truncated
    }
}

#[cfg(test)]
mod tests;
