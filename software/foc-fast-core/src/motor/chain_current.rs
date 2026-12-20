//! dq 电流环：PI + 交叉解耦 + 反电势前馈 + d 轴优先电压圆限幅。

use contracts::motor::config_hw as hw;
use contracts::motor::protocol_types::{DqTarget, DqVolts};

use crate::motor::chain_foc::Dq;
use crate::motor::chain_pid::Pi;
use crate::motor::service_math::{clamp_symmetric, sqrt_f32, INV_SQRT3};

/// 电机本体参数，单位进字段名。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C)]
pub struct MotorParams {
    pub r_ohm: f32,
    pub ld_h: f32,
    pub lq_h: f32,
    pub flux_wb: f32,
}

impl MotorParams {
    pub fn is_valid(&self) -> bool {
        self.r_ohm.is_finite()
            && self.ld_h.is_finite()
            && self.lq_h.is_finite()
            && self.flux_wb.is_finite()
            && self.r_ohm > 0.0
            && self.ld_h > 0.0
            && self.lq_h > 0.0
            && self.flux_wb >= 0.0
    }
}

/// `|v|/vbus` 的线性区上界：`(2·D_MAX − 1)/√3`。
const MAX_VOLTS_PER_VBUS: f32 = (2.0 * hw::D_MAX - 1.0) * INV_SQRT3;

const _: () = assert!(hw::D_MAX > 0.5);
const _: () = assert!(MAX_VOLTS_PER_VBUS > 0.0);

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurrentLoop {
    params: MotorParams,
    pi_d: Pi,
    pi_q: Pi,
}

impl CurrentLoop {
    pub fn new(params: MotorParams, bandwidth_rad_s: f32) -> Option<Self> {
        if !params.is_valid() || !bandwidth_rad_s.is_finite() || bandwidth_rad_s <= 0.0 {
            return None;
        }
        let ki = params.r_ohm * bandwidth_rad_s;
        Some(Self {
            params,
            pi_d: Pi::new(params.ld_h * bandwidth_rad_s, ki, f32::INFINITY),
            pi_q: Pi::new(params.lq_h * bandwidth_rad_s, ki, f32::INFINITY),
        })
    }
    pub fn reset(&mut self) {
        self.pi_d.reset();
        self.pi_q.reset();
    }
    /// 带速接管：按实测 dq 电压反推两个积分器；输入非法时清积分并返回 `false`。
    pub fn preload_from_measured(
        &mut self,
        measured: DqVolts,
        i_dq: Dq,
        target: DqTarget,
        omega_e_rad_s: f32,
    ) -> bool {
        let valid = measured.d_v.is_finite()
            && measured.q_v.is_finite()
            && i_dq.d_amps.is_finite()
            && i_dq.q_amps.is_finite()
            && target.d_amps.is_finite()
            && target.q_amps.is_finite()
            && omega_e_rad_s.is_finite();
        if !valid {
            self.reset();
            return false;
        }
        let dec_vd = i_dq.q_amps * omega_e_rad_s * self.params.lq_h;
        let dec_vq = i_dq.d_amps * omega_e_rad_s * self.params.ld_h;
        let dec_bemf = omega_e_rad_s * self.params.flux_wb;
        let pi_d_v = measured.d_v + dec_vd;
        let pi_q_v = measured.q_v - dec_vq - dec_bemf;
        if !pi_d_v.is_finite() || !pi_q_v.is_finite() {
            self.reset();
            return false;
        }
        self.pi_d
            .back_calculate_integral(pi_d_v, target.d_amps - i_dq.d_amps);
        self.pi_q
            .back_calculate_integral(pi_q_v, target.q_amps - i_dq.q_amps);
        true
    }
    /// 一拍电流环：PI → 解耦 → 反电势前馈 → 电压圆限幅 → 积分器反算。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline]
    pub fn current_loop(
        &mut self,
        i_dq: Dq,
        target: DqTarget,
        omega_e_rad_s: f32,
        vbus_v: f32,
        dt_s: f32,
    ) -> DqVolts {
        if !inputs_valid(i_dq, target, omega_e_rad_s, vbus_v, dt_s) {
            self.reset();
            return DqVolts::ZERO;
        }
        let max_v_mag = MAX_VOLTS_PER_VBUS * vbus_v;
        let prev_id = self.pi_d.integral_v();
        let prev_iq = self.pi_q.integral_v();
        let pi_d = self.pi_d.update_with_p(target.d_amps, i_dq.d_amps, dt_s);
        let pi_q = self.pi_q.update_with_p(target.q_amps, i_dq.q_amps, dt_s);
        // 与 VESC 同号：vd -= iq·ωe·Lq，vq += id·ωe·Ld + ωe·ψm。
        let dec_vd = i_dq.q_amps * omega_e_rad_s * self.params.lq_h;
        let dec_vq = i_dq.d_amps * omega_e_rad_s * self.params.ld_h;
        let dec_bemf = omega_e_rad_s * self.params.flux_wb;
        let vd_unclamped = pi_d.voltage_v - dec_vd;
        let vq_unclamped = pi_q.voltage_v + dec_vq + dec_bemf;
        if !vd_unclamped.is_finite() || !vq_unclamped.is_finite() {
            self.reset();
            return DqVolts::ZERO;
        }
        // d 轴优先：先把 vd 夹到 max_v_mag，再用剩余长度夹 vq。
        let vd_v = clamp_symmetric(vd_unclamped, max_v_mag);
        let remaining_v2 = max_v_mag * max_v_mag - vd_v * vd_v;
        let vq_v = if vq_unclamped * vq_unclamped <= remaining_v2 {
            vq_unclamped
        } else {
            clamp_vq_saturated(vq_unclamped, remaining_v2)
        };
        self.pi_d.clamp_back_calc(
            vd_v,
            vd_unclamped,
            vd_v + dec_vd,
            pi_d.proportional_v,
            prev_id,
        );
        self.pi_q.clamp_back_calc(
            vq_v,
            vq_unclamped,
            vq_v - dec_vq - dec_bemf,
            pi_q.proportional_v,
            prev_iq,
        );
        DqVolts {
            d_v: vd_v,
            q_v: vq_v,
        }
    }
}

/// q 轴装不下时才进冷段，避免污染热路径 I-cache。
#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
#[cold]
#[inline(never)]
fn clamp_vq_saturated(vq_unclamped: f32, remaining_v2: f32) -> f32 {
    let max_vq = if remaining_v2 > 0.0 {
        sqrt_f32(remaining_v2)
    } else {
        0.0
    };
    clamp_symmetric(vq_unclamped, max_vq)
}

#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
fn inputs_valid(i_dq: Dq, target: DqTarget, omega_e_rad_s: f32, vbus_v: f32, dt_s: f32) -> bool {
    i_dq.d_amps.is_finite()
        && i_dq.q_amps.is_finite()
        && target.d_amps.is_finite()
        && target.q_amps.is_finite()
        && omega_e_rad_s.is_finite()
        && vbus_v.is_finite()
        && vbus_v > 0.0
        && dt_s.is_finite()
        && dt_s > 0.0
}

#[cfg(test)]
mod tests;
