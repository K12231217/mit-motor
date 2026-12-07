//! dq 电流环：PI + 交叉解耦 + 反电势前馈 + d 轴优先电压圆限幅。
//!
//! 输入是 Park 变换后的**未滤波** `i_dq`（[`crate::motor::chain_foc::park`]），输出是逆 Park 之前的
//! [`DqVolts`]。不碰寄存器、不读时钟、无全局状态；`dt` 与母线电压由调用方逐拍传入。
//!
//! 增益按 VESC `conf_general_calc_apply_foc_cc_kp_ki_gain()` 的口径整定：
//! `kp_d = Ld·BW`、`kp_q = Lq·BW`、`ki = R·BW`。
//! 两个轴的电感不同，因此各用一个 [`Pi`]。
//!
//! # 边界
//!
//! 每次 [`CurrentLoop::current_loop`] 只在入口做一次有限性检查、在出口做一次电压圆
//! 限幅，并通过 [`Pi::back_calculate_integral`] 把积分器反算回该边界。热路径不接受
//! `NaN`/`±∞`：任一输入异常即清积分并返回 [`DqVolts::ZERO`]，由调用方按故障处理。

use contracts::motor::config_hw as hw;
use contracts::motor::protocol_types::{DqTarget, DqVolts};

use crate::motor::chain_foc::Dq;
use crate::motor::chain_pid::Pi;
use crate::motor::service_math::{sqrt_f32, INV_SQRT3};

/// 电机本体参数，单位进字段名（PRE-06）。
///
/// 只被电流环消费，因此放在算法层，不占契约层的线协议事实表。本期不做在线辨识：
/// 数值由离线 LCR 表/示波器实测后，经应用层配置传入。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C)]
pub struct MotorParams {
    /// 定子相电阻，欧姆。
    pub r_ohm: f32,
    /// d 轴电感，亨利。
    pub ld_h: f32,
    /// q 轴电感，亨利。
    pub lq_h: f32,
    /// 永磁磁链，韦伯。
    pub flux_wb: f32,
}

impl MotorParams {
    /// 是否可用于电流环：全部有限，且 `R > 0`、`Ld > 0`、`Lq > 0`、`ψ ≥ 0`。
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

/// `max_v_mag / vbus`：SVPWM 线性区内切圆半径，编译期折成常数。
///
/// `normalize_volts` 输出 `m = 1.5·v/vbus`；SVPWM 逐相占空比为
/// `0.5 + (|m|/√3)·cos(·)`，线性区要求相占空比 ≤ `D_MAX`，故
/// `|v|/vbus ≤ (2·D_MAX − 1)/√3`（`D_MAX = 0.80` 时为 0.3464）。
const MAX_VOLTS_PER_VBUS: f32 = (2.0 * hw::D_MAX - 1.0) * INV_SQRT3;

const _: () = assert!(hw::D_MAX > 0.5);
const _: () = assert!(MAX_VOLTS_PER_VBUS > 0.0);

/// 一台电机的 dq 电流环状态。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurrentLoop {
    params: MotorParams,
    pi_d: Pi,
    pi_q: Pi,
}

impl CurrentLoop {
    /// 用离线实测的电机参数与带宽构造。
    ///
    /// `bandwidth_rad_s` 必须有限且大于 0；参数不满足 [`MotorParams::is_valid`] 时返回
    /// `None`，由调用方进配置故障，不用默认值静默运行。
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

    /// 清零两个积分器。切模式、清故障、重新使能前必须调用。
    pub fn reset(&mut self) {
        self.pi_d.reset();
        self.pi_q.reset();
    }

    /// 带速接管：把积分器预置到“实测电压对应的 PI 输出”。
    ///
    /// `measured` 是重新使能前逆变器已经施加的 dq 电压（解耦与 BEMF 已包含在内）。
    /// 按 `pi = v_total ± 解耦项` 反推，再用当前 `i_dq`/`target` 反算积分器；这样下一拍
    /// 不会因为积分从 0 爬升而产生电流尖峰。输入非法时清积分并返回 `false`。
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

    /// 一拍电流环：`i_dq` 与目标 → `DqVolts`。
    ///
    /// 控制律顺序固定：PI → 交叉解耦 → 反电势前馈 → 电压圆限幅 → 积分器反算。
    /// `omega_e_rad_s` 是电角速度（`[INFERENCE]` 由编码器/观测器提供），`vbus_v` 必须
    /// 为正且有限。输入非法时清零积分并返回零电压。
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
        // 线性区（多数拍）不调 sqrt：q 轴装得下就原样通过。
        let vq_v = if vq_unclamped * vq_unclamped <= remaining_v2 {
            vq_unclamped
        } else {
            clamp_vq_saturated(vq_unclamped, remaining_v2)
        };

        // 反算到 PI 输出侧：总电压 = pi - dec_vd，或 pi + dec_vq + dec_bemf。
        self.pi_d
            .back_calculate_integral_from_p(vd_v + dec_vd, pi_d.proportional_v);
        self.pi_q
            .back_calculate_integral_from_p(vq_v - dec_vq - dec_bemf, pi_q.proportional_v);

        DqVolts {
            d_v: vd_v,
            q_v: vq_v,
        }
    }
}

/// 饱和分支：只有 q 轴装不下时才进来，放在冷段避免污染热路径 I-cache。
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

/// 无 panic 对称夹紧：`f32::clamp` 在无法静态证明上下界非 NaN 时会生成 `do_panic` 分支。
#[inline]
fn clamp_symmetric(x: f32, limit: f32) -> f32 {
    if x > limit {
        limit
    } else if x < -limit {
        -limit
    } else {
        x
    }
}

/// 入口唯一一次有限性检查。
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
