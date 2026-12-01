//! 20 kHz 快环纯状态转移入口：`Sense → Clarke → Park → CurrentLoop → InvPark → SVPWM`。
//!
//! 函数签名仅接受原始 ADC 码、电角度、电角速度、目标 `i_dq` 与母线电压，
//! 仅输出夹紧后的三相调制量与观测电流/电压。不接收任何外设句柄、校准对象或日志通道。

use contracts::motor::protocol_types::{ClampedModulation, DqTarget, DqVolts};

use crate::motor::chain_current::{CurrentLoop, MotorParams};
use crate::motor::chain_foc::{clarke, inverse_park_with, park_with, sin_cos, Dq, SinCos};
use crate::motor::chain_sense::{currents, SenseParams};
use crate::motor::chain_svpwm::{normalize_volts_with_inv, space_vector_pwm};

/// 20 kHz 单拍纯输入快照（值语义，无外设/无校准句柄）。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FastInput {
    /// 三相 12 bit 原始 ADC 码，顺序 A/B/C。
    pub code: [u16; 3],
    /// 电角度，单位 rad。
    pub theta_e_rad: f32,
    /// 电角速度，单位 rad/s。
    pub omega_e_rad_s: f32,
    /// 目标 dq 电流，单位 A。
    pub target: DqTarget,
    /// 母线电压，单位 V。
    pub vbus_v: f32,
    /// 预计算 `1.0 / vbus_v`，避免 20 kHz 热路径重复除法。
    pub inv_vbus: f32,
    /// 采样周期，单位 s。
    pub dt_s: f32,
}

/// 20 kHz 单拍纯输出。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FastOutput {
    /// 夹紧到 `D_MAX` 内的三相调制量（顺序 A/B/C）。
    pub duty: [ClampedModulation; 3],
    /// 本拍 Park 电流，单位 A。
    pub i_dq: Dq,
    /// 本拍限幅后的 dq 电压，单位 V。
    pub v_dq: DqVolts,
}

/// 20 kHz 快环纯状态机（唯一持有 [`CurrentLoop`] 与 [`SenseParams`]）。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FastLoop {
    sense: SenseParams,
    current: CurrentLoop,
}

impl FastLoop {
    /// 用已验证的采样标定参数、电机参数与带宽构造快环状态机。
    pub fn new(sense: SenseParams, motor: MotorParams, bandwidth_rad_s: f32) -> Option<Self> {
        let current = CurrentLoop::new(motor, bandwidth_rad_s)?;
        Some(Self { sense, current })
    }

    /// 清零内部 PI 积分器。
    pub fn reset(&mut self) {
        self.current.reset();
    }

    /// 更新采样零位/标度参数（例如低优先级标定完成后通过快照同步）。
    pub fn set_sense(&mut self, sense: SenseParams) {
        self.sense = sense;
    }

    /// 执行一拍纯 FOC 状态转移；输入非法或母线归一化失败时清积分并返回 `None`。
    #[inline]
    pub fn step(&mut self, input: FastInput) -> Option<FastOutput> {
        let phase_i = currents(&self.sense, input.code);
        let i_ab = clarke(phase_i);
        let (sin, cos) = sin_cos(input.theta_e_rad);
        let frame = SinCos { sin, cos };
        let i_dq = park_with(frame, i_ab);
        let v_dq = self.current.current_loop(
            i_dq,
            input.target,
            input.omega_e_rad_s,
            input.vbus_v,
            input.dt_s,
        );
        let v_ab = inverse_park_with(frame, v_dq.d_v, v_dq.q_v);
        let (m_alpha, m_beta) =
            normalize_volts_with_inv(v_ab.alpha_v, v_ab.beta_v, input.inv_vbus)?;
        let duty = space_vector_pwm(m_alpha, m_beta);
        Some(FastOutput { duty, i_dq, v_dq })
    }
}

#[cfg(test)]
mod tests;
