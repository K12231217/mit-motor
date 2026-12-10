//! 20 kHz 快环纯状态转移：`Sense → Clarke → Park → CurrentLoop → InvPark → SVPWM`。

use core::f32::consts::FRAC_PI_2;

use contracts::motor::protocol_safety::ActiveCalibration;
use contracts::motor::protocol_types::{ClampedModulation, DqTarget, DqVolts};

use crate::motor::chain_current::{CurrentLoop, MotorParams};
use crate::motor::chain_foc::{clarke, inverse_park_with, park_with, sin_cos, Dq, SinCos};
use crate::motor::chain_sense::{currents, SenseParams};
use crate::motor::chain_svpwm::{
    apply_deadtime_comp, normalize_volts_with_inv, space_vector_pwm, DeadtimeCompConfig,
    DeadtimeCompState,
};
use crate::motor::service_math::clamp_symmetric;

/// 20 kHz 单拍纯输入快照。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FastInput {
    pub code: [u16; 3],
    pub theta_e_rad: f32,
    pub omega_e_rad_s: f32,
    pub target: DqTarget,
    pub vbus_v: f32,
    /// 预计算 `1.0 / vbus_v`，热路径不做除法。
    pub inv_vbus: f32,
    pub dt_s: f32,
}

/// 20 kHz 单拍纯输出。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FastOutput {
    pub duty: [ClampedModulation; 3],
    pub i_dq: Dq,
    pub v_dq: DqVolts,
}

/// 输出角超前补偿：逆 Park 使用 `theta_e + omega_e·delay_s`。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AngleLeadConfig {
    pub enabled: bool,
    pub delay_s: f32,
}

impl AngleLeadConfig {
    pub const DISABLED: Self = Self {
        enabled: false,
        delay_s: 0.0,
    };
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FastLoop {
    sense: SenseParams,
    current: CurrentLoop,
    calib_converged: bool,
    deadtime: DeadtimeCompState,
    angle_lead: AngleLeadConfig,
}

impl FastLoop {
    pub fn new(sense: SenseParams, motor: MotorParams, bandwidth_rad_s: f32) -> Option<Self> {
        let current = CurrentLoop::new(motor, bandwidth_rad_s)?;
        Some(Self {
            sense,
            current,
            calib_converged: false,
            deadtime: DeadtimeCompState::default(),
            angle_lead: AngleLeadConfig::DISABLED,
        })
    }
    pub fn reset(&mut self) {
        self.current.reset();
    }
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    pub fn set_angle_lead(&mut self, cfg: AngleLeadConfig) {
        self.angle_lead = cfg;
    }
    pub fn angle_lead(&self) -> AngleLeadConfig {
        self.angle_lead
    }
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    pub fn set_sense(&mut self, sense: SenseParams) {
        self.sense = sense;
    }
    /// 只有 `generation > 0` 且 CRC 自洽的快照才算收敛；死区补偿以该标志为门。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    pub fn set_calibration(&mut self, cal: &ActiveCalibration) {
        self.sense = SenseParams::from_active_calibration(cal);
        self.calib_converged = cal.generation > 0 && cal.is_valid();
    }
    pub fn calib_converged(&self) -> bool {
        self.calib_converged
    }
    pub fn sense(&self) -> SenseParams {
        self.sense
    }
    /// 自行计算本拍 `sin_cos`，再转调 [`Self::step_with_frame`]。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline]
    pub fn step(&mut self, input: FastInput) -> Option<FastOutput> {
        let (sin, cos) = sin_cos(input.theta_e_rad);
        self.step_with_frame(input, SinCos { sin, cos })
    }
    /// 复用调用方预算好（ADC 转换窗内）的同拍 `SinCos`；数学序列与 [`Self::step`] 逐位一致。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline]
    pub fn step_with_frame(&mut self, input: FastInput, frame: SinCos) -> Option<FastOutput> {
        let phase_i = currents(&self.sense, input.code);
        let i_ab = clarke(phase_i);
        let i_dq = park_with(frame, i_ab);
        let v_dq = self.current.current_loop(
            i_dq,
            input.target,
            input.omega_e_rad_s,
            input.vbus_v,
            input.dt_s,
        );
        // `InvPark(θ + δ)·v == InvPark(θ)·R(δ)·v`：超前角折成 dq 电压旋转。
        let delay_s = self.angle_lead.delay_s;
        let (vd_rot, vq_rot) = if self.angle_lead.enabled
            && delay_s.is_finite()
            && delay_s > 0.0
            && input.omega_e_rad_s.is_finite()
        {
            let delta = clamp_symmetric(input.omega_e_rad_s * delay_s, FRAC_PI_2);
            Self::lead_rotation(v_dq.d_v, v_dq.q_v, delta)
        } else {
            (v_dq.d_v, v_dq.q_v)
        };
        let v_ab = inverse_park_with(frame, vd_rot, vq_rot);
        let Some((m_alpha, m_beta)) =
            normalize_volts_with_inv(v_ab.alpha_v, v_ab.beta_v, input.inv_vbus)
        else {
            self.current.reset();
            return None;
        };
        let duty = space_vector_pwm(m_alpha, m_beta);
        Some(FastOutput { duty, i_dq, v_dq })
    }
    /// 7/6 阶 Taylor 旋转；`delta` 已夹到 `[-π/2, π/2]`。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(always)]
    fn lead_rotation(v_d_v: f32, v_q_v: f32, delta: f32) -> (f32, f32) {
        let d2 = delta * delta;
        let sin_delta = delta * (1.0 + d2 * (-1.0 / 6.0 + d2 * (1.0 / 120.0 - d2 / 5040.0)));
        let cos_delta = 1.0 + d2 * (-0.5 + d2 * (1.0 / 24.0 - d2 / 720.0));
        (
            v_d_v * cos_delta - v_q_v * sin_delta,
            v_d_v * sin_delta + v_q_v * cos_delta,
        )
    }
    /// 标定收敛后叠加三相死区补偿。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline]
    pub fn step_with_deadtime(
        &mut self,
        input: FastInput,
        dt_cfg: DeadtimeCompConfig,
    ) -> Option<FastOutput> {
        let mut output = self.step(input)?;
        let phase_i = currents(&self.sense, input.code);
        output.duty = apply_deadtime_comp(
            output.duty,
            phase_i,
            dt_cfg,
            &mut self.deadtime,
            self.calib_converged,
        );
        Some(output)
    }
}

#[cfg(test)]
mod tests;
