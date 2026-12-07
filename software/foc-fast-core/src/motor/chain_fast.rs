//! 20 kHz 快环纯状态转移入口：`Sense → Clarke → Park → CurrentLoop → InvPark → SVPWM`。
//!
//! 函数签名仅接受原始 ADC 码、电角度、电角速度、目标 `i_dq` 与母线电压，
//! 仅输出夹紧后的三相调制量与观测电流/电压。不接收任何外设句柄、校准对象或日志通道。

use contracts::motor::protocol_safety::ActiveCalibration;
use contracts::motor::protocol_types::{ClampedModulation, DqTarget, DqVolts};

use crate::motor::chain_current::{CurrentLoop, MotorParams};
use crate::motor::chain_foc::{clarke, inverse_park_with, park_with, sin_cos, Dq, SinCos};
use crate::motor::chain_sense::{currents, SenseParams};
use crate::motor::chain_svpwm::{
    apply_deadtime_comp, normalize_volts_with_inv, space_vector_pwm, DeadtimeCompConfig,
    DeadtimeCompState,
};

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
    calib_converged: bool,
    deadtime: DeadtimeCompState,
}

impl FastLoop {
    /// 用已验证的采样标定参数、电机参数与带宽构造快环状态机。
    pub fn new(sense: SenseParams, motor: MotorParams, bandwidth_rad_s: f32) -> Option<Self> {
        let current = CurrentLoop::new(motor, bandwidth_rad_s)?;
        Some(Self {
            sense,
            current,
            calib_converged: false,
            deadtime: DeadtimeCompState::default(),
        })
    }

    /// 清零内部 PI 积分器。
    pub fn reset(&mut self) {
        self.current.reset();
    }

    /// 更新采样零位/标度参数（例如低优先级标定完成后通过快照同步）。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    pub fn set_sense(&mut self, sense: SenseParams) {
        self.sense = sense;
    }

    /// 用已发布标定快照同时更新采样参数与收敛标志。
    ///
    /// 只有 `generation > 0` 且 CRC 自洽的快照才算收敛；死区补偿严格以该标志为门。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    pub fn set_calibration(&mut self, cal: &ActiveCalibration) {
        self.sense = SenseParams::from_active_calibration(cal);
        self.calib_converged = cal.generation > 0 && cal.is_valid();
    }

    /// 标定是否已收敛到可用快照。
    pub fn calib_converged(&self) -> bool {
        self.calib_converged
    }

    /// 当前采样归算参数（值语义快照）。
    pub fn sense(&self) -> SenseParams {
        self.sense
    }

    /// 执行一拍纯 FOC 状态转移；输入非法或母线归一化失败时清积分并返回 `None`。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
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

    /// 同 [`Self::step`]，但在标定收敛后叠加三相死区补偿。
    ///
    /// 补偿状态在 `FastLoop` 内跨拍保持；未收敛时 [`apply_deadtime_comp`] 原样返回占空比。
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
mod calibration_tests {
    use super::{FastInput, FastLoop};
    use crate::motor::chain_current::MotorParams;
    use crate::motor::chain_sense::SenseParams;
    use crate::motor::chain_svpwm::DeadtimeCompConfig;
    use contracts::motor::protocol_safety::ActiveCalibration;
    use contracts::motor::protocol_types::DqTarget;

    const MOTOR: MotorParams = MotorParams {
        r_ohm: 0.1,
        ld_h: 1e-4,
        lq_h: 1e-4,
        flux_wb: 0.01,
    };

    fn fast_loop() -> FastLoop {
        let Some(loop_) = FastLoop::new(SenseParams::nominal(), MOTOR, 1000.0) else {
            panic!("valid motor params rejected");
        };
        loop_
    }

    fn input() -> FastInput {
        FastInput {
            code: [2_600, 1_500, 2_000],
            theta_e_rad: 0.3,
            omega_e_rad_s: 1.0,
            target: DqTarget {
                d_amps: 0.0,
                q_amps: 1.0,
            },
            vbus_v: 24.0,
            inv_vbus: 1.0 / 24.0,
            dt_s: 50e-6,
        }
    }

    const CFG: DeadtimeCompConfig = DeadtimeCompConfig {
        dt_duty: 0.01,
        i_hyst_amps: 0.01,
    };

    #[test]
    fn fresh_loop_is_unconverged_and_keeps_nominal_sense() {
        let loop_ = fast_loop();
        assert!(!loop_.calib_converged());
        assert_eq!(loop_.sense(), SenseParams::nominal());
    }

    #[test]
    fn calibration_convergence_requires_generation_and_valid_crc() {
        let mut loop_ = fast_loop();

        let generation_zero = ActiveCalibration::new(0, [1.0, 1.0, 1.0], [2_048.0; 3]);
        loop_.set_calibration(&generation_zero);
        assert!(!loop_.calib_converged());

        let published = ActiveCalibration::new(7, [1.02, 0.99, 0.99], [2_050.0, 2_046.0, 2_048.0]);
        loop_.set_calibration(&published);
        assert!(loop_.calib_converged());
        let sense = loop_.sense();
        assert_eq!(sense.offset_code, published.offset_lsb);
        assert_eq!(sense.gain, published.gain);

        let mut tampered = published;
        tampered.crc ^= 1;
        loop_.set_calibration(&tampered);
        assert!(!loop_.calib_converged());
    }

    #[test]
    fn deadtime_gate_holds_until_calibration_converges() {
        let mut plain = fast_loop();
        let mut compensated = fast_loop();
        let baseline = plain.step(input());
        let gated = compensated.step_with_deadtime(input(), CFG);
        assert_eq!(baseline, gated);

        compensated.set_calibration(&ActiveCalibration::new(1, [1.0; 3], [2_048.0; 3]));
        let compensated_out = compensated.step_with_deadtime(input(), CFG);
        let plain_out = plain.step(input());
        assert_ne!(compensated_out, plain_out);
    }
}

#[cfg(test)]
mod tests;
