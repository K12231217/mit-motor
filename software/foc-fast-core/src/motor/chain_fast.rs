//! 20 kHz 快环纯状态转移入口：`Sense → Clarke → Park → CurrentLoop → InvPark → SVPWM`。
//!
//! 函数签名仅接受原始 ADC 码、电角度、电角速度、目标 `i_dq` 与母线电压，
//! 仅输出夹紧后的三相调制量与观测电流/电压。不接收任何外设句柄、校准对象或日志通道。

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

/// 输出角超前补偿配置：逆 Park 使用 `theta_e + omega_e * delay_s`。
///
/// `delay_s` 是「电流采样时刻到电压真正施加」的等效延时（ADC 转换窗 + PWM 更新），
/// 量级 25–100 µs。默认 [`Self::DISABLED`]：关闭时热路径与基线逐位一致。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AngleLeadConfig {
    /// 是否启用超前补偿；`false` 时逆 Park 直接复用测量角缓存。
    pub enabled: bool,
    /// 等效输出延时，单位 s；`<= 0` 或非有限值按零超前处理。
    pub delay_s: f32,
}

impl AngleLeadConfig {
    /// 关闭超前补偿（默认值）：逆 Park 与基线逐位一致。
    pub const DISABLED: Self = Self {
        enabled: false,
        delay_s: 0.0,
    };
}

/// 20 kHz 快环纯状态机（唯一持有 [`CurrentLoop`] 与 [`SenseParams`]）。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FastLoop {
    sense: SenseParams,
    current: CurrentLoop,
    calib_converged: bool,
    deadtime: DeadtimeCompState,
    angle_lead: AngleLeadConfig,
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
            angle_lead: AngleLeadConfig::DISABLED,
        })
    }

    /// 清零内部 PI 积分器。
    pub fn reset(&mut self) {
        self.current.reset();
    }

    /// 启用/关闭输出角超前补偿；关闭时逆 Park 与基线逐位一致。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    pub fn set_angle_lead(&mut self, cfg: AngleLeadConfig) {
        self.angle_lead = cfg;
    }

    /// 当前输出角超前补偿配置。
    pub fn angle_lead(&self) -> AngleLeadConfig {
        self.angle_lead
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
    ///
    /// 保持旧入口语义：自己算一次 `sin_cos`，再转调 [`Self::step_with_frame`]。
    /// 20 kHz ISR 走 `step_with_frame`，把这一步的 `sin_cos` 提前到 ADC 转换窗里。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline]
    pub fn step(&mut self, input: FastInput) -> Option<FastOutput> {
        let (sin, cos) = sin_cos(input.theta_e_rad);
        self.step_with_frame(input, SinCos { sin, cos })
    }

    /// 同 [`Self::step`]，但复用调用方预算好的同拍 `SinCos`。
    ///
    /// TIM1 TRGO 触发 ADC 注入转换后要等 ~592 cycles 才拿到样本；ISR 在这段
    /// ADC 硬件转换窗里先算 `sin_cos(theta_e)`，把多项式从串行等待里挪走。
    /// 本函数是真正的状态转移，数学序列与 [`Self::step`] 逐位一致。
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
        // `InvPark(theta + delta) · v == InvPark(theta) · R(delta) · v`：把超前角
        // 折成 dq 电压旋转，逆 Park 仍只用测量帧 `frame`，完全不读 `input.theta_e_rad`。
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
            // `step`/`step_with_frame` 的契约：归一化失败要清积分再返回 `None`。
            self.current.reset();
            return None;
        };
        let duty = space_vector_pwm(m_alpha, m_beta);
        Some(FastOutput { duty, i_dq, v_dq })
    }

    /// 用超前角 `delta` 旋转 dq 电压：`(vd·c − vq·s, vd·s + vq·c)`。
    ///
    /// `delta` 已被调用方夹到 `[-π/2, π/2]`，因此用无 `floor`、无 `sin_cos` 调用的
    /// 7/6 阶 Taylor 多项式：`[-π/2, π/2]` 上 `|Δsin| ≤ 1.6e-4`、`|Δcos| ≤ 8.9e-4`，
    /// `|delta| ≤ 0.5 rad`（实际 20 kHz 延时）时 `< 1e-7`。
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
mod frame_tests {
    use super::{FastInput, FastLoop, FastOutput};
    use crate::motor::chain_current::MotorParams;
    use crate::motor::chain_foc::{sin_cos, SinCos};
    use crate::motor::chain_sense::SenseParams;
    use contracts::motor::protocol_types::DqTarget;

    const MOTOR: MotorParams = MotorParams {
        r_ohm: 0.1,
        ld_h: 1e-4,
        lq_h: 1e-4,
        flux_wb: 0.01,
    };

    fn new_loop() -> FastLoop {
        let Some(loop_) = FastLoop::new(SenseParams::nominal(), MOTOR, 1000.0) else {
            panic!("valid motor params rejected");
        };
        loop_
    }

    /// 逐位比较一拍输出：`f32` 用 `to_bits`，调制量用 `Q15` 原始码。
    fn assert_bit_exact(plain: Option<FastOutput>, framed: Option<FastOutput>) {
        match (plain, framed) {
            (None, None) => {}
            (Some(p), Some(f)) => {
                for (pd, fd) in p.duty.iter().zip(f.duty.iter()) {
                    assert_eq!(pd.get().raw(), fd.get().raw());
                }
                assert_eq!(p.i_dq.d_amps.to_bits(), f.i_dq.d_amps.to_bits());
                assert_eq!(p.i_dq.q_amps.to_bits(), f.i_dq.q_amps.to_bits());
                assert_eq!(p.v_dq.d_v.to_bits(), f.v_dq.d_v.to_bits());
                assert_eq!(p.v_dq.q_v.to_bits(), f.v_dq.q_v.to_bits());
            }
            _ => panic!("step / step_with_frame returned different Some-ness"),
        }
    }

    /// 同一 `SinCos` 直传必须与 `step` 内部自算的逐位一致，覆盖多角度与连续多拍。
    #[test]
    fn step_with_frame_is_bit_exact_with_step() {
        let thetas = [0.0f32, 0.3, -0.7, 1.9, 6.0, 12.5, -31.0];
        for &theta in &thetas {
            let mut plain = new_loop();
            let mut framed = new_loop();
            for tick in 0u16..8 {
                let code = [
                    2_048u16.wrapping_add(tick.wrapping_mul(37)),
                    2_048u16.wrapping_sub(tick.wrapping_mul(53)),
                    2_048u16.wrapping_add(tick.wrapping_mul(11)),
                ];
                let input = FastInput {
                    code,
                    theta_e_rad: theta,
                    omega_e_rad_s: 1.0,
                    target: DqTarget {
                        d_amps: 0.0,
                        q_amps: 1.0,
                    },
                    vbus_v: 24.0,
                    inv_vbus: 1.0 / 24.0,
                    dt_s: 50e-6,
                };
                let (sin, cos) = sin_cos(theta);
                assert_bit_exact(
                    plain.step(input),
                    framed.step_with_frame(input, SinCos { sin, cos }),
                );
            }
        }
    }
}

#[cfg(test)]
mod angle_lead_tests {
    use core::f32::consts::FRAC_PI_2;

    use super::{AngleLeadConfig, FastInput, FastLoop, FastOutput};
    use crate::motor::chain_current::MotorParams;
    use crate::motor::chain_foc::{inverse_park_with, sin_cos, SinCos};
    use crate::motor::chain_sense::SenseParams;
    use crate::motor::chain_svpwm::{
        normalize_volts_with_inv, space_vector_pwm, DeadtimeCompConfig,
    };
    use contracts::motor::protocol_types::DqTarget;

    const MOTOR: MotorParams = MotorParams {
        r_ohm: 0.1,
        ld_h: 1e-4,
        lq_h: 1e-4,
        flux_wb: 0.01,
    };

    const CFG: DeadtimeCompConfig = DeadtimeCompConfig {
        dt_duty: 0.01,
        i_hyst_amps: 0.01,
    };

    fn fresh_loop() -> FastLoop {
        let Some(loop_) = FastLoop::new(SenseParams::nominal(), MOTOR, 1000.0) else {
            panic!("valid motor params rejected");
        };
        loop_
    }

    fn input(theta_e_rad: f32, omega_e_rad_s: f32) -> FastInput {
        FastInput {
            code: [2_600, 1_500, 2_000],
            theta_e_rad,
            omega_e_rad_s,
            target: DqTarget {
                d_amps: 0.0,
                q_amps: 1.0,
            },
            vbus_v: 24.0,
            inv_vbus: 1.0 / 24.0,
            dt_s: 50e-6,
        }
    }

    fn step_bits(loop_: &mut FastLoop, input: FastInput, frame: SinCos) -> FastOutput {
        let Some(out) = loop_.step_with_frame(input, frame) else {
            panic!("finite input rejected by fast loop");
        };
        out
    }

    fn assert_same_bits(left: &FastOutput, right: &FastOutput) {
        for (l, r) in left.duty.iter().zip(right.duty.iter()) {
            assert_eq!(l.get().raw(), r.get().raw());
        }
        assert_eq!(left.i_dq.d_amps.to_bits(), right.i_dq.d_amps.to_bits());
        assert_eq!(left.i_dq.q_amps.to_bits(), right.i_dq.q_amps.to_bits());
        assert_eq!(left.v_dq.d_v.to_bits(), right.v_dq.d_v.to_bits());
        assert_eq!(left.v_dq.q_v.to_bits(), right.v_dq.q_v.to_bits());
    }

    fn assert_finite(out: &FastOutput) {
        assert!(out.i_dq.d_amps.is_finite() && out.i_dq.q_amps.is_finite());
        assert!(out.v_dq.d_v.is_finite() && out.v_dq.q_v.is_finite());
    }

    fn duty_differs(left: &FastOutput, right: &FastOutput) -> bool {
        left.duty
            .iter()
            .zip(right.duty.iter())
            .any(|(l, r)| l.get().raw() != r.get().raw())
    }

    /// 与实现相同的对称夹紧（测试侧用 `f32::clamp`，仅 host）。
    fn clamped_delta(omega_e_rad_s: f32, delay_s: f32) -> f32 {
        (omega_e_rad_s * delay_s).clamp(-FRAC_PI_2, FRAC_PI_2)
    }

    /// `f64` 真值：把 dq 电压按 `delta` 旋转。
    fn oracle_rotate(d_v: f32, q_v: f32, delta: f32) -> (f64, f64) {
        let (sin, cos) = (f64::from(delta).sin(), f64::from(delta).cos());
        (
            cos * f64::from(d_v) - sin * f64::from(q_v),
            sin * f64::from(d_v) + cos * f64::from(q_v),
        )
    }

    /// 确定性 `SplitMix64`：零依赖、可复现。
    struct Rng(u64);

    impl Rng {
        fn new(seed: u64) -> Self {
            Self(seed)
        }

        fn unit(&mut self) -> f32 {
            self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = self.0;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^= z >> 31;
            ((z >> 40) as f32) / 16_777_216.0
        }

        fn range(&mut self, lo: f32, hi: f32) -> f32 {
            lo + (hi - lo) * self.unit()
        }
    }

    #[test]
    fn default_is_disabled_and_reuses_the_measured_frame() {
        let bogus = SinCos {
            sin: 0.37,
            cos: -0.91,
        };
        let input = input(0.3, 2_500.0);

        let mut default_loop = fresh_loop();
        assert_eq!(default_loop.angle_lead(), AngleLeadConfig::DISABLED);
        assert_eq!(AngleLeadConfig::default(), AngleLeadConfig::DISABLED);

        let mut explicit_off = fresh_loop();
        explicit_off.set_angle_lead(AngleLeadConfig {
            enabled: false,
            delay_s: 50e-6,
        });

        let mut zero_delay = fresh_loop();
        zero_delay.set_angle_lead(AngleLeadConfig {
            enabled: true,
            delay_s: 0.0,
        });

        let mut negative_delay = fresh_loop();
        negative_delay.set_angle_lead(AngleLeadConfig {
            enabled: true,
            delay_s: -50e-6,
        });

        let base = step_bits(&mut default_loop, input, bogus);
        for other in [&mut explicit_off, &mut zero_delay, &mut negative_delay] {
            assert_same_bits(&base, &step_bits(other, input, bogus));
        }

        // 有牙齿：开启正延时后 dq 电压先按 delta 旋转，duty 不再等于关闭配置。
        let mut lead = fresh_loop();
        lead.set_angle_lead(AngleLeadConfig {
            enabled: true,
            delay_s: 50e-6,
        });
        let lead_out = step_bits(&mut lead, input, bogus);
        assert!(duty_differs(&base, &lead_out));
        assert_finite(&lead_out);
    }

    #[test]
    fn oracle_f64_rotation_matches_polynomial_and_end_to_end() {
        const GRID: [f32; 9] = [-FRAC_PI_2, -1.2, -0.8, -0.5, 0.0, 0.5, 0.8, 1.2, FRAC_PI_2];
        const DELAYS: [f32; 3] = [25e-6, 50e-6, 100e-6];
        const RANDOM_CASES: usize = 1_000;

        let mut rng = Rng::new(0xA16E_1EAD_2026_1208);
        let mut checked = 0usize;
        let mut max_err = 0.0_f64;

        let mut check = |delta: f32, d_v: f32, q_v: f32| {
            let (alpha_v, beta_v) = FastLoop::lead_rotation(d_v, q_v, delta);
            let (alpha_ref, beta_ref) = oracle_rotate(d_v, q_v, delta);
            let tolerance = 1.1e-3 * (f64::from(d_v.abs()) + f64::from(q_v.abs())) + 1e-6;
            let err = (f64::from(alpha_v) - alpha_ref)
                .abs()
                .max((f64::from(beta_v) - beta_ref).abs());
            assert!(
                err <= tolerance,
                "delta={delta} d={d_v} q={q_v} err={err} tol={tolerance}"
            );
            max_err = max_err.max(err);
            checked += 1;
        };

        for &delta in &GRID {
            for &(d_v, q_v) in &[(12.5f32, -7.75), (20.0, 20.0), (-20.0, 20.0), (0.0, -5.0)] {
                check(delta, d_v, q_v);
            }
        }
        for _ in 0..RANDOM_CASES {
            let delta = rng.range(-FRAC_PI_2, FRAC_PI_2);
            let d_v = rng.range(-20.0, 20.0);
            let q_v = rng.range(-20.0, 20.0);
            check(delta, d_v, q_v);
        }

        assert!(checked >= 1_000, "checked={checked}");
        assert!(max_err <= 1.1e-3 * 40.0 + 1e-6, "max_err={max_err}");

        // 端到端：ON 的 duty 必须等于「同一 PI 输出按 delta 旋转后走同一
        // 归一化 + SVPWM」，且 FastOutput.v_dq/i_dq 保持未旋转（与 OFF 逐位相同）。
        for &delay_s in &DELAYS {
            let (sin, cos) = sin_cos(0.3);
            let frame = SinCos { sin, cos };
            let input = input(0.3, 2_000.0);

            let mut off_loop = fresh_loop();
            let off_out = step_bits(&mut off_loop, input, frame);

            let mut on_loop = fresh_loop();
            on_loop.set_angle_lead(AngleLeadConfig {
                enabled: true,
                delay_s,
            });
            let on_out = step_bits(&mut on_loop, input, frame);

            assert_eq!(off_out.i_dq.d_amps.to_bits(), on_out.i_dq.d_amps.to_bits());
            assert_eq!(off_out.i_dq.q_amps.to_bits(), on_out.i_dq.q_amps.to_bits());
            assert_eq!(off_out.v_dq.d_v.to_bits(), on_out.v_dq.d_v.to_bits());
            assert_eq!(off_out.v_dq.q_v.to_bits(), on_out.v_dq.q_v.to_bits());
            assert!(duty_differs(&off_out, &on_out));

            let delta = clamped_delta(input.omega_e_rad_s, delay_s);
            let (vd_ref, vq_ref) = oracle_rotate(off_out.v_dq.d_v, off_out.v_dq.q_v, delta);
            let v_ab = inverse_park_with(frame, vd_ref as f32, vq_ref as f32);
            let Some((m_alpha, m_beta)) =
                normalize_volts_with_inv(v_ab.alpha_v, v_ab.beta_v, input.inv_vbus)
            else {
                panic!("finite rotation rejected by normalize");
            };
            let expected = space_vector_pwm(m_alpha, m_beta);
            for (got, want) in on_out.duty.iter().zip(expected.iter()) {
                let diff = i32::from(got.get().raw()) - i32::from(want.get().raw());
                assert!(diff.abs() <= 2, "delay={delay_s} raw diff={diff}");
            }
        }
    }

    #[test]
    fn adversarial_delay_and_omega_stay_finite_and_clamp_at_quarter_pi() {
        let theta = 0.7f32;
        let (sin, cos) = sin_cos(theta);
        let frame = SinCos { sin, cos };

        // 非法延时：非有限/非正，全部退化为零超前（与关闭逐位一致）且不出 NaN/panic。
        for &delay_s in &[f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -50e-6, 0.0] {
            let mut compensated = fresh_loop();
            compensated.set_angle_lead(AngleLeadConfig {
                enabled: true,
                delay_s,
            });
            let out = step_bits(&mut compensated, input(theta, 1_234.0), frame);
            assert_finite(&out);
            let mut baseline = fresh_loop();
            let plain = step_bits(&mut baseline, input(theta, 1_234.0), frame);
            assert_same_bits(&plain, &out);
        }

        // 非法/极端电角速度：输出有限；非有限速度退化为零超前。
        let mut compensated = fresh_loop();
        compensated.set_angle_lead(AngleLeadConfig {
            enabled: true,
            delay_s: 50e-6,
        });
        for &omega in &[f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            let out = step_bits(&mut compensated, input(theta, omega), frame);
            assert_finite(&out);
            let mut baseline = fresh_loop();
            let plain = step_bits(&mut baseline, input(theta, omega), frame);
            assert_same_bits(&plain, &out);
        }
        for &omega in &[1e8f32, -1e8] {
            let out = step_bits(&mut compensated, input(theta, omega), frame);
            assert_finite(&out);
        }

        // 有限极值被夹到 ±90°：`clamped_delta` 精确等于 ±π/2，旋转结果对齐 f64 真值。
        for &(omega, delta) in &[(1e8f32, FRAC_PI_2), (-1e8f32, -FRAC_PI_2)] {
            assert_eq!(clamped_delta(omega, 50e-6), delta);
            let (alpha_v, beta_v) = FastLoop::lead_rotation(12.5, -7.75, delta);
            let (alpha_ref, beta_ref) = oracle_rotate(12.5, -7.75, delta);
            assert!((f64::from(alpha_v) - alpha_ref).abs() <= 1.1e-3 * 20.25 + 1e-6);
            assert!((f64::from(beta_v) - beta_ref).abs() <= 1.1e-3 * 20.25 + 1e-6);
        }
    }

    /// `theta_e_rad` 已不再是超前补偿的输入：非法角度不得影响输出。
    #[test]
    fn theta_e_is_decoupled_from_angle_lead() {
        let (sin, cos) = sin_cos(0.9);
        let frame = SinCos { sin, cos };
        let cfg = AngleLeadConfig {
            enabled: true,
            delay_s: 50e-6,
        };
        let reference = input(0.9, 2_000.0);

        let mut base_loop = fresh_loop();
        base_loop.set_angle_lead(cfg);
        let base_out = step_bits(&mut base_loop, reference, frame);
        assert_finite(&base_out);

        for &theta in &[f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 1e8, 2e10, -2e10] {
            let mut loop_ = fresh_loop();
            loop_.set_angle_lead(cfg);
            let out = step_bits(&mut loop_, input(theta, reference.omega_e_rad_s), frame);
            assert_finite(&out);
            assert_same_bits(&base_out, &out);
        }
    }

    /// `normalize_volts_with_inv` 返回 `None` 时必须清 PI 积分：下一次合法拍
    /// 与全新 `FastLoop` 的第一拍逐位一致。
    #[test]
    fn normalize_failure_resets_pi_integrators() {
        let (sin, cos) = sin_cos(0.4);
        let frame = SinCos { sin, cos };
        let cfg = AngleLeadConfig {
            enabled: true,
            delay_s: 50e-6,
        };
        let valid = input(0.4, 1_500.0);

        let mut after_failure = fresh_loop();
        after_failure.set_angle_lead(cfg);
        for _ in 0..5 {
            step_bits(&mut after_failure, valid, frame);
        }
        let mut bad = valid;
        bad.inv_vbus = f32::NAN;
        assert!(after_failure.step_with_frame(bad, frame).is_none());

        let resumed = step_bits(&mut after_failure, valid, frame);

        let mut fresh = fresh_loop();
        fresh.set_angle_lead(cfg);
        let expected = step_bits(&mut fresh, valid, frame);
        assert_same_bits(&expected, &resumed);
    }

    #[test]
    fn step_with_deadtime_inherits_angle_lead() {
        let input = input(1.1, -2_400.0);
        let cfg = AngleLeadConfig {
            enabled: true,
            delay_s: 50e-6,
        };

        let mut inherited = fresh_loop();
        inherited.set_angle_lead(cfg);
        let mut direct = fresh_loop();
        direct.set_angle_lead(cfg);

        let Some(via_deadtime) = inherited.step_with_deadtime(input, CFG) else {
            panic!("finite input rejected by fast loop");
        };
        let Some(via_step) = direct.step(input) else {
            panic!("finite input rejected by fast loop");
        };
        assert_same_bits(&via_deadtime, &via_step);

        let mut baseline = fresh_loop();
        let Some(uncompensated) = baseline.step_with_deadtime(input, CFG) else {
            panic!("finite input rejected by fast loop");
        };
        assert!(duty_differs(&uncompensated, &via_deadtime));
    }
}

#[cfg(test)]
mod tests;
