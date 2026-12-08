//! Host-only 非理想数字孪生与 12 B `RawTraceFrame` 逐位重放基座。
//!
//! 仅用于宿主机端到端验证（S-Plane + C-Plane + F-Plane），不进入固件链接产物。

#![forbid(unsafe_code)]
#![deny(clippy::unwrap_used)]
#![deny(clippy::expect_used)]
#![deny(clippy::indexing_slicing)]
#![deny(rustdoc::broken_intra_doc_links)]

use std::f64::consts::{FRAC_PI_2, FRAC_PI_3, TAU};

use algorithms::motor::config_motor::KT_NM_PER_A;
use algorithms::motor::config_policy::CURRENT_BW_RAD_S;
use algorithms::{GainGate, GateParams, TlsGainGate, TlsGateStatus, TlsSampleInput, WK4310H};
use contracts::motor::config_hw as hw;
use contracts::motor::protocol_safety::{
    ActiveCalibration, RawTraceFrame, SafetyVerdict, FLAG_RAIL_CLIP, FLAG_RECONSTRUCTED,
    FLAG_WINDOW_A, FLAG_WINDOW_B, FLAG_WINDOW_C,
};
use contracts::motor::protocol_types::{DqTarget, PhaseCurrent, RawSample3};
use foc_fast_core::motor::chain_fast::{FastInput, FastLoop};
use foc_fast_core::motor::chain_mit::{mit_impedance, MitCommand, MitFeedback, MitLimits};
use foc_fast_core::motor::chain_sampling::{reconstruct_ctl, SampleClass, WindowMask};
use foc_fast_core::motor::chain_sense::SenseParams;
use foc_fast_core::motor::chain_svpwm::DeadtimeCompConfig;
use motor_safety::{CalibrationBank, RawSafetyInput, SafetySupervisor};

pub mod closed_loop;
pub mod csv_bridge;
pub mod params;
pub mod sim_to_real;
pub mod units;

pub use closed_loop::{
    classify_operating_regime, deadtime_phase_volts, electromagnetic_torque_nm,
    inverter_voltage_dq, phase_currents, plant_derivative, quantize, rc_update, rc_update_checked,
    rk4_step, run_closed_loop, snap_coast, ClosedLoopConfig, ClosedLoopReport, GainStep,
    OperatingRegime, PlantDeriv, PlantState, SpeedMode, CONVERGENCE_PPM, SIL_SUBSTEPS,
};
pub use csv_bridge::{frames_from_csv, frames_to_csv, RAW_TRACE_CSV_HEADER};
pub use params::{render_sim_params_json, verify_sim_params_json, GEAR_RATIO};
pub use units::{
    assert_rc_resolution, Amps, AmpsPerLsb, BridgeState, FirstOrderGuard, Lsb, Ohms, Seconds, Volts,
};

/// 12 B 原始帧的字节数。
pub const RAW_TRACE_BYTES: usize = 12;

/// WK4310H 每相电阻，单位 Ω（铭牌相间 10.32 Ω 折半，与 [`WK4310H`] 同源）。
pub const MOTOR_PHASE_R_OHM: f64 = 5.16;

/// WK4310H 每相电感，单位 H（铭牌相间 4.76 mH 折半）。
pub const MOTOR_PHASE_L_H: f64 = 2.38e-3;

/// 母线电压，单位 V。
pub const VBUS_V: f64 = 24.0;

/// PWM 载波频率，单位 Hz。
pub(crate) const PWM_FREQ_HZ: f64 = 20_000.0;

/// PWM 周期，单位 s。
pub const T_PWM_S: f64 = 1.0 / PWM_FREQ_HZ;

/// MP6540HA 死区时间，单位 s。
pub const DEADTIME_S: f64 = 500.0e-9;

/// `SOx` 前端 RC 时间常数，单位 s。
pub const FRONTEND_TAU_S: f64 = 260.0e-9;

/// A 相（ADC3）相对 B/C 相（ADC1/2）的采样偏斜，单位 s。
const ADC_SKEW_S: f64 = 50.0e-9;

/// 默认高斯噪声标准差，单位 A。
pub const DEFAULT_SIGMA_AMPS: f64 = 0.003;

/// 标称旋转工况的帧数（1 s @ 20 kHz）。
const NOMINAL_FRAMES: u32 = 20_000;

/// 慢漂移工况的帧数（2 s @ 20 kHz）。
const DRIFT_FRAMES: u32 = 40_000;

/// 断相故障注入起始拍。
pub const OPEN_PHASE_ONSET_TICK: u32 = 512;

/// 2-of-3 重建块起始拍（含）。
pub const RECONSTRUCT_START_TICK: u32 = 4_000;

/// 2-of-3 重建块结束拍（不含）。
pub const RECONSTRUCT_END_TICK: u32 = 4_500;

/// 重放里 F-Plane 假定的电频率，单位 Hz（所有场景同源）。
const TRACE_ELECTRICAL_HZ: f64 = 70.0;

/// 死区补偿电流滞环，单位 A。
pub(crate) const DEADTIME_HYST_A: f32 = 0.02;

/// 12 bit ADC 最大码（`ADC_FULL_SCALE_CODE - 1`）。
const ADC_MAX_CODE_U16: u16 = 4_095;

/// 12 bit ADC 最大码的浮点形式。
pub(crate) const ADC_MAX_CODE: f64 = ADC_MAX_CODE_U16 as f64;

/// Hann 窗单频幅值：`2·|Σ w·x·e^{-jθ}| / Σw`，`term_at` 给出第 n 个样本与其相位。
fn hann_amplitude(count: usize, mut term_at: impl FnMut(usize) -> (f64, f64)) -> f64 {
    if count < 4 {
        return 0.0;
    }
    let span = (count - 1) as f64;
    let mut real = 0.0;
    let mut imag = 0.0;
    let mut weight = 0.0;
    for index in 0..count {
        let window = 0.5 - 0.5 * (TAU * index as f64 / span).cos();
        let (sample, angle) = term_at(index);
        real += window * sample * angle.cos();
        imag -= window * sample * angle.sin();
        weight += window;
    }
    if weight <= 0.0 {
        return 0.0;
    }
    2.0 * (real * real + imag * imag).sqrt() / weight
}

/// 生产 FOC 控制链的逐拍输入；母线电压与周期只在此处换算。
pub(crate) fn fast_input(
    code: [u16; 3],
    theta_e_rad: f64,
    omega_e_rad_s: f64,
    target: DqTarget,
) -> FastInput {
    FastInput {
        code,
        theta_e_rad: theta_e_rad as f32,
        omega_e_rad_s: omega_e_rad_s as f32,
        target,
        vbus_v: VBUS_V as f32,
        inv_vbus: (1.0 / VBUS_V) as f32,
        dt_s: T_PWM_S as f32,
    }
}

/// 生产死区补偿配置：周期与滞环固定，只有被控对象死区时间由场景给出。
pub(crate) fn deadtime_config(deadtime_s: f32) -> DeadtimeCompConfig {
    DeadtimeCompConfig::from_timing(deadtime_s, T_PWM_S as f32, DEADTIME_HYST_A)
}

/// 确定性线性同余 PRNG（数值来自 Numerical Recipes 的 64 bit 常数）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lcg {
    state: u64,
}

impl Lcg {
    /// 固定种子构造；同一平台、同一序列逐位可复现。
    pub const fn new(seed: u64) -> Self {
        Self {
            state: seed ^ 0x9E37_79B9_7F4A_7C15,
        }
    }

    /// 下一个 32 bit 输出（取状态高 32 bit）。
    pub fn next_u32(&mut self) -> u32 {
        self.state = self
            .state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        (self.state >> 32) as u32
    }

    /// 下一个 `[0, 1)` 的 53 bit 均匀数。
    pub fn next_unit(&mut self) -> f64 {
        let hi = u64::from(self.next_u32() >> 5);
        let lo = u64::from(self.next_u32() >> 6);
        (hi * 67_108_864 + lo) as f64 / 9_007_199_254_740_992.0
    }

    /// Box-Muller 正态样本（均值 0、标准差 1）。
    pub fn gaussian(&mut self) -> f64 {
        let mut u1 = self.next_unit();
        if u1 <= 0.0 {
            u1 = f64::MIN_POSITIVE;
        }
        let u2 = self.next_unit();
        (-2.0 * u1.ln()).sqrt() * (TAU * u2).cos()
    }
}

/// 数字孪生配置：幅值、频率、真实相对增益、残余零位、噪声与帧数全部显式。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TwinConfig {
    /// 生成帧数。
    pub frames: u32,
    /// 相电流峰值，单位 A。
    pub amplitude_amps: f64,
    /// 电频率，单位 Hz。
    pub frequency_hz: f64,
    /// 初始电角度，单位 rad。
    pub theta0_rad: f64,
    /// 三相真实相对增益（未归一化；TLS 只估计归一化后的值）。
    pub gains: [f64; 3],
    /// 三相残余零位，单位 A。
    pub offset_amps: [f64; 3],
    /// 高斯噪声标准差，单位 A。
    pub sigma_amps: f64,
    /// PRNG 种子。
    pub seed: u64,
}

impl TwinConfig {
    /// 对称归一化后的真实增益（`Σ g = 3`），即 TLS 可观测的量。
    pub fn normalized_gains(&self) -> Option<[f64; 3]> {
        normalize_gains(self.gains)
    }
}

/// 故障注入场景。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scenario {
    /// 2 A / 70 Hz，增益与零位失配、死区、RC、偏斜与 3 mA 噪声。
    NominalRotating,
    /// 0.05 A / 70 Hz，3 mA 噪声压过激励。
    LowSnr,
    /// 运行中 C 相电流归零。
    OpenPhase,
    /// A 相增益在 2 s 内缓慢漂移 1 %。
    SlowSolderDrift,
    /// 固定电角度，电流向量秩 1。
    Stall,
    /// 5 A 峰值从第一拍即贴 ±4.61 A 电气满量程。
    RailClip,
    /// 10 % 帧由 2-of-3 重建并带 `FLAG_RECONSTRUCTED`。
    ReconstructedMix,
}

impl Scenario {
    /// 场景的孪生配置。
    pub fn config(self) -> TwinConfig {
        let (
            frames,
            amplitude_amps,
            frequency_hz,
            theta0_rad,
            gains,
            offset_amps,
            sigma_amps,
            seed,
        ) = match self {
            Self::NominalRotating => (
                NOMINAL_FRAMES,
                2.0,
                70.0,
                0.0,
                [1.03, 0.975, 1.0],
                [0.012, -0.008, 0.005],
                DEFAULT_SIGMA_AMPS,
                0x5EED_0001,
            ),
            Self::LowSnr => (
                7_680,
                0.05,
                70.0,
                0.0,
                [1.03, 0.975, 1.0],
                [0.012, -0.008, 0.005],
                DEFAULT_SIGMA_AMPS,
                0x5EED_0002,
            ),
            Self::OpenPhase => {
                let onset_theta = TAU * 70.0 * f64::from(OPEN_PHASE_ONSET_TICK) * T_PWM_S;
                (
                    1_400,
                    2.0,
                    70.0,
                    FRAC_PI_2 - 2.0 * FRAC_PI_3 - onset_theta,
                    [1.0; 3],
                    [0.0; 3],
                    DEFAULT_SIGMA_AMPS,
                    0x5EED_0003,
                )
            }
            Self::SlowSolderDrift => (
                DRIFT_FRAMES,
                2.0,
                70.0,
                0.0,
                [1.0; 3],
                [0.0; 3],
                DEFAULT_SIGMA_AMPS,
                0x5EED_0004,
            ),
            Self::Stall => (
                7_680,
                2.0,
                70.0,
                FRAC_PI_2,
                [1.03, 0.975, 1.0],
                [0.012, -0.008, 0.005],
                DEFAULT_SIGMA_AMPS,
                0x5EED_0005,
            ),
            Self::RailClip => (
                1_024,
                5.0,
                70.0,
                FRAC_PI_2,
                [1.0; 3],
                [0.0; 3],
                DEFAULT_SIGMA_AMPS,
                0x5EED_0006,
            ),
            Self::ReconstructedMix => (
                5_000,
                2.0,
                70.0,
                0.0,
                [1.03, 0.975, 1.0],
                [0.012, -0.008, 0.005],
                DEFAULT_SIGMA_AMPS,
                0x5EED_0007,
            ),
        };
        TwinConfig {
            frames,
            amplitude_amps,
            frequency_hz,
            theta0_rad,
            gains,
            offset_amps,
            sigma_amps,
            seed,
        }
    }
}

/// 对称归一化到 `Σ = 3`；非有限、非正或和为零时返回 `None`。
pub(crate) fn normalize_gains(gains: [f64; 3]) -> Option<[f64; 3]> {
    let [gain_a, gain_b, gain_c] = gains;
    if !gain_a.is_finite()
        || !gain_b.is_finite()
        || !gain_c.is_finite()
        || gain_a <= 0.0
        || gain_b <= 0.0
        || gain_c <= 0.0
    {
        return None;
    }
    let sum = gain_a + gain_b + gain_c;
    if !sum.is_finite() || sum <= 0.0 {
        return None;
    }
    let scale = 3.0 / sum;
    Some([gain_a * scale, gain_b * scale, gain_c * scale])
}

/// 每 LSB 对应的相电流，单位 A/LSB。
pub fn amps_per_lsb() -> f64 {
    f64::from(hw::SOX_AMPS_PER_LSB)
}

/// 12 bit ADC 电气满量程对应的相电流，单位 A。
fn electrical_rail_amps() -> f64 {
    f64::from(hw::ADC_MIDSCALE_CODE) * amps_per_lsb()
}

/// 生成指定场景的 12 B 原始帧序列。
pub fn generate_trace(scenario: Scenario) -> Vec<RawTraceFrame> {
    let config = scenario.config();
    match scenario {
        Scenario::OpenPhase => generate_open_phase(&config),
        Scenario::SlowSolderDrift => generate_drift(&config),
        Scenario::Stall => generate_static(&config),
        Scenario::RailClip | Scenario::NominalRotating | Scenario::LowSnr => {
            generate_rotating_trace(&config)
        }
        Scenario::ReconstructedMix => generate_reconstructed(&config),
    }
}

/// 用显式配置生成一条纯旋转 trace（无故障注入）。
pub fn generate_rotating_trace(config: &TwinConfig) -> Vec<RawTraceFrame> {
    generate_frames(config, |tick| {
        (
            balanced_currents(theta_at(config, tick), config.amplitude_amps),
            config.gains,
            false,
        )
    })
}

fn generate_static(config: &TwinConfig) -> Vec<RawTraceFrame> {
    let current = balanced_currents(config.theta0_rad, config.amplitude_amps);
    generate_frames(config, |_| (current, config.gains, false))
}

fn generate_open_phase(config: &TwinConfig) -> Vec<RawTraceFrame> {
    generate_frames(config, |tick| {
        let [current_a, current_b, current_c] =
            balanced_currents(theta_at(config, tick), config.amplitude_amps);
        let current = if tick >= OPEN_PHASE_ONSET_TICK {
            [current_a, current_b, 0.0]
        } else {
            [current_a, current_b, current_c]
        };
        (current, config.gains, false)
    })
}

fn generate_drift(config: &TwinConfig) -> Vec<RawTraceFrame> {
    let total = f64::from(config.frames.saturating_sub(1_536).max(1));
    generate_frames(config, |tick| {
        let gain_a = 1.0 + 0.01 * (f64::from(tick) / total).min(1.0);
        let gain_side = (3.0 - gain_a) * 0.5;
        (
            balanced_currents(theta_at(config, tick), config.amplitude_amps),
            [gain_a, gain_side, gain_side],
            false,
        )
    })
}

fn generate_reconstructed(config: &TwinConfig) -> Vec<RawTraceFrame> {
    generate_frames(config, |tick| {
        let reconstructed = (RECONSTRUCT_START_TICK..RECONSTRUCT_END_TICK).contains(&tick);
        (
            balanced_currents(theta_at(config, tick), config.amplitude_amps),
            config.gains,
            reconstructed,
        )
    })
}

fn generate_frames(
    config: &TwinConfig,
    mut per_tick: impl FnMut(u32) -> ([f64; 3], [f64; 3], bool),
) -> Vec<RawTraceFrame> {
    let mut twin = TwinState::new(config.seed);
    let mut frames = Vec::with_capacity(config.frames as usize);
    for tick in 0..config.frames {
        let (current, gains, reconstructed) = per_tick(tick);
        frames.push(twin.synthesize(tick, config, gains, current, reconstructed));
    }
    frames
}

fn theta_at(config: &TwinConfig, tick: u32) -> f64 {
    config.theta0_rad + TAU * config.frequency_hz * f64::from(tick) * T_PWM_S
}

fn balanced_currents(theta: f64, amplitude_amps: f64) -> [f64; 3] {
    let shift = 2.0 * FRAC_PI_3;
    [
        amplitude_amps * theta.sin(),
        amplitude_amps * (theta - shift).sin(),
        amplitude_amps * (theta + shift).sin(),
    ]
}

/// 单条 trace 的非理想前端与 ADC 状态。
struct TwinState {
    prng: Lcg,
    frontend: [f64; 3],
    previous_current: [f64; 3],
}

impl TwinState {
    fn new(seed: u64) -> Self {
        Self {
            prng: Lcg::new(seed),
            frontend: [0.0; 3],
            previous_current: [0.0; 3],
        }
    }

    fn synthesize(
        &mut self,
        tick: u32,
        config: &TwinConfig,
        gains: [f64; 3],
        current: [f64; 3],
        reconstructed: bool,
    ) -> RawTraceFrame {
        let [current_a, current_b, current_c] = current;
        let [previous_a, _, _] = self.previous_current;
        let [front_a, front_b, front_c] = self.frontend;
        let settle_alpha = 1.0 - (-T_PWM_S / FRONTEND_TAU_S).exp();
        let settled_a = front_a + (current_a - front_a) * settle_alpha;
        let settled_b = front_b + (current_b - front_b) * settle_alpha;
        let settled_c = front_c + (current_c - front_c) * settle_alpha;
        self.frontend = [settled_a, settled_b, settled_c];
        self.previous_current = [current_a, current_b, current_c];

        let derivative_a = (current_a - previous_a) / T_PWM_S;
        let skew_shift = derivative_a * ADC_SKEW_S;
        let deadtime_amps = DEADTIME_S / T_PWM_S * VBUS_V / MOTOR_PHASE_R_OHM;
        let dt_a = deadtime_term(settled_a, deadtime_amps);
        let dt_b = deadtime_term(settled_b, deadtime_amps);
        let dt_c = deadtime_term(settled_c, deadtime_amps);
        let dt_cm = (dt_a + dt_b + dt_c) / 3.0;
        let [gain_a, gain_b, gain_c] = gains;
        let [offset_a, offset_b, offset_c] = config.offset_amps;

        let analog_a = gain_a * (settled_a + skew_shift + (dt_a - dt_cm)) + offset_a;
        let analog_b = gain_b * (settled_b + (dt_b - dt_cm)) + offset_b;
        let analog_c = gain_c * (settled_c + (dt_c - dt_cm)) + offset_c;

        let rail = electrical_rail_amps();
        let rail_clip = analog_a.abs() > rail || analog_b.abs() > rail || analog_c.abs() > rail;
        let clipped_a = analog_a.clamp(-rail, rail);
        let clipped_b = analog_b.clamp(-rail, rail);
        let clipped_c = analog_c.clamp(-rail, rail);

        let noise_a = self.prng.gaussian() * config.sigma_amps;
        let noise_b = self.prng.gaussian() * config.sigma_amps;
        let noise_c = self.prng.gaussian() * config.sigma_amps;
        let code_a = quantize_code(clipped_a + noise_a);
        let code_b = quantize_code(clipped_b + noise_b);
        let code_c = quantize_code(clipped_c + noise_c);

        let mut flags = FLAG_WINDOW_A | FLAG_WINDOW_B | FLAG_WINDOW_C;
        if rail_clip {
            flags |= FLAG_RAIL_CLIP;
        }
        let code = if reconstructed {
            flags = (flags & !FLAG_WINDOW_C) | FLAG_RECONSTRUCTED;
            [code_a, code_b, reconstruct_code(code_a, code_b)]
        } else {
            [code_a, code_b, code_c]
        };

        RawTraceFrame { tick, code, flags }
    }
}

fn deadtime_term(current_amps: f64, deadtime_amps: f64) -> f64 {
    if current_amps > 0.0 {
        deadtime_amps
    } else if current_amps < 0.0 {
        -deadtime_amps
    } else {
        0.0
    }
}

fn quantize_code(amps: f64) -> u16 {
    let value = (f64::from(hw::ADC_MIDSCALE_CODE)
        + f64::from(hw::SOX_CURRENT_SIGN) * amps / amps_per_lsb())
    .round();
    if value <= 0.0 {
        0
    } else if value >= ADC_MAX_CODE {
        ADC_MAX_CODE_U16
    } else {
        value as u16
    }
}

fn reconstruct_code(code_a: u16, code_b: u16) -> u16 {
    let midscale = hw::ADC_MIDSCALE_CODE as i32;
    let value = 3 * midscale - i32::from(code_a) - i32::from(code_b);
    if value <= 0 {
        0
    } else if value >= i32::from(ADC_MAX_CODE_U16) {
        ADC_MAX_CODE_U16
    } else {
        value as u16
    }
}

/// 某帧的采样窗类别（只看 `FLAG_WINDOW_*`）。
fn frame_sample_class(frame: RawTraceFrame) -> SampleClass {
    WindowMask {
        valid: [
            frame.has_flag(FLAG_WINDOW_A),
            frame.has_flag(FLAG_WINDOW_B),
            frame.has_flag(FLAG_WINDOW_C),
        ],
    }
    .classify()
}

/// 某帧是否结构上可进入标定器（2-of-3 与不足两相都为 `false`）。
pub fn frame_is_calibratable(frame: RawTraceFrame) -> bool {
    reconstruct_ctl(PhaseCurrent::default(), frame_sample_class(frame))
        .is_some_and(|sampled| sampled.is_calibratable())
}

/// 12 B 原始帧按小端序列化；字段顺序即 `RawTraceFrame` 的 `repr(C)` 布局。
pub fn encode_raw_trace_frame(frame: &RawTraceFrame) -> [u8; RAW_TRACE_BYTES] {
    let tick = frame.tick.to_le_bytes();
    let code = frame.code;
    let [code_a, code_b, code_c] = code;
    let a = code_a.to_le_bytes();
    let b = code_b.to_le_bytes();
    let c = code_c.to_le_bytes();
    let flags = frame.flags.to_le_bytes();
    let [t0, t1, t2, t3] = tick;
    let [a0, a1] = a;
    let [b0, b1] = b;
    let [c0, c1] = c;
    let [f0, f1] = flags;
    [t0, t1, t2, t3, a0, a1, b0, b1, c0, c1, f0, f1]
}

/// 12 B 小端原始帧还原。
pub fn decode_raw_trace_frame(bytes: &[u8; RAW_TRACE_BYTES]) -> RawTraceFrame {
    let [t0, t1, t2, t3, a0, a1, b0, b1, c0, c1, f0, f1] = *bytes;
    RawTraceFrame {
        tick: u32::from_le_bytes([t0, t1, t2, t3]),
        code: [
            u16::from_le_bytes([a0, a1]),
            u16::from_le_bytes([b0, b1]),
            u16::from_le_bytes([c0, c1]),
        ],
        flags: u16::from_le_bytes([f0, f1]),
    }
}

/// 一次重放的结构化结论。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReplaySummary {
    /// TLS 最近一次产出的候选增益。
    pub tls_gain: Option<[f32; 3]>,
    /// 基线 OLS 最近一次冻结的相对增益（已对称归一化到 `Σ = 3`）。
    pub ols_gain: Option<[f32; 3]>,
    /// 是否至少有一次候选通过 S-Plane 并写入 `CalibrationBank`。
    pub tls_promoted: bool,
    /// 最终安全结论。
    pub safety_verdict: SafetyVerdict,
    /// 成功发布次数。
    pub promotions_authorized: u32,
    /// 注入的非法标定是否全部被 S-Plane 拒绝且未污染 bank。
    pub byzantine_blocked: bool,
    /// 最后一次 TLS 闸门状态。
    pub tls_status: TlsGateStatus,
    /// 重放帧数。
    pub frames: u32,
    /// 首次离开 `Armed` 的拍号。
    pub trip_tick: Option<u32>,
    /// 结构上可标定的帧数。
    pub calibratable_frames: u32,
    /// 带 `FLAG_RECONSTRUCTED` 的帧数。
    pub reconstructed_frames: u32,
    /// 所有重建帧是否都被 `SampleClass::TwoOfThree` 挡在标定器外。
    pub reconstruction_blocked: bool,
    /// 最终活动标定代号。
    pub bank_generation: Option<u32>,
    /// `FastLoop` 最终是否已收敛到活动标定。
    pub fast_calib_converged: bool,
    /// 死区补偿最终是否被标定收敛标志放行。
    pub deadtime_comp_active: bool,
    /// SI MIT 阻抗律在标称限幅下是否产生有限输出。
    pub mit_ok: bool,
}

/// 同一条 12 B trace 过 S/C/F 三个平面的确定性重放。
pub fn replay_trace(frames: &[RawTraceFrame]) -> ReplaySummary {
    let boot = [hw::ADC_MIDSCALE_CODE; 3];
    let mut safety = SafetySupervisor::with_boot_offset(boot);
    let bank = CalibrationBank::new();
    let mut tls = TlsGainGate::new_with_offset(boot);
    let mut ols = GainGate::new(GateParams::FROZEN);
    let zero_ok = ols.set_zero_lsb(boot);
    let mut fast = FastLoop::new(SenseParams::nominal(), WK4310H, CURRENT_BW_RAD_S);
    let dt_config = deadtime_config((hw::PWM_DEADTIME_NS as f32) * 1.0e-9);
    let omega = TAU * TRACE_ELECTRICAL_HZ;

    let mut tls_gain = None;
    let mut ols_gain = None;
    let mut tls_status = TlsGateStatus::Warmup;
    let mut promotions_authorized = 0_u32;
    let mut generation = 0_u32;
    let mut trip_tick = None;
    let mut calibratable_frames = 0_u32;
    let mut reconstructed_frames = 0_u32;
    let mut reconstruction_blocked = true;

    for frame in frames {
        let flags = frame.flags;
        let window_a = flags & FLAG_WINDOW_A != 0;
        let window_b = flags & FLAG_WINDOW_B != 0;
        let window_c = flags & FLAG_WINDOW_C != 0;
        let window_all_three = window_a && window_b && window_c;
        let reconstructed = flags & FLAG_RECONSTRUCTED != 0;
        let rail_clip = flags & FLAG_RAIL_CLIP != 0;
        let window_count = u8::from(window_a) + u8::from(window_b) + u8::from(window_c);
        let class = frame_sample_class(*frame);
        let calibratable = reconstruct_ctl(PhaseCurrent::default(), class)
            .is_some_and(|sampled| sampled.is_calibratable());

        if calibratable {
            calibratable_frames = calibratable_frames.saturating_add(1);
        }
        if reconstructed {
            reconstructed_frames = reconstructed_frames.saturating_add(1);
            if calibratable {
                reconstruction_blocked = false;
            }
        }

        let verdict = safety.evaluate_raw(RawSafetyInput {
            code: frame.code,
            window_ok: window_count >= 2,
            adc_ok: true,
            tick: frame.tick,
        });
        if trip_tick.is_none() && verdict.is_tripped() {
            trip_tick = Some(frame.tick);
        }

        if !verdict.is_tripped() {
            tls_status = tls.step(TlsSampleInput {
                code: frame.code,
                window_all_three,
                reconstructed,
                rail_clip,
            });
            if tls_status == TlsGateStatus::Ready {
                if let Some(candidate) = tls.candidate() {
                    tls_gain = Some(candidate.gain);
                    generation = generation.saturating_add(1);
                    let calibration = candidate.into_active(generation);
                    if let Some(permit) = safety.authorize_promotion(&calibration) {
                        if bank.publish(calibration, permit) {
                            promotions_authorized = promotions_authorized.saturating_add(1);
                            if let Some(fast_loop) = fast.as_mut() {
                                fast_loop.set_calibration(&calibration);
                            }
                        }
                    }
                }
            }

            if zero_ok {
                let valid = window_all_three && !reconstructed && !rail_clip;
                let sample = RawSample3 {
                    tick: frame.tick,
                    t_us: frame.tick,
                    code: frame.code,
                };
                if let Some((gain_b, gain_c)) = ols.step(sample, valid) {
                    ols_gain = normalize_ols(gain_b, gain_c);
                }
            }
        }

        if let Some(fast_loop) = fast.as_mut() {
            let theta = omega * f64::from(frame.tick) * T_PWM_S;
            let input = fast_input(frame.code, theta, omega, DqTarget::default());
            let _ = fast_loop.step_with_deadtime(input, dt_config);
        }
    }

    let mit_ok = run_mit_probe().is_some();

    let before_probe = bank.snapshot();
    let mut probe = SafetySupervisor::new();
    let mut all_blocked = true;
    for calibration in byzantine_calibrations() {
        if probe.authorize_promotion(&calibration).is_some() {
            all_blocked = false;
        }
    }
    let byzantine_blocked = all_blocked && bank.snapshot() == before_probe;
    let bank_generation = bank.snapshot().map(|cal| cal.generation);
    let fast_calib_converged = fast.as_ref().is_some_and(|loop_| loop_.calib_converged());

    ReplaySummary {
        tls_gain,
        ols_gain,
        tls_promoted: promotions_authorized > 0,
        safety_verdict: safety.verdict(),
        promotions_authorized,
        byzantine_blocked,
        tls_status,
        frames: frames.len() as u32,
        trip_tick,
        calibratable_frames,
        reconstructed_frames,
        reconstruction_blocked,
        bank_generation,
        fast_calib_converged,
        deadtime_comp_active: fast_calib_converged,
        mit_ok,
    }
}

fn normalize_ols(gain_b: f32, gain_c: f32) -> Option<[f32; 3]> {
    let sum = 1.0 + gain_b + gain_c;
    if !sum.is_finite() || sum <= 0.0 {
        return None;
    }
    let scale = 3.0 / sum;
    Some([scale, gain_b * scale, gain_c * scale])
}

fn run_mit_probe() -> Option<()> {
    let command = MitCommand {
        theta_des_rad: 0.2,
        omega_des_rad_s: 0.0,
        kp_nm_per_rad: 1.0,
        kd_nm_s_per_rad: 0.05,
        tau_ff_nm: 0.0,
    };
    let feedback = MitFeedback {
        theta_rad: 0.1,
        omega_rad_s: 0.0,
    };
    let limits = MitLimits {
        max_torque_nm: 0.49,
        kt_nm_per_a: KT_NM_PER_A,
        max_iq_amps: 2.0,
    };
    mit_impedance(command, feedback, limits).map(|_| ())
}

fn byzantine_calibrations() -> [ActiveCalibration; 3] {
    let mid = [hw::ADC_MIDSCALE_CODE; 3];
    let bad_gain = ActiveCalibration::new(1, [0.5, 1.25, 1.25], mid);
    let nan_gain = ActiveCalibration::new(2, [f32::NAN, 1.5, 1.5], mid);
    let mut bad_crc = ActiveCalibration::new(3, [1.0; 3], mid);
    bad_crc.crc ^= 1;
    [bad_gain, nan_gain, bad_crc]
}

#[cfg(test)]
mod tests {
    use super::{
        decode_raw_trace_frame, encode_raw_trace_frame, frame_is_calibratable, generate_trace,
        normalize_gains, Lcg, Scenario, RAW_TRACE_BYTES,
    };
    use contracts::motor::protocol_safety::FLAG_RECONSTRUCTED;

    #[test]
    fn lcg_sequence_is_deterministic() {
        let mut left = Lcg::new(7);
        let mut right = Lcg::new(7);
        for _ in 0..16 {
            assert_eq!(left.next_u32(), right.next_u32());
        }
    }

    #[test]
    fn normalized_gains_sum_to_three() {
        let Some(gains) = normalize_gains([1.03, 0.975, 1.0]) else {
            panic!("finite positive gains must normalize");
        };
        let sum = gains[0] + gains[1] + gains[2];
        assert!((sum - 3.0).abs() < 1.0e-12);
    }

    #[test]
    fn twelve_byte_roundtrip_preserves_every_frame() {
        let trace = generate_trace(Scenario::NominalRotating);
        for frame in trace.iter().take(64) {
            let bytes = encode_raw_trace_frame(frame);
            assert_eq!(bytes.len(), RAW_TRACE_BYTES);
            assert_eq!(decode_raw_trace_frame(&bytes), *frame);
        }
    }

    #[test]
    fn reconstructed_frames_are_not_calibratable() {
        let trace = generate_trace(Scenario::ReconstructedMix);
        let reconstructed = trace
            .iter()
            .filter(|frame| frame.has_flag(FLAG_RECONSTRUCTED))
            .count();
        assert_eq!(reconstructed, 500);
        for frame in trace
            .iter()
            .filter(|frame| frame.has_flag(FLAG_RECONSTRUCTED))
        {
            assert!(!frame_is_calibratable(*frame));
        }
    }
}
