//! 一阶闭环物理被控对象 SIL：PMSM dq ODE + 非理想逆变器 + 真实生产控制链。
//!
//! 每个 50 µs PWM 拍：采样（增益/零位/漂移/断相 + RC + 噪声 + 12 bit 量化）→
//! 生产 `SafetySupervisor` / `TlsGainGate` / `FastLoop` → 占空比 → 4 个 12.5 µs
//! RK4 子步推动 dq 电流与机械转速。控制链不复制数学，全部调用生产 crate。
//!
//! 物理边界：星形浮中性点下 `i_a + i_b + i_c = 0`；死区电压误差按
//! `(t_dead / T_pwm) · V_bus · sign_smooth(i_k)` 扣除；`Coast` 等价于零驱动电压。
//! `WindowMask` 用上一拍实际施加的占空比判定，对应 STM32 `OCxPE` 预装载的一拍延迟。

use std::f64::consts::{PI, TAU};

use algorithms::motor::config_motor::{FLUX_WB, POLE_PAIRS, ROTOR_INERTIA_KG_M2};
use algorithms::motor::config_policy as policy;
use algorithms::{TlsGainGate, TlsGateStatus, TlsSampleInput, WK4310H};
use contracts::motor::config_hw as hw;
use contracts::motor::protocol_safety::{
    ActiveCalibration, RawTraceFrame, TripReason, FLAG_FROZEN, FLAG_RAIL_CLIP, FLAG_TRIPPED,
    FLAG_WINDOW_A, FLAG_WINDOW_B, FLAG_WINDOW_C,
};
use contracts::motor::protocol_types::DqTarget;
use foc_fast_core::motor::chain_fast::{FastInput, FastLoop};
use foc_fast_core::motor::chain_sampling::{reconstruct_ctl, SampleClass, WindowMask};
use foc_fast_core::motor::chain_sense::{currents as sense_currents, SenseParams};
use foc_fast_core::motor::chain_svpwm::DeadtimeCompConfig;
use motor_safety::{CalibrationBank, RawSafetyInput, SafetySupervisor};

use crate::units::{Amps, AmpsPerLsb, BridgeState, Lsb, Seconds, Volts};
use crate::{
    Lcg, DEADTIME_S, DEFAULT_SIGMA_AMPS, FRONTEND_TAU_S, MOTOR_PHASE_L_H, MOTOR_PHASE_R_OHM,
    T_PWM_S, VBUS_V,
};

/// 每个 PWM 拍的 RK4 子步数（12.5 µs，约 `tau_e = L/R = 461 µs` 的 1/37）。
pub const SIL_SUBSTEPS: u8 = 4;

/// 闭环收敛判据：相对真值 `c ∝ 1/S` 的最大逐相误差上限，单位 ppm。
pub const CONVERGENCE_PPM: f64 = 800.0;

/// 死区电压误差的符号平滑宽度，单位 A（覆盖零交叉抖动，避免符号跳变）。
const DEADTIME_SMOOTH_WIDTH_A: f64 = 0.015;

/// 死区补偿的电流滞环，单位 A（与生产 `DeadtimeCompConfig` 同源）。
const DEADTIME_HYST_A: f32 = 0.02;

/// 12 bit ADC 最大码。
const ADC_MAX_CODE: f64 = 4_095.0;

/// 机械转速 → 机械角速度，单位 rad/s。
fn rpm_to_rad_s(rpm: f64) -> f64 {
    rpm * TAU / 60.0
}

/// 机械转速模式。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SpeedMode {
    /// 理想测功机：机械转速被钳到给定值，适合二维工况扫描。
    FixedMechRpm(f64),
    /// 真实转子：`J·dω_m/dt = T_e − B·ω_m − T_load`。
    Dynamic {
        /// 恒定负载转矩，单位 N·m。
        load_torque_nm: f64,
        /// 粘滞阻尼，单位 N·m·s/rad。
        viscous_b: f64,
        /// 初始机械转速，单位 rpm。
        initial_mech_rpm: f64,
    },
}

/// 运行中的灵敏度阶跃：`tick >= at_tick` 后每相乘以 `1 + delta`。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GainStep {
    /// 生效拍号（含）。
    pub at_tick: u32,
    /// 逐相相对阶跃，例如 `[-0.25, 0.0, 0.0]`。
    pub delta: [f64; 3],
}

/// 闭环 SIL 配置；全部物理量都显式，不读硬件。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClosedLoopConfig {
    /// 仿真拍数（每拍 50 µs）。
    pub ticks: u32,
    /// 转速模式。
    pub speed: SpeedMode,
    /// d 轴电流目标，单位 A。
    pub id_ref_a: f64,
    /// q 轴电流目标，单位 A。
    pub iq_ref_a: f64,
    /// 三相真实灵敏度 `S_k`（未归一化，TLS 只观测归一化后的值）。
    pub gains: [f64; 3],
    /// C0 上电零位，单位 ADC 码。
    pub boot_offset_code: [u16; 3],
    /// C0 之后的残余零位，单位 A。
    pub offset_amps: [f64; 3],
    /// 高斯噪声标准差，单位 A。
    pub sigma_amps: f64,
    /// 线性热漂移，单位 1/s（逐相相对变化率）。
    pub drift_per_s: [f64; 3],
    /// 热漂移起始拍号；之前灵敏度保持不变。
    pub drift_start_tick: u32,
    /// 运行中灵敏度阶跃；`None` 表示无阶跃。
    pub gain_step: Option<GainStep>,
    /// A 相采样通道断开拍号（`None` 表示不断开）。
    pub open_phase_tick: Option<u32>,
    /// 是否启用 TLS 标定与发布。
    pub enable_tls: bool,
    /// 是否启用生产死区补偿（仍受 `calib_converged` 门控）。
    pub deadtime_comp: bool,
    /// 被控对象逆变器死区时间，单位 s；0 表示理想无死区。
    pub deadtime_s: f64,
    /// 占空比预装载延迟：0 = 当拍生效，1 = 下一拍生效。
    pub pwm_latency_ticks: u8,
    /// 是否录制 12 B 原始帧。
    pub record_frames: bool,
    /// PRNG 种子。
    pub seed: u64,
    /// 每拍 RK4 子步数。
    pub substeps: u8,
    /// 指标窗口长度，单位拍。
    pub metrics_window_ticks: u32,
    /// 启动时先发布中性标定，仅用于"已有 C0/C6 档案"的消融基线。
    pub preloaded_calibration: bool,
}

impl ClosedLoopConfig {
    /// 标称工况：200 rpm、`i_q = 0.9 A`、`S = [1.03, 0.975, 1.0]`。
    ///
    /// 该点在 8.31 V 控制圆内，但逐相峰值占空比约 0.784 > `TLS_CAL_D_MAX = 0.75`；
    /// 真实 3 mA 噪声下 0.9 A 的冷启动 holdout 也拒绝窗口，闭环收敛验证放在
    /// 120 rpm / 0.7 A。
    pub fn nominal() -> Self {
        Self {
            ticks: 8_000,
            speed: SpeedMode::FixedMechRpm(200.0),
            id_ref_a: 0.0,
            iq_ref_a: 0.9,
            gains: [1.03, 0.975, 1.0],
            boot_offset_code: [hw::ADC_MIDSCALE_CODE as u16; 3],
            offset_amps: [0.0; 3],
            sigma_amps: DEFAULT_SIGMA_AMPS,
            drift_per_s: [0.0; 3],
            drift_start_tick: 0,
            gain_step: None,
            open_phase_tick: None,
            enable_tls: true,
            deadtime_comp: true,
            deadtime_s: DEADTIME_S,
            pwm_latency_ticks: 1,
            record_frames: true,
            seed: 0x511A_0001,
            substeps: SIL_SUBSTEPS,
            metrics_window_ticks: 1_000,
            preloaded_calibration: false,
        }
    }

    /// 配置合法性：非有限增益、负噪声、越界零位与非法子步数都拒绝。
    pub fn validate(&self) -> Result<(), String> {
        if crate::normalize_gains(self.gains).is_none() {
            return Err(format!("gains 必须为有限正数：{:?}", self.gains));
        }
        if !self.sigma_amps.is_finite() || self.sigma_amps < 0.0 {
            return Err(format!("sigma_amps 非法：{}", self.sigma_amps));
        }
        if self.drift_per_s.iter().any(|rate| !rate.is_finite()) {
            return Err("drift_per_s 含非有限值".to_string());
        }
        if self.offset_amps.iter().any(|offset| !offset.is_finite()) {
            return Err("offset_amps 含非有限值".to_string());
        }
        if self.boot_offset_code.iter().any(|code| *code > 4_095) {
            return Err("boot_offset_code 超出 12 bit 范围".to_string());
        }
        if !(1..=16).contains(&self.substeps) {
            return Err(format!("substeps 必须在 1..=16：{}", self.substeps));
        }
        if self.pwm_latency_ticks > 1 {
            return Err(format!(
                "pwm_latency_ticks 只能是 0 或 1：{}",
                self.pwm_latency_ticks
            ));
        }
        if !self.id_ref_a.is_finite() || !self.iq_ref_a.is_finite() {
            return Err("dq 目标含非有限值".to_string());
        }
        if !self.deadtime_s.is_finite() || self.deadtime_s < 0.0 {
            return Err(format!("deadtime_s 非法：{}", self.deadtime_s));
        }
        validate_speed(self.speed)
    }
}

fn validate_speed(speed: SpeedMode) -> Result<(), String> {
    match speed {
        SpeedMode::FixedMechRpm(rpm) => {
            if rpm.is_finite() {
                Ok(())
            } else {
                Err(format!("固定转速非法：{rpm}"))
            }
        }
        SpeedMode::Dynamic {
            load_torque_nm,
            viscous_b,
            initial_mech_rpm,
        } => {
            let finite =
                load_torque_nm.is_finite() && viscous_b.is_finite() && initial_mech_rpm.is_finite();
            if finite && viscous_b >= 0.0 {
                Ok(())
            } else {
                Err("Dynamic 模式负载参数非法".to_string())
            }
        }
    }
}

/// 闭环实验的结构化结论。
#[derive(Clone, Debug, PartialEq)]
pub struct ClosedLoopReport {
    /// 仿真拍数。
    pub ticks: u32,
    /// 最终已发布的活动标定增益校正因子；从未发布时为 `None`。
    pub final_gain: Option<[f32; 3]>,
    /// 全部 TLS 发布中相对**标称**真值的最大逐相误差，单位 ppm；无发布时为 `INFINITY`。
    pub max_gain_error_ppm: f64,
    /// 最终活动标定对**标称**（未漂移、未阶跃）真值 `c ∝ 1/S` 的误差，单位 ppm。
    ///
    /// 用于故障分离：阶跃/断相后该值应保持小，证明坏增益未被吸收。
    pub final_gain_error_ppm: f64,
    /// 最终活动标定对**当前时刻**真实 `c ∝ 1/S`（含漂移与阶跃）的误差，单位 ppm。
    ///
    /// 慢漂被跟踪时接近 0；漂移冻结后随真实漂移增大而增大。
    pub final_tracking_error_ppm: f64,
    /// 首次进入 800 ppm 的拍号。
    pub convergence_tick: Option<u32>,
    /// TLS 成功发布次数。
    pub promotions: u32,
    /// 最后一次成功发布的拍号。
    pub last_promotion_tick: Option<u32>,
    /// 全程平均电频率，单位 Hz（判 PE 饥饿用）。
    pub mean_electrical_hz: f64,
    /// TLS 状态直方图（通过 [`Self::status_count`] 按状态读取）。
    pub status_counts: [u32; 7],
    /// 三相采样窗全部有效的拍数（`TLS_CAL_D_MAX` 门限）。
    pub three_of_three_ticks: u32,
    /// 两相采样窗有效的拍数。
    pub two_of_three_ticks: u32,
    /// 不足两相采样窗的拍数。
    pub invalid_window_ticks: u32,
    /// 占空比超过硬件 `D_MAX` 的拍数（生产 SVPWM 已夹紧，应恒为 0）。
    pub hw_window_violation_ticks: u32,
    /// 电压圆限幅触发的拍数。
    pub saturated_ticks: u32,
    /// 原始码贴轨拍数。
    pub rail_clip_ticks: u32,
    /// 稳定窗口内真 `i_q` 均值，单位 A。
    pub iq_mean_a: f64,
    /// 稳定窗口内真 `i_q` 相对目标 RMS 误差，单位 A。
    pub iq_rms_error_a: f64,
    /// 收敛前窗口 `2·f_e` 幅值，单位 A。
    pub iq_h2_before_a: f64,
    /// 末窗 `2·f_e` 幅值，单位 A。
    pub iq_h2_after_a: f64,
    /// 末窗 `6·f_e` 幅值（死区畸变主瓣），单位 A。
    pub iq_h6_after_a: f64,
    /// 末窗 A 相 `5·f_e` 幅值，单位 A。
    pub phase_h5_after_a: f64,
    /// 末窗 A 相 `7·f_e` 幅值，单位 A。
    pub phase_h7_after_a: f64,
    /// 观测到的占空比峰值。
    pub duty_peak: f64,
    /// 跳闸次数（一次锁存后不再增加）。
    pub trip_count: u32,
    /// 首次跳闸拍号。
    pub trip_tick: Option<u32>,
    /// 首次跳闸原因。
    pub trip_reason: Option<TripReason>,
    /// 末拍机械转速，单位 rpm。
    pub final_speed_mech_rpm: f64,
    /// 录制的 12 B 帧；`record_frames == false` 时为空。
    pub frames: Vec<RawTraceFrame>,
}

impl ClosedLoopReport {
    /// 指定 TLS 状态的计数。
    pub fn status_count(&self, status: TlsGateStatus) -> u32 {
        self.status_counts
            .get(status_index(status))
            .copied()
            .unwrap_or(0)
    }
}

fn status_index(status: TlsGateStatus) -> usize {
    match status {
        TlsGateStatus::Warmup => 0,
        TlsGateStatus::InsufficientPe => 1,
        TlsGateStatus::FaultSeparated => 2,
        TlsGateStatus::RateLimited => 3,
        TlsGateStatus::HoldoutRejected => 4,
        TlsGateStatus::ConsistentPending => 5,
        TlsGateStatus::Ready => 6,
    }
}

/// 五段工况包线的分类结果。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OperatingRegime {
    /// TLS 收敛且误差在 800 ppm 内。
    R1Converged,
    /// 激励/二阶主子空间不足，零发布。
    R2WeakPe,
    /// 电压圆饱和或标定采样窗不足。
    R3WindowOrSat,
    /// 跳闸、贴轨或故障分离。
    R4FaultOrClip,
    /// 有发布但未在窗口内收敛。
    R5SlowOrUnconverged,
}

impl OperatingRegime {
    /// 报告与 CSV 使用的稳定标签。
    pub const fn label(self) -> &'static str {
        match self {
            Self::R1Converged => "R1_Converged",
            Self::R2WeakPe => "R2_WeakPE",
            Self::R3WindowOrSat => "R3_WindowOrSat",
            Self::R4FaultOrClip => "R4_FaultOrClip",
            Self::R5SlowOrUnconverged => "R5_SlowOrUnconverged",
        }
    }
}

/// 从报告指标分类五段包线；阈值与测试/扫描共用同一份判据。
pub fn classify_operating_regime(report: &ClosedLoopReport) -> OperatingRegime {
    let ticks = report.ticks.max(1);
    let fault_ticks = report.status_count(TlsGateStatus::FaultSeparated);
    if report.trip_count > 0 || report.rail_clip_ticks > 0 || fault_ticks * 5 > ticks {
        return OperatingRegime::R4FaultOrClip;
    }
    if report.saturated_ticks > 0 || report.three_of_three_ticks * 10 < ticks * 6 {
        return OperatingRegime::R3WindowOrSat;
    }
    if report.promotions == 0 && pe_starved(report) {
        return OperatingRegime::R2WeakPe;
    }
    if report.convergence_tick.is_some() && report.final_gain_error_ppm <= CONVERGENCE_PPM {
        OperatingRegime::R1Converged
    } else {
        OperatingRegime::R5SlowOrUnconverged
    }
}

/// 由 TLS 窗口物理边界判断激励是否可能不足：转速过低或电流幅值过小。
fn pe_starved(report: &ClosedLoopReport) -> bool {
    let ratio = f64::from(policy::TLS_PE_RATIO_MIN);
    let half_arc = (15.0 * ratio).sqrt();
    let window_seconds = f64::from(policy::TLS_WINDOW_SAMPLES) * T_PWM_S;
    let min_hz = half_arc / (PI * window_seconds);
    let min_amps = (f64::from(policy::TLS_PE_LAM1_MIN_A2) / 0.75).sqrt();
    report.mean_electrical_hz < min_hz || report.iq_mean_a.abs() < min_amps
}

/// 被控对象状态：dq 电流、机械角速度与电角度。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PlantState {
    /// d 轴电流，单位 A。
    pub i_d: f64,
    /// q 轴电流，单位 A。
    pub i_q: f64,
    /// 机械角速度，单位 rad/s。
    pub omega_m: f64,
    /// 电角度，单位 rad。
    pub theta_e: f64,
}

/// 被控对象导数，字段含义与 [`PlantState`] 一一对应。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PlantDeriv {
    /// d 轴电流导数，单位 A/s。
    pub i_d: f64,
    /// q 轴电流导数，单位 A/s。
    pub i_q: f64,
    /// 机械角加速度，单位 rad/s²。
    pub omega_m: f64,
    /// 电角速度，单位 rad/s。
    pub theta_e: f64,
}

/// `Coast` 时电流幅值低于它即认为体二极管已截止，保持 0 A。
const COAST_SNAP_A: f64 = 0.07;

/// 高阻续流末端的体二极管截止：幅值低于阈值时把电流钉到 0。
pub fn snap_coast(mut state: PlantState) -> PlantState {
    let magnitude = (state.i_d * state.i_d + state.i_q * state.i_q).sqrt();
    if magnitude <= COAST_SNAP_A {
        state.i_d = 0.0;
        state.i_q = 0.0;
    }
    state
}

fn advance(state: PlantState, deriv: PlantDeriv, scale: f64) -> PlantState {
    PlantState {
        i_d: state.i_d + deriv.i_d * scale,
        i_q: state.i_q + deriv.i_q * scale,
        omega_m: state.omega_m + deriv.omega_m * scale,
        theta_e: state.theta_e + deriv.theta_e * scale,
    }
}

/// 把 dq 电流投影到三相，星形浮中性点下三者和为零。
pub fn phase_currents(state: PlantState) -> [Amps; 3] {
    let (sin, cos) = state.theta_e.sin_cos();
    let alpha = state.i_d * cos - state.i_q * sin;
    let beta = state.i_d * sin + state.i_q * cos;
    let current_a = alpha;
    let current_b = 0.5 * (-alpha + 3.0_f64.sqrt() * beta);
    let current_c = -current_a - current_b;
    [
        Amps::new(current_a),
        Amps::new(current_b),
        Amps::new(current_c),
    ]
}

fn smooth_sign(current_amps: f64) -> f64 {
    (current_amps / DEADTIME_SMOOTH_WIDTH_A).clamp(-1.0, 1.0)
}

/// 死区造成的逐相电压降，符号随电流方向平滑翻转。
pub fn deadtime_phase_volts(state: PlantState, deadtime: Seconds) -> [Volts; 3] {
    let [current_a, current_b, current_c] = phase_currents(state);
    let duty_loss = deadtime / Seconds::new(T_PWM_S);
    let amplitude = Volts::new(duty_loss * VBUS_V);
    [
        amplitude * smooth_sign(current_a.raw()),
        amplitude * smooth_sign(current_b.raw()),
        amplitude * smooth_sign(current_c.raw()),
    ]
}

/// 桥臂输出在 dq 轴的端子电压；高阻与主动短路都给出 0 V 端子。
pub fn inverter_voltage_dq(
    bridge: &BridgeState,
    state: PlantState,
    deadtime: Seconds,
) -> (Volts, Volts) {
    let BridgeState::Drive(duty) = *bridge else {
        return (Volts::new(0.0), Volts::new(0.0));
    };
    let [duty_a, duty_b, duty_c] = duty;
    let duty_common = (duty_a + duty_b + duty_c) / 3.0;
    let [drop_a, drop_b, drop_c] = deadtime_phase_volts(state, deadtime);
    let vbus = Volts::new(VBUS_V);
    let phase_a = vbus * (duty_a - duty_common) - drop_a;
    let phase_b = vbus * (duty_b - duty_common) - drop_b;
    let phase_c = vbus * (duty_c - duty_common) - drop_c;
    let neutral = (phase_a.raw() + phase_b.raw() + phase_c.raw()) / 3.0;
    let alpha = phase_a.raw() - neutral;
    let beta = (phase_a.raw() + 2.0 * phase_b.raw()) / 3.0_f64.sqrt();
    let (sin, cos) = state.theta_e.sin_cos();
    (
        Volts::new(cos * alpha + sin * beta),
        Volts::new(cos * beta - sin * alpha),
    )
}

fn coast_current_derivative(state: PlantState) -> (f64, f64) {
    let magnitude = (state.i_d * state.i_d + state.i_q * state.i_q).sqrt();
    if !magnitude.is_finite() || magnitude <= COAST_SNAP_A {
        return (0.0, 0.0);
    }
    let decay = (VBUS_V / 2.0) / MOTOR_PHASE_L_H / magnitude;
    (-decay * state.i_d, -decay * state.i_q)
}

/// 电磁转矩，单位 N·m。
pub fn electromagnetic_torque_nm(i_q: Amps) -> f64 {
    1.5 * f64::from(POLE_PAIRS) * f64::from(FLUX_WB) * i_q.raw()
}

/// PMSM dq 状态导数；`BridgeState` 决定端子电压，高阻走独立续流模型。
pub fn plant_derivative(
    state: PlantState,
    bridge: BridgeState,
    mode: SpeedMode,
    deadtime: Seconds,
) -> PlantDeriv {
    let pole_pairs = f64::from(POLE_PAIRS);
    let flux = f64::from(FLUX_WB);
    let omega_e = pole_pairs * state.omega_m;
    let i_d = state.i_d;
    let i_q = state.i_q;
    let (di_d, di_q) = match bridge {
        BridgeState::HiZCoast => coast_current_derivative(state),
        BridgeState::Drive(_) | BridgeState::ActiveBrake => {
            let (v_d, v_q) = inverter_voltage_dq(&bridge, state, deadtime);
            let v_d = v_d.raw();
            let v_q = v_q.raw();
            (
                (v_d - MOTOR_PHASE_R_OHM * i_d + omega_e * MOTOR_PHASE_L_H * i_q) / MOTOR_PHASE_L_H,
                (v_q - MOTOR_PHASE_R_OHM * i_q - omega_e * (MOTOR_PHASE_L_H * i_d + flux))
                    / MOTOR_PHASE_L_H,
            )
        }
    };
    let (d_omega_m, d_theta_e) = match mode {
        SpeedMode::FixedMechRpm(_) => (0.0, omega_e),
        SpeedMode::Dynamic {
            load_torque_nm,
            viscous_b,
            ..
        } => {
            let torque = electromagnetic_torque_nm(Amps::new(i_q));
            let inertia = f64::from(ROTOR_INERTIA_KG_M2);
            (
                (torque - viscous_b * state.omega_m - load_torque_nm) / inertia,
                omega_e,
            )
        }
    };
    PlantDeriv {
        i_d: di_d,
        i_q: di_q,
        omega_m: d_omega_m,
        theta_e: d_theta_e,
    }
}

/// 单步经典 RK4；`dt` 是电学子步，单位 s。
pub fn rk4_step(
    state: PlantState,
    bridge: BridgeState,
    mode: SpeedMode,
    deadtime: Seconds,
    dt: f64,
) -> PlantState {
    let k1 = plant_derivative(state, bridge, mode, deadtime);
    let k2 = plant_derivative(advance(state, k1, dt * 0.5), bridge, mode, deadtime);
    let k3 = plant_derivative(advance(state, k2, dt * 0.5), bridge, mode, deadtime);
    let k4 = plant_derivative(advance(state, k3, dt), bridge, mode, deadtime);
    let sixth = dt / 6.0;
    PlantState {
        i_d: state.i_d + sixth * (k1.i_d + 2.0 * k2.i_d + 2.0 * k3.i_d + k4.i_d),
        i_q: state.i_q + sixth * (k1.i_q + 2.0 * k2.i_q + 2.0 * k3.i_q + k4.i_q),
        omega_m: state.omega_m
            + sixth * (k1.omega_m + 2.0 * k2.omega_m + 2.0 * k3.omega_m + k4.omega_m),
        theta_e: state.theta_e
            + sixth * (k1.theta_e + 2.0 * k2.theta_e + 2.0 * k3.theta_e + k4.theta_e),
    }
}

fn duty_of(modulation: contracts::motor::protocol_types::ClampedModulation) -> f64 {
    (f64::from(modulation.get().to_ratio()) + 1.0) * 0.5
}

fn sensitivity_at(config: &ClosedLoopConfig, tick: u32) -> [f64; 3] {
    let elapsed_ticks = tick.saturating_sub(config.drift_start_tick);
    let seconds = f64::from(elapsed_ticks) * T_PWM_S;
    let [gain_a, gain_b, gain_c] = config.gains;
    let [drift_a, drift_b, drift_c] = config.drift_per_s;
    let mut values = [
        gain_a * (1.0 + drift_a * seconds),
        gain_b * (1.0 + drift_b * seconds),
        gain_c * (1.0 + drift_c * seconds),
    ];
    if let Some(step) = config.gain_step {
        if tick >= step.at_tick {
            let [gain_now_a, gain_now_b, gain_now_c] = values;
            let [delta_a, delta_b, delta_c] = step.delta;
            values = [
                gain_now_a * (1.0 + delta_a),
                gain_now_b * (1.0 + delta_b),
                gain_now_c * (1.0 + delta_c),
            ];
        }
    }
    values
}

/// 12 bit ADC 量化：模拟电流加噪声后按每码安培数取整，返回码与贴轨标记。
pub fn quantize(analog: Amps, noise: Amps, base_code: u16) -> (u16, bool) {
    let scale = AmpsPerLsb::new(crate::amps_per_lsb());
    let offset: Lsb = (analog + noise) / scale;
    let value = f64::from(base_code) + offset.raw();
    let rounded = value.round().clamp(0.0, ADC_MAX_CODE);
    let code = rounded as u16;
    let rail = !(policy::TLS_RAIL_LOW_CODE..=policy::TLS_RAIL_HIGH_CODE).contains(&code);
    (code, rail)
}

fn rc_update_ratio(y_prev: Amps, x_prev: Amps, x_next: Amps, ratio: f64) -> Amps {
    let decay = (-ratio).exp();
    let ramp = (1.0 - decay) / ratio;
    x_next - (x_next - x_prev) * ramp + (y_prev - x_prev) * decay
}

/// 一阶 RC 对线性斜坡输入的精确单步响应；`dt >> tau` 时仍保留 `tau·slope` 滞后。
pub fn rc_update(y_prev: Amps, x_prev: Amps, x_next: Amps, dt: Seconds, tau: Seconds) -> Amps {
    let ratio = dt / tau;
    if !ratio.is_finite() || ratio <= 0.0 {
        return x_next;
    }
    rc_update_ratio(y_prev, x_prev, x_next, ratio)
}

/// 同 [`rc_update`]，但先拒绝退化的零阶保持步长比。
pub fn rc_update_checked(
    y_prev: Amps,
    x_prev: Amps,
    x_next: Amps,
    dt: Seconds,
    tau: Seconds,
) -> Result<Amps, String> {
    let guard = crate::units::assert_rc_resolution(dt, tau)?;
    Ok(rc_update_ratio(y_prev, x_prev, x_next, guard.ratio()))
}

fn truth_correction(gains: [f64; 3]) -> Option<[f64; 3]> {
    let [gain_a, gain_b, gain_c] = gains;
    let finite = gain_a.is_finite()
        && gain_b.is_finite()
        && gain_c.is_finite()
        && gain_a > 0.0
        && gain_b > 0.0
        && gain_c > 0.0;
    if !finite {
        return None;
    }
    let [inverse_a, inverse_b, inverse_c] = [1.0 / gain_a, 1.0 / gain_b, 1.0 / gain_c];
    let sum = inverse_a + inverse_b + inverse_c;
    Some([
        3.0 * inverse_a / sum,
        3.0 * inverse_b / sum,
        3.0 * inverse_c / sum,
    ])
}

fn gain_error_ppm(actual: [f32; 3], truth: [f64; 3]) -> f64 {
    let [actual_a, actual_b, actual_c] = actual;
    let [truth_a, truth_b, truth_c] = truth;
    let error_a = (f64::from(actual_a) - truth_a).abs() / truth_a;
    let error_b = (f64::from(actual_b) - truth_b).abs() / truth_b;
    let error_c = (f64::from(actual_c) - truth_c).abs() / truth_c;
    1.0e6 * error_a.max(error_b).max(error_c)
}

fn mean_of(samples: &[f64], start: usize, end: usize) -> f64 {
    let available = samples.len().saturating_sub(start);
    let count = end.saturating_sub(start).min(available);
    if count == 0 {
        return 0.0;
    }
    let sum: f64 = samples.iter().skip(start).take(count).sum();
    sum / count as f64
}

fn harmonic_amplitude(samples: &[f64], start: usize, end: usize, freq_hz: f64) -> f64 {
    let available = samples.len().saturating_sub(start);
    let count = end.saturating_sub(start).min(available);
    if count < 4 || !freq_hz.is_finite() || freq_hz <= 0.0 {
        return 0.0;
    }
    let mean = mean_of(samples, start, end);
    let step = TAU * freq_hz * T_PWM_S;
    let span = (count - 1) as f64;
    let mut weight_sum = 0.0;
    let mut real = 0.0;
    let mut imaginary = 0.0;
    for (index, value) in samples.iter().skip(start).take(count).enumerate() {
        let weight = 0.5 - 0.5 * (TAU * index as f64 / span).cos();
        let phase = step * index as f64;
        let centred = value - mean;
        real += weight * centred * phase.cos();
        imaginary -= weight * centred * phase.sin();
        weight_sum += weight;
    }
    if weight_sum <= 0.0 {
        return 0.0;
    }
    2.0 * (real * real + imaginary * imaginary).sqrt() / weight_sum
}

#[derive(Clone, Copy, Debug, Default)]
struct SteadyMetrics {
    iq_mean_a: f64,
    iq_rms_error_a: f64,
    h2_before: f64,
    h2_after: f64,
    h6_after: f64,
    phase_h5_after: f64,
    phase_h7_after: f64,
}

fn steady_metrics(
    config: &ClosedLoopConfig,
    iq: &[f64],
    phase_a: &[f64],
    omega_e: &[f64],
    convergence_tick: Option<u32>,
) -> SteadyMetrics {
    let total = iq.len();
    if total == 0 {
        return SteadyMetrics::default();
    }
    let window = (config.metrics_window_ticks as usize).min(total);
    let after_start = total - window;
    let after_end = total;
    let f_after = mean_of(omega_e, after_start, after_end) / TAU;
    let centre = convergence_tick
        .map(|tick| tick as usize)
        .unwrap_or(total / 2)
        .min(total);
    let before_len = window.min(centre);
    let before_start = centre - before_len;
    let f_before = mean_of(omega_e, before_start, centre) / TAU;
    let mut squared_error = 0.0;
    for value in iq.iter().skip(after_start).take(window) {
        let error = value - config.iq_ref_a;
        squared_error += error * error;
    }
    let rms = (squared_error / window as f64).sqrt();
    SteadyMetrics {
        iq_mean_a: mean_of(iq, after_start, after_end),
        iq_rms_error_a: rms,
        h2_before: harmonic_amplitude(iq, before_start, centre, 2.0 * f_before),
        h2_after: harmonic_amplitude(iq, after_start, after_end, 2.0 * f_after),
        h6_after: harmonic_amplitude(iq, after_start, after_end, 6.0 * f_after),
        phase_h5_after: harmonic_amplitude(phase_a, after_start, after_end, 5.0 * f_after),
        phase_h7_after: harmonic_amplitude(phase_a, after_start, after_end, 7.0 * f_after),
    }
}

struct RuntimeChain {
    fast: FastLoop,
    safety: SafetySupervisor,
    bank: CalibrationBank,
    active: ActiveCalibration,
}

struct PromotionBook {
    generation: u32,
    promotions: u32,
    max_error_ppm: f64,
    convergence_tick: Option<u32>,
    last_promotion_tick: Option<u32>,
}

impl PromotionBook {
    const fn new() -> Self {
        Self {
            generation: 0,
            promotions: 0,
            max_error_ppm: f64::INFINITY,
            convergence_tick: None,
            last_promotion_tick: None,
        }
    }

    fn promote(
        &mut self,
        chain: &mut RuntimeChain,
        tls: &mut TlsGainGate,
        truth: Option<[f64; 3]>,
        tick: u32,
    ) {
        let Some(candidate) = tls.candidate() else {
            return;
        };
        let next_generation = self.generation.saturating_add(1);
        let calibration = candidate.into_active(next_generation);
        let Some(permit) = chain.safety.authorize_promotion(&calibration) else {
            return;
        };
        if !chain.bank.publish(calibration, permit) {
            return;
        }
        self.generation = next_generation;
        self.promotions = self.promotions.saturating_add(1);
        self.last_promotion_tick = Some(tick);
        chain.active = calibration;
        chain.fast.set_calibration(&calibration);
        if let Some(expected) = truth {
            let error = gain_error_ppm(calibration.gain, expected);
            self.max_error_ppm = if self.max_error_ppm.is_finite() {
                self.max_error_ppm.max(error)
            } else {
                error
            };
            if self.convergence_tick.is_none() && error <= CONVERGENCE_PPM {
                self.convergence_tick = Some(tick);
            }
        }
    }
}

/// 运行一次闭环物理 SIL。
pub fn run_closed_loop(config: &ClosedLoopConfig) -> Result<ClosedLoopReport, String> {
    config.validate()?;
    let truth = truth_correction(config.gains);
    let [boot_a, boot_b, boot_c] = config.boot_offset_code;
    let boot_f32 = [f32::from(boot_a), f32::from(boot_b), f32::from(boot_c)];
    let initial_calibration = ActiveCalibration::new(0, [1.0; 3], boot_f32);
    let Some(mut fast) = FastLoop::new(SenseParams::nominal(), WK4310H, policy::CURRENT_BW_RAD_S)
    else {
        return Err("FastLoop 构造失败".to_string());
    };
    fast.set_calibration(&initial_calibration);
    let mut chain = RuntimeChain {
        fast,
        safety: SafetySupervisor::with_boot_offset(boot_f32),
        bank: CalibrationBank::new(),
        active: initial_calibration,
    };
    let mut book = PromotionBook::new();
    let mut tls = TlsGainGate::new_with_offset(boot_f32);
    let mut trip_count = 0_u32;
    let mut trip_tick = None;
    let mut trip_reason = None;

    if config.preloaded_calibration {
        let seeded = ActiveCalibration::new(1, [1.0; 3], boot_f32);
        if let Some(permit) = chain.safety.authorize_promotion(&seeded) {
            if chain.bank.publish(seeded, permit) {
                book.generation = 1;
                chain.active = seeded;
                chain.fast.set_calibration(&seeded);
            }
        }
    }

    let deadtime_config =
        DeadtimeCompConfig::from_timing(config.deadtime_s as f32, T_PWM_S as f32, DEADTIME_HYST_A);
    let initial_rpm = match config.speed {
        SpeedMode::FixedMechRpm(rpm) => rpm,
        SpeedMode::Dynamic {
            initial_mech_rpm, ..
        } => initial_mech_rpm,
    };
    let mut plant = PlantState {
        i_d: 0.0,
        i_q: 0.0,
        omega_m: rpm_to_rad_s(initial_rpm),
        theta_e: 0.0,
    };
    let mut frontend = [Amps::new(0.0); 3];
    let mut drive = BridgeState::Drive([0.5_f64; 3]);
    let mut queued = BridgeState::Drive([0.5_f64; 3]);
    let mut prng = Lcg::new(config.seed);

    let capacity = usize::try_from(config.ticks).unwrap_or(0);
    let mut iq_samples = Vec::with_capacity(capacity);
    let mut phase_a_samples = Vec::with_capacity(capacity);
    let mut omega_samples = Vec::with_capacity(capacity);
    let mut frames = Vec::with_capacity(if config.record_frames { capacity } else { 0 });

    let mut status_counts = [0_u32; 7];
    let mut three_of_three = 0_u32;
    let mut two_of_three = 0_u32;
    let mut invalid_window = 0_u32;
    let mut hw_violations = 0_u32;
    let mut saturated_ticks = 0_u32;
    let mut rail_clip_ticks = 0_u32;
    let mut duty_peak = 0.0_f64;
    let max_volts = (2.0 * f64::from(hw::D_MAX) - 1.0) / 3.0_f64.sqrt() * VBUS_V;
    let sub_dt = T_PWM_S / f64::from(config.substeps);

    for tick in 0..config.ticks {
        let [phase_true_a, _, _] = phase_currents(plant);
        iq_samples.push(plant.i_q);
        phase_a_samples.push(phase_true_a.raw());
        omega_samples.push(f64::from(POLE_PAIRS) * plant.omega_m);

        let [filtered_a, filtered_b, filtered_c] = frontend;
        let [sense_a, sense_b, sense_c] = sensitivity_at(config, tick);
        let [offset_a, offset_b, offset_c] = config.offset_amps;
        let open = config.open_phase_tick.is_some_and(|onset| tick >= onset);
        let analog_a = if open {
            0.0
        } else {
            sense_a * filtered_a.raw()
        } + offset_a;
        let analog_b = sense_b * filtered_b.raw() + offset_b;
        let analog_c = sense_c * filtered_c.raw() + offset_c;
        let noise_a = prng.gaussian() * config.sigma_amps;
        let noise_b = prng.gaussian() * config.sigma_amps;
        let noise_c = prng.gaussian() * config.sigma_amps;
        let (code_a, rail_a) = quantize(Amps::new(analog_a), Amps::new(noise_a), boot_a);
        let (code_b, rail_b) = quantize(Amps::new(analog_b), Amps::new(noise_b), boot_b);
        let (code_c, rail_c) = quantize(Amps::new(analog_c), Amps::new(noise_c), boot_c);
        let code = [code_a, code_b, code_c];
        let rail_clip = rail_a || rail_b || rail_c;
        if rail_clip {
            rail_clip_ticks = rail_clip_ticks.saturating_add(1);
        }

        let window = match drive {
            BridgeState::Drive([duty_a, duty_b, duty_c]) => {
                duty_peak = duty_peak.max(duty_a).max(duty_b).max(duty_c);
                let hardware_limit = f64::from(hw::D_MAX) + 2.0 / 32_768.0;
                if duty_a > hardware_limit || duty_b > hardware_limit || duty_c > hardware_limit {
                    hw_violations = hw_violations.saturating_add(1);
                }
                WindowMask::from_duty(
                    [duty_a as f32, duty_b as f32, duty_c as f32],
                    policy::TLS_CAL_D_MAX,
                )
            }
            BridgeState::HiZCoast | BridgeState::ActiveBrake => WindowMask { valid: [false; 3] },
        };
        let class = window.classify();
        match class {
            SampleClass::ThreeOfThree => three_of_three = three_of_three.saturating_add(1),
            SampleClass::TwoOfThree { .. } => two_of_three = two_of_three.saturating_add(1),
            SampleClass::Invalid => invalid_window = invalid_window.saturating_add(1),
        }
        let sense = SenseParams::from_active_calibration(&chain.active);
        let measured = sense_currents(&sense, code);
        let _ = reconstruct_ctl(measured, class);

        let was_armed = !chain.safety.verdict().is_tripped();
        let verdict = chain.safety.evaluate_raw(RawSafetyInput {
            code,
            window_ok: true,
            adc_ok: true,
            tick,
        });
        if was_armed && verdict.is_tripped() {
            trip_count = trip_count.saturating_add(1);
            if trip_tick.is_none() {
                trip_tick = Some(tick);
                trip_reason = verdict.reason;
            }
        }
        let armed = !verdict.is_tripped();

        if armed && config.enable_tls {
            let status = tls.step(TlsSampleInput {
                code,
                window_all_three: matches!(class, SampleClass::ThreeOfThree),
                reconstructed: false,
                rail_clip,
            });
            record_status(&mut status_counts, status);
            if status == TlsGateStatus::Ready {
                book.promote(&mut chain, &mut tls, truth, tick);
            }
        }

        let mut next_drive = BridgeState::HiZCoast;
        if armed {
            let input = FastInput {
                code,
                theta_e_rad: plant.theta_e as f32,
                omega_e_rad_s: (f64::from(POLE_PAIRS) * plant.omega_m) as f32,
                target: DqTarget {
                    d_amps: config.id_ref_a as f32,
                    q_amps: config.iq_ref_a as f32,
                },
                vbus_v: VBUS_V as f32,
                inv_vbus: (1.0 / VBUS_V) as f32,
                dt_s: T_PWM_S as f32,
            };
            let output = if config.deadtime_comp {
                chain.fast.step_with_deadtime(input, deadtime_config)
            } else {
                chain.fast.step(input)
            };
            if let Some(result) = output {
                let magnitude_squared = f64::from(result.v_dq.d_v) * f64::from(result.v_dq.d_v)
                    + f64::from(result.v_dq.q_v) * f64::from(result.v_dq.q_v);
                let saturation_margin = (max_volts - 1.0e-3).max(0.0);
                if magnitude_squared >= saturation_margin * saturation_margin {
                    saturated_ticks = saturated_ticks.saturating_add(1);
                }
                let [mod_a, mod_b, mod_c] = result.duty;
                let command = BridgeState::Drive([duty_of(mod_a), duty_of(mod_b), duty_of(mod_c)]);
                if config.pwm_latency_ticks == 0 {
                    next_drive = command;
                } else {
                    next_drive = queued;
                    queued = command;
                }
            } else {
                queued = BridgeState::HiZCoast;
            }
        } else {
            queued = BridgeState::HiZCoast;
        }

        if config.record_frames {
            let [valid_a, valid_b, valid_c] = window.valid;
            let mut flags = 0_u16;
            if valid_a {
                flags |= FLAG_WINDOW_A;
            }
            if valid_b {
                flags |= FLAG_WINDOW_B;
            }
            if valid_c {
                flags |= FLAG_WINDOW_C;
            }
            if rail_clip {
                flags |= FLAG_RAIL_CLIP;
            }
            if !armed {
                flags |= FLAG_TRIPPED | FLAG_FROZEN;
            }
            frames.push(RawTraceFrame { tick, code, flags });
        }

        for _ in 0..config.substeps {
            let [before_a, before_b, before_c] = phase_currents(plant);
            plant = rk4_step(
                plant,
                next_drive,
                config.speed,
                Seconds::new(config.deadtime_s),
                sub_dt,
            );
            if matches!(next_drive, BridgeState::HiZCoast) {
                plant = snap_coast(plant);
            }
            let [after_a, after_b, after_c] = phase_currents(plant);
            let [front_a, front_b, front_c] = frontend;
            let step = Seconds::new(sub_dt);
            let tau = Seconds::new(FRONTEND_TAU_S);
            frontend = [
                rc_update(front_a, before_a, after_a, step, tau),
                rc_update(front_b, before_b, after_b, step, tau),
                rc_update(front_c, before_c, after_c, step, tau),
            ];
        }
        drive = next_drive;
    }

    let metrics = steady_metrics(
        config,
        &iq_samples,
        &phase_a_samples,
        &omega_samples,
        book.convergence_tick,
    );
    let final_calibration = chain.bank.snapshot();
    let final_gain = final_calibration.map(|calibration| calibration.gain);
    let final_gain_error_ppm = match truth {
        Some(expected) => gain_error_ppm(chain.active.gain, expected),
        None => f64::INFINITY,
    };
    let final_tick = config.ticks.saturating_sub(1);
    let tracking_truth = truth_correction(sensitivity_at(config, final_tick));
    let final_tracking_error_ppm = match tracking_truth {
        Some(expected) => gain_error_ppm(chain.active.gain, expected),
        None => f64::INFINITY,
    };
    Ok(ClosedLoopReport {
        ticks: config.ticks,
        final_gain,
        max_gain_error_ppm: book.max_error_ppm,
        final_gain_error_ppm,
        final_tracking_error_ppm,
        convergence_tick: book.convergence_tick,
        promotions: book.promotions,
        last_promotion_tick: book.last_promotion_tick,
        mean_electrical_hz: mean_of(&omega_samples, 0, omega_samples.len()) / TAU,
        status_counts,
        three_of_three_ticks: three_of_three,
        two_of_three_ticks: two_of_three,
        invalid_window_ticks: invalid_window,
        hw_window_violation_ticks: hw_violations,
        saturated_ticks,
        rail_clip_ticks,
        iq_mean_a: metrics.iq_mean_a,
        iq_rms_error_a: metrics.iq_rms_error_a,
        iq_h2_before_a: metrics.h2_before,
        iq_h2_after_a: metrics.h2_after,
        iq_h6_after_a: metrics.h6_after,
        phase_h5_after_a: metrics.phase_h5_after,
        phase_h7_after_a: metrics.phase_h7_after,
        duty_peak,
        trip_count,
        trip_tick,
        trip_reason,
        final_speed_mech_rpm: plant.omega_m * 60.0 / TAU,
        frames,
    })
}

fn record_status(counts: &mut [u32; 7], status: TlsGateStatus) {
    let index = status_index(status);
    if let Some(slot) = counts.get_mut(index) {
        *slot = slot.saturating_add(1);
    }
}

#[cfg(test)]
mod tests {
    use super::{
        gain_error_ppm, harmonic_amplitude, mean_of, phase_currents, rc_update, sensitivity_at,
        truth_correction, ClosedLoopConfig,
    };
    use crate::units::{Amps, Seconds};

    #[test]
    fn rc_ramp_preserves_tau_slope_lag() {
        let step_s = super::T_PWM_S / 4.0;
        let dt = Seconds::new(step_s);
        let tau = Seconds::new(super::FRONTEND_TAU_S);
        let slope = 1_000.0;
        let mut filtered = Amps::new(0.0);
        let mut previous = Amps::new(0.0);
        for step in 1..=2_000 {
            let next = Amps::new(step as f64 * step_s * slope);
            filtered = rc_update(filtered, previous, next, dt, tau);
            previous = next;
        }
        let expected = previous.raw() - slope * tau.raw();
        assert!(
            (filtered.raw() - expected).abs() < 1.0e-8,
            "{filtered:?} vs {expected}"
        );
        assert!(filtered < previous);
    }

    #[test]
    fn nominal_truth_is_normalized_inverse_sensitivity() {
        let truth = truth_correction([1.03, 0.975, 1.0]);
        let Some([a, b, c]) = truth else {
            panic!("finite gains must produce truth");
        };
        assert!((a + b + c - 3.0).abs() < 1.0e-12);
        assert!(a < 1.0 && b > 1.0);
        assert!(gain_error_ppm([a as f32, b as f32, c as f32], [a, b, c]) < 100.0);
    }

    #[test]
    fn unbalanced_dq_currents_sum_to_zero() {
        for degrees in [0.0_f64, 37.0, 123.0, 359.0] {
            let radians = degrees * std::f64::consts::PI / 180.0;
            let state = super::PlantState {
                i_d: 0.3,
                i_q: -1.2,
                omega_m: 0.0,
                theta_e: radians,
            };
            let [a, b, c] = phase_currents(state);
            assert!((a.raw() + b.raw() + c.raw()).abs() < 1.0e-12);
        }
    }

    #[test]
    fn gain_step_and_drift_compose_multiplicatively() {
        let mut config = ClosedLoopConfig::nominal();
        config.gains = [1.0; 3];
        config.drift_per_s = [0.01, 0.0, 0.0];
        config.gain_step = Some(super::GainStep {
            at_tick: 1_000,
            delta: [-0.25, 0.0, 0.0],
        });
        let before = sensitivity_at(&config, 500);
        let after = sensitivity_at(&config, 1_000);
        assert!((before[0] - (1.0 + 0.01 * 500.0 * super::T_PWM_S)).abs() < 1.0e-12);
        let drifted = 1.0 + 0.01 * 1_000.0 * super::T_PWM_S;
        assert!((after[0] - drifted * 0.75).abs() < 1.0e-12);
        assert_eq!(config.validate(), Ok(()));
    }

    #[test]
    fn harmonic_amplitude_recovers_synthetic_tone() {
        let dt = super::T_PWM_S;
        let freq = 93.0;
        let samples: Vec<f64> = (0..2_000)
            .map(|index| {
                let time = index as f64 * dt;
                0.7 + 0.02 * (2.0 * std::f64::consts::PI * freq * time).sin()
            })
            .collect();
        let amplitude = harmonic_amplitude(&samples, 0, samples.len(), freq);
        assert!((amplitude - 0.02).abs() < 2.0e-4, "amplitude={amplitude}");
        assert!((mean_of(&samples, 0, samples.len()) - 0.7).abs() < 1.0e-3);
    }
}
