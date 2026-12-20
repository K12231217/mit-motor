//! 一阶闭环物理被控对象 SIL：PMSM dq ODE + 非理想逆变器 + 真实生产控制链。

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
use foc_fast_core::motor::chain_fast::FastLoop;
use foc_fast_core::motor::chain_mit::{mit_impedance, MitCommand, MitFeedback, MitLimits};
use foc_fast_core::motor::chain_sampling::{SampleClass, WindowMask};
use foc_fast_core::motor::chain_sense::SenseParams;
use foc_fast_core::motor::chain_svpwm::DeadtimeCompState;
use motor_safety::{CalibrationBank, RawSafetyInput, SafetySupervisor};

use crate::units::{Amps, AmpsPerLsb, BridgeState, Lsb, Seconds, Volts};
use crate::{
    calibration_converged, deadtime_config, fast_input, hann_amplitude, step_with_deadtime, Lcg,
    ADC_MAX_CODE, DEADTIME_S, DEFAULT_SIGMA_AMPS, FRONTEND_TAU_S, MOTOR_PHASE_L_H,
    MOTOR_PHASE_R_OHM, T_PWM_S, VBUS_V,
};

pub const SIL_SUBSTEPS: u8 = 4;
pub const CONVERGENCE_PPM: f64 = 800.0;
const DEADTIME_SMOOTH_WIDTH_A: f64 = 0.015;
const COAST_SNAP_A: f64 = 0.07;
const MIT_CTRL_DIV: u32 = 10;
const MT6701_OMEGA_ALPHA: f64 = 0.25;

fn rpm_to_rad_s(rpm: f64) -> f64 {
    rpm * TAU / 60.0
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SpeedMode {
    FixedMechRpm(f64),
    Dynamic {
        load_torque_nm: f64,
        viscous_b: f64,
        initial_mech_rpm: f64,
    },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GainStep {
    pub at_tick: u32,
    pub delta: [f64; 3],
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MitGains {
    pub kp_nm_per_rad: f64,
    pub kd_nm_s_per_rad: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MitTrajectory {
    Constant {
        theta_rad: f64,
        omega_rad_s: f64,
    },
    Sine {
        theta0_rad: f64,
        omega_rad_s: f64,
        amplitude_rad: f64,
        freq_hz: f64,
    },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MitReference {
    pub trajectory: MitTrajectory,
    pub tau_ff_nm: f64,
}

impl MitReference {
    /// 返回 `(theta_des_rad, omega_des_rad_s)`；正弦轨迹对时间求导得到速度前馈。
    pub fn sample(&self, seconds: f64) -> (f64, f64) {
        match self.trajectory {
            MitTrajectory::Constant {
                theta_rad,
                omega_rad_s,
            } => (theta_rad, omega_rad_s),
            MitTrajectory::Sine {
                theta0_rad,
                omega_rad_s,
                amplitude_rad,
                freq_hz,
            } => {
                let phase = TAU * freq_hz * seconds;
                (
                    theta0_rad + omega_rad_s * seconds + amplitude_rad * phase.sin(),
                    omega_rad_s + TAU * freq_hz * amplitude_rad * phase.cos(),
                )
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MitLoop {
    pub gains: MitGains,
    pub limits: MitLimits,
    pub reference: MitReference,
}

impl MitLoop {
    fn validate(&self) -> Result<(), String> {
        let values = [
            self.gains.kp_nm_per_rad,
            self.gains.kd_nm_s_per_rad,
            f64::from(self.limits.max_torque_nm),
            f64::from(self.limits.kt_nm_per_a),
            f64::from(self.limits.max_iq_amps),
            self.reference.tau_ff_nm,
        ];
        if values.iter().any(|value| !value.is_finite()) {
            return Err("MIT 参数含非有限值".to_string());
        }
        if self.gains.kp_nm_per_rad < 0.0
            || self.gains.kd_nm_s_per_rad < 0.0
            || self.limits.max_torque_nm < 0.0
            || self.limits.max_iq_amps < 0.0
            || self.limits.kt_nm_per_a <= 0.0
        {
            return Err("MIT 增益/限幅非法".to_string());
        }
        match self.reference.trajectory {
            MitTrajectory::Constant {
                theta_rad,
                omega_rad_s,
            } if theta_rad.is_finite() && omega_rad_s.is_finite() => Ok(()),
            MitTrajectory::Sine {
                theta0_rad,
                omega_rad_s,
                amplitude_rad,
                freq_hz,
            } if theta0_rad.is_finite()
                && omega_rad_s.is_finite()
                && amplitude_rad.is_finite()
                && freq_hz.is_finite()
                && freq_hz >= 0.0 =>
            {
                Ok(())
            }
            MitTrajectory::Constant { .. } | MitTrajectory::Sine { .. } => {
                Err("MIT 轨迹含非有限值".to_string())
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TargetMode {
    Dq,
    Mit(MitLoop),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EncoderModel {
    Ideal,
    Mt6701,
}

/// 逐拍波形：`t_ms = tick·T_PWM` 为积分前状态，`vq_v/duty_peak` 是该拍施加的命令。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct WaveSample {
    pub tick: u32,
    pub t_ms: f64,
    pub theta_ref: f64,
    pub theta_mech: f64,
    pub omega_mech_rpm: f64,
    pub iq_ref: f64,
    pub iq: f64,
    pub id: f64,
    pub tau_nm: f64,
    pub vq_v: f64,
    pub duty_peak: f64,
    pub tls_ready: bool,
    pub gain_err_ppm: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClosedLoopConfig {
    pub ticks: u32,
    pub speed: SpeedMode,
    pub id_ref_a: f64,
    pub iq_ref_a: f64,
    pub gains: [f64; 3],
    pub boot_offset_code: [u16; 3],
    pub offset_amps: [f64; 3],
    pub sigma_amps: f64,
    pub drift_per_s: [f64; 3],
    pub drift_start_tick: u32,
    pub gain_step: Option<GainStep>,
    pub open_phase_tick: Option<u32>,
    pub enable_tls: bool,
    pub deadtime_comp: bool,
    pub deadtime_s: f64,
    pub pwm_latency_ticks: u8,
    pub record_frames: bool,
    pub seed: u64,
    pub substeps: u8,
    pub metrics_window_ticks: u32,
    pub preloaded_calibration: bool,
    pub target_mode: TargetMode,
    pub encoder_model: EncoderModel,
    pub record_waveform: bool,
    pub current_bw_rad_s: f64,
}

impl ClosedLoopConfig {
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
            target_mode: TargetMode::Dq,
            encoder_model: EncoderModel::Ideal,
            record_waveform: false,
            current_bw_rad_s: f64::from(policy::CURRENT_BW_RAD_S),
        }
    }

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
        if self
            .boot_offset_code
            .iter()
            .any(|code| f64::from(*code) > ADC_MAX_CODE)
        {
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
        if !self.current_bw_rad_s.is_finite() || self.current_bw_rad_s <= 0.0 {
            return Err(format!("current_bw_rad_s 非法：{}", self.current_bw_rad_s));
        }
        if let TargetMode::Mit(mit) = self.target_mode {
            mit.validate()?;
        }
        match self.speed {
            SpeedMode::FixedMechRpm(rpm) if rpm.is_finite() => Ok(()),
            SpeedMode::FixedMechRpm(rpm) => Err(format!("固定转速非法：{rpm}")),
            SpeedMode::Dynamic {
                load_torque_nm,
                viscous_b,
                initial_mech_rpm,
            } if load_torque_nm.is_finite()
                && viscous_b.is_finite()
                && initial_mech_rpm.is_finite()
                && viscous_b >= 0.0 =>
            {
                Ok(())
            }
            SpeedMode::Dynamic { .. } => Err("Dynamic 模式负载参数非法".to_string()),
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct ClosedLoopReport {
    pub ticks: u32,
    pub final_gain: Option<[f32; 3]>,
    pub max_gain_error_ppm: f64,
    pub final_gain_error_ppm: f64,
    pub final_tracking_error_ppm: f64,
    pub convergence_tick: Option<u32>,
    pub promotions: u32,
    pub last_promotion_tick: Option<u32>,
    pub mean_electrical_hz: f64,
    pub status_counts: [u32; 7],
    pub three_of_three_ticks: u32,
    pub two_of_three_ticks: u32,
    pub invalid_window_ticks: u32,
    pub hw_window_violation_ticks: u32,
    pub saturated_ticks: u32,
    pub rail_clip_ticks: u32,
    pub iq_mean_a: f64,
    pub iq_rms_error_a: f64,
    pub iq_h2_before_a: f64,
    pub iq_h2_after_a: f64,
    pub iq_h6_after_a: f64,
    pub phase_h5_after_a: f64,
    pub phase_h7_after_a: f64,
    pub duty_peak: f64,
    pub trip_count: u32,
    pub trip_tick: Option<u32>,
    pub trip_reason: Option<TripReason>,
    pub final_speed_mech_rpm: f64,
    pub mit_torque_sat_ticks: u32,
    pub mit_iq_sat_ticks: u32,
    pub frames: Vec<RawTraceFrame>,
    pub waveform: Vec<WaveSample>,
}

impl ClosedLoopReport {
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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OperatingRegime {
    R1Converged,
    R2WeakPe,
    R3WindowOrSat,
    R4FaultOrClip,
    R5SlowOrUnconverged,
}

impl OperatingRegime {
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

fn pe_starved(report: &ClosedLoopReport) -> bool {
    let half_arc = (15.0 * f64::from(policy::TLS_PE_RATIO_MIN)).sqrt();
    let window_seconds = f64::from(policy::TLS_WINDOW_SAMPLES) * T_PWM_S;
    let min_hz = half_arc / (PI * window_seconds);
    let min_amps = (f64::from(policy::TLS_PE_LAM1_MIN_A2) / 0.75).sqrt();
    report.mean_electrical_hz < min_hz || report.iq_mean_a.abs() < min_amps
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PlantState {
    pub i_d: f64,
    pub i_q: f64,
    pub omega_m: f64,
    pub theta_e: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PlantDeriv {
    pub i_d: f64,
    pub i_q: f64,
    pub omega_m: f64,
    pub theta_e: f64,
}

pub fn snap_coast(mut state: PlantState) -> PlantState {
    if (state.i_d * state.i_d + state.i_q * state.i_q).sqrt() <= COAST_SNAP_A {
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

pub fn phase_currents(state: PlantState) -> [Amps; 3] {
    let (sin, cos) = state.theta_e.sin_cos();
    let alpha = state.i_d * cos - state.i_q * sin;
    let beta = state.i_d * sin + state.i_q * cos;
    let current_b = 0.5 * (-alpha + 3.0_f64.sqrt() * beta);
    [
        Amps::new(alpha),
        Amps::new(current_b),
        Amps::new(-alpha - current_b),
    ]
}

fn smooth_sign(current_amps: f64) -> f64 {
    (current_amps / DEADTIME_SMOOTH_WIDTH_A).clamp(-1.0, 1.0)
}

pub fn deadtime_phase_volts(state: PlantState, deadtime: Seconds) -> [Volts; 3] {
    let [current_a, current_b, current_c] = phase_currents(state);
    let amplitude = Volts::new(deadtime / Seconds::new(T_PWM_S) * VBUS_V);
    [
        amplitude * smooth_sign(current_a.raw()),
        amplitude * smooth_sign(current_b.raw()),
        amplitude * smooth_sign(current_c.raw()),
    ]
}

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

pub fn electromagnetic_torque_nm(i_q: Amps) -> f64 {
    1.5 * f64::from(POLE_PAIRS) * f64::from(FLUX_WB) * i_q.raw()
}

pub fn plant_derivative(
    state: PlantState,
    bridge: BridgeState,
    mode: SpeedMode,
    deadtime: Seconds,
) -> PlantDeriv {
    let pole_pairs = f64::from(POLE_PAIRS);
    let flux = f64::from(FLUX_WB);
    let omega_e = pole_pairs * state.omega_m;
    let (i_d, i_q) = (state.i_d, state.i_q);
    let (di_d, di_q) = match bridge {
        BridgeState::HiZCoast => coast_current_derivative(state),
        BridgeState::Drive(_) | BridgeState::ActiveBrake => {
            let (v_d, v_q) = inverter_voltage_dq(&bridge, state, deadtime);
            let (v_d, v_q) = (v_d.raw(), v_q.raw());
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
    let seconds = f64::from(tick.saturating_sub(config.drift_start_tick)) * T_PWM_S;
    let [gain_a, gain_b, gain_c] = config.gains;
    let [drift_a, drift_b, drift_c] = config.drift_per_s;
    let mut values = [
        gain_a * (1.0 + drift_a * seconds),
        gain_b * (1.0 + drift_b * seconds),
        gain_c * (1.0 + drift_c * seconds),
    ];
    if let Some(step) = config.gain_step {
        if tick >= step.at_tick {
            for (value, delta) in values.iter_mut().zip(step.delta.iter()) {
                *value *= 1.0 + delta;
            }
        }
    }
    values
}

pub fn quantize(analog: Amps, noise: Amps, base_code: u16) -> (u16, bool) {
    let scale = AmpsPerLsb::new(crate::amps_per_lsb());
    let offset: Lsb = (analog + noise) / scale;
    let value = f64::from(base_code) + f64::from(hw::SOX_CURRENT_SIGN) * offset.raw();
    let code = value.round().clamp(0.0, ADC_MAX_CODE) as u16;
    let rail = !(policy::TLS_RAIL_LOW_CODE..=policy::TLS_RAIL_HIGH_CODE).contains(&code);
    (code, rail)
}

fn rc_update_ratio(y_prev: Amps, x_prev: Amps, x_next: Amps, ratio: f64) -> Amps {
    let decay = (-ratio).exp();
    let ramp = (1.0 - decay) / ratio;
    x_next - (x_next - x_prev) * ramp + (y_prev - x_prev) * decay
}

pub fn rc_update(y_prev: Amps, x_prev: Amps, x_next: Amps, dt: Seconds, tau: Seconds) -> Amps {
    let ratio = dt / tau;
    if !ratio.is_finite() || ratio <= 0.0 {
        return x_next;
    }
    rc_update_ratio(y_prev, x_prev, x_next, ratio)
}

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
    if [gain_a, gain_b, gain_c]
        .iter()
        .any(|gain| !gain.is_finite() || *gain <= 0.0)
    {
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
    let mut error = 0.0_f64;
    for (actual, truth) in actual.iter().zip(truth.iter()) {
        error = error.max((f64::from(*actual) - truth).abs() / truth);
    }
    1.0e6 * error
}

fn mean_of(samples: &[f64], start: usize, end: usize) -> f64 {
    let count = end
        .saturating_sub(start)
        .min(samples.len().saturating_sub(start));
    if count == 0 {
        return 0.0;
    }
    samples.iter().skip(start).take(count).sum::<f64>() / count as f64
}

fn harmonic_amplitude(samples: &[f64], start: usize, end: usize, freq_hz: f64) -> f64 {
    if !freq_hz.is_finite() || freq_hz <= 0.0 {
        return 0.0;
    }
    let count = end
        .saturating_sub(start)
        .min(samples.len().saturating_sub(start));
    let mean = mean_of(samples, start, end);
    let step = TAU * freq_hz * T_PWM_S;
    hann_amplitude(count, |index| {
        let centred = samples.get(start + index).copied().unwrap_or(0.0) - mean;
        (centred, step * index as f64)
    })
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
    iq_ref: &[f64],
    phase_a: &[f64],
    omega_e: &[f64],
    convergence_tick: Option<u32>,
) -> SteadyMetrics {
    let total = iq.len();
    if total == 0 {
        return SteadyMetrics::default();
    }
    let window = (config.metrics_window_ticks as usize).min(total);
    let (after_start, after_end) = (total - window, total);
    let f_after = mean_of(omega_e, after_start, after_end) / TAU;
    let centre = convergence_tick
        .map(|tick| tick as usize)
        .unwrap_or(total / 2)
        .min(total);
    let before_start = centre - window.min(centre);
    let f_before = mean_of(omega_e, before_start, centre) / TAU;
    let squared_error: f64 = iq
        .iter()
        .zip(iq_ref.iter())
        .skip(after_start)
        .take(window)
        .map(|(value, reference)| (value - reference).powi(2))
        .sum();
    SteadyMetrics {
        iq_mean_a: mean_of(iq, after_start, after_end),
        iq_rms_error_a: (squared_error / window as f64).sqrt(),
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

#[derive(Clone, Copy, Debug, Default)]
struct MitLoopState {
    iq_ref_a: f64,
    theta_ref_rad: f64,
    torque_sat_ticks: u32,
    iq_sat_ticks: u32,
}

fn quantize_mech_angle(theta_rad: f64) -> f64 {
    let counts = f64::from(hw::ENC_COUNTS_PER_REV);
    (theta_rad * counts / TAU).round() * TAU / counts
}

fn clamp_encoder_omega(omega_rad_s: f64) -> f64 {
    let limit = rpm_to_rad_s(f64::from(policy::ENC_MECH_RPM_MAX));
    omega_rad_s.clamp(-limit, limit)
}

struct EncoderFeedback {
    model: EncoderModel,
    last_theta: f64,
    filtered_omega: f64,
    pending_theta: f64,
    pending_omega: f64,
    have_last: bool,
    have_pending: bool,
}

impl EncoderFeedback {
    fn new(model: EncoderModel) -> Self {
        Self {
            model,
            last_theta: 0.0,
            filtered_omega: 0.0,
            pending_theta: 0.0,
            pending_omega: 0.0,
            have_last: false,
            have_pending: false,
        }
    }

    /// MT6701：14 bit 量化 + 2 kHz 采样 ZOH + 一帧延迟 + 一阶速度滤波 + rpm 钳位。
    fn sample(&mut self, theta_rad: f64, omega_rad_s: f64) -> (f64, f64) {
        if self.model == EncoderModel::Ideal {
            return (theta_rad, omega_rad_s);
        }
        let dt = T_PWM_S * f64::from(MIT_CTRL_DIV);
        let quantized = quantize_mech_angle(theta_rad);
        let raw_omega = if self.have_last {
            (quantized - self.last_theta) / dt
        } else {
            0.0
        };
        self.last_theta = quantized;
        self.have_last = true;
        self.filtered_omega += MT6701_OMEGA_ALPHA * (raw_omega - self.filtered_omega);
        let omega = clamp_encoder_omega(self.filtered_omega);
        let output = if self.have_pending {
            (self.pending_theta, self.pending_omega)
        } else {
            (quantized, omega)
        };
        self.pending_theta = quantized;
        self.pending_omega = omega;
        self.have_pending = true;
        output
    }
}

fn mit_tick(mit: &MitLoop, tick: u32, feedback: (f64, f64), state: &mut MitLoopState) {
    let seconds = f64::from(tick) * T_PWM_S;
    let (theta_des, omega_des) = mit.reference.sample(seconds);
    let cmd = MitCommand {
        theta_des_rad: theta_des as f32,
        omega_des_rad_s: omega_des as f32,
        kp_nm_per_rad: mit.gains.kp_nm_per_rad as f32,
        kd_nm_s_per_rad: mit.gains.kd_nm_s_per_rad as f32,
        tau_ff_nm: mit.reference.tau_ff_nm as f32,
    };
    let fb = MitFeedback {
        theta_rad: feedback.0 as f32,
        omega_rad_s: feedback.1 as f32,
    };
    let tau_raw = cmd.kp_nm_per_rad * (cmd.theta_des_rad - fb.theta_rad)
        + cmd.kd_nm_s_per_rad * (cmd.omega_des_rad_s - fb.omega_rad_s)
        + cmd.tau_ff_nm;
    if mit.limits.max_torque_nm > 0.0 && tau_raw.abs() >= mit.limits.max_torque_nm {
        state.torque_sat_ticks = state.torque_sat_ticks.saturating_add(1);
    }
    let tau_clamped = tau_raw.clamp(-mit.limits.max_torque_nm, mit.limits.max_torque_nm);
    if mit.limits.max_iq_amps > 0.0
        && (tau_clamped / mit.limits.kt_nm_per_a).abs() >= mit.limits.max_iq_amps
    {
        state.iq_sat_ticks = state.iq_sat_ticks.saturating_add(1);
    }
    match mit_impedance(cmd, fb, mit.limits) {
        Some(output) => state.iq_ref_a = f64::from(output.iq_ref_amps),
        None => state.iq_ref_a = 0.0,
    }
    state.theta_ref_rad = theta_des;
}

pub fn run_closed_loop(config: &ClosedLoopConfig) -> Result<ClosedLoopReport, String> {
    config.validate()?;
    let truth = truth_correction(config.gains);
    let [boot_a, boot_b, boot_c] = config.boot_offset_code;
    let boot_f32 = [f32::from(boot_a), f32::from(boot_b), f32::from(boot_c)];
    let initial_calibration = ActiveCalibration::new(0, [1.0; 3], boot_f32);
    let Some(mut fast) = FastLoop::new(
        SenseParams::nominal(),
        WK4310H,
        config.current_bw_rad_s as f32,
    ) else {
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
    let (mut trip_count, mut trip_tick, mut trip_reason) = (0_u32, None, None);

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

    let dt_config = deadtime_config(config.deadtime_s as f32);
    let mut deadtime_state = DeadtimeCompState::default();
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
    let mut iq_ref_samples = Vec::with_capacity(capacity);
    let mut phase_a_samples = Vec::with_capacity(capacity);
    let mut omega_samples = Vec::with_capacity(capacity);
    let mut frames = Vec::with_capacity(if config.record_frames { capacity } else { 0 });
    let mut waveform = Vec::with_capacity(if config.record_waveform { capacity } else { 0 });
    let mut encoder = EncoderFeedback::new(config.encoder_model);
    let mut mit_state = MitLoopState::default();

    let mut status_counts = [0_u32; 7];
    let (mut three_of_three, mut two_of_three, mut invalid_window) = (0_u32, 0_u32, 0_u32);
    let (mut hw_violations, mut saturated_ticks, mut rail_clip_ticks) = (0_u32, 0_u32, 0_u32);
    let mut duty_peak = 0.0_f64;
    let max_volts = (2.0 * f64::from(hw::D_MAX) - 1.0) / 3.0_f64.sqrt() * VBUS_V;
    let sub_dt = T_PWM_S / f64::from(config.substeps);

    for tick in 0..config.ticks {
        let [phase_true_a, _, _] = phase_currents(plant);
        iq_samples.push(plant.i_q);
        phase_a_samples.push(phase_true_a.raw());
        omega_samples.push(f64::from(POLE_PAIRS) * plant.omega_m);
        let iq_ref = if let TargetMode::Mit(mit) = config.target_mode {
            if tick % MIT_CTRL_DIV == 0 {
                let theta_mech = plant.theta_e / f64::from(POLE_PAIRS);
                let feedback = encoder.sample(theta_mech, plant.omega_m);
                mit_tick(&mit, tick, feedback, &mut mit_state);
            }
            mit_state.iq_ref_a
        } else {
            config.iq_ref_a
        };
        iq_ref_samples.push(iq_ref);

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
        let (code_a, rail_a) = quantize(
            Amps::new(analog_a),
            Amps::new(prng.gaussian() * config.sigma_amps),
            boot_a,
        );
        let (code_b, rail_b) = quantize(
            Amps::new(analog_b),
            Amps::new(prng.gaussian() * config.sigma_amps),
            boot_b,
        );
        let (code_c, rail_c) = quantize(
            Amps::new(analog_c),
            Amps::new(prng.gaussian() * config.sigma_amps),
            boot_c,
        );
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
        let mut tls_ready = false;

        if armed && config.enable_tls {
            let status = tls.step(TlsSampleInput {
                code,
                window_all_three: matches!(class, SampleClass::ThreeOfThree),
                reconstructed: false,
                rail_clip,
            });
            if let Some(slot) = status_counts.get_mut(status_index(status)) {
                *slot = slot.saturating_add(1);
            }
            if status == TlsGateStatus::Ready {
                tls_ready = true;
                book.promote(&mut chain, &mut tls, truth, tick);
            }
        }

        let mut next_drive = BridgeState::HiZCoast;
        let mut vq_v = 0.0_f64;
        if armed {
            let input = fast_input(
                code,
                plant.theta_e,
                f64::from(POLE_PAIRS) * plant.omega_m,
                DqTarget {
                    d_amps: config.id_ref_a as f32,
                    q_amps: iq_ref as f32,
                },
            );
            let output = if config.deadtime_comp {
                step_with_deadtime(
                    &mut chain.fast,
                    input,
                    dt_config,
                    &mut deadtime_state,
                    calibration_converged(&chain.active),
                )
            } else {
                chain.fast.step(input)
            };
            if let Some(result) = output {
                let (d_v, q_v) = (f64::from(result.v_dq.d_v), f64::from(result.v_dq.q_v));
                vq_v = q_v;
                let saturation_margin = (max_volts - 1.0e-3).max(0.0);
                if d_v * d_v + q_v * q_v >= saturation_margin * saturation_margin {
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

        let duty_peak_tick = match next_drive {
            BridgeState::Drive([duty_a, duty_b, duty_c]) => duty_a.max(duty_b).max(duty_c),
            BridgeState::HiZCoast | BridgeState::ActiveBrake => 0.0,
        };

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

        if config.record_waveform {
            let theta_mech = plant.theta_e / f64::from(POLE_PAIRS);
            let gain_err_ppm = match truth {
                Some(expected) => gain_error_ppm(chain.active.gain, expected),
                None => 0.0,
            };
            waveform.push(WaveSample {
                tick,
                t_ms: f64::from(tick) * T_PWM_S * 1.0e3,
                theta_ref: mit_state.theta_ref_rad,
                theta_mech,
                omega_mech_rpm: plant.omega_m * 60.0 / TAU,
                iq_ref,
                iq: plant.i_q,
                id: plant.i_d,
                tau_nm: electromagnetic_torque_nm(Amps::new(plant.i_q)),
                vq_v,
                duty_peak: duty_peak_tick,
                tls_ready,
                gain_err_ppm,
            });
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
            let (step, tau) = (Seconds::new(sub_dt), Seconds::new(FRONTEND_TAU_S));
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
        &iq_ref_samples,
        &phase_a_samples,
        &omega_samples,
        book.convergence_tick,
    );
    let final_gain = chain.bank.snapshot().map(|calibration| calibration.gain);
    let final_gain_error_ppm = match truth {
        Some(expected) => gain_error_ppm(chain.active.gain, expected),
        None => f64::INFINITY,
    };
    let final_tick = config.ticks.saturating_sub(1);
    let final_tracking_error_ppm = match truth_correction(sensitivity_at(config, final_tick)) {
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
        mit_torque_sat_ticks: mit_state.torque_sat_ticks,
        mit_iq_sat_ticks: mit_state.iq_sat_ticks,
        frames,
        waveform,
    })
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
        let (dt, tau) = (Seconds::new(step_s), Seconds::new(super::FRONTEND_TAU_S));
        let slope = 1_000.0;
        let mut filtered = Amps::new(0.0);
        let mut previous = Amps::new(0.0);
        for step in 1..=2_000 {
            let next = Amps::new(step as f64 * step_s * slope);
            filtered = rc_update(filtered, previous, next, dt, tau);
            previous = next;
        }
        let expected = previous.raw() - slope * tau.raw();
        assert!((filtered.raw() - expected).abs() < 1.0e-8);
        assert!(filtered < previous);
    }

    #[test]
    fn nominal_truth_is_normalized_inverse_sensitivity() {
        let Some([a, b, c]) = truth_correction([1.03, 0.975, 1.0]) else {
            panic!("finite gains must produce truth");
        };
        assert!((a + b + c - 3.0).abs() < 1.0e-12);
        assert!(a < 1.0 && b > 1.0);
        assert!(gain_error_ppm([a as f32, b as f32, c as f32], [a, b, c]) < 100.0);
    }

    #[test]
    fn unbalanced_dq_currents_sum_to_zero() {
        for degrees in [0.0_f64, 37.0, 123.0, 359.0] {
            let state = super::PlantState {
                i_d: 0.3,
                i_q: -1.2,
                omega_m: 0.0,
                theta_e: degrees * std::f64::consts::PI / 180.0,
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
        let freq = 93.0;
        let samples: Vec<f64> = (0..2_000)
            .map(|index| {
                let time = index as f64 * super::T_PWM_S;
                0.7 + 0.02 * (2.0 * std::f64::consts::PI * freq * time).sin()
            })
            .collect();
        let amplitude = harmonic_amplitude(&samples, 0, samples.len(), freq);
        assert!((amplitude - 0.02).abs() < 2.0e-4);
        assert!((mean_of(&samples, 0, samples.len()) - 0.7).abs() < 1.0e-3);
    }
}
