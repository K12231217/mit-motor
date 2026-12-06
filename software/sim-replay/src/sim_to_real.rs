//! Sim-to-Real residual System-ID over read-only silicon golden traces.
//!
//! Compares a captured 12 B trace against the production closed-loop SIL
//! (`run_closed_loop`) and returns `MODEL_SUFFICIENT` or
//! `UPGRADE_MODEL_REQUIRED` with the exact failing physical dimension.

use std::f64::consts::TAU;
use std::path::{Component, Path};

use algorithms::motor::config_motor::POLE_PAIRS;
use contracts::motor::config_hw as hw;
use contracts::motor::protocol_safety::{
    RawTraceFrame, FLAG_RAIL_CLIP, FLAG_WINDOW_A, FLAG_WINDOW_B, FLAG_WINDOW_C,
};

use crate::csv_bridge::{frames_from_csv, RAW_TRACE_CSV_HEADER};
use crate::{amps_per_lsb, run_closed_loop, ClosedLoopConfig, SpeedMode};
use crate::{DEADTIME_S, PWM_FREQ_HZ, SIL_SUBSTEPS};

/// 12 B trace sampling rate, Hz.
pub const TRACE_RATE_HZ: f64 = PWM_FREQ_HZ;

/// Deterministic simulator seed for one evaluation run.
pub const DEFAULT_MODEL_SEED: u64 = 0x5EED_0F1D_0000_0001;

/// Relative noise floor below which a trace is treated as a clean DC signal.
const NOISE_EPS_A: f64 = 1.0e-12;

/// Residual budget from the manifest entry; all limits are SI quantities.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ResidualBudget {
    pub target_signal_a: f64,
    pub max_noise_std_rel_err: f64,
    pub max_current_rms_err_a: f64,
    pub max_h2_err_a: f64,
    pub max_window_ratio_err: f64,
}

impl Default for ResidualBudget {
    fn default() -> Self {
        Self {
            target_signal_a: 0.018,
            max_noise_std_rel_err: 0.20,
            max_current_rms_err_a: 0.0045,
            max_h2_err_a: 0.0045,
            max_window_ratio_err: 0.05,
        }
    }
}

/// Which physical regime a golden trace exercises.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EvalMode {
    IdleNoise,
    RotatingFoc,
}

impl EvalMode {
    pub const fn label(self) -> &'static str {
        match self {
            Self::IdleNoise => "idle_noise",
            Self::RotatingFoc => "rotating_foc",
        }
    }
}

/// Per-phase statistics in ADC LSB and amperes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PhaseMetrics {
    pub mean_lsb: f64,
    pub sigma_lsb: f64,
    pub rms_a: f64,
    pub fundamental_a: f64,
    pub harmonic2_a: f64,
    pub harmonic6_a: f64,
}

/// Whole-trace statistics shared by the hardware and simulator sides.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TraceMetrics {
    pub frames: usize,
    pub phases: [PhaseMetrics; 3],
    pub rail_clip_frames: usize,
    pub win3_ratio: f64,
}

/// One physical dimension where the simulator departs from silicon.
#[derive(Clone, Debug, PartialEq)]
pub enum ResidualGap {
    NoiseFloorMismatch {
        phase: usize,
        hw_sigma_a: f64,
        sim_sigma_a: f64,
        rel_err: f64,
    },
    OffsetBiasMismatch {
        phase: usize,
        diff_lsb: f64,
        max_lsb: f64,
    },
    HarmonicMismatch {
        phase: usize,
        harmonic: u32,
        hw_amp_a: f64,
        sim_amp_a: f64,
        err_a: f64,
    },
    WindowRatioMismatch {
        hw_ratio: f64,
        sim_ratio: f64,
        err: f64,
        max_err: f64,
    },
    RmsResidualExceeded {
        phase: usize,
        hw_rms_a: f64,
        sim_rms_a: f64,
        err_a: f64,
        max_err_a: f64,
    },
    KclResidualExceeded {
        residual_a: f64,
        max_err_a: f64,
    },
    RailClipCountMismatch {
        hw_clips: usize,
        sim_clips: usize,
    },
}

impl ResidualGap {
    pub const fn kind(&self) -> &'static str {
        match self {
            Self::NoiseFloorMismatch { .. } => "NOISE_FLOOR_MISMATCH",
            Self::OffsetBiasMismatch { .. } => "OFFSET_BIAS_MISMATCH",
            Self::HarmonicMismatch { .. } => "HARMONIC_MISMATCH",
            Self::WindowRatioMismatch { .. } => "WINDOW_RATIO_MISMATCH",
            Self::RmsResidualExceeded { .. } => "RMS_RESIDUAL_EXCEEDED",
            Self::KclResidualExceeded { .. } => "KCL_RESIDUAL_EXCEEDED",
            Self::RailClipCountMismatch { .. } => "RAIL_CLIP_COUNT_MISMATCH",
        }
    }

    pub fn describe(&self) -> String {
        match self {
            Self::NoiseFloorMismatch {
                phase,
                hw_sigma_a,
                sim_sigma_a,
                rel_err,
            } => format!(
                "NOISE_FLOOR_MISMATCH phase={} hw_sigma={hw_sigma_a:.6e} A sim_sigma={sim_sigma_a:.6e} A rel_err={rel_err:.3}",
                phase_label(*phase)
            ),
            Self::OffsetBiasMismatch {
                phase,
                diff_lsb,
                max_lsb,
            } => format!(
                "OFFSET_BIAS_MISMATCH phase={} diff={diff_lsb:.3} LSB limit={max_lsb:.3} LSB",
                phase_label(*phase)
            ),
            Self::HarmonicMismatch {
                phase,
                harmonic,
                hw_amp_a,
                sim_amp_a,
                err_a,
            } => format!(
                "HARMONIC_MISMATCH phase={} h{harmonic} hw={hw_amp_a:.6e} A sim={sim_amp_a:.6e} A err={err_a:.6e} A",
                phase_label(*phase)
            ),
            Self::WindowRatioMismatch {
                hw_ratio,
                sim_ratio,
                err,
                max_err,
            } => format!(
                "WINDOW_RATIO_MISMATCH hw={hw_ratio:.4} sim={sim_ratio:.4} err={err:.4} limit={max_err:.4}"
            ),
            Self::RmsResidualExceeded {
                phase,
                hw_rms_a,
                sim_rms_a,
                err_a,
                max_err_a,
            } => format!(
                "RMS_RESIDUAL_EXCEEDED phase={} hw={hw_rms_a:.6e} A sim={sim_rms_a:.6e} A err={err_a:.6e} A limit={max_err_a:.6e} A",
                phase_label(*phase)
            ),
            Self::KclResidualExceeded {
                residual_a,
                max_err_a,
            } => format!("KCL_RESIDUAL_EXCEEDED rms={residual_a:.6e} A limit={max_err_a:.6e} A"),
            Self::RailClipCountMismatch { hw_clips, sim_clips } => {
                format!("RAIL_CLIP_COUNT_MISMATCH hw={hw_clips} sim={sim_clips}")
            }
        }
    }
}

/// Top-level decision consumed by the middle-layer planner.
#[derive(Clone, Debug, PartialEq)]
pub enum SimToRealVerdict {
    ModelSufficient,
    UpgradeModelRequired(Vec<ResidualGap>),
}

impl SimToRealVerdict {
    pub const fn label(&self) -> &'static str {
        match self {
            Self::ModelSufficient => "MODEL_SUFFICIENT",
            Self::UpgradeModelRequired(_) => "UPGRADE_MODEL_REQUIRED",
        }
    }

    pub fn gaps(&self) -> &[ResidualGap] {
        match self {
            Self::ModelSufficient => &[],
            Self::UpgradeModelRequired(gaps) => gaps,
        }
    }
}

/// Full evaluation result: both sides, the joint KCL residual and the verdict.
#[derive(Clone, Debug, PartialEq)]
pub struct EvalReport {
    pub mode: EvalMode,
    pub budget: ResidualBudget,
    pub hw: TraceMetrics,
    pub sim: TraceMetrics,
    pub kcl_residual_a: f64,
    pub verdict: SimToRealVerdict,
}

impl EvalReport {
    pub fn is_model_sufficient(&self) -> bool {
        matches!(self.verdict, SimToRealVerdict::ModelSufficient)
    }
}

/// Middle-layer model configuration driven through the production closed loop.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimToRealModel {
    pub mode: EvalMode,
    pub mech_rpm: f64,
    pub id_ref_a: f64,
    pub iq_ref_a: f64,
    pub gains: [f64; 3],
    pub sigma_amps: f64,
    pub seed: u64,
}

impl SimToRealModel {
    /// Ideal sensor gains, nominal deadtime and the requested operating point.
    pub fn nominal(
        mode: EvalMode,
        mech_rpm: f64,
        id_ref_a: f64,
        iq_ref_a: f64,
        sigma_amps: f64,
    ) -> Self {
        Self {
            mode,
            mech_rpm,
            id_ref_a,
            iq_ref_a,
            gains: [1.0; 3],
            sigma_amps,
            seed: DEFAULT_MODEL_SEED,
        }
    }

    pub fn with_gains(mut self, gains: [f64; 3]) -> Self {
        self.gains = gains;
        self
    }

    pub fn with_seed(mut self, seed: u64) -> Self {
        self.seed = seed;
        self
    }

    /// Run `ticks` closed-loop SIL steps and return the recorded 12 B frames.
    pub fn simulate(&self, ticks: u32) -> Result<Vec<RawTraceFrame>, String> {
        if ticks == 0 {
            return Err("simulation ticks must be positive".to_string());
        }
        if !self.sigma_amps.is_finite() || self.sigma_amps < 0.0 {
            return Err(format!(
                "sigma_amps must be finite and non-negative: {}",
                self.sigma_amps
            ));
        }
        if !self.mech_rpm.is_finite() {
            return Err(format!("mech_rpm must be finite: {}", self.mech_rpm));
        }
        let (id_ref_a, iq_ref_a, mech_rpm) = match self.mode {
            EvalMode::IdleNoise => (0.0, 0.0, 0.0),
            EvalMode::RotatingFoc => (self.id_ref_a, self.iq_ref_a, self.mech_rpm),
        };
        let config = ClosedLoopConfig {
            ticks,
            speed: SpeedMode::FixedMechRpm(mech_rpm),
            id_ref_a,
            iq_ref_a,
            gains: self.gains,
            boot_offset_code: [hw::ADC_MIDSCALE_CODE as u16; 3],
            offset_amps: [0.0; 3],
            sigma_amps: self.sigma_amps,
            drift_per_s: [0.0; 3],
            drift_start_tick: 0,
            gain_step: None,
            open_phase_tick: None,
            enable_tls: false,
            deadtime_comp: true,
            deadtime_s: DEADTIME_S,
            pwm_latency_ticks: 1,
            record_frames: true,
            seed: self.seed,
            substeps: SIL_SUBSTEPS,
            metrics_window_ticks: 1_000,
            preloaded_calibration: false,
        };
        run_closed_loop(&config).map(|report| report.frames)
    }
}

/// Compare a bare-board zero-current capture against a zero-current model.
pub fn evaluate_idle(
    hw_frames: &[RawTraceFrame],
    sim_frames: &[RawTraceFrame],
    budget: &ResidualBudget,
) -> Result<EvalReport, String> {
    let (hw_metrics, sim_metrics) = metrics_pair(hw_frames, sim_frames, 0.0)?;
    let aps = amps_per_lsb();
    let max_offset_lsb = budget.max_current_rms_err_a / aps;
    let mut gaps = Vec::new();
    for (phase, (hw_phase, sim_phase)) in hw_metrics
        .phases
        .iter()
        .zip(sim_metrics.phases.iter())
        .enumerate()
    {
        let hw_sigma_a = hw_phase.sigma_lsb * aps;
        let sim_sigma_a = sim_phase.sigma_lsb * aps;
        let rel_err = if hw_sigma_a > NOISE_EPS_A {
            (sim_sigma_a - hw_sigma_a).abs() / hw_sigma_a
        } else if sim_sigma_a > NOISE_EPS_A {
            f64::INFINITY
        } else {
            0.0
        };
        if rel_err > budget.max_noise_std_rel_err {
            gaps.push(ResidualGap::NoiseFloorMismatch {
                phase,
                hw_sigma_a,
                sim_sigma_a,
                rel_err,
            });
        }
        let diff_lsb = sim_phase.mean_lsb - hw_phase.mean_lsb;
        if diff_lsb.abs() > max_offset_lsb {
            gaps.push(ResidualGap::OffsetBiasMismatch {
                phase,
                diff_lsb,
                max_lsb: max_offset_lsb,
            });
        }
    }
    if hw_metrics.rail_clip_frames != sim_metrics.rail_clip_frames {
        gaps.push(ResidualGap::RailClipCountMismatch {
            hw_clips: hw_metrics.rail_clip_frames,
            sim_clips: sim_metrics.rail_clip_frames,
        });
    }
    Ok(finish_report(
        EvalMode::IdleNoise,
        *budget,
        hw_metrics,
        sim_metrics,
        0.0,
        gaps,
    ))
}

/// Compare a loaded rotating capture against a rotating model at `fundamental_hz`.
pub fn evaluate_rotating(
    hw_frames: &[RawTraceFrame],
    sim_frames: &[RawTraceFrame],
    fundamental_hz: f64,
    budget: &ResidualBudget,
) -> Result<EvalReport, String> {
    if !fundamental_hz.is_finite() || fundamental_hz <= 0.0 {
        return Err("rotating evaluation requires a positive electrical frequency".to_string());
    }
    let (hw_metrics, sim_metrics) = metrics_pair(hw_frames, sim_frames, fundamental_hz)?;
    let mut gaps = Vec::new();
    for (phase, (hw_phase, sim_phase)) in hw_metrics
        .phases
        .iter()
        .zip(sim_metrics.phases.iter())
        .enumerate()
    {
        let err_a = (sim_phase.rms_a - hw_phase.rms_a).abs();
        if err_a > budget.max_current_rms_err_a {
            gaps.push(ResidualGap::RmsResidualExceeded {
                phase,
                hw_rms_a: hw_phase.rms_a,
                sim_rms_a: sim_phase.rms_a,
                err_a,
                max_err_a: budget.max_current_rms_err_a,
            });
        }
        push_harmonic_gaps(phase, hw_phase, sim_phase, budget.max_h2_err_a, &mut gaps);
    }
    let kcl_residual_a = kcl_residual_a(hw_frames, sim_frames);
    if kcl_residual_a > budget.max_current_rms_err_a {
        gaps.push(ResidualGap::KclResidualExceeded {
            residual_a: kcl_residual_a,
            max_err_a: budget.max_current_rms_err_a,
        });
    }
    let ratio_err = (sim_metrics.win3_ratio - hw_metrics.win3_ratio).abs();
    if ratio_err > budget.max_window_ratio_err {
        gaps.push(ResidualGap::WindowRatioMismatch {
            hw_ratio: hw_metrics.win3_ratio,
            sim_ratio: sim_metrics.win3_ratio,
            err: ratio_err,
            max_err: budget.max_window_ratio_err,
        });
    }
    Ok(finish_report(
        EvalMode::RotatingFoc,
        *budget,
        hw_metrics,
        sim_metrics,
        kcl_residual_a,
        gaps,
    ))
}

/// Mechanical rpm to electrical Hz for the 14-pole WK4310H.
pub fn electrical_hz(mech_rpm: f64) -> f64 {
    mech_rpm.abs() / 60.0 * f64::from(POLE_PAIRS)
}

fn finish_report(
    mode: EvalMode,
    budget: ResidualBudget,
    hw: TraceMetrics,
    sim: TraceMetrics,
    kcl_residual_a: f64,
    gaps: Vec<ResidualGap>,
) -> EvalReport {
    let verdict = if gaps.is_empty() {
        SimToRealVerdict::ModelSufficient
    } else {
        SimToRealVerdict::UpgradeModelRequired(gaps)
    };
    EvalReport {
        mode,
        budget,
        hw,
        sim,
        kcl_residual_a,
        verdict,
    }
}

fn push_harmonic_gaps(
    phase: usize,
    hw_phase: &PhaseMetrics,
    sim_phase: &PhaseMetrics,
    max_err_a: f64,
    gaps: &mut Vec<ResidualGap>,
) {
    for (harmonic, hw_amp_a, sim_amp_a) in [
        (1_u32, hw_phase.fundamental_a, sim_phase.fundamental_a),
        (2, hw_phase.harmonic2_a, sim_phase.harmonic2_a),
        (6, hw_phase.harmonic6_a, sim_phase.harmonic6_a),
    ] {
        let err_a = (sim_amp_a - hw_amp_a).abs();
        if err_a > max_err_a {
            gaps.push(ResidualGap::HarmonicMismatch {
                phase,
                harmonic,
                hw_amp_a,
                sim_amp_a,
                err_a,
            });
        }
    }
}

fn metrics_pair(
    hw_frames: &[RawTraceFrame],
    sim_frames: &[RawTraceFrame],
    fundamental_hz: f64,
) -> Result<(TraceMetrics, TraceMetrics), String> {
    if hw_frames.is_empty() {
        return Err("hardware trace is empty".to_string());
    }
    if hw_frames.len() != sim_frames.len() {
        return Err(format!(
            "frame count mismatch: hw={} sim={}",
            hw_frames.len(),
            sim_frames.len()
        ));
    }
    Ok((
        trace_metrics(hw_frames, fundamental_hz),
        trace_metrics(sim_frames, fundamental_hz),
    ))
}

fn trace_metrics(frames: &[RawTraceFrame], fundamental_hz: f64) -> TraceMetrics {
    if frames.is_empty() {
        return TraceMetrics::default();
    }
    let aps = amps_per_lsb();
    let midscale = f64::from(hw::ADC_MIDSCALE_CODE);
    let count = frames.len() as f64;
    let mut phases = [PhaseMetrics::default(); 3];
    for (phase, metrics) in phases.iter_mut().enumerate() {
        let mut sum_lsb = 0.0;
        for frame in frames {
            if let Some(code) = frame.code.get(phase) {
                sum_lsb += f64::from(*code) - midscale;
            }
        }
        let mean_lsb = sum_lsb / count;
        let mut variance = 0.0;
        for frame in frames {
            let centered = centered_lsb(frame, phase, midscale, mean_lsb);
            variance += centered * centered;
        }
        let sigma_lsb = (variance / count).sqrt();
        *metrics = PhaseMetrics {
            mean_lsb,
            sigma_lsb,
            rms_a: sigma_lsb * aps,
            fundamental_a: hann_amplitude_a(frames, phase, mean_lsb, fundamental_hz),
            harmonic2_a: hann_amplitude_a(frames, phase, mean_lsb, 2.0 * fundamental_hz),
            harmonic6_a: hann_amplitude_a(frames, phase, mean_lsb, 6.0 * fundamental_hz),
        };
    }
    TraceMetrics {
        frames: frames.len(),
        phases,
        rail_clip_frames: frames
            .iter()
            .filter(|frame| frame.has_flag(FLAG_RAIL_CLIP))
            .count(),
        win3_ratio: window3_ratio(frames),
    }
}

fn centered_lsb(frame: &RawTraceFrame, phase: usize, midscale: f64, mean_lsb: f64) -> f64 {
    match frame.code.get(phase) {
        Some(code) => f64::from(*code) - midscale - mean_lsb,
        None => 0.0,
    }
}

fn hann_amplitude_a(frames: &[RawTraceFrame], phase: usize, mean_lsb: f64, freq_hz: f64) -> f64 {
    let count = frames.len();
    if count < 4 || !freq_hz.is_finite() || freq_hz <= 0.0 {
        return 0.0;
    }
    let aps = amps_per_lsb();
    let midscale = f64::from(hw::ADC_MIDSCALE_CODE);
    let span = (count - 1) as f64;
    let mut real = 0.0;
    let mut imag = 0.0;
    let mut gain = 0.0;
    for (index, frame) in frames.iter().enumerate() {
        let Some(code) = frame.code.get(phase) else {
            continue;
        };
        let sample = (f64::from(*code) - midscale - mean_lsb) * aps;
        let window = 0.5 - 0.5 * (TAU * index as f64 / span).cos();
        let angle = TAU * freq_hz * index as f64 / TRACE_RATE_HZ;
        real += window * sample * angle.cos();
        imag -= window * sample * angle.sin();
        gain += window;
    }
    if gain <= 0.0 {
        return 0.0;
    }
    2.0 * (real * real + imag * imag).sqrt() / gain
}

fn window3_ratio(frames: &[RawTraceFrame]) -> f64 {
    if frames.is_empty() {
        return 0.0;
    }
    let count = frames
        .iter()
        .filter(|frame| {
            frame.has_flag(FLAG_WINDOW_A)
                && frame.has_flag(FLAG_WINDOW_B)
                && frame.has_flag(FLAG_WINDOW_C)
        })
        .count();
    count as f64 / frames.len() as f64
}

fn kcl_residual_a(hw_frames: &[RawTraceFrame], sim_frames: &[RawTraceFrame]) -> f64 {
    let aps = amps_per_lsb();
    let midscale = f64::from(hw::ADC_MIDSCALE_CODE);
    let mut acc = 0.0;
    for (hw_frame, sim_frame) in hw_frames.iter().zip(sim_frames.iter()) {
        let hw_sum = sum_codes(hw_frame) - 3.0 * midscale;
        let sim_sum = sum_codes(sim_frame) - 3.0 * midscale;
        let delta = hw_sum - sim_sum;
        acc += delta * delta;
    }
    (acc / hw_frames.len() as f64).sqrt() * aps
}

fn sum_codes(frame: &RawTraceFrame) -> f64 {
    frame
        .code
        .iter()
        .fold(0.0, |sum, code| sum + f64::from(*code))
}

fn phase_label(index: usize) -> &'static str {
    match index {
        0 => "A",
        1 => "B",
        2 => "C",
        _ => "?",
    }
}

/// Parse a capture CSV with optional header, `#` comments and trailing extra columns.
pub fn parse_capture_csv(source: &str) -> Result<Vec<RawTraceFrame>, String> {
    frames_from_csv(&canonical_capture_csv(source))
}

fn canonical_capture_csv(source: &str) -> String {
    let mut out = String::from(RAW_TRACE_CSV_HEADER);
    out.push('\n');
    for line in source.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let fields: Vec<&str> = trimmed.split(',').map(str::trim).take(5).collect();
        if fields
            .first()
            .is_some_and(|field| field.eq_ignore_ascii_case("tick"))
        {
            continue;
        }
        for (index, field) in fields.iter().enumerate() {
            if index > 0 {
                out.push(',');
            }
            out.push_str(field);
        }
        out.push('\n');
    }
    out
}

/// Golden trace `kind` domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TraceKind {
    IdleNoise,
    RotatingFoc,
    ScopeWindow,
}

impl TraceKind {
    pub const fn label(self) -> &'static str {
        match self {
            Self::IdleNoise => "idle_noise",
            Self::RotatingFoc => "rotating_foc",
            Self::ScopeWindow => "scope_window",
        }
    }

    pub fn parse(raw: &str) -> Option<Self> {
        match raw {
            "idle_noise" => Some(Self::IdleNoise),
            "rotating_foc" => Some(Self::RotatingFoc),
            "scope_window" => Some(Self::ScopeWindow),
            _ => None,
        }
    }

    pub fn eval_mode(self, mech_rpm: f64) -> EvalMode {
        match self {
            Self::IdleNoise => EvalMode::IdleNoise,
            Self::RotatingFoc => EvalMode::RotatingFoc,
            Self::ScopeWindow => {
                if mech_rpm.abs() > 0.0 {
                    EvalMode::RotatingFoc
                } else {
                    EvalMode::IdleNoise
                }
            }
        }
    }
}

/// Golden trace `status` domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TraceStatus {
    SiliconVerified,
    PendingSilicon,
}

impl TraceStatus {
    pub const fn label(self) -> &'static str {
        match self {
            Self::SiliconVerified => "SILICON_VERIFIED",
            Self::PendingSilicon => "PENDING_SILICON",
        }
    }

    pub fn parse(raw: &str) -> Option<Self> {
        match raw {
            "SILICON_VERIFIED" => Some(Self::SiliconVerified),
            "PENDING_SILICON" => Some(Self::PendingSilicon),
            _ => None,
        }
    }
}

/// Manifest operating point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OperatingPoint {
    pub mech_rpm: f64,
    pub id_ref_a: f64,
    pub iq_ref_a: f64,
    pub enable_tls: bool,
}

/// One validated `traces[]` entry.
#[derive(Clone, Debug, PartialEq)]
pub struct ManifestTrace {
    pub id: String,
    pub file: String,
    pub sha256: String,
    pub kind: TraceKind,
    pub status: TraceStatus,
    pub board_rev: String,
    pub elf_sha256: String,
    pub motor_mounted: bool,
    pub vbus_v: f64,
    pub operating_point: OperatingPoint,
    pub residual_budget: ResidualBudget,
    pub notes: String,
}

/// Validated root manifest.
#[derive(Clone, Debug, PartialEq)]
pub struct Manifest {
    pub version: f64,
    pub description: String,
    pub traces: Vec<ManifestTrace>,
}

/// Parse and validate the read-only golden manifest schema.
pub fn parse_manifest(source: &str) -> Result<Manifest, String> {
    let root = parse_json(source)?;
    let version = required_f64(&root, "version")?;
    if version != 1.0 {
        return Err(format!("manifest version must be 1, got {version}"));
    }
    let description = required_string(&root, "description")?;
    if description.trim().is_empty() {
        return Err("manifest description must not be empty".to_string());
    }
    let traces_json = json_get(&root, "traces")
        .and_then(json_array)
        .ok_or_else(|| "manifest missing `traces` array".to_string())?;
    let mut traces = Vec::with_capacity(traces_json.len());
    for (index, entry) in traces_json.iter().enumerate() {
        traces.push(manifest_trace(entry, index)?);
    }
    Ok(Manifest {
        version,
        description,
        traces,
    })
}

fn manifest_trace(entry: &Json, index: usize) -> Result<ManifestTrace, String> {
    let id = required_string(entry, "id")?;
    let label = if id.is_empty() {
        format!("trace[{index}]")
    } else {
        id.clone()
    };
    let file = required_string(entry, "file")?;
    validate_relative_path(&file).map_err(|error| format!("{label}: {error}"))?;
    let sha256 = required_string(entry, "sha256")?;
    if !is_lower_hex(&sha256, 64) {
        return Err(format!(
            "{label}: sha256 must be 64 lowercase hex characters"
        ));
    }
    let kind_raw = required_string(entry, "kind")?;
    let kind =
        TraceKind::parse(&kind_raw).ok_or_else(|| format!("{label}: unknown kind `{kind_raw}`"))?;
    let status_raw = required_string(entry, "status")?;
    let status = TraceStatus::parse(&status_raw)
        .ok_or_else(|| format!("{label}: unknown status `{status_raw}`"))?;
    let board_rev = required_string(entry, "board_rev")?;
    if board_rev.is_empty() {
        return Err(format!("{label}: board_rev must not be empty"));
    }
    let elf_sha256 = required_string(entry, "elf_sha256")?;
    if !elf_sha256.is_empty() && !is_lower_hex(&elf_sha256, 16) {
        return Err(format!(
            "{label}: elf_sha256 must be 16 lowercase hex characters"
        ));
    }
    if status == TraceStatus::SiliconVerified && elf_sha256.is_empty() {
        return Err(format!("{label}: SILICON_VERIFIED requires elf_sha256"));
    }
    let motor_mounted = required_bool(entry, "motor_mounted")?;
    if kind == TraceKind::IdleNoise && motor_mounted {
        return Err(format!("{label}: idle_noise must be a bare-board capture"));
    }
    let vbus_v = required_f64(entry, "vbus_v")?;
    if vbus_v <= 0.0 {
        return Err(format!("{label}: vbus_v must be positive"));
    }
    let point = json_get(entry, "operating_point")
        .ok_or_else(|| format!("{label}: missing `operating_point` object"))?;
    let operating_point = OperatingPoint {
        mech_rpm: required_f64(point, "mech_rpm")?,
        id_ref_a: required_f64(point, "id_ref_a")?,
        iq_ref_a: required_f64(point, "iq_ref_a")?,
        enable_tls: required_bool(point, "enable_tls")?,
    };
    let budget_json = json_get(entry, "residual_budget")
        .ok_or_else(|| format!("{label}: missing `residual_budget` object"))?;
    let residual_budget =
        budget_from_json(budget_json).map_err(|error| format!("{label}: {error}"))?;
    let notes = required_string(entry, "notes")?;
    Ok(ManifestTrace {
        id,
        file,
        sha256,
        kind,
        status,
        board_rev,
        elf_sha256,
        motor_mounted,
        vbus_v,
        operating_point,
        residual_budget,
        notes,
    })
}

fn validate_relative_path(file: &str) -> Result<(), String> {
    let path = Path::new(file);
    if path.is_absolute()
        || path
            .components()
            .any(|component| matches!(component, Component::ParentDir))
    {
        return Err(format!("file must be relative to the manifest: {file}"));
    }
    Ok(())
}

fn budget_from_json(value: &Json) -> Result<ResidualBudget, String> {
    Ok(ResidualBudget {
        target_signal_a: positive_field(value, "target_signal_a")?,
        max_noise_std_rel_err: positive_field(value, "max_noise_std_rel_err")?,
        max_current_rms_err_a: positive_field(value, "max_current_rms_err_a")?,
        max_h2_err_a: positive_field(value, "max_h2_err_a")?,
        max_window_ratio_err: positive_field(value, "max_window_ratio_err")?,
    })
}

fn positive_field(value: &Json, key: &str) -> Result<f64, String> {
    let number = json_get(value, key)
        .and_then(json_f64)
        .ok_or_else(|| format!("missing numeric `{key}`"))?;
    if !number.is_finite() || number <= 0.0 {
        return Err(format!("`{key}` must be a positive finite number"));
    }
    Ok(number)
}

fn is_lower_hex(text: &str, len: usize) -> bool {
    text.len() == len
        && text
            .bytes()
            .all(|byte| matches!(byte, b'0'..=b'9' | b'a'..=b'f'))
}

fn required_string(value: &Json, key: &str) -> Result<String, String> {
    json_get(value, key)
        .and_then(json_str)
        .map(str::to_string)
        .ok_or_else(|| format!("missing string `{key}`"))
}

fn required_f64(value: &Json, key: &str) -> Result<f64, String> {
    let number = json_get(value, key)
        .and_then(json_f64)
        .ok_or_else(|| format!("missing number `{key}`"))?;
    if !number.is_finite() {
        return Err(format!("`{key}` must be finite"));
    }
    Ok(number)
}

fn required_bool(value: &Json, key: &str) -> Result<bool, String> {
    json_get(value, key)
        .and_then(json_bool)
        .ok_or_else(|| format!("missing bool `{key}`"))
}

/// Zero-dependency JSON tree for the manifest schema.
#[derive(Clone, Debug, PartialEq)]
pub enum Json {
    Null,
    Bool(bool),
    Number(f64),
    Str(String),
    Array(Vec<Json>),
    Object(Vec<(String, Json)>),
}

/// Strict recursive-descent parser for the manifest subset of JSON.
pub fn parse_json(source: &str) -> Result<Json, String> {
    let mut parser = JsonParser {
        chars: source.chars().collect(),
        position: 0,
    };
    let value = parser.value()?;
    parser.skip_whitespace();
    if parser.position != parser.chars.len() {
        return Err(format!("trailing characters at offset {}", parser.position));
    }
    Ok(value)
}

struct JsonParser {
    chars: Vec<char>,
    position: usize,
}

impl JsonParser {
    fn peek(&self) -> Option<char> {
        self.chars.get(self.position).copied()
    }

    fn bump(&mut self) -> Option<char> {
        let current = self.peek()?;
        self.position += 1;
        Some(current)
    }

    fn skip_whitespace(&mut self) {
        while self.peek().is_some_and(|c| c.is_whitespace()) {
            self.position += 1;
        }
    }

    fn expect(&mut self, expected: char) -> Result<(), String> {
        match self.bump() {
            Some(actual) if actual == expected => Ok(()),
            Some(actual) => Err(format!(
                "expected `{expected}` at offset {}, found `{actual}`",
                self.position - 1
            )),
            None => Err(format!("expected `{expected}`, found end of input")),
        }
    }

    fn value(&mut self) -> Result<Json, String> {
        self.skip_whitespace();
        match self.peek() {
            Some('{') => self.object(),
            Some('[') => self.array(),
            Some('"') => self.string().map(Json::Str),
            Some('t') => {
                self.literal("true")?;
                Ok(Json::Bool(true))
            }
            Some('f') => {
                self.literal("false")?;
                Ok(Json::Bool(false))
            }
            Some('n') => {
                self.literal("null")?;
                Ok(Json::Null)
            }
            Some(c) if c == '-' || c.is_ascii_digit() => self.number().map(Json::Number),
            Some(c) => Err(format!("unexpected `{c}` at offset {}", self.position)),
            None => Err("unexpected end of input".to_string()),
        }
    }

    fn literal(&mut self, word: &str) -> Result<(), String> {
        for expected in word.chars() {
            match self.bump() {
                Some(actual) if actual == expected => {}
                Some(actual) => {
                    return Err(format!(
                        "invalid literal: expected `{word}`, found `{actual}`"
                    ))
                }
                None => return Err(format!("invalid literal: expected `{word}`, found end")),
            }
        }
        Ok(())
    }

    fn number(&mut self) -> Result<f64, String> {
        let start = self.position;
        while self
            .peek()
            .is_some_and(|c| c.is_ascii_digit() || matches!(c, '-' | '+' | '.' | 'e' | 'E'))
        {
            self.position += 1;
        }
        let text: String = self
            .chars
            .iter()
            .skip(start)
            .take(self.position - start)
            .collect();
        text.parse::<f64>()
            .map_err(|_| format!("invalid number `{text}`"))
    }

    fn string(&mut self) -> Result<String, String> {
        self.expect('"')?;
        let mut out = String::new();
        loop {
            match self.bump() {
                Some('"') => return Ok(out),
                Some('\\') => {
                    let escaped = self.bump().ok_or("unterminated escape")?;
                    match escaped {
                        '"' => out.push('"'),
                        '\\' => out.push('\\'),
                        '/' => out.push('/'),
                        'b' => out.push('\u{0008}'),
                        'f' => out.push('\u{000C}'),
                        'n' => out.push('\n'),
                        'r' => out.push('\r'),
                        't' => out.push('\t'),
                        'u' => out.push(self.unicode_escape()?),
                        other => return Err(format!("invalid escape `\\{other}`")),
                    }
                }
                Some(c) if c.is_control() => return Err("control character in string".to_string()),
                Some(c) => out.push(c),
                None => return Err("unterminated string".to_string()),
            }
        }
    }

    fn unicode_escape(&mut self) -> Result<char, String> {
        let mut code = 0_u32;
        for _ in 0..4 {
            let digit = self.bump().ok_or("truncated unicode escape")?;
            let value = digit
                .to_digit(16)
                .ok_or_else(|| format!("invalid hex digit `{digit}`"))?;
            code = code * 16 + value;
        }
        char::from_u32(code).ok_or_else(|| format!("invalid unicode scalar U+{code:04X}"))
    }

    fn object(&mut self) -> Result<Json, String> {
        self.expect('{')?;
        let mut entries = Vec::new();
        self.skip_whitespace();
        if self.peek() == Some('}') {
            self.position += 1;
            return Ok(Json::Object(entries));
        }
        loop {
            self.skip_whitespace();
            let key = self.string()?;
            self.skip_whitespace();
            self.expect(':')?;
            let value = self.value()?;
            entries.push((key, value));
            self.skip_whitespace();
            match self.bump() {
                Some(',') => continue,
                Some('}') => return Ok(Json::Object(entries)),
                Some(other) => return Err(format!("expected `,` or `}}`, found `{other}`")),
                None => return Err("unterminated object".to_string()),
            }
        }
    }

    fn array(&mut self) -> Result<Json, String> {
        self.expect('[')?;
        let mut items = Vec::new();
        self.skip_whitespace();
        if self.peek() == Some(']') {
            self.position += 1;
            return Ok(Json::Array(items));
        }
        loop {
            items.push(self.value()?);
            self.skip_whitespace();
            match self.bump() {
                Some(',') => continue,
                Some(']') => return Ok(Json::Array(items)),
                Some(other) => return Err(format!("expected `,` or `]`, found `{other}`")),
                None => return Err("unterminated array".to_string()),
            }
        }
    }
}

pub fn json_get<'a>(value: &'a Json, key: &str) -> Option<&'a Json> {
    match value {
        Json::Object(entries) => entries
            .iter()
            .find(|(entry_key, _)| entry_key == key)
            .map(|(_, entry)| entry),
        _ => None,
    }
}

pub fn json_str(value: &Json) -> Option<&str> {
    match value {
        Json::Str(text) => Some(text),
        _ => None,
    }
}

pub fn json_f64(value: &Json) -> Option<f64> {
    match value {
        Json::Number(number) => Some(*number),
        _ => None,
    }
}

pub fn json_bool(value: &Json) -> Option<bool> {
    match value {
        Json::Bool(flag) => Some(*flag),
        _ => None,
    }
}

pub fn json_array(value: &Json) -> Option<&[Json]> {
    match value {
        Json::Array(items) => Some(items),
        _ => None,
    }
}
