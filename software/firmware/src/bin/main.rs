#![deny(warnings)]
#![no_main]
#![no_std]

#[cfg(all(feature = "hil-enable-zero", feature = "hil-open-loop"))]
compile_error!("hil-enable-zero and hil-open-loop cannot be enabled together");
#[cfg(all(feature = "hil-calib-rww", feature = "hil-open-loop"))]
compile_error!("hil-calib-rww and hil-open-loop cannot be enabled together");
#[cfg(all(feature = "hil-calib-rww", feature = "hil-enable-zero"))]
compile_error!("hil-calib-rww and hil-enable-zero cannot be enabled together");

mod trace;

use core::panic::PanicInfo;
use core::sync::atomic::{AtomicI32, AtomicU32, AtomicU8, Ordering};

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
use algorithms::clear_fault_gate;
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
use algorithms::joint::service_supervisor::{decode_command, pack_feedback, FeedbackSnapshot};
use algorithms::joint::service_supervisor::{Supervisor, SupervisorEvent, TaskId};
use algorithms::motor::config_motor;
use algorithms::motor::config_policy as policy;
use algorithms::motor::service_gate::{
    gains_from_q14, select_valid_boot_record, validate_boot_slot, CalibSlotId, CalibStore,
    CommitAction, FrozenCalib,
};
use algorithms::{
    EncoderMonitor, EncoderParams, Fault, FsmRuntime, Health, TlsGainGate, TlsGateStatus,
    TlsSampleInput, WK4310H,
};
use bsp::motor::bus_adc::{vrefbuf_csr, Adc, AdcPins, VALID_MASK_ALL};
use bsp::motor::bus_can::Can;
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
use bsp::motor::bus_can::{CanPins, ClassicFrame, Recovery, RxError, TxError};
use bsp::motor::bus_comp;
use bsp::motor::bus_encoder::{Encoder, EncoderId, EncoderPins};
use bsp::motor::bus_pwm::{emergency_moe_off, Pwm, PwmPins};
use bsp::motor::service_calib;
use bsp::motor::service_ccm;
use bsp::motor::service_clock;
use bsp::motor::service_dwt::Dwt;
use bsp::motor::service_timebase::{self, Timebase as ServiceTimebase};
use bsp::motor::service_trace::{Trace, TracePins};
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
use contracts::joint::config_budget::CAN_TIMEOUT_MS;
#[cfg(not(feature = "hil-open-loop"))]
use contracts::joint::config_budget::ISR_PERIOD_US;
use contracts::joint::config_budget::{ISR_BUDGET_US, SYS_CLK_HZ};
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
use contracts::joint::protocol_events::Cmd;
use contracts::joint::protocol_faults::FaultCode;
#[cfg(not(feature = "hil-open-loop"))]
use contracts::joint::protocol_faults::{StatusWord, SAMPLE_VALID_BIT, WINDOW_OK_BIT};
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
use contracts::joint::protocol_fsm::LoopAction;
use contracts::joint::protocol_fsm::SysEvent;
use contracts::joint::protocol_icd::GAIN_Q14_ONE;
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
use contracts::joint::protocol_icd::{fb_diag_id, fb_id, CLASSIC_CAN_MAX_BYTES, TTL_MS_NONE};
#[cfg(not(feature = "hil-open-loop"))]
use contracts::joint::protocol_snapshot::{FastSnapshot, FastView};
use contracts::joint::protocol_wire::gain_to_q14;
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
use contracts::joint::protocol_wire::{amps_to_ma, ma_to_amps};
use contracts::motor::config_hw;
use contracts::motor::protocol_calib::{
    DualWindowSettler, OffsetFault, OffsetInput, OffsetWindow, OFFSET_MID_CODE,
};
use contracts::motor::protocol_safety::{
    ActiveCalibration, RawTraceFrame, SafetyState, TripReason, FLAG_FROZEN, FLAG_RAIL_CLIP,
    FLAG_TRIPPED, FLAG_WINDOW_A, FLAG_WINDOW_B, FLAG_WINDOW_C,
};
#[cfg(not(feature = "hil-open-loop"))]
use contracts::motor::protocol_types::DqTarget;
use contracts::motor::protocol_types::{Duty, Mode};
use cortex_m_rt::{exception, ExceptionFrame};
use defmt_rtt as _;
use embassy_stm32::pac::{RCC, TIM1 as TIM1_REGS};
#[cfg(not(feature = "hil-open-loop"))]
use foc_fast_core::motor::chain_fast::FastInput;
use foc_fast_core::motor::chain_fast::FastLoop;
#[cfg(feature = "hil-open-loop")]
use foc_fast_core::motor::chain_foc::inverse_park;
#[cfg(not(feature = "hil-open-loop"))]
use foc_fast_core::motor::chain_foc::{sin_cos, SinCos};
use foc_fast_core::motor::chain_mit::{mit_impedance, MitCommand, MitFeedback, MitLimits};
use foc_fast_core::motor::chain_sampling::{SampleClass, WindowMask};
#[cfg(not(feature = "hil-open-loop"))]
use foc_fast_core::motor::chain_sense::currents;
use foc_fast_core::motor::chain_sense::SenseParams;
#[cfg(feature = "hil-open-loop")]
use foc_fast_core::motor::chain_svpwm::{normalize_volts_with_inv, space_vector_pwm};
use motor_safety::{CalibrationBank, RawSafetyInput, SafetyInterlock, SafetySupervisor};
use rtic::app;
use rtic_monotonics::systick::prelude::*;

#[derive(Clone, Copy, Debug)]
struct EncFrame {
    t_us: u32,
    theta_e_rad: f32,
    omega_e_rad_s: f32,
    health_flags: u32,
}

struct CanState {
    can: Option<Can>,
    session_gen: u32,
    rx_active: bool,
    last_rx_us: u32,
}

#[cfg(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
))]
fn can_state_hil_probe(state: &CanState) {
    let _ = (
        state.can.is_none(),
        state.session_gen,
        state.rx_active,
        state.last_rx_us,
    );
}

struct EncSnapshot {
    seq: AtomicU32,
    words: [AtomicU32; 4],
}

impl EncSnapshot {
    const fn new() -> Self {
        Self {
            seq: AtomicU32::new(0),
            words: [const { AtomicU32::new(0) }; 4],
        }
    }
    fn write(&self, frame: &EncFrame) {
        let seq = self.seq.load(Ordering::Relaxed);
        self.seq.store(seq.wrapping_add(1), Ordering::Release);
        core::sync::atomic::compiler_fence(Ordering::Release);
        self.words[0].store(frame.t_us, Ordering::Relaxed);
        self.words[1].store(frame.theta_e_rad.to_bits(), Ordering::Relaxed);
        self.words[2].store(frame.omega_e_rad_s.to_bits(), Ordering::Relaxed);
        self.words[3].store(frame.health_flags, Ordering::Relaxed);
        self.seq.store(seq.wrapping_add(2), Ordering::Release);
    }
    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    fn read_once(&self) -> Option<EncFrame> {
        let s0 = self.seq.load(Ordering::Acquire);
        if s0 & 1 != 0 {
            return None;
        }
        let t_us = self.words[0].load(Ordering::Relaxed);
        let theta_e_rad = f32::from_bits(self.words[1].load(Ordering::Relaxed));
        let omega_e_rad_s = f32::from_bits(self.words[2].load(Ordering::Relaxed));
        let health_flags = self.words[3].load(Ordering::Relaxed);
        let s1 = self.seq.load(Ordering::Acquire);
        if s0 == s1 {
            Some(EncFrame {
                t_us,
                theta_e_rad,
                omega_e_rad_s,
                health_flags,
            })
        } else {
            None
        }
    }
}

systick_monotonic!(Mono, 2_000);

const ISR_BUDGET_CYCLES: u32 = ISR_BUDGET_US * (SYS_CLK_HZ / 1_000_000);

#[cfg(feature = "hil-open-loop")]
const OL_V_TARGET_V: f32 = 6.2;
#[cfg(feature = "hil-open-loop")]
const OL_RAMP_TICKS: u32 = 4_000;
#[cfg(feature = "hil-open-loop")]
const OL_FREEZE_TICK: u32 = 30_000;
#[cfg(feature = "hil-open-loop")]
const OL_STOP_TICK: u32 = 60_000;
#[cfg(feature = "hil-open-loop")]
const OL_DTHETA_RAD: f32 = core::f32::consts::TAU * 78.125 / 20_000.0;

const ENC_OMEGA_ALPHA: f32 = 0.25;
const ENC_DT_MIN_US: u32 = policy::ENC_CTRL_PERIOD_US / 2;
const ENC_OMEGA_MECH_MAX_RAD_S: f32 = policy::ENC_MECH_RPM_MAX * core::f32::consts::TAU / 60.0;
const ENC_ARM_OK_FRAMES: u8 = 20;
const ENC_RESET_HOLDOFF_FRAMES: u16 = 20;
const ENC_MECH_ZERO_RAD: f32 = 0.0;
const ENC_EXTRAP_MAX_US: u32 = policy::ENC_EXTRAP_MAX_US;
#[cfg(not(feature = "hil-open-loop"))]
const FAST_PUB_DIV: u8 = 20;

const MIT_LIMITS: MitLimits = MitLimits {
    max_torque_nm: config_motor::STALL_TORQUE_NM,
    kt_nm_per_a: config_motor::KT_NM_PER_A,
    max_iq_amps: config_motor::STALL_CURRENT_A,
};
const MIT_KP_NM_PER_RAD: f32 = 0.0;
const MIT_KD_NM_S_PER_RAD: f32 = 0.0;
const MIT_THETA_DES_RAD: f32 = 0.0;

const ENC_FLAG_OK: u32 = 1;
const ENC_FLAG_MAG_WARN: u32 = 2;
const ENC_FLAG_REJECTED: u32 = 4;
const ENC_FLAG_LATCHED: u32 = 8;
const ENC_FLAG_ARMED: u32 = 16;

static ADC_ERRORS: AtomicU32 = AtomicU32::new(0);
static OVP_TRIPPED: AtomicU32 = AtomicU32::new(0);
static ISR_CYCLES_LAST: AtomicU32 = AtomicU32::new(0);
static ISR_CYCLES_MAX: AtomicU32 = AtomicU32::new(0);
static ISR_OVERRUNS: AtomicU32 = AtomicU32::new(0);
static ISR_COUNT: AtomicU32 = AtomicU32::new(0);
static CALIB_STEPS: AtomicU32 = AtomicU32::new(0);
static LAST_VBUS_RAW: AtomicU32 = AtomicU32::new(0);
static LAST_TIM1_CNT: AtomicU32 = AtomicU32::new(0);
static ZERO_SUM: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
static ZERO_N: AtomicU32 = AtomicU32::new(0);
static ACTIVE_OFF_MILLI: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
static SAFE_OFF_LSB: [AtomicI32; 3] = [const { AtomicI32::new(0) }; 3];
static SAFE_OFF_VALID: AtomicU8 = AtomicU8::new(0);
static SAFETY_TRIPS: AtomicU32 = AtomicU32::new(0);
static PROMOTIONS: AtomicU32 = AtomicU32::new(0);
static CALIB_FAULT: AtomicU32 = AtomicU32::new(0);
static GLITCH_COUNT: AtomicU32 = AtomicU32::new(0);

static CURRENT_BEAT_US: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static CAN_BEAT_US: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static CAN_RX_LAST_US: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static CAN_RX_REJECTED: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static CAN_TX_BUSY: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static CAN_STATE: AtomicU32 = AtomicU32::new(2);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static SESSION_EPOCH: AtomicU32 = AtomicU32::new(1);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static CAN_SESSION_RESET: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static RUN_SESSION: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static RUN_TARGET_GEN: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static TARGET_PACKED: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static RUN_DEADLINE_US: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static ACTIVE_SESSION: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static BRIDGE_ON: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static REARM_REQ: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static REARM_SESSION: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static REARM_ACK: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static RAW_HEALTH_OK: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static FAULT_FREE_SINCE_US: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static SAFETY_REASON_ATOMIC: AtomicU32 = AtomicU32::new(0xFF);
static MODE_ATOMIC: AtomicU8 = AtomicU8::new(Mode::SelfTest as u8);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static FAULT_CODE_ATOMIC: AtomicU8 = AtomicU8::new(FaultCode::None as u8);
static SUPERVISOR_FAULT: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static CALIB_LAST_DROPPED: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static MIN_SESSION: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static PENDING_REARM: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static PENDING_SINCE_US: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static FAULT_GEN: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static FSM_IN_FAULT: AtomicU32 = AtomicU32::new(0);

static ENC_SNAPSHOT: EncSnapshot = EncSnapshot::new();
static ENC_READ_OK: AtomicU32 = AtomicU32::new(0);
static ENC_CRC_ERR: AtomicU32 = AtomicU32::new(0);
#[cfg(not(feature = "hil-open-loop"))]
static FAST_SNAPSHOT: FastSnapshot = FastSnapshot::empty();

#[cfg(feature = "hil-open-loop")]
struct OpenLoopDiag {
    tls_status: AtomicU32,
    gain_ppm: [AtomicU32; 3],
    min: [AtomicU32; 3],
    max: [AtomicU32; 3],
    spike_n: AtomicU32,
    spike_cnt: AtomicU32,
    spike_max_kcl: AtomicU32,
    status_hist: [AtomicU32; 7],
}

#[cfg(feature = "hil-open-loop")]
static OL_DIAG: OpenLoopDiag = OpenLoopDiag {
    tls_status: AtomicU32::new(0),
    gain_ppm: [const { AtomicU32::new(0) }; 3],
    min: [const { AtomicU32::new(4_095) }; 3],
    max: [const { AtomicU32::new(0) }; 3],
    spike_n: AtomicU32::new(0),
    spike_cnt: AtomicU32::new(0),
    spike_max_kcl: AtomicU32::new(0),
    status_hist: [const { AtomicU32::new(0) }; 7],
};

static SAFETY_INTERLOCK: SafetyInterlock = SafetyInterlock::new();

static CALIB_BANK: CalibrationBank = CalibrationBank::new();
static PERSIST_REQUEST: AtomicU32 = AtomicU32::new(0);
static FLASH_WRITE_BUSY: AtomicU32 = AtomicU32::new(0);

const CALIB_QUEUE_LEN: usize = 64;
const _: () = assert!(CALIB_QUEUE_LEN.is_power_of_two());

struct CalibQueueSlot {
    w0: AtomicU32,
    w1: AtomicU32,
}

impl CalibQueueSlot {
    const fn new() -> Self {
        Self {
            w0: AtomicU32::new(0),
            w1: AtomicU32::new(0),
        }
    }
    #[inline]
    fn write(&self, input: TlsSampleInput) {
        let flags = u32::from(input.window_all_three)
            | (u32::from(input.reconstructed) << 1)
            | (u32::from(input.rail_clip) << 2);
        let w0 = u32::from(input.code[0]) | (u32::from(input.code[1]) << 16);
        let w1 = u32::from(input.code[2]) | (flags << 16);
        self.w0.store(w0, Ordering::Relaxed);
        self.w1.store(w1, Ordering::Relaxed);
    }
    #[inline]
    fn read(&self) -> TlsSampleInput {
        let w0 = self.w0.load(Ordering::Relaxed);
        let w1 = self.w1.load(Ordering::Relaxed);
        let flags = w1 >> 16;
        TlsSampleInput {
            code: [
                (w0 & 0xFFFF) as u16,
                (w0 >> 16) as u16,
                (w1 & 0xFFFF) as u16,
            ],
            window_all_three: flags & 1 != 0,
            reconstructed: flags & 2 != 0,
            rail_clip: flags & 4 != 0,
        }
    }
}

struct CalibQueue {
    head: AtomicU32,
    tail: AtomicU32,
    dropped: AtomicU32,
    slots: [CalibQueueSlot; CALIB_QUEUE_LEN],
}

impl CalibQueue {
    const fn new() -> Self {
        Self {
            head: AtomicU32::new(0),
            tail: AtomicU32::new(0),
            dropped: AtomicU32::new(0),
            slots: [const { CalibQueueSlot::new() }; CALIB_QUEUE_LEN],
        }
    }
    #[inline]
    fn push(&self, input: TlsSampleInput) {
        let head = self.head.load(Ordering::Relaxed);
        let tail = self.tail.load(Ordering::Acquire);
        if head.wrapping_sub(tail) >= CALIB_QUEUE_LEN as u32 {
            self.dropped.fetch_add(1, Ordering::Relaxed);
            return;
        }
        let idx = (head as usize) & (CALIB_QUEUE_LEN - 1);
        if let Some(slot) = self.slots.get(idx) {
            slot.write(input);
        }
        self.head.store(head.wrapping_add(1), Ordering::Release);
    }
    fn pop(&self) -> Option<TlsSampleInput> {
        let tail = self.tail.load(Ordering::Relaxed);
        let head = self.head.load(Ordering::Acquire);
        if tail == head {
            return None;
        }
        let idx = (tail as usize) & (CALIB_QUEUE_LEN - 1);
        let slot = self.slots.get(idx)?;
        let item = slot.read();
        self.tail.store(tail.wrapping_add(1), Ordering::Release);
        Some(item)
    }
    fn dropped(&self) -> u32 {
        self.dropped.load(Ordering::Relaxed)
    }
}

static CALIB_QUEUE: CalibQueue = CalibQueue::new();

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
const CMD_QUEUE_LEN: usize = contracts::joint::config_budget::CMD_Q;
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
const _: () = assert!(CMD_QUEUE_LEN.is_power_of_two());

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[derive(Clone, Copy)]
struct QueuedCmd {
    raw: [u8; CLASSIC_CAN_MAX_BYTES],
    rx_us: u32,
    session_gen: u32,
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
struct CmdQueueSlot {
    w0: AtomicU32,
    w1: AtomicU32,
    w2: AtomicU32,
    w3: AtomicU32,
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
impl CmdQueueSlot {
    const fn new() -> Self {
        Self {
            w0: AtomicU32::new(0),
            w1: AtomicU32::new(0),
            w2: AtomicU32::new(0),
            w3: AtomicU32::new(0),
        }
    }
    #[inline]
    fn write(&self, cmd: QueuedCmd) {
        let [a0, a1, a2, a3, b0, b1, b2, b3] = cmd.raw;
        self.w0
            .store(u32::from_le_bytes([a0, a1, a2, a3]), Ordering::Relaxed);
        self.w1
            .store(u32::from_le_bytes([b0, b1, b2, b3]), Ordering::Relaxed);
        self.w2.store(cmd.rx_us, Ordering::Relaxed);
        self.w3.store(cmd.session_gen, Ordering::Relaxed);
    }
    #[inline]
    fn read(&self) -> QueuedCmd {
        let [a0, a1, a2, a3] = self.w0.load(Ordering::Relaxed).to_le_bytes();
        let [b0, b1, b2, b3] = self.w1.load(Ordering::Relaxed).to_le_bytes();
        QueuedCmd {
            raw: [a0, a1, a2, a3, b0, b1, b2, b3],
            rx_us: self.w2.load(Ordering::Relaxed),
            session_gen: self.w3.load(Ordering::Relaxed),
        }
    }
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
struct CmdQueue {
    head: AtomicU32,
    tail: AtomicU32,
    dropped: AtomicU32,
    slots: [CmdQueueSlot; CMD_QUEUE_LEN],
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
impl CmdQueue {
    const fn new() -> Self {
        Self {
            head: AtomicU32::new(0),
            tail: AtomicU32::new(0),
            dropped: AtomicU32::new(0),
            slots: [const { CmdQueueSlot::new() }; CMD_QUEUE_LEN],
        }
    }
    fn push(&self, cmd: QueuedCmd) {
        let head = self.head.load(Ordering::Relaxed);
        let tail = self.tail.load(Ordering::Acquire);
        if head.wrapping_sub(tail) >= CMD_QUEUE_LEN as u32 {
            self.dropped.fetch_add(1, Ordering::Relaxed);
            return;
        }
        let idx = (head as usize) & (CMD_QUEUE_LEN - 1);
        if let Some(slot) = self.slots.get(idx) {
            slot.write(cmd);
        }
        self.head.store(head.wrapping_add(1), Ordering::Release);
    }
    fn pop(&self) -> Option<QueuedCmd> {
        let tail = self.tail.load(Ordering::Relaxed);
        let head = self.head.load(Ordering::Acquire);
        if tail == head {
            return None;
        }
        let idx = (tail as usize) & (CMD_QUEUE_LEN - 1);
        let slot = self.slots.get(idx)?;
        let cmd = slot.read();
        self.tail.store(tail.wrapping_add(1), Ordering::Release);
        Some(cmd)
    }
    fn dropped(&self) -> u32 {
        self.dropped.load(Ordering::Relaxed)
    }
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static CMD_QUEUE: CmdQueue = CmdQueue::new();

#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
#[inline(never)]
fn push_trace_and_queue(tick: u32, code: [u16; 3], status: u8, freeze_reason: Option<TripReason>) {
    let mask = WindowMask {
        valid: [status & 1 != 0, status & 2 != 0, status & 4 != 0],
    };
    let window_ok = status & 8 != 0;
    let all_valid = status & 16 != 0;
    let [ca, cb, cc] = code;
    let rail_clip =
        !(64..=4_032).contains(&ca) || !(64..=4_032).contains(&cb) || !(64..=4_032).contains(&cc);
    let [wa, wb, wc] = mask.valid;
    let mut flags = 0u16;
    if wa {
        flags |= FLAG_WINDOW_A;
    }
    if wb {
        flags |= FLAG_WINDOW_B;
    }
    if wc {
        flags |= FLAG_WINDOW_C;
    }
    if rail_clip {
        flags |= FLAG_RAIL_CLIP;
    }
    if let Some(reason) = freeze_reason {
        flags |= if reason == TripReason::Glitch {
            FLAG_FROZEN
        } else {
            FLAG_TRIPPED
        };
    }
    trace::BLACKBOX.push(RawTraceFrame { tick, code, flags }, freeze_reason);
    CALIB_QUEUE.push(TlsSampleInput {
        code,
        window_all_three: window_ok
            && all_valid
            && matches!(mask.classify(), SampleClass::ThreeOfThree),
        reconstructed: false,
        rail_clip,
    });
}

#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
#[inline(never)]
fn calibration_window_mask(duty: Duty) -> WindowMask {
    match duty {
        Duty::Coast => WindowMask { valid: [false; 3] },
        Duty::Pwm { a, b, c } => WindowMask::from_duty(
            [
                (a.get().to_ratio() + 1.0) * 0.5,
                (b.get().to_ratio() + 1.0) * 0.5,
                (c.get().to_ratio() + 1.0) * 0.5,
            ],
            policy::TLS_CAL_D_MAX,
        ),
    }
}

#[inline]
fn wrap_tau(x: f32) -> f32 {
    const INV_TAU: f32 = 1.0 / core::f32::consts::TAU;
    if !x.is_finite() || x.abs() > 1.0e4 {
        return 0.0;
    }
    let k = (x * INV_TAU) as i32;
    let mut r = x - (k as f32) * core::f32::consts::TAU;
    if r >= core::f32::consts::TAU {
        r -= core::f32::consts::TAU;
    } else if r < 0.0 {
        r += core::f32::consts::TAU;
    }
    if !(0.0..core::f32::consts::TAU).contains(&r) {
        0.0
    } else {
        r
    }
}

#[inline]
fn clamp_omega_mech(omega: f32) -> f32 {
    if omega.is_finite() {
        omega.clamp(-ENC_OMEGA_MECH_MAX_RAD_S, ENC_OMEGA_MECH_MAX_RAD_S)
    } else {
        0.0
    }
}

#[cfg(not(feature = "hil-open-loop"))]
#[inline]
fn finite_or_zero(x: f32) -> f32 {
    if x.is_finite() {
        x
    } else {
        0.0
    }
}

#[cfg(not(feature = "hil-open-loop"))]
const fn fault_code_for(reason: TripReason) -> FaultCode {
    match reason {
        TripReason::OverCurrentRaw | TripReason::KclRho | TripReason::RailClip => {
            FaultCode::OverCurrent
        }
        TripReason::AdcTimeout | TripReason::PwmWindow => FaultCode::AdcTimeout,
        TripReason::OverVoltage | TripReason::Comp6Break => FaultCode::OverVoltage,
        TripReason::UnderVoltage => FaultCode::UnderVoltage,
        TripReason::NfaultPin => FaultCode::NfaultPin,
        TripReason::EncoderLoss => FaultCode::EncoderCrc,
        TripReason::CtrlInvalid | TripReason::HardFault => FaultCode::HardFault,
        TripReason::Watchdog => FaultCode::CommTimeout,
        TripReason::CalInvalid => FaultCode::CalibLatched,
        TripReason::Glitch => FaultCode::None,
    }
}

#[inline]
fn milli(x: f32) -> i32 {
    let scaled = x * 1_000.0;
    if scaled >= 0.0 {
        (scaled + 0.5) as i32
    } else {
        (scaled - 0.5) as i32
    }
}

#[inline]
fn store_active_offset(off: [f32; 3]) {
    for (i, v) in off.iter().enumerate() {
        ACTIVE_OFF_MILLI[i].store(milli(*v) as u32, Ordering::Relaxed);
    }
}

#[cfg(feature = "hil-open-loop")]
#[inline]
fn store_gain_ppm(gain: [f32; 3]) {
    for (slot, g) in OL_DIAG.gain_ppm.iter().zip(gain) {
        slot.store((g * 1_000_000.0) as u32, Ordering::Relaxed);
    }
}

#[cfg(feature = "hil-open-loop")]
#[inline]
fn track_open_loop_extremes(code: [u16; 3]) {
    for (i, c) in code.iter().enumerate() {
        let v = u32::from(*c);
        if v < OL_DIAG.min[i].load(Ordering::Relaxed) {
            OL_DIAG.min[i].store(v, Ordering::Relaxed);
        }
        if v > OL_DIAG.max[i].load(Ordering::Relaxed) {
            OL_DIAG.max[i].store(v, Ordering::Relaxed);
        }
    }
}

#[inline]
fn latch_trip(safety: &mut SafetySupervisor, reason: TripReason) {
    let was_armed = safety.state() == SafetyState::Armed;
    let _ = safety.trip(reason);
    let _ = safety.latch();
    SAFETY_INTERLOCK.latch();
    if was_armed {
        SAFETY_TRIPS.fetch_add(1, Ordering::Relaxed);
    }
}

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    emergency_moe_off();
    trace::BLACKBOX.freeze_from_fault(TripReason::CtrlInvalid);
    loop {
        cortex_m::asm::wfi();
    }
}

#[exception]
unsafe fn HardFault(_ef: &ExceptionFrame) -> ! {
    cortex_m::interrupt::disable();
    emergency_moe_off();
    trace::BLACKBOX.freeze_from_fault(TripReason::HardFault);
    loop {
        cortex_m::asm::wfi();
    }
}

#[app(
    device = embassy_stm32::pac,
    peripherals = false,
    dispatchers = [SPI2, SPI3, SPI4, I2C1_EV]
)]
mod app {
    use super::*;
    #[cfg(not(feature = "hil-open-loop"))]
    struct FastState {
        last_code: [u16; 3],
        last_vbus_raw: u16,
        last_window_ok: bool,
        last_all_valid: bool,
        #[cfg(not(any(
            feature = "hil-enable-zero",
            feature = "hil-open-loop",
            feature = "hil-calib-rww"
        )))]
        enc_frame: EncFrame,
        #[cfg(not(any(
            feature = "hil-enable-zero",
            feature = "hil-open-loop",
            feature = "hil-calib-rww"
        )))]
        enc_have: bool,
        enc_theta_e: f32,
        enc_omega_e: f32,
        fast_pub_ticks: u8,
        last_elapsed: u32,
        fast_i_dq: [f32; 2],
        pending_view: FastView,
        target_d: f32,
        target_q: f32,
        #[cfg(not(any(
            feature = "hil-enable-zero",
            feature = "hil-open-loop",
            feature = "hil-calib-rww"
        )))]
        cmd_run: bool,
        closed_loop: bool,
    }
    #[cfg(feature = "hil-open-loop")]
    struct OpenLoopState {
        tick: u32,
        theta_rad: f32,
    }
    pub struct CurrentState {
        adc: Adc,
        pwm: Pwm,
        dwt: Dwt,
        trace: Trace,
        safety: SafetySupervisor,
        fast: FastLoop,
        active_gen: u32,
        max_cycles: u32,
        bridge_enabled: bool,
        driver_awake: bool,
        last_tick: u32,
        last_duty: Duty,
        window_mask: WindowMask,
        cal_snapshot: ActiveCalibration,
        #[cfg(not(feature = "hil-open-loop"))]
        fast_io: FastState,
        #[cfg(feature = "hil-open-loop")]
        ol: OpenLoopState,
    }
    #[shared]
    struct Shared {}
    const CALIB_TIMEOUT_US: u32 = 1_500_000;
    const CALIB_STILL_COUNTS: u16 = 4;
    const CALIB_STILL_COUNTS_PER_SEC: u16 = 136;
    const CALIB_FINAL_SAMPLES: u32 = 4096;
    fn encoder_angle(raw: Option<[u8; 3]>) -> Option<u16> {
        let frame = algorithms::parse(raw?).ok()?;
        if frame.is_locked() {
            return None;
        }
        Some(frame.angle_raw)
    }
    fn angle_delta(a: u16, b: u16) -> u16 {
        let d = (i32::from(a) - i32::from(b)).rem_euclid(16_384) as u16;
        d.min(16_384 - d)
    }
    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    const ENC_FRAME_ZERO: EncFrame = EncFrame {
        t_us: 0,
        theta_e_rad: 0.0,
        omega_e_rad_s: 0.0,
        health_flags: 0,
    };
    #[cfg(not(feature = "hil-open-loop"))]
    const FAST_VIEW_ZERO: FastView = FastView {
        t_us: 0,
        i_abc_amps: [0.0; 3],
        i_dq_amps: [0.0; 2],
        duty_norm: [0.0; 3],
        theta_e_rad: 0.0,
        vbus_v: 0.0,
        isr_cycles: 0,
        state: 0,
        margin_permille: 0,
        dropped: 0,
        seq_hint: 0,
    };
    fn enc_health_flag(health: Health) -> u32 {
        match health {
            Health::Ok => ENC_FLAG_OK,
            Health::MagWarn { .. } => ENC_FLAG_MAG_WARN,
            Health::Rejected(_) => ENC_FLAG_REJECTED,
            Health::Latched(_) => ENC_FLAG_LATCHED,
        }
    }
    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    #[inline(always)]
    fn revoke_run(current: &mut CurrentState) {
        if current.bridge_enabled {
            current.pwm.coast();
            current.bridge_enabled = false;
        }
        BRIDGE_ON.store(0, Ordering::Relaxed);
        ACTIVE_SESSION.store(0, Ordering::Relaxed);
    }
    #[inline(always)]
    fn latch_off(current: &mut CurrentState) {
        current.pwm.coast();
        current.bridge_enabled = false;
        let _ = current.safety.latch();
        SAFETY_INTERLOCK.latch();
    }
    #[inline(always)]
    fn coast_and_trip(current: &mut CurrentState, reason: TripReason) {
        current.pwm.coast();
        current.bridge_enabled = false;
        latch_trip(&mut current.safety, reason);
    }
    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(never)]
    fn service_recovery(
        current: &mut CurrentState,
        code: [u16; 3],
        vbus_raw: u16,
        all_valid: bool,
        window_ok: bool,
        tick: u32,
        now_us: u32,
    ) {
        BRIDGE_ON.store(0, Ordering::Relaxed);
        ACTIVE_SESSION.store(0, Ordering::Relaxed);
        if let Some(reason) = current.safety.reason() {
            SAFETY_REASON_ATOMIC.store(reason as u32, Ordering::Relaxed);
        }
        let vbus_ok = (policy::VBUS_UVLO_RAW..policy::VBUS_OVP_RAW).contains(&vbus_raw);
        let raw_ok = all_valid
            && window_ok
            && vbus_ok
            && !current.pwm.break_tripped()
            && !current.pwm.nfault_low()
            && current.safety.raw_health_ok(
                RawSafetyInput {
                    code,
                    window_ok,
                    adc_ok: all_valid,
                    tick,
                },
                policy::FAULT_CLEAR_MAX_AMPS,
            );
        if raw_ok {
            if RAW_HEALTH_OK.load(Ordering::Relaxed) == 0 {
                FAULT_FREE_SINCE_US.store(now_us, Ordering::Relaxed);
            }
            RAW_HEALTH_OK.store(1, Ordering::Relaxed);
        } else {
            RAW_HEALTH_OK.store(0, Ordering::Relaxed);
            FAULT_FREE_SINCE_US.store(now_us, Ordering::Relaxed);
            REARM_REQ.store(0, Ordering::Release);
        }
        let request = REARM_REQ.load(Ordering::Acquire);
        if request == 0
            || REARM_ACK.load(Ordering::Acquire) == request
            || current.bridge_enabled
            || current.pwm.break_tripped()
            || current.pwm.nfault_low()
            || !raw_ok
        {
            return;
        }
        if ((REARM_SESSION
            .load(Ordering::Acquire)
            .wrapping_sub(MIN_SESSION.load(Ordering::Acquire))) as i32)
            < 0
        {
            REARM_REQ.store(0, Ordering::Release);
            return;
        }
        let hold = now_us.wrapping_sub(FAULT_FREE_SINCE_US.load(Ordering::Relaxed));
        if hold < policy::FAULT_CLEAR_HOLD_US {
            return;
        }
        if current.safety.state() == SafetyState::Armed {
            RAW_HEALTH_OK.store(0, Ordering::Relaxed);
            REARM_ACK.store(request, Ordering::Release);
        } else if current.safety.rearm_checked(true, true) {
            SAFETY_INTERLOCK.rearm();
            RAW_HEALTH_OK.store(0, Ordering::Relaxed);
            REARM_ACK.store(request, Ordering::Release);
        }
    }
    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(never)]
    fn reset_health(now_us: u32) {
        RAW_HEALTH_OK.store(0, Ordering::Relaxed);
        FAULT_FREE_SINCE_US.store(now_us, Ordering::Relaxed);
        REARM_REQ.store(0, Ordering::Release);
    }
    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(never)]
    fn update_encoder_view(current: &mut CurrentState, now_us: u32) {
        if let Some(frame) = ENC_SNAPSHOT.read_once() {
            current.fast_io.enc_frame = frame;
            current.fast_io.enc_have = true;
        }
        if !current.fast_io.enc_have {
            current.fast_io.enc_theta_e = 0.0;
            current.fast_io.enc_omega_e = 0.0;
            return;
        }
        let frame = current.fast_io.enc_frame;
        let raw_age_us = now_us.wrapping_sub(frame.t_us);
        let stale = raw_age_us > ENC_EXTRAP_MAX_US;
        let age_us = if stale { ENC_EXTRAP_MAX_US } else { raw_age_us };
        let dt_s = (age_us as f32) * 1e-6;
        let theta = wrap_tau(finite_or_zero(
            frame.theta_e_rad + frame.omega_e_rad_s * dt_s,
        ));
        current.fast_io.enc_theta_e = theta;
        current.fast_io.enc_omega_e = frame.omega_e_rad_s;
        let latched = frame.health_flags & ENC_FLAG_LATCHED != 0;
        let armed = frame.health_flags & ENC_FLAG_ARMED != 0;
        if current.fast_io.closed_loop {
            if latched || stale {
                current.fast_io.closed_loop = false;
                coast_and_trip(current, TripReason::EncoderLoss);
            } else if !current.fast_io.cmd_run || !armed {
                current.fast_io.closed_loop = false;
            }
        } else if current.fast_io.cmd_run && armed && !latched && !stale {
            current.fast_io.closed_loop = true;
        }
        if current.fast_io.closed_loop && current.safety.state() == SafetyState::Armed {
            if !current.bridge_enabled && current.pwm.enable_outputs().is_ok() {
                current.bridge_enabled = true;
                BRIDGE_ON.store(1, Ordering::Relaxed);
                ACTIVE_SESSION.store(RUN_SESSION.load(Ordering::Acquire), Ordering::Relaxed);
            }
        } else if current.bridge_enabled && !current.fast_io.closed_loop {
            revoke_run(current);
        }
    }
    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(never)]
    fn update_command(current: &mut CurrentState, now_us: u32) {
        let session = RUN_SESSION.load(Ordering::Acquire);
        let target_gen = RUN_TARGET_GEN.load(Ordering::Acquire);
        let packed = TARGET_PACKED.load(Ordering::Relaxed);
        current.fast_io.target_d = ma_to_amps(packed as u16 as i16);
        current.fast_io.target_q = ma_to_amps((packed >> 16) as u16 as i16);
        let deadline_us = RUN_DEADLINE_US.load(Ordering::Relaxed);
        let fresh = target_gen != 0 && now_us.wrapping_sub(deadline_us) >= 0x8000_0000;
        let faulted = MODE_ATOMIC.load(Ordering::Relaxed) == Mode::Fault.as_u8();
        let session_ok = !session_before(session, MIN_SESSION.load(Ordering::Acquire));
        current.fast_io.cmd_run = session != 0 && session_ok && fresh && !faulted;
        if !current.fast_io.cmd_run {
            current.fast_io.closed_loop = false;
            revoke_run(current);
        }
    }
    #[cfg(not(feature = "hil-open-loop"))]
    #[inline]
    fn closed_loop_target(current: &CurrentState) -> DqTarget {
        if !current.fast_io.closed_loop {
            return DqTarget {
                d_amps: 0.0,
                q_amps: 0.0,
            };
        }
        DqTarget {
            d_amps: finite_or_zero(current.fast_io.target_d),
            q_amps: finite_or_zero(current.fast_io.target_q),
        }
    }
    #[cfg(not(feature = "hil-open-loop"))]
    fn status_word(current: &CurrentState, window_ok: bool, all_valid: bool) -> StatusWord {
        let mode = if current.fast_io.closed_loop {
            Mode::Run
        } else {
            Mode::Standby
        };
        let mut word = StatusWord::ZERO.with_mode(mode);
        if let Some(reason) = current.safety.reason() {
            word = word.with_fault(fault_code_for(reason));
        }
        word.with_flag(SAMPLE_VALID_BIT, all_valid)
            .with_flag(WINDOW_OK_BIT, window_ok)
    }
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[cfg(not(feature = "hil-open-loop"))]
    #[inline(never)]
    fn run_fast_step(
        current: &mut CurrentState,
        code: [u16; 3],
        vbus_raw: u16,
        frame: Option<SinCos>,
    ) -> Duty {
        let vbus_v = (f32::from(vbus_raw) * config_hw::VBUS_MV_PER_LSB) * 0.001_f32;
        let safe_vbus = if vbus_v > 6.0 { vbus_v } else { 24.0 };
        let target = closed_loop_target(current);
        let frame = match frame {
            Some(frame) => frame,
            None => {
                let (sin, cos) = sin_cos(current.fast_io.enc_theta_e);
                SinCos { sin, cos }
            }
        };
        match current.fast.step_with_frame(
            FastInput {
                code,
                theta_e_rad: current.fast_io.enc_theta_e,
                omega_e_rad_s: current.fast_io.enc_omega_e,
                target,
                vbus_v: safe_vbus,
                inv_vbus: 1.0 / safe_vbus,
                dt_s: (ISR_PERIOD_US as f32) * 1e-6,
            },
            frame,
        ) {
            Some(out) => {
                current.fast_io.fast_i_dq = [out.i_dq.d_amps, out.i_dq.q_amps];
                Duty::Pwm {
                    a: out.duty[0],
                    b: out.duty[1],
                    c: out.duty[2],
                }
            }
            None => {
                current.fast_io.fast_i_dq = [0.0; 2];
                Duty::Coast
            }
        }
    }
    #[cfg(feature = "hil-open-loop")]
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(never)]
    fn step_open_loop(
        current: &mut CurrentState,
        code: [u16; 3],
        vbus_raw: u16,
        tim1_cnt: u16,
        freeze: &mut Option<TripReason>,
    ) -> Duty {
        if current.ol.tick >= OL_STOP_TICK {
            current.pwm.coast();
            current.bridge_enabled = false;
            return Duty::Coast;
        }
        let v_mag = if current.ol.tick >= OL_RAMP_TICKS {
            OL_V_TARGET_V
        } else {
            OL_V_TARGET_V * (current.ol.tick as f32) / (OL_RAMP_TICKS as f32)
        };
        current.ol.theta_rad = wrap_tau(current.ol.theta_rad + OL_DTHETA_RAD);
        let vbus_v = f32::from(vbus_raw) * config_hw::VBUS_MV_PER_LSB * 0.001;
        let vbus_v = if vbus_v < 1.0 { 1.0 } else { vbus_v };
        let ab = inverse_park(v_mag, 0.0, current.ol.theta_rad);
        let duty = match normalize_volts_with_inv(ab.alpha_v, ab.beta_v, 1.0 / vbus_v) {
            Some((alpha, beta)) => {
                let [a, b, c] = space_vector_pwm(alpha, beta);
                Duty::Pwm { a, b, c }
            }
            None => Duty::Coast,
        };
        current.ol.tick = current.ol.tick.wrapping_add(1);
        let in_stats_window = current.ol.tick >= OL_RAMP_TICKS && current.ol.tick < OL_STOP_TICK;
        if in_stats_window {
            track_open_loop_extremes(code);
        }
        if current.ol.tick == OL_FREEZE_TICK {
            *freeze = Some(TripReason::Glitch);
        }
        let kcl_lsb =
            (i32::from(code[0]) - 2040) + (i32::from(code[1]) - 2040) + (i32::from(code[2]) - 2040);
        if in_stats_window && kcl_lsb > 45 {
            let prev_n = OL_DIAG.spike_n.fetch_add(1, Ordering::Relaxed);
            if prev_n == 0 {
                let dir = u32::from(TIM1_REGS.cr1().read().dir() as u8);
                OL_DIAG
                    .spike_cnt
                    .store((dir << 16) | u32::from(tim1_cnt), Ordering::Relaxed);
            }
            let cur_kcl = kcl_lsb as u32;
            if cur_kcl > OL_DIAG.spike_max_kcl.load(Ordering::Relaxed) {
                OL_DIAG.spike_max_kcl.store(cur_kcl, Ordering::Relaxed);
            }
            current.trace.freeze();
        }
        duty
    }
    #[cfg(not(feature = "hil-open-loop"))]
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(never)]
    fn maybe_publish_fast(current: &mut CurrentState, now_us: u32) {
        if current.fast_io.fast_pub_ticks == 0 {
            fill_fast_view(current, now_us, current.fast_io.last_elapsed);
            FAST_SNAPSHOT.write(&current.fast_io.pending_view);
            current.fast_io.fast_pub_ticks = FAST_PUB_DIV - 1;
        } else {
            current.fast_io.fast_pub_ticks -= 1;
        }
    }
    #[cfg(not(feature = "hil-open-loop"))]
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(never)]
    fn fill_fast_view(current: &mut CurrentState, now_us: u32, cycles: u32) {
        let phase = currents(&current.fast.sense(), current.fast_io.last_code);
        let [i_d, i_q] = current.fast_io.fast_i_dq;
        let [da, db, dc] = match current.last_duty {
            Duty::Coast => [0.0; 3],
            Duty::Pwm { a, b, c } => [a.get().to_ratio(), b.get().to_ratio(), c.get().to_ratio()],
        };
        let word = status_word(
            current,
            current.fast_io.last_window_ok,
            current.fast_io.last_all_valid,
        );
        let margin_permille = if current.fast_io.last_window_ok {
            1_000
        } else {
            0
        };
        let view = &mut current.fast_io.pending_view;
        view.t_us = u64::from(now_us);
        view.i_abc_amps = [phase.a_amps, phase.b_amps, phase.c_amps];
        view.i_dq_amps = [i_d, i_q];
        view.duty_norm = [da, db, dc];
        view.theta_e_rad = current.fast_io.enc_theta_e;
        view.vbus_v = f32::from(current.fast_io.last_vbus_raw) * config_hw::VBUS_MV_PER_LSB * 0.001;
        view.isr_cycles = cycles;
        view.state = word.raw();
        view.margin_permille = margin_permille;
        view.dropped = CALIB_QUEUE.dropped() as u16;
        view.seq_hint = current.last_tick;
    }
    struct CtrlState {
        encoder: Encoder,
        enc_monitor: EncoderMonitor,
        enc_prev_theta: Option<f32>,
        enc_prev_t_us: u32,
        enc_omega_mech: f32,
        enc_theta_e_rad: f32,
        enc_omega_e_rad_s: f32,
        enc_ok_frames: u8,
        enc_reset_holdoff: u16,
        enc_armed: bool,
    }
    #[local]
    struct Local {
        current: CurrentState,
        tls_gate: TlsGainGate,
        promo_gen: u32,
        fsm: FsmRuntime,
        supervisor: Supervisor,
        boot_fault: Option<FaultCode>,
        ctrl: CtrlState,
        calib_store: CalibStore,
        can: CanState,
        _timebase: ServiceTimebase,
    }
    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        emergency_moe_off();
        service_ccm::init_ccmram();
        let csr_raw = RCC.csr().read().0;
        let reset_flags = (csr_raw >> 24) as u8;
        RCC.csr().modify(|w| w.set_rmvf(true));
        RCC.csr().modify(|w| w.set_rmvf(false));
        let reset_cause = trace::ResetCause::from_flags(reset_flags);
        let prev_bb = trace::BLACKBOX.init_or_recover(reset_cause);
        let p = embassy_stm32::init(service_clock::config());
        service_clock::enable_flash_prefetch();
        if !service_clock::verify() {
            emergency_moe_off();
            defmt::error!("clock verify failed");
            loop {
                cortex_m::asm::wfi();
            }
        }
        Mono::start(cx.core.SYST, SYS_CLK_HZ);
        let dwt = Dwt::new(cx.core.DWT, cx.core.DCB, SYS_CLK_HZ);
        let timebase = ServiceTimebase::init(p.TIM5);
        #[cfg(not(any(
            feature = "hil-enable-zero",
            feature = "hil-open-loop",
            feature = "hil-calib-rww"
        )))]
        let can_state = {
            let can = Can::new(
                CanPins {
                    rx: p.PA11,
                    tx: p.PA12,
                },
                policy::CAN_NODE_ADDR,
            );
            defmt::info!(
                "can_init node={=u8} ok={}",
                policy::CAN_NODE_ADDR,
                can.is_ok()
            );
            CanState {
                can: can.ok(),
                session_gen: 1,
                rx_active: false,
                last_rx_us: 0,
            }
        };
        #[cfg(any(
            feature = "hil-enable-zero",
            feature = "hil-open-loop",
            feature = "hil-calib-rww"
        ))]
        let can_state = CanState {
            can: None,
            session_gen: 1,
            rx_active: false,
            last_rx_us: 0,
        };
        #[cfg(any(
            feature = "hil-enable-zero",
            feature = "hil-open-loop",
            feature = "hil-calib-rww"
        ))]
        can_state_hil_probe(&can_state);
        defmt::info!(
            "clock=ok (HSE 16M / PLL 170M) rcc_csr=0x{=u32:x} reset_cause={=u8} blackbox_prev recovered={} total={} frozen={} corrupted={} fault_reason={=u32}",
            csr_raw,
            reset_cause as u8,
            prev_bb.recovered,
            prev_bb.total,
            prev_bb.frozen,
            prev_bb.corrupted,
            prev_bb.fault_reason
        );
        let mut pwm = Pwm::init(
            p.TIM1,
            PwmPins {
                hs_a: p.PA8,
                hs_b: p.PA9,
                hs_c: p.PA10,
                ls_a: p.PB13,
                ls_b: p.PB14,
                ls_c: p.PB15,
                n_sleep: p.PC7,
                n_fault: p.PC8,
            },
        );
        let Some(mut adc) = Adc::init(AdcPins {
            adc1: p.ADC1,
            adc2: p.ADC2,
            adc3: p.ADC3,
            opamp1: p.OPAMP1,
            opamp2: p.OPAMP2,
            opamp3: p.OPAMP3,
            pa3: p.PA3,
            pa7: p.PA7,
            pb0: p.PB0,
            pb11: p.PB11,
        }) else {
            emergency_moe_off();
            defmt::error!("adc init failed vrefbuf_csr=0x{=u32:x}", vrefbuf_csr());
            loop {
                cortex_m::asm::wfi();
            }
        };
        defmt::info!(
            "vrefbuf_csr=0x{=u32:x} (expect 0x19: VRS=01 VRR=1 HIZ=0 ENVR=1)",
            vrefbuf_csr()
        );
        let vbus_boot = adc.read_vbus_blocking().unwrap_or(4_095);
        LAST_VBUS_RAW.store(u32::from(vbus_boot), Ordering::Relaxed);
        let vbus_over = vbus_boot >= policy::VBUS_OVP_RAW;
        let vbus_under = vbus_boot < policy::VBUS_UVLO_RAW;
        let vbus_plausible = !vbus_over && !vbus_under;
        if vbus_over {
            OVP_TRIPPED.store(1, Ordering::Relaxed);
            defmt::error!(
                "vbus_boot fault=overvoltage raw={=u16} uvlo_raw={=u16} ovp_raw={=u16}",
                vbus_boot,
                policy::VBUS_UVLO_RAW,
                policy::VBUS_OVP_RAW
            );
        } else if vbus_under {
            defmt::error!(
                "vbus_boot fault=undervoltage raw={=u16} uvlo_raw={=u16} ovp_raw={=u16}",
                vbus_boot,
                policy::VBUS_UVLO_RAW,
                policy::VBUS_OVP_RAW
            );
        }
        let comp = bus_comp::init_ovp(policy::VBUS_OVP_RAW);
        defmt::info!(
            "comp6 en={} out={} dac4={=u16} af1_cmp6={} bke={} syscfg_lock={} bif={}",
            comp.comp6_en,
            comp.comp6_out,
            comp.dac4_code,
            comp.af1_bkcmp6e,
            comp.bdtr_bke,
            comp.syscfg_locked,
            comp.bif
        );
        let mut encoder = Encoder::new(
            EncoderPins {
                spi: p.SPI1,
                sck: p.PB3,
                miso: p.PB4,
                cs1: p.PC12,
                cs2: p.PC10,
            },
            policy::ENC_SPI_HZ,
        );
        let e1_ok = encoder.read_raw(EncoderId::E1).is_some();
        let e2_ok = encoder.read_raw(EncoderId::E2).is_some();
        defmt::info!("enc_init e1={} e2={}", e1_ok, e2_ok);
        let trace = Trace::init(
            TracePins {
                dac: p.DAC1,
                dac_out1: p.PA4,
                dac_out2: p.PA5,
                sync_loop: p.PB6,
                sync_freeze: p.PB7,
            },
            0.5_f32,
        );
        let mut sleep_sum = [0u32; 3];
        let mut sleep_count = 0u32;
        for _ in 0..32 {
            if let Ok(s) = adc.take_sample_init() {
                sleep_sum[0] += u32::from(s.raw.code[0]);
                sleep_sum[1] += u32::from(s.raw.code[1]);
                sleep_sum[2] += u32::from(s.raw.code[2]);
                sleep_count += 1;
            }
        }
        let sleep_offset_lsb: Option<[i16; 3]> = if sleep_count > 0 {
            let half = sleep_count / 2;
            Some(sleep_sum.map(|s| ((s + half) / sleep_count) as i16 - OFFSET_MID_CODE))
        } else {
            None
        };
        if let Some(sleep) = sleep_offset_lsb {
            for (slot, lsb) in SAFE_OFF_LSB.iter().zip(sleep) {
                slot.store(i32::from(lsb), Ordering::Relaxed);
            }
            SAFE_OFF_VALID.store(1, Ordering::Release);
            defmt::info!(
                "sleep_offset n={=u32} a={=i16} b={=i16} c={=i16}",
                sleep_count,
                sleep[0],
                sleep[1],
                sleep[2]
            );
        }
        let wake_ok = pwm.wake().is_ok();
        let mut sum = [0u32; 3];
        let mut count = 0u32;
        if wake_ok {
            for _ in 0..32 {
                if let Ok(s) = adc.take_sample_init() {
                    sum[0] += u32::from(s.raw.code[0]);
                    sum[1] += u32::from(s.raw.code[1]);
                    sum[2] += u32::from(s.raw.code[2]);
                    count += 1;
                }
            }
        }
        let boot_offset = if count > 0 {
            let inv = 1.0 / (count as f32);
            sum.map(|s| (s as f32) * inv)
        } else {
            [config_hw::ADC_MIDSCALE_CODE; 3]
        };
        defmt::info!(
            "adc0 n={=u32} a={} b={} c={} vbus={=u16} wake={}",
            count,
            boot_offset[0],
            boot_offset[1],
            boot_offset[2],
            vbus_boot,
            wake_ok
        );
        let mut bridge_enabled = false;
        if cfg!(any(feature = "hil-enable-zero", feature = "hil-open-loop"))
            && wake_ok
            && vbus_plausible
            && !comp.bif
            && pwm.enable().is_ok()
        {
            bridge_enabled = true;
        }
        let ps = pwm.state();
        defmt::info!(
            "pwm=ok arr={=u16} dtg={=u8} moe={} aoe={} bke={} off={} nfault={} n_sleep={}",
            ps.arr,
            ps.dtg,
            ps.moe,
            ps.aoe,
            ps.bke,
            ps.outputs_off,
            ps.nfault,
            ps.n_sleep
        );
        let mut zero_offset = boot_offset;
        let mut calib_fault: Option<OffsetFault> = None;
        if bridge_enabled {
            #[cfg(feature = "hil-open-loop")]
            cortex_m::asm::delay(8_500_000);
            let bench_no_magnet = cfg!(any(feature = "hil-enable-zero", feature = "hil-open-loop"));
            let mut win = OffsetWindow::new();
            let mut settler = DualWindowSettler::new();
            let mut settled_med: Option<[i16; 3]> = None;
            let mut acc = [0u64; 3];
            let mut acc_n = 0u32;
            let mut final_mean: Option<[f32; 3]> = None;
            let mut acc_start_us = 0u32;
            let t0 = service_timebase::now_us();
            let mut accepted_n = 0u32;
            let mut enc_start = encoder_angle(encoder.read_raw(EncoderId::E1));
            let mut iterations = 0u32;
            while final_mean.is_none() && calib_fault.is_none() {
                iterations = iterations.wrapping_add(1);
                if iterations > 100_000
                    || service_timebase::now_us().wrapping_sub(t0) > CALIB_TIMEOUT_US
                {
                    calib_fault = Some(OffsetFault::NotSettled);
                    break;
                }
                if let Ok(s) = adc.take_sample_init() {
                    let input = OffsetInput {
                        code: s.raw.code,
                        adc_ok: s.valid_mask == VALID_MASK_ALL,
                        window_ok: s.window_ok,
                        nfault_high: !pwm.nfault_low(),
                        n_sleep_high: pwm.state().n_sleep,
                        vbus_ok: s.vbus_raw >= policy::VBUS_UVLO_RAW
                            && s.vbus_raw < policy::VBUS_OVP_RAW,
                        encoder_still: true,
                    };
                    if settled_med.is_none() {
                        win.push(input);
                    } else if input.gates_ok() {
                        acc[0] += u64::from(input.code[0]);
                        acc[1] += u64::from(input.code[1]);
                        acc[2] += u64::from(input.code[2]);
                        acc_n += 1;
                    }
                }
                if settled_med.is_none() && win.is_full() {
                    let enc_end = encoder_angle(encoder.read_raw(EncoderId::E1));
                    let still = bench_no_magnet
                        || match (enc_start, enc_end) {
                            (Some(a), Some(b)) => angle_delta(a, b) <= CALIB_STILL_COUNTS,
                            _ => false,
                        };
                    enc_start = enc_end;
                    if !still {
                        calib_fault = Some(OffsetFault::BadWindow);
                        break;
                    }
                    match win.finish() {
                        Ok(med) => {
                            if let Some(settled) = settler.step(med) {
                                settled_med = Some(settled);
                                accepted_n = win.samples() as u32;
                                acc_start_us = service_timebase::now_us();
                                acc = [0u64; 3];
                                acc_n = 0;
                            }
                        }
                        Err(f) => {
                            settler.reset();
                            calib_fault = Some(f);
                        }
                    }
                    win = OffsetWindow::new();
                }
                if settled_med.is_some() && acc_n >= CALIB_FINAL_SAMPLES {
                    let enc_end = encoder_angle(encoder.read_raw(EncoderId::E1));
                    let elapsed_us = service_timebase::now_us().wrapping_sub(acc_start_us);
                    let limit = ((u64::from(elapsed_us) * u64::from(CALIB_STILL_COUNTS_PER_SEC))
                        / 1_000_000) as u16
                        + 2;
                    let still = bench_no_magnet
                        || match (enc_start, enc_end) {
                            (Some(a), Some(b)) => angle_delta(a, b) <= limit,
                            _ => false,
                        };
                    if !still {
                        calib_fault = Some(OffsetFault::BadWindow);
                        break;
                    }
                    let inv = 1.0 / (acc_n as f32);
                    final_mean = Some(acc.map(|a| (a as f32) * inv - f32::from(OFFSET_MID_CODE)));
                }
            }
            if calib_fault.is_none() {
                let abs_code = |v: f32| f32::from(OFFSET_MID_CODE) + v;
                if let Some(mean) = final_mean {
                    zero_offset = mean.map(abs_code);
                } else if let Some(med) = settled_med {
                    zero_offset = med.map(|m| abs_code(f32::from(m)));
                }
            }
            defmt::info!(
                "zero_cal n={=u32} a={} b={} c={} fault={=u8}",
                if final_mean.is_some() {
                    acc_n
                } else {
                    accepted_n
                },
                zero_offset[0],
                zero_offset[1],
                zero_offset[2],
                calib_fault.map_or(0u8, |f| f as u8)
            );
            if calib_fault.is_some() {
                pwm.coast();
                bridge_enabled = false;
            }
        }
        let (boot_selection, slot_a_fault, slot_b_fault) = match service_calib::read_pair() {
            Ok((slot_a, slot_b)) => {
                let uid = service_calib::uid96();
                (
                    select_valid_boot_record(&slot_a, &slot_b, &uid),
                    validate_boot_slot(&slot_a, &uid).err(),
                    validate_boot_slot(&slot_b, &uid).err(),
                )
            }
            Err(_) => (None, None, None),
        };
        let mut boot_calib: Option<ActiveCalibration> = None;
        let mut boot_calib_rejected = false;
        let (mut boot_slot, mut boot_seq) = (0u8, 0u32);
        if let Some(selected) = boot_selection {
            let record = selected.record;
            let record_offset = record.offset_enable_code();
            let consistent = record_offset
                .iter()
                .zip(zero_offset.iter())
                .all(|(saved, measured)| (*saved - *measured).abs() <= policy::ZERO_OFFSET_TOL_LSB);
            if consistent {
                zero_offset = record_offset;
                boot_calib = Some(ActiveCalibration::new(
                    1,
                    gains_from_q14(record.gain_q14),
                    record_offset,
                ));
                boot_slot = selected.slot.as_u8();
                boot_seq = record.seq;
            } else {
                boot_calib_rejected = true;
                defmt::warn!(
                    "boot_calib conflict slot={=u8} seq={=u32} saved={},{},{} measured={},{},{}",
                    selected.slot.as_u8(),
                    record.seq,
                    record_offset[0],
                    record_offset[1],
                    record_offset[2],
                    zero_offset[0],
                    zero_offset[1],
                    zero_offset[2]
                );
                pwm.coast();
                bridge_enabled = false;
            }
        }
        let boot_bank_synced = match boot_calib {
            Some(cal) => match SAFETY_INTERLOCK.authorize_promotion(&cal) {
                Some(permit) => CALIB_BANK.publish(cal, permit),
                None => false,
            },
            None => false,
        };
        defmt::info!(
            "boot_calib loaded={} slot={=u8} seq={=u32} bank_sync={} a_fault={=u8} b_fault={=u8} off={},{},{}",
            boot_calib.is_some(),
            boot_slot,
            boot_seq,
            boot_bank_synced,
            slot_a_fault.map_or(0, |fault| fault.as_u8()),
            slot_b_fault.map_or(0, |fault| fault.as_u8()),
            zero_offset[0],
            zero_offset[1],
            zero_offset[2]
        );
        let mut sense = SenseParams::nominal();
        sense.offset_code = zero_offset;
        store_active_offset(zero_offset);
        let Some(mut fast) = FastLoop::new(sense, WK4310H, policy::CURRENT_BW_RAD_S) else {
            emergency_moe_off();
            defmt::error!("fast loop init failed");
            loop {
                cortex_m::asm::wfi();
            }
        };
        if let Some(cal) = boot_calib {
            fast.set_calibration(&cal);
        }
        let mut safety = SafetySupervisor::with_boot_offset(zero_offset);
        if vbus_over {
            latch_trip(&mut safety, TripReason::OverVoltage);
        } else if vbus_under {
            latch_trip(&mut safety, TripReason::UnderVoltage);
        }
        if comp.bif {
            latch_trip(&mut safety, TripReason::Comp6Break);
        }
        if let Some(fault) = calib_fault {
            CALIB_FAULT.store(u32::from(fault as u8), Ordering::Relaxed);
            latch_trip(&mut safety, TripReason::CalInvalid);
        }
        if boot_calib_rejected {
            if calib_fault.is_none() {
                CALIB_FAULT.store(
                    u32::from(OffsetFault::StateMismatch as u8),
                    Ordering::Relaxed,
                );
            }
            latch_trip(&mut safety, TripReason::CalInvalid);
        }
        let boot_beat = service_timebase::now_us();
        CURRENT_BEAT_US.store(boot_beat, Ordering::Release);
        #[cfg(not(any(
            feature = "hil-enable-zero",
            feature = "hil-open-loop",
            feature = "hil-calib-rww"
        )))]
        CAN_BEAT_US.store(boot_beat, Ordering::Release);
        let _ = calib::spawn();
        let _ = ctrl::spawn();
        let _ = monitor::spawn();
        #[cfg(not(any(
            feature = "hil-enable-zero",
            feature = "hil-open-loop",
            feature = "hil-calib-rww"
        )))]
        let _ = can::spawn();
        defmt::info!("current=go (20 kHz TIM1_UP, Wave 2 S->F->validate_duty->CCR)");
        let boot_fault = if calib_fault.is_some() || boot_calib_rejected {
            Some(FaultCode::CalibLatched)
        } else if vbus_over || comp.bif {
            Some(FaultCode::OverVoltage)
        } else if vbus_under {
            Some(FaultCode::UnderVoltage)
        } else if !wake_ok {
            Some(FaultCode::NfaultPin)
        } else {
            None
        };
        pwm.enable_update_irq();
        (
            Shared {},
            Local {
                current: CurrentState {
                    adc,
                    pwm,
                    dwt,
                    trace,
                    safety,
                    fast,
                    active_gen: u32::from(boot_calib.is_some()),
                    max_cycles: 0,
                    bridge_enabled,
                    driver_awake: wake_ok,
                    last_tick: 0,
                    last_duty: Duty::Coast,
                    window_mask: WindowMask { valid: [false; 3] },
                    cal_snapshot: ActiveCalibration::default(),
                    #[cfg(not(feature = "hil-open-loop"))]
                    fast_io: FastState {
                        last_code: [0; 3],
                        last_vbus_raw: 0,
                        last_window_ok: false,
                        last_all_valid: false,
                        #[cfg(not(any(
                            feature = "hil-enable-zero",
                            feature = "hil-open-loop",
                            feature = "hil-calib-rww"
                        )))]
                        enc_frame: ENC_FRAME_ZERO,
                        #[cfg(not(any(
                            feature = "hil-enable-zero",
                            feature = "hil-open-loop",
                            feature = "hil-calib-rww"
                        )))]
                        enc_have: false,
                        enc_theta_e: 0.0,
                        enc_omega_e: 0.0,
                        fast_pub_ticks: 0,
                        last_elapsed: 0,
                        fast_i_dq: [0.0; 2],
                        pending_view: FAST_VIEW_ZERO,
                        target_d: 0.0,
                        target_q: 0.0,
                        #[cfg(not(any(
                            feature = "hil-enable-zero",
                            feature = "hil-open-loop",
                            feature = "hil-calib-rww"
                        )))]
                        cmd_run: false,
                        closed_loop: false,
                    },
                    #[cfg(feature = "hil-open-loop")]
                    ol: OpenLoopState {
                        tick: 0,
                        theta_rad: 0.0,
                    },
                },
                tls_gate: TlsGainGate::new_with_offset(zero_offset),
                promo_gen: u32::from(boot_calib.is_some()),
                fsm: FsmRuntime::new(false),
                supervisor: Supervisor::new(boot_beat),
                boot_fault,
                ctrl: CtrlState {
                    encoder,
                    enc_monitor: EncoderMonitor::new(EncoderParams::default()),
                    enc_prev_theta: None,
                    enc_prev_t_us: 0,
                    enc_omega_mech: 0.0,
                    enc_theta_e_rad: 0.0,
                    enc_omega_e_rad_s: 0.0,
                    enc_ok_frames: 0,
                    enc_reset_holdoff: 0,
                    enc_armed: false,
                },
                calib_store: CalibStore::new(boot_selection),
                can: can_state,
                _timebase: timebase,
            },
        )
    }
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[task(binds = TIM1_UP_TIM16, priority = 8, local = [current])]
    fn current(cx: current::Context) {
        TIM1_REGS.sr().write(|w| w.0 = !1);
        let current = cx.local.current;
        let start = current.dwt.now_cycles();
        let now_us = service_timebase::now_us();
        CURRENT_BEAT_US.store(now_us, Ordering::Relaxed);
        current.trace.sync_loop_high();
        ISR_COUNT.fetch_add(1, Ordering::Relaxed);
        if current.pwm.break_tripped() {
            OVP_TRIPPED.store(1, Ordering::Relaxed);
            coast_and_trip(current, TripReason::Comp6Break);
        } else if current.driver_awake && current.pwm.nfault_low() {
            coast_and_trip(current, TripReason::NfaultPin);
        }
        if SUPERVISOR_FAULT.load(Ordering::Relaxed) != 0 {
            coast_and_trip(current, TripReason::Watchdog);
        }
        #[cfg(not(any(
            feature = "hil-enable-zero",
            feature = "hil-open-loop",
            feature = "hil-calib-rww"
        )))]
        if current.safety.state() == SafetyState::Armed {
            update_command(current, now_us);
            update_encoder_view(current, now_us);
        }
        #[cfg(not(feature = "hil-open-loop"))]
        let fast_frame = if current.safety.state() == SafetyState::Armed {
            let (sin, cos) = sin_cos(current.fast_io.enc_theta_e);
            Some(SinCos { sin, cos })
        } else {
            None
        };
        current.window_mask = calibration_window_mask(current.last_duty);
        current.last_duty = Duty::Coast;
        match current.adc.take_sample() {
            Err(_) => {
                ADC_ERRORS.fetch_add(1, Ordering::Relaxed);
                coast_and_trip(current, TripReason::AdcTimeout);
                #[cfg(not(any(
                    feature = "hil-enable-zero",
                    feature = "hil-open-loop",
                    feature = "hil-calib-rww"
                )))]
                reset_health(now_us);
                let tick = current.last_tick.wrapping_add(1);
                current.last_tick = tick;
                trace::BLACKBOX.push(
                    RawTraceFrame {
                        tick,
                        code: [0; 3],
                        flags: FLAG_TRIPPED,
                    },
                    Some(TripReason::AdcTimeout),
                );
            }
            Ok(sample) => {
                current.last_tick = sample.raw.tick;
                LAST_VBUS_RAW.store(u32::from(sample.vbus_raw), Ordering::Relaxed);
                LAST_TIM1_CNT.store(u32::from(sample.tim1_cnt), Ordering::Relaxed);
                if policy::VBUS_OVP_ENABLED && sample.vbus_raw >= policy::VBUS_OVP_RAW {
                    OVP_TRIPPED.store(1, Ordering::Relaxed);
                    coast_and_trip(current, TripReason::OverVoltage);
                }
                let all_valid = sample.valid_mask == VALID_MASK_ALL;
                #[cfg(not(feature = "hil-open-loop"))]
                {
                    current.fast_io.last_code = sample.raw.code;
                    current.fast_io.last_vbus_raw = sample.vbus_raw;
                    current.fast_io.last_window_ok = sample.window_ok;
                    current.fast_io.last_all_valid = all_valid;
                }
                if current.bridge_enabled && sample.window_ok && all_valid {
                    ZERO_SUM[0].fetch_add(u32::from(sample.raw.code[0]), Ordering::Relaxed);
                    ZERO_SUM[1].fetch_add(u32::from(sample.raw.code[1]), Ordering::Relaxed);
                    ZERO_SUM[2].fetch_add(u32::from(sample.raw.code[2]), Ordering::Relaxed);
                    ZERO_N.fetch_add(1, Ordering::Relaxed);
                }
                let was_armed = current.safety.state() == SafetyState::Armed;
                let verdict = current.safety.evaluate_raw(RawSafetyInput {
                    code: sample.raw.code,
                    window_ok: !current.bridge_enabled || sample.window_ok,
                    adc_ok: all_valid,
                    tick: sample.raw.tick,
                });
                let mut tripped = verdict.is_tripped();
                #[cfg(feature = "hil-open-loop")]
                let mut ol_freeze: Option<TripReason> = None;
                if tripped {
                    latch_off(current);
                    current.trace.freeze();
                    if was_armed {
                        SAFETY_TRIPS.fetch_add(1, Ordering::Relaxed);
                    }
                } else {
                    sync_calibration(current);
                    let duty = if current.bridge_enabled {
                        if cfg!(feature = "hil-enable-zero") {
                            Duty::zero_modulation()
                        } else {
                            #[cfg(feature = "hil-open-loop")]
                            {
                                step_open_loop(
                                    current,
                                    sample.raw.code,
                                    sample.vbus_raw,
                                    sample.tim1_cnt,
                                    &mut ol_freeze,
                                )
                            }
                            #[cfg(not(feature = "hil-open-loop"))]
                            {
                                run_fast_step(current, sample.raw.code, sample.vbus_raw, fast_frame)
                            }
                        }
                    } else {
                        Duty::Coast
                    };
                    tripped = apply_duty(current, duty);
                }
                #[cfg(not(any(
                    feature = "hil-enable-zero",
                    feature = "hil-open-loop",
                    feature = "hil-calib-rww"
                )))]
                if current.safety.state() != SafetyState::Armed
                    || MODE_ATOMIC.load(Ordering::Relaxed) == Mode::Fault.as_u8()
                {
                    let window_ok = !current.bridge_enabled || sample.window_ok;
                    service_recovery(
                        current,
                        sample.raw.code,
                        sample.vbus_raw,
                        all_valid,
                        window_ok,
                        sample.raw.tick,
                        now_us,
                    );
                }
                let mut glitch = false;
                if !tripped && cfg!(feature = "hil-enable-zero") {
                    const GLITCH_LO: u16 = 1_908;
                    const GLITCH_HI: u16 = 2_188;
                    if sample
                        .raw
                        .code
                        .iter()
                        .any(|c| *c < GLITCH_LO || *c > GLITCH_HI)
                    {
                        glitch = true;
                        GLITCH_COUNT.fetch_add(1, Ordering::Relaxed);
                        current.trace.freeze();
                    }
                }
                let [wa, wb, wc] = current.window_mask.valid;
                let status = u8::from(wa)
                    | (u8::from(wb) << 1)
                    | (u8::from(wc) << 2)
                    | (u8::from(sample.window_ok) << 3)
                    | (u8::from(all_valid) << 4);
                let freeze_reason = if tripped {
                    current.safety.reason()
                } else if glitch {
                    Some(TripReason::Glitch)
                } else {
                    #[cfg(feature = "hil-open-loop")]
                    {
                        ol_freeze
                    }
                    #[cfg(not(feature = "hil-open-loop"))]
                    {
                        None
                    }
                };
                push_trace_and_queue(sample.raw.tick, sample.raw.code, status, freeze_reason);
            }
        }
        #[cfg(not(feature = "hil-open-loop"))]
        maybe_publish_fast(current, now_us);
        current.trace.sync_loop_low();
        let elapsed = current.dwt.now_cycles().wrapping_sub(start);
        #[cfg(not(feature = "hil-open-loop"))]
        {
            current.fast_io.last_elapsed = elapsed;
        }
        ISR_CYCLES_LAST.store(elapsed, Ordering::Relaxed);
        if elapsed > current.max_cycles {
            current.max_cycles = elapsed;
            ISR_CYCLES_MAX.store(elapsed, Ordering::Relaxed);
        }
        if elapsed > ISR_BUDGET_CYCLES {
            ISR_OVERRUNS.fetch_add(1, Ordering::Relaxed);
        }
    }
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(never)]
    fn sync_calibration(current: &mut CurrentState) {
        if CALIB_BANK.snapshot_if_newer_into(current.active_gen, &mut current.cal_snapshot) {
            current.active_gen = current.cal_snapshot.generation;
            current.fast.set_calibration(&current.cal_snapshot);
            store_active_offset(current.cal_snapshot.offset_lsb);
        }
    }
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(never)]
    fn apply_duty(current: &mut CurrentState, duty: Duty) -> bool {
        let was_armed = current.safety.state() == SafetyState::Armed;
        if current.safety.validate_duty(duty).is_ok() {
            if current.bridge_enabled {
                current.pwm.set_duty(duty);
                current.last_duty = duty;
            }
            false
        } else {
            latch_off(current);
            if was_armed {
                SAFETY_TRIPS.fetch_add(1, Ordering::Relaxed);
            }
            true
        }
    }
    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    fn drop_run_authority() {
        RUN_SESSION.store(0, Ordering::Release);
    }
    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    const fn session_before(session: u32, min_session: u32) -> bool {
        (session.wrapping_sub(min_session) as i32) < 0
    }
    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    fn enforce_run_session(fsm: &mut FsmRuntime) {
        if fsm.mode() != Mode::Run {
            if RUN_SESSION.load(Ordering::Acquire) != 0 {
                drop_run_authority();
            }
            return;
        }
        let session = RUN_SESSION.load(Ordering::Acquire);
        if session == 0 || session_before(session, MIN_SESSION.load(Ordering::Acquire)) {
            let _ = fsm.apply(SysEvent::Cmd(Cmd::SetMode(Mode::Standby)));
            RUN_SESSION.store(0, Ordering::Release);
            drop_run_authority();
        }
    }
    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    fn cancel_rearm() {
        REARM_REQ.store(0, Ordering::Release);
        PENDING_REARM.store(0, Ordering::Relaxed);
    }

    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    fn note_fsm_fault(fsm: &FsmRuntime) {
        let in_fault = fsm.fault_code().is_some();
        let was_fault = FSM_IN_FAULT.swap(u32::from(in_fault), Ordering::AcqRel) != 0;
        FAULT_CODE_ATOMIC.store(
            fsm.fault_code().unwrap_or(FaultCode::None).as_u8(),
            Ordering::Relaxed,
        );
        if in_fault && !was_fault {
            FAULT_GEN.fetch_add(1, Ordering::Relaxed);
            drop_run_authority();
            CAN_SESSION_RESET.store(1, Ordering::Release);
            MIN_SESSION.store(
                SESSION_EPOCH.load(Ordering::Acquire).wrapping_add(1),
                Ordering::Relaxed,
            );
            PENDING_REARM.store(0, Ordering::Relaxed);
            REARM_REQ.store(0, Ordering::Relaxed);
            RAW_HEALTH_OK.store(0, Ordering::Relaxed);
        }
    }

    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    fn encoder_clear_ok(now_us: u32) -> bool {
        match ENC_SNAPSHOT.read_once() {
            Some(frame) => {
                frame.health_flags & ENC_FLAG_OK != 0
                    && frame.health_flags & (ENC_FLAG_REJECTED | ENC_FLAG_LATCHED) == 0
                    && now_us.wrapping_sub(frame.t_us) <= ENC_EXTRAP_MAX_US
            }
            None => false,
        }
    }

    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    fn publish_target(target: DqTarget, rx_us: u32, ttl_ms: u16) {
        let ttl_us = if ttl_ms == TTL_MS_NONE {
            0x3FFF_FFFF
        } else {
            u32::from(ttl_ms) * 1_000
        };
        let d_ma = amps_to_ma(target.d_amps) as u16;
        let q_ma = amps_to_ma(target.q_amps) as u16;
        TARGET_PACKED.store(u32::from(d_ma) | (u32::from(q_ma) << 16), Ordering::Relaxed);
        RUN_DEADLINE_US.store(rx_us.wrapping_add(ttl_us), Ordering::Relaxed);
        RUN_TARGET_GEN.fetch_add(1, Ordering::Release);
    }

    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    fn request_clear(fsm: &FsmRuntime, now_us: u32, session_gen: u32) {
        let Some(code) = fsm.fault_code() else {
            return;
        };
        if PENDING_REARM.load(Ordering::Relaxed) != 0 {
            return;
        }
        let raw_ok = RAW_HEALTH_OK.load(Ordering::Relaxed) != 0;
        let since_us = FAULT_FREE_SINCE_US.load(Ordering::Relaxed);
        let fault_free_us = if raw_ok {
            now_us.wrapping_sub(since_us)
        } else {
            0
        };
        let bridge_off = BRIDGE_ON.load(Ordering::Relaxed) == 0;
        if !clear_fault_gate(code, fault_free_us, raw_ok, bridge_off) || !encoder_clear_ok(now_us) {
            return;
        }
        let request = FAULT_GEN.load(Ordering::Acquire);
        if request == 0 {
            return;
        }
        REARM_SESSION.store(session_gen, Ordering::Release);
        PENDING_REARM.store(request, Ordering::Relaxed);
        PENDING_SINCE_US.store(now_us, Ordering::Relaxed);
        REARM_REQ.store(request, Ordering::Release);
    }

    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    fn complete_rearm(fsm: &mut FsmRuntime, supervisor: &mut Supervisor, now_us: u32) {
        let pending = PENDING_REARM.load(Ordering::Relaxed);
        if pending == 0 {
            return;
        }
        if REARM_ACK.load(Ordering::Acquire) == pending
            && FAULT_GEN.load(Ordering::Acquire) == pending
            && !SAFETY_INTERLOCK.is_latched()
        {
            if fsm
                .apply(SysEvent::ClearFault {
                    fault_free_us: policy::FAULT_CLEAR_HOLD_US,
                })
                .is_ok()
            {
                supervisor.clear(now_us);
                SUPERVISOR_FAULT.store(0, Ordering::Relaxed);
                CAN_SESSION_RESET.store(1, Ordering::Release);
                MIN_SESSION.store(
                    SESSION_EPOCH.load(Ordering::Acquire).wrapping_add(1),
                    Ordering::Relaxed,
                );
                RAW_HEALTH_OK.store(0, Ordering::Relaxed);
                REARM_REQ.store(0, Ordering::Relaxed);
                PENDING_REARM.store(0, Ordering::Relaxed);
                note_fsm_fault(fsm);
            }
        } else if now_us.wrapping_sub(PENDING_SINCE_US.load(Ordering::Relaxed)) > 250_000 {
            PENDING_REARM.store(0, Ordering::Relaxed);
            REARM_REQ.store(0, Ordering::Relaxed);
        }
    }

    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    fn process_cmd_queue(fsm: &mut FsmRuntime, supervisor: &mut Supervisor, now_us: u32) {
        let dropped = CMD_QUEUE.dropped();
        if dropped != CALIB_LAST_DROPPED.load(Ordering::Relaxed) {
            CALIB_LAST_DROPPED.store(dropped, Ordering::Relaxed);
            if fsm.mode() == Mode::Run {
                let _ = fsm.apply(SysEvent::Cmd(Cmd::SetMode(Mode::Standby)));
            }
            drop_run_authority();
            CAN_SESSION_RESET.store(1, Ordering::Release);
            MIN_SESSION.store(
                SESSION_EPOCH.load(Ordering::Acquire).wrapping_add(1),
                Ordering::Relaxed,
            );
        }
        enforce_run_session(fsm);
        while let Some(queued) = CMD_QUEUE.pop() {
            enforce_run_session(fsm);
            let Ok(decoded) = decode_command(
                &queued.raw,
                CLASSIC_CAN_MAX_BYTES as u8,
                queued.rx_us,
                queued.session_gen,
            ) else {
                continue;
            };
            if decoded.ttl_ms != TTL_MS_NONE
                && now_us.wrapping_sub(decoded.rx_us) > u32::from(decoded.ttl_ms) * 1_000
            {
                continue;
            }
            if (decoded
                .session_gen
                .wrapping_sub(MIN_SESSION.load(Ordering::Acquire)) as i32)
                < 0
            {
                continue;
            }
            match decoded.cmd {
                Cmd::ClearFault => {
                    request_clear(fsm, now_us, decoded.session_gen);
                    if (decoded
                        .session_gen
                        .wrapping_sub(MIN_SESSION.load(Ordering::Acquire))
                        as i32)
                        < 0
                    {
                        drop_run_authority();
                        cancel_rearm();
                    }
                }
                other => {
                    let outcome = fsm.apply(SysEvent::Cmd(other));
                    match outcome {
                        Ok(LoopAction::Current) => match other {
                            Cmd::SetMode(Mode::Run) => {
                                let previous = RUN_SESSION.load(Ordering::Acquire);
                                if previous != decoded.session_gen {
                                    RUN_TARGET_GEN.store(0, Ordering::Release);
                                }
                                RUN_SESSION.store(decoded.session_gen, Ordering::Release);
                            }
                            Cmd::SetTarget(target) => {
                                publish_target(target, decoded.rx_us, decoded.ttl_ms);
                            }
                            _ => drop_run_authority(),
                        },
                        Ok(_) => drop_run_authority(),
                        Err(_) => {}
                    }
                    if (decoded
                        .session_gen
                        .wrapping_sub(MIN_SESSION.load(Ordering::Acquire))
                        as i32)
                        < 0
                    {
                        drop_run_authority();
                        cancel_rearm();
                        if fsm.mode() == Mode::Run {
                            let _ = fsm.apply(SysEvent::Cmd(Cmd::SetMode(Mode::Standby)));
                        }
                    } else if outcome.is_ok() {
                        supervisor.can_frame(decoded.rx_us);
                    }
                }
            }
        }
    }

    #[task(priority = 2, local = [tls_gate, promo_gen, fsm, supervisor, boot_fault])]
    async fn calib(cx: calib::Context) {
        let gate = cx.local.tls_gate;
        let generation = cx.local.promo_gen;
        let fsm = cx.local.fsm;
        let supervisor = cx.local.supervisor;
        let boot_fault = *cx.local.boot_fault;
        let _ = match boot_fault {
            Some(code) => fsm.apply(SysEvent::SelfTestFailed(code)),
            None => fsm.apply(SysEvent::SelfTestPassed),
        };
        let mut next = Mono::now();
        loop {
            let current_beat = CURRENT_BEAT_US.load(Ordering::Acquire);
            #[cfg(not(any(
                feature = "hil-enable-zero",
                feature = "hil-open-loop",
                feature = "hil-calib-rww"
            )))]
            let can_beat = CAN_BEAT_US.load(Ordering::Acquire);
            let now = service_timebase::now_us();
            supervisor.beat(TaskId::Current, current_beat);
            #[cfg(not(any(
                feature = "hil-enable-zero",
                feature = "hil-open-loop",
                feature = "hil-calib-rww"
            )))]
            supervisor.beat(TaskId::Can, can_beat);
            #[cfg(any(
                feature = "hil-enable-zero",
                feature = "hil-open-loop",
                feature = "hil-calib-rww"
            ))]
            supervisor.beat(TaskId::Can, now);
            let require_comm = fsm.mode() == Mode::Run;
            match supervisor.poll(now, require_comm) {
                SupervisorEvent::TaskStalled(TaskId::Current) => {
                    emergency_moe_off();
                    SUPERVISOR_FAULT.store(1, Ordering::Relaxed);
                    let _ = fsm.apply(SysEvent::HwFault(FaultCode::AdcTimeout));
                }
                SupervisorEvent::TaskStalled(TaskId::Can) => {
                    let _ = fsm.apply(SysEvent::HwFault(FaultCode::CommTimeout));
                }
                SupervisorEvent::CommTimeout => {
                    let _ = fsm.apply(SysEvent::HwFault(FaultCode::CommTimeout));
                }
                SupervisorEvent::Healthy | SupervisorEvent::Latched(_) => {}
            }
            #[cfg(not(any(
                feature = "hil-enable-zero",
                feature = "hil-open-loop",
                feature = "hil-calib-rww"
            )))]
            {
                if SAFETY_INTERLOCK.is_latched() && fsm.fault_code().is_none() {
                    let reason =
                        TripReason::from_u8(SAFETY_REASON_ATOMIC.load(Ordering::Relaxed) as u8);
                    let code = reason.map_or(FaultCode::HardFault, fault_code_for);
                    let _ = fsm.apply(SysEvent::HwFault(code));
                }
                fsm.set_record_valid(CALIB_BANK.snapshot().is_some());
                note_fsm_fault(fsm);
                process_cmd_queue(fsm, supervisor, now);
                complete_rearm(fsm, supervisor, now);
                note_fsm_fault(fsm);
            }
            let mode = if SAFETY_INTERLOCK.is_latched() {
                Mode::Fault
            } else {
                fsm.mode()
            };
            MODE_ATOMIC.store(mode.as_u8(), Ordering::Release);
            trace::BLACKBOX.seal_if_pending();
            while let Some(input) = CALIB_QUEUE.pop() {
                let status = gate.step(input);
                CALIB_STEPS.fetch_add(1, Ordering::Relaxed);
                #[cfg(feature = "hil-open-loop")]
                {
                    let idx = status as usize;
                    OL_DIAG.tls_status.store(idx as u32, Ordering::Relaxed);
                    if let Some(slot) = OL_DIAG.status_hist.get(idx) {
                        slot.fetch_add(1, Ordering::Relaxed);
                    }
                    if let Some(est) = gate.last_estimate() {
                        store_gain_ppm(est);
                    }
                }
                if status == TlsGateStatus::Ready {
                    if let Some(candidate) = gate.candidate() {
                        let next_gen = generation.wrapping_add(1);
                        let active = candidate.into_active(next_gen);
                        let published = cortex_m::interrupt::free(|_| {
                            if let Some(permit) = SAFETY_INTERLOCK.authorize_promotion(&active) {
                                CALIB_BANK.publish(active, permit)
                            } else {
                                false
                            }
                        });
                        if published {
                            *generation = next_gen;
                            PROMOTIONS.fetch_add(1, Ordering::Relaxed);
                            #[cfg(feature = "hil-open-loop")]
                            store_gain_ppm(active.gain);
                        }
                    }
                }
            }
            next += 1.millis();
            Mono::delay_until(next).await;
        }
    }
    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    fn can_send(can: &mut Can, std_id: u16, data: [u8; CLASSIC_CAN_MAX_BYTES]) {
        let frame = ClassicFrame {
            std_id,
            len: CLASSIC_CAN_MAX_BYTES as u8,
            data,
        };
        if let Err(TxError::Busy) = can.try_send(&frame) {
            CAN_TX_BUSY.fetch_add(1, Ordering::Relaxed);
        }
    }

    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    fn bump_session(session_gen: &mut u32, rx_active: &mut bool) {
        *session_gen = session_gen.wrapping_add(1).max(1);
        *rx_active = false;
        SESSION_EPOCH.store(*session_gen, Ordering::Release);
        MIN_SESSION.store(*session_gen, Ordering::Release);
    }

    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    #[task(priority = 5, local = [can])]
    async fn can(cx: can::Context) {
        let state = cx.local.can;
        let mut next = Mono::now();
        loop {
            next += 1.millis();
            Mono::delay_until(next).await;
            let now = service_timebase::now_us();
            CAN_BEAT_US.store(now, Ordering::Release);
            let CanState {
                can,
                session_gen,
                rx_active,
                last_rx_us,
            } = state;
            if CAN_SESSION_RESET.swap(0, Ordering::AcqRel) != 0 {
                bump_session(session_gen, rx_active);
            }
            let Some(can) = can.as_mut() else {
                CAN_STATE.store(2, Ordering::Relaxed);
                continue;
            };
            match can.poll_bus_off_recover() {
                Recovery::NotBusOff => CAN_STATE.store(1, Ordering::Relaxed),
                Recovery::Initiated | Recovery::Waiting => {
                    if *rx_active {
                        bump_session(session_gen, rx_active);
                    }
                    CAN_STATE.store(3, Ordering::Relaxed);
                    continue;
                }
            }
            for _ in 0..3 {
                match can.try_recv() {
                    Ok(frame) => {
                        if decode_command(&frame.data, frame.len, now, *session_gen).is_err() {
                            CAN_RX_REJECTED.fetch_add(1, Ordering::Relaxed);
                            continue;
                        }
                        let gap = now.wrapping_sub(*last_rx_us);
                        if !*rx_active || gap > u32::from(CAN_TIMEOUT_MS) * 1_000 {
                            bump_session(session_gen, rx_active);
                            *rx_active = true;
                        }
                        *last_rx_us = now;
                        CAN_RX_LAST_US.store(now, Ordering::Relaxed);
                        CMD_QUEUE.push(QueuedCmd {
                            raw: frame.data,
                            rx_us: now,
                            session_gen: *session_gen,
                        });
                    }
                    Err(RxError::Rejected(_)) => {
                        CAN_RX_REJECTED.fetch_add(1, Ordering::Relaxed);
                    }
                    Err(RxError::Empty) => break,
                }
            }
            if now.wrapping_sub(*last_rx_us) > u32::from(CAN_TIMEOUT_MS) * 1_000 {
                *rx_active = false;
            }
            if !*rx_active && ACTIVE_SESSION.load(Ordering::Acquire) == 0 {
                continue;
            }
            let (Some(enc), Some(fast)) = (ENC_SNAPSHOT.read_once(), FAST_SNAPSHOT.read_retry())
            else {
                continue;
            };
            let word = StatusWord::from_raw(fast.state);
            let mode = Mode::from_u8(MODE_ATOMIC.load(Ordering::Acquire)).unwrap_or(Mode::Standby);
            let fault = FaultCode::from_u8(FAULT_CODE_ATOMIC.load(Ordering::Relaxed))
                .unwrap_or(FaultCode::None);
            let (fb, diag) = pack_feedback(&FeedbackSnapshot {
                theta_e_rad: enc.theta_e_rad,
                omega_e_rad_s: enc.omega_e_rad_s,
                i_q_amps: fast.i_dq_amps[1],
                mode,
                fault,
                sample_valid: word.sample_valid(),
                window_ok: word.window_ok(),
                vbus_v: fast.vbus_v,
                isr_cycles: fast.isr_cycles as u16,
            });
            can_send(can, fb_id(can.node_addr()), fb);
            can_send(can, fb_diag_id(can.node_addr()), diag);
        }
    }

    #[task(priority = 4, local = [ctrl])]
    async fn ctrl(cx: ctrl::Context) {
        let state = cx.local.ctrl;
        let mut next_deadline = Mono::now();
        loop {
            let raw_mode = MODE_ATOMIC.load(Ordering::Acquire);
            let mode = if SAFETY_INTERLOCK.is_latched() {
                Mode::Fault
            } else {
                match Mode::from_u8(raw_mode) {
                    Some(mode) => mode,
                    None => Mode::Standby,
                }
            };
            let outcome = match state.encoder.read_raw_bounded(EncoderId::E1) {
                Some(raw) => {
                    ENC_READ_OK.fetch_add(1, Ordering::Relaxed);
                    state.enc_monitor.update(raw)
                }
                None => state.enc_monitor.transport_miss(),
            };
            let sample_us = service_timebase::now_us();
            if matches!(
                outcome.health,
                Health::Rejected(Fault::Crc) | Health::Latched(Fault::Crc)
            ) {
                ENC_CRC_ERR.fetch_add(1, Ordering::Relaxed);
            }
            let latched_now = state.enc_monitor.is_latched();
            if matches!(outcome.health, Health::Ok | Health::MagWarn { .. }) {
                let theta_mech = outcome.theta_rad;
                if let Some(prev) = state.enc_prev_theta {
                    let dt_us = sample_us.wrapping_sub(state.enc_prev_t_us);
                    if (ENC_DT_MIN_US..=ENC_EXTRAP_MAX_US).contains(&dt_us) {
                        let mut delta = theta_mech - prev;
                        if delta > core::f32::consts::PI {
                            delta -= core::f32::consts::TAU;
                        } else if delta < -core::f32::consts::PI {
                            delta += core::f32::consts::TAU;
                        }
                        let omega_raw = clamp_omega_mech(delta * 1_000_000.0 / dt_us as f32);
                        state.enc_omega_mech = clamp_omega_mech(
                            state.enc_omega_mech
                                + ENC_OMEGA_ALPHA * (omega_raw - state.enc_omega_mech),
                        );
                    }
                }
                state.enc_prev_theta = Some(theta_mech);
                state.enc_prev_t_us = sample_us;
                let mech = wrap_tau(theta_mech - ENC_MECH_ZERO_RAD);
                state.enc_theta_e_rad = wrap_tau(mech * config_motor::POLE_PAIRS as f32);
                state.enc_omega_e_rad_s = state.enc_omega_mech * config_motor::POLE_PAIRS as f32;
            }
            if latched_now {
                state.enc_armed = false;
                state.enc_ok_frames = 0;
                state.enc_prev_theta = None;
                state.enc_omega_mech = 0.0;
                state.enc_omega_e_rad_s = 0.0;
            }
            let cmd_run = mode == Mode::Run && !SAFETY_INTERLOCK.is_latched();
            if cmd_run {
                if latched_now {
                    if state.enc_reset_holdoff == 0 {
                        state.enc_monitor.reset();
                        state.enc_reset_holdoff = ENC_RESET_HOLDOFF_FRAMES;
                    }
                } else if matches!(outcome.health, Health::Ok) {
                    state.enc_ok_frames = state.enc_ok_frames.saturating_add(1);
                    if state.enc_ok_frames >= ENC_ARM_OK_FRAMES {
                        state.enc_armed = true;
                    }
                } else {
                    state.enc_ok_frames = 0;
                }
            } else {
                state.enc_ok_frames = 0;
                state.enc_armed = false;
                if latched_now && state.enc_reset_holdoff == 0 {
                    state.enc_monitor.reset();
                    state.enc_reset_holdoff = ENC_RESET_HOLDOFF_FRAMES;
                }
            }
            state.enc_reset_holdoff = state.enc_reset_holdoff.saturating_sub(1);
            let mut flags = enc_health_flag(outcome.health);
            if state.enc_armed {
                flags |= ENC_FLAG_ARMED;
            }
            ENC_SNAPSHOT.write(&EncFrame {
                t_us: state.enc_prev_t_us,
                theta_e_rad: state.enc_theta_e_rad,
                omega_e_rad_s: state.enc_omega_e_rad_s,
                health_flags: flags,
            });
            let mit_iq = mit_impedance(
                MitCommand {
                    theta_des_rad: MIT_THETA_DES_RAD,
                    omega_des_rad_s: 0.0,
                    kp_nm_per_rad: MIT_KP_NM_PER_RAD,
                    kd_nm_s_per_rad: MIT_KD_NM_S_PER_RAD,
                    tau_ff_nm: 0.0,
                },
                MitFeedback {
                    theta_rad: state.enc_prev_theta.unwrap_or(0.0),
                    omega_rad_s: state.enc_omega_mech,
                },
                MIT_LIMITS,
            )
            .map_or(0.0, |out| out.iq_ref_amps);
            let _ = mit_iq;
            next_deadline += 500.micros();
            let now_mono = Mono::now();
            if now_mono >= next_deadline {
                next_deadline = now_mono + 500.micros();
            }
            Mono::delay_until(next_deadline).await;
        }
    }
    fn bsp_slot(slot: CalibSlotId) -> service_calib::CalibSlot {
        match slot {
            CalibSlotId::A => service_calib::CalibSlot::A,
            CalibSlotId::B => service_calib::CalibSlot::B,
        }
    }
    fn code_to_lsb(code: f32) -> i16 {
        (code - f32::from(OFFSET_MID_CODE)) as i16
    }
    /// sleep（安全关断）态零偏只来自启动期实测；`persist_calib` 已保证
    /// `SAFE_OFF_VALID != 0`，这里没有任何用 enable 零偏顶替的路径。
    fn safe_off_lsb() -> [i16; 3] {
        let mut out = [0i16; 3];
        for (slot, stored) in out.iter_mut().zip(SAFE_OFF_LSB.iter()) {
            *slot = stored.load(Ordering::Relaxed) as i16;
        }
        out
    }
    fn frozen_from(cal: ActiveCalibration) -> FrozenCalib {
        let [_, gain_b, gain_c] = cal.gain;
        let enable = cal.offset_lsb.map(code_to_lsb);
        FrozenCalib {
            offset_enable_lsb: enable,
            offset_safe_off_lsb: safe_off_lsb(),
            gain_q14: [gain_to_q14(gain_b), gain_to_q14(gain_c)],
            ovp_mv: policy::VBUS_OVP_MV as u16,
        }
    }
    fn frozen_candidate() -> FrozenCalib {
        if let Some(cal) = CALIB_BANK.snapshot() {
            if cal.is_valid() && cal.generation > 0 {
                return frozen_from(cal);
            }
        }
        let mut offsets = [0i16; 3];
        for (slot, milli) in offsets.iter_mut().zip(ACTIVE_OFF_MILLI.iter()) {
            *slot = ((milli.load(Ordering::Relaxed) / 1_000) as i32 - i32::from(OFFSET_MID_CODE))
                as i16;
        }
        FrozenCalib {
            offset_enable_lsb: offsets,
            offset_safe_off_lsb: safe_off_lsb(),
            gain_q14: [GAIN_Q14_ONE; 2],
            ovp_mv: policy::VBUS_OVP_MV as u16,
        }
    }
    struct PersistOutcome {
        wrote: bool,
        fault: u8,
        slot: u8,
        seq: u32,
    }
    fn service_persist_request(store: &mut CalibStore) -> Option<PersistOutcome> {
        if PERSIST_REQUEST.swap(0, Ordering::AcqRel) == 0 {
            return None;
        }
        Some(persist_calib(store))
    }
    /// 写盘时的桥臂状态：软件标志与 `MOE` 硬件回读的并集。
    ///
    /// `hil-calib-rww` 编译期排除 `BRIDGE_ON` 与全部运行期开桥路径，只留硬件回读。
    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    fn bridge_armed() -> bool {
        (BRIDGE_ON.load(Ordering::Relaxed) | u32::from(TIM1_REGS.bdtr().read().moe())) != 0
    }
    #[cfg(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    ))]
    fn bridge_armed() -> bool {
        TIM1_REGS.bdtr().read().moe()
    }
    /// 受控写盘：先 `emergency_moe_off` 再擦写。
    ///
    /// 安全前提：`hil-calib-rww` 编译期排除全部 Run/运行期开桥路径，事务期间 ISR 不会重
    /// 新置 `MOE`；默认构型 `PERSIST_REQUEST` 无置位源。未来若开放默认构型运行期写盘，
    /// 必须先实现跨 ISR 断桥握手（`FLASH_WRITE_BUSY` 读端 + 禁止重开），不能只读一次 MOE。
    fn persist_calib(store: &mut CalibStore) -> PersistOutcome {
        let mut outcome = PersistOutcome {
            wrote: false,
            fault: 0,
            slot: 0,
            seq: 0,
        };
        // 故障/漂移锁存态：拒绝把未标定的回退值写进 Flash 覆盖现场档案。
        if CALIB_FAULT.load(Ordering::Acquire) != 0 || SAFETY_INTERLOCK.is_latched() {
            outcome.fault = 12;
            return outcome;
        }
        // 睡眠态零偏未采到：没有真实 safe_off，绝不拿 enable 零偏顶替写盘。
        if SAFE_OFF_VALID.load(Ordering::Acquire) == 0 {
            outcome.fault = 13;
            return outcome;
        }
        emergency_moe_off();
        let bridge_on = bridge_armed();
        if bridge_on {
            outcome.fault = 7;
            return outcome;
        }
        if FLASH_WRITE_BUSY.swap(1, Ordering::AcqRel) != 0 {
            outcome.fault = 8;
            return outcome;
        }
        let frozen = frozen_candidate();
        let uid = service_calib::uid96();
        match store.request(&frozen, &uid, bridge_on) {
            Ok(CommitAction::Unchanged) => {
                if let Some(active) = store.active() {
                    outcome.slot = active.slot.as_u8();
                    outcome.seq = active.record.seq;
                }
            }
            Ok(CommitAction::Write(plan)) => {
                match service_calib::write(bsp_slot(plan.slot), &plan.raw) {
                    Ok(()) => match service_calib::read(bsp_slot(plan.slot)) {
                        Ok(readback) => match store.confirm(&readback) {
                            Ok(committed) => {
                                outcome.wrote = true;
                                outcome.slot = committed.slot.as_u8();
                                outcome.seq = committed.record.seq;
                            }
                            Err(error) => {
                                store.abort();
                                outcome.fault = error.as_u8();
                            }
                        },
                        Err(_) => {
                            store.abort();
                            outcome.fault = 9;
                        }
                    },
                    Err(_) => {
                        store.abort();
                        outcome.fault = 10;
                    }
                }
            }
            Err(error) => outcome.fault = error.as_u8(),
        }
        FLASH_WRITE_BUSY.store(0, Ordering::Release);
        outcome
    }
    #[task(priority = 1, local = [calib_store])]
    async fn monitor(cx: monitor::Context) {
        let store = cx.local.calib_store;
        #[cfg(feature = "hil-open-loop")]
        for sec in 1..=3u32 {
            Mono::delay(1_000.millis()).await;
            trace::BLACKBOX.seal_if_pending();
            let _bb = trace::BLACKBOX.summary();
            defmt::info!(
                "open_loop sec={=u32} promo={=u32} g_ppm={=u32},{=u32},{=u32} spk_n={=u32} hist=PE:{=u32},FLT:{=u32},RL:{=u32},HO:{=u32},CP:{=u32},RDY:{=u32}",
                sec,
                PROMOTIONS.load(Ordering::Relaxed),
                OL_DIAG.gain_ppm[0].load(Ordering::Relaxed),
                OL_DIAG.gain_ppm[1].load(Ordering::Relaxed),
                OL_DIAG.gain_ppm[2].load(Ordering::Relaxed),
                OL_DIAG.spike_n.load(Ordering::Relaxed),
                OL_DIAG.status_hist[1].load(Ordering::Relaxed),
                OL_DIAG.status_hist[2].load(Ordering::Relaxed),
                OL_DIAG.status_hist[3].load(Ordering::Relaxed),
                OL_DIAG.status_hist[4].load(Ordering::Relaxed),
                OL_DIAG.status_hist[5].load(Ordering::Relaxed),
                OL_DIAG.status_hist[6].load(Ordering::Relaxed)
            );
        }
        #[cfg(not(feature = "hil-open-loop"))]
        Mono::delay(1_000.millis()).await;
        #[cfg(feature = "hil-calib-rww")]
        PERSIST_REQUEST.store(1, Ordering::Release);
        if let Some(outcome) = service_persist_request(store) {
            defmt::info!(
                "calib_persist rww_ok={} wrote={} fault={=u8} slot={=u8} seq={=u32} isr_overruns={=u32} calib_dropped={=u32}",
                outcome.fault == 0 && outcome.wrote,
                outcome.wrote,
                outcome.fault,
                outcome.slot,
                outcome.seq,
                ISR_OVERRUNS.load(Ordering::Relaxed),
                CALIB_QUEUE.dropped()
            );
        }
        #[cfg(not(feature = "hil-open-loop"))]
        if let Some(fast) = FAST_SNAPSHOT.read_retry() {
            defmt::info!(
                "fast theta_e={} vbus_v={} isr_cycles={=u32} state=0x{=u32:x} drop={=u16}",
                fast.theta_e_rad,
                fast.vbus_v,
                fast.isr_cycles,
                fast.state,
                fast.dropped
            );
        }
        defmt::info!(
            "enc_io ok={=u32} crc_err={=u32}",
            ENC_READ_OK.load(Ordering::Relaxed),
            ENC_CRC_ERR.load(Ordering::Relaxed)
        );
        trace::BLACKBOX.seal_if_pending();
        let bb = trace::BLACKBOX.summary();
        let comp = bus_comp::state();
        let zero_n = ZERO_N.swap(0, Ordering::Relaxed);
        let zero_sum = ZERO_SUM
            .each_ref()
            .map(|slot| slot.swap(0, Ordering::Relaxed));
        if zero_n > 0 {
            let inv = 1.0 / (zero_n as f32);
            let mut d = [0i32; 3];
            for (i, slot) in d.iter_mut().enumerate() {
                let active = ACTIVE_OFF_MILLI[i].load(Ordering::Relaxed) as f32 * 0.001;
                *slot = milli(zero_sum[i] as f32 * inv - active);
            }
            defmt::info!(
                "zero_chk n={=u32} d_a_milli={=i32} d_b_milli={=i32} d_c_milli={=i32}",
                zero_n,
                d[0],
                d[1],
                d[2]
            );
        }
        let ccr1 = TIM1_REGS.ccr(0).read().ccr();
        let ccr2 = TIM1_REGS.ccr(1).read().ccr();
        let ccr3 = TIM1_REGS.ccr(2).read().ccr();
        defmt::info!(
            "current errors={=u32} isr_last={=u32} isr_max={=u32} isr_overruns={=u32} isr_budget={=u32} isr_count={=u32} ovp={=u32} calib_steps={=u32} calib_dropped={=u32} trips={=u32} promo={=u32} vbus_raw={=u32} tim1_cnt={=u32} bb_total={=u32} bb_frozen={} ccr={=u16},{=u16},{=u16} comp6_en={} bke={} bif={}",
            ADC_ERRORS.load(Ordering::Relaxed),
            ISR_CYCLES_LAST.load(Ordering::Relaxed),
            ISR_CYCLES_MAX.load(Ordering::Relaxed),
            ISR_OVERRUNS.load(Ordering::Relaxed),
            ISR_BUDGET_CYCLES,
            ISR_COUNT.load(Ordering::Relaxed),
            OVP_TRIPPED.load(Ordering::Relaxed),
            CALIB_STEPS.load(Ordering::Relaxed),
            CALIB_QUEUE.dropped(),
            SAFETY_TRIPS.load(Ordering::Relaxed),
            PROMOTIONS.load(Ordering::Relaxed),
            LAST_VBUS_RAW.load(Ordering::Relaxed),
            LAST_TIM1_CNT.load(Ordering::Relaxed),
            bb.total,
            bb.frozen,
            ccr1,
            ccr2,
            ccr3,
            comp.comp6_en,
            comp.bdtr_bke,
            comp.bif
        );
        let _ = service_timebase::now_us();
    }
}
