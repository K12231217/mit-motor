#![deny(warnings)]
#![no_main]
#![no_std]

#[cfg(any(
    all(feature = "hil-enable-zero", feature = "hil-open-loop"),
    all(feature = "hil-calib-rww", feature = "hil-open-loop"),
    all(feature = "hil-calib-rww", feature = "hil-enable-zero")
))]
compile_error!("hil-enable-zero, hil-open-loop and hil-calib-rww are mutually exclusive");

mod calibration;
mod diagnostics;
mod hil;
mod ipc;
mod trace;

use core::panic::PanicInfo;

use algorithms::motor::config_motor;
use algorithms::motor::config_policy as policy;
use algorithms::motor::service_gate::CalibStore;
use algorithms::{
    EncoderMonitor, EncoderParams, Fault, FsmRuntime, Health, TlsGainGate, TlsGateStatus,
    TlsSampleInput, WK4310H,
};
use bsp::motor::bus_adc::{vrefbuf_csr, Adc, AdcPins, VALID_MASK_ALL};
use bsp::motor::bus_can::Can;
use bsp::motor::bus_comp;
use bsp::motor::bus_encoder::{Encoder, EncoderId, EncoderPins};
use bsp::motor::bus_pwm::{emergency_moe_off, Pwm, PwmPins};
use bsp::motor::service_dwt::Dwt;
use bsp::motor::service_timebase::{self, Timebase as ServiceTimebase};
use bsp::motor::service_trace::{Trace, TracePins};
use bsp::motor::{service_ccm, service_clock};
use contracts::joint::config_budget::{ISR_BUDGET_US, SYS_CLK_HZ};
use contracts::joint::protocol_faults::FaultCode;
use contracts::joint::protocol_fsm::SysEvent;
use contracts::motor::config_hw;
use contracts::motor::protocol_calib::{
    DualWindowSettler, OffsetFault, OffsetInput, OffsetWindow, OFFSET_MID_CODE,
};
use contracts::motor::protocol_safety::{
    ActiveCalibration, RawTraceFrame, SafetyState, TripReason, FLAG_FROZEN, FLAG_RAIL_CLIP,
    FLAG_TRIPPED, FLAG_WINDOW_A, FLAG_WINDOW_B, FLAG_WINDOW_C,
};
use contracts::motor::protocol_types::{Duty, Mode};
use cortex_m_rt::{exception, ExceptionFrame};
use defmt_rtt as _;
use embassy_stm32::pac::{RCC, TIM1 as TIM1_REGS};
use foc_fast_core::motor::chain_fast::FastLoop;
use foc_fast_core::motor::chain_sampling::{SampleClass, WindowMask};
use foc_fast_core::motor::chain_sense::SenseParams;
use motor_safety::{RawSafetyInput, SafetySupervisor};
use rtic::app;
use rtic_monotonics::systick::prelude::*;

use algorithms::joint::service_supervisor::{Supervisor, SupervisorEvent, TaskId};
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
use {
    algorithms::clear_fault_gate,
    algorithms::joint::service_supervisor::{decode_command, pack_feedback, FeedbackSnapshot},
    bsp::motor::bus_can::{CanPins, ClassicFrame, Recovery, RxError, TxError},
    contracts::joint::config_budget::CAN_TIMEOUT_MS,
    contracts::joint::protocol_events::Cmd,
    contracts::joint::protocol_fsm::LoopAction,
    contracts::joint::protocol_icd::{fb_diag_id, fb_id, CLASSIC_CAN_MAX_BYTES, TTL_MS_NONE},
    contracts::joint::protocol_wire::{amps_to_ma, ma_to_amps},
};
#[cfg(not(feature = "hil-open-loop"))]
use {
    contracts::joint::config_budget::ISR_PERIOD_US,
    contracts::joint::protocol_faults::{StatusWord, SAMPLE_VALID_BIT, WINDOW_OK_BIT},
    contracts::joint::protocol_snapshot::FastView,
    contracts::motor::protocol_types::DqTarget,
    foc_fast_core::motor::chain_fast::FastInput,
    foc_fast_core::motor::chain_foc::{sin_cos, SinCos},
    foc_fast_core::motor::chain_sense::currents,
};
#[cfg(feature = "hil-open-loop")]
use {
    foc_fast_core::motor::chain_foc::inverse_park,
    foc_fast_core::motor::chain_svpwm::{normalize_volts_with_inv, space_vector_pwm},
};

systick_monotonic!(Mono, 2_000);

const ISR_BUDGET_CYCLES: u32 = ISR_BUDGET_US * (SYS_CLK_HZ / 1_000_000);
const ENC_OMEGA_ALPHA: f32 = 0.25;
const ENC_DT_MIN_US: u32 = policy::ENC_CTRL_PERIOD_US / 2;
const ENC_OMEGA_MECH_MAX_RAD_S: f32 = policy::ENC_MECH_RPM_MAX * core::f32::consts::TAU / 60.0;
const ENC_ARM_OK_FRAMES: u8 = 20;
const ENC_RESET_HOLDOFF_FRAMES: u16 = 20;
const ENC_MECH_ZERO_RAD: f32 = 0.0;
const ENC_EXTRAP_MAX_US: u32 = policy::ENC_EXTRAP_MAX_US;
#[cfg(not(feature = "hil-open-loop"))]
const FAST_PUB_DIV: u8 = 20;

const ENC_FLAG_OK: u32 = 1;
const ENC_FLAG_MAG_WARN: u32 = 2;
const ENC_FLAG_REJECTED: u32 = 4;
const ENC_FLAG_LATCHED: u32 = 8;
const ENC_FLAG_ARMED: u32 = 16;

struct CanState {
    can: Option<Can>,
    session_gen: u32,
    rx_active: bool,
    last_rx_us: u32,
}

#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
#[inline(never)]
fn push_trace_and_queue(tick: u32, code: [u16; 3], status: u8, freeze_reason: Option<TripReason>) {
    let mask = WindowMask {
        valid: [status & 1 != 0, status & 2 != 0, status & 4 != 0],
    };
    let rail_clip = code.iter().any(|c| !(64..=4_032).contains(c));
    let [wa, wb, wc] = mask.valid;
    let mut flags = (if wa { FLAG_WINDOW_A } else { 0 })
        | (if wb { FLAG_WINDOW_B } else { 0 })
        | (if wc { FLAG_WINDOW_C } else { 0 })
        | (if rail_clip { FLAG_RAIL_CLIP } else { 0 });
    if let Some(reason) = freeze_reason {
        flags |= if reason == TripReason::Glitch {
            FLAG_FROZEN
        } else {
            FLAG_TRIPPED
        };
    }
    trace::BLACKBOX.push(RawTraceFrame { tick, code, flags }, freeze_reason);
    ipc::push_calib_sample(TlsSampleInput {
        code,
        window_all_three: (status & 8 != 0)
            && (status & 16 != 0)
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
            [a, b, c].map(|m| (m.get().to_ratio() + 1.0) * 0.5),
            policy::TLS_CAL_D_MAX,
        ),
    }
}

#[inline]
fn wrap_tau(x: f32) -> f32 {
    if !x.is_finite() || x.abs() > 1.0e4 {
        return 0.0;
    }
    let k = (x / core::f32::consts::TAU) as i32;
    let mut r = x - (k as f32) * core::f32::consts::TAU;
    if r >= core::f32::consts::TAU {
        r -= core::f32::consts::TAU;
    } else if r < 0.0 {
        r += core::f32::consts::TAU;
    }
    if (0.0..core::f32::consts::TAU).contains(&r) {
        r
    } else {
        0.0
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
fn latch_trip(safety: &mut SafetySupervisor, reason: TripReason) {
    let was_armed = safety.state() == SafetyState::Armed;
    let _ = safety.trip(reason);
    let _ = safety.latch();
    ipc::latch_interlock();
    if was_armed {
        diagnostics::count_safety_trip();
    }
}

fn encoder_angle(raw: Option<[u8; 3]>) -> Option<u16> {
    let frame = algorithms::parse(raw?).ok()?;
    (!frame.is_locked()).then_some(frame.angle_raw)
}

fn angle_delta(a: u16, b: u16) -> u16 {
    let d = (i32::from(a) - i32::from(b)).rem_euclid(16_384) as u16;
    d.min(16_384 - d)
}

fn enc_health_flag(health: Health) -> u32 {
    match health {
        Health::Ok => ENC_FLAG_OK,
        Health::MagWarn { .. } => ENC_FLAG_MAG_WARN,
        Health::Rejected(_) => ENC_FLAG_REJECTED,
        Health::Latched(_) => ENC_FLAG_LATCHED,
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

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
mod cmd_ctrl {
    use super::*;
    use core::sync::atomic::{AtomicU32, Ordering};

    static CALIB_LAST_DROPPED: AtomicU32 = AtomicU32::new(0);
    static PENDING_REARM: AtomicU32 = AtomicU32::new(0);
    static PENDING_SINCE_US: AtomicU32 = AtomicU32::new(0);
    static FAULT_GEN: AtomicU32 = AtomicU32::new(0);
    static FSM_IN_FAULT: AtomicU32 = AtomicU32::new(0);

    pub(crate) const fn session_before(session: u32, min_session: u32) -> bool {
        (session.wrapping_sub(min_session) as i32) < 0
    }

    pub(crate) fn drop_run_authority() {
        ipc::publish_run_session(0);
    }

    fn cancel_rearm() {
        ipc::clear_rearm_request();
        PENDING_REARM.store(0, Ordering::Relaxed);
    }

    pub(crate) fn enforce_run_session(fsm: &mut FsmRuntime) {
        if fsm.mode() != Mode::Run {
            if ipc::run_session() != 0 {
                drop_run_authority();
            }
            return;
        }
        let session = ipc::run_session();
        if session == 0 || session_before(session, ipc::min_session()) {
            let _ = fsm.apply(SysEvent::Cmd(Cmd::SetMode(Mode::Standby)));
            drop_run_authority();
        }
    }

    pub(crate) fn note_fsm_fault(fsm: &FsmRuntime) {
        let in_fault = fsm.fault_code().is_some();
        let was_fault = FSM_IN_FAULT.swap(u32::from(in_fault), Ordering::AcqRel) != 0;
        ipc::publish_fault_code(fsm.fault_code().unwrap_or(FaultCode::None).as_u8());
        if in_fault && !was_fault {
            FAULT_GEN.fetch_add(1, Ordering::Relaxed);
            drop_run_authority();
            ipc::request_session_reset();
            ipc::set_min_session_relaxed(ipc::session_epoch().wrapping_add(1));
            PENDING_REARM.store(0, Ordering::Relaxed);
            ipc::clear_rearm_request_relaxed();
            ipc::set_raw_health(false);
        }
    }

    fn encoder_clear_ok(now_us: u32) -> bool {
        ipc::read_enc_frame().is_some_and(|f| {
            f.health_flags & ENC_FLAG_OK != 0
                && f.health_flags & (ENC_FLAG_REJECTED | ENC_FLAG_LATCHED) == 0
                && now_us.wrapping_sub(f.t_us) <= ENC_EXTRAP_MAX_US
        })
    }

    fn publish_target(target: DqTarget, rx_us: u32, ttl_ms: u16) {
        let ttl_us = if ttl_ms == TTL_MS_NONE {
            0x3FFF_FFFF
        } else {
            u32::from(ttl_ms) * 1_000
        };
        let packed = u32::from(amps_to_ma(target.d_amps) as u16)
            | (u32::from(amps_to_ma(target.q_amps) as u16) << 16);
        ipc::publish_target_packed(packed);
        ipc::publish_run_deadline(rx_us.wrapping_add(ttl_us));
        ipc::bump_run_target_gen();
    }

    fn request_clear(fsm: &FsmRuntime, now_us: u32, session_gen: u32) {
        let Some(code) = fsm.fault_code() else { return };
        if PENDING_REARM.load(Ordering::Relaxed) != 0 {
            return;
        }
        let raw_ok = ipc::raw_health_ok();
        let fault_free_us = if raw_ok {
            now_us.wrapping_sub(ipc::fault_free_since_us())
        } else {
            0
        };
        if !clear_fault_gate(code, fault_free_us, raw_ok, !ipc::bridge_on())
            || !encoder_clear_ok(now_us)
        {
            return;
        }
        let request = FAULT_GEN.load(Ordering::Acquire);
        if request == 0 {
            return;
        }
        ipc::publish_rearm_session(session_gen);
        PENDING_REARM.store(request, Ordering::Relaxed);
        PENDING_SINCE_US.store(now_us, Ordering::Relaxed);
        ipc::publish_rearm_request(request);
    }

    pub(crate) fn complete_rearm(fsm: &mut FsmRuntime, supervisor: &mut Supervisor, now_us: u32) {
        let pending = PENDING_REARM.load(Ordering::Relaxed);
        if pending == 0 {
            return;
        }
        if ipc::rearm_ack() == pending
            && FAULT_GEN.load(Ordering::Acquire) == pending
            && !ipc::interlock_latched()
        {
            if fsm
                .apply(SysEvent::ClearFault {
                    fault_free_us: policy::FAULT_CLEAR_HOLD_US,
                })
                .is_ok()
            {
                supervisor.clear(now_us);
                ipc::set_supervisor_fault(false);
                ipc::request_session_reset();
                ipc::set_min_session_relaxed(ipc::session_epoch().wrapping_add(1));
                ipc::set_raw_health(false);
                ipc::clear_rearm_request_relaxed();
                PENDING_REARM.store(0, Ordering::Relaxed);
                note_fsm_fault(fsm);
            }
        } else if now_us.wrapping_sub(PENDING_SINCE_US.load(Ordering::Relaxed)) > 250_000 {
            PENDING_REARM.store(0, Ordering::Relaxed);
            ipc::clear_rearm_request_relaxed();
        }
    }

    pub(crate) fn process_cmd_queue(
        fsm: &mut FsmRuntime,
        supervisor: &mut Supervisor,
        now_us: u32,
    ) {
        let dropped = ipc::cmd_dropped();
        if dropped != CALIB_LAST_DROPPED.load(Ordering::Relaxed) {
            CALIB_LAST_DROPPED.store(dropped, Ordering::Relaxed);
            if fsm.mode() == Mode::Run {
                let _ = fsm.apply(SysEvent::Cmd(Cmd::SetMode(Mode::Standby)));
            }
            drop_run_authority();
            ipc::request_session_reset();
            ipc::set_min_session_relaxed(ipc::session_epoch().wrapping_add(1));
        }
        enforce_run_session(fsm);
        while let Some(queued) = ipc::pop_cmd() {
            enforce_run_session(fsm);
            let Ok(decoded) = decode_command(
                &queued.raw,
                CLASSIC_CAN_MAX_BYTES as u8,
                queued.rx_us,
                queued.session_gen,
            ) else {
                continue;
            };
            if (decoded.ttl_ms != TTL_MS_NONE
                && now_us.wrapping_sub(decoded.rx_us) > u32::from(decoded.ttl_ms) * 1_000)
                || session_before(decoded.session_gen, ipc::min_session())
            {
                continue;
            }
            match decoded.cmd {
                Cmd::ClearFault => {
                    request_clear(fsm, now_us, decoded.session_gen);
                    if session_before(decoded.session_gen, ipc::min_session()) {
                        drop_run_authority();
                        cancel_rearm();
                    }
                }
                other => {
                    let outcome = fsm.apply(SysEvent::Cmd(other));
                    match outcome {
                        Ok(LoopAction::Current) => match other {
                            Cmd::SetMode(Mode::Run) => {
                                if ipc::run_session() != decoded.session_gen {
                                    ipc::reset_run_target_gen();
                                }
                                ipc::publish_run_session(decoded.session_gen);
                            }
                            Cmd::SetTarget(target) => {
                                publish_target(target, decoded.rx_us, decoded.ttl_ms);
                            }
                            _ => drop_run_authority(),
                        },
                        Ok(_) => drop_run_authority(),
                        Err(_) => {}
                    }
                    if session_before(decoded.session_gen, ipc::min_session()) {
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

    pub(crate) fn can_send(can: &mut Can, std_id: u16, data: [u8; CLASSIC_CAN_MAX_BYTES]) {
        let frame = ClassicFrame {
            std_id,
            len: CLASSIC_CAN_MAX_BYTES as u8,
            data,
        };
        if let Err(TxError::Busy) = can.try_send(&frame) {
            diagnostics::count_can_tx_busy();
        }
    }

    pub(crate) fn bump_session(session_gen: &mut u32, rx_active: &mut bool) {
        *session_gen = session_gen.wrapping_add(1).max(1);
        *rx_active = false;
        ipc::publish_session_epoch(*session_gen);
        ipc::publish_min_session(*session_gen);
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
        enc_frame: ipc::EncFrame,
        #[cfg(not(any(
            feature = "hil-enable-zero",
            feature = "hil-open-loop",
            feature = "hil-calib-rww"
        )))]
        enc_have: bool,
        #[cfg(not(any(
            feature = "hil-enable-zero",
            feature = "hil-open-loop",
            feature = "hil-calib-rww"
        )))]
        cmd_run: bool,
        enc_theta_e: f32,
        enc_omega_e: f32,
        fast_pub_ticks: u8,
        last_elapsed: u32,
        fast_i_dq: [f32; 2],
        pending_view: FastView,
        target_d: f32,
        target_q: f32,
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
    const CALIB_TIMEOUT_US: u32 = 1_500_000;
    const CALIB_STILL_COUNTS: u16 = 4;
    const CALIB_STILL_COUNTS_PER_SEC: u16 = 136;
    const CALIB_FINAL_SAMPLES: u32 = 4096;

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
        ipc::set_bridge_on(false);
        ipc::publish_active_session(0);
    }
    #[inline(always)]
    fn latch_off(current: &mut CurrentState) {
        current.pwm.coast();
        current.bridge_enabled = false;
        let _ = current.safety.latch();
        ipc::latch_interlock();
    }
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(never)]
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
        ipc::set_bridge_on(false);
        ipc::publish_active_session(0);
        if let Some(reason) = current.safety.reason() {
            ipc::publish_safety_reason(reason);
        }
        let raw_ok = all_valid
            && window_ok
            && (policy::VBUS_UVLO_RAW..policy::VBUS_OVP_RAW).contains(&vbus_raw)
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
            if !ipc::raw_health_ok() {
                ipc::mark_fault_free_since(now_us);
            }
            ipc::set_raw_health(true);
        } else {
            reset_health(now_us);
        }
        let request = ipc::rearm_request();
        if request == 0
            || ipc::rearm_ack() == request
            || current.bridge_enabled
            || current.pwm.break_tripped()
            || current.pwm.nfault_low()
            || !raw_ok
        {
            return;
        }
        if cmd_ctrl::session_before(ipc::rearm_session(), ipc::min_session()) {
            ipc::clear_rearm_request();
            return;
        }
        if now_us.wrapping_sub(ipc::fault_free_since_us()) < policy::FAULT_CLEAR_HOLD_US {
            return;
        }
        if current.safety.state() == SafetyState::Armed {
            ipc::set_raw_health(false);
            ipc::publish_rearm_ack(request);
        } else if current.safety.rearm_checked(true, true) {
            ipc::rearm_interlock();
            ipc::set_raw_health(false);
            ipc::publish_rearm_ack(request);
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
        ipc::set_raw_health(false);
        ipc::mark_fault_free_since(now_us);
        ipc::clear_rearm_request();
    }
    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(never)]
    fn update_encoder_view(current: &mut CurrentState, now_us: u32) {
        if let Some(frame) = ipc::read_enc_frame() {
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
        let dt_s = (raw_age_us.min(ENC_EXTRAP_MAX_US) as f32) * 1e-6;
        current.fast_io.enc_theta_e = wrap_tau(finite_or_zero(
            frame.theta_e_rad + frame.omega_e_rad_s * dt_s,
        ));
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
                ipc::set_bridge_on(true);
                ipc::publish_active_session(ipc::run_session());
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
        let session = ipc::run_session();
        let packed = ipc::target_packed();
        current.fast_io.target_d = ma_to_amps(packed as u16 as i16);
        current.fast_io.target_q = ma_to_amps((packed >> 16) as u16 as i16);
        let fresh = ipc::run_target_gen() != 0
            && now_us.wrapping_sub(ipc::run_deadline_us()) >= 0x8000_0000;
        let faulted = ipc::mode_u8_relaxed() == Mode::Fault.as_u8();
        current.fast_io.cmd_run = session != 0
            && !cmd_ctrl::session_before(session, ipc::min_session())
            && fresh
            && !faulted;
        if !current.fast_io.cmd_run {
            current.fast_io.closed_loop = false;
            revoke_run(current);
        }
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
        let target = if current.fast_io.closed_loop {
            DqTarget {
                d_amps: finite_or_zero(current.fast_io.target_d),
                q_amps: finite_or_zero(current.fast_io.target_q),
            }
        } else {
            DqTarget {
                d_amps: 0.0,
                q_amps: 0.0,
            }
        };
        let frame = frame.unwrap_or_else(|| {
            let (sin, cos) = sin_cos(current.fast_io.enc_theta_e);
            SinCos { sin, cos }
        });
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
        if current.ol.tick >= hil::OL_STOP_TICK {
            current.pwm.coast();
            current.bridge_enabled = false;
            return Duty::Coast;
        }
        let v_mag = if current.ol.tick >= hil::OL_RAMP_TICKS {
            hil::OL_V_TARGET_V
        } else {
            hil::OL_V_TARGET_V * (current.ol.tick as f32) / (hil::OL_RAMP_TICKS as f32)
        };
        current.ol.theta_rad = wrap_tau(current.ol.theta_rad + hil::OL_DTHETA_RAD);
        let vbus_v = (f32::from(vbus_raw) * config_hw::VBUS_MV_PER_LSB * 0.001).max(1.0);
        let ab = inverse_park(v_mag, 0.0, current.ol.theta_rad);
        let duty = normalize_volts_with_inv(ab.alpha_v, ab.beta_v, 1.0 / vbus_v).map_or(
            Duty::Coast,
            |(alpha, beta)| {
                let [a, b, c] = space_vector_pwm(alpha, beta);
                Duty::Pwm { a, b, c }
            },
        );
        current.ol.tick = current.ol.tick.wrapping_add(1);
        let in_win = current.ol.tick >= hil::OL_RAMP_TICKS && current.ol.tick < hil::OL_STOP_TICK;
        if in_win {
            hil::track_open_loop_extremes(code);
        }
        if current.ol.tick == hil::OL_FREEZE_TICK {
            *freeze = Some(TripReason::Glitch);
        }
        let kcl_lsb =
            (i32::from(code[0]) - 2040) + (i32::from(code[1]) - 2040) + (i32::from(code[2]) - 2040);
        if in_win && kcl_lsb > 45 {
            hil::record_spike(kcl_lsb as u32, tim1_cnt);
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
            ipc::publish_fast(&current.fast_io.pending_view);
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
        let mode = if current.fast_io.closed_loop {
            Mode::Run
        } else {
            Mode::Standby
        };
        let mut word = StatusWord::ZERO.with_mode(mode);
        if let Some(reason) = current.safety.reason() {
            word = word.with_fault(fault_code_for(reason));
        }
        word = word
            .with_flag(SAMPLE_VALID_BIT, current.fast_io.last_all_valid)
            .with_flag(WINDOW_OK_BIT, current.fast_io.last_window_ok);
        let duty_norm = match current.last_duty {
            Duty::Coast => [0.0; 3],
            Duty::Pwm { a, b, c } => [a, b, c].map(|m| m.get().to_ratio()),
        };
        let view = &mut current.fast_io.pending_view;
        *view = FastView {
            t_us: u64::from(now_us),
            i_abc_amps: [phase.a_amps, phase.b_amps, phase.c_amps],
            i_dq_amps: current.fast_io.fast_i_dq,
            duty_norm,
            theta_e_rad: current.fast_io.enc_theta_e,
            vbus_v: f32::from(current.fast_io.last_vbus_raw) * config_hw::VBUS_MV_PER_LSB * 0.001,
            isr_cycles: cycles,
            state: word.raw(),
            margin_permille: if current.fast_io.last_window_ok {
                1_000
            } else {
                0
            },
            dropped: ipc::calib_dropped() as u16,
            seq_hint: current.last_tick,
        };
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        emergency_moe_off();
        service_ccm::init_ccmram();
        let csr_raw = RCC.csr().read().0;
        RCC.csr().modify(|w| w.set_rmvf(true));
        RCC.csr().modify(|w| w.set_rmvf(false));
        let reset_cause = trace::ResetCause::from_flags((csr_raw >> 24) as u8);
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
        let dwt = Dwt::new(cx.core.DWT, cx.core.DCB);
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
        let can_state = {
            let s = CanState {
                can: None,
                session_gen: 1,
                rx_active: false,
                last_rx_us: 0,
            };
            hil::can_state_hil_probe(&s);
            s
        };
        diagnostics::report_boot(csr_raw, reset_cause as u8, &prev_bb);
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
        diagnostics::note_vbus(vbus_boot);
        let vbus_over = vbus_boot >= policy::VBUS_OVP_RAW;
        let vbus_under = vbus_boot < policy::VBUS_UVLO_RAW;
        if vbus_over {
            diagnostics::note_ovp();
        }
        if vbus_over || vbus_under {
            defmt::error!(
                "vbus_boot over={} raw={=u16} uvlo_raw={=u16} ovp_raw={=u16}",
                vbus_over,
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
        defmt::info!(
            "enc_init e1={} e2={}",
            encoder.read_raw(EncoderId::E1).is_some(),
            encoder.read_raw(EncoderId::E2).is_some()
        );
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
        calibration::sample_sleep_offset(&mut adc);
        let wake_ok = pwm.wake().is_ok();
        let boot_sample = calibration::sample_boot_offset(&mut adc, wake_ok, vbus_boot);
        let mut bridge_enabled = cfg!(any(feature = "hil-enable-zero", feature = "hil-open-loop"))
            && wake_ok
            && !vbus_over
            && !vbus_under
            && !comp.bif
            && boot_sample.healthy
            && pwm.enable().is_ok();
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
        let mut zero_offset = boot_sample.boot_offset;
        let mut calib_fault = (!boot_sample.healthy).then_some(OffsetFault::BadWindow);
        if bridge_enabled {
            #[cfg(feature = "hil-open-loop")]
            cortex_m::asm::delay(8_500_000);
            let bench_no_magnet = cfg!(any(feature = "hil-enable-zero", feature = "hil-open-loop"));
            let (mut win, mut settler) = (OffsetWindow::new(), DualWindowSettler::new());
            let (mut settled_med, mut final_mean) = (None, None);
            let (mut acc, mut acc_n, mut acc_start_us, mut accepted_n, mut iterations) =
                ([0u64; 3], 0u32, 0u32, 0u32, 0u32);
            let t0 = service_timebase::now_us();
            let mut enc_start = encoder_angle(encoder.read_raw(EncoderId::E1));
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
                        vbus_ok: (policy::VBUS_UVLO_RAW..policy::VBUS_OVP_RAW)
                            .contains(&s.vbus_raw),
                        encoder_still: true,
                    };
                    if settled_med.is_none() {
                        win.push(input);
                    } else if input.gates_ok() {
                        for (a, c) in acc.iter_mut().zip(input.code) {
                            *a += u64::from(c);
                        }
                        acc_n += 1;
                    }
                }
                if settled_med.is_none() && win.is_full() {
                    let enc_end = encoder_angle(encoder.read_raw(EncoderId::E1));
                    let still = bench_no_magnet
                        || matches!((enc_start, enc_end), (Some(a), Some(b)) if angle_delta(a, b) <= CALIB_STILL_COUNTS);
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
                        || matches!((enc_start, enc_end), (Some(a), Some(b)) if angle_delta(a, b) <= limit);
                    if !still {
                        calib_fault = Some(OffsetFault::BadWindow);
                        break;
                    }
                    final_mean =
                        Some(acc.map(|a| (a as f32) / (acc_n as f32) - f32::from(OFFSET_MID_CODE)));
                }
            }
            if calib_fault.is_none() {
                if let Some(mean) = final_mean {
                    zero_offset = mean.map(|v| f32::from(OFFSET_MID_CODE) + v);
                } else if let Some(med) = settled_med {
                    zero_offset = med.map(|m| f32::from(OFFSET_MID_CODE) + f32::from(m));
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
        let boot = calibration::load_boot(&mut zero_offset, &mut pwm, &mut bridge_enabled);
        let mut sense = SenseParams::nominal();
        sense.offset_code = zero_offset;
        calibration::store_active_offset(zero_offset);
        let Some(mut fast) = FastLoop::new(sense, WK4310H, policy::CURRENT_BW_RAD_S) else {
            emergency_moe_off();
            defmt::error!("fast loop init failed");
            loop {
                cortex_m::asm::wfi();
            }
        };
        if let Some(cal) = boot.calib {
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
            calibration::record_calib_fault(fault as u8);
            latch_trip(&mut safety, TripReason::CalInvalid);
        }
        if boot.rejected {
            if calib_fault.is_none() {
                calibration::record_calib_fault(OffsetFault::StateMismatch as u8);
            }
            latch_trip(&mut safety, TripReason::CalInvalid);
        }
        let boot_beat = service_timebase::now_us();
        ipc::publish_current_beat(boot_beat);
        #[cfg(not(any(
            feature = "hil-enable-zero",
            feature = "hil-open-loop",
            feature = "hil-calib-rww"
        )))]
        ipc::publish_can_beat(boot_beat);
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
        let boot_fault = if calib_fault.is_some() || boot.rejected {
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
                    active_gen: u32::from(boot.calib.is_some()),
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
                        enc_frame: ipc::EncFrame {
                            t_us: 0,
                            theta_e_rad: 0.0,
                            omega_e_rad_s: 0.0,
                            health_flags: 0,
                        },
                        #[cfg(not(any(
                            feature = "hil-enable-zero",
                            feature = "hil-open-loop",
                            feature = "hil-calib-rww"
                        )))]
                        enc_have: false,
                        #[cfg(not(any(
                            feature = "hil-enable-zero",
                            feature = "hil-open-loop",
                            feature = "hil-calib-rww"
                        )))]
                        cmd_run: false,
                        enc_theta_e: 0.0,
                        enc_omega_e: 0.0,
                        fast_pub_ticks: 0,
                        last_elapsed: 0,
                        fast_i_dq: [0.0; 2],
                        pending_view: FastView {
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
                        },
                        target_d: 0.0,
                        target_q: 0.0,
                        closed_loop: false,
                    },
                    #[cfg(feature = "hil-open-loop")]
                    ol: OpenLoopState {
                        tick: 0,
                        theta_rad: 0.0,
                    },
                },
                tls_gate: TlsGainGate::new_with_offset(zero_offset),
                promo_gen: u32::from(boot.calib.is_some()),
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
                calib_store: CalibStore::new(boot.selection),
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
        current.adc.clear_stale_jeos_if_early();
        let now_us = service_timebase::now_us();
        ipc::stamp_current_beat(now_us);
        current.trace.sync_loop_high();
        diagnostics::count_isr();
        if current.pwm.break_tripped() {
            diagnostics::note_ovp();
            coast_and_trip(current, TripReason::Comp6Break);
        } else if current.driver_awake && current.pwm.nfault_low() {
            coast_and_trip(current, TripReason::NfaultPin);
        }
        if ipc::supervisor_faulted() {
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
        let fast_frame = (current.safety.state() == SafetyState::Armed).then(|| {
            let (sin, cos) = sin_cos(current.fast_io.enc_theta_e);
            SinCos { sin, cos }
        });
        current.window_mask = calibration_window_mask(current.last_duty);
        current.last_duty = Duty::Coast;
        match current.adc.take_sample() {
            Err(_) => {
                diagnostics::count_adc_error();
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
                diagnostics::record_sample(sample.vbus_raw, sample.tim1_cnt);
                if policy::VBUS_OVP_ENABLED && sample.vbus_raw >= policy::VBUS_OVP_RAW {
                    diagnostics::note_ovp();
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
                    diagnostics::accumulate_zero(sample.raw.code);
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
                        diagnostics::count_safety_trip();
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
                    || ipc::mode_u8_relaxed() == Mode::Fault.as_u8()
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
                if !tripped
                    && cfg!(feature = "hil-enable-zero")
                    && sample.raw.code.iter().any(|c| !(1_908..=2_188).contains(c))
                {
                    glitch = true;
                    diagnostics::count_glitch();
                    current.trace.freeze();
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
        diagnostics::note_isr_cycles(elapsed);
        if elapsed > current.max_cycles {
            current.max_cycles = elapsed;
            diagnostics::note_isr_max(elapsed);
        }
        if elapsed > ISR_BUDGET_CYCLES {
            diagnostics::count_isr_overrun();
        }
    }

    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(never)]
    fn sync_calibration(current: &mut CurrentState) {
        if ipc::sync_calibration_into(current.active_gen, &mut current.cal_snapshot) {
            current.active_gen = current.cal_snapshot.generation;
            current.fast.set_calibration(&current.cal_snapshot);
            calibration::store_active_offset(current.cal_snapshot.offset_lsb);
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
                diagnostics::count_safety_trip();
            }
            true
        }
    }

    #[task(priority = 2, local = [tls_gate, promo_gen, fsm, supervisor, boot_fault])]
    async fn calib(cx: calib::Context) {
        let (gate, generation, fsm, supervisor) = (
            cx.local.tls_gate,
            cx.local.promo_gen,
            cx.local.fsm,
            cx.local.supervisor,
        );
        let _ = match *cx.local.boot_fault {
            Some(code) => fsm.apply(SysEvent::SelfTestFailed(code)),
            None => fsm.apply(SysEvent::SelfTestPassed),
        };
        let mut next = Mono::now();
        loop {
            let now = service_timebase::now_us();
            supervisor.beat(TaskId::Current, ipc::current_beat_us());
            #[cfg(not(any(
                feature = "hil-enable-zero",
                feature = "hil-open-loop",
                feature = "hil-calib-rww"
            )))]
            supervisor.beat(TaskId::Can, ipc::can_beat_us());
            #[cfg(any(
                feature = "hil-enable-zero",
                feature = "hil-open-loop",
                feature = "hil-calib-rww"
            ))]
            supervisor.beat(TaskId::Can, now);
            match supervisor.poll(now, fsm.mode() == Mode::Run) {
                SupervisorEvent::TaskStalled(TaskId::Current) => {
                    emergency_moe_off();
                    ipc::set_supervisor_fault(true);
                    let _ = fsm.apply(SysEvent::HwFault(FaultCode::AdcTimeout));
                }
                SupervisorEvent::TaskStalled(TaskId::Can) | SupervisorEvent::CommTimeout => {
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
                if ipc::interlock_latched() && fsm.fault_code().is_none() {
                    let code = ipc::safety_reason().map_or(FaultCode::HardFault, fault_code_for);
                    let _ = fsm.apply(SysEvent::HwFault(code));
                }
                fsm.set_record_valid(ipc::calibration_snapshot().is_some());
                cmd_ctrl::note_fsm_fault(fsm);
                cmd_ctrl::process_cmd_queue(fsm, supervisor, now);
                cmd_ctrl::complete_rearm(fsm, supervisor, now);
                cmd_ctrl::note_fsm_fault(fsm);
            }
            ipc::publish_mode(if ipc::interlock_latched() {
                Mode::Fault
            } else {
                fsm.mode()
            });
            trace::BLACKBOX.seal_if_pending();
            while let Some(input) = ipc::pop_calib_sample() {
                let status = gate.step(input);
                diagnostics::count_calib_step();
                #[cfg(feature = "hil-open-loop")]
                {
                    hil::record_tls_status(status as u8);
                    if let Some(est) = gate.last_estimate() {
                        hil::store_gain_ppm(est);
                    }
                }
                if status == TlsGateStatus::Ready {
                    if let Some(candidate) = gate.candidate() {
                        let next_gen = generation.wrapping_add(1);
                        let active = candidate.into_active(next_gen);
                        if cortex_m::interrupt::free(|_| ipc::publish_calibration(active)) {
                            *generation = next_gen;
                            diagnostics::count_promotion();
                            #[cfg(feature = "hil-open-loop")]
                            hil::store_gain_ppm(active.gain);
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
    #[task(priority = 5, local = [can])]
    async fn can(cx: can::Context) {
        let state = cx.local.can;
        let mut next = Mono::now();
        loop {
            next += 1.millis();
            Mono::delay_until(next).await;
            let now = service_timebase::now_us();
            ipc::publish_can_beat(now);
            let CanState {
                can,
                session_gen,
                rx_active,
                last_rx_us,
            } = state;
            if ipc::take_session_reset() {
                cmd_ctrl::bump_session(session_gen, rx_active);
            }
            let Some(can) = can.as_mut() else {
                diagnostics::publish_can_state(2);
                continue;
            };
            match can.poll_bus_off_recover() {
                Recovery::NotBusOff => diagnostics::publish_can_state(1),
                Recovery::Initiated | Recovery::Waiting => {
                    if *rx_active {
                        cmd_ctrl::bump_session(session_gen, rx_active);
                    }
                    diagnostics::publish_can_state(3);
                    continue;
                }
            }
            for _ in 0..3 {
                match can.try_recv() {
                    Ok(frame) => {
                        if decode_command(&frame.data, frame.len, now, *session_gen).is_err() {
                            diagnostics::count_can_rejected();
                            continue;
                        }
                        if !*rx_active
                            || now.wrapping_sub(*last_rx_us) > u32::from(CAN_TIMEOUT_MS) * 1_000
                        {
                            cmd_ctrl::bump_session(session_gen, rx_active);
                            *rx_active = true;
                        }
                        *last_rx_us = now;
                        diagnostics::note_can_rx(now);
                        ipc::push_cmd(ipc::QueuedCmd {
                            raw: frame.data,
                            rx_us: now,
                            session_gen: *session_gen,
                        });
                    }
                    Err(RxError::Rejected(_)) => diagnostics::count_can_rejected(),
                    Err(RxError::Empty) => break,
                }
            }
            if now.wrapping_sub(*last_rx_us) > u32::from(CAN_TIMEOUT_MS) * 1_000 {
                *rx_active = false;
            }
            if !*rx_active && ipc::active_session() == 0 {
                continue;
            }
            let (Some(enc), Some(fast)) = (ipc::read_enc_frame(), ipc::fast_snapshot()) else {
                continue;
            };
            let word = StatusWord::from_raw(fast.state);
            let (fb, diag) = pack_feedback(&FeedbackSnapshot {
                theta_e_rad: enc.theta_e_rad,
                omega_e_rad_s: enc.omega_e_rad_s,
                i_q_amps: fast.i_dq_amps[1],
                mode: ipc::mode(),
                fault: ipc::fault_code().unwrap_or(FaultCode::None),
                sample_valid: word.sample_valid(),
                window_ok: word.window_ok(),
                vbus_v: fast.vbus_v,
                isr_cycles: fast.isr_cycles as u16,
            });
            cmd_ctrl::can_send(can, fb_id(can.node_addr()), fb);
            cmd_ctrl::can_send(can, fb_diag_id(can.node_addr()), diag);
        }
    }

    #[task(priority = 4, local = [ctrl])]
    async fn ctrl(cx: ctrl::Context) {
        let state = cx.local.ctrl;
        let mut next_deadline = Mono::now();
        loop {
            let mode = if ipc::interlock_latched() {
                Mode::Fault
            } else {
                ipc::mode()
            };
            let outcome = match state.encoder.read_raw(EncoderId::E1) {
                Some(raw) => {
                    diagnostics::note_enc_ok();
                    state.enc_monitor.update(raw)
                }
                None => state.enc_monitor.transport_miss(),
            };
            let sample_us = service_timebase::now_us();
            if matches!(
                outcome.health,
                Health::Rejected(Fault::Crc) | Health::Latched(Fault::Crc)
            ) {
                diagnostics::note_enc_crc_err();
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
            let cmd_run = mode == Mode::Run && !ipc::interlock_latched();
            if cmd_run && !latched_now && matches!(outcome.health, Health::Ok) {
                state.enc_ok_frames = state.enc_ok_frames.saturating_add(1);
                if state.enc_ok_frames >= ENC_ARM_OK_FRAMES {
                    state.enc_armed = true;
                }
            } else {
                state.enc_ok_frames = 0;
                if !cmd_run {
                    state.enc_armed = false;
                }
                if latched_now && state.enc_reset_holdoff == 0 {
                    state.enc_monitor.reset();
                    state.enc_reset_holdoff = ENC_RESET_HOLDOFF_FRAMES;
                }
            }
            state.enc_reset_holdoff = state.enc_reset_holdoff.saturating_sub(1);
            let flags =
                enc_health_flag(outcome.health) | if state.enc_armed { ENC_FLAG_ARMED } else { 0 };
            ipc::publish_enc_frame(&ipc::EncFrame {
                t_us: state.enc_prev_t_us,
                theta_e_rad: state.enc_theta_e_rad,
                omega_e_rad_s: state.enc_omega_e_rad_s,
                health_flags: flags,
            });
            next_deadline += 500.micros();
            let now_mono = Mono::now();
            if now_mono >= next_deadline {
                next_deadline = now_mono + 500.micros();
            }
            Mono::delay_until(next_deadline).await;
        }
    }

    #[task(priority = 1, local = [calib_store])]
    async fn monitor(cx: monitor::Context) {
        #[cfg(feature = "hil-open-loop")]
        for sec in 1..=3u32 {
            Mono::delay(1_000.millis()).await;
            hil::report_open_loop(sec);
        }
        #[cfg(not(feature = "hil-open-loop"))]
        Mono::delay(1_000.millis()).await;
        #[cfg(feature = "hil-calib-rww")]
        calibration::request_persist();
        if let Some(outcome) = calibration::service_persist_request(cx.local.calib_store) {
            diagnostics::log_persist(&outcome);
        }
        diagnostics::report(ISR_BUDGET_CYCLES);
    }
}
