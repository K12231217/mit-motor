//! Wave 2 固件组合根：`S → F → validate_duty → CCR` 20 kHz 硬实时闭环与硬件 OVP/黑匣子。
//!
//! 安全与启动顺序：
//! 1. `emergency_moe_off()` 最早拉低 `MOE`/`CCER`/`nSLEEP`，消除上电浮空窗；
//! 2. `service_clock` (HSE 16M / PLL 170M) → `Dwt` → `Timebase` → `Pwm::init`；
//! 3. `Adc::init`（单 rank 注入组 + ADC2 规则组 `VBUS` 慢扫）→ 上电 `VBUS`
//!    合理性自检（因 `D2` 已拆）；
//! 4. `bus_comp::init_ovp(VBUS_OVP_RAW)`（`COMP6 + DAC4_CH2 → TIM1_AF1.BKCMP6E +
//!    `BDTR.BKE=1 + SYSCFG_CFGR2`）；
//! 5. 20 kHz `TIM1_UP_TIM16` 严格按
//!    `nFAULT/BIF → ADC → S(evaluate_raw) → F(FastLoop) → validate_duty → CCR` 执行；
//! 6. 自定义 `#[panic_handler]` 与 `HardFault` 直接调用 `emergency_moe_off()`，绝不维持末拍占空比。

#![deny(warnings)]
#![no_main]
#![no_std]

#[cfg(all(feature = "hil-enable-zero", feature = "hil-open-loop"))]
compile_error!("hil-enable-zero and hil-open-loop cannot be enabled together");

mod trace;

use core::panic::PanicInfo;
use core::sync::atomic::{AtomicU32, AtomicU8, Ordering};

use algorithms::joint::service_supervisor::{Supervisor, SupervisorEvent, TaskId};
use algorithms::motor::config_motor;
use algorithms::motor::config_policy as policy;
use algorithms::{
    EncoderMonitor, EncoderParams, Fault, FsmRuntime, Health, TlsGainGate, TlsGateStatus,
    TlsSampleInput, WK4310H,
};
use bsp::motor::bus_adc::{vrefbuf_csr, Adc, AdcPins, VALID_MASK_ALL};
use bsp::motor::bus_comp;
use bsp::motor::bus_encoder::{Encoder, EncoderId, EncoderPins};
use bsp::motor::bus_pwm::{emergency_moe_off, Pwm, PwmPins};
use bsp::motor::service_ccm;
use bsp::motor::service_clock;
use bsp::motor::service_dwt::Dwt;
use bsp::motor::service_timebase::{self, Timebase as ServiceTimebase};
use bsp::motor::service_trace::{Trace, TracePins};
#[cfg(not(feature = "hil-open-loop"))]
use contracts::joint::config_budget::ISR_PERIOD_US;
use contracts::joint::config_budget::{CAN_TIMEOUT_MS, ISR_BUDGET_US, SYS_CLK_HZ};
use contracts::joint::protocol_faults::FaultCode;
#[cfg(not(feature = "hil-open-loop"))]
use contracts::joint::protocol_faults::{StatusWord, SAMPLE_VALID_BIT, WINDOW_OK_BIT};
use contracts::joint::protocol_fsm::SysEvent;
use contracts::joint::protocol_snapshot::{CmdSnapshot, CmdView};
#[cfg(not(feature = "hil-open-loop"))]
use contracts::joint::protocol_snapshot::{FastSnapshot, FastView};
use contracts::motor::config_hw;
use contracts::motor::protocol_calib::{
    state_mismatch, DualWindowSettler, OffsetFault, OffsetInput, OffsetWindow, OFFSET_MID_CODE,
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

/// `calib @2` → `current @8` 的 4 word 编码器快照。
#[derive(Clone, Copy, Debug)]
struct EncFrame {
    /// 采样时刻（TIM5，1 µs）。
    t_us: u32,
    /// 电角度，弧度。
    theta_e_rad: f32,
    /// 电角速度，弧度/秒。
    omega_e_rad_s: f32,
    /// `ENC_FLAG_*` 位图。
    health_flags: u32,
}

/// 单写者 seqlock：`seq` 奇数为写者中途，读者一次判定，失败沿用上一拍。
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

    /// `calib @2` 单写发布。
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

    /// `current @8` 单次尝试；写者被冻结，`s0 == s1` 即一整拍。
    #[cfg(not(feature = "hil-open-loop"))]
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

systick_monotonic!(Mono, 1_000);

/// ISR 周期预算，单位 CPU cycles（25 µs × 170 MHz = 4250 cycles）。
const ISR_BUDGET_CYCLES: u32 = ISR_BUDGET_US * (SYS_CLK_HZ / 1_000_000);

/// `hil-open-loop` 台架参数：78.125 Hz（256 拍 = 1 整电周期）、6.2 V 幅值、3 s 自动滑行。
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

/// 1 kHz 速度差分的倒数时长，单位 1/s。
const ENC_OMEGA_DT_INV_S: f32 = 1_000.0;
/// 1 kHz 速度的一阶平滑系数：`τ = 1 ms / 0.25 = 4 ms`。
///
/// 1 kHz 单拍差分 1 count = 0.38 rad/s（机械）；4 ms 在 1 028 rpm
/// （240 Hz 电角频率）下约一个电周期，是反电势前馈可接受的上界。
const ENC_OMEGA_ALPHA: f32 = 0.25;
/// 进入闭环前必须连续看到的 `Health::Ok` 帧数（1 kHz 下 20 ms）。
const ENC_ARM_OK_FRAMES: u8 = 20;
/// 锁存后重试 `EncoderMonitor::reset` 的保持帧数（1 kHz 下 20 ms）。
const ENC_RESET_HOLDOFF_FRAMES: u16 = 20;
/// 机械零位偏移，单位 rad；电零位对齐后改为实测值。
///
/// 约定取值在一个机械周期内，使下面的归一化循环最多各走一次。
const ENC_MECH_ZERO_RAD: f32 = 0.0;
/// `current @8` 对 `calib @2` 快照做线性外推的最大时长，单位 µs。
#[cfg(not(feature = "hil-open-loop"))]
const ENC_EXTRAP_MAX_US: u32 = 5_000;
/// 下行快照抽帧除数：20 kHz / 20 = 1 kHz。
#[cfg(not(feature = "hil-open-loop"))]
const FAST_PUB_DIV: u8 = 20;

/// MIT 阻抗律的力矩/电流上限：铭牌堵转值，先于任何关节级参数生效。
const MIT_LIMITS: MitLimits = MitLimits {
    max_torque_nm: config_motor::STALL_TORQUE_NM,
    kt_nm_per_a: config_motor::KT_NM_PER_A,
    max_iq_amps: config_motor::STALL_CURRENT_A,
};
/// 位置刚度，单位 N·m/rad。
///
/// 关节刚度与零位尚未冻结，取 0 使 MIT 路径只做数值传递、不产生任何力矩；
/// 非零值必须先完成编码器零位对齐与台架签核。
const MIT_KP_NM_PER_RAD: f32 = 0.0;
/// 速度阻尼，单位 N·m·s/rad；与 [`MIT_KP_NM_PER_RAD`] 同一签核门。
const MIT_KD_NM_S_PER_RAD: f32 = 0.0;
/// MIT 目标关节角，单位 rad：保持编码器零位（尚未与电角度零位对齐）。
const MIT_THETA_DES_RAD: f32 = 0.0;

/// 编码器快照健康位：正常。
const ENC_FLAG_OK: u32 = 1;
/// 编码器快照健康位：磁场告警（角度可用，上层应降额）。
const ENC_FLAG_MAG_WARN: u32 = 2;
/// 编码器快照健康位：单帧拒绝（角度冻结在最后一帧）。
const ENC_FLAG_REJECTED: u32 = 4;
/// 编码器快照健康位：已锁存。
const ENC_FLAG_LATCHED: u32 = 8;
/// 编码器快照健康位：闭环准入（连续 Ok 且命令为 Run）。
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
/// 使能态零位自检：ISR 累加 `bridge_enabled && window_ok && all_valid` 的原始码。
static ZERO_SUM: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
static ZERO_N: AtomicU32 = AtomicU32::new(0);
/// 当前实际使用的零位码 ×1000（全 `f32` 无法原子化；monitor 读回做差）。
static ACTIVE_OFF_MILLI: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
static SAFETY_TRIPS: AtomicU32 = AtomicU32::new(0);
static PROMOTIONS: AtomicU32 = AtomicU32::new(0);
/// 零位标定失败码（`OffsetFault as u8`）；0 = 成功或未执行。
static CALIB_FAULT: AtomicU32 = AtomicU32::new(0);
/// 诊断用毛刺计数：原始码越界（仅无电机台架使能）。
static GLITCH_COUNT: AtomicU32 = AtomicU32::new(0);

/// 20 kHz ISR 最后心跳（TIM5 微秒，`current @8` 单写）。
static CURRENT_BEAT_US: AtomicU32 = AtomicU32::new(0);
/// 1 kHz 控制任务最后心跳（TIM5 微秒，`ctrl @4` 单写，`calib @2` 只读喂 `TaskId::Can`）。
static CTRL_BEAT_US: AtomicU32 = AtomicU32::new(0);
/// `calib @2` 发布的当前有效模式（含联锁 Fault），`ctrl @4` 只读。
///
/// `FsmRuntime`/`MotorState` 仍是 `calib @2` 的严格单写者（I7）；`ctrl` 不直接读状态机。
static MODE_ATOMIC: AtomicU8 = AtomicU8::new(Mode::SelfTest as u8);
/// 监督器锁存故障后置位；`current @8` 读到即走 fail-closed 关桥。
static SUPERVISOR_FAULT: AtomicU32 = AtomicU32::new(0);

/// 上行快照：`ctrl @4` 单写，`current @8` 只 `read_once`。
static CMD_SNAPSHOT: CmdSnapshot = CmdSnapshot::empty();
/// 编码器快照：`ctrl @4` 单写，`current @8` 只 `read_once`。
static ENC_SNAPSHOT: EncSnapshot = EncSnapshot::new();
/// 编码器 SPI 成功读帧计数（`ctrl @4` 单写，`monitor` 只读）。
static ENC_READ_OK: AtomicU32 = AtomicU32::new(0);
/// 编码器 CRC 错帧计数（`ctrl @4` 单写，`monitor` 只读）。
static ENC_CRC_ERR: AtomicU32 = AtomicU32::new(0);
/// 下行快照：`current @8` 单写，`monitor @1` 只 `read_retry`。
#[cfg(not(feature = "hil-open-loop"))]
static FAST_SNAPSHOT: FastSnapshot = FastSnapshot::empty();

/// `hil-open-loop`：标定闸门最近结论与 pm 增益，供 RTT 观察。
#[cfg(feature = "hil-open-loop")]
static OL_TLS_STATUS: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "hil-open-loop")]
static OL_GAIN_PPM: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
/// `hil-open-loop`：0.2–3.0 s 内逐相原始码极值（ISR 单写者）。
#[cfg(feature = "hil-open-loop")]
static OL_MIN_A: AtomicU32 = AtomicU32::new(4_095);
#[cfg(feature = "hil-open-loop")]
static OL_MIN_B: AtomicU32 = AtomicU32::new(4_095);
#[cfg(feature = "hil-open-loop")]
static OL_MIN_C: AtomicU32 = AtomicU32::new(4_095);
#[cfg(feature = "hil-open-loop")]
static OL_MAX_A: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "hil-open-loop")]
static OL_MAX_B: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "hil-open-loop")]
static OL_MAX_C: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "hil-open-loop")]
static OL_SPIKE_N: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "hil-open-loop")]
static OL_SPIKE_CNT: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "hil-open-loop")]
static OL_SPIKE_MAX_KCL: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "hil-open-loop")]
static OL_STATUS_HIST: [AtomicU32; 7] = [const { AtomicU32::new(0) }; 7];

/// 跨上下文权威跳闸联锁：`current` 与 `init` 跳闸时 `Release` 置位，
/// `calib @2` 签发 `PromotionPermit` 前 `Acquire` 检查，消除双监督器 split-brain。
static SAFETY_INTERLOCK: SafetyInterlock = SafetyInterlock::new();

/// 双缓冲活动标定库（`motor-safety` 无锁原子实现）。
static CALIB_BANK: CalibrationBank = CalibrationBank::new();

/// 20 kHz ISR → 低优先级 `calib` 任务的单写者有界无锁队列（64 槽 = 3.2 ms 缓冲）。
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

#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
#[inline(never)]
fn push_trace_and_queue(tick: u32, code: [u16; 3], status: u8, freeze_reason: Option<TripReason>) {
    // `status` 位：0..2 = 逐相窗口 A/B/C，3 = 硬件 `window_ok`，4 = `all_valid`。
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
        // 诊断毛刺只标 FROZEN，不能伪装成安全跳闸。
        flags |= if reason == TripReason::Glitch {
            FLAG_FROZEN
        } else {
            FLAG_TRIPPED
        };
    }
    trace::BLACKBOX.push(RawTraceFrame { tick, code, flags }, freeze_reason);
    // `WindowMask` 只缩窄标定准入；`safety.evaluate_raw` 的硬件窗口仍是 `window_ok`。
    CALIB_QUEUE.push(TlsSampleInput {
        code,
        window_all_three: window_ok
            && all_valid
            && matches!(mask.classify(), SampleClass::ThreeOfThree),
        reconstructed: false,
        rail_clip,
    });
}

/// 上一拍实际输出 → 本拍标定采样窗位图。
///
/// `Duty::Coast` 六路全关、三相高阻，低边采样窗全部无效；`Duty::Pwm` 按
/// [`policy::TLS_CAL_D_MAX`] 判窗。
#[inline]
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

#[cfg(not(feature = "hil-open-loop"))]
#[inline]
fn finite_or_zero(x: f32) -> f32 {
    if x.is_finite() {
        x
    } else {
        0.0
    }
}

/// 安全跳闸原因 → 线上故障码（状态字 bit16–23）。
///
/// `Glitch` 只是诊断冻结，不产生故障码；其余按物理成因归并到既有 [`FaultCode`]。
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

/// LSB → 毫 LSB 的整数化，避免 `f32` 直接进 RTT 解析。
#[inline]
fn milli(x: f32) -> i32 {
    let scaled = x * 1_000.0;
    if scaled >= 0.0 {
        (scaled + 0.5) as i32
    } else {
        (scaled - 0.5) as i32
    }
}

/// 记录当前实际使用的零位码（供 `zero_chk` 自检做差）。
#[inline]
fn store_active_offset(off: [f32; 3]) {
    for (i, v) in off.iter().enumerate() {
        ACTIVE_OFF_MILLI[i].store(milli(*v) as u32, Ordering::Relaxed);
    }
}

/// `hil-open-loop`：把三相相对增益换算成 ppm 后发布给 RTT。
#[cfg(feature = "hil-open-loop")]
#[inline]
fn store_gain_ppm(gain: [f32; 3]) {
    for (slot, g) in OL_GAIN_PPM.iter().zip(gain) {
        slot.store((g * 1_000_000.0) as u32, Ordering::Relaxed);
    }
}

/// `hil-open-loop`：ISR 单写者更新逐相原始码极值。
#[cfg(feature = "hil-open-loop")]
#[inline]
fn track_open_loop_extremes(code: [u16; 3]) {
    let mins = [&OL_MIN_A, &OL_MIN_B, &OL_MIN_C];
    let maxs = [&OL_MAX_A, &OL_MAX_B, &OL_MAX_C];
    for (i, c) in code.iter().enumerate() {
        let v = u32::from(*c);
        if v < mins[i].load(Ordering::Relaxed) {
            mins[i].store(v, Ordering::Relaxed);
        }
        if v > maxs[i].load(Ordering::Relaxed) {
            maxs[i].store(v, Ordering::Relaxed);
        }
    }
}

/// 跳闸并锁存唯一权威监督器，同时置位跨上下文联锁。
///
/// 仅在 `Armed → Tripped/Latched` 的真实跃迁上增加 `SAFETY_TRIPS`；后续每拍重复
/// 调用只保持锁存，不会把 50 µs 周期累加成虚假计数。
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
    // 先关中断：否则 TIM1_UP_TIM16 会继续唤醒 wfi 并覆盖 SRAM2 故障现场。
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

#[app(device = embassy_stm32::pac, peripherals = false, dispatchers = [SPI2, SPI3, SPI4])]
mod app {
    use super::*;

    /// 20 kHz 快环私有状态：严格单写者，零共享锁。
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
        /// 本拍三相原始码；快照发布与电流归算共用。
        #[cfg(not(feature = "hil-open-loop"))]
        last_code: [u16; 3],
        /// 本拍母线原始码。
        #[cfg(not(feature = "hil-open-loop"))]
        last_vbus_raw: u16,
        /// 本拍硬件采样窗口判据。
        #[cfg(not(feature = "hil-open-loop"))]
        last_window_ok: bool,
        /// 本拍三路样本全部有效。
        #[cfg(not(feature = "hil-open-loop"))]
        last_all_valid: bool,
        /// 上一拍实际写入 CCR 的输出；桥未使能/故障时保持中性 0.5。
        last_duty: Duty,
        /// 本拍采样窗位图，取自上一拍 `last_duty`；只用于 trace 与标定准入。
        window_mask: WindowMask,
        /// 活动标定快照的零拷贝落点；只有 `sync_calibration` 写。
        cal_snapshot: ActiveCalibration,
        /// 最近一次编码器快照（`calib @2` 发布）。
        #[cfg(not(feature = "hil-open-loop"))]
        enc_frame: EncFrame,
        /// 是否已收到过编码器快照。
        #[cfg(not(feature = "hil-open-loop"))]
        enc_have: bool,
        /// 外推后的本拍电角度，单位 rad。
        #[cfg(not(feature = "hil-open-loop"))]
        enc_theta_e: f32,
        /// 本拍电角速度，单位 rad/s（快照值，不额外外推）。
        #[cfg(not(feature = "hil-open-loop"))]
        enc_omega_e: f32,
        /// 下行快照抽帧计数器（0..`FAST_PUB_DIV`）。
        #[cfg(not(feature = "hil-open-loop"))]
        fast_pub_ticks: u8,
        /// 上一拍完整 DWT 周期（含其快照发布成本）。
        #[cfg(not(feature = "hil-open-loop"))]
        last_elapsed: u32,
        /// 本拍 dq 观测电流，单位 A；未跑电流环时为 0。
        #[cfg(not(feature = "hil-open-loop"))]
        fast_i_dq: [f32; 2],
        /// 下行快照的 ISR 私有暂存；避免 64 B 视图占用中断栈。
        #[cfg(not(feature = "hil-open-loop"))]
        pending_view: FastView,
        /// 最近一次读到的上行命令快照。
        #[cfg(not(feature = "hil-open-loop"))]
        cmd: CmdView,
        /// 是否已读到过一帧上行命令。
        #[cfg(not(feature = "hil-open-loop"))]
        cmd_seen: bool,
        /// 命令 TTL 内且模式为 `Run`（未过编码器健康门）。
        #[cfg(not(feature = "hil-open-loop"))]
        cmd_run: bool,
        /// 编码器健康门通过、真正走闭环电流环。
        #[cfg(not(feature = "hil-open-loop"))]
        closed_loop: bool,
        /// `hil-open-loop`：开环转动累加拍数。
        #[cfg(feature = "hil-open-loop")]
        ol_tick: u32,
        /// `hil-open-loop`：当前开环电角度，单位 rad。
        #[cfg(feature = "hil-open-loop")]
        ol_theta_rad: f32,
    }

    #[shared]
    struct Shared {}

    /// 零位标定等待上限：驱动唤醒 + 两窗中位数收敛的硬上限。
    const CALIB_TIMEOUT_US: u32 = 1_500_000;
    /// 一个 128 拍窗口（6.4 ms）允许的最大机械转角（14 bit 计数，对应约 0.5 rpm × 20 ms）。
    const CALIB_STILL_COUNTS: u16 = 4;
    /// 0.5 rpm 对应的 14 bit 计数率（16384 × 0.5 / 60 ≈ 136.5 counts/s）。
    const CALIB_STILL_COUNTS_PER_SEC: u16 = 136;
    /// 收敛后用于运行态零位的稳态样本数（4096 × 50 µs ≈ 205 ms）。
    const CALIB_FINAL_SAMPLES: u32 = 4096;

    /// MT6701 原始 24 bit 帧 → 14 bit 角度（`D[13:0] = word[23:10]`）。
    ///
    /// 复用 `service_encoder::frame::parse`：CRC-6 失败或 `Mg[3]`（角度无效）都必须拒绝，
    /// 绝不把打包位当角度。
    fn encoder_angle(raw: Option<[u8; 3]>) -> Option<u16> {
        let frame = algorithms::parse(raw?).ok()?;
        if frame.is_locked() {
            return None;
        }
        Some(frame.angle_raw)
    }

    /// 两角度的环形差（0..8192）。
    fn angle_delta(a: u16, b: u16) -> u16 {
        let d = (i32::from(a) - i32::from(b)).rem_euclid(16_384) as u16;
        d.min(16_384 - d)
    }

    /// 全零编码器快照模板。
    #[cfg(not(feature = "hil-open-loop"))]
    const ENC_FRAME_ZERO: EncFrame = EncFrame {
        t_us: 0,
        theta_e_rad: 0.0,
        omega_e_rad_s: 0.0,
        health_flags: 0,
    };

    /// 全零下行快照模板：`FastView` 没有 `Default`，ISR 私有暂存用它初始化。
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

    /// 冷启动命令快照：待机模式、零目标、TTL 0（用默认 `CAN_TIMEOUT_MS`）。
    #[cfg(not(feature = "hil-open-loop"))]
    const CMD_NEUTRAL: CmdView = CmdView {
        t_us: 0,
        i_dq_amps: [0.0; 2],
        mode: Mode::Standby as u8,
        seq: 0,
        flags: 0,
        rsvd0: 0,
        ttl_ms: 0,
        bench_phase: 0xFF,
        bench_amps_10ma: 0,
    };

    /// `calib @2` 健康度 → 快照位图。
    fn enc_health_flag(health: Health) -> u32 {
        match health {
            Health::Ok => ENC_FLAG_OK,
            Health::MagWarn { .. } => ENC_FLAG_MAG_WARN,
            Health::Rejected(_) => ENC_FLAG_REJECTED,
            Health::Latched(_) => ENC_FLAG_LATCHED,
        }
    }

    /// `current @8` 只读编码器快照并做线性外推：无 SPI、无速度计算、无 MIT。
    ///
    /// 读不到快照沿用上一拍；外推时长限幅到 [`ENC_EXTRAP_MAX_US`]。闭环硬失败
    /// 只认快照的 `ENC_FLAG_LATCHED`，单帧拒绝/弱场由 `ctrl @4` 的
    /// `EncoderMonitor` 窗口自行升级。
    #[cfg(not(feature = "hil-open-loop"))]
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(never)]
    fn update_encoder_view(current: &mut CurrentState, now_us: u32) {
        if let Some(frame) = ENC_SNAPSHOT.read_once() {
            current.enc_frame = frame;
            current.enc_have = true;
        }
        if !current.enc_have {
            current.enc_theta_e = 0.0;
            current.enc_omega_e = 0.0;
            return;
        }
        let frame = current.enc_frame;
        let raw_age_us = now_us.wrapping_sub(frame.t_us);
        let stale = raw_age_us > ENC_EXTRAP_MAX_US;
        let age_us = if stale { ENC_EXTRAP_MAX_US } else { raw_age_us };
        let dt_s = (age_us as f32) * 1e-6;
        let mut theta = finite_or_zero(frame.theta_e_rad + frame.omega_e_rad_s * dt_s);
        while theta >= core::f32::consts::TAU {
            theta -= core::f32::consts::TAU;
        }
        while theta < 0.0 {
            theta += core::f32::consts::TAU;
        }
        current.enc_theta_e = theta;
        current.enc_omega_e = frame.omega_e_rad_s;

        let latched = frame.health_flags & ENC_FLAG_LATCHED != 0;
        let armed = frame.health_flags & ENC_FLAG_ARMED != 0;
        if current.closed_loop {
            if latched || stale {
                current.pwm.coast();
                current.bridge_enabled = false;
                current.closed_loop = false;
                latch_trip(&mut current.safety, TripReason::EncoderLoss);
            } else if !current.cmd_run || !armed {
                current.closed_loop = false;
            }
        } else if current.cmd_run && armed && !latched && !stale {
            current.closed_loop = true;
        }
    }

    /// 读上行命令快照并判定命令窗口：TTL 内且模式为 `Run`。
    ///
    /// 读者是 prio 8，写者 `ctrl @4` 被冻结，`read_once` 一次判定即可；`seq` 为奇
    /// （写者冻在发布中途）时沿用上一拍命令，TTL 继续消耗。
    #[cfg(not(feature = "hil-open-loop"))]
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(never)]
    fn update_command(current: &mut CurrentState, now_us: u32) {
        if let Some(cmd) = CMD_SNAPSHOT.read_once() {
            current.cmd = cmd;
            current.cmd_seen = true;
        }
        let cmd = current.cmd;
        let ttl_ms = if cmd.ttl_ms == 0 {
            CAN_TIMEOUT_MS
        } else {
            cmd.ttl_ms
        };
        let age_us = now_us.wrapping_sub(cmd.t_us as u32);
        current.cmd_run = current.cmd_seen
            && age_us <= u32::from(ttl_ms) * 1_000
            && cmd.mode == Mode::Run.as_u8();
    }

    /// 闭环 dq 目标：`calib @2` 已把 MIT 合成的 q 电流写进命令快照。
    #[cfg(not(feature = "hil-open-loop"))]
    #[inline]
    fn closed_loop_target(current: &CurrentState) -> DqTarget {
        if !current.closed_loop {
            return DqTarget {
                d_amps: 0.0,
                q_amps: 0.0,
            };
        }
        let [d_cmd, q_cmd] = current.cmd.i_dq_amps;
        DqTarget {
            d_amps: finite_or_zero(d_cmd),
            q_amps: finite_or_zero(q_cmd),
        }
    }

    /// 本拍状态字：模式取闭环门，故障码取安全监督器首个原因。
    #[cfg(not(feature = "hil-open-loop"))]
    fn status_word(current: &CurrentState, window_ok: bool, all_valid: bool) -> StatusWord {
        let mode = if current.closed_loop {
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

    /// 20 kHz 电流环一拍：编码器角度/速度 + 快照目标 → `FastLoop`。
    ///
    /// `frame` 是 ISR 在 ADC 注入转换窗里预算好的同拍 `sin_cos(theta_e)`；
    /// 缺失时（非 Armed）退回 `sin_cos` 现算，数学结果逐位一致。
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
                let (sin, cos) = sin_cos(current.enc_theta_e);
                SinCos { sin, cos }
            }
        };
        match current.fast.step_with_frame(
            FastInput {
                code,
                theta_e_rad: current.enc_theta_e,
                omega_e_rad_s: current.enc_omega_e,
                target,
                vbus_v: safe_vbus,
                inv_vbus: 1.0 / safe_vbus,
                dt_s: (ISR_PERIOD_US as f32) * 1e-6,
            },
            frame,
        ) {
            Some(out) => {
                current.fast_i_dq = [out.i_dq.d_amps, out.i_dq.q_amps];
                Duty::Pwm {
                    a: out.duty[0],
                    b: out.duty[1],
                    c: out.duty[2],
                }
            }
            None => {
                current.fast_i_dq = [0.0; 2];
                Duty::Coast
            }
        }
    }

    /// 1 kHz 抽帧发布下行快照；返回后 ISR 再测最终 DWT，发布成本计入 `elapsed`。
    #[cfg(not(feature = "hil-open-loop"))]
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(never)]
    fn maybe_publish_fast(current: &mut CurrentState, now_us: u32) {
        if current.fast_pub_ticks == 0 {
            fill_fast_view(current, now_us, current.last_elapsed);
            FAST_SNAPSHOT.write(&current.pending_view);
            current.fast_pub_ticks = FAST_PUB_DIV - 1;
        } else {
            current.fast_pub_ticks -= 1;
        }
    }

    /// 把本拍状态写入 ISR 私有暂存视图；`FastSnapshot::write` 只读这块静态缓冲。
    ///
    /// 视图不放栈：64 B 结构若在中断帧里，会和 `FastSnapshot::write` 的 56 B
    /// 帧叠加，把最坏累计栈深顶到 256 B。
    #[cfg(not(feature = "hil-open-loop"))]
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(never)]
    fn fill_fast_view(current: &mut CurrentState, now_us: u32, cycles: u32) {
        let phase = currents(&current.fast.sense(), current.last_code);
        let [i_d, i_q] = current.fast_i_dq;
        let [da, db, dc] = match current.last_duty {
            Duty::Coast => [0.0; 3],
            Duty::Pwm { a, b, c } => [a.get().to_ratio(), b.get().to_ratio(), c.get().to_ratio()],
        };
        let word = status_word(current, current.last_window_ok, current.last_all_valid);
        let margin_permille = if current.last_window_ok { 1_000 } else { 0 };
        let view = &mut current.pending_view;
        view.t_us = u64::from(now_us);
        view.i_abc_amps = [phase.a_amps, phase.b_amps, phase.c_amps];
        view.i_dq_amps = [i_d, i_q];
        view.duty_norm = [da, db, dc];
        view.theta_e_rad = current.enc_theta_e;
        view.vbus_v = f32::from(current.last_vbus_raw) * config_hw::VBUS_MV_PER_LSB * 0.001;
        view.isr_cycles = cycles;
        view.state = word.raw();
        view.margin_permille = margin_permille;
        view.dropped = CALIB_QUEUE.dropped() as u16;
        view.seq_hint = current.last_tick;
    }

    /// `ctrl @4` 的私有状态：SPI1 唯一所有者、帧判据、速度与 MIT 外环。
    ///
    /// 从 `calib @2` 拆出后，256 点 TLS SVD 再阻塞也不会让编码器停读；
    /// `ENC_SNAPSHOT`/`CMD_SNAPSHOT` 仍是本任务单写。
    struct CtrlState {
        encoder: Encoder,
        enc_monitor: EncoderMonitor,
        enc_prev_theta: Option<f32>,
        enc_omega_mech: f32,
        enc_ok_frames: u8,
        enc_reset_holdoff: u16,
        enc_armed: bool,
        cmd_seq: u8,
    }

    #[local]
    struct Local {
        current: CurrentState,
        tls_gate: TlsGainGate,
        promo_gen: u32,
        /// 状态机单写者：上电自检结论与监督器故障都只经 `apply` 进入。
        fsm: FsmRuntime,
        /// 心跳与命令超时监督：本任务每毫秒轮询一次。
        supervisor: Supervisor,
        /// 上电自检结论；`None` = 全部通过。只在上电后消费一次。
        boot_fault: Option<FaultCode>,
        /// SPI1 总线唯一所有者；`ctrl @4` 在 1 kHz 读取。
        ctrl: CtrlState,
        _timebase: ServiceTimebase,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        // 0. 上电第一条指令立即硬关桥，消除任何冷启动浮空窗。
        emergency_moe_off();

        // 0b. 20 kHz 快环代码/常量链接在 CCM-SRAM（VMA 0x1000_0000，LMA 在 FLASH）。
        //     cortex-m-rt 不初始化 `.ccmram`；必须在任何 `.ccmram` 符号被调用之前、
        //     且在 `enable_update_irq()` 之前完成 LMA→VMA 搬运。
        service_ccm::init_ccmram();

        // 复位原因必须在任何 RCC 写操作前一次性捕获并清除：欠压复位时 SRAM2 不可信。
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

        // 1. 立即初始化 PWM（nSLEEP=0, MOE=0, AOE=0），在编码器与任何延时之前钉死安全电平。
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

        // 2. 初始化 ADC（三路单 rank 注入组 + ADC2 规则组 VBUS 慢扫）。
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

        // 3. 启动 VBUS 合理性自检（实物 D2 已拆，防止分压悬空/过压带病上电）。
        let vbus_boot = adc.read_vbus_blocking().unwrap_or(4_095);
        LAST_VBUS_RAW.store(u32::from(vbus_boot), Ordering::Relaxed);
        let vbus_plausible = vbus_boot < policy::VBUS_OVP_RAW;
        if !vbus_plausible {
            OVP_TRIPPED.store(1, Ordering::Relaxed);
            defmt::error!(
                "vbus_boot_fault raw={=u16} ovp_raw={=u16}",
                vbus_boot,
                policy::VBUS_OVP_RAW
            );
        }

        // 4. 武装片上硬件过压 Break：COMP6(PB11) + DAC4_CH2 → TIM1_AF1.BKCMP6E +
        //    BKE=1 + SYSCFG_CFGR2。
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

        // 5. 初始化编码器（含 PB4 MISO 内部上拉）并探活。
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

        // 6. 初始化示波器 DAC1（PA4/PA5）。必须早于任何零位采样：DAC1 打开会让三路
        //    零流中点整体上移，只有让 nSLEEP=0 基线、唤醒后 boot 零偏与使能态零位
        //    都经历同一 DAC 状态，`state_mismatch` 的比较才有物理意义。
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

        // 7. nSLEEP=0 / MOE=0（驱动休眠）真实安全关断基线：32 拍均值四舍五入到整数 LSB。
        //    这是 `state_mismatch` 的唯一可信 safe_off；唤醒后的 boot_offset 已含驱动下拉，
        //    拿来当 safe_off 会在健康板上误跳闸。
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
            Some([
                ((sleep_sum[0] + half) / sleep_count) as i16 - OFFSET_MID_CODE,
                ((sleep_sum[1] + half) / sleep_count) as i16 - OFFSET_MID_CODE,
                ((sleep_sum[2] + half) / sleep_count) as i16 - OFFSET_MID_CODE,
            ])
        } else {
            None
        };

        // 8. 唤醒驱动并采集 32 拍零偏（保持 MOE=0）。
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
            [
                (sum[0] as f32) * inv,
                (sum[1] as f32) * inv,
                (sum[2] as f32) * inv,
            ]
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

        // 使能态零位：DAC1 已在本函数前段打开，三次采样（sleep/boot/enable）处于同一
        // 模拟状态。使能后按“六项门控 + 中位数 + 双窗收敛 + nSLEEP=0 基线一致性”重标：
        // 任意一项失败即关桥并锁存 `CalInvalid`（fail-closed），绝不带错误零位进闭环。
        let mut zero_offset = boot_offset;
        let mut calib_fault: Option<OffsetFault> = None;
        if bridge_enabled {
            #[cfg(feature = "hil-open-loop")]
            cortex_m::asm::delay(8_500_000);
            // 无磁铁台架（hil-enable-zero / hil-open-loop）没有可用的机械速度，静止判据
            // 由编译特性豁免；生产构型必须在接入 MT6701 速度估计后才允许使能态标定。
            let bench_no_magnet = cfg!(any(feature = "hil-enable-zero", feature = "hil-open-loop"));
            let mut win = OffsetWindow::new();
            let mut settler = DualWindowSettler::new();
            let mut settled_med: Option<[i16; 3]> = None;
            // 判定用中位数；运行态零位用稳态窗口的均值（与 zero_chk 统计口径一致）。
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
                        vbus_ok: s.vbus_raw > 0
                            && u32::from(s.vbus_raw) < u32::from(policy::VBUS_OVP_RAW),
                        // 逐拍用窗首角度占位；真正的静止判据在窗末统一核验。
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
                                // 使能态中位数若仍贴着 nSLEEP=0 基线，说明 MOE=1 但没有
                                // 预期驱动下拉（VM 未上电/驱动未真正唤醒）。立即 fail-closed，
                                // 不浪费 4096 拍累加，也不覆盖 zero_offset。
                                if sleep_offset_lsb
                                    .is_none_or(|sleep| state_mismatch(settled, sleep))
                                {
                                    calib_fault = Some(OffsetFault::StateMismatch);
                                    break;
                                }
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
                    // 0.5 rpm 对应的 14 bit 计数上限，按窗口实际时长缩放；+2 抵消量化。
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
                    final_mean = Some([
                        (acc[0] as f32) * inv - f32::from(OFFSET_MID_CODE),
                        (acc[1] as f32) * inv - f32::from(OFFSET_MID_CODE),
                        (acc[2] as f32) * inv - f32::from(OFFSET_MID_CODE),
                    ]);
                }
            }
            if calib_fault.is_none() {
                if let Some(mean) = final_mean {
                    zero_offset = [
                        f32::from(OFFSET_MID_CODE) + mean[0],
                        f32::from(OFFSET_MID_CODE) + mean[1],
                        f32::from(OFFSET_MID_CODE) + mean[2],
                    ];
                } else if let Some(med) = settled_med {
                    zero_offset = [
                        f32::from(OFFSET_MID_CODE) + f32::from(med[0]),
                        f32::from(OFFSET_MID_CODE) + f32::from(med[1]),
                        f32::from(OFFSET_MID_CODE) + f32::from(med[2]),
                    ];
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

        let mut sense = SenseParams::nominal();
        sense.offset_code = zero_offset;
        store_active_offset(zero_offset);
        let Some(fast) = FastLoop::new(sense, WK4310H, policy::CURRENT_BW_RAD_S) else {
            emergency_moe_off();
            defmt::error!("fast loop init failed");
            loop {
                cortex_m::asm::wfi();
            }
        };

        // 唯一权威监督器：上电自检失败与硬件 Break 都必须在这里锁存并联锁发布。
        let mut safety = SafetySupervisor::with_boot_offset(zero_offset);
        if !vbus_plausible {
            latch_trip(&mut safety, TripReason::OverVoltage);
        }
        if comp.bif {
            latch_trip(&mut safety, TripReason::Comp6Break);
        }
        if let Some(fault) = calib_fault {
            CALIB_FAULT.store(u32::from(fault as u8), Ordering::Relaxed);
            latch_trip(&mut safety, TripReason::CalInvalid);
        }

        // 心跳必须在 `calib`/`ctrl` 首次运行前播种：否则冷启动首拍读到 0，
        // 260 ms 零位标定后的 now 会立刻判成 TaskStalled(Current/Can)。spawn 只把
        // 任务置 pending，init 返回后才真正运行，因此这里取 TIM5 即可。
        let boot_beat = service_timebase::now_us();
        CURRENT_BEAT_US.store(boot_beat, Ordering::Release);
        CTRL_BEAT_US.store(boot_beat, Ordering::Release);

        let _ = calib::spawn();
        let _ = ctrl::spawn();
        let _ = monitor::spawn();
        defmt::info!("current=go (20 kHz TIM1_UP, Wave 2 S->F->validate_duty->CCR)");

        // 上电自检结论：任一锁存故障都让状态机停在 `Fault`，而不是以 `Idle` 继续接命令。
        let boot_fault = if calib_fault.is_some() {
            Some(FaultCode::CalibLatched)
        } else if !vbus_plausible || comp.bif {
            Some(FaultCode::OverVoltage)
        } else if !wake_ok {
            Some(FaultCode::NfaultPin)
        } else {
            None
        };

        // 最后一个硬件步骤：所有上电 ADC 零位标定完成后才打开 20 kHz 更新中断。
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
                    active_gen: 0,
                    max_cycles: 0,
                    bridge_enabled,
                    driver_awake: wake_ok,
                    last_tick: 0,
                    #[cfg(not(feature = "hil-open-loop"))]
                    last_code: [0; 3],
                    #[cfg(not(feature = "hil-open-loop"))]
                    last_vbus_raw: 0,
                    #[cfg(not(feature = "hil-open-loop"))]
                    last_window_ok: false,
                    #[cfg(not(feature = "hil-open-loop"))]
                    last_all_valid: false,
                    last_duty: Duty::Coast,
                    window_mask: WindowMask { valid: [false; 3] },
                    cal_snapshot: ActiveCalibration::default(),
                    #[cfg(not(feature = "hil-open-loop"))]
                    enc_frame: ENC_FRAME_ZERO,
                    #[cfg(not(feature = "hil-open-loop"))]
                    enc_have: false,
                    #[cfg(not(feature = "hil-open-loop"))]
                    enc_theta_e: 0.0,
                    #[cfg(not(feature = "hil-open-loop"))]
                    enc_omega_e: 0.0,
                    #[cfg(not(feature = "hil-open-loop"))]
                    fast_pub_ticks: 0,
                    #[cfg(not(feature = "hil-open-loop"))]
                    last_elapsed: 0,
                    #[cfg(not(feature = "hil-open-loop"))]
                    fast_i_dq: [0.0; 2],
                    #[cfg(not(feature = "hil-open-loop"))]
                    pending_view: FAST_VIEW_ZERO,
                    #[cfg(not(feature = "hil-open-loop"))]
                    cmd: CMD_NEUTRAL,
                    #[cfg(not(feature = "hil-open-loop"))]
                    cmd_seen: false,
                    #[cfg(not(feature = "hil-open-loop"))]
                    cmd_run: false,
                    #[cfg(not(feature = "hil-open-loop"))]
                    closed_loop: false,
                    #[cfg(feature = "hil-open-loop")]
                    ol_tick: 0,
                    #[cfg(feature = "hil-open-loop")]
                    ol_theta_rad: 0.0,
                },
                tls_gate: TlsGainGate::new_with_offset(zero_offset),
                promo_gen: 0,
                fsm: FsmRuntime::new(false),
                supervisor: Supervisor::new(boot_beat),
                boot_fault,
                ctrl: CtrlState {
                    encoder,
                    enc_monitor: EncoderMonitor::new(EncoderParams::default()),
                    enc_prev_theta: None,
                    enc_omega_mech: 0.0,
                    enc_ok_frames: 0,
                    enc_reset_holdoff: 0,
                    enc_armed: false,
                    cmd_seq: 0,
                },
                _timebase: timebase,
            },
        )
    }

    /// 20 kHz 硬实时电流任务：严格按 `nFAULT/BIF → ADC → S → F → validate_duty → CCR` 执行。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[task(binds = TIM1_UP_TIM16, priority = 8, local = [current])]
    fn current(cx: current::Context) {
        // rc_w0 直写只清 UIF；读改写会与硬件 COMP6 Break 置 BIF 竞争，可能把 BIF 的
        // 1 读回后写 0，静默丢掉硬件过压证据。
        TIM1_REGS.sr().write(|w| w.0 = !1);
        let current = cx.local.current;
        let start = current.dwt.now_cycles();
        let now_us = service_timebase::now_us();
        CURRENT_BEAT_US.store(now_us, Ordering::Relaxed);
        current.trace.sync_loop_high();
        ISR_COUNT.fetch_add(1, Ordering::Relaxed);

        // 1. 运行期硬件故障门（nFAULT / COMP6 Break）。
        if current.pwm.break_tripped() {
            current.pwm.coast();
            current.bridge_enabled = false;
            OVP_TRIPPED.store(1, Ordering::Relaxed);
            latch_trip(&mut current.safety, TripReason::Comp6Break);
        } else if current.driver_awake && current.pwm.nfault_low() {
            current.pwm.coast();
            current.bridge_enabled = false;
            latch_trip(&mut current.safety, TripReason::NfaultPin);
        }

        // 1b. 监督器在 `calib @2` 锁存任务停摆后置位；本拍关桥并锁存。
        if SUPERVISOR_FAULT.load(Ordering::Relaxed) != 0 {
            current.pwm.coast();
            current.bridge_enabled = false;
            latch_trip(&mut current.safety, TripReason::Watchdog);
        }

        // 2. 利用 ADC1/2/3 硬件转换窗（3.48 µs = 592 cycles）并行执行命令快照与 SPI1 读角，
        //    避免 CPU 串行干等 ADC JEOC 后再干等 SPI；仅 Armed 态运行，硬件故障门仍在最前。
        #[cfg(not(feature = "hil-open-loop"))]
        if current.safety.state() == SafetyState::Armed {
            update_command(current, now_us);
            update_encoder_view(current, now_us);
        }

        // 2a. 把 `sin_cos(theta_e)` 藏进 ADC 硬件转换窗（3.48 µs = 592 cycles）：
        //     必须在下面 `take_sample()` 串行等 JEOS 之前算完，Park/逆 Park 复用。
        #[cfg(not(feature = "hil-open-loop"))]
        let fast_frame = if current.safety.state() == SafetyState::Armed {
            let (sin, cos) = sin_cos(current.enc_theta_e);
            Some(SinCos { sin, cos })
        } else {
            None
        };

        // 2b. 本拍采样窗分类取自上一拍实际输出；它只缩窄标定准入与 trace 位图，
        //     不参与 `safety.evaluate_raw` 的硬件窗口判据。
        current.window_mask = calibration_window_mask(current.last_duty);
        current.last_duty = Duty::Coast;

        match current.adc.take_sample() {
            Err(_) => {
                ADC_ERRORS.fetch_add(1, Ordering::Relaxed);
                current.pwm.coast();
                current.bridge_enabled = false;
                latch_trip(&mut current.safety, TripReason::AdcTimeout);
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

                // 慢扫 VBUS 软件复核（独立于 COMP6 的第二道防线）。
                if policy::VBUS_OVP_ENABLED && sample.vbus_raw >= policy::VBUS_OVP_RAW {
                    current.pwm.coast();
                    current.bridge_enabled = false;
                    OVP_TRIPPED.store(1, Ordering::Relaxed);
                    latch_trip(&mut current.safety, TripReason::OverVoltage);
                }

                let all_valid = sample.valid_mask == VALID_MASK_ALL;
                #[cfg(not(feature = "hil-open-loop"))]
                {
                    current.last_code = sample.raw.code;
                    current.last_vbus_raw = sample.vbus_raw;
                    current.last_window_ok = sample.window_ok;
                    current.last_all_valid = all_valid;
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
                    current.pwm.coast();
                    current.bridge_enabled = false;
                    let _ = current.safety.latch();
                    SAFETY_INTERLOCK.latch();
                    // 示波器触发标记：跳闸当拍拉高 PB7（TP_SYNC_FREEZE）并把 DAC1_OUT2
                    // 推到满码。毛刺到跳闸只隔几 µs，预触发窗口能把模拟波形一起抓下来。
                    current.trace.freeze();
                    if was_armed {
                        SAFETY_TRIPS.fetch_add(1, Ordering::Relaxed);
                    }
                } else {
                    // 3. 同步活动标定快照。
                    sync_calibration(current);
                    // 4. 控制面 F → validate_duty → CCR。
                    // `hil-enable-zero` 必须保持 50% 共导零矢量：空载电流环只会对采样偏置
                    // 积分，把零矢量跑成大电压矢量后三相采样窗作废。
                    // `hil-open-loop` 不闭环：25 Hz / 5 V 电压矢量，3 s 后自动 Coast。
                    let duty = if current.bridge_enabled {
                        if cfg!(feature = "hil-enable-zero") {
                            Duty::zero_modulation()
                        } else {
                            #[cfg(feature = "hil-open-loop")]
                            {
                                if current.ol_tick >= OL_STOP_TICK {
                                    current.pwm.coast();
                                    current.bridge_enabled = false;
                                    Duty::Coast
                                } else {
                                    let v_mag = if current.ol_tick >= OL_RAMP_TICKS {
                                        OL_V_TARGET_V
                                    } else {
                                        OL_V_TARGET_V * (current.ol_tick as f32)
                                            / (OL_RAMP_TICKS as f32)
                                    };
                                    current.ol_theta_rad += OL_DTHETA_RAD;
                                    if current.ol_theta_rad >= core::f32::consts::TAU {
                                        current.ol_theta_rad -= core::f32::consts::TAU;
                                    }
                                    let vbus_v = f32::from(sample.vbus_raw)
                                        * config_hw::VBUS_MV_PER_LSB
                                        * 0.001;
                                    let vbus_v = if vbus_v < 1.0 { 1.0 } else { vbus_v };
                                    let ab = inverse_park(v_mag, 0.0, current.ol_theta_rad);
                                    let duty = match normalize_volts_with_inv(
                                        ab.alpha_v,
                                        ab.beta_v,
                                        1.0 / vbus_v,
                                    ) {
                                        Some((alpha, beta)) => {
                                            let [a, b, c] = space_vector_pwm(alpha, beta);
                                            Duty::Pwm { a, b, c }
                                        }
                                        None => Duty::Coast,
                                    };
                                    current.ol_tick = current.ol_tick.wrapping_add(1);
                                    if current.ol_tick >= OL_RAMP_TICKS
                                        && current.ol_tick < OL_STOP_TICK
                                    {
                                        track_open_loop_extremes(sample.raw.code);
                                    }
                                    if current.ol_tick == OL_FREEZE_TICK {
                                        ol_freeze = Some(TripReason::Glitch);
                                    }
                                    // 统计全 2.8 s（56 000 拍）内三相共模尖峰频次、最大幅值及当拍 TIM1_CNT/DIR。
                                    let kcl_lsb = (i32::from(sample.raw.code[0]) - 2040)
                                        + (i32::from(sample.raw.code[1]) - 2040)
                                        + (i32::from(sample.raw.code[2]) - 2040);
                                    if current.ol_tick >= OL_RAMP_TICKS
                                        && current.ol_tick < OL_STOP_TICK
                                        && kcl_lsb > 45
                                    {
                                        let prev_n = OL_SPIKE_N.fetch_add(1, Ordering::Relaxed);
                                        if prev_n == 0 {
                                            let dir = u32::from(TIM1_REGS.cr1().read().dir() as u8);
                                            OL_SPIKE_CNT.store(
                                                (dir << 16) | u32::from(sample.tim1_cnt),
                                                Ordering::Relaxed,
                                            );
                                        }
                                        let cur_kcl = kcl_lsb as u32;
                                        if cur_kcl > OL_SPIKE_MAX_KCL.load(Ordering::Relaxed) {
                                            OL_SPIKE_MAX_KCL.store(cur_kcl, Ordering::Relaxed);
                                        }
                                        current.trace.freeze();
                                    }
                                    duty
                                }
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

                // 4b. 诊断毛刺锁存：无电机台架下原始码越过 ±140 LSB 时冻结黑匣子留证，
                //     不改变安全状态、不关桥。真实电机工况会常态越界，故仅在台架特性下启用。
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

                // 5. 写入 SRAM2 12 B 黑匣子与低优先级 TLS 标定队列。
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

        // 按 1 kHz（每 20 拍）抽帧发布下行快照，且计入真实 DWT 周期，不藏在 elapsed 之后。
        #[cfg(not(feature = "hil-open-loop"))]
        maybe_publish_fast(current, now_us);
        current.trace.sync_loop_low();
        let elapsed = current.dwt.now_cycles().wrapping_sub(start);
        #[cfg(not(feature = "hil-open-loop"))]
        {
            current.last_elapsed = elapsed;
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

    /// 把新发布的活动标定快照写入快环；仅 generation 变化时读 32 B 双缓冲。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(never)]
    fn sync_calibration(current: &mut CurrentState) {
        if CALIB_BANK.snapshot_if_newer_into(current.active_gen, &mut current.cal_snapshot) {
            current.active_gen = current.cal_snapshot.generation;
            current.fast.set_calibration(&current.cal_snapshot);
            store_active_offset(current.cal_snapshot.offset_lsb);
        }
    }

    /// `validate_duty → CCR`；返回本拍是否跳闸。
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
            current.pwm.coast();
            current.bridge_enabled = false;
            let _ = current.safety.latch();
            SAFETY_INTERLOCK.latch();
            if was_armed {
                SAFETY_TRIPS.fetch_add(1, Ordering::Relaxed);
            }
            true
        }
    }

    /// 低优先级标定任务：`TlsGainGate` 唯一写者，经权威联锁签发许可后发布到 `CALIB_BANK`。
    ///
    /// 同时是状态机与监督器的唯一写者：上电自检结论、监督器停摆故障与模式广播
    /// 都只在本任务推进。心跳来源是 `current @8` 的 `CURRENT_BEAT_US` 与
    /// `ctrl @4` 的 `CTRL_BEAT_US`；SPI/速度/MIT 已拆到 `ctrl @4`，本任务里
    /// 256 点 TLS SVD 再阻塞也不会拖慢编码器读帧。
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
        loop {
            // 先读心跳再读 now：20 kHz ISR 若在两步之间抢占，只会让 beat 更新，
            // now 仍在 beat 之后，`wrapping_sub` 不会下溢成 4G。
            let beat = CURRENT_BEAT_US.load(Ordering::Acquire);
            let ctrl_beat = CTRL_BEAT_US.load(Ordering::Acquire);
            let now = service_timebase::now_us();
            supervisor.beat(TaskId::Current, beat);
            // 命令由 `ctrl @4` 发布，`TaskId::Can` 的心跳就是 ctrl 的 1 kHz 节拍。
            supervisor.beat(TaskId::Can, ctrl_beat);
            match supervisor.poll(now, false) {
                SupervisorEvent::TaskStalled(TaskId::Current) => {
                    // ISR 已停摆，标志位无法在本拍生效；直接硬件关桥，再让状态机进 Fault。
                    emergency_moe_off();
                    SUPERVISOR_FAULT.store(1, Ordering::Relaxed);
                    let _ = fsm.apply(SysEvent::HwFault(FaultCode::AdcTimeout));
                }
                SupervisorEvent::TaskStalled(TaskId::Can) => {
                    // `ctrl` 也是 1 kHz，与 1 ms 停摆窗口同量级：单拍相位沿不是死亡。
                    // 只在 ISR 心跳仍新鲜时重播种；若两者都越过窗口，说明整机调度停摆，
                    // 走 fail-closed（也保证 Can 事件永远不会遮蔽 Current 停摆）。
                    if now.wrapping_sub(beat) <= policy::SUPERVISOR_TASK_STALL_US {
                        supervisor.clear(now);
                    } else {
                        emergency_moe_off();
                        SUPERVISOR_FAULT.store(1, Ordering::Relaxed);
                        let _ = fsm.apply(SysEvent::HwFault(FaultCode::AdcTimeout));
                    }
                }
                SupervisorEvent::CommTimeout => {
                    let _ = fsm.apply(SysEvent::HwFault(FaultCode::CommTimeout));
                }
                SupervisorEvent::Healthy | SupervisorEvent::Latched(_) => {}
            }
            let mode = if SAFETY_INTERLOCK.is_latched() {
                Mode::Fault
            } else {
                fsm.mode()
            };
            // 模式经原子广播给 `ctrl @4`；`FsmRuntime` 仍只在本任务写（I7）。
            MODE_ATOMIC.store(mode.as_u8(), Ordering::Release);

            trace::BLACKBOX.seal_if_pending();
            while let Some(input) = CALIB_QUEUE.pop() {
                let status = gate.step(input);
                CALIB_STEPS.fetch_add(1, Ordering::Relaxed);
                #[cfg(feature = "hil-open-loop")]
                {
                    let idx = status as usize;
                    OL_TLS_STATUS.store(idx as u32, Ordering::Relaxed);
                    if let Some(slot) = OL_STATUS_HIST.get(idx) {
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
                        // 授权与发布之间必须原子：周期任务优先级 2 可被 20 kHz 的 current(@8)
                        // 抢占，若期间跳闸锁存，授权结果已失效。临界区仅在 ~16 Hz 事件路径。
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
            Mono::delay(1.millis()).await;
        }
    }

    /// 1 kHz 控制任务：SPI1 唯一所有者，编码器判据、速度、电角度、MIT 外环与命令发布。
    ///
    /// 独立于 `calib @2`：后者跑 256 点 TLS SVD 时，本任务以 @4 抢占并保持
    /// ~1 kHz 读帧；`ENC_SNAPSHOT`/`CMD_SNAPSHOT` 仍是本任务单写。模式只从
    /// `calib @2` 的 `MODE_ATOMIC` 读，`FsmRuntime`/`MotorState` 不在本任务写（I7）。
    #[task(priority = 4, local = [ctrl])]
    async fn ctrl(cx: ctrl::Context) {
        let state = cx.local.ctrl;
        loop {
            let now = service_timebase::now_us();
            CTRL_BEAT_US.store(now, Ordering::Release);
            let raw_mode = MODE_ATOMIC.load(Ordering::Acquire);
            let mode = if SAFETY_INTERLOCK.is_latched() {
                Mode::Fault
            } else {
                match Mode::from_u8(raw_mode) {
                    Some(mode) => mode,
                    None => Mode::Standby,
                }
            };

            // 1 kHz 编码器：读帧、判据、速度、电角度、MIT 外环全部在本任务。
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
            let theta_mech = outcome.theta_rad;
            if let Some(prev) = state.enc_prev_theta {
                let mut delta = theta_mech - prev;
                if delta > core::f32::consts::PI {
                    delta -= core::f32::consts::TAU;
                } else if delta < -core::f32::consts::PI {
                    delta += core::f32::consts::TAU;
                }
                let omega_raw = delta * ENC_OMEGA_DT_INV_S;
                state.enc_omega_mech += ENC_OMEGA_ALPHA * (omega_raw - state.enc_omega_mech);
            }
            state.enc_prev_theta = Some(theta_mech);
            let mut mech = theta_mech - ENC_MECH_ZERO_RAD;
            while mech < 0.0 {
                mech += core::f32::consts::TAU;
            }
            while mech >= core::f32::consts::TAU {
                mech -= core::f32::consts::TAU;
            }
            let mut theta_e = mech * config_motor::POLE_PAIRS as f32;
            while theta_e >= core::f32::consts::TAU {
                theta_e -= core::f32::consts::TAU;
            }
            let omega_e = state.enc_omega_mech * config_motor::POLE_PAIRS as f32;

            let cmd_run = mode == Mode::Run && !SAFETY_INTERLOCK.is_latched();
            if cmd_run {
                if state.enc_monitor.is_latched() {
                    state.enc_ok_frames = 0;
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
                if state.enc_monitor.is_latched() && state.enc_reset_holdoff == 0 {
                    state.enc_monitor.reset();
                    state.enc_reset_holdoff = ENC_RESET_HOLDOFF_FRAMES;
                }
            }
            if state.enc_monitor.is_latched() {
                state.enc_armed = false;
            }
            state.enc_reset_holdoff = state.enc_reset_holdoff.saturating_sub(1);

            let mut flags = enc_health_flag(outcome.health);
            if state.enc_armed {
                flags |= ENC_FLAG_ARMED;
            }
            ENC_SNAPSHOT.write(&EncFrame {
                t_us: sample_us,
                theta_e_rad: theta_e,
                omega_e_rad_s: omega_e,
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
                    theta_rad: theta_mech,
                    omega_rad_s: state.enc_omega_mech,
                },
                MIT_LIMITS,
            )
            .map_or(0.0, |out| out.iq_ref_amps);

            // 授权/发布之间联锁可能被 ISR 置位：命令模式以本拍第二次读为准。
            let mode_now = if SAFETY_INTERLOCK.is_latched() {
                Mode::Fault
            } else {
                mode
            };
            CMD_SNAPSHOT.write(&CmdView {
                t_us: u64::from(now),
                i_dq_amps: [0.0, mit_iq],
                mode: mode_now.as_u8(),
                seq: state.cmd_seq,
                flags: 0,
                rsvd0: 0,
                ttl_ms: CAN_TIMEOUT_MS,
                bench_phase: 0xFF,
                bench_amps_10ma: 0,
            });
            state.cmd_seq = state.cmd_seq.wrapping_add(1);

            Mono::delay(1.millis()).await;
        }
    }

    /// 最低优先级 RTT 摘要导出任务（与 `cargo xtask bench` 解析格式兼容）。
    #[task(priority = 1)]
    async fn monitor(_cx: monitor::Context) {
        #[cfg(feature = "hil-open-loop")]
        for sec in 1..=3u32 {
            Mono::delay(1_000.millis()).await;
            trace::BLACKBOX.seal_if_pending();
            let _bb = trace::BLACKBOX.summary();
            defmt::info!(
                "open_loop sec={=u32} promo={=u32} g_ppm={=u32},{=u32},{=u32} spk_n={=u32} hist=PE:{=u32},FLT:{=u32},RL:{=u32},HO:{=u32},CP:{=u32},RDY:{=u32}",
                sec,
                PROMOTIONS.load(Ordering::Relaxed),
                OL_GAIN_PPM[0].load(Ordering::Relaxed),
                OL_GAIN_PPM[1].load(Ordering::Relaxed),
                OL_GAIN_PPM[2].load(Ordering::Relaxed),
                OL_SPIKE_N.load(Ordering::Relaxed),
                OL_STATUS_HIST[1].load(Ordering::Relaxed),
                OL_STATUS_HIST[2].load(Ordering::Relaxed),
                OL_STATUS_HIST[3].load(Ordering::Relaxed),
                OL_STATUS_HIST[4].load(Ordering::Relaxed),
                OL_STATUS_HIST[5].load(Ordering::Relaxed),
                OL_STATUS_HIST[6].load(Ordering::Relaxed)
            );
        }
        #[cfg(not(feature = "hil-open-loop"))]
        Mono::delay(1_000.millis()).await;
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
        let zero_sum = [
            ZERO_SUM[0].swap(0, Ordering::Relaxed),
            ZERO_SUM[1].swap(0, Ordering::Relaxed),
            ZERO_SUM[2].swap(0, Ordering::Relaxed),
        ];
        if zero_n > 0 {
            let inv = 1.0 / (zero_n as f32);
            let d = [
                milli(
                    zero_sum[0] as f32 * inv
                        - ACTIVE_OFF_MILLI[0].load(Ordering::Relaxed) as f32 * 0.001,
                ),
                milli(
                    zero_sum[1] as f32 * inv
                        - ACTIVE_OFF_MILLI[1].load(Ordering::Relaxed) as f32 * 0.001,
                ),
                milli(
                    zero_sum[2] as f32 * inv
                        - ACTIVE_OFF_MILLI[2].load(Ordering::Relaxed) as f32 * 0.001,
                ),
            ];
            defmt::info!(
                "zero_chk n={=u32} d_a_milli={=i32} d_b_milli={=i32} d_c_milli={=i32}",
                zero_n,
                d[0],
                d[1],
                d[2]
            );
        }
        // CCR 回读：`hil-enable-zero` 的“零矢量”必须是三相共导 50%，闭环积分会让它变成
        // 一个大电压矢量（实测占空比 0.20/0.52/0.80）。这一行让 bench 能机械断言，而不是靠人看。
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
