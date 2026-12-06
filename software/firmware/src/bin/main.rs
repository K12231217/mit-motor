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
use core::sync::atomic::{AtomicU32, Ordering};

use algorithms::motor::config_policy as policy;
use algorithms::{TlsGainGate, TlsGateStatus, TlsSampleInput, WK4310H};
use bsp::motor::bus_adc::{vrefbuf_csr, Adc, AdcPins, VALID_MASK_ALL};
use bsp::motor::bus_comp;
use bsp::motor::bus_encoder::{Encoder, EncoderId, EncoderPins};
use bsp::motor::bus_pwm::{emergency_moe_off, Pwm, PwmPins};
use bsp::motor::service_clock;
use bsp::motor::service_dwt::Dwt;
use bsp::motor::service_timebase::{self, Timebase as ServiceTimebase};
use bsp::motor::service_trace::{Trace, TracePins};
use contracts::joint::config_budget::{ISR_BUDGET_US, SYS_CLK_HZ};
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
use contracts::motor::protocol_types::Duty;
use cortex_m_rt::{exception, ExceptionFrame};
use defmt_rtt as _;
use embassy_stm32::pac::{RCC, TIM1 as TIM1_REGS};
#[cfg(not(feature = "hil-open-loop"))]
use foc_fast_core::motor::chain_fast::FastInput;
use foc_fast_core::motor::chain_fast::FastLoop;
#[cfg(feature = "hil-open-loop")]
use foc_fast_core::motor::chain_foc::inverse_park;
use foc_fast_core::motor::chain_sampling::{SampleClass, WindowMask};
use foc_fast_core::motor::chain_sense::SenseParams;
#[cfg(feature = "hil-open-loop")]
use foc_fast_core::motor::chain_svpwm::{normalize_volts_with_inv, space_vector_pwm};
use motor_safety::{CalibrationBank, RawSafetyInput, SafetyInterlock, SafetySupervisor};
use rtic::app;
use rtic_monotonics::systick::prelude::*;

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
#[inline(never)]
fn run_fast_step(fast: &mut FastLoop, code: [u16; 3], vbus_raw: u16) -> Duty {
    let vbus_v = (f32::from(vbus_raw) * config_hw::VBUS_MV_PER_LSB) * 0.001_f32;
    let safe_vbus = if vbus_v > 6.0 { vbus_v } else { 24.0 };
    match fast.step(FastInput {
        code,
        theta_e_rad: 0.0,
        omega_e_rad_s: 0.0,
        target: DqTarget {
            d_amps: 0.0,
            q_amps: 0.0,
        },
        vbus_v: safe_vbus,
        inv_vbus: 1.0 / safe_vbus,
        dt_s: 50.0e-6,
    }) {
        Some(out) => Duty::Pwm {
            a: out.duty[0],
            b: out.duty[1],
            c: out.duty[2],
        },
        None => Duty::Coast,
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

#[app(device = embassy_stm32::pac, peripherals = false, dispatchers = [SPI2, SPI3])]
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
        /// 上一拍实际写入 CCR 的输出；桥未使能/故障时保持中性 0.5。
        last_duty: Duty,
        /// 本拍采样窗位图，取自上一拍 `last_duty`；只用于 trace 与标定准入。
        window_mask: WindowMask,
        /// 活动标定快照的零拷贝落点；只有 `sync_calibration` 写。
        cal_snapshot: ActiveCalibration,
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

    #[local]
    struct Local {
        current: CurrentState,
        tls_gate: TlsGainGate,
        promo_gen: u32,
        _timebase: ServiceTimebase,
        _encoder: Encoder,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        // 0. 上电第一条指令立即硬关桥，消除任何冷启动浮空窗。
        emergency_moe_off();

        // 复位原因必须在任何 RCC 写操作前一次性捕获并清除：欠压复位时 SRAM2 不可信。
        let csr_raw = RCC.csr().read().0;
        let reset_flags = (csr_raw >> 24) as u8;
        RCC.csr().modify(|w| w.set_rmvf(true));
        RCC.csr().modify(|w| w.set_rmvf(false));
        let reset_cause = trace::ResetCause::from_flags(reset_flags);
        let prev_bb = trace::BLACKBOX.init_or_recover(reset_cause);

        let p = embassy_stm32::init(service_clock::config());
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

        let _ = calib::spawn();
        let _ = monitor::spawn();
        defmt::info!("current=go (20 kHz TIM1_UP, Wave 2 S->F->validate_duty->CCR)");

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
                    last_duty: Duty::Coast,
                    window_mask: WindowMask { valid: [false; 3] },
                    cal_snapshot: ActiveCalibration::default(),
                    #[cfg(feature = "hil-open-loop")]
                    ol_tick: 0,
                    #[cfg(feature = "hil-open-loop")]
                    ol_theta_rad: 0.0,
                },
                tls_gate: TlsGainGate::new_with_offset(zero_offset),
                promo_gen: 0,
                _timebase: timebase,
                _encoder: encoder,
            },
        )
    }

    /// 20 kHz 硬实时电流任务：严格按 `nFAULT/BIF → ADC → S → F → validate_duty → CCR` 执行。
    #[task(binds = TIM1_UP_TIM16, priority = 8, local = [current])]
    fn current(cx: current::Context) {
        // rc_w0 直写只清 UIF；读改写会与硬件 COMP6 Break 置 BIF 竞争，可能把 BIF 的
        // 1 读回后写 0，静默丢掉硬件过压证据。
        TIM1_REGS.sr().write(|w| w.0 = !1);
        let current = cx.local.current;
        let start = current.dwt.now_cycles();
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

        // 2. 本拍采样窗分类取自上一拍实际输出；它只缩窄标定准入与 trace 位图，
        //    不参与 `safety.evaluate_raw` 的硬件窗口判据。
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
                                run_fast_step(&mut current.fast, sample.raw.code, sample.vbus_raw)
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

        current.trace.sync_loop_low();
        let elapsed = current.dwt.now_cycles().wrapping_sub(start);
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
    #[inline(never)]
    fn sync_calibration(current: &mut CurrentState) {
        if CALIB_BANK.snapshot_if_newer_into(current.active_gen, &mut current.cal_snapshot) {
            current.active_gen = current.cal_snapshot.generation;
            current.fast.set_calibration(&current.cal_snapshot);
            store_active_offset(current.cal_snapshot.offset_lsb);
        }
    }

    /// `validate_duty → CCR`；返回本拍是否跳闸。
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
    #[task(priority = 2, local = [tls_gate, promo_gen])]
    async fn calib(cx: calib::Context) {
        let gate = cx.local.tls_gate;
        let generation = cx.local.promo_gen;
        loop {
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
