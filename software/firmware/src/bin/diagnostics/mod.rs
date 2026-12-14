//! 诊断遥测：单写者计数器、快照摘要与黑匣子恢复播报。
//!
//! 只读控制路径的输出，不回灌控制；丢失是可接受语义。

use core::sync::atomic::{AtomicU32, Ordering};

use bsp::motor::{bus_comp, service_timebase};
use embassy_stm32::pac::TIM1 as TIM1_REGS;

use crate::calibration::{self, PersistOutcome};
use crate::ipc;
use crate::trace;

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
static SAFETY_TRIPS: AtomicU32 = AtomicU32::new(0);
static PROMOTIONS: AtomicU32 = AtomicU32::new(0);
static GLITCH_COUNT: AtomicU32 = AtomicU32::new(0);
static ENC_READ_OK: AtomicU32 = AtomicU32::new(0);
static ENC_CRC_ERR: AtomicU32 = AtomicU32::new(0);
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

/// ISR 单拍：清 ACT 后立即计数。
#[inline(always)]
pub(crate) fn count_isr() {
    ISR_COUNT.fetch_add(1, Ordering::Relaxed);
}

#[inline(always)]
pub(crate) fn count_adc_error() {
    ADC_ERRORS.fetch_add(1, Ordering::Relaxed);
}

#[inline(always)]
pub(crate) fn note_ovp() {
    OVP_TRIPPED.store(1, Ordering::Relaxed);
}

#[inline(always)]
pub(crate) fn record_sample(vbus_raw: u16, tim1_cnt: u16) {
    LAST_VBUS_RAW.store(u32::from(vbus_raw), Ordering::Relaxed);
    LAST_TIM1_CNT.store(u32::from(tim1_cnt), Ordering::Relaxed);
}

/// 启动期唯一一次 VBUS 快照，早于首个 ISR。
#[inline(always)]
pub(crate) fn note_vbus(vbus_raw: u16) {
    LAST_VBUS_RAW.store(u32::from(vbus_raw), Ordering::Relaxed);
}

#[inline(always)]
pub(crate) fn accumulate_zero(code: [u16; 3]) {
    ZERO_SUM[0].fetch_add(u32::from(code[0]), Ordering::Relaxed);
    ZERO_SUM[1].fetch_add(u32::from(code[1]), Ordering::Relaxed);
    ZERO_SUM[2].fetch_add(u32::from(code[2]), Ordering::Relaxed);
    ZERO_N.fetch_add(1, Ordering::Relaxed);
}

#[inline(always)]
pub(crate) fn count_safety_trip() {
    SAFETY_TRIPS.fetch_add(1, Ordering::Relaxed);
}

#[inline(always)]
pub(crate) fn count_glitch() {
    GLITCH_COUNT.fetch_add(1, Ordering::Relaxed);
}

#[inline(always)]
pub(crate) fn note_isr_cycles(elapsed: u32) {
    ISR_CYCLES_LAST.store(elapsed, Ordering::Relaxed);
}

#[inline(always)]
pub(crate) fn note_isr_max(elapsed: u32) {
    ISR_CYCLES_MAX.store(elapsed, Ordering::Relaxed);
}

#[inline(always)]
pub(crate) fn count_isr_overrun() {
    ISR_OVERRUNS.fetch_add(1, Ordering::Relaxed);
}

#[inline(always)]
pub(crate) fn count_calib_step() {
    CALIB_STEPS.fetch_add(1, Ordering::Relaxed);
}

#[inline(always)]
pub(crate) fn count_promotion() {
    PROMOTIONS.fetch_add(1, Ordering::Relaxed);
}

/// HIL 报告读取晋升计数；写者同 `calib @2`。
#[cfg(feature = "hil-open-loop")]
#[inline(always)]
pub(crate) fn promotions() -> u32 {
    PROMOTIONS.load(Ordering::Relaxed)
}

#[inline(always)]
pub(crate) fn note_enc_ok() {
    ENC_READ_OK.fetch_add(1, Ordering::Relaxed);
}

#[inline(always)]
pub(crate) fn note_enc_crc_err() {
    ENC_CRC_ERR.fetch_add(1, Ordering::Relaxed);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn note_can_rx(now_us: u32) {
    CAN_RX_LAST_US.store(now_us, Ordering::Relaxed);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn count_can_rejected() {
    CAN_RX_REJECTED.fetch_add(1, Ordering::Relaxed);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn count_can_tx_busy() {
    CAN_TX_BUSY.fetch_add(1, Ordering::Relaxed);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn publish_can_state(state: u32) {
    CAN_STATE.store(state, Ordering::Relaxed);
}

pub(crate) fn report_boot(csr_raw: u32, reset_cause: u8, prev_bb: &trace::BlackboxSummary) {
    defmt::info!(
        "clock=ok (HSE 16M / PLL 170M) rcc_csr=0x{=u32:x} reset_cause={=u8} blackbox_prev recovered={} total={} frozen={} corrupted={} fault_reason={=u32}",
        csr_raw,
        reset_cause,
        prev_bb.recovered,
        prev_bb.total,
        prev_bb.frozen,
        prev_bb.corrupted,
        prev_bb.fault_reason
    );
}

pub(crate) fn log_persist(outcome: &PersistOutcome) {
    defmt::info!(
        "calib_persist rww_ok={} wrote={} fault={=u8} slot={=u8} seq={=u32} isr_overruns={=u32} calib_dropped={=u32}",
        outcome.fault == 0 && outcome.wrote,
        outcome.wrote,
        outcome.fault,
        outcome.slot,
        outcome.seq,
        ISR_OVERRUNS.load(Ordering::Relaxed),
        ipc::calib_dropped()
    );
}

pub(crate) fn report(isr_budget_cycles: u32) {
    #[cfg(not(feature = "hil-open-loop"))]
    if let Some(fast) = ipc::fast_snapshot() {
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
        let active = calibration::active_offset_milli();
        let mut d = [0i32; 3];
        for (i, slot) in d.iter_mut().enumerate() {
            *slot = calibration::milli(zero_sum[i] as f32 * inv - active[i] as f32 * 0.001);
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
        isr_budget_cycles,
        ISR_COUNT.load(Ordering::Relaxed),
        OVP_TRIPPED.load(Ordering::Relaxed),
        CALIB_STEPS.load(Ordering::Relaxed),
        ipc::calib_dropped(),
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
