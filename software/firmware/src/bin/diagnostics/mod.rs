//! 诊断遥测：单写者计数器、快照摘要与黑匣子恢复播报。
//!
//! 只读控制路径的输出，不回灌控制；丢失是可接受语义。

use core::sync::atomic::{AtomicU32, Ordering};

use bsp::motor::{bus_comp, service_timebase};
use embassy_stm32::pac::TIM1 as TIM1_REGS;

use crate::calibration::{self, PersistOutcome};
use crate::ipc;
use crate::trace;

macro_rules! counter {
    ($stat:ident, $inc:ident) => {
        static $stat: AtomicU32 = AtomicU32::new(0);
        #[inline(always)]
        pub(crate) fn $inc() {
            $stat.fetch_add(1, Ordering::Relaxed);
        }
    };
}

macro_rules! gauge {
    ($stat:ident, $set:ident) => {
        static $stat: AtomicU32 = AtomicU32::new(0);
        #[inline(always)]
        pub(crate) fn $set(val: u32) {
            $stat.store(val, Ordering::Relaxed);
        }
    };
}

counter!(ADC_ERRORS, count_adc_error);
counter!(ISR_OVERRUNS, count_isr_overrun);
counter!(ISR_COUNT, count_isr);
counter!(CALIB_STEPS, count_calib_step);
counter!(SAFETY_TRIPS, count_safety_trip);
counter!(PROMOTIONS, count_promotion);
counter!(GLITCH_COUNT, count_glitch);
counter!(ENC_READ_OK, note_enc_ok);
counter!(ENC_CRC_ERR, note_enc_crc_err);

gauge!(ISR_CYCLES_LAST, note_isr_cycles);
gauge!(ISR_CYCLES_MAX, note_isr_max);
gauge!(LAST_VBUS_RAW, note_vbus_raw);
gauge!(LAST_TIM1_CNT, note_tim1_cnt);

static OVP_TRIPPED: AtomicU32 = AtomicU32::new(0);
static ZERO_SUM: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];
static ZERO_N: AtomicU32 = AtomicU32::new(0);

#[inline(always)]
pub(crate) fn note_ovp() {
    OVP_TRIPPED.store(1, Ordering::Relaxed);
}
#[inline(always)]
pub(crate) fn record_sample(vbus_raw: u16, tim1_cnt: u16) {
    note_vbus_raw(u32::from(vbus_raw));
    note_tim1_cnt(u32::from(tim1_cnt));
}
#[inline(always)]
pub(crate) fn note_vbus(vbus_raw: u16) {
    note_vbus_raw(u32::from(vbus_raw));
}
#[inline(always)]
pub(crate) fn accumulate_zero(code: [u16; 3]) {
    for (slot, c) in ZERO_SUM.iter().zip(code) {
        slot.fetch_add(u32::from(c), Ordering::Relaxed);
    }
    ZERO_N.fetch_add(1, Ordering::Relaxed);
}
#[cfg(feature = "hil-open-loop")]
#[inline(always)]
pub(crate) fn promotions() -> u32 {
    PROMOTIONS.load(Ordering::Relaxed)
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
mod normal_can {
    use super::*;
    counter!(CAN_RX_REJECTED, count_can_rejected);
    counter!(CAN_TX_BUSY, count_can_tx_busy);
    gauge!(CAN_RX_LAST_US, note_can_rx);
    gauge!(CAN_STATE, publish_can_state);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
pub(crate) use normal_can::{
    count_can_rejected, count_can_tx_busy, note_can_rx, publish_can_state,
};

pub(crate) fn report_boot(csr_raw: u32, reset_cause: u8, prev_bb: &trace::BlackboxSummary) {
    defmt::info!(
        "clock=ok (HSE 16M / PLL 170M) rcc_csr=0x{=u32:x} reset_cause={=u8} blackbox_prev recovered={} total={} frozen={} corrupted={} fault_reason={=u32}",
        csr_raw, reset_cause, prev_bb.recovered, prev_bb.total, prev_bb.frozen,
        prev_bb.corrupted, prev_bb.fault_reason
    );
}

pub(crate) fn log_persist(outcome: &PersistOutcome) {
    defmt::info!(
        "calib_persist rww_ok={} wrote={} fault={=u8} slot={=u8} seq={=u32} isr_overruns={=u32} calib_dropped={=u32}",
        outcome.fault == 0 && outcome.wrote, outcome.wrote, outcome.fault, outcome.slot,
        outcome.seq, ISR_OVERRUNS.load(Ordering::Relaxed), ipc::calib_dropped()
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
    if zero_n > 0 {
        let inv = 1.0 / (zero_n as f32);
        let active = calibration::active_offset_milli();
        let zero_sum = ZERO_SUM.each_ref().map(|s| s.swap(0, Ordering::Relaxed));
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
    let ccr = [0, 1, 2].map(|i| TIM1_REGS.ccr(i).read().ccr());
    defmt::info!(
        "current errors={=u32} isr_last={=u32} isr_max={=u32} isr_overruns={=u32} isr_budget={=u32} isr_count={=u32} ovp={=u32} calib_steps={=u32} calib_dropped={=u32} trips={=u32} promo={=u32} vbus_raw={=u32} tim1_cnt={=u32} bb_total={=u32} bb_frozen={} ccr={=u16},{=u16},{=u16} comp6_en={} bke={} bif={}",
        ADC_ERRORS.load(Ordering::Relaxed), ISR_CYCLES_LAST.load(Ordering::Relaxed),
        ISR_CYCLES_MAX.load(Ordering::Relaxed), ISR_OVERRUNS.load(Ordering::Relaxed),
        isr_budget_cycles, ISR_COUNT.load(Ordering::Relaxed), OVP_TRIPPED.load(Ordering::Relaxed),
        CALIB_STEPS.load(Ordering::Relaxed), ipc::calib_dropped(),
        SAFETY_TRIPS.load(Ordering::Relaxed), PROMOTIONS.load(Ordering::Relaxed),
        LAST_VBUS_RAW.load(Ordering::Relaxed), LAST_TIM1_CNT.load(Ordering::Relaxed),
        bb.total, bb.frozen, ccr[0], ccr[1], ccr[2], comp.comp6_en, comp.bdtr_bke, comp.bif
    );
    let _ = service_timebase::now_us();
}
