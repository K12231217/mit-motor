//! HIL 实验构型辅助：CAN 状态探针、开环统计记录与开环报告。
//!
//! 默认构型编译为空模块；只有 `hil-*` 构型含实现。

#[cfg(feature = "hil-open-loop")]
use core::sync::atomic::{AtomicU32, Ordering};

#[cfg(feature = "hil-open-loop")]
use embassy_stm32::pac::TIM1 as TIM1_REGS;

#[cfg(feature = "hil-open-loop")]
use crate::diagnostics;
#[cfg(feature = "hil-open-loop")]
use crate::trace;
#[cfg(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
))]
use crate::CanState;

#[cfg(feature = "hil-open-loop")]
pub(crate) const OL_V_TARGET_V: f32 = 6.2;
#[cfg(feature = "hil-open-loop")]
pub(crate) const OL_RAMP_TICKS: u32 = 4_000;
#[cfg(feature = "hil-open-loop")]
pub(crate) const OL_FREEZE_TICK: u32 = 30_000;
#[cfg(feature = "hil-open-loop")]
pub(crate) const OL_STOP_TICK: u32 = 60_000;
#[cfg(feature = "hil-open-loop")]
pub(crate) const OL_DTHETA_RAD: f32 = core::f32::consts::TAU * 78.125 / 20_000.0;

#[cfg(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
))]
pub(crate) fn can_state_hil_probe(state: &CanState) {
    let _ = (
        state.can.is_none(),
        state.session_gen,
        state.rx_active,
        state.last_rx_us,
    );
}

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

/// 写者：`calib @2` 的增益估计；报告只读。
#[cfg(feature = "hil-open-loop")]
#[inline(always)]
pub(crate) fn store_gain_ppm(gain: [f32; 3]) {
    for (slot, g) in OL_DIAG.gain_ppm.iter().zip(gain) {
        slot.store((g * 1_000_000.0) as u32, Ordering::Relaxed);
    }
}

/// 写者：`current @8`，仅统计窗口内。
#[cfg(feature = "hil-open-loop")]
#[inline(always)]
pub(crate) fn track_open_loop_extremes(code: [u16; 3]) {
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

/// 首拍尖峰记录方向与时刻；后续只更新峰值。
#[cfg(feature = "hil-open-loop")]
#[inline(always)]
pub(crate) fn record_spike(kcl_lsb: u32, tim1_cnt: u16) {
    let prev_n = OL_DIAG.spike_n.fetch_add(1, Ordering::Relaxed);
    if prev_n == 0 {
        let dir = u32::from(TIM1_REGS.cr1().read().dir() as u8);
        OL_DIAG
            .spike_cnt
            .store((dir << 16) | u32::from(tim1_cnt), Ordering::Relaxed);
    }
    if kcl_lsb > OL_DIAG.spike_max_kcl.load(Ordering::Relaxed) {
        OL_DIAG.spike_max_kcl.store(kcl_lsb, Ordering::Relaxed);
    }
}

/// 写者：`calib @2`；状态直方图供报告读取。
#[cfg(feature = "hil-open-loop")]
#[inline(always)]
pub(crate) fn record_tls_status(status: u8) {
    let idx = status as usize;
    OL_DIAG.tls_status.store(idx as u32, Ordering::Relaxed);
    if let Some(slot) = OL_DIAG.status_hist.get(idx) {
        slot.fetch_add(1, Ordering::Relaxed);
    }
}

#[cfg(feature = "hil-open-loop")]
pub(crate) fn report_open_loop(sec: u32) {
    trace::BLACKBOX.seal_if_pending();
    let _bb = trace::BLACKBOX.summary();
    defmt::info!(
        "open_loop sec={=u32} promo={=u32} g_ppm={=u32},{=u32},{=u32} spk_n={=u32} hist=PE:{=u32},FLT:{=u32},RL:{=u32},HO:{=u32},CP:{=u32},RDY:{=u32}",
        sec,
        diagnostics::promotions(),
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
