//! HIL 实验构型辅助：CAN 状态探针、开环统计记录与开环报告。
//!
//! 默认构型编译为空模块；只有 `hil-*` 构型含实现。

#[cfg(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
))]
pub(crate) fn can_state_hil_probe(state: &crate::CanState) {
    let _ = (
        state.can.is_none(),
        state.session_gen,
        state.rx_active,
        state.last_rx_us,
    );
}

#[cfg(feature = "hil-open-loop")]
mod ol {
    use crate::{diagnostics, trace};
    use core::sync::atomic::{AtomicU32, Ordering};
    use embassy_stm32::pac::TIM1 as TIM1_REGS;

    pub(crate) const OL_V_TARGET_V: f32 = 6.2;
    pub(crate) const OL_RAMP_TICKS: u32 = 4_000;
    pub(crate) const OL_FREEZE_TICK: u32 = 30_000;
    pub(crate) const OL_STOP_TICK: u32 = 60_000;
    pub(crate) const OL_DTHETA_RAD: f32 = core::f32::consts::TAU * 78.125 / 20_000.0;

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

    #[inline(always)]
    pub(crate) fn store_gain_ppm(gain: [f32; 3]) {
        for (slot, g) in OL_DIAG.gain_ppm.iter().zip(gain) {
            slot.store((g * 1_000_000.0) as u32, Ordering::Relaxed);
        }
    }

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

    #[inline(always)]
    pub(crate) fn record_spike(kcl_lsb: u32, tim1_cnt: u16) {
        if OL_DIAG.spike_n.fetch_add(1, Ordering::Relaxed) == 0 {
            let dir = u32::from(TIM1_REGS.cr1().read().dir() as u8);
            OL_DIAG
                .spike_cnt
                .store((dir << 16) | u32::from(tim1_cnt), Ordering::Relaxed);
        }
        if kcl_lsb > OL_DIAG.spike_max_kcl.load(Ordering::Relaxed) {
            OL_DIAG.spike_max_kcl.store(kcl_lsb, Ordering::Relaxed);
        }
    }

    #[inline(always)]
    pub(crate) fn record_tls_status(status: u8) {
        let idx = status as usize;
        OL_DIAG.tls_status.store(idx as u32, Ordering::Relaxed);
        if let Some(slot) = OL_DIAG.status_hist.get(idx) {
            slot.fetch_add(1, Ordering::Relaxed);
        }
    }

    pub(crate) fn report_open_loop(sec: u32) {
        trace::BLACKBOX.seal_if_pending();
        let h = OL_DIAG
            .status_hist
            .each_ref()
            .map(|a| a.load(Ordering::Relaxed));
        let g = OL_DIAG
            .gain_ppm
            .each_ref()
            .map(|a| a.load(Ordering::Relaxed));
        defmt::info!(
            "open_loop sec={=u32} promo={=u32} g_ppm={=u32},{=u32},{=u32} spk_n={=u32} hist=PE:{=u32},FLT:{=u32},RL:{=u32},HO:{=u32},CP:{=u32},RDY:{=u32}",
            sec, diagnostics::promotions(), g[0], g[1], g[2],
            OL_DIAG.spike_n.load(Ordering::Relaxed), h[1], h[2], h[3], h[4], h[5], h[6]
        );
    }
}

#[cfg(feature = "hil-open-loop")]
pub(crate) use ol::*;
