//! DWT CYCCNT 计时。
//!
//! 只做周期计数；µs 时基由 TIM5 提供（ADR-05）。`isr_cycles` 进遥测（I6）。

use cortex_m::peripheral::{DCB, DWT};

/// DWT 周期计数器的所有者。
pub struct Dwt {
    dwt: DWT,
}

impl Dwt {
    /// 打开 CYCCNT。
    pub fn new(mut dwt: DWT, mut dcb: DCB) -> Self {
        // DEMCR.TRCENA gates DWT on Cortex-M4; enable it before CYCCNTENA.
        dcb.enable_trace();
        dwt.enable_cycle_counter();
        Self { dwt }
    }

    /// 当前周期计数。
    #[inline]
    pub fn now_cycles(&self) -> u32 {
        self.dwt.cyccnt.read()
    }
}
