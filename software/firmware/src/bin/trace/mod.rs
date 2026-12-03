//! `SRAM2`（`.uninit.blackbox`）1024 × 12 B 掉电/复位保持黑匣子录波环。
//!
//! 每帧严格对应 [`RawTraceFrame`]（12 字节 = 3 个 `AtomicU32`）：
//! 1024 × 12 B = 12,288 B，放在 `memory.x` 的独立 16 KiB `SRAM2` `.uninit.blackbox` 段。
//! 复位后 `cortex-m-rt` 不清零该段；上电通过 `MAGIC` 校验识别上次复位前残留的故障现场。
//! 全程零 `unsafe`、零 `static mut`，20 kHz ISR 单写者无锁写入。

use core::mem::size_of;
use core::sync::atomic::{AtomicU32, Ordering};

use contracts::motor::protocol_safety::RawTraceFrame;

/// 环形槽数（2 的幂）：1024 × 12 B = 12 KiB。
pub const BLACKBOX_FRAMES: usize = 1024;
const BLACKBOX_MASK: usize = BLACKBOX_FRAMES - 1;
const BLACKBOX_MAGIC: u32 = 0xB1AC_B0C2;

const _: () = assert!(BLACKBOX_FRAMES.is_power_of_two());
const _: () = assert!(size_of::<RawTraceFrame>() == 12);

/// 12 B 原子帧槽（与 `RawTraceFrame` 逐位一致）。
struct RawSlot {
    w0: AtomicU32,
    w1: AtomicU32,
    w2: AtomicU32,
}

impl RawSlot {
    const fn zero() -> Self {
        Self {
            w0: AtomicU32::new(0),
            w1: AtomicU32::new(0),
            w2: AtomicU32::new(0),
        }
    }

    #[inline]
    fn write(&self, frame: RawTraceFrame) {
        let w1 = u32::from(frame.code[0]) | (u32::from(frame.code[1]) << 16);
        let w2 = u32::from(frame.code[2]) | (u32::from(frame.flags) << 16);
        self.w0.store(frame.tick, Ordering::Relaxed);
        self.w1.store(w1, Ordering::Relaxed);
        self.w2.store(w2, Ordering::Relaxed);
    }
}

/// 复位恢复摘要（上电读一次）。
#[derive(Clone, Copy)]
pub struct BlackboxSummary {
    /// 上次复位前是否已有有效黑匣子魔数。
    pub recovered: bool,
    /// 累计写入帧数。
    pub total: u32,
    /// 是否已因故障冻结。
    pub frozen: bool,
}

/// 放在 `SRAM2` `.uninit.blackbox` 的单写者环形黑匣子。
pub struct Blackbox {
    magic: AtomicU32,
    head: AtomicU32,
    total: AtomicU32,
    frozen: AtomicU32,
    slots: [RawSlot; BLACKBOX_FRAMES],
}

impl Blackbox {
    const fn new() -> Self {
        Self {
            magic: AtomicU32::new(0),
            head: AtomicU32::new(0),
            total: AtomicU32::new(0),
            frozen: AtomicU32::new(0),
            slots: [const { RawSlot::zero() }; BLACKBOX_FRAMES],
        }
    }

    /// 上电检查魔数并复位计数（保留上次故障摘要供启动日志打印）。
    pub fn init_or_recover(&self) -> BlackboxSummary {
        let prev = BlackboxSummary {
            recovered: self.magic.load(Ordering::Acquire) == BLACKBOX_MAGIC,
            total: self.total.load(Ordering::Relaxed),
            frozen: self.frozen.load(Ordering::Relaxed) != 0,
        };
        self.head.store(0, Ordering::Relaxed);
        self.total.store(0, Ordering::Relaxed);
        self.frozen.store(0, Ordering::Relaxed);
        self.magic.store(BLACKBOX_MAGIC, Ordering::Release);
        prev
    }

    /// 20 kHz ISR 单写者写入一帧 12 B `RawTraceFrame`；冻结后只读不覆盖。
    #[inline]
    pub fn push(&self, frame: RawTraceFrame, freeze_now: bool) {
        if self.frozen.load(Ordering::Relaxed) != 0 {
            return;
        }
        let head = self.head.load(Ordering::Relaxed);
        let idx = (head as usize) & BLACKBOX_MASK;
        if let Some(slot) = self.slots.get(idx) {
            slot.write(frame);
        }
        self.head.store(head.wrapping_add(1), Ordering::Release);
        self.total.fetch_add(1, Ordering::Relaxed);
        if freeze_now {
            self.frozen.store(1, Ordering::Release);
        }
    }

    /// 当前运行期摘要（供低优先级 `monitor` 只读）。
    pub fn summary(&self) -> BlackboxSummary {
        BlackboxSummary {
            recovered: self.magic.load(Ordering::Acquire) == BLACKBOX_MAGIC,
            total: self.total.load(Ordering::Relaxed),
            frozen: self.frozen.load(Ordering::Acquire) != 0,
        }
    }
}

/// 唯一黑匣子实例：链接在 `SRAM2` `.uninit.blackbox`（12 KiB + 16 B 头）。
#[link_section = ".uninit.blackbox"]
pub static BLACKBOX: Blackbox = Blackbox::new();
