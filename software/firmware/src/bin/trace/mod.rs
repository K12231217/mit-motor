//! `SRAM2`（`.uninit.blackbox`）1024 × 12 B 掉电/复位保持黑匣子录波环。
//!
//! 每帧严格对应 [`RawTraceFrame`]（12 字节 = 3 个 `AtomicU32`）：
//! 1024 × 12 B = 12,288 B，放在 `memory.x` 的独立 16 KiB `SRAM2` `.uninit.blackbox` 段。
//! 复位后 `cortex-m-rt` 不清零该段；上电按 `RCC_CSR` 复位原因与 `MAGIC`/CRC 校验识别
//! 上次复位前残留的故障现场。全程零 `unsafe`、零 `static mut`，20 kHz ISR 单写者无锁写入。
//!
//! 冻结分三态，20 kHz ISR 只做 O(1) 状态切换：`Recording → FreezePending`（ISR 内禁止后续
//! 写入）→ `Sealed`（低优先级任务或故障处理器计算 12 KiB 负载 CRC 与头部 CRC）。

use core::mem::size_of;
use core::sync::atomic::{AtomicU32, Ordering};

use contracts::motor::protocol_safety::{RawTraceFrame, TripReason};

/// 环形槽数（2 的幂）：1024 × 12 B = 12 KiB。
pub const BLACKBOX_FRAMES: usize = 1024;
const BLACKBOX_MASK: usize = BLACKBOX_FRAMES - 1;
const BLACKBOX_MAGIC: u32 = 0xB1AC_B0C2;

const FNV_OFFSET_BASIS: u32 = 0x811C_9DC5;
const FNV_PRIME: u32 = 0x0100_0193;

/// `frozen` 三态：正常录波。
const RECORDING: u32 = 0;
/// 已请求冻结（ISR 内 O(1) 置位），等待后台任务封存 CRC。
const FREEZE_PENDING: u32 = 1;
/// 头部/负载 CRC 已计算并落盘，黑匣子现场可跨复位校验。
const SEALED: u32 = 2;

/// `HardFault`/`panic` 撞上 12 B 槽半写时置入 `fault_reason` 的最高位。
const IN_FLIGHT_TEAR_BIT: u32 = 1 << 31;

const _: () = assert!(BLACKBOX_FRAMES.is_power_of_two());
const _: () = assert!(size_of::<RawTraceFrame>() == 12);

/// 复位原因分类；由 `RCC_CSR` 原始标志位按严格优先级归约。
///
/// `raw = (csr >> 24) as u8` 的位布局：
/// bit0 保留、bit1 `OBLRSTF`、bit2 `PINRSTF`、bit3 `BORRSTF`、
/// bit4 `SFTRSTF`、bit5 `IWDGRSTF`、bit6 `WWDGRSTF`、bit7 `LPWRRSTF`。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum ResetCause {
    /// 欠压/低功耗复位：`SRAM2` 内容不可信，无条件丢弃故障现场。
    BrownOut = 0,
    /// 看门狗、软件或选项字节装载复位。
    FaultOrSoftware = 1,
    /// 仅复位引脚。
    PinReset = 2,
    /// 无法归类。
    Unknown = 3,
}

impl ResetCause {
    const OBLRSTF: u8 = 1 << 1;
    const PINRSTF: u8 = 1 << 2;
    const BORRSTF: u8 = 1 << 3;
    const SFTRSTF: u8 = 1 << 4;
    const IWDGRSTF: u8 = 1 << 5;
    const WWDGRSTF: u8 = 1 << 6;
    const LPWRRSTF: u8 = 1 << 7;

    /// 严格优先级分类：欠压 → 看门狗/软件/选项字节 → 引脚 → 未知。
    ///
    /// `PINRSTF` 永远不会掩盖 `BORRSTF` 或看门狗标志。
    pub const fn from_flags(flags: u8) -> Self {
        if flags & (Self::BORRSTF | Self::LPWRRSTF) != 0 {
            Self::BrownOut
        } else if flags & (Self::IWDGRSTF | Self::WWDGRSTF | Self::SFTRSTF | Self::OBLRSTF) != 0 {
            Self::FaultOrSoftware
        } else if flags & Self::PINRSTF != 0 {
            Self::PinReset
        } else {
            Self::Unknown
        }
    }
}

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
    /// 是否已因故障冻结（运行期为 `frozen != Recording`，恢复期仅 `Sealed` 证据为真）。
    pub frozen: bool,
    /// 魔数存在但头部/负载 CRC 校验失败。
    pub corrupted: bool,
    /// 冻结时的跳闸原因编号（`TripReason` 的 `repr(u8)`）。
    pub fault_reason: u32,
}

/// 放在 `SRAM2` `.uninit.blackbox` 的单写者环形黑匣子。
///
/// 布局是固件与外部 dump 工具（`tools/blackbox_export.py`）之间的硬契约：
/// `repr(C)` 钉死字段顺序，偏移断言把“头部在 `+0`、槽在 `+32`”变成编译期事实；
/// 导出器额外兼容槽在前的镜像，固件侧只承诺这一种。
#[repr(C)]
pub struct Blackbox {
    magic: AtomicU32,
    head: AtomicU32,
    total: AtomicU32,
    frozen: AtomicU32,
    in_flight: AtomicU32,
    fault_reason: AtomicU32,
    header_crc: AtomicU32,
    payload_crc: AtomicU32,
    slots: [RawSlot; BLACKBOX_FRAMES],
}

const _: () = assert!(core::mem::offset_of!(Blackbox, slots) == 32);
const _: () = assert!(size_of::<Blackbox>() == 32 + BLACKBOX_FRAMES * size_of::<RawSlot>());

impl Blackbox {
    const fn new() -> Self {
        Self {
            magic: AtomicU32::new(0),
            head: AtomicU32::new(0),
            total: AtomicU32::new(0),
            frozen: AtomicU32::new(RECORDING),
            in_flight: AtomicU32::new(0),
            fault_reason: AtomicU32::new(0),
            header_crc: AtomicU32::new(0),
            payload_crc: AtomicU32::new(0),
            slots: [const { RawSlot::zero() }; BLACKBOX_FRAMES],
        }
    }

    /// 上电按复位原因与 CRC 恢复故障现场。
    ///
    /// - 欠压/低功耗复位：无条件丢弃，`recovered = false`；
    /// - 魔数不符：清空并重新武装；
    /// - `Sealed` 且头部/负载 CRC 均通过：保留 `SEALED` 与全部现场；
    /// - `Sealed` 但 CRC 失败：清空并标记 `corrupted = true`；
    /// - `FreezePending`：复位早于后台封存 CRC，字节不可信，清空并标记 `corrupted = true`；
    /// - `Recording` 的正常热复位：清空计数并重新武装。
    pub fn init_or_recover(&self, reset_cause: ResetCause) -> BlackboxSummary {
        if reset_cause == ResetCause::BrownOut {
            self.wipe();
            return BlackboxSummary {
                recovered: false,
                total: 0,
                frozen: false,
                corrupted: false,
                fault_reason: 0,
            };
        }

        if self.magic.load(Ordering::Acquire) != BLACKBOX_MAGIC {
            self.wipe();
            return BlackboxSummary {
                recovered: false,
                total: 0,
                frozen: false,
                corrupted: false,
                fault_reason: 0,
            };
        }

        let state = self.frozen.load(Ordering::Acquire);
        let total = self.total.load(Ordering::Relaxed);
        let fault_reason = self.fault_reason.load(Ordering::Relaxed);

        match state {
            SEALED => {
                if !self.verify() {
                    self.wipe();
                    return BlackboxSummary {
                        recovered: false,
                        total: 0,
                        frozen: false,
                        corrupted: true,
                        fault_reason: 0,
                    };
                }
                BlackboxSummary {
                    recovered: true,
                    total,
                    frozen: true,
                    corrupted: false,
                    fault_reason,
                }
            }
            FREEZE_PENDING => {
                // 复位发生在后台封存 CRC 之前：可能半写，按损坏现场丢弃。
                self.wipe();
                BlackboxSummary {
                    recovered: false,
                    total: 0,
                    frozen: false,
                    corrupted: true,
                    fault_reason: 0,
                }
            }
            _ => {
                // 正常热复位：没有故障证据需要保护，清空计数并重新武装。
                self.reset_counters();
                self.magic.store(BLACKBOX_MAGIC, Ordering::Release);
                BlackboxSummary {
                    recovered: true,
                    total: 0,
                    frozen: false,
                    corrupted: false,
                    fault_reason: 0,
                }
            }
        }
    }

    /// 20 kHz ISR 单写者写入一帧 12 B `RawTraceFrame`；冻结后只读不覆盖。
    ///
    /// `freeze_reason` 为 `Some` 时只做 O(1) 的 `fault_reason`/`FreezePending` 落位，
    /// 12 KiB CRC 由 [`Self::seal_if_pending`] 在低优先级任务中完成。
    #[inline]
    pub fn push(&self, frame: RawTraceFrame, freeze_reason: Option<TripReason>) {
        if self.frozen.load(Ordering::Relaxed) != RECORDING {
            return;
        }
        self.in_flight.store(1, Ordering::Relaxed);
        let head = self.head.load(Ordering::Relaxed);
        let idx = (head as usize) & BLACKBOX_MASK;
        if let Some(slot) = self.slots.get(idx) {
            slot.write(frame);
        }
        self.head.store(head.wrapping_add(1), Ordering::Release);
        self.total.fetch_add(1, Ordering::Relaxed);
        self.in_flight.store(0, Ordering::Release);
        if let Some(reason) = freeze_reason {
            self.fault_reason
                .store(u32::from(reason as u8), Ordering::Relaxed);
            self.frozen.store(FREEZE_PENDING, Ordering::Release);
        }
    }

    /// 低优先级后台封存：`FreezePending` 时计算头部/负载 CRC 并进入 `Sealed`。
    ///
    /// 幂等；由 `calib`/`monitor` 任务周期调用，返回本次是否完成封存。
    pub fn seal_if_pending(&self) -> bool {
        if self.frozen.load(Ordering::Acquire) != FREEZE_PENDING {
            return false;
        }
        self.seal();
        true
    }

    /// 故障路径冻结：记录原因（含撕裂位）、计算完整头部/负载 CRC，最后 `Release` 置 `Sealed`。
    ///
    /// 由 `#[panic_handler]` 与 `HardFault` 在关中断后调用；CPU 已停止，
    /// 可以同步承担 12 KiB CRC 而不影响 20 kHz 控制环。
    pub fn freeze_from_fault(&self, reason: TripReason) {
        let mut fault = u32::from(reason as u8);
        if self.in_flight.load(Ordering::Relaxed) != 0 {
            fault |= IN_FLIGHT_TEAR_BIT;
        }
        if self.frozen.load(Ordering::Relaxed) == RECORDING {
            self.fault_reason.store(fault, Ordering::Relaxed);
        }
        self.seal();
    }

    /// 当前运行期摘要（供低优先级 `monitor` 只读）。
    pub fn summary(&self) -> BlackboxSummary {
        BlackboxSummary {
            recovered: self.magic.load(Ordering::Acquire) == BLACKBOX_MAGIC,
            total: self.total.load(Ordering::Relaxed),
            frozen: self.frozen.load(Ordering::Acquire) != 0,
            corrupted: false,
            fault_reason: self.fault_reason.load(Ordering::Relaxed),
        }
    }

    fn seal(&self) {
        let payload = self.compute_payload_crc();
        let header = self.compute_header_crc();
        self.payload_crc.store(payload, Ordering::Relaxed);
        self.header_crc.store(header, Ordering::Relaxed);
        self.frozen.store(SEALED, Ordering::Release);
    }

    fn verify(&self) -> bool {
        self.header_crc.load(Ordering::Relaxed) == self.compute_header_crc()
            && self.payload_crc.load(Ordering::Relaxed) == self.compute_payload_crc()
    }

    fn compute_header_crc(&self) -> u32 {
        let mut hash = FNV_OFFSET_BASIS;
        hash = fnv1a_word(hash, self.magic.load(Ordering::Relaxed));
        hash = fnv1a_word(hash, self.head.load(Ordering::Relaxed));
        hash = fnv1a_word(hash, self.total.load(Ordering::Relaxed));
        hash = fnv1a_word(hash, self.fault_reason.load(Ordering::Relaxed));
        hash
    }

    /// 冷路径：只扫描已写入槽位，`#[inline(never)]` 避免撑大 `TIM1_UP_TIM16` 栈帧。
    #[cold]
    #[inline(never)]
    fn compute_payload_crc(&self) -> u32 {
        let total = self.total.load(Ordering::Relaxed) as usize;
        let written = if total > BLACKBOX_FRAMES {
            BLACKBOX_FRAMES
        } else {
            total
        };
        let mut hash = FNV_OFFSET_BASIS;
        for slot in self.slots.iter().take(written) {
            hash = fnv1a_word(hash, slot.w0.load(Ordering::Relaxed));
            hash = fnv1a_word(hash, slot.w1.load(Ordering::Relaxed));
            hash = fnv1a_word(hash, slot.w2.load(Ordering::Relaxed));
        }
        hash
    }

    fn reset_counters(&self) {
        self.head.store(0, Ordering::Relaxed);
        self.total.store(0, Ordering::Relaxed);
        self.frozen.store(RECORDING, Ordering::Relaxed);
        self.in_flight.store(0, Ordering::Relaxed);
        self.fault_reason.store(0, Ordering::Relaxed);
        self.header_crc.store(0, Ordering::Relaxed);
        self.payload_crc.store(0, Ordering::Relaxed);
    }

    fn wipe(&self) {
        self.reset_counters();
        self.magic.store(BLACKBOX_MAGIC, Ordering::Release);
    }
}

const fn fnv1a_word(mut hash: u32, word: u32) -> u32 {
    let mut i = 0u32;
    while i < 4 {
        let byte = (word >> (i * 8)) & 0xFF;
        hash ^= byte;
        hash = hash.wrapping_mul(FNV_PRIME);
        i += 1;
    }
    hash
}

/// 唯一黑匣子实例：链接在 `SRAM2` `.uninit.blackbox`（12 KiB + 28 B 头）。
#[link_section = ".uninit.blackbox"]
pub static BLACKBOX: Blackbox = Blackbox::new();
