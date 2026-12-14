use core::mem::size_of;
use core::sync::atomic::{AtomicU32, Ordering};

use contracts::motor::protocol_safety::{RawTraceFrame, TripReason};

pub const BLACKBOX_FRAMES: usize = 1024;
const BLACKBOX_MASK: usize = BLACKBOX_FRAMES - 1;
const BLACKBOX_MAGIC: u32 = 0xB1AC_B0C2;

const FNV_OFFSET_BASIS: u32 = 0x811C_9DC5;
const FNV_PRIME: u32 = 0x0100_0193;

const RECORDING: u32 = 0;
const FREEZE_PENDING: u32 = 1;
const SEALED: u32 = 2;

const IN_FLIGHT_TEAR_BIT: u32 = 1 << 31;

const _: () = assert!(BLACKBOX_FRAMES.is_power_of_two());
const _: () = assert!(size_of::<RawTraceFrame>() == 12);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum ResetCause {
    BrownOut = 0,
    FaultOrSoftware = 1,
    PinReset = 2,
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

#[derive(Clone, Copy)]
pub struct BlackboxSummary {
    pub recovered: bool,
    pub total: u32,
    pub frozen: bool,
    pub corrupted: bool,
    pub fault_reason: u32,
}

impl BlackboxSummary {
    const fn no_evidence(recovered: bool, corrupted: bool) -> Self {
        Self {
            recovered,
            total: 0,
            frozen: false,
            corrupted,
            fault_reason: 0,
        }
    }
}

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
    pub fn init_or_recover(&self, reset_cause: ResetCause) -> BlackboxSummary {
        if reset_cause == ResetCause::BrownOut
            || self.magic.load(Ordering::Acquire) != BLACKBOX_MAGIC
        {
            self.wipe();
            return BlackboxSummary::no_evidence(false, false);
        }
        let state = self.frozen.load(Ordering::Acquire);
        let total = self.total.load(Ordering::Relaxed);
        let fault_reason = self.fault_reason.load(Ordering::Relaxed);
        match state {
            SEALED if self.verify() => BlackboxSummary {
                recovered: true,
                total,
                frozen: true,
                corrupted: false,
                fault_reason,
            },
            SEALED | FREEZE_PENDING => {
                self.wipe();
                BlackboxSummary::no_evidence(false, true)
            }
            _ => {
                self.reset_counters();
                self.magic.store(BLACKBOX_MAGIC, Ordering::Release);
                BlackboxSummary::no_evidence(true, false)
            }
        }
    }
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
    pub fn seal_if_pending(&self) -> bool {
        if self.frozen.load(Ordering::Acquire) != FREEZE_PENDING {
            return false;
        }
        self.seal();
        true
    }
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
            for word in [
                slot.w0.load(Ordering::Relaxed),
                slot.w1.load(Ordering::Relaxed),
                slot.w2.load(Ordering::Relaxed),
            ] {
                let mut shift = 0u32;
                while shift < 32 {
                    hash ^= (word >> shift) & 0xFF;
                    hash = hash.wrapping_mul(FNV_PRIME);
                    shift += 8;
                }
            }
            // 冷路径：屏障阻止 LLVM 展开槽循环（不生成指令），把体积压在 ~0.5 KiB。
            core::sync::atomic::compiler_fence(Ordering::Acquire);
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

#[link_section = ".uninit.blackbox"]
pub static BLACKBOX: Blackbox = Blackbox::new();
