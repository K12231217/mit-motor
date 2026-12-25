//! 跨任务通信：seqlock 快照、通用有界 SPSC 队列与原子握手槽。
//!
//! 除 `REARM_REQ` / `RAW_HEALTH_OK` 由 `current @8` 与 `calib @2` 双写、
//! `MIN_SESSION` 由 `calib @2` 与 `can @5` 双写（Acquire/Release 交接）外，
//! 每个槽位只有一个写者。队列满即丢并计数；快照读者只观察。

use core::sync::atomic::{AtomicU32, AtomicU8, Ordering};

use algorithms::TlsSampleInput;
#[cfg(not(feature = "hil-open-loop"))]
use contracts::joint::protocol_snapshot::{FastSnapshot, FastView};
use contracts::motor::protocol_safety::ActiveCalibration;
use contracts::motor::protocol_types::Mode;
use motor_safety::{CalibrationBank, SafetyInterlock};

/// 通用无锁 SPSC 环形队列（`W` 个 `u32` 字/槽，容量 `N` 必须为 2 的幂）。
struct Ring<const W: usize, const N: usize> {
    head: AtomicU32,
    tail: AtomicU32,
    dropped: AtomicU32,
    slots: [[AtomicU32; W]; N],
}

impl<const W: usize, const N: usize> Ring<W, N> {
    const fn new() -> Self {
        Self {
            head: AtomicU32::new(0),
            tail: AtomicU32::new(0),
            dropped: AtomicU32::new(0),
            slots: [const { [const { AtomicU32::new(0) }; W] }; N],
        }
    }
    #[inline]
    fn push(&self, words: [u32; W]) {
        let head = self.head.load(Ordering::Relaxed);
        let tail = self.tail.load(Ordering::Acquire);
        if head.wrapping_sub(tail) >= N as u32 {
            self.dropped.fetch_add(1, Ordering::Relaxed);
            return;
        }
        if let Some(slot) = self.slots.get((head as usize) & (N - 1)) {
            for (dst, src) in slot.iter().zip(words) {
                dst.store(src, Ordering::Relaxed);
            }
        }
        self.head.store(head.wrapping_add(1), Ordering::Release);
    }
    #[inline]
    fn pop(&self) -> Option<[u32; W]> {
        let tail = self.tail.load(Ordering::Relaxed);
        let head = self.head.load(Ordering::Acquire);
        if tail == head {
            return None;
        }
        let slot = self.slots.get((tail as usize) & (N - 1))?;
        let mut out = [0u32; W];
        for (dst, src) in out.iter_mut().zip(slot.iter()) {
            *dst = src.load(Ordering::Relaxed);
        }
        self.tail.store(tail.wrapping_add(1), Ordering::Release);
        Some(out)
    }
    #[inline(always)]
    fn dropped(&self) -> u32 {
        self.dropped.load(Ordering::Relaxed)
    }
}

/// 编码器快照（`ctrl @4` 写）。
#[derive(Clone, Copy, Debug)]
pub(crate) struct EncFrame {
    pub(crate) t_us: u32,
    pub(crate) theta_e_rad: f32,
    pub(crate) omega_e_rad_s: f32,
    pub(crate) health_flags: u32,
}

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
    fn write(&self, frame: &EncFrame) {
        let seq = self.seq.load(Ordering::Relaxed);
        self.seq.store(seq.wrapping_add(1), Ordering::Release);
        core::sync::atomic::compiler_fence(Ordering::Release);
        let data = [
            frame.t_us,
            frame.theta_e_rad.to_bits(),
            frame.omega_e_rad_s.to_bits(),
            frame.health_flags,
        ];
        for (dst, src) in self.words.iter().zip(data) {
            dst.store(src, Ordering::Relaxed);
        }
        self.seq.store(seq.wrapping_add(2), Ordering::Release);
    }
}

static ENC_SNAPSHOT: EncSnapshot = EncSnapshot::new();
#[cfg(not(feature = "hil-open-loop"))]
static FAST_SNAPSHOT: FastSnapshot = FastSnapshot::empty();
static SAFETY_INTERLOCK: SafetyInterlock = SafetyInterlock::new();
static CALIB_BANK: CalibrationBank = CalibrationBank::new();

#[inline(always)]
pub(crate) fn publish_enc_frame(frame: &EncFrame) {
    ENC_SNAPSHOT.write(frame);
}

#[cfg(not(feature = "hil-open-loop"))]
#[inline(always)]
pub(crate) fn publish_fast(view: &FastView) {
    FAST_SNAPSHOT.write(view);
}

#[cfg(not(feature = "hil-open-loop"))]
#[inline(always)]
pub(crate) fn fast_snapshot() -> Option<FastView> {
    FAST_SNAPSHOT.read_retry()
}

#[inline(always)]
pub(crate) fn latch_interlock() {
    SAFETY_INTERLOCK.latch();
}

#[inline(always)]
pub(crate) fn interlock_latched() -> bool {
    SAFETY_INTERLOCK.is_latched()
}

pub(crate) fn publish_calibration(cal: ActiveCalibration) -> bool {
    match SAFETY_INTERLOCK.authorize_promotion(&cal) {
        Some(permit) => CALIB_BANK.publish(cal, permit),
        None => false,
    }
}

#[inline(always)]
pub(crate) fn sync_calibration_into(known_gen: u32, out: &mut ActiveCalibration) -> bool {
    CALIB_BANK.snapshot_if_newer_into(known_gen, out)
}

#[inline(always)]
pub(crate) fn calibration_snapshot() -> Option<ActiveCalibration> {
    CALIB_BANK.snapshot()
}

static CURRENT_BEAT_US: AtomicU32 = AtomicU32::new(0);
static MODE_ATOMIC: AtomicU8 = AtomicU8::new(Mode::SelfTest as u8);
static SUPERVISOR_FAULT: AtomicU32 = AtomicU32::new(0);

#[inline(always)]
pub(crate) fn publish_current_beat(us: u32) {
    CURRENT_BEAT_US.store(us, Ordering::Release);
}
#[inline(always)]
pub(crate) fn stamp_current_beat(us: u32) {
    CURRENT_BEAT_US.store(us, Ordering::Relaxed);
}
#[inline(always)]
pub(crate) fn current_beat_us() -> u32 {
    CURRENT_BEAT_US.load(Ordering::Acquire)
}
#[inline(always)]
pub(crate) fn publish_mode(mode: Mode) {
    MODE_ATOMIC.store(mode.as_u8(), Ordering::Release);
}
#[inline(always)]
pub(crate) fn mode() -> Mode {
    Mode::from_u8(MODE_ATOMIC.load(Ordering::Acquire)).unwrap_or(Mode::Standby)
}
#[inline(always)]
pub(crate) fn supervisor_faulted() -> bool {
    SUPERVISOR_FAULT.load(Ordering::Relaxed) != 0
}
#[inline(always)]
pub(crate) fn set_supervisor_fault(faulted: bool) {
    SUPERVISOR_FAULT.store(u32::from(faulted), Ordering::Relaxed);
}

const CALIB_QUEUE_LEN: usize = 64;
const _: () = assert!(CALIB_QUEUE_LEN.is_power_of_two());
static CALIB_QUEUE: Ring<2, CALIB_QUEUE_LEN> = Ring::new();

#[inline(always)]
pub(crate) fn push_calib_sample(input: TlsSampleInput) {
    let flags = u32::from(input.window_all_three)
        | (u32::from(input.reconstructed) << 1)
        | (u32::from(input.rail_clip) << 2);
    CALIB_QUEUE.push([
        u32::from(input.code[0]) | (u32::from(input.code[1]) << 16),
        u32::from(input.code[2]) | (flags << 16),
    ]);
}

#[inline(always)]
pub(crate) fn pop_calib_sample() -> Option<TlsSampleInput> {
    let [w0, w1] = CALIB_QUEUE.pop()?;
    let flags = w1 >> 16;
    Some(TlsSampleInput {
        code: [
            (w0 & 0xFFFF) as u16,
            (w0 >> 16) as u16,
            (w1 & 0xFFFF) as u16,
        ],
        window_all_three: flags & 1 != 0,
        reconstructed: flags & 2 != 0,
        rail_clip: flags & 4 != 0,
    })
}

#[inline(always)]
pub(crate) fn calib_dropped() -> u32 {
    CALIB_QUEUE.dropped()
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
mod normal {
    use super::*;
    use contracts::joint::protocol_faults::FaultCode;
    use contracts::joint::protocol_icd::CLASSIC_CAN_MAX_BYTES;
    use contracts::motor::protocol_safety::TripReason;

    macro_rules! u32_slot {
        ($static_name:ident, $init:expr, $get:ident, $set:ident, $load:ident, $store:ident) => {
            static $static_name: AtomicU32 = AtomicU32::new($init);
            #[inline(always)]
            pub(crate) fn $get() -> u32 {
                $static_name.load(Ordering::$load)
            }
            #[inline(always)]
            pub(crate) fn $set(v: u32) {
                $static_name.store(v, Ordering::$store);
            }
        };
    }

    u32_slot!(
        CAN_BEAT_US,
        0,
        can_beat_us,
        publish_can_beat,
        Acquire,
        Release
    );
    u32_slot!(
        SESSION_EPOCH,
        1,
        session_epoch,
        publish_session_epoch,
        Acquire,
        Release
    );
    u32_slot!(
        RUN_SESSION,
        0,
        run_session,
        publish_run_session,
        Acquire,
        Release
    );
    u32_slot!(
        TARGET_PACKED,
        0,
        target_packed,
        publish_target_packed,
        Relaxed,
        Relaxed
    );
    u32_slot!(
        RUN_DEADLINE_US,
        0,
        run_deadline_us,
        publish_run_deadline,
        Relaxed,
        Relaxed
    );
    u32_slot!(
        ACTIVE_SESSION,
        0,
        active_session,
        publish_active_session,
        Acquire,
        Relaxed
    );
    u32_slot!(
        REARM_REQ,
        0,
        rearm_request,
        publish_rearm_request,
        Acquire,
        Release
    );
    u32_slot!(
        REARM_SESSION,
        0,
        rearm_session,
        publish_rearm_session,
        Acquire,
        Release
    );
    u32_slot!(REARM_ACK, 0, rearm_ack, publish_rearm_ack, Acquire, Release);
    u32_slot!(
        FAULT_FREE_SINCE_US,
        0,
        fault_free_since_us,
        mark_fault_free_since,
        Relaxed,
        Relaxed
    );
    u32_slot!(
        MIN_SESSION,
        0,
        min_session,
        publish_min_session,
        Acquire,
        Release
    );

    static CAN_SESSION_RESET: AtomicU32 = AtomicU32::new(0);
    static RUN_TARGET_GEN: AtomicU32 = AtomicU32::new(0);
    static BRIDGE_ON: AtomicU32 = AtomicU32::new(0);
    static RAW_HEALTH_OK: AtomicU32 = AtomicU32::new(0);
    static SAFETY_REASON_ATOMIC: AtomicU32 = AtomicU32::new(0xFF);
    static FAULT_CODE_ATOMIC: AtomicU8 = AtomicU8::new(FaultCode::None as u8);

    #[inline(always)]
    pub(crate) fn read_enc_frame() -> Option<EncFrame> {
        let s0 = ENC_SNAPSHOT.seq.load(Ordering::Acquire);
        if s0 & 1 != 0 {
            return None;
        }
        let w = &ENC_SNAPSHOT.words;
        let frame = EncFrame {
            t_us: w[0].load(Ordering::Relaxed),
            theta_e_rad: f32::from_bits(w[1].load(Ordering::Relaxed)),
            omega_e_rad_s: f32::from_bits(w[2].load(Ordering::Relaxed)),
            health_flags: w[3].load(Ordering::Relaxed),
        };
        (s0 == ENC_SNAPSHOT.seq.load(Ordering::Acquire)).then_some(frame)
    }

    #[inline(always)]
    pub(crate) fn rearm_interlock() {
        SAFETY_INTERLOCK.rearm();
    }
    #[inline(always)]
    pub(crate) fn request_session_reset() {
        CAN_SESSION_RESET.store(1, Ordering::Release);
    }
    #[inline(always)]
    pub(crate) fn take_session_reset() -> bool {
        CAN_SESSION_RESET.swap(0, Ordering::AcqRel) != 0
    }
    #[inline(always)]
    pub(crate) fn run_target_gen() -> u32 {
        RUN_TARGET_GEN.load(Ordering::Acquire)
    }
    #[inline(always)]
    pub(crate) fn bump_run_target_gen() {
        RUN_TARGET_GEN.fetch_add(1, Ordering::Release);
    }
    #[inline(always)]
    pub(crate) fn reset_run_target_gen() {
        RUN_TARGET_GEN.store(0, Ordering::Release);
    }
    #[inline(always)]
    pub(crate) fn bridge_on() -> bool {
        BRIDGE_ON.load(Ordering::Relaxed) != 0
    }
    #[inline(always)]
    pub(crate) fn set_bridge_on(on: bool) {
        BRIDGE_ON.store(u32::from(on), Ordering::Relaxed);
    }
    #[inline(always)]
    pub(crate) fn clear_rearm_request() {
        REARM_REQ.store(0, Ordering::Release);
    }
    #[inline(always)]
    pub(crate) fn clear_rearm_request_relaxed() {
        REARM_REQ.store(0, Ordering::Relaxed);
    }
    #[inline(always)]
    pub(crate) fn raw_health_ok() -> bool {
        RAW_HEALTH_OK.load(Ordering::Relaxed) != 0
    }
    #[inline(always)]
    pub(crate) fn set_raw_health(ok: bool) {
        RAW_HEALTH_OK.store(u32::from(ok), Ordering::Relaxed);
    }
    #[inline(always)]
    pub(crate) fn set_min_session_relaxed(session: u32) {
        MIN_SESSION.store(session, Ordering::Relaxed);
    }
    #[inline(always)]
    pub(crate) fn publish_safety_reason(reason: TripReason) {
        SAFETY_REASON_ATOMIC.store(reason as u32, Ordering::Relaxed);
    }
    #[inline(always)]
    pub(crate) fn safety_reason() -> Option<TripReason> {
        TripReason::from_u8(SAFETY_REASON_ATOMIC.load(Ordering::Relaxed) as u8)
    }
    #[inline(always)]
    pub(crate) fn mode_u8_relaxed() -> u8 {
        MODE_ATOMIC.load(Ordering::Relaxed)
    }
    #[inline(always)]
    pub(crate) fn publish_fault_code(code: u8) {
        FAULT_CODE_ATOMIC.store(code, Ordering::Relaxed);
    }
    #[inline(always)]
    pub(crate) fn fault_code() -> Option<FaultCode> {
        FaultCode::from_u8(FAULT_CODE_ATOMIC.load(Ordering::Relaxed))
    }

    const CMD_QUEUE_LEN: usize = contracts::joint::config_budget::CMD_Q;
    const _: () = assert!(CMD_QUEUE_LEN.is_power_of_two());
    static CMD_QUEUE: Ring<4, CMD_QUEUE_LEN> = Ring::new();

    #[derive(Clone, Copy)]
    pub(crate) struct QueuedCmd {
        pub(crate) raw: [u8; CLASSIC_CAN_MAX_BYTES],
        pub(crate) rx_us: u32,
        pub(crate) session_gen: u32,
    }

    #[inline(always)]
    pub(crate) fn push_cmd(cmd: QueuedCmd) {
        let [a0, a1, a2, a3, b0, b1, b2, b3] = cmd.raw;
        CMD_QUEUE.push([
            u32::from_le_bytes([a0, a1, a2, a3]),
            u32::from_le_bytes([b0, b1, b2, b3]),
            cmd.rx_us,
            cmd.session_gen,
        ]);
    }

    #[inline(always)]
    pub(crate) fn pop_cmd() -> Option<QueuedCmd> {
        let [w0, w1, rx_us, session_gen] = CMD_QUEUE.pop()?;
        let [a0, a1, a2, a3] = w0.to_le_bytes();
        let [b0, b1, b2, b3] = w1.to_le_bytes();
        Some(QueuedCmd {
            raw: [a0, a1, a2, a3, b0, b1, b2, b3],
            rx_us,
            session_gen,
        })
    }

    #[inline(always)]
    pub(crate) fn cmd_dropped() -> u32 {
        CMD_QUEUE.dropped()
    }
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
pub(crate) use normal::*;
