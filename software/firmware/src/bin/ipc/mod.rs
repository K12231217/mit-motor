//! 跨任务通信：seqlock 快照、有界 SPSC 队列与原子握手槽。
//!
//! 除 `REARM_REQ` / `RAW_HEALTH_OK` 由 `current @8` 与 `calib @2` 双写、
//! `MIN_SESSION` 由 `calib @2` 与 `can @5` 双写（Acquire/Release 交接，见各访问器）外，
//! 每个槽位只有一个写者。队列满即丢并计数；快照读者只观察。

use core::sync::atomic::{AtomicU32, AtomicU8, Ordering};

use algorithms::TlsSampleInput;
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
use contracts::joint::protocol_faults::FaultCode;
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
use contracts::joint::protocol_icd::CLASSIC_CAN_MAX_BYTES;
#[cfg(not(feature = "hil-open-loop"))]
use contracts::joint::protocol_snapshot::{FastSnapshot, FastView};
use contracts::motor::protocol_safety::ActiveCalibration;
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
use contracts::motor::protocol_safety::TripReason;
use contracts::motor::protocol_types::Mode;
use motor_safety::{CalibrationBank, SafetyInterlock};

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
        self.words[0].store(frame.t_us, Ordering::Relaxed);
        self.words[1].store(frame.theta_e_rad.to_bits(), Ordering::Relaxed);
        self.words[2].store(frame.omega_e_rad_s.to_bits(), Ordering::Relaxed);
        self.words[3].store(frame.health_flags, Ordering::Relaxed);
        self.seq.store(seq.wrapping_add(2), Ordering::Release);
    }
    #[cfg(not(any(
        feature = "hil-enable-zero",
        feature = "hil-open-loop",
        feature = "hil-calib-rww"
    )))]
    fn read_once(&self) -> Option<EncFrame> {
        let s0 = self.seq.load(Ordering::Acquire);
        if s0 & 1 != 0 {
            return None;
        }
        let t_us = self.words[0].load(Ordering::Relaxed);
        let theta_e_rad = f32::from_bits(self.words[1].load(Ordering::Relaxed));
        let omega_e_rad_s = f32::from_bits(self.words[2].load(Ordering::Relaxed));
        let health_flags = self.words[3].load(Ordering::Relaxed);
        let s1 = self.seq.load(Ordering::Acquire);
        if s0 == s1 {
            Some(EncFrame {
                t_us,
                theta_e_rad,
                omega_e_rad_s,
                health_flags,
            })
        } else {
            None
        }
    }
}

static ENC_SNAPSHOT: EncSnapshot = EncSnapshot::new();
#[cfg(not(feature = "hil-open-loop"))]
static FAST_SNAPSHOT: FastSnapshot = FastSnapshot::empty();

/// 编码器快照写者：`ctrl @4`。
#[inline(always)]
pub(crate) fn publish_enc_frame(frame: &EncFrame) {
    ENC_SNAPSHOT.write(frame);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn read_enc_frame() -> Option<EncFrame> {
    ENC_SNAPSHOT.read_once()
}

/// 快照写者：`current @8`；读者重试直到拿到未被写者打断的整帧。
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

static SAFETY_INTERLOCK: SafetyInterlock = SafetyInterlock::new();
static CALIB_BANK: CalibrationBank = CalibrationBank::new();

#[inline(always)]
pub(crate) fn latch_interlock() {
    SAFETY_INTERLOCK.latch();
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn rearm_interlock() {
    SAFETY_INTERLOCK.rearm();
}

#[inline(always)]
pub(crate) fn interlock_latched() -> bool {
    SAFETY_INTERLOCK.is_latched()
}

/// 只有拿到安全许可的标定才能发布到 bank。
pub(crate) fn publish_calibration(cal: ActiveCalibration) -> bool {
    match SAFETY_INTERLOCK.authorize_promotion(&cal) {
        Some(permit) => CALIB_BANK.publish(cal, permit),
        None => false,
    }
}

/// `current @8` 读快照；写者在发布时已带许可。
#[inline(always)]
pub(crate) fn sync_calibration_into(known_gen: u32, out: &mut ActiveCalibration) -> bool {
    CALIB_BANK.snapshot_if_newer_into(known_gen, out)
}

#[inline(always)]
pub(crate) fn calibration_snapshot() -> Option<ActiveCalibration> {
    CALIB_BANK.snapshot()
}

static CURRENT_BEAT_US: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static CAN_BEAT_US: AtomicU32 = AtomicU32::new(0);

/// 写者：`init`（Release）；`current @8` 的每拍时间戳用 `stamp_current_beat`。
#[inline(always)]
pub(crate) fn publish_current_beat(us: u32) {
    CURRENT_BEAT_US.store(us, Ordering::Release);
}

/// ISR 内单调时间戳：读者只做新鲜度比较，Relaxed 足够。
#[inline(always)]
pub(crate) fn stamp_current_beat(us: u32) {
    CURRENT_BEAT_US.store(us, Ordering::Relaxed);
}

#[inline(always)]
pub(crate) fn current_beat_us() -> u32 {
    CURRENT_BEAT_US.load(Ordering::Acquire)
}

/// 写者：`can @5`（首发由 `init` 发布）。
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn publish_can_beat(us: u32) {
    CAN_BEAT_US.store(us, Ordering::Release);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn can_beat_us() -> u32 {
    CAN_BEAT_US.load(Ordering::Acquire)
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static SESSION_EPOCH: AtomicU32 = AtomicU32::new(1);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static CAN_SESSION_RESET: AtomicU32 = AtomicU32::new(0);

/// 写者：`can @5`（`bump_session`）；`calib @2` 读。
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn session_epoch() -> u32 {
    SESSION_EPOCH.load(Ordering::Acquire)
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn publish_session_epoch(epoch: u32) {
    SESSION_EPOCH.store(epoch, Ordering::Release);
}

/// 写者：`calib @2`；`can @5` 每拍用 `take_session_reset` 消费。
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn request_session_reset() {
    CAN_SESSION_RESET.store(1, Ordering::Release);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn take_session_reset() -> bool {
    CAN_SESSION_RESET.swap(0, Ordering::AcqRel) != 0
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static RUN_SESSION: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static RUN_TARGET_GEN: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static TARGET_PACKED: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static RUN_DEADLINE_US: AtomicU32 = AtomicU32::new(0);

/// 写者：`calib @2`；`current @8` 只读并据此放行 Run。
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn run_session() -> u32 {
    RUN_SESSION.load(Ordering::Acquire)
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn publish_run_session(session: u32) {
    RUN_SESSION.store(session, Ordering::Release);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn run_target_gen() -> u32 {
    RUN_TARGET_GEN.load(Ordering::Acquire)
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn bump_run_target_gen() {
    RUN_TARGET_GEN.fetch_add(1, Ordering::Release);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn reset_run_target_gen() {
    RUN_TARGET_GEN.store(0, Ordering::Release);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn target_packed() -> u32 {
    TARGET_PACKED.load(Ordering::Relaxed)
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn publish_target_packed(packed: u32) {
    TARGET_PACKED.store(packed, Ordering::Relaxed);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn run_deadline_us() -> u32 {
    RUN_DEADLINE_US.load(Ordering::Relaxed)
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn publish_run_deadline(deadline_us: u32) {
    RUN_DEADLINE_US.store(deadline_us, Ordering::Relaxed);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static ACTIVE_SESSION: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static BRIDGE_ON: AtomicU32 = AtomicU32::new(0);

/// 写者：`current @8`（`revoke_run`/`service_recovery`/`update_encoder_view`）；`can @5` 只读。
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn active_session() -> u32 {
    ACTIVE_SESSION.load(Ordering::Acquire)
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn publish_active_session(session: u32) {
    ACTIVE_SESSION.store(session, Ordering::Relaxed);
}

/// 写者：`current @8`。
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn bridge_on() -> bool {
    BRIDGE_ON.load(Ordering::Relaxed) != 0
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn set_bridge_on(on: bool) {
    BRIDGE_ON.store(u32::from(on), Ordering::Relaxed);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static REARM_REQ: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static REARM_SESSION: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static REARM_ACK: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static RAW_HEALTH_OK: AtomicU32 = AtomicU32::new(0);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static FAULT_FREE_SINCE_US: AtomicU32 = AtomicU32::new(0);

/// `REARM_REQ` 双写者：`calib @2` 在 `request_clear` 发起握手，`current @8` 在健康
/// 失效/会话过期时撤销；两侧都会清零。
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn rearm_request() -> u32 {
    REARM_REQ.load(Ordering::Acquire)
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn publish_rearm_request(request: u32) {
    REARM_REQ.store(request, Ordering::Release);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn clear_rearm_request() {
    REARM_REQ.store(0, Ordering::Release);
}

/// `calib @2` 同任务内清零后立刻自读，可省 Release 栅栏。
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn clear_rearm_request_relaxed() {
    REARM_REQ.store(0, Ordering::Relaxed);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn rearm_session() -> u32 {
    REARM_SESSION.load(Ordering::Acquire)
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn publish_rearm_session(session: u32) {
    REARM_SESSION.store(session, Ordering::Release);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn rearm_ack() -> u32 {
    REARM_ACK.load(Ordering::Acquire)
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn publish_rearm_ack(request: u32) {
    REARM_ACK.store(request, Ordering::Release);
}

/// `RAW_HEALTH_OK` 双写者：`current @8` 判原始健康，`calib @2` 在握手/复位时清零；
/// 双方只用 Relaxed 布尔门，不据此搬运数据。
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn raw_health_ok() -> bool {
    RAW_HEALTH_OK.load(Ordering::Relaxed) != 0
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn set_raw_health(ok: bool) {
    RAW_HEALTH_OK.store(u32::from(ok), Ordering::Relaxed);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn fault_free_since_us() -> u32 {
    FAULT_FREE_SINCE_US.load(Ordering::Relaxed)
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn mark_fault_free_since(now_us: u32) {
    FAULT_FREE_SINCE_US.store(now_us, Ordering::Relaxed);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static MIN_SESSION: AtomicU32 = AtomicU32::new(0);

/// `MIN_SESSION` 双写者：`calib @2` 在故障/换代时抬升，`can @5` 在会话 bump 时发布；
/// 读者用它做回绕安全的会话下限比较。
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn min_session() -> u32 {
    MIN_SESSION.load(Ordering::Acquire)
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn publish_min_session(session: u32) {
    MIN_SESSION.store(session, Ordering::Release);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn set_min_session_relaxed(session: u32) {
    MIN_SESSION.store(session, Ordering::Relaxed);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static SAFETY_REASON_ATOMIC: AtomicU32 = AtomicU32::new(0xFF);

/// 写者：`current @8`；`calib @2` 经 `safety_reason` 只读。
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn publish_safety_reason(reason: TripReason) {
    SAFETY_REASON_ATOMIC.store(reason as u32, Ordering::Relaxed);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn safety_reason() -> Option<TripReason> {
    TripReason::from_u8(SAFETY_REASON_ATOMIC.load(Ordering::Relaxed) as u8)
}

static MODE_ATOMIC: AtomicU8 = AtomicU8::new(Mode::SelfTest as u8);
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static FAULT_CODE_ATOMIC: AtomicU8 = AtomicU8::new(FaultCode::None as u8);
static SUPERVISOR_FAULT: AtomicU32 = AtomicU32::new(0);

/// 写者：`calib @2`；`can @5` 与 `ctrl @4` 读。
#[inline(always)]
pub(crate) fn publish_mode(mode: Mode) {
    MODE_ATOMIC.store(mode.as_u8(), Ordering::Release);
}

#[inline(always)]
pub(crate) fn mode() -> Mode {
    Mode::from_u8(MODE_ATOMIC.load(Ordering::Acquire)).unwrap_or(Mode::Standby)
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn mode_u8_relaxed() -> u8 {
    MODE_ATOMIC.load(Ordering::Relaxed)
}

/// 写者：`calib @2`；`can @5` 读。
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn publish_fault_code(code: u8) {
    FAULT_CODE_ATOMIC.store(code, Ordering::Relaxed);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn fault_code() -> Option<FaultCode> {
    FaultCode::from_u8(FAULT_CODE_ATOMIC.load(Ordering::Relaxed))
}

/// 写者：`calib @2`；`current @8` 读。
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

/// 写者：`current @8`；满即丢并计数。
#[inline(always)]
pub(crate) fn push_calib_sample(input: TlsSampleInput) {
    CALIB_QUEUE.push(input);
}

#[inline(always)]
pub(crate) fn pop_calib_sample() -> Option<TlsSampleInput> {
    CALIB_QUEUE.pop()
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
const CMD_QUEUE_LEN: usize = contracts::joint::config_budget::CMD_Q;
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
const _: () = assert!(CMD_QUEUE_LEN.is_power_of_two());

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[derive(Clone, Copy)]
pub(crate) struct QueuedCmd {
    pub(crate) raw: [u8; CLASSIC_CAN_MAX_BYTES],
    pub(crate) rx_us: u32,
    pub(crate) session_gen: u32,
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
struct CmdQueueSlot {
    w0: AtomicU32,
    w1: AtomicU32,
    w2: AtomicU32,
    w3: AtomicU32,
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
impl CmdQueueSlot {
    const fn new() -> Self {
        Self {
            w0: AtomicU32::new(0),
            w1: AtomicU32::new(0),
            w2: AtomicU32::new(0),
            w3: AtomicU32::new(0),
        }
    }
    #[inline]
    fn write(&self, cmd: QueuedCmd) {
        let [a0, a1, a2, a3, b0, b1, b2, b3] = cmd.raw;
        self.w0
            .store(u32::from_le_bytes([a0, a1, a2, a3]), Ordering::Relaxed);
        self.w1
            .store(u32::from_le_bytes([b0, b1, b2, b3]), Ordering::Relaxed);
        self.w2.store(cmd.rx_us, Ordering::Relaxed);
        self.w3.store(cmd.session_gen, Ordering::Relaxed);
    }
    #[inline]
    fn read(&self) -> QueuedCmd {
        let [a0, a1, a2, a3] = self.w0.load(Ordering::Relaxed).to_le_bytes();
        let [b0, b1, b2, b3] = self.w1.load(Ordering::Relaxed).to_le_bytes();
        QueuedCmd {
            raw: [a0, a1, a2, a3, b0, b1, b2, b3],
            rx_us: self.w2.load(Ordering::Relaxed),
            session_gen: self.w3.load(Ordering::Relaxed),
        }
    }
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
struct CmdQueue {
    head: AtomicU32,
    tail: AtomicU32,
    dropped: AtomicU32,
    slots: [CmdQueueSlot; CMD_QUEUE_LEN],
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
impl CmdQueue {
    const fn new() -> Self {
        Self {
            head: AtomicU32::new(0),
            tail: AtomicU32::new(0),
            dropped: AtomicU32::new(0),
            slots: [const { CmdQueueSlot::new() }; CMD_QUEUE_LEN],
        }
    }
    fn push(&self, cmd: QueuedCmd) {
        let head = self.head.load(Ordering::Relaxed);
        let tail = self.tail.load(Ordering::Acquire);
        if head.wrapping_sub(tail) >= CMD_QUEUE_LEN as u32 {
            self.dropped.fetch_add(1, Ordering::Relaxed);
            return;
        }
        let idx = (head as usize) & (CMD_QUEUE_LEN - 1);
        if let Some(slot) = self.slots.get(idx) {
            slot.write(cmd);
        }
        self.head.store(head.wrapping_add(1), Ordering::Release);
    }
    fn pop(&self) -> Option<QueuedCmd> {
        let tail = self.tail.load(Ordering::Relaxed);
        let head = self.head.load(Ordering::Acquire);
        if tail == head {
            return None;
        }
        let idx = (tail as usize) & (CMD_QUEUE_LEN - 1);
        let slot = self.slots.get(idx)?;
        let cmd = slot.read();
        self.tail.store(tail.wrapping_add(1), Ordering::Release);
        Some(cmd)
    }
    fn dropped(&self) -> u32 {
        self.dropped.load(Ordering::Relaxed)
    }
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
static CMD_QUEUE: CmdQueue = CmdQueue::new();

/// 写者：`can @5`；满即丢并计数。
#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn push_cmd(cmd: QueuedCmd) {
    CMD_QUEUE.push(cmd);
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn pop_cmd() -> Option<QueuedCmd> {
    CMD_QUEUE.pop()
}

#[cfg(not(any(
    feature = "hil-enable-zero",
    feature = "hil-open-loop",
    feature = "hil-calib-rww"
)))]
#[inline(always)]
pub(crate) fn cmd_dropped() -> u32 {
    CMD_QUEUE.dropped()
}
