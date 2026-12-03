//! 安全监督与标定发布：私有构造令牌、双缓冲原子标定库、显式锁存状态机。
//!
//! 依赖方向：本模块只 `use contracts::...`。`algorithms` 产出
//! [`ShadowCandidate`](contracts::ShadowCandidate)，组合根拿到
//! [`PromotionPermit`] 后调用 [`CalibrationBank::publish`]；`foc-fast-core` 只消费
//! [`ActiveCalibration`] 快照值。三个纯 crate 之间没有依赖边。

use core::sync::atomic::{AtomicU32, AtomicU8, Ordering};

use contracts::motor::protocol_safety::{
    ActiveCalibration, SafetyState, SafetyVerdict, TripReason,
};
use contracts::Duty;

/// 每条标定快照占用的原子字数（32 字节）。
const BANK_WORDS: usize = 8;

/// 全零 bank：`snapshot` 会因 CRC 不符返回 `None`，不会被误当成有效标定。
///
/// 用函数而不是 `const` 项，避免把带内部可变性的原子数组提升为命名常量。
const fn empty_bank() -> [AtomicU32; BANK_WORDS] {
    [
        AtomicU32::new(0),
        AtomicU32::new(0),
        AtomicU32::new(0),
        AtomicU32::new(0),
        AtomicU32::new(0),
        AtomicU32::new(0),
        AtomicU32::new(0),
        AtomicU32::new(0),
    ]
}

/// 标定发布许可。
///
/// `_seal` 字段私有，只有 [`SafetySupervisor`] 能签发；`algorithms` 与 `bsp` 都无法
/// 构造它，因此 [`CalibrationBank::publish`] 是唯一的公开写入口。
///
/// 外部 crate 不能伪造：
///
/// ```compile_fail
/// let _ = motor_safety::PromotionPermit { _seal: () };
/// ```
#[derive(Debug)]
pub struct PromotionPermit {
    _seal: (),
}

/// PWM 占空比许可。
///
/// 只有 [`SafetySupervisor::validate_duty`] 在 `Armed` 状态返回它；Wave 2 的 `bsp` /
/// `firmware` 写 CCR 前必须持有该令牌。
///
/// 外部 crate 不能伪造：
///
/// ```compile_fail
/// let _ = motor_safety::PwmGateToken { _seal: () };
/// ```
#[derive(Debug)]
pub struct PwmGateToken {
    _seal: (),
}

/// 双缓冲标定库：写非活动 bank，`Release` 切换，`Acquire` 读取并校验 CRC。
///
/// 只有 `publish` 是公开写入口，且它要求 [`PromotionPermit`]。读路径无锁：
/// 每次 `snapshot` 最多重试 3 次，读到发布中途的字时 CRC 校验失败并重试。
pub struct CalibrationBank {
    bank0: [AtomicU32; BANK_WORDS],
    bank1: [AtomicU32; BANK_WORDS],
    active: AtomicU8,
}

impl CalibrationBank {
    /// 空库：`snapshot` 返回 `None`，直到第一次成功 `publish`。
    pub const fn new() -> Self {
        Self {
            bank0: empty_bank(),
            bank1: empty_bank(),
            active: AtomicU8::new(0),
        }
    }

    /// 发布一条标定快照。
    ///
    /// 先校验 CRC（拒绝被篡改或构造错误的快照），再以 `Relaxed` 写非活动 bank，
    /// 最后以 `Release` 切换 `active`。返回 `false` 表示 CRC 不通过，库保持不变。
    pub fn publish(&self, cal: ActiveCalibration, _permit: PromotionPermit) -> bool {
        if !cal.is_valid() {
            return false;
        }
        let active = self.active.load(Ordering::Acquire) & 1;
        let target = active ^ 1;
        let bank = if target == 0 {
            &self.bank0
        } else {
            &self.bank1
        };
        write_bank(bank, cal.to_words());
        self.active.store(target, Ordering::Release);
        true
    }

    /// 读当前活动快照；CRC 校验失败或从未发布时返回 `None`。
    pub fn snapshot(&self) -> Option<ActiveCalibration> {
        for _ in 0..3 {
            let active = self.active.load(Ordering::Acquire) & 1;
            let bank = if active == 0 {
                &self.bank0
            } else {
                &self.bank1
            };
            let words = read_bank(bank);
            if (self.active.load(Ordering::Acquire) & 1) != active {
                continue;
            }
            let cal = ActiveCalibration::from_words(words);
            if cal.is_valid() {
                return Some(cal);
            }
        }
        None
    }
}

impl Default for CalibrationBank {
    fn default() -> Self {
        Self::new()
    }
}

fn read_bank(bank: &[AtomicU32; BANK_WORDS]) -> [u32; BANK_WORDS] {
    let mut out = [0u32; BANK_WORDS];
    for (slot, word) in bank.iter().zip(out.iter_mut()) {
        *word = slot.load(Ordering::Relaxed);
    }
    out
}

fn write_bank(bank: &[AtomicU32; BANK_WORDS], words: [u32; BANK_WORDS]) {
    for (slot, word) in bank.iter().zip(words) {
        slot.store(word, Ordering::Relaxed);
    }
}

/// 安全监督：显式锁存的 `Armed → Tripped → Latched` 骨架。
///
/// Wave 0 只实现状态机与令牌签发；`rho`、原始过流、轨贴与 ADC 超时判据在
/// Wave 1 Slice S 补齐。
pub struct SafetySupervisor {
    state: SafetyState,
    reason: Option<TripReason>,
}

impl SafetySupervisor {
    /// 上电默认 `Armed`，无原因。
    pub const fn new() -> Self {
        Self {
            state: SafetyState::Armed,
            reason: None,
        }
    }

    /// 当前状态。
    pub const fn state(&self) -> SafetyState {
        self.state
    }

    /// 首次跳闸原因；`Armed` 时为 `None`。
    pub const fn reason(&self) -> Option<TripReason> {
        self.reason
    }

    /// 当前结论。
    pub const fn verdict(&self) -> SafetyVerdict {
        SafetyVerdict {
            state: self.state,
            reason: self.reason,
        }
    }

    /// 记录一次跳闸：`Armed → Tripped`，再次跳闸 `Tripped → Latched`。
    ///
    /// 首次原因保留，后续原因不覆盖：锁存后的诊断应指向第一现场。
    pub fn trip(&mut self, reason: TripReason) -> SafetyVerdict {
        match self.state {
            SafetyState::Armed => {
                self.state = SafetyState::Tripped;
                self.reason = Some(reason);
            }
            SafetyState::Tripped => {
                self.state = SafetyState::Latched;
            }
            SafetyState::Latched => {}
        }
        self.verdict()
    }

    /// 强制锁存；只有已离开 `Armed` 才有效。
    pub fn latch(&mut self) -> SafetyVerdict {
        if self.state != SafetyState::Armed {
            self.state = SafetyState::Latched;
        }
        self.verdict()
    }

    /// 显式复位：只有 `Latched` 能回到 `Armed`，并清空原因。
    pub fn rearm(&mut self) -> bool {
        if self.state != SafetyState::Latched {
            return false;
        }
        self.state = SafetyState::Armed;
        self.reason = None;
        true
    }

    /// 校验一次占空比输出；`Armed` 之外一律拒绝。
    ///
    /// Wave 1 会在这里加入 `rho`、原始过流与轨贴判据；Wave 0 只做状态门。
    pub fn validate_duty(&mut self, duty: Duty) -> Result<PwmGateToken, SafetyVerdict> {
        if self.state != SafetyState::Armed {
            return Err(self.verdict());
        }
        let _ = duty;
        Ok(PwmGateToken { _seal: () })
    }

    /// 签发标定发布许可；只有 `Armed` 且快照 CRC 正确时才返回 `Some`。
    pub fn authorize_promotion(&mut self, cal: &ActiveCalibration) -> Option<PromotionPermit> {
        if self.state != SafetyState::Armed || !cal.is_valid() {
            return None;
        }
        Some(PromotionPermit { _seal: () })
    }
}

impl Default for SafetySupervisor {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::{CalibrationBank, PromotionPermit, PwmGateToken, SafetySupervisor};
    use contracts::motor::protocol_safety::{ActiveCalibration, SafetyState, TripReason};
    use contracts::Duty;

    fn sample(generation: u32) -> ActiveCalibration {
        ActiveCalibration::new(generation, [1.0, 0.95, 1.05], [2_048.0, 2_050.0, 2_046.0])
    }

    #[test]
    fn snapshot_is_none_before_first_publish() {
        let bank = CalibrationBank::new();
        assert!(bank.snapshot().is_none());
    }

    #[test]
    fn publish_requires_a_valid_crc_and_roundtrips() {
        let bank = CalibrationBank::new();
        let mut supervisor = SafetySupervisor::new();
        let cal = sample(1);

        let permit = supervisor.authorize_promotion(&cal);
        assert!(permit.is_some());
        if let Some(permit) = permit {
            assert!(bank.publish(cal, permit));
        }
        assert_eq!(bank.snapshot(), Some(cal));

        // Stale CRC: supervisor refuses, and even a valid permit cannot publish it.
        let mut tampered = cal;
        tampered.generation = 2;
        assert!(supervisor.authorize_promotion(&tampered).is_none());

        let permit = supervisor.authorize_promotion(&cal);
        assert!(permit.is_some());
        if let Some(permit) = permit {
            assert!(!bank.publish(tampered, permit));
        }
        assert_eq!(bank.snapshot(), Some(cal));
    }

    #[test]
    fn tokens_are_zero_sized_and_cannot_be_forged() {
        assert_eq!(core::mem::size_of::<PromotionPermit>(), 0);
        assert_eq!(core::mem::size_of::<PwmGateToken>(), 0);
    }

    #[test]
    fn trip_latches_and_rearm_is_explicit() {
        let mut supervisor = SafetySupervisor::new();
        assert_eq!(supervisor.state(), SafetyState::Armed);

        let verdict = supervisor.trip(TripReason::OverVoltage);
        assert_eq!(verdict.state, SafetyState::Tripped);
        assert_eq!(verdict.reason, Some(TripReason::OverVoltage));

        let verdict = supervisor.trip(TripReason::KclRho);
        assert_eq!(verdict.state, SafetyState::Latched);
        assert_eq!(
            verdict.reason,
            Some(TripReason::OverVoltage),
            "first cause is retained"
        );

        assert!(supervisor.rearm());
        assert_eq!(supervisor.state(), SafetyState::Armed);
        assert_eq!(supervisor.reason(), None);
        assert!(!supervisor.rearm(), "rearm only works from Latched");
    }

    #[test]
    fn duty_gate_follows_the_latch_state() {
        let mut supervisor = SafetySupervisor::new();
        assert!(supervisor.validate_duty(Duty::Coast).is_ok());
        assert!(supervisor.validate_duty(Duty::zero_modulation()).is_ok());

        supervisor.trip(TripReason::PwmWindow);
        assert!(supervisor.validate_duty(Duty::Coast).is_err());

        supervisor.trip(TripReason::PwmWindow);
        assert!(supervisor.validate_duty(Duty::Coast).is_err());

        assert!(supervisor.rearm());
        assert!(supervisor.validate_duty(Duty::Coast).is_ok());
    }

    #[test]
    fn promotion_requires_armed_and_a_valid_snapshot() {
        let mut supervisor = SafetySupervisor::new();
        let cal = sample(5);
        assert!(supervisor.authorize_promotion(&cal).is_some());

        supervisor.trip(TripReason::CalInvalid);
        assert!(supervisor.authorize_promotion(&cal).is_none());
    }
}
