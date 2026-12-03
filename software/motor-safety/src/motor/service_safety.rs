//! 安全监督与标定发布：私有构造令牌、双缓冲原子标定库、显式锁存状态机。
//!
//! 依赖方向：本模块只 `use contracts::...`。`algorithms` 产出
//! [`ShadowCandidate`](contracts::ShadowCandidate)，组合根拿到
//! [`PromotionPermit`] 后调用 [`CalibrationBank::publish`]；`foc-fast-core` 只消费
//! [`ActiveCalibration`] 快照值。三个纯 crate 之间没有依赖边。

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};

use contracts::motor::config_hw;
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

/// 原始判据阈值；策略常数集中一处，便于探索沙盒做横向对比。
///
/// 全部阈值都以**代码（LSB）与安培**表达，不引用任何标定档案：监督只看原始码与
/// 上电零位。`DEFAULT` 是唯一被生产构型使用的实例。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SafetyConfig {
    /// 原始相电流绝对过流阈值，单位 A（电气满量程约 ±4.61 A）。
    pub i_overcurrent_amps: f32,
    /// 低轨贴轨码：`code < rail_low_code` 即判贴低轨。
    pub rail_low_code: u16,
    /// 高轨贴轨码：`code > rail_high_code` 即判贴高轨。
    pub rail_high_code: u16,
    /// 归一化 `rho` 判据启用的最小绝对电流和，单位 A。
    pub kcl_sum_floor_amps: f32,
    /// 归一化 `rho` 限值：`|r| > kcl_norm_limit × Σ|i|`。
    pub kcl_norm_limit: f32,
    /// 绝对 `rho` 限值，单位 A：`|r| > kcl_abs_limit_amps` 无条件判故障。
    pub kcl_abs_limit_amps: f32,
    /// 连续坏拍数达到该值即跳闸（20 kHz 下 3 拍 = 150 µs）。
    pub kcl_trip_ticks: u8,
}

impl SafetyConfig {
    /// 生产默认阈值。
    pub const DEFAULT: Self = Self::default_config();

    /// `const` 构造函数；`DEFAULT` 由它派生。
    pub const fn default_config() -> Self {
        Self {
            i_overcurrent_amps: 4.40,
            rail_low_code: 64,
            rail_high_code: 4_032,
            kcl_sum_floor_amps: 0.25,
            kcl_norm_limit: 0.115,
            kcl_abs_limit_amps: 0.40,
            kcl_trip_ticks: 3,
        }
    }
}

impl Default for SafetyConfig {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// 一拍原始安全输入：三路 12 bit ADC 码、窗口/ADC 健康标志与 PWM 拍号。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct RawSafetyInput {
    /// 三路原始码，顺序 A/B/C。
    pub code: [u16; 3],
    /// 本拍三路低边采样窗口均有效。
    pub window_ok: bool,
    /// ADC 注入组在窗口内完成转换。
    pub adc_ok: bool,
    /// PWM 周期单调递增拍号。
    pub tick: u32,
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
    published_gen: AtomicU32,
}

impl CalibrationBank {
    /// 空库：`snapshot` 返回 `None`，直到第一次成功 `publish`。
    pub const fn new() -> Self {
        Self {
            bank0: empty_bank(),
            bank1: empty_bank(),
            active: AtomicU8::new(0),
            published_gen: AtomicU32::new(0),
        }
    }

    /// 发布一条标定快照。
    ///
    /// 先校验 CRC（拒绝被篡改或构造错误的快照），再以 `Relaxed` 写非活动 bank，
    /// 以 `Release` 切换 `active`，最后以 `Release` 发布 generation。返回 `false`
    /// 表示 CRC 不通过，库保持不变。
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
        self.published_gen.store(cal.generation, Ordering::Release);
        true
    }

    /// 快路径：generation 更新且非零时把活动快照写入 `out`。
    ///
    /// 20 kHz 电流环每拍调用；命中 fast return 只做一次 `Acquire` 读。
    #[inline]
    pub fn snapshot_if_newer_into(&self, known_gen: u32, out: &mut ActiveCalibration) -> bool {
        let generation = self.published_gen.load(Ordering::Acquire);
        if generation == 0 || generation == known_gen {
            return false;
        }
        self.snapshot_into(out)
    }

    /// 把当前活动快照写入 `out`；CRC 校验失败或从未发布时返回 `false`。
    pub fn snapshot_into(&self, out: &mut ActiveCalibration) -> bool {
        for _ in 0..3 {
            let active = self.active.load(Ordering::Acquire) & 1;
            let bank = if active == 0 {
                &self.bank0
            } else {
                &self.bank1
            };
            out.generation = bank[0].load(Ordering::Relaxed);
            out.gain = [
                f32::from_bits(bank[1].load(Ordering::Relaxed)),
                f32::from_bits(bank[2].load(Ordering::Relaxed)),
                f32::from_bits(bank[3].load(Ordering::Relaxed)),
            ];
            out.offset_lsb = [
                f32::from_bits(bank[4].load(Ordering::Relaxed)),
                f32::from_bits(bank[5].load(Ordering::Relaxed)),
                f32::from_bits(bank[6].load(Ordering::Relaxed)),
            ];
            out.crc = bank[7].load(Ordering::Relaxed);
            if (self.active.load(Ordering::Acquire) & 1) != active {
                continue;
            }
            if out.is_valid() {
                return true;
            }
        }
        false
    }

    /// 读当前活动快照；CRC 校验失败或从未发布时返回 `None`。
    pub fn snapshot(&self) -> Option<ActiveCalibration> {
        let mut cal = ActiveCalibration::default();
        if self.snapshot_into(&mut cal) {
            Some(cal)
        } else {
            None
        }
    }

    /// 快路径：仅当已发布 generation 与 `known_gen` 不同且非零时读取完整快照。
    pub fn snapshot_if_newer(&self, known_gen: u32) -> Option<ActiveCalibration> {
        let mut cal = ActiveCalibration::default();
        if self.snapshot_if_newer_into(known_gen, &mut cal) {
            Some(cal)
        } else {
            None
        }
    }
}

impl Default for CalibrationBank {
    fn default() -> Self {
        Self::new()
    }
}

fn write_bank(bank: &[AtomicU32; BANK_WORDS], words: [u32; BANK_WORDS]) {
    for (slot, word) in bank.iter().zip(words) {
        slot.store(word, Ordering::Relaxed);
    }
}

/// 跨上下文权威发布联锁。
///
/// 20 kHz `current` 任务持有唯一 `SafetySupervisor`；低优先级 `calib` 任务无法直接
/// 观测它的锁存状态。任一上下文跳闸时调用 [`SafetyInterlock::latch`]（`Release`），
/// `calib` 在签发 [`PromotionPermit`] 前用 `Acquire` 读取，因此单实例监督器一旦
/// 跳闸，标定发布永久拒绝，直到显式 [`SafetyInterlock::rearm`]。
pub struct SafetyInterlock {
    tripped: AtomicBool,
}

impl SafetyInterlock {
    /// 未跳闸的联锁。
    pub const fn new() -> Self {
        Self {
            tripped: AtomicBool::new(false),
        }
    }

    /// 记录一次跳闸；`Release` 保证此前对共享状态的写入先于本标记可见。
    pub fn latch(&self) {
        self.tripped.store(true, Ordering::Release);
    }

    /// 联锁是否已置位。
    pub fn is_latched(&self) -> bool {
        self.tripped.load(Ordering::Acquire)
    }

    /// 显式复位联锁；只能与监督器 `rearm` 同步调用。
    pub fn rearm(&self) {
        self.tripped.store(false, Ordering::Release);
    }

    /// 签发标定发布许可：联锁未置位且快照通过 CRC、物理包络与对称归一化。
    pub fn authorize_promotion(&self, cal: &ActiveCalibration) -> Option<PromotionPermit> {
        if self.is_latched() {
            return None;
        }
        calibration_permit(cal)
    }
}

impl Default for SafetyInterlock {
    fn default() -> Self {
        Self::new()
    }
}

/// CRC 与物理包络校验；`Armed` 判据由调用方负责。
fn calibration_permit(cal: &ActiveCalibration) -> Option<PromotionPermit> {
    if !cal.is_valid() {
        return None;
    }
    let [gain_a, gain_b, gain_c] = cal.gain;
    if !(0.92..=1.08).contains(&gain_a)
        || !(0.92..=1.08).contains(&gain_b)
        || !(0.92..=1.08).contains(&gain_c)
    {
        return None;
    }
    let gain_sum = gain_a + gain_b + gain_c - 3.0;
    if !(-0.01..=0.01).contains(&gain_sum) {
        return None;
    }
    for offset in cal.offset_lsb {
        if !(1_024.0..=3_072.0).contains(&offset) {
            return None;
        }
    }
    Some(PromotionPermit { _seal: () })
}

/// 安全监督：显式锁存的 `Armed → Tripped → Latched` 状态机与原始判据。
///
/// 电流判据只读原始 ADC 码、标称标度 [`config_hw::SOX_AMPS_PER_LSB`] 与上电零位，
/// 从不读 [`ActiveCalibration`]：标定档案被篡改时监督仍能独立跳闸。
pub struct SafetySupervisor {
    state: SafetyState,
    reason: Option<TripReason>,
    config: SafetyConfig,
    offset_boot: [f32; 3],
    last_tick: u32,
    tick_initialized: bool,
    kcl_bad_count: u8,
}

impl SafetySupervisor {
    /// 上电默认 `Armed`，零位取 12 bit 中点数。
    pub const fn new() -> Self {
        Self::with_boot_offset([config_hw::ADC_MIDSCALE_CODE; 3])
    }

    /// 用实测上电零位构造；零位单位 ADC 码。
    pub const fn with_boot_offset(offset_boot_lsb: [f32; 3]) -> Self {
        Self {
            state: SafetyState::Armed,
            reason: None,
            config: SafetyConfig::DEFAULT,
            offset_boot: offset_boot_lsb,
            last_tick: 0,
            tick_initialized: false,
            kcl_bad_count: 0,
        }
    }

    /// 更新上电零位；只应在重新 `rearm` 之后调用。
    pub fn set_boot_offset(&mut self, offset_boot_lsb: [f32; 3]) {
        self.offset_boot = offset_boot_lsb;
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

    /// 显式复位：只有 `Latched` 能回到 `Armed`，并清空原因与逐拍判据状态。
    pub fn rearm(&mut self) -> bool {
        if self.state != SafetyState::Latched {
            return false;
        }
        self.state = SafetyState::Armed;
        self.reason = None;
        self.kcl_bad_count = 0;
        self.tick_initialized = false;
        self.last_tick = 0;
        true
    }

    /// 校验一次占空比输出；`Armed` 之外一律拒绝。
    ///
    /// `Duty::Pwm` 的各分量是 [`contracts::ClampedModulation`]（类型已保证
    /// `[0.2, 0.8]`），这里仍按 `[0.0, D_MAX]` 显式复核：契约若放宽边界，越界会在
    /// 出口跳 `CtrlInvalid`，而不是静默放行。`Duty::Coast` 是安全态，直接通过。
    pub fn validate_duty(&mut self, duty: Duty) -> Result<PwmGateToken, SafetyVerdict> {
        if self.state != SafetyState::Armed {
            return Err(self.verdict());
        }
        if let Duty::Pwm { a, b, c } = duty {
            let duty_a = (a.get().to_ratio() + 1.0) * 0.5;
            let duty_b = (b.get().to_ratio() + 1.0) * 0.5;
            let duty_c = (c.get().to_ratio() + 1.0) * 0.5;
            let valid = |value: f32| (0.0..=config_hw::D_MAX).contains(&value);
            if !valid(duty_a) || !valid(duty_b) || !valid(duty_c) {
                let _ = self.trip(TripReason::CtrlInvalid);
                return Err(self.latch());
            }
        }
        Ok(PwmGateToken { _seal: () })
    }

    /// 签发标定发布许可：只有 `Armed` 且快照通过 CRC、物理包络与对称归一化时才返回 `Some`。
    ///
    /// 物理包络：`gain ∈ [0.92, 1.08]`，`|Σ gain - 3| ≤ 0.01`，
    /// `offset_lsb ∈ [1024, 3072]`。范围判据同时拒绝 `NaN`（比较全假）与 `±Inf`。
    pub fn authorize_promotion(&mut self, cal: &ActiveCalibration) -> Option<PromotionPermit> {
        if self.state != SafetyState::Armed {
            return None;
        }
        calibration_permit(cal)
    }

    /// 用一拍原始 ADC 码评估安全判据；任一判据触发即跳闸并返回结论。
    ///
    /// 判据顺序（先到先判）：ADC 超时 → 丢拍/重复拍 → 采样窗口 → 贴轨 →
    /// 原始过流 → KCL 残差（连续 `kcl_trip_ticks` 拍）。KCL 故障在计数达标的那一拍
    /// 直接锁存，后续拍保持锁存直到显式 `rearm`。
    pub fn evaluate_raw(&mut self, input: RawSafetyInput) -> SafetyVerdict {
        if self.state != SafetyState::Armed {
            return self.verdict();
        }
        if !input.adc_ok {
            return self.trip(TripReason::AdcTimeout);
        }
        if self.tick_initialized {
            if input.tick.wrapping_sub(self.last_tick) != 1 {
                return self.trip(TripReason::PwmWindow);
            }
        } else {
            self.tick_initialized = true;
        }
        self.last_tick = input.tick;
        if !input.window_ok {
            return self.trip(TripReason::PwmWindow);
        }

        let config = self.config;
        let [code_a, code_b, code_c] = input.code;
        if code_a < config.rail_low_code
            || code_a > config.rail_high_code
            || code_b < config.rail_low_code
            || code_b > config.rail_high_code
            || code_c < config.rail_low_code
            || code_c > config.rail_high_code
        {
            return self.trip(TripReason::RailClip);
        }

        let [off_a, off_b, off_c] = self.offset_boot;
        let amps_per_lsb = config_hw::SOX_AMPS_PER_LSB;
        let i_a = (f32::from(code_a) - off_a) * amps_per_lsb;
        let i_b = (f32::from(code_b) - off_b) * amps_per_lsb;
        let i_c = (f32::from(code_c) - off_c) * amps_per_lsb;

        if i_a.abs() > config.i_overcurrent_amps
            || i_b.abs() > config.i_overcurrent_amps
            || i_c.abs() > config.i_overcurrent_amps
        {
            return self.trip(TripReason::OverCurrentRaw);
        }

        let residual = i_a + i_b + i_c;
        let residual_abs = residual.abs();
        let sum_abs = i_a.abs() + i_b.abs() + i_c.abs();
        let rho_bad = residual_abs > config.kcl_abs_limit_amps
            || (sum_abs > config.kcl_sum_floor_amps
                && residual_abs > config.kcl_norm_limit * sum_abs);
        if rho_bad {
            self.kcl_bad_count = self.kcl_bad_count.saturating_add(1);
            if self.kcl_bad_count >= config.kcl_trip_ticks {
                self.trip(TripReason::KclRho);
                return self.latch();
            }
        } else {
            self.kcl_bad_count = 0;
        }
        self.verdict()
    }
}

impl Default for SafetySupervisor {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::{
        write_bank, CalibrationBank, PromotionPermit, PwmGateToken, RawSafetyInput,
        SafetyInterlock, SafetySupervisor,
    };
    use contracts::motor::config_hw;
    use contracts::motor::protocol_safety::{ActiveCalibration, SafetyState, TripReason};
    use contracts::Duty;

    fn sample(generation: u32) -> ActiveCalibration {
        ActiveCalibration::new(generation, [1.0, 0.95, 1.05], [2_048.0, 2_050.0, 2_046.0])
    }

    fn code_for(amps: f32) -> u16 {
        let scaled = config_hw::ADC_MIDSCALE_CODE + amps / config_hw::SOX_AMPS_PER_LSB;
        (scaled + 0.5) as u16
    }

    fn frame(tick: u32, amps: [f32; 3]) -> RawSafetyInput {
        let [a, b, c] = amps;
        RawSafetyInput {
            code: [code_for(a), code_for(b), code_for(c)],
            window_ok: true,
            adc_ok: true,
            tick,
        }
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
    fn snapshot_if_newer_skips_empty_and_known_generations() {
        let bank = CalibrationBank::new();
        assert!(bank.snapshot_if_newer(0).is_none());

        let mut supervisor = SafetySupervisor::new();
        let cal = sample(3);
        if let Some(permit) = supervisor.authorize_promotion(&cal) {
            assert!(bank.publish(cal, permit));
        } else {
            panic!("valid calibration was refused");
        }

        assert_eq!(bank.snapshot_if_newer(0), Some(cal));
        assert!(bank.snapshot_if_newer(3).is_none());
    }

    #[test]
    fn snapshot_if_newer_rejects_a_tampered_payload() {
        let bank = CalibrationBank::new();
        let mut supervisor = SafetySupervisor::new();
        let cal = sample(4);
        if let Some(permit) = supervisor.authorize_promotion(&cal) {
            assert!(bank.publish(cal, permit));
        } else {
            panic!("valid calibration was refused");
        }

        // 新库第一次发布写入 bank1；篡改 generation 字破坏 CRC。
        let [generation, gain_a, gain_b, gain_c, off_a, off_b, off_c, crc] = cal.to_words();
        let tampered = [
            generation.wrapping_add(1),
            gain_a,
            gain_b,
            gain_c,
            off_a,
            off_b,
            off_c,
            crc,
        ];
        write_bank(&bank.bank1, tampered);
        assert!(bank.snapshot_if_newer(0).is_none());
    }

    #[test]
    fn interlock_blocks_promotion_after_a_trip() {
        let interlock = SafetyInterlock::new();
        let cal = sample(2);
        assert!(interlock.authorize_promotion(&cal).is_some());

        interlock.latch();
        assert!(interlock.is_latched());
        assert!(interlock.authorize_promotion(&cal).is_none());

        interlock.rearm();
        assert!(!interlock.is_latched());
        assert!(interlock.authorize_promotion(&cal).is_some());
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

    #[test]
    fn balanced_raw_run_has_no_false_alarms() {
        let mut supervisor = SafetySupervisor::new();
        let triples = [
            [1.5, -0.75, -0.75],
            [1.0, -0.5, -0.5],
            [-1.5, 0.75, 0.75],
            [0.0, 0.0, 0.0],
        ];
        let mut tick = 1u32;
        for _ in 0..100 {
            for amps in triples {
                let verdict = supervisor.evaluate_raw(frame(tick, amps));
                assert_eq!(verdict.state, SafetyState::Armed, "amps={amps:?}");
                assert_eq!(verdict.reason, None);
                tick = tick.wrapping_add(1);
            }
        }
    }

    #[test]
    fn boot_offset_shifts_the_current_zero() {
        let mut supervisor = SafetySupervisor::with_boot_offset([2_100.0; 3]);
        let input = RawSafetyInput {
            code: [2_100, 2_100, 2_100],
            window_ok: true,
            adc_ok: true,
            tick: 1,
        };
        assert_eq!(supervisor.evaluate_raw(input).state, SafetyState::Armed);

        supervisor.set_boot_offset([2_040.0; 3]);
        let input = RawSafetyInput {
            code: [2_040, 2_040, 2_040],
            window_ok: true,
            adc_ok: true,
            tick: 2,
        };
        assert_eq!(supervisor.evaluate_raw(input).state, SafetyState::Armed);
    }

    #[test]
    fn open_phase_kcl_trips_on_exactly_the_third_tick() {
        // C 相读数卡在 0 A，本拍 A/B 之和为 0.5 A：残差 0.5 A > 0.40 A 且
        // 0.5 > 0.115 × 2.5，属 KCL 故障。
        let mut supervisor = SafetySupervisor::new();

        for tick in 1..=2 {
            let verdict = supervisor.evaluate_raw(frame(tick, [1.5, -1.0, 0.0]));
            assert_eq!(verdict.state, SafetyState::Armed, "tick {tick}");
            assert_eq!(verdict.reason, None);
        }

        let verdict = supervisor.evaluate_raw(frame(3, [1.5, -1.0, 0.0]));
        assert_eq!(verdict.state, SafetyState::Latched);
        assert_eq!(verdict.reason, Some(TripReason::KclRho));

        // 锁存后继续送同样的坏拍不会改回 Tripped，也不会换原因。
        let verdict = supervisor.evaluate_raw(frame(4, [1.5, -1.0, 0.0]));
        assert_eq!(verdict.state, SafetyState::Latched);
        assert_eq!(verdict.reason, Some(TripReason::KclRho));
    }

    #[test]
    fn two_transient_kcl_ticks_do_not_trip() {
        let mut supervisor = SafetySupervisor::new();
        for tick in 1..=2 {
            let verdict = supervisor.evaluate_raw(frame(tick, [1.5, -1.0, 0.0]));
            assert_eq!(verdict.state, SafetyState::Armed);
        }
        // 干净拍清零连续计数。
        let verdict = supervisor.evaluate_raw(frame(3, [1.0, -0.5, -0.5]));
        assert_eq!(verdict.state, SafetyState::Armed);

        for tick in 4..=5 {
            let verdict = supervisor.evaluate_raw(frame(tick, [1.5, -1.0, 0.0]));
            assert_eq!(verdict.state, SafetyState::Armed, "tick {tick}");
        }
        let verdict = supervisor.evaluate_raw(frame(6, [1.5, -1.0, 0.0]));
        assert_eq!(verdict.state, SafetyState::Latched);
        assert_eq!(verdict.reason, Some(TripReason::KclRho));
    }

    #[test]
    fn rail_clip_trips_on_both_rails() {
        for code in [[63u16, 2_048, 2_048], [4_033u16, 2_048, 2_048]] {
            let mut supervisor = SafetySupervisor::new();
            let verdict = supervisor.evaluate_raw(RawSafetyInput {
                code,
                window_ok: true,
                adc_ok: true,
                tick: 1,
            });
            assert_eq!(verdict.state, SafetyState::Tripped, "code={code:?}");
            assert_eq!(verdict.reason, Some(TripReason::RailClip));
        }
    }

    #[test]
    fn adc_timeout_window_loss_and_dropped_tick_trip() {
        let mut supervisor = SafetySupervisor::new();
        let verdict = supervisor.evaluate_raw(RawSafetyInput {
            code: [2_048; 3],
            window_ok: true,
            adc_ok: false,
            tick: 1,
        });
        assert_eq!(verdict.reason, Some(TripReason::AdcTimeout));

        let mut supervisor = SafetySupervisor::new();
        let verdict = supervisor.evaluate_raw(RawSafetyInput {
            code: [2_048; 3],
            window_ok: false,
            adc_ok: true,
            tick: 1,
        });
        assert_eq!(verdict.reason, Some(TripReason::PwmWindow));

        let mut supervisor = SafetySupervisor::new();
        assert_eq!(
            supervisor.evaluate_raw(frame(10, [0.0; 3])).state,
            SafetyState::Armed
        );
        let verdict = supervisor.evaluate_raw(frame(12, [0.0; 3]));
        assert_eq!(verdict.state, SafetyState::Tripped);
        assert_eq!(verdict.reason, Some(TripReason::PwmWindow));
    }

    #[test]
    fn raw_overcurrent_trips_below_rail_clip() {
        // 4.030 V 码 → 约 +4.46 A，仍在 4 032 高轨以内，必须由原始过流捕获。
        let mut supervisor = SafetySupervisor::new();
        let verdict = supervisor.evaluate_raw(RawSafetyInput {
            code: [4_030, 2_048, 2_048],
            window_ok: true,
            adc_ok: true,
            tick: 1,
        });
        assert_eq!(verdict.state, SafetyState::Tripped);
        assert_eq!(verdict.reason, Some(TripReason::OverCurrentRaw));
    }

    fn assert_no_permit(supervisor: &mut SafetySupervisor, cal: &ActiveCalibration, label: &str) {
        assert!(
            supervisor.authorize_promotion(cal).is_none(),
            "byzantine calibration accepted: {label}"
        );
    }

    #[test]
    fn byzantine_calibrations_never_earn_a_permit() {
        let mut supervisor = SafetySupervisor::new();
        let mid = [config_hw::ADC_MIDSCALE_CODE; 3];

        assert_no_permit(
            &mut supervisor,
            &ActiveCalibration::new(1, [0.5, 1.25, 1.25], mid),
            "alpha=0.5 gain",
        );
        assert_no_permit(
            &mut supervisor,
            &ActiveCalibration::new(2, [f32::NAN, 1.0, 2.0], mid),
            "NaN gain",
        );
        assert_no_permit(
            &mut supervisor,
            &ActiveCalibration::new(3, [f32::INFINITY, 1.0, 1.0], mid),
            "Inf gain",
        );
        assert_no_permit(
            &mut supervisor,
            &ActiveCalibration::new(4, [1.05, 1.05, 0.95], mid),
            "gain sum 3.05",
        );
        assert_no_permit(
            &mut supervisor,
            &ActiveCalibration::new(5, [1.0; 3], [4_000.0, 2_048.0, 2_048.0]),
            "offset above box",
        );
        assert_no_permit(
            &mut supervisor,
            &ActiveCalibration::new(6, [1.0; 3], [1_000.0, 2_048.0, 2_048.0]),
            "offset below box",
        );

        let mut bad_crc = ActiveCalibration::new(7, [1.0; 3], mid);
        bad_crc.generation = 8;
        assert_no_permit(&mut supervisor, &bad_crc, "bad CRC");

        // 边界内的合法快照仍能通过。
        assert!(supervisor
            .authorize_promotion(&ActiveCalibration::new(
                9,
                [1.01, 1.0, 0.99],
                [1_024.0, 2_048.0, 3_072.0]
            ))
            .is_some());
    }

    #[test]
    fn a_trip_blocks_both_gates_until_latch_then_rearm() {
        let mut supervisor = SafetySupervisor::new();
        let cal = sample(11);
        let verdict = supervisor.evaluate_raw(RawSafetyInput {
            code: [2_048; 3],
            window_ok: true,
            adc_ok: false,
            tick: 1,
        });
        assert_eq!(verdict.state, SafetyState::Tripped);

        assert!(supervisor.authorize_promotion(&cal).is_none());
        assert!(supervisor.validate_duty(Duty::Coast).is_err());

        assert_eq!(supervisor.latch().state, SafetyState::Latched);
        assert!(supervisor.authorize_promotion(&cal).is_none());
        assert!(supervisor.validate_duty(Duty::Coast).is_err());

        assert!(supervisor.rearm());
        assert!(supervisor.authorize_promotion(&cal).is_some());
        assert!(supervisor.validate_duty(Duty::Coast).is_ok());
    }
}
