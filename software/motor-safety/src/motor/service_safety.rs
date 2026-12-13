//! 安全监督与标定发布：私有构造令牌、双缓冲原子标定库、显式锁存状态机。

use core::sync::atomic::{AtomicBool, AtomicU32, AtomicU8, Ordering};

use contracts::joint::protocol_wire::modulation_to_duty_norm;
use contracts::motor::config_hw;
use contracts::motor::protocol_safety::{
    ActiveCalibration, SafetyState, SafetyVerdict, TripReason,
};
use contracts::Duty;

const BANK_WORDS: usize = 8;

const fn empty_bank() -> [AtomicU32; BANK_WORDS] {
    [const { AtomicU32::new(0) }; BANK_WORDS]
}

/// 原始判据阈值，全部以代码（LSB）与安培表达，不引用任何标定档案。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SafetyConfig {
    pub i_overcurrent_amps: f32,
    pub rail_low_code: u16,
    pub rail_high_code: u16,
    pub kcl_sum_floor_amps: f32,
    pub kcl_norm_limit: f32,
    pub kcl_abs_limit_amps: f32,
    pub kcl_trip_ticks: u8,
}

impl SafetyConfig {
    pub const DEFAULT: Self = Self::default_config();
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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct RawSafetyInput {
    pub code: [u16; 3],
    pub window_ok: bool,
    pub adc_ok: bool,
    pub tick: u32,
}

/// 标定发布许可；`_seal` 私有，外部 crate 无法伪造：
///
/// ```compile_fail
/// let _ = motor_safety::PromotionPermit { _seal: () };
/// ```
#[derive(Debug)]
pub struct PromotionPermit {
    _seal: (),
}

/// PWM 占空比许可；只有 [`SafetySupervisor::validate_duty`] 在 `Armed` 返回：
///
/// ```compile_fail
/// let _ = motor_safety::PwmGateToken { _seal: () };
/// ```
#[derive(Debug)]
pub struct PwmGateToken {
    _seal: (),
}

/// 双缓冲标定库：写非活动 bank，`Release` 切换，`Acquire` 读取并校验 CRC。
pub struct CalibrationBank {
    bank0: [AtomicU32; BANK_WORDS],
    bank1: [AtomicU32; BANK_WORDS],
    active: AtomicU8,
    published_gen: AtomicU32,
}

impl CalibrationBank {
    pub const fn new() -> Self {
        Self {
            bank0: empty_bank(),
            bank1: empty_bank(),
            active: AtomicU8::new(0),
            published_gen: AtomicU32::new(0),
        }
    }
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
    /// 20 kHz 快路径：generation 更新且非零时才读完整快照。
    #[inline]
    pub fn snapshot_if_newer_into(&self, known_gen: u32, out: &mut ActiveCalibration) -> bool {
        let generation = self.published_gen.load(Ordering::Acquire);
        if generation == 0 || generation == known_gen {
            return false;
        }
        self.snapshot_into(out)
    }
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
    pub fn snapshot(&self) -> Option<ActiveCalibration> {
        let mut cal = ActiveCalibration::default();
        if self.snapshot_into(&mut cal) {
            Some(cal)
        } else {
            None
        }
    }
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

/// 跨上下文发布联锁：任一上下文跳闸后 `calib` 断开发布许可，直到显式 `rearm`。
pub struct SafetyInterlock {
    tripped: AtomicBool,
}

impl SafetyInterlock {
    pub const fn new() -> Self {
        Self {
            tripped: AtomicBool::new(false),
        }
    }
    pub fn latch(&self) {
        self.tripped.store(true, Ordering::Release);
    }
    pub fn is_latched(&self) -> bool {
        self.tripped.load(Ordering::Acquire)
    }
    pub fn rearm(&self) {
        self.tripped.store(false, Ordering::Release);
    }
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

/// `Armed → Tripped → Latched` 的显式锁存状态机与原始判据。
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
    pub const fn new() -> Self {
        Self::with_boot_offset([config_hw::ADC_MIDSCALE_CODE; 3])
    }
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
    pub fn set_boot_offset(&mut self, offset_boot_lsb: [f32; 3]) {
        self.offset_boot = offset_boot_lsb;
    }
    pub const fn state(&self) -> SafetyState {
        self.state
    }
    pub const fn reason(&self) -> Option<TripReason> {
        self.reason
    }
    pub const fn verdict(&self) -> SafetyVerdict {
        SafetyVerdict {
            state: self.state,
            reason: self.reason,
        }
    }
    /// 首次原因保留，后续跳闸不覆盖。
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
    pub fn latch(&mut self) -> SafetyVerdict {
        if self.state != SafetyState::Armed {
            self.state = SafetyState::Latched;
        }
        self.verdict()
    }
    /// 只有 `Latched` 能回到 `Armed`。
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
    /// `Armed` 之外一律拒绝；`Coast` 是安全态直接通过。
    pub fn validate_duty(&mut self, duty: Duty) -> Result<PwmGateToken, SafetyVerdict> {
        if self.state != SafetyState::Armed {
            return Err(self.verdict());
        }
        if let Duty::Pwm { a, b, c } = duty {
            let valid = |value: f32| (0.0..=config_hw::D_MAX).contains(&value);
            if !valid(modulation_to_duty_norm(a))
                || !valid(modulation_to_duty_norm(b))
                || !valid(modulation_to_duty_norm(c))
            {
                let _ = self.trip(TripReason::CtrlInvalid);
                return Err(self.latch());
            }
        }
        Ok(PwmGateToken { _seal: () })
    }
    pub fn authorize_promotion(&mut self, cal: &ActiveCalibration) -> Option<PromotionPermit> {
        if self.state != SafetyState::Armed {
            return None;
        }
        calibration_permit(cal)
    }
    /// 判据顺序（先到先判）：ADC 超时 → 丢拍 → 采样窗口 → 贴轨 → 原始过流 → KCL 连续坏拍。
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

    /// 只读原始健康判据：不读写锁存、不累计 KCL 坏拍，供 `ClearFault` 累计无故障窗口。
    ///
    /// 与 [`Self::evaluate_raw`] 共用同一组器件阈值，但以调用方给定的恢复上限
    /// `max_amps` 替代过流阈值；任一判据不成立即返回 `false`。
    pub fn raw_health_ok(&self, input: RawSafetyInput, max_amps: f32) -> bool {
        if !input.adc_ok || !input.window_ok {
            return false;
        }
        let config = self.config;
        let [code_a, code_b, code_c] = input.code;
        if !(config.rail_low_code..=config.rail_high_code).contains(&code_a)
            || !(config.rail_low_code..=config.rail_high_code).contains(&code_b)
            || !(config.rail_low_code..=config.rail_high_code).contains(&code_c)
        {
            return false;
        }
        let [off_a, off_b, off_c] = self.offset_boot;
        let amps_per_lsb = config_hw::SOX_AMPS_PER_LSB;
        let i_a = (f32::from(code_a) - off_a) * amps_per_lsb;
        let i_b = (f32::from(code_b) - off_b) * amps_per_lsb;
        let i_c = (f32::from(code_c) - off_c) * amps_per_lsb;
        if i_a.abs() > max_amps || i_b.abs() > max_amps || i_c.abs() > max_amps {
            return false;
        }
        let residual_abs = (i_a + i_b + i_c).abs();
        let sum_abs = i_a.abs() + i_b.abs() + i_c.abs();
        if residual_abs > config.kcl_abs_limit_amps {
            return false;
        }
        !(sum_abs > config.kcl_sum_floor_amps && residual_abs > config.kcl_norm_limit * sum_abs)
    }

    /// 受控复位：只在 `Latched`、桥已关断、独立原始检查通过且首因可恢复时清锁存。
    pub fn rearm_checked(&mut self, bridge_off: bool, raw_ok: bool) -> bool {
        if self.state != SafetyState::Latched || !bridge_off || !raw_ok {
            return false;
        }
        if matches!(
            self.reason,
            Some(TripReason::Comp6Break | TripReason::HardFault | TripReason::CalInvalid)
        ) {
            return false;
        }
        self.rearm()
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
    fn promoted(bank: &CalibrationBank, cal: ActiveCalibration) {
        let mut supervisor = SafetySupervisor::new();
        let Some(permit) = supervisor.authorize_promotion(&cal) else {
            panic!("valid calibration was refused");
        };
        assert!(bank.publish(cal, permit));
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
        let cal = sample(3);
        promoted(&bank, cal);
        assert_eq!(bank.snapshot_if_newer(0), Some(cal));
        assert!(bank.snapshot_if_newer(3).is_none());
    }
    #[test]
    fn snapshot_if_newer_rejects_a_tampered_payload() {
        let bank = CalibrationBank::new();
        let cal = sample(4);
        promoted(&bank, cal);
        let [generation, gain_a, gain_b, gain_c, off_a, off_b, off_c, crc] = cal.to_words();
        write_bank(
            &bank.bank1,
            [
                generation.wrapping_add(1),
                gain_a,
                gain_b,
                gain_c,
                off_a,
                off_b,
                off_c,
                crc,
            ],
        );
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
        let mut supervisor = SafetySupervisor::new();
        for tick in 1..=2 {
            let verdict = supervisor.evaluate_raw(frame(tick, [1.5, -1.0, 0.0]));
            assert_eq!(verdict.state, SafetyState::Armed, "tick {tick}");
            assert_eq!(verdict.reason, None);
        }
        let verdict = supervisor.evaluate_raw(frame(3, [1.5, -1.0, 0.0]));
        assert_eq!(verdict.state, SafetyState::Latched);
        assert_eq!(verdict.reason, Some(TripReason::KclRho));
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
        let bad = [
            (
                1,
                ActiveCalibration::new(1, [0.5, 1.25, 1.25], mid),
                "alpha=0.5 gain",
            ),
            (
                2,
                ActiveCalibration::new(2, [f32::NAN, 1.0, 2.0], mid),
                "NaN gain",
            ),
            (
                3,
                ActiveCalibration::new(3, [f32::INFINITY, 1.0, 1.0], mid),
                "Inf gain",
            ),
            (
                4,
                ActiveCalibration::new(4, [1.05, 1.05, 0.95], mid),
                "gain sum 3.05",
            ),
            (
                5,
                ActiveCalibration::new(5, [1.0; 3], [4_000.0, 2_048.0, 2_048.0]),
                "offset above box",
            ),
            (
                6,
                ActiveCalibration::new(6, [1.0; 3], [1_000.0, 2_048.0, 2_048.0]),
                "offset below box",
            ),
        ];
        for (_, cal, label) in bad {
            assert_no_permit(&mut supervisor, &cal, label);
        }
        let mut bad_crc = ActiveCalibration::new(7, [1.0; 3], mid);
        bad_crc.generation = 8;
        assert_no_permit(&mut supervisor, &bad_crc, "bad CRC");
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
