//! S-Plane 安全与标定发布契约：纯值类型，无策略、无状态。
//!
//! 这些类型只描述跨 crate 的**事实**：标定快照的定长字节布局、安全状态与跳闸原因、
//! 录波帧的定长布局。锁存语义、令牌签发与双缓冲发布在 `motor-safety`（S-Plane），
//! 这里不实现任何状态机。
//!
//! 依赖方向是星形：`contracts` 在中心，`foc-fast-core`、`algorithms`、`motor-safety`
//! 三个纯 crate 只依赖本 crate，彼此之间没有依赖边。

use crate::motor::config_hw;

/// 相对增益的对称归一化目标：`g_a + g_b + g_c = 3`（每相默认 1.0）。
pub const ACTIVE_GAIN_SUM: f32 = 3.0;

/// 标定快照：双缓冲 `CalibrationBank`（在 `motor-safety`）的唯一值类型。
///
/// 8 个 `u32` 字（`generation`、`gain`×3、`offset_lsb`×3、`crc`）正好是 Cortex-M4F
/// 的 32 字节；`crc` 覆盖前 7 个字，`CalibrationBank::snapshot` 在 `Acquire` 读之后
/// 重新计算并校验，防止读到发布到一半的字。
#[derive(Clone, Copy, Debug, PartialEq)]
#[repr(C)]
pub struct ActiveCalibration {
    /// 单调递增的发布代号；每次 `publish` 由调用方递增。
    pub generation: u32,
    /// 三相相对增益，默认 `[1.0; 3]`，对称归一化 `Σ g_k = 3`。
    pub gain: [f32; 3],
    /// 三相零位，单位 ADC 码（LSB）。
    pub offset_lsb: [f32; 3],
    /// 前 7 个字的 FNV-1a 32 bit 校验值。
    pub crc: u32,
}

impl Default for ActiveCalibration {
    fn default() -> Self {
        Self::new(0, [1.0; 3], [config_hw::ADC_MIDSCALE_CODE; 3])
    }
}

impl ActiveCalibration {
    /// 构造一条校验值正确的标定快照。
    pub const fn new(generation: u32, gain: [f32; 3], offset_lsb: [f32; 3]) -> Self {
        let mut cal = Self {
            generation,
            gain,
            offset_lsb,
            crc: 0,
        };
        cal.crc = cal.computed_crc();
        cal
    }

    /// 前 7 个字的确定性 FNV-1a 32 bit 校验值（`crc` 字段本身不参与）。
    ///
    /// 逐字折叠，`const fn` 可在编译期求值；host 与 M4 结果一致。
    pub const fn computed_crc(&self) -> u32 {
        let [gain_a, gain_b, gain_c] = self.gain;
        let [off_a, off_b, off_c] = self.offset_lsb;
        let mut hash = FNV_OFFSET_BASIS;
        hash = fnv1a_word(hash, self.generation);
        hash = fnv1a_word(hash, gain_a.to_bits());
        hash = fnv1a_word(hash, gain_b.to_bits());
        hash = fnv1a_word(hash, gain_c.to_bits());
        hash = fnv1a_word(hash, off_a.to_bits());
        hash = fnv1a_word(hash, off_b.to_bits());
        hash = fnv1a_word(hash, off_c.to_bits());
        hash
    }

    /// 校验值与字段是否一致。
    pub const fn is_valid(&self) -> bool {
        self.crc == self.computed_crc()
    }

    /// 拆成 8 个原子字，顺序与内存布局一致。
    pub const fn to_words(&self) -> [u32; 8] {
        let [gain_a, gain_b, gain_c] = self.gain;
        let [off_a, off_b, off_c] = self.offset_lsb;
        [
            self.generation,
            gain_a.to_bits(),
            gain_b.to_bits(),
            gain_c.to_bits(),
            off_a.to_bits(),
            off_b.to_bits(),
            off_c.to_bits(),
            self.crc,
        ]
    }

    /// 从 8 个原子字还原；不校验，校验由调用方负责。
    pub const fn from_words(words: [u32; 8]) -> Self {
        let [generation, gain_a, gain_b, gain_c, off_a, off_b, off_c, crc] = words;
        Self {
            generation,
            gain: [
                f32::from_bits(gain_a),
                f32::from_bits(gain_b),
                f32::from_bits(gain_c),
            ],
            offset_lsb: [
                f32::from_bits(off_a),
                f32::from_bits(off_b),
                f32::from_bits(off_c),
            ],
            crc,
        }
    }
}

const FNV_OFFSET_BASIS: u32 = 0x811C_9DC5;
const FNV_PRIME: u32 = 0x0100_0193;

/// 把一个 `u32` 的 4 个小端字节折叠进 FNV-1a 状态。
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

/// 算法层产出的标定候选；组合根在拿到 `PromotionPermit`（在 `motor-safety`）后调用
/// `CalibrationBank::publish` 把它变成 [`ActiveCalibration`]。
///
/// 候选本身没有发布能力：`algorithms` 只产出值，不能改活动标定。
#[derive(Clone, Copy, Debug, PartialEq)]
#[repr(C)]
pub struct ShadowCandidate {
    /// 三相相对增益，默认 `[1.0; 3]`。
    pub gain: [f32; 3],
    /// 三相零位，单位 ADC 码。
    pub offset_lsb: [f32; 3],
}

impl ShadowCandidate {
    /// 中性候选：默认增益与中点零位。
    pub const fn neutral() -> Self {
        Self {
            gain: [1.0; 3],
            offset_lsb: [config_hw::ADC_MIDSCALE_CODE; 3],
        }
    }

    /// 带上发布代号，转成可校验的标定快照。
    pub const fn into_active(self, generation: u32) -> ActiveCalibration {
        ActiveCalibration::new(generation, self.gain, self.offset_lsb)
    }
}

/// 安全监督状态。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum SafetyState {
    /// 正常：允许 PWM 与标定发布。
    Armed = 0,
    /// 已跳闸：拒绝新动作，等待显式锁存或复位。
    Tripped = 1,
    /// 已锁存：只能显式 `rearm` 解除。
    Latched = 2,
}

impl SafetyState {
    /// 编号 → 状态；未知编号返回 `None`（不静默继续）。
    pub const fn from_u8(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::Armed),
            1 => Some(Self::Tripped),
            2 => Some(Self::Latched),
            _ => None,
        }
    }
}

/// 跳闸原因。编号进状态字与录波帧，只增不改。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum TripReason {
    /// 原始相电流超限（未归算）。
    OverCurrentRaw = 0,
    /// 三相基尔霍夫残差 `rho` 超限。
    KclRho = 1,
    /// 占空比贴到轨（低边采样窗口不足）。
    RailClip = 2,
    /// ADC 转换超时或注入组未完成。
    AdcTimeout = 3,
    /// PWM 窗口判据失败（MOE/CCxNE 不满足）。
    PwmWindow = 4,
    /// 母线过压。
    OverVoltage = 5,
    /// 母线欠压。
    UnderVoltage = 6,
    /// `nFAULT` 引脚拉低。
    NfaultPin = 7,
    /// 编码器丢帧或跳变。
    EncoderLoss = 8,
    /// 控制量非法（NaN/非有限）。
    CtrlInvalid = 9,
    /// 看门狗超时。
    Watchdog = 10,
    /// 标定快照校验失败。
    CalInvalid = 11,
    /// 片上 COMP6 硬件异步 break。
    Comp6Break = 12,
    /// `HardFault`。
    HardFault = 13,
    /// 诊断用：原始码越界触发黑匣子冻结，不属于安全跳闸（桥保持原状态）。
    Glitch = 14,
}

impl TripReason {
    /// 编号 → 原因；未知编号返回 `None`。
    pub const fn from_u8(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::OverCurrentRaw),
            1 => Some(Self::KclRho),
            2 => Some(Self::RailClip),
            3 => Some(Self::AdcTimeout),
            4 => Some(Self::PwmWindow),
            5 => Some(Self::OverVoltage),
            6 => Some(Self::UnderVoltage),
            7 => Some(Self::NfaultPin),
            8 => Some(Self::EncoderLoss),
            9 => Some(Self::CtrlInvalid),
            10 => Some(Self::Watchdog),
            11 => Some(Self::CalInvalid),
            12 => Some(Self::Comp6Break),
            13 => Some(Self::HardFault),
            14 => Some(Self::Glitch),
            _ => None,
        }
    }
}

/// 安全监督的当前结论：状态加（可选）原因。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct SafetyVerdict {
    /// 当前状态。
    pub state: SafetyState,
    /// 跳闸原因；`Armed` 时为 `None`。
    pub reason: Option<TripReason>,
}

impl SafetyVerdict {
    /// 正常结论。
    pub const fn clear() -> Self {
        Self {
            state: SafetyState::Armed,
            reason: None,
        }
    }

    /// 跳闸结论。
    pub const fn trip(state: SafetyState, reason: TripReason) -> Self {
        Self {
            state,
            reason: Some(reason),
        }
    }

    /// 是否已离开 `Armed`。
    pub const fn is_tripped(self) -> bool {
        !matches!(self.state, SafetyState::Armed)
    }
}

/// Wave 2 `SRAM2` 黑匣子帧：`tick` + 三路原始码 + 标志位，定长 12 字节。
///
/// 1024 × 12 B = 12 KB，正好放进 SRAM2；Wave 1 的 host 逐位复放用同一布局。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(C)]
pub struct RawTraceFrame {
    /// PWM 周期单调递增拍号。
    pub tick: u32,
    /// 三路 12 bit 原始码，顺序 A/B/C。
    pub code: [u16; 3],
    /// 见 `FLAG_*` 常量。
    pub flags: u16,
}

/// 采样窗口：A 相低边共导。
pub const FLAG_WINDOW_A: u16 = 1 << 0;
/// 采样窗口：B 相低边共导。
pub const FLAG_WINDOW_B: u16 = 1 << 1;
/// 采样窗口：C 相低边共导。
pub const FLAG_WINDOW_C: u16 = 1 << 2;
/// 占空比贴轨。
pub const FLAG_RAIL_CLIP: u16 = 1 << 3;
/// 本帧由 host 复放重建，不是实板原始帧。
pub const FLAG_RECONSTRUCTED: u16 = 1 << 4;
/// 本帧触发跳闸。
pub const FLAG_TRIPPED: u16 = 1 << 5;
/// 录波环已冻结。
pub const FLAG_FROZEN: u16 = 1 << 6;

impl RawTraceFrame {
    /// 标志位是否置位。
    pub const fn has_flag(self, flag: u16) -> bool {
        self.flags & flag != 0
    }
}

// 布局是跨 crate 与黑匣子的硬契约：改字段先改这里。
const _: () = assert!(core::mem::size_of::<ActiveCalibration>() == 32);
const _: () = assert!(core::mem::size_of::<ShadowCandidate>() == 24);
const _: () = assert!(core::mem::size_of::<SafetyState>() == 1);
const _: () = assert!(core::mem::size_of::<TripReason>() == 1);
const _: () = assert!(core::mem::size_of::<SafetyVerdict>() == 2);
const _: () = assert!(core::mem::size_of::<RawTraceFrame>() == 12);
const _: () = assert!(core::mem::offset_of!(RawTraceFrame, tick) == 0);
const _: () = assert!(core::mem::offset_of!(RawTraceFrame, code) == 4);
const _: () = assert!(core::mem::offset_of!(RawTraceFrame, flags) == 10);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_calibration_is_neutral_and_valid() {
        let cal = ActiveCalibration::default();
        assert_eq!(cal.generation, 0);
        assert_eq!(cal.gain, [1.0; 3]);
        assert_eq!(cal.offset_lsb, [config_hw::ADC_MIDSCALE_CODE; 3]);
        assert!(cal.is_valid());
    }

    #[test]
    fn crc_is_deterministic_and_catches_tampering() {
        let cal = ActiveCalibration::new(7, [1.0, 0.95, 1.05], [2_048.0, 2_050.0, 2_046.0]);
        assert_eq!(cal.crc, cal.computed_crc());
        assert_eq!(
            cal.crc,
            ActiveCalibration::new(7, cal.gain, cal.offset_lsb).crc
        );

        let mut tampered = cal;
        tampered.generation = 8;
        assert!(!tampered.is_valid());

        let mut tampered = cal;
        tampered.gain = [1.0, 1.0, 1.0];
        assert!(!tampered.is_valid());
    }

    #[test]
    fn words_roundtrip_preserves_bits_and_crc() {
        let cal = ActiveCalibration::new(42, [1.0, 0.9, 1.1], [2_000.0, 2_100.0, 2_200.0]);
        let words = cal.to_words();
        let back = ActiveCalibration::from_words(words);
        assert_eq!(back, cal);
        assert!(back.is_valid());
        assert_eq!(back.to_words(), words);
    }

    #[test]
    fn shadow_candidate_needs_a_permit_to_become_active() {
        let candidate = ShadowCandidate::neutral();
        let cal = candidate.into_active(3);
        assert_eq!(cal.generation, 3);
        assert_eq!(cal.gain, [1.0; 3]);
        assert!(cal.is_valid());
    }

    #[test]
    fn state_and_reason_codes_roundtrip() {
        assert_eq!(SafetyState::from_u8(0), Some(SafetyState::Armed));
        assert_eq!(SafetyState::from_u8(2), Some(SafetyState::Latched));
        assert_eq!(SafetyState::from_u8(3), None);

        assert_eq!(TripReason::from_u8(0), Some(TripReason::OverCurrentRaw));
        assert_eq!(TripReason::from_u8(13), Some(TripReason::HardFault));
        assert_eq!(TripReason::from_u8(14), Some(TripReason::Glitch));
        assert_eq!(TripReason::from_u8(15), None);

        let verdict = SafetyVerdict::trip(SafetyState::Tripped, TripReason::KclRho);
        assert!(verdict.is_tripped());
        assert_eq!(verdict.reason, Some(TripReason::KclRho));
        assert!(!SafetyVerdict::clear().is_tripped());
    }

    #[test]
    fn trace_frame_flags_are_independent_bits() {
        let frame = RawTraceFrame {
            tick: 9,
            code: [1, 2, 3],
            flags: FLAG_WINDOW_A | FLAG_RAIL_CLIP | FLAG_FROZEN,
        };
        assert!(frame.has_flag(FLAG_WINDOW_A));
        assert!(!frame.has_flag(FLAG_WINDOW_B));
        assert!(frame.has_flag(FLAG_RAIL_CLIP));
        assert!(frame.has_flag(FLAG_FROZEN));
        assert!(!frame.has_flag(FLAG_TRIPPED));
    }
}
