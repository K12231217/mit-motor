//! S-Plane 安全与标定发布契约：纯值类型，无策略、无状态。

use crate::motor::config_hw;

pub const ACTIVE_GAIN_SUM: f32 = 3.0;

/// 8 个 `u32` 字：`generation`、`gain`×3、`offset_lsb`×3、`crc`。
#[derive(Clone, Copy, Debug, PartialEq)]
#[repr(C)]
pub struct ActiveCalibration {
    pub generation: u32,
    pub gain: [f32; 3],
    pub offset_lsb: [f32; 3],
    pub crc: u32,
}

impl Default for ActiveCalibration {
    fn default() -> Self {
        Self::new(0, [1.0; 3], [config_hw::ADC_MIDSCALE_CODE; 3])
    }
}

impl ActiveCalibration {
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

    pub const fn is_valid(&self) -> bool {
        self.crc == self.computed_crc()
    }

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

const fn fnv1a_word(mut hash: u32, word: u32) -> u32 {
    let mut i = 0u32;
    while i < 4 {
        hash ^= (word >> (i * 8)) & 0xFF;
        hash = hash.wrapping_mul(FNV_PRIME);
        i += 1;
    }
    hash
}

#[derive(Clone, Copy, Debug, PartialEq)]
#[repr(C)]
pub struct ShadowCandidate {
    pub gain: [f32; 3],
    pub offset_lsb: [f32; 3],
}

impl ShadowCandidate {
    pub const fn neutral() -> Self {
        Self {
            gain: [1.0; 3],
            offset_lsb: [config_hw::ADC_MIDSCALE_CODE; 3],
        }
    }

    pub const fn into_active(self, generation: u32) -> ActiveCalibration {
        ActiveCalibration::new(generation, self.gain, self.offset_lsb)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum SafetyState {
    Armed = 0,
    Tripped = 1,
    Latched = 2,
}

impl SafetyState {
    pub const fn from_u8(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::Armed),
            1 => Some(Self::Tripped),
            2 => Some(Self::Latched),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum TripReason {
    OverCurrentRaw = 0,
    KclRho = 1,
    RailClip = 2,
    AdcTimeout = 3,
    PwmWindow = 4,
    OverVoltage = 5,
    UnderVoltage = 6,
    NfaultPin = 7,
    EncoderLoss = 8,
    CtrlInvalid = 9,
    Watchdog = 10,
    CalInvalid = 11,
    Comp6Break = 12,
    HardFault = 13,
    Glitch = 14,
}

impl TripReason {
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

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct SafetyVerdict {
    pub state: SafetyState,
    pub reason: Option<TripReason>,
}

impl SafetyVerdict {
    pub const fn clear() -> Self {
        Self {
            state: SafetyState::Armed,
            reason: None,
        }
    }

    pub const fn trip(state: SafetyState, reason: TripReason) -> Self {
        Self {
            state,
            reason: Some(reason),
        }
    }

    pub const fn is_tripped(self) -> bool {
        !matches!(self.state, SafetyState::Armed)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(C)]
pub struct RawTraceFrame {
    pub tick: u32,
    pub code: [u16; 3],
    pub flags: u16,
}

pub const FLAG_WINDOW_A: u16 = 1 << 0;
pub const FLAG_WINDOW_B: u16 = 1 << 1;
pub const FLAG_WINDOW_C: u16 = 1 << 2;
pub const FLAG_RAIL_CLIP: u16 = 1 << 3;
pub const FLAG_RECONSTRUCTED: u16 = 1 << 4;
pub const FLAG_TRIPPED: u16 = 1 << 5;
pub const FLAG_FROZEN: u16 = 1 << 6;

impl RawTraceFrame {
    pub const fn has_flag(self, flag: u16) -> bool {
        self.flags & flag != 0
    }
}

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
        let cal = ShadowCandidate::neutral().into_active(3);
        assert_eq!(cal.generation, 3);
        assert_eq!(cal.gain, [1.0; 3]);
        assert!(cal.is_valid());
    }

    #[test]
    fn state_and_reason_codes_roundtrip() {
        assert_eq!(SafetyState::from_u8(0), Some(SafetyState::Armed));
        assert_eq!(SafetyState::from_u8(2), Some(SafetyState::Latched));
        assert_eq!(SafetyState::from_u8(3), None);
        for (raw, expected) in [
            (0, Some(TripReason::OverCurrentRaw)),
            (13, Some(TripReason::HardFault)),
            (14, Some(TripReason::Glitch)),
            (15, None),
        ] {
            assert_eq!(TripReason::from_u8(raw), expected);
        }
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
