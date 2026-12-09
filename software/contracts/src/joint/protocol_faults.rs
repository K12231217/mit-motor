//! 故障码与 32 bit 状态字，位定义与 HR §6 一致。

use crate::motor::protocol_types::Mode;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum FaultCode {
    None = 0,
    OverVoltage = 1,
    UnderVoltage = 2,
    OverCurrent = 3,
    OverTemp = 4,
    NfaultPin = 5,
    EncoderCrc = 6,
    ClockMismatch = 7,
    AdcTimeout = 8,
    CalibLatched = 9,
    CommTimeout = 10,
    HardFault = 11,
}

impl FaultCode {
    pub const fn as_u8(self) -> u8 {
        self as u8
    }

    pub const fn from_u8(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::None),
            1 => Some(Self::OverVoltage),
            2 => Some(Self::UnderVoltage),
            3 => Some(Self::OverCurrent),
            4 => Some(Self::OverTemp),
            5 => Some(Self::NfaultPin),
            6 => Some(Self::EncoderCrc),
            7 => Some(Self::ClockMismatch),
            8 => Some(Self::AdcTimeout),
            9 => Some(Self::CalibLatched),
            10 => Some(Self::CommTimeout),
            11 => Some(Self::HardFault),
            _ => None,
        }
    }
}

#[doc(hidden)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum CalibState {
    Idle = 0,
    Collecting = 1,
    Converged = 2,
    Frozen = 3,
    LatchedFault = 4,
}

impl CalibState {
    pub const fn from_u8(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::Idle),
            1 => Some(Self::Collecting),
            2 => Some(Self::Converged),
            3 => Some(Self::Frozen),
            4 => Some(Self::LatchedFault),
            _ => None,
        }
    }
}

pub const MODE_SHIFT: u32 = 0;
pub const MODE_MASK: u32 = 0xF;
pub const CALIB_SHIFT: u32 = 4;
pub const CALIB_MASK: u32 = 0x7;
pub const SAMPLE_VALID_BIT: u32 = 7;
pub const WINDOW_OK_BIT: u32 = 8;
pub const EXCITATION_OK_BIT: u32 = 9;
pub const CONSISTENT_BIT: u32 = 10;
pub const ENCODER_SHIFT: u32 = 11;
pub const ENCODER_MASK: u32 = 0xF;
pub const CMD_REJECT_BIT: u32 = 15;
pub const FAULT_SHIFT: u32 = 16;
pub const FAULT_MASK: u32 = 0xFF;
pub const SEQ_SHIFT: u32 = 24;
pub const SEQ_MASK: u32 = 0xFF;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(transparent)]
pub struct StatusWord(u32);

impl StatusWord {
    pub const ZERO: Self = Self(0);

    pub const fn from_raw(raw: u32) -> Self {
        Self(raw)
    }

    pub const fn raw(self) -> u32 {
        self.0
    }

    pub const fn mode_bits(self) -> u8 {
        ((self.0 >> MODE_SHIFT) & MODE_MASK) as u8
    }

    pub const fn calib_bits(self) -> u8 {
        ((self.0 >> CALIB_SHIFT) & CALIB_MASK) as u8
    }

    pub const fn sample_valid(self) -> bool {
        bit_set(self.0, SAMPLE_VALID_BIT)
    }

    pub const fn window_ok(self) -> bool {
        bit_set(self.0, WINDOW_OK_BIT)
    }

    pub const fn excitation_ok(self) -> bool {
        bit_set(self.0, EXCITATION_OK_BIT)
    }

    pub const fn consistent(self) -> bool {
        bit_set(self.0, CONSISTENT_BIT)
    }

    pub const fn encoder_bits(self) -> u8 {
        ((self.0 >> ENCODER_SHIFT) & ENCODER_MASK) as u8
    }

    pub const fn cmd_rejected(self) -> bool {
        bit_set(self.0, CMD_REJECT_BIT)
    }

    pub const fn fault_code_bits(self) -> u8 {
        ((self.0 >> FAULT_SHIFT) & FAULT_MASK) as u8
    }

    pub const fn frame_seq(self) -> u8 {
        ((self.0 >> SEQ_SHIFT) & SEQ_MASK) as u8
    }

    pub const fn mode(self) -> Option<Mode> {
        Mode::from_u8(self.mode_bits())
    }

    pub const fn calib_state(self) -> Option<CalibState> {
        CalibState::from_u8(self.calib_bits())
    }

    pub const fn fault_code(self) -> Option<FaultCode> {
        FaultCode::from_u8(self.fault_code_bits())
    }

    const fn with_field(self, shift: u32, mask: u32, value: u32) -> Self {
        Self((self.0 & !(mask << shift)) | ((value & mask) << shift))
    }

    #[must_use]
    pub const fn with_mode(self, mode: Mode) -> Self {
        self.with_field(MODE_SHIFT, MODE_MASK, mode.as_u8() as u32)
    }

    #[must_use]
    pub const fn with_calib(self, state: CalibState) -> Self {
        self.with_field(CALIB_SHIFT, CALIB_MASK, state as u32)
    }

    #[must_use]
    pub const fn with_fault(self, code: FaultCode) -> Self {
        self.with_field(FAULT_SHIFT, FAULT_MASK, code.as_u8() as u32)
    }

    #[must_use]
    pub const fn with_flag(self, bit: u32, set: bool) -> Self {
        if bit >= 32 {
            return self;
        }
        let mask = 1u32 << bit;
        if set {
            Self(self.0 | mask)
        } else {
            Self(self.0 & !mask)
        }
    }
}

const fn bit_set(raw: u32, bit: u32) -> bool {
    raw & (1 << bit) != 0
}

const _: () = assert!(core::mem::size_of::<StatusWord>() == 4);
const _: () = assert!(core::mem::size_of::<FaultCode>() == 1);
const _: () = assert!(core::mem::size_of::<CalibState>() == 1);
const _: () = assert!(MODE_MASK << MODE_SHIFT == 0x0000_000F);
const _: () = assert!(CALIB_MASK << CALIB_SHIFT == 0x0000_0070);
const _: () = assert!(FAULT_MASK << FAULT_SHIFT == 0x00FF_0000);
const _: () = assert!(SEQ_MASK << SEQ_SHIFT == 0xFF00_0000);
const _: () = assert!(MODE_SHIFT + 4 == CALIB_SHIFT);
const _: () = assert!(CALIB_SHIFT + 3 == SAMPLE_VALID_BIT);
const _: () = assert!(SAMPLE_VALID_BIT + 1 == WINDOW_OK_BIT);
const _: () = assert!(WINDOW_OK_BIT + 1 == EXCITATION_OK_BIT);
const _: () = assert!(EXCITATION_OK_BIT + 1 == CONSISTENT_BIT);
const _: () = assert!(CONSISTENT_BIT + 1 == ENCODER_SHIFT);
const _: () = assert!(ENCODER_SHIFT + 4 == CMD_REJECT_BIT);
const _: () = assert!(CMD_REJECT_BIT + 1 == FAULT_SHIFT);
const _: () = assert!(FAULT_SHIFT + 8 == SEQ_SHIFT);
const _: () = assert!(SEQ_SHIFT + 8 == 32);

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motor::protocol_trust::Trust;

    #[test]
    fn setters_preserve_unrelated_fields() {
        let word = StatusWord::from_raw(0xA5A5_0000)
            .with_mode(Mode::Run)
            .with_calib(CalibState::Frozen)
            .with_fault(FaultCode::OverCurrent)
            .with_flag(SAMPLE_VALID_BIT, true)
            .with_flag(SAMPLE_VALID_BIT, false);
        assert_eq!(word.mode(), Some(Mode::Run));
        assert_eq!(word.calib_state(), Some(CalibState::Frozen));
        assert_eq!(word.fault_code(), Some(FaultCode::OverCurrent));
        assert!(!word.sample_valid());
        assert_eq!(word.frame_seq(), 0xA5);
    }

    #[test]
    fn trust_bits_land_on_the_documented_status_bits() {
        let all_passed = StatusWord::ZERO
            .with_flag(EXCITATION_OK_BIT, true)
            .with_flag(CONSISTENT_BIT, true);
        assert_eq!(all_passed.raw(), Trust::Trusted.status_bits());
        let excitation_only = StatusWord::ZERO.with_flag(EXCITATION_OK_BIT, true);
        assert_eq!(excitation_only.raw(), Trust::UntrustedBias.status_bits());
        assert_eq!(excitation_only.raw() & (1 << CONSISTENT_BIT), 0);
    }

    #[test]
    fn out_of_range_flag_bit_is_a_noop() {
        let word = StatusWord::from_raw(0x1234_5678);
        assert_eq!(word.with_flag(32, true), word);
        assert_eq!(word.with_flag(u32::MAX, true), word);
    }
}
