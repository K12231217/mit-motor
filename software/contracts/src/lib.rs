//! 全工程接口事实表的唯一来源：物理量、器件预算、线上帧与状态字、跨优先级通道。
//!
//! 零依赖、`no_std`、无堆、无不安全代码；每个线上结构都有 size/offset 编译期断言。

#![no_std]
#![forbid(unsafe_code)]
#![deny(clippy::unwrap_used)]
#![deny(clippy::expect_used)]
#![deny(clippy::indexing_slicing)]
#![deny(rustdoc::broken_intra_doc_links)]
#![warn(
    clippy::doc_markdown,
    clippy::too_long_first_doc_paragraph,
    clippy::doc_lazy_continuation
)]

pub mod joint;
pub mod motor;

pub use crate::joint::protocol_events::{CalibPayload, Cmd, Event};
pub use crate::joint::protocol_faults::{CalibState, FaultCode, StatusWord};
pub use crate::joint::protocol_fsm::{LoopAction, MotorState, Reject, SysEvent};
pub use crate::joint::protocol_icd::{
    CmdFrame, DecodeError, FbDiagFrame, FbFrame, SlowFrame, SlowPage0, SlowPage1, SlowPage2,
    SlowPage3, CLASSIC_CAN_MAX_BYTES, ICD_VERSION, SLOW_PAGE_COUNT,
};
pub use crate::joint::protocol_snapshot::{
    CmdSnapshot, CmdView, FastSnapshot, FastView, GainSnapshot, GainView,
};
pub use crate::motor::protocol_safety::{
    ActiveCalibration, RawTraceFrame, SafetyState, SafetyVerdict, ShadowCandidate, TripReason,
};
pub use crate::motor::protocol_trust::Trust;
pub use crate::motor::protocol_types::{
    CalibStep, ClampedModulation, DqTarget, Duty, Mode, PhaseCurrent, RawSample3, Q15,
};

#[cfg(test)]
extern crate std;
#[cfg(test)]
pub mod test_support {
    pub struct PropRng(u64);
    impl PropRng {
        pub fn new(seed: u64) -> Self {
            Self(seed)
        }
        pub fn next_u64(&mut self) -> u64 {
            self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
            let mut z = self.0;
            z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
            z ^ (z >> 31)
        }
        pub fn byte(&mut self) -> u8 {
            (self.next_u64() >> 56) as u8
        }
        pub fn u16(&mut self) -> u16 {
            (self.next_u64() >> 48) as u16
        }
        pub fn u32(&mut self) -> u32 {
            (self.next_u64() >> 32) as u32
        }
        pub fn i16(&mut self) -> i16 {
            self.u16() as i16
        }
        pub fn below(&mut self, n: u64) -> u64 {
            self.next_u64() % n
        }
        pub fn range64(&mut self, lo: f64, hi: f64) -> f64 {
            let unit = ((self.next_u64() >> 11) as f64) * (1.0 / ((1_u64 << 53) as f64));
            lo + unit * (hi - lo)
        }
        pub fn bytes8(&mut self) -> [u8; 8] {
            self.next_u64().to_le_bytes()
        }
        pub fn corrupt(&mut self, bytes: &mut [u8]) {
            let at = (self.next_u64() % bytes.len() as u64) as usize;
            let bit = (self.next_u64() % 8) as u32;
            if let Some(cell) = bytes.get_mut(at) {
                *cell ^= 1 << bit;
            }
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::joint::{protocol_faults as faults, protocol_icd as icd};
    #[test]
    fn duty_coast_is_six_low_not_zero_modulation() {
        assert_ne!(Duty::coast(), Duty::zero_modulation());
        assert!(matches!(Duty::coast(), Duty::Coast));
    }
    #[test]
    fn mode_and_calib_encoding_matches_status_word_bits() {
        for raw in 0u8..=5 {
            let Some(mode) = Mode::from_u8(raw) else {
                panic!("mode {raw} must exist")
            };
            assert_eq!(mode.as_u8(), raw);
            assert_eq!(StatusWord::from_raw(u32::from(raw)).mode(), Some(mode));
        }
        for raw in 0u8..=4 {
            let Some(state) = CalibState::from_u8(raw) else {
                panic!("calib state {raw} must exist")
            };
            let word = StatusWord::from_raw(u32::from(raw) << faults::CALIB_SHIFT);
            assert_eq!(word.calib_state(), Some(state));
            assert_eq!(word.mode_bits(), 0);
        }
    }
    #[test]
    fn status_word_bit_fields_do_not_overlap() {
        let all = StatusWord::from_raw(u32::MAX);
        assert_eq!(all.mode_bits(), 0xF);
        assert_eq!(all.calib_bits(), 0x7);
        assert!(all.sample_valid());
        assert!(all.window_ok());
        assert!(all.excitation_ok());
        assert!(all.consistent());
        assert_eq!(all.encoder_bits(), 0xF);
        assert_eq!(all.fault_code_bits(), 0xFF);
        assert_eq!(all.frame_seq(), 0xFF);
        let calib = StatusWord::from_raw(1 << faults::CALIB_SHIFT);
        assert_eq!(calib.calib_bits(), 1);
        assert_eq!(calib.mode_bits(), 0);
        assert_eq!(calib.encoder_bits(), 0);
        assert_eq!(calib.fault_code_bits(), 0);
        assert_eq!(calib.frame_seq(), 0);
        assert!(!calib.sample_valid());
        let fault =
            StatusWord::from_raw(u32::from(FaultCode::OverCurrent.as_u8()) << faults::FAULT_SHIFT);
        assert_eq!(fault.fault_code(), Some(FaultCode::OverCurrent));
        assert_eq!(fault.frame_seq(), 0);
        assert_eq!(fault.mode_bits(), 0);
    }
    #[test]
    fn slow_frame_trust_bits_complement_status_bits() {
        assert_eq!(icd::SLOW_TRUST_TRUSTED, 1 << 0);
        assert_eq!(icd::SLOW_TRUST_EXCITATION_OK, 1 << 1);
        assert_eq!(icd::SLOW_TRUST_AMPLITUDE_OK, 1 << 2);
        assert_eq!(icd::SLOW_TRUST_BIAS_OK, 1 << 3);
        assert_eq!(icd::SLOW_TRUST_CHANGE_OK, 1 << 4);
        assert_eq!(icd::SLOW_TRUST_COMMITTED, 1 << 5);
        assert_eq!(
            icd::SLOW_TRUST_TRUSTED
                | icd::SLOW_TRUST_EXCITATION_OK
                | icd::SLOW_TRUST_AMPLITUDE_OK
                | icd::SLOW_TRUST_BIAS_OK
                | icd::SLOW_TRUST_CHANGE_OK
                | icd::SLOW_TRUST_COMMITTED,
            0x3F
        );
        assert!(StatusWord::from_raw(1 << faults::EXCITATION_OK_BIT).excitation_ok());
        assert!(StatusWord::from_raw(1 << faults::CONSISTENT_BIT).consistent());
        assert_eq!(icd::SLOW_TRUST_RESERVED_MASK, 0xC0);
        assert_eq!(u32::from(icd::SLOW_TRUST_RESERVED_MASK) & 0x3F, 0);
    }
    #[test]
    fn status_word_unknown_codes_are_not_silently_accepted() {
        for raw in 6u8..=15 {
            assert_eq!(Mode::from_u8(raw), None);
            assert_eq!(StatusWord::from_raw(u32::from(raw)).mode(), None);
        }
        for raw in 5u8..=7 {
            assert_eq!(CalibState::from_u8(raw), None);
            assert_eq!(
                StatusWord::from_raw(u32::from(raw) << faults::CALIB_SHIFT).calib_state(),
                None
            );
        }
        for raw in 12u8..=255 {
            assert_eq!(FaultCode::from_u8(raw), None);
        }
        assert_eq!(
            StatusWord::from_raw(u32::from(12u8) << faults::FAULT_SHIFT).fault_code(),
            None
        );
    }
}
