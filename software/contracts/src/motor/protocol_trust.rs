//! 增益闸门的线协议结论：枚举与判据。

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Trust {
    Unknown = 0,
    Trusted = 1,
    UntrustedExcitation = 2,
    UntrustedAmplitude = 3,
    UntrustedBias = 4,
    UntrustedChange = 5,
}

impl Trust {
    pub const fn from_u8(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::Unknown),
            1 => Some(Self::Trusted),
            2 => Some(Self::UntrustedExcitation),
            3 => Some(Self::UntrustedAmplitude),
            4 => Some(Self::UntrustedBias),
            5 => Some(Self::UntrustedChange),
            _ => None,
        }
    }

    pub const fn is_trusted(self) -> bool {
        matches!(self, Self::Trusted)
    }

    /// 只置位确定已通过的维度。
    pub const fn status_bits(self) -> u32 {
        use crate::joint::protocol_faults::{CONSISTENT_BIT, EXCITATION_OK_BIT};
        let excitation = 1u32 << EXCITATION_OK_BIT;
        let consistent = 1u32 << CONSISTENT_BIT;
        match self {
            Self::Trusted | Self::UntrustedAmplitude => excitation | consistent,
            Self::UntrustedBias | Self::UntrustedChange => excitation,
            Self::Unknown | Self::UntrustedExcitation => 0,
        }
    }

    pub const fn slow_bits(self) -> u8 {
        use crate::joint::protocol_icd::{
            SLOW_TRUST_AMPLITUDE_OK, SLOW_TRUST_BIAS_OK, SLOW_TRUST_CHANGE_OK,
            SLOW_TRUST_COMMITTED, SLOW_TRUST_EXCITATION_OK, SLOW_TRUST_TRUSTED,
        };
        match self {
            Self::Trusted => {
                SLOW_TRUST_TRUSTED
                    | SLOW_TRUST_EXCITATION_OK
                    | SLOW_TRUST_AMPLITUDE_OK
                    | SLOW_TRUST_BIAS_OK
                    | SLOW_TRUST_CHANGE_OK
                    | SLOW_TRUST_COMMITTED
            }
            Self::UntrustedAmplitude => {
                SLOW_TRUST_EXCITATION_OK | SLOW_TRUST_BIAS_OK | SLOW_TRUST_CHANGE_OK
            }
            Self::UntrustedChange => SLOW_TRUST_EXCITATION_OK | SLOW_TRUST_BIAS_OK,
            Self::UntrustedBias => SLOW_TRUST_EXCITATION_OK,
            Self::Unknown | Self::UntrustedExcitation => 0,
        }
    }
}

const _: () = assert!(core::mem::size_of::<Trust>() == 1);

#[cfg(test)]
mod tests {
    use super::Trust;

    #[test]
    fn unknown_is_zero_and_never_trusted() {
        assert_eq!(Trust::Unknown as u8, 0);
        assert!(!Trust::Unknown.is_trusted());
        for (raw, expected) in [
            (0, Some(Trust::Unknown)),
            (1, Some(Trust::Trusted)),
            (2, Some(Trust::UntrustedExcitation)),
            (3, Some(Trust::UntrustedAmplitude)),
            (4, Some(Trust::UntrustedBias)),
            (5, Some(Trust::UntrustedChange)),
            (6, None),
            (255, None),
        ] {
            assert_eq!(Trust::from_u8(raw), expected);
        }
    }

    #[test]
    fn status_and_slow_bits_only_claim_passed_dimensions() {
        use crate::joint::protocol_faults::{CONSISTENT_BIT, EXCITATION_OK_BIT};
        use crate::joint::protocol_icd::{
            SLOW_TRUST_AMPLITUDE_OK, SLOW_TRUST_BIAS_OK, SLOW_TRUST_CHANGE_OK,
            SLOW_TRUST_COMMITTED, SLOW_TRUST_EXCITATION_OK, SLOW_TRUST_TRUSTED,
        };
        let excitation = 1 << EXCITATION_OK_BIT;
        for (trust, bits, slow) in [
            (Trust::Unknown, 0, 0),
            (Trust::UntrustedExcitation, 0, 0),
            (Trust::UntrustedBias, excitation, SLOW_TRUST_EXCITATION_OK),
            (
                Trust::UntrustedChange,
                excitation,
                SLOW_TRUST_EXCITATION_OK | SLOW_TRUST_BIAS_OK,
            ),
            (
                Trust::UntrustedAmplitude,
                excitation | (1 << CONSISTENT_BIT),
                SLOW_TRUST_EXCITATION_OK | SLOW_TRUST_BIAS_OK | SLOW_TRUST_CHANGE_OK,
            ),
            (
                Trust::Trusted,
                excitation | (1 << CONSISTENT_BIT),
                SLOW_TRUST_TRUSTED
                    | SLOW_TRUST_EXCITATION_OK
                    | SLOW_TRUST_AMPLITUDE_OK
                    | SLOW_TRUST_BIAS_OK
                    | SLOW_TRUST_CHANGE_OK
                    | SLOW_TRUST_COMMITTED,
            ),
        ] {
            assert_eq!(trust.status_bits(), bits, "{trust:?}");
            assert_eq!(trust.slow_bits(), slow, "{trust:?}");
        }
        assert_eq!(Trust::Trusted.slow_bits() & 0xC0, 0);
    }
}
