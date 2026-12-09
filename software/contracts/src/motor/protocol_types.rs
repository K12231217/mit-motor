//! 物理量、定点数与模式枚举；量纲进标识符（PRE-06）。

use crate::motor::config_hw;

pub const Q15_FULL_SCALE: f32 = 32_768.0;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(transparent)]
pub struct Q15(i16);

impl Q15 {
    pub const ZERO: Self = Self(0);
    pub const MAX: Self = Self(i16::MAX);
    pub const MIN: Self = Self(i16::MIN);

    pub const fn from_raw(raw: i16) -> Self {
        Self(raw)
    }

    pub const fn raw(self) -> i16 {
        self.0
    }

    #[inline]
    pub fn to_ratio(self) -> f32 {
        f32::from(self.0) / Q15_FULL_SCALE
    }

    /// 四舍五入、饱和到 `[MIN, MAX]`；`NaN → ZERO`。不按 `D_MAX` 夹紧。
    #[inline]
    pub fn from_ratio(ratio: f32) -> Self {
        if ratio.is_nan() {
            return Self::ZERO;
        }
        let rounded = round_half_away_from_zero(ratio * Q15_FULL_SCALE);
        if rounded >= f32::from(i16::MAX) {
            Self::MAX
        } else if rounded <= f32::from(i16::MIN) {
            Self::MIN
        } else {
            Self::from_raw(rounded as i16)
        }
    }
}

pub(crate) fn round_half_away_from_zero(x: f32) -> f32 {
    if x.is_sign_negative() {
        x - 0.5
    } else {
        x + 0.5
    }
}

pub const MODULATION_MAX: f32 = 2.0 * config_hw::D_MAX - 1.0;

/// `MODULATION_MAX` 向零截断：`0.6 × 32768 = 19660.8 → 19660`。
pub const MODULATION_MAX_RAW: i16 = (MODULATION_MAX * Q15_FULL_SCALE) as i16;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(transparent)]
pub struct ClampedModulation(Q15);

impl ClampedModulation {
    pub const ZERO: Self = Self(Q15::ZERO);

    #[inline]
    pub const fn try_new(q: Q15) -> Result<Self, Q15> {
        let raw = q.raw();
        if raw >= -MODULATION_MAX_RAW && raw <= MODULATION_MAX_RAW {
            Ok(Self(q))
        } else {
            Err(q)
        }
    }

    #[inline]
    pub const fn new_clamped(q: Q15) -> Self {
        let max = MODULATION_MAX_RAW;
        let raw = q.raw();
        Self(Q15::from_raw(if raw > max {
            max
        } else if raw < -max {
            -max
        } else {
            raw
        }))
    }

    #[inline]
    pub const fn get(self) -> Q15 {
        self.0
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Duty {
    Coast,
    Pwm {
        a: ClampedModulation,
        b: ClampedModulation,
        c: ClampedModulation,
    },
}

impl Duty {
    pub const fn coast() -> Self {
        Self::Coast
    }

    pub const fn zero_modulation() -> Self {
        Self::Pwm {
            a: ClampedModulation::ZERO,
            b: ClampedModulation::ZERO,
            c: ClampedModulation::ZERO,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct RawSample3 {
    pub tick: u32,
    pub t_us: u32,
    pub code: [u16; 3],
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C)]
pub struct PhaseCurrent {
    pub a_amps: f32,
    pub b_amps: f32,
    pub c_amps: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C)]
pub struct DqTarget {
    pub d_amps: f32,
    pub q_amps: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C)]
pub struct DqVolts {
    pub d_v: f32,
    pub q_v: f32,
}

impl DqVolts {
    pub const ZERO: Self = Self { d_v: 0.0, q_v: 0.0 };
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Mode {
    SelfTest = 0,
    Standby = 1,
    Calibrate = 2,
    Run = 3,
    Bench = 4,
    Fault = 5,
}

impl Mode {
    pub const fn as_u8(self) -> u8 {
        self as u8
    }

    pub const fn from_u8(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::SelfTest),
            1 => Some(Self::Standby),
            2 => Some(Self::Calibrate),
            3 => Some(Self::Run),
            4 => Some(Self::Bench),
            5 => Some(Self::Fault),
            _ => None,
        }
    }

    pub const fn is_commandable(self) -> bool {
        matches!(
            self,
            Self::Standby | Self::Calibrate | Self::Run | Self::Bench
        )
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum CalibStep {
    C0Zero = 0,
    C1Polarity = 1,
    C2Direction = 2,
    C3GainAccum = 3,
    C4Bias = 4,
    C5Consistency = 5,
    C6Freeze = 6,
}

impl CalibStep {
    pub const fn as_u8(self) -> u8 {
        self as u8
    }

    pub const fn from_u8(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::C0Zero),
            1 => Some(Self::C1Polarity),
            2 => Some(Self::C2Direction),
            3 => Some(Self::C3GainAccum),
            4 => Some(Self::C4Bias),
            5 => Some(Self::C5Consistency),
            6 => Some(Self::C6Freeze),
            _ => None,
        }
    }

    pub const fn next(self) -> Option<Self> {
        match self {
            Self::C0Zero => Some(Self::C1Polarity),
            Self::C1Polarity => Some(Self::C2Direction),
            Self::C2Direction => Some(Self::C3GainAccum),
            Self::C3GainAccum => Some(Self::C4Bias),
            Self::C4Bias => Some(Self::C5Consistency),
            Self::C5Consistency => Some(Self::C6Freeze),
            Self::C6Freeze => None,
        }
    }
}

const _: () = assert!(core::mem::size_of::<Q15>() == 2);
const _: () = assert!(core::mem::size_of::<ClampedModulation>() == 2);
const _: () = assert!(core::mem::size_of::<RawSample3>() == 16);
const _: () = assert!(core::mem::offset_of!(RawSample3, tick) == 0);
const _: () = assert!(core::mem::offset_of!(RawSample3, t_us) == 4);
const _: () = assert!(core::mem::offset_of!(RawSample3, code) == 8);
const _: () = assert!(core::mem::size_of::<PhaseCurrent>() == 12);
const _: () = assert!(core::mem::size_of::<DqTarget>() == 8);
const _: () = assert!(core::mem::offset_of!(DqTarget, d_amps) == 0);
const _: () = assert!(core::mem::offset_of!(DqTarget, q_amps) == 4);
const _: () = assert!(core::mem::size_of::<DqVolts>() == 8);
const _: () = assert!(core::mem::offset_of!(DqVolts, d_v) == 0);
const _: () = assert!(core::mem::offset_of!(DqVolts, q_v) == 4);
const _: () = assert!(core::mem::size_of::<Mode>() == 1);
const _: () = assert!(core::mem::size_of::<CalibStep>() == 1);
const _: () = assert!(MODULATION_MAX < 1.0);
const _: () = assert!(MODULATION_MAX_RAW > 0);
const _: () = assert!(MODULATION_MAX_RAW < i16::MAX);
const _: () =
    assert!(0.5 + (MODULATION_MAX_RAW as f32) / (2.0 * Q15_FULL_SCALE) <= config_hw::D_MAX);
const _: () =
    assert!(0.5 - (MODULATION_MAX_RAW as f32) / (2.0 * Q15_FULL_SCALE) >= 1.0 - config_hw::D_MAX);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn q15_rounds_half_away_from_zero_and_saturates() {
        let half_lsb = 0.5 / Q15_FULL_SCALE;
        for (ratio, raw) in [
            (half_lsb, 1),
            (-half_lsb, -1),
            (1.0 / Q15_FULL_SCALE, 1),
            (-1.0 / Q15_FULL_SCALE, -1),
            (0.4 / Q15_FULL_SCALE, 0),
            (1.0, i16::MAX),
            (2.0, i16::MAX),
            (f32::INFINITY, i16::MAX),
            (-1.0, i16::MIN),
            (-2.0, i16::MIN),
            (f32::NEG_INFINITY, i16::MIN),
            (f32::NAN, 0),
            (0.0, 0),
        ] {
            assert_eq!(Q15::from_ratio(ratio).raw(), raw, "ratio {ratio}");
        }
    }

    #[test]
    fn q15_ratio_roundtrip_is_lossless() {
        for raw in [
            i16::MIN,
            -19_661,
            -19_660,
            -MODULATION_MAX_RAW,
            -1,
            0,
            1,
            MODULATION_MAX_RAW,
            19_660,
            19_661,
            i16::MAX,
        ] {
            assert_eq!(Q15::from_ratio(Q15::from_raw(raw).to_ratio()).raw(), raw);
        }
    }

    #[test]
    fn clamped_modulation_boundary_and_saturation() {
        assert_eq!(MODULATION_MAX_RAW, 19_660);
        let rounded = Q15::from_ratio(MODULATION_MAX);
        assert_eq!(rounded.raw(), 19_661);
        assert_eq!(ClampedModulation::try_new(rounded), Err(rounded));
        let clamped = ClampedModulation::new_clamped(rounded);
        assert_eq!(clamped.get().raw(), MODULATION_MAX_RAW);
        assert_eq!(
            ClampedModulation::try_new(Q15::from_raw(MODULATION_MAX_RAW)),
            Ok(clamped)
        );
        assert!(0.5 + f32::from(MODULATION_MAX_RAW) / (2.0 * Q15_FULL_SCALE) <= config_hw::D_MAX);
        for raw in [0, 1, -1, MODULATION_MAX_RAW, -MODULATION_MAX_RAW] {
            assert!(ClampedModulation::try_new(Q15::from_raw(raw)).is_ok());
        }
        for raw in [
            MODULATION_MAX_RAW + 1,
            -MODULATION_MAX_RAW - 1,
            i16::MIN,
            i16::MAX,
        ] {
            let q = Q15::from_raw(raw);
            assert_eq!(ClampedModulation::try_new(q), Err(q));
        }

        for (raw, expected) in [
            (i16::MAX, MODULATION_MAX_RAW),
            (i16::MIN, -MODULATION_MAX_RAW),
            (123, 123),
        ] {
            let saturated = ClampedModulation::new_clamped(Q15::from_raw(raw));
            assert_eq!(saturated.get().raw(), expected);
        }
    }

    #[test]
    fn duty_coast_stays_distinct_from_zero_modulation() {
        assert_ne!(Duty::Coast, Duty::zero_modulation());
        match Duty::zero_modulation() {
            Duty::Pwm { a, b, c } => {
                assert_eq!([a.get(), b.get(), c.get()], [Q15::ZERO; 3]);
            }
            Duty::Coast => panic!("zero_modulation 不得为 Coast"),
        }
    }

    #[test]
    fn calib_step_next_walks_all_seven_steps_once() {
        let mut step = CalibStep::from_u8(0);
        let mut seen = 0u8;
        while let Some(current) = step {
            assert_eq!(current.as_u8(), seen);
            seen += 1;
            step = current.next();
        }
        assert_eq!(seen, 7);
        assert_eq!(CalibStep::from_u8(7), None);
        assert_eq!(CalibStep::from_u8(0xFF), None);
    }
}
