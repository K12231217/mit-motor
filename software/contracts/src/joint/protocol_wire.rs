//! 线协议 ↔ 内部类型的唯一换算入口。

use crate::joint::protocol_events::{CalibPayload, Cmd};
use crate::joint::protocol_icd::{
    CmdFrame, CMD_FLAG_BENCH_INJECT, CMD_FLAG_CLEAR_FAULT, CMD_FLAG_COMMIT_CALIB, CMD_FLAG_ENABLE,
    GAIN_Q14_ONE, LSB_AMPS, LSB_BENCH_AMPS, LSB_THETA_RAD,
};
use crate::joint::protocol_snapshot::CmdView;
use crate::motor::config_hw as hw;
use crate::motor::protocol_types::{
    round_half_away_from_zero, ClampedModulation, DqTarget, Mode, Q15,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WireError {
    MissingCalibPayload,
    InvalidMode,
    InvalidBenchPhase,
}

pub const fn ma_to_amps(ma: i16) -> f32 {
    ma as f32 * LSB_AMPS
}

pub fn amps_to_ma(amps: f32) -> i16 {
    round_sat_i16(amps / LSB_AMPS)
}

pub fn rad_to_theta_u16(rad: f32) -> u16 {
    if !rad.is_finite() {
        return 0;
    }
    let mut wrapped = rad % core::f32::consts::TAU;
    if wrapped < 0.0 {
        wrapped += core::f32::consts::TAU;
    }
    (((wrapped / LSB_THETA_RAD + 0.5) as u32) & 0xFFFF) as u16
}

pub fn det_to_1e5(d: f32) -> u16 {
    round_sat_u16(d * 1e5)
}

pub fn z_to_1e4(z: f32) -> u16 {
    round_sat_u16(z * 1e4)
}

pub fn gain_to_q14(gain: f32) -> u16 {
    round_sat_u16(gain * f32::from(GAIN_Q14_ONE))
}

pub fn duty_to_modulation(duty: u16) -> ClampedModulation {
    let arr = f32::from(hw::PWM_ARR);
    let ratio = f32::from(duty.min(hw::PWM_ARR)) / arr;
    ClampedModulation::new_clamped(Q15::from_ratio(2.0 * ratio - 1.0))
}

pub fn duty_words_to_modulations(duty: [u16; 3]) -> [ClampedModulation; 3] {
    duty.map(duty_to_modulation)
}

pub fn modulation_to_duty_norm(m: ClampedModulation) -> f32 {
    (m.get().to_ratio() + 1.0) * 0.5
}

/// 优先级：清故障 > 提交标定 > 台架注入 > 模式/目标。
pub fn cmd_from_frame(frame: &CmdFrame, calib: Option<CalibPayload>) -> Result<Cmd, WireError> {
    if frame.flags & CMD_FLAG_CLEAR_FAULT != 0 {
        return Ok(Cmd::ClearFault);
    }
    if frame.flags & CMD_FLAG_COMMIT_CALIB != 0 {
        return calib
            .map(Cmd::CommitCalib)
            .ok_or(WireError::MissingCalibPayload);
    }
    if frame.flags & CMD_FLAG_BENCH_INJECT != 0 {
        if frame.aux > 2 {
            return Err(WireError::InvalidBenchPhase);
        }
        return Ok(Cmd::Bench {
            phase_sel: frame.aux,
            amps: ma_to_amps(frame.i_q_ref_ma),
        });
    }
    let mode = Mode::from_u8(frame.mode_raw()).ok_or(WireError::InvalidMode)?;
    if !mode.is_commandable() {
        return Err(WireError::InvalidMode);
    }
    if frame.i_d_ref_ma == 0 && frame.i_q_ref_ma == 0 && frame.flags & CMD_FLAG_ENABLE == 0 {
        return Ok(Cmd::SetMode(mode));
    }
    Ok(Cmd::SetTarget(DqTarget {
        d_amps: ma_to_amps(frame.i_d_ref_ma),
        q_amps: ma_to_amps(frame.i_q_ref_ma),
    }))
}

pub fn cmd_to_view(cmd: Cmd, mut base: CmdView) -> CmdView {
    base.i_dq_amps = [0.0, 0.0];
    base.bench_phase = 0xFF;
    base.bench_amps_10ma = 0;
    base.flags &=
        !(CMD_FLAG_ENABLE | CMD_FLAG_CLEAR_FAULT | CMD_FLAG_COMMIT_CALIB | CMD_FLAG_BENCH_INJECT);
    match cmd {
        Cmd::SetMode(mode) => base.mode = mode.as_u8(),
        Cmd::SetTarget(target) => {
            base.i_dq_amps = [target.d_amps, target.q_amps];
            base.flags |= CMD_FLAG_ENABLE;
        }
        Cmd::CommitCalib(_) => base.flags |= CMD_FLAG_COMMIT_CALIB,
        Cmd::Bench { phase_sel, amps } => {
            base.bench_phase = phase_sel;
            base.bench_amps_10ma = amps_to_10ma_i8(amps);
            base.flags |= CMD_FLAG_BENCH_INJECT;
        }
        Cmd::ClearFault => base.flags |= CMD_FLAG_CLEAR_FAULT,
    }
    base
}

fn amps_to_10ma_i8(amps: f32) -> i8 {
    let scaled = amps / LSB_BENCH_AMPS;
    if !scaled.is_finite() {
        return 0;
    }
    round_half_away_from_zero(scaled) as i8
}

fn round_sat_i16(x: f32) -> i16 {
    if x.is_nan() {
        return 0;
    }
    if !x.is_finite() {
        return if x.is_sign_negative() {
            i16::MIN
        } else {
            i16::MAX
        };
    }
    round_half_away_from_zero(x) as i16
}

fn round_sat_u16(x: f32) -> u16 {
    if x.is_nan() || x <= 0.0 {
        return 0;
    }
    if !x.is_finite() || x >= f32::from(u16::MAX) {
        return u16::MAX;
    }
    round_half_away_from_zero(x) as u16
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame() -> CmdFrame {
        CmdFrame {
            ver_mode: CmdFrame::new_ver_mode(Mode::Run.as_u8()),
            flags: 0,
            seq: 7,
            aux: 20,
            i_d_ref_ma: 0,
            i_q_ref_ma: 500,
        }
    }

    #[test]
    fn physical_scalings_round_and_saturate() {
        for (amps, ma) in [
            (0.4994, 499),
            (0.4996, 500),
            (-0.4996, -500),
            (f32::NAN, 0),
            (1e9, i16::MAX),
            (-1e9, i16::MIN),
        ] {
            assert_eq!(amps_to_ma(amps), ma);
        }
        assert_eq!(ma_to_amps(-500), -0.5);
        for (rad, code) in [
            (0.0, 0),
            (core::f32::consts::FRAC_PI_2, 16_384),
            (core::f32::consts::PI, 32_768),
            (-core::f32::consts::FRAC_PI_2, 49_152),
            (core::f32::consts::TAU, 0),
            (f32::NAN, 0),
        ] {
            assert_eq!(rad_to_theta_u16(rad), code);
        }
        for (value, code) in [
            (det_to_1e5(0.25), 25_000),
            (det_to_1e5(-1.0), 0),
            (det_to_1e5(f32::INFINITY), u16::MAX),
            (z_to_1e4(0.02), 200),
            (gain_to_q14(1.0), 16_384),
            (gain_to_q14(1.5), 24_576),
            (gain_to_q14(100.0), u16::MAX),
        ] {
            assert_eq!(value, code);
        }
    }

    #[test]
    fn duty_norm_and_clamped_modulation_round_trip() {
        let min = f32::from(hw::PWM_ARR) * (1.0 - hw::D_MAX);
        let max = f32::from(hw::PWM_ARR) * hw::D_MAX;
        for duty in [0, 850, 2_125, 3_400, hw::PWM_ARR] {
            let expected = f32::from(duty).clamp(min, max);
            let m = duty_to_modulation(duty);
            let back = modulation_to_duty_norm(m) * f32::from(hw::PWM_ARR);
            assert!((back - expected).abs() <= 0.5, "duty {duty}");
            assert!(m.get().raw().abs() <= crate::motor::protocol_types::MODULATION_MAX_RAW);
        }
        let [a, b, c] = duty_words_to_modulations([0, 3_400, hw::PWM_ARR]);
        let max_raw = crate::motor::protocol_types::MODULATION_MAX_RAW;
        assert_eq!(a.get().raw(), -max_raw);
        assert_eq!(c.get().raw(), max_raw);
        assert_eq!(b.get().raw(), max_raw);
    }

    #[test]
    fn frame_precedence_is_explicit() {
        let mut f = frame();
        f.flags = CMD_FLAG_CLEAR_FAULT | CMD_FLAG_BENCH_INJECT;
        assert_eq!(cmd_from_frame(&f, None), Ok(Cmd::ClearFault));
        f.flags = CMD_FLAG_COMMIT_CALIB;
        assert_eq!(
            cmd_from_frame(&f, None),
            Err(WireError::MissingCalibPayload)
        );
        let payload = CalibPayload {
            zero_ma: [1, 2, 3],
            gain_q14: [16_384, 16_000],
        };
        assert_eq!(
            cmd_from_frame(&f, Some(payload)),
            Ok(Cmd::CommitCalib(payload))
        );
        f.flags = CMD_FLAG_BENCH_INJECT;
        f.aux = 2;
        f.i_q_ref_ma = -12;
        assert_eq!(
            cmd_from_frame(&f, None),
            Ok(Cmd::Bench {
                phase_sel: 2,
                amps: -0.012
            })
        );
        f.flags = CMD_FLAG_ENABLE;
        f.aux = 0xFF;
        f.i_q_ref_ma = 500;
        assert_eq!(
            cmd_from_frame(&f, None),
            Ok(Cmd::SetTarget(DqTarget {
                d_amps: 0.0,
                q_amps: 0.5
            }))
        );
        f.flags = 0;
        f.i_q_ref_ma = 0;
        assert_eq!(cmd_from_frame(&f, None), Ok(Cmd::SetMode(Mode::Run)));
    }

    #[test]
    fn cmd_to_view_keeps_ttl_and_bench_fields() {
        let base = CmdView {
            t_us: 0x1122_3344,
            i_dq_amps: [9.0, 9.0],
            mode: Mode::Standby.as_u8(),
            seq: 0xA5,
            flags: CMD_FLAG_ENABLE,
            rsvd0: 0,
            ttl_ms: 20,
            bench_phase: 0xFF,
            bench_amps_10ma: 0,
        };
        let bench = cmd_to_view(
            Cmd::Bench {
                phase_sel: 1,
                amps: 0.25,
            },
            base,
        );
        assert_eq!(bench.ttl_ms, 20);
        assert_eq!(bench.seq, 0xA5);
        assert_eq!(bench.bench_phase, 1);
        assert_eq!(bench.bench_amps_10ma, 25);
        assert_eq!(bench.flags, CMD_FLAG_BENCH_INJECT);
        assert_eq!(bench.i_dq_amps, [0.0, 0.0]);
        let target = cmd_to_view(
            Cmd::SetTarget(DqTarget {
                d_amps: 0.1,
                q_amps: -0.2,
            }),
            base,
        );
        assert_eq!(target.flags, CMD_FLAG_ENABLE);
        assert_eq!(target.i_dq_amps, [0.1, -0.2]);
        assert_eq!(target.bench_phase, 0xFF);
        assert_eq!(target.bench_amps_10ma, 0);
    }

    struct PropRng(u64);

    impl PropRng {
        fn new(seed: u64) -> Self {
            Self(seed)
        }

        fn next_u64(&mut self) -> u64 {
            self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
            let mut z = self.0;
            z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
            z ^ (z >> 31)
        }

        fn range64(&mut self, lo: f64, hi: f64) -> f64 {
            let unit = ((self.next_u64() >> 11) as f64) * (1.0 / ((1_u64 << 53) as f64));
            lo + unit * (hi - lo)
        }
    }

    #[test]
    fn wire_ma_scaling_roundtrips_over_every_i16() {
        let mut prev = f32::NEG_INFINITY;
        let mut raw = i16::MIN;
        loop {
            let amps = ma_to_amps(raw);
            assert!(amps >= prev);
            prev = amps;
            assert_eq!(amps_to_ma(amps), raw);
            if raw == i16::MAX {
                break;
            }
            raw += 1;
        }
    }

    #[test]
    fn wire_scaling_properties_50k() {
        const PROPS: usize = 50_000;
        let mut rng = PropRng::new(0x0057_1CE0_0001);
        let tau32 = core::f32::consts::TAU;
        let tau64 = f64::from(tau32);
        let lsb_theta = f64::from(LSB_THETA_RAD);
        let lsb_amps = f64::from(LSB_AMPS);
        let q14_one = f64::from(GAIN_Q14_ONE);
        for (value, expected) in [
            (amps_to_ma(f32::NAN), 0),
            (amps_to_ma(f32::INFINITY), i16::MAX),
            (amps_to_ma(f32::NEG_INFINITY), i16::MIN),
            (amps_to_ma(40.0), i16::MAX),
            (amps_to_ma(-40.0), i16::MIN),
        ] {
            assert_eq!(value, expected);
        }
        for (value, expected) in [
            (gain_to_q14(-0.5), 0u16),
            (gain_to_q14(f32::NAN), 0),
            (gain_to_q14(f32::INFINITY), u16::MAX),
            (gain_to_q14(1.0), 16_384),
            (det_to_1e5(-1.0), 0),
            (det_to_1e5(f32::NAN), 0),
            (det_to_1e5(f32::INFINITY), u16::MAX),
            (z_to_1e4(-1e-9), 0),
            (z_to_1e4(f32::NAN), 0),
        ] {
            assert_eq!(value, expected);
        }
        assert_eq!(rad_to_theta_u16(f32::NAN), 0);
        assert_eq!(rad_to_theta_u16(f32::INFINITY), 0);

        for _ in 0..PROPS {
            let amps = rng.range64(-31.0, 31.0) as f32;
            let hi = rng.range64(-31.0, 31.0) as f32;
            let ma = amps_to_ma(amps);
            assert!((f64::from(ma) * lsb_amps - f64::from(amps)).abs() <= 1.5 * lsb_amps);
            let (lo_v, hi_v) = if amps <= hi { (amps, hi) } else { (hi, amps) };
            assert!(amps_to_ma(lo_v) <= amps_to_ma(hi_v));

            let rad = rng.range64(-20.0 * tau64, 20.0 * tau64) as f32;
            let code = rad_to_theta_u16(rad);
            let mut err = (f64::from(code) * lsb_theta - f64::from(rad)).abs() % tau64;
            if err > tau64 * 0.5 {
                err = tau64 - err;
            }
            assert!(err <= 2.0 * lsb_theta);
            let shifted = rad_to_theta_u16(rad + tau32);
            let mut jump = (i32::from(code) - i32::from(shifted)).abs();
            if jump > 32_768 {
                jump = 65_536 - jump;
            }
            assert!(jump <= 2);

            let gain = rng.range64(0.0, 3.9) as f32;
            let q_code = gain_to_q14(gain);
            assert!((f64::from(q_code) / q14_one - f64::from(gain)).abs() <= 2.0 / q14_one);

            let det = rng.range64(0.0, 0.6) as f32;
            let det_code = det_to_1e5(det);
            assert!((f64::from(det_code) / 1e5 - f64::from(det)).abs() <= 2.0 / 1e5);
            let z = rng.range64(0.0, 6.5) as f32;
            let z_code = z_to_1e4(z);
            assert!((f64::from(z_code) / 1e4 - f64::from(z)).abs() <= 2.0 / 1e4);
        }

        let arr = f32::from(hw::PWM_ARR);
        let min_duty = arr * (1.0 - hw::D_MAX);
        let max_duty = arr * hw::D_MAX;
        let mut prev_norm = f32::NEG_INFINITY;
        for duty in 0..=hw::PWM_ARR {
            let norm = modulation_to_duty_norm(duty_to_modulation(duty));
            assert!(norm.is_finite());
            assert!((1.0 - hw::D_MAX..=hw::D_MAX).contains(&norm));
            assert!(norm >= prev_norm - 1e-6);
            prev_norm = norm;
            let expected = f32::from(duty).clamp(min_duty, max_duty);
            assert!((norm * arr - expected).abs() <= 1.5);
        }
        for duty in [hw::PWM_ARR + 1, u16::MAX] {
            let norm = modulation_to_duty_norm(duty_to_modulation(duty));
            assert!((hw::D_MAX - 2e-4..=hw::D_MAX).contains(&norm));
        }
        let norms = duty_words_to_modulations([0, hw::PWM_ARR / 2, hw::PWM_ARR])
            .map(modulation_to_duty_norm);
        assert!(norms[0] <= norms[1] && norms[1] <= norms[2]);
    }
}
