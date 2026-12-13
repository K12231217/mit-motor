use super::frame::{angle_rad, parse, Frame, FrameError, COUNTS_PER_REV};
use crate::motor::config_policy as policy;
use contracts::motor::config_hw as hw;

const HALF_TURN: i32 = COUNTS_PER_REV as i32 / 2;

const TURN_MASK: i32 = COUNTS_PER_REV as i32 - 1;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    Crc,
    MagLock,
    ZeroFrame,
    Jump,
    MagStuck,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Health {
    Ok,
    MagWarn { code: u8 },
    Rejected(Fault),
    Latched(Fault),
}

impl Health {
    pub const fn is_hard_failure(self) -> bool {
        matches!(self, Self::Rejected(_) | Self::Latched(_))
    }
    pub const fn is_latched(self) -> bool {
        matches!(self, Self::Latched(_))
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AngleOutcome {
    pub theta_rad: f32,
    pub health: Health,
}

pub fn jump_limit_lsb(omega_max_rpm: f32, period_us: u32) -> u16 {
    let counts_per_second = omega_max_rpm / 60.0 * f32::from(hw::ENC_COUNTS_PER_REV);
    let counts_per_period = counts_per_second * (period_us as f32) * 1e-6;
    if !counts_per_period.is_finite() {
        return u16::MAX;
    }
    let whole = counts_per_period as u32;
    let ceiled = if counts_per_period > whole as f32 {
        whole.saturating_add(1)
    } else {
        whole
    };
    let total = ceiled.saturating_add(u32::from(policy::ENC_JUMP_MARGIN_LSB));
    total.min(u32::from(u16::MAX)) as u16
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EncoderParams {
    pub jump_limit_lsb: u16,
    pub zero_frame_limit: u8,
    pub mag_warn_limit: u8,
    pub latch_frames: u8,
    pub max_miss: u8,
}

impl EncoderParams {
    pub fn new(omega_max_rpm: f32, period_us: u32) -> Self {
        Self {
            jump_limit_lsb: jump_limit_lsb(omega_max_rpm, period_us),
            zero_frame_limit: policy::ENC_ZERO_FRAME_LIMIT,
            mag_warn_limit: policy::ENC_MAG_WARN_LIMIT,
            latch_frames: policy::ENC_FAIL_LATCH_FRAMES,
            max_miss: policy::ENC_MAX_MISS,
        }
    }
}

impl Default for EncoderParams {
    fn default() -> Self {
        Self::new(policy::ENC_MECH_RPM_MAX, policy::ENC_CTRL_PERIOD_US)
    }
}

#[derive(Clone, Debug)]
pub struct EncoderMonitor {
    params: EncoderParams,
    last_angle_raw: Option<u16>,
    zero_run: u8,
    zero_run_after_nonzero: bool,
    mag_warn_run: u8,
    fail_run: u8,
    missed: u8,
    latched: Option<Fault>,
}

impl EncoderMonitor {
    pub fn new(params: EncoderParams) -> Self {
        Self {
            params,
            last_angle_raw: None,
            zero_run: 0,
            zero_run_after_nonzero: false,
            mag_warn_run: 0,
            fail_run: 0,
            missed: 0,
            latched: None,
        }
    }
    pub fn update(&mut self, raw: [u8; 3]) -> AngleOutcome {
        if let Some(reason) = self.latched {
            return AngleOutcome {
                theta_rad: self.hold_theta_rad(),
                health: Health::Latched(reason),
            };
        }
        let is_zero_frame = raw == [0, 0, 0];
        if is_zero_frame {
            if self.zero_run == 0 {
                self.zero_run_after_nonzero = self.last_angle_raw.is_some_and(|a| a != 0);
            }
            self.zero_run = self.zero_run.saturating_add(1);
        } else {
            self.zero_run = 0;
        }
        let frame = match parse(raw) {
            Ok(frame) => frame,
            Err(FrameError::Crc) => return self.miss(Fault::Crc),
        };
        if frame.is_locked() {
            return self.reject(Fault::MagLock);
        }
        let code = frame.field_code();
        if code == 0 {
            self.mag_warn_run = 0;
        }
        if is_zero_frame
            && self.zero_run_after_nonzero
            && self.zero_run >= self.params.zero_frame_limit
        {
            return self.reject(Fault::ZeroFrame);
        }
        if let Some(last) = self.last_angle_raw {
            let periods = u16::from(self.missed).saturating_add(1);
            let allow = self.params.jump_limit_lsb.saturating_mul(periods);
            if wrap_delta(frame.angle_raw, last).unsigned_abs() > u32::from(allow) {
                return self.reject(Fault::Jump);
            }
        }
        if code != 0 {
            self.mag_warn_run = self.mag_warn_run.saturating_add(1);
            if self.mag_warn_run >= self.params.mag_warn_limit {
                return self.reject(Fault::MagStuck);
            }
            self.accept(frame);
            return AngleOutcome {
                theta_rad: angle_rad(frame.angle_raw),
                health: Health::MagWarn { code },
            };
        }
        self.accept(frame);
        AngleOutcome {
            theta_rad: angle_rad(frame.angle_raw),
            health: Health::Ok,
        }
    }
    pub fn transport_miss(&mut self) -> AngleOutcome {
        if let Some(reason) = self.latched {
            return AngleOutcome {
                theta_rad: self.hold_theta_rad(),
                health: Health::Latched(reason),
            };
        }
        self.miss(Fault::Crc)
    }
    pub fn is_latched(&self) -> bool {
        self.latched.is_some()
    }
    pub const fn latched_fault(&self) -> Option<Fault> {
        self.latched
    }
    pub const fn missed_frames(&self) -> u8 {
        self.missed
    }
    pub fn reset(&mut self) {
        self.last_angle_raw = None;
        self.zero_run = 0;
        self.zero_run_after_nonzero = false;
        self.mag_warn_run = 0;
        self.fail_run = 0;
        self.missed = 0;
        self.latched = None;
    }
    fn accept(&mut self, frame: Frame) {
        self.last_angle_raw = Some(frame.angle_raw);
        self.fail_run = 0;
        self.missed = 0;
    }
    fn miss(&mut self, fault: Fault) -> AngleOutcome {
        self.missed = self.missed.saturating_add(1);
        if self.missed > self.params.max_miss {
            return self.latch(fault);
        }
        AngleOutcome {
            theta_rad: self.hold_theta_rad(),
            health: Health::Rejected(fault),
        }
    }
    fn reject(&mut self, fault: Fault) -> AngleOutcome {
        self.missed = self.missed.saturating_add(1);
        self.fail_run = self.fail_run.saturating_add(1);
        if self.fail_run >= self.params.latch_frames || self.missed > self.params.max_miss {
            return self.latch(fault);
        }
        AngleOutcome {
            theta_rad: self.hold_theta_rad(),
            health: Health::Rejected(fault),
        }
    }
    fn latch(&mut self, fault: Fault) -> AngleOutcome {
        self.latched = Some(fault);
        AngleOutcome {
            theta_rad: self.hold_theta_rad(),
            health: Health::Latched(fault),
        }
    }
    fn hold_theta_rad(&self) -> f32 {
        match self.last_angle_raw {
            Some(angle_raw) => angle_rad(angle_raw),
            None => 0.0,
        }
    }
}

fn wrap_delta(new: u16, old: u16) -> i32 {
    let diff = i32::from(new) - i32::from(old);
    ((diff + HALF_TURN) & TURN_MASK) - HALF_TURN
}

const _: () = assert!(HALF_TURN * 2 == COUNTS_PER_REV as i32);
