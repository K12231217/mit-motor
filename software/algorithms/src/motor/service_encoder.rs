mod frame;
mod monitor;
#[cfg(test)]
mod tests;

pub use self::frame::{angle_rad, parse, Frame, FrameError};
pub use self::monitor::{
    jump_limit_lsb, AngleOutcome, EncoderMonitor, EncoderParams, Fault, Health,
};
