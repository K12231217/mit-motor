//! 20 kHz 快环纯计算内核：只依赖 `contracts`，无外设、无堆、无日志。

#![cfg_attr(not(test), no_std)]
// `#[link_section]` 在 Rust 1.93 归入 `unsafe_code` lint；纯计算约束由 `xtask arch` I2 保证。
#![deny(clippy::unwrap_used)]
#![deny(clippy::expect_used)]
#![deny(clippy::indexing_slicing)]
#![deny(rustdoc::broken_intra_doc_links)]
#![warn(
    clippy::doc_markdown,
    clippy::too_long_first_doc_paragraph,
    clippy::doc_lazy_continuation
)]

pub mod motor;

pub use crate::motor::chain_current::{CurrentLoop, MotorParams};
pub use crate::motor::chain_fast::{AngleLeadConfig, FastInput, FastLoop, FastOutput};
pub use crate::motor::chain_foc::{AlphaBeta, AlphaBetaVolts, Dq, SinCos};
pub use crate::motor::chain_mit::{mit_impedance, MitCommand, MitFeedback, MitLimits, MitOutput};
pub use crate::motor::chain_pid::{Pi, PiOutput};
pub use crate::motor::chain_sampling::{
    classify_windows, reconstruct_ctl, SampleClass, SampledCurrent, WindowMask,
};
pub use crate::motor::chain_sense::SenseParams;
pub use crate::motor::chain_svpwm::{
    apply_deadtime_comp, normalize_volts_with_inv, DeadtimeCompConfig, DeadtimeCompState, Sector,
};
