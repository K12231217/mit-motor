//! 算法层：运行时算数、有状态、可脱离硬件单测的模块；接口事实只在 `contracts` 定义。

#![cfg_attr(not(test), no_std)]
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

pub use crate::joint::service_fsm::{clear_fault_eligible, clear_fault_gate, step, FsmRuntime};
pub use crate::joint::service_supervisor::{
    decode_command, pack_feedback, CanCommand, CanDecodeError, FeedbackSnapshot,
};
pub use crate::motor::chain_current::{CurrentLoop, MotorParams};
pub use crate::motor::chain_foc::{AlphaBeta, AlphaBetaVolts, Dq, SinCos};
pub use crate::motor::chain_pid::{Pi, PiOutput};
pub use crate::motor::chain_sense::SenseParams;
pub use crate::motor::chain_svpwm::{normalize_volts_with_inv, Sector};
pub use crate::motor::config_motor::WK4310H;
pub use crate::motor::service_encoder::{
    angle_rad, jump_limit_lsb, parse, AngleOutcome, EncoderMonitor, EncoderParams, Fault, Frame,
    FrameError, Health,
};
pub use crate::motor::service_gate::{
    GainGate, GateParams, GateReport, TlsGainGate, TlsGateStatus, TlsSampleInput,
};
pub use contracts::Trust;
