//! 20 kHz 快环纯计算内核：物理能力隔离，只依赖 [`contracts`]。
//!
//! 本 crate 在 `Cargo.toml` 依赖图上物理断绝对外设 HAL（`bsp`/`embassy-*`）、
//! 运行时（`rtic`）、日志（`defmt`）、堆分配（`alloc`）以及慢速标定/状态机
//! （`algorithms::service_gate`/`service_fsm`）的访问。
//!
//! 入口状态转移 [`FastLoop::step`] 仅接受纯采样值与电角度，仅输出夹紧后的
//! [`contracts::ClampedModulation`]：非法外设或校准调用在编译期不可达。

#![cfg_attr(not(test), no_std)]
// 不使用 `forbid(unsafe_code)`：Rust 1.93 把函数上的 `link_section` 归入
// `unsafe_code` lint，而 20 kHz 热路径需要 `#[link_section = ".ccmram.text"]`。
// 纯计算约束仍由 `cargo xtask arch` I2（扫描本 crate 的危险令牌）机械保证。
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
