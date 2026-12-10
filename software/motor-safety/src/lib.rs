//! S-Plane 安全内核：标定发布令牌、PWM 门令牌、锁存状态机与双缓冲标定库。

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

pub mod motor;

pub use crate::motor::service_safety::{
    CalibrationBank, PromotionPermit, PwmGateToken, RawSafetyInput, SafetyConfig, SafetyInterlock,
    SafetySupervisor,
};

#[cfg(test)]
extern crate std;
