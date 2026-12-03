//! S-Plane 安全内核：标定发布令牌、PWM 门令牌、锁存状态机与双缓冲标定库。
//!
//! 本 crate 只依赖 [`contracts`]，与 `foc-fast-core`、`algorithms` 完全平级且互不依赖：
//! 三者构成以 `contracts` 为中心的星形拓扑，任何跨边依赖都由 `cargo xtask arch` (I1) 拦截。
//!
//! - [`PromotionPermit`]：字段私有的发布许可，只有 [`SafetySupervisor`] 能签发；
//!   `CalibrationBank::publish` 是唯一的公开写入口，C-Plane 无法伪造升级批准。
//! - [`PwmGateToken`]：字段私有的占空比许可，由 [`SafetySupervisor::validate_duty`]
//!   在 `Armed` 状态返回，Wave 2 的 `bsp`/`firmware` 写 CCR 前必须持有它。
//! - [`CalibrationBank`]：双缓冲 `[AtomicU32; 8] × 2` + `AtomicU8`，由
//!   `#![forbid(unsafe_code)]` 保证零裸操作、零 `UnsafeCell`，Cortex-M4F 上无锁。
//! - [`SafetySupervisor`]：`Armed → Tripped → Latched` 的显式锁存状态机。原始判据
//!   （ADC 超时、丢拍、采样窗口、贴轨、原始过流、KCL 残差）只读原始码、标称标度与
//!   上电零位；标定发布另需物理包络与 `Σ gain = 3` 校验。
//!
//! `no_std` 对 host 单测同样成立：测试模块通过 `extern crate std` 使用测试框架。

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
