//! 板级支持层：外设所有权与寄存器配置的唯一入口。
//!
//! `init` 构造确定已初始化的具体类型，move 给任务；热路径不查 `Option`、不加锁
//! （AGENTS §1.1 MECH-01/03）。本 crate 是 `unsafe` 白名单；其余 crate 保持
//! `forbid(unsafe_code)`。
//!
//! `service_clock`、`bus_pwm`、`bus_adc`、`bus_can`、`bus_encoder`、`service_calib`、
//! `service_dwt`、`service_timebase`、`service_trace` 已实现；由
//! `software/firmware/src/bin/main.rs` 按序装配。

#![no_std]
#![deny(clippy::unwrap_used, clippy::expect_used)]
#![deny(rustdoc::broken_intra_doc_links)]

pub mod motor;

pub use motor::bus_adc::Sample;
