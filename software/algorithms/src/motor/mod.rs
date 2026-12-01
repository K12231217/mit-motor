//! 电机侧慢速服务/配置，以及来自 [`foc_fast_core`] 的纯快环算子重导出。

pub use foc_fast_core::motor::{
    chain_current, chain_fast, chain_foc, chain_pid, chain_sense, chain_svpwm, service_math,
};

pub mod config_motor;
pub mod config_policy;
pub mod service_encoder;
pub mod service_gate;
