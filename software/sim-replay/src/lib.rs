//! Host-only 非理想数字孪生与 12 B `RawTraceFrame` 逐位重放基座。
//!
//! 仅用于宿主机端到端验证（S-Plane + C-Plane + F-Plane），不进入固件链接产物。

#![forbid(unsafe_code)]
#![deny(clippy::unwrap_used)]
#![deny(clippy::expect_used)]
#![deny(clippy::indexing_slicing)]
#![deny(rustdoc::broken_intra_doc_links)]
