//! 队列事件与下行命令枚举（PRE-04）。

use crate::joint::protocol_faults::FaultCode;
use crate::motor::protocol_types::{DqTarget, Mode};

pub use crate::joint::config_budget::{CMD_Q, EVT_Q, LOG_Q, TRC_Q};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct CalibPayload {
    pub zero_ma: [i16; 3],
    pub gain_q14: [u16; 2],
}

#[derive(Clone, Copy, Debug, PartialEq)]
#[repr(u8)]
pub enum Cmd {
    SetMode(Mode),
    SetTarget(DqTarget),
    CommitCalib(CalibPayload),
    Bench { phase_sel: u8, amps: f32 },
    ClearFault,
}

#[derive(Clone, Copy, Debug, PartialEq)]
#[repr(u8)]
pub enum Event {
    Can(Cmd),
    TelemetryDue,
    CalibTick,
    Fault(FaultCode),
    SampleBatch(u16),
}

const _: () = assert!(core::mem::size_of::<CalibPayload>() == 10);
const _: () = assert!(core::mem::offset_of!(CalibPayload, zero_ma) == 0);
const _: () = assert!(core::mem::offset_of!(CalibPayload, gain_q14) == 6);
const _: () = assert!(core::mem::size_of::<Cmd>() <= 24);
const _: () = assert!(core::mem::size_of::<Event>() <= 32);
const _: () = assert!(CMD_Q.is_power_of_two());
const _: () = assert!(EVT_Q.is_power_of_two());
