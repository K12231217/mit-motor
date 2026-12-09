//! 电机状态机类型：只放数据，迁移规则在 `algorithms::joint::service_fsm`。

use crate::joint::protocol_events::Cmd;
use crate::joint::protocol_faults::FaultCode;
use crate::motor::protocol_types::CalibStep;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MotorState {
    BootCheck,
    Idle,
    Calibrating(CalibStep),
    ClosedLoop,
    Bench,
    Fault(FaultCode),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LoopAction {
    Coast,
    OpenLoop,
    Current,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SysEvent {
    SelfTestPassed,
    SelfTestFailed(FaultCode),
    HwFault(FaultCode),
    CalibStepCompleted,
    ClearFault { fault_free_us: u32 },
    Cmd(Cmd),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Reject {
    BeforeSelfTest = 0,
    AlreadyBooted = 1,
    NotCalibrated = 2,
    MotorBusy = 3,
    FaultLatched = 4,
    FaultStillActive = 5,
    CalibNotFrozen = 6,
    CalibAlreadyFrozen = 7,
    NotRunning = 8,
    UnroutedClearFault = 9,
    UnsupportedMode = 10,
    InvalidTransition = 11,
}

impl Reject {
    pub const fn as_u8(self) -> u8 {
        self as u8
    }
}

const _: () = assert!(core::mem::size_of::<MotorState>() <= 4);
const _: () = assert!(core::mem::size_of::<LoopAction>() == 1);
const _: () = assert!(core::mem::size_of::<Reject>() == 1);
