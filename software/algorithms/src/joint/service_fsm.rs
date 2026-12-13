use contracts::joint::protocol_faults::FaultCode;
use contracts::joint::protocol_fsm::{LoopAction, MotorState, Reject, SysEvent};
use contracts::{CalibStep, Cmd, Mode};

use crate::motor::config_policy as policy;

#[cfg(test)]
mod tests;

pub const fn step(
    cur: MotorState,
    evt: SysEvent,
    record_valid: bool,
) -> Result<(MotorState, LoopAction), Reject> {
    use MotorState as S;
    match (cur, evt) {
        (S::Fault(first), SysEvent::HwFault(_)) => Ok((S::Fault(first), LoopAction::Coast)),
        (_, SysEvent::HwFault(code)) => Ok((S::Fault(code), LoopAction::Coast)),
        (S::BootCheck, SysEvent::SelfTestPassed) => Ok((S::Idle, LoopAction::Coast)),
        (S::BootCheck, SysEvent::SelfTestFailed(code)) => Ok((S::Fault(code), LoopAction::Coast)),
        (S::BootCheck, _) => Err(Reject::BeforeSelfTest),
        (_, SysEvent::SelfTestPassed | SysEvent::SelfTestFailed(_)) => Err(Reject::AlreadyBooted),
        (S::Idle, SysEvent::Cmd(cmd)) => idle_cmd(cmd, record_valid),
        (S::Idle, SysEvent::CalibStepCompleted | SysEvent::ClearFault { .. }) => {
            Err(Reject::InvalidTransition)
        }
        (S::Calibrating(now), SysEvent::Cmd(cmd)) => calibrating_cmd(now, cmd),
        (S::Calibrating(now), SysEvent::CalibStepCompleted) => match now.next() {
            Some(next) => Ok((S::Calibrating(next), calib_step_action(next))),
            None => Err(Reject::CalibAlreadyFrozen),
        },
        (S::Calibrating(_), SysEvent::ClearFault { .. }) => Err(Reject::InvalidTransition),
        (S::ClosedLoop, SysEvent::Cmd(cmd)) => closed_loop_cmd(cmd, record_valid),
        (S::ClosedLoop, SysEvent::CalibStepCompleted | SysEvent::ClearFault { .. }) => {
            Err(Reject::InvalidTransition)
        }
        (S::Bench, SysEvent::Cmd(cmd)) => bench_cmd(cmd, record_valid),
        (S::Bench, SysEvent::CalibStepCompleted | SysEvent::ClearFault { .. }) => {
            Err(Reject::InvalidTransition)
        }
        (S::Fault(_), SysEvent::Cmd(Cmd::ClearFault)) => Err(Reject::UnroutedClearFault),
        (S::Fault(_), SysEvent::Cmd(_)) => Err(Reject::FaultLatched),
        (S::Fault(_), SysEvent::ClearFault { fault_free_us }) => {
            if fault_free_us >= policy::FAULT_CLEAR_HOLD_US {
                Ok((S::Idle, LoopAction::Coast))
            } else {
                Err(Reject::FaultStillActive)
            }
        }
        (S::Fault(_), SysEvent::CalibStepCompleted) => Err(Reject::InvalidTransition),
    }
}

const fn calib_step_action(step: CalibStep) -> LoopAction {
    match step {
        CalibStep::C0Zero | CalibStep::C6Freeze => LoopAction::Coast,
        CalibStep::C1Polarity
        | CalibStep::C2Direction
        | CalibStep::C3GainAccum
        | CalibStep::C4Bias
        | CalibStep::C5Consistency => LoopAction::OpenLoop,
    }
}

const fn closed_loop_entry(record_valid: bool) -> Result<(MotorState, LoopAction), Reject> {
    if record_valid {
        Ok((MotorState::ClosedLoop, LoopAction::Current))
    } else {
        Err(Reject::NotCalibrated)
    }
}

const fn idle_cmd(cmd: Cmd, record_valid: bool) -> Result<(MotorState, LoopAction), Reject> {
    use MotorState as S;
    match cmd {
        Cmd::SetMode(Mode::Standby) => Ok((S::Idle, LoopAction::Coast)),
        Cmd::SetMode(Mode::Calibrate) => Ok((
            S::Calibrating(CalibStep::C0Zero),
            calib_step_action(CalibStep::C0Zero),
        )),
        Cmd::SetMode(Mode::Run) => closed_loop_entry(record_valid),
        Cmd::SetMode(Mode::Bench) => Ok((S::Bench, LoopAction::OpenLoop)),
        Cmd::SetMode(Mode::SelfTest | Mode::Fault) => Err(Reject::UnsupportedMode),
        Cmd::SetTarget(_) => Err(Reject::NotRunning),
        Cmd::Bench { .. } => Err(Reject::NotRunning),
        Cmd::CommitCalib(_) => Err(Reject::InvalidTransition),
        Cmd::ClearFault => Err(Reject::UnroutedClearFault),
    }
}

const fn calibrating_cmd(now: CalibStep, cmd: Cmd) -> Result<(MotorState, LoopAction), Reject> {
    use MotorState as S;
    match cmd {
        Cmd::SetMode(Mode::Standby) => Ok((S::Idle, LoopAction::Coast)),
        Cmd::SetMode(Mode::Calibrate) => Ok((S::Calibrating(now), calib_step_action(now))),
        Cmd::SetMode(Mode::Run | Mode::Bench) => Err(Reject::MotorBusy),
        Cmd::SetMode(Mode::SelfTest | Mode::Fault) => Err(Reject::UnsupportedMode),
        Cmd::CommitCalib(_) => match now {
            CalibStep::C6Freeze => Ok((S::Idle, LoopAction::Coast)),
            _ => Err(Reject::CalibNotFrozen),
        },
        Cmd::SetTarget(_) | Cmd::Bench { .. } => Err(Reject::NotRunning),
        Cmd::ClearFault => Err(Reject::UnroutedClearFault),
    }
}

const fn closed_loop_cmd(cmd: Cmd, record_valid: bool) -> Result<(MotorState, LoopAction), Reject> {
    use MotorState as S;
    match cmd {
        Cmd::SetMode(Mode::Standby) => Ok((S::Idle, LoopAction::Coast)),
        Cmd::SetMode(Mode::Run) => closed_loop_entry(record_valid),
        Cmd::SetMode(Mode::Calibrate | Mode::Bench) => Err(Reject::MotorBusy),
        Cmd::SetMode(Mode::SelfTest | Mode::Fault) => Err(Reject::UnsupportedMode),
        Cmd::SetTarget(_) => Ok((S::ClosedLoop, LoopAction::Current)),
        Cmd::Bench { .. } => Err(Reject::MotorBusy),
        Cmd::CommitCalib(_) => Err(Reject::MotorBusy),
        Cmd::ClearFault => Err(Reject::UnroutedClearFault),
    }
}

const fn bench_cmd(cmd: Cmd, record_valid: bool) -> Result<(MotorState, LoopAction), Reject> {
    use MotorState as S;
    match cmd {
        Cmd::SetMode(Mode::Standby) => Ok((S::Idle, LoopAction::Coast)),
        Cmd::SetMode(Mode::Run) => closed_loop_entry(record_valid),
        Cmd::SetMode(Mode::Bench) => Ok((S::Bench, LoopAction::OpenLoop)),
        Cmd::SetMode(Mode::Calibrate) => Err(Reject::MotorBusy),
        Cmd::SetMode(Mode::SelfTest | Mode::Fault) => Err(Reject::UnsupportedMode),
        Cmd::Bench { .. } => Ok((S::Bench, LoopAction::OpenLoop)),
        Cmd::SetTarget(_) => Err(Reject::NotRunning),
        Cmd::CommitCalib(_) => Err(Reject::MotorBusy),
        Cmd::ClearFault => Err(Reject::UnroutedClearFault),
    }
}

/// `ClearFault` 白名单：只有可恢复故障允许由显式指令清除；`Comp6Break`（映射为
/// `OverVoltage`）、`HardFault` 与 `CalInvalid` 等硬故障必须断电复核。
pub const fn clear_fault_eligible(code: FaultCode) -> bool {
    matches!(
        code,
        FaultCode::CommTimeout
            | FaultCode::AdcTimeout
            | FaultCode::UnderVoltage
            | FaultCode::NfaultPin
    )
}

/// 显式清故障的完整门：可恢复故障、持续无故障窗口、独立原始检查与桥已关断。
pub const fn clear_fault_gate(
    code: FaultCode,
    fault_free_us: u32,
    raw_ok: bool,
    bridge_off: bool,
) -> bool {
    clear_fault_eligible(code)
        && bridge_off
        && raw_ok
        && fault_free_us >= policy::FAULT_CLEAR_HOLD_US
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FsmRuntime {
    state: MotorState,
    record_valid: bool,
}

impl FsmRuntime {
    pub const fn new(record_valid: bool) -> Self {
        Self {
            state: MotorState::BootCheck,
            record_valid,
        }
    }
    pub const fn state(self) -> MotorState {
        self.state
    }
    pub fn apply(&mut self, evt: SysEvent) -> Result<LoopAction, Reject> {
        match step(self.state, evt, self.record_valid) {
            Ok((next, action)) => {
                self.state = next;
                Ok(action)
            }
            Err(reject) => Err(reject),
        }
    }
    pub const fn mode(self) -> Mode {
        match self.state {
            MotorState::BootCheck => Mode::SelfTest,
            MotorState::Idle => Mode::Standby,
            MotorState::Calibrating(_) => Mode::Calibrate,
            MotorState::ClosedLoop => Mode::Run,
            MotorState::Bench => Mode::Bench,
            MotorState::Fault(_) => Mode::Fault,
        }
    }
    pub fn set_record_valid(&mut self, valid: bool) {
        self.record_valid = valid;
    }
    pub const fn fault_code(self) -> Option<FaultCode> {
        match self.state {
            MotorState::Fault(code) => Some(code),
            _ => None,
        }
    }
}
