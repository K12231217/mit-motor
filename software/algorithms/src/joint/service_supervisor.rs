use contracts::joint::config_budget as budget;
use contracts::joint::protocol_faults::FaultCode;

use crate::motor::config_policy as policy;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum TaskId {
    Current = 0,
    Can = 1,
}

impl TaskId {
    pub const ALL: [Self; 2] = [Self::Current, Self::Can];
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SupervisorFault {
    CommTimeout,
    TaskStalled(TaskId),
}

impl SupervisorFault {
    pub const fn fault_code(self) -> FaultCode {
        match self {
            Self::CommTimeout | Self::TaskStalled(TaskId::Can) => FaultCode::CommTimeout,
            Self::TaskStalled(TaskId::Current) => FaultCode::AdcTimeout,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SupervisorEvent {
    Healthy,
    CommTimeout,
    TaskStalled(TaskId),
    Latched(SupervisorFault),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Supervisor {
    last_current_us: u32,
    last_can_us: u32,
    last_cmd_us: u32,
    latched: Option<SupervisorFault>,
}

impl Supervisor {
    pub const fn new(now_us: u32) -> Self {
        Self {
            last_current_us: now_us,
            last_can_us: now_us,
            last_cmd_us: now_us,
            latched: None,
        }
    }
    pub fn beat(&mut self, task: TaskId, now_us: u32) {
        match task {
            TaskId::Current => self.last_current_us = now_us,
            TaskId::Can => self.last_can_us = now_us,
        }
    }
    const fn last_beat_us(&self, task: TaskId) -> u32 {
        match task {
            TaskId::Current => self.last_current_us,
            TaskId::Can => self.last_can_us,
        }
    }
    pub fn can_frame(&mut self, now_us: u32) {
        self.last_cmd_us = now_us;
    }
    pub fn poll(&mut self, now_us: u32, require_comm: bool) -> SupervisorEvent {
        if let Some(fault) = self.latched {
            return SupervisorEvent::Latched(fault);
        }
        for task in TaskId::ALL {
            if now_us.wrapping_sub(self.last_beat_us(task)) > policy::SUPERVISOR_TASK_STALL_US {
                return self.latch(SupervisorFault::TaskStalled(task));
            }
        }
        let comm_timeout_us = u32::from(budget::CAN_TIMEOUT_MS) * 1_000;
        if require_comm && now_us.wrapping_sub(self.last_cmd_us) > comm_timeout_us {
            return self.latch(SupervisorFault::CommTimeout);
        }
        SupervisorEvent::Healthy
    }
    pub fn clear(&mut self, now_us: u32) {
        self.last_current_us = now_us;
        self.last_can_us = now_us;
        self.last_cmd_us = now_us;
        self.latched = None;
    }
    pub const fn is_latched(&self) -> bool {
        self.latched.is_some()
    }
    pub const fn latched_fault(&self) -> Option<SupervisorFault> {
        self.latched
    }
    fn latch(&mut self, fault: SupervisorFault) -> SupervisorEvent {
        self.latched = Some(fault);
        match fault {
            SupervisorFault::CommTimeout => SupervisorEvent::CommTimeout,
            SupervisorFault::TaskStalled(task) => SupervisorEvent::TaskStalled(task),
        }
    }
}

#[cfg(test)]
mod tests;
