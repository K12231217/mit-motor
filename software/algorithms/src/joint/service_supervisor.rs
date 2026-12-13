use contracts::joint::config_budget as budget;
use contracts::joint::protocol_events::Cmd;
use contracts::joint::protocol_faults::{FaultCode, StatusWord, SAMPLE_VALID_BIT, WINDOW_OK_BIT};
use contracts::joint::protocol_icd::{
    effective_ttl_ms, CmdFrame, FbDiagFrame, FbFrame, CLASSIC_CAN_MAX_BYTES, LSB_VEL_RAD_S,
};
use contracts::joint::protocol_wire::{amps_to_ma, cmd_from_frame, rad_to_theta_u16};
use contracts::motor::protocol_types::Mode;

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

/// CAN 帧解码失败：DLC 必须恰为 8 B，其余字段沿用 ICD v2 校验。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CanDecodeError {
    /// DLC 不是 8。
    WrongLength,
    /// ICD 版本、保留位、模式或台架字段非法。
    Rejected,
    /// 提交标定缺少载荷。
    MissingCalibPayload,
}

/// 已解码命令 + 接收时间/会话代；`ttl_ms` 由 `aux` 按 ICD 换算。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CanCommand {
    pub cmd: Cmd,
    pub seq: u8,
    pub flags: u8,
    pub aux: u8,
    pub ttl_ms: u16,
    pub rx_us: u32,
    pub session_gen: u32,
}

/// 纯解码入口：DLC 恰好 8 B → `CmdFrame` → 优先级路由（Clear > Commit > Bench > Mode/Target）。
pub fn decode_command(
    raw: &[u8; CLASSIC_CAN_MAX_BYTES],
    len: u8,
    rx_us: u32,
    session_gen: u32,
) -> Result<CanCommand, CanDecodeError> {
    if len != CLASSIC_CAN_MAX_BYTES as u8 {
        return Err(CanDecodeError::WrongLength);
    }
    let frame = CmdFrame::decode(raw).map_err(|_| CanDecodeError::Rejected)?;
    let cmd = cmd_from_frame(&frame, None).map_err(|_| CanDecodeError::MissingCalibPayload)?;
    Ok(CanCommand {
        cmd,
        seq: frame.seq,
        flags: frame.flags,
        aux: frame.aux,
        ttl_ms: effective_ttl_ms(frame.aux),
        rx_us,
        session_gen,
    })
}

/// 反馈帧打包输入；角速度与母线电压由调用方给实测值，不做零填充。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FeedbackSnapshot {
    pub theta_e_rad: f32,
    pub omega_e_rad_s: f32,
    pub i_q_amps: f32,
    pub mode: Mode,
    pub fault: FaultCode,
    pub sample_valid: bool,
    pub window_ok: bool,
    pub vbus_v: f32,
    pub isr_cycles: u16,
}

/// 打包 `FB` 与 `FB_DIAG` 两帧（各 8 B）。
pub fn pack_feedback(
    snapshot: &FeedbackSnapshot,
) -> ([u8; CLASSIC_CAN_MAX_BYTES], [u8; CLASSIC_CAN_MAX_BYTES]) {
    let word = StatusWord::ZERO
        .with_mode(snapshot.mode)
        .with_fault(snapshot.fault)
        .with_flag(SAMPLE_VALID_BIT, snapshot.sample_valid)
        .with_flag(WINDOW_OK_BIT, snapshot.window_ok);
    let fb = FbFrame {
        theta_e: rad_to_theta_u16(snapshot.theta_e_rad),
        vel_crad_s: (snapshot.omega_e_rad_s / LSB_VEL_RAD_S) as i16,
        i_q_ma: amps_to_ma(snapshot.i_q_amps),
        state_lo: word.raw() as u8,
        fault_code: snapshot.fault.as_u8(),
    };
    let diag = FbDiagFrame {
        state: word.raw(),
        vbus_10mv: (snapshot.vbus_v * 100.0) as u16,
        isr_cycles: snapshot.isr_cycles,
    };
    (fb.encode(), diag.encode())
}

#[cfg(test)]
mod tests;
