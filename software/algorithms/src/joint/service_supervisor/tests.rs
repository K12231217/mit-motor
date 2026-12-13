use super::{Supervisor, SupervisorEvent, SupervisorFault, TaskId};
use contracts::joint::config_budget as budget;
use contracts::joint::protocol_faults::FaultCode;

fn beat_all(supervisor: &mut Supervisor, now_us: u32) {
    supervisor.beat(TaskId::Current, now_us);
    supervisor.beat(TaskId::Can, now_us);
}

fn armed_at(now_us: u32) -> Supervisor {
    let mut supervisor = Supervisor::new(now_us);
    beat_all(&mut supervisor, now_us);
    supervisor.can_frame(now_us);
    supervisor
}

#[test]
fn healthy_inside_all_windows() {
    let mut supervisor = armed_at(0);
    beat_all(&mut supervisor, 19_999);
    assert_eq!(supervisor.poll(19_999, true), SupervisorEvent::Healthy);
}

#[test]
fn comm_timeout_is_strict_at_the_boundary_and_latches() {
    let mut supervisor = armed_at(0);
    let limit_us = u32::from(budget::CAN_TIMEOUT_MS) * 1_000;
    beat_all(&mut supervisor, limit_us);
    assert_eq!(supervisor.poll(limit_us, true), SupervisorEvent::Healthy);
    beat_all(&mut supervisor, limit_us + 1);
    assert_eq!(
        supervisor.poll(limit_us + 1, true),
        SupervisorEvent::CommTimeout
    );
    beat_all(&mut supervisor, limit_us + 2);
    assert_eq!(
        supervisor.poll(limit_us + 2, true),
        SupervisorEvent::Latched(SupervisorFault::CommTimeout)
    );
    supervisor.can_frame(limit_us + 3);
    beat_all(&mut supervisor, limit_us + 3);
    assert_eq!(
        supervisor.poll(limit_us + 3, true),
        SupervisorEvent::Latched(SupervisorFault::CommTimeout)
    );
    supervisor.clear(limit_us + 4);
    assert_eq!(
        supervisor.poll(limit_us + 4, true),
        SupervisorEvent::Healthy
    );
}

#[test]
fn current_task_stall_wins_when_both_are_late() {
    let mut supervisor = Supervisor::new(0);
    supervisor.can_frame(0);
    let late_us = 1_001;
    assert_eq!(
        supervisor.poll(late_us, false),
        SupervisorEvent::TaskStalled(TaskId::Current)
    );
    assert_eq!(
        supervisor.latched_fault(),
        Some(SupervisorFault::TaskStalled(TaskId::Current))
    );
    assert_eq!(
        SupervisorFault::TaskStalled(TaskId::Current).fault_code(),
        FaultCode::AdcTimeout
    );
}

#[test]
fn can_task_stall_is_detected_independently() {
    let mut supervisor = Supervisor::new(0);
    supervisor.can_frame(0);
    supervisor.beat(TaskId::Current, 1_001);
    assert_eq!(
        supervisor.poll(1_001, false),
        SupervisorEvent::TaskStalled(TaskId::Can)
    );
}

#[test]
fn disabled_comm_check_still_supervises_tasks() {
    let mut supervisor = supervisor_with_fresh_comms(19_999);
    assert_eq!(supervisor.poll(19_999, false), SupervisorEvent::Healthy);
    assert_eq!(
        supervisor.poll(21_000, false),
        SupervisorEvent::TaskStalled(TaskId::Current)
    );
}

fn supervisor_with_fresh_comms(now_us: u32) -> Supervisor {
    let mut supervisor = Supervisor::new(now_us);
    supervisor.can_frame(now_us);
    beat_all(&mut supervisor, now_us);
    supervisor
}

#[test]
fn clear_rearms_all_windows() {
    let mut supervisor = armed_at(0);
    beat_all(&mut supervisor, 20_001);
    assert_eq!(supervisor.poll(20_001, true), SupervisorEvent::CommTimeout);
    supervisor.clear(20_001);
    assert!(!supervisor.is_latched());
    assert_eq!(supervisor.poll(20_001, true), SupervisorEvent::Healthy);
    beat_all(&mut supervisor, 40_001);
    assert_eq!(supervisor.poll(40_001, true), SupervisorEvent::Healthy);
    beat_all(&mut supervisor, 40_002);
    assert_eq!(supervisor.poll(40_002, true), SupervisorEvent::CommTimeout);
}

#[test]
fn fault_code_mapping_does_not_invent_wire_codes() {
    assert_eq!(
        SupervisorFault::CommTimeout.fault_code(),
        FaultCode::CommTimeout
    );
    assert_eq!(
        SupervisorFault::TaskStalled(TaskId::Can).fault_code(),
        FaultCode::CommTimeout
    );
    assert_eq!(
        SupervisorFault::TaskStalled(TaskId::Current).fault_code(),
        FaultCode::AdcTimeout
    );
}

#[test]
fn classic_command_validation_priority_and_ttl() {
    use super::{decode_command, CanDecodeError as Error};
    use contracts::{Cmd, Mode};

    let run = [0x23, 0, 0xfe, 0, 0, 0, 0, 0];
    for dlc in (0..=7).chain(9..=15) {
        assert_eq!(decode_command(&run, dlc, 0, 0), Err(Error::WrongLength));
    }
    for (mode, flags) in [
        (0x13, 0),
        (0x2f, 0),
        (0x23, 0x20),
        (0x23, 0x40),
        (0x23, 0x80),
    ] {
        assert_eq!(
            decode_command(&[mode, flags, 0, 0, 0, 0, 0, 0], 8, 0, 0),
            Err(Error::Rejected)
        );
    }
    let route = |flags, aux| {
        decode_command(&[0x23, flags, 0xfe, aux, 0, 0, 0xfa, 0], 8, 123, 7).map(|c| c.cmd)
    };
    assert_eq!(route(0x17, 2), Ok(Cmd::ClearFault));
    assert_eq!(route(0x15, 2), Err(Error::MissingCalibPayload));
    assert_eq!(
        route(0x11, 2),
        Ok(Cmd::Bench {
            phase_sel: 2,
            amps: 0.25
        })
    );
    assert_eq!(route(0x11, 3), Err(Error::Rejected));
    assert_eq!(
        route(1, 1),
        Ok(Cmd::SetTarget(contracts::DqTarget {
            d_amps: 0.0,
            q_amps: 0.25
        }))
    );
    assert_eq!(
        decode_command(&run, 8, 123, 7).map(|c| (c.cmd, c.seq, c.rx_us, c.session_gen, c.ttl_ms)),
        Ok((Cmd::SetMode(Mode::Run), 0xfe, 123, 7, 20))
    );
    assert_eq!(
        decode_command(&[0x23, 1, 0, 0xff, 0, 0, 0, 0], 8, 0, 0).map(|c| c.ttl_ms),
        Ok(0xffff)
    );
}

#[test]
fn feedback_matches_little_endian_wire_bytes() {
    use super::{pack_feedback, FeedbackSnapshot};
    let (fb, diag) = pack_feedback(&FeedbackSnapshot {
        theta_e_rad: core::f32::consts::FRAC_PI_2,
        omega_e_rad_s: -12.5,
        i_q_amps: -0.25,
        mode: contracts::Mode::Fault,
        fault: FaultCode::CommTimeout,
        sample_valid: true,
        window_ok: true,
        vbus_v: 24.0,
        isr_cycles: 0x1234,
    });
    assert_eq!(fb, [0, 0x40, 0x1e, 0xfb, 0x06, 0xff, 0x85, 0x0a]);
    assert_eq!(diag, [0x85, 1, 0x0a, 0, 0x60, 0x09, 0x34, 0x12]);
}

#[test]
fn task_and_command_deadlines_across_timer_wrap() {
    let start = u32::MAX - 499;
    for (late, fresh) in [
        (TaskId::Can, TaskId::Current),
        (TaskId::Current, TaskId::Can),
    ] {
        let mut s = Supervisor::new(start);
        assert_eq!(s.poll(500, false), SupervisorEvent::Healthy);
        s.beat(fresh, 501);
        assert_eq!(s.poll(501, false), SupervisorEvent::TaskStalled(late));
        beat_all(&mut s, 502);
        s.can_frame(502);
        assert_eq!(
            s.poll(502, true),
            SupervisorEvent::Latched(SupervisorFault::TaskStalled(late))
        );
    }
    let mut idle = Supervisor::new(start);
    beat_all(&mut idle, 19_501);
    assert_eq!(idle.poll(19_501, false), SupervisorEvent::Healthy);
    let mut s = armed_at(start);
    beat_all(&mut s, 19_500);
    assert_eq!(s.poll(19_500, true), SupervisorEvent::Healthy);
    beat_all(&mut s, 19_501);
    assert_eq!(s.poll(19_501, true), SupervisorEvent::CommTimeout);
    s.can_frame(19_502);
    assert_eq!(
        s.poll(19_502, true),
        SupervisorEvent::Latched(SupervisorFault::CommTimeout)
    );
}
