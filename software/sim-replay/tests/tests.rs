use algorithms::{FsmRuntime, Pi, TlsGainGate, TlsGateStatus, TlsSampleInput};
use contracts::joint::{
    protocol_faults::FaultCode,
    protocol_fsm::{LoopAction, MotorState, Reject, SysEvent},
    protocol_snapshot::{CmdSnapshot, CmdView},
};
use contracts::motor::{config_hw as hw, protocol_safety::*};
use contracts::{Cmd, Mode};
use motor_safety::{CalibrationBank, RawSafetyInput, SafetyInterlock, SafetySupervisor};
use sim_replay::*;

fn fixture(path: &str) -> String {
    let file = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../simulation")
        .join(path);
    std::fs::read_to_string(&file).unwrap_or_else(|error| panic!("{}: {error}", file.display()))
}

#[test]
fn params_disk_and_profiles() {
    let disk = fixture("params/wk4310h.json");
    assert_eq!(disk.matches(':').count(), 40);
    assert_eq!(
        verify_sim_params_json(&disk).unwrap_err(),
        "键 `pwm_deadtime_ns`：500 != 200"
    );
    let aligned = disk.replacen("\"pwm_deadtime_ns\": 500", "\"pwm_deadtime_ns\": 200", 1);
    assert_eq!(verify_sim_params_json(&aligned), Ok(()));
    for (field, replacement) in [
        ("\"pwm_deadtime_ns\": 200", "\"pwm_deadtime_ns\": 499"),
        ("\"d_max\": 0.8", "\"d_max\": 0.81"),
        ("\"gear_ratio\": 8.0,", ""),
        ("\"pwm_arr\": 4250", "\"pwm_arr\": 4250, \"pwm_arr\": 4250"),
        ("\"d_max\": 0.8", "\"d_max\": NaN"),
        ("\"d_max\": 0.8", "\"d_max\": "),
    ] {
        let mutant = aligned.replacen(field, replacement, 1);
        assert!(
            verify_sim_params_json(&mutant).is_err(),
            "{field} -> {replacement}"
        );
    }
}

fn packed(frame: &RawTraceFrame) -> [u8; 12] {
    let mut bytes = [0; 12];
    bytes[0..4].copy_from_slice(&frame.tick.to_le_bytes());
    bytes[4..6].copy_from_slice(&frame.code[0].to_le_bytes());
    bytes[6..8].copy_from_slice(&frame.code[1].to_le_bytes());
    bytes[8..10].copy_from_slice(&frame.code[2].to_le_bytes());
    bytes[10..12].copy_from_slice(&frame.flags.to_le_bytes());
    bytes
}

fn fingerprint(frames: &[RawTraceFrame]) -> u64 {
    frames
        .iter()
        .flat_map(packed)
        .fold(0xcbf29ce484222325, |hash, byte| {
            (hash ^ u64::from(byte)).wrapping_mul(0x100000001b3)
        })
}

fn check_trace(frames: &[RawTraceFrame], rows: usize, hash: u64) -> Result<(), &'static str> {
    if frames.len() != rows {
        return Err("rows");
    }
    for (tick, f) in frames.iter().enumerate() {
        if f.tick as usize != tick {
            return Err("tick");
        }
        if f.code.iter().any(|&c| c > 4095) {
            return Err("code");
        }
        if f.flags & !7 != 0 {
            return Err("flags");
        }
    }
    if fingerprint(frames) != hash {
        return Err("hash");
    }
    Ok(())
}

#[test]
fn golden_switch_replay() {
    for (case, rows, valid, hash) in [
        ("nominal", 3200, 31, 0x4ed7026f7e2e4060),
        ("high_mod", 1600, 0, 0xd7eb464f835dbea9),
    ] {
        let csv = fixture(&format!("golden/trace_switch_{case}.csv"));
        let frames = frames_from_csv(&csv).unwrap();
        let check = |input: &[RawTraceFrame]| check_trace(input, rows, hash);
        assert_eq!(check(&frames), Ok(()), "{case}");
        assert_eq!(frames.iter().filter(|f| f.flags == 7).count(), valid);
        let decoded: Vec<_> = frames
            .iter()
            .map(|f| {
                let bytes = encode_raw_trace_frame(f);
                assert_eq!(bytes, packed(f));
                decode_raw_trace_frame(&bytes)
            })
            .collect();
        assert_eq!(decoded, frames);
        let output = frames_to_csv(&decoded);
        assert_eq!(output, csv.replace("\r\n", "\n"));
        let recovered = frames_from_csv(&output).unwrap();
        assert_eq!(recovered, frames);
        let replay = replay_trace(&recovered);
        assert_eq!(replay, replay_trace(&frames));
        assert_eq!(replay.frames as usize, rows);
        assert_eq!(replay.calibratable_frames as usize, valid);
        assert_eq!(check(&frames[1..]), Err("rows"));
        let mut bad = frames.clone();
        bad[1].tick = 0;
        assert_eq!(check(&bad), Err("tick"));
        bad[1] = frames[1];
        bad[1].code[0] = 4096;
        assert_eq!(check(&bad), Err("code"));
        bad[1].code[0] = frames[1].code[0] + 1;
        assert_eq!(check(&bad), Err("hash"));
        bad[1] = frames[1];
        bad[1].flags |= 0x8000;
        assert_eq!(check(&bad), Err("flags"));
        assert!(frames_from_csv(&csv.replacen("tick", "time", 1)).is_err());
        assert!(frames_from_csv(&format!("{RAW_TRACE_CSV_HEADER}\n0,1,2,3")).is_err());
        assert_eq!(
            check(&frames_from_csv(RAW_TRACE_CSV_HEADER).unwrap()),
            Err("rows")
        );
    }
}

#[test]
fn sil_profiles() {
    let mut cfg = ClosedLoopConfig::nominal();
    assert_eq!(
        (cfg.seed, cfg.ticks, cfg.deadtime_s),
        (0x511A0001, 8000, 500e-9)
    );
    let cold = run_closed_loop(&cfg).unwrap();
    assert_eq!(cold.final_gain, None);
    assert!(
        cold == run_closed_loop(&ClosedLoopConfig {
            deadtime_comp: false,
            ..cfg
        })
        .unwrap()
    );
    cfg.preloaded_calibration = true;
    let mut trajectories = std::collections::HashSet::new();
    for deadtime in [500e-9, 200e-9] {
        cfg.deadtime_s = deadtime;
        for comp in [false, true] {
            cfg.deadtime_comp = comp;
            let mut baseline = None;
            for tls in [false, true] {
                cfg.enable_tls = tls;
                let r = run_closed_loop(&cfg).unwrap();
                assert!(
                    r == run_closed_loop(&cfg).unwrap(),
                    "non-deterministic {cfg:?}"
                );
                assert_eq!(r.ticks, cfg.ticks);
                assert_eq!(r.frames.len(), cfg.ticks as usize);
                assert_eq!(
                    r.three_of_three_ticks + r.two_of_three_ticks + r.invalid_window_ticks,
                    cfg.ticks
                );
                assert_eq!((r.trip_count, r.rail_clip_ticks), (0, 0));
                assert_eq!(
                    r.status_counts.iter().sum::<u32>(),
                    if tls { cfg.ticks } else { 0 }
                );
                assert_eq!((r.promotions, r.final_gain), (0, Some([1.0; 3])));
                // 未发布新标定时，峰值误差保留初始哨兵。
                assert_eq!(r.max_gain_error_ppm, f64::INFINITY);
                assert_eq!(r.status_count(TlsGateStatus::InsufficientPe) > 0, tls);
                assert!((0.0..0.03).contains(&r.iq_rms_error_a));
                assert!(r.frames.iter().all(|f| f.code.iter().all(|&c| c <= 4095)));
                assert!((0.0..=1.0).contains(&r.duty_peak));
                assert!([
                    r.iq_mean_a,
                    r.iq_rms_error_a,
                    r.final_gain_error_ppm,
                    r.final_tracking_error_ppm,
                    r.mean_electrical_hz,
                    r.final_speed_mech_rpm,
                    r.iq_h2_before_a,
                    r.iq_h2_after_a,
                    r.iq_h6_after_a,
                    r.phase_h5_after_a,
                    r.phase_h7_after_a
                ]
                .into_iter()
                .all(f64::is_finite));
                let hash = fingerprint(&r.frames);
                if tls {
                    assert_eq!(baseline, Some(hash));
                } else {
                    assert!(trajectories.insert(hash), "duplicate {cfg:?}");
                    baseline = Some(hash);
                }
            }
        }
    }
    for (deadtime_s, valid) in [(0.0, true), (-1e-9, false), (f64::NAN, false)] {
        assert_eq!(
            ClosedLoopConfig { deadtime_s, ..cfg }.validate().is_ok(),
            valid
        );
    }
    for pwm_latency_ticks in [0, 1, 2] {
        assert_eq!(
            ClosedLoopConfig {
                pwm_latency_ticks,
                ..cfg
            }
            .validate()
            .is_ok(),
            pwm_latency_ticks < 2
        );
    }
    for substeps in [0, 1, 16, 17] {
        assert_eq!(
            ClosedLoopConfig { substeps, ..cfg }.validate().is_ok(),
            matches!(substeps, 1 | 16)
        );
    }
}

#[test]
fn sign_and_gate_boundary() {
    let sense = foc_fast_core::SenseParams::nominal();
    for (lsb, raw) in [
        (0, 2048),
        (1, 2047),
        (-1, 2049),
        (2047, 1),
        (-2046, 4094),
        (2048, 0),
        (-2047, 4095),
    ] {
        let amps = lsb as f32 * hw::SOX_AMPS_PER_LSB;
        let (code, rail) = quantize(Amps::new(f64::from(amps)), Amps::new(0.0), 2048);
        assert_eq!((code, rail), (raw, !(64..=4032).contains(&raw)));
        let i = foc_fast_core::motor::chain_sense::currents(&sense, [code; 3]);
        assert_eq!([i.a_amps, i.b_amps, i.c_amps], [amps; 3]);
    }

    for flags in 0u16..32 {
        let windows = (flags & 7).count_ones();
        let full = windows == 3;
        let reconstructed = flags & 16 != 0;
        let rail_clip = flags & 8 != 0;
        for a in [63, 64, 2048, 4032, 4033] {
            let code = [a, 4096 - a, 2048];
            let frame = RawTraceFrame {
                tick: 0,
                code,
                flags,
            };
            assert_eq!(frame_is_calibratable(frame), full);
            let r = replay_trace(&[frame]);
            assert_eq!(r.calibratable_frames, u32::from(full));
            assert_eq!(r.reconstructed_frames, u32::from(reconstructed));
            assert_eq!(r.reconstruction_blocked, !(full && reconstructed));
            let reason = if windows < 2 {
                Some(TripReason::PwmWindow)
            } else if !(64..=4032).contains(&a) {
                Some(TripReason::RailClip)
            } else if a != 2048 {
                Some(TripReason::OverCurrentRaw)
            } else {
                None
            };
            assert_eq!(r.safety_verdict.reason, reason);
            assert_eq!(r.trip_tick, reason.map(|_| 0));
            let expected = if rail_clip {
                TlsGateStatus::FaultSeparated
            } else if !full || reconstructed {
                TlsGateStatus::InsufficientPe
            } else if !(64..=4032).contains(&a) {
                TlsGateStatus::FaultSeparated
            } else {
                TlsGateStatus::Warmup
            };
            let status = TlsGainGate::new().step(TlsSampleInput {
                code,
                window_all_three: full,
                reconstructed,
                rail_clip,
            });
            assert_eq!(status, expected, "flags={flags} a={a}");
            assert_eq!(
                r.tls_status,
                if reason.is_none() {
                    expected
                } else {
                    TlsGateStatus::Warmup
                }
            );
        }
    }
    check_safety_and_bank();
}

fn check_safety_and_bank() {
    let lock = SafetyInterlock::new();
    let bank = CalibrationBank::new();
    let sample = |generation| ActiveCalibration::new(generation, [1.0; 3], [2048.0; 3]);
    assert_eq!(bank.snapshot(), None);
    for generation in 1..=3 {
        let cal = sample(generation);
        assert!(bank.publish(cal, lock.authorize_promotion(&cal).unwrap()));
        assert_eq!(bank.snapshot_if_newer(generation - 1), Some(cal));
        assert_eq!(bank.snapshot_if_newer(generation), None);
    }
    let mut bad = sample(4);
    let permit = lock.authorize_promotion(&bad).unwrap();
    bad.crc ^= 1;
    assert!(lock.authorize_promotion(&bad).is_none());
    assert!(!bank.publish(bad, permit));
    assert_eq!(bank.snapshot(), Some(sample(3)));
    assert_eq!(bank.snapshot_if_newer(3), None);

    let mut safety = SafetySupervisor::with_boot_offset([2048.0; 3]);
    for tick in 0..6 {
        let code = if tick == 2 {
            [2048; 3]
        } else {
            [2500, 2048, 2048]
        };
        let verdict = safety.evaluate_raw(RawSafetyInput {
            code,
            window_ok: true,
            adc_ok: true,
            tick,
        });
        if tick < 5 {
            assert_eq!(verdict, SafetyVerdict::clear());
        } else {
            assert_eq!(
                verdict,
                SafetyVerdict::trip(SafetyState::Latched, TripReason::KclRho)
            );
            lock.latch();
        }
    }
    assert!(safety.authorize_promotion(&sample(4)).is_none());
    assert!(lock.authorize_promotion(&sample(4)).is_none());
    assert_eq!(bank.snapshot(), Some(sample(3)));
}

#[test]
fn public_surface_fsm_and_snapshot() {
    macro_rules! same_types {
        ($($name:ident),*) => {$(
            const _: fn(algorithms::$name) -> foc_fast_core::$name = |value| value;
        )*};
    }
    same_types!(
        CurrentLoop,
        MotorParams,
        AlphaBeta,
        AlphaBetaVolts,
        Dq,
        SinCos,
        Pi,
        PiOutput,
        SenseParams,
        Sector
    );
    assert_eq!(
        algorithms::normalize_volts_with_inv(1.0, 2.0, 0.1),
        foc_fast_core::normalize_volts_with_inv(1.0, 2.0, 0.1)
    );
    let mut left = Pi::new(1.0, 1.0, 2.0);
    let mut right = left;
    for sign in [1.0, -1.0] {
        for (input, voltage) in [
            (1.0, 1.5),
            (5.0, 2.0),
            (-0.5, -0.25),
            (f32::INFINITY, 2.0),
            (f32::NAN, f32::NAN),
        ] {
            let a = left.update(sign * input, 0.0, 0.5);
            let b = right.update_with_p(sign * input, 0.0, 0.5);
            assert_eq!(a.to_bits(), b.voltage_v.to_bits());
            assert_eq!(left.integral_v().to_bits(), right.integral_v().to_bits());
            if voltage.is_nan() {
                assert!(a.is_nan());
            } else {
                assert_eq!(a, sign * voltage);
            }
        }
        left.reset();
        right.reset();
        assert_eq!((left.integral_v(), right.integral_v()), (0.0, 0.0));
    }
    check_fsm();
    check_snapshot();
}

fn check_fsm() {
    use algorithms::motor::config_policy::FAULT_CLEAR_HOLD_US as HOLD;
    let mut fsm = FsmRuntime::new(false);
    assert_eq!(fsm.state(), MotorState::BootCheck);
    assert_eq!(fsm.apply(SysEvent::SelfTestPassed), Ok(LoopAction::Coast));
    assert_eq!(
        fsm.apply(SysEvent::Cmd(Cmd::SetMode(Mode::Run))),
        Err(Reject::NotCalibrated)
    );
    assert_eq!(fsm.state(), MotorState::Idle);
    for fault in [FaultCode::OverCurrent, FaultCode::HardFault] {
        assert_eq!(fsm.apply(SysEvent::HwFault(fault)), Ok(LoopAction::Coast));
        assert_eq!(fsm.state(), MotorState::Fault(FaultCode::OverCurrent));
    }
    assert_eq!(
        fsm.apply(SysEvent::Cmd(Cmd::ClearFault)),
        Err(Reject::UnroutedClearFault)
    );
    assert_eq!(
        fsm.apply(SysEvent::ClearFault {
            fault_free_us: HOLD - 1
        }),
        Err(Reject::FaultStillActive)
    );
    assert_eq!(fsm.state(), MotorState::Fault(FaultCode::OverCurrent));
    for fault_free_us in [HOLD, HOLD + 1] {
        let mut copy = fsm;
        assert_eq!(
            copy.apply(SysEvent::ClearFault { fault_free_us }),
            Ok(LoopAction::Coast)
        );
        assert_eq!(copy.state(), MotorState::Idle);
    }
}

fn check_snapshot() {
    let snap = CmdSnapshot::empty();
    let view = |n| CmdView::decode(&[n; 6]);
    for n in 0..256 {
        snap.write(&view(n));
        assert_eq!(snap.read_once(), Some(view(n)));
    }
    let barrier = std::sync::Barrier::new(2);
    std::thread::scope(|scope| {
        let writer = scope.spawn(|| {
            barrier.wait();
            for n in 256..=50000 {
                snap.write(&view(n));
            }
        });
        barrier.wait();
        for _ in 0..50000 {
            if let Some(value) = snap.read_once() {
                let words = value.encode();
                assert_eq!(words, [words[0]; 6]);
            }
        }
        writer.join().unwrap();
    });
    assert_eq!(snap.read_once(), Some(view(50000)));
}

mod bank2 {
    use algorithms::motor::config_policy as policy;
    use algorithms::motor::service_gate::{
        gains_from_q14, select_valid_boot_record, validate_boot_slot, BootRecord, BootSlotFault,
        CalibSlotId::{A, B},
        CalibStore, CommitAction, CommitError, FrozenCalib,
    };
    use algorithms::{TlsGainGate, TlsGateStatus, TlsSampleInput, WK4310H};
    use contracts::motor::{
        config_hw as hw, protocol_calib::CalibRecord, protocol_safety::ActiveCalibration,
    };
    use foc_fast_core::{motor::chain_sense::currents, FastLoop, SenseParams};
    use motor_safety::{CalibrationBank, SafetyInterlock};

    type Slot = [u8; 64];
    const ERASED: Slot = [0xff; 64];
    const UID: [u8; 12] = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12];
    const SAMPLE: FrozenCalib = FrozenCalib {
        offset_enable_lsb: [-11, 17, -4],
        offset_safe_off_lsb: [6, -7, 8],
        gain_q14: [16896, 16256],
        ovp_mv: 27000,
    };

    fn seal(raw: &mut Slot) {
        let mut crc = u32::MAX;
        for &byte in &raw[..60] {
            crc ^= u32::from(byte);
            for _ in 0..8 {
                crc = (crc >> 1) ^ if crc & 1 == 1 { 0xedb8_8320 } else { 0 };
            }
        }
        raw[60..].copy_from_slice(&(!crc).to_le_bytes());
    }

    fn v2(seq: u32, payload: FrozenCalib) -> Slot {
        let mut raw = [0; 64];
        raw[..6].copy_from_slice(&[0x42, 0x4c, 0x41, 0x43, 2, 0]);
        raw[8..12].copy_from_slice(&seq.to_le_bytes());
        raw[12..24].copy_from_slice(&UID);
        for (i, value) in payload.offset_enable_lsb.into_iter().enumerate() {
            raw[24 + 2 * i..26 + 2 * i].copy_from_slice(&value.to_le_bytes());
        }
        for (i, value) in payload.offset_safe_off_lsb.into_iter().enumerate() {
            raw[30 + 2 * i..32 + 2 * i].copy_from_slice(&value.to_le_bytes());
        }
        raw[36..38].copy_from_slice(&payload.gain_q14[0].to_le_bytes());
        raw[38..40].copy_from_slice(&payload.gain_q14[1].to_le_bytes());
        raw[40..42].copy_from_slice(&payload.ovp_mv.to_le_bytes());
        seal(&mut raw);
        raw
    }

    fn expected(seq: u32, payload: FrozenCalib) -> CalibRecord {
        CalibRecord {
            seq,
            board_uid: [0x0403_0201, 0x0807_0605, 0x0c0b_0a09],
            offset_enable_lsb: payload.offset_enable_lsb,
            offset_safe_off_lsb: payload.offset_safe_off_lsb,
            gain_q14: payload.gain_q14,
            ovp_mv: payload.ovp_mv,
        }
    }

    #[test]
    fn empty_tied_and_newest_slots() {
        assert_eq!(select_valid_boot_record(&ERASED, &ERASED, &UID), None);
        assert_eq!(
            validate_boot_slot(&ERASED, &UID),
            Err(BootSlotFault::Missing)
        );
        assert_eq!(BootSlotFault::Missing.as_u8(), 1);
        let a = v2(5, SAMPLE);
        assert_eq!(&a[60..], &0x6ed0_a952u32.to_le_bytes());
        let other = FrozenCalib {
            ovp_mv: 27123,
            ..SAMPLE
        };
        for (seq, slot, record) in [
            (4, A, expected(5, SAMPLE)),
            (5, A, expected(5, SAMPLE)),
            (6, B, expected(6, other)),
        ] {
            assert_eq!(
                select_valid_boot_record(&a, &v2(seq, other), &UID),
                Some(BootRecord { slot, record })
            );
        }
    }

    fn reject_newer(raw: Slot, fault: BootSlotFault) {
        assert_eq!(validate_boot_slot(&raw, &UID), Err(fault));
        let good = v2(5, SAMPLE);
        for (a, b, slot) in [(good, raw, A), (raw, good, B)] {
            assert_eq!(
                select_valid_boot_record(&a, &b, &UID),
                Some(BootRecord {
                    slot,
                    record: expected(5, SAMPLE)
                })
            );
        }
    }

    #[test]
    fn invalid_headers_uid_and_crc_never_win() {
        for (index, mask, fault) in [
            (0, 1, BootSlotFault::Missing),
            (4, 3, BootSlotFault::Version),
            (23, 1, BootSlotFault::Uid),
        ] {
            let mut raw = v2(99, SAMPLE);
            raw[index] ^= mask;
            seal(&mut raw);
            reject_newer(raw, fault);
        }
        let mut raw = v2(99, SAMPLE);
        raw[60] ^= 1;
        reject_newer(raw, BootSlotFault::Crc);
    }

    #[test]
    fn both_offsets_and_all_three_gains_are_bounded() {
        let mut store = CalibStore::new(None);
        let mut reject = |payload, fault| {
            reject_newer(v2(99, payload), fault);
            assert_eq!(
                store.request(&payload, &UID, false),
                Err(CommitError::InvalidRecord)
            );
        };
        for i in 0..6 {
            for sign in [-1, 1] {
                let mut p = SAMPLE;
                for delta in [512, 513] {
                    if i < 3 {
                        p.offset_enable_lsb[i] = sign * delta;
                    } else {
                        p.offset_safe_off_lsb[i - 3] = sign * delta;
                    }
                    if delta == 512 {
                        assert_eq!(validate_boot_slot(&v2(99, p), &UID), Ok(expected(99, p)));
                    } else {
                        reject(p, BootSlotFault::Offset);
                    }
                }
            }
        }
        // 17531 / 2^14 ≈ 1.07 for B and C, hence A ≈ 0.86.
        for gain_q14 in [
            [18000, 15576],
            [15576, 18000],
            [15000, 17076],
            [17076, 15000],
            [17531; 2],
            [15237; 2],
        ] {
            reject(FrozenCalib { gain_q14, ..SAMPLE }, BootSlotFault::Gain);
        }
    }

    #[test]
    fn sequence_cannot_wrap() {
        let active = select_valid_boot_record(&ERASED, &v2(u32::MAX, SAMPLE), &UID);
        let mut store = CalibStore::new(active);
        let changed = FrozenCalib {
            ovp_mv: 27123,
            ..SAMPLE
        };
        assert_eq!(
            store.request(&changed, &UID, false),
            Err(CommitError::SeqExhausted)
        );
        assert_eq!(store.active(), active);
    }

    #[test]
    fn alternating_commits_switch_only_after_exact_readback() {
        let mut flash = [ERASED; 2];
        let mut store = CalibStore::new(None);
        let mut writes = 0;
        for (index, slot, seq) in [(0, A, 1), (1, B, 2), (0, A, 3)] {
            let mut payload = SAMPLE;
            payload.offset_safe_off_lsb[2] += seq as i16;
            let old = store.active();
            for repeat in [false, true] {
                assert_eq!(
                    store.request(&payload, &UID, true),
                    Err(CommitError::BridgeOn)
                );
                let action = store.request(&payload, &UID, false).unwrap();
                if repeat {
                    assert_eq!(action, CommitAction::Unchanged);
                } else {
                    let CommitAction::Write(plan) = action else {
                        panic!("missing write")
                    };
                    assert_eq!(
                        (plan.slot, plan.seq, plan.raw),
                        (slot, seq, v2(seq, payload))
                    );
                    assert_eq!(store.request(&SAMPLE, &UID, false), Err(CommitError::Busy));
                    flash[index] = ERASED;
                    flash[index].copy_from_slice(&plan.raw);
                    writes += 1;
                    assert_eq!(store.active(), old);
                    let boot = BootRecord {
                        slot,
                        record: expected(seq, payload),
                    };
                    assert_eq!(store.confirm(&flash[index]), Ok(boot));
                    assert_eq!(store.confirm(&flash[index]), Err(CommitError::NoPending));
                    assert_eq!(store.active(), Some(boot));
                }
                assert_eq!(writes, seq);
                assert_eq!(
                    select_valid_boot_record(&flash[0], &flash[1], &UID),
                    store.active()
                );
            }
        }
    }

    #[test]
    fn erased_torn_or_corrupted_target_recovers_previous_slot() {
        let changed = FrozenCalib {
            gain_q14: [16384; 2],
            ..SAMPLE
        };
        for (index, slot) in [(0, A), (1, B)] {
            for len in [0, 32, 64] {
                let mut flash = [v2(4, changed); 2];
                flash[1 - index] = v2(5, SAMPLE);
                let old = select_valid_boot_record(&flash[0], &flash[1], &UID);
                let mut store = CalibStore::new(old);
                let CommitAction::Write(plan) = store.request(&changed, &UID, false).unwrap()
                else {
                    panic!("missing write")
                };
                assert_eq!(plan.slot, slot);
                assert_eq!(plan.raw, v2(6, changed));
                flash[index] = ERASED;
                flash[index][..len].copy_from_slice(&plan.raw[..len]);
                if len == 64 {
                    flash[index][37] ^= 1;
                    assert_eq!(store.confirm(&flash[index]), Err(CommitError::Verify));
                }
                store.abort();
                assert_eq!(store.confirm(&plan.raw), Err(CommitError::NoPending));
                assert_eq!(store.active(), old);
                assert_eq!(flash[1 - index], v2(5, SAMPLE));
                assert_eq!(select_valid_boot_record(&flash[0], &flash[1], &UID), old);
            }
        }
    }

    #[test]
    fn valid_but_different_readback_cannot_confirm() {
        let mut store = CalibStore::new(None);
        let mut other = v2(1, SAMPLE);
        other[42] = 1;
        seal(&mut other);
        assert_eq!(validate_boot_slot(&other, &UID), Ok(expected(1, SAMPLE)));
        store.request(&SAMPLE, &UID, false).unwrap();
        assert_eq!(store.confirm(&other), Err(CommitError::Verify));
        assert_eq!(store.active(), None);
    }

    #[test]
    fn fast_loop_loads_boot_and_observes_first_tls_promotion() {
        let rec = select_valid_boot_record(&ERASED, &v2(99, SAMPLE), &UID)
            .unwrap()
            .record;
        let boot =
            ActiveCalibration::new(1, gains_from_q14(rec.gain_q14), rec.offset_enable_code());
        let lock = SafetyInterlock::new();
        let bank = CalibrationBank::new();
        assert!(bank.publish(boot, lock.authorize_promotion(&boot).unwrap()));
        let mut fast =
            FastLoop::new(SenseParams::nominal(), WK4310H, policy::CURRENT_BW_RAD_S).unwrap();
        fast.set_calibration(&boot);
        assert!(boot.generation > 0 && boot.is_valid());
        let offsets = [2037.0, 2065.0, 2044.0];
        assert_eq!(fast.sense().offset_code, offsets);
        assert_eq!(fast.sense().gain, [0.9765625, 1.03125, 0.9921875]);
        let amps = currents(&fast.sense(), [2165, 2033, 2172]);
        let scale = hw::SOX_CURRENT_SIGN * hw::SOX_AMPS_PER_LSB;
        assert_eq!(
            [amps.a_amps, amps.b_amps, amps.c_amps],
            [125.0 * scale, -33.0 * scale, 127.0 * scale]
        );
        let active_gen = boot.generation;
        let promo_gen = bank.snapshot().unwrap().generation;
        let mut snapshot = ActiveCalibration::default();
        assert!(!bank.snapshot_if_newer_into(active_gen, &mut snapshot));
        let mut gate = TlsGainGate::new_with_offset(boot.offset_lsb);
        let mut status = TlsGateStatus::Warmup;
        for tick in 0..policy::TLS_WINDOW_SAMPLES * u32::from(policy::TLS_CONSISTENT_WINDOWS) {
            let theta = std::f64::consts::TAU * f64::from(tick) / 128.0;
            let code = std::array::from_fn(|i| {
                let phase = theta - i as f64 * std::f64::consts::TAU / 3.0;
                (f64::from(offsets[i]) + [824.0, 780.0, 800.0][i] * phase.cos()).round() as u16
            });
            status = gate.step(TlsSampleInput {
                code,
                window_all_three: true,
                reconstructed: false,
                rail_clip: false,
            });
        }
        assert_eq!(status, TlsGateStatus::Ready);
        let next = gate.candidate().unwrap().into_active(promo_gen + 1);
        assert_eq!(next.generation, 2);
        assert!(bank.publish(next, lock.authorize_promotion(&next).unwrap()));
        assert!(bank.snapshot_if_newer_into(active_gen, &mut snapshot));
        assert_eq!(snapshot, next);
        fast.set_calibration(&snapshot);
        assert_eq!(fast.sense().gain, next.gain);
        assert_ne!(fast.sense().gain, boot.gain);
        assert!(!bank.snapshot_if_newer_into(2, &mut snapshot));
    }
}

mod can_replay {
    use super::*;
    use algorithms::joint::service_supervisor::{Supervisor, SupervisorEvent, TaskId};
    use algorithms::motor::config_policy;
    use algorithms::{decode_command, CanCommand, WK4310H};
    use contracts::joint::protocol_icd::cmd_id;
    use contracts::motor::protocol_types::Duty;
    use foc_fast_core::motor::chain_fast::{FastInput, FastLoop};
    use foc_fast_core::motor::chain_sense::SenseParams;

    const RUN: [u8; 8] = [0x23, 0, 0xfe, 0, 0, 0, 0, 0];
    const POS: [u8; 8] = [0x23, 1, 0xff, 1, 0, 0, 0xfa, 0];
    const NEG: [u8; 8] = [0x23, 1, 0, 0, 0, 0, 6, 0xff];
    const STANDBY: [u8; 8] = [0x21, 0, 1, 0, 0, 0, 0, 0];
    const CLEAR: [u8; 8] = [0x21, 2, 2, 0, 0, 0, 0, 0];

    fn poll(s: &mut Supervisor, fsm: FsmRuntime, now: u32) -> SupervisorEvent {
        for id in TaskId::ALL {
            s.beat(id, now);
        }
        s.poll(now, fsm.mode() == Mode::Run)
    }

    // Host reference for the queue consumer. The RTIC task is target-only.
    fn deliver(
        fsm: &mut FsmRuntime,
        s: &mut Supervisor,
        epoch: u32,
        frame: CanCommand,
    ) -> Option<LoopAction> {
        if frame.session_gen != epoch {
            return None;
        }
        let action = fsm.apply(SysEvent::Cmd(frame.cmd)).ok()?;
        s.can_frame(frame.rx_us);
        Some(action)
    }

    #[test]
    fn node_one_signed_targets_reach_fast_loop_then_standby() {
        assert_eq!(cmd_id(config_policy::CAN_NODE_ADDR), 0x081);
        let mut fsm = FsmRuntime::new(false);
        fsm.apply(SysEvent::SelfTestPassed).unwrap();
        fsm.set_record_valid(true);
        let mut s = Supervisor::new(0);
        let mut safety = SafetySupervisor::with_boot_offset([2048.0; 3]);
        let mut fast = FastLoop::new(
            SenseParams::nominal(),
            WK4310H,
            config_policy::CURRENT_BW_RAD_S,
        )
        .unwrap();
        let run = decode_command(&RUN, 8, 0, 1).unwrap();
        assert_eq!((run.cmd, run.seq), (Cmd::SetMode(Mode::Run), 254));
        assert_eq!(deliver(&mut fsm, &mut s, 1, run), Some(LoopAction::Current));
        for (raw, tick, seq, ttl, q) in [(POS, 1, 255, 10, 0.25), (NEG, 2, 0, 20, -0.25)] {
            let frame = decode_command(&raw, 8, tick * 1000, 1).unwrap();
            assert_eq!((frame.seq, frame.ttl_ms), (seq, ttl));
            assert_eq!(
                deliver(&mut fsm, &mut s, 1, frame),
                Some(LoopAction::Current)
            );
            let Cmd::SetTarget(target) = frame.cmd else {
                panic!("target required")
            };
            assert_eq!((target.d_amps, target.q_amps), (0.0, q));
            let input = sample([2048; 3], tick);
            assert_eq!(safety.evaluate_raw(input), SafetyVerdict::clear());
            let out = fast
                .step(FastInput {
                    code: input.code,
                    theta_e_rad: 0.0,
                    omega_e_rad_s: 0.0,
                    target,
                    vbus_v: 24.0,
                    inv_vbus: 1.0 / 24.0,
                    dt_s: 0.00005,
                })
                .unwrap();
            assert!(out.v_dq.q_v * q > 0.0);
            let [a, b, c] = out.duty;
            assert!(safety.validate_duty(Duty::Pwm { a, b, c }).is_ok());
        }
        let standby = decode_command(&STANDBY, 8, 3000, 1).unwrap();
        assert_eq!(
            deliver(&mut fsm, &mut s, 1, standby),
            Some(LoopAction::Coast)
        );
        assert_eq!(fsm.state(), MotorState::Idle);
        assert_eq!(poll(&mut s, fsm, 23_001), SupervisorEvent::Healthy);
    }

    #[test]
    fn only_accepted_current_session_commands_feed_run_watchdog() {
        let mut fsm = FsmRuntime::new(true);
        fsm.apply(SysEvent::SelfTestPassed).unwrap();
        let mut s = Supervisor::new(0);
        for (raw, us, action) in [
            (RUN, 0, LoopAction::Current),
            (POS, 1000, LoopAction::Current),
            (STANDBY, 2000, LoopAction::Coast),
            (RUN, 3000, LoopAction::Current),
        ] {
            assert_eq!(
                deliver(&mut fsm, &mut s, 2, decode_command(&raw, 8, us, 2).unwrap()),
                Some(action)
            );
        }
        assert!(decode_command(&POS, 7, 20_000, 2).is_err());
        let old = decode_command(&NEG, 8, 21_000, 1).unwrap();
        assert_eq!(deliver(&mut fsm, &mut s, 2, old), None);
        let busy = decode_command(&[0x22, 0, 0, 0, 0, 0, 0, 0], 8, 22_000, 2).unwrap();
        assert_eq!(deliver(&mut fsm, &mut s, 2, busy), None);
        assert_eq!(poll(&mut s, fsm, 23_000), SupervisorEvent::Healthy);
        assert_eq!(poll(&mut s, fsm, 23_001), SupervisorEvent::CommTimeout);
        let code = s.latched_fault().unwrap().fault_code();
        assert_eq!(code, FaultCode::CommTimeout);
        assert_eq!(fsm.apply(SysEvent::HwFault(code)), Ok(LoopAction::Coast));
        assert_eq!(fsm.mode(), Mode::Fault);
        assert_eq!(
            deliver(
                &mut fsm,
                &mut s,
                3,
                decode_command(&RUN, 8, 24_000, 3).unwrap()
            ),
            None
        );
        let clear = decode_command(&CLEAR, 8, 523_001, 3).unwrap();
        assert_eq!(clear.cmd, Cmd::ClearFault);
        let quiet = clear.rx_us - 23_001;
        assert!(algorithms::clear_fault_gate(code, quiet, true, true));
        assert_eq!(
            fsm.apply(SysEvent::ClearFault {
                fault_free_us: quiet
            }),
            Ok(LoopAction::Coast)
        );
        s.clear(clear.rx_us);
        assert_eq!(fsm.state(), MotorState::Idle);
        assert_eq!(
            deliver(
                &mut fsm,
                &mut s,
                4,
                decode_command(&RUN, 8, 523_002, 3).unwrap()
            ),
            None
        );
        assert_eq!(
            deliver(
                &mut fsm,
                &mut s,
                4,
                decode_command(&NEG, 8, 523_003, 4).unwrap()
            ),
            None
        );
        assert_eq!(
            deliver(
                &mut fsm,
                &mut s,
                4,
                decode_command(&RUN, 8, 523_004, 4).unwrap()
            ),
            Some(LoopAction::Current)
        );
    }

    fn sample(code: [u16; 3], tick: u32) -> RawSafetyInput {
        RawSafetyInput {
            code,
            adc_ok: true,
            window_ok: true,
            tick,
        }
    }

    #[test]
    fn latched_health_uses_live_adc_current_rails_and_kcl() {
        let mut safety = SafetySupervisor::with_boot_offset([2048.0; 3]);
        safety.trip(TripReason::AdcTimeout);
        safety.latch();
        let limit = config_policy::FAULT_CLEAR_MAX_AMPS;
        let balanced = |amps: f32| {
            let delta = (amps / hw::SOX_AMPS_PER_LSB).round() as u16;
            sample([2048 + delta, 2048 - delta, 2048], 1)
        };
        let ok = balanced(0.95);
        assert!(safety.raw_health_ok(ok, limit));
        for bad in [
            balanced(1.05),
            RawSafetyInput {
                adc_ok: false,
                ..ok
            },
            RawSafetyInput {
                window_ok: false,
                ..ok
            },
            sample([2248, 2048, 2048], 2),
            sample([2148, 1998, 2048], 3),
        ] {
            assert!(!safety.raw_health_ok(bad, limit), "{bad:?}");
        }
        for (a, b, healthy) in [
            (63, 4033, false),
            (64, 4032, true),
            (4032, 64, true),
            (4033, 63, false),
        ] {
            assert_eq!(safety.raw_health_ok(sample([a, b, 2048], 4), 5.0), healthy);
        }
        assert!(safety.raw_health_ok(ok, limit));
        assert_eq!(safety.state(), SafetyState::Latched);
        assert_eq!(safety.reason(), Some(TripReason::AdcTimeout));
    }

    #[test]
    fn rearm_checks_first_cause_and_both_interlocks() {
        for reason in [
            TripReason::Comp6Break,
            TripReason::HardFault,
            TripReason::CalInvalid,
            TripReason::AdcTimeout,
        ] {
            let mut safety = SafetySupervisor::with_boot_offset([2048.0; 3]);
            assert!(!safety.rearm_checked(true, true));
            safety.trip(reason);
            assert!(!safety.rearm_checked(true, true));
            safety.latch();
            assert!(!safety.rearm_checked(false, true));
            assert!(!safety.rearm_checked(true, false));
            assert_eq!(safety.reason(), Some(reason));
            let recoverable = reason == TripReason::AdcTimeout;
            assert_eq!(safety.rearm_checked(true, true), recoverable);
            if recoverable {
                assert_eq!(safety.state(), SafetyState::Armed);
                assert_eq!(safety.reason(), None);
            } else {
                assert_eq!(safety.state(), SafetyState::Latched);
                assert_eq!(safety.reason(), Some(reason));
            }
        }
    }
}
