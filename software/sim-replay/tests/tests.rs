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
