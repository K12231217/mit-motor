//! Host-only 差分性质测试：安全监督锁存、标定包络与快环极值输入。
use contracts::joint::protocol_wire::modulation_to_duty_norm;
use contracts::motor::config_hw as hw;
use contracts::motor::protocol_safety::{ActiveCalibration, SafetyState, TripReason};
use contracts::motor::protocol_types::{ClampedModulation, DqTarget, Q15};
use contracts::Duty;
use foc_fast_core::motor::chain_current::MotorParams;
use foc_fast_core::motor::chain_sense::SenseParams;
use foc_fast_core::motor::chain_svpwm::space_vector_pwm;
use foc_fast_core::{FastInput, FastLoop};
use motor_safety::{CalibrationBank, RawSafetyInput, SafetySupervisor};
struct SplitMix64(u64);
impl SplitMix64 {
    fn new(seed: u64) -> Self {
        Self(seed)
    }
    fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }
    fn below(&mut self, bound: u64) -> u64 {
        if bound == 0 {
            0
        } else {
            self.next_u64() % bound
        }
    }
    fn range64(&mut self, lo: f64, hi: f64) -> f64 {
        let unit = ((self.next_u64() >> 11) as f64) * (1.0 / ((1_u64 << 53) as f64));
        lo + unit * (hi - lo)
    }
    fn three(&mut self, lo: f64, hi: f64) -> [f32; 3] {
        [
            self.range64(lo, hi) as f32,
            self.range64(lo, hi) as f32,
            self.range64(lo, hi) as f32,
        ]
    }
    fn codes(&mut self) -> [u16; 3] {
        let mut code = [0_u16; 3];
        for slot in &mut code {
            *slot = match self.below(5) {
                0 => 0,
                1 => 4_095,
                2 => 2_048,
                _ => self.below(4_096) as u16,
            };
        }
        code
    }
}
fn random_reason(rng: &mut SplitMix64) -> TripReason {
    let raw = rng.below(15) as u8;
    TripReason::from_u8(raw).unwrap_or_else(|| panic!("trip reason {raw} missing"))
}
fn random_modulation(rng: &mut SplitMix64) -> ClampedModulation {
    ClampedModulation::new_clamped(Q15::from_ratio(rng.range64(-1.2, 1.2) as f32))
}
fn random_duty(rng: &mut SplitMix64) -> Duty {
    if rng.below(5) == 0 {
        return Duty::Coast;
    }
    Duty::Pwm {
        a: random_modulation(rng),
        b: random_modulation(rng),
        c: random_modulation(rng),
    }
}
/// 独立于 `calibration_permit` 的包络真值：CRC、增益包络、`Σ gain = 3`、零位包络。
fn expected_permit(cal: &ActiveCalibration) -> bool {
    let gain_ok = cal.gain.iter().all(|gain| (0.92..=1.08).contains(gain));
    let sum = cal.gain[0] + cal.gain[1] + cal.gain[2] - 3.0;
    let offset_ok = cal
        .offset_lsb
        .iter()
        .all(|offset| (1_024.0..=3_072.0).contains(offset));
    cal.is_valid() && gain_ok && (-0.01..=0.01).contains(&sum) && offset_ok
}
fn random_calibration(rng: &mut SplitMix64) -> ActiveCalibration {
    let generation = rng.below(u64::from(u32::MAX)) as u32 + 1;
    let gain = match rng.below(5) {
        0 => {
            let (a, b) = (
                rng.range64(0.95, 1.05) as f32,
                rng.range64(0.95, 1.05) as f32,
            );
            [a, b, 3.0 - a - b]
        }
        1 => {
            let a = rng.range64(0.80, 0.91) as f32;
            [a, 1.0, 2.0 - a]
        }
        2 => {
            let (a, b) = (
                rng.range64(0.95, 1.05) as f32,
                rng.range64(0.95, 1.05) as f32,
            );
            [a, b, 3.2 - a - b]
        }
        3 => [f32::NAN, 1.0, 2.0],
        _ => [f32::INFINITY, 1.0, 2.0],
    };
    let offset = match rng.below(5) {
        0 => rng.three(1_100.0, 2_900.0),
        1 => rng.three(400.0, 1_000.0),
        2 => rng.three(3_100.0, 3_900.0),
        3 => [f32::NAN; 3],
        _ => [f32::NEG_INFINITY; 3],
    };
    let mut cal = ActiveCalibration::new(generation, gain, offset);
    if rng.below(10) == 0 {
        cal.crc ^= 1;
    }
    cal
}
#[test]
fn prop_safety_supervisor_latch_and_token_invariants() {
    let mut rng = SplitMix64::new(0x0005_AFE0_0001);
    let mut latched_runs = 0usize;
    for run in 0..2_000 {
        let mut supervisor = SafetySupervisor::with_boot_offset(rng.three(1_900.0, 2_200.0));
        let mut tick = 0_u32;
        let mut sticky = false;
        for step in 0..64 {
            match rng.below(6) {
                0 | 1 => {
                    let input = RawSafetyInput {
                        code: rng.codes(),
                        window_ok: rng.below(8) != 0,
                        adc_ok: rng.below(8) != 0,
                        tick,
                    };
                    tick = tick.wrapping_add(match rng.below(4) {
                        0 => 0,
                        1 => 2,
                        _ => 1,
                    });
                    let verdict = supervisor.evaluate_raw(input);
                    assert_eq!(verdict.state, supervisor.state());
                    if verdict.state == SafetyState::Armed {
                        assert_eq!(verdict.reason, None);
                    }
                }
                2 => {
                    let _ = supervisor.trip(random_reason(&mut rng));
                }
                3 => {
                    let _ = supervisor.latch();
                }
                4 => {
                    let before = supervisor.state();
                    let ok = supervisor.rearm();
                    assert_eq!(ok, before == SafetyState::Latched, "run {run} step {step}");
                    if ok {
                        assert_eq!(supervisor.state(), SafetyState::Armed);
                        assert_eq!(supervisor.reason(), None);
                        sticky = false;
                    } else {
                        assert_eq!(supervisor.state(), before);
                    }
                }
                _ => {}
            }
            let duty = random_duty(&mut rng);
            match supervisor.validate_duty(duty) {
                Ok(_token) => {
                    assert_eq!(supervisor.state(), SafetyState::Armed);
                    if let Duty::Pwm { a, b, c } = duty {
                        for modulation in [a, b, c] {
                            let norm = modulation_to_duty_norm(modulation);
                            assert!(norm.is_finite(), "run {run} step {step}");
                            assert!(
                                (0.0..=hw::D_MAX).contains(&norm),
                                "run {run} step {step}: duty {norm} outside [0, D_MAX]"
                            );
                        }
                    }
                }
                Err(verdict) => {
                    assert_ne!(supervisor.state(), SafetyState::Armed);
                    assert_ne!(verdict.state, SafetyState::Armed);
                }
            }
            let cal = random_calibration(&mut rng);
            let permit = supervisor.authorize_promotion(&cal);
            let state = supervisor.state();
            match state {
                SafetyState::Armed => assert_eq!(
                    permit.is_some(),
                    expected_permit(&cal),
                    "run {run} step {step}: envelope mismatch"
                ),
                _ => assert!(
                    permit.is_none(),
                    "run {run} step {step}: token while not armed"
                ),
            }
            if sticky {
                assert_eq!(state, SafetyState::Latched, "run {run} step {step}");
            }
            if state == SafetyState::Latched {
                sticky = true;
            }
        }
        if supervisor.state() == SafetyState::Latched {
            latched_runs += 1;
        }
    }
    assert!(latched_runs > 100, "latch coverage: {latched_runs}");
}
#[test]
fn prop_calibration_bank_envelope_and_byzantine_rejection() {
    let mut rng = SplitMix64::new(0x0005_AFE0_0002);
    let mut supervisor = SafetySupervisor::new();
    let bank = CalibrationBank::new();
    let (mut published, mut rejected) = (0usize, 0usize);
    for case in 0..10_000 {
        let cal = random_calibration(&mut rng);
        let permit = supervisor.authorize_promotion(&cal);
        assert_eq!(
            permit.is_some(),
            expected_permit(&cal),
            "case {case}: {cal:?}"
        );
        let Some(permit) = permit else {
            rejected += 1;
            continue;
        };
        assert!(bank.publish(cal, permit));
        let Some(readback) = bank.snapshot() else {
            panic!("case {case}: published but snapshot is empty");
        };
        assert_eq!(readback.generation, cal.generation);
        assert_eq!(readback.gain, cal.gain);
        assert_eq!(readback.offset_lsb, cal.offset_lsb);
        assert!(readback.is_valid());
        let mut tampered = cal;
        tampered.generation = cal.generation.wrapping_add(1);
        let Some(stale) = supervisor.authorize_promotion(&cal) else {
            panic!("case {case}: valid calibration refused");
        };
        assert!(!bank.publish(tampered, stale));
        assert_eq!(
            bank.snapshot().map(|active| active.generation),
            Some(cal.generation)
        );
        published += 1;
    }
    assert!(published > 150, "published={published}");
    assert!(rejected > 500, "rejected={rejected}");
    let mut latched = SafetySupervisor::new();
    let _ = latched.trip(TripReason::CalInvalid);
    let _ = latched.trip(TripReason::CalInvalid);
    assert_eq!(latched.state(), SafetyState::Latched);
    let valid = ActiveCalibration::new(7, [0.98, 1.01, 1.01], [2_048.0; 3]);
    assert!(latched.authorize_promotion(&valid).is_none());
}
fn random_f32(rng: &mut SplitMix64) -> f32 {
    match rng.below(8) {
        0 => f32::NAN,
        1 => f32::INFINITY,
        2 => f32::NEG_INFINITY,
        3 => f32::MAX,
        4 => f32::MIN,
        _ => rng.range64(-1e6, 1e6) as f32,
    }
}
#[test]
fn prop_fast_loop_extreme_inputs_never_panic_or_exceed_d_max() {
    let mut rng = SplitMix64::new(0x0005_AFE0_0003);
    let motor = MotorParams {
        r_ohm: 0.45,
        ld_h: 2.2e-4,
        lq_h: 2.5e-4,
        flux_wb: 0.012,
    };
    let Some(mut fast) = FastLoop::new(SenseParams::nominal(), motor, 1_000.0) else {
        panic!("nominal fast loop rejected");
    };
    let mut gate = SafetySupervisor::new();
    let (mut outputs, mut rejects) = (0usize, 0usize);
    let [a, b, c] = space_vector_pwm(20.0, 0.0);
    for modulation in [a, b, c] {
        let norm = modulation_to_duty_norm(modulation);
        assert!(
            (1.0 - hw::D_MAX..=hw::D_MAX).contains(&norm),
            "overmodulation rail duty {norm} outside [1 - D_MAX, D_MAX]"
        );
    }
    assert!(gate.validate_duty(Duty::Pwm { a, b, c }).is_ok());
    assert_eq!(gate.state(), SafetyState::Armed);
    assert_eq!(gate.reason(), None);
    for case in 0..20_000 {
        let (code, theta, omega, t_d, t_q, vbus, inv_vbus, dt) = if rng.below(2) == 0 {
            let vbus = random_f32(&mut rng);
            let inv_vbus = if vbus.is_finite() && vbus != 0.0 {
                1.0 / vbus
            } else {
                random_f32(&mut rng)
            };
            (
                rng.codes(),
                random_f32(&mut rng),
                random_f32(&mut rng),
                random_f32(&mut rng),
                random_f32(&mut rng),
                vbus,
                inv_vbus,
                random_f32(&mut rng),
            )
        } else {
            let vbus = rng.range64(6.0, 48.0) as f32;
            (
                rng.codes(),
                rng.range64(
                    -1_000.0 * core::f64::consts::TAU,
                    1_000.0 * core::f64::consts::TAU,
                ) as f32,
                rng.range64(-1e5, 1e5) as f32,
                rng.range64(-40.0, 40.0) as f32,
                rng.range64(-40.0, 40.0) as f32,
                vbus,
                1.0 / vbus,
                rng.range64(1e-6, 1e-3) as f32,
            )
        };
        let input = FastInput {
            code,
            theta_e_rad: theta,
            omega_e_rad_s: omega,
            target: DqTarget {
                d_amps: t_d,
                q_amps: t_q,
            },
            vbus_v: vbus,
            inv_vbus,
            dt_s: dt,
        };
        match fast.step(input) {
            Some(out) => {
                outputs += 1;
                for modulation in out.duty {
                    let norm = modulation_to_duty_norm(modulation);
                    assert!(norm.is_finite(), "case {case}: non-finite duty");
                    assert!(
                        (1.0 - hw::D_MAX..=hw::D_MAX).contains(&norm),
                        "case {case}: duty {norm} outside [1 - D_MAX, D_MAX]"
                    );
                }
                assert!(out.i_dq.d_amps.is_finite() && out.i_dq.q_amps.is_finite());
                assert!(out.v_dq.d_v.is_finite() && out.v_dq.q_v.is_finite());
                let [duty_a, duty_b, duty_c] = out.duty;
                assert!(
                    gate.validate_duty(Duty::Pwm {
                        a: duty_a,
                        b: duty_b,
                        c: duty_c,
                    })
                    .is_ok(),
                    "case {case}: fast-loop duty tripped the safety gate"
                );
                assert_eq!(gate.state(), SafetyState::Armed);
                assert_eq!(gate.reason(), None);
            }
            None => rejects += 1,
        }
    }
    assert!(outputs > 1_000, "outputs={outputs}");
    assert!(rejects > 1_000, "rejects={rejects}");
}
