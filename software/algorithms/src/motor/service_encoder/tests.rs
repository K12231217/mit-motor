use super::frame::crc6;
use super::*;
use crate::motor::config_policy as policy;
use contracts::motor::config_hw as hw;

fn bytes_of(word: u32) -> [u8; 3] {
    let [_, hi, mid, lo] = word.to_be_bytes();
    [hi, mid, lo]
}

fn encode(angle_raw: u16, mag: u8) -> [u8; 3] {
    let payload = (u32::from(angle_raw) << hw::ENC_MAG_BITS) | u32::from(mag & 0x0F);
    let word = (payload << hw::ENC_CRC_BITS) | u32::from(crc6(payload));
    bytes_of(word)
}

fn broken_frame() -> [u8; 3] {
    bytes_of(0x00FA_781B ^ 1)
}

fn parsed(raw: [u8; 3]) -> Frame {
    parse(raw).unwrap_or_else(|_| panic!("frame must pass CRC"))
}

fn new_monitor() -> EncoderMonitor {
    EncoderMonitor::new(EncoderParams::default())
}

#[test]
fn known_frame_parses_to_frozen_fields() {
    let word = 0x00FA_781B;
    assert_eq!(crc6(word >> hw::ENC_CRC_BITS), 0x1B);
    let frame = parsed(bytes_of(word));
    assert_eq!(frame.angle_raw, 16_030);
    assert_eq!(frame.mag, 0);
    assert_eq!(frame.crc, 0x1B);
    assert_eq!(frame.field_code(), 0);
    assert!(!frame.is_locked());
    let expected = 16_030.0 * core::f32::consts::TAU / f32::from(hw::ENC_COUNTS_PER_REV);
    assert!((angle_rad(frame.angle_raw) - expected).abs() < 1e-6);
}

#[test]
fn all_zero_frame_is_a_legal_frame() {
    assert_eq!(crc6(0), 0);
    let frame = parsed([0, 0, 0]);
    assert_eq!(frame.angle_raw, 0);
    assert_eq!(frame.mag, 0);
    assert_eq!(frame.crc, 0);
}

#[test]
fn every_single_bit_flip_is_rejected() {
    let word = 0x00FA_781Bu32;
    for pos in 0..u32::from(hw::ENC_FRAME_BITS) {
        assert_eq!(
            parse(bytes_of(word ^ (1u32 << pos))),
            Err(FrameError::Crc),
            "bit {pos}"
        );
    }
}

#[test]
fn mag_lock_bit_is_a_hard_failure() {
    let raw = encode(16_030, 0b1000);
    assert!(parsed(raw).is_locked());
    let mut monitor = new_monitor();
    assert_eq!(monitor.update(raw).health, Health::Rejected(Fault::MagLock));
    assert_eq!(monitor.update(raw).health, Health::Latched(Fault::MagLock));
    assert!(monitor.is_latched());
    assert_eq!(monitor.latched_fault(), Some(Fault::MagLock));
}

#[test]
fn zero_frame_after_nonzero_angle_fails_but_startup_zero_does_not() {
    let mut startup = new_monitor();
    for i in 0..40 {
        let out = startup.update([0, 0, 0]);
        assert_eq!(out.health, Health::Ok, "startup zero {i}");
        assert_eq!(out.theta_rad, 0.0);
    }
    assert!(!startup.is_latched());
    let mut monitor = new_monitor();
    assert_eq!(monitor.update(encode(16_030, 0)).health, Health::Ok);
    let first = monitor.update([0, 0, 0]);
    assert!(first.health.is_hard_failure());
    assert!(!first.health.is_latched());
    assert!(monitor.update([0, 0, 0]).health.is_latched());
}

#[test]
fn zero_run_guard_catches_stuck_low_miso_near_wrap() {
    let mut monitor = new_monitor();
    assert_eq!(monitor.update(encode(16_380, 0)).health, Health::Ok);
    for i in 0..7 {
        assert_eq!(
            monitor.update([0, 0, 0]).health,
            Health::Ok,
            "wrap zero {i}"
        );
    }
    assert_eq!(
        monitor.update([0, 0, 0]).health,
        Health::Rejected(Fault::ZeroFrame)
    );
    assert_eq!(
        monitor.update([0, 0, 0]).health,
        Health::Latched(Fault::ZeroFrame)
    );
}

#[test]
fn jump_over_limit_rejects_then_latches() {
    let mut monitor = new_monitor();
    assert_eq!(monitor.update(encode(1_000, 0)).health, Health::Ok);
    let jumped = encode(6_000, 0);
    let first = monitor.update(jumped);
    assert_eq!(first.health, Health::Rejected(Fault::Jump));
    assert!(!first.health.is_latched());
    assert!((first.theta_rad - angle_rad(1_000)).abs() < 1e-6);
    assert_eq!(monitor.update(jumped).health, Health::Latched(Fault::Jump));
}

#[test]
fn wrap_around_pi_is_not_a_jump() {
    let mut forward = new_monitor();
    assert_eq!(forward.update(encode(16_383, 0)).health, Health::Ok);
    assert_eq!(forward.update(encode(0, 0)).health, Health::Ok);
    let mut backward = new_monitor();
    assert_eq!(backward.update(encode(0, 0)).health, Health::Ok);
    assert_eq!(backward.update(encode(16_383, 0)).health, Health::Ok);
}

#[test]
fn weak_field_is_reported_but_not_rejected_until_persistent() {
    let weak = encode(1_000, 0b0010);
    let mut monitor = new_monitor();
    for i in 0..19 {
        let out = monitor.update(weak);
        assert_eq!(out.health, Health::MagWarn { code: 2 }, "frame {i}");
        assert!((out.theta_rad - angle_rad(1_000)).abs() < 1e-6);
    }
    assert_eq!(
        monitor.update(weak).health,
        Health::Rejected(Fault::MagStuck)
    );
    assert_eq!(
        monitor.update(weak).health,
        Health::Latched(Fault::MagStuck)
    );
}

#[test]
fn clean_frame_resets_magnetic_warning_streak() {
    let weak = encode(1_000, 0b0010);
    let clean = encode(1_000, 0);
    let mut monitor = new_monitor();
    for i in 0..10 {
        assert_eq!(
            monitor.update(weak).health,
            Health::MagWarn { code: 2 },
            "warm-up {i}"
        );
    }
    assert_eq!(monitor.update(clean).health, Health::Ok);
    for j in 0..19 {
        assert_eq!(
            monitor.update(weak).health,
            Health::MagWarn { code: 2 },
            "after reset {j}"
        );
    }
    assert_eq!(
        monitor.update(weak).health,
        Health::Rejected(Fault::MagStuck)
    );
}

#[test]
fn jump_limit_matches_policy_mirror() {
    assert_eq!(policy::ENC_MECH_RPM_MAX, 320.0);
    assert_eq!(policy::ENC_CTRL_PERIOD_US, 500);
    assert_eq!(policy::B_MAX_LSB, 48);
    assert_eq!(
        jump_limit_lsb(policy::ENC_MECH_RPM_MAX, policy::ENC_CTRL_PERIOD_US),
        policy::B_MAX_LSB
    );
    assert_eq!(EncoderParams::default().jump_limit_lsb, policy::B_MAX_LSB);
}

#[test]
fn single_crc_glitch_does_not_latch() {
    let b = EncoderParams::default().jump_limit_lsb;
    let mut monitor = new_monitor();
    assert_eq!(monitor.update(encode(1_000, 0)).health, Health::Ok);
    assert_eq!(
        monitor.update(broken_frame()).health,
        Health::Rejected(Fault::Crc)
    );
    assert!(!monitor.is_latched());
    assert_eq!(monitor.missed_frames(), 1);
    let out = monitor.update(encode(1_000 + 2 * b - 1, 0));
    assert_eq!(out.health, Health::Ok);
    assert_eq!(monitor.missed_frames(), 0);
}

#[test]
fn allowance_grows_with_missed_frames() {
    let b = EncoderParams::default().jump_limit_lsb;
    let mut monitor = new_monitor();
    assert_eq!(monitor.update(encode(2_000, 0)).health, Health::Ok);
    for i in 0..policy::ENC_MAX_MISS {
        assert_eq!(
            monitor.update(broken_frame()).health,
            Health::Rejected(Fault::Crc),
            "miss {i}"
        );
    }
    assert_eq!(monitor.missed_frames(), policy::ENC_MAX_MISS);
    let out = monitor.update(encode(2_000 + 2 * b - 1, 0));
    assert_eq!(out.health, Health::Ok);
    assert_eq!(monitor.missed_frames(), 0);
    let mut strict = new_monitor();
    assert_eq!(strict.update(encode(2_000, 0)).health, Health::Ok);
    assert_eq!(
        strict.update(broken_frame()).health,
        Health::Rejected(Fault::Crc)
    );
    let out = strict.update(encode(2_000 + 2 * b + 1, 0));
    assert_eq!(out.health, Health::Latched(Fault::Jump));
}

#[test]
fn too_many_missed_latches() {
    let mut monitor = new_monitor();
    assert_eq!(monitor.update(encode(3_000, 0)).health, Health::Ok);
    for i in 0..policy::ENC_MAX_MISS {
        let out = monitor.update(broken_frame());
        assert_eq!(out.health, Health::Rejected(Fault::Crc), "miss {i}");
        assert!(!out.health.is_latched());
    }
    assert_eq!(
        monitor.update(broken_frame()).health,
        Health::Latched(Fault::Crc)
    );
    assert_eq!(monitor.missed_frames(), policy::ENC_MAX_MISS + 1);
    assert_eq!(
        monitor.update(encode(3_000, 0)).health,
        Health::Latched(Fault::Crc)
    );
}

#[test]
fn jump_beyond_scaled_bound_latches() {
    let b = EncoderParams::default().jump_limit_lsb;
    let mut monitor = new_monitor();
    assert_eq!(monitor.update(encode(4_000, 0)).health, Health::Ok);
    assert_eq!(
        monitor.update(encode(4_000 + 8 * b, 0)).health,
        Health::Rejected(Fault::Jump)
    );
    assert_eq!(monitor.missed_frames(), 1);
    let displacement = b * 5 / 2;
    assert_eq!(
        monitor.update(encode(4_000 + displacement, 0)).health,
        Health::Latched(Fault::Jump)
    );
}

#[test]
fn crc6_table_matches_bitwise_over_all_payloads() {
    for payload in 0..(1u32 << 18) {
        let word = (payload << hw::ENC_CRC_BITS) | u32::from(crc6(payload));
        let [_, hi, mid, lo] = word.to_be_bytes();
        assert!(parse([hi, mid, lo]).is_ok(), "payload = {payload}");
        let [_, hi, mid, lo] = (word ^ (1 << 5)).to_be_bytes();
        assert!(parse([hi, mid, lo]).is_err(), "payload = {payload}");
    }
}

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
}

fn crc6_reference(payload: u32) -> u8 {
    let poly = u32::from(hw::ENC_CRC_POLY);
    let shift = u32::from(hw::ENC_CRC_BITS);
    let bits = u32::from(hw::ENC_FRAME_BITS);
    let mut reg = (payload & ((1 << bits) - 1)) << shift;
    let mut i = bits;
    while i > shift {
        i -= 1;
        if (reg >> i) & 1 != 0 {
            reg ^= poly << (i - shift);
        }
    }
    (reg & ((1 << shift) - 1)) as u8
}

fn flip_frame_bit(rng: &mut SplitMix64, angle: u16, mag: u8) -> [u8; 3] {
    let [hi, mid, lo] = encode(angle, mag);
    let word = (u32::from(hi) << 16) | (u32::from(mid) << 8) | u32::from(lo);
    let bit = rng.below(u64::from(hw::ENC_FRAME_BITS)) as u32;
    bytes_of(word ^ (1_u32 << bit))
}

#[test]
fn prop_random_24bit_frames_100k() {
    let mut rng = SplitMix64::new(0x00E4_1CE0_0001);
    let frame_mask = (1_u64 << hw::ENC_FRAME_BITS) - 1;
    let payload_bits = hw::ENC_FRAME_BITS - hw::ENC_CRC_BITS;
    let payload_mask = (1_u64 << payload_bits) - 1;
    let crc_mask = (1_u32 << hw::ENC_CRC_BITS) - 1;
    let mut accepted = 0usize;
    let mut rejected = 0usize;
    for case in 0..100_000u32 {
        let word = if rng.below(5) == 0 {
            (rng.next_u64() & frame_mask) as u32
        } else {
            let payload = (rng.next_u64() & payload_mask) as u32;
            (payload << hw::ENC_CRC_BITS) | u32::from(crc6_reference(payload))
        };
        let crc_field = (word & crc_mask) as u8;
        let crc_ok = crc6_reference(word >> hw::ENC_CRC_BITS) == crc_field;
        match parse(bytes_of(word)) {
            Ok(frame) => {
                accepted += 1;
                assert!(crc_ok, "case {case}: accepted a frame with a bad CRC");
                assert_eq!(
                    frame.angle_raw,
                    (word >> (hw::ENC_MAG_BITS + hw::ENC_CRC_BITS)) as u16
                );
                assert!(frame.angle_raw < hw::ENC_COUNTS_PER_REV);
                assert_eq!(frame.mag, ((word >> hw::ENC_CRC_BITS) & 0x0F) as u8);
                assert_eq!(frame.crc, crc_field);
                assert_eq!(frame.field_code(), frame.mag & 0b11);
                assert_eq!(frame.is_locked(), frame.mag & 0b1000 != 0);
            }
            Err(FrameError::Crc) => {
                rejected += 1;
                assert!(!crc_ok, "case {case}: rejected a frame with a good CRC");
            }
        }
    }
    assert!(accepted > 50_000, "accepted={accepted}");
    assert!(rejected > 5_000, "rejected={rejected}");
}

#[test]
fn prop_encoder_monitor_smooth_and_adversarial_trajectories() {
    let mut rng = SplitMix64::new(0x00E4_1CE0_0002);
    let params = EncoderParams::default();
    let jump = u64::from(params.jump_limit_lsb);
    let counts = u64::from(hw::ENC_COUNTS_PER_REV);
    let tau = core::f32::consts::TAU;
    let mut latched_runs = 0usize;
    let mut smooth_steps = 0usize;
    for run in 0..64 {
        let mut monitor = EncoderMonitor::new(params);
        let mut angle = rng.below(counts);
        for step in 0..200 {
            let delta = rng.below(jump + 1);
            angle = if rng.below(2) == 0 {
                (angle + delta) % counts
            } else {
                (angle + counts - delta) % counts
            };
            let out = monitor.update(encode(angle as u16, 0));
            assert_eq!(
                out.health,
                Health::Ok,
                "run {run} step {step} angle {angle}"
            );
            assert!(!monitor.is_latched());
            assert!(out.theta_rad.is_finite());
            assert!((0.0..tau).contains(&out.theta_rad), "run {run} step {step}");
            smooth_steps += 1;
        }
        let mut latched: Option<Fault> = None;
        let mut frozen = 0.0_f32;
        for step in 0..400 {
            let raw = match rng.below(4) {
                0 => flip_frame_bit(&mut rng, angle as u16, 0),
                1 => [0, 0, 0],
                2 => encode(angle as u16, 0b1000),
                _ => encode(((angle + counts / 2) % counts) as u16, 0),
            };
            let out = monitor.update(raw);
            match latched {
                Some(reason) => {
                    assert_eq!(
                        out.health,
                        Health::Latched(reason),
                        "run {run} step {step}: latch must be sticky"
                    );
                    assert_eq!(out.theta_rad, frozen, "run {run} step {step}: angle frozen");
                    assert_eq!(monitor.latched_fault(), Some(reason));
                }
                None => match out.health {
                    Health::Latched(reason) => {
                        latched = Some(reason);
                        frozen = out.theta_rad;
                        assert!(out.theta_rad.is_finite());
                        assert_eq!(monitor.latched_fault(), Some(reason));
                    }
                    other => {
                        assert!(!other.is_latched());
                        assert!(!monitor.is_latched());
                        assert!(out.theta_rad.is_finite());
                    }
                },
            }
        }
        if latched.is_some() {
            latched_runs += 1;
            monitor.reset();
            assert!(!monitor.is_latched());
            assert_eq!(monitor.latched_fault(), None);
            assert_eq!(monitor.update(encode(1_000, 0)).health, Health::Ok);
        }
    }
    assert_eq!(smooth_steps, 64 * 200);
    assert!(latched_runs > 40, "latch coverage: {latched_runs}");
}

#[test]
fn cadence_counterexample() {
    let fast = EncoderParams::new(1028.0, 50);
    let slow = EncoderParams::new(1028.0, 1000);
    assert_eq!((fast.jump_limit_lsb, slow.jump_limit_lsb), (19, 285));
    let mut fast_monitor = EncoderMonitor::new(fast);
    let mut slow_monitor = EncoderMonitor::new(slow);
    for (raw, expected) in [
        (1000, Health::Ok),
        (1055, Health::Rejected(Fault::Jump)),
        (1110, Health::Latched(Fault::Jump)),
    ] {
        let bytes = encode(raw, 0);
        let fast = fast_monitor.update(bytes);
        assert_eq!(fast.health, expected);
        assert_eq!(fast.theta_rad, angle_rad(1000));
        let slow = slow_monitor.update(bytes);
        assert_eq!(slow.health, Health::Ok);
        assert_eq!(slow.theta_rad, angle_rad(raw));
    }
    for (delta, expected) in [(19, Health::Ok), (20, Health::Rejected(Fault::Jump))] {
        let mut monitor = EncoderMonitor::new(fast);
        assert_eq!(monitor.update(encode(1000, 0)).health, Health::Ok);
        assert_eq!(monitor.update(encode(1000 + delta, 0)).health, expected);
    }
    for (rpm, expected) in [(320, Health::Ok), (400, Health::Rejected(Fault::Jump))] {
        let mut monitor = new_monitor();
        assert_eq!(monitor.update(encode(1000, 0)).health, Health::Ok);
        let raw = phase_lsb(1000, rpm, 500);
        assert_eq!(monitor.update(encode(raw, 0)).health, expected);
    }
}

fn phase_lsb(init: i64, rpm: i64, t_us: i64) -> u16 {
    let delta = (rpm * 16_384 * t_us).div_euclid(60_000_000);
    (init + delta).rem_euclid(16_384) as u16
}

#[test]
fn rated_speed_wraps_in_both_directions_for_40_frames() {
    for (init, rpm) in [(16_383, 320), (0, -320)] {
        let mut monitor = new_monitor();
        assert_eq!(monitor.update(encode(init as u16, 0)).health, Health::Ok);
        for frame in 1..=40 {
            let raw = phase_lsb(init, rpm, frame * 500);
            let out = monitor.update(encode(raw, 0));
            assert_eq!(out.health, Health::Ok, "rpm={rpm} frame={frame}");
            let theta = f64::from(raw) * core::f64::consts::TAU / 16_384.0;
            assert!((f64::from(out.theta_rad) - theta).abs() < 1e-6);
        }
    }
}

#[test]
fn jump_boundaries_across_wrap_with_and_without_one_miss() {
    for (miss, delta, expected) in [
        (false, 48, Health::Ok),
        (false, 49, Health::Rejected(Fault::Jump)),
        (true, 96, Health::Ok),
        (true, 97, Health::Latched(Fault::Jump)),
    ] {
        for (start, end) in [(16_383, delta - 1), (0, 16_384 - delta)] {
            let mut monitor = new_monitor();
            assert_eq!(monitor.update(encode(start, 0)).health, Health::Ok);
            if miss {
                assert_eq!(
                    monitor.transport_miss().health,
                    Health::Rejected(Fault::Crc)
                );
            }
            assert_eq!(monitor.update(encode(end, 0)).health, expected);
            assert_eq!(monitor.is_latched(), expected.is_latched());
            if expected == Health::Ok {
                assert_eq!(monitor.missed_frames(), 0);
            }
        }
    }
}

#[test]
fn transport_miss_preserves_latched_jump() {
    let mut monitor = new_monitor();
    assert_eq!(monitor.update(encode(1000, 0)).health, Health::Ok);
    let rejected = monitor.update(encode(1049, 0));
    assert_eq!(rejected.health, Health::Rejected(Fault::Jump));
    let frozen = monitor.update(encode(1097, 0));
    assert_eq!(frozen.health, Health::Latched(Fault::Jump));
    for _ in 0..3 {
        assert_eq!(monitor.transport_miss(), frozen);
        assert_eq!(monitor.latched_fault(), Some(Fault::Jump));
        assert_eq!(monitor.missed_frames(), 2);
    }
}

#[test]
fn electrical_travel_at_rated_speed_and_recovery_limit() {
    assert_eq!(policy::POLE_PAIRS, 14);
    assert_eq!(hw::ENC_COUNTS_PER_REV, 16_384);
    assert_eq!(policy::ENC_MAX_MISS, 1);
    assert_eq!(policy::ENC_EXTRAP_MAX_US, 1_000);
    assert_eq!(policy::THETA_E_MAX_DEG, 30);
    let degrees_per_rev = 360.0 * f64::from(policy::POLE_PAIRS);
    let seconds = f64::from(policy::ENC_EXTRAP_MAX_US) / 1_000_000.0;
    let rated_deg = f64::from(policy::ENC_MECH_RPM_MAX) / 60.0 * seconds * degrees_per_rev;
    let counts = (f64::from(policy::ENC_MAX_MISS) + 1.0) * f64::from(policy::B_MAX_LSB);
    let limit_deg = counts * degrees_per_rev / 16_384.0;
    assert!((rated_deg - 26.88).abs() < 1e-12);
    assert_eq!(limit_deg, 29.53125);
    for degrees in [rated_deg, limit_deg] {
        assert!(degrees <= 30.0);
        assert!(degrees < 180.0);
    }
}
