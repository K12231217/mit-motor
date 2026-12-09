//! MT6701 帧解析与接受判据机的 host 测试。

use super::frame::crc6;
use super::*;
use crate::motor::config_policy as policy;
use contracts::joint::config_budget as budget;
use contracts::motor::config_hw as hw;

/// 24 bit 字 → 三个 MSB 先出的字节（高 8 bit 恒为 0）。
fn bytes_of(word: u32) -> [u8; 3] {
    let [_, hi, mid, lo] = word.to_be_bytes();
    [hi, mid, lo]
}

/// 构造合法帧：14 bit 角 + 4 bit Mg + 6 bit CRC。
fn encode(angle_raw: u16, mag: u8) -> [u8; 3] {
    let payload = (u32::from(angle_raw) << hw::ENC_MAG_BITS) | u32::from(mag & 0x0F);
    let word = (payload << hw::ENC_CRC_BITS) | u32::from(crc6(payload));
    bytes_of(word)
}

/// 单个 CRC 位翻转的坏帧（payload 合法但帧尾错）。
fn broken_frame() -> [u8; 3] {
    bytes_of(0x00FA_781B ^ 1)
}

#[test]
fn known_frame_parses_to_frozen_fields() {
    // 一手手册样例帧：θ=16030、Mg=0、CRC=0x1B。
    let word = 0x00FA_781B;
    assert_eq!(crc6(word >> hw::ENC_CRC_BITS), 0x1B);

    let raw = bytes_of(word);
    let frame = match parse(raw) {
        Ok(frame) => frame,
        Err(_) => panic!("样例帧必须通过 CRC"),
    };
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
    // 0x000000：θ=0、Mg=0、CRC=0，CRC 必须通过（盲区由判据机护栏负责）。
    assert_eq!(crc6(0), 0);
    let frame = match parse([0, 0, 0]) {
        Ok(frame) => frame,
        Err(_) => panic!("全 0 帧是合法帧"),
    };
    assert_eq!(frame.angle_raw, 0);
    assert_eq!(frame.mag, 0);
    assert_eq!(frame.crc, 0);
}

#[test]
fn every_single_bit_flip_is_rejected() {
    // 24 个位置逐一翻转（角度 14 bit、Mg 4 bit、CRC 6 bit 全覆盖）。
    let word = 0x00FA_781Bu32;
    let mut pos = 0;
    while pos < u32::from(hw::ENC_FRAME_BITS) {
        let flipped = word ^ (1u32 << pos);
        assert_eq!(parse(bytes_of(flipped)), Err(FrameError::Crc), "bit {pos}");
        pos += 1;
    }
}

#[test]
fn mag_lock_bit_is_a_hard_failure() {
    let raw = encode(16_030, 0b1000);
    let frame = match parse(raw) {
        Ok(frame) => frame,
        Err(_) => panic!("构造的帧必须通过 CRC"),
    };
    assert!(frame.is_locked());

    let mut monitor = EncoderMonitor::new(EncoderParams::default());
    assert_eq!(monitor.update(raw).health, Health::Rejected(Fault::MagLock));
    assert_eq!(monitor.update(raw).health, Health::Latched(Fault::MagLock));
    assert!(monitor.is_latched());
    assert_eq!(monitor.latched_fault(), Some(Fault::MagLock));
}

#[test]
fn zero_frame_after_nonzero_angle_fails_but_startup_zero_does_not() {
    // 冷启动就是 0：合法帧，连续 40 帧也不误报（此前没有非 0 角）。
    let mut startup = EncoderMonitor::new(EncoderParams::default());
    let mut i = 0;
    while i < 40 {
        let out = startup.update([0, 0, 0]);
        assert_eq!(out.health, Health::Ok, "startup zero {i}");
        assert_eq!(out.theta_rad, 0.0);
        i += 1;
    }
    assert!(!startup.is_latched());

    // 上一接受角非 0：全 0 帧进入硬失败（这里是跳变判据先抓；回绕护栏另有测试）。
    let mut monitor = EncoderMonitor::new(EncoderParams::default());
    assert_eq!(monitor.update(encode(16_030, 0)).health, Health::Ok);
    let first = monitor.update([0, 0, 0]);
    assert!(first.health.is_hard_failure());
    assert!(!first.health.is_latched());
    // 连续 2 帧锁存。
    assert!(monitor.update([0, 0, 0]).health.is_latched());
}

#[test]
fn zero_run_guard_catches_stuck_low_miso_near_wrap() {
    // 16380 → 0 是合法回绕（Δ=4），前 7 帧全 0 都能通过跳变判据；
    // 第 8 帧由全 0 计数抓出，这正是 MISO 恒低盲区的护栏。
    let mut monitor = EncoderMonitor::new(EncoderParams::default());
    assert_eq!(monitor.update(encode(16_380, 0)).health, Health::Ok);
    let mut i = 0;
    while i < 7 {
        assert_eq!(
            monitor.update([0, 0, 0]).health,
            Health::Ok,
            "wrap zero {i}"
        );
        i += 1;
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
    let mut monitor = EncoderMonitor::new(EncoderParams::default());
    assert_eq!(monitor.update(encode(1_000, 0)).health, Health::Ok);

    let jumped = encode(6_000, 0);
    let first = monitor.update(jumped);
    assert_eq!(first.health, Health::Rejected(Fault::Jump));
    assert!(!first.health.is_latched());
    // 失败时不更新基准：输出保持上一接受角，控制环不会看到假跳变。
    assert!((first.theta_rad - angle_rad(1_000)).abs() < 1e-6);

    assert_eq!(monitor.update(jumped).health, Health::Latched(Fault::Jump));
}

#[test]
fn wrap_around_pi_is_not_a_jump() {
    let mut forward = EncoderMonitor::new(EncoderParams::default());
    assert_eq!(forward.update(encode(16_383, 0)).health, Health::Ok);
    assert_eq!(forward.update(encode(0, 0)).health, Health::Ok);

    let mut backward = EncoderMonitor::new(EncoderParams::default());
    assert_eq!(backward.update(encode(0, 0)).health, Health::Ok);
    assert_eq!(backward.update(encode(16_383, 0)).health, Health::Ok);
}

#[test]
fn weak_field_is_reported_but_not_rejected_until_persistent() {
    // Mg[1:0] = 2（磁场过弱）：不拒帧，健康度上报；连续 20 帧升级为硬失败。
    let weak = encode(1_000, 0b0010);
    let mut monitor = EncoderMonitor::new(EncoderParams::default());
    let mut i = 0;
    while i < 19 {
        let out = monitor.update(weak);
        assert_eq!(out.health, Health::MagWarn { code: 2 }, "frame {i}");
        assert!((out.theta_rad - angle_rad(1_000)).abs() < 1e-6);
        i += 1;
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
    let mut monitor = EncoderMonitor::new(EncoderParams::default());

    let mut i = 0;
    while i < 10 {
        assert_eq!(
            monitor.update(weak).health,
            Health::MagWarn { code: 2 },
            "warm-up {i}"
        );
        i += 1;
    }
    assert_eq!(monitor.update(clean).health, Health::Ok);

    // 重置后的 19 帧告警仍在软告警区间（连续计数确实被清零）。
    let mut j = 0;
    while j < 19 {
        assert_eq!(
            monitor.update(weak).health,
            Health::MagWarn { code: 2 },
            "after reset {j}"
        );
        j += 1;
    }
    assert_eq!(
        monitor.update(weak).health,
        Health::Rejected(Fault::MagStuck)
    );
}

#[test]
fn jump_limit_matches_policy_mirror() {
    // `policy::B_MAX_LSB` 是同一算式的 const 手算镜像（f32 版本不能进 const），
    // 跳变盲区的断言依赖它，所以这里钉住两者相等。
    assert_eq!(
        jump_limit_lsb(policy::ENC_MECH_RPM_MAX, budget::ISR_PERIOD_US),
        policy::B_MAX_LSB
    );
    assert_eq!(EncoderParams::default().jump_limit_lsb, policy::B_MAX_LSB);
}

#[test]
fn single_crc_glitch_does_not_latch() {
    let b = EncoderParams::default().jump_limit_lsb;
    let mut monitor = EncoderMonitor::new(EncoderParams::default());
    assert_eq!(monitor.update(encode(1_000, 0)).health, Health::Ok);

    // 一帧 CRC 错：只算丢失，不锁存。
    assert_eq!(
        monitor.update(broken_frame()).health,
        Health::Rejected(Fault::Crc)
    );
    assert!(!monitor.is_latched());
    assert_eq!(monitor.missed_frames(), 1);

    // 下一帧位移落在 2B 内：接受，丢失计数归零（一次抖动不升级为停机）。
    let out = monitor.update(encode(1_000 + 2 * b - 1, 0));
    assert_eq!(out.health, Health::Ok);
    assert_eq!(monitor.missed_frames(), 0);
}

#[test]
fn allowance_grows_with_missed_frames() {
    let b = EncoderParams::default().jump_limit_lsb;
    let mut monitor = EncoderMonitor::new(EncoderParams::default());
    assert_eq!(monitor.update(encode(2_000, 0)).health, Health::Ok);

    // 盲推窗口 = MAX_BLIND_US / ISR_PERIOD_US = 1 拍：先丢一帧。
    let mut i = 0;
    while i < policy::ENC_MAX_MISS {
        assert_eq!(
            monitor.update(broken_frame()).health,
            Health::Rejected(Fault::Crc),
            "miss {i}"
        );
        i += 1;
    }
    assert_eq!(monitor.missed_frames(), policy::ENC_MAX_MISS);

    // missed = 1 ⇒ allow = 2B；2B 内的位移必须接受，而不是误判跳变。
    let out = monitor.update(encode(2_000 + 2 * b - 1, 0));
    assert_eq!(out.health, Health::Ok);
    assert_eq!(monitor.missed_frames(), 0);

    // 放宽是按丢失拍数线性给的，不会多给：同样一次丢失后位移 2B+1 必须拒，
    // 且这一次失败把 missed 推到 max_miss 之上，直接锁存。
    let mut strict = EncoderMonitor::new(EncoderParams::default());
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
    let mut monitor = EncoderMonitor::new(EncoderParams::default());
    assert_eq!(monitor.update(encode(3_000, 0)).health, Health::Ok);

    let mut i = 0;
    while i < policy::ENC_MAX_MISS {
        let out = monitor.update(broken_frame());
        assert_eq!(out.health, Health::Rejected(Fault::Crc), "miss {i}");
        assert!(!out.health.is_latched());
        i += 1;
    }
    // MAX_MISS + 1 帧：丢失窗口耗尽，直接锁存。
    assert_eq!(
        monitor.update(broken_frame()).health,
        Health::Latched(Fault::Crc)
    );
    assert_eq!(monitor.missed_frames(), policy::ENC_MAX_MISS + 1);
    // 锁存后即使来好帧也不接受（只能显式 reset）。
    assert_eq!(
        monitor.update(encode(3_000, 0)).health,
        Health::Latched(Fault::Crc)
    );
}

#[test]
fn jump_beyond_scaled_bound_latches() {
    let b = EncoderParams::default().jump_limit_lsb;
    let mut monitor = EncoderMonitor::new(EncoderParams::default());
    assert_eq!(monitor.update(encode(4_000, 0)).health, Health::Ok);

    // 造成 missed = 1 的语义跳变（#1，未锁存）。
    assert_eq!(
        monitor.update(encode(4_000 + 8 * b, 0)).health,
        Health::Rejected(Fault::Jump)
    );
    assert_eq!(monitor.missed_frames(), 1);

    // missed = 1 ⇒ allow = 2B；来帧位移 2.5B 仍超界 ⇒ 语义故障 #2 ⇒ 锁存。
    let displacement = b * 5 / 2;
    assert_eq!(
        monitor.update(encode(4_000 + displacement, 0)).health,
        Health::Latched(Fault::Jump)
    );
}

#[test]
fn crc6_table_matches_bitwise_over_all_payloads() {
    // 2^18 个载荷全跑：合法码字必须通过，翻 1 bit 必须被拒。
    for payload in 0..(1u32 << 18) {
        let crc = u32::from(crc6(payload));
        let word = (payload << hw::ENC_CRC_BITS) | crc;
        let [_, hi, mid, lo] = word.to_be_bytes();
        assert!(parse([hi, mid, lo]).is_ok(), "payload = {payload}");

        let flipped = word ^ (1 << 5);
        let [_, hi, mid, lo] = flipped.to_be_bytes();
        assert!(parse([hi, mid, lo]).is_err(), "payload = {payload}");
    }
}

/// 确定性 `SplitMix64`：零外部依赖、可复现。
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

/// 逐位长除法 CRC-6（`x^6 + x + 1`，初值 0，覆盖 18 bit），与查表实现独立。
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

/// 合法帧翻 1 bit：模拟 SPI 误码。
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
        // 20% 纯随机字（绝大多数 CRC 不通过），80% 由参考 CRC 构造的合法帧。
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

        // 平滑段：单拍位移 ≤ B（含 0/16383 回绕），监控器绝不误报。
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

        // 对抗段：CRC 错、全 0、磁锁、半圈跳变轮番注入；锁存后角度冻结、状态单调。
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
