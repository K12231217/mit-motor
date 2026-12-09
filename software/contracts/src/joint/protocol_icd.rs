//! Classic CAN 2.0A 线协议（ICD v2）：8 B 命令/反馈/诊断帧与 4 页 8 B 慢帧。

use crate::joint::config_budget;
use crate::joint::protocol_faults::{FaultCode, StatusWord};
use crate::motor::protocol_types::Mode;

pub const ICD_VERSION: u8 = 2;
pub const CLASSIC_CAN_MAX_BYTES: usize = 8;
pub const NODE_ADDR_MIN: u8 = 1;
pub const NODE_ADDR_MAX: u8 = 127;

pub const CAN_ID_CMD_BASE: u16 = 0x080;
pub const CAN_ID_FB_BASE: u16 = 0x100;
pub const CAN_ID_SLOW_BASE: u16 = 0x180;
pub const CAN_ID_FB_DIAG_BASE: u16 = 0x200;

pub const fn cmd_id(node_addr: u8) -> u16 {
    CAN_ID_CMD_BASE | (node_addr as u16)
}

pub const fn fb_id(node_addr: u8) -> u16 {
    CAN_ID_FB_BASE | (node_addr as u16)
}

pub const fn slow_id(node_addr: u8) -> u16 {
    CAN_ID_SLOW_BASE | (node_addr as u16)
}

pub const fn fb_diag_id(node_addr: u8) -> u16 {
    CAN_ID_FB_DIAG_BASE | (node_addr as u16)
}

pub const LSB_AMPS: f32 = 0.001;
pub const LSB_BENCH_AMPS: f32 = 0.01;
pub const LSB_THETA_RAD: f32 = core::f32::consts::TAU / 65_536.0;
pub const LSB_VEL_RAD_S: f32 = 0.01;
pub const LSB_VBUS_V: f32 = 0.01;
pub const LSB_D: f32 = 1e-5;
pub const LSB_Z: f32 = 1e-4;
pub const LSB_PP: f32 = 0.01;
pub const LSB_CHI2: f32 = 0.01;
pub const LSB_SIGMA_E: f32 = 0.01;
pub const GAIN_Q14_ONE: u16 = 16_384;

pub const TIMESTAMP_WRAP_US: u64 = 4_294_967_295;

pub const fn timestamp_to_wire_us(t_us: u64) -> u32 {
    t_us as u32
}

pub const fn timestamp_from_wire_us(t_us: u32) -> u64 {
    t_us as u64
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum DecodeError {
    Rejected = 0,
}

pub const CMD_FLAG_ENABLE: u8 = 1 << 0;
pub const CMD_FLAG_CLEAR_FAULT: u8 = 1 << 1;
pub const CMD_FLAG_COMMIT_CALIB: u8 = 1 << 2;
pub const CMD_FLAG_REQUEST_SLOW: u8 = 1 << 3;
pub const CMD_FLAG_BENCH_INJECT: u8 = 1 << 4;
pub const CMD_FLAGS_RESERVED_MASK: u8 = 0xE0;

pub const TTL_STEP_DEFAULT: u8 = 0;
pub const TTL_STEP_NONE: u8 = 0xFF;
pub const TTL_STEP_MS: u16 = 10;
pub const TTL_MS_DEFAULT: u16 = 0;
pub const TTL_MS_NONE: u16 = 0xFFFF;

pub const fn effective_ttl_ms(ttl_10ms: u8) -> u16 {
    match ttl_10ms {
        TTL_STEP_DEFAULT => config_budget::CAN_TIMEOUT_MS,
        TTL_STEP_NONE => TTL_MS_NONE,
        other => (other as u16) * TTL_STEP_MS,
    }
}

pub const fn pack_ver_nibble(ver: u8, lo: u8) -> u8 {
    (ver << 4) | (lo & 0x0F)
}

fn set16(out: &mut [u8; CLASSIC_CAN_MAX_BYTES], at: usize, value: u16) {
    for (slot, byte) in out.iter_mut().skip(at).zip(value.to_le_bytes().iter()) {
        *slot = *byte;
    }
}

fn set32(out: &mut [u8; CLASSIC_CAN_MAX_BYTES], at: usize, value: u32) {
    for (slot, byte) in out.iter_mut().skip(at).zip(value.to_le_bytes().iter()) {
        *slot = *byte;
    }
}

fn le16(raw: &[u8; CLASSIC_CAN_MAX_BYTES], at: usize) -> u16 {
    let mut buf = [0u8; 2];
    for (slot, byte) in buf.iter_mut().zip(raw.iter().skip(at)) {
        *slot = *byte;
    }
    u16::from_le_bytes(buf)
}

fn le32(raw: &[u8; CLASSIC_CAN_MAX_BYTES], at: usize) -> u32 {
    let mut buf = [0u8; 4];
    for (slot, byte) in buf.iter_mut().zip(raw.iter().skip(at)) {
        *slot = *byte;
    }
    u32::from_le_bytes(buf)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct CmdFrame {
    pub ver_mode: u8,
    pub flags: u8,
    pub seq: u8,
    pub aux: u8,
    pub i_d_ref_ma: i16,
    pub i_q_ref_ma: i16,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct FbFrame {
    pub theta_e: u16,
    pub vel_crad_s: i16,
    pub i_q_ma: i16,
    pub state_lo: u8,
    pub fault_code: u8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct FbDiagFrame {
    pub state: u32,
    pub vbus_10mv: u16,
    pub isr_cycles: u16,
}

pub const SLOW_TRUST_TRUSTED: u8 = 1 << 0;
pub const SLOW_TRUST_EXCITATION_OK: u8 = 1 << 1;
pub const SLOW_TRUST_AMPLITUDE_OK: u8 = 1 << 2;
pub const SLOW_TRUST_BIAS_OK: u8 = 1 << 3;
pub const SLOW_TRUST_CHANGE_OK: u8 = 1 << 4;
pub const SLOW_TRUST_COMMITTED: u8 = 1 << 5;
pub const SLOW_TRUST_RESERVED_MASK: u8 = 0xC0;
pub const SLOW_PAGE_COUNT: u8 = 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct SlowPage0 {
    pub ver_page: u8,
    pub trust: u8,
    pub g_ref_phase: u8,
    pub rsvd: u8,
    pub g_b_q14: u16,
    pub g_c_q14: u16,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct SlowPage1 {
    pub ver_page: u8,
    pub rsvd: u8,
    pub d_1e5: u16,
    pub z_1e4: u16,
    pub pred_pp_centi: u16,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct SlowPage2 {
    pub ver_page: u8,
    pub dropped: u8,
    pub chi2_centi: u16,
    pub n_samples: u16,
    pub sigma_e_centi: u16,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct SlowPage3 {
    pub ver_page: u8,
    pub margin_permille: u8,
    pub vrefint: u16,
    pub t_commit_us: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SlowFrame {
    Gains(SlowPage0),
    Gate(SlowPage1),
    Stats(SlowPage2),
    Timing(SlowPage3),
}

impl CmdFrame {
    pub const fn new_ver_mode(mode: u8) -> u8 {
        pack_ver_nibble(ICD_VERSION, mode)
    }

    pub const fn ver(self) -> u8 {
        self.ver_mode >> 4
    }

    pub const fn mode_raw(self) -> u8 {
        self.ver_mode & 0x0F
    }

    pub fn encode(&self) -> [u8; CLASSIC_CAN_MAX_BYTES] {
        let [d_lo, d_hi] = self.i_d_ref_ma.to_le_bytes();
        let [q_lo, q_hi] = self.i_q_ref_ma.to_le_bytes();
        [
            self.ver_mode,
            self.flags,
            self.seq,
            self.aux,
            d_lo,
            d_hi,
            q_lo,
            q_hi,
        ]
    }

    pub fn decode(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> Result<Self, DecodeError> {
        let [ver_mode, flags, seq, aux, _, _, _, _] = *raw;
        if ver_mode >> 4 != ICD_VERSION || flags & CMD_FLAGS_RESERVED_MASK != 0 {
            return Err(DecodeError::Rejected);
        }
        if !matches!(Mode::from_u8(ver_mode & 0x0F), Some(m) if m.is_commandable()) {
            return Err(DecodeError::Rejected);
        }
        let i_d_ref_ma = le16(raw, 4) as i16;
        if flags & CMD_FLAG_BENCH_INJECT != 0 && (aux > 2 || i_d_ref_ma != 0) {
            return Err(DecodeError::Rejected);
        }
        Ok(Self {
            ver_mode,
            flags,
            seq,
            aux,
            i_d_ref_ma,
            i_q_ref_ma: le16(raw, 6) as i16,
        })
    }
}

impl FbFrame {
    pub fn encode(&self) -> [u8; CLASSIC_CAN_MAX_BYTES] {
        let [th_lo, th_hi] = self.theta_e.to_le_bytes();
        let [vel_lo, vel_hi] = self.vel_crad_s.to_le_bytes();
        let [iq_lo, iq_hi] = self.i_q_ma.to_le_bytes();
        [
            th_lo,
            th_hi,
            vel_lo,
            vel_hi,
            iq_lo,
            iq_hi,
            self.state_lo,
            self.fault_code,
        ]
    }

    pub fn decode(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> Result<Self, DecodeError> {
        let [_, _, _, _, _, _, state_lo, fault_code] = *raw;
        let word = StatusWord::from_raw(u32::from(state_lo));
        if word.mode().is_none()
            || word.calib_state().is_none()
            || FaultCode::from_u8(fault_code).is_none()
        {
            return Err(DecodeError::Rejected);
        }
        Ok(Self {
            theta_e: le16(raw, 0),
            vel_crad_s: le16(raw, 2) as i16,
            i_q_ma: le16(raw, 4) as i16,
            state_lo,
            fault_code,
        })
    }
}

impl FbDiagFrame {
    pub fn encode(&self) -> [u8; CLASSIC_CAN_MAX_BYTES] {
        let mut out = [0u8; CLASSIC_CAN_MAX_BYTES];
        set32(&mut out, 0, self.state);
        set16(&mut out, 4, self.vbus_10mv);
        set16(&mut out, 6, self.isr_cycles);
        out
    }

    pub fn decode(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> Result<Self, DecodeError> {
        let state = le32(raw, 0);
        let word = StatusWord::from_raw(state);
        if word.mode().is_none() || word.calib_state().is_none() || word.fault_code().is_none() {
            return Err(DecodeError::Rejected);
        }
        Ok(Self {
            state,
            vbus_10mv: le16(raw, 4),
            isr_cycles: le16(raw, 6),
        })
    }
}

impl SlowPage0 {
    pub fn encode(&self) -> [u8; CLASSIC_CAN_MAX_BYTES] {
        let mut out = [0u8; CLASSIC_CAN_MAX_BYTES];
        out[0] = self.ver_page;
        out[1] = self.trust;
        out[2] = self.g_ref_phase;
        out[3] = self.rsvd;
        set16(&mut out, 4, self.g_b_q14);
        set16(&mut out, 6, self.g_c_q14);
        out
    }

    pub fn decode(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> Result<Self, DecodeError> {
        let [ver_page, trust, g_ref_phase, rsvd, _, _, _, _] = *raw;
        if ver_page != pack_ver_nibble(ICD_VERSION, 0)
            || trust & SLOW_TRUST_RESERVED_MASK != 0
            || g_ref_phase > 2
            || rsvd != 0
        {
            return Err(DecodeError::Rejected);
        }
        Ok(Self {
            ver_page,
            trust,
            g_ref_phase,
            rsvd,
            g_b_q14: le16(raw, 4),
            g_c_q14: le16(raw, 6),
        })
    }
}

impl SlowPage1 {
    pub fn encode(&self) -> [u8; CLASSIC_CAN_MAX_BYTES] {
        let mut out = [0u8; CLASSIC_CAN_MAX_BYTES];
        out[0] = self.ver_page;
        out[1] = self.rsvd;
        set16(&mut out, 2, self.d_1e5);
        set16(&mut out, 4, self.z_1e4);
        set16(&mut out, 6, self.pred_pp_centi);
        out
    }

    pub fn decode(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> Result<Self, DecodeError> {
        let [ver_page, rsvd, _, _, _, _, _, _] = *raw;
        if ver_page != pack_ver_nibble(ICD_VERSION, 1) || rsvd != 0 {
            return Err(DecodeError::Rejected);
        }
        Ok(Self {
            ver_page,
            rsvd,
            d_1e5: le16(raw, 2),
            z_1e4: le16(raw, 4),
            pred_pp_centi: le16(raw, 6),
        })
    }
}

impl SlowPage2 {
    pub fn encode(&self) -> [u8; CLASSIC_CAN_MAX_BYTES] {
        let mut out = [0u8; CLASSIC_CAN_MAX_BYTES];
        out[0] = self.ver_page;
        out[1] = self.dropped;
        set16(&mut out, 2, self.chi2_centi);
        set16(&mut out, 4, self.n_samples);
        set16(&mut out, 6, self.sigma_e_centi);
        out
    }

    pub fn decode(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> Result<Self, DecodeError> {
        let [ver_page, dropped, _, _, _, _, _, _] = *raw;
        if ver_page != pack_ver_nibble(ICD_VERSION, 2) {
            return Err(DecodeError::Rejected);
        }
        Ok(Self {
            ver_page,
            dropped,
            chi2_centi: le16(raw, 2),
            n_samples: le16(raw, 4),
            sigma_e_centi: le16(raw, 6),
        })
    }
}

impl SlowPage3 {
    pub fn encode(&self) -> [u8; CLASSIC_CAN_MAX_BYTES] {
        let mut out = [0u8; CLASSIC_CAN_MAX_BYTES];
        out[0] = self.ver_page;
        out[1] = self.margin_permille;
        set16(&mut out, 2, self.vrefint);
        set32(&mut out, 4, self.t_commit_us);
        out
    }

    pub fn decode(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> Result<Self, DecodeError> {
        let [ver_page, margin_permille, _, _, _, _, _, _] = *raw;
        if ver_page != pack_ver_nibble(ICD_VERSION, 3) {
            return Err(DecodeError::Rejected);
        }
        Ok(Self {
            ver_page,
            margin_permille,
            vrefint: le16(raw, 2),
            t_commit_us: le32(raw, 4),
        })
    }
}

impl SlowFrame {
    pub const fn page(self) -> u8 {
        match self {
            Self::Gains(_) => 0,
            Self::Gate(_) => 1,
            Self::Stats(_) => 2,
            Self::Timing(_) => 3,
        }
    }

    pub fn encode(&self) -> [u8; CLASSIC_CAN_MAX_BYTES] {
        match self {
            Self::Gains(page) => page.encode(),
            Self::Gate(page) => page.encode(),
            Self::Stats(page) => page.encode(),
            Self::Timing(page) => page.encode(),
        }
    }

    pub fn decode(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> Result<Self, DecodeError> {
        let [ver_page, ..] = *raw;
        if ver_page >> 4 != ICD_VERSION {
            return Err(DecodeError::Rejected);
        }
        match ver_page & 0x0F {
            0 => SlowPage0::decode(raw).map(Self::Gains),
            1 => SlowPage1::decode(raw).map(Self::Gate),
            2 => SlowPage2::decode(raw).map(Self::Stats),
            3 => SlowPage3::decode(raw).map(Self::Timing),
            _ => Err(DecodeError::Rejected),
        }
    }
}

const _: () = assert!(cfg!(target_endian = "little"));
const _: () = assert!(ICD_VERSION == 2);
const _: () = assert!(CLASSIC_CAN_MAX_BYTES == 8);
const _: () = assert!(CAN_ID_CMD_BASE | (NODE_ADDR_MAX as u16) == 0x0FF);
const _: () = assert!(CAN_ID_FB_BASE == CAN_ID_CMD_BASE + 0x080);
const _: () = assert!(CAN_ID_SLOW_BASE == CAN_ID_FB_BASE + 0x080);
const _: () = assert!(CAN_ID_FB_DIAG_BASE == CAN_ID_SLOW_BASE + 0x080);
const _: () = assert!(CAN_ID_FB_DIAG_BASE <= 0x7FF - NODE_ADDR_MAX as u16);
const _: () = assert!(TTL_STEP_DEFAULT == 0);
const _: () = assert!(TTL_STEP_NONE == 0xFF);
const _: () = assert!(TTL_MS_NONE == 0xFFFF);
const _: () = assert!(effective_ttl_ms(TTL_STEP_DEFAULT) == config_budget::CAN_TIMEOUT_MS);
const _: () = assert!(effective_ttl_ms(TTL_STEP_NONE) == TTL_MS_NONE);
const _: () = assert!(effective_ttl_ms(254) == 2_540);
const _: () = assert!(pack_ver_nibble(ICD_VERSION, 3) == 0x23);
const _: () = assert!(SLOW_PAGE_COUNT == 4);
const _: () = assert!(GAIN_Q14_ONE == 16_384);
const _: () = assert!(core::mem::size_of::<CmdFrame>() == CLASSIC_CAN_MAX_BYTES);
const _: () = assert!(core::mem::align_of::<CmdFrame>() == 2);
const _: () = assert!(core::mem::offset_of!(CmdFrame, ver_mode) == 0);
const _: () = assert!(core::mem::offset_of!(CmdFrame, flags) == 1);
const _: () = assert!(core::mem::offset_of!(CmdFrame, seq) == 2);
const _: () = assert!(core::mem::offset_of!(CmdFrame, aux) == 3);
const _: () = assert!(core::mem::offset_of!(CmdFrame, i_d_ref_ma) == 4);
const _: () = assert!(core::mem::offset_of!(CmdFrame, i_q_ref_ma) == 6);
const _: () = assert!(core::mem::size_of::<FbFrame>() == CLASSIC_CAN_MAX_BYTES);
const _: () = assert!(core::mem::offset_of!(FbFrame, theta_e) == 0);
const _: () = assert!(core::mem::offset_of!(FbFrame, vel_crad_s) == 2);
const _: () = assert!(core::mem::offset_of!(FbFrame, i_q_ma) == 4);
const _: () = assert!(core::mem::offset_of!(FbFrame, state_lo) == 6);
const _: () = assert!(core::mem::offset_of!(FbFrame, fault_code) == 7);
const _: () = assert!(core::mem::size_of::<FbDiagFrame>() == CLASSIC_CAN_MAX_BYTES);
const _: () = assert!(core::mem::align_of::<FbDiagFrame>() == 4);
const _: () = assert!(core::mem::offset_of!(FbDiagFrame, state) == 0);
const _: () = assert!(core::mem::offset_of!(FbDiagFrame, vbus_10mv) == 4);
const _: () = assert!(core::mem::offset_of!(FbDiagFrame, isr_cycles) == 6);
const _: () = assert!(core::mem::size_of::<SlowPage0>() == CLASSIC_CAN_MAX_BYTES);
const _: () = assert!(core::mem::offset_of!(SlowPage0, ver_page) == 0);
const _: () = assert!(core::mem::offset_of!(SlowPage0, trust) == 1);
const _: () = assert!(core::mem::offset_of!(SlowPage0, g_ref_phase) == 2);
const _: () = assert!(core::mem::offset_of!(SlowPage0, rsvd) == 3);
const _: () = assert!(core::mem::offset_of!(SlowPage0, g_b_q14) == 4);
const _: () = assert!(core::mem::offset_of!(SlowPage0, g_c_q14) == 6);
const _: () = assert!(core::mem::size_of::<SlowPage1>() == CLASSIC_CAN_MAX_BYTES);
const _: () = assert!(core::mem::offset_of!(SlowPage1, ver_page) == 0);
const _: () = assert!(core::mem::offset_of!(SlowPage1, rsvd) == 1);
const _: () = assert!(core::mem::offset_of!(SlowPage1, d_1e5) == 2);
const _: () = assert!(core::mem::offset_of!(SlowPage1, z_1e4) == 4);
const _: () = assert!(core::mem::offset_of!(SlowPage1, pred_pp_centi) == 6);
const _: () = assert!(core::mem::size_of::<SlowPage2>() == CLASSIC_CAN_MAX_BYTES);
const _: () = assert!(core::mem::offset_of!(SlowPage2, ver_page) == 0);
const _: () = assert!(core::mem::offset_of!(SlowPage2, dropped) == 1);
const _: () = assert!(core::mem::offset_of!(SlowPage2, chi2_centi) == 2);
const _: () = assert!(core::mem::offset_of!(SlowPage2, n_samples) == 4);
const _: () = assert!(core::mem::offset_of!(SlowPage2, sigma_e_centi) == 6);
const _: () = assert!(core::mem::size_of::<SlowPage3>() == CLASSIC_CAN_MAX_BYTES);
const _: () = assert!(core::mem::align_of::<SlowPage3>() == 4);
const _: () = assert!(core::mem::offset_of!(SlowPage3, ver_page) == 0);
const _: () = assert!(core::mem::offset_of!(SlowPage3, margin_permille) == 1);
const _: () = assert!(core::mem::offset_of!(SlowPage3, vrefint) == 2);
const _: () = assert!(core::mem::offset_of!(SlowPage3, t_commit_us) == 4);
const _: () = assert!(TIMESTAMP_WRAP_US == (u32::MAX as u64));
const _: () = assert!(TIMESTAMP_WRAP_US / 60_000_000 == 71);
const _: () = assert!(timestamp_to_wire_us(TIMESTAMP_WRAP_US) == u32::MAX);
const _: () = assert!(timestamp_from_wire_us(u32::MAX) == TIMESTAMP_WRAP_US);
const _: () = assert!(core::mem::size_of::<DecodeError>() == 1);
const _: () = assert!(CMD_FLAG_BENCH_INJECT & CMD_FLAGS_RESERVED_MASK == 0);
const _: () = assert!(SLOW_TRUST_COMMITTED & SLOW_TRUST_RESERVED_MASK == 0);

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_cmd() -> CmdFrame {
        CmdFrame {
            ver_mode: CmdFrame::new_ver_mode(Mode::Run.as_u8()),
            flags: CMD_FLAG_ENABLE | CMD_FLAG_REQUEST_SLOW,
            seq: 0xA5,
            aux: 0xFF,
            i_d_ref_ma: 0,
            i_q_ref_ma: -1_234,
        }
    }

    fn sample_fb() -> FbFrame {
        FbFrame {
            theta_e: 0xABCD,
            vel_crad_s: -12_345,
            i_q_ma: 1_400,
            state_lo: 0xC3,
            fault_code: FaultCode::HardFault.as_u8(),
        }
    }

    fn sample_diag() -> FbDiagFrame {
        FbDiagFrame {
            state: 0x5A0B_0043,
            vbus_10mv: 2_400,
            isr_cycles: 4_123,
        }
    }

    fn sample_pages() -> [SlowFrame; 4] {
        [
            SlowFrame::Gains(SlowPage0 {
                ver_page: pack_ver_nibble(ICD_VERSION, 0),
                trust: 0x3F,
                g_ref_phase: 1,
                rsvd: 0,
                g_b_q14: GAIN_Q14_ONE + 37,
                g_c_q14: GAIN_Q14_ONE - 21,
            }),
            SlowFrame::Gate(SlowPage1 {
                ver_page: pack_ver_nibble(ICD_VERSION, 1),
                rsvd: 0,
                d_1e5: 200,
                z_1e4: 123,
                pred_pp_centi: 5,
            }),
            SlowFrame::Stats(SlowPage2 {
                ver_page: pack_ver_nibble(ICD_VERSION, 2),
                dropped: 7,
                chi2_centi: 921,
                n_samples: 2_000,
                sigma_e_centi: 260,
            }),
            SlowFrame::Timing(SlowPage3 {
                ver_page: pack_ver_nibble(ICD_VERSION, 3),
                margin_permille: 250,
                vrefint: 1_500,
                t_commit_us: 0xDEAD_BEEF,
            }),
        ]
    }

    fn poke<const N: usize>(mut raw: [u8; N], at: usize, value: u8) -> [u8; N] {
        let Some(slot) = raw.get_mut(at) else {
            panic!("offset {at} out of range")
        };
        *slot = value;
        raw
    }

    #[test]
    fn cmd_frame_roundtrips_and_accepts_all_valid_modes() {
        let frame = sample_cmd();
        assert_eq!(CmdFrame::decode(&frame.encode()), Ok(frame));
        for mode in [Mode::Standby, Mode::Calibrate, Mode::Run, Mode::Bench] {
            let mut frame = sample_cmd();
            frame.ver_mode = CmdFrame::new_ver_mode(mode.as_u8());
            assert_eq!(CmdFrame::decode(&frame.encode()), Ok(frame));
        }
        for phase in 0u8..=2 {
            let mut frame = sample_cmd();
            frame.flags = CMD_FLAG_BENCH_INJECT;
            frame.aux = phase;
            frame.i_d_ref_ma = 0;
            frame.i_q_ref_ma = -12;
            assert_eq!(CmdFrame::decode(&frame.encode()), Ok(frame));
        }
    }

    #[test]
    fn cmd_decode_rejects_invalid_fields() {
        let bad = poke(
            sample_cmd().encode(),
            core::mem::offset_of!(CmdFrame, ver_mode),
            pack_ver_nibble(ICD_VERSION + 1, Mode::Run.as_u8()),
        );
        assert_eq!(CmdFrame::decode(&bad), Err(DecodeError::Rejected));
        for bit in 5..8 {
            let bad = poke(
                sample_cmd().encode(),
                core::mem::offset_of!(CmdFrame, flags),
                1 << bit,
            );
            assert_eq!(CmdFrame::decode(&bad), Err(DecodeError::Rejected));
        }
        for raw_mode in [Mode::SelfTest.as_u8(), Mode::Fault.as_u8(), 6, 0xFF] {
            let bad = poke(
                sample_cmd().encode(),
                core::mem::offset_of!(CmdFrame, ver_mode),
                pack_ver_nibble(ICD_VERSION, raw_mode),
            );
            assert_eq!(CmdFrame::decode(&bad), Err(DecodeError::Rejected));
        }
        let mut bench = sample_cmd();
        bench.flags = CMD_FLAG_BENCH_INJECT;
        bench.aux = 2;
        bench.i_d_ref_ma = 0;
        for aux in [3u8, 0xFF] {
            let bad = poke(bench.encode(), core::mem::offset_of!(CmdFrame, aux), aux);
            assert_eq!(CmdFrame::decode(&bad), Err(DecodeError::Rejected));
        }
        bench.i_d_ref_ma = 1;
        assert_eq!(
            CmdFrame::decode(&bench.encode()),
            Err(DecodeError::Rejected)
        );
    }

    #[test]
    fn fb_and_diag_frames_roundtrip_and_reject_bad_codes() {
        let frame = sample_fb();
        assert_eq!(FbFrame::decode(&frame.encode()), Ok(frame));
        let raw = frame.encode();
        let state = core::mem::offset_of!(FbFrame, state_lo);
        let fault = core::mem::offset_of!(FbFrame, fault_code);
        for mode in 6u8..=15 {
            assert_eq!(
                FbFrame::decode(&poke(raw, state, mode)),
                Err(DecodeError::Rejected)
            );
        }
        for calib in 5u8..=7 {
            let bad = poke(raw, state, 0x80 | (calib << 4) | Mode::Run.as_u8());
            assert_eq!(FbFrame::decode(&bad), Err(DecodeError::Rejected));
        }
        for code in 12u8..=255 {
            assert_eq!(
                FbFrame::decode(&poke(raw, fault, code)),
                Err(DecodeError::Rejected)
            );
        }

        let frame = sample_diag();
        assert_eq!(FbDiagFrame::decode(&frame.encode()), Ok(frame));
        let raw = frame.encode();
        let state = core::mem::offset_of!(FbDiagFrame, state);
        for (at, value) in [(state, 0x06), (state, 0x53), (state + 2, 12)] {
            assert_eq!(
                FbDiagFrame::decode(&poke(raw, at, value)),
                Err(DecodeError::Rejected)
            );
        }
    }

    #[test]
    fn slow_frames_roundtrip_and_reject_reserved_fields() {
        for frame in sample_pages() {
            assert_eq!(SlowFrame::decode(&frame.encode()), Ok(frame));
            let bad = poke(
                frame.encode(),
                0,
                pack_ver_nibble(ICD_VERSION + 1, frame.page()),
            );
            assert_eq!(SlowFrame::decode(&bad), Err(DecodeError::Rejected));
        }
        let [gains_frame, gate_frame, stats_frame, timing_frame] = sample_pages();
        let gains = gains_frame.encode();
        for page in 4u8..=0x0F {
            let bad = poke(gains, 0, pack_ver_nibble(ICD_VERSION, page));
            assert_eq!(SlowFrame::decode(&bad), Err(DecodeError::Rejected));
        }
        let rsvd = core::mem::offset_of!(SlowPage0, rsvd);
        let trust = core::mem::offset_of!(SlowPage0, trust);
        let phase = core::mem::offset_of!(SlowPage0, g_ref_phase);
        assert_eq!(
            SlowFrame::decode(&poke(gains, rsvd, 1)),
            Err(DecodeError::Rejected)
        );
        for bit in [6, 7] {
            assert_eq!(
                SlowFrame::decode(&poke(gains, trust, 1 << bit)),
                Err(DecodeError::Rejected)
            );
        }
        for raw_phase in [3u8, 0xFF] {
            assert_eq!(
                SlowFrame::decode(&poke(gains, phase, raw_phase)),
                Err(DecodeError::Rejected)
            );
        }
        let rsvd = core::mem::offset_of!(SlowPage1, rsvd);
        assert_eq!(
            SlowFrame::decode(&poke(gate_frame.encode(), rsvd, 1)),
            Err(DecodeError::Rejected)
        );
        assert_eq!(SlowFrame::decode(&stats_frame.encode()), Ok(stats_frame));
        assert_eq!(SlowFrame::decode(&timing_frame.encode()), Ok(timing_frame));
    }

    #[test]
    fn golden_bytes_pin_each_wire_field() {
        let cmd = CmdFrame {
            ver_mode: pack_ver_nibble(ICD_VERSION, Mode::Run.as_u8()),
            flags: CMD_FLAG_ENABLE | CMD_FLAG_REQUEST_SLOW,
            seq: 0xA5,
            aux: 0xFF,
            i_d_ref_ma: -500,
            i_q_ref_ma: 1_000,
        };
        assert_eq!(
            cmd.encode(),
            [0x23, 0x09, 0xA5, 0xFF, 0x0C, 0xFE, 0xE8, 0x03]
        );
        let fb = FbFrame {
            theta_e: 0x4000,
            vel_crad_s: -1_234,
            i_q_ma: 5_000,
            state_lo: 0xC3,
            fault_code: FaultCode::HardFault.as_u8(),
        };
        assert_eq!(
            fb.encode(),
            [0x00, 0x40, 0x2E, 0xFB, 0x88, 0x13, 0xC3, 0x0B]
        );
        let diag = FbDiagFrame {
            state: 0x5A0B_0043,
            vbus_10mv: 2_400,
            isr_cycles: 0x1234,
        };
        assert_eq!(
            diag.encode(),
            [0x43, 0x00, 0x0B, 0x5A, 0x60, 0x09, 0x34, 0x12]
        );
        let [gains, gate, stats, timing] = sample_pages();
        assert_eq!(gains.encode(), [0x20, 0x3F, 1, 0, 0x25, 0x40, 0xEB, 0x3F]);
        assert_eq!(gate.encode(), [0x21, 0, 0xC8, 0x00, 0x7B, 0x00, 0x05, 0x00]);
        assert_eq!(
            stats.encode(),
            [0x22, 7, 0x99, 0x03, 0xD0, 0x07, 0x04, 0x01]
        );
        assert_eq!(
            timing.encode(),
            [0x23, 0xFA, 0xDC, 0x05, 0xEF, 0xBE, 0xAD, 0xDE]
        );
    }

    struct PropRng(u64);

    impl PropRng {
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

        fn byte(&mut self) -> u8 {
            (self.next_u64() >> 56) as u8
        }

        fn u16(&mut self) -> u16 {
            (self.next_u64() >> 48) as u16
        }

        fn i16(&mut self) -> i16 {
            self.u16() as i16
        }

        fn below(&mut self, n: u64) -> u64 {
            self.next_u64() % n
        }

        fn bytes8(&mut self) -> [u8; CLASSIC_CAN_MAX_BYTES] {
            self.next_u64().to_le_bytes()
        }
    }

    const PROPS: usize = 50_000;

    fn commandable_mode(rng: &mut PropRng) -> u8 {
        match rng.below(4) {
            0 => Mode::Standby.as_u8(),
            1 => Mode::Calibrate.as_u8(),
            2 => Mode::Run.as_u8(),
            _ => Mode::Bench.as_u8(),
        }
    }

    fn valid_mode(rng: &mut PropRng) -> u8 {
        rng.below(6) as u8
    }

    fn valid_calib(rng: &mut PropRng) -> u8 {
        (rng.below(5) as u8) << 4
    }

    fn valid_fault(rng: &mut PropRng) -> u8 {
        rng.below(12) as u8
    }

    fn cmd_accepts(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> bool {
        let [ver_mode, flags, _, aux, _, _, _, _] = *raw;
        if ver_mode >> 4 != ICD_VERSION || flags & CMD_FLAGS_RESERVED_MASK != 0 {
            return false;
        }
        if !matches!(Mode::from_u8(ver_mode & 0x0F), Some(m) if m.is_commandable()) {
            return false;
        }
        flags & CMD_FLAG_BENCH_INJECT == 0 || (aux <= 2 && le16(raw, 4) == 0)
    }

    fn fb_accepts(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> bool {
        let [_, _, _, _, _, _, state_lo, fault_code] = *raw;
        let word = StatusWord::from_raw(u32::from(state_lo));
        word.mode().is_some()
            && word.calib_state().is_some()
            && FaultCode::from_u8(fault_code).is_some()
    }

    fn diag_accepts(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> bool {
        let word = StatusWord::from_raw(le32(raw, 0));
        word.mode().is_some() && word.calib_state().is_some() && word.fault_code().is_some()
    }

    fn slow_accepts(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> bool {
        let [ver_page, b1, b2, b3, _, _, _, _] = *raw;
        if ver_page >> 4 != ICD_VERSION {
            return false;
        }
        match ver_page & 0x0F {
            0 => b1 & SLOW_TRUST_RESERVED_MASK == 0 && b2 <= 2 && b3 == 0,
            1 => b1 == 0,
            2 | 3 => true,
            _ => false,
        }
    }

    fn valid_cmd(rng: &mut PropRng) -> CmdFrame {
        let flags = rng.byte() & 0x1F;
        let bench = flags & CMD_FLAG_BENCH_INJECT != 0;
        CmdFrame {
            ver_mode: CmdFrame::new_ver_mode(commandable_mode(rng)),
            flags,
            seq: rng.byte(),
            aux: if bench {
                rng.below(3) as u8
            } else {
                rng.byte()
            },
            i_d_ref_ma: if bench { 0 } else { rng.i16() },
            i_q_ref_ma: rng.i16(),
        }
    }

    fn valid_fb(rng: &mut PropRng) -> FbFrame {
        FbFrame {
            theta_e: rng.u16(),
            vel_crad_s: rng.i16(),
            i_q_ma: rng.i16(),
            state_lo: (rng.byte() & 0x80) | valid_calib(rng) | valid_mode(rng),
            fault_code: valid_fault(rng),
        }
    }

    fn valid_diag(rng: &mut PropRng) -> FbDiagFrame {
        let mode = u32::from(valid_mode(rng));
        let calib = u32::from(valid_calib(rng));
        let fault = u32::from(valid_fault(rng)) << 16;
        let seq = u32::from(rng.byte()) << 24;
        FbDiagFrame {
            state: seq | fault | calib | mode,
            vbus_10mv: rng.u16(),
            isr_cycles: rng.u16(),
        }
    }

    fn valid_slow(rng: &mut PropRng) -> SlowFrame {
        match rng.below(4) {
            0 => SlowFrame::Gains(SlowPage0 {
                ver_page: pack_ver_nibble(ICD_VERSION, 0),
                trust: rng.byte() & 0x3F,
                g_ref_phase: rng.below(3) as u8,
                rsvd: 0,
                g_b_q14: rng.u16(),
                g_c_q14: rng.u16(),
            }),
            1 => SlowFrame::Gate(SlowPage1 {
                ver_page: pack_ver_nibble(ICD_VERSION, 1),
                rsvd: 0,
                d_1e5: rng.u16(),
                z_1e4: rng.u16(),
                pred_pp_centi: rng.u16(),
            }),
            2 => SlowFrame::Stats(SlowPage2 {
                ver_page: pack_ver_nibble(ICD_VERSION, 2),
                dropped: rng.byte(),
                chi2_centi: rng.u16(),
                n_samples: rng.u16(),
                sigma_e_centi: rng.u16(),
            }),
            _ => SlowFrame::Timing(SlowPage3 {
                ver_page: pack_ver_nibble(ICD_VERSION, 3),
                margin_permille: rng.byte(),
                vrefint: rng.u16(),
                t_commit_us: rng.next_u64() as u32,
            }),
        }
    }

    #[test]
    fn valid_frames_roundtrip_50k() {
        let mut rng = PropRng::new(0x1CD2_0000_0001);
        for _ in 0..PROPS {
            let cmd = valid_cmd(&mut rng);
            assert_eq!(CmdFrame::decode(&cmd.encode()), Ok(cmd));
            let fb = valid_fb(&mut rng);
            assert_eq!(FbFrame::decode(&fb.encode()), Ok(fb));
            let diag = valid_diag(&mut rng);
            assert_eq!(FbDiagFrame::decode(&diag.encode()), Ok(diag));
            let slow = valid_slow(&mut rng);
            assert_eq!(SlowFrame::decode(&slow.encode()), Ok(slow));
            assert_eq!(
                slow.encode().first().copied(),
                Some(pack_ver_nibble(ICD_VERSION, slow.page()))
            );
        }
    }

    #[test]
    fn raw_fuzz_is_panic_free_and_rejects_exactly_on_invariants() {
        let mut rng = PropRng::new(0x1CD2_0000_0002);
        for _ in 0..PROPS {
            let raw = rng.bytes8();
            match CmdFrame::decode(&raw) {
                Ok(frame) => assert_eq!(frame.encode(), raw),
                Err(_) => assert!(!cmd_accepts(&raw)),
            }
            assert_eq!(CmdFrame::decode(&raw).is_ok(), cmd_accepts(&raw));
            match FbFrame::decode(&raw) {
                Ok(frame) => assert_eq!(frame.encode(), raw),
                Err(_) => assert!(!fb_accepts(&raw)),
            }
            assert_eq!(FbFrame::decode(&raw).is_ok(), fb_accepts(&raw));
            match FbDiagFrame::decode(&raw) {
                Ok(frame) => assert_eq!(frame.encode(), raw),
                Err(_) => assert!(!diag_accepts(&raw)),
            }
            assert_eq!(FbDiagFrame::decode(&raw).is_ok(), diag_accepts(&raw));
            match SlowFrame::decode(&raw) {
                Ok(frame) => assert_eq!(frame.encode(), raw),
                Err(_) => assert!(!slow_accepts(&raw)),
            }
            assert_eq!(SlowFrame::decode(&raw).is_ok(), slow_accepts(&raw));
        }
    }
}
