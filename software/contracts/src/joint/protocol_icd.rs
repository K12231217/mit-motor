//! Classic CAN 2.0A 线协议（ICD v2）：8 B 命令/反馈/诊断帧与 4 页 8 B 慢帧布局。
//!
//! # 通用约定
//!
//! - 11-bit 标准帧：ID 低 7 位是节点号 `n`（1..=127，0 留给上位机），
//!   `CMD = 0x080 | n`、`FB = 0x100 | n`、`SLOW = 0x180 | n`、`FB_DIAG = 0x200 | n`。
//! - 单帧数据段不超过 [`CLASSIC_CAN_MAX_BYTES`]（8 B），全部小端（M4 原生顺序）。
//! - `rsvd*` 必须写 0，接收侧见非 0 即整帧丢弃并计 `dropped`，这是版本探测防线。
//! - 物理量是定点整数加明确 LSB；标识符带单位后缀（PRE-06）。
//! - 版本号占首字节高 4 位，低 4 位是模式号或慢帧页号。
//!
//! # 有损字段
//!
//! `isr_cycles: u16` 相对 DWT `u32` 饱和到 `0xFFFF`；`t_commit_us: u32` 每 71.58 min
//! 回绕一次，由主机解绕，固件不做回绕合并。内部 `u64` µs 与线上 `u32` µs 不得直接
//! 混用：打包只走 [`timestamp_to_wire_us`]，解包只走 [`timestamp_from_wire_us`]。
//!
//! # 解码契约
//!
//! 每帧 `decode` 校验版本、保留位与枚举字段；任一不符返回 [`DecodeError::Rejected`]
//! 并计 `dropped`，绝不 panic（PRE-05）。

use crate::joint::config_budget;
use crate::joint::protocol_faults::{FaultCode, StatusWord};
use crate::motor::protocol_types::Mode;

/// 布局版本（`ver_mode` / `ver_page` 的高 4 位）。
pub const ICD_VERSION: u8 = 2;

/// Classic CAN 2.0A 单帧数据段上限，字节。
pub const CLASSIC_CAN_MAX_BYTES: usize = 8;

/// 板地址下限（0 预留给上位机）。
pub const NODE_ADDR_MIN: u8 = 1;
/// 板地址上限（11-bit 标准帧，7 bit 地址）。
pub const NODE_ADDR_MAX: u8 = 127;

/// 命令帧 ID 基址（主机 → 板）。
pub const CAN_ID_CMD_BASE: u16 = 0x080;
/// 反馈帧 ID 基址（板 → 主机，1 kHz）。
pub const CAN_ID_FB_BASE: u16 = 0x100;
/// 慢帧 ID 基址（板 → 主机，50 Hz 或请求时）。
pub const CAN_ID_SLOW_BASE: u16 = 0x180;
/// 诊断帧 ID 基址（板 → 主机，状态/母线/ISR）。
pub const CAN_ID_FB_DIAG_BASE: u16 = 0x200;

/// 纯构造：命令帧 ID。
pub const fn cmd_id(node_addr: u8) -> u16 {
    CAN_ID_CMD_BASE | (node_addr as u16)
}

/// 纯构造：反馈帧 ID。
pub const fn fb_id(node_addr: u8) -> u16 {
    CAN_ID_FB_BASE | (node_addr as u16)
}

/// 纯构造：慢帧 ID。
pub const fn slow_id(node_addr: u8) -> u16 {
    CAN_ID_SLOW_BASE | (node_addr as u16)
}

/// 纯构造：诊断帧 ID。
pub const fn fb_diag_id(node_addr: u8) -> u16 {
    CAN_ID_FB_DIAG_BASE | (node_addr as u16)
}

// 缩放是协议事实，不是可调门限；门限见 `limits`。

/// 电流：1 mA/LSB。
pub const LSB_AMPS: f32 = 0.001;
/// 台架注入电流：10 mA/LSB。
pub const LSB_BENCH_AMPS: f32 = 0.01;
/// 电角度：2π/65536 rad/LSB（90° = 16384）。
pub const LSB_THETA_RAD: f32 = core::f32::consts::TAU / 65_536.0;
/// 转速：0.01 rad/s = 1 crad/s。
pub const LSB_VEL_RAD_S: f32 = 0.01;
/// 母线电压：10 mV/LSB。
pub const LSB_VBUS_V: f32 = 0.01;
/// 慢帧 `d`（det/tr²）：1e-5/LSB。
pub const LSB_D: f32 = 1e-5;
/// 慢帧 `z`：1e-4/LSB。
pub const LSB_Z: f32 = 1e-4;
/// 预测界：0.01 pp/LSB。
pub const LSB_PP: f32 = 0.01;
/// χ²：0.01/LSB。
pub const LSB_CHI2: f32 = 0.01;
/// `σ̂_e`：0.01 LSB/LSB。
pub const LSB_SIGMA_E: f32 = 0.01;
/// Q1.14 的 1.0。
pub const GAIN_Q14_ONE: u16 = 16_384;

/// 32 bit 时间戳的回绕周期，单位 µs（4 294 967 295 µs ≈ 71.58 min）。
pub const TIMESTAMP_WRAP_US: u64 = 4_294_967_295;

/// 内部 `u64` µs → 线上 32 bit µs，有损截断，打包帧时只调用这个函数。
pub const fn timestamp_to_wire_us(t_us: u64) -> u32 {
    t_us as u32
}

/// 线上 32 bit µs → 内部 `u64`（零扩展）。回绕合并由主机负责。
pub const fn timestamp_from_wire_us(t_us: u32) -> u64 {
    t_us as u64
}

/// 线协议解码失败原因。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum DecodeError {
    /// 版本号不符 / `rsvd*` 非 0 / 枚举越界 / 字段非法：整帧丢弃并计 `dropped`。
    Rejected = 0,
}

/// 命令标志位：使能。
pub const CMD_FLAG_ENABLE: u8 = 1 << 0;
/// 命令标志位：清故障（还需无故障持续 T）。
pub const CMD_FLAG_CLEAR_FAULT: u8 = 1 << 1;
/// 命令标志位：提交标定。
pub const CMD_FLAG_COMMIT_CALIB: u8 = 1 << 2;
/// 命令标志位：请求慢帧。
pub const CMD_FLAG_REQUEST_SLOW: u8 = 1 << 3;
/// 命令标志位：台架注入。
pub const CMD_FLAG_BENCH_INJECT: u8 = 1 << 4;

/// 命令标志位保留掩码：b5..b7 必须为 0（版本探测防线，非 0 即整帧丢弃）。
pub const CMD_FLAGS_RESERVED_MASK: u8 = 0xE0;

/// `ttl_10ms = 0`：用默认 [`config_budget::CAN_TIMEOUT_MS`]。
pub const TTL_STEP_DEFAULT: u8 = 0;
/// `ttl_10ms = 0xFF`：不超时（只在台架/标定维护时用）。
pub const TTL_STEP_NONE: u8 = 0xFF;
/// 一个 TTL 步长，毫秒。
pub const TTL_STEP_MS: u16 = 10;
/// 默认 TTL 的毫秒值（0 是线上编码，不是 0 ms）。
pub const TTL_MS_DEFAULT: u16 = 0;
/// 不超时的毫秒哨兵。
pub const TTL_MS_NONE: u16 = 0xFFFF;

/// 纯取值：8 bit `ttl_10ms` 对应的实际生效 TTL（毫秒）。
///
/// `0` → [`config_budget::CAN_TIMEOUT_MS`]，`0xFF` → [`TTL_MS_NONE`]，
/// 其余 `1..=254` → `10..=2540 ms`。
pub const fn effective_ttl_ms(ttl_10ms: u8) -> u16 {
    match ttl_10ms {
        TTL_STEP_DEFAULT => config_budget::CAN_TIMEOUT_MS,
        TTL_STEP_NONE => TTL_MS_NONE,
        other => (other as u16) * TTL_STEP_MS,
    }
}

/// 纯构造：把版本号与低 4 位（模式号或页号）打包进首字节。
pub const fn pack_ver_nibble(ver: u8, lo: u8) -> u8 {
    (ver << 4) | (lo & 0x0F)
}

/// 命令帧（8 B，主机 → 板）。
///
/// `mode` 沿用 HR §6 编号：1 待机 / 2 标定 / 3 运行 / 4 台架；0（自检）与 5（故障）
/// 不可命令。`aux` 在台架模式下是相选择，否则是 8 bit TTL。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct CmdFrame {
    /// 高 4 位 = [`ICD_VERSION`]，低 4 位 = 模式编号。
    pub ver_mode: u8,
    /// 标志位（`CMD_FLAG_*`），b5..7 保留 = 0。
    pub flags: u8,
    /// 主机帧计数，8 bit 回绕（与状态字 bit24..31 对时）。
    pub seq: u8,
    /// 台架模式：相选择 0/1/2；其余模式：`ttl_10ms`。
    pub aux: u8,
    /// d 轴电流参考，毫安（1 mA/LSB）；台架模式下必须为 0。
    pub i_d_ref_ma: i16,
    /// q 轴电流参考，毫安（1 mA/LSB）；台架模式下是注入电流。
    pub i_q_ref_ma: i16,
}

/// 反馈帧（8 B，板 → 主机，1 kHz 实时伺服反馈）。
///
/// 状态字只带低 8 位（模式/标定/采样有效）与故障码；完整状态字在 [`FbDiagFrame`]。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct FbFrame {
    /// 电角度，2π/65536 rad/LSB。
    pub theta_e: u16,
    /// 转速，0.01 rad/s/LSB。
    pub vel_crad_s: i16,
    /// q 轴电流，毫安（1 mA/LSB）。
    pub i_q_ma: i16,
    /// 状态字 bits 0..7：`mode[3:0] | calib[6:4] | sample_valid[7]`。
    pub state_lo: u8,
    /// 状态字 bits 16..23（`FaultCode::as_u8`）。
    pub fault_code: u8,
}

/// 诊断帧（8 B，板 → 主机，状态/母线/ISR）。
///
/// `state` 是完整 32 bit 状态字（含 `frame_seq` bits 24..31）；解码按
/// [`StatusWord`] 的位域契约校验模式、标定与故障码枚举。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct FbDiagFrame {
    /// 完整 32 bit 状态字（`faults::StatusWord`）。
    pub state: u32,
    /// 母线电压，10 mV/LSB。
    pub vbus_10mv: u16,
    /// ISR 周期数（DWT，饱和 0xFFFF）。
    pub isr_cycles: u16,
}

/// `trust` 位：四维门与 χ² 全过。
pub const SLOW_TRUST_TRUSTED: u8 = 1 << 0;
/// `trust` 位：激励充分（R/D 门）。
pub const SLOW_TRUST_EXCITATION_OK: u8 = 1 << 1;
/// `trust` 位：精度达标（`pred ≤ KAPPA·target`）。
pub const SLOW_TRUST_AMPLITUDE_OK: u8 = 1 << 2;
/// `trust` 位：无 DC 偏置（z 门）。
pub const SLOW_TRUST_BIAS_OK: u8 = 1 << 3;
/// `trust` 位：跨工况一致（χ² 门）。
pub const SLOW_TRUST_CHANGE_OK: u8 = 1 << 4;
/// `trust` 位：已提交/已冻结。
pub const SLOW_TRUST_COMMITTED: u8 = 1 << 5;

/// `trust` 保留掩码：b6..b7 必须为 0（版本探测防线）。
pub const SLOW_TRUST_RESERVED_MASK: u8 = 0xC0;

/// 慢帧页数；页号占首字节低 4 位，固定 `0..=3`。
pub const SLOW_PAGE_COUNT: u8 = 4;

/// 慢帧页 0（增益与参考相，8 B）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct SlowPage0 {
    /// 高 4 位 = [`ICD_VERSION`]，低 4 位 = 页号 0。
    pub ver_page: u8,
    /// 闸门位（`SLOW_TRUST_*`），与状态字 bit7–10 互补表达。
    pub trust: u8,
    /// 参考相增益：0=A / 1=B / 2=C（参考相增益 ≡ 1.0）。
    pub g_ref_phase: u8,
    /// 保留，必须为 0。
    pub rsvd: u8,
    /// B 相相对增益，Q1.14（1.0 = 16384）。
    pub g_b_q14: u16,
    /// C 相相对增益，Q1.14。
    pub g_c_q14: u16,
}

/// 慢帧页 1（闸门维度，8 B）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct SlowPage1 {
    /// 高 4 位 = [`ICD_VERSION`]，低 4 位 = 页号 1。
    pub ver_page: u8,
    /// 保留，必须为 0。
    pub rsvd: u8,
    /// `d = det(S)/tr²(S)`，1e-5/LSB（0.02 = 200，上限 0.25 = 2500）。
    pub d_1e5: u16,
    /// `z`，1e-4/LSB（0.02 = 200，饱和 0xFFFF）。
    pub z_1e4: u16,
    /// 预测精度界，0.01 pp/LSB（0.05 pp = 5）。
    pub pred_pp_centi: u16,
}

/// 慢帧页 2（统计量，8 B）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct SlowPage2 {
    /// 高 4 位 = [`ICD_VERSION`]，低 4 位 = 页号 2。
    pub ver_page: u8,
    /// 队列/样本丢弃计数，饱和 u8。
    pub dropped: u8,
    /// χ² 统计量，0.01/LSB（9.21 = 921）。
    pub chi2_centi: u16,
    /// 受试样本数，饱和 u16。
    pub n_samples: u16,
    /// `σ̂_e`，0.01 LSB/LSB（2.6 LSB = 260）。
    pub sigma_e_centi: u16,
}

/// 慢帧页 3（时序与基准，8 B）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(C)]
pub struct SlowPage3 {
    /// 高 4 位 = [`ICD_VERSION`]，低 4 位 = 页号 3。
    pub ver_page: u8,
    /// 采样窗口余量，千分比；0 = 无余量。
    pub margin_permille: u8,
    /// VREFINT 原始码：`VDDA = 3.0 V × CAL / code`。
    pub vrefint: u16,
    /// 提交时刻（TIM5，1 µs，u32）；0 = 未提交。
    ///
    /// 71.58 min 回绕一次，由主机解绕；打包只走 [`timestamp_to_wire_us`]。
    pub t_commit_us: u32,
}

/// 慢帧（8 B，板 → 主机，50 Hz 或请求时）：4 页轮转。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SlowFrame {
    /// 页 0：增益与参考相。
    Gains(SlowPage0),
    /// 页 1：闸门维度。
    Gate(SlowPage1),
    /// 页 2：统计量。
    Stats(SlowPage2),
    /// 页 3：时序与基准。
    Timing(SlowPage3),
}

impl CmdFrame {
    /// 纯构造：把 [`ICD_VERSION`] 与 `mode` 打包成 `ver_mode`。
    pub const fn new_ver_mode(mode: u8) -> u8 {
        pack_ver_nibble(ICD_VERSION, mode)
    }

    /// 纯取值：首字节高 4 位的版本号。
    pub const fn ver(self) -> u8 {
        self.ver_mode >> 4
    }

    /// 纯取值：首字节低 4 位的模式编号。
    pub const fn mode_raw(self) -> u8 {
        self.ver_mode & 0x0F
    }

    /// 编码成 8 B 小端线格式。与 [`Self::decode`] 严格互逆。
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

    /// 解码并校验版本、保留标志位、模式与台架字段。
    ///
    /// # Errors
    ///
    /// 下列任一情况返回 [`DecodeError::Rejected`]：
    ///
    /// - 首字节高 4 位不是 [`ICD_VERSION`]；
    /// - `flags` 与 [`CMD_FLAGS_RESERVED_MASK`] 非零；
    /// - 低 4 位不是 `Mode::is_commandable()` 的取值；
    /// - 置了 [`CMD_FLAG_BENCH_INJECT`] 且 `aux > 2` 或 `i_d_ref_ma != 0`。
    ///
    /// 解析路径逐字节组装，不 panic。
    pub fn decode(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> Result<Self, DecodeError> {
        let [ver_mode, flags, seq, aux, d_lo, d_hi, q_lo, q_hi] = *raw;

        if ver_mode >> 4 != ICD_VERSION || flags & CMD_FLAGS_RESERVED_MASK != 0 {
            return Err(DecodeError::Rejected);
        }
        if !matches!(Mode::from_u8(ver_mode & 0x0F), Some(m) if m.is_commandable()) {
            return Err(DecodeError::Rejected);
        }

        let i_d_ref_ma = i16::from_le_bytes([d_lo, d_hi]);
        if flags & CMD_FLAG_BENCH_INJECT != 0 && (aux > 2 || i_d_ref_ma != 0) {
            return Err(DecodeError::Rejected);
        }

        Ok(Self {
            ver_mode,
            flags,
            seq,
            aux,
            i_d_ref_ma,
            i_q_ref_ma: i16::from_le_bytes([q_lo, q_hi]),
        })
    }
}

impl FbFrame {
    /// 编码成 8 B 小端线格式。与 [`Self::decode`] 严格互逆。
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

    /// 解码并校验状态字低字节与故障码的枚举取值。
    ///
    /// # Errors
    ///
    /// `state_lo` 的模式/标定子字段或 `fault_code` 不是已登记编码时返回
    /// [`DecodeError::Rejected`]。其余字段是位模式，长度由 `[u8; 8]` 保证。
    pub fn decode(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> Result<Self, DecodeError> {
        let [th_lo, th_hi, vel_lo, vel_hi, iq_lo, iq_hi, state_lo, fault_code] = *raw;

        let word = StatusWord::from_raw(u32::from(state_lo));
        if word.mode().is_none()
            || word.calib_state().is_none()
            || FaultCode::from_u8(fault_code).is_none()
        {
            return Err(DecodeError::Rejected);
        }

        Ok(Self {
            theta_e: u16::from_le_bytes([th_lo, th_hi]),
            vel_crad_s: i16::from_le_bytes([vel_lo, vel_hi]),
            i_q_ma: i16::from_le_bytes([iq_lo, iq_hi]),
            state_lo,
            fault_code,
        })
    }
}

impl FbDiagFrame {
    /// 编码成 8 B 小端线格式。与 [`Self::decode`] 严格互逆。
    pub fn encode(&self) -> [u8; CLASSIC_CAN_MAX_BYTES] {
        let [s0, s1, s2, s3] = self.state.to_le_bytes();
        let [vb_lo, vb_hi] = self.vbus_10mv.to_le_bytes();
        let [isr_lo, isr_hi] = self.isr_cycles.to_le_bytes();
        [s0, s1, s2, s3, vb_lo, vb_hi, isr_lo, isr_hi]
    }

    /// 解码并校验完整状态字的模式/标定/故障码位域。
    ///
    /// # Errors
    ///
    /// `state` 的模式、标定或故障码子字段不是已登记编码时返回
    /// [`DecodeError::Rejected`]；母线电压与 ISR 周期数是位模式。
    pub fn decode(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> Result<Self, DecodeError> {
        let [s0, s1, s2, s3, vb_lo, vb_hi, isr_lo, isr_hi] = *raw;

        let state = u32::from_le_bytes([s0, s1, s2, s3]);
        let word = StatusWord::from_raw(state);
        if word.mode().is_none() || word.calib_state().is_none() || word.fault_code().is_none() {
            return Err(DecodeError::Rejected);
        }

        Ok(Self {
            state,
            vbus_10mv: u16::from_le_bytes([vb_lo, vb_hi]),
            isr_cycles: u16::from_le_bytes([isr_lo, isr_hi]),
        })
    }
}

impl SlowPage0 {
    /// 编码成 8 B 小端线格式。与 [`Self::decode`] 严格互逆。
    pub fn encode(&self) -> [u8; CLASSIC_CAN_MAX_BYTES] {
        let [gb_lo, gb_hi] = self.g_b_q14.to_le_bytes();
        let [gc_lo, gc_hi] = self.g_c_q14.to_le_bytes();
        [
            self.ver_page,
            self.trust,
            self.g_ref_phase,
            self.rsvd,
            gb_lo,
            gb_hi,
            gc_lo,
            gc_hi,
        ]
    }

    /// 解码并校验页号、`trust` 保留位、参考相与保留字节。
    ///
    /// # Errors
    ///
    /// 首字节不是 `(ICD_VERSION << 4) | 0`、`trust & SLOW_TRUST_RESERVED_MASK != 0`、
    /// `g_ref_phase > 2` 或 `rsvd != 0` 时返回 [`DecodeError::Rejected`]。
    pub fn decode(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> Result<Self, DecodeError> {
        let [ver_page, trust, g_ref_phase, rsvd, gb_lo, gb_hi, gc_lo, gc_hi] = *raw;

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
            g_b_q14: u16::from_le_bytes([gb_lo, gb_hi]),
            g_c_q14: u16::from_le_bytes([gc_lo, gc_hi]),
        })
    }
}

impl SlowPage1 {
    /// 编码成 8 B 小端线格式。与 [`Self::decode`] 严格互逆。
    pub fn encode(&self) -> [u8; CLASSIC_CAN_MAX_BYTES] {
        let [d_lo, d_hi] = self.d_1e5.to_le_bytes();
        let [z_lo, z_hi] = self.z_1e4.to_le_bytes();
        let [pred_lo, pred_hi] = self.pred_pp_centi.to_le_bytes();
        [
            self.ver_page,
            self.rsvd,
            d_lo,
            d_hi,
            z_lo,
            z_hi,
            pred_lo,
            pred_hi,
        ]
    }

    /// 解码并校验页号与保留字节。
    ///
    /// # Errors
    ///
    /// 首字节不是 `(ICD_VERSION << 4) | 1` 或 `rsvd != 0` 时返回
    /// [`DecodeError::Rejected`]。
    pub fn decode(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> Result<Self, DecodeError> {
        let [ver_page, rsvd, d_lo, d_hi, z_lo, z_hi, pred_lo, pred_hi] = *raw;

        if ver_page != pack_ver_nibble(ICD_VERSION, 1) || rsvd != 0 {
            return Err(DecodeError::Rejected);
        }

        Ok(Self {
            ver_page,
            rsvd,
            d_1e5: u16::from_le_bytes([d_lo, d_hi]),
            z_1e4: u16::from_le_bytes([z_lo, z_hi]),
            pred_pp_centi: u16::from_le_bytes([pred_lo, pred_hi]),
        })
    }
}

impl SlowPage2 {
    /// 编码成 8 B 小端线格式。与 [`Self::decode`] 严格互逆。
    pub fn encode(&self) -> [u8; CLASSIC_CAN_MAX_BYTES] {
        let [chi_lo, chi_hi] = self.chi2_centi.to_le_bytes();
        let [n_lo, n_hi] = self.n_samples.to_le_bytes();
        let [sg_lo, sg_hi] = self.sigma_e_centi.to_le_bytes();
        [
            self.ver_page,
            self.dropped,
            chi_lo,
            chi_hi,
            n_lo,
            n_hi,
            sg_lo,
            sg_hi,
        ]
    }

    /// 解码并校验页号。
    ///
    /// # Errors
    ///
    /// 首字节不是 `(ICD_VERSION << 4) | 2` 时返回 [`DecodeError::Rejected`]。
    pub fn decode(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> Result<Self, DecodeError> {
        let [ver_page, dropped, chi_lo, chi_hi, n_lo, n_hi, sg_lo, sg_hi] = *raw;

        if ver_page != pack_ver_nibble(ICD_VERSION, 2) {
            return Err(DecodeError::Rejected);
        }

        Ok(Self {
            ver_page,
            dropped,
            chi2_centi: u16::from_le_bytes([chi_lo, chi_hi]),
            n_samples: u16::from_le_bytes([n_lo, n_hi]),
            sigma_e_centi: u16::from_le_bytes([sg_lo, sg_hi]),
        })
    }
}

impl SlowPage3 {
    /// 编码成 8 B 小端线格式。与 [`Self::decode`] 严格互逆。
    pub fn encode(&self) -> [u8; CLASSIC_CAN_MAX_BYTES] {
        let [vb_lo, vb_hi] = self.vrefint.to_le_bytes();
        let [t0, t1, t2, t3] = self.t_commit_us.to_le_bytes();
        [
            self.ver_page,
            self.margin_permille,
            vb_lo,
            vb_hi,
            t0,
            t1,
            t2,
            t3,
        ]
    }

    /// 解码并校验页号。
    ///
    /// # Errors
    ///
    /// 首字节不是 `(ICD_VERSION << 4) | 3` 时返回 [`DecodeError::Rejected`]。
    pub fn decode(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> Result<Self, DecodeError> {
        let [ver_page, margin_permille, vb_lo, vb_hi, t0, t1, t2, t3] = *raw;

        if ver_page != pack_ver_nibble(ICD_VERSION, 3) {
            return Err(DecodeError::Rejected);
        }

        Ok(Self {
            ver_page,
            margin_permille,
            vrefint: u16::from_le_bytes([vb_lo, vb_hi]),
            t_commit_us: u32::from_le_bytes([t0, t1, t2, t3]),
        })
    }
}

impl SlowFrame {
    /// 纯取值：本帧的页号 `0..=3`。
    pub const fn page(self) -> u8 {
        match self {
            Self::Gains(_) => 0,
            Self::Gate(_) => 1,
            Self::Stats(_) => 2,
            Self::Timing(_) => 3,
        }
    }

    /// 编码成 8 B 小端线格式，分发到对应页面。
    pub fn encode(&self) -> [u8; CLASSIC_CAN_MAX_BYTES] {
        match self {
            Self::Gains(page) => page.encode(),
            Self::Gate(page) => page.encode(),
            Self::Stats(page) => page.encode(),
            Self::Timing(page) => page.encode(),
        }
    }

    /// 按首字节版本/页号分发解码。
    ///
    /// # Errors
    ///
    /// 版本号不是 [`ICD_VERSION`]、页号不在 `0..SLOW_PAGE_COUNT`，或页面字段校验
    /// 失败时返回 [`DecodeError::Rejected`]。
    pub fn decode(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> Result<Self, DecodeError> {
        let [ver_page, _, _, _, _, _, _, _] = *raw;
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

// 帧的 size 与逐字段偏移；改字段在这里编译失败。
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

// 时间戳边界：32 bit 回绕 = 71.58 min；两个方向只允许经这两个函数。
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
            panic!("offset {at} out of range for {N} bytes")
        };
        *slot = value;
        raw
    }

    #[test]
    fn cmd_frame_roundtrips() {
        let frame = sample_cmd();
        assert_eq!(CmdFrame::decode(&frame.encode()), Ok(frame));
    }

    #[test]
    fn cmd_frame_accepts_every_commandable_mode() {
        for mode in [Mode::Standby, Mode::Calibrate, Mode::Run, Mode::Bench] {
            let mut frame = sample_cmd();
            frame.ver_mode = CmdFrame::new_ver_mode(mode.as_u8());
            assert_eq!(CmdFrame::decode(&frame.encode()), Ok(frame), "{mode:?}");
        }
    }

    #[test]
    fn cmd_frame_accepts_every_bench_phase() {
        for phase in 0u8..=2 {
            let mut frame = sample_cmd();
            frame.flags = CMD_FLAG_BENCH_INJECT;
            frame.aux = phase;
            frame.i_d_ref_ma = 0;
            frame.i_q_ref_ma = -12;
            assert_eq!(
                CmdFrame::decode(&frame.encode()),
                Ok(frame),
                "phase {phase}"
            );
        }
    }

    #[test]
    fn cmd_decode_rejects_wrong_version() {
        let bad = poke(
            sample_cmd().encode(),
            core::mem::offset_of!(CmdFrame, ver_mode),
            pack_ver_nibble(ICD_VERSION + 1, Mode::Run.as_u8()),
        );
        assert_eq!(CmdFrame::decode(&bad), Err(DecodeError::Rejected));
    }

    #[test]
    fn cmd_decode_rejects_reserved_flag_bits() {
        for bit in 5..8 {
            let bad = poke(
                sample_cmd().encode(),
                core::mem::offset_of!(CmdFrame, flags),
                1 << bit,
            );
            assert_eq!(
                CmdFrame::decode(&bad),
                Err(DecodeError::Rejected),
                "flag bit {bit}"
            );
        }
    }

    #[test]
    fn cmd_decode_rejects_non_commandable_mode() {
        for raw_mode in [Mode::SelfTest.as_u8(), Mode::Fault.as_u8(), 6, 0xFF] {
            let bad = poke(
                sample_cmd().encode(),
                core::mem::offset_of!(CmdFrame, ver_mode),
                pack_ver_nibble(ICD_VERSION, raw_mode),
            );
            assert_eq!(
                CmdFrame::decode(&bad),
                Err(DecodeError::Rejected),
                "mode {raw_mode}"
            );
        }
    }

    #[test]
    fn cmd_decode_rejects_bad_bench_fields() {
        let mut bench = sample_cmd();
        bench.flags = CMD_FLAG_BENCH_INJECT;
        bench.aux = 2;
        bench.i_d_ref_ma = 0;

        for aux in [3u8, 0xFF] {
            let bad = poke(bench.encode(), core::mem::offset_of!(CmdFrame, aux), aux);
            assert_eq!(
                CmdFrame::decode(&bad),
                Err(DecodeError::Rejected),
                "aux {aux}"
            );
        }

        bench.i_d_ref_ma = 1;
        assert_eq!(
            CmdFrame::decode(&bench.encode()),
            Err(DecodeError::Rejected)
        );
    }

    #[test]
    fn fb_frame_roundtrips() {
        let frame = sample_fb();
        assert_eq!(FbFrame::decode(&frame.encode()), Ok(frame));
    }

    #[test]
    fn fb_decode_rejects_unknown_wire_codes() {
        let raw = sample_fb().encode();
        let state = core::mem::offset_of!(FbFrame, state_lo);
        let fault = core::mem::offset_of!(FbFrame, fault_code);

        for mode in 6u8..=15 {
            let bad = poke(raw, state, mode);
            assert_eq!(
                FbFrame::decode(&bad),
                Err(DecodeError::Rejected),
                "mode {mode}"
            );
        }
        for calib in 5u8..=7 {
            let bad = poke(raw, state, 0x80 | (calib << 4) | Mode::Run.as_u8());
            assert_eq!(
                FbFrame::decode(&bad),
                Err(DecodeError::Rejected),
                "calib {calib}"
            );
        }
        for code in 12u8..=255 {
            let bad = poke(raw, fault, code);
            assert_eq!(
                FbFrame::decode(&bad),
                Err(DecodeError::Rejected),
                "fault {code}"
            );
        }
    }

    #[test]
    fn diag_frame_roundtrips() {
        let frame = sample_diag();
        assert_eq!(FbDiagFrame::decode(&frame.encode()), Ok(frame));
    }

    #[test]
    fn diag_decode_rejects_unknown_state_codes() {
        let raw = sample_diag().encode();
        let state = core::mem::offset_of!(FbDiagFrame, state);

        let bad = poke(raw, state, 0x06);
        assert_eq!(FbDiagFrame::decode(&bad), Err(DecodeError::Rejected));
        let bad = poke(raw, state, 0x53);
        assert_eq!(FbDiagFrame::decode(&bad), Err(DecodeError::Rejected));
        let bad = poke(raw, state + 2, 12);
        assert_eq!(FbDiagFrame::decode(&bad), Err(DecodeError::Rejected));
    }

    #[test]
    fn slow_frames_roundtrip_all_pages() {
        for frame in sample_pages() {
            assert_eq!(SlowFrame::decode(&frame.encode()), Ok(frame));
        }
    }

    #[test]
    fn slow_decode_rejects_wrong_version_and_page() {
        for frame in sample_pages() {
            let bad = poke(
                frame.encode(),
                0,
                pack_ver_nibble(ICD_VERSION + 1, frame.page()),
            );
            assert_eq!(SlowFrame::decode(&bad), Err(DecodeError::Rejected));
        }
        let [gains, ..] = sample_pages();
        for page in 4u8..=0x0F {
            let bad = poke(gains.encode(), 0, pack_ver_nibble(ICD_VERSION, page));
            assert_eq!(
                SlowFrame::decode(&bad),
                Err(DecodeError::Rejected),
                "page {page}"
            );
        }
    }

    #[test]
    fn slow_decode_rejects_reserved_fields() {
        let [gains_frame, gate_frame, stats_frame, timing_frame] = sample_pages();
        let gains = gains_frame.encode();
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
                Err(DecodeError::Rejected),
                "trust bit {bit}"
            );
        }
        for raw_phase in [3u8, 0xFF] {
            assert_eq!(
                SlowFrame::decode(&poke(gains, phase, raw_phase)),
                Err(DecodeError::Rejected),
                "phase {raw_phase}"
            );
        }

        let rsvd = core::mem::offset_of!(SlowPage1, rsvd);
        assert_eq!(
            SlowFrame::decode(&poke(gate_frame.encode(), rsvd, 1)),
            Err(DecodeError::Rejected),
            "page {}",
            gate_frame.page()
        );
        assert_eq!(
            SlowFrame::decode(&stats_frame.encode()),
            Ok(stats_frame),
            "dropped 是页 2 的数据字节，不是保留位"
        );
        assert_eq!(
            SlowFrame::decode(&timing_frame.encode()),
            Ok(timing_frame),
            "margin_permille 是页 3 的数据字节，不是保留位"
        );
    }

    /// 手写 codec 的独立 oracle：字段值固定、字节数组手算。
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

    /// 确定性 `SplitMix64`：零外部依赖、可复现。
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
            let wide = self.next_u64().to_le_bytes();
            let [b0, b1, b2, b3, b4, b5, b6, b7] = wide;
            [b0, b1, b2, b3, b4, b5, b6, b7]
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
        match rng.below(6) {
            0 => Mode::SelfTest.as_u8(),
            1 => Mode::Standby.as_u8(),
            2 => Mode::Calibrate.as_u8(),
            3 => Mode::Run.as_u8(),
            4 => Mode::Bench.as_u8(),
            _ => Mode::Fault.as_u8(),
        }
    }

    fn valid_calib(rng: &mut PropRng) -> u8 {
        (rng.below(5) as u8) << 4
    }

    fn valid_fault(rng: &mut PropRng) -> u8 {
        rng.below(12) as u8
    }

    fn cmd_accepts(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> bool {
        let [ver_mode, flags, _, aux, d_lo, d_hi, _, _] = *raw;
        if ver_mode >> 4 != ICD_VERSION || flags & CMD_FLAGS_RESERVED_MASK != 0 {
            return false;
        }
        if !matches!(Mode::from_u8(ver_mode & 0x0F), Some(m) if m.is_commandable()) {
            return false;
        }
        let i_d_ref_ma = i16::from_le_bytes([d_lo, d_hi]);
        flags & CMD_FLAG_BENCH_INJECT == 0 || (aux <= 2 && i_d_ref_ma == 0)
    }

    fn fb_accepts(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> bool {
        let [_, _, _, _, _, _, state_lo, fault_code] = *raw;
        let word = StatusWord::from_raw(u32::from(state_lo));
        word.mode().is_some()
            && word.calib_state().is_some()
            && FaultCode::from_u8(fault_code).is_some()
    }

    fn diag_accepts(raw: &[u8; CLASSIC_CAN_MAX_BYTES]) -> bool {
        let [s0, s1, s2, s3, _, _, _, _] = *raw;
        let word = StatusWord::from_raw(u32::from_le_bytes([s0, s1, s2, s3]));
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
        let mode = commandable_mode(rng);
        let flags = rng.byte() & 0x1F;
        let bench = flags & CMD_FLAG_BENCH_INJECT != 0;
        CmdFrame {
            ver_mode: CmdFrame::new_ver_mode(mode),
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
