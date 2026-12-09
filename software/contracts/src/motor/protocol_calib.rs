//! 标定档案记录：固定 64 字节、CRC-32、A/B 双槽选择；并定义零位标定的纯判定逻辑。
//!
//! 记录只放**事实**（两套零位、相对增益、标定时的母线 OVP 阈值、板 UID 与序号），
//! 不含策略。落盘位置与页大小在 `config_hw`（bank 2，两槽各 2 页）；本模块只
//! 定义字节布局与校验，读写由 `bsp::motor::service_calib` 负责。
//!
//! 布局（小端，version = 2）：
//!
//! | 偏移 | 字段 | 类型 |
//! |---|---|---|
//! | 0 | `magic` | u32 = `0x4341_4C42`（"BALC" 反序，便于 hexdump 认出 CALB）|
//! | 4 | `version` | u16 |
//! | 6 | `rsvd0` | u16 |
//! | 8 | `seq` | u32，单调递增，A/B 选新 |
//! | 12 | `board_uid` | [u32; 3]（96 bit）|
//! | 24 | `offset_enable_lsb` | [i16; 3]，MOE=1 工作态零位，相对 2048 的 LSB |
//! | 30 | `offset_safe_off_lsb` | [i16; 3]，驱动未使能态零位，相对 2048 的 LSB |
//! | 36 | `gain_q14` | [u16; 2]（参考相 `g_a ≡ 1`）|
//! | 40 | `ovp_mv` | u16 |
//! | 42 | `rsvd1` | [u8; 18] |
//! | 60 | `crc32` | u32，覆盖 0..60 |
//!
//! 64 字节 = 8 个 64 bit 双字，正好是 G474 的编程粒度。
//!
//! version = 1 的 48 字节记录（`zero_ma`、单一零位）**不再接受**：解码返回
//! [`CalibError::Version`]，调用方按 `OFFSET_MISSING` 处理并要求显式重标。

use crate::motor::config_hw::{CALIB_SLOT_BYTES, FLASH_PAGE_BYTES};

/// 记录魔数：`0x4341_4C42`，小端字节序列为 `42 4C 41 43` = "BALC"。
pub const CALIB_MAGIC: u32 = 0x4341_4C42;
/// 当前记录版本。
pub const CALIB_VERSION: u16 = 2;
/// 记录总字节数（含 CRC 与保留区）。
pub const CALIB_RECORD_BYTES: usize = 64;
/// CRC 覆盖的字节数。
pub const CALIB_CRC_BYTES: usize = 60;

/// ADC 零流中点码（`VREF/2`）。
pub const OFFSET_MID_CODE: i16 = 2_048;

/// 每个相位窗口的样本容量。
pub const OFFSET_WINDOW_SAMPLES: usize = 128;
/// 一个窗口最少需要的有效样本数。
pub const OFFSET_MIN_SAMPLES: usize = 96;
/// 物理包络：零位中位数相对 2048 的最大偏差（LSB）。
///
/// 组成：1% 分压电阻最坏 ±20.5 LSB + 运放失调 ±5 LSB + 驱动静态下拉 ~10 LSB + 余量。
pub const OFFSET_ENVELOPE_LSB: i16 = 50;
/// 窗内 `p95 - p5` 的最大值（LSB）；超过视为窗不干净。
pub const OFFSET_MAX_BAND_LSB: u16 = 4;
/// 窗内精确命中 2048 的最大占比（千分比）；2048 吸附会破坏中位数。
pub const OFFSET_MAX_2048_PERMILLE: u16 = 100;
/// 双窗中位数允许的最大跳变（LSB）。
pub const OFFSET_MAX_STEP_LSB: i16 = 1;
/// 判定“落在 safe-off 附近”的差值上限（LSB）；三相同步落入即状态错配。
pub const OFFSET_STATE_DELTA_LSB: i16 = 2;

// 槽必须能放下至少一条记录；下面还要保证 64 B 是 8 B 的整数倍（双字编程）。
const _: () = assert!(CALIB_SLOT_BYTES >= CALIB_RECORD_BYTES as u32);
const _: () = assert!(CALIB_RECORD_BYTES.is_multiple_of(8));
const _: () = assert!(CALIB_CRC_BYTES + 4 == CALIB_RECORD_BYTES);
const _: () = assert!(FLASH_PAGE_BYTES >= CALIB_RECORD_BYTES as u32);

/// 记录解码/校验失败的原因。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibError {
    /// 魔数不符（空白页、别的东西）。
    Magic,
    /// 版本不认识（含 `version = 1` 的旧档案，按 MISSING 处理）。
    Version,
    /// CRC-32 不符（写一半掉电、位翻转）。
    Crc,
}

/// 零位标定的独立故障码；编号进状态字，只增不改。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum OffsetFault {
    /// 双槽无有效档案，或 `board_uid` / CRC 不匹配。
    Missing = 0,
    /// 中位数偏离 2048 超出物理包络。
    OutOfRange = 1,
    /// 采样窗不干净：无效帧、编码器动、VBUS/nFAULT 异常、分位距或 2048 占比超限。
    BadWindow = 2,
    /// 双窗中位数差分未收敛或超时。
    NotSettled = 3,
    /// MOE=1 但读数仍落在 safe-off 附近（VM 未上电或驱动未唤醒）。
    StateMismatch = 4,
}

impl OffsetFault {
    /// 编号 → 原因；未知编号返回 `None`。
    pub const fn from_u8(raw: u8) -> Option<Self> {
        match raw {
            0 => Some(Self::Missing),
            1 => Some(Self::OutOfRange),
            2 => Some(Self::BadWindow),
            3 => Some(Self::NotSettled),
            4 => Some(Self::StateMismatch),
            _ => None,
        }
    }
}

/// 一条标定记录。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CalibRecord {
    /// 单调递增序号；A/B 选择时大的胜。
    pub seq: u32,
    /// 芯片 96 bit UID，防止把别的板的档案当成自己的。
    pub board_uid: [u32; 3],
    /// MOE=1 工作态零位，相对 2048 的 LSB。
    pub offset_enable_lsb: [i16; 3],
    /// 驱动未使能态零位，相对 2048 的 LSB。
    pub offset_safe_off_lsb: [i16; 3],
    /// 相对增益 `[g_b, g_c]`，Q1.14（`g_a ≡ 1`）。
    pub gain_q14: [u16; 2],
    /// 标定时的母线 OVP 阈值，mV。
    pub ovp_mv: u16,
}

impl CalibRecord {
    /// 序列化并按 [`CALIB_CRC_BYTES`] 计算、写入 CRC-32。
    pub fn encode(&self) -> [u8; CALIB_RECORD_BYTES] {
        let mut out = [0u8; CALIB_RECORD_BYTES];
        put_u32(&mut out, 0, CALIB_MAGIC);
        put_u16(&mut out, 4, CALIB_VERSION);
        put_u32(&mut out, 8, self.seq);
        for (i, v) in self.board_uid.iter().enumerate() {
            put_u32(&mut out, 12 + 4 * i, *v);
        }
        for (i, v) in self.offset_enable_lsb.iter().enumerate() {
            put_u16(&mut out, 24 + 2 * i, *v as u16);
        }
        for (i, v) in self.offset_safe_off_lsb.iter().enumerate() {
            put_u16(&mut out, 30 + 2 * i, *v as u16);
        }
        for (i, v) in self.gain_q14.iter().enumerate() {
            put_u16(&mut out, 36 + 2 * i, *v);
        }
        put_u16(&mut out, 40, self.ovp_mv);
        let crc = crc32_ieee(&out[..CALIB_CRC_BYTES]);
        put_u32(&mut out, CALIB_CRC_BYTES, crc);
        out
    }

    /// 解析并校验魔数、版本与 CRC。version = 1 的旧档案返回 [`CalibError::Version`]。
    pub fn decode(raw: &[u8; CALIB_RECORD_BYTES]) -> Result<Self, CalibError> {
        if get_u32(raw, 0) != CALIB_MAGIC {
            return Err(CalibError::Magic);
        }
        if get_u16(raw, 4) != CALIB_VERSION {
            return Err(CalibError::Version);
        }
        if get_u32(raw, CALIB_CRC_BYTES) != crc32_ieee(&raw[..CALIB_CRC_BYTES]) {
            return Err(CalibError::Crc);
        }
        let mut board_uid = [0u32; 3];
        for (i, v) in board_uid.iter_mut().enumerate() {
            *v = get_u32(raw, 12 + 4 * i);
        }
        let mut offset_enable_lsb = [0i16; 3];
        for (i, v) in offset_enable_lsb.iter_mut().enumerate() {
            *v = get_u16(raw, 24 + 2 * i) as i16;
        }
        let mut offset_safe_off_lsb = [0i16; 3];
        for (i, v) in offset_safe_off_lsb.iter_mut().enumerate() {
            *v = get_u16(raw, 30 + 2 * i) as i16;
        }
        let mut gain_q14 = [0u16; 2];
        for (i, v) in gain_q14.iter_mut().enumerate() {
            *v = get_u16(raw, 36 + 2 * i);
        }
        Ok(Self {
            seq: get_u32(raw, 8),
            board_uid,
            offset_enable_lsb,
            offset_safe_off_lsb,
            gain_q14,
            ovp_mv: get_u16(raw, 40),
        })
    }

    /// 零位 LSB → ADC 绝对码（供采样链直接使用）。
    pub fn offset_enable_code(&self) -> [f32; 3] {
        lsb_to_code(&self.offset_enable_lsb)
    }

    /// 未驱动态零位 LSB → ADC 绝对码。
    pub fn offset_safe_off_code(&self) -> [f32; 3] {
        lsb_to_code(&self.offset_safe_off_lsb)
    }
}

fn lsb_to_code(lsb: &[i16; 3]) -> [f32; 3] {
    [
        f32::from(OFFSET_MID_CODE) + f32::from(lsb[0]),
        f32::from(OFFSET_MID_CODE) + f32::from(lsb[1]),
        f32::from(OFFSET_MID_CODE) + f32::from(lsb[2]),
    ]
}

/// 单拍标定输入：ADC 原始码 + 标定前置门控的实时状态。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OffsetInput {
    /// 三相原始码。
    pub code: [u16; 3],
    /// ADC 注入组完成且数据有效。
    pub adc_ok: bool,
    /// 低边采样窗口判据满足。
    pub window_ok: bool,
    /// `nFAULT` 为高。
    pub nfault_high: bool,
    /// `nSLEEP` 为高（驱动已唤醒）。
    pub n_sleep_high: bool,
    /// 母线处于合法工作区间。
    pub vbus_ok: bool,
    /// 编码器机械转速低于静止阈值。
    pub encoder_still: bool,
}

impl OffsetInput {
    /// 六项前置门控是否同时满足。
    pub fn gates_ok(&self) -> bool {
        self.adc_ok
            && self.window_ok
            && self.nfault_high
            && self.n_sleep_high
            && self.vbus_ok
            && self.encoder_still
    }
}

/// 单窗零位估计器：固定 128 拍缓冲，中位数/分位距/2048 占比判定。
///
/// 只在上电或显式重标时用；不进 20 kHz 热路径。缓冲 768 B，可放栈上。
#[derive(Clone, Copy)]
pub struct OffsetWindow {
    buf: [[u16; OFFSET_WINDOW_SAMPLES]; 3],
    n: usize,
    rejected: usize,
}

impl Default for OffsetWindow {
    fn default() -> Self {
        Self::new()
    }
}

impl OffsetWindow {
    /// 空窗。
    pub const fn new() -> Self {
        Self {
            buf: [[0u16; OFFSET_WINDOW_SAMPLES]; 3],
            n: 0,
            rejected: 0,
        }
    }

    /// 推入一拍。门控不满足时只计拒绝数，不进缓冲。
    pub fn push(&mut self, input: OffsetInput) {
        if !input.gates_ok() {
            self.rejected = self.rejected.saturating_add(1);
            return;
        }
        if self.n < OFFSET_WINDOW_SAMPLES {
            for (slot, code) in self.buf.iter_mut().zip(input.code.iter()) {
                if let Some(cell) = slot.get_mut(self.n) {
                    *cell = *code;
                }
            }
            self.n += 1;
        }
    }

    /// 已收有效样本数。
    pub const fn samples(&self) -> usize {
        self.n
    }

    /// 被门控拒绝的样本数。
    pub const fn rejected(&self) -> usize {
        self.rejected
    }

    /// 收满一窗；未收满返回 false（调用方继续推或按超时处理）。
    pub const fn is_full(&self) -> bool {
        self.n >= OFFSET_WINDOW_SAMPLES
    }

    /// 窗内三相算术均值（相对 2048 的 LSB）；调用方必须先通过 [`Self::finish`] 的质量判定。
    ///
    /// 中位数用于判定（抗 2048 吸附），均值用于运行态零位（与 `zero_chk` 的统计口径一致）。
    pub fn mean_lsb(&self) -> [f32; 3] {
        let mut out = [0.0f32; 3];
        if self.n == 0 {
            return out;
        }
        for (phase, slot) in self.buf.iter().enumerate() {
            let mut sum = 0u32;
            for v in slot.iter().take(self.n) {
                sum += u32::from(*v);
            }
            if let Some(cell) = out.get_mut(phase) {
                *cell = (sum as f32) / (self.n as f32) - f32::from(OFFSET_MID_CODE);
            }
        }
        out
    }

    /// 计算零位（相对 2048 的 LSB），并按窗质量与物理包络判定。
    pub fn finish(self) -> Result<[i16; 3], OffsetFault> {
        if self.n < OFFSET_MIN_SAMPLES {
            return Err(OffsetFault::BadWindow);
        }
        let mut out = [0i16; 3];
        let n = self.n;
        for (phase, slot) in self.buf.iter().enumerate() {
            let mut sorted = *slot;
            let Some(view) = sorted.get_mut(..n) else {
                return Err(OffsetFault::BadWindow);
            };
            view.sort_unstable();
            let Some(med) = view.get(n / 2) else {
                return Err(OffsetFault::BadWindow);
            };
            let Some(p5) = view.get((n * 5) / 100) else {
                return Err(OffsetFault::BadWindow);
            };
            let Some(p95) = view.get((n * 95) / 100) else {
                return Err(OffsetFault::BadWindow);
            };
            if (i32::from(*p95) - i32::from(*p5)) > i32::from(OFFSET_MAX_BAND_LSB) {
                return Err(OffsetFault::BadWindow);
            }
            let hits_2048 = view.iter().filter(|&&v| v == 2048).count();
            if (hits_2048 as u32) * 1000 > u32::from(OFFSET_MAX_2048_PERMILLE) * (n as u32) {
                return Err(OffsetFault::BadWindow);
            }
            let lsb = i32::from(*med) - i32::from(OFFSET_MID_CODE);
            if lsb.abs() > i32::from(OFFSET_ENVELOPE_LSB) {
                return Err(OffsetFault::OutOfRange);
            }
            let Some(cell) = out.get_mut(phase) else {
                return Err(OffsetFault::BadWindow);
            };
            *cell = lsb as i16;
        }
        Ok(out)
    }
}

/// 双窗收敛判据：三相中位数跳变都不超过 [`OFFSET_MAX_STEP_LSB`]。
pub fn window_settled(prev: [i16; 3], cur: [i16; 3]) -> bool {
    prev.iter()
        .zip(cur.iter())
        .all(|(a, b)| (i32::from(*a) - i32::from(*b)).abs() <= i32::from(OFFSET_MAX_STEP_LSB))
}

/// 双窗零位收敛器：第一窗只建立基线，绝不当场判定收敛。
///
/// 旧调用方用 `prev.is_none_or(|p| window_settled(p, med))`，在首窗直接返回
/// `true`，使“记基线”分支成为死代码。本类型把“首窗返回 `None`”写进类型状态。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DualWindowSettler {
    prev: Option<[i16; 3]>,
}

impl DualWindowSettler {
    /// 无基线状态。
    pub const fn new() -> Self {
        Self { prev: None }
    }

    /// 推入一窗中位数（相对 2048 的 LSB）。
    ///
    /// 首窗只记录基线并返回 `None`；后续窗与基线跳变不超过
    /// [`OFFSET_MAX_STEP_LSB`] 时返回 `Some(med)`，否则用新窗替换基线并返回 `None`。
    pub fn step(&mut self, med: [i16; 3]) -> Option<[i16; 3]> {
        match self.prev {
            Some(prev) if window_settled(prev, med) => Some(med),
            _ => {
                self.prev = Some(med);
                None
            }
        }
    }

    /// 丢弃基线（窗质量失败或重新开始标定时调用）。
    pub fn reset(&mut self) {
        self.prev = None;
    }
}

/// 工作态零位是否仍落在 safe-off 附近（三相同时落入才算）。
///
/// 用于抓“MOE=1 但 VM 未上电 / 驱动未唤醒”：此时读数不会出现预期的驱动下拉。
pub fn state_mismatch(enable: [i16; 3], safe_off: [i16; 3]) -> bool {
    enable
        .iter()
        .zip(safe_off.iter())
        .all(|(a, b)| (i32::from(*a) - i32::from(*b)).abs() <= i32::from(OFFSET_STATE_DELTA_LSB))
}

/// A/B 两槽里选一条可用记录：优先 `seq` 大的；相等时取 A（确定性）。
///
/// 只比较已经通过校验的记录；调用方负责丢弃 `None`。
pub fn pick(a: Option<CalibRecord>, b: Option<CalibRecord>) -> Option<CalibRecord> {
    match (a, b) {
        (Some(a), Some(b)) => Some(if b.seq > a.seq { b } else { a }),
        (Some(a), None) => Some(a),
        (None, Some(b)) => Some(b),
        (None, None) => None,
    }
}

/// CRC-32（IEEE 802.3，反射多项式 `0xEDB8_8320`，初值/异或全 1）。
///
/// 逐位实现，host 与 M4 结果一致；64 B 记录只算一次，不进热路径。
pub fn crc32_ieee(bytes: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for byte in bytes {
        crc ^= u32::from(*byte);
        for _ in 0..8 {
            let mask = 0u32.wrapping_sub(crc & 1);
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

fn put_u16(out: &mut [u8], at: usize, value: u16) {
    let bytes = value.to_le_bytes();
    for (i, b) in bytes.iter().enumerate() {
        if let Some(slot) = out.get_mut(at + i) {
            *slot = *b;
        }
    }
}

fn put_u32(out: &mut [u8], at: usize, value: u32) {
    let bytes = value.to_le_bytes();
    for (i, b) in bytes.iter().enumerate() {
        if let Some(slot) = out.get_mut(at + i) {
            *slot = *b;
        }
    }
}

fn get_u16(bytes: &[u8], at: usize) -> u16 {
    let mut buf = [0u8; 2];
    for (i, slot) in buf.iter_mut().enumerate() {
        if let Some(b) = bytes.get(at + i) {
            *slot = *b;
        }
    }
    u16::from_le_bytes(buf)
}

fn get_u32(bytes: &[u8], at: usize) -> u32 {
    let mut buf = [0u8; 4];
    for (i, slot) in buf.iter_mut().enumerate() {
        if let Some(b) = bytes.get(at + i) {
            *slot = *b;
        }
    }
    u32::from_le_bytes(buf)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(seq: u32) -> CalibRecord {
        CalibRecord {
            seq,
            board_uid: [0x1122_3344, 0x5566_7788, 0x99AA_BBCC],
            offset_enable_lsb: [-12, -8, -6],
            offset_safe_off_lsb: [-5, 0, 1],
            gain_q14: [16_384, 16_000],
            ovp_mv: 27_000,
        }
    }

    fn input(code: [u16; 3]) -> OffsetInput {
        OffsetInput {
            code,
            adc_ok: true,
            window_ok: true,
            nfault_high: true,
            n_sleep_high: true,
            vbus_ok: true,
            encoder_still: true,
        }
    }

    #[test]
    fn record_roundtrips_through_bytes() {
        let rec = sample(7);
        let raw = rec.encode();
        assert_eq!(CalibRecord::decode(&raw), Ok(rec));
        assert_eq!(raw.len(), 64);
    }

    #[test]
    fn record_keeps_both_offset_sets_independent() {
        let rec = sample(3);
        let raw = rec.encode();
        assert_eq!(CalibRecord::decode(&raw), Ok(sample(3)));
    }

    #[test]
    fn record_rejects_bad_magic_version_and_crc() {
        let raw = sample(1).encode();

        let mut bad = raw;
        bad[0] ^= 0xFF;
        assert_eq!(CalibRecord::decode(&bad), Err(CalibError::Magic));

        let mut bad = raw;
        bad[4] = 9;
        assert_eq!(CalibRecord::decode(&bad), Err(CalibError::Version));

        let mut bad = raw;
        bad[24] ^= 0x01;
        assert_eq!(CalibRecord::decode(&bad), Err(CalibError::Crc));
    }

    #[test]
    fn version1_record_is_rejected_as_missing() {
        // 旧 48 B 档案按 v1 魔数/版本编码后，用 v2 解码必须返回 Version。
        let mut raw = [0u8; CALIB_RECORD_BYTES];
        put_u32(&mut raw, 0, CALIB_MAGIC);
        put_u16(&mut raw, 4, 1);
        let crc = crc32_ieee(&raw[..CALIB_CRC_BYTES]);
        put_u32(&mut raw, CALIB_CRC_BYTES, crc);
        assert_eq!(CalibRecord::decode(&raw), Err(CalibError::Version));
    }

    #[test]
    fn window_returns_median_lsb() {
        let mut w = OffsetWindow::new();
        for _ in 0..OFFSET_WINDOW_SAMPLES {
            w.push(input([2036, 2040, 2042]));
        }
        assert_eq!(w.finish(), Ok([-12, -8, -6]));
    }

    #[test]
    fn window_rejects_too_few_valid_samples() {
        let mut w = OffsetWindow::new();
        for _ in 0..(OFFSET_MIN_SAMPLES - 1) {
            w.push(input([2040, 2040, 2040]));
        }
        assert_eq!(w.finish(), Err(OffsetFault::BadWindow));
    }

    #[test]
    fn window_gate_rejects_state_violations() {
        let mut w = OffsetWindow::new();
        for _ in 0..OFFSET_WINDOW_SAMPLES {
            let mut i = input([2040, 2040, 2040]);
            i.n_sleep_high = false;
            w.push(i);
        }
        assert_eq!(w.samples(), 0);
        assert_eq!(w.finish(), Err(OffsetFault::BadWindow));
    }

    #[test]
    fn window_rejects_wide_band_and_2048_pile() {
        let mut w = OffsetWindow::new();
        for k in 0..OFFSET_WINDOW_SAMPLES {
            // 每 5 帧一帧 2048：20% 吸附，超过 10% 上限。
            let a = if k % 5 == 0 { 2048 } else { 2040 };
            w.push(input([a, 2040, 2040]));
        }
        assert_eq!(w.finish(), Err(OffsetFault::BadWindow));
    }

    #[test]
    fn window_rejects_physical_envelope_violation() {
        let mut w = OffsetWindow::new();
        for _ in 0..OFFSET_WINDOW_SAMPLES {
            w.push(input([1990, 2040, 2040]));
        }
        assert_eq!(w.finish(), Err(OffsetFault::OutOfRange));
    }

    #[test]
    fn settle_and_state_mismatch_helpers() {
        assert!(window_settled([-12, -8, -6], [-13, -8, -6]));
        assert!(!window_settled([-12, -8, -6], [-15, -8, -6]));
        assert!(state_mismatch([-5, 0, 0], [-5, 0, 1]));
        assert!(!state_mismatch([-12, -8, -6], [-5, 0, 1]));
    }

    #[test]
    fn dual_window_never_settles_on_first_window() {
        let mut settler = DualWindowSettler::new();
        assert_eq!(settler.step([-12, -8, -6]), None);
    }

    #[test]
    fn dual_window_settles_on_second_matching_window() {
        let mut settler = DualWindowSettler::new();
        let w1 = [-12, -8, -6];
        let w2 = [-13, -8, -5];
        assert_eq!(settler.step(w1), None);
        assert_eq!(settler.step(w2), Some(w2));
    }

    #[test]
    fn dual_window_replaces_diverging_baseline_and_settles_later() {
        let mut settler = DualWindowSettler::new();
        let w1 = [-12, -8, -6];
        let w2 = [-20, -8, -6];
        let w3 = [-20, -7, -6];
        assert_eq!(settler.step(w1), None);
        assert_eq!(settler.step(w2), None);
        assert_eq!(settler.step(w3), Some(w3));
    }

    #[test]
    fn pick_prefers_higher_seq_and_is_deterministic_on_tie() {
        let a = sample(3);
        let b = sample(4);
        assert_eq!(pick(Some(a), Some(b)), Some(b));
        assert_eq!(pick(Some(b), Some(a)), Some(b));
        assert_eq!(pick(Some(a), Some(a)), Some(a));
        assert_eq!(pick(None, Some(a)), Some(a));
        assert_eq!(pick(Some(b), None), Some(b));
        assert_eq!(pick(None, None), None);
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

        fn u16(&mut self) -> u16 {
            (self.next_u64() >> 48) as u16
        }

        fn u32(&mut self) -> u32 {
            (self.next_u64() >> 32) as u32
        }

        fn i16(&mut self) -> i16 {
            self.u16() as i16
        }

        fn record(&mut self) -> CalibRecord {
            CalibRecord {
                seq: self.u32(),
                board_uid: [self.u32(), self.u32(), self.u32()],
                offset_enable_lsb: [self.i16(), self.i16(), self.i16()],
                offset_safe_off_lsb: [self.i16(), self.i16(), self.i16()],
                gain_q14: [self.u16(), self.u16()],
                ovp_mv: self.u16(),
            }
        }
    }

    /// 在随机字节位置翻转 1 bit，模拟写一半掉电或位翻转。
    fn corrupt(bytes: [u8; CALIB_RECORD_BYTES], rng: &mut PropRng) -> [u8; CALIB_RECORD_BYTES] {
        let mut out = bytes;
        let at = (rng.next_u64() % CALIB_RECORD_BYTES as u64) as usize;
        let bit = (rng.next_u64() % 8) as u32;
        if let Some(cell) = out.get_mut(at) {
            *cell ^= 1 << bit;
        }
        out
    }

    #[test]
    fn prop_record_roundtrip_and_single_bit_flips_10k() {
        let mut rng = PropRng::new(0x00CA_11B0_0001);
        for case in 0..10_000 {
            let rec = rng.record();
            let raw = rec.encode();
            assert_eq!(CalibRecord::decode(&raw), Ok(rec), "roundtrip case {case}");
        }

        // 512 个位位置逐一翻转：魔数/版本/CRC 或 CRC 覆盖字节必然拒绝，绝不静默接受。
        for case in 0..32 {
            let rec = rng.record();
            let raw = rec.encode();
            assert_eq!(CalibRecord::decode(&raw), Ok(rec));
            for byte in 0..CALIB_RECORD_BYTES {
                for bit in 0..8 {
                    let mut bad = raw;
                    let Some(cell) = bad.get_mut(byte) else {
                        panic!("record byte {byte} out of range");
                    };
                    *cell ^= 1 << bit;
                    assert!(
                        CalibRecord::decode(&bad).is_err(),
                        "bit flip accepted: case {case} byte {byte} bit {bit}"
                    );
                }
            }
        }
    }

    #[test]
    fn prop_dual_slot_selection_10k() {
        let mut rng = PropRng::new(0x00CA_11B0_0002);
        let uid = [rng.u32(), rng.u32(), rng.u32()];
        let foreign = [rng.u32(), rng.u32(), rng.u32()];
        let mut both_valid = 0usize;
        let mut corrupted = 0usize;

        for _ in 0..10_000 {
            let seq_a = rng.u32();
            let seq_b = rng.u32();
            let mut rec_a = rng.record();
            rec_a.seq = seq_a;
            rec_a.board_uid = uid;
            let mut rec_b = rng.record();
            rec_b.seq = seq_b;
            rec_b.board_uid = uid;

            let raw_a = match rng.next_u64() % 6 {
                0 => corrupt(rng.record().encode(), &mut rng),
                1 => {
                    let mut foreign_rec = rec_a;
                    foreign_rec.board_uid = foreign;
                    foreign_rec.encode()
                }
                2 => corrupt(rec_a.encode(), &mut rng),
                _ => rec_a.encode(),
            };
            let raw_b = match rng.next_u64() % 6 {
                0 => corrupt(rng.record().encode(), &mut rng),
                1 => {
                    let mut foreign_rec = rec_b;
                    foreign_rec.board_uid = foreign;
                    foreign_rec.encode()
                }
                3 => corrupt(rec_b.encode(), &mut rng),
                _ => rec_b.encode(),
            };

            // 只有 CRC/魔数/版本通过且 UID 匹配本板的槽才进入选择。
            let slot_a = CalibRecord::decode(&raw_a)
                .ok()
                .filter(|rec| rec.board_uid == uid);
            let slot_b = CalibRecord::decode(&raw_b)
                .ok()
                .filter(|rec| rec.board_uid == uid);
            if CalibRecord::decode(&raw_a).is_err() || CalibRecord::decode(&raw_b).is_err() {
                corrupted += 1;
            }
            let picked = pick(slot_a, slot_b);

            match (slot_a, slot_b) {
                (None, None) => assert!(picked.is_none()),
                (Some(a), None) => assert_eq!(picked, Some(a)),
                (None, Some(b)) => assert_eq!(picked, Some(b)),
                (Some(a), Some(b)) => {
                    both_valid += 1;
                    let want = if b.seq > a.seq { b } else { a };
                    assert_eq!(picked, Some(want), "seq a={} b={}", a.seq, b.seq);
                    assert_eq!(picked.map(|rec| rec.board_uid), Some(uid));
                }
            }
        }

        assert!(both_valid > 100, "both-valid coverage: {both_valid}");
        assert!(corrupted > 100, "corrupt-slot coverage: {corrupted}");
    }
}
