//! 相电流归算：12 bit 原始码 → 安培。
//!
//! 结构移植自 `okhsunrog/oxifoc@3d48332` 的
//! `oxifoc-core/src/foc/current_sense.rs`（Apache-2.0）：把「码 → 伏 → 安」的除法
//! 折成一个 `amps_per_count`（源码注释：每拍三次 `vdiv` 约 180 周期，折一次即可），
//! 零位以**码**为单位保存，逐相减后缩放。
//!
//! 与源码的差异：MP6540HA 是器件内部电流检测（`SOx` 比例 1/9200 + 板级分压），
//! 没有外部分流电阻与运放增益，因此标度直接来自 `contracts::motor::config_hw`，
//! 不引入 `shunt_ohms`/`opamp_gain` 两个参数。

use contracts::motor::config_hw as hw;
use contracts::motor::protocol_safety::ActiveCalibration;
use contracts::motor::protocol_types::PhaseCurrent;

/// 每相零位码、相对增益与折算后的标度。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SenseParams {
    /// 三相零位码，顺序 A/B/C（C0 取平均后非整数）。
    pub offset_code: [f32; 3],
    /// 每个 ADC 码对应的相电流，单位 A/LSB。
    pub amps_per_count: f32,
    /// 三相增益**校正因子** `c_k ∝ 1/S_k`，对称归一化 `Σ c_k = 3`；未标定时为
    /// `[1.0; 3]`。它直接乘在标称灵敏度 `amps_per_count` 上，把传感器灵敏度
    /// `S_k` 拉回同一相对尺度；共模尺度不可观测。
    pub gain: [f32; 3],
}

impl SenseParams {
    /// 标定缺失时的复位值：`ADC_MIDSCALE_CODE` + HR-203 有符号标度 + 单位增益。
    pub const fn nominal() -> Self {
        Self {
            offset_code: [hw::ADC_MIDSCALE_CODE; 3],
            amps_per_count: hw::SOX_CURRENT_SIGN * hw::SOX_AMPS_PER_LSB,
            gain: [1.0; 3],
        }
    }

    /// 从 S-Plane 发布的标定快照取零位与增益校正因子；标度与极性仍来自器件事实。
    ///
    /// 契约方向唯一：`ActiveCalibration.gain = c ∝ 1/S`，`currents()` 直接相乘。
    pub const fn from_active_calibration(cal: &ActiveCalibration) -> Self {
        Self {
            offset_code: cal.offset_lsb,
            amps_per_count: hw::SOX_CURRENT_SIGN * hw::SOX_AMPS_PER_LSB,
            gain: cal.gain,
        }
    }
}

impl Default for SenseParams {
    fn default() -> Self {
        Self::nominal()
    }
}

/// 一拍原始码 → 三相电流，单位 安培。
///
/// 只接收码数组，不接收 `RawSample3`：拍号与时效判据由采集端负责，归算只做线性换算。
/// 三相独立换算，不做零和修正：共模分量必须留给 `gate` 看见。正电流方向（流入电机）由
/// `hw::SOX_CURRENT_SIGN = -1.0` 折进 `amps_per_count`（MP6540HA 手册 Figure 2 与实板闭环实锤）。
#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
#[inline]
pub fn currents(params: &SenseParams, code: [u16; 3]) -> PhaseCurrent {
    let [code_a, code_b, code_c] = code;
    let [offset_a, offset_b, offset_c] = params.offset_code;
    let [gain_a, gain_b, gain_c] = params.gain;
    let scale = params.amps_per_count;

    PhaseCurrent {
        a_amps: (code_a as f32 - offset_a) * scale * gain_a,
        b_amps: (code_b as f32 - offset_b) * scale * gain_b,
        c_amps: (code_c as f32 - offset_c) * scale * gain_c,
    }
}

#[cfg(test)]
mod tests;
