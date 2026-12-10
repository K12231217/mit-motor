use contracts::motor::config_hw as hw;
use contracts::motor::protocol_safety::ActiveCalibration;
use contracts::motor::protocol_types::PhaseCurrent;

/// 每相零位码、标度与相对增益校正因子 `c ∝ 1/S`（`Σc = 3`）。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SenseParams {
    pub offset_code: [f32; 3],
    pub amps_per_count: f32,
    pub gain: [f32; 3],
}

impl SenseParams {
    pub const fn nominal() -> Self {
        Self {
            offset_code: [hw::ADC_MIDSCALE_CODE; 3],
            amps_per_count: hw::SOX_CURRENT_SIGN * hw::SOX_AMPS_PER_LSB,
            gain: [1.0; 3],
        }
    }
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

/// 一拍原始码 → 三相电流；三相独立换算，共模留给闸门看见。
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
