//! 物理参数导出：把编译期常量摊平成零依赖 JSON，并做机械自校验。
//!
//! 键名与量纲固定，MATLAB 侧按同名键读取；`verify_sim_params_json` 用同一张
//! 常量表反查，任何一侧改了数值都会立刻失败，而不是等到台架才发现模型对不上。

use algorithms::motor::config_motor as motor;
use algorithms::motor::config_policy as policy;
use contracts::joint::config_budget as budget;
use contracts::motor::config_hw as hw;

use crate::FRONTEND_TAU_S;

/// 电机到关节的减速比（铭牌 8:1）。
pub const GEAR_RATIO: f64 = 8.0;

/// 参数表中的单个值：整数按十进制原样写出，浮点保留最短往返表示。
#[derive(Clone, Copy, Debug, PartialEq)]
enum Param {
    /// 整数，比较时要求逐位相等。
    Int(i64),
    /// `f32` 常量，按 `f32` 最短表示写 JSON。
    F32(f32),
    /// `f64` 派生量（例如电压圆半径）。
    F64(f64),
}

impl Param {
    const fn as_f64(self) -> f64 {
        match self {
            Self::Int(value) => value as f64,
            Self::F32(value) => value as f64,
            Self::F64(value) => value,
        }
    }
}

/// 参数表唯一来源：顺序即 JSON 输出顺序。
fn expected_params() -> Vec<(&'static str, Param)> {
    let max_volts_per_vbus = (2.0 * f64::from(hw::D_MAX) - 1.0) / 3.0_f64.sqrt();
    vec![
        (
            "isr_period_us",
            Param::Int(i64::from(budget::ISR_PERIOD_US)),
        ),
        ("pwm_arr", Param::Int(i64::from(hw::PWM_ARR))),
        (
            "pwm_half_period_ns",
            Param::Int(i64::from(hw::PWM_HALF_PERIOD_NS)),
        ),
        (
            "pwm_deadtime_ns",
            Param::Int(i64::from(hw::PWM_DEADTIME_NS)),
        ),
        (
            "sample_window_min_ns",
            Param::Int(i64::from(hw::SAMPLE_WINDOW_MIN_NS)),
        ),
        ("d_max", Param::F32(hw::D_MAX)),
        ("tls_cal_d_max", Param::F32(policy::TLS_CAL_D_MAX)),
        ("max_volts_per_vbus", Param::F64(max_volts_per_vbus)),
        ("vbus_nominal_v", Param::F64(crate::VBUS_V)),
        ("vref_v", Param::F32(hw::VREF_V)),
        (
            "adc_full_scale_code",
            Param::Int(i64::from(hw::ADC_FULL_SCALE_CODE as u16)),
        ),
        (
            "adc_midscale_code",
            Param::Int(i64::from(hw::ADC_MIDSCALE_CODE as u16)),
        ),
        ("sox_volts_per_amp", Param::F32(hw::SOX_VOLTS_PER_AMP)),
        ("sox_amps_per_lsb", Param::F32(hw::SOX_AMPS_PER_LSB)),
        (
            "frontend_tau_ns",
            Param::Int((FRONTEND_TAU_S * 1.0e9).round() as i64),
        ),
        ("r_ohm", Param::F32(motor::R_OHM)),
        ("l_h", Param::F32(motor::L_H)),
        ("pole_pairs", Param::Int(i64::from(motor::POLE_PAIRS))),
        ("kt_nm_per_a", Param::F32(motor::KT_NM_PER_A)),
        ("flux_wb", Param::F32(motor::FLUX_WB)),
        (
            "rotor_inertia_kg_m2",
            Param::F32(motor::ROTOR_INERTIA_KG_M2),
        ),
        ("gear_ratio", Param::F64(GEAR_RATIO)),
        ("current_bw_rad_s", Param::F32(policy::CURRENT_BW_RAD_S)),
        (
            "tls_window_samples",
            Param::Int(i64::from(policy::TLS_WINDOW_SAMPLES)),
        ),
        (
            "tls_rail_low_code",
            Param::Int(i64::from(policy::TLS_RAIL_LOW_CODE)),
        ),
        (
            "tls_rail_high_code",
            Param::Int(i64::from(policy::TLS_RAIL_HIGH_CODE)),
        ),
        (
            "tls_max_step_code",
            Param::Int(i64::from(policy::TLS_MAX_STEP_CODE)),
        ),
        ("tls_pe_ratio_min", Param::F32(policy::TLS_PE_RATIO_MIN)),
        ("tls_pe_lam1_min_a2", Param::F32(policy::TLS_PE_LAM1_MIN_A2)),
        (
            "tls_pe_lam3_ratio_max",
            Param::F32(policy::TLS_PE_LAM3_RATIO_MAX),
        ),
        ("tls_gain_min", Param::F32(policy::TLS_GAIN_MIN)),
        ("tls_gain_max", Param::F32(policy::TLS_GAIN_MAX)),
        ("tls_max_rate_per_s", Param::F32(policy::TLS_MAX_RATE_PER_S)),
        ("tls_max_jump_gain", Param::F32(policy::TLS_MAX_JUMP_GAIN)),
        (
            "tls_max_cumulative_drift",
            Param::F32(policy::TLS_MAX_CUMULATIVE_DRIFT),
        ),
        (
            "tls_consistent_windows",
            Param::Int(i64::from(policy::TLS_CONSISTENT_WINDOWS)),
        ),
        (
            "tls_consistent_diff_max",
            Param::F32(policy::TLS_CONSISTENT_DIFF_MAX),
        ),
        (
            "tls_holdout_reduction_min",
            Param::F32(policy::TLS_HOLDOUT_REDUCTION_MIN),
        ),
        ("tls_rho_fault_max", Param::F32(policy::TLS_RHO_FAULT_MAX)),
        (
            "tls_residual_fault_a",
            Param::F32(policy::TLS_RESIDUAL_FAULT_A),
        ),
    ]
}

/// 渲染扁平 JSON 对象；数字直接取自编译期常量，不做别名或换算。
pub fn render_sim_params_json() -> String {
    let entries = expected_params();
    let mut out = String::from("{");
    for (index, (key, value)) in entries.iter().enumerate() {
        if index > 0 {
            out.push(',');
        }
        out.push('"');
        out.push_str(key);
        out.push_str("\":");
        match value {
            Param::Int(number) => out.push_str(&number.to_string()),
            Param::F32(number) => out.push_str(&number.to_string()),
            Param::F64(number) => out.push_str(&number.to_string()),
        }
    }
    out.push('}');
    out
}

/// 校验扁平 JSON 与编译期常量一致：浮点相对误差 ≤ 1e-6，整数逐位相等。
pub fn verify_sim_params_json(json: &str) -> Result<(), String> {
    let entries = expected_params();
    let body = json
        .trim()
        .strip_prefix('{')
        .and_then(|rest| rest.strip_suffix('}'))
        .ok_or_else(|| "参数 JSON 不是单个扁平对象".to_string())?;
    let mut seen = vec![false; entries.len()];
    if !body.trim().is_empty() {
        for pair in body.split(',') {
            let (key_raw, value_raw) = pair
                .split_once(':')
                .ok_or_else(|| format!("字段 `{}` 缺少冒号", pair.trim()))?;
            let key = key_raw.trim().trim_matches('"');
            let value = value_raw.trim();
            let Some(position) = entries.iter().position(|(name, _)| *name == key) else {
                return Err(format!("未知键 `{key}`"));
            };
            if seen.get(position).copied().unwrap_or(false) {
                return Err(format!("重复键 `{key}`"));
            }
            if let Some(slot) = seen.get_mut(position) {
                *slot = true;
            }
            let Some((_, expected)) = entries.get(position) else {
                return Err(format!("键 `{key}` 越界"));
            };
            check_value(key, value, *expected)?;
        }
    }
    for (position, (key, _)) in entries.iter().enumerate() {
        if !seen.get(position).copied().unwrap_or(false) {
            return Err(format!("缺少键 `{key}`"));
        }
    }
    Ok(())
}

fn check_value(key: &str, text: &str, expected: Param) -> Result<(), String> {
    match expected {
        Param::Int(want) => {
            let got: i64 = text
                .parse()
                .map_err(|_| format!("键 `{key}` 不是整数：`{text}`"))?;
            if got == want {
                Ok(())
            } else {
                Err(format!("键 `{key}`：{got} != {want}"))
            }
        }
        Param::F32(_) | Param::F64(_) => {
            let got: f64 = text
                .parse()
                .map_err(|_| format!("键 `{key}` 不是浮点数：`{text}`"))?;
            let want = expected.as_f64();
            if !got.is_finite() || !want.is_finite() {
                return Err(format!("键 `{key}` 不是有限数：`{text}`"));
            }
            let scale = want.abs().max(1.0e-12);
            if (got - want).abs() <= 1.0e-6 * scale {
                Ok(())
            } else {
                Err(format!("键 `{key}`：{got} 与 {want} 超出 1e-6 相对误差"))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{render_sim_params_json, verify_sim_params_json};

    #[test]
    fn rendered_params_verify_against_constants() {
        assert_eq!(verify_sim_params_json(&render_sim_params_json()), Ok(()));
    }

    #[test]
    fn tampered_value_is_rejected() {
        let json = render_sim_params_json().replace("\"d_max\":0.8", "\"d_max\":0.9");
        assert!(verify_sim_params_json(&json).is_err());
    }
}
