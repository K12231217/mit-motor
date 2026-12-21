//! 算法策略参数：门限、降额、窗口长度；器件事实在 `contracts::motor::config_hw`。

use contracts::joint::config_budget as budget;
use contracts::joint::protocol_icd::{NODE_ADDR_MAX, NODE_ADDR_MIN};
use contracts::motor::config_hw as hw;

pub const CURRENT_BW_RAD_S: f32 = 1_000.0;
/// 电压矢量上限系数 `max_v_mag = VOLTAGE_MARGIN·vbus/√3`，与 SVPWM 逐相上限同源。
pub const VOLTAGE_MARGIN: f32 = hw::D_MAX;
pub const SUPERVISOR_TASK_STALL_US: u32 = 20 * budget::ISR_PERIOD_US;
/// 零偏的**绝对合法包络**（相对中点码），用于 `set_zero_lsb` 与槽包络校验（LSB）。
pub const ZERO_OFFSET_TOL_LSB: f32 = 512.0;
/// 启动装载时 Flash 存储零偏与本次实测 `boot_offset` 的**一致性容差**（LSB）。
///
/// 与绝对包络 `ZERO_OFFSET_TOL_LSB` 分开：冷热机正常漂移历史实测 ≤4 LSB；
/// 超过即视为 `2048` 堆码等异常，拒绝沿用旧存储零偏（绝不静默覆盖实测）。
pub const BOOT_OFFSET_MATCH_LSB: f32 = 4.0;

const _: () = assert!(CURRENT_BW_RAD_S > 0.0);
const _: () = assert!(VOLTAGE_MARGIN > 0.0 && VOLTAGE_MARGIN <= 1.0);
const _: () = assert!(SUPERVISOR_TASK_STALL_US > budget::ISR_PERIOD_US);
const _: () = assert!(ZERO_OFFSET_TOL_LSB > 0.0 && ZERO_OFFSET_TOL_LSB < hw::ADC_MIDSCALE_CODE);
const _: () = assert!(BOOT_OFFSET_MATCH_LSB > 0.0 && BOOT_OFFSET_MATCH_LSB <= ZERO_OFFSET_TOL_LSB);

/// 方向集中度门限：`R = |mean(unit current)|` 高于它判激励不足。
pub const R_MAX: f32 = 0.995;
/// 信息矩阵规整度下限 `d = det(S)/tr²(S)`。
pub const D_MIN: f32 = 0.01;
/// DC 偏置上限 `z = |A0|·√3/√(G·A1)`。
pub const Z_MAX: f32 = 0.02;
/// 精度门降额：判据 `pred ≤ KAPPA·TARGET_PP`。
pub const KAPPA: f32 = 0.9;
/// χ²(2) 的 99% 分位点。
pub const CHI2_MAX: f32 = 9.21;
pub const LAMBDA: f32 = 0.9995;
pub const GROUP_SAMPLES: u32 = 200;
pub const RESIDUAL_K_SIGMA: f32 = 8.0;
pub const GROUP_SSE_MIN_SAMPLES: u32 = 20;
pub const WINDOW_SAMPLES: u32 = 2_000;
pub const N_EQ_MAX: u32 = 3_999;
pub const PRED_P99_OVER_PRED: f32 = 2.3;
pub const TARGET_PP: f32 = 0.5;
pub const AMP_FLOOR_LOW_AMPS: f32 = 0.14;
pub const AMP_FLOOR_LOW_PP: f32 = 0.5;
pub const AMP_FLOOR_HIGH_AMPS: f32 = 0.55;
pub const AMP_FLOOR_HIGH_PP: f32 = 0.05;
pub const INVALID_SAMPLE_LIMIT: u16 = 8;
pub const CALIB_TICK_MS: u32 = 10;
/// 170 MHz / 32 = 5.3125 MHz；10.625 MHz 实测有偶发 CRC 错。
pub const ENC_SPI_HZ: u32 = 5_312_500;
/// 编码器任务的绝对节拍；与 20 kHz ISR 解耦，帧判据按此周期标定。
pub const ENC_CTRL_PERIOD_US: u32 = 500;
pub const ENC_MECH_RPM_MAX: f32 = 320.0;
pub const POLE_PAIRS: u32 = crate::motor::config_motor::POLE_PAIRS;
pub const THETA_E_MAX_DEG: u32 = 30;
/// 只盲推一拍（500 µs）；第二帧连续丢失即锁存。
pub const MAX_BLIND_US: u32 = ENC_CTRL_PERIOD_US;
pub const ENC_MAX_MISS: u8 = (MAX_BLIND_US / ENC_CTRL_PERIOD_US) as u8;
/// 单周期最大真实转角预算 `B = jump_limit_lsb(ENC_MECH_RPM_MAX, ENC_CTRL_PERIOD_US)`。
pub const B_MAX_LSB: u16 = 48;
/// ISR 外推上限与盲推拍数同源：`(ENC_MAX_MISS + 1)` 个控制周期。
pub const ENC_EXTRAP_MAX_US: u32 = (ENC_MAX_MISS as u32 + 1) * ENC_CTRL_PERIOD_US;
pub const ENC_ZERO_FRAME_LIMIT: u8 = 8;
pub const ENC_MAG_WARN_LIMIT: u8 = 20;
pub const ENC_FAIL_LATCH_FRAMES: u8 = 2;
pub const ENC_JUMP_MARGIN_LSB: u8 = 4;
pub const VBUS_UVLO_MV: u32 = 7_000;
pub const VBUS_UVLO_RAW: u16 = (VBUS_UVLO_MV as f32 / hw::VBUS_MV_PER_LSB + 0.5) as u16;

pub const VBUS_OVP_MV: u32 = 27_000;
pub const VBUS_OVP_RAW: u16 = (VBUS_OVP_MV as f32 / hw::VBUS_MV_PER_LSB + 0.5) as u16;
pub const VBUS_OVP_ENABLED: bool = true;

const _: () = assert!(VBUS_UVLO_RAW > 0 && VBUS_UVLO_RAW < VBUS_OVP_RAW);
const _: () = assert!(VBUS_OVP_RAW > 0 && VBUS_OVP_RAW < 4095);

/// 故障清除前要求的无故障持续时长。
pub const FAULT_CLEAR_HOLD_US: u32 = 500_000;
/// 故障清除期间单相电流绝对上限。
pub const FAULT_CLEAR_MAX_AMPS: f32 = 1.0;
/// 本节点 Classic CAN 地址（1..=127）。
pub const CAN_NODE_ADDR: u8 = 1;
pub const DO_LSB_HALF_WIDTH: f32 = 0.5;
pub const DO2_LSB2: f32 = (2.0 * DO_LSB_HALF_WIDTH) * (2.0 * DO_LSB_HALF_WIDTH) / 12.0;
pub const TLS_WINDOW_SAMPLES: u32 = 256;
pub const TLS_RAIL_LOW_CODE: u16 = 64;
pub const TLS_RAIL_HIGH_CODE: u16 = 4_032;
pub const TLS_MAX_STEP_CODE: u16 = 1_024;
pub const TLS_PE_RATIO_MIN: f32 = 0.03;
pub const TLS_PE_LAM1_MIN_A2: f32 = 0.04;
pub const TLS_PE_LAM3_RATIO_MAX: f32 = 0.02;
pub const TLS_GAIN_MIN: f32 = 0.92;
pub const TLS_GAIN_MAX: f32 = 1.08;
pub const TLS_MAX_RATE_PER_S: f32 = 0.01;
pub const TLS_TICK_DT_S: f32 = budget::ISR_PERIOD_US as f32 / 1_000_000.0;
pub const TLS_WINDOW_DT_S: f32 = TLS_WINDOW_SAMPLES as f32 * TLS_TICK_DT_S;
pub const TLS_MAX_JUMP_GAIN: f32 = 0.01;
pub const TLS_MAX_CUMULATIVE_DRIFT: f32 = 0.02;
pub const TLS_CONSISTENT_WINDOWS: u8 = 5;
pub const TLS_CONSISTENT_DIFF_MAX: f32 = 0.004;
pub const TLS_HOLDOUT_REDUCTION_MIN: f32 = 3.0;
pub const TLS_CAL_D_MAX: f32 = 0.75;
pub const TLS_RHO_FAULT_MAX: f32 = 0.115;
pub const TLS_RESIDUAL_FAULT_A: f32 = 0.40;

const _: () = assert!(TLS_WINDOW_SAMPLES > 0);
const _: () = assert!(TLS_RAIL_LOW_CODE < TLS_RAIL_HIGH_CODE);
const _: () = assert!(TLS_RAIL_HIGH_CODE < 4_095);
const _: () = assert!(TLS_MAX_STEP_CODE > 0);
const _: () = assert!(TLS_PE_RATIO_MIN > 0.0 && TLS_PE_RATIO_MIN < 1.0);
const _: () = assert!(TLS_PE_LAM1_MIN_A2 > 0.0);
const _: () = assert!(TLS_PE_LAM3_RATIO_MAX > 0.0);
const _: () = assert!(TLS_PE_LAM3_RATIO_MAX < TLS_PE_RATIO_MIN);
const _: () = assert!(TLS_GAIN_MIN > 0.0 && TLS_GAIN_MIN < 1.0);
const _: () = assert!(TLS_GAIN_MAX > 1.0);
const _: () = assert!(TLS_MAX_RATE_PER_S > 0.0);
const _: () = assert!(TLS_MAX_JUMP_GAIN > TLS_MAX_RATE_PER_S * TLS_TICK_DT_S);
const _: () = assert!(TLS_MAX_CUMULATIVE_DRIFT > TLS_MAX_JUMP_GAIN);
const _: () = assert!(TLS_MAX_CUMULATIVE_DRIFT < TLS_GAIN_MAX - 1.0);
const _: () = assert!(TLS_CONSISTENT_WINDOWS >= 2);
const _: () = assert!(TLS_CONSISTENT_DIFF_MAX > 0.0);
const _: () = assert!(TLS_HOLDOUT_REDUCTION_MIN > 1.0);
const _: () = assert!(TLS_CAL_D_MAX > 0.5 && TLS_CAL_D_MAX < hw::D_MAX);
const _: () = assert!(TLS_TICK_DT_S > 0.0);
const _: () = assert!(TLS_RHO_FAULT_MAX > 0.0 && TLS_RHO_FAULT_MAX < 1.0);
const _: () = assert!(TLS_RESIDUAL_FAULT_A > 0.0);

const _: () = assert!(R_MAX < 1.0);
const _: () = assert!(D_MIN > 0.0);
const _: () = assert!(Z_MAX > 0.0);
const _: () = assert!(KAPPA < 1.0);
const _: () = assert!(LAMBDA < 1.0);
const _: () = assert!(CHI2_MAX > 0.0);
const _: () = assert!(GROUP_SAMPLES > 0);
const _: () = assert!(RESIDUAL_K_SIGMA > 0.0);
const _: () = assert!(GROUP_SSE_MIN_SAMPLES > 0 && GROUP_SSE_MIN_SAMPLES < GROUP_SAMPLES);
const _: () = assert!(WINDOW_SAMPLES > GROUP_SAMPLES);
const _: () = assert!(N_EQ_MAX >= WINDOW_SAMPLES);
const _: () = assert!(ENC_MECH_RPM_MAX > 0.0);
const _: () = assert!(POLE_PAIRS > 0);
const _: () = assert!(THETA_E_MAX_DEG > 0 && THETA_E_MAX_DEG <= 90);
const _: () = assert!(ENC_SPI_HZ > 0 && ENC_SPI_HZ <= hw::ENC_SPI_MAX_HZ);
const _: () = assert!(ENC_ZERO_FRAME_LIMIT > ENC_FAIL_LATCH_FRAMES);
const _: () = assert!(ENC_MAG_WARN_LIMIT > ENC_FAIL_LATCH_FRAMES);
const _: () = assert!(ENC_CTRL_PERIOD_US > 0);
const _: () = assert!(MAX_BLIND_US == ENC_MAX_MISS as u32 * ENC_CTRL_PERIOD_US);
const _: () = assert!(ENC_MAX_MISS > 0);
const _: () = assert!(ENC_EXTRAP_MAX_US == (ENC_MAX_MISS as u32 + 1) * ENC_CTRL_PERIOD_US);
// 跳变界不得小于一个控制周期内真实可能走过的机械计数（否则真转速被误判）。
const _: () = assert!(
    (B_MAX_LSB as f32 - ENC_JUMP_MARGIN_LSB as f32)
        >= ENC_MECH_RPM_MAX / 60.0
            * hw::ENC_COUNTS_PER_REV as f32
            * ENC_CTRL_PERIOD_US as f32
            * 1e-6
);
const _: () = assert!(DO_LSB_HALF_WIDTH > 0.0);
const _: () = assert!(FAULT_CLEAR_HOLD_US > budget::CAN_TIMEOUT_MS as u32 * 1_000);
const _: () = assert!(FAULT_CLEAR_MAX_AMPS > 0.0);
const _: () = assert!(CAN_NODE_ADDR >= NODE_ADDR_MIN && CAN_NODE_ADDR <= NODE_ADDR_MAX);

// 混叠底线：恢复帧跳变界必须小于半个电周期对应的机械计数。
const _: () = assert!(
    ((ENC_MAX_MISS as u32 + 1) * B_MAX_LSB as u32)
        < (hw::ENC_COUNTS_PER_REV as u32) / (2 * POLE_PAIRS)
);
// 电角度底线：盲推期间真实可能走过的电角 ≤ THETA_E_MAX_DEG。
const _: () = assert!(
    ((ENC_MAX_MISS as u32 + 1) * B_MAX_LSB as u32 * POLE_PAIRS * 360)
        <= THETA_E_MAX_DEG * hw::ENC_COUNTS_PER_REV as u32
);

#[cfg(test)]
mod tests {
    use super::*;

    fn code_for_mv(mv: u32) -> u16 {
        (mv as f32 / hw::VBUS_MV_PER_LSB + 0.5) as u16
    }

    #[test]
    fn uvlo_raw_maps_back_within_one_lsb() {
        let mv = f32::from(VBUS_UVLO_RAW) * hw::VBUS_MV_PER_LSB;
        let err = (mv - VBUS_UVLO_MV as f32).abs();
        assert!(err <= hw::VBUS_MV_PER_LSB, "uvlo={mv} mV err={err} mV");
    }

    #[test]
    fn uvlo_rejects_backfeed_and_admits_live_bus() {
        let backfeed = code_for_mv(2_560);
        assert!(backfeed < VBUS_UVLO_RAW, "2.56 V raw={backfeed}");
        for mv in [7_100, 24_000] {
            let raw = code_for_mv(mv);
            assert!(
                (VBUS_UVLO_RAW..VBUS_OVP_RAW).contains(&raw),
                "{mv} mV raw={raw} uvlo={VBUS_UVLO_RAW} ovp={VBUS_OVP_RAW}"
            );
        }
    }
}
