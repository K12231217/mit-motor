//! 器件事实与电气硬约束。
//!
//! 只放两类数：手册/需求文档直接给出的量，以及由它们**唯一推出**的时序约束。改任何
//! 一条都会让电路或时序物理上不成立，所以每条都带来源，文件末尾用编译期断言把互相
//! 矛盾钉成编译错误。门限、降额与容量预算不在这里：预算见
//! [`crate::joint::config_budget`]，策略见 `algorithms::motor::config_policy`。

use crate::joint::config_budget::{ISR_PERIOD_US, SYS_CLK_HZ};

/// 板载 HSE 频率，单位 Hz（HR-301）。
pub const HSE_HZ: u32 = 16_000_000;

/// TIM1 互补输出死区，单位 ns。
///
/// HR-302 建议 200–500 ns，按 MP6540HA 手册（`t_rise≈73 ns`、`t_fall≈75 ns` 且内置 `H/H→Hi-Z`
/// 互锁）取 200 ns（`DTG = 34`，2.7× 开关边沿余量），将低速死区压降从 240 mV 压至 96 mV。
pub const PWM_DEADTIME_NS: u32 = 200;

/// 采样窗口下限，单位 ns。
///
/// 推导（HR-202 + HR-303，不是手册直接给的值）：MP6540HA 低边开通到 `SOx` 稳定
/// 2.0 µs（hardware-facts.md §2.3，前端 τ ≈ 260 ns = (2495 + 100) Ω × 100 pF，
/// 不是瓶颈）+ ADC 采样 92.5 cyc @ 42.5 MHz = 2.176 µs + 转换 12.5 cyc = 0.294 µs
/// = 4.47 µs，再留 0.5 µs 余量 ⇒ 5.0 µs。
///
/// 采样时间寄存器写的是 0b101：`stm32-metapac` 15.0.0 的 `adc_v4::SampleTime`
/// 把 0b101 命名为 `CYCLES64_5`，但 STM32G4（RM0440）该编码实际是 **92.5 cycles**；
/// 命名与硅片事实不一致，以 RM0440 为准。当前 `bsp::motor::bus_adc` 即用该编码。
pub const SAMPLE_WINDOW_MIN_NS: u32 = 5_000;

/// PWM 半周期，单位 ns（中心对齐 20 kHz，HR-302：ARR = 4250 @ 170 MHz）。
///
/// 中心对齐时一个 50 µs 周期有两次低边共导窗口，各占半个周期。
pub const PWM_HALF_PERIOD_NS: u32 = ISR_PERIOD_US * 1_000 / 2;

/// TIM1 中心对齐 PWM 的自动重装值（HR-302：20 kHz @ 42.5 MHz）。
///
/// 这是输出边界唯一允许的满量程；`svpwm` 与遥测换算都从这里取，不再由调用方传。
pub const PWM_ARR: u16 = 4_250;

/// 高边占空比上限的千分比整数源（`D_MAX` 由它派生，避免 const 上下文里的 f32 镜像）。
const D_MAX_PERMILLE: u32 = 800;

/// 高边占空比上限。
///
/// 由 [`SAMPLE_WINDOW_MIN_NS`] 反推：`1 - 5.0/25 = 0.80`（半周期 25 µs）。HR-305 的
/// 3 µs / 90 % 是同一约束的下限版本，这里取更严的值。超过它，半周期内留给低边采样
/// 的窗口不足 5 µs。40 kHz 载波会把上限压到 0.60，已按电机参数评估后回退 20 kHz。
pub const D_MAX: f32 = D_MAX_PERMILLE as f32 / 1000.0;

/// 电流采样对（ADC1/2 与 ADC3/4）的固定偏斜上限，单位 ns。
///
/// **目标值，不是器件保证**：E2 要求同一相的两路采样时刻对齐到 50 ns 内，靠固件
/// 同时触发与走线等长保证；实测值进遥测（HR-201/HR-202）。
pub const ADC_PAIR_SKEW_MAX_NS: u16 = 50;

/// ADC 参考电压，单位 V（VREF+ = TL431 2.5 V，不是 3V3）。
///
/// 2026-11-27 实测：U1.28（VREF+）= 2.4948 V，六点 1.2474 V。
/// 本板没有 TP4：`Schematic14_1` 网表只导出 TP1/TP2（DAC）与 TP3（未连接），
/// VREF+ 只能直接在 U1.28 测量。R11 = 470 Ω 位于 VDDA–VREF+ 之间，不在 `SOx` 分压内。
pub const VREF_V: f32 = 2.5;

/// 12 bit ADC 的满量程码数（`2^12`）。
pub const ADC_FULL_SCALE_CODE: f32 = 4_096.0;

/// 12 bit ADC 的标称中点码（`VREF/2`）。
///
/// C0 实测零位后由标定档案覆盖；这里是未标定时唯一可用的复位值。
pub const ADC_MIDSCALE_CODE: f32 = 2_048.0;

/// `SOx` 的电流传输比，单位 安培⁻¹（典型 1/9200，范围 1/10500…1/7800）。
///
/// 依据：MP6540HGU-A-Z 数据手册；`hardware-facts.md` §2.2 记录了料号与引脚事实。
pub const SOX_RATIO_PER_AMP: f32 = 1.0 / 9_200.0;

/// `SOx` 节点的戴维南等效负载，单位 Ω。
///
/// 4.99 kΩ/4.99 kΩ 分压偏置的并联值（HR-203），静态偏置 `VREF/2`。
/// 串联 100 Ω 与 100 pF 构成前端低通：τ = (2495 + 100) Ω × 100 pF ≈ 260 ns。
/// R11 = 470 Ω 是 VDDA–VREF+ 的滤波电阻，不属于本分压网络。
pub const SOX_LOAD_OHMS: f32 = 2_495.0;

/// 电流采样标度，单位 V/A：`SOX_RATIO_PER_AMP × SOX_LOAD_OHMS ≈ 0.2712`。
pub const SOX_VOLTS_PER_AMP: f32 = SOX_RATIO_PER_AMP * SOX_LOAD_OHMS;

/// 每 LSB 对应的相电流幅值，单位 A/LSB：`VREF_V / ADC_FULL_SCALE_CODE / SOX_VOLTS_PER_AMP`。
///
/// 数值约 2.25 mA/LSB（HR-203），恒为正标量。方向符号由 [`SOX_CURRENT_SIGN`] 给出。
pub const SOX_AMPS_PER_LSB: f32 = VREF_V / ADC_FULL_SCALE_CODE / SOX_VOLTS_PER_AMP;

/// `SOx` 电流检测极性（流入电机相线为正）：`-1.0`。
///
/// MP6540HA 手册 Figure 2 定义 `VSOUT = VREF + ILOAD·RTERM/9200`，其中 `ILOAD` 从 `Sx`
/// 经低边流入 GND（流出电机）；故流入电机的正相电流对应 `code < offset`。
/// 2026-12-08 WK4310 定子实板闭环实锤：正号形成正反馈，`-1.0` 稳锁目标电流。
pub const SOX_CURRENT_SIGN: f32 = -1.0;

/// 帧长，单位 bit（24）。
///
/// MT6701 数据手册：24 bit 绝对角输出帧 = 14 bit 角度 + 4 bit 状态 + 6 bit CRC。
pub const ENC_FRAME_BITS: u8 = 24;

/// 角度位宽，单位 bit（14）。
pub const ENC_ANGLE_BITS: u8 = 14;

/// 磁场强度位宽，单位 bit（4）。
pub const ENC_MAG_BITS: u8 = 4;

/// CRC 位宽，单位 bit（6）。
pub const ENC_CRC_BITS: u8 = 6;

/// CRC-6 生成多项式 `x^6 + x + 1`（含最高位，`0b1000011`）。
pub const ENC_CRC_POLY: u8 = 0x43;

/// 每圈角度计数：`2^14 = 16384`，即 16384 计数 = 2π。
pub const ENC_COUNTS_PER_REV: u16 = 1 << ENC_ANGLE_BITS;

/// MT6701 SPI 时钟上限，单位 Hz：`t_CLK ≥ 64 ns` ⇒ 15.625 MHz。
///
/// 这是器件侧上限。实际分频选择（PCLK/16 = 10.625 MHz）是策略，见
/// `algorithms::motor::config_policy::ENC_SPI_HZ`。
pub const ENC_SPI_MAX_HZ: u32 = 1_000_000_000 / 64;

/// 母线分压上臂，单位 欧姆（网表 R15 = 100 kΩ，`Schematic14_1`）。
pub const VBUS_DIV_HIGH_OHM: u32 = 100_000;
/// 母线分压下臂，单位 欧姆（网表 R23 = 8.06 kΩ）。
pub const VBUS_DIV_LOW_OHM: u32 = 8_060;

/// 母线电压每 LSB，单位 mV：
/// `VREF / 4096 × (R_high + R_low) / R_low`。
///
/// 由网表阻值与 2.5 V 参考推出，不依赖标定；单点实测用来验证它
/// （`cargo xtask hil` 的 `vbus` 行 vs 电源设定值）。
///
/// 前端：R15 = 100 kΩ、R23 = 8.06 kΩ、R21 = 100 Ω、C23 = 100 nF，τ ≈
/// (100 kΩ∥8.06 kΩ + 100 Ω) × 100 nF ≈ 0.756 ms，母线阶跃后需约 5τ 才稳定。
/// 当前板上 D2（BAT54S）已物理拆除：`VBUS_ADC` 没有钳位二极管，Wave 2 启动
/// 必须做母线电压合理性检查（超量程或贴轨即拒绝使能），不得假设有外部保护。
pub const VBUS_MV_PER_LSB: f32 = VREF_V * 1_000.0 / ADC_FULL_SCALE_CODE
    * (VBUS_DIV_HIGH_OHM + VBUS_DIV_LOW_OHM) as f32
    / VBUS_DIV_LOW_OHM as f32;

const _: () = assert!(VBUS_MV_PER_LSB > 7.0 && VBUS_MV_PER_LSB < 9.0);

/// Flash bank 2 起始地址，单位 字节。
///
/// 双 bank 模式下两个 bank **不连续**：bank 1 是 `0x0800_0000…0x0800_FFFF`，bank 2 起于
/// `0x0804_0000`，中间 `0x0801_0000…0x0803_FFFF` 是地址空洞。依据：RM0440 Table 7
/// （512/256/128 KB dual bank organization，单 bank 见 Table 8）与 DS12288 §3.4 的
/// `Read-while-write` 特性；本文件的镜像见 `software/firmware/memory.x`。
pub const FLASH_BANK2_BASE: u32 = 0x0804_0000;

/// Flash bank 2 容量，单位 字节（128 KB 器件每 bank 64 KB）。
pub const FLASH_BANK2_BYTES: u32 = 64 * 1024;

/// Flash 页大小，单位 字节（G474 全系 2 KB/页）。
pub const FLASH_PAGE_BYTES: u32 = 2 * 1024;

/// 标定档案单槽占用的页数，单位 页。
///
/// 槽内只放一条定长记录（`board_id` + 版本 + 零位 + 相对增益 + 编码器零偏 + `OVP` +
/// CRC），剩余空间留给同槽的第二份副本，供写中断电时回退。
pub const CALIB_SLOT_PAGES: u32 = 2;

/// 标定档案单槽容量，单位 字节。
pub const CALIB_SLOT_BYTES: u32 = CALIB_SLOT_PAGES * FLASH_PAGE_BYTES;

/// 标定档案 A 槽起始地址，单位 字节。
pub const CALIB_SLOT_A_BASE: u32 = FLASH_BANK2_BASE;

/// 标定档案 B 槽起始地址，单位 字节。
pub const CALIB_SLOT_B_BASE: u32 = FLASH_BANK2_BASE + CALIB_SLOT_BYTES;

// 编译期自检：这些数不许自相矛盾。
const _: () = assert!(D_MAX > 0.0);
const _: () = assert!(D_MAX < 1.0);
const _: () = assert!(ADC_PAIR_SKEW_MAX_NS > 0);

// 采样标度钉在 HR-203 的两个特征值上（0.2712 V/A、2.25 mA/LSB），留 ±1 % 容差：
// 改分压或改参考电压必须同时改这里，否则编译失败。
const _: () = assert!(SOX_VOLTS_PER_AMP > 0.268 && SOX_VOLTS_PER_AMP < 0.274);
const _: () = assert!(SOX_AMPS_PER_LSB > 0.002_23 && SOX_AMPS_PER_LSB < 0.002_28);
const _: () = assert!(SOX_CURRENT_SIGN == -1.0);
const _: () = assert!(ADC_MIDSCALE_CODE * 2.0 == ADC_FULL_SCALE_CODE);

// 硬约束：半周期减去高边占用后必须仍容得下采样窗口。
// `25_000 × (1000 - 800) = 5_000_000 ≥ 1000 × 5_000`。
const _: () = assert!(PWM_HALF_PERIOD_NS * (1000 - D_MAX_PERMILLE) >= 1000 * SAMPLE_WINDOW_MIN_NS);

const _: () = assert!(PWM_HALF_PERIOD_NS * 2 == ISR_PERIOD_US * 1_000);

// HR-302 的死区建议区间；超出即说明要么手册更新，要么写错单位。
const _: () = assert!(PWM_DEADTIME_NS >= 200 && PWM_DEADTIME_NS <= 500);

const _: () = assert!(ENC_FRAME_BITS == ENC_ANGLE_BITS + ENC_MAG_BITS + ENC_CRC_BITS);
const _: () = assert!(ENC_COUNTS_PER_REV == 1 << ENC_ANGLE_BITS);
const _: () = assert!(ENC_CRC_POLY >> ENC_CRC_BITS == 1);
const _: () = assert!(ENC_SPI_MAX_HZ == 15_625_000);

// bank 2 的页几何：整 bank、槽、页三者互相整除，两个槽都落在 bank 2 内且不重叠。
const _: () = assert!(FLASH_BANK2_BASE.is_multiple_of(FLASH_PAGE_BYTES));
const _: () = assert!(FLASH_BANK2_BYTES.is_multiple_of(FLASH_PAGE_BYTES));
const _: () = assert!(CALIB_SLOT_BYTES.is_multiple_of(FLASH_PAGE_BYTES));
const _: () = assert!(2 * CALIB_SLOT_BYTES <= FLASH_BANK2_BYTES);
const _: () = assert!(CALIB_SLOT_B_BASE == CALIB_SLOT_A_BASE + CALIB_SLOT_BYTES);

// Classic CAN 1 Mbit/s 位定时：寄存器值由下列字段唯一推出，`bsp::motor::bus_can` 只搬运。

/// CAN 内核时钟，单位 Hz（`FDCANSEL = PCLK1`，APB1 不分频）。
pub const CAN_KERNEL_HZ: u32 = SYS_CLK_HZ;

/// 经典 CAN 波特率，单位 bit/s。
pub const CAN_BITRATE_BPS: u32 = 1_000_000;

/// `NBTP.NBRP` 字段；实际分频 = 17。
pub const CAN_NBRP: u16 = 16;
/// `NBTP.NTSEG1` 字段；实际 TSEG1 = 7 tq。
pub const CAN_NTSEG1: u8 = 6;
/// `NBTP.NTSEG2` 字段；实际 TSEG2 = 2 tq。
pub const CAN_NTSEG2: u8 = 1;
/// `NBTP.NSJW` 字段；实际 SJW = 2 tq。
pub const CAN_NSJW: u8 = 1;

/// 每 bit 的 tq 数：1 同步 + 7 TSEG1 + 2 TSEG2 = 10。
pub const fn can_tq() -> u32 {
    1 + (CAN_NTSEG1 as u32 + 1) + (CAN_NTSEG2 as u32 + 1)
}

/// 采样点，千分比：8/10 = 800。
pub const fn can_sample_point_permille() -> u32 {
    (1 + CAN_NTSEG1 as u32 + 1) * 1_000 / can_tq()
}

/// `NBTP` 寄存器值：`NSJW<<25 | NBRP<<16 | NTSEG1<<8 | NTSEG2`。
pub const CAN_NBTP: u32 = (CAN_NSJW as u32) << 25
    | (CAN_NBRP as u32) << 16
    | (CAN_NTSEG1 as u32) << 8
    | CAN_NTSEG2 as u32;

// 位定时必须精确命中 1 Mbit/s，且采样点与 SJW 落在物理边界内。
const _: () = assert!(CAN_KERNEL_HZ == 170_000_000);
const _: () = assert!(CAN_KERNEL_HZ.is_multiple_of((CAN_NBRP as u32 + 1) * can_tq()));
const _: () = assert!(CAN_KERNEL_HZ / ((CAN_NBRP as u32 + 1) * can_tq()) == CAN_BITRATE_BPS);
const _: () = assert!(CAN_NTSEG1 > 0 && CAN_NTSEG2 > 0);
const _: () = assert!(CAN_NSJW <= CAN_NTSEG2);
const _: () = assert!(can_sample_point_permille() == 800);
const _: () = assert!(CAN_NBTP == 0x0210_0601);

#[cfg(test)]
mod can_timing_tests {
    use super::*;

    #[test]
    fn timing_hits_declared_rate_and_sample() {
        assert_eq!(can_tq(), 10);
        assert_eq!(
            CAN_KERNEL_HZ / ((CAN_NBRP as u32 + 1) * can_tq()),
            CAN_BITRATE_BPS
        );
        assert_eq!(can_sample_point_permille(), 800);
        assert_eq!(CAN_NBTP, 0x0210_0601);
    }
}
