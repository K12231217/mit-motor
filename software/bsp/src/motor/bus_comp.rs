//! 片上 `COMP6 (PB11) + DAC4_CH2 → TIM1_AF1.BKCMP6E → BDTR.BKE=1` 硬件异步过压关桥。
//!
//! 物理事实（`Netlist_Schematic14_1_2026-11-27.tel` + RM0440 Rev 9）：
//! - `VBUS_ADC` 接 `PB11`，直接是 `COMP6_INP`（`INPSEL = 0`）；前端 RC `7.56 kΩ × 100 nF`
//!   (`τ ≈ 0.756 ms`)，硬件 COMP6 的核心价值是**不依赖 CPU/ISR 存活的异步硬件关桥**。
//! - 参考端钉死在片内 `DAC4_CH2`（`INMSEL = 0b100`），避开 `DAC1` 遥测通道与低阈值 `VREFINT`。
//! - `SYSCFG_CFGR2` 写入 `CLL | SPL | PVDL | ECCL`，使 CPU Lockup / SRAM 校验 / PVD / Flash ECC
//!   硬件直连 TIM1 Break；`BDTR.AOE = 0` 保证绝不自动恢复出力。
//! - `stm32-metapac 15.0.0` 缺少 `COMP6`、`DAC4` 与 `TIM1_AF1` 的类型化寄存器封装，
//!   本模块把这 4 处裸 MMIO 读写集中封口在 `bsp` 白名单内。

use core::ptr::{read_volatile, write_volatile};

use embassy_stm32::pac::{RCC, TIM1};

const SYSCFG_CFGR2_ADDR: usize = 0x4001_0018;
const COMP6_CSR_ADDR: usize = 0x4001_0214;
const TIM1_AF1_ADDR: usize = 0x4001_2C60;
const DAC4_BASE_ADDR: usize = 0x5000_1400;
const DAC4_CR_ADDR: usize = DAC4_BASE_ADDR;
const DAC4_DHR12R2_ADDR: usize = DAC4_BASE_ADDR + 0x14;
const DAC4_MCR_ADDR: usize = DAC4_BASE_ADDR + 0x3C;

const RCC_AHB2ENR_DAC4EN: u32 = 1 << 19;
const SYSCFG_CFGR2_LOCKS: u32 = 0x0F;

const DAC4_MCR_MODE2_MASK: u32 = 0x7 << 16;
const DAC4_MCR_MODE2_ONCHIP_NOBUF: u32 = 0b011 << 16;
const DAC4_CR_EN2: u32 = 1 << 16;
const DAC4_CR_TEN2: u32 = 1 << 17;

const COMP6_CSR_EN: u32 = 1 << 0;
const COMP6_CSR_INMSEL_DAC4_CH2: u32 = 0b100 << 4;
const COMP6_CSR_HYST_20MV: u32 = 0b010 << 16;
const COMP6_CSR_VALUE: u32 = 1 << 30;

const TIM1_AF1_BKCMP6E: u32 = 1 << 6;
const TIM1_BDTR_BKF_N6: u32 = 0b0100 << 16;

/// 硬件过压比较器与 TIM1 Break 链路回读状态。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CompOvpState {
    /// `DAC4_CH2` 12 bit 阈值码（`0..=4095`）。
    pub dac4_code: u16,
    /// `COMP6_CSR.EN` 是否使能。
    pub comp6_en: bool,
    /// `COMP6_CSR.VALUE` 当前是否高电平（`VBUS > V_OVP`）。
    pub comp6_out: bool,
    /// `TIM1_AF1.BKCMP6E` 是否使能。
    pub af1_bkcmp6e: bool,
    /// `TIM1_BDTR.BKE` 是否使能。
    pub bdtr_bke: bool,
    /// `SYSCFG_CFGR2` 四项硬件锁（`CLL/SPL/PVDL/ECCL`）是否全置位。
    pub syscfg_locked: bool,
    /// `TIM1_SR.BIF` 硬件 Break 标志是否置位。
    pub bif: bool,
}

/// 初始化 `DAC4_CH2 + COMP6(PB11) + TIM1_AF1.BKCMP6E + BDTR.BKE=1 + SYSCFG_CFGR2`。
///
/// 必须在 `Pwm::init` 与 `Adc::init`（已把 `PB11` 置为模拟输入）之后、`Pwm::enable` 之前调用。
pub fn init_ovp(ovp_code_12bit: u16) -> CompOvpState {
    let code = if ovp_code_12bit > 4095 {
        4095
    } else {
        ovp_code_12bit
    };

    RCC.apb2enr().modify(|w| w.set_syscfgen(true));
    RCC.ahb2enr().modify(|w| w.0 |= RCC_AHB2ENR_DAC4EN);
    // RM0440 §7.2.17：使能外设时钟后必须回读 RCC 并等待 ≥2 个 AHB 周期，
    // 否则开启 PRFTEN 后紧随其后的 `DAC4_MCR` 写入会被未就绪的时钟门静默丢弃。
    let _ = RCC.ahb2enr().read();
    cortex_m::asm::dsb();
    cortex_m::asm::delay(16);

    // SAFETY: RM0440 §22.7 DAC4 基址 0x5000_1400；时钟已使能，单写者初始化路径。
    unsafe {
        let mcr = read_volatile(DAC4_MCR_ADDR as *const u32);
        write_volatile(
            DAC4_MCR_ADDR as *mut u32,
            (mcr & !DAC4_MCR_MODE2_MASK) | DAC4_MCR_MODE2_ONCHIP_NOBUF,
        );
        let cr = read_volatile(DAC4_CR_ADDR as *const u32);
        write_volatile(DAC4_CR_ADDR as *mut u32, (cr & !DAC4_CR_TEN2) | DAC4_CR_EN2);
        write_volatile(DAC4_DHR12R2_ADDR as *mut u32, u32::from(code));
    }
    // DS12288 DAC t_WAKEUP 最大 12 µs（2,040 cyc @ 170 MHz）；开启 PRFTEN 后
    // `asm::delay` 按标称周期执行，给 6,800 cyc（≥40 µs，3.3× 余量）避免误触 COMP6。
    cortex_m::asm::delay(6_800);

    // SAFETY: RM0440 §23.6.1 COMP6_CSR 位于 0x4001_0214；INPSEL=0 (PB11), INMSEL=100 (DAC4_CH2)。
    unsafe {
        write_volatile(
            COMP6_CSR_ADDR as *mut u32,
            COMP6_CSR_EN | COMP6_CSR_INMSEL_DAC4_CH2 | COMP6_CSR_HYST_20MV,
        );
    }
    // DS12288 COMP t_START 最大 5 µs（850 cyc @ 170 MHz）；留 ≥11.8 µs 余量。
    cortex_m::asm::delay(2_000);

    // SAFETY: RM0440 §29.3.26 TIM1_AF1 位于 0x4001_2C60；只开 BKCMP6E，关闭外部 BKINE。
    unsafe {
        write_volatile(TIM1_AF1_ADDR as *mut u32, TIM1_AF1_BKCMP6E);
    }

    // 开 BDTR.BKE=1、BKP=1（高有效匹配 COMP6 非反相输出）、AOE=0、数字滤波 BKF=4。
    TIM1.bdtr().modify(|w| {
        w.set_bke(true);
        w.set_bkp(true);
        w.set_aoe(false);
        w.0 = (w.0 & !(0xF << 16)) | TIM1_BDTR_BKF_N6;
    });

    // SAFETY: RM0440 §9.2.6 SYSCFG_CFGR2 位于 0x4001_0018；写一次锁死到复位。
    unsafe {
        let cfgr2 = read_volatile(SYSCFG_CFGR2_ADDR as *const u32);
        write_volatile(SYSCFG_CFGR2_ADDR as *mut u32, cfgr2 | SYSCFG_CFGR2_LOCKS);
    }

    let _ = clear_break_if_safe();
    state()
}

/// 读取 `COMP6_CSR.VALUE`：`true` 表示当前 `VBUS > V_OVP`。
pub fn comp6_output_high() -> bool {
    // SAFETY: COMP6_CSR 只读位 VALUE (bit 30)，无副作用。
    let csr = unsafe { read_volatile(COMP6_CSR_ADDR as *const u32) };
    csr & COMP6_CSR_VALUE != 0
}

/// 读取 `TIM1_SR.BIF` 硬件 Break 标志。
pub fn break_flag() -> bool {
    TIM1.sr().read().bif()
}

/// `BIF` 清除门：仅当 `COMP6` 输出已回落到低电平（母线回到安全区）时才允许清 `BIF`。
pub fn clear_break_if_safe() -> bool {
    if comp6_output_high() {
        return false;
    }
    // `TIM1_SR` 全为 rc_w0：写 1 保持，写 0 清除。整字写 `!BIF` 而不是读改写，
    // 避免把读回瞬间硬件置起的 `UIF`/`CCxIF` 一并写 0（RM0440 §29.4.5）。
    TIM1.sr().write(|w| {
        w.0 = u32::MAX;
        w.set_bif(false);
    });
    !break_flag()
}

/// 只读回读当前硬件 OVP 链路状态。
pub fn state() -> CompOvpState {
    // SAFETY: 均为只读 MMIO 状态寄存器读回。
    let (dac4_code, csr, af1, cfgr2) = unsafe {
        (
            (read_volatile(DAC4_DHR12R2_ADDR as *const u32) & 0x0FFF) as u16,
            read_volatile(COMP6_CSR_ADDR as *const u32),
            read_volatile(TIM1_AF1_ADDR as *const u32),
            read_volatile(SYSCFG_CFGR2_ADDR as *const u32),
        )
    };
    let bdtr = TIM1.bdtr().read();
    CompOvpState {
        dac4_code,
        comp6_en: csr & COMP6_CSR_EN != 0,
        comp6_out: csr & COMP6_CSR_VALUE != 0,
        af1_bkcmp6e: af1 & TIM1_AF1_BKCMP6E != 0,
        bdtr_bke: bdtr.bke(),
        syscfg_locked: (cfgr2 & SYSCFG_CFGR2_LOCKS) == SYSCFG_CFGR2_LOCKS,
        bif: break_flag(),
    }
}
