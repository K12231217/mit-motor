//! ADC1/2/3 电流采样（注入组单 rank + TIM1_TRGO2；`VBUS` 走 ADC2 规则组慢扫）。
//!
//! 当前板：`SOC→OPAMP1→ADC1_IN13`、`SOB→OPAMP2→ADC2_IN16`、
//! `SOA→OPAMP3→ADC3_IN13`（A/C 交叉）。三路 ADC 注入组各仅排 1 个电流通道（`JL = 0`），
//! 采样时间 `SMP = 0b011`（RM0440 §21.7.6 在 STM32G474 上为 **`24.5 cycles`**，加
//! `12.5 cycles` SAR 共 `37 cycles @ 10.625 MHz` = **`3.48 µs`**），由 TIM1_TRGO2 硬件同拍触发。
//!
//! `VBUS_ADC`（`PB11 / ADC2_IN14`）已从 ADC2 注入组移出到 ADC2 规则组慢扫（每 16 拍非阻塞
//! 触发一次，1.25 kHz），消除原先双 rank 串行 `4.94 µs` 逼近 `5.0 µs` 低边窗极限的风险。
//!
//! `VREF+` 由片内 `VREFBUF` 2.5 V 缓冲驱动：`Adc::init` 最先使能它并等 `VRR`，
//! 超时直接返回 `None`（安全关桥）。`stm32-metapac 15.0.0` 无 `vrefbuf` 模块，
//! 故按 RM0440 Rev 9 §23.4 在此裸 MMIO 封口。

use contracts::joint::config_budget::{ISR_BUDGET_US, ISR_PERIOD_US, SYS_CLK_HZ};
use contracts::motor::config_hw::SOX_AMPS_PER_LSB;
use contracts::RawSample3;
use cortex_m::peripheral::DWT;
use embassy_stm32::pac;
use embassy_stm32::pac::adc::vals::{Adcaldif, Difsel, Exten, Jexten, SampleTime};
use embassy_stm32::pac::gpio::vals::Moder;
use embassy_stm32::pac::opamp::vals::{Opahsm, Opaintoen, PgaGain, VmSel, VpSel};
use embassy_stm32::pac::timer::vals::Dir;
use embassy_stm32::peripherals::{ADC1, ADC2, ADC3, OPAMP1, OPAMP2, OPAMP3, PA3, PA7, PB0, PB11};

use crate::motor::service_timebase::now_us;

/// 每相每 LSB 对应的安培数（`r_lsb * SOX_AMPS_PER_LSB`）。
pub const AMPS_PER_LSB: f32 = SOX_AMPS_PER_LSB;

/// `valid_mask` 位定义：A / B / C 三相注入组均完成。
pub const VALID_MASK_ALL: u8 = 0b111;

/// 每微秒 CPU 周期数（170 MHz / 1 MHz）。
const CYCLES_PER_US: u32 = SYS_CLK_HZ / 1_000_000;
/// ISR 时间预算（CPU 周期）：25 µs × 170 = 4250。
const ISR_BUDGET_CYCLES: u32 = ISR_BUDGET_US * CYCLES_PER_US;
/// ISR 内三路 ADC 共享的等待预算：6 µs（1020 cycles），覆盖 `3.48 µs` 转换 + 裕量。
const ISR_ADC_WAIT_MAX_CYCLES: u32 = 6 * CYCLES_PER_US;
/// ISR 内每路 ADC 的兜底迭代上限：`CYCCNT` 冻结为 0 时仍必须退出。
const ISR_ADC_WAIT_MAX_ITERS: u32 = 256;
/// 初始化轮询预算：1.5 个 PWM 周期（75 µs / 12 750 cycles），覆盖一整拍等待 + 转换。
const INIT_ADC_WAIT_MAX_CYCLES: u32 = (ISR_PERIOD_US * 3 / 2) * CYCLES_PER_US;
/// 初始化轮询的兜底迭代上限（与旧 `4_000` 一致）。
const INIT_ADC_WAIT_MAX_ITERS: u32 = 4_000;

const _: () = assert!(ISR_ADC_WAIT_MAX_CYCLES < ISR_BUDGET_CYCLES / 2);

/// `VREFBUF_CSR` 地址（RM0440 Rev 9 §2.2：`VREFBUF` 基址 `0x4001_0030`）。
const VREFBUF_CSR_ADDR: usize = 0x4001_0030;
/// `CSR.ENVR`：`1` = 使能 `VREFBUF`。
const VREFBUF_CSR_ENVR: u32 = 1 << 0;
/// `CSR.HIZ`：`1` = `VREF+` 高阻，`0` = 接内部缓冲输出。
const VREFBUF_CSR_HIZ: u32 = 1 << 1;
/// `CSR.VRR`：只读就绪标志，`1` = 输出达到目标电压。
const VREFBUF_CSR_VRR: u32 = 1 << 3;
/// `CSR.VRS[1:0]` 掩码。
const VREFBUF_CSR_VRS_MASK: u32 = 0b11 << 4;
/// `VRS[1:0] = 0b01`：2.5 V 档位。
const VREFBUF_CSR_VRS_2V5: u32 = 0b01 << 4;
/// `VRR` 轮询上限：20 000 次 ≈ 20 ms（每次 170 cycles ≈ 1 µs @ 170 MHz）。
const VREFBUF_READY_POLL_ITERS: u32 = 20_000;
/// `VRR` 轮询间隔：170 cycles。
const VREFBUF_READY_POLL_DELAY_CYCLES: u32 = 170;
/// `ADC12_CCR` 地址（RM0440 Rev 9 §2.2 / §21.8.2：`0x5000_0000 + 0x308`）。
const ADC12_CCR_ADDR: usize = 0x5000_0308;
/// `ADC345_CCR` 地址（RM0440 Rev 9 §2.2 / §21.8.2：`0x5000_0400 + 0x308`）。
const ADC345_CCR_ADDR: usize = 0x5000_0708;
/// `ADCx_CCR` 时钟字段掩码：`PRESC[21:18] | CKMODE[17:16]`。
const ADC_CCR_CLK_MASK: u32 = (0b1111 << 18) | (0b11 << 16);
/// `PRESC = 0b0010`（`/4`，`PLL1_P 42.5 MHz / 4 = 10.625 MHz`），`CKMODE = 00`。
const ADC_CCR_PRESC_DIV4: u32 = 0b0010 << 18;

/// 采样失败原因。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AdcError {
    /// 任一 ADC 注入组在预算内未置位 `JEOS`；`valid_mask` 记录已完成的通道位（bit0=A, bit1=B, bit2=C）。
    Timeout {
        /// 本拍已完成的通道掩码。
        valid_mask: u8,
    },
}

/// 三路 OPAMP/ADC 的所有者。
pub struct Adc {
    _adc1: ADC1,
    _adc2: ADC2,
    _adc3: ADC3,
    _opamp1: OPAMP1,
    _opamp2: OPAMP2,
    _opamp3: OPAMP3,
    _pa3: PA3,
    _pa7: PA7,
    _pb0: PB0,
    _pb11: PB11,
    tick: u32,
    last_vbus_raw: u16,
}

/// 一拍样本：原始码、拍号/时刻、母线慢扫缓存、通道有效掩码与窗口判据。
pub struct Sample {
    /// 三路原始码、拍号与采样时刻。
    pub raw: RawSample3,
    /// 最近一次 ADC2 规则组慢扫读回的母线 12 bit 码（0…4095）。
    pub vbus_raw: u16,
    /// 本拍是否落在低边共导窗口：MOE=1、AOE=0、三路 CCxNE=1。
    pub window_ok: bool,
    /// 三相转换完成掩码（bit0=A, bit1=B, bit2=C；正常为 `0b111`）。
    pub valid_mask: u8,
    /// 采样入口处读回的 `TIM1.CNT`（供相位实证核验 `CNT ≈ ARR`）。
    pub tim1_cnt: u16,
}

/// ADC/OPAMP/模拟输入引脚的所有权。
pub struct AdcPins {
    /// ADC1。
    pub adc1: ADC1,
    /// ADC2。
    pub adc2: ADC2,
    /// ADC3。
    pub adc3: ADC3,
    /// OPAMP1（SOC/PA3）。
    pub opamp1: OPAMP1,
    /// OPAMP2（SOB/PA7）。
    pub opamp2: OPAMP2,
    /// OPAMP3（SOA/PB0）。
    pub opamp3: OPAMP3,
    /// OPAMP1 输入。
    pub pa3: PA3,
    /// OPAMP2 输入。
    pub pa7: PA7,
    /// OPAMP3 输入。
    pub pb0: PB0,
    /// 母线分压输入（`VBUS_ADC`，PB11/ADC12_IN14）。
    pub pb11: PB11,
}

impl Adc {
    /// 配置三路 OPAMP follower、三路单 rank 注入组与 ADC2 规则组慢扫 `VBUS`。
    ///
    /// 最先使能片内 `VREFBUF` 2.5 V 基准并等 `VRR`；返回 `None` 表示基准就绪超时或
    /// ADC 校准/使能超时，调用方必须立刻关桥并进 fault dump。
    ///
    /// 初始化分两趟：三路先全部完成上电与 `ADCAL`（此时三路均 `ADEN=0`、无 `VREF+`
    /// 并发转换抽载），再统一配置并使能启动注入组。
    pub fn init(pins: AdcPins) -> Option<Self> {
        if !init_vrefbuf_2v5() {
            return None;
        }

        pac::RCC.ahb2enr().modify(|w| {
            w.set_adc12en(true);
            w.set_adc345en(true);
        });
        // RM0440 §7.2.17：回读 RCC 确保 AHB2 时钟门在写 ADCx_CCR 前已稳定。
        let _ = pac::RCC.ahb2enr().read();
        cortex_m::asm::dsb();

        pac::GPIOA.moder().modify(|w| w.set_moder(3, Moder::ANALOG));
        pac::GPIOA.moder().modify(|w| w.set_moder(7, Moder::ANALOG));
        pac::GPIOB.moder().modify(|w| w.set_moder(0, Moder::ANALOG));
        pac::GPIOB
            .moder()
            .modify(|w| w.set_moder(11, Moder::ANALOG));

        configure_opamp(&pac::OPAMP1, VpSel::VINP1);
        configure_opamp(&pac::OPAMP2, VpSel::VINP0);
        configure_opamp(&pac::OPAMP3, VpSel::VINP0);

        if !init_adc_cores() {
            return None;
        }

        let mut adc = Self {
            _adc1: pins.adc1,
            _adc2: pins.adc2,
            _adc3: pins.adc3,
            _opamp1: pins.opamp1,
            _opamp2: pins.opamp2,
            _opamp3: pins.opamp3,
            _pa3: pins.pa3,
            _pa7: pins.pa7,
            _pb0: pins.pb0,
            _pb11: pins.pb11,
            tick: 0,
            last_vbus_raw: 0,
        };
        if let Some(vbus) = adc.read_vbus_blocking() {
            adc.last_vbus_raw = vbus;
        }
        Some(adc)
    }

    /// 软复位 ADC12/ADC345 数字内核并重新校准/使能三路 ADC（不动 VREFBUF/OPAMP/GPIO/TIM1）。
    ///
    /// 用于启动零偏采样检出 `2048` 堆码时的有界自愈；`attempt` 以质数步进错开
    /// 异步 `/4` 分频器的释放相位。任一校准/使能超时返回 `false`，调用方保持 fail-closed。
    #[inline(never)]
    pub fn reinit_adc_phase(&mut self, attempt: u8) -> bool {
        pac::RCC.ahb2rstr().modify(|w| {
            w.set_adc12rst(true);
            w.set_adc345rst(true);
        });
        cortex_m::asm::dsb();
        cortex_m::asm::delay(17 * u32::from(attempt.max(1)));
        pac::RCC.ahb2rstr().modify(|w| {
            w.set_adc12rst(false);
            w.set_adc345rst(false);
        });
        cortex_m::asm::dsb();
        init_adc_cores()
    }

    /// 阻塞读一次 ADC2 规则组 `VBUS`（仅限上电自检使用，严禁在 20 kHz ISR 内调用）。
    pub fn read_vbus_blocking(&mut self) -> Option<u16> {
        let adc2 = pac::ADC2;
        adc2.isr().write(|w| {
            w.set_eoc(true);
            w.set_eos(true);
        });
        adc2.cr().modify(|w| w.set_adstart(true));
        if !wait_until(|| adc2.isr().read().eoc(), 50_000) {
            return None;
        }
        let v = adc2.dr().read().rdata();
        adc2.isr().write(|w| w.set_eos(true));
        self.last_vbus_raw = v;
        Some(v)
    }

    /// 取本拍三路注入组样本；任一 ADC 超时返回 `Err(AdcError::Timeout)`。
    ///
    /// 三路按 A/B/C 顺序打包：ADC3=SOA、ADC2=SOB、ADC1=SOC。
    /// `VBUS` 仅非阻塞收割/启动规则组慢扫（每 16 拍一次），绝不拖慢 20 kHz 注入采样。
    ///
    /// 等待受**共享 DWT 周期预算**约束：三路 ADC 从入口起合计不超过
    /// `ISR_ADC_WAIT_MAX_CYCLES`；`CYCCNT` 冻结时由 `ISR_ADC_WAIT_MAX_ITERS`
    /// 兜底退出，绝不依赖单一循环计数。
    ///
    /// 本函数与 `take_sample_bounded` 同落 `.ccmram.text`：既让 20 kHz
    /// 采样段 0 等待取指，也避免 Flash↔CCM 的 ±16 MB 极端跨区调用链多一层长跳。
    /// 唯一调用方是 `TIM1_UP` 中断（搬移完成后才使能）。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    pub fn take_sample(&mut self) -> Result<Sample, AdcError> {
        self.take_sample_bounded(ISR_ADC_WAIT_MAX_CYCLES, ISR_ADC_WAIT_MAX_ITERS)
    }

    /// 上电/零位标定轮询用采样：预算覆盖一整拍 PWM 等待 + 转换。
    ///
    /// 只允许在 `TIM1_UP` 中断使能前调用（boot/sleep/zero-cal）；连续轮询可能
    /// 恰好在上一拍转换之后开始，必须允许再等一个完整 50 µs 周期。
    pub fn take_sample_init(&mut self) -> Result<Sample, AdcError> {
        self.take_sample_bounded(INIT_ADC_WAIT_MAX_CYCLES, INIT_ADC_WAIT_MAX_ITERS)
    }

    /// 仅在 UEV 后早期（向上计数且 `CNT < 400`）清除 ADC1/2/3 的残留 `JEOS`。
    ///
    /// `wait_result()` 在读完 `JDR1` 后清 `JEOS`；若 `take_sample()` 早于
    /// 37 cyc @10.625 MHz = 592 计数的转换完成进入，上一拍 `JEOS` 会残留并
    /// 导致读到旧转换。此处清除后，本拍转换在 `CNT≈592` 重新置位，任何入口
    /// 时刻都能读到本拍新值；`CNT>=400` 或下坡时跳过，避免误清已完成的本次转换。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(never)]
    pub fn clear_stale_jeos_if_early(&self) {
        let tim = pac::TIM1;
        let cr1 = tim.cr1().read();
        if cr1.dir() != Dir::UP || tim.cnt().read().cnt() >= 400 {
            return;
        }
        pac::ADC1.isr().write(|w| w.set_jeos(true));
        pac::ADC2.isr().write(|w| w.set_jeos(true));
        pac::ADC3.isr().write(|w| w.set_jeos(true));
    }

    /// 20 kHz 每拍入口：落在 CCM-SRAM（`0x1000_xxxx`，0 等待）以免 4-WS 取指。
    ///
    /// 调用前置条件：`service_ccm::init_ccmram()` 已完成。`Adc::init` 只走
    /// `read_vbus_blocking`（Flash），首次 `take_sample_init` 在 `main::init` 第 7 步之后，
    /// 严格晚于第 0b 步的搬移。
    #[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]
    #[inline(never)]
    fn take_sample_bounded(
        &mut self,
        wait_cycles: u32,
        wait_iters: u32,
    ) -> Result<Sample, AdcError> {
        let start = DWT::cycle_count();
        let tim1_cnt = pac::TIM1.cnt().read().cnt();
        let window_ok = low_side_window();
        let mut valid_mask = 0u8;

        let c = match wait_result(&pac::ADC1, start, wait_cycles, wait_iters) {
            Some(v) => {
                valid_mask |= 1 << 2;
                v
            }
            None => return Err(AdcError::Timeout { valid_mask }),
        };
        let b = match wait_result(&pac::ADC2, start, wait_cycles, wait_iters) {
            Some(v) => {
                valid_mask |= 1 << 1;
                v
            }
            None => return Err(AdcError::Timeout { valid_mask }),
        };
        let a = match wait_result(&pac::ADC3, start, wait_cycles, wait_iters) {
            Some(v) => {
                valid_mask |= 1 << 0;
                v
            }
            None => return Err(AdcError::Timeout { valid_mask }),
        };

        // 非阻塞更新 VBUS 慢扫：若规则组已完成则读 DR；每 16 拍重触发一次（1.25 kHz）。
        let adc2 = pac::ADC2;
        if adc2.isr().read().eoc() {
            self.last_vbus_raw = adc2.dr().read().rdata();
            adc2.isr().write(|w| w.set_eos(true));
        }
        if (self.tick & 0x0F) == 0 && !adc2.cr().read().adstart() {
            adc2.cr().modify(|w| w.set_adstart(true));
        }

        self.tick = self.tick.wrapping_add(1);
        Ok(Sample {
            raw: RawSample3 {
                tick: self.tick,
                t_us: now_us(),
                code: [a, b, c],
            },
            vbus_raw: self.last_vbus_raw,
            window_ok,
            valid_mask,
            tim1_cnt,
        })
    }
}

/// 读回 `VREFBUF_CSR`（`0x4001_0030`），供启动日志与故障现场核验基准状态。
pub fn vrefbuf_csr() -> u32 {
    // SAFETY: RM0440 §23.4 VREFBUF_CSR 为固定地址只读状态寄存器，单字 volatile 读无副作用。
    unsafe { core::ptr::read_volatile(VREFBUF_CSR_ADDR as *const u32) }
}

/// 使能片内 `VREFBUF` 2.5 V 基准并等待 `VRR` 就绪。
///
/// 严格按 RM0440 Rev 9 §23.4 / Table 197 两步写入，绝不出现 `ENVR=0 && HIZ=0`
/// （该组合把 `VREF+` 拉到 `VSSA`）：先在 `ENVR=0, HIZ=1` 下写 `VRS=0b01`
/// 触发加载出厂 2.5 V `TRIM`，再一次写原子切到 `ENVR=1, HIZ=0`。
fn init_vrefbuf_2v5() -> bool {
    pac::RCC.apb2enr().modify(|w| w.set_syscfgen(true));
    cortex_m::asm::dsb();

    let csr = vrefbuf_csr();
    // SAFETY: 仅 boot 初始化路径单写者；保持 ENVR=0、HIZ=1，只改 VRS 到 0b01 以载入 TRIM。
    unsafe {
        core::ptr::write_volatile(
            VREFBUF_CSR_ADDR as *mut u32,
            (csr & !(VREFBUF_CSR_VRS_MASK | VREFBUF_CSR_ENVR))
                | VREFBUF_CSR_VRS_2V5
                | VREFBUF_CSR_HIZ,
        );
    }
    cortex_m::asm::dsb();

    let csr = vrefbuf_csr();
    // SAFETY: 同上；单次写入同时置 ENVR=1 与清 HIZ，跳过非法的 ENVR=0/HIZ=0 中间态。
    unsafe {
        core::ptr::write_volatile(
            VREFBUF_CSR_ADDR as *mut u32,
            (csr & !(VREFBUF_CSR_VRS_MASK | VREFBUF_CSR_HIZ))
                | VREFBUF_CSR_VRS_2V5
                | VREFBUF_CSR_ENVR,
        );
    }
    cortex_m::asm::dsb();

    for _ in 0..VREFBUF_READY_POLL_ITERS {
        if vrefbuf_csr() & VREFBUF_CSR_VRR != 0 {
            // VRR 仅表示越过门限，冷上电给 1 µF VREF+ 电容留 10 ms 彻底稳定后再跑 ADCAL。
            cortex_m::asm::delay(1_700_000);
            return true;
        }
        cortex_m::asm::delay(VREFBUF_READY_POLL_DELAY_CYCLES);
    }
    false
}

/// 写公共 CCR 并按两趟完成三路 ADC 校准与使能；`Adc::init` 与启动自愈共用。
///
/// `#[inline(never)]`：冷路径共享一份，避免调用点复制挤占 Bank 1 Flash。
#[inline(never)]
fn init_adc_cores() -> bool {
    // 必须在 ADC 仍处于禁用态（ADEN=0/ADCAL=0）时配置 ADC12/ADC345 公共预分频：
    // `PLL1_P 42.5 MHz / 4 = 10.625 MHz`（SAR 每位 94.1 ns，较 42.5 MHz 放宽 4 倍）。
    configure_adc_common_presc(ADC12_CCR_ADDR);
    configure_adc_common_presc(ADC345_CCR_ADDR);
    cortex_m::asm::dsb();

    // 第一趟：三路全部上电并完成 ADCAL，期间没有任何 ADC 在转换（ADEN=0）。
    if !configure_adc(&pac::ADC1) || !configure_adc(&pac::ADC2) || !configure_adc(&pac::ADC3) {
        return false;
    }
    // 第二趟：三路注入组均为单 rank 电流采样；ADC2 规则组单通道配 VBUS (IN14)。
    enable_adc(&pac::ADC1, 13, None)
        && enable_adc(&pac::ADC2, 16, Some(14))
        && enable_adc(&pac::ADC3, 13, None)
}

fn configure_adc_common_presc(ccr_addr: usize) {
    // SAFETY: RM0440 §21.8.2 ADC12_CCR/ADC345_CCR 位于 0x5000_0308 / 0x5000_0708；
    // AHB2 时钟已开且三路 ADC 尚未使能，单写者初始化路径。
    unsafe {
        let cur = core::ptr::read_volatile(ccr_addr as *const u32);
        core::ptr::write_volatile(
            ccr_addr as *mut u32,
            (cur & !ADC_CCR_CLK_MASK) | ADC_CCR_PRESC_DIV4,
        );
    }
}

fn configure_opamp(opamp: &pac::opamp::Opamp, vp: VpSel) {
    opamp.csr().modify(|w| {
        w.set_opampen(true);
        w.set_vp_sel(vp);
        w.set_vm_sel(VmSel::OUTPUT);
        w.set_pga_gain(PgaGain::GAIN2);
        w.set_opahsm(Opahsm::HIGHSPEED);
        w.set_opaintoen(Opaintoen::ADCCHANNEL);
    });
}

/// 第一趟：上电、差分/单端配置与自校准；结束时确认 `ADEN=0`，绝不启动转换。
///
/// `#[inline(never)]`：三路共用同一份冷路径代码，避免内联三份挤占 Bank 1 Flash。
#[inline(never)]
fn configure_adc(adc: &pac::adc::Adc) -> bool {
    adc.cr().modify(|w| {
        w.set_deeppwd(false);
        w.set_advregen(true);
    });
    // DS12288 t_ADCVREG_STUP = 20 µs（3,400 cyc @ 170 MHz）；开启 PRFTEN 后 `asm::delay`
    // 接近标称周期数，给 6,800 cyc（≥40 µs，2× 余量）确保稳压器就绪后再跑 ADCAL。
    cortex_m::asm::delay(6_800);

    adc.difsel().modify(|w| {
        for n in 0..20 {
            w.set_difsel(n, Difsel::SINGLEENDED);
        }
    });

    adc.cr().modify(|w| {
        w.set_adcaldif(Adcaldif::SINGLEENDED);
        w.set_adcallin(true);
        w.set_adcal(true);
    });
    if !wait_until(|| !adc.cr().read().adcal(), 100_000) {
        return false;
    }
    // RM0440 §21.4.9 (p.607)：ADCAL 清零后至少等待 4 个 ADC 时钟周期才允许置位 ADEN；
    // 10.625 MHz 下 4 cyc = 64 CPU cyc，留 340 cyc（≥2 µs）余量。
    cortex_m::asm::delay(340);

    adc.cr().modify(|w| w.set_aden(false));
    wait_until(|| !adc.cr().read().aden(), 100_000)
}

/// 第二趟：配置规则/注入通道并使能启动；所有 ADC 均已完成校准后才调用。
///
/// `#[inline(never)]`：三路共用同一份冷路径代码，避免内联三份挤占 Bank 1 Flash。
#[inline(never)]
fn enable_adc(adc: &pac::adc::Adc, inj_channel: u8, reg_channel: Option<u8>) -> bool {
    adc.cfgr().modify(|w| {
        // G474 RM0440: RES = CFGR[4:3] = 00 (12 bit).
        w.0 &= !(0x3 << 3);
        w.set_cont(false);
        w.set_exten(Exten::DISABLED);
    });

    // RM0440 §21.7.6：`SMP = 0b011` 在 STM32G474 上实为 `24.5 cycles`（2.31 µs @ 10.625 MHz，
    // 含 12.5 cyc SAR 总计 37 cyc = 3.48 µs < 5 µs 窗口）。
    let smp_24_5 = SampleTime::from_bits(0b011);
    set_sample_time(adc, inj_channel, smp_24_5);
    if let Some(ch) = reg_channel {
        set_sample_time(adc, ch, smp_24_5);
        adc.sqr1().modify(|w| {
            w.set_l(0);
            w.set_sq(0, ch);
        });
    }

    adc.isr().write(|w| w.set_adrdy(true));
    adc.cr().modify(|w| w.set_aden(true));
    if !wait_until(|| adc.isr().read().adrdy(), 100_000) {
        return false;
    }
    adc.isr().write(|w| w.set_adrdy(true));

    // 注入组单 rank（JL=0），由 TIM1_TRGO2 上升沿硬件触发（JEXTSEL=8）。
    adc.jsqr().modify(|w| {
        w.set_jl(0);
        w.set_jextsel(8);
        w.set_jexten(Jexten::RISINGEDGE);
        w.set_jsq1(0, inj_channel);
    });
    adc.cfgr().modify(|w| w.set_jqdis(true));
    adc.cr().modify(|w| w.set_jadstart(true));

    adc.isr().write(|w| {
        w.set_eoc(true);
        w.set_eos(true);
        w.set_jeoc(true);
        w.set_jeos(true);
        w.set_jqovf(true);
    });

    true
}

fn set_sample_time(adc: &pac::adc::Adc, channel: u8, st: SampleTime) {
    let (smpr, idx) = if channel >= 10 {
        (1, (channel - 10) as usize)
    } else {
        (0, channel as usize)
    };
    adc.smpr(smpr).modify(|w| w.set_smp(idx, st));
}

fn low_side_window() -> bool {
    let tim = pac::TIM1;
    let bdtr = tim.bdtr().read();
    let ccer = tim.ccer().read();
    bdtr.moe() && !bdtr.aoe() && ccer.ccne(0) && ccer.ccne(1) && ccer.ccne(2)
}

fn wait_result(adc: &pac::adc::Adc, start: u32, budget: u32, iters: u32) -> Option<u16> {
    if !wait_until_bounded(|| adc.isr().read().jeos(), start, budget, iters) {
        return None;
    }
    let value = adc.jdr(0).read().jdata() as u16;
    adc.isr().write(|w| w.set_jeos(true));
    Some(value)
}

/// 固定迭代上限的轮询（初始化/校准寄存器握手用，不参与 20 kHz 截止期）。
fn wait_until(mut done: impl FnMut() -> bool, limit: u32) -> bool {
    for _ in 0..limit {
        if done() {
            return true;
        }
    }
    false
}

/// RC_w0/状态位轮询：DWT 周期预算与迭代上限双重限制。
///
/// `start` 由调用链共享，因此三路 ADC 的等待合计受同一预算约束；若 `CYCCNT`
/// 被关闭或冻结为常数，周期差恒为 0，`iters` 仍保证有界退出。
fn wait_until_bounded(mut done: impl FnMut() -> bool, start: u32, budget: u32, iters: u32) -> bool {
    for _ in 0..iters {
        if done() {
            return true;
        }
        if DWT::cycle_count().wrapping_sub(start) >= budget {
            return false;
        }
    }
    false
}
