//! ADC1/2/3 电流采样（注入组单 rank + TIM1_TRGO2；`VBUS` 走 ADC2 规则组慢扫）。
//!
//! 当前板：`SOC→OPAMP1→ADC1_IN13`、`SOB→OPAMP2→ADC2_IN16`、
//! `SOA→OPAMP3→ADC3_IN13`（A/C 交叉）。三路 ADC 注入组各仅排 1 个电流通道（`JL = 0`），
//! 采样时间 `SampleTime::CYCLES64_5`（`0b101`，STM32G474 硅片实为 **`92.5 cycles`**，
//! 单通道转换 `2.47 µs`），由 TIM1_TRGO2 硬件同拍触发。
//!
//! `VBUS_ADC`（`PB11 / ADC2_IN14`）已从 ADC2 注入组移出到 ADC2 规则组慢扫（每 16 拍非阻塞
//! 触发一次，1.25 kHz），消除原先双 rank 串行 `4.94 µs` 逼近 `5.0 µs` 低边窗极限的风险。

use contracts::motor::config_hw::SOX_AMPS_PER_LSB;
use contracts::RawSample3;
use embassy_stm32::pac;
use embassy_stm32::pac::adc::vals::{Adcaldif, Difsel, Exten, Jexten, SampleTime};
use embassy_stm32::pac::gpio::vals::Moder;
use embassy_stm32::pac::opamp::vals::{Opahsm, Opaintoen, PgaGain, VmSel, VpSel};
use embassy_stm32::peripherals::{ADC1, ADC2, ADC3, OPAMP1, OPAMP2, OPAMP3, PA3, PA7, PB0, PB11};

use crate::motor::service_timebase::now_us;

/// 每相每 LSB 对应的安培数（`r_lsb * SOX_AMPS_PER_LSB`）。
pub const AMPS_PER_LSB: f32 = SOX_AMPS_PER_LSB;

/// `valid_mask` 位定义：A / B / C 三相注入组均完成。
pub const VALID_MASK_ALL: u8 = 0b111;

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
    /// 返回 `None` 表示 ADC 校准/使能超时，调用方必须立刻关桥并进 fault dump。
    pub fn init(pins: AdcPins) -> Option<Self> {
        pac::RCC.ahb2enr().modify(|w| {
            w.set_adc12en(true);
            w.set_adc345en(true);
        });

        pac::GPIOA.moder().modify(|w| w.set_moder(3, Moder::ANALOG));
        pac::GPIOA.moder().modify(|w| w.set_moder(7, Moder::ANALOG));
        pac::GPIOB.moder().modify(|w| w.set_moder(0, Moder::ANALOG));
        pac::GPIOB
            .moder()
            .modify(|w| w.set_moder(11, Moder::ANALOG));

        configure_opamp(&pac::OPAMP1, VpSel::VINP1);
        configure_opamp(&pac::OPAMP2, VpSel::VINP0);
        configure_opamp(&pac::OPAMP3, VpSel::VINP0);

        // 三路注入组均为单 rank 电流采样；ADC2 规则组单通道配 VBUS (IN14)。
        if !configure_adc(&pac::ADC1, 13, None)
            || !configure_adc(&pac::ADC2, 16, Some(14))
            || !configure_adc(&pac::ADC3, 13, None)
        {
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
    pub fn take_sample(&mut self) -> Result<Sample, AdcError> {
        let tim1_cnt = pac::TIM1.cnt().read().cnt();
        let window_ok = low_side_window();
        let mut valid_mask = 0u8;

        let c = match wait_result(&pac::ADC1) {
            Some(v) => {
                valid_mask |= 1 << 2;
                v
            }
            None => return Err(AdcError::Timeout { valid_mask }),
        };
        let b = match wait_result(&pac::ADC2) {
            Some(v) => {
                valid_mask |= 1 << 1;
                v
            }
            None => return Err(AdcError::Timeout { valid_mask }),
        };
        let a = match wait_result(&pac::ADC3) {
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

fn configure_adc(adc: &pac::adc::Adc, inj_channel: u8, reg_channel: Option<u8>) -> bool {
    adc.cr().modify(|w| {
        w.set_deeppwd(false);
        w.set_advregen(true);
    });
    cortex_m::asm::delay(1_700);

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

    adc.cr().modify(|w| w.set_aden(false));
    if !wait_until(|| !adc.cr().read().aden(), 100_000) {
        return false;
    }
    adc.cfgr().modify(|w| {
        // G474 RM0440: RES = CFGR[4:3] = 00 (12 bit).
        w.0 &= !(0x3 << 3);
        w.set_cont(false);
        w.set_exten(Exten::DISABLED);
    });

    // `SampleTime::CYCLES64_5` (`0b101`) 在 STM32G474 硅片上实为 `92.5 cycles`（2.176 µs @ 42.5 MHz）。
    set_sample_time(adc, inj_channel, SampleTime::CYCLES64_5);
    if let Some(ch) = reg_channel {
        set_sample_time(adc, ch, SampleTime::CYCLES64_5);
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

fn wait_result(adc: &pac::adc::Adc) -> Option<u16> {
    if !wait_until(|| adc.isr().read().jeos(), 4_000) {
        return None;
    }
    let value = adc.jdr(0).read().jdata() as u16;
    adc.isr().write(|w| w.set_jeos(true));
    Some(value)
}

fn wait_until(mut done: impl FnMut() -> bool, limit: u32) -> bool {
    for _ in 0..limit {
        if done() {
            return true;
        }
    }
    false
}
