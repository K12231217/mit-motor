//! SPI1 + MT6701 原始帧读取（软件片选）。
//!
//! 本模块只搬三个字节；CRC、状态位、跳变判据在
//! `algorithms::motor::service_encoder`（ADR-08：SPI1 只由 `calib @2` 的 1 kHz 任务持有）。
//!
//! # 时序（MT6701 Rev.1.8 §7.8.1 / Figure-24）
//!
//! - DO 在上升沿更新、应在下降沿采样 ⇒ `CPOL=0`+`CPHA=1`（SPI Mode 1）。
//!   **实测（2026-11-28，两片各 8 帧）**：Mode 1 CRC 8/8，Mode 0/2/3 全 0；
//!   手册 Figure-24 写"无传输时 CLK 为高"，与本板实测不一致，以实测为准。
//! - CSN 下降沿到第一个 CLK 上升沿 ≥ 100 ns；`TCLK ≥ 64 ns`（即 ≤ 15.625 MHz）。
//! - 最后一拍下降沿到 CSN 拉高 ≥ `0.5·TCLK`。
//! - 24 bit MSB 先出：`D[13:0] + Mg[3:0] + CRC[5:0]`，布局见
//!   `service_encoder::frame`。
//!
//! 两片 MT6701 共用 SCK/MISO、各有独立 CS；CS 空闲高（板上有 10 kΩ 上拉，HR-108）。

use core::ptr::{read_volatile, write_volatile};

use embassy_stm32::dma::NoDma;
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::pac::gpio::vals::Pupdr;
use embassy_stm32::pac::spi::vals::{Ds, Frxth};
use embassy_stm32::pac::{GPIOB, SPI1 as SPI1_REGS};
use embassy_stm32::peripherals::{PB3, PB4, PC10, PC12, SPI1};
use embassy_stm32::spi::{Config, Spi, MODE_1};
use embassy_stm32::time::Hertz;

/// 两片 MT6701 的逻辑编号；物理上共用 SCK/MISO，各有独立 CS。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EncoderId {
    /// 板载主编码器（`ENC1_CS`）。
    E1,
    /// 外置/第二编码器（`ENC2_CS`）。
    E2,
}

impl EncoderId {
    /// 日志与遥测用的编号（1/2），不是数组下标。
    pub const fn number(self) -> u8 {
        match self {
            Self::E1 => 1,
            Self::E2 => 2,
        }
    }
}

/// SPI1 与两片 MT6701 的引脚集合。
pub struct EncoderPins {
    /// SPI1 外设。
    pub spi: SPI1,
    /// `SPI1_SCK`。
    pub sck: PB3,
    /// `SPI1_MISO`（两片共用）。
    pub miso: PB4,
    /// 主编码器片选。
    pub cs1: PC12,
    /// 第二编码器片选。
    pub cs2: PC10,
}

/// SPI1 总线的唯一所有者：持有外设与两片片选，不解释帧内容。
pub struct Encoder {
    spi: Spi<'static, SPI1, NoDma, NoDma>,
    cs1: Output<'static, PC12>,
    cs2: Output<'static, PC10>,
}

impl Encoder {
    /// 构造：SPI1 只读、Mode 1、MSB 先出；两片 CS 空闲为高。
    ///
    /// `spi_hz` 由调用方传入（策略值在 `config_policy::ENC_SPI_HZ`，bsp 不复制）。
    pub fn new(pins: EncoderPins, spi_hz: u32) -> Self {
        // `Config` 是 `#[non_exhaustive]`，只能先取默认值再改字段。
        let mut config = Config::default();
        config.mode = MODE_1;
        config.frequency = Hertz(spi_hz);
        let spi = Spi::new_rxonly(pins.spi, pins.sck, pins.miso, NoDma, NoDma, config);
        // PB4 (SPI1_MISO) 内部上拉：防止编码器断线或未选中时浮空读成全 0。
        GPIOB.pupdr().modify(|w| w.set_pupdr(4, Pupdr::PULLUP));
        // 显式锁定 8-bit 帧长与 8-bit RXNE 阈值：避免 `read_raw_bounded` 隐式依赖
        // `read_raw` 先调 `set_word_size`，否则冷启动直调会卡死在 16-bit FRXTH。
        SPI1_REGS.cr1().modify(|w| w.set_spe(false));
        SPI1_REGS.cr2().modify(|w| {
            w.set_ds(Ds::EIGHTBIT);
            w.set_frxth(Frxth::QUARTER);
        });
        Self {
            spi,
            cs1: Output::new(pins.cs1, Level::High, Speed::Medium),
            cs2: Output::new(pins.cs2, Level::High, Speed::Medium),
        }
    }

    /// 读一帧（3 字节，MSB 先出）。
    ///
    /// SPI 外设报错（模式故障等）时返回 `None`，由调用方计丢帧；不重试、不 panic。
    pub fn read_raw(&mut self, id: EncoderId) -> Option<[u8; 3]> {
        match id {
            EncoderId::E1 => read_with(&mut self.spi, &mut self.cs1),
            EncoderId::E2 => read_with(&mut self.spi, &mut self.cs2),
        }
    }

    /// 同 [`Self::read_raw`]，但每次状态轮询消耗一份自旋预算；预算耗尽即放弃。
    ///
    /// `calib @2` 不能停在无界等待里：SCK 停摆、外设锁死或 CS/MISO 断线时，
    /// `blocking_read` 会永久循环，1 kHz 任务停摆并连带命令/心跳。本入口在
    /// `SPI_READ_SPIN_BUDGET` 次 SR 轮询后关断再重建 SPE、拉高片选并返回 `None`，
    /// 由调用方按丢帧处理（`cortex_m::asm::delay` 的 CS 建立时间与
    /// [`Self::read_raw`] 一致）。
    pub fn read_raw_bounded(&mut self, id: EncoderId) -> Option<[u8; 3]> {
        match id {
            EncoderId::E1 => read_with_bounded(&mut self.cs1),
            EncoderId::E2 => read_with_bounded(&mut self.cs2),
        }
    }
}

/// 拉低片选 → 等 TH → 读 3 字节 → 拉高；两片编码器共用这一段时序。
fn read_with(
    spi: &mut Spi<'static, SPI1, NoDma, NoDma>,
    cs: &mut Output<'static, impl embassy_stm32::gpio::Pin>,
) -> Option<[u8; 3]> {
    cs.set_low();
    // TH ≥ 100 ns（17 cyc @ 170 MHz）；开启 PRFTEN 后 `asm::delay(60)` ≥ 350 ns（3.5× 余量）。
    cortex_m::asm::delay(60);
    let mut raw = [0u8; 3];
    let ok = spi.blocking_read(&mut raw).is_ok();
    cs.set_high();
    ok.then_some(raw)
}

/// 一次 3 字节读允许的 SR 轮询次数上限。
///
/// 正常路径：每字节 8 bit @5.3125 MHz ≈ 1.51 µs，RXNE 约 36 次轮询，三次合计约 110 次。
/// 1024 次给约 9× 时钟抖动余量；读取在 `calib @2` 的 1 kHz 任务里，最坏约 40 µs，
/// 全程可被 20 kHz `current @8` 抢占，不占中断预算。
const SPI_READ_SPIN_BUDGET: u32 = 1024;

/// 有界版 [`read_with`]：寄存器序列与 embassy 的 `transfer_word` 相同，只把
/// 无界 `while` 换成计数轮询；预算耗尽时关断 SPE、丢弃半字、重建 SPE。
///
/// 与 [`read_with`] 共用同一套 CS 建立时间，因此帧边沿行为不变。
fn read_with_bounded(cs: &mut Output<'static, impl embassy_stm32::gpio::Pin>) -> Option<[u8; 3]> {
    cs.set_low();
    // TH ≥ 100 ns（17 cyc @ 170 MHz）；开启 PRFTEN 后 `asm::delay(60)` ≥ 350 ns（3.5× 余量）。
    cortex_m::asm::delay(60);
    let regs = SPI1_REGS;
    regs.cr1().modify(|w| w.set_spe(true));
    // RM0440 §40.5.9 Data Packing：DS=8 bit 时 16/32-bit 访问 DR 会一次搬 2/4 字节。
    // 必须用单字节 volatile 访问，否则 3 字节帧变成 6 字节、共 48 个时钟。
    let dr = regs.dr().as_ptr().cast::<u8>();

    let mut spins = SPI_READ_SPIN_BUDGET;
    // 丢弃上一拍中止残留的接收字。
    while regs.sr().read().rxne() && spins > 0 {
        let _ = unsafe { read_volatile(dr) };
        spins -= 1;
    }
    // RM0440 §40.7.3：OVR 只读，清零序列是读 DR 再读 SR。
    let _ = unsafe { read_volatile(dr) };
    let _ = regs.sr().read();

    let mut raw = [0u8; 3];
    let mut ok = true;
    for byte in raw.iter_mut() {
        loop {
            let sr = regs.sr().read();
            if sr.ovr() || sr.modf() || sr.fre() {
                ok = false;
                break;
            }
            if sr.txe() {
                break;
            }
            if spins == 0 {
                ok = false;
                break;
            }
            spins -= 1;
        }
        if !ok {
            break;
        }
        unsafe { write_volatile(dr, 0u8) };
        loop {
            let sr = regs.sr().read();
            if sr.ovr() || sr.modf() || sr.fre() {
                ok = false;
                break;
            }
            if sr.rxne() {
                break;
            }
            if spins == 0 {
                ok = false;
                break;
            }
            spins -= 1;
        }
        if !ok {
            break;
        }
        *byte = unsafe { read_volatile(dr) };
    }

    if ok {
        // 最后一拍下降沿到 CS 拉高 ≥ 0.5·TCLK；等 BSY 清零再抬片选。
        let mut bsy_spins = SPI_READ_SPIN_BUDGET;
        while regs.sr().read().bsy() && bsy_spins > 0 {
            bsy_spins -= 1;
        }
        if bsy_spins == 0 {
            ok = false;
        }
    }
    if !ok {
        regs.cr1().modify(|w| w.set_spe(false));
        let _ = unsafe { read_volatile(dr) };
        regs.cr1().modify(|w| w.set_spe(true));
    }
    cs.set_high();
    ok.then_some(raw)
}
