//! Classic CAN 1 Mbit/s 裸寄存器收发：PA11/PA12（AF9）→ SIT3051TK。
//!
//! 时钟选 `RCC_CCIPR.FDCANSEL = PCLK1`（170 MHz）。`service_clock` 只开 PLL1_R/P，
//! `PLL1_Q` 未使能；标称段 10 tq（BRP=17，80 %）给出精确 1 Mbit/s。
//!
//! SIT3051TK 只支持 Classic CAN（最高 1 Mbit/s），不支持 CAN FD/BRS。本模块关闭
//! `CCCR.FDOE`、`CCCR.BRSE`、`DBTP.TDC` 与 `TDCR`，收发均为 11-bit 标准帧、最多 8 B。
//!
//! STM32G4 的消息 RAM 是固定分区（RM0440 §44.5.3，ST HAL `SRAMCAN_*`）：
//! 28×4 B 标准过滤器、8×8 B 扩展过滤器、3×72 B Rx FIFO0/1、3×8 B Tx 事件 FIFO、
//! 3×72 B Tx 缓冲，共 848 B。本模块只改 `RXGFC.LSS/LSE` 和过滤器元素，不写
//! H7 那套可编程 `SIDFC/RXBC/RXF0C`。
//!
//! 过滤器只放行 `cmd_id(node_addr)`；扩展帧、远程帧、FD 帧、DLC>8、非本节点 ID
//! 一律整帧丢弃并计数，不做静默兼容。总线仍需 120 Ω 终端与至少一个 ACK 节点。

use contracts::joint::protocol_icd::{cmd_id, NODE_ADDR_MAX, NODE_ADDR_MIN};
use contracts::motor::config_hw::{CAN_NBRP, CAN_NBTP, CAN_NSJW, CAN_NTSEG1, CAN_NTSEG2};
use embassy_stm32::pac::can::vals::{Anfe, Anfs, Pdiv};
use embassy_stm32::pac::gpio::vals::{Moder, Ospeedr, Pupdr};
use embassy_stm32::pac::rcc::vals::Fdcansel;
use embassy_stm32::pac::{FDCAN1, FDCANRAM1, GPIOA, RCC};
use embassy_stm32::peripherals::{PA11, PA12};

/// FDCAN1 消息 RAM 基址在 `FDCANRAM1`；后面所有偏移都以 32 bit 字计。
const RAM_STD_FILTER_WORD: usize = 0;
const RAM_RX_FIFO0_WORD: usize = 176 / 4;
const RAM_TX_FIFO_WORD: usize = 632 / 4;
const RAM_ELEM_WORDS: usize = 18;
const RAM_TOTAL_WORDS: usize = 848 / 4;
const RAM_RX_ELEMENTS: u8 = 3;
const RAM_TX_ELEMENTS: u8 = 3;
const RAM_FILTER_ELEMENTS: u8 = 1;

const XTD_BIT: u32 = 1 << 30;
const RTR_BIT: u32 = 1 << 29;
const FDF_BIT: u32 = 1 << 21;
const STD_ID_SHIFT: u32 = 18;
const FILTER_ID_SHIFT: u32 = 16;
const STD_ID_MASK: u32 = 0x7FF;
const DLC_SHIFT: u32 = 16;
const DLC_MASK: u32 = 0xF;
const CLASSIC_MAX_LEN: u8 = 8;
const SFT_CLASSIC: u32 = 2;
const SFEC_RX_FIFO0: u32 = 1;

/// `INIT` 置位/清零的忙等上限；170 MHz 下约 6 ms，超过即判定外设未响应。
const INIT_SPIN_LIMIT: u32 = 100_000;

const _: () = assert!(RAM_STD_FILTER_WORD + 28 == 112 / 4);
const _: () = assert!(RAM_RX_FIFO0_WORD == 176 / 4);
const _: () = assert!(RAM_RX_FIFO0_WORD + RAM_RX_ELEMENTS as usize * RAM_ELEM_WORDS == 392 / 4);
const _: () =
    assert!(RAM_TX_FIFO_WORD + RAM_TX_ELEMENTS as usize * RAM_ELEM_WORDS == RAM_TOTAL_WORDS);
const _: () = assert!(RAM_FILTER_ELEMENTS == 1);
const _: () = assert!(NODE_ADDR_MIN > 0);
const _: () = assert!(NODE_ADDR_MAX <= STD_ID_MASK as u8);
const _: () = assert!(CLASSIC_MAX_LEN == 8);

/// PA11 = FDCAN1_RX、PA12 = FDCAN1_TX，均 AF9（DS Table 12）。
pub struct CanPins {
    /// `FDCAN1_RX`。
    pub rx: PA11,
    /// `FDCAN1_TX`。
    pub tx: PA12,
}

/// 一帧 Classic CAN 2.0A 标准帧；`len <= 8`，`std_id <= 0x7FF`。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ClassicFrame {
    /// 11-bit 标准 ID。
    pub std_id: u16,
    /// 数据长度 0..=8。
    pub len: u8,
    /// 数据；`len` 之后的字节不参与线上传输。
    pub data: [u8; 8],
}

/// 初始化失败原因；不做半初始化对象。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CanInitError {
    /// 节点地址不在 1..=127。
    InvalidNodeAddr,
    /// `CCCR.INIT` 在自旋上限内未达到目标值。
    Timeout,
    /// 配置写入后读回与 `config_hw::CAN_*` 不一致。
    Readback,
}

/// 接收失败原因；`Rejected` 已计数并丢弃整帧。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RxError {
    /// FIFO0 为空。
    Empty,
    /// 头字段不符合经典标准帧形状。
    Rejected(RxReject),
}

/// 头字段拒绝的具体原因。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RxReject {
    /// 收到 29-bit 扩展帧。
    ExtendedId,
    /// 收到远程帧。
    RemoteFrame,
    /// 不是本节点的 `CMD` ID。
    ForeignId,
    /// 收到 FD 帧（FDF=1）。
    FdFrame,
    /// DLC > 8。
    TooLong,
}

/// 发送失败原因。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TxError {
    /// Tx FIFO/Queue 三个缓冲都在等待发送。
    Busy,
    /// 外设在 INIT（未启动或 Bus-Off），不能排队。
    NotReady,
    /// `std_id > 0x7FF` 或 `len > 8`。
    InvalidFrame,
}

/// Bus-Off 恢复进度。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Recovery {
    /// 当前不在 Bus-Off。
    NotBusOff,
    /// 本次调用清掉 `INIT`，硬件开始 129×11 隐性位等待。
    Initiated,
    /// 已清 `INIT`，硬件仍在等待总线空闲。
    Waiting,
}

/// `PSR.LEC` 的协议错误码。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LastError {
    /// 自上次读 PSR 后无错误。
    None,
    /// 位填充错误。
    Stuff,
    /// 固定格式错误。
    Form,
    /// 应答错误。
    Ack,
    /// 期望隐性却读到显性。
    Bit1,
    /// 期望显性却读到隐性。
    Bit0,
    /// CRC 错误。
    Crc,
    /// 读 PSR 后无新事件（硬件复位值）。
    NoChange,
}

impl LastError {
    /// 把 `PSR.LEC` 的 3 bit 码映射成枚举；0 与保留值都归 `None`。
    pub const fn from_code(code: u8) -> Self {
        match code {
            1 => Self::Stuff,
            2 => Self::Form,
            3 => Self::Ack,
            4 => Self::Bit1,
            5 => Self::Bit0,
            6 => Self::Crc,
            7 => Self::NoChange,
            _ => Self::None,
        }
    }
}

/// 驱动内累计的、硬件寄存器之外的事件计数。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct CanStats {
    /// 头字段拒绝的帧数。
    pub rx_rejected: u32,
    /// 观察到 RX FIFO0 消息丢失标志的次数（饱和）。
    pub rx_lost: u32,
    /// `try_send` 因 Tx 队列满被拒的次数（饱和）。
    pub tx_busy: u32,
    /// Bus-Off 进入次数（饱和）。
    pub bus_off_entries: u32,
}

/// `ECR/PSR` 的一次快照；读 PSR 会把 LEC 复位为 7，这是硬件语义。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ErrorCounters {
    /// 发送错误计数 TEC。
    pub tx_error: u8,
    /// 接收错误计数 REC。
    pub rx_error: u8,
    /// 最近一次协议错误。
    pub last_error: LastError,
    /// Bus-Off 状态。
    pub bus_off: bool,
    /// Error Passive 状态。
    pub error_passive: bool,
    /// Error Warning 状态。
    pub error_warning: bool,
}

/// FDCAN1 的唯一所有者：节点地址、引脚与累计计数。
pub struct Can {
    _rx: PA11,
    _tx: PA12,
    node_addr: u8,
    stats: CanStats,
    bus_off: bool,
}

impl Can {
    /// 配置 GPIO/RCC/FDCAN1 并启动外设；任何读回不一致都返回错误。
    ///
    /// 调用前 `embassy_stm32::init` 已把 SYSCLK/PCLK1 配到 170 MHz，`service_clock`
    /// 负责读回校验；本函数只切 `FDCANSEL` 与 FDCAN1 的外设时钟。
    pub fn new(pins: CanPins, node_addr: u8) -> Result<Self, CanInitError> {
        if !(NODE_ADDR_MIN..=NODE_ADDR_MAX).contains(&node_addr) {
            return Err(CanInitError::InvalidNodeAddr);
        }

        RCC.ahb2enr().modify(|w| w.set_gpioaen(true));
        configure_pins();

        RCC.ccipr().modify(|w| w.set_fdcansel(Fdcansel::PCLK1));
        RCC.apb1enr1().modify(|w| w.set_fdcanen(true));
        RCC.apb1rstr1().modify(|w| w.set_fdcanrst(true));
        RCC.apb1rstr1().modify(|w| w.set_fdcanrst(false));

        FDCAN1.cccr().modify(|w| w.set_init(true));
        wait_init(true)?;
        FDCAN1.cccr().modify(|w| w.set_cce(true));

        let mut word = 0usize;
        while word < RAM_TOTAL_WORDS {
            ram_write(word, 0);
            word += 1;
        }

        FDCAN1.ckdiv().write(|w| w.set_pdiv(Pdiv::DIV_1));
        FDCAN1.nbtp().write(|w| {
            w.set_nsjw(CAN_NSJW);
            w.set_nbrp(CAN_NBRP);
            w.set_ntseg1(CAN_NTSEG1);
            w.set_ntseg2(CAN_NTSEG2);
        });
        // 经典 CAN 不使用数据段位定时/TDC；显式清零，避免复位值 0x00000A33 残留。
        FDCAN1.dbtp().write(|w| w.set_tdc(false));
        FDCAN1.tdcr().write(|w| {
            w.set_tdcf(0);
            w.set_tdco(0);
        });

        FDCAN1.rxgfc().write(|w| {
            w.set_lss(RAM_FILTER_ELEMENTS);
            w.set_lse(0);
            w.set_anfs(Anfs::REJECT);
            w.set_anfe(Anfe::REJECT);
            w.set_rrfs(true);
            w.set_rrfe(true);
            w.set_f0om(false);
            w.set_f1om(false);
        });
        ram_write(RAM_STD_FILTER_WORD, filter_word(cmd_id(node_addr)));
        FDCAN1.txbc().modify(|w| w.set_tfqm(true));

        FDCAN1.cccr().modify(|w| {
            w.set_test(false);
            w.set_mon(false);
            w.set_asm(false);
            w.set_dar(false);
            w.set_txp(true);
            w.set_fdoe(false);
            w.set_brse(false);
            w.set_pxhd(false);
            w.set_efbi(false);
            w.set_niso(false);
        });
        FDCAN1.cccr().modify(|w| {
            w.set_cce(false);
            w.set_init(false);
        });
        wait_init(false)?;

        if !config_matches() {
            return Err(CanInitError::Readback);
        }

        let CanPins { rx, tx } = pins;
        Ok(Self {
            _rx: rx,
            _tx: tx,
            node_addr,
            stats: CanStats::default(),
            bus_off: false,
        })
    }

    /// 节点地址（1..=127）。
    pub const fn node_addr(&self) -> u8 {
        self.node_addr
    }

    /// 累计事件计数快照。
    pub const fn stats(&self) -> CanStats {
        self.stats
    }

    /// 非阻塞取一帧经典标准帧；FIFO 空返回 [`RxError::Empty`]。
    ///
    /// 无论校验是否通过，读到的元素都会 ack，避免 FIFO 卡死；拒绝的帧只计数。
    pub fn try_recv(&mut self) -> Result<ClassicFrame, RxError> {
        let status = FDCAN1.rxfs(0).read();
        if status.rfl() {
            self.stats.rx_lost = self.stats.rx_lost.saturating_add(1);
            // RXF0S.RF0L 是 IR.RF0L 的只读镜像；只能写 rc_w1 的 IR 位清零。
            FDCAN1.ir().write(|w| w.set_rfl(0, true));
        }
        if status.ffl() == 0 {
            return Err(RxError::Empty);
        }

        let index = match status.fgi() {
            0 => 0usize,
            1 => 1,
            _ => 2,
        };
        let base = RAM_RX_FIFO0_WORD + index * RAM_ELEM_WORDS;
        let r0 = ram_read(base);
        let r1 = ram_read(base + 1);

        if let Some(reason) = validate_header(r0, r1, self.node_addr) {
            FDCAN1.rxfa(0).write(|w| w.set_fai(index as u8));
            self.stats.rx_rejected = self.stats.rx_rejected.saturating_add(1);
            return Err(RxError::Rejected(reason));
        }
        // 先读完载荷再 ack：ack 会释放槽位，高优先级中断期间新帧可能覆写该槽。
        let data = read_payload8(base + 2);
        FDCAN1.rxfa(0).write(|w| w.set_fai(index as u8));

        let std_id = ((r0 >> STD_ID_SHIFT) & STD_ID_MASK) as u16;
        let len = ((r1 >> DLC_SHIFT) & DLC_MASK) as u8;
        Ok(ClassicFrame { std_id, len, data })
    }

    /// 非阻塞发一帧经典标准帧。
    pub fn try_send(&mut self, frame: &ClassicFrame) -> Result<(), TxError> {
        if frame.std_id > STD_ID_MASK as u16 || frame.len > CLASSIC_MAX_LEN {
            return Err(TxError::InvalidFrame);
        }
        self.enqueue(frame.std_id, frame.len, &frame.data)
    }

    /// `ECR/PSR` 快照；读 PSR 会把 `LEC` 置 7。
    pub fn error_counters(&self) -> ErrorCounters {
        let ecr = FDCAN1.ecr().read();
        let psr = FDCAN1.psr().read();
        ErrorCounters {
            tx_error: ecr.tec(),
            rx_error: ecr.rec(),
            last_error: LastError::from_code(psr.lec().to_bits()),
            bus_off: psr.bo(),
            error_passive: psr.ep(),
            error_warning: psr.ew(),
        }
    }

    /// 不阻塞地推进 Bus-Off 恢复：第一次看到 `PSR.BO` 且 `CCCR.INIT=1` 时清 `INIT`，
    /// 之后硬件等待 129×11 个隐性位；本函数只报告进度。
    pub fn poll_bus_off_recover(&mut self) -> Recovery {
        if !FDCAN1.psr().read().bo() {
            self.bus_off = false;
            return Recovery::NotBusOff;
        }
        if !self.bus_off {
            self.bus_off = true;
            self.stats.bus_off_entries = self.stats.bus_off_entries.saturating_add(1);
        }
        if FDCAN1.cccr().read().init() {
            FDCAN1.cccr().modify(|w| {
                w.set_cce(false);
                w.set_init(false);
            });
            Recovery::Initiated
        } else {
            Recovery::Waiting
        }
    }

    /// 把 8 B 载荷写进 Tx 队列的当前 put 位置并置 TXBAR。
    fn enqueue(&mut self, id: u16, len: u8, data: &[u8; 8]) -> Result<(), TxError> {
        if self.bus_off || FDCAN1.cccr().read().init() {
            return Err(TxError::NotReady);
        }
        let txfqs = FDCAN1.txfqs().read();
        if txfqs.tfqf() {
            self.stats.tx_busy = self.stats.tx_busy.saturating_add(1);
            return Err(TxError::Busy);
        }
        let slot = match txfqs.tfqpi() {
            0 => 0u8,
            1 => 1,
            _ => 2,
        };
        let base = RAM_TX_FIFO_WORD + slot as usize * RAM_ELEM_WORDS;
        let w0 = (id as u32) << STD_ID_SHIFT;
        let w1 = (len as u32) << DLC_SHIFT;
        ram_write(base, w0);
        ram_write(base + 1, w1);
        write_payload8(base + 2, data);
        request_tx(slot);
        Ok(())
    }
}

/// PA11/PA12 → AF9；RX 内部上拉，断线时保持隐性。
fn configure_pins() {
    GPIOA.moder().modify(|w| {
        w.set_moder(11, Moder::ALTERNATE);
        w.set_moder(12, Moder::ALTERNATE);
    });
    GPIOA.ospeedr().modify(|w| {
        w.set_ospeedr(11, Ospeedr::HIGHSPEED);
        w.set_ospeedr(12, Ospeedr::HIGHSPEED);
    });
    GPIOA.pupdr().modify(|w| {
        w.set_pupdr(11, Pupdr::PULLUP);
        w.set_pupdr(12, Pupdr::FLOATING);
    });
    // AFRH 的下标是 pin - 8：PA11 -> 3、PA12 -> 4；PAC 的 set_afr 断言 n < 8。
    GPIOA.afr(1).modify(|w| {
        w.set_afr(11 - 8, 9);
        w.set_afr(12 - 8, 9);
    });
}

/// 有界等待 `CCCR.INIT` 等于目标值。
fn wait_init(expected: bool) -> Result<(), CanInitError> {
    let mut spins = 0u32;
    while FDCAN1.cccr().read().init() != expected {
        if spins == INIT_SPIN_LIMIT {
            return Err(CanInitError::Timeout);
        }
        spins += 1;
        core::hint::spin_loop();
    }
    Ok(())
}

/// 读回关键寄存器；任何一字段不符都不允许继续跑。
fn config_matches() -> bool {
    let cccr = FDCAN1.cccr().read();
    let rxgfc = FDCAN1.rxgfc().read();
    !cccr.init()
        && !cccr.cce()
        && !cccr.fdoe()
        && !cccr.brse()
        && cccr.txp()
        && !cccr.dar()
        && FDCAN1.nbtp().read().0 == CAN_NBTP
        && FDCAN1.dbtp().read().0 == 0
        && FDCAN1.tdcr().read().0 == 0
        && FDCAN1.ckdiv().read().pdiv() == Pdiv::DIV_1
        && FDCAN1.txbc().read().tfqm()
        && rxgfc.lss() == RAM_FILTER_ELEMENTS
        && rxgfc.lse() == 0
        && rxgfc.anfs() == Anfs::REJECT
        && rxgfc.anfe() == Anfe::REJECT
        && rxgfc.rrfs()
        && rxgfc.rrfe()
        && !rxgfc.f0om()
        && !rxgfc.f1om()
        && RCC.ccipr().read().fdcansel() == Fdcansel::PCLK1
        && RCC.apb1enr1().read().fdcanen()
}

/// 标准过滤器元素：经典过滤、命中存 FIFO0、`(id & mask) == (SFID1 & mask)`。
const fn filter_word(std_id: u16) -> u32 {
    (SFT_CLASSIC << 30) | (SFEC_RX_FIFO0 << 27) | ((std_id as u32) << FILTER_ID_SHIFT) | STD_ID_MASK
}

/// 校验头部是否为本节点、经典标准帧、DLC<=8。
fn validate_header(r0: u32, r1: u32, node_addr: u8) -> Option<RxReject> {
    if r0 & XTD_BIT != 0 {
        return Some(RxReject::ExtendedId);
    }
    if r0 & RTR_BIT != 0 {
        return Some(RxReject::RemoteFrame);
    }
    let id = ((r0 >> STD_ID_SHIFT) & STD_ID_MASK) as u16;
    if id != cmd_id(node_addr) {
        return Some(RxReject::ForeignId);
    }
    if r1 & FDF_BIT != 0 {
        return Some(RxReject::FdFrame);
    }
    let dlc = (r1 >> DLC_SHIFT) & DLC_MASK;
    if dlc > CLASSIC_MAX_LEN as u32 {
        return Some(RxReject::TooLong);
    }
    None
}

/// 消息 RAM 的 32 bit 字指针；`word` 必须 < [`RAM_TOTAL_WORDS`]。
#[inline]
fn ram_ptr(word: usize) -> *mut u32 {
    FDCANRAM1.as_ptr().cast::<u32>().wrapping_add(word)
}

#[inline]
fn ram_read(word: usize) -> u32 {
    // SAFETY: callers keep word < 212, inside the 848 B FDCAN1 message RAM.
    unsafe { core::ptr::read_volatile(ram_ptr(word)) }
}

#[inline]
fn ram_write(word: usize, value: u32) {
    // SAFETY: same bound as `ram_read`; word is computed from the fixed layout.
    unsafe { core::ptr::write_volatile(ram_ptr(word), value) }
}

/// 读 8 B 载荷（2 个字）。
fn read_payload8(word: usize) -> [u8; 8] {
    let [a0, a1, a2, a3] = ram_read(word).to_le_bytes();
    let [b0, b1, b2, b3] = ram_read(word + 1).to_le_bytes();
    [a0, a1, a2, a3, b0, b1, b2, b3]
}

/// 写 8 B 载荷（2 个字）。
fn write_payload8(word: usize, bytes: &[u8; 8]) {
    ram_write(
        word,
        u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]),
    );
    ram_write(
        word + 1,
        u32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]),
    );
}

/// 置 `TXBAR` 对应缓冲的请求位；常量下标避免 PAC 的运行时断言。
fn request_tx(slot: u8) {
    match slot {
        0 => FDCAN1.txbar().write(|w| w.set_ar(0, true)),
        1 => FDCAN1.txbar().write(|w| w.set_ar(1, true)),
        _ => FDCAN1.txbar().write(|w| w.set_ar(2, true)),
    }
}
