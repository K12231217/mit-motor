//! Flash bank 2 的标定档案读写（A/B 双槽，每槽 2 页）。
//!
//! 记录字节布局与 CRC 在 `contracts::motor::protocol_calib`；本模块只负责
//! "擦两页 → 按 64 bit 双字编程 → 回读校验"。代码在 bank 1，擦写 bank 2 不会
//! 停取指（RM0440 Table 7 的 RWW），因此只在 `init`/标定任务里调用，不进 20 kHz 环。
//!
//! 擦写序列按 RM0440 §3.3.7（双 bank 下 `PNB` 64–127 为 bank 2）与 §3.3.8
//! （64 bit 双字编程：先写低字、再写高字，之后只等 BSY）。单 bank 映射下
//! `0x0804_0000` 不存在，擦写与读取一律拒绝，避免破坏单 bank 映射。

use contracts::motor::config_hw::{CALIB_SLOT_BYTES, FLASH_BANK2_BASE, FLASH_PAGE_BYTES};
use contracts::motor::protocol_calib::CALIB_RECORD_BYTES;
use embassy_stm32::pac;

const KEY1: u32 = 0x4567_0123;
const KEY2: u32 = 0xCDEF_89AB;

/// bank 2 的页号从 0 起；bank 由 `FLASH_CR.BKER` 选（RM0440 Rev 9 p.135：
/// `BKER=1` 选中 bank 2，PNB 是 bank 内页号；128 KB 器件每 bank 32 页）。
const BANK2_FIRST_PAGE: u8 = 0;

const _: () = assert!(BANK2_FIRST_PAGE + 4 <= 32);

/// `FLASH_OPTR.DBANK`（RM0440 Rev 9 §3.3.1）：1 = 双 bank。
const OPTR_DBANK: u32 = 1 << 22;

/// 等待 flash 空闲的循环上限；超时即报错，不无限等。覆盖 82 µs 双字编程与
/// ~40 ms 页擦除（170 MHz 下 ≤0.7 M 周期），留足余量仍能在 ~0.5 s 内判超时。
const BUSY_LIMIT: u32 = 16_000_000;

/// A/B 槽。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibSlot {
    /// 槽 A（bank 2 起始）。
    A,
    /// 槽 B（紧跟槽 A）。
    B,
}

impl CalibSlot {
    /// 槽起始地址。
    pub const fn address(self) -> u32 {
        match self {
            Self::A => FLASH_BANK2_BASE,
            Self::B => FLASH_BANK2_BASE + CALIB_SLOT_BYTES,
        }
    }
}

/// 读写失败原因。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalibFlashError {
    /// BSY 一直不清。
    Timeout,
    /// 擦除/编程期间置位了错误标志。
    Fault,
    /// 回读与写入不一致。
    Verify,
    /// 擦除阶段报错。
    Erase,
    /// 编程阶段报错。
    Program,
    /// 写路径尚未启用。
    Disabled,
    /// 当前映射是单 bank，`0x0804_0000` 不是合法 flash。
    SingleBank,
}

/// 写路径总开关。
pub const CALIB_WRITE_ENABLED: bool = true;

/// 读一槽记录原始字节（不做 CRC，交给 `CalibRecord::decode`）。
pub fn read(slot: CalibSlot) -> Result<[u8; CALIB_RECORD_BYTES], CalibFlashError> {
    if !dual_bank() {
        return Err(CalibFlashError::SingleBank);
    }
    Ok(read_raw(slot))
}

/// 一次读回两个槽的原始 64 B，供启动期 A/B 选择。
pub fn read_pair() -> Result<([u8; CALIB_RECORD_BYTES], [u8; CALIB_RECORD_BYTES]), CalibFlashError>
{
    if !dual_bank() {
        return Err(CalibFlashError::SingleBank);
    }
    Ok((read_raw(CalibSlot::A), read_raw(CalibSlot::B)))
}

/// 芯片 96 bit UID（`0x1FFF_7590` 起 3 个字，小端按字节返回）。
pub fn uid96() -> [u8; 12] {
    const UID_BASE: u32 = 0x1FFF_7590;
    let base = UID_BASE as *const u32;
    let mut out = [0u8; 12];
    for (word, bytes) in out.as_chunks_mut::<4>().0.iter_mut().enumerate() {
        // 系统存储区的只读 UID。
        let value = unsafe { core::ptr::read_volatile(base.add(word)) };
        *bytes = value.to_le_bytes();
    }
    out
}

/// 擦除槽所在的两页并写入一条记录；内容已相同则跳过擦写，写入后回读校验。
pub fn write(slot: CalibSlot, raw: &[u8; CALIB_RECORD_BYTES]) -> Result<(), CalibFlashError> {
    if !CALIB_WRITE_ENABLED {
        return Err(CalibFlashError::Disabled);
    }
    if !dual_bank() {
        return Err(CalibFlashError::SingleBank);
    }
    if &read_raw(slot) == raw {
        return Ok(());
    }
    let flash = pac::FLASH;
    let guard = FlashLockGuard::acquire();
    let outcome = erase_slot(&flash, slot).and_then(|()| program(&flash, slot.address(), raw));
    clear_flags(&flash);
    drop(guard);
    outcome?;
    if &read_raw(slot) != raw {
        return Err(CalibFlashError::Verify);
    }
    Ok(())
}

/// `unlock()` 之后无论成功、超时还是错误返回，`Drop` 都把 `FLASH_CR.LOCK` 置回 1。
struct FlashLockGuard;

impl FlashLockGuard {
    fn acquire() -> Self {
        let flash = pac::FLASH;
        unlock(&flash);
        Self
    }
}

impl Drop for FlashLockGuard {
    fn drop(&mut self) {
        let flash = pac::FLASH;
        lock(&flash);
    }
}

fn dual_bank() -> bool {
    pac::FLASH.optr().read().0 & OPTR_DBANK != 0
}

#[inline(never)]
fn read_raw(slot: CalibSlot) -> [u8; CALIB_RECORD_BYTES] {
    let base = slot.address() as *const u32;
    let mut out = [0u8; CALIB_RECORD_BYTES];
    // bank 2 是 memory-mapped flash；按 32 bit 对齐读，只读不改状态。
    for (word, chunk) in out.as_chunks_mut::<4>().0.iter_mut().enumerate() {
        *chunk = unsafe { core::ptr::read_volatile(base.add(word)) }.to_le_bytes();
    }
    out
}

#[inline(never)]
fn erase_slot(flash: &pac::flash::Flash, slot: CalibSlot) -> Result<(), CalibFlashError> {
    let base = slot.address();
    let pages = CALIB_SLOT_BYTES / FLASH_PAGE_BYTES;
    for page in 0..pages {
        let addr = base + page * FLASH_PAGE_BYTES;
        erase_page(flash, addr)?;
    }
    Ok(())
}

fn unlock(flash: &pac::flash::Flash) {
    flash.keyr().write_value(KEY1);
    flash.keyr().write_value(KEY2);
}

fn lock(flash: &pac::flash::Flash) {
    flash.cr().modify(|w| w.set_lock(true));
}

/// 只等 `!BSY`，不看错误标志：调用方随后会清掉上一轮残留的 `PROGERR` 等。
#[inline(never)]
fn wait_not_busy(flash: &pac::flash::Flash) -> Result<(), CalibFlashError> {
    for _ in 0..BUSY_LIMIT {
        if !flash.sr().read().bsy() {
            return Ok(());
        }
    }
    Err(CalibFlashError::Timeout)
}

#[inline(never)]
fn wait_idle(flash: &pac::flash::Flash) -> Result<(), CalibFlashError> {
    for _ in 0..BUSY_LIMIT {
        let sr = flash.sr().read();
        if sr.bsy() {
            continue;
        }
        if has_error(&sr) {
            return Err(CalibFlashError::Fault);
        }
        return Ok(());
    }
    Err(CalibFlashError::Timeout)
}

/// STRT/双字写之后：硬件的 BSY 不是同一拍置位，先等它起来再等它落下；
/// 等待期间任一错误标志置位立即返回。跑满上限仍未见 `BSY`/`EOP` 说明操作
/// 根本没有启动，必须报超时，绝不静默当成成功。
#[inline(never)]
fn wait_busy_then_idle(flash: &pac::flash::Flash) -> Result<(), CalibFlashError> {
    for _ in 0..BUSY_LIMIT {
        let sr = flash.sr().read();
        if has_error(&sr) {
            return Err(CalibFlashError::Fault);
        }
        if sr.bsy() || sr.eop() {
            return wait_idle(flash);
        }
    }
    Err(CalibFlashError::Timeout)
}

#[inline(never)]
fn has_error(sr: &pac::flash::regs::Sr) -> bool {
    sr.operr()
        || sr.progerr()
        || sr.wrperr()
        || sr.pgaerr()
        || sr.sizerr()
        || sr.pgserr()
        || sr.miserr()
}

#[inline(never)]
fn clear_flags(flash: &pac::flash::Flash) {
    flash.sr().modify(|w| {
        w.set_eop(true);
        w.set_operr(true);
        w.set_progerr(true);
        w.set_wrperr(true);
        w.set_pgaerr(true);
        w.set_sizerr(true);
        w.set_pgserr(true);
        w.set_miserr(true);
    });
}

#[inline(never)]
fn check_flags(flash: &pac::flash::Flash) -> Result<(), CalibFlashError> {
    if has_error(&flash.sr().read()) {
        return Err(CalibFlashError::Fault);
    }
    Ok(())
}

#[inline(never)]
fn erase_page(flash: &pac::flash::Flash, address: u32) -> Result<(), CalibFlashError> {
    let offset = address - FLASH_BANK2_BASE;
    let page = BANK2_FIRST_PAGE + (offset / FLASH_PAGE_BYTES) as u8;

    wait_not_busy(flash)?;
    clear_flags(flash);
    flash.cr().modify(|w| {
        w.set_pg(false);
        w.set_per(true);
        // MER1(bit2)/MER2(bit15) 必须先清零，否则 PGSERR（RM0440 §3.3.6 步骤 2）。
        w.0 &= !((1 << 2) | (1 << 15));
        w.set_pnb(page);
        // RM0440 Rev 9 p.135：CR bit11 = BKER，1 = 选中 bank 2 做页擦除；
        // PAC 未生成该位，直接置原值。
        w.0 |= 1 << 11;
        w.set_strt(true);
    });
    cortex_m::asm::dsb();
    wait_busy_then_idle(flash)?;
    check_flags(flash)?;
    clear_flags(flash);
    Ok(())
}

#[inline(never)]
fn program(
    flash: &pac::flash::Flash,
    address: u32,
    raw: &[u8; CALIB_RECORD_BYTES],
) -> Result<(), CalibFlashError> {
    wait_not_busy(flash)?;
    clear_flags(flash);
    flash.cr().modify(|w| {
        w.set_per(false);
        w.0 &= !((1 << 2) | (1 << 15));
        w.set_pg(true);
    });

    let mut addr = address;
    for chunk in raw.as_chunks::<8>().0 {
        let mut lo = [0u8; 4];
        let mut hi = [0u8; 4];
        lo.copy_from_slice(&chunk[..4]);
        hi.copy_from_slice(&chunk[4..]);
        // 目标在 bank 2 且已解锁、已进入编程模式；双字必须一次写完再等 BSY。
        unsafe {
            core::ptr::write_volatile(addr as *mut u32, u32::from_le_bytes(lo));
            core::ptr::write_volatile((addr + 4) as *mut u32, u32::from_le_bytes(hi));
        }
        cortex_m::asm::dsb();
        wait_busy_then_idle(flash)?;
        check_flags(flash)?;
        clear_flags(flash);
        addr += 8;
    }
    Ok(())
}

/// 原始状态字（调试用；位含义见 RM0440 FLASH_SR）。
pub fn status_bits() -> u32 {
    pac::FLASH.sr().read().0
}
