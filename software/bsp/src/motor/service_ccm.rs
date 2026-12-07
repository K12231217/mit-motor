//! CCM-SRAM 启动搬运：把 `.ccmram` 段的 FLASH 负载复制到 `0x1000_0000`。
//!
//! 20 kHz 快环代码由 `#[link_section = ".ccmram.text"]` 落到 CCM-SRAM；cortex-m-rt
//! 的复位代码只初始化 `.data`/`.bss`，不搬 `.ccmram`，因此 `init()` 必须在调用
//! `FastLoop::new` 或 `run_fast_step` 之前调用 [`init_ccmram`]。
//!
//! 链接器符号由 `software/firmware/memory.x` 导出：
//! - `_sccmram`  CCM-SRAM VMA 起点（`0x1000_0000`）；
//! - `_eccmram`  CCM-SRAM VMA 终点；
//! - `_siccmram` `.ccmram` 在 FLASH 中的 LMA 起点。
//!
//! 三者都按 4 字节对齐；段为空时搬运是 no-op。

use core::ptr::addr_of;

extern "C" {
    static _sccmram: u32;
    static _eccmram: u32;
    static _siccmram: u32;
}

/// 按字把 `src_start` 起的 `dst_end - dst_start` 字节复制到 `dst_start`。
///
/// # Safety
/// 只能在复位后的单核启动阶段调用一次，且 `dst_start..dst_end` 必须是可写的
/// CCM-SRAM、`src_start` 必须指向可读的 FLASH 负载；两个区间不得重叠。
/// 调用后到复制完成前不得执行任何 `.ccmram` 内的代码。
pub unsafe fn copy_ccmram(dst_start: *mut u32, dst_end: *mut u32, src_start: *const u32) {
    let mut dst = dst_start;
    let mut src = src_start;
    while dst < dst_end {
        core::ptr::write_volatile(dst, core::ptr::read_volatile(src));
        dst = dst.add(1);
        src = src.add(1);
    }
    // 数据写完后先 dsb 再 isb：后续取指必须看到新写入的 CCM-SRAM 指令。
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
}

/// 启动搬运入口：读取链接器符号并复制整个 `.ccmram` 段。
///
/// 调用者必须保证此时还没有执行任何 `.ccmram` 符号（`main::init` 在
/// `emergency_moe_off()` 之后、`FastLoop::new`/`enable_update_irq()` 之前调用）。
#[inline(never)]
pub fn init_ccmram() {
    let dst_start = addr_of!(_sccmram) as *mut u32;
    let dst_end = addr_of!(_eccmram) as *mut u32;
    let src_start = addr_of!(_siccmram);
    // SAFETY: `memory.x` 保证 `_sccmram`/`_eccmram`/`_siccmram` 4 字节对齐，
    // `.ccmram` 的 VMA 在 CCM-SRAM、LMA 在 FLASH；本函数是启动期一次性搬运。
    unsafe { copy_ccmram(dst_start, dst_end, src_start) }
}
