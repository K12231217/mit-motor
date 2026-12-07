# STM32G474 20 kHz 硬实时 ISR 周期（Cycle）优化复盘与硅片实证

> 归档日期：2026-12-08 · 关联 PR：`#10`（`6f1a397`）、`#11`（`e699e1b`）、`#12`（`39519ad`）、`#13`（`0f34e68`）· 主控：STM32G474RBT3 @ 170 MHz（50 µs 周期 = 8,500 cycles，25 µs 硬预算 = 4,250 cycles）。

---

## 1. 优化总账（全真板 DWT 实测）

| 阶段 / PR | 核心改动 | `safe-off` `isr_last / isr_max` | `enable-zero` WCET (`isr_max`) | `FastLoop::step` Cold ART | Flash 镜像 / `.ccmram` | `audit` 符号 / veneer / `stack` |
|---|---|---:|---:|---:|---:|---:|
| **基线（重构前）** | 20 kHz ISR 内同步轮询 MT6701（10.625 MHz）+ 外环速度/MIT + 纯 Flash | — | `4,400`（**超预算 overrun=2**） | `1,691` cyc (9.95 µs) | ~46 KB / 0 B | — |
| **PR #10（`6f1a397`）** | 编码器/速度/MIT 解耦至外环 + 4-word 无锁 seqlock 线性外推 + SPI 降频 5.3125 MHz | `1,818 / 2,280` | `3,098` (18.22 µs) | `1,691` cyc (9.95 µs) | `46,016 B` / `0 B` | 24 / 0 / `208 B` |
| **PR #11（`e699e1b`）** | `foc-fast-core` + `run_fast_step` 入 0-WS CCM-SRAM + `xtask` 穿透 veneer | `1,804 / 2,268` | `3,090` (18.18 µs) | **`831` cyc (4.89 µs, 2.03×)** | `47,560 B` / `3,816 B` | 27 / 3 / `208 B` |
| **PR #12（`39519ad`）** | **Wave 1**：整条 20 kHz ISR 入 CCM + Thin-LTO + ADC 窗内预算 `sin_cos` + 拆 `ctrl @4` | `1,211 / 1,594` | `1,935` (11.38 µs) | `831` cyc (4.89 µs) | `46,192 B` / `6,992 B` | 18 / 4 / `240 B` |
| **PR #13（`0f34e68`）** | **Wave 2**：`FLASH_ACR.PRFTEN=1` + 20 kHz ADC 采样链入 CCM + 修复 4 处潜伏时序地雷 | **`1,086 / 1,449`** (6.39 / 8.52 µs) | **`1,810`** (10.65 µs) | **`831`** cyc (4.89 µs) | `46,116 B` (70.4%) / `7,300 B` (22.3%) | 19 / 3 / `240 B ≤ 256 B` |

- **累计实测收益（相对 PR #10 纯 Flash 解耦基线）**：
  - `safe-off`：`isr_last` **-40.3%**（`1,818 → 1,086`），`isr_max` **-36.4%**（`2,280 → 1,449`）；
  - `enable-zero` WCET：`isr_max` **-41.6%**（`3,098 → 1,810`，省下 **1,288 cycles = 7.58 µs**）；
  - `FastLoop::step` 纯计算（受控 `MOE=0` 同代码 A/B，200 拍，输出校验 `0xc51486e2` 比特一致）：Warm ART `1,644 → 812`（**-50.6%, 2.02×**），Cold ART `1,691 → 831`（**-50.9%, 2.03×**）；
  - **带电机闭环 WCET 估算（INFERENCE）**：`1,810 + 831 ≈ 2,641 cycles`（**15.5 µs**），相对 `4,250 cycles`（25 µs）硬上限保留 **~38%（9.5 µs）安全余量**。

---

## 2. 六条优化主线与物理根因

### 2.1 多速率解耦：把慢外设与外环踢出 20 kHz ISR（PR #10、#12）
- **问题**：20 kHz 电流环直接轮询 MT6701 SPI（3 字节）+ 跑 `EncoderMonitor` + 速度微分 + MIT 阻抗，导致 `enable-zero` 实测 `isr_max = 4,400 > 4,250`（超预算），且 10.625 MHz SPI 在真板上产生 `29–56 / 20,006` CRC 错帧。
- **改法**：对照本地参考工程 `YHorizon-JM`（`servo.c`，4 kHz 外环）与 `VESC`（独立编码器线程），将 MT6701 降频至 **5.3125 MHz**（实板 CRC 错降为 `0 / 501`），将 `Encoder + EncoderMonitor + 速度 + MIT` 移至独立 **`ctrl @4`** 任务（与 `calib @2` 的 256 点 TLS SVD 彻底隔离，避免阻塞触发 5 ms `EncoderLoss`），通过 4-word 无锁 `EncSnapshot` seqlock 发布给 20 kHz ISR 做 `≤5 ms` 线性外推。

### 2.2 0-WS CCM-SRAM 执行：消灭 4-WS Flash 取指与 1 KiB I-Cache 抖动（PR #11、#12、#13）
- **物理根因**：STM32G474 @ 170 MHz（Range 1 Boost）下 Flash 需要 **4 个等待周期（`LATENCY=4`）**，而 ART I-Cache 仅 **1 KiB**。`FastLoop::step`（2.5 KB）与 `TIM1_UP_TIM16`（1.7 KB）均超过 1 KiB，在 Flash 中即便热循环也会每拍 thrash I-Cache；加上 `embassy-stm32` 默认 `PRFTEN=0`，每次 miss 付出 ~4–5 cycles 停顿。
- **实现细节**：
  1. [memory.x](../../software/firmware/memory.x) 新增 `.ccmram : ALIGN(4) { _sccmram = .; LONG(0); *(.ccmram .ccmram.*); . = ALIGN(4); _eccmram = .; } > CCMRAM AT> FLASH`（`INSERT AFTER .got`，避免污染 `__ebss` / `__sheap`；首部 4 B 占位防止 `_sccmram` 覆盖首函数标签导致 `stack` 漏计栈帧）；
  2. [service_ccm.rs](../../software/bsp/src/motor/service_ccm.rs) 在 `main::init()` 中紧随 `emergency_moe_off()` 完成 `_siccmram → _sccmram.._eccmram` 32-bit 搬运 + `dsb sy` + `isb sy`；
  3. 热路径函数（`TIM1_UP_TIM16`、`run_fast_step`、`foc-fast-core` 热函数、7 个 ISR helper、以及 `bus_adc::Adc::{take_sample, take_sample_bounded}`）通过 `#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]` 落入 `0x1000_0000..0x1000_1c84`（`7,300 B = 22.3%` of 32 KiB），函数内全部 PC 相对浮点常量池（`vldr [pc, #...]`）随之落入 0-WS D-Code 总线；
  4. **安全底线严格留守 Flash（`0x0800_xxxx`）**：`Reset`、`NMI`、`HardFault`、`MemManage`、`BusFault`、`UsageFault`、`SVCall`、`PendSV`、`SysTick`、`rust_begin_unwind`（内联 `emergency_moe_off`）与 `init_ccmram` 100% 留在 Flash；
  5. **门禁同步硬化**：[elf_audit.rs](../../software/xtask/src/elf_audit.rs) 双向解析 `movw r12 + movt r12 + bx r12` 长跳 veneer 并穿透递归 `audit` 与 `stack`（未解析/越界直接 FAIL）；`xtask size` 校验 `.ccmram` VMA/LMA、32 KiB 上限与 Flash 二进制镜像 LMA 覆盖。
- **工具链踩坑记录**：不可用链接脚本通配 `*foc_fast_core*.o(.text*)`，Windows 下 `rust-lld` 会在 HIL feature 链接时偶发 `0xC0000374` 堆损坏；改用源码 `#[link_section = ".ccmram.text"]` 稳定可控。

### 2.3 Thin-LTO + 单 CGU：消除跨 crate 废调用与小函数回跳 veneer（PR #12）
- **问题**：[software/firmware/Cargo.toml](../../software/firmware/Cargo.toml) 原 `[profile.release]` 仅有 `debug = 2`，未开 LTO，导致 `Adc::take_sample`（18 B）、`SafetyInterlock::latch`（16 B）、`ActiveCalibration::is_valid`（20 B）、`CmdSnapshot::read_once`（110 B）、`Pwm::set_duty`（396 B）全走跨 crate `bl`，甚至出现 20 B 小函数绕 10 B 长跳 veneer 从 CCM 跳回 Flash。
- **改法**：开启 `lto = "thin"` + `codegen-units = 1`，同时在 ISR 大 helper 上保留 `#[inline(never)]` 避免互斥栈帧合并顶穿 256 B 栈限。结果：小函数直接内联进 CCM 调用方（**无需放宽 `contracts`/`motor-safety` 的 `#![forbid(unsafe_code)]`**），可达符号 `27 → 18`，Flash 镜像不增反降（`47,560 → 46,116 B`），`stack` 稳定 `240 B ≤ 256 B`。

### 2.4 计算与 ADC 硬件转换窗重叠（Latency Hiding）及对 `ADC1_2` JEOS 的证伪（PR #12）
- **物理窗口**：`TIM1_TRGO2` 在中心对齐谷底（`CNT=0`）硬件触发三路注入 ADC（`SMP=0b011` = 24.5 cyc + 12.5 SAR = 37 cyc @ 10.625 MHz = **3.48 µs = 592 cycles**）。
- **改法**：在 `TIM1_UP_TIM16` 中把 `update_command` → `update_encoder_view` → **`sin_cos(enc_theta_e)`** 全部放到 `take_sample()` 之前，新增 `FastLoop::step_with_frame(input, SinCos)`（附 host 逐位等价单测）。
- **为什么最终否决“切 `ADC1_2` JEOS 中断”**：Wave 1 真板实测 `take_sample_bounded()` 入口 `tim1_cnt = 649 > 592`——证明 **592 cycles 的 ADC 转换窗已被 100% 掩盖，CPU 零周期自旋等待**。若硬切 `ADC1_2` JEOS，不仅**省下 0 周期**，反而会让 PWM CCR 更新相位滞后 **+3.48 µs**、ADC 超时检测从 **50 µs** 退化到 **1 ms**（负优化），遂按实测数据果断否决。

### 2.5 开启 `FLASH_ACR.PRFTEN = 1` 与连带挖出的 4 处潜伏硅片时序地雷（PR #13）
- **现象**：在 [service_clock.rs](../../software/bsp/src/motor/service_clock.rs) 开启 `FLASH_ACR.PRFTEN = 1`（+ `dsb/isb` + `verify()` 回读锁定）后，真板冷上电 100% 复现 3 个异常：`comp6 out=true, bif=true`、`adc0` 整体偏 `+5.25 LSB` 且 `zero_cal fault=2 (BadWindow)`、`enc_io crc_err=17`；单变量关闭 `PRFTEN` 后瞬间全恢复。
- **物理根因**：此前 `PRFTEN=0` 下 4-WS Flash 意外把 `cortex_m::asm::delay()` 拖慢了 ~2.5×，并放慢了外设时钟使能后的紧邻写操作，掩盖了 4 处欠裕量时序：
  1. **RCC 时钟门传播竞态（RM0440 §7.2.17）**：[bus_comp.rs](../../software/bsp/src/motor/bus_comp.rs) 写 `RCC_AHB2ENR.DAC4EN=1` 后未哑回读即写 `DAC4_MCR`，`PRFTEN=1` 下 `DAC4_MCR`（连接片内 `COMP6_INM`）被未就绪时钟门丢弃 → 补 `let _ = RCC.ahb2enr().read(); dsb(); delay(16);`（[bus_adc.rs](../../software/bsp/src/motor/bus_adc.rs) 同步补齐）；
  2. **ADC 内部稳压建立不足**：[bus_adc.rs](../../software/bsp/src/motor/bus_adc.rs) `ADVREGEN` 仅等 `delay(1_700)`（`PRFTEN=1` 下仅 ~10 µs `< DS12288 t_ADCVREG_STUP = 20 µs`），导致 `ADCAL` 在稳压未稳时跑偏 `+5.25 LSB` → 修正为 `delay(6_800)`（≥40 µs）与 `ADCAL→ADEN` `delay(340)`；
  3. **DAC4 / COMP6 启动建立不足**：[bus_comp.rs](../../software/bsp/src/motor/bus_comp.rs) `DAC4` 唤醒 `delay(2_000 → 6_800)`（≥40 µs vs 12 µs max）、`COMP6` 启动 `delay(500 → 2_000)`（≥11.8 µs vs 5 µs max）；
  4. **MT6701 CS 建立/保持裕量与 `nSLEEP`**：[bus_encoder.rs](../../software/bsp/src/motor/bus_encoder.rs) `delay(20 → 60)`（≥350 ns vs 100 ns min，`crc_err` `17 → 0`），[bus_pwm.rs](../../software/bsp/src/motor/bus_pwm.rs) `pwm.enable` `nSLEEP` 延至 2 ms。

---

## 3. 后续改动必须遵守的硬约束（防回归）

1. **搬运先于执行**：严禁在 `service_ccm::init_ccmram()` 之前调用任何 `.ccmram` 函数或读 `.ccmram` 常量。
2. **DMA 别名约束**：CCM-SRAM 的 `0x1000_0000` 仅 CPU I/D-Code 总线可见；未来若让 DMA1/DMA2 访问 CCM，必须使用 `0x2001_8000` 别名地址。
3. **ISR 体积与栈余量**：当前 `TIM1_UP_TIM16` 为 `1,760 B / 1,800 B`（余量 40 B）、最坏累计栈深 `240 B / 256 B`（余量 16 B）。后续往 ISR 新增非平凡逻辑必须放进独立 `#[inline(never)]` 的 `.ccmram.text` helper，严禁让 LTO 合并互斥栈帧。
4. **不要在 `bsp` 中依赖 4-WS 慢 Flash 估算 `asm::delay()`**：所有裸循环延时必须按 `170 MHz` 标称周期（含 ≥2× 余量）计算，且每次 `RCC_*ENR` 开外设时钟后必须回读一次该 `ENR` 寄存器。
5. **暂不盲上 CORDIC / FMAC**：当前 `sin_cos` 已被 592 cyc ADC 转换窗完全掩盖；仅在未来实测闭环负载逼近预算或引入多阶机械共振陷波滤波时，再按需启用 G474 硬件 CORDIC / FMAC。
