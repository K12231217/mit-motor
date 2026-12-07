# STM32G474 20 kHz 硬实时 ISR 周期优化复盘（五阶段实证）

> 归档日期：2026-12-08 · 主控：STM32G474RBT3 @ 170 MHz（50 µs 周期 = 8,500 cycles，25 µs 硬预算 = 4,250 cycles）· 关联 PR：`#10`（`6f1a397`）、`#11`（`e699e1b`）、`#12`（`39519ad`）、`#13`（`0f34e68`）、`#15`（防回归固化）。

## 总览：五阶段实板 DWT 演进

| 阶段 | 关联 PR | `safe-off` `isr_last / isr_max` | `enable-zero` WCET (`isr_max`) | `FastLoop::step` Cold ART | Flash 镜像 / `.ccmram` | `stack` / veneer |
|---|---|---:|---:|---:|---:|---:|
| 重构前基线 | — | — | `4,400`（**超预算 overrun=2**） | `1,691` cyc (9.95 µs) | ~46 KB / 0 B | — |
| 阶段 1：多速率解耦 + SPI 降频 | `#10` | `1,818 / 2,280` | `3,098` (18.22 µs) | `1,691` cyc (9.95 µs) | `46,016 B` / `0 B` | `208 B` / 0 |
| 阶段 2：快环迁入 0-WS CCM-SRAM | `#11` | `1,804 / 2,268` | `3,090` (18.18 µs) | **`831` cyc (4.89 µs, 2.03×)** | `47,560 B` / `3,816 B` | `208 B` / 3 |
| 阶段 3：全 ISR 入 CCM + LTO + `sin_cos` 重叠 + 拆 `ctrl @4` | `#12` | `1,211 / 1,594` | `1,935` (11.38 µs) | `831` cyc (4.89 µs) | `46,192 B` / `6,992 B` | `240 B` / 4 |
| 阶段 4：`PRFTEN=1` + ADC 入 CCM + 4 处时序排雷 | `#13` | **`1,086 / 1,449`** (6.39 / 8.52 µs) | **`1,810`** (10.65 µs) | **`831` cyc (4.89 µs)** | `46,116 B` / `7,300 B` (22.3%) | `240 B` / 3 |
| 阶段 5：防回归自动化固化进 `xtask` | `#15` | 同阶段 4（纯工具链门禁） | 同阶段 4 | 同阶段 4 | 机械锁定 `>= 2,000 B` + LMA 覆盖 | 机械锁定 `<= 256 B` + 向量表 + 时序 |

> **带电机闭环预算估算（INFERENCE）**：实测 `enable-zero` WCET `1,810 cyc` + `FastLoop::step` `831 cyc` ≈ **`2,641 cyc`（15.5 µs）**，相对 `4,250 cyc`（25 µs）硬上限余量约 **38%（9.5 µs）**。

---

## 阶段 1：20 kHz ISR 多速率解耦与 MT6701 降频（PR #10）

### 1. 初始问题
早期重构尝试把 MT6701 编码器 SPI 读帧、`EncoderMonitor` 诊断、速度微分与 MIT 阻抗控制直接塞进 20 kHz `TIM1_UP_TIM16` 中断，引发三类并发失真：
- 将 1 kHz 下行快照 `fill_fast_view` + `FAST_SNAPSHOT.write` 移回 DWT `elapsed` 计时内后，真板 `enable-zero` 实测 `isr_max = 4,400 > 4,250`（**`overruns=2 FAIL`**）；
- 20 kHz 单步位置微分产生 `7.67 rad/s` 量化噪声；
- SPI1 运行在 `10.625 MHz` 时，即便 `MOE=0` 静止态也出现 `29–56 / 20,006`（0.15%–0.28%）CRC 错帧。

### 2. 预期目标
把 20 kHz ISR 的 WCET 压回 4,250 cycles 预算以内且留足余量，并消除编码器 CRC 错帧。选择**外环采样 + 4-word 无锁 seqlock 线性外推**而非继续压缩 20 kHz 内 SPI 轮询的原因：
- 对照参考工程 `YHorizon-JM`（4 kHz 外环）与 `VESC`（独立编码器采样任务），机械角在 50 µs 内变化微乎其微，电流环不需要 20 kHz 阻塞等 SPI；
- MT6701 数据手册稳态 SPI/SSI 建议 `<= 8 MHz`，降至 `5.3125 MHz`（`170 MHz / 32`）可直接消除边沿采样违例。

### 3. 实施过程
- 将 `Encoder`、`EncoderMonitor`、速度滤波与 `mit_impedance` 全部移出 `TIM1_UP_TIM16`，交由低优先级外环任务定期读取并通过 4-word 无锁 `EncSnapshot`（`t_us / theta_e / omega_e / health_flags`）发布；
- 20 kHz ISR 改为 `ENC_SNAPSHOT.read_once()` + `≤5 ms` 线性外推，仅在 `closed_loop && (latched || stale)` 时关桥报 `EncoderLoss`；
- 将 `ENC_SPI_HZ` 降为 `5_312_500 Hz`，SPI1 显式配置 8-bit 数据宽与 `FRXTH=QUARTER`。

### 4. 遇到的问题
独立 ELF 反汇编核验与真板上电连续拦下 4 个严重缺陷：
1. [bus_encoder.rs](../../software/bsp/src/motor/bus_encoder.rs) 使用 `regs.dr().write(|w| w.set_dr(0))` 编译成 32-bit `STR`/`LDR`，触发 STM32G4 SPI Data Packing（RM0440 §40.5.9：每次写塞进 2 字节 → 发出 48 个 SCK 毁掉 24-bit MT6701 帧），且非法写只读 `SPI_SR.OVR`；
2. 外环先读 `now_us()` 再读初值为 `0` 的 `CURRENT_BEAT_US`，若中间被 20 kHz ISR 抢占导致 `now.wrapping_sub(beat) = 4_294_967_291 > 1000`，立刻触发 `TaskStalled → emergency_moe_off()`；
3. 单帧 `Health::Warn`/单次 CRC 错直接锁死关桥；
4. 曾尝试把 20 kHz SPI 与 ADC 3.48 µs 转换窗重叠，虽把 `isr_max` 从 `4,400` 降到 `3,938`，但依然吃掉 92.7% 预算且无法根治 10.625 MHz CRC 错。

### 5. 根因与解决
- **SPI 8-bit 访问**：改用 `*mut u8` 的 `write_volatile`/`read_volatile`，并用 `llvm-objdump` 核实最终 ELF 为 `strb`/`ldrb`（零 32-bit `SPI1_DR` 访问），`OVR` 改按 RM0440 规定的先读 `DR` 再读 `SR` 清除；
- **心跳单调性**：`init()` 在 `enable_update_irq()` 前先向 `CURRENT_BEAT_US` 播种 `boot_beat`，外环严格先 load `beat` 再读 `now_us()`；
- **发布栅栏与故障门槛**：`EncSnapshot::write` 在奇 `seq` 后补 `compiler_fence(Ordering::Release)`，仅对 `Health::Latched` 跳闸并加 20 帧 `Ok` 恢复门。

### 6. 最终效果
- 真板实测（`elf=a2cfa5ebef38f7d3`）：`safe-off` `1,818 / 2,280`，`enable-zero` `isr_last=2,374 / isr_max=3,098 ≤ 4,250`（`overruns=0`），`enc_io ok=501 crc_err=0`（0.00%）；
- `audit` 可达代码量 `10,248 → 8,240 B`（-19.6%），`stack = 208 B ≤ 256 B`；
- **未解决**：① 全部热路径代码仍从 4-WS Flash 取指；② 编码器与 256 点 TLS SVD 共用 `calib @2`，SVD 阻塞仍有击穿 5 ms `stale` 门限的风险。

---

## 阶段 2：`foc-fast-core` + `run_fast_step` 迁入 0-WS CCM-SRAM（PR #11）

### 1. 初始问题
STM32G474 @ 170 MHz（Range 1 Boost）下 Flash 需 **4 个等待周期（`LATENCY=4`）**，而 ART 指令缓存仅 **1 KiB**。`FastLoop::step`（~2.5 KB）每次运行都在 Flash 缓存里反复驱逐，单拍纯 FOC 计算耗时高达 ~10 µs，白白吃掉 40% 的 25 µs ISR 预算，而片上 **32 KiB 0-WS CCM-SRAM（`0x1000_0000`）完全闲置**。

### 2. 预期目标
把 `foc-fast-core` 热函数与 `run_fast_step` 迁入 0-WS CCM-SRAM，砍掉 Flash 取指等待周期；同时确保 `Reset`/`HardFault`/`panic`/`emergency_moe_off` 100% 留守 Flash，且不破坏 `xtask` 静态审计与栈深检查。选择 `#[cfg_attr(target_arch = "arm", link_section = ".ccmram.text")]` + 启动期 LMA→VMA 搬运，因为这是 cortex-m 唯一可精确控制段归属且兼顾 host 测试的方案。

### 3. 实施过程
- [memory.x](../../software/firmware/memory.x) 在 `.got` 之后新增 `.ccmram : ALIGN(4) { _sccmram = .; LONG(0); *(.ccmram .ccmram.*); . = ALIGN(4); _eccmram = .; } > CCMRAM AT> FLASH`；
- 新增 [service_ccm.rs](../../software/bsp/src/motor/service_ccm.rs) 实现 `init_ccmram()`（32-bit 搬运 + `dsb sy` + `isb sy`），在 `main::init()` 中紧跟 `emergency_moe_off()` 执行；
- 为 `foc-fast-core` 热函数与 `run_fast_step` 标注 `.ccmram.text`；
- 扩展 [elf_audit.rs](../../software/xtask/src/elf_audit.rs) 双向解析 `movw r12 + movt r12 + bx r12` 长跳 veneer 并在 `audit`/`stack` 中穿透递归，扩展 [xtask/src/main.rs](../../software/xtask/src/main.rs) 计量 `.ccmram` VMA/LMA 与 Flash 镜像覆盖。

### 4. 遇到的问题
1. 最初在链接脚本用文件通配 `*foc_fast_core*.o(.text .text.*)`，在 HIL feature 链接时触发 Windows `rust-lld` 堆损坏（exit `0xC0000374`）；
2. 若 `.ccmram` 首部不放 4 B 占位，`_sccmram` 与首函数 `run_fast_step` 同地址，`llvm-objdump` 把函数体标成 `_sccmram`，导致 `xtask stack` 查不到 `run_fast_step` 的 `.stack_sizes` 记录，**悄悄漏掉 80 B 栈帧**；
3. Rust 1.93 将 `#[link_section]` 归入 `unsafe_code` lint，与 `foc-fast-core` 的 `#![forbid(unsafe_code)]` 冲突；
4. 初版 `MOE=0` 硅片 A/B 基准脚本把 Flash/CCM 对比函数放进同一 ELF，`llvm-nm` 检查发现 LLVM 把 Flash 包装函数尾调去了 CCM 里的 `FastLoop::step`，险些测出“CCM 对比 CCM”的假数据。

### 5. 根因与解决
- 放弃链接脚本通配，改用源码 `#[link_section = ".ccmram.text"]`；
- 在 `.ccmram` 起点加入 `LONG(0)` 4 B 占位，实测 `stack` 完整计入 `run_fast_step`（80 B）+ `clamp_vq_saturated`（8 B），最坏 `208 B` 不断链；
- `foc-fast-core` 移除 `#![forbid(unsafe_code)]`，仍由 `xtask arch` I2 词法扫描兜底零 `unsafe` 块；
- 改用独立编译的两份 ELF（PR #10 纯 Flash vs PR #11 CCM，机器码严格同大小 `2,328 B + 184 B`）同输入 200 拍受控 `MOE=0` 真板 A/B 实测，并核对输出校验和 `0xc51486e2` 逐位一致。

### 6. 最终效果
- `FastLoop::step` 实板 A/B：Warm ART `1,644 → 812` cyc（**-50.6%, 2.02×**），Cold ART `1,691 → 831` cyc（**-50.9%, 2.03×**），单拍省下 **860 cycles（5.06 µs）**；
- 实板 A/B 顺带读出 **`FLASH_ACR = 0x00040604`**，意外发现 `embassy-stm32` 在 170 MHz 下 **`PRFTEN`（Flash 预取）为 0**；
- **未解决**：① `TIM1_UP_TIM16` 其余 ~5.1 KB 高频代码仍在 4-WS Flash，`enable-zero` 仍需 `3,090` cyc；② 未开 LTO 导致跨 crate 小函数出现 CCM→Flash 10 B veneer 回跳；③ Flash 镜像因跨段抑制内联微增至 `47,560 B`。

---

## 阶段 3：整条 20 kHz ISR 入 CCM + Thin-LTO + ADC 窗掩盖 `sin_cos` + 拆 `ctrl @4`（PR #12）

### 1. 初始问题
阶段 2 后 CCM-SRAM 还有 88.4%（28.2 KB）空余，但 `TIM1_UP_TIM16` 本体（1,480 B）及 7 个热路径 helper 仍在 4-WS Flash；[software/firmware/Cargo.toml](../../software/firmware/Cargo.toml) 未开 LTO 导致大量跨 crate 小函数（`Adc::take_sample` 18 B、`ActiveCalibration::is_valid` 20 B、`Pwm::set_duty` 396 B、`CmdSnapshot::read_once` 110 B）无法内联；`TIM1_TRGO2` 触发 ADC 转换的 592 cycles 硬件窗未充分用来预计算 `sin_cos`；且 `calib @2` 把 TLS SVD 与 1 kHz 编码器耦在一起。

### 2. 预期目标
在不触碰 Tier-1（`software/bsp/**`）和不放宽 `contracts`/`motor-safety` `#![forbid(unsafe_code)]` 的前提下，把整段 `enable-zero` ISR 压低 30% 以上，同时消除 Flash 体积膨胀与 TLS 阻塞编码器的风险。选择 **全 ISR 入 CCM + Thin-LTO (`codegen-units=1`) + `sin_cos` 提前到 `take_sample()` 前 + `ctrl @4` 独立任务**，让 LTO 自动把小 Flash 函数内联进 CCM 调用方。

### 3. 实施过程
- 将 `TIM1_UP_TIM16`（RTIC `#[task]` 入口）及 7 个热路径 helper 全部迁入 `.ccmram.text`（总计 `6,992 B = 21.3%`）；
- `[profile.release]` 增加 `lto = "thin"` + `codegen-units = 1`，保留热路径大 helper 的 `#[inline(never)]` 防止互斥栈帧合并；
- 在 [chain_fast.rs](../../software/foc-fast-core/src/motor/chain_fast.rs) 新增 `FastLoop::step_with_frame(input, SinCos)`（附 host 逐位等价单测），在 `TIM1_UP_TIM16` 里将 `sin_cos(enc_theta_e)` 移至 `take_sample()` 之前；
- 新增 `ctrl @4`（RTIC `SPI4` dispatcher）接管 SPI1 / `EncoderMonitor` / MIT / `ENC_SNAPSHOT` / `CMD_SNAPSHOT`，通过 `MODE_ATOMIC` 与 `CTRL_BEAT_US` 与 `calib @2` 交互，保持 I7（`MotorState` 单写者在 `calib @2`）。

### 4. 遇到的问题
1. 拆分 `ctrl @4` 后，`ctrl` 本身是 1 kHz 周期，与 `Supervisor` 的 `1 ms`（`SUPERVISOR_TASK_STALL_US`）停摆窗同量级，相位沿抖动会触发 `TaskStalled(TaskId::Can)`，甚至可能遮蔽 `TaskId::Current` 停摆；
2. LTO 内联使 `TIM1_UP_TIM16` 栈帧从 `120 B → 144 B`、总栈深升至 `240 B / 256 B`，函数体积升至 `1,768 B / 1,800 B`；
3. 真板实测发现 `take_sample_bounded()` 入口 **`tim1_cnt = 649`（> 592 cycles ADC 转换窗）**——直接推翻了原计划在下一阶段用 `ADC1_2` JEOS 中断替代 `TIM1_UP_TIM16` 的设想。

### 5. 根因与解决
- **心跳抖动与遮蔽防护**：`calib @2` 收到 `TaskStalled(TaskId::Can)` 时，仅在 `now - beat <= 1 ms`（确认 `current @8` 仍存活）时重播种，否则按整机停摆立即执行 `emergency_moe_off()`；冷启动在 spawn 前预先播种 `CTRL_BEAT_US`；
- **独立向量表与反汇编核验**：校验 `.vector_table` 确认 9 个系统异常全在 Flash、IRQ25（`0x0800_00A4`）=`0x1000_011D`，并确认 `sin_cos` FPU 指令（`0x1000_0366`）严格位于 `update_encoder_view` 与 `take_sample_bounded` 之间；
- **否决 `ADC1_2` JEOS**：既然 `tim1_cnt = 649 > 592` 证明 ADC 等待已是 **0 周期自旋**，切 JEOS 省下 0 周期却会让 CCR 相位滞后 `+3.48 µs`、ADC 超时检测从 `50 µs` 退化到 `1 ms`，遂按实测数据果断砍掉。

### 6. 最终效果
- 真板实测：`safe-off` `1,804/2,268 → 1,211/1,594`（**-32.9% / -29.7%**），`enable-zero` `2,370/3,090 → 1,455/1,935`（**-38.6% / -37.4%**）；
- Flash 镜像倒缩至 **`46,192 B`（-1,368 B）**，`audit` 可达符号 `27 → 18`；
- **未解决**：① `FLASH_ACR.PRFTEN` 仍为 0；② 每拍必调的 `take_sample_bounded`（306 B）仍在 4-WS Flash 且走 1 条长跳 veneer；③ `TIM1_UP_TIM16` 栈深 `240/256 B` 与体积 `1,768/1,800 B` 余量偏紧；④ `calib @2` 异常停摆时 `ctrl @4` 会沿用最后一次 `MODE_ATOMIC`（硬安全仍由 `current @8` S1 兜底）。

---

## 阶段 4：`FLASH_ACR.PRFTEN=1` + ADC 采样链入 CCM 与 4 处硅片时序排雷（PR #13）

### 1. 初始问题
阶段 3 之后，`TIM1_UP_TIM16` 每拍只剩 2 处 Flash 跳转（`take_sample_bounded` 306 B 与 `evaluate_raw` 400 B），且 `FLASH_ACR.PRFTEN=0` 让留在 Flash 的 `evaluate_raw`、`calib`、`ctrl`、`monitor` 全部承受无预取的 4-WS 停顿。

### 2. 预期目标
在不触碰 `motor-safety` 的 `#![forbid(unsafe_code)]` 且不增加 CCR 相位滞后的前提下，进一步压低 `isr_max` 与 Flash 后台任务延迟。方案为：① 在 [service_clock.rs](../../software/bsp/src/motor/service_clock.rs) 开启 `FLASH_ACR.PRFTEN=1` 并在 `verify()` 回读；② 将 [bus_adc.rs](../../software/bsp/src/motor/bus_adc.rs) 的 20 kHz 采样路径迁入 `.ccmram.text`。

### 3. 实施过程
- 在 `service_clock.rs` 新增 `enable_flash_prefetch()`（置 `PRFTEN=1` + `dsb` + `isb`）并在 `main::init()` 的 `embassy_stm32::init()` 后、`verify()` 前调用；
- 将 `Adc::take_sample` 与 `Adc::take_sample_bounded` 迁入 `.ccmram.text`，同时修正 `bus_adc.rs` 顶部过时的 `CYCLES64_5` 注释。

### 4. 遇到的问题
1. **静态编译期**：只给 `take_sample_bounded` 加 `.ccmram.text` 时，未标注段的 `take_sample` 停止内联，反倒使 veneer 从 `4 → 5` 且多出一层 Flash 栈帧；
2. **真板冷上电 100% 复现三连异常**（纯软件 11 项门禁全绿，一上真板立刻暴露）：
   - `safe-off` 冷上电 3/3 次报 `comp6 en=true out=true dac4=3300 bif=true`（明明 `vbus=2935 < 3300`！）；
   - `enable-zero` 2/2 次 `adc0` 整体漂移 `+5.25 LSB`（`2038.5 → 2043.75`）且 `zero_cal n=0 fault=2 (BadWindow)` 失败；
   - `enc_io` 出现 `crc_err = 17`（此前为 0）。

### 5. 根因与解决
- **编译期 veneer**：将 `take_sample` 一并放入 `.ccmram.text`，`TIM1_UP_TIM16 → take_sample → take_sample_bounded` 变为直接 CCM 内 `bl`，veneer 从 `4 → 3`；
- **真板三连异常单变量隔离**：临时只关 `PRFTEN=0`（保留 CCM-ADC），三项异常瞬间全部消失（`comp6 bif=false`、`adc0=2038.5`、`zero_cal n=4096 fault=0`、`crc_err=0`），锁定问题出在 `PRFTEN=1` 移除了原先 4-WS 无预取 Flash 对 `cortex_m::asm::delay()` ~2.5× 的意外拖慢与总线延迟，暴露出 4 处潜伏硅片时序缺陷：
  1. **RM0440 §7.2.17 时钟门竞态**：[bus_comp.rs](../../software/bsp/src/motor/bus_comp.rs) 开 `RCC_AHB2ENR.DAC4EN` 后未哑回读即写 `DAC4_MCR`，导致 `DAC4_MCR`（连接片内 `COMP6_INM`）在时钟门未就绪时被丢弃，`COMP6_INM` 悬空误触 `out=true` → 在 `bus_comp.rs` 与 `bus_adc.rs` 补 `let _ = RCC.ahb2enr().read(); dsb();`（`DAC4EN` 后再补 `delay(16)`）；
  2. **ADC 稳压未稳即跑 `ADCAL`**：`bus_adc.rs` `ADVREGEN` 仅等 `delay(1_700)`（`PRFTEN=1` 下仅 ~10 µs `< DS12288 20 µs`）→ 提至 `delay(6_800)`（≥40 µs），`ADCAL→ADEN` 提至 `delay(340)`；
  3. **DAC4 / COMP6 唤醒不足**：`bus_comp.rs` 提至 `delay(6_800)`（≥40 µs vs 12 µs max）与 `delay(2_000)`（≥11.8 µs vs 5 µs max）；
  4. **MT6701 CS 与 `nSLEEP` 裕量**：[bus_encoder.rs](../../software/bsp/src/motor/bus_encoder.rs) `delay(20 → 60)`（≥350 ns vs 100 ns min），[bus_pwm.rs](../../software/bsp/src/motor/bus_pwm.rs) `enable()` 延至 `2 ms`。
- **复测验证**：开启 `PRFTEN=1` 后连续两次冷上电真板实测全部一次 PASS（`comp6 bif=false`、`zero_cal n=4096 fault=0`、`enc_io ok=501 crc_err=0`）。

### 6. 最终效果
- `safe-off`：`1,211/1,594 → 1,086/1,449`（相对 PR #10 累计 **-40.3% / -36.4%**）；
- `enable-zero` WCET：`1,935 → 1,810`（10.65 µs，相对 PR #10 累计 **-41.6%，省 1,288 cycles**）；
- Flash 镜像 `46,116 B`（70.4%），`.ccmram 7,300 B`（22.3%），veneer 降至 `3`，`stack = 240 B ≤ 256 B`；
- **未解决**：上述 CCM 落位、向量表、Flash LMA、`PRFTEN=1`、RCC 回读与延时下限尚未全部机械固化为失败即阻断的 `xtask` 门禁。

---

## 阶段 5：防回归自动化固化进 `xtask`（PR #15）

### 1. 初始问题
经过阶段 1–4 优化后，原有 `xtask` 存在多处静默回归盲区：
- `xtask size` 仅在 `ccm_size > 0` 时校验，若有人误删 `#[link_section]` 让 `.ccmram` 归零，门禁静默通过；
- `xtask audit` 只打印 CCM 调用链而不强制校验热路径符号落入 CCM、安全底线（`Reset`/`HardFault`/`rust_begin_unwind`/`init_ccmram`）留守 Flash、向量表槽位合法、以及 `sin_cos` 位于 `take_sample` 之前；
- `xtask arch` 未校验 Thin-LTO、`PRFTEN=1`、`init_ccmram()` 启动顺序、RM0440 §7.2.17 RCC 回读及 4 处硅片延时下限。

### 2. 预期目标
按仓库“三问棘轮过滤器”（会复发 + 爆炸半径大 + 可机械落位），把阶段 1–4 的全部结构性约束升级为 `cargo xtask verify` 必跑的机械硬门禁，并附带负向单测证明每项篡改都会确定性 FAIL。

### 3. 实施过程
- [software/xtask/src/main.rs](../../software/xtask/src/main.rs)（`size`）：强制 `.ccmram` 存在、`>= 2,000 B`、`<= 32 KiB`、`vma == CCMRAM.ORIGIN`、VMA/LMA/size 4 字节对齐、LMA 位于 Flash bank 1 且被二进制镜像覆盖；
- [software/xtask/src/elf_audit.rs](../../software/xtask/src/elf_audit.rs)（`audit`）：新增 `check_memory_placement`（强制 `TIM1_UP_TIM16`/`run_fast_step`/`take_sample_bounded`/`clamp_vq_saturated` 在 CCM，`Reset`/`HardFault`/`rust_begin_unwind`/`init_ccmram` 在 Flash）、`check_vector_table`（9 个系统异常在 Flash，IRQ25 精确等于 `TIM1_UP_TIM16 | 1` 在 CCM）与 `check_sincos_before_adc`（反汇编确认 `update_encoder_view < FPU < take_sample`），并附负向单测；
- [software/xtask/src/checks.rs](../../software/xtask/src/checks.rs)（`arch` 新增 **`I10`**）：锁定 `[profile.release]` `lto` + `codegen-units = 1`、`service_clock` `PRFTEN` 写+回读、`main::init()` `emergency_moe_off < init_ccmram < {take_sample_init, FastLoop::new, enable_update_irq}`、`bus_comp`/`bus_adc` `RCC.ahb2enr().read()` 回读、以及 4 处 `asm::delay()` 最低周期下限，并附负向单测。

### 4. 遇到的问题
规则落地前逐条核查避免误伤：
- `bus_adc::take_sample` 经 `TIM1_UP_TIM16` 直接调用 `take_sample` 再进 `take_sample_bounded`，故 `check_sincos_before_adc` 必须同时匹配 `take_sample` 与 `take_sample_bounded`；
- `bus_comp::init_ovp` 中除了 `DAC4`/`COMP6` 长延时外还有 `delay(16)` 时钟门短延时，解析延时下限时需过滤短于 32 cyc 的门延时避免错位。

### 5. 根因与解决
- 所有新增门禁先写纯函数评价器与负向单测（模拟删 `PRFTEN`、删 RCC 回读、缩 `delay(1_700)`、调换 `init_ccmram` 顺序、把 `HardFault` 挪进 CCM、把 `TIM1_UP` 退回 Flash、删 `sin_cos`），确认每项篡改均触发 FAIL；
- 随后在真实仓库跑通 `cargo xtask verify` 全部 17 项门禁（含新 `I10`、扩展 `size`、扩展 `audit`、全量 `xtask` 自测）。

### 6. 最终效果
- `cargo xtask verify`（及仓库 stop-gate）现在自动机械锁定 **CCM 区域/对齐/LMA 覆盖、调用图/veneer、栈深 ≤ 256 B、向量表安全边界、`sin_cos` 重叠顺序、Thin-LTO、`PRFTEN=1`、RCC 回读与全部硬件延时下限**；
- **仍未解决（留待真电机阶段）**：① 真实带电机闭环下的 `run_fast_step` + 电流环稳态 DWT 实测（当前 `15.5 µs` 为基于分段实测的合成估算）；② `TIM1_UP_TIM16` 栈余量 16 B / 体积余量 40 B，未来新增 ISR 逻辑需放入独立 CCM helper；③ G474 硬件 CORDIC / FMAC 保留至闭环实测需要时再按需启用。
