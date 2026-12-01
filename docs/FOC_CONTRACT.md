# FOC 实时与硬件契约（最小真源）

> 面向所有修改固件、算法、BSP 与门禁的 Agent 及开发者。本文件只写**不可违反的硬件事实、时序红线、ISR 禁区与数据所有权**；详细引脚表查 [`hardware-requirements.md`](hardware-requirements.md) §3.1，模块注册表查 [`software-architecture.md`](software-architecture.md) §1.2，数值常量唯一源在 `software/contracts/src/` 与 `software/algorithms/src/motor/config_policy.rs`。

## 1. 硬件事实（STM32G474）

- **主控与内核**：网表标注 STM32G474RBT6，台架实焊 **STM32G474RBT3**（同晶圆 LQFP64，`-40..125 °C`），内核 **Cortex-M4F**（`thumbv7em-none-eabihf`，带单精度硬件 FPU `FPv4-SP-D16`）。
- **无 D-Cache / 无 I-Cache**：Cortex-M4F 没有数据缓存（严禁套用 Cortex-M7 的 D-Cache 维护或 cache line 对齐假设）。取指与常数读取依赖 **Flash ART Accelerator**（预取与 128-bit 宽缓冲）。
- **双 Bank Flash 与 RWW**：128 KB 双 Bank（`DBANK=1`），**两 Bank 地址不连续**：
  - Bank 1：`0x0800_0000`，64 KB — 固件 `.text`/`.rodata` 唯一链接区（`software/firmware/memory.x`）。
  - Bank 2：`0x0804_0000`，64 KB — 标定档案 A/B 双槽，支持 Read-While-Write（擦写 Bank 2 不阻塞 Bank 1 取指）；`0x0801_0000..0x0803_FFFF` 为地址空洞，禁止连续链接。
- **SRAM 与 CCM SRAM 别名限制**：
  - `SRAM1`（80 KB @ `0x2000_0000`）+ `SRAM2`（16 KB @ `0x2001_4000`）= 96 KB，当前 `memory.x` 的 `RAM` 仅链接此 96 KB，零等待。
  - `CCM SRAM`（32 KB）：`0x1000_0000` 仅 CPU 经 I/D-Code 总线零等待访问（**DMA 不可达**）；其别名 **`0x2001_8000`** 才可由 DMA1/DMA2 经 SBUS 访问。当前链接脚本未启用 `.ccmram` 输出段。
- **总线仲裁与外设事实**：
  - 关注 AHB/APB 总线仲裁（CPU、DMA1/2、ADC1/2/3、TIM1），高速环内避免非必要跨总线重复读。
  - 功率级 MP6540HA 无内部死区、无 EN；本板**无 TIM1_BKIN 硬件过压 break**（ADR-18，仅软件 OVP）；不装 NTC（ADR-19）；台架当前**未装磁铁、未接电机**。

## 2. 时序红线与 DWT 测量边界

| 项 | 契约值 | 唯一代码源 |
|---|---|---|
| 系统时钟 | `170 MHz` | `contracts::joint::config_budget::SYS_CLK_HZ` |
| 快环频率 / 周期 | `20 kHz` / `50 µs`（`8500 cycles`） | `CURRENT_LOOP_HZ` / `ISR_PERIOD_US` |
| ISR 周期预算 | `≤ 25 µs`（**`4250 cycles`**） | `ISR_BUDGET_US` |

- **DWT 测量边界（必须显式区分）**：
  - 固件在 `TIM1_UP_TIM16` 中断内通过 `DWT->CYCCNT` 采样：`t0` 位于清除 `TIM1_SR.UIF` 之后，`t1` 位于拉低 `TP_SYNC_LOOP` 之后、`ISR_CYCLES_LAST.store` 之前。
  - 该读数**不包含**：Cortex-M4F 硬件基本异常压栈/出栈（8 字）、中断向量取指、以及函数序言/尾声（被调用者保存寄存器 `push`/`pop`）。
  - **FPU 惰性压栈边界（独立审计沉淀）**：当低优先级任务（如 `calib` @2）使用 FPU 置位 `CONTROL.FPCA=1` 后，20 kHz ISR 首次执行 VFP 指令时会触发硬件惰性压栈（额外 18 字 = 72 B，异常帧总计 104 B），该压栈耗时落在 `t0..t1` 内，必须以实板 `isr_max` 实测为准。
  - 遥测必须同时统计 **`LAST` / `MAX` / `OVERRUNS`**（`elapsed > 4250 cycles` 计数），严禁把单拍 `LAST` 当作最坏上界。
- **性能证据红线**：
  - 只有在同一 Release ELF（附 sha256）与实板台架上由 DWT 实测得到的 `LAST` / `MAX` / `OVERRUNS` 才可标为 **`FACT`**。
  - 任何基于指令条数、手算或静态分析的周期估算只能标为 **`INFERENCE`** 或 **`HYPOTHESIS`**，严禁标为 `FACT`。

## 3. 20 kHz ISR 禁区（`TIM1_UP_TIM16` 及整条可达调用链）

1. **禁止无超时轮询**：ISR 内访问 ADC / SPI / 外设标志禁止无限等待；有界轮询上限必须按剩余周期预算推导，超时必须计数并走确定性降级/故障路径，不得静默继续。
2. **禁止矩阵求逆与在线标定回归**：禁止在 20 kHz ISR 内执行 `GainGate::step` / `commit_group`、2×2 矩阵求逆、最小二乘、χ² 检验或大栈帧统计计算。
3. **禁止动态分配、格式化、软浮点与 panic 路径**：从 `TIM1_UP_TIM16` 出发的完整静态调用链中，以下符号零容忍（由 `cargo xtask audit` 对最终 Release ELF 强制拦截）：
   - 分配器：`__rust_alloc`、`__rg_alloc`
   - 格式化/日志：`core::fmt`、`defmt`
   - 软浮点：`__aeabi_f*`、`__aeabi_d*`、`__aeabi_i2f`、`__aeabi_u2f`、`__aeabi_l2f`、`__aeabi_ul2f`、`__aeabi_f2*`、`__aeabi_d2*`（硬件 FPU 应直接生成 VFP 单精度指令；双精度/软浮点一律视为异常）
   - panic 格式化/展开：`core::panicking`、`rust_begin_unwind`、`panic_probe`
   - 异步/阻塞原语：`.await`、`.lock()`
4. **ISR 栈深度硬红线**：`TIM1_UP_TIM16` 整条静态可达调用链的最坏栈消耗（由 `cargo xtask stack` 基于 `-Z emit-stack-sizes` 解析最终 Release ELF `.stack_sizes` 段计算）**不得超过 `256 B`**（不含硬件异常压栈帧）。

## 4. 数据所有权（单写者契约）

| 数据 / 状态 | 唯一写者 | 读者 | 跨优先级同步原语 |
|---|---|---|---|
| 快环外设与局部态（`Current`：`Pwm` / `Adc` / `Trace` / `Dwt`） | `TIM1_UP_TIM16` (`priority = 8`) | 无（RTIC `Local` 独占） | 无共享；驱动对象不设全局 `static` |
| 相对增益校准状态（`GainGate`）与 `CALIB_STEPS` | 低优先级校准任务（`calib`, `priority = 2`） | `monitor` (`priority = 1`) 只读统计 | 20 kHz ISR 经单写者有界无锁队列 `CALIB_QUEUE`（64 槽，`Release`/`Acquire`，满即丢并计 `dropped`）投递样本 |
| 录波环（`trace::TRACE`） | 帧写入：`TIM1_UP_TIM16` (`priority = 8`) | 导出：`monitor` (`priority = 1`) | ADR-16 诊断通道；`AtomicU32` 槽 + `Release`/`Acquire` 锁存发布，读者不回灌控制 |
| 实时遥测计数（`ISR_CYCLES_LAST` / `MAX` / `OVERRUNS` / `ISR_COUNT` / `ADC_ERRORS` / `OVP_TRIPPED`） | `TIM1_UP_TIM16` (`priority = 8`) | `monitor` (`priority = 1`) | 单写者 `AtomicU32`（`Relaxed` 统计，不回灌控制） |

> 规则准入与防膨胀见 [`AGENTS.md`](../AGENTS.md) §4（三问准入 → 四级分流；本文件仅作第 3 级兜底，每次只加 1 行客观事实）。
