# FOC 物理事实与不变量契约（只留编译器推导不出的 Why）

> 单一真值源（SSOT）：凡能由编译器、依赖图、差分测试或 `cargo xtask` 强制执行的规格，一律以代码为真源，本文不复写阈值或规则。
> 引脚唯一源：[`hardware-requirements.md`](hardware-requirements.md) §3.1 · 模块注册表：[`software-architecture.md`](software-architecture.md) §1.2 · 数值常量：`software/contracts/src/`。

## 1. 硬件与硅片物理现实（STM32G474）

- **内核无 Cache**：台架实焊 **STM32G474RBT3**（网表同晶圆 G474RBT6，Cortex-M4F `FPv4-SP-D16`），**无 D-Cache / 无 I-Cache**（严禁套用 Cortex-M7 缓存维护假设）；取指依赖 **Flash ART Accelerator**。
- **双 Bank Flash 非连续 RWW**：`DBANK=1` 下 Bank 1（`0x0800_0000`, 64 KB）放固件代码，Bank 2（`0x0804_0000`, 64 KB）放 A/B 标定槽，擦写 Bank 2 不阻塞 Bank 1 取指；`0x0801_0000..0x0803_FFFF` 为地址空洞，禁止跨 64 KB 连续链接（`software/firmware/memory.x`）。
- **CCM SRAM 别名限制**：`0x1000_0000`（32 KB）仅 CPU I/D-Code 零等待，**DMA 不可达**；DMA1/DMA2 只能经 SBUS 访问其别名 **`0x2001_8000`**。当前 `memory.x` 仅链接 SRAM1+SRAM2（96 KB @ `0x2000_0000`）。
- **板级物理边界**：关注 AHB/APB 总线仲裁（CPU/DMA/ADC1-3/TIM1）；MP6540HA 无内部死区与 EN；本板**无外部 `TIM1_BKIN` 引脚**（ADR-18），但片上 `COMP6 (PB11=VBUS) → TIM1_AF1.BKCMP6E` 硬件异步 latch 硅片可行（RC 限制瞬态 ~0.76–2.5 ms，CPU 无关），待 Wave 2 BSP + HIL 验证，不做 PCB 改动；无 NTC（ADR-19）；当前台架**未装磁铁、未接电机**。
- **钳位与测试点**：D2（BAT54S）已物理拆除，`VBUS_ADC` 无钳位二极管，Wave 2 启动必须先做母线合理性检查；网表只有 TP1/TP2/TP3（TP3 未连接），无 TP4、无 J_SYNC，VREF+ 在 U1.28 直接测量。
- **采样前端**：`SOx` 前端 RC ≈ 260 ns（(2495 + 100) Ω × 100 pF）；`VBUS_ADC` RC ≈ 0.756 ms；ADC 采样时间寄存器 0b101 在 G4 上实际为 92.5 cycles（`stm32-metapac` 误名为 `CYCLES64_5`）；R11 = 470 Ω 位于 VDDA–VREF+，不在 `SOx` 分压内；`SOx` 极性为 **`SOX_CURRENT_SIGN = -1.0`**（MP6540HA 手册 Fig.2 `ILOAD` 流出电机为正 + 2026-12-08 WK4310 定子闭环实锤：流入电机正电流对应 `code < offset`）。

## 2. DWT 测量边界与硬件压栈因果

- **测量窗口**：`t0` 在清 `TIM1_SR.UIF` 之后，`t1` 在拉低 `TP_SYNC_LOOP` 之后、`ISR_CYCLES_LAST.store` 之前；**不含** Cortex-M4F 硬件基本异常压栈/出栈（8 字）、向量取指与函数序言/尾声。
- **FPU 惰性压栈边界**：当低优先级任务（如 `calib` @2）使用 FPU 置位 `CONTROL.FPCA=1` 后，20 kHz ISR 首次执行 VFP 指令会触发 18 字（72 B）硬件惰性压栈（异常帧总计 104 B），该耗时落在 `t0..t1` 内，必须以实板 `isr_max` 实测为准。
- **证据口径**：仅附最终 Release ELF sha256 与实板 `cargo xtask hil-bench`（`LAST`/`MAX`/`OVERRUNS`）的周期数为 **`FACT`**；指令计数或静态推导一律标 **`INFERENCE`** / **`HYPOTHESIS`**。

## 3. 可执行不变量落点（SSOT 指针）

| 维度 | 强制执行机制 | 唯一代码真源 |
|---|---|---|
| 拓扑能力隔离 | 20 kHz 纯计算独立 crate，物理断绝 HAL / `GainGate` / `defmt` / `alloc` | `software/foc-fast-core/Cargo.toml` + `cargo xtask arch` (I1) |
| 数学等价证明 | 宿主机 `f64` 无损真值 Oracle + 大规模随机/边界/过调制/NaN 差分性质测试 | `software/foc-fast-core/src/motor/chain_fast/tests.rs` (`cargo xtask test`) |
| 机器码与栈深 | 最终 Release ELF 调用链禁区扫描 + `.stack_sizes` 最坏累计栈门禁 | `software/xtask/src/elf_audit.rs` (`cargo xtask audit` / `stack`) |
| 实板周期反馈 | 安全工况自动烧录 + 1 s RTT DWT 采集输出 JSON 与超预算判据 | `software/xtask/src/hil_bench.rs` (`cargo xtask hil-bench`) |
| 时序与电气常量 | 编译期自洽断言与唯一常量定义 | `contracts::joint::config_budget` / `contracts::motor::config_hw` |

## 4. 单写者数据所有权

| 状态 | 唯一写者 | 读者 | 跨优先级原语 |
|---|---|---|---|
| 快环外设与局部态（`Current`） | `TIM1_UP_TIM16` (`priority = 8`) | 无（RTIC `Local`） | 无共享；驱动不设全局 `static` |
| 相对增益校准（`GainGate`、`CALIB_STEPS`） | `calib` (`priority = 2`) | `monitor` (`priority = 1`) | 20 kHz ISR 经 64 槽无锁 `CALIB_QUEUE`（`Release`/`Acquire`，满即丢并计 `dropped`）投递 |
| 录波环（`trace::TRACE`） | `TIM1_UP_TIM16` (`priority = 8`) | `monitor` (`priority = 1`) | ADR-16 诊断通道；`AtomicU32` 槽 + `Release`/`Acquire` 锁存发布 |
| DWT / 故障遥测（`ISR_CYCLES_*` / `OVERRUNS` / `ADC_ERRORS` / `OVP_TRIPPED`） | `TIM1_UP_TIM16` (`priority = 8`) | `monitor` (`priority = 1`) | 单写者 `AtomicU32`（不回灌控制） |

> 规则准入与防膨胀见 [`AGENTS.md`](../AGENTS.md) §3（三问准入 → 四级分流；本文件仅作第 3 级兜底，每次只加 1 行客观事实）。
