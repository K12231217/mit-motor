# INDEX — SPEC（项目事实与决策）

> 全仓只有三个控制文件：`AGENTS.md` = RULES，本文件 = SPEC，`.scratch/handoff.md` = STATE。
> 其余文档是冷数据或 `docs/archive/` 历史；冷启动只读这三个，按指针单跳。

## 1. 一页事实

| 项 | 值 |
|---|---|
| 主控 | 网表标注 STM32G474RBT6，台架实焊 **STM32G474RBT3**（同晶圆 LQFP64，双 bank 128 KB Flash / 128 KB SRAM，温度等级 `-40..125 °C`）；链接只用 bank 1（64 KB）+ SRAM1/2（96 KB），理由与地址洞见 `software/firmware/memory.x` |
| 板卡 | 2026-11-27 最新网表 `hardware/pcb/Netlist_Schematic14_1_2026-11-27.tel`（已回板贴装 G474RBT3 + 双 MT6701，未装磁铁/电机；旧 PCB14 为 G491RET6）；**D2（BAT54S）已物理拆除**，`VBUS_ADC` 无钳位；网表只有 TP1/TP2/TP3（TP3 未连接），无 TP4、无 J_SYNC |
| 驱动 | MP6540HA（`MP6540HGU-A-Z`），HS/LS 六电平输入，无 EN、无内部死区 |
| 电流采样 | 片内 OPAMP1/2/3 follower 接 SOx；标度唯一源 `contracts::motor::config_hw::SOX_AMPS_PER_LSB` |
| 相序 | 唯一源 HR §3.1（最新网表）；代码按该表写，本表不复写 |
| 时钟 | `config_hw::HSE_HZ` → `config_budget::SYS_CLK_HZ`；PLL 参数与读回在 `bsp::motor::service_clock`（编译期断言钉死） |
| PWM | TIM1 中心对齐 `config_budget::CURRENT_LOOP_HZ`；`config_hw::PWM_ARR`、`PWM_DEADTIME_NS`；`AOE=0`；**无外部 `TIM1_BKIN` 引脚** |
| 安全脚 | 脚位唯一源 HR §3.1；`BKE=0`；片上 `COMP6 (PB11=VBUS) → TIM1_AF1.BKCMP6E` 异步 break 硅片可行，待 Wave 2 BSP + HIL 验证（不做 PCB 改动） |
| 调试 | RTT only；TP_SYNC/DAC 脚位见 HR §5；不启用 USART3 |
| 工具链 | `nightly-2025-11-05-x86_64-pc-windows-gnu` + `thumbv7em-none-eabihf` |
| 构建 | `cargo xtask <cmd>`，唯一实现 `software/xtask/src/main.rs` |
| workspace | 根 workspace = `software/contracts` + `software/foc-fast-core` + `software/algorithms` + `software/motor-safety`；`software/firmware`/`bsp`/`xtask` 独立 |
| 当前状态 | 活跃 Thread 与 HIL 证据唯一在 [`.scratch/handoff.md`](../.scratch/handoff.md) §1/§3；本表不复写 |

> 测试数、镜像大小、门禁结果不写死：跑 `cargo xtask test` / `size` / `arch` / `hygiene`，以命令输出为准。

## 2. 冷数据指针

| 文档 | 内容 |
|---|---|
| [`FOC_CONTRACT.md`](FOC_CONTRACT.md) | 硬件事实（G474/M4F/ART/CCM）、20 kHz 时序与 DWT 边界、ISR 禁区、数据所有权 |
| [`hardware-requirements.md`](hardware-requirements.md) | 引脚 §3.1、采样/安全、测试点 §5、实验 E1–E6、投板检查 |
| [`software-architecture.md`](software-architecture.md) | 文件/模块边界、模块注册表、不变量 I1–I7、门禁落点 |
| [`instrumentation.md`](instrumentation.md) | TP_SYNC/DAC、TIM5/DWT、defmt 过滤、DATA 行与录波容量 |
| [`motor-wk4310h.md`](motor-wk4310h.md) | WK4310H 铭牌、极对、每相/磁链换算 |
| [`kb/adc-2048-code-pileup.md`](kb/adc-2048-code-pileup.md) | 三路 ADC 并行采样 `2048` 堆码实证：单路/三路隔离、移相与降速 2×2 对照；现行 `10.625 MHz + SMP 24.5 cyc` 依据；**冷数据** |
| [`kb/mp6540ha-charge-pump-cm-spike.md`](kb/mp6540ha-charge-pump-cm-spike.md) | MP6540HA `196 kHz` 电荷泵共模尖峰实证：`MOE`/`nSLEEP` 四阶阶梯、TLS 单拍离群阈值、`200 ns` 死区在线晋升；**冷数据** |
| [`kb/isr-20khz-cycle-optimization.md`](kb/isr-20khz-cycle-optimization.md) | 20 kHz ISR 周期优化五阶段复盘（PR #10–#15）：多速率解耦、0-WS CCM-SRAM、Thin-LTO、ADC 窗掩盖 `sin_cos`、`PRFTEN=1` 与 4 处硅片时序排雷及 `xtask` 防回归固化；**冷数据** |
| [`architecture/governance.md`](architecture/governance.md) | 架构降熵治理：六张清单、12 域体检、轮次日志与待确认；**冷数据，不冷启动** |
| [`oss-constraint-map.md`](oss-constraint-map.md) | 已核实的上游分歧与裁决（采样窗、多圈角、CAN 帧、标定持久化、限幅、MIT 律、观测器）；**冷数据，不冷启动** |
| [`architecture/governance-audit-2026-12-01.md`](architecture/governance-audit-2026-12-01.md) | 门禁有效性审计、实时性/反汇编结论分级、Agent 协议与改造验收；**冷数据，不冷启动** |
| [`archive/`](archive/) | 历史 ADR 全文、研究/任务书、旧 HIL 表；**不冷启动** |

## 3. ADR 索引

| # | 决策 | 状态 |
|---|---|---|
| 01 | 构建入口 = `cargo xtask` | 已定 |
| 02 | 运行时 = RTIC + embassy 混合 | 已定方向 |
| 03 | 五 crate 分层，`contracts`/`algorithms` 先落地 | 部分落地 |
| 04 | `memory.x` 手写，禁用 `memory-x` | 已定 |
| 05 | µs 时基用 TIM5（TIM2 归 embassy） | 已定 |
| 06 | 估计器放 `algorithms`，`contracts` 只留事实 | 已定 |
| 07 | 论文 = Retianza 2023 复现 + 可信门控 + 可辨识性边界 | 已定 |
| 08 | SPI1 单一所有者：aux 编码器并入 `current` | 已定 |
| 09 | 迁移矩阵放 `algorithms`；标定档案 bank 2 双槽（64 B v2 + CRC-32 + seq 选新） | 已实现 + HIL（`protocol_calib` / `service_calib`，2026-11-28） |
| 10 | 驱动 move 移交；设备族 enum 静态分发 | 已定 |
| 11 | 门禁 = 命令 + 唯一真源，不生成第二份地图 | 已定 |
| 12 | 信号链移植 Apache-2.0，不自己推公式 | 已定 |
| 13 | 电流环 + 独立监督 + C0 零位闸门 | 已实现 |
| 14 | 顶层按用途分组（`software/`/`hardware/`），组内不用数字前缀 | 已定 |
| 15 | 载波保持 20 kHz；P0/P1 热路径优化（SinCos/PiOutput/1/vbus 缓存） | 已实现（host） |
| 16 | 诊断通道：只读录波环与原子计数不走 Snapshot/队列，见架构 §3.4 | 已定 |
| 17 | seqlock 协议收在私有 `Snapshot<V, N>`，三个视图只保留"谁能重试"的差异 | 已定（轮次 6） |
| 18 | 过压保护：本板无外部 `TIM1_BKIN` 引脚，不做 PCB 改动；片上 `COMP6 (PB11=VBUS) → TIM1_AF1.BKCMP6E` 硬件异步 latch 硅片可行（RC 限制瞬态 ~0.76–2.5 ms，CPU 无关），待 Wave 2 BSP + HIL 验证；软件 OVP 停机保留 | 软件 OVP 已实现 + HIL（27.5 V 跳闸，2026-11-28） |
| 19 | 不装 NTC 通道；网表 `ADC12_IN6` 悬空且脚 11 无匹配通道，固件不得使用 | 已定（2026-11-28） |
| 20 | 死区 `PWM_DEADTIME_NS = 200`（`DTG = 34`，HR-302 区间内，2.7× 开关沿余量；低速死区压降 240→96 mV）；**大电流 3–5 A 开关沿未用示波器复核**，改板或换功率级前必须重测 | 已实现 + HIL（2026-12-07，PR #8） |
| 21 | 外部 CAN 线协议只走 Classic CAN 2.0A（11-bit 标准帧、1 Mbit/s、单帧 ≤8 B，ICD v2：8 B 实时 `CMD`/`FB`/`FB_DIAG` + 4 页 8 B 慢帧，对齐 SIT3051TK 与 `bus_can.rs` 单过滤器） | 已实现（contracts） |

## 4. 待裁决

- **nSLEEP 唤醒**：`Pwm::wake` 最多等 100 ms（10×~10 ms 轮询 nFAULT），`enable` 另等 1 ms；缺 MP6540HA 手册对唤醒时间的确认（多次 HIL 未见 nFAULT 抖动）。
- **VBUS 启动合理性检查**：D2（BAT54S）已物理拆除，`VBUS_ADC` 无钳位二极管；Wave 2 启动必须先做母线电压合理性检查（超量程/贴轨拒绝使能），不得假设外部保护。

已裁决（2026-11-28）：硬件过压 break、死区实测、NTC 三项见 §3 ADR-18/19/20；标定档案 64 B v2 布局、CRC-32、A/B 选新与 bank 2 擦写见 `contracts::motor::protocol_calib` 与 `bsp::motor::service_calib`（ADR-09，轮次 20 HIL 通过）；相序以 HR §3.1 为唯一事实，不列为待裁决。
