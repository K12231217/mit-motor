<div align="center">

# mit-motor

**高确定性单关节 FOC 驱动固件 · STM32G474 · MP6540HA · `no_std` Rust**

面向低边比例电流采样的 20 kHz 电流环控制、零和约束在线相对增益自校准，以及基于零大小类型令牌的故障安全内核。

<br>

`STM32G474 (Cortex-M4F 170 MHz)` · `RTIC v2` · `20 kHz CCM-SRAM ISR` · `Classic CAN 1 Mbit/s` · `18/18 Gates`

<br>

[系统架构](#系统架构与三面分离) · [实板实证](#实板实证与-sim-to-real-对比) · [硬件与验证边界](#硬件平台与验证边界) · [18 项门禁](#18-项自动化门禁体系) · [快速开始](#快速开始)

</div>

---

| 核心指标 | 实测 / 当前状态 | 预算 / 约束 | 证据来源 |
| :--- | :--- | :--- | :--- |
| **20 kHz 电流环 ISR** | 末拍 `1,153 cyc` (`6.78 µs`) · 最坏 **`1,622 cyc` (`9.54 µs`)** · `0` overrun | `4,250 cyc` (`25 µs`) / 周期 `50 µs` | [`.scratch/hil/bench-receipt.json`](.scratch/hil/bench-receipt.json) |
| **CCM-SRAM 热路径与栈深** | `.ccmram` **`7,952 B`** (`24.3%`) · ISR 最坏栈深 **`240 B`** | `32 KiB` CCM · 栈深 `≤ 256 B` | `cargo xtask size` / `stack` |
| **Flash 双 Bank 占用** | Bank 1 **`58,640 B`** (`89.5%`，余 `6,896 B`) · Bank 2 预留 A/B 标定库 | Bank 1 `64 KiB`（支持 RWW 写盘不卡顿） | [`software/firmware/memory.x`](software/firmware/memory.x) |
| **冷启动自愈与自动验收** | 40 次冷启动 `Arm C-8` **`10/10`** · **`18/18`** 门禁 · **`400`** 项测试全绿 | 零堆分配 · 零 `static mut` · 零间接调用 | `cargo xtask verify` / PR #38 |

---

## 系统架构与三面分离

低边比例采样（`MP6540HA SOx`）在三相间存在器件级灵敏度离散与温漂，会在 dq 轴耦合出 $2\omega_e$ 转矩脉动；但若在低信噪比、占空比受限（2-of-3 重构）或故障瞬态下盲目在线标定，反而会污染电流基准或遮蔽真实故障。

`mit-motor` 在固件架构层面将**控制面（`G_ctl`）**、**标定面（`G_cal`）**与**安全面（`S-Plane`）**物理隔离：

- **控制面 `G_ctl`（`foc-fast-core` · 20 kHz）**：驻留 0 等待周期 `CCM-SRAM`，执行三相对称零和 Clarke（抑制电荷泵共模尖峰）、后向欧拉 dq PI、电压圆 d 轴优先限幅与 Plan-A 饱和抗饱和，以及基于当前占空比窗口的 3-of-3 / 2-of-3 电流重构。
- **标定面 `G_cal`（`algorithms` · 低优先级异步）**：仅吸纳三路同时落在有效低边窗内的原始采样，通过总最小二乘（TLS）与持续激励（PE）/ 一致性 / 留出验证门限生成候选标定，禁止使用重构帧或贴轨帧。
- **安全面 `S-Plane`（`motor-safety` · 独立纯库）**：直接监视未标定的原始 ADC 码（过流、贴轨、KCL 三相和异常与超窗），锁存故障并独占零大小私有构造令牌 `PwmGateToken` 与 `PromotionPermit`——未经安全核签发，编译期即阻断占空比下发与标定发布；双缓冲 `CalibrationBank` 经 `Release/Acquire` + CRC-32 原子发布至快环。

```mermaid
flowchart LR
    subgraph HW["硬件边界 · bsp (唯一 unsafe 白名单)"]
        ADC["ADC1/2/3 同步注入<br/>10.625 MHz 异步 · AHB2RSTR 自愈"]
        COMP["COMP6 + DAC4<br/>硬件 OVP → TIM1_BKIN"]
        PWM["TIM1 20 kHz 中心对齐<br/>200 ns 硬件死区 · 6 电平"]
        SPI["SPI1 · MT6701<br/>14-bit + CRC-6"]
        CANBUS["FDCAN1 · SIT3051TK<br/>Classic CAN 1 Mbit/s"]
    end

    subgraph FAST["20 kHz 硬实时域 · CCM-SRAM (priority @8)"]
        ISR["TIM1_UP_TIM16<br/>9.54 µs worst · 240 B stack"]
        SPLANE["S-Plane · motor-safety<br/>原始态联锁 · PwmGateToken · CalibrationBank"]
        CORE["G_ctl · foc-fast-core<br/>3 相 Clarke · dq PI · Plan-A AW · SVPWM"]
    end

    subgraph ASYNC["异步任务域 · RTIC v2"]
        CAN["can @5<br/>ICD v2 收发与心跳"]
        CTRL["ctrl @4 · 2 kHz<br/>MT6701 监测 · MIT 阻抗律"]
        CALIB["calib @2<br/>G_cal TLS 闸门 · MotorState FSM"]
        MON["monitor @1<br/>Bank-2 RWW A/B 落盘 · SRAM2 黑匣子"]
    end

    ADC --> ISR
    COMP -.硬件直断.-> PWM
    ISR --> SPLANE
    SPLANE -- "PwmGateToken" --> CORE
    CORE --> PWM
    ISR -- "seqlock / 有界队列" --> CALIB
    ISR -- "RawTraceFrame" --> MON
    CALIB -- "PromotionPermit + CRC-32" --> SPLANE
    CALIB --> MON
    SPI --> CTRL
    CTRL -- "dq 目标" --> ISR
    CANBUS <--> CAN
    CAN <--> CALIB
```

### RTIC v2 任务拓扑与所有权边界

| 任务 | 优先级 | 触发 / 周期 | 核心职责与实时约束 |
| :--- | :---: | :--- | :--- |
| `current` | **`@8`** | `TIM1_UP_TIM16` · 20 kHz (`50 µs`) | 整条热路径驻留 `.ccmram`；零 `defmt`、零 `.await`、零锁、零间接调用；受 `I4` / `audit` / `stack` 静态强制 |
| `can` | `@5` | 软件异步任务 | Classic CAN 1 Mbit/s（ICD v2）命令解码、1 kHz 反馈与 50 Hz 慢帧打包 |
| `ctrl` | `@4` | 2 kHz (`500 µs`) | 独占 `SPI1` 读取 MT6701 24-bit 帧、CRC-6 / 跳变 / 盲推监护、SI 单位 MIT 阻抗控制律 |
| `calib` | `@2` | 10 ms / 事件驱动 | `MotorState` 唯一状态迁移写者（`I7` 强制）、通信看门狗、TLS 增益闸门与标定晋升申请 |
| `monitor` | `@1` | 后台低优先级 | Bank 2 双槽 RWW 标定档案写盘与回读确认（写前断桥）、SRAM2 复位不丢失黑匣子遥测播报 |

### 依赖有向无环图（由 `I1` / `I2` 机械锁定）

```text
contracts (零依赖 · 器件事实 / 预算 / 线协议 / 标定与安全纯类型)
 ├── foc-fast-core  ──► 20 kHz 纯计算内核（零 HAL / 零标定依赖）
 ├── motor-safety   ──► S-Plane 私有令牌、锁存状态机与双缓冲标定库（#![forbid(unsafe_code)]）
 ├── bsp            ──► STM32G474 外设与寄存器边界（唯一 unsafe 白名单）
 └── algorithms     ──► 依赖 contracts + foc-fast-core（FSM / TLS 闸门 / 编码器 / 监督）
       └── firmware ──► RTIC v2 装配根（5 个异步/实时任务 + 无锁 IPC + 黑匣子）
```

---

## 实板实证与 Sim-to-Real 对比

### 1. 实板 20 kHz 回执与 40 次冷启动 ADC `P(2048)` 自愈实测

最新安全关断态实板回执（[`.scratch/hil/bench-receipt.json`](.scratch/hil/bench-receipt.json)，`elf_sha256: 03d05c94e24f01fb`，`MOE=0`，`24.00 V / 0.300 A`）记录连续 20,010 拍中断零超限、零 ADC 错误、零丢步：

- **ISR 执行耗时**：末拍 `1,153 cyc`（`6.78 µs`），20,010 拍最坏 `1,622 cyc`（`9.54 µs`，占 `25 µs` 预算 `38.2%`），`isr_overruns = 0`、`adc_errors = 0`、`calib_steps = 20,000`（`calib_dropped = 0`）。
- **启动零偏 `P(2048)` 堆码根因修复与 40 次冷启动对照（PR #38）**：通过「三路 ADC 先全量校准再使能（消除校准期 `VREF+` 并发拉载）+ 有界 `RCC.AHB2RSTR` 复位自愈（至多 8 次）+ 32 样本严格健康门（`p2048 == 0,0,0` 且 `spread ≤ 6`，启动匹配容差 `BOOT_OFFSET_MATCH_LSB = 4.0`）」，在 40 次真实断电冷启动对照中实现 `10/10` 严格通过：

| 对照臂 | ADC 时钟与启动策略 | 严格通过 | `p2048` 非零次数 | `p2048` 峰值 / 总和 | 最大 `spread` (LSB) | 故障锁存 |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| Arm A | 10.625 MHz 异步（无重试） | 8 / 10 | 2 / 10 | 16 / 96 | 9 | 2 |
| Arm B | 42.5 MHz 同步（`SMP=92.5c`） | 1 / 10 | 9 / 10 | 3 / 23 | 9 | 9 |
| Arm C-3 | 10.625 MHz 异步 + 至多 3 次 `AHB2RSTR` 自愈 | 9 / 10 | 1 / 10 | 16 / 48 | 9 | 1 |
| **Arm C-8** | **10.625 MHz 异步 + 至多 8 次 `AHB2RSTR` 自愈** | **10 / 10** | **0 / 10** | **0 / 0** | **4** | **0** |

> `Arm C-8` 中有 7/10 次冷启动初始出现 `init_p2048 = 16,16,16`，均在 1–3 次有界复位内自愈至 `0,0,0`；耗尽重试则默认故障安全拒绝使能桥臂。

---

### 2. C2208 真机 `1.5 Ts` Sim-to-Real 闭环一致性

在 `TIM1_UP` 入口清除陈旧 `JEOS` 标志并结合三相对称零和 Clarke 与 Plan-A 抗饱和后，使用 `Dongxingwei C2208` 堵转单次实拍数据集（11 组实采 CSV + `verify_sim2real.py`）与同构 Simulink 模型直接对齐（详见 [`simulation/matlab_current_loop/sim2real_metrics.json`](simulation/matlab_current_loop/sim2real_metrics.json)）：

![C2208 Small-Signal Step: Real vs Simulink 1.5 Ts and Delay Sensitivity](simulation/matlab_current_loop/fig5_sim2real_small_step_delay.png)

| 实验项（C2208 堵转 · 24 V · `0 → 0.10 A`） | 真机实测 | Simulink `1.5 Ts` 模型 | 工程结论 |
| :--- | :---: | :---: | :--- |
| **S0 基线** (`1000 rad/s` / 159 Hz) | `t_r = 2.499 ms` · `OS = 0.00%` | `t_r = 2.070 ms` · `OS = 0.00%` | 零超调保守基线，死区压降导致实测略缓 |
| **S1b + LPF** (`2670 rad/s` + 1.5 kHz LPF) | `t_r = 0.513 ms` · `OS = 2.03%` | `t_r = 0.422 ms` · `OS = 0.06%` | 反馈 LPF 压低电流 RMS 但吃掉 `11.8°` 相位裕度 |
| **S2 高带宽** (`6710 rad/s` / 1068 Hz) | **`t_r = 0.128 ms`** · **`OS = 4.28%`** | **`t_r = 0.122 ms`** · **`OS = 3.41%`** | 上升时间偏差仅 `6 µs`，超调严格 `< 5%` |
| **延时敏感性拟合** (`1.0 / 1.5 / 2.0 / 2.5 Ts`) | 实测波形基准 | **`1.5 Ts` 最佳（`RMSE = 2.04 mA`）** | 显著优于 `1.0 Ts` (`2.80 mA`)、`2.0 Ts` (`3.35 mA`) 与 `2.5 Ts` (`6.73 mA`) |

---

### 3. WK4310H 20 kHz 离散电流环带宽与稳定裕度分析

针对目标电机 **WK4310H**（`R = 5.16 Ω`, `L = 2.38 mH`, `p = 14`, `V_bus = 24 V`, `D_max = 0.80 ⇒ V_max = 8.314 V`），在 MATLAB R2020b / Simulink 中完成了 13 组方案的精确离散传递函数与非线性时域扫描（MATLAB 与纯 Python 交叉核验：`-3 dB` 带宽最大偏差 `0.0000%`、相位裕度偏差 `0.0015°`，完整报告见 [`simulation/matlab_current_loop/REPORT.md`](simulation/matlab_current_loop/REPORT.md)）：

![WK4310H 20 kHz Discrete Bandwidth, Phase Margin and Bode Analysis](simulation/matlab_current_loop/fig1_bode_bw_pm_sweep.png)

- **零结构改动推荐甜点 `S2_600`（`600 Hz`, `K_p = 8.97 Ω`, `K_i = 19,453 Ω/s`）**：相对现役 `S0`（`159 Hz`），闭环 `-3 dB` 带宽从 `171 Hz` 提升至 **`943 Hz`（5.5×）**，额定 `0.9 A` 阶跃上升时间从 `2.057 ms` 压至 **`0.626 ms`（3.3×）**，保持 `0%` 超调与 **`74.3°` 相位裕度**。
- **反例警示**：若将 `1.0 Ts` 设计参数直接套入 `1.5 Ts` 硬件（`S3b_15Ts`），相位裕度会骤降至 `44.8°`、小信号超调飙升至 `29.23%`；同时揭示了 `D_max = 0.80` 在 `504 rpm` 额定转速下使反电动势占据 `V_max` 线性电压圆的 `97.3%`（静态余量仅 `0.221 V`），量化给出下一阶段低边窗优化与弱磁的物理边界。

<details>
<summary><b>展开更多实测与仿真对比图（C2208 大信号 Plan-A 抗饱和 · WK4310H 全方案非线性阶跃）</b></summary>

<br>

**C2208 大信号电压圆饱和与 Plan-A 抗饱和实拍对比（`14 V`, `V_max = 4.850 V`）**
![C2208 Large-Signal Step: Speed Inversion and Plan-A Anti-Windup](simulation/matlab_current_loop/fig6_sim2real_large_step_aw.png)

**WK4310H 全方案（S0–S5）Simulink 非线性阶跃响应与电压圆限幅对比**
![Simulink Closed-Loop Nonlinear Step Response for WK4310H](simulation/matlab_current_loop/fig2_step_comparison.png)

</details>

---

## 硬件平台与验证边界

### 硬件与电气事实（唯一真源在代码）

> 遵循 `H9` 引脚唯一真源门禁，本文件不复制 MCU 引脚编号；所有引脚映射与外设配置以 [`software/bsp/src/`](software/bsp/src) 为准，所有器件事实与编译期自检断言以 [`software/contracts/src/motor/config_hw.rs`](software/contracts/src/motor/config_hw.rs) 为准。

| 子系统 | 选型与电气规格 | 关键约束 / 备注 |
| :--- | :--- | :--- |
| **主控 MCU** | `STM32G474RBT6`（台架实焊 `RBT3`，同晶圆 LQFP64） | 170 MHz Cortex-M4F · 双 Bank 128 KiB Flash (`0x0800_0000` / `0x0804_0000`) · 128 KiB SRAM（含 32 KiB CCM） |
| **三相功率级** | `MP6540HA`（`MP6540HGU-A-Z`） | 6 路独立 HS/LS 电平输入（无 EN、无内部死区）；TIM1 硬件死区 `200 ns`；六路无效即高阻自由停车 |
| **电流采样链** | 低边比例 `SOx`（`1/9200`）+ `4.99 kΩ ∥ 4.99 kΩ` + `TL431 2.5 V` | `0.2712 V/A` · `2.25 mA/LSB` · 极性 `-1.0`；ADC1/2/3 三独立通道同步注入，`D_max = 0.80` |
| **母线保护** | `100 kΩ / 8.06 kΩ` 分压 + 片内 `COMP6 + DAC4 → TIM1_BKIN` | `8.18 mV/LSB`；软件 UVLO `7.0 V` / OVP `27.0 V`，硬件比较器直断 PWM 无需 CPU 介入 |
| **编码器与总线** | `MT6701`（SPI1 `5.3125 MHz`）· `SIT3051TK`（FDCAN1） | 24-bit 帧（14-bit 角度 + 4-bit 磁场 + CRC-6）；Classic CAN `1 Mbit/s` 标准帧（ICD v2，节点 1..127） |
| **目标 / 台架电机** | 目标：`WK4310H`（14 对极, `5.16 Ω`, `2.38 mH`, `0.23 N·m/A`） | 当前电流环实板标定与 Sim-to-Real 使用高阻 `C2208`（`10.1 Ω`, `1.5 mH`）作为无磁编替代台架 |

### 验证边界清单（诚实区分已验证与待补测）

| 状态 | 项目 | 依据 / 阻塞项 |
| :---: | :--- | :--- |
| **已验证** | 20 kHz 实时环确定性、CCM-SRAM 驻留、最坏栈深 `240 B`、零堆/零间接调用 | `cargo xtask verify`（18/18）+ `.scratch/hil/bench-receipt.json` |
| **已验证** | STM32G474 冷启动 ADC `P(2048)` 堆码根因修复与有界 `AHB2RSTR` 自愈 | 40 次实板冷启动对照（`Arm C-8` 10/10 严格通过，PR #38） |
| **已验证** | `1.5 Ts` 真实环路延时、3 相零和 Clarke 共模抑制与 Plan-A 饱和抗饱和 | C2208 11 组单次实拍 + `verify_sim2real.py` + MATLAB 交叉核验 |
| **已验证** | TLS 在线相对增益自校准、S-Plane 故障隔离、Bank 2 A/B 掉电回退与 MIT 阻抗律 | `sim-replay` 闭环 SIL / 物理锚点 / 属性测试 + 400 项自动化测试 |
| **待补测** | 旋转恒转矩工况下 `2ω_e` 脉动在线 TLS 自校准实板对比 | 待 **WK4310H + MT6701** 到货装机（当前 C2208 无编码器磁钢） |
| **待补测** | MP6540HA 低边建立时间 `LOW_SIDE_T_SET_NS` / `SAMPLE_WINDOW_MIN_NS`（`E3`）与大电流边沿（`E6`） | 在 [`governance/provenance.json`](governance/provenance.json) 显式标记为 `OPEN_BLOCKER`，待示波器实测闭环 |
| **待补测** | WK4310H 全量动态 MIT 阻抗关节加载与高速反电动势边界测试 | 待目标电机与机械关节装配完成后按台架规程实测 |

---

## 18 项自动化门禁体系

`cargo xtask verify` 是本地开发、AI 代理与 GitHub Actions CI 共用的唯一无硬件验收入口（当前 **18/18 ALL PASS**）：

| 门禁类别 | 命令 | 机械化验证内容 |
| :--- | :--- | :--- |
| **构建与静态质量** | `fmt-check` · `check` · `clippy` · `rel` · `doc` | 4 个独立 Cargo workspace 全量 `--locked` 检查、`clippy -D warnings`、CI 认知复杂度 `≤ 20`、`rustdoc -D warnings` |
| **内存与映像边界** | `size` | 校验 Bank 1 映像不超 `64 KiB`、`.ccmram` 起始地址/字对齐/体积下限及 `objcopy` LMA 完整覆盖 |
| **架构不变量** | `arch`（`I1`–`I4`, `I7`–`I10`） | crate 依赖白名单、`unsafe` 零越界、ELF 零堆分配、ISR 纯净度、`MotorState` 单写者、零 `#[allow]` / `static mut` / `dyn`、硅片时序与 LTO 护栏 |
| **目标码与栈深审计** | `audit` × 4 · `stack` × 4 | 对最终 Release ELF 与 3 个核心 crate 反汇编审计禁用符号/间接调用/体积配额，并用 `-Z emit-stack-sizes` 证明最坏调用链栈深达标 |
| **文档与真源卫生** | `hygiene`（`H2`, `H5`–`H9`） | `TODO(owner, trigger)` 归属、注释结构、48 模块注册表覆盖、相对链接与无本地盘符、19 项物理常数溯源（`H8`）、零引脚复制（`H9`） |
| **硬件变更绑定** | `tier`（`H3`） | 动态追踪固件依赖树，Tier B 改动必须绑定通过的结构化 `bench-receipt.json` |
| **主机与治理测试** | `test`（**400 项**） | 根 workspace **303 项**（`algorithms` 91 · `foc-fast-core` 77 · `sim-replay` 66 · `contracts` 49 · `motor-safety` 18 + 2 `compile_fail` 令牌证明）+ `xtask` **97 项**（85 单元 + 12 编排 E2E） |

---

## 仓库目录

```text
mit-motor/
├── software/
│   ├── contracts/        接口事实、电气硬约束（config_hw）、系统预算与 Classic CAN ICD v2
│   ├── foc-fast-core/    20 kHz 快环纯计算内核（Clarke/Park/PI/SVPWM/MIT 阻抗/窗口投影）
│   ├── motor-safety/     S-Plane 安全监督内核（私有令牌、故障锁存、双缓冲标定库）
│   ├── algorithms/       控制策略、MT6701 监测、TLS 增益闸门、MotorState FSM 与 CAN 监督
│   ├── bsp/              STM32G474 外设与寄存器边界（时钟/PWM/ADC/COMP/SPI/FDCAN/CCM/Bank2）
│   ├── firmware/         RTIC v2 固件装配、无锁 IPC、SRAM2 黑匣子与链接脚本 memory.x
│   ├── sim-replay/       闭环 SIL、物理能量守恒锚点、数字孪生回放与属性测试
│   └── xtask/            唯一构建、18 项门禁、ELF/栈审计与受控实板台架入口
├── simulation/
│   └── matlab_current_loop/  WK4310H Simulink 模型、带宽扫描报告与 C2208 Sim-to-Real 数据集
├── governance/           Tier-1/2 路径锁（policy.json）、符号配额（quotas.json）与常数溯源
├── hardware/pcb/         Schematic14_1 网表、BOM 与 CubeMX 参考工程
├── mechanical/           关节机械装配 CAD 与采购清单
├── tools/                CAN 联调、黑匣子导出与论文绘图脚本
└── docs/                 模块注册表（software-architecture.md）、YAGNI 规则与历史归档
```

核心入口文档：[AGENTS.md](AGENTS.md) · [docs/software-architecture.md](docs/software-architecture.md) · [docs/yagni-rule.md](docs/yagni-rule.md) · [governance/policy.json](governance/policy.json) · [governance/quotas.json](governance/quotas.json) · [docs/archive/README.md](docs/archive/README.md)

---

## 快速开始

工具链由 [`rust-toolchain.toml`](rust-toolchain.toml) 固定（`nightly-2025-11-05` + `thumbv7em-none-eabihf` + `llvm-tools`；非 Windows 主机可在单次命令中覆盖 `RUSTUP_TOOLCHAIN`，其中 `stack` 门禁依赖 nightly 的 `-Z emit-stack-sizes`）。

```bash
# 1. 运行全量 18 项软件门禁（无硬件依赖）
cargo xtask verify

# 2. 单独运行 400 项主机与治理测试 / 查看 Release Flash 与 CCM-SRAM 占用
cargo xtask test
cargo xtask size

# 3. 查看完整子命令帮助（含 audit / stack / arch / hygiene / tier）
cargo xtask help
```

<details>
<summary><b>实板台架与硬件调试命令（需连接 probe-rs 探针与稳压电源）</b></summary>

```bash
# 受控安全关断态台架采样并生成结构化 .scratch/hil/bench-receipt.json
cargo xtask bench

# 编译、烧录并抓取 1 s RTT 摘要日志（落盘 .scratch/hil/run.log）
cargo xtask hil
cargo xtask hil --enable-zero   # 零矢量使能态抓取（无电机、电源限流）

# 仅附着查看当前运行 RTT / 解除复位捕获
cargo xtask rtt
cargo xtask recover
```

</details>

---

<div align="center">
<sub>License: MIT OR Apache-2.0 · Source code is the single source of truth.</sub>
</div>
