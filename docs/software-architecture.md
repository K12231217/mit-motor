# 固件文件架构（v0.3，2026-11-28）

> 本文是文件级唯一版本（crate 划分、任务表、数据流），取代旧 `architecture.md` 的 §4–§6；
> 硬件事实见 [`hardware-requirements.md`](hardware-requirements.md) §3.1/§5（旧 PCB14 事实在
> [archive/hardware-facts.md](archive/hardware-facts.md)）。
> **状态标记**：标 `[计划]`/`[未建]` 的条目没有代码；落地状态以 `.scratch/handoff.md` 与 §1.2 注册表的
> `state` 列（由 `cargo xtask hygiene` 校验）为准。

## 1. 七条不变量（机械化的写命令；未落地的显式标 `未落地`）

| # | 不变量 | 检查 |
|---|---|---|
| I1 | 固件装配依赖 BSP 与纯计算层；算法可依赖 `foc-fast-core`，纯计算层不得依赖 BSP | `cargo xtask arch` 依赖白名单与传递黑名单见 §9 |
| I2 | `unsafe` 只出现在 `software/bsp/src/**` 与 `software/app/src/{fault,sections}.rs` | `cargo xtask arch`：扫 `contracts`/`algorithms`；其余 crate 根写 `#![forbid(unsafe_code)]` |
| I3 | 无堆：链接产物无 `__rust_alloc` | `cargo xtask arch`：`llvm-nm` 扫 release ELF |
| I4 | 20 kHz 路径只由硬件事件驱动，**不含 `await`/`defmt`/锁/解包** | `cargo xtask arch`：扫 `firmware/src/bin/main.rs` 的 TIM1 更新 ISR 体 |
| I5 | 跨优先级数据只用无锁快照/有界队列，满即丢并计数 | `FastSnapshot`、`EncSnapshot` 见 §3.1，`CMD_QUEUE` 与 `CALIB_QUEUE` 满即丢并计数。当前 D/Q 与截止时间分字段原子发布，尚无整帧一致性保证 |
| I6 | 每个 ISR 有周期上界，实测值进遥测 | **未落地**：DWT 打点与 `isr_cycles` 已有，无自动预算检查 |
| I7 | 状态迁移只有一处：`MotorState` 只在 `protocol_fsm.rs`、`service_fsm*` 与 crate 根 | `cargo xtask arch`：命名扫描，命中未登记文件即失败 |

### 1.1 模块标识：名字由四轴推导，不允许同义词

**一个模块 = 一个目录 + 一个公共头 + 一个 owner + 一份契约。** 模块名不是文件名的别名，
而是下面四轴的唯一拼接；四轴之外不允许加词（`handler`、`manager`、`util`、`core` 都不是角色）。

| 轴 | 闭集 | 回答 |
|---|---|---|
| layer | `app` / `dev` / `bsp` / `lib` | 它住在哪一层？ |
| domain | `joint` / `motor` / `rc` / `imu` | 它是什么领域对象？ |
| role | `task` / `service` / `protocol` / `bus` / `config` / `chain` | 它扮演什么角色？ |
| owner | 一个任务/ISR 或 `lib` | 谁拥有它的状态？唯一写者 |

规范 ID：`<layer>.<domain>.<role>[_<qualifier>]`，全小写 `snake_case`；`qualifier` 是领域名词
（如 `gate`、`icd`、`encoder`），不是角色或同义词。目录必须落在
`<crate>/src/<domain>/<role>[_<qualifier>].rs` 或同名目录；`src/lib.rs`、`src/**/mod.rs` 与
`src/bin/*` 是公共头/入口例外。模块名只认 ID，路径是它的机械投影。

- **唯一 owner**：有可变状态的模块只能有一个写者；其他模块通过 `Snapshot` / 有界队列读，
  或只拿不可变引用。出现第二个写者就拆模块或改 role，不许“两边都写一点”。
  例外仅限跨任务握手布尔/序号槽（`ipc` 的 `MIN_SESSION`、`REARM_REQ`、`RAW_HEALTH_OK`），
  其写者与并发契约必须登记在 §1.2 的 contract 列。
- **一份契约**：公共头/注册表的 `contract` 列写该模块对外承诺的不变量（单写者、输出边界、
  单位、失败语义）。契约不写实现细节。
- **推导顺序**：先答 layer → domain → role → owner，再拼 ID；ID 已存在就是同一个模块，
  不允许再起第二个名字。新模块的目录名必须用 ID 的 `<role>_<qualifier>` 形式；存量按注册表迁移。

#### 新增代码一眼落点速查表

Rust 路径相对 `software/`。先按职责选行，再查 §1.2 的 owner 与 contract。单元格中的任务是运行时写者，路径锁决定谁能改源码。

| 新增职责 | 唯一首选落点 | 写者或维护者 | 路径锁与验收 |
|---|---|---|---|
| 协议、跨层值类型 | `contracts/src/<domain>/protocol_*`，帧布局归 `protocol_icd`，换算归 `protocol_wire` | Adjudicator 定契约，值无状态 | Tier-2，`arch`、`test` |
| 硬件事实、系统预算 | `contracts/src/motor/config_hw.rs`、`contracts/src/joint/config_budget.rs` 各管一类 | Adjudicator | Tier-2，物理不变量变更交 Owner |
| 电机铭牌、策略阈值 | `algorithms/src/motor/config_motor.rs`、`config_policy.rs` 分管 | 模块沙盒，编译期只读 | 业务，`tier` |
| 快环算子 | `foc-fast-core/src/motor/chain_*` | `current` 持有环状态 | 业务，`audit`、`stack` |
| 算法状态机 | `algorithms/src/joint/service_fsm`；编码器与增益估计分属 `motor/service_encoder`、`service_gate` | FSM 与增益归 `calib`，编码器归 `ctrl` | 业务，`arch`、`test` |
| 安全锁存与授权 | `motor-safety/src/motor/service_safety.rs` | `current` 判原始故障，`calib` 持许可发布 | 业务，`audit`、`stack` |
| 外设与寄存器 | `bsp/src/<domain>/bus_*` | §4 的外设 owner | Tier-1 冻结，交 Owner |
| RTIC 任务与资源装配 | `firmware/src/bin/main.rs` | `init` 分配，§6 各任务单写 | 业务，`arch`、`tier` |
| 跨任务槽、队列与握手 | `firmware/src/bin/ipc/mod.rs` | 逐槽单写者；握手槽见 §1.2 | 业务，`arch`、`audit` |
| 应用层冷路径逻辑 | `firmware/src/bin/{calibration,diagnostics,hil}/mod.rs` | owner 见 §1.2 | 业务，`arch` |
| Rust 主机仿真 | `sim-replay/src/` | 仿真实例持有状态 | 注册表外，`test` |
| Oracle 测试 | 模块内 `tests.rs`，跨库回放归 `sim-replay/tests/tests.rs` | Adjudicator | Tier-2，`test`；`physics_anchors.rs` 为 Tier-1 |
| MATLAB 开关模型 | 仓库根 `simulation/scripts/build_switch_drive.m`，工况归 `run_switch_cases.m` | 模型维护者 | 注册表外，黄金 CSV 用主机回放复核 |
| 门禁与检查器自测 | `xtask/src/` 对应检查器 | Owner 裁决门禁变更 | Tier-2，`test`、`verify`，注册表外 |

`contracts`、`foc-fast-core`、`algorithms`、`motor-safety`、`bsp`、`firmware` 受 H4/H6 检查。沿用现有模块时复用其路径覆盖，新模块在 §1.2 登记一次，运行 `cargo xtask hygiene`。`sim-replay` 不入表，仍受 Oracle 文件锁约束。
业务实现限获准的生产沙盒，运行 `cargo xtask sandbox-check`。集成跑 `cargo xtask verify`，Tier B 指纹变化须复核 H3 台架回执。路径锁以 [policy.json](../governance/policy.json) 为准。

`simulation/params/wk4310h.json` 保留历史 500 ns 死区工况。硬件对齐以 `config_hw::PWM_DEADTIME_NS` 和 ADR-20 为准，主机测试仅在内存修正该字段再核对其余参数。

### 1.2 模块注册表（机器校验）

`software/xtask` 是 host 工具，不在注册表内：四轴 layer 闭集没有 `tool`，它不是发货固件的一部分。
它由 `cargo xtask fmt-check` / `clippy` 自身覆盖（同一份工具不给自己留门禁外的地盘）。

H6 检查这张表：每个源码文件恰好被一个 path 覆盖、ID 唯一且四轴合法、owner/contract 非空、
`state` 只有 `impl`/`scaffold` 且与该文件是否含 `todo!()` 一致（标 `impl` 却有 `todo!()`，
或标 `scaffold` 却没有，都 FAIL）。表是模块名、所有者与落地状态的唯一真源；`cargo xtask hygiene` 失败即阻断。

<!-- module-registry:start -->

| module id | path | owner | state | contract |
|---|---|---|---|---|
| `lib.joint.protocol_icd` | `software/contracts/src/joint/protocol_icd.rs` | `lib` | impl | 线协议布局与解码；只读、无策略 |
| `lib.joint.protocol_wire` | `software/contracts/src/joint/protocol_wire.rs` | `lib` | impl | 线协议与内部类型换算的唯一入口；无策略 |
| `lib.joint.protocol_events` | `software/contracts/src/joint/protocol_events.rs` | `lib` | impl | 队列事件与命令；单写者 |
| `lib.joint.protocol_faults` | `software/contracts/src/joint/protocol_faults.rs` | `lib` | impl | 状态字位域；纯函数 |
| `lib.joint.protocol_snapshot` | `software/contracts/src/joint/protocol_snapshot.rs` | `lib` | impl | seqlock；每槽单写者；`GainSnapshot` 当前未接线 |
| `lib.joint.protocol_fsm` | `software/contracts/src/joint/protocol_fsm.rs` | `lib` | impl | 状态机类型；不含迁移规则 |
| `lib.motor.protocol_trust` | `software/contracts/src/motor/protocol_trust.rs` | `lib` | impl | Trust 枚举；Unknown=0 |
| `lib.motor.protocol_types` | `software/contracts/src/motor/protocol_types.rs` | `lib` | impl | 物理量与定点类型；无策略 |
| `lib.motor.config_hw` | `software/contracts/src/motor/config_hw.rs` | `lib` | impl | 器件事实与电气硬约束；编译期断言 |
| `lib.motor.protocol_calib` | `software/contracts/src/motor/protocol_calib.rs` | `lib` | impl | 标定档案 64 B v2 布局、CRC-32、A/B 选择；纯函数 |
| `lib.motor.protocol_safety` | `software/contracts/src/motor/protocol_safety.rs` | `lib` | impl | 标定快照/安全状态/跳闸原因/录波帧；纯值类型、无策略 |
| `lib.joint.config_budget` | `software/contracts/src/joint/config_budget.rs` | `lib` | impl | 系统预算；只读 |
| `lib.joint.service_contracts` | `software/contracts/src/lib.rs` | `lib` | impl | crate 根与 re-export；无状态 |
| `bsp.motor.service_clock` | `software/bsp/src/motor/service_clock.rs` | `init` | impl | HSE 16M/PLL 170M 配置与读回；不匹配进 fault |
| `bsp.motor.bus_pwm` | `software/bsp/src/motor/bus_pwm.rs` | `current @8` | impl | TIM1 死区见 `config_hw::PWM_DEADTIME_NS` / ADR-20；`wake` 初始化唤醒，`coast` 保持驱动唤醒，`sleep` 关桥并休眠，`enable_outputs` 无忙等，见 §6 |
| `bsp.motor.bus_comp` | `software/bsp/src/motor/bus_comp.rs` | `init` | impl | COMP6(PB11)+DAC4_CH2→TIM1_AF1.BKCMP6E+BKE=1+SYSCFG_CFGR2 与 BIF 清除门 |
| `bsp.motor.bus_adc` | `software/bsp/src/motor/bus_adc.rs` | `current @8` | impl | ADC1/2/3 单 rank 注入组 + ADC2 规则组 VBUS 慢扫；超时返 Err |
| `bsp.motor.bus_encoder` | `software/bsp/src/motor/bus_encoder.rs` | `ctrl @4` | impl | SPI1 总线唯一所有者；2 kHz 软件片选读 3 字节，只搬字节，不判帧 |
| `bsp.motor.bus_can` | `software/bsp/src/motor/bus_can.rs` | `can @5` | impl | 默认构型由软件任务轮询原始帧；FDCAN1→SIT3051TK：Classic CAN 1 Mbit/s、11-bit 标准帧、最大 8 B；精确 ID 过滤 |
| `bsp.motor.service_dwt` | `software/bsp/src/motor/service_dwt.rs` | `current @8` | impl | DWT CYCCNT；先开 DCB.TRCENA，再使能计数器 |
| `bsp.motor.service_timebase` | `software/bsp/src/motor/service_timebase.rs` | `init` | impl | TIM5 1 MHz，defmt 时间戳；32 位回绕 |
| `bsp.motor.service_trace` | `software/bsp/src/motor/service_trace.rs` | `current @8` | impl | PB6/PB7 TP_SYNC、DAC1 残差/冻结；无锁无日志 |
| `bsp.motor.service_calib` | `software/bsp/src/motor/service_calib.rs` | `monitor @1` | impl | 启动期只读 UID 与 A/B 槽，运行期单写 bank 2；单 bank 拒绝槽访问，同值跳过，写后回读 |
| `bsp.motor.service_ccm` | `software/bsp/src/motor/service_ccm.rs` | `init` | impl | `.ccmram` LMA→VMA 搬运；启动期一次性、字对齐、dsb+isb |
| `bsp.joint.service_board` | `software/bsp/src/lib.rs` | `init` | scaffold | Board 单实例；构造后 move 移交 |
| `lib.motor.service_gate` | `software/algorithms/src/motor/service_gate` | `calib @2` | impl | GainGate 唯一写者；组窗不写主窗 |
| `lib.motor.service_encoder` | `software/algorithms/src/motor/service_encoder` | `ctrl @4` | impl | MT6701 帧判据纯函数；2 kHz 驱动，不持有 SPI1 总线 |
| `lib.joint.service_fsm` | `software/algorithms/src/joint/service_fsm` | `calib @2` | impl | 迁移矩阵唯一实现；`FsmRuntime` 单写者包装 |
| `lib.motor.config_motor` | `software/algorithms/src/motor/config_motor.rs` | `lib` | impl | WK4310H 铭牌参数；每相/磁链换算 |
| `lib.motor.config_policy` | `software/algorithms/src/motor/config_policy.rs` | `lib` | impl | 策略阈值唯一来源；不复制 contracts |
| `lib.motor.chain_foc` | `software/foc-fast-core/src/motor/chain_foc` | `current @8` | impl | Clarke/Park 纯函数；幅值不变 |
| `lib.motor.chain_svpwm` | `software/foc-fast-core/src/motor/chain_svpwm` | `current @8` | impl | 输出边界 ClampedModulation；D_MAX 夹紧 |
| `lib.motor.chain_sense` | `software/foc-fast-core/src/motor/chain_sense` | `current @8` | impl | 码到安培；不做零和修正 |
| `lib.motor.chain_pid` | `software/foc-fast-core/src/motor/chain_pid` | `current @8` | impl | PI 状态唯一写者；抗饱和 |
| `lib.motor.chain_current` | `software/foc-fast-core/src/motor/chain_current` | `current @8` | impl | dq 电流环；电压圆唯一限幅 |
| `lib.motor.chain_fast` | `software/foc-fast-core/src/motor/chain_fast` | `current @8` | impl | 20 kHz 快环纯状态转移入口（零 HAL/标定依赖） |
| `lib.motor.chain_sampling` | `software/foc-fast-core/src/motor/chain_sampling.rs` | `current @8` | impl | 控制面 `G_ctl` 窗口分类与 3-of-3/2-of-3 投影；与标定面 `G_cal` 物理分离 |
| `lib.motor.chain_mit` | `software/foc-fast-core/src/motor/chain_mit.rs` | `ctrl @4` | impl | SI 单位 MIT 阻抗控制律；零 pu、显式力矩限幅 |
| `lib.joint.service_supervisor` | `software/algorithms/src/joint/service_supervisor` | `calib @2` | impl | 心跳与超时锁存，显式 clear；无状态 CAN 解码与反馈打包由任务调用 |
| `lib.motor.service_math` | `software/foc-fast-core/src/motor/service_math.rs` | `lib` | impl | 无 libm 数值；纯函数 |
| `lib.motor.service_safety` | `software/motor-safety/src/motor/service_safety.rs` | `safety @8` | impl | S-Plane 私有令牌/锁存/双缓冲标定库；只依赖 contracts |
| `lib.joint.service_user` | `software/algorithms/src/lib.rs` | `lib` | impl | crate 根与 re-export；无状态 |
| `app.motor.task_bringup` | `software/firmware/src/bin/main.rs` | `bringup` | impl | RTIC 装配与任务入口；默认关断，HIL 边界见 §6 |
| `app.motor.service_trace` | `software/firmware/src/bin/trace/mod.rs` | `current @8` | impl | `RawTraceFrame` 黑匣子；`current` 写槽，冻结与封存分工见 §3.4 |
| `app.joint.protocol_ipc` | `software/firmware/src/bin/ipc/mod.rs` | `current @8 与 calib @2` | impl | 句柄式访问跨任务 seqlock 快照、有界队列与原子槽；`MIN_SESSION` 由 `calib @2` 与 `can @5` 双写，`REARM_REQ`/`RAW_HEALTH_OK` 由 `current @8` 与 `calib @2` 双写，其余槽单写者；队列满即丢并计数 |
| `app.motor.service_calibration` | `software/firmware/src/bin/calibration/mod.rs` | `monitor @1` | impl | 启动 A/B 槽选择与装载（`init` 调用一次）、bank 2 受控写盘；写前断桥，回读确认；sleep 零偏与故障码只经本模块窄接口 |
| `app.joint.service_diagnostics` | `software/firmware/src/bin/diagnostics/mod.rs` | `monitor @1` | impl | 每个计数器单写者（`current`/`calib`/`ctrl`/`can` 各自记录），`monitor` 只读汇总与黑匣子播报；不回灌控制 |
| `app.motor.service_hil` | `software/firmware/src/bin/hil/mod.rs` | `current @8` | impl | 默认构型为空模块；`hil-open-loop` 下 `current` 记极值/尖峰、`calib` 记增益与 TLS 状态、`monitor` 报告 |
<!-- module-registry:end -->

## 2. 工作区与文件树

**目录与 crate 同名，不再使用数字前缀**。Rust 标识符不能以数字开头，数字前缀本来就是历史包袱；
现行 crate 根见下方 workspace 清单。
`software/system/` 与 `software/app/` 是目标位，落地后按同一规则命名。

```toml
# Cargo.toml（仓库根）
[workspace]
resolver = "2"
members = [
    "software/contracts", "software/foc-fast-core", "software/algorithms", "software/motor-safety", "software/sim-replay",
]                                                                                        # system/app 落地后再加入
exclude = ["software/firmware", "software/xtask", "software/bsp"]         # 独立 thumb / host 工具 workspace
```

```
software/contracts/            # 零依赖、零 unsafe、host+target 双用（包名 contracts，layer lib）
  src/lib.rs            #   只做 re-export；公共头
  src/joint/mod.rs      #   joint 模块树
  src/joint/protocol_icd.rs      #   Classic CAN 8 B ICD v2：CmdFrame/FbFrame/FbDiagFrame/4 页 SlowFrame
  src/joint/protocol_wire.rs     #   CmdFrame→Cmd→CmdView、定点缩放
  src/joint/protocol_events.rs   #   Event / Cmd + 队列容量
  src/joint/protocol_faults.rs   #   FaultCode + 32 bit 状态字
  src/joint/protocol_snapshot.rs #   Fast/Cmd/Gain seqlock
  src/joint/protocol_fsm.rs      #   MotorState / Event / 迁移输入
  src/joint/config_budget.rs     #   系统预算（环频率、帧率、队列容量、看门狗）
  src/motor/mod.rs               #   motor 模块树
  src/motor/protocol_trust.rs    #   Trust
  src/motor/protocol_types.rs    #   Duty / DqTarget / RawSample3 / PhaseCurrent / Mode
  src/motor/config_hw.rs         #   器件事实与电气硬约束（D_MAX、采样窗口、MT6701 位宽、Classic CAN 位定时）
  src/motor/protocol_calib.rs    #   标定档案 64 B v2 布局、CRC-32、A/B 选择
  src/motor/protocol_safety.rs   #   ActiveCalibration / SafetyState / TripReason / RawTraceFrame

software/bsp/                  # 唯一 unsafe 层（包名 bsp）[clock/pwm/adc/can/dwt/timebase/trace 已实现]
  src/lib.rs            #   Board 类型与所有权表；init 仍是 todo!()
  src/motor/mod.rs      #   motor 模块树
  src/motor/service_clock.rs   #   RCC 读回校验（embassy 配，bsp 验）
  src/motor/bus_pwm.rs         #   TIM1：6 路 + BDTR 死区 + emergency_moe_off
  src/motor/bus_comp.rs        #   COMP6(PB11)+DAC4_CH2→TIM1_AF1.BKCMP6E+BKE+SYSCFG_CFGR2
  src/motor/bus_adc.rs         #   OPAMP1/2/3 + ADC1/2/3 单 rank 注入组 + ADC2 规则组 VBUS 慢扫
  src/motor/bus_encoder.rs     #   SPI1 软件片选 + MT6701 3 字节读（5.3125 MHz，2 kHz）；帧判据在 algorithms
  src/motor/service_dwt.rs     #   CYCCNT 计时与剖面（先 DCB.TRCENA）
  src/motor/service_timebase.rs#   TIM5 @1 MHz；defmt 时间戳
  src/motor/service_trace.rs  #   PB6/PB7 TP_SYNC + DAC1_OUT1/2 遥测
  src/motor/service_calib.rs  #   UID、bank 2 双槽读取与擦写校验（见 §6）
  src/motor/service_ccm.rs    #   .ccmram LMA→VMA 搬运（启动期一次性；dsb+isb）
  src/motor/bus_dma.rs         #   [计划] 3 通道搬运与完成序
  src/motor/bus_can.rs         #   FDCAN1→SIT3051TK：PA11/PA12 AF9、Classic CAN 1 Mbit/s、8 B
  src/joint/bus_uart.rs        #   [计划] 调试串口：最简阻塞写，fault dump 专用
  src/joint/bus_usb.rs         #   [计划] USB FS（板载 USB 已砍，见 INDEX §1）
  src/joint/service_gpio.rs    #   [计划] PWM/CS/STROBE/LED 的静态配置
  src/joint/service_fault.rs   #   [计划] HardFault/panic 的裸入口（第二处 unsafe）

software/system/               # 服务层（包名 system）[未建]，forbid(unsafe)
  src/lib.rs
  src/log.rs            #   try_log：无锁环，满则丢；flush 只在最低优先级
  src/time.rs           #   TIM5 @1 MHz + 64 位溢出扩展（TIM2 归 embassy 时基）
  src/queue.rs          #   事件/指令/日志队列封装（容量来自 contracts）
  src/trace.rs          #   [计划] Snapshot → RawTraceFrame 打包（含 flags 位；当前实现见 firmware/src/bin/trace/mod.rs）
  src/watchdog.rs       #   通信中断 > 20 ms 停机

> T-014 先把 TIM5/DWT/trace 放在 `bsp.motor.*` 与 `firmware/src/bin/trace`；`system` 建后迁移，不复制两份。
> 当前 TIM5 是 32 位直读（71.58 min 回绕），`system/time.rs` 的 64 位扩展尚未实现。

software/foc-fast-core/        # 20 kHz 快环纯计算内核（包名 foc-fast-core），只依赖 contracts，物理断绝 HAL/标定
  src/lib.rs            #   #![no_std] #![forbid(unsafe_code)]；公共头
  src/motor/mod.rs      #   motor 模块树
  src/motor/chain_foc.rs       #   Clarke/Park/逆 Park [已实现]
  src/motor/chain_foc/tests.rs #   变换与正余弦精度测试 [已实现]
  src/motor/chain_svpwm.rs       #   几何扇区 SVPWM [已实现]
  src/motor/chain_svpwm/tests.rs #   矢量还原/扇区表/输出边界 [已实现]
  src/motor/chain_sense.rs       #   原始码到安培 [已实现]
  src/motor/chain_sense/tests.rs #   零位/标度/通道顺序 [已实现]
  src/motor/chain_pid.rs         #   电流环 PI [已实现]
  src/motor/chain_pid/tests.rs   #   比例/积分/抗饱和 [已实现]
  src/motor/chain_current.rs     #   dq 电流环 [已实现]
  src/motor/chain_current/tests.rs # 一阶 RL/电压圆/接管预置 [已实现]
  src/motor/chain_fast.rs        #   20 kHz 快环纯状态转移入口 [已实现]
  src/motor/chain_fast/tests.rs  #   100k 组 f64 Oracle 差分性质测试 [已实现]
  src/motor/chain_sampling.rs    #   控制面 G_ctl 窗口分类与 3-of-3/2-of-3 投影 [已实现]
  src/motor/chain_mit.rs         #   SI 单位 MIT 阻抗控制律 [已实现]
  src/motor/service_math.rs      #   共享无 libm 原语 [已实现]

software/algorithms/                 # 纯算法（包名 algorithms），no_std + forbid(unsafe)，x86 可测
  src/lib.rs            #   #![no_std] #![forbid(unsafe_code)]；公共头
  src/joint/mod.rs      #   joint 模块树
  src/joint/service_fsm.rs       #   状态 × 事件迁移矩阵 [已实现]
  src/joint/service_fsm/tests.rs #   迁移矩阵全表穷举测试 [已实现]
  src/joint/service_supervisor.rs       #   心跳 + 命令超时 [已实现]
  src/joint/service_supervisor/tests.rs #   窗口边界/停摆/锁存 [已实现]
  src/motor/mod.rs      #   motor 模块树
  src/motor/config_motor.rs      #   WK4310H 铭牌参数与每相/磁链换算 [已实现]
  src/motor/config_policy.rs     #   策略参数 [已实现]
  src/motor/service_gate.rs      #   四维结构门 + χ² [已实现]
  src/motor/service_gate/accum.rs#   正规方程累加器/组窗/半窗 [已实现]
  src/motor/service_gate/math.rs #   闸门专用常量 [已实现]
  src/motor/service_gate/tls.rs  #   i64 中心化散度 + 3×3 TLS 标定面与五层可信闸门 [已实现]
  src/motor/service_gate/tests.rs#   门控回归测试 [已实现]
  src/motor/service_encoder.rs       #   MT6701 帧解析 + 监控器 [已实现]
  src/motor/service_encoder/frame.rs #   24 bit 帧/CRC-6/状态位 [已实现]
  src/motor/service_encoder/monitor.rs # 接受判据/丢失拍放宽 [已实现]
  src/motor/service_encoder/tests.rs #   编码器回归测试 [已实现]
  # 相对增益估计与可信性判据在 service_gate（ADR-12）；安全内核独立在 motor-safety

software/motor-safety/         # S-Plane 安全内核（包名 motor-safety），只依赖 contracts
  src/lib.rs            #   #![no_std] #![forbid(unsafe_code)]；公共头
  src/motor/mod.rs      #   motor 模块树
  src/motor/service_safety.rs  #   PromotionPermit/PwmGateToken、CalibrationBank、SafetySupervisor

software/app/                  # 装配（包名 app，bin）[未建]
  src/main.rs           #   #[app(device = ..., peripherals = false)]
  src/joint/service_init.rs    #   上电顺序：时钟校验→自检→外设→任务
  src/joint/task_io.rs         #   prio 1：executor.run()
  src/joint/service_fault.rs   #   #[panic_handler] + HardFault
  src/joint/config_sections.rs #   #[link_section] 保留段与 magic
  src/motor/task_current.rs    #   prio 8：20 kHz 电流环
  src/motor/task_calib.rs      #   prio 2：软件 dispatcher
  src/motor/task_can.rs        #   prio 5：CAN
  src/motor/task_telemetry.rs  #   prio 5：遥测

software/firmware/               # 现有固件（独立 workspace，单 bin main；app 层未建前的宿位）
  src/bin/main.rs       #   RTIC Composition Root：init 装配 + 五任务入口 + 20 kHz 热核
  src/bin/ipc/mod.rs    #   跨任务队列、seqlock 快照、原子槽与握手（私有槽 + 访问器）
  src/bin/calibration/mod.rs # bank 2 启动装载与受控持久化（`monitor @1`）
  src/bin/diagnostics/mod.rs # 遥测计数与黑匣子播报（`monitor @1`）
  src/bin/hil/mod.rs    #   `hil-*` 开环统计与报告；默认构型为空的模块
  src/bin/trace/mod.rs  #   RawTraceFrame 黑匣子，布局见 §7
```

> RTIC 任务外壳放在 `software/firmware/src/bin/main.rs`，纯算法不依赖执行器。

## 3. `contracts`：三个模块的分工

### 3.1 `snapshot.rs` —— 快环↔慢环的唯一通道

contracts 内的视图复用私有 `Snapshot<V, N>`，固件另有编码器快照。每个槽只有一个写者。

| 方向 | 写者 | 读者 | 读者代价 |
|---|---|---|---|
| `FastSnapshot` | `current @8` | `can @5`、`monitor @1` | `read_retry`，重试预算见 `config_budget` |
| `EncSnapshot` | `ctrl @4` | `current @8`、`can @5`、`calib @2` | `read_once`，快环沿用上一拍并检查新鲜度 |

协议（`V` 按 `[AtomicU32; N]` 存储，**全程安全代码**，因此 `contracts` 能保持 `forbid(unsafe_code)`）：

```rust
pub struct Snapshot<V, const N: usize> { seq: AtomicU32, w: [AtomicU32; N], _view: PhantomData<V> }

// 写：odd 表示"正在写"。Release 保证 payload 写入不会被排到末尾的 seq 之后
seq.store(odd,  Ordering::Release);            // 1
for (dst, word) in w.iter().zip(v.to_words().iter()) { dst.store(*word, Ordering::Relaxed); }
seq.store(even, Ordering::Release);            // 2

// 读：有界重试，绝不等待。Acquire 保证 payload 读取不会被提到开头的 seq 之前
for _ in 0..SNAPSHOT_RETRY_MAX {
    let s0 = seq.load(Ordering::Acquire);
    if s0 & 1 != 0 { continue; }
    let mut buf = [0u32; N];
    for (dst, src) in buf.iter_mut().zip(w.iter()) { *dst = src.load(Ordering::Relaxed); }
    if seq.load(Ordering::Acquire) == s0 { return Some(V::from_words(&buf)); }
}
None
```

三条论证（写进代码注释，别让人以为是随手写的）：

1. **为什么不用 `UnsafeCell` + `ptr::write`**：那样 `contracts` 就得开 `unsafe`，I2 破功。用 `[AtomicU32; 16]` +
   `f32::to_bits/from_bits` 存取，编译后就是普通的 `LDR`/`STR`，零额外代价，且全程安全代码。
   M4 单核、无 D-cache、快照不与 DMA 共享 ⇒ 只需 `Acquire/Release` 约束编译器与总线顺序，无需额外 DMB。
2. **上行方向的失败是常态**：prio 8 读者抢占 prio 2–5 写者时，写者被冻结，seq 一直是奇数 —— 4 次重试必然失败，
   这是设计内行为（用上一拍设定值，50 µs 的滞后对设定值无害）。
3. **最坏代价可算**：4 ×（读 seq + 16 word 拷贝 + 读 seq）≈ 80 cycles ≈ 0.47 µs @170 MHz，写进 I6 的预算表。

下行快照的字段（**恰好 64 B，无填充**，编译期断言）：

| 字段 | 类型 | 用途 |
|---|---|---|
| `t_us` | u64 | 采样时刻 |
| `i_abc` / `i_dq` | [f32;3] / [f32;2] | 反馈 |
| `duty` | [f32;3] | 实际占空比（含夹紧）|
| `theta_e` / `vbus` | f32 | 电角度 / 母线 |
| `isr_cycles` | u32 | DWT 实测（I6）|
| `state` | u32 | 状态字（faults.rs 定义）|
| `window_margin` / `dropped` | u16 | 窗口余量 / 丢弃计数 |
| `seq_hint` | u32 | 帧序号低 32 位，LA 与帧对时用 |

上行快照（24 B）：`{ t_us: u64, dq: [f32;2], mode, seq, flags, rsvd0, ttl_ms, bench_phase, bench_amps_10ma }`（`CmdView`，无填充）。

三个快照各自定长、各自一个具体类型（`FastSnapshot` = 16 word / `CmdSnapshot` = 6 word /
`GainSnapshot` = 8 word），发布与读取协议收在私有的 `Snapshot<V, N>` 里（ADR-17）。
`const N` 会把 `write/read_once` 按 16/6/8 单态化三次；固件接入 `FastSnapshot`，
`CmdSnapshot` 与 `GainSnapshot` 当前无运行期消费者。以 `cargo xtask size` 复核；若三次单态化挤占预算，再退回
"非泛型超集 + 定长切片"，不拆回三份手写协议。

### 3.2 `events.rs` —— 慢速任务之间的事件与指令

**不经过快照**的是"有序列的事件"，必须走队列（RTIC 的 `spawn` 只有一个 pending 位，重发即丢）。

```rust
#[repr(u8)]
pub enum Event {
    Can(Cmd),            // ≤24 B
    TelemetryDue,
    CalibTick,
    Fault(FaultCode),
    SampleBatch(u16),
}

pub enum Cmd {
    SetMode(Mode),
    SetTarget(DqTarget),
    CommitCalib(CalibPayload),   // 定长，内部定点化
    Bench { phase: u8, amps: f32 },
    ClearFault,
}

pub const CMD_Q: usize = 16;      // 2 的幂
pub const EVT_Q: usize = 32;
pub const TRC_Q: usize = 8;
```

每条队列配 `dropped: u16` 并进状态字；**禁止**重试循环。

### 3.3 跨层接口 —— 具体类型 + enum，不做运行时分发

`firmware/src/bin/main.rs` 的 `init` 装配 BSP 资源并按 RTIC 任务移交。`Board` 仍为 scaffold。
固件调用 BSP 搬运原始数据，向 `algorithms` 传定长值和算法状态。后者仅依赖 `contracts` 与 `foc-fast-core`，不持有板级资源。
应用层冷路径按职责分模块：`ipc` 持跨任务队列/快照/原子槽并以访问器收口，`calibration` 持
bank 2 装载与持久化，`diagnostics` 汇总遥测，`hil` 在默认构型为空、只在 `hil-*` 构型有实现；
RTIC 任务入口与 20 kHz 热核留在 `main.rs`。

### 3.4 诊断通道（ADR-16）

控制路径只认 `Snapshot` 与有界队列。**只读诊断数据**可以走第三条路，但必须同时满足：

1. 单写者、单向：写者是最快的任务/ISR，读者只观察，永不回灌控制；
2. 有界且不阻塞：环形槽覆盖最旧帧，或原子计数自增；写者内无锁、无分配、无重试；
3. 在模块注册表登记 owner 与 contract；
4. 丢失是可接受语义：计数用原子自增，环形用覆盖最旧，不假装无损。

`firmware/src/bin/trace/mod.rs` 的黑匣子布局见 §7。`init` 调用 `init_or_recover` 恢复或初始化；
运行期仅 `current @8` 用 `push` 写帧，遇冻结原因转入 `FREEZE_PENDING` 并停止追加。
`calib @2` 与 `monitor @1` 可调用 `seal_if_pending` 完成 CRC 封存。异常路径由 panic 或 HardFault
调用 `freeze_from_fault` 直接封存并标记可能撕裂的在途帧。诊断数据不回灌控制。

## 4. `bsp`：所有权表与 unsafe 白名单

| 外设 | 归属 | 理由 |
|---|---|---|
| TIM1 / ADC1-3 / PWM GPIO | **只有 bsp 碰**，走裸寄存器 | 20 kHz 热路径，不许经过 HAL 的动态检查 |
| SPI1（双 MT6701 片选） | 只有 bsp 碰，内部用 embassy-stm32 | `ctrl @4` 2 kHz 读取；帧判据在 `algorithms` |
| FDCAN1（PA11/PA12，SIT3051TK） | 只有 `bsp::motor::bus_can` 碰，走裸 PAC | Classic CAN 1 Mbit/s、11-bit 标准帧、最大 8 B；类型不外泄 |
| USART3 / USB | 未启用（USART3 本季不用、本板无 USB 连接器） | — |
| RCC / PWR | embassy 配，bsp **读回校验** | 时钟树只能一个主人 |

两条不可协商的硬件契约（寄存器级，`init()` 必须逐条读回校验）：

- **`TIM1_BDTR.AOE = 0`**：BKIN 触发硬件清 MOE 后，禁止下一个更新事件自动恢复出力；
  故障后只能由显式清故障流程重新使能。
- **电流采样路径**：三相电流走 ADC1/2/3 注入组，由 **TIM1_TRGO2** 同步触发；单个 TIM1_UP ISR 等待 JEOS
  中断一次性读取三路 JDR1，并给三路样本打同一个 `RawSample3.tick`（`contracts::types`）。
  跨 ADC、跨中断拼出的样本一律判无效。

`src/lib.rs` 顶部必须写死这段注释，并在 `init()` 里运行：

```
// 所有权：TIM1/ADC/DMA 只由本 crate 以裸寄存器访问；embassy 驱动不得接管。
// 时钟：由 embassy_stm32::init() 配置，本 crate 只校验 PLLN/PLLR/VOS 与预期一致，
//      不一致 → 直接走 fault dump（不静默继续）。
```

## 5. `system` / `algorithms` 的边界

- `system` 里**不许出现** `stm32*` / `embassy_stm32` / `embassy_executor` / `rtic*` 字样
  （`embassy-sync` 允许：它是纯 `no_std`、无芯片依赖、无分配，队列就靠它）；
  它只从 `contracts` 取类型；需要硬件时由 `app` 以 `&mut` 传入具体实现（单板单实例，
  最多一个泛型参数，禁 trait object）。
- `algorithms` 里**不许出现** `bsp`、不许 `usize` 下标越界风险（`deny(clippy::indexing_slicing)`）、不许 `unwrap`。
- `system` 与 `algorithms` 均 `deny(clippy::unwrap_used, clippy::expect_used, clippy::indexing_slicing)`；
  `arithmetic_side_effects` 只对整数部分启用（对 `f32` 太严）。

## 6. `app`：任务表与上电顺序

| prio | 任务 | 绑定 | 周期 | 预算 |
|---|---|---|---|---|
| 8 | `current` | TIM1_UP（现）/ ADC 完成（DMA 为规划） | 50 µs | ≤25 µs（含快照发布 <0.5 µs）|
| 5 | `can` | 软件 dispatcher | 1 ms 绝对定时 | 每拍最多读三帧，活动会话尝试发送 FB 和 FB_DIAG |
| 4 | `ctrl` | 软件 dispatcher | 500 µs（2 kHz） | SPI1 读帧 + 帧判据 + 速度 + MIT；单写编码器快照，MIT 结果未接入目标 |
| 2 | `calib` | 软件 dispatcher | 1 ms 绝对定时 | TLS SVD/状态机/监督器；剩余预算 |
| 1 | `monitor` | 软件 dispatcher | 慢速 | 委托 `calibration` 持久化与 `diagnostics` 摘要 |

RTIC 软件 dispatcher 列表为 `SPI2, SPI3, SPI4, I2C1_EV`。默认构型由 `can @5` 独占
`bus_can`，轮询包含 bus-off 恢复。无活动桥会话时静默，发送忙只计数。
通过解码的帧连同接收时间和会话代号进入容量为 `CMD_Q` 的 FIFO。
`calib @2` 检测到丢帧计数变化时撤销 Run 授权并请求换代。

当前固件把 `Supervisor::poll` 放在 `calib @2` 的 1 ms 节拍里：`TaskId::Current`
心跳取自 `current @8` 发布的 TIM5 时间戳，`TaskId::Can` 心跳取自 `can @5` 的
`CAN_BEAT_US`。停摆窗口 `SUPERVISOR_TASK_STALL_US = 20 × 50 µs`。
`poll` 对 `TaskId::Current` 与 `TaskId::Can` 都先检查心跳：即使 `require_comm = false`，
只要 `Current` 新鲜而 `Can` 落后超过 1000 µs（`>= 1001 µs`）仍会锁存 `TaskStalled(Can)`；
`require_comm` 只门控 `CommTimeout`。因此 `hil-calib-rww` 不启动 `can @5` 时，由
`calib @2` 在每拍 `poll` 前以本拍时间戳补喂 `TaskId::Can` 心跳，避免无通信误报。

`calib @2` 单写 FSM 与 Supervisor，只有 Run 要求命令持续到达。普通命令须通过 TTL、
会话下限和 FSM 检查才更新通信时间。Run 选择模式并绑定接受会话，后续 SetTarget
发布 D/Q 和有效期；旧会话的 Run/Target 由 `MIN_SESSION` 与 `RUN_SESSION` 复核撤销。
`current @8` 检查授权、目标新鲜度、编码器和安全状态，读取 `ctrl @4` 发布的电角度与
速度进行外推。

`ctrl @4` 按 500 µs 绝对截止时间调度，逾期重锚到 `now + 500 µs`，读取 E1、运行
`EncoderMonitor`、按 `250..=1000 µs` 内的有效帧间隔差分测速，经 `clamp_omega_mech`
限制到 ±320 rpm，锁存瞬间清零电角速度。`(t_us, theta_e, omega_e, health_flags)` 经
4 word seqlock 发布给 `current @8`；MIT 结果当前不接入目标。模式由 `calib @2` 经
`MODE_ATOMIC` 广播，`FsmRuntime`/`MotorState` 仍是 `calib @2` 单写。
20 kHz ISR 只 `read_once`，从最近有效帧起线性外推至多 `ENC_EXTRAP_MAX_US = 1000 µs`。
按 `config_policy` 的 320 rpm、14 极对计算，窗口内电角位移为 26.88°，低于 30° 预算。
ISR 不做 SPI、测速或 MIT；`FastSnapshot`
按 1 kHz 抽帧发布，发布成本计入最终的 DWT `elapsed`。

`ClearFault` 单独路由。白名单仅含 `CommTimeout`、`AdcTimeout`、`UnderVoltage` 和
`NfaultPin`。`calib` 根据关桥标志、原始健康窗口和编码器状态发起请求。
只有 `current` 在锁存恢复路径调用 `rearm_checked` 和 `SAFETY_INTERLOCK.rearm()`。
`calib` 收到同代 ACK 且联锁已解除后才清监督器并回到 Idle，继续运行须重新发送 Run。
纯通信超时只使 FSM 进入 Fault；安全层仍为 Armed 时由原始健康窗口与关桥状态回写同代
ACK，锁存路径才需要 `rearm_checked` 与 `SAFETY_INTERLOCK.rearm()`。

默认构型在初始化时 `wake`，保持桥关断。运行期 `coast` 清 MOE、通道使能和 CCR，
保留 nSLEEP 电平。`sleep` 再拉低 nSLEEP。`enable_outputs` 检查驱动已唤醒、nFAULT 高、
BIF 和 AOE 均清零，不等待唤醒。互斥的 `hil-enable-zero`、`hil-open-loop` 与
`hil-calib-rww` 仅在初始化检查后尝试 `enable`（仅前两者），不启动 CAN 任务，也不编入
CAN 闭环与恢复路径；`hil-calib-rww` 另在编译期排除进入 Run 态的命令入口/授权路径
（`Mode::Run` 仍作为状态字与比较值被引用）与所有功率桥使能（`enable_outputs` / MOE
置位）路径，`calib @2` 以本拍时间戳喂 CAN 心跳，避免 `TaskStalled(Can)`。

### 6.1 启动标定与 bank 2 持久化

`init` 通过 `service_calib` 读取双槽。`service_gate` 逐槽校验 v2 格式、CRC、板 UID、两态零偏和重建后的三相增益，在合格槽中取最大 `seq`，同序取 A。没有合格槽时沿用启动零位。选中槽的使能零偏与启动零位偏差超限时，关桥并锁存 `CalInvalid`。通过时用同一份标定初始化 `FastLoop`，经安全许可发布到 `CALIB_BANK`。`active_gen` 与 `promo_gen` 从 1 起步，首次 TLS 晋升用 2，与 Flash 序号独立。

目前仅 `hil-calib-rww` 向 `monitor @1` 发出一次持久化请求，与两种开桥构型编译期互斥，且该构型编译期无进入 Run 态的命令入口/授权路径与运行期开桥路径。任务清除并读回 MOE，确认断桥后由 `CalibStore` 规划非活动槽，同载荷跳过。BSP 擦写并校验后，任务再次读回，逐字节匹配计划才确认切槽。失败保留内存中的原活动槽，重启按实际槽内容重新选取。

## 7. 段与保留区

| 区 | 位置 | 内容 | 大小 |
|---|---|---|---|
| 黑匣子 | `.uninit.blackbox` | `RawTraceFrame` 环与头，见 `Blackbox` 布局断言 | `BLACKBOX_FRAMES`（1024 × 12 B）+ 32 B 头 |
| `.uninit.log` | SRAM2 +16K | [计划] `LogEntry[512]`（12 B/条）| 6 KB |
| `.uninit.magic` | SRAM2 +22K | [计划] magic + 版本 + CRC | 256 B |
| BKPR0..15 | RTC 备份寄存器 | [计划] 标定摘要（定点零位/增益、板 UID、OVP 实测点）| 64 B |

- **限制必须写进文档**：PCB14 的 `VBAT` 并在 `+3V3` 上，备份寄存器与 SRAM2 一样**只活过复位、活不过掉电**；
  要掉电保存只能写 flash（20 ms，不能进 fault handler，只能重启后回写）。
- 写 BKPR 前必须 `PWR->CR1 |= DBP`；冷启动时 magic/CRC 不匹配即视为无效并清零。

## 8. 布局契约（编译期锁死）

快照布局见 `contracts/src/joint/protocol_snapshot.rs`，事件见 `protocol_events.rs`，
`RawTraceFrame` 和 `Blackbox` 大小见 `firmware/src/bin/trace/mod.rs` 的 `size_of` 断言。

## 9. 检查手段（唯一实现：`software/xtask/src/checks.rs`）

命令是 `cargo xtask arch`。本节只回答"哪条不变量由哪段代码检查"，**不复写 shell 命令行**：
复写的那份一定会和 `checks.rs` 漂移，而漂移过的检查比没有检查更危险。

| # | 实现 | 扫描范围 |
|---|---|---|
| I1 | `check_deps` | `contracts` / `foc-fast-core` / `algorithms` / `motor-safety` / `bsp` 的直接依赖白名单与传递黑名单；`algorithms` 可依赖 `foc-fast-core` |
| I2 | `check_unsafe` | `software/{contracts,foc-fast-core,algorithms,motor-safety}/src`（豁免 lint 名 `unsafe_code`） |
| I3 | `check_no_heap` | `cargo xtask rel` 的新鲜 release ELF（校验 mtime + `llvm-nm` 无 `__rust_alloc`） |
| I4 | `check_isr_purity` | `software/firmware/src/bin/main.rs` 的 TIM1 更新 ISR 体（另由 `audit` 扫传递机器码调用图） |
| I7 | `check_fsm_single_owner` | `software/{contracts,foc-fast-core,algorithms,motor-safety}/src` 的 `MotorState` 命名 |
| I8 | `check_no_allow_attrs` | 六源码树零未授权 `#[allow(...)]` / `#![allow(...)]` |
| I9 | `check_no_static_mut_or_dyn` | 六源码树零 `static mut`、零 `dyn`（MECH-01/02） |

- 目标码、软浮点/panic（含 `do_panic`）、间接调用与逐模块配额：`cargo xtask audit [--crate <c>]` 与 `cargo xtask stack [--crate <c>]`（配额真源 `governance/quotas.json`）。
- 路径锁与角色边界：`cargo xtask scope-check` / `cargo xtask sandbox-check`（策略真源 `governance/policy.json`）。
- 一键多智能编排：`cargo xtask orchestrate full|explore|green`（`software/xtask/src/orchestrate.rs`），
  以 `.scratch/orchestrate/<run>/REPORT.md` / `summary.json` / `ESCALATION.md` 为唯一结果真源。
- Flash/RAM 统计不在 `arch` 里：用 `cargo xtask size`（PRE-09）。
- 协作与控制文档门禁用 `cargo xtask hygiene`（H2/H4/H5/H6/H7），§1.2 的注册表由 H6 解析。

## 10. 未定项

只看两个地方，本节不复写：

- 产品/硬件层面的待裁决：[`INDEX.md`](INDEX.md) §4 与 [`hardware-requirements.md`](hardware-requirements.md) §8；
- 实现进度与 HIL 证据：[`.scratch/handoff.md`](../.scratch/handoff.md)。

已经关闭的旧条目（三路 ADC 采完信号、embassy 与裸 PAC 衔接、算法测试载体）分别落在
`bsp.motor.bus_adc`、`firmware/src/bin/main.rs` 的 `embassy_stm32::init` 调用、以及各模块的
`tests.rs`，不再列为未定项。
