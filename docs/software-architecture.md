# 固件模块架构与注册表

> 代码是模块布局、依赖白名单、不变量与门禁实现的唯一真源。本文只保留机器门禁需要解析的注册表与命名规则；历史全文在 [`archive/software-architecture-full-2026-12-14.md`](archive/software-architecture-full-2026-12-14.md)。

## 模块标识

模块 ID 为 `<layer>.<domain>.<role>[_<qualifier>]`，四轴闭集与路径投影、owner/state/contract 校验由 `cargo xtask hygiene` 的 H6 强制执行（实现见 `software/xtask/src/hygiene.rs`）。新增文件先在下方注册表登记，再跑 `cargo xtask hygiene`。

## 模块注册表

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
| `bsp.motor.bus_pwm` | `software/bsp/src/motor/bus_pwm.rs` | `current @8` | impl | TIM1 死区见 `config_hw::PWM_DEADTIME_NS` / ADR-20；`wake` 初始化唤醒，`coast` 保持驱动唤醒，`sleep` 关桥并休眠，`enable_outputs` 无忙等 |
| `bsp.motor.bus_comp` | `software/bsp/src/motor/bus_comp.rs` | `init` | impl | COMP6(VBUS)+DAC4_CH2→TIM1_AF1.BKCMP6E+BKE=1+SYSCFG_CFGR2 与 BIF 清除门 |
| `bsp.motor.bus_adc` | `software/bsp/src/motor/bus_adc.rs` | `current @8` | impl | ADC1/2/3 单 rank 注入组 + ADC2 规则组 VBUS 慢扫；超时返 Err |
| `bsp.motor.bus_encoder` | `software/bsp/src/motor/bus_encoder.rs` | `ctrl @4` | impl | SPI1 总线唯一所有者；2 kHz 软件片选读 3 字节，只搬字节，不判帧 |
| `bsp.motor.bus_can` | `software/bsp/src/motor/bus_can.rs` | `can @5` | impl | 默认构型由软件任务轮询原始帧；FDCAN1→SIT3051TK：Classic CAN 1 Mbit/s、11-bit 标准帧、最大 8 B；精确 ID 过滤 |
| `bsp.motor.service_dwt` | `software/bsp/src/motor/service_dwt.rs` | `current @8` | impl | DWT CYCCNT；先开 DCB.TRCENA，再使能计数器 |
| `bsp.motor.service_timebase` | `software/bsp/src/motor/service_timebase.rs` | `init` | impl | TIM5 1 MHz，defmt 时间戳；32 位回绕 |
| `bsp.motor.service_trace` | `software/bsp/src/motor/service_trace.rs` | `current @8` | impl | TP_SYNC_LOOP/FREEZE 与 DAC1 残差/冻结；无锁无日志 |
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
| `app.motor.task_bringup` | `software/firmware/src/bin/main.rs` | `bringup` | impl | RTIC 装配与任务入口；默认关断 |
| `app.motor.service_trace` | `software/firmware/src/bin/trace/mod.rs` | `current @8` | impl | `RawTraceFrame` 黑匣子；`current` 写槽，冻结与封存分工由代码与测试约束 |
| `app.joint.protocol_ipc` | `software/firmware/src/bin/ipc/mod.rs` | `current @8 与 calib @2` | impl | 句柄式访问跨任务 seqlock 快照、有界队列与原子槽；`MIN_SESSION` 由 `calib @2` 与 `can @5` 双写，`REARM_REQ`/`RAW_HEALTH_OK` 由 `current @8` 与 `calib @2` 双写，其余槽单写者；队列满即丢并计数 |
| `app.motor.service_calibration` | `software/firmware/src/bin/calibration/mod.rs` | `monitor @1` | impl | 启动 A/B 槽选择与装载（`init` 调用一次）、bank 2 受控写盘；写前断桥，回读确认；sleep 零偏与故障码只经本模块窄接口 |
| `app.joint.service_diagnostics` | `software/firmware/src/bin/diagnostics/mod.rs` | `monitor @1` | impl | 每个计数器单写者（`current`/`calib`/`ctrl`/`can` 各自记录），`monitor` 只读汇总与黑匣子播报；不回灌控制 |
| `app.motor.service_hil` | `software/firmware/src/bin/hil/mod.rs` | `current @8` | impl | 默认构型为空模块；`hil-open-loop` 下 `current` 记极值/尖峰、`calib` 记增益与 TLS 状态、`monitor` 报告 |
<!-- module-registry:end -->
