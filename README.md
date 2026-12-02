# mit-motor

单关节驱动器：STM32G474RBT6 + MP6540HA，低边比例电流采样，零和约束下的相对增益自校准与冻结/故障安全。

## 硬件

- MCU：网表标注 STM32G474RBT6，台架实焊 **STM32G474RBT3**（同晶圆 LQFP64，双 bank 128 KB Flash / 128 KB SRAM）
- 驱动：MP6540HA（`MP6540HGU-A-Z`，HS/LS 六电平输入，无 EN、无内部死区）
- 电机：WK4310H，14 对极；编码：双 MT6701（SPI1）
- 最新网表：`hardware/pcb/Netlist_Schematic14_1_2026-11-27.tel`（引脚以 `docs/hardware-requirements.md` §3.1 为准）

## 目录

```
software/
  contracts/     接口事实（零依赖、host 可测）
  algorithms/    算法层（gate/encoder/fsm/foc/svpwm/sense/pid/current/supervisor）
  bsp/           thumb 板级层（clock/pwm/adc/encoder/dwt/timebase/trace/calib；Board::init 为脚手架）
  firmware/      RTIC + embassy 应用（bring-up 与台架探针）
  xtask/         唯一构建/门禁/台架入口
hardware/pcb/    网表、BOM、CubeMX
mechanical/      装配/CAD/BOM
docs/            SPEC、硬件/软件冷数据、archive
tools/           本地脚本
.agents/         模块治理 skill 与生命周期门禁 hook
```

## 开发入口

```sh
cargo xtask check        # 四 workspace 全量 cargo check --locked
cargo xtask rel          # firmware release 构建（验收构型，--locked）
cargo xtask size         # Flash/RAM 与预算
cargo xtask test         # host workspace 单测 + xtask 检查器自测
cargo xtask clippy       # 四 workspace clippy -D warnings
cargo xtask doc          # 四 workspace rustdoc -D warnings
cargo xtask arch         # I1/I2/I3/I4/I7
cargo xtask hygiene      # H2/H4/H5/H6/H7
cargo xtask tier         # H3：Tier B 改动需 base...HEAD 新增 HIL: PASS 记录
cargo xtask flash        # probe-rs（芯片名在 software/firmware/.cargo/config.toml）
cargo xtask hil          # 编译+烧录+RTT，日志落 .scratch/hil/run.log
cargo xtask hil --boot-freeze  # 复位后 TP2/PB7 保持约 1 s，便于探头抓
cargo xtask rtt          # 只 attach 当前运行，不重新烧录
cargo xtask dac 2 4095   # 台架静态拉高 DAC2/TP2，便于万用表测
```

工具链由 `rust-toolchain.toml` 固定（`nightly-2025-11-05` 的 windows-gnu 主机；Linux/macOS 可用 `RUSTUP_TOOLCHAIN=stable`）。

## 文档

- `AGENTS.md` — 宪法：三类结论（`PASS`/`REJECT`/`ESCALATE`）、双角色（Local Sandbox / Adjudicator）、两级机械锁与门禁命令。
- `governance/policy.json` & `governance/quotas.json` — Tier-1/Tier-2 路径锁与目标码/栈配额机器真源。
- `docs/FOC_CONTRACT.md` — 硅片与实时物理事实；`docs/INDEX.md` — 一页事实、ADR、冷数据指针；`.scratch/handoff.md` — 活跃说明。

冷数据：`docs/hardware-requirements.md`（引脚/采样/测试点）、`docs/software-architecture.md`（模块/门禁）、`docs/motor-wk4310h.md`（电机参数）。历史与归档资料在 `docs/archive/`（含已归档的 `AGENT_TASK_PROTOCOL.md`）。
