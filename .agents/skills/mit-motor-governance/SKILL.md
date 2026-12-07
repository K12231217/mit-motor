---
name: mit-motor-governance
description: >
  Use whenever a task writes, modifies, deletes, refactors, reviews, or adds
  Rust code, Cargo manifests, xtask gates, tests, docs contracts, or firmware
  configuration in this repository. Applies the two-role / two-lane workflow,
  Tier-1/Tier-2 mechanical locks, MCU de-abstraction deletion tests, pub-surface
  minimization, and mechanical circuit-breaker rules.
---

# mit-motor 角色作业手册与模块去封装规范

上位法：`AGENTS.md`（宪法、红线、门禁命令）与 `governance/policy.json`（路径锁唯一真源）。本文件只写**怎么做**，不复写路径清单与硬件数值。

## 1. 角色作业流（Local Sandbox vs Adjudicator）

### A. Local Sandbox — 探索模式（`MIT_MOTOR_ROLE=sandbox-explore`）
- 入口：缺契约、跨模块签名变更或台架耦合故障（Exploration Lane）。
- 权限：Tier-1（`software/bsp/**` 等）机械锁死；Tier-2 软件接口在独立 worktree 内开放，用于快速原型与数值实验。
- 动作：跑 `cargo xtask scope-check --mode explore`（自动写 `.scratch/EXPLORATION_ONLY` 禁合标记）。
- **交付物（严禁提交/合并探索代码）**：只输出结构化结论——① 数学/状态机规格、② 显式物理假设、③ 破坏性边界场景（NaN/过调制/饱和/丢帧/超时）。随后丢弃探索代码。

### B. Local Sandbox — 生产模式（`MIT_MOTOR_ROLE=sandbox-prod`）
- 入口：Fast Green Lane，或 Adjudicator 冻结契约与配额后的洁净实现。
- 权限：仅允许编辑 `MIT_MOTOR_ALLOW_PATHS` / `--allow` 指定的局部模块路径；Tier-1、Tier-2、Oracle `**/tests.rs` 与全部硬件命令机械禁止。
- 闭环：实现 → 跑 `cargo xtask sandbox-check --allow <module-path> [--crate <foc-fast-core|algorithms>]`。
- **机械熔断**：遇到退出码 `42`（越界/红区/禁用 `#[allow]`/`unsafe`）或 `43`（连续 2–3 次相同断言/配额失败），**立即停手**并向 Adjudicator 汇报失败签名，禁止自解 `.scratch/circuit-state.json` 或绕过测试。

### C. Adjudicator（`MIT_MOTOR_ROLE=adjudicator`）
- 权限：可写 `software/contracts/**`、`governance/quotas.json`、`**/tests.rs` 回归测试与架构文档；**严禁直接修改业务 `.rs` 实现代码**（`scope-check --mode adjudicator` 机械拦截）。
- 前端：用 host 非理想仿真 + `cargo xtask audit --crate <c> --json` / `stack --crate <c> --json` 横向基准多路探索结论 → 冻结内部契约与 `governance/quotas.json` → 派发洁净 `prod` 沙盒。
- 后端：跑 `cargo xtask verify` → 由硬件验证 Agent 经 `ka3005p` 设定限流并开启 OVP/OCP 上电，跑受控 `cargo xtask bench [--enable-zero]`（产出 `.scratch/hil/bench-receipt.json`），结束后强制 `OUT0` 断电并复核 0 V/0 A。
- 失败分流（全局只读根因定位，永不跨模块打补丁）：
  1. 单模块实现缺口 → 必要时在对应 `tests.rs` 增补回归用例 → 打回该单沙盒重做；
  2. 跨模块契约缺陷 → 熔断集成，重开 Exploration Lane，或命中 4 条宪法红线时向人类 Owner `ESCALATE`。

## 2. 去封装与接口最小化判据（Rust MCU 降熵）

| 类别 | 动作 | 本仓判据 |
|---|---|---|
| **冗余封装（删除/拍平）** | 迁移全部调用方后删旧 | 纯改名透传函数（无状态/校验/换算/并发保护）；单实现无编译期契约的 `trait`；只单态化一次的泛型；单调用方适配/`From` 壳；无不变量无量纲 newtype；琐碎 getter/setter；固定配置 builder；单跳 `pub use` 链 |
| **有效边界（保留收敛）** | 收敛公开面并保真 | `bsp` 的 `unsafe`/PAC 隔离；`Q15`/`ClampedModulation` 输出边界；`protocol_wire` 线协议换算；`Snapshot`/有界队列并发边界；带量纲或不变量的 newtype；`config_hw`/`config_budget`/`config_policy` 三层配置；RTIC `Local`/`Shared` 所有权边界 |

## 3. 编码自检（零冗余）

1. **删除测试**：删掉新增的函数/类型/模块，复杂度是消失还是扩散到调用方？
2. **最小公开面**：无跨 crate 调用用 `pub(crate)`，无跨模块保持私有；不加 `#[allow(...)]`（I8 拦截）、不加 `static mut`/`dyn`（I9 拦截）、不在热路径引入 `f32::clamp` 等隐式 `do_panic` 分支（`audit` 拦截）。
3. **单一所有权与量纲**：每份可变状态单一写者；物理量保留量纲后缀（`_us/_rad/_amps/_v/_raw/_lsb`）；数值常量与引脚绝不复制到文档。
4. **独立自包含**：四个 workspace（`firmware` / 根 / `xtask` / `bsp`）均能独立 `--locked` 通过 `check`/`clippy`/`doc`。

## 4. 一键编排（`cargo xtask orchestrate`）

- `full --task @task.md`：三路盲探写 `.scratch/conclusion.json` → Adjudicator 冻结契约/配额并写 `.scratch/verdict.json` → 并行 `prod` 沙盒 → 集成 `verify` → `orchestrate/<run>/verified`。
- `explore --task @task.md`：只到 Adjudicator 结论与契约，不产生业务代码。
- `green --slice "<allow_csv>::<crate|none>::<spec>"`：Fast Green Lane；也可 `--slices-file`。
- 所有沙盒写 `.scratch/sandbox-role.json`；env 未设时 `xtask` 与 `guardrails_hook.py` 以它为准，退出码不变：`42` 越界/业务补丁，`43` 重复失败，`44` 宪法升级。
- 失败后只读 Adjudicator 写 `.scratch/triage.json`：`REDISPATCH_SLICE` 重派单模块，`ESCALATE`/`CONTRACT_FLAW` 写 `ESCALATION.md`。
- 结果真源：`.scratch/orchestrate/<run>/REPORT.md`、`summary.json`；契约不变时可跑 `--with-bench`（Agent 受控 KA3005P 限流供电，测完断电）后再合入。
