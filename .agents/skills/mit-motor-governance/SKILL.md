---
name: mit-motor-governance
description: >
  Use whenever a task writes, modifies, deletes, refactors, reviews, or adds
  Rust code, Cargo manifests, xtask gates, tests, docs contracts, or firmware
  configuration in this repository. Applies the two-role / two-lane workflow,
  result-driven tasks, minimal comments, Tier-1/Tier-2 mechanical locks, MCU
  de-abstraction deletion tests, pub-surface minimization, and circuit breakers.
---

# mit-motor 角色作业手册与模块去封装规范

上位法：`AGENTS.md`（宪法、红线、门禁命令）与 `governance/policy.json`（路径锁唯一真源）。本文件只写**怎么做**，不复写路径清单与硬件数值。

## 0. 任务契约（结果驱动，禁止逐步审查）

- 派发任务只写三件事：**Goal & Why**、**预设边界（allow_paths / 红线 / 不得触碰的接口）**、**完成定义 DoD（可机械验证的产物）**。
- **禁止**为"看住每一步"而调度主代理或监督代理逐步审阅命令与编辑；局部正确性由编译错误、`cargo xtask` 门禁与测试失败判定，主代理只裁决系统级结果与宪法红线。
- **注释最小化**：意图写在类型、命名、模块结构与测试里；散文注释只保留无法从代码推导的硬件/物理/安全不变量与量纲。`hygiene` H5 机械限制注释墙。

## 1. 角色作业流（Local Sandbox vs Adjudicator）

### A0. Local Sandbox — 只读影响面探针（`MIT_MOTOR_ROLE=sandbox-probe`）
- 入口：`cargo xtask orchestrate probe --task @task.md`；`full` / `explore` 的 Stage 0 自动前置。
- 权限：仅可写 `.scratch/impact-probe.json`（可选 `.scratch/impact-probe.md`）；任何 tracked/untracked 改动退出 `42`，编排器销毁探针 worktree 且不启动 explorer。
- 交付物：`summary`、`affected_files`、`boundaries_and_red_lines`、`second_order_risks`、`recommended_allow_paths`、非空 `oss_constraint_map`（`divergence` / `ref_choice` / `why_ref_chose` / `pain_point_exists_here` / `mit_motor_decision`）。

### A. Local Sandbox — 探索模式（`MIT_MOTOR_ROLE=sandbox-explore`）
- 入口：缺契约、跨模块签名变更或台架耦合故障（Exploration Lane）。
- 权限：Tier-1 机械锁死；Tier-2 接口在独立 worktree 内开放。跑 `cargo xtask scope-check --mode explore`（自动写 `.scratch/EXPLORATION_ONLY`）。
- **交付物（严禁提交/合并探索代码）**：结构化结论——数学/状态机规格、显式物理假设、破坏性边界场景（NaN/过调制/饱和/丢帧/超时）、非空 `oss_constraint_map`。随后丢弃探索代码。

### B. Local Sandbox — 生产模式（`MIT_MOTOR_ROLE=sandbox-prod`）
- 入口：Fast Green Lane，或 Adjudicator 冻结契约与配额后的洁净实现。
- 权限：仅允许编辑 `MIT_MOTOR_ALLOW_PATHS` / `--allow` 指定的局部模块；Tier-1、Tier-2、Oracle `**/tests.rs` 与全部硬件命令机械禁止。
- 闭环：实现 → `cargo xtask sandbox-check --allow <module-path> [--crate <foc-fast-core|algorithms|motor-safety>]`（默认同时 audit+stack 三个纯 crate）。
- **机械熔断**：退出码 `42`（越界/红区/禁用 `#[allow]`/`unsafe`）或 `43`（连续 2–3 次相同失败）时**立即停手**并汇报失败签名，禁止自解 `.scratch/circuit-state.json` 或绕过测试。
- **二阶矛盾**：`allow_paths` 内撞到冻结契约/配额/跨模块约束时，写 `.scratch/contradiction.json`（`slice_id` / `boundary_hit` / `contradiction` / `oss_check` / `proposed_contract_change`）并停手，绝不越界改契约。

### C. Adjudicator（`MIT_MOTOR_ROLE=adjudicator`）
- 权限：可写 `software/contracts/**`、`governance/quotas.json`、`**/tests.rs` 回归测试与架构文档；**严禁直接修改业务 `.rs`**（`scope-check --mode adjudicator` 机械拦截）。
- 前端：host 非理想仿真 + `cargo xtask audit --crate <c> --json` / `stack --crate <c> --json` 横向基准多路结论 → 冻结内部契约与 `governance/quotas.json` → 派发洁净 `prod` 沙盒。
- 后端：`cargo xtask verify` → 硬件验证 Agent 经 `ka3005p` 设限流并开 OVP/OCP 上电，跑受控 `cargo xtask bench [--enable-zero]`（产出 `.scratch/hil/bench-receipt.json`），结束后强制 `OUT0` 断电并复核 0 V/0 A。
- 失败分流（全局只读根因定位）：① 单模块实现缺口 → 补 `tests.rs` 回归并打回该沙盒；② 跨模块契约缺陷 → `CONTRACT_FLAW`：写 `CONTRACT_FLAW.md` 退出 `44`；③ 命中 4 条宪法红线 → `ESCALATE` 写 `ESCALATION.md` 退出 `44`。
- 冻结契约时必须输出非空 `preset_red_lines`，编排器注入每个 `prod` 沙盒。

## 2. 去封装与接口最小化判据（Rust MCU 降熵）

| 类别 | 动作 | 本仓判据 |
|---|---|---|
| **冗余封装（删除/拍平）** | 迁移全部调用方后删旧 | 纯改名透传函数；单实现无编译期契约的 `trait`；只单态化一次的泛型；单调用方适配/`From` 壳；无不变量无量纲 newtype；琐碎 getter/setter；固定配置 builder；单跳 `pub use` 链 |
| **有效边界（保留收敛）** | 收敛公开面并保真 | `bsp` 的 `unsafe`/PAC 隔离；`Q15`/`ClampedModulation` 输出边界；`protocol_wire` 线协议换算；`Snapshot`/有界队列并发边界；带量纲或不变量的 newtype；`config_hw`/`config_budget`/`config_policy` 三层配置；RTIC `Local`/`Shared` 所有权边界 |

## 3. 编码自检（零冗余）

1. **删除测试**：删掉新增的函数/类型/模块，复杂度是消失还是扩散到调用方？
2. **最小公开面**：无跨 crate 调用用 `pub(crate)`；不加 `#[allow(...)]`（I8 拦截）、不加 `static mut`/`dyn`（I9 拦截）、不在热路径引入 `f32::clamp` 等隐式 `do_panic` 分支（`audit` 拦截）。
3. **单一所有权与量纲**：每份可变状态单一写者；物理量保留量纲后缀（`_us/_rad/_amps/_v/_raw/_lsb`）；数值常量与引脚绝不复制到文档。
4. **独立自包含**：四个 workspace（`firmware` / 根 / `xtask` / `bsp`）均能独立 `--locked` 通过 `check`/`clippy`/`doc`。
5. **认知复杂度治理**：普通生产函数目标 `≤10`，`>15` 进入人工审查，`>20` 由 CI 原生 `clippy::cognitive_complexity` 硬阻断（阈值真源 `governance/clippy.toml`）。严禁为降指标修改 Tier-1 冻结路径、FOC 热路径或安全保护逻辑，严禁引入无意义的 helper/wrapper/抽象层。

## 4. 一键编排（`cargo xtask orchestrate`）

- `probe --task @task.md`：Stage 0 只读影响面探针；写 `.scratch/impact-probe.json`，任何仓库改动退出 `42`。
- `full --task @task.md`：探针 → 盲探 `.scratch/conclusion.json`（含非空 `oss_constraint_map`）→ Adjudicator 冻结契约/配额、写 `.scratch/verdict.json`（PASS 必须有 `preset_red_lines`）→ 并行 `prod` 沙盒（注入红线 + 二阶矛盾协议）→ 集成 `verify <contract>` → `orchestrate/<run>/verified`。
- `explore --task @task.md`：探针 → 只到 Adjudicator 结论与契约。
- `green --slice "<allow_csv>::<crate|none>::<spec>"`：Fast Green Lane；也可 `--slices-file`。
- prompt 均为 Goal & Why + 预设边界 + DoD 且禁止逐步审查；探针/探索/Adjudicator 都引用 `MIT_MOTOR_REF_ROOT`（`docs/ref/` 只读），分歧按 [`docs/oss-constraint-map.md`](../../../docs/oss-constraint-map.md) 记录。
- 所有沙盒写 `.scratch/sandbox-role.json`；env 未设时 `xtask` 与 `guardrails_hook.py` 以它为准，未知 `sandbox-*` 一律 deny。退出码：`42` 越界/业务补丁/只读探针污染，`43` 重复失败，`44` 宪法升级或契约缺陷。
- 失败后只读 Adjudicator 写 `.scratch/triage.json`：`REDISPATCH_SLICE` 重派单模块；`CONTRACT_FLAW` 写 `CONTRACT_FLAW.md`；`ESCALATE` 写 `ESCALATION.md`。prod 的 `.scratch/contradiction.json` 复制为 `logs/contradiction-<slice>-round-<r>.json` 并嵌入失败包。
- 结果真源：`.scratch/orchestrate/<run>/REPORT.md`、`summary.json`；契约不变时可跑 `--with-bench`（受控 KA3005P 限流供电，测完断电）后再合入。
