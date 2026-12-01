---
name: mit-motor-governance
description: >
  Use whenever a task writes, modifies, deletes, refactors, reviews, or adds
  Rust code, Cargo manifests, xtask gates, tests, docs contracts, or firmware
  configuration in this repository. Applies MCU architecture de-entropy,
  de-abstraction deletion tests, pub-surface and dependency minimization,
  ownership/concurrency proof, 2-round circuit breaker, and 4-tier evidence
  reporting. Do not use for read-only explanation unless code changes or
  reviews are being assessed.
---

# mit-motor 模块治理、去封装与可见性规范

编码、重构或审查开始前完整读一遍，修改后逐条对照复核。
优先级：根 `AGENTS.md`（PRE-01…10 / MECH-01…05 / §2 门禁 / §3 读写边界）> 本文件。
本文件只写**怎么判、怎么做**，不复写红线条文与数值；冲突时以 `AGENTS.md` 为准。

进度载体只复用已有文件，不新建平行台账：
- 轮次日志与任务池：`docs/architecture/governance.md`（文末「轮次记录模板」）。
- 活跃 Thread / HIL 证据：`.scratch/handoff.md`；待裁决项：`docs/INDEX.md`。
- 模块 ID / owner / state：`docs/software-architecture.md` §1.2 注册表（H6 校验）。

## 1. 五大治理原则（落到本仓）

假设今天是产品诞生第一天、已掌握全部真实需求与硬件约束，向“结构平铺、职责清晰、
依赖单向、易调试、零历史包袱”的最简形态小步收敛：

1. **Single Source of Truth**：器件事实 / 预算 / 策略各在一处（PRE-07）；引脚只在
   HR §3.1（PRE-10）；线协议只在 `protocol_icd` + `protocol_wire`；状态迁移只在
   `service_fsm`（I7）；seqlock 只有一份 `Snapshot<V, N>`。发现第二份实现即合并并删旧。
2. **Deep Modules & Deletion Test**：对每个函数 / 类型 / trait / 模块问——*删掉它，
   复杂性消失还是扩散到调用方？* 不增加就迁移全部调用方后彻底删除，禁止新旧并存或半迁移。
3. **Dependency**：`contracts ← {bsp, system, algorithms} ← app`（I1）；`algorithms`
   不得出现 `bsp` / `embassy-*` / `rtic`；`firmware` 直碰 PAC 属已登记偏离，不得扩大。
4. **Ownership**：每份可变状态、外设、寄存器状态机只有一个写者，且与注册表 owner 一致
   （MECH-01/05）；RTIC `Local` 独占、`Shared` 只放最新值，不共享驱动对象。
5. **Concurrency**：跨优先级只用 `Snapshot<T>` 与有界队列，诊断通道按 ADR-16（PRE-04）；
   20 kHz 路径零 `await` / `defmt` / 锁 / 解包（PRE-02、I4）；重构不得改变发布顺序、
   原子 `Ordering`、临界区范围或任务优先级。

## 2. 去封装与接口最小化判据

**核心防线：减少封装 ≠ 破坏分层；最小化接口 ≠ 增加黑盒壳层。**

| 类别 | 处理原则 | 本仓典型模式 |
|---|---|---|
| **冗余封装（优先删除/拍平）** | 迁移全部真实调用方后彻底删除 | 纯改名透传 `fn`（无状态、无校验、无单位换算、无并发保护，只转调 embassy/PAC 或下层）；只有一个实现、又不承担编译期契约的 `trait`；只单态化一次却保留的泛型参数；只服务单一调用方的适配函数 / `From` 壳；无不变量、无量纲语义的 newtype 或 `type` 别名；琐碎 getter/setter；为固定配置写的 builder；只转一手的 `pub use` 链 |
| **有效边界（禁止拍平）** | 保留并收敛公开契约 | `bsp` 的 `unsafe`/PAC 隔离（PRE-03）；`Q15` / `ClampedModulation` 唯一输出边界（PRE-08）；`protocol_wire` 线协议↔内部类型换算；`Snapshot` / 有界队列并发边界；携带量纲或不变量的 newtype（PRE-06）；`config_hw` / `config_budget` / `config_policy` 三层配置分工；RTIC `Local`/`Shared` 所有权边界 |

## 3. 可见性与依赖硬规则（C 头文件规则的 Rust 等价物）

1. **`pub` 面最小化**：无跨 crate 调用者用 `pub(crate)`；无跨模块调用者保持私有；
   crate 根只 re-export 下游真正使用的项。`pub const` 若是铭牌 / 线协议事实可保留（PRE-07），
   否则无调用方即删（参照 governance.md 轮次 11 的审计口径）。
2. **依赖最小化**：`Cargo.toml` 只留必需依赖与 feature；`contracts` 零 HAL 依赖；
   实现期 `use` 收在使用它的模块内，不在 crate 根做 glob re-export。
3. **独立可构建（自包含）**：`contracts` / `algorithms` / `bsp` / `firmware` / `xtask`
   各自能独立 check + clippy + doc，不依赖“碰巧被别的 crate 打开的 feature”。
4. **静态平铺与调试友好**：禁 `alloc`、`Box`、`dyn`、句柄池、运行期 `take()` 的全局驱动
   （PRE-01、MECH-01/02）。需要调用方静态持有的结构体，字段保持平铺可在 probe-rs / Ozone
   Watch 直接看到；有不变量的字段才私有 + 构造函数，其余不为“隐藏”加 getter。
5. **不滥建内部模块**：单文件模块直接私有项内聚；不建 `internal` / `util` / `common`
   （四轴 role 闭集里没有）；只有同一模块多个文件确需共享时才拆子模块（如 `service_gate/`）。
6. **契约保真**：合并或重写公开项时，保留量纲后缀（PRE-06）、`# Errors` 小节、owner 与
   允许的调用上下文（`init` / task 优先级 / ISR），注释遵守 `docs/archive/comment-style.md`。

## 4. 编码前自答（每批必过）

1. 依赖方向对吗？有没有可删的依赖、feature、`pub use`？
2. 状态唯一写者是谁、谁读？与注册表 owner 一致吗？跨优先级可见性与 `Ordering` 等价吗？
3. 新增 / 修改的 `pub` 项真有跨 crate 调用方吗？能否降为 `pub(crate)`、私有或内联进唯一调用点？
4. 是否触碰 MCU 禁区（§5）或冻结契约？是 → 标 `NEEDS_DECISION` 停等确认。
5. 新增配置项、抽象层、trait、模块边界时写四行：**真实问题 / 现有机制为何不够 /
   理解-维护-测试-组合成本 / 删除测试**。收益不大于成本绝不引入。

## 5. 不可触碰红线（未经明确授权）

- `software/firmware/memory.x`、`build.rs`、`rust-toolchain.toml`、`.cargo/config.toml`、
  `.github/workflows/`、`embassy-*` / `rtic*` 版本升级。
- 时钟树、引脚、RTIC 任务优先级、TIM1 频率 / 死区、DMA/ADC 触发链等硬件配置。
- 对外契约：`protocol_icd` / `protocol_wire` 帧布局与 `ICD_VERSION`、`protocol_calib`
  档案布局与 CRC、`config_hw` / `config_budget` 数值、HR §3.1 引脚表。
- 门禁自身（`software/xtask/src/**`）：只许加严或修 bug，不许为了让改动过关而放宽。
- `hardware/`、`docs/DS_stm32g474rb/`、`docs/ref/`（厂商 / 第三方资料只读）。
- 禁止无价值目录大搬迁、为压行数牺牲可读性、为形式统一合并语义不同的概念。

`.agents/hooks/guardrails_hook.py` 对上述文件的编辑会强制弹确认；那只是兜底，不代替本节判断。

## 6. 小步闭环、2 轮熔断与验证门禁

- **单批半径**：每轮只做 1 个模块或 1 类治理目标；按「收益高→低、风险低→高」取任务。
- **提交方式**：沿用 `AGENTS.md` §3 的两次提交（`wip(<thread>): 冻结脚手架` → 实现），
  每批有效改进独立 commit；不 push，除非用户要求。
- **理解门（先于实现）**：按 `docs/engineering/AGENT_TASK_PROTOCOL.md` §0 写 Task Brief（目标、非目标、
  调用图、所有权、基线、假设、验证计划、Tier、回滚）；缺项或标 `UNKNOWN` 时只许只读调查，不许改代码。
- **闭环步骤**：核实全部调用方（`rg`）→ 1–2 个方案选总复杂度最低且不加薄壳的 →
  补齐 / 确认 host 基线测试 → 全量迁移并删旧壳 / 死代码 → 收敛 `pub` 与依赖 →
  跑门禁 → 独立自审（无新封装层、无堆、无 `dyn`、无跨层穿透、无并发语义偏移）→
  能机器化的约束下沉到 `cargo xtask` → 在 governance.md 追加轮次记录。
- **失败熔断**：同一批次编译或测试修补超过 **2 轮** 仍未收敛 → 回滚该批、标 `BLOCKED`
  并记录根因，转下一个独立任务，禁止打补丁硬凑。
- **持续执行**：低风险可闭环批次无需每轮询问，直到高价值低风险任务收敛、
  达到预算，或只剩 `NEEDS_DECISION` / `BLOCKED`。
- **必过门禁（缺一不可 commit，全部 `--locked`）**，唯一入口见 `AGENTS.md` §2：
  1. `cargo xtask test`（根 workspace host 单测 + `xtask` 检查器自测）
  2. `cargo xtask check`、`cargo xtask fmt-check`、`cargo xtask clippy`、`cargo xtask doc`（均覆盖 firmware / 根 / xtask / bsp 四个 workspace，`-D warnings`）
  3. `cargo xtask arch`（I1 三层依赖矩阵 / I2 / I3 / I4 / I7）、`cargo xtask hygiene`（H2 / H4 / H5 / H6 / H7 控制文档与 lockfile）
  4. `cargo xtask rel` + `cargo xtask size`：改动前后各跑一次，记录 `.text/.rodata/.data/.bss` 差值（PRE-09，数字只抄命令输出）
  5. `cargo xtask tier`：Tier B 改动在 `base...HEAD` 无本次新增 `HIL: PASS` 记录即 FAIL，交付状态只能是 `PENDING_HIL`
  6. `git diff --check`

## 7. 汇报证据四分级（严禁把编译 / host 测试通过说成真机无回归）

- **`FACT`**：实际执行的命令与原文输出、测试条数、告警、`size` 字节级差值、
  已删除 / 合并的实体清单、触及文件清单。
- **`INFERENCE`**：静态分析得出的依赖单向性、所有权或并发等价性判断（附 `文件:行`）。
- **`HIL_REQUIRED`**：触及 `software/bsp/`、`software/firmware/`、ISR、时序、外设或电机
  输出的项（Tier B）；无台架证据只能标 `PENDING_HIL`，由人在 `.scratch/handoff.md` §3 签收。
- **`NEEDS_DECISION` / `BLOCKED`**：需人拍板的破坏性契约 / 产品决策项，或触发 2 轮熔断的项。
