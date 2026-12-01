# mit-motor 仓库规范（硬规则 + 门禁）

> 控制文档三真源：本文件（硬规则） · [`docs/FOC_CONTRACT.md`](docs/FOC_CONTRACT.md)（硬件/实时契约） · [`docs/INDEX.md`](docs/INDEX.md)（项目事实） · [`.scratch/handoff.md`](.scratch/handoff.md)（活跃状态与 HIL 记录）。
> 编码/重构/审查治理细节见 [`.agents/skills/mit-motor-governance/SKILL.md`](.agents/skills/mit-motor-governance/SKILL.md) 与 [`docs/engineering/AGENT_TASK_PROTOCOL.md`](docs/engineering/AGENT_TASK_PROTOCOL.md)。

## 1. 不可违反硬规则

1. **改代码前必读契约**：动手前必须先读本文件、[`docs/FOC_CONTRACT.md`](docs/FOC_CONTRACT.md)、[`docs/INDEX.md`](docs/INDEX.md)、[`.scratch/handoff.md`](.scratch/handoff.md) 与治理技能；先输出 Task Brief（目标、调用链、所有权、风险、验证计划）通过理解门后再改代码。
2. **单次 PR / 批次只解决一个独立目标**：不夹带无关重构、不顺手改签名、不新增未过复杂度预算的抽象层；同一批次修补超过 2 轮不收敛即熔断回滚并标 `BLOCKED`。
3. **禁止将未实测的周期估算标为 `FACT`**：只有附带最终 Release ELF sha256 与实板 DWT 遥测（`LAST` / `MAX` / `OVERRUNS`）的周期数才是 `FACT`；指令计数或静态推导一律标 `INFERENCE` / `HYPOTHESIS`。Flash/RAM 数字只由 `cargo xtask size` 产生，禁止手写。
4. **涉及中断 / DMA / PWM / 外设 / 控制输出必须标明 `HIL_REQUIRED`**：未在 [`.scratch/handoff.md`](.scratch/handoff.md) §3 留下本次新增实板证据前，交付状态封顶 `PENDING_HIL`；**严禁把编译或 host 单测通过报成“真机已验证”**（当前实板：STM32G474RBT3 + 双 MT6701，未装磁铁、未接电机）。
5. **物理与机制底线（PRE / MECH）**：
   - 无堆（零 `__rust_alloc`）；`unsafe` 仅限 `software/bsp/src/**`，其余 crate 根 `#![forbid(unsafe_code)]`；热路径零隐式 panic（`unwrap`/`expect`/`indexing_slicing`）。
   - 20 kHz ISR 纯净且有界（禁 `await` / `defmt` / `core::fmt` / `.lock()` / 软浮点 `__aeabi_` / 校准回归 / 无超时轮询；栈深与调用链受 `xtask audit` / `xtask stack` 门禁约束）。
   - 驱动对象不设全局 `static`，`init` 内 move 移交；异构设备用 `enum` 静态分发（禁 `dyn`）；跨优先级控制只走单写者 `Snapshot<T>` 或有界队列（满即丢并计数）；诊断通道遵守 ADR-16。
   - 数值唯一源：`config_hw.rs` / `config_budget.rs` / `config_policy.rs`；引脚唯一源：[`docs/hardware-requirements.md`](docs/hardware-requirements.md) §3.1；模块注册表唯一源：[`docs/software-architecture.md`](docs/software-architecture.md) §1.2；量纲后缀进标识符（`_us/_rad/_amps/_v/_raw/_lsb`）。
   - 上电安全默认态（六路低、`nSLEEP` 低、`MOE=0`），唯一输出边界在 `Q15::from_ratio` / `ClampedModulation`；故障一律锁存。

## 2. 门禁命令（唯一入口 `cargo xtask`）

全部带 `--locked`，缺一不可交付：

```sh
cargo xtask test        # 根 workspace host 单测 + xtask 检查器自测
cargo xtask check       # 四个 workspace（firmware / 根 / xtask / bsp）全量 cargo check
cargo xtask fmt-check   # 四个 workspace rustfmt --check
cargo xtask clippy      # 四个 workspace clippy -D warnings
cargo xtask rel         # firmware release 构建（验收构型）
cargo xtask size        # .text/.rodata/.data/.bss + 镜像 vs memory.x
cargo xtask arch        # 架构不变量 I1/I2/I3/I4/I7
cargo xtask audit       # 最终 Release ELF 审计：ISR 反汇编/尺寸基线 + 调用链禁用符号扫描
cargo xtask stack       # ISR 栈深度门禁（-Z emit-stack-sizes + .stack_sizes，默认 <= 256 B）
cargo xtask doc         # 四个 workspace cargo doc --no-deps + RUSTDOCFLAGS=-D warnings
cargo xtask hygiene     # H2 无主 TODO / H4 文件树 / H5 注释 / H6 模块注册表 / H7 控制文档与 lockfile
cargo xtask tier        # H3：Tier B 改动在 base...HEAD 无本次新增 HIL: PASS 记录即 FAIL
```

## 3. 协作与双会话审计

- **会话 A（调查与实施）**：先只读交出调用链、数据所有权、方案与风险；确认后再改代码并跑通全套 `cargo xtask` 门禁。
- **会话 B（独立审计）**：干净上下文，仅依据 [`docs/FOC_CONTRACT.md`](docs/FOC_CONTRACT.md) + 实际 `git diff` + `xtask` 反汇编/栈深终端输出，逐项核查未经证实的 `FACT`、并发/时序回归与越界改动。
- 历史台账与旧细则已归档至 [`docs/archive/agent-guardrails.md`](docs/archive/agent-guardrails.md) 与 [`docs/archive/lessons.md`](docs/archive/lessons.md)。

## 4. 规则准入与防膨胀（每次合并前 30 秒）

踩坑或审计发现问题后，按**三问准入 → 四级分流**决定是否制度化：

- **三问准入**：① 会复发吗？② 爆炸半径大（炸管/破硬实时/隐蔽并发）吗？③ 能机械拦截吗？——全“否”只修代码，不加任何规则；非致命问题遵循**二次复发再立规**。
- **四级分流（从上往下优先落位）**：

| 优先级 | 落位位置 | 适用问题 |
|---|---|---|
| 1（首选） | Rust 类型 / 可见性约束 | 能在编译期消灭非法状态与错误所有权的问题 |
| 2（次选） | `cargo xtask` 门禁 | 能从 ELF、汇编、调用链或栈帧静态拦住的退化 |
| 3（兜底） | [`docs/FOC_CONTRACT.md`](docs/FOC_CONTRACT.md) | 模型反复产生幻觉的硬件/架构客观事实（只加 1 行） |
| 4（慎用） | `AGENTS.md` 红线 | 跨模块通用纪律；执行**一进一出**，被门禁接管的条款直接删除 |
