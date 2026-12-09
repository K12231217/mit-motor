# mit-motor 仓库宪法与机械门禁

> 真源指针：本文件（宪法与双角色路由） · [`governance/policy.json`](governance/policy.json)（Tier-1/2 路径锁） · [`governance/quotas.json`](governance/quotas.json)（目标码/栈配额） · [`docs/FOC_CONTRACT.md`](docs/FOC_CONTRACT.md)（硅片与实时物理事实） · [`docs/INDEX.md`](docs/INDEX.md)（项目事实与 ADR） · [`.scratch/handoff.md`](.scratch/handoff.md)（活跃说明） · [`.agents/skills/mit-motor-governance/SKILL.md`](.agents/skills/mit-motor-governance/SKILL.md)（角色作业手册与去封装判据）。

## 1. 极简架构：三结论、双角色、双泳道、两级锁

1. **只认三类实证结果**：`PASS`（门禁/台架通过）、`REJECT`（打回单沙盒或熔断重探）、`ESCALATE`（触发宪法红线交人裁决）。废除 `PROVISIONAL` / `PENDING_*` / 理解门表格等形式主义状态机；证据只分**实测**（最终 Release ELF sha256 + DWT 或 host 测试输出）与**估算**，严禁把编译或 host 单测当成真机验证。
2. **结果驱动，禁止逐步骤审查**：任务只写 **Goal & Why + 预设边界 + 完成定义（DoD）**。不得为了"盯着每一步"而额外调度主代理/监督代理逐步审阅；由机械门禁（`cargo xtask` 与编译错误）判定局部正确性，主代理只裁决系统级结果与红线。
3. **注释最小化**：意图通过类型、命名与模块结构表达；散文注释只留给无法从代码推导的硬件/物理/安全约束。能用一个类型名说清的，不写三行注释。
4. **双角色边界（禁止跨模块补丁经理）**：
   - **Local Sandbox Agent**（`MIT_MOTOR_ROLE=sandbox-probe` | `sandbox-explore` | `sandbox-prod`）：严格隔离在独立 worktree 与模块范围内，**永不直接碰真实硬件**。
     - *只读探针（`probe`）*：`orchestrate probe` 与 `full`/`explore` 的 Stage 0 强制前置；仅 `.scratch/impact-probe.json`（可选 `.md`）可写，任何 tracked/untracked 改动即 `scope-check --mode probe` 退出 `42` 并销毁 worktree，探针未通过前不得启动 explorer。
     - *探索模式（`explore`）*：可自由调整内部软件接口跑实验，但**严禁合入代码**（`scope-check --mode explore` 写 `.scratch/EXPLORATION_ONLY` 禁合标记），只交付结构化结论（数学/状态机规格 + 显式物理假设 + 破坏性边界场景 + 非空 `oss_constraint_map`），探索代码随后删除。
     - *生产模式（`prod`）*：严锁 `--allow` 指定模块路径，仅跑 host 数学测试与 `thumbv7em-none-eabihf` ELF/反汇编/栈深/符号门禁（`cargo xtask sandbox-check`）。
   - **Adjudicator Agent**（`MIT_MOTOR_ROLE=adjudicator`）：对生产业务代码**全局只读**（`scope-check --mode adjudicator` 机械拦截业务 `.rs` 编辑）。前端通过横向实验（host 非理想模型 + 目标码 `--json` 对比）冻结内部模块契约与 `governance/quotas.json`；后端执行确定性集成与受控台架验收（`cargo xtask bench`）。台架失败时只做全局只读根因分流：① 单模块实现缺口 → 补 host 回归测试并打回该单沙盒；② 跨模块契约缺陷 → 熔断集成、重开探索或发起宪法升级。
5. **双泳道与机械熔断**：
   - **Fast Green Lane**（既有契约不变）→ 单一 `prod` 沙盒 → `sandbox-check` → 集成验收。
   - **Exploration Lane**（缺契约 / 跨模块改签名 / 台架耦合失败）→ 2–3 路盲探沙盒交付结论 → Adjudicator 对比冻结契约与配额 → 删探索代码 → 洁净 `prod` 沙盒实现。
   - **机械熔断**：`sandbox-check` 遇 **1 次**越界/红区改动即以退出码 `42` 锁死；连续 **2–3 次**相同断言或配额失败即以退出码 `43` 锁死 `.scratch/circuit-state.json`，立即停机交回 Adjudicator。
6. **两级机械红区锁（由 `xtask` 与 Hook 强制，非口头劝导）**：
   - **Tier-1 物理生存锁（全模式永久冻结）**：`software/bsp/**`（时钟、PWM 死区、ADC-TIM 触发链、安全关断）、`memory.x`、`build.rs`、工具链、CI、`hardware/**`、`governance/policy.json`。全部硬件访问命令（`bench`/`hil`/`flash`/`rtt`/`recover`/`dac`）受单板 OS 互斥锁保护且拒绝 `sandbox-*` 角色；KA3005P 电源由非沙盒硬件验证 Agent 经 `ka3005p` 受控接手（强制开启 OVP/OCP 限流并在每次实测后 `finally` 执行 `OUT0` 断电复核 0 V/0 A）。
   - **Tier-2 架构与真值锁（探索开放、生产锁死）**：`software/contracts/**`、Oracle `**/tests.rs`、`software/xtask/**`、`.agents/**`、`AGENTS.md`、`docs/FOC_CONTRACT.md`、`governance/quotas.json`。热路径零堆、零未授权 `#[allow]`、零 `static mut`/`dyn`、零软浮点 `__aeabi_*`、零 panic（含 `do_panic`）与间接调用，受 `arch`/`audit`/`stack` 强制拦截。
7. **四条宪法红线（仅以下情形向人类 Owner `ESCALATE`）**：① 触碰 Tier-1 冻结区；② 修改物理脊梁不变量（20 kHz 周期预算、故障关断原则、外部 CAN 协议语义、根 `xtask` 门禁规则）；③ 安全余量与峰值性能的价值权衡；④ 连续 2 轮台架分流重派仍无法闭环。
8. **三支柱与 Owner 六域（重点把关）**：**划界自洽**（只读影响面探针 + 预设契约红线）→ **验收分离**（`verify`/`sandbox-check` 对 `foc-fast-core`、`algorithms`、`motor-safety` 同时跑 audit + stack；`governance/bench-receipt.json` 与 `.scratch/hil/bench-receipt.json` 对全部 Agent 只读，仅人类宪法合并可改）→ **重点把关**（Owner 只裁决 问题定义、系统抽象、真值标准、资源配置、制度设计、价值治理 六域；编译器门禁 + 差分性质测试负责其余自动闭环）。
9. **开源约束地图与二阶矛盾分级上抛**：跨实现分歧先按 [`docs/oss-constraint-map.md`](docs/oss-constraint-map.md) 模板核实（探针/结论的 `oss_constraint_map` 强制非空）；子 Agent 在 `allow_paths` 内撞到冻结契约/配额/跨模块约束时，写 `.scratch/contradiction.json` 停手（不越界硬改），失败包保留 `logs/contradiction-*.json`；Adjudicator 判 `CONTRACT_FLAW` 后写 `CONTRACT_FLAW.md` 并退出 `44` 交 Owner，严禁以普通 `ESCALATE` 掩盖契约缺陷。

## 2. 门禁命令（唯一入口 `cargo xtask`，全部 `--locked`）

```sh
cargo xtask verify        # 一键全量软件门禁（四 ws 检查/单测/ELF+crate 审计/栈深/卫生/tier）
cargo xtask sandbox-check # 生产沙盒门禁 + 机械熔断器（越界 exit 42 / 重复失败 exit 43）
cargo xtask scope-check   # Tier-1/Tier-2/角色/探索隔离路径 diff 门禁（exit 42）
cargo xtask test          # 根 workspace host 单测 + xtask 检查器自测
cargo xtask check         # 四 workspace（firmware / 根 / xtask / bsp）全量 cargo check
cargo xtask fmt-check     # 四 workspace rustfmt --check
cargo xtask clippy        # 四 workspace clippy -D warnings
cargo xtask rel           # firmware release 构建（验收构型）
cargo xtask size          # .text/.rodata/.data/.bss + 镜像 vs memory.x
cargo xtask arch          # 架构不变量 I1/I2/I3(新鲜度)/I4/I7/I8(禁 allow)/I9(禁 static mut/dyn)
cargo xtask audit         # Release ELF 及 --crate 目标码审计（禁 panic/do_panic/软浮点/间接调用/配额）
cargo xtask stack         # -Z emit-stack-sizes 最坏累计栈深 + 逐符号配额门禁
cargo xtask doc           # 四 workspace cargo doc --no-deps + RUSTDOCFLAGS=-D warnings
cargo xtask hygiene       # H2 无主 TODO / H4 文件树 / H5 注释结构 / H6 模块注册表 / H7 控制文档同步
cargo xtask tier          # H3 动态固件依赖 Tier B 门禁 + 结构化 bench-receipt.json 绑定
```

### 一键多智能编排（`cargo xtask orchestrate`）

- `cargo xtask orchestrate probe --task @task.md`：只读影响面探针，产出 `.scratch/orchestrate/<run>/impact-probe.json`；任何 tracked/untracked 改动即 `scope-check --mode probe` 退出 `42`，不启动任何 explorer。
- `cargo xtask orchestrate full --task @task.md`：Stage 0 只读探针 → 并行盲探 → Adjudicator 冻结 `orchestrate/<run>/contract` 与配额 → 干净 `prod` 沙盒 → 确定性集成 + `verify <contract>` → `orchestrate/<run>/verified`（`--apply` 且当前 checkout 无 tracked 改动时自动合并；`--with-bench` 才跑实板 bench）。
- `cargo xtask orchestrate explore --task @task.md`：Stage 0 只读探针 → 只交付探索结论与冻结契约，不写业务代码。
- `cargo xtask orchestrate green --slice "<allow_csv>::<crate|none>::<spec>"`：既有契约不变的 Fast Green Lane。
- 探针 / 探索 / Adjudicator / prod / triage 的 prompt 均为 **Goal & Why + 预设边界 + DoD**，并明确禁止逐步骤主代理审查；分歧与裁决沉淀到 [`docs/oss-constraint-map.md`](docs/oss-constraint-map.md)。
- 每个沙盒都写 `.scratch/sandbox-role.json`；即使 shell 丢了 `MIT_MOTOR_ROLE` / `MIT_MOTOR_ALLOW_PATHS`，`xtask` 与 `.agents/hooks/guardrails_hook.py` 仍按盘上角色机械锁死。
- 结果只看 `.scratch/orchestrate/<run>/REPORT.md`、`summary.json`；宪法红线触发时看 `ESCALATION.md`，契约缺陷看 `CONTRACT_FLAW.md`（均退出 `44`）。越界/业务补丁 `42`，重复失败 `43`。

## 3. 三问棘轮过滤器（防规则膨胀）

修复缺陷后，仅当以下三问全为“是”时才允许新增规则或门禁：① 会系统性复发吗？② 爆炸半径大（炸管/破 20 kHz 硬实时/隐蔽并发）吗？③ 能机械落位为编译错误或 `cargo xtask` 失败吗？——任一为“否”则**只修代码，严禁往 `AGENTS.md` 追加自然语言唠叨**。优先级：Rust 类型/可见性 > `cargo xtask` 门禁 > `docs/FOC_CONTRACT.md` 单行硬件事实 > `AGENTS.md`（一进一出）。
