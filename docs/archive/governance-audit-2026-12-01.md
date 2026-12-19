# 工程治理审计与最小改造方案（2026-12-01）

> 阶段：只读审计。未修改任何生产代码、门禁实现或控制文档（仅新增本文件与 `docs/INDEX.md` 一行指针）。
> 判定标记：`FACT` = 本次实际执行的命令/探针输出；`INFERENCE` = 由源码或反汇编推出、未被台架测量证实；
> `UNVERIFIED` = 仓库内没有可追溯证据。所有探针在仓库副本中执行，副本已删除。

## 0. 结论

1. 已实现的检查器在**其设计判据内**工作正常：I2/I4 锚点/I7/H3 的控制组均能按预期 FAIL（§2 表 P3–P5、P9）。
2. 但五条“安全/实时”承诺没有机械判据，或判据只看文本不看行为：
   - H3 的 HIL 是**自证字符串**，伪造一行即 PASS（P7）；未提交改动对 `tier` 不可见（P8）。
   - Tier B 按路径分类，`algorithms/motor/chain_*` 改动可改变电机输出却免 HIL（D-02）。
   - I4 只扫 TIM1 ISR 函数体文本，不跟调用关系；helper 里的 `defmt` 和 ISR 内 `arr[i]` 均 PASS（P1/P2）。
   - `ISR_BUDGET_US = 25` 从未与实测值比较；遥测只存最后一拍，且测量窗口从 ISR 内部开始（D-12/D-13）。
   - 真正的 FOC 链（Clarke/Park/PI/SVPWM）**没有接进 20 kHz ISR**，当前“20 kHz FOC”只是 bring-up 采样环（D-14）。
3. 仓库内**不存在反汇编审计产物**；文档中的代码生成结论（“普通 LDR/STR、零额外代价”“≈80 cycles”）是推断而非事实（§4）。
4. 最小改造不需要新文档体系：把“规则→判据→证据”三件事分别落到现有四个载体（AGENTS、架构注册表、
   instrumentation、handoff/evidence），并让每条新判据带一个反例自测。

## 1. 方法与探针

- 基线：`cargo xtask arch`、`cargo xtask hygiene` 在仓库副本中 PASS；`cargo xtask test` 全绿，
  仓库共 152 个 `#[test]`，其中 `software/xtask` 自测 13 个（FACT）。
- 探针：复制仓库到临时目录，只改副本；用同一 `xtask` 二进制执行，记录 PASS/FAIL 后删除副本。
- 控制组用于证明“检查不是永远 PASS”；实验组用于证明“违反规则仍 PASS”。

| 探针 | 注入 | 若判据健全应 | 实际 | 结论 |
|---|---|---|---|---|
| P1 | 在 `main.rs` 新增 helper，函数体内 `defmt::info!`，由 TIM1 ISR 调用 | I4 FAIL | **PASS** | I4 不跟调用（D-03） |
| P2 | TIM1 ISR 体内新增 `let a=[0u32;2]; let _=a[1];` | I4 FAIL | **PASS** | 判据缺索引/panic（D-03） |
| P3 | `algorithms/.../chain_pid.rs` 追加 `unsafe fn` | I2 FAIL | **FAIL** | 控制组有效 |
| P4 | `chain_pid.rs` 追加使用 `MotorState` 的函数 | I7 FAIL | **FAIL** | 控制组有效 |
| P5 | 把 TIM1 task 锚点改名为 `TIM1_CC` | I4 FAIL | **FAIL** | 锚点失效会报错 |
| P6 | 注册表 `bus_pwm` owner 改为 `ghost @99`、contract 改为 `x` | H6 FAIL | **PASS** | owner/contract 无语义校验（D-05） |
| P7 | 提交 firmware 代码改动 + handoff 追加一行伪造 `HIL: PASS 2026-12-01 …` | H3 FAIL | **PASS** | HIL 自证（D-01） |
| P8 | 工作区改 firmware 但未提交，跑 `tier main` | 应提示未提交 | **PASS（0 个文件）** | 只比较提交区间（D-01） |
| P9 | 提交 firmware 代码改动、不加 HIL 行（控制） | H3 FAIL | **FAIL** | 控制组有效 |

## 2. 工程治理缺陷清单

等级：S1 = 会让错误结论通过门禁；S2 = 关键契约不可验证；S3 = 覆盖面/可追溯性缺口；S4 = 仪式性开销。

| ID | 等级 | 缺陷 | 证据 |
|---|---|---|---|
| D-01 | S1 | H3 只匹配 handoff 新增文本，HIL 无命令、ELF 哈希、探针序列号、日志路径；未提交改动不参与比较 | `tier.rs:19,265-291`；P7/P8 |
| D-02 | S1 | Tier B 由路径前缀决定，FOC 算法与电气常量不在名单内；改 `chain_current` 无需 HIL | `tier.rs:12-17`；`TIER_B_PREFIXES` 仅 firmware/bsp/system/app |
| D-03 | S1 | I4 只扫单个函数体文本；不跟 helper、不看机器码；判据缺索引、`panic!`、分配、`core::fmt` | `checks.rs:324-400`；P1/P2 |
| D-04 | S2 | I3/I4 使用现有 ELF 但不校验其是否对应当前源码；本地可拿旧产物报 PASS | `checks.rs:254-320`（注释明示不自动构建） |
| D-05 | S2 | H6 只校验 owner 非空且不含分隔符、contract 非空；MECH-05“owner=唯一写者”无判据 | `hygiene.rs:399`；P6；`governance.md` §9-3 未决 |
| D-06 | S2 | MECH-01/02/03/04 未落地；firmware 用 `deny(unsafe_code)` 而非架构要求的 `forbid`；firmware 无 `unwrap/expect/indexing_slicing` deny，bsp 无 `indexing_slicing` | `main.rs:19`；`bsp/src/lib.rs:12`；`software-architecture.md:421` |
| D-07 | S3 | I3 只查分配器符号；release ELF 有 9 个 `core::fmt` 符号，无判据解释其来源与预算 | §4 实测 |
| D-08 | S3 | I2 是子串扫描：注释/字符串里的 `unsafe` 会误报，且只覆盖 contracts/algorithms | `checks.rs:204-252` |
| D-09 | S3 | I5 未落地；I7 只查类型名，不查“匹配状态后写状态字段”的迁移 | `software-architecture.md:17`；`checks.rs:414` |
| D-10 | S2 | 本地 Stop 钩子只跑 fmt-check/hygiene/test，不跑 arch/clippy/rel/size；超时 20/20/40 s；只对一种 Agent 运行时生效 | `.agents/hooks/guardrails_hook.py:118-122` |
| D-11 | S3 | 门禁有效性没有度量：只有 13 个检查器自测，没有规则覆盖率或变异测试；`PASS` 数量被当成有效性证明 | `cargo xtask test` 输出 |
| D-12 | S1 | `ISR_BUDGET_US=25` 只参与编译期自洽断言，未与实测 `isr_cycles` 比较；超预算不锁存、不故障 | `config_budget.rs:19,51`；`main.rs:772` |
| D-13 | S2 | 遥测只保存最后一拍；DWT 起点在 ISR 内部（清 UIF 之后），不含入口/返回/保存现场；无最大值 | `main.rs:711-772` |
| D-14 | S1 | 真实 FOC 链未接入 20 kHz ISR；`chain_foc/chain_pid/chain_svpwm/chain_current/chain_sense` 在 firmware/bsp 中零调用 | `grep -rn chain_ software/firmware software/bsp` 为空 |
| D-15 | S2 | ADC 等待在 ISR 内最多自旋 4000 次；失败只累加 `ADC_ERRORS`，无预算界限、无故障停机 | `bus_adc.rs:256-272`；INFERENCE：最坏可超 50 µs 周期 |
| D-16 | S3 | 无栈深、无最坏路径、无抢占/异常叠加的预算证据；`isr_cycles` 是单点样本 | `main.rs:772`；handoff §3 |
| D-17 | S2 | 文档把代码生成结论写成事实，无 `objdump`/`llvm-nm` 产物；仓库零反汇编审计文件 | `software-architecture.md:246`；`grep 反汇编/objdump` 仅命中第三方资料 |
| D-18 | S1 | HIL 记录无 schema，无法绑定 commit/ELF/台架状态（无磁铁、D2 已拆）；旧证据可被复制当新证据 | `.scratch/handoff.md` §3；P7 |
| D-19 | S3 | PRE-07/09/10 无判据：文档数值可手写；引脚可复制；H4 只查文件名不查数值重复 | `hygiene.rs:172-217`；`README.md` 复写电机/MCU 事实 |
| D-20 | S3 | 注册表 `state` 只按 `todo!()` 文本判定；`unimplemented!()` 或空函数体可标 `impl` | `hygiene.rs:375-393` |
| D-21 | S2 | Agent 协议不可执行：Router/Worker、2 轮熔断、`NEEDS_DECISION`、活跃 Thread ≤3 全靠人记；handoff 无 attempts/status 列 | `AGENTS.md` §3；`handoff.md` §1 |
| D-22 | S4 | H5 禁止“评审/旧实现”等词的收益低；它防的是文风，不是缺陷 | `hygiene.rs:29` |

### 2.1 关键缺陷展开

**D-01/D-18（HIL 自证）**：`tier` 的放行条件是 `git diff -U0 base...HEAD -- .scratch/handoff.md` 中新增一行以
`HIL: PASS` 开头的非空文本（`tier.rs:265-291`）。探针 P7 在没有任何硬件动作的情况下通过。
这不是“实现 bug”，而是判据设计：文本无法证明执行过什么。任何改造都必须把证据从“声明”变成
“工具生成、可与 commit/ELF 对齐的产物”，并明确其上限——仍无法阻止刻意伪造，只能让伪造需要伪造工具输出。

**D-02（Tier 分类错位）**：当前 Tier B 路径是 `software/firmware/`、`software/bsp/`、`software/system/`、
`software/app/`（`tier.rs:12-17`）。而 `algorithms/motor/chain_current.rs`、`chain_svpwm.rs`、
`config_policy.rs` 与 `contracts/motor/config_hw.rs` 直接决定占空比、电流限幅与保护阈值，改动它们
不需要 HIL。这是“路径分级”与“行为分级”的冲突；最小修复是把这些路径加入 Tier B，而不是引入语义分析。

**D-03（I4 非传递）**：`check_isr_purity` 先找 `#[task(binds = TIM1_UP…)] fn current`，再按花括号截体，
在体内匹配 5 个字符串（`checks.rs:324-400`）。ISR 实际通过 `bl` 调用 `take_sample`、`Pwm::disable`、
`GainGate::step`（§4 反汇编），这些函数体完全不在扫描范围。把 `defmt` 放进 helper 再由 ISR 调用，
门禁 PASS（P1）；ISR 内加入索引（会拉入 `core::panicking`）也 PASS（P2）。

**D-12/D-13（实时预算未闭环）**：预算常量存在（25 µs），但没有任何代码把它与 `ISR_CYCLES` 比较；
`ISR_CYCLES.store(...)` 每拍覆盖，读到的永远是最后一拍；`t0` 在清 UIF 后取得、在返回前读取，
所以测的是“ISR 主体”，不含向量入口、寄存器保存/恢复与 `ISR_CYCLES.store` 本身。
handoff 的“`isr_cycles=1789`（< 25 µs 预算）”是单次采样，不是上界（FACT：代码语义如此）。

**D-14（FOC 链未接）**：当前 ISR 是“取 ADC → GainGate 残差 → DAC/录波”，没有 `chain_current` 调用。
因此“20 kHz FOC 执行链”的实时性契约目前**不适用**；任何“FOC 20 kHz 已验证”的表述都超出证据。
这不是缺陷修复项，而是必须从文档与汇报口径中移除的过度声明。

## 3. 20 kHz 实时性契约审计

| 契约项 | 声明位置 | 现状 | 判定 |
|---|---|---|---|
| 20 kHz 由硬件事件驱动 | PRE-02 | TIM1_UP 触发；ADC 由 TIM1_TRGO2 触发；ISR 内轮询 JEOS | 部分成立：触发是硬件，完成等待是软件自旋 |
| ISR ≤ 25 µs | PRE-02 / `ISR_BUDGET_US` | 无比较、无锁存、无故障 | **未闭环**（D-12） |
| 实测值进遥测 | PRE-02 | 只有最后一拍；无 max | 部分成立（D-13） |
| 无 `await/defmt/锁/堆` | PRE-02 / I4 | 仅函数体文本；helper 不受检 | 未覆盖（D-03） |
| 无隐式 panic | MECH-04 | firmware 未 deny 索引/解包；I4 不查索引 | 未覆盖（D-06） |
| FOC 链在 20 kHz 内 | 架构 §6 / ADR-15 | 未接入 | **不成立**（D-14） |
| ADC 失败有界 | PRE-05 | 4000 次自旋后返回 None，仅计数 | 未证明有界（D-15） |

**最坏路径算术（INFERENCE）**：`wait_until` 每轮一次易失读 + 比较 + 分支，按 5–8 cycles 估，
4000 轮为 20k–32k cycles，即 118–188 µs @170 MHz，超过 50 µs 周期。该数字未经 DWT 测量，
不能写成 FACT；但它说明“当前超时上限不是按预算推导的”，需要改成按剩余预算计算的上限并在超限时进故障。

**当前仅有的实测（FACT，来自 handoff §3）**：`isr_cycles=692`（MOE=0）、`1789`（MOE=1 零矢量），
`isr_count≈20004/s`。它们是带电机前、单点、主体区间样本；不能推出“最坏 ≤25 µs”。

## 4. 代码生成 / 反汇编结论审计

仓库内没有任何反汇编审计文件（`grep -rn "反汇编|objdump|disasm"` 只命中 `docs/ref` 第三方资料）。
因此文档中的代码生成结论只能按下列方式分级：

| 声明 | 位置 | 本次判定 | 依据 |
|---|---|---|---|
| seqlock “编译后就是普通 LDR/STR，零额外代价” | `software-architecture.md:244` | `UNVERIFIED` | 无该函数的反汇编；原子操作在 M4 上是否降为普通访存取决于 `AtomicU32` 实现与优化级别 |
| “4 × … ≈ 80 cycles ≈ 0.47 µs” | `software-architecture.md:246` | `INFERENCE` | 手算，无测量；且当前无快照调用方 |
| “单态化产物为零” | `software-architecture.md:265-267` | `INFERENCE` | 依据“无调用方”，未查符号表 |
| “无堆” | PRE-01 / I3 | `FACT` | `llvm-nm` 无 `__rust_alloc/__rg_alloc` |
| “`core::fmt` 相关符号必须能解释” | MECH-04 | 部分 `FACT` | ELF 有 9 个 `core::fmt` 符号；调用者反查为 `defmt::export::display` 与 `PanicInfo::Display`；ISR 符号内 0 次 `bl core::fmt` |

**本次对现有 release ELF 的客观检查（FACT）**：
- ELF：`software/firmware/target/thumbv7em-none-eabihf/release/main`，2026-12-01 15:18 构建，
  sha256 前 16 位 `9d8f7bcb3b921596`。
- `llvm-nm --demangle | grep -c core::fmt` = 9。
- `llvm-objdump -d --disassemble-symbols=TIM1_UP_TIM16`：315 条指令；直接调用仅
  `Adc::take_sample`、`Pwm::disable`、`GainGate::step` 三处；`bl core::fmt` = 0。
- 上述只能支持“ISR 符号内没有格式化调用”；不能支持“整条 20 kHz 调用链没有”，因为
  `take_sample`/`gate.step` 的内部未做递归审计（这正是 D-03 要补的判据）。

**结论**：把“零代价/约 80 cycles”留在架构文档正文而不标 `INFERENCE`，会让后续 Agent 把它们当事实引用。
最小修复不是加文档，而是加一个可重跑命令（`cargo xtask asm`），并把文档数字改成“由该命令生成/复核”。

## 5. 工程知识体系规划（最小集）

目标不是“多写文档”，而是让四类知识各有**唯一载体**且可被机器检查：

| 知识类 | 现有载体 | 缺口 | 最小落点 |
|---|---|---|---|
| 规则（必须/禁止） | `AGENTS.md` PRE/MECH | 没有“由谁执行”的字段，`review` 与门禁混在一起 | 给每行加 `enforced_by`：`I*`/`H*`/`clippy:<lint>`/`compile:assert`/`hil:<probe>`/`manual` |
| 事实（器件/预算/协议） | `config_hw`/`config_budget`/`protocol_*` + HR §3.1 | 文档复写数值；台架状态（无磁铁、D2 未装）不在代码里 | 文档只写符号名；台架状态进 evidence header，由 HIL 工具写入 |
| 契约（模块承诺） | 注册表 `contract` 列 | 自由文本，无对应测试/证据 | 注册表加 `proof` 列：`host:<test>`/`compile:assert`/`hil:<probe>`/`review`；H6 校验 host 测试函数存在 |
| 证据（实测） | handoff §3 散文 | 无 schema、无哈希、无日志指针 | `cargo xtask hil` 生成 `.scratch/hil/<utc>-<sha8>.json`；handoff 只放指针 |
| 假设（推断） | 散落在架构/instrumentation | 与事实同格式 | 统一标 `INFERENCE`/`UNVERIFIED`，并写复核命令；`asm`/`timing` 报告落 `.scratch`（不入库大文件） |

**知识边界**：
- 不新建 `docs/architecture/*-map.md` 第二份架构图；H4 已有的文件树就是地图。
- 不复制硬件引脚；PRE-10 只允许 HR §3.1 一处，其他文档写 `HR §3.1`。
- 不在文档里写 Flash/RAM/时序数字；只写生成命令与产物路径。
- 机器可读的只有三张表：AGENTS 规则表、架构注册表、handoff Thread 表；其余保持散文。

### 5.1 现有规则 → 判据 inventory（审计结果）

`✔` = 有机械判据且本次控制组验证有效；`△` = 有判据但覆盖不全/依赖旧产物；`✘` = 只有人工 review；
`N/A` = 目标代码未建。

| 规则 | 现有判据 | 状态 | 缺口 |
|---|---|---|---|
| PRE-01 无堆 | I3 `__rust_alloc` | △ | 不查 ELF 新鲜度；不查 `core::fmt` |
| PRE-02 ISR 纯净/预算 | I4 文本 + 遥测 | △ | 非传递、无索引/panic、预算不比较 |
| PRE-03 unsafe 白名单 | I2 子串扫描 | △ | 只扫 contracts/algorithms；firmware 是 `deny` 非 `forbid` |
| PRE-04 两种控制通道 | I5 | ✘ | 未落地；ADR-16 诊断通道靠 review |
| PRE-05 无静默继续 | clippy | △ | 无 fault dump/`let _ =` 判据 |
| PRE-06 量纲进标识符 | 无 | ✘ | 纯 review（建议保持 review，不做高误报 grep） |
| PRE-07 数值唯一来源 | 无 | ✘ | H4 只查文件名；文档数值可手写 |
| PRE-08 安全默认态 | HIL | ✘ | 无 S0–S5 自动判据；HIL 为人工记录 |
| PRE-09 数字由工具产生 | 无 | ✘ | 无 evidence schema，数字可手写 |
| PRE-10 引脚唯一真源 | 无 | ✘ | 无 pin lint；靠 review |
| MECH-01 驱动无全局 static | 无 | ✘ | 未落地 |
| MECH-02 enum 静态分发 | 无 | ✘ | 无 `dyn` 判据 |
| MECH-03 边界校验一次 | 无 | ✘ | 语义判据，建议保持 review |
| MECH-04 热路径零 panic | clippy（部分 crate） | △ | firmware/bsp 缺 `indexing_slicing`；`core::fmt` 无判据 |
| MECH-05 模块名/owner | H6 | △ | 名字/state 有效；owner 真实性未验证 |
| I1 依赖矩阵 | `check_deps` | ✔ | 不覆盖 firmware 组合根（可接受） |
| I2 unsafe 扫描 | `check_unsafe` | △ | 文本扫描，见上 |
| I3 无堆 | `check_no_heap` | △ | 见上 |
| I4 ISR 纯净 | `check_isr_purity` | △ | 见上 |
| I5 跨优先级通道 | 无 | ✘ | 未落地 |
| I6 ISR 上界 | 无 | ✘ | 未落地 |
| I7 状态单写者 | `check_fsm_single_owner` | △ | 命名判据，防不住语义迁移 |
| H2/H4/H5/H6/H7 | `hygiene` | ✔ | H6 owner/contract 语义缺口；H5 价值低 |
| H3 Tier B/HIL | `tier` | △ | 自证、路径分类、忽略未提交 |

统计：15 条 PRE/MECH 中，机械判据完整 0 条、部分 6 条、纯人工/未落地 9 条；7 条架构不变量中
完整 1 条（I1）、部分 4 条、未落地 2 条。这个比例说明：当前门禁主要保证“结构不漂移”，
还不保证“安全/实时行为成立”。改造应优先补齐 S1 的 5 项（D-01/D-02/D-03/D-12/D-14），
而不是继续增加文档型规则。

## 6. Agent 任务协议（可执行版）

协议只定义“什么状态必须由什么产物证明”，不写人格化要求。

| 阶段 | 入口条件 | 必须产物 | 失败处理 |
|---|---|---|---|
| S0 载入 | 会话开始 | `cargo xtask status` 输出（HEAD、脏文件、活跃 Thread、Tier 分类、上次门禁） | 缺 handoff/INDEX 即停 |
| S1 分类 | 读需求与受影响文件 | 模式 A/B 判定；B 模式先提交 `wip(<thread>): 冻结脚手架` | 判据不清写 `NEEDS_DECISION` |
| S2 实现 | 脚手架已冻结 | 只填函数体；`api-diff` 证明公开签名未变 | 2 轮修不收敛 → `BLOCKED` + attempts+1 |
| S3 验证 | 最后一次编辑后 | `cargo xtask verify` 全绿 + 产物摘要 | 任一 FAIL 不得报“完成” |
| S4 证据 | 触及 Tier B | HIL evidence JSON + handoff 指针；状态 `PENDING_HIL` 直到人签收 | 无证据只能报 `PENDING_HIL` |
| S5 收尾 | 验证通过 | handoff 更新 Thread 状态/attempts；commit message 写 Thread ID | 未更新不得结束 |

硬约束（每条都能被命令检查）：
1. 不得把编译/host 测试通过写成“真机已验证”；Tier B 只能 `PENDING_HIL` 或附 evidence。
2. 不得新增“无判据规则”；新规则必须同时给 `enforced_by` 与一个反例自测。
3. 不得在冻结后改签名/PRE 注释；`api-diff` 失败即回退脚手架提交。
4. 同一 Thread 修补超过 2 轮必须 `BLOCKED`，attempts 写进 handoff，由人决定下一步。
5. 不得用“门禁 PASS”代替“判据覆盖”：汇报必须写检查覆盖了哪些路径，未覆盖的标 `UNVERIFIED`。

## 7. 自动化门禁改造规划

排序原则：先让现有门禁说真话，再加新判据；每条判据先有反例测试。

| # | 改造 | 改动点 | 反例（必须 FAIL） | 验收命令 |
|---|---|---|---|---|
| G1 | HIL 证据绑定 | `xtask hil` 写 JSON；`tier` 校验 JSON 在本次区间新增、`commit` 是 HEAD 祖先、Tier B 路径自该 commit 起未变、日志文件存在 | 复制旧 JSON 改日期；伪造一行 HIL 文本；HIL 后又改 Tier B 代码 | `cargo xtask tier <base>` |
| G2 | Tier 按行为扩展 | `TIER_B_PREFIXES` 增加 `software/algorithms/src/motor/chain_*`、`config_policy.rs`、`software/contracts/src/motor/config_hw.rs`、`config_budget.rs` | 只改 `chain_current.rs` 不跑 HIL | 同上 |
| G3 | I4 改机器码调用图 | `cargo xtask asm`：从 `TIM1_UP_TIM16` 符号递归收集 `bl` 目标，禁用符号集 `defmt/core::fmt/__rust_alloc/*lock*/*panic*`；同时保留源码锚点检查 | P1 helper defmt；P2 索引；锚点改名 | `cargo xtask arch`（新增 I4b） |
| G4 | I6 预算闭环 | `isr_cycles_max`（CAS）+ `isr_overruns` 计数进遥测；`cargo xtask timing` 解析 HIL 日志并断言 max ≤ `ISR_BUDGET_US*170` | 注入长路径/关闭 ADC 触发，max 超 4250 | `cargo xtask timing <log>` |
| G5 | 超时有界 | `wait_result` 的轮询上限由剩余预算推导；超时返回 None 并进故障计数/锁存 | 关闭 JEOS，ISR 不得超过 50 µs 周期 | HIL 故障注入 |
| G6 | 注册表 owner/contract 诚实化 | owner 只允许已声明任务 token；`proof` 列必填；H6 校验 `host:` 测试函数存在 | `ghost @99`；`contract=x`；不存在的测试名 | `cargo xtask hygiene` |
| G7 | MECH 静态判据 | `arch` 增加 `MECH-01`（`static mut`/`OnceCell`/`static Option<`）、`MECH-02`（`dyn`）、`MECH-04`（`core::fmt` 来源允许集） | 在 bsp 加 `static mut`；加 `dyn Trait`；ISR 调用链出现 `core::fmt` | `cargo xtask arch` |
| G8 | 语言级兜底 | firmware `forbid(unsafe_code)`；firmware/bsp deny `unwrap_used/expect_used/indexing_slicing/panic` | ISR 内 `a[1]`；`unwrap()` | `cargo xtask clippy` |
| G9 | 产物新鲜度 | `arch` 比较 ELF mtime 与 `software/{contracts,algorithms,bsp,firmware}/src` 最新 mtime；过期即 FAIL 并提示 `cargo xtask rel` | 改源码不重建后跑 arch | `cargo xtask arch` |
| G10 | 本地 Stop 钩子统一 | 钩子改调 `cargo xtask verify`（arch/clippy/hygiene/test），超时按实测放宽；脚本入库供任意 Agent 运行时调用 | 只跑 fmt 不跑 arch 的改动 | 手工触发 Stop |

G1 的能力边界必须写进文档：它能阻止“粘贴旧记录/改日期/改代码后复用证据”，**不能**阻止
人/Agent 主动伪造工具输出；后者只能靠人签收与日志留痕，不应假装被自动门禁解决。

## 8. 分阶段实施计划

### P0 文档诚实化（0.5 天，Tier A）

- 给文档中的“零代价/≈80 cycles/单态化产物为零”标 `INFERENCE`/`UNVERIFIED`，并写复核命令。
- handoff 的 `isr_cycles=1789` 标注“单点、主体区间、非上界”。
- 从汇报口径移除“20 kHz FOC 已验证”，改为“20 kHz 采样环已验证；FOC 链未接”。
- AGENTS PRE/MECH 表加 `enforced_by` 列；`manual` 项明确“不是门禁”。
- 验收：`cargo xtask hygiene` PASS；全文 `grep -n "零代价\|≈80 cycles"` 命中行都带标记。

### P1 门禁说真话（1–2 天，xtask 为 Tier A；lint 属性为 Tier B）

- G1、G2、G3、G6、G9、G10。
- 每个新判据先写反例自测（沿用 `checks.rs` 现有 `mod tests` 模式）。
- 验收：P1/P2/P6/P7/P8 全部由 PASS 翻为 FAIL；P3/P4/P5/P9 仍 FAIL；基线全绿。

### P2 实时契约闭环（2–3 天，Tier B，需台架）

- G4、G5、G8；补 `isr_cycles_max`/`isr_overruns` 遥测与 HIL 日志字段。
- 无电机零矢量跑 ≥10 s，记录 max；再做 ADC 超时故障注入；有电机后复跑。
- 验收：HIL 日志 `isr_cycles_max ≤ 4250` 且 `isr_overruns=0`；关闭 JEOS 时 ISR 不越过 50 µs
  周期且进入故障锁存；`cargo xtask timing` PASS。只有达到这一步，PRE-02 才可报“已验证”。

### P3 Agent 协议落地（1 天，Tier A）

- `cargo xtask status`、`cargo xtask verify`、`cargo xtask api-diff <base>`（rustdoc JSON）。
- handoff Thread 表加 `status`/`attempts`/`evidence` 列；hygiene 校验词表、活跃 ≤3、attempts ≤2、
  Tier B Thread 必须有 evidence 或 `PENDING_HIL`。
- 验收：模拟第 3 个活跃 Thread、第 3 次修补、改公开签名，三者分别 FAIL；正常流程 `status` 输出 5 行。

依赖关系：P0 独立；P1 依赖 P0 的 `enforced_by` 词表；P2 依赖 P1 的 evidence schema；P3 依赖 P1 的
`verify` 命令。P2 之前不得把任何 Tier B 结论写成“已验证”。

## 9. 每项改造的验收标准（汇总）

| 改造 | 通过条件 | 失败条件（必须能复现） |
|---|---|---|
| G1 证据绑定 | 新增 evidence JSON + handoff 指针 → `tier` PASS；HIL 后改 Tier B 代码 → FAIL | 复用旧 JSON、手写 HIL 行、无日志路径 |
| G2 Tier 扩展 | 改 `chain_current.rs` 无 HIL → FAIL | 改注释 → 仍 PASS（词法等价豁免） |
| G3 asm 调用图 | ISR 可达集无禁用符号；报告含符号数与指令数 | helper defmt、ISR 索引、锚点改名 |
| G4 预算 | `timing` 断言 max ≤ `ISR_BUDGET_US*SYS_CLK_HZ/1e6` | max 超限、无 max 字段 |
| G5 超时 | 故障注入下 ISR 周期不越界且锁存故障 | 自旋到 4000 次后静默继续 |
| G6 注册表 | owner token 合法、proof 指向存在的测试/探针 | `ghost @99`、`contract=x`、假测试名 |
| G7 MECH | `arch` 对 `static mut`/`dyn`/禁用 fmt 来源 FAIL | 在 bsp/ISR 可达集注入 |
| G8 语言兜底 | `clippy -D warnings` 对索引/解包 FAIL | ISR 内 `a[1]`、`unwrap()` |
| G9 新鲜度 | 源码新于 ELF → `arch` FAIL 并提示 `rel` | 改源码不重建 |
| G10 钩子 | Stop 时跑 `verify`，失败即阻断 | 只跑 fmt 的钩子放行 |
| P3 协议 | `status`/`verify`/`api-diff` 三命令可用 | 超 3 Thread、超 2 轮、签名漂移 |

## 10. 明确不做

- 不修 FOC 算法、不改控制参数、不做性能优化（本任务范围外）。
- 不引入语义级“唯一写者”静态分析；H6 改为“声明 + proof”，并明确不证明运行时写者唯一。
- 不新建第二套架构文档、任务台账或证据格式之外的文档。
- 不为数值/引脚做高误报率的全仓 grep；先用 `proof`/指针收敛，再评估是否需要 H8。
- 不把“门禁 PASS”当治理有效性的证明；有效性由反例探针与 evidence 绑定证明。

## 11. 本次审计的未决/未验证

- `OPEN`：台架未接电机/磁铁，所有实时结论只能在无电机零矢量条件下验证；有电机后的最坏路径仍未知。
- `OPEN`：`isr_cycles` 最长路径（OVP 分支、首拍、ADC 异常）未单独测量。
- `UNVERIFIED`：架构文档中 seqlock 的 cycles/指令数结论未用本次 ELF 复核（当前无调用方，符号不存在）。
- `BLOCKED`：G1 的“防伪造”上限是设计约束，不是待修 bug；需要人签收流程配合。
