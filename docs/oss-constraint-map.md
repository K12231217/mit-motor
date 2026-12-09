# 开源约束地图（OSS Constraint Map）

> 冷数据。只记录**已核实**的参考实现分歧与本板裁决；不复制上游代码，不充当第二份接口规格。
> 参考项目位于本机 `docs/ref/`（gitignore，不入库）：`docs/ref/bldc`（VESC 系）、`docs/ref/AxDr_L`（ESMO/HSFI/PLL）、`docs/ref/YHorizon-JM`（关节驱动量产实现）。
> 分工：`docs/FOC_CONTRACT.md` 记硅片与实时物理事实；本文记“上游为什么那样做、本板是否值得跟”。
> 用例前置：`cargo xtask orchestrate probe|full|explore` 的只读影响面探针必须输出结构化 `oss_constraint_map`；`scope-check --mode probe` 保证探针不落地任何改动。

## 1. 分歧裁决表

| # | 分歧点 | 参考项目选择 A vs B | 为什么选 A | 本板痛点是否存在 | mit-motor 裁决 |
|---|---|---|---|---|---|
| 1 | 低边分流采样窗 | `docs/ref/YHorizon-JM` 移位比较器对齐采样；`docs/ref/bldc` `V0_V7` 电压重构；本仓 `D_MAX=0.80` + 3-of-3/2-of-3 重构 | 本板 MP6540HA 低边分流 + 三路 ADC 注入组，需要把比较窗口夹在矢量边界内，再用三取三/三取二投影剔除坏窗 | 是：过调制与死区会压缩可观测窗 | 保留 `D_MAX=0.80`、`chain_sampling` 的窗口分类与 3-of-3/2-of-3 投影；不引入上游移位比较器时序 |
| 2 | 多圈绝对角 | `docs/ref/YHorizon-JM` 30/31 齿游标 + 多圈；本仓双 MT6701 已实焊，但无游标解码，64 B v2 标定记录亦无 `enc2_offset` 字段 | 双编码器硬件已在板上，差的是游标相位/圈数算法与第二编码器零位持久化；v2 记录 `rsvd1` 仅 18 B，塞不进 `enc2_offset` | **是**：多圈关节输出需要游标解算与双编码器切换时序（`.scratch/handoff.md` T-016 只验证了 SPI/CRC，磁铁装配后的角度/跳变未测） | 当前不实现：游标算法缺失且 64 B v2 无 `enc2_offset`；须先升级 v3 标定记录并走 Exploration Lane 契约变更，再由 Owner 裁决，禁止在 `prod` 沙盒内静默扩展布局 |
| 3 | CAN 传输与帧格式 | `docs/ref/bldc` 扩展 ID 分块；本仓 SIT3051TK 为 Classic CAN ≤ 8 B；ICD v2 全部帧定为 8 B | 硬件收发器只保证 Classic CAN 1 Mbit/s，FD 帧在这块板上不可用 | **是（已裁决）**：ICD 的旧 16/32 B 描述与 SIT3051TK 8 B 上限冲突 | **已由 Owner 裁决并实现**（ADR-21）：Classic CAN 2.0A ≤8 B ICD v2，单帧 8 B `CMD`/`FB`/`FB_DIAG` + 4 页 8 B `SLOW`，零 FD 帧、零实时分片；见 `docs/INDEX.md` |
| 4 | 标定持久化 | `docs/ref/YHorizon-JM` 扁平 NV 结构；本仓 bank 2 A/B 双槽 64 B v2 + CRC-32 + seq 选新 | 双槽 + CRC 能在擦写中断/掉电后回退到旧有效档案，扁平结构无此保护 | 是：Bank 2 擦写与上电时序需要可恢复性 | 保留 64 B v2、CRC-32、A/B 选新；拒绝回退到扁平 NV |
| 5 | 电压/电流圆限幅 | `docs/ref/bldc` d 轴优先；`docs/ref/YHorizon-JM` 比例矢量缩放 | d 轴优先保证弱磁/电流环不被 q 轴挤占，且与 MTPA 方向一致 | 是：过调制与母线跌落时电压圆会收紧 | 保留 d 轴优先的电压圆唯一限幅（`chain_current`），不做比例缩放 |
| 6 | MIT 阻抗律与增益持久化 | `docs/ref/YHorizon-JM` 每节点 NV 存增益；本仓纯 SI 阻抗律，增益与 flash 标定解耦 | 纯 SI 律可在 host 做差分性质测试；增益进 NV 会把控制律变成不可复现的标定产物 | 否：当前不需要在线改增益 | 保留纯 SI 律 + 显式力矩限幅；增益持久化不进入 `foc-fast-core` |
| 7 | 无感观测器与弱磁 | `docs/ref/AxDr_L` ESMO/HSFI/PLL；`docs/ref/bldc` MTPA/FW；本仓绝对 MT6701 + 保守限幅 | 低速关节控制已有绝对角，观测器误差不会转化为控制误差 | 否（低速关节）；高速弱磁场景未来可能出现 | 当前不引入观测器/弱磁；若扩展高速工况，先重开 Exploration Lane 并新增 `failure_boundaries` |

## 2. 分歧点评估模板（强制）

新增任何与上游不同的实现前，按此模板补齐一行，禁止只写“参考了某项目”：

| 字段 | 要求 |
|---|---|
| 分歧点 | 一句话说明被比较的物理/控制决策 |
| 参考项目选择 A vs B | 两个具名上游（或本仓）方案，附 `docs/ref/...` 只读路径 |
| 为什么选 A | 硅片/拓扑/实时预算的客观理由，不写偏好 |
| 本板痛点是否存在 | `是` / `否` + 触发条件；`否` 必须说明何时会变成 `是` |
| mit-motor 裁决 | 保留 / 拒绝 / 开放决策；开放决策必须指向 Owner 裁决位置 |

## 3. 约束

- Tier-1（`software/bsp/**`、`memory.x`、工具链、CI、`hardware/**`、`governance/policy.json`）永不由参考实现驱动修改。
- `docs/ref/` 只读；不复制上游代码进仓库，不为其建立 Markdown 链接（H7 拒绝指向 gitignore 目录的链接）。
- 本文只增删已核实条目；数值阈值仍以代码与 `governance/quotas.json` 为唯一真源。
