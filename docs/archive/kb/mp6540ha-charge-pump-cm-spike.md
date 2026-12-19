# MP6540HA 异步电荷泵（196 kHz）补电导致三相电流采样共模尖峰故障排查与实证

> 归档日期：2026-12-07 · 关联 PR：`#8`（合并提交 `9815f53`，核心修复 `bf0a03e`）· 状态：原型板软件单拍离群剔除已闭环（实板连续 3 轮在线晋升 `promo = 124–174`，`FLT = 0–3`），终版 PCB 留隔离整改项。

---

## 一、问题的描述

### 1. 问题的表现是怎么样的

在 STM32G474RB + MP6540HA 原型板接东兴威 C2208（120 KV，7 极对，$R_{\text{ph}}=10.1\,\Omega$，$L_{\text{ph}}=1.5\,\text{mH}$）跑 6.2 V 开环旋转与相对增益标定时，连续 10 轮 1024 帧黑匣子压力测试暴露出**稀疏单拍三相正向共模尖峰**：

- **单拍尖峰特征（20 kHz 采样，每拍 `50 µs`）**：
  - 在 8/10 轮 1024 帧窗口中出现 `1–5` 帧（占比约 `0.1%–0.14%`，频次约 `20–28 Hz`、间隔非周期 `1.85–35.2 ms`）的单拍剧烈正跳变，前后一拍立刻恢复正常（KCL 残差 `±1–3 mA`）；
  - 三相原始码同拍齐向上跳 `+10 ~ +90 LSB`，合成 KCL 残差高达 **`+134 ~ +722 mA`**，且多数尖峰中**耦合幅度严格按物理脚距排列：`dC (SOC) > dB (SOB) > dA (SOA)`**：
    ```text
    === run=0 ===
      [389] tick=29254 code=[2094, 1832, 2204] kcl=-2.0mA
      [390] tick=29255 code=[2141, 1899, 2261] kcl=+383.3mA   dABC=[+46.0, +67.5, +57.5]
      [391] tick=29256 code=[2096, 1831, 2203] kcl=-1.9mA
    === run=1 ===
      [754] tick=29619 code=[2040, 2225, 1842] kcl=+1.2mA
      [755] tick=29620 code=[2115, 2310, 1933] kcl=+565.3mA   dABC=[+76.5, +84.0, +90.5]
      [756] tick=29621 code=[2037, 2227, 1843] kcl=+1.2mA
    ```
- **对系统的直接伤害**：
  - 虽未触发 FOC 过流跳闸（`trips = 0`，Clarke 变换天然抵消大部分共模分量），但**直接卡死了在线 TLS 相对增益标定晋升（`promo = 0`）**：
    - `TlsGainGate`（[config_policy.rs](../../software/algorithms/src/motor/config_policy.rs)）要求 `TLS_RESIDUAL_FAULT_A = 0.40 A (400 mA)` 且连续 5 个 256 拍窗（1280 拍 = 64 ms）无故障；
    - 约每 35–50 ms 来一次的 `460–722 mA` 电荷泵尖峰反复置位 `fault_seen = true` 并清空 5 窗一致环；而 `100–399 mA` 的中等尖峰则直接混入 `sxx` 散度矩阵污染估计值，导致 3 秒内 `promo` 始终为 `0`。
- **正常干净窗口参考波形（无尖峰轮次 KCL RMS 从 `22.19 mA` 降至 `3.56 mA`）**：

![C2208 6.2V 25Hz 三相电流与 TLS KCL 残差实测对比图](assets/c2208_ol_25hz_6v2.png)

### 2. 问题的复现路径

1. **工程代码与构建**：
   - 仓库：`mit-motor`（基线 `985f342` 叠加 `hil-open-loop` 特性，未加 `tls.rs` 单拍离群点过滤前）；
   - 构建命令（在 `software/firmware` 下）：
     ```sh
     DEFMT_LOG=info cargo build --target thumbv7em-none-eabihf --release --features hil-open-loop --locked
     ```
2. **复现与观测细节**：
   - 使用 **STLink V3 + SEGGER RTT (`defmt-rtt`)** 观察 3 秒开环日志中的 `promo`、`g_ppm`、`spk_n`、`spk_max`；
   - 连续 10 次复位采集 SRAM2 黑匣子（`0x2001_4000`，3080 words），每次复位前先写 `0x20014000 = 0` 清除旧冻结魔数，再统计校准前后 KCL RMS、峰值及 `>20 mA` 帧数。

### 3. 正常的预期是什么？

- 6.2 V 旋转运行时，三相电流量纲满足基尔霍夫电流定律 $i_a + i_b + i_c = 0$，相对增益校正后 KCL RMS 应稳定在 `3.5–4.5 mA`，峰值 `< 20 mA`；
- 在线 `TlsGainGate` 能在 1 秒内通过 5 窗一致门与 holdout 门实现自动晋升（`promo >= 1`），实时收敛至 `[1.012, 1.026, 0.962]`，且真实单相故障（如 `-25%` 增益阶跃或持续异常）仍 100% 触发 `FaultSeparated`。

---

## 二、问题产生的可能原因分析

### 1. 初步 CheckList 确认

逐项排查软件低级缺陷与硬件基础条件：

- `0. 排除基础供电问题`：**已确认**。示波器 AC 耦合实测 3.3 V DCDC 纹波仅 ~2 mV；KA3005P 24.0 V 稳压输出 CV 正常；换掉外部 TL431 改片内 `VREFBUF 2.5 V` + 贴片 `1 µF + 100 nF` 后尖峰幅值（~714 mA）与频次完全不变。
- `1. 程序爆栈`：**已排除**。`cargo xtask stack` 实测 `TIM1_UP_TIM16` 最坏 `192 B <= 256 B`。
- `2. 过度优化`：**已排除**。黑匣子与 ADC 读出为纯整数原始码，前后拍连续平滑。
- `3. 死循环 / HardFault`：**已排除**。`isr_count = 60047/3s`、`isr_overruns = 0`。
- `4. 函数执行错误`：**已排除**。`adc_errors = 0`，`valid_mask = 0b111`，尖峰拍 `flags = 0x7`（三相窗口均有效）。
- `5. 指针为空`：**已排除**。Rust 安全引用，零空指针。
- `6. API 接口误用`：**已排除**。`TIM1_TRGO2` 硬件触发，`spk_cnt = 0x13b` 实证尖峰拍 `DIR = UP`、`TIM1.CNT = 315`（`1.85 µs`，正落低边窗正中）。
- `7. 代码未执行`：**已排除**。在 20 kHz ISR 内全量统计 60 000 拍 `kcl_lsb > 45`，并加 7 桶 `TlsGateStatus` 直方图定位每窗去向。
- `8. 线程饿死`：**已排除**。`calib_dropped = 0`，全部 60 000 拍均送达 `calib` 任务。
- `9. 线程异常退出`：**已排除**。`calib_steps ≈ isr_count`。
- `10. 互斥量/死锁`：**已排除**。无锁 SPSC 队列 + 仅在晋升瞬间短临界区授权。
- `11. 变量未赋初值`：**已排除**。编译期强制初始化。

### 2. 提出可能的原因

1. **猜想 C1（基准电源 `VREF+` 瞬态跌落）**：TL431 容性振荡或 `VREF+` 瞬态塌陷导致三路读数按比例同时放大。
2. **猜想 C2（`ADC2` 规则组 `VBUS` 16 拍慢扫碰撞 / `ADC` 时钟速率与异步域问题）**：规则组切换或异步 `42.5 MHz` 时钟在特定拍引发错采。
3. **猜想 C3（电机相电流 / SVPWM 扇区切换引起）**：仅在旋转有电流时出现，与换相死区或电角度有关。
4. **猜想 C4（`MP6540HA` 内部异步 `196 kHz` 电荷泵补电耦合）**：查 `docs/ref/MP6540H_MP6540HA_datasheet.txt`（p.7 L313、`fCP = 196 kHz`）与 `hardware/pcb/Netlist_Schematic14_1_2026-11-27.tel`（L99–114），QFN-26 封装上 `Pin 15=SOA`、`Pin 16=SOB`、`Pin 17=SOC` 紧邻 `Pin 18=GND`、`Pin 19=VCP (C12)`、`Pin 20=CP1 (C10)`、`Pin 21=CP2 (C10)`；当高边 MOSFET 开关消耗 `VCP` 电荷时，异步 `196 kHz` 电荷泵间歇性补电（`0 V ↔ 24 V ↔ 29.5 V`），翻转沿偶发撞入 20 kHz ADC 采样窗（占比 ~0.13%），直接向邻近 `SOx` 引脚注入正向共模脉冲。

---

## 三、设计实验，验证可能的原因和猜想

### 4 步控制变量剥离法（锁定到功率芯片内部功率级）

```mermaid
flowchart LR
    T0["S1: 拆TL431换VREFBUF + 查tick%16与dABC比例"] -->|"尖峰仍在, mod16随机, 低码相跳更大\n排除C1与VBUS慢扫"| T1["S2: ADC降速10.625MHz & 同步HCLK/4"]
    T1 -->|"尖峰仍在 (60~79次/2.8s)\n排除C2"| T2["S3: 0V零矢量静止 (MOE=1, 0A电流)"]
    T2 -->|"仍有33次/+305 LSB!\n排除C3电机电流"| T3["S4: MOE=0 (nSLEEP=1, 六管全关)"]
    T3 -->|"骤降至1次/+71 LSB"| T4["S5: nSLEEP=0 (MP6540HA休眠)"]
    T4 -->|"60000拍0次/0 LSB\n耦合源在芯片内部功率级\n(nSLEEP 同时停 sense amp，不能单指电荷泵)"| FIX["方案: TlsGainGate累加前加单拍共模/KCL离群过滤\n+ 200ns死区(DTG=34)"]
```

### 技术修复方案（[tls.rs](../../software/algorithms/src/motor/service_gate/tls.rs) + [config_hw.rs](../../software/contracts/src/motor/config_hw.rs)）

1. **在 `TlsGainGate::step()` 进入 256 拍 `i64` 散度矩阵累加前增加单拍共模 / KCL 离群点过滤**：
   - 利用 KCL 物理不变量：平衡三相电流（含单相 `-25%` / `+9.5%` 增益阶跃故障）的导数和为零，绝不可能三相同号齐跳，且单相阶跃必然伴随另一相强反向斜率；
   - **前置硬闸**：单拍任一相码跳变 `> TLS_MAX_STEP_CODE (1024 LSB)` 直接 `FaultSeparated`（丢帧/换相/接错判据，不是正常纹波）。
   - **拦截条件**：
     - 首拍无前值：`|r| > 40 LSB` 且 `|r| / Σ|d| > 20%`；
     - 有前值：三相同号共模齐跳（`da, db, dc` 全 `> +6` 或全 `< -6`），或非对称共模 KCL 突跳（`|Δr| > 24 LSB` 且至少两相超过 `±6`、三相均不强烈反向，判据为 `da, db, dc > -8` / `< +8`）。
   - **严格 Fail-Closed 策略**：
     - 孤立 1 拍跳过当拍并**冻结 `prev_code`**，不污染 `sxx`、不清 5 窗一致环；
     - 连续 `≥ 2` 拍三相同号共模或单窗离群拍数 `> 6`（`> 2.3%`）**立刻升级为 `FaultSeparated` 清环**；
     - 连续 `≥ 2` 拍的非同号跳变（真实单相增益阶跃）放行进入窗口，由既有窗口 KCL / 限速闸门精确判别 `FaultSeparated` 或 `RateLimited`。
2. **配合调优死区时间 `500 ns → 200 ns`（`DTG = 34`）**：
   - MP6540HA 24 V 下实算 `t_rise ≈ 73 ns`、`t_fall ≈ 75 ns` 且内置 `H/H → Hi-Z` 硬件互锁；在 `HR-302`（`200–500 ns`）内取 `200 ns`，将低速死区压降从 `240 mV` 降至 `96 mV`（`-60%`），显著提升在线晋升率。
3. **终版 PCB 硬件整改项**：
   - 紧贴 `MP6540HA` 引脚布置 `C10 (CP1–CP2, 100 nF)` 与 `C12 (VCP–VIN, 1 µF)` 最小回流环，并用 `GND` 包地隔离 `Pin 15–17 (SOA/SOB/SOC)` 与 `Pin 19–21 (VCP/CP1/CP2)`，必要时在 `SOx` 后端增加截止频率 > 500 kHz 的小型 RC 抗混叠滤波。

---

## 四、验证实验

### 第一次实验（证伪 C1 与 `VBUS` 16 拍慢扫：片内 VREFBUF 10 轮连采 + 逐拍取证）

1. **实验序号**
   - 第 1 次实验
   - 实验时间：2026-12-06 22:18–22:22
2. **实验环境**
   - **2.1 测试环境**：STM32G474RB + MP6540HA + C2208（无磁铁），已拆 TL431/磁珠/飞线、启用片内 `VREFBUF 2.5 V`（`0x19`）；KA3005P `24.0 V / 0.500 A`；STLink V3。
   - **2.2 相关文档**：RM0440 §23.4；`hardware/pcb/Netlist_Schematic14_1_2026-11-27.tel`。
3. **实验步骤**
   1. 上电 24 V，运行 17 行最小验证脚本 `verify_vrefbuf.py` 连续 10 轮复位抓取 6.2 V / 25 Hz 1024 帧黑匣子；
   2. 运行 `diag_spikes.py` 打印每个 `>20 mA` 尖峰帧的 `tick % 16`、`dABC` 与前后邻拍；
   3. 测试完立刻断电。
4. **实验结果**
   - **4.1 结果输出**：
     - 8/10 轮仍出现 1–5 帧 `461–714 mA` 单拍正尖峰（干净轮 `run 7`：`rms_cal = 3.80 mA, max = 18.2 mA`）；
     - 尖峰 `tick % 16` 随机分布（`4, 6, 7, 8, 13, 14`），且 **码值最低的相反而跳得最大**（如 `code=[2040, 2225, 1842]` 时 `dABC=[+76.5, +84.0, +90.5]`），不符合纯 `VREF+` 按比例缩放模型。
   - **4.2 实验分析**：
     1. 相比 TL431 方案已彻底移除外部基准与飞线；
     2. 尖峰幅值与频次完全不变；
     3. **证伪 C1（TL431/VREF+ 比例跌落）与 `VBUS` 16 拍慢扫** → 设计第 2 次实验检验 ADC 时钟速率与同步模式（C2）。

---

### 第二次实验（证伪 C2：ADC 降速 `10.625 MHz` 与同步 `HCLK/4` 对照）

1. **实验序号**
   - 第 2 次实验
   - 实验时间：2026-12-06 23:45–23:47
2. **实验环境**
   - **2.1 测试环境**：同第 1 次实验；在 `hil-open-loop` ISR 内加入全 56 000 拍（2.8 s）尖峰计数器 `spk_n`、`spk_max` 及首拍 `TIM1.CNT/DIR` 锁存 `spk_cnt`。
   - **2.2 相关文档**：RM0440 §21.8.2。
3. **实验步骤**
   1. 分别编译烧录 `10.625 MHz` 异步（`PRESC=/4`）与 `42.5 MHz` 同步（`CKMODE=11`）两版固件，各上电跑 3 秒捕获 RTT 摘要后断电。
4. **实验结果**
   - **4.1 结果输出**：
     - `10.625 MHz` 异步：`spk_n = 79`（~28 Hz），`spk_max = 321 LSB (~722 mA)`，`spk_cnt = 0x13b`（`DIR=UP, CNT=315`）；
     - `42.5 MHz` 同步：`spk_n = 60`（~21 Hz），`spk_max = 316 LSB (~711 mA)`，`spk_cnt = 0x13e`（`DIR=UP, CNT=318`）。
   - **4.2 实验分析**：
     1. 改变了 ADC 速率（4×）与同步/异步时钟模式；
     2. 两种配置下均稳定存在 60–79 次 ~710 mA 尖峰，且 `TIM1.CNT ≈ 315` 确认采样时序完全正常；
     3. **证伪 C2（ADC 时钟与定时触发错误）** → 设计第 3 次实验做功率级三阶剥离（`0 V 静止` → `MOE=0` → `nSLEEP=0`）。

---

### 第三次实验（证实 C4：三阶功率级剥离锁死 MP6540HA 异步电荷泵）

1. **实验序号**
   - 第 3 次实验
   - 实验时间：2026-12-06 23:47–23:50
2. **实验环境**
   - **2.1 测试环境**：同前硬件与 `10.625 MHz` ADC；依次配置三种功率级状态各跑 60 000 拍（3 秒）：① `MOE=1, 0 V` 零矢量（0 A 电机电流）；② `MOE=0, nSLEEP=1`（六管全关、仅电荷泵空载维持）；③ `MOE=0, nSLEEP=0`（MP6540HA 休眠、电荷泵全停）。
   - **2.2 相关文档**：`docs/ref/MP6540H_MP6540HA_datasheet.txt`（p.3 引脚图、p.7 `fCP = 196 kHz`、p.12 `nSLEEP Operation`）。
3. **实验步骤**
   1. 依次烧录三种工况，每次均由 KA3005P 上电 24 V、采集 3 秒 RTT 统计 `spk_n` / `spk_max` 后立即断电。
4. **实验结果**
   - **4.1 结果输出（四阶实测阶梯：`spk_n` / `spk_max` 为 `FACT`，电荷泵/开关状态列为机理推断）**：

     | 功率级工况 | 20 kHz MOSFET 开关 | MP6540HA 电荷泵 | `spk_n`（3 秒） | `spk_max` |
     |---|---|---|---:|---:|
     | **`nSLEEP=0, MOE=0`** | OFF | **OFF（休眠）** | **`0`** | **`0 LSB`** |
     | **`nSLEEP=1, MOE=0`** | OFF | 空载极低频补电 | **`1`** | `+71 LSB` (~160 mA) |
     | **`nSLEEP=1, MOE=1, 0 V`** | ON（0 A 电流） | 给高边栅极补电 | **`33`** (~12 Hz) | `+305 LSB` (~686 mA) |
     | **`nSLEEP=1, MOE=1, 6.2 V`** | ON（0.55 A 旋转） | 满载补电 | **`60–79`** (~21–28 Hz) | `+316..321 LSB` (~722 mA) |

   - **4.2 实验分析**：
     1. 从旋转切到 `0 V` 零电流静止仍有 33 次 `+305 LSB` 尖峰 → **彻底证伪 C3（电机电流/扇区问题）**；
     2. 关断 `MOE=0`（保持 `nSLEEP=1`）仍残留 1 次 `+71 LSB`，**拉低 `nSLEEP=0` 后 60 000 拍彻底归零（0 次、0 LSB）** → 耦合源锁定在 MP6540HA 芯片内部功率级（C4 方向）。**归因边界**：手册 `nSLEEP Operation` 明确 `nSLEEP=0` 时 "all internal circuits are disabled"，同一步也关停了 `SOx` 电流检测放大器，因此该步不能单独把因果归给 `196 kHz` 电荷泵；支持「电荷泵/内部开关节点」的直接证据是 `MOE=0 / nSLEEP=1`（输出 Hi-Z、sense amp 仍工作）残留 1 次 `+71 LSB`，以及 `MOE=1 / 0 V` 的 33 次 `+305 LSB`。要单独隔离电荷泵，需在 `nSLEEP=1` 下另行扰动 `CP1/CP2/VCP`。
     3. 耦合源范围已锁定到芯片内部功率级；设计第 4 次实验验证软件单拍离群点过滤 + `200 ns` 死区对在线 TLS 晋升的闭环效果。

---

### 第四次实验（软件修复闭环：单拍共模/KCL 离群过滤 + `200 ns` 死区实板在线晋升）

1. **实验序号**
   - 第 4 次实验
   - 实验时间：2026-12-07 00:11–00:17
2. **实验环境**
   - **2.1 测试环境**：STM32G474RB + MP6540HA + C2208；合并提交 `bf0a03e`（[tls.rs](../../software/algorithms/src/motor/service_gate/tls.rs) 单拍共模/KCL 离群点过滤 + [config_hw.rs](../../software/contracts/src/motor/config_hw.rs) `PWM_DEADTIME_NS = 200` / `DTG = 34` + `10.625 MHz` ADC + `10 ms VRR` 稳态等待）；KA3005P `24.0 V / 0.500 A`；STLink V3。
   - **2.2 相关文档**：[docs/FOC_CONTRACT.md](../FOC_CONTRACT.md)；`docs/ref/MP6540H_MP6540HA_datasheet.txt`（p.6 `0.33 / 0.32 V/ns`、p.12 Table 2 `H/H → Hi-Z`）。
3. **实验步骤**
   1. 先在 host 跑全量 `cargo test --workspace`（含新增 3 个冲激/噪声风暴单测）；
   2. 在 `78.125 Hz / 6.2 V`（256 拍 = 1 整电周期）下连续 3 次启动实测 `promo`、`FLT`、`g_ppm` 与 KA3005P 24 V 母线电流（核验零直通）；
   3. 补测 `25 Hz / 6.2 V` 冷启动首拍 `zero_cal`；
   4. 运行正式 `cargo xtask bench --enable-zero` 与全量 `cargo xtask verify`（含 `H3 tier` 与 GitHub Actions CI）。
4. **实验结果**
   - **4.1 结果输出（`PASS`）**：
     - **Host 单测**：`algorithms` 77/77 全绿，全 workspace（含 `sim-replay` 46 个测试与 `deadtime_and_tls_ablation_do_not_fight`）+ `xtask` 52 + `e2e` 8 全绿；
     - **实板连续 3 轮在线晋升（`dtg = 34 / 200 ns`）**：
       - 第 1 轮：`zero_cal n=4096 fault=0`，**`promo = 124`**，`g = [1.0118, 1.0266, 0.9616]`，旋转母线 `24.0 V / 0.128 A` (CV，零直通)；
       - 第 2 轮：`zero_cal n=4096 fault=0`，**`promo = 174`**（79% 窗晋升），`FLT = 3`（vs 53 次电荷泵尖峰），`g = [1.0121, 1.0265, 0.9614]`；
       - 第 3 轮：`zero_cal n=4096 fault=0`，**`promo = 170`**，**`FLT = 0`**（vs 49 次电荷泵尖峰），`g = [1.0120, 1.0262, 0.9617]`；
       - 跨 3 轮重复性 **`±0.0002`（±200 ppm）**，`trips = 0`，`adc_errors = 0`，`isr_max = 3901 < 4250`。
     - **正式回执与 CI**：`cargo xtask bench --enable-zero` `PASS`（`elf = fe232d3671a5fb70`，`isr_max = 2417`，`zero_chk d_milli = [357, 368, 638]`），PR `#8` GitHub Actions `check` 全绿并已合入 `main`（`9815f53`）。
   - **4.2 实验分析**：
     1. 相比修改前（`promo = 0`，尖峰每 ~40 ms 炸毁 5 窗一致环），软件单拍共模/KCL 离群过滤将 `FLT` 压至 `0–3`；**归因边界**：离群过滤与 `200 ns` 死区同在 `bf0a03e` 一次合入，未做单变量拆分，`78.125 Hz` 晋升数从约 `110` 升至 `124–174` 只能记作两者叠加效果，不是死区单独贡献；
     2. **附带发现**：`25 Hz` 下 256 拍仅覆盖 `115°`（0.32 电周期），属低速窗角覆盖几何限制而非电荷泵故障；
     3. **问题已在原型板闭环解决**；终版 PCB 改板时按第三节落位 `VCP/CP1/CP2` 与 `SOx` 物理隔离即可消除硬件耦合源。

---

## Reference

- [software/algorithms/src/motor/service_gate/tls.rs](../../software/algorithms/src/motor/service_gate/tls.rs)（`TlsGainGate` 单拍共模 / KCL 离群点过滤与 3 个新增单测）
- [software/algorithms/src/motor/config_policy.rs](../../software/algorithms/src/motor/config_policy.rs)（TLS 五层闸门冻结门限）
- [software/contracts/src/motor/config_hw.rs](../../software/contracts/src/motor/config_hw.rs) 与 [software/bsp/src/motor/bus_pwm.rs](../../software/bsp/src/motor/bus_pwm.rs)（`PWM_DEADTIME_NS = 200` / `DTG = 34`）
- MP6540H / MP6540HA Datasheet Rev 1.0（本地文件 `docs/ref/MP6540H_MP6540HA_datasheet.txt` p.3 引脚图、p.6 开关压摆率、p.7 `fCP = 196 kHz`、p.12 Table 2）
- 原理图网表（本地文件 `hardware/pcb/Netlist_Schematic14_1_2026-11-27.tel` L99–114）
- PR `#8`（`https://github.com/K12231217/mit-motor/pull/8`，合并提交 `9815f53`）
