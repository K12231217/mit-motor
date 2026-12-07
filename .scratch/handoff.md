# STATE — handoff

> 活跃 Thread 上限 3 个；关闭的 Thread 只进 commit message，不留在本文件。
> 上位：`AGENTS.md`（RULES）、`docs/INDEX.md`（SPEC）。

## 1. 活跃 Thread

| ID | 模式 | 目标 | 冻结/基线 | 状态 |
|---|---|---|---|---|
| T-016 | A | 编码器 bring-up：SPI1 软件片选 + 两片 MT6701 原始帧（无磁铁、无电机） | T-012 关闭后 | **HIL PASS（SPI/CRC）**：两片各 8/8 帧 CRC 通过；SPI Mode 1 实测（Mode 0/2/3 全 0）；T_PwrUp 后需等 ≥32 ms 再读；`mag=10`（弱场 + 失锁位），无磁铁角度无意义；角度/零位/跳变待装磁铁 |
| T-017 | B | A 相前端异常 / 零位标定 | T-015 HIL 后 | **已闭环（2026-12-07，PR #8 / `9815f53`）**：根因 = `42.5 MHz` 下三路 ADC 并行转换相互干扰（单路隔离全干净）+ MP6540HA 内部功率级共模尖峰污染 TLS；修复 = 片内 VREFBUF 2.5 V + ADC `PRESC=/4`（10.625 MHz）/`SMP=24.5 cyc` + `VRR` 后 10 ms 稳态 + `ADCAL→ADEN` 4 周期护栏 + TLS 单拍共模/KCL 离群过滤 + 死区 200 ns（`DTG=34`）；实板 `bench --enable-zero` `pass=true`（回执 `elf=fe232d3671a5fb70`、`zero_chk d_milli=[357,368,638]`、`isr_max=2417`、`adc_errors=0`），连续 3 轮在线晋升 `promo=124–174`、`FLT=0–3`。证据 `docs/kb/{adc-2048-code-pileup,mp6540ha-charge-pump-cm-spike}.md`。**未闭环物理项**：D2（BAT54S）未回焊、`2040–2047` 全量程码密度/DNL 未斜坡验证、大电流 3–5 A 死区开关沿未示波器实测 |

已关闭：T-014（trace 基础设施 HIL PASS，2026-12-01 物理 TP1/TP2/PB6/PB7 已人测）、
T-015（20 kHz current task HIL PASS；死区物理开关沿按 ADR-20 仍待示波器复核）。

## 2. 当前工作区

- 代码已按用途分组：`software/{contracts,algorithms,bsp,firmware,xtask}`；硬件资料 `hardware/pcb/`。
- 最新网表：`hardware/pcb/Netlist_Schematic14_1_2026-11-27.tel`（以此为准）；台架实板贴装 **STM32G474RBT3**（与 RBT6 同晶圆双 bank 128 KB）+ 双 MT6701，未装磁铁、未接电机，§3 全部 HIL 记录均在该实板上测得。
- T-012 的代码/文档改动与目录重排同批提交；`main` 仍只读回、不 `enable`。
- T-010（远端）已并入：载波保持 20 kHz，`SinCos`/`PiOutput`/`1/vbus` 缓存等 P0/P1 优化保留。
- 引脚/测试点只查 `docs/hardware-requirements.md` §3.1 / §4.3 / §5；不复制到别处。
- 架构降熵治理：`docs/architecture/governance.md` 记有轮次 1–13 的熵源、方案、反证与验证；门禁现覆盖 firmware / 根 / xtask / bsp 四个 workspace，`cargo xtask test` 含检查器自测。
- T-014 环：2048×16 B = 32 KiB `.bss`；512 预 + 1536 后触发；stride=1 → 102.4 ms，stride=10 → 1.024 s（见 `docs/instrumentation.md` §4.2）。
- **台架供电陷阱（2026-12-05 实测，已闭环）**：KA3005P 输出 OFF（VM=0）时 MCU 仍在运行；万用表实测
  J-Link 接时 `3V3=3.07 V/TP1=1.248 V`，拔 J-Link USB 后 `3V3=0 V/TP1=0.007 V` ⇒ **逻辑 3V3 由探针供给**。
  PSU OFF 时 `VBUS=2.564 V`，推断为 3V3 经 U7 buck 体二极管反灌，MP6540 处于 UVLO。
  **"关电源"不等于板子断电；台架断电必须拔探针。**
- A 相专题证据（**已由 PR #8 闭环，见 T-017**）：`.scratch/a-channel-vm-finding.md`（VM=0 → A/B/C 恒 2048；VM=24 V → 多电平）。
- extreme 两条线的交付物已收口到 main：`.scratch/extreme/*.md`、`.scratch/patches/{P1-ckmode-sync,P2-dual-rank-pb0}.patch`
  （两者 `git apply --check` 均通过，未落盘）、`.scratch/extreme/ckmode_compare.py`；源 worktree 为 `K12231217/extreme-{adc,timing}`。
- 2026-12-04/05 提交：`f9317fa` 黑匣子导出器、`be11b0a` 零矢量保持、`352fcac` 黑匣子/零矢量门禁、`d3a86f2` Trace 后重标零位、`d7ca02d` 跳闸 PB7 标记。
  最近完整门禁：`cargo xtask verify` 17/17 PASS；`hil-bench` safe-off/enable-zero 均 `pass=true`。

## 3. HIL

HIL: PASS 2026-11-27 T-012 clock/PWM 安全关断态（无电机、电源 OVP 开、未 `enable`）

- 探针：J-Link V9.8 PLUS；`probe-rs download --verify` 成功；reset 后 RTT：
  - `clock=ok (HSE 16M / PLL 170M)`；RCC 日志 `sys=170 MHz`、`adc=42.5 MHz`。
  - `owner=ok (Board moved into Local)`。
  - `pwm=ok arr=4250 dtg=85 moe=false aoe=false bke=false nfault=false`。
- 未做：`enable` 后的 20 kHz/500 ns 波形、死区 LA、T-013 ADC/OPAMP。
- 已知坑：`embassy-stm32 0.1.0` 的 `ADC1::frequency()` 在 `adc12sel=PLL1_P` 时 `unwrap` 了
  `pll1_p`（RCC 日志为 `None`）；T-012 已移除 ADC 采样，T-013 必须绕过/修正。

HIL: PASS 2026-11-27 T-014 pre/post ring + stride（物理波形未测）

- RTT：`dwt=ok cycles=73`；`trace=freeze dac1=2048 dac2=4095`；`trace=ok dac1=2048 dac2=0`。
- `recorder pre=512 post=1536 len=2048 total=3584 trigger=true locked=true stride=1 rearm=true`；
  `stride=10` 同样 `pre=512 post=1536 len=2048`。自检先写满 2048 帧再触发，导出首帧 `k=1536`，证明覆盖最旧帧。
- 时间戳：TIM5 1 MHz；DWT 修前 `cycles=0`，补 `DCB::enable_trace()` 后 73。
- 未测：PB6/PB7 边沿、PA4/PA5 实际电压（示波器 192.168.1.77:5025 不可达）；真实 20 kHz 写者/2 kHz 运行时序。
- 已裁决：保留 2048×16 B；stride=1 抓瞬态，stride=10 抓慢速收敛（1.024 s）。
- T-015：ADC 根因是 PAC `adc_v4` 的 `RES` 编码与 G474 不一致（`TWELVEBIT` 实际 10 bit）；`wake` 等待从 1 ms 放宽到 10 ms 后 nFAULT 稳定。

HIL: PASS 2026-11-27 T-015 20 kHz current task（ADC/rate）

- `current errors=0 isr_cycles=1952 isr_count=20013 recorder pre=512 post=1536 len=2048 total=3536 locked=true`。
- `adc0 n=32 a=2037.7 b=2038.3 c=2038.8`；`r_lsb≈-1`；`nFAULT=false`、`n_sleep=true`、`MOE=false`。
- ADC 根因：PAC `adc_v4` 的 `RES` 编码与 G474 不一致；`Res::TWELVEBIT` 写成了 10 bit，
  raw 509 是 1.247 V 的 10-bit 码。按 `CFGR[4:3]=00` 后恢复 12 bit。
- `Pwm::wake()` nSLEEP 等待改为 10 ms，`nFAULT` 不再偶发低。
- 已测：TP1=1.2623 V；`cargo xtask dac 2 4095` 静态保持时 TP2=2.496 V（DAC2/DOR2=4095）。
- 已测：`hil --boot-freeze` 先给 1 s 高；boot 结束后约 100 ms 又出现 76.8 ms 自动触发高脉冲，二者均约 2.49 V。
- 已实现并 HIL 通过：ADC1/2/3 注入组 + TIM1_TRGO2 + 三路 JDR1。
- HIL：`adc0 a/b/c≈2039`、`isr_count=20004/s`、`isr_cycles≈2005`、`errors=0`；注入组必须 `JQDIS=1` 且 `JADSTART=1`（RM0440 §21.4.15/§21.4.18）。
- **HIL PASS（enable-zero）**：`moe=true`、`aoe=false`、`bke=false`、`nfault=false`、`isr_count=20004/s`、`errors=0`、`adc0≈2048`；
- **HIL PASS（低边窗口判据）**：`--enable-zero` 时 `DATA`/`trigger=true`，普通 `hil`（MOE=0）时 `recorder trigger=false`；判据由 TIM1 `MOE=1 + CC1NE/2NE/3NE=1` 实时产生。低边同时导通按互补 PWM 默认，不测门极波形；只用 TP1/TP2/PB6/PB7。
- 复位启动：最早期把 PB7 拉高作“已进 init”标记；`Trace` 提前初始化；`Pwm::wake` 的 nFAULT 等待从 10 ms 放宽到 100 ms；时钟校验重试 10×10 ms；wake/ADC/零位/门控失败时 TP2+PB7 常高作故障码。
- 手动复位“全无输出”已定位：`probe-rs`/GDB 留下的 `DEMCR.VC_CORERESET=1` 把核停在 `Reset`（PC 0x080001d8，DHCSR C_HALT=1）；NRST 仍为 3.3 V，但固件没执行。清除 DEMCR bit0 或断电重上电后恢复；不是芯片卡死。

HIL: PASS 2026-11-28 T-015 复跑（无电机，`cargo xtask hil`，J-Link `1366:0105:000602712682`）

- `clock=ok (HSE 16M / PLL 170M)`；`adc=ok`；`opamp en/into/vm` 全 true。
- `adc0 n=32 a=2038.9 b=2039.6 c=2039.1`；`pwm=ok arr=4250 dtg=85 moe=false aoe=false bke=false nfault=false n_sleep=true`。
- 1 s 汇总：`current errors=0 isr_cycles=692 isr_count=20004 recorder … trigger=false locked=false`（MOE=0 不触发，符合窗口判据）。
- 未测：PB6/PB7 边沿、DAC 实际电压（无示波器读数）。

HIL: PASS 2026-11-28 T-015 零矢量使能复跑（无电机，`cargo xtask hil --enable-zero`）

- `hil=enable-zero moe=1`；`pwm=ok arr=4250 dtg=85 moe=true aoe=false bke=false nfault=false`。
- 1 s 汇总：`isr_cycles=1789 isr_count=20003`（< 25 µs 预算）；`recorder pre=512 post=1536 len=2048 total=3536 trigger=true locked=true stride=1`。
- DATA 帧：`ia/ib/ic≈2039`（零位 2039），`r_lsb ∈ {-1,0,1}`，`flags=0`。
- 未测：六路门极/死区物理波形、电机负载。

HIL: PASS 2026-11-28 T-016 编码器 SPI bring-up（两片 MT6701 已焊、无磁铁、无电机）

- `cargo xtask hil`：`enc id=1 spi_ok=8/8 crc_ok=8/8 last=0x8682b6 ang=8608 mag=10`；`enc id=2 … 0x88be9d ang=8751 mag=10`。
- 模式扫描（同一固件逐模式 8 帧）：Mode 0/2/3 均 `crc_ok=0/8`，**Mode 1 两片均 8/8**；已按实测锁定 `MODE_1`（手册 Figure-24 的"空闲 CLK 高"表述与本板不符）。
- 复位后 60 µs 读会全错（`crc_ok=0/8`），等 35 ms（T_PwrUp 上限 32 ms）后正常 ⇒ 上电等待是必要条件。
- `mag=10`：`Mg[1:0]=2`（磁场过弱）、`Mg[3]=1`（失锁/超速位，手册语义不确定）；无磁铁时角度不可用。
- 未做：磁铁装配后的角度线性/零位/跳变、双编码器切换时序、20 kHz 任务内读取（SPI1 目前 init 用完即释放）。

HIL: PASS 2026-11-28 T-016 编码器状态机（`cargo xtask hil --encoder-fsm`，无磁铁/电机）

- 真实帧：`enc-fsm live-maglock tag=3 fault=2`（`Mg[3]=1` → 连续 2 帧锁存 `MagLock`）。
- 弱场：19 帧 `MagWarn` → 第 20 帧 `Rejected(MagStuck)` → 第 21 帧锁存；全部与策略一致。
- 跳变：`+40 LSB` 首帧 `Rejected(Jump)`、次帧锁存；`reset()` 后立即接受。
- 全 0 护栏：从 16383 回绕后 7 帧 0 通过、第 8 帧 `ZeroFrame`、第 9 帧锁存。
- 角度：1010 counts → `mrad=387`（2π·1010/16384），误差 < 0.1 mrad。
- 汇总：`enc-fsm pass`（12/12 判据）。

HIL: PASS 2026-11-28 保护/默认态快照（`--safety`）

- 初始化后：`safety-off moe=false aoe=false bke=false ccer=0x0 off=true nsleep=false nfault=false`。
- `wake()` 用时 10 ms（轮询粒度），`safety-wake moe=false ccer=0x0 off=true nsleep=true nfault=false`。
- PB6 在唤醒窗口内保持高，LA 可直接量 PC7(nSLEEP)→PC8(nFAULT) 的先后与窗口关系。

HIL: BLOCKED 2026-11-28 DAC→三路 ADC 斜坡（HR-804，`--dac-ramp`）

- `dac-ramp code=512 … spread=7 follow=false`；`code=3584 … follow=false`；三路始终 ≈2039。
- 判定：**J_SYNC 跳线未装**（PA4 未进电流采样输入），不是固件缺陷；装好后重跑 `cargo xtask hil --dac-ramp`。

HIL: PASS 2026-11-28 软件 OVP（D2 拆除后，12/24/27.5 V 三档）

- 新增：ADC2 注入 rank2 采 PB11/`ADC2_IN14`，`adc0 ... vbus=… mv=…` 每轮启动打印。
- 实测矛盾：母线 0 V（电源 OUT0）→ `vbus=3918~3920`（≈2.39 V）；12 V → `4095` 饱和。
  按网表 100 kΩ/8.06 kΩ 分压，12 V 应约 `1466` 码。两者不符。
- 2026-11-28 万用表（电源 OUT0）：VBUS=2.503 V、PB11=2.366 V ⇒ 实测比值 **0.945**，
  而网表分压应为 **0.0746**。结论：板上 `VBUS_ADC` 的实际分压与网表不符（近似直通），
  12 V 时会直冲 PB11 依赖 D2 钳位。
- 根因（2026-11-28）：**D2（BAT54S 钳位）装反/极性错**——3V3 经其内部二极管正偏灌入节点
  （压差 0.744 V @0.3 mA）。拆掉 D2 后 PB11=0.20 V @VBUS 2.5 V，与分压一致。
- 复测（D2 已拆、OVP 打开）：12 V→`vbus=1459`（11.94 V）；24 V→`2927`（23.95 V）；
  27.5 V→`3357`（27.47 V）且 `ovp=TRIP`。`tools/ovp_check.py --expect-trip` 全过。
- 待做（硬件）：D2 按 BAT54S 正确极性回装（pin3=VBUS_ADC、pin1=GND、pin2=3V3），
  回装前该节点无 ESD/过压钳位。
- 处理：`config_policy::VBUS_OVP_ENABLED = false`，OVP 默认关闭，避免 24 V 正常母线被误切；
  `ovp=0` 已复测。台架脚本 `tools/ovp_check.py` 默认只校验电压读数，不升到 27.5 V。
- 待确认（人 + 万用表）：PB11 对地电压在 0/12 V 时各是多少；R15（应为 100 kΩ）与
  R23（应为 8.06 kΩ）是否按 Schematic14_1 装配；板上实际是否为该版网表。

HIL: PASS 2026-11-28 标定档案读取与 A/B 选择（`--calib-test`）

- 首次：两槽空（`a=false b=false`）；写入后 `a=true seq=1`；再复位 `b=true seq=2`；再复位读出 `seq=2`。
- 记录字段：`uid=400017-42535015`、`ovp_mv=27000`；48 B + CRC-32，`CalibRecord::decode` 拒绝错魔数/版本/CRC（host 测试）。
- 写路径已通：根因是**页擦除必须置 `FLASH_CR.BKER=1`（bit11）选 bank 2，PNB 是 bank 内页号（0…31）**；
  RM0440 Rev 9 p.135。另：擦除后立即回读会拿到旧数据，不能拿"立即回读"当擦除判据——已删掉该检查，
  改为写后回读校验（`write()` 的 Verify）。
- 连续 4 次复位：seq 4→5→6 递增，每次写另一槽并回读通过；两槽都有效时按 seq 选新。
- `cargo xtask hil`（不带 `--calib-test`）只读不写。

HIL: PASS 2026-12-01 DWT `LAST`/`MAX`/`OVERRUNS` 基线对账 + P0 `GainGate` 移出 20 kHz ISR（无电机，J-Link `1366:0105:000602712682`，STM32G474RBT3）

- **改动前基线（`GainGate::step` 在 20 kHz ISR 内，仅加 DWT `LAST`/`MAX`/`OVERRUNS`）**：
  - `cargo xtask stack`：**FAIL**（最坏累计栈深 `600 B > 256 B`：`TIM1_UP_TIM16` 104 B → `GainGate::step` 472 B → `GainAccum::pred_pp` 24 B）；`audit` 可达 13 符号。
  - MOE=0（ELF sha256 `45077c766ec995f7`）：`errors=0 isr_last=1431 isr_max=1431 isr_overruns=0 isr_budget=4250 isr_count=20013`（8.42 µs）。
  - MOE=1 `--enable-zero`（ELF sha256 `47ad4704643dfe37`）：`errors=0 isr_last=2276 isr_max=3469 isr_overruns=0 isr_budget=4250 isr_count=20013`（`LAST` 13.39 µs / `MAX` **20.41 µs**，说明此前 11.5 µs vs 1789 cycles 差异源于仅采样单拍 `LAST` 且不含 200 拍 `commit_group` 尖峰与双注入 rank ADC2 采样）。
- **改动后 P0（`GainGate` 移入 `calib` @2，20 kHz ISR 经 64 槽 SPSC `CALIB_QUEUE` 投递）**：
  - `cargo xtask audit`：**PASS**（ELF sha256 `43566d2e135e7ade`，`TIM1_UP_TIM16` 可达符号 `13 → 3`，零 `core::fmt`/`defmt`/`__rust_alloc`/软浮点 `__aeabi_`/panic）。
  - `cargo xtask stack`：**PASS**（ELF sha256 `2b79dfd39b1caa55`，最坏累计栈深 `600 B → 88 B <= 256 B`：`TIM1_UP_TIM16` 64 B + `Adc::take_sample` 24 B）。
  - MOE=0（ELF sha256 `43566d2e135e7ade`）：`errors=0 isr_last=951 isr_max=1424 isr_overruns=0 isr_budget=4250 isr_count=20013 calib_steps=19993 calib_dropped=0`。
  - MOE=1 `--enable-zero`（ELF sha256 `96962e08870c3069`）：`errors=0 isr_last=1704 isr_max=1830 isr_overruns=0 isr_budget=4250 isr_count=20013 calib_steps=19997 calib_dropped=0 recorder pre=512 post=1536 len=2048 total=3536 trigger=true locked=true stride=1`（`isr_max` 从 3469 降至 **1830 cycles = 10.76 µs**，降幅 **47.2%**，含 FPU 惰性压栈）。
- 未测：装磁铁/接电机真实激励下的 `commit_group` 完整矩阵求逆与长期队列峰值、六路门极/死区物理波形。

HIL: PASS 2026-12-01 `cargo xtask hil-bench` 自动化 DWT JSON 传感器（无电机，J-Link `1366:0105:000602712682`，STM32G474RBT3）

- `hil-bench`（safe-off，ELF sha256 `402232a8e2f8b3e6`）：`pass=true`、`adc_errors=0`、`isr_last=1315`、`isr_max=1316`、`isr_overruns=0`、`isr_budget=4250`、`isr_count=20013`、`calib_steps=19993`、`calib_dropped=0`、`ovp=0`。
- `hil-bench --enable-zero`（ELF sha256 `c220762685d05f24`）：`pass=true`、`adc_errors=0`、`isr_last=1770`、`isr_max=1899`、`isr_overruns=0`、`isr_count=20013`、`calib_steps=19997`、`calib_dropped=0`；`recorder trigger=true locked=true`。
- 本轮镜像含 `service_calib::program` 的 `chunks_exact(8)` → `as_chunks::<8>().0` 等价改写（Rust 1.100 clippy `chunks_exact_to_as_chunks`）；48 B 定长记录下迭代序列不变，修复前同工具链镜像为 `6c71ba602a614a44`。
- 同 ELF 静态对账：`audit` 可达 3 符号、无 `core::fmt`/`defmt`/`__rust_alloc`/`__aeabi_`；`stack` 最坏 88 B（≤256 B）；`size` `.text=30244 B`、镜像 33648 B。
- 边界：`foc-fast-core::FastLoop` 尚未接入 firmware ISR；本轮 HIL 只证明现有 20 kHz 路径无回归，快环 300k f64 Oracle 仍是 host 证据（`cargo test -p foc-fast-core`：38 passed）。

HIL: PASS 2026-12-01 TP2/PB7 冻结诊断（`hil-bench`，无电机，J-Link `1366:0105:000602712682`）

- monitor 新增字段：`win/trig_att/trig_ok/frz/unfrz/frz_tick/unfrz_tick/frz_span_us/frz_dac2/frz_pb7/unfrz_dac2/unfrz_pb7`；DAC2 读 `DOR`、PB7 读 `ODR`，只在冻结/解冻各回读一次。
- safe-off（ELF `f79c21b239acebc5`）：`win=0 trig_att=0 trig_ok=0 frz=0 unfrz=0` ⇒ MOE=0 时低边窗口判据不满足，TP2/PB7 从不翻转（与万用表观测一致）。
- `--enable-zero`（ELF `082956a4d1d850ff`）：`win=20013 trig_att=1 trig_ok=1 frz=1 unfrz=1 frz_tick=2032 unfrz_tick=3567 frz_span_us=76750 frz_dac2=4095 frz_pb7=1 unfrz_dac2=0 unfrz_pb7=0` ⇒ DAC1_OUT2 `DOR` 4095→0、PB7 `ODR` 1→0，冻结窗 76.75 ms。
- 结论：TP2 跳变存在且只在 MOE=1 时出现；76.8 ms 脉冲用万用表/自动触发容易错过，物理抓取用 `--enable-zero` + TP2 上升沿单次触发，或 `--boot-freeze` 的 1 s 保持。
- 复位“假死”根因：probe-rs 退出后留下 `DEMCR.VC_CORERESET=1`（实测 `0x01000401`），手动复位把核停在 Reset。`hil`/`hil-bench` 现在给 probe-rs 传 `--no-catch-reset`，从源头不再设置该位；实测跑完 `DEMCR=0x01000400`、`DHCSR C_HALT=0`，复位键可用。`cargo xtask recover [--no-reset]` 仅用于旧会话/其他工具留下的位。
- `hil` 改为“等 1 s 汇总行 → 再采 `--secs`（默认 2 s）→ 自动退出”，不再需要 Ctrl-C；避免固定从 spawn 计时把 probe-rs 杀在烧录中途（会留下半截镜像/停核）。
- 静态对账：`audit` 可达 5 符号（新增 `Trace::dac_codes`/`freeze_level`），无禁止符号；`stack` 96 B ≤256 B；镜像 34,096 B（52.0%）。

HIL: PASS 2026-12-01 物理 TP1/TP2/PB6/PB7 波形（人测示波器，`hil --enable-zero`，无电机）

- PB6 高电平 **9.65 µs**（170 MHz 下 ≈1640 cycles，落在同轮 DWT `isr_last=1411`/`isr_max=1792` 之间，预算 25 µs）。
- TP1 = **1.25 V**（0 A 标称 `2048/4095 × 2.5 V = 1.250 V`）。
- PB7 与 TP2 上升沿相差 **≈1 µs**：PB7 先到；TP2 是 DAC 模拟输出，DS Table 74 满量程建立时间 max 1.7 µs。冻结计时以 PB7 为准。
- 注意：safe-off（MOE=0）没有冻结事件，TP2 恒 0 V，属正常；静态验证用 `cargo xtask dac 2 4095`（`DOR2` 回读 `0x0FFF` → 2.49 V），动态用 `--enable-zero` 或 `--boot-freeze`（1 s 高）。

HIL: PASS 2026-12-01 DAC HFSEL 修正（RM0440 Rev 9 Table 191，`hil-bench` safe-off，无电机）

- 根因：embassy-stm32 0.1.0 的双通道 `Dac::new` 不调用 `set_hfsel`（单通道构造才会），PCLK1=170 MHz 时 `DAC_MCR.HFSEL` 仍为 `0b00`。
- 修正：`Trace::init` 在双通道构造后按 `SYS_CLK_HZ` 写 `HFSEL=0b10`；实测 `MCR(0x5000083C)=0x00008000`，`hil-bench` safe-off pass（ELF `63a1655ba3415271`）。
- 人测 A/B：`HFSEL=0b10` 与 `0b00` 两种设置下 `dac 2 4095` 的 TP2 均为 **2.49 V** ⇒ HFSEL 只约束 DOR 更新率，不影响模拟输出；`--boot-freeze` 下 TP2/PB7 两路 **1 s** 脉冲均已在示波器抓到。
- 边界：HFSEL 只约束 DOR 更新率（≤7 AHB cycles），不改变模拟建立时间；TP2 沿是否变化仍待人复测。

HIL: PASS/OPEN 2026-12-04～05 T-017 A 相零偏（裸板无电机，J-Link V9.70，`bench --enable-zero`）

- `FACT`：PSU 输出 OFF 时 A/B/C 曾恒 2048；PSU 输出 ON（VM=24 V）出现 2031/2035/2048 多电平。
  **真断电 10 min 40 s（ST-Link 实测 Target 0.003 V）→ 18:04 上电复现**：3.4 s 时 A=2035 主导、P(2048)=0.03，
  27.5 s 0.13、102.5 s 0.28、152.5 s 0.41、302.5 s 0.50，B/C 全程 2048.0；与 12-04 `warm_10`（321 s，0.48）重合。
  ⇒ 状态锚定 **VM 使能**，上电后数分钟单调向 2048 收敛；VM UVLO 时 A 恒 2048。17:46 半程实验的"推翻"解读作废。
- `FACT`：**A 并不收敛到 2048**。同一上电会话 18:13–18:44 长尾采样稳态为 2048≈60%/2035≈25%/2031≈5%/2037≈3%，
  均值 ≈2043（−5 LSB）；B/C 始终 2048.0。⇒ A 通道有持续的离散零流偏置，非一次性瞬态。
  注意 `hla_swd` 每点 dump ~40 s、halt 期间 tick 停走，3.1 表的时间轴是累计运行时间而非墙钟。
- `FACT`：PSU OFF 时 MCU 未断电（SWD `VTarget=3.287 V`，黑匣子 tick 1766.69→1771.70 s 连续），
  逻辑 3V3 由探针侧供电 ⇒ 此前"断电冷却"实验无效，MCU 从未冷却。
- `FACT`：VM 使能后同一会话内 P(2048) 随时刻上升（`cold_0` 0.01 → `cold_1..5` 0.17–0.21 → `warm_1` 0.34 → `warm_10` 0.48），
  但 `cold2` 重新使能后 180 s 在 0.11–0.37 抖动、无单调收敛；温度未直接测量。
- `FACT`：`CKMODE` 00↔11 的 A/B/A 对照改变 A 分布（mean 2037.07→2032.47、P(2048) 0.157→0.030，回退即恢复）；
  `SMP` 92.5→24.5 cycles 不改变 A 形态。该结论在未控制 VM/温度前不得单独定性。
- 证据：`.scratch/a-channel-vm-finding.md`；原始 `.scratch/hil/{cold2_*,pwr_a,pwr_b,cold_*,warm_*,dec_*,decay_*,boot_*}.bin` 与 `.scratch/hil/csv/`。
- 待做（见文件 §3）：3V3 供电通路确认、VM 冷/热 0–20 s 采样、PB0 有地线示波器、VM 掉电瞬间抓 PB0。

HIL: PASS 2026-12-07 T-017 闭环（PR #8，`bench --enable-zero`，裸板无电机）

- 回执 `.scratch/hil/bench-receipt.json`：`git_head=bf0a03e`、`mode=enable-zero`、`elf_sha256=fe232d3671a5fb70`、`pass=true`、`zero_vector_ccr=[2125,2125,2125]`、`zero_chk n=20006 d_milli=[357,368,638]`、`isr_max=2417 <= 4250`、`isr_overruns=0`、`adc_errors=0`、`ovp=0`。
- KB 归档实测（`docs/kb/`，bench.log 未入库）：`zero_cal n=4096 fault=0`；连续 3 轮在线晋升 `promo=124/174/170`、`FLT=0–3`（对应 49–53 次电荷泵尖峰）、`g≈[1.012,1.026,0.962]`；`trips=0`。
- **未闭环物理项**：D2（BAT54S）未回焊；`2040–2047` 全量程码密度/DNL 未做精密斜坡验证；大电流 3–5 A 开关沿/死区未示波器实测。

## 4. 待裁决（人）

- nSLEEP 唤醒时间缺 MP6540HA 手册确认（现实现：`wake` ≤100 ms 轮询 nFAULT，`enable` 另等 1 ms；多次 HIL 未见抖动）。
- T-013 的 A/C 映射由 HR §3.1 固定（本文件不复写引脚），不作为 HIL 项。
- **T-017 A 相零偏**：原“使能态 A 比 B/C 低 −13 LSB、随 VM 漂移”的待裁决项不再阻断——逐相零位分别标定（64 B 档案 `offset_enable_lsb` / `offset_safe_off_lsb` 各 `[i16; 3]`），`zero_chk` 实测 A/B/C 相对在用零位的残差 `d_milli=[357,368,638]`（< 1 LSB）；PR #8 后未单独重测 A 相对 B/C 的绝对偏置，若后续判定需要再补。历史证据见 `.scratch/a-channel-vm-finding.md`。
- ~~3V3 供电通路待确认~~ 已闭环（2026-12-05）：逻辑 3V3 由探针供给，拔探针才真正断电；PSU OFF 时 VM≈2.56 V 反灌。
- ~~有温度参照的冷/热实验~~ 不再单独追：2048 堆码已由 PR #8（VREFBUF 2.5 V + 10.625 MHz + 10 ms VRR）闭环；温度对残余码密度的二阶影响未实测，随 `2040–2047` 码密度/斜坡验证一并处理。
- 已裁决 2026-12-05：跳闸单帧深跌落（`A=25`）暂不追，用户怀疑与断电/VM 瞬态有关；`d7ca02d` 的 PB7 跳闸标记保留备用。
- 已裁决 2026-11-28（死区于 2026-12-07 按 ADR-20 更新为 200 ns）：硬件过压 break（只做软件 OVP）、死区（不做 LA 实测；现 `DTG=34` / 200 ns，大电流开关沿仍待示波器复核）、NTC（不装）→ INDEX §3 ADR-18/19/20；标定档案 `CalibRecord` 48 B 布局、CRC-32、seq A/B 选新与 bank 2 擦写 → `protocol_calib` / `service_calib`（轮次 20 HIL 通过）。
