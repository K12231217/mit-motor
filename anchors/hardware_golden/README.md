# Top Iron Plate：只读硅片黄金轨迹（Hardware Golden Traces）

本目录是「底部守恒律 — 中部可进化仿真器 — 顶部硅片黄金轨迹」架构的**顶部锚点**。

它只保存**真实硬件采集**的 12 B 原始帧与绑定元数据，用来回答一个机械问题：
当前中部仿真器与真实硅片之间的残差，是否已经小到可以判定 `MODEL_SUFFICIENT`，
还是必须升级模型（`UPGRADE_MODEL_REQUIRED`）。

## 1. 只读铁律

- 本目录由**人类 Owner** 追加，Agent 只读。Agent 不得写入、覆盖、重排或删除任何轨迹。
- 只有真实硬件采集可以标 `SILICON_VERIFIED`。合成测试数据、台架脚本输出、仿真回放，
  一律不得伪装成硅片数据。
- `sha256` 把清单条目与 CSV 的**精确字节**绑定。文件一旦被改写，哈希必然失配，
  `xtask hygiene` 的 H8b 会机械拒绝。
- `PENDING_SILICON` 表示真实采集文件已存在、但尚未完成人工验收；它**不允许**用占位路径或缺失文件占坑。
  任何已登记条目都必须指向一个真实存在的 CSV，H8b 会逐字节复核哈希。

## 2. 清单根结构（`MANIFEST.json`）

```json
{
  "version": 1,
  "description": "Read-only silicon golden traces (Top Iron Plate). Only real hardware captures may carry status SILICON_VERIFIED; never forge or overwrite.",
  "traces": []
}
```

`traces` 为空是当前唯一诚实的初始状态：**尚未采集任何硅片轨迹**。

## 3. 每条轨迹的字段契约

| 字段 | 类型 | 约束与含义 |
| --- | --- | --- |
| `id` | string | 唯一且稳定，例如 `bench-idle-noise-01`、`bench-openloop-120rpm-01` |
| `file` | string | 相对本目录的路径，例如 `traces/bench-idle-noise-01.csv`；禁止绝对路径 |
| `sha256` | string | 该 CSV 精确字节的 SHA-256，64 个**小写**十六进制字符 |
| `kind` | string | `idle_noise` / `rotating_foc` / `scope_window` |
| `status` | string | `SILICON_VERIFIED` / `PENDING_SILICON` |
| `board_rev` | string | 板卡版本，例如 `STM32G474RBT3-MP6540HA-rev1` |
| `elf_sha256` | string | Release ELF 的 SHA-256 前 16 个**小写**十六进制字符 |
| `motor_mounted` | bool | 裸板空载采集为 `false`；装电机/磁钢后为 `true` |
| `vbus_v` | number | 实测母线电压，单位 V，必须为正 |
| `operating_point` | object | 见下表 |
| `residual_budget` | object | 见下表 |
| `notes` | string | 采集条件：电源限压限流、探头接法、环境、异常现象 |

`operating_point`：

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `mech_rpm` | number | 机械转速；静止采集为 `0.0` |
| `id_ref_a` | number | d 轴电流给定，单位 A |
| `iq_ref_a` | number | q 轴电流给定（旋转工况的相电流幅值），单位 A |
| `enable_tls` | bool | 采集时 TLS 是否使能 |

`residual_budget`：

| 字段 | 典型值 | 含义 |
| --- | --- | --- |
| `target_signal_a` | `0.018` | 目标信号尺度，18 mA |
| `max_noise_std_rel_err` | `0.20` | 每相噪声标准差相对误差上限 |
| `max_current_rms_err_a` | `0.0045` | 每相电流 RMS 与 KCL 残差上限，4.5 mA |
| `max_h2_err_a` | `0.0045` | 基波/2 次/6 次谐波幅值误差上限，4.5 mA |
| `max_window_ratio_err` | `0.05` | 3-of-3 采样窗占比差上限 |

已验收条目的完整形状：

```json
{
  "id": "bench-idle-noise-01",
  "file": "traces/bench-idle-noise-01.csv",
  "sha256": "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef",
  "kind": "idle_noise",
  "status": "SILICON_VERIFIED",
  "board_rev": "STM32G474RBT3-MP6540HA-rev1",
  "elf_sha256": "0123456789abcdef",
  "motor_mounted": false,
  "vbus_v": 24.0,
  "operating_point": {
    "mech_rpm": 0.0,
    "id_ref_a": 0.0,
    "iq_ref_a": 0.0,
    "enable_tls": false
  },
  "residual_budget": {
    "target_signal_a": 0.018,
    "max_noise_std_rel_err": 0.2,
    "max_current_rms_err_a": 0.0045,
    "max_h2_err_a": 0.0045,
    "max_window_ratio_err": 0.05
  },
  "notes": "Bare board, motor unplugged, KA3005P manual 24.0 V / 0.5 A limit, zero vector held."
}
```

## 4. 采集 CSV 格式

两种工况共用同一个 5 列核心契约，正是 `RawTraceFrame` 的 12 B 小端布局：

```text
tick,code_a,code_b,code_c,flags
0,2048,2049,2047,7
1,2047,2048,2050,7
```

| 列 | 类型 | 含义 |
| --- | --- | --- |
| `tick` | u32 | 20 kHz PWM 周期单调拍号 |
| `code_a` | u16 | A 相 12 bit ADC 原始码 |
| `code_b` | u16 | B 相 12 bit ADC 原始码 |
| `code_c` | u16 | C 相 12 bit ADC 原始码 |
| `flags` | u16 | bit0/1/2 = A/B/C 采样窗，bit3 = 贴轨，bit4 = 重建，bit5 = 跳闸，bit6 = 录波冻结 |

表头可省略；`#` 开头的行视为注释。核心 5 列之后允许追加扩展列，
解析器会忽略它们，因此旋转工况可以在 `flags` 后附带转速、角度或温度，而不破坏重放。

### `idle_noise`（今天即可采，裸板，不需要电机）

- 5 列核心格式，`flags` 恒为 `0b111`（三相采样窗有效）。
- 电机不接线；固件保持零电流向量。
- 清单必须记录实测 `vbus_v`、`board_rev` 与 Release ELF 的 `elf_sha256`。
- 这是检验「仿真器噪声底」的第一道门：硬件约 3 mA 噪声若被仿真器缩成 0.01 mA，
  相对误差会直接触发 `NOISE_FLOOR_MISMATCH`。

### `rotating_foc`（装好电机/磁钢后）

- 仍是 5 列核心格式；工况由清单的 `operating_point` 描述。
- 扩展列只能追加在 `flags` 之后，绝不可插入核心 5 列之间。
- 相电流幅值取 `iq_ref_a`（`id_ref_a = 0` 时），电频率由极对数换算：
  `f_e = mech_rpm / 60 * 14`。

## 5. Sim-to-Real 系统辨识闭环

先看清单：

```sh
cargo run -p sim-replay --example sim_to_real_eval -- --manifest anchors/hardware_golden/MANIFEST.json
```

`traces` 为空时输出诚实状态并退 0：

```text
PENDING_SILICON: 0 verified hardware traces registered; run bare-board idle capture first
```

采集到文件后，可直接评估任意一条 CSV（参考仿真器由 `sim_replay::run_closed_loop`
驱动生产快环：`ClosedLoopConfig` + `SpeedMode::FixedMechRpm`，含 24 V 母线、20 kHz、
500 ns 死区、260 ns 前端与可配置高斯噪声；不再使用开环波形生成）：

```sh
cargo run -p sim-replay --example sim_to_real_eval -- \
  --mode idle --csv anchors/hardware_golden/traces/bench-idle-noise-01.csv --sigma-a 0.003

cargo run -p sim-replay --example sim_to_real_eval -- \
  --mode rotating --csv anchors/hardware_golden/traces/bench-openloop-120rpm-01.csv \
  --rpm 120 --iq 0.7 --sigma-a 0.003
```

输出包含逐相统计表、KCL 残差、3-of-3 窗占比与最终裁决：

- `MODEL_SUFFICIENT`：全部残差都在预算内，中部仿真器可以继续用于该工况。
- `UPGRADE_MODEL_REQUIRED`：列出每一个越界物理维度。

维度与判据：

| 维度 | 触发条件 |
| --- | --- |
| `NOISE_FLOOR_MISMATCH` | 每相噪声标准差相对误差超过 `max_noise_std_rel_err` |
| `OFFSET_BIAS_MISMATCH` | 每相平均码偏移超过 `max_current_rms_err_a / amps_per_lsb` |
| `HARMONIC_MISMATCH` | 基波、2 次或 6 次 Hann 窗 DFT 幅值误差超过 `max_h2_err_a` |
| `WINDOW_RATIO_MISMATCH` | 3-of-3 采样窗占比差超过 `max_window_ratio_err` |
| `RMS_RESIDUAL_EXCEEDED` | 每相电流 RMS 差超过 `max_current_rms_err_a` |
| `KCL_RESIDUAL_EXCEEDED` | `(a+b+c)` 原始码和的 RMS 差超过 `max_current_rms_err_a` |
| `RAIL_CLIP_COUNT_MISMATCH` | 贴轨帧数不一致（仅空载噪声模式） |

RMS 与谱幅值都对起始相位不敏感，因此轻微相移不会造成误报警；
真正的增益失配、丢窗、噪声底错误会各自落到对应的物理维度。

## 6. 第一份裸板 `idle_noise` 硅片快照采集步骤

以下由人类 Owner 执行。Agent 不得碰实板，也不得代替 Owner 填写 `SILICON_VERIFIED`。

1. **确认硬件状态**：裸板，电机与磁钢均未安装，三相输出悬空；用万用表确认 24 V
   输入没有短路。
2. **手动上电**：KA3005P 由人手设置 `24.0 V`，限流先设 `0.5 A`，确认极性后开输出；
   记录实测母线电压与限流值。
3. **构建并烧录 Release 固件**：运行 `cargo xtask rel`，再用 J-Link / probe-rs 烧录；
   从 `.scratch/hil/bench-receipt.json`（或已入库的 `governance/bench-receipt.json`）
   取 `elf_sha256` 的 16 位前缀。
4. **保持零电流向量**：通过 `cargo xtask bench --enable-zero` 的安全模式或等效的
   HIL 手动流程让固件保持零电流，确认三相采样窗均为有效。
5. **导出黑匣子原始帧**：用项目现有的 SRAM2 黑匣子 dump 流程读出 1024 帧 × 12 B，
   按小端 `tick(u32) / code_a(u16) / code_b(u16) / code_c(u16) / flags(u16)` 解码，
   写成 5 列 CSV。若尚无导出脚本，先补齐导出脚本再采集，不要手工编造数据。
6. **计算哈希**：对 CSV 精确字节计算 SHA-256，例如 Git Bash 下 `sha256sum <file>`；
   必须得到 64 位小写十六进制。
7. **登记清单**：CSV 文件必须先落盘，再把它与 `file`、`sha256`、`elf_sha256`、`vbus_v`、`notes`
   一起写成 `status: "PENDING_SILICON"` 提交；完成复核后，在同一个提交里改为
   `status: "SILICON_VERIFIED"`。不要先登记空路径再补文件。
8. **机械复核**：运行 `cargo xtask hygiene`。H8b 会重算 CSV 哈希；任何不匹配都会让
   门禁失败，禁止用修改哈希来「修绿」。
9. **跑评估**：运行第 5 节的 `--manifest` 与 `--mode idle` 命令，把
   `MODEL_SUFFICIENT` 或 `UPGRADE_MODEL_REQUIRED` 的完整输出贴进台架记录。

## 7. 边界

- 本目录不产生、不修改仿真器模型；它只提供只读真值和残差裁决。
- 评估器不替代真机闭环验收；它只回答「当前模型在已采集工况上是否够用」。
- 未采集的工况不得登记；不得用合成数据填坑，也不得把 `PENDING_SILICON` 当成占位符。
