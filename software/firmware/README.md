# mit-motor firmware

RTIC 2.4 + `embassy-stm32` 固件入口（当前为无电机台架 bring-up 与诊断探针装配层；最终 `app` 分层见架构文档）。

## 唯一真源指针（本文件不复制数值、引脚或历史体积）

- 工程红线与门禁命令：[`../../AGENTS.md`](../../AGENTS.md)
- 器件/板卡事实与 ADR：[`../../docs/INDEX.md`](../../docs/INDEX.md)（网表标注 `STM32G474RBT6`，台架实焊同晶圆 `STM32G474RBT3`）
- 引脚与测试点：[`../../docs/hardware-requirements.md`](../../docs/hardware-requirements.md) §3.1 / §5
- 模块边界与注册表：[`../../docs/software-architecture.md`](../../docs/software-architecture.md)
- 活跃 Thread 与台架实测记录：[`../../.scratch/handoff.md`](../../.scratch/handoff.md)

## 常用入口（仓库根目录执行）

```sh
cargo xtask rel      # release 构建（--locked）
cargo xtask size     # 实测 .text/.rodata/.data/.bss 与 Flash 余量（PRE-09）
cargo xtask hil      # 构建 + probe-rs 烧录 + RTT 落盘 .scratch/hil/run.log
```
