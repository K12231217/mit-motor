# mit-motor

[![License: MIT OR Apache-2.0](https://img.shields.io/badge/License-MIT%20OR%20Apache--2.0-blue.svg)](software/firmware/Cargo.toml)
[![CI](https://github.com/K12231217/mit-motor/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/K12231217/mit-motor/actions/workflows/ci.yml)
![MCU: STM32G474](https://img.shields.io/badge/MCU-STM32G474-informational.svg)
![Rust: no_std](https://img.shields.io/badge/Rust-no__std-orange.svg)

基于 STM32G474 与 MP6540HA 的 `no_std` Rust 单关节 FOC 电机控制固件。

固件包含 20 kHz 电流环、在线低边采样自校准、独立故障安全内核与 Classic CAN 接口。架构设计与模块划分见 [docs/software-architecture.md](docs/software-architecture.md)。

## 支持硬件

- **主控 MCU**：STM32G474（STM32G474RBT6，Cortex-M4F 170 MHz）
- **功率驱动**：MP6540HA（三相独立高/低边输入，低边比例电流采样）
- **位置编码器**：MT6701（SPI 接口，14-bit 绝对角度与 CRC-6 校验）
- **CAN 收发器**：SIT3051TK（Classic CAN 1 Mbit/s）
- **适配电机**：WK4310H（目标关节电机）/ C2208（台架调试电机）

器件参数与电气约束定义在 [software/contracts/src/motor/config_hw.rs](software/contracts/src/motor/config_hw.rs)，外设初始化与板级配置位于 [software/bsp/src/](software/bsp/src)。

## 环境准备

工具链与目标组件由 [rust-toolchain.toml](rust-toolchain.toml) 指定（`thumbv7em-none-eabihf` 目标及 `rustfmt`、`clippy`、`llvm-tools` 组件），烧录与 RTT 调试使用 `probe-rs`。

### Windows

1. 安装 [rustup](https://rustup.rs/)（仓库默认固定 `x86_64-pc-windows-gnu` 工具链，无需安装 VS Build Tools；首次执行 `cargo` 会按 [rust-toolchain.toml](rust-toolchain.toml) 自动同步工具链与组件）。
2. 安装 ST-Link 驱动（STSW-LINK009 或 WinUSB）以及 `probe-rs`：

```powershell
rustup target add thumbv7em-none-eabihf
rustup component add rustfmt clippy llvm-tools
cargo install probe-rs-tools --locked
```

### Linux / macOS

1. 安装 `rustup`、`thumbv7em-none-eabihf` 目标、`llvm-tools` 与 `probe-rs`。由于 [rust-toolchain.toml](rust-toolchain.toml) 固定了 Windows GNU 宿主，需通过 `RUSTUP_TOOLCHAIN` 指定本机工具链：

```bash
export RUSTUP_TOOLCHAIN=stable
rustup target add thumbv7em-none-eabihf
rustup component add rustfmt clippy llvm-tools
cargo install probe-rs-tools --locked
```

2. Linux 下使用 ST-Link 需配置 `udev` 规则以允许普通用户访问 USB 调试探针（参见 [probe-rs Probe Setup](https://probe.rs/docs/getting-started/probe-setup/)），然后重载规则：

```bash
sudo udevadm control --reload-rules && sudo udevadm trigger
```

## 编译与检查

拉取代码并使用统一构建入口 `cargo xtask` 执行编译与检查：

```bash
git clone https://github.com/K12231217/mit-motor.git
cd mit-motor

cargo xtask rel       # 编译 Release 固件
cargo xtask test      # 运行主机侧单元测试与仿真测试
cargo xtask verify    # 运行完整无硬件检查与静态验证
cargo xtask size      # 查看 Release 固件 Flash 与 CCM-SRAM 占用
```

在 Linux / macOS 上可在命令前加上 `RUSTUP_TOOLCHAIN=stable`（栈深检查需使用 nightly 工具链）。查看全部子命令可运行 `cargo xtask help`。

固件默认构型（`default = []`）上电保持安全关断态，不驱动功率桥；台架测试用 feature（`hil-enable-zero`、`hil-open-loop`、`hil-calib-rww`）定义在 [software/firmware/Cargo.toml](software/firmware/Cargo.toml)。

## 烧录与台架调试

使用 ST-Link 通过 SWD 连接目标板（目标芯片 `STM32G474RB`，配置位于 [software/firmware/.cargo/config.toml](software/firmware/.cargo/config.toml)）：

```bash
cargo xtask flash               # 编译、烧录 Release 固件并附着 RTT 日志
cargo xtask rtt                 # 不重新烧录，附着查看运行中的 RTT 输出
cargo xtask hil                 # 安全关断态烧录并抓取 1 s 遥测摘要
cargo xtask hil --enable-zero   # 无电机零矢量使能态抓取（需限流供电）
cargo xtask bench               # 受控安全态台架采样与边界检查
```

##### **[ 警告：未接入限流直流稳压电源前，严禁刷写或启用任何开桥测试；台架调测必须配置硬件过流限流、确认机械无干涉并保持可随时切断母线电源。 ]**

## 异常恢复

若出现 SWD 连接异常、复位捕获锁定或固件无法附着，先执行恢复命令清除复位捕获位并复位目标：

```bash
cargo xtask recover
```

如仍无法建立 SWD 通信，可按住目标板复位键（或拉高 BOOT0 后上电），以 under-reset 模式重新复位或整片擦除：

```bash
probe-rs reset --chip STM32G474RB --connect-under-reset
probe-rs erase --chip STM32G474RB --connect-under-reset
```

完成后重新执行 `cargo xtask flash` 即可。

## 仿真与上位机工具

- [software/sim-replay](software/sim-replay)：主机侧闭环仿真、回放与单元测试（`cargo test -p sim-replay`）。
- [simulation/matlab_current_loop/](simulation/matlab_current_loop/)：MATLAB/Simulink 20 kHz 电流环模型、带宽扫描脚本与台架实测对比。
- [tools/](tools/)：Classic CAN 联调上位机（`can_host.py`）、黑匣子日志导出（`blackbox_export.py`）与保护校验脚本。

## 文档

- [docs/software-architecture.md](docs/software-architecture.md)：软件架构、任务划分与模块注册表。
- [AGENTS.md](AGENTS.md)：仓库构建入口与协作约定。
- [docs/yagni-rule.md](docs/yagni-rule.md)：代码精简与设计约束。

## 许可证

本项目采用 `MIT OR Apache-2.0` 双许可证发布，详见 [software/firmware/Cargo.toml](software/firmware/Cargo.toml)。
