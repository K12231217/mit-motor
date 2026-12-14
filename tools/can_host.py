#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# dependencies = ["python-can", "pyserial"]
# ///
"""Classic CAN 2.0A 关节联调上位机（ICD v2：1 Mbit/s，11-bit 标准帧，8 B）。

帧定义严格对齐 `software/contracts/src/joint/protocol_icd.rs`、
`protocol_faults.rs` 与 `protocol_types.rs`。

    uv run tools/can_host.py monitor --channel COM7 --csv run.csv
    uv run tools/can_host.py cmd run --confirm-run --iq-ma 300 --duration 2
    uv run tools/can_host.py step --confirm-run --iq-ma 500 --csv step.csv
    uv run tools/can_host.py --self-test

安全：`run`/`calibrate` 或非零电流必须显式 `--confirm-run`；任何发送会话结束
（含 Ctrl-C）都先连发 3 帧 `Standby`（0 mA，enable=0）再关闭总线。
"""

import argparse
import csv
import math
import struct
import sys
import time
from dataclasses import dataclass
from pathlib import Path

try:
    import can
except ImportError:
    can = None

ICD_VERSION = 2
CAN_ID_CMD_BASE, CAN_ID_FB_BASE, CAN_ID_FB_DIAG_BASE = 0x080, 0x100, 0x200
CMD_FLAG_ENABLE, CMD_FLAG_CLEAR_FAULT, CMD_FLAGS_RESERVED_MASK = 1, 2, 0xE0
MODE_NAMES = {0: "SelfTest", 1: "Standby", 2: "Calibrate", 3: "Run", 4: "Bench", 5: "Fault"}
FAULT_NAMES = {
    0: "None", 1: "OverVoltage", 2: "UnderVoltage", 3: "OverCurrent", 4: "OverTemp",
    5: "NfaultPin", 6: "EncoderCrc", 7: "ClockMismatch", 8: "AdcTimeout",
    9: "CalibLatched", 10: "CommTimeout", 11: "HardFault",
}
LSB_THETA_RAD = math.tau / 65_536.0
CSV_HEADER = ["t_s", "mode", "fault", "vbus_v", "isr_cycles",
              "iq_a", "theta_e_rad", "vel_rad_s", "state_hex"]


def pack_cmd(mode: int, flags: int = 0, seq: int = 0, aux: int = 0,
             id_ma: int = 0, iq_ma: int = 0) -> bytes:
    return struct.pack("<BBBBhh", (ICD_VERSION << 4) | (mode & 0x0F), flags & 0xFF,
                       seq & 0xFF, aux & 0xFF, id_ma, iq_ma)


@dataclass(frozen=True)
class Fb:
    theta_e_rad: float
    vel_rad_s: float
    iq_a: float
    state_lo: int
    mode: str
    fault: str


@dataclass(frozen=True)
class Diag:
    state: int
    vbus_v: float
    isr_cycles: int
    mode: str
    fault: str


def _status_names(state: int) -> tuple[str, str]:
    mode_bits = state & 0x0F
    if mode_bits not in MODE_NAMES or ((state >> 4) & 0x07) > 4:
        raise ValueError("状态字模式/标定位非法")
    fault_bits = (state >> 16) & 0xFF
    if fault_bits not in FAULT_NAMES:
        raise ValueError("状态字故障位非法")
    return MODE_NAMES[mode_bits], FAULT_NAMES[fault_bits]


def decode_fb(raw: bytes) -> Fb:
    if len(raw) != 8:
        raise ValueError("FB 必须 8 B")
    theta_e, vel_crad_s, iq_ma, state_lo, fault_code = struct.unpack("<HhhBB", raw)
    mode, _ = _status_names(state_lo)
    if fault_code not in FAULT_NAMES:
        raise ValueError(f"FB 故障码非法: {fault_code}")
    return Fb(theta_e * LSB_THETA_RAD, vel_crad_s * 0.01, iq_ma * 0.001,
              state_lo, mode, FAULT_NAMES[fault_code])


def decode_diag(raw: bytes) -> Diag:
    if len(raw) != 8:
        raise ValueError("FB_DIAG 必须 8 B")
    state, vbus_10mv, isr_cycles = struct.unpack("<IHH", raw)
    mode, fault = _status_names(state)
    return Diag(state, vbus_10mv * 0.01, isr_cycles, mode, fault)


def require_confirm(args: argparse.Namespace, action: str, id_ma: int, iq_ma: int) -> None:
    if (action in ("run", "calibrate") or id_ma or iq_ma) and not args.confirm_run:
        raise SystemExit(f"拒绝发送 {action}（id={id_ma} mA, iq={iq_ma} mA）："
                         "需要显式 --confirm-run")


def safe_stop(bus, node: int) -> None:
    for _ in range(3):
        bus.send(can.Message(arbitration_id=CAN_ID_CMD_BASE | node,
                             is_extended_id=False, data=pack_cmd(1)))
        time.sleep(0.01)


def stream(args: argparse.Namespace, target_fn, duration_s: float | None) -> None:
    if can is None:
        raise SystemExit("缺少 python-can：请用 `uv run tools/can_host.py ...` 或 pip install python-can")
    try:
        bus = can.Bus(interface=args.interface, channel=args.channel, bitrate=args.bitrate)
    except Exception as exc:  # noqa: BLE001 - 总线打开失败的唯一出口
        raise SystemExit(f"无法打开 CAN 总线 {args.interface}/{args.channel}: {exc}") from exc
    period = 1.0 / args.rate_hz
    start = time.monotonic()
    next_tx, seq, diag, fh, writer = start, 0, None, None, None
    if args.csv:
        Path(args.csv).parent.mkdir(parents=True, exist_ok=True)
        fh = open(args.csv, "w", newline="", encoding="utf-8")
        writer = csv.writer(fh)
        writer.writerow(CSV_HEADER)
    print(f"{'t_s':>8} {'mode':<9} {'fault':<13} {'vbus_V':>7} {'isr_cyc':>7} "
          f"{'iq_A':>7} {'theta_e':>8} {'vel_rad_s':>9}", flush=True)
    try:
        while duration_s is None or time.monotonic() - start < duration_s:
            now = time.monotonic()
            if now >= next_tx:
                if not args.passive:
                    mode, flags, id_ma, iq_ma = target_fn(now - start)
                    bus.send(can.Message(arbitration_id=CAN_ID_CMD_BASE | args.node,
                                         is_extended_id=False,
                                         data=pack_cmd(mode, flags, seq, 0, id_ma, iq_ma)))
                    seq = (seq + 1) & 0xFF
                next_tx += period
            msg = bus.recv(timeout=min(period * 0.5, 0.01))
            if msg is not None and msg.arbitration_id == CAN_ID_FB_BASE | args.node:
                fb = decode_fb(bytes(msg.data))
                t_s = time.monotonic() - start
                vbus = f"{diag.vbus_v:.2f}" if diag else "n/a"
                isr = str(diag.isr_cycles) if diag else "n/a"
                print(f"{t_s:8.3f} {fb.mode:<9} {fb.fault:<13} {vbus:>7} {isr:>7} "
                      f"{fb.iq_a:7.3f} {fb.theta_e_rad:8.4f} {fb.vel_rad_s:9.3f}",
                      flush=True)
                if writer is not None:
                    writer.writerow([
                        f"{t_s:.4f}", fb.mode, fb.fault, f"{diag.vbus_v:.2f}" if diag else "",
                        diag.isr_cycles if diag else "", f"{fb.iq_a:.4f}",
                        f"{fb.theta_e_rad:.6f}", f"{fb.vel_rad_s:.4f}",
                        f"0x{fb.state_lo:02X}",
                    ])
            elif msg is not None and msg.arbitration_id == CAN_ID_FB_DIAG_BASE | args.node:
                diag = decode_diag(bytes(msg.data))
    except KeyboardInterrupt:
        print("\n收到 Ctrl-C，开始安全停机", flush=True)
    finally:
        if fh is not None:
            fh.close()
        try:
            if not args.passive:
                safe_stop(bus, args.node)
        finally:
            bus.shutdown()


def run(args: argparse.Namespace) -> None:
    if args.command == "monitor":
        target, duration = (lambda _t: (1, 0, 0, 0)), args.duration
    elif args.command == "step":
        require_confirm(args, "run", 0, args.iq_ma)
        pre, hold = args.pre_ms / 1000.0, args.hold_ms / 1000.0
        duration = pre + hold + args.post_ms / 1000.0
        target = lambda t: (3, CMD_FLAG_ENABLE, 0,  # noqa: E731
                            args.iq_ma if pre <= t < pre + hold else 0)
    else:
        require_confirm(args, args.action, args.id_ma, args.iq_ma)
        duration = args.duration
        if args.action == "standby":
            target = lambda _t: (1, 0, 0, 0)  # noqa: E731
        elif args.action == "clear-fault":
            target = lambda _t: (1, CMD_FLAG_CLEAR_FAULT, 0, 0)  # noqa: E731
        elif args.action == "calibrate":
            target = lambda _t: (2, 0, 0, 0)  # noqa: E731
        else:
            target = lambda _t: (3, CMD_FLAG_ENABLE, args.id_ma, args.iq_ma)  # noqa: E731
    stream(args, target, duration)


def self_test() -> int:
    checks = 0

    def check(cond: bool, name: str) -> None:
        nonlocal checks
        if not cond:
            raise AssertionError(name)
        checks += 1

    check(pack_cmd(1) == bytes([0x21, 0, 0, 0, 0, 0, 0, 0]), "Standby 帧 = 21 00 ...")
    check(pack_cmd(3, CMD_FLAG_ENABLE, 7, 0, 0, 1500)
          == bytes([0x23, 0x01, 0x07, 0, 0, 0, 0xDC, 0x05]), "Run 帧字节序 <BBBBhh")
    ver_mode, flags, seq, _, id_ma, iq_ma = struct.unpack("<BBBBhh", pack_cmd(3, 1, 7, 0, -100, 250))
    check((ver_mode >> 4, ver_mode & 0x0F, flags, seq, id_ma, iq_ma)
          == (2, 3, 1, 7, -100, 250), "CMD 往返")

    fb = decode_fb(bytes([0, 0, 0, 0, 0, 0, 0x81, 0]))
    check((fb.state_lo, fb.mode, fb.fault) == (0x81, "Standby", "None"), "实板 FB 0x101 解码")
    fb = decode_fb(struct.pack("<HhhBB", 0x4000, -1234, 900, 0x43, 3))
    check(abs(fb.theta_e_rad - math.pi / 2) < 1e-9 and abs(fb.vel_rad_s + 12.34) < 1e-9
          and abs(fb.iq_a - 0.9) < 1e-9 and fb.fault == "OverCurrent", "FB θ/vel/iq/fault 定标")

    diag = decode_diag(bytes([0x81, 0, 0, 0, 0x60, 0x09, 0xE4, 0x04]))
    check((diag.vbus_v, diag.isr_cycles, diag.mode) == (24.0, 1252, "Standby"),
          "实板 FB_DIAG 0x201 解码")

    for action, id_ma, iq_ma in (("run", 0, 300), ("calibrate", 0, 0), ("standby", 0, -1)):
        try:
            require_confirm(argparse.Namespace(confirm_run=False), action, id_ma, iq_ma)
        except SystemExit:
            checks += 1
        else:
            raise AssertionError(f"未拦截 {action}/{id_ma}/{iq_ma}")
    require_confirm(argparse.Namespace(confirm_run=True), "run", 0, 300)
    require_confirm(argparse.Namespace(confirm_run=False), "standby", 0, 0)
    checks += 2

    print(f"SELF-TEST PASS: {checks} checks, ICD v2 8 B")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="ICD v2 Classic CAN 关节联调上位机")
    parser.add_argument("--node", type=int, default=1)
    parser.add_argument("--interface", default="slcan")
    parser.add_argument("--channel", default="COM7")
    parser.add_argument("--bitrate", type=int, default=1_000_000)
    parser.add_argument("--self-test", action="store_true", help="无硬件编解码自检")
    sub = parser.add_subparsers(dest="command")

    mon = sub.add_parser("monitor", help="Standby 心跳 + 合并解码反馈")
    mon.add_argument("--rate-hz", type=float, default=50.0)
    mon.add_argument("--duration", type=float, default=None)
    mon.add_argument("--csv")
    mon.add_argument("--passive", action="store_true", help="纯只读，不发任何帧")

    act = sub.add_parser("cmd", help="standby/clear-fault/calibrate/run")
    act.add_argument("action", choices=["standby", "clear-fault", "calibrate", "run"])
    act.add_argument("--id-ma", type=int, default=0)
    act.add_argument("--iq-ma", type=int, default=0)
    act.add_argument("--rate-hz", type=float, default=50.0)
    act.add_argument("--duration", type=float, default=1.0)
    act.add_argument("--csv")
    act.add_argument("--confirm-run", action="store_true")
    act.set_defaults(passive=False)

    stp = sub.add_parser("step", help="电流环阶跃：pre → hold → post 后安全停机")
    stp.add_argument("--iq-ma", type=int, required=True)
    stp.add_argument("--pre-ms", type=float, default=100.0)
    stp.add_argument("--hold-ms", type=float, default=300.0)
    stp.add_argument("--post-ms", type=float, default=200.0)
    stp.add_argument("--rate-hz", type=float, default=100.0)
    stp.add_argument("--csv")
    stp.add_argument("--confirm-run", action="store_true")
    stp.set_defaults(passive=False)
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.self_test:
        return self_test()
    if args.command is None:
        parser.error("缺少子命令：monitor | cmd | step（或 --self-test）")
    if not 1 <= args.node <= 127:
        parser.error("--node 必须在 1..127")
    if args.rate_hz <= 0:
        parser.error("--rate-hz 必须 > 0")
    run(args)
    return 0


if __name__ == "__main__":
    sys.exit(main())
