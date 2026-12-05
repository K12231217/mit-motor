#!/usr/bin/env python3
"""SRAM2 黑匣子 → 上锚 5 列 CSV 的受校验导出器。

上锚契约（`anchors/hardware_golden/README.md` §4/§6）要求导出的是
`RawTraceFrame` 12 B 原始字节，且不允许手工拼装。本脚本只做一件事：
把 `.uninit.blackbox` 段的**精确字节**读出来，校验头部与拍号连续性后写成
`tick,code_a,code_b,code_c,flags`，任一不变量被打破就拒绝出 CSV。

用法：

    # 1) 从探针读 12 KiB 段，再校验导出（默认走 OpenOCD，目标已上电）
    python tools/blackbox_export.py --elf software/firmware/target/thumbv7em-none-eabihf/release/main \\
        --read .scratch/hil/blackbox_raw.bin --out /tmp/idle.csv

    # 1b) 换 J-Link Commander 读（本机 V9.68 与该 J-Link OB 不兼容，仅保留备用）
    python tools/blackbox_export.py --engine jlink --elf ... --read ... --out ...

    # 2) 只校验已有的段镜像（不需要探针）
    python tools/blackbox_export.py --bin .scratch/hil/blackbox_raw.bin --out /tmp/idle.csv

    # 3) 无硬件自检：合成一个满环，验证布局识别/环形展开/CSV 往返
    python tools/blackbox_export.py --selftest

退出码：0 = 校验通过并已写出 CSV；1 = 数据不满足上锚不变量；2 = 环境/参数问题。
"""

from __future__ import annotations

import argparse
import glob
import os
import struct
import subprocess
import sys
import tempfile

FRAMES = 1024
SLOT_BYTES = 12
HEADER_BYTES = 32
SECTION = ".uninit.blackbox"
MAGIC = 0xB1AC_B0C2
DEFAULT_DEVICE = "STM32G474RB"


class ExportError(Exception):
    """数据或环境不满足导出前提。"""


def _u32(buf: bytes, off: int) -> int:
    return struct.unpack_from("<I", buf, off)[0]


def _u16(buf: bytes, off: int) -> int:
    return struct.unpack_from("<H", buf, off)[0]


def locate_layout(buf: bytes) -> tuple[str, int, int]:
    """返回 (layout, header_offset, slots_offset)。

    头部字段顺序以源码为准（magic, head, total, frozen, in_flight,
    fault_reason, header_crc, payload_crc）；历史脚本写出过 slots 在前、
    头部在末尾的镜像，这里显式区分，避免再次按错误基址解码。
    """
    expect = HEADER_BYTES + FRAMES * SLOT_BYTES
    if len(buf) != expect:
        raise ExportError(f"段长度 {len(buf)} != {expect}（32 B 头 + 1024×12 B 槽）")
    if _u32(buf, 0) == MAGIC:
        return "header-first", 0, HEADER_BYTES
    if _u32(buf, len(buf) - HEADER_BYTES) == MAGIC:
        return "slots-first", len(buf) - HEADER_BYTES, 0
    raise ExportError(
        f"两处都没有魔数 0x{MAGIC:08X}；镜像基址或长度不对，拒绝解码"
    )


def decode_ring(buf: bytes) -> tuple[dict, list[dict]]:
    layout, hdr, slots = locate_layout(buf)
    magic, head, total, frozen, in_flight, fault_reason, _hcrc, _pcrc = struct.unpack_from(
        "<8I", buf, hdr
    )
    if magic != MAGIC:
        raise ExportError("头部魔数不匹配")
    if frozen not in (0, 1, 2):
        raise ExportError(f"frozen={frozen} 不是 0/1/2 三态")
    if in_flight != 0:
        raise ExportError(
            f"in_flight={in_flight}：读段时 ISR 正在半写槽位，镜像撕裂，重新采集"
        )
    if head > total:
        raise ExportError(f"head={head} > total={total}，头部自相矛盾")

    written = min(total, FRAMES)
    first = (head - written) & (FRAMES - 1) if written else 0
    frames = []
    for i in range(written):
        idx = (first + i) & (FRAMES - 1)
        off = slots + idx * SLOT_BYTES
        tick = _u32(buf, off)
        w1 = _u32(buf, off + 4)
        w2 = _u32(buf, off + 8)
        codes = [w1 & 0xFFFF, (w1 >> 16) & 0xFFFF, w2 & 0xFFFF]
        flags = (w2 >> 16) & 0xFFFF
        for c in codes:
            if c > 0x0FFF:
                raise ExportError(f"槽 {idx} 的码值 {c} 超过 12 bit，槽位未对齐")
        frames.append({"tick": tick, "code": codes, "flags": flags})
    return {
        "layout": layout,
        "head": head,
        "total": total,
        "frozen": frozen,
        "fault_reason": fault_reason,
        "written": written,
    }, frames


def check_ticks(frames: list[dict]) -> list[tuple[int, int]]:
    """拍号必须严格递增；返回所有 >1 的跳变（调用方决定是否致命）。"""
    gaps = []
    for prev, cur in zip(frames, frames[1:]):
        if cur["tick"] <= prev["tick"]:
            raise ExportError(
                f"拍号非严格递增：{prev['tick']} → {cur['tick']}；环形展开仍有重复/回绕错位"
            )
        if cur["tick"] - prev["tick"] > 1:
            gaps.append((prev["tick"], cur["tick"]))
    return gaps


def write_csv(path: str, frames: list[dict]) -> None:
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="ascii", newline="\n") as f:
        f.write("tick,code_a,code_b,code_c,flags\n")
        for fr in frames:
            a, b, c = fr["code"]
            f.write(f"{fr['tick']},{a},{b},{c},{fr['flags']}\n")
    os.replace(tmp, path)


def find_readelf() -> str:
    for name in ("arm-none-eabi-readelf", "arm-none-eabi-readelf.exe"):
        for d in os.environ.get("PATH", "").split(os.pathsep):
            cand = os.path.join(d, name)
            if os.path.isfile(cand):
                return cand
    for base in (
        r"C:\Users\%s\AppData\Local\stm32cube\bundles\gnu-tools-for-stm32" % os.environ.get("USERNAME", ""),
    ):
        hits = glob.glob(os.path.join(base, "*", "bin", "arm-none-eabi-readelf.exe"))
        if hits:
            return hits[0]
    raise ExportError("找不到 arm-none-eabi-readelf；用 --readelf 指定")


def section_range(elf: str, readelf: str) -> tuple[int, int]:
    out = subprocess.run([readelf, "-S", "-W", elf], capture_output=True, text=True)
    if out.returncode != 0:
        raise ExportError(f"readelf 失败：{out.stderr.strip()}")
    for line in out.stdout.splitlines():
        parts = line.split()
        if SECTION in parts:
            i = parts.index(SECTION)
            try:
                return int(parts[i + 2], 16), int(parts[i + 4], 16)
            except (IndexError, ValueError):
                break
    raise ExportError(f"{elf} 里没有 {SECTION} 段")


def find_jlink() -> str:
    env = os.environ.get("JLINK_EXE")
    if env and os.path.isfile(env):
        return env
    hits = sorted(glob.glob(r"C:\Program Files\SEGGER\JLink*\JLink.exe"))
    if hits:
        return hits[-1]
    raise ExportError("找不到 JLink.exe；用 --jlink 指定或设置 JLINK_EXE")


def _dump_openocd(addr: int, size: int, dst: str, args) -> subprocess.CompletedProcess:
    exe = args.openocd or "openocd"
    cmd = [exe]
    if args.openocd_search:
        cmd += ["-s", args.openocd_search]
    cmd += [
        "-f", args.openocd_interface,
        "-c", f"transport select {args.transport}",
        "-c", f"adapter speed {args.speed_khz}",
        "-f", args.openocd_target,
        "-c", "init",
        "-c", "halt",
        "-c", f"dump_image {{{os.path.abspath(dst).replace(os.sep, '/')}}} 0x{addr:08X} 0x{size:0X}",
        "-c", "resume",
        "-c", "exit",
    ]
    return subprocess.run(cmd, capture_output=True, text=True)


def _dump_jlink(addr: int, size: int, dst: str, args) -> subprocess.CompletedProcess:
    exe = args.jlink or find_jlink()
    script = "\n".join(
        [
            "si SWD",
            f"speed {args.speed_khz}",
            "connect",
            "halt",
            f'savebin "{os.path.abspath(dst)}", 0x{addr:08X}, 0x{size:08X}',
            "go",
            "exit",
        ]
    )
    with tempfile.NamedTemporaryFile("w", suffix=".jlink", delete=False) as f:
        f.write(script)
        script_path = f.name
    try:
        return subprocess.run(
            [exe, "-NoGui", "1", "-ExitOnError", "1", "-AutoConnect", "0",
             "-CommanderScript", script_path],
            capture_output=True,
            text=True,
        )
    finally:
        os.unlink(script_path)


def read_section(elf: str, dst: str, args) -> None:
    readelf = args.readelf or find_readelf()
    addr, size = section_range(elf, readelf)
    if args.engine == "jlink":
        out = _dump_jlink(addr, size, dst, args)
    else:
        out = _dump_openocd(addr, size, dst, args)
    if out.returncode != 0 or not os.path.isfile(dst):
        tail = (out.stdout + out.stderr).strip().splitlines()[-8:]
        raise ExportError(f"{args.engine} 读取失败：\n" + "\n".join(tail))
    print(f"read  {elf}:{SECTION} @ 0x{addr:08X} +0x{size:05X} → {dst}")


def selftest() -> int:
    head = 3 * FRAMES + 7
    total = head
    buf = bytearray(HEADER_BYTES + FRAMES * SLOT_BYTES)
    struct.pack_into("<8I", buf, 0, MAGIC, head, total, 0, 0, 0, 0, 0)
    for i in range(FRAMES):
        idx = (head - FRAMES + i) & (FRAMES - 1)
        tick = total - FRAMES + i + 1
        struct.pack_into("<III", buf, HEADER_BYTES + idx * SLOT_BYTES,
                         tick, 2048 | (2049 << 16), 2047 | (0b111 << 16))
    info, frames = decode_ring(bytes(buf))
    assert info["layout"] == "header-first", info
    assert len(frames) == FRAMES
    assert check_ticks(frames) == []
    assert frames[0]["tick"] == total - FRAMES + 1
    assert frames[-1]["tick"] == total
    assert frames[0]["code"] == [2048, 2049, 2047]
    assert frames[0]["flags"] == 0b111

    # 头部在前 / 槽在前两种镜像都必须解出同一序列。
    legacy = bytes(buf[HEADER_BYTES:]) + bytes(buf[:HEADER_BYTES])
    info2, frames2 = decode_ring(legacy)
    assert info2["layout"] == "slots-first", info2
    assert frames2 == frames

    # 拍号断档必须被识别为 gap。
    broken = [dict(f, tick=f["tick"]) for f in frames]
    broken[-1]["tick"] += 10
    assert check_ticks(broken) == [(total - 1, total + 10)]

    print(f"selftest PASS: {FRAMES} frames, head={head}, layouts header-first/slots-first")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="SRAM2 黑匣子受校验导出（上锚 CSV）")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--bin", help="已读出的 12320 B 段镜像")
    src.add_argument("--read", metavar="RAW", help="先经 J-Link 读段并写到这里")
    src.add_argument("--selftest", action="store_true")
    ap.add_argument("--elf", help="固件 ELF（--read 时用于定位段地址/长度）")
    ap.add_argument("--out", help="输出 5 列 CSV")
    ap.add_argument("--readelf")
    ap.add_argument("--jlink")
    ap.add_argument("--openocd")
    ap.add_argument("--openocd-search", help="OpenOCD scripts 目录（-s）")
    ap.add_argument("--openocd-interface", default="interface/jlink.cfg")
    ap.add_argument("--openocd-target", default="target/stm32g4x.cfg")
    ap.add_argument("--transport", default="swd", choices=["swd", "jtag"])
    ap.add_argument("--engine", default="openocd", choices=["openocd", "jlink"])
    ap.add_argument("--speed-khz", type=int, default=4000)
    ap.add_argument(
        "--allow-gaps",
        action="store_true",
        help="允许拍号跳变（仍打印断档数）；默认跳变=致命，因为 20 kHz 每拍应有一帧",
    )
    args = ap.parse_args()

    try:
        if args.selftest:
            return selftest()
        if args.read:
            if not args.elf:
                raise ExportError("--read 需要 --elf 定位 .uninit.blackbox")
            read_section(args.elf, args.read, args)
            src_bin = args.read
        else:
            src_bin = args.bin
        if not args.out:
            raise ExportError("需要 --out <csv>")

        with open(src_bin, "rb") as f:
            buf = f.read()
        info, frames = decode_ring(buf)
        gaps = check_ticks(frames)
        print(
            f"layout={info['layout']} head={info['head']} total={info['total']} "
            f"frozen={info['frozen']} fault={info['fault_reason']} "
            f"frames={len(frames)} tick=[{frames[0]['tick']}..{frames[-1]['tick']}] "
            f"gaps={len(gaps)}"
        )
        if gaps and not args.allow_gaps:
            head = ", ".join(f"{a}->{b}" for a, b in gaps[:5])
            raise ExportError(
                f"{len(gaps)} 处拍号断档（前 5 处 {head}）；"
                "黑匣子应每 20 kHz 拍写一帧，断档说明镜像被撕裂或基址错误；"
                "确认后可用 --allow-gaps 强制导出"
            )
        write_csv(args.out, frames)
        print(f"wrote {args.out} ({len(frames)} rows)")
        return 0
    except ExportError as e:
        print(f"REFUSE: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
