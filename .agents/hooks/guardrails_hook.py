#!/usr/bin/env python3
"""Antigravity lifecycle hook: mit-motor protected-zone guard and stop-time gate."""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]

# 硬件 / 工具链 / 厂商资料：任何编辑都必须由人显式确认（不吃 Always Allow 缓存）。
PROTECTED_PREFIXES = (
    "hardware/",
    "docs/DS_stm32g474rb/",
    "docs/ref/",
    ".github/workflows/",
)
PROTECTED_FILES = frozenset(
    {
        "software/firmware/memory.x",
        "software/firmware/build.rs",
        "rust-toolchain.toml",
        ".cargo/config.toml",
    }
)

# 对外契约与门禁自身：改签名 / 布局 / 数值 / 判据前要确认。
FROZEN_CONTRACT_FILES = frozenset(
    {
        "software/contracts/src/joint/protocol_icd.rs",
        "software/contracts/src/joint/protocol_wire.rs",
        "software/contracts/src/joint/protocol_snapshot.rs",
        "software/contracts/src/motor/protocol_calib.rs",
        "software/contracts/src/motor/protocol_types.rs",
        "software/contracts/src/motor/config_hw.rs",
        "software/contracts/src/joint/config_budget.rs",
        "docs/hardware-requirements.md",
    }
)
GATE_PREFIXES = ("software/xtask/src/",)

# 有改动才跑 Stop 门禁的路径。
WATCHED_PATHS = ("software", "docs", "AGENTS.md", "Cargo.toml", ".agents")


def repo_relative(raw_path: str) -> str | None:
    if not raw_path:
        return None
    try:
        resolved = Path(raw_path).resolve()
        return resolved.relative_to(REPO_ROOT.resolve()).as_posix()
    except (OSError, ValueError):
        return None


def handle_pre_tool_use(payload: dict) -> dict:
    tool = payload.get("toolCall") or {}
    args = tool.get("args") or {}
    rel = repo_relative(args.get("Path", ""))
    if rel is None:
        return {"decision": "allow"}

    if rel in PROTECTED_FILES or rel.startswith(PROTECTED_PREFIXES):
        return {
            "decision": "force_ask",
            "reason": (
                f"MCU protected zone `{rel}`: linker script, toolchain, CI, "
                "hardware netlist and vendor/third-party docs require explicit approval."
            ),
        }

    if rel in FROZEN_CONTRACT_FILES:
        return {
            "decision": "ask",
            "reason": (
                f"Frozen contract `{rel}`: wire/calib layout, device facts, budgets "
                "and the pin table change only with user confirmation (PRE-07/PRE-10)."
            ),
        }

    if rel.startswith(GATE_PREFIXES):
        return {
            "decision": "ask",
            "reason": (
                f"Gate tooling `{rel}`: xtask checks may only be tightened or bug-fixed, "
                "never relaxed to let a change pass."
            ),
        }

    return {"decision": "allow"}


def run(cmd: list[str], timeout: int) -> subprocess.CompletedProcess:
    return subprocess.run(
        cmd,
        cwd=str(REPO_ROOT),
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=timeout,
    )


def handle_stop(payload: dict) -> dict:
    if payload.get("terminationReason") != "NO_TOOL_CALL":
        return {"decision": "allow"}
    if payload.get("continuationActive", False):
        return {"decision": "allow"}

    status = run(["git", "status", "--porcelain", "--", *WATCHED_PATHS], timeout=5)
    if status.returncode != 0 or not status.stdout.strip():
        return {"decision": "allow"}

    failures: list[str] = []
    gates = (
        (["git", "diff", "--check"], 5, 400),
        (["cargo", "xtask", "fmt-check"], 20, 800),
        (["cargo", "xtask", "hygiene"], 20, 800),
        (["cargo", "xtask", "test"], 40, 1000),
    )
    for cmd, timeout, tail in gates:
        try:
            result = run(cmd, timeout=timeout)
        except subprocess.TimeoutExpired:
            failures.append(f"`{' '.join(cmd)}` timed out after {timeout}s")
            continue
        if result.returncode != 0:
            detail = (result.stdout + result.stderr).strip()
            failures.append(f"`{' '.join(cmd)}` failed:\n{detail[-tail:]}")

    if failures:
        return {
            "decision": "continue",
            "reason": (
                "mit-motor stop-gate blocked completion: workspace changes fail "
                "governance checks. Fix these (do not relax the gates) before finishing:\n\n"
                + "\n\n".join(failures)
            ),
        }

    return {"decision": "allow"}


def main() -> int:
    try:
        raw = sys.stdin.read()
        payload = json.loads(raw) if raw.strip() else {}
        event = payload.get("hookEventName", "")
        if event == "PreToolUse":
            result = handle_pre_tool_use(payload)
        elif event == "Stop":
            result = handle_stop(payload)
        else:
            result = {"decision": "allow"}
    except Exception:
        result = {"decision": "allow"}

    sys.stdout.write(json.dumps(result) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
