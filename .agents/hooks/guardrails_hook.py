#!/usr/bin/env python3
"""Antigravity lifecycle hook: mit-motor Tier-1/Tier-2/role guard and stop verification gate.

Single source of truth for all path lists: `governance/policy.json`.
Honors environment variables:
  - MIT_MOTOR_ROLE: `sandbox-prod` | `sandbox-explore` | `adjudicator` | `` (interactive human)
  - MIT_MOTOR_ALLOW_PATHS: comma/semicolon-separated path prefixes for `sandbox-prod`
When an env var is unset, the persistent `.scratch/sandbox-role.json` at the worktree
root supplies `{ "role": ..., "allow_paths": [...] }` so subshells stay mechanically locked.
"""

from __future__ import annotations

import json
import os
import re
import subprocess
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
POLICY_FILE = REPO_ROOT / "governance" / "policy.json"
SANDBOX_ROLE_FILE = REPO_ROOT / ".scratch" / "sandbox-role.json"
WATCHED_PATHS = ("software", "docs", "governance", "AGENTS.md", "Cargo.toml", ".agents")

KNOWN_SANDBOX_ROLES = {"sandbox-prod", "sandbox-explore", "sandbox-probe"}
PROBE_ALLOWED_PATHS = (".scratch/impact-probe.json", ".scratch/impact-probe.md")
AGENT_READONLY_RECEIPTS = (
    "governance/bench-receipt.json",
    ".scratch/hil/bench-receipt.json",
)

# Commands that touch real J-Link / STM32 / KA3005P hardware — strictly forbidden for sandbox roles.
SANDBOX_HW_PATTERNS = (
    re.compile(r"\bprobe-rs\b", re.IGNORECASE),
    re.compile(r"\bopenocd\b", re.IGNORECASE),
    re.compile(r"\bovp_check\.py\b", re.IGNORECASE),
    re.compile(r"\bmcu\.py\b", re.IGNORECASE),
    re.compile(
        r"\bcargo\s+xtask\s+(flash|rtt|hil|hil-bench|bench|recover|dac)\b",
        re.IGNORECASE,
    ),
)


def load_policy() -> dict:
    return json.loads(POLICY_FILE.read_text(encoding="utf-8"))


def matches_path(rel_path: str, entry: str) -> bool:
    norm_path = rel_path.lstrip("./")
    norm_entry = entry.lstrip("./")
    if norm_entry.endswith("/"):
        return norm_path.startswith(norm_entry)
    return norm_path == norm_entry or norm_path.startswith(f"{norm_entry}/")


def matches_any(rel_path: str, entries: list[str]) -> bool:
    return any(matches_path(rel_path, e) for e in entries)


def repo_relative(raw_path: str) -> str | None:
    if not raw_path:
        return None
    try:
        p = Path(raw_path)
        if not p.is_absolute():
            p = (REPO_ROOT / p).resolve()
        else:
            p = p.resolve()
        return p.relative_to(REPO_ROOT.resolve()).as_posix()
    except (OSError, ValueError):
        return None


def parse_allow_paths(raw: str) -> list[str]:
    out = []
    for item in re.split(r"[,;]", raw):
        t = item.strip().replace("\\", "/")
        if t:
            out.append(t)
    return out


def load_sandbox_role() -> tuple[str, list[str]]:
    """Read the persistent per-worktree role marker, if present and valid."""
    try:
        data = json.loads(SANDBOX_ROLE_FILE.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return "", []
    role = str(data.get("role") or "").strip()
    allow = [
        str(p).strip().replace("\\", "/")
        for p in data.get("allow_paths") or []
        if str(p).strip()
    ]
    return role, allow


def runtime_role() -> str:
    """Env var wins; otherwise the on-disk marker survives subshells and new sessions."""
    env_role = os.environ.get("MIT_MOTOR_ROLE", "").strip()
    if env_role:
        return env_role
    return load_sandbox_role()[0]


def runtime_allow_paths() -> list[str]:
    env_allow = os.environ.get("MIT_MOTOR_ALLOW_PATHS", "")
    if env_allow.strip():
        return parse_allow_paths(env_allow)
    return load_sandbox_role()[1]


def evaluate_file_edit(
    rel: str, policy: dict, role: str, allow_paths: list[str]
) -> dict:
    # Fail closed: an unrecognized `sandbox-*` role must never inherit human permissions.
    if role.startswith("sandbox") and role not in KNOWN_SANDBOX_ROLES:
        return {
            "decision": "deny",
            "reason": (
                f"Unknown sandbox role `{role}`: failing closed. "
                "Only sandbox-prod|sandbox-explore|sandbox-probe are recognized."
            ),
        }

    is_agent = role.startswith("sandbox") or role == "adjudicator"
    is_oracle = any(rel.endswith(s) for s in policy.get("oracle_suffixes", []))
    is_tier1 = matches_any(rel, policy.get("tier1_frozen_paths", []))
    is_tier2 = matches_any(rel, policy.get("tier2_locked_paths", []))
    is_biz = (
        rel.endswith(".rs")
        and not is_oracle
        and matches_any(rel, policy.get("business_code_prefixes", []))
    )

    if is_agent and rel in AGENT_READONLY_RECEIPTS:
        return {
            "decision": "deny",
            "reason": (
                f"Agent read-only receipt `{rel}`: `governance/bench-receipt.json` and "
                "`.scratch/hil/bench-receipt.json` are written only by the bench runner and "
                "committed by a human; role=`" + role + "`."
            ),
        }

    if role == "sandbox-probe":
        if rel in PROBE_ALLOWED_PATHS:
            return {"decision": "allow"}
        return {
            "decision": "deny",
            "reason": (
                f"Read-only impact probe `{rel}`: `sandbox-probe` may write only "
                f"{' or '.join(PROBE_ALLOWED_PATHS)}. Any repository mutation trips exit 42."
            ),
        }

    if is_tier1:
        if is_agent:
            return {
                "decision": "deny",
                "reason": (
                    f"Tier-1 Physical Survival Lock `{rel}`: frozen in ALL agent modes "
                    f"(role=`{role}`). Escalate to Human Owner for Constitutional Amendment."
                ),
            }
        return {
            "decision": "force_ask",
            "reason": (
                f"Tier-1 Physical Survival Lock `{rel}`: software/bsp, linker, toolchain, "
                "CI, hardware and governance/policy.json require explicit owner approval."
            ),
        }

    if role == "sandbox-prod":
        if is_tier2 or is_oracle:
            return {
                "decision": "deny",
                "reason": (
                    f"Tier-2 Architecture/Oracle Lock `{rel}`: forbidden in sandbox-prod mode. "
                    "Halt and return to Adjudicator."
                ),
            }
        if allow_paths and not matches_any(rel, allow_paths):
            return {
                "decision": "deny",
                "reason": (
                    f"Out-of-sandbox path `{rel}` (assigned allowlist: {', '.join(allow_paths)}). "
                    "Halt and return to Adjudicator."
                ),
            }
        return {"decision": "allow"}

    if role == "sandbox-explore":
        # Tier-1 already denied above; Tier-2 is open in exploration sandboxes.
        return {"decision": "allow"}

    if role == "adjudicator":
        if is_biz:
            return {
                "decision": "deny",
                "reason": (
                    f"Adjudicator read-only violation on business code `{rel}`: "
                    "never patch business code across modules; add regression tests and re-dispatch a sandbox."
                ),
            }
        if not (
            matches_any(rel, policy.get("adjudicator_writable_paths", [])) or is_oracle
        ):
            return {
                "decision": "deny",
                "reason": f"Path `{rel}` is outside adjudicator_writable_paths in governance/policy.json.",
            }
        return {"decision": "allow"}

    # Interactive human session (role unset): prompt on Tier-2 governance/contracts.
    if is_tier2:
        return {
            "decision": "ask",
            "reason": (
                f"Tier-2 locked contract/gate `{rel}`: confirm contract, quota, or xtask gate modification."
            ),
        }

    return {"decision": "allow"}


def evaluate_command(cmd_line: str, role: str) -> dict:
    if not role.startswith("sandbox"):
        return {"decision": "allow"}
    for pattern in SANDBOX_HW_PATTERNS:
        if pattern.search(cmd_line):
            return {
                "decision": "deny",
                "reason": (
                    f"Hardware access blocked for role `{role}` (`{pattern.pattern}`): "
                    "sandbox agents never touch J-Link/STM32/KA3005P hardware directly."
                ),
            }
    return {"decision": "allow"}


def handle_pre_tool_use(payload: dict) -> dict:
    tool = payload.get("toolCall") or {}
    tool_name = tool.get("name", "")
    args = tool.get("args") or {}
    role = runtime_role()

    if tool_name == "run_command" or "CommandLine" in args or "command" in args:
        cmd_line = str(args.get("CommandLine") or args.get("command") or "")
        if cmd_line:
            return evaluate_command(cmd_line, role)
        return {"decision": "allow"}

    rel = repo_relative(str(args.get("Path") or args.get("path") or ""))
    if rel is None:
        return {"decision": "allow"}

    policy = load_policy()
    allow_paths = runtime_allow_paths()
    return evaluate_file_edit(rel, policy, role, allow_paths)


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

    role = runtime_role()
    allow_paths = runtime_allow_paths()

    if role == "sandbox-prod" and allow_paths:
        cmd = ["cargo", "xtask", "sandbox-check"]
        for p in allow_paths:
            cmd.extend(["--allow", p])
        try:
            res = run(cmd, timeout=110)
        except subprocess.TimeoutExpired:
            return {
                "decision": "continue",
                "reason": "mit-motor stop-gate: `cargo xtask sandbox-check` timed out after 110s.",
            }
        if res.returncode != 0:
            detail = (res.stdout + res.stderr).strip()
            return {
                "decision": "continue",
                "reason": (
                    f"mit-motor sandbox stop-gate failed (exit {res.returncode}):\n"
                    f"{detail[-1200:]}"
                ),
            }
        return {"decision": "allow"}

    failures: list[str] = []
    gates = (
        (["git", "diff", "--check"], 5, 400),
        (["cargo", "xtask", "fmt-check"], 20, 800),
        (["cargo", "xtask", "hygiene"], 20, 800),
        (["cargo", "xtask", "test"], 45, 1000),
        (["cargo", "xtask", "arch"], 20, 800),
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
