#!/usr/bin/env python3
"""Deterministic stand-in for `omp` used by the orchestrate end-to-end tests.

Invocation contract: `<python> mock_runner.py <role> <worktree> <prompt_file>`.
The script edits its sandbox exactly like an agent would, so the orchestrator's
git/worktree/scope/triage machinery is exercised without spending tokens.
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path


def env(name: str, default: str = "") -> str:
    return os.environ.get(name, default).strip()


def run_git(worktree: Path, *args: str, check: bool = True) -> subprocess.CompletedProcess:
    return subprocess.run(
        ["git", "-C", str(worktree), *args],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=check,
    )


def write(worktree: Path, rel: str, text: str) -> Path:
    path = worktree / rel
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")
    return path


def commit(worktree: Path, message: str) -> None:
    run_git(worktree, "add", "-A")
    staged = run_git(worktree, "diff", "--cached", "--quiet", check=False)
    if staged.returncode != 0:
        run_git(worktree, "commit", "-m", message)


def check_role_file(worktree: Path, role: str) -> None:
    path = worktree / ".scratch" / "sandbox-role.json"
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("role") != role:
        raise SystemExit(f"role file says {data.get('role')!r}, runner was {role!r}")


def explore(worktree: Path, prompt: Path) -> None:
    # Throwaway prototype: must be physically destroyed before stage 2.
    write(
        worktree,
        "software/foc-fast-core/src/motor/orchestrate_prototype.rs",
        "pub const PROTOTYPE_ONLY: u32 = 0xdead_beef;\n",
    )
    stem = prompt.stem
    conclusion = {
        "title": f"Mock conclusion {stem}",
        "summary": "deterministic exploration artifact",
        "math_and_state_spec": "i_q[k+1] = i_q[k] + (Ts/Lq)*(v_q - R*i_q - omega*psi)",
        "physical_assumptions": ["20 kHz loop", "fixed point Q15"],
        "failure_boundaries": ["NaN command", "overmodulation", "stale encoder frame"],
        "estimated_resources": {"cycles": 1200, "stack_bytes": 96},
        "torture_scenarios": [
            "command NaN while MOE=1",
            "encoder frame lost for >2 ms during current step",
        ],
    }
    write(worktree, ".scratch/conclusion.json", json.dumps(conclusion, indent=2))
    write(worktree, ".scratch/conclusion.md", f"# {conclusion['title']}\n")


def adjudicate(worktree: Path) -> None:
    if env("MOCK_ADJ_BIZ_EDIT") == "1":
        write(
            worktree,
            "software/foc-fast-core/src/motor/business_patch.rs",
            "pub const ILLEGAL_ADJUDICATOR_PATCH: u32 = 1;\n",
        )
    else:
        write(
            worktree,
            "software/contracts/src/motor/mock_contract.rs",
            "pub const MOCK_CONTRACT_REV: u32 = 1;\n",
        )
    commit(worktree, "mock adjudicator: freeze contract")

    if env("MOCK_VERDICT") == "ESCALATE":
        verdict = {
            "outcome": "ESCALATE",
            "rationale": "mock safety-vs-peak-performance trade-off",
            "escalation_reason": "RED_LINE_3 safety margin vs peak performance",
            "slices": [],
        }
    elif env("MOCK_VERDICT") == "REJECT":
        verdict = {
            "outcome": "REJECT",
            "rationale": "mock conclusions are insufficient",
            "slices": [],
        }
    else:
        verdict = {
            "outcome": "PASS",
            "rationale": "mock comparative host experiments agree within 1 LSB",
            "slices": [
                {
                    "id": "slice-1",
                    "allow_paths": ["software/foc-fast-core/src/motor/mock_slice_1.rs"],
                    "crate_audit": "none",
                    "spec": "implement mock slice 1",
                },
                {
                    "id": "slice-2",
                    "allow_paths": ["software/algorithms/src/motor/mock_slice_2.rs"],
                    "crate_audit": "none",
                    "spec": "implement mock slice 2",
                },
            ],
        }
    write(worktree, ".scratch/verdict.json", json.dumps(verdict, indent=2))


def prod(worktree: Path, slice: str) -> None:
    allow = [p for p in env("MIT_MOTOR_ALLOW_PATHS").split(",") if p]
    if not allow:
        raise SystemExit("prod runner got no allow_paths")
    target = allow[0]
    write(worktree, target, f"pub const MOCK_SLICE: u32 = 1; // {slice}\n")
    commit(worktree, f"mock prod: {slice}")


def triage(worktree: Path) -> None:
    mode = env("MOCK_TRIAGE")
    if mode == "ESCALATE":
        action = {
            "action": "ESCALATE",
            "reason": "mock contract flaw requires human adjudication",
            "details": "deterministic escalation body",
        }
    elif mode == "CONTRACT_FLAW":
        action = {
            "action": "CONTRACT_FLAW",
            "reason": "mock cross-module contract flaw",
            "details": "deterministic contract-flaw body",
        }
    else:
        action = {
            "action": "REDISPATCH_SLICE",
            "slice_id": env("MOCK_TRIAGE_SLICE", "slice-1"),
            "guidance": "tighten the saturation guard, then re-run the oracle",
        }
    write(worktree, ".scratch/triage.json", json.dumps(action, indent=2))


def gate() -> int:
    slice_id = env("MIT_MOTOR_ORCHESTRATE_SLICE")
    round_no = env("MIT_MOTOR_ORCHESTRATE_ROUND")
    if slice_id and slice_id == env("MOCK_FAIL_GATE_SLICE") and round_no == env(
        "MOCK_FAIL_GATE_ROUND"
    ):
        print(f"mock gate failure: {slice_id} round {round_no}")
        return 1
    return 0


def verify() -> int:
    round_no = env("MIT_MOTOR_ORCHESTRATE_ROUND")
    fail = env("MOCK_FAIL_VERIFY")
    if fail == "always" or round_no in [x.strip() for x in fail.split(",") if x.strip()]:
        print(f"mock verify failure: round {round_no}")
        return 1
    return 0


def main() -> int:
    if len(sys.argv) != 4:
        print("usage: mock_runner.py <role> <worktree> <prompt>", file=sys.stderr)
        return 2
    role, worktree_raw, prompt_raw = sys.argv[1], sys.argv[2], sys.argv[3]
    worktree = Path(worktree_raw)
    prompt = Path(prompt_raw)
    expected = {
        "sandbox-explore": "sandbox-explore",
        "adjudicator": "adjudicator",
        "sandbox-prod": "sandbox-prod",
        "gate": "sandbox-prod",
        "verify": "adjudicator",
    }.get(role)
    if expected:
        check_role_file(worktree, expected)

    if role == "sandbox-explore":
        explore(worktree, prompt)
    elif role == "adjudicator":
        if env("MIT_MOTOR_ORCHESTRATE_PHASE") == "triage":
            triage(worktree)
        else:
            adjudicate(worktree)
    elif role == "sandbox-prod":
        prod(worktree, env("MIT_MOTOR_ORCHESTRATE_SLICE"))
    elif role == "gate":
        return gate()
    elif role == "verify":
        if env("MIT_MOTOR_ORCHESTRATE_PHASE") == "bench":
            return 1 if env("MOCK_FAIL_BENCH") else 0
        return verify()
    else:
        print(f"unknown role {role}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
