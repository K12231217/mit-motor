#!/usr/bin/env python3
"""Guarded KA3005P + probe-rs runner for mit-motor STM32G474RB bench runs.

Always wraps power-on in try/finally -> KA3005P OUT0 --confirm + readback.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

KA_DIR = Path(os.environ.get("KA3005P_SCRIPTS_DIR", str(Path.home() / ".agents" / "skills" / "ka3005p" / "scripts")))
PORT = "COM13"
PROBE = "0483:374e:002600313133510F35333335"
CHIP = "STM32G474RB"
BB_ADDR = "0x20014000"
BB_WORDS = "3080"


def run_ka(script: str, extra: list[str]) -> dict:
    cmd = [sys.executable, str(KA_DIR / script), "--port", PORT, *extra, "--json"]
    res = subprocess.run(cmd, capture_output=True, text=True, timeout=15)
    try:
        data = json.loads(res.stdout)
    except Exception:
        data = {"status": "error", "stdout": res.stdout, "stderr": res.stderr, "rc": res.returncode}
    return data


def power_off_guaranteed() -> dict:
    res_off = run_ka("ka3005p_output.py", ["off", "--confirm"])
    time.sleep(0.25)
    st = run_ka("ka3005p_status.py", [])
    return {"off": res_off, "status": st}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--voltage", type=float, required=True)
    ap.add_argument("--current", type=float, required=True)
    ap.add_argument("--elf", required=True)
    ap.add_argument("--rtt-log", required=True)
    ap.add_argument("--wait-token", default="current errors=")
    ap.add_argument("--timeout", type=float, default=12.0)
    ap.add_argument("--dump-bin", default="")
    ap.add_argument("--out-csv", default="")
    ap.add_argument("--allow-gaps", action="store_true")
    ap.add_argument("--vd-bin", default="")
    ap.add_argument("--summary-json", default="")
    args = ap.parse_args()

    elf = Path(args.elf).resolve()
    rtt_log = Path(args.rtt_log).resolve()
    rtt_log.parent.mkdir(parents=True, exist_ok=True)
    if rtt_log.exists():
        rtt_log.unlink()

    summary: dict = {"voltage": args.voltage, "current": args.current, "elf": str(elf)}
    try:
        # 1. Ensure OFF before set
        summary["pre_off"] = run_ka("ka3005p_output.py", ["off", "--confirm"])
        time.sleep(0.2)

        # 2. Set voltage and current limit
        res_set = run_ka(
            "ka3005p_set.py",
            ["--voltage", f"{args.voltage:.2f}", "--current", f"{args.current:.3f}", "--confirm"],
        )
        summary["set"] = res_set
        if res_set.get("status") != "ok":
            raise RuntimeError(f"KA3005P set failed: {res_set}")

        # 3. Output ON with OCP & OVP enabled
        res_on = run_ka(
            "ka3005p_output.py",
            ["on", "--ocp", "on", "--ovp", "on", "--confirm"],
        )
        summary["on"] = res_on
        if res_on.get("status") != "ok":
            raise RuntimeError(f"KA3005P on failed: {res_on}")
        time.sleep(0.6)

        st_on = run_ka("ka3005p_status.py", [])
        summary["status_on"] = st_on
        det = st_on.get("details", {})
        print(
            f"[KA3005P ON] Vout={det.get('vout')} V, Iout={det.get('iout')} A, "
            f"mode={det.get('mode')}, prot={det.get('protection_enabled')}",
            flush=True,
        )

        # 4. Flash + run via probe-rs with RTT capture
        cmd = [
            "probe-rs",
            "run",
            "--no-catch-reset",
            "--chip",
            CHIP,
            "--probe",
            PROBE,
            "--target-output-file",
            str(rtt_log),
            str(elf),
        ]
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        t0 = time.monotonic()
        saw_token = False
        while time.monotonic() - t0 < args.timeout:
            if rtt_log.exists():
                text = rtt_log.read_text(encoding="utf-8", errors="replace")
                if args.wait_token in text:
                    # Wait 0.3s more so trailing defmt lines flush
                    time.sleep(0.3)
                    saw_token = True
                    break
            if proc.poll() is not None:
                break
            time.sleep(0.15)

        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=3.0)
        stderr_out = proc.stderr.read() if proc.stderr else ""
        summary["probe_rc"] = proc.returncode
        summary["saw_token"] = saw_token
        if stderr_out.strip():
            summary["probe_stderr"] = stderr_out.strip()[-1000:]

        # Read KA3005P after run (settled)
        st_post = run_ka("ka3005p_status.py", [])
        summary["status_post_run"] = st_post
        det2 = st_post.get("details", {})
        print(
            f"[KA3005P POST] Vout={det2.get('vout')} V, Iout={det2.get('iout')} A, "
            f"mode={det2.get('mode')}, saw_token={saw_token}",
            flush=True,
        )

        # 5. Optional blackbox dump via probe-rs read b32
        if args.dump_bin:
            dump_path = Path(args.dump_bin).resolve()
            dump_path.parent.mkdir(parents=True, exist_ok=True)
            rcmd = [
                "probe-rs",
                "read",
                "b32",
                BB_ADDR,
                BB_WORDS,
                "--format",
                "binary",
                "--output",
                str(dump_path),
                "--chip",
                CHIP,
                "--probe",
                PROBE,
            ]
            rres = subprocess.run(rcmd, capture_output=True, text=True, timeout=20)
            summary["dump_rc"] = rres.returncode
            summary["dump_bytes"] = dump_path.stat().st_size if dump_path.exists() else 0
            if rres.returncode != 0:
                summary["dump_stderr"] = rres.stderr.strip()[-600:]
                raise RuntimeError(f"probe-rs read failed: {rres.stderr}")
            print(f"[DUMP] {dump_path} ({summary['dump_bytes']} bytes)", flush=True)

            if args.out_csv:
                csv_path = Path(args.out_csv).resolve()
                csv_path.parent.mkdir(parents=True, exist_ok=True)
                ecmd = [
                    sys.executable,
                    "tools/blackbox_export.py",
                    "--bin",
                    str(dump_path),
                    "--out",
                    str(csv_path),
                ]
                if args.allow_gaps:
                    ecmd.append("--allow-gaps")
                eres = subprocess.run(ecmd, capture_output=True, text=True, timeout=15)
                summary["export_rc"] = eres.returncode
                summary["export_stdout"] = eres.stdout.strip()
                summary["export_stderr"] = eres.stderr.strip()
                print(f"[EXPORT rc={eres.returncode}] {eres.stdout.strip()} {eres.stderr.strip()}", flush=True)
                if eres.returncode != 0:
                    raise RuntimeError(f"blackbox_export failed: {eres.stderr}")

        # 6. Optional vd_mv[1024] dump via probe-rs read b16
        if args.vd_bin:
            rtt_text = rtt_log.read_text(encoding="utf-8", errors="replace") if rtt_log.exists() else ""
            match = re.search(r"vd_buf=0x([0-9a-fA-F]+)", rtt_text)
            if not match:
                raise RuntimeError("vd_buf address not found in RTT log")
            vd_addr = "0x" + match.group(1)
            summary["vd_addr"] = vd_addr
            vd_path = Path(args.vd_bin).resolve()
            vd_path.parent.mkdir(parents=True, exist_ok=True)
            vcmd = [
                "probe-rs",
                "read",
                "b16",
                vd_addr,
                "1024",
                "--format",
                "binary",
                "--output",
                str(vd_path),
                "--chip",
                CHIP,
                "--probe",
                PROBE,
            ]
            vres = subprocess.run(vcmd, capture_output=True, text=True, timeout=20)
            summary["vd_rc"] = vres.returncode
            summary["vd_bytes"] = vd_path.stat().st_size if vd_path.exists() else 0
            if vres.returncode != 0:
                summary["vd_stderr"] = vres.stderr.strip()[-600:]
                raise RuntimeError(f"probe-rs vd read failed: {vres.stderr}")
            print(f"[VD DUMP] {vd_path} @ {vd_addr} ({summary['vd_bytes']} bytes)", flush=True)
    finally:
        off_info = power_off_guaranteed()
        summary["final_off"] = off_info
        det_off = off_info.get("status", {}).get("details", {})
        print(
            f"[KA3005P OFF] output_on={det_off.get('output_on')}, "
            f"Vout={det_off.get('vout')} V, Iout={det_off.get('iout')} A",
            flush=True,
        )

    if args.summary_json:
        sp = Path(args.summary_json).resolve()
        sp.parent.mkdir(parents=True, exist_ok=True)
        sp.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    if rtt_log.exists():
        print("=== RTT LOG ===")
        print(rtt_log.read_text(encoding="utf-8", errors="replace"))
    return 0 if summary.get("saw_token") else 1


if __name__ == "__main__":
    sys.exit(main())
