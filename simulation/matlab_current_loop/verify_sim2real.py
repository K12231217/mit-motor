#!/usr/bin/env python3
"""Independent pure-Python verification of the honest Stage-2 sim2real capture.

Checks:
  * all 11 raw CSVs, _vd.csv and _rtt.log files are present and complete;
  * real i_d uses 3-phase zero-sum Clarke (2*i_a - i_b - i_c)/3;
  * every real metric matches sim2real_metrics.json to < 0.5 %;
  * one-step RL fit identifies d=1 (true 1.5 Ts) for the decisive fast steps
    and g1_small_s2 first responds at i[102] after vd[100];
  * raw KCL common-mode spikes are reported and 3-phase Clarke residuals
    are quantified;
  * trips=0, errors=0, ovp=0, isr_overruns=0, bb=960 frozen for all runs;
  * all 11 KA3005P final_off records show output_on=false, 0 V, 0 A.
"""
from __future__ import annotations

import csv
import json
import math
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REAL_DIR = HERE / "real_data"
JSON_PATH = HERE / "sim2real_metrics.json"

TS = 50e-6
SOX_A_PER_LSB = 2.5 / 4096.0 / ((1.0 / 9200.0) * 2495.0)
ALPHA_LPF = 0.37578
KCL_SPIKE_MA = 25.0

RUNS = {
    "g1_small_s0": dict(noise=False, sat=False, target=0.10, lpf=False, vbus=24.0, fast_delay=True),
    "g1_small_s2": dict(noise=False, sat=False, target=0.10, lpf=False, vbus=24.0, fast_delay=True),
    "g1_small_s1b_lpf": dict(noise=False, sat=False, target=0.10, lpf=True, vbus=24.0, fast_delay=True),
    "g2_large_s2_600": dict(noise=False, sat=False, target=0.45, lpf=False, vbus=14.0, fast_delay=True),
    "g2_large_s3b_old_aw": dict(noise=False, sat=False, target=0.45, lpf=False, vbus=14.0, fast_delay=True),
    "g2_large_s3b_planA_aw": dict(noise=False, sat=False, target=0.45, lpf=False, vbus=14.0, fast_delay=True),
    "g2_sat_s2_old_aw": dict(noise=False, sat=True, target=0.60, lpf=False, vbus=14.0, fast_delay=True),
    "g2_sat_s2_planA_aw": dict(noise=False, sat=True, target=0.60, lpf=False, vbus=14.0, fast_delay=True),
    "g3_noise_s0": dict(noise=True, sat=False, target=0.0, lpf=False, vbus=24.0, fast_delay=False),
    "g3_noise_s2": dict(noise=True, sat=False, target=0.0, lpf=False, vbus=24.0, fast_delay=False),
    "g3_noise_s1b_lpf": dict(noise=True, sat=False, target=0.0, lpf=True, vbus=24.0, fast_delay=False),
}

METRIC_KEYS = [
    "rise_time_ms",
    "t80_ms",
    "overshoot_pct",
    "steady_error_mA",
    "undershoot_mA",
    "recovery_ms",
    "id_rms_raw_mA",
    "id_rms_ctrl_mA",
    "vd_mean_mV",
    "vd_rms_mV",
]


def apply_lpf(x: np.ndarray, alpha: float) -> np.ndarray:
    y = np.empty_like(x)
    s = 0.0
    for i, v in enumerate(x):
        s += alpha * (v - s)
        y[i] = s
    return y


def crossing_idx(y: np.ndarray, level: float) -> float:
    hits = np.nonzero(y >= level)[0]
    if hits.size == 0:
        return math.nan
    i = int(hits[0])
    if i == 0:
        return 0.0
    y1, y2 = float(y[i - 1]), float(y[i])
    if abs(y2 - y1) < 1e-12:
        return float(i - 1)
    return (i - 1) + (level - y1) / (y2 - y1)


def recovery_time_ms(y: np.ndarray, fall_tick: int, band: float) -> float:
    seg = y[fall_tick:]
    outside = np.nonzero(np.abs(seg) > band)[0]
    if outside.size == 0:
        return 0.0
    last = int(outside[-1])
    if last == len(seg) - 1:
        return (len(seg) - 1) * TS * 1e3
    return (last + 1) * TS * 1e3


def compute_metrics(y_raw: np.ndarray, vd_mv: np.ndarray, cfg: dict) -> dict:
    if cfg["noise"]:
        ss = slice(200, 960)
        yc = apply_lpf(y_raw, ALPHA_LPF) if cfg["lpf"] else y_raw
        return {
            "rise_time_ms": math.nan,
            "t80_ms": math.nan,
            "overshoot_pct": math.nan,
            "undershoot_mA": math.nan,
            "recovery_ms": math.nan,
            "steady_error_mA": float(np.mean(y_raw[ss]) * 1e3),
            "id_rms_raw_mA": float(np.std(y_raw[ss], ddof=1) * 1e3),
            "id_rms_ctrl_mA": float(np.std(yc[ss], ddof=1) * 1e3),
            "vd_mean_mV": float(np.mean(vd_mv[ss])),
            "vd_rms_mV": float(np.std(vd_mv[ss], ddof=1)),
        }

    tgt = cfg["target"]
    y_step = y_raw[100:181]  # ticks 100..180
    ymax = float(np.max(y_step))
    if ymax >= 0.9 * tgt:
        basis = tgt
    else:
        basis = float(np.mean(y_raw[300:400]))  # ticks 300..399 plateau
    i10 = crossing_idx(y_step, 0.10 * basis)
    i90 = crossing_idx(y_step, 0.90 * basis)
    i80 = crossing_idx(y_step, 0.80 * basis)
    ss = slice(300, 400)
    yc = apply_lpf(y_raw, ALPHA_LPF) if cfg["lpf"] else y_raw
    out = {
        "rise_time_ms": (i90 - i10) * TS * 1e3,
        "t80_ms": i80 * TS * 1e3,
        "overshoot_pct": max(0.0, (ymax - tgt) / tgt * 100.0),
        "steady_error_mA": float((np.mean(y_raw[ss]) - tgt) * 1e3),
        "id_rms_raw_mA": float(np.std(y_raw[ss], ddof=1) * 1e3),
        "id_rms_ctrl_mA": float(np.std(yc[ss], ddof=1) * 1e3),
        "vd_mean_mV": float(np.mean(vd_mv[ss])),
        "vd_rms_mV": float(np.std(vd_mv[ss], ddof=1)),
    }
    if cfg["sat"]:
        post = y_raw[500:700]  # ticks 500..699
        out["undershoot_mA"] = float(max(0.0, -np.min(post)) * 1e3)
        out["recovery_ms"] = recovery_time_ms(y_raw, 500, 0.02 * abs(tgt))
    else:
        out["undershoot_mA"] = math.nan
        out["recovery_ms"] = math.nan
    return out


def parse_rtt(name: str) -> dict:
    rtt_path = REAL_DIR / f"{name}_rtt.log"
    if not rtt_path.exists():
        raise ValueError(f"{name}: missing {rtt_path}")
    txt = rtt_path.read_text(encoding="utf-8", errors="replace")
    m = re.search(r"adc0 n=32 a=([0-9.]+) b=([0-9.]+) c=([0-9.]+)", txt)
    if not m:
        raise ValueError(f"{name}: adc0 line missing")
    off = np.array([float(m.group(1)), float(m.group(2)), float(m.group(3))])

    def num(pat: str) -> int:
        mm = re.search(pat, txt)
        if not mm:
            raise ValueError(f"{name}: pattern {pat} missing")
        return int(mm.group(1))

    frozen = re.search(r"bb_frozen=(\w+)", txt)
    return {
        "offset": off,
        "trips": num(r"trips=(\d+)"),
        "errors": num(r"errors=(\d+)"),
        "ovp": num(r"ovp=(\d+)"),
        "isr_overruns": num(r"isr_overruns=(\d+)"),
        "isr_last": num(r"isr_last=(\d+)"),
        "isr_max": num(r"isr_max=(\d+)"),
        "tim1_cnt": num(r"tim1_cnt=(\d+)"),
        "bb_total": num(r"bb_total=(\d+)"),
        "bb_frozen": bool(frozen and frozen.group(1) == "true"),
    }


def load_run(name: str) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, dict]:
    rtt = parse_rtt(name)
    with (REAL_DIR / f"{name}.csv").open(newline="", encoding="ascii") as fh:
        rows = list(csv.DictReader(fh))
    if len(rows) != 960:
        raise ValueError(f"{name}: expected 960 blackbox rows, got {len(rows)}")
    code = np.array(
        [[int(r["code_a"]), int(r["code_b"]), int(r["code_c"])] for r in rows],
        dtype=float,
    )
    ia = -(code[:, 0] - rtt["offset"][0]) * SOX_A_PER_LSB
    ib = -(code[:, 1] - rtt["offset"][1]) * SOX_A_PER_LSB
    ic = -(code[:, 2] - rtt["offset"][2]) * SOX_A_PER_LSB
    id_3ph = (2.0 * ia - ib - ic) / 3.0
    id_2ph = ia
    kcl_mA = (ia + ib + ic) * 1e3
    with (REAL_DIR / f"{name}_vd.csv").open(newline="", encoding="ascii") as fh:
        vrows = list(csv.DictReader(fh))
    if len(vrows) != 960:
        raise ValueError(f"{name}: expected 960 vd rows, got {len(vrows)}")
    vd_mv = np.array([float(r["vd_mv"]) for r in vrows], dtype=float)
    return id_3ph, id_2ph, kcl_mA, vd_mv, code, rtt


def delay_fit_rmse(id_d: np.ndarray, vd_mv: np.ndarray, vbus: float, d: int) -> float:
    r_ohm, l_h = 10.1, 1.5e-3
    a = math.exp(-r_ohm * TS / l_h)
    b = (1.0 - a) / r_ohm
    vdt = (4.0 / math.pi) * (200e-9 / TS) * vbus
    ks = np.arange(0, 700)
    u = np.array([vd_mv[k - d] / 1000.0 if k - d >= 0 else 0.0 for k in ks])
    pred = a * id_d[ks] + b * (u - vdt * np.sign(id_d[ks]))
    return float(np.sqrt(np.mean((pred - id_d[ks + 1]) ** 2)) * 1e3)


def main() -> int:
    if not JSON_PATH.exists():
        print(f"FAIL: {JSON_PATH} missing")
        return 1
    doc = json.loads(JSON_PATH.read_text(encoding="utf-8"))
    runs_json = doc.get("runs", {})
    failures: list[str] = []
    warnings: list[str] = []
    max_rel = 0.0
    max_rel_where = ""
    checked = 0
    adc0_values = []
    kcl_rows = []

    for name, cfg in RUNS.items():
        if name not in runs_json:
            failures.append(f"{name}: missing from JSON runs")
            continue
        try:
            id_d, id_2ph, kcl_mA, vd_mv, code, rtt = load_run(name)
        except Exception as exc:
            failures.append(f"{name}: {exc}")
            continue
        rec = runs_json[name]

        if rtt["trips"] != 0:
            failures.append(f"{name}: trips={rtt['trips']}")
        if rtt["errors"] != 0:
            failures.append(f"{name}: errors={rtt['errors']}")
        if rtt["ovp"] != 0:
            failures.append(f"{name}: ovp={rtt['ovp']}")
        if rtt["isr_overruns"] != 0:
            failures.append(f"{name}: isr_overruns={rtt['isr_overruns']}")
        if rtt["bb_total"] != 960 or not rtt["bb_frozen"]:
            failures.append(f"{name}: blackbox total/frozen = {rtt['bb_total']}/{rtt['bb_frozen']}")

        joff = np.array(rec.get("zero_offset", [math.nan] * 3), dtype=float)
        if np.max(np.abs(joff - rtt["offset"])) > 1e-6:
            failures.append(f"{name}: zero_offset JSON {joff} != RTT {rtt['offset']}")
        adc0_values.append((name, rtt["offset"]))

        meta_path = REAL_DIR / f"{name}_meta.json"
        if not meta_path.exists():
            failures.append(f"{name}: missing {meta_path}")
        else:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
            det = meta.get("final_off", {}).get("status", {}).get("details", {})
            if det.get("output_on") not in (False, 0):
                failures.append(f"{name}: KA3005P final output_on={det.get('output_on')}")
            if float(det.get("vout", 1.0)) != 0.0 or float(det.get("iout", 1.0)) != 0.0:
                failures.append(f"{name}: KA3005P final vout/iout={det.get('vout')}/{det.get('iout')}")

        # raw zero consistency (median estimator vs actual raw zero in the first 100 ticks)
        raw_zero = code[:100].mean(axis=0)
        adc0_err = np.max(np.abs(rtt["offset"] - raw_zero))
        if adc0_err > 2.5:
            failures.append(f"{name}: adc0 {rtt['offset']} differs from raw zero {raw_zero} by {adc0_err:.2f} LSB")
        if np.max(np.abs(rtt["offset"] - np.array([2039.0, 2039.5, 2040.5]))) > 4.0:
            warnings.append(
                f"{name}: adc0={rtt['offset'].tolist()} raw_zero={np.round(raw_zero, 1).tolist()} "
                f"shows a real common-mode zero shift (+5..6 LSB), not a single-spike median failure"
            )
        jzero = np.array(rec.get("raw_zero_codes", [math.nan] * 3), dtype=float)
        if np.max(np.abs(jzero - raw_zero)) > 0.05:
            failures.append(f"{name}: raw_zero_codes JSON {jzero} != calc {raw_zero}")

        calc = compute_metrics(id_d, vd_mv, cfg)
        ref = rec.get("real", {})
        for key in METRIC_KEYS:
            a = calc[key]
            b = ref.get(key)
            if b is None:
                b = math.nan
            b = float(b)
            if math.isnan(a) and math.isnan(b):
                continue
            if math.isnan(a) != math.isnan(b):
                failures.append(f"{name}.{key}: NaN mismatch calc={a} json={b}")
                continue
            diff = abs(a - b)
            denom = abs(b) if abs(b) >= 1e-9 else 1.0
            rel = diff / denom
            if abs(b) < 1e-9:
                rel = diff
            checked += 1
            if rel > max_rel:
                max_rel = rel
                max_rel_where = f"{name}.{key} (calc={a:.9g}, json={b:.9g})"
            if rel >= 0.005:
                failures.append(
                    f"{name}.{key}: calc={a:.9g} json={b:.9g} rel={rel*100:.4f}%"
                )

        # raw KCL statistics and top-spike 2-phase vs 3-phase comparison
        kcl_max = float(np.max(np.abs(kcl_mA)))
        spikes = int(np.sum(np.abs(kcl_mA) > KCL_SPIKE_MA))
        kcl_rms = float(np.sqrt(np.mean(kcl_mA[200:960] ** 2)))
        for key, val, tol in (
            ("raw_kcl_max_mA", kcl_max, 0.05),
            ("raw_kcl_rms_mA", kcl_rms, 0.05),
            ("common_mode_spikes", float(spikes), 0.0),
        ):
            jval = float(rec.get(key, math.nan))
            if abs(jval - val) > tol:
                failures.append(f"{name}.{key}: calc={val} json={jval}")
        top = int(np.argmax(np.abs(kcl_mA)))
        lo, hi = max(0, top - 4), min(960, top + 5)
        nb = [k for k in range(lo, hi) if k != top]
        e2 = float((id_2ph[top] - np.median(id_2ph[nb])) * 1e3)
        e3 = float((id_d[top] - np.median(id_d[nb])) * 1e3)
        att = 20.0 * math.log10(abs(e3) / abs(e2)) if abs(e2) > 1e-12 else float("nan")
        kcl_rows.append((name, top, kcl_max, spikes, e2, e3, att))

        if cfg["fast_delay"]:
            rmses = {d: delay_fit_rmse(id_d, vd_mv, cfg["vbus"], d) for d in range(5)}
            if name != "g1_small_s0":
                best = min(rmses, key=rmses.get)
                if best != 1:
                    failures.append(f"{name}: RL one-step fit best d={best} (rmses={rmses})")
            else:
                # S0 (159 Hz, tr=2.5 ms) is too slow for one-step delay discrimination:
                # d=0..4 RMSE spread is only ~0.06 mA against ~5 mA noise.
                print(
                    "  note: g1_small_s0 (159 Hz) one-step RL delay is non-discriminative; "
                    f"RMSE spread d0..d4={min(rmses.values()):.2f}..{max(rmses.values()):.2f} mA"
                )

        if name == "g1_small_s2":
            if abs(id_d[101]) > 0.010 or abs(id_d[102]) < 0.020:
                failures.append(
                    f"g1_small_s2 first response: i[101]={id_d[101]*1e3:.2f} mA, "
                    f"i[102]={id_d[102]*1e3:.2f} mA"
                )
            if abs(float(vd_mv[100]) - 1302.0) > 100.0:
                failures.append(f"g1_small_s2 vd[100]={vd_mv[100]} mV unexpected")
            print(
                f"  g1_small_s2: vd[100]={vd_mv[100]:.0f} mV, "
                f"i[101]={id_d[101]*1e3:.2f} mA, i[102]={id_d[102]*1e3:.2f} mA, "
                f"i[103]={id_d[103]*1e3:.2f} mA"
            )

    # delay sensitivity JSON sanity
    ds = doc.get("delay_sensitivity", {})
    if abs(float(ds.get("best_delay_Ts", -1.0)) - 1.5) > 1e-6:
        failures.append(f"delay_sensitivity.best_delay_Ts={ds.get('best_delay_Ts')} != 1.5")
    for nm in ("delay_1_0Ts", "delay_1_5Ts", "delay_2_0Ts", "delay_2_5Ts"):
        if nm not in ds:
            failures.append(f"delay_sensitivity missing {nm}")

    for fig in ("fig5_sim2real_small_step_delay.png", "fig6_sim2real_large_step_aw.png", "fig7_sim2real_steady_noise.png"):
        p = HERE / fig
        if not p.exists() or p.stat().st_size < 10_000:
            failures.append(f"missing/empty figure {fig}")

    print(f"verified {len(RUNS)} runs, {checked} metric comparisons")
    print(f"max relative deviation = {max_rel*100:.6f}% at {max_rel_where}")
    print("adc0 medians:")
    for name, off in adc0_values:
        print(f"  {name:24s} a={off[0]:.1f} b={off[1]:.1f} c={off[2]:.1f}")
    print("raw KCL common-mode spikes (|i_a+i_b+i_c| > 25 mA):")
    for name, top, kcl_max, spikes, e2, e3, att in kcl_rows:
        print(
            f"  {name:24s} max={kcl_max:6.1f} mA spikes={spikes:3d} "
            f"top_tick={top:3d} 2ph_err={e2:6.1f} mA 3ph_err={e3:6.1f} mA att={att:5.1f} dB"
        )
    if warnings:
        print("WARN (real common-mode zero shifts observed; 3-phase Clarke rejects common mode):")
        for w in warnings:
            print("  -", w)
    if failures:
        print(f"FAIL ({len(failures)} issues):")
        for f in failures[:60]:
            print("  -", f)
        return 1
    if max_rel >= 0.005:
        print("FAIL: max relative deviation >= 0.5%")
        return 1
    print("PASS: all real metrics match sim2real_metrics.json within 0.5%")
    print("PASS: all 11 runs trips=0, errors=0, ovp=0, isr_overruns=0, blackbox=960 frozen")
    print("PASS: all 11 KA3005P final OFF (output_on=false, vout=0.0, iout=0.0)")
    print("PASS: RL one-step delay d=1 on decisive fast steps; g1_small_s2 responds at i[102]")
    return 0


if __name__ == "__main__":
    sys.exit(main())
