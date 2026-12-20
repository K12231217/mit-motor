#!/usr/bin/env python3
"""Independent Python cross-verification of MATLAB/Simulink current-loop results.

Uses pure Python + numpy/math/cmath (zero MATLAB dependency) to independently verify:
1. Discrete open-loop / closed-loop transfer functions L(z), T(z):
   -3 dB bandwidth f_bw (< 1% diff), Phase Margin PM (< 0.5 deg diff), Gain Margin GM (< 1% or 0.1 dB diff).
2. Line-by-line chain_current.rs isomorphic nonlinear time-domain simulation
   (Backward Euler PI, d-priority voltage circle clamp, back-calc anti-windup,
   exact OCPE / Early-PWM delay, RK4 continuous PMSM plant) for S0, S2, S3a, S5.
3. Presence and non-emptiness of all required .slx, .json, and PNG artifacts.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np


def eval_discrete_python(
    R: float,
    L: float,
    Ts: float,
    Kp: float,
    Ki: float,
    delay_half_ticks: int,
    lpf_en: int,
    alpha_lpf: float,
) -> dict[str, float]:
    """Independent frequency-domain evaluation of L(z) and T(z) on a dense log grid."""
    fs = 1.0 / Ts
    a = math.exp(-R * Ts / L)
    ah = math.sqrt(a)

    # Dense grid up to 0.999 * Nyquist
    f = np.logspace(1.0, math.log10(fs / 2.0 * 0.999), 20000)
    w = 2.0 * math.pi * f
    z = np.exp(1j * w * Ts)

    # Backward Euler PI: C(z) = Kp + Ki*Ts*z/(z - 1)
    C = Kp + (Ki * Ts * z) / (z - 1.0)

    # Exact ZOH plant with delay
    if delay_half_ticks == 2:
        # z^-1 * (1 - a) / (R * (z - a))
        Gp = (1.0 - a) / (R * z * (z - a))
    elif delay_half_ticks == 1:
        # (1 - ah)/R * (z + ah) / (z * (z - a))
        Gp = ((1.0 - ah) / R) * (z + ah) / (z * (z - a))
    else:
        Gp = (1.0 - a) / (R * (z - a))

    # Optional 1.5 kHz feedback LPF
    if lpf_en:
        H = (alpha_lpf * z) / (z - (1.0 - alpha_lpf))
    else:
        H = np.ones_like(z)

    L_open = C * Gp * H
    T_cl = (C * Gp) / (1.0 + L_open)

    # Closed-loop -3 dB bandwidth
    mag_T = np.abs(T_cl)
    mag_norm = mag_T / mag_T[0]
    target = 10.0 ** (-3.0 / 20.0)
    idx3 = int(np.argmax(mag_norm <= target))
    if mag_norm[idx3] > target:
        f_bw = fs / 2.0
    elif idx3 == 0:
        f_bw = float(f[0])
    else:
        y1, y2 = float(mag_norm[idx3 - 1]), float(mag_norm[idx3])
        frac = (y1 - target) / (y1 - y2)
        f_bw = float(f[idx3 - 1] + frac * (f[idx3] - f[idx3 - 1]))

    # Unwrapped open-loop phase (starts near -90 deg at low frequency)
    mag_L = np.abs(L_open)
    phase_deg = np.degrees(np.unwrap(np.angle(L_open)))
    # Anchor first point to (-180, 0]
    while phase_deg[0] > 0.0:
        phase_deg -= 360.0
    while phase_deg[0] <= -180.0:
        phase_deg += 360.0

    # Gain crossover (|L| = 1) -> PM = 180 + phase
    idx_gc = int(np.argmax(mag_L <= 1.0))
    if idx_gc == 0 or mag_L[idx_gc] > 1.0:
        pm_deg = float("nan")
    else:
        m1, m2 = float(mag_L[idx_gc - 1]), float(mag_L[idx_gc])
        frac = (m1 - 1.0) / (m1 - m2)
        ph_gc = float(phase_deg[idx_gc - 1] + frac * (phase_deg[idx_gc] - phase_deg[idx_gc - 1]))
        pm_deg = 180.0 + ph_gc

    # Phase crossover (phase = -180 deg) -> GM = -20*log10(|L|)
    idx_pc = int(np.argmax(phase_deg <= -180.0))
    if idx_pc == 0 or phase_deg[idx_pc] > -180.0:
        gm_db = float("inf")
    else:
        p1, p2 = float(phase_deg[idx_pc - 1]), float(phase_deg[idx_pc])
        frac = (p1 - (-180.0)) / (p1 - p2)
        mag_pc = float(mag_L[idx_pc - 1] + frac * (mag_L[idx_pc] - mag_L[idx_pc - 1]))
        gm_db = -20.0 * math.log10(mag_pc)

    return {"f_bw_hz": f_bw, "PM_deg": pm_deg, "GM_dB": gm_db}


def simulate_nonlinear_chain_current(
    R: float,
    L: float,
    flux: float,
    V_max: float,
    Ts: float,
    Kp: float,
    Ki: float,
    delay_half_ticks: int,
    lpf_en: int,
    alpha_lpf: float,
    iq_target: float = 0.9,
    t_step: float = 0.0005,
    t_stop: float = 0.0065,
    omega_e: float = 0.0,
) -> dict[str, float]:
    """Line-by-line isomorphic Python replica of chain_pid.rs + chain_current.rs + RK4 plant."""
    substeps = 20
    h = Ts / substeps
    n_steps = int(round(t_stop / h))

    # Plant state
    id_true = 0.0
    iq_true = 0.0

    # Controller state (matches chain_pid.rs)
    int_d = 0.0
    int_q = 0.0
    lpf_d = 0.0
    lpf_q = 0.0

    # Half-tick delay line matching Simulink Delay(SampleTime=Ts/2, DelayLength=delay_half_ticks)
    vd_cmd = 0.0
    vq_cmd = 0.0
    delay_buf_d = [0.0] * delay_half_ticks
    delay_buf_q = [0.0] * delay_half_ticks
    vd_applied = 0.0
    vq_applied = 0.0

    ts_arr = np.zeros(n_steps + 1)
    iq_arr = np.zeros(n_steps + 1)
    vq_arr = np.zeros(n_steps + 1)

    for step in range(n_steps + 1):
        t = step * h
        ts_arr[step] = t
        iq_arr[step] = iq_true

        # Controller update at every Ts (step % 20 == 0)
        if step % substeps == 0:
            id_ref = 0.0
            iq_ref = iq_target if t >= t_step - 1e-12 else 0.0

            if lpf_en:
                lpf_d = lpf_d + alpha_lpf * (id_true - lpf_d)
                lpf_q = lpf_q + alpha_lpf * (iq_true - lpf_q)
                id_meas, iq_meas = lpf_d, lpf_q
            else:
                id_meas, iq_meas = id_true, iq_true

            # Backward Euler PI (chain_pid.rs:56-80)
            ed = id_ref - id_meas
            eq = iq_ref - iq_meas
            pd = Kp * ed
            pq = Kp * eq
            int_d_cand = int_d + Ki * ed * Ts
            int_q_cand = int_q + Ki * eq * Ts
            ud_raw = pd + int_d_cand
            uq_raw = pq + int_q_cand

            # Decoupling + BEMF FF (chain_current.rs:115-119)
            dec_vd = iq_meas * omega_e * L
            dec_vq = id_meas * omega_e * L
            dec_bemf = omega_e * flux
            vd_u = ud_raw - dec_vd
            vq_u = uq_raw + dec_vq + dec_bemf

            # d-priority voltage circle clamp (chain_current.rs:125-131)
            vd_cmd = max(-V_max, min(V_max, vd_u))
            rem_v2 = max(0.0, V_max * V_max - vd_cmd * vd_cmd)
            max_vq = math.sqrt(rem_v2)
            vq_cmd = max(-max_vq, min(max_vq, vq_u))

            # Back-calc anti-windup (chain_current.rs:132-135)
            int_d = (vd_cmd + dec_vd) - pd
            int_q = (vq_cmd - dec_vq - dec_bemf) - pq

        vq_arr[step] = vq_cmd

        # Half-tick PWM delay shift at every Ts/2 (step % 10 == 0)
        if step % (substeps // 2) == 0:
            if delay_half_ticks > 0:
                vd_applied = delay_buf_d[0]
                vq_applied = delay_buf_q[0]
                delay_buf_d = delay_buf_d[1:] + [vd_cmd]
                delay_buf_q = delay_buf_q[1:] + [vq_cmd]
            else:
                vd_applied, vq_applied = vd_cmd, vq_cmd

        if step == n_steps:
            break

        # RK4 integration of continuous dq PMSM plant
        def deriv(id_v: float, iq_v: float) -> tuple[float, float]:
            did = (vd_applied - R * id_v + omega_e * L * iq_v) / L
            diq = (vq_applied - R * iq_v - omega_e * L * id_v - omega_e * flux) / L
            return did, diq

        k1d, k1q = deriv(id_true, iq_true)
        k2d, k2q = deriv(id_true + 0.5 * h * k1d, iq_true + 0.5 * h * k1q)
        k3d, k3q = deriv(id_true + 0.5 * h * k2d, iq_true + 0.5 * h * k2q)
        k4d, k4q = deriv(id_true + h * k3d, iq_true + h * k3q)
        id_true += (h / 6.0) * (k1d + 2.0 * k2d + 2.0 * k3d + k4d)
        iq_true += (h / 6.0) * (k1q + 2.0 * k2q + 2.0 * k3q + k4q)

    # Compute step metrics matching MATLAB
    mask = ts_arr >= t_step - 1e-12
    tr = ts_arr[mask] - t_step
    yr = iq_arr[mask]

    def first_cross(level: float) -> float:
        idx = int(np.argmax(yr >= level))
        if idx == 0:
            return float(tr[0])
        y1, y2 = float(yr[idx - 1]), float(yr[idx])
        return float(tr[idx - 1] + (level - y1) / (y2 - y1) * (tr[idx] - tr[idx - 1]))

    tr_ms = (first_cross(0.9 * iq_target) - first_cross(0.1 * iq_target)) * 1e3
    os_pct = max(0.0, (float(np.max(yr)) - iq_target) / iq_target * 100.0)
    sse_mA = (float(yr[-1]) - iq_target) * 1e3
    vq_peak = float(np.max(np.abs(vq_arr[mask])))
    return {"tr_ms": tr_ms, "os_pct": os_pct, "sse_mA": sse_mA, "vq_peak": vq_peak}


def main() -> int:
    sim_dir = Path(__file__).resolve().parent
    json_path = sim_dir / "metrics_summary.json"
    if not json_path.is_file():
        raise FileNotFoundError(f"Missing {json_path}")

    data = json.loads(json_path.read_text(encoding="utf-8"))
    p = data["params"]
    R = float(p["R_ohm"])
    L = float(p["L_h"])
    flux = float(p["flux_wb"])
    V_max = float(p["V_max_V"])
    Ts = float(p["Ts_s"])
    alpha_lpf = 1.0 - math.exp(-2.0 * math.pi * 1500.0 * Ts)

    print("=== 1. Cross-Verification: Discrete Transfer Functions (MATLAB vs Python) ===")
    max_bw_err_pct = 0.0
    max_pm_err_deg = 0.0
    max_gm_err_pct = 0.0

    for sc in data["schemes"]:
        sid = sc["id"]
        py = eval_discrete_python(
            R=R,
            L=L,
            Ts=Ts,
            Kp=float(sc["Kp"]),
            Ki=float(sc["Ki"]),
            delay_half_ticks=int(sc["delay_half_ticks"]),
            lpf_en=int(sc["lpf_en"]),
            alpha_lpf=alpha_lpf,
        )
        bw_err_pct = 100.0 * abs(py["f_bw_hz"] - float(sc["f_bw_hz"])) / float(sc["f_bw_hz"])
        pm_err_deg = abs(py["PM_deg"] - float(sc["PM_deg"]))
        gm_mat = float(sc["GM_dB"])
        gm_err_db = abs(py["GM_dB"] - gm_mat)
        gm_err_pct = 100.0 * gm_err_db / max(abs(gm_mat), 1.0)

        max_bw_err_pct = max(max_bw_err_pct, bw_err_pct)
        max_pm_err_deg = max(max_pm_err_deg, pm_err_deg)
        max_gm_err_pct = max(max_gm_err_pct, gm_err_pct)

        print(
            f"  {sid:<9s} | BW: MAT={sc['f_bw_hz']:7.2f} PY={py['f_bw_hz']:7.2f} Hz ({bw_err_pct:.3f}%) | "
            f"PM: MAT={sc['PM_deg']:5.2f} PY={py['PM_deg']:5.2f} deg ({pm_err_deg:.3f} deg) | "
            f"GM: MAT={gm_mat:5.2f} PY={py['GM_dB']:5.2f} dB ({gm_err_db:.3f} dB)"
        )
        assert bw_err_pct < 1.0, f"{sid}: BW rel error {bw_err_pct:.3f}% >= 1%"
        assert pm_err_deg < 0.5, f"{sid}: PM abs error {pm_err_deg:.3f} deg >= 0.5 deg"
        assert gm_err_pct < 1.0 or gm_err_db < 0.05, f"{sid}: GM error too large ({gm_err_db:.3f} dB)"

    print(
        f"[OK] All {len(data['schemes'])} schemes match within tolerance: "
        f"max BW diff={max_bw_err_pct:.4f}%, max PM diff={max_pm_err_deg:.4f} deg, max GM diff={max_gm_err_pct:.4f}%"
    )

    print("\n=== 2. Cross-Verification: Nonlinear Simulink vs Python chain_current.rs Replica ===")
    check_ids = ["S0", "S2_600", "S2", "S3a", "S5"]
    schemes_by_id = {sc["id"]: sc for sc in data["schemes"]}
    for sid in check_ids:
        sc = schemes_by_id[sid]
        py_sim = simulate_nonlinear_chain_current(
            R=R,
            L=L,
            flux=flux,
            V_max=V_max,
            Ts=Ts,
            Kp=float(sc["Kp"]),
            Ki=float(sc["Ki"]),
            delay_half_ticks=int(sc["delay_half_ticks"]),
            lpf_en=int(sc["lpf_en"]),
            alpha_lpf=alpha_lpf,
        )
        tr_diff = abs(py_sim["tr_ms"] - float(sc["sim_rated_tr_ms"]))
        os_diff = abs(py_sim["os_pct"] - float(sc["sim_rated_os_pct"]))
        sse_diff = abs(py_sim["sse_mA"] - float(sc["sim_rated_sse_mA"]))
        print(
            f"  {sid:<6s} | tr: SIM={sc['sim_rated_tr_ms']:.4f} PY={py_sim['tr_ms']:.4f} ms (diff={tr_diff:.4f} ms) | "
            f"OS: SIM={sc['sim_rated_os_pct']:.3f} PY={py_sim['os_pct']:.3f}% (diff={os_diff:.3f}%) | "
            f"SSE: SIM={sc['sim_rated_sse_mA']:.3f} PY={py_sim['sse_mA']:.3f} mA"
        )
        assert tr_diff < 0.015, f"{sid}: rise time mismatch {tr_diff:.4f} ms"
        assert os_diff < 0.5, f"{sid}: overshoot mismatch {os_diff:.3f}%"
        assert sse_diff < 0.5, f"{sid}: SSE mismatch {sse_diff:.3f} mA"

    print("[OK] Nonlinear Simulink step responses match Python chain_current.rs replica cleanly.")

    print("\n=== 3. Artifact Completeness Check ===")
    required_files = [
        "wk4310h_current_loop.slx",
        "metrics_summary.json",
        "simulink_model_top.png",
        "simulink_controller_subsys.png",
        "fig1_bode_bw_pm_sweep.png",
        "fig2_step_comparison.png",
        "fig3_decoupling_saturation.png",
        "fig4_robustness_rl_noise.png",
    ]
    for fname in required_files:
        fpath = sim_dir / fname
        assert fpath.is_file(), f"Missing artifact: {fpath}"
        size = fpath.stat().st_size
        assert size > 2048, f"Artifact unexpectedly small ({size} bytes): {fpath}"
        print(f"  [OK] {fname:<34s} ({size/1024:7.1f} KB)")

    print("\n[PASS] Full independent cross-verification succeeded.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
