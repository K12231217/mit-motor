#!/usr/bin/env python3
"""Independent verification of firmware parameters, discrete PI structure, and reference docs.

Directly parses source files in the current worktree (and falls back to the main git
worktree for gitignored reference docs/PDFs). Exits 0 only if every assertion passes.
"""

from __future__ import annotations

import math
import re
import subprocess
import sys
from pathlib import Path


def find_repo_root() -> Path:
    here = Path(__file__).resolve()
    for p in here.parents:
        if (p / "software").is_dir() and (p / "Cargo.toml").is_file():
            return p
    raise RuntimeError("Could not locate repository root")


def find_main_worktree(repo_root: Path) -> Path | None:
    try:
        out = subprocess.check_output(
            ["git", "worktree", "list", "--porcelain"],
            cwd=str(repo_root),
            text=True,
            stderr=subprocess.DEVNULL,
        )
        for line in out.splitlines():
            if line.startswith("worktree "):
                return Path(line.split(" ", 1)[1].strip())
    except Exception:
        pass
    return None


def resolve_doc(repo_root: Path, main_root: Path | None, rel_path: str) -> Path:
    p = repo_root / rel_path
    if p.is_file():
        return p
    if main_root is not None:
        p2 = main_root / rel_path
        if p2.is_file():
            return p2
    raise FileNotFoundError(f"Could not locate reference document: {rel_path}")


def extract_num(text: str, pattern: str, name: str) -> float:
    m = re.search(pattern, text, re.MULTILINE)
    if not m:
        raise AssertionError(f"Pattern not found for {name}: {pattern}")
    raw = m.group(1).replace("_", "")
    return float(raw)


def assert_close(actual: float, expected: float, rel_tol: float, label: str) -> None:
    if not math.isclose(actual, expected, rel_tol=rel_tol, abs_tol=1e-12):
        raise AssertionError(f"{label}: expected {expected}, got {actual}")


def main() -> int:
    repo_root = find_repo_root()
    main_root = find_main_worktree(repo_root)
    print(f"[verify_inputs] worktree root: {repo_root}")
    if main_root and main_root != repo_root:
        print(f"[verify_inputs] main worktree (for gitignored docs): {main_root}")

    # 1. config_motor.rs
    motor_rs = (repo_root / "software/algorithms/src/motor/config_motor.rs").read_text(encoding="utf-8")
    r_pp = extract_num(motor_rs, r"pub const PHASE_TO_PHASE_R_OHM:\s*f32\s*=\s*([0-9._eE+-]+);", "PHASE_TO_PHASE_R_OHM")
    l_pp = extract_num(motor_rs, r"pub const PHASE_TO_PHASE_L_H:\s*f32\s*=\s*([0-9._eE+-]+);", "PHASE_TO_PHASE_L_H")
    p_pairs = int(extract_num(motor_rs, r"pub const POLE_PAIRS:\s*u32\s*=\s*([0-9_]+);", "POLE_PAIRS"))
    kt = extract_num(motor_rs, r"pub const KT_NM_PER_A:\s*f32\s*=\s*([0-9._eE+-]+);", "KT_NM_PER_A")
    vbus = extract_num(motor_rs, r"pub const NOMINAL_VOLTAGE_V:\s*f32\s*=\s*([0-9._eE+-]+);", "NOMINAL_VOLTAGE_V")
    i_nom = extract_num(motor_rs, r"pub const NOMINAL_CURRENT_A:\s*f32\s*=\s*([0-9._eE+-]+);", "NOMINAL_CURRENT_A")
    rpm_nom = extract_num(motor_rs, r"pub const NOMINAL_SPEED_RPM:\s*f32\s*=\s*([0-9._eE+-]+);", "NOMINAL_SPEED_RPM")
    rpm_max = extract_num(motor_rs, r"pub const MAX_SPEED_RPM:\s*f32\s*=\s*([0-9._eE+-]+);", "MAX_SPEED_RPM")
    inertia_j = extract_num(motor_rs, r"pub const ROTOR_INERTIA_KG_M2:\s*f32\s*=\s*([0-9._eE+-]+);", "ROTOR_INERTIA_KG_M2")
    assert "pub const R_OHM: f32 = PHASE_TO_PHASE_R_OHM / 2.0;" in motor_rs
    assert "pub const L_H: f32 = PHASE_TO_PHASE_L_H / 2.0;" in motor_rs
    assert "pub const FLUX_WB: f32 = KT_NM_PER_A / (1.5 * POLE_PAIRS as f32);" in motor_rs

    r_ohm = r_pp / 2.0
    l_h = l_pp / 2.0
    flux_wb = kt / (1.5 * p_pairs)

    assert_close(r_ohm, 5.16, 1e-9, "R_OHM")
    assert_close(l_h, 2.38e-3, 1e-9, "L_H")
    assert p_pairs == 14, f"POLE_PAIRS={p_pairs}"
    assert_close(kt, 0.23, 1e-9, "KT_NM_PER_A")
    assert_close(flux_wb, 0.23 / 21.0, 1e-9, "FLUX_WB")
    assert_close(vbus, 24.0, 1e-9, "NOMINAL_VOLTAGE_V")
    assert_close(i_nom, 0.9, 1e-9, "NOMINAL_CURRENT_A")
    assert_close(rpm_nom, 504.0, 1e-9, "NOMINAL_SPEED_RPM")
    assert_close(rpm_max, 1028.0, 1e-9, "MAX_SPEED_RPM")
    assert_close(inertia_j, 1.61e-5, 1e-9, "ROTOR_INERTIA_KG_M2")
    print(
        f"[OK] config_motor.rs: R={r_ohm} Ohm, L={l_h*1e3} mH, p={p_pairs}, Kt={kt}, "
        f"flux={flux_wb:.9f} Wb, Vbus={vbus} V, J={inertia_j:.2e}, rpm_nom={rpm_nom}, rpm_max={rpm_max}"
    )

    # 2. config_hw.rs, config_budget.rs, config_policy.rs
    hw_rs = (repo_root / "software/contracts/src/motor/config_hw.rs").read_text(encoding="utf-8")
    pwm_arr = int(extract_num(hw_rs, r"pub const PWM_ARR:\s*u16\s*=\s*([0-9_]+);", "PWM_ARR"))
    d_max_permille = int(extract_num(hw_rs, r"const D_MAX_PERMILLE:\s*u32\s*=\s*([0-9_]+);", "D_MAX_PERMILLE"))
    d_max = d_max_permille / 1000.0
    deadtime_ns = int(extract_num(hw_rs, r"pub const PWM_DEADTIME_NS:\s*u32\s*=\s*([0-9_]+);", "PWM_DEADTIME_NS"))
    vref = extract_num(hw_rs, r"pub const VREF_V:\s*f32\s*=\s*([0-9._eE+-]+);", "VREF_V")
    adc_fs = extract_num(hw_rs, r"pub const ADC_FULL_SCALE_CODE:\s*f32\s*=\s*([0-9._eE+-]+);", "ADC_FULL_SCALE_CODE")
    sox_load = extract_num(hw_rs, r"pub const SOX_LOAD_OHMS:\s*f32\s*=\s*([0-9._eE+-]+);", "SOX_LOAD_OHMS")
    assert "pub const SOX_RATIO_PER_AMP: f32 = 1.0 / 9_200.0;" in hw_rs
    assert "pub const SOX_AMPS_PER_LSB: f32 = VREF_V / ADC_FULL_SCALE_CODE / SOX_VOLTS_PER_AMP;" in hw_rs
    sox_amps_per_lsb = vref / adc_fs / ((1.0 / 9200.0) * sox_load)

    assert pwm_arr == 4250
    assert_close(d_max, 0.80, 1e-9, "D_MAX")
    assert deadtime_ns == 200
    assert_close(sox_amps_per_lsb, 0.0022505949398797595, 1e-9, "SOX_AMPS_PER_LSB")

    budget_rs = (repo_root / "software/contracts/src/joint/config_budget.rs").read_text(encoding="utf-8")
    loop_hz = int(extract_num(budget_rs, r"pub const CURRENT_LOOP_HZ:\s*u32\s*=\s*([0-9_]+);", "CURRENT_LOOP_HZ"))
    isr_us = int(extract_num(budget_rs, r"pub const ISR_PERIOD_US:\s*u32\s*=\s*([0-9_]+);", "ISR_PERIOD_US"))
    assert loop_hz == 20_000
    assert isr_us == 50
    ts = isr_us * 1e-6

    policy_rs = (repo_root / "software/algorithms/src/motor/config_policy.rs").read_text(encoding="utf-8")
    bw_rad_s = extract_num(policy_rs, r"pub const CURRENT_BW_RAD_S:\s*f32\s*=\s*([0-9._eE+-]+);", "CURRENT_BW_RAD_S")
    assert_close(bw_rad_s, 1000.0, 1e-9, "CURRENT_BW_RAD_S")
    print(
        f"[OK] config_hw/budget/policy: PWM_ARR={pwm_arr}, D_MAX={d_max}, deadtime={deadtime_ns} ns, "
        f"SOX_AMPS_PER_LSB={sox_amps_per_lsb*1e3:.6f} mA/LSB, fs={loop_hz} Hz (Ts={isr_us} us), "
        f"CURRENT_BW_RAD_S={bw_rad_s}"
    )

    # 3. chain_pid.rs & chain_current.rs: Verify Backward Euler PI, decoupling signs, BEMF FF, d-priority voltage circle, anti-windup
    pid_rs = (repo_root / "software/foc-fast-core/src/motor/chain_pid.rs").read_text(encoding="utf-8")
    cur_rs = (repo_root / "software/foc-fast-core/src/motor/chain_current.rs").read_text(encoding="utf-8")

    # Verify Backward Euler order: candidate_v = integral_v + ki*e*dt; out_v = p_v + candidate_v
    assert "let step_v = self.ki_v_per_a_s * error_amps * dt_s;" in pid_rs
    assert "let candidate_v = self.integral_v + step_v;" in pid_rs
    assert "let out_v = p_v + candidate_v;" in pid_rs
    assert "self.preload_v(output_v - proportional_v);" in pid_rs

    # Confirm mathematically: I[k] = I[k-1] + Ki*Ts*e[k], u[k] = Kp*e[k] + I[k]
    # Taking Z-transform: I(z) = (Ki*Ts*z)/(z - 1) * E(z) => C(z) = Kp + Ki*Ts*z/(z - 1) (Backward Euler, NOT Forward Euler!)
    # Check decoupling signs and BEMF feedforward
    assert "let dec_vd = i_dq.q_amps * omega_e_rad_s * self.params.lq_h;" in cur_rs
    assert "let dec_vq = i_dq.d_amps * omega_e_rad_s * self.params.ld_h;" in cur_rs
    assert "let dec_bemf = omega_e_rad_s * self.params.flux_wb;" in cur_rs
    assert "let vd_unclamped = pi_d.voltage_v - dec_vd;" in cur_rs
    assert "let vq_unclamped = pi_q.voltage_v + dec_vq + dec_bemf;" in cur_rs
    assert "const MAX_VOLTS_PER_VBUS: f32 = (2.0 * hw::D_MAX - 1.0) * INV_SQRT3;" in cur_rs
    assert "let vd_v = clamp_symmetric(vd_unclamped, max_v_mag);" in cur_rs
    assert "let remaining_v2 = max_v_mag * max_v_mag - vd_v * vd_v;" in cur_rs
    assert "back_calculate_integral_from_p(vd_v + dec_vd, pi_d.proportional_v);" in cur_rs
    assert "back_calculate_integral_from_p(vq_v - dec_vq - dec_bemf, pi_q.proportional_v);" in cur_rs

    vmax = (2.0 * d_max - 1.0) / math.sqrt(3.0) * vbus
    assert_close(vmax, 8.313843876330611, 1e-9, "V_max")
    omega_e_nom = rpm_nom * 2.0 * math.pi / 60.0 * p_pairs
    bemf_nom = omega_e_nom * flux_wb
    print(
        f"[OK] chain_pid.rs & chain_current.rs: Backward Euler C(z)=Kp + Ki*Ts*z/(z-1) verified "
        f"(corrects OMP mislabel 'forward Euler'); V_max={vmax:.5f} V; "
        f"at 504 rpm: omega_e={omega_e_nom:.2f} rad/s, BEMF={bemf_nom:.3f} V (vs V_max={vmax:.3f} V)"
    )

    # 4. Reference docs: thesis proposal, TN109.pdf p.2, YHorizon-JM guide
    kaiti_path = resolve_doc(repo_root, main_root, "docs/paper/开题/开题报告_同步版.md")
    kaiti_lines = kaiti_path.read_text(encoding="utf-8").splitlines()
    kaiti_slice = "\n".join(kaiti_lines[297:303])  # lines 298-303 (1-indexed)
    assert "幅值最优" in kaiti_slice and "2T_{d,\\mathrm{tot}}" in kaiti_slice
    assert "23.8" in kaiti_slice and "51600" in kaiti_slice and "15.9" in kaiti_slice and "34400" in kaiti_slice

    # Verify TN109 formula values for WK4310H
    kp_mo_10 = l_h / (2.0 * 1.0 * ts)
    ki_mo_10 = r_ohm / (2.0 * 1.0 * ts)
    kp_mo_15 = l_h / (2.0 * 1.5 * ts)
    ki_mo_15 = r_ohm / (2.0 * 1.5 * ts)
    assert_close(kp_mo_10, 23.8, 1e-6, "TN109 1.0Ts Kp")
    assert_close(ki_mo_10, 51600.0, 1e-6, "TN109 1.0Ts Ki")
    assert_close(kp_mo_15, 15.8666666667, 1e-6, "TN109 1.5Ts Kp")
    assert_close(ki_mo_15, 34400.0, 1e-6, "TN109 1.5Ts Ki")

    import pymupdf

    tn109_path = resolve_doc(repo_root, main_root, "docs/paper/参考论文/TN109.pdf")
    doc = pymupdf.open(str(tn109_path))
    p2_text = doc[1].get_text()
    assert "magnitude optimum" in p2_text.lower()
    assert "2Td,tot" in p2_text and "22" in p2_text and "330" in p2_text

    yh_path = resolve_doc(repo_root, main_root, "docs/ref/YHorizon-JM/guide/current-loop.md")
    yh_text = yh_path.read_text(encoding="utf-8")
    assert "425 Hz" in yh_text and "350 Hz" in yh_text and "1.5 kHz" in yh_text
    assert "6.36" in yh_text and "13779" in yh_text
    kp_425 = l_h * (2.0 * math.pi * 425.0)
    ki_425 = r_ohm * (2.0 * math.pi * 425.0)
    kp_350 = l_h * (2.0 * math.pi * 350.0)
    ki_350 = r_ohm * (2.0 * math.pi * 350.0)
    assert_close(kp_425, 6.35544, 1e-3, "YH 425 Hz Kp")
    assert_close(ki_425, 13779.025, 1e-3, "YH 425 Hz Ki")
    print(
        f"[OK] Reference docs verified: TN109 MO 1.5Ts=(Kp={kp_mo_15:.2f}, Ki={ki_mo_15:.0f}), "
        f"1.0Ts=(Kp={kp_mo_10:.2f}, Ki={ki_mo_10:.0f}); "
        f"YHorizon 350Hz=(Kp={kp_350:.2f}, Ki={ki_350:.0f}), 425Hz=(Kp={kp_425:.2f}, Ki={ki_425:.0f})"
    )
    print("[PASS] All input facts independently verified against source code & docs.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
