#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# dependencies = ["matplotlib"]
# ///
"""毕业论文 E0–E5 主机 SIL 数据 → 印刷级 PNG(300 DPI) + 矢量 PDF。

    uv run tools/plot_thesis_sim.py <csv_dir> <out_dir>

输入列契约由 `software/sim-replay` 的导出决定；本脚本只读取、不修改数据，
不新增 `pyproject.toml` / `uv.lock`。所有数值来自主机平均模型，非实板证据。
"""

from __future__ import annotations

import csv
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import ticker

FIG_DPI = 300
CW = "#1f77b4"
CO = "#ff7f0e"
CG = "#2ca02c"
CR = "#d62728"
CP = "#9467bd"
GRID = "#dedede"
THRESHOLD_KW = dict(color=CR, ls="--", lw=1.0, zorder=1)

plt.rcParams.update({
    "font.family": "sans-serif",
    "font.sans-serif": ["Microsoft YaHei", "SimHei", "SimSun", "DejaVu Sans"],
    "axes.unicode_minus": False,
    "font.size": 10,
    "axes.labelsize": 10,
    "axes.titlesize": 11,
    "legend.fontsize": 8.5,
    "xtick.labelsize": 9,
    "ytick.labelsize": 9,
    "figure.facecolor": "white",
    "axes.facecolor": "white",
    "savefig.facecolor": "white",
    "axes.grid": True,
    "grid.color": GRID,
    "grid.linewidth": 0.6,
    "axes.axisbelow": True,
    "axes.spines.top": False,
    "axes.spines.right": False,
    "pdf.fonttype": 42,
})


def read_rows(path: Path) -> list[dict[str, str]]:
    with open(path, newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def col(rows: list[dict[str, str]], key: str, scale: float = 1.0) -> np.ndarray:
    return np.array([float(row[key]) * scale for row in rows])



def rise_ms(rows: list[dict[str, str]]) -> float:
    t = col(rows, "t_ms")
    iq = col(rows, "iq")
    final = iq[-1]
    t10 = t[np.argmax(iq >= 0.1 * final)]
    t90 = t[np.argmax(iq >= 0.9 * final)]
    return float(t90 - t10)


def save(fig, out_dir: Path, name: str) -> list[Path]:
    paths = []
    for suffix in ("png", "pdf"):
        path = out_dir / f"{name}.{suffix}"
        fig.savefig(path, dpi=FIG_DPI if suffix == "png" else None,
                    bbox_inches="tight", facecolor="white")
        paths.append(path)
    plt.close(fig)
    return paths


def fig_e0_current_bw(src: Path, out: Path) -> list[Path]:
    bw = [(1000, 159), (1885, 300), (2199, 350), (2670, 425)]
    fig, axes = plt.subplots(1, 2, figsize=(7.4, 3.1), constrained_layout=True)
    for ax, amps, title in ((axes[0], 900, "0 → 0.9 A（未饱和）"),
                            (axes[1], 1500, "0 → 1.5 A（大信号）")):
        for idx, (w0, hz) in enumerate(bw):
            rows = read_rows(src / f"e0_bw{w0}_iq{amps}ma_wave.csv")
            t, iq = col(rows, "t_ms"), col(rows, "iq")
            tr = rise_ms(rows)
            ax.plot(t, iq, color=plt.cm.viridis(idx / 3.4), lw=1.2,
                    label=f"{hz} Hz  $t_r$={tr:.2f} ms")
        ax.set_xlim(0, 10)
        ax.set_xlabel("时间 $t$ (ms)")
        ax.set_ylabel("q 轴电流 $i_q$ (A)")
        ax.set_title(title)
        ax.legend(loc="lower right", frameon=True, framealpha=0.92)
    ax = axes[1]
    twin = ax.twinx()
    for w0, hz, color in ((2199, 350, CP), (2670, 425, "#8c564b")):
        rows = read_rows(src / f"e0_bw{w0}_iq1500ma_wave.csv")
        twin.plot(col(rows, "t_ms"), col(rows, "vq_v"), color=color, lw=0.8,
                  ls=(0, (4, 2)), alpha=0.85, label=f"$v_q$ {hz} Hz")
    twin.axhline(8.3138, color=CR, ls="--", lw=1.0)
    twin.set_ylabel("$v_q$ (V)")
    twin.set_ylim(0, 9.5)
    twin.legend(loc="lower left", fontsize=7.2, framealpha=0.9)
    ax.annotate("350/425 Hz 撞 8.31 V 电压圆\n→ $t_r$=1.05 ms（反慢于名义）",
                xy=(1.6, 1.48), xytext=(3.2, 1.02), fontsize=8.2, color=CR,
                arrowprops=dict(arrowstyle="->", color=CR, lw=0.9))
    twin.spines["right"].set_visible(True)
    return save(fig, out, "fig1_e0_current_bw")


def _e1_pick(rows, deadtime, case, tls, comp):
    for row in rows:
        if (int(row["deadtime_ns"]) == deadtime and row["case"] == case
                and (row["enable_tls"] == "true") == tls
                and (row["deadtime_comp"] == "true") == comp):
            return row
    raise KeyError((deadtime, case, tls, comp))


def fig_e1_tls_ablation(src: Path, out: Path) -> list[Path]:
    rows = read_rows(src / "e1_summary.csv")
    specs = [
        ("TLS 关闭\npreload 补偿", "120rpm_0.7A", False, True),
        ("TLS 开启\n无补偿", "120rpm_0.7A", True, False),
        ("TLS 开启\n死区补偿", "120rpm_0.7A", True, True),
        ("200 rpm / 0.9 A\nTLS+补偿", "200rpm_0.9A", True, True),
    ]
    fig, (ax_l, ax_r) = plt.subplots(1, 2, figsize=(8.2, 3.3), constrained_layout=True)
    x = np.arange(len(specs))
    width = 0.2
    h2 = {200: [], 500: []}
    h6 = {200: [], 500: []}
    for dt in (200, 500):
        for _, case, tls, comp in specs:
            row = _e1_pick(rows, dt, case, tls, comp)
            h2[dt].append(float(row["iq_h2_after_a"]) * 1e3)
            h6[dt].append(float(row["iq_h6_after_a"]) * 1e3)
    ax_l.bar(x - 1.5 * width, h2[200], width, color=CW, label="h2，200 ns（现值）")
    ax_l.bar(x - 0.5 * width, h2[500], width, color=CW, alpha=0.45, hatch="///",
             edgecolor="white", label="h2，500 ns（历史）")
    ax_l.bar(x + 0.5 * width, h6[200], width, color=CO, label="h6，200 ns（现值）")
    ax_l.bar(x + 1.5 * width, h6[500], width, color=CO, alpha=0.45, hatch="///",
             edgecolor="white", label="h6，500 ns（历史）")
    ax_l.set_xticks(x, [s[0] for s in specs], fontsize=8.5)
    ax_l.set_yscale("log")
    ax_l.set_ylim(0.05, 200)
    ax_l.set_ylabel("相电流谐波幅值 (mA)")
    ax_l.set_title("TLS/死区消融：h2 与 h6")
    ax_l.legend(ncol=2, loc="upper left", fontsize=7.6, framealpha=0.92)

    errs = {200: [], 500: []}
    for dt in (200, 500):
        no_comp = _e1_pick(rows, dt, "120rpm_0.7A", True, False)
        comp = _e1_pick(rows, dt, "120rpm_0.7A", True, True)
        errs[dt] = [float(no_comp["final_gain_error_ppm"]), float(comp["final_gain_error_ppm"])]
    xt = np.array([0.0, 1.0])
    ax_r.bar(xt - 0.19, [errs[200][0], errs[500][0]], 0.36, color=CW,
             label="120 rpm 无补偿 (ppm)")
    ax_r.bar(xt + 0.19, [errs[200][1], errs[500][1]], 0.36, color=CG,
             label="120 rpm 死区补偿 (ppm)")
    ax_r.set_xticks(xt, ["200 ns", "500 ns"])
    ax_r.set_xlabel("死区 $t_{dead}$")
    ax_r.set_ylabel("残余增益误差 (ppm)")
    ax_r.set_ylim(0, 320)
    ax_r.set_title("收敛残差与 3-of-3 窗口塌缩")
    ax_r.legend(loc="upper left", fontsize=7.6, framealpha=0.92)

    ax3 = ax_r.twinx()
    frac200 = float(_e1_pick(rows, 200, "200rpm_0.9A", True, True)["three_of_three_fraction"]) * 100
    frac500 = float(_e1_pick(rows, 500, "200rpm_0.9A", True, True)["three_of_three_fraction"]) * 100
    ax3.plot(xt, [frac200, frac500], marker="s", ms=6, color="#17becf", lw=1.4,
             label="200 rpm 3-of-3 (%)")
    ax3.set_ylabel("200 rpm / 0.9 A 3-of-3 窗口占比 (%)", color="#117a8b")
    ax3.set_ylim(0, 2.6)
    ax3.tick_params(axis="y", colors="#117a8b")
    ax3.spines["right"].set_visible(True)
    for xi, val, dy in zip(xt, [frac200, frac500], (-14, 8)):
        ax3.annotate(f"{val:.1f}%", (xi, val), textcoords="offset points",
                     xytext=(6, dy), fontsize=8.4, color="#117a8b",
                     bbox=dict(facecolor="white", edgecolor="none", pad=1.5))
    ax3.legend(loc="upper right", fontsize=7.6, framealpha=0.92)
    return save(fig, out, "fig2_e1_tls_ablation")


def fig_e2_mit_step(src: Path, out: Path) -> list[Path]:
    fig, (ax_l, ax_r) = plt.subplots(1, 2, figsize=(7.6, 3.2), constrained_layout=True)
    left = [
        ("kp1.0_kd0.0", "kd/kd_crit=0.0", 0),
        ("kp1.0_kd0.5", "kd/kd_crit=0.5", 1),
        ("kp1.0_kd1.0", "kd/kd_crit=1.0", 2),
        ("kp1.0_kd1.0_tauff0.05", "$\\tau_{ff}$=0.05 N·m", 3),
    ]
    for stem, label, idx in left:
        rows = read_rows(src / f"e2_{stem}_wave.csv")
        ax_l.plot(col(rows, "t_ms"), col(rows, "theta_mech"),
                  color=plt.cm.tab10(idx), lw=1.2, label=label)
    ax_l.axhline(0.02, color="k", ls="--", lw=1.0, label="参考 $\\theta_d$=0.02 rad")
    ax_l.axhline(0.0, color="#999999", ls=":", lw=0.8)
    ax_l.set_xlim(0, 120)
    ax_l.set_ylim(-0.06, 0.025)
    ax_l.set_xlabel("时间 $t$ (ms)")
    ax_l.set_ylabel("位置 $\\theta$ (rad)")
    ax_l.set_title("$k_p$=1：阻尼与 $\\tau_{ff}$ 消静差")
    ax_l.legend(loc="upper center", bbox_to_anchor=(0.5, -0.22),
                ncol=3, fontsize=7.3, frameon=False)
    ax_l.annotate("纯 MIT 静差 $-load/k_p\\approx-0.050$ rad", xy=(100, -0.0303),
                  xytext=(58, -0.046), fontsize=8.0,
                  arrowprops=dict(arrowstyle="->", lw=0.8, color="#444444"))
    ax_l.text(78, 0.0168, "$\\tau_{ff}$=0.05 N·m → $e_{ss}\\approx 0$",
              fontsize=8.2, color=CR)

    right = [("kp0.5_kd1.0", 0.5, 0), ("kp1.0_kd1.0", 1.0, 1), ("kp2.0_kd1.0", 2.0, 2)]
    for stem, kp, idx in right:
        rows = read_rows(src / f"e2_{stem}_wave.csv")
        ax_r.plot(col(rows, "t_ms"), col(rows, "theta_mech"),
                  color=plt.cm.tab10(idx), lw=1.2, label=f"$k_p$={kp}")
        ax_r.annotate(f"$e_{{ss}}$={-0.05 / kp:+.3f}", xy=(190, -0.05 / kp),
                      fontsize=8.0, color=plt.cm.tab10(idx), ha="right", va="bottom")
    ax_r.axhline(0.02, color="k", ls="--", lw=1.0, label="参考 $\\theta_d$=0.02 rad")
    ax_r.set_xlim(0, 200)
    ax_r.set_xlabel("时间 $t$ (ms)")
    ax_r.set_ylabel("位置 $\\theta$ (rad)")
    ax_r.set_title("$kd/kd_{crit}$=1：$k_p$ 与 $e_{ss}=-load/k_p$")
    ax_r.legend(loc="upper center", bbox_to_anchor=(0.5, -0.22), ncol=2, fontsize=7.6, frameon=False)
    return save(fig, out, "fig3_e2_mit_step")


def fig_e3_mt6701(src: Path, out: Path) -> list[Path]:
    fig, (ax_l, ax_r) = plt.subplots(1, 2, figsize=(7.8, 3.3), constrained_layout=True)
    curves = [
        ("e3_ideal_kp1.0_kd1.0_wave.csv", "理想编码器 $k_p$=1.0", CG, "-"),
        ("e3_mt6701_kp1.0_kd1.0_wave.csv", "MT6701 $k_p$=1.0", CO, "-"),
        ("e3_ideal_kp2.0_kd1.0_wave.csv", "理想编码器 $k_p$=2.0", CG, "--"),
        ("e3_mt6701_kp2.0_kd1.0_wave.csv", "MT6701 $k_p$=2.0（失稳）", CR, "-"),
    ]
    for name, label, color, ls in curves:
        rows = read_rows(src / name)
        ax_l.plot(col(rows, "t_ms"), col(rows, "theta_mech"), color=color,
                  ls=ls, lw=1.0 if ls == "--" else 1.3, label=label)
    ax_l.axhline(0.02, color="k", ls="--", lw=1.0, label="参考 $\\theta_d$")
    ax_l.set_xlim(0, 500)
    ax_l.set_ylim(-0.04, 0.025)
    ax_l.set_xlabel("时间 $t$ (ms)")
    ax_l.set_ylabel("位置 $\\theta$ (rad)")
    ax_l.set_title("2 kHz/1 帧延迟编码器：稳定边界")
    ax_l.legend(loc="upper center", bbox_to_anchor=(0.5, -0.22),
                ncol=3, fontsize=7.3, frameon=False)
    ax_l.annotate("MT6701 $k_p$=2.0：40.1 mrad 极限环", xy=(430, 0.004),
                  xytext=(30, 0.0125), fontsize=8.2, color=CR,
                  bbox=dict(facecolor="white", alpha=0.85, edgecolor="none", pad=1.5),
                  arrowprops=dict(arrowstyle="->", lw=0.9, color=CR))

    rows = read_rows(src / "e3_summary.csv")
    kps = np.array([0.5, 1.0, 2.0, 4.0, 8.0])
    for enc, color, marker in (("ideal", CG, "o"), ("mt6701", CR, "s")):
        for ratio, ls in ((0.5, "--"), (1.0, "-")):
            vals = []
            for kp in kps:
                hit = next(r for r in rows if r["encoder"] == enc
                           and abs(float(r["kp"]) - kp) < 1e-9
                           and abs(float(r["kd_ratio"]) - ratio) < 1e-9)
                vals.append(float(hit["tail_pp_rad"]) * 1e3)
            ax_r.plot(kps, vals, marker=marker, ms=4, color=color, ls=ls, lw=1.2,
                      label=f"{'MT6701' if enc == 'mt6701' else '理想'} $kd/kd_{{crit}}$={ratio}")
    ax_r.axhline(5.0, color=CR, ls="--", lw=1.1)
    ax_r.text(0.52, 6.2, "稳定阈值 5 mrad", color=CR, fontsize=8.2)
    ax_r.set_xscale("log")
    ax_r.set_yscale("log")
    ax_r.set_xticks(kps)
    ax_r.xaxis.set_major_formatter(ticker.FixedFormatter([f"{k:g}" for k in kps]))
    ax_r.xaxis.set_minor_formatter(ticker.NullFormatter())
    ax_r.set_xlabel("刚度 $k_p$ (N·m/rad)")
    ax_r.set_ylabel("尾振荡 $tail_{pp}$ (mrad)")
    ax_r.set_title("$k_{p,max}$：理想 8.0 → MT6701 1.0")
    ax_r.legend(fontsize=7.3, ncol=2, loc="upper center",
                bbox_to_anchor=(0.5, -0.22), frameon=False)
    ax_r.annotate("$k_{p,max}$=1.0", xy=(1.0, 0.42), xytext=(1.08, 0.22),
                  fontsize=8.2, color=CR,
                  bbox=dict(facecolor="white", edgecolor="none", pad=1.0),
                  arrowprops=dict(arrowstyle="->", lw=0.8, color=CR))
    return save(fig, out, "fig4_e3_mt6701_stability")


def fig_e4_triple_limit(src: Path, out: Path) -> list[Path]:
    loads = (0.00, 0.05, 0.12)
    colors = plt.cm.viridis([0.15, 0.55, 0.9])
    fig, axes = plt.subplots(2, 2, figsize=(7.8, 5.4), constrained_layout=True)
    panels = [
        (axes[0, 0], "theta_mech", "位置 $\\theta$ (rad)", None),
        (axes[0, 1], "omega_mech_rpm", "机械转速 $\\omega$ (rpm)", 320.0),
        (axes[1, 0], "iq", "q 轴电流 $i_q$ (A)", 1.9),
        (axes[1, 1], "vq_v", "q 轴电压 $v_q$ (V)", 8.3138),
    ]
    for ax, key, ylabel, ref in panels:
        for idx, load in enumerate(loads):
            for tag, ls, lw in (("MIT", "-", 1.35), ("wide", "--", 0.95)):
                rows = read_rows(src / f"e4_{tag}_load{load:.2f}_wave.csv")
                ax.plot(col(rows, "t_ms"), col(rows, key), color=colors[idx],
                        ls=ls, lw=lw,
                        label=f"{tag} {load:.2f} N·m" if key == "theta_mech" else None)
        if ref is not None:
            ax.axhline(ref, **THRESHOLD_KW)
        ax.set_xlim(0, 50)
        ax.set_xlabel("时间 $t$ (ms)")
        ax.set_ylabel(ylabel)
    axes[0, 0].legend(fontsize=7.2, ncol=2, loc="lower right", framealpha=0.92)
    axes[0, 1].text(31, 322, "320 rpm", color=CR, fontsize=8.2, va="bottom")
    axes[1, 0].text(31, 1.93, "MIT 限幅 1.9 A", color=CR, fontsize=8.2, va="bottom")
    axes[1, 1].text(24, 8.36, "电压圆 8.31 V", color=CR, fontsize=8.2, va="bottom")
    axes[1, 1].annotate("MIT 电压饱和拍：36 / 42 / 59", xy=(8, 8.31),
                        xytext=(14, 7.0), fontsize=8.0,
                        arrowprops=dict(arrowstyle="->", lw=0.8))
    axes[0, 1].set_ylim(-20, 345)
    axes[1, 0].set_ylim(0, 2.15)
    fig.suptitle("$k_p$=4, $\\theta_d$=0.20 rad：torque/current/voltage 三重限幅（MIT 实线 vs wide 虚线）",
                 fontsize=10.5)
    return save(fig, out, "fig5_e4_triple_limit")


def _status_counts(text: str) -> list[int]:
    return [int(v) for v in text.split("/")]


def fig_e5_coupling(src: Path, out: Path) -> list[Path]:
    fig, (ax_l, ax_r) = plt.subplots(1, 2, figsize=(8.0, 3.3), constrained_layout=True)
    for name, label, color in (("e5_A_wave.csv", "A：MIT 静止持位", CW),
                               ("e5_B_wave.csv", "B：MIT 动态轨迹", CO),
                               ("e5_C_wave.csv", "C：固定 DQ 标定", CG)):
        rows = read_rows(src / name)
        ax_l.plot(col(rows, "t_ms"), col(rows, "gain_err_ppm", 1.0),
                  color=color, lw=1.0, label=label)
    ax_l.axhline(153.0, color=CR, ls="--", lw=1.0)
    ax_l.text(300, 182, "153 ppm（C 收敛）", color=CR, fontsize=8.2)
    ax_l.text(20, 3.4e4, "A/B 恒 28803 ppm", color="#444444", fontsize=8.2)
    ax_l.set_yscale("log")
    ax_l.set_ylim(10, 6e4)
    ax_l.set_xlim(0, 800)
    ax_l.set_xlabel("时间 $t$ (ms)")
    ax_l.set_ylabel("增益误差 $gain_{err}$ (ppm)")
    ax_l.set_title("3 mA 噪声下在线标定耦合")
    ax_l.legend(loc="upper center", bbox_to_anchor=(0.5, -0.22),
                ncol=3, fontsize=7.3, frameon=False)

    rows = read_rows(src / "e5_summary.csv")
    cases = [r["case"] for r in rows]
    promos = [int(r["promotions"]) for r in rows]
    counts = [_status_counts(r["status_counts"]) for r in rows]
    insuff = [c[1] for c in counts]
    holdout = [c[4] for c in counts]
    pending = [c[5] for c in counts]
    x = np.arange(len(cases))
    w = 0.2
    series = [
        ("promotions", promos, CW),
        ("InsufficientPe", insuff, CP),
        ("HoldoutRejected", holdout, CO),
        ("ConsistentPending", pending, CG),
    ]
    for idx, (label, vals, color) in enumerate(series):
        bars = ax_r.bar(x + (idx - 1.5) * w, vals, w, color=color, label=label)
        for bar, val in zip(bars, vals):
            ax_r.text(bar.get_x() + bar.get_width() / 2, val + 0.8, str(val),
                      ha="center", va="bottom", fontsize=7.8)
    ax_r.set_xticks(x, ["A\nMIT 静止", "B\nMIT 轨迹", "C\n固定 DQ"], fontsize=8.2)
    ax_r.set_ylim(0, 70)
    ax_r.set_ylabel("窗口 / 晋升计数")
    ax_r.set_title("窗口统计：仅 C 完成晋升")
    ax_r.legend(fontsize=7.3, ncol=2, loc="upper center",
                bbox_to_anchor=(0.5, -0.22), frameon=False)
    return save(fig, out, "fig6_e5_mit_tls_coupling")


def main(argv: list[str]) -> int:
    if len(argv) != 2:
        print("usage: uv run tools/plot_thesis_sim.py <csv_dir> <out_dir>", file=sys.stderr)
        return 2
    src, out = Path(argv[0]), Path(argv[1])
    if not src.is_dir():
        print(f"CSV 目录不存在: {src}", file=sys.stderr)
        return 2
    out.mkdir(parents=True, exist_ok=True)

    produced: list[Path] = []
    for builder in (fig_e0_current_bw, fig_e1_tls_ablation, fig_e2_mit_step,
                    fig_e3_mt6701, fig_e4_triple_limit, fig_e5_coupling):
        paths = builder(src, out)
        produced.extend(paths)
        for path in paths:
            print(f"wrote {path} ({path.stat().st_size} B)")

    empty = [p for p in produced if p.stat().st_size == 0]
    if empty:
        print(f"空文件: {empty}", file=sys.stderr)
        return 1
    print(f"OK: {len(produced)} files ({len(produced) // 2} figures, PNG+PDF)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
