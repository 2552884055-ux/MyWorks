#!/usr/bin/env python3
"""Generate Chinese/English Master's thesis ablation figure comparing REVE fusion
without vs. with IMU backward-propagation delay compensation.

Outputs PDF (vector), SVG (vector), and 600 DPI PNG simultaneously.
"""

import argparse
import json
import math
import os
import sys

import matplotlib.pyplot as plt
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from thesis_plot_style import (
    FIG_FULL_W,
    MM_TO_IN,
    THESIS_STYLE,
    add_sublabel,
    apply_thesis_style,
    format_axes,
    save_thesis_figure,
    style_legend,
)

TEXTS = {
    "zh": {
        "time": r"时间 ($\mathrm{s}$)",
        "nis": r"归一化新息平方 NIS ($\chi^2$)",
        "cdf": "累积分布概率 CDF",
        "sub_a": "(a) 延迟补偿前后 NIS 时序对比",
        "sub_b": r"(b) NIS 累积分布与理论 $\chi^2(3)$ 对比",
        "thr": lambda thr: rf"门限 ($\chi^2_{{\mathrm{{thr}}}}={thr:.1f}$)",
        "no_comp": lambda p: f"无延迟补偿 ({p:.1f}%)",
        "with_comp": lambda p: f"IMU 延迟补偿 ({p:.1f}%)",
        "no_comp_cdf": lambda m: rf"无补偿 (中位 ${m:.2f}$)",
        "with_comp_cdf": lambda m: rf"IMU 补偿 (中位 ${m:.2f}$)",
        "theory_cdf": r"理论 $\chi^2(3)$ (中位 $2.37$)",
    },
    "en": {
        "time": r"Time ($\mathrm{s}$)",
        "nis": r"NIS ($\chi^2$)",
        "cdf": "Empirical CDF",
        "sub_a": "(a) NIS sequence before/after delay comp.",
        "sub_b": r"(b) NIS CDF vs. theoretical $\chi^2(3)$",
        "thr": lambda thr: rf"Threshold (${thr:.1f}$)",
        "no_comp": lambda p: f"No comp. ({p:.1f}%)",
        "with_comp": lambda p: f"IMU comp. ({p:.1f}%)",
        "no_comp_cdf": lambda m: rf"No comp. (med ${m:.2f}$)",
        "with_comp_cdf": lambda m: rf"IMU comp. (med ${m:.2f}$)",
        "theory_cdf": r"Theory $\chi^2(3)$ (med $2.37$)",
    },
}


def chi2_3_cdf(x_arr):
    out = np.zeros_like(x_arr, dtype=float)
    for i, x in enumerate(x_arr):
        if x > 0.0:
            out[i] = math.erf(math.sqrt(0.5 * x)) - math.sqrt(2.0 * x / math.pi) * math.exp(-0.5 * x)
    return out


def plot_delay_comp_ablation(no_comp_dir, comp_dir, out_dir, lang="zh", dpi=600, formats=("png", "pdf", "svg")):
    apply_thesis_style(lang=lang, verbose=True)
    txt = TEXTS[lang]

    d0 = np.load(os.path.join(no_comp_dir, "raw_data.npz"))
    d1 = np.load(os.path.join(comp_dir, "raw_data.npz"))
    with open(os.path.join(comp_dir, "metrics_summary.json"), "r", encoding="utf-8") as f:
        m1 = json.load(f)

    chi2_thr = float(m1["chi2_thr"])

    t0, acc0, v0 = d0["chi2_t_rel"], d0["chi2_acc"].astype(bool), d0["chi2_val"]
    t1, acc1, v1 = d1["chi2_t_rel"], d1["chi2_acc"].astype(bool), d1["chi2_val"]
    p0 = 100.0 * float(np.mean(acc0)) if len(acc0) else 0.0
    p1 = 100.0 * float(np.mean(acc1)) if len(acc1) else 0.0
    med0 = float(np.median(v0)) if len(v0) else 0.0
    med1 = float(np.median(v1)) if len(v1) else 0.0

    fig, (ax1, ax2) = plt.subplots(
        1, 2,
        figsize=(FIG_FULL_W, 64.0 * MM_TO_IN),
        gridspec_kw={"width_ratios": [1.08, 1.0], "wspace": 0.25},
    )

    # (a) NIS time-series comparison
    ax1.axhline(chi2_thr, **THESIS_STYLE["threshold"], label=txt["thr"](chi2_thr), zorder=2)
    ax1.scatter(
        t0, v0,
        color="#1B3B6F", marker="o", s=10.0, alpha=0.50, edgecolors="none",
        label=txt["no_comp"](p0), zorder=3,
    )
    ax1.scatter(
        t1, v1,
        color="#D94E28", marker="^", s=11.0, alpha=0.78, edgecolors="none",
        label=txt["with_comp"](p1), zorder=4,
    )
    ax1.set_xlabel(txt["time"])
    ax1.set_ylabel(txt["nis"])
    ymax = max(22.0, float(max(np.max(v0), np.max(v1))) * 1.18)
    ax1.set_ylim(-0.6, ymax)
    ax1.margins(x=0.03)
    format_axes(ax1)
    add_sublabel(ax1, txt["sub_a"], position="bottom_center", y_offset=-0.22)
    style_legend(ax1, loc="upper right", ncol=1)

    # (b) Empirical CDF vs theoretical chi2(3) CDF
    xs = np.linspace(0.0, max(18.0, chi2_thr + 2.0), 400)
    ax2.plot(xs, chi2_3_cdf(xs), **THESIS_STYLE["reference"], label=txt["theory_cdf"], zorder=2)

    s0 = np.sort(v0)
    y0 = np.arange(1, len(s0) + 1) / float(len(s0))
    ax2.plot(s0, y0, **THESIS_STYLE["fastlio2"], label=txt["no_comp_cdf"](med0), zorder=3)

    s1 = np.sort(v1)
    y1 = np.arange(1, len(s1) + 1) / float(len(s1))
    ax2.plot(s1, y1, **THESIS_STYLE["proposed"], label=txt["with_comp_cdf"](med1), zorder=4)

    ax2.axvline(chi2_thr, color="#888888", linestyle=":", linewidth=0.85, zorder=1)
    ax2.set_xlabel(txt["nis"])
    ax2.set_ylabel(txt["cdf"])
    ax2.set_xlim(0.0, max(18.0, chi2_thr + 2.0))
    ax2.set_ylim(0.0, 1.03)
    format_axes(ax2)
    add_sublabel(ax2, txt["sub_b"], position="bottom_center", y_offset=-0.22)
    style_legend(ax2, loc="lower right", ncol=1)

    fig.subplots_adjust(left=0.10, right=0.985, top=0.96, bottom=0.22)
    saved = save_thesis_figure(fig, os.path.join(out_dir, "06_delay_comp_ablation"), dpi=dpi, formats=formats)
    plt.close(fig)
    print("Figure 06 saved: " + ", ".join(f"{ext.upper()}={os.path.basename(p)}" for ext, p in saved.items()))
    return saved


def main():
    parser = argparse.ArgumentParser(description="Plot IMU delay-compensation ablation figure.")
    parser.add_argument("--no-comp-dir", required=True)
    parser.add_argument("--comp-dir", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--lang", choices=["zh", "en"], default="zh")
    parser.add_argument("--dpi", type=int, default=600)
    args = parser.parse_args()
    plot_delay_comp_ablation(args.no_comp_dir, args.comp_dir, args.out_dir, lang=args.lang, dpi=args.dpi)


if __name__ == "__main__":
    main()
