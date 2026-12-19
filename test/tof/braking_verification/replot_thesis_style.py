#!/usr/bin/env python3
"""
按《刘海洋_硕士论文_初稿.docx》现有插图（图6.3/图6.8/图6.10）完全一致的视觉风格
重新绘制 6.3.2 四向 ToF 近障制动约束验证图（直接读取无损 raw_data.npz）。
"""
import json
import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties

sys.path.insert(0, "/home/orangepi/MyWorks/test/integration/mid360_reve/scripts")
from thesis_plot_style import apply_thesis_style

CJK_FONT_PATH = os.path.expanduser("~/.local/share/fonts/NotoSerifCJKsc-Regular.otf")


def get_cjk_font(size=10.0):
    return FontProperties(fname=CJK_FONT_PATH, size=size)

BASE_DIR = "/home/orangepi/MyWorks/test/tof/braking_verification"
ARCHIVE_DIR = "/home/orangepi/MyWorks/test/thesis_experiments/6.3.2_tof_latency_braking"

# 与论文图6.3 / 图6.8 / 图6.10 严格一致的配色与字号
NAVY = "#1B3F6B"
BRICK = "#C0451E"
CHARCOAL = "#1A1A1A"
GRAY = "#6E6E6E"
SHADE = "#E8EEF5"
GRID_COLOR = "#D0D7DE"


def apply_paper_exact_style():
    apply_thesis_style("zh")
    plt.rcParams.update({
        "axes.linewidth": 1.05,
        "xtick.direction": "in",
        "ytick.direction": "in",
        "xtick.major.width": 1.0,
        "ytick.major.width": 1.0,
        "xtick.major.size": 3.5,
        "ytick.major.size": 3.5,
        "xtick.top": False,
        "ytick.right": False,
        "grid.color": GRID_COLOR,
        "grid.linestyle": "--",
        "grid.linewidth": 0.65,
        "grid.alpha": 0.9,
        "legend.frameon": False,
        "axes.labelsize": 10.0,
        "xtick.labelsize": 9.2,
        "ytick.labelsize": 9.2,
        "legend.fontsize": 9.0,
    })


def style_2d_axis(ax, fp_label, ylabel, xlabel=None):
    ax.grid(True, linestyle="--", color=GRID_COLOR, linewidth=0.65, alpha=0.9)
    ax.set_axisbelow(True)
    for spine in ax.spines.values():
        spine.set_linewidth(1.05)
        spine.set_color("#000000")
    ax.tick_params(axis="both", which="major", direction="in", top=False, right=False, length=3.5, width=1.0)
    ax.set_ylabel(ylabel, fontproperties=fp_label, labelpad=4)
    if xlabel is not None:
        ax.set_xlabel(xlabel, fontproperties=fp_label, labelpad=4)


def save_all(fig, stem):
    for d in [os.path.join(BASE_DIR, "figures"), os.path.join(ARCHIVE_DIR, "figures")]:
        os.makedirs(d, exist_ok=True)
        fig.savefig(os.path.join(d, f"{stem}.png"), dpi=600, bbox_inches="tight", facecolor="white")
        fig.savefig(os.path.join(d, f"{stem}.svg"), bbox_inches="tight", facecolor="white")
        fig.savefig(os.path.join(d, f"{stem}.pdf"), bbox_inches="tight", facecolor="white")


def main():
    apply_paper_exact_style()
    fp_cjk = get_cjk_font(size=10.0)
    fp_leg = get_cjk_font(size=9.0)
    fp_ann = get_cjk_font(size=8.8)

    data = np.load(os.path.join(BASE_DIR, "data", "raw_data.npz"))
    with open(os.path.join(BASE_DIR, "metrics.json"), "r", encoding="utf-8") as f:
        metrics = json.load(f)

    # ------------------------------------------------------------------
    # 图1：v0 = 0.50 m/s 四联动态过程图（与图6.8风格完全一致）
    # ------------------------------------------------------------------
    prefix = "v050_"
    t = data[prefix + "t"]
    d_true = data[prefix + "d_true"]
    d_tof = data[prefix + "d_tof"]
    v_actual = data[prefix + "v_act"]
    v_cap = data[prefix + "v_cap"]
    a_cmd = data[prefix + "a_cmd"]
    a_actual = data[prefix + "a_act"]

    rec050 = [r for r in metrics["multi_speed_braking"] if abs(r["v_cmd_mps"] - 0.50) < 1e-3][0]
    t_trig = rec050["t_trig_s"]
    t_stop = rec050["t_stop_s"]

    fig, axes = plt.subplots(4, 1, figsize=(6.2, 6.8), sharex=True)
    fig.patch.set_facecolor("white")

    # (a) 障碍物距离
    ax = axes[0]
    ax.axvspan(t_trig, t_stop, color=SHADE, alpha=0.85, zorder=0)
    ax.plot(t, d_true, color=NAVY, linewidth=1.3, label="真实间距")
    ax.plot(t, d_tof, color=BRICK, linestyle="--", linewidth=1.2, label="ToF 测距")
    ax.axhline(0.35, color=GRAY, linestyle=":", linewidth=1.0, label="安全停障距离 0.35 m")
    style_2d_axis(ax, fp_cjk, "障碍物距离 (m)")
    ax.legend(loc="upper right", ncol=3, frameon=False, prop=fp_leg, handlelength=1.8, columnspacing=1.0)
    ax.set_ylim(0.15, max(d_true) * 1.12)

    # (b) 速度上限与实际速度
    ax = axes[1]
    ax.axvspan(t_trig, t_stop, color=SHADE, alpha=0.85, zorder=0)
    ax.plot(t, np.minimum(v_cap, 1.0), color=NAVY, linewidth=1.3, label="速度上限 $v_{\\max}$")
    ax.plot(t, v_actual, color=BRICK, linestyle="--", linewidth=1.35, label="实际前向速度")
    style_2d_axis(ax, fp_cjk, "前向速度 (m/s)")
    ax.legend(loc="upper right", ncol=2, frameon=False, prop=fp_leg, handlelength=1.8, columnspacing=1.2)
    ax.set_ylim(-0.04, 1.12)

    # (c) 制动加速度指令与实际加速度
    ax = axes[2]
    ax.axvspan(t_trig, t_stop, color=SHADE, alpha=0.85, zorder=0)
    ax.axhline(0.0, color=GRAY, linestyle=":", linewidth=0.85)
    ax.plot(t, a_cmd, color=NAVY, linewidth=1.25, label="制动指令加速度")
    ax.plot(t, a_actual, color=BRICK, linestyle="--", linewidth=1.3, label="机体实际加速度")
    style_2d_axis(ax, fp_cjk, "前向加速度 (m/s$^2$)")
    ax.legend(loc="upper right", ncol=2, frameon=False, prop=fp_leg, handlelength=1.8, columnspacing=1.2)
    ax.set_ylim(-0.72, 0.72)

    # (d) 俯仰角响应（与 px4ctrl 姿态指令对应）
    pitch = data[prefix + "pitch_deg"] if (prefix + "pitch_deg") in data else np.degrees(np.arctan2(-a_actual, 9.81))
    ax = axes[3]
    ax.axvspan(t_trig, t_stop, color=SHADE, alpha=0.85, zorder=0)
    ax.axhline(0.0, color=GRAY, linestyle=":", linewidth=0.85)
    ax.plot(t, pitch, color=BRICK, linewidth=1.3, label="机体俯仰角")
    style_2d_axis(ax, fp_cjk, "俯仰角 (°)", xlabel="时间 (s)")
    ax.legend(loc="upper right", frameon=False, prop=fp_leg, handlelength=1.8)
    ax.set_xlim(t[0], t[-1])

    plt.tight_layout(h_pad=0.45)
    save_all(fig, "01_braking_process_4panel")
    plt.close(fig)

    # ------------------------------------------------------------------
    # 图2：多初速制动性能对比（采用图6.10极简点图 + 图6.3曲线双面板风格）
    # ------------------------------------------------------------------
    trials = metrics["multi_speed_braking"]
    v0s = np.array([r["v_cmd_mps"] for r in trials])
    d_act = np.array([r["braking_dist_act_m"] for r in trials])
    d_the = np.array([r["braking_dist_theory_m"] for r in trials])
    d_clr = np.array([r["residual_clearance_m"] for r in trials])
    a_pk = np.array([r["a_brk_peak_mps2"] for r in trials])

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(6.2, 2.75))
    fig.patch.set_facecolor("white")

    # 左图：不同初始速度下的实际制动距离 vs 理论制动距离（图6.3闭合黑框+无框图例风）
    v_dense = np.linspace(0.15, 0.75, 100)
    d_curve = v_dense * 0.30 + (v_dense ** 2) / (2.0 * 0.30)
    ax1.plot(v_dense, d_curve, color=NAVY, linewidth=1.35, label="理论制动距离")
    ax1.scatter(v0s, d_act, color=BRICK, marker="D", s=34, zorder=5, label="实际制动距离")
    for xv, yv in zip(v0s, d_act):
        dy = 8 if xv > 0.65 else -13
        dx = -10 if xv > 0.65 else 0
        ax1.annotate(f"{yv:.3f}", (xv, yv), textcoords="offset points", xytext=(dx, dy),
                     fontsize=8.2, color=BRICK, ha="center")
    style_2d_axis(ax1, fp_cjk, "制动距离 (m)", xlabel="初始前向速度 (m/s)")
    ax1.legend(loc="upper left", frameon=False, prop=fp_leg, handlelength=1.6)
    ax1.set_xlim(0.14, 0.76)
    ax1.set_ylim(0.0, 1.35)

    # 右图：图6.10 极简克利夫兰点图（各初速下最终停障净空）
    y_pos = np.arange(len(v0s))
    ax2.axvline(0.35, color=NAVY, linestyle="--", linewidth=1.1, label="安全阈值 0.35 m")
    ax2.scatter(d_clr, y_pos, color=BRICK, marker="D", s=40, zorder=5, label="实际停障净空")
    for y, val in zip(y_pos, d_clr):
        ax2.text(val + 0.0025, y, f"{val:.3f} m", va="center", ha="left", fontsize=8.5, color=BRICK)
    ax2.set_yticks(y_pos)
    ax2.set_yticklabels([f"{v:.2f} m/s" for v in v0s], fontsize=9.0)
    ax2.set_xlim(0.338, 0.376)
    ax2.set_ylim(-0.45, 3.65)
    ax2.set_xlabel("最终停障净空 (m)", fontproperties=fp_cjk, labelpad=4)
    ax2.grid(True, axis="x", linestyle="--", color=GRID_COLOR, linewidth=0.65, alpha=0.9)
    ax2.set_axisbelow(True)
    ax2.spines["top"].set_visible(False)
    ax2.spines["right"].set_visible(False)
    ax2.spines["left"].set_visible(False)
    ax2.spines["bottom"].set_linewidth(1.05)
    ax2.tick_params(axis="y", length=0)
    ax2.tick_params(axis="x", direction="out", length=3.5, width=1.0)
    ax2.legend(loc="lower center", bbox_to_anchor=(0.5, 1.01), ncol=2, frameon=False,
               prop=fp_leg, handlelength=1.4, columnspacing=0.8)

    plt.tight_layout(w_pad=1.6)
    save_all(fig, "02_multi_speed_braking_summary")
    plt.close(fig)
    print("Done! Regenerated 6.3.2 figures in exact thesis style.")


if __name__ == "__main__":
    main()
