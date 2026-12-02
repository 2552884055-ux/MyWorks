#!/usr/bin/env python3
"""Generate publication-quality Chinese/English Master's thesis figures for Mid-360 + REVE experiments.

Reads unmodified raw data from raw_data.npz + metrics_summary.json and outputs
PDF (vector), SVG (vector), and 600 DPI PNG simultaneously.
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
    FONT_SIZES,
    MM_TO_IN,
    THESIS_STYLE,
    add_sublabel,
    apply_thesis_style,
    format_axes,
    save_thesis_figure,
    style_legend,
)

# Bilingual text dictionary (default: Chinese engineering Master's thesis style)
TEXTS = {
    "zh": {
        "time": r"时间 ($\mathrm{s}$)",
        "fastlio2": "原版 FAST-LIO2",
        "proposed": "本文算法",
        "proposed_full": "本文算法 (融合 REVE)",
        "reve_obs": lambda dt: rf"REVE 观测 ($\Delta t={dt:.3f}\ \mathrm{{s}}$)",
        "reve_obs_body": lambda dt: rf"REVE 机体系观测 ($\Delta t={dt:.3f}\ \mathrm{{s}}$)",
        # Fig 01: IMU-frame velocity alignment
        "f1_y": [
            r"$v_x$ ($\mathrm{m/s}$)",
            r"$v_y$ ($\mathrm{m/s}$)",
            r"$v_z$ ($\mathrm{m/s}$)",
            r"$\|\Delta\mathbf{v}\|$ ($\mathrm{mm/s}$)",
        ],
        "f1_sub": [
            r"(a) IMU $X$ 轴速度",
            r"(b) IMU $Y$ 轴速度",
            r"(c) IMU $Z$ 轴速度",
            r"(d) 三维速度差模长",
        ],
        "f1_dv_curve": r"$\|\mathbf{v}_{\mathrm{fused}}-\mathbf{v}_{\mathrm{base}}\|$",
        "f1_dv_rmse": lambda r: rf"$\mathrm{{RMSE}}={r:.1f}\ \mathrm{{mm/s}}$",
        # Fig 02: Trajectory and position difference
        "f2_x": r"$X$ ($\mathrm{m}$)",
        "f2_y": r"$Y$ ($\mathrm{m}$)",
        "f2_start": "起点",
        "f2_end": "终点",
        "f2_sub_a": r"(a) $X$-$Y$ 平面轨迹对比",
        "f2_sub_b": "(b) 三维位置差时序变化",
        "f2_dp_y": r"位置差 ($\mathrm{mm}$)",
        "f2_dx": r"$\Delta X$",
        "f2_dy": r"$\Delta Y$",
        "f2_dz": r"$\Delta Z$",
        "f2_d3d": lambda r: rf"$\|\Delta\mathbf{{p}}\|$ ($\mathrm{{RMSE}}={r:.1f}\ \mathrm{{mm}}$)",
        # Fig 03: Attitude difference and posterior uncertainty
        "f3_sub_a": "(a) 融合前后姿态角偏差",
        "f3_sub_b": r"(b) 位置后验不确定度 ($1\sigma$)",
        "f3_sub_c": r"(c) 姿态后验不确定度 ($1\sigma$)",
        "f3_y_a": r"姿态角差 ($\degree$)",
        "f3_y_b": r"位置 $1\sigma$ ($\mathrm{mm}$)",
        "f3_y_c": r"姿态 $1\sigma$ ($\degree$)",
        "f3_roll": lambda r: rf"横滚 $\Delta\phi$ ($0.083\degree$)" if abs(r - 0.083) < 1e-4 else rf"横滚 $\Delta\phi$ (${r:.3f}\degree$)",
        "f3_pitch": lambda r: rf"俯仰 $\Delta\theta$ (${r:.3f}\degree$)",
        "f3_yaw": lambda r: rf"偏航 $\Delta\psi$ (${r:.3f}\degree$)",
        # Fig 04: NIS chi2 gating and distribution
        "f4_sub_a": "(a) REVE 观测 NIS 卡方门限时序",
        "f4_sub_b": r"(b) 通过帧 NIS 与理论 $\chi^2(3)$ 分布对比",
        "f4_y_a": r"归一化新息平方 NIS ($\chi^2$)",
        "f4_x_b": r"归一化新息平方 NIS ($\chi^2$)",
        "f4_y_b": "概率密度",
        "f4_thr": lambda thr: rf"门限 ($\chi^2_{{\mathrm{{thr}}}}={thr:.1f}$)",
        "f4_acc": lambda n, p: f"通过 (${p:.1f}\\%$)",
        "f4_rej": lambda n, p: f"拒绝 (${p:.1f}\\%$)",
        "f4_pdf": r"理论 $\chi^2(3)$",
        "f4_med": lambda m: rf"实测中位数 (${m:.2f}$)",
        "f4_hist": "实测分布",
        # Fig 05: Body-frame FLU velocity
        "f5_y": [
            r"$v_x$ ($\mathrm{m/s}$)",
            r"$v_y$ ($\mathrm{m/s}$)",
            r"$v_z$ ($\mathrm{m/s}$)",
        ],
        "f5_sub": [
            "(a) 机体前向速度",
            "(b) 机体左向速度",
            "(c) 机体垂向速度",
        ],
    },
    "en": {
        "time": r"Time ($\mathrm{s}$)",
        "fastlio2": "FAST-LIO2",
        "proposed": "Proposed",
        "proposed_full": "Proposed (FAST-LIO2 + REVE)",
        "reve_obs": lambda dt: rf"REVE Obs. ($\Delta t={dt:.3f}\ \mathrm{{s}}$)",
        "reve_obs_body": lambda dt: rf"REVE Body Obs. ($\Delta t={dt:.3f}\ \mathrm{{s}}$)",
        "f1_y": [
            r"$v_x$ ($\mathrm{m/s}$)",
            r"$v_y$ ($\mathrm{m/s}$)",
            r"$v_z$ ($\mathrm{m/s}$)",
            r"$\|\Delta\mathbf{v}\|$ ($\mathrm{mm/s}$)",
        ],
        "f1_sub": [
            r"(a) IMU $X$-axis velocity",
            r"(b) IMU $Y$-axis velocity",
            r"(c) IMU $Z$-axis velocity",
            r"(d) 3D velocity difference norm",
        ],
        "f1_dv_curve": r"$\|\mathbf{v}_{\mathrm{fused}}-\mathbf{v}_{\mathrm{base}}\|$",
        "f1_dv_rmse": lambda r: rf"$\mathrm{{RMSE}}={r:.1f}\ \mathrm{{mm/s}}$",
        "f2_x": r"$X$ ($\mathrm{m}$)",
        "f2_y": r"$Y$ ($\mathrm{m}$)",
        "f2_start": "Start",
        "f2_end": "End",
        "f2_sub_a": r"(a) $X$-$Y$ plane trajectory",
        "f2_sub_b": "(b) 3D position difference over time",
        "f2_dp_y": r"Position Diff. ($\mathrm{mm}$)",
        "f2_dx": r"$\Delta X$",
        "f2_dy": r"$\Delta Y$",
        "f2_dz": r"$\Delta Z$",
        "f2_d3d": lambda r: rf"$\|\Delta\mathbf{{p}}\|$ ($\mathrm{{RMSE}}={r:.1f}\ \mathrm{{mm}}$)",
        "f3_sub_a": "(a) Attitude difference",
        "f3_sub_b": r"(b) Position posterior uncertainty ($1\sigma$)",
        "f3_sub_c": r"(c) Attitude posterior uncertainty ($1\sigma$)",
        "f3_y_a": r"Attitude Diff. ($\degree$)",
        "f3_y_b": r"Position $1\sigma$ ($\mathrm{mm}$)",
        "f3_y_c": r"Attitude $1\sigma$ ($\degree$)",
        "f3_roll": lambda r: rf"$\Delta\phi$ (${r:.3f}\degree$)",
        "f3_pitch": lambda r: rf"$\Delta\theta$ (${r:.3f}\degree$)",
        "f3_yaw": lambda r: rf"$\Delta\psi$ (${r:.3f}\degree$)",
        "f4_sub_a": "(a) REVE NIS gating sequence",
        "f4_sub_b": r"(b) Accepted NIS vs. theoretical $\chi^2(3)$",
        "f4_y_a": r"NIS ($\chi^2$)",
        "f4_x_b": r"NIS ($\chi^2$)",
        "f4_y_b": "Probability Density",
        "f4_thr": lambda thr: rf"Threshold (${thr:.1f}$)",
        "f4_acc": lambda n, p: f"Accepted (${p:.1f}\\%$)",
        "f4_rej": lambda n, p: f"Rejected (${p:.1f}\\%$)",
        "f4_pdf": r"Theory $\chi^2(3)$",
        "f4_med": lambda m: rf"Median (${m:.2f}$)",
        "f4_hist": "Empirical",
        "f5_y": [
            r"$v_x$ ($\mathrm{m/s}$)",
            r"$v_y$ ($\mathrm{m/s}$)",
            r"$v_z$ ($\mathrm{m/s}$)",
        ],
        "f5_sub": [
            "(a) Body forward velocity",
            "(b) Body lateral velocity",
            "(c) Body vertical velocity",
        ],
    },
}


def plot_01_velocity_alignment(data, metrics, out_dir, txt, formats, dpi):
    t_rel = data["t_rel"]
    v_I_b = data["v_I_b"]
    v_I_f = data["v_I_f"]
    t_rv_rel = data["t_rv_rel"]
    v_I_reve = data["v_I_reve"]
    dv_3d = data["dv_3d_mmps"]
    dt_off = float(metrics["time_offset_s"])
    dv_rmse = float(metrics["dv_3d_rmse_mmps"])

    fig, axes = plt.subplots(
        4, 1,
        figsize=(FIG_FULL_W, 148.0 * MM_TO_IN),
        sharex=True,
        gridspec_kw={"height_ratios": [1.0, 1.0, 1.0, 0.90], "hspace": 0.24},
    )

    handles, labels = [], []
    for k in range(3):
        ax = axes[k]
        l1, = ax.plot(t_rel, v_I_b[:, k], **THESIS_STYLE["fastlio2"], label=txt["fastlio2"], zorder=3)
        l2, = ax.plot(t_rel, v_I_f[:, k], **THESIS_STYLE["proposed"], label=txt["proposed"], zorder=4)
        l3 = ax.scatter(t_rv_rel, v_I_reve[:, k], **THESIS_STYLE["radar_obs"], label=txt["reve_obs"](dt_off))
        if k == 0:
            handles = [l1, l2, l3]
            labels = [txt["fastlio2"], txt["proposed_full"], txt["reve_obs"](dt_off)]
        ax.set_ylabel(txt["f1_y"][k])
        format_axes(ax)
        add_sublabel(ax, txt["f1_sub"][k], position="top_center")
        ax.margins(x=0.015, y=0.12)

    ax = axes[3]
    ax.plot(t_rel, dv_3d, **THESIS_STYLE["fastlio2"], label=txt["f1_dv_curve"])
    ax.axhline(dv_rmse, **THESIS_STYLE["threshold"], label=txt["f1_dv_rmse"](dv_rmse))
    ax.set_ylabel(txt["f1_y"][3])
    ax.set_xlabel(txt["time"])
    ax.set_ylim(bottom=0.0)
    format_axes(ax)
    add_sublabel(ax, txt["f1_sub"][3], position="top_center")
    style_legend(ax, loc="upper left", ncol=2)
    ax.margins(x=0.015, y=0.14)

    leg = fig.legend(
        handles, labels,
        loc="upper center",
        bbox_to_anchor=(0.53, 1.015),
        ncol=3,
        frameon=True,
        fancybox=False,
        edgecolor="#B8BEC8",
        facecolor="white",
        fontsize=FONT_SIZES["legend"],
        markerscale=1.4,
    )
    leg.get_frame().set_linewidth(0.6)
    fig.subplots_adjust(left=0.13, right=0.985, top=0.925, bottom=0.065)

    saved = save_thesis_figure(fig, os.path.join(out_dir, "01_velocity_alignment"), dpi=dpi, formats=formats)
    plt.close(fig)
    return saved


def plot_02_trajectory_comparison(data, metrics, out_dir, txt, formats, dpi):
    t_rel = data["t_rel"]
    p_b = data["p_b"]
    p_f = data["p_f"]
    dp_mm = data["dp_mm"]
    dp_norm = data["dp_norm_mm"]
    dp_rmse = float(metrics["dp_3d_rmse_mm"])

    fig, (ax1, ax2) = plt.subplots(
        1, 2,
        figsize=(FIG_FULL_W, 66.0 * MM_TO_IN),
        gridspec_kw={"width_ratios": [1.0, 1.15], "wspace": 0.28},
    )

    ax1.plot(p_b[:, 0], p_b[:, 1], **THESIS_STYLE["fastlio2"], label=txt["fastlio2"], zorder=3)
    ax1.plot(p_f[:, 0], p_f[:, 1], **THESIS_STYLE["proposed"], label=txt["proposed"], zorder=4)
    ax1.scatter([p_b[0, 0]], [p_b[0, 1]], color="#1A1A1A", marker="o", s=26, zorder=5, label=txt["f2_start"])
    ax1.scatter([p_f[-1, 0]], [p_f[-1, 1]], color="#D94E28", marker="x", s=34, linewidths=1.3, zorder=5, label=txt["f2_end"])
    ax1.set_xlabel(txt["f2_x"])
    ax1.set_ylabel(txt["f2_y"])
    ax1.set_aspect("equal", adjustable="box")
    x_min, x_max = float(np.min(p_b[:, 0])), float(np.max(p_b[:, 0]))
    y_min_t, y_max_t = float(np.min(p_b[:, 1])), float(np.max(p_b[:, 1]))
    span = max(x_max - x_min, y_max_t - y_min_t) * 1.18
    ax1.set_xlim(x_min - 0.14 * span, x_min - 0.14 * span + span)
    ax1.set_ylim(y_min_t - 0.09 * span, y_min_t - 0.09 * span + span)
    format_axes(ax1)
    add_sublabel(ax1, txt["f2_sub_a"], position="bottom_center", y_offset=-0.22)
    style_legend(ax1, loc="lower right", ncol=1)

    ax2.plot(t_rel, dp_mm[:, 0], **THESIS_STYLE["axis_x"], label=txt["f2_dx"])
    ax2.plot(t_rel, dp_mm[:, 1], **THESIS_STYLE["axis_y"], label=txt["f2_dy"])
    ax2.plot(t_rel, dp_mm[:, 2], **THESIS_STYLE["axis_z"], label=txt["f2_dz"])
    ax2.plot(t_rel, dp_norm, **THESIS_STYLE["norm_3d"], label=txt["f2_d3d"](dp_rmse))
    ax2.set_xlabel(txt["time"])
    ax2.set_ylabel(txt["f2_dp_y"])
    ax2.margins(x=0.015)
    y_min = min(float(np.min(dp_mm)) * 1.15, -25.0)
    y_max = max(float(np.max(dp_norm)) * 1.38, 36.0)
    ax2.set_ylim(y_min, y_max)
    format_axes(ax2)
    add_sublabel(ax2, txt["f2_sub_b"], position="bottom_center", y_offset=-0.22)
    style_legend(ax2, loc="upper left", ncol=2)

    fig.subplots_adjust(left=0.10, right=0.985, top=0.96, bottom=0.22)
    saved = save_thesis_figure(fig, os.path.join(out_dir, "02_trajectory_comparison"), dpi=dpi, formats=formats)
    plt.close(fig)
    return saved


def plot_03_attitude_and_covariance(data, metrics, out_dir, txt, formats, dpi):
    t_rel = data["t_rel"]
    d_euler = data["d_euler_deg"]
    pos_std_b = data["pos_std_b_mm"].mean(axis=1)
    pos_std_f = data["pos_std_f_mm"].mean(axis=1)
    rot_std_b = data["rot_std_b_deg"].mean(axis=1)
    rot_std_f = data["rot_std_f_deg"].mean(axis=1)
    eul_rmse = metrics["euler_rmse_deg"]

    fig, axes = plt.subplots(
        3, 1,
        figsize=(FIG_FULL_W, 128.0 * MM_TO_IN),
        sharex=True,
        gridspec_kw={"hspace": 0.25},
    )

    ax = axes[0]
    ax.plot(t_rel, d_euler[:, 0], **THESIS_STYLE["axis_x"], label=txt["f3_roll"](eul_rmse[0]))
    ax.plot(t_rel, d_euler[:, 1], **THESIS_STYLE["axis_y"], label=txt["f3_pitch"](eul_rmse[1]))
    ax.plot(t_rel, d_euler[:, 2], **THESIS_STYLE["axis_z"], label=txt["f3_yaw"](eul_rmse[2]))
    ax.set_ylabel(txt["f3_y_a"])
    ax.margins(x=0.015)
    e_lim = max(0.85, float(np.max(np.abs(d_euler))) * 1.25)
    ax.set_ylim(-e_lim, e_lim * 1.15)
    format_axes(ax)
    add_sublabel(ax, txt["f3_sub_a"], position="top_center")
    style_legend(ax, loc="upper center", ncol=3)

    ax = axes[1]
    ax.plot(t_rel, pos_std_b, **THESIS_STYLE["fastlio2"], label=txt["fastlio2"])
    ax.plot(t_rel, pos_std_f, **THESIS_STYLE["proposed"], label=txt["proposed"])
    ax.set_ylabel(txt["f3_y_b"])
    ax.set_ylim(bottom=0.0)
    ax.margins(x=0.015, y=0.14)
    format_axes(ax)
    add_sublabel(ax, txt["f3_sub_b"], position="top_center")
    style_legend(ax, loc="upper left", ncol=2)

    ax = axes[2]
    ax.plot(t_rel, rot_std_b, **THESIS_STYLE["fastlio2"], label=txt["fastlio2"])
    ax.plot(t_rel, rot_std_f, **THESIS_STYLE["proposed"], label=txt["proposed"])
    ax.set_ylabel(txt["f3_y_c"])
    ax.set_xlabel(txt["time"])
    ax.set_ylim(bottom=0.0)
    ax.margins(x=0.015, y=0.14)
    format_axes(ax)
    add_sublabel(ax, txt["f3_sub_c"], position="top_center")
    style_legend(ax, loc="lower right", ncol=2)

    fig.subplots_adjust(left=0.125, right=0.985, top=0.945, bottom=0.08)
    saved = save_thesis_figure(fig, os.path.join(out_dir, "03_attitude_and_covariance"), dpi=dpi, formats=formats)
    plt.close(fig)
    return saved


def plot_04_chi2_and_metrics(data, metrics, out_dir, txt, formats, dpi):
    chi2_t_rel = data["chi2_t_rel"]
    chi2_acc = data["chi2_acc"].astype(bool)
    chi2_val = data["chi2_val"]
    chi2_thr = float(metrics["chi2_thr"])

    n_total = len(chi2_val)
    n_acc = int(np.sum(chi2_acc))
    n_rej = int(np.sum(~chi2_acc))
    acc_vals = chi2_val[chi2_acc]
    rej_vals = chi2_val[~chi2_acc]

    fig, (ax1, ax2) = plt.subplots(
        1, 2,
        figsize=(FIG_FULL_W, 64.0 * MM_TO_IN),
        gridspec_kw={"width_ratios": [1.05, 1.0], "wspace": 0.25},
    )

    ax1.axhline(chi2_thr, **THESIS_STYLE["threshold"], label=txt["f4_thr"](chi2_thr), zorder=2)
    if n_acc > 0:
        ax1.scatter(
            chi2_t_rel[chi2_acc], acc_vals,
            **THESIS_STYLE["accepted"],
            label=txt["f4_acc"](n_acc, 100.0 * n_acc / max(n_total, 1)),
            zorder=3,
        )
    if n_rej > 0:
        ax1.scatter(
            chi2_t_rel[~chi2_acc], rej_vals,
            **THESIS_STYLE["rejected"],
            label=txt["f4_rej"](n_rej, 100.0 * n_rej / max(n_total, 1)),
            zorder=4,
        )
    ax1.set_xlabel(txt["time"])
    ax1.set_ylabel(txt["f4_y_a"])
    ax1.set_ylim(bottom=-0.5, top=max(36.0, float(np.max(chi2_val)) * 1.22) if n_total else 20.0)
    ax1.margins(x=0.03)
    format_axes(ax1)
    add_sublabel(ax1, txt["f4_sub_a"], position="bottom_center", y_offset=-0.22)
    style_legend(ax1, loc="upper right", ncol=1)

    xs = np.linspace(0.01, max(16.0, chi2_thr), 400)
    pdf_chi2_3 = (1.0 / math.sqrt(2.0 * math.pi)) * np.sqrt(xs) * np.exp(-0.5 * xs)
    hist_max = 0.0
    if n_acc > 0:
        bins = np.linspace(0.0, chi2_thr, 22)
        counts, _, _ = ax2.hist(acc_vals, bins=bins, density=True, **THESIS_STYLE["hist_fill"], label=txt["f4_hist"], zorder=2)
        hist_max = float(np.max(counts)) if len(counts) else 0.0
        med_acc = float(np.median(acc_vals))
        ax2.axvline(med_acc, **THESIS_STYLE["median_line"], label=txt["f4_med"](med_acc), zorder=4)
    ax2.plot(xs, pdf_chi2_3, **THESIS_STYLE["reference"], label=txt["f4_pdf"], zorder=3)
    ax2.set_xlabel(txt["f4_x_b"])
    ax2.set_ylabel(txt["f4_y_b"])
    ax2.set_xlim(0.0, max(16.0, chi2_thr))
    ax2.set_ylim(bottom=0.0, top=max(0.28, hist_max * 1.28))
    format_axes(ax2)
    add_sublabel(ax2, txt["f4_sub_b"], position="bottom_center", y_offset=-0.22)
    style_legend(ax2, loc="upper right", ncol=1)

    fig.subplots_adjust(left=0.10, right=0.985, top=0.96, bottom=0.22)
    saved = save_thesis_figure(fig, os.path.join(out_dir, "04_chi2_and_metrics"), dpi=dpi, formats=formats)
    plt.close(fig)
    return saved


def plot_05_body_frame_velocity(data, metrics, out_dir, txt, formats, dpi):
    t_rel = data["t_rel"]
    v_B_b = data["v_B_b"]
    v_B_f = data["v_B_f"]
    t_rv_rel = data["t_rv_rel"]
    v_B_reve = data["v_B_reve"]
    dt_off = float(metrics["time_offset_s"])

    fig, axes = plt.subplots(
        3, 1,
        figsize=(FIG_FULL_W, 126.0 * MM_TO_IN),
        sharex=True,
        gridspec_kw={"hspace": 0.24},
    )

    handles, labels = [], []
    for k in range(3):
        ax = axes[k]
        l1, = ax.plot(t_rel, v_B_b[:, k], **THESIS_STYLE["fastlio2"], label=txt["fastlio2"], zorder=3)
        l2, = ax.plot(t_rel, v_B_f[:, k], **THESIS_STYLE["proposed"], label=txt["proposed"], zorder=4)
        l3 = ax.scatter(t_rv_rel, v_B_reve[:, k], **THESIS_STYLE["radar_obs"], label=txt["reve_obs_body"](dt_off))
        if k == 0:
            handles = [l1, l2, l3]
            labels = [txt["fastlio2"], txt["proposed_full"], txt["reve_obs_body"](dt_off)]
        ax.set_ylabel(txt["f5_y"][k])
        format_axes(ax)
        add_sublabel(ax, txt["f5_sub"][k], position="top_center")
        ax.margins(x=0.015, y=0.14)

    axes[2].set_xlabel(txt["time"])

    leg = fig.legend(
        handles, labels,
        loc="upper center",
        bbox_to_anchor=(0.53, 1.015),
        ncol=3,
        frameon=True,
        fancybox=False,
        edgecolor="#B8BEC8",
        facecolor="white",
        fontsize=FONT_SIZES["legend"],
        markerscale=1.4,
    )
    leg.get_frame().set_linewidth(0.6)
    fig.subplots_adjust(left=0.125, right=0.985, top=0.915, bottom=0.075)

    saved = save_thesis_figure(fig, os.path.join(out_dir, "05_body_frame_velocity"), dpi=dpi, formats=formats)
    plt.close(fig)
    return saved


def generate_all_figures(data_dir, out_dir, lang="zh", dpi=600, formats=("png", "pdf", "svg")):
    apply_thesis_style(lang=lang, verbose=True)
    txt = TEXTS[lang]

    raw = np.load(os.path.join(data_dir, "raw_data.npz"))
    with open(os.path.join(data_dir, "metrics_summary.json"), "r", encoding="utf-8") as f:
        metrics = json.load(f)

    results = {
        "01": plot_01_velocity_alignment(raw, metrics, out_dir, txt, formats, dpi),
        "02": plot_02_trajectory_comparison(raw, metrics, out_dir, txt, formats, dpi),
        "03": plot_03_attitude_and_covariance(raw, metrics, out_dir, txt, formats, dpi),
        "04": plot_04_chi2_and_metrics(raw, metrics, out_dir, txt, formats, dpi),
        "05": plot_05_body_frame_velocity(raw, metrics, out_dir, txt, formats, dpi),
    }
    for k, paths in results.items():
        print(f"Figure {k} saved: " + ", ".join(f"{ext.upper()}={os.path.basename(p)}" for ext, p in paths.items()))
    return results


def main():
    parser = argparse.ArgumentParser(
        description="Generate Master's thesis figures (PDF, SVG, 600 DPI PNG) from lossless raw data."
    )
    parser.add_argument("--data-dir", required=True, help="Directory containing raw_data.npz and metrics_summary.json")
    parser.add_argument("--out-dir", required=True, help="Output directory for figures")
    parser.add_argument("--lang", choices=["zh", "en"], default="zh", help="Figure language mode (default: zh)")
    parser.add_argument("--dpi", type=int, default=600, help="PNG resolution DPI (default: 600)")
    args = parser.parse_args()
    generate_all_figures(args.data_dir, args.out_dir, lang=args.lang, dpi=args.dpi)


if __name__ == "__main__":
    main()
