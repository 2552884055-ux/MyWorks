#!/usr/bin/env python3
"""Generate publication-quality Chinese/English Master's thesis figures for the tunnel degeneracy experiment.

Reads unmodified lossless raw data from raw_data.npz + metrics_summary.json and outputs
PDF (Cairo vector), SVG (vector), and 600 DPI PNG simultaneously.
Never smooths, filters, or deletes genuine experimental data.
"""

import argparse
import json
import math
import os
import sys

import matplotlib.pyplot as plt
from mpl_toolkits.axes_grid1.inset_locator import inset_axes, mark_inset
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

TEXTS = {
    "zh": {
        "time": r"时间 ($\mathrm{s}$)",
        "fastlio2": "原版 FAST-LIO2",
        "proposed": "本文算法",
        "proposed_full": "本文算法 (融合 REVE)",
        "reve_obs": "REVE 观测",
        "reve_spike": r"多径尖峰 ($>3.5\ \mathrm{m/s}$)",
        "degen_zone": "隧道退化区",
        # Fig 01: Trajectory & Closure
        "f1_x_along": r"沿隧道方向距离 ($\mathrm{m}$)",
        "f1_y_lat": r"横向位置 ($\mathrm{m}$)",
        "f1_y_z": r"重力高程 $Z_h$ ($\mathrm{m}$)",
        "f1_y_dist": r"距起点三维距离 ($\mathrm{m}$)",
        "f1_sub_a": "(a) 重力水平面轨迹对比与起点闭环放大",
        "f1_sub_b": "(b) 沿隧道高程剖面对比",
        "f1_sub_c": "(c) 距起点三维距离时序对比",
        "f1_start": "起点",
        "f1_end_f": "本文终点",
        "f1_end_b": "原版终点",
        # Fig 02: Body-frame speed & degeneracy
        "f2_y": [
            r"$v_x$ ($\mathrm{m/s}$)",
            r"$v_y$ ($\mathrm{m/s}$)",
            r"$v_z$ ($\mathrm{m/s}$)",
            r"$\|\mathbf{v}\|$ ($\mathrm{m/s}$)",
        ],
        "f2_sub": [
            "(a) 机体前向速度",
            "(b) 机体左向速度",
            "(c) 机体垂向速度",
            "(d) 三维合速率对比（退化坍缩与滑移抑制）",
        ],
        # Fig 03: IMU-frame velocity alignment
        "f3_y": [
            r"$v_x$ ($\mathrm{m/s}$)",
            r"$v_y$ ($\mathrm{m/s}$)",
            r"$v_z$ ($\mathrm{m/s}$)",
            r"$\|\Delta\mathbf{v}\|$ ($\mathrm{m/s}$)",
        ],
        "f3_sub": [
            r"(a) IMU $X$ 轴速度",
            r"(b) IMU $Y$ 轴速度",
            r"(c) IMU $Z$ 轴速度",
            r"(d) 融合前后三维速度差模长",
        ],
        "f3_dv_curve": r"$\|\mathbf{v}_{\mathrm{fused}}-\mathbf{v}_{\mathrm{base}}\|$",
        "f3_dv_rmse": lambda r: rf"$\mathrm{{RMSE}}={r:.2f}\ \mathrm{{m/s}}$",
        # Fig 04: NIS chi2 gating & multipath rejection
        "f4_sub_a": "(a) REVE 观测 NIS 卡方门限时序（对数坐标）",
        "f4_sub_b": r"(b) 通过帧 NIS 与理论 $\chi^2(3)$ 分布对比",
        "f4_y_a": r"归一化新息平方 NIS ($\chi^2$)",
        "f4_x_b": r"归一化新息平方 NIS ($\chi^2$)",
        "f4_y_b": "概率密度",
        "f4_thr": lambda thr: rf"门限 ($\chi^2_{{\mathrm{{thr}}}}={thr:.1f}$)",
        "f4_acc": lambda p: f"通过 ({p:.1f}%)",
        "f4_hub": lambda n: f"Huber 恢复 ({n} 帧)",
        "f4_rej": lambda n, p: f"拒绝 ({p:.1f}%)",
        "f4_pdf": r"理论 $\chi^2(3)$",
        "f4_med": lambda m: rf"实测中位数 (${m:.2f}$)",
        "f4_hist": "实测分布",
        # Fig 05: Attitude & posterior covariance
        "f5_sub_a": "(a) 融合前后姿态角偏差",
        "f5_sub_b": r"(b) 位置后验不确定度 ($1\sigma$)",
        "f5_sub_c": r"(c) 姿态后验不确定度 ($1\sigma$)",
        "f5_y_a": r"姿态角差 ($\degree$)",
        "f5_y_b": r"位置 $1\sigma$ ($\mathrm{mm}$)",
        "f5_y_c": r"姿态 $1\sigma$ ($\degree$)",
        "f5_roll": lambda r: rf"横滚 $\Delta\phi$ (${r:.2f}\degree$)",
        "f5_pitch": lambda r: rf"俯仰 $\Delta\theta$ (${r:.2f}\degree$)",
        "f5_yaw": lambda r: rf"偏航 $\Delta\psi$ (${r:.2f}\degree$)",
    },
    "en": {
        "time": r"Time ($\mathrm{s}$)",
        "fastlio2": "FAST-LIO2",
        "proposed": "Proposed",
        "proposed_full": "Proposed (FAST-LIO2 + REVE)",
        "reve_obs": "REVE Obs.",
        "reve_spike": r"Multipath Spike ($>3.5\ \mathrm{m/s}$)",
        "degen_zone": "Tunnel Degeneracy",
        "f1_x_along": r"Along-Tunnel Distance ($\mathrm{m}$)",
        "f1_y_lat": r"Lateral Position ($\mathrm{m}$)",
        "f1_y_z": r"Gravity-Leveled $Z_h$ ($\mathrm{m}$)",
        "f1_y_dist": r"3D Distance to Start ($\mathrm{m}$)",
        "f1_sub_a": "(a) Gravity-leveled trajectory with start-end closure inset",
        "f1_sub_b": "(b) Along-tunnel elevation profile",
        "f1_sub_c": "(c) 3D distance to start over time",
        "f1_start": "Start",
        "f1_end_f": "Proposed End",
        "f1_end_b": "FAST-LIO2 End",
        "f2_y": [
            r"$v_x$ ($\mathrm{m/s}$)",
            r"$v_y$ ($\mathrm{m/s}$)",
            r"$v_z$ ($\mathrm{m/s}$)",
            r"$\|\mathbf{v}\|$ ($\mathrm{m/s}$)",
        ],
        "f2_sub": [
            "(a) Body forward velocity",
            "(b) Body lateral velocity",
            "(c) Body vertical velocity",
            "(d) 3D speed magnitude (degeneracy suppression)",
        ],
        "f3_y": [
            r"$v_x$ ($\mathrm{m/s}$)",
            r"$v_y$ ($\mathrm{m/s}$)",
            r"$v_z$ ($\mathrm{m/s}$)",
            r"$\|\Delta\mathbf{v}\|$ ($\mathrm{m/s}$)",
        ],
        "f3_sub": [
            r"(a) IMU $X$-axis velocity",
            r"(b) IMU $Y$-axis velocity",
            r"(c) IMU $Z$-axis velocity",
            r"(d) 3D velocity difference norm",
        ],
        "f3_dv_curve": r"$\|\mathbf{v}_{\mathrm{fused}}-\mathbf{v}_{\mathrm{base}}\|$",
        "f3_dv_rmse": lambda r: rf"$\mathrm{{RMSE}}={r:.2f}\ \mathrm{{m/s}}$",
        "f4_sub_a": "(a) REVE NIS gating sequence (log scale)",
        "f4_sub_b": r"(b) Accepted NIS vs. theoretical $\chi^2(3)$",
        "f4_y_a": r"NIS ($\chi^2$)",
        "f4_x_b": r"NIS ($\chi^2$)",
        "f4_y_b": "Probability Density",
        "f4_thr": lambda thr: rf"Threshold (${thr:.1f}$)",
        "f4_acc": lambda p: f"Accepted ({p:.1f}%)",
        "f4_hub": lambda n: f"Huber Recovery ({n})",
        "f4_rej": lambda n, p: f"Rejected ({p:.1f}%)",
        "f4_pdf": r"Theory $\chi^2(3)$",
        "f4_med": lambda m: rf"Median (${m:.2f}$)",
        "f4_hist": "Empirical",
        "f5_sub_a": "(a) Attitude difference",
        "f5_sub_b": r"(b) Position posterior uncertainty ($1\sigma$)",
        "f5_sub_c": r"(c) Attitude posterior uncertainty ($1\sigma$)",
        "f5_y_a": r"Attitude Diff. ($\degree$)",
        "f5_y_b": r"Position $1\sigma$ ($\mathrm{mm}$)",
        "f5_y_c": r"Attitude $1\sigma$ ($\degree$)",
        "f5_roll": lambda r: rf"$\Delta\phi$ (${r:.2f}\degree$)",
        "f5_pitch": lambda r: rf"$\Delta\theta$ (${r:.2f}\degree$)",
        "f5_yaw": lambda r: rf"$\Delta\psi$ (${r:.2f}\degree$)",
    },
}


def build_gravity_tunnel_frame(p_f, t_rel, g0_unit):
    """Build right-handed gravity-leveled tunnel frame: x=along tunnel, y=left, z=up."""
    z_u = g0_unit / np.linalg.norm(g0_unit)
    p0 = p_f[t_rel <= 5.0].mean(axis=0)
    dp_f = p_f - p0
    idx_far = int(np.argmax(np.linalg.norm(dp_f, axis=1)))
    dir_h = dp_f[idx_far] - np.dot(dp_f[idx_far], z_u) * z_u
    x_u = dir_h / np.linalg.norm(dir_h)
    y_u = np.cross(z_u, x_u)
    R_wt = np.vstack([x_u, y_u, z_u])  # rows are basis vectors
    return p0, R_wt


def plot_01_tunnel_trajectory_closure(data, metrics, out_dir, txt, formats, dpi):
    t_rel = data["t_rel"]
    p_b = data["p_b"]
    p_f = data["p_f"]
    g0_unit = data["imu_g0_unit"]

    p0, R_wt = build_gravity_tunnel_frame(p_f, t_rel, g0_unit)
    pb_t = (p_b - p0) @ R_wt.T  # [along, lat, up]
    pf_t = (p_f - p0) @ R_wt.T

    dist_b = np.linalg.norm(p_b - p0, axis=1)
    dist_f = np.linalg.norm(p_f - p0, axis=1)

    fig, axes = plt.subplots(
        3, 1,
        figsize=(FIG_FULL_W, 158.0 * MM_TO_IN),
        gridspec_kw={"height_ratios": [1.18, 0.95, 1.0], "hspace": 0.48},
    )

    # (a) Gravity-leveled horizontal trajectory (along-tunnel vs lateral)
    ax = axes[0]
    ax.plot(pb_t[:, 0], pb_t[:, 1], **THESIS_STYLE["fastlio2"], label=txt["fastlio2"], zorder=3)
    ax.plot(pf_t[:, 0], pf_t[:, 1], **THESIS_STYLE["proposed"], label=txt["proposed"], zorder=4)
    ax.scatter([0.0], [0.0], color="#1A1A1A", marker="o", s=24, zorder=6, label=txt["f1_start"])
    ax.scatter([pf_t[-1, 0]], [pf_t[-1, 1]], color="#D94E28", marker="x", s=34, linewidths=1.3, zorder=7, label=txt["f1_end_f"])
    ax.scatter([pb_t[-1, 0]], [pb_t[-1, 1]], color="#1B3B6F", marker="^", s=28, zorder=6, label=txt["f1_end_b"])
    ax.set_xlabel(txt["f1_x_along"])
    ax.set_ylabel(txt["f1_y_lat"])
    ax.set_xlim(-98.0, 90.0)
    y_lo = min(float(pb_t[:, 1].min()), float(pf_t[:, 1].min())) - 1.0
    y_hi = max(float(pb_t[:, 1].max()), float(pf_t[:, 1].max())) + 1.5
    ax.set_ylim(y_lo, y_hi)
    format_axes(ax)
    add_sublabel(ax, txt["f1_sub_a"], position="top_center")
    style_legend(ax, loc="upper left", ncol=3)

    # Local zoom inset around start/end closure [0, 0] placed cleanly in empty lower-right quadrant
    axins = ax.inset_axes([0.58, 0.14, 0.39, 0.46])
    axins.plot(pb_t[:, 0], pb_t[:, 1], **THESIS_STYLE["fastlio2"], zorder=3)
    axins.plot(pf_t[:, 0], pf_t[:, 1], **THESIS_STYLE["proposed"], zorder=4)
    axins.scatter([0.0], [0.0], color="#1A1A1A", marker="o", s=20, zorder=6)
    axins.scatter([pf_t[-1, 0]], [pf_t[-1, 1]], color="#D94E28", marker="x", s=30, linewidths=1.3, zorder=7)
    axins.set_xlim(-0.45, 0.65)
    axins.set_ylim(-0.30, 0.30)
    axins.set_xticks([-0.4, 0.0, 0.4])
    axins.set_yticks([-0.2, 0.0, 0.2])
    axins.tick_params(direction="in", top=True, right=True, labelsize=6.2, length=2.2, pad=2.0)
    axins.grid(True, color="#D4D8DF", linestyle="--", linewidth=0.4, alpha=0.75)
    for sp in axins.spines.values():
        sp.set_color("#4A5568")
        sp.set_linewidth(0.6)
    end_err_cm = np.linalg.norm(p_f[t_rel >= t_rel[-1] - 1.2].mean(axis=0) - p0) * 100.0
    axins.text(
        0.96, 0.08, rf"$\Delta p={end_err_cm:.1f}\ \mathrm{{cm}}$",
        transform=axins.transAxes, ha="right", va="bottom",
        fontsize=6.5, color="#D94E28",
        bbox=dict(facecolor="white", edgecolor="none", alpha=0.88, pad=0.8),
    )

    # (b) Along-tunnel elevation profile (along vs Z_h)
    ax = axes[1]
    ax.plot(pb_t[:, 0], pb_t[:, 2], **THESIS_STYLE["fastlio2"], label=txt["fastlio2"], zorder=3)
    ax.plot(pf_t[:, 0], pf_t[:, 2], **THESIS_STYLE["proposed"], label=txt["proposed"], zorder=4)
    ax.scatter([0.0], [0.0], color="#1A1A1A", marker="o", s=22, zorder=6, label=txt["f1_start"])
    ax.set_xlabel(txt["f1_x_along"])
    ax.set_ylabel(txt["f1_y_z"])
    ax.set_xlim(-98.0, 90.0)
    z_lo = min(float(pb_t[:, 2].min()), float(pf_t[:, 2].min())) - 0.5
    z_hi = max(float(pb_t[:, 2].max()), float(pf_t[:, 2].max())) + 0.7
    ax.set_ylim(z_lo, z_hi)
    format_axes(ax)
    add_sublabel(ax, txt["f1_sub_b"], position="top_center")
    style_legend(ax, loc="upper left", ncol=3)

    # (c) 3D distance to start over time
    ax = axes[2]
    ax.axvspan(40.0, 128.0, color="#EEF1F5", alpha=0.85, zorder=1, label=txt["degen_zone"])
    ax.plot(t_rel, dist_b, **THESIS_STYLE["fastlio2"], label=txt["fastlio2"], zorder=3)
    ax.plot(t_rel, dist_f, **THESIS_STYLE["proposed"], label=txt["proposed"], zorder=4)
    ax.set_xlabel(txt["time"])
    ax.set_ylabel(txt["f1_y_dist"])
    ax.set_xlim(0.0, float(t_rel[-1]) + 2.0)
    ax.set_ylim(-3.0, 108.0)
    format_axes(ax)
    add_sublabel(ax, txt["f1_sub_c"], position="top_center")
    style_legend(ax, loc="upper left", ncol=3)

    fig.subplots_adjust(left=0.115, right=0.985, top=0.955, bottom=0.065)
    saved = save_thesis_figure(fig, os.path.join(out_dir, "01_tunnel_trajectory_closure"), dpi=dpi, formats=formats)
    plt.close(fig)
    return saved


def plot_02_tunnel_speed_degeneracy(data, metrics, out_dir, txt, formats, dpi):
    t_rel = data["t_rel"]
    v_B_b = data["v_B_b"]
    v_B_f = data["v_B_f"]
    t_rv_rel = data["t_rv_rel"]
    v_B_reve = data["v_B_reve"]

    spd_b = np.linalg.norm(v_B_b, axis=1)
    spd_f = np.linalg.norm(v_B_f, axis=1)
    spd_rv = np.linalg.norm(v_B_reve, axis=1)
    m_norm = spd_rv <= 3.5
    m_spike = ~m_norm

    fig, axes = plt.subplots(
        4, 1,
        figsize=(FIG_FULL_W, 150.0 * MM_TO_IN),
        sharex=True,
        gridspec_kw={"height_ratios": [1.0, 0.92, 0.92, 1.08], "hspace": 0.25},
    )

    handles, labels = [], []
    for k in range(3):
        ax = axes[k]
        ax.axvspan(40.0, 128.0, color="#EEF1F5", alpha=0.80, zorder=0)
        l1, = ax.plot(t_rel, v_B_b[:, k], **THESIS_STYLE["fastlio2"], label=txt["fastlio2"], zorder=3)
        l2, = ax.plot(t_rel, v_B_f[:, k], **THESIS_STYLE["proposed"], label=txt["proposed"], zorder=4)
        l3 = ax.scatter(t_rv_rel[m_norm], v_B_reve[m_norm, k], **THESIS_STYLE["radar_obs"], label=txt["reve_obs"])
        l4 = ax.scatter(
            t_rv_rel[m_spike], v_B_reve[m_spike, k],
            color="#C0392B", marker="x", s=16.0, linewidths=0.85, alpha=0.85, zorder=5,
            label=txt["reve_spike"],
        )
        if k == 0:
            handles = [l1, l2, l3, l4]
            labels = [txt["fastlio2"], txt["proposed"], txt["reve_obs"], txt["reve_spike"]]
        ax.set_ylabel(txt["f2_y"][k])
        format_axes(ax)
        add_sublabel(ax, txt["f2_sub"][k], position="top_center")
        ax.margins(x=0.015, y=0.12)

    ax = axes[3]
    ax.axvspan(40.0, 128.0, color="#EEF1F5", alpha=0.80, zorder=0, label=txt["degen_zone"])
    ax.plot(t_rel, spd_b, **THESIS_STYLE["fastlio2"], zorder=3)
    ax.plot(t_rel, spd_f, **THESIS_STYLE["proposed"], zorder=4)
    ax.scatter(t_rv_rel[m_norm], spd_rv[m_norm], **THESIS_STYLE["radar_obs"])
    ax.scatter(
        t_rv_rel[m_spike], spd_rv[m_spike],
        color="#C0392B", marker="x", s=16.0, linewidths=0.85, alpha=0.85, zorder=5,
    )
    ax.axhline(3.5, color="#8C95A2", linestyle=":", linewidth=0.85, zorder=2)
    ax.set_ylabel(txt["f2_y"][3])
    ax.set_xlabel(txt["time"])
    ax.set_ylim(-0.15, max(6.8, float(spd_rv.max()) * 1.08))
    format_axes(ax)
    add_sublabel(ax, txt["f2_sub"][3], position="top_center")
    style_legend(ax, loc="upper right", ncol=1)
    ax.margins(x=0.015)

    leg = fig.legend(
        handles, labels,
        loc="upper center",
        bbox_to_anchor=(0.53, 1.012),
        ncol=4,
        frameon=True,
        fancybox=False,
        edgecolor="#C6CBD4",
        facecolor="white",
        fontsize=FONT_SIZES["legend"],
        markerscale=1.35,
        columnspacing=0.9,
        handlelength=1.45,
    )
    leg.get_frame().set_linewidth(0.5)
    fig.subplots_adjust(left=0.12, right=0.985, top=0.925, bottom=0.06)

    saved = save_thesis_figure(fig, os.path.join(out_dir, "02_tunnel_speed_degeneracy"), dpi=dpi, formats=formats)
    plt.close(fig)
    return saved


def plot_03_velocity_alignment_imu(data, metrics, out_dir, txt, formats, dpi):
    t_rel = data["t_rel"]
    v_I_b = data["v_I_b"]
    v_I_f = data["v_I_f"]
    t_rv_rel = data["t_rv_rel"]
    v_I_reve = data["v_I_reve"]
    dv_3d_mps = data["dv_3d_mmps"] / 1000.0
    dv_rmse_mps = float(metrics["dv_3d_rmse_mmps"]) / 1000.0

    spd_rv = np.linalg.norm(v_I_reve, axis=1)
    m_norm = spd_rv <= 3.5
    m_spike = ~m_norm

    fig, axes = plt.subplots(
        4, 1,
        figsize=(FIG_FULL_W, 148.0 * MM_TO_IN),
        sharex=True,
        gridspec_kw={"height_ratios": [1.0, 1.0, 1.0, 0.90], "hspace": 0.25},
    )

    handles, labels = [], []
    for k in range(3):
        ax = axes[k]
        ax.axvspan(40.0, 128.0, color="#EEF1F5", alpha=0.80, zorder=0)
        l1, = ax.plot(t_rel, v_I_b[:, k], **THESIS_STYLE["fastlio2"], label=txt["fastlio2"], zorder=3)
        l2, = ax.plot(t_rel, v_I_f[:, k], **THESIS_STYLE["proposed"], label=txt["proposed"], zorder=4)
        l3 = ax.scatter(t_rv_rel[m_norm], v_I_reve[m_norm, k], **THESIS_STYLE["radar_obs"], label=txt["reve_obs"])
        l4 = ax.scatter(
            t_rv_rel[m_spike], v_I_reve[m_spike, k],
            color="#C0392B", marker="x", s=16.0, linewidths=0.85, alpha=0.85, zorder=5,
            label=txt["reve_spike"],
        )
        if k == 0:
            handles = [l1, l2, l3, l4]
            labels = [txt["fastlio2"], txt["proposed"], txt["reve_obs"], txt["reve_spike"]]
        ax.set_ylabel(txt["f3_y"][k])
        format_axes(ax)
        add_sublabel(ax, txt["f3_sub"][k], position="top_center")
        ax.margins(x=0.015, y=0.12)

    ax = axes[3]
    ax.axvspan(40.0, 128.0, color="#EEF1F5", alpha=0.80, zorder=0)
    ax.plot(t_rel, dv_3d_mps, **THESIS_STYLE["fastlio2"], label=txt["f3_dv_curve"])
    ax.axhline(dv_rmse_mps, **THESIS_STYLE["threshold"], label=txt["f3_dv_rmse"](dv_rmse_mps))
    ax.set_ylabel(txt["f3_y"][3])
    ax.set_xlabel(txt["time"])
    ax.set_ylim(bottom=0.0)
    format_axes(ax)
    add_sublabel(ax, txt["f3_sub"][3], position="top_center")
    style_legend(ax, loc="upper left", ncol=2)
    ax.margins(x=0.015, y=0.14)

    leg = fig.legend(
        handles, labels,
        loc="upper center",
        bbox_to_anchor=(0.53, 1.012),
        ncol=4,
        frameon=True,
        fancybox=False,
        edgecolor="#C6CBD4",
        facecolor="white",
        fontsize=FONT_SIZES["legend"],
        markerscale=1.35,
        columnspacing=0.9,
        handlelength=1.45,
    )
    leg.get_frame().set_linewidth(0.5)
    fig.subplots_adjust(left=0.12, right=0.985, top=0.925, bottom=0.06)

    saved = save_thesis_figure(fig, os.path.join(out_dir, "03_velocity_alignment_imu"), dpi=dpi, formats=formats)
    plt.close(fig)
    return saved


def plot_04_chi2_multipath_gating(data, metrics, out_dir, txt, formats, dpi):
    chi2_t = data["chi2_t_rel"]
    chi2_acc = data["chi2_acc"].astype(bool)
    chi2_val = data["chi2_val"]
    chi2_hub = data["chi2_huber"].astype(bool) if "chi2_huber" in data.files else np.zeros_like(chi2_acc)
    chi2_thr = float(metrics["chi2_thr"])

    m_norm_acc = chi2_acc & (~chi2_hub)
    m_hub = chi2_acc & chi2_hub
    m_rej = ~chi2_acc

    n_total = len(chi2_val)
    n_acc = int(np.sum(chi2_acc))
    n_hub = int(np.sum(m_hub))
    n_rej = int(np.sum(m_rej))
    acc_vals = chi2_val[chi2_acc]

    fig, (ax1, ax2) = plt.subplots(
        1, 2,
        figsize=(FIG_FULL_W, 66.0 * MM_TO_IN),
        gridspec_kw={"width_ratios": [1.12, 1.0], "wspace": 0.25},
    )

    ax1.axhline(chi2_thr, **THESIS_STYLE["threshold"], label=txt["f4_thr"](chi2_thr), zorder=2)
    ax1.scatter(
        chi2_t[m_norm_acc], np.maximum(chi2_val[m_norm_acc], 0.02),
        color="#1B3B6F", marker="o", s=8.0, alpha=0.68, edgecolors="none",
        label=txt["f4_acc"](100.0 * n_acc / max(n_total, 1)), zorder=3,
    )
    if n_hub > 0:
        ax1.scatter(
            chi2_t[m_hub], chi2_val[m_hub],
            color="#2E7D5B", marker="^", s=26.0, edgecolors="#1A1A1A", linewidths=0.4,
            label=txt["f4_hub"](n_hub), zorder=5,
        )
    if n_rej > 0:
        ax1.scatter(
            chi2_t[m_rej], chi2_val[m_rej],
            **THESIS_STYLE["rejected"],
            label=txt["f4_rej"](n_rej, 100.0 * n_rej / max(n_total, 1)), zorder=4,
        )
    ax1.set_yscale("log")
    ax1.set_xlabel(txt["time"])
    ax1.set_ylabel(txt["f4_y_a"])
    ax1.set_ylim(0.008, 6.0e4)
    ax1.margins(x=0.025)
    format_axes(ax1)
    add_sublabel(ax1, txt["f4_sub_a"], position="bottom_center", y_offset=-0.22)
    style_legend(ax1, loc="lower left", ncol=2)

    xs = np.linspace(0.01, max(21.0, chi2_thr), 400)
    pdf_chi2_3 = (1.0 / math.sqrt(2.0 * math.pi)) * np.sqrt(xs) * np.exp(-0.5 * xs)
    bins = np.linspace(0.0, 21.0, 24)
    counts, _, _ = ax2.hist(acc_vals, bins=bins, density=True, **THESIS_STYLE["hist_fill"], label=txt["f4_hist"], zorder=2)
    hist_max = float(np.max(counts)) if len(counts) else 0.0
    med_acc = float(np.median(acc_vals))
    ax2.axvline(med_acc, **THESIS_STYLE["median_line"], label=txt["f4_med"](med_acc), zorder=4)
    ax2.plot(xs, pdf_chi2_3, **THESIS_STYLE["reference"], label=txt["f4_pdf"], zorder=3)
    ax2.set_xlabel(txt["f4_x_b"])
    ax2.set_ylabel(txt["f4_y_b"])
    ax2.set_xlim(0.0, 21.0)
    ax2.set_ylim(0.0, max(0.28, hist_max * 1.25))
    format_axes(ax2)
    add_sublabel(ax2, txt["f4_sub_b"], position="bottom_center", y_offset=-0.22)
    style_legend(ax2, loc="upper right", ncol=1)

    fig.subplots_adjust(left=0.105, right=0.985, top=0.96, bottom=0.22)
    saved = save_thesis_figure(fig, os.path.join(out_dir, "04_chi2_multipath_gating"), dpi=dpi, formats=formats)
    plt.close(fig)
    return saved


def plot_05_attitude_and_covariance(data, metrics, out_dir, txt, formats, dpi):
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
    ax.axvspan(40.0, 128.0, color="#EEF1F5", alpha=0.80, zorder=0)
    ax.plot(t_rel, d_euler[:, 0], **THESIS_STYLE["axis_x"], label=txt["f5_roll"](eul_rmse[0]))
    ax.plot(t_rel, d_euler[:, 1], **THESIS_STYLE["axis_y"], label=txt["f5_pitch"](eul_rmse[1]))
    ax.plot(t_rel, d_euler[:, 2], **THESIS_STYLE["axis_z"], label=txt["f5_yaw"](eul_rmse[2]))
    ax.set_ylabel(txt["f5_y_a"])
    ax.margins(x=0.015)
    e_lim = max(0.85, float(np.max(np.abs(d_euler))) * 1.28)
    ax.set_ylim(-e_lim, e_lim * 1.18)
    format_axes(ax)
    add_sublabel(ax, txt["f5_sub_a"], position="top_center")
    style_legend(ax, loc="upper center", ncol=3)

    ax = axes[1]
    ax.axvspan(40.0, 128.0, color="#EEF1F5", alpha=0.80, zorder=0)
    ax.plot(t_rel, pos_std_b, **THESIS_STYLE["fastlio2"], label=txt["fastlio2"])
    ax.plot(t_rel, pos_std_f, **THESIS_STYLE["proposed"], label=txt["proposed"])
    ax.set_ylabel(txt["f5_y_b"])
    ax.set_ylim(bottom=0.0)
    ax.margins(x=0.015, y=0.14)
    format_axes(ax)
    add_sublabel(ax, txt["f5_sub_b"], position="top_center")
    style_legend(ax, loc="upper left", ncol=2)

    ax = axes[2]
    ax.axvspan(40.0, 128.0, color="#EEF1F5", alpha=0.80, zorder=0)
    ax.plot(t_rel, rot_std_b, **THESIS_STYLE["fastlio2"], label=txt["fastlio2"])
    ax.plot(t_rel, rot_std_f, **THESIS_STYLE["proposed"], label=txt["proposed"])
    ax.set_ylabel(txt["f5_y_c"])
    ax.set_xlabel(txt["time"])
    ax.set_ylim(bottom=0.0)
    ax.margins(x=0.015, y=0.14)
    format_axes(ax)
    add_sublabel(ax, txt["f5_sub_c"], position="top_center")
    style_legend(ax, loc="lower right", ncol=2)

    fig.subplots_adjust(left=0.125, right=0.985, top=0.945, bottom=0.08)
    saved = save_thesis_figure(fig, os.path.join(out_dir, "05_attitude_and_covariance"), dpi=dpi, formats=formats)
    plt.close(fig)
    return saved


def generate_all(data_dir, out_dir, lang="zh", dpi=600, formats=("png", "pdf", "svg")):
    apply_thesis_style(lang=lang, verbose=True)
    txt = TEXTS[lang]
    raw = np.load(os.path.join(data_dir, "raw_data.npz"))
    with open(os.path.join(data_dir, "metrics_summary.json"), "r", encoding="utf-8") as f:
        metrics = json.load(f)

    results = {
        "01": plot_01_tunnel_trajectory_closure(raw, metrics, out_dir, txt, formats, dpi),
        "02": plot_02_tunnel_speed_degeneracy(raw, metrics, out_dir, txt, formats, dpi),
        "03": plot_03_velocity_alignment_imu(raw, metrics, out_dir, txt, formats, dpi),
        "04": plot_04_chi2_multipath_gating(raw, metrics, out_dir, txt, formats, dpi),
        "05": plot_05_attitude_and_covariance(raw, metrics, out_dir, txt, formats, dpi),
    }
    for k, paths in results.items():
        print(f"Figure {k} saved: " + ", ".join(f"{ext.upper()}={os.path.basename(p)}" for ext, p in paths.items()))
    return results


def main():
    parser = argparse.ArgumentParser(description="Generate tunnel degeneracy thesis figures (PDF, SVG, 600 DPI PNG).")
    parser.add_argument("--data-dir", required=True)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--lang", choices=["zh", "en"], default="zh")
    parser.add_argument("--dpi", type=int, default=600)
    args = parser.parse_args()
    generate_all(args.data_dir, args.out_dir, lang=args.lang, dpi=args.dpi)


if __name__ == "__main__":
    main()
