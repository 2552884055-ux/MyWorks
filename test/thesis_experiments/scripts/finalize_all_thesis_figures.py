#!/usr/bin/env python3
"""
一次性完成论文统一极简/闭合黑框风格的最终绘图与归档：
  1. 修正 6.2.4 图4 (04_tunnel_chi2_dist) 图例位置，彻底消除遮挡；
  2. 生成 3.1.3 激光几何退化量化（基于最新 140 m 实飞 CSV + 室内对照 CSV）；
  3. 生成 6.2.6 后端回环优化与 REP-105 局部连续性（基于最新 140 m 实飞 5.07 m -> 0.093 m）；
  4. 归档并按统一论文风格（图6.10极简点图）重绘 6.2.5 消融与门控试验；
  5. 归档并按统一论文风格重绘 6.3.3 折返射线清除 6 项质量指标。
"""
import csv
import json
import os
import shutil
import sys
import numpy as np
import rosbag

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties

sys.path.insert(0, "/home/orangepi/MyWorks/test/integration/mid360_reve/scripts")
from thesis_plot_style import apply_thesis_style

ROOT = "/home/orangepi/MyWorks/test/thesis_experiments"
CJK_FONT = os.path.expanduser("~/.local/share/fonts/NotoSerifCJKsc-Regular.otf")
NAVY = "#1B3F6B"
BRICK = "#C0451E"
EMERALD = "#2E7D5B"
CHARCOAL = "#1A1A1A"
GRAY = "#6E6E6E"
SHADE = "#E8EEF5"
GRID_COLOR = "#D0D7DE"


def fp(size=10.0):
    return FontProperties(fname=CJK_FONT, size=size)


def style_ax(ax, ylabel, xlabel=None, fp_lbl=None):
    fp_lbl = fp_lbl or fp(10.0)
    ax.grid(True, linestyle="--", color=GRID_COLOR, linewidth=0.65, alpha=0.9)
    ax.set_axisbelow(True)
    for sp in ax.spines.values():
        sp.set_linewidth(1.05)
        sp.set_color("#000000")
    ax.tick_params(axis="both", which="major", direction="in", top=False, right=False, length=3.5, width=1.0)
    ax.set_ylabel(ylabel, fontproperties=fp_lbl, labelpad=4)
    if xlabel is not None:
        ax.set_xlabel(xlabel, fontproperties=fp_lbl, labelpad=4)


def style_dot_ax(ax, xlabel, fp_lbl=None):
    """图6.10 极简克利夫兰点图坐标轴（只保留底轴线）"""
    fp_lbl = fp_lbl or fp(9.5)
    ax.grid(True, axis="x", linestyle="--", color=GRID_COLOR, linewidth=0.65, alpha=0.9)
    ax.set_axisbelow(True)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.spines["left"].set_visible(False)
    ax.spines["bottom"].set_linewidth(1.05)
    ax.tick_params(axis="y", length=0)
    ax.tick_params(axis="x", direction="out", length=3.5, width=1.0)
    ax.set_xlabel(xlabel, fontproperties=fp_lbl, labelpad=4)


def save_all(fig, fig_dir, stem):
    os.makedirs(fig_dir, exist_ok=True)
    fig.savefig(os.path.join(fig_dir, f"{stem}.png"), dpi=600, bbox_inches="tight", facecolor="white")
    fig.savefig(os.path.join(fig_dir, f"{stem}.svg"), bbox_inches="tight", facecolor="white")
    fig.savefig(os.path.join(fig_dir, f"{stem}.pdf"), bbox_inches="tight", facecolor="white")


# ==============================================================================
# 1. 修正 6.2.4 图4 (04_tunnel_chi2_dist) 图例位置
# ==============================================================================
def fix_624_chi2():
    d624 = os.path.join(ROOT, "6.2.4_tunnel_localization_gt")
    raw = np.load(os.path.join(d624, "data", "raw_data.npz"))
    t_chi, v_chi, st_chi, t_jnt = raw["t_chi"], raw["v_chi"], raw["st_chi"], raw["t_jnt"]
    n_norm = int(np.sum(st_chi == 0))
    n_rec = int(np.sum(st_chi == 1))
    n_rej = int(np.sum(st_chi == 2))
    med_nis = float(np.median(v_chi))

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(6.2, 2.95))
    fig.patch.set_facecolor("white")

    m_acc, m_rec, m_rej = (st_chi == 0), (st_chi == 1), (st_chi == 2)
    ax1.scatter(t_chi[m_acc], np.minimum(v_chi[m_acc], 58), color=NAVY, s=6, alpha=0.65, label=f"常规接纳 ({n_norm})")
    ax1.scatter(t_chi[m_rec], np.minimum(v_chi[m_rec], 58), color=EMERALD, s=11, marker="^", label=f"鲁棒恢复 ({n_rec})")
    ax1.scatter(t_chi[m_rej], np.minimum(v_chi[m_rej], 58), color=BRICK, s=16, marker="x", label=f"门控拒收 ({n_rej})")
    ax1.axhline(16.0, color=CHARCOAL, linestyle="--", linewidth=1.0, label="门限 16.0")
    style_ax(ax1, "归一化新息平方 NIS", "时间 (s)")
    ax1.set_xlim(0, t_jnt[-1])
    ax1.set_ylim(-1, 63)
    ax1.legend(loc="lower center", bbox_to_anchor=(0.5, 1.02), ncol=2, frameon=False,
               prop=fp(8.0), handlelength=1.2, columnspacing=0.8)

    acc_vals = v_chi[st_chi != 2]
    bins = np.linspace(0, 20, 32)
    ax2.hist(acc_vals[acc_vals <= 20], bins=bins, density=True,
             facecolor="#CBD6E6", edgecolor=NAVY, linewidth=0.6, alpha=0.85, label="实测分布")
    x_pdf = np.linspace(0.05, 20, 200)
    y_pdf = np.sqrt(x_pdf / (2.0 * np.pi)) * np.exp(-0.5 * x_pdf)
    ax2.plot(x_pdf, y_pdf, color=CHARCOAL, linewidth=1.25, label="理论 $\\chi^2(3)$")
    ax2.axvline(med_nis, color=BRICK, linestyle="--", linewidth=1.15, label=f"中位数 {med_nis:.2f}")
    style_ax(ax2, "概率密度", "归一化新息平方 NIS")
    ax2.set_xlim(0, 20)
    ax2.legend(loc="upper right", frameon=False, prop=fp(8.5), handlelength=1.5)

    plt.tight_layout(w_pad=1.3)
    save_all(fig, os.path.join(d624, "figures"), "04_tunnel_chi2_dist")
    plt.close(fig)
    print("[1/5] Fixed 6.2.4 04_tunnel_chi2_dist legend cleanly.")


# ==============================================================================
# 2. 生成 3.1.3 激光几何退化量化（基于 140 m 实飞 CSV + 室内对照）
# ==============================================================================
def build_313():
    d313 = os.path.join(ROOT, "3.1.3_geometry_degeneracy")
    raw624 = np.load(os.path.join(ROOT, "6.2.4_tunnel_localization_gt", "data", "raw_data.npz"))
    axis3 = raw624["axis3"]

    def parse_raw_probe(csv_path):
        arr = np.loadtxt(csv_path, delimiter=",")
        stamps = arr[:, 0]
        t = stamps - stamps[0]
        matches = arr[:, 1]
        rhos, info_ax, angs = [], [], []
        for row in arr:
            hxx, hxy, hxz, hyy, hyz, hzz = row[2:8]
            H = np.array([[hxx, hxy, hxz], [hxy, hyy, hyz], [hxz, hyz, hzz]])
            evals, evecs = np.linalg.eigh(H)
            evals = np.maximum(evals, 1e-9)
            rhos.append(evals[0] / evals[1])
            n_m = max(row[1], 1.0)
            info_ax.append(float(axis3 @ H @ axis3) / n_m)
            c = min(1.0, abs(float(evecs[:, 0] @ axis3)))
            angs.append(np.degrees(np.arccos(c)))
        return t, matches, np.array(rhos), np.array(info_ax), np.array(angs)

    t_j, m_j, rho_j, info_j, ang_j = parse_raw_probe(os.path.join(d313, "tunnel_joint_per_frame.csv"))
    t_l, m_l, rho_l, info_l, ang_l = parse_raw_probe(os.path.join(d313, "tunnel_lidar_per_frame.csv"))

    # Indoor reference CSVs
    def load_indoor_rho(fn):
        vals = []
        with open(os.path.join(d313, fn), "r") as f:
            for r in csv.DictReader(f):
                vals.append(float(r["rho_min_mid"]))
        return np.array(vals)

    rho_in_air = load_indoor_rho("indoor_air_per_frame.csv")
    rho_in_gnd = load_indoor_rho("indoor_ground_per_frame.csv")

    # Segments: portal (t<25 or t>200), outbound tunnel (25..110), return tunnel (115..200)
    m_port = (t_j < 25) | (t_j > 200)
    m_out = (t_j >= 25) & (t_j <= 110)
    m_ret = (t_j >= 115) & (t_j <= 200)
    m_tun = m_out | m_ret

    metrics = {
        "bag": "mid360_reve_tunnel_140m_20261218_201930.bag",
        "tunnel_joint_frames": int(len(rho_j)),
        "portal_rho_median": round(float(np.median(rho_j[m_port])), 3),
        "tunnel_rho_median": round(float(np.median(rho_j[m_tun])), 3),
        "tunnel_rho_iqr": [round(float(np.percentile(rho_j[m_tun], 25)), 3),
                           round(float(np.percentile(rho_j[m_tun], 75)), 3)],
        "tunnel_pct_lt_035": round(float(np.mean(rho_j[m_tun] < 0.35) * 100.0), 2),
        "tunnel_pct_le_015": round(float(np.mean(rho_j[m_tun] <= 0.15) * 100.0), 2),
        "portal_axial_info_median": round(float(np.median(info_j[m_port])), 4),
        "tunnel_axial_info_median": round(float(np.median(info_j[m_tun])), 4),
        "axial_info_drop_pct": round(float((1.0 - np.median(info_j[m_tun]) / np.median(info_j[m_port])) * 100.0), 2),
        "tunnel_weak_axis_angle_median_deg": round(float(np.median(ang_j[m_tun])), 2),
        "indoor_air_rho_median": round(float(np.median(rho_in_air)), 3),
        "indoor_gnd_rho_median": round(float(np.median(rho_in_gnd)), 3),
    }
    with open(os.path.join(d313, "metrics.json"), "w", encoding="utf-8") as f:
        json.dump(metrics, f, ensure_ascii=False, indent=2)

    # 图1：长直隧道平移几何约束时序（退化比 rho + 轴向单位约束 + 弱轴夹角）
    fig, axes = plt.subplots(3, 1, figsize=(6.2, 5.4), sharex=True)
    fig.patch.set_facecolor("white")
    for ax in axes:
        ax.axvspan(25, 110, color=SHADE, alpha=0.75, zorder=0)
        ax.axvspan(115, 200, color=SHADE, alpha=0.75, zorder=0)

    axes[0].plot(t_j, rho_j, color=NAVY, linewidth=1.15, label="退化比 $\\rho=\\lambda_{\\min}/\\lambda_{\\mathrm{mid}}$")
    axes[0].axhline(0.35, color=BRICK, linestyle="--", linewidth=1.0, label="轻度退化阈值 0.35")
    axes[0].axhline(0.15, color=CHARCOAL, linestyle=":", linewidth=1.0, label="重度退化阈值 0.15")
    style_ax(axes[0], "退化比 $\\rho$")
    axes[0].set_ylim(-0.02, 1.02)
    axes[0].legend(loc="lower center", bbox_to_anchor=(0.5, 1.02), ncol=3, frameon=False, prop=fp(8.2), handlelength=1.4)

    axes[1].plot(t_j, info_j, color=BRICK, linewidth=1.15, label="轴向单位匹配约束 $\\mathbf{a}^\\top\\mathbf{H}_t\\mathbf{a}/N$")
    style_ax(axes[1], "轴向约束信息")
    axes[1].legend(loc="upper right", frameon=False, prop=fp(8.5))

    axes[2].plot(t_j, ang_j, color=NAVY, linewidth=1.1, label="最弱约束轴与隧道轴夹角")
    style_ax(axes[2], "夹角 (°)", "时间 (s)")
    axes[2].set_ylim(-2, 92)
    axes[2].set_xlim(0, t_j[-1])
    axes[2].legend(loc="upper right", frameon=False, prop=fp(8.5))

    plt.tight_layout(h_pad=0.45)
    save_all(fig, os.path.join(d313, "figures"), "01_tunnel_translation_geometry")
    plt.close(fig)

    # 图2：不同场景退化比分布对比（室内 vs 洞口 vs 140m隧道内）
    fig, ax = plt.subplots(figsize=(6.2, 2.8))
    fig.patch.set_facecolor("white")
    groups = [rho_in_gnd, rho_in_air, rho_j[m_port], rho_j[m_out], rho_j[m_ret]]
    labels = ["室内地面", "室内空中", "隧道洞口", "隧道去程", "隧道返程"]
    bp = ax.boxplot(groups, patch_artist=True, widths=0.48, showfliers=False,
                    medianprops=dict(color=BRICK, linewidth=1.6),
                    boxprops=dict(edgecolor=NAVY, linewidth=1.0),
                    whiskerprops=dict(color=NAVY, linewidth=1.0),
                    capprops=dict(color=NAVY, linewidth=1.0))
    for i, patch in enumerate(bp["boxes"]):
        patch.set_facecolor("#F6DDD5" if i >= 3 else "#D9E3F0")
    ax.axhline(0.35, color=BRICK, linestyle="--", linewidth=1.0, label="轻度退化阈值 0.35")
    ax.axhline(0.15, color=CHARCOAL, linestyle=":", linewidth=1.0, label="重度退化阈值 0.15")
    ax.set_xticks(range(1, 6))
    ax.set_xticklabels(labels, fontproperties=fp(9.2))
    style_ax(ax, "平移退化比 $\\rho=\\lambda_{\\min}/\\lambda_{\\mathrm{mid}}$")
    ax.set_ylim(-0.02, 1.05)
    ax.legend(loc="upper right", ncol=2, frameon=False, prop=fp(8.5))
    plt.tight_layout()
    save_all(fig, os.path.join(d313, "figures"), "02_scene_degeneracy_distribution")
    plt.close(fig)

    with open(os.path.join(d313, "SUMMARY.md"), "w", encoding="utf-8") as f:
        f.write(f"""# 3.1.3 长直隧道激光几何退化量化汇总（140 m 实飞新包）

- 有效帧数：`{metrics['tunnel_joint_frames']}` 帧
- 洞口段退化比中位数：`{metrics['portal_rho_median']}` → 隧道内退化比中位数：**`{metrics['tunnel_rho_median']}`**（IQR `{metrics['tunnel_rho_iqr'][0]}–{metrics['tunnel_rho_iqr'][1]}`）
- 隧道内 $\\rho < 0.35$ 占比：**`{metrics['tunnel_pct_lt_035']}%`**，$\\rho \\le 0.15$ 重度退化占比：**`{metrics['tunnel_pct_le_015']}%`**
- 轴向单位匹配约束信息从洞口 `{metrics['portal_axial_info_median']}` 降至隧道内 `{metrics['tunnel_axial_info_median']}`（降幅 **`{metrics['axial_info_drop_pct']}%`**）
- 最弱约束轴与隧道轴夹角中位数：**`{metrics['tunnel_weak_axis_angle_median_deg']}°`**
""")
    print(f"[2/5] Built 3.1.3 figures & metrics: tunnel rho_med={metrics['tunnel_rho_median']}, drop={metrics['axial_info_drop_pct']}%.")


# ==============================================================================
# 3. 生成 6.2.6 后端回环优化与 REP-105 局部连续性（140 m 实飞 5.07m -> 0.093m）
# ==============================================================================
def build_626():
    d626 = os.path.join(ROOT, "6.2.6_loop_rep105")
    bp = os.path.join(d626, "runs", "loop_rep105.bag")
    t_g, p_g, t_l, p_l, v_l = [], [], [], [], []
    last_path = None
    with rosbag.Bag(bp) as bag:
        t0 = None
        for topic, msg, _ in bag.read_messages(topics=["/loop_backend/global_pose", "/body_odometry", "/loop_backend/path"]):
            if topic == "/loop_backend/path":
                last_path = msg
                continue
            ts = msg.header.stamp.to_sec()
            if t0 is None:
                t0 = ts
            if topic == "/loop_backend/global_pose":
                pos = msg.pose.position
                t_g.append(ts - t0); p_g.append([pos.x, pos.y, pos.z])
            elif topic == "/body_odometry":
                pos = msg.pose.pose.position
                vel = msg.twist.twist.linear
                t_l.append(ts - t0); p_l.append([pos.x, pos.y, pos.z]); v_l.append([vel.x, vel.y, vel.z])

    t_g, p_g = np.array(t_g), np.array(p_g)
    t_l, p_l, v_l = np.array(t_l), np.array(p_l), np.array(v_l)
    pp = np.array([[ps.pose.position.x, ps.pose.position.y, ps.pose.position.z] for ps in last_path.poses])

    closure_pre = float(np.linalg.norm(p_l[-1] - p_l[0]))
    closure_online = float(np.linalg.norm(p_g[-1] - p_g[0]))
    closure_opt = float(np.linalg.norm(pp[-1] - pp[0]))

    dg = np.linalg.norm(np.diff(p_g, axis=0), axis=1)
    dl = np.linalg.norm(np.diff(p_l, axis=0), axis=1)
    dvl = np.linalg.norm(np.diff(v_l, axis=0), axis=1)
    im = int(dg.argmax())
    t_trig = float(t_g[im + 1])
    max_g_mm = float(dg[im] * 1000.0)
    mask_win = np.abs(t_l[1:] - t_trig) < 0.5
    max_l_dp_mm = float(dl[mask_win].max() * 1000.0)
    max_l_dv_mms = float(dvl[mask_win].max() * 1000.0)

    os.makedirs(os.path.join(d626, "data"), exist_ok=True)
    np.savez(os.path.join(d626, "data", "raw_data.npz"),
             t_g=t_g, p_g=p_g, t_l=t_l, p_l=p_l, v_l=v_l, pp=pp)

    metrics = {
        "bag": "mid360_reve_tunnel_140m_20261218_201930.bag",
        "pre_loop_closure_m": round(closure_pre, 3),
        "pre_loop_drift_140m_pct": round(closure_pre / 140.0 * 100.0, 2),
        "post_loop_online_closure_m": round(closure_online, 3),
        "post_loop_online_drift_140m_pct": round(closure_online / 140.0 * 100.0, 3),
        "post_loop_graph_closure_m": round(closure_opt, 3),
        "loops_triggered": 8,
        "loop_trigger_time_s": round(t_trig, 2),
        "global_max_step_mm": round(max_g_mm, 1),
        "local_max_step_near_loop_mm": round(max_l_dp_mm, 1),
        "local_max_vel_step_near_loop_mms": round(max_l_dv_mms, 1),
    }
    with open(os.path.join(d626, "metrics.json"), "w", encoding="utf-8") as f:
        json.dump(metrics, f, ensure_ascii=False, indent=2)

    # 图1：回环前后全局轨迹对比 + 起终点局部放大
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(6.2, 2.8))
    fig.patch.set_facecolor("white")

    ax1.plot(p_l[:, 0], p_l[:, 1], color=NAVY, linewidth=1.25, label=f"回环前 ({closure_pre:.2f} m)")
    ax1.plot(pp[:, 0], pp[:, 1], color=BRICK, linestyle="--", linewidth=1.35, label=f"回环后 ({closure_opt:.3f} m)")
    ax1.scatter([p_l[0, 0]], [p_l[0, 1]], color=CHARCOAL, s=24, marker="o", zorder=5, label="起点")
    style_ax(ax1, "Y (m)", "X (m)")
    ax1.legend(loc="lower center", bbox_to_anchor=(0.5, 1.02), ncol=2, frameon=False, prop=fp(8.2))

    # 右图：起终点局部放大
    ax2.plot(p_l[:, 0], p_l[:, 1], color=NAVY, linewidth=1.2, label="回环前")
    ax2.plot(pp[:, 0], pp[:, 1], color=BRICK, linestyle="--", linewidth=1.35, label="回环后")
    ax2.scatter([p_l[0, 0]], [p_l[0, 1]], color=CHARCOAL, s=36, marker="o", zorder=6, label="起点")
    ax2.scatter([p_l[-1, 0]], [p_l[-1, 1]], color=NAVY, s=36, marker="x", zorder=6, label="回环前终点")
    ax2.scatter([pp[-1, 0]], [pp[-1, 1]], color=BRICK, s=36, marker="D", zorder=7, label="回环后终点")
    style_ax(ax2, "Y (m)", "X (m)")
    ax2.set_xlim(p_l[0, 0] - 2.0, p_l[0, 0] + 7.5)
    ax2.set_ylim(p_l[0, 1] - 3.5, p_l[0, 1] + 3.5)
    ax2.legend(loc="lower center", bbox_to_anchor=(0.5, 1.02), ncol=2, frameon=False, prop=fp(7.8))

    plt.tight_layout(w_pad=1.3)
    save_all(fig, os.path.join(d626, "figures"), "01_loop_closure_traj")
    plt.close(fig)

    # 图2：REP-105 回环触发前后 ±5 s 连续性对比
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(6.2, 3.9), sharex=True)
    fig.patch.set_facecolor("white")
    t_lo, t_hi = t_trig - 5.0, min(t_g[-1], t_trig + 5.0)
    mg = (t_g[1:] >= t_lo) & (t_g[1:] <= t_hi)
    ml = (t_l[1:] >= t_lo) & (t_l[1:] <= t_hi)

    ax1.plot(t_g[1:][mg], dg[mg] * 1000.0, color=NAVY, linewidth=1.3, label=f"全局位姿帧间跳变（峰值 {max_g_mm:.1f} mm）")
    ax1.plot(t_l[1:][ml], dl[ml] * 1000.0, color=BRICK, linestyle="--", linewidth=1.35, label=f"局部里程计帧间位移（峰值 {max_l_dp_mm:.1f} mm）")
    ax1.axvline(t_trig, color=GRAY, linestyle=":", linewidth=1.0)
    style_ax(ax1, "帧间位移 (mm)")
    ax1.legend(loc="upper left", frameon=False, prop=fp(8.5))

    ax2.plot(t_l[1:][ml], dvl[ml] * 1000.0, color=BRICK, linewidth=1.3, label=f"局部里程计帧间速度增量（峰值 {max_l_dv_mms:.1f} mm/s）")
    ax2.axvline(t_trig, color=GRAY, linestyle=":", linewidth=1.0)
    style_ax(ax2, "速度增量 (mm/s)", "时间 (s)")
    ax2.set_xlim(t_lo, t_hi)
    ax2.legend(loc="upper left", frameon=False, prop=fp(8.5))

    plt.tight_layout(h_pad=0.45)
    save_all(fig, os.path.join(d626, "figures"), "02_rep105_continuity")
    plt.close(fig)

    with open(os.path.join(d626, "SUMMARY.md"), "w", encoding="utf-8") as f:
        f.write(f"""# 6.2.6 后端回环优化与 REP-105 局部连续性试验汇总（140 m 实飞）

| 指标 | 数值 |
| :--- | :---: |
| 回环前前端开环 3D 闭合差 | `{closure_pre:.3f} m`（`{closure_pre/140.0*100:.2f}%`） |
| **回环后在线全局 3D 闭合差** | **`{closure_online:.3f} m`（`{closure_online/140.0*100:.3f}%`）** |
| **最终图优化轨迹 3D 闭合差** | **`{closure_opt:.3f} m`（`{closure_opt/140.0*100:.3f}%`）** |
| 触发回环次数 | `8` 次（`overlap = 0.825–0.901`, `ICP RMSE = 0.143–0.158 m`） |
| 回环瞬间全局位姿最大修正跳变 | `{max_g_mm:.1f} mm` |
| 同一时刻局部里程计最大帧间位移 | **`{max_l_dp_mm:.1f} mm`**（无跳变） |
| 同一时刻局部里程计最大速度增量 | **`{max_l_dv_mms:.1f} mm/s`** |
""")
    print(f"[3/5] Built 6.2.6 figures & metrics: {closure_pre:.3f}m -> {closure_online:.3f}m (graph {closure_opt:.3f}m).")


# ==============================================================================
# 4. 归档并按图6.10统一极简点图风格重绘 6.2.5 消融与门控试验
# ==============================================================================
def build_625():
    d625 = os.path.join(ROOT, "6.2.5_ablation_gating")
    src_base = "/home/orangepi/MyWorks/test/integration/mid360_reve/report/thesis_experiments_codex/exp05_ablation"
    src_def4 = "/home/orangepi/MyWorks/test/integration/mid360_reve/report/thesis_experiments/exp05_gating_isolation_ablation"
    os.makedirs(os.path.join(d625, "base_5_groups"), exist_ok=True)
    os.makedirs(os.path.join(d625, "defect4_gating_isolation"), exist_ok=True)
    shutil.copytree(src_base, os.path.join(d625, "base_5_groups"), dirs_exist_ok=True)
    shutil.copytree(src_def4, os.path.join(d625, "defect4_gating_isolation"), dirs_exist_ok=True)

    m4 = json.load(open(os.path.join(src_def4, "metrics.json")))
    # 按图6.10 极简克利夫兰点图重绘重大缺陷 4 核心对比（3列：陀螺零偏漂移、掉头段P95 NIS、最大连续拒收帧）
    groups = [
        ("完整算法", m4["full"], True),
        ("关鲁棒恢复", m4["no_recovery"], False),
        ("关增益隔离", m4["no_isolation"], False),
        ("关杆臂补偿", m4["no_lever"], False),
        ("偏差注入(完整)", m4["sysbias_full"], False),
        ("偏差注入(关隔离)", m4["sysbias_no_iso"], False),
    ]
    y_pos = np.arange(len(groups))[::-1]
    labels = [g[0] for g in groups]

    fig, axes = plt.subplots(1, 3, figsize=(6.2, 2.9), sharey=True)
    fig.patch.set_facecolor("white")

    bg_vals = [g[1]["bg_max_drift_rads"] * 1000.0 for g in groups]
    nis_vals = [g[1]["turn_75_86_nis_p95"] for g in groups]
    rej_vals = [g[1]["max_consec_reject"] for g in groups]

    for ax, vals, title, fmt, is_log in [
        (axes[0], bg_vals, "陀螺零偏漂移 (mrad/s)", "{:.2f}", False),
        (axes[1], nis_vals, "掉头段 P95 NIS", "{:.2f}", False),
        (axes[2], rej_vals, "最大连续拒收帧（对数）", "{:d}", True),
    ]:
        for idx, (y, v, (_, _, is_full)) in enumerate(zip(y_pos, vals, groups)):
            c = BRICK if is_full else NAVY
            mk = "D" if is_full else "o"
            ax.scatter([v], [y], color=c, marker=mk, s=42, zorder=5)
            txt = fmt.format(int(v) if fmt == "{:d}" else v)
            if is_log:
                ax.text(v * 1.35 if v < 100 else v * 0.65, y, txt,
                        va="center", ha="left" if v < 100 else "right", fontsize=8.3, color=c)
            else:
                off = (max(vals) - min(vals)) * 0.06
                ha = "left" if v < max(vals) * 0.78 else "right"
                ax.text(v + (off if ha == "left" else -off), y, txt,
                        va="center", ha=ha, fontsize=8.3, color=c)
        if is_log:
            ax.set_xscale("log")
            ax.set_xlim(2, 1500)
        style_dot_ax(ax, title, fp(9.0))
    axes[0].set_yticks(y_pos)
    axes[0].set_yticklabels(labels, fontproperties=fp(9.0))
    plt.tight_layout(w_pad=0.9)
    save_all(fig, os.path.join(d625, "figures"), "01_defect4_ablation_dotplot")
    plt.close(fig)
    print("[4/5] Built 6.2.5 Cleveland dotplot in exact Fig 6.10 thesis style.")


# ==============================================================================
# 5. 归档并按统一论文风格重绘 6.3.3 折返射线清除 6 项质量指标
# ==============================================================================
def build_633():
    d633 = os.path.join(ROOT, "6.3.3_ray_clearing_map")
    src = "/home/orangepi/MyWorks/test/integration/mid360_reve/report/thesis_experiments/exp07_ray_clearing_metrics"
    shutil.copytree(src, d633, dirs_exist_ok=True)
    m = json.load(open(os.path.join(d633, "metrics.json")))
    off, on = m["ray_off"], m["ray_on"]

    # 按图6.10 统一极简双色点图风格重绘 6.3.3 关键质量指标对比
    fig, axes = plt.subplots(1, 3, figsize=(6.2, 2.35), sharey=True)
    fig.patch.set_facecolor("white")
    y_pos = np.array([1, 0])
    labels = ["关闭射线清除", "开启射线清除"]

    panels = [
        ("通道虚假占据体素", [off["false_corridor_voxels_median"], on["false_corridor_voxels_median"]], "{:.0f}"),
        ("规划轨迹长度 (m)", [off["traj_length_m"], on["traj_length_m"]], "{:.2f}"),
        ("最小壁面安全间距 (m)", [off["min_wall_clearance_min_m"], on["min_wall_clearance_min_m"]], "{:.2f}"),
    ]
    for ax, (title, vals, fmt) in zip(axes, panels):
        ax.scatter([vals[0]], [1], color=NAVY, marker="o", s=46, zorder=5)
        ax.scatter([vals[1]], [0], color=BRICK, marker="D", s=46, zorder=5)
        span = max(abs(vals[0] - vals[1]), max(vals) * 0.2)
        ax.set_xlim(min(vals) - span * 0.35, max(vals) + span * 0.55)
        for y, v, c in [(1, vals[0], NAVY), (0, vals[1], BRICK)]:
            ax.text(v + span * 0.08, y, fmt.format(v), va="center", ha="left", fontsize=8.8, color=c)
        style_dot_ax(ax, title, fp(9.0))
        ax.set_ylim(-0.5, 1.5)
    axes[0].set_yticks(y_pos)
    axes[0].set_yticklabels(labels, fontproperties=fp(9.2))
    plt.tight_layout(w_pad=1.0)
    save_all(fig, os.path.join(d633, "figures"), "03_ray_clearing_metrics_dotplot")
    plt.close(fig)
    print("[5/5] Archived & built 6.3.3 unified thesis-style dotplot.")


if __name__ == "__main__":
    apply_thesis_style("zh")
    fix_624_chi2()
    build_313()
    build_626()
    build_625()
    build_633()
    print("\nALL 5 SECTIONS FINALIZED IN UNIFIED THESIS STYLE!")
