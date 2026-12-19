#!/usr/bin/env python3
"""
6.2.4 长直隧道退化定位与沿程精度试验（140 m 实飞，每 5 m 悬停真值标记点）
统一按论文初稿（图6.3/图6.6/图6.8/图6.10）完全一致风格出图并输出 metrics.json / SUMMARY.md / CSV / NPZ。
"""
import csv
import json
import os
import re
import sys
import numpy as np
import rosbag
from sensor_msgs import point_cloud2 as pc2

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
from matplotlib.font_manager import FontProperties

sys.path.insert(0, "/home/orangepi/MyWorks/test/integration/mid360_reve/scripts")
from thesis_plot_style import apply_thesis_style

OUT_DIR = "/home/orangepi/MyWorks/test/thesis_experiments/6.2.4_tunnel_localization_gt"
RUNS_DIR = os.path.join(OUT_DIR, "runs")
FIG_DIR = os.path.join(OUT_DIR, "figures")
DATA_DIR = os.path.join(OUT_DIR, "data")
os.makedirs(FIG_DIR, exist_ok=True)
os.makedirs(DATA_DIR, exist_ok=True)

CJK_FONT_PATH = os.path.expanduser("~/.local/share/fonts/NotoSerifCJKsc-Regular.otf")
NAVY = "#1B3F6B"
BRICK = "#C0451E"
CHARCOAL = "#1A1A1A"
GRAY = "#6E6E6E"
SHADE = "#E8EEF5"
GRID_COLOR = "#D0D7DE"


def fp(size=10.0):
    return FontProperties(fname=CJK_FONT_PATH, size=size)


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


def save_fig(fig, stem):
    fig.savefig(os.path.join(FIG_DIR, f"{stem}.png"), dpi=600, bbox_inches="tight", facecolor="white")
    fig.savefig(os.path.join(FIG_DIR, f"{stem}.svg"), bbox_inches="tight", facecolor="white")
    fig.savefig(os.path.join(FIG_DIR, f"{stem}.pdf"), bbox_inches="tight", facecolor="white")


def load_run(name):
    bag_path = os.path.join(RUNS_DIR, name, "odom.bag")
    t_odom, p_odom, v_odom, q_odom, lat_ms = [], [], [], [], []
    t_reve, v_reve = [], []
    with rosbag.Bag(bag_path) as bag:
        t0 = None
        for topic, msg, bag_t in bag.read_messages(topics=["/Odometry", "/reve/velocity"]):
            ts = msg.header.stamp.to_sec()
            if t0 is None:
                t0 = ts
            if topic == "/Odometry":
                t_odom.append(ts - t0)
                pos = msg.pose.pose.position
                ori = msg.pose.pose.orientation
                vel = msg.twist.twist.linear
                p_odom.append([pos.x, pos.y, pos.z])
                q_odom.append([ori.x, ori.y, ori.z, ori.w])
                v_odom.append([vel.x, vel.y, vel.z])
                dt_ms = (bag_t.to_sec() - ts) * 1000.0
                if 0.0 < dt_ms < 500.0:
                    lat_ms.append(dt_ms)
            else:
                t_reve.append(ts - t0)
                vl = msg.twist.twist.linear
                v_reve.append([vl.x, vl.y, vl.z])
    return (
        np.array(t_odom), np.array(p_odom), np.array(v_odom), np.array(q_odom),
        np.array(lat_ms), np.array(t_reve), np.array(v_reve), t0
    )


def load_cloud_downsampled(name, stride_msg=5, stride_pt=8):
    bag_path = os.path.join(RUNS_DIR, name, "odom.bag")
    pts = []
    idx = 0
    with rosbag.Bag(bag_path) as bag:
        for _, msg, _ in bag.read_messages(topics=["/cloud_registered"]):
            if idx % stride_msg == 0:
                k = 0
                for p in pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
                    if k % stride_pt == 0:
                        pts.append(p)
                    k += 1
            idx += 1
    return np.array(pts, dtype=np.float32) if pts else np.zeros((0, 3), dtype=np.float32)


def parse_chi2(log_path, t0_abs):
    txt = open(log_path, errors="ignore").read()
    times, vals, states = [], [], []  # 0=normal_acc, 1=recov_acc, 2=rej
    for line in txt.splitlines():
        m = re.search(r"chi2=([0-9.]+)", line)
        if not m:
            continue
        tm = re.search(r"\[\d+\.\d+,\s*(\d+\.\d+)\]", line)
        ts = float(tm.group(1)) - t0_abs if tm else np.nan
        c = float(m.group(1))
        if "accepted" in line.lower():
            st = 1 if ("recover" in line.lower() or c > 16.0) else 0
        elif "rejected" in line.lower():
            st = 2
        else:
            continue
        times.append(ts)
        vals.append(c)
        states.append(st)
    return np.array(times), np.array(vals), np.array(states)


def detect_29_markers(t, s3, spd):
    """Detect the 29 5m hover stops (0,5,...,70,65,...,0 m) from Joint IESKF low-speed segments."""
    low = spd < 0.22
    segs = []
    in_seg = False
    for i, val in enumerate(low):
        if val and not in_seg:
            st = i
            in_seg = True
        elif not val and in_seg:
            if t[i - 1] - t[st] >= 0.4:
                if segs and t[st] - segs[-1][1] < 1.5:
                    segs[-1] = (segs[-1][0], t[i - 1], segs[-1][2], i)
                else:
                    segs.append((t[st], t[i - 1], st, i))
            in_seg = False
    if in_seg and t[-1] - t[st] >= 0.4:
        segs.append((t[st], t[-1], st, len(t)))

    # Merge double-stop at start (ground + initial hover, both ~0 m) and end (hover + landed)
    merged = []
    for seg in segs:
        sm = float(np.median(s3[seg[2]:seg[3]]))
        if merged and abs(sm - merged[-1][4]) < 1.2 and (seg[0] - merged[-1][1]) < 4.0:
            prev = merged[-1]
            merged[-1] = (prev[0], seg[1], prev[2], seg[3], float(np.median(s3[prev[2]:seg[3]])))
        else:
            merged.append((seg[0], seg[1], seg[2], seg[3], sm))
    return merged


def main():
    apply_thesis_style("zh")

    t_lio, p_lio, v_lio, q_lio, lat_lio, _, _, t0_lio = load_run("pure_lio")
    t_jnt, p_jnt, v_jnt, q_jnt, lat_jnt, t_rv, v_rv, t0_jnt = load_run("joint_ieskf")

    # 3D tunnel axis defined from start to turnaround peak of Joint IESKF
    d3_jnt = np.linalg.norm(p_jnt - p_jnt[0], axis=1)
    i_peak = int(d3_jnt.argmax())
    axis3 = p_jnt[i_peak] - p_jnt[0]
    axis3 = axis3 / np.linalg.norm(axis3)

    # Project both trajectories onto 3D tunnel axis
    s_jnt = (p_jnt - p_jnt[0]) @ axis3
    s_lio = (p_lio - p_lio[0]) @ axis3
    va_jnt = v_jnt @ axis3
    va_lio = v_lio @ axis3

    # Also build horizontal (gravity-aligned) frame for clean 2D/3D display
    # Pitch angle of camera_init relative to horizontal tunnel axis
    pitch_rad = np.arcsin(axis3[2])
    # Rotate (x, z) so tunnel axis lies along +X_h (horizontal)
    u_x = axis3
    u_y = np.cross(np.array([0.0, 0.0, 1.0]), u_x)
    u_y /= np.linalg.norm(u_y)
    u_z = np.cross(u_x, u_y)
    R_h = np.vstack([u_x, u_y, u_z])  # 3x3: rows are horizontal tunnel frame axes
    ph_jnt = (p_jnt - p_jnt[0]) @ R_h.T
    ph_lio = (p_lio - p_lio[0]) @ R_h.T

    # Detect 29 5m ground-truth markers
    spd_jnt = np.linalg.norm(v_jnt, axis=1)
    stops = detect_29_markers(t_jnt, s_jnt, spd_jnt)
    true_dists = list(range(0, 75, 5)) + list(range(65, -5, -5))  # 29 markers: 0..70..0
    assert len(stops) == len(true_dists), f"Expected 29 stops, got {len(stops)}"

    marker_rows = []
    for k, ((ta, tb, si, ei, s_med_jnt), d_true) in enumerate(zip(stops, true_dists)):
        t_mid = 0.5 * (ta + tb)
        # Interpolate pure LIO at exact same stop window
        mask_lio = (t_lio >= ta) & (t_lio <= tb)
        s_med_lio = float(np.median(s_lio[mask_lio])) if mask_lio.any() else float(np.interp(t_mid, t_lio, s_lio))
        err_jnt = s_med_jnt - d_true
        err_lio = s_med_lio - d_true
        phase = "outbound" if k <= 14 else "return"
        marker_rows.append({
            "idx": k + 1,
            "phase": phase,
            "t_start_s": round(float(ta), 2),
            "t_end_s": round(float(tb), 2),
            "t_mid_s": round(float(t_mid), 2),
            "true_axial_m": float(d_true),
            "joint_axial_m": round(float(s_med_jnt), 3),
            "joint_err_m": round(float(err_jnt), 3),
            "lio_axial_m": round(float(s_med_lio), 3),
            "lio_err_m": round(float(err_lio), 3),
        })

    # Save marker CSV
    csv_path = os.path.join(DATA_DIR, "marker_errors.csv")
    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(marker_rows[0].keys()))
        w.writeheader()
        w.writerows(marker_rows)

    err_jnt_arr = np.array([r["joint_err_m"] for r in marker_rows])
    err_lio_arr = np.array([r["lio_err_m"] for r in marker_rows])
    out_err_jnt = err_jnt_arr[:15]
    ret_err_jnt = err_jnt_arr[14:]

    # Closure & drift (unified denominator = 140.0 m true round-trip distance)
    TRUE_TOTAL_M = 140.0
    closure_jnt = float(np.linalg.norm(p_jnt[-1] - p_jnt[0]))
    closure_lio = float(np.linalg.norm(p_lio[-1] - p_lio[0]))
    path_jnt = float(np.sum(np.linalg.norm(np.diff(p_jnt, axis=0), axis=1)))
    path_lio = float(np.sum(np.linalg.norm(np.diff(p_lio, axis=0), axis=1)))

    # Chi2 stats
    t_chi, v_chi, st_chi = parse_chi2(os.path.join(RUNS_DIR, "joint_ieskf", "laserMapping.log"), t0_jnt)
    n_tot = len(v_chi)
    n_norm = int(np.sum(st_chi == 0))
    n_rec = int(np.sum(st_chi == 1))
    n_rej = int(np.sum(st_chi == 2))
    pass_rate = (n_norm + n_rec) / max(1, n_tot) * 100.0
    med_nis = float(np.median(v_chi)) if n_tot else 0.0

    # Save metrics.json
    metrics = {
        "bag": "mid360_reve_tunnel_140m_20261218_201930.bag",
        "true_one_way_m": 70.0,
        "true_round_trip_m": TRUE_TOTAL_M,
        "marker_spacing_m": 5.0,
        "num_markers": len(marker_rows),
        "pure_lio": {
            "closure_3d_m": round(closure_lio, 3),
            "drift_rate_true_140m_pct": round(closure_lio / TRUE_TOTAL_M * 100.0, 2),
            "est_path_len_m": round(path_lio, 2),
            "marker_rmse_m": round(float(np.sqrt(np.mean(err_lio_arr ** 2))), 3),
            "marker_max_abs_err_m": round(float(np.max(np.abs(err_lio_arr))), 3),
            "frame_latency_mean_ms": round(float(np.mean(lat_lio)), 2) if len(lat_lio) else None,
            "frame_latency_p95_ms": round(float(np.percentile(lat_lio, 95)), 2) if len(lat_lio) else None,
        },
        "joint_ieskf": {
            "closure_3d_m": round(closure_jnt, 3),
            "drift_rate_true_140m_pct": round(closure_jnt / TRUE_TOTAL_M * 100.0, 2),
            "est_path_len_m": round(path_jnt, 2),
            "outbound_max_abs_err_m": round(float(np.max(np.abs(out_err_jnt))), 3),
            "outbound_rmse_m": round(float(np.sqrt(np.mean(out_err_jnt ** 2))), 3),
            "return_leg_net_err_m": round(float(abs((marker_rows[14]["joint_axial_m"] - marker_rows[-1]["joint_axial_m"]) - 70.0)), 3),
            "marker_rmse_m": round(float(np.sqrt(np.mean(err_jnt_arr ** 2))), 3),
            "marker_max_abs_err_m": round(float(np.max(np.abs(err_jnt_arr))), 3),
            "chi2_total": n_tot,
            "chi2_normal_acc": n_norm,
            "chi2_recov_acc": n_rec,
            "chi2_rejected": n_rej,
            "chi2_pass_rate_pct": round(pass_rate, 2),
            "chi2_median": round(med_nis, 2),
            "frame_latency_mean_ms": round(float(np.mean(lat_jnt)), 2) if len(lat_jnt) else None,
            "frame_latency_p95_ms": round(float(np.percentile(lat_jnt, 95)), 2) if len(lat_jnt) else None,
        },
        "markers": marker_rows,
    }
    with open(os.path.join(OUT_DIR, "metrics.json"), "w", encoding="utf-8") as f:
        json.dump(metrics, f, ensure_ascii=False, indent=2)

    np.savez(
        os.path.join(DATA_DIR, "raw_data.npz"),
        t_lio=t_lio, p_lio=p_lio, ph_lio=ph_lio, s_lio=s_lio, va_lio=va_lio,
        t_jnt=t_jnt, p_jnt=p_jnt, ph_jnt=ph_jnt, s_jnt=s_jnt, va_jnt=va_jnt,
        t_chi=t_chi, v_chi=v_chi, st_chi=st_chi, axis3=axis3,
    )

    # ==================================================================
    # 图1：长直隧道融合前后轨迹对比（2D 水平投影 + 3D，匹配图6.6风格）
    # ==================================================================
    fig = plt.figure(figsize=(6.2, 3.0))
    fig.patch.set_facecolor("white")

    ax1 = fig.add_subplot(1, 2, 1)
    # Show zoomed tunnel-scale view for Joint IESKF + Pure LIO divergence direction
    ax1.plot(ph_lio[:, 0], ph_lio[:, 1], color=NAVY, linewidth=1.3, label="FAST-LIO2")
    ax1.plot(ph_jnt[:, 0], ph_jnt[:, 1], color=BRICK, linestyle="--", linewidth=1.35, label="本文算法")
    ax1.scatter([0.0], [0.0], color=CHARCOAL, marker="o", s=26, zorder=5, label="起点")
    ax1.scatter([ph_jnt[-1, 0]], [ph_jnt[-1, 1]], color=BRICK, marker="D", s=30, zorder=6, label="本文终点")
    style_ax(ax1, "横向位置 Y (m)", "轴向位置 X (m)")
    ax1.set_xlim(-5, 85)
    ax1.set_ylim(-15, 15)
    ax1.legend(loc="lower center", bbox_to_anchor=(0.5, 1.02), ncol=2, frameon=False, prop=fp(8.8), handlelength=1.6)

    ax2 = fig.add_subplot(1, 2, 2, projection="3d")
    ax2.plot(ph_lio[:, 0], ph_lio[:, 1], ph_lio[:, 2], color=NAVY, linewidth=1.2, label="FAST-LIO2")
    ax2.plot(ph_jnt[:, 0], ph_jnt[:, 1], ph_jnt[:, 2], color=BRICK, linestyle="--", linewidth=1.35, label="本文算法")
    ax2.scatter([ph_jnt[-1, 0]], [ph_jnt[-1, 1]], [ph_jnt[-1, 2]], color=BRICK, marker="o", s=28)
    ax2.scatter([ph_lio[-1, 0]], [ph_lio[-1, 1]], [ph_lio[-1, 2]], color=NAVY, marker="x", s=34)
    ax2.set_xlabel("X (m)", fontproperties=fp(9.0), labelpad=4)
    ax2.set_ylabel("Y (m)", fontproperties=fp(9.0), labelpad=4)
    ax2.set_zlabel("Z (m)", fontproperties=fp(9.0), labelpad=4)
    ax2.xaxis.pane.fill = False
    ax2.yaxis.pane.fill = False
    ax2.zaxis.pane.fill = False
    ax2.view_init(elev=22, azim=-55)
    ax2.legend(loc="upper center", bbox_to_anchor=(0.5, 1.12), ncol=2, frameon=False, prop=fp(8.8), handlelength=1.6)

    plt.tight_layout(w_pad=1.2)
    save_fig(fig, "01_tunnel_traj_comparison")
    plt.close(fig)

    # ==================================================================
    # 图2：每 5 m 地面标记点沿程真值对比（重大缺陷 1 核心证据图！）
    # ==================================================================
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(6.2, 2.85))
    fig.patch.set_facecolor("white")

    idx_m = np.arange(1, 30)
    d_true_arr = np.array(true_dists)
    jnt_ax_arr = np.array([r["joint_axial_m"] for r in marker_rows])
    lio_ax_arr = np.array([r["lio_axial_m"] for r in marker_rows])

    # 左图：29个标记点的真实轴向位置 vs 本文算法估计值
    ax1.plot(idx_m, d_true_arr, color=CHARCOAL, linewidth=1.25, label="卷尺真值")
    ax1.plot(idx_m, jnt_ax_arr, color=BRICK, linestyle="--", marker="o", markersize=3.2, linewidth=1.25, label="本文算法")
    ax1.axvline(15, color=GRAY, linestyle=":", linewidth=0.9)
    ax1.text(15.4, 10, "70 m 掉头", fontproperties=fp(8.2), color=GRAY)
    style_ax(ax1, "轴向位置 (m)", "标记点序号（每 5 m）")
    ax1.set_xlim(1, 29)
    ax1.set_ylim(-3, 82)
    ax1.legend(loc="upper right", frameon=False, prop=fp(8.8), handlelength=1.6)

    # 右图：29个标记点的沿程轴向误差（绝对值，对数坐标清晰对比纯LIO发散 vs 本文误差）
    ax2.semilogy(idx_m, np.maximum(np.abs(err_lio_arr), 0.05), color=NAVY, marker="s", markersize=2.8, linewidth=1.25, label="FAST-LIO2")
    ax2.semilogy(idx_m, np.maximum(np.abs(err_jnt_arr), 0.05), color=BRICK, linestyle="--", marker="D", markersize=3.0, linewidth=1.25, label="本文算法")
    ax2.axvline(15, color=GRAY, linestyle=":", linewidth=0.9)
    style_ax(ax2, "标记点轴向误差 |e| (m)", "标记点序号（每 5 m）")
    ax2.set_xlim(1, 29)
    ax2.set_ylim(0.05, 5000)
    ax2.legend(loc="upper left", frameon=False, prop=fp(8.8), handlelength=1.6)

    plt.tight_layout(w_pad=1.4)
    save_fig(fig, "02_marker_along_track_error")
    plt.close(fig)

    # ==================================================================
    # 图3：长直隧道轴向位移与轴向速度时序对比（严格匹配图6.8）
    # ==================================================================
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(6.2, 4.1), sharex=True)
    fig.patch.set_facecolor("white")

    # Shade outbound tunnel (25-110s) and return tunnel (115-200s)
    for ax in (ax1, ax2):
        ax.axvspan(25, 110, color=SHADE, alpha=0.75, zorder=0)
        ax.axvspan(115, 200, color=SHADE, alpha=0.75, zorder=0)

    ax1.plot(t_lio, np.clip(s_lio, -20, 140), color=NAVY, linewidth=1.25, label="FAST-LIO2（截断显示）")
    ax1.plot(t_jnt, s_jnt, color=BRICK, linestyle="--", linewidth=1.3, label="本文算法")
    ax1.scatter([r["t_mid_s"] for r in marker_rows], d_true_arr, color=CHARCOAL, s=12, zorder=5, label="5 m 标记点真值")
    style_ax(ax1, "轴向位移 (m)")
    ax1.set_ylim(-8, 125)
    ax1.legend(loc="upper left", ncol=3, frameon=False, prop=fp(8.5), handlelength=1.5, columnspacing=0.9)

    ax2.plot(t_lio, np.clip(va_lio, -4.0, 4.0), color=NAVY, linewidth=1.2, label="FAST-LIO2")
    ax2.plot(t_jnt, va_jnt, color=BRICK, linestyle="--", linewidth=1.3, label="本文算法")
    style_ax(ax2, "轴向速度 (m/s)", "时间 (s)")
    ax2.set_xlim(0, t_jnt[-1])
    ax2.set_ylim(-3.8, 3.8)
    ax2.legend(loc="upper left", ncol=2, frameon=False, prop=fp(8.8), handlelength=1.6)

    plt.tight_layout(h_pad=0.5)
    save_fig(fig, "03_tunnel_axial_vel_disp")
    plt.close(fig)

    # ==================================================================
    # 图4：雷达速度观测 NIS 时序与理论 chi2(3) 分布（匹配图6.9）
    # ==================================================================
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(6.2, 2.75))
    fig.patch.set_facecolor("white")

    m_acc = st_chi == 0
    m_rec = st_chi == 1
    m_rej = st_chi == 2
    ax1.scatter(t_chi[m_acc], np.minimum(v_chi[m_acc], 60), color=NAVY, s=6, alpha=0.65, label=f"常规接纳 ({n_norm})")
    ax1.scatter(t_chi[m_rec], np.minimum(v_chi[m_rec], 60), color="#2E7D5B", s=10, marker="^", label=f"鲁棒恢复 ({n_rec})")
    ax1.scatter(t_chi[m_rej], np.minimum(v_chi[m_rej], 60), color=BRICK, s=16, marker="x", label=f"门控拒收 ({n_rej})")
    ax1.axhline(16.0, color=CHARCOAL, linestyle="--", linewidth=1.0, label="门限 16.0")
    style_ax(ax1, "归一化新息平方 NIS", "时间 (s)")
    ax1.set_xlim(0, t_jnt[-1])
    ax1.set_ylim(-1, 65)
    ax1.legend(loc="upper right", ncol=2, frameon=False, prop=fp(7.8), handlelength=1.2, columnspacing=0.6)

    acc_vals = v_chi[st_chi != 2]
    bins = np.linspace(0, 20, 32)
    ax2.hist(acc_vals[acc_vals <= 20], bins=bins, density=True, facecolor="#CBD6E6", edgecolor=NAVY, linewidth=0.6, alpha=0.85, label="实测分布")
    x_pdf = np.linspace(0.05, 20, 200)
    y_pdf = np.sqrt(x_pdf / (2.0 * np.pi)) * np.exp(-0.5 * x_pdf)
    ax2.plot(x_pdf, y_pdf, color=CHARCOAL, linewidth=1.25, label="理论 $\\chi^2(3)$")
    ax2.axvline(med_nis, color=BRICK, linestyle="--", linewidth=1.15, label=f"中位数 {med_nis:.2f}")
    style_ax(ax2, "概率密度", "归一化新息平方 NIS")
    ax2.set_xlim(0, 20)
    ax2.legend(loc="upper right", frameon=False, prop=fp(8.5), handlelength=1.5)

    plt.tight_layout(w_pad=1.3)
    save_fig(fig, "04_tunnel_chi2_dist")
    plt.close(fig)

    # ==================================================================
    # 图5：前端三维配准点云俯视图对比（纯 LIO vs 本文联合 IESKF，匹配图6.7）
    # ==================================================================
    pts_lio = load_cloud_downsampled("pure_lio", stride_msg=6, stride_pt=10)
    pts_jnt = load_cloud_downsampled("joint_ieskf", stride_msg=6, stride_pt=10)
    pts_lio_h = (pts_lio - p_lio[0]) @ R_h.T if len(pts_lio) else pts_lio
    pts_jnt_h = (pts_jnt - p_jnt[0]) @ R_h.T if len(pts_jnt) else pts_jnt

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(6.2, 4.0))
    fig.patch.set_facecolor("white")

    if len(pts_lio_h):
        # Filter to reasonable bounding box around tunnel to show drift clearly
        m1 = (np.abs(pts_lio_h[:, 1]) < 40) & (pts_lio_h[:, 0] > -20) & (pts_lio_h[:, 0] < 220)
        ax1.scatter(pts_lio_h[m1, 0], pts_lio_h[m1, 1], s=0.35, color=NAVY, alpha=0.45, rasterized=True)
    ax1.scatter([0.0], [0.0], color=BRICK, s=24, marker="o", label="起点")
    style_ax(ax1, "横向 Y (m)")
    ax1.set_xlim(-15, 200)
    ax1.set_ylim(-25, 25)
    ax1.text(0.02, 0.86, "(a) 原版 FAST-LIO2（严重轴向拉长与发散）", transform=ax1.transAxes, fontproperties=fp(9.0), color=CHARCOAL)

    if len(pts_jnt_h):
        m2 = (np.abs(pts_jnt_h[:, 1]) < 20) & (pts_jnt_h[:, 0] > -15) & (pts_jnt_h[:, 0] < 95)
        ax2.scatter(pts_jnt_h[m2, 0], pts_jnt_h[m2, 1], s=0.4, color=NAVY, alpha=0.45, rasterized=True)
    ax2.scatter([0.0], [0.0], color=CHARCOAL, s=24, marker="o", label="起点")
    ax2.scatter([ph_jnt[-1, 0]], [ph_jnt[-1, 1]], color=BRICK, s=28, marker="D", label="终点")
    style_ax(ax2, "横向 Y (m)", "隧道轴向 X (m)")
    ax2.set_xlim(-10, 88)
    ax2.set_ylim(-14, 14)
    ax2.text(0.02, 0.86, f"(b) 本文联合 IESKF（闭合差 {closure_jnt:.2f} m，洞壁清晰重合）", transform=ax2.transAxes, fontproperties=fp(9.0), color=CHARCOAL)
    ax2.legend(loc="upper right", ncol=2, frameon=False, prop=fp(8.5))

    plt.tight_layout(h_pad=0.55)
    save_fig(fig, "05_tunnel_pointcloud_map")
    plt.close(fig)

    # Write SUMMARY.md
    summary = f"""# 6.2.4 长直隧道退化定位与沿程精度试验汇总（140 m 实飞，每 5 m 标记点）

- 数据包：`mid360_reve_tunnel_140m_20261218_201930.bag`（实飞，单程 70 m，往返真实总路程 **140.0 m**，每 5 m 悬停，共 **29 个**真值标记点）

## 核心对比指标（统一真实总路程 140.0 m）

| 指标 | 原版 FAST-LIO2 | 本文联合 IESKF |
| :--- | :---: | :---: |
| 起终点 3D 闭合差 (m) | {closure_lio:.3f} | **{closure_jnt:.3f}** |
| 相对漂移率（相对真实 140.0 m） | {closure_lio/TRUE_TOTAL_M*100:.2f}% | **{closure_jnt/TRUE_TOTAL_M*100:.2f}%** |
| 29 个 5 m 标记点沿程 RMSE (m) | {metrics['pure_lio']['marker_rmse_m']:.3f} | **{metrics['joint_ieskf']['marker_rmse_m']:.3f}** |
| 29 个 5 m 标记点最大沿程误差 (m) | {metrics['pure_lio']['marker_max_abs_err_m']:.3f} | **{metrics['joint_ieskf']['marker_max_abs_err_m']:.3f}** |
| 去程 70 m 标记点 RMSE (m) | — | **{metrics['joint_ieskf']['outbound_rmse_m']:.3f}** |
| 返程 70 m 净行程误差 (m) | — | **{metrics['joint_ieskf']['return_leg_net_err_m']:.3f}** |
| 雷达观测卡方通过率 (%) | — | **{pass_rate:.2f}%** ({n_norm}+{n_rec}/{n_tot}) |
| 中位 NIS | — | **{med_nis:.2f}** |
| 单帧端到端平均 / P95 处理延迟 (ms) | {metrics['pure_lio']['frame_latency_mean_ms']} / {metrics['pure_lio']['frame_latency_p95_ms']} | **{metrics['joint_ieskf']['frame_latency_mean_ms']} / {metrics['joint_ieskf']['frame_latency_p95_ms']}** |
"""
    with open(os.path.join(OUT_DIR, "SUMMARY.md"), "w", encoding="utf-8") as f:
        f.write(summary)
    print("6.2.4 analysis & plotting completed!")
    print(summary)


if __name__ == "__main__":
    main()
